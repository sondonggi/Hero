#!/usr/bin/env python3
"""
정지 상태에서 map->base_link TF를 주기적으로 기록해 로컬라이제이션 노이즈/드리프트를 측정.

예:
  ros2 run hero tf_stationary_logger.py -- --duration 180 --hz 10 -o /tmp/stationary.csv
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
import time
from typing import List, Optional, Tuple

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class TfStationaryLogger(Node):
    def __init__(self) -> None:
        super().__init__("tf_stationary_logger")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

    def get_pose(self, parent: str, child: str, timeout_sec: float) -> Optional[Tuple[float, float, float]]:
        rclpy.spin_once(self, timeout_sec=0.0)
        try:
            t = self._tf_buffer.lookup_transform(
                parent, child, rclpy.time.Time(), timeout=Duration(seconds=timeout_sec)
            )
        except TransformException as e:
            self.get_logger().warn(f"TF 조회 실패 ({parent} <- {child}): {e}")
            return None
        p = t.transform.translation
        q = t.transform.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        return p.x, p.y, yaw


def run(args: argparse.Namespace) -> int:
    rclpy.init()
    node = TfStationaryLogger()
    try:
        warmup_deadline = time.monotonic() + args.tf_warmup
        while time.monotonic() < warmup_deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

        dt = 1.0 / args.hz

        rows: List[Tuple[float, float, float, float]] = []  # t_rel, x, y, yaw
        t0 = time.monotonic()
        next_t = t0
        while rclpy.ok():
            now = time.monotonic()
            if now - t0 > args.duration:
                break
            if now < next_t:
                rclpy.spin_once(node, timeout_sec=min(0.002, next_t - now))
                continue
            next_t += dt

            pose = node.get_pose(args.parent_frame, args.child_frame, args.tf_timeout)
            if pose is None:
                continue
            x, y, yaw = pose
            rows.append((now - t0, x, y, yaw))

        if not rows:
            node.get_logger().error("유효한 TF 샘플이 없습니다.")
            return 2

        xs = [r[1] for r in rows]
        ys = [r[2] for r in rows]
        yaws = [r[3] for r in rows]

        def summarize(v: List[float]) -> Tuple[float, float, float, float]:
            mean = statistics.mean(v)
            std = statistics.pstdev(v) if len(v) > 1 else 0.0
            return mean, std, min(v), max(v)

        mx, sx, minx, maxx = summarize(xs)
        my, sy, miny, maxy = summarize(ys)
        myaw, syaw, minyaw, maxyaw = summarize(yaws)

        node.get_logger().info(
            f"samples={len(rows)} dt={dt:.3f}s | x std={sx:.4f} y std={sy:.4f} yaw std={math.degrees(syaw):.3f}deg"
        )

        with open(args.output, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_rel_s", "x", "y", "yaw_rad"])
            for t_rel, x, y, yaw in rows:
                w.writerow([f"{t_rel:.6f}", f"{x:.6f}", f"{y:.6f}", f"{yaw:.9f}"])

        with open(args.summary_output, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["metric", "mean", "std", "min", "max"])
            w.writerow(["x_m", f"{mx:.6f}", f"{sx:.6f}", f"{minx:.6f}", f"{maxx:.6f}"])
            w.writerow(["y_m", f"{my:.6f}", f"{sy:.6f}", f"{miny:.6f}", f"{maxy:.6f}"])
            w.writerow(["yaw_rad", f"{myaw:.9f}", f"{syaw:.9f}", f"{minyaw:.9f}", f"{maxyaw:.9f}"])
            w.writerow(["yaw_deg", f"{math.degrees(myaw):.6f}", f"{math.degrees(syaw):.6f}", f"{math.degrees(minyaw):.6f}", f"{math.degrees(maxyaw):.6f}"])

        node.get_logger().info(f"CSV 저장: {args.output}")
        node.get_logger().info(f"요약 저장: {args.summary_output}")
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="정지 상태 TF 로거(map->base_link 등)")
    p.add_argument("--duration", type=float, default=180.0, help="기록 시간 (s)")
    p.add_argument("--hz", type=float, default=10.0, help="샘플링 주파수 (Hz)")
    p.add_argument("--tf-timeout", type=float, default=0.2, help="TF lookup timeout (s)")
    p.add_argument("--tf-warmup", type=float, default=2.0, help="시작 전 대기 (s)")
    p.add_argument("--parent-frame", type=str, default="map", help="parent frame")
    p.add_argument("--child-frame", type=str, default="base_link", help="child frame")
    p.add_argument("-o", "--output", type=str, default="", help="샘플 CSV 경로")
    p.add_argument("--summary-output", type=str, default="", help="요약 CSV 경로")
    return p


def main() -> None:
    argv = remove_ros_args(args=sys.argv)
    args = build_arg_parser().parse_args(argv[1:])
    if not args.output:
        args.output = f"tf_stationary_{int(time.time())}.csv"
    if not args.summary_output:
        args.summary_output = f"tf_stationary_summary_{int(time.time())}.csv"
    raise SystemExit(run(args))


if __name__ == "__main__":
    main()

