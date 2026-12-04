#!/usr/bin/env python3
"""Log TF while rotating and fit the apparent rotation radius."""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


Pose2D = Tuple[float, float, float]


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def unwrap(prev: float, value: float) -> float:
    while value - prev > math.pi:
        value -= 2.0 * math.pi
    while value - prev < -math.pi:
        value += 2.0 * math.pi
    return value


def solve_3x3(a: List[List[float]], b: List[float]) -> Optional[List[float]]:
    m = [row[:] + [rhs] for row, rhs in zip(a, b)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-12:
            return None
        m[col], m[pivot] = m[pivot], m[col]
        div = m[col][col]
        for j in range(col, 4):
            m[col][j] /= div
        for r in range(3):
            if r == col:
                continue
            factor = m[r][col]
            for j in range(col, 4):
                m[r][j] -= factor * m[col][j]
    return [m[i][3] for i in range(3)]


def fit_circle(points: List[Tuple[float, float]]) -> Tuple[float, float, float, float]:
    """Least-squares circle fit. Returns cx, cy, mean_radius, radius_std."""
    if len(points) < 3:
        return float("nan"), float("nan"), float("nan"), float("nan")
    sx = sy = sxx = syy = sxy = sxz = syz = sz = 0.0
    for x, y in points:
        z = x * x + y * y
        sx += x
        sy += y
        sxx += x * x
        syy += y * y
        sxy += x * y
        sxz += x * z
        syz += y * z
        sz += z
    n = float(len(points))
    sol = solve_3x3(
        [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]],
        [-sxz, -syz, -sz],
    )
    if sol is None:
        return float("nan"), float("nan"), float("nan"), float("nan")
    a, b, c = sol
    cx = -0.5 * a
    cy = -0.5 * b
    r2 = cx * cx + cy * cy - c
    if r2 < 0.0:
        return cx, cy, float("nan"), float("nan")
    radii = [math.hypot(x - cx, y - cy) for x, y in points]
    mean_r = statistics.mean(radii)
    std_r = statistics.pstdev(radii) if len(radii) > 1 else 0.0
    return cx, cy, mean_r, std_r


class TfRotationLogger(Node):
    def __init__(self) -> None:
        super().__init__("tf_rotation_logger")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)

    def lookup(self, parent: str, child: str, timeout_sec: float) -> Optional[Pose2D]:
        try:
            t = self._tf_buffer.lookup_transform(
                parent, child, rclpy.time.Time(), timeout=Duration(seconds=timeout_sec)
            )
        except TransformException as exc:
            self.get_logger().warn(f"TF 조회 실패 ({parent} <- {child}): {exc}")
            return None
        p = t.transform.translation
        q = t.transform.rotation
        return p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def publish_spin(self, angular_z: float) -> None:
        cmd = Twist()
        cmd.angular.z = angular_z
        self._cmd_pub.publish(cmd)

    def stop(self) -> None:
        for _ in range(5):
            self._cmd_pub.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.02)


def run(args: argparse.Namespace) -> int:
    rclpy.init()
    node = TfRotationLogger()
    rows: List[Dict[str, float | str]] = []
    yaw_prev: Dict[str, Optional[float]] = {pair: None for pair in args.tf_pairs}
    yaw_unwrapped: Dict[str, float] = {pair: 0.0 for pair in args.tf_pairs}

    try:
        warmup_deadline = time.monotonic() + args.tf_warmup
        while time.monotonic() < warmup_deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

        t0 = time.monotonic()
        next_t = t0
        dt = 1.0 / args.hz
        while rclpy.ok():
            now = time.monotonic()
            t_rel = now - t0
            if t_rel > args.duration:
                break
            if args.command_spin:
                node.publish_spin(args.angular_z)
            if now < next_t:
                rclpy.spin_once(node, timeout_sec=min(0.002, next_t - now))
                continue
            next_t += dt

            for pair in args.tf_pairs:
                parent, child = pair.split(":", 1)
                pose = node.lookup(parent, child, args.tf_timeout)
                if pose is None:
                    continue
                x, y, yaw = pose
                if yaw_prev[pair] is None:
                    yaw_unwrapped[pair] = yaw
                else:
                    yaw_unwrapped[pair] = unwrap(yaw_prev[pair] or 0.0, yaw)
                yaw_prev[pair] = yaw_unwrapped[pair]
                rows.append(
                    {
                        "t_rel_s": t_rel,
                        "pair": pair,
                        "x": x,
                        "y": y,
                        "yaw_rad": yaw,
                        "yaw_unwrapped_rad": yaw_unwrapped[pair],
                        "cmd_angular_z": args.angular_z if args.command_spin else 0.0,
                    }
                )
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if not rows:
        print("유효한 TF 샘플이 없습니다.", file=sys.stderr)
        return 2

    with open(args.output, "w", newline="") as f:
        fieldnames = ["t_rel_s", "pair", "x", "y", "yaw_rad", "yaw_unwrapped_rad", "cmd_angular_z"]
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for row in rows:
            w.writerow(row)

    with open(args.summary_output, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "pair",
                "samples",
                "circle_cx",
                "circle_cy",
                "radius_mean_m",
                "radius_std_m",
                "radius_max_m",
                "x_std_m",
                "y_std_m",
                "yaw_span_deg",
            ]
        )
        for pair in args.tf_pairs:
            pts = [(float(r["x"]), float(r["y"])) for r in rows if r["pair"] == pair]
            if not pts:
                continue
            cx, cy, mean_r, std_r = fit_circle(pts)
            radii = [math.hypot(x - cx, y - cy) for x, y in pts] if not math.isnan(cx) else []
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            yaws = [float(r["yaw_unwrapped_rad"]) for r in rows if r["pair"] == pair]
            yaw_span = max(yaws) - min(yaws) if yaws else float("nan")
            w.writerow(
                [
                    pair,
                    len(pts),
                    f"{cx:.6f}",
                    f"{cy:.6f}",
                    f"{mean_r:.6f}",
                    f"{std_r:.6f}",
                    f"{max(radii):.6f}" if radii else "nan",
                    f"{statistics.pstdev(xs):.6f}" if len(xs) > 1 else "0.000000",
                    f"{statistics.pstdev(ys):.6f}" if len(ys) > 1 else "0.000000",
                    f"{math.degrees(yaw_span):.6f}",
                ]
            )

    print(f"CSV 저장: {args.output}")
    print(f"요약 저장: {args.summary_output}")
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="회전 중 TF 원운동/외부파라미터 잔차 로거")
    p.add_argument("--duration", type=float, default=45.0)
    p.add_argument("--hz", type=float, default=20.0)
    p.add_argument("--tf-timeout", type=float, default=0.05)
    p.add_argument("--tf-warmup", type=float, default=2.0)
    p.add_argument("--command-spin", action="store_true", help="스크립트가 직접 cmd_vel 회전을 명령")
    p.add_argument("--angular-z", type=float, default=0.25, help="--command-spin 사용 시 angular.z")
    p.add_argument(
        "--tf-pairs",
        nargs="+",
        default=["map:base_link", "odom:base_link", "map:odom"],
        help="parent:child 형식 TF 목록",
    )
    p.add_argument("-o", "--output", default="", help="샘플 CSV 경로")
    p.add_argument("--summary-output", default="", help="요약 CSV 경로")
    return p


def main() -> None:
    argv = remove_ros_args(args=sys.argv)
    args = build_arg_parser().parse_args(argv[1:])
    if args.hz <= 0.0:
        print("--hz 는 0보다 커야 합니다.", file=sys.stderr)
        sys.exit(2)
    if any(":" not in pair for pair in args.tf_pairs):
        print("--tf-pairs 는 parent:child 형식이어야 합니다.", file=sys.stderr)
        sys.exit(2)
    if not args.output:
        args.output = f"tf_rotation_{int(time.time())}.csv"
    if not args.summary_output:
        args.summary_output = f"tf_rotation_summary_{int(time.time())}.csv"
    raise SystemExit(run(args))


if __name__ == "__main__":
    main()
