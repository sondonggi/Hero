#!/usr/bin/env python3
"""Measure low-speed cmd_vel deadband and settling with TF feedback."""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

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


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


@dataclass
class CommandCase:
    kind: str
    value: float
    duration: float
    repeat: int


class CmdVelResponseTest(Node):
    def __init__(self) -> None:
        super().__init__("cmd_vel_response_test")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)

    def lookup_pose(self, parent: str, child: str, timeout_sec: float) -> Optional[Pose2D]:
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

    def publish_cmd(self, linear_x: float, angular_z: float) -> None:
        cmd = Twist()
        cmd.linear.x = linear_x
        cmd.angular.z = angular_z
        self._cmd_pub.publish(cmd)

    def stop(self, stop_time: float) -> None:
        deadline = time.monotonic() + stop_time
        while time.monotonic() < deadline and rclpy.ok():
            self.publish_cmd(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)


def parse_values(csv_text: str) -> List[float]:
    return [float(part.strip()) for part in csv_text.split(",") if part.strip()]


def build_cases(args: argparse.Namespace) -> List[CommandCase]:
    cases: List[CommandCase] = []
    for value in parse_values(args.linear_values):
        cases.append(CommandCase("linear", value, args.linear_duration, args.repeats))
    for value in parse_values(args.angular_values):
        cases.append(CommandCase("angular", value, args.angular_duration, args.repeats))
    return cases


def run_case(
    node: CmdVelResponseTest,
    args: argparse.Namespace,
    case: CommandCase,
    repeat_index: int,
) -> Optional[dict]:
    before = node.lookup_pose(args.parent_frame, args.child_frame, args.tf_timeout)
    if before is None:
        return None

    t0 = time.monotonic()
    first_motion_s = float("nan")
    max_step_xy = 0.0
    max_step_yaw = 0.0
    prev = before
    while time.monotonic() - t0 < case.duration and rclpy.ok():
        lin = case.value if case.kind == "linear" else 0.0
        ang = case.value if case.kind == "angular" else 0.0
        node.publish_cmd(lin, ang)
        rclpy.spin_once(node, timeout_sec=args.sample_dt)
        pose = node.lookup_pose(args.parent_frame, args.child_frame, args.tf_timeout)
        if pose is None:
            continue
        step_xy = math.hypot(pose[0] - prev[0], pose[1] - prev[1])
        step_yaw = abs(normalize_angle(pose[2] - prev[2]))
        max_step_xy = max(max_step_xy, step_xy)
        max_step_yaw = max(max_step_yaw, step_yaw)
        moved = (
            math.hypot(pose[0] - before[0], pose[1] - before[1]) >= args.motion_xy_threshold
            or abs(normalize_angle(pose[2] - before[2])) >= math.radians(args.motion_yaw_threshold_deg)
        )
        if moved and math.isnan(first_motion_s):
            first_motion_s = time.monotonic() - t0
        prev = pose

    after_cmd = node.lookup_pose(args.parent_frame, args.child_frame, args.tf_timeout)
    node.stop(args.settle)
    after_settle = node.lookup_pose(args.parent_frame, args.child_frame, args.tf_timeout)
    if after_cmd is None or after_settle is None:
        return None

    cmd_dx = after_cmd[0] - before[0]
    cmd_dy = after_cmd[1] - before[1]
    settle_dx = after_settle[0] - before[0]
    settle_dy = after_settle[1] - before[1]
    drift_dx = after_settle[0] - after_cmd[0]
    drift_dy = after_settle[1] - after_cmd[1]
    return {
        "kind": case.kind,
        "command_value": case.value,
        "duration_s": case.duration,
        "repeat": repeat_index,
        "first_motion_s": first_motion_s,
        "cmd_delta_xy_m": math.hypot(cmd_dx, cmd_dy),
        "cmd_delta_yaw_deg": math.degrees(normalize_angle(after_cmd[2] - before[2])),
        "settle_delta_xy_m": math.hypot(settle_dx, settle_dy),
        "settle_delta_yaw_deg": math.degrees(normalize_angle(after_settle[2] - before[2])),
        "post_stop_drift_xy_m": math.hypot(drift_dx, drift_dy),
        "post_stop_drift_yaw_deg": math.degrees(normalize_angle(after_settle[2] - after_cmd[2])),
        "max_step_xy_m": max_step_xy,
        "max_step_yaw_deg": math.degrees(max_step_yaw),
    }


def run(args: argparse.Namespace) -> int:
    cases = build_cases(args)
    if not cases:
        print("linear 또는 angular command case가 없습니다.", file=sys.stderr)
        return 2

    rclpy.init()
    node = CmdVelResponseTest()
    rows: List[dict] = []
    try:
        warmup_deadline = time.monotonic() + args.tf_warmup
        while time.monotonic() < warmup_deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

        for case in cases:
            for rep in range(1, case.repeat + 1):
                node.get_logger().info(
                    f"{case.kind} value={case.value:.4f} duration={case.duration:.2f}s repeat={rep}/{case.repeat}"
                )
                row = run_case(node, args, case, rep)
                if row is not None:
                    rows.append(row)
                node.stop(args.between_pause)
    finally:
        node.stop(0.2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    with open(args.output, "w", newline="") as f:
        fieldnames = [
            "kind",
            "command_value",
            "duration_s",
            "repeat",
            "first_motion_s",
            "cmd_delta_xy_m",
            "cmd_delta_yaw_deg",
            "settle_delta_xy_m",
            "settle_delta_yaw_deg",
            "post_stop_drift_xy_m",
            "post_stop_drift_yaw_deg",
            "max_step_xy_m",
            "max_step_yaw_deg",
        ]
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for row in rows:
            w.writerow(row)
    print(f"CSV 저장: {args.output}")
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="저속 cmd_vel deadband/settle 측정")
    p.add_argument("--linear-values", default="0.005,0.01,0.015,0.02,0.03,0.04,0.05")
    p.add_argument("--angular-values", default="0.02,0.05,0.1,0.2,0.3")
    p.add_argument("--linear-duration", type=float, default=1.0)
    p.add_argument("--angular-duration", type=float, default=1.0)
    p.add_argument("--repeats", type=int, default=3)
    p.add_argument("--settle", type=float, default=1.0)
    p.add_argument("--between-pause", type=float, default=1.0)
    p.add_argument("--sample-dt", type=float, default=0.02)
    p.add_argument("--motion-xy-threshold", type=float, default=0.003)
    p.add_argument("--motion-yaw-threshold-deg", type=float, default=0.2)
    p.add_argument("--tf-warmup", type=float, default=2.0)
    p.add_argument("--tf-timeout", type=float, default=0.05)
    p.add_argument("--parent-frame", default="map")
    p.add_argument("--child-frame", default="base_link")
    p.add_argument("-o", "--output", default="", help="CSV 경로")
    return p


def main() -> None:
    argv = remove_ros_args(args=sys.argv)
    args = build_arg_parser().parse_args(argv[1:])
    if args.repeats <= 0:
        print("--repeats 는 1 이상이어야 합니다.", file=sys.stderr)
        sys.exit(2)
    if not args.output:
        args.output = f"cmd_vel_response_{int(time.time())}.csv"
    raise SystemExit(run(args))


if __name__ == "__main__":
    main()
