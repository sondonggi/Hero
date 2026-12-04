#!/usr/bin/env python3
"""
Localization TF/Extrinsic 점검 도구.

목적:
  - URDF의 base_link->mid360_link (LiDAR 장착) TF 확인
  - FAST-LIO body 프레임(기본 body)과 base_link의 관계가 TF로 존재하는지 확인
  - pcd_relocalization_node의 imu_to_base_* 파라미터가 어떤 프레임을 의미해야 하는지(단서) 제공

예:
  ros2 run hero localization_tf_audit.py -- --base base_link --lidar mid360_link --body body
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from typing import Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class TfAudit(Node):
    def __init__(self) -> None:
        super().__init__("localization_tf_audit")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._cloud_frames = {}
        self._odom_frames = {}
        self._audit_subscriptions = []

    def watch_cloud(self, topic: str) -> None:
        self._audit_subscriptions.append(
            self.create_subscription(
                PointCloud2,
                topic,
                lambda msg, topic=topic: self._cloud_frames.setdefault(topic, msg.header.frame_id),
                10,
            )
        )

    def watch_odom(self, topic: str) -> None:
        self._audit_subscriptions.append(
            self.create_subscription(
                Odometry,
                topic,
                lambda msg, topic=topic: self._odom_frames.setdefault(
                    topic, (msg.header.frame_id, msg.child_frame_id)
                ),
                10,
            ),
        )

    def lookup(self, parent: str, child: str, timeout_sec: float) -> Optional[Tuple[float, float, float, float]]:
        try:
            t = self._tf_buffer.lookup_transform(
                parent, child, rclpy.time.Time(), timeout=Duration(seconds=timeout_sec)
            )
        except TransformException as e:
            self.get_logger().warn(f"TF 없음/실패: {parent} <- {child}: {e}")
            return None
        p = t.transform.translation
        q = t.transform.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        return p.x, p.y, p.z, yaw


def run(args: argparse.Namespace) -> int:
    rclpy.init()
    node = TfAudit()
    try:
        for topic in args.cloud_topics:
            node.watch_cloud(topic)
        for topic in args.odom_topics:
            node.watch_odom(topic)

        node.get_logger().info(f"TF warmup {args.warmup:.1f}s...")
        deadline = time.monotonic() + args.warmup
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

        def show(parent: str, child: str) -> None:
            tr = node.lookup(parent, child, args.tf_timeout)
            if tr is None:
                return
            x, y, z, yaw = tr
            node.get_logger().info(
                f"{parent} -> {child}: xyz=({x:+.4f},{y:+.4f},{z:+.4f}) yaw={math.degrees(yaw):+.2f}deg"
            )
            node.get_logger().info(
                f"  inverse({child}->{parent}) 추천 translation ≈ ({-x:+.4f},{-y:+.4f},{-z:+.4f})"
            )

        node.get_logger().info("=== URDF/Static TF (기대) ===")
        show(args.base, args.lidar)

        node.get_logger().info("=== FAST-LIO body frame TF (존재 여부) ===")
        show(args.base, args.body)
        show(args.body, args.base)

        node.get_logger().info("=== 참고(흔한 프레임명 후보) ===")
        for candidate in args.extra_frames:
            show(args.base, candidate)

        node.get_logger().info("=== Topic frame_id 확인 ===")
        for topic in args.cloud_topics:
            frame_id = node._cloud_frames.get(topic)
            if frame_id:
                node.get_logger().info(f"{topic}: PointCloud2 frame_id={frame_id}")
            else:
                node.get_logger().warn(f"{topic}: warmup 동안 PointCloud2 미수신")
        for topic in args.odom_topics:
            frames = node._odom_frames.get(topic)
            if frames:
                parent, child = frames
                node.get_logger().info(f"{topic}: Odometry frame_id={parent}, child_frame_id={child}")
            else:
                node.get_logger().warn(f"{topic}: warmup 동안 Odometry 미수신")

        node.get_logger().info(
            "해석 팁: `pcd_relocalization_node`는 FAST-LIO pose(기본 body)에 `imu_to_base_*`를 곱해 odom->base_link를 만듭니다.\n"
            "즉 `imu_to_base_*`는 'FAST-LIO가 내는 body(또는 imu) 프레임 -> base_link' 변환이어야 합니다.\n"
            "만약 FAST-LIO body가 실제로 LiDAR(mid360_link)라면, URDF의 base_link->mid360_link의 역변환이 대략 맞아야 합니다."
        )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    argv = remove_ros_args(args=sys.argv)
    p = argparse.ArgumentParser(description="Localization TF/Extrinsic audit")
    p.add_argument("--base", type=str, default="base_link")
    p.add_argument("--lidar", type=str, default="mid360_link")
    p.add_argument("--body", type=str, default="body")
    p.add_argument("--warmup", type=float, default=2.0)
    p.add_argument("--tf-timeout", type=float, default=0.2)
    p.add_argument(
        "--cloud-topics",
        nargs="*",
        default=["/cloud_registered_body", "/cloud_registered_base"],
        help="frame_id를 확인할 PointCloud2 토픽 목록",
    )
    p.add_argument(
        "--odom-topics",
        nargs="*",
        default=["/Odometry", "/odom"],
        help="frame_id/child_frame_id를 확인할 Odometry 토픽 목록",
    )
    p.add_argument(
        "--extra-frames",
        nargs="*",
        default=["imu_link", "camera_init", "livox_frame", "mid360", "imu", "base_footprint"],
        help="추가로 lookup 해볼 frame 목록",
    )
    args = p.parse_args(argv[1:])
    raise SystemExit(run(args))


if __name__ == "__main__":
    main()

