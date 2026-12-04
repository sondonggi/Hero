#!/usr/bin/env python3
"""위치 상실 순간의 센서 데이터를 bag 으로 남긴다.

평소에는 최근 pre_sec 초의 라이다·IMU·오도메트리를 메모리에만 들고 있다가
/localization_lost 가 True 가 되면 그 앞 pre_sec 초와 뒤 post_sec 초를
~/.hero/lost_bags/lost_<시각>/ 에 rosbag2 로 저장한다. 나중에
`ros2 bag play` 로 FAST-LIO 를 다시 돌려 발산 원인을 재현하는 용도다.

메시지는 역직렬화하지 않고(raw) 바이트 그대로 보관한다. 라이다처럼 큰
토픽은 BEST_EFFORT 로 받아, 이 노드가 늦어져도 발행자(드라이버)가 이 노드를
기다리느라 FAST-LIO 입력이 밀리는 일이 없게 한다.

수동 저장: ros2 service call /lost_data_recorder/save std_srvs/srv/Trigger
"""

from __future__ import annotations

import os
import shutil
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Deque, List, Optional, Tuple

import rclpy
import rosbag2_py
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

# (topic, type, latched)
DEFAULT_TOPICS = [
    ('/livox/lidar', 'livox_ros_driver2/msg/CustomMsg', False),
    ('/livox/imu', 'sensor_msgs/msg/Imu', False),
    ('/Odometry', 'nav_msgs/msg/Odometry', False),
    ('/wheel/odom', 'nav_msgs/msg/Odometry', False),
    ('/cmd_vel_safe', 'geometry_msgs/msg/Twist', False),
    ('/ndt_match_score', 'std_msgs/msg/Float32', False),
    ('/localization/good_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped', False),
    ('/initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped', False),
    ('/rosout', 'rcl_interfaces/msg/Log', False),
    ('/localization_ready', 'std_msgs/msg/Bool', True),
    ('/localization_lost', 'std_msgs/msg/Bool', True),
]

Item = Tuple[int, str, bytes]  # receive time [ns], topic, serialized message


class LostDataRecorder(Node):
    def __init__(self) -> None:
        super().__init__('lost_data_recorder')
        self.pre_sec = float(self.declare_parameter('pre_sec', 30.0).value)
        self.post_sec = float(self.declare_parameter('post_sec', 15.0).value)
        self.output_dir = Path(os.path.expanduser(str(self.declare_parameter(
            'output_dir', '~/.hero/lost_bags').value)))
        self.max_bags = int(self.declare_parameter('max_bags', 10).value)
        self.min_free_gb = float(self.declare_parameter('min_free_gb', 5.0).value)
        self.max_buffer_mb = float(self.declare_parameter('max_buffer_mb', 400.0).value)

        self.buffer: Deque[Item] = deque()
        self.buffer_bytes = 0
        self.lock = threading.Lock()
        self.capture_start_ns: Optional[int] = None
        self.capture_end_ns: Optional[int] = None
        self.capture_reason = ''
        self.lost = False
        self.writing = False
        self.topic_types = {topic: msg_type for topic, msg_type, _ in DEFAULT_TOPICS}

        best_effort = QoSProfile(
            depth=50,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        latched = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        for topic, msg_type, is_latched in DEFAULT_TOPICS:
            try:
                cls = get_message(msg_type)
            except (AttributeError, ModuleNotFoundError, ValueError) as exc:
                self.get_logger().warn(f'skip {topic}: cannot import {msg_type} ({exc})')
                continue
            self.create_subscription(
                cls, topic, self.make_callback(topic),
                latched if is_latched else best_effort, raw=True)

        self.create_subscription(Bool, '/localization_lost', self.on_lost, latched)
        self.create_service(Trigger, '~/save', self.on_save)
        self.create_timer(0.5, self.tick)
        self.get_logger().info(
            f'lost data recorder: keeping last {self.pre_sec:.0f}s, '
            f'saving {self.pre_sec:.0f}s+{self.post_sec:.0f}s to {self.output_dir} on loss')

    def make_callback(self, topic: str):
        def callback(data: bytes) -> None:
            now_ns = time.time_ns()
            with self.lock:
                self.buffer.append((now_ns, topic, data))
                self.buffer_bytes += len(data)
        return callback

    def on_lost(self, msg: Bool) -> None:
        lost = bool(msg.data)
        if lost and not self.lost:
            self.start_capture('localization lost')
        self.lost = lost

    def on_save(self, _request, response):
        started = self.start_capture('manual')
        response.success = started
        response.message = (
            f'saving in {self.post_sec:.0f}s' if started else 'capture already in progress')
        return response

    def start_capture(self, reason: str) -> bool:
        if self.capture_end_ns is not None or self.writing:
            return False
        now_ns = time.time_ns()
        self.capture_start_ns = now_ns - int(self.pre_sec * 1e9)
        self.capture_end_ns = now_ns + int(self.post_sec * 1e9)
        self.capture_reason = reason
        self.get_logger().warn(
            f'{reason}: capturing sensor data ({self.pre_sec:.0f}s before, '
            f'{self.post_sec:.0f}s after)')
        return True

    def tick(self) -> None:
        now_ns = time.time_ns()
        keep_from = now_ns - int(self.pre_sec * 1e9)
        if self.capture_start_ns is not None:
            keep_from = min(keep_from, self.capture_start_ns)
        max_bytes = self.max_buffer_mb * 1e6
        with self.lock:
            while self.buffer and (
                    self.buffer[0][0] < keep_from or self.buffer_bytes > max_bytes):
                self.buffer_bytes -= len(self.buffer.popleft()[2])

        if self.capture_end_ns is None or now_ns < self.capture_end_ns:
            return
        start, end = self.capture_start_ns, self.capture_end_ns
        with self.lock:
            items = [item for item in self.buffer if start <= item[0] <= end]
        self.capture_start_ns = None
        self.capture_end_ns = None
        self.writing = True
        event_time = datetime.fromtimestamp(start / 1e9 + self.pre_sec)
        threading.Thread(
            target=self.write_bag, args=(items, self.capture_reason, event_time),
            daemon=True).start()

    def write_bag(self, items: List[Item], reason: str, stamp: datetime) -> None:
        try:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            self.prune_old_bags()
            free_gb = shutil.disk_usage(self.output_dir).free / 1e9
            if free_gb < self.min_free_gb:
                self.get_logger().error(
                    f'not saving lost data: only {free_gb:.1f} GB free (< {self.min_free_gb:.0f} GB)')
                return
            if not items:
                self.get_logger().warn('no buffered sensor data to save')
                return

            uri = self.output_dir / f'lost_{stamp:%Y%m%d_%H%M%S}'
            writer = rosbag2_py.SequentialWriter()
            writer.open(
                rosbag2_py.StorageOptions(uri=str(uri), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
            for topic in sorted({topic for _, topic, _ in items}):
                writer.create_topic(rosbag2_py.TopicMetadata(
                    name=topic, type=self.topic_types[topic], serialization_format='cdr'))
            for t_ns, topic, data in sorted(items, key=lambda item: item[0]):
                writer.write(topic, data, t_ns)
            del writer

            (uri / 'reason.txt').write_text(f'{reason}\n{stamp:%Y-%m-%d %H:%M:%S}\n')
            size_mb = sum(f.stat().st_size for f in uri.iterdir()) / 1e6
            self.get_logger().warn(
                f'saved lost data ({reason}): {uri} ({len(items)} msgs, {size_mb:.0f} MB)')
        except Exception as exc:  # noqa: BLE001 - never let a save failure kill the node
            self.get_logger().error(f'failed to save lost data: {exc}')
        finally:
            self.writing = False

    def prune_old_bags(self) -> None:
        bags = sorted(p for p in self.output_dir.glob('lost_*') if p.is_dir())
        for old in bags[:max(0, len(bags) - self.max_bags + 1)]:
            shutil.rmtree(old, ignore_errors=True)


def main() -> None:
    rclpy.init()
    node = LostDataRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
