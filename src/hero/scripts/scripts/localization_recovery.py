#!/usr/bin/env python3
"""위치 상실 자동 복구.

pcd_relocalization_node 가 /localization_lost=True 를 내면(FAST-LIO 발산,
맵 밖 이탈, 연속 매칭 실패) 사람이 HMI 에서 초기 위치를 찍지 않아도
스스로 복구한다.

  1. 상실 직전(lead_sec 이전)의 지도 매칭 성공 위치(/localization/good_pose)를 고른다.
  2. FAST-LIO 프로세스를 종료한다. launch 의 respawn 이 새로 띄운다.
  3. 새 FAST-LIO 의 /Odometry 가 흐르면, 그 사이 바퀴(/wheel/odom)가 움직인
     만큼 보정한 위치를 /initialpose 로 넣는다.
  4. /localization_ready 가 다시 True 가 되면 성공. navi 와 HMI 일시정지는
     위치가 정상으로 돌아오면 스스로 풀린다.

바퀴가 많이 움직였거나(밀림·주행 중 상실) 재시도해도 실패하면 손대지 않고
ERROR 로 남겨 HMI 에서 수동으로 초기 위치를 지정하게 한다. 엉뚱한 위치로
복구된 채 주행하는 것보다 서 있는 편이 안전하다.
"""

from __future__ import annotations

import math
import os
import signal
import subprocess
import time
from collections import deque
from typing import Deque, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool

Pose2D = Tuple[float, float, float]  # x, y, yaw


def latched_qos() -> QoSProfile:
    return QoSProfile(
        depth=1,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def relative(a: Pose2D, b: Pose2D) -> Pose2D:
    """a 좌표계에서 본 b (= a^-1 * b)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(a[2]), math.sin(a[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2]))


def compose(a: Pose2D, d: Pose2D) -> Pose2D:
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * d[0] - s * d[1], a[1] + s * d[0] + c * d[1], wrap(a[2] + d[2]))


def nearest(history: Deque[Tuple[float, Pose2D]], t: float) -> Optional[Tuple[float, Pose2D]]:
    best = None
    for item in history:
        if best is None or abs(item[0] - t) < abs(best[0] - t):
            best = item
    return best


class LocalizationRecovery(Node):
    IDLE = 'idle'
    GRACE = 'grace'
    RESTARTING = 'restarting'
    SETTLING = 'settling'
    VERIFYING = 'verifying'

    def __init__(self) -> None:
        super().__init__('localization_recovery')
        self.enabled = self.declare_parameter('enabled', True).value
        # 상실 판정 직전 매칭은 이미 발산이 시작됐을 수 있어 이만큼 이전 위치를 쓴다.
        self.lead_sec = float(self.declare_parameter('good_pose_lead_sec', 2.0).value)
        self.max_good_pose_age = float(self.declare_parameter('max_good_pose_age_sec', 120.0).value)
        self.max_wheel_move = float(self.declare_parameter('max_wheel_move_m', 1.5).value)
        self.max_wheel_turn = math.radians(
            float(self.declare_parameter('max_wheel_turn_deg', 90.0).value))
        # 매칭 실패 같은 일시적 상실은 스스로 풀리는 경우가 있어 잠깐 기다린다.
        self.grace_sec = float(self.declare_parameter('grace_sec', 2.0).value)
        self.restart_timeout = float(self.declare_parameter('fastlio_restart_timeout_sec', 15.0).value)
        self.settle_sec = float(self.declare_parameter('settle_sec', 2.0).value)
        self.verify_timeout = float(self.declare_parameter('verify_timeout_sec', 20.0).value)
        self.max_attempts = int(self.declare_parameter('max_attempts_per_event', 2).value)
        self.max_events = int(self.declare_parameter('max_events_per_window', 3).value)
        self.event_window = float(self.declare_parameter('event_window_sec', 600.0).value)
        self.process_pattern = str(self.declare_parameter(
            'fastlio_process_pattern', 'lib/fast_lio/fastlio_mapping').value)

        self.good_poses: Deque[Tuple[float, Pose2D]] = deque()
        self.wheel_poses: Deque[Tuple[float, Pose2D]] = deque()
        self.last_fastlio_odom_time = 0.0
        self.lost = False
        self.ready = False

        self.state = self.IDLE
        self.state_since = time.monotonic()
        self.lost_at = 0.0
        self.anchor: Optional[Tuple[float, Pose2D]] = None
        self.attempt = 0
        self.old_pids: List[int] = []
        self.event_times: List[float] = []
        self.gave_up = False

        self.create_subscription(Bool, '/localization_lost', self.on_lost, latched_qos())
        self.create_subscription(Bool, '/localization_ready', self.on_ready, latched_qos())
        self.create_subscription(
            PoseWithCovarianceStamped, '/localization/good_pose', self.on_good_pose, 10)
        self.create_subscription(Odometry, '/wheel/odom', self.on_wheel, 20)
        self.create_subscription(Odometry, '/Odometry', self.on_fastlio_odom, 20)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_timer(0.2, self.tick)

        self.get_logger().info(
            f'localization recovery {"enabled" if self.enabled else "DISABLED"} '
            f'(max wheel move {self.max_wheel_move:.1f} m, '
            f'{self.max_attempts} attempts/event, {self.max_events} events/'
            f'{self.event_window / 60:.0f} min)')

    # ------------------------------------------------------------------ inputs
    def on_lost(self, msg: Bool) -> None:
        lost = bool(msg.data)
        if lost and not self.lost and self.state == self.IDLE:
            self.lost_at = time.monotonic()
            self.gave_up = False
            self.set_state(self.GRACE)
        self.lost = lost

    def on_ready(self, msg: Bool) -> None:
        self.ready = bool(msg.data)

    def on_good_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose
        now = time.monotonic()
        self.good_poses.append((now, (p.position.x, p.position.y, yaw_of(p.orientation))))
        while self.good_poses and now - self.good_poses[0][0] > self.max_good_pose_age:
            self.good_poses.popleft()

    def on_wheel(self, msg: Odometry) -> None:
        p = msg.pose.pose
        now = time.monotonic()
        self.wheel_poses.append((now, (p.position.x, p.position.y, yaw_of(p.orientation))))
        while self.wheel_poses and now - self.wheel_poses[0][0] > self.max_good_pose_age + 30.0:
            self.wheel_poses.popleft()

    def on_fastlio_odom(self, _msg: Odometry) -> None:
        self.last_fastlio_odom_time = time.monotonic()

    # ------------------------------------------------------------------ state machine
    def set_state(self, state: str) -> None:
        self.state = state
        self.state_since = time.monotonic()

    def elapsed(self) -> float:
        return time.monotonic() - self.state_since

    def give_up(self, why: str) -> None:
        self.get_logger().error(
            f'위치 자동 복구 실패: {why}. HMI 에서 초기 위치를 지정하세요.')
        self.gave_up = True
        self.set_state(self.IDLE)

    def tick(self) -> None:
        if self.state == self.GRACE:
            self.tick_grace()
        elif self.state == self.RESTARTING:
            self.tick_restarting()
        elif self.state == self.SETTLING:
            self.tick_settling()
        elif self.state == self.VERIFYING:
            self.tick_verifying()

    def tick_grace(self) -> None:
        if not self.lost:
            self.get_logger().info('localization recovered on its own; no action')
            self.set_state(self.IDLE)
            return
        if self.elapsed() < self.grace_sec:
            return
        if not self.enabled:
            self.set_state(self.IDLE)
            return

        now = time.monotonic()
        self.event_times = [t for t in self.event_times if now - t < self.event_window]
        if len(self.event_times) >= self.max_events:
            self.give_up(
                f'{self.event_window / 60:.0f}분 안에 {self.max_events}회 상실 - 반복되는 원인 확인 필요')
            return

        cutoff = self.lost_at - self.lead_sec
        older = [g for g in self.good_poses if g[0] <= cutoff]
        self.anchor = older[-1] if older else (self.good_poses[-1] if self.good_poses else None)
        if self.anchor is None:
            self.give_up('최근 정상 위치 기록 없음')
            return

        self.event_times.append(now)
        self.attempt = 0
        x, y, yaw = self.anchor[1]
        self.get_logger().warn(
            f'localization lost: auto recovery from good pose ({x:.2f}, {y:.2f}, '
            f'{math.degrees(yaw):.0f} deg) taken {now - self.anchor[0]:.1f}s ago')
        self.restart_fastlio()

    def restart_fastlio(self) -> None:
        self.attempt += 1
        self.old_pids = self.find_fastlio_pids()
        if not self.old_pids:
            self.give_up('FAST-LIO 프로세스를 찾지 못함')
            return
        self.get_logger().warn(
            f'restarting FAST-LIO (attempt {self.attempt}/{self.max_attempts}, pid {self.old_pids})')
        for pid in self.old_pids:
            try:
                os.kill(pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            except PermissionError as exc:
                self.give_up(f'FAST-LIO 종료 권한 없음({exc})')
                return
        self.set_state(self.RESTARTING)

    def find_fastlio_pids(self) -> List[int]:
        try:
            out = subprocess.run(
                ['pgrep', '-f', self.process_pattern],
                capture_output=True, text=True, timeout=2.0).stdout
        except (OSError, subprocess.TimeoutExpired):
            return []
        own = os.getpid()
        return [int(p) for p in out.split() if p.isdigit() and int(p) != own]

    def tick_restarting(self) -> None:
        pids = self.find_fastlio_pids()
        alive_old = [p for p in pids if p in self.old_pids]
        if alive_old and self.elapsed() > 3.0:
            for pid in alive_old:
                try:
                    os.kill(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        new_pids = [p for p in pids if p not in self.old_pids]
        if new_pids and self.last_fastlio_odom_time > self.state_since + 0.5:
            self.get_logger().info(f'new FAST-LIO (pid {new_pids}) is publishing /Odometry')
            self.set_state(self.SETTLING)
            return
        if self.elapsed() > self.restart_timeout:
            self.give_up(f'FAST-LIO 가 {self.restart_timeout:.0f}초 안에 다시 뜨지 않음')

    def tick_settling(self) -> None:
        if self.elapsed() < self.settle_sec:
            return
        seed = self.seed_pose()
        if seed is None:
            return
        self.publish_initial_pose(seed)
        self.set_state(self.VERIFYING)

    def seed_pose(self) -> Optional[Pose2D]:
        assert self.anchor is not None
        anchor_time, anchor_pose = self.anchor
        now = time.monotonic()
        if not self.wheel_poses or now - self.wheel_poses[-1][0] > 1.0:
            self.give_up('바퀴 오도메트리(/wheel/odom) 없음 - 그 사이 이동량을 알 수 없음')
            return None
        then = nearest(self.wheel_poses, anchor_time)
        if then is None or abs(then[0] - anchor_time) > 1.0:
            self.give_up('정상 위치 시점의 바퀴 오도메트리 기록 없음')
            return None
        delta = relative(then[1], self.wheel_poses[-1][1])
        moved = math.hypot(delta[0], delta[1])
        if moved > self.max_wheel_move or abs(delta[2]) > self.max_wheel_turn:
            self.give_up(
                f'상실 후 로봇이 {moved:.2f} m / {math.degrees(delta[2]):.0f} deg 움직임 '
                f'(자동 복구 한도 {self.max_wheel_move:.1f} m)')
            return None
        seed = compose(anchor_pose, delta)
        self.get_logger().warn(
            f'seeding /initialpose ({seed[0]:.2f}, {seed[1]:.2f}, {math.degrees(seed[2]):.0f} deg); '
            f'wheel moved {moved:.2f} m, {math.degrees(delta[2]):.1f} deg since good pose')
        return seed

    def publish_initial_pose(self, pose: Pose2D) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = pose[0]
        msg.pose.pose.position.y = pose[1]
        msg.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
        msg.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.06
        # reloc 가 바쁘면 1회 발행은 놓칠 수 있어 HMI 와 같이 3회 보낸다.
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initialpose_pub.publish(msg)

    def tick_verifying(self) -> None:
        if self.ready and not self.lost and self.elapsed() > 1.0:
            self.get_logger().warn(
                f'localization auto recovery succeeded (attempt {self.attempt}, '
                f'{time.monotonic() - self.lost_at:.1f}s after loss)')
            self.set_state(self.IDLE)
            return
        failed = self.lost or self.elapsed() > self.verify_timeout
        if not failed:
            return
        why = '다시 상실' if self.lost else f'{self.verify_timeout:.0f}초 안에 위치 매칭이 안 됨'
        if self.attempt >= self.max_attempts:
            self.give_up(f'{self.attempt}회 시도 모두 실패({why})')
            return
        self.get_logger().warn(f'auto recovery attempt {self.attempt} failed ({why}); retrying')
        self.restart_fastlio()


def main() -> None:
    rclpy.init()
    node = LocalizationRecovery()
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
