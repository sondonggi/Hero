#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
md_monitor

/cmd_vel 지령과 MD200T 가 보고하는 실제 모터 RPM 을 나란히 찍어서, 좌우 바퀴가
지령대로 돌고 있는지 확인하는 진단 도구. 기대 RPM 은 md_robot_node 의
RobotSpeedToRPMSpeed() 와 같은 식으로 계산한다.

알람 없이 한쪽 모터의 실측 RPM 만 0 에 붙어 있으면 그 채널·그 방향의 CTRL
리미트 입력(DIR / START_STOP)이 GND 에서 떨어졌다는 뜻이다. USE_LIMIT_SW=1
이면 드라이버는 해당 방향만 막고 반대 방향은 그대로 허용한다.

GATE DROP / GATE OK 줄이 그 판정 결과다. 바퀴를 띄워놓고 회전 지령을 준
채로 하네스를 흔들어보면 어느 가닥이 불량인지 특정할 수 있다.

사용 예:
    ./md_monitor.py
    ./md_monitor.py --rate 10 --duration 60
"""

import argparse
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from md.msg import MdRobotMsg1

# md_robot_node/robot.cpp 와 동일한 상수
VELOCITY_CONSTANT_VALUE = 9.5492743  # 60 / (2*pi)

# USE_LIMIT_SW=1 일 때 모터별 방향 허가 입력이 걸리는 CTRL(DSUB-26) 핀.
# 어느 부호가 어느 핀인지는 모터 장착 방향에 달려있어 후보 둘을 같이 찍는다.
GATE_PINS = {
    1: "#2 DIR1(BROWN) / #4 START_STOP1(MAGENTA)",
    2: "#16 DIR2(BROWN) / #17 START_STOP2(MAGENTA)",
}

STATE_BITS = [
    (0, "ALARM"),
    (1, "CTRL_FAIL"),
    (2, "OVER_VOLT"),
    (3, "OVER_TEMP"),
    (4, "OVER_LOAD"),
    (5, "HALL_FAIL"),
    (6, "INV_VEL"),
    (7, "STALL"),
]


def stamp(when):
    """md_robot_node 의 [IO] 로그와 대조할 수 있게 벽시계 시각을 쓴다."""
    return time.strftime("%H:%M:%S", time.localtime(when)) + ".%03d" % (when % 1 * 1000)


def decode_state(value):
    flags = [name for bit, name in STATE_BITS if value >> bit & 1]
    return ",".join(flags) if flags else "-"


class MdMonitor(Node):
    def __init__(self, args):
        super().__init__("md_monitor")
        self.wheel_radius = args.wheel_radius
        self.wheel_separation = args.wheel_length
        self.reduction = args.reduction
        self.max_rpm = args.maxrpm

        self.drive_rpm = args.gate_rpm
        self.zero_rpm = args.gate_zero
        self.hold = args.gate_time

        self.linear = 0.0
        self.angular = 0.0
        self.msg = None

        # 모터별 게이트 판정 상태: 멈춰있기 시작한 시각, 차단 보고 여부, 누적 이벤트
        self.stuck_since = {1: None, 2: None}
        self.gate_down = {1: False, 2: False}
        self.events = []

        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(MdRobotMsg1, "md_robot_message1", self._on_robot_msg, 10)
        self.create_timer(1.0 / args.rate, self._on_timer)

        print(
            "%-12s %6s %6s | %6s %6s | %6s %6s | %10s %10s | %s"
            % ("wallclock", "v", "w", "expL", "expR", "actM1", "actM2",
               "posM1", "posM2", "state")
        )
        self.t0 = time.time()

    def _on_cmd_vel(self, msg):
        self.linear = msg.linear.x
        self.angular = msg.angular.z

    def _on_robot_msg(self, msg):
        self.msg = msg

    def _expected_rpm(self):
        half = self.angular * self.wheel_separation / 2.0
        scale = VELOCITY_CONSTANT_VALUE / self.wheel_radius * self.reduction

        def clamp(value):
            return max(-self.max_rpm, min(self.max_rpm, value))

        return (
            int(clamp((self.linear - half) * scale)),
            int(clamp((self.linear + half) * scale)),
        )

    def _check_gate(self, motor, expected, actual, state, pos, now):
        """지령은 살아있는데 알람 없이 RPM 이 0 이면 방향 게이트가 떨어진 것."""
        blocked = (
            abs(expected) >= self.drive_rpm
            and abs(actual) <= self.zero_rpm
            and state == 0
        )
        if not blocked:
            if self.gate_down[motor]:
                print(
                    ">>> GATE OK    %s  m%d 복구 (%.1fs 만에)"
                    % (stamp(now), motor, now - self.stuck_since[motor]),
                    flush=True,
                )
            self.stuck_since[motor] = None
            self.gate_down[motor] = False
            return

        if self.stuck_since[motor] is None:
            self.stuck_since[motor] = now
        elif not self.gate_down[motor] and now - self.stuck_since[motor] >= self.hold:
            self.gate_down[motor] = True
            sign = "정방향(+)" if expected > 0 else "역방향(-)"
            self.events.append((stamp(now), motor, sign, pos))
            print(
                ">>> GATE DROP  %s  m%d %s 차단 (지령 %+d, 실측 %+d, pos=%d, 알람 없음)"
                % (stamp(now), motor, sign, expected, actual, pos),
                flush=True,
            )

    def _on_timer(self):
        if self.msg is None:
            return
        exp_l, exp_r = self._expected_rpm()
        now = time.time()
        self._check_gate(1, exp_l, self.msg.motor1_rpm, self.msg.motor1_state,
                         self.msg.motor1_pos, now)
        self._check_gate(2, exp_r, self.msg.motor2_rpm, self.msg.motor2_state,
                         self.msg.motor2_pos, now)
        print(
            "%-12s %6.2f %6.2f | %6d %6d | %6d %6d | %10d %10d | m1=%s m2=%s"
            % (
                stamp(now),
                self.linear,
                self.angular,
                exp_l,
                exp_r,
                self.msg.motor1_rpm,
                self.msg.motor2_rpm,
                self.msg.motor1_pos,
                self.msg.motor2_pos,
                decode_state(self.msg.motor1_state),
                decode_state(self.msg.motor2_state),
            ),
            flush=True,
        )


def main(argv=None):
    parser = argparse.ArgumentParser(description="MD200T 좌우 RPM 지령/실측 비교")
    parser.add_argument("--wheel-radius", type=float, default=0.090)
    parser.add_argument("--wheel-length", type=float, default=0.584)
    parser.add_argument("--reduction", type=float, default=4.33)
    parser.add_argument("--maxrpm", type=float, default=700)
    parser.add_argument("--rate", type=float, default=5.0)
    parser.add_argument("--duration", type=float, default=0.0, help="0=무한")
    parser.add_argument("--gate-rpm", type=float, default=20.0,
                        help="이 RPM 이상을 지령했는데 안 돌면 차단으로 본다")
    parser.add_argument("--gate-zero", type=float, default=5.0,
                        help="실측 RPM 이 이 값 이하면 정지로 본다")
    parser.add_argument("--gate-time", type=float, default=0.5,
                        help="이 시간 이상 지속돼야 차단으로 보고한다(초)")
    args = parser.parse_args(argv)

    rclpy.init()
    node = MdMonitor(args)
    try:
        if args.duration > 0:
            end = time.time() + args.duration
            while rclpy.ok() and time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.events:
            print("\n=== 게이트 차단 %d 회 ===" % len(node.events))
            print("  차단 시점의 pos 값이 매번 비슷하면 위치 기반 소프트 리미트다.")
            for at, motor, sign, pos in node.events:
                print("  %s  m%d %s  pos=%d" % (at, motor, sign, pos))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
