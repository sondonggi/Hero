#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
estop_node

크레비스 GL-9089(MODBUS/TCP) + GT-12DF(16점 디지털 입력)로 물리 비상정지
버튼을 읽는다. 배선은 NC 접점이라 평상시 입력이 ON 이고, 버튼을 누르거나
선이 끊어지면 off 가 된다. 즉 off = 정지다.

  DI0 ON  -> 정상 (주행 허용)
  DI0 off -> 비상정지 (버튼 눌림 또는 단선)

어댑터와 통신이 끊겨 입력을 읽을 수 없는 상태도 비상정지로 본다. 그렇지
않으면 "통신 두절 = 비상정지 무력화" 가 되기 때문이다.

발행:
  /io/estop_engaged  (std_msgs/Bool)      비상정지 여부 (latched)
  /cmd_vel_safe      (geometry_msgs/Twist) 정지 중 영속도 (독립 정지 경로)

cmd_vel_safe 를 직접 쓰는 이유는 안전 게이트(front_obstacle_stop)가 죽거나
꺼져 있어도 정지가 성립하게 하기 위해서다. 게이트도 같은 토픽에 0 을 쓰므로
두 발행자가 겹쳐도 명령은 항상 0 이라 충돌하지 않는다.

이 노드는 주행을 멈추기만 하고 미션을 취소하지 않는다. 취소까지 원하면 HMI
의 /emergency_stop 을 쓴다. 버튼을 떼면 navi 가 같은 구간을 다시 보내 작업을
이어간다.
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool

from amr_io.crevis_client import INPUT_BIT_BASE, CrevisClient, ModbusError

GT_NUMBER_DI_16 = 0x12DF


def latched_qos(depth=1):
    return QoSProfile(
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class EstopNode(Node):
    def __init__(self):
        super().__init__("estop")

        self.declare_parameter("host", "192.168.1.31")
        self.declare_parameter("port", 502)
        self.declare_parameter("unit", 1)
        self.declare_parameter("timeout_sec", 0.3)
        self.declare_parameter("channel", 0)
        self.declare_parameter("poll_period_sec", 0.05)
        self.declare_parameter("reconnect_period_sec", 1.0)
        # 접점이 off 일 때 정지로 볼지 여부. NC 배선(기본)은 off 가 정지다.
        self.declare_parameter("active_low", True)
        # 읽기 실패가 이 시간을 넘기면 정지로 간주한다. 순간적인 패킷 유실로
        # 주행이 끊기지 않을 만큼만 짧게 둔다.
        self.declare_parameter("fault_grace_sec", 0.3)
        # 해제 판정에만 적용하는 연속 일치 횟수. 채터링으로 풀렸다 걸렸다 하는
        # 것을 막는다. 정지 판정은 한 번만 읽혀도 즉시 건다.
        self.declare_parameter("release_debounce_count", 2)
        self.declare_parameter("publish_zero_cmd", True)

        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        self.unit = int(self.get_parameter("unit").value)
        self.timeout = float(self.get_parameter("timeout_sec").value)
        self.channel = int(self.get_parameter("channel").value)
        self.poll_period = float(self.get_parameter("poll_period_sec").value)
        self.reconnect_period = float(self.get_parameter("reconnect_period_sec").value)
        self.active_low = bool(self.get_parameter("active_low").value)
        self.fault_grace = float(self.get_parameter("fault_grace_sec").value)
        self.release_debounce = max(
            1, int(self.get_parameter("release_debounce_count").value)
        )
        self.publish_zero_cmd = bool(self.get_parameter("publish_zero_cmd").value)

        # 확정되기 전까지는 정지 측으로 둔다. 기동 직후 입력을 못 읽은 상태에서
        # 주행이 허용되면 안 된다.
        self.engaged = True
        self._release_streak = 0
        self._last_ok_time = None
        self._next_connect_at = 0.0
        self._connect_failures = 0
        self._fault_logged = False

        self.client = CrevisClient(self.host, self.port, self.unit, self.timeout)

        self.estop_pub = self.create_publisher(Bool, "io/estop_engaged", latched_qos())
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel_safe", 10)

        self.estop_pub.publish(Bool(data=True))
        self.create_timer(self.poll_period, self._on_timer)
        self.get_logger().info(
            "estop -> %s:%d unit %d, DI%d (%s), poll %.0f ms"
            % (
                self.host,
                self.port,
                self.unit,
                self.channel,
                "off=정지" if self.active_low else "ON=정지",
                self.poll_period * 1000.0,
            )
        )

    # ------------------------------------------------------------------
    # I/O
    # ------------------------------------------------------------------
    def _read_input(self):
        """DI 한 비트를 읽어 bool 로 준다. 읽지 못하면 None."""
        if not self.client.connected:
            now = self._now()
            if now < self._next_connect_at or not self._try_connect(now):
                return None
        try:
            bits = self.client.read_discrete_inputs(INPUT_BIT_BASE + self.channel, 1)
        except (OSError, ModbusError) as exc:
            self.get_logger().error(
                "DI%d read failed: %s" % (self.channel, exc),
                throttle_duration_sec=2.0,
            )
            self.client.close()
            self._next_connect_at = self._now() + self.reconnect_period
            return None
        return bool(bits[0])

    def _try_connect(self, now):
        try:
            self.client.connect()
        except OSError as exc:
            self._connect_failures += 1
            self._next_connect_at = now + self.reconnect_period
            if self._connect_failures == 1 or self._connect_failures % 30 == 0:
                self.get_logger().warn(
                    "connect to %s:%d failed (%d): %s"
                    % (self.host, self.port, self._connect_failures, exc)
                )
            return False

        self._connect_failures = 0
        self._log_identity()
        return True

    def _log_identity(self):
        try:
            info = self.client.identity()
        except (OSError, ModbusError) as exc:
            self.get_logger().warn("identity read failed: %s" % exc)
            return

        self.get_logger().info(
            "connected: fw %d.%02d, ip %s, in %d word(s), slots [%s]"
            % (
                info["firmware"] >> 8,
                info["firmware"] & 0xFF,
                info["ip"],
                info["input_words"],
                " ".join("0x%04X" % n for n in info["gt_numbers"]),
            )
        )
        if GT_NUMBER_DI_16 not in info["gt_numbers"]:
            self.get_logger().warn(
                "GT-%04X (digital input) not found in slots; check channel"
                % GT_NUMBER_DI_16
            )

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ------------------------------------------------------------------
    # 판정
    # ------------------------------------------------------------------
    def _resolve_engaged(self, value, now):
        """입력값(읽기 실패는 None)을 비상정지 여부로 환산한다."""
        if value is None:
            # 통신이 끊긴 동안은 마지막 정상 판정을 유예시간까지만 유지한다.
            if self._last_ok_time is None:
                return True
            if now - self._last_ok_time > self.fault_grace:
                if not self._fault_logged:
                    self.get_logger().error(
                        "I/O 통신 두절 %.1fs -> 비상정지로 간주한다"
                        % (now - self._last_ok_time)
                    )
                    self._fault_logged = True
                return True
            return self.engaged

        self._last_ok_time = now
        self._fault_logged = False

        pressed = (not value) if self.active_low else value
        if pressed:
            # 정지는 지연 없이 즉시 건다.
            self._release_streak = 0
            return True

        # 해제는 연속으로 같은 값이 읽혀야 인정한다.
        self._release_streak += 1
        if self._release_streak >= self.release_debounce:
            return False
        return self.engaged

    def _on_timer(self):
        now = self._now()
        engaged = self._resolve_engaged(self._read_input(), now)

        if engaged != self.engaged:
            self.engaged = engaged
            self.estop_pub.publish(Bool(data=engaged))
            if engaged:
                self.get_logger().warn("EMERGENCY STOP engaged (DI%d)" % self.channel)
            else:
                self.get_logger().info(
                    "emergency stop released (DI%d), 주행 재개" % self.channel
                )

        if self.engaged and self.publish_zero_cmd:
            # 게이트가 죽어 있어도 정지가 성립하도록 직접 0 을 쓴다.
            self.cmd_pub.publish(Twist())

    # ------------------------------------------------------------------
    def shutdown(self):
        if self.publish_zero_cmd and rclpy.ok():
            self.cmd_pub.publish(Twist())
        self.client.close()


def main(args=None):
    rclpy.init(args=args)
    node = EstopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except _rclpy.RCLError:
        # 어댑터가 죽어 있으면 타이머가 소켓 타임아웃만큼 블로킹된다. 그 사이
        # SIGTERM 이 들어오면 컨텍스트가 먼저 내려가 spin 이 이 예외로 빠진다.
        # 종료 중이 아니라면 진짜 오류이므로 그대로 올린다.
        if rclpy.ok():
            raise
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
