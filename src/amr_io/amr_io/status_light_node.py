#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
status_light_node

크레비스 GL-9089(MODBUS/TCP) + GT-225F(16점 싱크 출력)로 3색 상태등과 부저를
제어한다. 주행 상태를 하나의 램프 상태로 환산해서 출력 워드 전체를 주기적으로
덮어쓴다.

  대기(미션 없음) -> 청색       운행중 -> 녹색       에러 -> 적색 + 부저

대기 중 비상정지는 적색만 점등하고 부저는 울리지 않는다. 미션 수행 중
(mission_states, 기본 navigating)의 비상정지/이상은 적색과 부저를 함께 낸다.

미션 중의 에러 조건은 주행 실패 / 비상정지(HMI, 물리) / 전방 장애물 차단이다.

시퀀스의 중간 경유지에 도착해 작업 완료를 기다리는 동안은 멈춰 있어도 미션이
끝나지 않았으므로 운행중(녹색)을 유지한다. 서 있으므로 전방 장애물로는 적색이
되지 않는다. 마지막 스텝 도착 후 대기는 지금처럼 청색이다.

구독:
  /navigation_state         (std_msgs/String) idle|navigating|arrived|failed|canceled|estoped
  /emergency_stop           (std_msgs/Bool)   HMI 비상정지 (latched)
  /io/estop_engaged         (std_msgs/Bool)   물리 비상정지 버튼 (latched)
  /front_obstacle_blocked   (std_msgs/Bool)   전방 장애물 차단
  /call_queue               (std_msgs/String) 호출 관리자 상태 JSON (서빙 중 스텝 위치)

발행:
  /io/status_light          (std_msgs/String) 현재 적용 중인 램프 상태 (latched)

출력 워드는 GT-225F 가 유일한 출력 모듈일 때 0x0800 이다. 슬롯 구성이 다르면
연결 시 로그에 찍히는 GT 번호 목록을 보고 out_word 파라미터를 맞춘다.
"""

import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String

from amr_io.crevis_client import (
    LAMP_MASKS,
    OUTPUT_WORD_BASE,
    STATE_ERROR,
    STATE_IDLE,
    STATE_RUN,
    VENDOR_ID_CREVIS,
    CrevisClient,
    ModbusError,
    mask_for_state,
)

NAV_STATE_NAVIGATING = "navigating"
NAV_STATE_FAILED = "failed"
NAV_STATE_ESTOPPED = "estoped"
CALL_STATE_SERVING = "serving"

# 그 자체로 에러인 주행 상태. mission_states 에 포함시켰을 때만 적색이 된다.
NAV_ERROR_STATES = (NAV_STATE_FAILED, NAV_STATE_ESTOPPED)

GT_NUMBER_DO_16 = 0x225F


def latched_qos(depth=1):
    return QoSProfile(
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class StatusLightNode(Node):
    def __init__(self):
        super().__init__("status_light")

        self.declare_parameter("host", "192.168.1.31")
        self.declare_parameter("port", 502)
        self.declare_parameter("unit", 1)
        self.declare_parameter("timeout_sec", 0.5)
        self.declare_parameter("out_word", OUTPUT_WORD_BASE)
        self.declare_parameter("update_period_sec", 0.2)
        self.declare_parameter("reconnect_period_sec", 2.0)
        # 이 시간 안에 요청이 없으면 어댑터가 출력을 fault 값으로 강제한다.
        # 0 = 비활성. update_period 의 몇 배로 두어 일시적 지연에는 걸리지 않게 한다.
        self.declare_parameter("watchdog_ms", 2000)
        self.declare_parameter("buzzer_blink", False)
        self.declare_parameter("buzzer_blink_period_sec", 0.6)
        self.declare_parameter("obstacle_is_error", True)
        # 녹색/적색/부저를 낼 주행 상태. 여기에 없는 상태는 전부 청색 대기등이다.
        # 도착 후 작업(arrived)은 이동이 아니므로 기본에서 제외한다.
        self.declare_parameter("mission_states", ["navigating"])

        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        self.unit = int(self.get_parameter("unit").value)
        self.timeout = float(self.get_parameter("timeout_sec").value)
        self.out_word = int(self.get_parameter("out_word").value)
        self.update_period = float(self.get_parameter("update_period_sec").value)
        self.reconnect_period = float(self.get_parameter("reconnect_period_sec").value)
        self.watchdog_ms = int(self.get_parameter("watchdog_ms").value)
        self.buzzer_blink = bool(self.get_parameter("buzzer_blink").value)
        self.buzzer_blink_period = float(
            self.get_parameter("buzzer_blink_period_sec").value
        )
        self.obstacle_is_error = bool(self.get_parameter("obstacle_is_error").value)
        self.mission_states = set(self.get_parameter("mission_states").value or [])

        self.nav_state = "idle"
        self.estop_active = False
        self.io_estop_engaged = False
        self.obstacle_blocked = False
        self._mission_active = False
        self._waypoint_hold = False

        self.lamp_state = STATE_IDLE
        self._last_written_mask = None
        self._buzzer_on = True
        self._buzzer_toggle_at = 0.0
        self._next_connect_at = 0.0
        self._connect_failures = 0

        self.client = CrevisClient(self.host, self.port, self.unit, self.timeout)

        self.state_pub = self.create_publisher(String, "io/status_light", latched_qos())
        # 이후로는 값이 바뀔 때만 발행하므로, 늦게 붙는 구독자를 위해 초기값을
        # 한 번 내보내 둔다.
        self.state_pub.publish(String(data=self.lamp_state))

        self.create_subscription(String, "navigation_state", self._on_nav_state, 10)
        self.create_subscription(
            Bool, "emergency_stop", self._on_emergency_stop, latched_qos()
        )
        self.create_subscription(
            Bool, "io/estop_engaged", self._on_io_estop, latched_qos()
        )
        self.create_subscription(
            Bool, "front_obstacle_blocked", self._on_obstacle_blocked, 10
        )
        self.create_subscription(String, "call_queue", self._on_call_queue, 10)

        self.create_timer(self.update_period, self._on_timer)
        self.get_logger().info(
            "status_light -> %s:%d unit %d, out_word 0x%04X"
            % (self.host, self.port, self.unit, self.out_word)
        )

    # ------------------------------------------------------------------
    # 구독 콜백
    # ------------------------------------------------------------------
    def _on_nav_state(self, msg):
        self.nav_state = (msg.data or "idle").strip() or "idle"
        if self.nav_state in self.mission_states:
            self._mission_active = True
        elif (
            self.nav_state not in NAV_ERROR_STATES
            and not self.estop_active
            and not self.io_estop_engaged
        ):
            self._mission_active = False

    def _on_emergency_stop(self, msg):
        self.estop_active = bool(msg.data)
        if not self.estop_active and not self.io_estop_engaged:
            if self.nav_state not in self.mission_states:
                self._mission_active = False

    def _on_io_estop(self, msg):
        self.io_estop_engaged = bool(msg.data)
        if not self.io_estop_engaged and not self.estop_active:
            if self.nav_state not in self.mission_states:
                self._mission_active = False

    def _on_obstacle_blocked(self, msg):
        self.obstacle_blocked = bool(msg.data)

    def _on_call_queue(self, msg):
        try:
            data = json.loads(msg.data) if msg.data else {}
        except ValueError:
            data = {}
        step = data.get("step") if isinstance(data, dict) else None
        hold = False
        if data.get("state") == CALL_STATE_SERVING and isinstance(step, dict):
            try:
                hold = int(step.get("index", -1)) + 1 < int(step.get("total", 0))
            except (TypeError, ValueError):
                hold = False
        self._waypoint_hold = hold

    # ------------------------------------------------------------------
    # 상태 판정
    # ------------------------------------------------------------------
    def _resolve_state(self):
        # 비상정지는 주행 여부와 관계없이 적색으로 표시한다. 대기 중에는
        # _resolve_mask()가 부저를 제외하고 적색만 출력한다.
        if self.io_estop_engaged or self.estop_active:
            return STATE_ERROR
        if self._waypoint_hold and self.nav_state not in NAV_ERROR_STATES:
            return STATE_RUN
        if not self._mission_active:
            return STATE_IDLE
        if self.nav_state in NAV_ERROR_STATES:
            return STATE_ERROR
        if self.obstacle_is_error and self.obstacle_blocked:
            return STATE_ERROR
        return STATE_RUN

    def _resolve_mask(self, state, now):
        """상태를 출력 워드 값으로 바꾼다. 부저 단속음도 워드 전체를 다시 쓴다."""
        idle_estop = (
            state == STATE_ERROR
            and not self._mission_active
            and not self._waypoint_hold
            and (self.io_estop_engaged or self.estop_active)
        )
        if idle_estop:
            self._buzzer_on = False
            return mask_for_state(STATE_ERROR, buzzer=False)

        if state != STATE_ERROR or not self.buzzer_blink:
            self._buzzer_on = True
            return mask_for_state(state)

        if now >= self._buzzer_toggle_at:
            self._buzzer_on = not self._buzzer_on
            self._buzzer_toggle_at = now + self.buzzer_blink_period / 2.0
        return mask_for_state(state, buzzer=self._buzzer_on)

    # ------------------------------------------------------------------
    # 주기 처리
    # ------------------------------------------------------------------
    def _on_timer(self):
        now = self.get_clock().now().nanoseconds / 1e9

        state = self._resolve_state()
        if state != self.lamp_state:
            self.lamp_state = state
            self._buzzer_toggle_at = 0.0
            self.state_pub.publish(String(data=state))
            self.get_logger().info(
                "lamp %s (nav=%s estop=%s io_estop=%s blocked=%s)"
                % (
                    state,
                    self.nav_state,
                    self.estop_active,
                    self.io_estop_engaged,
                    self.obstacle_blocked,
                )
            )

        if not self.client.connected:
            if now < self._next_connect_at or not self._try_connect(now):
                return

        mask = self._resolve_mask(state, now)
        try:
            # 4비트를 한 트랜잭션에 덮어쓰기 때문에 두 색이 겹치는 순간이 없다.
            # 값이 같아도 매 주기 다시 쓰는 것은 워치독을 먹이기 위한 것이다.
            self.client.write_output_word(self.out_word, mask)
            self._last_written_mask = mask
        except (OSError, ModbusError) as exc:
            self.get_logger().error("output write failed: %s" % exc)
            self.client.close()
            self._last_written_mask = None
            self._next_connect_at = now + self.reconnect_period

    def _try_connect(self, now):
        try:
            self.client.connect()
        except OSError as exc:
            self._connect_failures += 1
            self._next_connect_at = now + self.reconnect_period
            # 장비가 없는 상태에서 로그가 도배되지 않게 처음과 이후 간헐적으로만 남긴다.
            if self._connect_failures == 1 or self._connect_failures % 30 == 0:
                self.get_logger().warn(
                    "connect to %s:%d failed (%d): %s"
                    % (self.host, self.port, self._connect_failures, exc)
                )
            return False

        self._connect_failures = 0
        self._log_identity()
        if self.watchdog_ms > 0:
            try:
                self.client.set_watchdog(self.watchdog_ms)
            except (OSError, ModbusError) as exc:
                self.get_logger().warn("watchdog setup failed: %s" % exc)
        return True

    def _log_identity(self):
        try:
            info = self.client.identity()
        except (OSError, ModbusError) as exc:
            self.get_logger().warn("identity read failed: %s" % exc)
            return

        slots = " ".join("0x%04X" % n for n in info["gt_numbers"])
        self.get_logger().info(
            "connected: fw %d.%02d, ip %s, out %d word(s) @ 0x%04X, slots [%s]"
            % (
                info["firmware"] >> 8,
                info["firmware"] & 0xFF,
                info["ip"],
                info["output_words"],
                info["output_start"],
                slots,
            )
        )
        if info["vendor_id"] != VENDOR_ID_CREVIS:
            self.get_logger().warn(
                "unexpected vendor id 0x%04X; is this a Crevis adapter?"
                % info["vendor_id"]
            )
        if info["gbus_status"] or info["modbus_status"]:
            self.get_logger().warn(
                "adapter reports modbus=0x%02X g-bus=0x%02X"
                % (info["modbus_status"], info["gbus_status"])
            )
        if GT_NUMBER_DO_16 not in info["gt_numbers"]:
            self.get_logger().warn(
                "GT-%04X (digital output) not found in slots; check out_word"
                % GT_NUMBER_DO_16
            )

    # ------------------------------------------------------------------
    def shutdown(self):
        """종료 시 상태등을 대기색으로 돌리고 부저를 끈다."""
        if self.client.connected:
            try:
                self.client.write_output_word(self.out_word, LAMP_MASKS[STATE_IDLE])
            except (OSError, ModbusError):
                pass
        self.client.close()


def main(args=None):
    rclpy.init(args=args)
    node = StatusLightNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C 나 런치 종료는 정상 종료로 처리한다.
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
