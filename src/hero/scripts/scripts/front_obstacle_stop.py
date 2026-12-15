#!/usr/bin/env python3
"""Front obstacle stop gate for cmd_vel.

Subscribes:
  /cmd_vel           (geometry_msgs/Twist) raw velocity command (자동)
  /cmd_vel_manual    (geometry_msgs/Twist) 수동 조그 명령 (HMI/조종기)
  /drive_mode        (std_msgs/String)     auto|manual (latched)
  /scan              (sensor_msgs/LaserScan) front obstacle source
  /io/estop_engaged  (std_msgs/Bool)       물리 비상정지 버튼 (amr_io/estop)
  /emergency_stop    (std_msgs/Bool)       HMI 비상정지 (latched)
  /localization_hold (std_msgs/Bool)       위치 점수 일시정지 (미션은 유지)

Publishes:
  /cmd_vel_safe (geometry_msgs/Twist)  gated velocity command to motor driver

If an obstacle is detected in the forward sector within the configured stop
distance, the robot is brought to a FULL stop (forward, rotation and reverse
are all zeroed). When the obstacle clears (hysteresis distance), the original
cmd_vel is forwarded again so the robot resumes on its own.

물리 비상정지도 같은 방식으로 여기서 막는다. 장애물 차단과 달리 제자리
회전 예외가 없어 어떤 명령도 통과시키지 않으며, 버튼을 떼면 원래 cmd_vel
이 다시 흐르므로 주행이 스스로 이어진다.

수동 모드에서는 /cmd_vel 을 버리고 /cmd_vel_manual 만 통과시킨다. 물리·HMI
비상정지만 막고, 장애물과 위치 상실은 보지 않는다(빼내야 하는 상황이므로).
조그는 누르고 있는 동안 계속 들어와야 하며, manual_command_timeout_sec 동안
끊기면 즉시 0 을 낸다(VNC 에서 버튼 뗌 이벤트가 유실돼도 멈추도록).
"""

from __future__ import annotations

import json
import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String


def _latched_qos(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class FrontObstacleStop(Node):
    def __init__(self) -> None:
        super().__init__("front_obstacle_stop")

        self.declare_parameter("stop_distance_m", 0.5)
        self.declare_parameter("clear_distance_m", 0.5)
        self.declare_parameter("front_angle_deg", 90.0)
        self.declare_parameter("min_valid_range_m", 0.12)
        self.declare_parameter("command_timeout_sec", 0.5)
        self.declare_parameter("stop_publish_hz", 20.0)
        self.declare_parameter("clear_scan_count", 3)
        # 좁은구역처럼 전방각이 작을 때, 차단 해제 판정만 더 넓은 각으로 본다.
        # 요 흔들림으로 장애물이 ±전방각 밖으로 잠깐 나가 차단이 풀리며 전진하는
        # 것을 막는다.
        self.declare_parameter("clear_angle_margin_deg", 20.0)
        # 정지 구역(±전방각)은 비었는데 넓힌 가장자리에만 물체가 남은 경우,
        # 이 시간까지만 차단을 유지한다. 가장자리의 측벽·랙은 차단을 걸지
        # 않는데 해제만 영원히 막아서, 장애물이 사라져도 출발하지 못했다.
        self.declare_parameter("clear_margin_hold_sec", 2.0)
        self.declare_parameter("min_clear_hysteresis_m", 0.05)
        self.declare_parameter("narrow_clear_scan_count", 8)
        # /scan 은 base_link 원점이지만, 거리/각도는 "라이다 기준"으로 재야
        # 라이다 앞 50cm 물체가 정확히 0.5m 로 잡힌다. 라이다는 base_link 보다
        # +x 로 0.269m, y 로 -0.175m 장착(lidar_sensor_f.xacro,
        # imu_to_base_x=-0.269, imu_to_base_y=0.175 와 일치).
        self.declare_parameter("lidar_offset_x_m", 0.269)
        self.declare_parameter("lidar_offset_y_m", -0.175)
        # 라이다 각도 영점 보정. 로봇 정면 물체가 +10도로 보이면 +10을 입력하며,
        # 계산된 라이다 각도에서 이 값을 빼 정면을 0도로 맞춘다.
        self.declare_parameter("lidar_yaw_offset_deg", 0.0)
        # 제자리 회전(전진성분 거의 0, 회전성분만)은 좁은 통로에서 정렬할 때
        # 측벽 때문에 막히면 영영 못 빠져나오므로, 차단 중이라도 통과시킨다.
        # 회전은 장애물 쪽으로 다가가지 않으므로 안전하다.
        self.declare_parameter("allow_rotate_in_place", True)
        self.declare_parameter("rotate_in_place_lin_eps", 0.03)
        self.declare_parameter("rotate_in_place_ang_min", 0.05)
        self.declare_parameter("manual_max_linear", 0.3)
        self.declare_parameter("manual_max_angular", 0.2)
        self.declare_parameter("manual_command_timeout_sec", 0.25)
        # 출력(cmd_vel_safe) 선속도가 커질 때만 적용하는 가속 한계. 장애물·비상정지
        # 해제나 재출발 순간 RPP 가 내던 속도로 튀어 나가지 않게 한다. 감속은 즉시.
        # 시작값은 모터 불감대를 넘는 최소 속도라 0 에서 바로 올라간다.
        self.declare_parameter("linear_accel_limit", 0.18)
        self.declare_parameter("linear_start_vel", 0.15)

        self.stop_distance = float(self.get_parameter("stop_distance_m").value)
        self.clear_distance = float(self.get_parameter("clear_distance_m").value)
        self.front_angle = math.radians(float(self.get_parameter("front_angle_deg").value))
        self.normal_stop_distance = self.stop_distance
        self.normal_clear_distance = self.clear_distance
        self.normal_front_angle = self.front_angle
        self.min_valid_range = float(self.get_parameter("min_valid_range_m").value)
        self.command_timeout = float(self.get_parameter("command_timeout_sec").value)
        stop_publish_hz = float(self.get_parameter("stop_publish_hz").value)
        self.normal_clear_scan_count = int(self.get_parameter("clear_scan_count").value)
        self.clear_scan_count = self.normal_clear_scan_count
        self.clear_angle_margin = math.radians(
            float(self.get_parameter("clear_angle_margin_deg").value)
        )
        self.clear_margin_hold = float(
            self.get_parameter("clear_margin_hold_sec").value
        )
        self.min_clear_hysteresis = float(
            self.get_parameter("min_clear_hysteresis_m").value
        )
        self.narrow_clear_scan_count = int(
            self.get_parameter("narrow_clear_scan_count").value
        )
        self.lidar_offset_x = float(self.get_parameter("lidar_offset_x_m").value)
        self.lidar_offset_y = float(self.get_parameter("lidar_offset_y_m").value)
        self.lidar_yaw_offset = math.radians(
            float(self.get_parameter("lidar_yaw_offset_deg").value)
        )
        self.allow_rotate_in_place = bool(self.get_parameter("allow_rotate_in_place").value)
        self.rotate_lin_eps = float(self.get_parameter("rotate_in_place_lin_eps").value)
        self.rotate_ang_min = float(self.get_parameter("rotate_in_place_ang_min").value)
        self.manual_max_linear = abs(float(self.get_parameter("manual_max_linear").value))
        self.manual_max_angular = abs(float(self.get_parameter("manual_max_angular").value))
        self.manual_timeout = float(self.get_parameter("manual_command_timeout_sec").value)
        self.linear_accel_limit = abs(float(self.get_parameter("linear_accel_limit").value))
        self.linear_start_vel = abs(float(self.get_parameter("linear_start_vel").value))
        self._last_out_linear = 0.0
        self._last_out_time = time.time()
        self.zone_mode = "normal"
        self._apply_distance_hysteresis()

        self.cmd_pub = self.create_publisher(Twist, "cmd_vel_safe", 10)
        self.blocked_pub = self.create_publisher(Bool, "front_obstacle_blocked", 10)
        self.distance_pub = self.create_publisher(Float32, "front_obstacle_distance", 10)
        # 라이다 기준 최근접 장애물 방향(도). 0=정면, +좌, -우. HMI 상단 표시에 사용.
        # 장애물이 없으면 distance=-1.0 으로 발행해 HMI 가 "없음"을 알 수 있게 한다.
        self.angle_pub = self.create_publisher(Float32, "front_obstacle_angle", 10)

        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)
        # HMI "장애물 감지 사용안함" 토글. False 면 게이트가 통과만 시킨다(감지 끔).
        # latched 로 받아 HMI 가 먼저 켜져 있어도 마지막 상태를 받는다.
        self.detection_enabled = True
        self.create_subscription(
            Bool, "obstacle_detection_enabled", self._on_detection_enabled,
            _latched_qos(),
        )
        # navi 가 좁은 구역 ON/OFF 노드 도착 시 JSON 프로파일을 latched 로 발행한다.
        # OFF 메시지는 mode=normal 이며 시작 당시의 일반 구역 파라미터로 복구한다.
        self.create_subscription(
            String, "obstacle_zone_profile", self._on_zone_profile, _latched_qos()
        )
        # 물리 비상정지. amr_io/estop 이 크레비스 DI 를 읽어 발행하며, 통신이
        # 끊긴 동안에도 정지 측으로 발행한다. 여기서는 받은 값을 그대로 믿는다.
        self.estop_engaged = False
        self.create_subscription(
            Bool, "io/estop_engaged", self._on_estop_engaged, _latched_qos()
        )
        # 위치 점수가 나쁠 때의 일시정지. 비상정지와 같이 속도를 모두 막지만
        # 미션은 취소하지 않는다. 해제되면 마지막 cmd_vel 을 다시 통과시킨다.
        self.localization_hold = False
        self.create_subscription(
            Bool, "localization_hold", self._on_localization_hold, _latched_qos()
        )
        # HMI 비상정지. navi 가 미션을 유지한 채 멈추지만, 수동 모드에서는 navi
        # 명령이 여기서 버려지므로 게이트가 직접 막아야 한다.
        self.hmi_estop = False
        self.create_subscription(
            Bool, "emergency_stop", self._on_hmi_estop, _latched_qos()
        )
        # 운전 모드. latched 라 게이트가 respawn 돼도 수동 모드를 이어받는다.
        self.manual_mode = False
        self.last_manual_cmd = Twist()
        self.last_manual_time = 0.0
        self.create_subscription(
            String, "drive_mode", self._on_drive_mode, _latched_qos()
        )
        self.create_subscription(
            Twist, "cmd_vel_manual", self._on_cmd_vel_manual, 10
        )

        self.blocked = False
        self.nearest_front: Optional[float] = None
        self.nearest_clear: Optional[float] = None
        self.clear_count = 0
        self._margin_only_since: Optional[float] = None
        self.last_cmd = Twist()
        self.last_cmd_time = 0.0
        self.last_blocked_log = False
        self._last_state_publish = 0.0

        period = 1.0 / max(stop_publish_hz, 1.0)
        self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f"front obstacle stop(LiDAR-relative): distance={self.stop_distance:.2f}m "
            f"clear={self.clear_distance:.2f}m "
            f"angle=+/-{math.degrees(self.front_angle):.1f}deg "
            f"lidar_offset=({self.lidar_offset_x:.2f},{self.lidar_offset_y:.2f}) "
            f"yaw_offset={math.degrees(self.lidar_yaw_offset):+.1f}deg"
        )

    def _apply_distance_hysteresis(self) -> None:
        """정지거리와 해제거리가 너무 가까우면 차단이 깜빡여 전진한다."""
        min_clear = self.stop_distance + max(self.min_clear_hysteresis, 0.0)
        if self.clear_distance < min_clear:
            self.clear_distance = min_clear

    def _clear_angle(self) -> float:
        # 차단 중 해제 판정은 전방각보다 넓게 본다(좁은구역 요 흔들림 대비).
        return min(math.pi, self.front_angle + max(self.clear_angle_margin, 0.0))

    def _publish_blocked_state(self) -> None:
        state_msg = Bool()
        state_msg.data = self.blocked
        self.blocked_pub.publish(state_msg)
        self._last_state_publish = time.time()

    def _publish_cmd(self, msg: Twist) -> None:
        now = time.time()
        dt = min(max(now - self._last_out_time, 0.0), 0.1)
        self._last_out_time = now
        v = msg.linear.x
        last = self._last_out_linear
        if self.linear_accel_limit > 0.0 and abs(v) > 1e-6:
            base = abs(last) if v * last > 0.0 else 0.0
            allowed = max(
                base + self.linear_accel_limit * dt,
                min(abs(v), self.linear_start_vel),
            )
            if abs(v) > allowed:
                # 선속도와 각속도를 같은 비율로 줄여 RPP 가 의도한 곡률을 유지한다.
                scale = allowed / abs(v)
                limited = Twist()
                limited.linear.x = v * scale
                limited.angular.z = msg.angular.z * scale
                msg = limited
        self._last_out_linear = msg.linear.x
        self.cmd_pub.publish(msg)

    def _estopped(self) -> bool:
        return self.estop_engaged or self.hmi_estop

    def _manual_cmd(self, msg: Twist) -> Twist:
        if self._estopped():
            return Twist()
        cmd = Twist()
        cmd.linear.x = max(-self.manual_max_linear, min(self.manual_max_linear, msg.linear.x))
        cmd.angular.z = max(-self.manual_max_angular, min(self.manual_max_angular, msg.angular.z))
        return cmd

    def _filtered_cmd(self, msg: Twist) -> Twist:
        # 비상정지가 최우선이다. 장애물 차단과 달리 제자리 회전도 허용하지 않고
        # 모든 성분을 0 으로 만든다.
        if self._estopped() or self.localization_hold:
            return Twist()
        if not self.detection_enabled or not self.blocked:
            return msg
        # 제자리 회전(전진성분 거의 0 + 회전성분 있음)은 통과시킨다. 좁은 통로에서
        # 정렬 회전이 측벽 때문에 막히면 빠져나오지 못하기 때문이며, 회전은
        # 장애물 쪽으로 전진하지 않으므로 안전하다. 단, 전진성분은 0으로 막는다.
        if (
            self.allow_rotate_in_place
            and abs(msg.linear.x) <= self.rotate_lin_eps
            and abs(msg.angular.z) >= self.rotate_ang_min
        ):
            rotate_only = Twist()
            rotate_only.angular.z = msg.angular.z
            return rotate_only
        # 그 외(전진/전진+회전 등)는 완전 정지. 장애물이 사라지면(clear_distance
        # 초과) 원래 명령을 다시 통과시킨다.
        return Twist()

    def _on_estop_engaged(self, msg: Bool) -> None:
        engaged = bool(msg.data)
        if engaged == self.estop_engaged:
            return
        self.estop_engaged = engaged
        if engaged:
            # 지령을 기다리지 않고 즉시 0 을 내보낸다.
            self._publish_cmd(Twist())
            self.get_logger().warn("EMERGENCY STOP: cmd_vel gate closed")
        else:
            self.get_logger().info("emergency stop released: cmd_vel gate open")

    def _on_hmi_estop(self, msg: Bool) -> None:
        engaged = bool(msg.data)
        if engaged == self.hmi_estop:
            return
        self.hmi_estop = engaged
        if engaged:
            self._publish_cmd(Twist())
            self.get_logger().warn("HMI EMERGENCY STOP: cmd_vel gate closed")
        else:
            self.get_logger().info("HMI emergency stop released: cmd_vel gate open")

    def _on_drive_mode(self, msg: String) -> None:
        manual = (msg.data or "").strip().lower() == "manual"
        if manual == self.manual_mode:
            return
        self.manual_mode = manual
        # 모드가 바뀌는 순간 이전 출처의 명령이 이어지지 않게 비우고 멈춘다.
        self.last_manual_cmd = Twist()
        self.last_manual_time = 0.0
        self.last_cmd = Twist()
        self.last_cmd_time = 0.0
        self._publish_cmd(Twist())
        self.get_logger().warn(
            "drive mode MANUAL: /cmd_vel ignored, /cmd_vel_manual "
            f"(<= {self.manual_max_linear:.2f} m/s, {self.manual_max_angular:.2f} rad/s)"
            if manual
            else "drive mode AUTO: /cmd_vel_manual ignored"
        )

    def _on_cmd_vel_manual(self, msg: Twist) -> None:
        try:
            if not self.manual_mode:
                return
            self.last_manual_cmd = msg
            self.last_manual_time = time.time()
            self._publish_cmd(self._manual_cmd(msg))
        except Exception as exc:
            self._log_callback_error("cmd_vel_manual", exc)

    def _on_localization_hold(self, msg: Bool) -> None:
        held = bool(msg.data)
        if held == self.localization_hold:
            return
        self.localization_hold = held
        if held:
            self._publish_cmd(Twist())
            self.get_logger().warn("localization hold: cmd_vel gate closed")
        else:
            self.get_logger().info("localization hold released: cmd_vel gate open")

    def _on_detection_enabled(self, msg: Bool) -> None:
        enabled = bool(msg.data)
        if enabled == self.detection_enabled:
            return
        self.detection_enabled = enabled
        if not enabled:
            # 감지를 끄면 즉시 차단 해제해 정지 상태를 풀어준다.
            self.blocked = False
            self.clear_count = 0
            state_msg = Bool()
            state_msg.data = False
            self.blocked_pub.publish(state_msg)
            self.get_logger().warn("obstacle detection DISABLED by HMI (pass-through)")
        else:
            self.get_logger().info("obstacle detection ENABLED by HMI")

    def _on_zone_profile(self, msg: String) -> None:
        try:
            profile = json.loads(msg.data or "{}")
            if not isinstance(profile, dict):
                raise ValueError("profile must be a JSON object")
            mode = str(profile.get("mode", "normal")).strip().lower()
            if mode == "normal":
                stop_distance = self.normal_stop_distance
                clear_distance = self.normal_clear_distance
                front_angle = self.normal_front_angle
                clear_scans = self.normal_clear_scan_count
            elif mode == "narrow":
                stop_distance = float(profile["stop_distance_m"])
                clear_distance = float(profile["clear_distance_m"])
                angle_deg = float(profile["front_angle_deg"])
                if stop_distance <= 0.0:
                    raise ValueError("stop_distance_m must be positive")
                if clear_distance < stop_distance:
                    raise ValueError("clear_distance_m must be >= stop_distance_m")
                if angle_deg <= 0.0 or angle_deg > 180.0:
                    raise ValueError("front_angle_deg must be in (0, 180]")
                front_angle = math.radians(angle_deg)
                clear_scans = max(
                    self.narrow_clear_scan_count, self.normal_clear_scan_count
                )
            else:
                raise ValueError(f"unknown mode '{mode}'")

            if "lidar_yaw_offset_deg" in profile:
                yaw_offset_deg = float(profile["lidar_yaw_offset_deg"])
                if yaw_offset_deg < -180.0 or yaw_offset_deg > 180.0:
                    raise ValueError("lidar_yaw_offset_deg must be in [-180, 180]")
                self.lidar_yaw_offset = math.radians(yaw_offset_deg)

            was_blocked = self.blocked
            self.zone_mode = mode
            self.stop_distance = stop_distance
            self.clear_distance = clear_distance
            self.front_angle = front_angle
            self.clear_scan_count = int(clear_scans)
            self._apply_distance_hysteresis()
            # 구역 전환 직후 바로 해제되지 않게 유지. 이미 막혀 있거나
            # 최근접이 새 정지거리 안이면 차단을 유지/재적용한다.
            self.clear_count = 0
            if (
                was_blocked
                or (
                    self.nearest_front is not None
                    and self.nearest_front <= self.stop_distance
                )
            ):
                self.blocked = True
            if self.blocked != was_blocked:
                self._publish_blocked_state()
            self.get_logger().warn(
                f"obstacle zone {mode.upper()}: stop={self.stop_distance:.2f}m "
                f"clear={self.clear_distance:.2f}m "
                f"angle=+/-{math.degrees(self.front_angle):.1f}deg "
                f"clear_angle=+/-{math.degrees(self._clear_angle()):.1f}deg "
                f"yaw_offset={math.degrees(self.lidar_yaw_offset):+.1f}deg "
                f"blocked={self.blocked}"
            )
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            self.get_logger().error(f"invalid obstacle_zone_profile ignored: {exc}")

    def _on_cmd_vel(self, msg: Twist) -> None:
        try:
            if self.manual_mode:
                return
            self.last_cmd = msg
            self.last_cmd_time = time.time()
            self._publish_cmd(self._filtered_cmd(msg))
        except Exception as exc: 
            self._log_callback_error("cmd_vel", exc)

    def _on_scan(self, msg: LaserScan) -> None:
        try:
            self._process_scan(msg)
        except Exception as exc:
            self._log_callback_error("scan", exc)

    def _log_callback_error(self, where: str, exc: Exception) -> None:
        self.get_logger().error(
            f"{where} callback error (ignored to keep gate alive): {exc}",
            throttle_duration_sec=5.0,
        )

    def _process_scan(self, msg: LaserScan) -> None:
        # /scan 은 base_link 원점이다. 각 빔을 base_link 좌표로 펼친 뒤
        # 원점을 라이다 위치로 옮겨서(라이다 기준) 거리/각도를 다시 계산한다.
        # 이렇게 하면 "라이다 정면 0.5m" 가 그대로 stop_distance 와 비교된다.
        nearest: Optional[float] = None
        nearest_angle: float = 0.0
        nearest_clear: Optional[float] = None
        stop_angle = self.front_angle
        clear_angle = self._clear_angle()
        lo_x = self.lidar_offset_x
        lo_y = self.lidar_offset_y
        for index, distance in enumerate(msg.ranges):
            if not math.isfinite(distance):
                continue
            if distance < msg.range_min or distance > msg.range_max:
                continue

            # base_link 좌표
            angle_b = msg.angle_min + index * msg.angle_increment
            x = distance * math.cos(angle_b)
            y = distance * math.sin(angle_b)

            # 라이다 기준 좌표(원점 이동) + 라이다 전진방향(+x) 기준 각도/거리
            dx = x - lo_x
            dy = y - lo_y
            range_l = math.hypot(dx, dy)
            if range_l < self.min_valid_range:
                continue
            # 정면 물체에서 측정된 각도를 영점 보정값으로 빼서 0도로 맞춘다.
            angle_l = math.atan2(dy, dx) - self.lidar_yaw_offset
            angle_l = math.atan2(math.sin(angle_l), math.cos(angle_l))
            abs_angle = abs(angle_l)

            if abs_angle <= clear_angle:
                if nearest_clear is None or range_l < nearest_clear:
                    nearest_clear = range_l

            if abs_angle > stop_angle:
                continue

            if nearest is None or range_l < nearest:
                nearest = range_l
                nearest_angle = angle_l

        self.nearest_front = nearest
        self.nearest_clear = nearest_clear
        self._update_blocked_state(nearest, nearest_clear)

        # 디버깅용: 전방 최근접 거리와 차단 상태를 1초마다 출력한다.
        self.get_logger().info(
            f"front nearest={nearest:.2f}m @{math.degrees(nearest_angle):+.0f}deg "
            f"clear_near={nearest_clear if nearest_clear is not None else float('inf'):.2f}m "
            f"blocked={self.blocked} mode={self.zone_mode}"
            if nearest is not None
            else (
                f"front nearest=inf "
                f"clear_near={nearest_clear if nearest_clear is not None else float('inf'):.2f}m "
                f"blocked={self.blocked} mode={self.zone_mode}"
            ),
            throttle_duration_sec=1.0,
        )

        # HMI 상단 표시용: 거리/방향을 항상 발행한다(없으면 distance=-1.0).
        distance_msg = Float32()
        distance_msg.data = float(nearest) if nearest is not None else -1.0
        self.distance_pub.publish(distance_msg)
        angle_msg = Float32()
        angle_msg.data = math.degrees(nearest_angle) if nearest is not None else 0.0
        self.angle_pub.publish(angle_msg)

    def _update_blocked_state(
        self,
        nearest: Optional[float],
        nearest_clear: Optional[float],
    ) -> None:
        if not self.detection_enabled:
            self.blocked = False
            self.clear_count = 0
            return

        previous = self.blocked

        if self.blocked:
            # 해제는 더 넓은 clear 각의 최근접으로 판정한다. stop 각 밖으로
            # 잠깐 빠진 장애물 때문에 바로 전진하지 않게 한다. 단 stop 각이
            # 비어 있고 가장자리에만 남은 상태는 clear_margin_hold 까지만 막는다.
            front_clear = nearest is None or nearest > self.clear_distance
            margin_clear = nearest_clear is None or nearest_clear > self.clear_distance
            now = time.time()
            if front_clear and not margin_clear:
                if self._margin_only_since is None:
                    self._margin_only_since = now
                if now - self._margin_only_since >= self.clear_margin_hold:
                    margin_clear = True
            else:
                self._margin_only_since = None
            if front_clear and margin_clear:
                self.clear_count += 1
                self.blocked = self.clear_count < self.clear_scan_count
                if not self.blocked and self._margin_only_since is not None:
                    self.get_logger().info(
                        f"front sector clear for {self.clear_margin_hold:.1f}s; "
                        f"releasing despite edge object at {nearest_clear:.2f}m"
                    )
            else:
                self.clear_count = 0
                self.blocked = True
            if not self.blocked:
                self._margin_only_since = None
        else:
            self.blocked = nearest is not None and nearest <= self.stop_distance
            if self.blocked:
                self.clear_count = 0

        if self.blocked != previous:
            self._publish_blocked_state()
            if self.blocked:
                distance = nearest if nearest is not None else -1.0
                self.get_logger().warn(
                    f"front obstacle detected: {distance:.2f}m, stopping"
                )
            else:
                self.get_logger().info("front obstacle cleared, resuming cmd_vel")

    def _on_timer(self) -> None:
        try:
            # 상태가 바뀔 때만 보내면 한 번 놓친 False 때문에 navi 가 계속
            # 막힌 줄 알고 서 있을 수 있어, 주기적으로 다시 보낸다.
            if time.time() - self._last_state_publish >= 1.0:
                self._publish_blocked_state()
            if self._estopped():
                self._publish_cmd(Twist())
                return

            if self.manual_mode:
                if time.time() - self.last_manual_time > self.manual_timeout:
                    self._publish_cmd(Twist())
                return

            if self.localization_hold:
                self._publish_cmd(Twist())
                return

            if time.time() - self.last_cmd_time > self.command_timeout:
                self._publish_cmd(Twist())
                return

            if self.blocked:
                self._publish_cmd(self._filtered_cmd(self.last_cmd))
        except Exception as exc:
            self._log_callback_error("timer", exc)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontObstacleStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_cmd(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
