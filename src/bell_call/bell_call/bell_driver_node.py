#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
bell_driver_node

USB로 연결된 Syscall RF 벨 수신기에서 신호를 읽어, Bell ID를 스테이션 이름으로
매핑한 뒤 /bell_event 로 발행한다. HMI 등록용으로 /bell_scan 도 낸다.

  /bell_event        "call:<station>" / "clear:<station>"
  /bell_scan         "ID|action|station"  (미등록이면 station 빈 값)
  /bell_scan_mode    True 동안은 호출을 내지 않고 스캔만 한다
  /bell_map_reload   저장한 bell_map.yaml 을 다시 읽는다

프로토콜 유지를 위해 A501->C501, A505->C505 ACK를 자동 응답한다.
USB를 뽑았다 꽂아도 자동 재연결한다.

매핑은 호기별 ~/.hero/bell_map.yaml 의 `bells:` 섹션(ID(hex) -> 스테이션 이름)에서
읽는다(bell_map_path 참고).
"""

import os

import rclpy
import yaml
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String

from bell_call import serial_io as sio
from bell_call.bell_map_path import ensure_local_bell_map


def _default_bell_map_path() -> str:
    try:
        return ensure_local_bell_map()
    except Exception:
        return ""


class BellDriverNode(Node):
    def __init__(self):
        super().__init__("bell_driver")

        self.declare_parameter("port", "")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("rtscts", False)
        self.declare_parameter("bell_map_file", _default_bell_map_path())
        self.declare_parameter("dedup_window_sec", 5.0)
        self.declare_parameter("reconnect_period_sec", 3.0)
        self.declare_parameter("poll_hz", 25.0)

        self.port = self.get_parameter("port").value
        self.baud = int(self.get_parameter("baud").value)
        self.rtscts = bool(self.get_parameter("rtscts").value)
        self.bell_map_file = self.get_parameter("bell_map_file").value
        self.dedup_window = float(self.get_parameter("dedup_window_sec").value)
        self.reconnect_period = float(self.get_parameter("reconnect_period_sec").value)
        poll_hz = float(self.get_parameter("poll_hz").value)

        self.bell_map = self._load_bell_map(self.bell_map_file)
        self.get_logger().info(f"벨 매핑 {len(self.bell_map)}건 로드: {self.bell_map}")
        # /bell_map_reload 를 놓쳐도(HMI 저장 때 스택이 꺼져 있었음 등) 삭제한
        # 벨이 계속 호출하지 않도록, 파일이 바뀌면 스스로 다시 읽는다.
        self._map_mtime = self._file_mtime(self.bell_map_file)
        self.create_timer(2.0, self._check_map_file)

        self.event_pub = self.create_publisher(String, "bell_event", 10)
        self.scan_pub = self.create_publisher(String, "bell_scan", 10)
        self._scan_mode_until = 0.0
        self.create_subscription(Bool, "bell_scan_mode", self._on_scan_mode, 10)
        self.create_subscription(Empty, "bell_map_reload", self._on_map_reload, 10)

        self.serial = sio.BellSerial(
            port=self.port, baud=self.baud, rtscts=self.rtscts,
            log=self.get_logger().info,
        )
        self.serial.connect()

        self._last_seen = {}      # (id, action) -> 마지막 처리 시각 (중복 제거)
        self._last_reconnect = 0.0

        self.create_timer(1.0 / max(poll_hz, 1.0), self._on_timer)
        self.get_logger().info("bell_driver 시작. /bell_event 로 호출 발행.")

    def _load_bell_map(self, path: str) -> dict:
        if not path or not os.path.exists(path):
            self.get_logger().warn(f"bell_map 파일 없음: {path} (매핑 비어있음)")
            return {}
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            bells = data.get("bells", {}) or {}
            # 키를 대문자 hex 문자열로 정규화
            return {str(k).upper().replace(" ", ""): str(v) for k, v in bells.items()}
        except Exception as e:
            self.get_logger().error(f"bell_map 로드 실패: {e}")
            return {}

    def _on_timer(self):
        now = self._now()

        if not self.serial.is_open():
            if now - self._last_reconnect >= self.reconnect_period:
                self._last_reconnect = now
                if self.serial.connect():
                    self.get_logger().info("수신기 재연결 성공")
            return

        for pkt in self.serial.poll():
            if sio.checksum(pkt[:-1]) != pkt[-1]:
                self.get_logger().warn(f"체크섬 오류 무시: {sio.hexstr(pkt)}")
                continue
            opt = sio.option_of(pkt)
            if opt == sio.OPT_A501:
                self.serial.write(sio.build_c501())     # 연결유지 응답 (미응답시 리셋)
            elif opt == sio.OPT_A505:
                self.serial.write(sio.build_ack())       # C505 ACK
                self._handle_bell(pkt, now)
            # A511 등은 무시

    def _handle_bell(self, pkt: bytes, now: float):
        info = sio.parse_a505(pkt)
        bell_id = info["id"]
        button = info["button"]

        if button in sio.BUTTON_CALL:
            action = "call"
        elif button in sio.BUTTON_CLEAR:
            action = "clear"
        else:
            self.get_logger().warn(f"알 수 없는 버튼 0x{button:02X} (ID {bell_id})")
            return

        # 버스트(같은 신호 반복) 중복 제거
        key = (bell_id, action)
        last = self._last_seen.get(key, -1e9)
        if now - last < self.dedup_window:
            return
        self._last_seen[key] = now

        station = self.bell_map.get(bell_id)
        scan = String()
        scan.data = f"{bell_id}|{action}|{station or ''}"
        self.scan_pub.publish(scan)

        if self._scan_mode_active(now):
            self.get_logger().info(
                f"벨 스캔 {action.upper()} ID {bell_id}"
                + (f" -> '{station}'" if station else " (미등록)")
            )
            return

        if station is None:
            self.get_logger().warn(
                f"매핑 안 된 벨 ID: {bell_id} (관리 탭에서 등록 필요)")
            return

        msg = String()
        msg.data = f"{action}:{station}"
        self.event_pub.publish(msg)
        self.get_logger().info(
            f"벨 {action.upper()} -> 스테이션 '{station}' (ID {bell_id})")

    def _scan_mode_active(self, now: float) -> bool:
        return now < self._scan_mode_until

    def _on_scan_mode(self, msg: Bool) -> None:
        if bool(msg.data):
            self._scan_mode_until = self._now() + 3.0
        else:
            self._scan_mode_until = 0.0

    def _on_map_reload(self, _msg: Empty) -> None:
        self._map_mtime = self._file_mtime(self.bell_map_file)
        self.bell_map = self._load_bell_map(self.bell_map_file)
        self.get_logger().info(f"벨 매핑 재로드 {len(self.bell_map)}건: {self.bell_map}")

    @staticmethod
    def _file_mtime(path: str):
        try:
            return os.stat(path).st_mtime
        except OSError:
            return None

    def _check_map_file(self) -> None:
        mtime = self._file_mtime(self.bell_map_file)
        if mtime == self._map_mtime:
            return
        self._map_mtime = mtime
        self.bell_map = self._load_bell_map(self.bell_map_file)
        self.get_logger().info(
            f"벨 매핑 파일 변경 감지, 재로드 {len(self.bell_map)}건: {self.bell_map}")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def destroy_node(self):
        try:
            self.serial.close()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BellDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
