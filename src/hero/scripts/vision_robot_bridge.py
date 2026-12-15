#!/usr/bin/env python3
"""
vision_robot_bridge — AMR(Hero)와 비전 서버(apriltag_detect_v7_amr.py) 사이의 TCP 연동 ROS 노드.

비전 서버가 TCP 허브(포트 50000)이고, AMR 과 FAIRINO 로봇이 각각 클라이언트로 붙는다.
이 노드는 AMR 쪽 클라이언트다. (AMR_VISION_ROBOT_SEQUENCE.md 참고)

- navi.py 가 robot_work 노드에 도착하면 `trigger_robot_work` 서비스를 호출한다.
  이 노드는 work_job 에 따라 도킹 완료 신호를 보내고 완료 신호를 기다린다.
    pick_1 : "DOCK_DONE_FOR_PICK_1" -> "PICKING_DONE"  (예전 "pick" 도 Pick 1)
    pick_2 : "DOCK_DONE_FOR_PICK_2" -> "PICKING_DONE"
    place* : "DOCK_DONE_FOR_PLACE"  -> "PLACE_DONE"
    supply*: "SUPPLY"               -> "SUPPLY_DONE"
  "ERROR_TAG_NOT_FOUND" / "ERROR_NO_REFERENCE" 를 받으면 즉시 실패로 돌려준다.
  비전 서버가 모든 클라이언트에 뿌리는 오프셋 패킷("PICK_n,x,y,yaw")은 로그만 남긴다.
서비스:
  trigger_robot_work (std_srvs/Trigger)
    -> success=True, message="done" | success=False, message=상세

구독:
  robot_arm/work_job (std_msgs/String, latched)  다음에 수행할 작업 식별자.
    navi.py 가 경로 출발 시점에 발행한다. local_graph.json 노드의 work_job 이
    "pick", "place", "supply" 중 하나로 시작해야 한다 (예: "pick_1", "pick_2", "place_station3").
  robot_arm/gripper  (std_msgs/String)  HMI 수동 그리퍼 명령 "GRIPPER_OPEN"|"GRIPPER_CLOSE".
    그대로 한 줄로 보내고 완료는 기다리지 않는다. 작업 중에는 버린다.

발행:
  robot_arm/connected (std_msgs/Bool, latched)  비전 서버 연결 여부
  robot_arm/state     (std_msgs/String)          idle|picking|placing|supplying|done|error
"""

from __future__ import annotations

import queue
import socket
import threading
import time
from pathlib import Path
from typing import Optional, Tuple

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

try:
    import yaml
except ImportError:
    yaml = None  # type: ignore

DEFAULT_VISION_HOST = "127.0.0.1"
DEFAULT_VISION_PORT = 50000

MSG_DOCK_PICK_1 = "DOCK_DONE_FOR_PICK_1"
MSG_DOCK_PICK_2 = "DOCK_DONE_FOR_PICK_2"
MSG_DOCK_PLACE = "DOCK_DONE_FOR_PLACE"
MSG_PICK_DONE = "PICKING_DONE"
MSG_PLACE_DONE = "PLACE_DONE"
MSG_SUPPLY = "SUPPLY"
MSG_SUPPLY_DONE = "SUPPLY_DONE"
GRIPPER_COMMANDS = ("GRIPPER_OPEN", "GRIPPER_CLOSE")
ERROR_PREFIX = "ERROR_"


def _latched_qos(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


def _load_vision_config() -> dict:
    if yaml is None:
        return {}
    try:
        from ament_index_python.packages import get_package_share_directory

        cfg_path = Path(get_package_share_directory("hero")) / "config" / "robot_arm_tcp.yaml"
    except Exception:
        cfg_path = Path(__file__).resolve().parents[1] / "config" / "robot_arm_tcp.yaml"
    if not cfg_path.is_file():
        return {}
    with cfg_path.open("r", encoding="utf-8") as f:
        return (yaml.safe_load(f) or {}).get("vision", {}) or {}


def _is_offset_packet(line: str) -> bool:
    parts = line.split(",")
    if len(parts) == 4 and parts[0].upper().startswith("PICK_"):
        parts = parts[1:]
    if len(parts) != 3:
        return False
    try:
        for p in parts:
            float(p)
    except ValueError:
        return False
    return True


class VisionClient:
    """비전 서버 TCP 클라이언트. 끊기면 자동 재접속하고 수신 줄을 큐에 쌓는다."""

    def __init__(self, host: str, port: int, reconnect_sec: float, logger) -> None:
        self.host = host
        self.port = port
        self._reconnect_sec = reconnect_sec
        self._log = logger
        self._sock: Optional[socket.socket] = None
        self._send_lock = threading.Lock()
        self._lines: "queue.Queue[str]" = queue.Queue()
        self._running = False
        self._thread: Optional[threading.Thread] = None

    @property
    def connected(self) -> bool:
        return self._sock is not None

    def start(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        self._close()

    def _close(self) -> None:
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def _run(self) -> None:
        while self._running:
            try:
                sock = socket.create_connection((self.host, self.port), timeout=2.0)
            except OSError:
                time.sleep(self._reconnect_sec)
                continue
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            sock.settimeout(0.5)
            self._sock = sock
            self._log.info(f"비전 서버 연결됨: {self.host}:{self.port}")
            self._read_loop(sock)
            self._close()
            # 끊김을 대기 중인 작업에 알린다.
            self._lines.put("")
            if self._running:
                self._log.warn("비전 서버 연결 끊김 — 재접속 대기")
                time.sleep(self._reconnect_sec)

    def _read_loop(self, sock: socket.socket) -> None:
        buf = ""
        while self._running and self._sock is sock:
            try:
                data = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            if not data:
                return
            buf += data.decode("utf-8", errors="replace")
            buf = buf.replace("\r", "\n")
            while "\n" in buf:
                line, buf = buf.split("\n", 1)
                line = line.strip()
                if line:
                    self._lines.put(line)

    def clear(self) -> None:
        while True:
            try:
                self._lines.get_nowait()
            except queue.Empty:
                return

    def send_line(self, text: str) -> bool:
        with self._send_lock:
            sock = self._sock
            if sock is None:
                return False
            try:
                sock.sendall((text + "\n").encode("utf-8"))
            except OSError as exc:
                self._log.error(f"전송 오류: {exc}")
                self._close()
                return False
        return True

    def get_line(self, timeout: float) -> Optional[str]:
        """한 줄을 꺼낸다. 타임아웃이면 None, 연결 끊김이면 ""."""
        try:
            return self._lines.get(timeout=timeout)
        except queue.Empty:
            return None


class VisionRobotBridge(Node):
    def __init__(self) -> None:
        super().__init__("vision_robot_bridge")

        cfg = _load_vision_config()
        self.declare_parameter("host", str(cfg.get("host", DEFAULT_VISION_HOST)))
        self.declare_parameter("port", int(cfg.get("port", DEFAULT_VISION_PORT)))
        self.declare_parameter("reconnect_sec", float(cfg.get("reconnect_sec", 2.0)))
        self.declare_parameter("pick_timeout_sec", float(cfg.get("pick_timeout_sec", 240.0)))
        self.declare_parameter("place_timeout_sec", float(cfg.get("place_timeout_sec", 240.0)))
        self.declare_parameter("supply_timeout_sec", float(cfg.get("supply_timeout_sec", 240.0)))

        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        self._pick_timeout = float(self.get_parameter("pick_timeout_sec").value)
        self._place_timeout = float(self.get_parameter("place_timeout_sec").value)
        self._supply_timeout = float(self.get_parameter("supply_timeout_sec").value)

        self._client = VisionClient(
            self.host,
            self.port,
            float(self.get_parameter("reconnect_sec").value),
            self.get_logger(),
        )
        self._work_lock = threading.Lock()
        self._job = ""

        self._connected_pub = self.create_publisher(
            Bool, "robot_arm/connected", _latched_qos()
        )
        self._state_pub = self.create_publisher(String, "robot_arm/state", 10)

        cb_group = ReentrantCallbackGroup()
        self.create_subscription(
            String, "robot_arm/work_job", self._on_work_job, _latched_qos(),
            callback_group=cb_group,
        )
        self.create_subscription(
            String, "robot_arm/gripper", self._on_gripper, 10,
            callback_group=cb_group,
        )
        self._srv = self.create_service(
            Trigger, "trigger_robot_work", self._on_trigger, callback_group=cb_group
        )
        self.create_timer(1.0, self._publish_connected, callback_group=cb_group)

        self._client.start()
        self._publish_state("idle")
        self.get_logger().info(
            f"vision_robot_bridge up: vision {self.host}:{self.port}, "
            f"service 'trigger_robot_work'"
        )

    def _publish_connected(self) -> None:
        msg = Bool()
        msg.data = self._client.connected
        self._connected_pub.publish(msg)

    def _publish_state(self, state: str) -> None:
        msg = String()
        msg.data = state
        self._state_pub.publish(msg)

    def _on_work_job(self, msg: String) -> None:
        job = str(msg.data).strip()
        if job != self._job:
            self.get_logger().info(f"work job: '{self._job}' -> '{job}'")
        self._job = job

    def _on_gripper(self, msg: String) -> None:
        command = str(msg.data).strip().upper()
        if command not in GRIPPER_COMMANDS:
            self.get_logger().warn(f"gripper: 알 수 없는 명령 '{msg.data}' 무시")
            return
        if not self._work_lock.acquire(blocking=False):
            self.get_logger().warn(f"gripper: 로봇 작업 중이라 {command} 무시")
            return
        try:
            if self._client.send_line(command):
                self.get_logger().info(f"gripper 전송: {command}")
            else:
                self.get_logger().error(
                    f"gripper: 비전 서버 미연결로 {command} 전송 실패 ({self.host}:{self.port})"
                )
        finally:
            self._work_lock.release()

    def _resolve_action(self, job: str) -> Optional[Tuple[str, str, str, float]]:
        key = job.lower()
        if key.startswith("pick"):
            # "pick_2"/"pick2" 는 Pick 2, 그 외("pick", "pick_1")는 Pick 1.
            dock_msg = MSG_DOCK_PICK_2 if key[4:].lstrip("_- ").startswith("2") else MSG_DOCK_PICK_1
            return "picking", dock_msg, MSG_PICK_DONE, self._pick_timeout
        if key.startswith("place"):
            return "placing", MSG_DOCK_PLACE, MSG_PLACE_DONE, self._place_timeout
        if key.startswith("supply"):
            return "supplying", MSG_SUPPLY, MSG_SUPPLY_DONE, self._supply_timeout
        return None

    def _on_trigger(self, request, response):
        job = self._job
        action = self._resolve_action(job)
        if action is None:
            response.success = False
            response.message = (
                f"unknown work job '{job}' (local_graph.json work_job 은 pick*/place*/supply* 여야 함)"
            )
            self.get_logger().error(f"trigger_robot_work: {response.message}")
            self._publish_state("error")
            return response

        if not self._client.connected:
            response.success = False
            response.message = f"vision server not connected ({self.host}:{self.port})"
            self.get_logger().error(f"trigger_robot_work: {response.message}")
            self._publish_state("error")
            return response

        if not self._work_lock.acquire(blocking=False):
            response.success = False
            response.message = "robot busy (another work in progress)"
            self.get_logger().warn("trigger_robot_work: 이미 작업 중")
            return response

        state, request_msg, done_msg, timeout = action
        try:
            self._publish_state(state)
            ok, detail = self._run_exchange(request_msg, done_msg, timeout)
            response.success = ok
            response.message = "done" if ok else detail
            self._publish_state("done" if ok else "error")
            if ok:
                self.get_logger().info(f"robot work done (job={job})")
            else:
                self.get_logger().error(f"robot work 실패 (job={job}): {detail}")
            return response
        finally:
            self._work_lock.release()

    def _run_exchange(self, request_msg: str, done_msg: str, timeout: float) -> Tuple[bool, str]:
        # 이전 사이클에서 남은 중계 패킷이 이번 완료로 오인되지 않도록 비운다.
        self._client.clear()
        if not self._client.send_line(request_msg):
            return False, "send_failed"
        self.get_logger().info(f"전송: {request_msg} -> {done_msg} 대기 (최대 {timeout:.0f}s)")

        deadline = time.monotonic() + timeout
        while rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return False, f"timeout waiting {done_msg}"
            line = self._client.get_line(min(remaining, 1.0))
            if line is None:
                continue
            if line == "":
                return False, "vision server disconnected"
            upper = line.upper()
            if upper == done_msg:
                return True, line
            if upper.startswith(ERROR_PREFIX):
                return False, line
            if _is_offset_packet(line):
                self.get_logger().info(f"비전 오프셋 수신: {line}")
            else:
                self.get_logger().debug(f"무시: {line}")
        return False, "shutdown"

    def shutdown(self) -> None:
        self._client.stop()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionRobotBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
