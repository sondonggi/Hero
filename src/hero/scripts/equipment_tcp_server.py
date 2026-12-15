#!/usr/bin/env python3
"""
equipment_tcp_server — 설비 ↔ AMR 무선 소켓 통신 (AMR_SOCKET_PROTOCOL_SPECIFICATION v1.0).

AMR 이 TCP 서버(포트 9000)로 대기하고 설비 PC(192.168.0.20)가 클라이언트로 접속한다.
메시지는 UTF-8 Flat JSON 한 줄("\n")이다. 설정: config/equipment_tcp.yaml

  설비 -> AMR : HEARTBEAT        -> HEARTBEAT_ACK 즉시 회신
                SUPPLY_REQ       -> SUPPLY_ACK(OK/NG) 즉시 회신, OK 면 호출벨과 같은
                                    경로(bell_event "call:<station>")로 시퀀스 시작
                SUPPLY_DONE_ACK  -> 해당 reqId 완료 알림 재전송 중지
  AMR  -> 설비: SUPPLY_DONE      로봇 SUPPLY 작업이 끝나면(또는 실패/취소 시) 전송,
                                 ACK 없으면 2초 간격 최대 3회 재전송, 그래도 없거나
                                 단선이면 보관했다가 설비 재접속 직후 다시 보낸다.

SUPPLY_DONE 결과:
  robot_arm/state supplying -> done   : OK   0000
  robot_arm/state supplying -> error  : NG   E102 TRANSFER_FAILED
  미션이 공급 없이 사라짐(대기열에도 없음): 마지막 navigation_state 로
      failed E101 / estoped E103 / 그 외(취소 등) E104
  (주행 실패·비상정지로 미션이 대기열에 보류된 동안은 재개될 수 있으므로 기다린다)

구독: call_queue, navigation_state, robot_arm/state, equipment/tx(원문 한 줄 전송, 시험용)
발행: bell_event, equipment/rx(설비 원문 한 줄), equipment/connected(latched)
"""

from __future__ import annotations

import json
import os
import socket
import sys
import threading
import time
from collections import OrderedDict
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String

try:
    import yaml
except ImportError:
    yaml = None  # type: ignore

PROTOCOL_VER = "1.0"
MAX_LINE_BYTES = 4096
HISTORY_SIZE = 100
CALL_MANAGER_STALE_SEC = 3.0     # call_queue 가 이보다 오래 안 오면 call_manager 미동작
MISSION_START_TIMEOUT_SEC = 10.0  # 접수 후 이 안에 미션이 call_queue 에 안 보이면 실패

OK_CODE = "0000"
E_BUSY = "E001"
E_INVALID_STATION = "E002"
E_INVALID_MATERIAL = "E003"
E_NAVIGATION_FAILED = "E101"
E_TRANSFER_FAILED = "E102"
E_AMR_ALARM = "E103"
E_CANCELED = "E104"
E_UNSUPPORTED_CMD = "E901"
E_INVALID_FORMAT = "E902"
E_INTERNAL = "E999"


def _latched_qos(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


def _load_config() -> dict:
    if yaml is None:
        return {}
    candidates = []
    try:
        from ament_index_python.packages import get_package_share_directory

        candidates.append(Path(get_package_share_directory("hero")) / "config" / "equipment_tcp.yaml")
    except Exception:
        pass
    candidates.append(Path(__file__).resolve().parents[1] / "config" / "equipment_tcp.yaml")
    for path in candidates:
        if path.is_file():
            with path.open("r", encoding="utf-8") as f:
                return yaml.safe_load(f) or {}
    return {}


def _dumps(msg: dict) -> str:
    return json.dumps(msg, ensure_ascii=False, separators=(",", ":"))


def _enable_keepalive(sock: socket.socket) -> None:
    # Wi-Fi 가 끊겨도 TCP 는 스스로 알아채지 못하므로 약 11초 안에 끊김을 감지하게 한다.
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    for opt, value in (("TCP_KEEPIDLE", 5), ("TCP_KEEPINTVL", 2), ("TCP_KEEPCNT", 3)):
        if hasattr(socket, opt):
            sock.setsockopt(socket.IPPROTO_TCP, getattr(socket, opt), value)


class EquipmentTcpServer(Node):
    def __init__(self) -> None:
        super().__init__("equipment_tcp_server")

        cfg = _load_config()
        amr = cfg.get("amr", {}) or {}
        eq = cfg.get("equipment", {}) or {}
        proto = cfg.get("protocol", {}) or {}
        self.declare_parameter("bind_ip", str(amr.get("bind_ip", "0.0.0.0")))
        self.declare_parameter("port", int(amr.get("port", 9000)))
        self.declare_parameter("amr_id", str(amr.get("amr_id", "AMR_01")))
        self.declare_parameter("equipment_ip", str(eq.get("ip", "192.168.0.20")))
        self.declare_parameter("accept_any_source", bool(cfg.get("accept_any_source", False)))
        self.declare_parameter("ack_timeout_sec", float(proto.get("ack_timeout_sec", 2.0)))
        self.declare_parameter("max_retries", int(proto.get("max_retries", 3)))
        self.declare_parameter("heartbeat_timeout_sec", float(proto.get("heartbeat_timeout_sec", 6.0)))
        self.declare_parameter(
            "state_file", str(cfg.get("state_file", "~/.hero/equipment_supply_state.json"))
        )

        self.bind_ip = str(self.get_parameter("bind_ip").value)
        self.port = int(self.get_parameter("port").value)
        self.amr_id = str(self.get_parameter("amr_id").value)
        self.equipment_ip = str(self.get_parameter("equipment_ip").value)
        self.accept_any_source = bool(self.get_parameter("accept_any_source").value)
        self.ack_timeout = float(self.get_parameter("ack_timeout_sec").value)
        self.max_retries = int(self.get_parameter("max_retries").value)
        self.hb_timeout = float(self.get_parameter("heartbeat_timeout_sec").value)
        self.state_file = os.path.expanduser(str(self.get_parameter("state_file").value))

        # (eqpId, portId) -> station. 기본은 HMI 시퀀스 탭이 local_graph.json 의
        # "tcp_requests" 로 저장한 매핑이고, yaml stations 는 거기 없을 때만 쓰는 예비값.
        self.stations = {
            (str(s.get("eqp_id", "")), str(s.get("port_id", ""))): str(s.get("station", ""))
            for s in (cfg.get("stations") or [])
            if isinstance(s, dict) and s.get("station")
        }
        self.materials = {str(m) for m in (cfg.get("materials") or [])}

        # 연결
        self._sock_lock = threading.Lock()
        self._client: socket.socket | None = None
        self._server: socket.socket | None = None
        self._running = True
        self._last_rx = 0.0

        # 프로토콜 상태 (self._lock 으로 보호)
        self._lock = threading.RLock()
        self._active: dict | None = None             # 진행 중 공급 요청
        self._history: "OrderedDict[str, dict]" = OrderedDict()  # reqId -> SUPPLY_DONE
        self._pending: list[dict] = []               # ACK 대기 SUPPLY_DONE
        self._supplying = False
        self._call_queue: dict = {}
        self._call_queue_at = 0.0
        self._last_nav = "idle"
        self._peer = ""
        self._last_hb_at = 0.0
        self._last_done: dict | None = None
        # 현재 접속 중에 끝난 reqId. 설비는 재부팅하면 reqId 번호를 처음부터 다시 쓰므로
        # "이미 끝난 요청" 중복 판정은 같은 접속 안에서 끝난 요청에만 적용한다.
        self._done_this_conn: set[str] = set()
        # HMI 통신 탭용: 송수신/이벤트 한 줄씩(equipment/log), 1초 주기 요약(equipment/status)
        self._log_pub = self.create_publisher(String, "equipment/log", 100)
        self._status_pub = self.create_publisher(String, "equipment/status", _latched_qos())
        self._load_state()

        self._rx_pub = self.create_publisher(String, "equipment/rx", 10)
        self._bell_pub = self.create_publisher(String, "bell_event", 10)
        self._connected_pub = self.create_publisher(Bool, "equipment/connected", _latched_qos())
        self.create_subscription(String, "equipment/tx", self._on_raw_tx, 10)
        self.create_subscription(String, "call_queue", self._on_call_queue, 10)
        self.create_subscription(String, "navigation_state", self._on_nav_state, 10)
        self.create_subscription(String, "robot_arm/state", self._on_robot_state, 10)
        self.create_timer(0.2, self._tick)
        self.create_timer(1.0, self._publish_connected)
        self.create_timer(1.0, self._publish_status)

        # 바인드 실패(포트 사용 중 등)면 main 이 종료 코드 1 로 끝내고 launch respawn 이 다시 띄운다.
        self.bind_failed = not self._bind()
        if self.bind_failed:
            return
        threading.Thread(target=self._accept_loop, daemon=True).start()
        mapping = self._request_map("SUPPLY_REQ")
        self.get_logger().info(
            f"equipment_tcp_server up: {self.bind_ip}:{self.port} 에서 설비({self.equipment_ip}) 접속 대기, "
            f"amrId={self.amr_id}, SUPPLY_REQ 매핑={ {f'{k[0]}/{k[1]}': v for k, v in mapping.items()} }"
        )
        if not mapping:
            self.get_logger().warn(
                "SUPPLY_REQ 매핑이 없어 모든 요청이 E002 로 거절됩니다. HMI 시퀀스 탭에서 TCP 요청을 연결하세요."
            )

    # ------------------------------------------------------------------ 매핑
    def _graph_path(self) -> str | None:
        env = os.environ.get("HERO_LOCAL_GRAPH")
        if env:
            return env
        try:
            from ament_index_python.packages import get_package_share_directory

            return os.path.join(get_package_share_directory("hero"), "config", "local_graph.json")
        except Exception:
            return None

    def _request_map(self, cmd: str, quiet: bool = False) -> dict:
        """(eqpId, portId) -> station. HMI 저장이 바로 반영되도록 매번 local_graph.json 을 읽는다."""
        mapping = dict(self.stations)
        path = self._graph_path()
        if not path:
            return mapping
        try:
            with open(path, "r", encoding="utf-8") as f:
                graph = json.load(f)
        except (OSError, ValueError) as e:
            if not quiet:
                self.get_logger().warn(f"local_graph.json 읽기 실패({path}): {e}; yaml 매핑만 사용")
            return mapping
        requests = graph.get("tcp_requests") if isinstance(graph, dict) else None
        for station, req in (requests.items() if isinstance(requests, dict) else []):
            if isinstance(req, dict) and str(req.get("cmd", "")) == cmd:
                mapping[(str(req.get("eqpId", "")), str(req.get("portId", "")))] = str(station)
        return mapping

    # ------------------------------------------------------------------ 모니터링
    def _log(self, direction: str, text: str, level: str = "info") -> None:
        """direction: rx(설비->AMR) | tx(AMR->설비) | event."""
        out = String()
        out.data = _dumps({"t": time.time(), "dir": direction, "level": level, "text": text})
        self._log_pub.publish(out)

    def _event(self, text: str, level: str = "info") -> None:
        # rclpy 로거는 같은 호출 위치에서 심각도를 바꾸면 ValueError 를 내므로 레벨별로 따로 부른다.
        if level == "error":
            self.get_logger().error(text)
        elif level == "warn":
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        self._log("event", text, level)

    def _publish_status(self) -> None:
        now = time.monotonic()
        with self._lock:
            act = dict(self._active) if self._active else None
            if act is not None:
                act["supplying"] = self._supplying
            pending = len(self._pending)
            parked = sum(1 for p in self._pending if p["parked"])
            last_done = self._last_done
        mapping = self._request_map("SUPPLY_REQ", quiet=True)
        status = {
            "connected": self.connected,
            "peer": self._peer if self.connected else "",
            "listen": f"{self.bind_ip}:{self.port}",
            "equipment_ip": self.equipment_ip,
            "amr_id": self.amr_id,
            "last_rx_age": round(now - self._last_rx, 1) if self.connected and self._last_rx else None,
            "last_hb_age": round(now - self._last_hb_at, 1) if self._last_hb_at else None,
            "hb_timeout": self.hb_timeout,
            "active": act,
            "pending": pending,
            "parked": parked,
            "last_done": last_done,
            "mapping": {f"{k[0]}/{k[1]}": v for k, v in mapping.items()},
        }
        out = String()
        out.data = _dumps(status)
        self._status_pub.publish(out)

    # ------------------------------------------------------------------ 연결
    @property
    def connected(self) -> bool:
        return self._client is not None

    def _bind(self) -> bool:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            server.bind((self.bind_ip, self.port))
        except OSError as exc:
            self._event(f"TCP 바인드 실패 {self.bind_ip}:{self.port}: {exc}", "error")
            server.close()
            return False
        server.listen(2)
        server.settimeout(1.0)
        self._server = server
        return True

    def _accept_loop(self) -> None:
        server = self._server
        while self._running:
            try:
                sock, (src_ip, src_port) = server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            if not self.accept_any_source and src_ip != self.equipment_ip:
                self._event(f"설비가 아닌 곳에서 접속해 끊음: {src_ip}:{src_port}", "warn")
                sock.close()
                continue
            _enable_keepalive(sock)
            sock.settimeout(0.5)
            with self._sock_lock:
                old, self._client = self._client, sock
            if old is not None:
                # 설비가 재접속하면 끊긴 줄 모르고 남아 있던 이전 연결을 정리한다.
                self._event("설비 재접속: 이전 연결을 닫습니다", "warn")
                self._close(old)
            self._last_rx = time.monotonic()
            self._peer = f"{src_ip}:{src_port}"
            self._event(f"설비 접속됨: {src_ip}:{src_port}")
            self._publish_connected()
            with self._lock:
                self._done_this_conn.clear()
                # 보관 중인 미확인 SUPPLY_DONE 은 재접속 직후 즉시 다시 보낸다.
                for p in self._pending:
                    p.update(sends=0, last_sent=0.0, parked=False)
            threading.Thread(target=self._read_loop, args=(sock,), daemon=True).start()

    def _read_loop(self, sock: socket.socket) -> None:
        buf = b""
        while self._running and self._client is sock:
            try:
                data = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            self._last_rx = time.monotonic()
            buf += data.replace(b"\r", b"\n")
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                if raw.strip():
                    self._on_line(raw.strip())
            if len(buf) > MAX_LINE_BYTES:
                self._event(f"구분자 없이 {len(buf)} 바이트 수신 (최대 4KB) — 버림", "error")
                buf = b""
        self._drop_client(sock, "설비 연결 끊김 — 재접속 대기")

    def _drop_client(self, sock: socket.socket, reason: str) -> None:
        with self._sock_lock:
            was_active = self._client is sock
            if was_active:
                self._client = None
        self._close(sock)
        if was_active:
            self._event(reason, "warn")
            self._publish_connected()
            self._publish_status()

    def _send(self, msg: dict) -> bool:
        line = _dumps(msg)
        with self._sock_lock:
            sock = self._client
            if sock is None:
                return False
            try:
                sock.sendall((line + "\n").encode("utf-8"))
            except OSError as exc:
                self._event(f"설비 전송 실패: {exc}", "error")
                return False
        self._log("tx", line)
        if msg.get("cmd") != "HEARTBEAT_ACK":
            self.get_logger().info(f"AMR -> 설비: {line}")
        return True

    # ------------------------------------------------------------------ 수신 처리
    def _on_line(self, raw: bytes) -> None:
        text = raw.decode("utf-8", errors="replace")
        out = String()
        out.data = text
        self._rx_pub.publish(out)
        self._log("rx", text)
        if len(raw) > MAX_LINE_BYTES:
            self._event(f"4KB 초과 메시지 버림 ({len(raw)} 바이트)", "error")
            return
        try:
            msg = json.loads(text)
        except ValueError:
            self._event(f"[E902] JSON 파싱 오류, 무시: {text}", "error")
            return
        if not isinstance(msg, dict):
            self._event(f"[E902] JSON 객체가 아님, 무시: {text}", "error")
            return
        cmd = str(msg.get("cmd", ""))
        if cmd != "HEARTBEAT":
            self.get_logger().info(f"설비 -> AMR: {text}")

        if cmd == "HEARTBEAT":
            self._last_hb_at = time.monotonic()
            self._send({"ver": PROTOCOL_VER, "cmd": "HEARTBEAT_ACK",
                        "eqpId": str(msg.get("eqpId", "")), "result": "OK"})
        elif cmd == "SUPPLY_REQ":
            self._on_supply_req(msg)
        elif cmd == "SUPPLY_DONE_ACK":
            self._on_supply_done_ack(msg)
        else:
            self._event(f"[E901] 지원하지 않는 cmd '{cmd}', 무시", "error")

    def _supply_ack(self, req_id: str, ok: bool, code: str, text: str) -> None:
        self._send({"ver": PROTOCOL_VER, "cmd": "SUPPLY_ACK", "reqId": req_id,
                    "amrId": self.amr_id if ok else "", "result": "OK" if ok else "NG",
                    "errCode": code, "msg": text})

    def _on_supply_req(self, msg: dict) -> None:
        req_id = msg.get("reqId")
        if not isinstance(req_id, str) or not req_id:
            self._event("[E902] SUPPLY_REQ 에 reqId 없음, 무시", "error")
            return
        if str(msg.get("ver", "")) != PROTOCOL_VER:
            self._supply_ack(req_id, False, E_UNSUPPORTED_CMD, f"Unsupported ver {msg.get('ver')}")
            return
        missing = [k for k in ("eqpId", "portId", "matCode", "qty") if k not in msg]
        if missing:
            self._supply_ack(req_id, False, E_INVALID_FORMAT, f"Missing field: {','.join(missing)}")
            return

        with self._lock:
            # 중복 수신: 진행 중이면 접수만 재회신, 이미 끝났으면 기존 결과 재전송
            if self._active is not None and self._active["reqId"] == req_id:
                self._supply_ack(req_id, True, OK_CODE, "Accepted (duplicate)")
                return
            if req_id in self._history and req_id in self._done_this_conn:
                self._event(f"이미 완료된 reqId '{req_id}' 재수신 — SUPPLY_DONE 재전송")
                self._queue_done(self._history[req_id])
                return
            reused = req_id in self._history

            eqp_id, port_id = str(msg["eqpId"]), str(msg["portId"])
            station = self._request_map("SUPPLY_REQ").get((eqp_id, port_id))
            if not station:
                self._supply_ack(req_id, False, E_INVALID_STATION,
                                 f"Unregistered eqpId/portId {eqp_id}/{port_id}")
                return
            qty = msg["qty"]
            mat = str(msg["matCode"])
            if not isinstance(qty, int) or isinstance(qty, bool) or qty < 1 or (
                    self.materials and mat not in self.materials):
                self._supply_ack(req_id, False, E_INVALID_MATERIAL,
                                 f"Invalid matCode/qty {mat}/{qty}")
                return
            busy, code, reason = self._busy_reason()
            if busy:
                self._supply_ack(req_id, False, code, reason)
                return

            self._active = {
                "reqId": req_id, "eqpId": eqp_id, "portId": port_id, "station": station,
                "matCode": mat, "qty": qty, "accepted_at": time.time(), "seen": False,
            }
            self._supplying = False
            if reused:
                # 이전 접속 때 같은 번호로 끝난 요청의 결과가 새 요청의 결과로 오해받지 않게 버린다.
                self._history.pop(req_id, None)
                self._pending = [p for p in self._pending if p["msg"]["reqId"] != req_id]
                self._event(f"reqId '{req_id}' 는 이전 접속 때 끝난 번호 — 새 요청으로 처리", "warn")
            self._save_state()
        self._supply_ack(req_id, True, OK_CODE, "Accepted")
        bell = String()
        bell.data = f"call:{station}"
        self._bell_pub.publish(bell)
        self._event(
            f"공급 요청 접수 reqId={req_id} {eqp_id}/{port_id} 자재={mat} 수량={qty} -> 시퀀스 '{station}' 시작"
        )
        self._publish_status()

    def _busy_reason(self) -> tuple[bool, str, str]:
        if self._active is not None:
            return True, E_BUSY, f"Supply {self._active['reqId']} in progress"
        if time.monotonic() - self._call_queue_at > CALL_MANAGER_STALE_SEC:
            return True, E_INTERNAL, "call_manager not running"
        cq = self._call_queue
        if cq.get("state", "idle") != "idle" or cq.get("mission") or cq.get("queue"):
            return True, E_BUSY, "AMR is busy"
        if self._last_nav in ("navigating", "failed", "estoped"):
            return True, E_BUSY, f"AMR not ready ({self._last_nav})"
        return False, OK_CODE, ""

    def _on_supply_done_ack(self, msg: dict) -> None:
        req_id = str(msg.get("reqId", ""))
        with self._lock:
            before = len(self._pending)
            self._pending = [p for p in self._pending if p["msg"]["reqId"] != req_id]
            if len(self._pending) != before:
                self._event(f"SUPPLY_DONE_ACK 수신 reqId={req_id} — 완료 확정")
                self._save_state()

    # ------------------------------------------------------------------ 미션 추적
    def _on_call_queue(self, msg: String) -> None:
        try:
            cq = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            self._call_queue = cq if isinstance(cq, dict) else {}
            self._call_queue_at = time.monotonic()
            act = self._active
            if act is None:
                return
            station = act["station"]
            alive = self._call_queue.get("mission") == station or station in (
                self._call_queue.get("queue") or [])
            if alive:
                act["seen"] = True
                return
            if act["seen"]:
                # 공급 전에 미션이 끝났거나 취소됨
                if self._last_nav == "arrived":
                    self._finish(True, OK_CODE, "Sequence completed")
                elif self._last_nav == "failed":
                    self._finish(False, E_NAVIGATION_FAILED, "Navigation failed")
                elif self._last_nav == "estoped":
                    self._finish(False, E_AMR_ALARM, "AMR emergency stop")
                else:
                    self._finish(False, E_CANCELED, "Mission canceled")

    def _on_nav_state(self, msg: String) -> None:
        with self._lock:
            self._last_nav = (msg.data or "idle").strip()

    def _on_robot_state(self, msg: String) -> None:
        state = (msg.data or "").strip()
        with self._lock:
            act = self._active
            if act is None or self._call_queue.get("mission") != act["station"]:
                return
            if state == "supplying":
                self._supplying = True
                self._event(f"로봇 SUPPLY 작업 시작 (reqId={act['reqId']})")
            elif self._supplying and state == "done":
                self._finish(True, OK_CODE, "Supply completed")
            elif self._supplying and state == "error":
                self._finish(False, E_TRANSFER_FAILED, "Robot supply failed")

    def _finish(self, ok: bool, code: str, text: str) -> None:
        act = self._active
        if act is None:
            return
        done = {"ver": PROTOCOL_VER, "cmd": "SUPPLY_DONE", "reqId": act["reqId"],
                "eqpId": act["eqpId"], "portId": act["portId"], "amrId": self.amr_id,
                "result": "OK" if ok else "NG", "errCode": code, "msg": text}
        self._active = None
        self._supplying = False
        self._history[act["reqId"]] = done
        self._done_this_conn.add(act["reqId"])
        self._last_done = done
        while len(self._history) > HISTORY_SIZE:
            self._history.popitem(last=False)
        self._event(f"공급 {'완료' if ok else '실패'} reqId={act['reqId']} ({code} {text})",
                    "info" if ok else "error")
        self._queue_done(done)

    def _queue_done(self, done: dict) -> None:
        for p in self._pending:
            if p["msg"]["reqId"] == done["reqId"]:
                p.update(sends=0, last_sent=0.0, parked=False)
                break
        else:
            self._pending.append({"msg": done, "sends": 0, "last_sent": 0.0, "parked": False})
        self._save_state()

    # ------------------------------------------------------------------ 주기 처리
    def _tick(self) -> None:
        now = time.monotonic()
        sock = self._client
        if sock is not None and self.hb_timeout > 0 and now - self._last_rx > self.hb_timeout:
            self._drop_client(sock, f"설비 Heartbeat {self.hb_timeout:.0f}초 무응답 — 연결 정리")
            return
        with self._lock:
            act = self._active
            if (act is not None and not act["seen"]
                    and time.time() - act["accepted_at"] > MISSION_START_TIMEOUT_SEC):
                self._finish(False, E_INTERNAL, "Mission did not start")
            if not self.connected:
                return
            for p in self._pending:
                if p["parked"]:
                    continue                    # 재접속 때까지 보관
                if p["sends"] == 0 or now - p["last_sent"] >= self.ack_timeout:
                    if p["sends"] > self.max_retries:
                        p["parked"] = True
                        self._event(
                            f"SUPPLY_DONE_ACK 미수신 reqId={p['msg']['reqId']} — 보관 후 재접속 시 재전송",
                            "error")
                        continue
                    if self._send(p["msg"]):
                        p["sends"] += 1
                        p["last_sent"] = now

    def _publish_connected(self) -> None:
        msg = Bool()
        msg.data = self.connected
        self._connected_pub.publish(msg)

    def _on_raw_tx(self, msg: String) -> None:
        text = str(msg.data).strip()
        if not text:
            return
        with self._sock_lock:
            sock = self._client
            if sock is None:
                self._event(f"설비 미접속으로 전송 안 함: '{text}'", "warn")
                return
            try:
                sock.sendall((text + "\n").encode("utf-8"))
            except OSError as exc:
                self._event(f"설비 전송 실패: {exc}", "error")
                return
        self._log("tx", text)
        self.get_logger().info(f"AMR -> 설비 (수동): {text}")

    # ------------------------------------------------------------------ 상태 보관
    def _load_state(self) -> None:
        try:
            with open(self.state_file, "r", encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            return
        except Exception as exc:
            self.get_logger().warn(f"상태 파일 읽기 실패 {self.state_file}: {exc}")
            return
        self._active = data.get("active")
        if self._active is not None:
            # 재시작 전 미션이 call_queue 에 남아 있으면 이어서 추적, 없으면 취소로 끝낸다.
            self._active["seen"] = True
            self._active["accepted_at"] = time.time()
        for done in data.get("history", []):
            self._history[done["reqId"]] = done
            self._last_done = done
        self._pending = [{"msg": m, "sends": 0, "last_sent": 0.0, "parked": False}
                         for m in data.get("pending", [])]
        self.get_logger().info(
            f"상태 복원: 진행 중={self._active['reqId'] if self._active else '없음'}, "
            f"미확인 완료 {len(self._pending)}건, 이력 {len(self._history)}건"
        )

    def _save_state(self) -> None:
        data = {
            "active": self._active,
            "history": list(self._history.values()),
            "pending": [p["msg"] for p in self._pending],
        }
        try:
            os.makedirs(os.path.dirname(self.state_file), exist_ok=True)
            tmp = self.state_file + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False)
            os.replace(tmp, self.state_file)
        except OSError as exc:
            self.get_logger().warn(f"상태 파일 저장 실패 {self.state_file}: {exc}")

    # ------------------------------------------------------------------ 종료
    @staticmethod
    def _close(sock: socket.socket) -> None:
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            sock.close()
        except OSError:
            pass

    def shutdown(self) -> None:
        self._running = False
        with self._sock_lock:
            client, self._client = self._client, None
        if client is not None:
            self._close(client)
        if self._server is not None:
            self._server.close()


def main(args=None) -> int:
    rclpy.init(args=args)
    node = EquipmentTcpServer()
    try:
        if not node.bind_failed:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 1 if node.bind_failed else 0


if __name__ == "__main__":
    sys.exit(main())
