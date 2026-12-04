#!/usr/bin/env python3
"""
Hero AMR TCP 서버 — 다관절 로봇(hero.lua)과 소켓 통신.

Hero(192.168.1.5)에서 실행:
  ros2 run hero hero_robot_tcp_server.py

프로토콜:
  로봇 -> Hero : "ready" | "busy" | "done" | "error,<msg>"
  Hero -> 로봇 : "START,<job>" | "QUIT"

job 은 도착한 노드의 작업 식별자(local_graph.json 의 work_job, 없으면 노드
이름)다. 로봇의 robot_main.lua 가 이 값으로 시퀀스를 분기한다. job 이 비면
예전처럼 "START" 만 보내고, 로봇은 "error,unknown_job:" 으로 응답한다.

흐름:
  1. 로봇: ready (대기)
  2. Hero: START,<job>
  3. 로봇: busy (작업 시작)
  4. 로봇: done (작업 완료)
  5. 로봇: ready (다음 작업 대기)
"""

from __future__ import annotations

import argparse
import logging
import socket
import threading
import time
from pathlib import Path
from typing import Optional, Tuple

try:
    import yaml
except ImportError:
    yaml = None  # type: ignore

logger = logging.getLogger("hero_robot_tcp")

DEFAULT_HERO_IP = "192.168.1.5"
DEFAULT_PORT = 7930
RECV_BUF = 4096
LINE_ENDINGS = ("\r\n", "\n", "\r")

MSG_READY = "ready"
MSG_BUSY = "busy"
MSG_DONE = "done"
MSG_START = "START"
MSG_QUIT = "QUIT"


def _strip_line(data: bytes) -> str:
    text = data.decode("utf-8", errors="replace").strip()
    for ending in LINE_ENDINGS:
        text = text.replace(ending, "")
    return text.strip()


def _load_config() -> dict:
    if yaml is None:
        return {}
    cfg_path = Path(__file__).resolve().parents[1] / "config" / "robot_arm_tcp.yaml"
    if not cfg_path.is_file():
        return {}
    with cfg_path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def _load_protocol() -> dict:
    cfg = _load_config()
    proto = cfg.get("protocol", {})
    return {
        "ready": proto.get("ready", MSG_READY),
        "busy": proto.get("busy", MSG_BUSY),
        "done": proto.get("done", MSG_DONE),
        "start": proto.get("start", MSG_START),
        "quit": proto.get("quit", MSG_QUIT),
    }


class RobotArmTcpServer:
    """단일 로봇 연결을 처리하는 TCP 서버."""

    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self._proto = _load_protocol()
        self._sock: Optional[socket.socket] = None
        self._client: Optional[socket.socket] = None
        self._client_addr: Optional[Tuple[str, int]] = None
        self._lock = threading.Lock()
        self._running = False

    @property
    def connected(self) -> bool:
        return self._client is not None

    @property
    def client_addr(self) -> Optional[Tuple[str, int]]:
        return self._client_addr

    def start(self) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.host, self.port))
        self._sock.listen(1)
        self._running = True
        logger.info("TCP 서버 시작: %s:%d (로봇 연결 대기)", self.host, self.port)

    def accept(self, timeout: Optional[float] = None) -> bool:
        if self._sock is None:
            raise RuntimeError("서버가 시작되지 않았습니다. start()를 먼저 호출하세요.")
        if timeout is not None:
            self._sock.settimeout(timeout)
        try:
            client, addr = self._sock.accept()
        except socket.timeout:
            return False
        finally:
            self._sock.settimeout(None)

        with self._lock:
            if self._client is not None:
                try:
                    self._client.close()
                except OSError:
                    pass
            self._client = client
            self._client_addr = addr
        logger.info("로봇 연결됨: %s:%d", addr[0], addr[1])
        return True

    def close_client(self) -> None:
        with self._lock:
            if self._client is not None:
                try:
                    self._client.close()
                except OSError:
                    pass
                self._client = None
                self._client_addr = None

    def stop(self) -> None:
        self._running = False
        self.close_client()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        logger.info("TCP 서버 종료")

    def _recv_line(self, timeout: float) -> Optional[str]:
        with self._lock:
            if self._client is None:
                return None
            self._client.settimeout(timeout)
            try:
                data = self._client.recv(RECV_BUF)
            except socket.timeout:
                return None
            except OSError as exc:
                logger.warning("수신 오류: %s", exc)
                self.close_client()
                return None
            finally:
                if self._client is not None:
                    self._client.settimeout(None)

        if not data:
            logger.warning("로봇 연결 종료")
            self.close_client()
            return None
        return _strip_line(data)

    def _send_line(self, message: str) -> bool:
        with self._lock:
            if self._client is None:
                logger.error("연결된 로봇이 없습니다")
                return False
            # 로봇 컨트롤러 SocketReadString과 맞추기 위해 개행 없이 전송
            payload = message.encode("utf-8")
            try:
                self._client.sendall(payload)
            except OSError as exc:
                logger.error("전송 오류: %s", exc)
                self.close_client()
                return False
        logger.info("전송: %s", message)
        return True

    def _match(self, msg: str, key: str) -> bool:
        return msg.lower() == self._proto[key].lower()

    def wait_message(self, expected: str, timeout: float = 60.0) -> Tuple[bool, str]:
        msg = self._recv_line(timeout)
        if msg is None:
            return False, "timeout"
        logger.info("수신: %s", msg)
        if msg.lower() == expected.lower():
            return True, msg
        if msg.lower().startswith("error"):
            return False, msg
        return False, f"unexpected:{msg}"

    def wait_ready(self, timeout: float = 60.0) -> bool:
        ok, _ = self.wait_message(self._proto["ready"], timeout)
        return ok

    def wait_busy(self, timeout: float = 30.0) -> Tuple[bool, str]:
        return self.wait_message(self._proto["busy"], timeout)

    def wait_done(self, timeout: float = 300.0) -> Tuple[bool, str]:
        ok, detail = self.wait_message(self._proto["done"], timeout)
        return ok, detail

    def send_start(self, job: str = "") -> bool:
        message = self._proto["start"]
        if job:
            message = f"{message},{job}"
        return self._send_line(message)

    def send_quit(self) -> bool:
        return self._send_line(self._proto["quit"])

    def start_work(
        self,
        ready_timeout: float = 120.0,
        busy_timeout: float = 30.0,
        done_timeout: float = 300.0,
        job: str = "",
    ) -> Tuple[bool, str]:
        """ready 대기 -> START,<job> 전송 -> busy/done 피드백 대기."""
        if not self.wait_ready(timeout=ready_timeout):
            return False, "ready_timeout"

        if not self.send_start(job):
            return False, "send_failed"

        ok, detail = self.wait_busy(timeout=busy_timeout)
        if not ok:
            return False, detail

        return self.wait_done(timeout=done_timeout)


def run_demo_server(host: str, port: int, job: str = "") -> None:
    """연결 테스트용 데모: ready 수신 후 START 전송, busy/done 피드백 확인."""
    server = RobotArmTcpServer(host, port)
    server.start()

    try:
        while True:
            logger.info("로봇 연결 대기 중...")
            if not server.accept():
                continue

            while server.connected:
                ok, detail = server.start_work(job=job)
                if not ok:
                    logger.warning("작업 실패: %s", detail)
                    if detail.startswith("unexpected:"):
                        break
                    continue
                logger.info("작업 완료")
    except KeyboardInterrupt:
        logger.info("사용자 중단")
    finally:
        server.send_quit()
        server.stop()


def main() -> None:
    cfg = _load_config()
    hero_cfg = cfg.get("hero", {})

    parser = argparse.ArgumentParser(description="Hero AMR - 다관절 로봇 TCP 서버")
    parser.add_argument(
        "--host",
        default=hero_cfg.get("ip", DEFAULT_HERO_IP),
        help=f"바인드 IP (기본: {DEFAULT_HERO_IP})",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=int(hero_cfg.get("port", DEFAULT_PORT)),
        help=f"TCP 포트 (기본: {DEFAULT_PORT})",
    )
    parser.add_argument(
        "--demo",
        action="store_true",
        help="데모 모드: ready 수신 후 START 전송, busy/done 확인",
    )
    parser.add_argument(
        "--start",
        action="store_true",
        help="ready 수신 후 START 1회 전송",
    )
    parser.add_argument(
        "--job",
        default="",
        help="START 와 함께 보낼 작업 식별자 (예: station_3)",
    )
    parser.add_argument(
        "-v", "--verbose",
        action="store_true",
        help="디버그 로그 출력",
    )
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
    )

    if args.demo:
        run_demo_server(args.host, args.port, args.job)
        return

    server = RobotArmTcpServer(args.host, args.port)
    server.start()

    try:
        logger.info("로봇 연결 대기 중...")
        server.accept()

        if args.start:
            ok, detail = server.start_work(job=args.job)
            logger.info("결과: ok=%s detail=%s", ok, detail)
        else:
            logger.info(
                "연결 완료. RobotArmTcpServer.start_work() 또는 send_start()를 사용하세요."
            )
            while server.connected:
                time.sleep(1.0)
    except KeyboardInterrupt:
        logger.info("사용자 중단")
    finally:
        server.send_quit()
        server.stop()


if __name__ == "__main__":
    main()
