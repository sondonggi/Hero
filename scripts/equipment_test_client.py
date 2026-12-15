#!/usr/bin/env python3
"""
설비 시뮬레이터 — 실제 AMR 시험용 (AMR_SOCKET_PROTOCOL_SPECIFICATION v1.0).

설비 PC 대신 AMR(equipment_tcp_server, 포트 9000)에 접속해 2초마다 HEARTBEAT 를 보내고,
명령으로 SUPPLY_REQ 를 보낸다. SUPPLY_DONE 을 받으면 SUPPLY_DONE_ACK 를 자동 회신한다.
run_amr.sh 가 실행 중이어야 한다. SUPPLY_REQ 가 접수되면 AMR 이 실제로 출발한다.

사용 예 (AMR 에서 직접 실행하면 --host 생략):
  python3 scripts/equipment_test_client.py
  python3 scripts/equipment_test_client.py --host 192.168.0.10
  python3 scripts/equipment_test_client.py --no-done-ack      # 재전송 시험
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
import threading
import time

HELP = """
명령:
  req [matCode] [qty]   SUPPLY_REQ 전송 (새 reqId, 기본 MAT_A 1)
  again                 마지막 SUPPLY_REQ 를 같은 reqId 로 재전송 (중복 처리 시험)
  ack on|off            SUPPLY_DONE_ACK 자동 회신 켜기/끄기
  hb on|off             HEARTBEAT 송신 켜기/끄기 (끄면 6초 뒤 AMR 이 연결을 정리)
  raw <json>            JSON 한 줄 그대로 전송
  h                     도움말,   q  종료
"""


def now() -> str:
    return time.strftime("%H:%M:%S")


class EquipmentSim:
    def __init__(self, args) -> None:
        self.args = args
        self.sock: socket.socket | None = None
        self.lock = threading.Lock()
        self.auto_ack = not args.no_done_ack
        self.hb = True
        self.seq = 0
        self.last_req: dict | None = None
        self.req_sent_at: dict[str, float] = {}

    def run(self) -> None:
        threading.Thread(target=self._conn_loop, daemon=True).start()
        threading.Thread(target=self._hb_loop, daemon=True).start()

    def _conn_loop(self) -> None:
        while True:
            try:
                sock = socket.create_connection((self.args.host, self.args.port), timeout=3.0)
            except OSError as exc:
                print(f"[{now()}] 접속 실패 {self.args.host}:{self.args.port} ({exc}) — 3초 뒤 재시도")
                time.sleep(3.0)
                continue
            sock.settimeout(None)
            with self.lock:
                self.sock = sock
            print(f"[{now()}] AMR 접속됨 {self.args.host}:{self.args.port}")
            buf = b""
            while True:
                try:
                    data = sock.recv(4096)
                except OSError:
                    break
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if line.strip():
                        self.on_line(line.strip().decode("utf-8", errors="replace"))
            with self.lock:
                self.sock = None
            print(f"[{now()}] AMR 연결 끊김 — 3초 뒤 재접속")
            time.sleep(3.0)

    def _hb_loop(self) -> None:
        while True:
            time.sleep(2.0)
            if self.hb and self.sock is not None:
                self.send({"ver": "1.0", "cmd": "HEARTBEAT", "eqpId": self.args.eqp_id}, quiet=True)

    def send(self, msg: dict, quiet: bool = False) -> bool:
        line = json.dumps(msg, ensure_ascii=False, separators=(",", ":"))
        with self.lock:
            if self.sock is None:
                print(f"[{now()}] (미접속) 전송 안 함: {line}")
                return False
            try:
                self.sock.sendall((line + "\n").encode("utf-8"))
            except OSError as exc:
                print(f"[{now()}] 전송 실패: {exc}")
                return False
        if not quiet or self.args.verbose:
            print(f"[{now()}] 설비 -> AMR: {line}")
        return True

    def on_line(self, text: str) -> None:
        try:
            msg = json.loads(text)
        except ValueError:
            print(f"[{now()}] JSON 아님: {text}")
            return
        cmd = msg.get("cmd")
        if cmd == "HEARTBEAT_ACK" and not self.args.verbose:
            return
        print(f"[{now()}] AMR -> 설비: {text}")
        rid = msg.get("reqId", "")
        if cmd == "SUPPLY_ACK":
            dt = time.time() - self.req_sent_at.get(rid, time.time())
            state = "접수" if msg.get("result") == "OK" else f"거절 {msg.get('errCode')} {msg.get('msg', '')}"
            print(f"   -> {state} ({dt:.2f}초 만에 응답)")
        elif cmd == "SUPPLY_DONE":
            dt = time.time() - self.req_sent_at.get(rid, time.time())
            state = "공급 완료" if msg.get("result") == "OK" else f"공급 실패 {msg.get('errCode')} {msg.get('msg', '')}"
            print(f"   -> {state} (요청 후 {dt:.0f}초)")
            if self.auto_ack:
                self.send({"ver": "1.0", "cmd": "SUPPLY_DONE_ACK", "reqId": rid, "result": "OK"})
            else:
                print("   (ACK 자동 회신 꺼짐 — AMR 이 2초 간격으로 재전송해야 함)")

    def request(self, mat: str, qty: int) -> None:
        self.seq += 1
        rid = f"{self.args.eqp_id.replace('_', '')}-{time.strftime('%Y%m%d-%H%M%S')}-{self.seq:03d}"
        self.last_req = {"ver": "1.0", "cmd": "SUPPLY_REQ", "reqId": rid, "eqpId": self.args.eqp_id,
                         "portId": self.args.port_id, "matCode": mat, "qty": qty}
        self.req_sent_at[rid] = time.time()
        self.send(self.last_req)


def main() -> None:
    p = argparse.ArgumentParser(description="설비 시뮬레이터 (실제 AMR 시험용)")
    p.add_argument("--host", default="127.0.0.1", help="AMR IP (기본 127.0.0.1 = AMR 에서 실행)")
    p.add_argument("--port", type=int, default=9000)
    p.add_argument("--eqp-id", default="EQP_01")
    p.add_argument("--port-id", default="PORT_01")
    p.add_argument("--no-done-ack", action="store_true", help="SUPPLY_DONE_ACK 를 보내지 않음")
    p.add_argument("-v", "--verbose", action="store_true", help="HEARTBEAT 도 출력")
    args = p.parse_args()
    sys.stdout.reconfigure(line_buffering=True)

    sim = EquipmentSim(args)
    sim.run()
    print("'req' 로 공급 요청, 'h' 도움말, 'q' 종료")
    try:
        while True:
            try:
                parts = input().split()
            except EOFError:
                while True:
                    time.sleep(3600)
            if not parts:
                continue
            cmd = parts[0].lower()
            if cmd in ("q", "quit"):
                break
            if cmd in ("h", "help"):
                print(HELP)
            elif cmd == "req":
                mat = parts[1] if len(parts) > 1 else "MAT_A"
                qty = int(parts[2]) if len(parts) > 2 and parts[2].lstrip("-").isdigit() else 1
                sim.request(mat, qty)
            elif cmd == "again":
                if sim.last_req:
                    sim.send(sim.last_req)
                else:
                    print("   보낸 요청이 없습니다")
            elif cmd == "ack":
                sim.auto_ack = len(parts) < 2 or parts[1].lower() != "off"
                print(f"   SUPPLY_DONE_ACK 자동 회신 {'켜짐' if sim.auto_ack else '꺼짐'}")
            elif cmd == "hb":
                sim.hb = len(parts) < 2 or parts[1].lower() != "off"
                print(f"   HEARTBEAT {'켜짐' if sim.hb else '꺼짐'}")
            elif cmd == "raw" and len(parts) > 1:
                try:
                    sim.send(json.loads(" ".join(parts[1:])))
                except ValueError:
                    print("   JSON 형식이 아닙니다")
            else:
                print("   알 수 없는 명령 ('h' 도움말)")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
