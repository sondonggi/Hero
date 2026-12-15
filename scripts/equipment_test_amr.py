#!/usr/bin/env python3
"""
AMR 시뮬레이터 — 설비 프로그램 시험용 (AMR_SOCKET_PROTOCOL_SPECIFICATION v1.0).

실제 AMR 없이 TCP 서버(0.0.0.0:9000)로 대기하며 설비 요청에 규격대로 응답한다.
run_amr.sh 가 실행 중이면 9000 포트를 이미 쓰고 있으므로 끄고 사용한다.

  HEARTBEAT   -> HEARTBEAT_ACK
  SUPPLY_REQ  -> SUPPLY_ACK(OK) -> --supply-sec 뒤 SUPPLY_DONE (ACK 없으면 2초 간격 3회 재전송)

사용 예:
  python3 scripts/equipment_test_amr.py                       # 정상 공급 시나리오
  python3 scripts/equipment_test_amr.py --supply-sec 30
  python3 scripts/equipment_test_amr.py --reject E001         # 접수 거절(BUSY)
  python3 scripts/equipment_test_amr.py --fail E102           # 공급 실패로 완료
  python3 scripts/equipment_test_amr.py --manual              # 완료를 'done' 명령으로 직접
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
  done [코드]   진행 중 요청의 SUPPLY_DONE 전송 (코드 생략=OK 0000, 예: done E101)
  raw <json>    JSON 한 줄을 그대로 전송
  h             도움말,   q  종료
"""
ERR_MSG = {"E001": "AMR is busy", "E002": "Unregistered station", "E003": "Invalid material",
           "E004": "Out of stock", "E101": "Navigation failed", "E102": "Transfer failed",
           "E103": "AMR alarm", "E104": "Canceled", "E999": "Internal error"}


def now() -> str:
    return time.strftime("%H:%M:%S")


class AmrSim:
    def __init__(self, args) -> None:
        self.args = args
        self.client: socket.socket | None = None
        self.lock = threading.RLock()
        self.active: dict | None = None
        self.done_history: dict[str, dict] = {}
        self.pending: dict[str, dict] = {}    # reqId -> {"msg", "sends", "last"}

    # ---------------------------------------------------------- 연결
    def serve(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            srv.bind(("0.0.0.0", self.args.port))
        except OSError as exc:
            raise SystemExit(f"[오류] 포트 {self.args.port} 를 열 수 없습니다: {exc}\n"
                             "  run_amr.sh 가 실행 중이면 끄고 다시 실행하세요.")
        srv.listen(2)
        print(f"[{now()}] AMR 시뮬레이터 대기: 0.0.0.0:{self.args.port}")
        threading.Thread(target=self._accept, args=(srv,), daemon=True).start()
        threading.Thread(target=self._retx_loop, daemon=True).start()

    def _accept(self, srv: socket.socket) -> None:
        while True:
            sock, (ip, port) = srv.accept()
            with self.lock:
                old, self.client = self.client, sock
                for p in self.pending.values():
                    p.update(sends=0, last=0.0)
            if old is not None:
                old.close()
            print(f"[{now()}] 설비 접속됨: {ip}:{port}")
            threading.Thread(target=self._read, args=(sock,), daemon=True).start()

    def _read(self, sock: socket.socket) -> None:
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
            if self.client is sock:
                self.client = None
                print(f"[{now()}] 설비 연결 끊김")

    def send(self, msg: dict) -> bool:
        line = json.dumps(msg, ensure_ascii=False, separators=(",", ":"))
        with self.lock:
            if self.client is None:
                print(f"[{now()}] (미접속) 보류: {line}")
                return False
            self.client.sendall((line + "\n").encode("utf-8"))
        if msg["cmd"] != "HEARTBEAT_ACK" or self.args.verbose:
            print(f"[{now()}] AMR -> 설비: {line}")
        return True

    # ---------------------------------------------------------- 프로토콜
    def on_line(self, text: str) -> None:
        try:
            msg = json.loads(text)
        except ValueError:
            print(f"[{now()}] [E902] JSON 오류: {text}")
            return
        cmd = msg.get("cmd")
        if cmd != "HEARTBEAT" or self.args.verbose:
            print(f"[{now()}] 설비 -> AMR: {text}")
        if cmd == "HEARTBEAT":
            self.send({"ver": "1.0", "cmd": "HEARTBEAT_ACK", "eqpId": msg.get("eqpId", ""), "result": "OK"})
        elif cmd == "SUPPLY_REQ":
            self.on_req(msg)
        elif cmd == "SUPPLY_DONE_ACK":
            with self.lock:
                if self.pending.pop(msg.get("reqId"), None):
                    print(f"   -> {msg.get('reqId')} 완료 확인됨")
        else:
            print(f"   [E901] 지원하지 않는 cmd: {cmd}")

    def ack(self, rid: str, code: str = "0000") -> None:
        ok = code == "0000"
        self.send({"ver": "1.0", "cmd": "SUPPLY_ACK", "reqId": rid, "amrId": "AMR_01" if ok else "",
                   "result": "OK" if ok else "NG", "errCode": code,
                   "msg": "Accepted" if ok else ERR_MSG.get(code, "Rejected")})

    def on_req(self, msg: dict) -> None:
        rid = msg.get("reqId", "")
        with self.lock:
            if self.active and self.active["reqId"] == rid:
                self.ack(rid)
                return
            if rid in self.done_history:
                print("   -> 이미 완료된 reqId: SUPPLY_DONE 재전송")
                self.queue_done(self.done_history[rid])
                return
            if self.args.reject:
                self.ack(rid, self.args.reject)
                return
            if self.active:
                self.ack(rid, "E001")
                return
            self.active = msg
            self.ack(rid)
        if not self.args.manual:
            threading.Thread(target=self._auto_done, args=(rid,), daemon=True).start()
        else:
            print("   (수동 모드: 'done' 또는 'done E102' 로 완료를 보내세요)")

    def _auto_done(self, rid: str) -> None:
        print(f"   ... AMR 이동 및 공급 중 ({self.args.supply_sec:.0f}초)")
        time.sleep(self.args.supply_sec)
        with self.lock:
            if self.active and self.active["reqId"] == rid:
                self.finish(self.args.fail or "0000")

    def finish(self, code: str) -> None:
        with self.lock:
            req = self.active
            if req is None:
                print("   진행 중인 요청이 없습니다")
                return
            ok = code == "0000"
            done = {"ver": "1.0", "cmd": "SUPPLY_DONE", "reqId": req["reqId"],
                    "eqpId": req.get("eqpId", ""), "portId": req.get("portId", ""), "amrId": "AMR_01",
                    "result": "OK" if ok else "NG", "errCode": code,
                    "msg": "Supply completed" if ok else ERR_MSG.get(code, "Failed")}
            self.active = None
            self.done_history[req["reqId"]] = done
            self.queue_done(done)

    def queue_done(self, done: dict) -> None:
        with self.lock:
            self.pending[done["reqId"]] = {"msg": done, "sends": 0, "last": 0.0}

    def _retx_loop(self) -> None:
        while True:
            time.sleep(0.2)
            with self.lock:
                if self.client is None:
                    continue
                for p in self.pending.values():
                    if p["sends"] >= 4:         # 최초 1회 + 재전송 3회 후 보관
                        continue
                    if p["sends"] == 0 or time.monotonic() - p["last"] >= 2.0:
                        if p["sends"] > 0:
                            print(f"   SUPPLY_DONE_ACK 미수신 — 재전송 {p['sends']}/3")
                        if self.send(p["msg"]):
                            p["sends"] += 1
                            p["last"] = time.monotonic()
                            if p["sends"] == 4:
                                print("   (4회 전송 후 보관: 설비 재접속 시 다시 보냅니다)")


def main() -> None:
    p = argparse.ArgumentParser(description="AMR 시뮬레이터 (설비 프로그램 시험용)")
    p.add_argument("--port", type=int, default=9000)
    p.add_argument("--supply-sec", type=float, default=10.0, help="SUPPLY_ACK 후 SUPPLY_DONE 까지 (기본 10초)")
    p.add_argument("--reject", default=None, help="SUPPLY_REQ 를 이 코드로 거절 (예: E001)")
    p.add_argument("--fail", default=None, help="SUPPLY_DONE 을 이 코드로 실패 (예: E102)")
    p.add_argument("--manual", action="store_true", help="SUPPLY_DONE 을 'done' 명령으로 직접 보냄")
    p.add_argument("-v", "--verbose", action="store_true", help="HEARTBEAT 도 출력")
    args = p.parse_args()
    sys.stdout.reconfigure(line_buffering=True)

    sim = AmrSim(args)
    sim.serve()
    print("'h' 도움말, 'q' 종료")
    try:
        while True:
            try:
                text = input().strip()
            except EOFError:
                while True:
                    time.sleep(3600)
            if text in ("q", "quit"):
                break
            if text in ("h", "help"):
                print(HELP)
            elif text.startswith("done"):
                parts = text.split()
                sim.finish(parts[1] if len(parts) > 1 else "0000")
            elif text.startswith("raw "):
                try:
                    sim.send(json.loads(text[4:]))
                except ValueError:
                    print("   JSON 형식이 아닙니다")
            elif text:
                print("   알 수 없는 명령 ('h' 도움말)")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
