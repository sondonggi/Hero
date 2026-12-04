#!/usr/bin/env python3
"""
arm_startup — 로봇팔을 자동 모드로 올리고 메인 프로그램을 띄우는 시작 시퀀스.

하드와이어 I/O (Crevis GL-9089) 로만 동작하며 로봇 컨트롤러와의 TCP 통신은
쓰지 않는다. TCP 브리지(robot_arm_bridge.py)는 이 시퀀스가 끝나 로봇 쪽
Lua 프로그램이 떠야 비로소 연결된다.

시퀀스:
  1. Crevis IO 어댑터 연결 (재시도)
  2. CO1(부팅 완료) ON 대기
  3. CO0(오류) 확인 -> ON 이면 중단. 사람이 풀어야 하는 상태이므로 자동 복구하지 않는다
  4. CO3(수동) 확인 -> ON 일 때만 CI0 펄스, CO3 가 OFF 로 떨어지는지 검증 (재시도)
  5. CO2(실행 중) 확인 -> 이미 ON 이면 그대로 성공 (멱등)
  6. CI1 ON -> CO2 ON 확인
  7. 실패 시 이번 실행에서 올린 출력만 되돌린다

CI0 는 펄스 토글이라 현재 모드를 읽지 않고 쏘면 자동 -> 수동으로 뒤집힌다.
그래서 4번에서 CO3 를 반드시 먼저 확인한다.

사용 예:
  ./arm_startup.py                      # 전체 시퀀스 실행
  ./arm_startup.py --dry-run            # 출력은 건드리지 않고 판정만 출력
  ./arm_startup.py --status             # 현재 CO/CI 상태만 1회 출력
  ./arm_startup.py --no-wait-boot       # CO1 대기 생략 (이미 부팅된 팔)
  ./arm_startup.py --json               # 결과를 JSON 한 줄로 출력
  ./arm_startup.py --stop               # CI1 OFF (메인 프로그램 중지)
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Optional

from crevis_io import ArmIoBoard, IoConfig, ModbusError, describe_inputs

# 종료 코드. run_amr.sh / ROS 노드에서 실패 원인을 구분하는 데 쓴다.
EXIT_OK = 0
EXIT_USAGE = 2
EXIT_IO_UNREACHABLE = 3
EXIT_ROBOT_ERROR = 4
EXIT_BOOT_TIMEOUT = 5
EXIT_MODE_SWITCH_FAILED = 6
EXIT_PROGRAM_START_FAILED = 7
EXIT_INTERRUPTED = 130

logger = logging.getLogger("arm_startup")


class _Interrupted(Exception):
    pass


class _RobotFaulted(Exception):
    pass


@dataclass
class StartupResult:
    ok: bool
    code: int
    stage: str
    message: str
    inputs: Dict[str, bool] = field(default_factory=dict)

    def as_dict(self) -> dict:
        return {
            "ok": self.ok,
            "code": self.code,
            "stage": self.stage,
            "message": self.message,
            "inputs": self.inputs,
        }


class ArmStartup:
    """I/O 시작 시퀀스. ROS 노드와 CLI 가 공유한다."""

    def __init__(
        self,
        board: ArmIoBoard,
        dry_run: bool = False,
        wait_boot: bool = True,
        log=logger,
        on_stage=None,
    ) -> None:
        self.board = board
        self.config = board.config
        self.timing = board.config.timing
        self.dry_run = dry_run
        self.wait_boot = wait_boot
        self.log = log
        self._on_stage = on_stage
        self._stage = "idle"

    # ----- 단계 알림 -----

    def _set_stage(self, stage: str) -> None:
        self._stage = stage
        if self._on_stage is not None:
            self._on_stage(stage)

    # ----- 판정 헬퍼 -----

    def _check_stop(self, stop: Optional[threading.Event]) -> None:
        if stop is not None and stop.is_set():
            raise _Interrupted("중단 요청")

    def _read_stable(
        self,
        name: str,
        stop: Optional[threading.Event] = None,
    ) -> bool:
        """debounce_samples 회 연속으로 같은 값이 나올 때까지 읽는다."""
        samples = max(1, self.timing.debounce_samples)
        while True:
            self._check_stop(stop)
            values = []
            for _ in range(samples):
                values.append(self.board.read_inputs()[name])
                time.sleep(self.timing.poll_interval_sec)
            if all(v == values[0] for v in values):
                return values[0]

    def _wait_for(
        self,
        name: str,
        expected: bool,
        timeout: float,
        stop: Optional[threading.Event] = None,
        watch_error: bool = True,
    ) -> bool:
        """name 신호가 expected 로 안정될 때까지 대기. 도중 CO0 가 뜨면 예외."""
        deadline = time.monotonic() + timeout
        needed = max(1, self.timing.debounce_samples)
        hits = 0
        while True:
            self._check_stop(stop)
            states = self.board.read_inputs()
            if watch_error and states.get("error"):
                raise _RobotFaulted(f"{name} 대기 중 로봇 오류(CO0) 발생")
            if states[name] == expected:
                hits += 1
                if hits >= needed:
                    return True
            else:
                hits = 0
            if time.monotonic() >= deadline:
                return False
            time.sleep(self.timing.poll_interval_sec)

    # ----- 시퀀스 -----

    def run(self, stop: Optional[threading.Event] = None) -> StartupResult:
        started_program = False
        try:
            self._set_stage("connecting")
            self.log.info(
                f"Crevis IO 연결 {self.config.host}:{self.config.port} "
                f"(unit={self.config.unit})"
            )
            try:
                self.board.connect_with_retry()
            except (OSError, ModbusError) as exc:
                return self._fail(
                    EXIT_IO_UNREACHABLE, "connecting", f"IO 어댑터 연결 실패: {exc}", read=False
                )

            states = self.board.read_inputs()
            self.log.info(f"초기 상태: {describe_inputs(states)}")

            # 1) 부팅 완료 대기. 팔이 꺼져 있으면 모든 CO 가 OFF 라 오류 감시는 끈다.
            if self.wait_boot:
                self._set_stage("waiting_boot")
                if not states["boot_done"]:
                    self.log.info(
                        f"CO1(부팅 완료) 대기... 최대 {self.timing.boot_timeout_sec:.0f}초"
                    )
                if not self._wait_for(
                    "boot_done", True, self.timing.boot_timeout_sec, stop, watch_error=False
                ):
                    return self._fail(
                        EXIT_BOOT_TIMEOUT,
                        "waiting_boot",
                        f"CO1(부팅 완료)이 {self.timing.boot_timeout_sec:.0f}초 안에 "
                        f"ON 되지 않았습니다",
                    )
                self.log.info("CO1 ON — 로봇 부팅 완료")
            elif not states["boot_done"]:
                self.log.warning("CO1 이 OFF 인데 --no-wait-boot 로 진행합니다")

            # 2) 부팅 직후 신호가 안정된 뒤 오류를 판정한다.
            time.sleep(self.timing.error_check_delay_sec)
            self._set_stage("checking_error")
            if self._read_stable("error", stop):
                return self._fail(
                    EXIT_ROBOT_ERROR,
                    "checking_error",
                    "CO0(오류)가 ON 입니다. 티치펜던트에서 알람을 해제한 뒤 다시 시도하세요",
                )

            # 3) 수동 -> 자동 전환. CI0 는 토글이라 CO3 가 ON 일 때만 쏜다.
            self._set_stage("switching_mode")
            manual = self._read_stable("manual_mode", stop)
            if not manual:
                self.log.info("CO3 OFF — 이미 자동 모드")
            else:
                for attempt in range(1, self.timing.max_retries + 1):
                    self.log.info(
                        f"CO3 ON(수동) — CI0 펄스 {self.timing.pulse_ms}ms "
                        f"({attempt}/{self.timing.max_retries})"
                    )
                    if self.dry_run:
                        self.log.info("[dry-run] CI0 펄스 생략")
                        break
                    self.board.pulse_ci("mode_toggle")
                    if self._wait_for(
                        "manual_mode", False, self.timing.mode_settle_timeout_sec, stop
                    ):
                        manual = False
                        self.log.info("CO3 OFF — 자동 모드 전환 완료")
                        break
                else:
                    return self._fail(
                        EXIT_MODE_SWITCH_FAILED,
                        "switching_mode",
                        f"CI0 펄스 {self.timing.max_retries}회 후에도 CO3 가 OFF 로 "
                        f"바뀌지 않았습니다",
                    )

            # 4) 메인 프로그램 시작. 이미 돌고 있으면 아무것도 하지 않는다.
            self._set_stage("starting_program")
            if self._read_stable("program_running", stop):
                self.log.info("CO2 ON — 메인 프로그램이 이미 실행 중")
                return self._ok("이미 자동 모드 + 프로그램 실행 중")

            if self.dry_run:
                self.log.info("[dry-run] CI1 구동 생략")
                return self._ok("[dry-run] 시퀀스 판정 완료")

            # CI1 이 이미 ON 인데 CO2 가 OFF 면 멈춘 상태다. 한 번 내렸다 올려 재기동한다.
            if self.board.read_ci("program_start"):
                self.log.warning("CI1 이 ON 인데 CO2 는 OFF — CI1 을 내렸다 다시 올립니다")
                self.board.set_ci("program_start", False)
                time.sleep(self.timing.pulse_ms / 1000.0)

            self.log.info("CI1 ON — 메인 프로그램 시작 요청")
            self.board.set_ci("program_start", True)
            started_program = True

            if self.config.program_start_mode == "pulse":
                time.sleep(self.timing.pulse_ms / 1000.0)
                self.board.set_ci("program_start", False)
                started_program = False

            if not self._wait_for(
                "program_running", True, self.timing.start_confirm_timeout_sec, stop
            ):
                return self._fail(
                    EXIT_PROGRAM_START_FAILED,
                    "starting_program",
                    f"CI1 후 {self.timing.start_confirm_timeout_sec:.0f}초 안에 CO2 가 "
                    f"ON 되지 않았습니다",
                    rollback_program=started_program,
                )

            self.log.info("CO2 ON — 메인 프로그램 실행 중")
            return self._ok("자동 모드 + 메인 프로그램 시작 완료")

        except _RobotFaulted as exc:
            return self._fail(
                EXIT_ROBOT_ERROR, self._stage, str(exc), rollback_program=started_program
            )
        except _Interrupted as exc:
            return self._fail(
                EXIT_INTERRUPTED, self._stage, str(exc), rollback_program=started_program
            )
        except (OSError, ModbusError) as exc:
            return self._fail(
                EXIT_IO_UNREACHABLE, self._stage, f"IO 통신 실패: {exc}", read=False
            )

    def stop_program(self) -> bool:
        """CI1 을 내려 메인 프로그램을 중지한다 (level 모드에서만 의미 있음)."""
        self.board.set_ci("program_start", False)
        return self._wait_for(
            "program_running", False, self.timing.start_confirm_timeout_sec, watch_error=False
        )

    # ----- 결과 조립 -----

    def _snapshot(self) -> Dict[str, bool]:
        try:
            return self.board.read_inputs()
        except (OSError, ModbusError):
            return {}

    def _ok(self, message: str) -> StartupResult:
        self._set_stage("ready")
        self._safe_off("mode_toggle")
        return StartupResult(True, EXIT_OK, "ready", message, self._snapshot())

    def _fail(
        self,
        code: int,
        stage: str,
        message: str,
        read: bool = True,
        rollback_program: bool = False,
    ) -> StartupResult:
        # Ctrl-C / 노드 종료는 정상 경로이므로 오류로 남기지 않는다.
        if code == EXIT_INTERRUPTED:
            self.log.info(message)
        else:
            self.log.error(message)
        self._safe_off("mode_toggle")
        if rollback_program:
            self.log.info("실패 롤백: CI1 OFF")
            self._safe_off("program_start")
        self._set_stage(f"failed:{stage}")
        return StartupResult(
            False, code, stage, message, self._snapshot() if read else {}
        )

    def _safe_off(self, name: str) -> None:
        if self.dry_run:
            return
        try:
            self.board.set_ci(name, False)
        except (OSError, ModbusError) as exc:
            self.log.warning(f"{name} OFF 실패: {exc}")


def print_status(board: ArmIoBoard) -> int:
    board.connect_with_retry()
    inputs = board.read_inputs()
    do_bits = board.read_do_bits()
    print(f"[설정] {board.config.source_path or '내장 기본값 (yaml 미적용)'}")
    print(f"[로봇 CO -> AMR DI]  word = 0x{board.read_di_word():04X}")
    for name, ch in sorted(board.config.inputs.items(), key=lambda kv: kv[1]):
        print(f"  DI CH{ch:02d}  {name:<16} {'ON' if inputs[name] else 'OFF'}")
    print("[AMR DO -> 로봇 CI]")
    for name, ch in sorted(board.config.outputs.items(), key=lambda kv: kv[1]):
        print(f"  DO CH{ch:02d}  {name:<16} {'ON' if do_bits[ch] else 'OFF'}")
    return EXIT_OK


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="로봇팔 자동 모드 전환 + 메인 프로그램 시작 시퀀스",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--config", type=Path, help="robot_arm_io.yaml 경로")
    parser.add_argument("--host", help="Crevis 어댑터 IP (설정 파일 값 무시)")
    parser.add_argument(
        "--dry-run", action="store_true", help="출력을 구동하지 않고 판정만 수행"
    )
    parser.add_argument("--status", action="store_true", help="현재 CO/CI 상태만 출력")
    parser.add_argument("--stop", action="store_true", help="CI1 OFF (메인 프로그램 중지)")
    parser.add_argument(
        "--no-wait-boot", action="store_true", help="CO1(부팅 완료) 대기 생략"
    )
    parser.add_argument("--boot-timeout", type=float, help="CO1 대기 한도(초) 덮어쓰기")
    parser.add_argument("--json", action="store_true", help="결과를 JSON 한 줄로 출력")
    parser.add_argument("-q", "--quiet", action="store_true", help="진행 로그 숨김")
    return parser


def main(argv: Optional[list] = None) -> int:
    args = build_parser().parse_args(argv)

    logging.basicConfig(
        level=logging.WARNING if args.quiet else logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
        stream=sys.stderr,
    )

    try:
        config = IoConfig.load(args.config)
    except (ValueError, OSError) as exc:
        print(f"설정 오류: {exc}", file=sys.stderr)
        return EXIT_USAGE

    if args.host:
        config.host = args.host
    if args.boot_timeout is not None:
        config.timing.boot_timeout_sec = args.boot_timeout

    board = ArmIoBoard(config)
    try:
        if args.status:
            return print_status(board)

        if args.stop:
            board.connect_with_retry()
            seq = ArmStartup(board, log=logger)
            ok = seq.stop_program()
            logger.info("CI1 OFF — CO2 %s", "OFF 확인" if ok else "여전히 ON")
            return EXIT_OK if ok else EXIT_PROGRAM_START_FAILED

        seq = ArmStartup(
            board, dry_run=args.dry_run, wait_boot=not args.no_wait_boot, log=logger
        )
        stop = threading.Event()
        try:
            result = seq.run(stop)
        except KeyboardInterrupt:
            stop.set()
            print("사용자 중단", file=sys.stderr)
            return EXIT_INTERRUPTED

        if args.json:
            print(json.dumps(result.as_dict(), ensure_ascii=False))
        elif result.ok:
            print(f"성공: {result.message}")
        else:
            print(f"실패({result.code}) [{result.stage}] {result.message}", file=sys.stderr)
        return result.code
    except (OSError, ModbusError) as exc:
        print(f"IO 통신 실패: {exc}", file=sys.stderr)
        print(
            f"  확인: ping {config.host}, 어댑터 DIP 스위치 IP, 같은 서브넷 여부, 24V 전원",
            file=sys.stderr,
        )
        return EXIT_IO_UNREACHABLE
    finally:
        board.close()


if __name__ == "__main__":
    sys.exit(main())
