#!/usr/bin/env python3
"""
Crevis FnIO G-Series 원격 I/O 테스트 (Modbus TCP, 외부 라이브러리 없음).

하드웨어 구성:
  Node   : GL-9089  MODBUS TCP/UDP Network Adapter  (192.168.1.31:502)
  Slot#1 : GT-12DF  Digital Input  16pt, Universal(Sink/Source), 24Vdc
  Slot#2 : GT-225F  Digital Output 16pt, Sink, 24Vdc/0.3A, 18RTB

GL-9089 주소 맵 (Spec Rev 1.02):
  워드 - 0x0000~ 입력 프로세스 이미지 (FC 3/4), 0x0800~ 출력 프로세스 이미지 (FC 3/16)
  비트 - 0x0000~ 입력 이미지 비트 (FC 2),      0x1000~ 출력 이미지 비트 (FC 1/5/15)
  특수 - 0x1000~ 어댑터 식별, 0x1020~ 워치독, 0x1100~ 어댑터 정보, 0x2000~ 슬롯 정보
  * 프로세스 이미지는 슬롯 위치 순서대로 배치되며, 입력/출력 이미지는 서로 독립적이다.

사용 예:
  ./crevis_io_test.py info                  # 어댑터/슬롯 구성 확인 (읽기 전용)
  ./crevis_io_test.py di                    # DI 16점 1회 읽기
  ./crevis_io_test.py di --watch            # DI 변화 감시
  ./crevis_io_test.py do --read             # DO 현재 상태 읽기
  ./crevis_io_test.py do --ch 3 --on        # DO 3번 채널 ON
  ./crevis_io_test.py do --word 0x00FF      # DO 하위 8점 ON
  ./crevis_io_test.py do --all-off          # DO 전체 OFF
  ./crevis_io_test.py walk --delay 0.3      # DO 순차 점등 + 리드백 검증
  ./crevis_io_test.py loopback --pairs 0:0  # DO ch0 -> DI ch0 배선 검증
  ./crevis_io_test.py raw --fc 3 --addr 0x1100 --count 4

주의: do / walk / loopback 은 실제 출력을 구동한다. 배선된 부하를 확인하고 실행할 것.
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from typing import List, Optional, Sequence, Tuple

# Modbus 클라이언트와 주소 맵은 crevis_io 와 공유한다 (arm_startup.py 도 같은 것을 쓴다).
from crevis_io import (
    ADDR_INPUT_BIT,
    ADDR_INPUT_WORD,
    ADDR_OUTPUT_BIT,
    ADDR_OUTPUT_WORD,
    DEFAULT_HOST,
    DEFAULT_PORT,
    DEFAULT_TIMEOUT,
    DEFAULT_UNIT,
    DI_POINTS,
    DO_POINTS,
    ModbusError,
    ModbusTcpClient,
)
from crevis_io import bits_to_word as _bits_to_word
from crevis_io import word_to_bits as _word_to_bits

SREG_VENDOR_ID = 0x1000
SREG_DEVICE_TYPE = 0x1001
SREG_PRODUCT_CODE = 0x1002
SREG_FW_REVISION = 0x1003
SREG_SERIAL = 0x1004
SREG_PRODUCT_NAME = 0x1005
SREG_WATCHDOG_TIME = 0x1020
SREG_IN_WORD_SIZE = 0x1104
SREG_OUT_WORD_SIZE = 0x1105
SREG_IN_BIT_SIZE = 0x1108
SREG_OUT_BIT_SIZE = 0x1109
SREG_SLOT_GT_NUMBER = 0x110E
SREG_SLOT_COUNT = 0x1110
SREG_SLOT_MODULE_ID = 0x1113
SREG_ERROR_STATUS = 0x1119
SREG_REVISION = 0x111D

CREVIS_VENDOR_ID = 0x02E5

EXPECTED_ADAPTER = 0x9089
EXPECTED_SLOTS = (0x12DF, 0x225F)

GBUS_ERRORS = {
    0x00: "No Error",
    0x01: "ERR_DIP_SWITCH",
    0x05: "INVALID_ATTR_VALUE",
    0x06: "TOO_MUCH_DATA",
    0x07: "VENDOR_ERROR",
    0x08: "NOT_EXPECTED_SLOT",
    0x09: "CRC_ERROR",
}


def format_bits(bits: Sequence[bool], label: str) -> str:
    count = len(bits)
    header = " ".join(f"{i:>2d}" for i in reversed(range(count)))
    state = " ".join(" #" if bits[i] else " ." for i in reversed(range(count)))
    return (
        f"  {'CH':<6}{header}\n"
        f"  {label:<6}{state}\n"
        f"  word = 0x{_bits_to_word(bits):04X}  "
        f"ON = {[i for i, b in enumerate(bits) if b] or '없음'}"
    )


def module_name(word: int, is_adapter: bool = False) -> str:
    prefix = "GL" if is_adapter else "GT"
    return f"{prefix}-{word:04X}"


def read_sreg(client: ModbusTcpClient, address: int, count: int = 1) -> List[int]:
    """특수 레지스터는 FC3/FC4 모두 허용되지만 주소 단위로 접근해야 한다."""
    return client.read_holding_registers(address, count)


def read_product_name(client: ModbusTcpClient) -> str:
    """0x1005 = 문자열 길이(워드), 이후 워드에 ASCII 문자열이 이어진다."""
    length = min(read_sreg(client, SREG_PRODUCT_NAME)[0], 64)
    if length == 0:
        return ""
    words = read_sreg(client, SREG_PRODUCT_NAME, 1 + (length + 1) // 2)
    raw = b"".join(struct.pack(">H", w) for w in words[1:])
    return raw[:length].split(b"\x00")[0].decode("ascii", "ignore")


def cmd_info(client: ModbusTcpClient, args: argparse.Namespace) -> int:
    print(f"[연결] {client.host}:{client.port} unit={client.unit}")

    vendor = read_sreg(client, SREG_VENDOR_ID)[0]
    device_type = read_sreg(client, SREG_DEVICE_TYPE)[0]
    product_code = read_sreg(client, SREG_PRODUCT_CODE)[0]
    fw = read_sreg(client, SREG_FW_REVISION)[0]
    serial = read_sreg(client, SREG_SERIAL, 2)

    print("\n[어댑터 식별] 0x1000~")
    print(f"  Vendor ID     : 0x{vendor:04X} "
          f"({'Crevis' if vendor == CREVIS_VENDOR_ID else '알 수 없음'})")
    print(f"  Device Type   : 0x{device_type:04X}")
    print(f"  Product Code  : 0x{product_code:04X}")
    print(f"  Firmware Rev  : {fw >> 8}.{fw & 0xFF:02d}")
    print(f"  Serial        : 0x{serial[0]:04X}{serial[1]:04X}")

    try:
        print(f"  Product Name  : {read_product_name(client)!r}")
    except ModbusError as exc:
        print(f"  Product Name  : 읽기 실패 ({exc})")

    in_words = read_sreg(client, SREG_IN_WORD_SIZE)[0]
    out_words = read_sreg(client, SREG_OUT_WORD_SIZE)[0]
    in_bits = read_sreg(client, SREG_IN_BIT_SIZE)[0]
    out_bits = read_sreg(client, SREG_OUT_BIT_SIZE)[0]
    update_us = read_sreg(client, 0x110A)[0]
    watchdog = read_sreg(client, SREG_WATCHDOG_TIME)[0]

    print("\n[프로세스 이미지] 0x1100~")
    print(f"  입력 워드/비트 : {in_words} word / {in_bits} bit  (base 0x{ADDR_INPUT_WORD:04X}, "
          f"bit 0x{ADDR_INPUT_BIT:04X})")
    print(f"  출력 워드/비트 : {out_words} word / {out_bits} bit  (base 0x{ADDR_OUTPUT_WORD:04X}, "
          f"bit 0x{ADDR_OUTPUT_BIT:04X})")
    print(f"  I/O 갱신 주기  : {update_us} us")
    print(f"  워치독         : {watchdog * 100} ms ({'비활성' if watchdog == 0 else '활성'})")

    slot_count = read_sreg(client, SREG_SLOT_COUNT)[0]
    gt_numbers = read_sreg(client, SREG_SLOT_GT_NUMBER, min(slot_count + 1, 33))
    module_ids = read_sreg(client, SREG_SLOT_MODULE_ID, min(slot_count + 1, 33))

    print(f"\n[확장 슬롯] 개수 = {slot_count}")
    print(f"  #0  {module_name(gt_numbers[0], is_adapter=True):<10} "
          f"module_id=0x{module_ids[0]:04X}  (어댑터)")
    for idx in range(1, min(slot_count + 1, len(gt_numbers))):
        expected = EXPECTED_SLOTS[idx - 1] if idx - 1 < len(EXPECTED_SLOTS) else None
        mark = ""
        if expected is not None:
            mark = "OK" if gt_numbers[idx] == expected else f"불일치(기대 {module_name(expected)})"
        print(f"  #{idx}  {module_name(gt_numbers[idx]):<10} "
              f"module_id=0x{module_ids[idx]:04X}  {mark}")

    status = read_sreg(client, SREG_ERROR_STATUS)[0]
    revision = read_sreg(client, SREG_REVISION)[0]
    mb_status, bus_status = status >> 8, status & 0xFF
    print("\n[상태] 0x1119")
    print(f"  Modbus 상태   : 0x{mb_status:02X}")
    print(f"  G-Bus 상태    : 0x{bus_status:02X} "
          f"({GBUS_ERRORS.get(bus_status, 'UNKNOWN')})")
    print(f"  G-Series Rev  : 0x{revision:04X}")

    ok = True
    if vendor != CREVIS_VENDOR_ID:
        print("\n  경고: Crevis 벤더 ID가 아닙니다.")
        ok = False
    if gt_numbers[0] != EXPECTED_ADAPTER:
        print(f"\n  경고: 어댑터가 {module_name(EXPECTED_ADAPTER, True)} 가 아닙니다.")
        ok = False
    if tuple(gt_numbers[1 : 1 + len(EXPECTED_SLOTS)]) != EXPECTED_SLOTS:
        print("\n  경고: 슬롯 구성이 기대값(GT-12DF, GT-225F)과 다릅니다.")
        ok = False
    if bus_status != 0:
        print("\n  경고: G-Bus 오류 상태입니다.")
        ok = False
    if in_bits < DI_POINTS or out_bits < DO_POINTS:
        print("\n  경고: 프로세스 이미지 크기가 16점 DI/DO 구성보다 작습니다.")
        ok = False

    print("\n결과: " + ("구성 정상" if ok else "구성 확인 필요"))
    return 0 if ok or args.lenient else 1


def read_di(client: ModbusTcpClient, offset: int, points: int) -> List[bool]:
    return client.read_discrete_inputs(ADDR_INPUT_BIT + offset, points)


def read_do(client: ModbusTcpClient, offset: int, points: int) -> List[bool]:
    return client.read_coils(ADDR_OUTPUT_BIT + offset, points)


def cmd_di(client: ModbusTcpClient, args: argparse.Namespace) -> int:
    bits = read_di(client, args.di_offset, args.points)
    word = client.read_input_registers(ADDR_INPUT_WORD + args.di_offset // 16, 1)[0]

    print(f"[DI] GT-12DF  bit 0x{ADDR_INPUT_BIT + args.di_offset:04X} / "
          f"word 0x{ADDR_INPUT_WORD + args.di_offset // 16:04X}")
    print(format_bits(bits, "DI"))
    if _bits_to_word(bits) != (word & ((1 << args.points) - 1)):
        print(f"  참고: 비트 읽기와 워드 읽기(0x{word:04X})가 다릅니다 "
              f"(스캔 시점 차이일 수 있음).")

    if not args.watch:
        return 0

    print(f"\n[감시] {args.interval}s 주기, Ctrl+C 로 종료")
    prev = bits
    try:
        while True:
            time.sleep(args.interval)
            now = read_di(client, args.di_offset, args.points)
            changed = [i for i in range(args.points) if now[i] != prev[i]]
            if changed:
                stamp = time.strftime("%H:%M:%S")
                for ch in changed:
                    print(f"  {stamp}  CH{ch:02d}  {'OFF -> ON' if now[ch] else 'ON -> OFF'}")
                print(f"  word = 0x{_bits_to_word(now):04X}")
                prev = now
    except KeyboardInterrupt:
        print("\n종료")
    return 0


def _confirm(args: argparse.Namespace, message: str) -> bool:
    if args.yes:
        return True
    try:
        return input(f"{message} [y/N] ").strip().lower() in ("y", "yes")
    except EOFError:
        return False


def cmd_do(client: ModbusTcpClient, args: argparse.Namespace) -> int:
    base = ADDR_OUTPUT_BIT + args.do_offset
    print(f"[DO] GT-225F  bit 0x{base:04X} / "
          f"word 0x{ADDR_OUTPUT_WORD + args.do_offset // 16:04X}")

    if args.read or (args.ch is None and args.word is None
                     and not args.all_on and not args.all_off):
        print(format_bits(read_do(client, args.do_offset, args.points), "DO"))
        return 0

    if args.ch is not None:
        if args.on == args.off:
            print("오류: --ch 는 --on 또는 --off 중 하나와 함께 사용해야 합니다.", file=sys.stderr)
            return 2
        if not 0 <= args.ch < args.points:
            print(f"오류: 채널 범위는 0~{args.points - 1} 입니다.", file=sys.stderr)
            return 2
        if not _confirm(args, f"DO CH{args.ch} 를 {'ON' if args.on else 'OFF'} 합니다."):
            print("취소")
            return 1
        client.write_coil(base + args.ch, args.on)
    else:
        if args.all_on:
            target = (1 << args.points) - 1
        elif args.all_off:
            target = 0
        else:
            target = args.word
        if not _confirm(args, f"DO 전체를 0x{target:04X} 로 씁니다."):
            print("취소")
            return 1
        client.write_coils(base, _word_to_bits(target, args.points))

    time.sleep(args.settle)
    print(format_bits(read_do(client, args.do_offset, args.points), "DO"))
    return 0


def cmd_walk(client: ModbusTcpClient, args: argparse.Namespace) -> int:
    base = ADDR_OUTPUT_BIT + args.do_offset
    if not _confirm(args, f"DO {args.points}점을 순차 점등합니다 ({args.cycles}회)."):
        print("취소")
        return 1

    original = read_do(client, args.do_offset, args.points)
    print(f"[walk] 시작 상태 0x{_bits_to_word(original):04X}")
    failures = 0
    try:
        for cycle in range(args.cycles):
            for ch in range(args.points):
                client.write_coils(base, _word_to_bits(1 << ch, args.points))
                time.sleep(args.settle)
                bits = read_do(client, args.do_offset, args.points)
                di = read_di(client, args.di_offset, args.points) if args.show_di else None
                ok = _bits_to_word(bits) == (1 << ch)
                failures += 0 if ok else 1
                line = (f"  cycle {cycle + 1}/{args.cycles}  CH{ch:02d}  "
                        f"DO=0x{_bits_to_word(bits):04X}  {'OK' if ok else 'FAIL'}")
                if di is not None:
                    line += f"  DI=0x{_bits_to_word(di):04X}"
                print(line)
                time.sleep(max(args.delay - args.settle, 0.0))
    except KeyboardInterrupt:
        print("\n중단")
    finally:
        client.write_coils(base, _word_to_bits(0, args.points))
        print("  모든 출력 OFF 로 복귀")

    print(f"\n결과: 리드백 실패 {failures} 건")
    return 0 if failures == 0 else 1


def _parse_pairs(text: str, points: int) -> List[Tuple[int, int]]:
    pairs: List[Tuple[int, int]] = []
    for token in text.split(","):
        token = token.strip()
        if not token:
            continue
        do_ch, _, di_ch = token.partition(":")
        pair = (int(do_ch, 0), int(di_ch, 0))
        if not (0 <= pair[0] < points and 0 <= pair[1] < points):
            raise ValueError(f"채널 범위 초과: {token}")
        pairs.append(pair)
    if not pairs:
        raise ValueError("검사할 채널 쌍이 없습니다.")
    return pairs


def cmd_loopback(client: ModbusTcpClient, args: argparse.Namespace) -> int:
    """DO 출력을 DI 입력에 물려 놓은 배선(루프백)을 검증한다."""
    try:
        pairs = _parse_pairs(args.pairs, args.points)
    except ValueError as exc:
        print(f"오류: {exc}", file=sys.stderr)
        return 2

    if not _confirm(args, f"루프백 검사 {len(pairs)} 쌍을 실행합니다."):
        print("취소")
        return 1

    base = ADDR_OUTPUT_BIT + args.do_offset
    failures = 0
    try:
        for do_ch, di_ch in pairs:
            results = []
            for value in (False, True, False):
                client.write_coils(base, _word_to_bits((1 << do_ch) if value else 0, args.points))
                time.sleep(args.settle)
                results.append(read_di(client, args.di_offset, args.points)[di_ch])
            ok = results == [False, True, False]
            failures += 0 if ok else 1
            observed = "/".join("ON" if value else "OFF" for value in results)
            print(f"  DO CH{do_ch:02d} -> DI CH{di_ch:02d}  "
                  f"기대 OFF/ON/OFF, 측정 {observed}  {'OK' if ok else 'FAIL'}")
    except KeyboardInterrupt:
        print("\n중단")
    finally:
        client.write_coils(base, _word_to_bits(0, args.points))

    print(f"\n결과: 실패 {failures} 건 / 전체 {len(pairs)} 쌍")
    return 0 if failures == 0 else 1


def cmd_raw(client: ModbusTcpClient, args: argparse.Namespace) -> int:
    if args.fc in (1, 2):
        reader = client.read_coils if args.fc == 1 else client.read_discrete_inputs
        bits = reader(args.addr, args.count)
        print(f"FC{args.fc} 0x{args.addr:04X} x{args.count}")
        print(format_bits(bits, "BIT") if args.count <= 32
              else "".join("1" if b else "0" for b in bits))
        return 0
    if args.fc in (3, 4):
        reader = client.read_holding_registers if args.fc == 3 else client.read_input_registers
        words = reader(args.addr, args.count)
        print(f"FC{args.fc} 0x{args.addr:04X} x{args.count}")
        for i, word in enumerate(words):
            print(f"  0x{args.addr + i:04X}  0x{word:04X}  {word:>6d}")
        return 0
    print("오류: raw 는 FC 1, 2, 3, 4 만 지원합니다 (쓰기는 do 명령 사용).", file=sys.stderr)
    return 2


COMMANDS = ("info", "di", "do", "walk", "loopback", "raw")


def build_parser() -> argparse.ArgumentParser:
    # 공통 옵션은 서브커맨드에만 붙인다. 상위 파서에도 두면 서브파서가
    # 파싱할 때 기본값으로 되돌려 버린다 (argparse 서브파서 기본값 덮어쓰기).
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--host", default=DEFAULT_HOST, help=f"기본 {DEFAULT_HOST}")
    common.add_argument("--port", type=int, default=DEFAULT_PORT)
    common.add_argument("--unit", type=int, default=DEFAULT_UNIT, help="Modbus unit id")
    common.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    common.add_argument("--points", type=int, default=16, help="테스트할 채널 수 (기본 16)")
    common.add_argument("--di-offset", type=int, default=0,
                        help="입력 이미지 비트 오프셋 (DI 모듈이 첫 입력 슬롯이면 0)")
    common.add_argument("--do-offset", type=int, default=0,
                        help="출력 이미지 비트 오프셋 (DO 모듈이 첫 출력 슬롯이면 0)")
    common.add_argument("--settle", type=float, default=0.05,
                        help="쓰기 후 리드백까지 대기 시간(초)")
    common.add_argument("-y", "--yes", action="store_true", help="출력 구동 확인 프롬프트 생략")

    parser = argparse.ArgumentParser(
        description="Crevis GL-9089 + GT-12DF + GT-225F Modbus TCP 테스트",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    sub = parser.add_subparsers(dest="command")

    p_info = sub.add_parser("info", parents=[common],
                            help="어댑터/슬롯 구성 확인 (읽기 전용, 기본 명령)")
    p_info.add_argument("--lenient", action="store_true",
                        help="구성 불일치라도 종료 코드 0 반환")
    p_info.set_defaults(func=cmd_info)

    p_di = sub.add_parser("di", parents=[common], help="GT-12DF 입력 읽기")
    p_di.add_argument("--watch", action="store_true", help="변화 감시 모드")
    p_di.add_argument("--interval", type=float, default=0.2, help="감시 주기(초)")
    p_di.set_defaults(func=cmd_di)

    p_do = sub.add_parser("do", parents=[common], help="GT-225F 출력 읽기/쓰기")
    p_do.add_argument("--read", action="store_true", help="현재 출력 상태만 읽기")
    p_do.add_argument("--ch", type=int, help="대상 채널 (0~15)")
    p_do.add_argument("--on", action="store_true", help="--ch 채널 ON")
    p_do.add_argument("--off", action="store_true", help="--ch 채널 OFF")
    p_do.add_argument("--word", type=lambda s: int(s, 0), help="16점 일괄 쓰기 (예: 0x00FF)")
    p_do.add_argument("--all-on", action="store_true")
    p_do.add_argument("--all-off", action="store_true")
    p_do.set_defaults(func=cmd_do)

    p_walk = sub.add_parser("walk", parents=[common], help="출력 순차 점등 + 리드백 검증")
    p_walk.add_argument("--cycles", type=int, default=1)
    p_walk.add_argument("--delay", type=float, default=0.3, help="채널당 유지 시간(초)")
    p_walk.add_argument("--show-di", action="store_true", help="각 단계에서 DI 도 함께 표시")
    p_walk.set_defaults(func=cmd_walk)

    p_loop = sub.add_parser("loopback", parents=[common], help="DO->DI 배선 루프백 검증")
    p_loop.add_argument("--pairs", default="0:0",
                        help="DO:DI 채널 쌍 목록 (예: 0:0,1:1,2:5)")
    p_loop.set_defaults(func=cmd_loopback)

    p_raw = sub.add_parser("raw", parents=[common], help="임의 주소 읽기 (디버그)")
    p_raw.add_argument("--fc", type=int, required=True, choices=[1, 2, 3, 4])
    p_raw.add_argument("--addr", type=lambda s: int(s, 0), required=True)
    p_raw.add_argument("--count", type=int, default=1)
    p_raw.set_defaults(func=cmd_raw)

    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    tokens = list(sys.argv[1:] if argv is None else argv)
    if not tokens or (tokens[0] not in COMMANDS and tokens[0] not in ("-h", "--help")):
        tokens.insert(0, "info")

    parser = build_parser()
    args = parser.parse_args(tokens)

    try:
        with ModbusTcpClient(args.host, args.port, args.unit, args.timeout) as client:
            return args.func(client, args)
    except OSError as exc:
        print(f"연결 실패 {args.host}:{args.port} — {exc}", file=sys.stderr)
        print("  확인: ping, 어댑터 DIP 스위치 IP 설정, 같은 서브넷 여부, 24V 전원",
              file=sys.stderr)
        return 1
    except ModbusError as exc:
        print(f"Modbus 오류: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
