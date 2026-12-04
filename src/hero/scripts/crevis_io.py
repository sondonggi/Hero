#!/usr/bin/env python3
"""
crevis_io — Crevis FnIO G-Series 원격 I/O (Modbus TCP) 공용 라이브러리.

하드웨어 구성:
  Node   : GL-9089  MODBUS TCP/UDP Network Adapter  (192.168.1.31:502)
  Slot#1 : GT-12DF  Digital Input  16pt, Universal(Sink/Source), 24Vdc
  Slot#2 : GT-225F  Digital Output 16pt, Sink, 24Vdc/0.3A, 18RTB

두 개의 계층을 제공한다.
  ModbusTcpClient : FC 1/2/3/4/5/6/15 최소 구현 (외부 의존성 없음)
  ArmIoBoard      : robot_arm_io.yaml 의 이름 기반 채널 매핑 래퍼

신호 방향은 로봇 기준과 AMR 기준이 반대라는 점에 주의할 것.
  로봇 CI (입력)  <- AMR DO (GT-225F) : set_ci() / pulse_ci()
  로봇 CO (출력)  -> AMR DI (GT-12DF) : read_co() / read_inputs()
"""

from __future__ import annotations

import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence

try:
    import yaml
except ImportError:  # PyYAML 이 없으면 내장 기본값으로 동작한다.
    yaml = None  # type: ignore

DEFAULT_HOST = "192.168.1.31"
DEFAULT_PORT = 502
DEFAULT_UNIT = 1
DEFAULT_TIMEOUT = 2.0

# GL-9089 주소 맵 (Spec Rev 1.02)
ADDR_INPUT_WORD = 0x0000
ADDR_OUTPUT_WORD = 0x0800
ADDR_INPUT_BIT = 0x0000
ADDR_OUTPUT_BIT = 0x1000

DI_POINTS = 16
DO_POINTS = 16

MODBUS_EXCEPTIONS = {
    0x01: "ILLEGAL FUNCTION",
    0x02: "ILLEGAL DATA ADDRESS",
    0x03: "ILLEGAL DATA VALUE",
    0x04: "SLAVE DEVICE FAILURE",
    0x05: "ACKNOWLEDGE",
    0x06: "SLAVE DEVICE BUSY",
    0x08: "MEMORY PARITY ERROR",
    0x0A: "GATEWAY PATH UNAVAILABLE",
    0x0B: "GATEWAY TARGET DEVICE FAILED TO RESPOND",
}


class ModbusError(RuntimeError):
    pass


class ModbusTcpClient:
    """Modbus TCP 최소 구현 (FC 1, 2, 3, 4, 5, 6, 15)."""

    def __init__(
        self,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
        unit: int = DEFAULT_UNIT,
        timeout: float = DEFAULT_TIMEOUT,
    ) -> None:
        self.host = host
        self.port = port
        self.unit = unit
        self.timeout = timeout
        self._sock: Optional[socket.socket] = None
        self._tid = 0

    def __enter__(self) -> "ModbusTcpClient":
        self.connect()
        return self

    def __exit__(self, *_exc) -> None:
        self.close()

    @property
    def connected(self) -> bool:
        return self._sock is not None

    def connect(self) -> None:
        self._sock = socket.create_connection((self.host, self.port), self.timeout)
        self._sock.settimeout(self.timeout)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def _recv_exact(self, size: int) -> bytes:
        assert self._sock is not None
        buf = b""
        while len(buf) < size:
            chunk = self._sock.recv(size - len(buf))
            if not chunk:
                raise ModbusError("연결이 상대방에 의해 종료되었습니다.")
            buf += chunk
        return buf

    def _transact(self, fc: int, payload: bytes) -> bytes:
        if self._sock is None:
            raise ModbusError("소켓이 열려 있지 않습니다.")
        self._tid = (self._tid + 1) & 0xFFFF
        pdu = bytes([fc]) + payload
        self._sock.sendall(struct.pack(">HHHB", self._tid, 0, len(pdu) + 1, self.unit) + pdu)

        tid, proto, length, _unit = struct.unpack(">HHHB", self._recv_exact(7))
        if proto != 0 or length < 2:
            raise ModbusError(f"MBAP 헤더 이상: proto={proto} len={length}")
        body = self._recv_exact(length - 1)
        if tid != self._tid:
            raise ModbusError(f"트랜잭션 ID 불일치: 요청 {self._tid}, 응답 {tid}")
        if body[0] & 0x80:
            code = body[1]
            raise ModbusError(
                f"예외 응답 (FC 0x{fc:02X}): 0x{code:02X} "
                f"{MODBUS_EXCEPTIONS.get(code, 'UNKNOWN')}"
            )
        if body[0] != fc:
            raise ModbusError(f"함수 코드 불일치: 요청 0x{fc:02X}, 응답 0x{body[0]:02X}")
        return body[1:]

    @staticmethod
    def _unpack_bits(data: bytes, count: int) -> List[bool]:
        byte_count = data[0]
        payload = data[1 : 1 + byte_count]
        return [bool(payload[i // 8] >> (i % 8) & 1) for i in range(count)]

    @staticmethod
    def _pack_bits(values: Sequence[bool]) -> bytes:
        out = bytearray((len(values) + 7) // 8)
        for i, value in enumerate(values):
            if value:
                out[i // 8] |= 1 << (i % 8)
        return bytes(out)

    @staticmethod
    def _unpack_words(data: bytes) -> List[int]:
        byte_count = data[0]
        payload = data[1 : 1 + byte_count]
        return list(struct.unpack(f">{byte_count // 2}H", payload))

    def read_coils(self, address: int, count: int) -> List[bool]:
        return self._unpack_bits(self._transact(0x01, struct.pack(">HH", address, count)), count)

    def read_discrete_inputs(self, address: int, count: int) -> List[bool]:
        return self._unpack_bits(self._transact(0x02, struct.pack(">HH", address, count)), count)

    def read_holding_registers(self, address: int, count: int) -> List[int]:
        return self._unpack_words(self._transact(0x03, struct.pack(">HH", address, count)))

    def read_input_registers(self, address: int, count: int) -> List[int]:
        return self._unpack_words(self._transact(0x04, struct.pack(">HH", address, count)))

    def write_coil(self, address: int, value: bool) -> None:
        self._transact(0x05, struct.pack(">HH", address, 0xFF00 if value else 0x0000))

    def write_coils(self, address: int, values: Sequence[bool]) -> None:
        packed = self._pack_bits(values)
        self._transact(
            0x0F, struct.pack(">HHB", address, len(values), len(packed)) + packed
        )

    def write_register(self, address: int, value: int) -> None:
        self._transact(0x06, struct.pack(">HH", address, value & 0xFFFF))


def bits_to_word(bits: Sequence[bool]) -> int:
    word = 0
    for i, bit in enumerate(bits):
        if bit:
            word |= 1 << i
    return word


def word_to_bits(word: int, count: int) -> List[bool]:
    return [bool(word >> i & 1) for i in range(count)]


CONFIG_FILENAME = "robot_arm_io.yaml"


def default_config_path() -> Path:
    """설치된 share 디렉터리를 먼저 보고, 없으면 소스 트리 기준으로 찾는다."""
    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory("hero")) / "config" / CONFIG_FILENAME
        if share.is_file():
            return share
    except Exception:
        pass
    return Path(__file__).resolve().parents[1] / "config" / CONFIG_FILENAME

# 설정 파일이 없거나 PyYAML 이 없을 때 쓰는 내장 기본값 (배선 번호 일치 가정).
DEFAULT_OUTPUTS = {"mode_toggle": 0, "program_start": 1}
DEFAULT_INPUTS = {"error": 0, "boot_done": 1, "program_running": 2, "manual_mode": 3}


@dataclass
class Timing:
    connect_timeout_sec: float = 2.0
    connect_retry_sec: float = 2.0
    connect_max_wait_sec: float = 30.0
    boot_timeout_sec: float = 180.0
    error_check_delay_sec: float = 1.0
    pulse_ms: int = 300
    mode_settle_timeout_sec: float = 5.0
    start_confirm_timeout_sec: float = 10.0
    poll_interval_sec: float = 0.1
    debounce_samples: int = 3
    max_retries: int = 3


@dataclass
class IoConfig:
    host: str = DEFAULT_HOST
    port: int = DEFAULT_PORT
    unit: int = DEFAULT_UNIT
    di_offset: int = 0
    do_offset: int = 0
    program_start_mode: str = "level"  # "level" | "pulse"
    outputs: Dict[str, int] = field(default_factory=lambda: dict(DEFAULT_OUTPUTS))
    inputs: Dict[str, int] = field(default_factory=lambda: dict(DEFAULT_INPUTS))
    timing: Timing = field(default_factory=Timing)
    source_path: Optional[Path] = None  # 실제로 읽은 설정 파일 (내장 기본값이면 None)

    @classmethod
    def load(cls, path: Optional[Path] = None) -> "IoConfig":
        cfg = cls()
        cfg_path = Path(path) if path is not None else default_config_path()
        if yaml is None or not cfg_path.is_file():
            return cfg
        cfg.source_path = cfg_path

        with cfg_path.open("r", encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}

        crevis = raw.get("crevis", {}) or {}
        cfg.host = str(crevis.get("host", cfg.host))
        cfg.port = int(crevis.get("port", cfg.port))
        cfg.unit = int(crevis.get("unit", cfg.unit))
        cfg.di_offset = int(crevis.get("di_offset", cfg.di_offset))
        cfg.do_offset = int(crevis.get("do_offset", cfg.do_offset))

        cfg.outputs = {k: int(v) for k, v in (raw.get("outputs") or cfg.outputs).items()}
        cfg.inputs = {k: int(v) for k, v in (raw.get("inputs") or cfg.inputs).items()}

        behavior = raw.get("behavior", {}) or {}
        cfg.program_start_mode = str(
            behavior.get("program_start_mode", cfg.program_start_mode)
        ).lower()

        timing = raw.get("timing", {}) or {}
        for key, value in timing.items():
            if hasattr(cfg.timing, key):
                current = getattr(cfg.timing, key)
                setattr(cfg.timing, key, type(current)(value))

        cfg.validate()
        return cfg

    def validate(self) -> None:
        missing_out = set(DEFAULT_OUTPUTS) - set(self.outputs)
        missing_in = set(DEFAULT_INPUTS) - set(self.inputs)
        if missing_out:
            raise ValueError(f"outputs 설정에 누락된 신호: {sorted(missing_out)}")
        if missing_in:
            raise ValueError(f"inputs 설정에 누락된 신호: {sorted(missing_in)}")
        for name, ch in self.outputs.items():
            if not 0 <= ch < DO_POINTS:
                raise ValueError(f"outputs.{name} 채널 범위 초과: {ch}")
        for name, ch in self.inputs.items():
            if not 0 <= ch < DI_POINTS:
                raise ValueError(f"inputs.{name} 채널 범위 초과: {ch}")
        if self.program_start_mode not in ("level", "pulse"):
            raise ValueError(
                f"behavior.program_start_mode 는 level 또는 pulse 여야 합니다: "
                f"{self.program_start_mode}"
            )


class ArmIoBoard:
    """robot_arm_io.yaml 의 이름으로 로봇 CI/CO 를 다루는 스레드 안전 래퍼."""

    def __init__(self, config: Optional[IoConfig] = None) -> None:
        self.config = config or IoConfig()
        self._client = ModbusTcpClient(
            self.config.host,
            self.config.port,
            self.config.unit,
            self.config.timing.connect_timeout_sec,
        )
        self._lock = threading.RLock()

    def __enter__(self) -> "ArmIoBoard":
        self.connect()
        return self

    def __exit__(self, *_exc) -> None:
        self.close()

    @property
    def connected(self) -> bool:
        return self._client.connected

    def connect(self) -> None:
        with self._lock:
            self._client.close()
            self._client.connect()

    def close(self) -> None:
        with self._lock:
            self._client.close()

    def connect_with_retry(self, max_wait_sec: Optional[float] = None) -> None:
        """IO 어댑터가 뜰 때까지 재시도. 끝내 실패하면 마지막 예외를 올린다."""
        timing = self.config.timing
        deadline = time.monotonic() + (
            timing.connect_max_wait_sec if max_wait_sec is None else max_wait_sec
        )
        last: Exception = ModbusError("연결 시도 없음")
        while True:
            try:
                self.connect()
                return
            except (OSError, ModbusError) as exc:
                last = exc
                if time.monotonic() >= deadline:
                    raise last
                time.sleep(timing.connect_retry_sec)

    def _retry(self, fn, *args):
        """끊긴 소켓은 한 번 재연결하고 다시 시도한다."""
        with self._lock:
            try:
                return fn(*args)
            except (OSError, ModbusError):
                self._client.close()
                self._client.connect()
                return fn(*args)

    # ----- 로봇 CO (AMR DI) 읽기 -----

    def read_di_bits(self) -> List[bool]:
        return self._retry(
            self._client.read_discrete_inputs, ADDR_INPUT_BIT + self.config.di_offset, DI_POINTS
        )

    def read_inputs(self) -> Dict[str, bool]:
        bits = self.read_di_bits()
        return {name: bits[ch] for name, ch in self.config.inputs.items()}

    def read_co(self, name: str) -> bool:
        return self.read_di_bits()[self._input_channel(name)]

    def read_di_word(self) -> int:
        return bits_to_word(self.read_di_bits())

    # ----- 로봇 CI (AMR DO) 쓰기 -----

    def read_do_bits(self) -> List[bool]:
        return self._retry(
            self._client.read_coils, ADDR_OUTPUT_BIT + self.config.do_offset, DO_POINTS
        )

    def read_ci(self, name: str) -> bool:
        return self.read_do_bits()[self._output_channel(name)]

    def set_ci(self, name: str, value: bool) -> None:
        ch = self._output_channel(name)
        self._retry(
            self._client.write_coil, ADDR_OUTPUT_BIT + self.config.do_offset + ch, bool(value)
        )

    def pulse_ci(self, name: str, duration_ms: Optional[int] = None) -> None:
        ms = self.config.timing.pulse_ms if duration_ms is None else duration_ms
        self.set_ci(name, True)
        try:
            time.sleep(ms / 1000.0)
        finally:
            self.set_ci(name, False)

    def all_ci_off(self) -> None:
        """설정에 등록된 출력만 끈다. 미등록 채널(다른 용도 배선)은 건드리지 않는다."""
        for name in self.config.outputs:
            self.set_ci(name, False)

    # ----- 내부 -----

    def _input_channel(self, name: str) -> int:
        try:
            return self.config.inputs[name]
        except KeyError:
            raise KeyError(f"알 수 없는 입력 신호: {name}") from None

    def _output_channel(self, name: str) -> int:
        try:
            return self.config.outputs[name]
        except KeyError:
            raise KeyError(f"알 수 없는 출력 신호: {name}") from None


def describe_inputs(states: Dict[str, bool]) -> str:
    """로그용 한 줄 요약: 'error=OFF boot_done=ON ...'"""
    order = ["error", "boot_done", "program_running", "manual_mode"]
    keys = [k for k in order if k in states] + [k for k in states if k not in order]
    return " ".join(f"{k}={'ON' if states[k] else 'OFF'}" for k in keys)
