#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
crevis_client

크레비스 GL-9089 (MODBUS/TCP 네트워크 어댑터) 클라이언트. 외부 의존성 없이
동작하도록 MODBUS/TCP 프레임을 직접 만든다. 사용하는 기능코드는 FC 2/3/6/16.

주소 체계 (GL-9089 매뉴얼 7장):
  입력 워드 0x0000~  (FC 3/4)    입력 비트 0x0000~  (FC 2)
  출력 워드 0x0800~  (FC 3/6/16) 출력 비트 0x1000~  (FC 1/5/15)

상태등은 출력 워드 하나를 통째로 덮어쓰는 방식으로 제어한다. 채널별 코일을
따로 쓰면 색이 바뀌는 사이에 두 색이 동시에 켜지는 구간이 생기지만, 워드 단위
쓰기는 한 트랜잭션에 끝나므로 그런 중간 상태가 존재하지 않는다.
"""

import socket
import struct

# 프로세스 이미지 영역
INPUT_WORD_BASE = 0x0000
OUTPUT_WORD_BASE = 0x0800
INPUT_BIT_BASE = 0x0000
OUTPUT_BIT_BASE = 0x1000

# 특수 레지스터 (매뉴얼 8.3장)
REG_VENDOR_ID = 0x1000
REG_DEVICE_TYPE = 0x1001
REG_PRODUCT_CODE = 0x1002
REG_FW_REV = 0x1003
REG_WATCHDOG_TIME = 0x1020
REG_WATCHDOG_ERR_COUNT = 0x1022
REG_IP_ADDRESS = 0x1050
REG_SUBNET_MASK = 0x1051
REG_GATEWAY = 0x1052
REG_MAC = 0x1053
REG_OUT_WORD_START = 0x1103
REG_IN_WORD_SIZE = 0x1104
REG_OUT_WORD_SIZE = 0x1105
# 매뉴얼(rev1.02)에는 두 주소가 반대로 적혀 있으나, 실제 장비(fw 1.08)는 아래가 맞다.
# 0x110E 부터 [어댑터, 슬롯1, 슬롯2, ...] 의 GT 번호가 이어지고 0x1110 이 슬롯 개수다.
REG_SLOT_GT_NUMBERS = 0x110E
REG_SLOT_COUNT = 0x1110
REG_BUS_STATUS = 0x1119

VENDOR_ID_CREVIS = 0x02E5

# 상태등 배선: ch0 적색 / ch1 청색 / ch2 녹색 / ch3 부저 (GT-225F 싱크 출력)
CH_RED = 0
CH_BLUE = 1
CH_GREEN = 2
CH_BUZZER = 3

STATE_OFF = "off"
STATE_IDLE = "idle"
STATE_RUN = "run"
STATE_ERROR = "error"

# 상태별 마스크는 여기에만 정의한다. 호출부에서 비트를 OR 로 합치지 않으므로
# "두 색이 동시에 켜진 값" 자체가 코드에 존재하지 않는다.
LAMP_MASKS = {
    STATE_OFF: 0x0000,
    STATE_IDLE: 1 << CH_BLUE,
    STATE_RUN: 1 << CH_GREEN,
    STATE_ERROR: (1 << CH_RED) | (1 << CH_BUZZER),
}

# 에러 상태에서 부저만 끈 변형. 단속음은 이 값과 STATE_ERROR 를 번갈아 쓴다.
MASK_ERROR_SILENT = 1 << CH_RED


def mask_for_state(state, buzzer=True):
    """상태 이름을 출력 워드 값으로 바꾼다. 알 수 없는 상태는 대기색으로 둔다."""
    if state == STATE_ERROR and not buzzer:
        return MASK_ERROR_SILENT
    return LAMP_MASKS.get(state, LAMP_MASKS[STATE_IDLE])


def words_to_ip(words):
    """0x1050 형식(워드 안에서 바이트가 뒤집힌 형태)을 점 표기 주소로 바꾼다."""
    octets = []
    for word in words:
        octets.append(word & 0xFF)
        octets.append(word >> 8)
    return ".".join(str(o) for o in octets)


def ip_to_words(text):
    octets = [int(part) for part in text.split(".")]
    if len(octets) != 4:
        raise ValueError("ip must have 4 octets: %s" % text)
    return [octets[0] | (octets[1] << 8), octets[2] | (octets[3] << 8)]


def words_to_mac(words):
    octets = []
    for word in words:
        octets.append(word & 0xFF)
        octets.append(word >> 8)
    return "-".join("%02X" % o for o in octets)


class ModbusError(RuntimeError):
    """MODBUS 예외 응답 또는 프레임 오류."""


class CrevisClient(object):
    """GL-9089 단일 커넥션 클라이언트."""

    def __init__(self, host, port=502, unit=1, timeout=1.0):
        self.host = host
        self.port = port
        self.unit = unit
        self.timeout = timeout
        self._sock = None
        self._tid = 0

    # ------------------------------------------------------------------
    # 커넥션
    # ------------------------------------------------------------------
    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *_exc):
        self.close()

    @property
    def connected(self):
        return self._sock is not None

    def connect(self):
        self.close()
        sock = socket.create_connection((self.host, self.port), self.timeout)
        sock.settimeout(self.timeout)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._sock = sock

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    # ------------------------------------------------------------------
    # 프레임
    # ------------------------------------------------------------------
    def _request(self, pdu):
        if self._sock is None:
            raise ModbusError("not connected")
        self._tid = (self._tid + 1) & 0xFFFF
        header = struct.pack(">HHHB", self._tid, 0, len(pdu) + 1, self.unit)
        self._sock.sendall(header + pdu)

        tid, _proto, length, _unit, func = struct.unpack(">HHHBB", self._recv_exact(8))
        if tid != self._tid:
            raise ModbusError("transaction id mismatch: %d != %d" % (tid, self._tid))
        body = self._recv_exact(length - 2) if length > 2 else b""
        if func & 0x80:
            raise ModbusError(
                "exception 0x%02X (function 0x%02X)" % (body[0], func & 0x7F)
            )
        return body

    def _recv_exact(self, size):
        buf = b""
        while len(buf) < size:
            chunk = self._sock.recv(size - len(buf))
            if not chunk:
                raise ModbusError("connection closed by peer")
            buf += chunk
        return buf

    # ------------------------------------------------------------------
    # 기능코드
    # ------------------------------------------------------------------
    def read_registers(self, address, count=1):
        body = self._request(struct.pack(">BHH", 3, address, count))
        byte_count = body[0]
        return list(struct.unpack(">%dH" % (byte_count // 2), body[1:1 + byte_count]))

    def read_discrete_inputs(self, address, count):
        body = self._request(struct.pack(">BHH", 2, address, count))
        raw = body[1:1 + body[0]]
        return [bool(raw[i // 8] >> (i % 8) & 1) for i in range(count)]

    def write_register(self, address, value):
        self._request(struct.pack(">BHH", 6, address, value & 0xFFFF))

    def write_registers(self, address, values):
        payload = b"".join(struct.pack(">H", v & 0xFFFF) for v in values)
        self._request(
            struct.pack(">BHHB", 16, address, len(values), len(payload)) + payload
        )

    # ------------------------------------------------------------------
    # 상위 helper
    # ------------------------------------------------------------------
    def identity(self):
        """어댑터 식별/네트워크/슬롯 구성을 한 번에 읽어 dict 로 준다."""
        slot_count = self.read_registers(REG_SLOT_COUNT)[0]
        gt_numbers = self.read_registers(REG_SLOT_GT_NUMBERS, slot_count + 1)
        status = self.read_registers(REG_BUS_STATUS)[0]
        return {
            "vendor_id": self.read_registers(REG_VENDOR_ID)[0],
            "product_code": self.read_registers(REG_PRODUCT_CODE)[0],
            "firmware": self.read_registers(REG_FW_REV)[0],
            "ip": words_to_ip(self.read_registers(REG_IP_ADDRESS, 2)),
            "subnet": words_to_ip(self.read_registers(REG_SUBNET_MASK, 2)),
            "gateway": words_to_ip(self.read_registers(REG_GATEWAY, 2)),
            "mac": words_to_mac(self.read_registers(REG_MAC, 3)),
            "watchdog": self.read_registers(REG_WATCHDOG_TIME)[0],
            "input_words": self.read_registers(REG_IN_WORD_SIZE)[0],
            "output_words": self.read_registers(REG_OUT_WORD_SIZE)[0],
            "output_start": self.read_registers(REG_OUT_WORD_START)[0],
            "slot_count": slot_count,
            "gt_numbers": gt_numbers,
            "modbus_status": status >> 8,
            "gbus_status": status & 0xFF,
        }

    def set_watchdog(self, milliseconds):
        """워치독 타임아웃 설정. 이 시간 안에 요청이 없으면 출력이 fault 값으로 간다.

        단위는 100ms 이고 0 은 비활성이다. fault 시 실제 출력값은 모듈(GT-225F)의
        파라미터(Fault Action / Fault Value)에 따르므로, 통신 단절 시 적색+부저를
        켜려면 IO Guide 에서 해당 파라미터를 미리 잡아둬야 한다.
        """
        self.write_register(REG_WATCHDOG_TIME, int(round(milliseconds / 100.0)))

    def write_output_word(self, address, value):
        self.write_register(address, value)
