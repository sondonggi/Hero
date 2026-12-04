# -*- coding: utf-8 -*-
"""
Syscall RF 벨 수신기 시리얼 입출력 모듈 (Ntt Works 통신 프로토콜 Ver.0.4)

bell_rf_test.py 의 검증된 로직을 재사용 가능한 형태로 정리한 것.
- pyserial 등 외부 의존성 없이 표준 라이브러리(termios)만 사용
- 시리얼 설정: 115200 baud, 8 data bit, no parity, 1 stop bit
- USB 재연결(노드 동작 중 뽑았다 꽂기) 대응
"""

import glob
import os
import select
import termios
import time

VERSION = 0x03
FLAGS = 0x01

# --- 프로토콜 옵션 (PDF Option Info) ---
OPT_A501 = 0xA501  # 서버 확인 - 재접속/부팅 시 (디바이스->PC)
OPT_A505 = 0xA505  # 무선 송신기 신호 발생 = 벨 눌림 (디바이스->PC)
OPT_A511 = 0xA511  # 디바이스 연결 확인 응답 (디바이스->PC)
OPT_A514 = 0xA514  # 무선 송신기 신호 송신요청 응답 (디바이스->PC)
OPT_C501 = 0xC501  # 서버 준비 확인 응답 (PC->디바이스)
OPT_C505 = 0xC505  # 무선 송신기 신호 발생 응답 = ACK (PC->디바이스)
OPT_C511 = 0xC511  # 디바이스 라인 체크 (PC->디바이스)
OPT_C514 = 0xC514  # 무선 송신기 신호 송신요청 (PC->디바이스)

# 디바이스(수신기)가 보내는 옵션 - 포트 자동탐지 시 이 신호가 나오면 수신기로 판단
DEVICE_OPTIONS = {OPT_A501, OPT_A505, OPT_A511, OPT_A514}

# Button Info: Call(0F, 03), Clear(07)
BUTTON_CALL = {0x0F, 0x03}
BUTTON_CLEAR = {0x07}


def checksum(data: bytes) -> int:
    """sum의 캐리 니블을 버린 값(하위 1바이트)의 2의 보수."""
    return (-sum(data)) & 0xFF


def hexstr(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


def build_result_packet(option: int, result: int = 0x00) -> bytes:
    """8바이트 응답 패킷(Option + Result). C505 ACK / C501 / C511 등."""
    body = bytes([
        VERSION, FLAGS,
        0x00, 0x08,
        (option >> 8) & 0xFF, option & 0xFF,
        result & 0xFF,
    ])
    return body + bytes([checksum(body)])


def build_ack() -> bytes:
    """벨 수신(A505)에 대한 C505 ACK."""
    return build_result_packet(OPT_C505)


def build_c501() -> bytes:
    """연결상태(A501)에 대한 C501 응답. 미응답 시 디바이스가 리셋되므로 중요."""
    return build_result_packet(OPT_C501)


def build_c511() -> bytes:
    """디바이스 라인 체크 요청(C511). 응답으로 A511이 와야 정상."""
    return build_result_packet(OPT_C511)


# 다른 노드가 쓰는 포트(udev 심볼릭 링크). 자동탐지에서 열면 termios 설정을 바꾸고
# 데이터를 가로채서 해당 노드(md_robot_node)가 죽는다.
RESERVED_PORT_LINKS = ("/dev/ttymotor",)


def list_serial_ports() -> list:
    reserved = {os.path.realpath(p) for p in RESERVED_PORT_LINKS if os.path.exists(p)}
    ports = sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/ttyACM*"))
    return [p for p in ports if os.path.realpath(p) not in reserved]


def find_ports_by_id(keyword: str) -> list:
    """/dev/serial/by-id 에서 keyword(예: 'CP2102N')를 포함하는 안정적 노드 찾기."""
    base = "/dev/serial/by-id"
    found = []
    try:
        for name in sorted(os.listdir(base)):
            if keyword in name:
                found.append(os.path.realpath(os.path.join(base, name)))
    except OSError:
        pass
    return found


def open_serial(port: str, baud: int = 115200, rtscts: bool = False) -> int:
    """termios로 시리얼 포트를 raw 모드(115200 8N1)로 연다. fd 반환."""
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)

    attrs = termios.tcgetattr(fd)
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attrs
    speed = getattr(termios, f"B{baud}", termios.B115200)

    cflag |= termios.CLOCAL | termios.CREAD
    cflag &= ~termios.PARENB
    cflag &= ~termios.CSTOPB
    cflag &= ~termios.CSIZE
    cflag |= termios.CS8
    if hasattr(termios, "CRTSCTS"):
        if rtscts:
            cflag |= termios.CRTSCTS
        else:
            cflag &= ~termios.CRTSCTS

    iflag &= ~(termios.IXON | termios.IXOFF | termios.IXANY)
    iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK |
               termios.ISTRIP | termios.INLCR | termios.IGNCR | termios.ICRNL)
    oflag &= ~termios.OPOST
    lflag &= ~(termios.ICANON | termios.ECHO | termios.ECHOE |
               termios.ECHONL | termios.ISIG | termios.IEXTEN)

    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0

    termios.tcsetattr(fd, termios.TCSANOW,
                      [iflag, oflag, cflag, lflag, speed, speed, cc])
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def iter_frames(buf: bytearray):
    """버퍼에서 완전한 프레임을 꺼내며 yield. 소비한 만큼 buf에서 제거한다."""
    while True:
        start = buf.find(b"\x03")           # Version=0x03 헤더 동기화
        if start == -1:
            buf.clear()
            return
        if start > 0:
            del buf[:start]
        if len(buf) < 4:
            return
        if buf[1] != FLAGS:
            del buf[0]
            continue
        length = (buf[2] << 8) | buf[3]
        if length < 5 or length > 64:
            del buf[0]
            continue
        if len(buf) < length:
            return
        pkt = bytes(buf[:length])
        del buf[:length]
        yield pkt


def option_of(pkt: bytes) -> int:
    return (pkt[4] << 8) | pkt[5]


def parse_a505(pkt: bytes) -> dict:
    """A505(벨) 패킷 해석. {id, button, bell_info, model, fw} 반환."""
    return {
        "model": (pkt[6] << 8) | pkt[7],
        "fw": (pkt[8] << 8) | pkt[9],
        "id": pkt[10:14].hex().upper(),
        "button": pkt[14],
        "bell_info": pkt[15],
    }


def autodetect_bell_port(baud: int, rtscts: bool = False, timeout: float = 6.0,
                         log=print) -> str | None:
    """수신기 포트를 ttyUSB 번호와 무관하게 자동으로 찾는다.

    1) /dev/serial/by-id 에 CP2102N(현재 수신기 칩)이 유일하면 바로 사용
    2) 아니면 모든 후보 포트를 열어 디바이스 신호(A501 등)가 나오는 포트를 탐지(읽기만)
    """
    ports = list_serial_ports()
    if not ports:
        return None

    cp2102n = [p for p in find_ports_by_id("CP2102N") if p in ports]
    if len(cp2102n) == 1:
        if log:
            log(f"by-id로 수신기 확인: {cp2102n[0]}")
        return cp2102n[0]

    if log:
        log(f"수신기 포트 자동 검색중... (최대 {timeout:.0f}초)")
    conns = {}
    for p in ports:
        try:
            fd = open_serial(p, baud, rtscts)
            conns[fd] = {"port": p, "buf": bytearray()}
        except OSError:
            pass
    if not conns:
        return None

    found = None
    deadline = time.time() + timeout
    try:
        while found is None and time.time() < deadline:
            r, _, _ = select.select(list(conns), [], [], 0.2)
            for fd in r:
                c = conns[fd]
                try:
                    chunk = os.read(fd, 256)
                except OSError:
                    continue
                if not chunk:
                    continue
                c["buf"].extend(chunk)
                for pkt in iter_frames(c["buf"]):
                    if checksum(pkt[:-1]) == pkt[-1] and option_of(pkt) in DEVICE_OPTIONS:
                        found = c["port"]
                        break
                if found:
                    break
    finally:
        for fd in conns:
            os.close(fd)
    return found


class BellSerial:
    """수신기 한 대와의 시리얼 연결을 관리. 자동탐지 + 재연결 + 프레임 수신/응답."""

    def __init__(self, port: str = "", baud: int = 115200, rtscts: bool = False,
                 log=print):
        self.port_arg = port or ""
        self.baud = baud
        self.rtscts = rtscts
        self.log = log if log else (lambda *_: None)
        self.fd = None
        self.port = None
        self.buf = bytearray()

    def is_open(self) -> bool:
        return self.fd is not None

    def connect(self) -> bool:
        """포트를 연다. port_arg 가 비면 자동탐지. 성공 시 True."""
        port = self.port_arg or autodetect_bell_port(
            self.baud, self.rtscts, log=self.log)
        if not port:
            return False
        try:
            self.fd = open_serial(port, self.baud, self.rtscts)
            self.port = port
            self.buf = bytearray()
            self.log(f"연결됨: {port} @ {self.baud} 8N1")
            return True
        except OSError as e:
            self.log(f"포트 열기 실패 {port}: {e}")
            self.fd = None
            self.port = None
            return False

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
        self.fd = None
        self.port = None

    def poll(self) -> list:
        """수신 버퍼를 비우고 완전한 프레임(raw bytes) 리스트를 반환.
        연결이 끊기면 내부적으로 close() 하고 빈 리스트 반환."""
        if self.fd is None:
            return []
        try:
            r, _, _ = select.select([self.fd], [], [], 0)
            if r:
                chunk = os.read(self.fd, 512)
                if chunk == b"":
                    # EOF = 장치 분리
                    self.log("수신기 연결 끊김(EOF)")
                    self.close()
                    return []
                self.buf.extend(chunk)
        except OSError as e:
            self.log(f"수신기 읽기 오류(연결 끊김): {e}")
            self.close()
            return []
        return list(iter_frames(self.buf))

    def write(self, data: bytes) -> bool:
        if self.fd is None:
            return False
        try:
            os.write(self.fd, data)
            return True
        except OSError as e:
            self.log(f"수신기 쓰기 오류(연결 끊김): {e}")
            self.close()
            return False
