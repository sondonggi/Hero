#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Livox 라이다 탐색 (Livox-SDK2 discovery 프로토콜, 드라이버/ROS 불필요).

브로드캐스트 탐색 패킷을 보내고 응답한 라이다의 IP/기종/시리얼을 출력한다.
핑 스캔과 달리 라이다만 응답하고, 기종 코드(MID-360 vs Mid-360S 등)까지 알 수 있다.
livox_ros_driver2_node 가 실행 중이면 56000 포트를 선점하므로 먼저 끄고 실행한다.

사용 예:
    ./livox_discover.py                 # 사람이 읽는 출력
    ./livox_discover.py --plain         # "IP DEV_TYPE MODEL SN" (스크립트용)
    ./livox_discover.py --host-ip 192.168.1.5 --timeout 3
"""

import argparse
import binascii
import select
import socket
import struct
import sys
import time

DISCOVERY_PORT = 56000

# Livox-SDK2 include/livox_lidar_def.h (LivoxLidarDeviceType)
MODELS = {
    9: "MID-360",
    10: "HAP",
    35: "Mid-360S",
    40: "Avia2",
    41: "Mid-360L",
}


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def discovery_packet() -> bytes:
    # sof, version, length, seq, cmd_id(0x0000=discovery), cmd_type, sender_type, resv
    header = struct.pack('<BBHIHBB6s', 0xAA, 0, 24, 1, 0x0000, 0, 0, b'\0' * 6)
    return header + struct.pack('<H', crc16_ccitt(header)) + struct.pack('<I', binascii.crc32(b''))


def discover(host_ip: str, timeout: float) -> dict:
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    tx.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    tx.bind((host_ip, DISCOVERY_PORT))
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind(('255.255.255.255', DISCOVERY_PORT))

    found = {}
    pkt = discovery_packet()
    deadline = time.time() + timeout
    next_send = 0.0
    while time.time() < deadline:
        if time.time() >= next_send:
            tx.sendto(pkt, ('255.255.255.255', DISCOVERY_PORT))
            next_send = time.time() + 0.5
        ready, _, _ = select.select([tx, rx], [], [], 0.1)
        for sock in ready:
            data, addr = sock.recvfrom(2048)
            if addr[0] == host_ip or len(data) < 48 or data[0] != 0xAA:
                continue
            body = data[24:]
            dev_type = body[1]
            serial = body[2:18].rstrip(b'\0').decode(errors='replace')
            ip = '.'.join(str(b) for b in body[18:22])
            found[ip] = (dev_type, MODELS.get(dev_type, f"unknown({dev_type})"), serial)
    tx.close()
    rx.close()
    return found


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host-ip', default='192.168.1.5', help='라이다 LAN 쪽 이 PC의 IP')
    ap.add_argument('--timeout', type=float, default=3.0)
    ap.add_argument('--plain', action='store_true', help='"IP DEV_TYPE MODEL SN" 형식으로 출력')
    args = ap.parse_args()

    try:
        found = discover(args.host_ip, args.timeout)
    except OSError as e:
        print(f"discovery failed: {e} (host IP {args.host_ip} 설정? 드라이버 실행 중?)", file=sys.stderr)
        return 2

    for ip, (dev_type, model, serial) in sorted(found.items()):
        if args.plain:
            print(ip, dev_type, model, serial)
        else:
            print(f"{ip:15s}  {model:10s} (type {dev_type})  S/N {serial}")
    if not found and not args.plain:
        print("응답한 Livox 라이다 없음 (전원/케이블/호스트 IP 확인)", file=sys.stderr)
    return 0 if found else 1


if __name__ == '__main__':
    sys.exit(main())
