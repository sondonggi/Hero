#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""크레비스 GL-9089 점검용 CLI (amr_io 패키지 빌드 없이도 동작한다).

사용 예:
    ./crevis_io.py --host 192.168.1.31 info
    ./crevis_io.py --host 192.168.1.31 lamp error
    ./crevis_io.py --host 192.168.1.31 raw 0x0009
    ./crevis_io.py --host 192.168.1.31 din
    ./crevis_io.py --host 192.168.0.100 set-ip 192.168.1.31
"""

import argparse
import sys
import time
from pathlib import Path

try:
    from amr_io import crevis_client as cc
except ImportError:  # 워크스페이스를 source 하지 않았을 때 소스 트리에서 직접 로드
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src' / 'amr_io'))
    from amr_io import crevis_client as cc


def cmd_info(client):
    info = client.identity()
    print('vendor id      : 0x%04X (0x%04X = Crevis)' % (info['vendor_id'], cc.VENDOR_ID_CREVIS))
    print('product code   : 0x%04X' % info['product_code'])
    print('firmware rev   : %d.%02d' % (info['firmware'] >> 8, info['firmware'] & 0xFF))
    print('ip address     : %s' % info['ip'])
    print('subnet mask    : %s' % info['subnet'])
    print('gateway        : %s' % info['gateway'])
    print('mac address    : %s' % info['mac'])
    print('watchdog       : %d (x100ms, 0 = disabled)' % info['watchdog'])
    print('input image    : %d word(s) @ 0x%04X' % (info['input_words'], cc.INPUT_WORD_BASE))
    print('output image   : %d word(s) @ 0x%04X' % (info['output_words'], info['output_start']))
    print('status         : modbus=0x%02X g-bus=0x%02X (0 = no error)'
          % (info['modbus_status'], info['gbus_status']))
    print('expansion slots: %d' % info['slot_count'])
    for index, number in enumerate(info['gt_numbers']):
        label = 'adapter' if index == 0 else 'slot #%d' % index
        prefix = 'GL' if index == 0 else 'GT'
        print('  %-9s %s-%04X' % (label, prefix, number))

    if info['output_words']:
        current = client.read_registers(info['output_start'], info['output_words'])
        print('output now     : %s' % ' '.join('0x%04X' % w for w in current))
    return 0


def cmd_lamp(client, state, out_word):
    mask = cc.LAMP_MASKS[state]
    client.write_output_word(out_word, mask)
    print('%s -> 0x%04X @ 0x%04X' % (state, mask, out_word))
    return 0


def cmd_raw(client, value, out_word):
    client.write_output_word(out_word, value)
    print('0x%04X -> 0x%04X' % (value, out_word))
    return 0


def cmd_blink(client, out_word, period, count):
    """적색 점등 + 부저 단속음. 매 주기마다 워드 전체를 다시 쓴다."""
    try:
        for i in range(count):
            mask = cc.mask_for_state(cc.STATE_ERROR, buzzer=(i % 2 == 0))
            client.write_output_word(out_word, mask)
            time.sleep(period / 2.0)
    finally:
        client.write_output_word(out_word, cc.LAMP_MASKS[cc.STATE_IDLE])
    return 0


def cmd_din(client, count):
    bits = client.read_discrete_inputs(cc.INPUT_BIT_BASE, count)
    for index, value in enumerate(bits):
        print('  DI%-3d %s' % (index, 'ON' if value else 'off'))
    return 0


def cmd_set_ip(client, ip, subnet, gateway):
    client.write_registers(cc.REG_IP_ADDRESS, cc.ip_to_words(ip))
    client.write_registers(cc.REG_SUBNET_MASK, cc.ip_to_words(subnet))
    client.write_registers(cc.REG_GATEWAY, cc.ip_to_words(gateway))
    print('ip=%s subnet=%s gateway=%s 기록 완료. 전원을 재투입하면 적용된다.'
          % (ip, subnet, gateway))
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description='Crevis GL-9089 MODBUS/TCP 점검 도구')
    parser.add_argument('--host', default='192.168.1.31')
    parser.add_argument('--port', type=int, default=502)
    parser.add_argument('--unit', type=int, default=1)
    parser.add_argument('--timeout', type=float, default=1.0)
    parser.add_argument(
        '--out-word',
        type=lambda v: int(v, 0),
        default=cc.OUTPUT_WORD_BASE,
        help='상태등이 물린 출력 이미지 워드 주소 (기본 0x0800)',
    )

    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('info', help='어댑터 식별/IP/슬롯 구성 출력')
    lamp = sub.add_parser('lamp', help='상태등 마스크 적용')
    lamp.add_argument('state', choices=sorted(cc.LAMP_MASKS))
    raw = sub.add_parser('raw', help='출력 워드에 임의 값 쓰기')
    raw.add_argument('value', type=lambda v: int(v, 0))
    blink = sub.add_parser('blink', help='적색 점등 + 부저 단속음 테스트')
    blink.add_argument('--period', type=float, default=0.6)
    blink.add_argument('--count', type=int, default=10)
    din = sub.add_parser('din', help='디지털 입력 비트 읽기')
    din.add_argument('--count', type=int, default=16)
    set_ip = sub.add_parser('set-ip', help='어댑터 IP 변경 (전원 재투입 후 적용)')
    set_ip.add_argument('ip')
    set_ip.add_argument('--subnet', default='255.255.255.0')
    set_ip.add_argument('--gateway', default='0.0.0.0')

    args = parser.parse_args(argv)

    try:
        with cc.CrevisClient(args.host, args.port, args.unit, args.timeout) as client:
            if args.command == 'info':
                return cmd_info(client)
            if args.command == 'lamp':
                return cmd_lamp(client, args.state, args.out_word)
            if args.command == 'raw':
                return cmd_raw(client, args.value, args.out_word)
            if args.command == 'blink':
                return cmd_blink(client, args.out_word, args.period, args.count)
            if args.command == 'din':
                return cmd_din(client, args.count)
            if args.command == 'set-ip':
                return cmd_set_ip(client, args.ip, args.subnet, args.gateway)
    except (OSError, cc.ModbusError, ValueError) as exc:
        print('%s: %s' % (type(exc).__name__, exc), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
