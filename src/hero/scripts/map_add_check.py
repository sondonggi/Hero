#!/usr/bin/env python3
"""새 맵을 적용한 뒤 실제 주행에서 위치 인식이 정상인지 판정한다.

run_amr.sh 로 스택을 띄우고 기존 경로와 새 구역을 주행하는 동안 실행해 둔다.
Ctrl+C(또는 --sec 경과)로 끝내면 판정을 낸다.

  /ndt_match_score     점수 분포(p50/p95, 0.5 초과 비율)
  /localization_ready  READY 가 아니었던 시간
  /localization_lost   위치 상실 횟수

판정 기준(환경변수로 변경 가능)
  FAIL  위치 상실 1회 이상, 또는 p95 > 0.5, 또는 0.5 초과 비율 > 5 %
  WARN  p95 > 0.3, 또는 READY 아닌 시간 > 5 %
  PASS  그 외

사용법:
  python3 map_add_check.py [--sec 0] [--out report.txt]
"""

import argparse
import os
import signal
import time

import numpy as np
import rclpy
import rclpy.time
import tf2_ros
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, Float32

FAIL_P95 = float(os.environ.get('MAP_CHECK_FAIL_P95', 0.5))
WARN_P95 = float(os.environ.get('MAP_CHECK_WARN_P95', 0.3))
FAIL_BAD_RATIO = float(os.environ.get('MAP_CHECK_FAIL_BAD_RATIO', 0.05))
WARN_NOT_READY = float(os.environ.get('MAP_CHECK_WARN_NOT_READY', 0.05))
MIN_SAMPLES = 30


class Checker(Node):
    def __init__(self):
        super().__init__('map_add_check')
        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.scores = []
        self.lost_events = 0
        self.lost = False
        self.ready = None
        self.ready_since = time.monotonic()
        self.not_ready_sec = 0.0
        self.start = time.monotonic()
        self.samples = []  # (x, y, score), 위치를 모를 때는 nan
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(Float32, '/ndt_match_score', self.on_score, 10)
        self.create_subscription(Bool, '/localization_ready', self.on_ready, latched)
        self.create_subscription(Bool, '/localization_lost', self.on_lost, latched)
        self.create_timer(10.0, self.progress)

    def on_score(self, msg):
        self.scores.append(float(msg.data))
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time()).transform.translation
            self.samples.append((t.x, t.y, float(msg.data)))
        except tf2_ros.TransformException:
            self.samples.append((np.nan, np.nan, float(msg.data)))

    def weak_spots(self, cell=2.0):
        """2 m 칸별 점수 p95 가 높은 곳 (위치 인식이 약한 곳)."""
        s = np.array(self.samples, dtype=float).reshape(-1, 3)
        s = s[np.isfinite(s[:, 0])]
        if len(s) == 0:
            return [], 0
        key = np.floor(s[:, :2] / cell).astype(int)
        cells = {}
        for k, v in zip(map(tuple, key), s[:, 2]):
            cells.setdefault(k, []).append(v)
        weak = []
        for (ix, iy), v in cells.items():
            v = np.array(v)
            if len(v) >= 3 and (np.percentile(v, 95) > FAIL_P95 or np.mean(v > 0.5) > 0.2):
                weak.append(((ix + 0.5) * cell, (iy + 0.5) * cell, float(np.percentile(v, 95)), len(v)))
        weak.sort(key=lambda w: -w[2])
        return weak, len(cells)

    def on_ready(self, msg):
        now = time.monotonic()
        if self.ready is False:
            self.not_ready_sec += now - self.ready_since
        self.ready = bool(msg.data)
        self.ready_since = now

    def on_lost(self, msg):
        lost = bool(msg.data)
        if lost and not self.lost:
            self.lost_events += 1
            self.get_logger().error(f'위치 상실 발생 ({self.lost_events}회째)')
        self.lost = lost

    def not_ready_total(self):
        extra = time.monotonic() - self.ready_since if self.ready is False else 0.0
        return self.not_ready_sec + extra

    def progress(self):
        s = np.array(self.scores)
        if len(s) == 0:
            print('  점수 수신 대기 중... (run_amr.sh 가 떠 있는지 확인)', flush=True)
            return
        print(f'  {time.monotonic() - self.start:5.0f}s  점수 {len(s)}개  p50 {np.median(s):.3f} '
              f'p95 {np.percentile(s, 95):.3f}  >0.5 {np.mean(s > 0.5) * 100:.1f}%  '
              f'상실 {self.lost_events}회', flush=True)

    def verdict(self):
        elapsed = time.monotonic() - self.start
        s = np.array(self.scores)
        lines = [f'현장 확인 결과 ({elapsed:.0f}초)']
        if len(s) < MIN_SAMPLES:
            lines.append(f'  점수 {len(s)}개 - 판정하기에 부족 (최소 {MIN_SAMPLES}개)')
            return 'FAIL', lines
        p50, p95, bad = np.median(s), np.percentile(s, 95), np.mean(s > 0.5)
        not_ready = self.not_ready_total() / max(elapsed, 1e-6)
        lines.append(f'  점수 {len(s)}개: p50 {p50:.3f}, p95 {p95:.3f}, 0.5 초과 {bad * 100:.1f}%')
        lines.append(f'  위치 상실 {self.lost_events}회, READY 아닌 시간 {not_ready * 100:.1f}%')
        fails, warns = [], []
        if self.lost_events:
            fails.append(f'위치 상실 {self.lost_events}회')
        if p95 > FAIL_P95:
            fails.append(f'p95 {p95:.3f} > {FAIL_P95}')
        if bad > FAIL_BAD_RATIO:
            fails.append(f'0.5 초과 {bad * 100:.1f}% > {FAIL_BAD_RATIO * 100:.0f}%')
        if p95 > WARN_P95 and p95 <= FAIL_P95:
            warns.append(f'p95 {p95:.3f} > {WARN_P95}')
        if not_ready > WARN_NOT_READY:
            warns.append(f'READY 아닌 시간 {not_ready * 100:.1f}%')
        weak, n_cells = self.weak_spots()
        lines.append(f'  지나간 곳 2 m 칸 {n_cells}개 중 위치 인식이 약한 칸 {len(weak)}개')
        for x, y, p, n in weak[:15]:
            lines.append(f'    ({x:6.1f}, {y:6.1f})  p95 {p:.2f}  (점수 {n}개)')
        if len(weak) > 15:
            lines.append(f'    ... 외 {len(weak) - 15}칸 (전체는 _spots.csv)')
        if weak:
            warns.append(f'위치 인식이 약한 곳 {len(weak)}칸 (위 좌표)')
        for f in fails:
            lines.append(f'  [FAIL] {f}')
        for w in warns:
            lines.append(f'  [WARN] {w}')
        return ('FAIL' if fails else 'WARN' if warns else 'PASS'), lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sec', type=float, default=0.0, help='0 이면 Ctrl+C 까지')
    ap.add_argument('--out')
    args = ap.parse_args()

    rclpy.init()
    node = Checker()
    stop = {'flag': False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    print('현장 확인 시작: 기존 경로와 새 구역 구석구석을 주행하세요(수동 주행 가능). 끝나면 Ctrl+C',
          flush=True)
    while rclpy.ok() and not stop['flag']:
        rclpy.spin_once(node, timeout_sec=0.2)
        if args.sec > 0 and time.monotonic() - node.start >= args.sec:
            break
    verdict, lines = node.verdict()
    lines.append(f'  판정: {verdict}')
    text = '\n'.join(lines) + '\n'
    print('\n' + text)
    if args.out:
        with open(args.out, 'w') as f:
            f.write(text)
        base = os.path.splitext(args.out)[0]
        np.savetxt(base + '_samples.csv', np.array(node.samples, dtype=float).reshape(-1, 3),
                   fmt='%.3f', delimiter=',', header='x,y,score', comments='')
        np.savetxt(base + '_spots.csv', np.array(node.weak_spots()[0], dtype=float).reshape(-1, 4),
                   fmt='%.2f', delimiter=',', header='x,y,p95,n', comments='')
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if verdict != 'FAIL' else 2)


if __name__ == '__main__':
    main()
