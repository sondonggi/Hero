#!/usr/bin/env python3
"""Localization 정량 평가 — A/B 튜닝용.

두 가지 증상을 숫자로 측정합니다:
  1) "map과 lidar가 안 붙음" → NDT 정합 점수(/ndt_match_score). 낮을수록 좋음.
  2) "회전 시 흔들림"        → map->odom 보정 지터(연속 샘플 간 변화량의 std/p95).
                               회전 구간(|w|>0.1)과 직진 구간을 분리해서 보고.

map->odom 은 NDT 가 드리프트를 보정하는 신호라 "거의 정지"가 정상입니다. 이게 회전 때
출렁이면 = NDT 가 자세를 못 잡고 흔들린다는 뜻(증상 1·2의 정량 지표).

사용법(내비 실행 중, 다른 터미널):
  python3 src/hero/scripts/loc_eval.py                 # Ctrl+C 로 종료 시 리포트
  python3 src/hero/scripts/loc_eval.py --label baseline --out /tmp/loc_baseline.txt
  python3 src/hero/scripts/loc_eval.py --duration 60    # 60초 자동 측정 후 종료

권장 절차: 매 설정(A/B)마다 "직진 왕복 + 제자리 회전 좌/우"를 동일하게 수행하며 측정.
"""
import argparse
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
import tf2_ros


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class LocEval(Node):
    def __init__(self, args):
        super().__init__('loc_eval')
        self.args = args
        self.rotating = False
        self.ang_vel = 0.0
        # 점수 샘플: (score, rotating)
        self.scores = []
        # map->odom 지터 샘플: (d_trans, d_yaw, rotating)
        self.jitter = []
        self.prev_mo = None  # (x, y, yaw)
        self.reject_thresh = args.reject_thresh

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(Float32, '/ndt_match_score', self.on_score, 20)
        self.create_subscription(Odometry, '/Odometry', self.on_odom, 50)
        self.timer = self.create_timer(1.0 / args.rate, self.on_tick)
        self.t0 = time.time()
        self.get_logger().info(
            f"[loc_eval] label='{args.label}' 측정 시작. Ctrl+C 또는 {args.duration}s 후 리포트.")

    def on_odom(self, msg: Odometry):
        self.ang_vel = msg.twist.twist.angular.z
        self.rotating = abs(self.ang_vel) > self.args.rot_thresh

    def on_score(self, msg: Float32):
        self.scores.append((float(msg.data), self.rotating))

    def on_tick(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.args.map_frame, self.args.odom_frame, rclpy.time.Time())
        except Exception:
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        cur = (t.x, t.y, yaw)
        if self.prev_mo is not None:
            dt = math.hypot(cur[0] - self.prev_mo[0], cur[1] - self.prev_mo[1])
            dy = abs(math.atan2(math.sin(cur[2] - self.prev_mo[2]),
                                math.cos(cur[2] - self.prev_mo[2])))
            self.jitter.append((dt, dy, self.rotating))
        self.prev_mo = cur
        if self.args.duration > 0 and (time.time() - self.t0) >= self.args.duration:
            raise KeyboardInterrupt

    # ---- 리포트 ----
    def report(self):
        lines = []
        lines.append("=" * 60)
        lines.append(f"loc_eval 리포트  label='{self.args.label}'  "
                     f"측정 {time.time() - self.t0:.0f}s")
        lines.append("=" * 60)

        def stat(arr):
            if not arr:
                return "  (샘플 없음)"
            a = np.array(arr)
            return (f"n={len(a):4d}  mean={a.mean():.4f}  p50={np.percentile(a,50):.4f}  "
                    f"p95={np.percentile(a,95):.4f}  max={a.max():.4f}")

        sc_all = [s for s, _ in self.scores]
        sc_rot = [s for s, r in self.scores if r]
        sc_str = [s for s, r in self.scores if not r]
        lines.append("[1] NDT 정합 점수 (낮을수록 map-lidar가 잘 붙음)")
        lines.append(f"  전체  : {stat(sc_all)}")
        lines.append(f"  회전중: {stat(sc_rot)}")
        lines.append(f"  직진중: {stat(sc_str)}")
        if sc_all:
            rej = 100.0 * np.mean(np.array(sc_all) > self.reject_thresh)
            lines.append(f"  reject 비율(>{self.reject_thresh}): {rej:.1f}%")

        jt = np.array(self.jitter) if self.jitter else np.zeros((0, 3))
        lines.append("")
        lines.append("[2] map->odom 보정 지터 (낮을수록 흔들림 적음; 회전중 큰 게 핵심 증상)")
        if len(jt):
            for name, mask in [("전체", np.ones(len(jt), bool)),
                               ("회전중", jt[:, 2] > 0.5),
                               ("직진중", jt[:, 2] < 0.5)]:
                sub = jt[mask]
                if len(sub) == 0:
                    lines.append(f"  {name}: (샘플 없음)")
                    continue
                dt_mm = sub[:, 0] * 1000.0
                dy_deg = np.degrees(sub[:, 1])
                lines.append(
                    f"  {name}: dtrans p95={np.percentile(dt_mm,95):.1f}mm "
                    f"max={dt_mm.max():.1f}mm | dyaw p95={np.percentile(dy_deg,95):.2f}deg "
                    f"max={dy_deg.max():.2f}deg")
        else:
            lines.append("  (TF map->odom 샘플 없음 — 내비가 떠 있고 정합이 시작됐는지 확인)")
        lines.append("=" * 60)
        text = "\n".join(lines)
        print("\n" + text)
        if self.args.out:
            with open(self.args.out, 'w') as f:
                f.write(text + "\n")
            print(f"(저장: {self.args.out})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', default='run')
    ap.add_argument('--out', default='')
    ap.add_argument('--duration', type=float, default=0.0, help='초. 0이면 Ctrl+C까지')
    ap.add_argument('--rate', type=float, default=50.0, help='map->odom 샘플링 Hz')
    ap.add_argument('--rot-thresh', type=float, default=0.1, help='회전 판정 |w| rad/s')
    ap.add_argument('--reject-thresh', type=float, default=3.0)
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--odom-frame', default='odom')
    args = ap.parse_args()

    rclpy.init()
    node = LocEval(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
