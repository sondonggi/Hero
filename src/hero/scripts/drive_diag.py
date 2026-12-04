#!/usr/bin/env python3
"""주행 중 localization/흔들림 진단 로그.

다른 터미널에서 tele 또는 자동 주행을 하면서 이 스크립트를 켠다.
끝나면 Ctrl+C. CSV와 짧은 요약을 ~/drive_logs/ 에 남긴다.

  source /opt/ros/humble/setup.bash
  source ~/amr_ws/install/setup.bash
  python3 ~/amr_ws/src/hero/scripts/drive_diag.py

기록 항목:
  t, ndt_score, map_x, map_y, map_yaw_deg,
  odom_vx, odom_wz, cmd_vx, cmd_wz,
  mo_dx_mm, mo_dyaw_deg   # 직전 샘플 대비 map->odom 보정 변화
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32
import tf2_ros


def yaw_from_quat(x, y, z, w) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class DriveDiag(Node):
    def __init__(self, out_csv: Path, rate_hz: float) -> None:
        super().__init__('drive_diag')
        self.out_csv = out_csv
        self.score: float | None = None
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.odom_vx = 0.0
        self.odom_wz = 0.0
        self.prev_mo = None
        self.rows: list[dict] = []
        self.t0 = time.time()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(Float32, '/ndt_match_score', self._on_score, 20)
        self.create_subscription(Odometry, '/Odometry', self._on_odom, 50)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 20)
        self.create_timer(1.0 / rate_hz, self._on_tick)
        self.get_logger().info(f'기록 시작 -> {out_csv}  (Ctrl+C 로 종료)')

    def _on_score(self, msg: Float32) -> None:
        self.score = float(msg.data)

    def _on_odom(self, msg: Odometry) -> None:
        self.odom_vx = float(msg.twist.twist.linear.x)
        self.odom_wz = float(msg.twist.twist.angular.z)

    def _on_cmd(self, msg: Twist) -> None:
        self.cmd_vx = float(msg.linear.x)
        self.cmd_wz = float(msg.angular.z)

    def _on_tick(self) -> None:
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            mo = self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
        except Exception:
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        mt = mo.transform.translation
        mq = mo.transform.rotation
        myaw = yaw_from_quat(mq.x, mq.y, mq.z, mq.w)
        cur_mo = (mt.x, mt.y, myaw)
        mo_dx_mm = 0.0
        mo_dyaw_deg = 0.0
        if self.prev_mo is not None:
            mo_dx_mm = math.hypot(cur_mo[0] - self.prev_mo[0], cur_mo[1] - self.prev_mo[1]) * 1000.0
            dy = abs(math.atan2(math.sin(cur_mo[2] - self.prev_mo[2]),
                                math.cos(cur_mo[2] - self.prev_mo[2])))
            mo_dyaw_deg = math.degrees(dy)
        self.prev_mo = cur_mo
        row = {
            't': round(time.time() - self.t0, 3),
            'ndt_score': '' if self.score is None else round(self.score, 4),
            'map_x': round(t.x, 4),
            'map_y': round(t.y, 4),
            'map_yaw_deg': round(math.degrees(yaw), 2),
            'odom_vx': round(self.odom_vx, 4),
            'odom_wz': round(self.odom_wz, 4),
            'cmd_vx': round(self.cmd_vx, 4),
            'cmd_wz': round(self.cmd_wz, 4),
            'mo_dx_mm': round(mo_dx_mm, 2),
            'mo_dyaw_deg': round(mo_dyaw_deg, 3),
        }
        self.rows.append(row)

    def save(self) -> None:
        self.out_csv.parent.mkdir(parents=True, exist_ok=True)
        fields = list(self.rows[0].keys()) if self.rows else [
            't', 'ndt_score', 'map_x', 'map_y', 'map_yaw_deg',
            'odom_vx', 'odom_wz', 'cmd_vx', 'cmd_wz', 'mo_dx_mm', 'mo_dyaw_deg',
        ]
        with self.out_csv.open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(self.rows)
        scores = [float(r['ndt_score']) for r in self.rows if r['ndt_score'] != '']
        jumps = [float(r['mo_dx_mm']) for r in self.rows]
        summary = self.out_csv.with_suffix('.txt')
        lines = [
            f'file: {self.out_csv}',
            f'samples: {len(self.rows)}  duration: {time.time() - self.t0:.1f}s',
        ]
        if scores:
            a = np.array(scores)
            lines.append(
                f'ndt_score: mean={a.mean():.4f} p50={np.percentile(a,50):.4f} '
                f'p95={np.percentile(a,95):.4f} max={a.max():.4f} '
                f'frac>=0.5={100*np.mean(a>=0.5):.1f}% frac>=1.0={100*np.mean(a>=1.0):.1f}%'
            )
        if jumps:
            j = np.array(jumps)
            lines.append(
                f'map->odom jump mm: p95={np.percentile(j,95):.1f} max={j.max():.1f} '
                f'frac>=100mm={100*np.mean(j>=100):.1f}%'
            )
        text = '\n'.join(lines) + '\n'
        summary.write_text(text)
        print(text)
        print(f'CSV: {self.out_csv}')
        print(f'요약: {summary}')


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out-dir', default=str(Path.home() / 'drive_logs'))
    ap.add_argument('--label', default='')
    ap.add_argument('--rate', type=float, default=10.0, help='샘플 Hz')
    args = ap.parse_args()
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    label = f'_{args.label}' if args.label else ''
    out_csv = Path(os.path.expanduser(args.out_dir)) / f'drive_{stamp}{label}.csv'

    rclpy.init()
    node = DriveDiag(out_csv, args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
