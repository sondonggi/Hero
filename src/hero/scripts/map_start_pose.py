#!/usr/bin/env python3
"""GLIM 궤적을 녹화 출발 자세(기존 맵 좌표)에서 시작하도록 옮긴다.

GLIM 궤적은 녹화 시작 위치가 원점이다. 기존 맵 원점이 아닌 곳(예: 목적지 노드)에서
녹화를 시작했다면 출발 자세를 알려 줘야 정렬(map_align_bag / map_anchor_search)이
올바른 근처에서 찾는다. 첫 포즈의 위치와 방향(yaw)만 맞추고 기울기는 GLIM 그대로 둔다.

출발 자세는 라이다 기준이다. --base 로 주면 로봇 중심(base_link) 자세로 보고
라이다 장착 위치(pcd_relocalization 의 imu_to_base 반대)만큼 옮긴다.

사용법:
  map_start_pose.py <glim_traj.txt> <out_traj.txt> --base x y yaw     # 노드/로봇 자세
  map_start_pose.py <glim_traj.txt> <out_traj.txt> --lidar x y z yaw  # 라이다 자세
  map_start_pose.py --resolve <local_graph.json> <노드 이름|x,y,yaw|last_pose 파일>
"""

import argparse
import json
import math
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as Rot

BASE_TO_LIDAR = (0.22, 0.03, 0.26)  # base_link 에서 본 라이다(IMU) 위치 = -imu_to_base


def resolve(graph, spec):
    """출발 자세 지정 → 'base x y yaw' 또는 'lidar x y z yaw' 한 줄."""
    if os.path.isfile(os.path.expanduser(spec)):
        rows = [ln.split() for ln in open(os.path.expanduser(spec)) if ln.strip() and not ln.startswith('#')]
        x, y, z, qx, qy, qz, qw = map(float, rows[-1][:7])
        yaw = Rot.from_quat([qx, qy, qz, qw]).as_euler('zyx')[0]
        lx, ly, lz = np.array([x, y, z]) + Rot.from_quat([qx, qy, qz, qw]).apply(BASE_TO_LIDAR)
        return f'lidar {lx:.4f} {ly:.4f} {lz:.4f} {yaw:.6f}'
    if spec.count(',') == 2:
        x, y, yaw = map(float, spec.split(','))
        return f'base {x:.4f} {y:.4f} {yaw:.6f}'
    for n in json.load(open(graph))['nodes']:
        if n.get('name') == spec:
            return f'base {n["x"]:.4f} {n["y"]:.4f} {n["yaw"]:.6f}'
    sys.exit(f'출발 자세를 알 수 없습니다: {spec} (노드 이름, "x,y,yaw", last_pose 파일)')


def main():
    if len(sys.argv) > 1 and sys.argv[1] == '--resolve':
        print(resolve(sys.argv[2], sys.argv[3]))
        return
    ap = argparse.ArgumentParser()
    ap.add_argument('traj')
    ap.add_argument('out')
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--base', nargs=3, type=float, metavar=('X', 'Y', 'YAW'))
    g.add_argument('--lidar', nargs=4, type=float, metavar=('X', 'Y', 'Z', 'YAW'))
    args = ap.parse_args()

    if args.base:
        x, y, yaw = args.base
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by, bz = BASE_TO_LIDAR
        sx, sy, sz = x + c * bx - s * by, y + s * bx + c * by, 0.0
    else:
        sx, sy, sz, yaw = args.lidar

    d = np.loadtxt(args.traj)
    p0 = d[0, 1:4]
    yaw0 = Rot.from_quat(d[0, 4:8]).as_euler('zyx')[0]
    R = Rot.from_euler('z', yaw - yaw0)
    pos = R.apply(d[:, 1:4] - p0) + [sx, sy, sz]
    quat = (R * Rot.from_quat(d[:, 4:8])).as_quat()
    np.savetxt(args.out, np.hstack([d[:, :1], pos, quat]), fmt='%.9f %.6f %.6f %.6f %.6f %.6f %.6f %.6f')
    print(f'출발 자세(라이다) x {sx:.2f} y {sy:.2f} z {sz:.2f} yaw {math.degrees(yaw):.1f}° → {args.out}')


if __name__ == '__main__':
    main()
