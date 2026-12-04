#!/usr/bin/env python3
"""매핑 때 로봇이 지나간 자리(궤적 주변)의 점을 지운다.

로봇이 실제로 통과한 공간엔 고정 구조물이 있을 수 없으므로, 그 자리에 찍힌 점은
따라 걷던 사람이나 로봇 몸체 같은 동적 잔상이다.

사용:
  map_clear_path.py IN.ply|pcd OUT.ply|pcd [--traj ~/glim_dumps/.../traj_lidar.txt]
                    [--radius 0.4] [--dz-min -0.6] [--dz-max 1.3]
"""
import argparse
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

from pcd_ply_convert import read_pcd, read_ply, write_pcd, write_ply


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('input')
    ap.add_argument('output')
    ap.add_argument('--traj', default='~/glim_dumps/site_20261022/traj_lidar.txt',
                    help='맵을 만든 GLIM 궤적(TUM). 맵과 같은 좌표계여야 한다')
    ap.add_argument('--radius', type=float, default=0.4, help='궤적에서 가로 몇 m 이내를 지울지')
    ap.add_argument('--dz-min', type=float, default=-0.6, help='라이다 높이 기준 아래 한계(m)')
    ap.add_argument('--dz-max', type=float, default=1.3,
                    help='라이다 높이 기준 위 한계(m). 문틀·천장은 남기도록 너무 키우지 말 것')
    args = ap.parse_args()

    pts = read_pcd(args.input) if args.input.lower().endswith('.pcd') else read_ply(args.input)
    traj_path = os.path.expanduser(args.traj)
    if not os.path.isfile(traj_path):
        sys.exit(f'궤적 파일이 없습니다: {traj_path}\n'
                 'GLIM 덤프의 traj_lidar.txt 가 있어야 합니다. '
                 '/tmp 아래 덤프는 재부팅 후 사라집니다.')
    traj = np.loadtxt(traj_path)[:, 1:4]
    dist, idx = cKDTree(traj[:, :2]).query(pts[:, :2], distance_upper_bound=args.radius)
    near = np.isfinite(dist)
    dz = np.full(len(pts), np.inf)
    dz[near] = pts[near, 2] - traj[idx[near], 2]
    remove = near & (dz >= args.dz_min) & (dz <= args.dz_max)
    kept = pts[~remove]

    if args.output.lower().endswith('.pcd'):
        write_pcd(args.output, kept)
    else:
        write_ply(args.output, kept)
    print(f'{args.input}: {len(pts):,} 점 중 경로 위 {remove.sum():,} 점 제거 -> '
          f'{args.output}: {len(kept):,} 점 (반경 {args.radius} m, 높이 {args.dz_min}~{args.dz_max} m)')
    removed_path = os.path.splitext(args.output)[0] + '_removed.ply'
    write_ply(removed_path, pts[remove])
    print(f'지운 점만 따로 저장: {removed_path} (CloudCompare로 확인용)')


if __name__ == '__main__':
    main()
