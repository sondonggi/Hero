#!/usr/bin/env python3
"""기존 맵에, 같은 좌표로 맞춘 새 점군을 기존 맵이 희박하거나 없는 곳에만 더한다.

기존 맵이 촘촘한 곳은 그대로 둔다(같은 벽을 두 겹으로 만들지 않고, 손으로 지운
물체가 되살아나지 않게). 새 점은 매핑 궤적 주변(동적 잔상)을 지운 뒤 더한다.

사용법:
  python3 map_merge_aligned.py <old.pcd> <aligned_new.pcd> <aligned_traj.txt> <out.pcd>
"""

import argparse
import os
import sys

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from glim_traj_densify import voxel_downsample, write_pcd_binary_xyz  # noqa: E402
from map_align_bag import read_pcd_xyz  # noqa: E402


def wall_density(pts, cell, x0, y0, shape):
    m = (pts[:, 2] > 0.3) & (pts[:, 2] < 1.6)
    v = voxel_downsample(pts[m], 0.1)
    ix = np.floor((v[:, 0] - x0) / cell).astype(int)
    iy = np.floor((v[:, 1] - y0) / cell).astype(int)
    g = np.zeros(shape)
    np.add.at(g, (ix, iy), 1)
    return g


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('old')
    ap.add_argument('new')
    ap.add_argument('traj')
    ap.add_argument('out')
    ap.add_argument('--z-min', type=float, default=-0.2)
    ap.add_argument('--z-max', type=float, default=3.5)
    ap.add_argument('--voxel', type=float, default=0.1)
    ap.add_argument('--near', type=float, default=0.25, help='기존 점이 이 거리 안에 있으면 새 점을 넣지 않는다')
    ap.add_argument('--sparse', type=float, default=30.0,
                    help='주변 5 m 평균 벽 점 밀도(0.1 m voxel, 1 m² 당)가 이보다 낮은 곳만 채운다')
    ap.add_argument('--clear-radius', type=float, default=0.4)
    ap.add_argument('--graph', help='local_graph.json. 주면 경로선 주변의 새 점을 넣지 않는다')
    ap.add_argument('--route-radius', type=float, default=0.35,
                    help='경로선에서 이 거리 안(로봇 반폭)의 새 점은 넣지 않는다')
    args = ap.parse_args()

    old = read_pcd_xyz(args.old)
    new = read_pcd_xyz(args.new)
    new = new[(new[:, 2] >= args.z_min) & (new[:, 2] <= args.z_max)]
    new = voxel_downsample(new, args.voxel)
    print(f'기존 {len(old):,}점, 새(맞춤, voxel {args.voxel}) {len(new):,}점')

    traj = np.loadtxt(args.traj)[:, 1:4]
    d, i = cKDTree(traj[:, :2]).query(new[:, :2], distance_upper_bound=args.clear_radius)
    near = np.isfinite(d)
    dz = np.full(len(new), np.inf)
    dz[near] = new[near, 2] - traj[i[near], 2]
    on_path = near & (dz >= -0.6) & (dz <= 1.3)
    new = new[~on_path]
    print(f'매핑 경로 위 잔상 {on_path.sum():,}점 제거')

    cell = 1.0
    lo = np.minimum(old[:, :2].min(0), new[:, :2].min(0)) - 3
    hi = np.maximum(old[:, :2].max(0), new[:, :2].max(0)) + 3
    shape = tuple(np.ceil((hi - lo) / cell).astype(int) + 1)
    dens = ndimage.uniform_filter(wall_density(old, cell, lo[0], lo[1], shape), size=5, mode='constant')
    ix = np.floor((new[:, 0] - lo[0]) / cell).astype(int)
    iy = np.floor((new[:, 1] - lo[1]) / cell).astype(int)
    sparse = dens[ix, iy] < args.sparse

    dn, _ = cKDTree(old).query(new, distance_upper_bound=args.near)
    novel = ~np.isfinite(dn)
    add = new[sparse & novel]
    print(f'기존 점과 {args.near} m 이상 떨어진 새 점 {novel.sum():,}개 중, '
          f'기존이 희박한 곳 {len(add):,}개 (촘촘한 곳 {(novel & ~sparse).sum():,}개는 버림)')

    if args.graph:
        import json
        g = json.load(open(args.graph))
        nodes = {n['id']: n for n in g['nodes']}
        on_route = np.zeros(len(add), bool)
        low = (add[:, 2] >= -0.6) & (add[:, 2] <= 1.3)
        for e in g['edges']:
            a = nodes.get(e['from_node_id'])
            b = nodes.get(e['to_node_id'])
            if a is None or b is None:
                continue
            pa = np.array([a['x'], a['y']])
            ab = np.array([b['x'], b['y']]) - pa
            t = np.clip((add[:, :2] - pa) @ ab / max(ab @ ab, 1e-9), 0, 1)
            dist = np.linalg.norm(add[:, :2] - (pa + t[:, None] * ab), axis=1)
            on_route |= low & (dist < args.route_radius)
        add = add[~on_route]
        print(f'그래프 경로선 {args.route_radius} m 안의 새 점 {on_route.sum():,}개 제외')
    print(f'추가 {len(add):,}점')

    merged = np.vstack([old, add])
    write_pcd_binary_xyz(args.out, merged)
    write_pcd_binary_xyz(os.path.splitext(args.out)[0] + '_added.pcd', add)
    print(f'저장: {args.out}  {len(merged):,}점 (추가 {len(add):,})')
    if len(add):
        print(f'추가 범위 x {add[:, 0].min():.1f}~{add[:, 0].max():.1f}, '
              f'y {add[:, 1].min():.1f}~{add[:, 1].max():.1f}')


if __name__ == '__main__':
    main()
