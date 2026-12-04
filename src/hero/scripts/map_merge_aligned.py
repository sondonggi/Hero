#!/usr/bin/env python3
"""기존 맵에, 같은 좌표로 맞춘 새 점군을 기존 맵이 희박하거나 없는 곳에만 더한다.

기존 맵이 촘촘한 곳은 그대로 둔다(같은 벽을 두 겹으로 만들지 않고, 손으로 지운
물체가 되살아나지 않게). 새 점은 매핑 궤적 주변(동적 잔상)을 지운 뒤 더한다.

--graph 를 주면 기존 경로선에서 --keep-route-dist 밖이면서 새 bag 이 촘촘히 찍은 곳은
기존 점을 지우고 새 점으로 바꾼다. 따로 만든 두 맵은 형태가 곳곳에서 수십 cm~수 m
다르므로, 기존 맵에 멀리서 듬성듬성 찍혀 있던 벽에 새 벽을 더하면 두 겹이 된다.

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
    ap.add_argument('--keep-route-dist', type=float, default=6.0,
                    help='--graph 와 함께 쓴다. 경로선에서 이 거리 밖이면서 새 bag 이 촘촘히 찍은 곳은 '
                         '기존 점을 지우고 새 점으로 바꾼다(따로 만든 두 맵의 벽 두 겹 방지). 0 이면 끔')
    ap.add_argument('--cover-density', type=float, default=5.0,
                    help='새 bag 이 "촘촘히 찍은" 1 m 칸의 기준(0.1 m voxel 벽 점 수)')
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

    def cells(p):
        return (np.floor((p[:, 0] - lo[0]) / cell).astype(int),
                np.floor((p[:, 1] - lo[1]) / cell).astype(int))

    g = None
    if args.graph:
        import json
        g = json.load(open(args.graph))

    replace_new = np.zeros((0, 3))
    removed = np.zeros((0, 3))
    if g is not None and args.keep_route_dist > 0:
        nodes = {n['id']: n for n in g['nodes']}
        cx = lo[0] + (np.arange(shape[0]) + 0.5) * cell
        cy = lo[1] + (np.arange(shape[1]) + 0.5) * cell
        CX, CY = np.meshgrid(cx, cy, indexing='ij')
        C2 = np.stack([CX.ravel(), CY.ravel()], 1)
        route_d = np.full(len(C2), np.inf)
        for e in g['edges']:
            a, b = nodes.get(e['from_node_id']), nodes.get(e['to_node_id'])
            if a is None or b is None:
                continue
            pa = np.array([a['x'], a['y']])
            ab = np.array([b['x'], b['y']]) - pa
            t = np.clip((C2 - pa) @ ab / max(ab @ ab, 1e-9), 0, 1)
            route_d = np.minimum(route_d, np.linalg.norm(C2 - (pa + t[:, None] * ab), axis=1))
        keep = (route_d < args.keep_route_dist).reshape(shape)
        cover = wall_density(new, cell, lo[0], lo[1], shape) >= args.cover_density
        cover = ndimage.binary_closing(cover, iterations=2)
        replace = cover & ~keep
        old_in = replace[cells(old)]
        new_in = replace[cells(new)]
        print(f'교체 구역(경로선 {args.keep_route_dist} m 밖, 새 bag 촘촘): {replace.sum():,} m², '
              f'기존 점 {old_in.sum():,}개 삭제 → 새 점 {new_in.sum():,}개로 교체')
        removed = old[old_in]
        old = old[~old_in]
        replace_new = new[new_in]
        new = new[~new_in]

    dens = ndimage.uniform_filter(wall_density(old, cell, lo[0], lo[1], shape), size=5, mode='constant')
    ix, iy = cells(new)
    sparse = dens[ix, iy] < args.sparse

    dn, _ = cKDTree(old).query(new, distance_upper_bound=args.near)
    novel = ~np.isfinite(dn)
    add = np.vstack([replace_new, new[sparse & novel]])
    print(f'교체 구역 밖: 기존 점과 {args.near} m 이상 떨어진 새 점 {novel.sum():,}개 중, '
          f'기존이 희박한 곳 {(sparse & novel).sum():,}개 추가 (촘촘한 곳 {(novel & ~sparse).sum():,}개는 버림)')

    if g is not None:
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
    write_pcd_binary_xyz(os.path.splitext(args.out)[0] + '_removed.pcd', removed.astype(np.float32))
    print(f'저장: {args.out}  {len(merged):,}점 (추가 {len(add):,})')
    if len(add):
        print(f'추가 범위 x {add[:, 0].min():.1f}~{add[:, 0].max():.1f}, '
              f'y {add[:, 1].min():.1f}~{add[:, 1].max():.1f}')


if __name__ == '__main__':
    main()
