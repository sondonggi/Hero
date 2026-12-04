#!/usr/bin/env python3
"""여러 위치 맞춤 맵을 같은 녹화 스캔으로 비교한다.

- 점수: pcd_relocalization_node 와 같은 getFitnessScore(스캔 점-맵 최근접 거리 제곱 평균)
- 복귀: 정답 자세에서 일부러 틀어 놓고 정합해 제자리로 돌아오는지(다른 복도로 붙는지)
- 2D: 그래프 경로선 위 벽까지 여유 거리

사용법:
  python3 map_validate.py <keyframe_scans.npz> <aligned_traj.txt> <local_graph.json> \
      --map 이름=scans.pcd=my_map.yaml [--map ...] [--out report.csv]
"""

import argparse
import json
import os
import sys

import cv2
import numpy as np
import yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from glim_traj_densify import load_trajectory, interp_poses, voxel_downsample  # noqa: E402
from map_align_bag import read_pcd_xyz, estimate_normals, icp_p2plane, to_mat  # noqa: E402


def load_2d(yaml_path):
    y = yaml.safe_load(open(yaml_path))
    img = cv2.imread(os.path.join(os.path.dirname(yaml_path), y['image']), cv2.IMREAD_GRAYSCALE)
    img = np.flipud(img)
    occ = (img < 50).astype(np.uint8)
    dist = cv2.distanceTransform(1 - occ, cv2.DIST_L2, 5) * y['resolution']
    return dist, y['origin'], y['resolution']


def clearance_at(d2, x, y):
    dist, org, res = d2
    ix = np.floor((x - org[0]) / res).astype(int)
    iy = np.floor((y - org[1]) / res).astype(int)
    ok = (ix >= 0) & (iy >= 0) & (ix < dist.shape[1]) & (iy < dist.shape[0])
    out = np.zeros(len(x))
    out[ok] = dist[iy[ok], ix[ok]]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scans')
    ap.add_argument('traj')
    ap.add_argument('graph')
    ap.add_argument('--map', action='append', required=True)
    ap.add_argument('--out', default='validate.csv')
    ap.add_argument('--perturb-every', type=int, default=3)
    args = ap.parse_args()

    S = dict(np.load(args.scans))
    times, pos, quat = load_trajectory(args.traj)
    g = json.load(open(args.graph))
    nodes = {n['id']: n for n in g['nodes']}
    edges = [(nodes[e['from_node_id']], nodes[e['to_node_id']]) for e in g['edges']
             if e['from_node_id'] in nodes and e['to_node_id'] in nodes]

    # 키프레임 자세와 스캔(노드와 같은 전처리)
    kt = S['t']
    pk, qk = interp_poses(kt, times, pos, quat)
    scans = []
    for j in range(len(kt)):
        s = S['pts'][S['offsets'][j]:S['offsets'][j + 1]].astype(np.float64)
        r = np.linalg.norm(s, axis=1)
        s = s[(r > 1.0) & (r < 12.0) & (s[:, 2] > -0.2) & (s[:, 2] < 3.2)]
        scans.append(voxel_downsample(s, 0.15))

    # 키프레임마다 가장 가까운 경로선
    def seg_dist(p, a, b):
        ab = b - a
        t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-9), 0, 1)
        return np.linalg.norm(p - (a + t * ab))
    edge_names = [f"{a['name']}->{b['name']}" for a, b in edges]
    near_edge = []
    for p in pk[:, :2]:
        ds = [seg_dist(p, np.array([a['x'], a['y']]), np.array([b['x'], b['y']])) for a, b in edges]
        k = int(np.argmin(ds))
        near_edge.append(edge_names[k] if ds[k] < 1.5 else '')
    near_edge = np.array(near_edge)

    rng = np.random.default_rng(1)
    pert = []
    for j in range(0, len(kt), args.perturb_every):
        dxy = rng.uniform(-0.3, 0.3, 2)
        dyaw = np.radians(rng.uniform(-4, 4))
        pert.append((j, dxy, dyaw))

    results = {}
    maps2d = {}
    for spec in args.map:
        name, pcd, yml = spec.split('=')
        M = read_pcd_xyz(os.path.expanduser(pcd))
        M = M[(M[:, 2] >= -0.2) & (M[:, 2] <= 3.5)]
        M = voxel_downsample(M, 0.1)
        tree = cKDTree(M)
        nrm, plan = estimate_normals(M, tree)
        score = np.zeros(len(kt))
        for j in range(len(kt)):
            T = to_mat(pk[j], qk[j])
            w = scans[j] @ T[:3, :3].T + T[:3, 3]
            d, _ = tree.query(w, workers=-1)
            score[j] = np.mean(d ** 2)
        err_t = np.full(len(kt), np.nan)
        err_y = np.full(len(kt), np.nan)
        for j, dxy, dyaw in pert:
            T = to_mat(pk[j], qk[j])
            P = np.eye(4)
            P[:3, :3] = Rot.from_euler('z', dyaw).as_matrix()
            T0 = P @ T
            T0[:3, 3] = T[:3, 3] + np.array([dxy[0], dxy[1], 0])
            Tr, info = icp_p2plane(scans[j], tree, M, nrm, T0, prior=1.0)
            dT = Tr @ np.linalg.inv(T)
            err_t[j] = np.linalg.norm(Tr[:2, 3] - T[:2, 3])
            err_y[j] = np.degrees(abs(Rot.from_matrix(dT[:3, :3]).as_euler('zyx')[0]))
        results[name] = (score, err_t, err_y)
        maps2d[name] = load_2d(os.path.expanduser(yml))
        print(f'[{name}] {len(M):,}점 처리', flush=True)

    names = list(results)
    hdr = 't,x,y,edge,' + ','.join(f'{n}_score,{n}_back_m,{n}_back_deg' for n in names)
    rows = []
    for j in range(len(kt)):
        r = [f'{kt[j] - kt[0]:.1f}', f'{pk[j, 0]:.2f}', f'{pk[j, 1]:.2f}', near_edge[j]]
        for n in names:
            s, et, ey = results[n]
            r += [f'{s[j]:.4f}', '' if np.isnan(et[j]) else f'{et[j]:.3f}',
                  '' if np.isnan(ey[j]) else f'{ey[j]:.2f}']
        rows.append(','.join(r))
    with open(args.out, 'w') as f:
        f.write(hdr + '\n' + '\n'.join(rows) + '\n')

    def summary(mask, label):
        line = f'{label:22s} n={mask.sum():4d}'
        for n in names:
            s, et, ey = results[n]
            pm = mask & ~np.isnan(et)
            fail = ((et[pm] > 0.10) | (ey[pm] > 1.0)).mean() if pm.any() else np.nan
            line += (f' | {n}: 점수 p50 {np.median(s[mask]):.3f} p95 {np.percentile(s[mask], 95):.3f} '
                     f'>0.5 {np.mean(s[mask] > 0.5) * 100:4.1f}%  복귀실패 {fail * 100:4.1f}%')
        print(line)

    print('\n=== 전체 / 경로별 (녹화 스캔 기준) ===')
    summary(np.ones(len(kt), bool), '전체')
    summary(near_edge != '', '그래프 경로 위')
    for en in edge_names:
        m = near_edge == en
        if m.sum() >= 5:
            summary(m, en)

    print('\n=== 2D 지도 경로 여유(경로선에서 가장 가까운 장애물, m) ===')
    print(f'{"경로":22s} ' + ' '.join(f'{n:>14s}' for n in names))
    for (a, b), en in zip(edges, edge_names):
        L = np.hypot(b['x'] - a['x'], b['y'] - a['y'])
        k = max(2, int(L / 0.05))
        xs = np.linspace(a['x'], b['x'], k)
        ys = np.linspace(a['y'], b['y'], k)
        vals = [clearance_at(maps2d[n], xs, ys).min() for n in names]
        flag = '  <-- 0.35 m 미만' if min(vals) < 0.35 else ''
        print(f'{en:22s} ' + ' '.join(f'{v:14.2f}' for v in vals) + flag)
    print(f'\nCSV: {args.out}')


if __name__ == '__main__':
    main()
