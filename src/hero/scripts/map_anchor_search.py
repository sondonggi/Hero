#!/usr/bin/env python3
"""새 bag 키프레임이 기존 맵의 어디에 있는지 넓은 범위에서 찾아 확실한 곳만 기준점으로 남긴다.

map_align_bag.py 의 ICP 는 직전 보정값 근처(수십 cm)만 찾는다. 새 녹화와 기존 맵의
길이가 구역에 따라 2~3 m 다르면 정합 범위를 벗어나고, 책상 열처럼 같은 모양이 반복되는
곳에서는 한 칸 밀린 자리에 그럴듯하게 맞아 버린다.

여기서는 키프레임 앞뒤 수 m 를 GLIM 상대 이동으로 모은 벽 높이 단면을 기존 맵 단면과
2D 상호상관(FFT)으로 ±search m, ±yaw° 전 범위를 한 번에 비교한다. 1등 자리가 1 m 이상
떨어진 다른 자리(2등)보다 확실히 나을 때만 받아들이고, 3D ICP 로 다듬어 품질을 확인한다.
결과(anchors.txt)는 map_posegraph.py --anchors 로 넘긴다.

사용법:
  python3 map_anchor_search.py <align_dir> <glim_traj.txt> <ref_map.pcd> <out_anchors.txt>
"""

import argparse
import os
import sys
import time

import numpy as np
from scipy import ndimage
from scipy.signal import fftconvolve
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from glim_traj_densify import interp_poses, load_trajectory, voxel_downsample  # noqa: E402
from map_align_bag import estimate_normals, icp_p2plane, read_pcd_xyz  # noqa: E402
from map_posegraph import pose2, wrap  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('align_dir')
    ap.add_argument('glim_traj')
    ap.add_argument('ref_map')
    ap.add_argument('out')
    ap.add_argument('--every', type=int, default=10, help='몇 번째 키프레임마다 찾을지 (0.5 s 간격 기준)')
    ap.add_argument('--window', type=float, default=8.0, help='앞뒤 이동 거리(m)만큼 스캔을 모은다')
    ap.add_argument('--search', type=float, default=4.0, help='위치 탐색 범위 ±m')
    ap.add_argument('--yaw', type=float, default=4.0, help='회전 탐색 범위 ±도 (1도 간격)')
    ap.add_argument('--res', type=float, default=0.1)
    ap.add_argument('--hit', type=float, default=0.15, help='기존 맵 점까지 이 거리 안이면 맞음')
    ap.add_argument('--zmin', type=float, default=0.3)
    ap.add_argument('--zmax', type=float, default=1.8)
    ap.add_argument('--min-score', type=float, default=0.5, help='1등 자리 맞음 비율 하한')
    ap.add_argument('--max-ratio', type=float, default=0.8, help='2등/1등 상한 (작을수록 엄격)')
    ap.add_argument('--sep', type=float, default=1.0, help='2등은 1등에서 이 거리(m) 이상 떨어진 자리')
    args = ap.parse_args()
    t_start = time.time()

    kf = np.loadtxt(os.path.join(args.align_dir, 'align_keyframes.txt'))
    sc = np.load(os.path.join(args.align_dir, 'keyframe_scans.npz'))
    kt, off, allpts = sc['t'], sc['offsets'], sc['pts']
    n = len(kt)
    times, pos, quat = load_trajectory(args.glim_traj)
    kp, kq = interp_poses(kt, times, pos, quat)
    Tg = []
    for p, q in zip(kp, kq):
        T = np.eye(4)
        T[:3, :3] = Rot.from_quat(q).as_matrix()
        T[:3, 3] = p
        Tg.append(T)
    G = np.array([pose2(T) for T in Tg])
    travel = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(G[:, :2], axis=0).T))])
    good = kf[:, 10] > 0.5
    tz = float(np.median(kf[good, 6])) if good.any() else 0.0

    # 기존 맵: 벽 높이 단면의 '맞음' 격자 + ICP 용 3D 평면점
    ref = read_pcd_xyz(os.path.expanduser(args.ref_map))
    sl = ref[(ref[:, 2] > args.zmin) & (ref[:, 2] < args.zmax), :2]
    pad = 40.0
    ox, oy = sl[:, 0].min() - pad, sl[:, 1].min() - pad
    W = int((sl[:, 0].max() + pad - ox) / args.res) + 1
    H = int((sl[:, 1].max() + pad - oy) / args.res) + 1
    occ = np.zeros((W, H), bool)
    occ[((sl[:, 0] - ox) / args.res).astype(int), ((sl[:, 1] - oy) / args.res).astype(int)] = True
    hit = (ndimage.distance_transform_edt(~occ) * args.res < args.hit).astype(np.float32)

    ref3 = ref[(ref[:, 2] > -0.3) & (ref[:, 2] < 3.6)]
    ref3 = voxel_downsample(ref3, 0.1)
    tree = cKDTree(ref3)
    nrm, pl = estimate_normals(ref3, tree)
    ref3, nrm = ref3[pl > 0.3], nrm[pl > 0.3]
    tree = cKDTree(ref3)
    print(f'기존 맵 준비 {time.time() - t_start:.0f}s, 키프레임 {n:,}개, 탐색 ±{args.search} m ±{args.yaw}°')

    L = 22.0  # 키프레임 중심 단면 반경(m): max-range 20 m + 여유
    nL = int(L / args.res)
    nS = int(args.search / args.res)
    yaws = np.radians(np.arange(-args.yaw, args.yaw + 0.01, 1.0))
    sep_c = args.sep / args.res
    rows = []
    stat = {'few': 0, 'low': 0, 'ambig': 0, 'icp': 0, 'ok': 0}
    for i in range(0, n, args.every):
        near = np.where(np.abs(travel - travel[i]) <= args.window)[0][::2]
        P = []
        for k in near:
            q = allpts[off[k]:off[k + 1]][::2].astype(np.float64)
            w = q @ Tg[k][:3, :3].T + Tg[k][:3, 3]
            w[:, 2] += tz
            P.append(w[(w[:, 2] > args.zmin) & (w[:, 2] < args.zmax), :2])
        P = np.vstack(P) - G[i, :2]
        P = P[np.max(np.abs(P), 1) < L - 0.5]
        if len(P) < 300:
            stat['few'] += 1
            continue
        ci = int(round((G[i, 0] - ox) / args.res))
        cj = int(round((G[i, 1] - oy) / args.res))
        if ci - nL - nS < 0 or cj - nL - nS < 0 or ci + nL + nS >= W or cj + nL + nS >= H:
            stat['few'] += 1
            continue
        M = hit[ci - nL - nS:ci + nL + nS + 1, cj - nL - nS:cj + nL + nS + 1]
        best = None
        surf = []
        for a in yaws:
            c, s = np.cos(a), np.sin(a)
            Q = P @ np.array([[c, s], [-s, c]])
            qi = np.round(Q / args.res).astype(int) + nL
            qi = qi[np.all((qi >= 0) & (qi <= 2 * nL), 1)]
            S = np.zeros((2 * nL + 1, 2 * nL + 1), np.float32)
            S[qi[:, 0], qi[:, 1]] = 1
            npt = S.sum()
            corr = fftconvolve(M, S[::-1, ::-1], mode='valid') / npt  # (2nS+1)^2, 중앙 = 이동 없음
            surf.append(corr)
            k = np.unravel_index(np.argmax(corr), corr.shape)
            if best is None or corr[k] > best[0]:
                best = (float(corr[k]), k, a)
        s1, (bi, bj), ba = best
        gi, gj = np.mgrid[0:2 * nS + 1, 0:2 * nS + 1]
        far = np.hypot(gi - bi, gj - bj) > sep_c
        s2 = max(float(cr[far].max()) for cr in surf)
        dx, dy = (bi - nS) * args.res, (bj - nS) * args.res
        if s1 < args.min_score:
            stat['low'] += 1
            rows.append([i, kt[i], *G[i], s1, s2, dx, dy, np.degrees(ba), 0, 0, 0, 0])
            continue
        if s2 > args.max_ratio * s1:
            stat['ambig'] += 1
            rows.append([i, kt[i], *G[i], s1, s2, dx, dy, np.degrees(ba), 0, 0, 0, 0])
            continue
        # 3D ICP 로 다듬기: 키프레임 위치를 축으로 ba 회전 + (dx, dy) 이동
        c, s = np.cos(ba), np.sin(ba)
        C = np.eye(4)
        C[:2, :2] = [[c, -s], [s, c]]
        C[:2, 3] = G[i, :2] + [dx, dy] - C[:2, :2] @ G[i, :2]
        C[2, 3] = tz
        T0 = C @ Tg[i]
        T, info = icp_p2plane(allpts[off[i]:off[i + 1]].astype(np.float64), tree, ref3, nrm, T0)
        p0, p1 = pose2(T0), pose2(T) if info is not None else None
        if info is None or info['overlap'] < 0.5 or info['inlier10'] < 0.25 or info['rmse'] > 0.13 or \
                np.hypot(*(p1[:2] - p0[:2])) > 0.3 or abs(wrap(p1[2] - p0[2])) > np.radians(1.5):
            stat['icp'] += 1
            rows.append([i, kt[i], *G[i], s1, s2, dx, dy, np.degrees(ba), 0, 0, 0, 0])
            continue
        stat['ok'] += 1
        rows.append([i, kt[i], *G[i], s1, s2, dx, dy, np.degrees(ba), 1, *p1])
    R = np.array(rows)
    np.savetxt(args.out, R, fmt='%.6f',
               header='kf t gx gy gyaw score second dx dy dyaw_deg ok ax ay ayaw')
    print(f'탐색 {len(R)}곳: 기준점 채택 {stat["ok"]}, 애매(반복 구조/긴 복도) {stat["ambig"]}, '
          f'기존 맵과 안 겹침 {stat["low"]}, ICP 불일치 {stat["icp"]}, 점 부족 {stat["few"]}  '
          f'({time.time() - t_start:.0f}s)')
    ok = R[:, 10] > 0.5
    t0 = times[0]
    print('기준점 보정량 (GLIM 대비, 60초 구간 중앙값):')
    for w0 in np.arange(0, kt[-1] - t0, 60):
        m = ok & (R[:, 1] - t0 >= w0) & (R[:, 1] - t0 < w0 + 60)
        a = (R[:, 1] - t0 >= w0) & (R[:, 1] - t0 < w0 + 60)
        if not a.any():
            continue
        if m.any():
            d = R[m, 11:13] - R[m, 2:4]
            dyaw = np.degrees(wrap(R[m, 13] - R[m, 4]))
            print(f'  t+{w0:4.0f}s  위치({R[a, 2].mean():6.1f},{R[a, 3].mean():6.1f})  기준점 {m.sum():2d}/{a.sum():2d}  '
                  f'dx {np.median(d[:, 0]):+.2f} dy {np.median(d[:, 1]):+.2f} yaw {np.median(dyaw):+.1f}°')
        else:
            print(f'  t+{w0:4.0f}s  위치({R[a, 2].mean():6.1f},{R[a, 3].mean():6.1f})  기준점  0/{a.sum():2d}')
    print(f'저장: {args.out}')


if __name__ == '__main__':
    main()
