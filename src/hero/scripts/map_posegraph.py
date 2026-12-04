#!/usr/bin/env python3
"""새 bag 궤적을 기존 맵 좌표에서 다시 최적화한다 (2D 포즈 그래프).

GLIM 궤적은 짧은 구간에선 정확하지만 긴 복도 등에서 수 m 밀릴 수 있다. 그러면
같은 곳을 다른 시각에 지나간 스캔이 서로 어긋나 벽이 두 겹이 된다. 키프레임
(map_align_bag.py 가 저장한 0.5 s 간격 스캔)마다 포즈 (x, y, yaw) 를 두고 세 가지
제약을 한 번에 푼다.

  연속 이동   GLIM 의 키프레임 간 상대 이동 (짧은 구간은 정확)
  기존 맵     map_align_bag 이 채택한 기존 맵 정합 결과 (절대 위치)
  재방문      다른 시각에 같은 곳을 지난 키프레임끼리 스캔 정합 (새 구역 밀림 보정)

결과 궤적(TUM)을 glim_traj_densify.py --traj 로 넘기면 일관된 점군이 나온다.

사용법:
  python3 map_posegraph.py <align_dir> <glim_traj.txt> <out_traj.txt>
    align_dir: align_keyframes.txt, keyframe_scans.npz 가 있는 폴더
"""

import argparse
import os
import sys
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import coo_matrix
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from glim_traj_densify import interp_poses, load_trajectory, voxel_downsample  # noqa: E402
from map_align_bag import estimate_normals, icp_p2plane  # noqa: E402


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def pose2(T):
    return np.array([T[0, 3], T[1, 3], np.arctan2(T[1, 0], T[0, 0])])


def rel2(a, b):
    """a 기준 b 의 상대 포즈 (2D)."""
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    dx, dy = b[..., 0] - a[..., 0], b[..., 1] - a[..., 1]
    return np.stack([c * dx + s * dy, -s * dx + c * dy, wrap(b[..., 2] - a[..., 2])], -1)


class Graph:
    def __init__(self, n):
        self.n = n
        self.rel = []    # (i, j, meas[3], sigma[3])
        self.prior = []  # (i, meas[3], sigma[3])

    def build(self):
        r = self.rel
        self.ri = np.array([e[0] for e in r], int)
        self.rj = np.array([e[1] for e in r], int)
        self.rm = np.array([e[2] for e in r])
        self.rs = np.array([e[3] for e in r])
        p = self.prior
        self.pi = np.array([e[0] for e in p], int)
        self.pm = np.array([e[1] for e in p]).reshape(-1, 3)
        self.ps = np.array([e[2] for e in p]).reshape(-1, 3)

    def residual(self, x):
        X = x.reshape(-1, 3)
        e_rel = rel2(X[self.ri], X[self.rj]) - self.rm
        e_rel[:, 2] = wrap(e_rel[:, 2])
        e_pri = X[self.pi] - self.pm
        e_pri[:, 2] = wrap(e_pri[:, 2])
        return np.concatenate([(e_rel / self.rs).ravel(), (e_pri / self.ps).ravel()])

    def jacobian(self, x):
        X = x.reshape(-1, 3)
        a, b = X[self.ri], X[self.rj]
        c, s = np.cos(a[:, 2]), np.sin(a[:, 2])
        dx, dy = b[:, 0] - a[:, 0], b[:, 1] - a[:, 1]
        m = len(self.ri)
        rows, cols, vals = [], [], []

        def put(r, cidx, v):
            rows.append(r)
            cols.append(cidx)
            vals.append(v)

        k = np.arange(m) * 3
        sx, sy, st = self.rs[:, 0], self.rs[:, 1], self.rs[:, 2]
        # e_x = c*dx + s*dy ; e_y = -s*dx + c*dy ; e_t = tj - ti
        put(k, 3 * self.ri, -c / sx)
        put(k, 3 * self.ri + 1, -s / sx)
        put(k, 3 * self.ri + 2, (-s * dx + c * dy) / sx)
        put(k, 3 * self.rj, c / sx)
        put(k, 3 * self.rj + 1, s / sx)
        put(k + 1, 3 * self.ri, s / sy)
        put(k + 1, 3 * self.ri + 1, -c / sy)
        put(k + 1, 3 * self.ri + 2, (-c * dx - s * dy) / sy)
        put(k + 1, 3 * self.rj, -s / sy)
        put(k + 1, 3 * self.rj + 1, c / sy)
        put(k + 2, 3 * self.ri + 2, -1.0 / st)
        put(k + 2, 3 * self.rj + 2, 1.0 / st)
        base = 3 * m
        q = np.arange(len(self.pi)) * 3 + base
        for d in range(3):
            put(q + d, 3 * self.pi + d, 1.0 / self.ps[:, d])
        r = np.concatenate([np.broadcast_to(a, np.shape(v)) for a, v in zip(rows, vals)])
        cidx = np.concatenate([np.broadcast_to(a, np.shape(v)) for a, v in zip(cols, vals)])
        v = np.concatenate([np.broadcast_to(v, np.shape(v)) for v in vals])
        return coo_matrix((v, (r, cidx)), shape=(base + 3 * len(self.pi), 3 * self.n)).tocsr()

    def solve(self, x0, scale):
        self.build()
        t0 = time.time()
        res = least_squares(self.residual, x0.ravel(), jac=self.jacobian, method='trf',
                            loss='cauchy', f_scale=scale, x_scale='jac', max_nfev=300,
                            tr_solver='lsmr')
        print(f'  최적화 {time.time() - t0:.1f}s, 비용 {res.cost:.1f}, 반복 {res.nfev}')
        return res.x.reshape(-1, 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('align_dir')
    ap.add_argument('glim_traj')
    ap.add_argument('out_traj')
    ap.add_argument('--odom-xy', type=float, default=0.02, help='연속 이동 위치 오차(m) + 이동거리 1%%')
    ap.add_argument('--odom-yaw', type=float, default=0.3, help='연속 이동 회전 오차(도)')
    ap.add_argument('--prior-xy', type=float, default=0.25, help='기존 맵 정합 위치 오차(m)')
    ap.add_argument('--prior-yaw', type=float, default=1.0, help='기존 맵 정합 회전 오차(도)')
    ap.add_argument('--loop-xy', type=float, default=0.05, help='재방문 정합 위치 오차(m)')
    ap.add_argument('--loop-yaw', type=float, default=0.5, help='재방문 정합 회전 오차(도)')
    ap.add_argument('--loop-radius', type=float, default=5.0)
    ap.add_argument('--loop-max-dyaw', type=float, default=180.0, help='진행 방향 차이 허용(도)')
    ap.add_argument('--loop-min-overlap', type=float, default=0.5)
    ap.add_argument('--loop-min-inlier', type=float, default=0.3)
    ap.add_argument('--submap', type=int, default=6, help='재방문 정합 대상: 앞뒤 키프레임 수')
    ap.add_argument('--loop-min-dt', type=float, default=30.0, help='이 시간(s) 이상 떨어진 키프레임끼리만')
    ap.add_argument('--loop-every', type=int, default=2)
    ap.add_argument('--rounds', type=int, default=2)
    ap.add_argument('--anchors', help='map_anchor_search.py 결과. 있으면 이 기준점을 먼저 맞추고, '
                    '기존 맵 정합은 그 결과와 일치하는 것만 쓴다')
    ap.add_argument('--anchor-xy', type=float, default=0.10)
    ap.add_argument('--anchor-yaw', type=float, default=0.5)
    ap.add_argument('--agree-xy', type=float, default=0.3, help='기준점 결과와 기존 맵 정합 일치 허용(m)')
    ap.add_argument('--agree-yaw', type=float, default=1.0, help='기준점 결과와 기존 맵 정합 일치 허용(도)')
    args = ap.parse_args()

    kf = np.loadtxt(os.path.join(args.align_dir, 'align_keyframes.txt'))
    sc = np.load(os.path.join(args.align_dir, 'keyframe_scans.npz'))
    kt, off, allpts = sc['t'], sc['offsets'], sc['pts']
    assert len(kt) == len(kf) and np.allclose(kt, kf[:, 0]), 'keyframes 와 scans 개수가 다름'
    n = len(kt)
    scans = [allpts[off[i]:off[i + 1]].astype(np.float64) for i in range(n)]

    times, pos, quat = load_trajectory(args.glim_traj)
    kp, kq = interp_poses(kt, times, pos, quat)
    Tg = []
    for p, q in zip(kp, kq):
        T = np.eye(4)
        T[:3, :3] = Rot.from_quat(q).as_matrix()
        T[:3, 3] = p
        Tg.append(T)
    G = np.array([pose2(T) for T in Tg])
    print(f'키프레임 {n:,}개, GLIM 궤적 {len(times):,}개')

    g = Graph(n)
    yaw_s = np.radians(args.odom_yaw)
    for i in range(n - 1):
        d = rel2(G[i], G[i + 1])
        dist = np.hypot(d[0], d[1])
        sxy = args.odom_xy + 0.01 * dist
        g.rel.append((i, i + 1, d, np.array([sxy, sxy, yaw_s + np.radians(0.1) * dist])))

    good = kf[:, 10] > 0.5
    icp_prior = []
    tz = []
    for i in np.where(good)[0]:
        C = np.eye(4)
        C[:3, :3] = Rot.from_rotvec(kf[i, 7:10]).as_matrix()
        C[:3, 3] = kf[i, 4:7]
        icp_prior.append((i, pose2(C @ Tg[i]),
                          np.array([args.prior_xy, args.prior_xy, np.radians(args.prior_yaw)])))
        tz.append(kf[i, 6])

    def init_from(pri):
        """가까운 절대 제약의 자세에서 GLIM 상대 이동으로 펼친 초기값."""
        idx = np.array([p[0] for p in pri])
        X = G.copy()
        near = np.clip(np.searchsorted(idx, np.arange(n)), 0, len(idx) - 1)
        for i in range(n):
            j, Pj = pri[near[i]][0], pri[near[i]][1]
            dj = rel2(G[j], G[i])
            c, s = np.cos(Pj[2]), np.sin(Pj[2])
            X[i] = [Pj[0] + c * dj[0] - s * dj[1], Pj[1] + s * dj[0] + c * dj[1], wrap(Pj[2] + dj[2])]
        return X

    if args.anchors:
        A = np.loadtxt(args.anchors)
        A = A[A[:, 10] > 0.5]
        anc = [(int(r[0]), r[11:14], np.array([args.anchor_xy, args.anchor_xy, np.radians(args.anchor_yaw)]))
               for r in A]
        print(f'연속 이동 {n - 1:,}개, 넓은 범위 기준점 {len(anc):,}개, 기존 맵 정합 후보 {len(icp_prior):,}개')
        print('1차: 연속 이동 + 기준점')
        g.prior = list(anc)
        X = g.solve(init_from(anc), scale=3.0)
        keep = [p for p in icp_prior
                if np.hypot(*(X[p[0], :2] - p[1][:2])) < args.agree_xy
                and abs(wrap(X[p[0], 2] - p[1][2])) < np.radians(args.agree_yaw)]
        print(f'  기존 맵 정합 중 기준점 결과와 일치 {len(keep):,}개 사용, {len(icp_prior) - len(keep):,}개 버림')
        g.prior += keep
        X = g.solve(X, scale=3.0)
    else:
        g.prior = list(icp_prior)
        print(f'연속 이동 {n - 1:,}개, 기존 맵 정합 {len(g.prior):,}개')
        print('1차: 연속 이동 + 기존 맵')
        X = g.solve(init_from(g.prior), scale=3.0)

    normals = {}
    done = set()
    loop_sig = np.array([args.loop_xy, args.loop_xy, np.radians(args.loop_yaw)])
    for rnd in range(args.rounds):
        tree = cKDTree(X[:, :2])
        cand = []
        for i in range(0, n, args.loop_every):
            for j in tree.query_ball_point(X[i, :2], args.loop_radius):
                if kt[j] - kt[i] < args.loop_min_dt:
                    continue
                if abs(wrap(X[j, 2] - X[i, 2])) > np.radians(args.loop_max_dyaw):
                    continue
                cand.append((i, j))
        # i 마다, 시간 덩어리(30 s)마다 가장 가까운 j 하나
        best = {}
        for i, j in cand:
            key = (i, int(kt[j] // args.loop_min_dt))
            d = np.hypot(*(X[j, :2] - X[i, :2]))
            if key not in best or d < best[key][0]:
                best[key] = (d, j)
        pairs = [(i, j) for (i, _), (_, j) in best.items() if (i, j) not in done]
        print(f'{rnd + 2}차: 재방문 후보 {len(pairs):,}쌍 스캔 정합 중...')
        t0 = time.time()
        added = 0
        for i, j in pairs:
            done.add((i, j))
            if len(scans[i]) < 500 or len(scans[j]) < 500:
                continue
            if i not in normals:
                # 스캔 하나는 듬성듬성하므로 앞뒤 키프레임을 GLIM 상대 이동(짧은 구간은 정확)으로 모은다
                Ti_inv = np.linalg.inv(Tg[i])
                sub = []
                for k in range(max(0, i - args.submap), min(n, i + args.submap + 1)):
                    Tk = Ti_inv @ Tg[k]
                    sub.append(scans[k] @ Tk[:3, :3].T + Tk[:3, 3])
                sub = voxel_downsample(np.vstack(sub), 0.1)
                ti = cKDTree(sub)
                nrm, pl = estimate_normals(sub, ti)
                keep = pl > 0.3
                normals[i] = (cKDTree(sub[keep]), sub[keep], nrm[keep])
            ti, pts_i, n_i = normals[i]
            if len(pts_i) < 300:
                continue
            # 초기값: 현재 추정 2D 상대 포즈 + GLIM 의 roll/pitch/z
            d = rel2(X[i], X[j])
            Ti2 = np.eye(4)
            Ti2[:2, :2] = [[np.cos(d[2]), -np.sin(d[2])], [np.sin(d[2]), np.cos(d[2])]]
            Ti2[:2, 3] = d[:2]
            Ri = Rot.from_matrix(Tg[i][:3, :3]).as_euler('zyx')
            Rj = Rot.from_matrix(Tg[j][:3, :3]).as_euler('zyx')
            Li = np.eye(4)
            Li[:3, :3] = Rot.from_euler('zyx', [0, Ri[1], Ri[2]]).as_matrix()
            Lj = np.eye(4)
            Lj[:3, :3] = Rot.from_euler('zyx', [0, Rj[1], Rj[2]]).as_matrix()
            Ti2[2, 3] = Tg[j][2, 3] - Tg[i][2, 3]
            T0 = np.linalg.inv(Li) @ Ti2 @ Lj
            T, info = icp_p2plane(scans[j], ti, pts_i, n_i, T0, prior=5.0)
            if info is None or info['overlap'] < args.loop_min_overlap or \
                    info['inlier10'] < args.loop_min_inlier or info['rmse'] > 0.10:
                continue
            Tl = Li @ T @ np.linalg.inv(Lj)
            meas = pose2(Tl)
            if np.hypot(*(meas[:2] - d[:2])) > 3.0:
                continue
            g.rel.append((i, j, meas, loop_sig))
            added += 1
        print(f'  재방문 정합 채택 {added:,}개 ({time.time() - t0:.0f}s)')
        if added == 0:
            break
        X = g.solve(X, scale=3.0)

    # 결과 점검: 재방문 제약 잔차
    g.build()
    loops = np.arange(n - 1, len(g.ri))
    if len(loops):
        e = rel2(X[g.ri[loops]], X[g.rj[loops]]) - g.rm[loops]
        exy = np.hypot(e[:, 0], e[:, 1])
        e0 = rel2(G[g.ri[loops]], G[g.rj[loops]]) - g.rm[loops]
        e0xy = np.hypot(e0[:, 0], e0[:, 1])
        print(f'재방문 어긋남: GLIM 원본 중앙 {np.median(e0xy):.2f} m / 최대 {e0xy.max():.2f} m → '
              f'최적화 후 중앙 {np.median(exy):.2f} m / 95% {np.percentile(exy, 95):.2f} m')
    e = X[g.pi] - g.pm
    pxy = np.hypot(e[:, 0], e[:, 1])
    print(f'기존 맵 정합과의 차이: 중앙 {np.median(pxy):.2f} m, 95% {np.percentile(pxy, 95):.2f} m')

    # 키프레임 보정 C_i (2D) 를 GLIM 전체 궤적에 시간 보간
    dyaw = wrap(X[:, 2] - G[:, 2])
    c, s = np.cos(dyaw), np.sin(dyaw)
    ctx = X[:, 0] - (c * G[:, 0] - s * G[:, 1])
    cty = X[:, 1] - (s * G[:, 0] + c * G[:, 1])
    yaw_u = np.unwrap(dyaw)
    it = np.interp(times, kt, ctx)
    jt = np.interp(times, kt, cty)
    at = np.interp(times, kt, yaw_u)
    tzm = float(np.median(tz)) if tz else 0.0
    ca, sa = np.cos(at), np.sin(at)
    npos = np.stack([ca * pos[:, 0] - sa * pos[:, 1] + it,
                     sa * pos[:, 0] + ca * pos[:, 1] + jt,
                     pos[:, 2] + tzm], 1)
    nq = (Rot.from_euler('z', at) * Rot.from_quat(quat)).as_quat()
    np.savetxt(args.out_traj, np.hstack([times[:, None], npos, nq]),
               fmt='%.9f %.6f %.6f %.6f %.6f %.6f %.6f %.6f')
    print(f'저장: {args.out_traj}')


if __name__ == '__main__':
    main()
