#!/usr/bin/env python3
"""새로 녹화한 bag 의 GLIM 궤적을 기존 맵 좌표로 옮긴다.

두 번 따로 만든 맵은 출발 자세가 같아도 구역마다 수십 cm, 몇 도씩 어긋난다.
한 번의 이동/회전으로는 맞지 않으므로, bag 스캔을 일정 간격으로 기존 맵에
정합(point-to-plane ICP)해 시간에 따라 변하는 보정값을 구하고, 그 보정을
GLIM 궤적 전체에 적용한다. 기존 맵과 겹치지 않는 구간은 앞뒤 보정값을 이어서
GLIM 의 상대 움직임을 그대로 쓴다.

출력 궤적(TUM)을 glim_traj_densify.py --traj 로 넘기면 기존 맵과 같은 좌표의
점군이 나온다.

사용법:
  python3 map_align_bag.py <bag_dir> <traj_lidar.txt> <ref_map.pcd> <out_dir>
"""

import argparse
import os
import sys
import time

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from glim_traj_densify import (load_trajectory, interp_poses,  # noqa: E402
                               rotate_by_quat, voxel_downsample)


def read_pcd_xyz(path):
    with open(path, 'rb') as f:
        h = {}
        while True:
            line = f.readline().decode('ascii', errors='ignore').strip()
            k, *v = line.split()
            h[k] = v
            if k == 'DATA':
                break
        n = int(h['POINTS'][0])
        fields = h['FIELDS']
        sizes = [int(s) for s in h['SIZE']]
        types = h['TYPE']
        tmap = {('F', 4): '<f4', ('F', 8): '<f8', ('U', 1): 'u1',
                ('U', 2): '<u2', ('U', 4): '<u4', ('I', 4): '<i4'}
        dt = np.dtype([(a, tmap[(t, s)]) for a, s, t in zip(fields, sizes, types)])
        if h['DATA'][0] != 'binary':
            raise ValueError(f'{path}: binary PCD 만 지원')
        a = np.frombuffer(f.read(n * dt.itemsize), dt, n)
    return np.stack([a['x'], a['y'], a['z']], 1).astype(np.float64)


def estimate_normals(pts, tree, k=12):
    _, idx = tree.query(pts, k=k)
    nb = pts[idx]
    c = nb - nb.mean(1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', c, c) / k
    w, v = np.linalg.eigh(cov)
    normals = v[:, :, 0]
    planarity = (w[:, 1] - w[:, 0]) / np.maximum(w[:, 2], 1e-9)
    return normals, planarity


def to_mat(p, q):
    T = np.eye(4)
    T[:3, :3] = Rot.from_quat(q).as_matrix()
    T[:3, 3] = p
    return T


def yaw_of(T):
    return float(np.degrees(np.arctan2(T[1, 0], T[0, 0])))


def icp_p2plane(src, tree, map_pts, map_n, T0, schedule=(1.0, 0.6, 0.4, 0.25, 0.15),
                iters=4, prior=50.0):
    """src(라이다 좌표) -> 맵. prior: 초기값 쪽으로 당기는 감쇠(복도 축 퇴화 대비)."""
    c = T0[:3, 3].copy()
    Tc = np.eye(4)
    Tc[:3, 3] = c
    Tc_inv = np.eye(4)
    Tc_inv[:3, 3] = -c
    T = T0.copy()
    for th in schedule:
        for _ in range(iters):
            s = src @ T[:3, :3].T + T[:3, 3]
            d, i = tree.query(s, distance_upper_bound=th)
            m = np.isfinite(d)
            if m.sum() < 100:
                return T, None
            p = s[m]
            q = map_pts[i[m]]
            n = map_n[i[m]]
            r = np.einsum('ij,ij->i', p - q, n)
            J = np.hstack([np.cross(p - c, n), n])
            w = 1.0 / np.maximum(1.0, np.abs(r) / 0.05)
            H = (J * w[:, None]).T @ J
            g = (J * w[:, None]).T @ r
            # 초기값에서 벗어난 만큼 되돌리는 약한 사전항 (로봇 위치 중심)
            dT = Tc_inv @ T @ np.linalg.inv(T0) @ Tc
            e = np.concatenate([Rot.from_matrix(dT[:3, :3]).as_rotvec(), dT[:3, 3]])
            H += prior * np.eye(6)
            g += prior * e
            x = -np.linalg.solve(H, g)
            D = np.eye(4)
            D[:3, :3] = Rot.from_rotvec(x[:3]).as_matrix()
            D[:3, 3] = x[3:]
            T = Tc @ D @ Tc_inv @ T
            if np.linalg.norm(x) < 1e-4:
                break
    s = src @ T[:3, :3].T + T[:3, 3]
    d, i = tree.query(s, distance_upper_bound=0.5)
    m = np.isfinite(d)
    r = np.abs(np.einsum('ij,ij->i', s[m] - map_pts[i[m]], map_n[i[m]]))
    Hn = (np.hstack([np.cross(s[m], map_n[i[m]]), map_n[i[m]]]))
    ev = np.linalg.eigvalsh(Hn[:, 3:].T @ Hn[:, 3:]) / max(m.sum(), 1)
    info = {
        'n': len(src),
        'overlap': float(m.mean()),
        'inlier10': float((d < 0.10).mean()),
        'rmse': float(np.sqrt(np.mean(r ** 2))) if m.any() else 9.9,
        'trans_ev_min': float(ev[0]),
    }
    return T, info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('traj')
    ap.add_argument('ref_map')
    ap.add_argument('out_dir')
    ap.add_argument('--every', type=int, default=5, help='몇 번째 스캔마다 정합할지 (10Hz 기준 5=0.5s)')
    ap.add_argument('--stack', type=int, default=3, help='정합 한 번에 쌓을 연속 스캔 수')
    ap.add_argument('--max-range', type=float, default=20.0)
    ap.add_argument('--min-range', type=float, default=1.0)
    ap.add_argument('--lidar-topic', default='/livox/lidar')
    ap.add_argument('--min-overlap', type=float, default=0.5)
    ap.add_argument('--min-inlier', type=float, default=0.25, help='10 cm 이내 점 비율 하한')
    ap.add_argument('--max-rmse', type=float, default=0.13)
    ap.add_argument('--max-corr-yaw', type=float, default=5.0,
                    help='보정 회전 절대 상한(도). 같은 출발점에서 만든 두 맵은 방향이 거의 같다')
    ap.add_argument('--yaw-tol', type=float, default=1.5, help='이전 채택 보정 대비 회전 허용(도)')
    ap.add_argument('--yaw-rate', type=float, default=0.05, help='이동 1 m 당 추가 회전 허용(도)')
    ap.add_argument('--pos-tol', type=float, default=0.5, help='이전 채택 보정 대비 위치 허용(m)')
    ap.add_argument('--pos-rate', type=float, default=0.03, help='이동 1 m 당 추가 위치 허용(m)')
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    times, pos, quat = load_trajectory(os.path.expanduser(args.traj))
    print(f'GLIM 궤적 {len(times):,}개, {times[-1] - times[0]:.0f}s')

    t0 = time.time()
    ref = read_pcd_xyz(os.path.expanduser(args.ref_map))
    ref = ref[(ref[:, 2] > -0.3) & (ref[:, 2] < 3.6)]
    ref = voxel_downsample(ref, 0.1)
    tree = cKDTree(ref)
    normals, planarity = estimate_normals(ref, tree)
    keep = planarity > 0.3
    ref, normals = ref[keep], normals[keep]
    tree = cKDTree(ref)
    print(f'기준 맵 {len(ref):,}점 (평면성 필터 후), {time.time() - t0:.1f}s')

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=os.path.expanduser(args.bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[args.lidar_topic]))
    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    msg_cls = get_message(type_map[args.lidar_topic])
    pt_dtype = np.dtype({
        'names': ['x', 'y', 'z', 'intensity', 'tag', 'line', 'timestamp'],
        'formats': ['<f4', '<f4', '<f4', '<f4', 'u1', 'u1', '<f8'],
        'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 26})

    C = np.eye(4)  # 현재 보정: T_ref = C @ T_glim
    # 보정은 이동 거리에 따라 천천히만 변해야 한다. 한 번씩은 작은 변화라도 쌓이면
    # 수십 도 틀어지므로 직전뿐 아니라 5/20/50 m 전에 채택한 보정과도 비교한다.
    travel = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1))])
    accepted = []  # (이동거리, C)
    acc_s = []
    n_drift_reject = 0
    rows = []
    scans_t = []
    scans_pts = []
    stack = []
    idx = 0
    rng = np.random.default_rng(0)
    while reader.has_next():
        _, data, _ = reader.read_next()
        phase = idx % args.every
        idx += 1
        if phase >= args.stack:
            continue
        msg = deserialize_message(data, msg_cls)
        a = np.frombuffer(bytes(msg.data), dtype=pt_dtype)
        xyz = np.stack([a['x'], a['y'], a['z']], 1).astype(np.float64)
        tp = a['timestamp'].astype(np.float64) * 1e-9
        r2 = np.einsum('ij,ij->i', xyz, xyz)
        m = np.isfinite(r2) & (r2 > args.min_range ** 2) & (r2 < args.max_range ** 2)
        m &= (tp > times[0]) & (tp < times[-1])
        if m.any():
            p, q = interp_poses(tp[m], times, pos, quat)
            stack.append((rotate_by_quat(q, xyz[m]) + p, tp[m]))
        if phase != args.stack - 1 or not stack:
            stack = []
            continue
        world = np.vstack([s[0] for s in stack])
        tk = float(np.median(np.concatenate([s[1] for s in stack])))
        stack = []
        pk, qk = interp_poses(np.array([tk]), times, pos, quat)
        Tg = to_mat(pk[0], qk[0])
        Tg_inv = np.linalg.inv(Tg)
        local = world @ Tg_inv[:3, :3].T + Tg_inv[:3, 3]
        local = voxel_downsample(local, 0.15)
        if len(local) > 5000:
            local = local[rng.choice(len(local), 5000, replace=False)]
        if len(local) < 300:
            continue
        scans_t.append(tk)
        scans_pts.append(local.astype(np.float32))
        T0 = C @ Tg
        T, info = icp_p2plane(local, tree, ref, normals, T0)
        if info is None:
            rows.append([tk, *Tg[:3, 3], 0, 0, 0, 0, 0, 0, 0, 9.9, 0, 0])
            continue
        Cn = T @ Tg_inv
        quality = (info['overlap'] > args.min_overlap and info['inlier10'] > args.min_inlier
                   and info['rmse'] < args.max_rmse)
        good = quality and abs(yaw_of(Cn)) < args.max_corr_yaw
        if good and accepted:
            s = float(np.interp(tk, times, travel))
            for back in (0.0, 5.0, 20.0, 50.0):
                j = max(0, int(np.searchsorted(acc_s, s - back, 'right')) - 1)
                s_ref, C_ref = accepted[j] if back > 0 else accepted[-1]
                ds = s - s_ref
                d_pos = float(np.linalg.norm(((Cn @ Tg)[:3, 3] - (C_ref @ Tg)[:3, 3])[:2]))
                d_yaw = abs(yaw_of(Cn) - yaw_of(C_ref))
                if d_pos > args.pos_tol + args.pos_rate * ds or \
                        d_yaw > args.yaw_tol + args.yaw_rate * ds:
                    good = False
                    n_drift_reject += 1
                    break
        if good:
            C = Cn
            accepted.append((float(np.interp(tk, times, travel)), Cn))
            acc_s.append(accepted[-1][0])
        rv = Rot.from_matrix(Cn[:3, :3]).as_rotvec()
        rows.append([tk, *Tg[:3, 3], *Cn[:3, 3], *rv, 1 if good else 0,
                     info['rmse'], info['overlap'], info['inlier10']])
        if len(rows) % 100 == 0:
            sh = (C @ Tg)[:3, 3] - Tg[:3, 3]
            print(f'  {len(rows)} 정합, t+{tk - times[0]:.0f}s  위치({Tg[0, 3]:.1f},{Tg[1, 3]:.1f}) '
                  f'보정({sh[0]:+.2f},{sh[1]:+.2f})  겹침 {info["overlap"]:.2f} rmse {info["rmse"]:.3f} '
                  f'{"OK" if good else "skip"}  {time.time() - t0:.0f}s', flush=True)

    lens = np.array([len(s) for s in scans_pts])
    np.savez(os.path.join(args.out_dir, 'keyframe_scans.npz'), t=np.array(scans_t),
             offsets=np.concatenate([[0], np.cumsum(lens)]), pts=np.vstack(scans_pts))
    R = np.array(rows)
    np.savetxt(os.path.join(args.out_dir, 'align_keyframes.txt'), R, fmt='%.6f',
               header='t gx gy gz cx cy cz rx ry rz good rmse overlap inlier10')
    good = R[:, 10] > 0.5
    print(f'정합 {len(R)}개 중 채택 {good.sum()}개 (보정 급변/누적 틀어짐으로 거부 {n_drift_reject}개)')

    # 채택한 보정값의 이상치 제거: 로봇 위치에서 본 보정량이 이웃 중앙값과 크게 다르면 버린다
    G = R[good]
    shift = np.zeros((len(G), 3))
    for j, row in enumerate(G):
        Cj = np.eye(4)
        Cj[:3, :3] = Rot.from_rotvec(row[7:10]).as_matrix()
        Cj[:3, 3] = row[4:7]
        shift[j] = Cj[:3, :3] @ row[1:4] + Cj[:3, 3] - row[1:4]
    yaw = np.array([Rot.from_rotvec(r).as_euler('zyx')[0] for r in G[:, 7:10]])
    ok = np.ones(len(G), bool)
    for j in range(len(G)):
        lo, hi = max(0, j - 6), min(len(G), j + 7)
        if np.linalg.norm(shift[j, :2] - np.median(shift[lo:hi, :2], 0)) > 0.10 or \
                abs(yaw[j] - np.median(yaw[lo:hi])) > np.radians(1.0):
            ok[j] = False
    G = G[ok]
    print(f'이상치 제거 후 {len(G)}개')

    # 모든 GLIM 포즈에 보정 보간 적용
    kt = G[:, 0]
    kc = G[:, 4:7]
    kr = G[:, 7:10]
    ct = np.stack([np.interp(times, kt, kc[:, i]) for i in range(3)], 1)
    cr = np.stack([np.interp(times, kt, kr[:, i]) for i in range(3)], 1)
    Rc = Rot.from_rotvec(cr)
    new_pos = Rc.apply(pos) + ct
    new_q = (Rc * Rot.from_quat(quat)).as_quat()
    out = np.hstack([times[:, None], new_pos, new_q])
    out_path = os.path.join(args.out_dir, 'traj_lidar.txt')
    np.savetxt(out_path, out, fmt='%.9f %.6f %.6f %.6f %.6f %.6f %.6f %.6f')

    # 정합이 비어 있는 구간(새 구역 등) 보고
    gaps = np.diff(kt)
    big = np.where(gaps > 5.0)[0]
    print(f'보정 궤적 저장: {out_path}')
    for b in big:
        i0 = np.searchsorted(times, kt[b])
        i1 = np.searchsorted(times, kt[b + 1])
        seg = pos[i0:i1]
        L = np.sum(np.linalg.norm(np.diff(seg[:, :2], axis=0), axis=1))
        print(f'  정합 없는 구간 {kt[b] - times[0]:.0f}~{kt[b + 1] - times[0]:.0f}s, 이동 {L:.1f} m, '
              f'x {seg[:, 0].min():.1f}~{seg[:, 0].max():.1f} y {seg[:, 1].min():.1f}~{seg[:, 1].max():.1f}')
    sh = new_pos - pos
    print(f'보정량(로봇 위치) 최대 {np.linalg.norm(sh[:, :2], axis=1).max():.2f} m, '
          f'중앙 {np.median(np.linalg.norm(sh[:, :2], axis=1)):.2f} m')


if __name__ == '__main__':
    main()
