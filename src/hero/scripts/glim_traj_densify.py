#!/usr/bin/env python3
"""GLIM 최적 궤적 + 원본 bag 스캔 -> 고밀도 디스큐 맵(scans.pcd).

GLIM 의 서브맵 덤프는 키프레임/voxel 다운샘플로 점을 대량 버려서(좁은 실내에서
서브맵 1개·수천 점) localization 용 맵으로는 너무 희박하다. 하지만 GLIM 이
출력하는 '루프클로징된 최적 궤적'(traj_lidar.txt, 프레임별 LiDAR 포즈)은 정확하다.

이 스크립트는 그 궤적에 rosbag 의 원본 조밀 스캔(프레임당 ~2만 점)을 다시
누적한다. 각 점은 절대 타임스탬프로 양옆 궤적 포즈를 보간(nlerp)해 변환하므로
스캔 내 모션 블러(회전 중 원거리 벽 흐림)까지 보정(deskew)된다.

결과: FAST-LIO 급 밀도 + GLIM 의 전역 정합 정확도를 가진 맵.

사용법:
  python3 glim_traj_densify.py <bag_dir> <dump_dir> <output.pcd> [--voxel 0.05]

  bag_dir : 매핑 rosbag (예: ~/map_bags/map_YYYYmmdd_HHMMSS)
  dump_dir: GLIM 덤프 디렉토리(traj_lidar.txt 포함)
  output  : 출력 PCD (예: src/hero/maps/map/scans.pcd)
"""

import argparse
import os
import sys

import numpy as np


def load_trajectory(traj_path):
    """traj_lidar.txt -> (times[K], pos[K,3], quat[K,4(xyzw)]).  TUM 포맷."""
    data = np.loadtxt(traj_path)
    if data.ndim != 2 or data.shape[1] < 8:
        raise ValueError(f'{traj_path}: TUM(ts tx ty tz qx qy qz qw) 형식 아님')
    times = data[:, 0].astype(np.float64)
    order = np.argsort(times)
    data = data[order]
    times = times[order]
    pos = data[:, 1:4].astype(np.float64)
    quat = data[:, 4:8].astype(np.float64)  # qx qy qz qw
    quat /= np.linalg.norm(quat, axis=1, keepdims=True)
    return times, pos, quat


def interp_poses(tp, times, pos, quat):
    """점 시각 tp[N] 에 대해 양옆 포즈를 보간 -> (pos_p[N,3], quat_p[N,4])."""
    i1 = np.searchsorted(times, tp)
    i1 = np.clip(i1, 1, len(times) - 1)
    i0 = i1 - 1
    t0 = times[i0]
    t1 = times[i1]
    denom = np.where((t1 - t0) > 1e-9, (t1 - t0), 1.0)
    a = np.clip((tp - t0) / denom, 0.0, 1.0)[:, None]

    p = pos[i0] * (1.0 - a) + pos[i1] * a

    q0 = quat[i0]
    q1 = quat[i1].copy()
    # 같은 반구로 정렬(짧은 경로 보간)
    dot = np.sum(q0 * q1, axis=1)
    q1[dot < 0] *= -1.0
    q = q0 * (1.0 - a) + q1 * a  # nlerp (10Hz 간격이라 각도 작음 -> slerp 근사)
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    return p, q


def rotate_by_quat(q, v):
    """쿼터니언 q[N,4(xyzw)] 로 벡터 v[N,3] 회전(벡터화)."""
    qv = q[:, :3]
    qw = q[:, 3:4]
    t = 2.0 * np.cross(qv, v)
    return v + qw * t + np.cross(qv, t)


def voxel_downsample(points, voxel):
    if voxel <= 0 or len(points) == 0:
        return points
    keys = np.floor(points / voxel).astype(np.int64)
    keys -= keys.min(axis=0)
    dims = keys.max(axis=0) + 1
    flat = (keys[:, 0] * dims[1] + keys[:, 1]) * dims[2] + keys[:, 2]
    _, idx = np.unique(flat, return_index=True)
    return points[idx]


def write_pcd_binary_xyz(path, points):
    n = len(points)
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        'FIELDS x y z\n'
        'SIZE 4 4 4\n'
        'TYPE F F F\n'
        'COUNT 1 1 1\n'
        f'WIDTH {n}\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {n}\n'
        'DATA binary\n'
    )
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(points.astype(np.float32).tobytes())


def main():
    ap = argparse.ArgumentParser(
        description='GLIM 궤적 + bag 스캔 -> 고밀도 디스큐 PCD')
    ap.add_argument('bag', help='매핑 rosbag 디렉토리')
    ap.add_argument('dump', help='GLIM 덤프 디렉토리(traj_lidar.txt 포함)')
    ap.add_argument('output', help='출력 PCD 경로')
    ap.add_argument('--voxel', type=float, default=0.05,
                    help='최종 voxel 다운샘플 크기(m) (기본 0.05)')
    ap.add_argument('--lidar-topic', default='/livox/lidar')
    ap.add_argument('--min-range', type=float, default=0.5,
                    help='이 거리(m) 미만 점 제거(자기 몸체)')
    ap.add_argument('--max-range', type=float, default=50.0,
                    help='이 거리(m) 초과 점 제거')
    ap.add_argument('--fov-deg', type=float, default=360.0,
                    help='라이다 정면(+x) 기준 이 각도(도) 안의 점만 쌓는다. 로봇 뒤를 따라 '
                         '걷는 사람 잔상을 빼려면 180 (기본 360=전방위)')
    ap.add_argument('--traj', default='traj_lidar.txt',
                    help='덤프 내 궤적 파일명 (기본 traj_lidar.txt)')
    ap.add_argument('--compact-million', type=float, default=5.0,
                    help='버퍼가 이 백만점을 넘으면 전역 다운샘플로 병합'
                         '(작을수록 RAM 절약/약간 느림, 기본 5.0=500만점)')
    args = ap.parse_args()

    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    bag = os.path.expanduser(args.bag)
    dump = os.path.expanduser(args.dump)
    traj_path = os.path.join(dump, args.traj)
    if not os.path.exists(traj_path):
        print(f'ERROR: 궤적 파일 없음: {traj_path}')
        sys.exit(1)

    times, pos, quat = load_trajectory(traj_path)
    print(f'궤적 포즈 {len(times):,}개  '
          f'(t {times[0]:.3f} ~ {times[-1]:.3f}, {times[-1]-times[0]:.1f}s)')

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('', ''))
    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if args.lidar_topic not in type_map:
        print(f'ERROR: bag 에 {args.lidar_topic} 없음. 토픽: {list(type_map)}')
        sys.exit(1)

    pt_dtype = np.dtype({
        'names': ['x', 'y', 'z', 'intensity', 'tag', 'line', 'timestamp'],
        'formats': ['<f4', '<f4', '<f4', '<f4', 'u1', 'u1', '<f8'],
        'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 26})

    t_lo = times[0] - 0.06
    t_hi = times[-1] + 0.06
    min_r2 = args.min_range ** 2
    max_r2 = args.max_range ** 2
    half_fov = np.radians(args.fov_deg) / 2.0

    # 메모리 안전(증분 압축): 버퍼가 임계치를 넘으면 즉시 전역 voxel 다운샘플로
    # 병합. 이렇게 하면 peak RAM 이 '주행 시간'이 아니라 '최종 맵 크기(면적)'에
    # 비례해 묶여, 아무리 넓은/긴 구역도 OOM 없이 처리된다.
    compact_thresh = max(1_000_000, int(args.compact_million * 1_000_000))
    global_pts = None       # 지금까지 다운샘플된 전역 점들(float32 [M,3])
    buf = []
    buf_count = 0
    used = 0
    skipped = 0
    raw_total = 0
    msg_cls = get_message(type_map[args.lidar_topic])

    def compact(global_pts, buf):
        arrs = ([] if global_pts is None else [global_pts]) + buf
        merged = np.vstack(arrs)
        return voxel_downsample(merged, args.voxel).astype(np.float32)

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic != args.lidar_topic:
            continue
        msg = deserialize_message(data, msg_cls)
        hs = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if hs < t_lo or hs > t_hi:
            skipped += 1
            continue
        a = np.frombuffer(bytes(msg.data), dtype=pt_dtype)
        xyz = np.stack([a['x'], a['y'], a['z']], axis=1).astype(np.float64)
        tp = a['timestamp'].astype(np.float64) * 1e-9  # ns -> s (절대 epoch)

        r2 = np.einsum('ij,ij->i', xyz, xyz)
        m = np.isfinite(r2) & (r2 >= min_r2) & (r2 <= max_r2)
        if args.fov_deg < 360.0:
            m &= np.abs(np.arctan2(xyz[:, 1], xyz[:, 0])) <= half_fov
        if not np.any(m):
            continue
        xyz = xyz[m]
        tp = tp[m]
        raw_total += len(xyz)

        p, q = interp_poses(tp, times, pos, quat)
        world = rotate_by_quat(q, xyz) + p
        ds = voxel_downsample(world, args.voxel).astype(np.float32)
        buf.append(ds)
        buf_count += len(ds)
        used += 1

        if buf_count >= compact_thresh:
            global_pts = compact(global_pts, buf)
            buf = []
            buf_count = 0
            print(f'  ...{used} 스캔 처리, 전역 점 {len(global_pts):,} (증분 압축)')

    print(f'사용 스캔 {used}개 (범위밖 {skipped}개 스킵), 원시 점 {raw_total:,}')
    if global_pts is None and not buf:
        print('ERROR: 누적된 점이 없습니다.')
        sys.exit(1)
    if buf:
        global_pts = compact(global_pts, buf)
    points = global_pts
    print(f'최종 점 {len(points):,}')

    write_pcd_binary_xyz(args.output, points)
    size_mb = os.path.getsize(args.output) / (1024 * 1024)
    print(f'저장: {args.output} ({size_mb:.1f} MB)')


if __name__ == '__main__':
    main()
