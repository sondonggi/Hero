#!/usr/bin/env python3
"""GLIM 덤프 품질 검사(QA) — 재매핑 직후 "이 맵을 채택해도 되는지" 합격/불합격 판정.

이전 실패 사례(서브맵 1개, 궤적 0.18 m, 5,921점)처럼 "사실상 매핑이 안 된 덤프"를
scans.pcd 로 채택하기 전에 걸러내는 것이 목적입니다.

검사 항목:
  - 서브맵 개수
  - 누적 점 수 / voxel 다운샘플 후 점 수
  - 궤적(traj_lidar.txt): 포즈 수, 주행 시간, 경로 길이, 직선 범위, 평균 프레임율
  - 맵 XY 범위(bbox)
  - 탑다운 점유 이미지(PNG) 저장 → 눈으로 전 구역 커버/벽 두께 확인

사용법:
  python3 src/hero/scripts/check_glim_map.py [dump_dir] [--voxel 0.05] [--png 경로]
  python3 src/hero/scripts/check_glim_map.py ~/glim_dump
  # 합격 기준을 환경 크기에 맞게 조정:
  python3 src/hero/scripts/check_glim_map.py ~/glim_dump --min-submaps 10 --min-path 20 --min-points 200000

합격(PASS)이면 종료코드 0, 불합격(FAIL)이면 1 을 반환합니다.
"""
import argparse
import os
import sys

import numpy as np


def parse_T_world_origin(data_txt_path):
    with open(data_txt_path, 'r') as f:
        lines = f.readlines()
    for i, line in enumerate(lines):
        if line.strip().startswith('T_world_origin'):
            rows = [[float(v) for v in lines[j].split()] for j in range(i + 1, i + 5)]
            return np.array(rows, dtype=np.float64)
    raise ValueError(f'{data_txt_path}: T_world_origin 없음')


def read_points_compact(path):
    arr = np.frombuffer(open(path, 'rb').read(), dtype=np.float32)
    return arr.reshape(-1, 3).astype(np.float64)


def voxel_downsample(points, voxel):
    if voxel <= 0 or len(points) == 0:
        return points
    keys = np.floor(points / voxel).astype(np.int64)
    keys -= keys.min(axis=0)
    dims = keys.max(axis=0) + 1
    flat = (keys[:, 0] * dims[1] + keys[:, 1]) * dims[2] + keys[:, 2]
    _, idx = np.unique(flat, return_index=True)
    return points[idx]


def find_submap_dirs(dump_dir):
    subs = []
    for name in os.listdir(dump_dir):
        p = os.path.join(dump_dir, name)
        if os.path.isdir(p) and name.isdigit() and \
                os.path.exists(os.path.join(p, 'points_compact.bin')):
            subs.append((int(name), p))
    subs.sort()
    return [p for _, p in subs]


def load_trajectory(dump_dir):
    """traj_lidar.txt: timestamp x y z qx qy qz qw. 경로길이/시간/프레임율 계산."""
    path = os.path.join(dump_dir, 'traj_lidar.txt')
    if not os.path.exists(path):
        return None
    data = np.loadtxt(path)
    if data.ndim == 1:
        data = data.reshape(1, -1)
    t = data[:, 0]
    xyz = data[:, 1:4]
    seg = np.linalg.norm(np.diff(xyz, axis=0), axis=1) if len(xyz) > 1 else np.array([0.0])
    duration = float(t[-1] - t[0]) if len(t) > 1 else 0.0
    return dict(
        n=len(xyz),
        duration=duration,
        path_len=float(seg.sum()),
        extent=(xyz.max(axis=0) - xyz.min(axis=0)) if len(xyz) else np.zeros(3),
        rate=(len(xyz) / duration if duration > 0 else 0.0),
    )


def render_topdown(points, out_png, res=0.05, zlo=-0.2, zhi=1.2):
    try:
        from PIL import Image
    except Exception as e:
        print(f"  (PIL 없음 → 탑다운 PNG 생략: {e})")
        return None
    m = (points[:, 2] >= zlo) & (points[:, 2] <= zhi)
    p = points[m]
    if len(p) == 0:
        print("  (nav 밴드에 점 없음 → PNG 생략)")
        return None
    mn = p[:, :2].min(axis=0)
    mx = p[:, :2].max(axis=0)
    W = int(np.ceil((mx[0] - mn[0]) / res)) + 1
    H = int(np.ceil((mx[1] - mn[1]) / res)) + 1
    grid = np.zeros((H, W), dtype=bool)
    ix = ((p[:, 0] - mn[0]) / res).astype(np.int64)
    iy = ((p[:, 1] - mn[1]) / res).astype(np.int64)
    grid[iy, ix] = True
    img = np.where(grid, 0, 255).astype(np.uint8)
    # 1px 팽창(얇은 벽 가시화)
    d = img.copy()
    d[1:, :] = np.minimum(d[1:, :], img[:-1, :]); d[:-1, :] = np.minimum(d[:-1, :], img[1:, :])
    d[:, 1:] = np.minimum(d[:, 1:], img[:, :-1]); d[:, :-1] = np.minimum(d[:, :-1], img[:, 1:])
    Image.fromarray(np.flipud(d), 'L').save(out_png)
    return (W, H)


def main():
    ap = argparse.ArgumentParser(description='GLIM 덤프 QA / 합격판정')
    ap.add_argument('dump_dir', nargs='?', default='~/glim_dump')
    ap.add_argument('--voxel', type=float, default=0.05)
    ap.add_argument('--png', default='/tmp/glim_map_qa.png')
    ap.add_argument('--min-submaps', type=int, default=5)
    ap.add_argument('--min-path', type=float, default=5.0, help='최소 주행 경로 길이(m)')
    ap.add_argument('--min-points', type=int, default=100000, help='voxel 후 최소 점 수')
    args = ap.parse_args()

    dump_dir = os.path.expanduser(args.dump_dir)
    if not os.path.isdir(dump_dir):
        print(f'ERROR: 덤프 디렉토리 없음: {dump_dir}')
        sys.exit(2)

    submaps = find_submap_dirs(dump_dir)
    print('=' * 56)
    print(f'GLIM 맵 QA: {dump_dir}')
    print('=' * 56)
    print(f'서브맵 개수       : {len(submaps)}')

    total_raw = 0
    clouds = []
    for sub in submaps:
        try:
            T = parse_T_world_origin(os.path.join(sub, 'data.txt'))
            pts = read_points_compact(os.path.join(sub, 'points_compact.bin'))
            clouds.append(pts @ T[:3, :3].T + T[:3, 3])
            total_raw += len(pts)
        except Exception as e:
            print(f'  [경고] {os.path.basename(sub)} 읽기 실패: {e}')

    points = np.vstack(clouds) if clouds else np.zeros((0, 3))
    vox = voxel_downsample(points, args.voxel) if len(points) else points
    print(f'누적 점 수        : {total_raw:,}')
    print(f'voxel({args.voxel}m) 후 점 수: {len(vox):,}')
    if len(vox):
        ext = vox.max(axis=0) - vox.min(axis=0)
        print(f'맵 XY 범위        : {ext[0]:.1f} x {ext[1]:.1f} m   (Z {ext[2]:.1f} m)')

    traj = load_trajectory(dump_dir)
    if traj:
        print(f'궤적 포즈 수      : {traj["n"]:,}')
        print(f'주행 시간         : {traj["duration"]:.1f} s')
        print(f'경로 길이         : {traj["path_len"]:.2f} m')
        print(f'직선 이동 범위    : {traj["extent"][0]:.1f} x {traj["extent"][1]:.1f} m')
        print(f'평균 프레임율     : {traj["rate"]:.1f} Hz  (10Hz 대비 낮으면 프레임드롭/과부하)')
    else:
        print('궤적              : traj_lidar.txt 없음')

    size = render_topdown(points, args.png) if len(points) else None
    if size:
        print(f'탑다운 이미지     : {args.png}  ({size[0]}x{size[1]}px)')

    # ---- 합격 판정 ----
    fails = []
    if len(submaps) < args.min_submaps:
        fails.append(f'서브맵 {len(submaps)} < {args.min_submaps} (주행 부족/매핑 실패 의심)')
    if traj and traj['path_len'] < args.min_path:
        fails.append(f'경로 길이 {traj["path_len"]:.1f}m < {args.min_path}m (로봇이 거의 안 움직임)')
    if len(vox) < args.min_points:
        fails.append(f'점 수 {len(vox):,} < {args.min_points:,} (맵이 너무 희박)')
    if traj and 0 < traj['rate'] < 6.0:
        fails.append(f'프레임율 {traj["rate"]:.1f}Hz (프레임드롭 — num_threads/부하 점검)')

    print('-' * 56)
    if fails:
        print('판정: ❌ FAIL — 채택하지 말고 다시 매핑하세요')
        for f in fails:
            print(f'   - {f}')
        print('-' * 56)
        sys.exit(1)
    print('판정: ✅ PASS — scans.pcd 로 변환/채택 가능')
    print(f'   다음: python3 src/hero/scripts/glim_dump_to_pcd.py {args.dump_dir} '
          f'src/hero/maps/map/scans.pcd --voxel {args.voxel}')
    print('-' * 56)
    sys.exit(0)


if __name__ == '__main__':
    main()
