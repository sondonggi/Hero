#!/usr/bin/env python3
"""GLIM 덤프 디렉토리(~/glim_dump) -> 병합 다운샘플 XYZ PCD (headless).

offline_viewer 는 OpenGL GUI 라 SSH(헤드리스)에서는 못 씁니다. 이 스크립트는
GLIM 이 종료 시 자동 저장한 덤프(dump_path)를 GUI 없이 직접 읽어 단일
scans.pcd 로 병합합니다.

덤프 구조 (글로벌 매핑 save):
  glim_dump/
    000000/  000001/  ...           # 서브맵별 폴더
      data.txt                       # 헤더에 T_world_origin(4x4) 포함
      points_compact.bin             # 서브맵 로컬좌표 점들, float32 [N,3]
      intensities_compact.bin        # float32 [N]
      covs_compact.bin               # float32 [N,6]
    graph.txt / graph.bin / values.bin / traj_*.txt

각 서브맵의 점을 T_world_origin 으로 월드 변환 후 누적 → voxel 다운샘플 →
NDT relocalization(pcd_relocalization_node)이 쓰는 XYZ binary PCD 로 저장.

사용법:
  python3 glim_dump_to_pcd.py <dump_dir> <output.pcd> [--voxel 0.05]

예:
  python3 src/hero/scripts/glim_dump_to_pcd.py \
      ~/glim_dump \
      src/hero/maps/map/scans.pcd \
      --voxel 0.05
"""

import argparse
import os
import sys

import numpy as np


def parse_T_world_origin(data_txt_path):
    """data.txt 헤더에서 'T_world_origin:' 다음 4x4 행렬을 파싱."""
    with open(data_txt_path, 'r') as f:
        lines = f.readlines()
    for i, line in enumerate(lines):
        if line.strip().startswith('T_world_origin'):
            rows = []
            for j in range(i + 1, i + 5):
                vals = lines[j].split()
                if len(vals) != 4:
                    raise ValueError(
                        f'{data_txt_path}: T_world_origin 4x4 파싱 실패')
                rows.append([float(v) for v in vals])
            return np.array(rows, dtype=np.float64)
    raise ValueError(f'{data_txt_path}: T_world_origin 항목이 없습니다.')


def read_points_compact(path):
    """points_compact.bin (float32 [N,3]) 읽기."""
    raw = open(path, 'rb').read()
    arr = np.frombuffer(raw, dtype=np.float32)
    if arr.size % 3 != 0:
        raise ValueError(f'{path}: 점 개수가 3의 배수가 아닙니다(형식 불일치).')
    return arr.reshape(-1, 3).astype(np.float64)


def voxel_downsample(points, voxel):
    """voxel 격자당 1점만 남기는 다운샘플(numpy)."""
    if voxel <= 0 or len(points) == 0:
        return points
    keys = np.floor(points / voxel).astype(np.int64)
    keys -= keys.min(axis=0)
    dims = keys.max(axis=0) + 1
    flat = (keys[:, 0] * dims[1] + keys[:, 1]) * dims[2] + keys[:, 2]
    _, idx = np.unique(flat, return_index=True)
    return points[idx]


def write_pcd_binary_xyz(path, points):
    """XYZ float32 binary PCD 저장 (pcl::PointXYZ 호환)."""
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


def find_submap_dirs(dump_dir):
    """숫자 이름(000000 ...) 서브맵 폴더를 정렬해 반환."""
    subs = []
    for name in os.listdir(dump_dir):
        p = os.path.join(dump_dir, name)
        if os.path.isdir(p) and name.isdigit() and \
                os.path.exists(os.path.join(p, 'points_compact.bin')):
            subs.append((int(name), p))
    subs.sort()
    return [p for _, p in subs]


def main():
    ap = argparse.ArgumentParser(
        description='GLIM dump dir -> merged downsampled XYZ PCD (headless)')
    ap.add_argument('dump_dir', help='GLIM 덤프 디렉토리 (예: ~/glim_dump)')
    ap.add_argument('output', help='출력 PCD 경로 (예: scans.pcd)')
    ap.add_argument('--voxel', type=float, default=0.05,
                    help='voxel 다운샘플 크기(m). 0이면 비활성 (기본 0.05)')
    args = ap.parse_args()

    dump_dir = os.path.expanduser(args.dump_dir)
    if not os.path.isdir(dump_dir):
        print(f'ERROR: 덤프 디렉토리가 없습니다: {dump_dir}')
        sys.exit(1)

    submaps = find_submap_dirs(dump_dir)
    if not submaps:
        print(f'ERROR: 서브맵 폴더(000000 등)를 찾을 수 없습니다: {dump_dir}')
        sys.exit(1)
    print(f'서브맵 {len(submaps)}개 발견')

    clouds = []
    total_raw = 0
    for sub in submaps:
        T = parse_T_world_origin(os.path.join(sub, 'data.txt'))
        pts = read_points_compact(os.path.join(sub, 'points_compact.bin'))
        total_raw += len(pts)
        # 월드 변환: p_world = R @ p_local + t
        pts_w = pts @ T[:3, :3].T + T[:3, 3]
        clouds.append(pts_w)
        print(f'  {os.path.basename(sub)}: {len(pts):,} pts')

    points = np.vstack(clouds)
    print(f'누적 점: {total_raw:,}')

    if args.voxel > 0:
        points = voxel_downsample(points, args.voxel)
        print(f'voxel({args.voxel}m) 후: {len(points):,}')

    write_pcd_binary_xyz(args.output, points)
    size_mb = os.path.getsize(args.output) / (1024 * 1024)
    print(f'저장: {args.output} ({size_mb:.1f} MB)')
    print('다음: python3 src/hero/scripts/pcd_to_2dmap.py '
          f'{args.output} $(dirname {args.output})')


if __name__ == '__main__':
    main()
