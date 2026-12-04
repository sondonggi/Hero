#!/usr/bin/env python3
"""GLIM 맵 산출물(PLY/PCD) -> 다운샘플된 XYZ PCD 변환.

GLIM으로 매핑한 뒤, 뷰어(또는 offline_viewer)에서 맵을 단일 포인트클라우드
파일(.ply 또는 .pcd)로 export 합니다. 이 스크립트는 그 파일을 voxel
다운샘플하여 NDT relocalization(pcd_relocalization_node)이 사용하는
scans.pcd 형식(XYZ binary PCD)으로 저장합니다.

FAST-LIO의 raw 누적 맵(98M점/3GB)과 달리, 여기서 voxel 다운샘플로
수백 MB 수준까지 줄여 Jetson에서의 로딩/매칭 부하를 낮춥니다.

사용법:
  python3 glim_to_pcd.py <input.ply|input.pcd> <output.pcd> [--voxel 0.05]

예:
  python3 src/hero/scripts/glim_to_pcd.py \
      ~/glim_dump/map.ply \
      src/hero/maps/map/scans.pcd \
      --voxel 0.05
"""

import argparse
import os
import struct
import sys

import numpy as np


def _read_ply(path):
    """PLY(ascii / binary_little_endian) 에서 Nx3 (x,y,z) 추출."""
    with open(path, 'rb') as f:
        if f.readline().strip() != b'ply':
            raise ValueError('PLY 헤더가 아닙니다.')
        fmt = None
        num_vertices = 0
        properties = []  # (name, np_dtype, byte_size)
        in_vertex = False
        type_map = {
            'char': ('i1', 1), 'int8': ('i1', 1),
            'uchar': ('u1', 1), 'uint8': ('u1', 1),
            'short': ('i2', 2), 'int16': ('i2', 2),
            'ushort': ('u2', 2), 'uint16': ('u2', 2),
            'int': ('i4', 4), 'int32': ('i4', 4),
            'uint': ('u4', 4), 'uint32': ('u4', 4),
            'float': ('f4', 4), 'float32': ('f4', 4),
            'double': ('f8', 8), 'float64': ('f8', 8),
        }
        while True:
            line = f.readline().decode('ascii', errors='ignore').strip()
            if not line:
                continue
            parts = line.split()
            if parts[0] == 'format':
                fmt = parts[1]
            elif parts[0] == 'element':
                in_vertex = (parts[1] == 'vertex')
                if in_vertex:
                    num_vertices = int(parts[2])
            elif parts[0] == 'property' and in_vertex:
                if parts[1] == 'list':
                    properties.append((parts[-1], 'list', 0))
                else:
                    npd, sz = type_map[parts[1]]
                    properties.append((parts[2], npd, sz))
            elif parts[0] == 'end_header':
                break

        names = [p[0] for p in properties]
        if not all(c in names for c in ('x', 'y', 'z')):
            raise ValueError('PLY에 x,y,z 속성이 없습니다.')

        if fmt == 'ascii':
            data = np.loadtxt(f, max_rows=num_vertices)
            idx = [names.index('x'), names.index('y'), names.index('z')]
            return np.asarray(data[:, idx], dtype=np.float64)

        # binary_little_endian
        dtype = np.dtype([(p[0], '<' + p[1]) for p in properties])
        raw = f.read(num_vertices * dtype.itemsize)
        arr = np.frombuffer(raw, dtype=dtype, count=num_vertices)
        return np.column_stack(
            [arr['x'], arr['y'], arr['z']]).astype(np.float64)


def _read_pcd(path):
    """PCD(ascii / binary) 에서 Nx3 (x,y,z) 추출."""
    with open(path, 'rb') as f:
        header = []
        while True:
            line = f.readline()
            header.append(line.decode('ascii', errors='ignore').strip())
            if header[-1].startswith('DATA'):
                break
        fields, sizes, counts = [], [], []
        num_points, data_format = 0, 'ascii'
        for line in header:
            parts = line.split()
            if not parts:
                continue
            if parts[0] == 'FIELDS':
                fields = parts[1:]
            elif parts[0] == 'SIZE':
                sizes = [int(x) for x in parts[1:]]
            elif parts[0] == 'COUNT':
                counts = [int(x) for x in parts[1:]]
            elif parts[0] == 'POINTS':
                num_points = int(parts[1])
            elif parts[0] == 'DATA':
                data_format = parts[1].lower()
        if not counts:
            counts = [1] * len(fields)
        xi, yi, zi = fields.index('x'), fields.index('y'), fields.index('z')
        if data_format == 'ascii':
            pts = []
            for _ in range(num_points):
                vals = f.readline().decode('ascii', errors='ignore').split()
                if not vals:
                    continue
                pts.append([float(vals[xi]), float(vals[yi]), float(vals[zi])])
            return np.array(pts, dtype=np.float64)
        point_size = sum(s * c for s, c in zip(sizes, counts))
        raw = f.read(num_points * point_size)
        data = np.frombuffer(raw, dtype=np.float32).reshape(-1, point_size // 4)
        return np.column_stack(
            [data[:, xi], data[:, yi], data[:, zi]]).astype(np.float64)


def load_points(path):
    ext = os.path.splitext(path)[1].lower()
    # open3d 가 있으면 우선 사용(포맷 견고).
    try:
        import open3d as o3d
        pc = o3d.io.read_point_cloud(path)
        pts = np.asarray(pc.points, dtype=np.float64)
        if len(pts):
            return pts
    except Exception:
        pass
    if ext == '.ply':
        return _read_ply(path)
    if ext == '.pcd':
        return _read_pcd(path)
    raise ValueError(f'지원하지 않는 입력 형식: {ext} (.ply / .pcd)')


def voxel_downsample(points, voxel):
    """voxel 격자당 1점만 남기는 다운샘플(numpy)."""
    if voxel <= 0:
        return points
    keys = np.floor(points / voxel).astype(np.int64)
    # 3D 정수 키를 1D 해시로 (오버플로 방지를 위해 원점 이동)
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


def main():
    ap = argparse.ArgumentParser(description='GLIM map -> downsampled XYZ PCD')
    ap.add_argument('input', help='GLIM 맵 export 파일 (.ply / .pcd)')
    ap.add_argument('output', help='출력 PCD 경로 (예: scans.pcd)')
    ap.add_argument('--voxel', type=float, default=0.05,
                    help='voxel 다운샘플 크기(m). 0이면 비활성 (기본 0.05)')
    args = ap.parse_args()

    print(f'Loading: {args.input}')
    pts = load_points(args.input)
    print(f'  Loaded points: {len(pts):,}')
    if len(pts) == 0:
        print('ERROR: 포인트가 없습니다.')
        sys.exit(1)

    if args.voxel > 0:
        pts = voxel_downsample(pts, args.voxel)
        print(f'  After voxel({args.voxel}m): {len(pts):,}')

    write_pcd_binary_xyz(args.output, pts)
    size_mb = os.path.getsize(args.output) / (1024 * 1024)
    print(f'Saved: {args.output} ({size_mb:.1f} MB)')
    print('다음: python3 src/hero/scripts/pcd_to_2dmap.py '
          f'{args.output} $(dirname {args.output})')


if __name__ == '__main__':
    main()
