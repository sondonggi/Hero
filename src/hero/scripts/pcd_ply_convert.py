#!/usr/bin/env python3
"""PCD(x y z, binary) <-> PLY 변환. CloudCompare(apt판)는 PCD를 못 읽어서 PLY로 편집한다.

사용:
  pcd_ply_convert.py scans.pcd scans.ply                      # 그대로 변환
  pcd_ply_convert.py scans.pcd body.ply --voxel 0.1 --zmin -0.2 --zmax 2.2   # 편집용(가볍게)
  pcd_ply_convert.py body_edited.ply ceiling.ply scans.pcd    # 여러 입력을 합쳐 저장
"""
import argparse
import sys

import numpy as np

PLY_TYPES = {
    'char': 'i1', 'int8': 'i1', 'uchar': 'u1', 'uint8': 'u1',
    'short': 'i2', 'int16': 'i2', 'ushort': 'u2', 'uint16': 'u2',
    'int': 'i4', 'int32': 'i4', 'uint': 'u4', 'uint32': 'u4',
    'float': 'f4', 'float32': 'f4', 'double': 'f8', 'float64': 'f8',
}


def read_pcd(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline().decode('ascii', 'replace').strip()
            if not line or line.startswith('#'):
                continue
            key, _, value = line.partition(' ')
            header[key] = value.split()
            if key == 'DATA':
                break
        fields = header['FIELDS']
        sizes = [int(s) for s in header['SIZE']]
        types = header['TYPE']
        counts = [int(c) for c in header.get('COUNT', ['1'] * len(fields))]
        n = int(header['POINTS'][0])
        kind = {'F': 'f', 'I': 'i', 'U': 'u'}
        dtype = np.dtype([(name, f'<{kind[t]}{s}', (c,) if c > 1 else ())
                          for name, s, t, c in zip(fields, sizes, types, counts)])
        if header['DATA'][0] == 'binary':
            data = np.frombuffer(f.read(n * dtype.itemsize), dtype=dtype, count=n)
        elif header['DATA'][0] == 'ascii':
            data = np.loadtxt(f, dtype=dtype, max_rows=n)
        else:
            sys.exit(f'지원하지 않는 PCD DATA 형식: {header["DATA"][0]}')
    return np.stack([data['x'], data['y'], data['z']], axis=1).astype(np.float32)


def read_ply(path):
    with open(path, 'rb') as f:
        if f.readline().strip() != b'ply':
            sys.exit('PLY 파일이 아닙니다')
        fmt, n, props, in_vertex = None, 0, [], False
        while True:
            line = f.readline().decode('ascii', 'replace').strip()
            parts = line.split()
            if parts[0] == 'format':
                fmt = parts[1]
            elif parts[0] == 'element':
                in_vertex = parts[1] == 'vertex'
                if in_vertex:
                    n = int(parts[2])
            elif parts[0] == 'property' and in_vertex:
                if parts[1] == 'list':
                    sys.exit('vertex에 list 속성이 있어 읽을 수 없습니다')
                props.append((parts[2], PLY_TYPES[parts[1]]))
            elif parts[0] == 'end_header':
                break
        if fmt == 'ascii':
            data = np.loadtxt(f, max_rows=n)
            names = [p[0] for p in props]
            cols = [names.index(c) for c in ('x', 'y', 'z')]
            return data[:, cols].astype(np.float32)
        endian = '<' if fmt == 'binary_little_endian' else '>'
        dtype = np.dtype([(name, endian + t) for name, t in props])
        data = np.frombuffer(f.read(n * dtype.itemsize), dtype=dtype, count=n)
    return np.stack([data['x'], data['y'], data['z']], axis=1).astype(np.float32)


def write_pcd(path, pts):
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\n'
        'SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
        f'WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {len(pts)}\nDATA binary\n')
    with open(path, 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(np.ascontiguousarray(pts, dtype='<f4').tobytes())


def height_colors(z):
    """높이를 파랑(낮음) -> 초록 -> 빨강(높음) 색으로. 양끝 1%는 잘라 대비를 높인다."""
    lo, hi = np.percentile(z, [1, 99])
    t = np.clip((z - lo) / max(hi - lo, 1e-6), 0.0, 1.0)
    r = np.clip(1.5 - np.abs(4.0 * t - 3.0), 0.0, 1.0)
    g = np.clip(1.5 - np.abs(4.0 * t - 2.0), 0.0, 1.0)
    b = np.clip(1.5 - np.abs(4.0 * t - 1.0), 0.0, 1.0)
    return (np.stack([r, g, b], axis=1) * 255).astype(np.uint8)


def write_ply(path, pts):
    dtype = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                      ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    data = np.empty(len(pts), dtype=dtype)
    data['x'], data['y'], data['z'] = pts[:, 0], pts[:, 1], pts[:, 2]
    rgb = height_colors(pts[:, 2])
    data['red'], data['green'], data['blue'] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    header = (
        f'ply\nformat binary_little_endian 1.0\nelement vertex {len(pts)}\n'
        'property float x\nproperty float y\nproperty float z\n'
        'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    with open(path, 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(data.tobytes())


def voxel_downsample(pts, leaf):
    keys = np.floor(pts / leaf).astype(np.int64)
    keys -= keys.min(axis=0)
    span = keys.max(axis=0) + 1
    flat = (keys[:, 0] * span[1] + keys[:, 1]) * span[2] + keys[:, 2]
    _, inverse, counts = np.unique(flat, return_inverse=True, return_counts=True)
    sums = np.zeros((len(counts), 3))
    np.add.at(sums, inverse, pts)
    return (sums / counts[:, None]).astype(np.float32)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('inputs', nargs='+', help='입력 PCD/PLY (여러 개면 합친다)')
    ap.add_argument('output', help='출력 PCD/PLY')
    ap.add_argument('--zmin', type=float, help='이 높이(m) 미만 점 제거')
    ap.add_argument('--zmax', type=float, help='이 높이(m) 초과 점 제거')
    ap.add_argument('--voxel', type=float, help='voxel 다운샘플 크기(m)')
    args = ap.parse_args()

    clouds = [read_pcd(p) if p.lower().endswith('.pcd') else read_ply(p) for p in args.inputs]
    pts = np.vstack(clouds)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if args.zmin is not None:
        pts = pts[pts[:, 2] >= args.zmin]
    if args.zmax is not None:
        pts = pts[pts[:, 2] <= args.zmax]
    if args.voxel:
        pts = voxel_downsample(pts, args.voxel)
    if not len(pts):
        sys.exit('남은 점이 없습니다')
    if args.output.lower().endswith('.pcd'):
        write_pcd(args.output, pts)
    else:
        write_ply(args.output, pts)
    print(f'{" + ".join(args.inputs)} -> {args.output}: {len(pts):,} 점, '
          f'x[{pts[:, 0].min():.1f},{pts[:, 0].max():.1f}] '
          f'y[{pts[:, 1].min():.1f},{pts[:, 1].max():.1f}] '
          f'z[{pts[:, 2].min():.1f},{pts[:, 2].max():.1f}]')


if __name__ == '__main__':
    main()
