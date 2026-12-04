#!/usr/bin/env python3
"""
PCD 3D point cloud -> 2D Occupancy Grid (PGM + YAML) 변환 스크립트.

사용법:
  python3 pcd_to_2dmap.py <input.pcd> [output_dir] [--resolution 0.05]
                          [--min_z 0.1] [--max_z 1.5] [--margin 1.0]

FAST-LIO2로 생성된 PCD 맵을 Nav2 map_server가 읽을 수 있는
occupancy grid (PGM + YAML)로 변환합니다.
"""

import argparse
import struct
import os
import sys
import numpy as np
import cv2
import yaml


def read_pcd(filepath):
    """PCD 파일을 파싱하여 Nx3 numpy 배열 반환 (ASCII/binary 지원)."""
    with open(filepath, 'rb') as f:
        header_lines = []
        while True:
            line = f.readline()
            header_lines.append(line.decode('ascii', errors='ignore').strip())
            if header_lines[-1].startswith('DATA'):
                break

        fields = []
        sizes = []
        types = []
        counts = []
        num_points = 0
        data_format = 'ascii'

        for line in header_lines:
            parts = line.split()
            if not parts:
                continue
            key = parts[0]
            if key == 'FIELDS':
                fields = parts[1:]
            elif key == 'SIZE':
                sizes = [int(x) for x in parts[1:]]
            elif key == 'TYPE':
                types = parts[1:]
            elif key == 'COUNT':
                counts = [int(x) for x in parts[1:]]
            elif key == 'POINTS':
                num_points = int(parts[1])
            elif key == 'DATA':
                data_format = parts[1].lower()

        x_idx = fields.index('x') if 'x' in fields else 0
        y_idx = fields.index('y') if 'y' in fields else 1
        z_idx = fields.index('z') if 'z' in fields else 2

        if data_format == 'ascii':
            points = []
            for _ in range(num_points):
                line = f.readline().decode('ascii', errors='ignore').strip()
                if not line:
                    continue
                vals = line.split()
                points.append([float(vals[x_idx]), float(vals[y_idx]), float(vals[z_idx])])
            return np.array(points, dtype=np.float64)
        else:
            point_size = sum(s * c for s, c in zip(sizes, counts))
            raw = f.read(num_points * point_size)
            data = np.frombuffer(raw, dtype=np.float32).reshape(-1, point_size // 4)
            return np.column_stack([data[:, x_idx], data[:, y_idx], data[:, z_idx]]).astype(np.float64)


def pcd_to_occupancy_grid(pcd_path, output_dir, resolution=0.05,
                          min_z=0.1, max_z=1.5, margin=1.0):
    """PCD -> occupancy grid PGM + YAML."""
    print(f"Loading PCD: {pcd_path}")
    points = read_pcd(pcd_path)
    print(f"  Total points: {len(points)}")

    mask = (points[:, 2] >= min_z) & (points[:, 2] <= max_z)
    filtered = points[mask]
    print(f"  Points in z=[{min_z}, {max_z}]: {len(filtered)}")

    if len(filtered) == 0:
        print("ERROR: No points in the specified z range.")
        sys.exit(1)

    # 원점을 해상도 배수에 맞춰, 맵 범위가 바뀌어도 같은 벽이 같은 칸에 찍히게 한다
    x_min = np.floor((filtered[:, 0].min() - margin) / resolution) * resolution
    y_min = np.floor((filtered[:, 1].min() - margin) / resolution) * resolution
    x_max, y_max = filtered[:, 0].max() + margin, filtered[:, 1].max() + margin

    width = int(np.ceil((x_max - x_min) / resolution))
    height = int(np.ceil((y_max - y_min) / resolution))
    print(f"  Map size: {width} x {height} pixels (resolution={resolution}m)")

    grid = np.full((height, width), 205, dtype=np.uint8)

    ix = ((filtered[:, 0] - x_min) / resolution).astype(np.int32)
    iy = ((filtered[:, 1] - y_min) / resolution).astype(np.int32)
    ix = np.clip(ix, 0, width - 1)
    iy = np.clip(iy, 0, height - 1)
    grid[iy, ix] = 0

    kernel = np.ones((3, 3), np.uint8)
    occupied = (grid == 0).astype(np.uint8)
    occupied_dilated = cv2.dilate(occupied, kernel, iterations=1)
    grid[occupied_dilated == 1] = 0

    free_kernel = np.ones((7, 7), np.uint8)
    occupied_zone = cv2.dilate(occupied_dilated, free_kernel, iterations=3)
    free_mask = (occupied_zone == 0) & (grid == 205)

    try:
        from scipy import ndimage
        labeled, num_features = ndimage.label(free_mask)
        for i in range(1, num_features + 1):
            region = labeled == i
            if region.sum() > 100:
                grid[region] = 254
    except ImportError:
        grid[free_mask] = 254

    grid = np.flipud(grid)

    os.makedirs(output_dir, exist_ok=True)
    pgm_name = 'my_map.pgm'
    yaml_name = 'my_map.yaml'
    pgm_path = os.path.join(output_dir, pgm_name)
    yaml_path = os.path.join(output_dir, yaml_name)

    cv2.imwrite(pgm_path, grid)
    print(f"  Saved PGM: {pgm_path}")

    map_yaml = {
        'image': pgm_name,
        'mode': 'trinary',
        'resolution': resolution,
        'origin': [float(x_min), float(y_min), 0.0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.25,
    }
    with open(yaml_path, 'w') as f:
        yaml.dump(map_yaml, f, default_flow_style=False)
    print(f"  Saved YAML: {yaml_path}")
    print("Done.")


def main():
    parser = argparse.ArgumentParser(description='PCD to 2D Occupancy Grid')
    parser.add_argument('input_pcd', help='Input PCD file path')
    parser.add_argument('output_dir', nargs='?',
                        default=os.path.abspath(os.path.join(
                            os.path.dirname(__file__), '..', 'maps', 'map'
                        )),
                        help='Output directory (default: hero/maps/map)')
    parser.add_argument('--resolution', type=float, default=0.05,
                        help='Grid resolution in meters (default: 0.05)')
    parser.add_argument('--min_z', type=float, default=0.1,
                        help='Minimum z height filter (default: 0.1)')
    parser.add_argument('--max_z', type=float, default=1.5,
                        help='Maximum z height filter (default: 1.5)')
    parser.add_argument('--margin', type=float, default=1.0,
                        help='Map margin in meters (default: 1.0)')
    args = parser.parse_args()

    pcd_to_occupancy_grid(args.input_pcd, args.output_dir,
                          args.resolution, args.min_z, args.max_z, args.margin)


if __name__ == '__main__':
    main()
