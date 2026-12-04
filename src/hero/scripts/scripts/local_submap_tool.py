#!/usr/bin/env python3
"""Create and compare local PCD submaps around precision goal points."""

from __future__ import annotations

import argparse
import math
import os
import sys
from typing import Tuple

import numpy as np


def read_pcd_xyz(filepath: str) -> Tuple[list[str], np.ndarray]:
    with open(filepath, "rb") as f:
        header = []
        while True:
            line = f.readline()
            if not line:
                raise ValueError("PCD header is incomplete")
            text = line.decode("ascii", errors="ignore").strip()
            header.append(text)
            if text.startswith("DATA"):
                break
        fields = []
        sizes = []
        counts = []
        points = 0
        data_format = "ascii"
        for line in header:
            parts = line.split()
            if not parts:
                continue
            if parts[0] == "FIELDS":
                fields = parts[1:]
            elif parts[0] == "SIZE":
                sizes = [int(x) for x in parts[1:]]
            elif parts[0] == "COUNT":
                counts = [int(x) for x in parts[1:]]
            elif parts[0] == "POINTS":
                points = int(parts[1])
            elif parts[0] == "DATA":
                data_format = parts[1].lower()
        x_idx = fields.index("x") if "x" in fields else 0
        y_idx = fields.index("y") if "y" in fields else 1
        z_idx = fields.index("z") if "z" in fields else 2
        if data_format == "ascii":
            rows = []
            for _ in range(points):
                line = f.readline().decode("ascii", errors="ignore").strip()
                if not line:
                    continue
                vals = line.split()
                rows.append([float(vals[x_idx]), float(vals[y_idx]), float(vals[z_idx])])
            return header, np.array(rows, dtype=np.float64)
        point_size = sum(size * count for size, count in zip(sizes, counts))
        raw = f.read(points * point_size)
        data = np.frombuffer(raw, dtype=np.float32).reshape(-1, point_size // 4)
        return header, np.column_stack([data[:, x_idx], data[:, y_idx], data[:, z_idx]]).astype(np.float64)


def write_ascii_pcd(path: str, points: np.ndarray) -> None:
    with open(path, "w") as f:
        f.write("# .PCD v0.7 - Point Cloud Data file format\n")
        f.write("VERSION 0.7\n")
        f.write("FIELDS x y z\n")
        f.write("SIZE 4 4 4\n")
        f.write("TYPE F F F\n")
        f.write("COUNT 1 1 1\n")
        f.write(f"WIDTH {len(points)}\n")
        f.write("HEIGHT 1\n")
        f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
        f.write(f"POINTS {len(points)}\n")
        f.write("DATA ascii\n")
        for x, y, z in points:
            f.write(f"{x:.6f} {y:.6f} {z:.6f}\n")


def crop(args: argparse.Namespace) -> int:
    _header, points = read_pcd_xyz(args.input_pcd)
    dx = points[:, 0] - args.center_x
    dy = points[:, 1] - args.center_y
    mask = (
        (np.abs(dx) <= args.size_x * 0.5)
        & (np.abs(dy) <= args.size_y * 0.5)
        & (points[:, 2] >= args.min_z)
        & (points[:, 2] <= args.max_z)
    )
    sub = points[mask]
    if args.center_output:
        sub = sub.copy()
        sub[:, 0] -= args.center_x
        sub[:, 1] -= args.center_y
    os.makedirs(os.path.dirname(os.path.abspath(args.output_pcd)), exist_ok=True)
    write_ascii_pcd(args.output_pcd, sub)
    print(f"입력 points={len(points)} submap points={len(sub)} 저장={args.output_pcd}")
    return 0


def describe(args: argparse.Namespace) -> int:
    _header, points = read_pcd_xyz(args.input_pcd)
    if len(points) == 0:
        print("points=0")
        return 0
    print(f"points={len(points)}")
    print(
        "bbox="
        f"x[{points[:, 0].min():.3f},{points[:, 0].max():.3f}] "
        f"y[{points[:, 1].min():.3f},{points[:, 1].max():.3f}] "
        f"z[{points[:, 2].min():.3f},{points[:, 2].max():.3f}]"
    )
    return 0


def compare_centroid(args: argparse.Namespace) -> int:
    _h1, ref = read_pcd_xyz(args.reference_pcd)
    _h2, scan = read_pcd_xyz(args.scan_pcd)
    if len(ref) == 0 or len(scan) == 0:
        print("비교할 points가 부족합니다.", file=sys.stderr)
        return 2
    ref_centroid = ref.mean(axis=0)
    scan_centroid = scan.mean(axis=0)
    delta = ref_centroid - scan_centroid
    print(
        f"centroid correction ref-scan: x={delta[0]:+.4f} "
        f"y={delta[1]:+.4f} z={delta[2]:+.4f} xy={math.hypot(delta[0], delta[1]):.4f}"
    )
    print("주의: centroid 비교는 ICP/GICP/NDT 전 sanity check 용도입니다.")
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="도착점 주변 local PCD submap 생성/비교 도구")
    sub = p.add_subparsers(dest="cmd", required=True)

    crop_p = sub.add_parser("crop", help="PCD에서 goal 주변 local submap 추출")
    crop_p.add_argument("input_pcd")
    crop_p.add_argument("output_pcd")
    crop_p.add_argument("--center-x", type=float, required=True)
    crop_p.add_argument("--center-y", type=float, required=True)
    crop_p.add_argument("--size-x", type=float, default=3.0)
    crop_p.add_argument("--size-y", type=float, default=3.0)
    crop_p.add_argument("--min-z", type=float, default=-0.2)
    crop_p.add_argument("--max-z", type=float, default=1.2)
    crop_p.add_argument("--center-output", action="store_true")

    desc_p = sub.add_parser("describe", help="PCD point count/bbox 출력")
    desc_p.add_argument("input_pcd")

    cmp_p = sub.add_parser("compare-centroid", help="두 PCD centroid 차이 출력")
    cmp_p.add_argument("reference_pcd")
    cmp_p.add_argument("scan_pcd")
    return p


def main() -> int:
    args = build_arg_parser().parse_args()
    if args.cmd == "crop":
        return crop(args)
    if args.cmd == "describe":
        return describe(args)
    if args.cmd == "compare-centroid":
        return compare_centroid(args)
    raise AssertionError(args.cmd)


if __name__ == "__main__":
    raise SystemExit(main())
