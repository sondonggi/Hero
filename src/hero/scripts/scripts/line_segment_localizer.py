#!/usr/bin/env python3
"""Prototype markerless localization from long 2D line segments."""

from __future__ import annotations

import argparse
import csv
import json
import math
import random
import sys
import time
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import LaserScan


Point2 = Tuple[float, float]


@dataclass
class Segment:
    x1: float
    y1: float
    x2: float
    y2: float
    inliers: int
    rms: float

    @property
    def length(self) -> float:
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)

    @property
    def theta(self) -> float:
        return math.atan2(self.y2 - self.y1, self.x2 - self.x1)

    @property
    def midpoint(self) -> Point2:
        return (0.5 * (self.x1 + self.x2), 0.5 * (self.y1 + self.y2))


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def line_distance(point: Point2, a: float, b: float, c: float) -> float:
    return abs(a * point[0] + b * point[1] + c)


def fit_line(points: Sequence[Point2]) -> Optional[Tuple[float, float, float]]:
    if len(points) < 2:
        return None
    mx = sum(p[0] for p in points) / len(points)
    my = sum(p[1] for p in points) / len(points)
    sxx = sum((p[0] - mx) ** 2 for p in points)
    syy = sum((p[1] - my) ** 2 for p in points)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in points)
    theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    dx = math.cos(theta)
    dy = math.sin(theta)
    a = -dy
    b = dx
    c = -(a * mx + b * my)
    norm = math.hypot(a, b)
    if norm <= 1e-9:
        return None
    return a / norm, b / norm, c / norm


def segment_from_inliers(points: Sequence[Point2], line: Tuple[float, float, float]) -> Segment:
    a, b, c = line
    dx = b
    dy = -a
    origin = (-a * c, -b * c)
    coords = [((p[0] - origin[0]) * dx + (p[1] - origin[1]) * dy, p) for p in points]
    coords.sort(key=lambda item: item[0])
    t1, _ = coords[0]
    t2, _ = coords[-1]
    x1 = origin[0] + t1 * dx
    y1 = origin[1] + t1 * dy
    x2 = origin[0] + t2 * dx
    y2 = origin[1] + t2 * dy
    rms = math.sqrt(sum(line_distance(p, a, b, c) ** 2 for p in points) / len(points))
    return Segment(x1, y1, x2, y2, len(points), rms)


def extract_segments(
    points: List[Point2],
    *,
    min_length: float,
    distance_threshold: float,
    min_inliers: int,
    max_iterations: int,
    max_segments: int,
) -> List[Segment]:
    remaining = points[:]
    segments: List[Segment] = []
    rng = random.Random(7)
    while len(remaining) >= min_inliers and len(segments) < max_segments:
        best_line = None
        best_inliers: List[Point2] = []
        for _ in range(max_iterations):
            p1, p2 = rng.sample(remaining, 2)
            dx = p2[0] - p1[0]
            dy = p2[1] - p1[1]
            norm = math.hypot(dx, dy)
            if norm < 1e-6:
                continue
            a = -dy / norm
            b = dx / norm
            c = -(a * p1[0] + b * p1[1])
            inliers = [p for p in remaining if line_distance(p, a, b, c) <= distance_threshold]
            if len(inliers) > len(best_inliers):
                best_line = (a, b, c)
                best_inliers = inliers
        if best_line is None or len(best_inliers) < min_inliers:
            break
        refined = fit_line(best_inliers)
        if refined is None:
            break
        segment = segment_from_inliers(best_inliers, refined)
        if segment.length >= min_length:
            segments.append(segment)
        inlier_ids = {id(p) for p in best_inliers}
        remaining = [p for p in remaining if id(p) not in inlier_ids]
    segments.sort(key=lambda seg: (seg.length, seg.inliers), reverse=True)
    return segments


def scan_to_points(msg: LaserScan, range_min: float, range_max: float) -> List[Point2]:
    points: List[Point2] = []
    angle = msg.angle_min
    for r in msg.ranges:
        if math.isfinite(r) and max(msg.range_min, range_min) <= r <= min(msg.range_max, range_max):
            points.append((r * math.cos(angle), r * math.sin(angle)))
        angle += msg.angle_increment
    return points


def load_map_segments(path: str) -> List[Segment]:
    with open(path) as f:
        data = json.load(f)
    out = []
    for item in data.get("segments", data if isinstance(data, list) else []):
        out.append(
            Segment(
                float(item["x1"]),
                float(item["y1"]),
                float(item["x2"]),
                float(item["y2"]),
                int(item.get("inliers", 0)),
                float(item.get("rms", 0.0)),
            )
        )
    return out


def save_segments(path: str, segments: Sequence[Segment]) -> None:
    payload = {
        "segments": [
            {
                "x1": seg.x1,
                "y1": seg.y1,
                "x2": seg.x2,
                "y2": seg.y2,
                "length": seg.length,
                "theta": seg.theta,
                "inliers": seg.inliers,
                "rms": seg.rms,
            }
            for seg in segments
        ]
    }
    with open(path, "w") as f:
        json.dump(payload, f, indent=2)


def estimate_transform(map_segments: Sequence[Segment], scan_segments: Sequence[Segment]) -> Optional[Tuple[float, float, float, float]]:
    best = None
    for ms in map_segments:
        for ss in scan_segments:
            yaw = normalize_angle(ms.theta - ss.theta)
            if abs(yaw) > math.pi / 2.0:
                yaw = normalize_angle(yaw + math.pi)
            sx, sy = ss.midpoint
            mx, my = ms.midpoint
            cs = math.cos(yaw)
            sn = math.sin(yaw)
            tx = mx - (cs * sx - sn * sy)
            ty = my - (sn * sx + cs * sy)
            length_score = abs(ms.length - ss.length)
            yaw_score = abs(normalize_angle(ms.theta - (ss.theta + yaw)))
            score = length_score + 0.5 * yaw_score + ss.rms + ms.rms
            candidate = (score, tx, ty, yaw)
            if best is None or candidate[0] < best[0]:
                best = candidate
    if best is None:
        return None
    score, tx, ty, yaw = best
    confidence = 1.0 / (1.0 + score)
    return tx, ty, yaw, confidence


class LineSegmentNode(Node):
    def __init__(self, topic: str) -> None:
        super().__init__("line_segment_localizer")
        self.latest_scan: Optional[LaserScan] = None
        self.create_subscription(LaserScan, topic, self._scan_cb, 10)

    def _scan_cb(self, msg: LaserScan) -> None:
        self.latest_scan = msg


def run(args: argparse.Namespace) -> int:
    rclpy.init()
    node = LineSegmentNode(args.scan_topic)
    try:
        deadline = time.monotonic() + args.wait
        while node.latest_scan is None and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.latest_scan is None:
            print("LaserScan을 수신하지 못했습니다.", file=sys.stderr)
            return 2
        points = scan_to_points(node.latest_scan, args.range_min, args.range_max)
        segments = extract_segments(
            points,
            min_length=args.min_length,
            distance_threshold=args.distance_threshold,
            min_inliers=args.min_inliers,
            max_iterations=args.max_iterations,
            max_segments=args.max_segments,
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if args.output_segments:
        save_segments(args.output_segments, segments)
        print(f"선분 저장: {args.output_segments}")

    if args.output_csv:
        with open(args.output_csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["x1", "y1", "x2", "y2", "length", "theta_rad", "inliers", "rms"])
            for seg in segments:
                w.writerow([seg.x1, seg.y1, seg.x2, seg.y2, seg.length, seg.theta, seg.inliers, seg.rms])
        print(f"CSV 저장: {args.output_csv}")

    print(f"추출 선분: {len(segments)}개")
    for idx, seg in enumerate(segments, 1):
        print(
            f"{idx}: length={seg.length:.3f}m theta={math.degrees(seg.theta):.1f}deg "
            f"inliers={seg.inliers} rms={seg.rms:.4f}"
        )

    if args.map_segments:
        map_segments = load_map_segments(args.map_segments)
        result = estimate_transform(map_segments, segments)
        if result is None:
            print("line map matching 실패")
            return 1
        tx, ty, yaw, confidence = result
        print(
            f"estimated map<-scan correction: x={tx:+.4f} y={ty:+.4f} "
            f"yaw={math.degrees(yaw):+.3f}deg confidence={confidence:.3f}"
        )
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="긴 벽/선분 기반 markerless localization 프로토타입")
    p.add_argument("--scan-topic", default="/scan")
    p.add_argument("--wait", type=float, default=5.0)
    p.add_argument("--range-min", type=float, default=0.2)
    p.add_argument("--range-max", type=float, default=8.0)
    p.add_argument("--min-length", type=float, default=1.0)
    p.add_argument("--distance-threshold", type=float, default=0.03)
    p.add_argument("--min-inliers", type=int, default=20)
    p.add_argument("--max-iterations", type=int, default=200)
    p.add_argument("--max-segments", type=int, default=8)
    p.add_argument("--output-segments", default="", help="추출 선분 JSON 저장 경로")
    p.add_argument("--output-csv", default="", help="추출 선분 CSV 저장 경로")
    p.add_argument("--map-segments", default="", help="사전 저장한 local line map JSON")
    return p


def main() -> None:
    argv = remove_ros_args(args=sys.argv)
    args = build_arg_parser().parse_args(argv[1:])
    raise SystemExit(run(args))


if __name__ == "__main__":
    main()
