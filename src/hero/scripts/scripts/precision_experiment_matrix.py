#!/usr/bin/env python3
"""Generate reproducible command matrices for markerless precision tests."""

from __future__ import annotations

import argparse
import itertools
import shlex
import sys
from typing import Iterable, List


def parse_csv_floats(text: str) -> List[float]:
    return [float(part.strip()) for part in text.split(",") if part.strip()]


def fmt(value: float) -> str:
    return f"{value:g}"


def shell_join(parts: Iterable[str]) -> str:
    return " ".join(shlex.quote(part) for part in parts)


def nav2_command(args: argparse.Namespace, label: str, extra: List[str]) -> str:
    cmd = [
        "ros2",
        "run",
        "hero",
        "nav2_repeatability_test.py",
        "--",
        "-x",
        fmt(args.x),
        "-y",
        fmt(args.y),
        "-n",
        str(args.iterations),
        "--experiment-id",
        args.experiment_id,
        "--trial-label",
        label,
        "--settle",
        fmt(args.settle),
        "--settle-hz",
        fmt(args.settle_hz),
    ]
    if args.x2 is not None and args.y2 is not None:
        cmd.extend(["--x2", fmt(args.x2), "--y2", fmt(args.y2)])
    if args.theta_deg is not None:
        cmd.extend(["--theta-deg", fmt(args.theta_deg)])
    if args.use_precision_align:
        cmd.append("--use-precision-align")
        cmd.extend(["--align-disable-lateral-shim", "--align-control-mode", args.align_control_mode])
    cmd.extend(extra)
    return shell_join(cmd)


def launch_command(args: argparse.Namespace, extra: List[str]) -> str:
    cmd = ["ros2", "launch", "hero", "hrs_robot.launch.py"]
    cmd.extend(extra)
    return shell_join(cmd)


def write_commands(path: str, commands: List[str]) -> None:
    if not path:
        for command in commands:
            print(command)
        return
    with open(path, "w") as f:
        for command in commands:
            f.write(command)
            f.write("\n")
    print(f"명령 목록 저장: {path}")


def build_map_commands(args: argparse.Namespace) -> List[str]:
    commands = []
    for res in parse_csv_floats(args.map_resolutions):
        label = f"map{fmt(res)}_costmap{fmt(res)}"
        commands.append(
            nav2_command(
                args,
                label,
                [
                    "--map-resolution-m",
                    fmt(res),
                    "--costmap-resolution-m",
                    fmt(res),
                ],
            )
        )
    return commands


def build_ndt_commands(args: argparse.Namespace) -> List[str]:
    commands = []
    for ndt, voxel, scan_voxel, alpha, freq in itertools.product(
        parse_csv_floats(args.ndt_resolutions),
        parse_csv_floats(args.voxel_leaf_sizes),
        parse_csv_floats(args.scan_voxel_leaf_sizes),
        parse_csv_floats(args.ndt_smoothing_alphas),
        parse_csv_floats(args.match_frequencies),
    ):
        label = (
            f"ndt{fmt(ndt)}_voxel{fmt(voxel)}_scan{fmt(scan_voxel)}_"
            f"alpha{fmt(alpha)}_hz{fmt(freq)}"
        )
        if args.launch:
            commands.append(
                launch_command(
                    args,
                    [
                        f"ndt_resolution:={fmt(ndt)}",
                        f"voxel_leaf_size:={fmt(voxel)}",
                        f"scan_voxel_leaf_size:={fmt(scan_voxel)}",
                        f"ndt_smoothing_alpha:={fmt(alpha)}",
                        f"match_frequency:={fmt(freq)}",
                    ],
                )
            )
        commands.append(
            nav2_command(
                args,
                label,
                [
                    "--ndt-resolution-m",
                    fmt(ndt),
                    "--voxel-leaf-size-m",
                    fmt(voxel),
                    "--scan-voxel-leaf-size-m",
                    fmt(scan_voxel),
                    "--ndt-smoothing-alpha",
                    fmt(alpha),
                    "--match-frequency-hz",
                    fmt(freq),
                ],
            )
        )
    return commands


def build_extrinsic_commands(args: argparse.Namespace) -> List[str]:
    commands = []
    for x, y in itertools.product(parse_csv_floats(args.imu_to_base_xs), parse_csv_floats(args.imu_to_base_ys)):
        label = f"imu_x{fmt(x)}_y{fmt(y)}"
        commands.append(
            " ".join(
                [
                    shell_join(
                        [
                            "ros2",
                            "run",
                            "hero",
                            "tf_rotation_logger.py",
                            "--",
                            "--duration",
                            fmt(args.rotation_duration),
                            "--hz",
                            fmt(args.rotation_hz),
                            "--summary-output",
                            f"tf_rotation_{label}_summary.csv",
                            "-o",
                            f"tf_rotation_{label}.csv",
                        ]
                    ),
                    "# launch with",
                    f"imu_to_base_x:={fmt(x)}",
                    f"imu_to_base_y:={fmt(y)}",
                ]
            )
        )
        commands.append(
            nav2_command(
                args,
                label,
                ["--imu-to-base-x", fmt(x), "--imu-to-base-y", fmt(y)],
            )
        )
    return commands


def main() -> int:
    p = argparse.ArgumentParser(description="정밀 도착 실험 matrix 명령 생성")
    p.add_argument("--mode", choices=["map", "ndt", "extrinsic"], required=True)
    p.add_argument("--experiment-id", default="markerless_precision")
    p.add_argument("-x", type=float, required=True)
    p.add_argument("-y", type=float, required=True)
    p.add_argument("--x2", type=float, default=None)
    p.add_argument("--y2", type=float, default=None)
    p.add_argument("--theta-deg", type=float, default=None)
    p.add_argument("-n", "--iterations", type=int, default=10)
    p.add_argument("--settle", type=float, default=10.0)
    p.add_argument("--settle-hz", type=float, default=10.0)
    p.add_argument("--use-precision-align", action="store_true")
    p.add_argument("--align-control-mode", default="coupled")
    p.add_argument("--output", default="")
    p.add_argument("--map-resolutions", default="0.05,0.02,0.01")
    p.add_argument("--ndt-resolutions", default="0.8,0.5")
    p.add_argument("--voxel-leaf-sizes", default="0.2,0.15")
    p.add_argument("--scan-voxel-leaf-sizes", default="0.3,0.2")
    p.add_argument("--ndt-smoothing-alphas", default="0.1,0.2")
    p.add_argument("--match-frequencies", default="1.0,2.0")
    p.add_argument("--launch", action="store_true", help="NDT mode에서 launch 명령도 함께 출력")
    p.add_argument("--imu-to-base-xs", default="-0.22,-0.20,-0.18,-0.16")
    p.add_argument("--imu-to-base-ys", default="-0.03,0.0,0.03")
    p.add_argument("--rotation-duration", type=float, default=45.0)
    p.add_argument("--rotation-hz", type=float, default=20.0)
    args = p.parse_args()

    if (args.x2 is None) ^ (args.y2 is None):
        print("--x2 와 --y2 는 둘 다 지정하거나 둘 다 생략해야 합니다.", file=sys.stderr)
        return 2

    if args.mode == "map":
        commands = build_map_commands(args)
    elif args.mode == "ndt":
        commands = build_ndt_commands(args)
    else:
        commands = build_extrinsic_commands(args)
    write_commands(args.output, commands)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
