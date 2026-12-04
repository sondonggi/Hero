#!/usr/bin/env python3
"""
Nav2 NavigateToPose를 이용한 반복 정밀도(도착 위치 산포) 테스트.

사용 전: Nav2가 기동되어 있고 map -> base_link TF가 유효해야 합니다.

예:
  ros2 run hero nav2_repeatability_test.py -- -x 1.0 -y 2.0 -n 20
  (기본: 목표 도착 후 10초 대기 뒤 위치 기록. 바꾸려면 --settle 초)

  ros2 run hero nav2_repeatability_test.py -- -x 1.0 -y 2.0 --theta-deg 90 -n 10 \\
      --rest-x 0 --rest-y 0 --settle 5.0 -o /tmp/repeat.csv

  두 점 번갈아 가기 (홀수 회차: -x/-y, 짝수 회차: --x2/--y2), 예: (0,0) <-> (0,-4):
  ros2 run hero nav2_repeatability_test.py -- -x 0 -y 0 --x2 0 --y2 -4.0 --theta-deg 0 -n 20
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple, Dict, Any

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.action.client import GoalStatus
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from precision_align import (
    PrecisionAlignConfig,
    normalize_angle,
    precision_align,
    quat_from_yaw,
    yaw_from_quaternion,
)


@dataclass
class TrialRecord:
    iteration: int
    experiment_id: str
    trial_label: str
    map_resolution_m: float
    costmap_resolution_m: float
    ndt_resolution_m: float
    voxel_leaf_size_m: float
    scan_voxel_leaf_size_m: float
    match_frequency_hz: float
    ndt_smoothing_alpha: float
    max_correction_trans_m: float
    max_correction_yaw_deg: float
    imu_to_base_x: float
    imu_to_base_y: float
    pre_goal_distance_m: float
    final_control_mode: str
    success: bool
    status: str
    goal_x: float
    goal_y: float
    goal_yaw: float
    meas_x: float
    meas_y: float
    meas_yaw: float
    err_xy: float
    err_yaw_deg: float
    nav_sec: float
    settle_samples: int
    settle_dt: float
    settle_mean_err_xy: float
    settle_std_err_xy: float
    settle_mean_err_yaw_deg: float
    settle_std_err_yaw_deg: float
    settle_final_err_xy: float
    settle_final_err_yaw_deg: float
    settle_t_to_xy_within: float
    settle_t_to_yaw_within: float
    align_enabled: bool
    align_success: bool
    align_status: str
    align_sec: float
    align_final_err_xy: float
    align_final_err_yaw_deg: float
    physical_err_x_m: float
    physical_err_y_m: float
    physical_err_yaw_deg: float
    physical_note: str


class Nav2RepeatabilityTest(Node):
    def __init__(self) -> None:
        super().__init__('nav2_repeatability_test')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def wait_nav2(self, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and rclpy.ok():
            if self._client.wait_for_server(timeout_sec=0.5):
                return True
            self.get_logger().info('NavigateToPose 서버 대기 중...')
        return False

    def get_pose_map_base(self, map_frame: str, base_frame: str, timeout_sec: float = 2.0) -> Optional[Tuple[float, float, float]]:
        deadline = time.monotonic() + timeout_sec
        last_error: Optional[TransformException] = None
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            try:
                t = self._tf_buffer.lookup_transform(
                    map_frame,
                    base_frame,
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.0),
                )
                break
            except TransformException as e:
                last_error = e
                if time.monotonic() >= deadline:
                    self.get_logger().warn(f'TF 조회 실패 ({map_frame} <- {base_frame}): {last_error}')
                    return None
        q = t.transform.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        p = t.transform.translation
        return p.x, p.y, yaw

    def sample_settle_errors(
        self,
        goal_x: float,
        goal_y: float,
        goal_yaw: float,
        map_frame: str,
        base_frame: str,
        duration_sec: float,
        sample_hz: float,
        tf_timeout_sec: float,
        xy_within_m: float,
        yaw_within_deg: float,
    ) -> Dict[str, Any]:
        if duration_sec <= 0.0 or sample_hz <= 0.0:
            return {
                "samples": 0,
                "dt": 0.0,
                "mean_err_xy": float("nan"),
                "std_err_xy": float("nan"),
                "mean_err_yaw_deg": float("nan"),
                "std_err_yaw_deg": float("nan"),
                "final_err_xy": float("nan"),
                "final_err_yaw_deg": float("nan"),
                "t_to_xy_within": float("nan"),
                "t_to_yaw_within": float("nan"),
            }

        dt = 1.0 / sample_hz
        errs_xy: List[float] = []
        errs_yaw: List[float] = []
        t_to_xy_within = float("nan")
        t_to_yaw_within = float("nan")

        t0 = time.monotonic()
        next_t = t0
        while rclpy.ok():
            now = time.monotonic()
            if now - t0 > duration_sec:
                break
            if now < next_t:
                rclpy.spin_once(self, timeout_sec=min(0.002, next_t - now))
                continue
            next_t += dt

            pose = self.get_pose_map_base(map_frame, base_frame, timeout_sec=tf_timeout_sec)
            if pose is None:
                continue
            mx, my, myaw = pose
            err_xy = math.hypot(mx - goal_x, my - goal_y)
            dy = myaw - goal_yaw
            while dy > math.pi:
                dy -= 2.0 * math.pi
            while dy < -math.pi:
                dy += 2.0 * math.pi
            err_yaw_deg = math.degrees(dy)

            t_rel = now - t0
            errs_xy.append(err_xy)
            errs_yaw.append(err_yaw_deg)

            if math.isnan(t_to_xy_within) and err_xy <= xy_within_m:
                t_to_xy_within = t_rel
            if math.isnan(t_to_yaw_within) and abs(err_yaw_deg) <= yaw_within_deg:
                t_to_yaw_within = t_rel

        if not errs_xy:
            return {
                "samples": 0,
                "dt": dt,
                "mean_err_xy": float("nan"),
                "std_err_xy": float("nan"),
                "mean_err_yaw_deg": float("nan"),
                "std_err_yaw_deg": float("nan"),
                "final_err_xy": float("nan"),
                "final_err_yaw_deg": float("nan"),
                "t_to_xy_within": t_to_xy_within,
                "t_to_yaw_within": t_to_yaw_within,
            }

        mean_xy = statistics.mean(errs_xy)
        std_xy = statistics.pstdev(errs_xy) if len(errs_xy) > 1 else 0.0
        mean_yaw = statistics.mean(errs_yaw)
        std_yaw = statistics.pstdev(errs_yaw) if len(errs_yaw) > 1 else 0.0
        return {
            "samples": len(errs_xy),
            "dt": dt,
            "mean_err_xy": mean_xy,
            "std_err_xy": std_xy,
            "mean_err_yaw_deg": mean_yaw,
            "std_err_yaw_deg": std_yaw,
            "final_err_xy": errs_xy[-1],
            "final_err_yaw_deg": errs_yaw[-1],
            "t_to_xy_within": t_to_xy_within,
            "t_to_yaw_within": t_to_yaw_within,
        }

    def send_and_wait(
        self,
        goal_x: float,
        goal_y: float,
        goal_yaw: float,
        nav_timeout_sec: float,
    ) -> Tuple[bool, str, float]:
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = goal_x
        pose.pose.position.y = goal_y
        pose.pose.position.z = 0.0
        qx, qy, qz, qw = quat_from_yaw(goal_yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose

        t0 = time.monotonic()
        send_future = self._client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=30.0)
        if not send_future.done():
            return False, 'send_timeout', time.monotonic() - t0

        gh = send_future.result()
        if gh is None or not gh.accepted:
            return False, 'rejected', time.monotonic() - t0

        result_future = gh.get_result_async()
        deadline = time.monotonic() + nav_timeout_sec
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_until_future_complete(self, result_future, timeout_sec=0.5)
            if result_future.done():
                break

        elapsed = time.monotonic() - t0

        if not result_future.done():
            try:
                gh.cancel_goal_async()
            except Exception:
                pass
            return False, 'nav_timeout', elapsed

        try:
            res = result_future.result()
            st = res.status
        except Exception as e:
            return False, f'result_err:{e}', elapsed

        if st == GoalStatus.STATUS_SUCCEEDED:
            return True, 'succeeded', elapsed
        names = {
            GoalStatus.STATUS_ABORTED: 'aborted',
            GoalStatus.STATUS_CANCELED: 'canceled',
            GoalStatus.STATUS_UNKNOWN: 'unknown',
        }
        return False, names.get(st, f'status_{st}'), elapsed

    def publish_stop(self) -> None:
        self._cmd_vel_pub.publish(Twist())

    def precision_align(
        self,
        goal_x: float,
        goal_y: float,
        goal_yaw: float,
        args: argparse.Namespace,
    ) -> Dict[str, Any]:
        config = PrecisionAlignConfig(
            xy_tolerance=args.align_xy_tolerance,
            yaw_tolerance_deg=args.align_yaw_tolerance_deg,
            hold=args.align_hold,
            timeout=args.align_timeout,
            hz=args.align_hz,
            max_linear_vel=args.align_max_linear_vel,
            max_angular_vel=args.align_max_angular_vel,
            k_xy=args.align_k_xy,
            k_yaw=args.align_k_yaw,
            lateral_tolerance=args.align_lateral_tolerance,
            shim_yaw_tolerance_deg=args.align_shim_yaw_tolerance_deg,
            lateral_shim=args.align_lateral_shim,
            abort_distance=args.align_abort_distance,
            allow_reverse=args.align_allow_reverse,
            control_mode=args.align_control_mode,
            pulse_linear_vel=args.align_pulse_linear_vel,
            pulse_duration=args.align_pulse_duration,
            pulse_pause=args.align_pulse_pause,
            pulse_distance=args.align_pulse_distance,
        )
        result = precision_align(
            goal_x=goal_x,
            goal_y=goal_y,
            goal_yaw=goal_yaw,
            config=config,
            get_pose=lambda: self.get_pose_map_base(
                args.map_frame, args.base_frame, timeout_sec=args.tf_timeout
            ),
            publish_cmd=self._cmd_vel_pub.publish,
            spin_once=lambda timeout_sec: rclpy.spin_once(self, timeout_sec=timeout_sec),
        )
        return {
            "success": result.success,
            "status": result.status,
            "sec": result.sec,
            "final_err_xy": result.final_err_xy,
            "final_err_yaw_deg": result.final_err_yaw_deg,
        }


def goal_xy_for_trial(args: argparse.Namespace, trial_index: int) -> Tuple[float, float]:
    """trial_index: 1-based. 두 번째 점이 지정되면 홀수 회차는 (x,y), 짝수 회차는 (x2,y2)."""
    if args.x2 is None:
        return args.x, args.y
    if trial_index % 2 == 1:
        return args.x, args.y
    return args.x2, args.y2


def approach_yaw_for_trial(
    args: argparse.Namespace,
    trial_index: int,
    gx: float,
    gy: float,
) -> Optional[float]:
    if not args.theta_from_approach:
        return None

    if args.x2 is not None:
        if trial_index % 2 == 1:
            prev_x, prev_y = args.x2, args.y2
        else:
            prev_x, prev_y = args.x, args.y
    elif args.rest_x is not None and args.rest_y is not None:
        prev_x, prev_y = args.rest_x, args.rest_y
    else:
        return None

    dx = gx - prev_x
    dy = gy - prev_y
    if math.hypot(dx, dy) < 1e-6:
        return None
    return math.atan2(dy, dx)


def run(args: argparse.Namespace) -> int:
    rclpy.init()
    node = Nav2RepeatabilityTest()
    try:
        if not node.wait_nav2(args.server_wait):
            node.get_logger().error('NavigateToPose 액션 서버에 연결하지 못했습니다.')
            return 2

        node.get_logger().info(
            f'TF 안정화 {args.tf_warmup:.1f}s 대기 (map={args.map_frame}, base={args.base_frame})...'
        )
        warmup_deadline = time.monotonic() + args.tf_warmup
        while time.monotonic() < warmup_deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

        if args.x2 is not None:
            node.get_logger().info(
                f'두 목표 번갈아 수행: A=({args.x:.3f},{args.y:.3f}) B=({args.x2:.3f},{args.y2:.3f}) '
                f'(홀수 trial→A, 짝수 trial→B)'
            )

        records: List[TrialRecord] = []

        for i in range(1, args.iterations + 1):
            gx, gy = goal_xy_for_trial(args, i)
            node.get_logger().info(f'--- trial {i}/{args.iterations} 목표 ({gx:.3f}, {gy:.3f}) ---')

            approach_yaw = approach_yaw_for_trial(args, i, gx, gy)
            if approach_yaw is not None:
                goal_yaw = normalize_angle(approach_yaw + math.radians(args.theta_offset_deg))
                node.get_logger().info(
                    f'접근 방향 기반 목표 yaw 사용: {math.degrees(goal_yaw):.1f}deg'
                )
            elif args.theta_deg is not None:
                goal_yaw = math.radians(args.theta_deg)
            elif args.theta_rad is not None:
                goal_yaw = args.theta_rad
            else:
                p0 = node.get_pose_map_base(args.map_frame, args.base_frame)
                if p0 is None:
                    node.get_logger().error(
                        '현재 자세(TF)를 읽을 수 없어 goal yaw를 정할 수 없습니다. --theta-deg 또는 --theta-rad 를 주세요.'
                    )
                    return 3
                goal_yaw = p0[2]

            nav_goal_yaw = goal_yaw
            if args.nav_ignore_goal_yaw:
                p_nav_yaw = node.get_pose_map_base(args.map_frame, args.base_frame)
                if p_nav_yaw is None:
                    node.get_logger().error('현재 자세(TF)를 읽을 수 없어 Nav2 yaw 무시 모드를 사용할 수 없습니다.')
                    return 3
                nav_goal_yaw = p_nav_yaw[2]

            ok, status, nav_sec = node.send_and_wait(
                gx, gy, nav_goal_yaw, args.nav_timeout
            )

            align_stats: Dict[str, Any] = {
                "success": False,
                "status": "disabled",
                "sec": 0.0,
                "final_err_xy": float("nan"),
                "final_err_yaw_deg": float("nan"),
            }
            if ok and args.use_precision_align:
                node.get_logger().info(
                    f'정밀 보정 시작: xy_tol={args.align_xy_tolerance:.3f}m, '
                    f'yaw_tol={args.align_yaw_tolerance_deg:.2f}deg'
                )
                align_stats = node.precision_align(gx, gy, goal_yaw, args)
                node.get_logger().info(
                    f'정밀 보정 결과: success={align_stats["success"]} status={align_stats["status"]} '
                    f'err_xy={align_stats["final_err_xy"]:.4f}m '
                    f'err_yaw={align_stats["final_err_yaw_deg"]:.2f}deg '
                    f't={align_stats["sec"]:.1f}s'
                )

            settle_stats: Dict[str, Any] = {
                "samples": 0,
                "dt": 0.0,
                "mean_err_xy": float("nan"),
                "std_err_xy": float("nan"),
                "mean_err_yaw_deg": float("nan"),
                "std_err_yaw_deg": float("nan"),
                "final_err_xy": float("nan"),
                "final_err_yaw_deg": float("nan"),
                "t_to_xy_within": float("nan"),
                "t_to_yaw_within": float("nan"),
            }

            if ok and args.settle > 0.0:
                node.get_logger().info(
                    f'목표 도착 후 {args.settle:.1f}s 동안 TF 샘플링(settle_hz={args.settle_hz:.1f})...'
                )
                settle_stats = node.sample_settle_errors(
                    goal_x=gx,
                    goal_y=gy,
                    goal_yaw=goal_yaw,
                    map_frame=args.map_frame,
                    base_frame=args.base_frame,
                    duration_sec=args.settle,
                    sample_hz=args.settle_hz,
                    tf_timeout_sec=args.tf_timeout,
                    xy_within_m=args.xy_within,
                    yaw_within_deg=args.yaw_within_deg,
                )
            elif not ok:
                node.get_logger().warn(f'목표 이동 실패({status}) — settle 샘플링 생략')

            meas = node.get_pose_map_base(args.map_frame, args.base_frame, timeout_sec=args.tf_timeout)
            if meas is None:
                mx = my = myaw = float('nan')
            else:
                mx, my, myaw = meas

            if int(settle_stats["samples"]) > 0:
                err_xy = float(settle_stats["final_err_xy"])
                err_yaw_deg = float(settle_stats["final_err_yaw_deg"])
            elif meas is None:
                err_xy = float('nan')
                err_yaw_deg = float('nan')
            else:
                err_xy = math.hypot(mx - gx, my - gy)
                dy = myaw - goal_yaw
                while dy > math.pi:
                    dy -= 2.0 * math.pi
                while dy < -math.pi:
                    dy += 2.0 * math.pi
                err_yaw_deg = math.degrees(dy)

            records.append(
                TrialRecord(
                    iteration=i,
                    experiment_id=args.experiment_id,
                    trial_label=args.trial_label,
                    map_resolution_m=float(args.map_resolution_m),
                    costmap_resolution_m=float(args.costmap_resolution_m),
                    ndt_resolution_m=float(args.ndt_resolution_m),
                    voxel_leaf_size_m=float(args.voxel_leaf_size_m),
                    scan_voxel_leaf_size_m=float(args.scan_voxel_leaf_size_m),
                    match_frequency_hz=float(args.match_frequency_hz),
                    ndt_smoothing_alpha=float(args.ndt_smoothing_alpha),
                    max_correction_trans_m=float(args.max_correction_trans_m),
                    max_correction_yaw_deg=float(args.max_correction_yaw_deg),
                    imu_to_base_x=float(args.imu_to_base_x),
                    imu_to_base_y=float(args.imu_to_base_y),
                    pre_goal_distance_m=float(args.pre_goal_distance_m),
                    final_control_mode=args.align_control_mode,
                    success=ok,
                    status=status,
                    goal_x=gx,
                    goal_y=gy,
                    goal_yaw=goal_yaw,
                    meas_x=mx,
                    meas_y=my,
                    meas_yaw=myaw,
                    err_xy=err_xy,
                    err_yaw_deg=err_yaw_deg,
                    nav_sec=nav_sec,
                    settle_samples=int(settle_stats["samples"]),
                    settle_dt=float(settle_stats["dt"]),
                    settle_mean_err_xy=float(settle_stats["mean_err_xy"]),
                    settle_std_err_xy=float(settle_stats["std_err_xy"]),
                    settle_mean_err_yaw_deg=float(settle_stats["mean_err_yaw_deg"]),
                    settle_std_err_yaw_deg=float(settle_stats["std_err_yaw_deg"]),
                    settle_final_err_xy=float(settle_stats["final_err_xy"]),
                    settle_final_err_yaw_deg=float(settle_stats["final_err_yaw_deg"]),
                    settle_t_to_xy_within=float(settle_stats["t_to_xy_within"]),
                    settle_t_to_yaw_within=float(settle_stats["t_to_yaw_within"]),
                    align_enabled=bool(args.use_precision_align),
                    align_success=bool(align_stats["success"]),
                    align_status=str(align_stats["status"]),
                    align_sec=float(align_stats["sec"]),
                    align_final_err_xy=float(align_stats["final_err_xy"]),
                    align_final_err_yaw_deg=float(align_stats["final_err_yaw_deg"]),
                    physical_err_x_m=float(args.physical_err_x_m),
                    physical_err_y_m=float(args.physical_err_y_m),
                    physical_err_yaw_deg=float(args.physical_err_yaw_deg),
                    physical_note=args.physical_note,
                )
            )
            node.get_logger().info(
                f'trial {i}: ok={ok} status={status} err_xy={err_xy:.4f}m '
                f'err_yaw={err_yaw_deg:.2f}deg nav={nav_sec:.1f}s '
                f'align={align_stats["status"]}'
            )

            if args.rest_x is not None and args.rest_y is not None and i < args.iterations:
                node.get_logger().info(
                    f'휴식 지점으로 이동 ({args.rest_x:.3f}, {args.rest_y:.3f})...'
                )
                ry = goal_yaw
                if args.rest_theta_deg is not None:
                    ry = math.radians(args.rest_theta_deg)
                ok_r, st_r, _ = node.send_and_wait(args.rest_x, args.rest_y, ry, args.nav_timeout)
                if not ok_r:
                    node.get_logger().warn(f'휴식 지점 이동 실패: {st_r} (다음 시도 계속)')
                if args.rest_settle > 0.0:
                    time.sleep(args.rest_settle)

        errs = [r.err_xy for r in records if r.success and not math.isnan(r.err_xy)]
        if errs:
            mean_e = statistics.mean(errs)
            std_e = statistics.pstdev(errs) if len(errs) > 1 else 0.0
            node.get_logger().info(
                f'성공 {len(errs)}/{len(records)}회 | err_xy mean={mean_e:.4f}m std={std_e:.4f}m '
                f'min={min(errs):.4f}m max={max(errs):.4f}m'
            )
        else:
            node.get_logger().warn('유효한 err_xy 샘플이 없습니다(실패만 있거나 TF 실패).')

        with open(args.output, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(
                [
                    'iteration',
                    'experiment_id',
                    'trial_label',
                    'map_resolution_m',
                    'costmap_resolution_m',
                    'ndt_resolution_m',
                    'voxel_leaf_size_m',
                    'scan_voxel_leaf_size_m',
                    'match_frequency_hz',
                    'ndt_smoothing_alpha',
                    'max_correction_trans_m',
                    'max_correction_yaw_deg',
                    'imu_to_base_x',
                    'imu_to_base_y',
                    'pre_goal_distance_m',
                    'final_control_mode',
                    'success',
                    'status',
                    'goal_x',
                    'goal_y',
                    'goal_yaw_rad',
                    'meas_x',
                    'meas_y',
                    'meas_yaw_rad',
                    'err_xy_m',
                    'err_yaw_deg',
                    'nav_sec',
                    'settle_samples',
                    'settle_dt',
                    'settle_mean_err_xy_m',
                    'settle_std_err_xy_m',
                    'settle_mean_err_yaw_deg',
                    'settle_std_err_yaw_deg',
                    'settle_final_err_xy_m',
                    'settle_final_err_yaw_deg',
                    'settle_t_to_xy_within_s',
                    'settle_t_to_yaw_within_s',
                    'align_enabled',
                    'align_success',
                    'align_status',
                    'align_sec',
                    'align_final_err_xy_m',
                    'align_final_err_yaw_deg',
                    'physical_err_x_m',
                    'physical_err_y_m',
                    'physical_err_yaw_deg',
                    'physical_note',
                ]
            )
            for r in records:
                w.writerow(
                    [
                        r.iteration,
                        r.experiment_id,
                        r.trial_label,
                        f'{r.map_resolution_m:.6f}',
                        f'{r.costmap_resolution_m:.6f}',
                        f'{r.ndt_resolution_m:.6f}',
                        f'{r.voxel_leaf_size_m:.6f}',
                        f'{r.scan_voxel_leaf_size_m:.6f}',
                        f'{r.match_frequency_hz:.6f}',
                        f'{r.ndt_smoothing_alpha:.6f}',
                        f'{r.max_correction_trans_m:.6f}',
                        f'{r.max_correction_yaw_deg:.6f}',
                        f'{r.imu_to_base_x:.6f}',
                        f'{r.imu_to_base_y:.6f}',
                        f'{r.pre_goal_distance_m:.6f}',
                        r.final_control_mode,
                        int(r.success),
                        r.status,
                        f'{r.goal_x:.6f}',
                        f'{r.goal_y:.6f}',
                        f'{r.goal_yaw:.6f}',
                        f'{r.meas_x:.6f}',
                        f'{r.meas_y:.6f}',
                        f'{r.meas_yaw:.6f}',
                        f'{r.err_xy:.6f}',
                        f'{r.err_yaw_deg:.6f}',
                        f'{r.nav_sec:.3f}',
                        r.settle_samples,
                        f'{r.settle_dt:.6f}',
                        f'{r.settle_mean_err_xy:.6f}',
                        f'{r.settle_std_err_xy:.6f}',
                        f'{r.settle_mean_err_yaw_deg:.6f}',
                        f'{r.settle_std_err_yaw_deg:.6f}',
                        f'{r.settle_final_err_xy:.6f}',
                        f'{r.settle_final_err_yaw_deg:.6f}',
                        f'{r.settle_t_to_xy_within:.6f}',
                        f'{r.settle_t_to_yaw_within:.6f}',
                        int(r.align_enabled),
                        int(r.align_success),
                        r.align_status,
                        f'{r.align_sec:.3f}',
                        f'{r.align_final_err_xy:.6f}',
                        f'{r.align_final_err_yaw_deg:.6f}',
                        f'{r.physical_err_x_m:.6f}',
                        f'{r.physical_err_y_m:.6f}',
                        f'{r.physical_err_yaw_deg:.6f}',
                        r.physical_note,
                    ]
                )
        node.get_logger().info(f'CSV 저장: {args.output}')
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description='Nav2 NavigateToPose 반복 정밀도 테스트 (map 기준 목표 vs TF 도착 오차)',
    )
    p.add_argument('-x', type=float, required=True, help='목표 map X (m), A점')
    p.add_argument('-y', type=float, required=True, help='목표 map Y (m), A점')
    p.add_argument('--experiment-id', default='', help='CSV에 남길 실험 ID/날짜/조건 이름')
    p.add_argument('--trial-label', default='', help='CSV에 남길 trial 조건 라벨')
    p.add_argument('--map-resolution-m', type=float, default=0.05, help='사용한 2D map 해상도 기록값 (m)')
    p.add_argument('--costmap-resolution-m', type=float, default=0.05, help='사용한 Nav2 costmap 해상도 기록값 (m)')
    p.add_argument('--ndt-resolution-m', type=float, default=float('nan'), help='NDT resolution 기록값 (m)')
    p.add_argument('--voxel-leaf-size-m', type=float, default=float('nan'), help='PCD map voxel leaf 기록값 (m)')
    p.add_argument('--scan-voxel-leaf-size-m', type=float, default=float('nan'), help='scan voxel leaf 기록값 (m)')
    p.add_argument('--match-frequency-hz', type=float, default=float('nan'), help='NDT match_frequency 기록값 (Hz)')
    p.add_argument('--ndt-smoothing-alpha', type=float, default=float('nan'), help='NDT smoothing alpha 기록값')
    p.add_argument('--max-correction-trans-m', type=float, default=float('nan'), help='NDT max correction trans 기록값 (m)')
    p.add_argument('--max-correction-yaw-deg', type=float, default=float('nan'), help='NDT max correction yaw 기록값 (deg)')
    p.add_argument('--imu-to-base-x', type=float, default=float('nan'), help='실험에 사용한 imu_to_base_x 기록값')
    p.add_argument('--imu-to-base-y', type=float, default=float('nan'), help='실험에 사용한 imu_to_base_y 기록값')
    p.add_argument('--pre-goal-distance-m', type=float, default=0.0, help='pre-goal 거리 기록값 (m)')
    p.add_argument(
        '--x2',
        type=float,
        default=None,
        help='B점 map X. --y2 와 함께 주면 홀수 trial→A(-x,-y), 짝수 trial→B(x2,y2) 번갈아 이동',
    )
    p.add_argument(
        '--y2',
        type=float,
        default=None,
        help='B점 map Y (--x2 와 함께 지정)',
    )
    p.add_argument(
        '--theta-deg',
        type=float,
        default=None,
        help='목표 yaw (deg, map). 생략 시 각 trial 직전 현재 로봇 yaw 사용',
    )
    p.add_argument(
        '--theta-rad',
        type=float,
        default=None,
        help='목표 yaw (rad). --theta-deg 보다 우선하지 않음(둘 다 주면 deg 우선)',
    )
    p.add_argument(
        '--theta-from-approach',
        action='store_true',
        help='A/B 또는 rest 지점에서 목표로 들어오는 이동 방향을 최종 yaw로 사용',
    )
    p.add_argument(
        '--theta-offset-deg',
        type=float,
        default=0.0,
        help='--theta-from-approach로 계산한 yaw에 더할 각도 오프셋 (deg)',
    )
    p.add_argument(
        '--nav-ignore-goal-yaw',
        action='store_true',
        help='Nav2 goal에는 현재 yaw를 넣고, 정밀 보정/측정에는 --theta-* 목표 yaw를 사용',
    )
    p.add_argument('-n', '--iterations', type=int, default=10, help='반복 횟수')
    p.add_argument(
        '--settle',
        type=float,
        default=10.0,
        help='목표 도착(Nav2 성공) 시에만 이 시간 동안 TF를 샘플링하여 정지 산포/수렴을 측정 (s, 기본 10)',
    )
    p.add_argument('--settle-hz', type=float, default=10.0, help='settle 구간 TF 샘플링 주파수 (Hz)')
    p.add_argument('--tf-timeout', type=float, default=0.2, help='TF lookup timeout (s)')
    p.add_argument('--xy-within', type=float, default=0.03, help='settle 수렴시간 측정용 xy 임계값 (m)')
    p.add_argument('--yaw-within-deg', type=float, default=2.0, help='settle 수렴시간 측정용 yaw 임계값 (deg)')
    p.add_argument(
        '--use-precision-align',
        action='store_true',
        help='Nav2 성공 후 map->base_link 기준 저속 /cmd_vel 정밀 보정을 수행',
    )
    p.add_argument('--align-xy-tolerance', type=float, default=0.01, help='정밀 보정 위치 허용 오차 (m)')
    p.add_argument('--align-yaw-tolerance-deg', type=float, default=1.0, help='정밀 보정 yaw 허용 오차 (deg)')
    p.add_argument('--align-hold', type=float, default=0.5, help='허용 오차 안에 유지해야 하는 시간 (s)')
    p.add_argument('--align-timeout', type=float, default=45.0, help='정밀 보정 최대 시간 (s)')
    p.add_argument('--align-hz', type=float, default=20.0, help='정밀 보정 제어 주기 (Hz)')
    p.add_argument('--align-max-linear-vel', type=float, default=0.04, help='정밀 보정 최대 선속도 (m/s)')
    p.add_argument('--align-max-angular-vel', type=float, default=0.35, help='정밀 보정 최대 각속도 (rad/s)')
    p.add_argument('--align-k-xy', type=float, default=0.8, help='정밀 보정 전후진 P gain')
    p.add_argument('--align-k-heading', type=float, default=1.2, help='정밀 보정 목표점 방향 P gain')
    p.add_argument('--align-k-yaw', type=float, default=1.0, help='정밀 보정 최종 yaw P gain')
    p.add_argument('--align-lateral-tolerance', type=float, default=0.01, help='목표 yaw 기준 측방 오차 허용값 (m)')
    p.add_argument('--align-shim-yaw-tolerance-deg', type=float, default=3.0, help='측방 보정 방향 회전 허용 오차 (deg)')
    p.add_argument('--align-lateral-shim', dest='align_lateral_shim', action='store_true', default=True, help='목표 yaw 기준 측방 오차를 90도 shim 기동으로 보정')
    p.add_argument('--align-disable-lateral-shim', dest='align_lateral_shim', action='store_false', help='측방 shim 기동 비활성화')
    p.add_argument('--align-abort-distance', type=float, default=0.30, help='목표에서 이 거리 이상 벗어나면 정밀 보정 중단 (m)')
    p.add_argument('--align-allow-reverse', dest='align_allow_reverse', action='store_true', default=True, help='정밀 보정 중 후진 cmd_vel 허용')
    p.add_argument('--align-no-reverse', dest='align_allow_reverse', action='store_false', help='정밀 보정 중 후진 cmd_vel 금지')
    p.add_argument(
        '--align-control-mode',
        choices=['coupled', 'rotate_then_straight', 'straight', 'pulse'],
        default='coupled',
        help='정밀 보정 제어 모드',
    )
    p.add_argument('--align-pulse-linear-vel', type=float, default=0.015, help='pulse 모드 선속도 (m/s)')
    p.add_argument('--align-pulse-duration', type=float, default=0.12, help='pulse 모드 전진/후진 시간 (s)')
    p.add_argument('--align-pulse-pause', type=float, default=0.18, help='pulse 사이 정지 시간 (s)')
    p.add_argument('--align-pulse-distance', type=float, default=0.03, help='이 거리 이내에서 pulse 제어 사용 (m)')
    p.add_argument(
        '--physical-err-x-m',
        type=float,
        default=float('nan'),
        help='줄자/지그로 측정한 물리 대상 기준 X 오차 기록값 (m)',
    )
    p.add_argument(
        '--physical-err-y-m',
        type=float,
        default=float('nan'),
        help='줄자/지그로 측정한 물리 대상 기준 Y 오차 기록값 (m)',
    )
    p.add_argument(
        '--physical-err-yaw-deg',
        type=float,
        default=float('nan'),
        help='물리 대상 기준 yaw 오차 기록값 (deg)',
    )
    p.add_argument(
        '--physical-note',
        default='',
        help='물리 오차 측정 조건 메모 (예: 대상명, 지그, 바닥 상태)',
    )
    p.add_argument(
        '--nav-timeout',
        type=float,
        default=300.0,
        help='한 번의 navigate_to_pose 최대 대기 (s)',
    )
    p.add_argument(
        '--server-wait',
        type=float,
        default=60.0,
        help='액션 서버 대기 최대 시간 (s)',
    )
    p.add_argument(
        '--tf-warmup',
        type=float,
        default=2.0,
        help='시작 전 TF 버퍼 채울 대기 (s)',
    )
    p.add_argument('--map-frame', type=str, default='map', help='목표·측정 기준 프레임')
    p.add_argument('--base-frame', type=str, default='base_link', help='로봇 베이스 프레임')
    p.add_argument(
        '--rest-x',
        type=float,
        default=None,
        help='각 trial 사이 휴식 지점 X (미지정 시 trial 간 이동 없음)',
    )
    p.add_argument('--rest-y', type=float, default=None, help='휴식 지점 Y (rest-x와 함께 지정)')
    p.add_argument(
        '--rest-theta-deg',
        type=float,
        default=None,
        help='휴식 지점에서의 목표 yaw (deg). 미지정 시 해당 trial의 goal yaw 사용',
    )
    p.add_argument(
        '--rest-settle',
        type=float,
        default=1.0,
        help='휴식 지점 도착 후 대기 (s)',
    )
    p.add_argument(
        '-o',
        '--output',
        type=str,
        default='',
        help='CSV 경로 (기본: nav2_repeatability_<epoch>.csv)',
    )
    return p


def main() -> None:
    argv = remove_ros_args(args=sys.argv)
    parser = build_arg_parser()
    args = parser.parse_args(argv[1:])

    if (args.rest_x is None) ^ (args.rest_y is None):
        print('오류: --rest-x 와 --rest-y 는 둘 다 주거나 둘 다 생략해야 합니다.', file=sys.stderr)
        sys.exit(2)

    if (args.x2 is None) ^ (args.y2 is None):
        print('오류: --x2 와 --y2 는 둘 다 주거나 둘 다 생략해야 합니다.', file=sys.stderr)
        sys.exit(2)

    if args.use_precision_align and args.align_hz <= 0.0:
        print('오류: --align-hz 는 0보다 커야 합니다.', file=sys.stderr)
        sys.exit(2)

    if args.align_control_mode in ('straight', 'pulse') and args.align_lateral_shim:
        args.align_lateral_shim = False

    if not args.output:
        args.output = f'nav2_repeatability_{int(time.time())}.csv'

    sys.exit(run(args))


if __name__ == '__main__':
    main()
