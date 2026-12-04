#!/usr/bin/env python3
"""Shared low-speed final alignment helpers for HERO navigation."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist


Pose2D = Tuple[float, float, float]
PoseLookup = Callable[[], Optional[Pose2D]]
CommandPublisher = Callable[[Twist], None]
SpinOnce = Callable[[float], None]


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


@dataclass(frozen=True)
class PrecisionAlignConfig:
    xy_tolerance: float = 0.01
    yaw_tolerance_deg: float = 1.0
    hold: float = 0.5
    timeout: float = 45.0
    hz: float = 20.0
    max_linear_vel: float = 0.04
    max_angular_vel: float = 0.35
    k_xy: float = 0.8
    k_yaw: float = 1.0
    lateral_tolerance: float = 0.01
    shim_yaw_tolerance_deg: float = 3.0
    lateral_shim: bool = True
    abort_distance: float = 0.30
    allow_reverse: bool = True
    control_mode: str = "coupled"
    pulse_linear_vel: float = 0.015
    pulse_duration: float = 0.12
    pulse_pause: float = 0.18
    pulse_distance: float = 0.03


@dataclass(frozen=True)
class PrecisionAlignResult:
    success: bool
    status: str
    sec: float
    final_err_xy: float
    final_err_yaw_deg: float


def stop_command() -> Twist:
    return Twist()


def pre_goal_for_final(
    goal_x: float,
    goal_y: float,
    goal_yaw: float,
    distance: float,
) -> Tuple[float, float]:
    """Return a staging pose behind the final target along the final heading."""
    if distance <= 0.0:
        return goal_x, goal_y
    return (
        goal_x - distance * math.cos(goal_yaw),
        goal_y - distance * math.sin(goal_yaw),
    )


def precision_align(
    *,
    goal_x: float,
    goal_y: float,
    goal_yaw: float,
    config: PrecisionAlignConfig,
    get_pose: PoseLookup,
    publish_cmd: CommandPublisher,
    spin_once: SpinOnce,
) -> PrecisionAlignResult:
    t0 = time.monotonic()
    hold_start: Optional[float] = None
    last_err_xy = float("nan")
    last_err_yaw = float("nan")
    status = "timeout"

    rate_dt = 1.0 / config.hz
    next_t = time.monotonic()
    yaw_tol = math.radians(config.yaw_tolerance_deg)
    shim_yaw_tol = math.radians(config.shim_yaw_tolerance_deg)
    shim_sign: Optional[float] = None
    prev_lateral_err: Optional[float] = None
    pulse_until = 0.0
    pulse_pause_until = 0.0

    try:
        while rclpy.ok():
            now = time.monotonic()
            if now - t0 > config.timeout:
                status = "timeout"
                break
            if now < next_t:
                spin_once(min(0.002, next_t - now))
                continue
            next_t += rate_dt

            pose = get_pose()
            if pose is None:
                status = "tf_failed"
                continue

            x, y, yaw = pose
            dx = goal_x - x
            dy = goal_y - y
            err_xy = math.hypot(dx, dy)
            err_yaw = normalize_angle(goal_yaw - yaw)
            forward_err = math.cos(goal_yaw) * dx + math.sin(goal_yaw) * dy
            lateral_err = -math.sin(goal_yaw) * dx + math.cos(goal_yaw) * dy
            last_err_xy = err_xy
            last_err_yaw = err_yaw

            if err_xy > config.abort_distance:
                status = "abort_distance"
                break

            if err_xy <= config.xy_tolerance and abs(err_yaw) <= yaw_tol:
                if hold_start is None:
                    hold_start = now
                publish_cmd(stop_command())
                if now - hold_start >= config.hold:
                    status = "succeeded"
                    break
                continue

            hold_start = None
            cmd = Twist()

            if config.control_mode == "pulse" and now < pulse_until:
                if abs(err_yaw) <= shim_yaw_tol:
                    direction = math.copysign(1.0, forward_err)
                    if not config.allow_reverse:
                        direction = 1.0
                    cmd.linear.x = direction * min(
                        abs(config.pulse_linear_vel), config.max_linear_vel
                    )
                else:
                    cmd.angular.z = clamp(
                        config.k_yaw * err_yaw,
                        -config.max_angular_vel,
                        config.max_angular_vel,
                    )
                publish_cmd(cmd)
                continue

            if config.control_mode == "pulse" and now < pulse_pause_until:
                publish_cmd(stop_command())
                continue

            if config.lateral_shim and config.control_mode == "coupled" and (
                shim_sign is not None or abs(lateral_err) > config.lateral_tolerance
            ):
                if shim_sign is None:
                    shim_sign = math.copysign(1.0, lateral_err)
                    prev_lateral_err = lateral_err

                crossed_target_axis = (
                    prev_lateral_err is not None
                    and lateral_err * prev_lateral_err <= 0.0
                )
                if abs(lateral_err) <= config.lateral_tolerance or crossed_target_axis:
                    shim_sign = None
                    prev_lateral_err = None
                else:
                    prev_lateral_err = lateral_err

                if shim_sign is not None:
                    shim_yaw = normalize_angle(goal_yaw + shim_sign * math.pi / 2.0)
                    shim_yaw_err = normalize_angle(shim_yaw - yaw)
                    if abs(shim_yaw_err) > shim_yaw_tol:
                        cmd.angular.z = clamp(
                            config.k_yaw * shim_yaw_err,
                            -config.max_angular_vel,
                            config.max_angular_vel,
                        )
                    else:
                        cmd.linear.x = clamp(
                            config.k_xy * abs(lateral_err),
                            0.0,
                            config.max_linear_vel,
                        )
                    publish_cmd(cmd)
                    continue

            if abs(forward_err) > config.xy_tolerance:
                yaw_err_for_drive = err_yaw
                min_linear = -config.max_linear_vel if config.allow_reverse else 0.0
                if not config.allow_reverse and forward_err < 0.0:
                    yaw_err_for_drive = normalize_angle(goal_yaw + math.pi - yaw)
                if abs(yaw_err_for_drive) > shim_yaw_tol:
                    cmd.angular.z = clamp(
                        config.k_yaw * yaw_err_for_drive,
                        -config.max_angular_vel,
                        config.max_angular_vel,
                    )
                elif config.control_mode == "rotate_then_straight":
                    cmd.linear.x = clamp(
                        config.k_xy * forward_err,
                        min_linear,
                        config.max_linear_vel,
                    )
                elif config.control_mode == "straight":
                    cmd.linear.x = clamp(
                        config.k_xy * forward_err,
                        min_linear,
                        config.max_linear_vel,
                    )
                elif (
                    config.control_mode == "pulse"
                    and abs(forward_err) <= config.pulse_distance
                ):
                    pulse_until = now + max(0.0, config.pulse_duration)
                    pulse_pause_until = pulse_until + max(0.0, config.pulse_pause)
                    direction = math.copysign(1.0, forward_err)
                    if not config.allow_reverse:
                        direction = 1.0
                    cmd.linear.x = direction * min(
                        abs(config.pulse_linear_vel), config.max_linear_vel
                    )
                else:
                    cmd.linear.x = clamp(
                        config.k_xy * forward_err,
                        min_linear,
                        config.max_linear_vel,
                    )
                    cmd.angular.z = clamp(
                        config.k_yaw * err_yaw,
                        -config.max_angular_vel,
                        config.max_angular_vel,
                    )
            else:
                cmd.angular.z = clamp(
                    config.k_yaw * err_yaw,
                    -config.max_angular_vel,
                    config.max_angular_vel,
                )

            publish_cmd(cmd)
    finally:
        for _ in range(3):
            publish_cmd(stop_command())
            spin_once(0.02)

    return PrecisionAlignResult(
        success=status == "succeeded",
        status=status,
        sec=time.monotonic() - t0,
        final_err_xy=last_err_xy,
        final_err_yaw_deg=math.degrees(last_err_yaw)
        if not math.isnan(last_err_yaw)
        else float("nan"),
    )
