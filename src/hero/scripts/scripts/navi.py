#!/usr/bin/env python3
"""
Local single-robot navigation bridge (taught-path AGV style).

Graph routes are converted into a densely interpolated ``nav_msgs/Path`` that
follows the taught edges, with an inward fillet on corners that are not
stop-turns, then sent straight to the Nav2
``controller_server`` (FollowPath / Regulated Pure Pursuit). No global planner
or behavior tree is involved, so the robot stays on the taught route and
the Jetson is spared the planning/BT load.

The final pose uses the taught node yaw so the robot finishes aligned the way
it was taught. If FollowPath aborts (e.g. obstacle on the path), the route is
rebuilt from the current pose and retried until the route timeout: the AGV
stops and waits instead of swerving around obstacles.

Subscribes:
  /goal_node           (std_msgs/String)  destination name
  /emergency_stop      (std_msgs/Bool, latched) HMI 비상정지 (미션 유지, 해제 시 재개)
  /drive_mode          (std_msgs/String, latched) auto|manual
  /navigation_resume   (std_msgs/Empty)   수동 운전 후 같은 목적지 이어서 출발
  /navigation_cancel   (std_msgs/Empty)   cancel current route
  /navigation_reset    (std_msgs/Empty)   ack failed/canceled -> idle

Publishes:
  /navigation_state    (std_msgs/String)  idle|navigating|arrived|failed|canceled
  /current_goal        (std_msgs/String)  active destination name (empty when idle)
  /navigation_message  (std_msgs/String)  human-readable status / error
  /navigation_resume_pending (std_msgs/Bool, latched) 이어서 출발 대기 여부
  /route_path          (nav_msgs/Path)    active taught route (for HMI/RViz)
"""

from __future__ import annotations

import json
import math
import os
import heapq
import signal
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path as FilePath
from typing import Dict, List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from nav2_msgs.action import FollowPath
from nav2_msgs.msg import SpeedLimit
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, LookupException, TransformListener


GOAL_TIMEOUT_SEC = 120.0
SERVER_WAIT_SEC = 20.0
TF_LOOKUP_TIMEOUT_SEC = 0.2
GRAPH_RELOAD_SEC = 2.0
# 가장 긴 티칭 엣지(1.5→1.6, 21.2m) 한가운데는 노드에서 10.5m다.
# 3m면 그 중간에서 재출발이 거절되므로, 절반보다 조금 넓게 둔다.
NEAREST_NODE_MAX_M = 12.0
WAYPOINT_ARRIVE_M = 0.35
# navi 가 "노드 도착"을 직접 감지해 FollowPath 를 취소·정지시키는 거리. Nav2 goal
# checker(xy_goal_tolerance)가 좁은 도착 창을 빠른 속도에서 놓치면 RPP 가 노드를
# 지나쳐 계속 주행(폭주)하는데, navi 가 이 거리 안에서 먼저 멈춰 그 폭주를 막는다.
ARRIVAL_STOP_M = 0.08
WAYPOINT_PASSED_T = 0.15
# 지나친 노드 판정 시 "엣지 위에 있다"고 볼 횡방향 허용치. 값이 크면 코너를
# 안쪽으로 살짝만 잘라도 다음 노드를 지나쳤다고 오판해 노드를 건너뛰고 더 먼
# 노드로 직진(엣지 이탈)한다. per_edge 주행에서는 엣지당 노드 하나만 주므로
# 이 값을 좁게 두어 조기 스킵을 막는다.
WAYPOINT_ON_ROUTE_M = 0.25
# 로봇이 티칭 엣지에서 이 거리(엣지 선분까지의 최단거리) 이상 벗어나 있으면,
# 그 엣지로 "직선 연결"해서 안 그린 공간을 가로지르지 않고 주행을 거부(정지)한다.
# 이렇게 하면 발행되는 경로(HMI 주황색 선)는 항상 그려진 엣지 위에만 존재한다.
MAX_OFF_EDGE_M = 0.6
PATH_RESOLUTION_M = 0.10
# 꺾인 노드(stop_turn 아님)의 곡선. 원 중심을 꺾임 안쪽 이등분선에 두고
# 두 티칭 직선에 접하는 짧은 호만 넣는다. 중심을 노드에 두거나 긴 호
# (2π-|Δ|)를 따르면 원이 직선 바깥으로 부풀었다가 다음 직선으로 돌아온다.
# 접점 거리가 인접 엣지에 안 들어가면 반지름을 줄인다. 거의 직선이거나
# 유턴에 가까우면 호를 넣지 않는다.
CORNER_FILLET_RADIUS_M = 1.5
CORNER_FILLET_MIN_ANGLE = 0.14   # rad(~8deg)
CORNER_FILLET_MAX_ANGLE = 2.97   # rad(~170deg)
FOLLOW_RETRY_DELAY_SEC = 2.0
# 이동 취소 직후 이 시간 안에 도착한 목적지는 취소 전에 보낸 명령으로 보고 버린다.
CANCEL_GOAL_GUARD_SEC = 0.5
# 장애물·위치정지 없이 FollowPath 가 보내자마자(QUICK_ABORT_SEC 안) 연속
# abort 되면 controller_server 가 /tf 를 못 받는 상태로 본다(DDS 구독 멈춤:
# "Transform data too old"). 프로세스를 재시작하면 launch respawn 과
# lifecycle_manager 의 respawn 재연결로 다시 활성화된다.
QUICK_ABORT_SEC = 3.0
QUICK_ABORT_RESTART_COUNT = 4
CONTROLLER_RESTART_MIN_INTERVAL_SEC = 60.0
CONTROLLER_PROCESS_PATTERN = "nav2_controller/controller_server"
CONTROLLER_SELF_ACTIVATE_AFTER_SEC = 10.0
OBSTACLE_GRACE_SEC = 5.0
SLOW_GOAL_PREFIX = "slow@"
NAV_SLOW_MAX_VEL_X = 0.12

# ---- 정지-회전(stop_turn) 제자리 회전 제어 ------------------------------------
# RPP 의 rotate_to_heading 은 목표 근처에서 미리 감속하지 않고 등속으로 돌다가
# 허용오차에 들어오면 0 을 내보내 관성으로 목표를 지나쳐 버린다(오버슈트).
# 그래서 코너 회전은 navi 가 직접 사다리꼴(가속-등속-감속) 프로파일로 돈다.
#   - 시작: ROTATE_ACCEL 로 각속도를 서서히 올려 급출발 없음.
#   - 중간: ROTATE_MAX_VEL 로 빠르게(180deg 도 충분히 빠름).
#   - 끝:   남은 각도로 정지 가능한 속도 v=sqrt(2*decel*남은각) 로 스스로 감속.
# 이렇게 하면 "최소 속도 하한(bang-bang)"이 없어 목표 근처에서 좌우로 까딱거리는
# 떨림(fishtail 처럼 보이던 진동)이 사라지고, 오버슈트 없이 부드럽게 멈춘다.
ROTATE_CONTROL_HZ = 20.0
ROTATE_MAX_VEL = 0.6          # rad/s, 등속 구간 최대(180deg 도 안정적이게 낮춤)
ROTATE_MIN_VEL = 0.12         # rad/s, 회전 중 최소 속도(모터 불감대 밀림 방지).
                              # 목표 직전까지 이 속도로 창에 진입하면 관성으로
                              # 타겟을 지나쳐(오버슈트) 멈추므로 낮춰 둔다.
ROTATE_ACCEL = 0.7            # rad/s^2, 시작 시 각속도 증가 한계(휘청 완화)
ROTATE_DECEL = 0.4            # rad/s^2, 목표 접근 감속(작을수록 더 일찍 감속).
                              # 낮출수록 목표 근처를 더 느리게 접근해 오버슈트↓.
ROTATE_YAW_TOL = 0.02         # rad(~2.8deg), 이 안에 들어오면 정렬 완료 후보
ROTATE_SETTLE_CYCLES = 5      # 연속으로 tol 안에 들어와야 완료(노이즈 떨림 방지)
# 구간 시작 시, 진행 방향과 로봇 방향 차이가 이 값보다 크면 navi 가 먼저 제자리
# 정렬한다(RPP 의 불감대에 갇히는 회전 대신 부드러운 회전 사용). 이보다 작으면
# 순수 추종 주행이 곡선으로 자연히 보정하므로 회전하지 않는다.
SEGMENT_ALIGN_MIN_ANGLE = 0.15  # rad(~8.6deg)
# 현재 1번 호출하면 1번 도착 후 -> 작업완료 버튼 -> home복귀
# 수정방향 -> 1번 호출하면 현재위치->1.1->작업완료->1.2->작업완료->1->작업완료->home복귀 (1.2 처럼 뒤에번호가없으면 마지막으로 1번으로 이동)
# 2,3 다른 번호 호출할 때도 동일하게 작동
# ---- 출발 시 선속도 완만 상승(ramp) -------------------------------------------
# RPP 는 선속도 가속 제한이 없어 출발/코너 재출발에서 목표 속도로 확 튀어 휘청인다.
# navi 가 speed_limit(상한)을 낮은 값에서 목표까지 서서히 올려, 출발 구간에서만
# 사실상의 가속도 제한을 만든다. 상승이 끝나면 원래(노드별) 상한으로 돌아간다.
DEPART_RAMP_SEC = 2.5         # 출발 상한을 목표까지 끌어올리는 시간
                              # 0.15→0.6 m/s 면 약 0.18 m/s^2 (게이트 가속 한계와 맞춤)
# 출발 상한 시작값. 모터 불감대(저속 크롤/밀림)를 피하려면 실제로 바퀴가 도는
# 최소 주행 속도 이상에서 시작해야 한다(RPP min_approach_linear_velocity 와 맞춤).
DEPART_START_VEL = 0.15       # m/s, 출발 상한 시작값
DEPART_FULL_VEL = 0.6         # m/s, 노드 제한이 "무제한"일 때 상승 목표(= desired_linear_vel)
# 제자리 회전/정렬 직후 잠깐 완전 정지 상태를 유지해 잔여 각속도를 죽인 뒤 직진을
# 시작한다. 회전 관성이 남은 채 바로 전진하면 출발 순간 좌우로 휘청(fishtail)인다.
DEPART_SETTLE_SEC = 0.4
# stop_turn 직후 FollowPath(RPP)에 바로 넘기지 않고, navi 가 angular=0 순수 직진으로
# 짧게 출발한다. RPP 가 저속에서 횡오차/lookahead 로 각속도를 과하게 물어
# "돌았다가 경로로 복귀"하는 것을 막는다. (휠 scale 트림보다 출발 거동에 맞음)
# 2초는 다소 길어서 기본 1.2초(~0.24m @ 0.2m/s). 더 길면 DEPART_STRAIGHT_SEC 만 키운다.
DEPART_STRAIGHT_SEC = 0.5
DEPART_STRAIGHT_VEL = 0.20    # m/s, 순수 직진 구간 속도
# 좁은 구역 마커는 FollowPath 중간 waypoint 에서도 동작해야 하므로 로봇이 이 거리
# 안에 들어오면 해당 노드에 도착한 것으로 보고 프로파일을 전환한다.
ZONE_MARKER_REACH_M = 0.40


@dataclass
class GraphNode:
    id: int
    name: str
    x: float
    y: float
    yaw: float
    max_vel: float = 0.0
    wait_sec: float = 0.0
    robot_work: bool = False
    work_job: str = ""
    stop_turn: bool = False
    narrow_zone: str = ""
    node_type: str = "waypoint"
    # 목적지(또는 출발지)일 때만 경로에 넣는다. 다른 목적지로 가는 최단경로가
    # 이 노드를 지나는 엣지(전용 진입로)를 지름길로 쓰지 않게 한다.
    dest_only: bool = False


@dataclass
class GraphData:
    nodes_by_name: Dict[str, GraphNode] = field(default_factory=dict)
    nodes_by_id: Dict[int, GraphNode] = field(default_factory=dict)
    adjacency: Dict[int, List[Tuple[int, float]]] = field(default_factory=dict)
    narrow_profile: Dict[str, float] = field(default_factory=dict)
    lidar_yaw_offset_deg: float = 0.0


def _resolve_graph_path() -> FilePath:
    env_path = os.environ.get("HERO_LOCAL_GRAPH")
    if env_path:
        return FilePath(env_path)
    try:
        share = get_package_share_directory("hero")
        return FilePath(share) / "config" / "local_graph.json"
    except Exception:
        return FilePath(__file__).resolve().parents[3] / "config" / "local_graph.json"


def _use_graph_path() -> bool:
    return os.environ.get("HERO_USE_GRAPH_PATH", "true").lower() in (
        "1", "true", "yes", "on",
    )


def _yaw_to_quat(yaw: float) -> Tuple[float, float]:
    half = yaw / 2.0
    return math.sin(half), math.cos(half)


def _yaw_from_pose(pose: PoseStamped) -> float:
    q = pose.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _latched_qos(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


def _edge_bidirectional(raw: dict) -> bool:
    if "bidirectional" in raw:
        return bool(raw.get("bidirectional"))
    direction = str(raw.get("direction", "both")).lower()
    return direction in ("both", "bidirectional", "two_way", "2way", "undirected")


def _shortest_path(
    adj: Dict[int, List[Tuple[int, float]]],
    start_id: int,
    goal_id: int,
    no_pass_through: frozenset = frozenset(),
) -> List[int]:
    """no_pass_through 노드는 goal 일 때만 들어간다(start 는 이미 그 위이므로 허용)."""
    if start_id == goal_id:
        return [start_id]
    parent: Dict[int, Optional[int]] = {start_id: None}
    distance: Dict[int, float] = {start_id: 0.0}
    queue: List[Tuple[float, int]] = [(0.0, start_id)]
    while queue:
        current_distance, current = heapq.heappop(queue)
        if current == goal_id:
            break
        if current_distance > distance.get(current, math.inf):
            continue
        for neighbor, edge_length in adj.get(current, ()):
            if neighbor in no_pass_through and neighbor != goal_id:
                continue
            new_distance = current_distance + max(edge_length, 0.001)
            if new_distance >= distance.get(neighbor, math.inf):
                continue
            parent[neighbor] = current
            distance[neighbor] = new_distance
            heapq.heappush(queue, (new_distance, neighbor))
    if goal_id not in parent:
        return []
    path = [goal_id]
    while path[-1] != start_id:
        path.append(parent[path[-1]])  # type: ignore[arg-type]
    path.reverse()
    return path


class LocalNavBridge(Node):
    def __init__(self) -> None:
        super().__init__("simple_nav2_navigation")

        self.graph_path = _resolve_graph_path()
        self.graph = GraphData()
        self._graph_mtime: float = 0.0
        self._reload_graph(force=True)

        self.declare_parameter("graph_reload_sec", GRAPH_RELOAD_SEC)
        reload_sec = float(self.get_parameter("graph_reload_sec").value)
        self.create_timer(max(reload_sec, 0.5), self._maybe_reload_graph)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "navigation_state", 10)
        self.current_goal_pub = self.create_publisher(String, "current_goal", 10)
        self.message_pub = self.create_publisher(String, "navigation_message", 10)
        self.route_path_pub = self.create_publisher(Path, "route_path", _latched_qos())
        self.speed_limit_pub = self.create_publisher(SpeedLimit, "speed_limit", _latched_qos())
        self.robot_work_required_pub = self.create_publisher(
            Bool, "robot_arm/work_required", _latched_qos()
        )
        self.robot_work_done_pub = self.create_publisher(
            Bool, "robot_arm/work_done", _latched_qos()
        )
        self.robot_work_job_pub = self.create_publisher(
            String, "robot_arm/work_job", _latched_qos()
        )
        self.obstacle_zone_profile_pub = self.create_publisher(
            String, "obstacle_zone_profile", _latched_qos()
        )

        self.create_subscription(String, "goal_node", self._on_goal_node, 10)
        self.create_subscription(
            Bool, "localization_ready", self._on_localization_ready, _latched_qos()
        )
        self.create_subscription(Empty, "navigation_cancel", self._on_cancel, 10)
        self.create_subscription(Empty, "navigation_reset", self._on_reset, 10)
        self.create_subscription(
            Bool, "emergency_stop", self._on_emergency_stop, _latched_qos()
        )
        # 전방 장애물 게이트 상태. 장애물로 멈춘 시간은 주행 타임아웃에서 제외해
        # "실패 -> 홈복귀"로 번지지 않게 하고, 장애물이 사라지면 같은 경로로 재개.
        self.create_subscription(
            Bool, "front_obstacle_blocked", self._on_obstacle_blocked, 10
        )
        # 물리 비상정지(크레비스 DI). HMI 의 emergency_stop 과 달리 미션을
        # 취소하지 않고 장애물 차단과 똑같이 "대기 후 같은 구간 재전송" 으로
        # 다룬다. 버튼을 떼면 하던 작업을 그대로 이어가야 하기 때문이다.
        self.create_subscription(
            Bool, "io/estop_engaged", self._on_io_estop, _latched_qos()
        )
        # 위치 점수 일시정지. emergency_stop 처럼 미션을 취소하면 call_manager 가
        # home 으로 보내므로, 장애물과 같이 같은 구간을 유지한 채 멈춘다.
        self.create_subscription(
            Bool, "localization_hold", self._on_localization_hold, _latched_qos()
        )
        # 수동 운전 중에는 미션을 유지한 채 멈춘다. 자동으로 돌아와도 사람이
        # 옮겨 놓은 자리에서 바로 출발하지 않고 /navigation_resume 을 기다린다.
        self.create_subscription(
            String, "drive_mode", self._on_drive_mode, _latched_qos()
        )
        self.create_subscription(
            Empty, "navigation_resume", self._on_resume, 10
        )
        self.resume_pending_pub = self.create_publisher(
            Bool, "navigation_resume_pending", _latched_qos()
        )

        self.follow_client = ActionClient(self, FollowPath, "follow_path")
        self._estop_active = False
        self._estop_time = 0.0
        self._manual_mode = False
        self._resume_pending = False
        self._manual_time = 0.0
        self._goal_lock = threading.Lock()
        self._current_goal_handle = None
        self._nav_thread: Optional[threading.Thread] = None
        # 주행(스레드)마다 취소 이벤트를 따로 둔다. 새 목적지가 와도 이전 주행의
        # 취소 상태는 그대로 남아, 늦게 깨어난 이전 스레드가 경로를 이어가지 않는다.
        self._run_cancel = threading.Event()
        self._run_local = threading.local()
        self._last_cancel_time = 0.0
        self._active_goal_name = ""
        # 마지막으로 도착한 목적지. 다음 호출은 이 노드에서 출발한다.
        self._last_arrived_name = ""
        # 주행을 시작했지만 목적지에 도착하지 못한 상태(취소·실패·주행 중).
        self._route_interrupted = False
        self._obstacle_blocked = False
        self._obstacle_blocked_time = 0.0
        self._io_estop_engaged = False
        self._io_estop_time = 0.0
        self._localization_hold = False
        self._localization_hold_time = 0.0
        self._localization_ready = False
        self._last_controller_restart = 0.0
        self._controller_state_client = None
        self._controller_change_client = None
        self._nav_state = "idle"
        self._nav_message = ""

        # 로봇 작업(다관절 팔) 연동. robot_work 노드 도착 시 브리지
        # (vision_robot_bridge)의 trigger_robot_work 서비스를 호출하고 완료를 기다린다.
        self.declare_parameter("robot_work_enabled", True)
        self.declare_parameter("robot_work_service", "trigger_robot_work")
        self.declare_parameter("robot_work_service_wait_sec", 15.0)
        self.declare_parameter("robot_work_timeout_sec", 300.0)
        self._robot_work_enabled = bool(self.get_parameter("robot_work_enabled").value)
        self._robot_work_service_wait = float(
            self.get_parameter("robot_work_service_wait_sec").value
        )
        self._robot_work_timeout = float(
            self.get_parameter("robot_work_timeout_sec").value
        )
        self._robot_work_active = False
        self._work_required = False
        self._work_done = True
        service_name = str(self.get_parameter("robot_work_service").value)
        self._robot_work_client = self.create_client(Trigger, service_name)
        self._publish_robot_work_flags(required=False, done=True)
        self._publish_robot_work_job("")

        # 노드별 속도 제한 상태. 주행 중인 경로(노드열)와 저속 모드를 기억해 두고,
        # 타이머에서 "방금 지나친 노드"의 max_vel 을 SpeedLimit 으로 실시간 반영한다.
        self._active_route_nodes: List[GraphNode] = []
        self._active_slow_mode = False
        self._last_speed_limit = -1.0
        self._narrow_zone_active = False
        self._zone_triggered_node_ids = set()
        self._publish_obstacle_zone_profile(False, "startup")
        self.resume_pending_pub.publish(Bool(data=False))
        # 출발 선속도 완만 상승(ramp) 상태. _begin_speed_ramp() 로 시작하고,
        # _update_dynamic_speed_limit() 타이머가 진행/종료를 처리한다.
        self._ramp_active = False
        self._ramp_start_time = 0.0
        self.create_timer(0.2, self._update_dynamic_speed_limit)

        self._set_state("idle", "ready")

        self.get_logger().info(f"local_graph: {self.graph_path}")
        self.get_logger().info(
            f"destinations ({len(self.graph.nodes_by_name)}): "
            f"{sorted(self.graph.nodes_by_name.keys())}"
        )
        self.get_logger().info(
            f"graph_path_mode: {'on' if _use_graph_path() else 'off (direct)'}"
        )

    # ------------------------------------------------------------------
    # Status
    # ------------------------------------------------------------------
    def _set_state(self, state: str, message: str = "") -> None:
        run_cancel = getattr(self._run_local, "cancel", None)
        if run_cancel is not None and run_cancel.is_set():
            # 취소된 주행 스레드가 뒤늦게 내는 상태(failed/arrived 등)는 버린다.
            self.get_logger().info(f"stale state from canceled route dropped: {state}")
            return
        self._nav_state = state
        self._nav_message = message
        state_msg = String()
        state_msg.data = state
        self.state_pub.publish(state_msg)

        goal_msg = String()
        goal_msg.data = self._active_goal_name if state == "navigating" else ""
        self.current_goal_pub.publish(goal_msg)

        if message:
            msg = String()
            msg.data = message
            self.message_pub.publish(msg)

        self.get_logger().info(f"[{state}] {message}" if message else f"[{state}]")

    def _publish_robot_work_flags(self, required: bool, done: bool) -> None:
        self._work_required = required
        self._work_done = done
        req = Bool()
        req.data = required
        self.robot_work_required_pub.publish(req)
        fin = Bool()
        fin.data = done
        self.robot_work_done_pub.publish(fin)

    def _publish_robot_work_job(self, job: str) -> None:
        msg = String()
        msg.data = job
        self.robot_work_job_pub.publish(msg)

    # ------------------------------------------------------------------
    # Graph
    # ------------------------------------------------------------------
    def _reload_graph(self, force: bool = False) -> bool:
        try:
            mtime = self.graph_path.stat().st_mtime
        except OSError as exc:
            self.get_logger().warn(f"local_graph missing: {exc}")
            return False

        if not force and mtime == self._graph_mtime:
            return False

        try:
            with self.graph_path.open("r") as f:
                data = json.load(f)
        except Exception as exc:
            self.get_logger().warn(f"local_graph load failed: {exc}")
            return False

        nodes_by_name: Dict[str, GraphNode] = {}
        nodes_by_id: Dict[int, GraphNode] = {}
        for raw in data.get("nodes", []):
            name = str(raw.get("name", "")).strip()
            if not name:
                continue
            try:
                node = GraphNode(
                    id=int(raw.get("id", 0)),
                    name=name,
                    x=float(raw.get("x", 0.0)),
                    y=float(raw.get("y", 0.0)),
                    yaw=float(raw.get("yaw", 0.0)),
                    max_vel=float(raw.get("max_vel", 0.0) or 0.0),
                    wait_sec=max(0.0, float(raw.get("wait_sec", 0.0) or 0.0)),
                    robot_work=bool(raw.get("robot_work", False)),
                    work_job=str(raw.get("work_job", "") or "").strip(),
                    stop_turn=bool(raw.get("stop_turn", False)),
                    narrow_zone=str(raw.get("narrow_zone", "") or "").strip().lower(),
                    node_type=str(raw.get("type", "waypoint") or "waypoint").strip().lower(),
                    dest_only=bool(raw.get("dest_only", False)),
                )
            except (TypeError, ValueError) as exc:
                self.get_logger().warn(f"skip node '{name}': {exc}")
                continue
            nodes_by_name[name] = node
            nodes_by_id[node.id] = node

        adjacency: Dict[int, List[Tuple[int, float]]] = {nid: [] for nid in nodes_by_id}
        for raw in data.get("edges", []):
            try:
                a = int(raw.get("from_node_id"))
                b = int(raw.get("to_node_id"))
            except (TypeError, ValueError):
                continue
            if a in adjacency and b in nodes_by_id:
                # length 는 항상 현재 노드 좌표에서 다시 계산한다. HMI 가 노드 좌표만
                # 바꾸고 엣지 length 를 갱신하지 않으면 저장된 length 가 실제와
                # 달라져 다익스트라가 엉뚱한 경로를 고를 수 있으므로 신뢰하지 않는다.
                from_node = nodes_by_id[a]
                to_node = nodes_by_id[b]
                edge_length = math.hypot(
                    from_node.x - to_node.x, from_node.y - to_node.y
                )
                adjacency[a].append((b, edge_length))
                if _edge_bidirectional(raw) and b in adjacency:
                    adjacency[b].append((a, edge_length))

        profile = data.get("obstacle_zone_profiles", {})
        narrow_raw = profile.get("narrow", {}) if isinstance(profile, dict) else {}
        narrow_profile: Dict[str, float] = {}
        try:
            stop_distance = float(narrow_raw.get("stop_distance_m", 0.40))
            clear_distance = float(narrow_raw.get("clear_distance_m", 0.50))
            front_angle = float(narrow_raw.get("front_angle_deg", 35.0))
            if stop_distance <= 0.0 or clear_distance < stop_distance:
                raise ValueError("invalid stop/clear distance")
            if front_angle <= 0.0 or front_angle > 180.0:
                raise ValueError("invalid front angle")
            narrow_profile = {
                "stop_distance_m": stop_distance,
                "clear_distance_m": clear_distance,
                "front_angle_deg": front_angle,
            }
        except (TypeError, ValueError) as exc:
            self.get_logger().warn(
                f"invalid obstacle narrow profile; using safe defaults: {exc}"
            )
            narrow_profile = {
                "stop_distance_m": 0.40,
                "clear_distance_m": 0.50,
                "front_angle_deg": 35.0,
            }

        try:
            lidar_yaw_offset_deg = float(
                data.get("obstacle_lidar_yaw_offset_deg", 0.0)
            )
            if not -180.0 <= lidar_yaw_offset_deg <= 180.0:
                raise ValueError("must be in [-180, 180]")
        except (TypeError, ValueError) as exc:
            self.get_logger().warn(f"invalid lidar yaw offset; using 0 deg: {exc}")
            lidar_yaw_offset_deg = 0.0

        self.graph = GraphData(
            nodes_by_name,
            nodes_by_id,
            adjacency,
            narrow_profile,
            lidar_yaw_offset_deg,
        )
        self._graph_mtime = mtime
        directed_links = sum(len(v) for v in adjacency.values())
        self.get_logger().info(
            f"graph reloaded: {len(nodes_by_name)} nodes, "
            f"{len(data.get('edges', []) or [])} edges, {directed_links} directed links"
        )
        if hasattr(self, "obstacle_zone_profile_pub") and hasattr(
            self, "_narrow_zone_active"
        ):
            self._publish_obstacle_zone_profile(
                self._narrow_zone_active, "graph settings reload"
            )
        return True

    def _maybe_reload_graph(self) -> None:
        self._reload_graph(force=False)

    def _nearest_node_id(self, x: float, y: float) -> Optional[int]:
        best_id: Optional[int] = None
        best_dist = NEAREST_NODE_MAX_M
        for node in self.graph.nodes_by_id.values():
            dist = math.hypot(node.x - x, node.y - y)
            if dist < best_dist:
                best_dist = dist
                best_id = node.id
        return best_id

    def _departure_node(self, x: float, y: float) -> Optional[GraphNode]:
        """로봇이 서 있는 출발 노드. 없으면(엣지 중간에서 재출발) None.

        마지막 도착 노드가 WAYPOINT_ARRIVE_M 안이면 그 노드다. 도착 기록이 맞지
        않으면, 주행이 끊긴 상태가 아닐 때만(기동 직후·수동 이동 후) 가장 가까운
        정거장(waypoint 가 아닌 노드)을 쓴다. 주행 중간에 끊긴 경우는 엣지 기준
        재출발 로직이 맡는다.
        """
        last = self.graph.nodes_by_name.get(self._last_arrived_name)
        if (
            last is not None
            and math.hypot(last.x - x, last.y - y) <= WAYPOINT_ARRIVE_M
        ):
            return last
        if self._route_interrupted:
            return None
        best: Optional[GraphNode] = None
        best_dist = WAYPOINT_ARRIVE_M
        for node in self.graph.nodes_by_id.values():
            if node.node_type == "waypoint":
                continue
            dist = math.hypot(node.x - x, node.y - y)
            if dist <= best_dist:
                best_dist = dist
                best = node
        return best

    def _edges_under_robot(
        self, x: float, y: float
    ) -> List[Tuple[GraphNode, GraphNode, float, float]]:
        """로봇이 올라 있는 티칭 엣지. (시작노드, 끝노드, t, 횡거리).

        t 는 시작→끝 진행률(0~1). 선분 밖이거나 옆으로 0.6m 를 넘으면 제외한다.
        단방향은 그 방향만, 양방향은 두 방향이 모두 후보가 된다.
        """
        found: List[Tuple[float, GraphNode, GraphNode, float]] = []
        for src_id, neighbors in self.graph.adjacency.items():
            src = self.graph.nodes_by_id.get(src_id)
            if src is None:
                continue
            for dst_id, _length in neighbors:
                dst = self.graph.nodes_by_id.get(dst_id)
                if dst is None:
                    continue
                t, lateral, _, _ = self._project_point_on_segment(
                    x, y, src.x, src.y, dst.x, dst.y
                )
                if t < 0.0 or t > 1.0 or lateral > MAX_OFF_EDGE_M:
                    continue
                found.append((lateral, src, dst, t))
        found.sort(key=lambda item: item[0])
        return [(src, dst, t, lateral) for lateral, src, dst, t in found]

    def _path_along_edge(
        self, src: GraphNode, dst: GraphNode, target: GraphNode
    ) -> List[int]:
        """src→dst 를 끝까지 간 다음 target 까지 가는 노드 id.

        뒤에 있는 src 로 후진하지 않는다. 단방향이면 이 방향만 존재한다.
        """
        if dst.id == target.id:
            return [src.id, dst.id]
        tail = self._graph_route(dst.id, target.id)
        if not tail:
            return []
        return [src.id] + tail

    def _graph_route(self, start_id: int, goal_id: int) -> List[int]:
        """경유 금지(dest_only) 노드를 지나지 않는 최단경로. 없을 때만 관통을 허용한다."""
        blocked = frozenset(
            nid for nid, node in self.graph.nodes_by_id.items()
            if node.dest_only
        )
        path = _shortest_path(self.graph.adjacency, start_id, goal_id, blocked)
        if path:
            return path
        path = _shortest_path(self.graph.adjacency, start_id, goal_id)
        if path:
            through = [
                self.graph.nodes_by_id[nid].name
                for nid in path[1:-1] if nid in blocked
            ]
            self.get_logger().warn(
                f"no route avoiding dest_only nodes; passing through {through} "
                "(add a bypass edge to avoid this)"
            )
        return path

    def _route_resume_cost(
        self, path_ids: List[int], x: float, y: float
    ) -> float:
        if len(path_ids) < 2:
            node = self.graph.nodes_by_id[path_ids[0]]
            return math.hypot(node.x - x, node.y - y)
        src = self.graph.nodes_by_id[path_ids[0]]
        dst = self.graph.nodes_by_id[path_ids[1]]
        _t, _lat, qx, qy = self._project_point_on_segment(
            x, y, src.x, src.y, dst.x, dst.y
        )
        cost = math.hypot(dst.x - qx, dst.y - qy)
        for left_id, right_id in zip(path_ids[1:-1], path_ids[2:]):
            left = self.graph.nodes_by_id[left_id]
            right = self.graph.nodes_by_id[right_id]
            cost += math.hypot(right.x - left.x, right.y - left.y)
        return cost

    def _waypoints_from_ids(
        self, path_ids: List[int], target: GraphNode
    ) -> List[GraphNode]:
        waypoints = [
            self.graph.nodes_by_id[nid]
            for nid in path_ids
            if nid in self.graph.nodes_by_id
        ]
        if not waypoints or waypoints[-1].name != target.name:
            waypoints.append(target)
        return waypoints

    def _plan_waypoints(self, target: GraphNode) -> List[GraphNode]:
        if not _use_graph_path():
            return [target]
        if not self.graph.adjacency:
            self.get_logger().error("graph empty; refuse to move (no edges)")
            return []

        pose = self._lookup_pose()
        if pose is None:
            self.get_logger().error("TF unavailable; refuse to move")
            return []
        px = pose.pose.position.x
        py = pose.pose.position.y

        # 정거장에 서 있으면 그 노드에서 연결된 엣지로만 출발한다. 옆을 지나는
        # 다른 경로의 엣지나 좌표가 겹친 노드로 출발하면 엉뚱한 경로를 탄다.
        origin = self._departure_node(px, py)
        if origin is not None:
            path_ids = self._graph_route(origin.id, target.id)
            if path_ids:
                waypoints = self._waypoints_from_ids(path_ids, target)
                names = " -> ".join(node.name for node in waypoints)
                self.get_logger().info(
                    f"depart from node {origin.name}: {names}"
                )
                return waypoints
            self.get_logger().warn(
                f"no graph path from node {origin.name} -> {target.name}; "
                "trying edges under robot"
            )

        # 엣지 위에 있으면 가까운 노드가 아니라 그 엣지를 첫 구간으로 쓴다.
        # 단방향에서 앞 노드가 더 가까워도 뒤로 돌아가지 않고 앞으로 이어 간다.
        best_ids: Optional[List[int]] = None
        best_cost = math.inf
        best_edge = ""
        for src, dst, _t, _lat in self._edges_under_robot(px, py):
            path_ids = self._path_along_edge(src, dst, target)
            if not path_ids:
                continue
            cost = self._route_resume_cost(path_ids, px, py)
            if cost < best_cost:
                best_cost = cost
                best_ids = path_ids
                best_edge = f"{src.name}->{dst.name}"
        if best_ids:
            waypoints = self._waypoints_from_ids(best_ids, target)
            names = " -> ".join(node.name for node in waypoints)
            self.get_logger().info(f"resume on edge {best_edge}: {names}")
            return waypoints

        start_id = self._nearest_node_id(px, py)
        if start_id is None:
            self.get_logger().error(
                "no graph node within "
                f"{NEAREST_NODE_MAX_M:.1f}m; refuse to move (off-graph)"
            )
            return []

        path_ids = self._graph_route(start_id, target.id)
        if not path_ids:
            self.get_logger().error(
                f"no graph path {start_id} -> {target.id}; refuse to move"
            )
            return []

        waypoints = self._waypoints_from_ids(path_ids, target)
        if len(waypoints) > 1:
            names = " -> ".join(n.name for n in waypoints)
            self.get_logger().info(f"graph route: {names}")
        return waypoints

    @staticmethod
    def _project_point_on_segment(
        px: float, py: float, ax: float, ay: float, bx: float, by: float
    ) -> Tuple[float, float, float, float]:
        """점 (px,py) 를 선분 a->b 에 투영한다.

        반환: (t, dist, qx, qy)
          t    : a->b 방향 파라미터(클램프 전, <0 이면 a 이전, >1 이면 b 이후)
          dist : 점에서 (클램프된) 선분까지의 최단거리
          qx,qy: 선분 위의 최근접점(클램프됨)
        """
        sx = bx - ax
        sy = by - ay
        seg_sq = sx * sx + sy * sy
        if seg_sq < 1e-9:
            return 0.0, math.hypot(px - ax, py - ay), ax, ay
        t = ((px - ax) * sx + (py - ay) * sy) / seg_sq
        tc = min(1.0, max(0.0, t))
        qx = ax + tc * sx
        qy = ay + tc * sy
        return t, math.hypot(px - qx, py - qy), qx, qy

    def _edge_already_passed(self, source: GraphNode, target: GraphNode) -> bool:
        """이 엣지(source->target)를 이미 통과했는지 판단한다.

        목표 노드에 충분히 가깝거나(WAYPOINT_ARRIVE_M), 엣지 위 투영이 끝점을
        넘어섰고(t>=1) 엣지 근처(횡오차<=MAX_OFF_EDGE_M)면 통과로 본다. 통과한
        엣지는 다시 주행하지 않고 건너뛴다.
        """
        pose = self._lookup_pose()
        if pose is None:
            return False
        px = pose.pose.position.x
        py = pose.pose.position.y
        if math.hypot(target.x - px, target.y - py) <= WAYPOINT_ARRIVE_M:
            return True
        t, dist_to_seg, _, _ = self._project_point_on_segment(
            px, py, source.x, source.y, target.x, target.y
        )
        return t >= 1.0 and dist_to_seg <= MAX_OFF_EDGE_M

    # ------------------------------------------------------------------
    # Taught-route path building
    # ------------------------------------------------------------------
    def _make_pose_stamped(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        qz, qw = _yaw_to_quat(yaw)
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def _split_route_at_stop_turns(
        self, waypoints: List[GraphNode]
    ) -> List[Tuple[List[GraphNode], Optional[float], Optional[float]]]:
        """Split a route at stop-turn nodes and nodes with an arrival wait.

        Each boundary segment ends with the incoming heading. After it
        succeeds, navi aligns to the outgoing heading, performs the configured
        wait, and only then sends the next driving segment.
        """
        if not waypoints:
            return []

        segments: List[
            Tuple[List[GraphNode], Optional[float], Optional[float]]
        ] = []
        start = 0
        for index in range(1, len(waypoints) - 1):
            corner = waypoints[index]
            if not corner.stop_turn and corner.wait_sec <= 0.0:
                continue
            previous = waypoints[index - 1]
            following = waypoints[index + 1]
            incoming_yaw = math.atan2(
                corner.y - previous.y, corner.x - previous.x
            )
            outgoing_yaw = math.atan2(
                following.y - corner.y, following.x - corner.x
            )
            segments.append(
                (waypoints[start:index + 1], incoming_yaw, outgoing_yaw)
            )
            # Include the corner in the next segment so its max_vel remains
            # the speed limit for the outgoing edge.
            start = index

        segments.append((waypoints[start:], None, None))
        return segments

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def _publish_omega(self, omega: float) -> None:
        twist = Twist()
        twist.angular.z = float(omega)
        self.cmd_vel_pub.publish(twist)

    def _align_to_edge(
        self, source: GraphNode, target: GraphNode, deadline: float
    ) -> bool:
        """엣지(source->target) 진행 방향으로 제자리 정렬한다.

        로봇의 현재 위치가 아니라 "티칭 엣지의 방향"을 기준으로 돌려, 회전이 끝나면
        곧장 엣지를 따라가게 한다(로봇 위치 기준으로 돌리면 엣지에서 벗어난 방향을
        향할 수 있다). 방향 오차가 SEGMENT_ALIGN_MIN_ANGLE 이하이거나 두 노드가
        사실상 같은 위치면 정렬을 건너뛴다.

        반환값: True=계속 진행 가능, False=취소/비상정지/타임아웃(호출부에서 return).
        """
        seg_len = math.hypot(target.x - source.x, target.y - source.y)
        if seg_len < 0.05:
            return True
        pose = self._lookup_pose()
        if pose is None:
            self._publish_zero_cmd_vel()
            self.get_logger().error(
                f"TF unavailable; refusing edge alignment {source.name}->{target.name}"
            )
            return False

        heading = math.atan2(target.y - source.y, target.x - source.x)
        error = self._normalize_angle(heading - _yaw_from_pose(pose))
        if abs(error) <= SEGMENT_ALIGN_MIN_ANGLE:
            return True

        self._set_state(
            "navigating", f"aligning to edge ({source.name} -> {target.name})"
        )
        result = self._rotate_in_place(
            heading, deadline, f"{source.name}->{target.name}"
        )
        if result is None:
            return False  # 취소/비상정지 (상태는 콜백에서 설정됨)
        if not result:
            self._set_state("failed", "edge alignment timed out")
            return False
        return True

    def _rotate_in_place(
        self,
        target_yaw: float,
        deadline: float,
        corner_name: str,
    ) -> Optional[bool]:
        """제자리에서 target_yaw 로 회전한다(navi 가 /cmd_vel 직접 구동).

        사다리꼴 프로파일: 시작은 ROTATE_ACCEL 로 서서히 올리고, 목표 근처에서는
        남은 각도로 정지 가능한 속도 sqrt(2*decel*남은각) 로 스스로 감속한다.
        최소 속도 하한이 없어 목표에서 좌우로 까딱거리는 진동이 없고, 오버슈트
        없이 멈춘다.

        반환값: True=정렬 완료, False=타임아웃, None=취소/비상정지.
        """
        period = 1.0 / ROTATE_CONTROL_HZ
        last_mag = 0.0
        settle = 0
        last_log = 0.0
        self.get_logger().info(
            f"in-place turn at '{corner_name}': navi is driving /cmd_vel "
            f"directly (target {math.degrees(target_yaw):.1f} deg)"
        )
        while rclpy.ok() and time.time() < deadline:
            if self._cancel_requested:
                self._publish_zero_cmd_vel()
                return None

            # 제자리 회전은 전진하지 않으므로 전방 장애물은 무시한다(게이트도 제자리
            # 회전은 통과시킨다). 비상정지/위치 정지/수동 전환이면 멈추고 풀릴 때까지 대기.
            if self._motion_held(include_obstacle=False):
                self._publish_zero_cmd_vel()
                last_mag = 0.0
                settle = 0
                # 위치 정지·물리 비상정지로 멈춰 있는 동안은 타임아웃으로
                # 실패로 미션을 끊지 않는다.
                if self._operator_hold or self._localization_paused:
                    deadline = time.time() + GOAL_TIMEOUT_SEC
                time.sleep(period)
                continue

            pose = self._lookup_pose()
            if pose is None:
                self._publish_zero_cmd_vel()
                last_mag = 0.0
                time.sleep(period)
                continue

            error = self._normalize_angle(target_yaw - _yaw_from_pose(pose))

            if abs(error) <= ROTATE_YAW_TOL:
                # 허용오차 안: 즉시 0 을 명령한다(저속 꼬리 제거). 목표까지는
                # ROTATE_MIN_VEL 로 결단력 있게 접근하다가 여기서 딱 멈추므로,
                # 모터 불감대 저속 구간(밀림 유발)을 우리가 명령하지 않는다.
                self._publish_zero_cmd_vel()
                last_mag = 0.0
                settle += 1
                if settle >= ROTATE_SETTLE_CYCLES:
                    return True
                time.sleep(period)
                continue

            settle = 0
            angle_to_go = abs(error) - ROTATE_YAW_TOL
            # 목표에서 멈추기 위한 감속 한계 속도.
            v_stop = math.sqrt(2.0 * ROTATE_DECEL * angle_to_go)
            # 가속 한계(위로 올릴 때만): 시작 급출발 방지.
            v_accel = last_mag + ROTATE_ACCEL * period
            mag = min(ROTATE_MAX_VEL, v_stop, v_accel)
            # 최소 회전 속도: 목표 근처에서 각속도가 모터 불감대로 떨어져 바퀴가
            # 깔끔히 안 돌고 앞뒤로 밀리는 것을 막는다. 감속 프로파일 + 정착 후
            # 즉시 종료가 있어 오버슈트/뱅뱅 진동은 생기지 않는다.
            mag = max(mag, ROTATE_MIN_VEL)
            last_mag = mag
            omega = math.copysign(mag, error)
            self._publish_omega(omega)

            now = time.time()
            if now - last_log > 1.0:
                last_log = now
                self.get_logger().info(
                    f"[navi turn '{corner_name}'] err={math.degrees(error):.1f} deg, "
                    f"omega={omega:.2f} rad/s"
                )
            time.sleep(period)

        self._publish_zero_cmd_vel()
        return None if self._cancel_requested else False

    def _build_route_path(
        self,
        waypoints: List[GraphNode],
        final_yaw_override: Optional[float] = None,
    ) -> Optional[Path]:
        """Interpolate the taught edges into a dense Path.

        Starts at the robot's current pose (short connector onto the first
        node), then follows every edge segment exactly. Each pose faces along
        its segment; the final pose uses the taught node yaw so the robot
        finishes aligned the way the station was taught.
        """
        current = self._lookup_pose()
        if current is None:
            return None

        points: List[Tuple[float, float]] = [
            (current.pose.position.x, current.pose.position.y)
        ]
        for node in waypoints:
            points.append((node.x, node.y))

        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()

        for (x0, y0), (x1, y1) in zip(points[:-1], points[1:]):
            seg_len = math.hypot(x1 - x0, y1 - y0)
            if seg_len < 1e-6:
                continue
            yaw = math.atan2(y1 - y0, x1 - x0)
            steps = max(int(seg_len / PATH_RESOLUTION_M), 1)
            for step in range(steps):
                t = step / steps
                path.poses.append(
                    self._make_pose_stamped(
                        x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, yaw
                    )
                )

        goal_node = waypoints[-1]
        final_yaw = (
            goal_node.yaw
            if final_yaw_override is None
            else final_yaw_override
        )
        path.poses.append(
            self._make_pose_stamped(goal_node.x, goal_node.y, final_yaw)
        )
        if len(path.poses) < 2:
            path.poses.insert(0, self._make_pose_stamped(
                points[0][0], points[0][1], final_yaw
            ))
        return path

    def _build_edge_path(
        self,
        source: GraphNode,
        target: GraphNode,
        final_yaw_override: Optional[float] = None,
    ) -> Tuple[Optional[Path], str]:
        """티칭 엣지(source->target) 한 개짜리 세그먼트 Path 를 만든다."""
        return self._build_segment_path([source, target], final_yaw_override)

    def _remaining_segment_nodes(
        self, nodes: List[GraphNode]
    ) -> List[GraphNode]:
        """이미 통과한 앞쪽 엣지를 건너뛴 뒤 남은 노드열을 반환한다."""
        if len(nodes) < 2:
            return list(nodes)
        start_idx = 0
        for i in range(len(nodes) - 1):
            if self._edge_already_passed(nodes[i], nodes[i + 1]):
                start_idx = i + 1
            else:
                break
        if start_idx < len(nodes) - 1:
            start_idx = self._edge_robot_is_on(nodes, start_idx)
        return nodes[start_idx:]

    def _edge_robot_is_on(self, nodes: List[GraphNode], start_idx: int) -> int:
        """앞에서부터 '통과' 판정이 끊긴 뒤, 로봇이 실제로 올라가 있는 엣지를 찾는다.

        장애물 대기 뒤 재전송처럼 세그먼트 중간에서 다시 경로를 만들 때, 로봇이
        첫 엣지 연장선 위에 있지 않으면 통과 판정이 거기서 멈춰 출발점부터의
        경로가 나간다. RPP 는 경로 앞부분 몇 m 안에서만 로봇을 찾으므로
        "Resulting plan has 0 poses" 로 계속 실패한다.
        """
        pose = self._lookup_pose()
        if pose is None:
            return start_idx
        px = pose.pose.position.x
        py = pose.pose.position.y

        def on_edge(i: int) -> bool:
            a, b = nodes[i], nodes[i + 1]
            t, dist, _, _ = self._project_point_on_segment(px, py, a.x, a.y, b.x, b.y)
            return dist <= MAX_OFF_EDGE_M and -0.05 <= t <= 1.0

        if on_edge(start_idx):
            return start_idx
        candidates = [i for i in range(start_idx + 1, len(nodes) - 1) if on_edge(i)]
        if not candidates:
            return start_idx
        q = pose.pose.orientation
        robot_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        for i in candidates:
            a, b = nodes[i], nodes[i + 1]
            if math.cos(math.atan2(b.y - a.y, b.x - a.x) - robot_yaw) > 0.0:
                return i
        return candidates[0]

    def _append_edge_poses(
        self, path: Path, x0: float, y0: float, x1: float, y1: float
    ) -> None:
        """선분 (x0,y0)->(x1,y1) 을 PATH_RESOLUTION_M 간격으로 path 에 추가."""
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if seg_len < 1e-6:
            return
        yaw = math.atan2(y1 - y0, x1 - x0)
        steps = max(int(seg_len / PATH_RESOLUTION_M), 1)
        for step in range(steps):
            t = step / steps
            path.poses.append(self._make_pose_stamped(
                x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, yaw
            ))
        path.poses.append(self._make_pose_stamped(x1, y1, yaw))

    @staticmethod
    def _inward_corner_fillet(
        a: Tuple[float, float],
        b: Tuple[float, float],
        c: Tuple[float, float],
        radius: float,
    ) -> Optional[Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float], float, float]]:
        """코너 b 를 안쪽 접원 호로 바꾼다.

        반환 (p1, p2, center, delta, radius). p1/p2 는 들어오는·나가는 직선
        위의 접점, center 는 꺾임 안쪽 중심, delta 는 부호 있는 회전각
        (양수=좌회전). 짧은 호만 성립하면 값을 주고, 아니면 None.
        """
        d1x, d1y = b[0] - a[0], b[1] - a[1]
        d2x, d2y = c[0] - b[0], c[1] - b[1]
        len1 = math.hypot(d1x, d1y)
        len2 = math.hypot(d2x, d2y)
        if len1 < 1e-3 or len2 < 1e-3 or radius <= 0.0:
            return None
        d1x, d1y = d1x / len1, d1y / len1
        d2x, d2y = d2x / len2, d2y / len2
        delta = math.atan2(d1x * d2y - d1y * d2x, d1x * d2x + d1y * d2y)
        if not (CORNER_FILLET_MIN_ANGLE < abs(delta) < CORNER_FILLET_MAX_ANGLE):
            return None
        half = abs(delta) * 0.5
        tan_half = math.tan(half)
        if tan_half < 1e-3:
            return None
        # 양쪽 엣지 끝 45% 안에 접점이 들어오게 반지름을 줄인다.
        # 이웃 코너 호와 접점이 겹치지 않는다.
        max_t = 0.45 * min(len1, len2)
        tangent = radius * tan_half
        used_radius = radius
        if tangent > max_t:
            used_radius = max_t / tan_half
            tangent = max_t
        if used_radius < 0.05:
            return None
        sign = 1.0 if delta > 0.0 else -1.0
        n1x, n1y = sign * -d1y, sign * d1x
        n2x, n2y = sign * -d2y, sign * d2x
        p1 = (b[0] - d1x * tangent, b[1] - d1y * tangent)
        p2 = (b[0] + d2x * tangent, b[1] + d2y * tangent)
        center = (p1[0] + n1x * used_radius, p1[1] + n1y * used_radius)
        center_check = (p2[0] + n2x * used_radius, p2[1] + n2y * used_radius)
        if math.hypot(center[0] - center_check[0], center[1] - center_check[1]) > 1e-3:
            return None
        a1 = math.atan2(p1[1] - center[1], p1[0] - center[0])
        a2 = math.atan2(p2[1] - center[1], p2[0] - center[0])
        sweep = math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))
        # 부호가 회전각과 반대면 긴 호(바깥쪽)다. 그 경우는 넣지 않는다.
        if sweep * delta <= 0.0:
            return None
        return p1, p2, center, delta, used_radius

    def _append_inward_arc(
        self,
        path: Path,
        center: Tuple[float, float],
        p1: Tuple[float, float],
        p2: Tuple[float, float],
        delta: float,
        radius: float,
    ) -> None:
        """접점 p1 에서 p2 까지 안쪽 짧은 호를 넣는다. p2 는 다음 직선이 시작한다."""
        a1 = math.atan2(p1[1] - center[1], p1[0] - center[0])
        a2 = math.atan2(p2[1] - center[1], p2[0] - center[0])
        sweep = math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))
        if sweep * delta <= 0.0:
            return
        arc_len = abs(sweep) * radius
        steps = max(int(math.ceil(arc_len / PATH_RESOLUTION_M)), 1)
        heading_offset = math.pi / 2.0 if delta > 0.0 else -math.pi / 2.0
        for step in range(1, steps):
            ang = a1 + sweep * (step / steps)
            x = center[0] + radius * math.cos(ang)
            y = center[1] + radius * math.sin(ang)
            path.poses.append(self._make_pose_stamped(x, y, ang + heading_offset))

    def _build_segment_path(
        self,
        nodes: List[GraphNode],
        final_yaw_override: Optional[float] = None,
    ) -> Tuple[Optional[Path], str]:
        """stop_turn 사이 세그먼트의 연속 티칭 엣지를 하나의 Path 로 이어 붙인다.

        중간 노드(stop_turn 아님)에서는 멈추지 않도록 FollowPath 를 한 번만 보낸다.
        꺾임은 직선 바깥으로 부푸는 원 대신, 두 엣지에 접하는 안쪽 호로 잇는다.
        로봇이 티칭 엣지에서 MAX_OFF_EDGE_M 이상 벗어나면 (None, "off_edge").

        이미 통과한 앞쪽 엣지는 건너뛰고, 현재 위치의 첫 남은 엣지 투영점에서
        시작한다. 반환 status: "ok" | "tf" | "off_edge" | "done"(남은 주행 없음).
        """
        remaining = self._remaining_segment_nodes(nodes)
        if len(remaining) < 2:
            if remaining and self._edge_already_passed(remaining[0], remaining[0]):
                return None, "done"
            if len(remaining) == 1:
                only = remaining[0]
                current = self._lookup_pose()
                if current is None:
                    return None, "tf"
                px = current.pose.position.x
                py = current.pose.position.y
                if math.hypot(only.x - px, only.y - py) > MAX_OFF_EDGE_M:
                    return None, "off_edge"
                final_yaw = (
                    only.yaw
                    if final_yaw_override is None
                    else final_yaw_override
                )
                path = Path()
                path.header.frame_id = "map"
                path.header.stamp = self.get_clock().now().to_msg()
                path.poses.append(
                    self._make_pose_stamped(only.x, only.y, final_yaw)
                )
                path.poses.append(
                    self._make_pose_stamped(only.x, only.y, final_yaw)
                )
                return path, "ok"
            return None, "done"

        current = self._lookup_pose()
        if current is None:
            return None, "tf"
        px = current.pose.position.x
        py = current.pose.position.y

        min_dist = math.inf
        for a, b in zip(remaining[:-1], remaining[1:]):
            _, dist, _, _ = self._project_point_on_segment(
                px, py, a.x, a.y, b.x, b.y
            )
            if dist < min_dist:
                min_dist = dist
        if min_dist > MAX_OFF_EDGE_M:
            return None, "off_edge"

        goal_node = remaining[-1]
        final_yaw = (
            goal_node.yaw if final_yaw_override is None else final_yaw_override
        )

        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()

        a0, b0 = remaining[0], remaining[1]
        _, _, qx, qy = self._project_point_on_segment(
            px, py, a0.x, a0.y, b0.x, b0.y
        )
        points: List[Tuple[float, float]] = [(qx, qy)]
        for node in remaining[1:]:
            points.append((node.x, node.y))

        cursor = points[0]
        for index in range(1, len(points) - 1):
            fillet = self._inward_corner_fillet(
                cursor, points[index], points[index + 1], CORNER_FILLET_RADIUS_M
            )
            if fillet is None:
                self._append_edge_poses(
                    path, cursor[0], cursor[1], points[index][0], points[index][1]
                )
                cursor = points[index]
                continue
            p1, p2, center, delta, radius = fillet
            self._append_edge_poses(path, cursor[0], cursor[1], p1[0], p1[1])
            self._append_inward_arc(path, center, p1, p2, delta, radius)
            cursor = p2
        self._append_edge_poses(
            path, cursor[0], cursor[1], points[-1][0], points[-1][1]
        )

        if path.poses:
            path.poses[-1] = self._make_pose_stamped(
                goal_node.x, goal_node.y, final_yaw
            )
        else:
            path.poses.append(
                self._make_pose_stamped(goal_node.x, goal_node.y, final_yaw)
            )
            path.poses.append(
                self._make_pose_stamped(goal_node.x, goal_node.y, final_yaw)
            )
        if len(path.poses) < 2:
            path.poses.insert(0, self._make_pose_stamped(qx, qy, final_yaw))
        return path, "ok"

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def _publish_zero_cmd_vel(self) -> None:
        self.cmd_vel_pub.publish(Twist())

    def _publish_speed_limit_value(self, value: float) -> None:
        """Cap controller speed via Nav2's speed_limit topic (0.0 = no limit)."""
        msg = SpeedLimit()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = max(value, 0.0)
        self.speed_limit_pub.publish(msg)
        self._last_speed_limit = max(value, 0.0)

    @staticmethod
    def _effective_limit(node_vel: float, slow: bool) -> float:
        """현재 노드 제한과 전역 저속 모드를 합쳐 최종 속도 상한을 구한다.

        0.0 은 "제한 없음(무한대)"이므로 후보에서 제외하고, 후보가 없으면 0.0
        (제한 없음)을 돌려준다. 후보가 있으면 그중 가장 낮은 값을 적용한다.
        """
        candidates: List[float] = []
        if node_vel and node_vel > 0.0:
            candidates.append(node_vel)
        if slow:
            candidates.append(NAV_SLOW_MAX_VEL_X)
        return min(candidates) if candidates else 0.0

    def _current_segment_speed(self, nodes: List[GraphNode]) -> float:
        """로봇이 현재 달리는 구간의 "출발 노드"(방금 지나친 노드) 속도를 구한다.

        경로 노드열에서 연속한 두 노드 구간마다 로봇 위치를 투영해, 횡방향
        거리가 가장 가까운 구간을 "현재 달리는 구간"으로 본다. 그 구간의 시작
        노드를 방금 지나친 것으로 보고 그 노드의 max_vel 을 적용한다.
        """
        if not nodes:
            return 0.0
        if len(nodes) == 1:
            return nodes[0].max_vel

        # 타이머(executor 콜백)에서 호출되므로 비블로킹으로 조회한다.
        pose = self._lookup_pose(timeout_sec=0.0)
        if pose is None:
            return 0.0
        rx = pose.pose.position.x
        ry = pose.pose.position.y

        best_lateral = math.inf
        best_from = nodes[0]
        for a, b in zip(nodes[:-1], nodes[1:]):
            sx = b.x - a.x
            sy = b.y - a.y
            seg_sq = sx * sx + sy * sy
            if seg_sq < 1e-9:
                continue
            t = ((rx - a.x) * sx + (ry - a.y) * sy) / seg_sq
            tc = min(1.0, max(0.0, t))
            cx = a.x + tc * sx
            cy = a.y + tc * sy
            lateral = math.hypot(rx - cx, ry - cy)
            if lateral < best_lateral:
                best_lateral = lateral
                best_from = a
        return best_from.max_vel

    def _publish_obstacle_zone_profile(self, narrow: bool, node_name: str) -> None:
        payload = {
            "mode": "narrow" if narrow else "normal",
            "lidar_yaw_offset_deg": self.graph.lidar_yaw_offset_deg,
        }
        if narrow:
            payload.update(self.graph.narrow_profile)
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.obstacle_zone_profile_pub.publish(msg)
        self.get_logger().warn(
            f"obstacle zone {'NARROW ON' if narrow else 'NORMAL (OFF)'} "
            f"at node '{node_name}'"
        )

    def _apply_zone_marker(self, node: GraphNode) -> None:
        marker = node.narrow_zone
        if marker not in ("on", "off"):
            return
        self._zone_triggered_node_ids.add(node.id)
        narrow = marker == "on"
        if narrow == self._narrow_zone_active:
            return
        self._narrow_zone_active = narrow
        self._publish_obstacle_zone_profile(narrow, node.name)

    def _update_zone_markers(self) -> None:
        """활성 경로의 ON/OFF 노드 근접 도착을 감지해 구역 설정을 유지 전환한다."""
        nodes = self._active_route_nodes
        if not nodes:
            return
        pose = self._lookup_pose(timeout_sec=0.0)
        if pose is None:
            return
        rx = pose.pose.position.x
        ry = pose.pose.position.y
        for node in nodes:
            if (
                node.id not in self._zone_triggered_node_ids
                and node.narrow_zone in ("on", "off")
                and math.hypot(rx - node.x, ry - node.y) <= ZONE_MARKER_REACH_M
            ):
                self._apply_zone_marker(node)

    def _settle_dwell(self) -> None:
        """직진 시작 직전 짧게 완전 정지시켜 회전 잔여 각속도를 죽인다.

        제자리 회전/정렬은 목표 근처에서 0 을 명령하며 끝나지만, 로봇에는 아직
        약간의 각속도(관성)가 남아 있을 수 있다. 그대로 바로 전진하면 출발 순간
        좌우로 휘청(fishtail)이므로, 여기서 잠시 0 을 유지해 완전히 멈춘 뒤 출발한다.
        """
        end = time.time() + DEPART_SETTLE_SEC
        while rclpy.ok() and time.time() < end:
            if self._cancel_requested:
                return
            self._publish_zero_cmd_vel()
            time.sleep(0.05)

    def _wait_at_node(self, node: GraphNode) -> bool:
        """노드 도착 후 설정 시간 동안 완전히 정지한다.

        물리 비상정지/장애물 차단 중인 시간은 대기시간에서 제외한다. 해제 직후
        안전 게이트 유예시간까지 지난 뒤 남은 대기시간을 다시 센다.
        """
        remaining = max(0.0, node.wait_sec)
        if remaining <= 0.0:
            return True

        self._set_state(
            "navigating",
            f"waiting {remaining:.1f}s at {node.name}",
        )
        self.get_logger().info(
            f"arrival wait at '{node.name}': {remaining:.1f}s"
        )
        previous = time.monotonic()
        while rclpy.ok() and remaining > 0.0:
            if self._cancel_requested:
                self._publish_zero_cmd_vel()
                return False
            now = time.monotonic()
            if not self._motion_held():
                remaining -= now - previous
            previous = now
            self._publish_zero_cmd_vel()
            time.sleep(0.05)

        self._publish_zero_cmd_vel()
        self.get_logger().info(f"arrival wait complete at '{node.name}'")
        return True

    def _depart_straight(self, yaw: float, label: str) -> bool:
        """stop_turn 직후 angular=0 순수 직진으로 짧게 출발한다.

        FollowPath(RPP)에 바로 넘기면 저속에서 경로 횡오차·lookahead 때문에
        각속도를 과하게 물어 좌/우로 돌았다가 복귀하는 느낌이 난다. 여기서는
        navi 가 linear 만 발행해 엣지 방향으로 안정적으로 붙인 뒤 RPP 에 넘긴다.

        반환: True=구간 완료, False=취소/비상정지.
        """
        period = 1.0 / ROTATE_CONTROL_HZ
        end = time.time() + DEPART_STRAIGHT_SEC
        twist = Twist()
        twist.linear.x = DEPART_STRAIGHT_VEL
        twist.angular.z = 0.0
        self.get_logger().info(
            f"post-turn straight depart at '{label}': "
            f"{DEPART_STRAIGHT_SEC:.1f}s @ {DEPART_STRAIGHT_VEL:.2f} m/s "
            f"(angular=0, heading {math.degrees(yaw):.1f} deg)"
        )
        self._set_state(
            "navigating",
            f"straight depart after stop-turn at {label}",
        )
        while rclpy.ok() and time.time() < end:
            if self._cancel_requested:
                self._publish_zero_cmd_vel()
                return False
            if self._motion_held():
                self._publish_zero_cmd_vel()
                time.sleep(period)
                continue
            # yaw 는 참고용(로그). 명령은 의도적으로 angular=0 만 쓴다.
            self.cmd_vel_pub.publish(twist)
            time.sleep(period)
        self._publish_zero_cmd_vel()
        return True

    def _begin_speed_ramp(self) -> None:
        """출발(또는 코너 재출발) 시 선속도 상한 완만 상승을 시작한다."""
        self._ramp_active = True
        self._ramp_start_time = time.time()
        # 시작값을 즉시 반영해 첫 순간부터 낮은 상한으로 출발한다.
        self._publish_speed_limit_value(DEPART_START_VEL)

    def _update_dynamic_speed_limit(self) -> None:
        """타이머: 현재 위치한 구간의 노드 속도를 SpeedLimit 으로 실시간 반영.

        출발 직후에는 speed_limit 상한을 낮은 값에서 목표까지 서서히 끌어올려
        (ramp) 급출발을 막는다. 상승이 끝나면 노드별 상한을 그대로 적용한다.
        """
        self._update_zone_markers()
        nodes = self._active_route_nodes
        if not nodes:
            self._ramp_active = False
            target = 0.0
        else:
            node_vel = self._current_segment_speed(nodes)
            target = self._effective_limit(node_vel, self._active_slow_mode)

        if self._ramp_active:
            elapsed = time.time() - self._ramp_start_time
            if elapsed >= DEPART_RAMP_SEC or not nodes:
                self._ramp_active = False
            else:
                # 노드 상한(0=무제한)이 있으면 그 값까지, 없으면 기본 최고속까지 상승.
                full = target if target > 0.0 else DEPART_FULL_VEL
                full = max(full, DEPART_START_VEL)
                progress = elapsed / DEPART_RAMP_SEC
                ramped = DEPART_START_VEL + progress * (full - DEPART_START_VEL)
                # 상승 중엔 노드 상한도 함께 지켜(둘 중 낮은 값) 곡선 감속과 충돌 없게.
                target = ramped if target <= 0.0 else min(ramped, target)

        if abs(target - self._last_speed_limit) > 1e-3:
            self._publish_speed_limit_value(target)

    def _publish_route_path(self, path: Optional[Path]) -> None:
        msg = path if path is not None else Path()
        if path is None:
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
        self.route_path_pub.publish(msg)

    @staticmethod
    def _parse_goal_name(raw: str) -> Tuple[str, bool]:
        name = (raw or "").strip()
        if name.startswith(SLOW_GOAL_PREFIX):
            return name[len(SLOW_GOAL_PREFIX):].strip(), True
        return name, False

    def _lookup_pose(
        self, timeout_sec: float = TF_LOOKUP_TIMEOUT_SEC
    ) -> Optional[PoseStamped]:
        try:
            tf = self.tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time(),
                timeout=Duration(seconds=max(timeout_sec, 0.0)),
            )
        except LookupException:
            return None
        except Exception:
            return None

        pose = PoseStamped()
        pose.header.stamp = tf.header.stamp
        pose.header.frame_id = "map"
        pose.pose.position.x = tf.transform.translation.x
        pose.pose.position.y = tf.transform.translation.y
        pose.pose.position.z = tf.transform.translation.z
        pose.pose.orientation = tf.transform.rotation
        return pose

    @property
    def _cancel_requested(self) -> bool:
        event = getattr(self._run_local, "cancel", None) or self._run_cancel
        return event.is_set()

    @_cancel_requested.setter
    def _cancel_requested(self, value: bool) -> None:
        if value:
            self._run_cancel.set()
        elif self._run_cancel.is_set():
            self._run_cancel = threading.Event()

    def _is_current_run(self) -> bool:
        event = getattr(self._run_local, "cancel", None)
        return event is None or event is self._run_cancel

    def _cancel_current_goal(
        self, wait_for_result: bool = False, timeout_sec: float = 1.0
    ) -> bool:
        with self._goal_lock:
            handle = self._current_goal_handle
            self._current_goal_handle = None
        return self._cancel_goal_handle(handle, wait_for_result, timeout_sec)

    def _cancel_goal_handle(
        self, handle, wait_for_result: bool = False, timeout_sec: float = 1.0
    ) -> bool:
        if handle is None:
            return True
        try:
            future = handle.cancel_goal_async()
            if wait_for_result and self._wait_future(future, timeout_sec) is None:
                self.get_logger().warn(
                    "Nav2 goal cancel acknowledgement timed out; holding zero velocity"
                )
                self._publish_zero_cmd_vel()
                return False
            return True
        except Exception as exc:
            self.get_logger().warn(f"goal cancel failed: {exc}")
            self._publish_zero_cmd_vel()
            return False

    def _stop_navigation_thread(self, wait: bool = False) -> None:
        self._cancel_requested = True
        self._cancel_current_goal()
        if wait and self._nav_thread and self._nav_thread.is_alive():
            self._nav_thread.join(timeout=2.0)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _on_emergency_stop(self, msg: Bool) -> None:
        # HMI 비상정지도 물리 비상정지처럼 미션을 취소하지 않는다. 멈춰 있다가
        # 해제되면 같은 구간을 다시 보낸다.
        engaged = bool(msg.data)
        if engaged == self._estop_active:
            return
        self._estop_active = engaged
        self._estop_time = time.time()
        if engaged:
            self._publish_zero_cmd_vel()
            self.get_logger().warn("HMI emergency stop: holding until released")
        else:
            self.get_logger().info("HMI emergency stop released: resuming")

    def _set_resume_pending(self, pending: bool) -> None:
        if pending == self._resume_pending:
            return
        self._resume_pending = pending
        self._manual_time = time.time()
        self.resume_pending_pub.publish(Bool(data=pending))

    def _route_active(self) -> bool:
        return bool(self._nav_thread and self._nav_thread.is_alive())

    def _on_drive_mode(self, msg: String) -> None:
        manual = (msg.data or "").strip().lower() == "manual"
        if manual == self._manual_mode:
            return
        self._manual_mode = manual
        self._manual_time = time.time()
        if manual:
            self._publish_zero_cmd_vel()
            if self._route_active():
                self._set_resume_pending(True)
            self.get_logger().warn("manual drive: route held until operator resumes")
        else:
            if not self._route_active():
                self._set_resume_pending(False)
            self.get_logger().info(
                "auto drive: waiting for operator resume"
                if self._resume_pending
                else "auto drive"
            )

    def _on_resume(self, _msg: Empty) -> None:
        if self._manual_mode:
            self.get_logger().warn("resume ignored in manual mode")
            return
        if not self._resume_pending:
            return
        self._set_resume_pending(False)
        self.get_logger().info("operator resume: continuing route")

    def _on_obstacle_blocked(self, msg: Bool) -> None:
        self._obstacle_blocked = bool(msg.data)
        if self._obstacle_blocked:
            self._obstacle_blocked_time = time.time()

    def _on_io_estop(self, msg: Bool) -> None:
        engaged = bool(msg.data)
        if engaged == self._io_estop_engaged:
            return
        self._io_estop_engaged = engaged
        self._io_estop_time = time.time()
        if engaged:
            self._publish_zero_cmd_vel()
            self.get_logger().warn("hardware emergency stop: holding until released")
        else:
            self.get_logger().info("hardware emergency stop released: resuming")

    def _on_localization_hold(self, msg: Bool) -> None:
        held = bool(msg.data)
        if held == self._localization_hold:
            return
        self._localization_hold = held
        self._localization_hold_time = time.time()
        if held:
            self._publish_zero_cmd_vel()
            self.get_logger().warn(
                "localization hold: pausing until the score recovers"
            )
        else:
            self.get_logger().info("localization hold released: resuming route")

    @property
    def _operator_hold(self) -> bool:
        # 사람이 풀어 줄 때까지 기다리는 정지. 타임아웃으로 미션을 끊지 않는다.
        return (
            self._io_estop_engaged
            or self._estop_active
            or self._manual_mode
            or self._resume_pending
        )

    def _hold_reason(self) -> str:
        if self._io_estop_engaged or self._estop_active:
            return "emergency stop"
        if self._manual_mode:
            return "manual mode"
        if self._resume_pending:
            return "waiting for operator resume"
        if self._localization_hold:
            return "localization hold"
        if not self._localization_ready:
            return "localization lost"
        return "front obstacle"

    @property
    def _localization_paused(self) -> bool:
        # 위치 상실(reloc 이 READY 를 내림)도 HMI 위치 정지처럼 멈추고 목적지는
        # 유지한다. 예전에는 상실 중에도 RPP 가 틀린 위치로 계속 주행했다.
        return self._localization_hold or not self._localization_ready

    def _on_localization_ready(self, msg: Bool) -> None:
        ready = bool(msg.data)
        was_ready = self._localization_ready
        self._localization_ready = ready
        if ready != was_ready:
            self._localization_hold_time = time.time()
        if not ready:
            self._publish_zero_cmd_vel()
            if was_ready and self._nav_state == "navigating":
                self.get_logger().warn(
                    "localization lost: holding until it recovers"
                )
            return
        if (
            not was_ready
            and self._nav_state == "failed"
            and "localization is not ready" in (self._nav_message or "").lower()
        ):
            self._active_goal_name = ""
            self._set_state("idle", "localization recovered")

    def _motion_held(self, include_obstacle: bool = True) -> bool:
        """주행을 잠시 멈춰야 하는 상태인지.

        전방 장애물, 물리 비상정지, 위치 점수 일시정지를 본다. 셋 다 미션을
        취소하지 않고 풀릴 때까지 기다린 뒤 같은 구간을 다시 보낸다.
        해제 직후 유예는 게이트가 열리자마자 쌓여 있던 전진 명령으로
        튀어나가지 않게 하기 위해서다.
        """
        if (
            (include_obstacle and self._obstacle_blocked)
            or self._operator_hold
            or self._localization_paused
        ):
            return True
        recent = max(
            self._obstacle_blocked_time if include_obstacle else 0.0,
            self._io_estop_time,
            self._estop_time,
            self._manual_time,
            self._localization_hold_time,
        )
        return (time.time() - recent) < OBSTACLE_GRACE_SEC

    def _on_cancel(self, _msg: Empty) -> None:
        was_active = self._nav_state in ("navigating", "arrived")
        self._last_cancel_time = time.monotonic()
        self._stop_navigation_thread()
        self._publish_zero_cmd_vel()
        self._set_resume_pending(False)
        self._publish_robot_work_flags(required=False, done=True)
        self._active_goal_name = ""
        # call_manager 가 현재 미션을 버리도록 canceled 를 먼저 보낸 뒤,
        # 화면은 대기(idle)로 돌아가게 한다.
        if was_active:
            self._set_state("canceled", "navigation canceled by operator")
        self._set_state("idle", "ready")

    def _on_reset(self, _msg: Empty) -> None:
        if self._nav_state == "navigating":
            self.get_logger().warn("reset ignored while navigating; use cancel")
            return
        if self._nav_state not in ("failed", "canceled"):
            return
        self._stop_navigation_thread()
        self._publish_robot_work_flags(required=False, done=True)
        self._active_goal_name = ""
        self._set_state("idle", "operator reset")

    def _on_goal_node(self, msg: String) -> None:
        raw = (msg.data or "").strip()
        if not raw:
            return
        if raw in ("__cancel__", "cancel"):
            self._on_cancel(Empty())
            return

        if self._work_required and not self._work_done:
            self.get_logger().warn(
                f"ignoring goal '{raw}' (robot work not finished; press HMI complete)"
            )
            return

        if self._robot_work_active:
            self.get_logger().warn(f"ignoring goal '{raw}' during robot arm work")
            return

        name, slow_mode = self._parse_goal_name(raw)
        if not name:
            return

        # 취소와 목적지는 다른 토픽이라 순서가 뒤바뀔 수 있다. 취소 직후에 들어온
        # 목적지는 취소 전에 보낸 명령(예: call_manager 다음 스텝)으로 보고 버린다.
        since_cancel = time.monotonic() - self._last_cancel_time
        if since_cancel < CANCEL_GOAL_GUARD_SEC:
            self.get_logger().warn(
                f"ignoring goal '{name}' {since_cancel:.2f}s after cancel "
                "(sent before cancel)"
            )
            self._set_state("canceled", f"ignored goal '{name}' right after cancel")
            self._set_state("idle", "ready")
            return

        if not self._localization_ready:
            self._publish_zero_cmd_vel()
            self._set_state(
                "failed",
                f"ignored goal '{name}' (localization is not ready)",
            )
            return

        if self._lookup_pose(timeout_sec=0.0) is None:
            self._publish_zero_cmd_vel()
            self._set_state(
                "failed",
                f"ignored goal '{name}' (map->base_link TF unavailable)",
            )
            return

        self._reload_graph(force=True)
        target = self.graph.nodes_by_name.get(name)
        if target is None:
            self._set_state(
                "failed",
                f"unknown destination '{name}'",
            )
            self.get_logger().error(
                f"unknown destination '{name}' "
                f"(known: {sorted(self.graph.nodes_by_name.keys())})"
            )
            return

        self._stop_navigation_thread(wait=True)
        self._cancel_requested = False
        # 수동 운전 중 들어온 목적지(호출벨 등)는 받아 두되, 자동 복귀 후
        # 운영자가 이어서 출발할 때까지 움직이지 않는다.
        self._set_resume_pending(self._manual_mode)
        self._publish_robot_work_flags(required=False, done=True)
        # 브리지는 도착 시 Trigger 만 받으므로 작업 식별자는 출발 시점에 미리 넘긴다.
        self._publish_robot_work_job(
            (target.work_job or target.name) if target.robot_work else ""
        )
        self._active_goal_name = name
        speed_label = " (slow)" if slow_mode else ""
        self._set_state("navigating", f"heading to {name}{speed_label}")

        waypoints = self._plan_waypoints(target)
        if not waypoints:
            self._active_goal_name = ""
            self._publish_zero_cmd_vel()
            self._set_state(
                "failed",
                f"no graph route to '{name}'; not moving (edge-only mode)",
            )
            return

        self._route_interrupted = True
        self._nav_thread = threading.Thread(
            target=self._run_route_thread,
            args=(self._run_cancel, name, waypoints, slow_mode),
            daemon=True,
        )
        self._nav_thread.start()

    def _run_route_thread(self, cancel_event: threading.Event, *args) -> None:
        self._run_local.cancel = cancel_event
        self._run_route(*args)

    # ------------------------------------------------------------------
    # Navigation
    # ------------------------------------------------------------------
    def _follow_segment(
        self,
        segment_nodes: List[GraphNode],
        destination_name: str,
        deadline: float,
        final_yaw_override: Optional[float],
        segment_index: int,
        segment_count: int,
        direct_mode: bool = False,
    ) -> Tuple[Optional[bool], float]:
        """세그먼트(stop_turn 사이 노드열)를 하나의 FollowPath 로 주행한다.

        티칭 엣지를 이은 Path 를 한 번 보내므로 중간 노드에서 멈추지 않는다.
        도착 감지는 세그먼트 끝 노드에만 적용한다. 꺾임은 안쪽 접원 호로
        이어져 직선 밖으로 부풀지 않는다. 코너를 정확히 밟으려면 해당 노드에
        stop_turn 을 켠다.

        direct_mode=True 이면(HERO_USE_GRAPH_PATH=false) 현재 위치→끝점 직선.
        반환: (True=도달, False=타임아웃, None=취소/실패, deadline).
        """
        attempt = 0
        quick_aborts = 0
        segment_text = (
            f" segment {segment_index + 1}/{segment_count}"
            if segment_count > 1 else ""
        )
        route_names = " -> ".join(node.name for node in segment_nodes)
        goal_node = segment_nodes[-1]

        while not self._cancel_requested and time.time() < deadline:
            if direct_mode:
                path = self._build_route_path(
                    [goal_node], final_yaw_override
                )
                build_status = "ok" if path is not None else "tf"
            else:
                path, build_status = self._build_segment_path(
                    segment_nodes, final_yaw_override
                )

            if build_status == "done":
                return True, deadline
            if build_status == "off_edge":
                self._publish_zero_cmd_vel()
                self._publish_route_path(None)
                self._set_state(
                    "failed",
                    f"robot off taught path -> {goal_node.name}; stopping "
                    "(no off-graph driving)",
                )
                self.get_logger().error(
                    f"off taught path to '{goal_node.name}' "
                    f"(> {MAX_OFF_EDGE_M:.2f}m); refusing to cross undrawn space"
                )
                return None, deadline
            if path is None:
                self._set_state("failed", "TF unavailable; cannot build route")
                return None, deadline

            attempt += 1
            if attempt > 1:
                self._begin_speed_ramp()
            self._publish_route_path(path)
            self._set_state(
                "navigating",
                f"heading to {destination_name} via {route_names}"
                + segment_text
                + (f" (retry {attempt - 1})" if attempt > 1 else ""),
            )
            self.get_logger().info(
                f"FollowPath{segment_text} via {route_names}: "
                f"{len(path.poses)} poses (stitched segment, no mid-node stop)"
            )

            # 도착 감지는 세그먼트 끝 노드만 (중간 waypoint 에서는 ARRIVAL_STOP 안 함).
            # 전방 장애물로 게이트가 막힌 동안 FollowPath 를 계속 돌리면, 차단이
            # 잠깐 풀리는 순간 RPP 가 쌓아 둔 전진 명령으로 돌진한다. 막히는 즉시
            # 취소하고 해제될 때까지 대기한 뒤 같은 세그먼트를 다시 보낸다.
            sent_at = time.time()
            status = self._follow_path_once(
                path, destination_name, deadline, goal_node
            )
            if status is None:
                return None, deadline
            if status == GoalStatus.STATUS_SUCCEEDED:
                return True, deadline
            if status == GoalStatus.STATUS_CANCELED:
                return None, deadline

            blocked = self._motion_held()
            if blocked:
                quick_aborts = 0
                reason = self._hold_reason()
                # 비상정지는 사람이 풀어줄 때까지 기다려야 하므로 남은 시간을
                # 계속 밀어준다. 장애물처럼 한 번만 연장하면 버튼을 오래 잡고
                # 있을 때 타임아웃으로 실패 처리된다.
                self.get_logger().info(
                    f"FollowPath stopped by {reason}; holding until clear"
                )
                self._set_state(
                    "navigating",
                    f"{reason}; holding until clear ({destination_name})",
                )
                while (
                    rclpy.ok()
                    and not self._cancel_requested
                    and (
                        self._obstacle_blocked
                        or self._operator_hold
                        or self._localization_paused
                    )
                ):
                    self._publish_zero_cmd_vel()
                    time.sleep(0.1)
                    if self._operator_hold or self._localization_paused:
                        continue
                    if time.time() >= deadline:
                        break
                deadline = (
                    time.time() + GOAL_TIMEOUT_SEC * max(len(segment_nodes), 1)
                )
                if self._cancel_requested:
                    return None, deadline
                # 해제 직후 바로 재출발하지 않고 짧게 안정화.
                settle_until = time.time() + max(FOLLOW_RETRY_DELAY_SEC, 1.0)
                while time.time() < settle_until:
                    if self._cancel_requested:
                        return None, deadline
                    if (
                        self._obstacle_blocked
                        or self._operator_hold
                        or self._localization_paused
                    ):
                        break
                    self._publish_zero_cmd_vel()
                    time.sleep(0.1)
                continue

            self.get_logger().warn(
                f"FollowPath aborted (status={status}); "
                f"retrying in {FOLLOW_RETRY_DELAY_SEC:.0f}s"
            )
            self._set_state(
                "navigating",
                f"path blocked; waiting to retry ({destination_name})",
            )
            if time.time() - sent_at < QUICK_ABORT_SEC:
                quick_aborts += 1
            else:
                quick_aborts = 0
            if quick_aborts >= QUICK_ABORT_RESTART_COUNT:
                quick_aborts = 0
                if self._restart_controller_server(destination_name):
                    continue
            retry_until = time.time() + FOLLOW_RETRY_DELAY_SEC
            while time.time() < retry_until:
                if self._cancel_requested:
                    return None, deadline
                time.sleep(0.1)
        return False, deadline

    def _run_route(
        self,
        destination_name: str,
        waypoints: List[GraphNode],
        slow_mode: bool = False,
    ) -> None:
        try:
            self._zone_triggered_node_ids = set()
            if not self.follow_client.wait_for_server(timeout_sec=SERVER_WAIT_SEC):
                self._set_state("failed", "Nav2 follow_path server unavailable")
                return

            self._active_slow_mode = slow_mode
            deadline = time.time() + GOAL_TIMEOUT_SEC * max(len(waypoints), 1)
            segments = self._split_route_at_stop_turns(waypoints)
            came_from_stop_turn = False
            for segment_index, (
                segment_nodes,
                final_yaw,
                turn_yaw,
            ) in enumerate(segments):
                self._active_route_nodes = list(segment_nodes)

                # stop_turn 사이 세그먼트는 티칭 엣지를 이은 단일 Path 로 한 번만
                # FollowPath. 중간 노드에서는 멈추지 않고, stop_turn 노드에서만
                # 정지·제자리 회전한다.
                remaining = self._remaining_segment_nodes(segment_nodes)
                segment_succeeded = True

                if len(remaining) >= 2 or (
                    len(remaining) == 1
                    and not self._edge_already_passed(remaining[0], remaining[0])
                ):
                    drive_nodes = remaining if remaining else segment_nodes
                    # 세그먼트 첫 엣지(또는 단일 노드) 방향으로만 정렬.
                    if len(drive_nodes) >= 2:
                        align_src, align_tgt = drive_nodes[0], drive_nodes[1]
                    else:
                        align_src = align_tgt = drive_nodes[0]
                    if not self._align_to_edge(align_src, align_tgt, deadline):
                        return

                    if came_from_stop_turn:
                        # stop_turn 직후: settle 대신 angular=0 순수 직진으로 출발해
                        # RPP 초기 과조향을 피한다. 이어 FollowPath 에 넘긴다.
                        heading = math.atan2(
                            align_tgt.y - align_src.y,
                            align_tgt.x - align_src.x,
                        )
                        if math.hypot(
                            align_tgt.x - align_src.x,
                            align_tgt.y - align_src.y,
                        ) < 0.05:
                            heading = align_tgt.yaw
                        if not self._depart_straight(
                            heading, align_src.name
                        ):
                            return
                        came_from_stop_turn = False
                    else:
                        self._settle_dwell()

                    self._begin_speed_ramp()

                    direct = not _use_graph_path() and len(drive_nodes) == 1
                    edge_result, deadline = self._follow_segment(
                        drive_nodes if not direct else segment_nodes,
                        destination_name,
                        deadline,
                        final_yaw,
                        segment_index,
                        len(segments),
                        direct_mode=direct,
                    )
                    if edge_result is None:
                        return
                    if not edge_result:
                        segment_succeeded = False

                if not segment_succeeded:
                    if not self._cancel_requested:
                        self._set_state(
                            "failed",
                            f"navigation to '{destination_name}' timed out",
                        )
                    return

                if turn_yaw is not None:
                    corner = segment_nodes[-1]
                    self._publish_zero_cmd_vel()
                    self.get_logger().info(
                        f"stop-turn at '{corner.name}': stopped; "
                        "starting exact in-place alignment"
                    )
                    self._set_state(
                        "navigating",
                        f"turning in place at {corner.name}",
                    )
                    turn_result = self._rotate_in_place(
                        turn_yaw, deadline, corner.name
                    )
                    if turn_result is None:
                        return  # 취소/비상정지 (상태는 콜백에서 설정됨)
                    if not turn_result:
                        self._set_state(
                            "failed",
                            f"in-place turn at '{corner.name}' timed out",
                        )
                        return
                    self.get_logger().info(
                        f"stop-turn at '{corner.name}': alignment complete"
                    )
                    # 다음 세그먼트 출발 시 순수 직진 구간을 탄다.
                    came_from_stop_turn = True
                else:
                    # 마지막 구간: 목적지에 도착(xy)한 뒤, 티칭된 정거장 방향(yaw)
                    # 으로 navi 가 부드럽게 정렬한다. RPP 는 yaw 를 맞추지 않으므로
                    # 최종 방향 정확도는 여기서 확보한다.
                    goal_node = segment_nodes[-1]
                    self._set_state(
                        "navigating",
                        f"aligning to taught heading at {goal_node.name}",
                    )
                    turn_result = self._rotate_in_place(
                        goal_node.yaw,
                        deadline,
                        f"{goal_node.name} final",
                    )
                    if turn_result is None:
                        return
                    if not turn_result:
                        self._set_state(
                            "failed",
                            f"final heading align at '{goal_node.name}' timed out",
                        )
                        return
                    self.get_logger().info(
                        f"final heading aligned at '{goal_node.name}'"
                    )
                    came_from_stop_turn = False

                arrived_node = segment_nodes[-1]
                if arrived_node.wait_sec > 0.0:
                    # 정지 대기 및 그 사이의 비상정지 시간이 다음 구간의 주행
                    # 타임아웃을 줄이지 않도록 실제 경과시간만큼 연장한다.
                    wait_started = time.monotonic()
                    if not self._wait_at_node(arrived_node):
                        return
                    deadline += time.monotonic() - wait_started

            # 취소된(또는 새 목적지로 대체된) 주행이 뒤늦게 arrived 를 내면
            # call_manager 가 새 미션의 도착으로 착각한다.
            if self._cancel_requested or not self._is_current_run():
                return

            node = self.graph.nodes_by_name.get(destination_name)
            if node is not None:
                # 타이머 주기 사이에 최종 도착한 경우에도 목적지 마커를 빠짐없이 적용.
                self._apply_zone_marker(node)
            work_required = bool(
                node
                and node.robot_work
                and self._robot_work_enabled
            )
            self._publish_robot_work_flags(
                required=work_required,
                done=not work_required,
            )
            # 물리 도착 즉시 정지(arrived). 다음 미션은 HMI 완료 버튼으로만 진행.
            self._active_goal_name = ""
            self._last_arrived_name = destination_name
            self._route_interrupted = False
            self._set_state("arrived", f"arrived at {destination_name}")

            if work_required:
                if not self._run_robot_work(destination_name):
                    return
                self._publish_robot_work_flags(required=True, done=True)

        except Exception as exc:
            self.get_logger().error(f"route failed: {exc}")
            if self._is_current_run():
                self._active_goal_name = ""
                self._set_state("failed", f"navigation error: {exc}")
        finally:
            # 새 주행이 이미 시작됐으면 그 주행의 경로·Nav2 핸들을 지우지 않는다.
            if self._is_current_run():
                self._active_route_nodes = []
                self._active_slow_mode = False
                self._publish_speed_limit_value(0.0)
                self._publish_route_path(None)
                with self._goal_lock:
                    self._current_goal_handle = None

    # ------------------------------------------------------------------
    # Robot arm work (다관절 로봇 연동)
    # ------------------------------------------------------------------
    def _run_robot_work(self, destination_name: str) -> bool:
        """robot_work 노드에서 팔 작업(START->done)을 수행한다.

        arrived 이후 호출된다. 실패 시 failed 상태로 전환.
        """
        node = self.graph.nodes_by_name.get(destination_name)
        if node is None or not node.robot_work:
            return True
        if not self._robot_work_enabled:
            self.get_logger().info(
                f"robot_work node '{destination_name}' but robot_work disabled; skip"
            )
            return True

        self._robot_work_active = True
        try:
            self.get_logger().info(
                f"robot work START at '{destination_name}' (waiting for done)"
            )
            ok, detail = self._call_robot_work()
            if not ok:
                self._publish_robot_work_flags(required=True, done=False)
                self._set_state(
                    "failed",
                    f"robot work failed at {destination_name}: {detail}",
                )
                self.get_logger().error(
                    f"robot work failed at '{destination_name}': {detail}"
                )
                return False
            self.get_logger().info(f"robot work done at '{destination_name}'")
            return True
        finally:
            self._robot_work_active = False

    def _call_robot_work(self) -> Tuple[bool, str]:
        if not self._robot_work_client.wait_for_service(
            timeout_sec=self._robot_work_service_wait
        ):
            return False, "robot_arm bridge service unavailable"
        future = self._robot_work_client.call_async(Trigger.Request())
        result = self._wait_future(future, self._robot_work_timeout)
        if result is None:
            return False, "robot work timeout"
        if not result.success:
            return False, str(result.message)
        if str(result.message).lower() != "done":
            return False, f"unexpected robot work result: {result.message}"
        return True, str(result.message)

    def _follow_path_once(
        self,
        path: Path,
        destination_name: str,
        deadline: float,
        target: Optional[GraphNode] = None,
    ) -> Optional[int]:
        goal = FollowPath.Goal()
        goal.path = path

        send_future = self.follow_client.send_goal_async(goal)
        handle = self._wait_future(send_future, SERVER_WAIT_SEC)
        if handle is None:
            self._set_state("failed", f"send_goal timeout for '{destination_name}'")
            return None
        if not handle.accepted:
            self._set_state("failed", f"Nav2 rejected path '{destination_name}'")
            return None

        # 수락을 기다리는 동안 취소되면 _on_cancel 은 끌 핸들이 없었다. 이 goal 을
        # 직접 끄지 않으면 Nav2 가 구간 끝까지 계속 주행한다.
        if self._cancel_requested or not self._is_current_run():
            self._stop_canceled_goal(handle)
            return None
        with self._goal_lock:
            self._current_goal_handle = handle

        # 결과를 기다리면서 "노드 도착"을 navi 가 직접 감지한다. Nav2 goal checker 가
        # 좁은 xy 창을 빠른 속도에서 놓치면 RPP 가 노드를 지나쳐 계속 주행하다
        # patience 초과로 abort 되고 로봇이 엣지 밖으로 폭주한다. 그래서 navi 가
        # ARRIVAL_STOP_M 안에 들어오면 곧바로 FollowPath 를 취소·정지시켜 도착으로
        # 처리한다(지나쳐 폭주하는 것을 원천 차단).
        result_future = handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            if time.time() > deadline:
                self._cancel_current_goal(wait_for_result=True)
                self._wait_future(result_future, 1.0)
                if not self._cancel_requested:
                    self._set_state(
                        "failed", f"timeout en route to '{destination_name}'"
                    )
                return None
            if self._cancel_requested:
                self._stop_canceled_goal(handle)
                return None
            # 전방 장애물 차단 중이면 FollowPath 를 즉시 취소해, 게이트가
            # 잠깐 열리는 순간 돌진하지 않게 한다.
            if (
                self._obstacle_blocked
                or self._operator_hold
                or self._localization_paused
            ):
                self._cancel_current_goal(wait_for_result=True)
                self._wait_future(result_future, 1.0)
                self._publish_zero_cmd_vel()
                reason = self._hold_reason()
                self.get_logger().info(
                    f"{reason} during FollowPath; cancel & hold"
                )
                return GoalStatus.STATUS_ABORTED
            if target is not None:
                pose = self._lookup_pose(timeout_sec=0.0)
                if pose is not None:
                    dist = math.hypot(
                        target.x - pose.pose.position.x,
                        target.y - pose.pose.position.y,
                    )
                    if dist <= ARRIVAL_STOP_M:
                        self._cancel_current_goal(wait_for_result=True)
                        self._wait_future(result_future, 1.0)
                        self._publish_zero_cmd_vel()
                        self.get_logger().info(
                            f"arrival stop: within {ARRIVAL_STOP_M:.2f}m of "
                            f"'{target.name}' ({dist:.2f}m); navi canceled "
                            "FollowPath (prevents overshoot)"
                        )
                        return GoalStatus.STATUS_SUCCEEDED
            time.sleep(0.05)

        try:
            result = result_future.result()
        except Exception:
            result = None
        if result is None:
            self._cancel_current_goal(wait_for_result=True)
            self._wait_future(result_future, 1.0)
            if not self._cancel_requested:
                self._set_state(
                    "failed", f"timeout en route to '{destination_name}'"
                )
            return None

        return result.status

    def _stop_canceled_goal(self, handle) -> None:
        with self._goal_lock:
            if self._current_goal_handle is handle:
                self._current_goal_handle = None
        self._cancel_goal_handle(handle, wait_for_result=True)
        if self._is_current_run():
            self._publish_zero_cmd_vel()
        self.get_logger().info("route canceled: Nav2 FollowPath goal stopped")

    def _restart_controller_server(self, destination_name: str) -> bool:
        """멈춘 controller_server 를 재시작하고 다시 active 가 될 때까지 기다린다."""
        now = time.time()
        if now - self._last_controller_restart < CONTROLLER_RESTART_MIN_INTERVAL_SEC:
            return False
        self._last_controller_restart = now

        pids = []
        for entry in os.listdir("/proc"):
            if not entry.isdigit():
                continue
            try:
                with open(f"/proc/{entry}/cmdline", "rb") as f:
                    argv0 = f.read().split(b"\0", 1)[0].decode(errors="ignore")
            except OSError:
                continue
            if argv0.endswith(CONTROLLER_PROCESS_PATTERN):
                pids.append(int(entry))
        if not pids:
            self.get_logger().error("controller_server process not found; cannot restart")
            return False

        self._publish_zero_cmd_vel()
        self._log_tf_snapshot()
        self.get_logger().error(
            "FollowPath keeps aborting immediately with no obstacle "
            "(controller_server not receiving /tf?); restarting controller_server "
            f"pid={pids}"
        )
        self._set_state(
            "navigating",
            f"restarting path controller; will resume ({destination_name})",
        )
        for pid in pids:
            try:
                os.kill(pid, signal.SIGTERM)
            except OSError:
                pass
        kill_deadline = time.time() + 3.0
        while time.time() < kill_deadline and any(
            os.path.exists(f"/proc/{pid}") for pid in pids
        ):
            time.sleep(0.1)
        for pid in pids:
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass

        # launch respawn(2s) 뒤 lifecycle_manager 가 재연결해 configure/activate.
        # 종료 정리(cleaningup) 중에 lifecycle_manager 가 재연결을 시도하면
        # bringup 을 포기해 새 프로세스가 unconfigured 로 남으므로, 일정 시간 뒤
        # navi 가 직접 configure/activate 한다.
        restart_time = time.time()
        active_deadline = restart_time + 40.0
        time.sleep(3.0)
        while time.time() < active_deadline and not self._cancel_requested:
            state = self._controller_state()
            if state == LifecycleState.PRIMARY_STATE_ACTIVE:
                self.get_logger().info("controller_server active again; resuming route")
                return True
            if time.time() - restart_time >= CONTROLLER_SELF_ACTIVATE_AFTER_SEC:
                if state == LifecycleState.PRIMARY_STATE_UNCONFIGURED:
                    self.get_logger().warn(
                        "controller_server respawned but left unconfigured; "
                        "configuring it from navi"
                    )
                    self._change_controller_state(Transition.TRANSITION_CONFIGURE)
                elif state == LifecycleState.PRIMARY_STATE_INACTIVE:
                    self.get_logger().warn(
                        "controller_server inactive after respawn; activating it from navi"
                    )
                    self._change_controller_state(Transition.TRANSITION_ACTIVATE)
            self._publish_zero_cmd_vel()
            time.sleep(0.5)
        self.get_logger().error("controller_server did not come back active within 40s")
        return False

    def _log_tf_snapshot(self) -> None:
        """controller_server 가 TF 를 못 받을 때, 같은 TF 를 navi 는 받고 있는지 남긴다.

        navi 쪽 map->odom 이 최신이면 controller_server 수신 쪽 문제,
        navi 쪽도 멈춰 있으면 pcd_relocalization_node 발행 쪽 문제다.
        """
        now = time.time()
        ages = []
        for parent, child in (("map", "odom"), ("odom", "base_link")):
            try:
                tf = self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
                stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
                ages.append(f"{parent}->{child} age={now - stamp:.2f}s")
            except Exception as exc:
                ages.append(f"{parent}->{child} unavailable ({type(exc).__name__})")
        try:
            publishers = sorted(
                f"{info.node_namespace.rstrip('/')}/{info.node_name}"
                for info in self.get_publishers_info_by_topic("/tf")
            )
        except Exception:
            publishers = []
        self.get_logger().error(
            "TF snapshot seen by navi: " + ", ".join(ages)
            + f"; /tf publishers={publishers}"
        )

    def _controller_active(self) -> bool:
        return self._controller_state() == LifecycleState.PRIMARY_STATE_ACTIVE

    def _controller_state(self):
        if self._controller_state_client is None:
            self._controller_state_client = self.create_client(
                GetState, "/controller_server/get_state"
            )
        if not self._controller_state_client.wait_for_service(timeout_sec=0.5):
            return None
        response = self._wait_future(
            self._controller_state_client.call_async(GetState.Request()), 1.0
        )
        return None if response is None else response.current_state.id

    def _change_controller_state(self, transition_id: int) -> bool:
        if self._controller_change_client is None:
            self._controller_change_client = self.create_client(
                ChangeState, "/controller_server/change_state"
            )
        if not self._controller_change_client.wait_for_service(timeout_sec=1.0):
            return False
        request = ChangeState.Request()
        request.transition.id = transition_id
        response = self._wait_future(
            self._controller_change_client.call_async(request), 15.0
        )
        return response is not None and response.success

    @staticmethod
    def _wait_future(future, timeout_sec: float):
        deadline = time.time() + timeout_sec
        while rclpy.ok() and not future.done():
            if time.time() > deadline:
                return None
            time.sleep(0.05)
        try:
            return future.result()
        except Exception:
            return None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LocalNavBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
