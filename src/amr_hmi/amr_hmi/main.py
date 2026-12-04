#!/usr/bin/env python3

import json
import math
import os
import queue
import re
import shlex
import signal
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import rclpy
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from rcl_interfaces.msg import Log as RosLog
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as NavPath
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, Float32, String
from tf2_ros import Buffer, TransformListener

from amr_hmi.error_events import (
    ErrorEvent,
    ErrorEventRegistry,
    classify_output_line,
    ros_severity_name,
)

from PyQt5.QtCore import QObject, QPointF, QProcess, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import (
    QColor, QFont, QFontMetrics, QImage, QPainter, QPen, QPixmap, QPolygonF,
)
from PyQt5.QtWidgets import (
    QAbstractItemView,
    QAbstractScrollArea,
    QAbstractSpinBox,
    QApplication,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QStackedWidget,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)


# ----------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------
def hero_config_dir() -> Path:
    try:
        return Path(get_package_share_directory('hero')) / 'config'
    except PackageNotFoundError:
        return Path(__file__).resolve().parents[4] / 'src' / 'hero' / 'config'


def hero_map_dir() -> Path:
    try:
        return Path(get_package_share_directory('hero')) / 'maps' / 'map'
    except PackageNotFoundError:
        return Path(__file__).resolve().parents[4] / 'src' / 'hero' / 'maps' / 'map'


def workspace_dir() -> Path:
    env_path = os.environ.get('AMR_WS')
    if env_path:
        return Path(env_path)
    try:
        # <ws>/install/amr_hmi
        return Path(get_package_prefix('amr_hmi')).resolve().parents[1]
    except PackageNotFoundError:
        return Path.home() / 'amr_ws'


def mapping_output_dir() -> Path:
    env_path = os.environ.get('HERO_MAPPING_OUTPUT_DIR')
    if env_path:
        return Path(env_path)
    return workspace_dir() / 'mapping_output' / 'latest'


def mapping_pcd_path() -> Path:
    env_path = os.environ.get('HERO_MAPPING_PCD')
    if env_path:
        return Path(env_path)
    return Path('/PCD/scans.pcd')


def pcd_to_2dmap_script() -> Path:
    env_path = os.environ.get('HERO_PCD_TO_2DMAP_SCRIPT')
    if env_path:
        return Path(env_path)
    return workspace_dir() / 'src' / 'hero' / 'scripts' / 'pcd_to_2dmap.py'


def default_graph_path() -> Path:
    env_path = os.environ.get('HERO_LOCAL_GRAPH')
    if env_path:
        return Path(env_path)
    return hero_config_dir() / 'local_graph.json'


def default_bell_map_path() -> Path:
    try:
        from bell_call.bell_map_path import ensure_local_bell_map
        return Path(ensure_local_bell_map())
    except Exception:
        env_path = os.environ.get('HERO_BELL_MAP')
        if env_path:
            return Path(env_path)
        return Path.home() / '.hero' / 'bell_map.yaml'


def default_map_yaml_path() -> Path:
    env_path = os.environ.get('HERO_MAP_YAML')
    if env_path:
        return Path(env_path)
    return hero_map_dir() / 'my_map.yaml'


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def latched_qos(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


def reliable_qos(depth: int = 10) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
    )


def default_scan_topic() -> str:
    return os.environ.get('HERO_HMI_SCAN_TOPIC', '/scan')


def edge_is_bidirectional(edge: Dict[str, Any]) -> bool:
    if 'bidirectional' in edge:
        return bool(edge.get('bidirectional'))
    direction = str(edge.get('direction', 'both')).lower()
    return direction in ('both', 'bidirectional', 'two_way', '2way', 'undirected')


# 라이다 오버레이: 부하를 고려해 포인트 수를 제한한다. 부하 완화를 위해
# 표시 포인트 수를 추가로 절반(360->180) 낮췄다. 환경변수로 조정 가능.
SCAN_OVERLAY_MAX_POINTS = int(os.environ.get('HERO_HMI_SCAN_MAX_POINTS', '180'))
SCAN_OVERLAY_MIN_INTERVAL_SEC = float(
    os.environ.get('HERO_HMI_SCAN_MIN_INTERVAL', '0.5')
)
MAP_OVERLAY_REFRESH_MS = int(os.environ.get('HERO_HMI_MAP_REFRESH_MS', '2000'))


_NAME_CHUNK_RE = re.compile(r'(\d+)')


def natural_name_key(name: Any) -> tuple:
    """이름 정렬 키. T1, T2, T10 / 1.1, 1.2, 1.10 순으로 본다."""
    chunks = []
    for part in _NAME_CHUNK_RE.split(str(name or '').strip()):
        if not part:
            continue
        if part.isdigit():
            chunks.append((1, int(part)))
        else:
            chunks.append((0, part.casefold()))
    return tuple(chunks)


def _parse_map_node_names(raw: str) -> Optional[set]:
    """'1,2,3' 형태를 집합으로. 빈 값이면 None(=전체 표시)."""
    names = {part.strip() for part in raw.split(',') if part.strip()}
    return names or None


# 지도에 표시할 노드 이름(목적지). 기본은 1~6번 스테이션만 표시하고
# 그 외 경유지(waypoint)는 지도에서 숨긴다. 환경변수로 변경 가능.
MAP_VISIBLE_NODE_NAMES: Optional[set] = _parse_map_node_names(
    os.environ.get('HERO_HMI_MAP_NODES', '1,2,3,4,5,6')
)


def is_map_visible_node(node: Dict[str, Any]) -> bool:
    if MAP_VISIBLE_NODE_NAMES is None:
        return True
    return str(node.get('name', '')).strip() in MAP_VISIBLE_NODE_NAMES
ALARM_REFRESH_MS = 1000
WATCHDOG_REFRESH_MS = 5000
NDT_SCORE_TOPIC = os.environ.get('HERO_HMI_NDT_SCORE_TOPIC', '/ndt_match_score')
NDT_ALARM_THRESHOLD = float(os.environ.get('HERO_HMI_NDT_ALARM_THRESHOLD', '3.0'))
# 한 샘플만으로 미션을 끊지 않는다. 이 시간 동안 계속 나쁘면 일시정지고,
# 회복이 이 시간 유지되면 같은 구간을 그대로 재개한다.
NDT_ALARM_HOLD_SEC = float(os.environ.get('HERO_HMI_NDT_ALARM_HOLD_SEC', '2.0'))
NDT_ALARM_CLEAR_SEC = float(os.environ.get('HERO_HMI_NDT_ALARM_CLEAR_SEC', '2.0'))
# 초기 위치 지정 직후 reloc 이 READY 를 잠깐 내리는 것은 상실로 보지 않는다.
LOCALIZATION_LOST_GRACE_SEC = 3.0
SLOW_GOAL_PREFIX = 'slow@'
JOG_PUBLISH_MS = 50
# (이름, 선속도 m/s, 각속도 rad/s). 상한은 게이트가 0.3 m/s, 0.2 rad/s 로 다시 강제한다.
JOG_SPEEDS = (
    ('저속', 0.10, 0.10),
    ('중속', 0.20, 0.15),
    ('고속', 0.30, 0.20),
)
# 주행 화면은 미션이 끝난 뒤 이 시간 동안 더 유지한다. 재시도(실패→재출발)나
# 시퀀스 마지막 스텝→다음 호출 사이에 홈 화면이 깜빡이지 않게 한다.
DRIVE_VIEW_EXIT_SEC = 2.0
# 출발지는 이 반경 안의 가장 가까운 노드로 표시한다. 없으면 "현재 위치".
DRIVE_FROM_RADIUS_M = 1.5


# ----------------------------------------------------------------------
# ROS interface
# ----------------------------------------------------------------------
class HmiRosNode(Node):
    """Publishes goal/estop/cancel/initialpose; mirrors navigation status from navi."""

    def __init__(self) -> None:
        super().__init__('amr_hmi')

        self.goal_pub = self.create_publisher(String, 'goal_node', 10)
        self.emergency_pub = self.create_publisher(
            Bool, 'emergency_stop', latched_qos()
        )
        self.cancel_pub = self.create_publisher(Empty, 'navigation_cancel', 10)
        self.reset_pub = self.create_publisher(Empty, 'navigation_reset', 10)
        self.call_cancel_pub = self.create_publisher(String, 'call_cancel', 10)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, 'initialpose', 10
        )
        # 호출벨(call_manager) 연동: 도착 후 "완료" 버튼 -> call_complete
        self.call_complete_pub = self.create_publisher(String, 'call_complete', 10)
        # 장애물 감지 on/off (게이트가 구독). latched 로 게이트가 늦게 떠도 받게 한다.
        self.obstacle_enable_pub = self.create_publisher(
            Bool, 'obstacle_detection_enabled', latched_qos()
        )
        # 위치 점수가 나빠도 목적지를 취소하지 않는다. 게이트가 속도만 막고,
        # 풀리면 navi 가 같은 구간을 다시 보낸다.
        self.localization_hold_pub = self.create_publisher(
            Bool, 'localization_hold', latched_qos()
        )
        self.set_localization_hold(False)
        # 운전 모드(auto|manual). latched 라 게이트·navi 가 respawn 돼도 이어받는다.
        # HMI 가 새로 뜨면 자동으로 시작한다(navi 는 이어서 출발 대기를 유지).
        self.drive_mode_pub = self.create_publisher(
            String, 'drive_mode', latched_qos()
        )
        self.manual_cmd_pub = self.create_publisher(Twist, 'cmd_vel_manual', 10)
        self.resume_pub = self.create_publisher(Empty, 'navigation_resume', 10)
        self._resume_pending = False
        self.create_subscription(
            Bool, 'navigation_resume_pending', self._on_resume_pending,
            latched_qos(),
        )
        self.set_drive_mode('auto')
        self.bell_scan_mode_pub = self.create_publisher(
            Bool, 'bell_scan_mode', 10
        )
        self.bell_map_reload_pub = self.create_publisher(Empty, 'bell_map_reload', 10)
        self._bell_scan_lock = threading.Lock()
        self._last_bell_scan: Optional[Dict[str, str]] = None
        self._bell_scan_cb = None
        self.create_subscription(String, 'bell_scan', self._on_bell_scan, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self._pose_lock = threading.Lock()
        self._latest_pose: Optional[Dict[str, float]] = None
        self._last_pose_time: Optional[float] = None
        self._last_odom_time: Optional[float] = None

        self._nav_lock = threading.Lock()
        self._nav_state = 'idle'
        self._current_goal = ''
        self._nav_message = ''
        self._nav_state_time = 0.0
        self._nav_message_time = 0.0

        self._scan_lock = threading.Lock()
        self._scan_points_map: List[Tuple[float, float]] = []
        self._last_scan_process_time = 0.0

        self._ndt_lock = threading.Lock()
        self._ndt_score: Optional[float] = None
        self._ndt_score_time: Optional[float] = None
        self._localization_ready: Optional[bool] = None
        self._localization_ever_ready = False
        self._localization_not_ready_since: Optional[float] = None

        self._obstacle_lock = threading.Lock()
        self._obstacle_distance: Optional[float] = None
        self._obstacle_angle: float = 0.0
        self._obstacle_blocked: bool = False
        self._obstacle_time: Optional[float] = None

        self._route_lock = threading.Lock()
        self._route_points: List[Tuple[float, float]] = []

        self._call_lock = threading.Lock()
        self._call_info: Dict[str, Any] = {
            'state': 'idle', 'serving': None, 'moving_to': None, 'queue': [],
        }

        self._robot_work_lock = threading.Lock()
        self._robot_work_required = False
        self._robot_work_done = True
        self._error_events: queue.Queue = queue.Queue()
        self._physical_estop = False

        # Called from ROS executor thread whenever nav status changes so the
        # GUI can refresh immediately instead of waiting for the next poll.
        self._nav_update_cb = None

        self.create_subscription(
            NavPath,
            'route_path',
            self._on_route_path,
            latched_qos(),
        )
        self.create_subscription(
            Float32,
            NDT_SCORE_TOPIC,
            self._on_ndt_score,
            reliable_qos(),
        )
        self.create_subscription(
            Bool,
            'localization_ready',
            self._on_localization_ready,
            latched_qos(),
        )
        self.create_subscription(
            LaserScan,
            default_scan_topic(),
            self._on_scan,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            'Odometry',
            self._on_fastlio_odom,
            reliable_qos(),
        )

        self.create_subscription(
            Float32, 'front_obstacle_distance', self._on_obstacle_distance, 10
        )
        self.create_subscription(
            Float32, 'front_obstacle_angle', self._on_obstacle_angle, 10
        )
        self.create_subscription(
            Bool, 'front_obstacle_blocked', self._on_obstacle_blocked, 10
        )

        self.create_subscription(
            String, 'navigation_state', self._on_nav_state, 10
        )
        self.create_subscription(
            String, 'current_goal', self._on_current_goal, 10
        )
        self.create_subscription(
            String, 'navigation_message', self._on_nav_message, 10
        )
        self.create_subscription(
            String, 'call_queue', self._on_call_queue, 10
        )
        self.create_subscription(
            Bool, 'robot_arm/work_required', self._on_robot_work_required, latched_qos()
        )
        self.create_subscription(
            Bool, 'robot_arm/work_done', self._on_robot_work_done, latched_qos()
        )
        self.create_subscription(RosLog, 'rosout', self._on_rosout, 100)
        self.create_subscription(
            Bool, 'io/estop_engaged', self._on_physical_estop, latched_qos()
        )

        self.create_timer(0.05, self._poll_tf_pose)

    @property
    def latest_pose(self) -> Optional[Dict[str, float]]:
        with self._pose_lock:
            return None if self._latest_pose is None else dict(self._latest_pose)

    @property
    def last_pose_time(self) -> Optional[float]:
        with self._pose_lock:
            return self._last_pose_time

    @property
    def last_odom_time(self) -> Optional[float]:
        with self._pose_lock:
            return self._last_odom_time

    @property
    def nav_state(self) -> str:
        with self._nav_lock:
            return self._nav_state

    @property
    def current_goal(self) -> str:
        with self._nav_lock:
            return self._current_goal

    @property
    def nav_message(self) -> str:
        with self._nav_lock:
            return self._nav_message

    @property
    def nav_event_times(self) -> Tuple[float, float]:
        with self._nav_lock:
            return self._nav_state_time, self._nav_message_time

    @property
    def scan_points_map(self) -> List[Tuple[float, float]]:
        with self._scan_lock:
            return list(self._scan_points_map)

    @property
    def ndt_score(self) -> Optional[float]:
        with self._ndt_lock:
            return self._ndt_score

    @property
    def ndt_score_time(self) -> Optional[float]:
        with self._ndt_lock:
            return self._ndt_score_time

    @property
    def localization_lost(self) -> bool:
        """한 번 READY 였다가 잠깐(초기 위치 지정)이 아니게 READY 를 잃은 상태."""
        with self._ndt_lock:
            since = self._localization_not_ready_since
            return (
                self._localization_ever_ready
                and since is not None
                and (time.time() - since) >= LOCALIZATION_LOST_GRACE_SEC
            )

    @property
    def obstacle_info(self) -> Dict[str, Any]:
        """전방 장애물 상태: blocked/거리(m)/방향(도, +좌 -우)/최신 여부."""
        with self._obstacle_lock:
            fresh = (
                self._obstacle_time is not None
                and (time.time() - self._obstacle_time) < 2.0
            )
            return {
                'blocked': self._obstacle_blocked,
                'distance': self._obstacle_distance,
                'angle': self._obstacle_angle,
                'fresh': fresh,
            }

    @property
    def route_points(self) -> List[Tuple[float, float]]:
        with self._route_lock:
            return list(self._route_points)

    @property
    def call_info(self) -> Dict[str, Any]:
        with self._call_lock:
            return dict(self._call_info)

    def set_nav_update_callback(self, callback) -> None:
        self._nav_update_cb = callback

    def set_bell_scan_callback(self, callback) -> None:
        self._bell_scan_cb = callback

    def _on_bell_scan(self, msg: String) -> None:
        parts = (msg.data or '').split('|', 2)
        if len(parts) < 2:
            return
        event = {
            'id': str(parts[0]).upper().replace(' ', ''),
            'action': str(parts[1]).strip().lower(),
            'station': str(parts[2]).strip() if len(parts) > 2 else '',
        }
        if not event['id']:
            return
        with self._bell_scan_lock:
            self._last_bell_scan = event
        if self._bell_scan_cb is not None:
            try:
                self._bell_scan_cb(event)
            except Exception:
                pass

    def set_bell_scan_mode(self, enabled: bool) -> None:
        msg = Bool()
        msg.data = bool(enabled)
        self.bell_scan_mode_pub.publish(msg)

    def reload_bell_map(self) -> None:
        self.bell_map_reload_pub.publish(Empty())
        self.get_logger().info('HMI bell map reload published')

    def _notify_nav_update(self) -> None:
        if self._nav_update_cb is not None:
            try:
                self._nav_update_cb()
            except Exception:
                pass

    def _on_route_path(self, msg: NavPath) -> None:
        poses = msg.poses
        step = max(1, len(poses) // 120)
        points = [
            (p.pose.position.x, p.pose.position.y)
            for p in poses[::step]
        ]
        if poses and len(points) >= 1:
            last = poses[-1].pose.position
            points.append((last.x, last.y))
        with self._route_lock:
            self._route_points = points

    def _on_ndt_score(self, msg: Float32) -> None:
        with self._ndt_lock:
            self._ndt_score = float(msg.data)
            self._ndt_score_time = time.time()

    def _on_localization_ready(self, msg: Bool) -> None:
        ready = bool(msg.data)
        with self._ndt_lock:
            if ready:
                self._localization_ever_ready = True
                self._localization_not_ready_since = None
            elif self._localization_ready is not False:
                self._localization_not_ready_since = time.time()
            self._localization_ready = ready

    def _on_obstacle_distance(self, msg: Float32) -> None:
        with self._obstacle_lock:
            value = float(msg.data)
            self._obstacle_distance = None if value < 0.0 else value
            self._obstacle_time = time.time()

    def _on_obstacle_angle(self, msg: Float32) -> None:
        with self._obstacle_lock:
            self._obstacle_angle = float(msg.data)

    def _on_obstacle_blocked(self, msg: Bool) -> None:
        with self._obstacle_lock:
            self._obstacle_blocked = bool(msg.data)
            self._obstacle_time = time.time()

    def _on_nav_state(self, msg: String) -> None:
        with self._nav_lock:
            self._nav_state = (msg.data or 'idle').strip() or 'idle'
            self._nav_state_time = time.time()
        self._notify_nav_update()

    def _on_current_goal(self, msg: String) -> None:
        with self._nav_lock:
            self._current_goal = (msg.data or '').strip()
        self._notify_nav_update()

    def _on_nav_message(self, msg: String) -> None:
        with self._nav_lock:
            self._nav_message = (msg.data or '').strip()
            self._nav_message_time = time.time()
        self._notify_nav_update()

    def _on_call_queue(self, msg: String) -> None:
        try:
            data = json.loads(msg.data) if msg.data else {}
        except (ValueError, TypeError):
            data = {}
        with self._call_lock:
            self._call_info = {
                'state': data.get('state', 'idle'),
                'serving': data.get('serving'),
                'moving_to': data.get('moving_to'),
                'queue': list(data.get('queue', []) or []),
                'mission': data.get('mission'),
                'step': data.get('step') if isinstance(data.get('step'), dict) else None,
            }
        self._notify_nav_update()

    def _on_robot_work_required(self, msg: Bool) -> None:
        with self._robot_work_lock:
            self._robot_work_required = bool(msg.data)
        self._notify_nav_update()

    def _on_robot_work_done(self, msg: Bool) -> None:
        with self._robot_work_lock:
            self._robot_work_done = bool(msg.data)
        self._notify_nav_update()

    def _on_rosout(self, msg: RosLog) -> None:
        if msg.name == self.get_name() and (
            str(msg.msg).startswith('HMI emergency stop:')
            or str(msg.msg).startswith('HMI obstacle detection:')
            or str(msg.msg).startswith('HMI drive mode:')
        ):
            return
        severity = ros_severity_name(msg.level)
        if severity is None:
            return
        candidate = classify_output_line(
            f'[{severity}] [{msg.name or "ros"}]: {msg.msg}',
            default_component=msg.name or 'ros',
        )
        if candidate is None:
            return
        component, severity, message = candidate
        self.enqueue_error(component, severity, message, 'rosout')

    def _on_resume_pending(self, msg: Bool) -> None:
        self._resume_pending = bool(msg.data)
        self._notify_nav_update()

    @property
    def resume_pending(self) -> bool:
        return self._resume_pending

    @property
    def physical_estop(self) -> bool:
        return self._physical_estop

    def _on_physical_estop(self, msg: Bool) -> None:
        engaged = bool(msg.data)
        if engaged == self._physical_estop:
            return
        self._physical_estop = engaged
        if engaged:
            self.enqueue_error(
                'estop', 'WARN', '물리 비상정지 작동', 'io/estop_engaged',
                code='physical_estop', auto_recover=False,
            )
        else:
            self.resolve_error(component='estop', code='physical_estop')

    def enqueue_error(
        self,
        component: str,
        severity: str,
        message: str,
        source: str,
        code: str = '',
        auto_recover: bool = True,
    ) -> None:
        self._error_events.put({
            'action': 'record',
            'component': component,
            'severity': severity,
            'message': message,
            'source': source,
            'code': code,
            'auto_recover': auto_recover,
        })

    def resolve_error(self, component: str, code: str = '') -> None:
        self._error_events.put({
            'action': 'resolve',
            'component': component,
            'code': code,
        })

    def drain_error_events(self) -> List[Dict[str, Any]]:
        events: List[Dict[str, Any]] = []
        while True:
            try:
                events.append(self._error_events.get_nowait())
            except queue.Empty:
                return events

    @property
    def robot_work_required(self) -> bool:
        with self._robot_work_lock:
            return self._robot_work_required

    @property
    def robot_work_done(self) -> bool:
        with self._robot_work_lock:
            return self._robot_work_done

    def _on_fastlio_odom(self, _msg: Odometry) -> None:
        with self._pose_lock:
            self._last_odom_time = time.time()

    def active_node_names(self) -> set:
        return {
            f'/{name}' if namespace == '/' else f'{namespace}/{name}'
            for name, namespace in self.get_node_names_and_namespaces()
        }

    def send_goal(self, goal_name: str, slow: bool = False) -> None:
        msg = String()
        msg.data = f'{SLOW_GOAL_PREFIX}{goal_name}' if slow else goal_name
        self.goal_pub.publish(msg)
        mode = 'slow' if slow else 'normal'
        self.get_logger().info(f'HMI goal published: {goal_name} ({mode})')

    def set_emergency_stop(self, enabled: bool) -> None:
        msg = Bool()
        msg.data = enabled
        self.emergency_pub.publish(msg)
        self.get_logger().warn(
            f'HMI emergency stop: {"ON" if enabled else "OFF"}'
        )

    def set_drive_mode(self, mode: str) -> None:
        msg = String()
        msg.data = mode
        self.drive_mode_pub.publish(msg)
        self.get_logger().warn(f'HMI drive mode: {mode.upper()}')

    def publish_manual_cmd(self, linear: float, angular: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.manual_cmd_pub.publish(msg)

    def resume_navigation(self) -> None:
        self.resume_pub.publish(Empty())
        self.get_logger().info('HMI navigation resume published')

    def complete_serving(self, station: str = '') -> None:
        msg = String()
        msg.data = station or ''
        self.call_complete_pub.publish(msg)
        self.get_logger().info(f'HMI call_complete: {station or "(current)"}')

    def set_localization_hold(self, held: bool) -> None:
        msg = Bool()
        msg.data = held
        self.localization_hold_pub.publish(msg)
        self.get_logger().warn(
            f'HMI localization hold: {"ON" if held else "OFF"}'
        )

    def set_obstacle_detection_enabled(self, enabled: bool) -> None:
        msg = Bool()
        msg.data = enabled
        self.obstacle_enable_pub.publish(msg)
        self.get_logger().warn(
            f'HMI obstacle detection: {"ON" if enabled else "OFF"}'
        )

    def cancel_navigation(self) -> None:
        self.cancel_pub.publish(Empty())
        self.get_logger().info('HMI navigation cancel published')

    def reset_navigation(self) -> None:
        self.reset_pub.publish(Empty())
        self.get_logger().info('HMI navigation reset published')

    def cancel_all_missions(self) -> None:
        cancel = String()
        cancel.data = 'all'
        self.call_cancel_pub.publish(cancel)
        self.cancel_pub.publish(Empty())
        self.get_logger().info('HMI cancel all missions published')

    def publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance = [
            0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.06,
        ]
        # reloc 가 바쁘면 1회 발행은 놓칠 수 있어 3회 보낸다.
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initial_pose_pub.publish(msg)
        self.get_logger().info(
            f'HMI initial pose: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}'
        )

    def _poll_tf_pose(self) -> None:
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=Duration(seconds=0.05),
            )
        except Exception:
            return
        translation = tf.transform.translation
        rotation = tf.transform.rotation
        yaw = yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w)
        with self._pose_lock:
            self._latest_pose = {
                'x': translation.x,
                'y': translation.y,
                'yaw': yaw,
            }
            self._last_pose_time = time.time()

    def _on_scan(self, msg: LaserScan) -> None:
        now = time.time()
        if now - self._last_scan_process_time < SCAN_OVERLAY_MIN_INTERVAL_SEC:
            return

        with self._pose_lock:
            pose = None if self._latest_pose is None else dict(self._latest_pose)
        if pose is None:
            return

        self._last_scan_process_time = now
        tx = pose['x']
        ty = pose['y']
        yaw = pose['yaw']
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        ranges = msg.ranges
        count = len(ranges)
        if count == 0:
            return

        step = max(1, count // SCAN_OVERLAY_MAX_POINTS)
        points: List[Tuple[float, float]] = []
        for index in range(0, count, step):
            distance = ranges[index]
            if not math.isfinite(distance):
                continue
            if distance < msg.range_min or distance > msg.range_max:
                continue
            angle = msg.angle_min + index * msg.angle_increment
            lx = distance * math.cos(angle)
            ly = distance * math.sin(angle)
            points.append((
                tx + cos_y * lx - sin_y * ly,
                ty + sin_y * lx + cos_y * ly,
            ))

        with self._scan_lock:
            self._scan_points_map = points


class FitTextLabel(QWidget):
    """주어진 영역에 들어가는 가장 큰 글자로 한 줄을 그린다.

    전역 스타일시트의 font-size 가 setFont 를 덮어쓰므로 QLabel 대신 직접 그린다.
    """

    def __init__(self, max_px: int = 96, color: str = '#f8fafc') -> None:
        super().__init__()
        self._text = ''
        self._max_px = max_px
        self._color = QColor(color)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumHeight(40)

    def setText(self, text: str) -> None:
        if text != self._text:
            self._text = text
            self.update()

    def text(self) -> str:
        return self._text

    def setColor(self, color: str) -> None:
        target = QColor(color)
        if target != self._color:
            self._color = target
            self.update()

    def paintEvent(self, _event) -> None:
        if not self._text:
            return
        rect = self.rect().adjusted(4, 0, -4, 0)
        font = QFont(self.font())
        font.setBold(True)
        size = min(self._max_px, max(12, rect.height()))
        while size > 12:
            font.setPixelSize(size)
            metrics = QFontMetrics(font)
            if metrics.horizontalAdvance(self._text) <= rect.width():
                break
            size -= 2
        font.setPixelSize(size)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.TextAntialiasing)
        painter.setFont(font)
        painter.setPen(self._color)
        painter.drawText(rect, Qt.AlignCenter, self._text)
        painter.end()


# ----------------------------------------------------------------------
# Map widget
# ----------------------------------------------------------------------
class MapWidget(QWidget):
    """Occupancy-grid map with graph overlay and current pose."""

    def __init__(self, map_yaml_path: Path) -> None:
        super().__init__()
        self.setMinimumSize(360, 280)
        self.map_yaml_path = map_yaml_path
        self.map_image = QImage()
        self.origin = (0.0, 0.0, 0.0)
        self.resolution = 0.05
        self.nodes: List[Dict[str, Any]] = []
        self.edges: List[Dict[str, Any]] = []
        self.pose: Optional[Dict[str, float]] = None
        self.scan_points: List[Tuple[float, float]] = []
        self.route_points: List[Tuple[float, float]] = []
        self.selected_node: Optional[Dict[str, Any]] = None
        self.last_goal_name: Optional[str] = None
        self._scaled_map = QPixmap()
        self._scaled_map_key: Optional[Tuple[int, int]] = None
        # 확대/축소 + 패닝 상태
        self.zoom = 1.0
        self.min_zoom = 1.0
        self.max_zoom = 6.0
        self.pan = QPointF(0.0, 0.0)
        self._drag_last: Optional[QPointF] = None
        self._load_map()

    def _load_map(self) -> None:
        try:
            import yaml

            with self.map_yaml_path.open('r') as f:
                meta = yaml.safe_load(f)
            image_path = self.map_yaml_path.parent / meta['image']
            raw = QImage(str(image_path))
            if raw.isNull():
                self.map_image = QImage()
                return
            self.map_image = self._build_dark_map(raw)
            self.origin = tuple(meta.get('origin', [0.0, 0.0, 0.0]))
            self.resolution = float(meta.get('resolution', 0.05))
        except Exception:
            self.map_image = QImage()

    def reload_map(self, map_yaml_path: Optional[Path] = None) -> None:
        if map_yaml_path is not None:
            self.map_yaml_path = map_yaml_path
        self._scaled_map_key = None
        self._scaled_map = QPixmap()
        self._load_map()
        self.update()

    @staticmethod
    def _build_dark_map(source: QImage) -> QImage:
        gray = source.convertToFormat(QImage.Format_Grayscale8)
        width = gray.width()
        height = gray.height()
        if width == 0 or height == 0:
            return QImage()
        bytes_per_line = gray.bytesPerLine()
        ptr = gray.constBits()
        ptr.setsize(bytes_per_line * height)
        buf = np.frombuffer(ptr, dtype=np.uint8).reshape((height, bytes_per_line))
        values = np.ascontiguousarray(buf[:, :width])

        free_color = (0x1e, 0x29, 0x3b)
        unknown_color = (0x0b, 0x12, 0x20)
        occupied_color = (0xe2, 0xe8, 0xf0)

        rgb = np.empty((height, width, 3), dtype=np.uint8)
        rgb[:] = unknown_color
        rgb[values < 80] = occupied_color
        rgb[values > 210] = free_color

        rgba = np.empty((height, width, 4), dtype=np.uint8)
        rgba[..., 0] = rgb[..., 2]
        rgba[..., 1] = rgb[..., 1]
        rgba[..., 2] = rgb[..., 0]
        rgba[..., 3] = 255

        return QImage(
            rgba.tobytes(), width, height, width * 4, QImage.Format_ARGB32
        ).copy()

    def draw_rect(self, rect: QRectF) -> QRectF:
        if self.map_image.isNull():
            return rect
        sx = rect.width() / max(self.map_image.width(), 1)
        sy = rect.height() / max(self.map_image.height(), 1)
        scale = min(sx, sy)
        draw_w = self.map_image.width() * scale
        draw_h = self.map_image.height() * scale
        left = rect.left() + (rect.width() - draw_w) / 2.0
        top = rect.top() + (rect.height() - draw_h) / 2.0
        return QRectF(left, top, draw_w, draw_h)

    def _view_rect(self) -> QRectF:
        return QRectF(self.rect()).adjusted(6, 6, -6, -6)

    def _zoomed_draw_rect(self, rect: QRectF) -> QRectF:
        """기본 맞춤 사각형에 줌/패닝을 적용한 실제 렌더 사각형."""
        base = self.draw_rect(rect)
        w = base.width() * self.zoom
        h = base.height() * self.zoom
        cx = base.center().x() + self.pan.x()
        cy = base.center().y() + self.pan.y()
        return QRectF(cx - w / 2.0, cy - h / 2.0, w, h)

    def _clamp_pan(self) -> None:
        if self.zoom <= self.min_zoom + 1e-6:
            self.pan = QPointF(0.0, 0.0)
            return
        base = self.draw_rect(self._view_rect())
        # 맵이 화면 밖으로 완전히 사라지지 않도록 패닝 범위를 제한.
        max_x = base.width() * self.zoom / 2.0
        max_y = base.height() * self.zoom / 2.0
        self.pan = QPointF(
            max(-max_x, min(max_x, self.pan.x())),
            max(-max_y, min(max_y, self.pan.y())),
        )

    def set_zoom(self, zoom: float, center: Optional[QPointF] = None) -> None:
        zoom = max(self.min_zoom, min(self.max_zoom, zoom))
        if abs(zoom - self.zoom) < 1e-6:
            return
        view = self._view_rect()
        base = self.draw_rect(view)
        if center is None:
            center = view.center()
        old = self._zoomed_draw_rect(view)
        # 줌 기준점(커서/중앙) 아래의 맵 위치를 유지하도록 패닝 보정.
        fx = (center.x() - old.left()) / max(old.width(), 1.0)
        fy = (center.y() - old.top()) / max(old.height(), 1.0)
        new_w = base.width() * zoom
        new_h = base.height() * zoom
        new_left = center.x() - fx * new_w
        new_top = center.y() - fy * new_h
        self.pan = QPointF(
            new_left - base.center().x() + new_w / 2.0,
            new_top - base.center().y() + new_h / 2.0,
        )
        self.zoom = zoom
        self._clamp_pan()
        self.update()

    def zoom_in(self) -> None:
        self.set_zoom(self.zoom * 1.4)

    def zoom_out(self) -> None:
        self.set_zoom(self.zoom / 1.4)

    def reset_view(self) -> None:
        self.zoom = 1.0
        self.pan = QPointF(0.0, 0.0)
        self.update()

    def wheelEvent(self, event) -> None:
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 1.2 if delta > 0 else 1.0 / 1.2
        self.set_zoom(self.zoom * factor, QPointF(event.pos()))
        event.accept()

    def mousePressEvent(self, event) -> None:
        if event.button() == Qt.LeftButton:
            self._drag_last = QPointF(event.pos())
            event.accept()

    def mouseMoveEvent(self, event) -> None:
        if self._drag_last is None:
            return
        cur = QPointF(event.pos())
        self.pan += cur - self._drag_last
        self._drag_last = cur
        self._clamp_pan()
        self.update()
        event.accept()

    def mouseReleaseEvent(self, event) -> None:
        self._drag_last = None

    def set_graph(self, nodes, edges) -> None:
        self.nodes = nodes
        self.edges = edges
        self.update()

    def set_pose(self, pose) -> None:
        self.pose = pose
        self.update()

    def set_overlay(
        self,
        pose: Optional[Dict[str, float]],
        scan_points: List[Tuple[float, float]],
    ) -> None:
        pose_key = None
        if pose is not None:
            pose_key = (
                round(pose.get('x', 0.0), 3),
                round(pose.get('y', 0.0), 3),
                round(pose.get('yaw', 0.0), 3),
            )
        scan_key = tuple(scan_points)
        if pose_key == getattr(self, '_overlay_pose_key', None) and scan_key == getattr(self, '_overlay_scan_key', None):
            return
        self._overlay_pose_key = pose_key
        self._overlay_scan_key = scan_key
        self.pose = pose
        self.scan_points = scan_points
        self.update()

    def _ensure_scaled_map(self, draw_rect: QRectF) -> None:
        key = (int(draw_rect.width()), int(draw_rect.height()))
        if self._scaled_map_key == key and not self._scaled_map.isNull():
            return
        self._scaled_map_key = key
        self._scaled_map = QPixmap(max(int(draw_rect.width()), 1), max(int(draw_rect.height()), 1))
        self._scaled_map.fill(QColor('#0f172a'))
        if not self.map_image.isNull():
            painter = QPainter(self._scaled_map)
            painter.setRenderHint(QPainter.SmoothPixmapTransform, False)
            painter.drawImage(QRectF(0, 0, draw_rect.width(), draw_rect.height()), self.map_image)
            painter.end()

    def resizeEvent(self, event) -> None:
        self._scaled_map_key = None
        super().resizeEvent(event)

    def set_selected_node(self, node) -> None:
        self.selected_node = node
        self.update()

    def set_route(self, points: List[Tuple[float, float]]) -> None:
        key = tuple(points)
        if key == getattr(self, '_route_key', None):
            return
        self._route_key = key
        self.route_points = points
        self.update()

    def set_last_goal(self, goal_name) -> None:
        self.last_goal_name = goal_name
        self.update()

    def world_to_pixel(self, x: float, y: float, rect: QRectF) -> QPointF:
        if self.map_image.isNull():
            return QPointF(rect.center())
        ox, oy, _ = self.origin
        px = (x - ox) / self.resolution
        py = self.map_image.height() - ((y - oy) / self.resolution)
        scale = rect.width() / max(self.map_image.width(), 1)
        return QPointF(rect.left() + px * scale, rect.top() + py * scale)

    def _draw_arrow_head(self, painter: QPainter, start: QPointF, end: QPointF) -> None:
        dx = end.x() - start.x()
        dy = end.y() - start.y()
        angle = math.atan2(dy, dx)
        tip = end - QPointF(math.cos(angle) * 12.0, math.sin(angle) * 12.0)
        wing = 8.0
        left = tip - QPointF(
            math.cos(angle - math.pi / 6.0) * wing,
            math.sin(angle - math.pi / 6.0) * wing,
        )
        right = tip - QPointF(
            math.cos(angle + math.pi / 6.0) * wing,
            math.sin(angle + math.pi / 6.0) * wing,
        )
        painter.drawLine(tip, left)
        painter.drawLine(tip, right)

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, False)
        painter.fillRect(self.rect(), QColor('#0b1220'))

        rect = QRectF(self.rect()).adjusted(6, 6, -6, -6)
        if self.map_image.isNull():
            painter.setPen(QColor('#94a3b8'))
            painter.drawText(rect, Qt.AlignCenter, '지도 이미지를 찾을 수 없습니다')
            painter.end()
            return

        painter.setClipRect(rect)
        draw_rect = self._zoomed_draw_rect(rect)
        self._ensure_scaled_map(draw_rect)
        painter.drawPixmap(int(draw_rect.left()), int(draw_rect.top()), self._scaled_map)

        if self.scan_points:
            poly = QPolygonF()
            for mx, my in self.scan_points:
                poly.append(self.world_to_pixel(mx, my, draw_rect))
            painter.setPen(QPen(QColor(56, 189, 248), 2))
            painter.drawPoints(poly)

        painter.setRenderHint(QPainter.Antialiasing, True)

        if len(self.route_points) >= 2:
            route_poly = QPolygonF()
            for mx, my in self.route_points:
                route_poly.append(self.world_to_pixel(mx, my, draw_rect))
            painter.setPen(QPen(QColor('#fbbf24'), 4))
            painter.drawPolyline(route_poly)

        # 동그라미와 엣지는 모든 노드를 기존처럼 표시한다.
        node_by_id = {node.get('id'): node for node in self.nodes}
        painter.setPen(QPen(QColor('#38bdf8'), 3))
        for edge in self.edges:
            start = node_by_id.get(edge.get('from_node_id'))
            end = node_by_id.get(edge.get('to_node_id'))
            if not start or not end:
                continue
            p1 = self.world_to_pixel(start.get('x', 0.0), start.get('y', 0.0), draw_rect)
            p2 = self.world_to_pixel(end.get('x', 0.0), end.get('y', 0.0), draw_rect)
            painter.drawLine(p1, p2)
            self._draw_arrow_head(painter, p1, p2)
            if edge_is_bidirectional(edge):
                self._draw_arrow_head(painter, p2, p1)

        for node in self.nodes:
            p = self.world_to_pixel(node.get('x', 0.0), node.get('y', 0.0), draw_rect)
            selected = (
                self.selected_node is not None
                and node.get('id') == self.selected_node.get('id')
            )
            goal = (
                self.last_goal_name is not None
                and node.get('name') == self.last_goal_name
            )
            radius = 9 if (selected or goal) else 6
            color = QColor('#facc15') if (selected or goal) else QColor('#22c55e')
            painter.setBrush(color)
            painter.setPen(QPen(QColor('#020617'), 2))
            painter.drawEllipse(p, radius, radius)
            # 글자(이름)는 1~6번 노드만 표시하고 나머지는 숨긴다.
            if is_map_visible_node(node):
                painter.setPen(QColor('#f8fafc'))
                painter.drawText(p + QPointF(10, -10), node.get('name', ''))

        if self.pose:
            p = self.world_to_pixel(self.pose['x'], self.pose['y'], draw_rect)
            painter.setBrush(QColor('#ef4444'))
            painter.setPen(QPen(QColor('#ffffff'), 2))
            painter.drawEllipse(p, 8, 8)
            yaw = self.pose.get('yaw', 0.0)
            arrow = QPointF(math.cos(yaw) * 22.0, -math.sin(yaw) * 22.0)
            painter.drawLine(p, p + arrow)
        painter.end()


# ----------------------------------------------------------------------
# Main window
# ----------------------------------------------------------------------
class AmrHmiWindow(QMainWindow):
    nav_update_signal = pyqtSignal()
    bell_scan_signal = pyqtSignal(dict)

    UI_REFRESH_MS = 1000
    # 작업 완료 버튼 공간을 항상 확보하도록 한 페이지를 한 줄로 유지한다.
    STATION_PAGE_SIZE = 2
    WATCHDOG_REQUIRED_NODES = {
        '/fastlio_mapping',
        '/pcd_relocalization_node',
        '/livox_lidar_publisher',
        '/controller_server',
    }
    WATCHDOG_MAX_POSE_AGE_SEC = 8.0
    WATCHDOG_MAX_ODOM_AGE_SEC = 8.0
    WATCHDOG_FAILURE_LIMIT = 3
    WATCHDOG_RESTART_WINDOW_SEC = 600.0
    WATCHDOG_MAX_RESTARTS = 2
    CLOCK_JUMP_RESTART_SEC = 5.0

    def __init__(self, ros_node: HmiRosNode, graph_path: Path) -> None:
        super().__init__()
        self.ros_node = ros_node
        self.graph_path = graph_path

        self.nodes: List[Dict[str, Any]] = []
        self.edges: List[Dict[str, Any]] = []
        self._extra_graph_keys: Dict[str, Any] = {}
        self.selected_node: Optional[Dict[str, Any]] = None
        self.pending_goal_node: Optional[Dict[str, Any]] = None
        self.drive_mode = 'auto'
        # 수동 조그: 버튼을 누르고 있는 동안만 JOG_PUBLISH_MS 주기로 발행한다.
        # 게이트는 MANUAL_TIMEOUT 동안 끊기면 멈추므로 뗌 이벤트가 유실돼도 선다.
        self._jog_button: Optional[QPushButton] = None
        self._jog_dir = (0.0, 0.0)
        self._jog_speed_index = 0
        self._jog_timer = QTimer(self)
        self._jog_timer.setInterval(JOG_PUBLISH_MS)
        self._jog_timer.timeout.connect(self._on_jog_timer)
        self._station_page = 0
        self.last_goal: Optional[str] = None
        # 주행 화면: 이동~작업 완료 대기 동안 출발지/목적지/작업 완료만 크게 띄운다.
        self._drive_active = False
        self._drive_dismissed = False          # 이번 주행 동안 "메뉴"로 숨김
        self._drive_inactive_since: Optional[float] = None
        self._drive_from: Optional[str] = None
        self._drive_to: Optional[str] = None
        self._last_arrived_node: Optional[str] = None
        # ---- 시퀀스 편집(호출벨별 경유점 정의) 상태 --------------------
        # 시퀀스 탭은 "실행"이 아니라 호출벨(스테이션)별 경유점 순서를 정의/저장
        # 하는 편집기다. 실제 주행/작업완료는 홈탭(호출벨 흐름)에서 처리한다.
        # 자동 복귀는 없다. 복귀가 필요하면 시퀀스 끝에 T1/T2 등을 넣는다.
        # 저장 형식: local_graph.json 의 "sequences" 키
        #   { "1": ["1-1","1-2","1"], "2": [...] }  (값=노드 이름 순서 목록)
        self._sequences: Dict[str, List[str]] = {}   # 스테이션 -> 경유점 이름 순서
        self._seq_edit_station: Optional[str] = None  # 현재 편집 중인 호출벨
        self._seq_edit_steps: List[str] = []          # 편집 중 경유점 이름(작업본)
        self._seq_edit_dirty: bool = False            # 미저장 변경 여부
        self._bell_map: Dict[str, str] = {}
        self._bell_scan_history: List[Dict[str, str]] = []
        self._bell_scan_mode = False
        self._scan_bell_id: Optional[str] = None
        self._selected_bell_id: Optional[str] = None
        self.estop_active: bool = False
        self.localization_alarm_active: bool = False
        self._ndt_bad_since: Optional[float] = None
        self._ndt_good_since: Optional[float] = None
        self._last_pose_key = None
        self._log_lines: List[str] = []
        self._alarm_log_lines: List[str] = []
        self._mapping_log_lines: List[str] = []
        self.error_registry = ErrorEventRegistry()
        self._last_nav_failure_signature: Optional[str] = None
        self._nav_stop_requested = False
        self.nav_process: Optional[QProcess] = None
        self.map_apply_dir = hero_map_dir()
        self.nav_autostart = os.environ.get(
            'HERO_HMI_AUTOSTART_NAV', ''
        ).lower() in ('1', 'true', 'yes', 'on')
        self.watchdog_enabled = os.environ.get(
            'HERO_HMI_WATCHDOG', 'true'
        ).lower() in ('1', 'true', 'yes', 'on')
        self._watchdog_failures = 0
        self._watchdog_recovery_active = False
        self._watchdog_restart_times: List[float] = []
        self._watchdog_blocked = False
        self._watchdog_ignore_until = 0.0

        self.setWindowTitle('AMR HMI')
        self.resize(800, 480)
        self.setMinimumSize(800, 480)
        self._last_banner_state = ''
        self._last_banner_text = ''

        self._build_ui()
        self.reload_graph()

        # Nav status changes refresh the UI immediately (queued across threads).
        self.nav_update_signal.connect(self.refresh_status)
        self.ros_node.set_nav_update_callback(self.nav_update_signal.emit)
        self.bell_scan_signal.connect(self._on_bell_scan_event)
        self.ros_node.set_bell_scan_callback(self.bell_scan_signal.emit)

        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self.refresh_status)
        self.ui_timer.start(self.UI_REFRESH_MS)

        self.map_overlay_timer = QTimer(self)
        self.map_overlay_timer.timeout.connect(self._refresh_map_overlay)
        self.map_overlay_timer.start(MAP_OVERLAY_REFRESH_MS)

        self.alarm_timer = QTimer(self)
        self.alarm_timer.timeout.connect(self._refresh_alarm_status)
        self.alarm_timer.start(ALARM_REFRESH_MS)

        self.error_timer = QTimer(self)
        self.error_timer.timeout.connect(self._drain_error_events)
        self.error_timer.start(250)

        self.mapping_timer = QTimer(self)
        self.mapping_timer.timeout.connect(self._refresh_mapping_status)
        self.mapping_timer.start(2000)
        self.watchdog_timer = QTimer(self)
        self.watchdog_timer.timeout.connect(self._check_nav_watchdog)
        if self.watchdog_enabled:
            self.watchdog_timer.start(WATCHDOG_REFRESH_MS)
        self._bell_scan_timer = QTimer(self)
        self._bell_scan_timer.timeout.connect(
            lambda: self.ros_node.set_bell_scan_mode(True)
        )
        self._refresh_mapping_status()
        # 시작 시 장애물 감지를 명시적으로 켠다(latched). 게이트가 늦게 떠도 반영됨.
        QTimer.singleShot(
            1000, lambda: self.ros_node.set_obstacle_detection_enabled(True)
        )
        if self.nav_autostart:
            QTimer.singleShot(800, self.start_nav_stack)

    # ------------------------------------------------------------------
    # Layout
    # ------------------------------------------------------------------
    def _build_ui(self) -> None:
        root = QWidget()
        layout = QVBoxLayout(root)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(8)

        layout.addLayout(self._build_header())

        self.tabs = QTabWidget()
        self.tabs.setDocumentMode(False)
        self.tabs.setUsesScrollButtons(False)
        self.tabs.tabBar().setExpanding(True)
        self.home_tab = self._build_operation_tab()
        self.tabs.addTab(self.home_tab, '홈')
        self.manual_tab = self._build_manual_tab()
        self.tabs.addTab(self.manual_tab, '수동')
        self.tabs.currentChanged.connect(lambda _index: self._stop_jog())
        self.sequence_tab = self._build_sequence_tab()
        self.tabs.addTab(self.sequence_tab, '시퀀스')
        self.alarm_tab = self._build_alarm_tab()
        self.tabs.addTab(self.alarm_tab, '알람')
        self.manage_tab = self._build_manage_tab()
        self.tabs.addTab(self.manage_tab, '관리')

        # 헤더(비상정지)는 그대로 두고 아래 영역만 탭 ↔ 주행 화면으로 바꾼다.
        self.main_stack = QStackedWidget()
        self.main_stack.addWidget(self.tabs)
        self.drive_page = self._build_drive_page()
        self.main_stack.addWidget(self.drive_page)
        layout.addWidget(self.main_stack, stretch=1)

        self.setCentralWidget(root)
        self._apply_dark_theme()

    def _build_header(self) -> QHBoxLayout:
        header = QHBoxLayout()
        header.setSpacing(8)

        title = QLabel('AMR HMI')
        title.setObjectName('HeaderTitle')
        header.addWidget(title)
        header.addStretch(1)

        self.pill_loc = QLabel('위치인식 확인중')
        self.pill_loc.setObjectName('Pill')
        self.pill_obstacle = QLabel('장애물 확인중')
        self.pill_obstacle.setObjectName('Pill')
        for pill in (self.pill_loc, self.pill_obstacle):
            header.addWidget(pill)

        # 운전 모드도 모든 탭에서 바로 바꿀 수 있게 헤더에 둔다.
        self.mode_button = QPushButton('자동 운전')
        self.mode_button.setObjectName('ModeButton')
        self.mode_button.setProperty('manual', 'false')
        self.mode_button.setFixedSize(100, 44)
        self.mode_button.setToolTip('자동/수동 운전 전환')
        self.mode_button.clicked.connect(self._on_mode_button)
        header.addWidget(self.mode_button)

        # E-stop lives in the header so it is reachable from every tab.
        self.estop_button = QPushButton('비상정지')
        self.estop_button.setObjectName('DangerButton')
        self.estop_button.setFixedSize(108, 44)
        self.estop_button.clicked.connect(lambda: self.set_emergency_stop(True))
        self.release_button = QPushButton('해제')
        self.release_button.setObjectName('SecondaryButton')
        self.release_button.setFixedSize(72, 44)
        self.release_button.clicked.connect(lambda: self.set_emergency_stop(False))
        self.exit_button = QPushButton('종료')
        self.exit_button.setObjectName('ExitButton')
        self.exit_button.setFixedSize(110, 44)
        self.exit_button.setToolTip('HMI 프로그램 종료 (Alt+F4)')
        self.exit_button.clicked.connect(self.close)
        header.addWidget(self.estop_button)
        header.addWidget(self.release_button)
        header.addWidget(self.exit_button)
        return header

    def _build_operation_tab(self) -> QWidget:
        tab = QWidget()
        tab.setObjectName('TabPage')
        layout = QHBoxLayout(tab)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(8)

        map_card = self._card()
        map_layout = QVBoxLayout(map_card)
        map_layout.setContentsMargins(4, 4, 4, 4)
        map_layout.setSpacing(0)
        self.map_widget = MapWidget(default_map_yaml_path())
        map_layout.addWidget(self.map_widget, stretch=1)

        zoom_row = QHBoxLayout()
        zoom_row.setContentsMargins(0, 4, 0, 0)
        zoom_row.setSpacing(6)
        zoom_row.addStretch(1)
        self.map_zoom_out_btn = QPushButton('－')
        self.map_zoom_out_btn.setObjectName('SecondaryButton')
        self.map_zoom_out_btn.setFixedSize(48, 36)
        self.map_zoom_out_btn.clicked.connect(self.map_widget.zoom_out)
        self.map_zoom_reset_btn = QPushButton('⟲')
        self.map_zoom_reset_btn.setObjectName('SecondaryButton')
        self.map_zoom_reset_btn.setFixedSize(48, 36)
        self.map_zoom_reset_btn.clicked.connect(self.map_widget.reset_view)
        self.map_zoom_in_btn = QPushButton('＋')
        self.map_zoom_in_btn.setObjectName('SecondaryButton')
        self.map_zoom_in_btn.setFixedSize(48, 36)
        self.map_zoom_in_btn.clicked.connect(self.map_widget.zoom_in)
        for btn in (self.map_zoom_out_btn, self.map_zoom_reset_btn, self.map_zoom_in_btn):
            zoom_row.addWidget(btn)
        map_layout.addLayout(zoom_row)
        layout.addWidget(map_card, stretch=5)

        right = self._card()
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(6, 6, 6, 6)
        right_layout.setSpacing(6)

        # 장애물 감지 토글은 우측 상단 전체 폭을 사용한다.
        top_toggle_row = QHBoxLayout()
        # 장애물 감지 on/off 토글. 눌린(체크) 상태 = "사용안함"(감지 끔).
        self.obstacle_disable_button = QPushButton('장애물 감지 사용안함')
        self.obstacle_disable_button.setObjectName('ObstacleToggle')
        self.obstacle_disable_button.setCheckable(True)
        self.obstacle_disable_button.setFixedHeight(36)
        self.obstacle_disable_button.setSizePolicy(
            QSizePolicy.Expanding, QSizePolicy.Fixed
        )
        self.obstacle_disable_button.toggled.connect(self._on_obstacle_disable_toggled)
        self._obstacle_disable_timer = QTimer(self)
        self._obstacle_disable_timer.setSingleShot(True)
        self._obstacle_disable_timer.timeout.connect(self._reenable_obstacle_detection)
        top_toggle_row.addWidget(self.obstacle_disable_button, stretch=1)
        right_layout.addLayout(top_toggle_row)

        state_row = QHBoxLayout()
        state_row.setSpacing(6)
        self.state_label = QLabel('대기')
        self.state_label.setObjectName('StateBig')
        self.state_label.setAlignment(Qt.AlignCenter)
        self.state_label.setWordWrap(True)
        self.state_label.setMinimumHeight(40)
        state_row.addWidget(self.state_label, stretch=1)
        self.nav_reset_btn = QPushButton('리셋')
        self.nav_reset_btn.setObjectName('StatusResetButton')
        self.nav_reset_btn.setFixedSize(88, 40)
        self.nav_reset_btn.setToolTip('실패 표시를 지우고 대기로 돌립니다')
        self.nav_reset_btn.clicked.connect(self.reset_nav_failure)
        self.nav_reset_btn.setVisible(False)
        state_row.addWidget(self.nav_reset_btn)
        # 주행 화면을 "메뉴"로 숨긴 동안에만 보인다.
        self.drive_return_btn = QPushButton('주행 화면')
        self.drive_return_btn.setObjectName('PrimaryButton')
        self.drive_return_btn.setFixedSize(110, 40)
        self.drive_return_btn.clicked.connect(self._show_drive_view)
        self.drive_return_btn.setVisible(False)
        state_row.addWidget(self.drive_return_btn)
        right_layout.addLayout(state_row)

        # 호출벨 대기열/서빙 상태 표시
        self.call_queue_label = QLabel('호출 없음')
        self.call_queue_label.setObjectName('HintLabel')
        self.call_queue_label.setAlignment(Qt.AlignCenter)
        self.call_queue_label.setWordWrap(True)
        right_layout.addWidget(self.call_queue_label)

        # 스테이션 선택 영역: 공간이 부족하면 스크롤되도록 분리한다.
        # (액션 버튼이 화면 밖으로 밀려 가려지는 것을 방지)
        station_box = QWidget()
        station_v = QVBoxLayout(station_box)
        station_v.setContentsMargins(0, 0, 0, 0)
        station_v.setSpacing(6)

        self.quick_layout = QGridLayout()
        self.quick_layout.setHorizontalSpacing(14)
        self.quick_layout.setVerticalSpacing(8)
        station_v.addLayout(self.quick_layout)

        pager_row = QHBoxLayout()
        pager_row.setSpacing(8)
        pager_row.setContentsMargins(0, 0, 0, 0)
        self.station_prev_btn = QPushButton('◀')
        self.station_prev_btn.setObjectName('SecondaryButton')
        self.station_prev_btn.setFixedSize(56, 32)
        self.station_prev_btn.clicked.connect(lambda: self._change_station_page(-1))
        self.station_page_label = QLabel('1/1')
        self.station_page_label.setObjectName('HintLabel')
        self.station_page_label.setAlignment(Qt.AlignCenter)
        self.station_next_btn = QPushButton('▶')
        self.station_next_btn.setObjectName('SecondaryButton')
        self.station_next_btn.setFixedSize(56, 32)
        self.station_next_btn.clicked.connect(lambda: self._change_station_page(1))
        pager_row.addWidget(self.station_prev_btn)
        pager_row.addWidget(self.station_page_label, stretch=1)
        pager_row.addWidget(self.station_next_btn)
        self.station_pager = QWidget()
        self.station_pager.setObjectName('StationButtonWrap')
        self.station_pager.setFixedHeight(32)
        self.station_pager.setLayout(pager_row)
        station_v.addWidget(self.station_pager)
        station_v.addStretch(1)

        station_scroll = QScrollArea()
        station_scroll.setObjectName('StationScroll')
        station_scroll.setWidgetResizable(True)
        station_scroll.setFrameShape(QFrame.NoFrame)
        station_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        station_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        station_scroll.setWidget(station_box)
        right_layout.addWidget(station_scroll, stretch=1)

        self.depart_button = QPushButton('출발')
        self.depart_button.setObjectName('PrimaryButton')
        self.depart_button.setFixedHeight(44)
        self.depart_button.clicked.connect(self.depart_selected_goal)
        right_layout.addWidget(self.depart_button)

        self.cancel_button = QPushButton('이동 취소')
        self.cancel_button.setObjectName('SecondaryButton')
        self.cancel_button.setFixedHeight(72)
        self.cancel_button.clicked.connect(self.cancel_navigation)
        right_layout.addWidget(self.cancel_button)

        # 작업 완료: 크고 명확하게(단독 라인). 항상 하단 고정.
        self.complete_button = QPushButton('작업 완료')
        self.complete_button.setObjectName('CompleteButton')
        self.complete_button.setFixedHeight(100)
        self.complete_button.setEnabled(False)
        self.complete_button.clicked.connect(self.complete_serving)
        right_layout.addWidget(self.complete_button)

        layout.addWidget(right, stretch=4)
        self._update_selection_ui()
        return tab

    # ----- 주행 화면 (이동~작업 완료 대기 동안 전체 표시) -------------------
    def _build_drive_page(self) -> QWidget:
        page = QWidget()
        page.setObjectName('DrivePage')
        layout = QVBoxLayout(page)
        layout.setContentsMargins(4, 2, 4, 2)
        layout.setSpacing(8)

        route_row = QHBoxLayout()
        route_row.setSpacing(6)

        def place_card(caption: str, color: str) -> Tuple[QFrame, FitTextLabel]:
            card = QFrame()
            card.setObjectName('DriveCard')
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(10, 8, 10, 10)
            card_layout.setSpacing(0)
            title = QLabel(caption)
            title.setObjectName('DriveCaption')
            title.setAlignment(Qt.AlignCenter)
            card_layout.addWidget(title)
            name = FitTextLabel(max_px=110, color=color)
            card_layout.addWidget(name, stretch=1)
            return card, name

        from_card, self.drive_from_label = place_card('출발지', '#cbd5e1')
        to_card, self.drive_to_label = place_card('목적지', '#ffffff')
        to_card.setProperty('target', 'true')
        arrow = QLabel('➜')
        arrow.setObjectName('DriveArrow')
        arrow.setAlignment(Qt.AlignCenter)
        arrow.setFixedWidth(64)
        route_row.addWidget(from_card, stretch=1)
        route_row.addWidget(arrow)
        route_row.addWidget(to_card, stretch=1)
        layout.addLayout(route_row, stretch=1)

        self.drive_state_label = QLabel('')
        self.drive_state_label.setObjectName('DriveState')
        self.drive_state_label.setAlignment(Qt.AlignCenter)
        self.drive_state_label.setFixedHeight(48)
        layout.addWidget(self.drive_state_label)

        bottom = QHBoxLayout()
        bottom.setSpacing(8)
        self.drive_complete_button = QPushButton('작업 완료')
        self.drive_complete_button.setObjectName('DriveCompleteButton')
        self.drive_complete_button.setFixedHeight(110)
        self.drive_complete_button.setEnabled(False)
        self.drive_complete_button.clicked.connect(self.complete_serving)
        bottom.addWidget(self.drive_complete_button, stretch=1)
        menu_button = QPushButton('메뉴')
        menu_button.setObjectName('DriveMenuButton')
        menu_button.setFixedSize(96, 110)
        menu_button.setToolTip('홈 화면으로 (이동 취소·지도 확인)')
        menu_button.clicked.connect(self._dismiss_drive_view)
        bottom.addWidget(menu_button)
        layout.addLayout(bottom)
        return page

    def _show_drive_view(self) -> None:
        self._drive_dismissed = False
        self._apply_drive_view()

    def _dismiss_drive_view(self) -> None:
        self._drive_dismissed = True
        self.tabs.setCurrentWidget(self.home_tab)
        self._apply_drive_view()

    def _apply_drive_view(self) -> None:
        show = self._drive_active and not self._drive_dismissed
        target = self.drive_page if show else self.tabs
        if self.main_stack.currentWidget() is not target:
            if show:
                self._stop_jog()
            self.main_stack.setCurrentWidget(target)
        return_visible = self._drive_active and self._drive_dismissed
        if self.drive_return_btn.isVisible() != return_visible:
            self.drive_return_btn.setVisible(return_visible)

    def _drive_target(self, nav_state: str, current_goal: str) -> Tuple[Optional[str], str]:
        """주행 화면에 띄울 (목적지, 단계). 목적지 None 이면 주행 중이 아니다."""
        if self.drive_mode == 'manual' or self.ros_node.resume_pending:
            return None, ''
        info = self.ros_node.call_info
        serving = info.get('serving')
        if serving:
            return str(serving), 'serving'
        if nav_state == 'navigating':
            goal = current_goal or info.get('moving_to') or self.last_goal
            return (str(goal), 'moving') if goal else (None, '')
        if nav_state == 'estoped' and self._drive_active:
            return self._drive_to, 'estop'
        return None, ''

    def _node_by_name(self, name: Optional[str]) -> Optional[Dict[str, Any]]:
        if not name:
            return None
        for node in self.nodes:
            if node.get('name') == name:
                return node
        return None

    def _drive_from_name(self, destination: str) -> str:
        pose = self.ros_node.latest_pose
        if pose is None:
            return self._last_arrived_node or '-'

        def distance(node: Dict[str, Any]) -> float:
            try:
                return math.hypot(float(node['x']) - pose['x'], float(node['y']) - pose['y'])
            except (KeyError, TypeError, ValueError):
                return math.inf

        # 직전 도착 노드에 서 있으면 그 이름을 우선한다(가까운 경유점과 혼동 방지).
        for name in (self._drive_to, self._last_arrived_node):
            node = self._node_by_name(name)
            if node is not None and name != destination and distance(node) <= DRIVE_FROM_RADIUS_M:
                return str(name)
        near = [
            n for n in self.nodes
            if n.get('name') and n.get('name') != destination
            and distance(n) <= DRIVE_FROM_RADIUS_M
        ]
        if near:
            # 같은 자리에 waypoint 가 겹쳐 있으면 home/station 이름을 보여 준다.
            nearest = min(
                near,
                key=lambda n: (str(n.get('type', '')).lower() == 'waypoint', distance(n)),
            )
            return str(nearest['name'])
        return '현재 위치'

    def _update_drive_view(self, nav_state: str, current_goal: str) -> None:
        if nav_state == 'arrived' and self.last_goal:
            self._last_arrived_node = self.last_goal
        target, phase = self._drive_target(nav_state, current_goal)
        now = time.monotonic()
        if target:
            self._drive_inactive_since = None
            if not self._drive_active:
                self._drive_active = True
                self._drive_dismissed = False
                self._drive_to = None
            if target != self._drive_to:
                self._drive_from = self._drive_from_name(target)
                self._drive_to = target
        elif self._drive_active:
            if self.drive_mode == 'manual' or self.ros_node.resume_pending:
                self._end_drive_session()
            else:
                if self._drive_inactive_since is None:
                    self._drive_inactive_since = now
                if now - self._drive_inactive_since >= DRIVE_VIEW_EXIT_SEC:
                    self._end_drive_session()
                else:
                    phase = {'failed': 'failed', 'canceled': 'canceled'}.get(
                        nav_state, 'arrived'
                    )

        if self._drive_active:
            self.drive_from_label.setText(self._drive_from or '-')
            self.drive_to_label.setText(self._drive_to or '-')
            text, style = self._drive_state_text(phase)
            self._set_label_text(self.drive_state_label, text)
            self._set_button_property(self.drive_state_label, 'state', style)
        self._apply_drive_view()

    def _end_drive_session(self) -> None:
        self._drive_active = False
        self._drive_dismissed = False
        self._drive_inactive_since = None
        self._drive_from = None
        self._drive_to = None

    def _drive_state_text(self, phase: str) -> Tuple[str, str]:
        if self.estop_active or self.ros_node.physical_estop or phase == 'estop':
            return '비상정지', 'estop'
        info = self.ros_node.call_info
        step = info.get('step') or {}
        mission = info.get('mission')
        suffix = ''
        try:
            total = int(step.get('total', 0))
            index = int(step.get('index', -1))
        except (TypeError, ValueError):
            total, index = 0, -1
        if mission and total > 1 and 0 <= index < total:
            suffix = f'   ·   호출 {mission}  {index + 1}/{total}'
        elif mission:
            suffix = f'   ·   호출 {mission}'
        if phase == 'serving':
            if self.ros_node.robot_work_required and not self.ros_node.robot_work_done:
                return '로봇 작업 중 — 끝나면 작업 완료' + suffix, 'manual'
            return '도착 — 작업 완료를 눌러 주세요' + suffix, 'done'
        if phase == 'arrived':
            return '도착', 'done'
        if phase == 'failed':
            return '이동 실패', 'estop'
        if phase == 'canceled':
            return '이동 취소', ''
        obstacle = self.ros_node.obstacle_info
        if obstacle.get('fresh') and obstacle.get('blocked'):
            return '장애물로 정지 중' + suffix, 'manual'
        return '이동 중' + suffix, 'moving'

    # ----- 수동 탭 (누르는 동안만 움직이는 조그) -------------------------
    def _build_manual_tab(self) -> QWidget:
        tab = QWidget()
        tab.setObjectName('TabPage')
        layout = QHBoxLayout(tab)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(8)

        pad_card = self._card()
        pad_layout = QVBoxLayout(pad_card)
        pad_layout.setContentsMargins(8, 8, 8, 8)
        pad_layout.setSpacing(6)
        pad_layout.addWidget(self._title('조그 — 누르고 있는 동안만 이동'))

        grid = QGridLayout()
        grid.setSpacing(8)
        # (행, 열, 표시, 선속도 부호, 각속도 부호). 후진 대각은 차량 후진처럼
        # 뒤쪽이 화살표 방향으로 가도록 각속도 부호를 뒤집는다.
        jog_defs = (
            (0, 0, '↖', 1.0, 1.0),
            (0, 1, '▲\n전진', 1.0, 0.0),
            (0, 2, '↗', 1.0, -1.0),
            (1, 0, '⟲\n좌회전', 0.0, 1.0),
            (1, 2, '⟳\n우회전', 0.0, -1.0),
            (2, 0, '↙', -1.0, -1.0),
            (2, 1, '▼\n후진', -1.0, 0.0),
            (2, 2, '↘', -1.0, 1.0),
        )
        self.jog_buttons: List[QPushButton] = []
        for row, col, text, lin, ang in jog_defs:
            button = QPushButton(text)
            button.setObjectName('JogButton')
            button.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
            button.setMinimumSize(84, 72)
            button.setAutoRepeat(False)
            button.pressed.connect(
                lambda b=button, l=lin, a=ang: self._start_jog(b, l, a)
            )
            button.released.connect(self._stop_jog)
            grid.addWidget(button, row, col)
            self.jog_buttons.append(button)
        self.jog_center_label = QLabel('정지')
        self.jog_center_label.setObjectName('JogCenter')
        self.jog_center_label.setAlignment(Qt.AlignCenter)
        self.jog_center_label.setWordWrap(True)
        grid.addWidget(self.jog_center_label, 1, 1)
        pad_layout.addLayout(grid, stretch=1)
        layout.addWidget(pad_card, stretch=5)

        side = self._card()
        side_layout = QVBoxLayout(side)
        side_layout.setContentsMargins(8, 8, 8, 8)
        side_layout.setSpacing(8)

        self.manual_state_label = QLabel()
        self.manual_state_label.setObjectName('StateBig')
        self.manual_state_label.setAlignment(Qt.AlignCenter)
        self.manual_state_label.setWordWrap(True)
        self.manual_state_label.setMinimumHeight(48)
        side_layout.addWidget(self.manual_state_label)

        speed_row = QHBoxLayout()
        speed_row.setSpacing(6)
        self.jog_speed_buttons: List[QPushButton] = []
        for index, (label, lin, ang) in enumerate(JOG_SPEEDS):
            button = QPushButton(f'{label}\n{lin:.1f} m/s')
            button.setObjectName('SpeedButton')
            button.setCheckable(True)
            button.setFixedHeight(48)
            button.clicked.connect(lambda _c=False, i=index: self._set_jog_speed(i))
            speed_row.addWidget(button)
            self.jog_speed_buttons.append(button)
        side_layout.addLayout(speed_row)

        self.manual_info_label = QLabel()
        self.manual_info_label.setObjectName('AlarmDetail')
        self.manual_info_label.setWordWrap(True)
        side_layout.addWidget(self.manual_info_label)
        side_layout.addStretch(1)

        spawn_caption = QLabel('스폰 — 로봇을 세운 위치로 초기 위치 재설정')
        spawn_caption.setObjectName('FieldLabel')
        side_layout.addWidget(spawn_caption)
        spawn_row = QHBoxLayout()
        spawn_row.setSpacing(6)
        self.manual_spawn_combo = QComboBox()
        self.manual_spawn_combo.setFixedHeight(40)
        self.manual_spawn_combo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self._configure_scroll_combo(self.manual_spawn_combo)
        self.manual_spawn_btn = QPushButton('스폰')
        self.manual_spawn_btn.setObjectName('SecondaryButton')
        self.manual_spawn_btn.setFixedSize(72, 40)
        self.manual_spawn_btn.clicked.connect(self._spawn_from_manual_tab)
        spawn_row.addWidget(self.manual_spawn_combo, stretch=1)
        spawn_row.addWidget(self.manual_spawn_btn)
        side_layout.addLayout(spawn_row)

        hint = QLabel('장애물 감지 미적용 · 최대 0.3 m/s, 회전 0.2 rad/s')
        hint.setObjectName('HintLabel')
        hint.setWordWrap(True)
        side_layout.addWidget(hint)

        self.manual_mode_button = QPushButton('수동 운전 시작')
        self.manual_mode_button.setObjectName('PrimaryButton')
        self.manual_mode_button.setFixedHeight(52)
        self.manual_mode_button.clicked.connect(self._on_mode_button)
        side_layout.addWidget(self.manual_mode_button)
        layout.addWidget(side, stretch=4)

        self._set_jog_speed(0)
        self._manual_ui_timer = QTimer(self)
        self._manual_ui_timer.timeout.connect(self._update_manual_panel)
        self._manual_ui_timer.start(250)
        return tab

    def _set_jog_speed(self, index: int) -> None:
        self._jog_speed_index = index
        for i, button in enumerate(self.jog_speed_buttons):
            button.setChecked(i == index)

    def _jog_allowed(self) -> bool:
        return (
            self.drive_mode == 'manual'
            and not self.estop_active
            and not self.ros_node.physical_estop
        )

    def _start_jog(self, button: QPushButton, linear: float, angular: float) -> None:
        if not self._jog_allowed():
            return
        self._jog_button = button
        self._jog_dir = (linear, angular)
        self._on_jog_timer()
        self._jog_timer.start()

    def _stop_jog(self) -> None:
        if getattr(self, '_jog_button', None) is None:
            return
        self._jog_button = None
        self._jog_dir = (0.0, 0.0)
        self._jog_timer.stop()
        for _ in range(3):
            self.ros_node.publish_manual_cmd(0.0, 0.0)
        self._update_manual_panel()

    def _on_jog_timer(self) -> None:
        button = self._jog_button
        if button is None or not button.isDown() or not self._jog_allowed():
            self._stop_jog()
            return
        _label, lin, ang = JOG_SPEEDS[self._jog_speed_index]
        self.ros_node.publish_manual_cmd(self._jog_dir[0] * lin, self._jog_dir[1] * ang)
        self._update_manual_panel()

    def changeEvent(self, event) -> None:
        if event.type() == event.ActivationChange and not self.isActiveWindow():
            self._stop_jog()
        super().changeEvent(event)

    def _on_mode_button(self) -> None:
        if self.drive_mode == 'manual':
            self._exit_manual_mode()
        else:
            self._enter_manual_mode()

    def _enter_manual_mode(self) -> None:
        lines = ['수동 운전으로 전환합니다.']
        if self.ros_node.nav_state == 'navigating':
            lines.append('진행 중인 이동은 일시정지되며, 자동 복귀 후 "이어서 출발"로 재개합니다.')
        lines.append('수동 운전 중에는 장애물 감지와 위치 정지가 적용되지 않습니다.')
        reply = QMessageBox.question(
            self, '수동 운전', '\n'.join(lines),
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if reply != QMessageBox.Yes:
            return
        self._set_drive_mode('manual')
        self.tabs.setCurrentWidget(self.manual_tab)

    def _exit_manual_mode(self) -> None:
        if self.ros_node.localization_lost:
            QMessageBox.warning(
                self,
                '자동 복귀',
                '위치인식이 상실된 상태입니다.\n관리 탭에서 위치를 지정한 뒤 자동으로 전환하세요.',
            )
            return
        self._set_drive_mode('auto')
        if self.ros_node.resume_pending:
            self.tabs.setCurrentWidget(self.home_tab)

    def _set_drive_mode(self, mode: str) -> None:
        self._stop_jog()
        self.drive_mode = mode
        self.pending_goal_node = None
        self.ros_node.set_drive_mode(mode)
        self._log('수동 운전 전환' if mode == 'manual' else '자동 운전 복귀')
        self._update_mode_ui()
        self._update_selection_ui()
        self.refresh_status()

    def _update_mode_ui(self) -> None:
        manual = self.drive_mode == 'manual'
        self.mode_button.setText('수동 운전' if manual else '자동 운전')
        self._set_button_property(self.mode_button, 'manual', 'true' if manual else 'false')
        self.manual_mode_button.setText('자동 운전 복귀' if manual else '수동 운전 시작')
        self._update_manual_panel()

    def _set_button_property(self, widget: QWidget, name: str, value: str) -> None:
        if widget.property(name) == value:
            return
        widget.setProperty(name, value)
        widget.style().unpolish(widget)
        widget.style().polish(widget)

    def _update_manual_panel(self) -> None:
        if getattr(self, 'manual_state_label', None) is None:
            return
        allowed = self._jog_allowed()
        for button in self.jog_buttons:
            button.setEnabled(allowed)
        jogging = self._jog_button is not None
        self.manual_spawn_btn.setEnabled(not jogging)
        if self.drive_mode != 'manual':
            state, style = '자동 운전 중\n수동 운전 시작을 누르세요', None
            center = '자동'
        elif not allowed:
            state, style = '비상정지 중 — 이동 불가', 'estop'
            center = '정지'
        elif jogging:
            _label, lin, ang = JOG_SPEEDS[self._jog_speed_index]
            v = self._jog_dir[0] * lin
            w = self._jog_dir[1] * ang
            state, style = '수동 운전 · 이동 중', 'manual'
            center = f'{v:+.2f} m/s\n{w:+.2f} rad/s'
        else:
            state, style = '수동 운전 · 정지', 'manual'
            center = '정지'
        if self.drive_mode == 'manual' and self.ros_node.resume_pending:
            goal = self.ros_node.current_goal or self.last_goal or ''
            state += f'\n{goal} 이동 보류 중' if goal else '\n이동 보류 중'
        self._set_label_text(self.manual_state_label, state)
        self._set_button_property(self.manual_state_label, 'state', style or '')
        self._set_label_text(self.jog_center_label, center)

        info = self.ros_node.obstacle_info
        distance = info.get('distance')
        if not info.get('fresh'):
            obstacle = '확인 불가'
        elif distance is None or distance < 0.0:
            obstacle = '없음'
        else:
            obstacle = f'{distance:.2f} m'
        estop = (
            '물리 비상정지' if self.ros_node.physical_estop
            else 'HMI 비상정지' if self.estop_active
            else '정상'
        )
        loc = '상실' if self.ros_node.localization_lost else '정상'
        self._set_label_text(
            self.manual_info_label,
            f'전방 장애물  {obstacle}    위치인식  {loc}\n비상정지  {estop}',
        )

    # ----- 시퀀스 탭 (호출벨별 시퀀스 편집기) ---------------------------
    def _build_sequence_tab(self) -> QWidget:
        tab = QWidget()
        tab.setObjectName('TabPage')
        layout = QHBoxLayout(tab)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(8)

        # 1) 왼쪽: 호출벨(스테이션) 목록 - 선택하면 그 시퀀스를 편집
        bell_card = self._card()
        bell_layout = QVBoxLayout(bell_card)
        bell_layout.setContentsMargins(10, 10, 10, 10)
        bell_layout.setSpacing(8)
        bell_layout.addWidget(self._title('호출벨 선택'))
        self.seq_bell_list = self._configure_scroll_list(QListWidget())
        self.seq_bell_list.itemSelectionChanged.connect(self._on_seq_bell_selected)
        bell_layout.addWidget(self.seq_bell_list, stretch=1)
        bell_hint = QLabel('호출벨(스테이션)을 선택해\n경유점 순서를 정의합니다.')
        bell_hint.setObjectName('HintLabel')
        bell_hint.setWordWrap(True)
        bell_hint.setAlignment(Qt.AlignCenter)
        bell_layout.addWidget(bell_hint)
        layout.addWidget(bell_card, stretch=3)

        # 2) 가운데: 노드 팔레트 - 경유점으로 추가할 노드 목록
        palette_card = self._card()
        palette_layout = QVBoxLayout(palette_card)
        palette_layout.setContentsMargins(10, 10, 10, 10)
        palette_layout.setSpacing(8)
        palette_layout.addWidget(self._title('노드 목록'))
        self.seq_palette_list = self._configure_scroll_list(QListWidget())
        self.seq_palette_list.itemDoubleClicked.connect(
            lambda _item: self._seq_edit_add()
        )
        palette_layout.addWidget(self.seq_palette_list, stretch=1)
        self.seq_add_btn = QPushButton('경유점 추가 ▶')
        self.seq_add_btn.setObjectName('SecondaryButton')
        self.seq_add_btn.setFixedHeight(44)
        self.seq_add_btn.clicked.connect(self._seq_edit_add)
        palette_layout.addWidget(self.seq_add_btn)
        layout.addWidget(palette_card, stretch=3)

        # 3) 오른쪽: 선택한 호출벨의 시퀀스(순서) 편집 + 저장
        seq_card = self._card()
        seq_layout = QVBoxLayout(seq_card)
        seq_layout.setContentsMargins(10, 10, 10, 10)
        seq_layout.setSpacing(8)
        self.seq_edit_title = QLabel('시퀀스 (호출벨 선택)')
        self.seq_edit_title.setObjectName('SectionTitle')
        seq_layout.addWidget(self.seq_edit_title)

        seq_hint = QLabel('적은 순서만 갑니다. 복귀가 필요하면 마지막에 T1/T2를 넣으세요.')
        seq_hint.setObjectName('HintLabel')
        seq_hint.setWordWrap(True)
        seq_layout.addWidget(seq_hint)

        self.seq_edit_list = self._configure_scroll_list(QListWidget())
        seq_layout.addWidget(self.seq_edit_list, stretch=1)

        edit_row = QHBoxLayout()
        edit_row.setSpacing(6)
        self.seq_up_btn = QPushButton('▲')
        self.seq_up_btn.setObjectName('SecondaryButton')
        self.seq_up_btn.setFixedHeight(40)
        self.seq_up_btn.clicked.connect(lambda: self._seq_edit_move(-1))
        self.seq_down_btn = QPushButton('▼')
        self.seq_down_btn.setObjectName('SecondaryButton')
        self.seq_down_btn.setFixedHeight(40)
        self.seq_down_btn.clicked.connect(lambda: self._seq_edit_move(1))
        self.seq_remove_btn = QPushButton('삭제')
        self.seq_remove_btn.setObjectName('SecondaryButton')
        self.seq_remove_btn.setFixedHeight(40)
        self.seq_remove_btn.clicked.connect(self._seq_edit_remove)
        self.seq_clear_btn = QPushButton('비우기')
        self.seq_clear_btn.setObjectName('SecondaryButton')
        self.seq_clear_btn.setFixedHeight(40)
        self.seq_clear_btn.clicked.connect(self._seq_edit_clear)
        for btn in (self.seq_up_btn, self.seq_down_btn,
                    self.seq_remove_btn, self.seq_clear_btn):
            edit_row.addWidget(btn)
        seq_layout.addLayout(edit_row)

        self.seq_save_btn = QPushButton('시퀀스 저장')
        self.seq_save_btn.setObjectName('PrimaryButton')
        self.seq_save_btn.setFixedHeight(56)
        self.seq_save_btn.clicked.connect(self._seq_edit_save)
        seq_layout.addWidget(self.seq_save_btn)

        layout.addWidget(seq_card, stretch=5)

        self._load_sequences_from_graph()
        self._populate_seq_bells()
        self._populate_seq_palette()
        self._seq_edit_refresh_list()
        self._update_seq_edit_ui()
        return tab

    # ----- 저장/로드 ----------------------------------------------------
    def _load_sequences_from_graph(self) -> None:
        raw = self._extra_graph_keys.get('sequences', {})
        result: Dict[str, List[str]] = {}
        if isinstance(raw, dict):
            for key, value in raw.items():
                if isinstance(value, list):
                    result[str(key)] = [str(v) for v in value]
        self._sequences = result

    def _populate_seq_bells(self) -> None:
        """호출벨(스테이션) 목록을 채운다. home 타입은 제외."""
        if not hasattr(self, 'seq_bell_list'):
            return
        prev = self._seq_edit_station
        self.seq_bell_list.blockSignals(True)
        self.seq_bell_list.clear()
        stations = self._sorted_nodes(self._station_nodes())
        listed = set()
        for node in stations:
            name = str(node.get('name', ''))
            listed.add(name)
            count = len(self._sequences.get(name, []))
            suffix = f'  ({count}개)' if count else '  (미설정)'
            item = QListWidgetItem(f'{name}{suffix}')
            item.setData(Qt.UserRole, name)
            self.seq_bell_list.addItem(item)
            if name == prev:
                self.seq_bell_list.setCurrentItem(item)
        orphan_keys = [
            key for key in self._sequences
            if key and key not in listed
        ]
        orphan_keys.sort(key=natural_name_key)
        for key in orphan_keys:
            count = len(self._sequences.get(key, []))
            item = QListWidgetItem(f'{key}  (없는 노드, {count}개)')
            item.setData(Qt.UserRole, key)
            self.seq_bell_list.addItem(item)
            if key == prev:
                self.seq_bell_list.setCurrentItem(item)
        self.seq_bell_list.blockSignals(False)

    def _populate_seq_palette(self) -> None:
        if not hasattr(self, 'seq_palette_list'):
            return
        self.seq_palette_list.clear()
        for node in self._sorted_nodes():
            name = str(node.get('name', ''))
            if not name:
                continue
            item = QListWidgetItem(f"{name}   ({node.get('type', 'station')})")
            item.setData(Qt.UserRole, name)
            self.seq_palette_list.addItem(item)

    # ----- 편집 동작 ----------------------------------------------------
    def _on_seq_bell_selected(self) -> None:
        items = self.seq_bell_list.selectedItems()
        if not items:
            return
        station = items[0].data(Qt.UserRole)
        if (self._seq_edit_dirty and self._seq_edit_station
                and station != self._seq_edit_station):
            reply = QMessageBox.question(
                self, '저장 안 함',
                f"'{self._seq_edit_station}' 시퀀스의 변경사항을 저장하지 않고 이동할까요?",
                QMessageBox.Yes | QMessageBox.No,
            )
            if reply == QMessageBox.No:
                # 선택을 원래대로 되돌린다.
                self._populate_seq_bells()
                return
        self._seq_edit_station = station
        self._seq_edit_steps = list(self._sequences.get(station, []))
        self._seq_edit_dirty = False
        self._seq_edit_refresh_list()
        self._update_seq_edit_ui()

    def _seq_edit_add(self) -> None:
        if self._seq_edit_station is None:
            QMessageBox.information(self, '시퀀스', '먼저 호출벨을 선택하세요.')
            return
        items = self.seq_palette_list.selectedItems()
        if not items:
            QMessageBox.information(self, '시퀀스', '추가할 노드를 선택하세요.')
            return
        name = items[0].data(Qt.UserRole)
        self._seq_edit_steps.append(str(name))
        self._seq_edit_dirty = True
        self._seq_edit_refresh_list()
        self._update_seq_edit_ui()

    def _seq_edit_move(self, delta: int) -> None:
        row = self.seq_edit_list.currentRow()
        new = row + delta
        if row < 0 or new < 0 or new >= len(self._seq_edit_steps):
            return
        self._seq_edit_steps[row], self._seq_edit_steps[new] = (
            self._seq_edit_steps[new], self._seq_edit_steps[row]
        )
        self._seq_edit_dirty = True
        self._seq_edit_refresh_list()
        self.seq_edit_list.setCurrentRow(new)
        self._update_seq_edit_ui()

    def _seq_edit_remove(self) -> None:
        row = self.seq_edit_list.currentRow()
        if row < 0:
            return
        del self._seq_edit_steps[row]
        self._seq_edit_dirty = True
        self._seq_edit_refresh_list()
        self._update_seq_edit_ui()

    def _seq_edit_clear(self) -> None:
        if not self._seq_edit_steps:
            return
        self._seq_edit_steps = []
        self._seq_edit_dirty = True
        self._seq_edit_refresh_list()
        self._update_seq_edit_ui()

    def _seq_edit_save(self) -> None:
        if self._seq_edit_station is None:
            QMessageBox.information(self, '시퀀스', '먼저 호출벨을 선택하세요.')
            return
        station = self._seq_edit_station
        # 노드 존재 여부 검증(관리 탭에서 삭제된 노드가 남아 있을 수 있음)
        valid_names = {str(n.get('name', '')) for n in self.nodes}
        missing = [s for s in self._seq_edit_steps if s not in valid_names]
        if missing:
            QMessageBox.warning(
                self, '시퀀스 저장',
                '존재하지 않는 노드가 있습니다: ' + ', '.join(missing),
            )
            return
        if self._seq_edit_steps:
            self._sequences[station] = list(self._seq_edit_steps)
        else:
            self._sequences.pop(station, None)
        # local_graph.json 의 "sequences" 키로 영속화(navi 는 무시하는 추가 키).
        self._extra_graph_keys['sequences'] = self._sequences
        try:
            self._write_graph()
        except Exception as e:
            QMessageBox.warning(self, '시퀀스 저장 실패', str(e))
            return
        self._seq_edit_dirty = False
        self._populate_seq_bells()
        self._update_seq_edit_ui()
        self._log(
            f'시퀀스 저장: {station} = '
            + (' → '.join(self._seq_edit_steps) if self._seq_edit_steps else '(삭제)')
        )

    def _seq_edit_refresh_list(self) -> None:
        if not hasattr(self, 'seq_edit_list'):
            return
        self.seq_edit_list.clear()
        valid_names = self._node_names() if hasattr(self, 'nodes') else set()
        for i, name in enumerate(self._seq_edit_steps):
            suffix = '  (없는 노드)' if name not in valid_names else ''
            self.seq_edit_list.addItem(QListWidgetItem(f'{i + 1}. {name}{suffix}'))

    def _update_seq_edit_ui(self) -> None:
        if not hasattr(self, 'seq_save_btn'):
            return
        has_station = self._seq_edit_station is not None
        if has_station:
            dirty = ' *' if self._seq_edit_dirty else ''
            self._set_label_text(
                self.seq_edit_title, f'시퀀스: {self._seq_edit_station}{dirty}'
            )
        else:
            self._set_label_text(self.seq_edit_title, '시퀀스 (호출벨 선택)')
        self.seq_add_btn.setEnabled(has_station)
        self.seq_up_btn.setEnabled(has_station)
        self.seq_down_btn.setEnabled(has_station)
        self.seq_remove_btn.setEnabled(has_station)
        self.seq_clear_btn.setEnabled(has_station and bool(self._seq_edit_steps))
        self.seq_save_btn.setEnabled(has_station and self._seq_edit_dirty)

    def _build_alarm_tab(self) -> QWidget:
        tab = QWidget()
        tab.setObjectName('TabPage')
        layout = QHBoxLayout(tab)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(6)

        left_col = QVBoxLayout()
        left_col.setSpacing(6)

        status_card = self._card()
        status_layout = QVBoxLayout(status_card)
        status_layout.setContentsMargins(10, 10, 10, 10)
        status_layout.setSpacing(6)
        status_layout.addWidget(self._title('상태 확인'))

        self.alarm_banner = QLabel('정상')
        self.alarm_banner.setObjectName('AlarmBanner')
        self.alarm_banner.setAlignment(Qt.AlignCenter)
        self.alarm_banner.setFixedHeight(56)
        status_layout.addWidget(self.alarm_banner)

        self.alarm_message_label = QLabel(
            '알람 발생 시 주행을 중지합니다.\n'
            '원인을 확인한 뒤 알람 리셋을 누르세요.'
        )
        self.alarm_message_label.setObjectName('AlarmDetail')
        self.alarm_message_label.setWordWrap(True)
        self.alarm_message_label.setAlignment(Qt.AlignCenter)
        status_layout.addWidget(self.alarm_message_label)
        left_col.addWidget(status_card)

        log_card = self._card()
        log_layout = QVBoxLayout(log_card)
        log_layout.setContentsMargins(8, 6, 8, 8)
        log_layout.setSpacing(4)
        log_layout.addWidget(self._title('오류 / 알람 로그'))
        self.alarm_log_view = QTextEdit()
        self.alarm_log_view.setReadOnly(True)
        log_layout.addWidget(self.alarm_log_view)
        left_col.addWidget(log_card, stretch=1)
        layout.addLayout(left_col, stretch=3)

        right_col = QVBoxLayout()
        right_col.setSpacing(6)

        reset_card = self._card()
        reset_layout = QVBoxLayout(reset_card)
        reset_layout.setContentsMargins(10, 10, 10, 10)
        reset_layout.setSpacing(6)
        reset_layout.addWidget(self._title('알람 리셋'))
        ack_hint = QLabel(
            '안전 알람, 주행 실패 표시, HMI 비상정지를 해제합니다.\n'
            '오류 이력은 유지됩니다.'
        )
        ack_hint.setObjectName('HintLabel')
        ack_hint.setAlignment(Qt.AlignCenter)
        ack_hint.setWordWrap(True)
        reset_layout.addWidget(ack_hint)
        self.alarm_ack_btn = QPushButton('알람 리셋')
        self.alarm_ack_btn.setObjectName('AlarmPrimaryButton')
        self.alarm_ack_btn.setFixedHeight(64)
        self.alarm_ack_btn.clicked.connect(self.reset_alarm)
        reset_layout.addWidget(self.alarm_ack_btn)
        right_col.addWidget(reset_card)

        right_col.addStretch(1)
        layout.addLayout(right_col, stretch=2)
        return tab

    # ----- 관리 탭 ------------------------------------------------------
    def _build_manage_tab(self) -> QWidget:
        tab = QWidget()
        tab.setObjectName('TabPage')
        layout = QHBoxLayout(tab)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(6)

        # Left: destination / edge lists
        list_card = self._card()
        list_layout = QVBoxLayout(list_card)
        list_layout.setContentsMargins(10, 10, 10, 10)
        list_layout.setSpacing(8)

        list_header = QHBoxLayout()
        list_header.addWidget(self._title('그래프 목록'))
        list_header.addStretch(1)
        self.node_count_label = QLabel('0')
        self.node_count_label.setObjectName('Pill')
        list_header.addWidget(self.node_count_label)
        list_layout.addLayout(list_header)

        self.manage_list_tabs = QTabWidget()
        self.manage_list_tabs.setObjectName('CompactTabs')
        self.manage_list_tabs.setUsesScrollButtons(False)
        self.destination_list = self._configure_scroll_list(QListWidget())
        self.destination_list.itemSelectionChanged.connect(self._on_selection_changed)
        self.edge_list = self._configure_scroll_list(QListWidget())
        self.manage_list_tabs.addTab(self.destination_list, '목적지')
        self.manage_list_tabs.addTab(self.edge_list, '엣지')
        list_layout.addWidget(self.manage_list_tabs, stretch=1)

        list_buttons = QHBoxLayout()
        list_buttons.setSpacing(8)
        reload_btn = QPushButton('새로고침')
        reload_btn.setObjectName('SecondaryButton')
        reload_btn.setFixedHeight(48)
        reload_btn.clicked.connect(self.reload_graph)
        send_btn = QPushButton('이동')
        send_btn.setObjectName('PrimaryButton')
        send_btn.setFixedHeight(48)
        send_btn.clicked.connect(self.send_selected_goal)
        delete_btn = QPushButton('삭제')
        delete_btn.setObjectName('SecondaryButton')
        delete_btn.setFixedHeight(48)
        delete_btn.clicked.connect(self._delete_selected_item)
        list_buttons.addWidget(reload_btn)
        list_buttons.addWidget(send_btn)
        list_buttons.addWidget(delete_btn)
        list_layout.addLayout(list_buttons)

        left_col = QVBoxLayout()
        left_col.setContentsMargins(0, 0, 0, 0)
        left_col.setSpacing(6)
        left_col.addWidget(list_card, stretch=3)
        left_wrap = QWidget()
        left_wrap.setLayout(left_col)
        layout.addWidget(left_wrap, stretch=3)

        # Right: 목적지 편집 (한 화면에 모두 보이도록 로그는 좌측으로 분리)
        right = QVBoxLayout()
        right.setSpacing(6)

        self.edit_card = self._card()
        edit_layout = QVBoxLayout(self.edit_card)
        edit_layout.setContentsMargins(10, 8, 10, 8)
        edit_layout.setSpacing(4)
        edit_layout.addWidget(self._title('목적지 편집'))

        self.destination_edit_tabs = QTabWidget()
        self.destination_edit_tabs.setObjectName('CompactTabs')
        self.destination_edit_tabs.setUsesScrollButtons(False)
        self.destination_edit_tabs.tabBar().setExpanding(True)
        self.destination_edit_tabs.tabBar().setElideMode(Qt.ElideNone)
        basic_tab = QWidget()
        basic_layout = QVBoxLayout(basic_tab)
        basic_layout.setContentsMargins(5, 2, 5, 2)
        basic_layout.setSpacing(2)
        safety_tab = QWidget()
        safety_layout = QVBoxLayout(safety_tab)
        safety_layout.setContentsMargins(8, 6, 8, 6)
        safety_layout.setSpacing(8)
        route_tab = QWidget()
        route_layout = QVBoxLayout(route_tab)
        route_layout.setContentsMargins(8, 6, 8, 6)
        route_layout.setSpacing(8)
        bell_tab = self._build_bell_edit_tab()
        self.destination_edit_tabs.addTab(basic_tab, '기본')
        self.destination_edit_tabs.addTab(safety_tab, '안전')
        self.destination_edit_tabs.addTab(route_tab, '연결')
        self.destination_edit_tabs.addTab(bell_tab, '호출벨')
        self.destination_edit_tabs.currentChanged.connect(self._on_destination_edit_tab_changed)
        edit_layout.addWidget(self.destination_edit_tabs, stretch=1)

        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText('예: home')
        self.type_combo = QComboBox()
        self.type_combo.addItems(['home', 'station', 'waypoint', 'charger', 'pickup', 'drop'])
        self._configure_scroll_combo(self.type_combo)
        self.x_spin = self._spin()
        self.y_spin = self._spin()
        self.yaw_spin = self._spin(-6.283, 6.283, 3)
        # 노드별 최대 직선 속도(m/s). 0.00 = 제한 없음(컨트롤러 기본 최고속).
        # 이 노드를 지나면 다음 노드까지 이 속도로 주행한다.
        self.vel_spin = self._spin(0.0, 1.0, 2)
        self.vel_spin.setToolTip('0.00 = 제한 없음 (이 노드를 지나면 이 속도로 주행)')
        # 노드 도착 후 다음 구간/미션으로 넘어가기 전 정지 대기 시간.
        self.wait_spin = self._spin(0.0, 3600.0, 1)
        self.wait_spin.setSingleStep(1.0)
        self.wait_spin.setSuffix(' 초')
        self.wait_spin.setToolTip('0 = 대기 없음, 도착 후 정지 상태로 기다릴 시간')
        for widget in (
            self.name_edit, self.type_combo,
            self.x_spin, self.y_spin, self.yaw_spin, self.vel_spin,
            self.wait_spin,
        ):
            widget.setFixedHeight(28)
            widget.setProperty('compactField', True)
            # 좁은 화면에서 우측이 잘리지 않도록 뷰포트 폭까지 줄어들 수 있게 한다.
            # (0 은 minimumSizeHint 를 못 이기므로 0보다 큰 작은 값으로 강제한다)
            widget.setMinimumWidth(50)
            widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        for spin in (
            self.x_spin, self.y_spin, self.yaw_spin, self.vel_spin,
            self.wait_spin,
        ):
            spin.setButtonSymbols(QAbstractSpinBox.UpDownArrows)

        form = QFormLayout()
        form.setLabelAlignment(Qt.AlignRight)
        form.setFieldGrowthPolicy(QFormLayout.ExpandingFieldsGrow)
        form.setRowWrapPolicy(QFormLayout.WrapLongRows)
        form.setHorizontalSpacing(8)
        form.setVerticalSpacing(1)
        # 1) 기본 정보: 목적지 식별 정보
        name_type_row = QHBoxLayout()
        name_type_row.setContentsMargins(0, 0, 0, 0)
        name_type_row.setSpacing(8)
        for label_text, widget in (
            ('이름', self.name_edit),
            ('타입', self.type_combo),
        ):
            cell = QVBoxLayout()
            cell.setContentsMargins(0, 0, 0, 0)
            cell.setSpacing(2)
            cap = QLabel(label_text)
            cap.setObjectName('FieldLabel')
            cell.addWidget(cap)
            cell.addWidget(widget)
            wrapper = QWidget()
            wrapper.setLayout(cell)
            wrapper.setMinimumWidth(0)
            name_type_row.addWidget(wrapper, stretch=1)
        name_type_holder = QWidget()
        name_type_holder.setLayout(name_type_row)
        name_type_holder.setMinimumHeight(41)
        form.addRow('기본 정보', name_type_holder)

        line = QFrame()
        line.setObjectName('FormSeparator')
        line.setFrameShape(QFrame.HLine)
        line.setFixedHeight(1)
        form.addRow(line)

        # 2) 위치: 지도상의 위치와 최종 정렬 방향
        coord_row = QHBoxLayout()
        coord_row.setContentsMargins(0, 0, 0, 0)
        coord_row.setSpacing(8)
        for label_text, widget in (
            ('X (m)', self.x_spin),
            ('Y (m)', self.y_spin),
            ('Yaw (rad)', self.yaw_spin),
        ):
            cell = QVBoxLayout()
            cell.setContentsMargins(0, 0, 0, 0)
            cell.setSpacing(2)
            cap = QLabel(label_text)
            cap.setObjectName('FieldLabel')
            cell.addWidget(cap)
            cell.addWidget(widget)
            wrapper = QWidget()
            wrapper.setLayout(cell)
            wrapper.setMinimumWidth(0)
            coord_row.addWidget(wrapper, stretch=1)
        coord_holder = QWidget()
        coord_holder.setLayout(coord_row)
        coord_holder.setMinimumHeight(41)
        form.addRow('위치', coord_holder)

        line = QFrame()
        line.setObjectName('FormSeparator')
        line.setFrameShape(QFrame.HLine)
        line.setFixedHeight(1)
        form.addRow(line)

        # 3) 주행 설정: 이 노드 이후 속도와 이 노드 도착 후 대기시간
        drive_row = QHBoxLayout()
        drive_row.setContentsMargins(0, 0, 0, 0)
        drive_row.setSpacing(8)
        for label_text, widget in (
            ('속도 제한 (m/s)', self.vel_spin),
            ('도착 대기 (s)', self.wait_spin),
        ):
            cell = QVBoxLayout()
            cell.setContentsMargins(0, 0, 0, 0)
            cell.setSpacing(2)
            cap = QLabel(label_text)
            cap.setObjectName('FieldLabel')
            cell.addWidget(cap)
            cell.addWidget(widget)
            wrapper = QWidget()
            wrapper.setLayout(cell)
            wrapper.setMinimumWidth(0)
            drive_row.addWidget(wrapper, stretch=1)
        drive_holder = QWidget()
        drive_holder.setLayout(drive_row)
        drive_holder.setMinimumHeight(41)
        form.addRow('주행 설정', drive_holder)
        basic_layout.addLayout(form)

        action_row = QHBoxLayout()
        action_row.setContentsMargins(0, 0, 0, 0)
        action_row.setSpacing(8)

        # 로봇 작업 노드: 도착 시 비전 서버에 도킹 완료를 알리고 로봇 완료까지 대기한다.
        self.robot_work_check = QPushButton('로봇 작업')
        self.robot_work_check.setCheckable(True)
        self.robot_work_check.setObjectName('NodeOptionButton')
        self.robot_work_check.setFixedHeight(28)
        self.robot_work_check.setToolTip(
            '선택하면 이 노드 도착 시 로봇 작업(Pick/Place)을 요청하고 '
            '완료 신호를 받아야 다음 미션으로 넘어갑니다.'
        )
        action_row.addWidget(self.robot_work_check, stretch=1)

        # 작업 종류는 local_graph.json 의 work_job 으로 저장되고, vision_robot_bridge 가
        # pick -> DOCK_DONE_FOR_PICK, place -> DOCK_DONE_FOR_PLACE 로 보낸다.
        self.work_job_combo = QComboBox()
        self.work_job_combo.addItem('Pick (비전 보정 집기)', 'pick')
        self.work_job_combo.addItem('Place (내려놓기)', 'place')
        self.work_job_combo.setFixedHeight(28)
        self.work_job_combo.setToolTip('로봇 작업 노드에서 수행할 작업 종류')
        self.work_job_combo.setEnabled(False)
        self.robot_work_check.toggled.connect(self.work_job_combo.setEnabled)
        action_row.addWidget(self.work_job_combo, stretch=1)

        # 급회전 티칭 노드: 경로를 이 노드에서 끊어 정지한 뒤 다음 구간 방향으로
        # 제자리 회전한다. 정렬이 끝나야 다음 구간 주행을 시작한다.
        self.stop_turn_check = QPushButton('정지 회전')
        self.stop_turn_check.setCheckable(True)
        self.stop_turn_check.setObjectName('NodeOptionButton')
        self.stop_turn_check.setFixedHeight(28)
        self.stop_turn_check.setToolTip(
            '선택하면 이 노드에 완전히 정지한 뒤 다음 연결 노드 방향으로 '
            '제자리 회전하고, 방향 정렬 완료 후 다시 출발합니다.'
        )
        action_row.addWidget(self.stop_turn_check, stretch=1)
        basic_layout.addLayout(action_row)
        basic_layout.addStretch(1)

        # 좁은 구역 시작/종료 마커. ON 노드를 통과하면 아래 프로파일을 적용하고,
        # OFF 노드를 통과할 때까지 목적지가 바뀌어도 그대로 유지한다.
        self.narrow_zone_combo = QComboBox()
        self.narrow_zone_combo.addItem('좁은 구역 변경 없음', '')
        self.narrow_zone_combo.addItem('좁은 구역 ON (진입)', 'on')
        self.narrow_zone_combo.addItem('좁은 구역 OFF (해제)', 'off')
        self.narrow_zone_combo.setToolTip(
            'ON 노드 도착 시 좁은 구역 라이다 설정을 적용하고, '
            'OFF 노드 도착 시 시작 때의 일반 구역 설정으로 복구합니다.'
        )
        safety_layout.addWidget(self.narrow_zone_combo)

        self.narrow_stop_spin = self._spin(0.05, 5.0, 2)
        self.narrow_stop_spin.setValue(0.40)
        self.narrow_clear_spin = self._spin(0.05, 5.0, 2)
        self.narrow_clear_spin.setValue(0.50)
        self.narrow_angle_spin = self._spin(1.0, 180.0, 1)
        self.narrow_angle_spin.setValue(35.0)
        self.narrow_timeout_spin = self._spin(0.0, 10.0, 1)
        self.narrow_timeout_spin.setValue(0.5)
        for widget in (
            self.narrow_zone_combo,
            self.narrow_stop_spin,
            self.narrow_clear_spin,
            self.narrow_angle_spin,
            self.narrow_timeout_spin,
        ):
            widget.setProperty('compactField', True)
        narrow_row = QHBoxLayout()
        narrow_row.setContentsMargins(0, 0, 0, 0)
        narrow_row.setSpacing(8)
        for label_text, widget in (
            ('정지거리(m)', self.narrow_stop_spin),
            ('해제거리(m)', self.narrow_clear_spin),
            ('전방각도(±°)', self.narrow_angle_spin),
            ('제한시간(s)', self.narrow_timeout_spin),
        ):
            cell = QVBoxLayout()
            cell.setContentsMargins(0, 0, 0, 0)
            cell.setSpacing(2)
            cap = QLabel(label_text)
            cap.setObjectName('FieldLabel')
            cell.addWidget(cap)
            cell.addWidget(widget)
            wrapper = QWidget()
            wrapper.setLayout(cell)
            wrapper.setMinimumWidth(0)
            narrow_row.addWidget(wrapper, stretch=1)
        narrow_holder = QWidget()
        narrow_holder.setLayout(narrow_row)
        narrow_holder.setToolTip(
            '좁은 구역 ON 시 사용할 전방 장애물 감지 범위입니다. '
            '해제거리는 정지거리보다 크거나 같아야 합니다.'
        )
        safety_layout.addWidget(narrow_holder)

        self.lidar_yaw_offset_spin = self._spin(-180.0, 180.0, 1)
        self.lidar_yaw_offset_spin.setValue(0.0)
        self.lidar_yaw_offset_spin.setSuffix('°')
        self.lidar_yaw_offset_spin.setProperty('compactField', True)
        self.lidar_yaw_offset_spin.setToolTip(
            '로봇 정면에 둔 물체가 HMI에서 +10°로 표시되면 +10°, '
            '-10°로 표시되면 -10°를 입력합니다.'
        )
        yaw_offset_form = QFormLayout()
        yaw_offset_form.setContentsMargins(0, 0, 0, 0)
        yaw_offset_form.addRow('라이다 정면 영점 보정', self.lidar_yaw_offset_spin)
        safety_layout.addLayout(yaw_offset_form)
        safety_layout.addStretch(1)

        edit_buttons = QHBoxLayout()
        edit_buttons.setSpacing(6)
        current_btn = QPushButton('현재위치')
        current_btn.setObjectName('SecondaryButton')
        current_btn.setFixedHeight(40)
        current_btn.clicked.connect(self.fill_with_current_pose)
        save_btn = QPushButton('저장')
        save_btn.setObjectName('PrimaryButton')
        save_btn.setFixedHeight(40)
        save_btn.clicked.connect(self.save_destination)
        new_btn = QPushButton('새로 추가')
        new_btn.setObjectName('SecondaryButton')
        new_btn.setFixedHeight(40)
        new_btn.clicked.connect(self._start_new_destination)
        for _btn in (current_btn, save_btn, new_btn):
            _btn.setMinimumWidth(50)
        edit_buttons.addWidget(current_btn, stretch=1)
        edit_buttons.addWidget(save_btn, stretch=1)
        edit_buttons.addWidget(new_btn, stretch=1)
        edit_layout.addLayout(edit_buttons)

        self.edge_from_combo = QComboBox()
        self.edge_to_combo = QComboBox()
        self.edge_direction_combo = QComboBox()
        self.edge_direction_combo.addItem('양방향', True)
        self.edge_direction_combo.addItem('단방향', False)
        for combo in (self.edge_from_combo, self.edge_to_combo, self.edge_direction_combo):
            combo.setFixedHeight(38)
            combo.setMinimumWidth(40)
            combo.setProperty('compactField', True)
            combo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            self._configure_scroll_combo(combo)

        # from → to + 방향 + 연결추가 를 한 줄에 (좁은 폭에서도 줄어들도록)
        edge_row = QHBoxLayout()
        edge_row.setSpacing(6)
        add_edge_btn = QPushButton('연결추가')
        add_edge_btn.setObjectName('SecondaryButton')
        add_edge_btn.setFixedHeight(38)
        add_edge_btn.setMinimumWidth(48)
        add_edge_btn.clicked.connect(self.add_edge)
        arrow_label = QLabel('→')
        arrow_label.setAlignment(Qt.AlignCenter)
        edge_row.addWidget(self.edge_from_combo, stretch=3)
        edge_row.addWidget(arrow_label)
        edge_row.addWidget(self.edge_to_combo, stretch=3)
        edge_row.addWidget(self.edge_direction_combo, stretch=2)

        route_layout.addWidget(self._title('경로 연결 (edges)'))
        route_layout.addLayout(edge_row)
        route_layout.addWidget(add_edge_btn)

        spawn_row = QHBoxLayout()
        spawn_row.setSpacing(6)
        self.home_spawn_combo = QComboBox()
        self.home_spawn_combo.setFixedHeight(38)
        self.home_spawn_combo.setMinimumWidth(48)
        self.home_spawn_combo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self._configure_scroll_combo(self.home_spawn_combo)
        self.home_spawn_btn = QPushButton('스폰')
        self.home_spawn_btn.setObjectName('SecondaryButton')
        self.home_spawn_btn.setFixedHeight(38)
        self.home_spawn_btn.setMinimumWidth(72)
        self.home_spawn_btn.clicked.connect(self.spawn_from_home)
        spawn_row.addWidget(self.home_spawn_combo, stretch=1)
        spawn_row.addWidget(self.home_spawn_btn)
        route_layout.addWidget(self._title('홈·스테이션 스폰 (초기 위치 재설정)'))
        route_layout.addLayout(spawn_row)
        route_layout.addStretch(1)
        right.addWidget(self.edit_card, stretch=1)

        # 동작 로그 섹션 제거(요청). 로깅은 내부 버퍼(_log_lines)에만 유지된다.

        right_wrap = QWidget()
        right_wrap.setLayout(right)
        layout.addWidget(right_wrap, stretch=7)
        return tab

    def _build_bell_edit_tab(self) -> QWidget:
        tabs = QTabWidget()
        tabs.setObjectName('BellTabs')
        tabs.setUsesScrollButtons(False)
        tabs.tabBar().setExpanding(True)
        tabs.tabBar().setElideMode(Qt.ElideNone)
        tabs.addTab(self._build_bell_register_tab(), '등록')
        tabs.addTab(self._build_bell_modify_tab(), '수정')
        tabs.currentChanged.connect(self._on_bell_sub_tab_changed)
        self.bell_sub_tabs = tabs
        return tabs

    def _bell_id_banner(self, text: str) -> QLabel:
        label = QLabel(text)
        label.setObjectName('BellIdLabel')
        label.setAlignment(Qt.AlignVCenter | Qt.AlignLeft)
        label.setWordWrap(False)
        label.setFixedHeight(32)
        return label

    def _bell_caption(self, text: str) -> QLabel:
        label = QLabel(f'{text}:')
        label.setObjectName('BellCaption')
        label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        label.setFixedWidth(96)
        return label

    def _labeled_field(self, caption: str, widget: QWidget) -> QWidget:
        wrap = QWidget()
        row = QHBoxLayout(wrap)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)
        row.addWidget(self._bell_caption(caption))
        widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        row.addWidget(widget, stretch=1)
        return wrap

    def _bell_station_combo(self) -> QComboBox:
        combo = QComboBox()
        combo.setObjectName('BellSelect')
        combo.setFixedHeight(34)
        combo.setMinimumWidth(50)
        combo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self._configure_scroll_combo(combo)
        combo.setMaxVisibleItems(10)
        return combo

    def _bell_action_button(self, text: str, primary: bool) -> QPushButton:
        button = QPushButton(text)
        button.setObjectName('BellPrimary' if primary else 'BellSecondary')
        button.setFixedHeight(36)
        button.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        return button

    def _build_bell_register_tab(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(5)

        self.bell_scan_btn = self._bell_action_button('스캔 시작', True)
        self.bell_scan_btn.setCheckable(True)
        self.bell_scan_btn.toggled.connect(self._on_bell_scan_toggled)
        layout.addWidget(self.bell_scan_btn)

        self.bell_last_label = QLabel('없음')
        self.bell_last_label.setObjectName('HintLabel')
        self.bell_last_label.setWordWrap(False)
        self.bell_last_label.setFixedHeight(28)
        layout.addWidget(self._labeled_field('마지막 수신', self.bell_last_label))

        self.bell_id_label = self._bell_id_banner('벨을 스캔하세요')
        self.bell_reg_status_label = QLabel('-')
        self.bell_reg_status_label.setObjectName('HintLabel')
        self.bell_reg_status_label.setAlignment(Qt.AlignVCenter | Qt.AlignRight)
        self.bell_reg_status_label.setWordWrap(False)
        self.bell_reg_status_label.setFixedHeight(32)
        self.bell_reg_status_label.setMinimumWidth(72)
        id_wrap = QWidget()
        id_wrap.setFixedHeight(32)
        id_row = QHBoxLayout(id_wrap)
        id_row.setContentsMargins(0, 0, 0, 0)
        id_row.setSpacing(8)
        id_row.addWidget(self.bell_id_label, stretch=1)
        id_row.addWidget(self.bell_reg_status_label)
        layout.addWidget(self._labeled_field('벨 ID', id_wrap))

        self.bell_name_combo = self._bell_station_combo()
        layout.addWidget(self._labeled_field('목적지', self.bell_name_combo))

        self.bell_register_btn = self._bell_action_button('등록', True)
        self.bell_register_btn.setEnabled(False)
        self.bell_register_btn.clicked.connect(self.register_selected_bell)
        layout.addWidget(self.bell_register_btn)

        self.bell_scan_combo = self._bell_station_combo()
        self.bell_scan_combo.currentIndexChanged.connect(self._on_bell_scan_selected)
        layout.addWidget(self._labeled_field('최근 스캔', self.bell_scan_combo))
        self._populate_bell_scan_list()
        layout.addStretch(1)
        return tab

    def _build_bell_modify_tab(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(6)

        self.bell_select_combo = self._bell_station_combo()
        self.bell_select_combo.currentIndexChanged.connect(self._on_bell_list_selected)
        layout.addWidget(self._labeled_field('등록된 벨', self.bell_select_combo))

        self.bell_edit_name_combo = self._bell_station_combo()
        layout.addWidget(self._labeled_field('목적지', self.bell_edit_name_combo))

        action_row = QHBoxLayout()
        action_row.setSpacing(6)
        self.bell_remap_btn = self._bell_action_button('목적지 변경', True)
        self.bell_remap_btn.setEnabled(False)
        self.bell_remap_btn.clicked.connect(self.remap_selected_bell)
        self.bell_delete_btn = self._bell_action_button('삭제', False)
        self.bell_delete_btn.setEnabled(False)
        self.bell_delete_btn.clicked.connect(self.delete_selected_bell)
        action_row.addWidget(self.bell_remap_btn)
        action_row.addWidget(self.bell_delete_btn)
        layout.addLayout(action_row)
        layout.addStretch(1)
        return tab

    # ------------------------------------------------------------------
    # UI primitives
    # ------------------------------------------------------------------
    def _spin(self, min_value=-999.0, max_value=999.0, decimals=3) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(min_value, max_value)
        spin.setDecimals(decimals)
        spin.setSingleStep(0.05)
        return spin

    def _card(self) -> QFrame:
        frame = QFrame()
        frame.setObjectName('Card')
        return frame

    def _title(self, text: str) -> QLabel:
        label = QLabel(text)
        label.setObjectName('SectionTitle')
        return label

    def _configure_scroll_list(self, widget: QListWidget) -> QListWidget:
        widget.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        widget.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        widget.setUniformItemSizes(True)
        widget.setVerticalScrollMode(QAbstractItemView.ScrollPerPixel)
        widget.setHorizontalScrollMode(QAbstractItemView.ScrollPerPixel)
        widget.setSizeAdjustPolicy(QAbstractScrollArea.AdjustIgnored)
        widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        widget.setMinimumHeight(72)
        return widget

    def _configure_scroll_combo(self, combo: QComboBox) -> None:
        combo.setMaxVisibleItems(8)
        combo.view().setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        combo.view().setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)

    def _apply_dark_theme(self) -> None:
        # Touch-first theme: interactive elements are visually distinct from
        # static cards (lighter fill + thick border), all touch targets are
        # large, and every press gives a strong color-inversion feedback.
        self.setStyleSheet("""
            QWidget {
                background: #0b1220;
                color: #cbd5e1;
                font-family: "Noto Sans CJK KR", "Noto Sans", "Arial";
                font-size: 14px;
            }
            QLabel#HeaderTitle {
                font-size: 18px;
                font-weight: 700;
                color: #e2e8f0;
                padding-right: 8px;
                letter-spacing: 0.4px;
            }
            QLabel#SectionTitle {
                color: #e2e8f0;
                font-size: 14px;
                font-weight: 700;
            }
            QLabel#HintLabel {
                color: #94a3b8;
                font-size: 13px;
            }
            QLabel#BellIdLabel {
                background: #0f1729;
                border: 1px solid #3b82f6;
                border-radius: 8px;
                color: #dbeafe;
                font-size: 15px;
                font-weight: 700;
                padding: 2px 8px;
            }
            QListWidget#BellList::item {
                font-size: 16px;
                font-weight: 700;
                padding: 10px 8px;
            }
            QLabel#AlarmBanner {
                background: #14532d;
                border: 2px solid #166534;
                border-radius: 10px;
                color: #86efac;
                font-size: 22px;
                font-weight: 700;
            }
            QLabel#AlarmBanner[state="alert"] {
                background: #7f1d1d;
                border: 2px solid #b91c1c;
                color: #fecaca;
            }
            QLabel#AlarmBanner[state="warn"] {
                background: #713f12;
                border: 2px solid #92400e;
                color: #fcd34d;
            }
            QLabel#AlarmDetail {
                color: #e2e8f0;
                font-size: 15px;
                line-height: 1.4;
            }
            QLabel#FieldLabel {
                color: #94a3b8;
                font-size: 12px;
                font-weight: 600;
                letter-spacing: 0.4px;
            }
            QLabel#BellCaption {
                color: #94a3b8;
                font-size: 13px;
                font-weight: 700;
            }
            QComboBox#BellSelect {
                font-size: 14px;
                font-weight: 700;
                min-height: 34px;
                padding: 2px 8px;
            }
            QComboBox#BellSelect QAbstractItemView {
                font-size: 14px;
                font-weight: 700;
                padding: 2px;
            }
            QTabWidget#BellTabs::pane {
                border: 1px solid #33486f;
                border-radius: 0 8px 8px 8px;
                background: #080e1b;
                top: -1px;
                padding: 4px;
            }
            QTabWidget#BellTabs QTabBar::tab {
                padding: 4px 10px;
                min-width: 56px;
                margin-right: 2px;
                font-size: 13px;
            }
            QPushButton#BellPrimary {
                background: #1d4ed8;
                border: 2px solid #3b82f6;
                color: #ffffff;
                font-size: 15px;
                font-weight: 700;
                padding: 4px 10px;
            }
            QPushButton#BellPrimary:hover { background: #2563eb; }
            QPushButton#BellPrimary:pressed {
                background: #60a5fa;
                border: 2px solid #dbeafe;
            }
            QPushButton#BellPrimary:disabled {
                background: #1e293b;
                border: 2px solid #334155;
                color: #64748b;
            }
            QPushButton#BellSecondary {
                font-size: 15px;
                font-weight: 700;
                padding: 4px 10px;
            }
            QLabel#Pill {
                background: #111a2c;
                border: 1px solid #1f2a44;
                border-radius: 12px;
                color: #cbd5e1;
                font-size: 13px;
                font-weight: 600;
                padding: 6px 12px;
            }
            QLabel#Pill[level="ok"] {
                border: 1px solid #166534;
                color: #86efac;
            }
            QLabel#Pill[level="warn"] {
                border: 1px solid #92400e;
                color: #fcd34d;
            }
            QLabel#Pill[level="alert"] {
                border: 1px solid #991b1b;
                color: #fca5a5;
            }
            QLabel#StateBig {
                background: #0f1729;
                border: 1px solid #1f2a44;
                border-radius: 10px;
                color: #cbd5e1;
                font-size: 17px;
                font-weight: 700;
                padding: 2px 8px;
            }
            QLabel#StateBig[state="moving"] {
                border: 2px solid #1d4ed8;
                color: #93c5fd;
            }
            QLabel#StateBig[state="estop"] {
                border: 2px solid #b91c1c;
                color: #fca5a5;
            }
            QLabel#StateBig[state="manual"] {
                border: 2px solid #f59e0b;
                color: #fcd34d;
            }
            QPushButton#ModeButton {
                font-size: 15px;
                padding: 4px 6px;
            }
            QPushButton#ModeButton[manual="true"] {
                background: #0f1729;
                border: 2px solid #f59e0b;
                color: #fcd34d;
            }
            QPushButton#JogButton {
                border-radius: 14px;
                font-size: 22px;
                font-weight: 800;
            }
            QLabel#JogCenter {
                background: #0a1020;
                border: 2px dashed #334155;
                border-radius: 14px;
                color: #e2e8f0;
                font-size: 16px;
                font-weight: 700;
            }
            QPushButton#SpeedButton {
                font-size: 14px;
                padding: 2px 4px;
            }
            QPushButton#SpeedButton:checked {
                background: #1d4ed8;
                border: 2px solid #60a5fa;
                color: #ffffff;
            }
            QPushButton#StatusResetButton {
                background: #7f1d1d;
                border: 2px solid #ef4444;
                color: #fee2e2;
                font-size: 16px;
                font-weight: 700;
            }
            QPushButton#StatusResetButton:hover {
                background: #991b1b;
            }
            QFrame#Card {
                background: #0f1729;
                border: 1px solid #1f2a44;
                border-radius: 10px;
            }
            QFrame#FormSeparator {
                background: #334155;
                border: none;
                min-height: 1px;
                max-height: 1px;
            }
            QWidget#TabPage {
                background: #0a1020;
            }
            QWidget#StationButtonWrap {
                background: transparent;
            }
            QScrollArea#StationScroll {
                background: transparent;
                border: none;
            }
            QScrollArea#StationScroll > QWidget > QWidget {
                background: transparent;
            }
            QTabWidget::pane {
                border: 2px solid #33486f;
                border-radius: 0 8px 8px 8px;
                background: #080e1b;
                top: -1px;
                padding: 6px;
            }
            QTabBar::tab {
                background: #1b2740;
                color: #a8b6cc;
                padding: 8px 12px;
                margin-right: 3px;
                border: 2px solid #33486f;
                border-bottom: none;
                border-top-left-radius: 10px;
                border-top-right-radius: 10px;
                font-size: 15px;
                font-weight: 700;
                min-width: 72px;
            }
            QTabBar::tab:selected {
                background: #1d4ed8;
                color: #ffffff;
                border: 2px solid #60a5fa;
                border-bottom: 2px solid #1d4ed8;
            }
            QTabBar::tab:hover:!selected {
                color: #ffffff;
                background: #29416a;
                border-color: #4f6f9f;
            }
            QTabWidget#CompactTabs QTabBar::tab {
                padding: 6px 8px;
                min-width: 44px;
                margin-right: 2px;
                font-size: 14px;
            }

            QListWidget, QTextEdit {
                background: #0a1020;
                border: 1px solid #1f2a44;
                border-radius: 8px;
                color: #cbd5e1;
                padding: 4px;
                font-size: 14px;
            }
            QLineEdit, QComboBox, QDoubleSpinBox {
                background: #0a1020;
                border: 2px solid #2a3a5e;
                border-radius: 8px;
                color: #e2e8f0;
                padding: 6px 10px;
                font-size: 15px;
                selection-background-color: #1d4ed8;
            }
            QLineEdit:focus, QComboBox:focus, QDoubleSpinBox:focus {
                border: 2px solid #2563eb;
            }
            QComboBox::drop-down { width: 40px; }
            QComboBox QAbstractItemView {
                background: #0f1729;
                border: 1px solid #2a3a5e;
                font-size: 16px;
            }
            QComboBox QAbstractItemView::item {
                min-height: 36px;
                padding: 4px 10px;
            }
            QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {
                width: 36px;
            }
            QLineEdit[compactField="true"],
            QComboBox[compactField="true"],
            QDoubleSpinBox[compactField="true"] {
                padding: 0px 4px;
                font-size: 12px;
                border-radius: 5px;
            }
            QComboBox[compactField="true"]::drop-down { width: 24px; }
            QDoubleSpinBox[compactField="true"]::up-button,
            QDoubleSpinBox[compactField="true"]::down-button {
                width: 20px;
            }
            QListWidget::item {
                background: transparent;
                border-radius: 8px;
                margin: 1px;
                padding: 8px 10px;
                color: #cbd5e1;
                font-size: 15px;
            }
            QListWidget::item:selected {
                background: #1e3a8a;
                color: #f8fafc;
            }
            QListWidget::item:hover { background: #131c33; }

            QPushButton {
                background: #1b2740;
                border: 2px solid #33486f;
                border-radius: 10px;
                color: #e2e8f0;
                font-weight: 700;
                font-size: 15px;
                padding: 8px 14px;
            }
            QPushButton:hover {
                background: #223153;
                border: 2px solid #3f5a8a;
            }
            QPushButton:pressed {
                background: #2563eb;
                border: 2px solid #93c5fd;
                color: #ffffff;
            }
            QPushButton:disabled {
                color: #475569;
                border-color: #1e293b;
                background: #0d1426;
            }
            QPushButton#PrimaryButton {
                background: #1d4ed8;
                border: 2px solid #3b82f6;
                color: #ffffff;
                font-size: 18px;
            }
            QPushButton#PrimaryButton:hover { background: #2563eb; }
            QPushButton#PrimaryButton:pressed {
                background: #60a5fa;
                border: 2px solid #dbeafe;
            }
            QPushButton#CompleteButton {
                background: #15803d;
                border: 3px solid #22c55e;
                border-radius: 12px;
                color: #ffffff;
                font-size: 26px;
                font-weight: 800;
                letter-spacing: 1px;
            }
            QPushButton#CompleteButton:hover { background: #16a34a; }
            QPushButton#CompleteButton:pressed {
                background: #4ade80;
                border: 3px solid #dcfce7;
            }
            QPushButton#CompleteButton:disabled {
                color: #475569;
                border: 3px solid #1e293b;
                background: #0d1426;
            }
            QWidget#DrivePage {
                background: #0b1220;
            }
            QFrame#DriveCard {
                background: #0f1729;
                border: 2px solid #1f2a44;
                border-radius: 14px;
            }
            QFrame#DriveCard[target="true"] {
                border: 3px solid #1d4ed8;
            }
            QLabel#DriveCaption {
                background: transparent;
                color: #94a3b8;
                font-size: 20px;
                font-weight: 700;
                letter-spacing: 2px;
            }
            QLabel#DriveArrow {
                color: #60a5fa;
                font-size: 44px;
                font-weight: 800;
            }
            QLabel#DriveState {
                background: #0f1729;
                border: 2px solid #1f2a44;
                border-radius: 10px;
                color: #cbd5e1;
                font-size: 22px;
                font-weight: 700;
            }
            QLabel#DriveState[state="moving"] {
                border: 2px solid #1d4ed8;
                color: #93c5fd;
            }
            QLabel#DriveState[state="done"] {
                border: 2px solid #16a34a;
                color: #86efac;
            }
            QLabel#DriveState[state="manual"] {
                border: 2px solid #f59e0b;
                color: #fcd34d;
            }
            QLabel#DriveState[state="estop"] {
                background: #450a0a;
                border: 2px solid #ef4444;
                color: #fecaca;
            }
            QPushButton#DriveMenuButton {
                font-size: 20px;
                border-radius: 14px;
            }
            QPushButton#DriveCompleteButton {
                background: #15803d;
                border: 3px solid #22c55e;
                border-radius: 14px;
                color: #ffffff;
                font-size: 34px;
                font-weight: 800;
                letter-spacing: 2px;
            }
            QPushButton#DriveCompleteButton:pressed {
                background: #4ade80;
                border: 3px solid #dcfce7;
            }
            QPushButton#DriveCompleteButton:disabled {
                color: #475569;
                border: 3px solid #1e293b;
                background: #0d1426;
            }
            QPushButton#ObstacleToggle {
                background: #0d1426;
                border: 2px solid #334155;
                border-radius: 10px;
                color: #cbd5e1;
                font-size: 16px;
                font-weight: 700;
            }
            QPushButton#ObstacleToggle:hover { border-color: #475569; }
            QPushButton#ObstacleToggle:checked {
                background: #7f1d1d;
                border: 2px solid #f87171;
                color: #fee2e2;
            }
            QPushButton#ObstacleToggle:checked:hover { background: #991b1b; }
            QPushButton[active="true"] {
                background: #1e3a8a;
                border: 2px solid #38bdf8;
                color: #ffffff;
            }
            QPushButton#SecondaryButton {
                background: #1b2740;
                border: 2px solid #33486f;
                color: #e2e8f0;
            }
            QPushButton#NodeOptionButton {
                background: #111a2c;
                border: 2px solid #334155;
                border-radius: 6px;
                color: #94a3b8;
                font-size: 12px;
                padding: 1px 8px;
            }
            QPushButton#NodeOptionButton:checked {
                background: #1d4ed8;
                border: 2px solid #60a5fa;
                color: #ffffff;
            }
            QPushButton#GhostButton {
                background: transparent;
                border: 1px solid #2a3a5e;
                color: #94a3b8;
                font-size: 13px;
                font-weight: 600;
            }
            QPushButton#GhostButton:hover { color: #cbd5e1; }
            QPushButton#QuickButton {
                background: #1b2740;
                border: 2px solid #33486f;
                border-radius: 12px;
                font-size: 18px;
                font-weight: 700;
                color: #f1f5f9;
                padding: 6px 8px;
            }
            QPushButton#QuickButton:hover {
                border: 2px solid #3f5a8a;
                background: #223153;
            }
            QPushButton#QuickButton:pressed {
                background: #2563eb;
                border: 2px solid #93c5fd;
            }
            QPushButton#QuickButton[active="true"] {
                background: #1e3a8a;
                border: 3px solid #38bdf8;
                color: #ffffff;
            }
            QPushButton#AlarmPrimaryButton {
                background: #1d4ed8;
                border: 2px solid #3b82f6;
                color: #ffffff;
                font-size: 18px;
                font-weight: 700;
            }
            QPushButton#AlarmPrimaryButton:hover {
                background: #2563eb;
            }
            QPushButton#DangerButton {
                background: #b91c1c;
                border: 2px solid #ef4444;
                color: #fef2f2;
                font-size: 16px;
                font-weight: 700;
                letter-spacing: 1px;
            }
            QPushButton#DangerButton:hover { background: #dc2626; }
            QPushButton#DangerButton:pressed {
                background: #f87171;
                border: 2px solid #fecaca;
            }
            QPushButton#ExitButton {
                background: #991b1b;
                border: 2px solid #ef4444;
                color: #ffffff;
                font-size: 16px;
                font-weight: 800;
                letter-spacing: 1px;
            }
            QPushButton#ExitButton:hover { background: #b91c1c; }
            QPushButton#ExitButton:pressed {
                background: #ef4444;
                border: 2px solid #fecaca;
            }
            QMessageBox QLabel { font-size: 15px; }
            QMessageBox QPushButton {
                min-width: 110px;
                min-height: 44px;
            }
            QDialog { background: #0f1729; }

            QScrollBar:vertical {
                background: #0a1020;
                width: 18px;
                margin: 0;
            }
            QScrollBar::handle:vertical {
                background: #2a3a5e;
                border-radius: 9px;
                min-height: 36px;
            }
            QScrollBar::handle:vertical:hover { background: #3f5a8a; }
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
            QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: transparent; }
        """)

    # ------------------------------------------------------------------
    # Graph load / save
    # ------------------------------------------------------------------
    def reload_graph(self) -> None:
        try:
            with self.graph_path.open('r') as f:
                data = json.load(f)
            if not isinstance(data, dict):
                raise ValueError('graph file must contain a JSON object')
            self.nodes = data.get('nodes', []) or []
            self.edges = data.get('edges', []) or []
            self._extra_graph_keys = {
                key: value for key, value in data.items()
                if key not in ('nodes', 'edges')
            }
            profiles = self._extra_graph_keys.get('obstacle_zone_profiles', {})
            narrow = profiles.get('narrow', {}) if isinstance(profiles, dict) else {}
            if isinstance(narrow, dict):
                self.narrow_stop_spin.setValue(
                    float(narrow.get('stop_distance_m', 0.40))
                )
                self.narrow_clear_spin.setValue(
                    float(narrow.get('clear_distance_m', 0.50))
                )
                self.narrow_angle_spin.setValue(
                    float(narrow.get('front_angle_deg', 35.0))
                )
                self.narrow_timeout_spin.setValue(
                    float(narrow.get('timeout_sec', 0.5))
                )
            self.lidar_yaw_offset_spin.setValue(
                float(self._extra_graph_keys.get(
                    'obstacle_lidar_yaw_offset_deg', 0.0
                ))
            )
            self._populate_destinations()
            self._populate_edges()
            self._populate_quick_buttons()
            self._populate_edge_combos()
            self._populate_spawn_combos()
            self._load_sequences_from_graph()
            self._populate_seq_bells()
            self._populate_seq_palette()
            self._seq_edit_refresh_list()
            self._update_seq_edit_ui()
            self._load_bell_map_into_ui()
            self.map_widget.set_graph(self.nodes, self.edges)
            self._set_label_text(self.node_count_label, f'{len(self.nodes)}')
            self._log(f'목적지 {len(self.nodes)}개 로드')
            problems = self._graph_integrity_problems()
            if problems:
                preview = ' / '.join(text for _kind, text in problems[:3])
                extra = f' 외 {len(problems) - 3}건' if len(problems) > 3 else ''
                self._log(f'그래프 검사: {preview}{extra}', alarm=True)
        except Exception as e:
            self.nodes = []
            self.edges = []
            self._extra_graph_keys = {}
            self.destination_list.clear()
            if hasattr(self, 'edge_list'):
                self.edge_list.clear()
            self._log(f'목적지 로드 실패: {e}', alarm=True)
            QMessageBox.warning(self, '목적지 로드 실패', str(e))

    def _populate_destinations(self) -> None:
        self.destination_list.clear()
        for node in self._sorted_nodes():
            wait_sec = float(node.get('wait_sec', 0.0) or 0.0)
            wait_text = f" · 대기 {wait_sec:g}초" if wait_sec > 0.0 else ""
            item = QListWidgetItem(
                f"{node.get('name', '')}   ({node.get('type', 'station')})"
                f"{wait_text}"
            )
            item.setData(Qt.UserRole, node)
            self.destination_list.addItem(item)

    def _populate_edges(self) -> None:
        if not hasattr(self, 'edge_list'):
            return
        self.edge_list.clear()
        node_by_id = {node.get('id'): node for node in self.nodes}
        edges = sorted(
            self.edges,
            key=lambda edge: (
                natural_name_key(node_by_id.get(edge.get('from_node_id'), {}).get('name', '')),
                natural_name_key(node_by_id.get(edge.get('to_node_id'), {}).get('name', '')),
            ),
        )
        for edge in edges:
            start = node_by_id.get(edge.get('from_node_id'), {})
            end = node_by_id.get(edge.get('to_node_id'), {})
            direction = '↔' if edge_is_bidirectional(edge) else '→'
            item = QListWidgetItem(
                f"{start.get('name', edge.get('from_node_id'))}  {direction}  "
                f"{end.get('name', edge.get('to_node_id'))}    "
                f"len={float(edge.get('length', 0.0)):.2f}"
            )
            item.setData(Qt.UserRole, edge)
            self.edge_list.addItem(item)

    def _clear_layout(self, layout) -> None:
        while layout.count():
            item = layout.takeAt(0)
            widget = item.widget()
            if widget:
                widget.deleteLater()

    def _populate_edge_combos(self) -> None:
        names = [
            n.get('name', '')
            for n in self._sorted_nodes()
            if n.get('name')
        ]
        for combo in (self.edge_from_combo, self.edge_to_combo):
            combo.clear()
            combo.addItems(names)

    def _sorted_nodes(
        self, nodes: Optional[List[Dict[str, Any]]] = None
    ) -> List[Dict[str, Any]]:
        items = list(self.nodes if nodes is None else nodes)
        items.sort(key=lambda node: natural_name_key(node.get('name', '')))
        return items

    def _nodes_of_type(self, *types: str) -> List[Dict[str, Any]]:
        wanted = {str(t).strip().lower() for t in types}
        return self._sorted_nodes([
            node for node in self.nodes
            if str(node.get('type', '')).strip().lower() in wanted
            and node.get('name')
        ])

    def _home_nodes(self) -> List[Dict[str, Any]]:
        return self._nodes_of_type('home')

    def _station_nodes(self) -> List[Dict[str, Any]]:
        return self._nodes_of_type('station')

    def _spawn_nodes(self) -> List[Dict[str, Any]]:
        return self._home_nodes() + self._station_nodes()

    def _populate_spawn_combos(self) -> None:
        for combo in (self.home_spawn_combo, self.manual_spawn_combo):
            selected = combo.currentData()
            combo.clear()
            for label, nodes in (('홈', self._home_nodes()), ('스테이션', self._station_nodes())):
                for node in nodes:
                    name = node.get('name', '')
                    combo.addItem(f'{name} · {label}', name)
            index = combo.findData(selected)
            if index >= 0:
                combo.setCurrentIndex(index)

    def _populate_quick_buttons(self) -> None:
        self._clear_layout(self.quick_layout)
        stations = self._home_nodes()
        page_size = self.STATION_PAGE_SIZE
        page_count = max(1, math.ceil(len(stations) / page_size))
        self._station_page = min(self._station_page, page_count - 1)

        self.station_pager.setVisible(page_count > 1)
        self.station_page_label.setText(f'{self._station_page + 1} / {page_count}')
        self.station_prev_btn.setEnabled(self._station_page > 0)
        self.station_next_btn.setEnabled(self._station_page < page_count - 1)

        if not stations:
            placeholder = QLabel('등록된 홈이 없습니다\n(관리 탭에서 타입을 home으로 지정, 예: T1)')
            placeholder.setAlignment(Qt.AlignCenter)
            placeholder.setObjectName('HintLabel')
            self.quick_layout.addWidget(placeholder, 0, 0, 1, 2)
            return

        start = self._station_page * page_size
        nodes = stations[start:start + page_size]
        for index, node in enumerate(nodes):
            button = QPushButton(node.get('name', 'unknown'))
            button.setObjectName('QuickButton')
            button.setFixedHeight(46)
            button.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            button.setProperty('node_name', node.get('name'))
            button.clicked.connect(
                lambda checked=False, n=node: self._on_destination_tapped(n)
            )
            self.quick_layout.addWidget(button, index // 2, index % 2)
        self._update_quick_buttons_active()
        self._update_selection_ui()

    def _change_station_page(self, step: int) -> None:
        self._station_page += step
        self._populate_quick_buttons()

    def _mission_blocks_manual_send(self) -> bool:
        info = self.ros_node.call_info
        return bool(
            self.ros_node.nav_state == 'navigating'
            or info.get('serving')
            or info.get('moving_to')
            or info.get('queue')
        )

    def _update_selection_ui(self) -> None:
        manual = self.drive_mode == 'manual'
        mission_active = self._mission_blocks_manual_send()
        resume_pending = self.ros_node.resume_pending and not manual
        if resume_pending:
            goal = self.ros_node.current_goal or self.last_goal or ''
            self.depart_button.setText(
                f'이어서 출발 → {goal}' if goal else '이어서 출발'
            )
        elif manual:
            self.depart_button.setText('수동 운전 중')
        elif self.pending_goal_node:
            name = self.pending_goal_node.get('name', '')
            self.depart_button.setText(f'출발 → {name}')
        else:
            self.depart_button.setText('출발 (목적지 선택)')
        can_drive = (
            not manual
            and not self.localization_alarm_active
            and not self.estop_active
        )
        self.depart_button.setEnabled(
            can_drive
            and (
                resume_pending
                or (self.pending_goal_node is not None and not mission_active)
            )
        )
        self.cancel_button.setEnabled(mission_active or self.ros_node.resume_pending)
        self._set_station_buttons_enabled(can_drive and not mission_active)

    def _set_station_buttons_enabled(self, enabled: bool) -> None:
        for i in range(self.quick_layout.count()):
            widget = self.quick_layout.itemAt(i).widget()
            if isinstance(widget, QPushButton):
                widget.setEnabled(enabled)

    def _on_destination_tapped(self, node: Dict[str, Any]) -> None:
        if self.localization_alarm_active:
            QMessageBox.warning(
                self,
                '알람',
                '알람 상태입니다. 원인을 확인한 후 알람 탭에서 리셋하세요.',
            )
            return
        if self.estop_active:
            QMessageBox.warning(self, '비상정지', '비상정지를 해제한 후 이동하세요.')
            return
        if self.drive_mode == 'manual':
            QMessageBox.information(
                self, '수동 운전', '자동 운전으로 전환한 후 목적지를 선택하세요.'
            )
            return
        if self._mission_blocks_manual_send():
            QMessageBox.information(
                self,
                '이동 취소',
                '진행 중인 호출이 있습니다. 다른 곳으로 보내려면 먼저 이동 취소를 누르세요.',
            )
            return
        self.pending_goal_node = node
        self.selected_node = node
        self.map_widget.set_selected_node(node)
        self._update_selection_ui()
        self._update_quick_buttons_active()
        self._log(f'목적지 선택: {node.get("name")}')

    def depart_selected_goal(self) -> None:
        if self.drive_mode == 'manual':
            return
        if self.ros_node.resume_pending:
            self.ros_node.resume_navigation()
            self._log('수동 운전 후 이어서 출발')
            return
        if not self.pending_goal_node:
            QMessageBox.information(self, '출발', '먼저 목적지를 선택하세요.')
            return
        self.send_goal(self.pending_goal_node)

    def spawn_at_node(self, node: Dict[str, Any]) -> None:
        name = node.get('name', '')
        x = float(node.get('x', 0.0))
        y = float(node.get('y', 0.0))
        yaw = float(node.get('yaw', 0.0))
        self.ros_node.publish_initial_pose(x, y, yaw)
        self.x_spin.setValue(x)
        self.y_spin.setValue(y)
        self.yaw_spin.setValue(yaw)
        self._log(f'스테이션 스폰: {name} ({x:.2f}, {y:.2f})')

    def _spawn_node_from_combo(self, combo: QComboBox) -> Optional[Dict[str, Any]]:
        name = str(combo.currentData() or '').strip()
        node = next((n for n in self._spawn_nodes() if n.get('name') == name), None)
        if not node:
            QMessageBox.information(self, '스폰', '홈 또는 스테이션을 선택하세요.')
        return node

    def spawn_from_home(self) -> None:
        node = self._spawn_node_from_combo(self.home_spawn_combo)
        if node:
            self.spawn_at_node(node)

    def _spawn_from_manual_tab(self) -> None:
        self._stop_jog()
        node = self._spawn_node_from_combo(self.manual_spawn_combo)
        if not node:
            return
        reply = QMessageBox.question(
            self,
            '스폰',
            f'로봇이 {node.get("name")} 위치·방향에 정확히 서 있나요?\n'
            '이 위치로 초기 위치를 재설정합니다.',
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply == QMessageBox.Yes:
            self.spawn_at_node(node)

    def reset_alarm(self) -> None:
        self._ndt_bad_since = None
        self._ndt_good_since = None
        self._release_localization_hold('알람 리셋')
        if self.estop_active:
            self.set_emergency_stop(False)
        self.reset_nav_failure()
        self._update_alarm_tab()
        self._update_selection_ui()
        self.tabs.setCurrentWidget(self.home_tab)

    def reset_nav_failure(self) -> None:
        should_log = (
            self.ros_node.nav_state in ('failed', 'canceled')
            or bool(self._last_nav_failure_signature)
        )
        self.ros_node.reset_navigation()
        if self._last_nav_failure_signature:
            self._resolve_error('navigation', code='navigation_failed')
            self._last_nav_failure_signature = None
        if should_log:
            self._log('주행 실패 리셋')
        self.nav_reset_btn.setVisible(False)
        self._set_state_label('대기', None)

    def _trigger_localization_alarm(self, score: float) -> None:
        if self.localization_alarm_active:
            return
        self.localization_alarm_active = True
        self.pending_goal_node = None
        # 취소(/navigation_cancel)를 내면 call_manager 가 미션을 버린다.
        # 속도만 멈추고 목적지는 유지한다.
        self.ros_node.set_localization_hold(True)
        message = (
            f'NDT score {score:.3f} >= {NDT_ALARM_THRESHOLD:.1f} '
            f'({NDT_ALARM_HOLD_SEC:.0f}s): 일시정지, 목적지는 유지'
        )
        self._log(message)
        self._record_error(
            'localization',
            'ERROR',
            message,
            source='ndt_score',
            code='ndt_score',
            auto_recover=False,
        )
        self._update_alarm_tab()
        self._update_selection_ui()
        self.tabs.setCurrentWidget(self.alarm_tab)

    def _release_localization_hold(self, reason: str) -> None:
        was_active = self.localization_alarm_active
        self.localization_alarm_active = False
        self._resolve_error('localization', code='ndt_score')
        self.ros_node.set_localization_hold(False)
        if was_active:
            self._log(reason)
            self._update_alarm_tab()
            self._update_selection_ui()
            if self.tabs.currentWidget() is self.alarm_tab:
                self.tabs.setCurrentWidget(self.home_tab)

    def _check_localization_alarm(self) -> None:
        if not self._ndt_score_fresh():
            return
        score = self.ros_node.ndt_score
        if score is None:
            return
        now = time.time()
        if score >= NDT_ALARM_THRESHOLD:
            self._ndt_good_since = None
            if self._ndt_bad_since is None:
                self._ndt_bad_since = now
                return
            if (
                not self.localization_alarm_active
                and (now - self._ndt_bad_since) >= NDT_ALARM_HOLD_SEC
            ):
                self._trigger_localization_alarm(score)
            return

        self._ndt_bad_since = None
        if not self.localization_alarm_active:
            self._ndt_good_since = None
            return
        if self._ndt_good_since is None:
            self._ndt_good_since = now
            return
        if (now - self._ndt_good_since) >= NDT_ALARM_CLEAR_SEC:
            self._ndt_good_since = None
            self._release_localization_hold(
                f'위치 점수 회복({score:.3f}) — 같은 목적지 재개'
            )

    def _ndt_score_fresh(self) -> bool:
        score_time = self.ros_node.ndt_score_time
        return score_time is not None and (time.time() - score_time) < 5.0

    def _update_alarm_tab(self) -> None:
        score = self.ros_node.ndt_score
        score_fresh = self._ndt_score_fresh()
        active_errors = self.error_registry.active_events

        if active_errors:
            has_error = any(
                event.severity in ('ERROR', 'FATAL')
                for event in active_errors
            )
            banner_text = (
                f'오류 발생 ({len(active_errors)})'
                if has_error
                else f'경고 발생 ({len(active_errors)})'
            )
            banner_state = 'alert' if has_error else 'warn'
        elif not score_fresh or score is None:
            banner_text = '상태 확인 중'
            banner_state = 'warn'
        elif score >= NDT_ALARM_THRESHOLD:
            banner_text = '알람 발생'
            banner_state = 'alert'
        else:
            banner_text = '정상'
            banner_state = ''

        if getattr(self, 'alarm_banner', None) is None:
            return
        if banner_text != getattr(self, '_last_banner_text', ''):
            self.alarm_banner.setText(banner_text)
            self._last_banner_text = banner_text
        if banner_state != getattr(self, '_last_banner_state', ''):
            self.alarm_banner.setProperty('state', banner_state)
            self.alarm_banner.style().unpolish(self.alarm_banner)
            self.alarm_banner.style().polish(self.alarm_banner)
            self._last_banner_state = banner_state

        if active_errors:
            latest = active_errors[0]
            self._set_label_text(
                self.alarm_message_label,
                f'[{latest.severity}] [{latest.component}]\n{latest.message}',
            )
        else:
            self._set_label_text(
                self.alarm_message_label,
                '현재 활성 오류가 없습니다.\n전체 이력은 아래 로그에 유지됩니다.',
            )

        if self.ros_node.localization_lost:
            self._set_pill(self.pill_loc, '위치인식 상실', 'alert')
        elif score is None or not score_fresh:
            self._set_pill(self.pill_loc, '위치인식 확인중', 'warn')
        elif score >= NDT_ALARM_THRESHOLD:
            self._set_pill(self.pill_loc, '위치인식 불량', 'alert')
        else:
            self._set_pill(self.pill_loc, '위치인식 양호', 'ok')

    def _update_quick_buttons_active(self) -> None:
        for i in range(self.quick_layout.count()):
            widget = self.quick_layout.itemAt(i).widget()
            if not isinstance(widget, QPushButton):
                continue
            name = widget.property('node_name')
            active = bool(name) and (
                name == self.last_goal
                or (
                    self.drive_mode == 'auto'
                    and self.pending_goal_node is not None
                    and name == self.pending_goal_node.get('name')
                )
            )
            widget.setProperty('active', 'true' if active else 'false')
            widget.style().unpolish(widget)
            widget.style().polish(widget)

    # ------------------------------------------------------------------
    # Mapping workflow
    # ------------------------------------------------------------------
    def _mapping_log(self, message: str, alarm: bool = False) -> None:
        prefix = '! ' if alarm else '  '
        line = time.strftime('%H:%M:%S ') + prefix + message
        self._mapping_log_lines.append(line)
        self._mapping_log_lines = self._mapping_log_lines[-160:]
        if getattr(self, 'mapping_log_view', None) is not None:
            self.mapping_log_view.setPlainText('\n'.join(self._mapping_log_lines))
            scrollbar = self.mapping_log_view.verticalScrollBar()
            scrollbar.setValue(scrollbar.maximum())

    def _process_running(self, process: Optional[QProcess]) -> bool:
        return process is not None and process.state() != QProcess.NotRunning

    def _nav_running(self) -> bool:
        return self._process_running(self.nav_process)

    def _detect_clock_jump(self) -> Optional[float]:
        """벽시계(time.time)가 monotonic 대비 점프한 양(초)을 돌려준다."""
        offset = time.time() - time.monotonic()
        previous = getattr(self, '_wall_clock_offset', None)
        self._wall_clock_offset = offset
        if previous is None:
            return None
        jump = offset - previous
        return jump if abs(jump) > self.CLOCK_JUMP_RESTART_SEC else None

    def _check_nav_watchdog(self) -> None:
        # 재시작은 모터 드라이버까지 내리므로 사람이 조종하는 동안에는 하지 않는다.
        # 시계 점프도 자동 복귀 뒤 다음 점검에서 잡힌다.
        if self.drive_mode == 'manual':
            self._watchdog_failures = 0
            return
        # 인터넷이 잠깐 붙어 NTP 가 시계를 몇 시간씩 점프시키면 Livox 드라이버가
        # 96점 패킷 단위로 쪼개 보내고 FAST-LIO 가 발산한다. TF 는 계속 나와
        # 아래 상태 점검으로는 잡히지 않으므로 스택을 바로 재시작한다.
        jump = self._detect_clock_jump()
        if jump is not None:
            self._watchdog_ignore_until = 0.0
            self._watchdog_restart_times = []
            if (
                self.watchdog_enabled
                and self._nav_running()
                and not self._watchdog_recovery_active
            ):
                self._watchdog_blocked = False
                self._begin_watchdog_recovery(
                    f'시스템 시계 점프 {jump:+.0f}초 (NTP 동기화) - 라이다/위치인식 재시작'
                )
                return
        if (
            not self.watchdog_enabled
            or self._watchdog_recovery_active
            or self._watchdog_blocked
        ):
            return
        if not self._nav_running():
            self._watchdog_failures = 0
            return
        if time.time() < getattr(self, '_watchdog_ignore_until', 0.0):
            return

        failures = self._watchdog_fail_reasons()
        if not failures:
            if self._watchdog_failures:
                self._mapping_log('Watchdog 정상 복귀')
            self._resolve_error('watchdog', code='watchdog_health')
            self._watchdog_failures = 0
            return

        self._watchdog_failures += 1
        reason = '; '.join(failures)
        self._mapping_log(
            f'Watchdog 경고 {self._watchdog_failures}/'
            f'{self.WATCHDOG_FAILURE_LIMIT}: {reason}',
            alarm=True,
        )
        self._record_error(
            'watchdog',
            'WARN',
            reason,
            source='watchdog',
            code='watchdog_health',
            auto_recover=False,
        )
        if self._watchdog_failures >= self.WATCHDOG_FAILURE_LIMIT:
            self._begin_watchdog_recovery(reason)

    def _watchdog_fail_reasons(self) -> List[str]:
        reasons: List[str] = []
        try:
            active_nodes = self.ros_node.active_node_names()
        except Exception as exc:
            return [f'노드 목록 확인 실패({exc})']

        missing = sorted(self.WATCHDOG_REQUIRED_NODES - active_nodes)
        if missing:
            reasons.append('노드 누락 ' + ', '.join(missing))

        now = time.time()
        pose_time = self.ros_node.last_pose_time
        if pose_time is None:
            reasons.append('map->base_link TF 없음')
        else:
            pose_age = now - pose_time
            if pose_age > self.WATCHDOG_MAX_POSE_AGE_SEC:
                reasons.append(f'TF 지연 {pose_age:.1f}s')

        odom_time = self.ros_node.last_odom_time
        if odom_time is None:
            reasons.append('/Odometry 없음')
        else:
            odom_age = now - odom_time
            if odom_age > self.WATCHDOG_MAX_ODOM_AGE_SEC:
                reasons.append(f'/Odometry 지연 {odom_age:.1f}s')

        return reasons

    def _begin_watchdog_recovery(self, reason: str) -> None:
        now = time.time()
        self._watchdog_restart_times = [
            t for t in self._watchdog_restart_times
            if now - t < self.WATCHDOG_RESTART_WINDOW_SEC
        ]
        if len(self._watchdog_restart_times) >= self.WATCHDOG_MAX_RESTARTS:
            self._watchdog_blocked = True
            self._watchdog_failures = 0
            message = (
                'Watchdog 자동복구 제한 초과: '
                f'{int(self.WATCHDOG_RESTART_WINDOW_SEC / 60)}분 내 '
                f'{self.WATCHDOG_MAX_RESTARTS}회. 수동 확인 필요'
            )
            self._mapping_log(message, alarm=True)
            self._record_error(
                'watchdog',
                'ERROR',
                message,
                source='watchdog',
                code='watchdog_restart_limit',
                auto_recover=False,
            )
            self._refresh_mapping_status()
            return

        self._watchdog_recovery_active = True
        self._watchdog_failures = 0
        self._watchdog_restart_times.append(now)
        self._mapping_log(f'Watchdog 자동복구 시작: {reason}', alarm=True)
        self._record_error(
            'watchdog',
            'WARN',
            f'자동복구 시작: {reason}',
            source='watchdog',
            code='watchdog_recovery',
        )
        self.ros_node.cancel_navigation()
        self._stop_nav_stack_blocking()
        self._refresh_mapping_status()
        QTimer.singleShot(3000, self._finish_watchdog_recovery)

    def _finish_watchdog_recovery(self) -> None:
        if self._watchdog_blocked:
            self._watchdog_recovery_active = False
            return
        self._mapping_log('Watchdog 네비 스택 재시작')
        self.start_nav_stack()
        self._watchdog_ignore_until = time.time() + 30.0
        self._watchdog_recovery_active = False
        self._refresh_mapping_status()

    def _refresh_mapping_status(self) -> None:
        return

    def _start_process(
        self,
        program: str,
        args: List[str],
        output_handler,
        finish_handler,
    ) -> Optional[QProcess]:
        process = QProcess(self)
        process.setWorkingDirectory(str(workspace_dir()))
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(output_handler)
        process.finished.connect(finish_handler)
        # Start in a new process group so stopping a launch also stops its nodes.
        if shutil.which('setsid'):
            process.start('setsid', [program, *args])
        else:
            process.start(program, args)
        if not process.waitForStarted(3000):
            return None
        return process

    def _stop_process_group(
        self,
        process: Optional[QProcess],
        label: str,
        timeout_ms: int = 9000,
    ) -> bool:
        if not self._process_running(process):
            return True
        pid = int(process.processId())
        self._mapping_log(f'{label} 정지 요청')
        for sig, wait_ms in (
            (signal.SIGINT, timeout_ms),
            (signal.SIGTERM, 3000),
            (signal.SIGKILL, 1500),
        ):
            if not self._process_running(process):
                return True
            try:
                os.killpg(pid, sig)
            except ProcessLookupError:
                return True
            except Exception:
                if sig == signal.SIGINT:
                    process.terminate()
                elif sig == signal.SIGKILL:
                    process.kill()
            if process.waitForFinished(wait_ms):
                return True
            if sig != signal.SIGKILL:
                message = f'{label} 종료 지연, {sig.name} 이후 재시도'
                self._mapping_log(message, alarm=True)
                self._record_error(
                    'process_manager',
                    'WARN',
                    message,
                    source='hmi',
                    code=f'{label}_stop_delay',
                )
        return not self._process_running(process)

    def start_nav_stack(self) -> None:
        if self._nav_running():
            return
        self._nav_stop_requested = False
        extra_args = [
            arg for arg in shlex.split(os.environ.get('HERO_NAV_LAUNCH_ARGS', ''))
            if not arg.startswith('launch_hmi:=')
        ]
        args = [
            'launch',
            'hero',
            'amr_bringup.launch.py',
            'launch_hmi:=false',
            *extra_args,
        ]
        self._mapping_log('네비 모드 시작: robot stack + Nav2')
        process = self._start_process(
            'ros2',
            args,
            self._read_nav_output,
            self._nav_finished,
        )
        if process is None:
            self._mapping_log('네비 모드 시작 실패', alarm=True)
            self._record_error(
                'nav_stack',
                'ERROR',
                '네비 모드 시작 실패',
                source='process_start',
                code='nav_stack_start',
            )
            return
        self.nav_process = process
        self._watchdog_ignore_until = time.time() + 30.0
        self._refresh_mapping_status()

    def stop_nav_stack(self) -> None:
        self._stop_nav_stack_blocking()
        self._refresh_mapping_status()

    def _stop_nav_stack_blocking(self, timeout_ms: int = 9000) -> bool:
        if self._nav_running():
            self._nav_stop_requested = True
        return self._stop_process_group(self.nav_process, '네비 모드', timeout_ms)

    def _read_nav_output(self) -> None:
        if not self.nav_process:
            return
        data = bytes(self.nav_process.readAllStandardOutput()).decode(
            errors='replace'
        )
        for line in data.splitlines():
            text = line.strip()
            candidate = classify_output_line(
                text,
                default_component='nav_stack',
                expected_shutdown=self._nav_stop_requested,
            )
            if candidate is not None:
                component, severity, message = candidate
                self._record_error(
                    component,
                    severity,
                    message,
                    source='process_output',
                )
            if text and (
                'ERROR' in text
                or 'WARN' in text
                or 'started with pid' in text
                or 'Managed nodes are active' in text
                or 'First convergence' in text
            ):
                self._mapping_log('[네비] ' + text)

    def _nav_finished(self, exit_code: int, _exit_status) -> None:
        requested = self._nav_stop_requested
        alarm = not requested and exit_code not in (0, -15)
        self._mapping_log(f'네비 모드 종료: exit={exit_code}', alarm=alarm)
        if alarm:
            self._record_error(
                'nav_stack',
                'ERROR',
                f'네비 스택 비정상 종료(exit={exit_code})',
                source='process_exit',
                code='nav_stack_exit',
            )
        self.nav_process = None
        self._nav_stop_requested = False
        self._refresh_mapping_status()
        if (
            alarm
            and self.watchdog_enabled
            and self.nav_autostart
            and not self._watchdog_recovery_active
            and not self._watchdog_blocked
        ):
            QTimer.singleShot(
                1000,
                lambda: self._begin_watchdog_recovery(
                    f'네비 스택 비정상 종료(exit={exit_code})'
                ),
            )

    # ------------------------------------------------------------------
    # User actions
    # ------------------------------------------------------------------
    def _on_selection_changed(self) -> None:
        items = self.destination_list.selectedItems()
        self.selected_node = items[0].data(Qt.UserRole) if items else None
        if self.selected_node:
            self.name_edit.setText(self.selected_node.get('name', ''))
            self.type_combo.setCurrentText(self.selected_node.get('type', 'station'))
            self.x_spin.setValue(float(self.selected_node.get('x', 0.0)))
            self.y_spin.setValue(float(self.selected_node.get('y', 0.0)))
            self.yaw_spin.setValue(float(self.selected_node.get('yaw', 0.0)))
            self.vel_spin.setValue(float(self.selected_node.get('max_vel', 0.0) or 0.0))
            self.wait_spin.setValue(float(self.selected_node.get('wait_sec', 0.0) or 0.0))
            self.robot_work_check.setChecked(bool(self.selected_node.get('robot_work', False)))
            job = str(self.selected_node.get('work_job', '') or '').lower()
            job_index = self.work_job_combo.findData('place' if job.startswith('place') else 'pick')
            self.work_job_combo.setCurrentIndex(max(job_index, 0))
            self.stop_turn_check.setChecked(bool(self.selected_node.get('stop_turn', False)))
            marker = str(self.selected_node.get('narrow_zone', '') or '').lower()
            marker_index = self.narrow_zone_combo.findData(marker)
            self.narrow_zone_combo.setCurrentIndex(max(marker_index, 0))
        self.map_widget.set_selected_node(self.selected_node)

    def _on_destination_edit_tab_changed(self, index: int) -> None:
        is_bell = self.destination_edit_tabs.tabText(index) == '호출벨'
        if is_bell:
            self._populate_bell_name_combo()
            self._populate_bell_list()
            self._sync_bell_register()
        elif self._bell_scan_mode:
            self.bell_scan_btn.setChecked(False)

    def _on_bell_sub_tab_changed(self, index: int) -> None:
        if index != 0 and self._bell_scan_mode:
            self.bell_scan_btn.setChecked(False)
        if index == 1:
            self._populate_bell_list()

    def _bell_map_paths(self) -> List[Path]:
        paths: List[Path] = []
        seen = set()
        # 저장소의 config/bell_map.yaml 에는 쓰지 않는다: git 추적 파일이라
        # 호기별 매핑이 커밋돼 다른 호기 pull 때 덮어쓰였다.
        for path in (default_bell_map_path(),):
            try:
                key = path.resolve()
            except OSError:
                key = path
            if key in seen:
                continue
            seen.add(key)
            paths.append(path)
        return paths

    def _load_bell_map_into_ui(self) -> None:
        self._bell_map = self._load_bell_destinations()
        self._populate_bell_name_combo()
        self._populate_bell_list()
        self._sync_bell_register()

    def _fill_bell_station_combo(self, combo: QComboBox) -> None:
        current = combo.currentText().strip()
        names = [
            str(node.get('name', ''))
            for node in (self._station_nodes() + self._home_nodes())
            if node.get('name')
        ]
        combo.blockSignals(True)
        combo.clear()
        combo.addItems(names)
        if current and current in names:
            combo.setCurrentText(current)
        combo.blockSignals(False)

    def _populate_bell_name_combo(self) -> None:
        if hasattr(self, 'bell_name_combo'):
            self._fill_bell_station_combo(self.bell_name_combo)
        if hasattr(self, 'bell_edit_name_combo'):
            self._fill_bell_station_combo(self.bell_edit_name_combo)

    def _select_combo_data(self, combo: QComboBox, value: Optional[str]) -> None:
        if not value:
            return
        idx = combo.findData(value)
        if idx >= 0:
            combo.setCurrentIndex(idx)

    def _populate_bell_list(self) -> None:
        if not hasattr(self, 'bell_select_combo'):
            return
        prev = self._selected_bell_id
        combo = self.bell_select_combo
        combo.blockSignals(True)
        combo.clear()
        names = self._node_names()
        for bell_id in sorted(self._bell_map, key=natural_name_key):
            station = self._bell_map[bell_id]
            mark = '' if station in names else ' (없는 노드)'
            combo.addItem(f'{station}{mark}  →  {bell_id}', bell_id)
        if combo.count() == 0:
            combo.addItem('등록된 벨 없음', '')
            combo.setEnabled(False)
        else:
            combo.setEnabled(True)
            self._select_combo_data(combo, prev)
            if combo.currentData() in (None, '') and prev is None:
                combo.setCurrentIndex(0)
        combo.blockSignals(False)
        self._on_bell_list_selected()

    def _sync_bell_register(self) -> None:
        if not hasattr(self, 'bell_id_label'):
            return
        bell_id = self._scan_bell_id or ''
        if not bell_id:
            self.bell_id_label.setText('벨을 스캔하세요')
            self.bell_reg_status_label.setText('-')
            self.bell_register_btn.setEnabled(False)
            return
        self.bell_id_label.setText(bell_id)
        mapped = self._bell_map.get(bell_id, '')
        if mapped:
            self.bell_reg_status_label.setText('등록됨')
            idx = self.bell_name_combo.findText(mapped)
            if idx >= 0:
                self.bell_name_combo.setCurrentIndex(idx)
        else:
            self.bell_reg_status_label.setText('미등록')
        self.bell_register_btn.setEnabled(True)

    def _sync_bell_editor(self) -> None:
        if not hasattr(self, 'bell_select_combo'):
            return
        bell_id = str(self.bell_select_combo.currentData() or '') or ''
        self._selected_bell_id = bell_id or None
        mapped = self._bell_map.get(bell_id, '') if bell_id else ''
        enabled = bool(bell_id and mapped)
        if enabled:
            idx = self.bell_edit_name_combo.findText(mapped)
            if idx >= 0:
                self.bell_edit_name_combo.setCurrentIndex(idx)
        self.bell_remap_btn.setEnabled(enabled)
        self.bell_delete_btn.setEnabled(enabled)

    def _on_bell_list_selected(self, _index: int = 0) -> None:
        if not hasattr(self, 'bell_select_combo'):
            return
        self._sync_bell_editor()

    def _on_bell_scan_toggled(self, enabled: bool) -> None:
        self._bell_scan_mode = bool(enabled)
        self.ros_node.set_bell_scan_mode(enabled)
        if enabled:
            self.bell_scan_btn.setText('스캔 종료')
            self._bell_scan_timer.start(1000)
            self._log('호출벨 스캔 시작 (호출 발행 중지)')
        else:
            self.bell_scan_btn.setText('스캔 시작')
            self._bell_scan_timer.stop()
            self._log('호출벨 스캔 종료')

    def _on_bell_scan_event(self, event: Dict[str, str]) -> None:
        bell_id = event.get('id', '')
        if not bell_id:
            return
        action = '호출' if event.get('action') == 'call' else '해제'
        mapped = event.get('station') or self._bell_map.get(bell_id, '')
        status = mapped if mapped else '미등록'
        stamp = time.strftime('%H:%M:%S')
        self._set_label_text(
            self.bell_last_label,
            f'{stamp}  {bell_id}  {action}  ({status})',
        )
        if self._bell_scan_mode:
            self._scan_bell_id = bell_id
        record = {
            'id': bell_id,
            'action': event.get('action', ''),
            'station': mapped,
            'stamp': stamp,
        }
        self._bell_scan_history = [
            item for item in self._bell_scan_history if item.get('id') != bell_id
        ]
        self._bell_scan_history.insert(0, record)
        self._bell_scan_history = self._bell_scan_history[:20]
        self._populate_bell_scan_list()
        if not self._bell_scan_mode:
            return
        self._select_combo_data(self.bell_scan_combo, bell_id)
        self._sync_bell_register()

    def _populate_bell_scan_list(self) -> None:
        if not hasattr(self, 'bell_scan_combo'):
            return
        prev = self._scan_bell_id
        combo = self.bell_scan_combo
        combo.blockSignals(True)
        combo.clear()
        for record in self._bell_scan_history:
            mapped = record.get('station') or '미등록'
            action = '호출' if record.get('action') == 'call' else '해제'
            combo.addItem(
                f"{record.get('id', '')}  →  {mapped}  ({action})",
                record.get('id', ''),
            )
        if combo.count() == 0:
            combo.addItem('스캔 기록 없음', '')
        else:
            self._select_combo_data(combo, prev)
        combo.blockSignals(False)

    def _on_bell_scan_selected(self, _index: int = 0) -> None:
        if not hasattr(self, 'bell_scan_combo'):
            return
        bell_id = str(self.bell_scan_combo.currentData() or '')
        if not bell_id:
            return
        self._scan_bell_id = bell_id
        self._sync_bell_register()

    def register_selected_bell(self) -> None:
        self._apply_bell_mapping(
            self._scan_bell_id,
            self.bell_name_combo.currentText().strip(),
            missing_id='먼저 벨을 스캔하세요.',
        )

    def remap_selected_bell(self) -> None:
        self._apply_bell_mapping(
            self._selected_bell_id,
            self.bell_edit_name_combo.currentText().strip(),
            missing_id='등록된 벨을 선택하세요.',
        )

    def _apply_bell_mapping(
        self,
        bell_id: Optional[str],
        name: str,
        missing_id: str,
    ) -> None:
        bell_id = (bell_id or '').upper().replace(' ', '')
        if not bell_id:
            QMessageBox.information(self, '호출벨', missing_id)
            return
        if not name:
            QMessageBox.information(self, '호출벨', '목적지 이름을 선택하세요.')
            return
        if name not in self._node_names():
            QMessageBox.warning(
                self,
                '호출벨',
                f"'{name}' 노드가 없습니다. 관리 탭에서 목적지를 먼저 만드세요.",
            )
            return
        previous = self._bell_map.get(bell_id)
        if previous == name:
            QMessageBox.information(self, '호출벨', '이미 그 목적지로 되어 있습니다.')
            return
        self._bell_map[bell_id] = name
        try:
            self._write_bell_map()
        except Exception as exc:
            QMessageBox.warning(self, '호출벨 저장 실패', str(exc))
            return
        self.ros_node.reload_bell_map()
        self._populate_bell_list()
        self._sync_bell_register()
        action = '변경' if previous else '등록'
        self._log(f'호출벨 {action}: {bell_id} → {name}')

    def delete_selected_bell(self) -> None:
        bell_id = ''
        if hasattr(self, 'bell_select_combo'):
            bell_id = str(self.bell_select_combo.currentData() or '')
        bell_id = bell_id or (self._selected_bell_id or '')
        if not bell_id or bell_id not in self._bell_map:
            QMessageBox.information(self, '호출벨 삭제', '삭제할 호출벨을 선택하세요.')
            return
        station = self._bell_map.get(bell_id, '')
        reply = QMessageBox.question(
            self,
            '호출벨 삭제',
            f'{bell_id} → {station} 매핑을 삭제할까요?',
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply != QMessageBox.Yes:
            return
        self._bell_map.pop(bell_id, None)
        try:
            self._write_bell_map()
        except Exception as exc:
            QMessageBox.warning(self, '호출벨 삭제 실패', str(exc))
            return
        self.ros_node.reload_bell_map()
        if self._selected_bell_id == bell_id:
            self._selected_bell_id = None
        self._populate_bell_list()
        self._sync_bell_register()
        self._log(f'호출벨 삭제: {bell_id}')

    def _write_bell_map(self) -> None:
        lines = [
            '# 호출벨 매핑 설정 (HMI 관리 탭에서 편집)',
            '#',
            '# bells: Bell ID(hex, 대문자) -> 스테이션 이름(local_graph.json 의 node name)',
        ]
        if not self._bell_map:
            lines.append('bells: {}')
        else:
            lines.append('bells:')
            for index, bell_id in enumerate(sorted(self._bell_map, key=natural_name_key), 1):
                station = self._bell_map[bell_id]
                lines.append(f'  "{bell_id}": "{station}"   # {index}번 벨')
        text = '\n'.join(lines) + '\n'
        last_error: Optional[Exception] = None
        wrote = False
        for path in self._bell_map_paths():
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text, encoding='utf-8')
                wrote = True
            except Exception as exc:
                last_error = exc
        if not wrote and last_error is not None:
            raise last_error

    def send_selected_goal(self) -> None:
        if not self.selected_node:
            QMessageBox.information(self, '목적지 선택 필요', '목적지를 먼저 선택하세요.')
            return
        if self.localization_alarm_active:
            QMessageBox.warning(self, '알람', '알람 리셋 후 이동하세요.')
            return
        self.send_goal(self.selected_node, slow=False)

    def _delete_selected_item(self) -> None:
        if self.manage_list_tabs.currentWidget() is self.edge_list:
            self.delete_selected_edge()
        else:
            self.delete_selected_destination()

    def delete_selected_destination(self) -> None:
        items = self.destination_list.selectedItems()
        if not items:
            QMessageBox.information(self, '목적지 삭제', '삭제할 목적지를 선택하세요.')
            return
        node = items[0].data(Qt.UserRole)
        name = node.get('name', '')
        node_id = node.get('id')
        reply = QMessageBox.question(
            self,
            '목적지 삭제',
            f"'{name}' 목적지와 연결된 엣지를 삭제할까요?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply != QMessageBox.Yes:
            return
        self.nodes = [n for n in self.nodes if n.get('id') != node_id]
        before_edges = len(self.edges)
        self.edges = [
            e for e in self.edges
            if e.get('from_node_id') != node_id and e.get('to_node_id') != node_id
        ]
        removed_edges = before_edges - len(self.edges)
        self._drop_node_from_sequences(name)
        try:
            self._write_graph()
        except Exception as e:
            QMessageBox.warning(self, '삭제 실패', str(e))
            self._log(f'목적지 삭제 실패: {e}', alarm=True)
            return
        self.selected_node = None
        self.pending_goal_node = None
        self.reload_graph()
        self._log(f'목적지 삭제: {name} (엣지 {removed_edges}개 제거)')

    def delete_selected_edge(self) -> None:
        items = self.edge_list.selectedItems()
        if not items:
            QMessageBox.information(self, '엣지 삭제', '삭제할 엣지를 선택하세요.')
            return
        edge = items[0].data(Qt.UserRole)
        edge_id = edge.get('id')
        reply = QMessageBox.question(
            self,
            '엣지 삭제',
            '선택한 엣지를 삭제할까요?',
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply != QMessageBox.Yes:
            return
        self.edges = [e for e in self.edges if e.get('id') != edge_id]
        try:
            self._write_graph()
        except Exception as e:
            QMessageBox.warning(self, '삭제 실패', str(e))
            self._log(f'엣지 삭제 실패: {e}', alarm=True)
            return
        self.reload_graph()
        self._log(f'엣지 삭제: id={edge_id}')

    def send_goal(self, node: Dict[str, Any], slow: bool = False) -> None:
        goal_name = node.get('name')
        if not goal_name:
            self._log('목적지 이름 없음', alarm=True)
            return
        if self.localization_alarm_active:
            QMessageBox.warning(self, '알람', '알람 리셋 후 이동하세요.')
            return
        if self.estop_active:
            QMessageBox.warning(self, '비상정지', '비상정지를 해제한 후 이동하세요.')
            return
        if self.drive_mode == 'manual':
            QMessageBox.information(
                self, '수동 운전', '자동 운전으로 전환한 후 이동하세요.'
            )
            return
        if self._mission_blocks_manual_send():
            QMessageBox.information(
                self,
                '이동 취소',
                '진행 중인 호출이 있습니다. 다른 곳으로 보내려면 먼저 이동 취소를 누르세요.',
            )
            return
        self.ros_node.send_goal(goal_name, slow=slow)
        self.last_goal = goal_name
        self.pending_goal_node = None
        self.map_widget.set_last_goal(goal_name)
        self._update_quick_buttons_active()
        self._update_selection_ui()
        mode = '저속' if slow else '자동'
        self._log(f'이동 명령 ({mode}) → {goal_name}')

    def cancel_navigation(self) -> None:
        self.ros_node.cancel_all_missions()
        self._log('전체 미션 취소 요청')

    def complete_serving(self) -> None:
        info = self.ros_node.call_info
        serving = info.get('serving')
        if not serving:
            return
        if self.ros_node.robot_work_required and not self.ros_node.robot_work_done:
            QMessageBox.information(
                self,
                '로봇 작업 대기',
                '다관절 로봇 작업이 끝날 때까지 기다려 주세요.',
            )
            return
        self.ros_node.complete_serving(serving)
        self._log(f'작업 완료: {serving}')

    def _on_obstacle_disable_toggled(self, checked: bool) -> None:
        # 버튼이 눌린(체크) 상태 = 장애물 감지 "사용안함" -> 게이트 비활성화.
        self.ros_node.set_obstacle_detection_enabled(not checked)
        self.obstacle_disable_button.setText(
            '장애물 감지 꺼짐 (5초)' if checked else '장애물 감지 사용안함'
        )
        if checked:
            self._obstacle_disable_timer.start(5000)
            self._log('장애물 감지 사용안함(5초 후 자동 복구)')
        else:
            self._obstacle_disable_timer.stop()
            self._log('장애물 감지 사용함(켜짐)')

    def _reenable_obstacle_detection(self) -> None:
        if self.obstacle_disable_button.isChecked():
            self.obstacle_disable_button.setChecked(False)

    def add_edge(self) -> None:
        from_name = self.edge_from_combo.currentText().strip()
        to_name = self.edge_to_combo.currentText().strip()
        if not from_name or not to_name:
            QMessageBox.information(self, '연결 추가', '시작·끝 목적지를 선택하세요.')
            return
        if from_name == to_name:
            QMessageBox.information(self, '연결 추가', '같은 목적지는 연결할 수 없습니다.')
            return
        from_node = next((n for n in self.nodes if n.get('name') == from_name), None)
        to_node = next((n for n in self.nodes if n.get('name') == to_name), None)
        if not from_node or not to_node:
            return
        fid = int(from_node.get('id', 0))
        tid = int(to_node.get('id', 0))
        bidirectional = bool(self.edge_direction_combo.currentData())
        for edge in self.edges:
            edge_from = edge.get('from_node_id')
            edge_to = edge.get('to_node_id')
            edge_bidir = edge_is_bidirectional(edge)
            same_direction = edge_from == fid and edge_to == tid
            reverse_direction = edge_from == tid and edge_to == fid
            if same_direction or (edge_bidir and reverse_direction):
                QMessageBox.information(self, '연결 추가', '이미 연결되어 있습니다.')
                return
            if bidirectional and reverse_direction:
                QMessageBox.information(self, '연결 추가', '반대 방향 연결이 이미 있습니다.')
                return
        new_id = max([int(e.get('id', 0)) for e in self.edges] + [0]) + 1
        dx = float(from_node.get('x', 0)) - float(to_node.get('x', 0))
        dy = float(from_node.get('y', 0)) - float(to_node.get('y', 0))
        length = math.hypot(dx, dy)
        self.edges.append({
            'id': new_id,
            'from_node_id': fid,
            'to_node_id': tid,
            'length': round(length, 3),
            'type': 'straight',
            'bidirectional': bidirectional,
        })
        try:
            self._write_graph()
        except Exception as e:
            QMessageBox.warning(self, '연결 저장 실패', str(e))
            return
        self.reload_graph()
        arrow = '↔' if bidirectional else '→'
        self._log(f'연결 추가: {from_name} {arrow} {to_name}')

    def set_emergency_stop(self, enabled: bool, record_event: bool = True) -> None:
        self.estop_active = enabled
        self.ros_node.set_emergency_stop(enabled)
        self._log('비상정지 ON' if enabled else '비상정지 해제')
        if record_event and enabled:
            self._record_error(
                'estop',
                'WARN',
                'HMI 비상정지 작동',
                source='hmi',
                code='hmi_estop',
                auto_recover=False,
            )
        elif not enabled:
            self._resolve_error('estop', code='hmi_estop')
        self._update_selection_ui()
        self.refresh_status()

    def save_destination(self) -> None:
        name = self.name_edit.text().strip()
        if not name:
            QMessageBox.information(self, '이름 필요', '목적지 이름을 입력하세요.')
            return
        narrow_stop = self.narrow_stop_spin.value()
        narrow_clear = self.narrow_clear_spin.value()
        narrow_timeout = self.narrow_timeout_spin.value()
        if narrow_clear < narrow_stop + 0.05:
            QMessageBox.information(
                self,
                '좁은 구역 설정 확인',
                '장애물 해제거리는 정지거리보다 최소 0.05m 이상 커야 합니다.\n'
                '(같으면 감지가 깜빡이며 전진할 수 있습니다)',
            )
            return
        selected = self.selected_node
        selected_id = selected.get('id') if selected else None
        name_owner = next(
            (node for node in self.nodes if node.get('name') == name), None
        )
        created = False
        old_name = ''
        if selected_id is not None:
            node = next(
                (item for item in self.nodes if item.get('id') == selected_id),
                None,
            )
            if node is None:
                QMessageBox.warning(self, '저장 실패', '선택한 노드를 찾지 못했습니다.')
                return
            if name_owner is not None and name_owner.get('id') != selected_id:
                QMessageBox.information(
                    self,
                    '이름 중복',
                    f"'{name}' 이(가) 이미 있습니다. 다른 이름을 쓰세요.",
                )
                return
            old_name = str(node.get('name', ''))
        elif name_owner is not None:
            node = name_owner
        else:
            node = {
                'id': max([int(n.get('id', 0)) for n in self.nodes] + [0]) + 1,
            }
            self.nodes.append(node)
            created = True
        node.update({
            'name': name,
            'type': self.type_combo.currentText(),
            'x': self.x_spin.value(),
            'y': self.y_spin.value(),
            'yaw': self.yaw_spin.value(),
            'max_vel': round(self.vel_spin.value(), 2),
            'wait_sec': round(self.wait_spin.value(), 1),
            'robot_work': self.robot_work_check.isChecked(),
            'work_job': (
                str(self.work_job_combo.currentData() or '')
                if self.robot_work_check.isChecked() else ''
            ),
            'stop_turn': self.stop_turn_check.isChecked(),
            'narrow_zone': str(self.narrow_zone_combo.currentData() or ''),
        })
        if old_name and old_name != name:
            self._rename_node_references(old_name, name)
        self._extra_graph_keys['obstacle_zone_profiles'] = {
            'narrow': {
                'stop_distance_m': round(narrow_stop, 2),
                'clear_distance_m': round(narrow_clear, 2),
                'front_angle_deg': round(self.narrow_angle_spin.value(), 1),
                'timeout_sec': round(narrow_timeout, 1),
            },
        }
        self._extra_graph_keys['obstacle_lidar_yaw_offset_deg'] = round(
            self.lidar_yaw_offset_spin.value(), 1
        )
        try:
            self._write_graph()
        except Exception as e:
            QMessageBox.warning(self, '저장 실패', str(e))
            self._log(f'저장 실패: {e}', alarm=True)
            return
        saved_id = node.get('id')
        self.reload_graph()
        self._select_destination_by_id(saved_id)
        action = '추가' if created else '수정'
        self._log(f'목적지 {action}: {name}')

    def _rename_node_references(self, old_name: str, new_name: str) -> None:
        if not old_name or old_name == new_name:
            return
        updated: Dict[str, List[str]] = {}
        for key, steps in self._sequences.items():
            new_key = new_name if key == old_name else key
            updated[new_key] = [
                new_name if step == old_name else step for step in steps
            ]
        self._sequences = updated
        self._extra_graph_keys['sequences'] = self._sequences
        if self._seq_edit_station == old_name:
            self._seq_edit_station = new_name
        self._seq_edit_steps = [
            new_name if step == old_name else step
            for step in self._seq_edit_steps
        ]

    def _select_destination_by_id(self, node_id: Any) -> None:
        if node_id is None or not hasattr(self, 'destination_list'):
            return
        for index in range(self.destination_list.count()):
            item = self.destination_list.item(index)
            node = item.data(Qt.UserRole) if item else None
            if node and node.get('id') == node_id:
                self.destination_list.setCurrentItem(item)
                return

    def _start_new_destination(self) -> None:
        self.destination_list.clearSelection()
        self.selected_node = None
        self.map_widget.set_selected_node(None)
        self.name_edit.clear()
        self.type_combo.setCurrentText('waypoint')
        self._log('새 노드 입력 모드')

    def fill_with_current_pose(self) -> None:
        pose = self.ros_node.latest_pose
        if not pose:
            QMessageBox.information(
                self,
                '현재 위치 없음',
                'TF(map → base_link)가 수신된 후 사용할 수 있습니다.',
            )
            return
        if not self.name_edit.text().strip() and self.selected_node is None:
            self.name_edit.setText(f'point_{len(self.nodes) + 1}')
        self.x_spin.setValue(pose['x'])
        self.y_spin.setValue(pose['y'])
        self.yaw_spin.setValue(pose['yaw'])

    def _node_names(self) -> set:
        return {
            str(node.get('name', '')).strip()
            for node in self.nodes
            if str(node.get('name', '')).strip()
        }

    def _node_ids(self) -> set:
        ids = set()
        for node in self.nodes:
            if node.get('id') is None:
                continue
            try:
                ids.add(int(node.get('id')))
            except (TypeError, ValueError):
                continue
        return ids

    def _node_name_by_id(self) -> Dict[int, str]:
        result: Dict[int, str] = {}
        for node in self.nodes:
            if node.get('id') is None:
                continue
            name = str(node.get('name', '')).strip()
            if not name:
                continue
            try:
                result[int(node.get('id'))] = name
            except (TypeError, ValueError):
                continue
        return result

    def _graph_adjacency(self) -> Dict[int, set]:
        ids = self._node_ids()
        adj: Dict[int, set] = {node_id: set() for node_id in ids}
        for edge in self.edges:
            try:
                start = int(edge.get('from_node_id'))
                end = int(edge.get('to_node_id'))
            except (TypeError, ValueError):
                continue
            if start not in ids or end not in ids:
                continue
            adj[start].add(end)
            if edge_is_bidirectional(edge):
                adj[end].add(start)
        return adj

    def _has_graph_route(self, from_name: str, to_name: str) -> bool:
        if from_name == to_name:
            return True
        name_to_id: Dict[str, int] = {}
        for node_id, name in self._node_name_by_id().items():
            name_to_id.setdefault(name, node_id)
        start = name_to_id.get(from_name)
        goal = name_to_id.get(to_name)
        if start is None or goal is None:
            return False
        adj = self._graph_adjacency()
        seen = {start}
        queue = [start]
        for current in queue:
            if current == goal:
                return True
            for nxt in adj.get(current, ()):
                if nxt not in seen:
                    seen.add(nxt)
                    queue.append(nxt)
        return False

    def _load_bell_destinations(self) -> Dict[str, str]:
        path = default_bell_map_path()
        if not path.is_file():
            return {}
        try:
            import yaml  # type: ignore
            data = yaml.safe_load(path.read_text(encoding='utf-8'))
        except Exception:
            return {}
        bells = data.get('bells') if isinstance(data, dict) else None
        if not isinstance(bells, dict):
            return {}
        result: Dict[str, str] = {}
        for bell_id, station in bells.items():
            name = str(station or '').strip()
            key = str(bell_id).upper().replace(' ', '')
            if name and key:
                result[key] = name
        return result

    def _graph_integrity_problems(self) -> List[Tuple[str, str]]:
        problems: List[Tuple[str, str]] = []
        names = self._node_names()
        ids = self._node_ids()
        id_to_name = self._node_name_by_id()
        seen_names: Dict[str, int] = {}
        for node in self.nodes:
            name = str(node.get('name', '')).strip()
            if not name:
                problems.append(('dup_name', '이름이 비어 있는 노드가 있습니다'))
                continue
            seen_names[name] = seen_names.get(name, 0) + 1
        for name, count in seen_names.items():
            if count > 1:
                problems.append(('dup_name', f"노드 이름 '{name}' 이 {count}개입니다"))

        for edge in self.edges:
            try:
                start = int(edge.get('from_node_id'))
                end = int(edge.get('to_node_id'))
            except (TypeError, ValueError):
                problems.append(('edge', f"엣지 id={edge.get('id')} 의 노드 id가 잘못되었습니다"))
                continue
            missing = []
            if start not in ids:
                missing.append(str(start))
            if end not in ids:
                missing.append(str(end))
            if missing:
                problems.append((
                    'edge',
                    f"엣지 {id_to_name.get(start, start)} → "
                    f"{id_to_name.get(end, end)} 의 노드가 없습니다",
                ))

        for key, steps in (self._sequences or {}).items():
            if key not in names:
                problems.append(('seq_orphan', f"시퀀스 키 '{key}' 에 해당하는 노드가 없습니다"))
            for step in steps:
                if step not in names:
                    problems.append((
                        'seq_step',
                        f"시퀀스 '{key}' 의 경유점 '{step}' 이 없습니다",
                    ))
            valid_steps = [step for step in steps if step in names]
            for start_name, end_name in zip(valid_steps, valid_steps[1:]):
                if not self._has_graph_route(start_name, end_name):
                    problems.append((
                        'route',
                        f"시퀀스 '{key}': '{start_name}' → '{end_name}' 경로가 없습니다",
                    ))

        for bell_id, station in self._load_bell_destinations().items():
            if station not in names:
                problems.append((
                    'bell',
                    f"호출벨 {bell_id} 목적지 '{station}' 노드가 없습니다",
                ))
        return problems

    def _drop_broken_sequences(self) -> List[str]:
        names = self._node_names()
        dropped: List[str] = []
        updated: Dict[str, List[str]] = {}
        for key, steps in (self._sequences or {}).items():
            if key not in names:
                dropped.append(key)
                continue
            kept = [step for step in steps if step in names]
            if len(kept) != len(steps):
                dropped.append(key)
            if kept:
                updated[key] = kept
            elif key not in dropped:
                dropped.append(key)
        self._sequences = updated
        self._extra_graph_keys['sequences'] = self._sequences
        if self._seq_edit_station and self._seq_edit_station not in self._sequences:
            self._seq_edit_steps = []
            self._seq_edit_dirty = False
        elif self._seq_edit_station:
            self._seq_edit_steps = list(self._sequences.get(self._seq_edit_station, []))
        return dropped

    def _drop_node_from_sequences(self, name: str) -> None:
        if not name:
            return
        updated: Dict[str, List[str]] = {}
        for key, steps in (self._sequences or {}).items():
            if key == name:
                continue
            kept = [step for step in steps if step != name]
            if kept:
                updated[key] = kept
        self._sequences = updated
        self._extra_graph_keys['sequences'] = self._sequences
        if self._seq_edit_station == name:
            self._seq_edit_station = None
            self._seq_edit_steps = []
            self._seq_edit_dirty = False
        else:
            self._seq_edit_steps = [
                step for step in self._seq_edit_steps if step != name
            ]

    def _confirm_graph_integrity(self) -> bool:
        problems = self._graph_integrity_problems()
        if not problems:
            return True
        drop_kinds = {'seq_orphan', 'seq_step'}
        droppable = [text for kind, text in problems if kind in drop_kinds]
        others = [text for kind, text in problems if kind not in drop_kinds]
        if droppable:
            body = '없는 노드를 가리키는 시퀀스가 있습니다.\n\n' + '\n'.join(
                f'· {text}' for text in droppable[:12]
            )
            if len(droppable) > 12:
                body += f'\n· 외 {len(droppable) - 12}건'
            body += '\n\n깨진 시퀀스를 지우고 저장할까요?'
            reply = QMessageBox.question(
                self,
                '그래프 검사',
                body,
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            if reply != QMessageBox.Yes:
                return False
            dropped = self._drop_broken_sequences()
            if dropped:
                self._log('깨진 시퀀스 삭제: ' + ', '.join(dropped))
            problems = self._graph_integrity_problems()
            others = [text for kind, text in problems if kind not in drop_kinds]
            droppable = [text for kind, text in problems if kind in drop_kinds]
        leftover = others + droppable
        if leftover:
            body = '저장할 수 없습니다. 아래를 고친 뒤 다시 저장하세요.\n\n' + '\n'.join(
                f'· {text}' for text in leftover[:12]
            )
            if len(leftover) > 12:
                body += f'\n· 외 {len(leftover) - 12}건'
            QMessageBox.warning(self, '그래프 검사', body)
            return False
        return True

    def _write_graph(self) -> None:
        if not self._confirm_graph_integrity():
            raise ValueError('그래프 검사를 통과하지 못해 저장하지 않았습니다.')
        try:
            with self.graph_path.open('r') as f:
                existing = json.load(f)
            if not isinstance(existing, dict):
                existing = {}
        except Exception:
            existing = {}
        # 노드 좌표가 바뀌었을 수 있으므로 모든 엣지 length 를 현재 좌표로 다시
        # 계산해 저장한다(좌표만 바꾸고 length 를 안 고치면 navi 경로 선택이 옛
        # length 로 잘못될 수 있다).
        node_by_id = {
            int(n['id']): n for n in self.nodes if n.get('id') is not None
        }
        for edge in self.edges:
            a = node_by_id.get(edge.get('from_node_id'))
            b = node_by_id.get(edge.get('to_node_id'))
            if a and b:
                edge['length'] = round(math.hypot(
                    float(a.get('x', 0.0)) - float(b.get('x', 0.0)),
                    float(a.get('y', 0.0)) - float(b.get('y', 0.0)),
                ), 3)
        existing.update(self._extra_graph_keys)
        existing['nodes'] = self.nodes
        existing['edges'] = self.edges
        with self.graph_path.open('w') as f:
            json.dump(existing, f, indent=2, ensure_ascii=False)

    def _refresh_map_overlay(self) -> None:
        if self.tabs.currentWidget() is not self.home_tab:
            return
        self.map_widget.set_overlay(
            self.ros_node.latest_pose,
            self.ros_node.scan_points_map,
        )
        self.map_widget.set_route(self.ros_node.route_points)

    def _refresh_alarm_status(self) -> None:
        self._check_localization_alarm()
        self._update_alarm_tab()
        self._update_obstacle_pill()

    def _update_obstacle_pill(self) -> None:
        info = self.ros_node.obstacle_info
        if not info['fresh']:
            self._set_pill(self.pill_obstacle, '장애물 확인중', 'warn')
            return

        distance = info['distance']
        if distance is None:
            self._set_pill(self.pill_obstacle, '전방 장애물 없음', 'ok')
            return

        # 라이다 +x 전진, +y 좌측. 각도를 사람이 읽기 쉬운 방향어로 변환한다.
        angle = info['angle']
        if angle > 20.0:
            side = '좌'
        elif angle < -20.0:
            side = '우'
        else:
            side = '정면'
        text = f'장애물 {side} {abs(angle):.0f}° {distance:.2f}m'
        level = 'alert' if info['blocked'] else 'warn'
        self._set_pill(self.pill_obstacle, text, level)

    # ------------------------------------------------------------------
    # Periodic refresh (5 s by design)
    # ------------------------------------------------------------------
    def refresh_status(self) -> None:
        pose = self.ros_node.latest_pose
        nav_state = self.ros_node.nav_state
        current_goal = self.ros_node.current_goal
        nav_message = self.ros_node.nav_message

        if pose is not None:
            pose_key = (round(pose['x'], 2), round(pose['y'], 2), round(pose['yaw'], 2))
            if pose_key != self._last_pose_key:
                self._last_pose_key = pose_key
                self.map_widget.set_pose(pose)

        display_goal = current_goal or self.last_goal
        if display_goal:
            self.map_widget.set_last_goal(display_goal)
            self.last_goal = display_goal
        elif nav_state in ('idle', 'arrived', 'failed', 'canceled'):
            self.map_widget.set_last_goal(None)
            self.last_goal = None

        state_labels = {
            'idle': ('대기', None),
            'navigating': ('이동중', 'moving'),
            'arrived': ('도착', 'moving'),
            'failed': ('실패', 'estop'),
            'canceled': ('대기', None),
            'estoped': ('비상정지', 'estop'),
        }
        if self.estop_active or nav_state == 'estoped':
            self._set_state_label('비상정지', 'estop')
        elif self.drive_mode == 'manual':
            self._set_state_label('수동 운전', 'manual')
        elif self.ros_node.resume_pending:
            goal = current_goal or self.last_goal or ''
            self._set_state_label(f'이어서 출발 대기 · {goal}', 'manual')
        elif nav_state == 'navigating' and current_goal:
            self._set_state_label(f'{current_goal} 이동중', 'moving')
        elif nav_state == 'failed':
            reason = self._friendly_nav_failure(nav_message)
            label = f'실패 · {reason}' if reason else '실패'
            self._set_state_label(label, 'estop')
        else:
            label, style = state_labels.get(nav_state, ('대기', None))
            self._set_state_label(label, style)
        show_reset = (
            nav_state == 'failed'
            and not self.estop_active
        )
        if self.nav_reset_btn.isVisible() != show_reset:
            self.nav_reset_btn.setVisible(show_reset)

        self._sync_navigation_error(nav_state, nav_message)

        self._update_quick_buttons_active()
        self._update_selection_ui()
        self._update_call_queue_ui()
        self._update_drive_view(nav_state, current_goal)

    def _update_call_queue_ui(self) -> None:
        info = self.ros_node.call_info
        serving = info.get('serving')
        moving = info.get('moving_to')
        queue = info.get('queue', [])

        parts = []
        if serving:
            parts.append(f'호출 처리중: {serving}')
        elif moving:
            parts.append(f'이동중: {moving}')
        if queue:
            parts.append(f'대기 {len(queue)}: {", ".join(str(q) for q in queue)}')
        text = ' / '.join(parts) if parts else '호출 없음'
        self._set_label_text(self.call_queue_label, text)

        work_required = self.ros_node.robot_work_required
        work_done = self.ros_node.robot_work_done
        can_complete = serving is not None and (not work_required or work_done)
        tip = (
            '다관절 로봇 작업 완료 후 사용 가능'
            if serving and work_required and not work_done else ''
        )
        for button in (self.complete_button, self.drive_complete_button):
            button.setEnabled(can_complete)
            button.setToolTip(tip)

    def _record_error(
        self,
        component: str,
        severity: str,
        message: str,
        source: str,
        code: str = '',
        auto_recover: bool = True,
    ) -> Optional[ErrorEvent]:
        event = self.error_registry.record(
            component=component,
            severity=severity,
            message=message,
            source=source,
            code=code,
            auto_recover=auto_recover,
        )
        if event is not None:
            self._append_error_event(event)
            self._update_alarm_tab()
        return event

    def _resolve_error(self, component: str, code: str = '') -> None:
        if self.error_registry.resolve(component=component, code=code):
            self._update_alarm_tab()

    def _append_error_event(self, event: ErrorEvent) -> None:
        stamp = time.strftime('%H:%M:%S', time.localtime(event.timestamp_unix))
        line = (
            f'{stamp} [{event.severity}] [{event.component}] '
            f'{event.message}'
        )
        self._alarm_log_lines.append(line)
        self._alarm_log_lines = self._alarm_log_lines[-500:]
        self.alarm_log_view.setPlainText('\n'.join(self._alarm_log_lines))
        scrollbar = self.alarm_log_view.verticalScrollBar()
        scrollbar.setValue(scrollbar.maximum())

    def _drain_error_events(self) -> None:
        changed = False
        for item in self.ros_node.drain_error_events():
            if item.get('action') == 'resolve':
                resolved = self.error_registry.resolve(
                    component=item.get('component'),
                    code=item.get('code'),
                )
                changed = bool(resolved) or changed
                continue

            if self._nav_stop_requested and item.get('source') == 'rosout':
                shutdown_check = classify_output_line(
                    f'[{item.get("severity", "ERROR")}] {item.get("message", "")}',
                    expected_shutdown=True,
                )
                if shutdown_check is None:
                    continue

            event = self.error_registry.record(
                component=item.get('component', 'system'),
                severity=item.get('severity', 'ERROR'),
                message=item.get('message', ''),
                source=item.get('source', 'ros'),
                code=item.get('code', ''),
                auto_recover=bool(item.get('auto_recover', True)),
            )
            if event is not None:
                self._append_error_event(event)
                changed = True

        if self.error_registry.expire():
            changed = True
        if changed:
            self._update_alarm_tab()

    def _friendly_nav_failure(self, message: str) -> str:
        text = (message or '').strip()
        if not text:
            return ''
        quoted = re.findall(r"'([^']+)'", text)
        target = quoted[0] if quoted else ''
        suffix = f' ({target})' if target else ''
        lower = text.lower()
        rules = (
            ('no graph route', '경로 없음'),
            ('unknown destination', '없는 목적지'),
            ('localization is not ready', '위치인식 준비 안 됨'),
            ('tf unavailable', '위치(TF) 없음'),
            ('map->base_link', '위치(TF) 없음'),
            ('edge alignment timed out', '방향 정렬 시간 초과'),
            ('follow_path server unavailable', 'Nav2 연결 안 됨'),
            ('send_goal timeout', '경로 전송 시간 초과'),
            ('rejected path', '경로 거부됨'),
            ('timed out', '이동 시간 초과'),
            ('robot work failed', '로봇 작업 실패'),
            ('off taught path', '티칭 경로 이탈'),
            ('navigation error', '주행 오류'),
        )
        for needle, label in rules:
            if needle in lower:
                return f'{label}{suffix}'
        if len(text) > 48:
            return text[:48] + '…'
        return text

    def _sync_navigation_error(self, nav_state: str, nav_message: str) -> None:
        state_time, message_time = self.ros_node.nav_event_times
        if nav_state == 'failed' and message_time < state_time:
            return
        signature = nav_message.strip() if nav_state == 'failed' else ''
        if signature == self._last_nav_failure_signature:
            return
        if self._last_nav_failure_signature:
            self._resolve_error('navigation', code='navigation_failed')
        self._last_nav_failure_signature = signature or None
        if signature:
            self._record_error(
                'navigation',
                'ERROR',
                signature,
                source='navigation_state',
                code='navigation_failed',
                auto_recover=False,
            )

    # ------------------------------------------------------------------
    # Logging
    # ------------------------------------------------------------------
    def clear_logs(self) -> None:
        self._log_lines.clear()
        if getattr(self, 'log_view', None) is not None:
            self.log_view.clear()

    def _set_label_text(self, label: QLabel, text: str) -> None:
        if label.text() != text:
            label.setText(text)

    def _set_pill(self, label: QLabel, text: str, level: Optional[str]) -> None:
        self._set_label_text(label, text)
        current = label.property('level') or ''
        target = level or ''
        if current != target:
            label.setProperty('level', target)
            label.style().unpolish(label)
            label.style().polish(label)

    def _set_state_label(self, text: str, state: Optional[str]) -> None:
        self._set_label_text(self.state_label, text)
        target = state or ''
        current = self.state_label.property('state') or ''
        if current != target:
            self.state_label.setProperty('state', target)
            self.state_label.style().unpolish(self.state_label)
            self.state_label.style().polish(self.state_label)

    def _set_button_active(self, button: QPushButton, active: bool) -> None:
        target = 'true' if active else 'false'
        if button.property('active') == target:
            return
        button.setProperty('active', target)
        button.style().unpolish(button)
        button.style().polish(button)

    def _log(self, message: str, alarm: bool = False) -> None:
        prefix = '! ' if alarm else '  '
        line = time.strftime('%H:%M:%S ') + prefix + message
        self._log_lines.append(line)
        self._log_lines = self._log_lines[-120:]
        if getattr(self, 'log_view', None) is not None:
            self.log_view.setPlainText('\n'.join(self._log_lines))
            scrollbar = self.log_view.verticalScrollBar()
            scrollbar.setValue(scrollbar.maximum())
        if alarm:
            self._record_error(
                'hmi',
                'ERROR',
                message,
                source='hmi',
            )

    def closeEvent(self, event) -> None:
        if self._bell_scan_mode:
            self.bell_scan_btn.setChecked(False)
        for process, label in (
            (self.nav_process, '네비 모드'),
        ):
            self._stop_process_group(process, label, 1500)
        super().closeEvent(event)


# ----------------------------------------------------------------------
# Entry point
# ----------------------------------------------------------------------
def _disable_virtual_keyboard() -> None:
    """터치 HMI에서 ibus/Onboard 가상 자판이 버튼마다 뜨지 않게 한다."""
    if os.environ.get('HERO_HMI_IM', '').lower() in ('1', 'true', 'yes', 'on'):
        return
    os.environ['QT_IM_MODULE'] = 'none'
    os.environ['GTK_IM_MODULE'] = 'none'
    os.environ['XMODIFIERS'] = '@im=none'
    os.environ['IBUS_USE_PORTAL'] = '0'
    os.environ['NO_AT_BRIDGE'] = '1'
    # 같은 VNC/디스플레이에서 tele 키 입력이 Onboard 를 깨우지 않게 끈다.
    for name in ('onboard', 'florence', 'maliit-keyboard', 'qtvirtualkeyboard'):
        try:
            subprocess.run(
                ['pkill', '-x', name],
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except Exception:
            pass


def _disable_widget_input_methods(root) -> None:
    """버튼/포커스마다 가상 자판이 뜨지 않도록 입력기를 끈다."""
    from PyQt5.QtCore import Qt
    from PyQt5.QtWidgets import QWidget

    root.setAttribute(Qt.WA_InputMethodEnabled, False)
    for widget in root.findChildren(QWidget):
        widget.setAttribute(Qt.WA_InputMethodEnabled, False)


def main(args=None) -> int:
    _disable_virtual_keyboard()
    rclpy.init(args=args)
    ros_node = HmiRosNode()

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(ros_node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    app = QApplication(sys.argv)
    window = AmrHmiWindow(ros_node, default_graph_path())
    _disable_widget_input_methods(window)
    fullscreen = os.environ.get('HERO_HMI_FULLSCREEN', 'true').lower() in (
        '1', 'true', 'yes', 'on',
    )
    if fullscreen:
        window.showFullScreen()
    else:
        window.show()

    def request_shutdown(_signum=None, _frame=None) -> None:
        window.close()
        app.quit()

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)

    try:
        exit_code = app.exec_()
    finally:
        executor.shutdown()
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


if __name__ == '__main__':
    sys.exit(main())
