#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
call_manager_node

호출벨 이벤트(/bell_event)를 FIFO 큐로 관리하며, 한 번에 한 곳씩 navi.py 에
목적지(/goal_node)를 디스패치한다. 시퀀스 중간 스텝은 도착 후 HMI "완료"
버튼(/call_complete)을 받아야 다음 스텝으로 간다. 로봇 작업 노드(local_graph.json
robot_work=true)는 완료 버튼 대신 navi.py 의 로봇 작업 완료 신호로 다음 스텝에
간다. 시퀀스 마지막 스텝은 로봇 작업 노드가 아니면 도착과
동시에 완료로 처리하고, 자동 출발 모드면 대기 큐의 다음 미션을 시작한다. 직접
선택 모드면 그 자리에서 HMI 미션 탭의 출발 선택(/call_dispatch)을 기다린다. 큐가
비면 그 자리에서 대기한다.
자동 home 복귀는 하지 않는다. 복귀가 필요하면 시퀀스 끝에 T1/T2 등을 넣는다.

구독:
  /bell_event        (std_msgs/String)  "call:<station>" / "clear:<station>"
  /navigation_state  (std_msgs/String)  idle|navigating|arrived|failed|canceled|estoped
  /call_complete     (std_msgs/String)  HMI 완료 버튼 (빈 문자열=현재 서빙 완료)
  /call_cancel       (std_msgs/String)  대기 호출 취소 (스테이션 이름, "all"=전체)
  /call_dispatch     (std_msgs/String)  대기 미션 출발 (스테이션 이름, 빈 문자열=맨 앞)
  /call_auto_dispatch (std_msgs/Bool)   True=미션 끝나면 다음 미션 자동 출발,
                                        False=대기 미션은 HMI 에서 골라 출발
  robot_arm/work_required (std_msgs/Bool, latched)  navi.py: 도착 노드에 로봇 작업 있음
  robot_arm/work_done     (std_msgs/Bool, latched)  navi.py: 로봇 작업 완료

발행:
  /goal_node         (std_msgs/String)  navi.py 로 목적지 이름
  /navigation_cancel (std_msgs/Empty)   현재 이동 취소
  /call_queue        (std_msgs/String)  현재 상태/서빙/대기열 (JSON, HMI 표시용)
"""
# 좁은 구역 설정은 HMI 목적지 편집에서 노드를 ON(진입)/OFF(해제)로 지정하고
# 정지거리·해제거리·전방각도를 입력한다. 실제 전환/유지는 navi.py 가 담당한다.
#
import json
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, Empty, String

try:
    from ament_index_python.packages import get_package_share_directory
except Exception:  # pragma: no cover - ament 미존재 환경 방어
    get_package_share_directory = None

ST_IDLE = "idle"
ST_NAVIGATING = "navigating"
ST_SERVING = "serving"
ST_RETURNING = "returning"

SLOW_GOAL_PREFIX = "slow@"
# navi.py 는 로봇 작업 중이거나 취소 직후에 받은 goal 을 상태 발행 없이 버린다.
# 이 시간 안에 응답이 없으면 같은 goal 을 다시 보낸다.
GOAL_ACK_TIMEOUT_SEC = 5.0


def _dispatch_settings_path() -> str:
    env = os.environ.get("HERO_CALL_DISPATCH")
    if env:
        return env
    return os.path.join(os.path.expanduser("~"), ".hero", "call_dispatch.json")


class CallManagerNode(Node):
    def __init__(self):
        super().__init__("call_manager")

        # idle_return / return_home_when_idle / start_at_home 은 예전 자동복귀용.
        # 선언만 남겨 기존 launch 인자가 오류 나지 않게 하고, 동작에는 쓰지 않는다.
        self.declare_parameter("idle_return", "home")
        self.declare_parameter("return_home_when_idle", False)
        self.declare_parameter("serve_timeout_sec", 0.0)   # 0=HMI 완료만, timeout 없음
        self.declare_parameter("nav_retry_count", 2)
        self.declare_parameter("slow_mode", False)
        self.declare_parameter("start_at_home", True)
        self.declare_parameter("auto_dispatch", True)

        self.serve_timeout = float(self.get_parameter("serve_timeout_sec").value)
        self.nav_retry_count = int(self.get_parameter("nav_retry_count").value)
        self.slow_mode = bool(self.get_parameter("slow_mode").value)
        # HMI 에서 바꾼 출발 방식은 호기별 파일에 남겨 재시작 후에도 유지한다.
        self.auto_dispatch = self._load_auto_dispatch(
            bool(self.get_parameter("auto_dispatch").value)
        )

        self.queue = []                 # 대기 스테이션(FIFO, 중복 없음)
        self.state = ST_IDLE
        self.current = None             # 현재 이동/서빙 중인 노드(스텝)
        self.retries = 0
        self._serve_started = 0.0
        self._paused = False            # 비상정지로 보류된 상태
        self._hold_after_fail = False   # 주행 실패 후 리셋 전 다음 미션 금지
        self._last_nav = ST_IDLE
        self._external_move = False     # HMI가 /goal_node 로 보낸 수동 이동
        self._last_sent_goal = ("", -1e9)  # 자기 goal 메아리 구분용 (이름, 시각)
        self._goal_acked = True         # 보낸 goal 에 navi 가 상태로 응답했는지

        # 호출벨(스테이션)별 시퀀스: {"1": ["1-1","1-2","1"], ...}
        # HMI 시퀀스 탭이 local_graph.json 의 "sequences" 키로 저장한다. 호출벨을
        # 누르면 그 스테이션의 시퀀스대로 경유점을 하나씩 방문한다. 중간 스텝은
        # 도착 후 HMI "작업완료"(call_complete)를 받아야 다음으로 간다. 로봇 작업
        # 노드는 로봇 작업 완료 신호(robot_arm/work_done)로 다음으로 간다. 마지막
        # 스텝은 도착 즉시 완료하고 큐의 다음 미션을 시작한다. 없으면 그 자리에
        # 대기한다.
        # 시퀀스가 없는 스테이션은 기존처럼 단일 목적지로 처리한다.
        self.sequences = {}             # 스테이션 -> 경유점 이름 목록
        self.robot_work_nodes = set()   # robot_work=true 노드 이름
        self._mission = None            # 현재 미션(누른 호출벨=스테이션 이름)
        self._seq_steps = []            # 현재 미션의 스텝(노드 이름) 목록
        self._seq_index = -1            # 현재 스텝 인덱스
        self._robot_work_required = False
        self._load_sequences()

        self.goal_pub = self.create_publisher(String, "goal_node", 10)
        self.nav_cancel_pub = self.create_publisher(Empty, "navigation_cancel", 10)
        self.queue_pub = self.create_publisher(String, "call_queue", 10)

        self.create_subscription(String, "bell_event", self._on_bell_event, 10)
        self.create_subscription(String, "navigation_state", self._on_nav_state, 10)
        self.create_subscription(String, "call_complete", self._on_call_complete, 10)
        self.create_subscription(String, "call_cancel", self._on_call_cancel, 10)
        self.create_subscription(String, "goal_node", self._on_goal_node, 10)
        self.create_subscription(String, "call_dispatch", self._on_call_dispatch, 10)
        self.create_subscription(Bool, "call_auto_dispatch", self._on_auto_dispatch, 10)
        latched = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool, "robot_arm/work_required", self._on_robot_work_required, latched
        )
        self.create_subscription(
            Bool, "robot_arm/work_done", self._on_robot_work_done, latched
        )

        self.create_timer(0.5, self._housekeeping)

        mode = "자동 출발" if self.auto_dispatch else "직접 선택 출발"
        self.get_logger().info(f"call_manager 시작 (FIFO 큐, 다음 미션: {mode}).")
        self._publish_queue()

    # ------------------------------------------------------------------
    # 입력 콜백
    # ------------------------------------------------------------------
    def _on_bell_event(self, msg: String):
        raw = (msg.data or "").strip()
        if ":" not in raw:
            self.get_logger().warn(f"잘못된 bell_event: '{raw}'")
            return
        action, station = raw.split(":", 1)
        action = action.strip().lower()
        station = station.strip()
        if not station:
            return

        if action == "call":
            self._enqueue(station)
        elif action == "clear":
            # 해제 버튼: 현재 서빙 중인 스텝/미션이면 완료로 진행, 아니면 대기열 제거
            if self.state == ST_SERVING and station in (self.current, self._mission):
                self._complete_current("clear 버튼")
            else:
                self._remove_from_queue(station)
        else:
            self.get_logger().warn(f"알 수 없는 action: '{action}'")

        self._try_dispatch("bell" if action == "call" else "complete")

    def _on_call_complete(self, msg: String):
        station = (msg.data or "").strip()
        if self.state == ST_SERVING and (station == "" or station == self.current):
            self._complete_current("HMI 완료")
        else:
            self.get_logger().info(f"call_complete 무시 (state={self.state}, current={self.current})")

    def _on_robot_work_required(self, msg: Bool):
        self._robot_work_required = bool(msg.data)

    def _on_robot_work_done(self, msg: Bool):
        # navi.py 는 required 를 먼저, done 을 나중에 발행한다. 같은 토픽은 순서가
        # 보장되므로 서빙(도착 처리 후) 중에 받은 done=True 는 이번 도착의 작업 완료다.
        if not msg.data or not self._robot_work_required:
            return
        if self.state == ST_SERVING and self._is_robot_work_step():
            self._complete_current("로봇 작업 완료")

    def _on_call_cancel(self, msg: String):
        station = (msg.data or "").strip()
        if station == "all":
            self.queue.clear()
            self._hold_after_fail = False
            if self.state in (ST_NAVIGATING, ST_SERVING, ST_RETURNING):
                self._cancel_current()
            else:
                self._clear_mission()
                self.current = None
                self.state = ST_IDLE
            self._external_move = False
            self.get_logger().info("전체 호출 취소")
        elif station:
            active = self.state in (ST_NAVIGATING, ST_SERVING, ST_RETURNING)
            if active and station in (self.current, self._mission):
                self._cancel_current()
            else:
                self._remove_from_queue(station)
            self.get_logger().info(f"호출 취소: {station}")
        self._publish_queue()
        # 운영자 취소 뒤에는 수동 출발을 위해 대기 큐를 바로 돌리지 않는다.

    def _on_goal_node(self, msg: String):
        name = (msg.data or "").strip()
        if name.startswith(SLOW_GOAL_PREFIX):
            name = name[len(SLOW_GOAL_PREFIX):]
        if not name:
            return
        if self.state in (ST_NAVIGATING, ST_SERVING, ST_RETURNING) and name == self.current:
            return
        sent_name, sent_at = self._last_sent_goal
        if name == sent_name and self._now() - sent_at < 2.0:
            return                              # 우리가 보낸 goal 이 취소 뒤 늦게 되돌아옴
        # HMI 수동 목적지. 미션으로 넣지 않고, 도착할 때까지 큐를 끼워 넣지 않는다.
        self._external_move = True
        self.get_logger().info(f"수동 이동 감지 -> '{name}'")

    def _on_call_dispatch(self, msg: String):
        station = (msg.data or "").strip()
        if not self._can_dispatch():
            self.get_logger().warn(
                f"출발 요청 무시 '{station or '(맨 앞)'}' "
                f"(state={self.state}, nav={self._last_nav}, 대기열={self.queue})"
            )
            return
        if station and station not in self.queue:
            self.get_logger().warn(f"출발 요청 무시: '{station}' 은 대기열에 없음")
            return
        station = station or self.queue[0]
        self.queue.remove(station)
        self.get_logger().info(f"HMI 출발 선택 -> 미션 '{station}'")
        self._start_mission(station)

    def _on_auto_dispatch(self, msg: Bool):
        enabled = bool(msg.data)
        if enabled == self.auto_dispatch:
            return
        self.auto_dispatch = enabled
        self._save_auto_dispatch()
        self.get_logger().info(
            f"다음 미션 출발 방식: {'자동 출발' if enabled else '직접 선택 출발'}"
        )
        self._publish_queue()
        if enabled:
            self._try_dispatch("complete")

    def _on_nav_state(self, msg: String):
        nav = (msg.data or "").strip()
        self._last_nav = nav or ST_IDLE
        if nav in ("navigating", "arrived", "failed", "canceled", "estoped"):
            self._goal_acked = True
        # 우리가 디스패치한 목적지에 대한 종료 상태에만 반응
        if nav == "arrived":
            self._external_move = False
            if self.state == ST_NAVIGATING:
                if self._is_robot_work_step():
                    self.state = ST_SERVING
                    self._serve_started = self._now()
                    self.get_logger().info(
                        f"도착: '{self.current}' — 로봇 작업 완료 신호 대기중"
                    )
                    self._publish_queue()
                elif self._is_sequence_last_step():
                    self.get_logger().info(
                        f"도착: '{self.current}' — 시퀀스 마지막, 작업완료 없이 다음으로"
                    )
                    self._complete_current("시퀀스 마지막 자동 완료")
                else:
                    self.state = ST_SERVING
                    self._serve_started = self._now()
                    self.get_logger().info(f"도착: '{self.current}' — 완료 대기중")
                    self._publish_queue()
            elif self.state == ST_RETURNING:
                self.get_logger().info("복귀 이동 완료")
                self.current = None
                self.state = ST_IDLE
                self._publish_queue()
            return                              # 서빙/수동 도착 중엔 큐를 끼워 넣지 않음
        elif nav == "failed":
            self._external_move = False
            if self.state in (ST_NAVIGATING, ST_RETURNING):
                self._on_nav_failed()
            return                              # 실패 중에는 다음 미션을 끼워 넣지 않음
        elif nav == "canceled":
            # 주행 취소: 현재 미션만 버린다. 대기열 전체 폐기는 /call_cancel all.
            self._external_move = False
            if self.state in (ST_NAVIGATING, ST_RETURNING, ST_SERVING):
                self.get_logger().warn(f"이동 취소 — 미션 '{self._mission}' 폐기")
                self._clear_mission()
                self.current = None
                self.state = ST_IDLE
                self._publish_queue()
            return
        elif nav == "estoped":
            # 비상정지: 진행 중이던 미션을 큐 앞으로 되돌리고 정지 유지(해제 시 처음
            # 스텝부터 재개). 스텝 단위가 아니라 미션(호출벨) 단위로 되돌린다.
            if self.state in (ST_NAVIGATING, ST_SERVING):
                m = self._mission
                if m and m not in self.queue:
                    self.queue.insert(0, m)
            if self.state in (ST_NAVIGATING, ST_RETURNING, ST_SERVING):
                self.get_logger().warn("비상정지 — 미션 보류, 해제 시 재개")
                self._clear_mission()
                self.current = None
                self.state = ST_IDLE
                self._paused = True
                self._publish_queue()
            return                              # 자동 디스패치 금지
        elif nav == "idle":
            # 비상정지 해제: 보류된 호출 재개. 실패 리셋: 대기로만 두고 자동 출발하지 않음.
            if self._paused:
                self._paused = False
                self.get_logger().info("정지 해제 — 호출 재개")
            elif self._hold_after_fail:
                self._hold_after_fail = False
                self.get_logger().info("실패 리셋 — 대기, 호출은 유지")
                return
            else:
                return
        elif nav == "navigating":
            # HMI 수동 이동 중이면 대기 큐를 끼워 넣지 않는다.
            if self._hold_after_fail:
                self._hold_after_fail = False
            return
        self._try_dispatch("resume")

    # ------------------------------------------------------------------
    # 시퀀스 로드
    # ------------------------------------------------------------------
    def _graph_path(self):
        env = os.environ.get("HERO_LOCAL_GRAPH")
        if env:
            return env
        if get_package_share_directory is not None:
            try:
                share = get_package_share_directory("hero")
                return os.path.join(share, "config", "local_graph.json")
            except Exception:
                return None
        return None

    def _load_sequences(self):
        """local_graph.json 의 'sequences' 키를 다시 읽는다(HMI 저장 반영)."""
        path = self._graph_path()
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            return
        except Exception as e:
            self.get_logger().warn(f"시퀀스 로드 실패: {e}")
            return
        raw = data.get("sequences", {}) if isinstance(data, dict) else {}
        result = {}
        if isinstance(raw, dict):
            for key, value in raw.items():
                if isinstance(value, list) and value:
                    result[str(key)] = [str(v) for v in value]
        self.sequences = result
        nodes = data.get("nodes", []) if isinstance(data, dict) else []
        self.robot_work_nodes = {
            str(n.get("name", ""))
            for n in nodes
            if isinstance(n, dict) and n.get("robot_work")
        }

    def _is_robot_work_step(self) -> bool:
        """현재 미션 스텝이 로봇 작업 노드인지 (HMI 수동 이동은 해당 없음)."""
        return self._mission is not None and self.current in self.robot_work_nodes

    def _resolve_steps(self, station: str):
        """스테이션의 스텝 목록. 시퀀스가 있으면 그것을, 없으면 단일 목적지."""
        steps = self.sequences.get(station)
        if steps:
            return list(steps)
        return [station]

    def _is_sequence_last_step(self) -> bool:
        """정의된 시퀀스의 마지막 스텝인지. 시퀀스 없는 단일 목적지는 해당 없다."""
        if not self._mission or not self._seq_steps:
            return False
        if self._mission not in self.sequences:
            return False
        return self._seq_index >= len(self._seq_steps) - 1

    # ------------------------------------------------------------------
    # 미션(시퀀스) 실행
    # ------------------------------------------------------------------
    def _start_mission(self, station: str):
        self._load_sequences()                  # 최신 시퀀스 반영
        self._mission = station
        self._seq_steps = self._resolve_steps(station)
        self._seq_index = 0
        self.retries = 0
        self.get_logger().info(
            f"미션 시작 '{station}': {' -> '.join(self._seq_steps)}"
        )
        self._send_step()

    def _send_step(self):
        node = self._seq_steps[self._seq_index]
        self.retries = 0
        self.get_logger().info(
            f"[미션 {self._mission}] 스텝 {self._seq_index + 1}/{len(self._seq_steps)} "
            f"이동 -> '{node}'"
        )
        self._send_goal(node)

    def _clear_mission(self):
        self._mission = None
        self._seq_steps = []
        self._seq_index = -1

    # ------------------------------------------------------------------
    # 큐/디스패치
    # ------------------------------------------------------------------
    def _enqueue(self, station: str):
        if station == self._mission:
            return                              # 이미 진행 중인 미션
        if station == self.current and self.state in (ST_NAVIGATING, ST_SERVING):
            return                              # 이미 처리 중
        if station in self.queue:
            return                              # 이미 대기 중(중복)
        self.queue.append(station)
        self.get_logger().info(f"호출 추가: '{station}'  대기열={self.queue}")
        self._publish_queue()

    def _remove_from_queue(self, station: str):
        if station in self.queue:
            self.queue.remove(station)
            self._publish_queue()

    def _can_dispatch(self) -> bool:
        if self._paused or self._hold_after_fail:
            return False                        # 비상정지/실패 보류 중
        if self._last_nav in ("failed", "estoped"):
            return False                        # 실패·비상정지 표시 중에는 출발하지 않음
        if self._external_move or self._last_nav == ST_NAVIGATING:
            return False                        # HMI 수동 이동 중이면 끼워 넣지 않음
        # 진행/서빙/복귀 중이면 새로 디스패치하지 않는다.
        if self.state in (ST_NAVIGATING, ST_SERVING, ST_RETURNING):
            return False
        return bool(self.queue)

    def _try_dispatch(self, reason: str):
        """reason: bell=새 호출, complete=미션 종료·운영자 조작, resume=비상정지 해제."""
        if not self._can_dispatch():
            return
        if not self.auto_dispatch:
            # 직접 선택 모드: 비상정지로 멈춘 미션 재개와, 대기 중인 다른 미션 없이
            # 들어온 첫 호출만 바로 출발한다. 나머지는 HMI 출발 선택을 기다린다.
            if reason == "complete":
                return
            if reason == "bell" and len(self.queue) > 1:
                return
        station = self.queue.pop(0)
        self._start_mission(station)            # 시퀀스대로 실행

    def _send_goal(self, station: str):
        self.current = station
        self.state = ST_NAVIGATING
        self._external_move = False
        msg = String()
        msg.data = f"{SLOW_GOAL_PREFIX}{station}" if self.slow_mode else station
        self._last_sent_goal = (station, self._now())
        self._goal_acked = False
        self.goal_pub.publish(msg)
        self.get_logger().info(f"호출 처리 -> '{station}' 전송  대기열={self.queue}")
        self._publish_queue()

    def _on_nav_failed(self):
        self.retries += 1
        if self.retries <= self.nav_retry_count:
            self.get_logger().warn(
                f"이동 실패 '{self.current}' — 재시도 {self.retries}/{self.nav_retry_count}")
            # 재시도는 카운트를 보존해야 하므로 _send_goal 직접 호출
            self._send_goal(self.current)
            return
        self.get_logger().error(
            f"이동 실패 '{self.current}' — 미션 보류, 리셋 전까지 다음 호출 금지"
        )
        failed_mission = self._mission
        self._clear_mission()
        self.current = None
        self.state = ST_IDLE
        if failed_mission and failed_mission not in self.queue:
            self.queue.insert(0, failed_mission)
        self._hold_after_fail = True
        self._publish_queue()

    def _complete_current(self, reason: str):
        """현재 서빙 스텝 완료. 다음 스텝이 있으면 이동, 없으면 다음 미션 또는 대기."""
        self.get_logger().info(f"스텝 완료 '{self.current}' ({reason})")
        if self._mission is not None and self._seq_index + 1 < len(self._seq_steps):
            self._seq_index += 1
            self._send_step()                   # 다음 경유점으로 (NAVIGATING)
            return
        finished = self._mission
        self._clear_mission()
        self.current = None
        self.state = ST_IDLE
        if finished is not None:
            self.get_logger().info(f"미션 완료 '{finished}' — 시퀀스 종료")
        self._publish_queue()
        self._try_dispatch("complete")

    def _cancel_current(self):
        self.nav_cancel_pub.publish(Empty())
        self._clear_mission()
        self.current = None
        self.state = ST_IDLE

    # ------------------------------------------------------------------
    # 주기 처리
    # ------------------------------------------------------------------
    def _housekeeping(self):
        if (self.state == ST_SERVING and self.serve_timeout > 0
                and self._now() - self._serve_started >= self.serve_timeout):
            self.get_logger().info(f"서빙 timeout({self.serve_timeout:.0f}s) — 자동 완료")
            self._complete_current("timeout")
        if (self.state in (ST_NAVIGATING, ST_RETURNING) and not self._goal_acked
                and self._now() - self._last_sent_goal[1] >= GOAL_ACK_TIMEOUT_SEC):
            self.get_logger().warn(
                f"'{self.current}' 이동 명령에 navi 응답 없음 "
                f"({GOAL_ACK_TIMEOUT_SEC:.0f}s) — 다시 전송"
            )
            self._send_goal(self.current)
        # 늦게 접속한 구독자(HMI)도 현재 상태를 받도록 주기적 재발행
        self._publish_queue()

    def _publish_queue(self):
        step_info = None
        if self._mission is not None and self._seq_steps:
            step_info = {
                "mission": self._mission,
                "index": self._seq_index,
                "total": len(self._seq_steps),
                "steps": list(self._seq_steps),
            }
        msg = String()
        msg.data = json.dumps({
            "state": self.state,
            "serving": self.current if self.state == ST_SERVING else None,
            "moving_to": self.current if self.state in (ST_NAVIGATING, ST_RETURNING) else None,
            "queue": list(self.queue),
            "mission": self._mission,
            "step": step_info,
            "auto_dispatch": self.auto_dispatch,
            "can_dispatch": self._can_dispatch(),
        }, ensure_ascii=False)
        self.queue_pub.publish(msg)

    def _load_auto_dispatch(self, default: bool) -> bool:
        try:
            with open(_dispatch_settings_path(), "r", encoding="utf-8") as f:
                return bool(json.load(f).get("auto_dispatch", default))
        except FileNotFoundError:
            return default
        except Exception as e:
            self.get_logger().warn(f"출발 방식 설정 로드 실패: {e}")
            return default

    def _save_auto_dispatch(self):
        path = _dispatch_settings_path()
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w", encoding="utf-8") as f:
                json.dump({"auto_dispatch": self.auto_dispatch}, f)
        except OSError as e:
            self.get_logger().warn(f"출발 방식 설정 저장 실패: {e}")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = CallManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
