#!/usr/bin/env python3
"""
arm_io_node — 로봇팔 하드와이어 I/O 시작 시퀀스를 담당하는 ROS 노드.

AMR 부팅을 막지 않도록 시퀀스를 백그라운드 스레드에서 돌리고, 진행 상황을
토픽으로 알린다. 로봇팔 컨트롤러 부팅은 보통 1분 이상 걸리므로 여기서
기다리는 동안에도 Nav2/HMI 는 정상적으로 올라온다.

발행:
  arm_io/ready    (std_msgs/Bool,   latched)  자동 모드 + 메인 프로그램 실행 중
  arm_io/state    (std_msgs/String, latched)  connecting|waiting_boot|...|ready|failed:<stage>
  arm_io/error    (std_msgs/Bool)             CO0 (로봇 오류 보고)
  arm_io/di_word  (std_msgs/UInt16)           GT-12DF 입력 16점 원본 워드

서비스:
  arm_io/start_sequence (std_srvs/Trigger)  시퀀스 재시도
  arm_io/stop_program   (std_srvs/Trigger)  CI1 OFF (메인 프로그램 중지)

파라미터:
  config_file                 robot_arm_io.yaml 경로 (빈 값이면 패키지 기본값)
  autostart                   기동 시 자동으로 시퀀스 실행 (기본 true)
  monitor_period_sec          CO 상태 폴링 주기 (기본 1.0)
  auto_restart                ready 이후 CO2 가 떨어지면 자동 재시도 (기본 false)
  release_program_on_shutdown 노드 종료 시 CI1 을 내릴지 (기본 false)
"""

from __future__ import annotations

import threading

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String, UInt16
from std_srvs.srv import Trigger

from arm_startup import EXIT_INTERRUPTED, ArmStartup
from crevis_io import ArmIoBoard, IoConfig, ModbusError, describe_inputs


def _latched_qos(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class _RclpyLogAdapter:
    """ArmStartup 이 기대하는 info/warning/error 를 rclpy 로거로 넘긴다.

    워커 스레드는 Ctrl-C 이후에도 정리 로그를 남기려 하는데, 그때는 rosout
    퍼블리셔의 context 가 이미 내려가 있어 rcl 이 경고를 뱉는다. 그래서 발행
    전에 context 유효성을 확인한다.
    """

    def __init__(self, logger) -> None:
        self._logger = logger

    def info(self, msg, *args) -> None:
        if rclpy.ok():
            self._logger.info(msg % args if args else str(msg))

    def warning(self, msg, *args) -> None:
        if rclpy.ok():
            self._logger.warn(msg % args if args else str(msg))

    def error(self, msg, *args) -> None:
        if rclpy.ok():
            self._logger.error(msg % args if args else str(msg))


class ArmIoNode(Node):
    def __init__(self) -> None:
        super().__init__("arm_io_node")

        self.declare_parameter("config_file", "")
        self.declare_parameter("autostart", True)
        self.declare_parameter("monitor_period_sec", 1.0)
        self.declare_parameter("auto_restart", False)
        self.declare_parameter("release_program_on_shutdown", False)

        config_file = str(self.get_parameter("config_file").value) or None
        self._autostart = bool(self.get_parameter("autostart").value)
        self._monitor_period = float(self.get_parameter("monitor_period_sec").value)
        self._auto_restart = bool(self.get_parameter("auto_restart").value)
        self._release_on_shutdown = bool(
            self.get_parameter("release_program_on_shutdown").value
        )

        self._log = _RclpyLogAdapter(self.get_logger())
        self._config = IoConfig.load(config_file)
        self._board = ArmIoBoard(self._config)

        self._ready = False
        self._state = "idle"
        self._worker: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._run_lock = threading.Lock()

        self._ready_pub = self.create_publisher(Bool, "arm_io/ready", _latched_qos())
        self._state_pub = self.create_publisher(String, "arm_io/state", _latched_qos())
        self._error_pub = self.create_publisher(Bool, "arm_io/error", 10)
        self._di_pub = self.create_publisher(UInt16, "arm_io/di_word", 10)

        cb_group = ReentrantCallbackGroup()
        self.create_service(
            Trigger, "arm_io/start_sequence", self._on_start, callback_group=cb_group
        )
        self.create_service(
            Trigger, "arm_io/stop_program", self._on_stop, callback_group=cb_group
        )
        self.create_timer(self._monitor_period, self._on_monitor, callback_group=cb_group)

        self._publish_state("idle")
        self._publish_ready(False)
        self.get_logger().info(
            f"arm_io_node up: Crevis {self._config.host}:{self._config.port}, "
            f"CI0=DO{self._config.outputs['mode_toggle']} "
            f"CI1=DO{self._config.outputs['program_start']}, "
            f"start_mode={self._config.program_start_mode}, "
            f"config={self._config.source_path or '내장 기본값'}"
        )

        if self._autostart:
            self._spawn_sequence()

    # ----- 발행 -----

    def _publish_state(self, state: str) -> None:
        self._state = state
        # 워커 스레드가 종료 중에 발행하면 context 가 이미 내려가 있을 수 있다.
        if not rclpy.ok():
            return
        msg = String()
        msg.data = state
        self._state_pub.publish(msg)

    def _publish_ready(self, ready: bool) -> None:
        self._ready = ready
        if not rclpy.ok():
            return
        msg = Bool()
        msg.data = ready
        self._ready_pub.publish(msg)

    # ----- 시퀀스 실행 -----

    def _spawn_sequence(self) -> bool:
        if not self._run_lock.acquire(blocking=False):
            return False
        self._stop_event.clear()
        self._worker = threading.Thread(
            target=self._run_sequence, name="arm_startup", daemon=True
        )
        self._worker.start()
        return True

    def _run_sequence(self) -> None:
        try:
            self._publish_ready(False)
            seq = ArmStartup(self._board, log=self._log, on_stage=self._publish_state)
            result = seq.run(self._stop_event)
            if result.code == EXIT_INTERRUPTED:
                self._publish_state("cancelled")
                self._publish_ready(False)
                self._log.info(f"시작 시퀀스 중단: {result.message}")
                return
            self._publish_state(result.stage if result.ok else f"failed:{result.stage}")
            self._publish_ready(result.ok)
            if result.ok:
                self.get_logger().info(f"로봇팔 준비 완료: {result.message}")
            else:
                self.get_logger().error(
                    f"로봇팔 시작 실패({result.code}) [{result.stage}] {result.message} "
                    f"— 재시도: ros2 service call /arm_io/start_sequence std_srvs/srv/Trigger"
                )
        except Exception as exc:  # 워커 스레드가 조용히 죽지 않도록
            self.get_logger().error(f"시작 시퀀스 예외: {exc}")
            self._publish_state("failed:exception")
            self._publish_ready(False)
        finally:
            self._run_lock.release()

    # ----- 감시 -----

    def _on_monitor(self) -> None:
        if not self._board.connected:
            return
        try:
            states = self._board.read_inputs()
        except (OSError, ModbusError):
            return

        error = Bool()
        error.data = bool(states.get("error"))
        self._error_pub.publish(error)

        di = UInt16()
        di.data = self._board.read_di_word()
        self._di_pub.publish(di)

        if not self._ready:
            return

        if states.get("error"):
            self.get_logger().error(f"로봇 오류(CO0) 감지: {describe_inputs(states)}")
            self._publish_state("failed:robot_error")
            self._publish_ready(False)
            return

        if not states.get("program_running"):
            self.get_logger().warn(f"CO2 가 OFF 로 떨어졌습니다: {describe_inputs(states)}")
            self._publish_state("failed:program_stopped")
            self._publish_ready(False)
            if self._auto_restart:
                self.get_logger().info("auto_restart=true — 시작 시퀀스 재시도")
                self._spawn_sequence()

    # ----- 서비스 -----

    def _on_start(self, _request, response):
        if self._spawn_sequence():
            response.success = True
            response.message = "started"
        else:
            response.success = False
            response.message = f"already running (state={self._state})"
        return response

    def _on_stop(self, _request, response):
        try:
            seq = ArmStartup(self._board, log=self._log)
            ok = seq.stop_program()
            self._publish_ready(False)
            self._publish_state("stopped" if ok else "failed:stop_program")
            response.success = bool(ok)
            response.message = "CI1 OFF" if ok else "CI1 은 내렸으나 CO2 가 여전히 ON"
        except (OSError, ModbusError) as exc:
            response.success = False
            response.message = f"IO 통신 실패: {exc}"
        return response

    # ----- 종료 -----

    def shutdown(self) -> None:
        self._stop_event.set()
        if self._worker is not None:
            self._worker.join(timeout=5.0)
        try:
            self._board.set_ci("mode_toggle", False)
            if self._release_on_shutdown:
                self.get_logger().info("release_program_on_shutdown=true — CI1 OFF")
                self._board.set_ci("program_start", False)
        except (OSError, ModbusError, KeyError):
            pass
        self._board.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArmIoNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
