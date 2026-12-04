#!/usr/bin/env python3
"""
robot_arm_bridge — AMR(Hero)와 다관절 로봇(hero.lua) 사이의 TCP 연동 ROS 노드.

- Hero(192.168.1.5)에서 TCP 서버를 상시 열어 로봇(192.168.1.21)의 연결을 유지.
- navi.py 가 robot_work 노드에 도착하면 `trigger_robot_work` 서비스를 호출한다.
  이 노드는 로봇에 START 를 보내고 busy/done 피드백을 기다린 뒤 결과를 돌려준다.

프로토콜:
  로봇 -> Hero : "ready" | "busy" | "done" | "error,<msg>"
  Hero -> 로봇 : "START,<job>" | "QUIT"

서비스:
  trigger_robot_work (std_srvs/Trigger)
    -> success=True/False, message=상세

구독:
  robot_arm/work_job (std_msgs/String, latched)  다음에 수행할 작업 식별자.
    navi.py 가 경로 출발 시점에 발행하므로 도착 시점에는 이미 받아 둔 상태다.
    robot_work 노드가 아니면 빈 문자열이 온다.

발행:
  robot_arm/connected (std_msgs/Bool, latched)  로봇 연결 여부
  robot_arm/state     (std_msgs/String)          idle|working|done|error|...
"""

from __future__ import annotations

import threading

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from hero_robot_tcp_server import RobotArmTcpServer, _load_config

DEFAULT_HERO_IP = "192.168.1.5"
DEFAULT_PORT = 7930


def _latched_qos(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class RobotArmBridge(Node):
    def __init__(self) -> None:
        super().__init__("robot_arm_bridge")

        cfg = _load_config()
        hero_cfg = cfg.get("hero", {})

        self.declare_parameter("host", hero_cfg.get("ip", DEFAULT_HERO_IP))
        self.declare_parameter("port", int(hero_cfg.get("port", DEFAULT_PORT)))
        self.declare_parameter("ready_timeout_sec", 30.0)
        self.declare_parameter("busy_timeout_sec", 60.0)
        self.declare_parameter("done_timeout_sec", 300.0)

        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        self._ready_timeout = float(self.get_parameter("ready_timeout_sec").value)
        self._busy_timeout = float(self.get_parameter("busy_timeout_sec").value)
        self._done_timeout = float(self.get_parameter("done_timeout_sec").value)

        self._server = RobotArmTcpServer(self.host, self.port)
        self._work_lock = threading.Lock()
        self._running = True
        self._job = ""

        self._connected_pub = self.create_publisher(
            Bool, "robot_arm/connected", _latched_qos()
        )
        self._state_pub = self.create_publisher(String, "robot_arm/state", 10)
        self.create_subscription(
            String, "robot_arm/work_job", self._on_work_job, _latched_qos()
        )

        # 작업 중에도 상태 타이머가 동작하도록 Reentrant + MultiThreadedExecutor 사용.
        cb_group = ReentrantCallbackGroup()
        self._srv = self.create_service(
            Trigger, "trigger_robot_work", self._on_trigger, callback_group=cb_group
        )
        self.create_timer(1.0, self._publish_connected, callback_group=cb_group)

        self._server.start()
        self._accept_thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._accept_thread.start()

        self._publish_state("idle")
        self.get_logger().info(
            f"robot_arm_bridge up: TCP {self.host}:{self.port}, "
            f"service 'trigger_robot_work'"
        )

    def _accept_loop(self) -> None:
        """로봇 연결을 상시 대기/유지. 끊기면 다시 accept."""
        while self._running and rclpy.ok():
            if self._server.connected:
                # 이미 연결됨. 작업 중이 아닐 때만 잠깐 쉬며 유지.
                threading.Event().wait(0.5)
                continue
            self.get_logger().info("로봇 연결 대기 중...")
            if self._server.accept(timeout=2.0):
                addr = self._server.client_addr
                self.get_logger().info(f"로봇 연결됨: {addr}")

    def _publish_connected(self) -> None:
        msg = Bool()
        msg.data = self._server.connected
        self._connected_pub.publish(msg)

    def _publish_state(self, state: str) -> None:
        msg = String()
        msg.data = state
        self._state_pub.publish(msg)

    def _on_work_job(self, msg: String) -> None:
        job = str(msg.data).strip()
        if job != self._job:
            self.get_logger().info(f"work job: '{self._job}' -> '{job}'")
        self._job = job

    def _on_trigger(self, request, response):
        if not self._server.connected:
            response.success = False
            response.message = "robot not connected"
            self._publish_state("error")
            self.get_logger().error("trigger_robot_work: 로봇 미연결")
            return response

        if not self._work_lock.acquire(blocking=False):
            response.success = False
            response.message = "robot busy (another work in progress)"
            self.get_logger().warn("trigger_robot_work: 이미 작업 중")
            return response

        job = self._job
        if not job:
            # 로봇은 job 없는 START 를 unknown_job 으로 되돌려준다. 엉뚱한
            # 시퀀스가 도는 것보다 명시적 실패가 낫다.
            self.get_logger().warn(
                "trigger_robot_work: work job 이 비어 있음 — robot_arm/work_job "
                "발행 여부를 확인하세요"
            )

        try:
            self._publish_state("working")
            self.get_logger().info(f"robot work START,{job} -> busy/done 대기")
            ok, detail = self._server.start_work(
                ready_timeout=self._ready_timeout,
                busy_timeout=self._busy_timeout,
                done_timeout=self._done_timeout,
                job=job,
            )
            response.success = bool(ok)
            response.message = str(detail)
            self._publish_state("done" if ok else "error")
            if ok:
                self.get_logger().info(f"robot work done (job={job})")
            else:
                self.get_logger().error(f"robot work 실패 (job={job}): {detail}")
            return response
        finally:
            self._work_lock.release()

    def shutdown(self) -> None:
        self._running = False
        try:
            self._server.send_quit()
        except Exception:
            pass
        self._server.stop()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotArmBridge()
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
