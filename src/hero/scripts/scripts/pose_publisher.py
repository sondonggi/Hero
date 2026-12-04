#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String, Bool
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import sys
import os
import time
import requests
import threading
import math
import json
import paho.mqtt.client as mqtt

class PosePublisher(Node):
    def __init__(self):
        super().__init__('pose_publisher')
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.goal_node_pub = self.create_publisher(String, 'goal_node', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.emergency_stop_pub = self.create_publisher(Bool, 'emergency_stop', 10)
        
        # AMCL 미사용 시: /Odometry(FAST-LIO)에서 현재 포즈를 받아 MQTT로 전달
        self.odom_pose_sub = self.create_subscription(
            Odometry,
            '/Odometry',
            self.odom_pose_callback,
            10
        )
        
        # API 서버 설정 및 로봇 ID (참고용, HTTP는 사용하지 않음)
        self.api_host = '192.168.127.100'
        self.api_port = '8000'
        self.robot_id = int(os.environ.get('HERO_ROBOT_ID', '1'))
        # HTTP 방식 제거됨 - MQTT만 사용
        # self.api_url = f"http://{self.api_host}:{self.api_port}/robots/{self.robot_id}/pose/update"
        
        # MQTT 설정 (필수)
        self.mqtt_broker_host = os.environ.get('MQTT_BROKER_HOST', '192.168.127.100')
        self.mqtt_broker_port = int(os.environ.get('MQTT_BROKER_PORT', '1883'))
        
        # MQTT 클라이언트 초기화 (필수)
        self.mqtt_client = None
        self.mqtt_topic = f"hero/robot/{self.robot_id}/pose"
        self.mqtt_command_topic = f"hero/robot/{self.robot_id}/command"
        self._mqtt_reconnecting = False  # 재연결 중 플래그
        self._mqtt_reconnect_timer = None  # 재연결 타이머 추적
        self._connect_mqtt()
        
        # 마지막 업데이트 시간 (중복 업데이트 방지)
        self.last_update_time = 0
        self.update_interval = 0.5  # 0.5초마다 업데이트 (2Hz) - 네트워크 부하 감소
        self.update_interval_navigating = 0.2  # 네비게이션 중에는 0.2초마다 (5Hz)
        self.is_navigating = False  # 네비게이션 상태 추적
        
        # 초기화 완료 로그 (강화)
        init_msg = f'[PosePublisher 초기화 완료] robot_id={self.robot_id}, MQTT 브로커={self.mqtt_broker_host}:{self.mqtt_broker_port}, 명령 토픽={self.mqtt_command_topic}, 포즈 토픽={self.mqtt_topic}'
        self.get_logger().info(init_msg)
        print(init_msg)  # 콘솔에도 출력
        
        # Odometry pose 구독 확인 로그
        self.get_logger().info('[Odometry 구독] /Odometry 토픽 구독 시작')
        print('[Odometry 구독] /Odometry 토픽 구독 시작')
        
        # 주기적으로 AMCL pose 수신 상태 확인 (10초 후)
        threading.Timer(10.0, self._check_odom_reception).start()
        
        # 노드 목록 초기 로드 (HTTP - 초기화 시 한 번만)
        self._nodes_cache = None
        self._nodes_load_attempted = False
        threading.Timer(2.0, self._load_nodes_cache).start()  # 2초 후 초기 로드
    
    def _connect_mqtt(self):
        """MQTT 브로커 연결 (재연결 지원)"""
        # 이미 재연결 중이면 무시
        if self._mqtt_reconnecting:
            return
        
        try:
            # 기존 클라이언트 정리
            if self.mqtt_client is not None:
                try:
                    self.mqtt_client.loop_stop()
                    self.mqtt_client.disconnect()
                except:
                    pass
                self.mqtt_client = None
            
            self._mqtt_reconnecting = True
            self.mqtt_client = mqtt.Client(client_id=f"hero_robot_{self.robot_id}")
            self.mqtt_client.on_connect = self._on_mqtt_connect
            self.mqtt_client.on_disconnect = self._on_mqtt_disconnect
            self.mqtt_client.on_message = self._on_mqtt_message
            self.mqtt_client.connect(self.mqtt_broker_host, self.mqtt_broker_port, keepalive=60)
            self.mqtt_client.loop_start()
            self.get_logger().debug(f'[MQTT 연결 시도] {self.mqtt_broker_host}:{self.mqtt_broker_port}')
        except Exception as e:
            self.get_logger().error(f'[MQTT 연결 실패] {e}, 5초 후 재시도...')
            self.mqtt_client = None
            self._mqtt_reconnecting = False
            # 5초 후 재연결 시도
            if self._mqtt_reconnect_timer is not None:
                try:
                    self._mqtt_reconnect_timer.cancel()
                except:
                    pass
            self._mqtt_reconnect_timer = threading.Timer(5.0, self._connect_mqtt)
            self._mqtt_reconnect_timer.start()
    
    def _on_mqtt_connect(self, client, userdata, flags, rc):
        """MQTT 연결 성공 콜백"""
        if rc == 0:
            self._mqtt_reconnecting = False  # 재연결 성공
            if self._mqtt_reconnect_timer is not None:
                try:
                    self._mqtt_reconnect_timer.cancel()
                except:
                    pass
                self._mqtt_reconnect_timer = None
            self.get_logger().debug(f'[MQTT 연결 성공] 브로커: {self.mqtt_broker_host}:{self.mqtt_broker_port}')
            # 명령 토픽 구독
            result = client.subscribe(self.mqtt_command_topic, qos=1)
            if result[0] == mqtt.MQTT_ERR_SUCCESS:
                self.get_logger().debug(f'[MQTT 토픽 구독] {self.mqtt_command_topic}')
            else:
                self.get_logger().error(f'[MQTT 토픽 구독 실패] {self.mqtt_command_topic}, rc={result[0]}')
        else:
            self._mqtt_reconnecting = False  # 연결 실패 시 재연결 플래그 해제
            self.get_logger().error(f'[MQTT 연결 실패] 코드: {rc}')
    
    def _on_mqtt_disconnect(self, client, userdata, rc):
        """MQTT 연결 해제 콜백"""
        # 코드 7은 정상적인 연결 해제이므로 DEBUG 레벨로 변경
        # 코드 0은 정상 종료이므로 로그 없음
        if rc == 0:
            # 정상 종료
            self._mqtt_reconnecting = False
            return
        
        # 재연결 중이 아니고, 타이머가 없을 때만 재연결 시도
        if not self._mqtt_reconnecting:
            # 코드 7은 일반적인 연결 해제이므로 DEBUG 레벨
            if rc == 7:
                self.get_logger().debug(f'[MQTT 연결 해제] 코드: {rc}, 재연결 시도...')
            else:
                self.get_logger().warn(f'[MQTT 연결 해제] 코드: {rc}, 재연결 시도...')
            
            # 기존 타이머 취소
            if self._mqtt_reconnect_timer is not None:
                try:
                    self._mqtt_reconnect_timer.cancel()
                except:
                    pass
            
            # 재연결 시도 (5초 후)
            self._mqtt_reconnect_timer = threading.Timer(5.0, self._connect_mqtt)
            self._mqtt_reconnect_timer.start()
    
    def _on_mqtt_message(self, client, userdata, msg):
        """MQTT 명령 메시지 수신 콜백"""
        try:
            # 노드가 종료 중인지 확인
            if not rclpy.ok():
                print('[MQTT] ROS2 노드가 종료 중입니다. 메시지 무시.')
                return
            
            topic = msg.topic
            payload = msg.payload.decode('utf-8')
            data = json.loads(payload)
            
            self.get_logger().info(f'[MQTT 명령 수신] 토픽: {topic}, 데이터: {data}')
            
            command = data.get('command')
            
            if command == 'spawn_robot':
                x = data.get('x')
                y = data.get('y')
                theta = data.get('theta', 0.0)
                
                if x is not None and y is not None:
                    self.get_logger().info(f'[스폰 명령 처리] 좌표: ({x}, {y}, {theta})')
                    print(f'[스폰 명령 처리] 좌표: ({x}, {y}, {theta})')  # 콘솔에도 출력
                    # ROS2 토픽 발행
                    self.publish_initial_pose(x, y, theta)
                    self.get_logger().info(f'[Initial pose 발행 완료] x={x}, y={y}, theta={theta}')
                    print(f'[Initial pose 발행 완료] x={x}, y={y}, theta={theta}')  # 콘솔에도 출력
                else:
                    self.get_logger().warn('스폰 명령에 x, y 좌표가 없습니다')
                    print('스폰 명령에 x, y 좌표가 없습니다')
            elif command == 'start_navigation':
                goal_node_name = data.get('goal_node_name')
                if goal_node_name:
                    self.get_logger().info(f'네비게이션 명령 수신: {goal_node_name}')
                    self.is_navigating = True  # 네비게이션 시작
                    self.publish_goal_node(goal_node_name)
                else:
                    self.get_logger().warn('네비게이션 명령에 goal_node_name이 없습니다')
            elif command == 'stop_navigation':
                self.get_logger().info('정지 명령 수신')
                self.is_navigating = False  # 네비게이션 종료
                self.publish_stop()
            else:
                self.get_logger().warn(f'알 수 없는 명령: {command}')
                
        except json.JSONDecodeError as e:
            print(f'MQTT 메시지 JSON 파싱 오류: {e}')
        except Exception as e:
            # rclpy 로거는 exc_info를 지원하지 않으므로 print 사용
            import traceback
            print(f'MQTT 메시지 처리 오류: {e}')
            traceback.print_exc()
        
    def odom_pose_callback(self, msg: Odometry):
        """Odometry pose를 받아서 MQTT로 전송 (HTTP 제거)"""
        current_time = time.time()
        
        # 업데이트 간격 체크 (네비게이션 중에는 더 자주 업데이트)
        update_interval = self.update_interval_navigating if self.is_navigating else self.update_interval
        
        if current_time - self.last_update_time < update_interval:
            return
            
        self.last_update_time = current_time
        
        # Odometry pose 수신 확인 로깅 (처음 5개만)
        if not hasattr(self, '_odom_received_count'):
            self._odom_received_count = 0
        self._odom_received_count += 1
        if self._odom_received_count <= 5:
            x = msg.pose.pose.position.x
            y = msg.pose.pose.position.y
            self.get_logger().info(f'[Odometry 수신 #{self._odom_received_count}] pose 수신: ({x:.3f}, {y:.3f})')
            print(f'[Odometry 수신 #{self._odom_received_count}] pose 수신: ({x:.3f}, {y:.3f})')
        
        # 쿼터니언을 오일러 각도로 변환
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        
        theta = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        
        # MQTT로 pose 발행 (항상 발행 - 네비게이션 중에도)
        self.publish_pose_to_mqtt(x, y, theta)
        
        # current_node_id도 업데이트 (너무 자주 업데이트하지 않도록)
        if not hasattr(self, '_last_node_update_time'):
            self._last_node_update_time = 0
        
        # current_node_id는 3초마다만 업데이트 (네트워크 부하 감소)
        if current_time - self._last_node_update_time >= 3.0:
            self.update_current_node_id(x, y)
            self._last_node_update_time = current_time
    
    def _check_odom_reception(self):
        """Odometry pose 수신 상태 확인"""
        if not hasattr(self, '_odom_received_count') or self._odom_received_count == 0:
            warning_msg = '[경고] Odometry pose를 아직 수신하지 못했습니다. /Odometry 토픽이 발행되고 있는지 확인하세요.'
            self.get_logger().warn(warning_msg)
            print(warning_msg)
            # 10초 후 다시 확인
            threading.Timer(10.0, self._check_odom_reception).start()
        else:
            info_msg = f'[확인] Odometry pose 수신 중: 총 {self._odom_received_count}개 수신됨'
            self.get_logger().info(info_msg)
            print(info_msg)
        
    def publish_pose_to_mqtt(self, x, y, theta):
        """MQTT로 pose 발행 (HTTP 제거)"""
        if not self.mqtt_client:
            # MQTT 클라이언트가 없으면 재연결 시도
            self.get_logger().warn('MQTT 클라이언트 없음, 재연결 시도...')
            self._connect_mqtt()
            return
        
        # MQTT 클라이언트 연결 상태 확인
        if not self.mqtt_client.is_connected():
            self.get_logger().warn('MQTT 클라이언트 연결 끊김, 재연결 시도...')
            self._connect_mqtt()
            return
        
        try:
            pose_data = {
                "x": float(x),
                "y": float(y),
                "theta": float(theta)
            }
            
            result = self.mqtt_client.publish(
                self.mqtt_topic,
                json.dumps(pose_data),
                qos=1
            )
            
            if result.rc == mqtt.MQTT_ERR_SUCCESS:
                # 처음 10개는 모두 로그 출력, 이후는 50개마다
                if not hasattr(self, '_pose_log_count'):
                    self._pose_log_count = 0
                self._pose_log_count += 1
                if self._pose_log_count <= 10 or self._pose_log_count % 50 == 0:
                    self.get_logger().info(f'[포즈 발행 #{self._pose_log_count}] MQTT pose 발행: ({x:.3f}, {y:.3f}, {math.degrees(theta):.1f}°) 토픽: {self.mqtt_topic}')
            else:
                self.get_logger().error(f'[포즈 발행 실패] MQTT pose 발행 실패: rc={result.rc}, 토픽: {self.mqtt_topic}')
                # 발행 실패 시 재연결 시도
                if result.rc == mqtt.MQTT_ERR_NO_CONN:
                    self.get_logger().warn('MQTT 연결 없음, 재연결 시도...')
                    self._connect_mqtt()
                
        except Exception as e:
            self.get_logger().error(f'[포즈 발행 오류] MQTT pose 발행 오류: {e}')
            # 오류 발생 시 재연결 시도
            self._connect_mqtt()
    
    # HTTP 폴링 방식 제거됨 - MQTT만 사용
    
    def _load_nodes_cache(self):
        """노드 목록을 HTTP로 초기 로드 (초기화 시 한 번만 호출)"""
        try:
            nodes_response = requests.get(f"http://{self.api_host}:{self.api_port}/nodes", timeout=2)
            if nodes_response.status_code == 200:
                self._nodes_cache = nodes_response.json()
                self.get_logger().info(f'노드 캐시 로드 완료: {len(self._nodes_cache)}개 노드 (HTTP - 초기화 시 한 번만)')
                print(f'[노드 캐시] {len(self._nodes_cache)}개 노드 로드 완료')
                return True
            else:
                self.get_logger().warn(f'노드 목록 조회 실패: {nodes_response.status_code}')
                return False
        except Exception as e:
            self.get_logger().warn(f'노드 목록 조회 오류: {e}')
            return False
    
    def update_current_node_id(self, x, y):
        """가장 가까운 노드를 찾아서 current_node_id MQTT로 발행 (HTTP 없이 캐시만 사용)"""
        try:
            # 노드 목록 캐시 확인 (초기화 시 한 번만 HTTP로 로드됨)
            if not hasattr(self, '_nodes_cache') or self._nodes_cache is None:
                # 캐시가 없으면 초기 로드 시도 (한 번만)
                if not hasattr(self, '_nodes_load_attempted'):
                    self._nodes_load_attempted = True
                    if not self._load_nodes_cache():
                        return  # 로드 실패 시 종료
                else:
                    return  # 이미 시도했으면 종료
            
            nodes = self._nodes_cache
            if not nodes:
                return
                
            closest_node_id = None
            closest_node_name = None
            min_distance = float('inf')
            
            for node in nodes:
                node_x = node.get('x', 0)
                node_y = node.get('y', 0)
                distance = math.sqrt((x - node_x)**2 + (y - node_y)**2)
                
                # 거리 제한을 5m로 완화 (기존 2m)
                if distance < min_distance and distance < 5.0:
                    min_distance = distance
                    closest_node_id = node.get('id')
                    closest_node_name = node.get('name', f'Node_{closest_node_id}')
            
            # 현재 current_node_id와 다를 때만 MQTT로 발행 (불필요한 업데이트 방지)
            if closest_node_id:
                if not hasattr(self, '_last_current_node_id'):
                    self._last_current_node_id = None
                
                if self._last_current_node_id != closest_node_id:
                    # MQTT로 current_node_id 발행
                    current_node_topic = f"hero/robot/{self.robot_id}/current_node"
                    current_node_data = {
                        'current_node_id': closest_node_id
                    }
                    
                    if self.mqtt_client:
                        try:
                            result = self.mqtt_client.publish(
                                current_node_topic,
                                json.dumps(current_node_data),
                                qos=1
                            )
                            if result.rc == mqtt.MQTT_ERR_SUCCESS:
                                self.get_logger().info(f'[현재노드변경] {self._last_current_node_id} → {closest_node_id} ({closest_node_name}) 거리: {min_distance:.2f}m')
                                print(f'[현재노드변경] {self._last_current_node_id} → {closest_node_id} ({closest_node_name}) 거리: {min_distance:.2f}m')
                                self._last_current_node_id = closest_node_id
                            else:
                                self.get_logger().warn(f'current_node_id MQTT 발행 실패: rc={result.rc}')
                        except Exception as e:
                            self.get_logger().warn(f'current_node_id MQTT 발행 오류: {e}')
                    
        except Exception as e:
            self.get_logger().warn(f'current_node_id 업데이트 실패: {e}')
        
    def publish_initial_pose(self, x, y, theta):
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.frame_id = "map"
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        
        pose_msg.pose.pose.position.x = x
        pose_msg.pose.pose.position.y = y
        pose_msg.pose.pose.position.z = 0.0
        
        # 쿼터니언으로 변환
        import math
        pose_msg.pose.pose.orientation.x = 0.0
        pose_msg.pose.pose.orientation.y = 0.0
        pose_msg.pose.pose.orientation.z = math.sin(theta/2)
        pose_msg.pose.pose.orientation.w = math.cos(theta/2)
        
        # 공분산 행렬
        pose_msg.pose.covariance = [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.06]
        
        self.initial_pose_pub.publish(pose_msg)
        self.get_logger().info(f'Initial pose published: x={x}, y={y}, theta={theta}')
        
    def publish_goal_node(self, node_name):
        # 노드가 종료 중인지 확인
        if not rclpy.ok():
            print(f'[publish_goal_node] ROS2 노드가 종료 중입니다. 발행 무시: {node_name}')
            return
        
        try:
            goal_msg = String()
            goal_msg.data = node_name
            self.goal_node_pub.publish(goal_msg)
            self.get_logger().info(f'네비게이션 목표 노드 발행: {node_name}')
            self.get_logger().info(f'경로 계획이 시작됩니다. curvature_path_planner에서 경로를 생성합니다.')
            self.get_logger().info(f'목표 노드 토픽 발행 완료 - curvature_path_planner가 수신할 예정')
        except Exception as e:
            print(f'[publish_goal_node] 발행 오류: {e}')
        
    def publish_stop(self):
        # 비상 정지 신호 발행 (여러 번 발행하여 확실히 전달)
        for i in range(3):
            emergency_msg = Bool()
            emergency_msg.data = True
            self.emergency_stop_pub.publish(emergency_msg)
            time.sleep(0.1)
        
        self.get_logger().info('비상 정지 신호 발행 - 네비게이션이 즉시 중단됩니다')
        
        # cmd_vel도 0으로 발행 (추가 안전장치)
        for i in range(5):
            stop_msg = Twist()
            stop_msg.linear.x = 0.0
            stop_msg.linear.y = 0.0
            stop_msg.linear.z = 0.0
            stop_msg.angular.x = 0.0
            stop_msg.angular.y = 0.0
            stop_msg.angular.z = 0.0
            self.cmd_vel_pub.publish(stop_msg)
            time.sleep(0.1)
        
        self.get_logger().info('cmd_vel 정지 명령 발행 - 로봇이 즉시 정지합니다')

def main():
    if len(sys.argv) < 2:
        print("Usage: python3 pose_publisher.py <command> [args...]")
        print("Commands:")
        print("  spawn <x> <y> <theta> - Publish initial pose")
        print("  navigate <node_name> - Publish goal node")
        print("  stop - Publish stop command")
        return
        
    rclpy.init()
    node = PosePublisher()
    
    command = sys.argv[1]
    
    try:
        if command == "spawn" and len(sys.argv) >= 5:
            x = float(sys.argv[2])
            y = float(sys.argv[3])
            theta = float(sys.argv[4])
            node.publish_initial_pose(x, y, theta)
            time.sleep(0.5)  # 메시지가 발행될 시간
            
        elif command == "navigate" and len(sys.argv) >= 3:
            node_name = sys.argv[2]
            node.publish_goal_node(node_name)
            time.sleep(0.5)
            
        elif command == "stop":
            node.publish_stop()
            time.sleep(0.5)
            
        else:
            print("Invalid command or arguments")
            
    except Exception as e:
        print(f"Error: {e}")
    finally:
        # MQTT 연결 종료
        if node.mqtt_client:
            node.mqtt_client.loop_stop()
            node.mqtt_client.disconnect()
        node.destroy_node()
        rclpy.shutdown()

def main_node():
    """ROS2 노드로 실행할 때 사용"""
    rclpy.init()
    node = PosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # MQTT 연결 종료
        if node.mqtt_client:
            node.mqtt_client.loop_stop()
            node.mqtt_client.disconnect()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    # 명령행 인수가 있으면 스크립트 모드, 없으면 노드 모드
    if len(sys.argv) > 1:
        main()
    else:
        main_node() 