#!/usr/bin/env python3

import subprocess
import time
import json
import os
import signal
import sys
from http.server import HTTPServer, BaseHTTPRequestHandler
import urllib.parse
import requests
import threading
import math
import paho.mqtt.client as mqtt

class RobotServer(BaseHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        self.running_processes = []
        super().__init__(*args, **kwargs)

    def log_message(self, format, *args):
        pass

    def do_GET(self):
        if self.path == '/health':
            self.send_response(200)
            self.send_header('Content-type', 'application/json')
            self.end_headers()
            response = {"status": "ok", "message": "Robot server is running"}
            self.wfile.write(json.dumps(response).encode())
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        content_length = int(self.headers['Content-Length'])
        post_data = self.rfile.read(content_length)
        
        try:
            data = json.loads(post_data.decode('utf-8'))
            command = data.get('command')
            
            if command == 'spawn_robot':
                response = self.handle_robot_spawn(data)
            elif command == 'start_navigation':
                response = self.handle_navigation(data)
            elif command == 'stop_navigation':
                response = self.handle_stop_navigation(data)
            else:
                response = {"status": "error", "message": f"Unknown command: {command}"}
                
        except json.JSONDecodeError:
            response = {"status": "error", "message": "Invalid JSON"}
        except Exception as e:
            response = {"status": "error", "message": str(e)}
        
        self.send_response(200)
        self.send_header('Content-type', 'application/json')
        self.end_headers()
        self.wfile.write(json.dumps(response).encode())

    def _resolve_robot_id(self, data):
        try:
            rid = data.get('robot_id') if isinstance(data, dict) else None
            if rid is None:
                rid = os.environ.get('HERO_ROBOT_ID')
            if rid is None:
                return 1
            return int(rid)
        except Exception:
            return 1

    def _subprocess_env_for_robot(self, robot_id: int):
        env = os.environ.copy()
        env['ROS_DOMAIN_ID'] = str(robot_id)
        env['HERO_ROBOT_ID'] = str(robot_id)
        return env

    def handle_robot_spawn(self, data):
        try:
            robot_id = self._resolve_robot_id(data)
            x = data.get('x', 0.0)
            y = data.get('y', 0.0)
            theta = data.get('theta', 0.0)
            
            print(f"로봇 스폰 요청: ({x}, {y}, {theta})")
            
            print("ROS2 토픽으로 initialpose 발행 시작...")
            
            env = self._subprocess_env_for_robot(robot_id)
            
            # 쿼터니언 계산 (theta는 z축 회전)
            import math
            qz = math.sin(theta / 2.0)
            qw = math.cos(theta / 2.0)
            
            # initialpose 토픽 메시지 형식
            pose_msg = (
                f"{{"
                f"header: {{stamp: {{sec: 0, nanosec: 0}}, frame_id: 'map'}}, "
                f"pose: {{"
                f"pose: {{"
                f"position: {{x: {x}, y: {y}, z: 0.0}}, "
                f"orientation: {{x: 0.0, y: 0.0, z: {qz}, w: {qw}}}"
                f"}}, "
                f"covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.06]"
                f"}}"
                f"}}"
            )
            
            # 여러 번 발행하여 확실히 전달
            success_count = 0
            for i in range(3):
                try:
                    pose_cmd = [
                        'ros2', 'topic', 'pub', '--once',
                        'initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped',
                        pose_msg
                    ]
                    result = subprocess.run(pose_cmd, capture_output=True, text=True, timeout=5, env=env)
                    if result.returncode == 0:
                        success_count += 1
                        print(f"initialpose 토픽 발행 성공 ({i+1}/3)")
                    else:
                        print(f"initialpose 토픽 발행 시도 {i+1} 실패: {result.stderr[:200]}")
                except subprocess.TimeoutExpired:
                    print(f"initialpose 토픽 발행 시도 {i+1} 타임아웃")
                except Exception as e:
                    print(f"initialpose 토픽 발행 시도 {i+1} 오류: {e}")
                time.sleep(0.3)
            
            if success_count == 0:
                print("AMCL 상태 확인 중...")
                
                amcl_check = subprocess.run(["ros2", "node", "list"], capture_output=True, text=True, timeout=5, env=env)
                if amcl_check.returncode == 0:
                    if "/amcl" in amcl_check.stdout:
                        print("AMCL 노드가 실행 중입니다. 재초기화 시도...")
                        
                        deactivate_cmd = ["ros2", "lifecycle", "set", "/amcl", "deactivate"]
                        result = subprocess.run(deactivate_cmd, capture_output=True, text=True, timeout=5, env=env)
                        if result.returncode != 0:
                            print(f"AMCL 비활성화 실패: {result.stderr}")
                        
                        time.sleep(2)
                        
                        activate_cmd = ["ros2", "lifecycle", "set", "/amcl", "activate"]
                        result = subprocess.run(activate_cmd, capture_output=True, text=True, timeout=5, env=env)
                        if result.returncode != 0:
                            print(f"AMCL 활성화 실패: {result.stderr}")
                        
                        time.sleep(3)
                        
                        # 재시도
                        for i in range(3):
                            try:
                                pose_cmd = [
                                    'ros2', 'topic', 'pub', '--once',
                                    'initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped',
                                    pose_msg
                                ]
                                result = subprocess.run(pose_cmd, capture_output=True, text=True, timeout=5, env=env)
                                if result.returncode == 0:
                                    success_count += 1
                                    print(f"재시도 후 initialpose 토픽 발행 성공 ({i+1}/3)")
                            except:
                                pass
                            time.sleep(0.3)
                    else:
                        print("AMCL 노드가 실행되지 않고 있습니다.")
                else:
                    print("ROS2 노드 목록 확인 실패")
                
                if success_count == 0:
                    return {"status": "error", "message": "로봇 스폰 실패: initialpose 토픽 발행 실패"}
            
            print(f"로봇 스폰 성공 ({success_count}/3 성공)")
            
            # HTTP 포즈 업데이트 제거 - pose_publisher_1.py가 MQTT로 포즈를 발행하므로 중복 업데이트 방지
            # 스폰 후 pose_publisher_1.py가 AMCL pose를 받아 MQTT로 자동 발행합니다.
            # print("포즈 업데이트는 pose_publisher_1.py의 MQTT 발행으로 처리됩니다.")
            
            return {"status": "success", "message": "로봇이 성공적으로 스폰되었습니다", "robot_id": robot_id}
            
        except subprocess.TimeoutExpired:
            return {"status": "error", "message": "로봇 스폰 타임아웃"}
        except Exception as e:
            return {"status": "error", "message": f"로봇 스폰 오류: {str(e)}"}

    def handle_navigation(self, data):
        try:
            robot_id = self._resolve_robot_id(data)
            goal_node_name = data.get('goal_node_name')
            if not goal_node_name:
                return {"status": "error", "message": "목표 노드 이름이 필요합니다"}
            
            print(f"네비게이션 시작: {goal_node_name}")
            

            
            nav_cmd = [
                sys.executable, os.path.join(os.path.dirname(__file__), "pose_publisher.py"),
                "navigate", goal_node_name
            ]
            
            env = self._subprocess_env_for_robot(robot_id)
            result = subprocess.run(nav_cmd, capture_output=True, text=True, timeout=10, env=env)
            
            if result.returncode != 0:
                return {"status": "error", "message": f"네비게이션 시작 실패: {result.stderr}"}
            
            print("네비게이션 시작 성공")
            return {"status": "success", "message": "네비게이션이 시작되었습니다", "robot_id": robot_id}
            
        except subprocess.TimeoutExpired:
            return {"status": "error", "message": "네비게이션 시작 타임아웃"}
        except Exception as e:
            return {"status": "error", "message": f"네비게이션 오류: {str(e)}"}

    def handle_stop_navigation(self, data):
        try:
            robot_id = self._resolve_robot_id(data)
            stop_cmd = [
                sys.executable, os.path.join(os.path.dirname(__file__), "pose_publisher.py"),
                "stop"
            ]
            
            env = self._subprocess_env_for_robot(robot_id)
            result = subprocess.run(stop_cmd, capture_output=True, text=True, timeout=5, env=env)
            
            if result.returncode != 0:
                return {"status": "error", "message": f"네비게이션 정지 실패: {result.stderr}"}
            
            print("네비게이션 정지 성공")
            return {"status": "success", "message": "네비게이션이 정지되었습니다", "robot_id": robot_id}
            
        except subprocess.TimeoutExpired:
            return {"status": "error", "message": "네비게이션 정지 타임아웃"}
        except Exception as e:
            return {"status": "error", "message": f"네비게이션 정지 오류: {str(e)}"}

# 전역 변수로 실행 중인 프로세스들을 추적
running_processes = []

# MQTT 클라이언트 전역 변수
mqtt_client = None
mqtt_connected = False
mqtt_reconnect_timer = None
mqtt_is_reconnecting = False

def get_robot_id():
    """로봇 ID 가져오기"""
    try:
        return int(os.environ.get('HERO_ROBOT_ID', '1'))
    except:
        return 1

def on_mqtt_connect(client, userdata, flags, rc):
    """MQTT 연결 콜백"""
    global mqtt_connected, mqtt_is_reconnecting
    if rc == 0:
        mqtt_connected = True
        mqtt_is_reconnecting = False  # 재연결 성공
        robot_id = get_robot_id()
        command_topic = f"hero/robot/{robot_id}/command"
        # pose_publisher_1.py가 이미 MQTT 명령을 처리하므로, launch_all_1.py는 구독만 하고 로그만 남김
        client.subscribe(command_topic, qos=1)
        print(f"[MQTT] 연결 성공, 구독: {command_topic} (pose_publisher_1.py가 명령 처리)")
    else:
        mqtt_connected = False
        print(f"[MQTT] 연결 실패: {rc}")

def on_mqtt_disconnect(client, userdata, rc):
    """MQTT 연결 해제 콜백"""
    global mqtt_connected, mqtt_reconnect_timer, mqtt_is_reconnecting
    
    mqtt_connected = False
    
    # 에러 코드 7 (MQTT_ERR_NO_CONN)은 연결이 끊어진 상태에서 작업을 시도할 때 발생
    # 이 경우 재연결을 시도하되, 이미 재연결 중이면 중복 시도 방지
    if rc == 7:
        print(f"[MQTT] 연결 해제: {rc} (연결 없음), 재연결 시도...")
    else:
        print(f"[MQTT] 연결 해제: {rc}, 재연결 시도...")
    
    # 재연결 중이 아니고, 타이머가 없을 때만 재연결 시도
    if not mqtt_is_reconnecting:
        mqtt_is_reconnecting = True
        # 기존 타이머가 있으면 취소
        if mqtt_reconnect_timer:
            mqtt_reconnect_timer.cancel()
        # 3초 후 재연결 시도
        mqtt_reconnect_timer = threading.Timer(3.0, _reconnect_mqtt)
        mqtt_reconnect_timer.start()

def _reconnect_mqtt():
    """MQTT 재연결 시도"""
    global mqtt_client, mqtt_is_reconnecting, mqtt_reconnect_timer
    
    # 이미 연결되어 있으면 재연결 불필요
    if mqtt_client and mqtt_client.is_connected():
        mqtt_is_reconnecting = False
        return
    
    # 기존 클라이언트 정리
    if mqtt_client:
        try:
            mqtt_client.loop_stop()
            mqtt_client.disconnect()
        except:
            pass
        mqtt_client = None
    
    # 재연결 시도
    try:
        start_mqtt_client()
    except Exception as e:
        print(f"[MQTT] 재연결 실패: {e}, 5초 후 재시도...")
        mqtt_reconnect_timer = threading.Timer(5.0, _reconnect_mqtt)
        mqtt_reconnect_timer.start()

def on_mqtt_message(client, userdata, msg):
    """MQTT 메시지 수신 콜백 (pose_publisher_1.py가 실제 처리하므로 여기서는 로그만 남김)"""
    try:
        topic = msg.topic
        payload = msg.payload.decode('utf-8')
        data = json.loads(payload)
        
        command = data.get('command')
        
        # pose_publisher_1.py가 이미 MQTT 명령을 처리하므로, 여기서는 로그만 남김
        # subprocess 실행은 제거 (타임아웃 문제 해결)
        print(f"[MQTT 명령 수신] 토픽: {topic}, 명령: {command} (pose_publisher_1.py가 처리 중)")
        
    except json.JSONDecodeError as e:
        print(f"[MQTT] JSON 파싱 오류: {e}")
    except Exception as e:
        print(f"[MQTT] 메시지 처리 오류: {e}")

def start_mqtt_client():
    """MQTT 클라이언트 시작"""
    global mqtt_client, mqtt_is_reconnecting
    
    robot_id = get_robot_id()
    
    # 네트워크 설정에서 MQTT 브로커 주소 가져오기
    mqtt_broker_host = os.environ.get('MQTT_BROKER_HOST', '192.168.127.100')
    mqtt_broker_port = int(os.environ.get('MQTT_BROKER_PORT', '1883'))
    
    # network_config.json에서 읽기 시도
    config_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "network_config.json")
    if not os.path.exists(config_path):
        config_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "network_config_1.json")
    
    if os.path.exists(config_path):
        try:
            with open(config_path, 'r') as f:
                config = json.load(f)
                mqtt_broker_host = config.get('mqtt_broker_host', config.get('master_ip', mqtt_broker_host))
                mqtt_broker_port = int(config.get('mqtt_broker_port', mqtt_broker_port))
        except:
            pass
    
    print(f"[MQTT] 클라이언트 시작: 브로커={mqtt_broker_host}:{mqtt_broker_port}, robot_id={robot_id}")
    
    # 기존 클라이언트가 있으면 정리
    if mqtt_client:
        try:
            mqtt_client.loop_stop()
            mqtt_client.disconnect()
        except:
            pass
        mqtt_client = None
    
    try:
        # 고유한 클라이언트 ID 사용 (프로세스 ID 포함하여 중복 방지)
        client_id = f"hero_launch_{robot_id}_{os.getpid()}"
        mqtt_client = mqtt.Client(client_id=client_id, clean_session=True)
        mqtt_client.on_connect = on_mqtt_connect
        mqtt_client.on_disconnect = on_mqtt_disconnect
        mqtt_client.on_message = on_mqtt_message
        
        # 연결 타임아웃 설정
        mqtt_client.connect(mqtt_broker_host, mqtt_broker_port, keepalive=60)
        mqtt_client.loop_start()
        print(f"[MQTT] 연결 시도 중...")
        mqtt_is_reconnecting = False  # 연결 시도 시작
    except Exception as e:
        print(f"[MQTT] 연결 실패: {e}")
        mqtt_is_reconnecting = True
        # 5초 후 재시도 (재연결 루프 방지를 위해 _reconnect_mqtt 사용)
        threading.Timer(5.0, _reconnect_mqtt).start()

def start_ros2_nodes():
    global running_processes
    print("ROS2 노드들을 시작합니다...")
    
    # 로그 디렉토리 생성
    log_dir = os.path.join(os.path.dirname(__file__), "logs")
    os.makedirs(log_dir, exist_ok=True)
    
    nodes_to_start = [
        "navi",  # 새로운 간단한 Nav2 네비게이션
        "pose_publisher"  # 파일명 수정
    ]
    
    for node_name in nodes_to_start:
        try:
            script_path = os.path.join(os.path.dirname(__file__), f"{node_name}.py")
            if os.path.exists(script_path):
                print(f"{node_name} 시작 중...")
                
                # navi.py는 로그 파일로 리다이렉트
                if node_name == "navi":
                    log_file_path = os.path.join(log_dir, f"{node_name}.log")
                    log_file = open(log_file_path, 'w', buffering=1)  # line buffering
                    print(f"  -> 로그 파일: {log_file_path}")
                    # 환경변수 설정 (robot_id 기반) - navi.py가 제대로 작동하도록
                    try:
                        robot_id = int(os.environ.get('HERO_ROBOT_ID', '1'))
                    except Exception:
                        robot_id = 1
                    env = os.environ.copy()
                    env['ROS_DOMAIN_ID'] = str(robot_id)
                    env['HERO_ROBOT_ID'] = str(robot_id)
                    process = subprocess.Popen([sys.executable, script_path], 
                                             stdout=log_file, 
                                             stderr=subprocess.STDOUT,
                                             env=env)
                    running_processes.append(process)
                    print(f"{node_name} 시작됨 (PID: {process.pid}, 로그: {log_file_path}, robot_id={robot_id})")
                # pose_publisher_1는 노드 모드로 실행 (인수 없이)
                elif node_name == "pose_publisher":
                    # 환경변수 설정 (robot_id 기반)
                    try:
                        robot_id = int(os.environ.get('HERO_ROBOT_ID', '1'))
                    except Exception:
                        robot_id = 1
                    env = os.environ.copy()
                    env['ROS_DOMAIN_ID'] = str(robot_id)
                    env['HERO_ROBOT_ID'] = str(robot_id)
                    # MQTT 브로커 설정 (기본값: Master PC)
                    if 'MQTT_BROKER_HOST' not in env:
                        env['MQTT_BROKER_HOST'] = '192.168.127.100'
                    if 'MQTT_BROKER_PORT' not in env:
                        env['MQTT_BROKER_PORT'] = '1883'
                    
                    log_file_path = os.path.join(log_dir, f"{node_name}.log")
                    log_file = open(log_file_path, 'w', buffering=1)
                    process = subprocess.Popen([sys.executable, script_path], 
                                             stdout=log_file, 
                                             stderr=subprocess.STDOUT,
                                             env=env)
                    running_processes.append(process)
                    print(f"{node_name} 시작됨 (PID: {process.pid}, 로그: {log_file_path}, robot_id={robot_id}, MQTT={env.get('MQTT_BROKER_HOST')}:{env.get('MQTT_BROKER_PORT')})")
                else:
                    process = subprocess.Popen([sys.executable, script_path], 
                                             stdout=subprocess.PIPE, 
                                             stderr=subprocess.PIPE)
                    running_processes.append(process)
                    print(f"{node_name} 시작됨 (PID: {process.pid})")
            else:
                print(f"스크립트를 찾을 수 없습니다: {script_path}")
        except Exception as e:
            print(f"{node_name} 시작 실패: {e}")

def spawn_initial_pose_from_config():
    """시작 시 초기 위치를 config에서 읽어 initialpose로 발행한다."""
    try:
        cfg_path = os.path.join(os.path.dirname(__file__), 'spawn_config.json')
        if os.path.exists(cfg_path):
            with open(cfg_path, 'r') as f:
                cfg = json.load(f)
            x = float(cfg.get('x', 0.0))
            y = float(cfg.get('y', 0.0))
            theta = float(cfg.get('theta', 0.0))
        else:
            # 기본값: 0,0,0 (필요 시 spawn_config.json 생성하여 4번 노드 좌표로 설정)
            x = 0.0
            y = 0.0
            theta = 0.0

        print(f"초기 위치 스폰: x={x}, y={y}, theta={theta}")

        # ROS2 토픽으로 직접 발행 (별도 프로세스 없이)
        # 이미 실행 중인 pose_publisher 노드와 충돌하지 않도록 ros2 topic pub 사용
        try:
            robot_id = int(os.environ.get('HERO_ROBOT_ID', '1'))
        except Exception:
            robot_id = 1
        
        env = os.environ.copy()
        env['ROS_DOMAIN_ID'] = str(robot_id)
        env['HERO_ROBOT_ID'] = str(robot_id)
        
        # 쿼터니언 계산 (theta는 z축 회전)
        import math
        qz = math.sin(theta / 2.0)
        qw = math.cos(theta / 2.0)
        
        # initialpose 토픽 메시지 형식
        # geometry_msgs/msg/PoseWithCovarianceStamped
        pose_msg = (
            f"{{"
            f"header: {{stamp: {{sec: 0, nanosec: 0}}, frame_id: 'map'}}, "
            f"pose: {{"
            f"pose: {{"
            f"position: {{x: {x}, y: {y}, z: 0.0}}, "
            f"orientation: {{x: 0.0, y: 0.0, z: {qz}, w: {qw}}}"
            f"}}, "
            f"covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.06]"
            f"}}"
            f"}}"
        )
        
        # 여러 번 발행하여 확실히 전달
        success_count = 0
        for i in range(3):
            try:
                pose_cmd = [
                    'ros2', 'topic', 'pub', '--once',
                    'initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped',
                    pose_msg
                ]
                result = subprocess.run(pose_cmd, capture_output=True, text=True, timeout=5, env=env)
                if result.returncode == 0:
                    success_count += 1
                    print(f"초기 위치 스폰 성공 ({i+1}/3)")
                else:
                    print(f"초기 위치 스폰 시도 {i+1} 실패: {result.stderr[:200]}")
            except subprocess.TimeoutExpired:
                print(f"초기 위치 스폰 시도 {i+1} 타임아웃")
            except Exception as e:
                print(f"초기 위치 스폰 시도 {i+1} 오류: {e}")
            time.sleep(0.5)
        
        if success_count > 0:
            print(f"초기 위치 스폰 완료 ({success_count}/3 성공)")
        else:
            print("초기 위치 스폰 실패 - AMCL이 초기화되지 않을 수 있습니다")
            print("수동으로 스폰하거나 pose_publisher가 MQTT 명령을 받을 때까지 대기하세요")
    except Exception as e:
        print(f"초기 위치 스폰 중 오류: {e}")

def start_api_server():
    print("API 서버는 Master PC에서 실행되므로 로봇 PC에서는 시작하지 않습니다.")
    print("로봇 PC는 Master PC의 API 서버에 연결하여 데이터를 가져옵니다.")
    return None

def cleanup_processes():
    """모든 실행 중인 프로세스들을 정리"""
    global running_processes, mqtt_client
    print("\n=== 프로세스 정리 시작 ===")
    
    # MQTT 연결 종료
    if mqtt_client:
        try:
            mqtt_client.loop_stop()
            mqtt_client.disconnect()
            print("MQTT 연결 종료")
        except:
            pass
    
    # 1. 직접 시작한 프로세스들 종료
    for process in running_processes:
        try:
            if process.poll() is None:  # 프로세스가 아직 실행 중인 경우
                print(f"프로세스 종료 중 (PID: {process.pid})")
                process.terminate()
                try:
                    process.wait(timeout=3)  # 3초 대기
                except subprocess.TimeoutExpired:
                    print(f"프로세스 강제 종료 (PID: {process.pid})")
                    process.kill()
                    process.wait()
        except Exception as e:
            print(f"프로세스 종료 중 오류 (PID: {process.pid}): {e}")
    
    # 2. ROS2 관련 프로세스들 강제 종료 (pkill 사용)
    try:
        print("ROS2 관련 프로세스들 강제 종료 중...")
        
        # curvature_navigation 강제 종료 (우선순위)
        print("curvature_navigation 강제 종료 중...")
        result = subprocess.run(["pkill", "-f", "curvature_navigation"], 
                              capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            print("curvature_navigation 종료 성공")
        else:
            print(f"curvature_navigation 종료 실패: {result.stderr}")
        
        # curvature_path_planner 강제 종료
        print("curvature_path_planner 강제 종료 중...")
        result = subprocess.run(["pkill", "-f", "curvature_path_planner"], 
                              capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            print("curvature_path_planner 종료 성공")
        else:
            print(f"curvature_path_planner 종료 실패: {result.stderr}")
        
        # pose_publisher 강제 종료
        print("pose_publisher 강제 종료 중...")
        result = subprocess.run(["pkill", "-f", "pose_publisher"], 
                              capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            print("pose_publisher 종료 성공")
        else:
            print(f"pose_publisher 종료 실패: {result.stderr}")
        
        # navi 강제 종료
        print("navi 강제 종료 중...")
        result = subprocess.run(["pkill", "-f", "navi.py"], 
                              capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            print("navi 종료 성공")
        else:
            print(f"navi 종료 실패: {result.stderr}")
        
        # 추가로 -9 시그널로 강제 종료 (혹시 모를 경우)
        print("잔여 프로세스 강제 종료 중...")
        subprocess.run(["pkill", "-9", "-f", "curvature_navigation"], timeout=3)
        subprocess.run(["pkill", "-9", "-f", "curvature_path_planner"], timeout=3)
        subprocess.run(["pkill", "-9", "-f", "pose_publisher"], timeout=3)
        subprocess.run(["pkill", "-9", "-f", "navi.py"], timeout=3)
        
    except Exception as e:
        print(f"ROS2 프로세스 정리 중 오류: {e}")
    
    # 3. 프로세스 종료 확인
    try:
        print("프로세스 종료 상태 확인 중...")
        result = subprocess.run(["ps", "aux"], capture_output=True, text=True, timeout=5)
        if "curvature_navigation" in result.stdout:
            print("curvature_navigation이 여전히 실행 중입니다!")
        else:
            print("curvature_navigation 종료 확인됨")
            
        if "curvature_path_planner" in result.stdout:
            print("curvature_path_planner가 여전히 실행 중입니다!")
        else:
            print("curvature_path_planner 종료 확인됨")
            
        if "pose_publisher" in result.stdout:
            print("pose_publisher가 여전히 실행 중입니다!")
        else:
            print("pose_publisher 종료 확인됨")
            
        if "navi.py" in result.stdout:
            print("navi.py가 여전히 실행 중입니다!")
        else:
            print("navi.py 종료 확인됨")
            
    except Exception as e:
        print(f"프로세스 상태 확인 중 오류: {e}")
    
    print("=== 프로세스 정리 완료 ===")

def signal_handler(signum, frame):
    print(f"\n종료 신호를 받았습니다 (시그널: {signum}). 모든 프로세스를 정리합니다...")
    cleanup_processes()
    sys.exit(0)

def main():
    global running_processes, mqtt_client
    
    # 시그널 핸들러 등록
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    
    print("=== HERO 로봇 시스템 시작 ===")
    
    # MQTT 클라이언트 시작 (명령 수신용)
    print("MQTT 클라이언트 시작 중...")
    start_mqtt_client()
    time.sleep(1)  # MQTT 연결 대기
    
    # API 서버 먼저 시작
    api_process = start_api_server()
    
    print("ROS2 노드들을 시작합니다...")
    start_ros2_nodes()

    # 노드 기동 안정화 대기
    time.sleep(3.0)
    
    # 초기 cmd_vel 0 발행 (로봇 정지 상태 보장)
    print("초기 cmd_vel 0 발행 중...")
    try:
        robot_id = int(os.environ.get('HERO_ROBOT_ID', '1'))
    except Exception:
        robot_id = 1
    
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(robot_id)
    env['HERO_ROBOT_ID'] = str(robot_id)
    
    # cmd_vel 0 발행 (여러 번 발행하여 확실히 전달)
    success_count = 0
    for i in range(5):
        try:
            cmd_vel_cmd = [
                'ros2', 'topic', 'pub', '--once',
                'cmd_vel', 'geometry_msgs/msg/Twist',
                '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
            ]
            result = subprocess.run(cmd_vel_cmd, capture_output=True, text=True, timeout=1, env=env)
            if result.returncode == 0:
                success_count += 1
        except subprocess.TimeoutExpired:
            # 타임아웃은 정상 (구독자가 없을 수 있음)
            pass
        except Exception as e:
            # 기타 오류는 무시하고 계속 진행
            pass
        time.sleep(0.2)
    
    if success_count > 0:
        print(f"초기 cmd_vel 0 발행 완료 ({success_count}/5 성공) - 로봇이 정지 상태입니다")
    else:
        print("초기 cmd_vel 0 발행 시도 완료 (curvature_navigation이 직접 발행할 예정)")
    
    # 초기 위치 스폰 (AMCL 준비 시간 고려)
    time.sleep(2.0)
    spawn_initial_pose_from_config()

    # 네트워크 의존성 최소화 (curvature_navigation 파라미터 설정)
    try:
        print("curvature_navigation 파라미터 설정 중...")
        # enable_network를 false로 설정하여 통신 의존성 제거
        result = subprocess.run([
            'ros2','param','set','/curvature_navigation','enable_network','false'
        ], capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            print("enable_network 파라미터가 false로 설정되었습니다 (통신 의존성 제거).")
        else:
            print(f"enable_network 설정 실패: {result.stderr}")
    except Exception as e:
        print(f"enable_network 설정 중 오류: {e}")
    
    # curvature_path_planner 파라미터도 설정
    try:
        print("curvature_path_planner 파라미터 설정 중...")
        result = subprocess.run([
            'ros2','param','set','/curvature_path_planner','auto_detect_current_position','true'
        ], capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            print("curvature_path_planner 파라미터 설정 완료")
        else:
            print(f"curvature_path_planner 파라미터 설정 실패: {result.stderr}")
    except Exception as e:
        print(f"curvature_path_planner 파라미터 설정 중 오류: {e}")
    
    print("HTTP 서버를 시작합니다...")
    server = HTTPServer(('0.0.0.0', 8081), RobotServer)
    
    print("서버가 포트 8081에서 실행 중입니다...")
    print("Master PC에서 명령을 받을 준비가 되었습니다.")
    print("Ctrl+C로 종료하면 모든 프로세스가 함께 종료됩니다.")
    
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n키보드 인터럽트를 받았습니다. 서버를 종료합니다...")
    finally:
        server.server_close()
        print("서버가 종료되었습니다.")
        cleanup_processes()

if __name__ == "__main__":
    main() 