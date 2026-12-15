#!/usr/bin/env python3
"""
=============================================================================
[Step 3 v7 - AMR 소켓 통신 연동]
=============================================================================
"""
import argparse
import cv2
import numpy as np
import pyrealsense2 as rs
import pupil_apriltags
import math
import time
import os
import signal
import socket
import threading
import json
from collections import deque

# =============================================================================
# [1. 사용자 설정 파라미터]
# =============================================================================
TAG_SIZE_MM = 80.0           # 태그 안쪽 검정 정사각형 실측 크기 (mm)
TAG_FAMILY = 'tag36h11'      # 태그 패밀리

# 카메라 해상도 및 FPS 설정 (Jetson Nano 처리 부하를 고려한 최적 해상도)
STREAM_WIDTH = 1280
STREAM_HEIGHT = 720
STREAM_FPS = 30

# =============================================================================
# [1-1. 소켓 통신(TCP Server) 설정]
# =============================================================================
SOCKET_HOST = "0.0.0.0"      # 모든 네트워크 인터페이스에서 수신
SOCKET_PORT = 50000          # AMR 및 로봇과 통신할 TCP 포트 번호

# =============================================================================
# [1-2. 필터 및 정밀 샘플링 설정]
# =============================================================================
FILTER_WINDOW_SIZE = 30      # 실시간 모니터링용 이동평균 창 (30프레임 = 약 1.0초)
FILTER_ENABLED = True        # 실시간 필터 ON/OFF 기본값
GRID_ENABLED = True          # 화면 중심 정밀 격자/십자선 ON/OFF 기본값
LATCH_SAMPLE_COUNT = 30      # 도킹 정지 정밀 샘플링 프레임 수 (30프레임 = 약 1.0초)
TAG_TIMEOUT_SEC = 3.0        # 도킹 트리거 수신 후 태그 미감지 시 타임아웃 제한 시간 (초)
SAMPLING_TIMEOUT_SEC = 5.0   # 샘플링 시작 후 LATCH_SAMPLE_COUNT 를 못 채우면(태그 소실) 에러 처리 (초)# =============================================================================
# [1-2-1. 거치대 기하학적 레버 암(Lever Arm) 실측 파라미터]
# =============================================================================
# 스테이션별 값은 reference_config.json 의 lever_arm 을 쓴다. 아래는 예전 단일 기준점 파일용 기본값.
TAG_TO_PICK_DX = 6.0         # 태그 중심에서 Pick 물건 중심까지 X 상대 거리 (mm, 물건이 왼쪽:+6.0mm)
TAG_TO_PICK_DZ = -98.0       # 태그 중심에서 Pick 물건 중심까지 Z 상대 거리 (mm, 물건이 앞쪽:-98.0mm)

# =============================================================================
# [1-2-2. 현장 실측 16종 기반 각도별 최적 게인 룩업 테이블 (Base 좌표계 2차 정밀 재측정치)]
# =============================================================================
# AMR 차체 중심(피벗) 대비 모서리 카메라 편심 장착에 따른 비대칭 회전 궤적 및
# Base 직교 좌표계 전환에 따른 최적 Gain 반영:
#   -dYaw: -1.5°:0.95, -3.0°:0.75, -4.5°:0.70, -6.0°~-12.0°:0.65~0.60 (단조 감소 및 수렴)
#   +dYaw: +1.5°:0.05, +3.0°~+5.8°:0.20, +7.5°:0.30, +9.0°~+12.0°:0.35~0.38 (점진적 증가 및 수렴)
YAW_GAIN_LOOKUP_TABLE = [
    # (dYaw_deg, optimal_gain)
    (-15.0, 0.61),  # 극단적 음수각 포화값 (-12.0도 실측 유지)
    (-12.0, 0.61),  # 실측 8
    (-10.5, 0.60),  # 실측 7
    (-9.0,  0.60),  # 실측 6
    (-7.4,  0.63),  # 실측 5
    (-6.0,  0.65),  # 실측 4
    (-4.5,  0.70),  # 실측 3
    (-3.0,  0.75),  # 실측 2
    (-1.5,  0.95),  # 실측 1 (-dYaw 소각도)
    (+1.5,  0.05),  # 실측 1 (+dYaw 소각도)
    (+3.0,  0.20),  # 실측 2
    (+4.4,  0.20),  # 실측 3
    (+5.8,  0.20),  # 실측 4
    (+7.5,  0.30),  # 실측 5
    (+9.0,  0.35),  # 실측 6
    (+10.5, 0.35),  # 실측 7
    (+12.0, 0.38),  # 실측 8
    (+15.0, 0.38),  # 극단적 양수각 포화값 (+12.0도 실측 유지)
]

def get_optimal_yaw_gain(dYaw_deg, gain_offset=0.0):
    """AMR이 정차한 dYaw 각도에 따라 실측 정답표를 선형 보간(np.interp)하여 최적 게인 산출.
    gain_offset 은 스테이션별 미세 튜닝값(reference_config.json 의 gain_offset)."""
    table_yaw = [item[0] for item in YAW_GAIN_LOOKUP_TABLE]
    table_gain = [item[1] for item in YAW_GAIN_LOOKUP_TABLE]
    interpolated = float(np.interp(dYaw_deg, table_yaw, table_gain))
    return max(0.0, round(interpolated + float(gain_offset), 3))


# =============================================================================
# [1-3. 기준점(Reference Pose) JSON 파일 영구 저장/로드 설정]
# =============================================================================
REFERENCE_CONFIG_FILENAME = "reference_config.json"
REFERENCE_CONFIG_PATH_OVERRIDE = None   # --reference 인자로 지정 시 사용


def _get_reference_config_path():
    if REFERENCE_CONFIG_PATH_OVERRIDE:
        return REFERENCE_CONFIG_PATH_OVERRIDE
    # install/ 의 심볼릭 링크로 실행돼도 src/ 의 원본 옆 파일을 쓰도록 realpath 사용
    script_dir = os.path.dirname(os.path.realpath(__file__))
    return os.path.join(script_dir, REFERENCE_CONFIG_FILENAME)


def _pose_from_entry(entry):
    return {
        'X': float(entry['X']),
        'Y': float(entry['Y']),
        'Z': float(entry['Z']),
        'roll': float(entry['roll']),
        'pitch': float(entry['pitch']),
        'yaw': float(entry['yaw']),
    }


def load_station_config():
    """reference_config.json 에서 스테이션별 기준점을 읽어 {robot_cmd: station} 으로 돌려준다.

    - schema 2.0 (카메라 담당 AprilTag Studio 출력): tags.<id> 마다 기준점(current),
      lever_arm(dx_pick, dz_pick), gain_offset, robot_cmd(PICK_1/PICK_2) 를 가진다.
    - 예전 단일 기준점 파일(current 만 있음)은 PICK_1 하나로 읽는다.
    """
    config_path = _get_reference_config_path()
    if not os.path.exists(config_path):
        print(f"\n[로드 실패] 기준점 파일이 없습니다: {config_path}")
        return {}
    try:
        with open(config_path, 'r', encoding='utf-8') as f:
            data = json.load(f)
    except Exception as e:
        print(f"\n[로드 실패] 기준점 파일 읽기 오류: {e}")
        return {}

    stations = {}
    tags_map = data.get('tags') if isinstance(data, dict) else None
    if isinstance(tags_map, dict):
        for key, bucket in tags_map.items():
            if not isinstance(bucket, dict):
                continue
            cur = bucket.get('current')
            if not isinstance(cur, dict) or 'X' not in cur:
                continue
            try:
                tag_id = int(cur.get('tag_id', key))
                lever = bucket.get('lever_arm', {}) or {}
                robot_cmd = str(bucket.get('robot_cmd', f"PICK_{tag_id + 1}")).upper()
                stations[robot_cmd] = {
                    'robot_cmd': robot_cmd,
                    'tag_id': tag_id,
                    'name': bucket.get('station_name', f"Station_{tag_id}"),
                    'pose': _pose_from_entry(cur),
                    'dx_pick': float(lever.get('dx_pick', 0.0)),
                    'dz_pick': float(lever.get('dz_pick', 0.0)),
                    'gain_offset': float(bucket.get('gain_offset', 0.0)),
                    'saved_at': cur.get('saved_at', '알 수 없음'),
                }
            except (KeyError, TypeError, ValueError) as e:
                print(f"\n[로드 경고] tags.{key} 형식 오류로 건너뜀: {e}")
    elif isinstance(data, dict):
        cur = data.get('current', data)
        try:
            stations['PICK_1'] = {
                'robot_cmd': 'PICK_1',
                'tag_id': cur.get('tag_id'),
                'name': 'Station_1',
                'pose': _pose_from_entry(cur),
                'dx_pick': TAG_TO_PICK_DX,
                'dz_pick': TAG_TO_PICK_DZ,
                'gain_offset': 0.0,
                'saved_at': cur.get('saved_at', '알 수 없음'),
            }
        except (KeyError, TypeError, ValueError) as e:
            print(f"\n[로드 실패] 기준점 파일 형식 오류: {e}")

    print(f"\n[기준점 파일 로드] {config_path} -> {len(stations)}개 스테이션")
    for cmd in sorted(stations):
        st = stations[cmd]
        p = st['pose']
        print(f" - {cmd}: {st['name']} | Tag ID {st['tag_id']} | 저장 {st['saved_at']} | "
              f"X={p['X']:.1f}, Z={p['Z']:.1f} mm, Yaw={p['yaw']:.2f}° | "
              f"레버암 dx={st['dx_pick']:+.1f}, dz={st['dz_pick']:+.1f} | 게인보정 {st['gain_offset']:+.2f}")
    return stations

# =============================================================================
# [2. 오일러 각 변환 및 각도 정규화]
# =============================================================================
def rotation_matrix_to_euler_angles(R):
    sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    singular = sy < 1e-6
    if not singular:
        rot_x = math.atan2(R[2, 1], R[2, 2])
        rot_y = math.atan2(-R[2, 0], sy)
        rot_z = math.atan2(R[1, 0], R[0, 0])
    else:
        rot_x = math.atan2(-R[1, 2], R[1, 1])
        rot_y = math.atan2(-R[2, 0], sy)
        rot_z = 0.0
    return math.degrees(rot_z), math.degrees(rot_x), math.degrees(rot_y)


def normalize_angle(deg):
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


# =============================================================================
# [2-1. Base 좌표계 참값 오프셋 산출 (Gaze Error + 레버 암 상쇄)]
# =============================================================================
def calculate_true_offset(X0, Z0, X1, Z1, dYaw_deg, dx_pick=TAG_TO_PICK_DX, dz_pick=TAG_TO_PICK_DZ, gain=None):
    if gain is None:
        gain = get_optimal_yaw_gain(dYaw_deg)

    theta = math.radians(dYaw_deg)
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)

    dx_prime = dx_pick * cos_t + dz_pick * sin_t
    dz_prime = -dx_pick * sin_t + dz_pick * cos_t

    X_pick_0 = X0 + dx_pick
    Z_pick_0 = Z0 + dz_pick
    X_pick_1 = X1 + dx_prime
    Z_pick_1 = Z1 + dz_prime

    raw_off_X = X_pick_0 - X_pick_1
    raw_off_Z = Z_pick_0 - Z_pick_1

    gaze_err_X = - (Z_pick_1 * gain) * sin_t
    gaze_err_Z = (Z_pick_1 * gain) * (1.0 - cos_t)

    true_off_X = raw_off_X - gaze_err_X
    true_off_Y = raw_off_Z - gaze_err_Z

    return true_off_X, true_off_Y


# =============================================================================
# [2-2. 로버스트 이동평균 필터]
# =============================================================================
class RobustMovingAverageFilter:
    def __init__(self, window_size=30):
        self.window_size = window_size
        self.buffer = deque(maxlen=window_size)

    def update(self, value):
        self.buffer.append(value)
        n = len(self.buffer)
        if n < 4:
            return sum(self.buffer) / n
        sorted_b = sorted(self.buffer)
        trim = max(1, n // 6)
        valid = sorted_b[trim: n - trim]
        return sum(valid) / len(valid)

    def reset(self):
        self.buffer.clear()


def compute_robust_mean(samples):
    n = len(samples)
    if n == 0:
        return 0.0
    if n < 4:
        return sum(samples) / n
    sorted_s = sorted(samples)
    trim = max(1, n // 6)
    valid = sorted_s[trim: n - trim]
    return sum(valid) / len(valid)


# =============================================================================
# [2-3. 소켓 통신 관리자 (AMR 프로토콜 수신 & 로봇 오프셋 브로드캐스트)]
# =============================================================================
class SocketCommunicationManager:
    """
    AMR 및 FAIRINO 로봇과의 양방향 통신을 처리하는 백그라운드 서버
    - AMR 프로토콜 수신: "DOCK_DONE_FOR_PICKING", "START", "DOCK_DONE"
    - 로봇 오프셋 브로드캐스트: "offset_x,offset_y,offset_yaw\n"
    - 타임아웃/에러 전송: "ERROR_TAG_NOT_FOUND\n"
    """
    def __init__(self, host=SOCKET_HOST, port=SOCKET_PORT):
        self.host = host
        self.port = port
        self.server_sock = None
        self.is_running = False
        self.clients = []
        self.pending_command = None
        self.latest_payload = None
        self.last_status_msg = f"Listening on {port}"
        self.lock = threading.Lock()

    def start(self):
        self.is_running = True
        t = threading.Thread(target=self._run_server, daemon=True)
        t.start()

    def _run_server(self):
        try:
            self.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server_sock.bind((self.host, self.port))
            self.server_sock.listen(5)
            self.last_status_msg = f"Ready (Port {self.port})"
            print(f"[소켓 서버 시작] TCP 포트 {self.port} 에서 대기 중입니다...")

            while self.is_running:
                try:
                    self.server_sock.settimeout(1.0)
                    client_sock, client_addr = self.server_sock.accept()
                    with self.lock:
                        self.clients.append(client_sock)
                        self.last_status_msg = f"Connected: {client_addr[0]}"
                    print(f"\n[소켓 접속] 클라이언트 연결됨: {client_addr}")

                    t = threading.Thread(target=self._handle_client, args=(client_sock, client_addr), daemon=True)
                    t.start()
                except socket.timeout:
                    continue
                except Exception as e:
                    if self.is_running:
                        print(f"[소켓 수신 에러] {e}")
        except Exception as e:
            print(f"[소켓 서버 바인드 실패] {e}")
            self.last_status_msg = f"Error: {e}"

    def _handle_client(self, client_sock, client_addr):
        client_sock.settimeout(0.5)
        while self.is_running:
            try:
                data = client_sock.recv(1024)
                if not data:
                    break
                msg = data.decode('utf-8', errors='ignore').strip()
                if msg:
                    print(f"[소켓 수신] {client_addr[0]}: '{msg}'")
                    upper_msg = msg.upper()
                    with self.lock:
                        # 1. [최우선] AMR 도킹 정밀 측정 트리거 신호 감지
                        if "DOCK_DONE_FOR_PICK" in upper_msg or upper_msg in ["RUN"]:
                            # 로봇에는 아무것도 보내지 않는다. 측정이 끝나면 "PICK_n,x,y,yaw" 한 줄만 보낸다.
                            pick_slot = "PICK_2" if upper_msg.endswith("PICK_2") else "PICK_1"
                            self.pending_command = pick_slot
                            self.last_status_msg = f"Triggered: {msg}"
                            print(f"[트리거 등록 완료] '{msg}' -> {pick_slot}, 1초 정밀 측정 프로세스 가동!")

                        # 2. [최우선] AMR Place 도킹 완료 신호 -> 로봇에게 즉시 중계 전달!
                        elif "DOCK_DONE_FOR_PLACE" in upper_msg:
                            self.last_status_msg = "AMR: DOCK_DONE_FOR_PLACE"
                            self._broadcast_except(client_sock, "DOCK_DONE_FOR_PLACE\n")

                        # 3. 로봇의 완료 보고 신호 -> AMR(유틸리티)에게 즉시 중계 전달!
                        # 로봇 프로그램 버전에 따라 PICK_1_DONE / PICK_2_DONE 으로 올 수 있다.
                        elif any(d in upper_msg for d in ("PICKING_DONE", "PICK_1_DONE", "PICK_2_DONE")):
                            self.last_status_msg = f"Robot: {upper_msg}"
                            self._broadcast_except(client_sock, "PICKING_DONE\n")

                        elif "PLACE_DONE" in upper_msg:
                            self.last_status_msg = "Robot: PLACE_DONE"
                            self._broadcast_except(client_sock, "PLACE_DONE\n")

                        # SUPPLY: 비전 측정 없이 AMR -> 로봇 중계, 완료는 로봇 -> AMR 중계
                        elif upper_msg == "SUPPLY_DONE":
                            self.last_status_msg = "Robot: SUPPLY_DONE"
                            self._broadcast_except(client_sock, "SUPPLY_DONE\n")

                        elif upper_msg == "SUPPLY":
                            self.last_status_msg = "AMR: SUPPLY"
                            self._broadcast_except(client_sock, "SUPPLY\n")

                        # HMI 수동 그리퍼: AMR -> 로봇 중계
                        elif upper_msg in ("GRIPPER_OPEN", "GRIPPER_CLOSE"):
                            self.last_status_msg = f"AMR: {upper_msg}"
                            self._broadcast_except(client_sock, upper_msg + "\n")

                        # 4. 단순 로봇 상태 신호 (정확한 일치 검사로 트리거 오가로채기 방지)
                        elif upper_msg in ["READY", "BUSY", "DONE"]:
                            pass

                        elif any(c in upper_msg for c in ["GET", "REQ", "OFFSET"]):
                            payload = self.latest_payload if self.latest_payload else "0.00,0.00,0.00\n"
                            client_sock.sendall(payload.encode('utf-8'))
            except socket.timeout:
                continue
            except Exception:
                break

        with self.lock:
            if client_sock in self.clients:
                self.clients.remove(client_sock)
        try:
            client_sock.close()
        except Exception:
            pass
        print(f"[소켓 해제] 클라이언트 연결 종료: {client_addr}")

    def _broadcast_except(self, sender_sock, text_message):
        """특정 발신자를 제외한 나머지 연결된 모든 클라이언트에게 메시지 중계"""
        if not text_message.endswith("\n"):
            text_message += "\n"
        dead_clients = []
        for c in self.clients:
            if c != sender_sock:
                try:
                    c.sendall(text_message.encode('utf-8'))
                except Exception:
                    dead_clients.append(c)
        for dc in dead_clients:
            if dc in self.clients:
                self.clients.remove(dc)
        print(f"[소켓 중계] -> 타 클라이언트로 전달: '{text_message.strip()}'")

    def pop_trigger_command(self):
        with self.lock:
            cmd = self.pending_command
            self.pending_command = None
            return cmd

    def broadcast_message(self, text_message):
        """연결된 모든 클라이언트(AMR, 로봇)에 텍스트 메시지 브로드캐스트 전송"""
        if not text_message.endswith("\n"):
            text_message += "\n"
        with self.lock:
            dead_clients = []
            for c in self.clients:
                try:
                    c.sendall(text_message.encode('utf-8'))
                except Exception:
                    dead_clients.append(c)
            for dc in dead_clients:
                if dc in self.clients:
                    self.clients.remove(dc)
        print(f"[소켓 송신] 전체 클라이언트로 메시지 브로드캐스트: '{text_message.strip()}'")

    def broadcast_offset(self, off_x, off_y, off_yaw, pick_slot="PICK_1"):
        # 로봇에는 개소와 오프셋을 한 줄("PICK_n,x,y,yaw")로만 보낸다. 줄을 나누면 로봇이 두 번 동작한다.
        payload = f"{off_x:.2f},{off_y:.2f},{off_yaw:.2f}\n"
        with self.lock:
            self.latest_payload = payload
        self.broadcast_message(f"{pick_slot},{payload}")

    def close(self):
        self.is_running = False
        with self.lock:
            for c in self.clients:
                try:
                    c.close()
                except Exception:
                    pass
            self.clients.clear()
        if self.server_sock:
            try:
                self.server_sock.close()
            except Exception:
                pass


# =============================================================================
# [2-4. 터치스크린 On-Screen 터치 버튼 관리자]
# =============================================================================
class TouchButton:
    def __init__(self, x, y, w, h, label, bg_color, text_color=(255, 255, 255)):
        self.rect = (x, y, w, h)
        self.label = label
        self.bg_color = bg_color
        self.text_color = text_color
        self.is_pressed = False

    def is_inside(self, px, py):
        x, y, w, h = self.rect
        return (x <= px <= x + w) and (y <= py <= y + h)

    def draw(self, img):
        x, y, w, h = self.rect
        color = (min(255, self.bg_color[0] + 40), min(255, self.bg_color[1] + 40), min(255, self.bg_color[2] + 40)) if self.is_pressed else self.bg_color
        cv2.rectangle(img, (x, y), (x + w, y + h), color, -1)
        cv2.rectangle(img, (x, y), (x + w, y + h), (220, 220, 220), 2)
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.55
        thickness = 2
        (tw, th), _ = cv2.getTextSize(self.label, font, font_scale, thickness)
        tx = x + (w - tw) // 2
        ty = y + (h + th) // 2
        cv2.putText(img, self.label, (tx, ty), font, font_scale, self.text_color, thickness, cv2.LINE_AA)


# 전역 터치 이벤트 플래그
g_touch_action = None

def on_mouse_event(event, x, y, flags, param):
    global g_touch_action
    buttons = param.get('buttons', [])
    if event == cv2.EVENT_LBUTTONDOWN:
        for btn in buttons:
            if btn.is_inside(x, y):
                btn.is_pressed = True
                g_touch_action = btn.label
    elif event == cv2.EVENT_LBUTTONUP:
        for btn in buttons:
            btn.is_pressed = False


# =============================================================================
# [3. 메인 프로그램 루프]
# =============================================================================
def main():
    global g_touch_action, REFERENCE_CONFIG_PATH_OVERRIDE

    parser = argparse.ArgumentParser(description="AprilTag 3D Guidance v7 (AMR vision hub)")
    parser.add_argument("--gui", action="store_true",
                        help="OpenCV 창(HUD/MEASURE 버튼) 표시. 기본은 화면 없이(headless) 동작")
    parser.add_argument("--reference", default=None,
                        help="reference_config.json 경로 (기본: 스크립트 원본 폴더)")
    # ros2 launch 의 Node 로 실행되면 --ros-args 가 붙으므로 모르는 인자는 무시
    args, _ = parser.parse_known_args()
    gui = args.gui
    if args.reference:
        REFERENCE_CONFIG_PATH_OVERRIDE = os.path.abspath(args.reference)

    print("\n" + "=" * 70)
    print(" [Step 3 v7 - AMR 현장 배포 및 Jetson Nano 터치스크린 버전]")
    print(" - Base 좌표계 전용 16종 실측 룩업 게인 탑재")
    print(" - AMR 도킹 신호(DOCK_DONE_FOR_PICKING) 자동 수신 & 3초 타임아웃 인터록")
    print(" - 터치스크린 버튼: [TEACH] [MEASURE] [CLEAR]")
    print("=" * 70 + "\n")

    # 소켓 서버 기동
    sock_mgr = SocketCommunicationManager()
    sock_mgr.start()

    # 스테이션별 기준점(reference_config.json) 부팅 시 자동 로드
    stations = load_station_config()
    system_ready = bool(stations)
    station_tag_ids = {st['tag_id'] for st in stations.values() if st['tag_id'] is not None}

    # RealSense 스트림 초기화
    # 태그 포즈는 컬러 영상 + 내부 파라미터로만 계산하므로 depth 스트림은 쓰지 않는다.
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, STREAM_WIDTH, STREAM_HEIGHT, rs.format.bgr8, STREAM_FPS)

    try:
        pipeline_profile = pipeline.start(config)
        print("  [성공] Intel RealSense D435i 카메라 스트림 정상 시작!")
    except Exception as e:
        print(f"  [오류] 카메라 연결 실패: {e}")
        try:
            usb = rs.context().devices[0].get_info(rs.camera_info.usb_type_descriptor)
            if usb.startswith("2"):
                print(f"  [오류] 카메라가 USB{usb} 로 연결됨 -> {STREAM_WIDTH}x{STREAM_HEIGHT} 불가. "
                      "USB3 포트에 커넥터를 끝까지 다시 꽂으세요.")
        except Exception:
            pass
        sock_mgr.close()
        # launch 의 respawn 이 재시작하도록 비정상 종료 코드로 끝낸다.
        raise SystemExit(1)

    # 카메라 내부 파라미터 추출
    color_stream = pipeline_profile.get_stream(rs.stream.color).as_video_stream_profile()
    intrinsics = color_stream.get_intrinsics()
    camera_matrix = np.array([
        [intrinsics.fx, 0, intrinsics.ppx],
        [0, intrinsics.fy, intrinsics.ppy],
        [0, 0, 1]
    ], dtype=np.float64)
    dist_coeffs = np.array(intrinsics.coeffs, dtype=np.float64)
    tag_size_m = TAG_SIZE_MM / 1000.0

    # AprilTag 감지기 초기화
    detector = pupil_apriltags.Detector(
        families=TAG_FAMILY,
        nthreads=4,
        quad_decimate=1.0,
        quad_sigma=0.8,              # 카메라 담당 기준점 티칭 설정과 동일하게 유지
        refine_edges=1,
        decode_sharpening=0.25,
        debug=0
    )

    # 수동 테스트용 단일 터치 버튼 생성 (우측 상단 MEASURE 1개만 배치하여 기준점 오염 원천 차단)
    btn_w, btn_h = 150, 46
    btn_measure = TouchButton(STREAM_WIDTH - btn_w - 20, 15, btn_w, btn_h, "MEASURE", (30, 150, 60))
    touch_buttons = [btn_measure]

    window_name = "AprilTag 3D Guidance System v7 (AMR Jetson)"
    if gui:
        cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(window_name, on_mouse_event, {'buttons': touch_buttons})
    else:
        print("  [headless] 화면 없이 동작합니다. 종료: Ctrl+C")

    # 상태 관리 변수
    is_waiting_for_tag = False
    trigger_start_time = 0.0
    is_sampling = False
    sampling_start_time = 0.0
    sample_buffer = {'X': [], 'Y': [], 'Z': [], 'yaw': []}
    latched_offset = None
    active_pick_slot = "PICK_1"
    active_station = None
    last_error_msg = ""
    error_display_until = 0.0

    filter_X = RobustMovingAverageFilter(FILTER_WINDOW_SIZE)
    filter_Y = RobustMovingAverageFilter(FILTER_WINDOW_SIZE)
    filter_Z = RobustMovingAverageFilter(FILTER_WINDOW_SIZE)
    filter_Yaw = RobustMovingAverageFilter(FILTER_WINDOW_SIZE)

    fps_count = 0
    fps_start_time = time.time()
    fps = 0.0

    try:
        while True:
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue

            fps_count += 1
            if time.time() - fps_start_time >= 1.0:
                fps = fps_count / (time.time() - fps_start_time)
                fps_count = 0
                fps_start_time = time.time()

            color_img = np.asanyarray(color_frame.get_data())
            display_img = color_img.copy()

            # 풀해상도 검출은 CPU 4코어를 점유해 HMI/주행 노드를 굶기므로, headless 에서는
            # 도킹 트리거 후 탐색/샘플링 구간에만 검출한다.
            if gui or is_waiting_for_tag or is_sampling:
                gray_img = cv2.cvtColor(color_img, cv2.COLOR_BGR2GRAY)
                camera_params = [intrinsics.fx, intrinsics.fy, intrinsics.ppx, intrinsics.ppy]
                detections = detector.detect(gray_img, estimate_tag_pose=True, camera_params=camera_params, tag_size=tag_size_m)
            else:
                detections = []

            # 측정 중에는 AMR 이 요청한 스테이션의 태그만, 대기 중(GUI)에는 등록된 태그만 사용
            # (다른 스테이션 태그가 보여도 엉뚱한 기준점으로 오측정하지 않도록)
            if active_station is not None and active_station['tag_id'] is not None:
                detections = [d for d in detections if d.tag_id == active_station['tag_id']]
            elif station_tag_ids:
                detections = [d for d in detections if d.tag_id in station_tag_ids]

            current_detected_pose = None
            if len(detections) > 0:
                primary_det = detections[0]
                tag_id = primary_det.tag_id
                corners = primary_det.corners.astype(int)
                center = (int(primary_det.center[0]), int(primary_det.center[1]))

                if gui:
                    for i in range(4):
                        cv2.line(display_img, tuple(corners[i]), tuple(corners[(i + 1) % 4]), (0, 255, 0), 2)
                    cv2.circle(display_img, center, 5, (0, 255, 255), -1)

                tvec = primary_det.pose_t
                X_mm = float(tvec[0][0] * 1000.0)
                Y_mm = float(tvec[1][0] * 1000.0)
                Z_mm = float(tvec[2][0] * 1000.0)
                R = primary_det.pose_R
                roll, pitch, yaw = rotation_matrix_to_euler_angles(R)

                current_detected_pose = {
                    'id': tag_id,
                    'X': X_mm,
                    'Y': Y_mm,
                    'Z': Z_mm,
                    'yaw': yaw
                }

                if gui:
                    rvec, _ = cv2.Rodrigues(R)
                    cv2.drawFrameAxes(display_img, camera_matrix, dist_coeffs, rvec, tvec, tag_size_m * 0.7)

            # =================================================================
            # [3-1. AMR 소켓 트리거 수신 및 3초 타임아웃 인터록]
            # =================================================================
            cmd = sock_mgr.pop_trigger_command()
            if cmd in ("PICK_1", "PICK_2") or g_touch_action == "MEASURE":
                g_touch_action = None
                active_pick_slot = cmd or "PICK_1"
                active_station = stations.get(active_pick_slot)
                if active_station is not None:
                    is_waiting_for_tag = True
                    is_sampling = False
                    trigger_start_time = time.time()
                    print(f"\n[트리거 수신] {active_pick_slot} ({active_station['name']}, "
                          f"Tag ID {active_station['tag_id']}) 3초 이내 AprilTag 탐색 시작...")
                else:
                    is_waiting_for_tag = False
                    is_sampling = False
                    last_error_msg = f"ERROR: NO REFERENCE FOR {active_pick_slot}"
                    error_display_until = time.time() + 4.0
                    print(f" -> [★ 기준점 없음] {active_pick_slot} 스테이션이 reference_config.json 에 없습니다 "
                          f"(등록: {sorted(stations)}). 'ERROR_NO_REFERENCE' 전송")
                    sock_mgr.broadcast_message("ERROR_NO_REFERENCE\n")

            # 3초 탐색 중 로직
            if is_waiting_for_tag:
                elapsed = time.time() - trigger_start_time
                if current_detected_pose is not None:
                    # 태그 발견! 즉시 정밀 1초 샘플링으로 전이
                    is_waiting_for_tag = False
                    is_sampling = True
                    sampling_start_time = time.time()
                    sample_buffer = {'X': [], 'Y': [], 'Z': [], 'yaw': []}
                    print(" -> [태그 감지 성공] 1초(30프레임) 정밀 샘플링 시작!")
                elif elapsed > TAG_TIMEOUT_SEC:
                    # 3초 타임아웃 초과: 태그 미감지 인터록 발동!
                    is_waiting_for_tag = False
                    last_error_msg = "TIMEOUT: ERROR_TAG_NOT_FOUND"
                    error_display_until = time.time() + 5.0
                    print(" -> [★ 타임아웃 경고] 3초간 태그를 찾지 못했습니다! 'ERROR_TAG_NOT_FOUND' 전송")
                    sock_mgr.broadcast_message("ERROR_TAG_NOT_FOUND\n")

            # 샘플링 중 태그를 놓쳐 프레임을 못 채우면 AMR 이 무한 대기하지 않도록 에러 전송
            if is_sampling and time.time() - sampling_start_time > SAMPLING_TIMEOUT_SEC:
                is_sampling = False
                last_error_msg = "TIMEOUT: TAG LOST DURING SAMPLING"
                error_display_until = time.time() + 5.0
                print(f" -> [★ 샘플링 타임아웃] {SAMPLING_TIMEOUT_SEC:.0f}초 내 "
                      f"{LATCH_SAMPLE_COUNT}프레임을 채우지 못했습니다 "
                      f"({len(sample_buffer['X'])}개). 'ERROR_TAG_NOT_FOUND' 전송")
                sock_mgr.broadcast_message("ERROR_TAG_NOT_FOUND\n")

            # =================================================================
            # [3-2. 1초 정밀 샘플링 및 Base 좌표계 오프셋 계산 & 로봇 전송]
            # =================================================================
            if is_sampling and current_detected_pose is not None and active_station is not None:
                sample_buffer['X'].append(current_detected_pose['X'])
                sample_buffer['Y'].append(current_detected_pose['Y'])
                sample_buffer['Z'].append(current_detected_pose['Z'])
                sample_buffer['yaw'].append(current_detected_pose['yaw'])

                collected_cnt = len(sample_buffer['X'])
                # 프로그레스 바 표시
                bar_w = 400
                bar_x = (STREAM_WIDTH - bar_w) // 2
                bar_y = STREAM_HEIGHT // 2 + 100
                progress = collected_cnt / float(LATCH_SAMPLE_COUNT)
                cv2.rectangle(display_img, (bar_x - 10, bar_y - 30), (bar_x + bar_w + 10, bar_y + 40), (0, 0, 0), -1)
                cv2.rectangle(display_img, (bar_x, bar_y), (bar_x + int(bar_w * progress), bar_y + 20), (0, 255, 0), -1)
                cv2.rectangle(display_img, (bar_x, bar_y), (bar_x + bar_w, bar_y + 20), (255, 255, 255), 2)
                p_text = f"MEASURING ACCURATE OFFSET... [{collected_cnt}/{LATCH_SAMPLE_COUNT}]"
                cv2.putText(display_img, p_text, (bar_x, bar_y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2, cv2.LINE_AA)

                if collected_cnt >= LATCH_SAMPLE_COUNT:
                    is_sampling = False
                    m_X = compute_robust_mean(sample_buffer['X'])
                    m_Z = compute_robust_mean(sample_buffer['Z'])
                    m_yaw = compute_robust_mean(sample_buffer['yaw'])

                    ref = active_station['pose']
                    X0 = ref['X']
                    Z0 = ref['Z']
                    dYaw_final = normalize_angle(m_yaw - ref['yaw'])

                    # 스테이션별 레버암/게인 보정으로 Base 좌표계 오프셋 계산
                    active_gain = get_optimal_yaw_gain(dYaw_final, active_station['gain_offset'])
                    rot_dX_final, rot_dZ_final = calculate_true_offset(
                        X0, Z0, m_X, m_Z, dYaw_final,
                        dx_pick=active_station['dx_pick'], dz_pick=active_station['dz_pick'],
                        gain=active_gain)

                    latched_offset = {
                        'Rot_dX': rot_dX_final,
                        'Rot_dZ': rot_dZ_final,
                        'dYaw': dYaw_final,
                        'applied_gain': active_gain,
                        'time_str': time.strftime('%H:%M:%S')
                    }

                    print("\n" + "=" * 65)
                    print(f" [★ 오프셋 산출 완료 및 로봇/AMR 소켓 전송 (Base 좌표계 v7)] "
                          f"{active_pick_slot} / {active_station['name']}")
                    print(f"  - 정차 각도: {dYaw_final:+6.2f}° | 적용 게인: {active_gain:.2f}")
                    print(f"  - 카메라 X (좌우) -> 로봇 Base Y : {rot_dX_final:+7.2f} mm")
                    print(f"  - 카메라 Z (전후) -> 로봇 Base X : {rot_dZ_final:+7.2f} mm")
                    print(f"  - 카메라 Yaw     -> 로봇 Base Rz: {dYaw_final:+6.2f}°")
                    print("=" * 65)

                    # 로봇으로 오프셋 브로드캐스트 전송!
                    sock_mgr.broadcast_offset(latched_offset['Rot_dX'], latched_offset['Rot_dZ'],
                                              latched_offset['dYaw'], active_pick_slot)
                    # 주의: 로봇 루아 스크립트가 "MEASURE_DONE"을 수신하면 0,0,0 오프셋으로 파싱하여 2차 오동작을 일으키므로
                    # 로봇 스크립트에서 비-숫자 필터링이 되기 전까지는 중복 전송 방지를 위해 비활성화합니다.
                    # sock_mgr.broadcast_message("MEASURE_DONE\n")

            if not gui:
                continue

            # =================================================================
            # [3-4. 터치스크린 UI & HUD 렌더링]
            # =================================================================
            # 1) 상단 터치 버튼 그리기 (MEASURE 단일 버튼)
            for btn in touch_buttons:
                btn.draw(display_img)

            # 2) 좌측 상단 상태 정보 HUD
            overlay = display_img.copy()
            cv2.rectangle(overlay, (12, 12), (480, 210), (20, 20, 20), -1)
            cv2.addWeighted(overlay, 0.75, display_img, 0.25, 0, display_img)
            cv2.rectangle(display_img, (12, 12), (480, 210), (70, 70, 70), 1)

            cv2.putText(display_img, "AprilTag 3D Guidance System v7 (AMR Deployment)", (22, 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 2, cv2.LINE_AA)

            # 시스템 무인 대기 상태 표시 (Read-Only Mode)
            if system_ready:
                status_color = (0, 255, 0)
                status_text = "STATUS: SYSTEM READY (WAITING FOR AMR)"
            else:
                status_color = (0, 0, 255)
                status_text = "STATUS: ERROR (NO reference_config.json)"
            cv2.putText(display_img, status_text, (22, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.48, status_color, 2, cv2.LINE_AA)

            # 소켓 연결 상태
            sock_info = f"Socket: {sock_mgr.last_status_msg} ({len(sock_mgr.clients)} clients)"
            cv2.putText(display_img, sock_info, (22, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 180), 1, cv2.LINE_AA)

            # 실시간/기준점 정보
            if stations:
                ref_txt = "Stations: " + ", ".join(
                    f"{cmd}(ID {st['tag_id']})" for cmd, st in sorted(stations.items()))
                cv2.putText(display_img, ref_txt, (22, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 200, 200), 1, cv2.LINE_AA)

            if latched_offset is not None:
                off_txt = f"LATCHED: dX={latched_offset['Rot_dX']:+.1f}, dZ={latched_offset['Rot_dZ']:+.1f}, dYaw={latched_offset['dYaw']:+.2f}°"
                cv2.putText(display_img, off_txt, (22, 135), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 255, 255), 2, cv2.LINE_AA)

            # 에러 메시지 팝업 바
            if time.time() < error_display_until:
                cv2.rectangle(display_img, (0, STREAM_HEIGHT - 60), (STREAM_WIDTH, STREAM_HEIGHT), (0, 0, 180), -1)
                cv2.putText(display_img, last_error_msg, (STREAM_WIDTH // 2 - 280, STREAM_HEIGHT - 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2, cv2.LINE_AA)

            # 화면 출력
            cv2.imshow(window_name, display_img)

            # 키보드 입력 지원 (Enter: 수동 측정, q/ESC: 종료)
            # 기준점 보호를 위해 Space(티칭) 및 c(초기화) 키는 안전하게 비활성화됨
            key = cv2.waitKey(1) & 0xFF
            if key in [ord('q'), 27]:  # q 또는 ESC
                break
            elif key in [13, 10]:  # Enter: 수동 측정
                g_touch_action = "MEASURE"

    except KeyboardInterrupt:
        pass
    finally:
        pipeline.stop()
        sock_mgr.close()
        if gui:
            cv2.destroyAllWindows()
        print("\n[프로그램 종료] 리얼센스 카메라 및 소켓 서버가 안전하게 종료되었습니다.")


def _raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


if __name__ == '__main__':
    # ros2 launch 종료(SIGTERM) 시에도 카메라/소켓을 정리하도록 Ctrl+C 와 같은 경로로 처리
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    main()
