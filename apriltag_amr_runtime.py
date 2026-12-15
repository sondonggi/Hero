"""
=============================================================================
[HERO AMR Ultra-Light Production Runtime - Exported by AprilTag Studio v4]
Generated At  : 2026-12-11 16:13:33
Stations      : ID:0(Station_1/PICK_1), ID:1(Station_2/PICK_2)
Payload Mode  : Numeric 3-Field Only (e.g. off_x,off_y,off_yaw)
Detect Mode   : On-Demand Trigger-Only (Ultra-Low Idle CPU)
Display Mode  : Lightweight Monitor Window (--headless supported)
=============================================================================
- 초경량 Read-Only AMR 런타임 (PySide6 의존성 없음, Depth 스트림 미사용)
- CLI 옵션:
    python apriltag_amr_runtime.py             (기본 설정으로 실행)
    python apriltag_amr_runtime.py --headless  (강제 창 없음 백그라운드 실행)
    python apriltag_amr_runtime.py --gui       (강제 모니터 창 표시 실행)
=============================================================================
"""

import sys
import os
import math
import time
import json
import socket
import threading
import cv2
import numpy as np
import pyrealsense2 as rs
import pupil_apriltags

TAG_SIZE_MM = 80.0
TAG_FAMILY = "tag36h11"
STREAM_WIDTH = 1280
STREAM_HEIGHT = 720
STREAM_FPS = 30

SOCKET_HOST = "0.0.0.0"
SOCKET_PORT = 50000
LATCH_SAMPLE_COUNT = 30
TAG_TIMEOUT_SEC = 3.0
INCLUDE_CMD_PREFIX = False
ON_DEMAND_DETECT = True
DEFAULT_HEADLESS = False
REFERENCE_CONFIG_FILENAME = "reference_config.json"

YAW_GAIN_LOOKUP_TABLE = [
    (-15.0, 0.61), (-12.0, 0.61), (-10.5, 0.60), (-9.0, 0.60),
    (-7.4,  0.63), (-6.0,  0.65), (-4.5,  0.70), (-3.0, 0.75),
    (-1.5,  0.95), (+1.5,  0.05), (+3.0,  0.20), (+4.4, 0.20),
    (+5.8,  0.20), (+7.5,  0.30), (+9.0,  0.35), (+10.5, 0.35),
    (+12.0, 0.38), (+15.0, 0.38),
]


def get_optimal_yaw_gain(dYaw_deg, gain_offset=0.0):
    table_yaw = [item[0] for item in YAW_GAIN_LOOKUP_TABLE]
    table_gain = [item[1] for item in YAW_GAIN_LOOKUP_TABLE]
    interpolated = float(np.interp(dYaw_deg, table_yaw, table_gain))
    return max(0.0, round(interpolated + float(gain_offset), 3))


def rotation_matrix_to_euler_angles(R):
    sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    if sy >= 1e-6:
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


def calculate_true_offset(X0, Z0, X1, Z1, dYaw_deg, dx_pick=0.0, dz_pick=0.0, gain=None, gain_offset=0.0):
    if gain is None:
        gain = get_optimal_yaw_gain(dYaw_deg, gain_offset=gain_offset)
    theta = math.radians(dYaw_deg)
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)
    dx_prime = dx_pick * cos_t + dz_pick * sin_t
    dz_prime = -dx_pick * sin_t + dz_pick * cos_t
    X_pick_0, Z_pick_0 = X0 + dx_pick, Z0 + dz_pick
    X_pick_1, Z_pick_1 = X1 + dx_prime, Z1 + dz_prime
    raw_off_X = X_pick_0 - X_pick_1
    raw_off_Z = Z_pick_0 - Z_pick_1
    gaze_err_X = -(Z_pick_1 * gain) * sin_t
    gaze_err_Z = (Z_pick_1 * gain) * (1.0 - cos_t)
    return raw_off_X - gaze_err_X, raw_off_Z - gaze_err_Z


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


def load_station_config():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    config_path = os.path.join(script_dir, REFERENCE_CONFIG_FILENAME)
    if not os.path.exists(config_path):
        print(f"[ERROR] 설정 파일을 찾을 수 없습니다: {config_path}")
        return {}
    with open(config_path, "r", encoding="utf-8") as f:
        data = json.load(f)
    stations = {}
    tags_map = data.get("tags", {}) if isinstance(data, dict) else {}
    for k, bucket in tags_map.items():
        if not isinstance(bucket, dict):
            continue
        cur = bucket.get("current")
        if not isinstance(cur, dict) or "X" not in cur:
            continue
        tid = int(cur.get("tag_id", k))
        la = bucket.get("lever_arm", {})
        stations[tid] = {
            "tag_id": tid,
            "station_name": bucket.get("station_name", f"Station_{tid}"),
            "robot_cmd": bucket.get("robot_cmd", f"PICK_{tid + 1}"),
            "pose": {
                "X": float(cur["X"]), "Y": float(cur["Y"]), "Z": float(cur["Z"]),
                "roll": float(cur["roll"]), "pitch": float(cur["pitch"]), "yaw": float(cur["yaw"]),
            },
            "dx_pick": float(la.get("dx_pick", 0.0)),
            "dz_pick": float(la.get("dz_pick", 0.0)),
            "gain_offset": float(bucket.get("gain_offset", 0.0)),
        }
    print(f"[LOAD OK] {len(stations)}개 스테이션 로드됨: {sorted(stations.keys())}")
    for tid in sorted(stations.keys()):
        st = stations[tid]
        print(f" - ID[{tid}] {st['station_name']} ({st['robot_cmd']}): Z={st['pose']['Z']:.1f}mm, LA(dx={st['dx_pick']:+.1f}, dz={st['dz_pick']:+.1f}), Bias={st['gain_offset']:+.2f}")
    return stations


class SocketCommunicationManager:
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
        threading.Thread(target=self._run_server, daemon=True).start()

    def _run_server(self):
        try:
            self.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            if os.name != "nt":
                self.server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server_sock.bind((self.host, self.port))
            self.server_sock.listen(5)
            self.last_status_msg = f"Ready (Port {self.port})"
            print(f"[SOCKET] TCP {self.host}:{self.port} 대기 중...")
            while self.is_running:
                try:
                    self.server_sock.settimeout(1.0)
                    c_sock, c_addr = self.server_sock.accept()
                    with self.lock:
                        self.clients.append(c_sock)
                        self.last_status_msg = f"Connected: {c_addr[0]}"
                    print(f"[SOCKET] 접속됨: {c_addr[0]}:{c_addr[1]}")
                    threading.Thread(target=self._handle_client, args=(c_sock, c_addr), daemon=True).start()
                except socket.timeout:
                    continue
                except OSError:
                    break
        except Exception as e:
            self.last_status_msg = f"Error: {e}"
            print(f"[SOCKET ERROR] {e}")

    def _handle_client(self, client_sock, client_addr):
        client_sock.settimeout(0.5)
        while self.is_running:
            try:
                data = client_sock.recv(1024)
                if not data:
                    break
                raw_msg = data.decode("utf-8", errors="ignore")
                for msg in raw_msg.splitlines():
                    msg = msg.strip()
                    if not msg:
                        continue
                    upper = msg.upper()
                    print(f"[RX {client_addr[0]}] {msg}")
                    with self.lock:
                        if "DOCK_DONE_FOR_PICK" in upper or upper == "RUN":
                            self.pending_command = "DOCK_DONE_FOR_PICK"
                            self.last_status_msg = f"Triggered: {msg}"
                        elif any(k in upper for k in ["DOCK_DONE_FOR_PLACE", "DOCK_DONE_FOR_SUPPLY", "GRIPPER_OPEN", "GRIPPER_CLOSE"]):
                            self._broadcast_except(client_sock, msg + "\n")
                        elif any(k in upper for k in ["PICKING_DONE", "PICK_1_DONE", "PICK_2_DONE", "PLACE_DONE", "SUPPLY_DONE", "GRIPPER_OPEN_DONE", "GRIPPER_CLOSE_DONE"]):
                            self._broadcast_except(client_sock, msg + "\n")
                        elif upper in ["READY", "BUSY", "DONE"]:
                            pass
                        elif any(c in upper for c in ["GET", "REQ", "OFFSET"]):
                            payload = self.latest_payload or "0.00,0.00,0.00\n"
                            client_sock.sendall(payload.encode("utf-8"))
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
        print(f"[SOCKET] 연결 해제: {client_addr[0]}")

    def _broadcast_except(self, sender_sock, text_message):
        if not text_message.endswith("\n"):
            text_message += "\n"
        dead = []
        for c in self.clients:
            if c != sender_sock:
                try:
                    c.sendall(text_message.encode("utf-8"))
                except Exception:
                    dead.append(c)
        for dc in dead:
            if dc in self.clients:
                self.clients.remove(dc)

    def pop_trigger_command(self):
        with self.lock:
            cmd = self.pending_command
            self.pending_command = None
            return cmd

    def broadcast_message(self, text_message):
        if not text_message.endswith("\n"):
            text_message += "\n"
        with self.lock:
            dead = []
            for c in self.clients:
                try:
                    c.sendall(text_message.encode("utf-8"))
                except Exception:
                    dead.append(c)
            for dc in dead:
                if dc in self.clients:
                    self.clients.remove(dc)
        print(f"[TX ALL] {text_message.strip()}")

    def broadcast_offset(self, off_x, off_y, off_yaw, robot_cmd=None):
        if INCLUDE_CMD_PREFIX and robot_cmd:
            payload = f"{robot_cmd},{off_x:.2f},{off_y:.2f},{off_yaw:.2f}\n"
        else:
            payload = f"{off_x:.2f},{off_y:.2f},{off_yaw:.2f}\n"
        with self.lock:
            self.latest_payload = payload
        self.broadcast_message(payload)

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


def has_realsense_device():
    try:
        return len(rs.context().query_devices()) > 0
    except Exception:
        return False


def main():
    headless = DEFAULT_HEADLESS
    if "--headless" in sys.argv:
        headless = True
    elif "--gui" in sys.argv:
        headless = False

    stations = load_station_config()
    sock_mgr = SocketCommunicationManager()
    sock_mgr.start()

    detector = pupil_apriltags.Detector(
        families=TAG_FAMILY, nthreads=4, quad_decimate=1.0,
        quad_sigma=0.8, refine_edges=1, decode_sharpening=0.25, debug=0
    )
    tag_size_m = TAG_SIZE_MM / 1000.0
    win = "HERO AMR AprilTag Runtime (Ultra-Light)"
    if not headless:
        cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)

    last_sent = ""
    running = True
    print(f"[RUNTIME] 시작됨 | Headless={headless} | OnDemand={ON_DEMAND_DETECT} | Prefix={INCLUDE_CMD_PREFIX}")

    try:
        while running:
            if not has_realsense_device():
                print("[CAMERA] RealSense 미감지 — 2초 후 재시도...")
                time.sleep(2.0)
                continue

            pipeline = rs.pipeline()
            config = rs.config()
            config.enable_stream(rs.stream.color, STREAM_WIDTH, STREAM_HEIGHT, rs.format.bgr8, STREAM_FPS)
            try:
                profile = pipeline.start(config)
            except Exception as e:
                print(f"[CAMERA] 시작 실패 ({e}) — 2초 후 재시도...")
                time.sleep(2.0)
                continue

            intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
            cam_params = [intr.fx, intr.fy, intr.ppx, intr.ppy]
            cam_mat = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]], dtype=np.float64)
            dist_coeffs = np.array(intr.coeffs, dtype=np.float64)
            print("[CAMERA] RealSense Color 스트림 연결 완료 (Depth OFF)")

            is_waiting = False
            trigger_time = 0.0
            is_sampling = False
            sampling_tid = None
            buf = {"X": [], "Z": [], "yaw": []}
            timeouts = 0

            try:
                while running:
                    try:
                        frames = pipeline.wait_for_frames(timeout_ms=1000)
                        timeouts = 0
                    except Exception:
                        timeouts += 1
                        if not has_realsense_device() or timeouts >= 2:
                            print("[CAMERA 끊김] USB 연결 끊김 감지 — 자동 재연결 모드로 전환")
                            break
                        continue

                    cframe = frames.get_color_frame()
                    if not cframe:
                        continue

                    cmd = sock_mgr.pop_trigger_command()
                    key = (cv2.waitKey(1) & 0xFF) if not headless else 255
                    if key in [ord("q"), 27]:
                        running = False
                        break
                    if cmd == "DOCK_DONE_FOR_PICK" or key in [10, 13]:
                        if stations:
                            is_waiting = True
                            is_sampling = False
                            trigger_time = time.time()
                            print("[TRIGGER] 도킹 신호 수신 -> 3초 태그 탐색 & 1초 정밀 측정 가동")
                        else:
                            sock_mgr.broadcast_message("ERROR_NO_REFERENCE\n")

                    need_detect = (not ON_DEMAND_DETECT) or is_waiting or is_sampling
                    img = np.asanyarray(cframe.get_data()) if (need_detect or not headless) else None

                    cur_det = None
                    if need_detect and img is not None:
                        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
                        dets = detector.detect(gray, estimate_tag_pose=True, camera_params=cam_params, tag_size=tag_size_m)
                        if dets:
                            dets = sorted(dets, key=lambda d: float(d.pose_t[2][0]))
                            d0 = dets[0]
                            tid = int(d0.tag_id)
                            tvec = d0.pose_t
                            _, _, yaw = rotation_matrix_to_euler_angles(d0.pose_R)
                            cur_det = {"id": tid, "X": float(tvec[0][0] * 1000.0), "Z": float(tvec[2][0] * 1000.0), "yaw": yaw}
                            if not headless:
                                corners = d0.corners.astype(int)
                                for i in range(4):
                                    cv2.line(img, tuple(corners[i]), tuple(corners[(i + 1) % 4]), (0, 255, 0), 2)
                                rvec, _ = cv2.Rodrigues(d0.pose_R)
                                cv2.drawFrameAxes(img, cam_mat, dist_coeffs, rvec, tvec, tag_size_m * 0.7)
                                cv2.putText(img, f"ID:{tid} Z:{cur_det['Z']:.1f}mm", (corners[0][0], max(corners[0][1] - 10, 25)),
                                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)

                    if is_waiting:
                        if cur_det is not None and cur_det["id"] in stations:
                            is_waiting = False
                            is_sampling = True
                            sampling_tid = cur_det["id"]
                            buf = {"X": [], "Z": [], "yaw": []}
                            print(f" -> [태그 감지] ID[{sampling_tid}] 30프레임 샘플링 시작")
                        elif time.time() - trigger_time > TAG_TIMEOUT_SEC:
                            is_waiting = False
                            print(" -> [타임아웃] 3초간 등록된 태그 미감지 -> ERROR_TAG_NOT_FOUND")
                            sock_mgr.broadcast_message("ERROR_TAG_NOT_FOUND\n")

                    if is_sampling and cur_det is not None and cur_det["id"] == sampling_tid:
                        buf["X"].append(cur_det["X"])
                        buf["Z"].append(cur_det["Z"])
                        buf["yaw"].append(cur_det["yaw"])
                        if len(buf["X"]) >= LATCH_SAMPLE_COUNT:
                            is_sampling = False
                            st = stations[sampling_tid]
                            m_X = compute_robust_mean(buf["X"])
                            m_Z = compute_robust_mean(buf["Z"])
                            m_yaw = compute_robust_mean(buf["yaw"])
                            dYaw = normalize_angle(m_yaw - st["pose"]["yaw"])
                            gain = get_optimal_yaw_gain(dYaw, gain_offset=st["gain_offset"])
                            off_x, off_y = calculate_true_offset(
                                st["pose"]["X"], st["pose"]["Z"], m_X, m_Z, dYaw,
                                dx_pick=st["dx_pick"], dz_pick=st["dz_pick"], gain=gain
                            )
                            sock_mgr.broadcast_offset(off_x, off_y, dYaw, robot_cmd=st["robot_cmd"])
                            last_sent = f"ID:{sampling_tid} ({st['robot_cmd']}) -> X:{off_x:+.2f}, Y:{off_y:+.2f}, Yaw:{dYaw:+.2f}"
                            sampling_tid = None

                    if not headless and img is not None:
                        mode_txt = "ACTIVE" if need_detect else "IDLE (LOW CPU)"
                        cv2.rectangle(img, (12, 12), (560, 125), (15, 20, 28), -1)
                        cv2.putText(img, f"AMR Ultra-Light | {mode_txt} | IDs: {sorted(stations.keys())}", (22, 38),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 1, cv2.LINE_AA)
                        cv2.putText(img, f"Socket: {sock_mgr.last_status_msg} ({len(sock_mgr.clients)} clients)", (22, 68),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 255, 180), 1, cv2.LINE_AA)
                        if last_sent:
                            cv2.putText(img, last_sent, (22, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
                        cv2.imshow(win, img)
            finally:
                try:
                    pipeline.stop()
                except Exception:
                    pass
    except KeyboardInterrupt:
        pass
    finally:
        sock_mgr.close()
        if not headless:
            cv2.destroyAllWindows()
        print("[RUNTIME] 안전 종료 완료")


if __name__ == "__main__":
    main()
