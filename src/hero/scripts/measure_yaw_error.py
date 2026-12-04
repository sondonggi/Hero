#!/usr/bin/env python3
"""정지 상태에서 현재 pose의 yaw 오차(epsilon)를 자동 산출.

원리:
  라이브 스캔(/cloud_registered_base, base 프레임)을 현재 TF(map<-base)로
  맵 좌표계에 올린다. pose가 정확하면 스캔 벽이 맵 벽에 딱 겹친다. pose의
  yaw가 ε만큼 틀어져 있으면 스캔 전체가 ε만큼 돌아간 채 얹힌다. 그래서
  '맵에 올린 스캔'을 맵에 다시 2D 정합했을 때 나오는 잔차 회전 = ε.

밀도 편향 제거:
  NDT가 가까운 측벽(점 많음)에 쏠려 먼 벽 yaw를 못 잡는 문제를 피하려고,
  스캔·맵을 같은 voxel(기본 0.2m)로 균일 다운샘플한 뒤 측정한다. 즉 '먼 벽도
  공평하게 반영하면 yaw가 얼마나 틀어져 있나'를 본다.

사용:
  헤딩 0°로 정지 → 출력 ε 읽기 → 그 자리서 180° 회전 정지 → ε 읽기.
  |ε| 비슷하고 부호 반대  -> 고정 yaw 오프셋(스캔↔맵). 보정 가능.
  값이 들쭉날쭉/heading 무관   -> 매처 약구속/노이즈.

실행:
  python3 src/hero/scripts/measure_yaw_error.py \
    --ros-args -p pcd_map_path:=src/hero/maps/map/scans.pcd
"""
import math
import numpy as np
from scipy.spatial import cKDTree

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry
import tf2_ros


def load_pcd_xyz(path):
    """바이너리/ASCII PCD에서 x,y,z만 읽어 Nx3 반환."""
    with open(path, "rb") as f:
        hdr = []
        while True:
            line = f.readline().decode("ascii", "replace").strip()
            hdr.append(line)
            if line.startswith("DATA"):
                data_start = f.tell()
                break
    fields = sizes = counts = None
    npoints = 0
    fmt = "binary"
    for ln in hdr:
        t = ln.split()
        if not t:
            continue
        if t[0] == "FIELDS": fields = t[1:]
        elif t[0] == "SIZE": sizes = list(map(int, t[1:]))
        elif t[0] == "COUNT": counts = list(map(int, t[1:]))
        elif t[0] == "POINTS": npoints = int(t[1])
        elif t[0] == "DATA": fmt = t[1]
    if fmt != "binary":
        raise RuntimeError(f"ASCII PCD 미지원(fmt={fmt})")
    stride = sum(s * c for s, c in zip(sizes, counts))
    raw = np.fromfile(path, dtype=np.uint8, offset=data_start, count=npoints * stride)
    raw = raw[: (raw.size // stride) * stride].reshape(-1, stride)
    out = {}
    off = 0
    for fn, s, c in zip(fields, sizes, counts):
        if fn in ("x", "y", "z"):
            out[fn] = np.frombuffer(raw[:, off:off + 4].tobytes(), dtype="<f4").astype(np.float64)
        off += s * c
    return np.column_stack([out["x"], out["y"], out["z"]])


def voxel2d(pts2d, leaf):
    """2D 균일 다운샘플(중복 셀 1점)."""
    if leaf <= 0 or len(pts2d) == 0:
        return pts2d
    keys = np.floor(pts2d / leaf).astype(np.int64)
    _, idx = np.unique(keys[:, 0] * 1_000_003 + keys[:, 1], return_index=True)
    return pts2d[idx]


def icp2d(src, tgt, tree, max_iter=40, init_thresh=1.0, min_thresh=0.15):
    """2D 점대점 ICP. src를 tgt에 맞추는 누적 회전/이동 반환."""
    cur = src.copy()
    R = np.eye(2)
    t = np.zeros(2)
    used = 0
    for it in range(max_iter):
        thresh = max(min_thresh, init_thresh * (0.85 ** it))
        d, idx = tree.query(cur)
        m = d < thresh
        used = int(m.sum())
        if used < 50:
            break
        P = cur[m]
        Q = tgt[idx[m]]
        pc = P.mean(0)
        qc = Q.mean(0)
        H = (P - pc).T @ (Q - qc)
        U, S, Vt = np.linalg.svd(H)
        Rr = Vt.T @ U.T
        if np.linalg.det(Rr) < 0:
            Vt[1, :] *= -1
            Rr = Vt.T @ U.T
        tt = qc - Rr @ pc
        cur = (Rr @ cur.T).T + tt
        R = Rr @ R
        t = Rr @ t + tt
        if abs(math.atan2(Rr[1, 0], Rr[0, 0])) < 1e-5 and np.linalg.norm(tt) < 1e-4:
            break
    yaw = math.atan2(R[1, 0], R[0, 0])
    rms = float(np.sqrt((d[m] ** 2).mean())) if used else float("nan")
    return yaw, t, used, rms, R


class YawErrorMeter(Node):
    def __init__(self):
        super().__init__("measure_yaw_error")
        self.declare_parameter("pcd_map_path", "src/hero/maps/map/scans.pcd")
        self.declare_parameter("base_cloud_topic", "/cloud_registered_base")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("z_min", -0.2)
        self.declare_parameter("z_max", 1.2)
        self.declare_parameter("crop_radius", 15.0)
        self.declare_parameter("voxel", 0.2)
        self.declare_parameter("period", 1.5)
        self.declare_parameter("still_lin_thresh", 0.02)   # m/s
        self.declare_parameter("still_ang_thresh", 0.02)   # rad/s

        self.map_frame = self.get_parameter("map_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.z_min = self.get_parameter("z_min").value
        self.z_max = self.get_parameter("z_max").value
        self.crop_radius = self.get_parameter("crop_radius").value
        self.voxel = self.get_parameter("voxel").value
        self.still_lin = self.get_parameter("still_lin_thresh").value
        self.still_ang = self.get_parameter("still_ang_thresh").value

        path = self.get_parameter("pcd_map_path").value
        self.get_logger().info(f"맵 로드: {path}")
        m = load_pcd_xyz(path)
        band = (m[:, 2] >= self.z_min) & (m[:, 2] <= self.z_max)
        self.map_xy_full = m[band, :2]
        self.get_logger().info(
            f"맵 벽밴드 점수 {len(self.map_xy_full)} (z[{self.z_min},{self.z_max}]). 측정 준비 완료.")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.latest_cloud = None
        self.create_subscription(
            PointCloud2, self.get_parameter("base_cloud_topic").value,
            self._cloud_cb, qos)
        self.twist = (0.0, 0.0)
        self.create_subscription(Odometry, "/Odometry", self._odom_cb, 20)

        self.create_timer(self.get_parameter("period").value, self._measure)
        self.get_logger().info(
            "정지 후 출력 ε 확인 -> 180° 회전 정지 -> 다시 확인. (Ctrl-C 종료)")

    def _cloud_cb(self, msg):
        self.latest_cloud = msg

    def _odom_cb(self, msg):
        lin = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        ang = abs(msg.twist.twist.angular.z)
        self.twist = (lin, ang)

    def _lookup_map_base(self):
        try:
            tr = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception as e:  # noqa
            return None
        q = tr.transform.rotation
        t = tr.transform.translation
        # 2D: yaw, xy
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return yaw, np.array([t.x, t.y]), np.array([t.x, t.y, t.z]), q

    def _measure(self):
        if self.latest_cloud is None:
            self.get_logger().warn("스캔 대기 중... (/cloud_registered_base 토픽 확인)")
            return
        mb = self._lookup_map_base()
        if mb is None:
            self.get_logger().warn(f"TF {self.map_frame}<-{self.base_frame} 없음")
            return
        yaw_robot, pos2d, pos3d, q = mb

        pts = point_cloud2.read_points_numpy(
            self.latest_cloud, field_names=("x", "y", "z"))
        if pts.shape[0] < 200:
            return
        zb = (pts[:, 2] >= self.z_min) & (pts[:, 2] <= self.z_max)
        pb = pts[zb]
        if pb.shape[0] < 200:
            return

        # base -> map (2D 회전+이동; base는 수평 가정)
        c, s = math.cos(yaw_robot), math.sin(yaw_robot)
        Rm = np.array([[c, -s], [s, c]])
        scan_map = (Rm @ pb[:, :2].T).T + pos2d

        # 로봇 주변 crop + 균일 다운샘플
        d2 = np.sum((scan_map - pos2d) ** 2, axis=1)
        scan_map = scan_map[d2 <= self.crop_radius ** 2]
        scan_ds = voxel2d(scan_map, self.voxel)

        dm = np.sum((self.map_xy_full - pos2d) ** 2, axis=1)
        map_local = self.map_xy_full[dm <= self.crop_radius ** 2]
        map_ds = voxel2d(map_local, self.voxel)
        if len(scan_ds) < 100 or len(map_ds) < 100:
            self.get_logger().warn(f"점 부족 scan={len(scan_ds)} map={len(map_ds)}")
            return

        tree = cKDTree(map_ds)
        corr_yaw, t_vec, used, rms, R_corr = icp2d(scan_ds, map_ds, tree)
        # ICP가 스캔을 맵에 맞추려 돌린 각(corr_yaw)의 반대 = 스캔이 맵 대비 돌아간 각.
        eps_yaw = -corr_yaw
        eps_deg = math.degrees(eps_yaw)

        # 변환을 '로봇 위치'에 적용한 실제 이동량 = 진짜 위치 오차.
        # (transform의 t벡터는 원점 기준이라 회전성분이 섞여 과대평가됨)
        robot_disp = (R_corr @ pos2d + t_vec) - pos2d
        # 로봇 기준 분해: 전후(헤딩방향) vs 좌우(측면)
        front = np.array([math.cos(yaw_robot), math.sin(yaw_robot)])
        left = np.array([-front[1], front[0]])
        err_fwd = float(robot_disp @ front) * 100.0    # cm
        err_lat = float(robot_disp @ left) * 100.0      # cm (측벽에 보이는 성분)
        pos_err = float(np.linalg.norm(robot_disp)) * 100.0

        rel = map_ds - pos2d
        along = rel @ front
        lateral = np.abs(rel @ left)
        cone = (along > 2.0) & (lateral < 1.0)
        D = float(np.median(along[cone])) if cone.sum() > 10 else float("nan")
        delta_cm = D * math.tan(eps_yaw) * 100.0 if not math.isnan(D) else float("nan")

        lin, ang = self.twist
        still = lin < self.still_lin and ang < self.still_ang
        flag = "정지" if still else "이동중(정지후읽기)"
        self.get_logger().info(
            f"[{flag}] head={math.degrees(yaw_robot):+6.1f}° | "
            f"ε={eps_deg:+5.2f}° | 위치오차={pos_err:4.1f}cm(전후{err_fwd:+5.1f} 좌우{err_lat:+5.1f}) | "
            f"먼벽 D={D:4.1f}m Δ={delta_cm:+5.1f}cm | 대응={used} rms={rms*1000:.0f}mm")


def main():
    rclpy.init()
    node = YawErrorMeter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
