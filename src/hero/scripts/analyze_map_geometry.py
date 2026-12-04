#!/usr/bin/env python3
"""맵(scans.pcd) 기하 진단: 벽 법선 분포로 직각/평행/드리프트(skew)를 정량화.

정지 상태에서 원거리 벽이 헤딩에 따라 쏠리는 증상이 '맵 skew' 때문인지
'스캔/정합' 때문인지 가르기 위해, 먼저 맵 자체가 반듯한 직사각형인지 본다.
"""
import sys
import struct
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

WS = Path(__file__).resolve().parents[3]
PCD = sys.argv[1] if len(sys.argv) > 1 else str(WS / "src/hero/maps/map/scans.pcd")
OUT = sys.argv[2] if len(sys.argv) > 2 else str(WS / "map_geometry.png")
Z_MIN, Z_MAX = -0.2, 1.2   # 정합에서 쓰는 벽 밴드와 동일

# --- 헤더 파싱 ---
with open(PCD, "rb") as f:
    header_lines = []
    while True:
        line = f.readline().decode("ascii", "replace").strip()
        header_lines.append(line)
        if line.startswith("DATA"):
            data_start = f.tell()
            break
fields, sizes, types, counts = [], [], [], []
npoints = 0
data_fmt = "binary"
for ln in header_lines:
    t = ln.split()
    if not t:
        continue
    if t[0] == "FIELDS": fields = t[1:]
    elif t[0] == "SIZE": sizes = list(map(int, t[1:]))
    elif t[0] == "TYPE": types = t[1:]
    elif t[0] == "COUNT": counts = list(map(int, t[1:]))
    elif t[0] == "POINTS": npoints = int(t[1])
    elif t[0] == "DATA": data_fmt = t[1]

stride = sum(s * c for s, c in zip(sizes, counts))
print(f"fields={fields} stride={stride}B points={npoints} fmt={data_fmt}")

# --- 바이너리 로드 (float32 8필드 가정) ---
raw = np.fromfile(PCD, dtype=np.uint8, offset=data_start, count=npoints * stride)
raw = raw[: (raw.size // stride) * stride].reshape(-1, stride)

def col(name):
    off = 0
    for fn, s, c in zip(fields, sizes, counts):
        if fn == name:
            return np.frombuffer(raw[:, off:off + 4].tobytes(), dtype="<f4").copy()
        off += s * c
    return None

x, y, z = col("x"), col("y"), col("z")
nx, ny, nz = col("normal_x"), col("normal_y"), col("normal_z")

finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
x, y, z = x[finite], y[finite], z[finite]
if nx is not None:
    nx, ny, nz = nx[finite], ny[finite], nz[finite]

print(f"X range [{x.min():.2f},{x.max():.2f}]  Y [{y.min():.2f},{y.max():.2f}]  Z [{z.min():.2f},{z.max():.2f}]")
print(f"방 크기 추정: {x.max()-x.min():.1f}m x {y.max()-y.min():.1f}m")

# --- 벽 밴드 z-slice ---
band = (z >= Z_MIN) & (z <= Z_MAX)
xb, yb = x[band], y[band]
print(f"벽 밴드 점수: {band.sum()} ({100*band.sum()/len(z):.1f}%)")

# --- 벽 법선 각도 분포 (수직면만) ---
peaks = []
if nx is not None:
    vert = band & (np.abs(nz) < 0.3) & np.isfinite(nx) & np.isfinite(ny)
    ang = np.degrees(np.arctan2(ny[vert], nx[vert]))
    ang = np.mod(ang, 180.0)   # 반대편 벽 접기 (법선 ±)
    hist, edges = np.histogram(ang, bins=180, range=(0, 180))
    centers = 0.5 * (edges[:-1] + edges[1:])
    # 피크 추출: 상위 빈 주변 ±3도 클러스터
    order = np.argsort(hist)[::-1]
    used = np.zeros(180, bool)
    for idx in order:
        if hist[idx] < hist.max() * 0.15:
            break
        if used[max(0, idx-5):idx+6].any():
            continue
        lo, hi = max(0, idx-3), min(180, idx+4)
        w = hist[lo:hi]
        cpk = np.sum(centers[lo:hi] * w) / w.sum()
        peaks.append((cpk, int(hist[lo:hi].sum())))
        used[max(0, idx-8):idx+9] = True
        if len(peaks) >= 4:
            break
    peaks.sort()
    print("\n=== 벽 법선 주요 방향 (도, 0~180) ===")
    for a, c in peaks:
        print(f"  {a:6.1f} deg   (점수 {c})")
    if len(peaks) >= 2:
        seps = [round(peaks[i+1][0]-peaks[i][0], 1) for i in range(len(peaks)-1)]
        print(f"  피크 간격: {seps} (직사각형이면 ~90 근처)")

# --- 시각화 ---
fig, axs = plt.subplots(1, 2, figsize=(16, 8))
step = max(1, len(xb)//400000)
axs[0].scatter(xb[::step], yb[::step], s=0.2, c="#1f77b4")
axs[0].set_aspect("equal"); axs[0].set_title(f"Map top-down (z in [{Z_MIN},{Z_MAX}])")
axs[0].set_xlabel("x [m]"); axs[0].set_ylabel("y [m]"); axs[0].grid(alpha=0.3)

if nx is not None and len(peaks):
    axs[1].bar(centers, hist, width=1.0, color="#444")
    for a, _ in peaks:
        axs[1].axvline(a, color="r", ls="--", lw=1)
        axs[1].text(a, hist.max()*0.95, f"{a:.0f}", color="r", ha="center", fontsize=9)
    axs[1].set_title("Wall normal angle histogram (folded 0-180)")
    axs[1].set_xlabel("normal angle [deg]"); axs[1].set_ylabel("count")
plt.tight_layout()
plt.savefig(OUT, dpi=110)
print(f"\n저장: {OUT}")
