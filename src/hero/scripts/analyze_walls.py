#!/usr/bin/env python3
"""맵 벽 외곽선(envelope) 추적 -> 직선성/휨(bow) 정량화."""
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

WS = Path(__file__).resolve().parents[3]
PCD = sys.argv[1] if len(sys.argv) > 1 else str(WS / "src/hero/maps/map/scans.pcd")
OUT = str(WS / "map_walls.png")
Z_MIN, Z_MAX = -0.2, 1.2

with open(PCD, "rb") as f:
    hdr = []
    while True:
        line = f.readline().decode("ascii", "replace").strip(); hdr.append(line)
        if line.startswith("DATA"):
            data_start = f.tell(); break
fields = sizes = counts = None; npoints = 0
for ln in hdr:
    t = ln.split()
    if not t: continue
    if t[0] == "FIELDS": fields = t[1:]
    elif t[0] == "SIZE": sizes = list(map(int, t[1:]))
    elif t[0] == "COUNT": counts = list(map(int, t[1:]))
    elif t[0] == "POINTS": npoints = int(t[1])
stride = sum(s*c for s, c in zip(sizes, counts))
raw = np.fromfile(PCD, dtype=np.uint8, offset=data_start, count=npoints*stride)
raw = raw[:(raw.size//stride)*stride].reshape(-1, stride)
def col(name):
    off = 0
    for fn, s, c in zip(fields, sizes, counts):
        if fn == name: return np.frombuffer(raw[:, off:off+4].tobytes(), dtype="<f4").copy()
        off += s*c
x, y, z = col("x"), col("y"), col("z")
ok = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
x, y, z = x[ok], y[ok], z[ok]
band = (z >= Z_MIN) & (z <= Z_MAX)
xb, yb = x[band], y[band]

def envelope(u, v, nbins, hi=True, min_count=40):
    """u축을 nbins로 나눠 각 빈에서 v의 극단(상/하위 분위수) 추적."""
    lo_e, hi_e = u.min(), u.max()
    edges = np.linspace(lo_e, hi_e, nbins+1)
    cu, cv = [], []
    for i in range(nbins):
        m = (u >= edges[i]) & (u < edges[i+1])
        if m.sum() < min_count: continue
        cu.append(0.5*(edges[i]+edges[i+1]))
        cv.append(np.percentile(v[m], 98 if hi else 2))
    return np.array(cu), np.array(cv)

def analyze(u, v, name):
    if u.size < 5:
        print(f"[{name}] 외곽선 점 부족({u.size})"); return None
    a1, b1 = np.polyfit(u, v, 1)
    ang = np.degrees(np.arctan(a1))
    res = v - (a1*u+b1)
    c2 = np.polyfit(u, v, 2)
    umid = 0.5*(u.min()+u.max())
    bow = np.polyval(c2, umid) - 0.5*(np.polyval(c2,u.min())+np.polyval(c2,u.max()))
    span = u.max()-u.min()
    print(f"[{name}] 길이{span:5.1f}m  기울기{ang:+6.2f}deg  "
          f"직선잔차RMS{np.sqrt((res**2).mean())*1000:6.1f}mm  휨bow{bow*1000:+6.0f}mm  (외곽점{u.size})")
    return dict(name=name, a=a1, b=b1, ang=ang, c2=c2, u=u, v=v, span=span, bow=bow)

print(f"extent X[{xb.min():.1f},{xb.max():.1f}] Y[{yb.min():.1f},{yb.max():.1f}]\n")
res = {}
# 가로(긴)벽: y=f(x)
ux, vx = envelope(xb, yb, 60, hi=True);  res["TOP"]    = analyze(ux, vx, "TOP   (긴벽)")
ux, vx = envelope(xb, yb, 60, hi=False); res["BOTTOM"] = analyze(ux, vx, "BOTTOM(긴벽)")
# 세로(짧은)벽: x=f(y)
uy, vy = envelope(yb, xb, 40, hi=True);  res["RIGHT"]  = analyze(uy, vy, "RIGHT (짧은벽)")
uy, vy = envelope(yb, xb, 40, hi=False); res["LEFT"]   = analyze(uy, vy, "LEFT  (짧은벽)")

res = {k:v for k,v in res.items() if v}
print("\n=== 평행/직각 ===")
if "TOP" in res and "BOTTOM" in res:
    print(f"  긴벽 평행오차: {abs(res['TOP']['ang']-res['BOTTOM']['ang']):.2f}deg")
if "LEFT" in res and "RIGHT" in res:
    print(f"  짧은벽 평행오차: {abs(res['LEFT']['ang']-res['RIGHT']['ang']):.2f}deg")

fig, ax = plt.subplots(figsize=(12, 7))
step = max(1, len(xb)//500000)
ax.scatter(xb[::step], yb[::step], s=0.2, c="#ccc")
col_map = {"TOP":"r","BOTTOM":"g","RIGHT":"b","LEFT":"m"}
for k, w in res.items():
    uu = np.linspace(w["u"].min(), w["u"].max(), 100)
    vv2 = np.polyval(w["c2"], uu)
    if k in ("TOP","BOTTOM"):
        ax.scatter(w["u"], w["v"], s=6, c=col_map[k])
        ax.plot(uu, vv2, col_map[k], lw=1.5, label=f"{k} bow{w['bow']*1000:+.0f}mm ang{w['ang']:+.2f}")
    else:
        ax.scatter(w["v"], w["u"], s=6, c=col_map[k])
        ax.plot(vv2, uu, col_map[k], lw=1.5, label=f"{k} bow{w['bow']*1000:+.0f}mm ang{w['ang']:+.2f}")
ax.set_aspect("equal"); ax.legend(fontsize=8); ax.grid(alpha=0.3)
ax.set_title("Map wall envelopes (curvature fit)")
ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
plt.tight_layout(); plt.savefig(OUT, dpi=110)
print(f"\n저장: {OUT}")
