#!/usr/bin/env python3
"""공장 레이아웃 PDF 를 2D 맵 좌표에 맞춰 HMI 배경용 이미지(layout.png/.yaml)로 만든다.

PDF 를 시계방향 90도 회전한 뒤, 외곽 벽 윤곽(OUTLINE)을 맵의 바깥쪽 벽 점에
(축척, 회전, 이동) 최적화로 맞춘다. 결과는 맵 좌표계(world) 기준 원점/해상도를
가진 별도 이미지라 my_map.pgm 이 갱신(map_add apply)되어도 그대로 쓸 수 있다.

  layout_overlay.py <layout.pdf> <my_map.yaml> <out_dir> [--res 0.025]

OUTLINE 은 '3층 레이아웃2_REV-Model.pdf' 를 300dpi 로 렌더/회전했을 때의
외곽 벽(실내쪽 선) 픽셀 좌표다. 도면이 바뀌면 다시 측정해야 한다.
"""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy import ndimage as ndi
from scipy.optimize import minimize

Image.MAX_IMAGE_PIXELS = None
DPI = 300
OUTLINE = [(516, 25), (3395, 25), (3395, 4935), (516, 4935), (516, 4436),
           (115, 4436), (115, 523), (516, 523), (516, 25)]
TRUNC = 20.0  # 맵 픽셀


def render_pdf(pdf: Path) -> np.ndarray:
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['pdftoppm', '-r', str(DPI), '-png', '-singlefile', str(pdf),
                        f'{tmp}/page'], check=True, stderr=subprocess.DEVNULL)
        img = np.array(Image.open(f'{tmp}/page.png').convert('L'))
    return np.rot90(img, -1)


def outer_wall_mask(m: np.ndarray) -> np.ndarray:
    occ = m < 100
    lab, n = ndi.label(occ, structure=np.ones((3, 3)))
    sizes = ndi.sum(occ, lab, range(1, n + 1))
    occ = np.isin(lab, np.where(sizes >= 40)[0] + 1)
    lab2, _ = ndi.label(~ndi.binary_dilation(occ, iterations=8))
    border = np.unique(np.concatenate([lab2[0], lab2[-1], lab2[:, 0], lab2[:, -1]]))
    exterior = np.isin(lab2, border[border > 0])
    return occ & ndi.binary_dilation(exterior, iterations=11)


def fit(m: np.ndarray):
    """PDF(x,y) -> 맵 픽셀(x,y) 변환 [s, th, tx, ty] 와 PDF 기준점."""
    dt = ndi.distance_transform_edt(~outer_wall_mask(m))
    pts = []
    for (x0, y0), (x1, y1) in zip(OUTLINE[:-1], OUTLINE[1:]):
        n = int(max(abs(x1 - x0), abs(y1 - y0)) / 4) + 1
        pts.append(np.stack([np.linspace(x0, x1, n), np.linspace(y0, y1, n)], 1))
    pts = np.concatenate(pts)
    c = pts.mean(0)

    occ_rows = np.where((m < 100).sum(1) > 20)[0]
    occ_cols = np.where((m < 100).sum(0) > 20)[0]
    xs = np.array(OUTLINE)[:, 0]
    ys = np.array(OUTLINE)[:, 1]
    s0 = np.sqrt((occ_cols[-1] - occ_cols[0]) / np.ptp(xs) * (occ_rows[-1] - occ_rows[0]) / np.ptp(ys))
    t0 = np.array([(occ_cols[0] + occ_cols[-1]) / 2, (occ_rows[0] + occ_rows[-1]) / 2])

    def cost(p):
        s, th, tx, ty = p
        q = s * (pts - c)
        q = np.stack([np.cos(th) * q[:, 0] - np.sin(th) * q[:, 1] + tx,
                      np.sin(th) * q[:, 0] + np.cos(th) * q[:, 1] + ty], 1)
        v = ndi.map_coordinates(dt, [q[:, 1], q[:, 0]], order=1, cval=TRUNC)
        return np.minimum(v, TRUNC).mean()

    bounds = [(s0 * 0.85, s0 * 1.15), (np.radians(-5), np.radians(5)),
              (t0[0] - 100, t0[0] + 100), (t0[1] - 100, t0[1] + 100)]
    best = None
    for th in np.radians(np.arange(-4, 4.01, 0.5)):
        for dx in (-30, 0, 30):
            for dy in (-30, 0, 30):
                r = minimize(cost, [s0, th, t0[0] + dx, t0[1] + dy], method='Powell',
                             bounds=bounds, options={'xtol': 1e-5, 'ftol': 1e-5})
                if best is None or r.fun < best.fun:
                    best = r
    p = best.x
    q_cost = cost(p)
    return p, c, q_cost


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('pdf', type=Path)
    ap.add_argument('map_yaml', type=Path)
    ap.add_argument('out_dir', type=Path)
    ap.add_argument('--res', type=float, default=0.025)
    a = ap.parse_args()

    meta = yaml.safe_load(a.map_yaml.read_text())
    m = np.array(Image.open(a.map_yaml.parent / meta['image']))
    mres = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    mh = m.shape[0]

    pdf = render_pdf(a.pdf).astype(np.float32)
    inside = Image.new('L', (pdf.shape[1], pdf.shape[0]), 0)
    ImageDraw.Draw(inside).polygon([tuple(p) for p in OUTLINE], fill=255)
    pdf[~ndi.binary_dilation(np.array(inside) > 0, iterations=25)] = 255.0

    (s, th, tx, ty), c, err = fit(m)
    print(f'맞춤: 축척 {s * mres:.5f} m/px(PDF {DPI}dpi), 회전 {np.degrees(th):.2f}도, '
          f'외곽벽 평균오차 {err * mres:.3f} m')

    # PDF(x,y) -> world(x,y)
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]]) * s
    A = np.diag([mres, -mres]) @ R
    b = np.array([ox + tx * mres, oy + (mh - ty) * mres]) - A @ c

    ol = (A @ np.array(OUTLINE, float).T).T + b
    margin = 1.0
    x0, y0 = ol.min(0) - margin
    x1, y1 = ol.max(0) + margin
    W = int(np.ceil((x1 - x0) / a.res))
    H = int(np.ceil((y1 - y0) / a.res))
    # 출력 (row,col) -> world -> PDF (row,col)
    Ainv = np.linalg.inv(A)
    # world = (x0 + col*res, y1 - row*res)
    Mw = np.array([[0.0, a.res], [-a.res, 0.0]])  # (row,col) -> (wx,wy) 의 선형부
    w0 = np.array([x0, y1])
    Mp = Ainv @ Mw                                # (row,col) -> PDF(x,y)
    op = Ainv @ (w0 - b)
    M_rc = Mp[::-1]                               # PDF(row=y, col=x)
    dark = 255.0 - pdf
    out = ndi.affine_transform(dark, M_rc, offset=op[::-1], output_shape=(H, W),
                               order=1, cval=0.0)
    out = np.clip(out * 1.6, 0, 255).astype(np.uint8)

    a.out_dir.mkdir(parents=True, exist_ok=True)
    Image.fromarray(out).save(a.out_dir / 'layout.png', optimize=True)
    (a.out_dir / 'layout.yaml').write_text(yaml.safe_dump({
        'image': 'layout.png',
        'resolution': a.res,
        'origin': [round(float(x0), 4), round(float(y0), 4), 0.0],
        'source': a.pdf.name,
        'note': '선 진하기(0~255) 이미지. 0=배경. HMI 지도 배경으로 사용.',
    }, allow_unicode=True, sort_keys=False))
    print(f'저장: {a.out_dir}/layout.png ({W}x{H}, {a.res} m/px, '
          f'원점 {x0:.3f},{y0:.3f})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
