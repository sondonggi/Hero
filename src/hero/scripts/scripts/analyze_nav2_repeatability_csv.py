#!/usr/bin/env python3
"""
nav2_repeatability_test.py 가 저장한 CSV 요약 분석 (표준통계 + 목표점별 그룹).

사용:
  python3 analyze_nav2_repeatability_csv.py /path/to/nav2_repeatability_xxx.csv
  python3 analyze_nav2_repeatability_csv.py result.csv --plot out.png
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
from collections import defaultdict
from typing import Dict, List, Tuple


def percentile_nearest_rank(values: List[float], p: float) -> float:
    """p in [0,100], nearest-rank."""
    if not values:
        return float('nan')
    s = sorted(values)
    n = len(s)
    if n == 1:
        return s[0]
    k = max(0, min(n - 1, int(math.ceil((p / 100.0) * n)) - 1))
    return s[k]


def stats_one(
    name: str,
    err_xy: List[float],
    err_yaw: List[float],
    nav: List[float],
    xy_limit: float,
    yaw_limit: float,
) -> None:
    ok_xy = [e for e in err_xy if not math.isnan(e)]
    ok_yaw = [e for e in err_yaw if not math.isnan(e)]
    ok_nav = [e for e in nav if not math.isnan(e)]
    n = len(ok_xy)
    print(f'\n=== {name} (성공 샘플 n={n}) ===')
    if n == 0:
        print('  (데이터 없음)')
        return
    mean_xy = statistics.mean(ok_xy)
    std_xy = statistics.pstdev(ok_xy) if n > 1 else 0.0
    rmse_xy = math.sqrt(sum(e * e for e in ok_xy) / n)
    print(f'  err_xy [m]  mean={mean_xy:.4f}  std={std_xy:.4f}  rmse={rmse_xy:.4f}')
    print(f'              min={min(ok_xy):.4f}  max={max(ok_xy):.4f}  p95={percentile_nearest_rank(ok_xy, 95):.4f}')
    if ok_yaw:
        mean_y = statistics.mean(ok_yaw)
        std_y = statistics.pstdev(ok_yaw) if len(ok_yaw) > 1 else 0.0
        print(f'  err_yaw [deg] mean={mean_y:.3f}  std={std_y:.3f}')
    pass_count = sum(
        1 for xy, yaw in zip(ok_xy, ok_yaw)
        if xy <= xy_limit and abs(yaw) <= yaw_limit
    )
    if ok_yaw:
        print(
            f'  target pass   {pass_count}/{min(len(ok_xy), len(ok_yaw))} '
            f'(xy<={xy_limit:.3f}m, yaw<={yaw_limit:.2f}deg)'
        )
    if ok_nav:
        print(f'  nav_sec      mean={statistics.mean(ok_nav):.2f}  min={min(ok_nav):.2f}  max={max(ok_nav):.2f}')


def goal_key(gx: float, gy: float) -> Tuple[float, float]:
    return round(gx, 4), round(gy, 4)


def main() -> int:
    p = argparse.ArgumentParser(description='Nav2 반복정밀도 CSV 분석')
    p.add_argument('csv', help='nav2_repeatability_*.csv 경로')
    p.add_argument('--plot', type=str, default='', help='산점도 저장 경로 (matplotlib 필요)')
    p.add_argument('--xy-limit', type=float, default=0.01, help='정밀 도착 위치 판정 기준 (m)')
    p.add_argument('--yaw-limit-deg', type=float, default=1.0, help='정밀 도착 yaw 판정 기준 (deg)')
    args = p.parse_args()

    rows: List[dict] = []
    with open(args.csv, newline='') as f:
        r = csv.DictReader(f)
        for row in r:
            rows.append(row)

    total = len(rows)
    succ = sum(1 for row in rows if int(row.get('success', 0)) == 1)
    print(f'파일: {args.csv}')
    print(f'총 trial: {total}  성공: {succ}  실패: {total - succ}')

    fails = [row for row in rows if int(row.get('success', 0)) == 0]
    if fails:
        st = defaultdict(int)
        for row in fails:
            st[row.get('status', '?')] += 1
        print('실패 status:', dict(st))

    success_rows = [row for row in rows if int(row.get('success', 0)) == 1]

    def floats(row, *keys):
        out = []
        for k in keys:
            try:
                out.append(float(row[k]))
            except (KeyError, ValueError):
                out.append(float('nan'))
        return out

    all_xy = []
    all_yaw = []
    all_nav = []
    by_goal: Dict[Tuple[float, float], List[dict]] = defaultdict(list)
    by_condition: Dict[str, List[dict]] = defaultdict(list)
    for row in success_rows:
        gx, gy = floats(row, 'goal_x', 'goal_y')
        ex, ey, nav = floats(row, 'err_xy_m', 'err_yaw_deg', 'nav_sec')
        all_xy.append(ex)
        all_yaw.append(ey)
        all_nav.append(nav)
        by_goal[goal_key(gx, gy)].append(row)
        condition = row.get('trial_label') or row.get('final_control_mode') or 'unlabeled'
        by_condition[condition].append(row)

    stats_one('전체 (성공만)', all_xy, all_yaw, all_nav, args.xy_limit, args.yaw_limit_deg)
    for gk in sorted(by_goal.keys(), key=lambda t: (t[0], t[1])):
        grp = by_goal[gk]
        xy = []
        yaw = []
        nav = []
        for row in grp:
            ex, ey, nv = floats(row, 'err_xy_m', 'err_yaw_deg', 'nav_sec')
            xy.append(ex)
            yaw.append(ey)
            nav.append(nv)
        stats_one(
            f'목표 ({gk[0]:.4f}, {gk[1]:.4f})',
            xy,
            yaw,
            nav,
            args.xy_limit,
            args.yaw_limit_deg,
        )

    if any(key != 'unlabeled' for key in by_condition):
        for condition in sorted(by_condition.keys()):
            grp = by_condition[condition]
            xy = []
            yaw = []
            nav = []
            for row in grp:
                ex, ey, nv = floats(row, 'err_xy_m', 'err_yaw_deg', 'nav_sec')
                xy.append(ex)
                yaw.append(ey)
                nav.append(nv)
            stats_one(
                f'조건 {condition}',
                xy,
                yaw,
                nav,
                args.xy_limit,
                args.yaw_limit_deg,
            )

    physical_rows = []
    for row in rows:
        px, py, pyaw = floats(
            row,
            'physical_err_x_m',
            'physical_err_y_m',
            'physical_err_yaw_deg',
        )
        if not (math.isnan(px) and math.isnan(py) and math.isnan(pyaw)):
            physical_rows.append((px, py, pyaw, row.get('physical_note', '')))
    if physical_rows:
        pxy = [
            math.hypot(px, py)
            for px, py, _pyaw, _note in physical_rows
            if not math.isnan(px) and not math.isnan(py)
        ]
        pyaw = [
            abs(yaw)
            for _px, _py, yaw, _note in physical_rows
            if not math.isnan(yaw)
        ]
        print('\n=== 물리 대상 기준 수동 측정 ===')
        if pxy:
            print(
                f'  physical_xy [m] mean={statistics.mean(pxy):.4f} '
                f'max={max(pxy):.4f} p95={percentile_nearest_rank(pxy, 95):.4f}'
            )
        if pyaw:
            print(
                f'  physical_yaw [deg] mean={statistics.mean(pyaw):.3f} '
                f'max={max(pyaw):.3f}'
            )
        notes = sorted({note for *_vals, note in physical_rows if note})
        if notes:
            print('  notes:', '; '.join(notes))

    if args.plot:
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            print('matplotlib 없음 --plot 무시', file=sys.stderr)
        else:
            fig, ax = plt.subplots(figsize=(6, 6))
            gks = sorted(
                {goal_key(*floats(row, 'goal_x', 'goal_y')) for row in success_rows},
                key=lambda t: (t[0], t[1]),
            )
            for gk in gks:
                pts = [
                    (float(r['meas_x']), float(r['meas_y']))
                    for r in success_rows
                    if goal_key(*floats(r, 'goal_x', 'goal_y')) == gk
                ]
                if pts:
                    ax.scatter(
                        [p[0] for p in pts],
                        [p[1] for p in pts],
                        s=36,
                        alpha=0.7,
                        label=f'goal {gk}',
                    )
                    ax.scatter([gk[0]], [gk[1]], marker='+', s=200, linewidths=2)
            ax.set_xlabel('meas_x (map)')
            ax.set_ylabel('meas_y (map)')
            ax.set_title('Repeatability: measured pose per goal')
            ax.axis('equal')
            ax.grid(True, alpha=0.3)
            ax.legend()
            fig.tight_layout()
            fig.savefig(args.plot, dpi=150)
            print(f'\n플롯 저장: {args.plot}')
            plt.close(fig)

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
