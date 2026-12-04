#!/usr/bin/env python3
"""map_add.sh build 결과를 분석해 적용해도 되는지 판정한다.

입력은 map_add.sh 가 만든 작업 폴더 하나다.
  glim/glim_dump/traj_lidar.txt   GLIM 궤적(새 bag 좌표)
  align/align_keyframes.txt       기존 맵 정합 결과
  align/traj_lidar.txt            기존 맵 좌표로 옮긴 궤적
  merged/scans_added.pcd          새로 더한 점
  merged/my_map.yaml              합본 2D 맵
  validate.csv                    map_validate.py 결과(old / merged)

판정
  FAIL  적용하면 안 됨(기존 구역이 나빠지거나 정렬을 믿을 수 없음)
  WARN  적용은 가능하나 사람이 확인해야 함
  PASS  적용 가능
결과는 화면과 <work>/report.txt 에 쓰고, 판정 한 단어를 <work>/verdict 에 쓴다.

사용법:
  python3 map_add_report.py <work_dir> <old_map_dir> <local_graph.json>
"""

import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from map_align_bag import read_pcd_xyz  # noqa: E402
from map_validate import clearance_at, load_2d  # noqa: E402


def env(name, default):
    return float(os.environ.get(name, default))


# 기준값. 환경변수로 바꿀 수 있다(예: MAP_ADD_MAX_CORR_YAW=6 ./map_add.sh report).
MIN_ALIGN_MATCHES = env('MAP_ADD_MIN_ALIGN_MATCHES', 50)
MAX_CORR_YAW_DEG = env('MAP_ADD_MAX_CORR_YAW', 5.0)
WARN_SHIFT_M = env('MAP_ADD_WARN_SHIFT', 3.0)
FIT_WINDOW_SEC = 200.0
FIT_FAIL_RATIO = env('MAP_ADD_FIT_FAIL_RATIO', 0.30)
FIT_WARN_RATIO = env('MAP_ADD_FIT_WARN_RATIO', 0.15)
SCORE_BAD = 0.5
MAX_P95_WORSE = env('MAP_ADD_MAX_P95_WORSE', 0.02)
MAX_BAD_RATIO_WORSE = env('MAP_ADD_MAX_BAD_RATIO_WORSE', 0.02)
MAX_BACK_FAIL_WORSE = env('MAP_ADD_MAX_BACK_FAIL_WORSE', 0.03)
MIN_CLEARANCE_M = 0.35
MAX_CLEARANCE_DROP_M = env('MAP_ADD_MAX_CLEARANCE_DROP', 0.05)
WARN_LOOP_GAP_M = env('MAP_ADD_WARN_LOOP_GAP', 0.5)


class Report:
    def __init__(self):
        self.lines = []
        self.fails = []
        self.warns = []

    def section(self, title):
        self.lines += ['', f'== {title} ==']

    def info(self, text):
        self.lines.append(f'  {text}')

    def fail(self, text):
        self.fails.append(text)
        self.lines.append(f'  [FAIL] {text}')

    def warn(self, text):
        self.warns.append(text)
        self.lines.append(f'  [WARN] {text}')

    def ok(self, text):
        self.lines.append(f'  [ OK ] {text}')

    @property
    def verdict(self):
        return 'FAIL' if self.fails else ('WARN' if self.warns else 'PASS')


def load_traj(path):
    d = np.loadtxt(path)
    return d[np.argsort(d[:, 0])]


def check_alignment(rep, work):
    rep.section('1. 기존 맵에 정렬 (map_align_bag)')
    k = np.loadtxt(os.path.join(work, 'align', 'align_keyframes.txt'))
    good = k[:, 10] > 0.5
    rep.info(f'정합 시도 {len(k)}개, 채택 {good.sum()}개 ({good.mean() * 100:.0f}%)')
    if good.sum() < MIN_ALIGN_MATCHES:
        rep.fail(f'채택 {good.sum()}개 < {MIN_ALIGN_MATCHES:.0f}개: 기존 구역과 겹친 구간이 부족해 정렬을 믿을 수 없음')
    else:
        rep.ok(f'채택 {good.sum()}개 (기준 {MIN_ALIGN_MATCHES:.0f}개 이상)')
    if good.any():
        rep.info(f'채택 정합 rmse 중앙 {np.median(k[good, 11]):.3f} m, '
                 f'겹침 중앙 {np.median(k[good, 12]):.2f}')

    # 출발 위치를 지정한 build(--start)는 그 위치로 옮긴 궤적이 정렬 전 기준이다
    start = os.path.join(work, 'glim', 'traj_start.txt')
    use_start = os.path.exists(start) and os.path.exists(os.path.join(work, 'start_pose.txt'))
    raw = load_traj(start if use_start else os.path.join(work, 'glim', 'glim_dump', 'traj_lidar.txt'))
    opt = os.path.join(work, 'align', 'traj_opt.txt')
    al = load_traj(opt if os.path.exists(opt) else os.path.join(work, 'align', 'traj_lidar.txt'))
    n = min(len(raw), len(al))
    yaw_raw = Rot.from_quat(raw[:n, 4:8]).as_euler('zyx', degrees=True)[:, 0]
    yaw_al = Rot.from_quat(al[:n, 4:8]).as_euler('zyx', degrees=True)[:, 0]
    dyaw = np.abs((yaw_al - yaw_raw + 180.0) % 360.0 - 180.0)
    worst = int(np.argmax(dyaw))
    rep.info(f'보정 회전 중앙 {np.median(dyaw):.1f}°, 최대 {dyaw.max():.1f}° '
             f'(t+{al[worst, 0] - al[0, 0]:.0f}s, 위치 {al[worst, 1]:.1f},{al[worst, 2]:.1f})')
    if dyaw.max() > MAX_CORR_YAW_DEG:
        rep.fail(f'보정 회전 최대 {dyaw.max():.1f}° > {MAX_CORR_YAW_DEG:.0f}°: 정렬이 미끄러짐 '
                 f'(같은 출발점에서 만든 두 맵은 방향이 거의 같아야 함)')
    else:
        rep.ok(f'보정 회전 최대 {dyaw.max():.1f}° (기준 {MAX_CORR_YAW_DEG:.0f}° 이하)')

    shift = np.linalg.norm(al[:n, 1:3] - raw[:n, 1:3], axis=1)
    rep.info(f'보정량(로봇 위치) 중앙 {np.median(shift):.2f} m, 최대 {shift.max():.2f} m')
    if shift.max() > WARN_SHIFT_M:
        rep.warn(f'보정량 최대 {shift.max():.2f} m > {WARN_SHIFT_M:.1f} m: 기존 맵과 새 맵의 형태 차이가 큼, '
                 f'눈 확인에서 벽 겹침을 꼭 볼 것')

    gap = np.linalg.norm(raw[-1, 1:3] - raw[0, 1:3])
    rep.info(f'GLIM 궤적 시작-끝 거리 {gap:.2f} m (출발 표시로 돌아왔다면 작을수록 좋음)')
    if gap > WARN_LOOP_GAP_M:
        rep.warn(f'시작-끝 거리 {gap:.2f} m > {WARN_LOOP_GAP_M:.1f} m: 출발 표시로 돌아오지 않았다면 무시, '
                 f'돌아왔다면 GLIM 궤적이 틀어졌을 수 있음')


def check_added(rep, work):
    rep.section('2. 새로 더한 점 (map_merge_aligned)')
    add = read_pcd_xyz(os.path.join(work, 'merged', 'scans_added.pcd'))
    old_n = int(open(os.path.join(work, 'merged', 'old_points.txt')).read().strip()) \
        if os.path.exists(os.path.join(work, 'merged', 'old_points.txt')) else None
    rep.info(f'추가 {len(add):,}점' + (f' (기존 {old_n:,}점의 {len(add) / old_n * 100:.1f}%)' if old_n else ''))
    removed_path = os.path.join(work, 'merged', 'scans_removed.pcd')
    if os.path.exists(removed_path):
        rep.info(f'새 구역(경로선에서 먼 곳)에서 지우고 새 점으로 바꾼 기존 점 {len(read_pcd_xyz(removed_path)):,}개')
    if len(add) == 0:
        rep.fail('추가된 점이 없음: 새 구역이 이미 맵에 있거나 정렬이 잘못됨')
        return
    rep.info(f'추가 범위 x {add[:, 0].min():.1f}~{add[:, 0].max():.1f}, '
             f'y {add[:, 1].min():.1f}~{add[:, 1].max():.1f}')
    rep.info('추가 위치가 새로 녹화한 구역과 맞는지 8단계 눈 확인(view_added.ply)으로 볼 것')


def summarize(scores, back_m, back_deg):
    tested = ~np.isnan(back_m)
    fail = ((back_m[tested] > 0.10) | (back_deg[tested] > 1.0)).mean() if tested.any() else np.nan
    return {
        'n': len(scores),
        'p50': float(np.median(scores)),
        'p95': float(np.percentile(scores, 95)),
        'bad': float(np.mean(scores > SCORE_BAD)),
        'back_fail': float(fail),
    }


def fmt(s):
    return (f'점수 p50 {s["p50"]:.3f} p95 {s["p95"]:.3f}, >{SCORE_BAD} {s["bad"] * 100:.1f}%, '
            f'복귀실패 {s["back_fail"] * 100:.1f}%')


def check_scores(rep, work):
    rep.section('3. 위치 매칭 비교 (map_validate, 새 bag 스캔 기준)')
    path = os.path.join(work, 'validate.csv')
    raw = np.genfromtxt(path, delimiter=',', names=True, dtype=None, encoding='utf-8')
    edge = np.array([str(e) for e in raw['edge']])
    col = lambda name: np.asarray(raw[name], dtype=float)  # noqa: E731

    on_route = edge != ''
    check_fit(rep, np.asarray(raw['t'], dtype=float), edge, on_route, col('old_score'))
    groups = [('기존 경로 위(그래프 경로선 1.5 m 이내)', on_route), ('경로 밖(새 구역 포함)', ~on_route)]
    for label, mask in groups:
        if mask.sum() < 5:
            rep.info(f'{label}: 키프레임 {mask.sum()}개 - 비교 생략')
            continue
        old = summarize(col('old_score')[mask], col('old_back_m')[mask], col('old_back_deg')[mask])
        new = summarize(col('merged_score')[mask], col('merged_back_m')[mask], col('merged_back_deg')[mask])
        rep.info(f'{label}: 키프레임 {mask.sum()}개')
        rep.info(f'    기존 맵 : {fmt(old)}')
        rep.info(f'    합친 맵 : {fmt(new)}')
        if mask is on_route:
            worse = []
            if new['p95'] > old['p95'] + MAX_P95_WORSE:
                worse.append(f'p95 {old["p95"]:.3f}→{new["p95"]:.3f}')
            if new['bad'] > old['bad'] + MAX_BAD_RATIO_WORSE:
                worse.append(f'>{SCORE_BAD} 비율 {old["bad"] * 100:.1f}→{new["bad"] * 100:.1f}%')
            if not np.isnan(new['back_fail']) and \
                    new['back_fail'] > old['back_fail'] + MAX_BACK_FAIL_WORSE:
                worse.append(f'복귀실패 {old["back_fail"] * 100:.1f}→{new["back_fail"] * 100:.1f}%')
            if worse:
                rep.fail('기존 경로에서 합친 맵이 나빠짐: ' + ', '.join(worse))
            else:
                rep.ok('기존 경로에서 합친 맵이 기존 맵보다 나빠지지 않음')
        else:
            # 합친 맵에는 같은 스캔이 들어 있어 점수가 좋아지는 게 당연하다. 정렬이 맞았다는 증거는 아님.
            rep.info('    (경로 밖 비교는 참고용: 합친 맵에 같은 스캔이 들어 있어 정렬 검증이 되지 않음)')
            if new['p95'] > SCORE_BAD:
                rep.warn(f'경로 밖 구간 합친 맵 p95 {new["p95"]:.3f} > {SCORE_BAD}: 새 구역 일부가 덜 채워짐 '
                         f'(새 구역 주행 시 점수 확인)')


def check_fit(rep, t, edge, on_route, old_score):
    """기존 경로 위 새 스캔(정렬 후 위치)이 기존 맵에 맞는지 시간 구간별로 본다. 정렬 검증의 핵심."""
    rep.info(f'정렬 검증: 기존 경로 위 새 스캔이 기존 맵과 안 맞는 비율 (점수>{SCORE_BAD}, {FIT_WINDOW_SEC:.0f}초 구간별)')
    worst = 0.0
    for t0 in np.arange(0.0, t.max() + FIT_WINDOW_SEC, FIT_WINDOW_SEC):
        m = on_route & (t >= t0) & (t < t0 + FIT_WINDOW_SEC)
        if m.sum() < 20:
            continue
        ratio = float(np.mean(old_score[m] > SCORE_BAD))
        worst = max(worst, ratio)
        if ratio <= FIT_WARN_RATIO:
            continue
        names = {}
        for e in edge[m & (old_score > SCORE_BAD)]:
            names[e] = names.get(e, 0) + 1
        top = ', '.join(k for k, _ in sorted(names.items(), key=lambda x: -x[1])[:3])
        text = f't+{t0:.0f}~{t0 + FIT_WINDOW_SEC:.0f}s: {ratio * 100:.0f}% 안 맞음 (키프레임 {m.sum()}개, 경로 {top})'
        if ratio > FIT_FAIL_RATIO:
            rep.fail(text + ' - 이 구간 정렬이 틀어짐')
        else:
            rep.warn(text + ' - 정렬이 약간 틀어졌거나 현장이 바뀜')
    if worst <= FIT_WARN_RATIO:
        rep.ok(f'모든 구간 {FIT_WARN_RATIO * 100:.0f}% 이하 (최대 {worst * 100:.0f}%)')


def check_clearance(rep, work, old_dir, graph_path):
    rep.section('4. 2D 맵 경로 여유(경로선에서 가장 가까운 장애물)')
    g = json.load(open(graph_path))
    nodes = {n['id']: n for n in g['nodes']}
    old2d = load_2d(os.path.join(old_dir, 'my_map.yaml'))
    new2d = load_2d(os.path.join(work, 'merged', 'my_map.yaml'))
    # 2D 맵 범위가 바뀌면 격자가 칸 단위 이하로 어긋나 같은 벽도 한 칸 차이로 잡힌다
    tol = MAX_CLEARANCE_DROP_M + max(old2d[2], new2d[2]) + 1e-6
    problems = 0
    for e in g['edges']:
        a, b = nodes.get(e['from_node_id']), nodes.get(e['to_node_id'])
        if a is None or b is None:
            continue
        k = max(2, int(np.hypot(b['x'] - a['x'], b['y'] - a['y']) / 0.05))
        xs = np.linspace(a['x'], b['x'], k)
        ys = np.linspace(a['y'], b['y'], k)
        c_old = clearance_at(old2d, xs, ys).min()
        c_new = clearance_at(new2d, xs, ys).min()
        name = f'{a["name"]}->{b["name"]}'
        if c_new < c_old - tol:
            problems += 1
            if c_new < MIN_CLEARANCE_M:
                rep.fail(f'{name}: 여유 {c_old:.2f}→{c_new:.2f} m (새 장애물이 경로 {MIN_CLEARANCE_M} m 안에 생김)')
            else:
                rep.warn(f'{name}: 여유 {c_old:.2f}→{c_new:.2f} m 줄어듦')
    if problems == 0:
        rep.ok(f'경로 {len(g["edges"])}개 모두 여유가 줄지 않음')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('work')
    ap.add_argument('old_map_dir')
    ap.add_argument('graph')
    args = ap.parse_args()
    work = os.path.expanduser(args.work)

    rep = Report()
    rep.lines.append(f'맵 추가 검증 보고서: {work}')
    for fn in (check_alignment, check_added, check_scores):
        try:
            fn(rep, work)
        except (OSError, ValueError, KeyError, IndexError) as exc:
            rep.fail(f'{fn.__name__} 분석 실패: {exc}')
    try:
        check_clearance(rep, work, args.old_map_dir, args.graph)
    except (OSError, ValueError, KeyError) as exc:
        rep.fail(f'경로 여유 분석 실패: {exc}')

    rep.section('판정')
    verdict = rep.verdict
    rep.info(f'{verdict}  (FAIL {len(rep.fails)}건, WARN {len(rep.warns)}건)')
    if verdict == 'PASS':
        rep.info('8단계 눈 확인 후 ./map_add.sh apply')
    elif verdict == 'WARN':
        rep.info('WARN 항목을 눈 확인으로 점검한 뒤 ./map_add.sh apply --accept-warn')
    else:
        rep.info('적용하지 말 것. FAIL 항목 원인을 해결한 뒤 다시 build')

    text = '\n'.join(rep.lines) + '\n'
    print(text)
    with open(os.path.join(work, 'report.txt'), 'w') as f:
        f.write(text)
    with open(os.path.join(work, 'verdict'), 'w') as f:
        f.write(verdict + '\n')
    sys.exit(0 if verdict != 'FAIL' else 2)


if __name__ == '__main__':
    main()
