# 마커 없는 정밀 도착 검증 실행 가이드

이 문서는 마커를 설치할 수 없는 환경에서 `10 mm / 1 deg` 반복 도착 실패 원인을 하나씩 분리하기 위한 실행 절차다. 운영 코드 `navi.py`는 건드리지 않고 실험용 스크립트만 사용한다.

## 1. 기준 파라미터와 CSV 메타데이터 고정

모든 반복 테스트는 조건을 CSV에 남긴다.

```bash
ros2 run hero nav2_repeatability_test.py -- \
  -x -0.7 -y 0.0 --x2 -0.7 --y2 -4.0 --theta-deg 90 -n 20 \
  --experiment-id 2026-05-07_baseline \
  --trial-label baseline_5cm_conservative \
  --map-resolution-m 0.05 --costmap-resolution-m 0.05 \
  --ndt-resolution-m 0.8 --voxel-leaf-size-m 0.2 --scan-voxel-leaf-size-m 0.3 \
  --match-frequency-hz 2.0 --ndt-smoothing-alpha 0.1 \
  --max-correction-trans-m 0.03 --max-correction-yaw-deg 1.0 \
  --imu-to-base-x -0.22 --imu-to-base-y -0.03 \
  --use-precision-align --align-disable-lateral-shim \
  -o baseline.csv
```

분석:

```bash
ros2 run hero analyze_nav2_repeatability_csv.py -- baseline.csv
```

## 2. TF, 외부파라미터, 회전 중심 검증

제자리 회전 중 `map->base_link`, `odom->base_link`, `map->odom`의 원운동 반지름을 측정한다.

```bash
ros2 run hero tf_rotation_logger.py -- \
  --command-spin --angular-z 0.25 --duration 45 --hz 20 \
  -o tf_rotation.csv --summary-output tf_rotation_summary.csv
```

판단:

- `odom:base_link` 반지름이 10~20mm 이상이면 FAST-LIO body와 `base_link` 변환 또는 실제 회전 중심 문제가 크다.
- `map:odom`만 흔들리면 NDT correction 문제다.
- 회전 중에만 흔들리면 final approach에서 회전 동작을 줄여야 한다.

`imu_to_base_x/y` 후보 명령 생성:

```bash
ros2 run hero precision_experiment_matrix.py -- \
  --mode extrinsic -x -0.7 -y 0.0 --x2 -0.7 --y2 -4.0 \
  --theta-deg 90 --use-precision-align --output extrinsic_commands.sh
```

## 3. 저속 구동 deadband와 settle 측정

작은 `cmd_vel` 명령이 실제로 몇 mm 이동으로 재현되는지 측정한다.

```bash
ros2 run hero cmd_vel_response_test.py -- \
  --linear-values 0.005,0.01,0.015,0.02,0.03,0.04,0.05 \
  --angular-values 0.02,0.05,0.1,0.2,0.3 \
  --repeats 5 -o cmd_vel_response.csv
```

판단:

- 10mm 이하 이동 명령이 반복 재현되지 않으면 final controller보다 구동 보상, 최소 속도, pulse 제어가 우선이다.
- `post_stop_drift_xy_m`이 크면 align 성공 직후 settle에서 벗어나는 원인이 된다.

## 4. 2D map/costmap 해상도와 NDT sweep

Nav2 단계와 final 단계의 영향을 분리한다. 해상도별 명령 생성:

```bash
ros2 run hero precision_experiment_matrix.py -- \
  --mode map -x -0.7 -y 0.0 --x2 -0.7 --y2 -4.0 \
  --theta-deg 90 --map-resolutions 0.05,0.02,0.01 \
  --output map_resolution_commands.sh
```

NDT 조합별 명령 생성:

```bash
ros2 run hero precision_experiment_matrix.py -- \
  --mode ndt -x -0.7 -y 0.0 --x2 -0.7 --y2 -4.0 \
  --theta-deg 90 --use-precision-align \
  --ndt-resolutions 0.8,0.5 \
  --voxel-leaf-sizes 0.2,0.15 \
  --scan-voxel-leaf-sizes 0.3,0.2 \
  --ndt-smoothing-alphas 0.1,0.2 \
  --match-frequencies 1.0,2.0 \
  --output ndt_commands.sh
```

판단:

- Nav2 단독 오차만 줄고 `precision_align` 이후 오차가 유지되면 2D map 해상도는 주 원인이 아니다.
- NDT를 강하게 했을 때 회전 wobble이 커지면 제외한다.

## 5. Final approach 제어 비교

기존 `coupled` 외에 회전-직진 분리와 pulse 모드를 비교한다.

```bash
ros2 run hero nav2_repeatability_test.py -- \
  -x -0.7 -y 0.0 --x2 -0.7 --y2 -4.0 --theta-deg 90 -n 20 \
  --use-precision-align --align-disable-lateral-shim \
  --align-control-mode rotate_then_straight \
  --trial-label rotate_then_straight -o final_rotate_then_straight.csv
```

```bash
ros2 run hero nav2_repeatability_test.py -- \
  -x -0.7 -y 0.0 --x2 -0.7 --y2 -4.0 --theta-deg 90 -n 20 \
  --use-precision-align --align-control-mode pulse \
  --align-pulse-linear-vel 0.015 --align-pulse-duration 0.12 \
  --align-pulse-pause 0.18 --align-pulse-distance 0.03 \
  --trial-label pulse -o final_pulse.csv
```

판단:

- 회전 중 TF wobble이 크면 `rotate_then_straight` 또는 `pulse`가 유리해야 한다.
- pulse가 평균은 느려도 p95를 줄이면 운영 후보로 남긴다.

## 6. 자연 구조물 line segment localization

벽, 긴 설비 면, 문틀 등 1m 이상 선분을 `/scan`에서 추출한다.

```bash
ros2 run hero line_segment_localizer.py -- \
  --scan-topic /scan --min-length 1.0 --distance-threshold 0.03 \
  --output-segments goal_A_lines.json --output-csv goal_A_lines.csv
```

저장된 local line map과 현재 scan을 비교:

```bash
ros2 run hero line_segment_localizer.py -- \
  --scan-topic /scan --map-segments goal_A_lines.json
```

판단:

- 긴 벽 하나만 있으면 벽 방향 위치가 약하므로 confidence가 높아도 보정 축을 제한해야 한다.
- 서로 다른 방향 선분 2개 이상이 안정적으로 잡히면 final pose correction 후보가 된다.

## 7. Local submap 방식 비교

도착점 주변 1~3m PCD submap을 잘라 local ICP/GICP/NDT 후보 입력으로 사용한다.

```bash
ros2 run hero local_submap_tool.py crop \
  ~/amr_ws/src/hero/maps/map/scans.pcd goal_A_submap.pcd \
  --center-x -0.7 --center-y 0.0 --size-x 3.0 --size-y 3.0 \
  --min-z -0.2 --max-z 1.2
```

submap sanity check:

```bash
ros2 run hero local_submap_tool.py describe goal_A_submap.pcd
```

판단:

- local submap point 수가 충분하고 동적 물체/바닥 영향이 적으면 scan-to-submap 정합 후보로 올린다.
- line segment 방식보다 계산량은 크지만, 코너/설비 형상이 풍부하면 더 안정적일 수 있다.

## 최종 판정

각 조건은 A/B 각각 20회 이상 반복한다. 평균보다 `p95`, 최대값, `post_stop_drift`, 회전 radius를 우선 본다. 운영 후보는 단발 10mm가 아니라 p95가 10mm 근처까지 들어와야 한다.
