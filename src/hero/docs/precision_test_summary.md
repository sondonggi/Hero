# HERO 정밀도 테스트 요약

## 목적

최종 목표는 로봇이 지정된 도착점에 `10 mm / 1 deg` 이내로 반복 도착하는 것이다. 이번 테스트들은 현재 `Livox MID-360 + FAST-LIO2 + PCD NDT relocalization + Nav2(DWB)` 구조에서 병목이 SLAM인지, Nav2인지, 마지막 정밀 접근인지 분리하기 위해 진행했다.

운영 코드인 `navi.py`는 건드리지 않고, 실험은 `nav2_repeatability_test.py`, `precision_align.py`, `tf_stationary_logger.py`, `analyze_nav2_repeatability_csv.py` 중심으로 수행했다.

## 현재 결론

- 3D LiDAR SLAM 구조는 전역 위치추정과 Nav2 주행용으로 유지하는 것이 맞다.
- `10 mm / 1 deg` 정밀 도착을 Nav2만으로 해결하는 방향은 맞지 않다.
- Nav2/DWB는 목표 근처까지 보내는 역할에는 안정적이다. 여러 반복 테스트에서 Nav2 자체 성공률은 대부분 `10/10` 또는 `5/5`였다.
- 정지 상태 localization 흔들림은 mm급이므로, 정지 노이즈만으로 cm급 최종 오차를 설명하기 어렵다.
- 마지막 정밀도 병목은 주로 최종 접근 기하, diff-drive 측방 오차, 저속 구동 deadband, 회전 중 `base_link` 추정 오차에 있다.
- 가장 유망한 구조는 `Nav2 -> pre-goal -> final straight approach -> precision_align`이다.
- 단, 현재 반복성은 아직 1cm급으로 안정적이지 않다.
- 도착지점별 submap 또는 로컬 기준물은 다음 단계에서 검토할 가치가 크다.

## 테스트 기준

- 위치 기준: `err_xy_m <= 0.01`
- 자세 기준: `abs(err_yaw_deg) <= 1.0`
- 정밀 보정 기준: `align_success=1`, `align_status=succeeded`
- 주요 비교 지표: Nav2 성공률, `precision_align` 성공률, 10mm/1도 통과율, `align_status=timeout` 또는 `abort_distance`, 정지/회전 중 TF 흔들림

## 1. 정지 localization 안정성

정지 상태에서 `map -> base_link`, `odom -> base_link`, `map -> odom`을 약 60초 기록했다.

초기 정지 테스트:

- `map -> base_link` x 표준편차: 약 `1.0~1.2 mm`
- `map -> base_link` y 표준편차: 약 `1.6~1.8 mm`
- yaw 표준편차: 약 `0.015~0.016 deg`
- `odom -> base_link`, `map -> odom`도 mm급 안정성

해석:

- 정지 상태 TF 흔들림은 충분히 작다.
- 반복 도착에서 나온 `20~50 mm` 오차를 정지 localization noise 탓으로 보기는 어렵다.
- RViz에서 보이는 미세 움직임은 시각적으로 과장되어 보일 수 있으므로 CSV/로거로 계측하는 것이 더 신뢰할 수 있다.

## 2. Nav2/DWB 단독 성능

Nav2/DWB는 목표 근처까지 이동하는 용도로는 안정적이었다.

관찰 결과:

- Nav2 성공률은 반복 테스트에서 대체로 `10/10`
- DWB 단독 최종 오차는 대략 위치 `5~8 cm`, yaw `3~5 deg` 수준
- Nav2의 goal tolerance와 costmap resolution 특성상 `10 mm / 1 deg` 도착을 직접 기대하기 어렵다.

해석:

- Nav2는 전역 주행과 근접 도착 역할로 사용한다.
- 1cm급 최종 정렬은 별도 저속 제어 레이어가 필요하다.

## 3. 접근 yaw와 측방 오차 테스트

초기 A/B 왕복 테스트는 목표 yaw와 실제 접근 방향이 맞지 않았다. 로봇은 Y축 방향으로 이동하지만 최종 yaw는 0도로 두었기 때문에, 목표 기준 Y 오차가 diff-drive 로봇의 측방 오차가 되었다.

접근 yaw 자동 계산과 shim 비활성화 테스트:

- `approach_yaw_no_shim`
- Nav2 성공: `10/10`
- 10mm/1도 통과: `1/10`
- 평균 위치 오차: 약 `31.6 mm`
- yaw 평균 오차: 약 `0.106 deg`
- precision align 성공: `2/10`

고정 yaw 0도, shim 비활성화 비교:

- `fixed_yaw0_no_shim`
- Nav2 성공: `10/10`
- 10mm/1도 통과: `0/10`
- 평균 위치 오차: 약 `39.8 mm`
- yaw 평균 오차: 약 `0.049 deg`
- precision align 성공: `1/10`

해석:

- 접근 방향에 yaw를 맞추면 평균 위치 오차는 줄었다.
- 하지만 측방 오차가 남아 있으면 shim 없이 1cm 안으로 안정적으로 들어가기 어렵다.
- yaw는 대부분 충분히 좋았고, 주된 실패 원인은 위치 오차였다.

## 4. Lateral shim 테스트

측방 오차를 줄이기 위해 lateral shim을 켠 테스트를 수행했다.

결과:

- Nav2 성공: `10/10`
- 10mm/1도 통과: `0/10`
- 평균 위치 오차: 약 `34.1 mm`
- 평균 yaw 오차: 약 `17.5 deg`
- 최대 yaw 오차: 약 `81.8 deg`
- precision align: `timeout 10/10`

해석:

- lateral shim은 현재 제어 방식에서는 실패 방향이다.
- 측방 보정을 하려다 yaw 안정성이 크게 깨졌다.
- 운영 방향으로는 shim을 쓰기보다, 처음부터 최종 목표선 위로 들어오게 하는 pre-goal/final approach 구조가 더 적합하다.

## 5. Pre-goal 단발 테스트

도착점 뒤쪽 pre-goal에서 출발해 final goal로 직진 접근하는 구조를 검증했다.

B점 단발:

- final: `(-0.7, -4.0, -90 deg)`
- pre-goal: `(-0.7, -3.6, -90 deg)`
- Nav2 성공: `1/1`
- precision align 성공: `1/1`
- 최종 위치 오차: `3.48 mm`
- 최종 yaw 오차: `0.011 deg`
- align 종료 시 오차: `3.14 mm / 0.008 deg`

A점 단발:

- final: `(-0.7, 0.0, 90 deg)`
- pre-goal: `(-0.7, -0.4, 90 deg)`
- Nav2 성공: `1/1`
- precision align: `timeout`
- 최종 위치 오차: `14.95 mm`
- 최종 yaw 오차: `0.023 deg`
- align 종료 시 오차: `12.94 mm / 0.019 deg`
- 10mm 이내로 순간 진입한 기록은 있었으나 settle 후 다시 벗어남

해석:

- B점 단발 결과는 pre-goal 구조가 매우 유망하다는 증거다.
- A점은 거의 성공에 가까웠지만 1cm 기준에는 부족했다.
- A점에서 남은 1.3~1.5cm 오차는 목표선/저속 deadband/실제 기준점 오차 가능성이 있다.

## 6. Pre-goal 반복 테스트

A/B 각각 5회 반복 테스트를 수행했다.

전체 A/B 10회:

- Nav2 성공: `10/10`
- precision align 성공: `2/10`
- 10mm/1도 최종 통과: `2/10`
- 평균 위치 오차: `27.4 mm`
- yaw 평균 오차: `-0.034 deg`
- align timeout: `8/10`

A점 5회:

- Nav2 성공: `5/5`
- precision align 성공: `2/5`
- 10mm/1도 통과: `2/5`
- 위치 오차 평균: `34.2 mm`
- 위치 오차 범위: `4.5~56.0 mm`
- yaw 오차는 모두 약 `0.2 deg` 이내
- 성공 trial: `4.49 mm / 0.033 deg`, `7.51 mm / 0.192 deg`

B점 5회:

- Nav2 성공: `5/5`
- precision align 성공: `0/5`
- 10mm/1도 통과: `0/5`
- 위치 오차 평균: `20.5 mm`
- 위치 오차 범위: `12.9~28.6 mm`
- yaw 오차는 모두 약 `0.32 deg` 이내

해석:

- pre-goal 구조는 방향이 맞지만 반복성은 아직 부족하다.
- yaw는 거의 완벽하게 맞으므로, 실패 원인은 yaw가 아니라 최종 직진선 기준 위치 오차다.
- final line에 올라타는 초기 조건이 반복마다 달라지는 것이 핵심 병목이다.

## 7. 회전 중 TF wobble 테스트

정지 상태는 mm급이었지만, 제자리 회전 중 `base_link`가 원을 그리는 현상이 확인되었다.

초기 회전 테스트:

- `map -> base_link` x std: `21.7 mm`
- `map -> base_link` y std: `19.7 mm`
- 추정 반지름 평균: `26.8 mm`
- 최대 반지름: `68.4 mm`

`map -> mid360_link`:

- 추정 반지름 평균: 약 `199 mm`
- 최대 반지름: 약 `281 mm`

해석:

- `mid360_link`가 약 20cm 반지름으로 도는 것은 LiDAR가 회전 중심에서 떨어져 있으므로 자연스럽다.
- 하지만 보정된 `base_link`도 평균 2~3cm 원을 그리는 것은 정밀 도착에 영향을 줄 수 있다.
- 회전이 들어갈 때 위치가 cm급으로 흔들리면, final align이 1cm 근처에서 timeout 나는 현상과 연결된다.

## 8. NDT 강도 조정과 보수적 설정

처음에는 NDT를 더 강하게 해서 회전 중 흔들림을 잡을 수 있는지 검토했다. 그러나 NDT를 강하게 할수록 map과 LiDAR가 더 뒤틀려 보이는 현상이 있었다.

해석:

- 이 문제는 단순히 NDT 보정이 약해서 생기는 문제가 아니다.
- 잘못된 scan-to-map 정합을 강하게 반영하면 오히려 `map->odom`이 더 흔들릴 수 있다.
- 따라서 보수적 NDT 설정으로 전환했다.

현재 보수적 기본값:

- `match_frequency`: `2.0`
- `ndt_smoothing_alpha`: `0.1`
- `ndt_score_threshold`: `0.8`
- `max_correction_trans`: `0.03`
- `max_correction_yaw_deg`: `1.0`
- `correction_duration`: `0.5`
- `scan_range_min`: `1.0`
- `scan_range_max`: `15.0`
- `scan_z_min/max`: `-0.2~1.2`
- `map_z_min/max`: `-0.2~1.2`

보수적 NDT 후 회전:

- 기존 `map -> base_link` 평균 반지름: `26.8 mm`
- 보수적 설정 후 평균 반지름: `21.4 mm`
- `map -> odom` 평균 반지름: `6.6 mm`
- `map -> odom` 최대 반지름: `11.5 mm`

해석:

- 보수적 NDT는 약간 개선했지만, `base_link` 회전 wobble을 1cm 이하로 만들지는 못했다.
- `map -> odom`은 비교적 안정적이므로, 주 원인은 NDT 보정보다 `odom -> base_link` 쪽이다.

## 9. `imu_to_base` 스윕과 FAST-LIO 원본 확인

`imu_to_base_x/y` 후보를 바꿔가며 회전 중 `odom -> base_link` 반지름을 비교했다.

기준 `x=-0.20, y=-0.03`:

- 반지름 평균: `21.4 mm`
- 최대: `48.1 mm`

후보 `x=-0.18, y=-0.03`:

- 반지름 평균: `20.0 mm`
- 최대: `50.7 mm`

후보 `x=-0.18, y=0.00`:

- 반지름 평균: `20.5 mm`
- 최대: `87.3 mm`

후보 `x=-0.16, y=0.00`:

- 반지름 평균: `22.7 mm`
- 최대: `55.5 mm`

해석:

- `x=-0.18, y=-0.03`이 약간 좋았지만 개선폭은 작다.
- 단순한 `imu_to_base_x/y` offset 조정만으로 해결될 문제는 아니다.

FAST-LIO 원본 `/Odometry` 회전 기록:

- frame: `camera_init -> body`
- 시간: 약 `43.3 s`
- yaw 회전량: 약 `1047 deg`
- x std: `153 mm`
- y std: `142 mm`
- 원 반지름 평균: `207.8 mm`
- bbox 대각선: 약 `64.9 cm`

해석:

- FAST-LIO의 body 원점이 LiDAR 근처라면 약 20cm 원운동은 자연스럽다.
- 그 다음 `imu_to_base` 변환으로 회전 중심인 `base_link` 원운동이 사라져야 한다.
- 현재는 변환 후에도 약 2cm 원이 남아 있으므로, FAST-LIO body 기준점, 실제 회전 중심, URDF/외부 파라미터 사이에 잔차가 남아 있다.

## 10. 보수적 NDT 상태 final approach 반복

보수적 NDT 설정과 현재 `imu_to_base_x=-0.16`, `imu_to_base_y=0.00` 조건으로 A/B final approach 반복을 다시 수행했다.

A conservative 5회:

- Nav2 성공: `5/5`
- precision align 성공: `1/5`
- 10mm/1도 최종 통과: `0/5`
- `err_xy_m` 평균: `24.3 mm`
- `err_xy_m` 범위: `18.7~33.4 mm`
- `align_status`: timeout `4/5`, succeeded `1/5`
- 성공 trial의 `align_final_err_xy`: `8.08 mm`

B conservative 5회:

- Nav2 성공: `5/5`
- precision align 성공: `4/5`
- 10mm/1도 최종 통과: `1/5`
- `err_xy_m` 평균: `17.2 mm`
- `err_xy_m` 범위: `7.0~37.2 mm`
- `align_status`: succeeded `4/5`, abort_distance `1/5`
- 성공 trial들의 `align_final_err_xy`: 대체로 `7~9 mm`

A/B conservative 합산:

- Nav2 성공: `10/10`
- precision align 성공: `5/10`
- 10mm/1도 최종 통과: `1/10`
- `err_xy_m` 평균: `20.7 mm`
- `align_status`: timeout `4`, succeeded `5`, abort_distance `1`

해석:

- B점은 정밀 정렬 직후에는 1cm 안에 들어가는 능력이 보인다.
- 하지만 settle 후 다시 `10~15 mm`대로 밀리는 경우가 있다.
- A점은 여전히 대부분 timeout이며, `18~33 mm` 근처에서 수렴하지 못한다.
- 보수적 NDT만으로 1cm 반복성을 확보하지는 못했다.

## 전체 판단

현재까지의 테스트는 다음 결론을 뒷받침한다.

1. SLAM/NDT는 전역 위치추정과 Nav2 주행에는 충분히 쓸 수 있다.
2. Nav2/DWB는 목표 근처까지 안정적으로 보낸다.
3. 정지 localization 지터는 작다.
4. 문제는 최종 0.5m 이내에서 목표선 위에 얼마나 정확히 올라타는지, 회전 중 `base_link`가 얼마나 정확히 유지되는지, 저속 구동이 1cm 단위로 반응하는지에 있다.
5. `lateral shim`으로 측방 오차를 해결하는 방식은 현재 실패했다.
6. `pre-goal -> final straight approach`는 맞는 방향이지만, 반복성을 높이려면 추가 보정이 필요하다.
7. 도착지점 전용 submap, 로컬 기준물, 기구적 가이드, 또는 정밀 도킹용 별도 perception layer를 검토해야 한다.


## 관련 파일

- `src/hero/docs/precision_align_test.md`
- `src/hero/scripts/scripts/nav2_repeatability_test.py`
- `src/hero/scripts/scripts/precision_align.py`
- `src/hero/scripts/scripts/analyze_nav2_repeatability_csv.py`
- `src/hero/scripts/scripts/tf_stationary_logger.py`
- `src/hero/src/pcd_relocalization_node.cpp`
- `src/hero/launch/hrs_robot.launch.py`
