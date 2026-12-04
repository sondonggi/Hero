# HERO AMR 사용 설명서

ROS 2 Humble 기반 HERO AMR 워크스페이스입니다. 이 문서는 기능을 **운용**과
**매핑**으로 나누어 설명합니다.

- 운용 → 기존 지도를 이용해 위치추정, 목적지 주행, 호출벨 및 로봇팔 연동
- 매핑 → 장소가 바뀌었을 때 LiDAR 데이터를 녹화하고 새 3D/2D 지도를 생성·적용

> 작업공간 기준 경로: `/home/son/amr_ws`

------------------------------------------------------------------------------------------------------
# 1. 운용

## 1.1 운용 시작

```bash
cd /home/son/amr_ws
./run_amr.sh
```

`run_amr.sh`가 ROS 2와 `install/setup.bash`를 자동으로 불러온 뒤 HMI와 전체
로봇 스택을 실행합니다.

SSH 환경에 `DISPLAY`가 없으면 VNC 데스크톱 `:2`를 자동으로 준비합니다.

- TigerVNC 사용 시 → `<로봇 IP>:5902`
- Qt VNC 폴백 사용 시 → `<로봇 IP>:5900`

종료:

```bash
Ctrl+C
```
------------------------------------------------------------------------------------------------------
## 1.2 운용 전 확인

```bash
# 모터 장치
ls -l /dev/ttymotor

# LiDAR 통신용 로봇 IP
ip addr

# 빌드 결과
test -f /home/son/amr_ws/install/setup.bash && echo "install OK"
```

기본 네트워크:

- 로봇 PC → `192.168.1.5`
- Livox MID-360 → 설정 파일에 지정된 LiDAR IP
------------------------------------------------------------------------------------------------------

## 1.3 운용 순서

1. `./run_amr.sh`를 실행합니다.
2. HMI와 센서·모터·Nav2 노드가 올라올 때까지 기다립니다.
3. 처음 시작하거나 장소가 바뀌었다면 HMI에서 **시작 위치 설정**을 수행합니다.
4. HMI의 목적지 버튼을 눌러 주행시킵니다.
5. 일반 주행 중단은 **이동 취소**, 즉시 정지는 **비상정지**를 사용합니다.
6. 지도나 목적지 설정을 변경했다면 스택을 종료한 뒤 다시 실행합니다.

## 1.4 운용에 사용하는 파일

### 시작 및 화면

- `run_amr.sh` → HMI 표시 환경 구성, 기존 AMR 프로세스 정리, 전체 운용 시작
- `src/amr_hmi/launch/amr_hmi.launch.py` → PyQt5 HMI 노드 실행
- `src/amr_hmi/amr_hmi/main.py` → 지도 표시, 목적지 선택, 비상정지, 상태 표시
- `scripts/jetson_performance.sh` → `HERO_JETSON_PERF=1`일 때 Jetson 성능 모드 적용

### 전체 로봇 실행

- `src/hero/launch/amr_bringup.launch.py` → 로봇 스택과 호출벨을 한 번에 시작
- `src/hero/launch/hrs_robot.launch.py` → 모터, LiDAR, FAST-LIO, 위치추정, Nav2 실행
- `src/hero/urdf/amr_robot_inwheel.xacro` → 로봇 링크와 센서 장착 위치 정의
- `src/hero/urdf/include/*.xacro` → 바퀴, 캐스터, LiDAR, IMU 세부 모델 정의
- `src/hero/meshes/` → URDF 시각화에 필요한 바퀴·LiDAR 3D 모델

### 지도와 위치추정

- `src/hero/maps/map/scans.pcd` → NDT 위치추정에 사용하는 3D 포인트클라우드 지도
- `src/hero/maps/map/my_map.pgm` → HMI와 Nav2가 표시하는 2D 점유 지도 이미지
- `src/hero/maps/map/my_map.yaml` → 2D 지도의 해상도, 원점, 이미지 경로 정의
- `src/hero/src/pcd_relocalization_node.cpp` → 현재 LiDAR 스캔을 3D 지도와 정합
- `src/hero/config/fastlio_mid360.yaml` → MID-360 기반 FAST-LIO 파라미터
- `src/hero/config/pointcloud_to_laserscan.yaml` → 3D 포인트를 Nav2용 `/scan`으로 변환

### 주행과 목적지

- `src/hero/config/nav2_params.yaml` → Nav2 controller, costmap, 속도 및 안전 파라미터
- `src/hero/config/local_graph.json` → 목적지 좌표와 목적지 사이 연결 경로 정의
- `src/hero/scripts/scripts/navi.py` → 목적지 이름을 경로로 변환해 Nav2에 전달
- `src/hero/scripts/scripts/front_obstacle_stop.py` → 전방 장애물 감지 시 모터 명령 차단
- `src/pointcloud_to_laserscan/` → LiDAR 포인트클라우드를 2D LaserScan으로 변환

### 하드웨어

- `src/livox_ros_driver2/` → Livox MID-360 데이터와 IMU 수신
- `src/livox_ros_driver2/config/MID360_config.json` → LiDAR IP와 UDP 통신 설정
- `src/FAST_LIO/` → LiDAR와 IMU를 이용해 실시간 오도메트리 계산
- `src/md/` → 모터 제어 및 휠 오도메트리 발행
- `src/serial-ros2/` → 모터 컨트롤러 시리얼 통신
- `scripts/99-amr-tty.rules` → 모터 시리얼 장치를 `/dev/ttymotor`로 고정

### 호출벨과 로봇팔

- `src/bell_call/config/bell_map.yaml` → 호출벨 ID를 목적지 이름으로 연결
- `src/bell_call/bell_call/bell_driver_node.py` → RF 호출벨 데이터 수신
- `src/bell_call/bell_call/call_manager_node.py` → 호출 순서와 복귀 동작 관리
- `src/hero/config/robot_arm_tcp.yaml` → 로봇팔 TCP 주소와 타임아웃 설정
- `src/hero/scripts/robot_arm_bridge.py` → ROS 서비스와 로봇팔 TCP 통신 연결
- `src/hero/scripts/hero_robot_tcp_server.py` → 실제 TCP 서버와 프로토콜 처리
- `src/hero/config/robot_arm_io.yaml` → 로봇팔 하드와이어 I/O 채널 매핑과 타이밍
- `src/hero/scripts/crevis_io.py` → Crevis 원격 I/O Modbus TCP 라이브러리
- `src/hero/scripts/crevis_io_test.py` → 원격 I/O 배선 점검 CLI
- `src/hero/scripts/arm_startup.py` → 로봇팔 자동 모드 전환 + 프로그램 시작 시퀀스
- `src/hero/scripts/arm_io_node.py` → 위 시퀀스를 백그라운드로 돌리는 ROS 노드

### 로봇팔 하드와이어 I/O

AMR은 Crevis GL-9089 원격 I/O(192.168.1.31, Modbus TCP)로 로봇팔 컨트롤러의
CI/CO 단자와 연결됩니다. 신호 방향은 로봇 기준과 AMR 기준이 반대입니다.

| 로봇 신호 | 의미 | AMR 쪽 | 기본 채널 |
|---|---|---|---|
| CI0 | 수동/자동 전환 (펄스 토글) | DO (GT-225F) | CH0 |
| CI1 | 메인 프로그램 시작 (레벨 유지) | DO (GT-225F) | CH1 |
| CO0 | 오류 보고 | DI (GT-12DF) | CH0 |
| CO1 | 로봇 부팅 완료 | DI (GT-12DF) | CH1 |
| CO2 | 프로그램 실행 중 | DI (GT-12DF) | CH2 |
| CO3 | 수동 모드 (자동이면 OFF) | DI (GT-12DF) | CH3 |

`arm_io_node`는 `hrs_robot.launch.py`와 함께 자동으로 뜨며, CO1이 ON될 때까지
기다렸다가 CO3가 ON일 때만 CI0 펄스를 보내고(토글이라 무조건 쏘면 자동→수동으로
뒤집힘), CO3가 OFF로 떨어진 걸 확인한 뒤 CI1을 올려 CO2 ON을 확인합니다.
이미 자동 모드에 프로그램이 돌고 있으면 아무것도 하지 않습니다.

```bash
# 현재 CO/CI 상태 확인
ros2 run hero arm_startup.py --status

# 출력을 구동하지 않고 시퀀스 판정만
ros2 run hero arm_startup.py --dry-run

# 노드 상태 / 재시도 / 프로그램 중지
ros2 topic echo /arm_io/state --qos-durability transient_local
ros2 service call /arm_io/start_sequence std_srvs/srv/Trigger
ros2 service call /arm_io/stop_program std_srvs/srv/Trigger

# 노드 없이 기동 (배선 점검 중일 때)
./run_amr.sh arm_io_enabled:=false
```

배선을 바꿨다면 `robot_arm_io.yaml`의 채널 번호만 고치면 되고 재빌드는 필요
없습니다. 실제 배선은 `ros2 run hero crevis_io_test.py di --watch`로 로봇 쪽
CO를 하나씩 켜 보며 확인할 수 있습니다.

## 1.5 주요 운용 토픽

- `/goal_node` → HMI가 `navi.py`에 목적지 이름 전달
- `/navigation_cancel` → 현재 주행 취소
- `/emergency_stop` → 비상정지 상태 전달
- `/navigation_state` → `idle`, `navigating`, `arrived`, `failed` 등 주행 상태
- `/current_goal` → 현재 목적지
- `/initialpose` → 지도상 초기 위치 설정
- `/ndt_match_score` → 3D 지도 정합 점수, 낮을수록 양호

------------------------------------------------------------------------------------------------------

# 2. 매핑

권장 방식은 **현장 rosbag 녹화 → GLIM 오프라인 처리 → 지도 검증 → 적용**입니다.
Jetson에서 실시간 GLIM을 돌리면 프레임이 누락될 수 있으므로, 녹화와 무거운
지도 생성을 분리합니다.

## 2.1 매핑에 사용하는 파일

- `MAPPING.md` → 현장용 축약 매핑 명령 모음
- `src/hero/scripts/install_glim.sh` → GLIM과 CUDA 관련 시스템 패키지 설치
- `src/hero/scripts/install_glim_from_source.sh` → ABI가 맞는 GLIM 소스 빌드
- `src/hero/scripts/setup_glim_config.sh` → `~/glim_config`에 MID-360 설정 생성
- `src/hero/scripts/record_map_bag.sh` → LiDAR와 IMU 토픽을 rosbag으로 녹화
- `src/hero/scripts/glim_offline_map.sh` → rosbag을 처리해 최종 3D/2D 지도 생성
- `src/hero/scripts/check_glim_map.py` → 생성된 GLIM 궤적과 맵 품질 검사
- `src/hero/scripts/glim_traj_densify.py` → 최적화 궤적에 원본 스캔을 누적해 맵 고밀도화
- `src/hero/scripts/pcd_to_2dmap.py` → `scans.pcd`를 Nav2용 PGM/YAML로 변환
- `src/hero/config/glim/` → MID-360 및 Jetson CPU용 GLIM 설정
- `src/glim/` → GLIM 핵심 SLAM 라이브러리
- `src/glim_ros2/` → GLIM ROS 2 노드와 rosbag 처리기
- `src/glim_ext/` → 루프 클로저 등 GLIM 확장 모듈
- `src/hero/maps/map_new/` → 새 지도를 기존 지도와 분리해 생성하는 임시 위치
- `src/hero/maps/map/` → `run_amr.sh`가 실제로 사용하는 현재 운영 지도

## 2.2 Step 0 — GLIM 설치 및 설정

최초 한 번만 실행합니다. 인터넷과 `sudo` 권한이 필요하며 빌드에 수십 분이
걸릴 수 있습니다.

```bash
cd /home/son/amr_ws

# GLIM 시스템 의존성 설치
bash src/hero/scripts/install_glim.sh

# 현재 GTSAM ABI에 맞춰 로컬 소스 빌드
bash src/hero/scripts/install_glim_from_source.sh

# 현재 사용자 홈의 ~/glim_config 생성
source /opt/ros/humble/setup.bash
source install/setup.bash
bash src/hero/scripts/setup_glim_config.sh
```

설치 확인:

```bash
source /opt/ros/humble/setup.bash
source /home/son/amr_ws/install/setup.bash

ros2 pkg prefix glim
ros2 pkg prefix glim_ros
test -f ~/glim_config/config.json && echo "GLIM config OK"
```

## 2.3 Step 1 — 기존 운용 정지

매핑 중에는 `run_amr.sh`와 별도의 Livox 드라이버를 동시에 실행하면 안 됩니다.

```bash
# run_amr.sh를 실행한 터미널에서
Ctrl+C
```

남은 프로세스 확인:

```bash
pgrep -af "livox|fastlio|glim|md_robot"
```

## 2.4 Step 2 — 현장 데이터 녹화

세 개의 터미널을 사용합니다.

### 터미널 1: LiDAR·IMU rosbag 녹화

```bash
cd /home/son/amr_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
bash src/hero/scripts/record_map_bag.sh
```

### 터미널 2: 모터 실행

```bash
cd /home/son/amr_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch md md_robot_node.launch.xml
```

### 터미널 3: 키보드 조종

```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

주행 요령:

1. 출발점과 종료점을 가능하면 같게 하여 루프를 만듭니다.
2. 급회전·급가속을 피하고 현장을 천천히 한 바퀴 주행합니다.
3. 복도 교차점과 특징이 적은 공간은 여러 방향에서 다시 통과합니다.
4. 주행이 끝나면 **터미널 1에서 `Ctrl+C`**를 눌러 녹화를 종료합니다.

녹화 결과:

```text
/home/son/map_bags/map_YYYYmmdd_HHMMSS/
```

## 2.5 Step 3 — 새 지도 생성

방금 녹화한 bag이 맞는지 날짜와 경로를 반드시 확인합니다.

```bash
cd /home/son/amr_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

BAG=$(ls -dt /home/son/map_bags/*/ | head -1)
echo "사용할 bag: $BAG"

bash src/hero/scripts/glim_offline_map.sh \
  "$BAG" \
  src/hero/maps/map_new/scans.pcd
```

`==> 완료.`가 출력될 때까지 중단하지 않습니다. 성공하면 다음 세 파일이
생성됩니다.

```bash
ls -lh \
  src/hero/maps/map_new/scans.pcd \
  src/hero/maps/map_new/my_map.pgm \
  src/hero/maps/map_new/my_map.yaml
```

각 파일의 용도:

- `map_new/scans.pcd` → NDT 위치추정용 새 3D 지도
- `map_new/my_map.pgm` → HMI와 Nav2용 새 2D 지도 이미지
- `map_new/my_map.yaml` → 새 2D 지도의 해상도와 원점

## 2.6 Step 4 — 새 지도 적용

기존 지도는 삭제하지 않고 시간 이름으로 백업합니다.

```bash
cd /home/son/amr_ws/src/hero/maps

cp -r map "map_backup_$(date +%Y%m%d_%H%M)"
cp -f map_new/scans.pcd map_new/my_map.pgm map_new/my_map.yaml map/

# 이전 장소의 저장 위치를 새 지도에 사용하지 않도록 초기화
rm -f /home/son/.hero/last_pose.txt
```

지도 적용에는 재빌드가 필요하지 않지만, 지도는 시작 시 한 번 로드되므로
`run_amr.sh`를 반드시 다시 시작해야 합니다.

```bash
cd /home/son/amr_ws
./run_amr.sh
```

## 2.7 Step 5 — 새 지도 검증

1. HMI에서 매핑을 시작했던 위치에 **시작 위치 설정**을 수행합니다.
2. LiDAR 포인트가 지도 벽에 겹치는지 확인합니다.
3. 로봇을 회전시켜도 지도와 포인트가 크게 흔들리지 않는지 확인합니다.
4. NDT 점수를 확인합니다.

```bash
source /opt/ros/humble/setup.bash
source /home/son/amr_ws/install/setup.bash
ros2 topic echo /ndt_match_score
```

일반적으로 점수가 낮을수록 좋으며, 현장 기준으로 약 `0.5` 미만이면 양호한
상태로 판단합니다.

새 장소에서는 기존 `local_graph.json`의 좌표를 그대로 사용할 수 없습니다.
HMI 관리 화면에서 목적지와 경로를 새 지도 기준으로 다시 등록해야 합니다.

------------------------------------------------------------------------------------------------------
## 2.8 문제 발생 시 기존 지도 복구

```bash
cd /home/son/amr_ws/src/hero/maps
ls -d map_backup_*
```

복원할 백업 이름을 선택한 뒤:

```bash
cp -f \
  map_backup_<날짜시각>/scans.pcd \
  map_backup_<날짜시각>/my_map.pgm \
  map_backup_<날짜시각>/my_map.yaml \
  map/

rm -f /home/son/.hero/last_pose.txt
cd /home/son/amr_ws
./run_amr.sh
```

---

# 3. 빠른 FAST-LIO 매핑

루프 클로저가 필요 없는 작은 공간에서는 FAST-LIO로 직접 PCD를 만들 수 있습니다.
대형 공간이나 긴 복도는 드리프트가 누적될 수 있으므로 GLIM 방식을 권장합니다.

```bash
cd /home/son/amr_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch hero mapping.launch.py rviz:=false
```

현장을 주행한 뒤 `Ctrl+C`로 종료하면 다음 위치에 저장됩니다.

```text
/home/son/amr_ws/src/FAST_LIO/PCD/scans.pcd
```

2D 지도 생성:

```bash
cd /home/son/amr_ws
python3 src/hero/scripts/pcd_to_2dmap.py \
  src/FAST_LIO/PCD/scans.pcd \
  src/hero/maps/map_new
```

이후 적용과 검증은 GLIM 절차의 **Step 4~5**와 같습니다.

---

# 4. 빌드 및 유지보수

전체 빌드:

```bash
cd /home/son/amr_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

운용 패키지만 빌드:

```bash
colcon build --symlink-install \
  --packages-select hero amr_hmi bell_call fast_lio livox_ros_driver2 \
  md serial pointcloud_to_laserscan \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

GLIM만 빌드:

```bash
colcon build --packages-select glim glim_ros glim_ext \
  --cmake-args -DBUILD_WITH_MARCH_NATIVE=OFF
```

비운용 파일 보관:

- `src/_unused/` → 운용 및 매핑에서 사용하지 않는 과거 지도·시험·진단 파일
- `src/_unused/COLCON_IGNORE` → colcon이 보관 폴더를 패키지로 검색하지 않도록 차단
- 파일이 필요해지면 `src/_unused/README.md`를 확인하고 원래 경로로 복원

> 현재 워크스페이스는 `--symlink-install` 구조입니다. `install/`이 `src/`와
> `build/`의 파일을 가리키므로, `src/` 또는 `build/`를 임의로 삭제하면
> `run_amr.sh` 실행이 깨질 수 있습니다.
------------------------------------------------------------------------------------------------------