# HERO 로봇 내비게이션 시스템 가이드

Livox MID-360 3D LiDAR + FAST-LIO2 + NDT Relocalization 기반 자율주행 시스템

---

## 목차

1. [시스템 개요](#1-시스템-개요)
2. [하드웨어 구성](#2-하드웨어-구성)
3. [소프트웨어 아키텍처](#3-소프트웨어-아키텍처)
4. [사전 준비 (의존성 설치)](#4-사전-준비-의존성-설치)
5. [워크스페이스 빌드](#5-워크스페이스-빌드)
6. [Step 1: 3D 매핑](#6-step-1-3d-매핑)
7. [Step 2: PCD → 2D 맵 변환](#7-step-2-pcd--2d-맵-변환)
8. [Step 3: 맵 편집 (선택사항)](#8-step-3-맵-편집-선택사항)
9. [Step 4: 내비게이션 실행](#9-step-4-내비게이션-실행)
10. [RViz2 원격 시각화](#10-rviz2-원격-시각화)
11. [파일 구조](#11-파일-구조)
12. [TF 프레임 구조](#12-tf-프레임-구조)
13. [주요 토픽](#13-주요-토픽)
14. [파라미터 튜닝 가이드](#14-파라미터-튜닝-가이드)
15. [트러블슈팅](#15-트러블슈팅)

---

## 1. 시스템 개요

### 기존 시스템 (변경 전)
```
2D LiDAR → AMCL (파티클 필터) → Nav2
```
- 2D 라이다 기반 파티클 필터 위치추정
- 장시간 운용 시 파티클 분산으로 정확도 저하
- 유사한 환경(긴 복도 등)에서 위치 혼동 발생

### 현재 시스템 (변경 후)
```
Livox MID-360 (3D LiDAR + IMU)
    ├→ FAST-LIO2 (고정밀 3D 오도메트리)     → odom→base_link TF
    ├→ NDT Relocalization (3D 맵 매칭)       → map→odom TF (드리프트 보정)
    └→ PointCloud→LaserScan (2D 변환)        → Nav2 costmap용 /scan
Nav2 (경로계획 + 장애물회피)
    └→ map_server (2D 점유격자맵 서빙)
```
- 3D LiDAR+IMU 융합으로 고정밀 6DOF 오도메트리 (FAST-LIO2)
- 3D 포인트클라우드 맵과 NDT 매칭으로 드리프트 없는 글로벌 위치추정
- 장시간 운용에도 위치 정확도 유지

---

## 2. 하드웨어 구성

| 구성요소 | 모델 | 역할 |
|----------|------|------|
| 3D LiDAR | Livox MID-360 | 3D 포인트클라우드 + IMU 데이터 제공 |
| 모터 드라이버 | MD (시리얼 통신) | 양쪽 바퀴 구동 + 엔코더 피드백 |
| IMU (보조) | iAHRS | 외부 IMU (백업용) |
| 온보드 컴퓨터 | Jetson (Ubuntu 22.04 + ROS2 Humble) | 전체 시스템 실행 |

### LiDAR 장착 위치 (URDF 정의)

```
base_link 기준:
  - 전방(X): +0.18m (18cm 앞)
  - 좌우(Y): 0.0m (중앙)
  - 높이(Z): +0.26m (26cm 위)
```

이 값은 `urdf/include/lidar_sensor_f.xacro`에 정의되어 있습니다:
```xml
<joint name="mid360_joint" type="fixed">
  <origin rpy="0 0 0" xyz="0.18 0.0 0.26"/>
  <parent link="base_link"/>
  <child link="mid360_link"/>
</joint>
```

> **중요**: LiDAR 위치가 실제와 다르면 맵-스캔 정합이 안 됩니다.
> 실측 후 `xyz` 값을 정확하게 수정하세요.

---

## 3. 소프트웨어 아키텍처

### 노드 구성도

```
┌─────────────────────────────────────────────────────────┐
│                    hrs_robot.launch.py                    │
├─────────────────────────────────────────────────────────┤
│                                                          │
│  [livox_ros_driver2]  ──→  /livox/lidar (CustomMsg)     │
│         │                  /livox/imu                    │
│         ▼                                                │
│  [fastlio_mapping]    ──→  /cloud_registered             │
│         │                  /cloud_registered_body        │
│         │                  /Odometry                     │
│         ▼                                                │
│  [pcd_relocalization_node]                               │
│    ├─ 구독: /cloud_registered, /Odometry                 │
│    ├─ NDT 3D맵 매칭 (map→odom 보정)                     │
│    ├─ 발행 TF: map→odom, odom→base_link                 │
│    └─ 발행: /odom (nav_msgs/Odometry)                   │
│                                                          │
│  [pointcloud_to_laserscan_node]                          │
│    ├─ 구독: /cloud_registered_body                       │
│    └─ 발행: /scan (sensor_msgs/LaserScan)               │
│                                                          │
│  [map_server] ── /map (2D 점유격자맵)                    │
│  [lifecycle_manager_localization]                         │
│                                                          │
│  [Nav2 navigation stack] (티칭 경로 추종 전용)           │
│    └─ controller_server (Regulated Pure Pursuit)         │
│       * planner/bt_navigator 미사용:                     │
│         navi.py가 엣지 보간 Path를 FollowPath로 직접 전송│
│                                                          │
│  [md_robot_node] ── 모터 제어                            │
│  [odom_publisher] ── 휠 오도메트리 (/wheel/odom)         │
│  [robot_state_publisher] ── URDF TF                      │
│  (IMU: Livox MID-360 내장 IMU /livox/imu 사용)           │
└─────────────────────────────────────────────────────────┘
```

### 핵심 원리

1. **FAST-LIO2**: LiDAR 포인트클라우드 + IMU를 타이틀리 커플링하여 초당 10회 고정밀 오도메트리 생성. 드리프트가 매우 작음.
2. **NDT Relocalization**: 실시간 스캔을 사전 구축된 3D PCD 맵과 매칭. FAST-LIO2의 미세한 누적 드리프트를 주기적으로 보정.
3. **PointCloud→LaserScan**: 3D 포인트클라우드를 2D 레이저스캔으로 변환하여 Nav2 costmap에 제공.

---

## 4. 사전 준비 (의존성 설치)

### ROS2 패키지

```bash
sudo apt install -y \
  ros-humble-nav2-bringup \
  ros-humble-nav2-map-server \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-pcl-conversions \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-joint-state-publisher
```

### Python 패키지 (맵 변환용)

```bash
pip3 install numpy opencv-python pyyaml scipy
```

### Livox SDK2 + livox_ros_driver2

Livox MID-360 드라이버. `/home/son/ws_livox`에 이미 설치되어 있습니다.

```bash
# 이미 설치된 경우 빌드만 확인
cd /home/son/ws_livox
colcon build
```

### FAST-LIO2

`/home/son/amr_ws/src/FAST_LIO`에 위치합니다.

```bash
# 이미 클론된 경우
cd /home/son/amr_ws
colcon build --packages-select fast_lio
```

---

## 5. 워크스페이스 빌드

```bash
# 전체 빌드
cd /home/son/amr_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install

# 특정 패키지만 빌드 (수정 후)
colcon build --packages-select hero md --symlink-install
```

> **빌드 후 반드시 source 해야 합니다:**
> ```bash
> source /home/son/ws_livox/install/setup.bash
> source /home/son/amr_ws/install/setup.bash
> ```

---

## 6. Step 1: 3D 매핑

로봇을 직접 조종하며 환경의 3D 포인트클라우드 맵을 생성합니다.

### 6-1. 매핑 시작

```bash
# 터미널 1: 매핑 launch
source /home/son/ws_livox/install/setup.bash
source /home/son/amr_ws/install/setup.bash
ros2 launch hero mapping.launch.py rviz:=false
```

- `rviz:=false` → SSH 접속 시 (디스플레이 없는 환경)
- `rviz:=true` → 모니터가 연결된 경우 실시간 맵 확인 가능

### 6-2. 로봇 조종

```bash
# 터미널 2: 텔레오퍼레이션
source /home/son/amr_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**매핑 팁:**
- **천천히** 이동하세요 (최대 0.1~0.15 m/s 권장)
- 모든 영역을 빠짐없이 돌아다니세요
- 급격한 회전은 피하세요
- **반드시 출발 위치로 돌아오세요** (루프 클로저 효과)

### 6-3. 매핑 종료 및 PCD 저장

매핑이 끝나면 **Ctrl+C**로 mapping.launch.py를 종료합니다.

종료 시 자동으로 PCD 파일이 저장됩니다:
```
/home/son/amr_ws/src/FAST_LIO/PCD/scans.pcd
```

### 6-4. PCD 파일 복사

생성된 PCD를 hero 맵 폴더로 복사합니다:

```bash
cp /home/son/amr_ws/src/FAST_LIO/PCD/scans.pcd \
   /home/son/amr_ws/src/hero/maps/map/scans.pcd
```

> **주의**: 매핑할 때마다 `FAST_LIO/PCD/scans.pcd`가 덮어씌워집니다.
> 좋은 맵이 나왔으면 바로 복사하세요.

### PCD 파일이 생성되지 않는 경우

`config/fastlio_mid360.yaml`에서 다음을 확인하세요:
```yaml
pcd_save:
    pcd_save_en: true   # ← 반드시 true
    interval: -1         # ← -1은 종료 시 한 번 저장
```

또한 `FAST_LIO/src/laserMapping.cpp`에서 PCD 저장 코드가 주석 처리되어 있지 않은지 확인하세요.

---

## 6-B. (대안) GLIM 루프 클로저 매핑 — 큰 공간 권장

### 언제 쓰나

FAST-LIO2는 **루프 클로저(loop closure)가 없는** 순수 LIO 오도메트리입니다.
주행 거리가 길어지면 드리프트가 누적되어, 출발점에 돌아와도 맵이 닫히지 않고
**벽이 두 겹으로 보이거나 전체가 휘어지는** 현상이 생깁니다(대략 수십 m 이상 공간).

[GLIM](https://github.com/koide3/glim)은 GPU 가속 LiDAR-IMU SLAM으로,
ScanContext 기반 루프 클로저 + 글로벌 팩터그래프 최적화로 일관된 맵을 만듭니다.
Jetson Orin + ROS2 Humble + Livox MID-360 공식 지원.

> 런타임 내비게이션(`hrs_robot.launch.py`)은 **그대로** 둡니다. GLIM은 매핑 단계만
> 대체하고, 최종 산출물 `scans.pcd`만 더 깨끗하게 만드는 것이 목적입니다.

### 6-B-1. 설치 (최초 1회)

```bash
# GLIM(PPA, CUDA 12.6, Humble) 설치 — sudo/인터넷 필요
bash src/hero/scripts/install_glim.sh

# (권장) 자동 루프 클로저용 glim_ext 빌드
cd ~/amr_ws/src && git clone https://github.com/koide3/glim_ext
cd ~/amr_ws && colcon build --packages-select glim_ext

# GLIM 설정 디렉토리 생성(~/glim_config): 기본 설정 + MID-360 오버라이드
bash src/hero/scripts/setup_glim_config.sh
```

오버라이드 파일(`hero/config/glim/`):

| 파일 | 내용 |
|------|------|
| `config_ros.json` | 입력 토픽(`/livox/lidar` PointCloud2, `/livox/imu`), ScanContext 확장 등록 |
| `config_sensors.json` | LiDAR↔IMU 외부파라미터(`T_lidar_imu`), IMU 노이즈 |

> **주의 1 (입력 포맷)**: FAST-LIO는 Livox `xfer_format=1`(CustomMsg)을 쓰지만
> **GLIM은 PointCloud2**를 받습니다. `mapping_glim.launch.py`가 Livox를
> `xfer_format=0`으로 띄우므로 신경 쓸 필요는 없지만, 토픽 타입이 다름을 기억하세요.
>
> **주의 2 (외부파라미터 규약)**: `config_sensors.json`의 `T_lidar_imu` 기본값은
> identity 회전입니다. MID-360은 IMU 내장이라 영향이 작지만, 품질이 떨어지면
> 파일 안의 `T_lidar_imu_fastlio_ref` 값을 시도하세요(부호/방향 규약은 첫 실행 시 검증).

### 6-B-2. 매핑 실행

```bash
source /home/son/ws_livox/install/setup.bash
source /home/son/amr_ws/install/setup.bash

# 터미널 1: Livox(PointCloud2) + GLIM
ros2 launch hero mapping_glim.launch.py
# 터미널 2: 모터 드라이버 / 터미널 3: teleop (방법 A와 동일)
```

- 천천히 전 구역 주행 후 **반드시 출발점으로 복귀**(루프 클로저 트리거).
- GLIM 뷰어(Iridescence)는 GL 디스플레이가 필요합니다. SSH 환경이면
  [10. RViz2 원격 시각화](#10-rviz2-원격-시각화)의 VNC로 접속해 `DISPLAY` 설정 후 실행하세요.
- 매핑 종료 시 뷰어에서 맵을 **단일 포인트클라우드(PLY)로 Save/Export** 합니다.
  (자동 루프가 약하면 offline viewer로 수동 루프 제약을 추가해 재최적화)

### 6-B-3. GLIM 맵 → scans.pcd

GLIM이 export한 PLY를 voxel 다운샘플하여 NDT용 `scans.pcd`로 변환합니다.
(FAST-LIO raw 누적 맵의 98M점/3GB 문제도 여기서 수백 MB로 줄어듭니다.)

```bash
python3 src/hero/scripts/glim_to_pcd.py \
  ~/glim_dump/map.ply \
  src/hero/maps/map/scans.pcd \
  --voxel 0.05
```

이후는 [Step 2](#7-step-2-pcd--2d-맵-변환)와 동일하게 `pcd_to_2dmap.py`로
2D 맵을 생성합니다.

> **원점 일관성**: NDT relocalization은 "로봇이 맵 원점(0,0)에서 시작" 가정입니다.
> GLIM 맵 원점도 매핑 첫 프레임 = 출발 위치이므로 일치합니다. 내비게이션 시작 시
> 로봇을 매핑 시작 위치/방향에 놓는 규칙은 동일합니다.

---

## 7. Step 2: PCD → 2D 맵 변환

Nav2는 2D 점유격자맵(OccupancyGrid)을 사용합니다.
3D PCD 맵을 2D로 변환하는 스크립트가 포함되어 있습니다.

### 7-1. 변환 실행

```bash
cd /home/son/amr_ws

python3 src/hero/scripts/pcd_to_2dmap.py \
  src/hero/maps/map/scans.pcd \
  src/hero/maps/map
```

출력:
```
Loading PCD: src/hero/maps/map/scans.pcd
  Total points: 1488212
  Points in z=[0.1, 1.5]: 316483
  Map size: 290 x 587 pixels (resolution=0.05m)
  Saved PGM: src/hero/maps/map/my_map.pgm
  Saved YAML: src/hero/maps/map/my_map.yaml
Done.
```

### 7-2. 변환 옵션

```bash
python3 src/hero/scripts/pcd_to_2dmap.py <입력PCD> [출력폴더] [옵션]
```

| 옵션 | 기본값 | 설명 |
|------|--------|------|
| `--resolution` | 0.05 | 그리드 해상도 (m/pixel). 작을수록 정밀 |
| `--min_z` | 0.1 | 이 높이 이하의 포인트 무시 (바닥 제거) |
| `--max_z` | 1.5 | 이 높이 이상의 포인트 무시 (천장 제거) |
| `--margin` | 1.0 | 맵 가장자리 여백 (m) |

**예시: 높이 필터 조정**
```bash
# 바닥을 더 많이 제거하고, 낮은 장애물만 포함
python3 src/hero/scripts/pcd_to_2dmap.py \
  src/hero/maps/map/scans.pcd \
  src/hero/maps/map \
  --min_z 0.2 --max_z 1.0
```

### 7-3. 생성되는 파일

| 파일 | 설명 |
|------|------|
| `my_map.pgm` | 2D 점유격자 이미지 (흰색=자유, 검정=장애물, 회색=미탐색) |
| `my_map.yaml` | 맵 메타데이터 (해상도, 원점 좌표 등) |

`my_map.yaml` 예시:
```yaml
image: my_map.pgm
mode: trinary
resolution: 0.05
origin: [-10.34, -12.40, 0.0]   # 맵 좌측하단의 실제 좌표
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

> **중요**: `origin`은 스크립트가 PCD 데이터에서 자동 계산합니다.
> 수동으로 변경하지 마세요. 매핑 시작 위치(0,0)와 맵의 정합에 직접 영향을 미칩니다.

---

## 8. Step 3: 맵 편집 (선택사항)

생성된 2D 맵에 노이즈(불필요한 점, 벽 뒤의 잔상 등)가 있을 수 있습니다.
GIMP 등의 이미지 편집 프로그램으로 정리할 수 있습니다.

### 8-1. 편집 전 백업

```bash
cp src/hero/maps/map/my_map.pgm src/hero/maps/map/my_map_backup.pgm
```

### 8-2. GIMP로 편집

```bash
gimp src/hero/maps/map/my_map.pgm
```

**편집 규칙:**
| 색상 | 픽셀값 | 의미 | 언제 사용 |
|------|--------|------|-----------|
| 검정 (0) | 0 | 장애물 (벽, 가구) | 벽 보강, 가상 벽 추가 |
| 흰색 (254) | 254 | 자유 공간 | 노이즈 제거, 통로 정리 |
| 회색 (205) | 205 | 미탐색 영역 | 로봇이 가면 안 되는 곳 |

**편집 팁:**
- 벽 뒤의 노이즈 점들 → 흰색(254)으로 칠해서 제거
- 로봇이 가면 안 되는 영역 → 검정(0)으로 가상 벽 추가
- 내보내기: `File → Export As → PGM` (Raw 형식)

### 8-3. 주의사항

- **PGM 파일만 편집하세요.** YAML 파일은 건드리지 마세요.
- 이미지 크기를 변경하면 안 됩니다.
- 내보내기 시 반드시 PGM 형식(Raw data formatting)으로 저장하세요.

---

## 9. Step 4: 내비게이션 실행

### 9-1. 로봇을 매핑 시작 위치에 놓기

**매우 중요합니다.** 로봇은 매핑을 시작했던 바로 그 위치, 그 방향으로 놓아야 합니다.
이 위치가 좌표계의 원점(0, 0)이 됩니다.

### 9-2. 내비게이션 시작

```bash
# 터미널 1: 메인 내비게이션 스택
source /home/son/ws_livox/install/setup.bash
source /home/son/amr_ws/install/setup.bash
ros2 launch hero hrs_robot.launch.py
```

### 9-3. 정상 동작 확인

로그에서 다음을 확인하세요:

**정상 로그:**
```
[pcd_relocalization_node] Loading PCD map: /home/son/amr_ws/src/hero/maps/map/scans.pcd
[pcd_relocalization_node] NDT initialized with resolution=0.80
[pcd_relocalization_node] NDT converged. Score: 0.0135, iterations: 3
```

**비정상 로그:**
```
[pcd_relocalization_node] NDT score too high (15.0 > 3.0), rejecting
```
→ 로봇이 매핑 시작 위치에 있지 않거나, PCD 맵이 잘못된 것

### 9-4. 텔레오퍼레이션 (수동 조종)

```bash
# 터미널 2
source /home/son/amr_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

조작법:
```
    w          ← 전진
 a  s  d       ← 좌회전 / 정지 / 우회전
    x          ← 후진
```

---

## 10. RViz2 원격 시각화

SSH로 접속한 경우 직접 RViz2를 띄울 수 없습니다. 두 가지 방법이 있습니다.

### 방법 1: X11 포워딩 (간단, 렉 있음)

```bash
# PC에서 SSH 접속 시 -X 옵션 추가
ssh -X son@172.20.10.2

# 로봇에서 RViz2 실행
source /home/son/amr_ws/install/setup.bash
rviz2
```

### 방법 2: VNC (권장, 더 안정적)

```bash
# 로봇에서 VNC 서버 시작
vncserver :2 -geometry 1280x720 -localhost no -xstartup /usr/bin/xterm
```

PC에서 VNC 클라이언트(Remmina 등)로 접속:
```
주소: 172.20.10.2:5902
```

접속 후 xterm 창에서:
```bash
export DISPLAY=:2
source /home/son/ws_livox/install/setup.bash
source /home/son/amr_ws/install/setup.bash
rviz2
```

### RViz2 설정

RViz2에서 다음 디스플레이를 추가하세요:

| 디스플레이 | 토픽 | 설명 |
|-----------|------|------|
| Map | /map | 2D 점유격자맵 |
| LaserScan | /scan | 실시간 2D 스캔 |
| PointCloud2 | /cloud_registered_body | 3D 포인트클라우드 |
| TF | (자동) | 좌표 프레임 |
| RobotModel | (자동) | 로봇 모델 |
| Path | /plan | 내비게이션 경로 |
| Costmap | /global_costmap/costmap | 글로벌 코스트맵 |
| Costmap | /local_costmap/costmap | 로컬 코스트맵 |

> Fixed Frame을 반드시 `map`으로 설정하세요.

---

## 11. 파일 구조

```
hero/
├── CMakeLists.txt                          # 빌드 설정
├── package.xml                             # 패키지 의존성
├── GUIDE.md                                # 이 문서
│
├── launch/
│   ├── hrs_robot.launch.py                 # ★ 메인 내비게이션 launch
│   ├── mapping.launch.py                   # ★ 3D 매핑 launch (FAST-LIO)
│   └── mapping_glim.launch.py              # ★ 3D 매핑 launch (GLIM, 루프클로저)
│
├── config/
│   ├── fastlio_mid360.yaml                 # FAST-LIO2 설정 (MID-360용)
│   ├── nav2_params.yaml                    # Nav2 파라미터 (costmap, planner 등)
│   ├── pointcloud_to_laserscan.yaml        # 3D→2D 변환 설정
│   └── glim/                               # GLIM MID-360 오버라이드
│       ├── config_ros.json                 #   입력 토픽 / 확장 모듈
│       └── config_sensors.json             #   LiDAR↔IMU 외부파라미터
│
├── maps/map/
│   ├── scans.pcd                           # ★ 3D 포인트클라우드 맵 (NDT용)
│   ├── my_map.pgm                          # ★ 2D 점유격자 이미지 (Nav2용)
│   └── my_map.yaml                         # ★ 2D 맵 메타데이터
│
├── src/
│   └── pcd_relocalization_node.cpp         # ★ NDT 기반 3D relocalization 노드
│
├── scripts/
│   ├── pcd_to_2dmap.py                     # ★ PCD→2D 맵 변환 스크립트
│   ├── glim_to_pcd.py                      # ★ GLIM 맵(PLY)→다운샘플 scans.pcd
│   ├── install_glim.sh                     # GLIM 설치(PPA, CUDA 12.6)
│   ├── setup_glim_config.sh               # ~/glim_config 생성(기본+오버라이드)
│   └── scripts/
│       └── navi.py                         # 내비게이션 애플리케이션
│
└── urdf/
    ├── amr_robot_inwheel.xacro             # 메인 로봇 URDF
    └── include/
        ├── base_link.xacro                 # 베이스 프레임
        ├── lidar_sensor_f.xacro            # ★ MID-360 LiDAR 위치 정의
        ├── inwheels.xacro                  # 인휠 모터
        └── caster_wheels.xacro             # 캐스터 휠
```

---

## 12. TF 프레임 구조

```
map                          (고정 월드 프레임)
 └── odom                    (오도메트리 프레임, NDT가 map→odom 보정)
      └── base_link          (로봇 중심, FAST-LIO2가 odom→base_link 발행)
           ├── mid360_link   (LiDAR 위치, URDF에서 정의)
           ├── imu_link      (IMU 위치)
           ├── left_wheel    (왼쪽 바퀴)
           └── right_wheel   (오른쪽 바퀴)
```

| TF | 발행 노드 | 설명 |
|----|-----------|------|
| map → odom | pcd_relocalization_node | NDT 매칭 결과 (글로벌 보정) |
| odom → base_link | pcd_relocalization_node | FAST-LIO2 오도메트리 기반 |
| base_link → mid360_link | robot_state_publisher | URDF에서 정의 (고정) |

---

## 13. 주요 토픽

| 토픽 | 타입 | 발행 노드 | 설명 |
|------|------|-----------|------|
| `/livox/lidar` | livox CustomMsg | livox_ros_driver2 | 원시 LiDAR 데이터 |
| `/livox/imu` | sensor_msgs/Imu | livox_ros_driver2 | MID-360 내장 IMU |
| `/cloud_registered` | PointCloud2 | fastlio_mapping | 정합된 3D 포인트클라우드 |
| `/cloud_registered_body` | PointCloud2 | fastlio_mapping | body 프레임 기준 포인트클라우드 |
| `/Odometry` | nav_msgs/Odometry | fastlio_mapping | FAST-LIO2 오도메트리 |
| `/odom` | nav_msgs/Odometry | pcd_relocalization_node | base_link 기준 오도메트리 |
| `/scan` | LaserScan | pointcloud_to_laserscan | 2D 레이저 스캔 (Nav2용) |
| `/map` | OccupancyGrid | map_server | 2D 점유격자맵 |
| `/wheel/odom` | nav_msgs/Odometry | odom_publisher | 휠 엔코더 오도메트리 |
| `/cmd_vel` | Twist | Nav2 / teleop | 속도 명령 |

---

## 14. 파라미터 튜닝 가이드

### NDT Relocalization 파라미터

`hrs_robot.launch.py`에서 설정합니다.

| 파라미터 | 현재값 | 범위 | 설명 |
|----------|--------|------|------|
| `ndt_resolution` | 0.8 | 0.5~2.0 | NDT 격자 크기. 작을수록 정밀하지만 느림 |
| `ndt_step_size` | 0.1 | 0.05~0.2 | 최적화 스텝 크기 |
| `ndt_epsilon` | 0.01 | 0.001~0.1 | 수렴 판정 기준 |
| `ndt_max_iterations` | 50 | 20~100 | 최대 반복 횟수 |
| `voxel_leaf_size` | 0.2 | 0.1~0.5 | 맵 다운샘플링 크기. 작을수록 정밀 |
| `scan_voxel_leaf_size` | 0.3 | 0.1~0.5 | 스캔 다운샘플링 크기 |
| `match_frequency` | 2.0 | 1.0~10.0 | NDT 매칭 주기 (Hz) |
| `ndt_smoothing_alpha` | 0.15 | 0.05~0.5 | EMA 평활 계수. 작을수록 안정적 |
| `ndt_score_threshold` | 3.0 | 1.0~10.0 | 이 스코어 초과 시 매칭 결과 무시 |

**튜닝 시나리오:**

| 증상 | 조정 |
|------|------|
| 로봇이 떨린다 (지터) | `ndt_smoothing_alpha` ↓ (0.1), `match_frequency` ↓ (1.0) |
| 위치가 느리게 반응한다 | `ndt_smoothing_alpha` ↑ (0.3), `match_frequency` ↑ (5.0) |
| NDT가 자주 reject된다 | `ndt_score_threshold` ↑ (5.0~10.0) |
| CPU 사용률이 높다 | `voxel_leaf_size` ↑, `scan_voxel_leaf_size` ↑, `match_frequency` ↓ |
| 매칭 정밀도가 낮다 | `ndt_resolution` ↓ (0.5), `voxel_leaf_size` ↓ (0.15) |

### LiDAR 오프셋 파라미터

`hrs_robot.launch.py`에서 `imu_to_base_*` 값은 URDF의 `lidar_sensor_f.xacro`의 **역변환**입니다:

```
URDF:  base_link → mid360_link = (+0.18, 0.0, +0.26)
노드:  imu_to_base              = (-0.18, 0.0, -0.26)  ← 부호 반대
```

LiDAR 위치를 변경하면 **두 곳 모두** 수정하세요.

### Nav2 파라미터

`config/nav2_params.yaml`에서 설정합니다.

| 파라미터 | 현재값 | 설명 |
|----------|--------|------|
| `xy_goal_tolerance` | 0.05m | 목적지 도달 판정 거리 |
| `yaw_goal_tolerance` | 0.05rad | 목적지 도달 판정 각도 |
| `max_vel_x` | 0.5 m/s | 최대 전진 속도 |
| `max_vel_theta` | 1.0 rad/s | 최대 회전 속도 |
| `robot_radius` | 0.35m | 로봇 반경 (충돌 회피) |
| `inflation_radius` | 0.55m | 장애물 팽창 반경 |

### FAST-LIO2 파라미터

`config/fastlio_mid360.yaml`에서 설정합니다.

| 파라미터 | 값 | 설명 |
|----------|-----|------|
| `lidar_type` | 1 | Livox 타입 (반드시 1) |
| `scan_line` | 4 | MID-360 스캔 라인 수 |
| `blind` | 0.5 | 최소 감지 거리 (m) |
| `det_range` | 40.0 | 최대 감지 거리 (m) |
| `extrinsic_est_en` | true | 외부 파라미터 자동 보정 |
| `pcd_save_en` | true | 종료 시 PCD 저장 |

> **주의**: `xfer_format`은 반드시 `1` (CustomMsg)이어야 합니다.
> `0` (PointCloud2)으로 설정하면 FAST-LIO2가 데이터를 못 읽어 `"No point, skip this scan!"` 에러가 발생합니다.

---

## 15. 트러블슈팅

### "No point, skip this scan!" 반복

**원인**: Livox 드라이버의 `xfer_format`이 `0`(PointCloud2)으로 설정됨.
FAST-LIO2는 `lidar_type: 1`일 때 CustomMsg를 구독함.

**해결**:
```python
# mapping.launch.py 또는 hrs_robot.launch.py에서
{'xfer_format': 1},  # 반드시 1 (CustomMsg)
```

### NDT score too high, rejecting

**원인 1**: 로봇이 매핑 시작 위치에 있지 않음
→ 로봇을 매핑 시작 위치로 이동 후 재시작

**원인 2**: 3D PCD 맵과 2D 맵이 다른 매핑 세션에서 생성됨
→ 같은 PCD에서 2D 맵을 재생성:
```bash
python3 src/hero/scripts/pcd_to_2dmap.py src/hero/maps/map/scans.pcd src/hero/maps/map
```

**원인 3**: `ndt_score_threshold`가 너무 낮음
→ `hrs_robot.launch.py`에서 값을 올림 (3.0 → 5.0 → 10.0)

### TF_OLD_DATA 경고 폭주

**원인**: 여러 노드가 같은 TF를 중복 발행

**해결**: `md/odom_publisher.cpp`에서 `odom→base_link` TF 발행이 비활성화되어 있는지 확인.
`pcd_relocalization_node`만 TF를 발행해야 합니다.

### Global costmap이 안 보임

**원인**: NDT가 전부 reject되어 `map→odom` TF가 발행되지 않음.
Global costmap은 `map` 프레임이 필요한데 TF가 없으면 동작 불가.

**해결**: 위의 "NDT score too high" 해결 방법 참조.

### PCD 파일이 생성되지 않음

**원인**: FAST-LIO2 소스 코드에서 PCD 저장 코드가 주석 처리됨.

**해결**: `FAST_LIO/src/laserMapping.cpp`에서 `pcl_wait_save` 관련 코드가
주석 처리되어 있지 않은지 확인. 주석 해제 후 재빌드:
```bash
colcon build --packages-select fast_lio
```

### RViz2가 SSH에서 안 열림

```
qt.qpa.xcb: could not connect to display
```

**해결**: SSH에서는 직접 GUI를 띄울 수 없습니다.
→ X11 포워딩 (`ssh -X`) 또는 VNC 사용. [10. RViz2 원격 시각화](#10-rviz2-원격-시각화) 참조.

### 매핑 후 새 맵으로 교체하는 전체 절차

```bash
# 1. 매핑
ros2 launch hero mapping.launch.py rviz:=false
# (로봇 조종 후 Ctrl+C)

# 2. PCD 복사
cp /home/son/amr_ws/src/FAST_LIO/PCD/scans.pcd \
   /home/son/amr_ws/src/hero/maps/map/scans.pcd

# 3. 2D 맵 생성
cd /home/son/amr_ws
python3 src/hero/scripts/pcd_to_2dmap.py \
  src/hero/maps/map/scans.pcd \
  src/hero/maps/map

# 4. (선택) GIMP로 맵 편집
gimp src/hero/maps/map/my_map.pgm

# 5. 내비게이션 실행
ros2 launch hero hrs_robot.launch.py
```

---

## 부록: 자주 쓰는 명령어 모음

```bash
# === 환경 설정 (모든 터미널에서 실행) ===
source /home/son/ws_livox/install/setup.bash
source /home/son/amr_ws/install/setup.bash

# === 매핑 ===
ros2 launch hero mapping.launch.py rviz:=false

# === 내비게이션 ===
ros2 launch hero hrs_robot.launch.py

# === 텔레오퍼레이션 ===
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# === 2D 맵 변환 ===
python3 src/hero/scripts/pcd_to_2dmap.py src/hero/maps/map/scans.pcd src/hero/maps/map

# === 빌드 ===
cd /home/son/amr_ws
colcon build --packages-select hero md --symlink-install

# === 토픽 확인 ===
ros2 topic list
ros2 topic echo /odom --once
ros2 topic hz /scan

# === TF 트리 확인 ===
ros2 run tf2_tools view_frames

# === 노드 확인 ===
ros2 node list
```
