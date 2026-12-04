# 호출벨 등록 방법

새 호출벨의 고유 ID를 확인하고, 목적지 이름을 붙여 `bell_map.yaml`에 넣는 절차입니다.
`map.sh`와 같은 폴더(`/home/son/amr_ws`)에서 사용합니다.

호출벨 ID는 수신기가 보내는 8자리 16진수입니다. 오른쪽 이름은 지도 노드의 `name`과
글자 그대로 같아야 합니다. 노드의 숫자 `id`와는 다릅니다.

```text
호출벨 ID → bell_map.yaml 의 목적지 이름 → /bell_event → 호출 대기열 → 그 이름의 노드
```

이름이 `local_graph.json`의 `sequences`에 있으면 그 순서대로만 이동합니다.
시퀀스가 없으면 그 노드 하나만 갑니다. 자동 home 복귀는 없습니다.

## 1. 준비

호출벨을 누르는 동안 로봇이 움직이지 않도록 운영 스택을 종료합니다. USB 수신기는 연결해 둡니다.

```bash
cd ~/amr_ws
# 실행 중인 ./run_amr.sh 터미널에서 Ctrl+C
source /opt/ros/humble/setup.bash
source install/setup.bash
printf 'bells: {}\n' > /tmp/bell_map_test.yaml
```

## 2. ID 확인

호출 관리자는 실행하지 않고, 벨 드라이버만 빈 매핑으로 실행합니다.

```bash
ros2 run bell_call bell_driver --ros-args \
  -p bell_map_file:=/tmp/bell_map_test.yaml
```

새 벨의 호출 버튼을 하나씩 누릅니다. 터미널에 다음 로그가 나오면 그 8자리가 그 벨의 ID입니다.

```text
매핑 안 된 벨 ID: 2510E706 (bell_map.yaml 에 추가 필요)
```

누른 벨에 바로 `1번`, `M3H-3-1`처럼 라벨을 붙입니다. 같은 벨은 5초 안에 다시 눌러도 로그가 한 번만 나옵니다.

확인이 끝나면 `Ctrl+C`로 드라이버를 종료합니다.

## 3. 이름 지정

`src/bell_call/config/bell_map.yaml`의 `bells`에 `"ID": "목적지 이름"`을 추가합니다.
ID는 대문자 8자리이고, 이름은 아래 노드 이름 중 하나와 같아야 합니다.

현재 노드 이름:

```text
home
M3H-2-6  M3H-3-1  M3H-3-2  M3D-4-1
1.1  1.2  1.3  1.4  1.5  1.6  1.7  1.8  1.9  1.10  1.11  1.12  1.14
```

예:

```yaml
bells:
  "2510E706": "1"         # 1번 벨
  "25103447": "2"         # 2번 벨
  "2509818E": "M3D-4-1"   # 3번 벨
  "2510FB86": "M3H-3-1"   # 4번 벨
  "2509E28E": "5"         # 5번 벨
  "25104F4F": "6"         # 6번 벨
```

- 벨을 교체하면 예전의 ID 줄을 지우고 새 ID를 같은 이름에 넣습니다.
- 벨 두 개가 같은 목적지면, ID만 다르고 오른쪽 이름은 같게 적습니다.
- `"1"`로 적었는데 노드 이름이 `"1.1"`이면 목적지를 찾지 못합니다.

시퀀스가 필요하면 `src/hero/config/local_graph.json`의 `sequences`에서 그 이름을 키로 순서를 적습니다.
HMI 시퀀스 탭에서 저장해도 같은 키에 들어갑니다. 복귀가 필요하면 마지막에 T1/T2를 넣습니다.

```json
"M3H-3-1": ["M3H-3-1", "M3H-3-2", "M3D-4-1"]
```

이 경우 버튼 이름은 `"M3H-3-1"`이고, 이동은 `M3H-3-1 → M3H-3-2 → M3D-4-1`입니다. 끝나면 그 자리에 있습니다.

## 4. 빌드

운행은 설치본의 `bell_map.yaml`을 읽습니다. 소스만 고치면 반영되지 않습니다.

```bash
cd ~/amr_ws
colcon build --packages-select bell_call --symlink-install
source install/setup.bash
```

`--symlink-install`로 한 번 빌드한 뒤에는 yaml 수정만으로 다시 빌드하지 않아도 됩니다.
다만 드라이버는 시작할 때 파일을 읽으므로 `./run_amr.sh`를 다시 실행해야 합니다.

## 5. 매핑만 확인

로봇을 움직이기 전에 드라이버만 켜서 이름이 맞는지 확인합니다.

```bash
ros2 run bell_call bell_driver
```

등록한 벨을 누르면 다음처럼 나와야 합니다.

```text
벨 CALL -> 스테이션 'M3D-4-1' (ID 2509818E)
```

`매핑 안 된 벨 ID`가 다시 보이면 ID가 yaml에 없거나, 실행 중인 드라이버가 예전 파일을 읽고 있는 것입니다.

## 6. 주행 확인

1. 지정한 이름이 지도 노드에 있는지 확인합니다.
2. 시퀀스를 쓰는 이름이면 `sequences`의 순서와 각 노드 이름을 확인합니다.
3. 주변에 사람과 장애물이 없는지 확인하고, 비상정지를 바로 누를 수 있게 둡니다.
4. `./run_amr.sh`를 실행한 뒤 벨을 하나씩 눌러 그 목적지로 가는지 확인합니다.
