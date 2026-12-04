# 기존 맵에 새 구역 추가하기

새로 녹화한 구역을 **기존 맵 좌표 그대로** 합친다. 기존 맵과 목적지 그래프(`local_graph.json`)의
좌표는 바뀌지 않으므로 기존 경로·스테이션은 그대로 쓰고, 새 구역 목적지만 추가로 티칭하면 된다.

```text
녹화 → bag 점검 → 구조물 제거 설정 → GLIM 궤적 → 기존 맵에 정렬 → 점군 생성(정면 180°)
     → 합치기 + 2D 맵 → 확인 → 적용 → 현장 확인        (문제 있으면 ./map.sh revert)
```

> **같은 출발지에서 녹화해도 정렬(5단계)은 반드시 한다.** 따로 만든 두 맵은 출발 자세가 같아도
> 구역마다 수십 cm, 몇 도씩 어긋난다. 그냥 겹치면 벽이 두 겹이 되고 위치 인식이 흔들린다.

> **로봇 뒤쪽 180°는 로봇 구조물에 가려져 있다.** 라이다가 구조물을 찍은 점이 맵에 들어가면
> 궤적이 틀어지고(GLIM), 지나간 경로를 따라 띠 모양 잔상이 생긴다. 그래서 GLIM(3단계)과
> 점군 생성(6단계) 모두 **라이다 정면 180°만** 쓴다.

9단계(적용) 전까지는 운영 맵 `src/hero/maps/map/` 을 **읽기만** 한다. 모든 결과물은 `~/map_add_work/` 아래에 만든다.

---

## 한 번에 하기: `./map_add.sh`

아래 2~11단계를 스크립트 하나로 실행한다. 1단계(녹화)만 직접 하고 나머지는 이것만 쓰면 된다.
단계별로 손으로 하는 방법은 그 아래 0~13단계에 있다.

```bash
cd ~/amr_ws
./map_add.sh build ~/map_bags/map_날짜_시간   # 2~8단계 + 자동 판정 (1시간 이상, 끊겨도 다시 실행하면 이어서)
#   → 마지막에 판정(PASS/WARN/FAIL)과 눈 확인 명령이 나온다. 보고서: ~/map_add_work/<bag>/report.txt
./map_add.sh apply                 # PASS 일 때만 적용 (WARN 은 눈 확인 후 --accept-warn)
./run_amr.sh                       # 다시 실행 (맵은 시작할 때만 읽음)
./map_add.sh check                 # 다른 터미널. 기존 경로 + 새 구역 주행 후 Ctrl+C → 현장 판정
./map_add.sh revert                # 현장 판정 FAIL 이거나 이상하면 → run_amr.sh 다시 실행
./map_add.sh status                # 마지막 작업/적용 상태
```

| 판정 | 자동 판정 기준(`build` 끝) |
|---|---|
| FAIL | 정렬 채택 50개 미만, 보정 회전 5° 초과(정렬 미끄러짐), 기존 경로 위 새 스캔이 기존 맵과 안 맞는 비율이 어느 200초 구간에서든 30% 초과, 기존 경로 위 점수가 기존 맵보다 나빠짐, 경로 0.35 m 안에 새 장애물, 추가된 점 없음 |
| WARN | 위 안 맞는 비율 15% 초과, 보정량(위치) 3 m 초과, GLIM 시작-끝 거리 0.5 m 초과, 새 구역 p95 > 0.5, 경로 여유 감소 |

| 판정 | 현장 판정 기준(`check`) |
|---|---|
| FAIL | 위치 상실 1회 이상, 점수 p95 > 0.5, 0.5 초과 비율 > 5 %, 점수 30개 미만 |
| WARN | 점수 p95 > 0.3, READY 아닌 시간 > 5 % |

- 다시 만들기: `./map_add.sh build <bag> --from densify --fov 160` (단계: `bag crop glim align densify merge validate report`)
- 기준값은 환경변수로 바꿀 수 있다. 예: `MAP_ADD_MAX_CORR_YAW=6 ./map_add.sh report`
- 합치기: 기존 경로선 6 m 안은 기존 맵을 그대로 두고 빈 곳만 채운다. 그 밖에서 새 bag 이 촘촘히 찍은 곳은
  기존 점을 지우고 새 점으로 바꾼다(따로 만든 두 맵을 겹치면 벽이 두 겹이 되므로).
  거리 조정: `MAP_ADD_KEEP_ROUTE_DIST=8 ./map_add.sh build <bag> --from merge` (0 이면 교체 안 함)
- `apply` 는 합본을 만든 뒤 운영 맵이 바뀌었으면 거부한다(오래된 합본 덮어쓰기 방지).
- `revert` 는 마지막 `apply` 직전 맵으로 되돌린다. 되돌리기 전 맵도 `map_backup_*_reverted` 로 남긴다.
- 기존 맵 좌표가 그대로라 `~/.hero/last_pose.txt` 와 `local_graph.json` 은 건드리지 않는다.

---

## 0. 터미널 준비 — 새 터미널을 열 때마다 실행

`BAG` 는 이번에 쓸 bag 폴더로 바꾼다(1·2단계에서 정해진다).

```bash
cd ~/amr_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export BAG=~/map_bags/map_20261116_191601_recovered
export WORK=~/map_add_work/$(basename "$BAG")
mkdir -p "$WORK"
echo "BAG=$BAG"; echo "WORK=$WORK"
```

---

## 1. 새 구역 녹화

이미 녹화했으면 2단계로 간다.

터미널 1 (운영 스택은 자동으로 종료된다):

```bash
cd ~/amr_ws
./map.sh record
```

터미널 2:

```bash
tele
```

- 출발은 기존 맵을 만들 때 바닥에 표시한 자리, 같은 방향에서 한다.
- 0.1~0.15 m/s 로 천천히, 제자리 급회전은 하지 않는다.
- **기존 구역을 일부 겹치게** 지나간다(5단계 정렬의 기준이 된다).
- 뒤쪽이 가려져 있으므로 **새 구역은 갔다가 반대 방향으로 한 번 더** 지나간다.
- 끝나면 출발 표시로 돌아와서 **터미널 1에서 `Ctrl+C`** 를 누르고, 그다음에 전원을 끈다.
  `Ctrl+C` 없이 전원을 내리면 bag 이 손상된다(2단계 복구 필요).

bag 위치: `~/map_bags/map_날짜_시간/`. 0단계의 `BAG` 를 이 경로로 바꿔서 다시 실행한다.

---

## 2. bag 점검

```bash
ros2 bag info "$BAG"
```

`Duration`, `Messages`, 토픽 2개(`/livox/lidar`, `/livox/imu`)가 나오면 3단계로 간다.

**에러가 나거나 `metadata.yaml` 이 0 바이트일 때** (녹화가 `Ctrl+C` 없이 끊긴 경우):

```bash
ls -l "$BAG"
python3 src/hero/scripts/bag_recover.py "$BAG"
```

- 원본은 읽기만 하고, 읽히는 메시지만 `<bag>_recovered/` 로 옮긴 뒤 reindex 까지 한다.
- 15 GB 기준 약 20분 걸린다. 디스크 여유가 bag 크기만큼 더 필요하다.
- 끝나면 `BAG` 를 복구본으로 바꾼다.

```bash
export BAG=${BAG%/}_recovered
export WORK=~/map_add_work/$(basename "$BAG")
mkdir -p "$WORK"
ros2 bag info "$BAG"
```

`ros2 bag reindex` 를 직접 돌리면 손상된 bag 에서는 세그멘테이션 폴트(종료 코드 139)로 죽으니 쓰지 않는다.

---

## 3. 구조물 제거 설정 확인 (처음 한 번만)

GLIM 이 라이다 뒤쪽 절반(x ≤ 0)의 점을 버리도록 설정한다. 이 설정은 이후 모든 매핑(`./map.sh build` 포함)에 적용된다.

먼저 현재 값을 본다.

```bash
python3 -c "
import json; p=json.load(open('src/hero/config/glim/mapping/config_preprocess.json'))['preprocess']
print('enable_cropbox_filter =', p['enable_cropbox_filter']); print('crop_bbox_min =', p['crop_bbox_min']); print('crop_bbox_max =', p['crop_bbox_max'])"
```

`enable_cropbox_filter = True`, `crop_bbox_min = [-100.0, -100.0, -100.0]`, `crop_bbox_max = [0.0, 100.0, 100.0]` 이면 4단계로 간다.
아니면 아래를 실행하고 위 확인을 다시 한다.

```bash
python3 -c "
import json; f='src/hero/config/glim/mapping/config_preprocess.json'
d=json.load(open(f)); p=d['preprocess']
p['enable_cropbox_filter']=True; p['crop_bbox_frame']='lidar'
p['crop_bbox_min']=[-100.0,-100.0,-100.0]; p['crop_bbox_max']=[0.0,100.0,100.0]
json.dump(d, open(f,'w'), indent=2); print('저장:', f)"
```

GLIM 의 cropbox 는 상자 **안쪽** 점을 버린다. 위 상자는 라이다 기준 뒤쪽 반공간 전체라서 결과적으로 정면 180°만 남는다.

---

## 4. GLIM 으로 궤적 만들기

```bash
bash src/hero/scripts/glim_offline_map.sh "$BAG" "$WORK/glim/scans.pcd"
```

- **두 번째 인자(출력 경로)를 절대 빼지 않는다.** 빼면 운영 맵 `src/hero/maps/map/scans.pcd` 를 덮어쓴다.
- 48분 녹화 기준 수 시간 걸린다. 중간에 끄지 않는다.
- 여기서 나오는 `scans.pcd` 는 기존 맵과 좌표가 다르므로 쓰지 않는다. 필요한 것은 궤적이다.

확인:

```bash
ls -l "$WORK/glim/glim_dump/traj_lidar.txt"
wc -l "$WORK/glim/glim_dump/traj_lidar.txt"
```

---

## 5. 새 궤적을 기존 맵 좌표에 정렬

```bash
python3 src/hero/scripts/map_align_bag.py "$BAG" \
  "$WORK/glim/glim_dump/traj_lidar.txt" \
  src/hero/maps/map/scans.pcd \
  "$WORK/align"
```

출력 마지막 부분을 확인한다.

| 출력 | 정상 | 멈출 때 |
|---|---|---|
| `정합 N개 중 채택 M개` | 기존 구역을 지난 시간만큼 채택됨 | 채택이 거의 없음 → 기존 구역과 겹친 구간이 부족 |
| `보정량(로봇 위치) 최대 … m` | 대략 1 m 이내 | 수 m 이상 → 출발 위치·방향이 크게 달랐거나 엉뚱한 곳에 정합 |
| `정합 없는 구간 …` | 새 구역을 지난 시간대와 일치 | 기존 구역 구간이 정합 없음으로 나옴 |

멈출 경우 9단계로 가지 말고 녹화를 다시 한다.

결과: `$WORK/align/traj_lidar.txt`(정렬된 궤적), `$WORK/align/keyframe_scans.npz`(8단계 검증용).

---

## 6. 정렬된 궤적으로 새 점군 만들기 (정면 180°)

```bash
python3 src/hero/scripts/glim_traj_densify.py "$BAG" "$WORK/align" \
  "$WORK/align/new_aligned.pcd" --voxel 0.05 --fov-deg 180
```

`--fov-deg 180` 이 라이다 뒤쪽(구조물) 점을 버린다. 8단계에서 경로를 따라 띠 모양 잔상이 보이면 `--fov-deg 160` 으로 다시 만든다.

---

## 7. 기존 맵에 합치고 2D 맵 만들기

```bash
python3 src/hero/scripts/map_merge_aligned.py \
  src/hero/maps/map/scans.pcd \
  "$WORK/align/new_aligned.pcd" \
  "$WORK/align/traj_lidar.txt" \
  "$WORK/merged/scans.pcd" \
  --graph src/hero/config/local_graph.json

python3 src/hero/scripts/pcd_to_2dmap.py "$WORK/merged/scans.pcd" "$WORK/merged"
```

- 새 점은 **기존 맵이 비었거나 희박한 곳에만** 들어간다. 기존 벽은 그대로라 두 겹이 되지 않고, 예전에 손으로 지운 물체도 되살아나지 않는다.
- 매핑 궤적 0.4 m 안(사람·구조물 잔상)과 그래프 경로선 0.35 m 안의 새 점은 넣지 않는다.
- `pcd_to_2dmap.py` 의 출력 폴더(두 번째 인자)를 빼면 운영 맵 폴더에 쓰므로 빼지 않는다.

결과:

```bash
ls -lh "$WORK/merged/"
# scans.pcd  scans_added.pcd(새로 더한 점만)  my_map.pgm  my_map.yaml
```

---

## 8. 적용 전 확인

### 8-1. 눈으로 확인

```bash
cd ~/amr_ws/src/hero/scripts
python3 pcd_ply_convert.py ../maps/map/scans.pcd "$WORK/view_old.ply" --zmin -0.2 --zmax 2.0 --voxel 0.1
python3 pcd_ply_convert.py "$WORK/merged/scans_added.pcd" "$WORK/view_added.ply" --zmin -0.2 --zmax 2.0 --voxel 0.1
CloudCompare "$WORK/view_old.ply" "$WORK/view_added.ply"
cd ~/amr_ws
```

열 때 PLY 방식은 Apply, Global shift 는 No. CloudCompare 에서 저장하지 않는다.

- [ ] 추가된 점(`view_added`)이 **새 구역에만** 있다.
- [ ] 기존 구역과 만나는 곳에서 벽이 이어지고, 두 겹이 아니다.
- [ ] 새 구역 경로를 따라 띠 모양 잔상(구조물)이 없다. 있으면 6단계를 `--fov-deg 160` 으로 다시 한다.

2D 맵도 연다.

```bash
eog "$WORK/merged/my_map.pgm"
```

- [ ] 새 구역 벽이 검은 선으로 선명하고, 기존 구역 모양은 그대로다.
- [ ] 예전 `my_map.pgm` 을 손으로 고친 적이 있다면 같은 수정을 새 `my_map.pgm` 에 다시 한다.

### 8-2. 수치로 확인

```bash
python3 src/hero/scripts/map_validate.py \
  "$WORK/align/keyframe_scans.npz" "$WORK/align/traj_lidar.txt" \
  src/hero/config/local_graph.json \
  --map old=src/hero/maps/map/scans.pcd=src/hero/maps/map/my_map.yaml \
  --map merged=$WORK/merged/scans.pcd=$WORK/merged/my_map.yaml \
  --out "$WORK/validate.csv"
```

- [ ] 기존 구역에서 `merged` 점수가 `old` 와 같거나 더 좋다.
- [ ] 새 구역에서 `merged` 점수가 나온다(`old` 는 맵이 없어 나쁘게 나오는 게 정상).
- [ ] 경로 여유 거리가 줄지 않았다.

하나라도 아니면 9단계로 가지 않는다.

---

## 9. 적용

합본을 `map_new/` 에 넣고 `./map.sh apply` 로 적용한다. 지금 운영 맵은 `map_backup_날짜_시간/` 으로 **자동 백업**된다.

```bash
mkdir -p src/hero/maps/map_new
cp "$WORK/merged/scans.pcd" "$WORK/merged/my_map.pgm" "$WORK/merged/my_map.yaml" src/hero/maps/map_new/
./map.sh apply
```

- "새 사이트입니까?" 에는 **N**. (Y 를 누르면 목적지 그래프가 초기화된다.)
- `apply` 는 위치 시드(`~/.hero/last_pose.txt`)를 지운다. 다음 시작 때는 로봇을 출발 표시에 놓거나 HMI 에서 초기 위치를 지정한다.
- `--new-site` 는 붙이지 않는다.

맵은 시작할 때 한 번만 읽으므로 다시 켠다.

```bash
./run_amr.sh
```

---

## 10. 현장 확인

다른 터미널에서 (0단계 먼저):

```bash
ros2 topic echo /ndt_match_score
```

1. 시작 로그의 `Raw map points` 가 7단계 합본의 점 수와 같은지 본다.
2. **기존 경로를 한 바퀴** 돈다. 점수가 0.5 미만이고 예전과 비슷해야 한다.
3. 새 구역 목적지를 HMI 관리 탭에서 티칭한다.
4. 새 구역을 저속으로 시험 주행한다.

---

## 11. 되돌리기

```bash
./map.sh revert
./run_amr.sh
```

백업 목록이 나오고 가장 최근 백업(9단계에서 자동으로 만든 것)으로 되돌릴지 물으면 `y`. 되돌리기 직전 맵도 다시 백업된다. 특정 백업으로 가려면 `./map.sh status` 로 이름을 보고 `./map.sh revert map_backup_날짜_시간`.

---

## 12. git (선택)

`src/hero/maps/map/` 은 git 으로 관리된다. 올리면 **다른 호기가 pull 할 때 이 맵을 받는다.** 같은 현장의 호기끼리만 올린다.

```bash
git add src/hero/maps/map/scans.pcd src/hero/maps/map/my_map.pgm src/hero/maps/map/my_map.yaml
git commit -m "맵에 새 구역 추가 ($(basename "$BAG"))"
git push origin main
```

`local_graph.json` 은 호기별 설정이라 올리지 않는다.

---

## 13. 정리

현장 확인까지 끝나고 며칠 문제가 없으면 정리한다.

```bash
du -sh ~/map_bags/* ~/map_add_work/*
```

- 손상된 원본 bag(복구본을 만든 경우): 지워도 된다.
- 복구본 bag 과 `~/map_add_work/<bag이름>/`: 다시 합칠 일이 없으면 지운다.

---

## 문제가 생길 때

| 증상 | 원인 / 조치 |
|---|---|
| `ros2 bag info` 에러, `metadata.yaml` 0 바이트 | 녹화가 `Ctrl+C` 없이 끊김 → 2단계 `bag_recover.py` |
| `ros2 bag reindex` 가 종료 코드 139 | bag 손상 → reindex 대신 `bag_recover.py` |
| 운영 맵 `scans.pcd` 가 바뀌어 있음 | 4단계나 7단계에서 출력 경로를 뺐음 → `./map.sh revert` |
| 5단계 채택이 거의 없음 | 기존 구역과 겹친 구간 부족 → 기존 복도를 더 지나가게 다시 녹화 |
| 경로를 따라 띠 모양 잔상 | 구조물 점이 남음 → 3단계 설정 확인, 6단계 `--fov-deg 160` |
| 적용 후 기존 구역 점수가 나빠짐 | `./map.sh revert` 후 8단계 결과 다시 확인 |
