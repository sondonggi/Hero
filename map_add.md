# 새 구역 추가

지금부터 할 일이다. 적용 단계 전까지는 기존 운영 맵 `src/hero/maps/map/` 을 읽기만 한다. 새 구역 점 정리와 합본은 `~/map_add_work/` 에 만든다.

아래 명령은 실행하지 않는다.

- `./map.sh apply`
- `./map.sh apply --new-site`
- 출력 폴더를 생략한 `pcd_to_2dmap.py` (생략하면 운영 맵 폴더에 쓴다)

`./map.sh apply` 는 `map_new` 만 운영 맵에 덮어써서 기존 구역이 빠진다. 위치 맞춤에 넣을 파일은 `~/map_add_work/scans_merged.pcd` 다.

`./map.sh build` 가 지우는 곳은 `src/hero/maps/map_new/` 뿐이다.

## 1. 출발 자세

로봇을 기존 맵을 만들 때 바닥에 표시한 자리에, 그때와 같은 방향으로 놓는다. 이 자세가 맵 좌표 `(0, 0)` 이다.

## 2. 새 구역 녹화

터미널 1:

```bash
cd ~/amr_ws
./map.sh record
```

터미널 2:

```bash
tele
```

- 0.1~0.15 m/s 로 천천히 간다.
- 새로 넣을 구역을 돈다. 기존 복도와 일부는 겹치게 지난다.
- 마지막에 출발 표시로, 같은 방향으로 돌아온다.
- 터미널 1에서 `Ctrl+C`.

bag 위치: `~/map_bags/map_날짜시간/`

## 3. 새 맵만 생성

```bash
cd ~/amr_ws
./map.sh build
```

묻는 말에 `y`. 끝나기 전에 끄지 않는다. 수 분에서 수십 분 걸린다.

확인:

```text
src/hero/maps/map_new/scans.pcd
src/hero/maps/map_new/my_map.pgm
src/hero/maps/map_new/my_map.yaml
```

`my_map.pgm` 을 열어 새 구역의 벽이 선으로 보이는지 본다.

## 4. 겹치는 벽 확인

운영 맵은 읽어서 홈 폴더에 PLY만 만든다.

```bash
cd ~/amr_ws/src/hero/scripts
python3 pcd_ply_convert.py ../maps/map/scans.pcd ~/map_old.ply
python3 pcd_ply_convert.py ../maps/map_new/scans.pcd ~/map_add.ply
CloudCompare ~/map_old.ply ~/map_add.ply
```

열 때 PLY 방식은 Apply, Global shift는 No. CloudCompare에서 저장하지 않는다.

겹치는 벽이 같은 자리에 있을 때만 5단계로 간다. 어긋나 있으면 여기서 멈춘다.

## 5. 지나간 자리 지우고 기존 몸통과 맞추기

`map_clear_path.py` 는 로봇이 지나간 좌표가 들어 있는 `traj_lidar.txt` 가 있어야 한다. 이번 빌드는 그 파일을 `/tmp/glim_offline_dump/` 에만 남겼고, 그 폴더는 지금 없다. 문서에 적혀 있던 `run_날짜시간` 은 실제 경로가 아니라서 그대로 실행하면 `not found` 로 끝난다.

점군과 궤적은 같은 GLIM 실행에서 나온 것이어야 한다. 지금 열어 둔 `map_body.ply` 의 궤적은 복구할 수 없으니, 같은 bag 으로 맵과 궤적을 `~/map_add_work/` 에 다시 만든다. `src/hero/maps/map/` 과 `map_new/` 는 바꾸지 않는다. 수 분에서 수십 분 걸리고, 중간에 끄지 않는다.

```bash
source /opt/ros/humble/setup.bash
source ~/amr_ws/install/setup.bash
mkdir -p ~/map_add_work
bash ~/amr_ws/src/hero/scripts/glim_offline_map.sh \
  ~/map_bags/map_20261110_103435 \
  ~/map_add_work/scans_rebuild.pcd
```

끝나면 `~/map_add_work/traj_lidar.txt` 가 생긴다. 몸통과 천장을 다시 나누고, 지나간 자리만 지운다. 스크립트 폴더에서 실행한다.

```bash
cd ~/amr_ws/src/hero/scripts
python3 pcd_ply_convert.py ~/map_add_work/scans_rebuild.pcd ~/map_add_work/map_body.ply --zmin -0.2 --zmax 2.0 --voxel 0.1
python3 pcd_ply_convert.py ~/map_add_work/scans_rebuild.pcd ~/map_add_work/map_ceiling.ply --zmin 2.0 --zmax 3.5 --voxel 0.1
python3 map_clear_path.py ~/map_add_work/map_body.ply ~/map_add_work/map_body_clean.ply \
  --traj ~/map_add_work/traj_lidar.txt --radius 0.4
```

`map_body_clean_removed.ply` 가 지운 점이다. 기존 맵의 몸통과 같이 열어 겹치는 벽이 같은 자리인지 본다.

```bash
python3 pcd_ply_convert.py ../maps/map/scans.pcd ~/map_add_work/map_old_body.ply --zmin -0.2 --zmax 2.0 --voxel 0.1
CloudCompare ~/map_add_work/map_body_clean.ply ~/map_add_work/map_old_body.ply ~/map_add_work/map_body_clean_removed.ply
```

열 때 PLY 방식은 Apply, Global shift는 No. 저장하지 않는다. 겹치는 벽이 어긋나면 여기서 멈춘다.

맞으면 정리한 몸통과 천장을 합친다.

```bash
python3 pcd_ply_convert.py \
  ~/map_add_work/map_body_clean.ply ~/map_add_work/map_ceiling.ply \
  ~/map_add_work/scans_add_clean.pcd
```

출력되는 x, y 범위가 4단계에서 본 `map_add.ply` 와 비슷해야 한다. 범위가 통째로 옮겨져 있으면 Global shift가 들어간 것이니 다음 단계로 가지 않는다.

손으로 더 지울 점이 있으면 `map_body_clean.ply` 를 CloudCompare에서 자르고, PLY Binary 로 `~/Documents/map_add_body_edited.ply` 에 저장한 뒤 위 합치기의 body 파일만 그 경로로 바꾼다. `map180_body_edited.ply` 는 덮어쓰지 않는다.

## 6. 정리한 새 구역과 기존 맵 합치기

```bash
cd ~/amr_ws/src/hero/scripts
python3 pcd_ply_convert.py \
  ../maps/map/scans.pcd ~/map_add_work/scans_add_clean.pcd \
  ~/map_add_work/scans_merged.pcd --voxel 0.05
python3 pcd_to_2dmap.py ~/map_add_work/scans_merged.pcd ~/map_add_work
```

끝나는 위치:

```text
~/map_add_work/scans_merged.pcd
~/map_add_work/my_map.pgm
~/map_add_work/my_map.yaml
```

합칠 때 출력되는 x, y 범위는 기존 맵(대략 x -19~62, y -74~38)을 포함하고, 새 구역만큼만 커져야 한다. 범위가 통째로 옮겨져 있으면 7단계로 가지 않는다. 여기까지 `src/hero/maps/map/` 은 녹화 전과 같다.

## 7. 합본으로 위치 맞춤

위치 맞춤은 `src/hero/maps/map/scans.pcd` 를 읽는다. 주행용 2D는 같은 폴더의 `my_map.pgm`, `my_map.yaml` 이다. 둘 다 합본으로 바꾼다. 목적지 파일 `src/hero/config/local_graph.json` 은 그대로 둔다.

먼저 지금 운영 맵을 통째로 복사한다.

```bash
cd ~/amr_ws
cp -a src/hero/maps/map "src/hero/maps/map_backup_manual_$(date +%Y%m%d_%H%M%S)"
cp ~/map_add_work/scans_merged.pcd src/hero/maps/map/scans.pcd
cp ~/map_add_work/my_map.pgm ~/map_add_work/my_map.yaml src/hero/maps/map/
```

`install` 쪽 파일은 `src/hero/maps/map/` 로 연결된 링크라서 빌드는 필요 없다. 맵은 시작할 때 한 번만 읽으므로 `./run_amr.sh` 를 다시 켠다.

로봇을 출발 표시에, 같은 방향으로 놓는다.

```bash
cd ~/amr_ws
./run_amr.sh
```

다른 터미널에서 점수를 본다.

```bash
ros2 topic echo /ndt_match_score
```

0.5 미만이면 양호하다. 로그의 `Raw map points` 가 예전 1,835,847 이 아니고, 6단계에서 합친 점 수와 같아야 한다. 위치가 어긋나면 HMI에서 시작 위치를 다시 잡는다. 새 구역 목적지는 HMI 관리 탭에서 추가한다.

되돌리기. 방금 만든 백업 폴더 이름으로 바꾼다.

```bash
cd ~/amr_ws
cp src/hero/maps/map_backup_manual_날짜시간/scans.pcd src/hero/maps/map/scans.pcd
cp src/hero/maps/map_backup_manual_날짜시간/my_map.pgm src/hero/maps/map/my_map.pgm
cp src/hero/maps/map_backup_manual_날짜시간/my_map.yaml src/hero/maps/map/my_map.yaml
```

복사 후 `./run_amr.sh` 를 다시 켠다.
