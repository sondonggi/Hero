# 맵 추가와 수정

로봇이 읽는 파일은 `src/hero/maps/map/` 이다.

- `scans.pcd`: 위치 맞춤(3D)
- `my_map.pgm`, `my_map.yaml`: Nav2 / HMI 2D

`install/hero/share/hero/maps/map/` 의 파일은 위 경로로 연결된 링크다. `src` 쪽을 덮어쓰고 `./run_amr.sh` 를 다시 켜면 적용된다. 빌드는 필요 없다.

맵 좌표의 `(0, 0)` 과 방향은 녹화 시작 자세다. 바닥에 표시한 그 자리, 그 방향을 유지해야 기존 목적지(`src/hero/config/local_graph.json`)가 그대로 맞는다. `my_map.yaml` 의 `origin` 은 그림 모서리라서, 구역이 늘면 숫자가 바뀌는 것이 정상이다.

CloudCompare(apt)는 PCD를 열지 못한다. 편집은 PLY로 하고, 반영 전에 PCD로 되돌린다. 스크립트는 `src/hero/scripts/` 에 있다.

```bash
cd ~/amr_ws/src/hero/scripts
```

## 지금 적용된 맵

2026-11-06 맵(직접 자른 `~/Documents/map180_body_edited.ply` + 천장, 1,835,847점, git 의 `map_backup_manual_20261110_134558` 과 같음)에, 2026-11-10 bag(`map_20261110_103435`)을 기존 좌표로 맞춰 희박한 곳만 채운 맵. 점 2,201,506개.
로그에 `Raw map points: 2201506` 이 나오면 이 맵이다. 적용 직전 맵은 `maps/map_backup_before_align_20261110_190813`, 노드 2.4·2.6 이동 전 그래프는 `config/local_graph_backup_20261110_190001.json`.

위치 매칭 설정(`hrs_robot.launch.py`)도 이미 반영돼 있다. `ndt_epsilon` 0.0001, 맵 반경 12 m, 스캔 1~12 m, 천장 포함, 매칭 2 Hz.

`~/scans_v2_clean.pcd` 는 시작/끝 어긋남을 다시 맞춘 맵이다. 노드 좌표가 같이 움직여서 아직 로봇에는 넣지 않았다.

원본 점 범위는 대략 x -19~62, y -74~38 이다. 합친 결과의 범위가 이 안을 포함하지 않으면 출발 방향이 달랐거나 Global shift가 들어간 것이니 덮어쓰지 않는다.

## 기존에 맵을 만든 방법

전체 교체용 순서다. 새 구역만 붙일 때는 아래 "같은 출발점에서 구역 추가"를 쓴다.

```text
./map.sh record → ./map.sh build → (확인) → ./map.sh apply
```

1. 터미널 1에서 `cd ~/amr_ws && ./map.sh record`, 터미널 2에서 `tele`.
   출발 위치와 방향을 바닥에 표시하고, 0.1~0.15 m/s 로 돈 뒤 그 자리로 돌아온다. `Ctrl+C` 로 녹화를 끝낸다.
   bag 은 `~/map_bags/map_날짜시간/` 에 생긴다.
2. `./map.sh build` 는 가장 최근 bag 을 GLIM으로 처리한다. 궤적 위에 원본 스캔을 5 cm voxel 로 쌓아 `src/hero/maps/map_new/` 에만 쓴다. 운영 중인 `maps/map/` 은 건드리지 않는다. 10분 이상 걸릴 수 있고 중간에 끄지 않는다.
3. `map_new/my_map.pgm` 에서 벽이 선명한지 본다.
4. 같은 사이트에서 맵 전체를 갈아끼울 때만 `./map.sh apply`. 기존 맵은 `maps/map_backup_날짜시간/` 으로 백업되고, 목적지는 유지된다.
   사이트가 바뀌어 목적지를 버릴 때만 `./map.sh apply --new-site`.
5. 로봇을 같은 출발 자세에 놓고 `./run_amr.sh`. `ros2 topic echo /ndt_match_score` 가 0.5 미만이면 양호하다.

`./map.sh apply` 는 `map_new` 로 운영 맵을 통째로 바꾼다. 새 구역만 녹화한 bag 을 apply 하면 기존 구역이 사라진다. 손으로 지운 점도 덮인다.

상태와 복구:

```bash
./map.sh status
./map.sh revert
```

## 같은 출발점에서 구역 추가

출발 자세가 같아도 따로 만든 두 맵은 구역마다 0.1~0.9 m, 몇 도씩 어긋난다. 한 번 옮기거나 돌려서는 맞지 않으므로 두 점군을 그대로 합치면 안 된다. 같은 벽이 두 겹이 되어 위치가 튀고 경로를 벗어난다(2026-11-10에 겪음).

새 bag 의 궤적을 기존 맵에 0.5초마다 정합해 기존 좌표로 옮기고, 그 궤적으로 점을 다시 쌓은 뒤, 기존 맵이 희박하거나 없는 곳만 채운다. 기존 맵 점과 목적지 좌표는 그대로다.

1. `./map.sh record` 후 `tele` 로 새 구역을 돈다. 기존 복도와 일부는 겹치게 지난다.
2. 같은 bag 으로 GLIM 궤적을 만든다(`glim_offline_map.sh <bag> ~/map_add_work/scans_rebuild.pcd`, 궤적은 `~/map_add_work/traj_lidar.txt`).
3. 기존 맵에 맞추고, 다시 쌓고, 합친다. 기준 맵은 운영 맵이 아닌 깨끗한 백업을 쓴다.

```bash
cd ~/amr_ws/src/hero/scripts
W=~/map_add_work/align; BAG=~/map_bags/map_날짜시간; REF=../maps/map_backup_manual_20261110_134558/scans.pcd
python3 map_align_bag.py $BAG ~/map_add_work/traj_lidar.txt $REF $W          # 약 15분
python3 glim_traj_densify.py $BAG $W $W/scans_aligned.pcd --voxel 0.05        # 약 5분
python3 map_merge_aligned.py $REF $W/scans_aligned.pcd $W/traj_lidar.txt $W/scans_final.pcd \
  --graph ../config/local_graph.json
python3 pcd_to_2dmap.py $W/scans_final.pcd $W/final_2d
```

`map_align_bag.py` 끝에 나오는 "정합 없는 구간"이 경로가 있는 곳이면 멈춘다.

4. 검증한다. 신규 점수가 경로마다 현재보다 같거나 낮아야 한다.

```bash
python3 map_validate.py $W/keyframe_scans.npz $W/traj_lidar.txt ../config/local_graph.json \
  --map "현재=../maps/map/scans.pcd=../maps/map/my_map.yaml" \
  --map "신규=$W/scans_final.pcd=$W/final_2d/my_map.yaml" --out $W/validate.csv
```

5. 백업 후 `scans_final.pcd` 를 `maps/map/scans.pcd` 로, `final_2d/my_map.*` 를 `maps/map/` 으로 복사하고 `./run_amr.sh` 를 다시 켠다.

어긋난 맵 위에서 찍은 목적지는 맞춘 맵에서 벽 쪽으로 치우칠 수 있다. 좁은 복도의 노드는 맞춘 맵의 복도 중앙에 있는지 확인한다.

## 보기

```bash
python3 pcd_ply_convert.py ../maps/map/scans.pcd ~/map_now.ply
CloudCompare ~/map_now.ply
```

열 때 PLY 방식은 Apply, Global shift는 No. 색이 흰색이면 점군 선택 후 Colors를 RGB로 둔다.

## 점 지우기

벽만 가볍게 뺀다. 바닥(-0.2 m 아래)과 천장(2 m 위)은 빠진다.

```bash
python3 pcd_ply_convert.py ../maps/map/scans.pcd ~/map_body.ply --zmin -0.2 --zmax 2.0 --voxel 0.1
python3 pcd_ply_convert.py ../maps/map/scans.pcd ~/map_ceiling.ply --zmin 2.0 --zmax 3.5 --voxel 0.1
CloudCompare ~/map_body.ply
```

CloudCompare: 점군 선택 → 가위(Edit → Segment) → 지울 곳을 왼쪽 클릭으로 둘러싸고 오른쪽 클릭으로 닫기 → Segment Out → 체크(✓) → 쓰레기 점군 Delete → 남은 점군만 File → Save.

저장은 PLY, Binary, 예: `~/Documents/map_body_edited.ply`.

천장과 합쳐서 로봇 맵에 넣기:

```bash
python3 pcd_ply_convert.py ~/Documents/map_body_edited.ply ~/map_ceiling.ply ~/scans_edited.pcd
cp ../maps/map/scans.pcd ../maps/map/scans_before_edit.pcd
cp ~/scans_edited.pcd ../maps/map/scans.pcd
```

합칠 때 나오는 x, y 범위가 원본과 비슷해야 한다. 원본은 대략 x -19~62, y -74~38. 범위가 크게 다르면 Global shift가 들어간 것이니 덮어쓰지 않는다.

통로 자체가 바뀌었으면 2D도 다시 만든다.

```bash
python3 pcd_to_2dmap.py ~/scans_edited.pcd /tmp/map_edited
cp /tmp/map_edited/my_map.pgm /tmp/map_edited/my_map.yaml ../maps/map/
```

되돌리기:

```bash
cp ../maps/map/scans_before_edit.pcd ../maps/map/scans.pcd
```

PGM까지 바꿨으면 `map_backup_manual_*` 또는 `./map.sh revert` 로 같이 되돌린다.

## 경로 위 점 한 번에 지우기

맵을 만들 때 로봇이 지나간 자리(가로 0.4 m, 라이다 기준 높이 -0.6~1.3 m)를 지운다. 궤적은 그 맵을 만든 GLIM 덤프여야 한다.

```bash
python3 map_clear_path.py ~/map_body.ply ~/map_body_clean.ply \
  --traj ~/glim_dumps/site_20261022/traj_lidar.txt --radius 0.4
CloudCompare ~/map_body_clean.ply ~/map_body_clean_removed.ply
```

`_removed.ply` 가 지운 점이다. 확인 후 위 "합쳐서 넣기"에서 body 파일만 `map_body_clean.ply` 로 바꿔 실행한다.

## 정면 180°만 다시 쌓기

새 녹화가 필요 없다. 기존 bag과 GLIM 경로로, 라이다 정면 180°만 쌓는다. 10분 넘게 걸린다.

```bash
source /opt/ros/humble/setup.bash
python3 glim_traj_densify.py \
  ~/map_bags/map_20261021_140731 \
  ~/glim_dumps/site_20261022 \
  ~/scans_front180.pcd \
  --voxel 0.05 --fov-deg 180
```

만든 PCD를 다시 body/ceiling PLY로 나눈 뒤, 점 지우기나 경로 삭제를 하고 `scans.pcd` 에 넣는다.
`--fov-deg` 기본값은 360이라 `./map.sh build` 동작은 바뀌지 않는다. `./map.sh apply` 를 하면 손으로 지운 내용이 `map_new` 전체로 바뀐다.
