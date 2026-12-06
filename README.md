# Axioma 로봇 × ODM 산악 지형: 경사를 고려한 경로 탐색 (ROS 2 Humble + Gazebo Fortress)

드론 사진 → OpenDroneMap(ODM) → Gazebo 지형을 만들고, 그 위에서 [Axioma_robot](https://github.com/MrDavidAlv/Axioma_robot)이
DEM 경사 비용 맵을 이용해 Nav2로 완만한 길을 찾아 주행하게 만드는 연동 패키지입니다.

```
ODM DEM(dsm.tif) ──► 경사 비용 맵(0~99, 10°↑ 통행불가) ──► Nav2 (SmacPlanner2D)
ODM 메시 ─────────► Gazebo 월드 ──► Axioma 주행 ──► Gazebo 실제 위치로 map→odom 보정
```

## 필요한 것
- Ubuntu 22.04 (WSL2 가능) + ROS 2 Humble + Gazebo Fortress (`ros-humble-ros-gz`)
- `ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-smac-planner ros-humble-robot-localization ros-humble-rtabmap-ros`
- Axioma_robot 워크스페이스 (예: `~/ros2/axioma_ws`, Axioma README대로 빌드)
- ODM → Gazebo 파이프라인 (`odm-to-gazebo-terrain-pipeline`, 예: `~/odm-to-gazebo-terrain-pipeline`) 과 그 `.venv`
  - `.venv` 에 추가: `pip install trimesh fast-simplification` (충돌 메시 단순화를 쓸 때만)

## 구성
| 파일 | 들어가는 곳 | 역할 |
|---|---|---|
| `axioma_gazebo/launch/odm_terrain.launch.py` | Axioma `axioma_gazebo/launch` | ODM 월드에 Axioma 스폰 (Gazebo+브리지+EKF+RViz+조종 GUI) |
| `axioma_gazebo/launch/odm_nav.launch.py` | 〃 | map_server + Nav2 + 내비게이션 RViz |
| `axioma_gazebo/launch/odm_full_nav.launch.py` | 〃 | 위 둘 + 실제 위치 보정을 한 번에 |
| `pipeline_scripts/build_axioma_costmap.py` | 파이프라인 `scripts/` | DEM → 경사 비용 맵 (Gazebo 좌표 정렬) |
| `pipeline_scripts/make_terrain_nav2_params.py` | 〃 | Axioma Nav2 설정 → 산악용 (라이다·AMCL 제거, 비용 반영 플래너) |
| `pipeline_scripts/gt_localizer.py` | 〃 | Gazebo 실제 위치로 map→odom 보정 (시뮬레이션용 AMCL 대체) |
| `pipeline_scripts/simplify_collision.py` | 〃 | (선택) 충돌 메시 단순화 |
| `install.sh` | – | 위 파일 배치 + 아래 패치 적용 + 빌드 (반복 실행 안전) |
| `prepare_dataset.sh` | – | 데이터셋별: 센서 없는 월드, 비용 맵, Nav2 파라미터 생성 |

`install.sh` 가 적용하는 패치 (원본은 `.orig` 로 백업):
- Axioma `model.sdf`: 바퀴 옆방향 마찰 `0.05 → 0.3` (옆경사에서 미끄러짐 방지), ZED 카메라 `640x360@15Hz → 320x180@5Hz` (`--keep-camera` 로 생략)
- 파이프라인 `templates/world.sdf.in`: `gz-sim-imu-system`, `gz-sim-contact-system` 추가 (없으면 `/imu` 가 아예 안 나옴)
- `~/.bashrc`: `simclean` 명령 (남아 있는 Gazebo/브리지/RViz 프로세스 강제 종료)

## 처음부터 따라하기
```bash
# 0) 이 폴더에서
AXIOMA_WS=~/ros2/axioma_ws PIPELINE=~/odm-to-gazebo-terrain-pipeline bash install.sh
source ~/.bashrc

# 1) 파이프라인에서 월드 생성 (Makeconfig 의 DATASET_DIR 설정 후)
cd ~/odm-to-gazebo-terrain-pipeline && source .venv/bin/activate
make world            # 출력의 'Suggested ROBOT_Z near origin' 값을 메모 → spawn_z
deactivate

# 2) 데이터셋 준비 (경사 기준: 4° 이하 비용 0, 10° 초과 통행 불가)
cd <이 폴더> && bash prepare_dataset.sh ~/datasets/sample_terrain 4 10
#   결과 확인: ~/datasets/sample_terrain/terrain/axioma_costmap_preview.png
#   (초록=평탄, 노랑~주황=비용, 빨강=통행 불가), axioma_costmap_info.json 의 mode 가 'georef' 면 좌표 정렬 OK

# 3) 실행
simclean; source ~/ros2/axioma_ws/install/setup.bash
ros2 launch axioma_gazebo odm_full_nav.launch.py dataset:=$HOME/datasets/sample_terrain spawn_z:=<1번 값>
#   15초 뒤 RViz 가 뜨면 상단 '2D Goal Pose' 로 목표 지정
```
주요 인자: `world_file:=generated_world.sdf`(센서 켜기, GPU 필요) · `world_name:=ortho_world` · `use_teleop:=true` · `nav_delay:=15.0`

주행만 해볼 때:
```bash
ros2 launch axioma_gazebo odm_terrain.launch.py \
  world:=$HOME/datasets/sample_terrain/gazebo_world/test_nosensor_full.sdf spawn_z:=<값>
```

## 알려진 제약 / 문제 해결
- **WSL2 + Gazebo Fortress 는 GPU 렌더링 불가** (Garden/Harmonic 에서만 수정됨). `LIBGL_ALWAYS_SOFTWARE=1` 로 CPU 렌더링 시
  카메라·라이다를 켜면 실시간의 ~5%로 느려짐 → 기본값으로 센서를 끈 월드(`test_nosensor_full.sdf`) 사용.
  IMU·휠 오도메트리·EKF 는 정상 동작. 센서까지 쓰려면 네이티브 Ubuntu 권장.
  - `GALLIUM_DRIVER=d3d12` 로 GPU 를 켜면 Fortress GUI 가 검은 화면/크래시.
- **실행 전 항상 `simclean`**: 이전 Gazebo 서버가 남아 있으면 두 서버가 엉켜 `/clock` 이 멈추거나 엉뚱한 월드가 보임.
- **로봇이 지면에 박힘**: 충돌 메시를 너무 단순화하면 생김. 원본 메시 충돌을 권장 (`simplify_collision.py` 는 물리 성능이 문제일 때만).
- **Axioma 크기 한계**: 바퀴 반지름 3.8 cm 의 소형 실내 로봇. 원래 검증된 경사는 ~9°. 비용 맵 기준(`--max-slope`)을 이에 맞춤.
- **경로가 1초마다 바뀜**: Axioma BT(`rover_bt.xml`) 가 1 Hz 재계획 — 정상.
- **위치 보정(gt_localizer) 사용 시 `static_map_odom` 을 켜지 말 것** (map→odom 발행자 충돌).
- 비용 맵 좌표 정렬은 `odm_georeferencing/coords.txt` 오프셋 + 메시 중심 기준(`build_world.py` 와 동일).
  `coords.txt` 가 없으면 DEM 중심 = 월드 원점으로 가정하므로 정렬을 눈으로 확인할 것.

## 라이선스
Axioma_robot 은 Apache-2.0 입니다. 이 패키지의 `odm_terrain.launch.py` 등은 Axioma 의 `simulation.launch.py` 를 그대로 include 하며,
`install.sh` 는 원본 파일을 백업한 뒤 수정합니다.
ODM→Gazebo 파이프라인(odm-to-gazebo-terrain-pipeline)은 MIT 라이선스입니다.
