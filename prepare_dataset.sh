#!/usr/bin/env bash
# ODM 데이터셋 -> (센서 없는) Gazebo 월드 + Axioma 경사 비용 맵 + Nav2 파라미터
# 먼저 파이프라인에서 make world (그리고 make heightmap 등) 가 끝나 있어야 함.
# 사용: ./prepare_dataset.sh ~/datasets/sample_terrain [comfort_deg] [max_deg]
set -euo pipefail
DS="$(realpath "${1:?데이터셋 경로를 주세요}")"
COMFORT="${2:-4}"; MAXS="${3:-10}"
AXIOMA_WS="${AXIOMA_WS:-$HOME/ros2/axioma_ws}"
PIPELINE="${PIPELINE:-$HOME/odm-to-gazebo-terrain-pipeline}"
W="$DS/gazebo_world/generated_world.sdf"
[[ -f "$W" ]] || { echo "$W 가 없습니다. 파이프라인에서 make world 먼저 실행"; exit 1; }

# 센서 렌더링을 끈 월드 (WSL 등 GPU 없는 환경에서 정상 속도)
sed '/gz-sim-sensors-system/,/<\/plugin>/d' "$W" > "$DS/gazebo_world/test_nosensor_full.sdf"
echo "[1] $DS/gazebo_world/test_nosensor_full.sdf"

PY=python3; [[ -f "$PIPELINE/.venv/bin/python" ]] && PY="$PIPELINE/.venv/bin/python"
"$PY" "$PIPELINE/scripts/build_axioma_costmap.py" --dataset "$DS" --comfort-slope "$COMFORT" --max-slope "$MAXS"
NAV=$(find "$AXIOMA_WS/src" -path "*axioma_navigation/config/nav2_params.yaml" | head -1)
"$PY" "$PIPELINE/scripts/make_terrain_nav2_params.py" "$NAV" "$DS/terrain/axioma_nav2_terrain.yaml"
echo "준비 완료. 실행: simclean; source $AXIOMA_WS/install/setup.bash; ros2 launch axioma_gazebo odm_full_nav.launch.py dataset:=$DS"
