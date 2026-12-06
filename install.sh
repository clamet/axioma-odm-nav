#!/usr/bin/env bash
# Axioma_robot + ODM 파이프라인 연동 설치 스크립트 (여러 번 실행해도 안전)
# 사용: AXIOMA_WS=~/ros2/axioma_ws PIPELINE=~/odm-to-gazebo-terrain-pipeline ./install.sh [--keep-camera]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
AXIOMA_WS="${AXIOMA_WS:-$HOME/ros2/axioma_ws}"
PIPELINE="${PIPELINE:-$HOME/odm-to-gazebo-terrain-pipeline}"
KEEP_CAMERA=0; [[ "${1:-}" == "--keep-camera" ]] && KEEP_CAMERA=1

GZ=$(find "$AXIOMA_WS/src" -type d -path "*axioma_gazebo" -not -path "*/install/*" -not -path "*/build/*" | head -1)
[[ -n "$GZ" && -f "$GZ/setup.py" ]] || { echo "axioma_gazebo 패키지를 $AXIOMA_WS/src 에서 못 찾았습니다"; exit 1; }
[[ -f "$PIPELINE/templates/world.sdf.in" ]] || { echo "ODM 파이프라인을 $PIPELINE 에서 못 찾았습니다"; exit 1; }
echo "Axioma axioma_gazebo: $GZ"; echo "ODM 파이프라인: $PIPELINE"

# 1) launch 파일
cp "$HERE"/axioma_gazebo/launch/*.launch.py "$GZ/launch/"
echo "[1] launch 파일 복사 완료"

# 2) Axioma 로봇 모델 패치
M="$GZ/models/axioma_v2/model.sdf"
[[ -f "$M.orig" ]] || cp "$M" "$M.orig"
# 바퀴 옆방향 마찰 0.05 -> 0.3 (산악 옆경사에서 미끄러짐 방지)
sed -i 's|<mu>0.05</mu>|<mu>0.3</mu>|' "$M"
# ZED 카메라 경량화 (CPU 렌더링 환경용, --keep-camera 로 생략)
if [[ $KEEP_CAMERA -eq 0 ]]; then
  sed -i -e 's|<update_rate>15</update_rate>|<update_rate>5</update_rate>|' \
         -e 's|<width>640</width>|<width>320</width>|' -e 's|<height>360</height>|<height>180</height>|' "$M"
fi
echo "[2] model.sdf 패치 완료 (원본: model.sdf.orig)"

# 3) ODM 월드 템플릿에 IMU/Contact 시스템 추가
T="$PIPELINE/templates/world.sdf.in"
if ! grep -q "gz-sim-imu-system" "$T"; then
  [[ -f "$T.orig" ]] || cp "$T" "$T.orig"
  sed -i '/<\/plugin>/a\    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>\n    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>' "$T"
fi
echo "[3] 월드 템플릿 패치 완료"

# 4) 파이프라인 스크립트
cp "$HERE"/pipeline_scripts/*.py "$PIPELINE/scripts/"
echo "[4] 파이프라인 스크립트 복사 완료"

# 5) 편의 명령 simclean
if ! grep -q "alias simclean" "$HOME/.bashrc"; then
  echo 'alias simclean="pkill -9 -f \"ign gazebo\"; pkill -9 -f \"gz sim\"; pkill -9 -f parameter_bridge; pkill -9 -f rviz2; pkill -9 -f teleop_gui; pkill -9 -f gt_localizer"' >> "$HOME/.bashrc"
fi
echo "[5] simclean alias 등록"

# 6) 빌드
if command -v colcon >/dev/null; then
  (cd "$AXIOMA_WS" && colcon build --symlink-install --packages-select axioma_gazebo)
else
  echo "[6] colcon 이 없어 빌드를 건너뜀. ROS 2 Humble 을 source 한 뒤: cd $AXIOMA_WS && colcon build --symlink-install"
fi
echo "설치 완료. 다음: ./prepare_dataset.sh <데이터셋 경로>"
