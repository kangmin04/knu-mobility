#!/usr/bin/env bash
set -e
TASK_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$TASK_ROOT"
TASK_DISTRO=jazzy
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != "$TASK_DISTRO" ]]; then
  echo "이 ZIP은 ROS 2 $TASK_DISTRO 용입니다. 새 터미널에서 실행하세요." >&2
  exit 1
fi
if [[ ! -f /opt/ros/$TASK_DISTRO/setup.bash ]]; then
  echo "ROS 2 $TASK_DISTRO 설치가 필요합니다. README.md를 확인하세요." >&2
  exit 1
fi
source "/opt/ros/$TASK_DISTRO/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-49}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
MODE="${1:-gazebo}"
if [[ $# -gt 0 ]]; then shift; fi
case "$MODE" in
  gazebo|build) ;;
  *) echo '사용법: bash tools/run.sh gazebo|build [launch 인자]' >&2; exit 2 ;;
esac
if [[ "$MODE" == build || ! -f install/race_sim/lib/race_sim/simulator ]]; then
  colcon build --symlink-install --base-paths src \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
fi
source install/setup.bash
if [[ "$MODE" == build ]]; then exit; fi
export GZ_PARTITION="${GZ_PARTITION:-picar_sim_${ROS_DOMAIN_ID}}"
export IGN_PARTITION="${IGN_PARTITION:-$GZ_PARTITION}"
exec ros2 launch race_sim race.launch.py backend:=gazebo controller:=skeleton course:=arena "$@"
