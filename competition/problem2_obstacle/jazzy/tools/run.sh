#!/usr/bin/env bash
set -e
TASK_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$TASK_ROOT"
TASK_DISTRO=jazzy
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != "$TASK_DISTRO" ]]; then
  echo "새 터미널에서 이 ZIP의 ROS 2 $TASK_DISTRO를 사용하세요." >&2
  exit 1
fi
if [[ "$TASK_DISTRO" != humble && "$TASK_DISTRO" != jazzy ]]; then
  echo 'ROS 2 Humble 또는 Jazzy를 사용하세요.' >&2
  exit 1
fi
source "/opt/ros/$TASK_DISTRO/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-119}"
if [[ "$TASK_DISTRO" == humble ]]; then
  export ROS_LOCALHOST_ONLY=1
else
  unset ROS_LOCALHOST_ONLY
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
fi
export GZ_PARTITION="${GZ_PARTITION:-obstacle_course_${ROS_DOMAIN_ID}}"
export IGN_PARTITION="${IGN_PARTITION:-$GZ_PARTITION}"
MODE="${1:-run}"
if [[ $# -gt 0 ]]; then shift; fi
case "$MODE" in
  run|build) ;;
  *) echo '사용법: bash tools/run.sh run|build [실행 인자]' >&2; exit 2 ;;
esac
if [[ "$MODE" == build || ! -f install/obstacle_course/lib/obstacle_course/safety ]]; then
  colcon build --symlink-install --base-paths src
fi
source install/setup.bash
if [[ "$MODE" == build ]]; then exit; fi
exec ros2 launch obstacle_course obstacle.launch.py mode:=student "$@"
