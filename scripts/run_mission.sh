#!/usr/bin/env bash
set -eo pipefail

# Запуск автономної місії (Варіант 18)
# Приклади:
#   # Відео — Політ 1 (чистий лабіринт):
#   ./scripts/run_mission.sh scenario_name:=Flight1_maze_only
#
#   # Відео — Політ 2 (лабіринт + статична перешкода + авто-спавн випадкової динамічної перешкоди):
#   ./scripts/run_mission.sh scenario_name:=Flight2_static_and_dynamic auto_spawn_dynamic_obstacle:=true
#
#   # Сценарій T5 (3 експерименти згладжування):
#   ./scripts/run_mission.sh smoothing_mode:=none scenario_name:=T5_none
#   ./scripts/run_mission.sh smoothing_mode:=one_iteration scenario_name:=T5_one_iter
#   ./scripts/run_mission.sh smoothing_mode:=until_converged scenario_name:=T5_converged

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"
CONFIG_FILE="$PROJECT_ROOT/src/fpv_course_project/config/variant18.yaml"

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
if [ ! -f "$PROJECT_ROOT/install/setup.bash" ]; then
  echo "Workspace не зібрано. Спочатку виконайте: colcon build --symlink-install" >&2
  exit 1
fi
# shellcheck disable=SC1091
source "$PROJECT_ROOT/install/setup.bash"

cd "$PROJECT_ROOT"
exec ros2 launch fpv_course_project course_project.launch.py \
  config_file:="$CONFIG_FILE" \
  results_dir:="$PROJECT_ROOT/results" \
  "$@"
