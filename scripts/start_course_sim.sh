#!/usr/bin/env bash
set -eo pipefail

# Запуск симулятора курсового проєкту
# Використання:
#   ./scripts/start_course_sim.sh maze        # Політ 1 / T1 / T2: чистий лабіринт
#   ./scripts/start_course_sim.sh obstacles   # Політ 2 / T3 / T4 / T5: лабіринт + статична перешкода

WORLD_MODE="${1:-maze}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
ARDUPILOT_GAZEBO_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/ardupilot_gazebo}"
ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"

export DISPLAY="${DISPLAY:-:0}"

case "$WORLD_MODE" in
  maze|flight1|t1|t2)
    WORLD_FILE="$PROJECT_ROOT/src/fpv_course_project/worlds/course_fuel_maze.sdf"
    ;;
  obstacles|static|flight2|t3|t4|t5)
    WORLD_FILE="$PROJECT_ROOT/src/fpv_course_project/worlds/course_fuel_maze_obstacles.sdf"
    ;;
  *)
    echo "Невідомий режим світу: '$WORLD_MODE'. Використовуйте 'maze' або 'obstacles'." >&2
    exit 1
    ;;
esac

if [ ! -f "$WORLD_FILE" ]; then
  echo "Файл світу не знайдено: $WORLD_FILE" >&2
  exit 1
fi

"$SCRIPT_DIR/stop_course_sim.sh" >/dev/null 2>&1 || true
sleep 1

HOST_IP="$(ip route show default 2>/dev/null | awk '{print $3}')"
[ -z "$HOST_IP" ] && HOST_IP="192.168.64.1"
echo "output add ${HOST_IP}:14550" > "$HOME/.mavinit.scr"

export IGN_GAZEBO_RESOURCE_PATH="$PROJECT_ROOT/src/fpv_course_project/models:$ARDUPILOT_GAZEBO_DIR/models:$ARDUPILOT_GAZEBO_DIR/worlds:${IGN_GAZEBO_RESOURCE_PATH:-}"

echo "=================================================================="
echo " Курсовий проєкт (Варіант 18 — R04, Dijkstra 8-зв'язна, Лабіринт)"
echo " Світ:    $WORLD_FILE"
echo " Host IP: $HOST_IP (MAVLink -> ${HOST_IP}:14550)"
echo "=================================================================="

echo "[1/4] Запуск Micro-XRCE-DDS-Agent (UDP :2019)..."
MicroXRCEAgent udp4 -p 2019 > /tmp/micro_xrce_agent.log 2>&1 &

echo "[2/4] Запуск Ignition Gazebo Sim (Iris + 2D LiDAR)..."
ign gazebo -v4 -r "$WORLD_FILE" > /tmp/gazebo_course.log 2>&1 &
sleep 5

echo "[3/4] Запуск ros_gz_bridge (/odometry та /scan)..."
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
ros2 run ros_gz_bridge parameter_bridge \
  '/model/iris/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry' \
  '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan' \
  --ros-args -r /model/iris/odometry:=/odometry > /tmp/ros_gz_bridge_course.log 2>&1 &
sleep 2

echo "[4/4] Запуск ArduPilot SITL (ArduCopter + DDS)..."
cd "$ARDUPILOT_DIR/ArduCopter"
sim_vehicle.py \
  -v ArduCopter \
  -f gazebo-iris \
  --model JSON \
  -N \
  --enable-DDS \
  --add-param-file="$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm" \
  --add-param-file="$ARDUPILOT_DIR/Tools/ros2/ardupilot_sitl/config/default_params/dds_use_ns.parm" \
  --console
