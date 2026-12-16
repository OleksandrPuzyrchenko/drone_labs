#!/usr/bin/env bash
set -eo pipefail

# Dynamically spawns an obstacle box into the running Ignition Gazebo world (Scenario T4 / Defense)
# Usage:
#   ./scripts/spawn_obstacle.sh [x] [y] [name] [size_x] [size_y] [size_z]
# Example (central corridor of Fuel maze on Route R04):
#   ./scripts/spawn_obstacle.sh -3.15 -2.21 dynamic_obstacle_1 0.50 0.50 2.3

OBS_X="${1:--3.15}"
OBS_Y="${2:--2.21}"
OBS_NAME="${3:-dynamic_obstacle_1}"
SIZE_X="${4:-0.50}"
SIZE_Y="${5:-0.50}"
SIZE_Z="${6:-2.3}"
WORLD_NAME="${WORLD_NAME:-course_project_world}"

# Place center at z = SIZE_Z / 2 so obstacle sits on the ground and intersects z=1.48m LiDAR plane
OBS_Z="$(python3 -c "print(float('${SIZE_Z}') / 2.0)")"

SDF_CONTENT="<sdf version='1.7'><model name='${OBS_NAME}'><static>true</static><pose>${OBS_X} ${OBS_Y} ${OBS_Z} 0 0 0</pose><link name='link'><collision name='col'><geometry><box><size>${SIZE_X} ${SIZE_Y} ${SIZE_Z}</size></box></geometry></collision><visual name='vis'><geometry><box><size>${SIZE_X} ${SIZE_Y} ${SIZE_Z}</size></box></geometry><material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse></material></visual></link></model></sdf>"

echo "Spawning dynamic obstacle '${OBS_NAME}' at (${OBS_X}, ${OBS_Y}, ${OBS_Z}) [size: ${SIZE_X}x${SIZE_Y}x${SIZE_Z} m] in world '${WORLD_NAME}'..."

ign service -s "/world/${WORLD_NAME}/create" \
  --reqtype ignition.msgs.EntityFactory \
  --reptype ignition.msgs.Boolean \
  --timeout 3000 \
  --req "sdf: \"${SDF_CONTENT}\""

echo "Obstacle '${OBS_NAME}' spawn request sent."

