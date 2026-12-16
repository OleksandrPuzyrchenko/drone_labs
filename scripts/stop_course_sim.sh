#!/usr/bin/env bash
set -u

echo "Зупинка всіх процесів симуляції та ROS 2..."
pkill -9 -f "mission_node" 2>/dev/null || true
pkill -9 -f "mapper_node" 2>/dev/null || true
pkill -9 -f "sim_vehicle.py" 2>/dev/null || true
pkill -9 -f "mavproxy.py" 2>/dev/null || true
pkill -9 -f "arducopter" 2>/dev/null || true
pkill -9 -f "ign gazebo" 2>/dev/null || true
pkill -9 -f "parameter_bridge" 2>/dev/null || true
pkill -9 -f "MicroXRCEAgent" 2>/dev/null || true
killall -9 xterm 2>/dev/null || true
killall -9 ruby 2>/dev/null || true
echo "Симуляцію зупинено."
