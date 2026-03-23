#!/bin/bash

# 启动网页控制端 (带视觉系统版本)
# Usage: ./web_with_vision.sh [robot_name]
# Default robot_name: blue_standard_robot1

ROBOT_NAME="${1:-blue_standard_robot1}"

echo "========================================"
echo "启动网页控制端 (带视觉)"
echo "机器人: ${ROBOT_NAME}"
echo "网页地址: http://localhost:5000/"
echo "========================================"

cd "$(dirname "$0")"
python3 ../rmu_gazebo_simulator/scripts/player_web/main_vision.py ${ROBOT_NAME}
