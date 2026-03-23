#!/bin/bash

# Start Gazebo simulation with vision systems for BOTH red and blue robots
# This script starts the simulation and launches vision systems in the background

echo "========================================"
echo "🚀 启动仿真环境 + 红蓝双方视觉系统"
echo "========================================"

source install/setup.bash

# Launch Gazebo simulation
echo "📍 步骤 1/3: 启动 Gazebo 仿真..."
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py &
GAZEBO_PID=$!

# Wait for Gazebo to start
echo "⏳ 等待 Gazebo 启动 (10秒)..."
sleep 10

# Launch blue robot vision system
echo "📍 步骤 2/3: 启动蓝方视觉系统..."
ros2 launch pb2025_vision_bringup rm_vision_simulation_launch.py \
  namespace:=blue_standard_robot1 \
  use_sim_time:=True \
  use_rviz:=False &
BLUE_VISION_PID=$!

sleep 2

# Launch red robot vision system  
echo "📍 步骤 3/3: 启动红方视觉系统..."
ros2 launch pb2025_vision_bringup rm_vision_simulation_launch.py \
  namespace:=red_standard_robot1 \
  use_sim_time:=True \
  use_rviz:=False &
RED_VISION_PID=$!

echo ""
echo "✅ 启动完成!"
echo "========================================"
echo "⚠️  请在 Gazebo 中点击左下角的 '启动' 按钮"
echo "========================================"
echo ""
echo "🎮 下一步: 在新终端运行网页控制端"
echo "   python3 src/rmu_gazebo_simulator/rmu_gazebo_simulator/scripts/player_web/main_vision.py"
echo ""
echo "按 Ctrl+C 停止所有服务..."

# Cleanup on exit
trap "echo '停止所有服务...'; kill $GAZEBO_PID $BLUE_VISION_PID $RED_VISION_PID 2>/dev/null" EXIT

wait

