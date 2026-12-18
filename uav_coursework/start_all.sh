#!/usr/bin/env bash
set -eo pipefail

# --- Налаштування шляхів (за потреби підправте під себе) ---
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
GZ_PLUGIN_DIR="${GZ_PLUGIN_DIR:-$HOME/ardupilot_gazebo}"
WORLD_FILE="${WORLD_FILE:-iris_runway.sdf}"
PARAMS_FILE="$SCRIPT_DIR/config/variant16.yaml"

# Завантаження ROS 2
if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
else
  echo "[ПОМИЛКА] ROS 2 (jazzy/humble) не знайдено!"
  exit 1
fi

# Масив PID для коректного завершення всіх процесів при Ctrl+C
PIDS=()
cleanup() {
  echo ""
  echo "[STOP] Зупинка всіх процесів симуляції..."
  for pid in "${PIDS[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
  echo "[DONE] Усі процеси зупинено."
}
trap cleanup INT TERM EXIT

# 1. Збірка пакета
echo "[1/6] Збірка uav_coursework..."
cd "$WS_DIR"
colcon build --packages-select uav_coursework --symlink-install
source "$WS_DIR/install/setup.bash"

# 2. Запуск Gazebo Sim
echo "[2/6] Запуск Gazebo Sim ($WORLD_FILE)..."
export GZ_SIM_RESOURCE_PATH="$GZ_PLUGIN_DIR/models:$GZ_PLUGIN_DIR/worlds:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$GZ_PLUGIN_DIR/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
LIBGL_ALWAYS_SOFTWARE=1 gz sim -v4 -r "$WORLD_FILE" > /tmp/gz_sim.log 2>&1 &
PIDS+=($!)
sleep 5

# 3. Запуск ArduPilot SITL
echo "[3/6] Запуск ArduPilot SITL..."
(
  cd "$ARDUPILOT_DIR"
  Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --no-rebuild --no-mavproxy
) > /tmp/ardupilot_sitl.log 2>&1 &
PIDS+=($!)
echo "      Очікування ініціалізації EKF (15 сек)..."
sleep 15

# 4. Запуск ros_gz_bridge (LiDAR -> /scan)
echo "[4/6] Запуск ros_gz_bridge для /scan..."
ros2 run ros_gz_bridge parameter_bridge \
  /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  > /tmp/ros_gz_bridge.log 2>&1 &
PIDS+=($!)
sleep 2

# 5. Запуск SLAM (формує /map зі /scan)
echo "[5/6] Запуск slam_toolbox для /map..."
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true \
  > /tmp/slam_toolbox.log 2>&1 &
PIDS+=($!)
sleep 3

# 6. Запуск моста ArduPilotBridge (/odom, /cmd_vel, сервіси)
echo "[6/6] Запуск ardupilot_bridge..."
ros2 run uav_coursework ardupilot_bridge > /tmp/ardupilot_bridge.log 2>&1 &
PIDS+=($!)
sleep 4

echo "=========================================="
echo " Уся симуляція запущена! Запуск mission_node..."
echo " Логи окремих компонентів: /tmp/*.log"
echo " Для повної зупинки натисніть Ctrl+C"
echo "=========================================="

# Запуск mission_node у поточному терміналі
ros2 run uav_coursework mission_node --ros-args --params-file "$PARAMS_FILE"