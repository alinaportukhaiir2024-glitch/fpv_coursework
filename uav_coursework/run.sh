#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
MODE="${1:-run}"

source /opt/ros/jazzy/setup.bash 2>/dev/null || source /opt/ros/humble/setup.bash

case "$MODE" in
  test)
    cd "$SCRIPT_DIR"
    pytest -v
    ;;
  build)
    cd "$WS_DIR"
    colcon build --packages-select uav_coursework --symlink-install
    ;;
  run)
    cd "$WS_DIR"
    colcon build --packages-select uav_coursework --symlink-install
    source "$WS_DIR/install/setup.bash"
    ros2 run uav_coursework mission_node --ros-args --params-file "$SCRIPT_DIR/config/variant16.yaml"
    ;;
  *)
    echo "Використання: $0 {run|test|build}"
    exit 1
    ;;
esac