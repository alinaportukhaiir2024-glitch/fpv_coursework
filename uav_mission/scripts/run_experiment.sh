#!/usr/bin/env bash
for V in 0.4 0.6 0.8 1.0 1.2; do
  for N in 1 2 3; do
    echo "=== max_speed=${V}, run ${N} ==="
    ros2 launch uav_mission mission.launch.py max_speed:=${V} run_id:=v${V}_r${N}
  done
done
