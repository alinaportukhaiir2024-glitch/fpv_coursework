#!/usr/bin/env bash
SIM=$HOME/uav_sim
LOGS=$SIM/logs
WORLD=uav_maze
mkdir -p "$LOGS" "$SIM/sitl"

eval "$(grep -hE '^(export (GZ_|IGN_|PATH=)|source )' "$HOME/.bashrc" 2>/dev/null)"
source /opt/ros/humble/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
export LIBGL_ALWAYS_SOFTWARE=1
export DISPLAY=${DISPLAY:-:0}
[ -d /mnt/wslg/runtime-dir ] && export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}
export QT_QPA_PLATFORM=xcb
export GZ_SIM_RESOURCE_PATH="$SIM/models:$SIM/worlds:${GZ_SIM_RESOURCE_PATH:-}"

bg() { local n=$1; shift; setsid nohup "$@" >"$LOGS/$n.log" 2>&1 </dev/null & }

wait_until() {
  local desc=$1 t=$2 i=0; shift 2
  printf '   чекаю: %s ' "$desc"
  while ! "$@" >/dev/null 2>&1; do
    sleep 2; i=$((i + 2)); printf '.'
    if [ "$i" -ge "$t" ]; then echo " ТАЙМАУТ"; return 1; fi
  done
  echo " ok"
}

has_lidar()       { gz topic -l 2>/dev/null | grep -qx /lidar; }
port_open()       { ss -ltn 2>/dev/null | grep -q ':5760'; }
mavros_connected(){ timeout 6 ros2 topic echo /state --once --field connected 2>/dev/null | grep -qi true; }
have_odom()       { timeout 8 ros2 topic echo /local_position/odom --once --qos-reliability best_effort --field header.frame_id 2>/dev/null | grep -qE '^[A-Za-z0-9_/.:]+$'; }
have_scan()       { timeout 8 ros2 topic echo /scan --once --field header.frame_id 2>/dev/null | grep -qE '^[A-Za-z0-9_/.:]+$'; }
have_map()        { timeout 8 ros2 topic echo /map --once --field info.width 2>/dev/null | grep -qE '^[1-9][0-9]*$'; }

stop_all() {
  for p in "gz sim" arducopter sim_vehicle mavproxy mavros_node "ros2 launch mavros" \
           parameter_bridge static_transform_publisher odom_tf.py scan_restamp.py slam_toolbox mission_node; do
    pkill -9 -f "$p" 2>/dev/null
  done
  sleep 2
}

fix() {
  python3 - <<'EOF'
import os, re
ws = os.path.expanduser('~/ros2_ws/src/uav_mission')

p = ws + '/uav_mission/mission_node.py'
s = open(p).read()
s = (s.replace("'/mavros/state'", "'/state'")
      .replace("'/mavros/local_position/odom'", "'/local_position/odom'")
      .replace("'/mavros/setpoint_velocity/cmd_vel'", "'/setpoint_velocity/cmd_vel'"))
if 'mavros_ns' not in s:
    s = s.replace("        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')",
                  "        ns = P('mavros_ns', '')\n        self.mode_cli = self.create_client(SetMode, ns + '/set_mode')")
    s = s.replace("'/mavros/cmd/arming'", "ns + '/cmd/arming'").replace("'/mavros/cmd/takeoff'", "ns + '/cmd/takeoff'")
# на армування даємо до 120 с (EKF у повільній симуляції готується довго)
s = re.sub(r">\s*20\.0:(\s*self\._enter_failsafe\('cannot arm'\))", r"> 120.0:\1", s)
open(p, 'w').write(s)

y = ws + '/config/mission.yaml'
t = open(y).read()
t = (t.replace('"/mavros/local_position/odom"', '"/local_position/odom"')
      .replace('"/mavros/setpoint_velocity/cmd_vel"', '"/setpoint_velocity/cmd_vel"')
      .replace('"/mavros/state"', '"/state"'))
if 'mavros_ns' not in t:
    t = t.replace('    odom_topic:', '    mavros_ns: ""\n    odom_topic:', 1)
t = re.sub(r'mission_timeout: *[\d.]+', 'mission_timeout: 900.0', t)
t = re.sub(r'takeoff_timeout: *[\d.]+', 'takeoff_timeout: 90.0', t)
open(y, 'w').write(t)

q = os.path.expanduser('~/uav_sim/odom_tf.py')
if os.path.exists(q):
    r = open(q).read().replace('/mavros/local_position/odom', '/local_position/odom')
    open(q, 'w').write(r)
print('файли виправлено')
EOF
  (cd "$HOME/ros2_ws" && colcon build --symlink-install --packages-select uav_mission)
  echo "Готово. Далі: $0 start"
}

start() {
  stop_all
  rm -f "$LOGS"/*.log
  [ -f "$SIM/worlds/$WORLD.sdf" ] || { echo "Немає світу. Спершу: python3 $SIM/make_sim.py"; exit 1; }
  local SIMV
  SIMV=$(command -v sim_vehicle.py || find "$HOME" -maxdepth 5 -name sim_vehicle.py -path '*Tools/autotest*' 2>/dev/null | head -1)
  [ -n "$SIMV" ] || { echo "sim_vehicle.py не знайдено (перевірте PATH до ardupilot/Tools/autotest)"; exit 1; }

  echo "[1/6] Gazebo"
  bg gazebo gz sim -v3 -s -r "$WORLD.sdf"
  sleep 5
  [ "${HEADLESS:-0}" = 1 ] || bg gazebo_gui gz sim -v3 -g
  wait_until "лідар у Gazebo" 300 has_lidar || { echo "див. $LOGS/gazebo.log"; exit 1; }

  echo "[2/6] ArduPilot SITL"
  local GP
  GP=$(find "$HOME" -maxdepth 6 -name gazebo-iris.parm -path '*default_params*' 2>/dev/null | head -1)
  { [ -n "$GP" ] && cat "$GP"; printf 'FRAME_CLASS 1\nFRAME_TYPE 1\n'; } > "$SIM/sitl_extra.parm"
  echo "   параметри рами: ${GP:-gazebo-iris.parm не знайдено, лише FRAME_CLASS/TYPE}"
  ( cd "$SIM/sitl" && bg sitl "$SIMV" -v ArduCopter -f gazebo-iris --model JSON -w --no-mavproxy --add-param-file="$SIM/sitl_extra.parm" )
  wait_until "SITL (порт 5760)" 300 port_open || { echo "див. $LOGS/sitl.log"; exit 1; }

  echo "[3/6] MAVROS"
  bg mavros ros2 launch mavros apm.launch fcu_url:=tcp://127.0.0.1:5760 timesync_rate:=0.0
  wait_until "зв'язок MAVROS з SITL" 180 mavros_connected || { echo "див. $LOGS/mavros.log і $LOGS/sitl.log"; exit 1; }
  ros2 service call /set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 32, message_rate: 20.0}" >/dev/null 2>&1 || true
  ros2 service call /set_stream_rate mavros_msgs/srv/StreamRate "{stream_id: 0, message_rate: 20, on_off: true}" >/dev/null 2>&1 || true

  echo "[4/6] Міст лідара, TF"
  bg bridge ros2 run ros_gz_bridge parameter_bridge \
      "/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"
  bg restamp python3 "$SIM/scan_restamp.py"
  wait_until "топік /scan" 120 have_scan || { echo "див. $LOGS/bridge.log"; exit 1; }
  local FRAME
  FRAME=$(timeout 15 ros2 topic echo /scan --once --field header.frame_id 2>/dev/null | grep -E '^[A-Za-z0-9_/.:]+$' | head -1)
  [ -n "$FRAME" ] || FRAME=lidar_link
  echo "   кадр лідара: $FRAME"
  bg lidar_tf ros2 run tf2_ros static_transform_publisher 0 0 0.12 0 0 0 base_link "$FRAME"
  bg odom_tf python3 "$SIM/odom_tf.py"

  echo "[5/6] SLAM"
  bg slam ros2 launch slam_toolbox online_async_launch.py \
      slam_params_file:="$SIM/slam.yaml" use_sim_time:=false

  echo "[6/6] Перевірка карти"
  wait_until "топік /map" 120 have_map || echo "   карти ще немає: див. $LOGS/slam.log (можна продовжувати, вона з'явиться після руху)"

  echo
  echo "Симуляція запущена. Логи: $LOGS"
  echo "Далі: $0 mission 0.8"
}

mission() {
  local speed=${1:-0.8}
  local run=${2:-v${speed}_r1}
  wait_until "зв'язок MAVROS" 60 mavros_connected || exit 1
  wait_until "одометрія (EKF готовий)" 300 have_odom || exit 1
  ros2 launch uav_mission mission.launch.py max_speed:="$speed" run_id:="$run"
}

experiment() {
  local speeds=${SPEEDS:-"0.4 0.6 0.8 1.0 1.2"} runs=${RUNS:-3} v n
  for v in $speeds; do
    for n in $(seq 1 "$runs"); do
      echo "=== max_speed=$v, повтор $n ==="
      start
      mission "$v" "v${v}_r${n}"
      stop_all
    done
  done
}

obstacle() {
  local X=${1:--6.3} Y=${2:--1.2}
  gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 \
    --req "sdf: '<sdf version=\"1.9\"><model name=\"dyn_obstacle_$(date +%s)\"><static>true</static><pose>$X $Y 1.5 0 0 0</pose><link name=\"l\"><collision name=\"c\"><geometry><box><size>0.8 0.8 3</size></box></geometry></collision><visual name=\"v\"><geometry><box><size>0.8 0.8 3</size></box></geometry><material><ambient>1 0 0 1</ambient></material></visual></link></model></sdf>'"
}

gui() { bg gazebo_gui gz sim -v3 -g; }

diag() {
  echo "--- процеси"; pgrep -af "odom_tf|scan_restamp|slam_toolbox|static_transform|mavros_node|arducopter|gz sim" | cut -c1-100
  echo "--- ensure_stream у скрипті"; grep -c ensure_stream "$0"
  echo "--- state.connected"; timeout 6 ros2 topic echo /state --once --field connected 2>&1 | head -2
  echo "--- odom hz"; timeout 8 ros2 topic hz /local_position/odom 2>&1 | head -3
  echo "--- scan hz"; timeout 8 ros2 topic hz /scan 2>&1 | head -3
  echo "--- TF odom->base_link"; timeout 5 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | head -3
  echo "--- slam.log"; tail -n 6 "$LOGS/slam.log" | cut -c1-200
  echo "--- odom_tf.log"; tail -n 3 "$LOGS/odom_tf.log"
  echo "--- mavros.log"; grep -a "PreArm\|EKF\|connected\|ERROR" "$LOGS/mavros.log" | tail -5 | cut -c1-170
}

case "${1:-}" in
  fix)      fix ;;
  start)    start ;;
  mission)  shift; mission "$@" ;;
  obstacle) shift; obstacle "$@" ;;
  experiment) experiment ;;
  gui)      gui ;;
  diag)     diag ;;
  stop)     stop_all; echo "Все зупинено" ;;
  *)        sed -n '2,8p' "$0" ;;
esac
