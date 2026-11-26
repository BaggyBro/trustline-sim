#!/usr/bin/env bash
set -Ee

WORKSPACE="${PIPELINE_WS:-$HOME/pipeline_ws}"
if [[ ! -d "$WORKSPACE/src" ]]; then
  echo "Workspace not found: $WORKSPACE" >&2
  echo "Set it with: export PIPELINE_WS=/path/to/pipeline_ws" >&2
  exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$WORKSPACE/install/setup.bash" 2>/dev/null || true
set -u

source_workspace() {
  set +u
  source /opt/ros/jazzy/setup.bash
  source "$WORKSPACE/install/setup.bash" 2>/dev/null || true
  set -u
}

run_in_terminal() {
  local title="$1"
  shift
  local command="$*"
  if command -v gnome-terminal >/dev/null 2>&1; then
    gnome-terminal --title="$title" -- bash -lc "$command; exec bash"
  elif command -v konsole >/dev/null 2>&1; then
    konsole --new-tab -p tabtitle="$title" -e bash -lc "$command; exec bash"
  elif command -v xterm >/dev/null 2>&1; then
    xterm -T "$title" -e bash -lc "$command; exec bash" &
  else
    echo "No supported terminal emulator found. Run this command manually:" >&2
    echo "$command" >&2
    return 1
  fi
}

build_all() {
  cd "$WORKSPACE"
  colcon build --packages-select pipeline_rover_description pipeline_lidar pipeline_inspection --cmake-args -DBUILD_TESTING=ON
  source_workspace
}

run_tests() {
  cd "$WORKSPACE"
  source_workspace
  pytest -q src/pipeline_lidar/test/test_cross_section_analysis.py
}

launch_world() {
  local world="$1"
  cd "$WORKSPACE"
  source_workspace
  ros2 launch pipeline_rover_description pipeline_test.launch.py "world:=$world"
}

open_tools() {
  run_in_terminal "LiDAR classifier" "cd '$WORKSPACE'; source /opt/ros/jazzy/setup.bash; source '$WORKSPACE/install/setup.bash'; ros2 run pipeline_lidar lidar_geometry"
  run_in_terminal "Pipe inspection" "cd '$WORKSPACE'; source /opt/ros/jazzy/setup.bash; source '$WORKSPACE/install/setup.bash'; ros2 run pipeline_inspection lidar_inspection_node"
  run_in_terminal "ROS scan monitor" "source /opt/ros/jazzy/setup.bash; source '$WORKSPACE/install/setup.bash'; ros2 topic hz /scan"
}

open_control() {
  run_in_terminal "Rover control" "source /opt/ros/jazzy/setup.bash; source '$WORKSPACE/install/setup.bash'; echo 'Use these commands:'; echo 'Forward: ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \"{linear: {x: 0.15}, angular: {z: 0.0}}\"'; echo 'Reverse: ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \"{linear: {x: -0.15}, angular: {z: 0.0}}\"'; echo 'Left: ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \"{linear: {x: 0.05}, angular: {z: 0.25}}\"'; echo 'Right: ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \"{linear: {x: 0.05}, angular: {z: -0.25}}\"'; echo 'Stop: ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \"{linear: {x: 0.0}, angular: {z: 0.0}}\"'; exec bash"
}

stop_processes() {
  pkill -f lidar_geometry || true
  pkill -f lidar_inspection_node || true
  pkill -f pipeline_test.launch.py || true
  pkill -f gz || true
}

while true; do
  clear
  cat <<'MENU'
Pipeline Inspection Rover

1) Build all packages and run tests
2) Launch normal circular pipe
3) Launch colored defect pipe
4) Open LiDAR and inspection monitors
5) Open rover control terminal
6) Check ROS topics and one scan
7) Regenerate defect meshes
8) Stop simulation and tools
9) Quit
MENU
  read -r -p 'Select [1-9]: ' choice
  case "$choice" in
    1) build_all && run_tests; read -r -p 'Press Enter to continue...' ;;
    2) launch_world pipeline_test.sdf ;;
    3) launch_world pipeline_defect.sdf ;;
    4) open_tools; read -r -p 'Monitor terminals opened. Press Enter...' ;;
    5) open_control; read -r -p 'Control terminal opened. Press Enter...' ;;
    6) ros2 topic list; ros2 topic hz /scan --window 5 & hz_pid=$!; sleep 6; kill "$hz_pid" 2>/dev/null || true; ros2 topic echo /scan --once; read -r -p 'Press Enter to continue...' ;;
    7) cd "$WORKSPACE"; python3 src/pipeline_rover_description/src/generate_defect_pipe.py; colcon build --packages-select pipeline_rover_description; read -r -p 'Press Enter to continue...' ;;
    8) stop_processes; read -r -p 'Stopped. Press Enter to continue...' ;;
    9) exit 0 ;;
    *) echo 'Invalid selection'; sleep 1 ;;
  esac
done
