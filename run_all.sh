#!/bin/bash
# Live demo: dashboard + full stack (Gazebo, navigation, YOLO, CaT-DISeR).
# Open http://localhost:8000 once Gazebo is up. Ctrl+C stops everything.

WS="${PIPELINE_WS:-$HOME/pipeline_ws}"

echo "Cleaning up old processes..."
pkill -9 -f 'http.server 8000' || true
pkill -9 -f 'ros2' || true
pkill -9 -f 'gz sim' || true
sleep 2

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

echo "Starting dashboard web server on :8000..."
(cd "$WS/src/pipeline_dashboard/web" && python3 -m http.server 8000) &
WEB_PID=$!

echo "Starting rosbridge + web_video_server..."
ros2 launch pipeline_dashboard dashboard_bridge.launch.py &
BRIDGE_PID=$!

# Registered before the foreground launch so Ctrl+C also stops these two.
trap 'kill $WEB_PID $BRIDGE_PID 2>/dev/null' EXIT
sleep 3

echo "Starting simulation stack (Nav + YOLO + CaT-DISeR)..."
ros2 launch pipeline_yolo yolo_pipeline.launch.py engine:=catdiser
