# Pipeline Dashboard

This package provides a lightweight web dashboard bridge for the pipeline-inspection rover.

## Requirements
Ensure the following packages are installed:
```bash
sudo apt-get update
sudo apt-get install -y ros-jazzy-rosbridge-suite ros-jazzy-web-video-server
```

## Combined Launch Sequence
The dashboard bridge is designed to run ALONGSIDE the existing autonomous pipeline-inspection stack.
Run the existing stack in one terminal, and in a second terminal run:

```bash
# Terminal 1: Main Pipeline Stack
ros2 launch pipeline_nav pipe_follower.launch.py # (or your main full-stack launch file)

# Terminal 2: Dashboard Bridge
ros2 launch pipeline_dashboard dashboard_bridge.launch.py
```

This will start:
- `rosbridge_websocket` on port 9090.
- `web_video_server` on port 8080 (serves MJPEG stream of `/yolo/annotated`).
