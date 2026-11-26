# Demo Day Setup Guide: Pipeline Dashboard

Follow these exact steps in order on demo morning to bring up the full autonomous stack and the live browser dashboard.

## 1. Network / IP Preparation
If you are running the browser on a **separate machine** from the simulation computer:
1. Find the simulation computer's IP address (e.g. `192.168.1.100`).
2. Open `src/pipeline_dashboard/web/dashboard.js` and change `let host = window.location.hostname || 'localhost';` to point directly to that IP if needed, or simply access the dashboard via `http://<SIM_IP>:8000`. The script automatically uses `window.location.hostname` so connecting from another machine should seamlessly connect to that same IP for the websocket and video stream.

## 2. Launch Sequence

Open three separate terminal windows on the simulation computer.

### Terminal 1: Core Stack
Clean up and start the core autonomy stack.
```bash
ros2 daemon stop && ros2 daemon start
cd ~/pipeline_ws
source install/setup.bash
ros2 launch pipeline_nav pipe_follower.launch.py  # (or your full-stack demo launch file)
```

### Terminal 2: Dashboard Bridge
Start the ROS <-> Web bridge components (rosbridge and web_video_server).
```bash
cd ~/pipeline_ws
source install/setup.bash
ros2 launch pipeline_dashboard dashboard_bridge.launch.py
```
*(Wait until you see "WebSocket server started" and "WebVideoServer initialized" in this terminal before continuing).*

### Terminal 3: Static Web Server
Serve the frontend dashboard files.
```bash
cd ~/pipeline_ws/src/pipeline_dashboard/web
python3 -m http.server 8000
```

## 3. View the Dashboard
Open your web browser (Chrome/Firefox recommended) and navigate to:
```
http://localhost:8000
```
*(Or `http://<SIM_IP>:8000` if on a different computer on the same network).*

You should immediately see the "Connected" green dot in the top right.

## Resilience Notes
- **Browser Refresh:** You can refresh the browser tab safely at any time. It will reconnect immediately.
- **Connection Drops:** Use the "Reconnect" button in the top right if the websocket connection dies (the dot turns red).
- **Restarting ROS:** If you need to restart the ROS stack in Terminal 1 or 2, you do NOT need to restart the Python web server in Terminal 3. Just restart the ROS nodes and the dashboard will pick up the new data automatically or via the Reconnect button.
