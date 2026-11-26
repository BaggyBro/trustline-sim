# Changelog

## [0.0.1] - 2026-08-23
### Added
- Created `pipeline_dashboard` package.
- Added `dashboard_bridge.launch.py` to launch `rosbridge_websocket` and `web_video_server` alongside the autonomy stack.
- Built a static HTML/JS/CSS frontend in `web/` directory for live demo presentation.
- Dashboard features live Rover State (odometry, speed, centre-offset), CaT-DISeR trust metrics, and YOLO MJPEG stream.
- Implemented staleness timeouts to gracefully handle dropped connections or crashed nodes during a live demo.
- Added `DEMO_SETUP.md` with explicit launch sequence instructions.
