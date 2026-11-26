# TRUSTLINE: Autonomous Pipeline-Inspection Rover (Simulation)

A ROS 2 Jazzy + Gazebo Harmonic simulation of a small rover that drives itself
through a 300 mm pipe, measures the pipe's cross-section with a LiDAR, looks for
defects with a camera + YOLOv8, and decides per 0.5 m of pipe whether to
continue, slow down, stop and rescan, or back out.

**[▶ Demo video](https://drive.google.com/file/d/1hKKEh082JQKQ8fWfymEa21n6XNhEgpxh/view)**:
the full stack running in Gazebo on Ubuntu 24.04

SPIT Mumbai major project, 2025–26: Anuraag Bagal, Bhavik Desai, Gargi Dhulekar.
Mentor: Dr. Kiran Talele.

---

## Status

**Working in simulation**
- Procedurally generated pipe with five 1 m zones (normal, oval, dent, bend,
  protrusion) defined in a YAML scenario.
- LiDAR cross-section geometry: RANSAC circle fit + radial-harmonic ovality.
- Pipe-centring P-controller, with a stop if LiDAR data goes stale.
- YOLOv8 inference on the camera feed.
- Ground-truth "oracle" evidence source for testing decisions without vision.
- Segment aggregator and the CaT-DISeR decision engine (see below).
- Read-only web dashboard.

**Recent fixes**
- Earlier evaluation runs used a second decision engine that failed to start
  and, separately, received inputs in the wrong units. It has been removed;
  evaluation runs now use CaT-DISeR.
- RETREAT could not move the rover: the pipe follower clamped negative speeds
  to zero. Reversing is now supported, with the steering correction flipped
  while backing up.
- The analysis script's hand-written parser for recorded detection messages
  misread them and reported zero YOLO detections. It now uses the `rosbags`
  library.
- The LiDAR node did not publish its fit RMS / inlier ratio, so the analysis
  reported default values (100% inliers, 0 mm error) as measurements.
- Every node raised an exception on Ctrl+C (double `rclpy.shutdown()`).

---

## How it fits together

```
Gazebo ──/scan──────────▶ lidar_geometry ──/lidar_geometry──▶ pipe_follower ──/cmd_vel──▶ Gazebo
   │                            │                                   ▲
   │                            ▼                                   │ /nav/speed_override
   │                    lidar_evidence_adapter ──┐                  │
   │                                             ▼                  │
   ├─/camera/image_raw─▶ yolo_inference ─▶ yolo_evidence_adapter ─▶ tcri_segment_aggregator
   │                                             ▲    (/vision_evidence)     │ /tcri/segment_bundle
   │                     oracle_vision ──────────┘                           ▼
   └─/odom (everyone)    (Track 1 only)                          tcri (CaT-DISeR)
```

Every perception source publishes the same `PerceptionEvidence` message, so the
decision layer does not care whether evidence came from the LiDAR, YOLO or the
oracle.

## Packages

| Package | What it does |
| --- | --- |
| `pipeline_rover_description` | Rover URDF (diff-drive, 2D LiDAR pitched 90° to scan the cross-section, RGB camera), Gazebo worlds, pipe mesh generator, defect scenarios |
| `pipeline_lidar` | `lidar_geometry`: fits the pipe cross-section each scan. `lidar_evidence_adapter`: turns it into `PerceptionEvidence` |
| `pipeline_nav` | `pipe_follower`: P-controller on the centre offset, speed scaled by `/nav/speed_override`. `ground_truth_publisher`: publishes the scenario's defect zones |
| `pipeline_yolo` | `yolo_inference`: YOLOv8 on every 3rd camera frame. `yolo_evidence_adapter`: detections to `PerceptionEvidence` |
| `pipeline_oracle` | `oracle_vision`: emits evidence straight from the ground-truth zones (with optional noise/dropout) |
| `pipeline_tcri` | Segment aggregator, CaT-DISeR engine and its node (`tcri`), action executor |
| `pipeline_msgs` | `PerceptionEvidence`, `GroundTruthDefect(Array)`, `TCRISegmentReport`, `RoverDirective`, `DefectDiagnosis` |
| `pipeline_dashboard` | Static HTML/JS page over rosbridge; subscribes only, never publishes |
| `pipeline_inspection` | Earlier standalone LiDAR inspection node with RViz view (circle + ellipse fit); not used by the main stack |

## Build and run

Requires Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `ros-jazzy-ros-gz-sim`,
`ros-jazzy-ros-gz-bridge`, `ros-jazzy-xacro`, `ros-jazzy-rosbridge-suite`,
`ros-jazzy-web-video-server`. YOLO runs from a venv at
`$PIPELINE_WS/.venv_yolo` with `ultralytics` installed, and the weights are
expected at `$PIPELINE_WS/yolo_model/best.pt` (not in git).
`PIPELINE_WS` defaults to `~/pipeline_ws`.

```bash
cd ~/pipeline_ws
colcon build
source install/setup.bash
colcon test && colcon test-result --verbose
```

**Live demo** (Gazebo + dashboard at http://localhost:8000):
```bash
./run_all.sh
```

**Launch options** for `pipeline_yolo yolo_pipeline.launch.py` and
`pipeline_tcri tcri_pipeline.launch.py`:
- `engine:=catdiser` (default): CaT-DISeR drives the rover and feeds the dashboard.
- `engine:=none`: no decision engine, constant cruise speed.
- `use_oracle:=true|false`: whether the ground-truth oracle publishes vision evidence.

**Evaluation runs and report:**
```bash
scripts/run_all_sessions.sh             # three runs, one Gazebo boot each
python3 scripts/analyze_sessions.py     # needs: pip install rosbags numpy
# -> $PIPELINE_WS/ARTIFACTS/RESULTS.md
```
The report starts with automatic sanity checks, for example a decision node
that never published or a field that was never filled in. Read those before
the tables.

Noise for degraded-sensor experiments is set through environment variables read
by `lidar_evidence_adapter` and `oracle_vision`: `PHASE_A_LIDAR_NOISE`,
`PHASE_A_VIS_NOISE`, `PHASE_A_VIS_DROPOUT`, `PHASE_A_RAMP_START`,
`PHASE_A_RAMP_END`.

---

## Design notes

**Cross-section geometry.** The LiDAR is pitched 90° so each scan is a ring of
points on the pipe wall. A RANSAC circle fit gives the centre (used for
steering) and radius. Ovality comes from fitting `r(φ) = r0 + a·cos 2φ + b·sin 2φ`
to the radii around that centre. The sensor sits on a rover on the pipe floor,
not on the pipe axis, so the near wall gets far more points than the far wall.
A covariance/PCA ellipse fit would be pulled toward the dense side. A
least-squares fit of the radius as a function of angle is less sensitive to
that, though not immune. Ovality is reported as
(major − minor axis) / nominal diameter.

**Segments by distance, not time.** Evidence is grouped into 0.5 m segments of
odometry x. The rover's speed changes with every decision, so fixed time windows
would cover different lengths of pipe. Segments only close on forward motion, so
reversing during RETREAT doesn't re-decide the same stretch.

**Two-track evaluation.** Track 1 feeds the decision engine oracle evidence from
the ground-truth file, and Track 2 feeds it real YOLO detections. If Track 1 is
wrong, the decision logic is wrong. If only Track 2 is wrong, the vision is the
problem.

## Decision engine

CaT-DISeR (`catdiser_engine.py`, run by the `tcri` node) takes one bundle per
segment and chooses CONTINUE / SLOW / STOP_RESCAN / RETREAT. It is a hand-built
reliability-weighted model: Beta-distributed sensor reliabilities, a latent
degradation estimate, a trust vector with nonlinear decay, and an expected-cost
choice between actions. It publishes a `TCRISegmentReport` with a text
explanation, which the dashboard shows. `action_executor.py` turns the action
into motion: STOP_RESCAN pauses 2 s, and RETREAT reverses 0.3 m. Both then resume.

Bundle inputs that come from real data: diameter deviation, ovality and centre
offset (averaged over the segment), and a crack probability (highest
YOLO/oracle confidence × a per-class relevance weight). The `lstm_trend_score`
is a linear slope of ovality over the last 5 segments, not an LSTM. **IMU
roll/pitch, motor current, acoustic, temperature and humidity are fixed
placeholder values**: the simulation has no such sensors wired in, so the
engine's motion, acoustic and environment channels carry no information.

## Known issues

- **Suspected odometry/world offset.** The rover spawns at world x = 0.5 m.
  Ground-truth zones are in world coordinates, but everything else uses `/odom`.
  If odometry starts at 0 (as Gazebo's DiffDrive does by default), every zone
  lookup is 0.5 m off. Check by comparing `/odom` x with the rover's pose in
  Gazebo at start-up.
- **Rover speed doesn't match the command.** About 0.32 m/s measured at
  0.15 m/s commanded; see `pipeline_rover_description/README.md`.
- YOLO was trained on real pipe imagery and has not been fine-tuned on the
  simulated textures.
- RETREAT reversing is implemented but untested in simulation.
- World files reference meshes by absolute `file:///home/...` paths.
- `pipeline_lidar` has some pre-existing flake8 violations.
