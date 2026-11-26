# Pipeline Inspection Rover — Autonomous Pipeline Inspection Robot

> **Final-Year Engineering Project**  
> A self-navigating rover designed to travel autonomously through circular water/gas pipelines, scanning the inner surface for damage, corrosion, and geometric deformations using LiDAR and camera sensors.

---

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Hardware Platform](#2-hardware-platform)
3. [Software Stack](#3-software-stack)
4. [Repository Structure](#4-repository-structure)
5. [Simulation Setup](#5-simulation-setup)
6. [Running the Simulation](#6-running-the-simulation)
7. [Controlling the Rover](#7-controlling-the-rover)
8. [Physics & Key Design Decisions](#8-physics--key-design-decisions)
9. [Known Issues & Lessons Learned](#9-known-issues--lessons-learned)
10. [What's Working](#10-whats-working)
11. [Next Steps](#11-next-steps)
12. [Development Environment](#12-development-environment)

---

## 1. Project Overview

This project simulates and implements an **autonomous pipeline inspection rover** for a final-year engineering project. The rover drives through a 300 mm inner-diameter circular pipe, using onboard sensors to:

- Detect the pipe centreline using LiDAR circle-fitting
- Identify cracks, corrosion, and wall deformations
- Stream live video and sensor data back to an operator

The simulation is built in **Gazebo Sim (Harmonic)** with **ROS 2 Jazzy** and mirrors the real hardware as closely as possible, allowing navigation and perception algorithms to be developed and validated in simulation before deployment on the physical robot.

---

## 2. Hardware Platform

### Main Computer
| Component | Spec |
|---|---|
| SBC | NVIDIA Jetson Orin Nano |
| OS | Ubuntu 24.04 |
| ROS | ROS 2 Jazzy |

### Rover Chassis
| Component | Spec |
|---|---|
| Drive | 4-wheel differential drive |
| Motors | 4× DC geared motors |
| Driver | L298N dual H-bridge |
| Battery | 3S LiPo ~11.1 V / 10 Ah |
| Length | ~200 mm |
| Width | ~180 mm |
| Height | ~150 mm |

### Sensors
| Sensor | Purpose | Mount Location |
|---|---|---|
| LiDAR | Pipe geometry scanning | Front, facing +X |
| Camera | Visual inspection | Front |
| IMU | Orientation & vibration | Top of chassis |

### Target Pipeline
| Parameter | Value |
|---|---|
| Inner diameter | 300 mm (radius 150 mm) |
| Outer diameter | 320 mm (wall 10 mm) |
| Length tested | 5 m (simulation) |

---

## 3. Software Stack

```
ROS 2 Jazzy
│
├── pipeline_rover_description      ← This ROS 2 package
│   ├── URDF/Xacro model            (rover geometry, joints, plugins)
│   ├── Gazebo world SDF            (pipe environment)
│   ├── Launch files                (simulation bringup)
│   └── Mesh files                  (STL pipe geometry)
│
├── Gazebo Sim (Harmonic / 8.x)
│   ├── gz-physics-dartsim-plugin   ← physics engine (CRITICAL — see §8)
│   ├── gz-sim-diff-drive-system    ← differential drive controller
│   └── gz-sim-sensors-system       ← sensor processing (LiDAR, Camera)
│
├── ros_gz_bridge                   ← bidirectional ROS 2 ↔ Gazebo bridge
│   ├── /cmd_vel      → gz Twist    (drive commands in)
│   ├── /odom         ← gz Odometry (wheel odometry out)
│   ├── /joint_states ← gz Model    (wheel positions out)
│   ├── /clock        ← gz Clock    (simulation time out)
│   ├── /tf           ← gz Pose_V   (transforms out)
│   └── /scan         ← gz LaserScan (LiDAR data out)
│
└── pipeline_inspection             ← Perception and processing
    ├── circle_fitting.py           (RANSAC & LSQ circle fitting)
    ├── ellipse_fitting.py          (Algebraic ellipse fitting)
    └── lidar_inspection_node.py    (Geometry calculation & publishing)
```

---

## 4. Repository Structure

```
pipeline_ws/
└── src/
    └── pipeline_rover_description/
        │
        ├── urdf/
        │   └── rover.urdf.xacro          # Full rover model (chassis, wheels, sensors, plugins)
        │
        ├── worlds/
        │   └── pipeline_test.sdf         # Gazebo world: 5 m circular pipe
        │
        ├── meshes/
        │   └── pipeline_defect_pipe.stl  # Pipe geometry with 5 defect zones
        │
        ├── launch/
        │   └── pipeline_test.launch.py   # Main launch file
        │
        ├── src/
        │   ├── generate_pipe_mesh.py     # Simple pipe mesh generator
        │   └── generate_defect_pipe.py   # Defect pipe mesh generator
        │
        └── README.md                     # This file

    └── pipeline_inspection/              # ROS 2 perception package
        ├── pipeline_inspection/
        │   ├── circle_fitting.py         # Geometry algorithms
        │   ├── ellipse_fitting.py
        │   └── lidar_inspection_node.py  # Main inspection ROS node
        ├── launch/
        │   └── inspection.launch.py
        └── rviz/
            └── inspection.rviz           # RViz visualization config
```

---

## 5. Simulation Setup

### Prerequisites

```bash
# ROS 2 Jazzy
sudo apt install ros-jazzy-desktop

# Gazebo Sim (Harmonic)
sudo apt install gz-harmonic

# ROS–Gazebo bridge
sudo apt install ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-sim

# URDF tools
sudo apt install ros-jazzy-robot-state-publisher ros-jazzy-xacro
```

### Build

```bash
cd ~/pipeline_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pipeline_rover_description
source install/setup.bash
```

### Regenerate Pipe Mesh (if needed)

The pipe STL is pre-generated but can be rebuilt:

```bash
cd src/pipeline_rover_description
python3 src/generate_pipe_mesh.py
# Output: meshes/pipeline_pipe.stl
# Pipe: inner_r=0.15m, outer_r=0.16m, length=5.0m, 64 segments
```

---

## 6. Running the Simulation

```bash
# Launch everything (Gazebo + RSP + bridge + rover spawn)
cd ~/pipeline_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch pipeline_rover_description pipeline_test.launch.py
```

This starts:
- **Gazebo Sim** with the 5 m pipe world (DARTSim physics)
- **robot_state_publisher** (publishes TF from URDF)
- **ros_gz_bridge** (bridges `/cmd_vel`, `/odom`, `/joint_states`, `/clock`)
- Spawns the rover at `x=0.5, y=0, z=0.04` inside the pipe

The Gazebo GUI opens automatically. The rover will be visible inside the pipe, upright and resting on the curved pipe floor.

---

## 7. Controlling the Rover

### From a second terminal

```bash
source /opt/ros/jazzy/setup.bash && source ~/pipeline_ws/install/setup.bash

# Move forward at 0.15 m/s
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.15}, angular: {z: 0.0}}'

# Move backward at 0.15 m/s
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: -0.15}, angular: {z: 0.0}}'

# Stop
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0}, angular: {z: 0.0}}'

# Gentle turn while moving (to correct yaw drift)
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.10}, angular: {z: 0.15}}'
```

### Monitor rover state

```bash
# Ground-truth pose from Gazebo physics
gz model -m pipeline_rover -p

# Wheel odometry
ros2 topic echo /odom --once

# Joint positions/velocities
ros2 topic echo /joint_states --once

# All active topics
ros2 topic list
```

---

## 8. Physics & Key Design Decisions

### ⚠️ CRITICAL: Physics Engine — DARTSim, NOT Bullet Featherstone

**DO NOT change the physics engine back to `gz-physics-bullet-featherstone-plugin`.**

**Why:** Bullet Featherstone cannot correctly contain a robot inside a concave mesh. A hollow cylinder (pipe) is non-convex; Bullet computed its convex hull and the rover fell through the pipe walls at simulation start. No friction or contact parameter tuning could fix this — it is a fundamental engine limitation.

**DARTSim** (`gz-physics-dartsim-plugin`) uses the **FCL collision library**, which correctly handles mesh containment (objects constrained *inside* a hollow mesh).

```xml
<!-- pipeline_test.sdf -->
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics">
  <engine>
    <filename>gz-physics-dartsim-plugin</filename>  <!-- KEEP THIS -->
  </engine>
</plugin>
```

### Wheel Design

- **Collision shape = sphere**, not cylinder
  - Cylinder edges catch on the curved pipe surface and cause the rover to tip
  - A sphere has a single contact point — smooth rolling on any surface angle

- **Axis = `0 1 0`** (standard Y-axis)
  - Positive joint velocity → forward motion
  - This matches the DiffDrive plugin convention

- **No `<limit effort>` tag on wheel joints**
  - With effort limits, Gazebo's DiffDrive PID couldn't spin wheels against inertia
  - The plugin's own `max_linear_acceleration` parameter controls torque ramp safely

- **Joint damping = 0.001** (near-zero)
  - High damping consumed motor torque as heat instead of motion
  - At 0.001 Nm⋅s/rad, essentially frictionless joints

### Anti-Flip Design

The `max_linear_acceleration = 0.3 m/s²` was chosen based on physics analysis:

```
At max acceleration, forward thrust force F = m × a = 3.0 × 0.3 = 0.9 N
Pitch-up moment (about rear axles) = F × h_com = 0.9 × 0.050 = 0.045 Nm
Restoring gravity moment = m × g × (wheelbase/2) = 3.0 × 9.81 × 0.08 = 2.35 Nm
Safety margin = 2.35 / 0.045 = 52×  → no tip-over risk
```

The COM is placed at `z = -0.020 m` (20 mm below the wheel axle level), acting as a pendulum to gently self-right any small roll perturbations.

### Pipe World

- Pipe centreline at `z = 0.15 m` in world frame → pipe floor at `z = 0.0 m`
- Rover spawns at `z = 0.04 m` → wheels (r = 0.03 m) sit just above floor
- Sensor mounts have **no collision geometry** → they cannot snag the pipe ceiling

---

## 9. Known Issues & Lessons Learned

### Issue 1: Rover fell through pipe walls
- **Cause:** Bullet Featherstone + concave mesh = undefined behaviour
- **Fix:** Switched to DARTSim
- **Lesson:** Test physics engine capability before any parameter tuning

### Issue 2: Rover wouldn't move with tight effort limits
- **Cause:** DiffDrive PID was capped by `<limit effort>` in URDF. The PID couldn't spin wheels past joint inertia + damping, so it stalled at effectively zero velocity
- **Fix:** Removed all `<limit effort>` tags; reduced joint damping to 0.001
- **Lesson:** In Gazebo DiffDrive, control max force via plugin `max_linear_acceleration`, not URDF joint limits

### Issue 3: Rover flipped immediately on first movement
- **Cause:** Wheel axis direction `0 -1 0` caused wheels to spin backwards. The "forward" thrust actually pushed the rover into a flip
- **Fix:** Corrected to `axis = 0 1 0`; kept `max_linear_acceleration = 0.3 m/s²`

### Issue 4: Bullet "multiple sub-tree" error
- **Cause:** A static Gazebo model with disconnected links triggers this Bullet error
- **Fix:** DARTSim handles it correctly. If using Bullet, all links must be in one kinematic tree (connected via joints)

### Issue 5: KDL parser warning about base_link inertia
- **Warning:** `base_link has an inertia specified in the URDF, but KDL does not support a root link with an inertia`
- **Status:** Non-critical — cosmetic warning only. Gazebo reads inertia directly from SDF, not via KDL
- **Future fix:** Add a dummy `base_footprint` root link; make `base_link` its child via a fixed joint

---

## 10. What's Working

- ✅ Circular 5 m pipe mesh loaded in Gazebo with correct collision geometry
- ✅ Rover model: chassis, 4 sphere-wheel assemblies, LiDAR/camera/IMU mounts
- ✅ DiffDrive plugin responding to `/cmd_vel` Twist messages
- ✅ ROS 2 ↔ Gazebo bridge: `/cmd_vel`, `/odom`, `/joint_states`, `/clock`
- ✅ Rover spawns upright inside pipe at the correct height
- ✅ **Forward motion: straight, stable, no flipping** — tested to 2.5+ m
- ❌ **Speed does not match the command**: at 0.15 m/s commanded the rover averaged ~0.32 m/s
  (see test data below). Likely a wheel radius / separation mismatch between the DiffDrive
  plugin and the wheel geometry. Not yet investigated.
- ✅ **Backward motion: straight, stable**
- ✅ Z-height constant during motion (z = 0.0493 m throughout)
- ✅ Pitch/roll negligible (< 0.001 rad) during motion
- ✅ TF tree published by robot_state_publisher

### Verified Test Data

```
Spawn:  X=0.500  Y=0.000  Z=0.049  Roll=0.03°  Pitch=0.00°  Yaw=0.00°

Forward 0.15 m/s commanded:
  t=0.4s  | X=0.537  Z=0.0493  Pitch=0.000°
  t=1.0s  | X=0.752  Z=0.0493  Pitch=0.000°
  t=2.0s  | X=1.119  Z=0.0493  Pitch=0.000°
  t=3.8s  | X=1.772  Z=0.0493  Pitch=0.000°

Distance covered: 1.272 m in 4 s → average speed 0.318 m/s  ❌ (commanded 0.15 m/s)
Z drift:          0.000 m (perfectly flat path)               ✅
Pitch throughout: 0.000 rad (no flipping at all)              ✅
```

---

## 11. Next Steps

### Phase 2 — Sensor Integration (IN PROGRESS)

- ✅ **LiDAR sensor** — added `gpu_lidar` plugin to `lidar_mount` link in URDF, scanning the Y-Z cross-section plane. Bridged `/scan` as `sensor_msgs/LaserScan`
- [ ] **Camera sensor** — add camera plugin to `camera_mount`, bridge `/camera/image_raw`  
- [ ] **IMU sensor** — add IMU plugin to `imu_link`, bridge `/imu/data`

### Phase 3 — Perception & Inspection (DONE)

- ✅ Subscribe to `/scan`
- ✅ Implement **RANSAC + Kasa LSQ circle fitting** on each scan
- ✅ Implement **algebraic ellipse fitting** for ovality measurement
- ✅ Filter outliers and isolate the pipe surface 
- ✅ Publish geometric measurements (`/pipe_geometry` as JSON)
- ✅ Visualize fitted circles, ellipses, and centreline path in RViz
- ✅ **Test against defect pipe model** (normal, oval, dent, bend, protrusion zones)

### Phase 4 — Autonomy (Navigation Controller)

- [ ] PID lateral controller: keep rover on centreline using LiDAR feedback
- [ ] Velocity ramp profile for safe start/stop
- [ ] Obstacle detection + emergency stop

### Phase 5 — Real Hardware

- [ ] Flash Jetson Orin Nano with Ubuntu 24.04 + ROS 2 Jazzy
- [ ] Motor driver node (L298N via GPIO/PWM)
- [ ] Real LiDAR driver (RPLIDAR / Livox / Hokuyo)
- [ ] Camera driver (CSI camera)
- [ ] IMU driver (MPU-6050 or BNO055)
- [ ] Field test in physical pipe section

---

## 12. Development Environment

| Item | Value |
|---|---|
| Host OS | Windows 11 |
| VM | VirtualBox |
| Guest OS | Ubuntu 24.04 |
| ROS | ROS 2 Jazzy |
| Gazebo | Gazebo Sim 8.x (Harmonic) |
| Physics engine | gz-physics-dartsim-plugin |
| Target hardware | NVIDIA Jetson Orin Nano |

### Useful Debug Commands

```bash
# List all Gazebo topics
gz topic -l

# Watch model pose in real time (updates every 0.5 s)
watch -n 0.5 gz model -m pipeline_rover -p

# Check the ROS 2–Gazebo bridge is alive
ros2 topic hz /odom

# Verify all four joints are publishing
ros2 topic echo /joint_states --once

# Inspect available physics plugins
find /usr/lib -name "gz-physics-*plugin*"
```

---

*README written 2026-08-17 | ROS 2 Jazzy + Gazebo Harmonic 8.x | Ubuntu 24.04*
