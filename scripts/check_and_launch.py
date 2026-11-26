#!/usr/bin/env python3

import os
import subprocess
import sys


WS = os.path.expanduser("~/pipeline_ws")

XACRO = os.path.join(
    WS,
    "src",
    "pipeline_rover_description",
    "urdf",
    "rover.urdf.xacro",
)

URDF = "/tmp/rover.urdf"
SDF = "/tmp/rover.sdf"

ENV_SETUP = (
    "source /opt/ros/jazzy/setup.bash && "
    f"source {WS}/install/setup.bash"
)


def run(command, description):
    print("\n" + "=" * 60)
    print(description)
    print("=" * 60)

    result = subprocess.run(
        ["bash", "-c", command],
        env=os.environ.copy(),
    )

    if result.returncode != 0:
        print(f"\nERROR: {description} failed.")
        sys.exit(result.returncode)


# ------------------------------------------------------------
# 1. Xacro -> URDF
# ------------------------------------------------------------

run(
    f"ros2 run xacro xacro '{XACRO}' > '{URDF}'",
    "1/7  Generating URDF from Xacro"
)


# ------------------------------------------------------------
# 2. Check URDF
# ------------------------------------------------------------

run(
    f"check_urdf '{URDF}'",
    "2/7  Checking URDF"
)


# ------------------------------------------------------------
# 3. URDF -> SDF
# ------------------------------------------------------------

run(
    f"gz sdf -p '{URDF}' > '{SDF}'",
    "3/7  Converting URDF to Gazebo SDF"
)


# ------------------------------------------------------------
# 4. Check SDF links
# ------------------------------------------------------------

run(
    f"grep '<link name=' '{SDF}'",
    "4/7  Checking Gazebo SDF links"
)


# ------------------------------------------------------------
# 5. Build ROS 2 workspace
# ------------------------------------------------------------

run(
    f"cd '{WS}' && colcon build",
    "5/7  Building ROS 2 workspace"
)


# ------------------------------------------------------------
# 6. Kill old Gazebo processes
# ------------------------------------------------------------

run(
    "pkill -9 -f 'gz sim' || true",
    "6/7  Cleaning old Gazebo processes"
)


# ------------------------------------------------------------
# 7. Launch simulation
# ------------------------------------------------------------

print("\n" + "=" * 60)
print("7/7  Launching Pipeline Rover simulation")
print("=" * 60)

launch_command = (
    f"source /opt/ros/jazzy/setup.bash && "
    f"source {WS}/install/setup.bash && "
    "ros2 launch pipeline_rover_description display_rover.launch.py"
)

subprocess.run(
    ["bash", "-c", launch_command],
    env=os.environ.copy(),
)
