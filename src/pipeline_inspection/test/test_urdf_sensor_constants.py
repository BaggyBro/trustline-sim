from pathlib import Path
import re

from pipeline_inspection.lidar_inspection_node import LIDAR_X_AHEAD_OF_BASE


WORKSPACE = Path(__file__).parents[2]
URDF_PATH = WORKSPACE / 'pipeline_rover_description' / 'urdf' / 'rover.urdf.xacro'


def test_lidar_x_offset_matches_urdf_mount():
    text = URDF_PATH.read_text()
    match = re.search(
        r'lidar_mount_joint.*?<origin\s+xyz="([^"]+)"',
        text,
        flags=re.DOTALL,
    )
    assert match is not None
    x_value = float(match.group(1).split()[0])
    assert LIDAR_X_AHEAD_OF_BASE == x_value
