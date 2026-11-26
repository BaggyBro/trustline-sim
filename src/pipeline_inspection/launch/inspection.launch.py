"""
inspection.launch.py
====================
Launch the pipe LiDAR inspection node in isolation.
(The simulation must already be running via pipeline_test.launch.py)
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    inspection_node = Node(
        package='pipeline_inspection',
        executable='lidar_inspection_node',
        name='pipe_inspection',
        output='screen',
        parameters=[{
            'nominal_radius':  0.150,
            'ransac_iter':     300,
            'ransac_thr_mm':   8.0,
            'publish_every_n': 1,
            'lidar_x_offset':  0.120,
        }],
        remappings=[],
    )

    return LaunchDescription([inspection_node])
