import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    description_launch = os.path.join(
        get_package_share_directory('pipeline_rover_description'),
        'launch',
        'pipeline_test.launch.py',
    )

    return LaunchDescription([
        DeclareLaunchArgument('cruise_speed', default_value='0.08'),
        DeclareLaunchArgument('world', default_value='pipeline_test.sdf'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(description_launch),
            launch_arguments={
                'world': LaunchConfiguration('world'),
            }.items(),
        ),
        Node(
            package='pipeline_lidar',
            executable='lidar_geometry',
            output='screen',
        ),
        Node(
            package='pipeline_nav',
            executable='pipe_follower',
            parameters=[{'cruise_speed': LaunchConfiguration('cruise_speed')}],
            output='screen',
        ),
    ])
