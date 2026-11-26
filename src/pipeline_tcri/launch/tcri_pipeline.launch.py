from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, PythonExpression
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    nav_launch = os.path.join(
        get_package_share_directory('pipeline_nav'),
        'launch',
        'pipe_follower.launch.py',
    )
    return LaunchDescription([
        DeclareLaunchArgument('cruise_speed', default_value='0.08'),
        DeclareLaunchArgument('use_oracle', default_value='true'),
        # catdiser: CaT-DISeR (tcri_node) drives the rover.
        # none:     no decision engine; the rover cruises at constant speed.
        DeclareLaunchArgument('engine', default_value='catdiser'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav_launch),
            launch_arguments={
                'world': 'pipeline_defect.sdf',
                'cruise_speed': LaunchConfiguration('cruise_speed'),
            }.items(),
        ),
        Node(
            package='pipeline_nav',
            executable='ground_truth_publisher',
            output='screen',
        ),
        Node(
            package='pipeline_oracle',
            executable='oracle_vision',
            condition=IfCondition(LaunchConfiguration('use_oracle')),
            output='screen',
        ),
        Node(
            package='pipeline_lidar',
            executable='lidar_evidence_adapter',
            output='screen',
        ),
        Node(
            package='pipeline_tcri',
            executable='tcri_segment_aggregator',
            output='screen',
        ),
        Node(
            package='pipeline_tcri',
            executable='tcri',
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration('engine'), "' == 'catdiser'"])),
            output='screen',
        ),
    ])
