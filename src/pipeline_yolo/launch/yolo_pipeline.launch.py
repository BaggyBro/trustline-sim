from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


WORKSPACE = os.environ.get('PIPELINE_WS', os.path.expanduser('~/pipeline_ws'))


def generate_launch_description():
    tcri_launch = os.path.join(
        get_package_share_directory('pipeline_tcri'),
        'launch',
        'tcri_pipeline.launch.py',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'yolo_model_path',
            default_value=os.path.join(WORKSPACE, 'yolo_model', 'best.pt'),
        ),
        DeclareLaunchArgument('cruise_speed', default_value='0.08'),
        DeclareLaunchArgument('use_oracle', default_value='false'),
        DeclareLaunchArgument('engine', default_value='catdiser'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(tcri_launch),
            launch_arguments={
                'cruise_speed': LaunchConfiguration('cruise_speed'),
                'use_oracle': LaunchConfiguration('use_oracle'),
                'engine': LaunchConfiguration('engine'),
            }.items(),
        ),
        Node(
            package='pipeline_yolo',
            executable='yolo_inference',
            prefix=os.path.join(WORKSPACE, '.venv_yolo', 'bin', 'python'),
            parameters=[{
                'model_path': LaunchConfiguration('yolo_model_path'),
            }],
            output='screen',
        ),
        Node(
            package='pipeline_yolo',
            executable='yolo_evidence_adapter',
            output='screen',
        ),
    ])
