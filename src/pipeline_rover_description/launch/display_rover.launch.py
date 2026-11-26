import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    package_name = 'pipeline_rover_description'

    package_path = get_package_share_directory(package_name)

    urdf_file = os.path.join(
        package_path,
        'urdf',
        'rover.urdf.xacro'
    )

    gazebo_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    )

    # Convert Xacro -> URDF and explicitly tell ROS 2
    # that robot_description is a STRING.
    robot_description = ParameterValue(
        Command([
            'xacro',
            ' ',
            urdf_file
        ]),
        value_type=str
    )

    return LaunchDescription([

        # =====================================================
        # Start Gazebo Harmonic
        # =====================================================

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                gazebo_launch
            ),
            launch_arguments={
                'gz_args': '-r empty.sdf'
            }.items()
        ),

        # =====================================================
        # Robot State Publisher
        # =====================================================

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',

            parameters=[
                {
                    'robot_description': robot_description
                }
            ],

            output='screen'
        ),

        # =====================================================
        # Spawn rover into Gazebo
        # =====================================================

        Node(
            package='ros_gz_sim',
            executable='create',

            arguments=[
                '-topic',
                'robot_description',

                '-name',
                'pipeline_rover',

                '-x',
                '0',

                '-y',
                '0',

                '-z',
                '0.06'
            ],

            output='screen'
        ),

    ])
