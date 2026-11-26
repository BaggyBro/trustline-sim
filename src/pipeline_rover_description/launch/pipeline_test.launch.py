import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    package_name = 'pipeline_rover_description'

    package_path = get_package_share_directory(package_name)
    package_share_parent = os.path.dirname(package_path)

    # Ensure Gazebo Sim resolves package:// and model:// resources for meshes
    gz_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    if package_share_parent not in gz_resource_path.split(':'):
        new_gz_resource_path = f"{package_share_parent}:{package_path}:{gz_resource_path}" if gz_resource_path else f"{package_share_parent}:{package_path}"
    else:
        new_gz_resource_path = gz_resource_path

    urdf_file = os.path.join(
        package_path,
        'urdf',
        'rover.urdf.xacro'
    )

    world_name = LaunchConfiguration('world')
    world_file = PathJoinSubstitution([
        package_path,
        'worlds',
        world_name,
    ])

    gazebo_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    )

    robot_description = ParameterValue(
        Command([
            'xacro',
            ' ',
            urdf_file
        ]),
        value_type=str
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'world',
            default_value='pipeline_test.sdf',
            description='World file installed by pipeline_rover_description'
        ),

        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=new_gz_resource_path
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                gazebo_launch
            ),
            launch_arguments={
                'gz_args': ['-r ', world_file, ' --render-engine ogre2']
            }.items()
        ),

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

        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-topic',
                'robot_description',
                '-name',
                'pipeline_rover',
                '-x',
                '0.5',
                '-y',
                '0.0',
                '-z',
                '0.04'
            ],
            output='screen'
        ),

        # ROS 2 <-> Gazebo Sim Bridge (Unidirectional)
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ],
            output='screen'
        ),

    ])
