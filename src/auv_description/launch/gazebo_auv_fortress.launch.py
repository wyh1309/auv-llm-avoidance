import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    description_share = get_package_share_directory('auv_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    model_name = LaunchConfiguration('model_name')

    default_world_file = os.path.join(description_share, 'worlds', 'auv_empty.sdf')
    xacro_file = os.path.join(description_share, 'urdf', 'auv.xacro')
    bridge_config = os.path.join(description_share, 'config', 'gz_thruster_bridge.yaml')
    robot_description = Command([FindExecutable(name='xacro'), ' ', xacro_file])
    world_name = LaunchConfiguration('world_name')
    world_file = LaunchConfiguration('world_file')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items(),
    )

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn_auv = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description', '-name', model_name,
            '-allow_renaming', 'false', '-z', '1.0',
        ],
        output='screen',
    )

    thruster_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
    )

    thrust_to_wrench = Node(
        package='auv_control',
        executable='thrust_to_wrench',
        parameters=[{'model_name': model_name, 'world_name': world_name}],
        output='screen',
    )

    allocator = Node(
        package='auv_control',
        executable='thruster_allocator',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('model_name', default_value='auv'),
        DeclareLaunchArgument('world_name', default_value='auv_empty'),
        DeclareLaunchArgument('world_file', default_value=default_world_file),
        DeclareLaunchArgument(
            'gz_args', default_value=['-r -v 4 ', world_file],
            description='Arguments passed to Ignition Gazebo'),
        gz_sim,
        state_publisher,
        TimerAction(period=3.0, actions=[spawn_auv]),
        TimerAction(period=4.0, actions=[thruster_bridge, thrust_to_wrench, allocator]),
    ])
