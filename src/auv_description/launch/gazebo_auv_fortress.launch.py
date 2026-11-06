import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node


def generate_launch_description():
    description_share = get_package_share_directory('auv_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    model_name = LaunchConfiguration('model_name')

    xacro_file = os.path.join(description_share, 'urdf', 'auv.xacro')
    bridge_config = os.path.join(description_share, 'config', 'gz_thruster_bridge.yaml')
    robot_description = Command([FindExecutable(name='xacro'), ' ', xacro_file])
    world_name = LaunchConfiguration('world_name')
    world_file = LaunchConfiguration('world_file')
    # '-s ' (server only) when headless:=true, otherwise nothing.
    server_only = PythonExpression([
        "'-s ' if '", LaunchConfiguration('headless'),
        "'.lower() == 'true' else ''",
    ])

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

    allocator = Node(
        package='auv_control',
        executable='thruster_allocator',
        output='screen',
    )

    controller_config = os.path.join(
        get_package_share_directory('auv_control'), 'config', 'controller.yaml')
    controller = Node(
        package='auv_control',
        executable='depth_attitude_controller',
        parameters=[controller_config, {'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('model_name', default_value='auv'),
        DeclareLaunchArgument(
            'world_name', default_value='auv_empty',
            description='World name; also selects worlds/<world_name>.sdf'),
        # Derived from world_name so that `world_name:=auv_underwater` alone
        # is enough -- no absolute install/ path needed on the command line.
        DeclareLaunchArgument(
            'world_file',
            default_value=PathJoinSubstitution([
                description_share, 'worlds',
                [LaunchConfiguration('world_name'), '.sdf'],
            ]),
            description='Override only to load a world outside the package'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Run the Gazebo server without the GUI'),
        DeclareLaunchArgument(
            'gz_args',
            default_value=[server_only, '-r -v 4 ', world_file],
            description='Arguments passed to Ignition Gazebo'),
        gz_sim,
        state_publisher,
        TimerAction(period=3.0, actions=[spawn_auv]),
        TimerAction(period=4.0, actions=[thruster_bridge, allocator, controller]),
    ])
