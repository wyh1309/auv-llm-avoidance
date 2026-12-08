import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_share = get_package_share_directory('auv_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    model_name = LaunchConfiguration('model_name')
    spawn_z = LaunchConfiguration('spawn_z')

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
        parameters=[{
            'robot_description': ParameterValue(robot_description, value_type=str),
            'use_sim_time': True,
        }],
        output='screen',
    )

    lidar_transform = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0.22', '0', '0.13', '0', '0', '0',
                   'base_link', 'horizontal_lidar_sensor'],
        output='screen',
    )

    spawn_auv = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description', '-name', model_name,
            '-allow_renaming', 'false', '-z', spawn_z,
        ],
        output='screen',
    )

    thruster_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
    )

    scan_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan'],
        parameters=[{'override_frame_id': 'horizontal_lidar_sensor'}],
        output='screen',
    )

    depth_sensor = Node(
        package='auv_control',
        executable='depth_sensor_sim',
        parameters=[
            os.path.join(get_package_share_directory('auv_control'),
                         'config', 'depth_sensor.yaml'),
            {'noise_stddev_m': LaunchConfiguration('depth_sensor_noise_stddev')},
        ],
        output='screen',
    )

    allocator = Node(
        package='auv_control',
        executable='thruster_allocator',
        parameters=[{
            'use_sim_time': True,
            'actuator_delay_frames': ParameterValue(
                LaunchConfiguration('actuator_delay_frames'), value_type=int),
        }],
        output='screen',
    )

    controller_config = LaunchConfiguration('controller_config')
    controller = Node(
        package='auv_control',
        executable='depth_attitude_controller',
        parameters=[controller_config, {'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('enable_controller')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('model_name', default_value='auv'),
        DeclareLaunchArgument(
            'enable_controller', default_value='false',
            description='Explicitly start the closed-loop controller node'),
        DeclareLaunchArgument(
            'actuator_delay_frames', default_value='1',
            description='Wrench frames buffered by the allocator (0-2; default preserves the measured one-frame delay)'),
        DeclareLaunchArgument(
            'depth_sensor_noise_stddev', default_value='0.01',
            description='Depth sensor simulation white noise standard deviation in meters'),
        DeclareLaunchArgument(
            'controller_config',
            default_value=os.path.join(
                get_package_share_directory('auv_control'), 'config', 'controller.yaml'),
            description='Controller ROS parameter file'),
        DeclareLaunchArgument(
            'spawn_z', default_value='1.0',
            description='Initial model height in the selected world'),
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
        lidar_transform,
        TimerAction(period=3.0, actions=[spawn_auv]),
        TimerAction(period=1.0, actions=[thruster_bridge, scan_bridge, depth_sensor]),
        TimerAction(period=4.0, actions=[allocator, controller]),
    ])
