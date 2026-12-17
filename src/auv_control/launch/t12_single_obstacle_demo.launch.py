"""Single-obstacle L1 demonstration; controller gains and world stay unchanged.

The existing velocity controller must use yaw_mode=rate to consume L1's absolute
angular velocity. Override only its runtime mode and depth, not controller.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    control_share = get_package_share_directory('auv_control')
    description_share = get_package_share_directory('auv_description')
    gazebo_launch = os.path.join(description_share, 'launch', 'gazebo_auv_fortress.launch.py')
    goal_x = LaunchConfiguration('goal_x')
    goal_y = LaunchConfiguration('goal_y')
    headless = LaunchConfiguration('headless')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch),
        launch_arguments={
            'world_name': 'auv_scene_obstacle',
            'spawn_z': '-8.0',
            'enable_controller': 'false',
            'headless': headless,
        }.items(),
    )
    avoider = Node(
        package='auv_control', executable='auv_local_avoider', output='screen',
        parameters=[{'use_sim_time': True}],
    )
    commander = Node(
        package='auv_control', executable='goal_commander', output='screen',
        parameters=[{
            'use_sim_time': True,
            'goal_x': ParameterValue(goal_x, value_type=float),
            'goal_y': ParameterValue(goal_y, value_type=float),
            'cruise_speed': 0.3,
            'goal_tol': 0.3,
            'k_yaw': 1.0,
            'wz_max_task': 0.3,
        }],
    )
    velocity_controller = Node(
        package='auv_control', executable='depth_attitude_controller', output='screen',
        parameters=[os.path.join(control_share, 'config', 'controller.yaml'), {
            'use_sim_time': True, 'desired_z': -8.0,
            'yaw_mode': 'rate', 'vel_mode': 'velocity',
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('enable_controller', default_value='true'),
        DeclareLaunchArgument('goal_x', default_value='4.5'),
        DeclareLaunchArgument('goal_y', default_value='0.0'),
        LogInfo(msg=[
            'T12 single-obstacle L1 demo: goal=(', goal_x, ',', goal_y,
            '), L1, desired_z=-8, yaw_mode=rate, vel_mode=velocity; ',
            'd0=1.3, k_r=0.15, v_y_max=0.10, v_max=0.30, wz_max=0.30']),
        gazebo,
        avoider,
        commander,
        velocity_controller,
    ])
