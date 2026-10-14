from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution([
        FindPackageShare('auv_description'), 'urdf', 'auv.xacro'
    ])
    rviz_file = PathJoinSubstitution([
        FindPackageShare('auv_description'), 'config', 'auv.rviz'
    ])
    robot_description = {
        'robot_description': Command([FindExecutable(name='xacro'), ' ', xacro_file])
    }
    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[robot_description],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_file],
            output='screen',
        ),
    ])
