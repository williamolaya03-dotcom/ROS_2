from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='turtlesim',
            output='screen',
        ),
        Node(
            package='turtlesim_modes',
            executable='controller',
            name='turtlesim_mode_controller',
            output='screen',
        ),
    ])

