# Starts the Xbox controller driver and the teleop node
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    teleop_config = os.path.join(
        get_package_share_directory('hmh_control'), 'config', 'xbox_teleop.yaml')

    return LaunchDescription([
        # game_controller_node gives the same button/axis layout for every Xbox controller
        Node(
            package='joy',
            executable='game_controller_node',
            name='game_controller',
            parameters=[{'autorepeat_rate': 20.0}],  # keep publishing while a stick is held
        ),
        Node(
            package='hmh_control',
            executable='xbox_teleop_node',
            name='xbox_teleop',
            parameters=[teleop_config],
            output='screen',
        ),
    ])
