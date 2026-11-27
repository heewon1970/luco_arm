"""조이스틱 텔레옵. 먼저 luco_arm_bringup 을 띄운 뒤 실행.

  ros2 launch luco_arm_bringup arm_bringup.launch.py use_mock_arm:=true
  ros2 launch luco_arm_teleop joy_teleop.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('luco_arm_teleop'), 'config', 'joy_teleop.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'start_joy', default_value='true',
            description='false 면 /joy 를 다른 곳에서 받음 (예: 테스트용 가짜 입력)'),
        Node(
            package='joy',
            executable='game_controller_node',
            name='joy_node',
            parameters=[{'autorepeat_rate': 30.0, 'deadzone': 0.05}],
            condition=IfCondition(LaunchConfiguration('start_joy')),
        ),
        Node(
            package='luco_arm_teleop',
            executable='joy_teleop',
            name='arm_joy_teleop',
            parameters=[config],
            output='screen',
        ),
    ])
