"""팔 조이스틱 텔레옵. 보통은 팀 luco_bringup 이 같이 켬 (with_arm:=true, with_joy:=true).

조이스틱은 luco_joy 하나만 읽고, 만들기 버튼으로 팔 모드가 되면 /arm_joy 로 넘겨 줌.
따로 켤 때(bringup 을 with_joy:=false 로 띄운 뒤 등)는 luco_joy 도 켜져 있어야 함:

  ros2 launch luco_joy joy.launch.py
  ros2 launch luco_arm_teleop joy_teleop.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('luco_arm_teleop'), 'config', 'joy_teleop.yaml')
    return LaunchDescription([
        Node(
            package='luco_arm_teleop',
            executable='joy_teleop',
            name='arm_joy_teleop',
            parameters=[config],
            output='screen',
        ),
    ])
