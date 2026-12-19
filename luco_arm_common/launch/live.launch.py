"""Run visualization only. Robot description, TF and detections come from Luco."""
import sys
from launch import LaunchDescription
from launch.actions import ExecuteProcess, Shutdown
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('luco_arm_common'), 'config', 'live.rviz'])
    return LaunchDescription([
        ExecuteProcess(cmd=[sys.executable, '-m', 'luco_arm_common.grasp_view'], output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', config], on_exit=Shutdown()),
    ])
