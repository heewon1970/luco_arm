"""Luco 매니퓰레이터(팔 4축 + 그리퍼) bringup.

모터 없이 테스트:  ros2 launch luco_arm_bringup arm_bringup.launch.py use_mock_arm:=true
실제 다이나믹셀:   ros2 launch luco_arm_bringup arm_bringup.launch.py port:=/dev/ttyUSB0
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    share = get_package_share_directory('luco_arm_bringup')
    description_share = get_package_share_directory('luco2_description')

    robot_description = xacro.process_file(
        os.path.join(share, 'urdf', 'luco_arm.urdf.xacro'),
        mappings={
            'use_mock_arm': LaunchConfiguration('use_mock_arm').perform(context),
            'dxl_port_name': LaunchConfiguration('port').perform(context),
        },
    ).toxml()
    controllers = os.path.join(share, 'config', 'arm_controllers.yaml')

    def spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager'],
        )

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[controllers],
            output='screen',
        ),
        # 다이나믹셀 플러그인은 URDF mimic 관절을 발행하지 않으므로,
        # broadcaster 값을 받아 mimic 관절까지 채운 /joint_states 를 여기서 발행
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            parameters=[{
                'source_list': ['/joint_state_broadcaster/joint_states'],
                'rate': 50,
            }],
        ),
        spawner('joint_state_broadcaster'),
        spawner('arm_controller'),
        spawner('gripper_controller'),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(description_share, 'config', 'display.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_mock_arm', default_value='false',
            description='true: 다이나믹셀 없이 가짜 하드웨어(mock)로 팔/그리퍼 실행'),
        DeclareLaunchArgument(
            'port', default_value='/dev/ttyUSB0',
            description='U2D2 시리얼 포트'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='RViz 실행 여부'),
        OpaqueFunction(function=launch_setup),
    ])
