"""Luco 매니퓰레이터(팔 4축 + 그리퍼) bringup.

모터 없이 테스트:  ros2 launch luco_arm_bringup arm_bringup.launch.py use_mock_arm:=true
실제 다이나믹셀:   ros2 launch luco_arm_bringup arm_bringup.launch.py   (port 기본값 = U2D2 by-id 경로)
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import yaml
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


GRIPPER_DRIVEN = 'gripper_left_joint1'
GRIPPER_RIGHT = 'gripper_right_joint1'


def mimic_right_gripper(doc):
    """오른쪽 그리퍼를 왼쪽(gripper_left_joint1)의 mimic 으로 바꿈 (팀 luco_description 파일은 그대로 둠).

    그리퍼 모터 2개(ID 5, 6)는 ros2_control 에서 관절 하나(gripper_left_joint1)로 묶여 있어서,
    팀 모델처럼 오른쪽 gripper_right_joint1 이 독립 관절이면 RViz 에서 오른쪽 손가락이 0 에 멈춰 있음.
    여기서 메모리 안의 URDF 만 고침:
      - gripper_right_joint1 에 mimic(gripper_left_joint1 x -1) 추가
      - gripper_right_joint1 을 따르던 mimic 들은 gripper_left_joint1 을 직접 따르게 (mimic 의 mimic 방지)
    팀 모델에 이미 mimic 이 들어 있으면 아무것도 바꾸지 않음.
    """
    joints = {j.getAttribute('name'): j for j in doc.getElementsByTagName('joint')}
    right = joints.get(GRIPPER_RIGHT)
    if right is None or GRIPPER_DRIVEN not in joints or right.getElementsByTagName('mimic'):
        return
    for j in joints.values():
        for m in j.getElementsByTagName('mimic'):
            if m.getAttribute('joint') == GRIPPER_RIGHT:
                # j = k * right + c,  right = -left  ->  j = -k * left + c
                k = float(m.getAttribute('multiplier') or 1.0)
                m.setAttribute('joint', GRIPPER_DRIVEN)
                m.setAttribute('multiplier', str(-k))
    mimic = doc.createElement('mimic')
    mimic.setAttribute('joint', GRIPPER_DRIVEN)
    mimic.setAttribute('multiplier', '-1.0')
    mimic.setAttribute('offset', '0.0')
    right.appendChild(mimic)


def launch_setup(context):
    share = get_package_share_directory('luco_arm_bringup')
    description_share = get_package_share_directory('luco_description')

    doc = xacro.process_file(
        os.path.join(share, 'urdf', 'luco_arm.urdf.xacro'),
        mappings={
            'use_mock_arm': LaunchConfiguration('use_mock_arm').perform(context),
            'dxl_port_name': LaunchConfiguration('port').perform(context),
        },
    )
    mimic_right_gripper(doc)
    robot_description = doc.toxml()
    controllers = os.path.join(share, 'config', 'arm_controllers.yaml')

    def spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager'],
        )

    arm_spawner = spawner('arm_controller')
    home = home_pose()
    go_home = ExecuteProcess(cmd=[
        'ros2', 'topic', 'pub', '--once', '-w', '1', '/arm_controller/joint_trajectory',
        'trajectory_msgs/msg/JointTrajectory',
        f'{{joint_names: [arm_joint1, arm_joint2, arm_joint3, arm_joint4], '
        f'points: [{{positions: {home}, time_from_start: {{sec: 6}}}}]}}',
    ], output='screen')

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
        arm_spawner,
        spawner('gripper_controller'),
        # arm_controller 가 켜지면 ○ home 자세로 천천히 이동 (값은 텔레옵 yaml 의 home 프리셋)
        RegisterEventHandler(
            OnProcessExit(target_action=arm_spawner, on_exit=[go_home]),
            condition=IfCondition(LaunchConfiguration('go_home')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(description_share, 'rviz', 'display.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ]


def home_pose():
    """텔레옵 yaml 의 home 프리셋 관절각 4개 (프리셋을 바꾸면 bringup 시작 자세도 같이 바뀜)."""
    path = os.path.join(get_package_share_directory('luco_arm_teleop'), 'config', 'joy_teleop.yaml')
    with open(path) as f:
        p = yaml.safe_load(f)['arm_joy_teleop']['ros__parameters']
    i = p['preset_names'].index('home')
    home = [float(x) for x in p['preset_poses'][4 * i:4 * i + 4]]
    assert len(home) == 4, home
    return home


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_mock_arm', default_value='false',
            description='true: 다이나믹셀 없이 가짜 하드웨어(mock)로 팔/그리퍼 실행'),
        DeclareLaunchArgument(
            'port', default_value='/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FT2N06S5-if00-port0',
            description='U2D2 시리얼 포트'),
        DeclareLaunchArgument(
            'go_home', default_value='true',
            description='true: 컨트롤러가 켜지면 ○ home 자세로 6 초 동안 이동'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='RViz 실행 여부'),
        OpaqueFunction(function=launch_setup),
    ])
