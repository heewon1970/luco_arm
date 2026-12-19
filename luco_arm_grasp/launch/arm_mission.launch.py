"""팔 미션 노드 묶음 (팀 luco_bringup 이 with_arm 일 때 include).

  move_group   MoveIt 경로 계획 서버 (grasp_supply 가 관절 목표를 보냄)
  arm_hardware 팔 전원 라이프사이클 노드 (Task Planner 가 단계마다 켜고 끔)
  grasp_supply GRASP_SUPPLY 단계 노드 (/arm/grasp_supply/start | cancel | status)

  ros2 launch luco_arm_grasp arm_mission.launch.py
  ros2 launch luco_arm_grasp arm_mission.launch.py with_moveit:=false   # move_group 은 따로 띄웠을 때
  ros2 launch luco_arm_grasp arm_mission.launch.py check_grip:=false    # mock (손가락이 끝까지 닫혀서 빈손으로 보임)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    with_moveit = LaunchConfiguration('with_moveit')
    check_grip = LaunchConfiguration('check_grip')
    return LaunchDescription([
        DeclareLaunchArgument('with_moveit', default_value='true', description='move_group 도 같이 띄움'),
        DeclareLaunchArgument('check_grip', default_value='true', description='닫은 뒤 그리퍼 각도로 쥐었는지 확인'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('luco_arm_moveit_config'), 'launch', 'move_group.launch.py'])),
            condition=IfCondition(with_moveit)),
        Node(package='luco_arm_hardware', executable='arm_hardware', name='arm_hardware', output='screen'),
        Node(package='luco_arm_grasp', executable='grasp_supply', name='grasp_supply', output='screen',
             parameters=[{'check_grip': ParameterValue(check_grip, value_type=bool)}]),
    ])
