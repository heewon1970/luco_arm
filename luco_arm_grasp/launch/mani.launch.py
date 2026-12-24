"""실물 팔 수동 조작. 자동 파지 없이 X 버튼 복구 서비스를 유지한다."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    options = dict(
        use_mock='true', with_arm='true', use_mock_arm='false',
        with_arm_mission='false', with_joy='true', go_home='false',
        pan_dxl='false', with_nav='false', with_guard='false',
        with_lane='false', with_cameras='false', with_box='false',
        with_victim_box='false', with_planner='false', with_rviz='false',
    )
    return LaunchDescription([
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('luco_bringup'), 'launch', 'luco.launch.py']),
            launch_arguments=options.items()),
        Node(package='luco_arm_hardware', executable='arm_hardware', name='arm_hardware', output='screen'),
    ])
