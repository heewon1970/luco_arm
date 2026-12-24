"""Grasp-only bringup. Use the same D435 drivers and TF as lane_stack."""
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package, filename, **args):
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(package), 'launch', filename]),
        launch_arguments=args.items(),
    )])


def generate_launch_description():
    return LaunchDescription([
        include('luco_bringup', 'luco.launch.py',
                use_mock='true', with_arm='true', use_mock_arm='false',
                with_arm_mission='true', with_joy='true', go_home='false',
                pan_dxl='false', pan_fixed='true', lane_pan='none',
                with_nav='false', with_guard='false', with_lane='false',
                with_cameras='false', with_box='true', with_victim_box='false',
                with_planner='false', with_rviz='false'),
        include('lane_nav', 'lane_nav.launch.py',
                cameras='true', wrist='true', calib_tf='true', pan='none',
                grid='false', path='false', autostart='false'),
    ])
