"""실물 제어 없이 관절 GUI와 RViz에서 Luco 및 TCP를 확인한다."""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

from luco_arm_common import arm_config


def display_urdf(path, show_tcp):
    doc = xacro.process_file(str(path)).toxml()
    if not show_tcp:
        return doc

    cfg = arm_config.load()
    robot = ET.fromstring(doc)
    if robot.find(f"link[@name='{cfg['tip_link']}']") is None:
        raise ValueError(f"URDF에 {cfg['tip_link']} 링크가 없습니다.")
    if robot.find("link[@name='tcp_link']") is not None:
        raise ValueError('URDF에 tcp_link가 이미 있습니다. show_tcp:=false로 실행하세요.')
    # RViz 전용 시각 형상. 충돌 검사나 관성에는 포함하지 않는다.
    robot.append(ET.fromstring("""
        <link name="tcp_link">
          <visual>
            <geometry><sphere radius="0.008"/></geometry>
            <material name="luco_tcp_red"><color rgba="1 0 0 1"/></material>
          </visual>
        </link>"""))
    joint = ET.SubElement(robot, 'joint', name='tcp_fixed_joint', type='fixed')
    ET.SubElement(joint, 'parent', link=cfg['tip_link'])
    ET.SubElement(joint, 'child', link='tcp_link')
    ET.SubElement(joint, 'origin', xyz=' '.join(map(str, cfg['tcp_offset'])))
    return ET.tostring(robot, encoding='unicode')


def display_nodes(context):
    share = Path(get_package_share_directory('luco_description'))
    show_tcp = IfCondition(LaunchConfiguration('show_tcp')).evaluate(context)
    urdf = display_urdf(share / 'urdf/luco_description.urdf.xacro', show_tcp)
    gui = LaunchConfiguration('gui')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(gui)),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             condition=UnlessCondition(gui)),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz/display.rviz')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('show_tcp', default_value='true', description='TCP 빨간 구와 TF 표시'),
        DeclareLaunchArgument('gui', default_value='true', description='관절 슬라이더 표시'),
        OpaqueFunction(function=display_nodes),
    ])
