from setuptools import setup

package_name = 'luco_arm_common'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/arm.yaml', 'config/live.rviz']),
        ('share/' + package_name + '/launch', ['launch/display.launch.py', 'launch/live.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hw',
    maintainer_email='hw@todo.todo',
    description='Luco arm kinematics and workspace limits shared by teleop and the planner',
    license='Apache-2.0',
)
