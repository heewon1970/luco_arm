import os
from glob import glob

from setuptools import setup

package_name = 'luco_arm_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hw',
    maintainer_email='hw@todo.todo',
    description='Joystick end-effector teleop for the Luco manipulator (numerical IK)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'joy_teleop = luco_arm_teleop.joy_teleop:main',
        ],
    },
)
