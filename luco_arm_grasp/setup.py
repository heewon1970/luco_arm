from glob import glob

from setuptools import setup

package_name = 'luco_arm_grasp'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hw',
    maintainer_email='hw@todo.todo',
    description='Autonomous supply-box grasping for the Luco arm',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'box_target = luco_arm_grasp.box_target:main',
            'grasp_supply = luco_arm_grasp.grasp_supply:main',
            'arm_hardware = luco_arm_grasp.arm_hardware:main',
        ],
    },
)
