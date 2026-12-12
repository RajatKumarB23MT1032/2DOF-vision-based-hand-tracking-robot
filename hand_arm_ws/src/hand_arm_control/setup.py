from glob import glob

from setuptools import setup

package_name = 'hand_arm_control'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rajat',
    maintainer_email='rajat@todo.todo',
    description='Hand-tracking control of a 2-DOF arm through an Arduino Mega',
    license='MIT',
    entry_points={
        'console_scripts': [
            'hand_tracker = hand_arm_control.hand_tracking_node:main',
            'arm_controller = hand_arm_control.arm_controller_node:main',
            'serial_bridge = hand_arm_control.serial_bridge_node:main',
            'kinematics_check = hand_arm_control.kinematics:main',
            'camera_check = hand_arm_control.camera_check:main',
        ],
    },
)
