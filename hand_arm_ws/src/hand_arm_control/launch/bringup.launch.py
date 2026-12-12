import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('hand_arm_control')
    params = os.path.join(share, 'config', 'arm_params.yaml')
    with open(params) as f:
        cfg = yaml.safe_load(f)['arm_controller']['ros__parameters']
    with open(os.path.join(share, 'urdf', 'two_link_arm.urdf.in')) as f:
        template = f.read()
    mount_xyz = ' '.join(str(v) for v in cfg['camera_mount_xyz'])
    mount_rpy = ' '.join(str(math.radians(v)) for v in cfg['camera_mount_rpy_deg'])
    robot_description = template.replace('CAM_XYZ', mount_xyz).replace('CAM_RPY', mount_rpy)

    camera = LaunchConfiguration('camera')
    rsp = LaunchConfiguration('rsp')

    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('rsp', default_value='false'),
        Node(package='hand_arm_control', executable='serial_bridge',
             parameters=[params], output='screen'),
        Node(package='hand_arm_control', executable='arm_controller',
             parameters=[params], output='screen'),
        Node(package='hand_arm_control', executable='hand_tracker',
             parameters=[params], output='screen', condition=IfCondition(camera)),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}],
             output='screen', condition=IfCondition(rsp)),
    ])
