# SPDX-License-Identifier: Apache-2.0
"""Static transforms and /robot_description from rk1.urdf."""
from launch import LaunchDescription
from launch_ros.actions import Node

from rk1_bringup import kit


def generate_launch_description():
    with open(kit.share('rk1.urdf'), encoding='utf-8') as f:
        urdf = f.read()
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='rk1_state_publisher', namespace='rk1', output='screen',
             parameters=[{'robot_description': urdf}],
             remappings=[('robot_description', '/robot_description')], respawn=True, respawn_delay=2.0)])
