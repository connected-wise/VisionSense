# SPDX-License-Identifier: Apache-2.0
"""Health monitor for the sensors that are switched on."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk1_bringup import kit


def setup(context):
    arg = {n: LaunchConfiguration(n).perform(context) for n in ('cameras', 'lidar', 'radars')}
    s = kit.sensors()
    s['cameras'], s['radars'] = kit.choose(s['cameras'], arg['cameras']), kit.choose(s['radars'], arg['radars'])
    s['lidars'] = s['lidars'] if arg['lidar'] == 'true' else []
    return [Node(package='rk1_bringup', executable='health_monitor', name='health_monitor', namespace='rk1', output='screen',
                 parameters=[kit.health_parameters(kit.config('health.yaml'), s)], respawn=True, respawn_delay=2.0)]


def generate_launch_description():
    return LaunchDescription([
        *kit.transport(),
        DeclareLaunchArgument('cameras', default_value='all'),
        DeclareLaunchArgument('lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('radars', default_value='all'),
        OpaqueFunction(function=setup)])
