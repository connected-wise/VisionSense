# SPDX-License-Identifier: Apache-2.0
"""One process for each camera. If one hangs or dies, the others go on."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk1_bringup import kit


def setup(context):
    arg = {n: LaunchConfiguration(n).perform(context) for n in ('sim', 'cameras', 'calibration_dir', 'raw_every', 'reliable_images')}
    return [
        Node(package='rk1_camera', executable='camera_node', name=c['name'], namespace=f'{kit.NS}/camera/{c["name"]}', output='screen',
             parameters=[kit.camera_parameters(c, arg['calibration_dir'], int(arg['raw_every']), arg['sim'] == 'true'),
                         {'reliable_images': arg['reliable_images'] == 'true'}],
             respawn=True, respawn_delay=2.0)
        for c in kit.choose(kit.sensors()['cameras'], arg['cameras'])]


def generate_launch_description():
    return LaunchDescription([
        *kit.transport(),
        DeclareLaunchArgument('sim', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('cameras', default_value='all', description='all, none or names with commas'),
        DeclareLaunchArgument('calibration_dir', default_value='/etc/rk1/calibration', description='holds <camera>.yaml'),
        DeclareLaunchArgument('raw_every', default_value='1', description='publish every n-th full size image'),
        DeclareLaunchArgument('reliable_images', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup)])
