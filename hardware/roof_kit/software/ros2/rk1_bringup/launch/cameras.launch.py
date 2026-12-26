# SPDX-License-Identifier: Apache-2.0
"""One process for each camera. If one hangs or dies, the others go on."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk1_bringup import kit


def setup(context):
    arg = {n: LaunchConfiguration(n).perform(context) for n in ('sim', 'cameras', 'calibration_dir', 'raw_every', 'reliable_images', 'camera_trigger')}
    sim = arg['sim'] == 'true'
    trigger, why = kit.camera_trigger(arg['camera_trigger'], sim)
    nodes = [
        Node(package='rk1_camera', executable='camera_node', name=c['name'], namespace=f'{kit.NS}/camera/{c["name"]}', output='screen',
             parameters=[kit.camera_parameters(c, arg['calibration_dir'], int(arg['raw_every']), sim, trigger),
                         {'reliable_images': arg['reliable_images'] == 'true'}],
             respawn=True, respawn_delay=2.0)
        for c in kit.choose(kit.sensors()['cameras'], arg['cameras'])]
    follow = 'follow the trigger' if trigger else 'run on their own clock, images carry the capture time'
    return [LogInfo(msg=f'cameras {follow} ({why})'), *nodes]


def generate_launch_description():
    return LaunchDescription([
        *kit.transport(),
        DeclareLaunchArgument('sim', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('cameras', default_value='all', description='all, none or names with commas'),
        DeclareLaunchArgument('calibration_dir', default_value='/etc/rk1/calibration', description='holds <camera>.yaml'),
        DeclareLaunchArgument('raw_every', default_value='1', description='publish every n-th full size image'),
        DeclareLaunchArgument('camera_trigger', default_value='auto', choices=['auto', 'true', 'false'],
                              description='true: every image needs its edge of the trigger. auto asks the camera driver'),
        DeclareLaunchArgument('reliable_images', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup)])
