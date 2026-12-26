# SPDX-License-Identifier: Apache-2.0
"""Driver of the lidar maker with the parameters of the kit, or a simulated lidar on the same topics."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk1_bringup import kit


def setup(context):
    arg = {n: LaunchConfiguration(n).perform(context) for n in ('sim', 'hostname', 'sim_columns')}
    out = []
    for lidar in kit.sensors()['lidars']:
        namespace = f'{kit.NS}/lidar/{lidar["name"]}'
        frame = {'point_cloud_frame': lidar['frame_id']}
        if arg['sim'] == 'true':
            out.append(Node(package='rk1_bringup', executable='sim_lidar', name='os_driver', namespace=namespace, output='screen',
                            parameters=[{**frame, 'rate': float(lidar['rate_hz']), 'columns': int(arg['sim_columns'])}]))
            continue
        if kit.missing('ouster_ros'):
            continue
        own = {**frame, 'sensor_frame': lidar['frame_id'], 'lidar_mode': lidar['mode']}
        if arg['hostname']:
            own['sensor_hostname'] = arg['hostname']
        out += [
            Node(package='ouster_ros', executable='os_driver', name='os_driver', namespace=namespace, output='screen',
                 parameters=[kit.share('config', 'ouster.yaml'), own], respawn=True, respawn_delay=3.0),
            # The driver is a lifecycle node. Somebody has to configure and to activate it, also after a restart.
            Node(package='rk1_bringup', executable='lifecycle_keeper', name=f'{lidar["name"]}_keeper', namespace='rk1', output='screen',
                 parameters=[{'node': f'{namespace}/os_driver'}], respawn=True, respawn_delay=2.0)]
    return out


def generate_launch_description():
    return LaunchDescription([
        *kit.transport(),
        DeclareLaunchArgument('sim', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('hostname', default_value='', description='address of the lidar if it is not the one in ouster.yaml'),
        DeclareLaunchArgument('sim_columns', default_value='512', description='columns of a simulated scan'),
        OpaqueFunction(function=setup)])
