# SPDX-License-Identifier: Apache-2.0
"""Driver of the radar maker (umrr_ros2_driver) or simulated radars, and radar_guard_node behind it."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk1_bringup import kit


def setup(context):
    sim = LaunchConfiguration('sim').perform(context) == 'true'
    radars = kit.choose(kit.sensors()['radars'], LaunchConfiguration('radars').perform(context))
    if not radars:
        return []
    conf = kit.config('radar.yaml')
    guard = kit.radar_guard_parameters(radars, conf, sim)
    driver = []
    if sim:
        driver = [Node(package='rk1_radar', executable='radar_sim_node', name='smart_radar', namespace='rk1', output='screen',
                       parameters=[{'driver_topics': guard['driver_topics']}])]
    elif not kit.missing('umrr_ros2_driver'):
        # The driver writes its parameters into files in its own install folder. It needs the right to write there.
        driver = [Node(package='umrr_ros2_driver', executable='smartmicro_radar_node_exe', name='smart_radar', namespace='rk1',
                       output='screen', parameters=[kit.radar_driver_parameters(radars, conf)], respawn=True, respawn_delay=3.0)]
    # The guard also starts without a driver. It is the one that reports silent radars.
    return [*driver, Node(package='rk1_radar', executable='radar_guard_node', name='radar_guard', namespace='rk1', output='screen',
                          parameters=[guard], respawn=True, respawn_delay=2.0)]


def generate_launch_description():
    return LaunchDescription([
        *kit.transport(),
        DeclareLaunchArgument('sim', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('radars', default_value='all', description='all, none or names with commas'),
        OpaqueFunction(function=setup)])
