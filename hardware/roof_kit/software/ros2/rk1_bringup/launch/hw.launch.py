# SPDX-License-Identifier: Apache-2.0
"""Nodes of the two boards RK-PWR and RK-NAV, and the heat rules that need them. With sim:=true also the simulated boards."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk1_bringup import kit


def setup(context):
    arg = {n: LaunchConfiguration(n).perform(context) for n in ('sim', 'sim_dir', 'power_device', 'nav_device', 'calibrated_heading_deg', 'lidar')}
    sim = arg['sim'] == 'true'
    params = os.path.join(get_package_share_directory('rk1_hw'), 'config', 'rk1_hw.yaml')
    power, nav, nodes = {'device': arg['power_device']}, {'device': arg['nav_device']}, []
    if arg['calibrated_heading_deg']:
        nav['heading_offset_deg'] = float(arg['calibrated_heading_deg'])
    if sim:
        # Without this line the simulation would switch off the computer it runs on.
        power = {'device': f'{arg["sim_dir"]}/rk_pwr', 'poweroff_command': ['true'], 'module': 'T5000',
                 'inside_fan_root': ''}
        nav.update(device=f'{arg["sim_dir"]}/rk_nav')
        nodes.append(Node(package='rk1_hw', executable='simulate_boards', output='screen',
                          arguments=['--power', power['device'], '--nav', nav['device']]))
    for name, extra in (('power', power), ('nav', nav)):
        nodes.append(Node(
            package='rk1_hw', executable=f'{name}_node', name=f'rk_{"pwr" if name == "power" else name}', namespace='rk1', output='screen',
            parameters=[params, extra], respawn=True, respawn_delay=2.0))
    # RK-PWR feeds the first lidar of sensors.yaml from its output LIDAR_A.
    driver = f'{kit.NS}/lidar/{kit.sensors()["lidars"][0]["name"]}/os_driver' if arg['lidar'] == 'true' else ''
    nodes.append(Node(package='rk1_bringup', executable='heat_guard', name='heat_guard', namespace='rk1', output='screen',
                      parameters=[{'lidar_driver': driver, 'lidar_output': 'LIDAR_A'}], respawn=True, respawn_delay=2.0))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('sim_dir', default_value='/tmp/rk1_sim', description='folder of the simulated serial ports'),
        DeclareLaunchArgument('power_device', default_value='/dev/rk_pwr'),
        DeclareLaunchArgument('nav_device', default_value='/dev/rk_nav'),
        DeclareLaunchArgument('calibrated_heading_deg', default_value='', description='heading_offset_deg of rk_nav after a calibration'),
        DeclareLaunchArgument('lidar', default_value='true', choices=['true', 'false'], description='the heat rule of the lidar'),
        OpaqueFunction(function=setup)])
