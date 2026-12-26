# SPDX-License-Identifier: Apache-2.0
"""Recorder. Start and stop with the service /rk1/recording/set_active."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from rk1_bringup import kit


def generate_launch_description():
    return LaunchDescription([
        *kit.transport(),
        DeclareLaunchArgument('profile', default_value='sensors', description='a profile of recording.yaml'),
        DeclareLaunchArgument('directory', default_value='/data', description='on its own partition, never the root file system'),
        DeclareLaunchArgument('autostart', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('calibration_dir', default_value='/etc/rk1/calibration'),
        DeclareLaunchArgument('disk_limit', default_value=str(kit.config('recording.yaml')['disk_limit']),
                              description='stop when this share of the disk is used'),
        # The time is needed to write the cache to the disk and to close the file.
        Node(package='rk1_bringup', executable='recorder', name='recorder', namespace='rk1', output='screen',
             parameters=[{'profile': LaunchConfiguration('profile'), 'directory': LaunchConfiguration('directory'),
                          'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
                          'disk_limit': ParameterValue(LaunchConfiguration('disk_limit'), value_type=float),
                          'calibration_dir': LaunchConfiguration('calibration_dir')}],
             sigterm_timeout='30', sigkill_timeout='10', respawn=True, respawn_delay=2.0)])
