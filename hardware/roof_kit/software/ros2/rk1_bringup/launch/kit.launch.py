# SPDX-License-Identifier: Apache-2.0
"""The whole kit. kit.launch.py sim:=true runs on any computer, without hardware."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from rk1_bringup import kit

ARGUMENTS = {
    'sim': ('false', 'simulated boards, cameras, lidar and radars'),
    'sim_dir': ('/tmp/rk1_sim', 'folder of the simulated serial ports'),
    'cameras': ('all', 'all, none or names with commas'),
    'radars': ('all', 'all, none or names with commas'),
    'lidar': ('true', 'start the lidar'),
    'camera_trigger': ('auto', 'auto, true, or false for cameras that run on their own clock'),
    'calibration_dir': ('/etc/rk1/calibration', 'holds <camera>.yaml'),
    'record': ('off', 'off, or a profile of recording.yaml. The recorder waits for its service unless record_now is true'),
    'record_dir': ('/data', 'folder for the recordings'),
    'record_now': ('false', 'start to record at once'),
    'visionsense': ('false', 'also start the perception nodes of this repository on the topics of the kit'),
}


def setup(context):
    a = {n: LaunchConfiguration(n).perform(context) for n in ARGUMENTS}

    def include(name, **arguments):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(kit.share('launch', f'{name}.launch.py')),
                                        launch_arguments=arguments.items())
    out = kit.transport()
    raw_every = 1
    if a['record'] != 'off':
        profiles = kit.config('recording.yaml')['profiles']
        if a['record'] not in profiles:
            raise ValueError(f'no recording profile {a["record"]}, there are {sorted(profiles)}')
        raw_every = profiles[a['record']].get('raw_every', 1)
        out.append(include('recording', profile=a['record'], directory=a['record_dir'], autostart=a['record_now'],
                           calibration_dir=a['calibration_dir']))
    out += [
        LogInfo(msg='RK1 kit, simulated' if a['sim'] == 'true' else 'RK1 kit'),
        include('description'),
        include('hw', sim=a['sim'], sim_dir=a['sim_dir'], lidar=a['lidar']),
        include('cameras', sim=a['sim'], cameras=a['cameras'], calibration_dir=a['calibration_dir'], raw_every=str(raw_every),
                camera_trigger=a['camera_trigger']),
        include('radars', sim=a['sim'], radars=a['radars'])]
    if a['lidar'] == 'true':
        out.append(include('lidar', sim=a['sim']))
    out.append(include('health', cameras=a['cameras'], radars=a['radars'], lidar=a['lidar']))
    if a['visionsense'] == 'true':
        out.append(include('visionsense_bridge', calibration_dir=a['calibration_dir']))
    return out


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(n, default_value=v, description=d) for n, (v, d) in ARGUMENTS.items()),
        OpaqueFunction(function=setup)])
