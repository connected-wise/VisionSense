# SPDX-License-Identifier: Apache-2.0
"""Perception nodes of the package visionconnect on the topics of the kit.

Not started, because the kit replaces them: camera_stereo, stereo_depth_ffs, imu_gps. Without stereo depth bev takes the distance
from the height of the camera over a flat road, and the 3D boxes of gui are off.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rk1_bringup import kit


def bev_calibration(camera, folder):
    """bev reads the format of stereo_calib.yaml, so the intrinsics go into such a file."""
    (fx, fy, cx, cy), _ = kit.half_intrinsics(camera, folder)
    path = os.path.join(os.environ.get('ROS_HOME', os.path.expanduser('~/.ros')), 'rk1', f'{camera["name"]}_half.yaml')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump({'image_width': camera['half']['width'], 'image_height': camera['half']['height'],
                        'K_left': {'rows': 3, 'cols': 3, 'data': [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]}}, f)
    return path


def setup(context):
    a = {n: LaunchConfiguration(n).perform(context) for n in ('camera', 'second_camera', 'calibration_dir', 'config', 'driver_monitor')}
    sensors = kit.sensors()
    camera, second = (kit.choose(sensors['cameras'], a[n])[0] for n in ('camera', 'second_camera'))
    image, half = camera['topics']['image_half'], camera['half']
    config = kit.load(a['config'] or os.path.join(get_package_share_directory('visionconnect'), 'config', 'config.yaml'))
    nav = sensors['navigation']
    imu, fix = nav['imu']['topic'], nav['fix']['topic']
    with open(kit.share('rk1.urdf'), encoding='utf-8') as f:
        height = kit.height(f.read(), camera['frame_id'])

    # bev and gui subscribe with these absolute names. Only bev needs the adapted forms.
    adapted = [('/imu_gps/imu/data', f'{kit.NS}/visionsense/imu'), ('/imu_gps/gps/fix', fix),
               ('/imu_gps/gps/velocity', f'{kit.NS}/visionsense/velocity')]
    plain = [('/imu_gps/imu/data', imu), ('/imu_gps/gps/fix', fix)]

    def node(name, remappings=(), extra=None, **kw):
        parameters = dict((config.get(name) or {}).get('ros__parameters') or {})
        parameters.update(extra or {})
        return Node(package='visionconnect', executable=name, name=name, output='screen',
                    parameters=[parameters] if parameters else [], remappings=list(remappings), **kw)

    env = {'DISPLAY': os.environ.get('DISPLAY', ':0')}
    if os.environ.get('XAUTHORITY'):
        env['XAUTHORITY'] = os.environ['XAUTHORITY']
    out = [
        *kit.transport(),
        Node(package='rk1_bringup', executable='visionsense_adapter', name='visionsense_adapter', namespace='rk1', output='screen',
             parameters=[{'imu_frame': nav['imu']['frame_id']}], respawn=True, respawn_delay=2.0),
        node('detect', [('/detect/image_in', image)]),
        node('classify', [('/classify/signs_in', '/detect/signs')]),
        node('lanedet', [('/lanedet/image_in', image)]),
        # The optical centre lies in the middle of the image. The value in config.yaml belongs to the old stereo camera.
        node('adas', [('/adas/lanes_in', '/lanedet/lanes')],
             {'image_width': half['width'], 'image_height': half['height'], 'ref_center_x_normalized': 0.5}),
        node('bev', [('/bev/detect_in', '/detect/detections'), ('/bev/lanes_in', '/lanedet/lanes'),
                     ('/bev/adas_in', '/adas/adas_alerts'), *adapted],
             {'calibration_file': bev_calibration(camera, a['calibration_dir']), 'camera_height_m': height}),
        node('gui', [('/gui/image_in', image), ('/gui/detect_in', '/detect/detections'), ('/gui/signs_in', '/classify/signs'),
                     ('/gui/lanes_in', '/lanedet/lanes'), ('/gui/adas_in', '/adas/adas_alerts'), *plain],
             {'display': bool((config.get('ui') or {}).get('display', False)), 'enable_3d_boxes': False}, additional_env=env),
        node('dashboard', [
            ('/dashboard/image_in', image), ('/dashboard/image_in_right', second['topics']['image_half']),
            ('/dashboard/detect_in', '/detect/detections'), ('/dashboard/signs_in', '/detect/signs'),
            ('/dashboard/lanes_in', '/lanedet/lanes'), ('/dashboard/gui_in', '/gui/fusion'),
            ('/dashboard/depth_in', '/stereo_depth/depth_color'), ('/dashboard/driver_in', '/driver_monitor/image'),
            ('/dashboard/bev_in', '/bev/image'), ('/dashboard/gps_in', fix), ('/dashboard/imu_in', imu),
            ('/dashboard/dms_in', '/driver_monitor/state')])]
    if a['driver_monitor'] == 'true':
        out.append(node('driver_monitor'))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='front_wide', description='camera for detect, lanedet, bev, gui and dashboard'),
        DeclareLaunchArgument('second_camera', default_value='rear_wide', description='second image that the dashboard can switch to'),
        DeclareLaunchArgument('calibration_dir', default_value='/etc/rk1/calibration'),
        DeclareLaunchArgument('config', default_value='', description='config.yaml of visionconnect, empty: the installed one'),
        DeclareLaunchArgument('driver_monitor', default_value='false', choices=['true', 'false'],
                              description='needs a camera in the cabin on /camera/raw, which is not part of the kit'),
        OpaqueFunction(function=setup)])
