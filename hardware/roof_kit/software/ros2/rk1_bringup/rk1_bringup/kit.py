# SPDX-License-Identifier: Apache-2.0
"""Turns sensors.yaml and rk1.urdf into parameters. The launch files take every name of a sensor from here."""
import os
import re
import xml.etree.ElementTree as ElementTree

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory

NS = '/rk1'
# The camera driver of software/linux says here if it has register tables that switch the camera to the external trigger.
DRIVER_TRIGGER = '/sys/module/rk_isx031/parameters/external_trigger'


def share(*parts):
    return os.path.join(get_package_share_directory('rk1_bringup'), *parts)


def load(path):
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def config(name):
    return load(share('config', name))


def sensors():
    return load(share('sensors.yaml'))


def transport():
    """Launch actions that give every node room for large images. A setting that the user made stays."""
    from launch.actions import SetEnvironmentVariable
    if any(os.environ.get(n) for n in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTDDS_BUILTIN_TRANSPORTS')):
        return []
    return [SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', share('config', 'fastdds_rk1.xml'))]


def choose(items, names):
    """The sensors with these names. names: 'all', 'none' or a list with commas."""
    names = names.strip()
    if names in ('all', 'none', ''):
        return list(items) if names == 'all' else []
    wanted = [n.strip() for n in names.split(',') if n.strip()]
    unknown = set(wanted) - {i['name'] for i in items}
    if unknown:
        raise ValueError(f'no sensor {sorted(unknown)}, there are {[i["name"] for i in items]}')
    return [i for i in items if i['name'] in wanted]


def expand(names, kit):
    """Fills in {camera}, {radar} and {lidar}. Keeps the order and drops double names."""
    out = []
    for name in names:
        word = re.search(r'\{(camera|radar|lidar)\}', name)
        found = [name.replace(word[0], s['name']) for s in kit[word[1] + 's']] if word else [name]
        out += [n for n in found if n not in out]
    return out


def calibration_file(name, folder):
    path = os.path.join(folder, f'{name}.yaml')
    return path if folder and os.path.isfile(path) else ''


def missing(package):
    """An error in the launch log if a package of somebody else is not installed. The rest of the kit has to start in any case."""
    try:
        get_package_prefix(package)
        return False
    except PackageNotFoundError:
        from launch.logging import get_logger
        get_logger('rk1').error(f'{package} is not installed. Its sensors stay without data, everything else starts')
        return True


def camera_trigger(choice, sim=False, driver=DRIVER_TRIGGER):
    """True if every image must belong to an edge of the trigger, and a word on why."""
    if choice in ('true', 'false'):
        return choice == 'true', 'set by camera_trigger'
    if choice != 'auto':
        raise ValueError(f'camera_trigger is {choice}, not auto, true or false')
    if sim:
        return True, 'simulated cameras'
    try:
        with open(driver, encoding='ascii') as f:
            return f.read().strip() in ('Y', '1'), 'the camera driver says so'
    except OSError:
        return True, 'the camera driver rk_isx031 is not loaded'


def camera_parameters(camera, calibration='', raw_every=1, sim=False, trigger=True):
    p = {
        'source': 'sim' if sim else 'v4l2',
        # Links by the udev rule in software/linux. C0 is rk_cam0.
        'device': f'/dev/rk_cam{int(camera["id"].lstrip("C"))}',
        'pixel_format': camera['encoding'],
        'width': camera['width'],
        'height': camera['height'],
        'rate': float(camera['rate_hz']),
        'frame_id': camera['frame_id'],
        'raw_every': raw_every,
        'require_trigger': trigger,
    }
    path = calibration_file(camera['name'], calibration)
    if path:
        p['calibration_file'] = path
    return p


def radar_driver_parameters(radars, conf):
    """Parameters of umrr_ros2_driver. Sensor N of the driver publishes on can_targets_N, so the numbers have no gaps."""
    p = {'master_inst_serial_type': 'can_based', 'master_data_serial_type': 'can_based', 'adapters': {}, 'sensors': {}}
    for i, r in enumerate(radars):
        p['adapters'][f'adapter_{i}'] = {
            'hw_type': 'can', 'hw_dev_id': 10 + i, 'hw_iface_name': r['can_interface'], 'baudrate': conf['baudrate']}
        p['sensors'][f'sensor_{i}'] = {
            'link_type': 'can', 'pub_type': 'target', 'dev_id': 10 + i, 'id': 100 + i, 'inst_type': 'can_based', 'data_type': 'can_based',
            'frame_id': r['frame_id'], 'history_size': conf['history_size'], **conf['models'][r['model']]}
    return p


def radar_guard_parameters(radars, conf, sim=False):
    return {
        'names': [r['name'] for r in radars],
        'driver_topics': [f'smart_radar/can_targets_{i}' for i in range(len(radars))],
        'frame_ids': [r['frame_id'] for r in radars],
        'can_interfaces': [r['can_interface'] for r in radars],
        'check_can': not sim,
        **conf['guard']}


def health_parameters(conf, kit):
    rows = [{**t, 'name': n} for t in conf['topics'] for n in expand([t['name']], kit)]
    return {
        'topics': [t['name'] for t in rows],
        'types': [t['type'] for t in rows],
        'rates': [float(t['rate']) for t in rows],
        'max_ages': [float(t['max_age']) for t in rows],
        'required': [bool(t.get('required', True)) for t in rows]}


def recording_topics(conf, profile, kit):
    if profile not in conf['profiles']:
        raise ValueError(f'no recording profile {profile}, there are {sorted(conf["profiles"])}')
    return expand(conf['always'] + conf['profiles'][profile]['topics'], kit)


def height(urdf, link):
    """Height of a link above base_link, which lies on the ground. Works as long as only the last joints are tilted."""
    joints = {j.find('child').get('link'): j for j in ElementTree.fromstring(urdf).iter('joint')}
    z, turned = 0.0, False
    while link in joints:
        o = joints[link].find('origin')
        xyz, rpy = ([float(v) for v in (o.get(k) or '0 0 0').split()] for k in ('xyz', 'rpy'))
        if (abs(rpy[0]) > 1e-6 or abs(rpy[1]) > 1e-6) and turned:
            raise ValueError(f'{link} hangs on a tilted link')
        turned = turned or any(abs(v) > 1e-9 for v in xyz)
        z += xyz[2]
        link = joints[link].find('parent').get('link')
    return z


def half_intrinsics(camera, calibration=''):
    """fx, fy, cx, cy of the half size image, and if they come from a calibration."""
    path = calibration_file(camera['name'], calibration)
    if path:
        k = load(path)['camera_matrix']['data']
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    else:
        i = camera['intrinsics']
        fx, fy, cx, cy = i['fx'], i['fy'], i['cx'], i['cy']
    return (fx / 2, fy / 2, (cx + 0.5) / 2 - 0.5, (cy + 0.5) / 2 - 0.5), bool(path)
