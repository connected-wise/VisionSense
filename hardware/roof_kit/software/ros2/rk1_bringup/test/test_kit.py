# SPDX-License-Identifier: Apache-2.0
import importlib.util
import math

import pytest
import yaml
from ament_index_python.packages import PackageNotFoundError
from launch import LaunchContext

from rk1_bringup import kit, recorder


def test_choose():
    s = kit.sensors()
    assert len(kit.choose(s['cameras'], 'all')) == 6
    assert kit.choose(s['cameras'], 'none') == []
    assert [c['id'] for c in kit.choose(s['cameras'], 'rear_wide, front_wide')] == ['C0', 'C4']
    with pytest.raises(ValueError):
        kit.choose(s['cameras'], 'roof')


def test_camera_parameters(tmp_path):
    c = kit.sensors()['cameras'][4]
    p = kit.camera_parameters(c, str(tmp_path))
    assert (p['device'], p['width'], p['height'], p['pixel_format'], p['frame_id']) == (
        '/dev/rk_cam4', 1920, 1536, 'uyvy', 'camera_rear_wide_optical')
    assert 'calibration_file' not in p
    k = [900.0, 0, 950.5, 0, 901.0, 760.5, 0, 0, 1]
    (tmp_path / 'rear_wide.yaml').write_text(yaml.safe_dump({'camera_matrix': {'data': k}}))
    assert kit.camera_parameters(c, str(tmp_path))['calibration_file'] == str(tmp_path / 'rear_wide.yaml')
    assert kit.half_intrinsics(c, str(tmp_path)) == ((450.0, 450.5, 475.0, 380.0), True)
    assert kit.half_intrinsics(c)[0] == pytest.approx((466.15, 466.15, 479.5, 383.5))


def test_camera_trigger(tmp_path):
    file = tmp_path / 'external_trigger'
    assert kit.camera_trigger('auto', driver=str(file))[0]              # no driver: no image is better than a wrong time
    for text, want in (('N\n', False), ('Y\n', True)):
        file.write_text(text)
        assert kit.camera_trigger('auto', driver=str(file))[0] is want
        assert kit.camera_trigger('auto', sim=True, driver=str(file))[0]
        assert kit.camera_trigger('true', driver=str(file))[0]
        assert not kit.camera_trigger('false', driver=str(file))[0]
    with pytest.raises(ValueError):
        kit.camera_trigger('yes')
    c = kit.sensors()['cameras'][0]
    assert kit.camera_parameters(c)['require_trigger'] is True
    assert kit.camera_parameters(c, trigger=False)['require_trigger'] is False


@pytest.mark.parametrize('name, installed, count', [('radars', True, 2), ('radars', False, 1), ('lidar', True, 2), ('lidar', False, 0)])
def test_missing_driver_of_a_maker(monkeypatch, name, installed, count):
    """Without the package only its own node is left out. A Node action for it would end the whole launch."""
    def prefix(package):
        if not installed:
            raise PackageNotFoundError(package)
        return '/'
    monkeypatch.setattr(kit, 'get_package_prefix', prefix)
    spec = importlib.util.spec_from_file_location(name, kit.share('launch', f'{name}.launch.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(sim='false', radars='all', hostname='', sim_columns='512')
    assert len(module.setup(context)) == count


def test_radar_parameters():
    s, conf = kit.sensors(), kit.config('radar.yaml')
    p = kit.radar_driver_parameters(s['radars'], conf)
    assert p['sensors']['sensor_0']['model'] == 'umrra4_can_v2_0_0'
    assert {p['sensors'][f'sensor_{i}']['model'] for i in range(1, 5)} == {'umrr9f_can_v4_0_0'}
    assert [p['adapters'][f'adapter_{i}']['hw_iface_name'] for i in range(5)] == [f'radar{i}' for i in range(5)]
    for i in range(5):        # every sensor has its own adapter
        assert p['sensors'][f'sensor_{i}']['dev_id'] == p['adapters'][f'adapter_{i}']['hw_dev_id']
    # The topics of the driver are the ones in sensors.yaml.
    assert kit.radar_guard_parameters(s['radars'], conf)['driver_topics'] == [r['driver_topic'] for r in s['radars']]
    # With some radars only the numbers start at 0 again.
    some = kit.choose(s['radars'], 'rear_left,rear_right')
    g = kit.radar_guard_parameters(some, conf)
    assert g['driver_topics'] == ['smart_radar/can_targets_0', 'smart_radar/can_targets_1']
    assert g['can_interfaces'] == ['radar3', 'radar4']


def test_names_are_those_of_sensors_yaml():
    s = kit.sensors()
    h = kit.health_parameters(kit.config('health.yaml'), s)
    assert len(h['topics']) == len(set(h['topics'])) == len(h['types']) == 6 + 1 + 5 + 7
    for part in ('imu', 'fix', 'velocity'):
        assert s['navigation'][part]['topic'] in h['topics']
    for r in s['radars']:
        assert r['topic'] in h['topics']
    conf = kit.config('recording.yaml')
    raw = kit.recording_topics(conf, 'raw', s)
    assert [c['topics']['image'] for c in s['cameras']] == [t for t in raw if t.endswith('image_raw')]
    assert not [t for t in kit.recording_topics(conf, 'sensors', s) if 'image' in t]
    for t in raw:
        assert '{' not in t
    with pytest.raises(ValueError):
        kit.recording_topics(conf, 'none', s)


def test_two_recordings_in_one_second(tmp_path):
    paths = [recorder.new_folder(str(tmp_path), 'rk1_20270101T000000Z_front') for _ in range(3)]
    assert len(set(paths)) == 3 and paths == sorted(paths)


def test_height():
    with open(kit.share('rk1.urdf')) as f:
        urdf = f.read()
    assert math.isclose(kit.height(urdf, 'camera_front_wide_optical'), 1.885, abs_tol=1e-6)
    assert math.isclose(kit.height(urdf, 'lidar_top_link'), 2.024, abs_tol=1e-6)
