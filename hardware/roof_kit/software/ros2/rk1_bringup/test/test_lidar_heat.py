# SPDX-License-Identifier: Apache-2.0
"""LidarControl without ROS: the lidar driver and RK-PWR are functions here."""
import json

from rk1_bringup import rk1_heat
from rk1_bringup.heat_guard import ERROR, OK, LidarControl


class Lidar:
    """A lidar with its driver and its supply. Changes count when the driver has started again, here at once."""

    def __init__(self):
        self.conf = {'operating_mode': 'NORMAL', 'udp_port_lidar': 7502}
        self.on, self.answers, self.takes, self.log = True, True, True, []
        self.temperature, self.t = 70.0, 1000.0
        self.control = LidarControl(rk1_heat.Lidar(rk1_heat.settings(section={})), self.get, self.set, self.power)

    def get(self, done):
        self.log.append('get')
        done(json.dumps(self.conf) if self.on and self.answers else None)

    def set(self, text, done):
        self.log.append('set')
        if self.takes:
            self.conf = json.loads(text)
        done(text)

    def power(self, on, done):
        self.log.append('on' if on else 'off')
        if on:
            self.conf['operating_mode'] = 'NORMAL'      # nothing was stored in the lidar
        self.on = on
        done(True)

    def run(self, seconds, temperature=None):
        self.temperature = temperature or self.temperature
        self.log.clear()
        for _ in range(seconds):
            self.t += 1
            self.control.step(self.t, self.temperature)
        return self.control.state()


def test_standby_and_back():
    x = Lidar()
    assert x.run(100)[0] == OK
    assert x.log == ['get']                             # a lidar in its normal mode is asked once
    assert x.run(1, 82.0)[0] == OK                      # "above 82"
    level, text = x.run(30, 82.1)
    assert (level, x.conf) == (ERROR, {'operating_mode': 'STANDBY', 'udp_port_lidar': 7502})
    assert 'is in standby' in text
    assert x.log.count('set') == 1
    x.run(100, 80.0)                                    # stays, until it is 3 K below
    assert x.conf['operating_mode'] == 'STANDBY'
    assert x.run(20, 78.9)[0] == OK
    assert x.conf['operating_mode'] == 'NORMAL'


def test_off_and_on():
    x = Lidar()
    x.run(20, 84.0)
    level, text = x.run(20, 85.1)
    assert (x.on, level) == (False, ERROR)
    assert 'switched off' in text
    assert x.log == ['off']
    x.run(100, 80.0)
    assert not x.on
    assert x.run(30, 78.0)[0] == OK
    assert (x.on, x.conf['operating_mode']) == (True, 'NORMAL')


def test_lidar_that_lost_its_standby():
    """Somebody switched the lidar off and on, or the driver started again."""
    x = Lidar()
    x.run(20, 83.0)
    x.conf['operating_mode'] = 'NORMAL'
    x.run(90)
    assert x.conf['operating_mode'] == 'STANDBY'


def test_driver_that_does_not_help():
    x = Lidar()
    x.answers = False
    level, text = x.run(30, 83.0)
    assert level == ERROR and 'does not go to standby' in text
    assert x.log.count('get') == 3                      # every 10 s
    x.answers, x.takes = True, False
    assert 'is in standby' not in x.run(60)[1]
    x.run(2, 86.0)                                      # the supply works without the driver
    assert not x.on


def test_guard_finds_a_lidar_in_standby():
    """The guard started again after the lidar has cooled down."""
    x = Lidar()
    x.conf['operating_mode'] = 'STANDBY'
    x.run(20)
    assert x.conf['operating_mode'] == 'NORMAL'


def test_no_temperature():
    x = Lidar()
    x.run(20, 83.0)
    for _ in range(100):
        x.t += 1
        x.control.step(x.t, None)
    assert x.conf['operating_mode'] == 'STANDBY'
