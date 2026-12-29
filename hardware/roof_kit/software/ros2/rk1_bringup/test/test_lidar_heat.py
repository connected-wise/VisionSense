# SPDX-License-Identifier: Apache-2.0
"""LidarControl without ROS: the lidar driver and RK-PWR are functions here."""
import json

from rk1_bringup import rk1_heat
from rk1_bringup.heat_guard import ERROR, OK, WARN, LidarControl


class Lidar:
    """A lidar with its driver and its supply. Changes count when the driver has started again, here at once."""

    def __init__(self):
        self.conf = {'operating_mode': 'NORMAL', 'udp_port_lidar': 7502}
        self.on, self.answers, self.takes, self.log = True, True, True, []
        self.supply = None                              # what RK-PWR says about the output, None: like self.on
        self.temperature, self.t = 70.0, 1000.0
        self.start()

    def start(self):
        """A new guard, also after the old one has died."""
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
            self.control.step(self.t, self.temperature, self.supply or ('ON' if self.on else 'OFF'))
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
        x.control.step(x.t, None, 'ON')
    assert x.conf['operating_mode'] == 'STANDBY'


def test_guard_dies_while_the_lidar_is_off():
    """The new guard finds the output off and RK-NAV still warm: that was the old guard, so the lidar comes back when it is cool."""
    x = Lidar()
    x.run(20, 86.0)
    assert not x.on
    for temperature in (84.0, 80.0):
        x.start()
        level, text = x.run(30, temperature)
        assert (x.on, level) == (False, ERROR) and 'switched off' in text
    assert x.run(30, 78.0) == (OK, 'normal') and x.on


def test_guard_dies_and_all_is_cool():
    """Nobody can say who has switched the lidar off, so it stays off. The guard must not call that normal."""
    x = Lidar()
    x.run(20, 86.0)
    x.start()
    level, text = x.run(100, 60.0)
    assert (x.on, level, x.log) == (False, WARN, [])
    assert 'LIDAR_A is OFF' in text and 'set_output' in text
    x.on = True                                         # a person switches it on
    assert x.run(12) == (OK, 'normal')


def test_output_that_is_not_on():
    x = Lidar()
    x.run(5)
    for status in ('OFF', 'TRIPPED', 'RETRY', 'LOCKED_OFF', 'NOT_FITTED'):
        x.supply = status
        level, text = x.run(100)
        assert level == WARN and f'LIDAR_A is {status}' in text, text
        assert 'get' not in x.log                       # no supply, so there is nobody to ask
    x.supply = None
    assert x.run(12) == (OK, 'normal')
    assert x.log == ['get']                             # it can have another mode now


def test_somebody_switches_the_hot_lidar_on():
    x = Lidar()
    x.run(20, 86.0)
    x.on = True
    x.run(12, 83.0)
    assert not x.on and x.log == ['off']


def test_one_wrong_reading():
    """Off and at once on again. What RK-PWR says about the output comes later than the switch."""
    x = Lidar()
    x.run(20, 70.0)
    x.supply = 'ON'                                     # old news
    x.run(1, 86.0)
    assert not x.on
    x.run(1, 70.0)
    x.supply = None
    assert x.run(12) == (OK, 'normal') and x.on


def test_switch_without_an_answer():
    """The lidar goes off, but the answer is lost. It must come back all the same."""
    x = Lidar()
    x.run(20)
    power = x.control.power
    x.control.power = lambda on, done: power(on, lambda _: done(None))
    x.run(3, 86.0)
    assert not x.on
    x.run(30, 84.0)
    assert x.control.state() == (ERROR, 'switched off, RK-NAV below it is too hot')
    x.run(40, 70.0)
    assert x.on and x.control.state() == (OK, 'normal')


def test_driver_that_is_silent():
    """The rule cannot work without the driver. That is no good state, also while all is cool."""
    x = Lidar()
    x.answers = False
    level, text = x.run(30, 60.0)
    assert level == WARN and 'does not say its mode' in text
    x.answers = True
    assert x.run(12) == (OK, 'normal')


def test_no_word_from_the_power_board():
    x = Lidar()
    for _ in range(100):
        x.t += 1
        x.control.step(x.t, 60.0, None)
    assert x.control.state() == (WARN, 'normal, but RK-PWR does not say if LIDAR_A is on')
