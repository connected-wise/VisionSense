# SPDX-License-Identifier: Apache-2.0
"""Heat rules on the ROS side: shows the drive and U11 in /diagnostics, and gives the lidar a rest when RK-NAV below it gets too hot.

The limits stand in mechanical/pod/cooling.md, the logic in rk1_heat.py. The power of the module belongs to rk1-powerd, the recording
to the recorder. Never tried with a real lidar.
"""
import configparser
import json
import math
import os
import tempfile
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rk1_msgs.msg import NavHealth
from rk1_msgs.srv import SetOutput

from . import kit, rk1_heat

OK, WARN, ERROR = DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR


class LidarControl:
    """Brings the lidar to normal, standby or off, and asks if it is there. Calls: get_config(done), set_config(text, done), power(on, done).
    done gets the text or True, or None if there was no answer."""
    AGAIN = 10.0        # s after a change or a failure. The driver starts anew after a change
    LOOK = 60.0         # s between two looks in standby. A lidar that had no power comes back in its normal mode

    def __init__(self, rule, get_config, set_config, power):
        self.rule, self.get_config, self.set_config, self.power = rule, get_config, set_config, power
        self.mode, self.off, self.busy, self.next, self.now, self.failures = None, False, False, 0.0, 0.0, 0

    def step(self, now, temperature):
        before, self.now = self.rule.wanted, now
        wanted = self.rule.step(temperature)
        if wanted != before:
            self.next = now
        if self.busy or now < self.next:
            return
        if wanted == 'off' or self.off:
            if (wanted == 'off') != self.off:
                self.busy = True
                self.power(wanted != 'off', lambda r: self.switched(wanted == 'off', r))
        elif self.mode != wanted.upper() or wanted == 'standby':
            self.busy = True
            self.get_config(lambda r: self.compare(wanted.upper(), r))

    def switched(self, off, answer):
        if answer:
            self.off, self.mode = off, None
        self.done(answer, self.AGAIN)

    def compare(self, wanted, text):
        """Changes one value of the configuration that the lidar has. A file with this value alone would reset all others."""
        try:
            conf = json.loads(text or '')
            self.mode = conf['operating_mode'].upper()
        except (ValueError, KeyError, TypeError, AttributeError):
            self.mode = None
            return self.done(None, self.AGAIN)
        if self.mode == wanted:
            return self.done(True, self.LOOK)
        conf['operating_mode'] = wanted
        # The next look says if it has worked.
        return self.set_config(json.dumps(conf), lambda r: self.done(r, self.AGAIN))

    def done(self, answer, pause):
        self.busy, self.next = False, self.now + pause
        self.failures = 0 if answer else self.failures + 1

    def state(self):
        """Level and text for /diagnostics."""
        wanted = self.rule.wanted
        if self.off:
            return ERROR, 'switched off, RK-NAV below it is too hot'
        if wanted == 'off':
            return ERROR, 'RK-NAV below it is too hot, the lidar has to go off' + (', no success yet' if self.failures else '')
        if wanted == 'standby':
            there = self.mode == 'STANDBY'
            return ERROR, 'RK-NAV below it is too hot, the lidar ' + ('is in standby' if there else 'does not go to standby' if self.failures else
                                                                     'goes to standby')
        if self.mode == 'STANDBY':
            return ERROR, 'in standby, goes back to normal'
        return OK, 'normal' if self.mode else 'normal, the driver has not said its mode'


class HeatGuard(Node):
    def __init__(self, **kw):
        super().__init__('heat_guard', **kw)
        self.folder = self.declare_parameter('host_folder', '/run/rk1').value
        config = self.declare_parameter('config', rk1_heat.CONFIG).value
        driver = self.declare_parameter('lidar_driver', '').value          # empty: no lidar to take care of
        output = self.declare_parameter('lidar_output', 'LIDAR_A').value
        self.patience = self.declare_parameter('answer_timeout', 20.0).value
        self.config_error = ''
        try:
            s = rk1_heat.settings(config)
        except (ValueError, configparser.Error) as e:
            self.config_error = f'{config}: {e}. The built-in limits count'
            self.get_logger().error(self.config_error)
            s = rk1_heat.settings(section={})
        self.temperature, self.heard, self.waiting, self.lidar = None, 0.0, None, None
        if driver:
            self.output = output
            self.switch = self.create_client(SetOutput, f'{kit.NS}/power/set_output')
            try:
                from ouster_sensor_msgs.srv import GetConfig, SetConfig
                self.get, self.set = self.create_client(GetConfig, f'{driver}/get_config'), self.create_client(SetConfig, f'{driver}/set_config')
            except ImportError:
                self.get = self.set = None
                self.get_logger().warning('ouster_sensor_msgs is not installed: no standby, the lidar can only be switched off')
            self.lidar = LidarControl(rk1_heat.Lidar(s), self.read_mode, self.write_mode, self.set_power)
        self.create_subscription(NavHealth, f'{kit.NS}/nav/health', self.on_health, 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(1.0, self.step)

    def on_health(self, m):
        self.temperature, self.heard = None if math.isnan(m.board_temperature) else m.board_temperature, time.monotonic()

    def call(self, client, request, take, done):
        """One question at a time. done gets None without an answer."""
        if client is None or not client.service_is_ready():
            return done(None)

        def answer(f):
            self.waiting = None
            done(f.result() and take(f.result()) or None)
        future = client.call_async(request)
        self.waiting = (time.monotonic() + self.patience, client, future, done)
        return future.add_done_callback(answer)

    def give_up(self):
        if self.waiting and time.monotonic() > self.waiting[0]:
            _, client, future, done = self.waiting
            self.waiting = None
            client.remove_pending_request(future)
            done(None)

    def read_mode(self, done):
        self.call(self.get, self.get and self.get.srv_type.Request(), lambda r: r.config, done)

    def write_mode(self, text, done):
        """The driver takes the name of a file and reads it before it answers."""
        handle, path = tempfile.mkstemp(prefix='rk1_lidar_', suffix='.json')
        with os.fdopen(handle, 'w') as f:
            f.write(text)

        def end(answer):
            os.unlink(path)
            done(answer)
        self.get_logger().warning(f'the lidar goes to {json.loads(text)["operating_mode"]}')
        self.call(self.set, self.set.srv_type.Request(config_file=path), lambda r: r.config, end)

    def set_power(self, on, done):
        self.get_logger().warning(f'{self.output} goes {"on" if on else "off"}')
        self.call(self.switch, SetOutput.Request(channel=self.output, action=SetOutput.Request.ON if on else SetOutput.Request.OFF),
                  lambda r: r.success, done)

    def step(self):
        now, out = time.monotonic(), []
        temperature = self.temperature if now - self.heard < 5.0 else None
        if self.lidar:
            self.give_up()
            before = self.lidar.rule.wanted
            self.lidar.step(now, temperature)
            if self.lidar.rule.wanted != before:
                self.get_logger().warning(f'RK-NAV has {temperature:.0f} degC: lidar {self.lidar.rule.wanted}')
            level, text = self.lidar.state()
            if temperature is None and level == OK:
                level, text = WARN, 'temperature of RK-NAV unknown, the lidar has no heat rule'
            out.append(DiagnosticStatus(name='heat: lidar', hardware_id='RK-NAV', level=level, message=text, values=[
                KeyValue(key='temperature of RK-NAV', value='unknown' if temperature is None else f'{temperature:.1f} degC'),
                KeyValue(key='mode', value=str(self.lidar.mode))]))
        out.append(self.module())
        self.diagnostics.publish(DiagnosticArray(header=self.header(), status=out))

    def header(self):
        m = DiagnosticArray().header
        m.stamp = self.get_clock().now().to_msg()
        return m

    def module(self):
        """What rk1-powerd knows and does."""
        s, r = DiagnosticStatus(name='heat: module and drive', hardware_id='RK-CAR', level=OK), None
        if not os.path.isdir(self.folder):
            s.message = 'no host services on this computer'
        elif r := rk1_heat.Report.read(os.path.join(self.folder, 'heat')):
            s.message = rk1_heat.summary(r)
            if r['recording'] == 'stop' or r['problem']:
                s.level = ERROR
            elif r['recording'] != 'full' or r['limited_by'] or r['drive'] is None:
                s.level = WARN
            s.values = [KeyValue(key=k, value=str(r[k])) for k in ('drive', 'u11', 'power', 'limit', 'recording')]
        else:
            s.level, s.message = ERROR, 'rk1-powerd does not report, nobody watches U11 and the drive'
        if self.config_error:
            s.level, s.message = ERROR, f'{self.config_error}. {s.message}'
        return s


def main():
    rclpy.init()
    try:
        rclpy.spin(HeatGuard())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()
    return 0
