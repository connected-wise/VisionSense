# SPDX-License-Identifier: Apache-2.0
"""Heat rules of the pod that no board has: converter U11 of RK-CAR, the drive and the lidar.

Source of every rule: mechanical/pod/cooling.md, "What the firmware has to do". That page is calculated, nothing was measured.
Values that no document gives stand in PROPOSED. All of them can be changed in the section [heat] of /etc/rk1/host.conf.

Only logic, no files and no clock except in Report. rk1-powerd uses Power, the ROS node heat_guard uses Lidar, the recorder reads the Report.
"""
import collections
import configparser
import json
import math
import os
import time

CONFIG = '/etc/rk1/host.conf'
REPORT = '/run/rk1/heat'

# Highest power mode if host.conf has none. The T5000 stays at 100 W until the four tests in docs/system-design.md, section 13, have passed. 70 W is the T4000 in the system design.
NORMAL_WATT = {'normal_watt_t4000': 70.0, 'normal_watt_t5000': 100.0}

RULES = {
    'pad_p14': 'yes',           # pad P14 sits between U11 and the lid
    'u11_per_drive': 0.95,      # U11 = 0.95 x drive + 0.387 x module power - 3, with P14, largest error 1.5 K against the model
    'u11_per_watt': 0.387,
    'u11_offset': -3.0,
    'u11_high': 118.0,          # above this the module gets less power, in steps, until U11 is below u11_good
    'u11_good': 115.0,
    'u11_step': 5.0,
    'drive_high': 79.0,         # half the recording rate, then drive_step less for the module
    'drive_step': 10.0,
    'drive_stop': 82.0,         # no recording
    'watt_without_p14': 90.0,   # T5000 without P14: for a bench test only, up to 45 degC
    'lidar_standby': 82.0,      # temperature of RK-NAV below the lidar
    'lidar_off': 85.0,
}
PROPOSED = {
    'step_down_seconds': 30.0,  # between two steps down and two steps up, the times of limits.c in RK-PWR
    'step_up_seconds': 60.0,
    'drive_wait': 300.0,        # time for half the recording rate to cool the drive before the module gets less power
    'lowest_watt': 30.0,        # no rule goes below this, the smallest limit in cooling.md
    'margin': 3.0,              # K below a limit before its measure is taken back
}


def read_config(path=CONFIG):
    """host.conf as a ConfigParser, and a list with the reason if it cannot be read. It is empty then, so that all built-in values count."""
    c = configparser.ConfigParser(interpolation=None)
    try:
        with open(path, encoding='utf-8') as f:
            c.read_file(f)
        return c, []
    except (OSError, UnicodeDecodeError, configparser.Error) as e:
        why = e.strerror if isinstance(e, OSError) else 'no text file' if isinstance(e, UnicodeDecodeError) else ' '.join(str(e).split())
        return configparser.ConfigParser(interpolation=None), [f'{path}: {why}']


def number(section, name, default, mistakes, positive=True):
    """A value of a section. One that is no number is written into mistakes, and the default counts."""
    text = section.get(name)
    if text is None:
        return default
    try:
        value = float(text)
    except ValueError:
        value = math.nan
    if not math.isfinite(value) or (positive and value <= 0):
        mistakes.append(f'{name} = {text} is no usable number')
        return default
    return value


def settings(path=CONFIG, section=None):
    """Values of [heat] over the ones above. The rules must run in any case. So a mistake never ends the program: the built-in value counts,
    and the mistake goes into the list "mistakes", which the Report shows."""
    built_in, mistakes = {**RULES, **PROPOSED}, []
    if section is None:
        c, mistakes = read_config(path)
        section = c['heat'] if c.has_section('heat') else {}
    out = {name: number(section, name, value, mistakes, name != 'u11_offset') for name, value in built_in.items() if name != 'pad_p14'}
    mistakes += [f'[heat] has no setting {name}' for name in section if name not in built_in]
    for low, high in (('u11_good', 'u11_high'), ('drive_high', 'drive_stop'), ('lidar_standby', 'lidar_off')):
        if out[low] >= out[high]:
            mistakes.append(f'{low} = {out[low]:g} is not below {high} = {out[high]:g}')
            out[low], out[high] = built_in[low], built_in[high]
    pad = section.get('pad_p14', built_in['pad_p14'])
    if pad not in ('yes', 'no'):
        mistakes.append(f'pad_p14 = {pad} must be yes or no')
        pad = built_in['pad_p14']
    return {**out, 'pad_p14': pad == 'yes', 'mistakes': mistakes}


def normal_watt(power, t5000, mistakes=None):
    """From the section [power]. An unknown module counts as a T4000, the smaller one."""
    name = 'normal_watt_t5000' if t5000 else 'normal_watt_t4000'
    return number(power, name, NORMAL_WATT[name], [] if mistakes is None else mistakes)


def u11(s, drive, watt):
    """Estimate in degC. The drive sees the air of the box and the state of the fans, so they are in it. None: unknown."""
    if drive is None or watt is None or not s['pad_p14']:
        return None
    return s['u11_per_drive'] * drive + s['u11_per_watt'] * watt + s['u11_offset']


class Cap:
    """A power limit that goes down and up in steps. None: no limit."""

    def __init__(self, s):
        self.s, self.watt, self.next = s, None, 0.0

    def down(self, now, ceiling, power, step, lowest):
        if now < self.next:
            return
        # From what the module really uses, else the first steps would change nothing.
        start = min(x for x in (ceiling, power, self.watt) if x is not None)
        self.watt = min(ceiling, max(lowest, start - step))
        self.next = now + self.s['step_down_seconds']

    def up(self, now, ceiling, step):
        if self.watt is None or now < self.next:
            return
        self.watt += step
        self.next = now + self.s['step_up_seconds']
        if self.watt >= ceiling:
            self.watt = None

    def wait(self, now):
        """The step up counts from the moment when it was still too warm."""
        self.next = max(self.next, now + self.s['step_up_seconds']) if self.watt is not None else self.next


class Power:
    """Limit for the module and rule for the recording, from the drive temperature and the module power."""

    def __init__(self, s, t5000):
        self.s, self.t5000 = s, t5000
        self.of_u11, self.of_drive = Cap(s), Cap(s)
        self.hot, self.drive_since, self.drive_done = False, None, False
        self.estimate = self.drive = None
        self.recording = 'full'
        self.readings = collections.deque()     # (time, watt) of the last step_down_seconds
        self.mistakes = list(s['mistakes'])     # in host.conf, for the Report

    def problem(self):
        if self.t5000 and not self.s['pad_p14']:
            return 'T5000 without pad P14 on U11: only for a bench test up to 45 degC'
        return ''

    def ceiling(self, watt):
        return min(watt, self.s['watt_without_p14']) if self.problem() else watt

    def step(self, now, drive, power, watt, weakest=0.0):
        """watt: the limit without heat, weakest: the smallest power mode. Gives the limit with the heat rules.
        Without a reading of the drive the last measures stay as they are. Without one of the power the limit stands in for it, that is never
        too small."""
        s, watt = self.s, self.ceiling(watt)
        lowest = max(weakest, s['lowest_watt'])
        self.drive, self.estimate = drive, u11(s, drive, self.limit(watt) if power is None else power)
        # A step goes down from the highest power of the last seconds. The module rests for moments, and one low reading would make the step huge.
        if power is not None:
            self.readings.append((now, power))
        while self.readings and now - self.readings[0][0] > s['step_down_seconds']:
            self.readings.popleft()
        power = max((w for _, w in self.readings), default=None)
        if self.estimate is not None:
            self.hot = self.estimate > s['u11_high'] or (self.hot and self.estimate >= s['u11_good'])
            if self.hot:
                self.of_u11.down(now, watt, power, s['u11_step'], lowest)
            elif self.estimate + s['u11_step'] * s['u11_per_watt'] < s['u11_good']:
                self.of_u11.up(now, watt, s['u11_step'])
        if drive is not None:
            self.recording = 'stop' if drive > s['drive_stop'] else 'half' if drive > s['drive_high'] else 'full'
            if drive > s['drive_high']:
                self.drive_since = now if self.drive_since is None else self.drive_since
                if not self.drive_done and now - self.drive_since >= s['drive_wait']:
                    self.drive_done = True      # once, as in the table
                    self.of_drive.down(now, watt, power, s['drive_step'], lowest)
                self.of_drive.wait(now)
            elif drive < s['drive_high'] - s['margin']:
                self.drive_since, self.drive_done = None, False
                self.of_drive.up(now, watt, s['u11_step'])
            else:
                self.of_drive.wait(now)
        return self.limit(watt)

    def limit(self, watt):
        return min(x for x in (watt, self.of_u11.watt, self.of_drive.watt) if x is not None)


class Lidar:
    """What the lidar may do: normal, standby or off. The TMP102 of RK-NAV sits below it."""

    def __init__(self, s):
        self.s, self.wanted = s, 'normal'

    def step(self, temperature):
        """Without a reading it stays as it is."""
        s = self.s
        if temperature is None:
            return self.wanted
        if temperature > s['lidar_off']:
            self.wanted = 'off'
        elif temperature > s['lidar_standby'] and self.wanted == 'normal':
            self.wanted = 'standby'
        elif temperature < s['lidar_standby'] - s['margin']:
            self.wanted = 'normal'
        return self.wanted


class Report:
    """The file that carries the state of Power to the other programs of the module. OLD: rk1-powerd writes every second."""
    OLD = 10.0

    @staticmethod
    def write(rule, limit, power, path=REPORT):
        text = json.dumps({'time': time.monotonic(), 'drive': rule.drive, 'u11': None if rule.estimate is None else round(rule.estimate, 1),
                           'power': power, 'limit': limit, 'recording': rule.recording, 'problem': rule.problem(),
                           'mistakes': rule.mistakes, 'pad_p14': rule.s['pad_p14'],
                           'limited_by': [n for n, c in (('U11', rule.of_u11), ('drive', rule.of_drive)) if c.watt is not None]})
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(f'{path}.new', 'w', encoding='ascii') as f:
            f.write(text + '\n')
        os.replace(f'{path}.new', path)

    @classmethod
    def read(cls, path=REPORT):
        """None if there is none or if it is old. The clock counts from the start of the system, for all programs."""
        try:
            with open(path, encoding='ascii') as f:
                r = {'mistakes': [], 'pad_p14': True, **json.load(f)}      # an older rk1-powerd does not write these two
            return r if 0 <= time.monotonic() - r['time'] < cls.OLD else None
        except (OSError, ValueError, KeyError, TypeError):
            return None


def summary(r):
    """One line for people."""
    def number(v, unit):
        return 'unknown' if v is None else f'{v:.0f} {unit}'
    estimate = f'about {r["u11"]:.0f} degC (estimate{" with the limit" if r["power"] is None else ""})' if r['u11'] is not None else \
        'unknown' + ('' if r['pad_p14'] else ' without pad P14')
    text = f'drive {number(r["drive"], "degC")}, U11 {estimate}, module {number(r["power"], "W")} of {r["limit"]:.0f} W'
    if r['limited_by']:
        text += ', limited because of ' + ' and '.join(r['limited_by'])
    if r['recording'] != 'full':
        text += ', recording ' + {'half': 'at half the rate', 'stop': 'stopped'}[r['recording']]
    return ', '.join(filter(None, (text, r['problem'], mistake_text(r['mistakes']))))


def mistake_text(mistakes):
    """For people, empty if there is no mistake."""
    return f'mistake in host.conf: {"; ".join(mistakes)}. The built-in values count' if mistakes else ''
