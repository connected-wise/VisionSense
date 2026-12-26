# SPDX-License-Identifier: Apache-2.0
"""Heat rules of the pod that no board has: converter U11 of RK-CAR, the drive and the lidar.

Source of every rule: mechanical/pod/cooling.md, "What the firmware has to do". That page is calculated, nothing was measured.
Values that no document gives stand in PROPOSED. All of them can be changed in the section [heat] of /etc/rk1/host.conf.

Only logic, no files and no clock except in Report. rk1-powerd uses Power, the ROS node heat_guard uses Lidar, the recorder reads the Report.
"""
import configparser
import json
import os
import time

CONFIG = '/etc/rk1/host.conf'
REPORT = '/run/rk1/heat'

# Highest power mode if host.conf has none. The T5000 stays at 100 W until U11 is measured. 70 W is the T4000 in the system design.
NORMAL_WATT = {'normal_watt_t4000': 70.0, 'normal_watt_t5000': 100.0}

RULES = {
    'pad_p14': 'yes',           # pad P14 sits between U11 and the lid
    'u11_per_drive': 0.95,      # U11 = 0.95 x drive + 0.387 x module power - 3, with P14, largest error 1.5 K against the model
    'u11_per_watt': 0.387,
    'u11_offset': -3.0,
    'u11_high': 119.0,          # above this the module gets less power, in steps, until U11 is below u11_good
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


def settings(path=CONFIG, section=None):
    """Values of [heat] over the ones above. A name that nobody knows is a mistake and must not pass."""
    if section is None:
        c = configparser.ConfigParser(interpolation=None)
        c.read(path)
        section = c['heat'] if c.has_section('heat') else {}
    out = {**RULES, **PROPOSED}
    for name, value in dict(section).items():
        if name not in out:
            raise ValueError(f'[heat] has no setting {name}')
        out[name] = value if name == 'pad_p14' else float(value)
    if out['pad_p14'] not in ('yes', 'no'):
        raise ValueError('[heat] pad_p14 must be yes or no')
    out['pad_p14'] = out['pad_p14'] == 'yes'
    return out


def normal_watt(power, t5000):
    """From the section [power]. An unknown module counts as a T4000, the smaller one."""
    name = 'normal_watt_t5000' if t5000 else 'normal_watt_t4000'
    return float(power.get(name, NORMAL_WATT[name]))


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

    def problem(self):
        if self.t5000 and not self.s['pad_p14']:
            return 'T5000 without pad P14 on U11: only for a bench test up to 45 degC'
        return ''

    def ceiling(self, watt):
        return min(watt, self.s['watt_without_p14']) if self.problem() else watt

    def step(self, now, drive, power, watt, weakest=0.0):
        """watt: the limit without heat, weakest: the smallest power mode. Gives the limit with the heat rules.
        Without a reading the last measures stay as they are."""
        s, watt = self.s, self.ceiling(watt)
        lowest = max(weakest, s['lowest_watt'])
        self.drive, self.estimate = drive, u11(s, drive, power)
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
                r = json.load(f)
            return r if 0 <= time.monotonic() - r['time'] < cls.OLD else None
        except (OSError, ValueError, KeyError, TypeError):
            return None


def summary(r):
    """One line for people."""
    def number(v, unit):
        return 'unknown' if v is None else f'{v:.0f} {unit}'
    text = (f'drive {number(r["drive"], "degC")}, U11 about {number(r["u11"], "degC")} (estimate), '
            f'module {number(r["power"], "W")} of {r["limit"]:.0f} W')
    if r['limited_by']:
        text += ', limited because of ' + ' and '.join(r['limited_by'])
    if r['recording'] != 'full':
        text += ', recording ' + {'half': 'at half the rate', 'stop': 'stopped'}[r['recording']]
    return ', '.join(filter(None, (text, r['problem'])))
