#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Heat rules of rk1_heat.py against the numbers of mechanical/pod/cooling.json. That file is a calculation, no measurement."""
import json
import os
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
KIT = os.path.join(HERE, *['..'] * 4)
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(HERE, '..', 'root', 'usr', 'lib', 'rk1'))
import rk1_heat as heat  # noqa: E402

CONF = os.path.join(HERE, '..', 'root', 'etc', 'rk1', 'host.conf')


class Settings(unittest.TestCase):
    def test_file(self):
        """host.conf and the values without a file are the same."""
        self.assertEqual(heat.settings(CONF), heat.settings('/none'))
        with tempfile.NamedTemporaryFile('w', suffix='.conf') as f:
            f.write('[heat]\npad_p14 = no\ndrive_high = 70\n')
            f.flush()
            s = heat.settings(f.name)
        self.assertEqual((s['pad_p14'], s['drive_high'], s['drive_stop']), (False, 70.0, 82.0))
        for bad in ({'drive_hihg': '70'}, {'drive_high': 'warm'}, {'pad_p14': 'maybe'}):
            with self.assertRaises(ValueError):
                heat.settings(section=bad)

    def test_normal_power(self):
        self.assertEqual([heat.normal_watt({}, t) for t in (False, True)], [70, 100])
        self.assertEqual(heat.normal_watt({'normal_watt_t5000': '80'}, True), 80)


class Rules(unittest.TestCase):
    def setUp(self):
        self.s = heat.settings('/none')

    def test_document(self):
        """The limits are those of the table. If somebody changes the table, this test tells."""
        path = os.path.join(KIT, 'mechanical', 'pod', 'cooling.md')
        if not os.path.exists(path):
            self.skipTest('no mechanical/pod/cooling.md')
        with open(path, encoding='utf-8') as f:
            text = f.read().split('## What the firmware has to do')[1].split('\n## ')[0]
        for line in ('**U11 (with P14) = 0.95 x drive temperature + 0.387 x module power - 3 °C**', 'Power limit of 100 W until U11 has been measured',
                     'U11 estimate above 119 °C | Lower the module power in steps of 5 W until it is below 115 °C',
                     'For a bench test: 90 W, up to 45 °C', 'Drive above 79 °C | Halve the recording rate, then lower the module power by 10 W. Above 82 °C stop',
                     'RK-NAV TMP102 above 82 °C | Set the lidar to standby', 'Above 85 °C switch it off'):
            self.assertIn(line, text)

    def test_estimate(self):
        """The drive temperature carries the box air and the state of the fans: one line fits the sun and a dead main fan."""
        path = os.path.join(KIT, 'mechanical', 'pod', 'cooling.json')
        if not os.path.exists(path):
            self.skipTest('no mechanical/pod/cooling.json')
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
        errors = {}
        for case, v in data['t5000_at_100_w'].items():
            errors[case] = heat.u11(self.s, v['drive_c'], 100) - v['u11_with_p14_c']
        self.assertEqual(len(errors), 4)
        self.assertTrue(any('fan stopped' in c for c in errors))
        self.assertLess(max(map(abs, errors.values())), 2.0, errors)
        self.assertIsNone(heat.u11(self.s, None, 70))
        self.assertIsNone(heat.u11(heat.settings(section={'pad_p14': 'no'}), 70, 70))

    def plant(self, rule, drive, watt, seconds, now=0.0, use=1.0):
        """Runs the rule. The module uses the share "use" of its limit. Gives the limits that it saw."""
        limits, limit = [], watt
        for i in range(int(seconds)):
            limit = rule.step(now + i, drive(limit) if callable(drive) else drive, limit * use, watt)
            if not limits or limits[-1] != limit:
                limits.append(limit)
        return limits

    def test_u11(self):
        rule = heat.Power(self.s, True)
        # 45 and 50 degC in the sun at 100 W, and 50 degC with one fan: below 119, nothing happens
        for drive in (76.8, 78.9):
            self.assertEqual(self.plant(rule, drive, 100, 300), [100])
        # A drive that gets colder with less power, but is too hot at 130 W: steps of 5 W until the estimate is below 115
        rule, drive = heat.Power(self.s, True), lambda w: 62 + 0.13 * w
        limits = self.plant(rule, drive, 130, 1200)
        self.assertEqual(limits[:3], [125, 120, 115])
        self.assertLess(rule.estimate, 115)
        self.assertGreater(rule.estimate, 110)
        self.assertEqual(rule.of_drive.watt, None)
        # It gets colder: back in steps, at most one per minute
        self.assertEqual(self.plant(rule, 60, 130, 59, 1200)[-1] - limits[-1], 5)
        self.assertEqual(self.plant(rule, 60, 130, 1200, 1300)[-1], 130)

    def test_u11_from_the_real_power(self):
        rule = heat.Power(self.s, True)
        self.assertEqual(rule.step(0, 97, 82, 100), 77)
        self.assertEqual(rule.step(1, 97, 77, 100), 77)         # not before the next step
        self.assertEqual(rule.step(30, 97, 77, 100), 72)
        self.assertEqual(rule.step(31, None, None, 100), 72)    # no reading: stays
        self.assertEqual(min(self.plant(rule, 200, 100, 2000, 60)), self.s['lowest_watt'])
        self.assertEqual(heat.Power(self.s, True).step(0, 200, 42, 100, 40), 40)

    def test_drive(self):
        rule = heat.Power(self.s, False)
        self.assertEqual((rule.step(0, 79, 60, 70), rule.recording), (70, 'full'))
        self.assertEqual((rule.step(1, 79.5, 60, 70), rule.recording), (70, 'half'))
        self.assertEqual(rule.step(300, 79.5, 60, 70), 70)
        self.assertEqual((rule.step(301, 79.5, 60, 70), rule.recording), (50, 'half'))
        self.assertEqual(rule.step(900, 81, 50, 70), 50)        # once, not in a row
        rule.step(901, 82.5, 50, 70)
        self.assertEqual(rule.recording, 'stop')
        self.assertEqual((rule.step(902, 78, 50, 70), rule.recording), (50, 'full'))
        self.assertEqual(rule.step(950, 75, 50, 70), 50)        # cool for less than a minute
        self.assertEqual(self.plant(rule, 75, 70, 400, 963), [55, 60, 65, 70])

    def test_missing_pad(self):
        s = heat.settings(section={'pad_p14': 'no'})
        rule = heat.Power(s, True)
        self.assertEqual((rule.step(0, 60, 80, 100), rule.estimate), (90, None))
        self.assertIn('bench', rule.problem())
        rule = heat.Power(s, False)
        self.assertEqual((rule.step(0, 60, 60, 70), rule.problem()), (70, ''))

    def test_lidar(self):
        rule = heat.Lidar(self.s)
        steps = [(None, 'normal'), (82, 'normal'), (82.1, 'standby'), (80, 'standby'), (None, 'standby'), (78.9, 'normal'), (84, 'standby'), (85.1, 'off'),
                 (83, 'off'), (79, 'off'), (78, 'normal'), (90, 'off')]
        self.assertEqual([rule.step(t) for t, _ in steps], [w for _, w in steps])

    def test_report(self):
        with tempfile.TemporaryDirectory() as d:
            path, rule = f'{d}/rk1/heat', heat.Power(self.s, True)
            self.assertIsNone(heat.Report.read(path))
            limit = rule.step(0, 81, 100, 100)
            heat.Report.write(rule, limit, 100, path)
            r = heat.Report.read(path)
            self.assertEqual((r['drive'], r['u11'], r['recording'], r['limit'], r['limited_by']), (81, 112.7, 'half', 100, []))
            self.assertIn('U11 about 113 degC (estimate)', heat.summary(r))
            rule = heat.Power(heat.settings(section={'pad_p14': 'no'}), True)
            heat.Report.write(rule, rule.step(0, None, None, 100), None, path)
            self.assertIn('drive unknown, U11 about unknown', heat.summary(heat.Report.read(path)))
            with open(path, 'w', encoding='ascii') as f:
                json.dump({**r, 'time': time.monotonic() - heat.Report.OLD - 1}, f)
            self.assertIsNone(heat.Report.read(path))
            with open(path, 'w', encoding='ascii') as f:
                f.write('{')
            self.assertIsNone(heat.Report.read(path))


if __name__ == '__main__':
    unittest.main()
