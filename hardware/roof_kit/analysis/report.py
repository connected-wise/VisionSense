"""Build README.md from README.template.md and the result files, so that text and results cannot drift apart.

{{ expression }} in the template is evaluated here. Helpers: n(value, digits) formats a number, the t_ functions return tables.
"""
import json
import re
import sys

import common as c

spec = c.load_spec()
cov, dat, pwr, ti, cal = (json.loads((c.RES / f'{k}.json').read_text()) for k in ('coverage', 'data', 'power', 'timing', 'calibration'))
cool, strong = (json.loads((c.ROOT / 'mechanical' / 'pod' / f'{k}.json').read_text()) for k in ('cooling', 'strength'))
E, FAN1 = cool['designs']['E'], cool['cases_E']['one fan stopped, standing']
RAIL_HZ = strong['modes']['40 x 40 x 3 tube, 760 mm']['wing bars']['first_hz']
CORNER_N = max(max(v['hook_n'], v['lever_n']) for v in strong['corner_forces'].values() if v['group'] == 'service')
near, VAR, CARS = cov['near_field'], ('T4000', 'T5000'), ('Hatchback', 'SUV', 'Van')
POD, HIGH, FRONT, BODY = 'Pod as specified', 'Crossbars 100 mm higher', 'Van: pod on the front bars', 'Pod and four cameras on the car body'
EDGE, EDGE2, RAIL, DROP = 'Same sensors at the roof edges', 'Same sensors at the roof edges, with two near-field lidars', 'Rails cut to 840 mm', 'Roof falls 40 mm to its front and rear edge'
MET, PART, NOT, OPEN = 'met', 'partly', '**not met**', 'open'
w5, w4 = pwr['budget']['T5000']['worst'], pwr['budget']['T4000']['worst']
cars, adv = cov['assumptions']['cars'], cov['stopping']['speed_advice']
FD2, FD5, CL = 'FD 500 kbit/s and 2 Mbit/s', 'FD 500 kbit/s and 5 Mbit/s', 'classic 500 kbit/s'


def n(x, d=0):
    return f'{x:,.{d}f}'


def table(head, rows, align=None):
    a = align or ['---'] + ['---:'] * (len(head) - 1)
    return '\n'.join(['| ' + ' | '.join(map(str, r)) + ' |' for r in [head, a] + rows])


def frs(q, key='ground_m'):
    return ' / '.join(n(q[s][key], 1) for s in ('front', 'rear', 'side'))


def area(car, setup, kind='either'):
    return near[car][setup][kind]['unseen_within_5m']['m2']


# ---------------------------------------------------------------- tables
def t_near():
    rows = []
    for car in CARS:
        for k, t in (('camera', 'cameras'), ('lidar', 'lidar'), ('either', 'camera or lidar')):
            q = near[car][POD][k]
            rows.append([car, t, frs(q), frs(q, 'child_m') if k != 'either' else '', n(area(car, POD, k)), n(q['unseen_within_5m']['pct'])])
    return table(['Car', 'Seen by', 'Road: front / rear / side (m)', 'Child 1.0 m: front / rear / side (m)', 'Unseen road within 5 m (m²)', 'Share (%)'], rows, ['---', '---'] + ['---:'] * 4)


def t_setups():
    rows = []
    for t in (POD, HIGH, FRONT, RAIL, BODY, EDGE, EDGE2):
        rows.append([t] + [f"{frs(near[k][t]['either'])}, {n(area(k, t))} m²" if t in near[k] else '' for k in CARS])
    return table(['Setup'] + list(CARS), rows)


def t_pixels():
    rows = []
    for f, p in sorted(cov['pixels'].items(), key=lambda kv: int(kv[0])):
        rows.append([f"{', '.join(p['ids'])}, {f}°", n(p['px_per_deg'], 1)] + [n(p['ped_height_px_at'][d]) for d in ('25', '50', '100', '200')] + [n(p['ped_range_m']), n(p['car_range_m'])])
    return table(['Cameras and lens', 'Pixels per degree', 'Person at 25 m (px)', '50 m', '100 m', '200 m', 'Range, person (m)', 'Range, car (m)'], rows)


def t_speed():
    return table(['What limits the view', 'Free distance (m)', 'Dry, system', 'Dry, driver', 'Wet, system', 'Wet, driver'],
                 [[k, n(a['free_distance_m'])] + [n(a[f'{r}_{w}_kmh'] // 5 * 5) for r in ('dry', 'wet') for w in ('system', 'driver')] for k, a in adv.items()])


def t_data():
    cam, cn, up = dat['camera'], dat['can']['modes'], dat['rk_net_uplink']['scenarios']
    p = cam['csi_ports']['board A port 1']
    return table(['Path', 'Load', 'Limit', 'Share (%)'], [
        ['Camera to deserializer, GMSL2 at 3 Gbit/s', f"{n(cam['gbps_each_yuv422'], 2)} Gbit/s", '2.6 Gbit/s usable', n(cam['gmsl_3g_load_pct'])],
        ['CSI-2 port with two cameras, 4 lanes', f"{n(p['active_gbps_per_lane'], 2)} Gbit/s per lane", '1.5 Gbit/s per lane', n(p['load_pct_at_1p5'])],
        [f"Lidar, {spec['sensors']['lidar']['units'][0]['mode']}, on the RK-NET uplink", f"{n(up['2048 x 10 Hz, default']['mbps'])} Mbit/s", '1 Gbit/s', n(up['2048 x 10 Hz, default']['load_pct'])],
        ['Lidar, same mode, largest data format', f"{n(up['2048 x 10 Hz, largest data format']['mbps'])} Mbit/s", '1 Gbit/s', n(up['2048 x 10 Hz, largest data format']['load_pct'])],
        ['Radar, 255 targets, CAN FD 2 Mbit/s', f"{n(cn[FD2]['255']['list_ms'], 1)} ms", '55 ms cycle', n(cn[FD2]['255']['load_pct'])],
        ['Radar, 255 targets, CAN FD 5 Mbit/s', f"{n(cn[FD5]['255']['list_ms'], 1)} ms", '55 ms cycle', n(cn[FD5]['255']['load_pct'])],
        ['Radar, 255 targets, classic CAN', f"{n(cn[CL]['255']['list_ms'])} ms", '55 ms cycle', f"**{n(cn[CL]['255']['load_pct'])}**"],
        ['All sensors raw, YUV422, over the 10 Gbit/s uplink', f"{n(dat['recording']['all raw, YUV422']['gbps'], 1)} Gbit/s", '9.4 Gbit/s usable', n(dat['uplink_10g']['raw_yuv422_load_pct'])],
        ['All sensors raw, NV12, over the 10 Gbit/s uplink', f"{n(dat['recording']['all raw, NV12']['gbps'], 1)} Gbit/s", '9.4 Gbit/s usable', n(dat['uplink_10g']['raw_nv12_load_pct'])],
    ], ['---', '---:', '---:', '---:'])


def t_power():
    rows = [('Module', 'module_rail_w'), ('Input of the carrier, with drive, SFP+, RK-NET and RK-NAV', 'carrier_input_w'), ('Main bus, 23.5 V', 'main_bus_w'), ('**At the pod connector**', 'battery_w'),
            ('Turned into heat on the boards', 'heat_in_box_w')]
    return table(['Power (W)'] + [f'{v}, {m}' for v in VAR for m in ('idle', 'typical', 'worst')], [[t] + [n(pwr['budget'][v][m][k]) for v in VAR for m in ('idle', 'typical', 'worst')] for t, k in rows])


def t_rails():
    a, b = (pwr['rails_worst'][v] for v in VAR)
    f = lambda x: f"{n(x['value'], 0 if x['unit'] == 'W' else 2)} {x['unit']}, {n(x['share_pct'])} %"
    return table(['Output, worst case', 'Limit', 'T4000', 'T5000'], [[k, f"{x['limit']:g} {x['unit']}", f(x), f(b[k])] for k, x in a.items()])


def t_battery():
    rows = []
    for v in VAR:
        for k, q in pwr['current'][v]['worst']['9.5'].items():
            if isinstance(q, dict):
                rows.append([f'{v}, {k}', n(q['current_a'], 1), n(q['drop_v'], 2), n(pwr['current'][v]['worst']['13.8'][k]['drop_v'], 2), n(pwr['battery_v_for_full_power'][v][k], 1)])
    return table(['Worst case', 'Current at 9.5 V (A)', 'Drop at 9.5 V (V)', 'Drop at 13.8 V (V)', 'Battery voltage for 9.5 V at the pod (V)'], rows)


def t_time():
    rows = []
    for k, t in (('lidar', 'Lidar'), ('camera', 'Camera, trigger edge'), ('imu', 'IMU'), ('radar', 'Radar')):
        b, s = ti['budget'][k], ti['spatial'].get(f'{k} result')
        rows.append([t, n(b['sum_us'], 1 if b['sum_us'] < 100 else 0), n(b['limit_us']), n(b['constant_us']), MET if b['meets'] else NOT])
    return table(['Sensor', 'Sum of errors (µs)', 'Limit (µs)', 'Constant part to correct in software (µs)', 'Result'], rows)


def t_latency():
    return table(['Sensor', 'Typical (ms)', 'Worst (ms)', 'Travel at 130 km/h, typical / worst (m)'], [[k, n(v['typical_ms']), n(v['worst_ms']), f"{n(v['travel_typical_m'], 1)} / {n(v['travel_worst_m'], 1)}"] for k, v in ti['latency'].items()])


def t_px():
    q = cal['reprojection_px']
    return table(['State', 'C0, wide, 10 m (px)', 'C0, 100 m (px)', 'C1, long range, 10 m (px)', 'C1, 100 m (px)'], [[k.capitalize()] + [n(q[i][k][d], 1) for i in ('C0', 'C1') for d in ('10', '100')] for k in q['C0']])


def t_outage():
    o = cal['outage_m']
    return table(['Speed'] + [f'{t} without GNSS (m)' for t in ('5 s', '10 s', '30 s', '60 s')], [[v] + [n(o[v][t]['lateral'], 1) for t in ('5 s', '10 s', '30 s', '60 s')] for v in o])


def compliance():
    e, b, lo = spec['envelope'], ti['budget'], spec['loads']
    r5, th = pwr['rails_worst']['T5000'], E['standing in the sun']
    top = spec['sensors']['lidar']['units'][0]['pos'][2] + spec['sensors']['lidar']['units'][0]['body']['height'] - spec['sensors']['lidar']['units'][0]['body']['centre_above_base']
    ho = ti['holdover_s']['crystal on RK-NAV, 0.5 ppm/K']
    rows = [
        ('Height above the crossbar', f"{e['height_above_crossbar']} mm", MET if top <= e['height_above_crossbar'] else NOT, f'lidar top at {n(top, 1)} mm', 'spec.yaml'),
        ('A camera, a radar and the lidar in every direction', '360°', MET if min(cov['azimuth']['min_count'].values()) >= 1 else NOT, f"overlap of neighbours 28° or more. Not close to the car, section 1", 'coverage.py'),
        ('Blind zone near the car', 'no value in the spec', OPEN, f"{n(area('SUV', POD))} m² of road within 5 m of the SUV unseen", 'coverage.py'),
        ('Camera data', '6 x 30 fps', MET, f"{n(dat['camera']['csi_ports']['board A port 1']['load_pct_at_1p5'])} % of a CSI-2 port", 'data.py'),
        ('Radar data link', 'CAN FD', OPEN, 'the maker has to confirm the target list on CAN FD', 'data.py'),
        ('Uplink', '10GBASE-T', PART, f"raw YUV422 of all sensors takes {n(dat['uplink_10g']['raw_yuv422_load_pct'])} %", 'data.py'),
        ('Main bus', f"{r5['Main bus']['limit']} W", MET if r5['Main bus with window heaters']['share_pct'] <= 100 else NOT, f"T5000 {n(r5['Main bus']['value'])} W, {n(r5['Main bus with window heaters']['value'])} W with window heaters", 'power.py'),
        ('Module rail', f"{r5['Module rail, 15.9 V']['limit']} A", MET if r5['Module rail, 15.9 V']['share_pct'] <= 100 else NOT, f"T5000 {n(r5['Module rail, 15.9 V']['value'], 1)} A", 'power.py'),
        ('Battery fuse', '40 A / 50 A', MET if all(q['below_80pct'] for q in pwr['fuse'].values()) else NOT, f"{n(pwr['fuse']['T4000']['share_of_rating_pct'])} and {n(pwr['fuse']['T5000']['share_of_rating_pct'])} % of the rating at 9.5 V", 'power.py'),
        ('Full power from 9.5 V', 'at the pod', PART, f"the battery needs {n(min(min(q.values()) for q in pwr['battery_v_for_full_power'].values()), 1)} to {n(max(max(q.values()) for q in pwr['battery_v_for_full_power'].values()), 1)} V because of the cable", 'power.py'),
        ('Lidar, camera and IMU to UTC', '10, 50, 100 µs', MET if all(b[k]['meets'] for k in ('lidar', 'camera', 'imu')) else NOT, f"{n(b['lidar']['sum_us'], 1)}, {n(b['camera']['sum_us'])} and {n(b['imu']['sum_us'])} µs", 'timing.py'),
        ('Radar to UTC', f"{n(b['radar']['limit_us'])} µs", MET if b['radar']['meets'] else NOT, f"sum {n(b['radar']['sum_us'])} µs, root of squares {n(b['radar']['rss_us'])} µs, all estimates", 'timing.py'),
        ('Hold-over without GNSS', '69 s lidar, 155 s camera', MET, f"{n(ho['lidar'])} and {n(ho['camera'])} s at 0.5 K per minute", 'timing.py'),
        ('Heading', f"{spec['sensors']['gnss']['heading_rms_deg']}° rms", OPEN, 'scaled from a value for 1 m antenna distance, not measured', 'calibration.py'),
        ('Module plate at 50 °C in the sun', '75 / 80 °C', MET if min(th[v]['margin_k'] for v in VAR) >= 0 else NOT, f"{n(th['T4000']['ttp_c'])} / {n(th['T5000']['ttp_c'])} °C. The margin of {n(th['T5000']['margin_k'])} K equals the error of the estimate", 'cooling.md'),
        ('First mode on crossbars', f"{lo['assembly_mode_min_hz']} Hz", MET if RAIL_HZ >= lo['assembly_mode_min_hz'] else NOT, f'{n(RAIL_HZ)} Hz at 760 mm crossbar distance', 'strength.md'),
        ('Shock 500 m/s²', 'safety 3', NOT, 'rails 1.5 to 2.1 on rigid bars', 'strength.md'),
        ('IP67, storage at -40 and +85 °C, cable faults', 'as in the spec', OPEN, 'needs parts and tests', 'test plan'),
    ]
    return table(['Requirement', 'Value', 'Result', 'Detail', 'Source'], [list(r) for r in rows], ['---'] * 5)


text = (c.HERE / 'README.template.md').read_text()
text = re.sub(r'\{\{(.+?)\}\}', lambda m: str(eval(m.group(1).strip(), globals())), text, flags=re.S)
bad = [w for w in ('\u2014', '\u2013', 'None', 'nan', '{{', '}}') if w in text]
if bad:
    sys.exit(f'report: unexpected text in README.md: {bad}')
missing = [f for f in re.findall(r'\]\(([^)#]+)\)', text) if '://' not in f and f != 'README.md' and not (c.HERE / f).exists()]
unused = [p.name for p in c.FIG.glob('*.png') if f'figures/{p.name}' not in text]
if missing or unused:
    sys.exit(f'report: missing files {missing}, figures not used {unused}')
(c.HERE / 'README.md').write_text(text)
if __name__ == '__main__':
    comp = compliance()
    print(f'report: README.md written, {len(text.split()):,} words, requirements ' + ', '.join(f"{comp.count(f'| {k} |')} {k.strip('*')}" for k in (MET, PART, NOT, OPEN)))
