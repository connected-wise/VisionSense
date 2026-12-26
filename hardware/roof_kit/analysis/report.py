"""Build README.md from README.template.md and the result files, so that text and results cannot drift apart.

{{ expression }} in the template is evaluated here. Helpers: n(value, digits) formats a number, the t_ functions return tables.
Values of the CAD model come from ../mechanical: the JSON files, and M for numbers that stand only in the text of README.md and cooling.md there.
"""
import json
import re
import sys

import common as c

spec = c.load_spec()
cov, dat, pwr, ti, cal = (json.loads((c.RES / f'{k}.json').read_text()) for k in ('coverage', 'data', 'power', 'timing', 'calibration'))
cool, strong = (json.loads((c.ROOT / 'mechanical' / 'pod' / f'{k}.json').read_text()) for k in ('cooling', 'strength'))
E, FAN1 = cool['designs']['E'], cool['cases_E']['one fan stopped, standing']
FAN1_SET = {v: q['module_w'] for v, q in cool['cases']['50']['one main fan stopped, module at 86 and 115 W'].items()}
RAIL_HZ = [strong['modes'][f"{spec['crossbars'][k]} mm"]['wing bars']['first_hz'] for k in ('spread_min', 'spread_max')]
HOOK_N, LEVER_N = (max(v[k] for v in strong['corner_forces'].values() if v['group'] == 'service') for k in ('hook_n', 'lever_n'))
SLIP = {k: strong['rail_clamp'][f'8 bolts at {k}']['slip_safety']['crash'] for k in ('4 Nm', '6 Nm')}
SHOCK = [min(q['safety'] for k, v in strong['blocks'].items() if w in k for t, r in v.items() if 'fixture shock' in t for q in ([r] if 'safety' in r else r.values())) for w in ('front lug', 'rear toe')]


def cad(file, pattern):
    """Numbers from a text of the CAD folder. Stops when the text no longer has them."""
    m = re.search(pattern, (c.ROOT / 'mechanical' / file).read_text())
    if not m:
        sys.exit(f'report: mechanical/{file} has no text like: {pattern}')
    return [float(x) for x in m.groups()]


M = dict(lidar_beam_mm=cad('README.md', r'lowest beam at -22 degrees \| ([\d.]+) mm above the dome'),
         body_pct=cad('README.md', r'the pod covers ([\d.]+), ([\d.]+), ([\d.]+), ([\d.]+) % of the image'),
         rail_pct=cad('README.md', r'cameras C0 and C4 \((\d+) to (\d+) % of the image\) and of radar R0 \((\d+) %\)'),
         sky=cad('README.md', r'hides ([\d.]+) % of the sky above 10 degrees from both GNSS antennas\*\*, up to (\d+) degrees'),
         pod_kg=cad('README.md', r'\| Pod \| ([\d.]+) kg, plus about ([\d.]+) kg'),
         ambient=cad('pod/cooling.md', r'T4000 holds full power up to about (\d+) °C\. T5000 at 100 W holds up to about (\d+) °C'))
GRAD = max(q['floor_c'] - q['lid_mean_c'] for a in cool['cases'].values() for k, v in a.items() if 'both main fans' not in k for q in v.values())      # K
LIM = spec['power']['switched_outputs']['carrier']['fault_limit_range_a']
RR = [next(i for i, q in enumerate(cov['azimuth']['pairs']) if q['kind'] == 'radar' and ('R0' in str(q)) == w) for w in (True, False)]
HID = cov['behind_rails_pct']
hid = lambda ids: ' to '.join(dict.fromkeys(n(f(HID[d][i] for d in HID for i in ids)) for f in (min, max)))
near, VAR, CARS = cov['near_field'], ('T4000', 'T5000'), ('Hatchback', 'SUV', 'Van')
POD, HIGH, FRONT, BODY = 'Pod as specified', 'Crossbars 100 mm higher', 'Van: pod on the front bars', 'Pod and four cameras on the car body'
EDGE, EDGE2, RAIL, DROP = 'Same sensors at the roof edges', 'Same sensors at the roof edges, with two near-field lidars', 'Rails end at x 420 mm in front', 'Roof falls 40 mm to its front and rear edge'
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
    e, b, lo, us, fuse = spec['envelope']['limits'], ti['budget'], spec['loads'], spec['time_sync']['budget_us'], spec['power']['battery_fuse_a']
    hold, ma, tj = spec['time_sync']['pps_holdover'], spec['mass'], [spec['compute'][v]['ttp_max_c'] for v in VAR]
    r5, th = pwr['rails_worst']['T5000'], E['standing in the sun']
    top = spec['sensors']['lidar']['units'][0]['pos'][2] + spec['sensors']['lidar']['units'][0]['body']['height'] - spec['sensors']['lidar']['units'][0]['body']['centre_above_base']
    ho = ti['holdover_s']['crystal on RK-NAV, 0.5 ppm/K']
    rows = [
        ('Height above the crossbar', f"{e['height_above_crossbar']} mm", MET if top <= e['height_above_crossbar'] else NOT, f'lidar top at {n(top, 1)} mm', 'spec.yaml'),
        ('A camera, a radar and the lidar in every direction', '360°', MET if min(cov['azimuth']['min_count'].values()) >= 1 else NOT, f"overlap of neighbours {n(min(p['overlap_deg'] for p in cov['azimuth']['pairs']))}° or more. Not close to the car, section 1", 'coverage.py'),
        ('Mass of the pod', f"{ma['pod_limit_kg']} kg, target", MET if sum(M['pod_kg']) <= ma['pod_limit_kg'] else NOT, f"{n(M['pod_kg'][0], 2)} kg in the CAD, about {n(M['pod_kg'][1], 2)} kg of wires, glue and coats on top", 'mechanical'),
        ('Blind zone near the car', 'no value in the spec', OPEN, f"{n(area('SUV', POD))} m² of road within 5 m of the SUV unseen", 'coverage.py'),
        ('Camera data', '6 x 30 fps', MET, f"{n(dat['camera']['csi_ports']['board A port 1']['load_pct_at_1p5'])} % of a CSI-2 port", 'data.py'),
        ('Radar data link', 'CAN FD', OPEN, 'the maker has to confirm the target list on CAN FD', 'data.py'),
        ('Uplink', '10GBASE-T', PART, f"raw YUV422 of all sensors takes {n(dat['uplink_10g']['raw_yuv422_load_pct'])} %", 'data.py'),
        ('Main bus', f"{r5['Main bus']['limit']} W", MET if r5['Main bus with window heaters']['share_pct'] <= 100 else NOT, f"T5000 {n(r5['Main bus']['value'])} W, {n(r5['Main bus with window heaters']['value'])} W with window heaters", 'power.py'),
        ('Module rail', f"{r5['Module rail, 15.9 V']['limit']} A", MET if r5['Module rail, 15.9 V']['share_pct'] <= 100 else NOT, f"T5000 {n(r5['Module rail, 15.9 V']['value'], 1)} A", 'power.py'),
        ('Battery fuse', ' / '.join(f'{fuse[v]} A' for v in VAR), MET if all(q['below_80pct'] for q in pwr['fuse'].values()) else NOT, f"{n(pwr['fuse']['T4000']['share_of_rating_pct'])} and {n(pwr['fuse']['T5000']['share_of_rating_pct'])} % of the rating at 9.5 V", 'power.py'),
        ('Full power from 9.5 V', 'at the pod', PART, f"the battery needs {n(min(min(q.values()) for q in pwr['battery_v_for_full_power'].values()), 1)} to {n(max(max(q.values()) for q in pwr['battery_v_for_full_power'].values()), 1)} V because of the cable", 'power.py'),
        ('Lidar, camera and IMU to UTC', f"{us['lidar_to_utc']}, {us['camera_to_utc']}, {us['imu_to_utc']} µs", MET if all(b[k]['meets'] for k in ('lidar', 'camera', 'imu')) else NOT, f"{n(b['lidar']['sum_us'], 1)}, {n(b['camera']['sum_us'])} and {n(b['imu']['sum_us'])} µs", 'timing.py'),
        ('Radar to UTC', f"{n(b['radar']['limit_us'])} µs", MET if b['radar']['meets'] else NOT, f"sum {n(b['radar']['sum_us'])} µs, root of squares {n(b['radar']['rss_us'])} µs, all estimates", 'timing.py'),
        ('Hold-over without GNSS', f"{hold['reaches_lidar_budget_s']} s lidar, {hold['reaches_camera_budget_s']} s camera", MET if ho['lidar'] >= hold['reaches_lidar_budget_s'] - .5 and ho['camera'] >= hold['reaches_camera_budget_s'] - .5 else NOT, f"{n(ho['lidar'])} and {n(ho['camera'])} s at 0.5 K per minute", 'timing.py'),
        ('Heading', f"{spec['sensors']['gnss']['heading_rms_deg']}° rms", OPEN, f"scaled from a value for 1 m, for open sky. The lidar hides {n(M['sky'][0])} % of the sky from each antenna",  'calibration.py'),
        ('Module plate at 50 °C in the sun', ' / '.join(map(str, tj)) + ' °C', MET if min(th[v]['margin_k'] for v in VAR) >= 0 else NOT, f"{n(th['T4000']['ttp_c'])} / {n(th['T5000']['ttp_c'])} °C. That leaves {n(th['T4000']['margin_k'], 1)} / {n(th['T5000']['margin_k'], 1)} K, with an error of about 4 K", 'cooling.md'),
        ('First mode on crossbars', f"{lo['assembly_mode_min_hz']} Hz", MET if min(RAIL_HZ) >= lo['assembly_mode_min_hz'] else NOT, f"{n(RAIL_HZ[0])} to {n(RAIL_HZ[1])} Hz at {spec['crossbars']['spread_min']} to {spec['crossbars']['spread_max']} mm crossbar distance, bar stiffness assumed", 'strength.md'),
        ('Shock 500 m/s², pod alone on a fixture', f"safety {lo['safety_factor_yield']}", NOT, f"front lugs {n(SHOCK[0], 1)}, rear toes {n(SHOCK[1], 1)}. The levers do not carry it. The fixture must hold the body and is not designed", 'strength.md'),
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
