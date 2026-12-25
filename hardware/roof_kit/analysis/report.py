"""Build README.md from README.template.md and the result files, so that text and results cannot drift apart.

{{ expression }} in the template is evaluated here. Helpers: n(value, digits) formats a number, the t_ functions return tables.
"""
import json
import re
import sys

import common as c

spec = c.load_spec()
R = {p.stem: json.loads(p.read_text()) for p in c.RES.glob('*.json')}
cov, dat, pwr, th, st, ti, cal = (R[k] for k in ('coverage', 'data', 'power', 'thermal', 'structure', 'timing', 'calibration'))
BOTH, ONE, FLAP = 'Both fans, standing in the sun', 'One fan failed, rotor open', 'One fan failed, back-draught flap'
OFF, FOUL = 'Fans off, standing', 'Both fans, intake mesh fouled'
now, rec = th['as_specified'], th['recommended']
VAR = ('T4000', 'T5000')
rails5, dyn = pwr['rails_worst']['T5000'], st['dynamics']
SPECT, T60 = '40 x 40 x 3 (spec)', '40 x 60 x 3'


def n(x, d=0):
    return f'{x:,.{d}f}'.replace('-', '\u2212') if x < 0 else f'{x:,.{d}f}'


def table(head, rows, align=None):
    a = align or ['---'] + ['---:'] * (len(head) - 1)
    return '\n'.join(['| ' + ' | '.join(map(str, r)) + ' |' for r in [head, a] + rows])


def f1(key, case='frame_modes'):
    return st[case][key][0]['hz']


# ---------------------------------------------------------------- tables
def t_ground():
    g = cov['near_field']['ground']
    names = [('lidar', 'Lidar'), ('radar', 'Radar'), ('camera', 'Cameras'), ('all', 'All sensors, any one'), ('lidar_and_camera_together', 'Lidar and a camera at the same spot'),
             ('lidar_plus_near_pair', 'Lidar with two OS0-32 (option)'), ('camera_plus_rear_wide_on_tailgate', 'Cameras with a wide camera on the tailgate (option)'),
             ('all_plus_options', 'All sensors with both options')]
    return table(['Sensors', 'Unseen within 2 m', 'Unseen within 5 m', 'Unseen area (m²)', 'Front (m)', 'Rear (m)', 'Side (m)'],
                 [[t, f"{n(g[k]['unseen_pct_within_2m'])} %", f"{n(g[k]['unseen_pct_within_5m'])} %", n(g[k]['unseen_m2_within_5m'], 1), n(g[k]['first_seen_front_m'], 2),
                   n(g[k]['first_seen_rear_m'], 2), n(max(g[k]['first_seen_left_m'], g[k]['first_seen_right_m']), 2)] for k, t in names])


def t_overlap():
    return table(['Neighbours', 'Type', 'Overlap (deg)'], [[p['pair'], p['kind'], n(p['overlap_deg'])] for p in cov['azimuth']['pairs']], ['---', '---', '---:'])


def t_pixels():
    rows = []
    for f, p in sorted(cov['pixels'].items(), key=lambda kv: -int(kv[0])):
        rows.append([f"{', '.join(p['ids'])} ({f} deg)", n(p['px_per_deg'], 1)] + [f"{n(p['ped_height_px_at'][d])} / {n(p['car_width_px_at'][d])}" for d in ('25', '50', '100', '200')]
                    + [f"{n(p['ped_range_m'])} m", f"{n(p['car_range_m'])} m"])
    return table(['Cameras', 'px per deg', '25 m', '50 m', '100 m', '200 m', 'Pedestrian range', 'Car range'], rows)


def t_points():
    m = cov['lidar_points']['modes']
    return table(['Lidar mode', '25 m', '50 m', '90 m', 'Range for 10 points, one scan', 'Range for 10 points, 100 ms'],
                 [[k.replace('x', ' x ') + ' Hz'] + [n(v['per_scan'][d], 1) for d in ('25', '50', '90')] + [f"{n(v['range_for_detect_scan_m'])} m", f"{n(v['range_for_detect_100ms_m'])} m"] for k, v in m.items()])


def t_stop():
    d = cov['stopping']['distance_m']
    return table(['Speed (km/h)', 'Dry, system (m)', 'Dry, driver (m)', 'Wet, system (m)', 'Wet, driver (m)'],
                 [[v] + [n(r[k]) for k in ('dry_system', 'dry_driver', 'wet_system', 'wet_driver')] for v, r in d.items()])


def t_speed():
    a = cov['stopping']['speed_advice']
    return table(['What must be detected, and by which sensor', 'Range (m)', 'Dry, system (km/h)', 'Dry, driver (km/h)', 'Wet, system (km/h)', 'Wet, driver (km/h)'],
                 [[k[0].upper() + k[1:], n(v['range_m'])] + [n(v[x] // 1) for x in ('dry_system_kmh', 'dry_driver_kmh', 'wet_system_kmh', 'wet_driver_kmh')] for k, v in a.items()])


def t_csi():
    return table(['Port', 'Cameras', 'Active data (Gbit/s)', 'Per lane (Gbit/s)', 'Port busy at 1.5 Gbit/s per lane', 'Port busy at 2.5 Gbit/s per lane'],
                 [[k[0].upper() + k[1:], v['cameras'], n(v['active_gbps'], 2), n(v['active_gbps_per_lane'], 2), f"{n(v['load_pct_at_1p5'])} %", f"{n(v['load_pct_at_2p5'])} %"]
                  for k, v in dat['camera']['csi_ports'].items()])


def t_lidar_rate():
    return table(['Mode', 'Points per second', 'Single return (Mbit/s)', 'Largest profile (Mbit/s)'],
                 [[k.replace('x', ' x ') + ' Hz', n(v['points_s']), n(v['mbps_single_return']), n(v['mbps_largest_profile'])] for k, v in dat['lidar'].items()])


def t_can():
    cn = dat['can']
    return table(['Bus', '64 targets', '128 targets', '255 targets', 'Largest list at 70 % load'],
                 [[k] + [f"{n(v[t]['load_pct'])} %" for t in ('64', '128', '255')] + [n(cn['targets_at_70pct_load'][k])] for k, v in cn['modes'].items()])


def t_uplink():
    return table(['Lidar set-up', 'Data (Mbit/s)', 'Load of 1 Gbit/s'], [[k, n(v['mbps']), f"{n(v['load_pct'])} %"] for k, v in dat['rk_net_uplink']['scenarios'].items()])


def t_pcie():
    return table(['Use', 'Controller', 'Lanes', 'On T4000 and T5000'], [[l['use'], l['controller'], l['lanes'], 'yes' if l['both'] else 'T5000 only'] for l in dat['pcie']['lanes']], ['---', '---', '---:', '---'])


def t_record():
    return table(['What is stored', 'Rate (MB/s)', 'Hours on 4 TB'], [[k, n(v['mbytes_s']), n(v['hours_on_4tb'], 1)] for k, v in dat['recording'].items()])


def t_budget():
    rows = []
    for k, nm, d in (('module_rail_w', 'Module rail (W)', 0), ('carrier_input_w', 'Carrier input (W)', 0), ('camera_bus_w', 'Cameras (W)', 0), ('lidar_w', 'Lidar (W)', 0), ('radar_w', 'Radars (W)', 0),
                     ('fans_w', 'Fans (W)', 0), ('main_bus_w', '23.5 V bus (W)', 0), ('main_bus_a', '23.5 V bus (A)', 1), ('battery_w', 'From the battery (W)', 0)):
        rows.append([nm] + [n(pwr['budget'][v][m][k], d) for v in VAR for m in ('idle', 'typical', 'worst')])
    return table(['Quantity'] + [f'{v} {m}' for v in VAR for m in ('idle', 'typical', 'worst')], rows)


def t_current():
    rows = []
    for v in VAR:
        for cb in ('8 AWG', '6 AWG', '2 x 10 AWG'):
            w = pwr['current'][v]['worst']
            q = {k: x for k, x in w.items()}
            rows.append([v, cb] + [n(q[u][cb]['current_a'], 1) for u in ('9.5', '12.0', '13.8')] + [n(q['9.5'][cb]['drop_v'], 2), n(q['9.5'][cb]['kit_v'], 2), f"{n(pwr['fuse'][f'{v}, {cb}']['share_of_rating_pct'])} %"])
    return table(['Variant', 'Cable, each pole', 'A at 9.5 V', 'A at 12 V', 'A at 13.8 V', 'Drop at 9.5 V (V)', 'Voltage at the kit (V)', 'Share of 40 A'], rows, ['---', '---'] + ['---:'] * 6)


def t_rails():
    a, b = (pwr['rails_worst'][v] for v in VAR)
    return table(['Rail', 'T4000', 'T5000', 'Limit', 'T4000 share', 'T5000 share'],
                 [[k[0].upper() + k[1:], n(a[k]['value'], 1 if a[k]['unit'] == 'A' else 0), n(b[k]['value'], 1 if a[k]['unit'] == 'A' else 0), f"{a[k]['limit']} {a[k]['unit']}", f"{n(a[k]['share_pct'])} %", f"{n(b[k]['share_pct'])} %"] for k in a])


def t_peak():
    m = pwr['module_peak']
    rw = [('Peak for 1 ms (W)', 'peak_w', 0), ('Current needed at 15.9 V (A)', 'rail_current_needed_a', 1), ('Module input limit (A)', 'module_input_limit_a', 1), ('Lowest rail voltage that carries the peak (V)', 'lowest_rail_v_for_peak', 1),
          ('Carrier input current (A), limit 11 A', 'carrier_input_a', 1), ('Peak on the 23.5 V bus (W), rated 300 W', 'main_bus_peak_w', 0)]
    r = [[a] + [n(m[v][k], d) for v in VAR] for a, k, d in rw]
    r += [[f'Capacitance at the module for a dip to {u} (mF)'] + [n(m[v]['capacitance_mf'][u], 1) for v in VAR] for u in ('15 V', '14 V', '12 V')]
    r += [['Capacitance on the 23.5 V bus for a dip to 21 V (mF)'] + [n(m[v]['bus_capacitance_mf_for_21v'], 1) for v in VAR]]
    return table(['1 ms module peak', *VAR], r)


def t_thermal(d):
    rows = []
    for k, v in d.items():
        a, b = v['T4000'], v['T5000']
        rows.append([k, n(a['flow_m3h']), n(a['ttp_c'], 1), n(a['margin_k'], 1), n(a['ambient_at_limit_c']), n(b['ttp_c'], 1), n(b['margin_k'], 1), n(b['ambient_at_limit_c']), 'yes' if a['met_at_50'] and b['met_at_50'] else '**no**'])
    return table(['Case', 'Air (m³/h)', 'T4000 plate (C)', 'Margin (K)', 'Highest ambient (C)', 'T5000 plate (C)', 'Margin (K)', 'Highest ambient (C)', '50 C met'], rows)


def t_variants():
    return table(['Change against the current design', 'T4000 margin (K)', 'T5000 margin (K)', 'T4000 (C/W)', 'T5000 (C/W)'],
                 [[k[0].upper() + k[1:]] + [n(v[x]['margin_k'], 1) for x in VAR] + [n(v[x]['r_ttp_to_ambient'], 3) for x in VAR] for k, v in th['variants'].items()])


def t_feet():
    return table(['Load case', 'Lowest foot (N)', 'Highest foot (N)', 'Uplift per bolt (N)', 'Horizontal (N)', 'Slip safety'],
                 [[k, n(v['lowest_n']), n(v['highest_n']), n(v['uplift_per_bolt_n']), n(v['horizontal_n']), n(v['slip_safety'])] for k, v in st['feet'].items()])


def t_modes():
    m = st['frame_modes']
    return table(['Longeron', 'Mass (kg)', 'Spread 600 mm (Hz)', 'Spread 760 mm (Hz)', 'Spread 940 mm (Hz)'],
                 [[s, kg] + [n(m[f'{s}, {kg} kg, spread {x}'][0]['hz']) for x in (600, 760, 940)] for s in (SPECT, T60, '40 x 80 x 3') for kg in (25, 30) if f'{s}, {kg} kg, spread 600' in m])


def t_dyn():
    rows = []
    for k, v in st['dynamics'].items():
        rows.append([k[0].upper() + k[1:], n(v['hz']), n(v['three_sigma_g'], 1), n(v['shock_g']), n(v['stress_3s_mpa']) if 'stress_3s_mpa' in v else n(v['stress_mpa'], 1) + ' (shock)',
                     n(v['stress_shock_mpa']) if 'stress_shock_mpa' in v else '', n(v['safety_3s'], 1) if 'safety_3s' in v else '', n(v['safety_shock'], 1) if 'safety_shock' in v else ''])
    return table(['Part', 'First mode (Hz)', '3 sigma (g)', 'Shock (g)', 'Stress 3 sigma (MPa)', 'Stress shock (MPa)', 'Safety 3 sigma', 'Safety shock'], rows)


def t_tether():
    return table(['Tether', 'Breaking load (kN)', 'Peak at 20 mm slack (kN)', 'Safety', 'Peak at 100 mm slack (kN)', 'Safety'],
                 [[k, n(v['break_n'] / 1e3, 1), n(v['peak_n']['20'] / 1e3, 1), n(v['safety_at_20mm'], 1), n(v['peak_n']['100'] / 1e3, 1), n(v['safety_at_100mm'], 1)] for k, v in st['tether']['ropes'].items()])


def t_time():
    rows = []
    for s, b in ti['budget'].items():
        for r in b['chain']:
            rows.append([s.capitalize(), r['name'], f"{r['us']:,.3g}" if r['us'] < 1000 else n(r['us']), 'constant, corrected' if r['kind'] == 'known' else 'stays', r['basis'].replace(' us', ' µs')])
    return table(['Sensor', 'Step', 'Peak error (µs)', 'Kind', 'Basis'], rows, ['---', '---', '---:', '---', '---'])


def t_time_sum():
    return table(['Sensor', 'Limit (µs)', 'Sum of peaks (µs)', 'Root sum square (µs)', 'Constant part to correct (µs)', 'Met'],
                 [[s.capitalize(), n(b['limit_us']), n(b['sum_us'], 1), n(b['rss_us'], 1), n(b['constant_us']), 'yes, calculated' if b['meets'] else 'not shown'] for s, b in ti['budget'].items()])


def t_latency():
    return table(['Sensor', 'Typical (ms)', 'Worst (ms)', 'Travel at 130 km/h, typical (m)', 'Worst (m)'],
                 [[k, n(v['typical_ms']), n(v['worst_ms']), n(v['travel_typical_m'], 1), n(v['travel_worst_m'], 1)] for k, v in ti['latency'].items()])


def t_spatial():
    return table(['Time error', 'Time (µs)', 'Own motion at 130 km/h (mm)', 'Oncoming car, 260 km/h closing (mm)', 'Turning at 30 deg/s, point at 50 m (mm)'],
                 [[k[0].upper() + k[1:], n(v['time_us'], 1 if v['time_us'] < 100 else 0), n(v['along_mm'], 1), n(v['oncoming_mm'], 1), n(v['yaw_at_50m_mm'], 1)] for k, v in ti['spatial'].items()])


def t_lever():
    return table(['Sensor', 'x from IMU (mm)', 'y from IMU (mm)', 'z from IMU (mm)', 'x from lidar (mm)', 'y from lidar (mm)', 'z from lidar (mm)', 'Yaw (deg)', 'Elevation (deg)'],
                 [[k] + [n(x) for x in v['from_imu_mm']] + [n(x) for x in v['from_lidar_mm']] + [n(v['yaw_deg']), n(v['elevation_deg'])] for k, v in cal['lever_arms'].items() if k != 'I0'])


def t_px():
    r = cal['reprojection_px']
    return table(['Camera', 'px per deg', 'As assembled, 50 m (px)', 'Calibrated, 50 m (px)', 'Calibrated, sun on the kit, 50 m (px)', 'Calibrated, 5 m (px)'],
                 [[k, n(cal['px_per_deg'][k], 1), n(v['as assembled']['50'], 1), n(v['calibrated']['50'], 1), n(v['calibrated, then sun on the kit']['50'], 1), n(v['calibrated']['5'], 1)] for k, v in r.items()])


def t_outage():
    return table(['Speed', 'After 5 s (m)', 'After 10 s (m)', 'After 30 s (m)', 'After 60 s (m)'], [[k] + [n(v[t]['lateral'], 2) for t in ('5 s', '10 s', '30 s', '60 s')] for k, v in cal['outage_m'].items()])


# ---------------------------------------------------------------- compliance
MET, NOT, PART, OPEN, NE = 'met', '**not met**', '**partly met**', '**open**', 'not evaluated here'
def compliance():
    e, cb, p, lo, t = spec['envelope'], spec['crossbars'], spec['power'], spec['loads'], spec['thermal']
    L0 = spec['sensors']['lidar']['units'][0]
    top = L0['pos'][2] + L0['body']['height'] - L0['body']['centre_above_base']
    g = cov['near_field']['ground']
    wide = st['widest_spread_for_first_mode_mm'][SPECT]
    dyn, rails, pk = st['dynamics'], pwr['rails_worst'], pwr['module_peak']
    b5 = pwr['current']['T5000']['worst']['9.5']['8 AWG']
    tt = t['ttp_to_ambient_target_c_per_w']
    up = dat['rk_net_uplink']['scenarios']
    cam = dat['camera']['csi_ports']['board A port 1']
    static = max(v['stress_mpa'] for v in st['strength'][SPECT].values())
    tb = ti['budget']
    rows = [
        ('envelope.height_above_crossbar', f"{e['height_above_crossbar']} mm", MET if top <= e['height_above_crossbar'] else NOT, f'lidar top at {n(top, 1)} mm', f"{n(e['height_above_crossbar'] - top, 1)} mm", 'spec.yaml, positions'),
        ('envelope length, width, body height, skin bottom', f"{e['length_x']} x {e['width_y']} x {e['body_height']}, {e['skin_bottom_z']} mm", NE, 'sensor positions leave 8 to 12 mm to the edge; the front radar is 25.7 mm deep, so state whether its position is the centre or the face', '', 'mechanical/checks'),
        ('crossbars.spread', f"{cb['spread_min']} to {cb['spread_max']} mm", PART, f'first mode reaches {lo["first_mode_min_hz"]} Hz only up to {n(wide)} mm with the 40 x 40 x 3 tube', f"{n(wide - cb['spread_max'])} mm", 'structure.py'),
        ('crossbars.min_bar_load_rating', f"{cb['min_bar_load_rating_kg']} kg", MET, f"30 kg is {n(st['crossbars']['share_pct'])} % of the rating; check the roof rating of the car too", '35 kg', 'structure.py'),
        ('crossbars.fixings, T-bolts', '8 x M8', MET, f"slip safety {n(min(v['slip_safety'] for v in st['feet'].values()))} or more, uplift {n(max(v['uplift_per_bolt_n'] for v in st['feet'].values()))} N against {n(st['bolts']['preload_n'])} N preload", '', 'structure.py'),
        ('crossbars.fixings, tether', 'independent steel tether', PART, f"4 mm rope: safety {n(st['tether']['ropes']['4 mm steel rope']['safety_at_20mm'], 1)} at 20 mm slack, {n(st['tether']['ropes']['4 mm steel rope']['safety_at_100mm'], 1)} at 100 mm", '', 'structure.py'),
        ('mass.target, mass.limit', f"{spec['mass']['target_kg']} kg, {spec['mass']['limit_kg']} kg", MASS[0], MASS[1], MASS[2], 'mechanical/mass.csv'),
        ('lidar field of view and range', '360 x 44 deg, 90 m at 10 %', PART, f"ground seen from {n(g['lidar']['first_seen_front_m'], 1)} m front, {n(g['lidar']['first_seen_rear_m'], 1)} m rear, {n(g['lidar']['first_seen_left_m'], 1)} m side; roof and skin hide {n(cov['lidar_lower_limit']['points_lost_pct'], 1)} % of the points", '', 'coverage.py'),
        ('radar, 360 degree coverage', 'five radars', MET, f"at least one radar at every azimuth, two or more over {n(cov['azimuth']['radar_two_or_more_pct'])} %", '40 deg smallest overlap', 'coverage.py'),
        ('radar data link', 'CAN FD, one channel each', OPEN, f"255 targets load the bus to {n(dat['can']['modes']['FD 500 kbit/s and 2 Mbit/s']['255']['load_pct'])} % at 2 Mbit/s, {n(dat['can']['modes']['classic 500 kbit/s']['255']['load_pct'])} % at classic 500 kbit/s; the target list on CAN FD is not confirmed for the 169", '', 'data.py'),
        ('cameras, 360 degree coverage', 'seven cameras', MET, f"at least one camera at every azimuth, two or more over {n(cov['azimuth']['camera_two_or_more_pct'])} %", '17 deg smallest overlap', 'coverage.py'),
        ('camera link and CSI-2', '1920 x 1536, 30 fps, 2 per port', MET, f"{n(cam['load_pct_at_1p5'])} % of a port at 1.5 Gbit/s per lane, link {n(dat['camera']['gmsl_3g_load_pct'])} %", f"{n(100 - cam['load_pct_at_1p5'])} %", 'data.py'),
        ('compute, 10 Gbit/s uplink', '10GBASE-T', PART, f"all cameras raw YUV422 need {n(dat['uplink_10g']['raw_yuv422_load_pct'])} %, NV12 {n(dat['uplink_10g']['raw_nv12_load_pct'])} %", '', 'data.py'),
        ('RK-NET uplink', '1 Gbit/s, PCIe x1', PART, f"{n(up['L0 at 2048 x 10 Hz']['load_pct'])} % in the default mode, {n(up['L0 at 2048 x 20 Hz, largest profile']['load_pct'])} % at 2048 x 20 Hz with the largest profile", '', 'data.py'),
        ('PCIe lanes on T4000', f"{dat['pcie']['available']} lanes", MET, f"{dat['pcie']['total']} lanes planned, C3 x2 spare included", '0', 'data.py'),
        ('battery.operating_v, full_power_from_v', f"9 to 16 V, full from {p['battery']['full_power_from_v']} V", PART, f"with 9.5 V at the battery the kit sees {n(b5['kit_v'], 2)} V on T5000 and 8 AWG", f"{n(b5['kit_v'] - 9.5, 2)} V", 'power.py'),
        ('battery fault voltages', '26 V, reverse 14 V, 101 V load dump, 6 V crank', NE, 'circuit simulation belongs to RK-PWR', '', 'electronics/rk-pwr'),
        ('battery_fuse_a', f"{p['battery_fuse_a']} A", PART, f"T4000 {n(pwr['fuse']['T4000, 8 AWG']['share_of_rating_pct'])} %, T5000 {n(pwr['fuse']['T5000, 8 AWG']['share_of_rating_pct'])} % of the rating at 9.5 V, rule is 80 %", f"{n(80 - pwr['fuse']['T5000, 8 AWG']['share_of_rating_pct'], 1)} %", 'power.py'),
        ('battery_cable_awg', f"{p['battery_cable_awg']} AWG, 5 m", PART, f"drop {n(b5['drop_v'], 2)} V at 9.5 V; the DTP contact takes 10 to 14 AWG", '', 'power.py'),
        ('main_bus.max_w', f"{p['main_bus']['max_w']} W", PART, f"T5000 {n(rails['T5000']['main bus, 300 W']['value'])} W; with the near-field pair {n(rails['T5000']['main bus with two OS0-32 added']['value'])} W", f"{n(p['main_bus']['max_w'] - rails['T5000']['main bus, 300 W']['value'])} W, {n(p['main_bus']['max_w'] - rails['T5000']['main bus with two OS0-32 added']['value'])} W with the pair", 'power.py'),
        ('module_rail.continuous_a', f"{p['module_rail']['continuous_a']} A", MET, f"T5000 {n(rails['T5000']['module rail, 15.9 V']['value'], 1)} A", f"{n(p['module_rail']['continuous_a'] - rails['T5000']['module rail, 15.9 V']['value'], 1)} A", 'power.py'),
        ('module peak for 1 ms', 'T4000 200 W, T5000 330 W', OPEN, f"needs {n(pk['T4000']['rail_current_needed_a'], 1)} and {n(pk['T5000']['rail_current_needed_a'], 1)} A from a 9.5 A rail; {n(pk['T5000']['capacitance_mf']['14 V'], 1)} mF at the module for T5000", '', 'power.py'),
        ('camera_bus, standby, switched outputs', '5 A, 1 A, 2 A, 1 A, 2.5 A, 11 A', MET, f"highest share {n(max(v['share_pct'] for k, v in rails['T5000'].items() if 'main' not in k and 'module' not in k))} %, carrier output", '', 'power.py'),
        ('standby below 5 mA', '5 mA', NE, f"at 5 mA a 60 Ah battery loses 20 % in {n(pwr['standby_days']['kit at 5 mA'])} days; the current itself needs a circuit check", '', 'power.py'),
        ('budget_w and efficiency', 'as listed', PART, f"converter for RK-NET, RK-NAV and the drive has no efficiency in the spec, 0.90 used; window heaters of about {n(pwr['window_heaters']['total_w'])} W are missing", '', 'power.py'),
        ('time_sync lidar', f"{tb['lidar']['limit_us']} µs", MET, f"{n(tb['lidar']['sum_us'], 1)} µs", f"{n(tb['lidar']['margin_us'], 1)} µs", 'timing.py'),
        ('time_sync camera', f"{tb['camera']['limit_us']} µs", MET, f"{n(tb['camera']['sum_us'], 1)} µs for the trigger edge, after correcting {n(tb['camera']['constant_us'])} µs; the middle of the exposure can move by {n(ti['rolling_shutter']['midpoint_shift_ms'], 1)} ms", f"{n(tb['camera']['margin_us'], 1)} µs", 'timing.py'),
        ('time_sync radar', f"{n(tb['radar']['limit_us'])} µs", OPEN, f"estimate {n(tb['radar']['sum_us'])} µs, root sum square {n(tb['radar']['rss_us'])} µs, no vendor data", f"{n(tb['radar']['margin_us'])} µs", 'timing.py'),
        ('ambient 50 C, module', '75 C, 80 C plate', MET if all(now[BOTH][v]['met_at_50'] for v in VAR) else NOT, f"{n(now[BOTH]['T4000']['ttp_c'])} and {n(now[BOTH]['T5000']['ttp_c'])} C with both fans; one fan failed {n(now[ONE]['T4000']['ttp_c'])} and {n(now[ONE]['T5000']['ttp_c'])} C", f"{n(now[BOTH]['T4000']['margin_k'], 1)}, {n(now[BOTH]['T5000']['margin_k'], 1)} K", 'thermal.py'),
        ('ambient 50 C, module, fans off and standing', '75 C, 80 C plate', NOT, f"highest ambient {n(now[OFF]['T4000']['ambient_at_limit_c'])} and {n(now[OFF]['T5000']['ambient_at_limit_c'])} C; firmware must cut power", f"{n(now[OFF]['T4000']['margin_k'])}, {n(now[OFF]['T5000']['margin_k'])} K", 'thermal.py'),
        ('ambient 50 C, parts inside the box', 'no limit in the spec', NOT, f"box air {n(now[BOTH]['T4000']['box_air_c'])} and {n(now[BOTH]['T5000']['box_air_c'])} C, above the 70 C of a normal SSD; {n(rec[BOTH]['T4000']['box_air_c'])} and {n(rec[BOTH]['T5000']['box_air_c'])} C with the recommended changes", f"{n(70 - now[BOTH]['T5000']['box_air_c'])} K", 'thermal.py'),
        ('ambient -25 C', 'start and run', PART, f"fans must stay off when cold; the sink then settles at {n(th['cold_start_sink_c']['T4000'])} and {n(th['cold_start_sink_c']['T5000'])} C at full power. Cold start of each part not checked", '', 'thermal.py'),
        ('storage -40 to 70 C', '', NE, 'part list check', '', 'bill of materials'),
        ('solar 1,000 W/m²', '', MET, f"included; an aged skin costs {n(now[BOTH]['T5000']['margin_k'] - now['Both fans, aged skin']['T5000']['margin_k'], 1)} K", '', 'thermal.py'),
        ('compute_box IP67, IP6K9K; sensors IP67', '', NE, 'needs parts and a test', '', 'test plan'),
        ('braking 0.8 g, acceleration 0.5 g, lateral 0.5 g', f"safety {lo['safety_factor_yield']}", MET, f"frame stress {n(static, 1)} MPa or less, safety {n(240 / static)}; feet do not slip", '', 'structure.py'),
        ('wind at 130 and 160 km/h', f"safety {lo['safety_factor_yield']}", MET, f"drag {n(st['wind']['130']['drag_n'])} and {n(st['wind']['160']['drag_n'])} N, lift {n(st['wind']['130']['lift_n'])} and {n(st['wind']['160']['lift_n'])} N, coefficients assumed", '', 'structure.py'),
        ('random_vibration', 'ISO 16750-3 Test IV, 27.1 m/s²', PART, f"frame {n(dyn['frame on rigid bars, spec tube']['stress_3s_mpa'])} MPa at 3 sigma, safety {n(dyn['frame on rigid bars, spec tube']['safety_3s'], 1)}; the whole kit would put {n(dyn['kit on its crossbars']['total_force_3s_n'] / 1e3, 1)} kN into bars rated 65 kg", '', 'structure.py'),
        ('shock', '500 m/s², 6 ms, safety 3', NOT, f"frame {n(dyn['frame on rigid bars, spec tube']['stress_shock_mpa'])} MPa, safety {n(dyn['frame on rigid bars, spec tube']['safety_shock'], 1)}; with the 40 x 60 x 3 tube {n(dyn['frame on rigid bars, 40 x 60 x 3']['safety_shock'], 1)}. Suitable for the boxes, not for the whole kit", '', 'structure.py'),
        ('first_mode_min_hz', f"{lo['first_mode_min_hz']} Hz", PART, f"{n(f1(f'{SPECT}, 30 kg, spread 760'))} Hz at 760 mm, {n(f1(f'{SPECT}, 30 kg, spread 940'))} Hz at 940 mm", f"{n(f1(f'{SPECT}, 30 kg, spread 760') - 60)} Hz, {n(f1(f'{SPECT}, 30 kg, spread 940') - 60)} Hz", 'structure.py'),
        ('assembly_mode_min_hz', f"{lo['assembly_mode_min_hz']} Hz", MET, f"{n(st['assembly_modes']['30 kg'][0]['hz'])} Hz at 30 kg, {n(min(x[1] for x in st['assembly_mode_vs_bar_i_mm4']['30 kg']))} Hz with the softest bar", f"{n(st['assembly_modes']['30 kg'][0]['hz'] - 25)} Hz", 'structure.py'),
        ('thermal.ttp_to_ambient_target', f"{tt['T4000']}, {tt['T5000']} C/W", MET, f"{n(now[BOTH]['T4000']['r_ttp_to_ambient'], 3)} and {n(now[BOTH]['T5000']['r_ttp_to_ambient'], 3)} C/W", f"{n(tt['T4000'] - now[BOTH]['T4000']['r_ttp_to_ambient'], 2)}, {n(tt['T5000'] - now[BOTH]['T5000']['r_ttp_to_ambient'], 2)} C/W", 'thermal.py'),
        ('enclosure.mast.height_z', f"{spec['enclosure']['mast']['height_z']} mm", NOT, f"a mast that stands on the lid at 94 mm blocks the fins: margin {n(th['variants'][MASTK]['T4000']['margin_k'], 1)} and {n(th['variants'][MASTK]['T5000']['margin_k'], 1)} K. The CAD uses a bridge plate at 150 mm", '', 'thermal.py'),
        ('mast stiffness', 'part of first mode', MET, f"{n(st['mast']['first_mode_hz']['bridge plate 10 mm'])} Hz on a 10 mm bridge plate, tip moves {n(st['mast']['static']['tip_mm'], 2)} mm", f"{n(st['mast']['first_mode_hz']['bridge plate 10 mm'] - 60)} Hz", 'structure.py'),
        ('windows, vent, seal', '30 x 30 mm heated glass, PMF100585, 3 mm cord at 25 %', NE, 'heater power and its connector are missing in the spec', '', 'mechanical, test plan'),
        ('gnss_antennas, imu', 'baseline 1.0 m', MET, f"heading {n(cal['gnss']['heading_rms_deg'], 2)} deg rms, {n(cal['gnss']['lateral_error_m']['100'], 2)} m at 100 m; CAD baseline 0.94 m gives {n(cal['gnss']['cad_heading_rms_deg'], 2)} deg", '', 'calibration.py'),
        ('interfaces (pin tables)', '', NE, 'net list checks of the boards', '', 'electronics'),
    ]
    return table(['Requirement', 'Value', 'Result', 'Detail', 'Margin', 'Evidence'], [list(r) for r in rows], ['---', '---', '---', '---', '---', '---'])


MASTK = next(k for k in th['variants'] if k.startswith('mast foot'))
m_ = st['mass']
if 'did not exist' in m_['source']:
    MASS = (NE, 'no mass list yet; loads use 30 kg', '')
else:
    kg = m_['estimate_kg']
    MASS = (MET if kg <= spec['mass']['target_kg'] else PART if kg <= spec['mass']['limit_kg'] else NOT, f'{n(kg, 1)} kg from the CAD mass list; loads use 30 kg', f"{n(spec['mass']['target_kg'] - kg, 1)} kg to target, {n(spec['mass']['limit_kg'] - kg, 1)} kg to limit")

text = (c.HERE / 'README.template.md').read_text()
text = re.sub(r'\{\{(.+?)\}\}', lambda m: str(eval(m.group(1).strip(), globals())), text, flags=re.S)
text = re.sub(r'(\d) C\b(?!/)', r'\1 °C', text).replace('(C)', '(°C)')
bad = [w for w in ('\u2014', '\u2013', 'None', 'nan', '{{', '}}') if w in text]
if bad:
    sys.exit(f'report: unexpected text in README.md: {bad}')
missing = [f for f in re.findall(r'\]\((figures/[^)]+)\)', text) if not (c.HERE / f).exists()]
unused = [p.name for p in c.FIG.glob('*.png') if f'figures/{p.name}' not in text]
if missing or unused:
    sys.exit(f'report: missing figures {missing}, figures not used {unused}')
(c.HERE / 'README.md').write_text(text)
if __name__ == '__main__':
    comp = compliance()
    cnt = {k: comp.count(f'| {k} |') for k in (MET, PART, NOT, OPEN, NE)}
    print('report: README.md written, requirements ' + ', '.join(f'{v} {k.strip("*")}' for k, v in cnt.items()))
