"""Time synchronisation error budget, FSYNC generation, hold-over, latency from photon to message, spatial error."""
import json
import math

import numpy as np

import common as c
from common import plt

spec = c.load_spec()
BUD = spec['time_sync']['budget_us']
V = 130 / 3.6
cams = spec['sensors']['camera']['units']
cam = spec['sensors']['camera']['common']
data = json.loads((c.RES / 'data.json').read_text())
FPS, ROWS = cam['fps'], cam['resolution'][1]
out = {}

# ---------------------------------------------------------------- assumptions
F_TIM = 170e6                 # Hz, STM32G474 timer clock on RK-NAV
XTAL_PPM = 10.0               # ppm, crystal tolerance on RK-NAV (rk_nav.py)
XTAL_SLOPE = 0.05             # ppm/s, fast warm-up drift, assumed
PPS_RMS = 20e-9               # s, PPS to UTC, 20 ns rms (research G13, same class of receiver)
LINE_US = 20.8                # us, ISX031 line time at 30 fps: 1 / (30 * 1,600 lines), the 64 blanking lines are assumed
EXPOSURE_MS = (0.1, 11.0)     # ms, exposure span; 11 ms is what a 90 Hz LED lamp needs for one full period
LIDAR_HZ = 10


# ---------------------------------------------------------------- FSYNC made by a timer that is captured against PPS
def simulate_fsync(correct, seconds=40, spread=True, seed=1):
    """Error of every FSYNC edge against UTC, s. True crystal error = tolerance plus a warm-up ramp."""
    rng = np.random.default_rng(seed)
    n = np.arange(seconds + 1)
    ppm = lambda t: XTAL_PPM + XTAL_SLOPE * np.minimum(t, 20.0)
    dt = 1e-3
    grid = np.arange(0, seconds + 1, dt)
    count = np.concatenate(([0], np.cumsum(F_TIM * (1 + ppm(grid[:-1] + dt / 2) * 1e-6) * dt)))       # timer value over true time
    to_count = lambda t: np.interp(t, grid, count)
    to_time = lambda k: np.interp(k, count, grid)
    pps = np.floor(to_count(n + rng.normal(0, PPS_RMS, len(n)) + 1e-6)) - 170      # latched on the next lower tick, 1 us offset keeps t > 0
    t_out, e_out = [], []
    for s in range(3, seconds):
        per_s = (pps[s] - pps[s - 1]) if correct else F_TIM
        if correct:                                       # second order: add the slope of the last two intervals
            per_s += (pps[s] - pps[s - 1]) - (pps[s - 1] - pps[s - 2])
        for k in range(FPS):
            ticks = per_s * k / FPS
            ticks = round(ticks) if spread else k * round(per_s / FPS)
            t = to_time(pps[s] + ticks)
            t_out.append(s + k / FPS)
            e_out.append(t - (s + k / FPS))
    return np.array(t_out), np.array(e_out)


t_raw, e_raw = simulate_fsync(False)
t_cor, e_cor = simulate_fsync(True)
_, e_trunc = simulate_fsync(True, spread=False)
fsync = dict(tick_ns=1e9 / F_TIM, uncorrected_peak_us=float(np.abs(e_raw).max() * 1e6),
             corrected_rms_ns=float(e_cor.std() * 1e9), corrected_peak_ns=float(np.abs(e_cor).max() * 1e9),
             integer_reload_peak_ns=float(np.abs(e_trunc).max() * 1e9), pps_rms_ns=PPS_RMS * 1e9)
out['fsync'] = fsync

# ---------------------------------------------------------------- error budget, peak values in us
# (name, peak error in us, kind, basis). kind: known = constant and corrected in software, error = stays in the time stamp
_l = data['can']['modes']['FD 500 kbit/s and 2 Mbit/s']
FRAME_US = (_l['255']['list_ms'] - _l['128']['list_ms']) / 32 * 1e3          # 127 targets of 16 bytes are 32 frames
FS = 3 * fsync['corrected_rms_ns'] * 1e-3
CHAIN = {
    'lidar': [
        ('GNSS PPS against UTC', .06, 'error', '3 sigma of 20 ns rms (G13)'),
        ('Multiplexer, RS-422 driver, cable, receiver', .02, 'error', 'about 60 ns constant, 20 ns spread, estimate'),
        ('I210 time stamp and ts2phc servo', .025, 'error', '8 ns step, 5 to 25 ns reported (T08)'),
        ('PTP through the RK-NET switch', .2, 'error', 'estimate; needs the transparent clock of the switch'),
        ('Clock inside the lidar', 1.0, 'error', '1 us or better quoted for lidars of this class (T14)'),
        ('Column time stamp', .2, 'error', 'estimate, the firing time inside a column'),
    ],
    'camera': [
        ('GNSS PPS against UTC', .06, 'error', '3 sigma of 20 ns rms (G13)'),
        ('FSYNC timer on RK-NAV', FS, 'error', 'simulate_fsync, 3 sigma, rate corrected every second'),
        ('RS-422 and board buffers', .05, 'error', 'about 100 ns constant, 50 ns spread, estimate'),
        ('GMSL2 trigger forwarding', 15.0, 'known', '15 us in compensated mode, 7 ns skew (T11)'),
        ('Start of exposure waits for the next line', LINE_US, 'error', 'one line time, sensor behaviour assumed'),
        ('Camera trigger input to imager', 1.0, 'error', 'estimate'),
    ],
    'radar': [
        ('Host clock from PTP hardware clock', 5.0, 'error', 'phc2sys over PCIe, estimate'),
        ('CAN controller, SPI and interrupt', 1000.0, 'error', 'Linux interrupt and SPI queue, estimate'),
        ('First frame waits for the bus', FRAME_US, 'error', 'one 64 byte frame at 500 kbit/s and 2 Mbit/s, data.py'),
        ('Radar processing delay', 30000.0, 'known', 'constant part, must be measured, estimate'),
        ('Radar processing jitter', 2000.0, 'error', 'no public figure, must be measured, estimate'),
        ('Time inside the measurement burst', 2500.0, 'error', 'middle of the burst unknown, estimate'),
    ],
}
budget = {}
for s, rows in CHAIN.items():
    err = [r[1] for r in rows if r[2] == 'error']
    known = sum(r[1] for r in rows if r[2] == 'known')
    lim = BUD[f'{s}_to_utc']
    budget[s] = dict(limit_us=lim, sum_us=sum(err), rss_us=math.sqrt(sum(e * e for e in err)), constant_us=known,
                     sum_without_correction_us=sum(err) + known, margin_us=lim - sum(err),
                     meets=sum(err) <= lim, meets_without_correction=sum(err) + known <= lim,
                     chain=[dict(name=a, us=b, kind=k, basis=t) for a, b, k, t in rows])
out['budget'] = budget
out['ptp_without_transparent_clock_us'] = 1538 * 8 / 1e9 * 1e6          # wait behind one full frame at 1 Gbit/s
out['camera_if_350us_forwarding'] = dict(constant_us=350.0, rest_us=budget['camera']['sum_us'],
                                         note='a 350 us figure also appears in the deserializer datasheet excerpt; harmless when constant and measured')

# ---------------------------------------------------------------- rolling shutter and exposure
readout_ms = ROWS * LINE_US / 1e3
out['rolling_shutter'] = dict(line_us=LINE_US, readout_ms=readout_ms, travel_m_at_130=V * readout_ms / 1e3,
                              exposure_span_ms=EXPOSURE_MS, midpoint_shift_ms=(EXPOSURE_MS[1] - EXPOSURE_MS[0]) / 2,
                              midpoint_shift_travel_m=V * (EXPOSURE_MS[1] - EXPOSURE_MS[0]) / 2e3)

# ---------------------------------------------------------------- spatial error at 130 km/h
yaw = math.radians(30)        # rad/s, brisk turn: 30 deg/s
def spatial(us):
    t = us * 1e-6
    return dict(time_us=us, along_mm=V * t * 1e3, oncoming_mm=2 * V * t * 1e3, yaw_at_50m_mm=yaw * t * 50e3)


out['spatial'] = {k: spatial(v) for k, v in {
    'lidar budget': BUD['lidar_to_utc'], 'camera budget': BUD['camera_to_utc'], 'radar budget': BUD['radar_to_utc'],
    'lidar result': budget['lidar']['sum_us'], 'camera result': budget['camera']['sum_us'], 'radar result': budget['radar']['sum_us'],
    'one camera line': LINE_US, 'camera exposure midpoint unknown': (EXPOSURE_MS[1] - EXPOSURE_MS[0]) * 500,
    'camera readout, first to last row': readout_ms * 1e3, 'half a camera period': 1e6 / FPS / 2}.items()}

# ---------------------------------------------------------------- lidar rotation against the camera trigger
period = 1e3 / FPS
def misfit(phase, yaw_deg):
    """Time from the beam passing the camera axis to the nearest trigger, ms."""
    t = ((yaw_deg - phase) % 360) / 360 * 1e3 / LIDAR_HZ
    r = t % period
    return min(r, period - r)


mid = readout_ms / 2 * LIDAR_HZ * 360 / 1e3
out['lidar_phase'] = dict(lock_error_deg=.5, lock_error_us=.5 / 360 * 1e6 / LIDAR_HZ, phase_for_mid_readout_deg=mid,
                          misfit_ms_beam_forward_at_trigger={u['id']: misfit(0, u['rpy'][2]) for u in cams},
                          worst_possible_ms=period / 2, worst_travel_m=V * period / 2e3)

# ---------------------------------------------------------------- hold-over without GNSS
def holdover_time(limit_us, slope_ppm_per_k, k_per_min=.5):
    r = slope_ppm_per_k * k_per_min / 60 * 1e-6
    return math.sqrt(2 * limit_us * 1e-6 / r)


out['holdover_s'] = {n: {k: holdover_time(BUD[f'{k}_to_utc'], sl) for k in ('lidar', 'camera', 'radar')}
                     for n, sl in (('crystal on RK-NAV, 0.5 ppm/K', .5), ('TCXO, 0.05 ppm/K', .05))}

# ---------------------------------------------------------------- latency, ms
list_ms = data['can']['modes']['FD 500 kbit/s and 2 Mbit/s']
LAT = {   # stage: (typical, worst)
    'Camera': {'Exposure or scan': (EXPOSURE_MS[1] / 4, EXPOSURE_MS[1] / 2), 'Readout or transfer': (readout_ms, readout_ms),
               'Processing in the sensor': (1.0, period), 'Driver, copy, format': (3.0, 8.0), 'Message': (.5, 3.0)},
    'Lidar, full turn': {'Exposure or scan': (500 / LIDAR_HZ, 1000 / LIDAR_HZ), 'Readout or transfer': (.8, 1.6),
                         'Processing in the sensor': (1.0, 5.0), 'Driver, copy, format': (3.0, 8.0), 'Message': (.5, 3.0)},
    'Lidar, 36 deg slices': {'Exposure or scan': (50 / LIDAR_HZ, 100 / LIDAR_HZ), 'Readout or transfer': (.8, 1.6),
                             'Processing in the sensor': (1.0, 5.0), 'Driver, copy, format': (1.0, 3.0), 'Message': (.3, 2.0)},
    'Radar': {'Exposure or scan': (10.0, 20.0), 'Readout or transfer': (list_ms['64']['list_ms'], list_ms['255']['list_ms']),
              'Processing in the sensor': (30.0, 55.0), 'Driver, copy, format': (1.0, 3.0), 'Message': (.3, 2.0)},
}
latency = {}
for k, st in LAT.items():
    ty, wo = (sum(v[i] for v in st.values()) for i in (0, 1))
    latency[k] = dict(stages_ms=st, typical_ms=ty, worst_ms=wo, travel_typical_m=V * ty / 1e3, travel_worst_m=V * wo / 1e3)
PERCEPTION, PLANNING, ACTUATION = (30, 60), (20, 50), (250, 500)
wc = max(latency['Camera']['worst_ms'], latency['Lidar, full turn']['worst_ms'], latency['Radar']['worst_ms'])
out['latency'] = latency
out['reaction_chain'] = dict(perception_ms=PERCEPTION, planning_ms=PLANNING, brake_build_up_ms=ACTUATION, two_frames_to_confirm_ms=(33, 100),
                             typical_ms=latency['Camera']['typical_ms'] + PERCEPTION[0] + PLANNING[0] + ACTUATION[0] + 33,
                             worst_ms=wc + PERCEPTION[1] + PLANNING[1] + ACTUATION[1] + 100, used_in_coverage_ms=1000)
out['assumptions'] = dict(speed_kmh=130, timer_hz=F_TIM, crystal_ppm=XTAL_PPM, line_us=LINE_US, yaw_rate_deg_s=30, warmup_ppm_per_s=XTAL_SLOPE)

# ---------------------------------------------------------------- figures
fig, axs = plt.subplots(1, 2, figsize=(11, 4.1))
for ax, t, e, u, ttl in ((axs[0], t_raw, e_raw * 1e6, 'µs', 'Timer restarted by PPS, no rate correction'),
                         (axs[1], t_cor, e_cor * 1e9, 'ns', 'Rate taken from the last PPS intervals')):
    ax.plot(t, e, color=c.BLUE, lw=1.3 if u == 'µs' else 1.0)
    ax.set_title(ttl)
    ax.set_xlabel('Time (s)')
    ax.set_ylabel(f'FSYNC edge error against UTC ({u})')
    ax.set_xlim(t[0], t[-1])
c.refline(axs[0], 0, '', where=.01)
axs[0].set_ylim(-13, 1)
m = np.abs(e_cor * 1e9).max() * 1.35
axs[1].set_ylim(-m, m)
axs[1].text(.98, .96, f"rms {fsync['corrected_rms_ns']:.0f} ns", transform=axs[1].transAxes, ha='right', va='top', color=c.INK2)
axs[0].text(.98, .05, f"peak {fsync['uncorrected_peak_us']:.1f} µs", transform=axs[0].transAxes, ha='right', va='bottom', color=c.INK2)
c.save(fig, 'timing_fsync')

fig, ax = plt.subplots(figsize=(10, 7.2))
y, ticks, col = 0, [], dict(lidar=c.BLUE, camera=c.AQUA, radar=c.ORANGE)
for s in ('lidar', 'camera', 'radar'):
    b = budget[s]
    ax.text(.0035, y - .15, f"{s.capitalize()}: sum {b['sum_us']:,.{0 if b['sum_us'] > 100 else 1}f} µs, limit {b['limit_us']:,} µs", fontsize=11, fontweight='medium', va='center')
    y += 1
    y0 = y
    for r in b['chain']:
        k = r['kind'] == 'known'
        ax.plot([.003, r['us']], [y, y], color=col[s], lw=2, alpha=.35 if k else .8, zorder=2)
        ax.plot(r['us'], y, 'o', ms=8, mfc='white' if k else col[s], mec=col[s] if k else 'white', mew=1.6, zorder=3)
        ax.annotate(f"{r['us']:,.2g}" if r['us'] < 10 else f"{r['us']:,.0f}", (r['us'], y), xytext=(8, 0), textcoords='offset points', va='center', fontsize=9.5, zorder=5,
                    bbox=dict(fc='white', ec='none', pad=1.2))
        ticks.append((y, r['name']))
        y += 1
    ax.plot([b['limit_us']] * 2, [y0 - .5, y - .5], color=c.INK2, lw=1.4, ls=(0, (5, 3)))
    ax.text(b['limit_us'] * 1.15, y0 - .15, 'limit', fontsize=9, color=c.INK2, va='bottom')
    y += .6
ax.set_xscale('log')
ax.set_xlim(.003, 2e5)
ax.set_ylim(y - .4, -.8)
ax.set_yticks([t[0] for t in ticks], [t[1] for t in ticks])
ax.set_xticks([.01, .1, 1, 10, 100, 1e3, 1e4, 1e5], ['10 ns', '100 ns', '1 µs', '10 µs', '100 µs', '1 ms', '10 ms', '100 ms'])
ax.grid(axis='y', visible=False)
ax.plot([], [], 'o', ms=8, color=c.INK2, mec='white', label='stays in the time stamp')
ax.plot([], [], 'o', ms=8, mfc='white', mec=c.INK2, mew=1.6, label='constant, corrected in software')
fig.legend(loc='outside upper left', ncols=2)
ax.set_xlabel('Peak time error')
c.save(fig, 'timing_budget')

fig, ax = plt.subplots(figsize=(10, 4.6))
stages = list(LAT['Camera'])
cols = [c.BLUE, c.ORANGE, c.AQUA, c.YELLOW, c.PINK]
pos, lab = [], []
for i, (k, d) in enumerate(latency.items()):
    for j, nm in ((0, 'typical'), (1, 'worst')):
        yy = i * 2.6 + j * .95
        x = 0
        for st, cl in zip(stages, cols):
            w = d['stages_ms'][st][j]
            ax.barh(yy, w, left=x, height=.8, color=cl, edgecolor='white', lw=1.6, label=st if i == 0 and j == 0 else None)
            x += w
        ax.annotate(f'{x:.0f} ms, {V * x / 1e3:.1f} m', (x, yy), xytext=(6, 0), textcoords='offset points', va='center', fontsize=9.5)
        pos.append(yy)
        lab.append(f'{k}, {nm}')
ax.set_yticks(pos, lab)
ax.invert_yaxis()
ax.grid(axis='y', visible=False)
ax.set_xlim(0, 145)
ax.set_xlabel('Age of the data when the message is published (ms), and travel at 130 km/h')
fig.legend(loc='outside upper left', ncols=5, columnspacing=1.2, handlelength=1.1)
c.save(fig, 'timing_latency')

c.write_results('timing', out)
if __name__ == '__main__':
    print('timing: ' + ', '.join(f"{k} {v['sum_us']:,.4g} of {v['limit_us']:,} us" for k, v in budget.items())
          + f"; FSYNC rms {fsync['corrected_rms_ns']:.0f} ns, reaction chain {out['reaction_chain']['typical_ms']:.0f} to {out['reaction_chain']['worst_ms']:.0f} ms")
