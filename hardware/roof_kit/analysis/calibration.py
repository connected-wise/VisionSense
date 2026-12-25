"""Lever arms, GNSS heading, GNSS outage, tolerance chain between lidar, IMU and cameras, thermal drift, reprojection error."""
import math

import numpy as np

import common as c
from common import plt

spec = c.load_spec()
S = spec['sensors']
lid = S['lidar']['units'][0]
imu = S['imu']
cams = S['camera']['units']
common = S['camera']['common']
ants = S['gnss_antennas']
rng = np.random.default_rng(7)
R2D = 180 / math.pi
V = 130 / 3.6
out = {}

# ---------------------------------------------------------------- assumptions
HEAD_1M = 0.15               # deg rms at 1 m baseline, open sky (research G02)
ROLL_1M = 0.25               # deg rms, angle about the axis normal to the baseline (research G02)
KIT_L = float(spec['envelope']['length_x'])
CAD_BASELINE = 0.94          # m, antenna spacing in mechanical/cad/params.py on 2026-12-23
GYRO = dict(bias=0.5, resid=5.0, arw=0.025)        # deg/h bias instability, deg/h residual bias after estimation (assumed 10 times), deg/sqrt(h) (I01)
WHEEL_SCALE = 0.003          # wheel speed scale error after calibration, assumed
ALPHA = 23.6e-6              # 1/K, aluminium
N = 200_000

# (name, base length over which it acts in mm: about x (roll), about y (pitch), about z (yaw), form or position tolerance +/- mm, height z)
CHAIN_LIDAR = [
    ('lidar base on its adapter plate', (70, 70, 70), .05, 313),
    ('mast top flange against mast foot', (100, 100, 100), .10, 313),
    ('mast foot on the bridge plate, 2 dowels', (140, 140, 140), .05, 150),
    ('bridge plate on the box posts', (362, 156, 362), .20, 140),
    ('box brackets on the cross members', (260, 392, 392), .30, 40),
]
CHAIN_CAM = [
    ('bolted frame, squareness and twist', (760, 760, 760), .50, 32),
    ('camera bracket on the frame', (40, 40, 40), .15, 60),
    ('camera body in its bracket', (20, 20, 20), .10, 84),
]
CAM_AXIS_DEG = 0.5           # +/- deg, optical axis against the camera body, assumed
CHAIN_IMU = [
    ('IMU package on RK-NAV', (12, 12, 12), .05, 262),
    ('RK-NAV board on its bosses', (50, 50, 50), .10, 262),
    ('mast boss to lidar plate', (60, 60, 60), .10, 300),
    ('lidar base on its adapter plate', (70, 70, 70), .05, 313),
]
CAL = dict(angle_deg=0.05, pos_mm=5.0)             # result of a good target-based calibration, assumed, 1 sigma
GRADIENT_K = 5.0             # K, top to bottom of the 40 mm longerons, assumed


# ---------------------------------------------------------------- lever arms
def rot(rpy):
    """Body to kit rotation. Pitch is written as elevation in spec.yaml, so it turns about -y."""
    r, p, y = (math.radians(v) for v in rpy)
    p = -p
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


allsens = [lid] + cams + S['radar']['units'] + ants + [imu]
p_l, p_i = np.array(lid['pos'], float), np.array(imu['pos'], float)
lever = {}
for u in allsens:
    p = np.array(u['pos'], float)
    lever[u['id']] = dict(from_imu_mm=(p - p_i), from_lidar_mm=(p - p_l), length_from_imu_mm=float(np.linalg.norm(p - p_i)), yaw_deg=u.get('rpy', [0, 0, 0])[2],
                          elevation_deg=u.get('rpy', [0, 0, 0])[1])
out['lever_arms'] = lever
out['lever_effect_of_0p1deg_mm'] = {k: v['length_from_imu_mm'] * .1 / R2D for k, v in lever.items()}

# ---------------------------------------------------------------- GNSS heading
base = math.dist(ants[0]['pos'], ants[1]['pos']) / 1e3
def sig(b):
    return HEAD_1M / b


out['gnss'] = dict(baseline_m=base, heading_rms_deg=sig(base), roll_rms_deg=ROLL_1M / base, cad_baseline_m=CAD_BASELINE, cad_heading_rms_deg=sig(CAD_BASELINE),
                   lateral_error_m={str(d): d * math.tan(math.radians(sig(base))) for d in (50, 100, 150)},
                   lateral_error_cad_m={str(d): d * math.tan(math.radians(sig(CAD_BASELINE))) for d in (50, 100, 150)},
                   antenna_1mm_deg=math.degrees(1e-3 / base), note='a baseline along y gives heading and roll, not pitch')

# ---------------------------------------------------------------- outage: wheel speed plus gyro
def outage(t, v, h0=HEAD_1M / 2):
    """Lateral and along-track error, m, 1 sigma, straight road. h0: heading error of the filter at the start, deg."""
    b = GYRO['resid'] / 3600                         # deg/s
    arw = GYRO['arw'] / 60                           # deg/sqrt(s)
    lat = math.radians(1) * v * np.sqrt((h0 * t) ** 2 + (b * t ** 2 / 2) ** 2 + arw ** 2 * t ** 3 / 3)
    return lat, WHEEL_SCALE * v * t


out['outage_m'] = {f'{v} km/h': {f'{t} s': dict(zip(('lateral', 'along'), outage(t, v / 3.6))) for t in (5, 10, 30, 60)} for v in (50, 130)}


# ---------------------------------------------------------------- tolerance chains
def chain(rows, z_end, extra_deg=0.0):
    """Monte Carlo of small rotations and shifts. Returns (n, 3) angles in deg and (n, 3) shifts in mm at height z_end."""
    ang, pos = np.zeros((N, 3)), np.zeros((N, 3))
    for _, L, tol, z in rows:
        a = (rng.uniform(-tol, tol, (N, 3)) - rng.uniform(-tol, tol, (N, 3))) / np.array(L)      # difference of two contact points
        ang += a
        pos += rng.uniform(-tol, tol, (N, 3))
        pos[:, 0] += a[:, 1] * (z_end - z)
        pos[:, 1] -= a[:, 0] * (z_end - z)
    ang = ang * R2D
    if extra_deg:
        ang += rng.uniform(-extra_deg, extra_deg, (N, 3))
    return ang, pos


al, pl = chain(CHAIN_LIDAR, lid['pos'][2])
ac, pc = chain(CHAIN_CAM, 84, CAM_AXIS_DEG)
ai, pi_ = chain(CHAIN_IMU, imu['pos'][2])
def stat(a, p):
    return dict(angle_1s_deg=a.std(0), angle_total_95_deg=float(np.percentile(np.linalg.norm(a, axis=1), 95)), pos_1s_mm=p.std(0),
                pos_total_95_mm=float(np.percentile(np.linalg.norm(p, axis=1), 95)))


mech = dict(lidar_to_camera=stat(al - ac, pl - pc), lidar_to_imu=stat(ai, pi_), lidar_part=stat(al, pl), camera_part=stat(ac, pc))
out['tolerance'] = mech

# ---------------------------------------------------------------- drift after calibration
slope = ALPHA * GRADIENT_K / .040 * .53              # rad, slope of a longeron at the camera, 0.53 m from the middle
mast = ALPHA * 10 / .100 * .163                      # rad, sun on one side of the mast, 10 K across 100 mm
drift = dict(growth_mm_at_530_for_40k=ALPHA * 40 * 530, growth_mm_full_length_for_75k=ALPHA * 75 * KIT_L,
             longeron_bend_deg=math.degrees(slope), gradient_k=GRADIENT_K, mast_bend_deg=math.degrees(mast), total_deg=math.degrees(math.hypot(slope, mast)))
out['drift'] = drift

# ---------------------------------------------------------------- reprojection error of a lidar point in the image
W = common['resolution'][0]
def px_per_deg(cam):
    """Tele and 60 degree lenses: pinhole at the centre. Wide lenses: equidistant fisheye."""
    return W / cam['fov_h'] if cam['fov_h'] > 90 else (W / 2) / math.tan(math.radians(cam['fov_h'] / 2)) / R2D


def err_px(cam, d, ang_deg, pos_mm):
    k = px_per_deg(cam)
    return k * np.hypot(ang_deg, np.degrees(pos_mm / 1e3 / d))


a_mech = float(np.sqrt((mech['lidar_to_camera']['angle_1s_deg'][1:] ** 2).mean()))
p_mech = float(np.sqrt((mech['lidar_to_camera']['pos_1s_mm'][1:] ** 2).mean()))
sets = {'as assembled': (a_mech, p_mech), 'calibrated': (CAL['angle_deg'], CAL['pos_mm']),
        'calibrated, then sun on the kit': (math.hypot(CAL['angle_deg'], drift['total_deg']), math.hypot(CAL['pos_mm'], drift['growth_mm_at_530_for_40k']))}
dd = [5, 10, 20, 50, 100, 200]
out['reprojection_px'] = {u['id']: {k: {str(d): float(err_px(u, d, *v)) for d in dd} for k, v in sets.items()} for u in cams}
out['px_per_deg'] = {u['id']: px_per_deg(u) for u in cams}
out['lidar_imu_effect_m_at_100m'] = dict(as_assembled=100 * math.tan(math.radians(float(mech['lidar_to_imu']['angle_1s_deg'].max()))), calibrated=100 * math.tan(math.radians(.05)))
out['assumptions'] = dict(calibration=CAL, gyro=GYRO, wheel_scale=WHEEL_SCALE, gradient_k=GRADIENT_K, camera_axis_deg=CAM_AXIS_DEG, samples=N,
                          chain_lidar=[(r[0], r[1], r[2]) for r in CHAIN_LIDAR], chain_camera=[(r[0], r[1], r[2]) for r in CHAIN_CAM],
                          chain_imu=[(r[0], r[1], r[2]) for r in CHAIN_IMU])

# ---------------------------------------------------------------- figures
fig, axs = plt.subplots(1, 2, figsize=(11, 4.3))
d = np.linspace(4, 200, 300)
for ax, i in ((axs[0], 0), (axs[1], 1)):
    u = cams[i]
    for (k, v), col in zip(sets.items(), (c.BLUE, c.ORANGE, c.AQUA)):
        y = err_px(u, d, *v)
        ax.plot(d, y, color=col, label=k)
        ax.annotate(f'{y[-1]:.0f} px' if y[-1] >= 3 else f'{y[-1]:.1f} px', (d[-1], y[-1]), xytext=(5, 0), textcoords='offset points', va='center', fontsize=9.5)
    ax.set_title(f"{u['id']}, {u['role']}, {u['fov_h']} deg")
    ax.set_xlabel('Distance (m)')
    ax.set_xlim(0, 222)
    ax.set_ylim(0, None)
axs[0].set_ylabel('Lidar point offset in the image, 1 sigma (px)')
fig.legend(*axs[0].get_legend_handles_labels(), loc='outside upper left', ncols=3)
c.save(fig, 'calibration_reprojection')

fig, axs = plt.subplots(1, 2, figsize=(11, 4.1))
ax = axs[0]
b = np.linspace(.4, 1.4, 200)
ax.plot(b, sig(b), color=c.BLUE)
for x, t, off, ha in ((base, f'spec {base:.2f} m: {sig(base):.2f} deg', (10, 12), 'left'), (CAD_BASELINE, f'CAD {CAD_BASELINE:.2f} m: {sig(CAD_BASELINE):.2f} deg', (-10, -20), 'right')):
    ax.plot(x, sig(x), 'o', ms=9, color=c.ORANGE, mec='white', mew=1.6, zorder=4)
    ax.annotate(t, (x, sig(x)), xytext=off, textcoords='offset points', ha=ha, fontsize=9.5)
ax.set_ylim(0, .4)
ax.set_xlabel('Distance between the GNSS antennas (m)')
ax.set_ylabel('Heading error (deg rms)')
ax.set_title('GNSS heading, open sky')
ax = axs[1]
t = np.linspace(0, 60, 200)
for v, col in ((130, c.BLUE), (50, c.ORANGE)):
    la, _ = outage(t, v / 3.6)
    ax.plot(t, la, color=col, label=f'{v} km/h')
    ax.annotate(f'{la[-1]:.1f} m', (60, la[-1]), xytext=(5, 0), textcoords='offset points', va='center', fontsize=9.5)
c.refline(ax, .3, '0.3 m, keep the lane', where=.99, ha='right')
ax.set_xlim(0, 67)
ax.set_ylim(0, None)
ax.legend(loc='upper left')
ax.set_xlabel('Time without GNSS (s)')
ax.set_ylabel('Lateral error, 1 sigma (m)')
ax.set_title('Gyro and wheel speed only')
c.save(fig, 'calibration_gnss')

c.write_results('calibration', out)
if __name__ == '__main__':
    m = mech['lidar_to_camera']
    print(f"calibration: heading {sig(base):.2f} deg rms, lidar to camera as assembled {a_mech:.2f} deg and {p_mech:.2f} mm (1 sigma), tele error {err_px(cams[1], 100, *sets['as assembled']):.0f} px, calibrated {err_px(cams[1], 100, *sets['calibrated']):.1f} px")
