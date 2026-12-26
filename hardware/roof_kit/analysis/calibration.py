"""Lever arms, heading, sky behind the lidar, GNSS outage, tolerance chain between lidar, IMU and cameras, thermal drift, reprojection error, seat on the car."""
import math

import numpy as np

import common as c
from common import plt

spec = c.load_spec()
S = spec['sensors']
lid, imu, ants = S['lidar']['units'][0], S['imu'], S['gnss_antennas']
cams, common = S['camera']['units'], S['camera']['common']
SUP = spec['pod']['lidar_support']
POST_X, POST_Y = (2 * max(p[i] for p in SUP['posts']) for i in (0, 1))                  # mm, post spacing
LID_Z, PLATE_Z = spec['pod']['lid_z'][1], SUP['plate_top_z']
POST_H = PLATE_Z - SUP['plate_t'] - LID_Z
BODY_H = spec['pod']['body_z'][1] - spec['pod']['body_z'][0]
rng = np.random.default_rng(7)
R2D, V, N = 180 / math.pi, 130 / 3.6, 200_000
out = {}

# ---------------------------------------------------------------- assumptions
TILT_1M = 0.25               # deg rms, pitch of the antenna line at 1 m antenna distance, open sky. Heading comes from the spec
VEL_RMS = 0.03               # m/s, GNSS velocity error across the direction of travel
GYRO = dict(resid=5.0, arw=0.025)                  # deg/h bias left after estimation (10 times the bias instability), deg/sqrt(h)
HEAD_START = 0.10            # deg, heading error of the filter when GNSS stops
WHEEL_SCALE = 0.003          # wheel speed scale error after calibration
ALPHA = 23.6e-6              # 1/K, aluminium
FAR = 1e9                    # mm, this step does not turn the part about this axis
CAM_AXIS_DEG = 0.5           # +/- deg, optical axis against the camera body
CAL = dict(angle_deg=0.05, pos_mm=5.0)             # result of a good calibration with targets, 1 sigma
GRAD_BODY_K = 20.0           # K between lid and floor of the body, taken high: cooling.json has less than half of it in every case with a running fan
GRAD_POST_K = 5.0            # K, front posts against rear posts
WARM_UP_K = 40.0             # K, calibration temperature to hot running
SEAT_MM, PAD_MM = 0.3, 0.3   # +/- mm, uneven seat of the front lugs on their two stops, uneven squeeze of the rubber pads
SIDE_MM = 0.2                # +/- mm, play of the left lug in its hook, comment of mounting.front_hooks in spec.yaml
HOOK_Y = 164.0               # mm between the two front lugs, contact_points_m in mechanical/pod/strength.json
PAD_Y, SEAT_X = 2.0 * spec['mounting']['rails']['y'], 0.85 * spec['envelope']['length_x']
COLLAR_R, COLLAR_Z0 = 66.0, 191.0      # mm, cooling rings of the lidar plate in mechanical/pod/top.py: radius, lower end
PHASE_Z = 10.4               # mm, where the antenna receives above the middle of its housing: 2 mm below its top, as in the CAD check
# (step, length in mm over which it acts about x (roll), y (pitch), z (yaw), tolerance +/- mm, height in mm)
CHAIN_LIDAR = [
    ('lidar base on the plate', (70, 70, 70), .05, PLATE_Z),
    ('post length', (POST_Y, POST_X, FAR), .05, PLATE_Z - SUP['plate_t']),
    ('holes for the posts in plate and lid', (FAR, FAR, math.hypot(POST_X, POST_Y)), .10, PLATE_Z - SUP['plate_t']),
    ('lid on the body', (260, 300, 300), .10, LID_Z),
]
CHAIN_CAM = [
    ('camera seat in the body', (40, 40, 40), .10, cams[0]['pos'][2]),
    ('camera in its holder', (20, 20, 20), .10, cams[0]['pos'][2]),
]
CHAIN_IMU = [
    ('IMU package on RK-NAV', (3, 2.5, 3), .015, imu['pos'][2]),
    ('RK-NAV on its standoffs', (50, 50, 50), .10, imu['pos'][2]),
    ('lidar base on the plate', (70, 70, 70), .05, PLATE_Z),
]

# ---------------------------------------------------------------- lever arms
p_l, p_i = np.array(lid['pos'], float), np.array(imu['pos'], float)
lever = {}
for u in [lid] + cams + S['radar']['units'] + ants + [imu]:
    p = np.array(u['pos'], float)
    lever[u['id']] = dict(from_imu_mm=(p - p_i), from_lidar_mm=(p - p_l), length_from_imu_mm=float(np.linalg.norm(p - p_i)), length_from_lidar_mm=float(np.linalg.norm(p - p_l)))
out['lever_arms'] = lever

# ---------------------------------------------------------------- heading
base = math.dist(ants[0]['pos'], ants[1]['pos']) / 1e3
HEAD = S['gnss']['heading_rms_deg']
course = lambda v_kmh: R2D * VEL_RMS / (np.asarray(v_kmh) / 3.6)
out['gnss'] = dict(antenna_distance_m=base, heading_rms_deg=HEAD, pitch_rms_deg=TILT_1M / base, lateral_error_m={str(d): d * math.tan(math.radians(HEAD)) for d in (50, 100, 150)}, antenna_1mm_deg=math.degrees(1e-3 / base),
                   course_rms_deg={str(v): float(course(v)) for v in (5, 10, 30, 50, 130)}, course_better_above_kmh=float(3.6 * R2D * VEL_RMS / HEAD), distance_for_0p15deg_m=HEAD * base / .15,
                   note='antennas in line with the car give heading and pitch, not roll')


def sky(ant, low=10.0):
    """Sky above an elevation that lidar and lidar plate hide from an antenna. Both are upright cylinders on the lidar axis. Returns a mask, elevations and weights."""
    el, az = np.radians(np.arange(low + .25, 90, .5)), np.radians(np.arange(-179.75, 180, .5))
    E, A = np.meshgrid(el, az, indexing='ij')
    x, z = ant['pos'][0], ant['pos'][2] + PHASE_Z
    b = x * np.cos(A)
    hidden = np.zeros(E.shape, bool)
    top = lid['pos'][2] - lid['body']['centre_above_base'] + lid['body']['height']
    for r, z0, z1 in ((lid['body']['diameter'] / 2, PLATE_Z, top), (COLLAR_R, COLLAR_Z0, PLATE_Z)):
        q = b * b - (x * x - r * r)
        s = np.sqrt(np.maximum(q, 0))
        hidden |= (q > 0) & (-b - s > 0) & (z + (-b - s) * np.tan(E) < z1) & (z + (-b + s) * np.tan(E) > z0)
    return hidden, np.degrees(el), np.cos(E)


share = lambda m: 100 * float((m * weight).sum() / weight.sum())
(m0, elev, weight), (m1, _, _) = sky(ants[0]), sky(ants[1])
out['sky'] = dict(above_deg=10, hidden_each_pct=share(m1), hidden_for_heading_pct=share(m0 | m1), highest_deg=float(elev[m1.any(1)].max()), width_at_30_deg=.5 * float(m1[np.argmin(abs(elev - 30))].sum()),
                  note='heading needs satellites that both antennas see. Upright cylinders, no reflections, dome ignored')


def outage(t, v):
    """Lateral and along-track error, m, 1 sigma, straight road, wheel speed and gyro only."""
    b, arw = GYRO['resid'] / 3600, GYRO['arw'] / 60                     # deg/s, deg/sqrt(s)
    return math.radians(1) * v * np.sqrt((HEAD_START * t) ** 2 + (b * t ** 2 / 2) ** 2 + arw ** 2 * t ** 3 / 3), WHEEL_SCALE * v * t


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


def stat(a, p):
    return dict(angle_1s_deg=a.std(0), angle_total_95_deg=float(np.percentile(np.linalg.norm(a, axis=1), 95)), pos_1s_mm=p.std(0), pos_total_95_mm=float(np.percentile(np.linalg.norm(p, axis=1), 95)))


al, pl = chain(CHAIN_LIDAR, lid['pos'][2])
ac, pc = chain(CHAIN_CAM, cams[0]['pos'][2], CAM_AXIS_DEG)
out['tolerance'] = mech = dict(lidar_to_camera=stat(al - ac, pl - pc), lidar_to_imu=stat(*chain(CHAIN_IMU, imu['pos'][2])), lidar_part=stat(al, pl), camera_part=stat(ac, pc))

# ---------------------------------------------------------------- drift after calibration
x_cam = max(abs(u['pos'][0]) for u in cams)
bend = math.degrees(ALPHA * GRAD_BODY_K / BODY_H * x_cam)
post = math.degrees(ALPHA * GRAD_POST_K * POST_H / POST_X)
out['drift'] = drift = dict(growth_mm=ALPHA * WARM_UP_K * x_cam, body_bend_deg=bend, post_tilt_deg=post, total_deg=math.hypot(bend, post))

# ---------------------------------------------------------------- pod taken off and put back
yaw, pitch, roll = (R2D * 2 * t / L for t, L in ((SEAT_MM, HOOK_Y), (PAD_MM, SEAT_X), (PAD_MM, PAD_Y)))
out['remount'] = dict(yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll, shift_mm=SIDE_MM, lug_distance_mm=HOOK_Y, lateral_at_100m_m=100 * math.tan(math.radians(yaw)), height_at_50m_m=50 * math.tan(math.radians(pitch)))

# ---------------------------------------------------------------- reprojection error of a lidar point in the image
W = common['resolution'][0]


def px_per_deg(cam):
    """Long range lens: pinhole at the centre. Wide lens: equidistant."""
    return W / cam['fov_h'] if cam['fov_h'] > 90 else (W / 2) / math.tan(math.radians(cam['fov_h'] / 2)) / R2D


def err_px(cam, d, ang_deg, pos_mm):
    return px_per_deg(cam) * np.hypot(ang_deg, np.degrees(pos_mm / 1e3 / d))


a_mech, p_mech = (float(np.sqrt((mech['lidar_to_camera'][k][1:] ** 2).mean())) for k in ('angle_1s_deg', 'pos_1s_mm'))
sets = {'as assembled': (a_mech, p_mech), 'calibrated': (CAL['angle_deg'], CAL['pos_mm']), 'calibrated, pod hot': (math.hypot(CAL['angle_deg'], drift['total_deg']), math.hypot(CAL['pos_mm'], drift['growth_mm']))}
dd = [5, 10, 20, 50, 100, 200]
out['reprojection_px'] = {u['id']: {k: {str(d): float(err_px(u, d, *v)) for d in dd} for k, v in sets.items()} for u in cams}
off = {u['id']: lever[u['id']]['length_from_lidar_mm'] for u in cams}
out['parallax'] = dict(camera_to_lidar_mm=off, angle_at_5m_deg=math.degrees(max(off.values()) / 5e3))
out['lidar_imu_effect_m_at_100m'] = dict(as_assembled=100 * math.tan(math.radians(float(mech['lidar_to_imu']['angle_1s_deg'].max()))), calibrated=100 * math.tan(math.radians(CAL['angle_deg'])))
rows = lambda q: [dict(step=r[0], act_length_mm=[None if v == FAR else v for v in r[1]], tolerance_mm=r[2]) for r in q]
out['assumptions'] = dict(calibration=CAL, gyro=GYRO, start_heading_deg=HEAD_START, wheel_scale=WHEEL_SCALE, velocity_rms_m_s=VEL_RMS, gradient_body_k=GRAD_BODY_K, gradient_posts_k=GRAD_POST_K, camera_axis_deg=CAM_AXIS_DEG,
                          seat_mm=SEAT_MM, side_play_mm=SIDE_MM, pad_mm=PAD_MM, samples=N, chain_lidar=rows(CHAIN_LIDAR), chain_camera=rows(CHAIN_CAM), chain_imu=rows(CHAIN_IMU))

# ---------------------------------------------------------------- figures
fig, axs = plt.subplots(1, 2, figsize=(10.4, 4.1))
ax = axs[0]
v = np.linspace(2, 130, 400)
ax.plot(v, course(v), color=c.BLUE, label='direction of travel from GNSS speed')
ax.plot([0, 130], [HEAD, HEAD], color=c.ORANGE, label=f'two antennas, {base * 1e3:.0f} mm apart')
x = out['gnss']['course_better_above_kmh']
ax.plot(x, HEAD, 'o', ms=8, color=c.INK2, mec='white', mew=1.6, zorder=4)
ax.annotate(f'{x:.0f} km/h', (x, HEAD), xytext=(8, 7), textcoords='offset points', fontsize=9.5)
ax.set_xlim(0, 130)
ax.set_ylim(0, 1.5)
ax.set_xlabel('Speed (km/h)')
ax.set_ylabel('Heading error (degrees rms)')
ax.set_title('Heading, open sky')
ax.legend(loc='upper right')
ax = axs[1]
t = np.linspace(0, 60, 200)
for v, col in ((130, c.BLUE), (50, c.ORANGE)):
    la, _ = outage(t, v / 3.6)
    ax.plot(t, la, color=col, label=f'{v} km/h')
    ax.annotate(f'{la[-1]:.1f} m', (60, la[-1]), xytext=(5, 0), textcoords='offset points', va='center', fontsize=9.5)
c.refline(ax, .3, '0.3 m, keep the lane', where=.99, ha='right')
ax.set_xlim(0, 68)
ax.set_ylim(0, None)
ax.legend(loc='upper left')
ax.set_xlabel('Time without GNSS (s)')
ax.set_ylabel('Lateral error, 1 sigma (m)')
ax.set_title('Gyro and wheel speed only')
c.save(fig, 'calibration_gnss')

c.write_results('calibration', out)
if __name__ == '__main__':
    print(f"calibration: heading {HEAD:.2f} deg rms at {base * 1e3:.0f} mm, lidar to camera as assembled {a_mech:.2f} deg and {p_mech:.2f} mm (1 sigma), long range camera at 100 m {err_px(cams[1], 100, *sets['as assembled']):.0f} px, "
          f"calibrated {err_px(cams[1], 100, *sets['calibrated']):.1f} px, drift {drift['total_deg']:.3f} deg")
