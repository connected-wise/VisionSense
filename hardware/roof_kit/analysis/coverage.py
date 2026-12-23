"""Field of view and ground coverage of the RK1 sensors on the reference SUV.

Method: the car, the kit skin and the GNSS antennas are convex bodies. Every ground (or target-height) grid point is
tested for every sensor: inside the field of view, inside the range, and no body between sensor and point.
Ground frame: x forward, y left, z up, origin on the road below the kit origin. Metres and degrees.
"""
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Polygon, Wedge
from scipy.spatial import ConvexHull

import common as c
from common import plt

# ---- assumptions that are not in spec.yaml
CAR = dict(                      # generic SUV body, m, x measured from the front bumper
    hood_front_z=0.95, belt_z=1.05, sill_z=0.25, windshield_base_x=0.95, rear_glass_base_x=4.45, belt_width=1.86)
SKIN = dict(edge_z=112, plateau_z=155, plateau=(320, 340), chamfer_r=717)   # kit skin, mm in kit frame
PED = dict(h=1.7, w=0.5)
CARBACK = dict(h=1.5, w=1.8)
PX_DETECT = 40                   # image height in pixels for a dependable pedestrian or car detection, assumed
PTS_DETECT = 10                  # lidar points in one scan for a dependable pedestrian detection, assumed
T_SYS, T_HUMAN = 1.0, 1.5        # s, reaction time: automated stack including brake build-up, safety driver
DECEL = {'dry': 7.0, 'wet': 4.5} # m/s2, full braking on a good tyre
RADAR169_USRR_FOV_V = 28        # corner radar in ultra-short range mode, from the note in spec.yaml

spec = c.load_spec()
veh = spec['frame']['reference_vehicle']
H0 = c.kit_height(spec)
FB = veh['kit_origin_from_front_bumper'] / 1000       # front bumper at x = +FB
LEN, WID = veh['length'] / 1000, veh['width'] / 1000
COL = {'lidar': c.BLUE, 'radar': c.ORANGE, 'camera': c.AQUA}


class Body:
    def __init__(self, pts):
        eq = ConvexHull(np.asarray(pts, float)).equations
        eq = np.unique(np.round(eq, 7), axis=0)
        self.n, self.d = eq[:, :3], eq[:, 3]

    def blocks(self, s, p):
        """True where the segment from s to points p (N,3) passes through the body."""
        v = p - s
        num = -(self.n @ s + self.d)                  # (F,)
        den = v @ self.n.T                            # (N,F)
        with np.errstate(divide='ignore', invalid='ignore'):
            t = num / den
        t0 = np.where(den < 0, t, -np.inf).max(1)
        t1 = np.where(den > 0, t, np.inf).min(1)
        miss = ((den == 0) & (num < 0)).any(1)
        t0 = np.maximum(t0, 0)
        return ~miss & (t0 < t1 - 1e-9) & (t0 < 1 - 1e-6)


def prism(poly0, z0, poly1, z1):
    return [(x, y, z0) for x, y in poly0] + [(x, y, z1) for x, y in poly1]


def rect(x0, x1, w):
    return [(x0, -w / 2), (x1, -w / 2), (x1, w / 2), (x0, w / 2)]


def X(from_bumper):
    return FB - from_bumper


roof_x0 = X(veh['windshield_top_from_front_bumper'] / 1000)
roof_x1 = roof_x0 - veh['roof_length'] / 1000
roof_z = veh['height_roof'] / 1000
lower = Body([(FB, s * WID / 2, z) for s in (-1, 1) for z in (CAR['sill_z'], CAR['hood_front_z'])]
             + [(X(LEN), s * WID / 2, z) for s in (-1, 1) for z in (CAR['sill_z'], CAR['belt_z'])]
             + [(X(CAR['windshield_base_x']), s * WID / 2, CAR['belt_z']) for s in (-1, 1)])
upper = Body(prism(rect(X(CAR['windshield_base_x']), X(CAR['rear_glass_base_x']), CAR['belt_width']), CAR['belt_z'],
                   rect(roof_x0, roof_x1, veh['roof_width_at_bars'] / 1000), roof_z))
car_bodies = [lower, upper]

env = spec['envelope']
hx, hy, ch = env['length_x'] / 2, env['width_y'] / 2, SKIN['chamfer_r'] * np.sqrt(2)
skin_poly = [(sx * a / 1000, sy * b / 1000) for sx in (-1, 1) for sy in (-1, 1) for a, b in ((hx, ch - hx), (ch - hy, hy))]
kz = lambda mm: H0 + mm / 1000
skin = Body([(x, y, kz(z)) for x, y in skin_poly for z in (env['skin_bottom_z'], SKIN['edge_z'])]
            + [(x / 1000 - 0.02, y / 1000, kz(SKIN['plateau_z'])) for x in (-160, 160) for y in (-170, 170)])
ants = []
for a in spec['sensors']['gnss_antennas']:
    p, s = np.array(a['pos']) / 1000, np.array(a['size']) / 2000
    ants.append(Body([(p[0] + i * s[0], p[1] + j * s[1], H0 + p[2] + k * s[2]) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]))
kit_bodies = [skin] + ants


class Sensor:
    def __init__(self, sid, kind, pos, rpy, fov_h, fov_v, rng, bodies, tilt_axis=None):
        self.id, self.kind, self.fov_h, self.fov_v, self.rng, self.bodies = sid, kind, fov_h, fov_v, rng, bodies
        self.pos = np.array([pos[0], pos[1], 0.0]) / 1000 + [0, 0, H0 + pos[2] / 1000]
        e, y = np.radians(rpy[1]), np.radians(rpy[2])
        self.yaw, self.el = rpy[2], rpy[1]
        self.f = np.array([np.cos(e) * np.cos(y), np.cos(e) * np.sin(y), np.sin(e)])
        self.l = np.array([-np.sin(y), np.cos(y), 0.0])
        self.u = np.cross(self.f, self.l)
        self.axis = tilt_axis          # spin axis of a tilted lidar

    def infov(self, p):
        v = p - self.pos
        r = np.linalg.norm(v, axis=1)
        if self.axis is not None:
            a = np.degrees(np.arcsin(np.clip(v @ self.axis / r, -1, 1)))
            return (a >= self.fov_v[0]) & (a <= self.fov_v[1]) & (r <= self.rng)
        cx, cy, cz = v @ self.f, v @ self.l, v @ self.u
        if self.kind == 'lidar':
            el = np.degrees(np.arcsin(cz / r))
            return (el >= self.fov_v[0]) & (el <= self.fov_v[1]) & (r <= self.rng)
        if self.kind == 'camera':      # equidistant (f-theta) lens, matches the stated 118 x 92 degree pair on a 5:4 imager
            th = np.degrees(np.arccos(np.clip(cx / r, -1, 1)))
            ph = np.arctan2(cz, cy)
            return (np.abs(th * np.cos(ph)) <= self.fov_h / 2) & (np.abs(th * np.sin(ph)) <= self.fov_v / 2) & (r <= self.rng)
        az = np.degrees(np.arctan2(cy, cx))
        el = np.degrees(np.arcsin(cz / r))
        return (np.abs(az) <= self.fov_h / 2) & (np.abs(el) <= self.fov_v / 2) & (r <= self.rng)

    def sees(self, p):
        ok = self.infov(p)
        idx = np.flatnonzero(ok)
        for b in self.bodies:
            if len(idx):
                idx = idx[~b.blocks(self.pos, p[idx])]
        out = np.zeros(len(p), bool)
        out[idx] = True
        return out


S = spec['sensors']
L0 = S['lidar']['units'][0]
sensors = [Sensor(L0['id'], 'lidar', L0['pos'], L0['rpy'], 360, L0['fov_v'], L0['range_10pct_m'], car_bodies + kit_bodies)]
for r in S['radar']['units']:
    sensors.append(Sensor(r['id'], 'radar', r['pos'], r['rpy'], r['fov_h'], r['fov_v'], r['range_m'], car_bodies))
CAM_RNG = 300.0
for m in S['camera']['units']:
    sensors.append(Sensor(m['id'], 'camera', m['pos'], m['rpy'], m['fov_h'], m['fov_v'], CAM_RNG, car_bodies))
by = {s.id: s for s in sensors}

# options evaluated beside the base kit
s45 = np.sqrt(0.5)
opt_lidar = [Sensor(f'L{i + 1}', 'lidar', (0, sgn * 590, 150), (0, 0, 0), 360, (-45, 45), 35.0, car_bodies + [skin],
                    tilt_axis=np.array([0, sgn * s45, s45])) for i, sgn in enumerate((1, -1))]
opt_cams = {'rear_wide_on_kit': Sensor('C7', 'camera', (-528, -120, 84), (0, -20, 180), 118, 92, CAM_RNG, car_bodies),
            'rear_wide_on_tailgate': Sensor('C7', 'camera', (-1000 * (LEN - FB) - 60, 0, 1000 - 1000 * H0), (0, -20, 180), 118, 92, CAM_RNG, car_bodies)}

out = {'assumptions': {'car_body_m': CAR, 'kit_skin_mm': SKIN, 'px_detect': PX_DETECT, 'pts_detect': PTS_DETECT,
                       't_system_s': T_SYS, 't_driver_s': T_HUMAN, 'decel': DECEL},
       'heights_m': {'lidar': by['L0'].pos[2], 'radar': by['R0'].pos[2], 'camera': by['C0'].pos[2]}}

# ---------------------------------------------------------------- near field grids
HALF, STEP = 15.0, 0.05
ax1 = np.arange(-HALF, HALF + STEP / 2, STEP)
GX, GY = np.meshgrid(ax1, ax1)
dx = np.maximum(np.maximum(X(LEN) - GX, GX - FB), 0)
dy = np.maximum(np.abs(GY) - WID / 2, 0)
dist = np.hypot(dx, dy)
under = dist == 0


def seen_map(sens, z):
    p = np.column_stack([GX.ravel(), GY.ravel(), np.full(GX.size, z)])
    return {s.id: s.sees(p).reshape(GX.shape) for s in sens}


def union(maps, ids):
    m = np.zeros(GX.shape, bool)
    for i in ids:
        m |= maps[i]
    return m


ids = {k: [s.id for s in sensors if s.kind == k] for k in COL}
ids['all'] = [s.id for s in sensors]


def metrics(mask):
    """Unseen area and nearest seen point in the four directions."""
    m = {}
    for d in (2, 5, 10):
        ring = (dist > 0) & (dist <= d)
        m[f'unseen_pct_within_{d}m'] = 100 * (~mask & ring).sum() / ring.sum()
        m[f'unseen_m2_within_{d}m'] = (~mask & ring).sum() * STEP ** 2
    mid = np.argmin(np.abs(ax1))
    for nm, vals, dd in (('front', mask[mid], np.where(ax1 > FB, ax1 - FB, np.nan)),
                         ('rear', mask[mid], np.where(ax1 < X(LEN), X(LEN) - ax1, np.nan)),
                         ('left', mask[:, mid], np.where(ax1 > WID / 2, ax1 - WID / 2, np.nan)),
                         ('right', mask[:, mid], np.where(ax1 < -WID / 2, -ax1 - WID / 2, np.nan))):
        ok = vals & np.isfinite(dd)
        m[f'first_seen_{nm}_m'] = float(np.nanmin(dd[ok])) if ok.any() else None
    return m


LEVELS = {'ground': 0.0, 'object_0.5m': 0.5, 'object_1.0m': 1.0}
near = {}
maps0 = None
for nm, z in LEVELS.items():
    mp = seen_map(sensors, z)
    if z == 0:
        maps0 = mp
    near[nm] = {k: metrics(union(mp, ids[k])) for k in ('lidar', 'radar', 'camera', 'all')}
    lc = union(mp, ids['lidar'] + ids['camera'])
    near[nm]['lidar_and_camera_together'] = metrics(union(mp, ids['lidar']) & union(mp, ids['camera']))
    ol = seen_map(opt_lidar, z)
    oc = {k: v.sees(np.column_stack([GX.ravel(), GY.ravel(), np.full(GX.size, z)])).reshape(GX.shape) for k, v in opt_cams.items()}
    for k, v in oc.items():
        near[nm]['camera_plus_' + k] = metrics(union(mp, ids['camera']) | v)
    near[nm]['lidar_plus_near_pair'] = metrics(union(mp, ids['lidar']) | ol['L1'] | ol['L2'])
    near[nm]['all_plus_options'] = metrics(union(mp, ids['all']) | oc['rear_wide_on_tailgate'] | ol['L1'] | ol['L2'])
out['near_field'] = near
# corner radars in ultra-short range mode
alt = [by['R0']] + [Sensor(r['id'], 'radar', r['pos'], r['rpy'], r['fov_h'], RADAR169_USRR_FOV_V, r['range_m'], car_bodies)
                    for r in S['radar']['units'] if r['id'] != 'R0']
out['radar_ultra_short_mode'] = {lv: metrics(union(seen_map(alt, z), ids['radar'])) for lv, z in LEVELS.items()}


def draw_car(ax, z=5):
    ax.add_patch(Polygon([(FB, .7), (FB - .25, WID / 2), (X(LEN) + .15, WID / 2), (X(LEN), .75), (X(LEN), -.75),
                          (X(LEN) + .15, -WID / 2), (FB - .25, -WID / 2), (FB, -.7)], closed=True, fc='#ffffff', ec='#9a9a9a', lw=1, zorder=z))
    rw = veh['roof_width_at_bars'] / 2000
    ax.add_patch(Polygon([(roof_x0, rw), (roof_x1, rw), (roof_x1, -rw), (roof_x0, -rw)], fc=c.PALE, ec='#c9c9c9', lw=.8, zorder=z))
    ax.add_patch(Polygon([(x, y) for x, y in np.array(skin_poly)[ConvexHull(skin_poly).vertices]], fc='#d9d9d9', ec='#8a8a8a', lw=.8, zorder=z))


from matplotlib.colors import ListedColormap, to_rgb


def tint(col, f):
    a = np.array(to_rgb(col))
    return tuple(a * f + (1 - f))


fig, axs = plt.subplots(2, 2, figsize=(10.4, 10.9), sharex=True, sharey=True)
titles = {'lidar': 'Lidar L0', 'radar': 'Radar R0 to R4', 'camera': 'Cameras C0 to C6', 'all': 'All sensors together'}
for ax, k in zip(axs.flat, ('lidar', 'radar', 'camera', 'all')):
    n = sum(maps0[i].astype(int) for i in ids[k])
    col = COL.get(k, c.VIOLET)
    lv = np.clip(n, 0, 3)
    cm = ListedColormap(['#ffffff', tint(col, .30), tint(col, .52), tint(col, .75)])
    ax.imshow(lv, origin='lower', extent=[-HALF, HALF, -HALF, HALF], cmap=cm, vmin=0, vmax=3, interpolation='nearest', zorder=1)
    ax.contourf(GX, GY, (n == 0).astype(float), levels=[.5, 1.5], colors=['#ececec'], zorder=2)
    draw_car(ax)
    m = near['ground'][k]
    ax.set_title(titles[k])
    ax.text(.02, .975, f"Unseen ground within 5 m of the body: {m['unseen_m2_within_5m']:.0f} m² ({m['unseen_pct_within_5m']:.0f} %)",
            transform=ax.transAxes, va='top', fontsize=9.5, color=c.INK, zorder=9, bbox=dict(fc='white', ec='none', alpha=.9, pad=2.5))
    ax.set_aspect('equal')
    ax.grid(False)
    ax.set_xlim(-HALF, HALF)
    ax.set_ylim(-HALF, HALF)
    hs = [Patch(fc='#ececec', label='not seen')] + [Patch(fc=cm(i), label=t) for i, t in ((1, '1 sensor'), (2, '2 sensors'), (3, '3 or more')) if n.max() >= i]
    ax.legend(handles=hs, loc='lower left', ncols=len(hs), handlelength=1.1, columnspacing=1.1, framealpha=.9, frameon=True, edgecolor='none')
for ax in axs[1]:
    ax.set_xlabel('x, forward (m)')
for ax in axs[:, 0]:
    ax.set_ylabel('y, left (m)')
fig.suptitle('Ground seen in the near field, number of sensors per spot (front of the car points right)', x=0.01, ha='left', fontsize=12.5)
c.save(fig, 'coverage_near_field')

# ---------------------------------------------------------------- pixels, points
cam_cls = {}
for m in S['camera']['units']:
    ppd = S['camera']['common']['resolution'][0] / m['fov_h']
    cam_cls.setdefault(m['fov_h'], dict(ids=[], px_per_deg=ppd, px_per_rad=np.degrees(ppd)))['ids'].append(m['id'])
d = np.linspace(5, 250, 491)
px = {}
for f, v in cam_cls.items():
    px[f] = dict(ids=v['ids'], px_per_deg=v['px_per_deg'], ped_height_px_at={str(x): v['px_per_rad'] * PED['h'] / x for x in (10, 25, 50, 100, 150, 200)},
                 ped_width_px_at={str(x): v['px_per_rad'] * PED['w'] / x for x in (10, 25, 50, 100, 150, 200)},
                 car_width_px_at={str(x): v['px_per_rad'] * CARBACK['w'] / x for x in (10, 25, 50, 100, 150, 200)},
                 ped_range_m=v['px_per_rad'] * PED['h'] / PX_DETECT, car_range_m=v['px_per_rad'] * CARBACK['h'] / PX_DETECT)
out['pixels'] = {str(k): v for k, v in px.items()}
FCOL = {118: c.BLUE, 60: c.AQUA, 30: c.ORANGE}
fig, axs = plt.subplots(1, 2, figsize=(10.4, 4.5), sharey=True)
for ax, (nm, obj) in zip(axs, (('Pedestrian height in pixels (1.7 m)', PED), ('Car height in pixels (1.5 m)', CARBACK))):
    for f in (30, 60, 118):
        v = cam_cls[f]
        y = v['px_per_rad'] * obj['h'] / d
        ax.plot(d, y, color=FCOL[f], label=f"{f}° lens ({', '.join(v['ids'])})")
        xr = v['px_per_rad'] * obj['h'] / PX_DETECT
        if xr < 250:
            ax.plot([xr], [PX_DETECT], 'o', ms=8, color=FCOL[f], mec='white', mew=1.6, zorder=6)
            ax.annotate(f'{xr:.0f} m', (xr, PX_DETECT), xytext=(-5, -13), textcoords='offset points', fontsize=9.5, ha='right')
    c.refline(ax, PX_DETECT, f'{PX_DETECT} px, assumed limit', where=.995, ha='right')
    ax.set_yscale('log')
    ax.set_ylim(5, 1000)
    ax.set_yticks([10, 20, 50, 100, 200, 500, 1000], ['10', '20', '50', '100', '200', '500', '1,000'])
    ax.minorticks_off()
    ax.set_xlim(0, 250)
    ax.set_xlabel('Distance (m)')
    ax.set_title(nm)
axs[0].set_ylabel('Image height (px)')
axs[0].legend(loc='upper right')
c.save(fig, 'camera_pixels')

beams = 128
dv = (L0['fov_v'][1] - L0['fov_v'][0]) / (beams - 1)
lp = {}
for cols in (1024, 2048):
    dh = 360 / cols
    rows = np.degrees(PED['h'] / d) / dv
    colsn = np.degrees(PED['w'] / d) / dh
    for hz in (10, 20):
        pts = rows * colsn
        lp[f'{cols}x{hz}'] = dict(per_scan={str(x): float(np.interp(x, d, pts)) for x in (10, 25, 50, 75, 90, 120)},
                                  per_100ms={str(x): float(np.interp(x, d, pts) * hz / 10) for x in (10, 25, 50, 75, 90, 120)},
                                  range_for_detect_scan_m=float(np.sqrt(np.degrees(PED['h']) / dv * np.degrees(PED['w']) / dh / PTS_DETECT)),
                                  range_for_detect_100ms_m=float(np.sqrt(np.degrees(PED['h']) / dv * np.degrees(PED['w']) / dh / PTS_DETECT * hz / 10)))
out['lidar_points'] = {'vertical_step_deg': dv, 'rows_on_pedestrian_at_90m': float(np.degrees(PED['h'] / 90) / dv), 'modes': lp}
fig, axs = plt.subplots(1, 2, figsize=(10.4, 4.5), sharey=True)
dd = np.linspace(8, 130, 400)
for ax, key, tt in ((axs[0], 1, 'Points per scan'), (axs[1], 10, 'Points collected in 100 ms')):
    for cols, hz, col, ls in ((1024, 10, c.BLUE, '-'), (2048, 10, c.ORANGE, '-'), (1024, 20, c.BLUE, (0, (4, 2))), (2048, 20, c.ORANGE, (0, (4, 2)))):
        if key == 1 and hz == 20:
            continue
        k = np.degrees(PED['h']) / dv * np.degrees(PED['w']) / (360 / cols) * (hz / 10 if key == 10 else 1)
        lab = f'{cols:,} columns, 10 or 20 Hz' if key == 1 else f'{cols:,} columns, {hz} Hz'
        ax.plot(dd, k / dd ** 2, color=col, ls=ls, label=lab)
        r = np.sqrt(k / PTS_DETECT)
        ax.plot([r], [PTS_DETECT], 'o', ms=8, color=col, mec='white', mew=1.6, zorder=6)
        if key == 1 or (cols, hz) in ((1024, 10), (2048, 20)):
            low = cols == 1024
            ax.annotate(f'{r:.0f} m', (r, PTS_DETECT), xytext=(-6, -14) if low else (5, 7), textcoords='offset points', fontsize=9.5, ha='right' if low else 'left')
        elif (cols, hz) == (2048, 10):
            ax.annotate(f'{r:.0f} m', (r, PTS_DETECT), xytext=(5, 7), textcoords='offset points', fontsize=9.5)
    c.refline(ax, PTS_DETECT, f'{PTS_DETECT} points, assumed limit', where=.01)
    c.refline(ax, L0['range_10pct_m'], f" {L0['range_10pct_m']} m, 10 % target", axis='x', where=.90, ha='left')
    ax.set_yscale('log')
    ax.set_yticks([1, 3, 10, 30, 100, 300], ['1', '3', '10', '30', '100', '300'])
    ax.minorticks_off()
    ax.set_ylim(1, 1000)
    ax.set_xlim(0, 135)
    ax.set_xlabel('Distance (m)')
    ax.set_title(tt)
    ax.legend(loc='upper center', bbox_to_anchor=(.42, 1.0))
axs[0].set_ylabel('Points on a 1.7 x 0.5 m pedestrian')
c.save(fig, 'lidar_points')

# ---------------------------------------------------------------- far field
fig, axs = plt.subplots(1, 3, figsize=(12.4, 4.7), sharey=True)
R = 250


def wedge(ax, s, r, col, a=.30, **k):
    ax.add_patch(Wedge(s.pos[:2], r, s.yaw - s.fov_h / 2, s.yaw + s.fov_h / 2, fc=col, alpha=a, ec='white', lw=1, **k))


axl, axr, axc = axs
axl.add_patch(plt.Circle((0, 0), 170, fc=tint(c.BLUE, .16), ec='none'))
axl.add_patch(plt.Circle((0, 0), 90, fc=tint(c.BLUE, .42), ec='none'))
axl.text(0, 128, '170 m, 80 % target', ha='center', va='center', fontsize=9.5)
axl.text(0, 52, '90 m, 10 % target', ha='center', va='center', fontsize=9.5)
for s in sensors:
    if s.kind == 'radar':
        wedge(axr, s, s.rng, c.ORANGE, .26)
axr.text(150, 62, 'R0\n240 m', ha='center', va='center', fontsize=9.5)
for i, (x, y) in {'R1': (45, 88), 'R2': (45, -88), 'R3': (-58, 80), 'R4': (-58, -80)}.items():
    axr.text(x, y, i, ha='center', va='center', fontsize=9.5)
axr.text(-128, -132, 'corner radars\n130 m', ha='center', va='center', fontsize=9.5)
lab = {'C0': (22, 24), 'C1': (110, 0), 'C2': (0, 62), 'C3': (0, -62), 'C4': (-62, 34), 'C5': (-62, -34), 'C6': (-118, 0)}
for s in sorted((s for s in sensors if s.kind == 'camera'), key=lambda s: -px[s.fov_h]['ped_range_m']):
    wedge(axc, s, px[s.fov_h]['ped_range_m'], c.AQUA, .34)
for i, (x, y) in lab.items():
    axc.text(x, y, i, ha='center', va='center', fontsize=9.5)
axc.text(150, 48, f"tele lenses\n{px[30]['ped_range_m']:.0f} m", ha='center', fontsize=9.5)
axc.text(-90, 64, f"60° lenses\n{px[60]['ped_range_m']:.0f} m", ha='center', fontsize=9.5)
axc.text(62, -76, f"118° lenses\n{px[118]['ped_range_m']:.0f} m", ha='center', fontsize=9.5)
for ax, t in zip(axs, ('Lidar', 'Radar, instrumented range', f'Cameras, pedestrian at {PX_DETECT} px or more')):
    ax.set_title(t)
    ax.set_xlim(-R, R)
    ax.set_ylim(-R, R)
    ax.set_aspect('equal')
    ax.set_xticks(range(-200, 201, 100))
    ax.set_yticks(range(-200, 201, 100))
    ax.set_xlabel('x, forward (m)')
    ax.plot([X(LEN), FB], [0, 0], color=c.INK, lw=3, zorder=6)
axs[0].set_ylabel('y, left (m)')
c.save(fig, 'coverage_far_field')

# ---------------------------------------------------------------- azimuth overlap
rows = []
order = {'camera': ['C0', 'C2', 'C4', 'C6', 'C5', 'C3'], 'radar': ['R0', 'R1', 'R3', 'R4', 'R2']}
for k, seq in order.items():
    for a, b in zip(seq, seq[1:] + seq[:1]):
        A, B = by[a], by[b]
        gap = (B.yaw - A.yaw) % 360
        ov = A.fov_h / 2 + B.fov_h / 2 - gap
        rows.append(dict(pair=f'{a} to {b}', kind=k, overlap_deg=ov))
rear_pair = by['C4'].fov_h / 2 + by['C5'].fov_h / 2 - ((by['C5'].yaw - by['C4'].yaw) % 360)
rows.append(dict(pair='C4 to C5 (without C6)', kind='camera', overlap_deg=rear_pair))
rows.append(dict(pair='C1 inside C0', kind='camera', overlap_deg=by['C1'].fov_h))
az = np.arange(0, 360, 0.5)
cnt = {k: sum((np.abs((az - s.yaw + 180) % 360 - 180) <= s.fov_h / 2).astype(int) for s in sensors if s.kind == k) for k in COL}
# parallax: how far behind the car the two rear cameras start to overlap on the centreline
a4 = np.radians(by['C4'].yaw + by['C4'].fov_h / 2 - 180)
out['azimuth'] = dict(pairs=rows, min_camera_count=int(cnt['camera'].min()), min_radar_count=int(cnt['radar'].min()),
                      camera_two_or_more_pct=100 * float((cnt['camera'] >= 2).mean()), radar_two_or_more_pct=100 * float((cnt['radar'] >= 2).mean()),
                      rear_pair_meet_behind_bumper_m=by['C4'].pos[1] / np.tan(a4) + by['C4'].pos[0] - X(LEN))
fig, ax = plt.subplots(figsize=(10.4, 4.6))
names = {**{r['id']: r['role'] for r in S['radar']['units']}, **{r['id']: r['role'] for r in S['camera']['units']}, 'L0': '360 degree lidar'}
for i, s in enumerate(sensors):
    if s.kind == 'lidar':
        segs = [(-180, 360)]
    else:
        a0 = (s.yaw - s.fov_h / 2 + 180) % 360 - 180
        segs = [(a0, min(s.fov_h, 180 - a0))] + ([(-180, a0 + s.fov_h - 180)] if a0 + s.fov_h > 180 else [])
    ax.broken_barh(segs, (i - .32, .64), color=tint(COL[s.kind], .8), lw=0)
ax.set_yticks(range(len(sensors)), [f"{s.id}  {names[s.id]}" for s in sensors])
ax.invert_yaxis()
ax.set_xlim(-180, 180)
ax.set_xticks(range(-180, 181, 45))
ax.set_xlabel('Azimuth (degrees): 0 = forward, positive = left')
ax.grid(axis='y', visible=False)
ax.legend(handles=[Patch(fc=tint(COL[k], .8), label=k) for k in COL], loc='upper center', ncols=3, bbox_to_anchor=(.5, 1.10))
c.save(fig, 'azimuth_overlap')

# ---------------------------------------------------------------- lidar lower limit against azimuth
el = np.arange(L0['fov_v'][0], -5, 0.05)
azs = np.arange(-180, 180.1, 1.0)
E, A = np.meshgrid(np.radians(el), np.radians(azs))
far = by['L0'].pos[2] / np.sin(-E)
P = by['L0'].pos + (far * .9999)[..., None] * np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1)


def limit(bodies):
    blk = np.zeros(E.shape, bool)
    for b in bodies:
        blk |= b.blocks(by['L0'].pos, P.reshape(-1, 3)).reshape(E.shape)
    return np.array([el[np.flatnonzero(blk[i])[-1]] + .05 if blk[i].any() else L0['fov_v'][0] for i in range(len(azs))])


lim_all, lim_car = limit(car_bodies + kit_bodies), limit(car_bodies)
lost = (lim_all - L0['fov_v'][0]) / dv
worst = int(np.argmax(lim_all))
r_c = np.hypot(np.array(skin_poly)[:, 0], np.array(skin_poly)[:, 1]).max() * 1000
need = SKIN['edge_z'] + r_c * np.tan(np.radians(-L0['fov_v'][0] + 0.5)) - L0['pos'][2]
out['lidar_lower_limit'] = dict(
    lower_edge_deg=L0['fov_v'][0], worst_deg=float(lim_all.max()), worst_azimuth_deg=float(azs[worst]), beams_lost_worst=float(lost.max()),
    azimuth_share_blocked_pct=100 * float((lost > .5).mean()), beams_lost_mean=float(lost.mean()),
    points_lost_pct=100 * float(lost.mean()) / beams, rear_roof_edge_deg=float(np.interp(180, azs, lim_car)),
    skin_corner_radius_mm=float(r_c), lidar_raise_needed_to_clear_skin_mm=float(max(need, 0)),
    ground_ring_radius_unblocked_m=float(by['L0'].pos[2] / np.tan(np.radians(-L0['fov_v'][0]))))
fig, ax = plt.subplots(figsize=(10.4, 4.0))
ax.fill_between(azs, L0['fov_v'][0], lim_all, color=tint(c.BLUE, .22), lw=0, label='lower beams blocked')
ax.plot(azs, lim_all, color=c.BLUE, label='lowest free beam, car and kit')
ax.plot(azs, lim_car, color=c.ORANGE, lw=1.6, ls=(0, (4, 2)), label='lowest free beam, car only')
ax.set_ylim(-22.5, -15)
ax.set_xlim(-180, 180)
ax.set_xticks(range(-180, 181, 45))
ax.set_xlabel('Azimuth (degrees): 0 = forward, positive = left')
ax.set_ylabel('Elevation (degrees)')
ax.set_title('Lidar: lowest free beam around the car')
ax.legend(loc='upper center', ncols=3)
c.save(fig, 'lidar_lower_limit')

# ---------------------------------------------------------------- side and front view
fig, axs = plt.subplots(2, 1, figsize=(10.6, 6.0))


def ground_ray(ax, s, el, sgn, col, z_end=0.0, xmax=16):
    x0, z0 = s
    t = z0 / np.tan(np.radians(-el)) if el < 0 else 1e9
    x1 = x0 + sgn * min(t, xmax)
    z1 = z0 - min(t, xmax) * np.tan(np.radians(-el))
    ax.plot([x0, x1], [z0, z1], color=col, lw=1.6)
    return x0 + sgn * t


def lowest(s, azim, bodies):
    """Lowest free elevation of a sensor in a vertical plane at a given azimuth."""
    es = np.arange(-89, 5, .1)
    e, a = np.radians(es), np.radians(azim)
    v = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], -1)
    p = s.pos + v * 40
    k = s.pos[2] / np.maximum(-v[:, 2], 1e-3)
    p = s.pos + v * np.minimum(k * .9999, 60)[:, None]
    old, s.bodies = s.bodies, bodies
    ok = s.sees(p) if s.rng > 60 else s.sees(p)
    s.bodies = old
    return es[np.flatnonzero(ok)[0]] if ok.any() else None


ax = axs[0]
prof = [(FB, CAR['sill_z']), (FB, CAR['hood_front_z']), (X(CAR['windshield_base_x']), CAR['belt_z']), (roof_x0, roof_z), (roof_x1, roof_z),
        (X(CAR['rear_glass_base_x']), CAR['belt_z']), (X(LEN), CAR['belt_z']), (X(LEN), CAR['sill_z'])]
ax.add_patch(Polygon(prof, fc=c.PALE, ec='#9a9a9a', lw=1))
ax.add_patch(Polygon([(-hx / 1000, kz(6)), (-hx / 1000, kz(112)), (-.18, kz(155)), (.14, kz(155)), (hx / 1000, kz(112)), (hx / 1000, kz(6))], fc='#d0d0d0', ec='#8a8a8a', lw=.8))
ax.add_patch(Polygon([(-.05, kz(155)), (-.05, kz(387)), (.05, kz(387)), (.05, kz(155))], fc='#d0d0d0', ec='#8a8a8a', lw=.8))
side = {}
for sid, azim, sgn, col, bod in (('L0', 0, 1, c.BLUE, car_bodies + kit_bodies), ('L0', 180, -1, c.BLUE, car_bodies + kit_bodies), ('C0', 0, 1, c.AQUA, car_bodies),
                                 ('C6', 180, -1, c.AQUA, car_bodies), ('R0', 0, 1, c.ORANGE, car_bodies)):
    e = lowest(by[sid], azim, bod)
    xg = ground_ray(ax, (by[sid].pos[0], by[sid].pos[2]), e, sgn, col)
    dbump = xg - FB if sgn > 0 else X(LEN) - xg
    side[f'{sid} {"front" if sgn > 0 else "rear"}'] = dict(lower_limit_deg=float(e), ground_from_bumper_m=float(dbump))
    ax.plot([xg], [0], 'o', ms=7, color=col, mec='white', mew=1.4, zorder=6, clip_on=False)
    ax.annotate(f'{sid}  {dbump:.1f} m', (xg, 0), xytext=(0 if (sid, sgn) not in (('C0', 1), ('L0', 1)) else {'C0': -22, 'L0': 24}[sid], -15), textcoords='offset points', ha='center', fontsize=9.5)
for sgn in (1, -1):
    ax.plot([0, sgn * 5], [by['L0'].pos[2], by['L0'].pos[2] + 5 * np.tan(np.radians(22))], color=c.BLUE, lw=1.2, alpha=.6)
ax.axhline(0, color='#9a9a9a', lw=1)
ax.set_xlim(-12.5, 12.5)
ax.set_ylim(-.8, 3.4)
ax.set_aspect('equal')
ax.set_xlabel('x, forward (m)')
ax.set_ylabel('z (m)')
ax.set_yticks([0, 1, 2, 3])
ax.set_title('Side view: first ground point seen, distance from the bumper')
ax = axs[1]
rw = veh['roof_width_at_bars'] / 2000
ax.add_patch(Polygon([(WID / 2, .25), (WID / 2, 1.0), (CAR['belt_width'] / 2, 1.05), (rw, roof_z), (-rw, roof_z), (-CAR['belt_width'] / 2, 1.05), (-WID / 2, 1.0), (-WID / 2, .25)], fc=c.PALE, ec='#9a9a9a', lw=1))
ax.add_patch(Polygon([(-.56, kz(6)), (-.56, kz(112)), (-.17, kz(155)), (.17, kz(155)), (.56, kz(112)), (.56, kz(6))], fc='#d0d0d0', ec='#8a8a8a', lw=.8))
ax.add_patch(Polygon([(-.05, kz(155)), (-.05, kz(387)), (.05, kz(387)), (.05, kz(155))], fc='#d0d0d0', ec='#8a8a8a', lw=.8))
for sid, azim, sgn, col, bod in (('L0', 90, 1, c.BLUE, car_bodies + kit_bodies), ('C3', -90, -1, c.AQUA, car_bodies), ('C2', 90, 1, c.AQUA, car_bodies), ('L0', -90, -1, c.BLUE, car_bodies + kit_bodies)):
    e = lowest(by[sid], azim, bod)
    yg = ground_ray(ax, (by[sid].pos[1], by[sid].pos[2]), e, sgn, col)
    dd_ = abs(yg) - WID / 2
    side[f'{sid} {"left" if sgn > 0 else "right"}'] = dict(lower_limit_deg=float(e), ground_from_door_m=float(dd_))
    ax.plot([yg], [0], 'o', ms=7, color=col, mec='white', mew=1.4, zorder=6, clip_on=False)
    ax.annotate(f'{sid}  {dd_:.1f} m', (yg, 0), xytext=(0, -15), textcoords='offset points', ha='center', fontsize=9.5)
# corner radars R1 and R2, beam at 90 degrees azimuth
for sid, azim, sgn in (('R1', 90, 1), ('R2', -90, -1)):
    e = lowest(by[sid], azim, car_bodies)
    yg = ground_ray(ax, (by[sid].pos[1], by[sid].pos[2]), e, sgn, c.ORANGE)
    dd_ = abs(yg) - WID / 2
    side[f'{sid} side'] = dict(lower_limit_deg=float(e), ground_from_door_m=float(dd_))
    ax.plot([yg], [0], 'o', ms=7, color=c.ORANGE, mec='white', mew=1.4, zorder=6, clip_on=False)
    ax.annotate(f'{sid}  {dd_:.1f} m', (yg, 0), xytext=(0, -15), textcoords='offset points', ha='center', fontsize=9.5)
ax.axhline(0, color='#9a9a9a', lw=1)
ax.set_xlim(12.5, -12.5)
ax.set_ylim(-.8, 3.4)
ax.set_aspect('equal')
ax.set_xlabel('y, left (m)')
ax.set_ylabel('z (m)')
ax.set_yticks([0, 1, 2, 3])
ax.set_title('View from behind: first ground point seen, distance from the door')
fig.legend(handles=[Line2D([], [], color=COL[k], lw=2, label=k) for k in COL], loc='outside upper right', ncols=3)
c.save(fig, 'side_view')
out['lower_limits'] = side

# ---------------------------------------------------------------- stopping distance and speed advice
stop = lambda v, a, t: v * t + v * v / (2 * a)
vmax = lambda r, a, t: a * (-t + np.sqrt(t * t + 2 * r / a))
ped_l1, ped_l2 = lp['1024x10']['range_for_detect_scan_m'], lp['2048x10']['range_for_detect_scan_m']
RNG = {'pedestrian, lidar 1,024 columns': ped_l1, 'pedestrian, lidar 2,048 columns': ped_l2,
       'any 10 % target, lidar range limit': L0['range_10pct_m'], 'car, front tele camera': px[30]['car_range_m'],
       'pedestrian, front tele camera': px[30]['ped_range_m'], 'car, front radar range limit': S['radar']['units'][0]['range_m']}
OVERHANG = {k: FB - (by['L0'].pos[0] if 'lidar' in k else by['C1'].pos[0]) for k in RNG}   # sensor to front bumper
adv = {}
for k, r0 in RNG.items():
    r = r0 - OVERHANG[k]
    adv[k] = dict(range_m=r0, free_distance_m=r, **{f'{road}_{who}_kmh': 3.6 * vmax(r, a, t) for road, a in DECEL.items() for who, t in (('system', T_SYS), ('driver', T_HUMAN))})
table = {str(k): {f'{road}_{who}': stop(k / 3.6, a, t) for road, a in DECEL.items() for who, t in (('system', T_SYS), ('driver', T_HUMAN))} for k in (30, 50, 70, 90, 110, 130)}
out['stopping'] = dict(distance_m=table, speed_advice=adv)
fig, ax = plt.subplots(figsize=(10.4, 5.2))
v = np.linspace(0, 140, 200)
for road, col in (('dry', c.BLUE), ('wet', c.ORANGE)):
    y1, y2 = stop(v / 3.6, DECEL[road], T_SYS), stop(v / 3.6, DECEL[road], T_HUMAN)
    ax.fill_between(v, y1, y2, color=tint(col, .25), lw=0)
    ax.plot(v, y1, color=col, label=f'{road} road, system reaction {T_SYS:.1f} s, {DECEL[road]:.1f} m/s²')
    ax.plot(v, y2, color=col, lw=1.4, ls=(0, (4, 2)), label=f'{road} road, driver reaction {T_HUMAN:.1f} s')
for k, a in adv.items():
    if a['range_m'] < 200:
        c.refline(ax, a['free_distance_m'], f"{a['free_distance_m']:.0f} m  {k}", where=.005)
ax.set_xlim(0, 140)
ax.set_ylim(0, 230)
ax.set_xlabel('Speed (km/h)')
ax.set_ylabel('Distance (m)')
ax.set_title('Stopping distance against detection range, measured from the front bumper')
ax.legend(loc='upper left', bbox_to_anchor=(0, .995))
c.save(fig, 'stopping_distance')

c.write_results('coverage', out)
if __name__ == '__main__':
    g = near['ground']
    print('coverage: unseen ground within 5 m: ' + ', '.join(f"{k} {g[k]['unseen_pct_within_5m']:.0f} %" for k in ('lidar', 'radar', 'camera', 'all')))
