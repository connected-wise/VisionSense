"""What the sensors of the RK1 pod see near and far from the car, for a hatchback, an SUV and a van.

Method: car, crossbars, rails, rail clamps and pod body are convex bodies. A point is seen when it lies in the field of view of a sensor,
inside its range, and no body stands between them. Dome, windows and camera wells are not in the model: mechanical/pod/check.py traces them on the CAD model.
Ground frame: x forward, y left, z up, origin on the road below the kit origin. Metres and degrees.
"""
import numpy as np
from matplotlib.colors import ListedColormap, to_rgb
from matplotlib.patches import Patch, Polygon
from scipy.spatial import ConvexHull

import common as c
from common import plt

spec = c.load_spec()
S, POD = spec['sensors'], spec['pod']
ref = spec['frame']['reference_vehicle']
L0 = S['lidar']['units'][0]
CAMS, RADARS = S['camera']['units'], S['radar']['units']

# ---- assumptions that are not in spec.yaml
# Body sizes in m, x measured from the front bumper. The SUV is the reference vehicle of the spec, the other two are generic sizes of their class.
# Roofs are flat boxes here. A real roof falls towards its edges, see ROOF_DROP.
BAR_OVER_ROOF = ref['crossbar_top_above_roof'] / 1000
CARS = {
    'Hatchback': dict(length=4.28, width=1.79, roof_z=1.46, sill_z=.20, hood_front_z=.75, belt_z=.95, belt_w=1.75, screen_base=1.05, roof_front=1.70, roof_len=1.90,
                      glass_base=4.05, roof_w=1.10, kit_x=2.40),
    'SUV': dict(length=ref['length'] / 1000, width=ref['width'] / 1000, roof_z=ref['height_roof'] / 1000, sill_z=.25, hood_front_z=.95, belt_z=1.05, belt_w=1.86, screen_base=.95,
                roof_front=ref['windshield_top_from_front_bumper'] / 1000, roof_len=ref['roof_length'] / 1000, glass_base=4.45, roof_w=ref['roof_width_at_bars'] / 1000,
                kit_x=ref['kit_origin_from_front_bumper'] / 1000),
    'Van': dict(length=4.97, width=1.94, roof_z=1.95, sill_z=.25, hood_front_z=1.00, belt_z=1.15, belt_w=1.90, screen_base=.75, roof_front=1.35, roof_len=3.45,
                glass_base=4.92, roof_w=1.50, kit_x=3.07),
}
RAIL_FRONT = 420                 # mm, front end of a shorter rail. It still takes a clamp on crossbars 800 mm apart
CLAMP = dict(half_length=20, cap=(26.3, 5, 46), flange=(44, 5, 21))      # mm, clamp RK1-202 over the rail from mechanical/pod/hold.py: half width, lower and upper end. The flange includes the nuts
ROOF_DROP = .040                 # m, curved roof, used in one check of the flat roof assumption
VAN_FORWARD = 2.05               # m, kit position behind the front bumper when the pod stands on the front bars of the van
BAR = dict(width=.080, height=.030, over=.05)     # crossbar profile and how far it stands out beyond the roof on each side
PED = dict(h=1.7, w=0.5)
CARBACK = dict(h=1.5, w=1.8)
CHILD = 1.0                      # m, height used for a small child
PX_DETECT = 40                   # image height in pixels for a dependable detection
PTS_DETECT = 10                  # lidar points in one scan for a dependable detection
T_SYS, T_HUMAN = 1.0, 1.5        # s, reaction time: automated stack with brake build-up, safety driver
DECEL = {'dry': 7.0, 'wet': 4.5} # m/s2, full braking on a good tyre
USRR_FOV_V = 28                  # corner radar in ultra-short range mode, from the note in spec.yaml
CAM_RNG = 60.0                   # m, only the near field is tested against bodies

COL = {'lidar': c.BLUE, 'radar': c.ORANGE, 'camera': c.AQUA}
DIRS = ('front', 'rear', 'side')


# ---------------------------------------------------------------- bodies and sensors
class Body:
    def __init__(self, pts):
        eq = np.unique(np.round(ConvexHull(np.asarray(pts, float)).equations, 7), axis=0)
        self.n, self.d = eq[:, :3], eq[:, 3]

    def blocks(self, s, p):
        """True where the segment from s to points p (N,3) passes through the body."""
        num, den = -(self.n @ s + self.d), (p - s) @ self.n.T
        with np.errstate(divide='ignore', invalid='ignore'):
            t = num / den
        t0 = np.maximum(np.where(den < 0, t, -np.inf).max(1), 0)
        t1 = np.where(den > 0, t, np.inf).min(1)
        miss = ((den == 0) & (num < 0)).any(1)
        return ~miss & (t0 < t1 - 1e-9) & (t0 < 1 - 1e-6)


def box(x0, x1, y0, y1, z0, z1):
    return Body([(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])


class Car:
    """Car with crossbars, rails, clamps and pod body around a kit at kit_x behind the front bumper. lift: extra height of the crossbars, drop: roof edge below the middle of the roof, m.
    spread: distance of the crossbars, rail_front: front end of the rails, mm."""

    def __init__(self, name, kit_x=None, lift=0.0, rail_front=None, drop=0.0, spread=None):
        q = self.q = CARS[name]
        self.name, self.kit_x = name, q['kit_x'] if kit_x is None else kit_x
        X = lambda v: self.kit_x - v
        self.front, self.rear, self.half = X(0), X(q['length']), q['width'] / 2
        self.roof0, self.roof1 = X(q['roof_front']), X(q['roof_front'] + q['roof_len'])
        self.h0 = q['roof_z'] + BAR_OVER_ROOF + lift                                     # kit origin above the road
        two = lambda x, w, z: [(x, -w / 2, z), (x, w / 2, z)]
        lower = [p for z in (q['sill_z'], q['hood_front_z']) for p in two(self.front, q['width'], z)]
        lower += [p for z in (q['sill_z'], q['belt_z']) for p in two(self.rear, q['width'], z)] + two(X(q['screen_base']), q['width'], q['belt_z'])
        upper = two(X(q['screen_base']), q['belt_w'], q['belt_z']) + two(X(q['glass_base']), q['belt_w'], q['belt_z'])
        upper += two(self.roof0, q['roof_w'], q['roof_z'] - drop) + two(self.roof1, q['roof_w'], q['roof_z'] - drop) + two((self.roof0 + self.roof1) / 2, q['roof_w'], q['roof_z'])
        self.body = [Body(lower), Body(upper)]
        r, sp = spec['mounting']['rails'], (spread or spec['crossbars']['spread_nominal']) / 2000
        k = lambda mm: self.h0 + mm / 1000
        yb, x1 = q['roof_w'] / 2 + BAR['over'], (rail_front or r['length'] / 2) / 1000
        self.rack = [box(s * sp - BAR['width'] / 2, s * sp + BAR['width'] / 2, -yb, yb, self.h0 - BAR['height'], self.h0) for s in (1, -1)]
        self.rails = [box(-r['length'] / 2000, x1, (s * r['y'] - r['section'][0] / 2) / 1000, (s * r['y'] + r['section'][0] / 2) / 1000, k(r['underside_z']), k(r['underside_z'] + r['section'][1])) for s in (1, -1)]
        h = CLAMP['half_length'] / 1000
        self.rails += [box(e * sp - h, e * sp + h, (s * r['y'] - w) / 1000, (s * r['y'] + w) / 1000, k(z0), k(z1)) for s in (1, -1) for e in (1, -1) for w, z0, z1 in (CLAMP['cap'], CLAMP['flange'])]
        self.rack += self.rails
        a, b, ch = spec['envelope']['length_x'] / 2, spec['envelope']['width_y'] / 2, POD['corner_cut']
        self.pod_poly = [(sx * x / 1000, sy * y / 1000) for sx in (1, -1) for sy in (1, -1) for x, y in ((a, b - ch), (a - ch, b))]
        self.pod = Body([(x, y, k(z)) for x, y in self.pod_poly for z in POD['body_z']])


class Sensor:
    def __init__(self, sid, kind, pos, rpy, fov_h, fov_v, rng, car, bodies, spin=None):
        self.id, self.kind, self.fov_h, self.fov_v, self.rng, self.bodies, self.spin = sid, kind, fov_h, fov_v, rng, bodies, spin
        self.pos = np.array([pos[0] / 1000, pos[1] / 1000, car.h0 + pos[2] / 1000])
        e, y = np.radians(rpy[1]), np.radians(rpy[2])
        self.yaw, self.el = rpy[2], rpy[1]
        self.f = np.array([np.cos(e) * np.cos(y), np.cos(e) * np.sin(y), np.sin(e)])
        self.l = np.array([-np.sin(y), np.cos(y), 0.0])
        self.u = np.cross(self.f, self.l)

    def infov(self, p):
        v = p - self.pos
        r = np.linalg.norm(v, axis=1)
        near = r <= self.rng
        if self.kind == 'lidar':                        # spin: axis of rotation of a tilted lidar
            el = np.degrees(np.arcsin(np.clip((v @ self.spin if self.spin is not None else v[:, 2]) / r, -1, 1)))
            return (el >= self.fov_v[0]) & (el <= self.fov_v[1]) & near
        x, y, z = v @ self.f, v @ self.l, v @ self.u
        if self.kind == 'radar':
            return (np.abs(np.degrees(np.arctan2(y, x))) <= self.fov_h / 2) & (np.abs(np.degrees(np.arcsin(z / r))) <= self.fov_v / 2) & near
        if self.fov_h > 90:                             # equidistant lens, gives the 118 x 94 degree pair of the spec on a 5:4 image
            th, ph = np.degrees(np.arccos(np.clip(x / r, -1, 1))), np.arctan2(z, y)
            return (np.abs(th * np.cos(ph)) <= self.fov_h / 2) & (np.abs(th * np.sin(ph)) <= self.fov_v / 2) & near
        t = lambda a: np.tan(np.radians(a / 2))         # lens without distortion
        return (x > 0) & (np.abs(y) <= x * t(self.fov_h)) & (np.abs(z) <= x * t(self.fov_v)) & near

    def sees(self, p):
        idx = np.flatnonzero(self.infov(p))
        for b in self.bodies:
            if len(idx):
                idx = idx[~b.blocks(self.pos, p[idx])]
        out = np.zeros(len(p), bool)
        out[idx] = True
        return out


def pod_sensors(car, usrr=False):
    out = [Sensor('L0', 'lidar', L0['pos'], L0['rpy'], 360, L0['fov_v'], L0['range_10pct_m'], car, car.body + car.rack + [car.pod])]
    for r in RADARS:
        out.append(Sensor(r['id'], 'radar', r['pos'], r['rpy'], r['fov_h'], USRR_FOV_V if usrr and '169' in r['model'] else r['fov_v'], r['range_m'], car, car.body + car.rack))
    return out + [Sensor(m['id'], 'camera', m['pos'], m['rpy'], m['fov_h'], m['fov_v'], CAM_RNG, car, car.body + car.rack) for m in CAMS]


def spread_sensors(car, near_lidars=False):
    """The same lidar and cameras on a roof frame: every camera moved to the edge of the roof in its viewing direction, same height and angles, no rails in the view."""
    q, out = car.q, [Sensor('L0', 'lidar', L0['pos'], L0['rpy'], 360, L0['fov_v'], L0['range_10pct_m'], car, car.body)]
    for m in CAMS:
        x, y, z = m['pos']
        yaw = m['rpy'][2]
        x, y = {0: (car.roof0 * 1000, y), 180: (car.roof1 * 1000, y), 90: (x, q['roof_w'] * 500), -90: (x, -q['roof_w'] * 500)}[yaw]
        out.append(Sensor(m['id'], 'camera', (x, y, z), m['rpy'], m['fov_h'], m['fov_v'], CAM_RNG, car, car.body))
    if near_lidars:                                     # two short range lidars with 90 degrees of vertical view at the sides of the roof, tilted outward by 45 degrees
        s = np.sqrt(.5)
        out += [Sensor(f'N{i}', 'lidar', (0, k * q['roof_w'] * 500, 150), (0, 0, 0), 360, (-45, 45), 35.0, car, car.body, spin=np.array([0, k * s, s])) for i, k in enumerate((1, -1))]
    return out


# ---------------------------------------------------------------- numbers near the car
def pick(sens, kind):
    return [s for s in sens if kind == 'all' or s.kind == kind]


def any_sees(sens, p):
    m = np.zeros(len(p), bool)
    for s in sens:
        m |= s.sees(p)
    return m


def strip(car, side, d, share=1.0):
    """Points at distance d outside the bumper or the door, spread over the width or the length of the car. (len(d), k, 2)"""
    k = 31
    if side in ('front', 'rear'):
        t = np.linspace(-car.half, car.half, k) * share
        x = car.front + d if side == 'front' else car.rear - d
        return np.stack([np.repeat(x[:, None], k, 1), np.repeat(t[None], len(d), 0)], -1)
    t = np.linspace(car.rear, car.front, k)
    return np.stack([np.repeat(t[None], len(d), 0), np.repeat(car.half + d[:, None], k, 1)], -1)


def masks(sens, kinds, p):
    """Points that are seen by each kind of sensor, and by any of these kinds."""
    m = {k: any_sees(pick(sens, k), p) for k in kinds}
    return {**m, 'either': np.logical_or.reduce(list(m.values()))}


def clear_from(car, sens, side, z, kinds, share=1.0, far=30.0):
    """Distance from the bumper or the door beyond which every spot at height z is seen, over the whole width or length of the car, for each kind of sensor."""
    d = np.arange(0, far, .02)
    xy = strip(car, side, d, share)
    out = {}
    for k, m in masks(sens, kinds, np.column_stack([xy.reshape(-1, 2), np.full(xy[..., 0].size, z)])).items():
        bad = ~m.reshape(xy.shape[:2]).all(1)
        out[k] = 0.0 if not bad.any() else (None if bad[-1] else float(d[np.flatnonzero(bad)[-1] + 1]))
    return out


ZS = np.arange(0, 2.501, .01)


def lowest_height(car, sens, side, d, share=1.0):
    """Lowest height that is seen everywhere over the width or length of the car, at distance d and at all larger distances. NaN: nothing below 2.5 m."""
    xy = strip(car, side, d, share)
    p = np.concatenate([np.column_stack([xy.reshape(-1, 2), np.full(xy[..., 0].size, z)]) for z in ZS])
    ok = any_sees(sens, p).reshape(len(ZS), *xy.shape[:2])                       # z, d, place
    hid = ~ok
    top = np.where(hid.any(0), len(ZS) - np.argmax(hid[::-1], 0), 0)            # first index above the highest hidden point
    h = np.append(ZS, np.nan)[top]
    h = h.max(1)
    return np.where(np.isnan(h), np.nan, np.fmax.accumulate(h[::-1])[::-1])


def grid(car, step):
    ax = np.arange(-GRID, GRID + step / 2, step)
    gx, gy = np.meshgrid(ax, ax)
    dist = np.hypot(np.maximum(np.maximum(car.rear - gx, gx - car.front), 0), np.maximum(np.abs(gy) - car.half, 0))
    return gx, gy, dist


GRID = 13.0


def unseen_m2(car, sens, kinds, z=0.0, within=5.0, step=.1):
    gx, gy, dist = grid(car, step)
    ring = (dist > 0) & (dist <= within)
    q = masks(sens, kinds, np.column_stack([gx[ring], gy[ring], np.full(ring.sum(), z)]))
    return {k: dict(m2=float((~m).sum() * step ** 2), pct=100 * float((~m).mean())) for k, m in q.items()}


def summary(car, sens, kinds=('camera', 'lidar')):
    area = unseen_m2(car, sens, kinds)
    out = {k: dict(unseen_within_5m=v, **{side: {} for side in DIRS}) for k, v in area.items()}
    for side in DIRS:
        for key, z in (('ground_m', 0.0), ('child_m', CHILD - .02)):
            for k, v in clear_from(car, sens, side, z, kinds).items():
                if key == 'ground_m' or k != 'either':
                    out[k][side][key] = v
    return out


def body_cameras(car):
    """Four wide cameras on the car itself: grille, tailgate and both door mirrors. Heights and angles assumed."""
    z = lambda h: (h - car.h0) * 1000
    m = 1.7 if car.name != 'Van' else 1.3              # m, mirrors behind the front bumper
    at = [((car.front * 1000 + 20), 0, z(.7), -25, 0), (car.rear * 1000 - 20, 0, z(1.0), -40, 180)]
    at += [((car.kit_x - m) * 1000, k * (car.half * 1000 + 120), z(1.0), -50, k * 90) for k in (1, -1)]
    return [Sensor(f'B{i}', 'camera', (x, y, h), (0, e, w), 118, 94, CAM_RNG, car, car.body) for i, (x, y, h, e, w) in enumerate(at)]


def behind_rails(car, s):
    """Part of the field of view that ends on the rails or their clamps, %. Camera: share of the image, radar: share of the angles, mean over nine places of its antenna. Roof and crossbars do not count."""
    if s.kind == 'camera':
        wide, h = s.fov_h > 90, S['camera']['common']['resolution'][1] / S['camera']['common']['resolution'][0]
        y, z = (v.ravel() for v in np.meshgrid(np.linspace(-1, 1, 161), np.linspace(-h, h, 129)))
        r = np.hypot(y, z) + 1e-9
        th = r * np.radians(s.fov_h / 2) if wide else np.arctan(r * np.tan(np.radians(s.fov_h / 2)))
        d, at = np.column_stack([np.cos(th), np.sin(th) * y / r, np.sin(th) * z / r]), [(0, 0)]
    else:
        a, e = (np.radians(v.ravel()) for v in np.meshgrid(np.linspace(-s.fov_h / 2, s.fov_h / 2, 91), np.linspace(-s.fov_v / 2, s.fov_v / 2, 31)))
        size = next(r['size'] for r in RADARS if r['id'] == s.id)
        w, h = max(size[:2]) / 2000 - .008, min(size[:2]) / 2000 - .008      # the antenna lies 8 mm inside the edge, as in check.py
        d, at = np.column_stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)]), [(y, z) for y in (-w, 0, w) for z in (-h, 0, h)]
    d = d @ np.array([s.f, s.l, s.u])
    part = 0.0
    for y, z in at:
        o = s.pos + y * s.l + z * s.u
        part += np.logical_or.reduce([b.blocks(o, o + 1.5 * d) for b in car.rails]).mean()
    return 100 * part / len(at)


# ---------------------------------------------------------------- results near the car
SETUPS = {
    'Pod as specified': lambda n: (lambda k: (k, pod_sensors(k)))(Car(n)),
    'Crossbars 100 mm higher': lambda n: (lambda k: (k, pod_sensors(k)))(Car(n, lift=.1)),
    'Van: pod on the front bars': lambda n: (lambda k: (k, pod_sensors(k)))(Car(n, kit_x=VAN_FORWARD)) if n == 'Van' else None,
    'Pod and four cameras on the car body': lambda n: (lambda k: (k, pod_sensors(k) + body_cameras(k)))(Car(n)),
    'Same sensors at the roof edges': lambda n: (lambda k: (k, spread_sensors(k)))(Car(n)),
}
near = {n: {t: summary(*q) for t, f in SETUPS.items() if (q := f(n))} for n in CARS}
for n in CARS:
    k = Car(n)
    near[n]['Pod as specified']['radar'] = summary(k, pod_sensors(k), kinds=('radar',))['radar']
    k = Car(n, rail_front=RAIL_FRONT)
    near[n]['Rails end at x 420 mm in front'] = summary(k, pod_sensors(k))
    k = Car(n)
    near[n]['Same sensors at the roof edges, with two near-field lidars'] = summary(k, spread_sensors(k, near_lidars=True))
k = Car('SUV', drop=ROOF_DROP)
near['SUV']['Roof falls 40 mm to its front and rear edge'] = summary(k, pod_sensors(k))
spreads, hid = {}, {}
for v in ('spread_min', 'spread_nominal', 'spread_max'):
    k = Car('SUV', spread=spec['crossbars'][v])
    spreads[str(spec['crossbars'][v])] = summary(k, pod_sensors(k))
    hid[str(spec['crossbars'][v])] = {s.id: behind_rails(k, s) for s in pod_sensors(k) if s.kind != 'lidar'}
out = dict(assumptions=dict(cars=CARS, bar_over_roof_m=BAR_OVER_ROOF, crossbar=BAR, van_forward_kit_x_m=VAN_FORWARD, rail_front_short_mm=RAIL_FRONT, clamp_mm=CLAMP, px_detect=PX_DETECT, pts_detect=PTS_DETECT, t_system_s=T_SYS, t_driver_s=T_HUMAN, decel=DECEL),
           heights_m={n: {i: float(Sensor('', '', q['pos'], (0, 0, 0), 0, 0, 0, Car(n), []).pos[2]) for i, q in (('lidar', L0), ('radar', RADARS[0]), ('camera', CAMS[0]))} for n in CARS}, near_field=near,
           crossbar_distance_suv=spreads, behind_rails_pct=hid)

# check of the ray model: the line over the front or rear roof edge down to the road, worked out by hand
chk = {}
for n in CARS:
    k = Car(n)
    for kind, side, u in (('lidar', 'rear', L0), ('camera', 'rear', CAMS[4])):
        h, x = k.h0 + u['pos'][2] / 1000, u['pos'][0] / 1000
        hand = h * (x - k.roof1) / (h - k.q['roof_z']) - (x - k.rear)
        chk[f'{n}, {kind}, {side}'] = dict(by_hand_m=hand, by_rays_m=near[n]['Pod as specified'][kind][side]['ground_m'])
out['check_roof_edge'] = dict(cases=chk, largest_difference_m=max(abs(v['by_hand_m'] - v['by_rays_m']) for v in chk.values()))

DSTEP = .25
DIST = np.arange(0, 12.01, DSTEP)
height = {}
for n in CARS:
    k = Car(n)
    sn = {'camera': pick(pod_sensors(k), 'camera'), 'lidar': pick(pod_sensors(k), 'lidar'), 'radar': pick(pod_sensors(k), 'radar'), 'radar, ultra-short range mode': pick(pod_sensors(k, usrr=True), 'radar')}
    height[n] = {t: {side: lowest_height(k, s, side, DIST) for side in DIRS} for t, s in sn.items()}
pickd = (.5, 1, 1.5, 2, 3, 4, 6, 8, 10, 12)
out['lowest_visible_height_m'] = {n: {t: {side: {f'{d:g}': float(h[round(d / DSTEP)]) for d in pickd} for side, h in q.items()} for t, q in v.items()} for n, v in height.items()}

# lidar on a child near the car
beams = 128
dv, COLS = (L0['fov_v'][1] - L0['fov_v'][0]) / (beams - 1), int(L0['mode'].split('x')[0])
child = {}
for n in CARS:
    z = Car(n).h0 + L0['pos'][2] / 1000
    child[n] = {}
    for side in DIRS:
        k = Car(n)
        off = {'front': k.front, 'rear': -k.rear, 'side': k.half}[side]
        child[n][side] = {}
        for d in (2, 3, 4, 6, 10):
            lo = min(np.nan_to_num(height[n]['lidar'][side][round(d / DSTEP)], nan=9.), CHILD)
            r = d + off
            rows = (np.degrees(np.arctan((z - lo) / r)) - np.degrees(np.arctan((z - CHILD) / r))) / dv
            child[n][side][str(d)] = dict(visible_m=float(CHILD - lo), beams=float(rows), points=float(rows * np.degrees(.3 / r) / (360 / COLS)))
out['child_1m_in_lidar'] = child


def tint(col, f):
    a = np.array(to_rgb(col))
    return tuple(a * f + (1 - f))


NAME = {'camera': 'Cameras', 'lidar': 'Lidar', 'radar': 'Radars'}
fig, axs = plt.subplots(2, 3, figsize=(10.4, 8.0), sharex=True, sharey=True)
for j, n in enumerate(CARS):
    k = Car(n)
    sn = pod_sensors(k)
    gx, gy, dist = grid(k, .05)
    p = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)])
    for ax, kind in zip(axs[:, j], ('camera', 'lidar')):
        cnt = sum(s.sees(p).astype(int) for s in pick(sn, kind)).reshape(gx.shape)
        cm = ListedColormap(['#e3e3e3', tint(COL[kind], .38), tint(COL[kind], .72)])
        ax.imshow(np.clip(cnt, 0, 2).T, origin='lower', extent=[-GRID, GRID, -GRID, GRID], cmap=cm, vmin=0, vmax=2, interpolation='nearest')
        q = k.q
        ax.add_patch(Polygon([(s * w, x) for s, w, x in ((1, k.half - .2, k.front), (1, k.half, k.front - .25), (1, k.half, k.rear + .12), (1, k.half - .15, k.rear), (-1, k.half - .15, k.rear), (-1, k.half, k.rear + .12),
                                                         (-1, k.half, k.front - .25), (-1, k.half - .2, k.front))], fc='white', ec='#8a8a8a', lw=1))
        ax.add_patch(Polygon([(s * q['roof_w'] / 2, x) for s, x in ((1, k.roof0), (1, k.roof1), (-1, k.roof1), (-1, k.roof0))], fc=c.PALE, ec='#c0c0c0', lw=.8))
        ax.add_patch(Polygon([np.array(k.pod_poly)[i][::-1] for i in ConvexHull(k.pod_poly).vertices], fc=c.INK2, ec='none'))
        u = near[n]['Pod as specified'][kind]['unseen_within_5m']
        ax.set_title(f"{n}, {NAME[kind].lower()}")
        ax.text(.5, .03, f"{u['m2']:.0f} m² unseen within 5 m", transform=ax.transAxes, ha='center', fontsize=9.5, bbox=dict(fc='white', ec='none', alpha=.9, pad=2.5))
        ax.set_aspect('equal')
        ax.grid(False)
        ax.set_xlim(GRID, -GRID)                      # seen from above, forward is up, so left (+y) is on the left
        ax.set_ylim(-GRID, GRID)
        ax.set_xticks([-10, -5, 0, 5, 10])
        ax.set_xticklabels(['10', '5', '0', '5', '10'])
        ax.set_yticks([-10, -5, 0, 5, 10])
for ax in axs[1]:
    ax.set_xlabel('Left and right (m)')
for ax in axs[:, 0]:
    ax.set_ylabel('Forward (m)')
fig.legend(handles=[Patch(fc='#e3e3e3', label='ground not seen'), Patch(fc=tint(COL['camera'], .38), label='one camera'), Patch(fc=tint(COL['camera'], .72), label='two or more cameras'), Patch(fc=tint(COL['lidar'], .38), label='lidar')],
           loc='outside upper left', ncols=4, handlelength=1.2)
c.save(fig, 'coverage_near_field')

fig, axs = plt.subplots(3, 3, figsize=(10.4, 8.4), sharex=True, sharey=True)
for i, n in enumerate(CARS):
    for j, side in enumerate(DIRS):
        ax = axs[i, j]
        for kind in ('camera', 'lidar', 'radar'):
            ax.plot(DIST, height[n][kind][side], color=COL[kind], label=NAME[kind])
        ax.axhline(CHILD, color=c.INK2, lw=1.2, ls=(0, (6, 4)), zorder=1.5)
        ax.set_title(f"{n}, {dict(front='in front', rear='behind', side='beside')[side]}")
        ax.set_xlim(0, 12)
        ax.set_ylim(0, 2.5)
        ax.set_xticks(range(0, 13, 2))
axs[0, 0].text(11.9, CHILD + .04, 'child, 1.0 m', ha='right', va='bottom', fontsize=9, color=c.INK2)
for ax in axs[2]:
    ax.set_xlabel('Distance from bumper or door (m)')
for ax in axs[:, 0]:
    ax.set_ylabel('Lowest visible height (m)')
fig.legend(*axs[0, 0].get_legend_handles_labels(), loc='outside upper left', ncols=3)
c.save(fig, 'coverage_visible_height')

# ---------------------------------------------------------------- azimuth: every direction, overlap, parallax
suv = Car('SUV')
sn = pod_sensors(suv)
by = {s.id: s for s in sn}
ring = lambda ids: list(zip(ids, ids[1:] + ids[:1]))
pairs = []
for kind, ids in (('camera', ['C0', 'C2', 'C4', 'C3']), ('radar', ['R0', 'R1', 'R3', 'R4', 'R2'])):
    for a, b in ring(ids):
        A_, B_ = by[a], by[b]
        yl, yr = np.radians(A_.yaw + A_.fov_h / 2), np.radians(B_.yaw - B_.fov_h / 2)
        m = np.column_stack([[np.cos(yl), np.sin(yl)], [-np.cos(yr), -np.sin(yr)]])
        t = np.linalg.solve(m, (B_.pos - A_.pos)[:2])              # where the two edges of the fields of view cross
        start = float(np.linalg.norm(A_.pos[:2] + t[0] * m[:, 0])) if (t > 0).all() else 0.0
        pairs.append(dict(pair=f'{a} and {b}', kind=kind, overlap_deg=A_.fov_h / 2 + B_.fov_h / 2 - (B_.yaw - A_.yaw) % 360, overlap_starts_m_from_lidar=start))
az = np.arange(0, 360, .5)
cnt = {k: sum((np.abs((az - s.yaw + 180) % 360 - 180) <= s.fov_h / 2).astype(int) for s in sn if s.kind == k) for k in COL}
gap = lambda q: {s.id: float(np.linalg.norm((s.pos - q[0].pos)[:2])) for s in q if s.kind == 'camera'}
out['azimuth'] = dict(pairs=pairs, min_count={k: int(v.min()) for k, v in cnt.items()}, two_or_more_pct={k: 100 * float((v >= 2).mean()) for k, v in cnt.items()},
                      camera_to_lidar_m=dict(pod=gap(sn), roof_edges=gap(spread_sensors(suv))))
fig, ax = plt.subplots(figsize=(10.4, 4.4))
role = {**{r['id']: r['role'] for r in RADARS}, **{r['id']: r['role'] for r in CAMS}, 'L0': '360 degrees'}
for i, s in enumerate(sn):
    a0 = (s.yaw - s.fov_h / 2 + 180) % 360 - 180
    segs = [(-180, 360)] if s.kind == 'lidar' else [(a0, min(s.fov_h, 180 - a0))] + ([(-180, a0 + s.fov_h - 180)] if a0 + s.fov_h > 180 else [])
    ax.broken_barh(segs, (i - .32, .64), color=tint(COL[s.kind], .8), lw=0)
ax.set_yticks(range(len(sn)), [f'{s.id}  {role[s.id]}' for s in sn])
ax.invert_yaxis()
ax.set_xlim(-180, 180)
ax.set_xticks(range(-180, 181, 45))
ax.set_xlabel('Azimuth (degrees): 0 is forward, positive is left')
ax.grid(axis='y', visible=False)
fig.legend(handles=[Patch(fc=tint(COL[k], .8), label=NAME[k]) for k in COL], loc='outside upper left', ncols=3)
c.save(fig, 'azimuth_overlap')

# lidar: lowest free beam over the azimuth
low = {}
for n in CARS:
    k = Car(n)
    s = pod_sensors(k)[0]
    e, a = np.meshgrid(np.radians(np.arange(L0['fov_v'][0] + .01, -4, .05)), np.radians(np.arange(-180, 180, 1.0)))
    r = np.minimum(s.pos[2] / np.sin(-e) * .9999, 30)
    p = s.pos + r[..., None] * np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], -1)
    ok = s.sees(p.reshape(-1, 3)).reshape(e.shape)
    lost = (~ok).sum(1) * .05 / dv
    lim = L0['fov_v'][0] + (~ok).sum(1) * .05
    low[n] = dict(rear_limit_deg=float(lim[0]), front_limit_deg=float(lim[180]), side_limit_deg=float(lim[270]), beams_lost_rear=float(lost[0]), points_lost_pct=100 * float(lost.mean()) / beams,
                  ground_ring_radius_m=float(s.pos[2] / np.tan(np.radians(-L0['fov_v'][0]))))
out['lidar_lower_limit'] = low

# ---------------------------------------------------------------- detection range
W = S['camera']['common']['resolution'][0]
focal = lambda f: W / 2 / (np.radians(f / 2) if f > 90 else np.tan(np.radians(f / 2)))      # px, wide lens equidistant, long range lens without distortion
lens = {}
for m in CAMS:
    lens.setdefault(m['fov_h'], dict(ids=[], f_px=float(focal(m['fov_h']))))['ids'].append(m['id'])
for f, v in lens.items():
    v.update(px_per_deg=float(np.radians(v['f_px'])), ped_range_m=v['f_px'] * PED['h'] / PX_DETECT, car_range_m=v['f_px'] * CARBACK['h'] / PX_DETECT,
             ped_height_px_at={str(x): v['f_px'] * PED['h'] / x for x in (25, 50, 100, 200)}, car_width_px_at={str(x): v['f_px'] * CARBACK['w'] / x for x in (25, 50, 100, 200)})
out['pixels'] = {str(f): v for f, v in lens.items()}
modes = {}
for cols, hz in ((1024, 10), (1024, 20), (2048, 10)):
    k_ = np.degrees(PED['h']) / dv * np.degrees(PED['w']) / (360 / cols)
    modes[f'{cols}x{hz}'] = dict(per_scan={str(x): float(k_ / x ** 2) for x in (25, 50, 90)}, range_for_detect_scan_m=float(np.sqrt(k_ / PTS_DETECT)), range_for_detect_100ms_m=float(np.sqrt(k_ / PTS_DETECT * hz / 10)))
out['lidar_points'] = dict(vertical_step_deg=dv, default_mode=L0['mode'], rows_on_pedestrian_at_90m=float(np.degrees(PED['h'] / 90) / dv), modes=modes)

fig, axs = plt.subplots(1, 2, figsize=(10.4, 4.3))
ax, d = axs[0], np.linspace(5, 250, 491)
for f, col in ((30, c.BLUE), (118, c.ORANGE)):
    v = lens[f]
    ax.plot(d, v['f_px'] * PED['h'] / d, color=col, label=f"{f} degree lens ({', '.join(v['ids'])})")
    ax.plot(v['ped_range_m'], PX_DETECT, 'o', ms=8, color=col, mec='white', mew=1.6, zorder=6)
    ax.annotate(f"{v['ped_range_m']:.0f} m", (v['ped_range_m'], PX_DETECT), xytext=(6, 8), textcoords='offset points', fontsize=9.5)
c.refline(ax, PX_DETECT, f'{PX_DETECT} px, assumed limit', where=.99, ha='right')
ax.set_ylim(5, 1000)
ax.set_yscale('log')
ax.set_yticks([10, 30, 100, 300, 1000], ['10', '30', '100', '300', '1,000'])
ax.set_xlim(0, 250)
ax.set_title('Cameras: height of a pedestrian in pixels')
ax = axs[1]
d = np.linspace(5, 130, 400)
for cols, col in ((2048, c.BLUE), (1024, c.ORANGE)):
    q = modes[f'{cols}x10']['range_for_detect_scan_m']
    ax.plot(d, PTS_DETECT * (q / d) ** 2, color=col, label=f"{cols:,} columns{', default' if cols == COLS else ''}")
    ax.plot(q, PTS_DETECT, 'o', ms=8, color=col, mec='white', mew=1.6, zorder=6)
    ax.annotate(f'{q:.0f} m', (q, PTS_DETECT), xytext=(6, 8) if cols == 2048 else (-6, -16), ha='left' if cols == 2048 else 'right', textcoords='offset points', fontsize=9.5)
c.refline(ax, PTS_DETECT, f'{PTS_DETECT} points, assumed limit', where=.99, ha='right')
ax.set_ylim(1, 1000)
ax.set_yscale('log')
ax.set_yticks([1, 3, 10, 30, 100, 300, 1000], ['1', '3', '10', '30', '100', '300', '1,000'])
ax.set_xlim(0, 130)
ax.set_title('Lidar: points on a pedestrian in one scan')
for ax in axs:
    ax.minorticks_off()
    ax.set_xlabel('Distance (m)')
    ax.legend(loc='upper right')
c.save(fig, 'detection_range')

# ---------------------------------------------------------------- stopping distance and speed advice, SUV
stop = lambda v, a, t: v * t + v * v / (2 * a)
vmax = lambda r, a, t: a * (-t + np.sqrt(t * t + 2 * r / a))
RNG = {'Pedestrian, lidar': (modes[L0['mode']]['range_for_detect_scan_m'], L0), '10 % target, lidar range limit': (L0['range_10pct_m'], L0),
       'Pedestrian, long range camera C1': (lens[30]['ped_range_m'], CAMS[1]), 'Car, long range camera C1': (lens[30]['car_range_m'], CAMS[1])}
adv = {}
for k_, (r0, u) in RNG.items():
    r = r0 - (suv.front - u['pos'][0] / 1000)
    adv[k_] = dict(range_m=r0, free_distance_m=r, **{f'{road}_{who}_kmh': 3.6 * vmax(r, a, t) for road, a in DECEL.items() for who, t in (('system', T_SYS), ('driver', T_HUMAN))})
out['stopping'] = dict(speed_advice=adv, distance_m={str(v): {f'{road}_{who}': stop(v / 3.6, a, t) for road, a in DECEL.items() for who, t in (('system', T_SYS), ('driver', T_HUMAN))} for v in (30, 50, 70, 90, 110, 130)})

c.write_results('coverage', out)
if __name__ == '__main__':
    print('coverage: ground within 5 m seen by neither camera nor lidar: ' + ', '.join(f"{n} {near[n]['Pod as specified']['either']['unseen_within_5m']['m2']:.0f} m2 (roof edges {near[n]['Same sensors at the roof edges']['either']['unseen_within_5m']['m2']:.0f})" for n in CARS))
