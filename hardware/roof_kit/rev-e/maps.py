"""Two maps of what the unit sees: angle and range of every sensor, and the close range around two real SUVs.

    python maps.py OUT_FOLDER [directions] [close]

The close range is worked out as in check.py, with rays against the car, the crossbars and the unit. The result stays in
OUT_FOLDER/close.npz, delete it after a change of the unit.
"""
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from matplotlib import font_manager
from matplotlib.collections import PolyCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Polygon, Wedge
from matplotlib.patheffects import withStroke
from scipy.ndimage import gaussian_filter

import sight
import unit as K

INTER = '/usr/share/fonts/opentype/inter/Inter-{}.otf'
INK, SOFT, HAIR, PAPER = '#191919', '#5C6166', '#D9DDE1', '#FFFFFF'
BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'
SEEN, DARK = ('#9CC6F5', '#C6DEFA', '#E6F0FC'), '#C9CED3'         # close range: ground, low object, person, nothing
PX, WIDE = 20, 1.8                      # a camera reaches as far as a car 1.8 m wide still covers 20 of its 1920 pixels
RADAR_M, LIDAR_M = 120, 80              # figures of the makers, lidar for a dark surface (10 %)
FLAT = {'big': -1.05, 'mid': -.70}      # the flat version before this one sat in the middle of the roof


def fonts():
    for w in ('Regular', 'SemiBold'):
        font_manager.fontManager.addfont(INTER.format(w))
    plt.rcParams.update({'font.family': 'Inter', 'font.size': 11, 'text.color': INK, 'figure.facecolor': PAPER, 'savefig.facecolor': PAPER})


# ------------------------------------------------------------------ close range
def flat_eyes(x, bar):
    """Cameras of the flat version, 36 mm above the crossbars and level."""
    z = bar + .036
    return [sight.Cam(n, (x + a, b, z), yaw, 0, (118, 92)) for n, a, b, yaw in (('front', .388, .042, 0), ('left', 0, .273, 90), ('right', 0, -.273, -90), ('rear', -.388, -.042, 180))]


def measure(out):
    import check
    ps = [p for p in K.build(lidar=True) if p.group in ('skin', 'crossbars', 'mounts', 'sensors')]
    names, me, owner = check.scene(ps)
    unit = me.submesh([[i for i in range(len(owner)) if not names[owner[i]].startswith('camera_')]], append=True)
    d = {}
    for n, c in sight.CARS.items():
        u = unit.copy()
        u.apply_scale(.001)
        u.apply_translation((c['x'], 0, c['bar']))
        body = sight.car(n)
        a = sight.Around(body, r=9.0)
        m, eyes = trimesh.util.concatenate([body, u]), check.cams(c['x'], c['bar'], .001)
        low, tall, flat = a.child(m, eyes), a.child(m, eyes, 1.4), a.child(body, flat_eyes(FLAT[n], c['bar']))
        d.update({f'{n}_low': low == 0, f'{n}_tall': tall == 0, f'{n}_ground': a.ground(m, eyes) == 0, f'{n}_flat': flat == 0, f'{n}_out': a.out,
                  f'{n}_size': [a.hi, a.lo, a.w], f'{n}_new': list(a.dist(low).values()), f'{n}_person': list(a.dist(tall).values()), f'{n}_old': list(a.dist(flat).values())})
        print(n, {k: np.round(d[f'{n}_{k}'], 2) for k in ('size', 'new', 'person', 'old')}, flush=True)
    np.savez_compressed(out / 'close.npz', xs=a.xs, ys=a.ys, **d)


def car_top(ax, body, scale=1.0, light=(.35, .45, .82)):
    """The car from above, front at the top, shaded grey."""
    v, f = body.vertices, body.faces
    n = body.face_normals
    up = n[:, 2] > .02
    f, n = f[up], n[up]
    order = np.argsort(v[f][:, :, 2].mean(1))
    s = .50 + .48 * np.clip(n[order] @ (np.array(light) / np.linalg.norm(light)), 0, 1)
    p = v[f[order]][:, :, :2]
    ax.add_collection(PolyCollection(np.stack([-p[:, :, 1], p[:, :, 0]], 2) * scale, facecolors=np.c_[s, s, s * 1.01].clip(0, 1), edgecolors='face', linewidths=.15, zorder=5))


def unit_top(ax, x, scale=1.0):
    o = np.array([(e.x, e.y) for e in K.prism(20, 60).faces('<Z').wires().val().positions(np.linspace(0, 1, 120))])
    ax.add_patch(Polygon(np.c_[-o[:, 1], o[:, 0]] / 1000 * scale + (0, x * scale), fc='white', ec=INK, lw=1.0, zorder=8))
    ax.add_patch(Circle((0, x * scale), .04 * scale, fc=INK, ec='none', zorder=9))


def area(ax, xs, ys, mask, **kw):
    m = gaussian_filter(np.pad(mask.astype(float), 2, mode='edge'), .7)[2:-2, 2:-2]
    return ax.contourf(-ys, xs, m, levels=[.5, 2], **kw) if 'colors' in kw and 'linestyles' not in kw else ax.contour(-ys, xs, m, levels=[.5], **kw)


def span(ax, a, b, text, at, ha='left'):
    ax.annotate('', a, b, arrowprops=dict(arrowstyle='<->', color=INK, lw=1.2, shrinkA=0, shrinkB=0, mutation_scale=10), zorder=12)
    ax.text(*at, text, ha=ha, va='center', weight='semibold', fontsize=13, zorder=13, path_effects=[withStroke(linewidth=4, foreground='#ffffffd0')])


def close(out):
    if not (out / 'close.npz').exists():
        measure(out)
    d = np.load(out / 'close.npz')
    xs, ys = d['xs'], d['ys']
    shape = (len(xs), len(ys))
    fig, axs = plt.subplots(1, 2, figsize=(11, 9.5))
    fig.subplots_adjust(.012, .118, .988, .925, .03)
    for ax, n, title in zip(axs, ('big', 'mid'), ('Large SUV, roof at 1.91 m', 'Mid-size SUV, roof at 1.58 m')):
        hi, lo, w = d[n + '_size']
        front, rear, left, right, m2 = d[n + '_new']
        body = d[n + '_out'].reshape(shape) == 0
        hidden = {k: d[f'{n}_{k}'].reshape(shape) | body for k in ('ground', 'low', 'tall', 'flat')}
        ax.add_patch(plt.Rectangle((-6.6, -9.8), 13.2, 19, fc=SEEN[0], ec='none', zorder=0))
        for k, c, z in (('ground', SEEN[1], 1), ('low', SEEN[2], 2), ('tall', DARK, 3)):
            area(ax, xs, ys, hidden[k], colors=[c], zorder=z)
        area(ax, xs, ys, hidden['low'], colors=[INK], linestyles='solid', linewidths=1.3, zorder=4)
        area(ax, xs, ys, hidden['flat'], colors=[INK], linestyles='dashed', linewidths=1.1, zorder=4)
        car_top(ax, sight.car(n))
        unit_top(ax, sight.CARS[n]['x'])
        span(ax, (.5, hi), (.5, hi + front), f'{front:.1f} m', (.68, hi + front + .34))
        span(ax, (.5, lo), (.5, lo - rear), f'{rear:.1f} m', (.68, lo - rear - .36))
        y = max(left, right)
        span(ax, (w, -.18), (w + y, -.18), f'{y:.1f} m', (w + y + .18, -.18))
        ax.text(0, 10.15, title, ha='center', weight='semibold', fontsize=15)
        ax.text(0, 9.5, f'low objects hidden on {m2:.0f} m², with the flat unit before {d[n + "_old"][4]:.0f} m²', ha='center', color=SOFT, fontsize=11.5)
        ax.plot([4.1, 6.1], [-9.3, -9.3], color=INK, lw=2, solid_capstyle='butt', zorder=9)
        ax.text(5.1, -9.05, '2 m', ha='center', color=INK, zorder=9)
        ax.set(xlim=(-6.6, 6.6), ylim=(-9.8, 9.2), aspect='equal')
        ax.axis('off')
    line = lambda ls, t: Line2D([], [], color=INK, ls=ls, lw=1.2, label=t)
    keys = [Patch(fc=SEEN[0], label='sees the ground'), line('-', 'from here: low object, 0.8 m high and 0.3 m wide'), Patch(fc=SEEN[1], label='sees a low object'), line('--', 'the same with the flat unit before'),
            Patch(fc=SEEN[2], label='sees a person of 1.4 m'), Patch(fc=DARK, label='misses even that')]
    fig.legend(handles=keys, loc='lower center', ncol=3, frameon=False, fontsize=11.5, bbox_to_anchor=(.5, .035), handlelength=1.7, columnspacing=2.4)
    fig.text(.5, .016, 'From above, front at the top. Worked out with rays against the body of the car, the crossbars and the unit.', ha='center', color=SOFT, fontsize=10.5)
    fig.savefig(out / 'close-range.png', dpi=180)
    plt.close(fig)


# ------------------------------------------------------------------ angles and ranges
def directions(out):
    reach = lambda deg: WIDE / math.radians(PX * deg / 1920)
    fig, axs = plt.subplots(1, 3, figsize=(12, 7.7))
    fig.subplots_adjust(0, .05, 1, .87, 0)
    tele = reach(30)
    heads = (('8 cameras', f'every direction, in front to {tele:.0f} m'), ('4 radars', f'one in each corner, to {RADAR_M} m'), ('1 lidar', f'all around, to {LIDAR_M} m on dark surfaces'))
    body = sight.car('big')
    for ax, (t, sub), c in zip(axs, heads, (BLUE, ORANGE, AQUA)):
        for r in (100, 200, 300):
            ax.add_patch(Circle((0, 0), r, fc='none', ec=HAIR, lw=.9, zorder=0, clip_on=True))
            x, y = (74, -74) if r == 100 else (120, math.sqrt(r * r - 120 ** 2) + 6)
            ax.text(x, y, f'{r} m', ha='left' if r == 100 else 'center', va='top' if r == 100 else 'bottom', color=SOFT, fontsize=10, zorder=10)
        ax.text(0, 388, t, ha='center', weight='semibold', fontsize=17)
        ax.text(0, 366, sub, ha='center', color=SOFT, fontsize=12.5)
        car_top(ax, body, 5.5)
        unit_top(ax, -.75, 5.5)
        ax.set(xlim=(-141, 141), ylim=(-172, 340), aspect='equal')
        ax.axis('off')
    sector = lambda ax, yaw, deg, r, c: (ax.add_patch(Wedge((0, 0), r, 90 + yaw - deg / 2, 90 + yaw + deg / 2, fc=c, alpha=.17, ec='none', zorder=2)), ax.add_patch(Wedge((0, 0), r, 90 + yaw - deg / 2, 90 + yaw + deg / 2, fc='none', ec=c, lw=1.4, zorder=3)))
    for n, (f, _, _, (deg, _)) in K.CAM.items():
        if n != 'stereo_right':
            sector(axs[0], K.YAW[f], deg, reach(deg), BLUE)
    words = lambda ax, x, y, t: ax.text(x, y, t, ha='center', va='center', fontsize=11.5, linespacing=1.25, zorder=10, path_effects=[withStroke(linewidth=3.2, foreground='#ffffffcc')])
    a = axs[0]
    words(a, 0, 262, f'tele\n30°, {tele:.0f} m'); words(a, 0, 141, f'stereo pair\n60°, {reach(60):.0f} m'); words(a, 0, 56, f'wide 118°\n{reach(118):.0f} m')
    words(a, -58, 0, 'left\n118°'); words(a, 58, 0, 'right\n118°'); words(a, 0, -62, 'wide 118°'); words(a, 0, -124, f'60°, {reach(60):.0f} m')
    for q in K.RADARS.values():
        sector(axs[1], q, 150, RADAR_M, ORANGE)
        words(axs[1], -80 * math.sin(math.radians(q)), 80 * math.cos(math.radians(q)), '150°')
    axs[2].add_patch(Circle((0, 0), LIDAR_M, fc=AQUA, alpha=.17, ec='none', zorder=2))
    axs[2].add_patch(Circle((0, 0), LIDAR_M, fc='none', ec=AQUA, lw=1.4, zorder=3))
    words(axs[2], 0, 52, '360°, 32° high\n96 lines')
    fig.text(.5, .022, f'From above, front at the top, car drawn larger. Darker: seen more than once. Reach of a camera: a car 1.8 m wide still covers {PX} pixels. Radar, lidar: figures of the makers.', ha='center', color=SOFT, fontsize=10.5)
    fig.savefig(out / 'directions.png', dpi=180)
    plt.close(fig)


if __name__ == '__main__':
    out, want = Path(sys.argv[1]), sys.argv[2:]
    out.mkdir(exist_ok=True)
    fonts()
    for f in (directions, close):
        if not want or f.__name__ in want:
            f(out)
            print(f.__name__, flush=True)
