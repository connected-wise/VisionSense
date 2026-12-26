"""Writes the files for the shop: STEP of every part and of the frame, DXF of the plate, the ring and the bent sheets, and the drawing C2-frame.pdf.

    python drawings.py         about 2 minutes

All sizes come from c2_frame.py, so the files follow the model.
"""
import math
import re
from pathlib import Path

import ezdxf
import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt                          # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages     # noqa: E402

import c2_frame as F                                     # noqa: E402
from shape import *                                      # noqa: E402,F401
import body as Q                                         # noqa: E402
import export as X                                       # noqa: E402
import mounts as M                                       # noqa: E402
from hardware import CORE                                # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Curve            # noqa: E402
from OCP.BRepLib import BRepLib                          # noqa: E402
from OCP.GCPnts import GCPnts_QuasiUniformDeflection     # noqa: E402
from OCP.HLRAlgo import HLRAlgo_Projector                # noqa: E402
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape  # noqa: E402
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt                # noqa: E402

HERE = Path(__file__).resolve().parent
GENERAL = 'ISO 2768-mK. Break all edges 0.3 to 0.5 mm. Sizes in mm. Position of threads and holes +-0.1 mm to the origin unless noted.'
ALU = 'EN AW-6082-T6 or 6061-T6'


# ------------------------------------------------------------------ views
def view(shape, look, right):
    """Visible and hidden edges as lists of points. look: direction from the part to the eye, right: direction to the right on the paper."""
    s = shape.val() if isinstance(shape, cq.Workplane) else shape
    algo = HLRBRep_Algo()
    algo.Add(s.wrapped)
    algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*look), gp_Dir(*right))))
    algo.Update()
    algo.Hide()
    h = HLRBRep_HLRToShape(algo)
    out = []
    for names in (('VCompound', 'OutLineVCompound'), ('HCompound', 'OutLineHCompound')):
        lines = []
        for n in names:
            c = getattr(h, n)()
            if c is None or c.IsNull():
                continue
            BRepLib.BuildCurves3d_s(c)
            for e in cq.Shape.cast(c).Edges():
                a = BRepAdaptor_Curve(e.wrapped)
                d = GCPnts_QuasiUniformDeflection(a, .03)
                lines.append(np.array([(d.Value(i).X(), d.Value(i).Y()) for i in range(1, d.NbPoints() + 1)]))
        out.append(lines)
    return out


class Sheet:
    """A3 sheet, landscape. Everything is placed in mm on the paper."""

    def __init__(s, pdf, number, title, material, notes=(), of=''):
        s.pdf = pdf
        s.fig = plt.figure(figsize=(420 / 25.4, 297 / 25.4))
        s.ax = s.fig.add_axes([0, 0, 1, 1])
        s.ax.set_xlim(0, 420); s.ax.set_ylim(0, 297); s.ax.axis('off')
        s.ax.plot([10, 410, 410, 10, 10], [10, 10, 287, 287, 10], 'k', lw=.8)
        s.ax.plot([250, 250, 410], [10, 34, 34], 'k', lw=.8)
        s.ax.plot([250, 410], [22, 22], 'k', lw=.4)
        s.text(253, 28, f'{number}  {title}', 11, weight='bold', va='center')
        s.text(253, 18.8, material, 7, va='center')
        s.text(253, 13.4, 'RK1 pod, prototype C2. Not built, not tested. Made from c2_frame.py. Sheet ' + of, 6, va='center')
        for i, n in enumerate(notes):
            s.text(253, 40 + 4.2 * (len(notes) - 1 - i), n, 6.6)

    def text(s, x, y, t, size=6.5, **k):
        s.ax.text(x, y, t, fontsize=size, **{'color': 'k', **k})

    def put(s, shape, at, scale, look=(0, 0, 1), right=(0, -1, 0), title='', hidden=True, centre=None, drop=13):
        """Draws a view with the point 'centre' (3D, default the middle of the box) at the place 'at'. Returns a function from 3D points to the paper."""
        look, right = np.array(look, float), np.array(right, float)
        look, right = look / np.linalg.norm(look), right / np.linalg.norm(right)
        up = np.cross(look, right)
        v = shape.val() if isinstance(shape, cq.Workplane) else shape
        b = v.BoundingBox()
        c = np.array(centre if centre is not None else ((b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2), float)
        o = np.array(at) - scale * np.array([c @ right, c @ up])
        vis, hid = view(v, look, right)
        if hidden:
            for l in hid:
                s.ax.plot(*(l * scale + o).T, color='#888', lw=.3, dashes=(4, 2.5))
        for l in vis:
            s.ax.plot(*(l * scale + o).T, 'k', lw=.6, solid_capstyle='round')
        f = lambda p: np.array([np.dot(p, right), np.dot(p, up)]) * scale + o
        f.scale = scale
        if title:
            ys = [f(p)[1] for p in np.array(np.meshgrid((b.xmin, b.xmax), (b.ymin, b.ymax), (b.zmin, b.zmax))).reshape(3, -1).T]
            s.text(at[0], min(ys) - drop, f"{title}  {f'{scale:g}:1' if scale >= 1 else f'1:{1 / scale:g}'}", 7.5, ha='center', weight='bold')
        return f

    def dim(s, a, b, off, text=None, along=None, size=6):
        """Size between two points on the paper, line moved by 'off' (vector). along 'x' or 'y' measures only this direction."""
        a, b, off = np.array(a, float), np.array(b, float), np.array(off, float)
        if along == 'x':
            pa, pb = np.array([a[0], a[1] + off[1]]), np.array([b[0], a[1] + off[1]])
        elif along == 'y':
            pa, pb = np.array([a[0] + off[0], a[1]]), np.array([a[0] + off[0], b[1]])
        else:
            pa, pb = a + off, b + off
        for p, q in ((a, pa), (b, pb)):
            d = q - p
            n = np.linalg.norm(d)
            if n > .1:
                s.ax.plot(*np.array([p + d / n * .8, q + d / n * 1.2]).T, color='#0055aa', lw=.3)
        long_ = np.linalg.norm(pb - pa) > 7
        s.ax.annotate('', pa, pb, arrowprops=dict(arrowstyle='<|-|>' if long_ else '-', color='#0055aa', lw=.4, shrinkA=0, shrinkB=0, mutation_scale=5))
        m, d = (pa + pb) / 2, pb - pa
        r = math.degrees(math.atan2(d[1], d[0]))
        r = r - 180 if r > 90.1 else r + 180 if r < -89.9 else r
        n = np.array([-math.sin(math.radians(r)), math.cos(math.radians(r))])
        s.ax.text(*(m + n * .5), text, fontsize=size, rotation=r, ha='center', va='bottom', rotation_mode='anchor', color='#0055aa')

    def note(s, p, to, t, size=6, ha='left'):
        s.ax.annotate(t, p, to, fontsize=size, color='#0055aa', ha=ha, va='center', arrowprops=dict(arrowstyle='-|>', color='#0055aa', lw=.4, mutation_scale=5, shrinkA=0, shrinkB=0))

    def table(s, x, y, head, rows, widths, size=5.6, step=3.05):
        for i, r in enumerate([head, *rows]):
            xx = x
            for c, w in zip(r, widths):
                s.text(xx, y - i * step, str(c), size, weight='bold' if i == 0 else 'normal')
                xx += w
        s.ax.plot([x, x + sum(widths) - 1], [y - 1, y - 1], 'k', lw=.4)

    def close(s):
        s.pdf.savefig(s.fig)
        plt.close(s.fig)


n1 = lambda v: f'{v:.2f}'.rstrip('0').rstrip('.').replace('-0', '0') if abs(v) < .005 else f'{v:.2f}'.rstrip('0').rstrip('.')
n0 = lambda v: f'{round(v, 1) + 0.0:.1f}'


# ------------------------------------------------------------------ hole lists
def top_holes():
    """Groups of the threads from above: letter, use, size, mouth, places."""
    return [(chr(65 + i), *q) for i, q in enumerate(F.THREADS)]


def bottom_holes():
    out = [(f'lug threads, {k}', 'M6', [(x, y * sy) for x, y in v for sy in ((1, -1) if k in F.PAIRS else (1,))]) for k, v in F.LUG_X.items()]
    out += [('screws for the ' + k, 'M4 csk', v) for k, v in F.FLUSH.items()] + [('screws for the printed walls', f'{F.WALL_HOLE[0]} / {F.WALL_HOLE[1]}', F.WALL_X), ('drains', '6 through', F.DRAIN), ('holder of the connector', 'M4', F.CONN_X)]
    return [(chr(80 + i), *q) for i, q in enumerate(out)]


def straight(ring_, short=12.0):
    """Long straight edges of an outline: list of (p, q)."""
    p = np.array(ring_.simplify(.05).exterior.coords)
    return [(a, b) for a, b in zip(p[:-1], p[1:]) if np.linalg.norm(b - a) > short]


# ------------------------------------------------------------------ sheets
def plate_sheets(pdf, parts, of):
    s = parts['plate']
    T_, B_ = top_holes(), bottom_holes()
    sh = Sheet(pdf, 'C2-01', 'base plate, from above (set-up 1)', f'Plate 8 mm, {ALU}, 415 x 395 mm. Tooling plate or cut plate, flat within 0.3 mm. 1 off', (
        f'Origin = axis of the lidar, x to the front, y to the left. {GENERAL.split(". ")[0]}.',
        'All threads from this side are blind: core hole 7 mm deep from the top face, 1 mm of metal stays below.',
        'Flat bottom (end mill or flat drill). Mill the threads. A screw must go in by hand: M4 and M5 6.2 mm, M3 4.8, M2.5 4.6, M2 2.6.',
        'P1: pocket that saves mass, 3 mm deep, corners R5. P2: 3.5 mm deep. P3: 4 mm deep, open to the rear, R3.',
        'C, D: spot face 8 mm wide, 0.4 mm deep. E: 0.3 mm deep.',
        'Do not anodise. Bare or chromated (conductive), the frame is one earth.'), of='1 of 9' if of is None else of[0])
    f = sh.put(s, (128, 158), .5, title='', hidden=False, centre=(0, 0, 0))
    tag(sh, f, T_)
    cross(sh, f)
    b = s.val().BoundingBox()
    sh.dim(f((b.xmax, b.ymax, 50)), f((b.xmax, b.ymin, 50)), (0, 12), f'{b.ylen:.1f}', 'x')
    sh.dim(f((b.xmin, b.ymax, 50)), f((b.xmax, b.ymax, 50)), (-13, 0), f'{b.xlen:.1f}', 'y')
    nb = F.NOTCH.bounds
    sh.dim(f((b.xmax, nb[3], 50)), f((b.xmax, nb[1], 50)), (0, 5), f'{nb[3] - nb[1]:.0f}', 'x')
    sh.dim(f((nb[0], -74, 50)), f((0, -74, 50)), (-78, 0), f'{nb[0]:.1f}', 'y')
    e = sorted(straight(F.PLATE_PLAN), key=lambda q: -np.linalg.norm(q[1] - q[0]))
    for a, c in e:
        d = np.abs(c - a) / np.linalg.norm(c - a)
        if .6 < d[0] < .8 and a[0] < 0 and a[1] < 0:
            sh.note(f((*(a + c) / 2, 50)), f((*((a + c) / 2 - 26), 50)), '45 deg', ha='left')
    a, c0, b_, c1 = F.LIGHT[0].bounds
    for t_, p in (('P1', F.light_plan()[0].representative_point().coords[0]), ('P2', ((F.CAR_LOW.bounds[0] + F.CAR_LOW.bounds[2]) / 2, (F.CAR_LOW.bounds[1] + F.CAR_LOW.bounds[3]) / 2)), ('P3', (-196.0, 30.0))):
        sh.ax.text(*f((*p, 50)), t_, fontsize=7, color='#b00000', ha='center', va='center', weight='bold')
    g = F.CAR_LOW.bounds
    sh.text(16, 32, f'P2: x {g[0]:.1f} to {g[2]:.1f}, y {g[1]:.1f} to {g[3]:.1f}.   P3: x to {F.TROUGH.bounds[2]:.1f}, y {F.TROUGH.bounds[1]:.1f} to {F.TROUGH.bounds[3]:.1f}.   Notch: x from {nb[0]:.1f}, y {nb[1]:.0f} to {nb[3]:.0f}.   P1 and the outline: contours in C2-01.dxf.', 6)
    sh.text(128, 40, 'From above  1:2', 7.5, ha='center', weight='bold')
    rows = [(f'{l}{i + 1}', m, n1(p[0]), n1(p[1]), use if i == 0 else '') for l, use, m, pts, z in T_ for i, p in enumerate(pts)]
    half = (len(rows) + 1) // 2
    sh.table(253, 281, ('', '', 'x', 'y', ''), rows[:half], (8, 9, 12, 13, 36), step=4.1 if half < 50 else 3.6)
    sh.table(333, 281, ('', '', 'x', 'y', ''), rows[half:], (8, 9, 12, 13, 34), step=4.1 if half < 50 else 3.6)
    sh.close()
    sh = Sheet(pdf, 'C2-01', 'base plate, from below (set-up 2)', f'Plate 8 mm, {ALU}. 1 off', (
        'Seen from below: y to the right. The coordinates are the same as on sheet 2.',
        'M6: blind from below, core hole 5 mm, flat bottom, 7 mm deep. MILL THE THREAD: an M6 screw must go in 6.2 mm by hand.',
        'A tap does not reach this depth. Make 3 trial threads in a rest of the same plate, same tool, same set-up.',
        'M4: core hole 3.3 mm, 7 mm deep, screw goes in 5.2 mm.',
        f'M4 csk: hole 4.5 mm through, countersink 90 deg, 8.4 mm wide at the face. No head may stand out.', f'{F.WALL_HOLE[0]} / {F.WALL_HOLE[1]}: hole {F.WALL_HOLE[0]} mm through, counterbore {F.WALL_HOLE[1]} mm wide, {F.WALL_HOLE[2]} mm deep.',
        f'S1: step {F.RELIEF[2]:.0f} mm deep at the front edge over the rails, x from {F.RELIEF[0]:.0f}, y beyond +-{F.RELIEF[1]:.0f}.',
        'Drains: 6 mm through, only in the pocket P3.', 'Matt black paint is allowed on free faces, see README. All contact faces stay bare.'), of=of[1])
    f = sh.put(s, (128, 158), .5, look=(0, 0, -1), right=(0, 1, 0), hidden=False, centre=(0, 0, 0))
    tag(sh, f, [(l, u, m, p, 0) for l, u, m, p in B_])
    cross(sh, f, -1)
    for sy in (1, -1):
        sh.ax.text(*f((198, sy * 112, 42)), 'S1', fontsize=7, color='#b00000', ha='center', va='center', weight='bold')
    sh.text(128, 40, 'From below  1:2', 7.5, ha='center', weight='bold')
    rows = [(f'{l}{i + 1}', m, n1(p[0]), n1(p[1]), use if i == 0 else '') for l, use, m, pts in B_ for i, p in enumerate(pts)]
    half = (len(rows) + 1) // 2
    sh.table(253, 281, ('', '', 'x', 'y', ''), rows[:half], (8, 14, 12, 13, 32), step=4.6)
    sh.table(333, 281, ('', '', 'x', 'y', ''), rows[half:], (8, 14, 12, 13, 30), step=4.6)
    sh.close()


def tag(sh, f, groups):
    for l, _, m, pts, *_ in groups:
        for i, p in enumerate(pts):
            q = f((*p, 50))
            sh.ax.text(q[0] + 1.3, q[1] + .9, f'{l}{i + 1}', fontsize=4.6, color='#0055aa')
            sh.ax.plot([q[0] - 1.6, q[0] + 1.6], [q[1], q[1]], color='#0055aa', lw=.2)
            sh.ax.plot([q[0], q[0]], [q[1] - 1.6, q[1] + 1.6], color='#0055aa', lw=.2)


def cross(sh, f, side=1):
    o, x, y = f((0, 0, 50)), f((40, 0, 50)), f((0, 40, 50))
    for p, t in ((x, 'x, front'), (y, 'y, left')):
        sh.ax.annotate('', p, o, arrowprops=dict(arrowstyle='-|>', color='#b00000', lw=.6, mutation_scale=7, shrinkA=0, shrinkB=0))
        sh.ax.text(*(p + (p - o) * .06), t, fontsize=5.5, color='#b00000', ha='center' if p is x else 'right' if side > 0 else 'left', va='bottom' if p is x else 'center')
    sh.ax.plot(*o, 'o', color='#b00000', ms=2)


def ring_sheet(pdf, parts, of):
    sh = Sheet(pdf, 'C2-02', 'lid ring', f'Plate 5 mm, laser or water jet cut, {ALU}. 1 off', (
        'Contour and hole centres: C2-02.dxf. Cut the holes 3.2 mm, drill to 3.3 mm and tap M4.',
        'Top face is the seat of the lid seal: flat within 0.1 mm when screwed down, Ra 1.6, no scratches across the seal line.',
        'Countersinks from the top: 90 deg, 9.6 mm wide, heads 0.8 mm below the face.',
        'Bare or chromated, not anodised.'), of=of)
    r = parts['lid_ring']
    f = sh.put(r, (128, 160), .5, hidden=False, centre=(0, 0, 0))
    b = r.val().BoundingBox()
    sh.dim(f((b.xmax, b.ymax, 96)), f((b.xmax, b.ymin, 96)), (0, 8), f'{b.ylen:.1f}', 'x')
    sh.dim(f((b.xmin, b.ymax, 96)), f((b.xmax, b.ymax, 96)), (-10, 0), f'{b.xlen:.1f}', 'y')
    a = [(p, 'M4') for p in Q.LID_X]
    c = [p for i in range(len(F.POST_AT)) for p in F.post_screws(i)]
    tag(sh, f, [('A', '', '', Q.LID_X), ('B', '', '', c)])
    cross(sh, f)
    sh.text(128, 40, 'From above  1:2', 7.5, ha='center', weight='bold')
    sh.table(253, 281, ('', '', 'x', 'y'), [(f'A{i + 1}', 'M4 through', n1(p[0]), n1(p[1])) for i, p in enumerate(Q.LID_X)], (9, 20, 15, 15), step=4.6)
    sh.table(333, 281, ('', '', 'x', 'y'), [(f'B{i + 1}', '4.5, csk 9.6', n1(p[0]), n1(p[1])) for i, p in enumerate(c)], (9, 20, 15, 15), step=4.6)
    sh.close()


def small_sheets(pdf, parts, of):
    sh = Sheet(pdf, 'C2-03, C2-04, C2-05', 'post, camera post, heat block', f'{ALU}. C2-03: 9 off, C2-04: 6 off, C2-05: 1 off', (
        'C2-03: ends milled in one clamping, length +-0.03 mm within the set, ends square within 0.05 mm.',
        'C2-04: height 54 +-0.05 mm. One part for all six cameras.',
        'C2-05: heights of the steps +-0.1 mm, faces of the steps Ra 1.6.'), of=of[0])
    w, t, e, d = F.BAR
    p = wp(prism(box(-w / 2, -e, w / 2, t - e), 0, F.POST_L).cut(comp([cyl((x, 0, -1), (0, 0, 1), 2.25, 99) for x in (d / 2, -d / 2)])).val())
    f = sh.put(p, (55, 245), 1, look=(0, -1, 0), right=(1, 0, 0), title='C2-03')
    sh.dim(f((-15, 0, 41)), f((15, 0, 41)), (0, 5), f'{w:.0f}', 'x')
    sh.dim(f((-15, 0, 0)), f((-15, 0, 41)), (-6, 0), f'{F.POST_L:.0f}', 'y')
    f = sh.put(p, (105, 245), 1, look=(0, 0, 1), right=(1, 0, 0), title='')
    sh.dim(f((-9, 0, 0)), f((9, 0, 0)), (0, 14), f'{d:.0f}', 'x')
    sh.dim(f((15, -e, 0)), f((15, t - e, 0)), (6, 0), f'{t:.0f}', 'y')
    sh.dim(f((-15, -e, 0)), f((-15, 0, 0)), (-5, 0), f'{e:g}', 'y')
    sh.note(f((9, 0, 0)), f((14, -16, 0)), '2 x 4.5 through')
    c = F.cam_post()
    kw = dict(title='C2-04')
    f = sh.put(c, (175, 245), 1, look=(0, -1, 0), right=(1, 0, 0), **kw)
    a, b_, hw = F.LEG
    sh.dim(f((a, 0, 50)), f((a, 0, 104)), (-8, 0), f'{LEDGE - F.PT:.0f}', 'y')
    sh.dim(f((a, 0, 50)), f((b_, 0, 50)), (0, -6), f'{b_ - a:.0f}', 'x')
    sh.dim(f((0, 0, 96)), f((0, 0, 104)), (8, 0), '8', 'y')
    f = sh.put(c, (175, 172), 1, look=(0, 0, 1), right=(1, 0, 0), title='C2-04, from above', drop=24)
    bb = c.val().BoundingBox()
    sh.dim(f((bb.xmin, bb.ymin, 104)), f((bb.xmax, bb.ymin, 104)), (0, -13), f'{bb.xlen:.1f}', 'x')
    sh.dim(f((bb.xmin, bb.ymin, 104)), f((bb.xmin, bb.ymax, 104)), (-8, 0), f'{bb.ylen:.0f}', 'y')
    for x in F.CAM_X:
        sh.dim(f((bb.xmin, bb.ymax, 104)), f((x, bb.ymax, 104)), (0, 5 if x == F.CAM_X[0] else 9), f'{x - bb.xmin:g}', 'x')
    sh.dim(f((bb.xmin, bb.ymin, 104)), f((-8, bb.ymin, 104)), (0, -5), f'{-8 - bb.xmin:g}', 'x')
    sh.dim(f((bb.xmin, bb.ymin, 104)), f((Q.HOLD_X[0][0], bb.ymin, 104)), (0, -9), f'{Q.HOLD_X[0][0] - bb.xmin:g}', 'x')
    ys = sorted(p_[1] for p_ in Q.HOLD_X)
    sh.dim(f((bb.xmax, ys[0], 104)), f((bb.xmax, ys[-1], 104)), (6, 0), f'{ys[-1] - ys[0]:g}', 'y')
    sh.note(f((F.CAM_X[1], 0, 104)), (212, 198), '2 x 5.5 through, counterbore 9.5, 10 deep')
    sh.note(f((*Q.HOLD_X[0], 104)), (212, 188), '2 x M2.5, 6 deep (core hole 7)')
    sh.note(f((-8, 0, 104)), (212, 160), 'hole for pin 3 m6, 6 deep, H7')
    sh.text(206, 250, 'Leg 14 wide, 22 deep. Head 25 wide, corners R6', 6, color='#0055aa')
    h = parts['heat_block']
    f = sh.put(h, (75, 105), 1, title='C2-05, from above', centre=(-11, -15, 0))
    hb = h.val().BoundingBox()
    sh.dim(f((hb.xmax, hb.ymax, 60)), f((hb.xmax, hb.ymin, 60)), (0, 6), f'{hb.ylen:.1f}', 'x')
    sh.dim(f((hb.xmin, hb.ymax, 60)), f((hb.xmax, hb.ymax, 60)), (-7, 0), f'{hb.xlen:.1f}', 'y')
    rows = [(n, *(n1(v) for v in Q.RAISED[i][:4]), f'{F.ZF + Q.RAISED[i][4] - F.PT:.1f}') for n, i in (('drive', F.BLOCK['drive']), ('P1', F.BLOCK['p1']), ('P2', F.BLOCK['p2']), ('P3', F.BLOCK['p3']))]
    for n, i in F.BLOCK.items():
        r = Q.RAISED[i]
        sh.ax.text(*f(((r[0] + r[1]) / 2, (r[2] + r[3]) / 2, 60)), n.upper() if n != 'drive' else 'drive', fontsize=6, color='#b00000', ha='center', va='center')
    sh.table(135, 122, ('step', 'x from', 'to', 'y from', 'to', 'height'), rows, (13, 13, 11, 13, 11, 12), step=4)
    sh.table(135, 94, ('hole 4.5, bore 8 down to 4', 'x', 'y'), [('', n1(x), n1(y)) for x, y in F.BLOCK_X], (36, 13, 12), step=4)
    sh.text(135, 68, 'The parts between the steps are 6 mm high. x and y as on the base plate. Heights from the underside of the block.', 6)
    sh.close()
    # lugs
    sh = Sheet(pdf, 'C2-06, C2-07, C2-08', 'front lug, rear stop, toe', f'{ALU}. 2 off each, left and right are the same part', (
        'All holes: 6.6 mm through, counterbore 11 mm wide, 3 mm deep, from below.',
        'Contact faces for the hooks and levers: position +-0.1 mm to the screw holes, Ra 1.6.',
        'The holes have 0.3 mm of play on each side. The lugs are set on the rails, see README, step 1.',
        'Red points: corners of the side view. x from the left end, z from the top face. R: fillet, x and z of its middle.',
        'All widths lie evenly to both sides of one middle line.', 'Caps, laminate and liners RK1 stay as in the milled pod.'), of=of[1])
    lug_views(sh, F.lug('front'), 'front', (75, 240), 1, (180, 240))
    lug_views(sh, F.lug('stop'), 'stop', (75, 165), 1, (185, 165))
    lug_views(sh, F.lug('toe'), 'toe', (75, 85), 1, (185, 85))
    sh.close()
    sh = Sheet(pdf, 'C2-09, C2-10, C2-15', 'striker, lug for the sling, holder of the connector', f'C2-09, C2-10: {ALU}. C2-15: stainless sheet 3 mm, 1.4301. 1 off each', ('C2-09, C2-10: all screw holes 6.6 mm through, counterbore 11 mm wide, 3 mm deep, from below.', 'Hole for the sling: 14 mm, edges R2 on both sides, middle at x 12, z -13.', 'Red points: corners of the side view, x from the left end, z from the top face. R: fillet, x and z of its middle.'), of=of[2])
    lug_views(sh, F.lug('striker'), 'striker', (75, 250), 1, (185, 250))
    lug_views(sh, F.lug('sling'), 'sling', (75, 180), 1, (185, 180))
    holder_views(sh, parts['conn_holder'])
    sh.close()


def holder_views(sh, h):
    f = sh.put(h, (55, 85), 1, look=(0, -1, 0), right=(1, 0, 0), title='C2-15, from outside', hidden=False, drop=20)
    x, z, b = CONN[0], CONN[2], h.val().BoundingBox()
    sh.dim(f((b.xmin, 0, b.zmin)), f((b.xmax, 0, b.zmin)), (0, -7), f'{b.xlen:.0f}', 'x')
    sh.dim(f((b.xmin, 0, b.zmin)), f((b.xmin, 0, b.zmax)), (-13, 0), f'{b.zlen:.0f}', 'y')
    sh.dim(f((b.xmin, 0, b.zmin)), f((b.xmin, 0, z)), (-6, 0), f'{z - b.zmin:.0f}', 'y')
    sh.dim(f((x - 19.05, 0, b.zmax)), f((x + 19.05, 0, b.zmax)), (0, 5), '38.1 square', 'x')
    sh.note(f((x + 19.05, 0, z + 19.05)), (88, 100), '4 x M3 through')
    sh.note(f((x + 13, 0, z + 15.3)), (88, 92), 'hole 40.2')
    f = sh.put(h, (130, 85), 1, look=(1, 0, 0), right=(0, 1, 0), title='from the front', drop=20)
    sh.dim(f((0, b.ymin, b.zmin)), f((0, b.ymax, b.zmin)), (0, -7), f'{b.ylen:.0f}', 'x')
    q = flat('conn')
    T = lambda v: np.array(v) + np.array((208, 85)) - (0, q['size'][1] / 2)
    draw_flat(sh, q, T, 1)
    sh.text(208, 85 - q['size'][1] / 2 - 9, 'C2-15 flat  1:1, bend line red', 7.5, ha='center', weight='bold')
    y = q['slots'][0][1]
    sh.dim(T((q['slots'][1][0], 0)), T((q['slots'][0][0], 0)), (0, -4), f"{abs(q['slots'][0][0] - q['slots'][1][0]):.0f}", 'x')
    sh.dim(T((-q['size'][0] / 2, 0)), T((-q['size'][0] / 2, y)), (-5, 0), f'{y:.0f}', 'y')
    sh.text(253, 100, 'C2-15: one bend of 90 deg, inside radius 3 mm. 2 slots 4.5 x 8.5 mm.', 6.6)
    sh.text(253, 95.8, 'The flange with its conductive gasket sits on the outer face. Keep this face bare.', 6.6)


def draw_flat(sh, q, T, sc):
    for g_ in (q['outline'], *q['openings']):
        sh.ax.plot(*np.array([T(v) for v in g_.exterior.coords]).T, 'k', lw=.6)
    for x, y, d in q['holes']:
        sh.ax.add_patch(plt.Circle(T((x, y)), d / 2 * sc, fill=False, lw=.6))
    hw = q['size'][0] / 2
    sh.ax.plot(*np.array([T((-hw, q['bend'])), T((hw, q['bend']))]).T, color='#b00000', lw=.5, dashes=(6, 2, 1, 2))
    sh.dim(T((-hw, q['size'][1])), T((hw, q['size'][1])), (0, 4), f"{q['size'][0]:.1f}", 'x')
    sh.dim(T((-hw, 0)), T((-hw, q['size'][1])), (-6 if sc < 1 else -11, 0), f"{q['size'][1]:.1f}", 'y')
    sh.dim(T((hw, 0)), T((hw, q['bend'])), (6, 0), f"{q['bend']:.1f}", 'y')


NUM = {'front': 'C2-06', 'stop': 'C2-07', 'toe': 'C2-08', 'striker': 'C2-09', 'sling': 'C2-10'}


def profile(l):
    """Corners of the outline seen from the side, from the left end and from the top of the flange. Corners between short lines belong to fillets and are left out."""
    v, t = l.val().tessellate(.05, .1)
    p = np.array([(q.x, q.z) for q in v])
    g = unary_union([q for q in (Polygon(p[list(i)]) for i in t) if q.area > 1e-6]).buffer(.01).buffer(-.01).simplify(.05)
    c = np.array(largest(g).exterior.coords)[:-1]
    n = len(c)
    d = [np.linalg.norm(c[(i + 1) % n] - c[i]) for i in range(n)]
    return [tuple(c[i]) for i in range(n) if min(d[i], d[i - 1]) > 1.9 or max(d[i], d[i - 1]) > 9]


def widths(l):
    """Side faces of a lug as pairs: width, x from, x to, z from, z to. The upper left corner of each field, the wide ones first."""
    s = {}
    for f in l.faces().vals():
        if f.geomType() == 'PLANE' and abs(f.normalAt().y) > .99:
            b = f.BoundingBox()
            s.setdefault(tuple(round(v, 1) for v in (b.xmin, b.xmax, b.zmin, b.zmax)), []).append(b.ymin)
    out = [(max(y) - min(y), *k) for k, y in s.items() if len(y) == 2]
    if 2 * len(out) != sum(map(len, s.values())):
        raise ValueError('a side face of a lug has no partner')
    return sorted(out)


def radii(l):
    """Fillets of the side view: radius, x and z of the middle. The holes for screws run along z and are not in it."""
    out = set()
    for f in l.faces().vals():
        if f.geomType() == 'CYLINDER':
            c = f._geomAdaptor().Cylinder()
            if abs(c.Axis().Direction().Y()) > .99:
                p = c.Axis().Location()
                out.add((round(c.Radius(), 1), round(p.X(), 1), round(p.Z(), 1)))
    return sorted(out)


def lug_views(sh, l, k, at, scale, at2):
    b = l.val().BoundingBox()
    f = sh.put(l, at, scale, look=(0, -1, 0), right=(1, 0, 0), title=f'{NUM[k]}, from the right')
    sh.dim(f((b.xmin, 0, b.zmin)), f((b.xmax, 0, b.zmin)), (0, -7), f'{b.xlen:.1f}', 'x')
    sh.dim(f((b.xmin, 0, b.zmin)), f((b.xmin, 0, b.zmax)), (-7, 0), f'{b.zlen:.1f}', 'y')
    sh.dim(f((b.xmax, 0, F.FZ)), f((b.xmax, 0, F.PB)), (7, 0), f'{F.PB - F.FZ:.0f}', 'y')
    pr = profile(l)
    mid = np.mean(pr, 0)
    for i, (x, z) in enumerate(pr):
        q = f((x, 0, z))
        sh.ax.plot(*q, 'o', color='#b00000', ms=1.6)
        d = np.array([x, z]) - mid
        sh.ax.text(*(q + d / np.linalg.norm(d) * 2.4), chr(97 + i), fontsize=5.5, color='#b00000', ha='center', va='center')
    sh.table(at2[0] + 66, at2[1] + 22, ('', 'x', 'z'), [(chr(97 + i), f'{x - b.xmin:.1f}', n0(z - F.PB)) for i, (x, z) in enumerate(pr)], (5, 11, 11), size=5.6, step=3.2)
    x0 = at2[0] + 98
    sh.table(x0, at2[1] + 22, ('width', 'x from', 'to', 'z from', 'to'), [[f'{v:.1f}' for v in (w, a - b.xmin, c - b.xmin, d - F.PB, e - F.PB)] for w, a, c, d, e in widths(l)], (12, 11, 10, 11, 10), size=5.6, step=3.2)
    if r := radii(l):
        sh.table(x0 + 62, at2[1] + 22, ('R', 'x', 'z'), [[f'{v:.1f}' for v in (q, x - b.xmin, z - F.PB)] for q, x, z in r], (9, 10, 10), size=5.6, step=3.2)
    f = sh.put(l, at2, scale, look=(0, 0, -1), right=(1, 0, 0), title='from below', drop=9 + 4 * len({p[0] for p in F.LUG_X[k]}))
    sh.dim(f((b.xmin, b.ymin, 0)), f((b.xmin, b.ymax, 0)), (-7, 0), f'{b.ylen:.1f}', 'y')
    pts = F.LUG_X[k]
    ref = max(pts)
    for i, x in enumerate(sorted({p[0] for p in pts})):
        sh.dim(f((b.xmin, b.ymax, 0)), f((x, b.ymax, 0)), (0, -(4.5 + 4 * i)), f'{x - b.xmin:.1f}', 'x')
    ys = sorted({p[1] for p in pts if p[0] == ref[0]})
    if len(ys) > 1:
        sh.dim(f((b.xmax, ys[0], 0)), f((b.xmax, ys[-1], 0)), (7, 0), f'{ys[-1] - ys[0]:.0f}', 'y')


def flat(kind):
    """Bent part laid flat: outline, holes (x, y, d), openings, y of the bend line. Seen from the face that lies outside in the bend."""
    if kind == 'fan':
        t, h, half, foot, reach = F.T_FAN, COVER[0] - .3 - F.PT, BAY - .3, F.FAN_HALF, F.FAN_REACH
    elif kind == 'conn':
        t, h, half, foot, reach = F.T_SHEET, CONN[2] + 24 - F.PB + F.T_SHEET, 23.5, 23.5, -CONN[1] + F.CONN_OUT - 170
    else:
        d, hh, half, foot = F.radar_size(kind)
        t, h, reach = F.T_SHEET, hh - 1 - (F.PT - P.SENS[kind]['pos'][2]), F.FOOT_L
    arc = math.pi / 2 * (t + F.BEND_K * t)
    low = reach - 2 * t                                  # flat part of the foot
    z = lambda v: low + arc + v - 2 * t                  # height above the plate -> place on the flat sheet
    out = box(-foot, 0, foot, z(2 * t + 2)).union(box(-half, z(2 * t + 2), half, z(h))) if half > foot else box(-half, 0, half, z(h))
    y = lambda q: reach - q                              # distance from the outer face -> place on the foot
    slots = []
    if kind == 'conn':
        zc = z(CONN[2] - F.PB + F.T_SHEET)
        slots = [(x - CONN[0], y(-CONN[1] + F.CONN_OUT + v)) for x, v in F.CONN_X]
        holes = [(0, zc, 40.2)] + [(a, zc + b, CORE['M3']) for a in (19.05, -19.05) for b in (19.05, -19.05)]
        op = [LineString([(a, b - 2), (a, b + 2)]).buffer(2.25) for a, b in slots]
    elif kind == 'fan':
        x0 = Q.SHROUD[0]
        holes = [(-p[1], y(p[0] - x0), 4.5) for p in F.FAN_FOOT] + [(-yy, z(zz - F.PT), 5.4) for yy, zz, _ in M.fan_screws()] + [(-sy * FAN_Y, z(FAN_Z - F.PT), 76.0) for sy in (1, -1)]
        op = []
        for yy in (45.0, -45.0):
            a, b, c, e = F.FAN_SLOT(yy)
            op.append(box(-b + 3, z(c - F.PT) + 3, -a - 3, z(e - F.PT) - 3).buffer(3))
        for h_ in [h_ for h_ in holes if h_[2] == 76.0]:     # the slots open into the round openings: one closed contour for each pair
            g = unary_union([Point(h_[:2]).buffer(h_[2] / 2, 180), *op])
            holes.remove(h_)
            op = [q for q in (g.geoms if hasattr(g, 'geoms') else [g])]
    else:
        z0 = P.SENS[kind]['pos'][2] - F.PT               # middle of the radar above the plate
        W_ = F.WINDOW
        holes = [(v, y(F.FOOT_D), 4.5) for v in F.NUTS[kind]]
        op = [box(-half + W_[0] + 6, z(z0 - hh + W_[1]) + 6, half - W_[0] - 6, z(z0 + hh - W_[2]) - 6).buffer(6)]
    return dict(outline=out, slots=slots, holes=holes, openings=op, bend=low + arc / 2, t=t, size=(out.bounds[2] - out.bounds[0], out.bounds[3]))


def sheet_sheet(pdf, parts, of):
    sh = Sheet(pdf, 'C2-11, C2-12, C2-13, C2-14', 'bent sheets and nut strips', 'C2-11 (1 off), C2-12 (4 off): sheet 3 mm. C2-13 (1 off): sheet 2 mm. EN AW-5754. C2-14: flat bar 8 x 6 mm', (
        'One bend of 90 deg each, inside radius = thickness. The flat contours are in the DXF files, drawn for a bend factor of 0.44 (from memory).',
        'The shop may set its own bend factor. The sizes of the bent part count.',
        'C2-11, C2-12: holes for the radar are missing on purpose. Drill them after the drawing of the radar that you bought.',
        'C2-13: 8 press nuts M4 on the side of the foot, hole after the data of the nut (5.4 mm in the model).',
        'C2-14: 1 strip of 126 mm with 4 x M4 for the front radar, 4 strips of 55.4 mm with 4 x M4 for the corner radars.'), of=of)
    for q, at in (('R0', (85, 245)), ('R1', (85, 165))):
        g = wp(F.radar_foot(q).val())
        u = P.SENS[q]
        R = P.rot((0, 0, u['rpy'][2]))
        x_, y_ = R[:, 0], R[:, 1]
        n = 'C2-11' if q == 'R0' else 'C2-12'
        d, hh, b, ff = F.radar_size(q)
        w = lambda x, y, z: np.array(u['pos'][:2] + (0,) if isinstance(u['pos'], tuple) else [*u['pos'][:2], 0]) + x * x_ + y * y_ + np.array([0, 0, z])
        f = sh.put(g, at, .5, look=tuple(x_), right=tuple(y_), title=f'{n}, from the front')
        zt = u['pos'][2] + hh - 1
        sh.dim(f(w(-d, -b, zt)), f(w(-d, b, zt)), (0, 5), f'{2 * b:.1f}', 'x')
        sh.dim(f(w(-d, -b, F.PT)), f(w(-d, -b, zt)), (-7, 0), f'{zt - F.PT:.1f}', 'y')
        sh.dim(f(w(-d, -ff, F.PT)), f(w(-d, ff, F.PT)), (0, -6), f'{2 * ff:.1f}', 'x')
        f = sh.put(g, (at[0] + 82, at[1]), .5, look=tuple(-y_), right=tuple(x_), title='from the side')
        sh.dim(f(w(-d - F.FOOT_L, -ff, F.PT)), f(w(-d, -ff, F.PT)), (0, -6), f'{F.FOOT_L:.0f}', 'x')
        sh.dim(f(w(-d - F.FOOT_D, -ff, F.PT)), f(w(-d, -ff, F.PT)), (0, -2.5), f'{F.FOOT_D:.1f}', 'x')
    g = parts['fan_plate']
    f = sh.put(g, (85, 90), .5, look=(-1, 0, 0), right=(0, -1, 0), title='C2-13, from the rear')
    b = g.val().BoundingBox()
    sh.dim(f((b.xmin, b.ymax, b.zmax)), f((b.xmin, b.ymin, b.zmax)), (0, 6), f'{b.ylen:.1f}', 'x')
    sh.dim(f((b.xmin, b.ymax, b.zmin)), f((b.xmin, b.ymax, b.zmax)), (-6, 0), f'{b.zlen:.1f}', 'y')
    f = sh.put(g, (167, 90), .5, look=(0, -1, 0), right=(1, 0, 0), title='from the side')
    sh.dim(f((b.xmin, 0, b.zmin)), f((b.xmin + F.FAN_REACH, 0, b.zmin)), (0, -5), f'{F.FAN_REACH:.1f}', 'x')
    g = wp(parts['nut_strip_r0'].val())
    f = sh.put(g, (85, 38), .5, look=(0, 0, 1), right=(0, -1, 0), title='C2-14 for the front radar, from above', hidden=False)
    b = g.val().BoundingBox()
    sh.dim(f((b.xmin, b.ymax, 0)), f((b.xmin, b.ymin, 0)), (0, -4), f'{b.ylen:.0f}', 'x')
    for i, v in enumerate(F.NUTS['R0'][:-1]):
        sh.dim(f((b.xmax, b.ymax if i == 0 else F.NUTS['R0'][i - 1], 0)), f((b.xmax, v, 0)), (0, 4), f"{(b.ymax if i == 0 else F.NUTS['R0'][i - 1]) - v:g}", 'x')
    v = F.NUTS['R1']
    l_ = F.radar_size('R1')[3] * 2 - 2
    sh.text(135, 38, f'8 wide, 6 high, M4 through, holes in the middle. For the corner radars: {l_:.1f} long,', 6)
    sh.text(135, 34, f'holes at {l_ / 2 - v[0]:.1f}, {l_ / 2 - v[1]:.1f}, {l_ / 2 - v[2]:.1f}, {l_ / 2 - v[3]:.1f} from one end.', 6)
    # flat contours
    for kind, n, o, sc in (('R0', 'C2-11 flat', (315, 245), .5), ('R1', 'C2-12 flat', (315, 178), .5), ('fan', 'C2-13 flat', (315, 110), .5)):
        q = flat(kind)
        T = lambda v, q=q, o=o: np.array(v) * sc + np.array(o) - (0, q['size'][1] * sc / 2)
        draw_flat(sh, q, T, sc)
        low = [v for v in q['holes'] if v[2] == 4.5]
        hy, xs = low[0][1], sorted({round(abs(v[0]), 1) for v in low})
        sh.text(o[0], o[1] - q['size'][1] * sc / 2 - 5, f"holes 4.5 mm: {' and '.join(f'{v:g}' for v in xs)} mm left and right of the middle, {hy:.1f} mm from the edge", 5.6, ha='center', color='#0055aa')
        sh.text(o[0], o[1] - q['size'][1] * sc / 2 - 9.5, f'{n}  1:2, bend line red', 6.5, ha='center', weight='bold')
    sh.close()


def overview(pdf, parts, of):
    sh = Sheet(pdf, 'C2-00', 'metal frame of the working pod C2', 'Assembly. Part list and heights', (), of=of)
    allp = comp([s.val() for s in parts.values()])
    sh.put(allp, (130, 175), .44, look=(1, -.8, .75), right=(.8, 1, 0), hidden=False)
    sh.text(130, 58, 'Whole frame from the front right, no scale. Boards, walls, lid and sensors left out', 7.5, ha='center', weight='bold')
    count = {}
    for n, s in parts.items():
        count.setdefault(F.number(n)[0], []).append(s.val().Volume() * F.DENS[F.number(n)[2]] * 1e3)
    names = {v[0]: v for v in F.NAMES.values()}
    rows = [(k, len(count[k]), names[k][1], names[k][3].replace(', EN AW-6082-T6 or 6061-T6', ''), f'{sum(count[k]):.0f}') for k in sorted(count)]
    sh.table(253, 281, ('Part', 'Qty', 'Name', 'Made from', 'g, all'), rows, (15, 9, 52, 62, 14), size=6, step=4.6)
    rows = [(x.order.replace('ISO ', ''), len(x.at), x.use, f'{x.torque:g}') for x in F.screws()]
    sh.table(253, 206, ('Screw', 'Qty', 'Use', 'Nm'), rows, (32, 9, 84, 14), size=6, step=4.6)
    hs = [('Top of the crossbars', 0), ('Underside of the base plate', F.PB), ('Top of the base plate, foot of all boards, posts and walls', F.PT), ('RK-PWR on 2 mm spacers', Q.PWR_Z), ('RK-NET on 4 mm spacers', Q.NET_Z), ('RK-CAR on 8 mm spacers', Q.CAR_Z), ('Camera shelves on 10 mm spacers', Q.SHELF_Z - SHELF_T), ('Underside of the ring', F.RB),
          ('Top of the ring, seat of the lid', F.RT), ('Top of the camera posts', LEDGE), ('Top of the lid plate', ZL)]
    sh.table(253, 160, ('Height above the crossbars, mm', ''), [(a, n1(b)) for a, b in hs], (100, 20), size=6, step=4.6)
    sh.close()


# ------------------------------------------------------------------ DXF
def dxf_poly(m, g, layer):
    for r in (g.exterior, *g.interiors):
        m.add_lwpolyline(list(r.simplify(.01).coords)[:-1], close=True, dxfattribs={'layer': layer})


def dxf(name, build):
    d = ezdxf.new('R2010', units=4)
    m = d.modelspace()

    def layer(n, c):
        if n not in d.layers:
            d.layers.add(n, color=c)
        return n
    build(m, layer)
    d.header['$INSUNITS'] = 4
    d.saveas(HERE / 'dxf' / f'{name}.dxf')


def cut_check():
    """Reads the DXF files back. Stops when two contours that go through the sheet cross, or when one of them is not closed."""
    n = 0
    for f in sorted((HERE / 'dxf').glob('C2-[0-9]*.dxf')):
        c = []
        for e in ezdxf.readfile(f).modelspace():
            if re.match('CUT|.*THROUGH', e.dxf.layer):
                if e.dxftype() == 'LWPOLYLINE' and not e.closed:
                    raise ValueError(f'{f.name}: open contour')
                c.append(Polygon([p[:2] for p in e.get_points()]) if e.dxftype() == 'LWPOLYLINE' else Point(e.dxf.center.x, e.dxf.center.y).buffer(e.dxf.radius, 64))
        for i, a in enumerate(c):
            if not a.is_valid or any(a.exterior.intersects(b.exterior) for b in c[:i]):
                raise ValueError(f'{f.name}: two contours cross near {a.centroid}')
        n += len(c)
    return f'{n} contours'


def dxf_files():
    def plate_(m, L):
        dxf_poly(m, F.PLATE_PLAN, L('CUT_OUTLINE', 7))
        for g in F.light_plan():
            dxf_poly(m, g, L(f'TOP_POCKET_{F.LIGHT[1]:.1f}_DEEP', 3))
        for g, z in ((F.CAR_LOW, F.PT - F.ZF - .5), (F.TROUGH.intersection(outline(0)), F.PT - F.ZF)):
            dxf_poly(m, g, L(f'TOP_POCKET_{z:.1f}_DEEP', 4))
        for _, t, pts, z in F.THREADS:
            for p in pts:
                m.add_circle(p, CORE[t] / 2, dxfattribs={'layer': L(f'TOP_{t}_BLIND_7_DEEP', 5)})
                if z < F.PT:
                    m.add_circle(p, 4.0, dxfattribs={'layer': L(f'TOP_SPOTFACE_{F.PT - z:.1f}_DEEP', 6)})
        for p in F.LUG_THREADS:
            m.add_circle(p, CORE['M6'] / 2, dxfattribs={'layer': L('BOTTOM_M6_BLIND_7_DEEP', 1)})
        for v in F.FLUSH.values():
            for p in v:
                m.add_circle(p, 2.25, dxfattribs={'layer': L('THROUGH_4.5', 2)})
                m.add_circle(p, 4.2, dxfattribs={'layer': L('BOTTOM_COUNTERSINK_90_DEG_8.4', 1)})
        for p in F.CONN_X:
            m.add_circle(p, CORE['M4'] / 2, dxfattribs={'layer': L('BOTTOM_M4_BLIND_7_DEEP', 1)})
        for p in F.WALL_X:
            m.add_circle(p, F.WALL_HOLE[0] / 2, dxfattribs={'layer': L(f'THROUGH_{F.WALL_HOLE[0]}', 2)})
            m.add_circle(p, F.WALL_HOLE[1] / 2, dxfattribs={'layer': L(f'BOTTOM_COUNTERBORE_{F.WALL_HOLE[1]}_{F.WALL_HOLE[2]}_DEEP', 1)})
        for p in F.DRAIN:
            m.add_circle(p, 3.0, dxfattribs={'layer': L('THROUGH_6', 2)})
        for sy in (1, -1):
            g = box(F.RELIEF[0], sorted((sy * F.RELIEF[1], sy * 230))[0], 230, sorted((sy * F.RELIEF[1], sy * 230))[1]).intersection(F.PLATE_PLAN)
            dxf_poly(m, g, L(f'BOTTOM_STEP_{F.RELIEF[2]:.0f}_DEEP', 1))

    def ring_(m, L):
        dxf_poly(m, F.RING_PLAN, L('CUT_OUTLINE', 7))
        for p in Q.LID_X:
            m.add_circle(p, CORE['M4'] / 2, dxfattribs={'layer': L('M4_THROUGH', 5)})
        for i in range(len(F.POST_AT)):
            for p in F.post_screws(i):
                m.add_circle(p, 2.25, dxfattribs={'layer': L('THROUGH_4.5', 2)})
                m.add_circle(p, 4.8, dxfattribs={'layer': L('TOP_COUNTERSINK_90_DEG_9.6', 1)})

    def bent_(kind):
        def f(m, L):
            q = flat(kind)
            for g in (q['outline'], *q['openings']):
                dxf_poly(m, g, L('CUT', 7))
            for x, y, d in q['holes']:
                m.add_circle((x, y), d / 2, dxfattribs={'layer': L('CUT', 7)})
            w = q['size'][0] / 2
            m.add_line((-w, q['bend']), (w, q['bend']), dxfattribs={'layer': L('BEND_90_DEG', 1)})
        return f
    def walls_(m, L):
        dxf_poly(m, F.PLATE_PLAN, L('PLATE_OUTLINE', 8))
        dxf_poly(m, F.RING_PLAN, L('RING_OUTLINE', 8))
        dxf_poly(m, F.BAND, L(f'STRIP_Z_{F.STRIP_Z[0]:.0f}_{F.STRIP_Z[1]:.0f}', 3))
        dxf_poly(m, F.SEAL_FOOT, L('STRIP_MIDDLE', 3))
        for p in F.WALL_X:
            m.add_circle(p, F.WALL_HOLE[0] / 2, dxfattribs={'layer': L('M4_FROM_BELOW', 1)})
        for i, (n, (g, a, b)) in enumerate(F.ROOM.items()):
            for q in (g.geoms if hasattr(g, 'geoms') else [g]):
                dxf_poly(m, q, L(f'ROOM_{n.replace(" ", "_").upper()}_Z_{a:g}_{b:g}', 5 + i % 3))
    (HERE / 'dxf').mkdir(exist_ok=True)
    for n, f in (('C2-01', plate_), ('C2-02', ring_), ('C2-11', bent_('R0')), ('C2-12', bent_('R1')), ('C2-13', bent_('fan')), ('C2-15', bent_('conn')), ('C2-walls', walls_)):
        dxf(n, f)


# ------------------------------------------------------------------ room for the printed walls
def wall_sheet(pdf, parts, of):
    sh = Sheet(pdf, 'C2 walls', 'room for the printed walls', 'For the split of the printed parts, no part to make', (
        'The walls stand on the strip and are held by 18 screws M4 from below, in inserts. They carry only themselves, the dome and the wind.',
        f'Holes in the plate {F.WALL_HOLE[0]} mm, so that ASA may grow. Tighten from the middle of each side, 0.6 Nm.',
        'The coloured fields are free of metal, boards and cables between the heights of the table. Contours: C2-walls.dxf.',
        'Cables with their glands, the membrane, the connector and the screws pass through the walls, see README.'), of=of)
    C = {'foot of the walls': '#7fb069', 'bosses of the inserts': '#8e6bbf', 'pad of the wall behind the connector': '#d1495b', 'wall beside the closed space': '#66a5d9', 'ledge below the ring': '#e6a23c'}
    f = lambda p: np.array((128 - p[1] * .55, 158 + p[0] * .55))
    from matplotlib.path import Path as MP
    from matplotlib.patches import PathPatch

    def field(g, **kw):
        for q in (g.geoms if hasattr(g, 'geoms') else [g]):
            v, c = [], []
            for r in (q.exterior, *q.interiors):
                a = np.array([f(p) for p in r.coords])
                v.append(a)
                c += [MP.MOVETO] + [MP.LINETO] * (len(a) - 2) + [MP.CLOSEPOLY]
            sh.ax.add_patch(PathPatch(MP(np.concatenate(v), c), **kw))
    for n, (g, a, b) in F.ROOM.items():
        field(g, facecolor=C[n], edgecolor='none', alpha=.45)
    field(F.PLATE_PLAN, facecolor='none', edgecolor='k', lw=.6)
    field(F.RING_PLAN, facecolor='none', edgecolor='#777777', lw=.4)
    field(F.BAND, facecolor='none', edgecolor='#2f6b1f', lw=.5)
    for i, p in enumerate(F.WALL_X):
        sh.ax.add_patch(plt.Circle(f(p), 1.5, fill=False, lw=.6))
        sh.text(*(f(p) + (2, 1.5)), f'V{i + 1}', 5.2, color='#0055aa')
    cross(sh, f)
    for i, (n, (g, a, b)) in enumerate(F.ROOM.items()):
        sh.ax.add_patch(plt.Rectangle((253, 268 - 7 * i), 6, 4, facecolor=C[n], alpha=.45, lw=0))
        sh.text(262, 270 - 7 * i, f'{n}: z {a:g} to {b:g}', 6.6, va='center')
    y = 268 - 7 * len(F.ROOM)
    for t in (f'green line: EPDM strip {F.STRIP:.0f} x 3 mm, pressed to 2 mm, z {F.STRIP_Z[0]:.0f} to {F.STRIP_Z[1]:.0f}. The printed foot starts at z {F.STRIP_Z[1]:.0f}.', 'black line: base plate, z 42 to 50. Grey line: lid ring, z 91 to 96.',
              'Skirt as a drip edge: outside of the plate edge with 0.8 mm gap, down to z 46.', 'Cut the fields at x = 0 and y = 0: no screw is nearer than 14 mm.'):
        sh.text(253, y, t, 6.6, va='center')
        y -= 5
    sh.table(253, y - 6, ('screw', 'x', 'y'), [(f'V{i + 1}', n1(p[0]), n1(p[1])) for i, p in enumerate(F.WALL_X)], (14, 14, 14), step=4.6)
    sh.close()


# ------------------------------------------------------------------ STEP
def step_files(parts):
    out = HERE / 'step'
    out.mkdir(exist_ok=True)
    own = {'C2-03': None, 'C2-04': F.cam_post(), 'C2-14': None}
    done = set()
    for n, s in parts.items():
        k = F.number(n)[0]
        name = k + ('_front' if n == 'nut_strip_r0' else '_corner' if n == 'nut_strip_r1' else '')
        if k in done and k != 'C2-14' or name in done:
            continue
        v = s.val()
        if k == 'C2-04':
            v = own[k].val()
        elif re.search(r'_r[1]$', n):                    # parts of a corner radar turned straight
            q = n[-2:].upper()
            R = P.rot((0, 0, P.SENS[q]['rpy'][2])).T
            v = v.translate(cq.Vector(*(-a for a in P.SENS[q]['pos']))).moved(cq.Location(cq.Plane(origin=(0, 0, 0), xDir=tuple(R[:, 0]), normal=tuple(R[:, 2]))))
        if k not in ('C2-01', 'C2-02'):                  # plate and ring keep the frame of the pod
            b = v.copy(mesh=False).BoundingBox()
            v = v.translate(cq.Vector(-b.xmin, -b.ymin, -b.zmin))
        if name == 'C2-14_corner' or n != 'nut_strip_r2' and name not in done:
            X.write_step(v, out / f'{name}.step', name)
        done |= {k, name}
    X.write_step(comp([s.val() for s in parts.values()]), out / 'C2-00_frame.step', 'C2-00')


def main():
    parts = F.build()
    dxf_files()
    print('contours that are cut through do not cross each other:', cut_check())
    step_files(parts)
    with PdfPages(HERE / 'C2-frame.pdf', metadata={'Title': 'RK1 pod, metal frame of the prototype C2', 'CreationDate': None}) as pdf:
        n = [f'{i} of 9' for i in range(1, 10)]
        overview(pdf, parts, n[0])
        plate_sheets(pdf, parts, n[1:3])
        ring_sheet(pdf, parts, n[3])
        small_sheets(pdf, parts, n[4:7])
        sheet_sheet(pdf, parts, n[7])
        wall_sheet(pdf, parts, n[8])
    print('written:', *sorted(str(p.relative_to(HERE)) for p in HERE.rglob('*') if p.suffix in ('.dxf', '.step', '.pdf')))


if __name__ == '__main__':
    main()
