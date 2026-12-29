"""Print files of revision F for the Bambu Lab H2C: all printed parts of the real unit, cut so that they fit.

    python make.py            plates/*.3mf, stl.zip and the pictures, checks every piece, four minutes
    python make.py --list     only pieces and plates
    python slice.py           grams and hours for README.md, PrusaSlicer has to be installed

The parts come from ../unit.py. Printer, materials, settings and nesting come from ../../prototype/print.
Housing and dome are cut into four pieces each. At every cut one half of the wall reaches 8 mm over the other, glued.
"""
import json
import math
import sys
from pathlib import Path

F = Path(__file__).resolve().parent
sys.path[:0] = [str(F.parent), str(F.parents[1] / 'prototype' / 'print')]
sys.dont_write_bytecode = True
import printer as pr
import unit as U
from pieces import Piece, equal, move_by
from plates import brim, nest, stl, write_3mf, write_zip
from solids import *

WALL, DOME, SMALL = 'C2 wall', 'C2 dome', 'C2 small'
FAR, LAP, GAP = 600.0, 8.0, .25
CUT = 25.0                                               # x of the cut in the sides of the housing, between two vents
CORNER = dict(A=('front left', 1, 1), B=('front right', 1, -1), C=('rear left', -1, 1), D=('rear right', -1, -1))
UP, DOWN = (0, 0, 1), (0, 0, -1)
sol = lambda s: solid(s.val() if hasattr(s, 'val') else s, .05, .2).simplify(.02)       # the dome has far more triangles than a print needs


def four(m, mid, x0):
    """Four pieces with half laps. mid: body up to the middle of the wall, outside of it is the outer half. The front and the left reach over the others outside."""
    outer, inner = m - mid[0], m ^ mid[1]

    def cell(sx, sy, d):
        x, y = (x0 + d, FAR) if sx > 0 else (-FAR, x0 + d), (d, FAR) if sy > 0 else (-FAR, d)
        return box(x[0], y[0], -10, x[1], y[1], 400)
    out = {}
    for k, (_, sx, sy) in CORNER.items():
        a = box(*((x0 if sx > 0 else -FAR), (0 if sy > 0 else -FAR), -10, (FAR if sx > 0 else x0), (FAR if sy > 0 else 0), 400))
        b = box(*((x0 - LAP if sx > 0 else -FAR), (-LAP if sy > 0 else -FAR), -10, (FAR if sx > 0 else x0 - LAP - GAP), (FAR if sy > 0 else -LAP - GAP), 400))
        out[k] = join([inner ^ a, outer ^ b, m ^ a ^ b])
    return out


def whole(name, m):
    """The piece without crumbs. A crumb above 30 mm3 is a mistake in the cut."""
    d = sorted(m.decompose(), key=lambda q: -q.volume())
    if len(d) > 1 and d[1].volume() > 30:
        raise ValueError(f'{name}: loose piece of {d[1].volume():.0f} mm3 at {np.round(d[1].bounding_box(), 1)}')
    return d[0]


def pieces():
    out = []

    def add(no, letter, title, m, job, down, **kw):
        out.append(Piece('F', f'F-{no:02d}', letter, title, whole(title, m), job, down=down, text=False, **kw))
    s = sol(U.skin())
    h = lambda g: sol(U.octagon(2.0 - g, U.Z0 - 5, U.FLANGE[0] + 2.25 + g))
    for k, m in four(s, (h(GAP / 2), h(-GAP / 2)), CUT).items():
        add(1, k, f'housing, {CORNER[k][0]}', m, WALL, UP, support=True, plate=f'housing {CORNER[k][0]}', spin=0)
    d = sol(U.T.dome())
    mid = [sol(U.T.dome_solid(U.DOME_T / 2 + g)) for g in (-GAP / 2, GAP / 2)]
    a = math.radians(pr.DOME_STAND['tilt'])
    for k, m in four(d, mid, 0.0).items():
        add(2, k, f'dome, {CORNER[k][0]}', m, DOME, (0, math.cos(a) * CORNER[k][2], math.sin(a)), support=True, plate='dome ' + CORNER[k][0].split()[0], sink=pr.DOME_STAND['sink'])
    for no, top, title in ((7, False, 'air guide'), (8, True, 'air guide top')):
        m = sol(U.hopper(top))
        for k, y0, y1 in (('L', 0, FAR), ('R', -FAR, 0)):
            add(no, k, f"{title}, {'left' if k == 'L' else 'right'}", m ^ box(-FAR, y0, 0, FAR, y1, 400), SMALL, UP if top else DOWN, support=True, plate='air guide', brim=8)
        if top:                                          # strap of 2 mm inside, glued over the cut
            b = m ^ box(-FAR, -10, U.SPLIT + 12, FAR, 10, 400)
            add(no, 'S', 'strap of the air guide', max((b.translate((0, 0, -2.2)) - m - b.translate((0, 0, .2))).decompose(), key=lambda q: q.volume()), SMALL, UP, plate='air guide')
    m = sol(U.T.intake_mesh())
    for k, y0, y1 in (('L', 0, FAR), ('R', -FAR, 0)):
        add(30, k, f"mesh of the air intake, {'left' if k == 'L' else 'right'}", m ^ box(-FAR, y0, 0, FAR, y1, 400), SMALL, DOWN, plate='air intake', brim=3)
    for i, c in enumerate(U.T.dome_caps(), 1):
        add(31, str(i), f'cap of dome screw {i}', sol(c), SMALL, DOWN, plate='air intake')
    add(10, '', 'rear grille', sol(U.grille()), SMALL, (-1, 0, 0), plate='small parts')
    add(13, '', 'holder of the data drive', sol(U.drive_holder()), SMALL, DOWN, plate='small parts', more=[move_by((0, 30, 0))])
    n7 = [move_by((0, 60.0 * i, 0)) for i in range(1, 7)]
    add(20, '', 'camera holder', sol(U.camera_holder()), SMALL, (-1, 0, 0), plate='small parts', more=n7, support=True)
    add(21, '', 'camera hood', sol(U.camera_hood()), SMALL, (-1, 0, 0), plate='small parts', more=n7)
    add(23, '', 'cap in place of the lidar', sol(U.lidar_cap()), SMALL, UP, plate='small parts')
    add(24, '', 'radar cover', sol(U.panel('R1', -2.35, 0, 0)), SMALL, tuple(-v for v in cover_out()), plate='covers', more=[move_by((0, 0, 60.0 * i)) for i in range(1, 4)])
    add(25, '', 'service hatch', sol(U.service_hatch()), SMALL, (-1, 0, 0), plate='covers')
    for no, i, t in ((26, 0, 'short'), (27, 4, 'long')):
        add(no, '', f'post of the dome, {t}', sol(U.dome_post(i)), SMALL, DOWN, plate='small parts', more=[move_by((30.0 * j, 0, 0)) for j in range(1, 4)])
    w = 27.0                                             # test piece: window of the rear camera with the rim and one hole for a dome post
    x, y, z = U.P.SENS['C4']['pos']
    add(91, '', 'test piece, corner of the housing', s ^ box(-FAR, y - w, z - w, -A_MIN, y + w, 200), WALL, UP, support=True, plate='test first')
    add(90, '', 'test piece, lap joint', out[0].placed()[0] ^ box(CUT - LAP - 22, 200, 95, CUT + 22, 300, 200), WALL, UP, support=True, plate='test first')
    add(92, '', 'test piece, lap joint, other side', out[2].placed()[0] ^ box(CUT - LAP - 22, 200, 95, CUT + 22, 300, 200), WALL, UP, support=True, plate='test first')
    return out


A_MIN = 160.0                                            # the test piece reaches this far to the middle


def cover_out():
    """Direction out of the front left radar cover."""
    a, b = (np.array(U.at(U.bx(x, x + .1, -.05, .05, -.05, .05), 'R1').Center().toTuple()) for x in (0.0, 100.0))
    return (b - a) / np.linalg.norm(b - a)


ORDER = ['test first', 'housing', 'dome', 'covers', 'air guide', 'air intake', 'small parts']


def layout(ps):
    g = {}
    for p in ps:
        g.setdefault((p.plate, p.job), []).append(p)
    out = []
    for (name, job), q in sorted(g.items(), key=lambda t: next(i for i, k in enumerate(ORDER) if t[0][0].startswith(k))):
        out += nest(q, 'F', name, job)
    for i, p in enumerate(out, 1):
        p.no = i
    return out


def pictures(ps, plates):
    from pictures import view
    from show_print import colour, plate_view, sheet
    sheet([plate_view(F / 'plates' / q.file, dict(file=q.file), 520, -90, 50) for q in plates], 4, F / 'plates.jpg', 420e3)
    items = []
    for p in ps:
        if p.pid in ('F-01', 'F-02'):
            _, sx, sy = CORNER[p.letter]
            m = p.placed()[0].translate((sx * 40, sy * 40, 130 if p.pid == 'F-02' else 0))
            items.append((*arrays(m), colour('ABCD'.index(p.letter))))
    sheet([view(items, az=a, el=e, size=900, ratio=.9) for a, e in ((-40, 28), (-40, -28))], 2, F / 'pieces.jpg', 300e3)


def check(ps):
    """Every piece is one closed body. Put together, the pieces fill their part up to the gaps for the glue, and none is inside another."""
    whole_ = {'F-01': sol(U.skin()), 'F-02': sol(U.T.dome()), 'F-07': sol(U.hopper()), 'F-08': sol(U.hopper(True)), 'F-30': sol(U.T.intake_mesh())}
    bad = 0
    for p in ps:
        n = len(p.m.decompose())
        if n != 1 or p.m.volume() < 100:
            bad += 1
            print('FAIL', p.short, p.title, n, 'bodies')
    for k, m in whole_.items():
        q = [p for p in ps if p.pid == k and p.letter != 'S']
        at = [p.placed()[0] for p in q]
        lost, more = (m - join(at)).volume(), (join(at) - m).volume()
        lap = sum((a ^ b).volume() for i, a in enumerate(at) for b in at[:i])
        big = max([q.volume() for q in (join(at) - m).decompose()] + [0.0])      # rounding leaves thin splinters
        ok = lost < .03 * m.volume() and more < 50 and big < 1 and lap < 5
        bad += not ok
        print('ok  ' if ok else 'FAIL', f'{k}: {len(q)} pieces, {lost / m.volume():.1%} of the part is gap for the glue, {more:.0f} mm3 too much, {lap:.0f} mm3 of overlap', flush=True)
    print('FAILED' if bad else 'all pieces closed, all parts complete')


def main():
    ps = pieces()
    plates = layout(ps)
    for q in plates:
        print(f'{q.file:34s} {q.job:9s} {q.side:5s} {len(q.items):3d} pieces, {max(p.size[2] for p, *_ in q.items):4.0f} mm high', flush=True)
    for p in ps:
        print(f'{p.short:8s} {p.title:36s} x{p.count} {p.size.round(1)} {p.m.volume() / 1000:.1f} cm3', flush=True)
    if '--list' in sys.argv:
        return ps, plates
    check(ps)
    (F / 'plates').mkdir(exist_ok=True)
    for f in (F / 'plates').glob('F-*.3mf'):
        f.unlink()
    for q in plates:
        by = {}
        for p, M in q.matrices():
            by.setdefault(p.name, (p, []))[1].append(M)
        write_3mf(F / 'plates' / q.file, f'RK1 revision F, plate {q.no}: {q.name}', [(f'{p.short} {p.title}', p.m, Ms) for p, Ms in by.values()])
    pictures(ps, plates)
    write_zip(F / 'stl.zip', [(f"{p.short}-{p.title.replace(', ', '-').replace(' ', '-')}.stl", stl(p.m, f'{p.short} {p.title}')) for p in ps])
    (F / 'plates.json').write_text(json.dumps([dict(file=q.file, name=q.name, job=q.job, support=any(p.support for p, *_ in q.items), brim=max(brim(p) for p, *_ in q.items), high=round(float(max(p.size[2] for p, *_ in q.items))),
                                                    pieces=[[k, sum(p.short == k for p, *_ in q.items)] for k in dict.fromkeys(p.short for p, *_ in q.items)]) for q in plates], indent=0) + '\n')
    return ps, plates


if __name__ == '__main__':
    main()
