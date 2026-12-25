"""Checks the distance between the cable side of the Ethernet magnetics and all other copper, across all layers.

    python check_isolation.py [board.kicad_pcb]

The KiCad rule "cable side isolation" compares copper only with copper on the same layer. This script puts all layers on top of each
other: tracks, vias, pads and filled areas of the cable side nets against those of every other net. The dielectric between two layers
is as thin as 0.1 mm, so copper of the two sides must not overlap at all in the top view. Exit code 0 means that the distance in the
top view is at least LIMIT everywhere.
"""
import os
import sys

LIMIT = 1.49                    # mm, 1.5 mm design rule minus the rounding of filled areas
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu']
HERE = os.path.dirname(os.path.abspath(__file__))


def is_line(n):
    """Same nets as the net class LINE in rk_net.py."""
    return n == 'CHASSIS' or n[:3] in ('BS2', 'BS3', 'BS4', 'BS5') or (n[:1] == 'L' and n[1:2] in '2345' and n[2:3] in 'ABCD' and n[3:4] == '_') \
        or (n[:2] == 'CT' and n[2:3] in '2345' and n.split('_')[-1] in ('15', '16', '21', '22'))


def main(path):
    import pcbnew
    pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
    bd = pcbnew.LoadBoard(path)
    ids = [bd.GetLayerID(l) for l in LAYERS]
    mm, nm = pcbnew.ToMM, pcbnew.FromMM
    side = {k: [pcbnew.SHAPE_POLY_SET() for _ in ids] for k in (True, False)}
    names = set()
    tol = nm(.002)
    for t in bd.GetTracks():
        for i, l in enumerate(ids):
            if t.IsOnLayer(l):
                t.TransformShapeToPolygon(side[is_line(t.GetNetname())][i], l, 0, tol, pcbnew.ERROR_OUTSIDE)
    for f in bd.GetFootprints():
        for p in f.Pads():
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH or not p.GetNetname():       # holes and fiducials
                continue
            if is_line(p.GetNetname()):
                names.add(p.GetNetname())
            for i, l in enumerate(ids):
                if p.IsOnLayer(l):
                    p.TransformShapeToPolygon(side[is_line(p.GetNetname())][i], l, 0, tol, pcbnew.ERROR_OUTSIDE)
    for z in bd.Zones():
        if z.GetIsRuleArea():
            continue
        for i, l in enumerate(ids):
            if z.IsOnLayer(l):
                side[is_line(z.GetNetname())][i].Append(z.GetFilledPolysList(l))
    for k in side:
        for s in side[k]:
            s.Simplify()
    print(f'{len(names)} cable side nets')
    bad = 0
    for i, a in enumerate(LAYERS):
        big = pcbnew.SHAPE_POLY_SET(side[True][i])
        big.Inflate(nm(LIMIT), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, nm(.005))
        row = []
        for j, b in enumerate(LAYERS):
            c = pcbnew.SHAPE_POLY_SET(big)
            c.BooleanIntersection(side[False][j])
            area = c.Area() / 1e12
            row.append(f'{area:.3f}')
            if area > 1e-4:
                bad += 1
                for o in range(c.OutlineCount()):
                    r = c.Outline(o).BBox()
                    print(f'  cable side {a} is closer than {LIMIT} mm to other copper on {b}: x {mm(r.GetLeft()) - 100:.2f} to {mm(r.GetRight()) - 100:.2f}, y {mm(r.GetTop()) - 60:.2f} to {mm(r.GetBottom()) - 60:.2f}')
        print(f'{a:7s} other copper inside the limit, mm2 per layer: ' + '  '.join(row))
    print('PASS' if not bad else f'FAIL, {bad} layer pairs')
    return bool(bad)


if __name__ == '__main__':
    if len(sys.argv) > 2 and sys.argv[1] == '--inside':
        sys.exit(main(sys.argv[2]))
    sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
    from kigen.build import inner, k10
    board = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.join(HERE, 'rk-net.kicad_pcb')
    prl = os.path.splitext(board)[0] + '.kicad_prl'
    had = os.path.exists(prl)
    r = k10('python3', inner(os.path.abspath(__file__)), '--inside', inner(board), check=False)
    print(r.stdout + r.stderr, end='')
    if not had and os.path.exists(prl):          # local settings file that KiCad writes when it opens a board
        os.remove(prl)
    sys.exit(r.returncode)
