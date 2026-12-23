"""Read outline, mounting holes and connector positions from the KiCad boards. Run with the KiCad Python:

    python3 extract_boards.py OUT.json RK-PWR=path.kicad_pcb RK-NET=path.kicad_pcb ...

Positions are relative to the upper left corner of the board outline, x right, y down, seen from the top side.
"""
import json
import sys

import pcbnew

pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
F = 1e-6


def read(path):
    b = pcbnew.LoadBoard(path)
    xs, ys = [], []
    for d in b.GetDrawings():
        if d.GetLayer() == pcbnew.Edge_Cuts:
            for p in (d.GetStart(), d.GetEnd()):
                xs.append(p.x * F); ys.append(p.y * F)
    if xs:
        x0, y0, x1, y1 = min(xs), min(ys), max(xs), max(ys)
    else:
        bb = b.GetBoardEdgesBoundingBox(); x0, y0, x1, y1 = bb.GetLeft() * F, bb.GetTop() * F, bb.GetRight() * F, bb.GetBottom() * F
    holes, parts = [], []
    for fp in b.GetFootprints():
        r, n = fp.GetReference(), fp.GetFPIDAsString().split(':')[-1]
        big = [p for p in fp.Pads() if max(p.GetDrillSize().x, p.GetDrillSize().y) * F >= 2.0]
        npth = len(list(fp.Pads())) <= 10 and big and ('ole' in n or 'pacer' in n or 'MH' in r or r.startswith('H') or 'tandoff' in n)
        if npth:
            for p in big[:1]:
                q = p.GetPosition(); holes.append([round(q.x * F - x0, 2), round(q.y * F - y0, 2), round(p.GetDrillSize().x * F, 2), r, n])
        side = 'T' if fp.GetLayer() == pcbnew.F_Cu else 'B'
        c = fp.GetCourtyard(fp.GetLayer())
        bb = c.BBox() if c.OutlineCount() else fp.GetBoundingBox(False)
        w, h = bb.GetWidth() * F, bb.GetHeight() * F
        if r[0] in 'JLK' or w * h > 60 or r[:2] in ('SW', 'BT', 'PS'):
            parts.append(dict(ref=r, val=fp.GetValue()[:40], fp=n, side=side, x0=round(bb.GetLeft() * F - x0, 2), y0=round(bb.GetTop() * F - y0, 2),
                              x1=round(bb.GetRight() * F - x0, 2), y1=round(bb.GetBottom() * F - y0, 2), rot=fp.GetOrientationDegrees()))
    return dict(size=[round(x1 - x0, 2), round(y1 - y0, 2)], holes=holes, parts=parts)


if __name__ == '__main__':
    out = {}
    for a in sys.argv[2:]:
        k, p = a.split('=')
        try:
            out[k] = read(p)
        except Exception as e:          # a board that is not there yet keeps its block model
            print(k, 'skipped:', e)
    json.dump(out, open(sys.argv[1], 'w'), indent=1)
