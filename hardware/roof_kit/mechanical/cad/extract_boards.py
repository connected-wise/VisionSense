"""Read outline, holes and large parts of the finished boards from the KiCad files into boards.json. Run with the Python of KiCad 10:

    python3 extract_boards.py boards.json RK-PWR=../../electronics/rk-pwr/rk-pwr.kicad_pcb RK-NET=... RK-NAV=...

Positions are in mm from the upper left corner of the board outline, x right, y down, seen from the top side. Outlines of parts are
rounded to 1 mm. Parts that the list of materials beside the board (fab/<board>-bom.csv) marks as not fitted are left out.
"""
import csv
import json
import sys
from pathlib import Path

import pcbnew

pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
F = 1e-6


def mm(v):
    return round(round(v, 2))


def unfitted(path):
    p = Path(path)
    with open(p.parent / 'fab' / f'{p.stem}-bom.csv', encoding='utf-8') as f:
        return {r for row in csv.DictReader(f) if row['Fitted'].strip().lower() == 'no' for r in row['References'].split()}


def read(path):
    b, skip = pcbnew.LoadBoard(str(path)), unfitted(path)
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
                q = p.GetPosition(); holes.append([round(q.x * F - x0, 2), round(q.y * F - y0, 2), round(p.GetDrillSize().x * F, 2)])
        side = 'T' if fp.GetLayer() == pcbnew.F_Cu else 'B'
        c = fp.GetCourtyard(fp.GetLayer())
        bb = c.BBox() if c.OutlineCount() else fp.GetBoundingBox(False)
        w, h = bb.GetWidth() * F, bb.GetHeight() * F
        if r in skip or r.startswith('JP') or 'Cover_Land' in n:                  # jumpers and bare copper are flat
            continue
        if r[0] in 'JLK' or w * h > 60 or r[:2] in ('SW', 'BT', 'PS'):
            parts.append(dict(ref=r, fp=n, side=side, x0=mm(bb.GetLeft() * F - x0), y0=mm(bb.GetTop() * F - y0),
                              x1=mm(bb.GetRight() * F - x0), y1=mm(bb.GetBottom() * F - y0)))
    parts.sort(key=lambda q: (q['ref'].rstrip('0123456789'), int('0' + q['ref'].lstrip('ABCDEFGHIJKLMNOPQRSTUVWXYZ'))))      # the board file keeps no fixed order
    return dict(size=[round(x1 - x0, 2), round(y1 - y0, 2)], holes=sorted(holes), parts=parts)


if __name__ == '__main__':
    out = {}
    for a in sys.argv[2:]:
        k, p = a.split('=')
        out[k] = read(p)
    text = ',\n'.join(f' "{k}": {{"size": {json.dumps(v["size"])}, "holes": {json.dumps(v["holes"])}, "parts": [\n  '
                      + ',\n  '.join(json.dumps(p) for p in v['parts']) + ']}' for k, v in out.items())
    Path(sys.argv[1]).write_text('{\n' + text + '\n}\n', encoding='utf-8')
