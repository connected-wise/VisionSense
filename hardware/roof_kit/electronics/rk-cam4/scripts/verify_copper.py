"""Prove that the GMSL2 and CSI-2 copper did not change. Runs inside KiCad's Python.

usage: verify_copper.py <upstream .kicad_pcb> <rk-cam4 .kicad_pcb> <result.json>

Compared as exact sets in nanometres: every track, arc, via and pad on the high speed nets, every
rule area (keep-out), the stackup thicknesses, and the filled copper of In1.Cu and In2.Cu within 1 mm of
those tracks (the reference planes). Also counts foreign copper that came closer than 0.5 mm.
"""
import json
import re
import sys

import pcbnew

pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
HS = re.compile(r'^/(Connectors/PoC[A-D]|Deserializer/SIO[A-D]_[PN]|(Connectors|Deserializer)/CSI[01]\..*)$')
MM = 1000000


def pt(v):
    return [v.x, v.y]


def load(path):
    b = pcbnew.LoadBoard(path)
    name = lambda n: n.replace('/Deserializer/CSI', '/Connectors/CSI')
    s = dict(track=set(), via=set(), pad=set(), keepout=set())
    for t in b.GetTracks():
        if not HS.match(t.GetNetname()):
            continue
        n = name(t.GetNetname())
        if t.GetClass() == 'PCB_VIA':
            s['via'].add((n, *pt(t.GetPosition()), t.GetWidth(pcbnew.F_Cu), t.GetDrillValue()))
        else:
            ends = sorted([tuple(pt(t.GetStart())), tuple(pt(t.GetEnd()))])
            mid = tuple(pt(t.GetMid())) if t.GetClass() == 'PCB_ARC' else ()
            s['track'].add((n, b.GetLayerName(t.GetLayer()), t.GetWidth(), *ends[0], *ends[1], *mid))
    for f in b.GetFootprints():
        for p in f.Pads():
            if HS.match(p.GetNetname()):
                size = pt(p.GetSize()) if not p.IsOnLayer(pcbnew.In1_Cu) else pt(p.GetSize(pcbnew.F_Cu))
                s['pad'].add((f.GetReference(), p.GetNumber(), name(p.GetNetname()), *pt(p.GetPosition()), *size, int(p.GetOrientation().AsTenthsOfADegree()) % 1800))
    for z in b.Zones():
        if z.GetIsRuleArea():
            o = z.Outline().COutline(0)
            s['keepout'].add((','.join(sorted(b.GetLayerName(la) for la in z.GetLayerSet().Seq())), *[c for i in range(o.PointCount()) for c in pt(o.CPoint(i))]))
    return b, s


def area(poly):
    return poly.Area() / MM / MM


def corridor(b, grow):
    """Union of all high speed tracks, widened on each side."""
    out = {}
    for la in (pcbnew.F_Cu, pcbnew.B_Cu):
        s = pcbnew.SHAPE_POLY_SET()
        for t in b.GetTracks():
            if HS.match(t.GetNetname()) and t.GetClass() != 'PCB_VIA' and t.GetLayer() == la:
                t.TransformShapeToPolygon(s, la, grow, 5000, pcbnew.ERROR_INSIDE)
        s.Simplify()
        out[la] = s
    return out


def plane(b, la, window):
    s = pcbnew.SHAPE_POLY_SET()
    for z in b.Zones():
        if not z.GetIsRuleArea() and z.IsOnLayer(la) and z.HasFilledPolysForLayer(la):
            s.BooleanAdd(pcbnew.SHAPE_POLY_SET(z.GetFilledPolysList(la)))
    s.BooleanIntersection(window)
    return s


up, new, dst = sys.argv[1:4]
bu, su = load(up)
bn, sn = load(new)
res, ok = {}, True
for k in su:
    lost, extra = su[k] - sn[k], sn[k] - su[k]
    res[k] = dict(upstream=len(su[k]), rk_cam4=len(sn[k]), lost=len(lost), new=len(extra))
    ok = ok and not lost and not extra
    print(f'{k:8} upstream {len(su[k]):4}  rk-cam4 {len(sn[k]):4}  lost {len(lost)}  new {len(extra)}')
    for x in sorted(lost)[:4]:
        print('   lost', x)
    for x in sorted(extra)[:4]:
        print('   new ', x)

# reference planes: F.Cu refers to In1, B.Cu to In2
bu.BuildConnectivity()
pcbnew.ZONE_FILLER(bu).Fill(bu.Zones())
cu = corridor(bu, MM)
for la, ref in ((pcbnew.F_Cu, pcbnew.In1_Cu), (pcbnew.B_Cu, pcbnew.In2_Cu)):
    if not cu[la].OutlineCount():
        continue
    a, c = plane(bu, ref, cu[la]), plane(bn, ref, cu[la])
    d1, d2 = pcbnew.SHAPE_POLY_SET(a), pcbnew.SHAPE_POLY_SET(c)
    d1.BooleanSubtract(c)
    d2.BooleanSubtract(a)
    n = bu.GetLayerName(ref)
    res[f'plane_{n}'] = dict(upstream_mm2=round(area(a), 2), rk_cam4_mm2=round(area(c), 2), lost_mm2=round(area(d1), 3), new_mm2=round(area(d2), 3))
    print(f'{n} under high speed tracks on {bu.GetLayerName(la)}, 1 mm to each side: {area(a):.2f} mm2 -> {area(c):.2f} mm2, lost {area(d1):.3f}, new {area(d2):.3f}')

# new foreign copper on the signal layer near the tracks
old = {t.m_Uuid.AsString() for t in bu.GetTracks()}
near = {}
band = corridor(bn, MM // 2)
for t in bn.GetTracks():
    if t.m_Uuid.AsString() in old or HS.match(t.GetNetname()):
        continue
    for la in (pcbnew.F_Cu, pcbnew.B_Cu):
        if t.IsOnLayer(la):
            s = pcbnew.SHAPE_POLY_SET()
            t.TransformShapeToPolygon(s, la, 0, 5000, pcbnew.ERROR_INSIDE)
            s.BooleanIntersection(band[la])
            if s.OutlineCount():
                near.setdefault(t.GetNetname(), []).append([round(v / MM, 2) for v in pt(t.GetPosition())])
res['new_copper_within_0.5mm'] = {k: len(v) for k, v in near.items()}
print('new copper within 0.5 mm of high speed tracks:', near or 'none')
st = lambda b: round(b.GetDesignSettings().GetBoardThickness() / MM, 3)
res['board_thickness_mm'] = [st(bu), st(bn)]
ok = ok and st(bu) == st(bn)
bb = bn.GetBoardEdgesBoundingBox()
tr = list(bn.GetTracks())
length = {}
for t in tr:
    if HS.match(t.GetNetname()) and t.GetClass() != 'PCB_VIA':
        length[t.GetNetname()] = length.get(t.GetNetname(), 0) + t.GetLength() / MM
json.dump(dict(ok=ok, length_mm={k: round(v, 2) for k, v in sorted(length.items())}, high_speed=res, size_mm=[round(bb.GetWidth() / MM - .1, 2), round(bb.GetHeight() / MM - .1, 2)],
               segments=sum(t.GetClass() != 'PCB_VIA' for t in tr), vias=sum(t.GetClass() == 'PCB_VIA' for t in tr)), open(dst, 'w'), indent=1)
print('high speed copper unchanged' if ok else 'HIGH SPEED COPPER CHANGED')
