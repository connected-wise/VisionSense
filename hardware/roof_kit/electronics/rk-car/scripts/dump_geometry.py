#!/usr/bin/env python3
"""Write tracks, vias, pads and zone fills of a board to a pickle. Run with the KiCad 10 Python.

usage: dump_geometry.py <board> <out.pkl>
"""
import pickle
import sys

import pcbnew

pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
mm = pcbnew.ToMM
LAYERS = ['F.Cu'] + [f'In{i}.Cu' for i in range(1, 9)] + ['B.Cu']


def polys(ps):
    out = []
    for i in range(ps.OutlineCount()):
        o = ps.Outline(i)
        ring = [(mm(o.CPoint(j).x), mm(o.CPoint(j).y)) for j in range(o.PointCount())]
        holes = []
        for h in range(ps.HoleCount(i)):
            q = ps.Hole(i, h)
            holes.append([(mm(q.CPoint(j).x), mm(q.CPoint(j).y)) for j in range(q.PointCount())])
        out.append((ring, holes))
    return out


def main(src, dst):
    b = pcbnew.LoadBoard(src)
    d = dict(tracks=[], vias=[], rings=[], pads=[], zones=[], parts=[], padshapes=[], padholes=[])
    for t in b.Tracks():
        if t.GetClass() == 'PCB_VIA':
            p = t.GetPosition()
            d['vias'].append((mm(p.x), mm(p.y), mm(t.GetWidth(pcbnew.F_Cu)), mm(t.GetDrillValue()), t.GetNetname()))
            d['rings'].append([x for x in LAYERS if t.FlashLayer(b.GetLayerID(x))])                  # layers with a copper ring
        else:
            s, e = t.GetStart(), t.GetEnd()
            mid = (mm(t.GetMid().x), mm(t.GetMid().y)) if t.GetClass() == 'PCB_ARC' else None
            d['tracks'].append((mm(s.x), mm(s.y), mm(e.x), mm(e.y), mm(t.GetWidth()), t.GetLayerName(), t.GetNetname(), mid,
                                mm(t.GetLength()), t.GetNetClassName()))
    for f in b.Footprints():
        p = f.GetPosition()
        d['parts'].append((f.GetReference(), f.GetValue(), mm(p.x), mm(p.y), f.GetOrientationDegrees(), f.IsFlipped(), f.IsDNP(), f.GetFPIDAsString()))
        for q in f.Pads():
            p = q.GetPosition()
            side = [x for x in ('F.Cu', 'B.Cu') if q.IsOnLayer(b.GetLayerID(x))]
            d['pads'].append((f.GetReference(), q.GetNumber(), q.GetNetname(), mm(p.x), mm(p.y), tuple(side), mm(q.GetSizeX()), mm(q.GetSizeY()),
                              q.GetOrientationDegrees() % 360, mm(q.GetDrillSize().x), int(q.GetShape()), mm(q.GetPadToDieLength())))
            for x in LAYERS:                       # true outline of the pad on every copper layer it has
                if q.FlashLayer(b.GetLayerID(x)):
                    ps = pcbnew.SHAPE_POLY_SET()
                    q.TransformShapeToPolygon(ps, b.GetLayerID(x), 0, 1000, pcbnew.ERROR_OUTSIDE)
                    d['padshapes'].append((f.GetReference(), q.GetNumber(), q.GetNetname(), x, polys(ps)))
            if q.GetDrillSize().x:
                s = q.GetDrillSize()
                d['padholes'].append((f.GetReference(), q.GetNumber(), q.GetNetname(), mm(p.x), mm(p.y), mm(s.x), mm(s.y), q.GetOrientationDegrees() % 360,
                                      q.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH))
    for z in b.Zones():
        if not z.GetIsRuleArea():
            for lay in z.GetLayerSet().Seq():
                d['zones'].append((z.GetNetname(), b.GetLayerName(lay), polys(z.GetFilledPolysList(lay)), z.m_Uuid.AsString()))
    pickle.dump(d, open(dst, 'wb'))


if __name__ == '__main__':
    main(*sys.argv[1:3])
