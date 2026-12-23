"""Copper, pads and holes of a board as JSON for route.py. Runs in the KiCad 10 Python: python3 route_dump.py board.kicad_pcb out.json"""
import json,sys,pcbnew
pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
bd=pcbnew.LoadBoard(sys.argv[1]); mm=pcbnew.ToMM
L=['F.Cu','In1.Cu','In2.Cu','In3.Cu','In4.Cu','B.Cu']; ids=[bd.GetLayerID(l) for l in L]
X=lambda v:round(mm(v)-100,4); Y=lambda v:round(mm(v)-60,4)
out=dict(tracks=[],vias=[],pads=[],holes=[])
for t in bd.GetTracks():
    if t.GetClass()=='PCB_VIA':
        p=t.GetPosition(); out['vias'].append([t.GetNetname(),X(p.x),Y(p.y),round(mm(t.GetWidth(pcbnew.F_Cu)),3),round(mm(t.GetDrill()),3),int(t.IsLocked())])
    else:
        a,b=t.GetStart(),t.GetEnd(); out['tracks'].append([t.GetNetname(),ids.index(t.GetLayer()),X(a.x),Y(a.y),X(b.x),Y(b.y),round(mm(t.GetWidth()),4),int(t.IsLocked())])
for f in bd.GetFootprints():
    for p in f.Pads():
        ds=p.GetDrillSize(); q=p.GetPosition(); ls=[i for i,l in enumerate(ids) if p.IsOnLayer(l)]
        np=p.GetAttribute()==pcbnew.PAD_ATTRIB_NPTH
        if ds.x>0:
            out['holes'].append([X(q.x),Y(q.y),round(mm(max(ds.x,ds.y)),3),int(np)])
        if np: continue
        if not ls: continue
        ps=pcbnew.SHAPE_POLY_SET(); p.TransformShapeToPolygon(ps,ids[ls[0]],0,pcbnew.FromMM(.005),pcbnew.ERROR_OUTSIDE)
        o=ps.Outline(0); pts=[[X(o.CPoint(i).x),Y(o.CPoint(i).y)] for i in range(o.PointCount())]
        out['pads'].append([p.GetNetname(),f.GetReference(),p.GetNumber(),ls,pts,X(q.x),Y(q.y),int(ds.x>0)])
json.dump(out,open(sys.argv[2],'w')); print({k:len(v) for k,v in out.items()})
