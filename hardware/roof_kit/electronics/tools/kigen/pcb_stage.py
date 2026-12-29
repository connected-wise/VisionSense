"""Runs under KiCad's own Python (pcbnew). Usage: pcb_stage.py create|finish <build.json>"""
import json
import math
import os
import sys

import pcbnew

pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
MM = pcbnew.FromMM
D = json.load(open(sys.argv[2]))
OX, OY = 100.0, 60.0
PCB = D['pcb']


def V(x, y):
    return pcbnew.VECTOR2I(MM(x + OX), MM(y + OY))


def layer(bd, name):
    return bd.GetLayerID(name)


def net(bd, name):
    n = bd.FindNet(name)
    if n is None or n.GetNetCode() <= 0:
        n = pcbnew.NETINFO_ITEM(bd, name)
        bd.Add(n)
    return n


def chain(poly):
    c = pcbnew.SHAPE_LINE_CHAIN()
    for x, y in poly:
        c.Append(V(x, y))
    c.SetClosed(True)
    return c


def zone(bd, z, outline):
    zn = pcbnew.ZONE(bd)
    ls = pcbnew.LSET()
    for l in z['layers']:
        ls.AddLayer(layer(bd, l))
    zn.SetLayerSet(ls)
    zn.AddPolygon(chain(z.get('poly') or outline))
    zn.SetNet(net(bd, z['net']))
    zn.SetAssignedPriority(int(z['priority']))
    zn.SetLocalClearance(MM(z['clearance']))
    zn.SetMinThickness(MM(z['min_width']))
    zn.SetThermalReliefGap(MM(z['thermal_gap']))
    zn.SetThermalReliefSpokeWidth(MM(max(z['thermal_width'], z['min_width'])))
    zn.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL if z['solid'] else pcbnew.ZONE_CONNECTION_THERMAL)
    zn.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    zn.SetZoneName(f"{z['net']}_{'_'.join(l.replace('.Cu', '') for l in z['layers'])}")
    bd.Add(zn)
    return zn


def add_track(bd, t):
    for a, b in zip(t['pts'], t['pts'][1:]):
        if math.hypot(a[0] - b[0], a[1] - b[1]) < 1e-4:
            continue
        k = pcbnew.PCB_TRACK(bd)
        k.SetStart(V(*a)); k.SetEnd(V(*b)); k.SetWidth(MM(t['width'])); k.SetLayer(layer(bd, t['layer']))
        k.SetNet(net(bd, t['net'])); k.SetLocked(True)
        bd.Add(k)


def add_via(bd, v, locked=True):
    k = pcbnew.PCB_VIA(bd)
    k.SetPosition(V(v['x'], v['y'])); k.SetWidth(MM(v['d'])); k.SetDrill(MM(v['drill']))
    k.SetNet(net(bd, v['net'])); k.SetLocked(locked)
    bd.Add(k)


def text(bd, t):
    k = pcbnew.PCB_TEXT(bd)
    k.SetText(t['s']); k.SetPosition(V(t['x'], t['y'])); k.SetLayer(layer(bd, t['layer']))
    k.SetTextSize(pcbnew.VECTOR2I(MM(t['size']), MM(t['size']))); k.SetTextThickness(MM(t['size'] * (.2 if t.get('bold') else .15)))
    k.SetTextAngleDegrees(t['rot'])
    j = {'center': pcbnew.GR_TEXT_H_ALIGN_CENTER, 'left': pcbnew.GR_TEXT_H_ALIGN_LEFT, 'right': pcbnew.GR_TEXT_H_ALIGN_RIGHT}[t.get('justify', 'center')]
    k.SetHorizJustify(j)
    if t['layer'].startswith('B.'):
        k.SetMirrored(True)
    bd.Add(k)


def create():
    bd = pcbnew.LoadBoard(PCB)
    outline = D['outline']
    r = D['corner']
    lay = pcbnew.Edge_Cuts

    def seg(a, b):
        s = pcbnew.PCB_SHAPE(bd); s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(V(*a)); s.SetEnd(V(*b)); s.SetLayer(lay); s.SetWidth(MM(.05)); bd.Add(s)

    def arc(a, m, b):
        s = pcbnew.PCB_SHAPE(bd); s.SetShape(pcbnew.SHAPE_T_ARC)
        s.SetArcGeometry(V(*a), V(*m), V(*b)); s.SetLayer(lay); s.SetWidth(MM(.05)); bd.Add(s)
    n = len(outline)
    ends = []
    for i, p in enumerate(outline):
        a, b = outline[i - 1], outline[(i + 1) % n]
        def unit(q):
            L = math.hypot(q[0] - p[0], q[1] - p[1]); return (q[0] - p[0]) / L, (q[1] - p[1]) / L
        ua, ub = unit(a), unit(b)
        if r > 0:
            s, e = (p[0] + ua[0] * r, p[1] + ua[1] * r), (p[0] + ub[0] * r, p[1] + ub[1] * r)
            c = (p[0] + (ua[0] + ub[0]) * r, p[1] + (ua[1] + ub[1]) * r)
            d = math.hypot(p[0] - c[0], p[1] - c[1])
            m = (c[0] + (p[0] - c[0]) * r / d, c[1] + (p[1] - c[1]) * r / d)
            arc(s, m, e)
        else:
            s = e = p
        ends.append((s, e))
    for i in range(n):
        seg(ends[i][1], ends[(i + 1) % n][0])
    worst = 0
    for p in D['parts']:
        fp = pcbnew.FootprintLoad(os.path.dirname(p['fp']), os.path.basename(p['fp'])[:-10])
        if fp is None:
            raise SystemExit('cannot load ' + p['fp'])
        fp.SetFPID(pcbnew.LIB_ID(D['name'], os.path.basename(p['fp'])[:-10]))
        fp.SetReference(p['ref']); fp.SetValue(p['value'])
        bd.Add(fp)
        fp.SetPosition(V(*p['at']))
        if p['side'] == 'bottom':
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        fp.SetOrientationDegrees(p['rot'] + (180 if p['side'] == 'bottom' else 0))   # KiCad stores a flip as a mirror in y
        for f in p['fields']:
            fp.SetField(f, p['fields'][f])
            fp.GetField(f).SetVisible(False)
        fp.SetPath(pcbnew.KIID_PATH(p['path']))
        fp.SetSheetname(p['sheet']); fp.SetSheetfile(p['sheetfile'])
        if p['dnp']:
            fp.SetDNP(True)
        if p['nobom']:
            fp.SetExcludedFromBOM(True)
        want = {}
        for num, x, y in p['pads']:
            want.setdefault(num, []).append((x, y))
        for pad in fp.Pads():
            num = pad.GetNumber()
            nm = p['nets'].get(num)
            if nm:
                pad.SetNet(net(bd, nm))
            q = pad.GetPosition()
            x, y = pcbnew.ToMM(q.x) - OX, pcbnew.ToMM(q.y) - OY
            e = min(math.hypot(x - a, y - b) for a, b in want[num])
            worst = max(worst, e)
        ref, val = fp.Reference(), fp.Value()
        side = 'F' if p['side'] == 'top' else 'B'
        for t, at in ((ref, p['ref_at']), (val, None)):
            t.SetTextSize(pcbnew.VECTOR2I(MM(.8), MM(.8))); t.SetTextThickness(MM(.12))
            if t is ref and at:
                t.SetLayer(layer(bd, side + '.SilkS')); t.SetPosition(V(at[0], at[1])); t.SetTextAngleDegrees(at[2])
                t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER); t.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER); t.SetVisible(True)
                t.SetKeepUpright(True)
            else:
                t.SetLayer(layer(bd, side + '.Fab')); t.SetVisible(t is ref)
                t.SetTextSize(pcbnew.VECTOR2I(MM(.5), MM(.5))); t.SetTextThickness(MM(.08))
                t.SetPosition(fp.GetPosition())
    print(f'pad position check: worst mismatch {worst * 1000:.2f} um')
    if worst > 0.002:
        raise SystemExit('placement transform disagrees with KiCad')
    for t in D['texts']:
        text(bd, t)
    for t in D['tracks']:
        add_track(bd, t)
    for v in D['vias']:
        add_via(bd, v)
    for z in D['zones']:
        if not z['late']:
            zone(bd, z, outline)
    for k in D['keepouts']:
        zn = pcbnew.ZONE(bd)
        ls = pcbnew.LSET()
        for l in k['layers']:
            ls.AddLayer(layer(bd, l))
        zn.SetLayerSet(ls); zn.AddPolygon(chain(k['poly'])); zn.SetIsRuleArea(True)
        zn.SetDoNotAllowTracks(k['tracks']); zn.SetDoNotAllowVias(k['vias']); zn.SetDoNotAllowZoneFills(k['pour'])
        zn.SetDoNotAllowPads(False); zn.SetDoNotAllowFootprints(False)
        bd.Add(zn)
    bd.BuildListOfNets()
    pcbnew.SaveBoard(PCB, bd)
    bd = pcbnew.LoadBoard(PCB)
    if not pcbnew.ExportSpecctraDSN(bd, D['dsn']):
        raise SystemExit('DSN export failed')
    print('nets', bd.GetNetCount(), 'footprints', len(bd.GetFootprints()))


def seg_d(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0 if L == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def finish():
    bd = pcbnew.LoadBoard(PCB)
    if D.get('ses') and os.path.exists(D['ses']):
        if not pcbnew.ImportSpecctraSES(bd, D['ses']):
            raise SystemExit('SES import failed')
    outline = D['outline']
    # short necks and vias that the autorouter made a little smaller than the board rules allow
    for t in bd.GetTracks():
        if t.GetClass() == 'PCB_VIA':
            room = t.GetWidth(pcbnew.F_Cu) - pcbnew.FromMM(2 * D['rules']['annular'] + .05)
            if t.GetDrillValue() > room:
                t.SetDrill(room)
        elif t.GetWidth() < pcbnew.FromMM(D['rules']['min_track']):
            t.SetWidth(pcbnew.FromMM(D['rules']['min_track']))
    for z in D['zones']:
        if z['late']:
            zone(bd, z, outline)
    st = D['stitch']
    if st:
        obs = []
        for t in bd.GetTracks():
            if t.GetClass() == 'PCB_VIA':
                p = t.GetPosition()
                obs.append((pcbnew.ToMM(p.x), pcbnew.ToMM(p.y), pcbnew.ToMM(p.x), pcbnew.ToMM(p.y), pcbnew.ToMM(t.GetWidth(pcbnew.F_Cu)) / 2, 'via'))
            else:
                a, b = t.GetStart(), t.GetEnd()
                same = t.GetNetname() == st['net']
                obs.append((pcbnew.ToMM(a.x), pcbnew.ToMM(a.y), pcbnew.ToMM(b.x), pcbnew.ToMM(b.y), pcbnew.ToMM(t.GetWidth()) / 2, 'same' if same else 'trk'))
        for pad in bd.GetPads():
            bb = pad.GetBoundingBox()
            x0, y0, x1, y1 = [pcbnew.ToMM(v) for v in (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom())]
            obs.append((x0, y0, x1, y1, 0, 'box'))
        for z in bd.Zones():
            if z.GetIsRuleArea() and z.GetDoNotAllowVias():
                bb = z.GetBoundingBox()
                obs.append(tuple(pcbnew.ToMM(v) for v in (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom())) + (0, 'box'))
        for q in D['power_polys']:
            obs.append((min(p[0] for p in q) + OX, min(p[1] for p in q) + OY, max(p[0] for p in q) + OX, max(p[1] for p in q) + OY, 0, 'box'))
        cell = {}
        G = 4.0
        for o in obs:
            x0, x1, y0, y1 = min(o[0], o[2]) - 1.5, max(o[0], o[2]) + 1.5, min(o[1], o[3]) - 1.5, max(o[1], o[3]) + 1.5
            for i in range(int(x0 // G), int(x1 // G) + 1):
                for j in range(int(y0 // G), int(y1 // G) + 1):
                    cell.setdefault((i, j), []).append(o)
        xs, ys = [p[0] for p in outline], [p[1] for p in outline]
        poly = pcbnew.SHAPE_POLY_SET(); poly.AddOutline(chain(outline))
        n = 0
        pit, R, clr = st['pitch'], st['d'] / 2, max(D['rules']['clearance'], st.get('clearance', 0)) + .03
        x = min(xs) + 1.2
        while x < max(xs) - 1:
            y = min(ys) + 1.2
            while y < max(ys) - 1:
                px, py = x + OX, y + OY
                ok = poly.Contains(V(x, y)) and all(seg_d(x, y, *a, *b) > R + .7 for a, b in zip(outline, outline[1:] + outline[:1]))
                if ok:
                    for o in cell.get((int(px // G), int(py // G)), ()):
                        if o[5] == 'box':
                            dx, dy = max(o[0] - px, 0, px - o[2]), max(o[1] - py, 0, py - o[3])
                            if math.hypot(dx, dy) < R + clr:
                                ok = False; break
                        elif seg_d(px, py, *o[:4]) < R + o[4] + (clr if o[5] != 'via' else max(clr, .3)):
                            ok = False; break
                if ok:
                    add_via(bd, dict(net=st['net'], x=x, y=y, d=st['d'], drill=st['drill']), False); n += 1
                y += pit
            x += pit
        print('stitching vias', n)
    bd.BuildListOfNets(); bd.BuildConnectivity()
    f = pcbnew.ZONE_FILLER(bd)
    f.Fill(bd.Zones())
    pcbnew.SaveBoard(PCB, bd)
    bd.BuildConnectivity()
    tr = [t for t in bd.GetTracks() if t.GetClass() != 'PCB_VIA']
    ln = {}
    for t in tr:
        ln[t.GetNetname()] = ln.get(t.GetNetname(), 0) + pcbnew.ToMM(t.GetLength())
    json.dump(dict(unrouted=bd.GetConnectivity().GetUnconnectedCount(False), segments=len(tr), vias=len(bd.GetTracks()) - len(tr), lengths={k: round(v, 2) for k, v in ln.items()}),
              open(D['stats'], 'w'))
    print('unconnected', bd.GetConnectivity().GetUnconnectedCount(False), 'segments', len(tr), 'vias', len(bd.GetTracks()) - len(tr))


{'create': create, 'finish': finish}[sys.argv[1]]()
