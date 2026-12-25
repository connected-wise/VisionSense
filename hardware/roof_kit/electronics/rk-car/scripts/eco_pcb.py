#!/usr/bin/env python3
"""Step 2: apply the engineering changes to the board. Run with the KiCad 10 Python (pcbnew).

usage: eco_pcb.py <stripped upstream board> <netlist of the RK-CAR schematic> <output board>
"""
import json
import os
import re
import sys

import pcbnew

pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
import config as c

sys.path.insert(0, os.path.join(c.BOARD_DIR, '..', 'tools'))
from kigen.sexp import kid, kids, loads

MM = pcbnew.FromMM


def pt(p):
    return pcbnew.VECTOR2I(MM(p[0]), MM(p[1]))


def stackup(path):
    """ECO-18, text level: copper weight, board thickness, controlled impedance. ECO-12: new vias are filled and capped"""
    t = open(path, encoding='utf-8').read()
    subs = [(rf'(\(layer "{lay}"\s*\(type "copper"\)\s*\(thickness ){old}\)', rf'\g<1>{new})') for lay, (old, new) in c.COPPER.items()]
    subs += [(rf'(\(general\s*\(thickness ){c.THICKNESS[0]}\)', rf'\g<1>{c.THICKNESS[1]})'), (r'\(dielectric_constraints no\)', '(dielectric_constraints yes)')]
    head, rest = t[:t.index('(net ')], t[t.index('(net '):]
    for a, b in subs + [(r'\(capping no\)', '(capping yes)'), (r'\(filling no\)', '(filling yes)')]:
        head, n = re.subn(a, b, head)
        assert n == 1, (a, n)
    open(path, 'w', encoding='utf-8').write(head + rest)


def main(src, netfile, dst):
    b = pcbnew.LoadBoard(src)
    changed = []        # (layer name or None for all layers, bounding box)

    def mark(it, layer=None):
        bb = it.GetBoundingBox()
        bb.Inflate(MM(1.2))
        changed.append((layer, bb))

    def net(n):
        x = b.FindNet(n)
        if not x:
            raise SystemExit('no net ' + n)
        return x

    # ------------------------------------------------ tracks
    def same(p, q):
        return abs(p.x - MM(q[0])) < 1500 and abs(p.y - MM(q[1])) < 1500
    tracks = [t for t in b.Tracks()]
    dead = set()

    def find(n, layer, p, q):
        for t in tracks:
            if id(t) in dead or t.GetClass() != 'PCB_TRACK' or t.GetNetname() != n or t.GetLayerName() != layer:
                continue
            if (same(t.GetStart(), p) and same(t.GetEnd(), q)) or (same(t.GetStart(), q) and same(t.GetEnd(), p)):
                return t
        raise SystemExit(f'segment not found: {n} {layer} {p} {q}')
    for n, layer, w, old, new in c.REROUTE:
        for p, q in zip(old or [], (old or [])[1:]):
            t = find(n, layer, p, q)
            assert abs(t.GetWidth() - MM(w)) < 1000, (n, t.GetWidth())
            mark(t, layer)
            dead.add(id(t))
            b.Delete(t)
        for p, q in zip(new or [], (new or [])[1:]):
            t = pcbnew.PCB_TRACK(b)
            t.SetStart(pt(p)), t.SetEnd(pt(q)), t.SetWidth(MM(w))
            t.SetLayer(b.GetLayerID(layer)), t.SetNet(net(n))
            b.Add(t)
            mark(t, layer)
    for n, p, q in c.MOVE_VIA:
        v = [t for t in b.Tracks() if t.GetClass() == 'PCB_VIA' and t.GetNetname() == n and same(t.GetPosition(), p)]
        assert len(v) == 1
        mark(v[0])
        v[0].SetPosition(pt(q))
        mark(v[0])
    for n, p, size in [(n, p, c.VIA) for n, ps in c.VIAS.items() for p in ps] + [(n, p, c.SIGNAL_VIA) for n, p in c.ADD_SIGNAL_VIA]:
        v = pcbnew.PCB_VIA(b)
        v.SetPosition(pt(p)), v.SetWidth(MM(size[0])), v.SetDrill(MM(size[1]))
        v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu), v.SetNet(net(n))
        b.Add(v)
        mark(v)

    # ------------------------------------------------ via holes, copper thickness (ECO-12, ECO-18)
    # A 0.10 mm hole with 0.22 mm clearance and a 0.20 mm hole with 0.17 mm keep copper off by the same 0.27 mm from the centre.
    # So the zone fill below stays the same as with the upstream holes.
    n = [0, 0]
    small = lambda d: abs(d - MM(c.DRILL_OLD)) < 100
    for v in [t for t in b.Tracks() if t.GetClass() == 'PCB_VIA']:
        fill = small(v.GetDrillValue()) or abs(v.GetDrillValue() - MM(c.DRILL_NEW)) < 100
        if small(v.GetDrillValue()):
            v.SetDrill(MM(c.DRILL_NEW))
            n[0] += 1
        v.SetFillingMode(pcbnew.FILLING_MODE_FILLED if fill else pcbnew.FILLING_MODE_NOT_FILLED)
        v.SetCappingMode(pcbnew.CAPPING_MODE_CAPPED if fill else pcbnew.CAPPING_MODE_NOT_CAPPED)
    for p in [p for f in b.Footprints() for p in f.Pads()]:
        if small(p.GetDrillSize().x):
            p.SetDrillSize(pcbnew.VECTOR2I(MM(c.DRILL_NEW), MM(c.DRILL_NEW)))
            p.SetPrimaryDrillFilledFlag(True), p.SetPrimaryDrillCappedFlag(True)
            n[1] += 1
    print(f'{n[0]} via holes and {n[1]} pad holes of {c.DRILL_OLD} mm are now {c.DRILL_NEW} mm, filled and capped')

    # ------------------------------------------------ zones
    new_zones = []
    for i, (n, poly) in enumerate(c.ZONES):
        z = pcbnew.ZONE(b)
        z.SetLayer(pcbnew.B_Cu), z.SetNet(net(n)), z.SetZoneName(f'RKCAR_BULK_{i + 1}')
        o = z.Outline()
        o.NewOutline()
        for p in poly:
            o.Append(pt(p))
        z.SetLocalClearance(MM(0.2)), z.SetMinThickness(MM(0.25)), z.SetAssignedPriority(150)
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL), z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        z.SetHatchStyle(pcbnew.ZONE_BORDER_DISPLAY_STYLE_DIAGONAL_EDGE)
        b.Add(z)
        new_zones.append(z)

    # ------------------------------------------------ parts
    nl = loads(open(netfile, encoding='utf-8').read())
    comp = {str(kid(x, 'ref')[1]): x for x in kids(kid(nl, 'components'), 'comp')}

    def fields(ref):
        x = comp[ref]
        f = {'Value': str(kid(x, 'value')[1])}
        for y in kids(kid(x, 'fields'), 'field'):
            nm = str(kid(y, 'name')[1])
            if nm not in ('Footprint', 'Reference'):
                f[nm] = str(y[2]) if len(y) > 2 else ''
        return f
    lib = os.path.join(c.BOARD_DIR, 'lib', 'rk-car.pretty')
    for ref, _, pos, side in c.CAPS:
        want = {'left': (-1, 0), 'right': (1, 0), 'up': (0, -1), 'down': (0, 1)}[side]
        f = pcbnew.FootprintLoad(lib, c.CAP['footprint'].split(':')[1])
        f.SetFPIDAsString(c.CAP['footprint'])
        b.Add(f)
        f.SetReference(ref)
        f.SetPosition(pt(pos))
        f.Flip(f.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        for a in (0, 90, 180, 270):
            f.SetOrientationDegrees(a)
            p1 = f.FindPadByNumber('1').GetPosition()
            if all(abs(d - MM(4.35) * w) < 1000 for d, w in zip((p1.x - MM(pos[0]), p1.y - MM(pos[1])), want)):
                break
        else:
            raise SystemExit('capacitor orientation')
        f.SetPath(pcbnew.KIID_PATH(f'/{c.DCDC_SHEET}/{c.uid(ref)}'))
        f.SetSheetname('/DCDC/'), f.SetSheetfile('dcdc.kicad_sch')
        f.FindPadByNumber('1').SetNet(net('SYS_VIN_HV'))
        f.FindPadByNumber('2').SetNet(net('GND'))
        for k, v in fields(ref).items():
            new = not f.HasField(k)
            f.SetField(k, v)
            if new:
                f.GetField(k).SetVisible(False)
                f.GetField(k).SetLayer(pcbnew.B_Fab)
        f.Value().SetVisible(False)
        f.Reference().SetPosition(pt((pos[0], pos[1])))
        f.Reference().SetLayer(pcbnew.B_SilkS)
        f.Reference().SetTextAngleDegrees(0)
        f.Reference().SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER), f.Reference().SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
        mark(f, 'B.Cu')
    byref = {f.GetReference(): f for f in b.Footprints()}
    parts = json.load(open(os.path.join(os.path.dirname(netfile), 'parts.json')))      # ECO-13 to ECO-17, written by eco_sch.py
    for ref in ('J1', 'R41', 'R251', *c.START, *parts):
        for k, v in fields(ref).items():
            byref[ref].SetField(k, v)
    r41 = byref['R41'].FindPadByNumber('1')
    r41.SetNet(net('/DCDC/16V_VDD'))
    mark(r41, 'F.Cu')
    r308 = byref['R308'].FindPadByNumber('2')
    r308.SetNet(net('+5V_AON'))
    mark(r308, 'F.Cu')
    for ref in c.DNP:
        byref[ref].SetDNP(True), byref[ref].SetExcludedFromBOM(True)
    for ref in c.FIT + ['R308']:
        byref[ref].SetDNP(False), byref[ref].SetExcludedFromBOM(False)

    # ------------------------------------------------ title block, silkscreen, logo
    tb = b.GetTitleBlock()
    tb.SetTitle(c.TITLE), tb.SetDate(c.DATE), tb.SetRevision(c.REV), tb.SetCompany(c.COMPANY)
    for k, v in c.COMMENTS.items():
        tb.SetComment(k - 1, v)
    logos = [f for f in b.Footprints() if f.GetFPIDAsString() == 'antmicro-footprints:antmicro-logo_scaled_20mm_mask']
    assert len(logos) == 1
    mark(logos[0], 'F.Cu')
    b.Delete(logos[0])
    seen = set()
    for d in [d for d in b.Drawings()]:
        if d.GetLayer() in (pcbnew.Eco1_User, pcbnew.Eco2_User):    # callouts for Antmicro's documentation pictures
            b.Delete(d)
            continue
        if d.GetClass() != 'PCB_TEXT':
            continue
        s = d.GetText()
        if d.GetLayerName() == 'F.Mask' and s.startswith('Baseboard for Jetson AGX Thor'):
            mark(d, 'F.Cu')
            b.Delete(d)
            seen.add('mask')
            continue
        k = s.strip()
        if k in c.SILK:
            seen.add(k)
            if c.SILK[k] is None:
                b.Delete(d)
            else:
                d.SetText(c.SILK[k])
    assert seen == set(c.SILK) | {'mask'}, seen
    for s, x, size, bold in (('RK-CAR rev A', 62.6, 2.2, True), ('Compute carrier for Jetson T4000 / T5000', 65.0, 0.8, False),
                             ('Derived from Antmicro', 66.6, 0.8, False),
                             ('jetson-agx-thor-baseboard 1.1.3', 67.8, 0.8, False),
                             ('Apache-2.0, see LICENSE and NOTICE', 69.0, 0.8, False)):
        t = pcbnew.PCB_TEXT(b)
        t.SetText(s), t.SetPosition(pt((x, 140.25))), t.SetLayer(pcbnew.F_SilkS)
        t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size))), t.SetTextThickness(MM(0.32 if bold else 0.12))
        t.SetTextAngleDegrees(90)
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER), t.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
        b.Add(t)

    # ------------------------------------------------ refill only the zones that the changes touch
    b.BuildListOfNets()
    b.BuildConnectivity()
    todo = pcbnew.ZONES()
    names = []
    for z in b.Zones():
        if z.GetIsRuleArea():
            continue
        zb = z.GetBoundingBox()
        ls = [b.GetLayerName(x) for x in z.GetLayerSet().Seq()]
        if z in new_zones or any((lay is None or lay in ls) and bb.Intersects(zb) for lay, bb in changed):
            todo.append(z)
            names.append(f'{z.GetNetname()} {"/".join(ls)}')
    print(len(todo), 'zones refilled:', '; '.join(sorted(names)))
    pcbnew.ZONE_FILLER(b).Fill(todo)
    b.BuildConnectivity()
    print('unrouted', b.GetConnectivity().GetUnconnectedCount(True))
    pcbnew.SaveBoard(dst, b)
    stackup(dst)


if __name__ == '__main__':
    main(*sys.argv[1:4])
