"""Board part of the RK-CAM4 change. Runs inside KiCad's Python (pcbnew).

usage: edit_pcb.py <.kicad_pcb from strip_art.py> <netlist.json> <output .kicad_pcb>

Everything is given in board coordinates in millimetres, the same ones the PCB editor shows.
No track, via, pad or keep-out of a GMSL2 or CSI-2 net is touched; verify_copper.py proves it.
"""
import json
import math
import os
import sys

import pcbnew

from ecn import ADDED, CHANNELS, COMPANY, DATE, FINISH, NAME, NEW_DNP, ORIGIN, REMOVED_REFS, REV, TITLE, uid

pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
F, I1, I2, B = pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu
mm, nm = pcbnew.ToMM, pcbnew.FromMM
ANT = os.environ.get('RKCAM4_ANT', '/ref/hardware-components')
MODELS = {
    'C_0402_1005Metric': 'Capacitor_SMD.3dshapes/C_0402_1005Metric', 'C_0603_1608Metric': 'Capacitor_SMD.3dshapes/C_0603_1608Metric',
    'R_0402_1005Metric': 'Resistor_SMD.3dshapes/R_0402_1005Metric', 'R_0603_1608Metric': 'Resistor_SMD.3dshapes/R_0603_1608Metric',
    'LED_0603_1608Metric_G': 'LED_SMD.3dshapes/LED_0603_1608Metric', 'D_SOD-323F': 'Diode_SMD.3dshapes/D_SOD-323F',
    'SOD-523_NP': 'Diode_SMD.3dshapes/D_SOD-523', 'SOD-123FL': 'Diode_SMD.3dshapes/D_SOD-123F', 'F_1206_3216Metric': 'Fuse.3dshapes/Fuse_1206_3216Metric',
    'SOT-23-3': 'Package_TO_SOT_SMD.3dshapes/SOT-23-3', 'SOT-23-5': 'Package_TO_SOT_SMD.3dshapes/SOT-23-5', 'TSOT23-6': 'Package_TO_SOT_SMD.3dshapes/TSOT-23-6',
    'SOT-363': 'Package_TO_SOT_SMD.3dshapes/SOT-363_SC-70-6', 'TSSOP-8_3x3mm_P0.65mm': 'Package_SO.3dshapes/TSSOP-8_3x3mm_P0.65mm',
    'QFN-56-1EP_8x8mm_P0.5mm_EP4.8x4.8mm': 'Package_DFN_QFN.3dshapes/QFN-56-1EP_8x8mm_P0.5mm_EP4.5x5.2mm',
    'SWTQFN-20-1EP_4x4mm_P0.5mm': 'Package_DFN_QFN.3dshapes/QFN-20-1EP_4x4mm_P0.5mm_EP2.5x2.5mm',
    'Resonator_SMD_Abracon_ABM8G_3.2x2.5mm': 'Crystal.3dshapes/Crystal_SMD_Abracon_ABM8G-4Pin_3.2x2.5mm',
    'Conn_JST_SH_1x4_SM04B-SRSS-TB-LF-SN': 'Connector_JST.3dshapes/JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal',
}
OWN_MODELS = ('L_Coilcraft-PFL1609', 'L_Coilcraft-1210POC', 'L_Coilcraft-MSS6132T', 'L_0806_2016Metric', 'Vishay_PowerPAK_1212-8_Single', 'DFN-10_2.5x1mm',
              'SOT-523', 'Conn_FFC_WE_68715014x22', 'Conn_Molex_Nano-Fit_1x2_SMD_1054301202', 'Spacer_Drill3.7mm_H6mm_9774060151R', 'Conn_FAKRA_7-2287906-0')
ROT = {}
# reference designators of new and moved parts: x, y, angle
REFS = {
    'C61': (116.5, 77.4, 90), 'C62': (120.95, 78.9, 90), 'C63': (119.65, 71.25, 90), 'C64': (123.75, 79.2, 90), 'C65': (119.55, 69.6, 0),
    'R88': (126.45, 78.3, 90), 'C69': (127.55, 79.3, 90), 'C68': (128.7, 79.3, 90), 'R85': (129.0, 73.93, 0), 'R86': (128.75, 70.95, 0),
    'J7': (189.2, 48.4, 0), 'R83': (182.6, 53.42, 0), 'R84': (182.95, 56.6, 0), 'D11': (182.92, 57.9, 90), 'R17': (179.4, 59.5, 0),
    'D22': (138.55, 64.75, 0), 'D23': (149.95, 64.75, 0),
}


def P(x, y):
    return pcbnew.VECTOR2I(nm(x), nm(y))


def xy(v):
    return mm(v.x), mm(v.y)


class Editor:
    def __init__(self, board, netlist):
        self.b, self.nl = board, netlist
        self.made = 0

    # ---- lookups
    def fp(self, ref):
        return self.b.FindFootprintByReference(ref)

    def pad(self, ref, num, i=0):
        return xy([p for p in self.fp(ref).Pads() if p.GetNumber() == str(num)][i].GetPosition())

    def net(self, name):
        n = self.b.FindNet(name)
        if n is None:
            n = pcbnew.NETINFO_ITEM(self.b, name)
            self.b.Add(n)
        return n

    def vias(self, name):
        return [t for t in self.b.GetTracks() if t.GetClass() == 'PCB_VIA' and t.GetNetname() == name]

    def via_near(self, name, x, y, tol=.12):
        c = [xy(v.GetPosition()) for v in self.vias(name)]
        best = min(c, key=lambda p: math.dist(p, (x, y)))
        assert math.dist(best, (x, y)) < tol, f'no {name} via at {x},{y}; nearest {best}'
        return best

    # ---- removing
    def drop_tracks(self, test):
        gone = [t for t in self.b.GetTracks() if test(t)]
        for t in gone:
            self.b.Delete(t)
        return len(gone)

    def drop_vias(self, name, *pts):
        for x, y in pts:
            v = next(v for v in self.vias(name) if math.dist(xy(v.GetPosition()), (x, y)) < .12)
            self.b.Delete(v)

    def prune(self, nets):
        """Delete copper that ends nowhere after the removal, on the given nets only."""
        n = 0
        while True:
            items = [t for t in self.b.GetTracks() if t.GetNetname() in nets]
            pads = [p for f in self.b.GetFootprints() for p in f.Pads() if p.GetNetname() in nets]
            zones = [z for z in self.b.Zones() if not z.GetIsRuleArea() and z.GetNetname() in nets]
            dead = []
            for t in items:
                if t.GetClass() == 'PCB_VIA':
                    if t.GetNetname() in ('GND', '+12V'):
                        continue          # stitching vias, they join planes
                    pos, on = t.GetPosition(), set()
                    for o in items:
                        if o.GetClass() != 'PCB_VIA' and o.GetNetCode() == t.GetNetCode() and o.HitTest(pos, 1000):
                            on.add(o.GetLayer())
                    for q in pads:
                        if q.GetNetCode() == t.GetNetCode() and q.HitTest(pos, 1000):
                            on.add('pad')
                    for z in zones:
                        if z.GetNetCode() == t.GetNetCode() and any(z.HitTestFilledArea(la, pos, 0) for la in z.GetLayerSet().Seq()):
                            on.add('zone')
                    if len(on) < 2:
                        dead.append(t)
                    continue
                for e in (t.GetStart(), t.GetEnd()):
                    ok = any(o is not t and o.m_Uuid.AsString() != t.m_Uuid.AsString() and o.GetNetCode() == t.GetNetCode() and
                             (o.GetClass() == 'PCB_VIA' or o.GetLayer() == t.GetLayer()) and o.HitTest(e, 1000) for o in items)
                    ok = ok or any(q.GetNetCode() == t.GetNetCode() and q.IsOnLayer(t.GetLayer()) and q.HitTest(e, 1000) for q in pads)
                    ok = ok or any(z.GetNetCode() == t.GetNetCode() and z.IsOnLayer(t.GetLayer()) and z.HitTestFilledArea(t.GetLayer(), e, 1000) for z in zones)
                    if not ok:
                        dead.append(t)
                        break
            if not dead:
                return n
            n += len(dead)
            for t in dead:
                self.b.Delete(t)

    # ---- adding
    def track(self, name, layer, w, *pts):
        net = self.net(name)
        for a, c in zip(pts, pts[1:]):
            if math.dist(a, c) < 1e-4:
                continue
            t = pcbnew.PCB_TRACK(self.b)
            t.SetStart(P(*a))
            t.SetEnd(P(*c))
            t.SetWidth(nm(w))
            t.SetLayer(layer)
            t.SetNet(net)
            self.b.Add(t)
            self.made += 1

    def via(self, name, x, y, d=.6, drill=.35):
        v = pcbnew.PCB_VIA(self.b)
        v.SetPosition(P(x, y))
        v.SetWidth(nm(d))
        v.SetDrill(nm(drill))
        v.SetLayerPair(F, B)
        v.SetNet(self.net(name))
        self.b.Add(v)
        self.made += 1

    def place(self, ref, x, y, side=F, toward=None):
        """Put a part down. toward=(pad, dx, dy): turn it so that this pad lies in that direction."""
        f = self.fp(ref)
        if f is None:
            name = ADDED[ref][2]
            twin = [q for q in self.b.GetFootprints() if str(q.GetFPID().GetLibItemName()) == name and not q.IsFlipped()]
            if twin:                         # same footprint as the rest of the board
                f = pcbnew.FOOTPRINT(min(twin, key=lambda q: q.GetReference()))
                f.SetUuid(pcbnew.KIID(uid('footprint', ref)))
                for p in f.Pads():
                    p.SetNetCode(0)
            else:
                path = next(d for d, _, files in os.walk(f'{ANT}/kicad-footprints') if f'{name}.kicad_mod' in files)
                f = pcbnew.FootprintLoad(path, name)
            f.SetFPID(pcbnew.LIB_ID(NAME, name))
            f.SetReference(ref)
            self.b.Add(f)
        f.SetPosition(P(x, y))
        if side == B and not f.IsFlipped():
            f.Flip(f.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        if toward:
            num, dx, dy = toward
            best = None
            for a in (0, 90, 180, 270):
                f.SetOrientationDegrees(a)
                q = [xy(p.GetPosition()) for p in f.Pads() if p.GetNumber() == str(num)][0]
                s = (q[0] - x) * dx + (q[1] - y) * dy
                if best is None or s > best[0] + 1e-6:
                    best = (s, a)
            f.SetOrientationDegrees(best[1])
        return f


def poly(points):
    s = pcbnew.SHAPE_POLY_SET()
    s.NewOutline()
    for x, y in points:
        s.Append(nm(x), nm(y))
    return s


def main():
    src, nlf, dst = sys.argv[1:4]
    b = pcbnew.LoadBoard(src)
    nl = json.load(open(nlf))
    e = Editor(b, nl)
    for z in b.Zones():
        z.UnFill()                           # stale fills would pull new vias onto their net

    # ------------------------------------------------------------ 1. removed circuits
    for f in list(b.GetFootprints()):
        if f.GetReference() in REMOVED_REFS or (f.GetReference() == 'TP24' and f.GetPath().AsString() in ('', '/')):
            b.Delete(f)
    dead_nets = {'+5V', '/Power/OUT_12V', '/Power/SW_12V', '/Power/FB_12V', '/Power/EN_12V', '/Power/FFC_5V_ISET',
                 '/Power/FFC_5V_EN', '/Power/FFC_5V_FLG', 'Net-(Q1-G)', 'Net-(D16-C)', 'Net-(D18-C)'}

    def led_feed(t):
        """The short +5V run between the LED series resistors at the lower board edge stays, as FFC_5V."""
        if t.GetNetname() != '+5V':
            return False
        if t.GetClass() == 'PCB_VIA':
            return any(math.dist(xy(t.GetPosition()), p) < .05 for p in ((160.14, 96.24), (147.074, 97.434)))
        return t.GetLayer() == B or (t.GetLayer() == I2 and mm(t.GetWidth()) < .2 and mm(t.GetStart().y) > 96)
    for t in b.GetTracks():
        if led_feed(t):
            t.SetNet(e.net('/Connectors/FFC_5V'))
    e.drop_tracks(lambda t: t.GetNetname() in dead_nets)
    for z in list(b.Zones()):
        if z.GetNetname() in dead_nets:
            b.Delete(z)
        elif z.GetNetname() == 'GND' and z.GetLayer() == F and z.Outline().Contains(P(128.2, 74.9)):
            b.Delete(z)                      # ground patch of the boost converter
    # ground vias of the boost converter inside the area of U9, and its link from OUT_12V to +12V
    e.drop_vias('GND', (124.9, 74.24), (126.19, 75.0), (128.2, 77.28), (128.48, 77.98), (130.48, 78.15), (121.9, 73.14))
    e.drop_tracks(lambda t: t.GetNetname() == 'GND' and t.GetClass() != 'PCB_VIA' and t.GetLayer() == F and
                  all(121.3 < mm(v.x) < 132 and 70 < mm(v.y) < 79.9 for v in (t.GetStart(), t.GetEnd())))
    e.drop_vias('+12V', (129.92, 80.96), (131.95, 80.96))
    e.drop_tracks(lambda t: t.GetNetname() == '+12V' and t.GetClass() != 'PCB_VIA' and t.GetLayer() == F and
                  129 < mm(t.GetStart().x) < 133 and 80 < mm(t.GetStart().y) < 82)
    # FFC_5V copper that ran up to the limiter U6 and to the old place of D11
    e.drop_tracks(lambda t: t.GetNetname() == '/Connectors/FFC_5V' and t.GetClass() != 'PCB_VIA' and t.GetLayer() == F and
                  min(mm(t.GetStart().y), mm(t.GetEnd().y)) < 60.55 and mm(t.GetStart().x) > 186)

    # ------------------------------------------------------------ 2. the four PoC feeds leave +12V
    xc = {'A': 123.19, 'B': 135.13, 'C': 146.56, 'D': 157.99}
    for ch, x0 in xc.items():
        net = e.net(f'/Power/POC_V{ch}')
        _, _, ind, res, caps = CHANNELS[ch]
        for ref in (ind, res) + tuple(caps):
            for p in e.fp(ref).Pads():
                if p.GetNetname() == '+12V':
                    p.SetNet(net)
        for t in b.GetTracks():
            if t.GetNetname() == '+12V' and t.GetLayer() != I2 or (t.GetClass() == 'PCB_VIA' and t.GetNetname() == '+12V'):
                x, y = xy(t.GetPosition())
                if abs(x - x0) < 5 and 58 < y < 67.3:
                    t.SetNet(net)

    # ------------------------------------------------------------ 3. U9 camera power protector
    V12, G, V3 = '+12V', 'GND', '/Connectors/FFC_3V3'
    VA, VB, VC, VD = (f'/Power/POC_V{c}' for c in 'ABCD')
    cx, cy = 124.0, 74.5
    e.place('U9', cx, cy)
    pin = {k: e.pad('U9', k) for k in range(1, 22)}
    assert math.dist(pin[1], (cx - 1.925, cy - 1)) < .01
    # 3a. 12 V input: wider In2 plane, patch on the top layer, vias, capacitors
    for z in b.Zones():
        if z.GetNetname() == V12 and z.GetLayer() == I2:
            o = z.Outline()
            o.BooleanAdd(poly([(116.6, 63.71), (124.0, 63.71), (124.0, 66.65), (119.45, 66.65), (119.45, 77.2), (116.6, 77.2)]))
            assert o.OutlineCount() == 1
    z = pcbnew.ZONE(b)
    z.SetLayer(F)
    z.SetNet(e.net(V12))
    z.SetZoneName('CAM_PWR_IN')
    z.SetAssignedPriority(2)
    z.SetLocalClearance(nm(.2))
    z.SetMinThickness(nm(.2))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    ol = z.Outline()
    ol.NewOutline()
    for p in ((116.8, 72.2), (121.35, 72.2), (121.35, 73.8), (122.42, 73.8), (122.42, 75.2), (121.35, 75.2), (120.9, 75.6), (120.9, 77.15), (116.8, 77.15)):
        ol.Append(nm(p[0]), nm(p[1]))
    b.Add(z)
    for x, y in ((117.5, 73.0), (117.5, 74.0), (117.5, 75.0), (118.6, 73.5), (118.6, 74.5)):
        e.via(V12, x, y)
    for ref, x in (('C61', 117.75), ('C62', 119.75)):
        e.place(ref, x, 77.35, toward=(2, 0, -1))
        px, py = e.pad(ref, 1)
        e.via(G, px, py + .95)
        e.track(G, F, .5, (px, py), (px, py + .95))
    e.place('C63', 120.75, 71.9, toward=(2, 0, 1))
    px, py = e.pad('C63', 1)
    e.track(G, F, .3, (px, py), (121.6, 70.57))
    # 3b. grounds of U9: pins 1, 5, 9, 12 to the exposed pad, thermal vias, ADDR low
    ex, ey = pin[21]
    e.track(G, F, .3, pin[1], (ex - 1.2, pin[1][1]))
    e.track(G, F, .3, pin[5], (ex - 1.2, pin[5][1]))
    e.track(G, F, .25, pin[9], (pin[9][0], ey + 1.2))
    e.track(G, F, .25, pin[12], (ex + 1.2, pin[12][1]))
    for dx, dy in ((0, 0), (-.85, -.85), (.85, -.85), (-.85, .85), (.85, .85)):
        e.via(G, ex + dx, ey + dy)
    e.via(G, 125.7, 71.95)
    e.track(G, F, .2, pin[16], (125.0, 72.15), (125.7, 71.95))
    # 3c. outputs. A leaves on the left, D, C and B run north under U9's right hand side, all on B.Cu
    va = [e.via_near(VA, 121.55, 66.05), e.via_near(VA, 124.4, 66.05)]
    vb = [e.via_near(VB, 133.5, 66.05), e.via_near(VB, 136.4, 66.05)]
    vc = [e.via_near(VC, 144.9, 66.05), e.via_near(VC, 147.8, 66.05)]
    vd = [e.via_near(VD, 156.35, 66.05), e.via_near(VD, 159.25, 66.05)]
    # channel A, OUT1
    e.place('C64', 122.45, 78.15, toward=(2, 0, -1))
    c = e.pad('C64', 2)
    e.track(VA, F, .3, pin[6], (pin[6][0], 77.0), (c[0] + .2, c[1]))
    e.via(VA, 121.35, c[1])
    e.track(VA, F, .6, c, (121.35, c[1]))
    e.track(VA, B, .8, (121.35, c[1]), (120.1, c[1] - 1.25), (120.1, 67.45), va[0])
    e.track(VA, B, .6, va[0], va[1])
    # channel C, OUT3
    e.via(VC, 123.8, 77.35)
    e.track(VC, F, .3, pin[7], (pin[7][0], 77.05), (123.8, 77.35))
    e.track(VC, B, .6, (123.8, 77.35), (125.85, 77.35), (126.6, 76.6), (126.6, 65.6), (127.2, 65.0), (vc[0][0] - 1.05, 65.0), vc[0])
    e.place('C66', 124.9, 78.6, B, toward=(2, 0, -1))
    c = e.pad('C66', 2)
    e.track(VC, B, .6, c, (c[0], 77.35))
    # channel D, OUT4
    e.via(VD, 123.75, 71.55)
    e.track(VD, F, .3, pin[19], (pin[19][0], 71.8), (123.75, 71.55))
    e.track(VD, B, .7, (123.75, 71.55), (125.3, 70.0), (125.3, 64.6), (125.9, 64.0), (vd[0][0] - 1.35, 64.0), (vd[0][0], 65.35), vd[0], vd[1])
    e.place('C67', 122.35, 71.55, B, toward=(2, 1, 0))
    c = e.pad('C67', 2)
    e.track(VD, B, .6, c, (123.75, 71.55))
    # channel B, OUT2: over the two feeds of D and C on the top layer
    e.place('C65', 121.9, 69.6, toward=(2, 1, 0))
    c = e.pad('C65', 2)
    e.via(VB, 127.9, 70.0)
    e.track(VB, F, .3, pin[20], (pin[20][0], 70.3))
    e.track(VB, F, .6, c, (123.0, 70.0), (127.9, 70.0))
    e.track(VB, B, .7, (127.9, 70.0), (127.9, 67.55), (128.55, 66.9))
    e.track(VB, B, .6, (128.55, 66.9), (vb[0][0] - .85, 66.9), vb[0])
    # ground side of the output capacitors
    e.via(G, 122.45, 79.9)
    e.track(G, F, .5, e.pad('C64', 1), (122.45, 79.9))
    e.via(G, 124.9, 80.25) if not any(math.dist(xy(v.GetPosition()), (124.9, 80.25)) < .6 for v in e.vias(G)) else None
    g = min((xy(v.GetPosition()) for v in e.vias(G)), key=lambda q: math.dist(q, (124.9, 80.25)))
    e.track(G, B, .5, e.pad('C66', 1), g)
    for ref, dx, dy, la in (('C67', 0, -1.0, B), ('C65', 0, -.95, F)):
        px, py = e.pad(ref, 1)
        e.via(G, px + dx, py + dy)
        e.track(G, la, .5, (px, py), (px + dx, py + dy))
    # 3d. current limit resistor
    e.place('R88', 125.35, 78.15, toward=(1, 0, -1))
    e.track('Net-(U9-ISET)', F, .2, pin[10], (pin[10][0], 77.05), e.pad('R88', 1))
    e.via(G, 125.6, 80.15)                    # clear of the pad of C66 on the other side
    e.track(G, F, .25, e.pad('R88', 2), (125.35, 79.8), (125.6, 80.15))
    # 3e. logic supply, pull ups, test points
    e.place('C69', 127.6, 76.35, toward=(2, 0, -1))
    e.place('C68', 128.65, 76.35, toward=(2, 0, -1))
    a, c = e.pad('C69', 2), e.pad('C68', 2)
    e.via(V3, 129.75, c[1])
    e.track(V3, F, .2, pin[11], (127.1, pin[11][1]), a)
    e.track(V3, F, .3, a, c, (129.75, c[1]))
    a, c = e.pad('C69', 1), e.pad('C68', 1)
    e.via(G, 128.12, 77.75)
    e.track(G, F, .3, a, (a[0], 77.4), (128.12, 77.75), (c[0], 77.4), c)
    EN, INT = '/Power/CAM_PWR_EN', '/Power/CAM_PWR_INT'
    e.place('R85', 128.75, 73.0, toward=(2, 1, 0))
    e.place('R86', 128.75, 71.85, toward=(2, 1, 0))
    e.place('TP29', 127.25, 73.1)
    e.place('TP30', 126.65, 71.05)
    e.track(EN, F, .15, pin[15], (126.6, pin[15][1]), e.pad('TP29', 1), e.pad('R85', 1))
    e.track(INT, F, .15, pin[17], (pin[17][0], 71.55), (125.0, 71.05), e.pad('TP30', 1), (127.45, 71.05), e.pad('R86', 1))
    e.via(V3, 129.75, 72.4)
    e.track(V3, F, .2, e.pad('R86', 2), (129.75, 72.4), e.pad('R85', 2))

    # 3f. SDA_CAM, SCL_CAM and FFC_3V3 from the connector side to U9, one bundle on B.Cu
    SDA, SCL = '/Connectors/SDA_CAM', '/Connectors/SCL_CAM'
    s0 = e.via_near(SCL, 177.45, 62.3)
    v0 = e.via_near(V3, 187.8, 62.12)
    w = .15
    e.track(V3, B, .2, v0, (188.2, v0[1] - .4), (188.2, 55.0), (187.7, 54.5), (162.4, 54.5), (162.0, 54.9), (162.0, 58.6), (160.0, 60.6),
            (160.0, 68.1), (159.6, 68.5), (130.2, 68.5), (129.75, 68.95), (129.75, 72.4))
    e.track(V3, B, .2, (129.75, 72.4), (129.75, e.pad('C68', 2)[1]))
    e.track(SCL, B, w, s0, (s0[0], 55.2), (s0[0] - .3, 54.9), (162.6, 54.9), (162.4, 55.1), (162.4, 58.7), (160.4, 60.7), (160.4, 68.7), (160.2, 68.9),
            (130.7, 68.9), (130.3, 69.3), (130.3, 73.9))
    e.via(SCL, 130.3, 73.9)
    e.track(SCL, F, w, pin[14], (130.2, pin[14][1]), (130.3, 73.9))
    q = e.pad('U8', 8)
    e.via(SDA, 177.86, 64.58)
    e.track(SDA, F, w, (q[0], 64.58), (177.86, 64.58))
    e.track(SDA, B, w, (177.86, 64.58), (176.96, 63.68), (176.96, 61.75), (177.1, 61.61), (177.1, 55.6), (176.8, 55.3), (162.95, 55.3), (162.8, 55.45),
            (162.8, 58.8), (160.8, 60.8), (160.8, 68.9), (160.4, 69.3), (131.35, 69.3), (130.95, 69.7), (130.95, 74.65))
    e.via(SDA, 130.95, 74.65)
    e.track(SDA, F, w, pin[13], (130.8, pin[13][1]), (130.95, 74.65))

    # 3g. clamp diodes at the PoC filter inputs
    e.place('D21', 118.35, 69.3, B, toward=(1, 1, 0))
    e.track(VA, B, .6, e.pad('D21', 1), (120.1, 69.3))
    e.place('D22', 138.55, 66.05, B, toward=(1, -1, 0))
    e.track(VB, B, .6, vb[1], (e.pad('D22', 1)[0], vb[1][1]))
    e.place('D23', 149.95, 66.05, B, toward=(1, -1, 0))
    e.track(VC, B, .6, vc[1], (e.pad('D23', 1)[0], vc[1][1]))
    e.place('D24', 154.15, 66.3, B, toward=(1, 1, 0))
    e.track(VD, B, .6, (vd[0][0], 66.3), e.pad('D24', 1))
    for ref, dx, dy in (('D21', 0, 1.0), ('D22', 0, 1.0), ('D23', 0, 1.0), ('D24', .3, 1.05)):
        px, py = e.pad(ref, 2)
        e.via(G, px + dx, py + dy)
        e.track(G, B, .4, (px, py), (px + dx, py + dy))

    # ------------------------------------------------------------ 4. frame sync input J7
    FS, VS = '/Connectors/FSYNC_IN', '/Connectors/VSYNC_CAM1'
    e.place('J7', 187.35, 52.85, toward=(1, -1, .3))
    j = {k: e.pad('J7', k) for k in (1, 2, 3, 4)}
    assert j[1][1] > j[4][1] and j[1][0] < 187, 'pin 1 at the FFC side'
    e.drop_tracks(lambda t: t.GetNetname() == G and t.GetClass() != 'PCB_VIA' and t.GetLayer() == F and
                  183.5 < mm(t.GetStart().x) < 190 and 50.5 < mm(t.GetStart().y) < 57)
    e.place('R83', 182.75, j[1][1], toward=(1, 1, 0))
    e.track(FS, F, .2, j[1], e.pad('R83', 1))
    a = e.pad('R83', 2)
    e.via(VS, 181.6, 55.3)
    e.track(VS, F, .2, a, (181.6, a[1] + .67), (181.6, 55.3))
    e.place('R84', 183.0, 55.65, toward=(2, -1, 0))
    c = e.pad('R84', 2)
    e.track(VS, F, .2, a, c)
    gv = e.via_near(G, 184.1, 55.98)
    e.track(G, F, .25, e.pad('R84', 1), gv)
    v1 = e.via_near(VS, 177.2, 66.28)
    e.track(VS, B, .2, (181.6, 55.3), (182.45, 56.15), (182.45, 67.45), (182.0, 67.9), (178.25, 67.9), (v1[0], 66.85), v1)
    e.via(G, 183.95, 52.85)
    for k in (2, 3):
        e.track(G, F, .3, j[k], (j[k][0] - .9, j[k][1]), (183.95, 52.85))
    for i in (0, 1):
        q = e.pad('J7', 'MP', i)
        e.via(G, 187.55, q[1])
        e.track(G, F, .5, q, (187.55, q[1]))

    # ------------------------------------------------------------ 5. FFC_5V: D11 beside C5, feed of the LEDs
    V5 = '/Connectors/FFC_5V'
    for p in e.fp('D11').Pads():
        q = xy(p.GetPosition())
        e.drop_tracks(lambda t: t.GetClass() != 'PCB_VIA' and t.GetLayer() == F and t.GetNetname() == p.GetNetname() and
                      (math.dist(xy(t.GetStart()), q) < .4 or math.dist(xy(t.GetEnd()), q) < .4))
    e.place('D11', 181.95, 58.0, toward=(2, 0, 1))
    a, c5 = e.pad('D11', 2), e.pad('C5', 2)
    e.track(V5, F, .25, a, (181.3, a[1] + .6), (181.3, c5[1] - .4), (181.7, c5[1]), c5)
    g = e.pad('D11', 1)
    e.via(G, 181.45, 56.45)
    e.track(G, F, .25, g, (181.45, 56.45))
    # the run between the LED resistors meets FFC_5V next to TP7 and TP23
    e.track(V5, I2, .2, (155.84, 96.96), (156.02, 97.25))

    # R75 had its ground through R77, which is gone
    a = e.pad('R75', 1)
    e.track(G, B, .187, a, (151.65, a[1]))

    # ------------------------------------------------------------ 6. fields, values, nets and paths from the schematic
    byref = {f.GetReference(): f for f in b.GetFootprints()}
    miss = sorted(set(nl['parts']) ^ set(byref))
    assert not miss, f'schematic and board differ: {miss}'
    for ref, part in nl['parts'].items():
        f = byref[ref]
        f.SetPath(pcbnew.KIID_PATH(part['path']))
        f.SetSheetname(part['sheet'])
        f.SetSheetfile(part['file'])
        f.SetValue(part['value'])
        for k, v in part['fields'].items():
            if k in ('Reference', 'Value', 'Footprint'):
                continue
            new = not f.HasField(k)
            f.SetField(k, v)
            if new:
                f.GetField(k).SetVisible(False)
        f.SetFPID(pcbnew.LIB_ID(NAME, str(f.GetFPID().GetLibItemName())))
        f.SetDNP(part['dnp'])
        f.SetExcludedFromBOM(part['no_bom'])
        f.SetExcludedFromPosFiles(part['dnp'] or part['no_bom'] or ref.startswith('TP'))     # nothing to place: not fitted, or a bare test pad
        if ref in NEW_DNP and ref[0] == 'H':       # no solder paste where the standoff and the screw head sit
            for p in [p for p in f.Pads() if not p.GetNumber()]:
                f.Delete(p)
        name = str(f.GetFPID().GetLibItemName())
        f.Models().clear()
        if name in MODELS or name in OWN_MODELS:
            m = pcbnew.FP_3DMODEL()
            m.m_Filename = f'${{KICAD10_3DMODEL_DIR}}/{MODELS[name]}.step' if name in MODELS else f'${{KIPRJMOD}}/{NAME}.3dshapes/{name}.wrl'
            m.m_Scale = pcbnew.VECTOR3D(1, 1, 1)
            m.m_Rotation = pcbnew.VECTOR3D(0, 0, ROT.get(name, 0))
            f.Models().push_back(m)
        for p in f.Pads():
            want = nl['nets'].get(f'{ref}.{p.GetNumber()}')
            if want and p.GetNetname() != want:
                p.SetNet(e.net(want))

    # ------------------------------------------------------------ 7. texts
    b.GetTitleBlock().SetTitle(TITLE)
    b.GetTitleBlock().SetDate(DATE)
    b.GetTitleBlock().SetRevision(REV)
    b.GetTitleBlock().SetCompany(COMPANY)
    b.GetTitleBlock().SetComment(0, ORIGIN)
    drop = {'5V', '12V_OUT'}
    for d in list(b.GetDrawings()):
        if d.GetClass() == 'PCB_SHAPE' and d.GetLayer() == pcbnew.F_SilkS and 183 < mm(d.GetStart().x) < 187 and 55 < mm(d.GetStart().y) < 57.2 and \
                55 < mm(d.GetEnd().y) < 57.2 and mm(d.GetEnd().x) < 187:
            b.Delete(d)                      # pointer line to the old place of D11
            continue
        if d.GetClass() != 'PCB_TEXT':
            continue
        t, la, (x, y) = d.GetText(), d.GetLayer(), xy(d.GetPosition())
        if t.startswith('GMSL Deserializer'):
            b.Delete(d)
        elif t in drop and 147 < x < 152:
            b.Delete(d)
        elif t.startswith('PCB SHA'):
            d.SetText('S/N ________')

    def text(s, x, y, layer, size, thick, just=0, rot=0, keepout=False):
        t = pcbnew.PCB_TEXT(b)
        t.SetText(s)
        t.SetLayer(layer)
        t.SetPosition(P(x, y))
        t.SetTextSize(pcbnew.VECTOR2I(nm(size), nm(size)))
        t.SetTextThickness(nm(thick))
        t.SetTextAngleDegrees(rot)
        t.SetHorizJustify({-1: pcbnew.GR_TEXT_H_ALIGN_LEFT, 0: pcbnew.GR_TEXT_H_ALIGN_CENTER, 1: pcbnew.GR_TEXT_H_ALIGN_RIGHT}[just])
        if layer in (pcbnew.B_SilkS, B):
            t.SetMirrored(True)
        b.Add(t)
    S, SB = pcbnew.F_SilkS, pcbnew.B_SilkS
    text('RK-CAM4 rev A', 171.2, 92.4, S, 1.4, .24)
    text('derived from Antmicro', 171.2, 94.6, S, .9, .14)
    text('gmsl-deserializer', 171.2, 96.1, S, .9, .14)
    text('FSYNC', 181.7, 51.4, S, .8, .12)
    text('3V3 IN', 181.7, 52.5, S, .7, .11)
    text('9-15 V', 184.9, 41.5, S, .8, .12)
    text('INT', 126.65, 70.05, S, .7, .1)
    text('EN', 126.95, 74.4, S, .7, .1)
    for ref, (x, y, a) in REFS.items():
        r = e.fp(ref).Reference()
        r.SetPosition(P(x, y))
        r.SetTextAngleDegrees(a)
        r.SetTextSize(pcbnew.VECTOR2I(nm(.7), nm(.7)))
        r.SetTextThickness(nm(.12))
        r.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
        r.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
        r.SetKeepUpright(True)
    for ref in ('TP29', 'TP30'):
        e.fp(ref).Reference().SetVisible(False)

    # ------------------------------------------------------------ 8. zones and clean up
    filler = pcbnew.ZONE_FILLER(b)
    b.BuildConnectivity()
    filler.Fill(b.Zones())
    n = e.prune({'GND', '+1V8', '+12V', '/Connectors/DC_IN', V5, V3})
    print(f'removed {n} dead end tracks and vias')
    b.BuildConnectivity()
    filler.Fill(b.Zones())
    pcbnew.SaveBoard(dst, b)
    t = open(dst, encoding='utf-8').read()                      # surface finish, upstream leaves it open
    assert t.count('(copper_finish "None")') == 1
    t = t.replace('(copper_finish "None")', f'(copper_finish "{FINISH}")')
    t = t.replace('(capping no)', '(capping yes)').replace('(filling no)', '(filling yes)')         # 32 vias sit in solder pads
    open(dst, 'w', encoding='utf-8').write(t)
    print(f'added {e.made} tracks and vias; {len(list(b.GetFootprints()))} footprints; {os.path.getsize(dst) / 1e6:.2f} MB')


main()
