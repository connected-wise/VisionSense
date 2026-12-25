"""Schematic part of the RK-CAM4 change. Runs on the host.

usage: edit_sch.py <upgraded upstream dir> <output dir>

Reads the four KiCad 10 schematic files made from the upstream project, applies the change list
in ecn.py and writes rk-cam4.kicad_sch with its three sub sheets and rk-cam4.kicad_sym.
"""
import copy
import os
import re
import sys

from ecn import (ADDED, BOARD, CHANNELS, COMPANY, DATE, NAME, NEW_DNP, NEW_VALUE, ORDER, ORIGIN, REMOVED_REFS, REV,
                 SHEETS, TITLE, UP, uid)

sys.path.insert(0, os.path.join(os.path.dirname(BOARD), 'tools'))
from kigen.libs import find_symbol                                   # noqa: E402
from kigen.sexp import Q, dumps, kid, kids, loads                    # noqa: E402

FONT = ['effects', ['font', ['size', '1.27', '1.27']]]
INDUCTORS = {**{f'L{n}': 'Power inductor, 22 uH, shielded, MSS6132T series, PoC filter' for n in range(1, 5)},
             **{f'L{n}': 'Power over coax inductor, 6.8 uH, 1210POC series' for n in range(5, 9)},
             **{f'L{n}': 'Power inductor, 0.47 uH, 0603, PFL1609 series, PoC filter' for n in range(9, 17)}}


def num(v):
    s = f'{v:.4f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def prop(sym, name):
    for p in kids(sym, 'property'):
        if p[1] == name:
            return p
    return None


def ref_of(sym):
    return str(prop(sym, 'Reference')[2])


class Sheet:
    """One .kicad_sch file with the few editing operations this change needs."""

    def __init__(self, path, name, inst):
        with open(path, encoding='utf-8') as f:
            self.t = loads(f.read())
        self.name, self.inst = name, inst
        self.lib = kid(self.t, 'lib_symbols')
        self.n = 0
        kid(self.t, 'uuid')[1] = Q(uid('sheet', name)) if name != 'root' else kid(self.t, 'uuid')[1]

    # ---- reading
    def by_ref(self, ref):
        return next(s for s in kids(self.t, 'symbol') if ref_of(s) == ref)

    # ---- removing
    def drop(self, test):
        self.t[:] = [k for k in self.t if not (isinstance(k, list) and test(k))]

    def drop_refs(self, refs):
        self.drop(lambda k: k[0] == 'symbol' and ref_of(k) in refs)

    def drop_box(self, x0, y0, x1, y1, keep=()):
        """Remove every drawing item whose anchor points are all inside the box."""
        def inside(k):
            if k[0] in ('wire', 'bus', 'polyline'):
                pts = [(float(p[1]), float(p[2])) for p in kids(kid(k, 'pts'), 'xy')]
            elif kid(k, 'at'):
                pts = [(float(kid(k, 'at')[1]), float(kid(k, 'at')[2]))]
            else:
                return False
            if k[0] == 'symbol' and ref_of(k) in keep:
                return False
            return all(x0 <= x <= x1 and y0 <= y <= y1 for x, y in pts)
        gone = [ref_of(k) for k in kids(self.t, 'symbol') if inside(k)]
        self.drop(inside)
        return gone

    def drop_wires(self, wires):
        want = {frozenset(w) for w in wires}
        found = set()

        def hit(k):
            if k[0] != 'wire':
                return False
            p = frozenset((float(a[1]), float(a[2])) for a in kids(kid(k, 'pts'), 'xy'))
            if p in want:
                found.add(p)
                return True
            return False
        self.drop(hit)
        assert found == want, f'wires not found: {want - found}'

    def drop_at(self, kind, x, y):
        n = len(self.t)
        self.drop(lambda k: k[0] == kind and kid(k, 'at') and (float(kid(k, 'at')[1]), float(kid(k, 'at')[2])) == (x, y))
        assert len(self.t) == n - 1, f'{kind} at {x},{y}: {n - len(self.t)} found'

    # ---- adding
    def _id(self, *what):
        self.n += 1
        return ['uuid', Q(uid(self.name, *what, self.n))]

    def add(self, node):
        at = next((i for i, k in enumerate(self.t) if isinstance(k, list) and k[0] in ('sheet_instances', 'embedded_fonts')), len(self.t))
        self.t.insert(at, node)

    def wire(self, *pts):
        for a, b in zip(pts, pts[1:]):
            self.add(['wire', ['pts', ['xy', num(a[0]), num(a[1])], ['xy', num(b[0]), num(b[1])]],
                      ['stroke', ['width', '0'], ['type', 'default']], self._id('wire')])

    def junction(self, x, y):
        self.add(['junction', ['at', num(x), num(y)], ['diameter', '0'], ['color', '0', '0', '0', '0'], self._id('junction')])

    def label(self, text, x, y, rot=0, shape=None):
        just = {0: ['justify', 'left'], 90: ['justify', 'left'], 180: ['justify', 'right'], 270: ['justify', 'right']}[rot]
        if shape:
            self.add(['hierarchical_label', Q(text), ['shape', shape], ['at', num(x), num(y), str(rot)], FONT + [just], self._id('hl', text)])
        else:
            self.add(['label', Q(text), ['at', num(x), num(y), str(rot)], FONT + [just + ['bottom']], self._id('label', text)])

    def text(self, s, x, y, size=1.27, bold=False, thick=None):
        font = ['font', ['size', num(size), num(size)]]
        if thick or bold:
            font.append(['thickness', num(thick or size * .2)])
        if bold:
            font.append(['bold', 'yes'])
        self.add(['text', Q(s), ['exclude_from_sim', 'no'], ['at', num(x), num(y), '0'], ['effects', font, ['justify', 'left', 'bottom']], self._id('text')])

    def line(self, *pts):
        for a, b in zip(pts, pts[1:]):
            self.add(['polyline', ['pts', ['xy', num(a[0]), num(a[1])], ['xy', num(b[0]), num(b[1])]],
                      ['stroke', ['width', '0'], ['type', 'default']], self._id('line')])

    def box(self, x0, y0, x1, y1, title, lines=(), size=2):
        self.add(['rectangle', ['start', num(x0), num(y0)], ['end', num(x1), num(y1)], ['stroke', ['width', '0.3'], ['type', 'default']],
                  ['fill', ['type', 'none']], self._id('rect')])
        self.text(title, x0 + 1.5, y0 + 4, size, True)
        for i, s in enumerate(lines):
            self.text(s, x0 + 1.5, y0 + 8.4 + i * 3.4, 1.6)

    def lib_symbol(self, src):
        """Make sure the symbol is in this sheet's cache; returns the cached node."""
        kind, name = src.split(':', 1)
        for s in kids(self.lib, 'symbol'):
            if str(s[1]).split(':', 1)[1] == name:
                return s
        assert kind == 'ant', f'{src} is not cached in sheet {self.name}'
        s = copy.deepcopy(find_symbol(src))
        s[1] = Q(f'{NAME}:{s[1]}')
        for u in kids(s, 'symbol'):
            for p in kids(u, 'pin'):
                # the library marks the exposed pad as a power output, it is a ground pad
                if kid(p, 'name')[1] == 'EP':
                    p[1] = 'passive'
        self.lib.append(s)
        return s

    def place(self, src, ref, x, y, rot=0, mirror=None, footprint=None, dnp=False, at_ref=None, at_val=None, power=False, hide_val=False):
        cached = self.lib_symbol(src)
        props = {str(p[1]): str(p[2]) for p in kids(cached, 'property')}
        val_field = 'Value' if 'Val' not in props else 'Val'
        node = ['symbol', ['lib_id', cached[1]], ['at', num(x), num(y), str(rot)]]
        if mirror:
            node.append(['mirror', mirror])
        node += [['unit', '1'], ['body_style', '1'], ['exclude_from_sim', 'no'], ['in_bom', 'no' if power else 'yes'], ['on_board', 'yes'],
                 ['in_pos_files', 'yes'], ['dnp', 'yes' if dnp else 'no'], ['uuid', Q(uid('symbol', self.name, ref))]]
        ax, ay = at_ref or (x + 2.54, y - 2.54)
        vx, vy = at_val or (ax, ay + 2.54)
        ang = '90' if rot in (90, 270) else '0'
        hide_val = hide_val or ref[:2] == 'TP' or ref[0] == 'D'
        for k, v in props.items():
            if k.startswith('ki_'):
                continue
            if k == 'Reference':
                v = ref
            if k == 'Footprint' and footprint:
                v = f'{NAME}:{footprint}'
            p = ['property', Q(k), Q(v)]
            if k == 'Reference':
                p += [['at', num(ax), num(ay), ang]] + ([['hide', 'yes']] if power else [])
            elif k == val_field:
                p += [['at', num(vx), num(vy), ang]] + ([['hide', 'yes']] if hide_val else [])
            else:
                p += [['at', num(x), num(y), '0'], ['hide', 'yes']]
            node.append(p + [['show_name', 'no'], ['do_not_autoplace', 'no'], FONT + [['justify', 'right' if rot == 90 else 'left']]])
        nums = [str(kid(p, 'number')[1]) for u in kids(cached, 'symbol') for p in kids(u, 'pin')]
        for n in nums:
            node.append(['pin', Q(n), ['uuid', Q(uid('pin', self.name, ref, n))]])
        node.append(['instances', ['project', Q(NAME), ['path', Q(self.inst), ['reference', Q(ref)], ['unit', '1']]]])
        self.add(node)
        return node

    def revalue(self, ref, new):
        """Another value for a part that stays where it is."""
        sym = self.by_ref(ref)
        if all(str(k[1]) != str(new[1]) for k in kids(self.lib, 'symbol')):
            self.lib.append(copy.deepcopy(new))
        kid(sym, 'lib_id')[1] = new[1]
        for p in kids(new, 'property'):
            old = prop(sym, str(p[1]))
            if old is not None and p[1] not in ('Reference', 'Footprint'):
                old[2] = p[2]

    def reorder(self, ref, value, fields):
        """Another order code for a part that keeps its place, its footprint and its electrical value."""
        sym = self.by_ref(ref)
        lib = next(k for k in kids(self.lib, 'symbol') if str(k[1]) == str(kid(sym, 'lib_id')[1]))
        if value:                                                       # new symbol name, the old symbol leaves the cache when nobody uses it
            old, new = str(lib[1]).split(':', 1)[1], value
            have = [k for k in kids(self.lib, 'symbol') if str(k[1]) == f'{NAME}:{new}']
            if not have:
                have = [copy.deepcopy(lib)]
                have[0][1] = Q(f'{NAME}:{new}')
                for u in kids(have[0], 'symbol'):
                    u[1] = Q(str(u[1]).replace(old, new, 1))
                self.lib.append(have[0])
            lib = have[0]
            kid(sym, 'lib_id')[1] = Q(f'{NAME}:{new}')
            fields = {'Value': value, **fields}
        for node in (lib, sym):
            for k, v in fields.items():
                if prop(node, k) is not None:
                    prop(node, k)[2] = Q(v)
        assert prop(sym, 'MPN')[2] == fields['MPN'], ref

    def gnd(self, x, y):
        self.n += 1
        self.place('up:GND', f'#PWR9{self.n:03d}', x, y, at_ref=(x, y + 3.81), at_val=(x - 1.9, y + 3.3), power=True)

    def rail(self, name, x, y):
        self.n += 1
        self.place(f'up:{name}', f'#PWR9{self.n:03d}', x, y, at_ref=(x, y - 3.81), at_val=(x - 2.5, y - 3.3), power=True)

    def save(self, path):
        with open(path, 'w', encoding='utf-8') as f:
            # the reader keeps the two characters of a line break escape, write them back as one escape
            f.write(dumps(self.t).replace('\\\\n', '\\n') + '\n')


def common(s):
    """Title block, images, project name in the instance data, library nickname."""
    s.drop(lambda k: k[0] == 'image')
    tb = kid(s.t, 'title_block')
    tb[:] = ['title_block', ['title', Q(TITLE)], ['date', Q(DATE)], ['rev', Q(REV)], ['company', Q(COMPANY)],
             ['comment', '1', Q(ORIGIN)], ['comment', '2', Q('Changes: see CHANGES.md. Not built or tested yet.')]]
    for sym in kids(s.t, 'symbol') + kids(s.t, 'sheet'):
        for pr in kids(kid(sym, 'instances') or [], 'project'):
            if pr[1] == UP:
                pr[1] = Q(NAME)
    for sym in kids(s.lib, 'symbol'):
        sym[1] = Q(f"{NAME}:{str(sym[1]).split(':', 1)[1]}")
    for sym in kids(s.t, 'symbol'):
        lid = kid(sym, 'lib_id')
        lid[1] = Q(f"{NAME}:{str(lid[1]).split(':', 1)[1]}")
        fp = prop(sym, 'Footprint')
        if fp is not None and ':' in fp[2]:
            fp[2] = Q(f"{NAME}:{str(fp[2]).split(':', 1)[1]}")


def edit_power(s):
    """PoC feed from the protected outputs, boost and FFC limiter out, camera power protector in."""
    # 1. supply symbols of the four PoC filters become the outputs of U9
    for y, ch in ((60.96, 'A'), (87.63, 'B'), (113.03, 'C'), (139.7, 'D')):
        s.drop_at('symbol', 81.28, y)
        s.label(f'POC_V{ch}', 81.28, y, 90)
    # 2. LED supplies move from +5V to the 5 V of the FFC
    for y in (46.99, 128.27):
        s.drop_at('symbol', 388.62, y)
        s.label('FFC_5V', 388.62, y, 90, 'input')
    # 3. transistor Q1 with its gate divider
    gone = s.drop_box(44, 225, 66, 253, keep=('TP15',))
    s.drop_wires([[(50.8, 224.79), (50.8, 237.49)], [(63.5, 247.65), (63.5, 254.0)], [(50.8, 254.0), (63.5, 254.0)],
                  [(50.8, 254.0), (50.8, 252.73)]])
    s.drop_at('junction', 50.8, 224.79)
    s.drop_at('junction', 63.5, 254.0)
    # 4. boost converter block and FFC 5 V limiter block
    gone += s.drop_box(147.6, 169.2, 409, 268)
    s.drop(lambda k: k[0] == 'polyline' and [(float(p[1]), float(p[2])) for p in kids(kid(k, 'pts'), 'xy')] == [(300.99, 168.91), (300.99, 254.0)])
    left = [r for r in gone if not r.startswith('#')]
    assert set(left) <= set(REMOVED_REFS), sorted(set(left) - set(REMOVED_REFS))
    # 5. new block
    s.text('Camera power protector', 176.53, 180.34, 4, True, .8)
    ux, uy = 203.2, 208.28
    s.place('ant:MAX20087ATPA_VY+', 'U9', ux, uy, footprint=ADDED['U9'][2], at_ref=(ux + 2.54, uy + 27.94), at_val=(ux + 2.54, uy + 30.48))
    # 5a. logic supply from the FFC
    rail = 187.96
    s.label('FFC_3V3', 157.48, rail, 180, 'input')
    s.wire((157.48, rail), (165.1, rail), (175.26, rail), (193.04, rail), (241.3, rail), (251.46, rail), (251.46, rail + 2.54))
    s.wire((241.3, rail), (241.3, rail + 2.54))
    s.wire((193.04, rail), (193.04, uy), (ux, uy))
    for x in (165.1, 175.26, 193.04, 241.3):
        s.junction(x, rail)
    for ref, x in (('C68', 165.1), ('C69', 175.26)):
        s.place(ADDED[ref][1], ref, x, rail + 7.62, 90, footprint=ADDED[ref][2], at_ref=(x + 2.54, rail + 3.81), at_val=(x + 2.54, rail + 6.35))
        s.wire((x, rail), (x, rail + 2.54))
        s.gnd(x, rail + 7.62)
    # 5b. 12 V input
    y = uy + 2.54
    s.rail('+12V', 152.4, y - 2.54)
    s.wire((152.4, y - 2.54), (152.4, y), (160.02, y), (167.64, y), (ux, y))
    s.wire((152.4, y), (152.4, y + 2.54))
    s.junction(152.4, y)
    for ref, x in (('C61', 152.4), ('C62', 160.02), ('C63', 167.64)):
        s.place(ADDED[ref][1], ref, x, y + 7.62, 90, footprint=ADDED[ref][2], at_ref=(x + 1.27, y + 3.81), at_val=(x + 1.27, y + 6.35))
        if x != 152.4:
            s.wire((x, y), (x, y + 2.54))
            s.junction(x, y)
        s.gnd(x, y + 7.62)
    # 5c. control
    s.label('CAM_PWR_EN', 187.96, uy + 7.62, 180)
    s.wire((187.96, uy + 7.62), (ux, uy + 7.62))
    s.label('SDA_CAM', 187.96, uy + 10.16, 180, 'bidirectional')
    s.wire((187.96, uy + 10.16), (ux, uy + 10.16))
    s.label('SCL_CAM', 187.96, uy + 12.7, 180, 'input')
    s.wire((187.96, uy + 12.7), (ux, uy + 12.7))
    gx = 198.12
    s.wire((ux, uy + 17.78), (gx, uy + 17.78), (gx, uy + 20.32), (gx, uy + 22.86), (gx, uy + 25.4))
    s.wire((ux, uy + 20.32), (gx, uy + 20.32))
    s.wire((ux, uy + 22.86), (gx, uy + 22.86))
    s.junction(gx, uy + 20.32)
    s.junction(gx, uy + 22.86)
    s.gnd(gx, uy + 25.4)
    # 5d. right side
    rx = ux + 20.32
    for i, (ch, dy) in enumerate((('A', 0), ('B', 2.54), ('C', 5.08), ('D', 7.62))):
        s.wire((rx, uy + dy), (rx + 5.08, uy + dy))
        s.label(f'POC_V{ch}', rx + 5.08, uy + dy, 0)
    s.wire((rx, uy + 11.43), (rx + 5.08, uy + 11.43))
    s.label('CAM_PWR_INT', rx + 5.08, uy + 11.43, 0)
    s.wire((rx, uy + 17.78), (rx + 2.54, uy + 17.78))
    s.place(ADDED['R88'][1], 'R88', rx + 2.54, uy + 17.78, 0, footprint=ADDED['R88'][2], at_ref=(rx + 2.54, uy + 15.24), at_val=(rx + 7.62, uy + 15.24))
    s.wire((rx + 7.62, uy + 17.78), (rx + 10.16, uy + 17.78), (rx + 10.16, uy + 22.86), (rx + 10.16, uy + 25.4))
    s.wire((rx, uy + 22.86), (rx + 10.16, uy + 22.86))
    s.junction(rx + 10.16, uy + 22.86)
    s.gnd(rx + 10.16, uy + 25.4)
    # 5e. pull ups and test points
    for ref, tp, x, net in (('R85', 'TP29', 241.3, 'CAM_PWR_EN'), ('R86', 'TP30', 251.46, 'CAM_PWR_INT')):
        s.place(ADDED[ref][1], ref, x, rail + 7.62, 90, footprint=ADDED[ref][2], at_ref=(x + 1.27, rail + 3.81), at_val=(x + 1.27, rail + 6.35))
    # a short stub under each pull up carries the net name and the test point
    s.wire((241.3, rail + 7.62), (241.3, rail + 11.43), (246.38, rail + 11.43))
    s.label('CAM_PWR_EN', 246.38, rail + 11.43, 0)
    s.place(ADDED['TP29'][1], 'TP29', 241.3, rail + 11.43, 180, footprint=ADDED['TP29'][2], at_ref=(232.41, rail + 11.43))
    s.junction(241.3, rail + 11.43)
    s.wire((251.46, rail + 7.62), (251.46, rail + 16.51), (256.54, rail + 16.51))
    s.label('CAM_PWR_INT', 256.54, rail + 16.51, 0)
    s.place(ADDED['TP30'][1], 'TP30', 251.46, rail + 16.51, 180, footprint=ADDED['TP30'][2], at_ref=(242.57, rail + 16.51))
    s.junction(251.46, rail + 16.51)
    # 5f. output capacitor and clamp diode of each channel
    for i, (ch, c, d) in enumerate((('A', 'C64', 'D21'), ('B', 'C65', 'D22'), ('C', 'C66', 'D23'), ('D', 'C67', 'D24'))):
        x, y = 160.02 + i * 25.4, 247.65
        s.label(f'POC_V{ch}', x, y, 180)
        s.wire((x, y), (x + 2.54, y), (x + 10.16, y), (x + 10.16, y + 2.54))
        s.wire((x + 2.54, y), (x + 2.54, y + 2.54))
        s.junction(x + 2.54, y)
        s.place(ADDED[c][1], c, x + 2.54, y + 7.62, 90, footprint=ADDED[c][2], at_ref=(x + 3.81, y + 3.81), at_val=(x + 3.81, y + 6.35))
        s.place(ADDED[d][1], d, x + 10.16, y + 2.54, 270, footprint=ADDED[d][2], at_ref=(x + 11.9, y + 3.81), at_val=(x + 11.9, y + 10.16))
        s.gnd(x + 2.54, y + 7.62)
        s.gnd(x + 10.16, y + 7.62)
    for i, line in enumerate((
            'U9 switches and limits the 12 V feed of each camera.',
            'Limit 362 mA per channel, set by R88 (60.4 k, 6 mA per kohm, +/-8 %).',
            'I2C address 0x28 (7 bit): ADDR is tied to GND.',
            'EN is pulled up to the 3.3 V of the FFC: no FFC power, no camera power.',
            'IN operates from 3 V to 15 V, absolute maximum 20 V.',
            'D21 to D24 clamp the negative swing of the PoC inductors when a coax is shorted.',
            'C64 to C67: 1 uF on each output as asked for by the U9 datasheet.',
            'Removed against the original: boost converter U3, FFC 5 V limiter U6,',
            'transistor Q1 and the +5V net. The LEDs now run from FFC_5V.')):
        s.text(line, 273.05, 194.31 + 5.08 * i, 1.778)


def edit_connectors(s):
    """Frame sync input J7, carrier trigger input isolated, nets handed to the power sheet."""
    s.drop_at('symbol', 41.91, 222.25)
    s.label('FFC_5V', 41.91, 222.25, 90, 'output')
    s.label('SDA_CAM', 292.1, 175.26, 180, 'bidirectional')
    s.label('SCL_CAM', 292.1, 177.8, 180, 'output')
    s.label('FFC_3V3', 294.64, 195.58, 180, 'output')
    # J7 block
    s.line((229.87, 229.87), (409, 229.87))
    s.text('External frame sync input', 243.84, 238.76, 4, True, .8)
    jx, jy = 262.89, 250.19
    s.place(ADDED['J7'][1], 'J7', jx, jy, 0, mirror='y', footprint=ADDED['J7'][2], at_ref=(256.54, 246.38), at_val=(270.51, 271.78))
    s.wire((jx, jy), (270.51, jy), (276.86, jy))
    s.label('FSYNC_IN', 265.43, jy, 0)
    s.place(ADDED['R83'][1], 'R83', 276.86, jy, 0, footprint=ADDED['R83'][2], at_ref=(276.86, jy - 2.54), at_val=(281.94, jy - 2.54))
    s.wire((281.94, jy), (288.29, jy), (293.37, jy))
    s.label('VSYNC_CAM1', 293.37, jy, 0)
    s.junction(288.29, jy)
    s.wire((288.29, jy), (288.29, jy + 2.54))
    s.place(ADDED['R84'][1], 'R84', 288.29, jy + 7.62, 90, footprint=ADDED['R84'][2], at_ref=(289.56, jy + 3.81), at_val=(289.56, jy + 6.35))
    s.gnd(288.29, jy + 7.62)
    s.wire((jx, jy + 2.54), (267.97, jy + 2.54), (267.97, jy + 5.08), (267.97, jy + 10.16), (267.97, jy + 12.7))
    s.wire((jx, jy + 5.08), (267.97, jy + 5.08))
    s.wire((jx, jy + 10.16), (267.97, jy + 10.16))
    s.junction(267.97, jy + 5.08)
    s.junction(267.97, jy + 10.16)
    s.gnd(267.97, jy + 12.7)
    s.add(['no_connect', ['at', num(jx), num(jy + 7.62)], s._id('nc')])
    for i, line in enumerate((
            'Frame sync input J7: 1 FSYNC 3.3 V, 2 GND, 3 GND, 4 not connected.',
            'VSYNC_CAM1 goes through U2 (1.8 V) to MFP2 and MFP3 of the MAX96724.',
            'R10 is not fitted, so the carrier GPIO cannot drive against J7.',
            'Fit R8 (200 R) to feed the same signal to MFP0 and MFP1 as well; remove R9 first.',
            'I2C: R11, R13, R66 and R67 are 0 R, so that a low from U7 or U9 stays below 0.36 V at the module.',
            'R12 and R14 are not fitted: only mux channel 0 (board A) or 2 (board B) of the carrier is used.',
            'R58 and R59 are not fitted: U8 has 10 k pull-ups on both sides.')):
        s.text(line, 234.95, 21.59 + 5.08 * i, 1.778)


ROOT_PINS = (('FFC_3V3', 231.14, 'output', 'input'), ('SDA_CAM', 233.68, 'bidirectional', 'bidirectional'),
             ('SCL_CAM', 236.22, 'output', 'input'))


def edit_root(s):
    """Three more nets between Connectors and Power, block diagram redrawn as schematic graphics."""
    for sh in kids(s.t, 'sheet'):
        name = str(prop(sh, 'Sheetname')[2])
        at = next(i for i, k in enumerate(sh) if isinstance(k, list) and k[0] == 'instances')
        for pin, y, shape_c, shape_p in ROOT_PINS:
            if name == 'Connectors':
                node = ['pin', Q(pin), shape_c, ['at', '148.59', num(y), '180'], ['uuid', Q(uid('sheetpin', name, pin))], FONT + [['justify', 'left']]]
            elif name == 'Power':
                node = ['pin', Q(pin), shape_p, ['at', '134.62', num(y), '0'], ['uuid', Q(uid('sheetpin', name, pin))], FONT + [['justify', 'right']]]
            else:
                continue
            sh.insert(at, node)
    for pin, y, _, _ in ROOT_PINS:
        s.wire((134.62, y), (148.59, y))
    s.text('Block diagram', 58.42, 40.64, 4, True, .8)
    s.box(20, 50, 78, 74, 'J1 Nano-Fit, 12 V camera bus', ('pin 1 +12 V (9 V to 15 V), pin 2 GND', 'F1 4 A, D1 TVS, Q2 + Q3 ideal diode'))
    s.box(100, 50, 160, 74, 'U9 MAX20087', ('4 x 362 mA switch and current limit', 'I2C 0x28, current read back'))
    s.box(182, 50, 240, 74, 'PoC filters, 4 x', ('22 uH + 6.8 uH + 2 x 0.47 uH', 'one per coax'))
    s.box(262, 50, 322, 74, 'J2 to J5 FAKRA Z, cameras A to D', ('GMSL2 3 or 6 Gbit/s down, 187.5 Mbit/s up', '12 V on the same coax'))
    s.box(20, 92, 78, 116, 'U4, U5 bucks', ('+12 V to 1.8 V and 1.2 V',))
    s.box(100, 92, 160, 116, 'U7 MAX96724', ('quad GMSL2 deserializer', 'I2C 0x27 (7 bit), 25 MHz crystal'))
    s.box(262, 92, 322, 122, 'J6, 50 way FFC to the carrier', ('CSI-2 port A and B, 4 lanes each', 'I2C 3.3 V, FFC_3V3, FFC_5V', 'two trigger lines (J6.32, J6.34)'))
    s.box(20, 134, 78, 158, 'J7 JST SH, frame sync', ('3.3 V, 30 Hz, from RK-NET',))
    s.box(100, 134, 160, 158, 'U2 buffer, 1.8 V', ('drives MFP2 (and MFP3)',))
    s.line((78, 62), (100, 62))
    s.line((160, 62), (182, 62))
    s.line((240, 62), (262, 62))
    s.line((49, 74), (49, 92))
    s.line((78, 104), (100, 104))
    s.line((160, 100), (292, 86), (292, 74))
    s.line((160, 108), (262, 108))
    s.line((78, 146), (100, 146))
    s.line((130, 134), (130, 116))
    s.text('H1 to H4 are not fitted. Mount the board with M3 screws', 318, 207, 1.778)
    s.text('from the top into 4 mm standoffs.', 318, 211, 1.778)
    s.text('CSI-2, 2 x 4 lanes', 190, 107, 1.8)
    s.text('GMSL2, AC coupled', 190, 95, 1.8)


def main():
    src, dst = sys.argv[1:3]
    root = f'/{ROOT_UUID}'
    root_sheet = Sheet(f'{src}/{UP}.kicad_sch', 'root', root)
    inst = {str(prop(sh, 'Sheetfile')[2]): f"{root}/{kid(sh, 'uuid')[1]}" for sh in kids(root_sheet.t, 'sheet')}
    sheets = {n: Sheet(f'{src}/{n}.kicad_sch', n, inst[f'{n}.kicad_sch']) for n in SHEETS}
    for s in [root_sheet] + list(sheets.values()):
        common(s)
    edit_power(sheets['power'])
    edit_connectors(sheets['connectors'])
    edit_root(root_sheet)
    for s in [root_sheet] + list(sheets.values()):
        for k in kids(s.t, 'symbol'):
            if ref_of(k) in NEW_DNP:
                kid(k, 'dnp')[1] = 'yes'
    for ref, name in NEW_VALUE.items():
        cached = next(k for s in sheets.values() for k in kids(s.lib, 'symbol') if str(k[1]) == f'{NAME}:{name}')
        next(s for s in sheets.values() if any(ref_of(k) == ref for k in kids(s.t, 'symbol'))).revalue(ref, cached)
    # footprint names in the symbols follow the names of the footprints on the board
    text = open(f'{src}/{UP}.kicad_pcb', encoding='utf-8').read()
    names = {}
    for part in re.split(r'\n\t\(footprint ', text)[1:]:
        ref = re.search(r'\(property "Reference" "([^"]*)"', part).group(1)
        names.setdefault(ref, re.match(r'"(?:[^":]*:)?([^"]*)"', part).group(1))
    names.update({r: v[2] for r, v in ADDED.items()})
    for s in [root_sheet] + list(sheets.values()):
        for k in kids(s.t, 'symbol'):
            if ref_of(k) in names:
                prop(k, 'Footprint')[2] = Q(f'{NAME}:{names[ref_of(k)]}')
                if ref_of(k) in INDUCTORS and prop(k, 'Description'):   # upstream's library text belongs to another part
                    prop(k, 'Description')[2] = Q(INDUCTORS[ref_of(k)])
                if ref_of(k) in ('J2', 'J3', 'J4', 'J5'):
                    prop(k, 'Value')[2] = Q('Conn_FAKRA_7-2287906-0')
    for refs, value, fields in ORDER:
        for ref in refs:
            next(s for s in sheets.values() if any(ref_of(k) == ref for k in kids(s.t, 'symbol'))).reorder(ref, value, fields)
    # symbols that are no longer used leave the cache
    table = {}
    for s in [root_sheet] + list(sheets.values()):
        used = {str(kid(k, 'lib_id')[1]) for k in kids(s.t, 'symbol')}
        s.lib[:] = [s.lib[0]] + [k for k in s.lib[1:] if str(k[1]) in used]
        for k in s.lib[1:]:
            c = copy.deepcopy(k)
            c[1] = Q(str(k[1]).split(':', 1)[1])
            table[str(c[1])] = c
    left = [ref_of(k) for s in sheets.values() for k in kids(s.t, 'symbol') if ref_of(k) in REMOVED_REFS]
    assert not left, left
    root_sheet.save(f'{dst}/{NAME}.kicad_sch')
    for n, s in sheets.items():
        s.save(f'{dst}/{n}.kicad_sch')
    lib = ['kicad_symbol_lib', ['version', '20251024'], ['generator', Q('rk-cam4 scripts')], ['generator_version', Q('10.0')]]
    with open(f'{dst}/{NAME}.kicad_sym', 'w', encoding='utf-8') as f:
        f.write(dumps(lib + [table[k] for k in sorted(table)]) + '\n')
    print(f'schematic: {sum(len([k for k in kids(s.t, "symbol") if not ref_of(k).startswith("#")]) for s in [root_sheet] + list(sheets.values()))} parts')


ROOT_UUID = '6c8ed07b-bd76-4fde-916b-286a1aa0c8da'
if __name__ == '__main__':
    main()
