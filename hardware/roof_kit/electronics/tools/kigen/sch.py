"""Schematic writer: grouped blocks, every pin carries a stub and a net label or power symbol."""
import math
import os

from . import libs
from .core import uid
from .sexp import Q, dumps, kid, kids

G = 1.27
PAPER = [('A4', 297, 210), ('A3', 420, 297), ('A2', 594, 420), ('A1', 841, 594), ('A0', 1189, 841)]


def q(s):
    return '"' + str(s).replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n') + '"'


def snap(v, g=G):
    return round(round(v / g) * g, 4)


def n(v):
    s = f'{v:.4f}'.rstrip('0').rstrip('.')
    return '0' if s in ('', '-0') else s


def text_w(s, size=1.27):
    return len(s) * size * 0.95


def rail_symbol(name):
    """Power symbol for a rail (bar on a stem) or ground."""
    gnd = 'GND' in name.upper()
    if gnd:
        art = ('(polyline (pts (xy 0 0) (xy 0 -1.27) (xy 1.27 -1.27) (xy 0 -2.54) (xy -1.27 -1.27) (xy 0 -1.27))'
               ' (stroke (width 0) (type default)) (fill (type none)))')
    else:
        art = ('(polyline (pts (xy -1.016 1.778) (xy 1.016 1.778)) (stroke (width 0.254) (type default)) (fill (type none)))'
               ' (polyline (pts (xy 0 0) (xy 0 1.778)) (stroke (width 0) (type default)) (fill (type none)))')
    f = '(effects (font (size 1.27 1.27)))'
    ang = 270 if gnd else 90
    return (f'(symbol {q("PWR_" + name)} (power global) (pin_numbers (hide yes)) (pin_names (offset 0) (hide yes)) '
            f'(exclude_from_sim no) (in_bom no) (on_board yes) (in_pos_files no) (duplicate_pin_numbers_are_jumpers no) '
            f'(property "Reference" "#PWR" (at 0 -6.35 0) (hide yes) {f}) (property "Value" {q(name)} (at 0 {-3.81 if gnd else 3.302} 0) {f}) '
            f'(property "Footprint" "" (at 0 0 0) (hide yes) {f}) (property "Datasheet" "" (at 0 0 0) (hide yes) {f}) '
            f'(property "Description" {q("Power symbol for net " + name)} (at 0 0 0) (hide yes) {f}) '
            f'(symbol {q("PWR_" + name + "_0_1")} {art}) '
            f'(symbol {q("PWR_" + name + "_1_1")} (pin power_in line (at 0 0 {ang}) (length 0) (name "" {f}) (number "1" {f}))) '
            f'(embedded_fonts no))')


FLAG = ('(symbol "PWR_FLAG" (power global) (pin_numbers (hide yes)) (pin_names (offset 0) (hide yes)) (exclude_from_sim no) '
        '(in_bom no) (on_board yes) (in_pos_files no) (duplicate_pin_numbers_are_jumpers no) '
        '(property "Reference" "#FLG" (at 0 6.35 0) (hide yes) (effects (font (size 1.27 1.27)))) '
        '(property "Value" "PWR_FLAG" (at 0 3.81 0) (effects (font (size 1.0 1.0)))) '
        '(property "Footprint" "" (at 0 0 0) (hide yes) (effects (font (size 1.27 1.27)))) '
        '(property "Datasheet" "" (at 0 0 0) (hide yes) (effects (font (size 1.27 1.27)))) '
        '(property "Description" "Marks a net as driven by a power source" (at 0 0 0) (hide yes) (effects (font (size 1.27 1.27)))) '
        '(symbol "PWR_FLAG_0_1" (polyline (pts (xy 0 0) (xy 0 1.27) (xy -1.016 1.905) (xy 0 2.54) (xy 1.016 1.905) (xy 0 1.27)) '
        '(stroke (width 0) (type default)) (fill (type none)))) '
        '(symbol "PWR_FLAG_1_1" (pin power_out line (at 0 0 90) (length 0) (name "" (effects (font (size 1.27 1.27)))) '
        '(number "1" (effects (font (size 1.27 1.27)))))) (embedded_fonts no))')


def gfx_box(sym, unit):
    """Bounding box of a unit's graphics and pins, symbol coordinates (y up)."""
    base = str(sym[1])
    xs, ys = [], []
    for u in kids(sym, 'symbol'):
        un, style = str(u[1])[len(base) + 1:].split('_')
        if int(un) not in (0, unit) or style not in ('0', '1'):
            continue
        for it in u:
            if not isinstance(it, list):
                continue
            if it[0] == 'rectangle':
                for k in ('start', 'end'):
                    xs.append(float(kid(it, k)[1])); ys.append(float(kid(it, k)[2]))
            elif it[0] == 'polyline':
                for p in kids(kid(it, 'pts'), 'xy'):
                    xs.append(float(p[1])); ys.append(float(p[2]))
            elif it[0] == 'circle':
                c, r = kid(it, 'center'), float(kid(it, 'radius')[1])
                xs += [float(c[1]) - r, float(c[1]) + r]; ys += [float(c[2]) - r, float(c[2]) + r]
            elif it[0] == 'pin':
                a = kid(it, 'at')
                xs.append(float(a[1])); ys.append(float(a[2]))
    return (min(xs or [0]), min(ys or [0]), max(xs or [0]), max(ys or [0]))


class Cell:
    """One drawn symbol unit with its stubs and labels, positioned relative to its anchor."""

    def __init__(self, board, part, unit, rot=0):
        self.b, self.p, self.unit, self.rot = board, part, unit, rot
        a = math.radians(rot)
        ca, sa = round(math.cos(a)), round(math.sin(a))

        def tr(x, y):   # symbol coords (y up) -> sheet offset (y down)
            return x * ca - y * sa, -(x * sa + y * ca)
        self.items = []
        seen = {}
        bx = gfx_box(part.sym, unit)
        pts = [tr(x, y) for x in (bx[0], bx[2]) for y in (bx[1], bx[3])]
        self.body = [min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts)]
        box = list(self.body)
        for un, num, name, et, x, y, prot, ln in part.pins:
            if un not in (0, unit):
                continue
            px, py = tr(x, y)
            d = (prot + rot) % 360          # direction from the pin end toward the body
            ox, oy = {0: (-1, 0), 180: (1, 0), 90: (0, 1), 270: (0, -1)}[d]
            net = part.nets[num]
            key = (round(px, 3), round(py, 3))
            if key in seen:
                if seen[key] != net:
                    raise ValueError(f'{part.ref}: stacked pins with different nets at {key}: {seen[key]} / {net}')
                continue
            seen[key] = net
            if net is None:
                self.items.append(('nc', px, py))
                continue
            st = 2.54
            ex, ey = px + ox * st, py + oy * st
            kind = 'pwr' if net in board.rails else 'lab'
            self.items.append((kind, px, py, ex, ey, ox, oy, net, et))
            w = (3.0 + text_w(net)) if kind == 'pwr' else (3.5 + text_w(net))
            if ox:
                box[0], box[2] = min(box[0], ex + min(0, ox * w)), max(box[2], ex + max(0, ox * w))
                box[1], box[3] = min(box[1], ey - 1.3), max(box[3], ey + 1.3)
            else:
                h = 4.5 if kind == 'pwr' else w
                box[1], box[3] = min(box[1], ey + min(0, oy * h)), max(box[3], ey + max(0, oy * h))
                hw = text_w(net) / 2 if kind == 'pwr' else 1.3
                box[0], box[2] = min(box[0], ex - hw), max(box[2], ex + hw)
        self.small = len(part.pins) <= 2
        self.box = box
        cap = max(text_w(part.ref), text_w(part.value))
        # two-pin part lying across the sheet: name above and value below, clear of the right-hand label
        self.flat = self.small and (rot in (90, 270) or any(it[0] != 'nc' and it[5] > 0 for it in self.items))
        if self.flat:
            self.box[1] = min(self.box[1], self.body[1] - 3.2); self.box[3] = max(self.box[3], self.body[3] + 3.2)
            mid = (self.body[0] + self.body[2]) / 2
            self.box[0], self.box[2] = min(self.box[0], mid - cap / 2), max(self.box[2], mid + cap / 2)
        elif self.small:
            self.box[2] = max(self.box[2], self.body[2] + 1.5 + cap)
        else:
            self.cap_y = self.box[1] - 1.5
            self.box[1] -= 5.6
            self.box[2] = max(self.box[2], self.box[0] + cap)

    @property
    def w(self):
        return self.box[2] - self.box[0]

    @property
    def h(self):
        return self.box[3] - self.box[1]


def cells_for(board, part):
    out = []
    rot = 0
    if len(part.pins) == 2 and part.lib_id.startswith('Device:') and part.units == 1:
        a, b = [part.nets[p[1]] for p in part.pins]
        vertical = part.pins[0][6] in (90, 270)
        dec = a in board.rails and b in board.rails
        if vertical and not dec:
            rot = 90
    for u in range(1, part.units + 1):
        out.append(Cell(board, part, u, rot))
    return out


def shelf(cells, maxw, gap=5.08):
    """Rows of cells; returns positions (x, y of each cell's box corner) and the total size."""
    pos, x, y, rowh, W = [], 0, 0, 0, 0
    for c in cells:
        w, h = c.w, c.h
        if x and x + w > maxw:
            x, y, rowh = 0, y + rowh + gap, 0
        pos.append((x, y))
        x += w + gap
        W, rowh = max(W, x - gap), max(rowh, h)
    return pos, W, y + rowh


class Sheet:
    def __init__(self, writer, title, notes):
        self.w, self.title, self.notes, self.out, self.used = writer, title, notes, [], {}
        self.pwr = 0


class Writer:
    def __init__(self, board, outdir):
        self.b, self.dir = board, outdir
        self.root = uid(board.name, 'root')
        self.lib = board.name
        self.pwrn = 0

    def sheet_uuid(self, title):
        return uid(self.b.name, 'sheet', title)

    def sym_name(self, part):
        return part.lib_id.split(':', 1)[1]

    def fields(self, items, x, y):
        s = ''
        for k, v, vis, px, py, just, rot in items:
            s += (f'\n\t\t(property {q(k)} {q(v)} (at {n(px)} {n(py)} {rot}) {"" if vis else "(hide yes) "}'
                  f'(effects (font (size 1.27 1.27)){" (justify " + just + ")" if just else ""}))')
        return s

    def inst(self, sheet, lib_id, x, y, rot, unit, ref, props, u, bom=True, dnp=False, pins=()):
        path = f'/{self.root}/{self.sheet_uuid(sheet)}' if sheet else f'/{self.root}'
        pin_s = ''.join(f'\n\t\t(pin {q(num)} (uuid {q(uid(u, "pin", num, i))}))' for i, num in enumerate(pins))
        return (f'\t(symbol (lib_id {q(lib_id)}) (at {n(x)} {n(y)} {rot}) (unit {unit}) (body_style 1) (exclude_from_sim no) '
                f'(in_bom {"yes" if bom else "no"}) (on_board yes) (in_pos_files yes) (dnp {"yes" if dnp else "no"}) (uuid {q(u)})'
                f'{props}{pin_s}\n\t\t(instances (project {q(self.b.name)} (path {q(path)} (reference {q(ref)}) (unit {unit}))))\n\t)')

    def power(self, out, sheet, net, x, y, ox, oy, used):
        gnd = 'GND' in net.upper()
        used['PWR_' + net] = ('raw', rail_symbol(net))
        # natural direction: ground points down (0,1), rails point up (0,-1) in sheet coords
        order = [(0, 1), (1, 0), (0, -1), (-1, 0)] if gnd else [(0, -1), (-1, 0), (0, 1), (1, 0)]
        rot = 90 * order.index((ox, oy))
        self.pwrn += 1
        ref = f'#PWR{self.pwrn:04d}'
        if ox:
            vx, vy, just, vr = x + ox * (3.0 if gnd else 2.9), y, 'left' if ox > 0 else 'right', 0
        else:
            vx, vy, just, vr = x, y + oy * (3.8 if gnd else 3.0), '', 0
        if rot in (90, 270):
            # KiCad stores text angle relative to the symbol; keep the label horizontal on the sheet
            vr = 90
            just = 'left'       # at 90 degrees KiCad turns the text over and swaps the side, so both directions need 'left'
        show = not gnd
        f = self.fields([('Reference', ref, False, x, y, '', 0), ('Value', net, show, vx, vy, just, vr if rot in (90, 270) else 0),
                         ('Footprint', '', False, x, y, '', 0), ('Datasheet', '', False, x, y, '', 0),
                         ('Description', '', False, x, y, '', 0)], x, y)
        out.append(self.inst(sheet, f'{self.lib}:PWR_{net}', x, y, rot, 1, ref, f, uid(self.b.name, sheet, 'pwr', self.pwrn),
                             bom=False, pins=('1',)))

    def draw(self, sheet, cell, X, Y, used):
        out, p = [], cell.p
        ax, ay = snap(X - cell.box[0]), snap(Y - cell.box[1])
        name = self.sym_name(p)
        used[name] = ('sym', p.sym)
        u = uid(self.b.name, 'sym', p.ref, cell.unit)
        if cell.flat:
            mx = ax + (cell.body[0] + cell.body[2]) / 2
            pr = [('Reference', p.ref, True, mx, ay + cell.body[1] - 1.6, '', cell.rot % 180), ('Value', p.value, True, mx, ay + cell.body[3] + 1.6, '', cell.rot % 180)]
        elif cell.small:
            rx = ax + cell.body[2] + 1.2
            my = ay + (cell.body[1] + cell.body[3]) / 2
            pr = [('Reference', p.ref, True, rx, my - 1.0, 'left', 0), ('Value', p.value, True, rx, my + 1.0, 'left', 0)]
        else:
            lx = ax + cell.box[0]
            tag = p.ref
            pr = [('Reference', tag, True, lx, ay + cell.cap_y - 2.2, 'left', 0), ('Value', p.value, True, lx, ay + cell.cap_y, 'left', 0)]
        pr += [('Footprint', f'{self.lib}:{p.fp.name}', False, ax, ay, '', 0), ('Datasheet', p.datasheet, False, ax, ay, '', 0),
               ('Description', p.desc, False, ax, ay, '', 0), ('MPN', p.mpn, False, ax, ay, '', 0),
               ('Manufacturer', p.mfr, False, ax, ay, '', 0)]
        pr += [(k, v, False, ax, ay, '', 0) for k, v in p.fields.items()]
        out.append(self.inst(sheet, f'{self.lib}:{name}', ax, ay, cell.rot, cell.unit, p.ref, self.fields(pr, ax, ay), u,
                             bom=not p.ref.startswith(('H', 'FID', 'TP')) or bool(p.mpn), dnp=p.dnp,
                             pins=[q_[1] for q_ in p.pins]))
        for i, it in enumerate(cell.items):
            if it[0] == 'nc':
                out.append(f'\t(no_connect (at {n(ax + it[1])} {n(ay + it[2])}) (uuid {q(uid(u, "nc", i))}))')
                continue
            kind, px, py, ex, ey, ox, oy, net, et = it
            x0, y0, x1, y1 = ax + px, ay + py, ax + ex, ay + ey
            out.append(f'\t(wire (pts (xy {n(x0)} {n(y0)}) (xy {n(x1)} {n(y1)})) (stroke (width 0) (type default)) (uuid {q(uid(u, "w", i))}))')
            if kind == 'pwr':
                self.power(out, sheet, net, x1, y1, ox, oy, used)
            else:
                rot = {(1, 0): 0, (-1, 0): 180, (0, -1): 90, (0, 1): 270}[(ox, oy)]
                shape = {'input': 'input', 'output': 'output', 'open_collector': 'output', 'tri_state': 'tri_state',
                         'bidirectional': 'bidirectional'}.get(et, 'passive')
                just = 'left' if rot in (0, 90) else 'right'
                out.append(f'\t(global_label {q(net)} (shape {shape}) (at {n(x1)} {n(y1)} {rot}) (fields_autoplaced yes) '
                           f'(effects (font (size 1.27 1.27)) (justify {just})) (uuid {q(uid(u, "l", i))}) '
                           f'(property "Intersheetrefs" "${{INTERSHEET_REFS}}" (at {n(x1)} {n(y1)} 0) (hide yes) (effects (font (size 1.27 1.27)))))')
        return out

    def flags(self, sheet_title, rails, X, Y, used):
        out, x = [], X
        for r in rails:
            x0, y0 = snap(x + 6), snap(Y + 8)
            i = uid(self.b.name, 'flag', r)
            used['PWR_FLAG'] = ('raw', FLAG)
            f = self.fields([('Reference', '#FLG' + str(len(out)), False, x0, y0, '', 0), ('Value', 'PWR_FLAG', False, x0, y0 - 4, '', 0),
                             ('Footprint', '', False, x0, y0, '', 0), ('Datasheet', '', False, x0, y0, '', 0), ('Description', '', False, x0, y0, '', 0)], x0, y0)
            self.nflag = getattr(self, 'nflag', 0) + 1
            out.append(self.inst(sheet_title, f'{self.lib}:PWR_FLAG', x0, y0, 0, 1, f'#FLG{self.nflag:03d}', f.replace('#FLG0', f'#FLG{self.nflag:03d}'), i, bom=False, pins=('1',)))
            out.append(f'\t(wire (pts (xy {n(x0)} {n(y0)}) (xy {n(x0)} {n(y0 + 2.54)})) (stroke (width 0) (type default)) (uuid {q(uid(i, "w"))}))')
            if 'GND' in r.upper():
                self.power(out, sheet_title, r, x0, y0 + 2.54, 0, 1, used)
            else:
                out.append(f'\t(global_label {q(r)} (shape passive) (at {n(x0)} {n(y0 + 2.54)} 270) (effects (font (size 1.27 1.27)) (justify right)) (uuid {q(uid(i, "l"))}))')
            x += 10.16
        return out

    def text(self, s, x, y, size=1.27, bold=False, key=''):
        return (f'\t(text {q(s)} (exclude_from_sim no) (at {n(x)} {n(y)} 0) (effects (font (size {size} {size}){" (bold yes)" if bold else ""}) '
                f'(justify left top)) (uuid {q(uid(self.b.name, "text", s[:60], n(x), n(y), key))}))')

    def file(self, path, u, paper, title, used, items, root=False, comment=''):
        b = self.b
        syms = []
        for name in sorted(used):
            kind, s = used[name]
            if kind == 'raw':
                syms.append('\t\t' + s.replace(f'(symbol "{name}"', f'(symbol "{self.lib}:{name}"', 1))
            else:
                c = [s[0], Q(f'{self.lib}:{name}')] + s[2:]
                syms.append(dumps(c, 2))
        si = '\t(sheet_instances (path "/" (page "1")))\n' if root else ''
        with open(path, 'w', encoding='utf-8') as f:
            f.write(f'(kicad_sch\n\t(version 20260306)\n\t(generator "eeschema")\n\t(generator_version "10.0")\n\t(uuid {q(u)})\n\t(paper {q(paper)})\n'
                    f'\t(title_block (title {q(title)}) (date {q(b.date)}) (rev {q(b.rev)}) (company {q(b.company)}) (comment 1 {q(comment)}) (comment 2 "Unprototyped engineering release. See docs for open items."))\n'
                    '\t(lib_symbols\n' + '\n'.join(syms) + '\n\t)\n' + '\n'.join(items) + '\n' + si + '\t(embedded_fonts no)\n)\n')

    def write(self):
        b = self.b
        b.check()
        # rails that need a flag: no power_out pin drives them
        driven = {p.nets.get(num) for p in b.parts for _, num, _, et, *_ in p.pins if et == 'power_out'}
        nets = b.netmap()
        need = sorted({net for net in b.rails if net in nets and net not in driven})
        # nets that are not rails but feed power_in pins also need a flag unless driven
        for p in b.parts:
            for _, num, _, et, *_ in p.pins:
                net = p.nets.get(num)
                if et == 'power_in' and net and net not in driven and net not in need:
                    need.append(net)
        files = []
        for si, (title, notes) in enumerate(b.sheets):
            used, items = {}, []
            blocks = []
            for p in b.parts:
                if p.sheet == title:
                    if p.block not in [x[0] for x in blocks]:
                        blocks.append((p.block, []))
                    next(x for x in blocks if x[0] == p.block)[1].append(p)
            if not blocks:
                continue
            packed = []
            for bt, parts in blocks:
                cs = [c for p in parts for c in cells_for(b, p)]
                big = [c for c in cs if not c.small]
                horiz = [c for c in cs if c.small and c.rot in (90, 270)]
                vert = [c for c in cs if c.small and c.rot not in (90, 270)]
                area = sum((c.w + 5) * (c.h + 5) for c in cs)
                maxw = max([c.w for c in cs] + [math.sqrt(area) * 1.5, text_w(bt, 2) + 6])
                seq, y = [], 0
                W = 0
                for grp in (big, horiz, vert):
                    if not grp:
                        continue
                    pos, w, h = shelf(grp, maxw)
                    seq += [(c, x, y + yy) for c, (x, yy) in zip(grp, pos)]
                    y += h + 5.08
                    W = max(W, w)
                packed.append((bt, seq, max(W, text_w(bt, 2)) + 10, y + 12))
            nf = need if si == 0 else []
            fl = [('flags', nf)] if nf else []

            def layout(pw):
                pos, x, y, rh = [], 0, 0, 0
                for bt, seq, w, h in packed:
                    if x and x + w > pw:
                        x, y, rh = 0, y + rh + 6, 0
                    pos.append((x, y)); x += w + 6; rh = max(rh, h)
                return pos, y + rh
            extra_h = (22 if notes else 8) + (26 if fl else 0)
            for paper, PW, PH in PAPER:
                usable = PW - 34
                if max(w for _, _, w, _ in packed) > usable:
                    continue
                pos, H = layout(usable)
                if H + extra_h + 60 <= PH:
                    break
            else:
                raise ValueError(f'sheet {title} does not fit A0; split it')
            x0, y0 = 17.78, 17.78
            items.append(self.text(title, x0, y0, 3.0, True))
            if notes:
                items.append(self.text(notes, x0, y0 + 6, 1.5))
            y0 += extra_h
            for (bt, seq, w, h), (bx, by) in zip(packed, pos):
                X, Y = snap(x0 + bx), snap(y0 + by)
                items.append(f'\t(rectangle (start {n(X)} {n(Y)}) (end {n(X + w)} {n(Y + h)}) (stroke (width 0.15) (type dash)) (fill (type none)) (uuid {q(uid(b.name, title, bt, "rect"))}))')
                items.append(self.text(bt, X + 2, Y + 2, 2.0, True))
                for c, cx, cy in seq:
                    items += self.draw(title, c, X + 5 + cx, Y + 8 + cy, used)
            if fl:
                yy = y0 + H + 4
                items.append(self.text('Nets fed from outside or through passive parts', x0, yy, 1.5, True))
                items += self.flags(title, nf, x0, yy + 2, used)
            fn = f'{b.name}-{si + 1:02d}-' + ''.join(ch if ch.isalnum() else '_' for ch in title.lower())[:32] + '.kicad_sch'
            self.file(os.path.join(self.dir, fn), uid(b.name, 'file', title), paper, f'{b.title}: {title}', used, items, comment=b.desc[:120])
            files.append((title, fn, len([p for p in b.parts if p.sheet == title]), notes))
        items = [self.text(b.title, 20, 18, 4, True), self.text(b.desc, 20, 27, 1.8)]
        for i, (title, fn, cnt, notes) in enumerate(files):
            x, y = 20.32 + (i % 3) * 86.36, 43.18 + (i // 3) * 38.1
            su = self.sheet_uuid(title)
            items.append(f'\t(sheet (at {n(x)} {n(y)}) (size 76.2 25.4) (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no) (stroke (width 0.15) (type solid)) (fill (color 0 0 0 0)) (uuid {q(su)})\n'
                         f'\t\t(property "Sheetname" {q(title)} (at {n(x)} {n(y - 0.7)} 0) (effects (font (size 1.8 1.8)) (justify left bottom)))\n'
                         f'\t\t(property "Sheetfile" {q(fn)} (at {n(x)} {n(y + 26)} 0) (effects (font (size 1.1 1.1)) (justify left top)))\n'
                         f'\t\t(instances (project {q(b.name)} (path "/{self.root}" (page "{i + 2}"))))\n\t)')
            import textwrap
            items.append(self.text(f'{cnt} parts\n' + '\n'.join(textwrap.wrap(notes, 56)[:5]), x + 2, y + 3, 1.27))
        rows = (len(files) + 2) // 3
        y = 43 + rows * 38.1
        if b.notes:
            items.append(self.text('Design notes', 20, y, 2.2, True))
            items.append(self.text('\n'.join(f'{i + 1}. {t}' for i, t in enumerate(b.notes)), 20, y + 6, 1.5))
        need_h = y + 12 + 2.6 * len(b.notes) + 45
        paper = next(p for p, w, h in PAPER[1:] if h >= need_h)
        self.file(os.path.join(self.dir, f'{b.name}.kicad_sch'), self.root, paper, b.title, {}, items, root=True, comment=b.desc[:120])
        self.write_libs()
        return files

    def write_libs(self):
        b = self.b
        os.makedirs(os.path.join(self.dir, 'lib', f'{b.name}.pretty'), exist_ok=True)
        syms = {}
        for p in b.parts:
            name = self.sym_name(p)
            syms[name] = dumps([p.sym[0], Q(name)] + p.sym[2:], 1)
        for r in b.rails:
            syms['PWR_' + r] = '\t' + rail_symbol(r)
        syms['PWR_FLAG'] = '\t' + FLAG
        for p in b.parts:
            for _, num, _, et, *_ in p.pins:
                pass
        with open(os.path.join(self.dir, 'lib', f'{b.name}.kicad_sym'), 'w', encoding='utf-8') as f:
            f.write('(kicad_symbol_lib\n\t(version 20251024)\n\t(generator "kicad_symbol_editor")\n\t(generator_version "10.0")\n' + '\n'.join(syms[k] for k in sorted(syms)) + '\n)\n')
        with open(os.path.join(self.dir, 'sym-lib-table'), 'w') as f:
            f.write(f'(sym_lib_table\n  (version 7)\n  (lib (name "{b.name}")(type "KiCad")(uri "${{KIPRJMOD}}/lib/{b.name}.kicad_sym")(options "")(descr "Symbols used by {b.name}"))\n)\n')
        with open(os.path.join(self.dir, 'fp-lib-table'), 'w') as f:
            f.write(f'(fp_lib_table\n  (version 7)\n  (lib (name "{b.name}")(type "KiCad")(uri "${{KIPRJMOD}}/lib/{b.name}.pretty")(options "")(descr "Footprints used by {b.name}"))\n)\n')
        for p in b.parts:
            dst = os.path.join(self.dir, 'lib', f'{b.name}.pretty', p.fp.name + '.kicad_mod')
            with open(p.fp_path, encoding='utf-8') as s, open(dst, 'w', encoding='utf-8') as d:
                d.write(s.read())
