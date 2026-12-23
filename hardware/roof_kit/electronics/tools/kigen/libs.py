"""Symbol and footprint lookup over the KiCad 10 libraries, the Antmicro
hardware-components library and the project's own library."""
import copy
import glob
import os

from .sexp import Q, dumps, kid, kids, loads

ROOT = os.environ.get('KIGEN_KICAD_ROOT', '/opt/avkit/k10root/usr/share/kicad')
KSYM = f'{ROOT}/symbols'
KFP = f'{ROOT}/footprints'
ANT = os.environ.get('KIGEN_ANT', '/home/user/antmicro/hardware-components')
LOCAL = None       # <board dir>/src, set by build.py
MADE, MADE_FP = {}, {}

_libs, _ant = {}, {}


def _load(path):
    if path not in _libs:
        with open(path, encoding='utf-8') as f:
            _libs[path] = {str(s[1]): s for s in kids(loads(f.read()), 'symbol')}
    return _libs[path]


def _ant_index(kind):
    if kind not in _ant:
        ext = {'kicad-symbols': '.kicad_sym', 'kicad-footprints': '.kicad_mod'}[kind]
        _ant[kind] = {os.path.basename(p)[:-len(ext)]: p
                      for p in glob.glob(f'{ANT}/{kind}/*/*{ext}')}
    return _ant[kind]


def find_symbol(lib_id):
    """'Lib:Name' (KiCad), 'ant:Name' (Antmicro) or 'rk1:Name' (project source library)."""
    lib, name = lib_id.split(':', 1)
    if lib == 'ant':
        idx = _ant_index('kicad-symbols')
        if name not in idx:
            raise KeyError(f'{lib_id}: no such Antmicro symbol')
        table = _load(idx[name])
        if name not in table:
            name = next(iter(table))
    elif lib == 'local':
        table = MADE if name in MADE else _load(f'{LOCAL}/local.kicad_sym')
    else:
        table = _load(f'{KSYM}/{lib}.kicad_sym')
    if name not in table:
        near = [n for n in table if name.lower()[:5] in n.lower()][:12]
        raise KeyError(f'{lib_id}: not found; similar: {near}')
    return flatten(table, name)


def flatten(table, name):
    s = copy.deepcopy(table[name])
    ext = kid(s, 'extends')
    if not ext:
        return s
    base = flatten(table, str(ext[1]))
    old = str(base[1])
    base[1] = Q(name)
    for u in kids(base, 'symbol'):
        u[1] = Q(name + str(u[1])[len(old):])
    mine = {str(p[1]): p for p in kids(s, 'property')}
    for i, c in enumerate(base):
        if isinstance(c, list) and c[0] == 'property' and str(c[1]) in mine:
            base[i] = mine.pop(str(c[1]))
    at = max(i for i, c in enumerate(base) if isinstance(c, list) and c[0] == 'property') + 1
    for p in mine.values():
        base.insert(at, p)
    return base


def symbol_pins(sym):
    """-> [(unit, number, name, etype, x, y, rot, length)], body style 1 only."""
    out = []
    base = str(sym[1])
    for u in kids(sym, 'symbol'):
        unit, style = str(u[1])[len(base) + 1:].split('_')
        if style not in ('0', '1'):
            continue
        for p in kids(u, 'pin'):
            at = kid(p, 'at')
            out.append((int(unit), str(kid(p, 'number')[1]), str(kid(p, 'name')[1]), str(p[1]),
                        float(at[1]), float(at[2]), int(float(at[3])) if len(at) > 3 else 0,
                        float(kid(p, 'length')[1])))
    return out


def unit_count(sym):
    base = str(sym[1])
    return max([int(str(u[1])[len(base) + 1:].split('_')[0]) for u in kids(sym, 'symbol')] + [1]) or 1


def find_footprint(fp_id):
    """-> path of the .kicad_mod file."""
    lib, name = fp_id.split(':', 1)
    if lib in ('ant', 'antmicro-footprints'):
        idx = _ant_index('kicad-footprints')
        if name in idx:
            return idx[name]
        raise KeyError(f'{fp_id}: no such Antmicro footprint')
    if lib == 'local':
        p = MADE_FP.get(name) or f'{LOCAL}/local.pretty/{name}.kicad_mod'
    else:
        p = f'{KFP}/{lib}.pretty/{name}.kicad_mod'
    if not os.path.exists(p):
        d = os.path.dirname(p)
        near = [f[:-10] for f in sorted(os.listdir(d)) if name.lower()[:8] in f.lower()][:15] if os.path.isdir(d) else 'no such library'
        raise KeyError(f'{fp_id}: not found; similar: {near}')
    return p


def search(pattern, kind='sym', limit=60):
    """Helper for board authors: list matching library ids."""
    import re
    rx = re.compile(pattern, re.I)
    out = []
    if kind == 'sym':
        for p in sorted(glob.glob(f'{KSYM}/*.kicad_sym')):
            lib = os.path.basename(p)[:-10]
            with open(p, encoding='utf-8') as f:
                for ln in f:
                    if ln.startswith('\t(symbol "'):
                        n = ln.split('"')[1]
                        if rx.search(n):
                            out.append(f'{lib}:{n}')
        out += [f'ant:{n}' for n in sorted(_ant_index('kicad-symbols')) if rx.search(n)]
    else:
        for p in sorted(glob.glob(f'{KFP}/*.pretty/*.kicad_mod')):
            n = os.path.basename(p)[:-10]
            if rx.search(n):
                out.append(f'{os.path.basename(os.path.dirname(p))[:-7]}:{n}')
        out += [f'ant:{n}' for n in sorted(_ant_index('kicad-footprints')) if rx.search(n)]
    return out[:limit]


def write_symbol_lib(path, symbols):
    lib = ['kicad_symbol_lib', ['version', '20251024'], ['generator', Q('kigen')],
           ['generator_version', Q('10.0')]] + [symbols[k] for k in sorted(symbols)]
    with open(path, 'w', encoding='utf-8') as f:
        f.write(dumps(lib) + '\n')


def make_symbol(name, left=(), right=(), top=(), bottom=(), fp='', desc='', mpn='', mfr='', datasheet='', width=None):
    """Define a rectangular symbol used as 'local:<name>'. Pins are (number, name, type); None leaves a gap.
    Types: input output bidirectional passive power_in power_out open_collector tri_state no_connect."""
    P = 2.54
    rows = max(len(left), len(right), 1)
    cols = max(len(top), len(bottom), 0)
    nl = max([len(p[1]) for p in left if p] + [0]) + max([len(p[1]) for p in right if p] + [0])
    vn = max([len(p[1]) for p in list(top) + list(bottom) if p] + [0])
    W = width or max(nl * 1.15 + 5.08, cols * P + 5.08, 10.16)
    W = round(W / 5.08 + .49) * 5.08
    H = (rows + 1) * P + (vn * 1.1 if vn else 0) * (2 if top and bottom else 1)
    H = round(H / 5.08 + .49) * 5.08
    f = '(effects (font (size 1.27 1.27)))'
    esc = lambda v: str(v).replace('\\', '\\\\').replace('"', '\\"')
    pins = ''

    def pin(p, x, y, r):
        return f'(pin {p[2] if len(p) > 2 else "passive"} line (at {x:g} {y:g} {r}) (length 5.08) (name "{esc(p[1])}" {f}) (number "{p[0]}" {f}))\n'
    y0 = round((rows - 1) / 2) * P
    for side, x, r in ((left, -W / 2 - 5.08, 0), (right, W / 2 + 5.08, 180)):
        for i, p in enumerate(side):
            if p:
                pins += pin(p, x, y0 - i * P, r)
    x0 = -round((cols - 1) / 2) * P
    for side, y, r in ((top, H / 2 + 5.08, 270), (bottom, -H / 2 - 5.08, 90)):
        for i, p in enumerate(side):
            if p:
                pins += pin(p, x0 + i * P, y, r)
    props = ''.join(f'(property "{k}" "{esc(v)}" (at 0 0 0) (hide yes) {f})\n' for k, v in
                    (('Reference', 'U'), ('Value', name), ('Footprint', fp), ('Datasheet', datasheet), ('Description', desc), ('MPN', mpn or name), ('Manufacturer', mfr)))
    txt = (f'(symbol "{name}" (pin_names (offset 1.016)) (exclude_from_sim no) (in_bom yes) (on_board yes) (in_pos_files yes) (duplicate_pin_numbers_are_jumpers no)\n{props}'
           f'(symbol "{name}_0_1" (rectangle (start {-W / 2:g} {H / 2:g}) (end {W / 2:g} {-H / 2:g}) (stroke (width 0.254) (type default)) (fill (type background))))\n'
           f'(symbol "{name}_1_1" {pins})\n(embedded_fonts no))')
    MADE[name] = loads(txt)
    return f'local:{name}'


def make_footprint(name, pads, body, courtyard=None, desc='', smd=True, pin1=None):
    """Define a footprint used as 'local:<name>'. pads: (number, type, shape, x, y, w, h[, drill]) with type
    'smd' | 'thru_hole' | 'np_thru_hole' and shape 'rect' | 'roundrect' | 'circle' | 'oval'. body and courtyard are
    (width, height) centred on the origin. The file is written to <board dir>/src/local.pretty."""
    cw, ch = courtyard or (body[0] + .5, body[1] + .5)
    f = '(effects (font (size 0.8 0.8) (thickness 0.12)))'
    o = [f'(footprint "{name}" (version 20260206) (generator "kigen") (generator_version "10.0") (layer "F.Cu") (descr "{desc}")',
         f'(property "Reference" "REF**" (at 0 {-ch / 2 - 1:g} 0) (layer "F.SilkS") {f})', f'(property "Value" "{name}" (at 0 {ch / 2 + 1:g} 0) (layer "F.Fab") {f})',
         f'(attr {"smd" if smd else "through_hole"})']

    def rect(w, h, layer, sw, gap=False):
        c = [(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)]
        return [f'(fp_line (start {a[0]:g} {a[1]:g}) (end {b[0]:g} {b[1]:g}) (stroke (width {sw}) (type solid)) (layer "{layer}"))' for a, b in zip(c, c[1:] + c[:1])]
    o += rect(cw, ch, 'F.CrtYd', .05) + rect(body[0], body[1], 'F.Fab', .1) + rect(body[0] + .24, body[1] + .24, 'F.SilkS', .12)
    if pin1:
        o.append(f'(fp_circle (center {pin1[0]:g} {pin1[1]:g}) (end {pin1[0] + .2:g} {pin1[1]:g}) (stroke (width 0.2) (type solid)) (fill yes) (layer "F.SilkS"))')
    for p in pads:
        num, ty, sh, x, y, w, h = p[:7]
        ex = f'(drill {p[7]:g}) ' if len(p) > 7 else ''
        lay = '"F.Cu" "F.Mask" "F.Paste"' if ty == 'smd' else '"*.Cu" "*.Mask"'
        rr = ' (roundrect_rratio 0.2)' if sh == 'roundrect' else ''
        o.append(f'(pad "{num}" {ty} {sh} (at {x:g} {y:g}) (size {w:g} {h:g}) {ex}(layers {lay}){rr})')
    os.makedirs(f'{LOCAL}/local.pretty', exist_ok=True)
    path = f'{LOCAL}/local.pretty/{name}.kicad_mod'
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('\n\t'.join(o) + '\n)\n')
    MADE_FP[name] = path
    return f'local:{name}'
