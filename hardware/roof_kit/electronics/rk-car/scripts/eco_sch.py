#!/usr/bin/env python3
"""Step 1: write the RK-CAR schematic and project files from the upstream KiCad project.

Runs with any Python 3. Edits the text of the upstream files in place, so that everything
that is not listed in config.py stays byte for byte as Antmicro released it.
"""
import base64
import json
import os
import re
import shutil
import struct

import config as c


def blocks(t, kind):
    for m in re.finditer(r'\n\t\(' + kind + r'\b', t):
        e = t.index('\n\t)', m.start() + 1) + 3
        yield m.start(), e, t[m.start():e]


def prop(b, name, value):
    b2, n = re.subn(r'(\(property "%s" )"(?:[^"\\]|\\.)*"' % re.escape(name), lambda m: m.group(1) + '"' + value + '"', b, count=1)
    if n != 1:
        raise SystemExit(f'property {name} not found')
    return b2


def png_size(b):
    raw = base64.b64decode(''.join(re.findall(r'"([A-Za-z0-9+/=]+)"', b[b.index('(data'):])))
    return struct.unpack('>II', raw[16:24])


def ref_of(b):
    m = re.search(r'\(property "Reference" "([^"]*)"', b)
    return m.group(1) if m else ''


def lib_symbol(name):
    """Polarised capacitor symbol, graphics from Antmicro hardware-components (Apache-2.0)."""
    src = open(os.path.join(c.HWCOMP, 'components/panasonic-eee-ft1v681up/C_Pol_680u_35V_Panasonic-FT-D10mm-H10.2mm.kicad_sym')).read()
    i = src.index('\t(symbol "C_template_name_pol"')
    b = src[i:src.index('\n\t)', i) + 3]
    s = c.CAP['symbol']
    b = b.replace('"C_template_name_pol"', f'"{name}"', 1).replace('C_template_name_pol_', s + '_')
    b = prop(b, 'Value', s)
    b = prop(b, 'Footprint', c.CAP['footprint'])
    for k, v in c.CAP['fields'].items():
        b = prop(b, k, v)
    # no dielectric field on a polymer capacitor
    j = b.index('\t\t(property "Dielectric"')
    return b[:j] + b[b.index('\n\t\t)', j) + 5:]


def cap_instance(ref, at):
    x, y = at
    f = c.CAP['fields']
    out = [f'\t(symbol\n\t\t(lib_id "{c.CAP["lib"]}:{c.CAP["symbol"]}")\n\t\t(at {x} {y} 270)\n\t\t(unit 1)\n\t\t(body_style 1)\n'
           '\t\t(exclude_from_sim no)\n\t\t(in_bom yes)\n\t\t(on_board yes)\n\t\t(in_pos_files yes)\n\t\t(dnp no)\n'
           f'\t\t(uuid "{c.uid(ref)}")\n']

    def p(name, val, px, py, hide, ang=0):
        out.append(f'\t\t(property "{name}" "{val}"\n\t\t\t(at {px:.4f} {py:.4f} {ang})\n' + ('\t\t\t(hide yes)\n' if hide else '')
                   + '\t\t\t(show_name no)\n\t\t\t(do_not_autoplace no)\n\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n'
                   '\t\t\t\t\t(thickness 0.15)\n\t\t\t\t)\n\t\t\t\t(justify left)\n\t\t\t)\n\t\t)\n')
    # a field of a symbol turned by 270 degrees needs its own 90 degrees to read left to right
    p('Reference', ref, x + 2.54, y + 1.27, False, 90)
    p('Value', c.CAP['symbol'], x, y, True)
    p('Footprint', c.CAP['footprint'], x, y, True)
    for k, v in f.items():
        if k == 'Val':
            p(k, v, x + 2.54, y + 3.302, False, 90)
        elif k == 'Voltage':
            p(k, v, x + 2.54, y + 5.334, False, 90)
        else:
            p(k, v, x, y, True)
    for n in ('1', '2'):
        out.append(f'\t\t(pin "{n}"\n\t\t\t(uuid "{c.uid(ref + "-" + n)}")\n\t\t)\n')
    out.append(inst(ref) + '\t)\n')
    return ''.join(out)


ROOT = 'f569b0be-0afd-48b7-93ee-28582a4c645c'


def inst(ref):
    return (f'\t\t(instances\n\t\t\t(project "{c.NAME}"\n\t\t\t\t(path "/{ROOT}/{c.DCDC_SHEET}"\n'
            f'\t\t\t\t\t(reference "{ref}")\n\t\t\t\t\t(unit 1)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n')


def wire(p, q):
    return (f'\t(wire\n\t\t(pts\n\t\t\t(xy {p[0]:.4g} {p[1]:.4g}) (xy {q[0]:.4g} {q[1]:.4g})\n\t\t)\n\t\t(stroke\n\t\t\t(width 0)\n'
            f'\t\t\t(type default)\n\t\t)\n\t\t(uuid "{c.uid(f"wire{p}{q}")}")\n\t)\n')


def text(s, x, y):
    s = s.replace('\n', '\\n')
    return (f'\t(text "{s}"\n\t\t(exclude_from_sim no)\n\t\t(at {x} {y} 0)\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n\t\t\t)\n'
            f'\t\t\t(justify left bottom)\n\t\t)\n\t\t(uuid "{c.uid("text" + s)}")\n\t)\n')


def field(b, name):
    m = re.search(r'\(property "%s" "((?:[^"\\]|\\.)*)"' % re.escape(name), b)
    return m.group(1) if m else None


LIBRARY, CHANGED = {}, {}         # symbols for the project library, references changed by PARTS


def new_parts(t):
    """ECO-13 to ECO-17: another order code, same footprint, same nets. Works on the units of a part one by one."""
    lib_at = '\n\t(lib_symbols\n'
    old_ids = set()
    for s, e, b in list(blocks(t, 'symbol')):
        ref, mpn = ref_of(b), field(b, 'MPN')
        hit = c.new_part(ref, mpn)
        if not hit:
            continue
        eco, _, _, new, note = hit
        n = b
        old_id = re.search(r'\(lib_id "([^"]*)"\)', b).group(1)
        new_id = f'{c.NAME}:{new["Value"]}' if new.get('lib') else new.get('lib_id', old_id)
        n = n.replace(f'(lib_id "{old_id}")', f'(lib_id "{new_id}")', 1)
        for k, v in new.items():
            if k not in ('lib', 'lib_id'):
                n = prop(n, k, v)
        assert t.count(b) == 1 and n != b, ref
        t = t.replace(b, n, 1)
        CHANGED[ref] = (eco, note)
        if new_id == old_id:
            continue
        old_ids.add(old_id)
        if f'\n\t\t(symbol "{new_id}"' not in t:            # copy of the old symbol under the new name
            i = t.index(f'\t\t(symbol "{old_id}"')
            ls = t[i:t.index('\n\t\t)', i) + 5].replace(old_id, new_id).replace(f'(symbol "{old_id.split(":")[1]}_', f'(symbol "{new_id.split(":")[1]}_')
            for k, v in new.items():
                if k not in ('lib', 'lib_id'):
                    ls = prop(ls, k, v)
            j = t.index(lib_at) + len(lib_at)
            t = t[:j] + ls + t[j:]
            if new.get('lib'):
                LIBRARY[new_id] = re.sub(r'(?m)^\t', '', ls).replace(f'"{new_id}"', f'"{new_id.split(":")[1]}"', 1)
    for old_id in sorted(old_ids):                              # library symbols without a user on this sheet
        if f'(lib_id "{old_id}")' not in t:
            i = t.index(f'\t\t(symbol "{old_id}"')
            t = t[:i] + t[t.index('\n\t\t)', i) + 5:]
    return t


def som_power(t):
    """ECO-09, automatic start: new values, R308 fitted and its upper pin moved from PWR_BTN to +5V_AON. See DESIGN.md 5.2."""
    # library symbols that the sheet does not hold yet, taken from another upstream sheet
    src = open(os.path.join(c.UPSTREAM, 'usb_dp.kicad_sch'), encoding='utf-8').read()
    for lib in sorted({v['lib_id'] for v in c.START.values()}):
        if f'\n\t\t(symbol "{lib}"' not in t:
            i = src.index(f'\t\t(symbol "{lib}"')
            j = t.index('\n\t(lib_symbols\n') + len('\n\t(lib_symbols\n')
            t = t[:j] + src[i:src.index('\n\t\t)', i) + 5] + t[j:]
    for ref, new in c.START.items():
        b = next(b for s, e, b in blocks(t, 'symbol') if ref_of(b) == ref)
        n = re.sub(r'\(lib_id "[^"]*"\)', f'(lib_id "{new["lib_id"]}")', b, count=1)
        for k, v in new.items():
            if k != 'lib_id':
                n = prop(n, k, v)
        if ref == 'R308':
            n = n.replace('(in_bom no)', '(in_bom yes)', 1).replace('(dnp yes)', '(dnp no)', 1)
            assert '(dnp no)' in n and '(in_bom yes)' in n
        assert n != b
        t = t.replace(b, n, 1)
    # drop library symbols without a user on this sheet
    for old in ('antmicroResistors0402:R_47k_0402',):
        if f'(lib_id "{old}")' not in t:
            i = t.index(f'\t\t(symbol "{old}"')
            t = t[:i] + t[t.index('\n\t\t)', i) + 5:]
    # R308 pin 2: wire to PWR_BTN and its junction out, +5V_AON symbol in
    t = t.replace(next(b for s, e, b in blocks(t, 'wire') if '(xy 118.11 218.44) (xy 128.27 218.44)' in b), '', 1)
    t = t.replace(next(b for s, e, b in blocks(t, 'junction') if '(at 128.27 218.44)' in b), '', 1)
    pw = next(b for s, e, b in blocks(t, 'symbol') if '"Value" "+5V_AON"' in b and '\n\t\t(at 203.2 266.7 0)' in b)
    b = move(pw, (203.2, 266.7), (118.11, 218.44), '#PWR0905')
    t = insert(t, b)
    return insert(t, text('RK-CAR ECO-05: SW2 and R307 are not fitted. The board starts when VCC is applied.\n'
                          'ECO-09: R288, R308, C251 and C226 changed. R308 empties C251 while U72 waits, so that\n'
                          'every return of the supply gives a full button press for U70.\n'
                          'ECO-10: BT1 is not fitted, its temperature range is too small.\n'
                          'ECO-13: R24 is 2k2. VIN_PWR_ON is 0.14 V when U74 holds it low.', 15.24, 22.6))


def move(b, old, at, ref):
    """copy of a symbol at another place of the same sheet, with new identifiers"""
    b = b.lstrip('\n')
    dx, dy = at[0] - old[0], at[1] - old[1]
    b = re.sub(r'\(at ([-\d.]+) ([-\d.]+)', lambda m: f'(at {float(m[1]) + dx:.6g} {float(m[2]) + dy:.6g}', b)
    k = iter(range(9))
    b = re.sub(r'\(uuid "[^"]*"\)', lambda m: f'(uuid "{c.uid(ref + str(next(k)))}")', b)
    b = re.sub(r'\(reference "[^"]*"\)', f'(reference "{ref}")', b)
    return prop(b, 'Reference', ref) + '\n'


def dcdc(t):
    # ECO-03: U11 MODE2 strap from 200k to GND to 499k to VDD
    b = next(b for s, e, b in blocks(t, 'symbol') if ref_of(b) == 'R41')
    n = b.replace('(lib_id "antmicroResistors0402:R_200k_0402")', f'(lib_id "{c.R41["lib_id"]}")')
    for k in ('Value', 'MPN', 'Val', 'Description'):
        n = prop(n, k, c.R41[k])
    t = t.replace(b, n, 1)
    for s, e, b in list(blocks(t, 'symbol')):
        if '\n\t\t(at 64.77 55.88 0)' in b and '"Value" "GND"' in b:
            gnd = b
    t = t.replace(gnd, '', 1)
    w = next(b for s, e, b in blocks(t, 'wire') if '(xy 64.77 54.61) (xy 64.77 55.88)' in b)
    t = t.replace(w, '\n' + wire((64.77, 54.61), (64.77, 63.5)).rstrip('\n'), 1)
    add = ('\t(label "16V_VDD"\n\t\t(at 64.77 63.5 0)\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n\t\t\t)\n'
           f'\t\t\t(justify left bottom)\n\t\t)\n\t\t(uuid "{c.uid("lblvdd")}")\n\t)\n')
    # ECO-04: 5V_AON enable divider
    b = next(b for s, e, b in blocks(t, 'symbol') if ref_of(b) == 'R251')
    n = b.replace('(lib_id "antmicroResistors0402:R_2k37_0402")', f'(lib_id "{c.R251["lib_id"]}")')
    for k in ('Value', 'MPN', 'Val', 'Description'):
        n = prop(n, k, c.R251[k])
    t = t.replace(b, n, 1)
    i = t.index('\t\t(symbol "antmicroResistors0402:R_2k37_0402"')
    ls = t[i:t.index('\n\t\t)', i) + 5]
    new = ls.replace('R_2k37_0402', 'R_4k99_0402')
    for k in ('MPN', 'Val', 'Description'):
        new = prop(new, k, c.R251[k])
    cap_ls = lib_symbol(f'{c.CAP["lib"]}:{c.CAP["symbol"]}')
    cap_ls = '\n'.join('\t' + l for l in cap_ls.split('\n')) + '\n'
    t = t.replace(ls, new + cap_ls, 1)
    # ECO-02: bulk capacitors
    pw = next(b for s, e, b in blocks(t, 'symbol') if '"Value" "SYS_VIN_HV"' in b and '(at 233.68 34.29 0)' in b)
    gn = next(b for s, e, b in blocks(t, 'symbol') if '\n\t\t(at 72.39 55.88 0)' in b and '"Value" "GND"' in b)

    def clone(b, old, at, ref):
        b = b.lstrip('\n').replace('\n\t\t(mirror y)', '')
        dx, dy = at[0] - old[0], at[1] - old[1]
        b = re.sub(r'\(at ([-\d.]+) ([-\d.]+)', lambda m: f'(at {float(m[1]) + dx:.6g} {float(m[2]) + dy:.6g}', b)
        k = iter(range(9))
        b = re.sub(r'\(uuid "[^"]*"\)', lambda m: f'(uuid "{c.uid(ref + str(next(k)))}")', b)
        b = prop(b, 'Reference', ref)
        return b[:b.index('\t\t(instances')] + inst(ref) + '\t)\n'
    xs = [p[1][0] for p in c.CAPS]
    y0 = c.CAPS[0][1][1]
    add += clone(pw, (233.68, 34.29), (xs[0], y0 - 2.54), '#PWR0901').replace('(justify right)', '(justify left)')
    for i, (ref, at, *_) in enumerate(c.CAPS):
        add += cap_instance(ref, at) + clone(gn, (72.39, 55.88), (at[0], at[1] + 6.35), f'#PWR090{i + 2}')
        add += wire(at, (at[0], at[1] - 2.54)) + wire((at[0], at[1] + 5.08), (at[0], at[1] + 6.35))
        if i:
            add += wire((xs[i - 1], y0 - 2.54), (at[0], y0 - 2.54))
    for x in xs[1:-1]:
        add += f'\t(junction\n\t\t(at {x} {y0 - 2.54})\n\t\t(diameter 0)\n\t\t(color 0 0 0 0)\n\t\t(uuid "{c.uid(f"j{x}")}")\n\t)\n'
    add += text('RK-CAR ECO-02: 3 x 1 mF for the\nmodule 1 ms peak power.\nECO-03: R41 to VDD, 6 ms soft\nstart, 100 % current limit.', 62.23, 78.74)
    add += text('RK-CAR ECO-04:\nEN = 2.14 V\nat VCC = 23.5 V', 34.29, 189.23)
    return insert(t, add)


def insert(t, add):
    i = t.rstrip().rindex('\n)')
    for k in ('\n\t(sheet_instances', '\n\t(embedded_fonts'):
        if k in t:
            i = min(i, t.rindex(k))
    return t[:i + 1] + add + t[i + 1:]


def main():
    out = c.BOARD_DIR
    os.makedirs(os.path.join(out, 'lib', 'rk-car.pretty'), exist_ok=True)
    done, logos = set(), 0
    for name in [c.UP_NAME] + c.SHEETS:
        t = open(os.path.join(c.UPSTREAM, name + '.kicad_sch'), encoding='utf-8').read()
        # title block
        i = t.index('\n\t(title_block')
        j = t.index('\n\t)', i + 1) + 3
        tb = (f'\n\t(title_block\n\t\t(title "{c.TITLE}")\n\t\t(date "{c.DATE}")\n\t\t(rev "{c.REV}")\n\t\t(company "{c.COMPANY}")\n'
              + ''.join(f'\t\t(comment {k} "{v}")\n' for k, v in c.COMMENTS.items()) + '\t)')
        t = t[:i] + tb + t[j:]
        t = t.replace(f'(project "{c.UP_NAME}"', f'(project "{c.NAME}"')
        # Antmicro logo picture (the open source hardware mark stays)
        for s, e, b in list(blocks(t, 'image')):
            if png_size(b) == (1200, 381):
                t = t.replace(b, '', 1)
                logos += 1
        # component changes
        for s, e, b in list(blocks(t, 'symbol')):
            r = ref_of(b)
            if r in c.DNP or r in c.FIT:
                on = r in c.FIT
                old = ('no', 'yes') if on else ('yes', 'no')
                n = b.replace(f'(in_bom {old[0]})', f'(in_bom {old[1]})', 1).replace(f'(dnp {old[1]})', f'(dnp {old[0]})', 1)
                if n == b or f'(dnp {old[0]})' not in n:
                    raise SystemExit(f'{r}: unexpected fitting state')
                t = t.replace(b, n, 1)
                done.add(r)
            elif r == 'J1':
                n = b
                for k, v in re.findall(r'\(property "(Value|MPN|Datasheet)" "([^"]*)"', b):
                    n = prop(n, k, v.replace(c.J1_OLD, c.J1_NEW).replace('2034560003', '2034560008'))
                t = t.replace(b, n, 1)
                done.add('J1')
        t = new_parts(t)
        if name == 'dcdc':
            t = dcdc(t)
        elif name == 'expansion_connector':
            t = insert(t, text('RK-CAR ECO-06: R247, R248, R249 and R320 are fitted. They feed RK-NET. Upstream leaves them out.', 15.24, 12.7))
        elif name == 'csi':
            t = insert(t, text('RK-CAR ECO-11: R165 and R174 are fitted. The supplies of J11 and J10 come up with +3V3.\n'
                               'U71 can still switch them off: P0 low for J11, P1 low for J10.', 15.24, 191.77))
        elif name == 'som_power':
            t = som_power(t)
        elif name == 'usb_dp':
            t = insert(t, text('RK-CAR ECO-07b: U33 and its coupling capacitors are not fitted. J9 is a USB 2.0 service port.', 15.24, 12.7))
        fn = c.NAME if name == c.UP_NAME else name
        open(os.path.join(out, fn + '.kicad_sch'), 'w', encoding='utf-8').write(t)
    want = set(c.DNP) | set(c.FIT) | {'J1'}
    assert done == want, want - done
    assert logos == 15, logos
    for _, old, refs, *_ in c.PARTS:
        assert set(refs or []) <= set(CHANGED), (old, set(refs) - set(CHANGED))
    json.dump(CHANGED, open(os.path.join(c.WORK, 'parts.json'), 'w'), indent=0)

    # project file and design rules
    p = open(os.path.join(c.UPSTREAM, c.UP_NAME + '.kicad_pro'), encoding='utf-8').read()
    p = p.replace(c.UP_NAME, c.NAME)
    rules = json.loads(p)['board']['design_settings']['rules']
    old, new = f'{c.DRILL_OLD}', f'{c.DRILL_NEW}'
    for a, b in ([(f'"{k}": {rules[k]}', f'"{k}": {v}') for k, v in c.RULES.items()]          # ECO-12
                 + [(f'"via_drill": {old}', f'"via_drill": {new}'), (f'"diameter": 0.45,\n          "drill": {old}', f'"diameter": 0.45,\n          "drill": {new}')]):
        assert p.count(a) == 1, a
        p = p.replace(a, b)
    json.loads(p)
    open(os.path.join(out, c.NAME + '.kicad_pro'), 'w', encoding='utf-8').write(p)
    d = open(os.path.join(c.UPSTREAM, c.UP_NAME + '.kicad_dru'), encoding='utf-8').read()
    open(os.path.join(out, c.NAME + '.kicad_dru'), 'w', encoding='utf-8').write(d.rstrip('\n') + '\n' + c.HOLE_RULE)
    shutil.copyfile(os.path.join(c.UPSTREAM, 'LICENSE'), os.path.join(out, 'LICENSE'))

    # small project library for the added capacitor
    open(os.path.join(out, 'lib', 'rk-car.kicad_sym'), 'w', encoding='utf-8').write(
        '(kicad_symbol_lib\n\t(version 20251024)\n\t(generator "kicad_symbol_editor")\n\t(generator_version "10.0")\n'
        + lib_symbol(c.CAP['symbol']) + '\n' + ''.join(LIBRARY[k] for k in sorted(LIBRARY)) + ')\n')
    fp = open(os.path.join(c.HWCOMP, 'kicad-footprints/c-pol-panasonic-g-d10mm-h10-2mm/C_Pol_Panasonic-G-D10mm-H10.2mm.kicad_mod'), encoding='utf-8').read()
    nm = c.CAP['footprint'].split(':')[1]
    fp = fp.replace('C_Pol_Panasonic-G-D10mm-H10.2mm', nm)
    for s, e, b in list(blocks(fp, r'fp_(?:line|rect|text user)')) + list(blocks(fp, 'model')):
        if re.search(r'\(layer "(User\.\d|F\.Fab)"\)', b) or b.startswith('\n\t(model'):
            fp = fp.replace(b, '', 1)
    fp = fp.replace('(tags "capacitor electrolytic")', '(descr "10 mm can, 16.8 mm seated height. Land pattern of the Panasonic G case, from Antmicro hardware-components (Apache-2.0)")\n\t(tags "capacitor polymer hybrid")')
    open(os.path.join(out, 'lib', 'rk-car.pretty', nm + '.kicad_mod'), 'w', encoding='utf-8').write(fp)
    open(os.path.join(out, 'fp-lib-table'), 'w').write(
        '(fp_lib_table\n\t(version 7)\n\t(lib (name "rk-car") (type "KiCad") (uri "${KIPRJMOD}/lib/rk-car.pretty") (options "") (descr "Parts added by RK-CAR"))\n)\n')
    open(os.path.join(out, 'sym-lib-table'), 'w').write(
        '(sym_lib_table\n\t(version 7)\n\t(lib (name "rk-car") (type "KiCad") (uri "${KIPRJMOD}/lib/rk-car.kicad_sym") (options "") (descr "Parts added by RK-CAR"))\n)\n')
    print('schematic written,', len(done), 'parts changed,', len(CHANGED), 'parts with another order code or value,', logos, 'logo pictures removed')


if __name__ == '__main__':
    main()
