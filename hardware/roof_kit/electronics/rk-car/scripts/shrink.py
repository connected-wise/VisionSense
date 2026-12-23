#!/usr/bin/env python3
"""Text level size reduction of a .kicad_pcb file. No KiCad needed.

strip(src, dst)    drops footprint artwork on User.5 and User.9 (3D style drawings of the parts) and on the fab layers.
compact(src, dst)  drops identifiers that nothing refers to, the text style of hidden fields, indentation, and rounds zone fill vertices to 0.1 um.

Neither function touches pads, tracks, vias, zone outlines, mask, paste, courtyard, edge or silkscreen.
verify_copper.py proves it with gerber and drill files.
"""
import os
import re
import sys

GFX = ('(fp_line', '(fp_rect', '(fp_poly', '(fp_circle', '(fp_arc', '(fp_curve', '(fp_text')
DROP = ('User.9', 'User.5', 'F.Fab', 'B.Fab')


def strip(src, dst):
    n = dict.fromkeys(DROP, 0)
    item, infp = None, False
    with open(src, encoding='utf-8') as f, open(dst, 'w', encoding='utf-8') as out:
        for line in f:
            ind = len(line) - len(line.lstrip('\t'))
            s = line.strip()
            if ind == 1:
                infp = s.startswith('(footprint')
            if infp and ind == 2 and item is None and s.startswith(GFX) and not s.endswith(')'):
                item = [line]
                continue
            if item is not None:
                item.append(line)
                if ind == 2 and s == ')':
                    t = ''.join(item)
                    m = re.search(r'\n\t\t\t\(layer "([^"]+)"', t)
                    if m and m.group(1) in n:
                        n[m.group(1)] += 1
                    else:
                        out.write(t)
                    item = None
                continue
            out.write(line)
    return n


HID = re.compile(r'(\n\t\t\t\(hide yes\)(?:\n\t\t\t\(uuid [^\n]*)?)\n\t\t\t\(effects\n(?:\t\t\t\t.*\n)+\t\t\t\)')
UU = re.compile(r'\(uuid "([0-9a-f-]{36})"\)')


def compact(src, dst, digits=4, keep=()):
    t = open(src, encoding='utf-8').read()
    # identifiers used by groups, generated items and DRC exclusions must stay
    used = set(keep)
    pro = os.path.join(os.path.dirname(os.path.abspath(dst)), 'rk-car.kicad_pro')
    if os.path.exists(pro):
        used.update(re.findall(r'[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}', open(pro, encoding='utf-8').read()))
    for m in re.finditer(r'\(members\s([^)]*)\)', t):
        used.update(re.findall(r'"([0-9a-f-]{36})"', m.group(1)))
    out = []
    for blk in re.split(r'(?=\n\t\()', t):
        kind = re.match(r'\n\t\((\w+)', blk)
        k = kind.group(1) if kind else ''
        own = None
        if k in ('footprint', 'zone', 'group', 'generated'):
            m = re.search(r'\n\t\t\(uuid "([0-9a-f-]{36})"\)', blk)
            own = m.group(1) if m else None
        if k == 'footprint':        # hidden fields do not need a text style
            blk = HID.sub(r'\1', blk)
        blk = UU.sub(lambda m: m.group(0) if m.group(1) in used or m.group(1) == own else '', blk)
        if k == 'zone' and '(filled_polygon' in blk:
            i = blk.index('(filled_polygon')
            blk = blk[:i] + re.sub(r'\(xy ([-\d.]+) ([-\d.]+)\)', lambda m: f'(xy {rnd(m[1], digits)} {rnd(m[2], digits)})', blk[i:])
        out.append(blk)
    t = ''.join(out)
    # one line per second level item, no indentation. Quoted strings hold no raw newline or tab in this format.
    t = re.sub(r'\n\t\t\t*', '\n', t)
    t = re.sub(r'\n\t?(?=\n)', '', t)
    lines, cur = [], ''
    for ln in t.split('\n'):
        s = ln.lstrip('\t')
        if ln.startswith('\t(') or not cur or len(cur) > 4000:
            if cur:
                lines.append(cur)
            cur = s
        else:
            cur += s if s.startswith((')', '(')) else ' ' + s
    lines.append(cur)
    t = '\n'.join(lines).replace(') (xy ', ')(xy ')
    open(dst, 'w', encoding='utf-8').write(t.rstrip() + '\n')


def rnd(s, digits):
    v = f'{float(s):.{digits}f}'.rstrip('0').rstrip('.')
    return '0' if v in ('-0', '') else v


if __name__ == '__main__':
    fn = {'strip': strip, 'compact': compact}[sys.argv[1]]
    print(fn(*sys.argv[2:4]) or '')
