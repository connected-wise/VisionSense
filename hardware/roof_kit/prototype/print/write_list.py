"""Writes print-list.csv, the presets and the tables of README.md from pieces.json and slices.json.

    python write_list.py [--out folder] [--profiles .../resources/profiles/BBL]

--profiles compares the keys of the presets with the profile files of Bambu Studio."""
import argparse
import csv
import json
import re
import sys
from pathlib import Path

import printer as pr
from solids import HERE

STAGE = dict(T='test print', C1='fit model', C2='working pod')
COLUMNS = ('plate', 'piece', 'name', 'count', 'stage', 'material', 'preset', 'nozzle', 'layer', 'walls', 'infill', 'supports', 'brim', 'orientation', 'height', 'slicer grams', 'slicer hours', 'notes')


def side(d):
    """Which face of the piece lies on the plate, seen in the pod."""
    x, y, z = d
    if z < -.99:
        return 'as in the pod'
    if z > .99:
        return 'upside down'
    if abs(z) > .1:
        return 'upside down, tilted' if z > .7 else 'tilted' if abs(z) > .3 else 'on the long side, tilted'
    w = [n for v, n in ((x, 'front'), (-x, 'rear'), (y, 'left'), (-y, 'right')) if v > .38]
    return 'on the ' + ' '.join(w) + ' side'


def support(p, job):
    if not p['support']:
        return 'none'
    return {'C1': 'tree, same material', 'C2': 'tree, contact layers Support for ABS or gap 0.2 mm', 'T': 'tree, see README'}[p['name'].split('_')[0]] if job != 'C2 dome' and job != 'C1 dome' else 'tree, same material, from the plate only'


def rows(stage, data, res):
    P = {p['name']: p for p in data['pieces']}
    for q in data['plates']:
        J, r = pr.JOBS[q['job']], res.get(q['file'], {})
        n = {}
        for i in q['items']:
            n[i['piece']] = n.get(i['piece'], 0) + 1
        total = sum(P[k]['cm3'] * c for k, c in n.items())
        for k, c in n.items():
            p, f = P[k], P[k]['cm3'] * c / total
            yield {'plate': q['file'][:-4], 'piece': k.split('_', 1)[1], 'name': p['title'], 'count': c, 'stage': f'{stage} {STAGE[stage]}', 'material': J['material'], 'preset': J['process'][0], 'nozzle': f"0.4 {q['side'] if q['side'] != 'both' else 'left or right'}",
                   'layer': J['layer'][0], 'walls': J['walls'][0], 'infill': f"{J['infill'][0]} % {J['infill'][1]}", 'supports': support(p, q['job']), 'brim': p['brim'] or 'none', 'orientation': side(p['down']) if stage != 'T' else 'as placed',
                   'height': round(p['size'][2], 1), 'slicer grams': round(r['g'] * f, 1) if r else '', 'slicer hours': round(r['h'] * f, 2) if r else '',
                   'notes': '; '.join(x for x in (p['note'], '' if p['mark'] or stage == 'T' else 'no number on the piece' if 'no text' not in p['note'] else '') if x)}


def table(stage, data, res):
    P = {p['name']: p for p in data['pieces']}
    out = ['| Plate | Pieces | Material | Nozzle | Support | Height (mm) | Grams | Hours |', '|---|---|---|---|---|---:|---:|---:|']
    g = h = 0
    for q in data['plates']:
        n = {}
        for i in q['items']:
            n[i['piece']] = n.get(i['piece'], 0) + 1
        s = [k.split('_', 1)[1].replace('RK1-', '') + (f' x{c}' if c > 1 else '') for k, c in n.items()]
        r = res.get(q['file'], dict(g=0, h=0))
        g, h = g + r['g'], h + r['h']
        out.append(f"| `{q['file'][:-4]}` | {', '.join(s)} | {pr.JOBS[q['job']]['material']} | {q['side'] if q['side'] != 'both' else 'any'} | {'yes' if q['support'] else 'no'} | {max(P[k]['size'][2] for k in n):.0f} | {r['g']:.0f} | {r['h']:.1f} |")
    return out + [f"| **{len(data['plates'])} plates** | {len(P)} different, {sum(p['count'] for p in P.values())} in all | | | | | **{g:.0f}** | **{h:.0f}** |"]


def sums(D, res):
    out = ['| Stage | Plates | Pieces | PETG (kg) | PLA (kg) | ASA (kg) | Hours |', '|---|---:|---:|---:|---:|---:|---:|']
    for s, d in D.items():
        m = dict(PETG=0, PLA=0, ASA=0)
        for q in d['plates']:
            m[pr.JOBS[q['job']]['material']] += res[q['file']]['g'] / 1000
        out.append(f"| {s} {STAGE[s]} | {len(d['plates'])} | {sum(p['count'] for p in d['pieces'])} | " + ' | '.join(f'{v:.2f}' if v else '' for v in m.values()) + f" | {sum(res[q['file']]['h'] for q in d['plates']):.0f} |")
    return out


def tower(D):
    q = [q for q in D['C2']['plates'] if q.get('tower')]
    return ['| Plate | x | y |', '|---|---:|---:|'] + [f"| `{p['file'][:-4]}` | {p['tower'][0]} | {p['tower'][1]} |" for p in q]


def screws(D):
    out = ['| Stage | Screw | Count | Where |', '|---|---|---:|---|']
    return out + [f'| {s} | {t} | {n} | {w} |' for s, d in D.items() for n, t, w in d['screws']]


def changes(D):
    seen = {}
    for s, d in D.items():
        for c in d['changes']:
            seen.setdefault((s, c['part'], c['why']), None)
    return ['| Stage | Part in the CAD model | Difference |', '|---|---|---|'] + [f'| {s} | `{p}` | {w} |' for s, p, w in seen]


def order_c1():
    import order
    return ['| Step | What | How |', '|---:|---|---|'] + [f'| {i} | {title} | {text} |' for i, (title, text, _) in enumerate(order.steps(), 1)]


# ------------------------------------------------------------------ presets
def presets():
    """Small user presets: name of the official one and the changed values. The names of the brim types are from memory."""
    out = {}
    for n, J in pr.JOBS.items():
        if n == 'soft':
            continue
        name = f'RK1 {n} (not tried)'
        d = dict(type='process', name=name, inherits=J['process'][0], print_settings_id=name, version='02.09.00.89')
        d['from'] = 'User'
        d.update(wall_loops=str(J['walls'][0]), top_shell_layers=str(J['top']), bottom_shell_layers=str(J['bottom']), sparse_infill_density=f"{J['infill'][0]}%", sparse_infill_pattern=J['infill'][1], seam_position='aligned')
        d.update(dict(brim_type='outer_only', brim_width=str(J['brim']), brim_object_gap=str(J['gap'])) if J['brim'] else dict(brim_type='no_brim'))
        sup = 'dome' in n or n == 'C2 wall'
        d.update(enable_support='1' if sup else '0', support_type='tree(auto)', support_threshold_angle=str(J['threshold'][0]), support_top_z_distance=str(J['z_gap']), support_on_build_plate_only='1' if 'dome' in n else '0')
        out[name] = d
    for m in ('ASA', 'PETG'):
        name = f'RK1 {m} (not tried)'
        d = dict(type='filament', name=name, inherits=pr.MATERIAL[m]['preset'][0], filament_settings_id=[name], version='02.09.00.89', filament_shrink=[f"{pr.MATERIAL[m]['shrink']}%"])
        d['from'] = 'User'
        out[name] = d
    return out


def compare(folder, sets):
    """Every changed key must be known to the official preset, with the same kind of value."""
    def full(name, kind):
        d = json.loads((folder / kind / f'{name}.json').read_text())
        return {**(full(d['inherits'], kind) if d.get('inherits') else {}), **d}
    bad, n = [], 0
    for name, d in sets.items():
        base = full(d['inherits'], d['type'])
        for k, v in d.items():
            if k in ('type', 'name', 'from', 'inherits', 'version', 'print_settings_id', 'filament_settings_id', 'brim_type'):
                continue
            n += 1
            if k not in base or type(base[k]) is not type(v):
                bad.append((name, k, base.get(k), v))
    print(f'{n} values of {len(sets)} presets: key and kind known in the profile files' if not bad else f'not known: {bad}')
    return bad


def fill(text, name, lines):
    a, b = f'<!-- table {name} -->', f'<!-- end {name} -->'
    if a not in text:
        raise ValueError('README.md has no place for the table ' + name)
    return re.sub(re.escape(a) + '.*?' + re.escape(b), lambda _: '\n'.join([a, *lines, b]), text, flags=re.S)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('--out', type=Path, default=HERE)
    a.add_argument('--profiles', type=Path)
    a = a.parse_args()
    D, res = (json.loads((a.out / f).read_text()) for f in ('pieces.json', 'slices.json'))
    L = [r for s, d in D.items() for r in rows(s, d, res)]
    with open(a.out / 'print-list.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, COLUMNS, lineterminator='\n')
        w.writeheader()
        w.writerows(L)
    print(f'print-list.csv: {len(L)} rows')
    S = presets()
    (a.out / 'presets').mkdir(exist_ok=True)
    for n, d in S.items():
        (a.out / 'presets' / (n.replace(' (not tried)', '').replace(' ', '-') + '.json')).write_text(json.dumps(d, indent=4) + '\n')
    r = a.out / 'README.md'
    if r.exists():
        t = r.read_text()
        for n, x in [('sums', sums(D, res)), *[(f'plates {s}', table(s, D[s], res)) for s in D], ('tower', tower(D)), ('screws', screws(D)), ('changes', changes(D)), ('order', order_c1())]:
            t = fill(t, n, x)
        r.write_text(t)
        print('README.md: tables written')
    return 1 if a.profiles and compare(a.profiles, S) else 0


if __name__ == '__main__':
    sys.exit(main())
