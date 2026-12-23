"""Net classes, class patterns and copper rules must be the ones of the upstream project. Runs on the host.

usage: check_classes.py <upstream .kicad_pro> <rk-cam4 .kicad_pro>
"""
import json
import sys

a, b = (json.load(open(p, encoding='utf-8')) for p in sys.argv[1:3])
ca, cb = ({c['name']: c for c in p['net_settings']['classes']} for p in (a, b))
keys = ('clearance', 'track_width', 'via_diameter', 'via_drill', 'diff_pair_width', 'diff_pair_gap')
bad = [f'{n}.{k}' for n in ca for k in keys if ca[n].get(k) != cb.get(n, {}).get(k)]
pats = lambda p: sorted((x['netclass'], x['pattern']) for x in p['net_settings']['netclass_patterns'])
rules = lambda p: {k: v for k, v in p['board']['design_settings']['rules'].items() if k.startswith(('min_', 'solder'))}
ra, rb = rules(a), rules(b)
bad += [f'rule {k}' for k in ra if ra[k] != rb.get(k)]
if pats(a) != pats(b) or set(ca) != set(cb):
    bad.append('net class assignment')
print(f'net classes against upstream: {len(ca)} classes, {len(pats(a))} assignments, {len(ra)} rules, ' + ('all equal' if not bad else f'DIFFERENT {bad}'))
sys.exit(bool(bad))
