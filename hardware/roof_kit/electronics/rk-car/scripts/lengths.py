#!/usr/bin/env python3
"""Track length of every differential pair net, measured from the released board file.

usage: lengths.py <work folder> <lengths.json>

Length is the sum of the track pieces of one net in mm, plus the pad to die length where the board file has one. Via
height is not included. Nets on both sides of a series capacitor or resistor are listed separately.
"""
import collections
import json
import os
import pickle
import re
import sys


def base(n):
    for a, b in ((r'\+$', '-'), (r'_P$', '_N')):
        if re.search(a, n):
            return re.sub(a, '', n), re.sub(a, b, n)
    return None


def main(work, out):
    d = pickle.load(open(os.path.join(work, 'final.pkl'), 'rb'))
    ln, cls, lays, wid = collections.Counter(), {}, collections.defaultdict(collections.Counter), collections.defaultdict(set)
    for t in d['tracks']:
        if 'diff' in t[9]:
            ln[t[6]] += t[8]
            cls[t[6]] = t[9].split(',')[0]
            lays[t[6]][t[5]] += t[8]
            wid[t[6]].add((t[5], round(t[4], 3)))
    die = collections.Counter()
    for p in d['pads']:
        die[p[2]] += p[11]
    vias = collections.Counter(v[4] for v in d['vias'])
    rows = []
    for n in sorted(ln):
        b = base(n)
        if b and b[1] in ln:
            q = b[1]
            rows.append(dict(pair=b[0], cls=cls[n], p_mm=round(ln[n], 3), n_mm=round(ln[q], 3), skew_mm=round(abs(ln[n] + die[n] - ln[q] - die[q]), 3),
                             vias=[vias[n], vias[q]], layers={k: round(v, 1) for k, v in sorted(lays[n].items())}))
    lone = sorted(n for n in ln if not any(n in (r['pair'] + s for s in ('+', '-', '_P', '_N')) for r in rows))
    json.dump(dict(pairs=rows, single_nets_in_pair_classes=lone), open(out, 'w'), indent=1)
    for r in rows:
        print(f"{r['cls']:24} {r['pair']:44} {r['p_mm']:8.2f} {r['n_mm']:8.2f} skew {r['skew_mm']:.3f} vias {r['vias']} {r['layers']}")
    print(len(rows), 'pairs, largest skew', max(r['skew_mm'] for r in rows))


if __name__ == '__main__':
    main(*sys.argv[1:3])
