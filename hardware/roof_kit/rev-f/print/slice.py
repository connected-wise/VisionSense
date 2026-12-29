"""Grams and hours of every plate with PrusaSlicer, an estimate for Bambu Studio. Writes the table of README.md.

    python slice.py         about five minutes"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

F = Path(__file__).resolve().parent
sys.path[:0] = [str(F.parents[1] / 'prototype' / 'print')]
sys.dont_write_bytecode = True


def one(q):
    import slicer
    return slicer.run(F / 'plates' / q['file'], q['job'], q['support'], brim=q['brim'])


def main():
    Q = json.loads((F / 'plates.json').read_text())
    with ProcessPoolExecutor(3) as ex:
        R = list(ex.map(one, Q))
    out = ['| Plate | Pieces | Preset | Support | Height (mm) | Grams | Hours |', '|---|---|---|---|---:|---:|---:|']
    for q, r in zip(Q, R):
        n = ', '.join(k + (f' x{c}' if c > 1 else '') for k, c in q['pieces'])
        if n.count('F-31') > 2:
            n = ', '.join([x for x in n.split(', ') if 'F-31' not in x] + ['F-31-1 to F-31-8'])
        out.append(f"| [{q['file'][:-4]}](plates/{q['file']}) | {n} | {q['job'].replace('C2 ', '')} | {'yes' if q['support'] else 'no'} | {q['high']} | {r['g']:.0f} | {r['h']:.1f} |")
        print(q['file'], round(r['g']), round(r['h'], 1), 'support', r['support_g'], r.get('messages') or r.get('msg') or '', flush=True)
    out.append(f"| **{len(Q)} plates** | | | | | **{sum(r['g'] for r in R):.0f}** | **{sum(r['h'] for r in R):.0f}** |")
    p = F / 'README.md'
    s = p.read_text()
    a, b = s.index('<!-- plates -->'), s.index('<!-- end plates -->')
    p.write_text(s[:a] + '<!-- plates -->\n' + '\n'.join(out) + '\n' + s[b:])


if __name__ == '__main__':
    main()
