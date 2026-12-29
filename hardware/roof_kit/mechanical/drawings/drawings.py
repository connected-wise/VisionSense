"""Dimensioned drawings of the detailed pod, A3, from the solids of ../pod/pod.py.

    python drawings.py                 all sheets: RK1-drawings.pdf, svg/, list of the sheets in README.md
    python drawings.py --only 01 07-2  only these sheets, as single PDF files in the cache folder, nothing here is changed
    python drawings.py --check         all sheets and the check for overlapping text, nothing is written

The first run builds the model (about 2 minutes) and projects all views (about 10 minutes). Later runs read both from the cache folder,
see views.py. A change of the model or of spec.yaml makes them new.

paper.py page, text, dimensions, PDF and SVG | views.py projection, sections, holes | common.py model, tables, tolerance frames
sheets_pod.py DR-01, 02, 09, 10 | sheets_body.py DR-03 to 06 | sheets_rails.py DR-07, 08
"""
import re
import sys
import time

from common import HERE, META, V, Data
from paper import book


def main(a):
    only = [x for x in a if not x.startswith('-')]
    d = Data()
    todo = {}
    for m in ('sheets_pod', 'sheets_body', 'sheets_rails'):
        try:
            todo.update(__import__(m).sheets(d))
        except ModuleNotFoundError as e:
            if e.name != m:
                raise
    out, bad = [], 0
    for k in sorted(todo):
        if only and not any(k.startswith(o) for o in only):
            continue
        t = time.time()
        s = todo[k]()
        w = s.check()
        bad += len(w)
        print(f'{s.number} {s.page}/{s.pages} {s.title}: {time.time() - t:.1f} s, {len(w)} findings', flush=True)
        for q in w[:40]:
            print('    ' + q)
        out.append(s)
        if only:
            book([s], V.CACHE / f'{s.name}.pdf', s.title)
    p = HERE / 'README.md'
    old = re.search(r'<!-- state -->(\w*)', p.read_text(encoding='utf-8')) if p.exists() else None
    if '--check' in a and old and old[1] != META['state']:
        print(f'The sheets in this folder show the model {old[1]}, the model is now {META["state"]}. Run drawings.py again.')
    if only or '--check' in a:
        return bad
    (HERE / 'svg').mkdir(exist_ok=True)
    for f in (HERE / 'svg').glob('RK1-DR-*.svg'):
        f.unlink()
    for s in out:
        (HERE / 'svg' / f'{s.name}.svg').write_text(s.svg(), encoding='utf-8')
    book(out, HERE / 'RK1-drawings.pdf', 'VisionSense RK1 roof pod, drawings')
    index = '\n'.join(['| Drawing | Sheet | Title | Scale | Parts |', '|---|---|---|---|---|'] + [f'| {s.number} | [{s.page} of {s.pages}](svg/{s.name}.svg) | {s.title} | {s.scale} | {s.parts} |' for s in out])
    if p.exists():
        p.write_text(re.sub(r'(<!-- index -->\n).*?(<!-- end -->)', lambda m: m[1] + index + '\n' + m[2], re.sub(r'(<!-- state -->)\w*', lambda m: m[1] + META['state'], p.read_text(encoding='utf-8')), flags=re.S), encoding='utf-8')
    print(f'{len(out)} sheets, {(HERE / "RK1-drawings.pdf").stat().st_size / 1e6:.2f} MB, {bad} findings')
    return bad


if __name__ == '__main__':
    sys.exit(1 if main(sys.argv[1:]) else 0)
