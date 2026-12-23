"""Take drawing items without function out of a .kicad_pcb file. Runs on the host.

usage: strip_art.py <in.kicad_pcb> <out.kicad_pcb>

The upstream footprints carry about 52000 lines of 3D outline artwork on User.5 and User.9.
They are neither copper, mask, silkscreen, courtyard nor fabrication data.
"""
import collections
import os
import sys

from ecn import BOARD

sys.path.insert(0, os.path.join(os.path.dirname(BOARD), 'tools'))
from kigen.sexp import dumps, kid, kids, loads                       # noqa: E402

ART = {'User.5', 'User.9'}
SHAPES = ('line', 'arc', 'circle', 'poly', 'rect', 'curve', 'text', 'text_box')
gone = collections.Counter()


def art(x, pre):
    if not isinstance(x, list) or str(x[0]) not in {f'{pre}_{s}' for s in SHAPES} | {'dimension'}:
        return False
    la = kid(x, 'layer')
    if la is None or str(la[1]) not in ART:
        return False
    gone[str(la[1])] += 1
    return True


t = loads(open(sys.argv[1], encoding='utf-8').read())
t[:] = [x for x in t if not art(x, 'gr')]
for f in kids(t, 'footprint'):
    f[:] = [x for x in f if not art(x, 'fp')]
with open(sys.argv[2], 'w', encoding='utf-8') as f:
    f.write(dumps(t).replace('\\\\', '\\') + '\n')          # the reader keeps escapes as they are
print('artwork removed:', dict(gone), f'{os.path.getsize(sys.argv[1]) / 1e6:.1f} MB -> {os.path.getsize(sys.argv[2]) / 1e6:.1f} MB')
