"""Picture for the prototype guide: the metal frame of C2 with its printed walls and dome pulled apart.

    python make_figures.py

Reads the finished files, not the CAD model: ../frame/step/C2-00_frame.step, ../print/stl/C2.zip and ../print/pieces.json. Run it again after the
scripts in ../frame and ../print have written these files again."""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PRINT = HERE.parent / 'print'
sys.dont_write_bytecode = True
sys.path.insert(0, str(PRINT))
import cadquery as cq  # noqa: E402
from show_print import placed, sheet, view  # noqa: E402
from solids import arrays  # noqa: E402

METAL, RING, WALL, DOME = (.60, .64, .70), (.70, .74, .80), (.93, .62, .36), (.96, .80, .60)
OUT, UP_RING, UP_DOME = 95, 105, 215                        # how far the pieces are pulled apart, mm


def frame_parts():
    solids = cq.importers.importStep(str(HERE.parent / 'frame' / 'step' / 'C2-00_frame.step')).solids().vals()
    if not solids:
        sys.exit('no solids in the STEP file of the frame')
    for s in solids:
        b = s.BoundingBox()
        ring = b.xlen > 300 and b.ylen > 300 and b.zmin > 50   # the only wide part above the base plate
        v, t = s.tessellate(.15, .3)
        yield np.array([(p.x, p.y, p.z + UP_RING * ring) for p in v]), np.array(t), RING if ring else METAL, ring


def main():
    parts = list(frame_parts())
    if sum(p[3] for p in parts) != 1:
        sys.exit('the lid ring was not found, look at the test in frame_parts')
    items = [p[:3] for p in parts]
    for p, m in placed(json.loads((PRINT / 'pieces.json').read_text())['C2'], PRINT / 'stl' / 'C2.zip'):
        dome = p['group'] == 'dome'
        if p['group'] not in ('walls', 'dome'):
            continue
        v, t = arrays(m)
        c = (v.min(0) + v.max(0)) / 2
        go = (0, 0, UP_DOME) if dome else (np.sign(c[0]) * OUT, np.sign(c[1]) * OUT, 0)
        items.append((v + np.array(go, float), t, DOME if dome else WALL))
    text = 'C2 pulled apart. Grey: metal frame. Orange: printed ASA. The metal lid, rails, boards and sensors are not shown'
    path = sheet([view(items, az=-35, el=24, size=1300, ratio=.8, text=text)], 1, HERE / 'c2-metal-and-print.jpg')
    print(path.name, len(parts), 'metal parts')


if __name__ == '__main__':
    main()
