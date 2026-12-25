"""Write the footprints used on the board into rk-cam4.pretty. Runs inside KiCad's Python.

usage: export_footprints.py <board.kicad_pcb> <folder .pretty>
"""
import os
import shutil
import sys

import pcbnew

pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
src, dst = sys.argv[1:3]
b = pcbnew.LoadBoard(src)
if os.path.isdir(dst):
    shutil.rmtree(dst)
os.makedirs(dst)
io = pcbnew.PCB_IO_KICAD_SEXPR()
done = set()
# prefer an instance on the top side at 0 degrees, it needs no turning back
for f in sorted(b.GetFootprints(), key=lambda f: (f.IsFlipped(), f.GetOrientationDegrees() != 0, f.GetReference())):
    name = str(f.GetFPID().GetLibItemName())
    if name in done:
        continue
    done.add(name)
    c = pcbnew.FOOTPRINT(f)
    if c.IsFlipped():
        c.Flip(c.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    c.SetOrientationDegrees(0)
    c.SetPosition(pcbnew.VECTOR2I(0, 0))
    for p in c.Pads():
        p.SetNetCode(0)
    c.SetReference('REF**')
    c.SetValue(name)
    c.SetPath(pcbnew.KIID_PATH(''))
    c.SetSheetname('')
    c.SetSheetfile('')
    c.SetDNP(False)
    c.SetExcludedFromBOM(False)
    c.SetExcludedFromPosFiles(False)
    io.FootprintSave(dst, c)
print(f'library: {len(done)} footprints')
