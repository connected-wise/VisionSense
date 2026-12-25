"""Look up library parts.   python -m kigen.find sym REGEX | fp REGEX | pins LIB:SYMBOL | pads LIB:FOOTPRINT"""
import sys

from . import fpgeom, libs

k, v = sys.argv[1], sys.argv[2]
if k in ('sym', 'fp'):
    print('\n'.join(libs.search(v, k, 200)) or 'nothing found')
elif k == 'pins':
    s = libs.find_symbol(v)
    print({str(p[1]): str(p[2])[:160] for p in libs.kids(s, 'property')})
    for p in sorted(libs.symbol_pins(s), key=lambda p: (p[0], len(p[1]), p[1])):
        print(f'unit {p[0]}  {p[1]:>4}  {p[2]:<28} {p[3]}')
elif k == 'pads':
    f = fpgeom.load(libs.find_footprint(v))
    print(f.path, 'courtyard box', f.box, 'pads', len(f.pads))
    for p in f.pads[:200]:
        print(f'{p.num:>5} {p.type:<12} {p.shape:<10} at ({p.x:.3f}, {p.y:.3f}) rot {p.rot:g} size {p.w:g} x {p.h:g}' + (f' drill {p.drill:g}' if p.drill else ''))
