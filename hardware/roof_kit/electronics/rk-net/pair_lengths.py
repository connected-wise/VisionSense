"""Track length of the differential pairs, read from the finished board file.

    python pair_lengths.py [-v]       (standard library only)

Length of a net = sum of its track segments, plus 2 x 1.6 mm if the net uses both outer layers. Each such net has one piece on the
bottom layer between two through vias. The pieces inside the pads are included. DESIGN.md quotes this output.
"""
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
NET = re.compile(r'\(net (\d+) "([^"]*)"\)')
GROUPS = [
    ('PCIe TX, J1 to capacitors', r'PCIE_TXC_'), ('PCIe TX, capacitors to U1', r'PCIE_TX_'), ('PCIe RX', r'PCIE_RX_'), ('PCIe clock', r'PCIE_CLK_'),
    ('Port 1, U1 to T5', r'IM_[A-D]_'), ('Port 1, T5 to U2', r'P1[A-D]_'), ('Port 2, U2 to T1', r'P2[A-D]_'), ('Port 3, U2 to T2', r'P3[A-D]_'),
    ('Port 4, U2 to T3', r'P4[A-D]_'), ('Port 5, U2 to T4', r'P5[A-D]_'), ('Cable side, T1 to T4 to J2 to J5', r'L[2-5][A-D]_'),
]


def main():
    text = open(os.path.join(HERE, 'rk-net.kicad_pcb'), encoding='utf-8').read()
    names = dict(NET.findall(text[:text.find('(footprint')]))
    length, layers = {}, {}
    for f in re.split(r'\n\t(?=\()', text):
        if not f.startswith('(segment'):
            continue
        g = lambda k: re.search(r'\(' + k + r' ([^)]*)\)', f).group(1)
        a, b = [float(v) for v in g('start').split()], [float(v) for v in g('end').split()]
        n = g('net').strip()
        n = names.get(n, n.split('"')[1] if '"' in n else n)
        length[n] = length.get(n, 0) + math.dist(a, b)
        layers.setdefault(n, set()).add(g('layer').strip('"'))
    print(f'{"group":34s} {"length mm":>15s}  largest P to N difference mm')
    ok = True
    for name, rx in GROUPS:
        p = {}
        for n in length:
            m = re.fullmatch(rx + '([PN])', n)
            if m:
                p.setdefault(n[:-1], {})[m.group(1)] = length[n] + 2 * 1.6 * (len(layers[n]) - 1)
        if not p or any(len(v) != 2 for v in p.values()):
            ok = False
            print(f'{name:34s} incomplete: {p}')
            continue
        v = [x for q in p.values() for x in q.values()]
        k, d = max(((k, abs(q['P'] - q['N'])) for k, q in p.items()), key=lambda t: t[1])
        print(f'{name:34s} {min(v):6.1f} to {max(v):5.1f}  {d:5.2f} ({k.rstrip("_")})')
        if '-v' in sys.argv:
            for k, q in sorted(p.items()):
                print(f'    {k.rstrip("_"):12s} P {q["P"]:6.2f}  N {q["N"]:6.2f}  difference {q["P"] - q["N"]:+.2f}  {sorted(layers[k + "P"])}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
