#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""coverage.py FOLDER FILES: puts the gcov results of all test programs together and prints the lines and branches that were reached.
With -v it also lists the lines that no test has reached."""
import gzip
import json
import subprocess
import sys
from pathlib import Path

args = [a for a in sys.argv[1:] if a != '-v']
folder, wanted = Path(args[0]).resolve(), [Path(a).as_posix() for a in args[1:]]
lines, branches = {f: {} for f in wanted}, {f: {} for f in wanted}
for data in sorted(folder.glob('*/*.gcda')):
    out = subprocess.run(['gcov', '--json-format', '--stdout', '--branch-probabilities', data.name], cwd=data.parent, capture_output=True, check=True).stdout
    for text in out.splitlines():
        for item in json.loads(gzip.decompress(text) if text[:2] == b'\x1f\x8b' else text)['files']:
            name = next((f for f in wanted if item['file'].endswith(f)), None)
            for line in item['lines'] if name else ():
                n = line['line_number']
                lines[name][n] = lines[name].get(n, 0) + line['count']
                new = [b['count'] for b in line['branches']]
                old = branches[name].get(n, [0] * len(new))
                branches[name][n] = [a + b for a, b in zip(old, new)] if len(old) == len(new) else max(old, new, key=len)
total = [0] * 4
for name in wanted:
    row = [sum(1 for c in lines[name].values() if c), len(lines[name]), sum(1 for b in branches[name].values() for c in b if c), sum(map(len, branches[name].values()))]
    total = [a + b for a, b in zip(total, row)]
    print(f'{name:24} lines {row[0]:4}/{row[1]:4} {100 * row[0] / max(1, row[1]):5.1f} %   branches {row[2]:4}/{row[3]:4} {100 * row[2] / max(1, row[3]):5.1f} %')
    if '-v' in sys.argv:
        print('    not reached:', ' '.join(str(n) for n, c in sorted(lines[name].items()) if not c))
print(f'{"all":24} lines {total[0]:4}/{total[1]:4} {100 * total[0] / max(1, total[1]):5.1f} %   branches {total[2]:4}/{total[3]:4} {100 * total[2] / max(1, total[3]):5.1f} %')
