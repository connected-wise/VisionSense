#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Adds up the line and branch coverage of all test programs: coverage.py FOLDER ROOT. FOLDER holds the .gcda files, ROOT is the firmware."""
import collections
import json
import subprocess
import sys
from pathlib import Path

folder, root = Path(sys.argv[1]), Path(sys.argv[2]).resolve()
lines, branches = collections.defaultdict(dict), collections.defaultdict(dict)
for data in sorted(folder.glob('*.gcda')):
    out = subprocess.run(['gcov', '--json-format', '--branch-probabilities', '--stdout', data.name], cwd=folder, check=True, capture_output=True, text=True).stdout
    for text in out.splitlines():
        report = json.loads(text)
        for f in report['files']:
            path = (Path(report['current_working_directory']) / f['file']).resolve()
            if root not in path.parents or path.parent.name not in ('src', 'boot') or path.suffix != '.c':
                continue
            name = str(path.relative_to(root))
            for line in f['lines']:
                n = line['line_number']
                lines[name][n] = lines[name].get(n, 0) + line['count']
                for i, b in enumerate(line['branches']):
                    if not b.get('throw'):
                        branches[name][n, i] = branches[name].get((n, i), 0) + b['count']
if not lines:
    sys.exit('no coverage data')
print(f'{"file":22} {"lines":>6} {"run":>7} {"branches":>9} {"taken":>7}   lines never run')
total = [0, 0, 0, 0]
for name in sorted(lines):
    v = [len(lines[name]), sum(c > 0 for c in lines[name].values()), len(branches[name]), sum(c > 0 for c in branches[name].values())]
    total = [a + b for a, b in zip(total, v)]
    never = [str(n) for n in sorted(lines[name]) if lines[name][n] == 0]
    print(f'{name:22} {v[0]:6} {100 * v[1] / v[0]:6.1f}% {v[2]:9} {100 * v[3] / max(v[2], 1):6.1f}%   {" ".join(never)}')
print(f'{"all":22} {total[0]:6} {100 * total[1] / total[0]:6.1f}% {total[2]:9} {100 * total[3] / total[2]:6.1f}%')
