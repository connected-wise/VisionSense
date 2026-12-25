"""Run every analysis script, then rebuild README.md. Usage: python run_all.py [name ...]

Heat and strength are not here: ../mechanical/pod/cooling.py and ../mechanical/pod/strength.py.
"""
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ORDER = ['coverage', 'data', 'power', 'timing', 'calibration', 'report']     # timing reads data, report reads all results
pick = sys.argv[1:] or ORDER
unknown = [p for p in pick if p not in ORDER]
if unknown:
    sys.exit(f'unknown script: {", ".join(unknown)}; choose from {", ".join(ORDER)}')
env = {**os.environ, 'PYTHONDONTWRITEBYTECODE': '1'}
failed = []
for name in ORDER:
    if name in pick:
        t = time.time()
        r = subprocess.run([sys.executable, str(HERE / f'{name}.py')], env=env, cwd=HERE)
        print(f'  {name}: {"ok" if r.returncode == 0 else "FAILED"}, {time.time() - t:.0f} s', flush=True)
        if r.returncode:
            failed.append(name)
sys.exit(f'failed: {", ".join(failed)}' if failed else 0)
