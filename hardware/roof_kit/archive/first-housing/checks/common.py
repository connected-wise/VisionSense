"""Shared set up of the mechanical checks: finds the CAD modules, loads the parts, keeps results.json."""
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'cad'))
os.environ.setdefault('RK1_WORK', '/tmp/rk1_mech_work')

import build as B            # noqa: E402
import export as X           # noqa: E402
import params as P           # noqa: E402

RESULTS = HERE / 'results.json'
OUT = Path(os.environ.get('RK1_RESULTS', RESULTS))


def parts():
    return B.load(quiet=True)


def put(section, data):
    """Replace one section of results.json."""
    j = json.loads(OUT.read_text()) if OUT.exists() else {}
    j[section] = data
    OUT.write_text(json.dumps(j, indent=1, sort_keys=True) + '\n')


def get(section, default=None):
    return json.loads(OUT.read_text()).get(section, default) if OUT.exists() else default
