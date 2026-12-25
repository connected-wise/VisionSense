"""Rebuild RK-CAM4 rev A from the untouched upstream project, check it and write the fabrication files.

    /opt/avkit/venv/bin/python scripts/build.py [--to check|out] [--fresh] [-n N]

Steps: copy upstream, upgrade it to the KiCad 10 format, apply edit_sch.py, strip_art.py, edit_pcb.py,
compare the high speed copper with upstream (verify_copper.py), ERC, DRC with schematic parity, outputs,
order notes (order_notes.py).
Paths come from environment variables: RKCAM4_UPSTREAM (folder with gmsl-deserializer), KIGEN_SCRATCH.
"""
import argparse
import csv
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import time
import zipfile

from ecn import ADDED, BOARD, FINISH, NAME, REMOVED, REMOVED_REFS, REV, TITLE, UP

sys.path.insert(0, os.path.join(os.path.dirname(BOARD), 'tools'))
from kigen.build import SCR, inner, k10, show, summarize             # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
UPSTREAM = os.environ.get('RKCAM4_UPSTREAM', '/home/user/antmicro/gmsl-deserializer')
WORK = f'{SCR}/{NAME}/build'
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu', 'F.Mask', 'B.Mask', 'F.Paste', 'B.Paste', 'F.SilkS', 'B.SilkS', 'Edge.Cuts']


def host(script, *args):
    r = subprocess.run([sys.executable, '-B', f'{HERE}/{script}', *args], capture_output=True, text=True)
    out = '\n'.join(x for x in r.stdout.strip().splitlines())
    if out:
        print('  ' + out.replace('\n', '\n  '))
    if r.returncode:
        raise SystemExit(f'{script} failed\n{r.stderr[-3000:]}')


def box(script, *args):
    r = k10('python3', '-B', inner(f'{HERE}/{script}'), *[inner(a) for a in args], check=False)
    out = '\n'.join(x for x in r.stdout.strip().splitlines() if 'memory leak' not in x)
    if out:
        print('  ' + out.replace('\n', '\n  '))
    if r.returncode:
        raise SystemExit(f'{script} failed\n' + '\n'.join(x for x in r.stderr.splitlines() if 'memory leak' not in x)[-3000:])


def upgraded(fresh):
    """Upstream files in KiCad 10 format; made once, upstream is only read."""
    d = f'{WORK}/upstream'
    if fresh or not os.path.exists(f'{d}/done'):
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        for f in glob.glob(f'{UPSTREAM}/*.kicad_*'):
            shutil.copy(f, d)
        for n in (UP, 'connectors', 'deserializer', 'power'):
            k10('kicad-cli', 'sch', 'upgrade', inner(f'{d}/{n}.kicad_sch'))
        k10('kicad-cli', 'pcb', 'upgrade', inner(f'{d}/{UP}.kicad_pcb'))
        # the upgrade drops the bus alias CSI, without it the netlist loses the link between J6 and U7
        host('project.py', f'{d}/{UP}.kicad_pro', d)
        os.replace(f'{d}/{NAME}.kicad_pro', f'{d}/{UP}.kicad_pro')
        k10('kicad-cli', 'sch', 'export', 'netlist', '--format', 'kicadsexpr', '-o', inner(f'{d}/{UP}.net'), inner(f'{d}/{UP}.kicad_sch'))
        host('netlist_json.py', f'{d}/{UP}.net', f'{d}/netlist.json')
        open(f'{d}/done', 'w').close()
        print('  upstream copied and upgraded to the KiCad 10 format')
    return d


def key(r):
    m = re.match(r'([A-Z]+)(\d+)', r)
    return (m.group(1), int(m.group(2))) if m else (r, 0)


def bom(parts, path):
    rows = {}
    for ref, p in parts.items():
        f = p['fields']
        if p['no_bom'] or ref.startswith('TP'):
            continue
        rows.setdefault((p['value'], p['footprint'].split(':')[-1], f.get('MPN', '').strip(), f.get('Manufacturer', '').strip(), p['dnp']), []).append(ref)
    with open(path, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['Item', 'Qty', 'References', 'Value', 'MPN', 'Manufacturer', 'Footprint', 'Description', 'Fitted'])
        for i, ((v, fp, mpn, mfr, dnp), refs) in enumerate(sorted(rows.items(), key=lambda kv: min(key(r) for r in kv[1])), 1):
            refs = sorted(refs, key=key)
            w.writerow([i, len(refs), ' '.join(refs), v, mpn, mfr, fp, parts[refs[0]]['fields'].get('Description', ''), 'no' if dnp else 'yes'])
    return len(rows)


def check_placement(path, parts):
    """The placement file must hold exactly the parts that the BOM lists as fitted."""
    with open(path, newline='') as fh:
        placed = [r['Ref'] for r in csv.DictReader(fh)]
    want = {r for r, p in parts.items() if not (p['dnp'] or p['no_bom'] or r.startswith('TP'))}
    res = dict(ok=set(placed) == want and len(placed) == len(want), placed=len(placed), fitted_in_bom=len(want), not_fitted=sorted((r for r, p in parts.items() if p['dnp']), key=key))
    print(f"  placement file: {len(placed)} parts, fitted parts in the BOM: {len(want)}, {'equal' if res['ok'] else 'DIFFERENT ' + str(sorted(set(placed) ^ want))}")
    return res


def outputs(d, tmp, parts):
    pcb = f'{d}/{NAME}.kicad_pcb'
    fab, g = f'{d}/fab', f'{tmp}/gerber'
    for x in (fab, g):
        shutil.rmtree(x, ignore_errors=True)
        os.makedirs(x)
    k10('kicad-cli', 'pcb', 'export', 'gerbers', '--layers', ','.join(LAYERS), '-o', inner(g) + '/', inner(pcb))
    k10('kicad-cli', 'pcb', 'export', 'drill', '--format', 'excellon', '--excellon-separate-th', '--generate-map', '--map-format', 'gerberx2', '-o', inner(g) + '/', inner(pcb))
    with zipfile.ZipFile(f'{fab}/{NAME}-gerbers.zip', 'w', zipfile.ZIP_DEFLATED) as z:
        for f in sorted(os.listdir(g)):
            z.write(f'{g}/{f}', f)
    k10('kicad-cli', 'pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'both', '--exclude-dnp', '-o', inner(f'{fab}/{NAME}-placement.csv'), inner(pcb))
    placement = check_placement(f'{fab}/{NAME}-placement.csv', parts)
    n = bom(parts, f'{fab}/{NAME}-bom.csv')
    k10('kicad-cli', 'sch', 'export', 'pdf', '-o', inner(f'{d}/{NAME}-schematic.pdf'), inner(f'{d}/{NAME}.kicad_sch'))
    render(pcb, f'{tmp}/out')
    from PIL import Image
    for s in ('top', 'bottom'):
        Image.open(f'{tmp}/out-{s}.png').convert('RGB').save(f'{d}/{NAME}-{s}.jpg', quality=88)
    host('order_notes.py')
    print(f'  outputs written, BOM has {n} lines')
    return placement


def render(pcb, stem, w=1800):
    for side in ('top', 'bottom'):
        k10('kicad-cli', 'pcb', 'render', '--side', side, '-w', str(w), '--height', str(int(w * .84)), '--quality', 'basic', '--background', 'opaque', '-o', inner(f'{stem}-{side}.png'), inner(pcb))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--to', default='out', choices=['sch', 'check', 'out'])
    ap.add_argument('--fresh', action='store_true', help='upgrade the upstream files again')
    ap.add_argument('-n', type=int, default=4, help='examples shown per violation type')
    a = ap.parse_args()
    t0 = time.time()
    os.makedirs(WORK, exist_ok=True)
    up = upgraded(a.fresh)
    d = BOARD if a.to == 'out' else f'{WORK}/try'
    os.makedirs(d, exist_ok=True)
    shutil.rmtree(f'{d}/{NAME}.pretty', ignore_errors=True)
    host('project.py', f'{up}/{UP}.kicad_pro', d)
    host('edit_sch.py', up, d)
    net = f'{WORK}/{NAME}.net'
    k10('kicad-cli', 'sch', 'export', 'netlist', '--format', 'kicadsexpr', '-o', inner(net), inner(f'{d}/{NAME}.kicad_sch'))
    host('netlist_json.py', net, f'{WORK}/netlist.json')
    host('check_classes.py', f'{UPSTREAM}/{UP}.kicad_pro', f'{d}/{NAME}.kicad_pro')
    host('check_netlist.py', f'{up}/netlist.json', f'{WORK}/netlist.json', f'{WORK}/netcheck.json')
    host('check_i2c_level.py', f'{WORK}/netlist.json', f'{WORK}/i2c.json')
    nl = json.load(open(f'{WORK}/netlist.json'))
    pcb = f'{d}/{NAME}.kicad_pcb'
    if a.to != 'sch':
        host('strip_art.py', f'{up}/{UP}.kicad_pcb', f'{WORK}/base.kicad_pcb')
        shutil.copy(f'{d}/{NAME}.kicad_pro', f'{WORK}/base.kicad_pro')
        host('models.py', f'{d}/{NAME}.3dshapes')
        box('edit_pcb.py', f'{WORK}/base.kicad_pcb', f'{WORK}/netlist.json', pcb)
        box('export_footprints.py', pcb, f'{d}/{NAME}.pretty')
        host('project.py', f'{up}/{UP}.kicad_pro', d)
        box('verify_copper.py', f'{up}/{UP}.kicad_pcb', pcb, f'{WORK}/copper.json')
    k10('kicad-cli', 'sch', 'erc', '--format', 'json', '--severity-all', '-o', inner(f'{WORK}/erc.json'), inner(f'{d}/{NAME}.kicad_sch'))
    ge = summarize(json.load(open(f'{WORK}/erc.json')))
    show('ERC', ge, a.n)
    if a.to == 'sch':
        return
    k10('kicad-cli', 'pcb', 'drc', '--format', 'json', '--severity-all', '--schematic-parity', '-o', inner(f'{WORK}/drc.json'), inner(pcb))
    js = json.load(open(f'{WORK}/drc.json'))
    gd = summarize(js)
    show('DRC', gd, a.n)
    cu = json.load(open(f'{WORK}/copper.json'))
    count = lambda g: {f'{k[0]}:{k[1]}': len(v) for k, v in sorted(g.items())}
    rep = dict(board=NAME, title=TITLE, rev=REV, layers=4, stackup=f'4 layers, 1.6 mm, 35 um copper, as upstream, finish {FINISH}', size_mm=cu['size_mm'], parts=len(nl['parts']),
               parts_removed=len(REMOVED_REFS), parts_added=len(ADDED), removed=REMOVED, erc_overrides={}, drc_overrides={},
               nets=len({n for n in nl['nets'].values() if not n.startswith('unconnected-')}), erc=count(ge), unrouted=len(js['unconnected_items']), schematic_parity=len(js['schematic_parity']),
               segments=cu['segments'], vias=cu['vias'], drc=count(gd), netlist_against_upstream=json.load(open(f'{WORK}/netcheck.json')), high_speed_copper=cu['high_speed'], i2c_low_level=json.load(open(f'{WORK}/i2c.json')), pcb_file_mb=round(os.path.getsize(pcb) / 1e6, 2))
    rep['ok'] = not any(k[0] == 'error' for g in (ge, gd) for k in g) and rep['unrouted'] == 0 and rep['schematic_parity'] == 0 and cu['ok'] and rep['i2c_low_level']['ok']
    if a.to == 'out':
        shutil.copy(f'{UPSTREAM}/LICENSE', f'{d}/LICENSE')
        rep['placement'] = outputs(d, WORK, nl['parts'])
        rep['ok'] = rep['ok'] and rep['placement']['ok']
    json.dump(rep, open(f'{d if a.to == "out" else WORK}/build-report.json', 'w'), indent=1)
    if a.to != 'out':
        render(pcb, f'{WORK}/try')
    for f in glob.glob(f'{d}/*.kicad_prl') + glob.glob(f'{d}/fp-info-cache'):
        os.remove(f)
    print(f'  {"PASS" if rep["ok"] else "NOT CLEAN"}, {rep["pcb_file_mb"]} MB board file, {time.time() - t0:.0f} s')


main()
