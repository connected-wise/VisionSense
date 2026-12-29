"""Build one board: schematic, ERC, netlist check, placement, routing, DRC, fabrication outputs.

    python -m kigen.build ../rk-nav/rk_nav.py [--to sch|place|route|out] [--passes N] [--reuse-route]
"""
import argparse
import csv
import glob
import importlib.util
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import zipfile

from . import libs, pairs, place, sch, stackups
from .core import uid
from .fpgeom import xform
from .sexp import kid, kids, loads

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../../../..'))
SCR = os.path.abspath(os.environ.get('KIGEN_SCRATCH') or os.path.join(tempfile.gettempdir(), 'kigen-scratch'))   # KiCad must see it as /scratch
os.makedirs(f'{SCR}/kigen', exist_ok=True)
JAVA = os.environ.get('KIGEN_JAVA', '/usr/lib/jvm/java-25-openjdk-amd64/bin/java')
FR = os.environ.get('KIGEN_FREEROUTING', '/opt/avkit/fr/freerouting.jar')
K10 = os.environ.get('KIGEN_K10', 'k10')
ENV = {k: v for k, v in os.environ.items() if k not in ('JAVA_TOOL_OPTIONS', '_JAVA_OPTIONS')}
SEEN = []


def inner(path):
    """Host path -> path inside the KiCad 10 root."""
    path = os.path.abspath(path)
    for host, box in ((REPO, '/work'), (SCR, '/scratch'), ('/home/user/antmicro', '/ref'), ('/opt/avkit/k10root', '')):
        if path.startswith(host + '/'):
            return box + path[len(host):]
    raise ValueError(path)


def visible():
    """Stop with a clear text if the KiCad 10 root does not show SCR as /scratch."""
    if not SEEN:
        with tempfile.NamedTemporaryFile(dir=f'{SCR}/kigen') as f:
            if subprocess.run([K10, 'test', '-e', f'/scratch/kigen/{os.path.basename(f.name)}'], env=ENV).returncode:
                raise SystemExit(f'KiCad does not see {SCR} as /scratch. Set KIGEN_SCRATCH to the folder that {K10} mounts there.')
        SEEN.append(1)


def k10(*args, check=True, timeout=1800):
    visible()
    r = subprocess.run([K10, *args], capture_output=True, text=True, env=ENV, timeout=timeout)
    if check and r.returncode:
        raise SystemExit(f'{" ".join(args)[:200]}\n{r.stdout[-3000:]}\n{r.stderr[-3000:]}')
    return r


def slots(n):
    """Wait for one of n machine-wide autorouter slots (each run needs about 1 core and 2 GB)."""
    import fcntl
    while True:
        for i in range(n):
            f = open(f'{SCR}/kigen/slot{i}.lock', 'w')
            try:
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return f
            except BlockingIOError:
                f.close()
        time.sleep(1)


def load_board(src):
    libs.LOCAL = os.path.join(os.path.dirname(os.path.abspath(src)), 'src')
    spec = importlib.util.spec_from_file_location('board_src', src)
    m = importlib.util.module_from_spec(spec)
    sys.path.insert(0, os.path.dirname(os.path.abspath(src)))
    spec.loader.exec_module(m)
    b = m.build()
    b.dir = os.path.dirname(os.path.abspath(src))
    return b


def project(b, d):
    r = b.rules
    base = dict(bus_width=12, wire_width=6, line_style=0, microvia_diameter=0.3, microvia_drill=0.1, pcb_color='rgba(0, 0, 0, 0.000)', schematic_color='rgba(0, 0, 0, 0.000)', diff_pair_via_gap=0.25)
    classes = [dict(base, name='Default', clearance=r['clearance'], track_width=r['track'], via_diameter=r['via'], via_drill=r['drill'], diff_pair_width=0.15, diff_pair_gap=0.15, priority=2147483647)]
    pats = []
    for i, c in enumerate(b.classes):
        classes.append(dict(base, name=c['name'], priority=i, clearance=c['clearance'] or r['clearance'], track_width=c['width'] or r['track'],
                            via_diameter=c['via'] or r['via'], via_drill=c['drill'] or r['drill'], diff_pair_width=c['dp_width'] or 0.15, diff_pair_gap=c['dp_gap'] or 0.15))
        pats += [dict(netclass=c['name'], pattern=n) for n in c['nets']]
    sev = dict(silk_over_copper='ignore', silk_overlap='ignore', silk_edge_clearance='ignore', lib_footprint_mismatch='ignore', lib_footprint_issues='ignore', footprint_symbol_mismatch='ignore',
               text_height='ignore', text_thickness='ignore', isolated_copper='warning', courtyards_overlap='error', unconnected_items='error', missing_courtyard='ignore')
    sev.update({k: v[0] for k, v in b.drc_off.items()})
    erc = dict(endpoint_off_grid='ignore', lib_symbol_mismatch='ignore', footprint_filter='ignore', footprint_link_issues='ignore')
    erc.update({k: v[0] for k, v in b.erc_off.items()})
    pro = dict(board=dict(design_settings=dict(
        rules=dict(min_clearance=r['min_clearance'], min_track_width=r['min_track'], min_via_diameter=min(r['via'], .4), min_via_annular_width=r['annular'], min_through_hole_diameter=min(r['drill'], .2),
                   min_copper_edge_clearance=r['edge'], min_hole_clearance=min(r['hole_clearance'], .25), min_hole_to_hole=r['hole_to_hole'], min_connection=0.0, min_resolved_spokes=1, max_error=0.005,
                   solder_mask_to_copper_clearance=0.0, use_height_for_length_calcs=True, min_text_height=.4, min_text_thickness=.06, min_silk_clearance=0.0, min_microvia_diameter=.2, min_microvia_drill=.1),
        rule_severities=sev, meta=dict(version=2)), layer_presets=[], viewports=[]),
        erc=dict(rule_severities=erc, meta=dict(version=0)), meta=dict(filename=f'{b.name}.kicad_pro', version=3), net_settings=dict(classes=classes, meta=dict(version=4), net_colors=None, netclass_assignments=None, netclass_patterns=pats),
        pcbnew=dict(page_layout_descr_file=''), schematic=dict(legacy_lib_dir='', legacy_lib_list=[]), sheets=[], text_variables={})
    json.dump(pro, open(os.path.join(d, f'{b.name}.kicad_pro'), 'w'), indent=2)
    if getattr(b, 'dru', None):
        open(os.path.join(d, f'{b.name}.kicad_dru'), 'w').write('(version 1)\n' + b.dru)


def netlist_check(b, d, tmp):
    nf = os.path.join(tmp, 'net.sexp')
    k10('kicad-cli', 'sch', 'export', 'netlist', '--format', 'kicadsexpr', '-o', inner(nf), inner(f'{d}/{b.name}.kicad_sch'))
    t = loads(open(nf, encoding='utf-8').read())
    got = {}
    for n in kids(kid(t, 'nets'), 'net'):
        nm = str(kid(n, 'name')[1])
        nodes = {(str(kid(x, 'ref')[1]), str(kid(x, 'pin')[1])) for x in kids(n, 'node')}
        if not nm.startswith('unconnected-'):
            got[nm] = nodes
        else:
            for ref, pin in nodes:
                b.nc_nets[(ref, pin)] = nm
    want = {}
    for p in b.parts:
        for num, net in p.nets.items():
            if net:
                want.setdefault(net, set()).add((p.ref, num))
    bad = []
    for k in sorted(set(got) | set(want)):
        if got.get(k, set()) != want.get(k, set()):
            bad.append(f'{k}: schematic only {sorted(got.get(k, set()) - want.get(k, set()))[:6]} intent only {sorted(want.get(k, set()) - got.get(k, set()))[:6]}')
    return bad, len(want)


def summarize(js, kinds=('error', 'warning')):
    out = {}
    items = js.get('violations', []) + js.get('unconnected_items', []) + js.get('schematic_parity', [])
    for s in js.get('sheets', []):
        items += s.get('violations', [])
    for v in items:
        k = (v['severity'], v['type'])
        out.setdefault(k, []).append(v)
    return out


def show(title, groups, n=4):
    if not groups:
        print(f'  {title}: clean')
        return
    print(f'  {title}: ' + ', '.join(f'{len(v)} {k[0]} {k[1]}' for k, v in sorted(groups.items())))
    for k, v in sorted(groups.items()):
        for x in v[:n]:
            print(f'    [{k[1]}] ' + ' | '.join(i['description'][:110] + f" @({i.get('pos', {}).get('x', 0) - 100:.2f},{i.get('pos', {}).get('y', 0) - 60:.2f})" for i in x['items'][:2]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src')
    ap.add_argument('--to', default='out', choices=['sch', 'place', 'route', 'out'])
    ap.add_argument('--passes', type=int, default=60)
    ap.add_argument('--reuse-route', action='store_true', help='keep the last autorouter session (only silk, zones or fields changed)')
    ap.add_argument('--timeout', type=int, default=1500, help='seconds allowed for the autorouter')
    ap.add_argument('-n', type=int, default=4, help='examples shown per violation type')
    a = ap.parse_args()
    t0 = time.time()
    b = load_board(a.src)
    b.check()       # before the old files go
    d = b.dir
    tmp = os.path.join(SCR, 'kigen', b.name)
    os.makedirs(tmp, exist_ok=True)
    rep = dict(board=b.name, title=b.title, rev=b.rev, layers=b.layers, stackup=stackups.STACKS[b.stackup]['desc'], size_mm=b.size, parts=len(b.parts), erc_overrides=b.erc_off, drc_overrides=b.drc_off)
    for f in glob.glob(f'{d}/{b.name}-[0-9][0-9]-*.kicad_sch'):
        os.remove(f)
    shutil.rmtree(f'{d}/lib', ignore_errors=True)
    files = sch.Writer(b, d).write()
    project(b, d)
    print(f'[{b.name}] {len(b.parts)} parts, {len(files)} sheets')
    b.nc_nets = {}
    bad, nn = netlist_check(b, d, tmp)
    rep['nets'] = nn
    if bad:
        print('  NETLIST MISMATCH\n   ' + '\n   '.join(bad[:30]))
        raise SystemExit(2)
    print(f'  netlist: {nn} nets match the source')
    ef = f'{tmp}/erc.json'
    k10('kicad-cli', 'sch', 'erc', '--format', 'json', '--severity-all', '-o', inner(ef), inner(f'{d}/{b.name}.kicad_sch'))
    g = summarize(json.load(open(ef)))
    rep['erc'] = {f'{k[0]}:{k[1]}': len(v) for k, v in g.items()}
    print('  ERC: ' + ('clean' if not g else ', '.join(f'{len(v)} {k[0]} {k[1]}' for k, v in g.items())))
    for k, v in g.items():
        for x in v[:a.n]:
            print(f'    [{k[1]}] ' + ' | '.join(i['description'][:130] for i in x['items'][:2]))
    if a.to == 'sch':
        k10('kicad-cli', 'sch', 'export', 'pdf', '-o', inner(f'{tmp}/{b.name}-schematic.pdf'), inner(f'{d}/{b.name}.kicad_sch'))
        print(f'  schematic PDF: {tmp}/{b.name}-schematic.pdf')
        return
    pr = pairs.route(b, early=True)
    place.place(b)
    pr += pairs.route(b, early=False)
    for r in pr:
        print('  pair ' + (f"{r['name']}: {r['length']} mm, skew {r['skew']} mm, {r['bends']} bends" if r['ok'] else f"{r['name']}: FAILED, {r['why']}"))
    rep['pairs'] = pr
    pcb = f'{d}/{b.name}.kicad_pcb'
    names = stackups.NAMES[b.layers]
    planes = [l for l in names[1:-1] if any(l in z['layers'] and z['poly'] is None for z in b.zones)]
    open(pcb, 'w').write(stackups.board_text(b, planes, getattr(b, 'mask', 'Green')))
    outline = [list(p) for p in place.outline_poly(b)]
    fn = {t: f for t, f, *_ in files}
    parts = []
    for p in b.parts:
        nets = {pd.num: p.pad_net(pd.num) or b.nc_nets.get((p.ref, pd.num)) for pd in p.fp.pads}
        nets = {k: v for k, v in nets.items() if v}
        parts.append(dict(ref=p.ref, value=p.value, fp=inner(f'{d}/lib/{b.name}.pretty/{p.fp.name}.kicad_mod'), at=p.at, rot=p.rot, side=p.side, nets=nets, dnp=p.dnp,
                          fields={'Datasheet': p.datasheet, 'Description': p.desc, 'MPN': p.mpn, 'Manufacturer': p.mfr, **{k: str(v) for k, v in p.fields.items()}}, ref_at=getattr(p, 'ref_at', None), nobom=p.ref.startswith(('H', 'FID', 'TP')) and not p.mpn,
                          path=f'/{uid(b.name, "root")}/{uid(b.name, "sheet", p.sheet)}/{uid(b.name, "sym", p.ref, 1)}', sheet=p.sheet, sheetfile=fn[p.sheet],
                          pads=[[pd.num, *xform(pd.x, pd.y, p.at, p.rot, p.side)] for pd in p.fp.pads]))
    zones = []
    for z in b.zones:
        z = dict(z, late=z['poly'] is None and any(l in ('F.Cu', 'B.Cu') for l in z['layers']))
        zones.append(z)
    J = dict(name=b.name, pcb=inner(pcb), dsn=inner(f'{tmp}/b.dsn'), ses=inner(f'{tmp}/b.ses'), stats=inner(f'{tmp}/stats.json'), outline=outline, corner=b.corner, parts=parts, zones=zones, keepouts=b.keepouts,
             tracks=b.tracks, vias=b.vias, texts=b.texts, power_polys=[z['poly'] for z in b.zones if z['poly'] and z['net'] != (b.stitch or {}).get('net')], stitch=b.stitch, rules=b.rules)
    json.dump(J, open(f'{tmp}/build.json', 'w'))
    stage = inner(os.path.join(os.path.dirname(__file__), 'pcb_stage.py'))
    print('  ' + k10('python3', stage, 'create', inner(f'{tmp}/build.json')).stdout.strip().replace('\n', '\n  '))
    if a.to == 'place':
        render(b, pcb, f'{tmp}/place')
        print(f'  placement images: {tmp}/place-top.png {tmp}/place-bottom.png  ({time.time() - t0:.0f} s)')
        return
    if not a.reuse_route or not os.path.exists(f'{tmp}/b.ses'):
        if os.path.exists(f'{tmp}/b.ses'):
            os.remove(f'{tmp}/b.ses')
        slot = slots(2)
        t1 = time.time()
        cmd = ['unshare', '-n', JAVA, '-Xmx2500m', '-Djava.awt.headless=true', '-jar', FR, '-de', f'{tmp}/b.dsn', '-do', f'{tmp}/b.ses', '-mp', str(a.passes), '-mt', '1', '--gui.enabled=false', '--api_server.enabled=false',
               '--usage_and_diagnostic_data.disable_analytics=true']
        with open(f'{tmp}/route.log', 'w') as lf:
            p = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, env=ENV, cwd=tmp)
            try:
                p.wait(a.timeout)
            except subprocess.TimeoutExpired:
                p.terminate(); p.wait(30)
        slot.close()
        lg = open(f'{tmp}/route.log').read()
        tail = [l for l in lg.splitlines() if re.search(r'unrouted|completed|score|WARN|ERROR', l) and 'nalytics' not in l][-4:]
        print(f'  autorouter {time.time() - t1:.0f} s\n   ' + '\n   '.join(x[:200] for x in tail))
        if not os.path.exists(f'{tmp}/b.ses'):
            raise SystemExit('autorouter wrote no session file; see ' + f'{tmp}/route.log')
    print('  ' + k10('python3', stage, 'finish', inner(f'{tmp}/build.json')).stdout.strip().replace('\n', '\n  '))
    st = json.load(open(f'{tmp}/stats.json'))
    rep.update(unrouted=st['unrouted'], segments=st['segments'], vias=st['vias'])
    json.dump(st['lengths'], open(f'{tmp}/lengths.json', 'w'), indent=1)
    df = f'{tmp}/drc.json'
    k10('kicad-cli', 'pcb', 'drc', '--format', 'json', '--severity-all', '--schematic-parity', '-o', inner(df), inner(pcb))
    g = summarize(json.load(open(df)))
    rep['drc'] = {f'{k[0]}:{k[1]}': len(v) for k, v in g.items()}
    show('DRC', g, a.n)
    rep['ok'] = not any(k[0] == 'error' for k in g) and not any(k.startswith('error') for k in rep['erc'])
    json.dump(rep, open(f'{d}/build-report.json', 'w'), indent=1)
    if a.to == 'out':
        outputs(b, d, pcb, tmp)
    else:
        render(b, pcb, f'{tmp}/route')
        print(f'  images: {tmp}/route-top.png {tmp}/route-bottom.png')
    print(f'  {"PASS" if rep["ok"] else "NOT CLEAN"} in {time.time() - t0:.0f} s')


def render(b, pcb, stem, w=1600):
    h = max(400, int(w * b.size[1] / b.size[0]))
    for side in ('top', 'bottom'):
        k10('kicad-cli', 'pcb', 'render', '--side', side, '-w', str(w), '--height', str(min(h, 1800)), '--zoom', str(b.zoom), '--quality', 'basic', '--background', 'opaque', '-o', inner(f'{stem}-{side}.png'), inner(pcb), check=False)


def bom(b, path):
    rows = {}
    for p in b.parts:
        if not p.ordered:
            continue
        rows.setdefault((p.value, p.fp.name, p.mpn, p.mfr, p.dnp), []).append(p)
    def key(r):
        m = re.match(r'([A-Z]+)(\d+)', r)
        return (m.group(1), int(m.group(2))) if m else (r, 0)
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['Item', 'Qty', 'References', 'Value', 'MPN', 'Manufacturer', 'Footprint', 'Description', 'Fitted'])
        for i, ((v, fp, mpn, mfr, dnp), ps) in enumerate(sorted(rows.items(), key=lambda kv: key(min((p.ref for p in kv[1]), key=key))), 1):
            w.writerow([i, len(ps), ' '.join(sorted((p.ref for p in ps), key=key)), v, mpn, mfr, fp, ps[0].desc, 'no' if dnp else 'yes'])


def outputs(b, d, pcb, tmp):
    fab = f'{d}/fab'
    shutil.rmtree(fab, ignore_errors=True)
    g = f'{tmp}/gerber'
    shutil.rmtree(g, ignore_errors=True)
    os.makedirs(g); os.makedirs(fab)
    layers = ','.join(stackups.NAMES[b.layers] + ['F.Mask', 'B.Mask', 'F.Paste', 'B.Paste', 'F.SilkS', 'B.SilkS', 'Edge.Cuts'])
    k10('kicad-cli', 'pcb', 'export', 'gerbers', '--layers', layers, '-o', inner(g) + '/', inner(pcb))
    k10('kicad-cli', 'pcb', 'export', 'drill', '--format', 'excellon', '--excellon-separate-th', '--generate-map', '--map-format', 'gerberx2', '-o', inner(g) + '/', inner(pcb))
    with zipfile.ZipFile(f'{fab}/{b.name}-gerbers.zip', 'w', zipfile.ZIP_DEFLATED) as z:
        for f in sorted(os.listdir(g)):
            z.write(f'{g}/{f}', f)
    k10('kicad-cli', 'pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'both', '-o', inner(f'{fab}/{b.name}-placement.csv'), inner(pcb))
    bom(b, f'{fab}/{b.name}-bom.csv')
    k10('kicad-cli', 'sch', 'export', 'pdf', '-o', inner(f'{d}/{b.name}-schematic.pdf'), inner(f'{d}/{b.name}.kicad_sch'))
    k10('kicad-cli', 'pcb', 'export', 'step', '--subst-models', '--force', '-o', inner(f'{tmp}/{b.name}.step'), inner(pcb), check=False)
    render(b, pcb, f'{tmp}/out')
    from PIL import Image
    for s in ('top', 'bottom'):
        if os.path.exists(f'{tmp}/out-{s}.png'):
            Image.open(f'{tmp}/out-{s}.png').convert('RGB').save(f'{d}/{b.name}-{s}.jpg', quality=88)
    for f in glob.glob(f'{d}/*.kicad_prl') + glob.glob(f'{d}/fp-info-cache'):
        os.remove(f)
    print(f'  outputs in {d}')


if __name__ == '__main__':
    main()
