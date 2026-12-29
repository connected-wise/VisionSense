"""Board description model. One Python source per board builds one Board object."""
import os
import re
import uuid

from . import fpgeom, libs, passives

NS = uuid.UUID('7b1a6c1e-5d0c-4a52-9d3a-52b1e2f0a001')


def uid(*parts):
    """Deterministic UUID so rebuilt files only differ where the design differs."""
    return str(uuid.uuid5(NS, '/'.join(str(p) for p in parts)))


def norm(name):
    return re.sub(r'~\{([^}]*)\}', r'\1', name).replace('~', '').strip()


class DesignError(Exception):
    pass


class Part:
    def __init__(self, board, ref, lib_id, value, fp, pins, nc, sheet, block, at, rot, side, near, mpn, mfr,
                 desc, dnp, fields, datasheet, silk, clear):
        self.board, self.ref, self.lib_id = board, ref, lib_id
        self.sym = libs.find_symbol(lib_id)
        self.pins = libs.symbol_pins(self.sym)
        self.units = libs.unit_count(self.sym)
        props = {str(p[1]): str(p[2]) for p in libs.kids(self.sym, 'property')}
        self.value = value or props.get('Value', '')
        fp = fp or props.get('Footprint', '')
        if not fp:
            raise DesignError(f'{ref}: no footprint given')
        if ':' not in fp:
            fp = 'ant:' + fp
        self.fp_id = fp
        self.fp_path = libs.find_footprint(fp)
        self.fp = fpgeom.load(self.fp_path)
        self.mpn = mpn or props.get('MPN', '')
        self.grade = ''     # row of passives.csv, set by passives.fill
        self.mfr = mfr or props.get('Manufacturer', '')
        self.desc = desc or props.get('Description', '')
        self.datasheet = datasheet or props.get('Datasheet', '')
        self.sheet, self.block = sheet, block
        self.at, self.rot, self.side, self.near = at, rot, side, near
        self.fixed = at is not None
        self.dnp, self.fields, self.silk, self.clear = dnp, dict(fields or {}), silk, clear
        self.nets = {}      # pin number -> net name, or None for no-connect
        self._assign(pins or {}, nc or ())

    def _match(self, key):
        key = str(key)
        nums = [p[1] for p in self.pins]
        if key.startswith('#'):
            return [n for n in nums if n == key[1:]]
        by_name = [p[1] for p in self.pins if norm(p[2]) == norm(key.lstrip('@'))]
        if key.startswith('@'):
            return by_name
        return [key] if key in nums else by_name

    def _assign(self, pins, nc):
        where = f'{self.ref} ({self.lib_id})'
        for key, net in pins.items():
            for k in key if isinstance(key, tuple) else (key,):
                hit = self._match(k)
                if not hit:
                    raise DesignError(f'{where}: no pin "{k}". Pins: ' + self.pin_list())
                for n in hit:
                    if n in self.nets and self.nets[n] != net:
                        raise DesignError(f'{where}: pin {n} assigned to both {self.nets[n]} and {net}')
                    self.nets[n] = net
        for k in nc:
            hit = self._match(k)
            if not hit:
                raise DesignError(f'{where}: no pin "{k}" for nc. Pins: ' + self.pin_list())
            for n in hit:
                if self.nets.get(n):
                    raise DesignError(f'{where}: pin {n} is both nc and {self.nets[n]}')
                self.nets[n] = None
        miss = []
        for _, num, name, et, *_r in self.pins:
            if num not in self.nets:
                if et == 'no_connect':
                    self.nets[num] = None
                else:
                    miss.append(f'{num}:{name}({et})')
        if miss:
            raise DesignError(f'{where}: unassigned pins: ' + ' '.join(sorted(set(miss))))
        pads = {p.num for p in self.fp.pads if p.num and p.type != 'np_thru_hole'}
        syms = {p[1] for p in self.pins}
        extra = pads - syms
        lost = {n for n in syms - pads if self.nets.get(n)}
        if lost:
            raise DesignError(f'{where}: symbol pins {sorted(lost)} have no pad in {self.fp_id}; pads: {sorted(pads)[:80]}')
        self.extra_pads = sorted(extra)
        if extra and not self.board.allow_extra(self.ref):
            raise DesignError(f'{where}: footprint {self.fp_id} has pads {sorted(extra)} that the symbol lacks; '
                              'use a matching footprint, or pass pads={pad: net} through fields["pads"]')

    def pin_list(self):
        return ' '.join(f'{n}:{nm}' for _, n, nm, *_r in sorted(self.pins, key=lambda p: (len(p[1]), p[1])))

    def pad_net(self, pad):
        if pad in self.nets:
            return self.nets[pad]
        return self.board.extra.get(self.ref, {}).get(pad)

    @property
    def ordered(self):
        """False for features of the bare board: holes, fiducials, test points, net ties, solder jumpers."""
        return bool(self.mpn) or not (self.ref.startswith(('H', 'FID', 'TP')) or self.fp.name.startswith(('NetTie', 'SolderJumper')))


class Board:
    """x runs right and y runs down from the top-left corner of the outline, in mm."""

    def __init__(self, name, title, size, rev='A', layers=4, stackup='4L', desc='', notes=(), outline=None,
                 corner=2.0, date='2026-12-23', company='VisionSense RK1', grid=0.25, margin=0.5):
        self.name, self.title, self.rev, self.layers, self.stackup = name, title, rev, layers, stackup
        self.size, self.outline, self.corner = size, outline, corner
        self.desc, self.notes, self.date, self.company = desc, list(notes), date, company
        self.grid, self.margin = grid, margin
        self.parts, self.by_ref, self.sheets, self.extra = [], {}, [], {}
        self.rails, self.classes, self.zones, self.keepouts = {}, [], [], []
        self.tracks, self.vias, self.texts, self.diffs, self.lines = [], [], [], [], []
        self.erc_off, self.drc_off = {}, {}
        self._n, self._sheet, self._block = {}, None, None
        self.place_keepouts, self.stitch = [], None
        self.zoom = 1.0         # of the pictures
        self.dir = None
        self.rules = dict(clearance=0.15, track=0.15, via=0.5, drill=0.25, edge=0.3, hole_clearance=0.25,
                          hole_to_hole=0.25, annular=0.1, min_track=0.1, min_clearance=0.1)
        self.rail('GND')

    # --- structure -----------------------------------------------------
    def sheet(self, title, notes=''):
        self._sheet = title
        self._block = None
        self.sheets.append((title, notes))

    def block(self, title):
        self._block = title

    def rail(self, *names, **_kw):
        for n in names:
            self.rails[n] = True

    def allow_extra(self, ref):
        return ref in self.extra

    # --- parts -----------------------------------------------------------
    def _next(self, prefix):
        n = self._n.get(prefix, 0) + 1
        while f'{prefix}{n}' in self.by_ref:
            n += 1
        self._n[prefix] = n
        return f'{prefix}{n}'

    def part(self, ref, lib_id, value=None, fp=None, pins=None, nc=(), at=None, rot=0, side='top', near=None,
             mpn='', mfr='', desc='', dnp=False, fields=None, datasheet='', silk=None, pads=None, clear=0.0, grade=''):
        """ref may be a bare prefix ('U') for automatic numbering.
        at=(x, y) fixes the position; near=('U1', '5') or near='U1' or near=(x, y) lets the placer
        put the part as close as it can. pads={pad: net} names pads the symbol does not have.
        Without mpn the order code comes from passives.csv; grade picks a row when one value text has two ratings."""
        if not self._sheet:
            raise DesignError('call sheet() before part()')
        if ref[-1].isalpha():
            ref = self._next(ref)
        if ref in self.by_ref:
            raise DesignError(f'duplicate reference {ref}')
        if pads is not None:
            self.extra[ref] = dict(pads)
        p = Part(self, ref, lib_id, value, fp, pins, nc, self._sheet, self._block or self._sheet, at, rot, side,
                 near, mpn, mfr, desc, dnp, fields, datasheet, silk, clear)
        if not p.mpn:
            passives.fill(p, grade)
        elif grade:
            raise DesignError(f'{ref}: give mpn or grade, not both')
        self.parts.append(p)
        self.by_ref[ref] = p
        return p

    SIZES = {'0201': '0603', '0402': '1005', '0603': '1608', '0805': '2012', '1206': '3216', '1210': '3225',
             '1812': '4532', '2010': '5025', '2512': '6332', '2816': '7142', '0612': '1632'}

    def _two(self, prefix, sym, lib, size, value, a, b, kw):
        fp = kw.pop('fp', None) or f'{lib}:{prefix if prefix != "FB" else "L"}_{size}_{self.SIZES[size]}Metric'
        return self.part(kw.pop('ref', prefix), sym, value, fp, {'1': a, '2': b}, **kw)

    def R(self, value, a, b, size='0402', **kw):
        return self._two('R', 'Device:R', 'Resistor_SMD', size, value, a, b, kw)

    def C(self, value, a, b='GND', size='0402', **kw):
        return self._two('C', 'Device:C', 'Capacitor_SMD', size, value, a, b, kw)

    def L(self, value, a, b, size='0805', **kw):
        return self._two('L', 'Device:L', 'Inductor_SMD', size, value, a, b, kw)

    def FB(self, value, a, b, size='0603', **kw):
        return self._two('FB', 'Device:FerriteBead', 'Inductor_SMD', size, value, a, b, kw)

    def TP(self, net, **kw):
        return self.part('TP', 'Connector:TestPoint', net, kw.pop('fp', 'TestPoint:TestPoint_Pad_D1.0mm'),
                         {'1': net}, **kw)

    def hole(self, x, y, net='GND', fp='MountingHole:MountingHole_3.2mm_M3_Pad_Via', ref='H'):
        if net:
            return self.part(ref, 'Mechanical:MountingHole_Pad', os.path.basename(fp.split(':')[1])[13:22], fp,
                             {'1': net}, at=(x, y), silk=False, clear=0.3)
        return self.part(ref, 'Mechanical:MountingHole', 'M3', 'MountingHole:MountingHole_3.2mm_M3', {}, at=(x, y),
                         silk=False, clear=0.3)

    def fiducials(self, pts, side='top'):
        for x, y in pts:
            self.part('FID', 'Mechanical:Fiducial', 'Fiducial', 'Fiducial:Fiducial_1mm_Mask2mm', {}, at=(x, y),
                      side=side, silk=False)

    # --- layout ------------------------------------------------------------
    def netclass(self, name, nets, width=None, clearance=None, via=None, drill=None, dp_width=None, dp_gap=None):
        self.classes.append(dict(name=name, nets=list(nets), width=width, clearance=clearance, via=via, drill=drill,
                                 dp_width=dp_width, dp_gap=dp_gap))

    def zone(self, net, layers, poly=None, priority=0, clearance=0.2, solid=False, min_width=0.2, thermal_gap=0.25,
             thermal_width=0.3):
        """Copper pour. poly=None covers the whole board. Listed layers: 'F.Cu', 'In1.Cu', ..., 'B.Cu'."""
        self.zones.append(dict(net=net, layers=[layers] if isinstance(layers, str) else list(layers), poly=poly,
                               priority=priority, clearance=clearance, solid=solid, min_width=min_width,
                               thermal_gap=thermal_gap, thermal_width=thermal_width))

    def keepout(self, poly, layers, tracks=True, vias=True, pour=True, parts=False):
        self.keepouts.append(dict(poly=poly, layers=[layers] if isinstance(layers, str) else list(layers),
                                  tracks=tracks, vias=vias, pour=pour))
        if parts:
            self.no_parts(poly)

    def no_parts(self, poly, side='both'):
        """Area (bounding box of poly) the automatic placer must leave empty."""
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        self.place_keepouts.append((min(xs), min(ys), max(xs), max(ys), side))

    def track(self, net, pts, width, layer='F.Cu'):
        self.tracks.append(dict(net=net, pts=[list(p) for p in pts], width=width, layer=layer))

    def via(self, net, x, y, d=0.5, drill=0.25):
        self.vias.append(dict(net=net, x=x, y=y, d=d, drill=drill))

    def via_grid(self, net, x0, y0, x1, y1, pitch=1.0, d=0.5, drill=0.25):
        nx, ny = max(1, round((x1 - x0) / pitch)), max(1, round((y1 - y0) / pitch))
        for i in range(nx + 1):
            for j in range(ny + 1):
                self.via(net, x0 + (x1 - x0) * i / nx, y0 + (y1 - y0) * j / ny, d, drill)

    def diff(self, name, p, n, start, end, width, gap, layer='F.Cu', via_layers=None):
        """Coupled pair routed by kigen before the autorouter. start/end = (ref, pad_p, pad_n)."""
        self.diffs.append(dict(name=name, p=p, n=n, start=start, end=end, width=width, gap=gap, layer=layer))

    def text(self, s, x, y, size=1.0, layer='F.SilkS', rot=0, bold=False, justify='center'):
        self.texts.append(dict(s=s, x=x, y=y, size=size, layer=layer, rot=rot, bold=bold, justify=justify))

    def stitching(self, net='GND', pitch=5.0, d=0.5, drill=0.25, clearance=0.0):
        self.stitch = dict(net=net, pitch=pitch, d=d, drill=drill, clearance=clearance)

    def ignore(self, kind, rule, reason, severity='ignore'):
        """Lower the severity of an ERC ('erc') or DRC ('drc') rule. The reason goes into the build report."""
        (self.erc_off if kind == 'erc' else self.drc_off)[rule] = (severity, reason)

    # --- checks -------------------------------------------------------------
    def netmap(self):
        nets = {}
        for p in self.parts:
            for num, net in p.nets.items():
                if net:
                    nets.setdefault(net, set()).add((p.ref, num))
            for pad, net in self.extra.get(p.ref, {}).items():
                if net and pad not in p.nets:
                    nets.setdefault(net, set()).add((p.ref, pad))
        return nets

    def check(self):
        errs = []
        for net, pins in sorted(self.netmap().items()):
            if len(pins) < 2:
                errs.append(f'net {net} has a single pin {sorted(pins)}')
        for p in self.parts:
            for k in self.extra.get(p.ref, {}):
                if k not in p.extra_pads:
                    errs.append(f'{p.ref}: pads= names "{k}", which is not an extra pad; extra pads: {p.extra_pads}')
        bare = {}
        for p in self.parts:
            if p.ordered and not p.dnp and not p.mpn:
                bare.setdefault(passives.key(p, p.grade), []).append(p.ref)
        for (kind, value, size, grade), refs in bare.items():
            errs.append(f'no order code: {kind} "{value}" {size}' + (f' grade {grade}' if grade else '') + ' (' + ' '.join(refs) + '); give mpn= or add a line to passives.csv')
        if errs:
            raise DesignError('\n'.join(errs))
