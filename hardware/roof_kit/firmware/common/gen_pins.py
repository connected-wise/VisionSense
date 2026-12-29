#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Write one C header per board with every microcontroller pin, expander bit, multiplexer channel, scale and address.

Sources, all read at run time:
  nets          electronics/<board>/<board>.kicad_pcb (the finished board, checked against the schematic by its own build)
  pin names     the symbols stored inside the schematic sheets of the board
  functions     electronics/<board>/DESIGN.md, section 12, and the revision letter in the table at its top
  pin functions the KiCad library MCU_ST_STM32G4.kicad_sym (which peripheral and ADC channel a pin can have)
  AF numbers    general knowledge (AF below). For RK-NAV they are compared with the document, which also marks them so.

The script stops with exit code 1 when the document and the board disagree. Differences that are only a naming matter, for
example a net name on the far side of a 22 ohm resistor, are printed as notes.

  gen_pins.py            write pins/rk_pwr_pins.h and pins/rk_nav_pins.h
  gen_pins.py --check    compare the files on disk with a new run, write nothing
  gen_pins.py --netlist rk-pwr=FILE   also compare the board with a netlist exported from the schematic
"""
import argparse
import os
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ELEC = HERE.parents[1] / 'electronics'
SYMBOLS = Path(os.environ.get('KICAD_SYMBOL_DIR', '/usr/share/kicad/symbols')) / 'MCU_ST_STM32G4.kicad_sym'

# (pin, peripheral signal) -> alternate function number. General knowledge of the STM32G474, to be checked in its datasheet.
AF = {('PA0', 'TIM2_CH1'): 1, ('PA1', 'TIM2_CH2'): 1, ('PA2', 'TIM2_CH3'): 1, ('PA3', 'TIM2_CH4'): 1, ('PA5', 'SPI1_SCK'): 5, ('PA6', 'SPI1_MISO'): 5,
      ('PA7', 'SPI1_MOSI'): 5, ('PA8', 'TIM1_CH1'): 6, ('PB13', 'TIM1_CH1N'): 6, ('PA9', 'USART1_TX'): 7, ('PA10', 'USART1_RX'): 7,
      ('PA11', 'FDCAN1_RX'): 9, ('PA12', 'FDCAN1_TX'): 9, ('PA15', 'I2C1_SCL'): 4, ('PB7', 'I2C1_SDA'): 4, ('PB2', 'TIM5_CH1'): 2,
      ('PB3', 'TIM2_CH2'): 1, ('PB10', 'TIM2_CH3'): 1, ('PB4', 'TIM3_CH1'): 2, ('PB5', 'TIM3_CH2'): 2, ('PB3', 'USART2_TX'): 7, ('PB4', 'USART2_RX'): 7,
      ('PB10', 'USART3_TX'): 7, ('PB11', 'USART3_RX'): 7}

# Modes: IN, OUT (push-pull), OD (open drain output), AF, AFOD (alternate function, open drain), AN, SYS (left as after reset).
# Per pin: start mode, start level, run mode, peripheral signal. The start mode is safe with everything around the chip unpowered.
PWR_PINS = {
    'PA0': ('AN', 0, 'AN', ''), 'PA1': ('AN', 0, 'AN', ''), 'PA2': ('AN', 0, 'AN', ''), 'PA3': ('AN', 0, 'AN', ''), 'PA4': ('AN', 0, 'AN', ''),
    'PA5': ('AN', 0, 'AN', ''), 'PA6': ('AN', 0, 'AN', ''), 'PA7': ('AN', 0, 'AN', ''), 'PB0': ('AN', 0, 'AN', ''), 'PB1': ('AN', 0, 'AN', ''),
    'PB2': ('AN', 0, 'AN', ''), 'PB3': ('IN', 0, 'AF', 'TIM2_CH2'), 'PB10': ('IN', 0, 'AF', 'TIM2_CH3'), 'PB4': ('OUT', 0, 'AF', 'TIM3_CH1'),
    'PB5': ('OUT', 0, 'AF', 'TIM3_CH2'), 'PA8': ('OUT', 0, 'AF', 'TIM1_CH1'), 'PB13': ('OUT', 0, 'AF', 'TIM1_CH1N'), 'PB6': ('OUT', 0, 'OUT', ''),
    'PB9': ('IN', 0, 'IN', ''), 'PB11': ('OUT', 0, 'OUT', ''), 'PB12': ('OUT', 0, 'OUT', ''), 'PB14': ('OUT', 0, 'OUT', ''), 'PB15': ('OUT', 0, 'OUT', ''),
    'PC13': ('IN', 0, 'IN', ''), 'PC14': ('IN', 0, 'IN', ''), 'PC15': ('IN', 0, 'IN', ''), 'PA9': ('IN', 0, 'AF', 'USART1_TX'), 'PA10': ('IN', 0, 'AF', 'USART1_RX'),
    'PA11': ('IN', 0, 'AF', 'FDCAN1_RX'), 'PA12': ('IN', 0, 'AF', 'FDCAN1_TX'), 'PA15': ('IN', 0, 'AFOD', 'I2C1_SCL'), 'PB7': ('IN', 0, 'AFOD', 'I2C1_SDA'),
    'PA13': ('SYS', 0, 'SYS', ''), 'PA14': ('SYS', 0, 'SYS', ''), 'PG10': ('SYS', 0, 'SYS', ''), 'PF0': ('SYS', 0, 'SYS', ''), 'PF1': ('SYS', 0, 'SYS', ''),
    'PB8': ('SYS', 0, 'SYS', '')}
NAV_PINS = {
    'PA0': ('IN', 0, 'AF', 'TIM2_CH1'), 'PA1': ('IN', 0, 'AF', 'TIM2_CH2'), 'PA2': ('OUT', 0, 'AF', 'TIM2_CH3'), 'PA3': ('OUT', 0, 'AF', 'TIM2_CH4'),
    'PA4': ('IN', 1, 'OUT', ''), 'PA5': ('IN', 0, 'AF', 'SPI1_SCK'), 'PA6': ('IN', 0, 'AF', 'SPI1_MISO'), 'PA7': ('IN', 0, 'AF', 'SPI1_MOSI'),
    'PB0': ('AN', 0, 'AN', ''), 'PB1': ('IN', 0, 'IN', ''), 'PB2': ('IN', 0, 'AF', 'TIM5_CH1'), 'PB10': ('IN', 0, 'AF', 'USART3_TX'),
    'PB11': ('IN', 0, 'AF', 'USART3_RX'), 'PB12': ('OUT', 1, 'OUT', ''), 'PB13': ('OUT', 1, 'OUT', ''), 'PB14': ('OUT', 1, 'OUT', ''),
    'PA9': ('OUT', 1, 'AF', 'USART1_TX'), 'PA10': ('IN', 0, 'AF', 'USART1_RX'), 'PA15': ('IN', 0, 'AFOD', 'I2C1_SCL'), 'PB7': ('IN', 0, 'AFOD', 'I2C1_SDA'),
    'PB3': ('IN', 0, 'AF', 'USART2_TX'), 'PB4': ('IN', 0, 'AF', 'USART2_RX'), 'PB5': ('OD', 1, 'OD', ''), 'PB9': ('OUT', 0, 'OUT', ''),
    'PA13': ('SYS', 0, 'SYS', ''), 'PA14': ('SYS', 0, 'SYS', ''), 'PG10': ('SYS', 0, 'SYS', ''), 'PF0': ('SYS', 0, 'SYS', ''), 'PF1': ('SYS', 0, 'SYS', ''),
    'PB8': ('SYS', 0, 'SYS', '')}
UNUSED = ('AN', 0, 'AN', '')

# Order codes with the same pins and the same memory. The last digit is the temperature range: 6 up to 85 deg C, 3 up to 125 deg C
# (electronics/rk-nav/DESIGN.md, section 3.3, from search excerpts).
MCU_TYPES = ('STM32G474CET6', 'STM32G474CET3')

BOARDS = {
    'rk-pwr': dict(id=2, mcu='U33', crystal='Y1', pins=PWR_PINS, prefix='PWR'),
    'rk-nav': dict(id=1, mcu='U6', crystal='Y1', pins=NAV_PINS, prefix='NAV'),
}
# Current monitor gain of the switches in A of monitor current per A of load. From search excerpts, as in rk-pwr/calc.py.
SWITCH_GAIN = {'TPS26600PWPR': 78.28e-6, 'TPS26631PWPR': 27.9e-6}


# ---------------------------------------------------------------------------------------------------- KiCad files
def sexp(text):
    stack = [[]]
    for t in re.findall(r'"(?:[^"\\]|\\.)*"|[()]|[^\s()]+', text):
        if t == '(':
            stack.append([])
        elif t == ')':
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(t[1:-1].replace('\\"', '"') if t[0] == '"' else t)
    return stack[0]


def kids(node, name):
    return [x for x in node if isinstance(x, list) and x and x[0] == name]


def read_board(path):
    """Return {ref: {pad: net}} and {ref: value} of a .kicad_pcb file."""
    pads, value = {}, {}
    for block in re.findall(r'^\t\(footprint .*?^\t\)$', path.read_text(), re.S | re.M):
        node = sexp(block)[0]
        prop = {p[1]: p[2] for p in kids(node, 'property')}
        ref = prop['Reference']
        value[ref] = prop.get('Value', '')
        for pad in kids(node, 'pad'):
            net = kids(pad, 'net')
            if pad[1]:
                pads.setdefault(ref, {})[pad[1]] = net[0][-1] if net else ''
    return pads, value


def read_netlist(path):
    root = sexp(path.read_text())[0]
    pads = {}
    for net in kids(kids(root, 'nets')[0], 'net'):
        name = kids(net, 'name')[0][1]
        for node in kids(net, 'node'):
            pads.setdefault(kids(node, 'ref')[0][1], {})[kids(node, 'pin')[0][1]] = name
    return pads


def pins_of(symbol):
    """All (number, name, [alternate functions]) of a library symbol, also from its units."""
    out = []
    for p in kids(symbol, 'pin'):
        out.append((kids(p, 'number')[0][1], kids(p, 'name')[0][1], [a[1] for a in kids(p, 'alternate')]))
    for unit in kids(symbol, 'symbol'):
        out += pins_of(unit)
    return out


def read_symbols(folder):
    """Return {ref: {pin number: pin name}} from the symbols stored in the schematic sheets."""
    names = {}
    for sheet in sorted(folder.glob('*-[0-9][0-9]-*.kicad_sch')):
        root = sexp(sheet.read_text())[0]
        lib = {s[1]: {n: name for n, name, _ in pins_of(s)} for s in kids(kids(root, 'lib_symbols')[0], 'symbol')}
        for s in kids(root, 'symbol'):
            ref = [p[2] for p in kids(s, 'property') if p[1] == 'Reference'][0]
            names[ref] = lib[kids(s, 'lib_id')[0][1]]
    return names


def read_functions():
    """Return {pin name: set of peripheral signals} of the 48 pin STM32G474 in the KiCad library."""
    if not SYMBOLS.exists():
        sys.exit(f'{SYMBOLS} not found. Set KICAD_SYMBOL_DIR to the folder of the KiCad 10 symbol library.')
    text = SYMBOLS.read_text()
    start = text.find('(symbol "STM32G474C_B-C-E_Tx"')
    if start >= 0:
        depth = 0
        for m in re.finditer(r'"(?:[^"\\]|\\.)*"|[()]', text[start:]):
            depth += {'(': 1, ')': -1}.get(m.group(), 0)
            if depth == 0:
                return {(num, pin.split('-')[0]): set(alt) for num, pin, alt in pins_of(sexp(text[start:start + m.end()])[0])}
    sys.exit('No 48 pin STM32G474 in the KiCad library.')


# ---------------------------------------------------------------------------------------------------- design document
def section(text, number):
    m = re.search(rf'^#+ {re.escape(number)} .*?$(.*?)(?=^#+ \d)', text, re.S | re.M)
    if not m:
        raise SystemExit(f'section {number} not found')
    return m.group(1)


def table(text, index=0):
    """Rows of the index-th Markdown table as lists of cells, without header and rule."""
    blocks = re.findall(r'(?:^\|.*\|\s*$\n?)+', text, re.M)
    rows = [[c.strip() for c in line.strip().strip('|').split('|')] for line in blocks[index].strip().splitlines()]
    return rows[0], rows[2:]


def split(cell):
    return [x.strip().strip('`') for x in cell.split(',')]


def plain(text):
    return text.replace('`', '').replace('µ', 'u').replace('°', ' deg ').replace('  ', ' ').strip()


class Check:
    def __init__(self, board):
        self.board, self.errors, self.notes, self.count = board, [], [], 0

    def same(self, what, doc, real):
        self.count += 1
        if doc != real:
            self.errors.append(f'{self.board}: {what}: document says {doc}, board says {real}')

    def true(self, what, ok, detail=''):
        self.count += 1
        if not ok:
            self.errors.append(f'{self.board}: {what} {detail}'.rstrip())

    def note(self, text):
        self.notes.append(f'{self.board}: {text}')


def ohms(value):
    m = re.match(r'([\d.]+)([mkM]?)\b', value)
    return float(m.group(1)) * {'': 1, 'm': 1e-3, 'k': 1e3, 'M': 1e6}[m.group(2)]


class Net:
    """Small questions about the circuit around a net."""
    def __init__(self, pads, value):
        self.pads, self.value = pads, value

    def resistors(self, net):
        """[(ref, ohm, net at the other end)] of the resistors on a net."""
        out = []
        for ref, p in self.pads.items():
            if re.match(r'R\d', ref) and net in p.values() and len(p) == 2 and len(set(p.values())) == 2:
                out.append((ref, ohms(self.value[ref]), next(n for n in p.values() if n != net)))
        return sorted(out)

    def series(self, a, b, limit=100):
        return next((r for r in self.resistors(a) if r[2] == b and r[1] <= limit), None)

    def divider(self, net, source):
        """Ratio source / net of a divider from source over one or two resistors to net, with one resistor to GND."""
        down = next(r for r in self.resistors(net) if r[2] == 'GND')[1]
        for _, r1, n1 in self.resistors(net):
            if n1 == source:
                return 1 + r1 / down
            for _, r2, n2 in self.resistors(n1) if n1 != 'GND' else []:
                if n2 == source:
                    return 1 + (r1 + r2) / down
        raise SystemExit(f'no divider from {source} to {net}')


# ---------------------------------------------------------------------------------------------------- one board
def mcu_pins(cfg, pads, names, functions, rows, chk, net):
    """rows: [(pin, doc net, peripheral text, function text, doc AF or None)]"""
    ref = cfg['mcu']
    number = {}
    for num, name in names[ref].items():
        port = name.split('-')[0]
        if re.match(r'P[A-G]\d+$', port):
            number[port] = num
            chk.true(f'pin {num} is {port} in the KiCad library', (num, port) in functions)
    seen, out = set(), []
    for pin, doc, periph, func, doc_af in rows:
        chk.true(f'{pin} of the document exists', pin in number)
        if pin not in number:
            continue
        seen.add(pin)
        real = pads[ref][number[pin]]
        name = real
        if doc != real:
            link = net.series(real, doc)
            if link:
                chk.note(f'{pin}: the document names {doc}, the net at the pin is {real}. {link[0]} ({link[1]:g} ohm) joins them')
                name = doc
            elif doc and real.startswith(doc + '_'):
                chk.note(f'{pin}: the document names the group {doc}, the net at the pin is {real}')
            else:
                chk.same(f'net of {pin}', doc, real)
        chk.count += 1
        start, level, run, signal = cfg['pins'].get(pin, UNUSED)
        af, alt = '', functions[(number[pin], pin)]
        if signal:
            chk.true(f'{pin} can be {signal}', signal in alt, '(KiCad library)')
            chk.true(f'the document lists {signal.split("_")[0]} for {pin}', signal.split('_')[0] in f'{doc} {periph} {func}', f'({doc}, {periph}, {func})')
            af = AF[(pin, signal)]
            if doc_af is not None:
                chk.same(f'alternate function of {pin}', doc_af, str(af))
        adc = sorted(a for a in alt if re.match(r'ADC\d_IN\d+$', a)) if run == 'AN' else []
        if run == 'AN' and signal == '':
            chk.true(f'{pin} has an ADC channel', bool(adc))
        out.append(dict(pin=pin, num=int(number[pin]), net=real, name=name, periph=periph, func=func, start=start, level=level, run=run, signal=signal, af=af, adc=adc))
    for pin, num in number.items():
        if pin not in seen:
            free = pads[ref][num]
            chk.true(f'{pin} (pin {num}) is on net {free} but not in the pin table', free == '' or free.startswith('unconnected-'))
            out.append(dict(pin=pin, num=int(num), net='', name='', periph='', func='not connected', start='AN', level=0, run='AN', signal='', af='', adc=[]))
    return sorted(out, key=lambda p: p['num'])


def macro(name):
    return re.sub(r'\W', '_', name).upper()


class Header:
    def __init__(self, board, cfg):
        self.x, self.lines = cfg['prefix'], []
        self.guard = f'RK_{self.x}_PINS_H'
        self += ['/* SPDX-License-Identifier: Apache-2.0 */', f'/* Written by common/gen_pins.py from {board}.kicad_pcb and its DESIGN.md. Do not edit. */',
                 f'#ifndef {self.guard}', f'#define {self.guard}', '']

    def __iadd__(self, lines):
        self.lines += [lines] if isinstance(lines, str) else lines
        return self

    def d(self, name, value, comment=''):
        self.lines.append(f'#define {name:<32} {value}' + (f' /* {comment} */' if comment else ''))

    def text(self):
        return '\n'.join(self.lines + ['', f'#endif /* {self.guard} */', ''])


def pin_part(h, pins, crystal_hz, cfg):
    h.d('RK_BOARD_ID', f'{cfg["id"]}u', 'board number in the protocol')
    h.d('RK_HSE_HZ', f'{crystal_hz}u', 'crystal')
    h += ['', '/* Pins. RK_x_PORT and RK_x_PIN are for registers. RK_x_AF numbers are from memory: check them in the datasheet. */']
    for p in pins:
        if not p['net']:
            continue
        n = macro(p['name'])
        far = f', net {p["net"]} at the pin' if p['net'] != p['name'] else ''
        h += f'/* {p["pin"]}, package pin {p["num"]}{far}. {plain(p["periph"])}. {plain(p["func"])} */'
        h.d(f'RK_{n}_PORT', f'GPIO{p["pin"][1]}')
        h.d(f'RK_{n}_PIN', f'{p["pin"][2:]}u')
        if p['signal']:
            h.d(f'RK_{n}_AF', f'{p["af"]}u', p['signal'])
        for a in p['adc']:
            unit, ch = re.match(r'(ADC\d)_IN(\d+)', a).groups()
            h.d(f'RK_{n}_{unit}_CH', f'{ch}u')
    h += ['', '/* X(name, port letter, bit, package pin, start mode, start level, run mode, alternate function).',
          '   Modes: IN, OUT, OD, AF, AFOD, AN, SYS (left as after reset). Unused pins are analogue. */',
          f'#define RK_{h.x}_PIN_TABLE(X) \\']
    body = []
    for p in pins:
        body.append(f'    X({macro(p["name"]) if p["net"] else "NC_" + p["pin"]}, {p["pin"][1]}, {p["pin"][2:]}, {p["num"]}, {p["start"]}, {p["level"]}, {p["run"]}, {p["af"] or 0})')
    h += [b + ' \\' for b in body[:-1]] + body[-1:]
    h.d(f'RK_{h.x}_PIN_COUNT', f'{len(pins)}u')


def rk_pwr(cfg, pads, value, names, functions, doc, chk):
    net = Net(pads, value)
    _, rows = table(section(doc, '12.1'))
    flat = []
    for pins, nets, periph, func in rows:
        pins, nets = split(pins), split(nets)
        per = split(periph)
        per = [per[0].split('_')[0] + '_' + s if s.startswith('CH') else s for s in per]      # "TIM2_CH2, CH3"
        nets = nets * len(pins) if len(nets) == 1 else nets
        if pins == ['PB12', 'PB14', 'PB15'] and nets == ['MUX_S0', 'S1', 'S2']:
            nets = ['MUX_S0', 'MUX_S1', 'MUX_S2']
        if len(nets) != len(pins):
            chk.true(f'{len(pins)} pins and {len(nets)} nets in one row', False, f'({pins}, {nets})')
            continue
        for i, (p, n) in enumerate(zip(pins, nets)):
            flat.append((p, n, per[i] if len(per) == len(pins) else periph, func, None))
    pins = mcu_pins(cfg, pads, names, functions, flat, chk, net)
    hz = int(float(re.match(r'([\d.]+) ?MHz', value['Y1']).group(1)) * 1e6)
    chk.same('crystal', re.search(r'\| XTAL \| HSE \| (\d+) MHz', doc).group(1), str(hz // 10**6))
    h = Header('rk-pwr', cfg)
    pin_part(h, pins, hz, cfg)

    # expanders
    _, rows = table(section(doc, '12.2'))
    bits = {'U28': {}, 'U29': {}, 'U30': {}}
    for bit, u28, u29, u30 in rows:
        group = split(bit)
        m = re.match(r'P0\.(\d) to P0\.(\d)$', bit)
        if m:
            group = [f'P0.{i}' for i in range(int(m[1]), int(m[2]) + 1)]
        for ref, cell in (('U28', u28), ('U29', u29)):
            if not cell:
                continue
            m = re.match(r'(\w+?)(\d) to \1(\d)$', cell)
            nets = [f'{m[1]}{i}' for i in range(int(m[2]), int(m[3]) + 1)] if m else split(cell.split(', low')[0])
            text = cell.split(', ', 1)[1] if ', low' in cell else ('active low' if nets[0].startswith(('FLT', 'VST')) else '')
            chk.same(f'{ref} {bit}: number of nets', len(group), len(nets))
            for b, n in zip(group, nets):
                bits[ref][b] = (n, text)
        for pn, rest in re.findall(r'P(\d) (.*?)(?=, P\d |$)', u30):
            n, _, text = rest.partition(', ')
            bits['U30'][f'P{pn}'] = (n, text or 'input')
    if bits['U30'].get('P5', ('', ''))[1] == 'input':
        bits['U30']['P5'] = (bits['U30']['P5'][0], 'input')
    for ref in ('U28', 'U29', 'U30'):
        for num, name in names[ref].items():
            m = re.match(r'P(\d)_(\d)$', name) if ref != 'U30' else re.match(r'P(\d)$', name)
            if not m:
                continue
            key = '.'.join(['P' + m[1]] + list(m.groups()[1:]))
            real = pads[ref].get(num, '')
            want = bits[ref].get(key, ('', ''))[0]
            if real.startswith('unconnected-') or real == '':
                chk.same(f'{ref} {key}', want, '')
            else:
                chk.same(f'{ref} {key}', want, real)
    strap = {'GND': 0, '+3V3': 1}
    addr = {r: 0x20 + strap[pads[r]['21']] for r in ('U28', 'U29')}                        # PCAL6416A: ADDR low 0x20, high 0x21
    by = {v: k for k, v in names['U30'].items()}
    addr['U30'] = 0x20 + sum(strap[pads['U30'][by[f'A{i}']]] << i for i in range(3))       # TCA9534: 0x20 + A2 A1 A0
    head = table(section(doc, '12.2'))[0]
    for ref, cell in zip(('U28', 'U29', 'U30'), head[1:]):
        chk.same(f'I2C address of {ref}', re.search(rf'{ref}, (0x\w+)', cell)[1], f'0x{addr[ref]:02x}')
    parts = {'U28': ('OUTEXP', 'PCAL6416A, enables'), 'U29': ('INEXP', 'PCAL6416A, fault flags'), 'U30': ('SYSEXP', 'TCA9534, system signals')}
    h += ['', '/* I2C1, 400 kHz, 7 bit addresses. Bit n of the 16 bit parts: 0 to 7 is P0.0 to P0.7, 8 to 15 is P1.0 to P1.7. */']
    for ref, (n, what) in parts.items():
        h.d(f'RK_{n}_ADDR', f'0x{addr[ref]:02x}u', f'{ref}, {what}')
    for ref, (n, what) in parts.items():
        h += f'/* {ref}, {what} */'
        for key, (netname, text) in sorted(bits[ref].items()):
            num = re.findall(r'\d', key)
            pos = int(num[0]) * 8 + int(num[1]) if len(num) == 2 else int(num[0])
            h.d(f'RK_{n}_{macro(netname)}', f'(1u << {pos})', f'{key}' + (f', {plain(text)}' if text else ''))
    off = [b for b in bits['U28'].values() if b[0] in ('CAR_OFF', 'LED_RUN', 'LED_ERR')]
    chk.same('expander outputs that are off when high', 3, len(off))
    h.d('RK_OUTEXP_ALL_OFF', '(RK_OUTEXP_CAR_OFF | RK_OUTEXP_LED_RUN | RK_OUTEXP_LED_ERR)', 'every output off, carrier off, LEDs off')
    ups = [n for b, (n, _) in bits['U29'].items() if n not in ('CAR_PG', 'PG_12V')]
    h.d('RK_INEXP_PULLUPS', '0x1fffu', 'inputs that need the internal pull-up: P0.0 to P1.4')
    chk.same('fault lines without a pull-up resistor', 13, sum(not net.resistors(n) for n in ups))
    dirs = {n: ('output' in t) for n, t in bits['U30'].values()}
    h.d('RK_SYSEXP_OUTPUTS', '(' + ' | '.join(f'RK_SYSEXP_{macro(n)}' for n, o in dirs.items() if o) + ')', 'STOP_DROP stays an input unless JP3 is open')

    # multiplexers
    _, rows = table(section(doc, '12.3'))
    label = {}
    h += ['', '/* Current monitors behind the TMUX1208 multiplexers. Scale in microvolt per milliampere, from the fitted resistors. */']
    entries = []
    for ch, a, sa, b, sb in rows:
        for ref, text, scale in (('U31', a, sa), ('U32', b, sb)):
            short = {'Lidar': 'LID', 'Radar': 'RAD', 'Camera': 'CAM', 'Fan': 'FAN', 'Carrier': 'CAR', 'Phase A': 'A', 'Phase B': 'B', 'Battery': 'BAT'}
            m = re.match(r'(\w+) (\d)$', text)
            want = 'IMON_' + (short[m[1]] + m[2] if m else short[text])
            num = next(k for k, v in names[ref].items() if v == f'S{int(ch) + 1}')
            chk.same(f'{ref} channel {ch}', want, pads[ref][num])
            real = monitor_scale(net, want)
            chk.true(f'scale of {want}', abs(real / float(scale.split()[0]) - 1) < 0.01, f'document {scale}, resistors give {real:.4f} V/A')
            entries.append((ref, int(ch), want, real))
            label[want] = text
    for ref in ('U31', 'U32'):
        by = {v: k for k, v in names[ref].items()}
        for i in range(3):
            chk.same(f'{ref} address line A{i}', f'MUX_S{i}', pads[ref][by[f'A{i}']])
        chk.same(f'{ref} output', {'U31': 'MUX_A', 'U32': 'MUX_B'}[ref], pads[ref][by['D']])
    h += ['/* X(name, multiplexer 0 = MUX_A 1 = MUX_B, channel, microvolt per milliampere) */', '#define RK_PWR_MUX_TABLE(X) \\']
    for i, (ref, ch, n, s) in enumerate(sorted(entries)):
        h += f'    X({n}, {int(ref == "U32")}, {ch}, {s * 1000:.1f}f)' + (' \\' if i < len(entries) - 1 else '')

    # dividers
    h += ['', '/* Dividers: voltage at the source = voltage at the pin x ratio. */']
    funcs = {p['pin']: p['func'] for p in pins}
    for n, src, pin in (('V_BAT', 'VBAT_RAW', 'PA2'), ('V_PROT', 'VPROT', 'PA3'), ('V_23', '+23V5', 'PA4'), ('V_12', '+12V', 'PA5')):
        r = net.divider(n, src)
        chk.true(f'divider of {n}', abs(r / float(re.search(r'x ([\d.]+)', funcs[pin])[1]) - 1) < 0.002, f'document {funcs[pin]}, resistors give {r:.3f}')
        h.d(f'RK_{n}_RATIO', f'{r:.4f}f', src)
    r = net.divider('STOP_STATE', 'ESTOP_RET')
    chk.true('stop loop levels', abs(3.8 / r - 0.68) < 0.02 and abs(2.7 / r - 0.48) < 0.02, f'ratio {r:.3f}')
    h.d('RK_STOP_STATE_RATIO', f'{r:.4f}f', 'ESTOP_RET, J11 pin 6')
    r = net.divider('IGN_ADC', 'IGN_J')
    chk.true('ignition divider', abs(1 / r - float(re.search(r'([\d.]+) V per volt direct', funcs['PB2'])[1])) < 0.001, f'ratio {r:.3f}')
    h.d('RK_IGN_ADC_RATIO', f'{r:.4f}f', 'IGN_SENSE at J11 pin 8, wired directly')
    ntc = [value[r] for r, p in pads.items() if r.startswith('TH')]
    chk.true('thermistors', ntc == ['10k B3435'] * 3 and 'B 3435' in funcs['PA6'], str(ntc))
    h.d('RK_NTC_R25', '10000.0f', 'ohm at 25 deg C, TH1 to TH3')
    h.d('RK_NTC_B', '3435.0f')
    h.d('RK_NTC_PULLUP', f'{net.resistors("T_A")[0][1]:.1f}f', 'ohm to +3V3S')
    return h, pins


def monitor_scale(net, name):
    """V per A of a current monitor net, from the parts on it."""
    source = next(r for r, p in net.pads.items() if name in p.values() and re.match(r'U\d', r) and not net.value[r].startswith('TMUX'))
    if net.value[source] in SWITCH_GAIN:
        return SWITCH_GAIN[net.value[source]] * next(r for r in net.resistors(name) if r[2] == 'GND')[1]
    gain = float(re.search(r'\((\d+) V/V\)', net.value[source])[1])
    shunt = {'U2': 'R201', 'U5': 'R204', 'U6': 'R205', 'U15': 'R206'}[source]
    return gain * ohms(net.value[shunt])


def rk_nav(cfg, pads, value, names, functions, doc, chk):
    net = Net(pads, value)
    _, rows = table(section(doc, '12.1'))
    flat = []
    for num, port, nets, periph, af, start in rows:
        num, port, nets, af = split(num), split(port), split(nets), split(af)
        for i, p in enumerate(port):
            real = {k: v.split('-')[0] for k, v in names[cfg['mcu']].items()}
            chk.same(f'package pin of {p}', num[i], next((k for k, v in real.items() if v == p), None))
            flat.append((p, nets[i], periph, start, None if af == ['-'] else af[0]))
    pins = mcu_pins(cfg, pads, names, functions, flat, chk, net)
    m = re.search(r'Pins ([\d, ]+) and (\d+) are free', section(doc, '12.1'))
    chk.same('free pins', sorted(int(x) for x in split(m[1]) + [m[2]]), sorted(p['num'] for p in pins if not p['net']))
    hz = int(float(re.match(r'([\d.]+) ?MHz', value['Y1']).group(1)) * 1e6)
    chk.same('crystal', re.search(r'HSE_IN, HSE_OUT \| (\d+) MHz', doc).group(1), str(hz // 10**6))
    h = Header('rk-nav', cfg)
    pin_part(h, pins, hz, cfg)
    h += ['', '/* I2C1, 400 kHz, 7 bit address. SPI1 carries the IIM-42652, at most 24 MHz (from a search excerpt), start with 10 MHz. */']
    by = {v: k for k, v in names['U8'].items()}
    addr = 0x48 + {'GND': 0, '+3V3D': 1, 'I2C_SDA': 2, 'I2C_SCL': 3}[pads['U8'][by['ADD0']]]
    chk.same('address of the TMP102', re.search(r'TMP102, I2C address (0x\w+)', doc)[1], f'0x{addr:02x}')
    h.d('RK_TMP102_ADDR', f'0x{addr:02x}u', 'U8, board temperature')
    r = net.divider('VIN_SENSE', 'VIN_FLT')
    chk.true('input divider', abs(r - float(re.search(r'VIN_FLT is divided by (\d+\.\d+)', doc)[1])) < 0.005, f'resistors give {r:.4f}')
    h += ['', '/* Divider: voltage at the source = voltage at the pin x ratio. VIN_FLT is the input after fuse and diode. */']
    h.d('RK_VIN_SENSE_RATIO', f'{r:.4f}f', 'VIN_FLT')
    return h, pins


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--netlist', action='append', default=[], metavar='BOARD=FILE')
    ap.add_argument('--electronics', type=Path, default=ELEC, help='folder with rk-pwr and rk-nav')
    ap.add_argument('--out', type=Path, default=HERE / 'pins')
    args = ap.parse_args()
    netlists = dict(x.split('=', 1) for x in args.netlist)
    functions, bad = read_functions(), False
    for board, cfg in BOARDS.items():
        folder, chk = args.electronics / board, Check(board)
        pads, value = read_board(folder / f'{board}.kicad_pcb')
        names, doc = read_symbols(folder), (folder / 'DESIGN.md').read_text()
        mcu = value[cfg['mcu']]
        chk.true('type of the microcontroller', mcu in MCU_TYPES, f'{mcu} on the board, known are {", ".join(MCU_TYPES)}')
        bom = (folder / 'fab' / f'{board}-bom.csv').read_text()
        chk.true('order code of the microcontroller in the BOM', re.search(rf'{cfg["mcu"]},{mcu},{mcu},', bom) is not None, f'{mcu} on the board')
        if board in netlists:
            other = read_netlist(Path(netlists[board]))
            clean = lambda n: '' if n.startswith('unconnected-') else n
            for ref in [cfg['mcu']] + (['U28', 'U29', 'U30', 'U31', 'U32'] if board == 'rk-pwr' else ['U8']):
                for num, n in other[ref].items():
                    chk.same(f'{ref} pin {num}, schematic netlist', clean(n), clean(pads[ref].get(num, '')))
        header, pins = {'rk-pwr': rk_pwr, 'rk-nav': rk_nav}[board](cfg, pads, value, names, functions, doc, chk)
        rev = re.search(r'^\| Revision \| ([A-Z]),', doc, re.M)
        chk.true('revision letter in the DESIGN.md', rev is not None, 'no row "| Revision | X, date"')
        header.d('RK_HW_REV', f"'{rev.group(1)}'" if rev else '0', 'revision of the board, INFO.hw_rev')
        header.d('RK_FLASH_BYTES', '(512u * 1024u)', f'{mcu}: E means 512 KB')
        path = args.out / f'{board.replace("-", "_")}_pins.h'
        for n in chk.notes:
            print('note ', n)
        for e in chk.errors:
            print('ERROR', e)
        print(f'{board}: {len(pins)} port pins, {chk.count} comparisons, {len(chk.notes)} notes, {len(chk.errors)} errors')
        if chk.errors:
            bad = True
            continue
        text = header.text()
        if args.check:
            if not path.exists() or path.read_text() != text:
                print(f'ERROR {path.name} is not up to date')
                bad = True
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
            print('wrote', path.name)
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
