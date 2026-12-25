#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Turn protocol.yaml into c/rk_proto.h, python/rk_proto.py, tests/rk_proto_test.h and PROTOCOL.md.

  gen_protocol.py          write the files
  gen_protocol.py --check  compare the files on disk with a new run, write nothing, exit code 1 if they differ
"""
import json
import re
import struct
import sys
import zlib
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
SIZE = {'u8': 1, 'i8': 1, 'u16': 2, 'i16': 2, 'u32': 4, 'i32': 4, 'u64': 8, 'i64': 8, 'f32': 4, 'f64': 8}
CTYPE = {'u8': 'uint8_t', 'i8': 'int8_t', 'u16': 'uint16_t', 'i16': 'int16_t', 'u32': 'uint32_t', 'i32': 'int32_t', 'u64': 'uint64_t', 'i64': 'int64_t', 'f32': 'float', 'f64': 'double'}
PYFMT = {'u8': 'B', 'i8': 'b', 'u16': 'H', 'i16': 'h', 'u32': 'I', 'i32': 'i', 'u64': 'Q', 'i64': 'q', 'f32': 'f', 'f64': 'd'}
FD_SIZES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64]
CAN_DATA = 62          # bytes of the frame body in one CAN FD frame, after 2 bytes of segment header


class Loader(yaml.SafeLoader):
    """YAML without on, off, yes and no as booleans, because OFF and ON are names here."""


Loader.yaml_implicit_resolvers = {k: [r for r in v if r[0] != 'tag:yaml.org,2002:bool' or k in 'tTfF'] for k, v in yaml.SafeLoader.yaml_implicit_resolvers.items()}


def fail(text):
    sys.exit(f'protocol.yaml: {text}')


# ---------------------------------------------------------------------------------------------------- model
class Field:
    def __init__(self, raw, where):
        self.kind, self.sub, self.n = 'scalar', [], 1
        if isinstance(raw, dict) and 'repeat' in raw:
            self.kind, self.name, self.n, self.unit, self.text = 'repeat', raw['repeat'], raw['count'], '', raw.get('text', '')
            self.sub = [Field(f, where) for f in raw['fields']]
            if not isinstance(self.n, int) or any(f.kind != 'scalar' for f in self.sub):
                fail(f'{where}: only a fixed count of plain fields can repeat')
            self.size = self.n * sum(f.size for f in self.sub)
            return
        if isinstance(raw, dict):
            self.kind, self.name, self.n, self.unit, self.text, self.type, self.size = 'tail', raw['bytes'], raw['max'], '', raw.get('text', ''), 'u8', 0
            return
        if len(raw) != 4:
            fail(f'{where}: field {raw} needs name, type, unit and text')
        self.name, typ, self.unit, self.text = raw
        m = re.match(r'(\w+)(?:\[(\d+)\])?$', typ)
        if not m or m[1] not in SIZE:
            fail(f'{where}: type {typ}')
        self.type = m[1]
        if m[2]:
            self.kind, self.n = 'array', int(m[2])
        self.size = SIZE[self.type] * self.n


class Message:
    def __init__(self, raw, spec):
        self.id, self.name, self.dir = raw['id'], raw['name'], raw['dir']
        self.c = self.name.lower()
        self.boards = raw.get('boards', ['NAV', 'PWR'])
        self.ack, self.can, self.on = bool(raw.get('ack')), raw.get('can', 'never'), raw.get('on', '')
        self.rate, self.load, self.text = raw.get('rate', {}), raw.get('load', {}), raw.get('text', '')
        self.fields = [Field(f, self.name) for f in raw['fields']]
        self.fixed = sum(f.size for f in self.fields)
        self.tail = self.fields[-1] if self.fields[-1].kind == 'tail' else None
        self.max = self.fixed + (self.tail.n if self.tail else 0)
        if any(f.kind == 'tail' for f in self.fields[:-1]):
            fail(f'{self.name}: a tail must be the last field')
        if self.max > spec['frame']['payload_max']:
            fail(f'{self.name}: {self.max} bytes are too many')
        if self.dir not in ('up', 'down', 'both') or self.can not in ('always', 'service', 'never') or not 1 <= self.id <= 255:
            fail(f'{self.name}: dir, can or id')


def load():
    spec = yaml.load((HERE / 'protocol.yaml').read_text(), Loader)
    msgs = [Message(m, spec) for m in spec['messages']]
    ids = [m.id for m in msgs] + [r[0] for r in spec['reserved_ids']]
    if len(set(ids)) != len(ids) or len({m.name for m in msgs}) != len(msgs):
        fail('an ID or a name is used twice')
    for m in msgs:
        for f in m.fields + [s for g in m.fields for s in g.sub]:
            ref = re.match(r'(enum|bits) (\w+)', f.text)
            if ref and ref[2] not in spec['enums' if ref[1] == 'enum' else 'bits']:
                fail(f'{m.name}.{f.name}: unknown {ref[1]} {ref[2]}')
    params = {}
    for board, rows in spec['parameters'].items():
        out = []
        for r in rows:
            if isinstance(r, dict):
                out += [[r['first'] + i, f'{r["name"]}_{n}', r['type'], r['default'], r['min'], r['max'], r['unit'], r['text']] for i, n in enumerate(r['each'])]
            else:
                out.append(r)
        for r in out:
            if not r[4] <= r[3] <= r[5]:
                fail(f'parameter {r[1]}: default outside of its limits')
        params[board] = out
    flat = [p for rows in params.values() for p in rows]
    if len({p[0] for p in flat}) != len(flat) or len({p[1] for p in flat}) != len(flat):
        fail('a parameter ID or name is used twice')
    layout = [[m.id, m.name, [[f.kind, f.name, f.n, [[s.name, s.type] for s in f.sub] or f.type] for f in m.fields]] for m in msgs]
    canonical = json.dumps([spec['version'], layout, {k: v['values'] for k, v in {**spec['enums'], **spec['bits']}.items()}, params], separators=(',', ':'))
    return spec, msgs, params, zlib.crc32(canonical.encode())


# ---------------------------------------------------------------------------------------------------- load of the links
def uart_bytes(spec, payload):
    raw = spec['frame']['header'] + payload + spec['frame']['crc']
    return raw + raw // 254 + 1 + 1


def can_time(spec, payload):
    """Seconds on the CAN FD bus for one message, with the largest possible number of stuff bits."""
    body, t = spec['frame']['header'] + payload + spec['frame']['crc'], 0.0
    slow, fast = 1 / spec['links']['can']['nominal'], 1 / spec['links']['can']['data']
    while body > 0:
        part = min(body, CAN_DATA)
        body -= part
        data = next(s for s in FD_SIZES if s >= part + 2)
        arb = 1 + 11 + 2 + 18 + 1 + 1 + 1 + 1                       # start, ID, SRR and IDE, ID extension, RRS, FDF, res, BRS
        crc = 21 if data > 16 else 17
        dyn = 1 + 4 + 8 * data                                      # ESI, DLC, data
        fixed = 4 + crc + (6 if crc == 21 else 5)                   # stuff count, CRC, fixed stuff bits
        t += (arb + (arb - 1) // 4 + 1 + 1 + 1 + 7 + 3) * slow      # with CRC delimiter, ACK, ACK delimiter, end of frame, pause
        t += (dyn + dyn // 4 + fixed) * fast
    return t


def loads(spec, msgs):
    """Rows (board, link, direction, regular load, load with the event streams), as fractions of the link."""
    rows = []
    for board, link, direction in (('PWR', 'uart', 'up'), ('PWR', 'uart', 'down'), ('NAV', 'uart', 'up'), ('NAV', 'uart', 'down'), ('PWR', 'can', 'up')):
        cost = (lambda n: uart_bytes(spec, n) * spec['links']['uart']['bits_per_byte'] / spec['links']['uart']['baud']) if link == 'uart' else (lambda n: can_time(spec, n))
        mine = [m for m in msgs if board in m.boards and m.dir == direction]
        regular = sum(m.rate[link] * cost(m.max) for m in mine if link in m.rate)
        extra = sum(m.load[link][0] * cost(m.load[link][1]) for m in mine if link in m.load)
        rows.append((board, link, direction, regular, regular + extra))
    return rows


# ---------------------------------------------------------------------------------------------------- C
def c_struct_fields(fields, pad):
    out = []
    for f in fields:
        note = ', '.join(x for x in (f.unit, f.text) if x)
        note = f' /* {note} */' if note else ''
        if f.kind == 'repeat':
            out += [f'{pad}struct {{'] + c_struct_fields(f.sub, pad + '    ') + [f'{pad}}} {f.name}[{f.n}];{note}']
        elif f.kind == 'tail':
            out += [f'{pad}uint16_t {f.name}_len;', f'{pad}uint8_t {f.name}[{f.n}];{note}']
        else:
            out.append(f'{pad}{CTYPE[f.type]} {f.name}{f"[{f.n}]" if f.kind == "array" else ""};{note}')
    return out


def c_codec(fields, put, base='m->'):
    """Lines that move p over the fields. put: struct to bytes, else bytes to struct."""
    out = []

    def one(f, expr, pad):
        s = SIZE[f.type]
        out.append(f'{pad}rkp_put_{f.type}(p, {expr});' if put else f'{pad}{expr} = rkp_get_{f.type}(p);')
        out.append(f'{pad}p += {s};')
    for f in fields:
        if f.kind == 'scalar':
            one(f, base + f.name, '    ')
        elif f.kind == 'array' and f.type == 'u8':
            out.append(f'    memcpy(p, {base}{f.name}, {f.n});' if put else f'    memcpy({base}{f.name}, p, {f.n});')
            out.append(f'    p += {f.n};')
        elif f.kind == 'array':
            out.append(f'    for (size_t i = 0; i < {f.n}; i++) {{')
            one(f, f'{base}{f.name}[i]', '        ')
            out.append('    }')
        elif f.kind == 'repeat':
            out.append(f'    for (size_t i = 0; i < {f.n}; i++) {{')
            for s in f.sub:
                one(s, f'{base}{f.name}[i].{s.name}', '        ')
            out.append('    }')
    return out


C_HELPERS = '''
static inline void rkp_put_u8(uint8_t *p, uint8_t v) { p[0] = v; }
static inline void rkp_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)(v >> 8);
}
static inline void rkp_put_u32(uint8_t *p, uint32_t v)
{
    for (unsigned i = 0; i < 4u; i++)
        p[i] = (uint8_t)((v >> (8u * i)) & 0xffu);
}
static inline void rkp_put_u64(uint8_t *p, uint64_t v)
{
    for (unsigned i = 0; i < 8u; i++)
        p[i] = (uint8_t)((v >> (8u * i)) & 0xffu);
}
static inline uint8_t rkp_get_u8(const uint8_t *p) { return p[0]; }
static inline uint16_t rkp_get_u16(const uint8_t *p) { return (uint16_t)((unsigned)p[0] | ((unsigned)p[1] << 8)); }
static inline uint32_t rkp_get_u32(const uint8_t *p)
{
    uint32_t v = 0;
    for (unsigned i = 0; i < 4u; i++)
        v |= (uint32_t)p[i] << (8u * i);
    return v;
}
static inline uint64_t rkp_get_u64(const uint8_t *p)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < 8u; i++)
        v |= (uint64_t)p[i] << (8u * i);
    return v;
}
/* Signed and floating point values go through memcpy, so no conversion depends on the compiler. */
#define RKP_SCALAR(name, type, raw) \\
    static inline void rkp_put_##name(uint8_t *p, type v) \\
    { \\
        uint##raw##_t u; \\
        memcpy(&u, &v, sizeof u); \\
        rkp_put_u##raw(p, u); \\
    } \\
    static inline type rkp_get_##name(const uint8_t *p) \\
    { \\
        uint##raw##_t u = rkp_get_u##raw(p); \\
        type v; \\
        memcpy(&v, &u, sizeof v); \\
        return v; \\
    }
RKP_SCALAR(i8, int8_t, 8)
RKP_SCALAR(i16, int16_t, 16)
RKP_SCALAR(i32, int32_t, 32)
RKP_SCALAR(i64, int64_t, 64)
RKP_SCALAR(f32, float, 32)
RKP_SCALAR(f64, double, 64)
#undef RKP_SCALAR
'''


def bits_of(typ, v):
    return struct.unpack('<I', struct.pack({'u32': '<I', 'i32': '<i', 'f32': '<f'}[typ], v))[0]


def make_c(spec, msgs, params, schema):
    fr = spec['frame']
    raw = fr['header'] + fr['payload_max'] + fr['crc']
    o = ['/* SPDX-License-Identifier: Apache-2.0 */', '/* Written by gen_protocol.py from protocol.yaml. Do not edit. C11 and C++17. */', '#ifndef RK_PROTO_H', '#define RK_PROTO_H', '',
         '#include <stdbool.h>', '#include <stddef.h>', '#include <stdint.h>', '#include <string.h>', '', '#ifdef __cplusplus', 'extern "C" {', '#endif', '',
         f'#define RKP_VERSION {spec["version"]}u', f'#define RKP_SCHEMA 0x{schema:08x}u /* CRC-32 over the layout of all messages */', f'#define RKP_BAUD {spec["links"]["uart"]["baud"]}u',
         f'#define RKP_HEADER_SIZE {fr["header"]}u', f'#define RKP_CRC_SIZE {fr["crc"]}u', f'#define RKP_PAYLOAD_MAX {fr["payload_max"]}u',
         f'#define RKP_RAW_MAX {raw}u /* header, payload, CRC */', f'#define RKP_WIRE_MAX {raw + raw // 254 + 2}u /* after COBS, with the closing zero */',
         f'#define RKP_CAN_NOMINAL {spec["links"]["can"]["nominal"]}u', f'#define RKP_CAN_DATA {spec["links"]["can"]["data"]}u']
    o += [f'#define RKP_FLAG_{n} {1 << b}u /* {t} */' for n, b, t in fr['flags']]
    o += ['', '/* Results of the encode and decode functions. A positive result of an encode function is the length. */',
          'enum { RKP_OK = 0, RKP_ERR_SPACE = -1, RKP_ERR_LENGTH = -2, RKP_ERR_COBS = -3, RKP_ERR_CRC = -4, RKP_ERR_VERSION = -5 };', '', '/* Message numbers */', 'enum {']
    o += [f'    RKP_ID_{m.name} = 0x{m.id:02x},' for m in msgs] + ['};', '']
    for name, e in spec['enums'].items():
        o += [f'/* {e["text"]} */', f'enum rkp_{name} {{'] + [f'    RKP_{name.upper()}_{k} = {v},' for k, v in e['values'].items()] + ['};']
    o.append('')
    for name, e in spec['bits'].items():
        o.append(f'/* {e["text"]} */')
        o += [f'#define RKP_{name.upper()}_{k} (UINT32_C(1) << {v})' for k, v in e['values'].items()]
    o.append(C_HELPERS)
    for m in msgs:
        T = f'rkp_{m.c}_t'
        o += [f'/* 0x{m.id:02x} {m.name}, {m.dir}. {m.text} */'.replace('. */', '. */'), f'#define RKP_{m.name}_SIZE {m.fixed}u' + (' /* without the tail */' if m.tail else ''),
              'typedef struct {'] + c_struct_fields(m.fields, '    ') + [f'}} {T};']
        size = f'{m.fixed}u' + (f' + (size_t)m->{m.tail.name}_len' if m.tail else '')
        o += [f'static inline int rkp_{m.c}_encode(const {T} *m, uint8_t *buf, size_t cap)', '{']
        if m.tail:
            o += [f'    if (m->{m.tail.name}_len > {m.tail.n}u)', '        return RKP_ERR_LENGTH;']
        o += [f'    const size_t size = {size};', '    if (cap < size)', '        return RKP_ERR_SPACE;', '    uint8_t *p = buf;'] + c_codec(m.fields, True)
        o += ([f'    memcpy(p, m->{m.tail.name}, m->{m.tail.name}_len);'] if m.tail else ['    (void)p;']) + ['    return (int)size;', '}']
        o += [f'static inline int rkp_{m.c}_decode({T} *m, const uint8_t *buf, size_t len)', '{']
        if m.tail:
            o += [f'    if (len < {m.fixed}u || len > {m.max}u)' if m.fixed else f'    if (len > {m.max}u)', '        return RKP_ERR_LENGTH;', '    const uint8_t *p = buf;'] + c_codec(m.fields, False)
            o += [f'    m->{m.tail.name}_len = (uint16_t)(len - {m.fixed}u);', f'    memset(m->{m.tail.name}, 0, sizeof m->{m.tail.name});',
                  f'    if (m->{m.tail.name}_len > 0u)', f'        memcpy(m->{m.tail.name}, p, m->{m.tail.name}_len);']
        else:
            o += [f'    if (len < {m.fixed}u) /* extra bytes at the end come from a newer sender and are ignored */', '        return RKP_ERR_LENGTH;', '    const uint8_t *p = buf;'] + c_codec(m.fields, False)
            o += ['    (void)p;']
        o += ['    return RKP_OK;', '}', '']
    o += ['/* What a receiver must know about a message. can: 0 never from the CAN bus, 1 only in service mode, 2 always. */',
          'typedef struct {', '    uint8_t id;', '    bool up, down, ack;', '    uint8_t can;', '    uint8_t boards; /* bit n: board number n */', '    uint8_t min_size, max_size;', '} rkp_msg_info_t;', '',
          'static inline bool rkp_msg_info(uint8_t id, rkp_msg_info_t *out)', '{', '    switch (id) {']
    c = lambda b: 'true' if b else 'false'
    for m in msgs:
        mask = sum(1 << spec['boards'][b] for b in m.boards)
        o += [f'    case RKP_ID_{m.name}:', f'        *out = (rkp_msg_info_t){{{m.id}, {c(m.dir != "down")}, {c(m.dir != "up")}, {c(m.ack)}, {["never", "service", "always"].index(m.can)}, {mask}, {m.fixed}, {m.max}}};',
              '        return true;']
    o += ['    default:', '        return false;', '    }', '}', '', '/* Parameters: X(name, id, value type, default, smallest, largest), the last three as the 4 raw bytes in a u32 */']
    for board, rows in params.items():
        o.append(f'#define RKP_{board}_PARAM_TABLE(X) \\')
        o += [f'    X({n}, 0x{i:04x}, RKP_VALUE_TYPE_{t.upper()}, 0x{bits_of(t, d):08x}u, 0x{bits_of(t, a):08x}u, 0x{bits_of(t, b):08x}u)' + (' \\' if k < len(rows) - 1 else '')
              for k, (i, n, t, d, a, b, *_) in enumerate(rows)]
        o.append(f'#define RKP_{board}_PARAM_COUNT {len(rows)}u')
    o += ['enum {'] + [f'    RKP_PARAM_{r[1]} = 0x{r[0]:04x},' for rows in params.values() for r in rows] + ['};', '', '#ifdef __cplusplus', '}', '#endif', '#endif /* RK_PROTO_H */', '']
    return '\n'.join(o)


def make_c_test(msgs):
    """Print and fill functions for the round trip test."""
    o = ['/* SPDX-License-Identifier: Apache-2.0 */', '/* Written by gen_protocol.py from protocol.yaml for the tests. Do not edit. */', '#ifndef RK_PROTO_TEST_H', '#define RK_PROTO_TEST_H',
         '#include <inttypes.h>', '#include <stdio.h>', '#include "rk_proto.h"', '', 'uint64_t test_random(void);', '']
    for t, c in CTYPE.items():
        n = SIZE[t]
        o += [f'static inline void show_{t}(const char *name, {c} v)', '{', f'    uint{n * 8}_t u;', '    memcpy(&u, &v, sizeof u);', f'    printf(" %s=%0{n * 2}" PRIx64, name, (uint64_t)u);', '}',
              f'static inline {c} make_{t}(void)', '{', f'    uint{n * 8}_t u = (uint{n * 8}_t)test_random();', f'    {c} v;', '    memcpy(&v, &u, sizeof v);', '    return v;', '}']
    for m in msgs:
        T = f'rkp_{m.c}_t'
        show, make = [], []
        for f in m.fields:
            if f.kind == 'scalar':
                show.append(f'    show_{f.type}("{f.name}", m->{f.name});')
                make.append(f'    m->{f.name} = make_{f.type}();')
            elif f.kind in ('array', 'tail'):
                n = f'm->{f.name}_len' if f.kind == 'tail' else str(f.n)
                if f.kind == 'tail':
                    make.append(f'    m->{f.name}_len = (uint16_t)(test_random() % {f.n + 1}u);')
                show.append(f'    for (size_t i = 0; i < {n}; i++)\n        show_{f.type}("{f.name}", m->{f.name}[i]);')
                make.append(f'    for (size_t i = 0; i < {n}; i++)\n        m->{f.name}[i] = make_{f.type}();')
            else:
                show.append(f'    for (size_t i = 0; i < {f.n}; i++) {{\n' + '\n'.join(f'        show_{s.type}("{f.name}.{s.name}", m->{f.name}[i].{s.name});' for s in f.sub) + '\n    }')
                make.append(f'    for (size_t i = 0; i < {f.n}; i++) {{\n' + '\n'.join(f'        m->{f.name}[i].{s.name} = make_{s.type}();' for s in f.sub) + '\n    }')
        o += [f'static inline void show_{m.c}(const {T} *m)', '{'] + show + ['}', f'static inline void make_{m.c}({T} *m)', '{', '    memset(m, 0, sizeof *m);'] + make + ['}']
    o += ['', '/* Decode a payload, print the fields, encode them again into out. Returns the new length or an error. */',
          'static inline int test_decode(uint8_t id, const uint8_t *p, size_t n, uint8_t *out, size_t cap, bool print)', '{', '    int r;', '    switch (id) {']
    for m in msgs:
        o += [f'    case RKP_ID_{m.name}: {{', f'        rkp_{m.c}_t m;', f'        r = rkp_{m.c}_decode(&m, p, n);', '        if (r < 0)', '            return r;', '        if (print)',
              f'            show_{m.c}(&m);', f'        return rkp_{m.c}_encode(&m, out, cap);', '    }']
    o += ['    default:', '        (void)r;', '        return -100;', '    }', '}', '', '/* Fill a message with random bits, print it, encode it into out. */',
          'static inline int test_make(uint8_t id, uint8_t *out, size_t cap)', '{', '    switch (id) {']
    for m in msgs:
        o += [f'    case RKP_ID_{m.name}: {{', f'        rkp_{m.c}_t m;', f'        make_{m.c}(&m);', f'        show_{m.c}(&m);', f'        return rkp_{m.c}_encode(&m, out, cap);', '    }']
    o += ['    default:', '        return -100;', '    }', '}', '', f'static const uint8_t test_ids[] = {{{", ".join(str(m.id) for m in msgs)}}};', '#endif', '']
    return '\n'.join(o)


# ---------------------------------------------------------------------------------------------------- Python
def camel(name):
    return ''.join(w.capitalize() for w in name.split('_'))


def make_py(spec, msgs, params, schema):
    fr = spec['frame']
    o = ['# SPDX-License-Identifier: Apache-2.0', '"""Messages between the module and the boards RK-PWR and RK-NAV. Written by gen_protocol.py from protocol.yaml. Do not edit."""',
         'import enum', 'import struct', 'import zlib', 'from dataclasses import dataclass, field', '',
         f'VERSION = {spec["version"]}', f'SCHEMA = 0x{schema:08x}', f'BAUD = {spec["links"]["uart"]["baud"]}', f'PAYLOAD_MAX = {fr["payload_max"]}']
    o += [f'FLAG_{n} = {1 << b}' for n, b, _ in fr['flags']] + ['', '']
    for name, e in spec['enums'].items():
        o += [f'class {camel(name)}(enum.IntEnum):', f'    """{e["text"]}."""'] + [f'    {k} = {v}' for k, v in e['values'].items()] + ['', '']
    for name, e in spec['bits'].items():
        o += [f'class {camel(name)}(enum.IntFlag):', f'    """{e["text"]}."""'] + [f'    {k} = 1 << {v}' for k, v in e['values'].items()] + ['', '']
    o += ['class ProtocolError(ValueError):', '    """A frame or payload that does not fit the protocol."""', '', '', 'class VersionError(ProtocolError):',
          '    """A good frame of another protocol version."""', '', '    def __init__(self, frame):', '        super().__init__(f\'protocol version {frame.version}, this side has {VERSION}\')', '        self.frame = frame', '', '']
    for m in msgs:
        o += ['@dataclass', f'class {camel(m.name)}:', f'    """0x{m.id:02x}, {m.dir}. {m.text or "See PROTOCOL.md"}."""']
        pack, unpack, off = [], [], 0
        for f in m.fields:
            note = ', '.join(x for x in (f.unit, f.text) if x)
            note = f'  # {note}' if note else ''
            if f.kind == 'scalar':
                zero = 'field(default=0, kw_only=True)' if f.name == 'reserved' else '0'   # never by position
                o.append(f'    {f.name}: {"float" if f.type[0] == "f" else "int"} = {zero}{note}')
                pack.append(f"struct.pack('<{PYFMT[f.type]}', self.{f.name})")
                unpack.append(f"{f.name}=struct.unpack_from('<{PYFMT[f.type]}', data, {off})[0]")
            elif f.kind == 'array' and f.type == 'u8':
                zero = f'field(default=bytes({f.n}), kw_only=True)' if f.name == 'reserved' else f'bytes({f.n})'
                o.append(f'    {f.name}: bytes = {zero}{note}')
                pack.append(f"struct.pack('<{f.n}s', bytes(self.{f.name}))")
                unpack.append(f'{f.name}=bytes(data[{off}:{off + f.n}])')
            elif f.kind == 'array':
                o.append(f'    {f.name}: list = field(default_factory=lambda: [0] * {f.n}){note}')
                pack.append(f"struct.pack('<{f.n}{PYFMT[f.type]}', *self.{f.name})")
                unpack.append(f"{f.name}=list(struct.unpack_from('<{f.n}{PYFMT[f.type]}', data, {off}))")
            elif f.kind == 'repeat':
                names = ', '.join(s.name for s in f.sub)
                fmt = ''.join(PYFMT[s.type] for s in f.sub)
                o.append(f'    {f.name}: list = field(default_factory=lambda: [({", ".join("0" for _ in f.sub)})] * {f.n})  # {f.n} times ({names}), {f.text}')
                pack.append(f"b''.join(struct.pack('<{fmt}', *x) for x in _count(self.{f.name}, {f.n}))")
                unpack.append(f"{f.name}=[struct.unpack_from('<{fmt}', data, {off} + i * {f.size // f.n}) for i in range({f.n})]")
            else:
                o.append(f'    {f.name}: bytes = b\'\'{note}')
                pack.append(f'_limit(self.{f.name}, {f.n})')
                unpack.append(f'{f.name}=bytes(data[{off}:])')
            off += f.size
        limit = f'len(data) < {m.fixed}' + (f' or len(data) > {m.max}' if m.tail else '')
        o += ['', f'    ID = 0x{m.id:02x}', f'    ACK = {m.ack}', '', '    def pack(self):', '        return b\'\'.join((', *[f'            {p},' for p in pack], '        ))', '',
              '    @classmethod', '    def unpack(cls, data):', f'        if {limit}:', f'            raise ProtocolError(f\'{m.name}: {{len(data)}} bytes\')',
              '        return cls(', *[f'            {u},' for u in unpack], '        )', '', '']
    o += [f'MESSAGES = {{c.ID: c for c in ({", ".join(camel(m.name) for m in msgs)})}}',
          'DIRECTION = {' + ', '.join(f'0x{m.id:02x}: {m.dir!r}' for m in msgs) + '}',
          f'BOARDS = {spec["boards"]!r}', f'MESSAGE_BOARDS = {{{", ".join(f"0x{m.id:02x}: {tuple(m.boards)!r}" for m in msgs)}}}', '',
          '# name: (id, type, default, smallest, largest, unit, text)', 'PARAMETERS = {']
    for board, rows in params.items():
        o += [f'    {n!r}: (0x{i:04x}, {t!r}, {d!r}, {a!r}, {b!r}, {u!r}, {x!r}),' for i, n, t, d, a, b, u, x in rows]
    o += ['}', '', PY_TAIL.strip('\n'), '']
    return '\n'.join(o)


PY_TAIL = r'''
def _count(items, n):
    if len(items) != n:
        raise ProtocolError(f'{len(items)} entries, {n} expected')
    return items


def _limit(data, n):
    if len(data) > n:
        raise ProtocolError(f'{len(data)} bytes, at most {n}')
    return bytes(data)


def param_bits(kind, value):
    """The value field of PARAM_SET as an integer. kind is u32, i32 or f32."""
    return struct.unpack('<I', struct.pack({'u32': '<I', 'i32': '<i', 'f32': '<f'}[kind], value))[0]


def param_value(kind, bits):
    return struct.unpack({'u32': '<I', 'i32': '<i', 'f32': '<f'}[kind], struct.pack('<I', bits))[0]


def cobs_encode(data):
    out, block = bytearray(), bytearray()
    for b in bytes(data) + b'\0':
        if b:
            block.append(b)
            if len(block) < 254:
                continue
        out += bytes([len(block) + 1]) + block
        block.clear()
    return bytes(out)


def cobs_decode(data):
    out, i = bytearray(), 0
    while i < len(data):
        n = data[i]
        if n == 0 or i + n > len(data) or 0 in data[i + 1:i + n]:
            raise ProtocolError('bad COBS block')
        out += data[i + 1:i + n]
        i += n
        if n < 255 and i < len(data):
            out.append(0)
    return bytes(out)


@dataclass
class Frame:
    type: int
    seq: int
    time_ns: int
    payload: bytes
    flags: int = 0
    version: int = VERSION

    def body(self):
        """Header, payload and CRC-32, before COBS."""
        if len(self.payload) > PAYLOAD_MAX:
            raise ProtocolError('payload too long')
        body = struct.pack('<BBHQ', self.type, self.version << 4 | self.flags & 15, self.seq & 0xffff, self.time_ns) + self.payload
        return body + struct.pack('<I', zlib.crc32(body))

    def wire(self):
        return cobs_encode(self.body()) + b'\0'

    @classmethod
    def from_body(cls, data):
        if not 16 <= len(data) <= 16 + PAYLOAD_MAX:
            raise ProtocolError('frame length')
        body, (crc,) = data[:-4], struct.unpack('<I', data[-4:])
        if zlib.crc32(body) != crc:
            raise ProtocolError('CRC')
        kind, vf, seq, t = struct.unpack_from('<BBHQ', body)
        frame = cls(kind, seq, t, bytes(body[12:]), vf & 15, vf >> 4)
        if frame.version != VERSION:
            raise VersionError(frame)
        return frame

    @classmethod
    def from_wire(cls, raw):
        """raw is one frame without the closing zero."""
        return cls.from_body(cobs_decode(raw))

    def message(self):
        """The payload as a message object. KeyError for an unknown type."""
        return MESSAGES[self.type].unpack(self.payload)


class Receiver:
    """Cuts a byte stream into frames. Counts what is damaged, lost or of another version."""

    def __init__(self):
        self.buf, self.skip = bytearray(), False
        self.good = self.damaged = self.other_version = self.lost = 0
        self.last_seq = None

    def push(self, data):
        out = []
        for b in data:
            if b:
                if len(self.buf) >= 16 + PAYLOAD_MAX + 2:
                    self.skip = True
                else:
                    self.buf.append(b)
                continue
            raw, skip = bytes(self.buf), self.skip
            self.buf.clear()
            self.skip = False
            if not raw:
                continue
            try:
                if skip:
                    raise ProtocolError('too long')
                frame = Frame.from_wire(raw)
            except VersionError:
                self.other_version += 1
                continue
            except ProtocolError:
                self.damaged += 1
                continue
            self.good += 1
            if self.last_seq is not None:
                gap = (frame.seq - self.last_seq - 1) & 0xffff
                self.lost += gap if gap < 0x8000 else 0
            self.last_seq = frame.seq
            out.append(frame)
        return out


FD_SIZES = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)


def can_id(board, down, kind, index, last):
    return 0x15 << 24 | board << 20 | bool(down) << 19 | kind << 8 | bool(last) << 7 | index


def can_split(frame, board, down):
    """List of (29 bit ID, data) for one frame."""
    body, out = frame.body(), []
    for i in range(0, len(body), 62):
        part = body[i:i + 62]
        data = bytes([frame.seq & 255, len(part)]) + part
        size = next(s for s in FD_SIZES if s >= len(data))
        out.append((can_id(board, down, frame.type, i // 62, i + 62 >= len(body)), data + bytes(size - len(data))))
    return out


class CanJoiner:
    """Puts the CAN FD frames of one sender back together."""

    def __init__(self, board, down):
        self.match, self.buf, self.next, self.key = can_id(board, down, 0, 0, 0), bytearray(), 0, None
        self.damaged = 0

    def push(self, ident, data):
        if ident & 0x1ff80000 != self.match or len(data) < 2 or data[1] > len(data) - 2 or data[1] > 62:
            return None
        index, last, key = ident & 127, ident >> 7 & 1, (ident >> 8 & 255, data[0])
        if index == 0:
            self.damaged += self.next != 0
            self.buf, self.next, self.key = bytearray(), 0, key
        if index != self.next or key != self.key:
            self.damaged += 1
            self.next, self.key = 0, None
            return None
        self.buf += data[2:2 + data[1]]
        self.next = index + 1
        if not last:
            return None
        self.next, self.key = 0, None
        try:
            frame = Frame.from_body(bytes(self.buf))
        except ProtocolError:
            self.damaged += 1
            return None
        if frame.type != key[0]:
            self.damaged += 1
            return None
        return frame
'''


# ---------------------------------------------------------------------------------------------------- table
def md_field(f):
    if f.kind == 'repeat':
        return f'{f.n} times ({", ".join(md_field(s) for s in f.sub)})' + (f', {f.text}' if f.text else '')
    if f.kind == 'tail':
        return f'`{f.name}` up to {f.n} bytes' + (f', {f.text}' if f.text else '')
    typ = f'{f.type}[{f.n}]' if f.kind == 'array' else f.type
    unit = f' in {f.unit}' if f.unit else ''
    return f'`{f.name}` {typ}{unit}' + (f' ({f.text})' if f.text else '')


def make_md(spec, msgs, params, schema):
    fr, wire = spec['frame'], uart_bytes(spec, spec['frame']['payload_max'])
    o = ['# Serial protocol of RK-PWR and RK-NAV', '', 'Written by `gen_protocol.py` from `protocol.yaml`. Do not edit this file.', '',
         'The protocol was tested between C and Python on a computer. It never ran on a board, because no board exists.', '',
         '| Item | Value |', '|---|---|', f'| Protocol version | {spec["version"]} |', f'| Schema number | 0x{schema:08x} |',
         f'| UART | {spec["links"]["uart"]["baud"]} baud. {spec["links"]["uart"]["text"]} |',
         f'| Service CAN FD | {spec["links"]["can"]["nominal"] // 1000} kbit/s, data phase {spec["links"]["can"]["data"] // 1000000} Mbit/s (proposed here, no document gave a rate). {spec["links"]["can"]["text"]} |',
         f'| Messages | {len(msgs)} |', f'| Longest frame on the UART | {wire} bytes, {wire * 10 / spec["links"]["uart"]["baud"] * 1000:.2f} ms |', '',
         '## Frame', '', 'All numbers are little endian. There is no padding.', '', '| Offset | Field | Type | Meaning |', '|---:|---|---|---|',
         '| 0 | type | u8 | Message number |', '| 1 | version and flags | u8 | Bits 7 to 4: protocol version. ' + '. '.join(f'Bit {b}: {t}' for _, b, t in fr['flags']) + '. Other bits 0 |',
         '| 2 | seq | u16 | One more with every frame, per sender. A gap means lost frames. A repeated command keeps its number |',
         '| 4 | time | u64 | ns. TAI since 1970-01-01 if bit 0 or bit 1 is set, else time since the start of the board |', f'| 12 | payload | 0 to {fr["payload_max"]} bytes | |',
         '| end | crc | u32 | CRC-32 as in Ethernet and zlib over all bytes before it. `123456789` gives 0xCBF43926 |', '',
         'On the UART the frame is COBS encoded and closed with one 0x00. A sender may put an extra 0x00 in front. The receiver ignores empty frames.', '',
         'Rules:', '',
         '- A receiver ignores unknown message numbers and extra bytes at the end of a known payload. New fields go at the end. Any other change raises the version.',
         '- A frame with another version is counted and dropped. The board answers with INFO, at most once per second. The first 8 bytes of INFO never change, so both sides can name the mismatch.',
         '- The same version with another schema number means that one side was built from an older `protocol.yaml`. The host reports it and reads only messages whose length fits.',
         '- A command with ACK is answered within 100 ms. The sender repeats it with the same `seq` after 200 ms, at most three times. The board treats the same type and `seq` within 1 s as a repeat: it sends the old answer again and does nothing else.',
         '- The host sends HOST_STATE once per second. The board sends HEARTBEAT once per second.',
         '- TAI has no leap seconds. RK-NAV gives the offset to UTC in TIME_STATUS. RK-PWR has no PPS, the host finds its clock offset with TIME_REQ.', '',
         '## CAN FD', '', 'Frames use 29 bit identifiers and bit rate switching. The frame of the table above, without COBS, is cut into pieces of up to 62 bytes.', '',
         '| Bits of the identifier | Meaning |', '|---|---|', '| 28 to 24 | 0x15 |', '| 23 to 20 | Board number |', '| 19 | 0 board to host, 1 host to board |', '| 18 to 16 | 0 |', '| 15 to 8 | Message number |',
         '| 7 | 1 for the last piece |', '| 6 to 0 | Number of the piece, from 0 |', '',
         'Data byte 0 is the low byte of `seq`, byte 1 the number of valid bytes after it. The rest is filled with zeros up to the next CAN FD length. The bus leaves the pod, so state changing commands need service mode there.', '',
         '## Load of the links', '', 'Calculated from the rates below with the largest frame size of each message. The CAN figures count the largest number of stuff bits.', '',
         '| Board | Link | Direction | Regular messages | With events and streams |', '|---|---|---|---:|---:|']
    for board, link, direction, a, b in loads(spec, msgs):
        o.append(f'| RK-{board} | {spec["links"][link]["name"]} | {"board to host" if direction == "up" else "host to board"} | {a * 100:.1f} % | {b * 100:.1f} % |')
    o += ['', 'The last column adds, where they belong to the link: one LOG line of 80 characters per second, one EVENT per second, 7.9 kB/s of raw GNSS data and 960 bytes per second of corrections. These four are assumed.', '']
    groups = [('Messages for both boards', lambda m: len(m.boards) == 2), ('Messages of RK-NAV', lambda m: m.boards == ['NAV']), ('Messages of RK-PWR', lambda m: m.boards == ['PWR'])]
    for title, sel in groups:
        o += [f'## {title}', '', '| ID | Name | Direction | When | Size | CAN | Fields |', '|---|---|---|---|---:|---|---|']
        for m in filter(sel, msgs):
            when = ', '.join(([f'{m.rate["uart"]} Hz' + (f' (CAN {m.rate["can"]} Hz)' if m.rate.get('can', m.rate['uart']) != m.rate['uart'] else '')] if 'uart' in m.rate else []) + ([m.on] if m.on else []))
            when = (when or 'command') + (', ACK' if m.ack else '')
            can = {'up': 'sent' if 'can' in m.rate or 'can' in m.load or m.on.find('GET') >= 0 else '-', 'both': 'both'}.get(m.dir, m.can) if 'PWR' in m.boards else '-'
            size = f'{m.fixed} to {m.max}' if m.tail else str(m.fixed)
            text = (m.text + '. ' if m.text else '') + ', '.join(md_field(f) for f in m.fields)
            o.append(f'| 0x{m.id:02x} | {m.name} | {m.dir} | {when} | {size} | {can} | {text} |')
        o.append('')
    o += ['CAN column: `sent` goes out on the service bus too, `always`, `service` and `never` say when a command from the bus is accepted.', '', 'Reserved numbers: ' + ' '.join(f'0x{i:02x} was {t}.' for i, t in spec['reserved_ids']), '',
          '## Values', '', '| Name | Values |', '|---|---|']
    o += [f'| {n} | {e["text"]}. ' + ', '.join(f'{v if v < 256 else hex(v)} {k}' for k, v in e['values'].items()) + ' |' for n, e in spec['enums'].items()]
    o += ['', '## Bits', '', '| Name | Bits |', '|---|---|'] + [f'| {n} | {e["text"]}. ' + ', '.join(f'{v} {k}' for k, v in e['values'].items()) + ' |' for n, e in spec['bits'].items()]
    o += ['', '## Parameters', '', 'Defaults are starting values, not measured. Those with a source name it in the text of the board documents.', '']
    for board, rows in params.items():
        o += [f'### RK-{board}', '', '| ID | Name | Type | Default | Range | Unit | Meaning |', '|---|---|---|---:|---|---|---|']
        o += [f'| 0x{i:04x} | {n} | {t} | {d if n != "CHANNELS_AT_START" else hex(d)} | {a} to {b} | {u} | {x} |' for i, n, t, d, a, b, u, x in rows] + ['']
    o += ['## Changes against the draft in software-integration.md', ''] + [f'- {c}' for c in spec['changes']] + ['']
    return '\n'.join(o)


def main():
    spec, msgs, params, schema = load()
    files = {'c/rk_proto.h': make_c(spec, msgs, params, schema), 'tests/rk_proto_test.h': make_c_test(msgs), 'python/rk_proto.py': make_py(spec, msgs, params, schema), 'PROTOCOL.md': make_md(spec, msgs, params, schema)}
    bad = 0
    for name, text in files.items():
        path = HERE / name
        if '--check' in sys.argv:
            if not path.exists() or path.read_text() != text:
                print(f'ERROR {name} is not up to date')
                bad = 1
        else:
            path.parent.mkdir(exist_ok=True)
            path.write_text(text)
    print(f'{len(msgs)} messages, {sum(len(p) for p in params.values())} parameters, schema 0x{schema:08x}')
    for board, link, direction, a, b in loads(spec, msgs):
        print(f'RK-{board} {link:4} {direction:4} {a * 100:5.1f} %  with events and streams {b * 100:5.1f} %')
    return bad


if __name__ == '__main__':
    sys.exit(main())
