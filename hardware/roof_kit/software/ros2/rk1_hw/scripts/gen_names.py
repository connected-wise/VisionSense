#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Writes the names of the protocol enums as a C++ header. usage: gen_names.py rk_proto.py names.hpp"""
import ast
import sys

WANTED = {
    'PowerState': 'power_state', 'PowerReason': 'power_reason', 'Channel': 'channel', 'ChannelStatus': 'channel_status',
    'ResetCause': 'reset_cause', 'Result': 'result', 'TimeState': 'time_state', 'Event': 'event',
    'PowerFaults': 'power_fault', 'NavFaults': 'nav_fault', 'Board': 'board',
}


def value(node):
    if isinstance(node, ast.Constant):
        return node.value
    return value(node.left) << value(node.right)


def main(source, target):
    tables = {}
    for node in ast.parse(open(source, encoding='utf-8').read()).body:
        # Event is also the name of a message class. Only the enums count here.
        if isinstance(node, ast.ClassDef) and node.name in WANTED and node.bases:
            tables[node.name] = [(a.targets[0].id, value(a.value)) for a in node.body if isinstance(a, ast.Assign)]
    missing = set(WANTED) - set(tables)
    if missing:
        sys.exit(f'{source}: no enum {", ".join(sorted(missing))}')
    out = ['// SPDX-License-Identifier: Apache-2.0', f'// Written by gen_names.py. Do not edit.', '#pragma once', '#include <cstdint>', '',
           'namespace rk1_hw::names', '{']
    for cls, name in WANTED.items():
        out += [f'inline const char * {name}(uint32_t v)', '{', '  switch (v) {']
        out += [f'    case {v}u: return "{k}";' for k, v in tables[cls]]
        out += ['    default: return "";', '  }', '}', '']
    out += ['}  // namespace rk1_hw::names', '']
    open(target, 'w', encoding='utf-8').write('\n'.join(out))


if __name__ == '__main__':
    main(*sys.argv[1:])
