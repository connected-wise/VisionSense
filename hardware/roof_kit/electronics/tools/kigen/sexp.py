"""Minimal S-expression reader/writer that preserves quoting (KiCad files)."""
import re


class Q(str):
    """A string that was (or must be) quoted in the file."""


_TOK = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))')


def loads(text):
    stack = [[]]
    for m in _TOK.finditer(text):
        if m.group(1):
            stack.append([])
        elif m.group(2):
            node = stack.pop()
            stack[-1].append(node)
        elif m.group(3) is not None:
            stack[-1].append(Q(m.group(3).replace('\\"', '"').replace('\\\\', '\\')))
        else:
            stack[-1].append(m.group(4))
    return stack[0][0]


def _atom(a):
    if isinstance(a, Q):
        return '"' + str(a).replace('\\', '\\\\').replace('"', '\\"') + '"'
    if isinstance(a, float):
        s = f"{a:.6f}".rstrip('0').rstrip('.')
        return '0' if s in ('-0', '') else s
    return str(a)


def dumps(node, lvl=0):
    if not isinstance(node, list):
        return _atom(node)
    if all(not isinstance(c, list) for c in node):
        return '\t' * lvl + '(' + ' '.join(_atom(c) for c in node) + ')'
    head, rest = [], []
    for c in node:
        (rest if isinstance(c, list) or rest else head).append(c)
    out = '\t' * lvl + '(' + ' '.join(_atom(c) for c in head)
    for c in rest:
        out += '\n' + (dumps(c, lvl + 1) if isinstance(c, list) else '\t' * (lvl + 1) + _atom(c))
    return out + '\n' + '\t' * lvl + ')'


def kids(node, key):
    return [c for c in node if isinstance(c, list) and c and c[0] == key]


def kid(node, key, default=None):
    k = kids(node, key)
    return k[0] if k else default
