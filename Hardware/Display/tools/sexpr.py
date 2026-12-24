"""Minimal S-expression reader / writer for KiCad files (used by the generators in this folder)."""


class Sym(str):
    """Unquoted token (keyword or number as written)."""
    __slots__ = ()


def parse(text):
    pos = 0
    n = len(text)
    stack = [[]]
    while pos < n:
        c = text[pos]
        if c in ' \t\r\n':
            pos += 1
        elif c == '(':
            stack.append([])
            pos += 1
        elif c == ')':
            done = stack.pop()
            stack[-1].append(done)
            pos += 1
        elif c == '"':
            pos += 1
            out = []
            while text[pos] != '"':
                if text[pos] == '\\':
                    pos += 1
                    out.append({'n': '\n', 't': '\t', 'r': '\r'}.get(text[pos], text[pos]))
                else:
                    out.append(text[pos])
                pos += 1
            pos += 1
            stack[-1].append(''.join(out))
        else:
            start = pos
            while pos < n and text[pos] not in ' \t\r\n()':
                pos += 1
            stack[-1].append(Sym(text[start:pos]))
    return stack[0][0]


def _atom(a):
    if isinstance(a, Sym):
        return str(a)
    if isinstance(a, str):
        return '"' + a.replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n') + '"'
    if isinstance(a, bool):
        return 'yes' if a else 'no'
    if isinstance(a, float):
        text = ('%.6f' % a).rstrip('0').rstrip('.')
        return '0' if text in ('-0', '') else text
    return str(a)


def dump(node, indent=0):
    if not isinstance(node, list):
        return _atom(node)
    if all(not isinstance(item, list) for item in node):
        return '(' + ' '.join(_atom(item) for item in node) + ')'
    pad = '\t' * (indent + 1)
    lines = []
    head = []
    index = 0
    while index < len(node) and not isinstance(node[index], list):
        head.append(_atom(node[index]))
        index += 1
    lines.append('(' + ' '.join(head))
    for item in node[index:]:
        lines.append(pad + dump(item, indent + 1))
    lines.append('\t' * indent + ')')
    return '\n'.join(lines)


def find(node, key):
    """First child list whose head is key."""
    for item in node:
        if isinstance(item, list) and item and item[0] == key:
            return item
    return None


def find_all(node, key):
    return [item for item in node if isinstance(item, list) and item and item[0] == key]


def S(name):
    return Sym(name)
