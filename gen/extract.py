#!/usr/bin/env python3
"""Copy whole function definitions, verbatim, out of ath9k source files."""
import re, sys
def extract(path, name):
    lines = open(path).read().split('\n')
    pat = re.compile(r'^(static\s+)?(inline\s+)?[A-Za-z_][\w\s\*]*?\b' + re.escape(name) + r'\(')
    bare = re.compile(r'^' + re.escape(name) + r'\(')     # type on the line before
    for i, l in enumerate(lines):
        typeline = None
        if bare.match(l) and i > 0 and re.match(r'^(static\s+)?[A-Za-z_][\w\s\*]*$', lines[i - 1]):
            typeline = i - 1
        if pat.match(l) or typeline is not None:
            # skip prototypes: find where the parameter list closes
            depth, k, rest = 0, i, ''
            while True:
                seg = lines[k]
                start = seg.index(name + '(') + len(name) if k == i else 0
                for ci in range(start, len(seg)):
                    if seg[ci] == '(':
                        depth += 1
                    elif seg[ci] == ')':
                        depth -= 1
                        if depth == 0:
                            rest = seg[ci + 1:]
                            break
                if depth == 0:
                    break
                k += 1
            if rest.strip().startswith(';'):
                continue
            # function body: up to the first line that is exactly "}"
            j = i
            while lines[j] != '}':
                j += 1
            return '\n'.join(lines[(typeline if typeline is not None else i):j + 1])
    sys.exit('not found: %s in %s' % (name, path))
if __name__ == '__main__':
    for spec in sys.argv[1:]:
        path, name = spec.split(':')
        print('/* %s: %s() */' % (path.split('/linux/')[-1], name))
        print(extract(path, name)); print()
