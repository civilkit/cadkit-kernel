#!/usr/bin/env python3
"""Report of a stack sample file written by an example run with PROF=FILE (see crates/ck-swedit/examples/open_phases.rs).

    python3 tools/prof_report.py BINARY FILE [TOP] [--callers FUNC] [--range A:B]

Prints the functions by inclusive share (in any frame of the sample) and by self share (innermost frame), inlined
frames expanded with addr2line. --callers FUNC: the frames that call FUNC, by share. --range A:B: only samples A..B
(in order; 100 samples are a second of CPU), to look at one phase.
"""
import struct, subprocess, sys
from collections import Counter

binary, path = sys.argv[1], sys.argv[2]
top = int(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3].isdigit() else 60
callers_of = sys.argv[sys.argv.index('--callers') + 1] if '--callers' in sys.argv else None

data = open(path, 'rb').read()
samples, i = [], 0
while i + 8 <= len(data):
    n = struct.unpack_from('<Q', data, i)[0]; i += 8
    if n > 96 or i + 8 * n > len(data): break
    samples.append(struct.unpack_from('<%dQ' % n, data, i)); i += 8 * n

if '--range' in sys.argv:
    a, b = sys.argv[sys.argv.index('--range') + 1].split(':')
    samples = samples[int(a or 0):int(b) if b else None]

maps = []  # (start, end, file offset) of the binary's own mappings
for line in open(path + '.maps'):
    f = line.split()
    if len(f) >= 6 and f[5].endswith(binary.rsplit('/', 1)[-1]):
        a, b = (int(x, 16) for x in f[0].split('-'))
        maps.append((a, b, int(f[2], 16)))

base = min((s for s, e, o in maps if o == 0), default=0)  # a PIE's load address: its first segment is at vaddr 0

def off(a):
    for s, e, o in maps:
        if s <= a < e: return a - base
    return None

addrs = sorted({a for s in samples for a in s})
offs = {a: off(a) for a in addrs}
want = sorted({o - 1 for o in offs.values() if o is not None})
import json, os
cache = binary + '.a2l.json'  # addr2line answers per address, kept beside the binary (it is slow on a large binary)
names = {int(k): [tuple(x) for x in v] for k, v in json.load(open(cache)).items()} if os.path.exists(cache) else {}
want = [o for o in want if o + 1 not in names]
if want:
    out = subprocess.run(['addr2line', '-f', '-i', '-C', '-a', '-e', binary], input='\n'.join(hex(o) for o in want), capture_output=True, text=True).stdout.splitlines()
    cur = None
    k = 0
    while k < len(out):
        l = out[k]
        if l.startswith('0x'):
            cur = int(l, 16) + 1; names[cur] = []; k += 1; continue
        fn = l; loc = out[k + 1] if k + 1 < len(out) else ''
        names[cur].append((fn, loc.rsplit('/', 1)[-1])); k += 2
    try: json.dump(names, open(cache, 'w'))
    except OSError: pass

def frames(s):
    """Innermost first: (function, file:line) with inlined frames expanded; the handler frames dropped."""
    r = []
    for a in s:
        o = offs.get(a)
        if o is None: continue
        r.extend(names.get(o, [('??', '')]))
    while r and ('on_prof' in r[0][0] or r[0][0].startswith('??')): r.pop(0)
    return r

def short(fn):
    # drop generic args and hash suffixes so one function is one line
    d, out = 0, ''
    for ch in fn:
        if ch == '<': d += 1
        elif ch == '>': d -= 1
        elif d == 0: out += ch
    return out.replace('::{{closure}}', '{closure}')

incl, self_, selfline = Counter(), Counter(), Counter()
callers = Counter()
for s in samples:
    fr = frames(s)
    if not fr: continue
    self_[short(fr[0][0])] += 1
    selfline[short(fr[0][0]) + ' ' + fr[0][1]] += 1
    seen = set()
    for j, (fn, _) in enumerate(fr):
        f = short(fn)
        if f not in seen: incl[f] += 1; seen.add(f)
        if callers_of and callers_of in f and j + 1 < len(fr):
            callers[short(fr[j + 1][0]) + ' ' + fr[j + 1][1]] += 1
N = max(1, len(samples))
print(f'{len(samples)} samples ({len(samples) / 100:.1f} s CPU)')
if callers_of:
    print(f'\ncallers of {callers_of}:')
    for f, c in callers.most_common(top): print(f'{100 * c / N:6.1f}%  {f}')
    sys.exit()
print('\ninclusive:')
for f, c in incl.most_common(top): print(f'{100 * c / N:6.1f}%  {f}')
print('\nself:')
for f, c in self_.most_common(top // 2): print(f'{100 * c / N:6.1f}%  {f}')
print('\nself by line:')
for f, c in selfline.most_common(top // 2): print(f'{100 * c / N:6.1f}%  {f}')
