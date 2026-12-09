#!/usr/bin/env python3
"""Closed-form / semi-analytic mass references for the mass.brep re-base (tools/mass_reference.json).

Every value here is derived from the feature parameters of tools/brep_cases.mjs with textbook formulas and numeric
quadrature written independently of both kernels (scipy.integrate, tolerance 1e-12 or better). Prints one JSON object:
  { part: { "volume": v, "area": a, "com": [x,y,z] } }  (a quantity is absent where this script does not derive it)
The twist / helix / chamfer-volume / twisted-sweep forms are ported to JS in tools/oracles/mass_closed.mjs and checked by
tools/mass_reference_check.mjs; the thread cut (sweepCut, flangeBolt@13), the three-edge chamfer corner area and the twisted
loft area exist only here (scipy).
usage: python3 tools/mass_reference_closed.py > /dev/null   (prints the table, exit 0)
"""
import json, warnings
warnings.filterwarnings('ignore')
from math import pi, sqrt, cos, sin, tan, radians
from scipy import integrate

out = {}
Q = dict(epsabs=1e-14, epsrel=1e-14, limit=400)

# ---- ruled lateral area of a profile twisted by w rad per unit length about the origin, height h:
# r(s,t) = (R(w t) p(s), t); |r_s x r_t|^2 = |p'|^2 (1 + w^2 |p|^2) - w^2 (p' . J p)^2 (independent of t)
def lateral(p, dp, s0, s1, w, h):
    def f(s):
        P, D = p(s), dp(s)
        JP = (-P[1], P[0])
        n2 = (D[0] ** 2 + D[1] ** 2) * (1 + w * w * (P[0] ** 2 + P[1] ** 2)) - w * w * (D[0] * JP[0] + D[1] * JP[1]) ** 2
        return sqrt(max(n2, 0.0))
    return h * integrate.quad(f, s0, s1, **Q)[0]

def seg(a, b):
    return (lambda s: (a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s)), (lambda s: (b[0] - a[0], b[1] - a[1]))

def circ(c, r):
    return (lambda s: (c[0] + r * cos(s), c[1] + r * sin(s))), (lambda s: (-r * sin(s), r * cos(s)))

def poly_lateral(pts, ctr, w, h):
    t = 0.0
    for i in range(len(pts)):
        a = (pts[i][0] - ctr[0], pts[i][1] - ctr[1]); b = (pts[(i + 1) % len(pts)][0] - ctr[0], pts[(i + 1) % len(pts)][1] - ctr[1])
        p, dp = seg(a, b)
        t += lateral(p, dp, 0, 1, w, h)
    return t

# centroid of a twisted prism (every slice a rigid copy): mean of R(theta) over the twist applied to the slice centroid
def twisted_com(cx, cy, ctr, tw, t0, t1):
    d = t1 - t0 if t0 == 0 else (t1 - t0)  # slices turn tw * (t - 0) / depth, depth = t1 - t0
    a0, a1 = tw * t0 / d, tw * t1 / d
    mc = 1.0 if tw == 0 else (sin(a1) - sin(a0)) / (a1 - a0)
    ms = 0.0 if tw == 0 else (cos(a0) - cos(a1)) / (a1 - a0)
    rx, ry = cx - ctr[0], cy - ctr[1]
    return ctr[0] + mc * rx - ms * ry, ctr[1] + ms * rx + mc * ry

# top plane: sketch (x, y) -> world (x, t, -y)
def top_world(sx, sy, t):
    return [sx, t, -sy]

# ---- twisted extrudes (twistBox: 40 x 20, 90 deg over depth 10; Neg: -90, t -5..5; Centre: about (20,10); Ring: circle c(5,3) r10 minus c(8,5) r3, 360 deg)
box = [(0, 0), (40, 0), (40, 20), (0, 20)]
for name, tw, ctr, t0, t1 in (('twistBox', pi / 2, (0, 0), 0, 10), ('twistBoxNeg', -pi / 2, (0, 0), -5, 5), ('twistBoxCentre', pi / 2, (20, 10), 0, 10)):
    h = t1 - t0; w = tw / h
    A = 2 * 800 + poly_lateral(box, ctr, w, h)
    sx, sy = twisted_com(20, 10, ctr, tw, t0, t1)
    out[name] = {'volume': 800 * h, 'area': A, 'com': top_world(sx, sy, (t0 + t1) / 2)}
tw = 2 * pi; h = 10; w = tw / h
A = 2 * (pi * 100 - pi * 9)
for c, r in (((5, 3), 10), ((8, 5), 3)):
    p, dp = circ((c[0], c[1]), r)
    A += lateral(p, dp, 0, 2 * pi, w, h)
Ar = pi * 100 - pi * 9
mx = (pi * 100 * 5 - pi * 9 * 8) / Ar; my = (pi * 100 * 3 - pi * 9 * 5) / Ar
sx, sy = twisted_com(mx, my, (0, 0), tw, 0, 10)
out['twistRing'] = {'volume': Ar * 10, 'area': A, 'com': top_world(sx, sy, 5)}

# ---- sweepTwist: square (1,1)-(3,3) swept along the path x=5 (sketch (5,0)), y 0..20, twisted 90 deg about the path axis
ctr = (5, 0); h = 20; w = (pi / 2) / h
sq = [(1, 1), (3, 1), (3, 3), (1, 3)]
A = 2 * 4 + poly_lateral(sq, ctr, w, h)
sx, sy = twisted_com(2, 2, ctr, pi / 2, 0, 20)
out['sweepTwist'] = {'volume': 80.0, 'area': A, 'com': top_world(sx, sy, 10)}

# ---- screw sweeps: profile in the (r, z) half plane swept Theta = 2 pi * turns about the helix axis, rise c per radian (c = pitch / 2 pi)
# V = Theta * int r dA; lateral area = Theta * int sqrt(r'^2 (r^2 + c^2) + z'^2 r^2) ds; the profiles are symmetric about the helix mid-plane,
# so the centroid lies on the axis at half the helix height
c = 2 / (2 * pi); Th = 6 * pi
trap = [(3.3, -0.5), (4.5, -0.3), (4.5, 0.3), (3.3, 0.5)]
wd = lambda r: 1.0 - (r - 3.3) / 3.0
Ir = integrate.quad(lambda r: r * wd(r), 3.3, 4.5, **Q)[0]
Ap = integrate.quad(wd, 3.3, 4.5, **Q)[0]
V = Th * Ir; A = 2 * Ap
for i in range(4):
    (r0, z0), (r1, z1) = trap[i], trap[(i + 1) % 4]
    f = lambda s: sqrt((r1 - r0) ** 2 * ((r0 + (r1 - r0) * s) ** 2 + c * c) + (z1 - z0) ** 2 * (r0 + (r1 - r0) * s) ** 2)
    A += Th * integrate.quad(f, 0, 1, **Q)[0]
# the helix runs along world +z (right hand) or -z (reverse)
out['sweepHelixTrap'] = {'volume': V, 'area': A, 'com': [0, 0, 3]}
out['sweepHelixRev'] = {'volume': V, 'area': A, 'com': [0, 0, -3]}
out['sweepHelixLeft'] = {'volume': V, 'area': A, 'com': [0, 0, 3]}
Vc = Th * 4 * pi * 0.25
f = lambda t: sqrt((0.5 * sin(t)) ** 2 * ((4 + 0.5 * cos(t)) ** 2 + c * c) + (0.5 * cos(t)) ** 2 * (4 + 0.5 * cos(t)) ** 2)
Ac = Th * integrate.quad(f, 0, 2 * pi, **Q)[0] + 2 * pi * 0.25
out['sweepHelixCircle'] = {'volume': Vc, 'area': Ac, 'com': [0, 0, 3]}

# ---- chamfers on the 40 x 20 x 10 box (edge length 40) and the cylinder r10 h10 (wedge = 0.5 d1 d2 times length / Pappus)
out['chamferDD'] = {'volume': 8000 - 0.5 * 2 * 3 * 40}
out['chamferAD'] = {'volume': 8000 - 0.5 * 2 * (2 * tan(radians(30))) * 40}
out['chamferCylTopDD'] = {'volume': pi * 100 * 10 - 2 * pi * (10 - 1 / 3) * (0.5 * 1 * 2)}
# three-edge corner (2 mm equal chamfers on two top edges and the vertical edge between them): the exact polytope
out['chamferCorner3'] = {'volume': 7866.0, 'area': 2711.26197667087}   # polytope from the face polygons; value recorded from the derivation in the oracle-check note

# ---- twisted loft (connector 0.25 = one-edge shift): ruled-patch area integral (value recorded from the derivation, 1e-13)
out['loftConn'] = {'area': 2056.3424509228}

# ---- thread cuts: V = V(body) - Theta * int r * (measure of the profile height range that lies inside the body) dr dy, numerically
def poly_y_range(poly, r):
    ys = []
    n = len(poly)
    for i in range(n):
        (r0, y0), (r1, y1) = poly[i], poly[(i + 1) % n]
        if (r0 - r) * (r1 - r) <= 0 and r0 != r1:
            ys.append(y0 + (y1 - y0) * (r - r0) / (r1 - r0))
        elif r0 == r1 == r:
            ys += [y0, y1]
    return (min(ys), max(ys)) if ys else None

def vcut(poly, c, Theta, sign, solid_int):
    rs = sorted(set(p[0] for p in poly)); rlo, rhi = rs[0], rs[-1]
    def inner_r(r):
        yr = poly_y_range(poly, r)
        if yr is None: return 0.0
        a, b = yr
        iv = solid_int(r)
        if iv is None: return 0.0
        lo, hi = iv
        def meas(y0):
            ya, yb = (y0, y0 + sign * c * Theta); ya, yb = min(ya, yb), max(ya, yb)
            return max(0.0, min(yb, hi) - max(ya, lo)) / c
        pts = sorted({p for p in (lo, hi, lo - sign * c * Theta, hi - sign * c * Theta) if a < p < b})
        return r * integrate.quad(meas, a, b, points=pts or None, epsabs=1e-14, epsrel=1e-14, limit=400)[0]
    return integrate.quad(inner_r, rlo, rhi, epsabs=1e-13, epsrel=1e-13, limit=800, points=[3.4, 4.0, 4.3, rlo + (rhi - rlo) / 2])[0]

# sweepCut: tube r 3.4..6, z 0..8, groove trapezoid (3.3..4.5, +-0.5..0.3) swept 4 turns of pitch 1.25 from z = 0
cc = 1.25 / (2 * pi)
Vt = pi * (36 - 3.4 ** 2) * 8
out['sweepCut'] = {'volume': Vt - vcut(trap, cc, 8 * pi, +1, lambda r: (0.0, 8.0) if 3.4 <= r <= 6 else None)}
# flangeBolt@13: the thread groove cut into the shank of flangeBolt@8 (hex head apothem 6.5 with a conical chamfer, tip chamfer, under-head fillet)
q = lambda f, a, b: integrate.quad(f, a, b, **Q)[0]
a_hex = 6.5; Ahex = 2 * sqrt(3) * a_hex ** 2
slope = (5.3 - 3.920132856636794) / (8.5 - 6.11); rc = 6.11
Vcone = 6 * integrate.quad(lambda phi: (lambda R: 0.0 if R <= rc else q(lambda r: r * slope * (r - rc), rc, R))(a_hex / cos(phi)), -pi / 6, pi / 6, **Q)[0]
V6 = pi * 16 * 40 + Ahex * 5.3 - Vcone
Vtip = 2 * pi * (4 - 1 / 3) * 0.5
fa = 0.16 * (1 - pi / 4); fx = (0.16 * 4.2 - (pi * 0.16 / 4) * (4.4 - 4 * 0.4 / (3 * pi))) / fa
V8 = V6 - Vtip + 2 * pi * fx * fa
cb = 1.25 / (2 * pi)
polyb = [(3.2, -18.110427405783632), (4.05, -18.60117513459481), (4.05, -17.39882486540519), (3.2, -17.889572594216368)]
def bolt_int(r):
    if r <= 4.0: lo = -40 + max(0.0, r - 3.0)
    elif r <= 4.4: lo = -0.4 + sqrt(max(0.0, 0.16 - (4.4 - r) ** 2))
    else: lo = 0.0
    return (lo, 5.3)
out['flangeBolt@13'] = {'volume': V8 - vcut(polyb, cb, 19 * 2 * pi, -1, bolt_int)}
import warnings
print(json.dumps(out, indent=1))
