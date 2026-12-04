#!/usr/bin/env python3
"""SubD (Catmull-Clark) to B-spline B-rep spike.

Cage -> L Catmull-Clark steps (DeRose crease rules) -> one bicubic patch per quad:
  * regular quad (4 smooth valence-4 corners, no crease in its 1-ring): the exact uniform
    bicubic B-spline of its 16 one-ring points, converted to Bezier form;
  * any other quad: boundary cubics shared per edge (exact when a regular quad owns the edge,
    else least-squares fitted to limit points with the limit end points fixed), interior
    points least-squares fitted to limit points. G0 by construction (shared edge curves).
Deviation is measured against limit points at dyadic parameters on a finer level than the
fit used, so it is not judged on the fitting samples.

usage: python3 subd_spike.py [cube|blob|torus|all] [--level L] [--step out.step]
"""
import sys, math, time
import numpy as np

INF = float('inf')

# ---------------------------------------------------------------- mesh

class Mesh:
    def __init__(self, V, F, sharp=None, corners=()):
        self.V = np.asarray(V, float)
        self.F = [list(f) for f in F]
        self.sharp = dict(sharp or {})      # (a,b) a<b -> sharpness (INF = crease)
        self.corners = set(corners)
        self.build()

    def build(self):
        self.edge_faces = {}
        self.vfaces = [[] for _ in range(len(self.V))]
        self.vnbrs = [set() for _ in range(len(self.V))]
        self.dir_face = {}
        for fi, f in enumerate(self.F):
            n = len(f)
            for k in range(n):
                a, b = f[k], f[(k + 1) % n]
                self.edge_faces.setdefault(ek(a, b), []).append(fi)
                self.dir_face[(a, b)] = fi
                self.vfaces[a].append(fi)
                self.vnbrs[a].add(b); self.vnbrs[b].add(a)
        for e, fs in self.edge_faces.items():
            if len(fs) == 1:
                self.sharp[e] = INF        # open boundary = crease
            elif len(fs) > 2:
                raise ValueError(f'non-manifold edge {e}')

    def s(self, a, b):
        return self.sharp.get(ek(a, b), 0.0)

    def vtag(self, v):
        """smooth | crease | corner, and the average sharpness of its sharp edges."""
        if v in self.corners:
            return 'corner', INF
        ss = [self.s(v, w) for w in self.vnbrs[v] if self.s(v, w) > 0]
        if len(ss) < 2:
            return 'smooth', 0.0
        if len(ss) == 2:
            return 'crease', sum(ss) / 2
        return 'corner', sum(ss) / len(ss)


def ek(a, b):
    return (a, b) if a < b else (b, a)


def subdivide(m):
    """One Catmull-Clark step. Returns (new mesh, children) where children[fi] = list of
    (child face index, corner k of the parent) in parent corner order."""
    V = m.V
    nv = len(V)
    fp = np.array([V[f].mean(axis=0) for f in m.F])
    edges = list(m.edge_faces.keys())
    eidx = {e: i for i, e in enumerate(edges)}
    ep = np.zeros((len(edges), 3))
    for i, (a, b) in enumerate(edges):
        mid = (V[a] + V[b]) / 2
        s = m.s(a, b)
        fs = m.edge_faces[(a, b)]
        if s >= 1 or len(fs) == 1:
            ep[i] = mid
        else:
            sm = (V[a] + V[b] + fp[fs[0]] + fp[fs[1]]) / 4
            ep[i] = sm if s <= 0 else (1 - s) * sm + s * mid
    vp = np.zeros_like(V)
    for v in range(nv):
        tag, avg = m.vtag(v)
        nb = list(m.vnbrs[v])
        n = len(nb)
        if n == 0:
            vp[v] = V[v]; continue
        if tag == 'corner':
            sharp = V[v]
        elif tag == 'crease':
            cs = [w for w in nb if m.s(v, w) > 0]
            sharp = (6 * V[v] + V[cs[0]] + V[cs[1]]) / 8
        if tag == 'smooth' or avg < 1:
            if len(m.vfaces[v]) != n:   # boundary vertex can't be smooth; treat as crease
                cs = [w for w in nb if len(m.edge_faces[ek(v, w)]) == 1]
                vp[v] = (6 * V[v] + V[cs[0]] + V[cs[1]]) / 8
                continue
            Q = fp[m.vfaces[v]].mean(axis=0)
            R = np.mean([(V[v] + V[w]) / 2 for w in nb], axis=0)
            smooth = (Q + 2 * R + (n - 3) * V[v]) / n
            vp[v] = smooth if tag == 'smooth' else (1 - avg) * smooth + avg * sharp
        else:
            vp[v] = sharp
    NV = np.vstack([vp, ep, fp])
    E0, F0 = nv, nv + len(edges)
    NF, children = [], []
    sharp = {}
    for fi, f in enumerate(m.F):
        n = len(f)
        ch = []
        for k in range(n):
            a, b, p = f[k], f[(k + 1) % n], f[k - 1]
            ch.append((len(NF), k))
            NF.append([a, E0 + eidx[ek(a, b)], F0 + fi, E0 + eidx[ek(p, a)]])
        children.append(ch)
    for (a, b), s in m.sharp.items():
        if s > 0:
            ns = s if s == INF else max(s - 1, 0)
            if ns > 0:
                e = E0 + eidx[(a, b)]
                sharp[ek(a, e)] = ns; sharp[ek(b, e)] = ns
    nm = Mesh(NV, NF, sharp, m.corners)
    return nm, children


def limit_points(m):
    """Limit positions of every vertex of an all-quad mesh whose semi-sharp edges have decayed."""
    V = m.V
    L = np.zeros_like(V)
    for v in range(len(V)):
        tag, _ = m.vtag(v)
        nb = list(m.vnbrs[v])
        if tag == 'corner':
            L[v] = V[v]
        elif tag == 'crease':
            cs = [w for w in nb if m.s(v, w) > 0]
            L[v] = (4 * V[v] + V[cs[0]] + V[cs[1]]) / 6
        else:
            n = len(nb)
            e = sum(V[w] for w in nb)
            d = np.zeros(3)
            for fi in m.vfaces[v]:
                f = m.F[fi]
                k = f.index(v)
                d += V[f[(k + 2) % 4]]
            L[v] = (n * n * V[v] + 4 * e + d) / (n * (n + 5))
    return L

# ---------------------------------------------------------------- patches

BS2BZ = np.array([[1, 4, 1, 0], [0, 4, 2, 0], [0, 2, 4, 0], [0, 1, 4, 1]], float) / 6


def bern(t):
    s = 1 - t
    return np.array([s ** 3, 3 * s * s * t, 3 * s * t * t, t ** 3])


def dbern(t):
    s = 1 - t
    return np.array([-3 * s * s, 3 * s * s - 6 * s * t, 6 * s * t - 3 * t * t, 3 * t * t])


def eval_patch(P, u, v):
    return np.einsum('i,j,ijk->k', bern(u), bern(v), P)


def regular_grid(m, fi):
    """16 one-ring indices g[i][j] (i along corner0->corner1) or None if the quad is not regular."""
    f = m.F[fi]
    for v in f:
        if m.vtag(v)[0] != 'smooth' or len(m.vnbrs[v]) != 4 or len(m.vfaces[v]) != 4:
            return None
    coord = {f[0]: (1, 1), f[1]: (2, 1), f[2]: (2, 2), f[3]: (1, 2)}
    done = {fi}
    frontier = [fi]
    for _ in range(2):
        nxt = []
        for g in frontier:
            q = m.F[g]
            for k in range(4):
                a, b = q[k], q[(k + 1) % 4]
                h = m.dir_face.get((b, a))
                if h is None or h in done:
                    continue
                if not (a in coord and b in coord):
                    continue
                r = m.F[h]
                j = r.index(b)                 # r = [b, a, p, q] rotated
                rr = r[j:] + r[:j]
                c, d = q[(k + 2) % 4], q[(k + 3) % 4]
                ca, cb, cc, cd = (np.array(coord[x]) for x in (a, b, c, d))
                for x, cx in ((rr[2], 2 * ca - cd), (rr[3], 2 * cb - cc)):
                    t = tuple(int(z) for z in cx)
                    if x in coord and coord[x] != t:
                        return None
                    coord[x] = t
                done.add(h); nxt.append(h)
        frontier = nxt
    g = [[None] * 4 for _ in range(4)]
    for x, (i, j) in coord.items():
        if 0 <= i < 4 and 0 <= j < 4:
            if g[i][j] is not None and g[i][j] != x:
                return None
            g[i][j] = x
    if any(g[i][j] is None for i in range(4) for j in range(4)):
        return None
    # no sharp edge may touch the 3x3 grid of quads (crease rules differ there)
    for i in range(4):
        for j in range(4):
            for di, dj in ((1, 0), (0, 1)):
                if i + di < 4 and j + dj < 4 and m.s(g[i][j], g[i + di][j + dj]) > 0:
                    return None
    return g


class Hierarchy:
    """Base quad mesh (level L) plus k finer levels for limit sampling."""

    def __init__(self, base, k):
        self.levels = [base]
        self.children = []
        m = base
        for _ in range(k):
            m, ch = subdivide(m)
            self.levels.append(m); self.children.append(ch)
        self.lim = limit_points(self.levels[-1])
        self.k = k

    def grid(self, fi, depth=None):
        """(2^d+1)^2 limit points over quad fi of the base level, [i][j] = (u=i/2^d, v=j/2^d)."""
        d = self.k if depth is None else depth
        n = 2 ** d
        out = np.zeros((n + 1, n + 1, 3))
        corner_uv = [(0, 0), (n, 0), (n, n), (0, n)]

        def rec(level, face, cuv):
            if level == d:
                f = self.levels[d].F[face]
                for k in range(4):
                    out[cuv[k][0], cuv[k][1]] = self.lim_at[d][f[k]]
                return
            for child, k in self.children[level][face]:
                P = [np.array(c) for c in cuv]
                c = P[k]; nx = P[(k + 1) % 4]; pv = P[k - 1]
                ctr = (P[0] + P[2]) // 2
                sub = [c, (c + nx) // 2, ctr, (c + pv) // 2]
                rec(level + 1, child, [tuple(s) for s in sub])

        rec(0, fi, corner_uv)
        return out


def lim_levels(h):
    h.lim_at = {}
    for d in range(h.k + 1):
        h.lim_at[d] = limit_points(h.levels[d])


def fit_curve(pts, p0, p3):
    """Cubic Bezier through p0, p3 fitting samples at uniform t (least squares on the 2 inner points)."""
    n = len(pts)
    t = np.linspace(0, 1, n)
    B = np.array([bern(x) for x in t])
    rhs = pts - np.outer(B[:, 0], p0) - np.outer(B[:, 3], p3)
    A = B[:, 1:3]
    X, *_ = np.linalg.lstsq(A, rhs, rcond=None)
    return np.array([p0, X[0], X[1], p3])


def build_patches(h, fit_depth):
    m = h.levels[0]
    lim0 = h.lim_at[0]
    nq = len(m.F)
    patches = [None] * nq
    regular = [False] * nq
    for fi in range(nq):
        g = regular_grid(m, fi)
        if g is not None:
            G = np.array([[m.V[g[i][j]] for j in range(4)] for i in range(4)])
            patches[fi] = np.einsum('ai,bj,ijk->abk', BS2BZ, BS2BZ, G)
            regular[fi] = True
    # shared edge curves, keyed (a,b) a<b, stored oriented a->b
    ecurve = {}
    for fi in range(nq):
        if not regular[fi]:
            continue
        f, P = m.F[fi], patches[fi]
        rows = [P[:, 0], P[3, :], P[::-1, 3], P[0, ::-1]]   # edges c0c1, c1c2, c2c3, c3c0
        for k in range(4):
            a, b = f[k], f[(k + 1) % 4]
            ecurve[ek(a, b)] = rows[k] if a < b else rows[k][::-1]
    stride = 2 ** (h.k - fit_depth)
    for fi in range(nq):
        if regular[fi]:
            continue
        f = m.F[fi]
        S = h.grid(fi)[::stride, ::stride]
        n = S.shape[0] - 1
        bnd = [S[:, 0], S[n, :], S[::-1, n], S[0, ::-1]]
        P = np.zeros((4, 4, 3))
        for k in range(4):
            a, b = f[k], f[(k + 1) % 4]
            e = ek(a, b)
            if e not in ecurve:
                c = fit_curve(bnd[k], lim0[a], lim0[b])
                ecurve[e] = c if a < b else c[::-1]
            c = ecurve[e] if a < b else ecurve[e][::-1]
            if k == 0: P[:, 0] = c
            elif k == 1: P[3, :] = c
            elif k == 2: P[::-1, 3] = c
            else: P[0, ::-1] = c
        # interior: least squares on interior samples, boundary fixed
        t = np.linspace(0, 1, n + 1)
        Bt = np.array([bern(x) for x in t])
        rows, rhs = [], []
        for i in range(1, n):
            for j in range(1, n):
                w = np.outer(Bt[i], Bt[j])
                fixed = sum(w[a, b] * P[a, b] for a in range(4) for b in range(4) if a in (0, 3) or b in (0, 3))
                rows.append([w[1, 1], w[1, 2], w[2, 1], w[2, 2]])
                rhs.append(S[i, j] - fixed)
        X, *_ = np.linalg.lstsq(np.array(rows), np.array(rhs), rcond=None)
        P[1, 1], P[1, 2], P[2, 1], P[2, 2] = X
        patches[fi] = P
    return patches, regular

# ---------------------------------------------------------------- measures

GL = np.polynomial.legendre.leggauss(8)


def patch_volume(P):
    xs, ws = (GL[0] + 1) / 2, GL[1] / 2
    v = 0.0
    for u, wu in zip(xs, ws):
        for t, wt in zip(xs, ws):
            S = eval_patch(P, u, t)
            Su = np.einsum('i,j,ijk->k', dbern(u), bern(t), P)
            Sv = np.einsum('i,j,ijk->k', bern(u), dbern(t), P)
            v += wu * wt * S.dot(np.cross(Su, Sv))
    return v / 3


def poly_volume(V, F):
    vol = 0.0
    for f in F:
        for k in range(1, len(f) - 1):
            vol += np.dot(V[f[0]], np.cross(V[f[k]], V[f[k + 1]])) / 6
    return vol


def deviation(h, patches, depth):
    """max |patch(u,v) - limit(u,v)| over dyadic samples at `depth`, per kind."""
    worst = [0.0, 0.0]
    for fi, P in enumerate(patches):
        S = h.grid(fi, depth)
        n = S.shape[0] - 1
        t = np.linspace(0, 1, n + 1)
        Bt = np.array([bern(x) for x in t])
        E = np.einsum('ai,bj,ijk->abk', Bt, Bt, P)
        d = np.linalg.norm(E - S, axis=2).max()
        kind = 0 if h.regular[fi] else 1
        worst[kind] = max(worst[kind], d)
    return worst


def normal_jump(m, patches):
    """max angle (deg) between patch normals across shared edges, sampled at 5 points."""
    def nrm(P, u, v):
        Su = np.einsum('i,j,ijk->k', dbern(u), bern(v), P)
        Sv = np.einsum('i,j,ijk->k', bern(u), dbern(v), P)
        n = np.cross(Su, Sv)
        return n / (np.linalg.norm(n) + 1e-300)
    # map edge -> (face, k)
    where = {}
    for fi, f in enumerate(m.F):
        for k in range(4):
            where.setdefault(ek(f[k], f[(k + 1) % 4]), []).append((fi, k))
    def uv(k, s):   # edge k of quad, param s from corner k to k+1
        return [(s, 0), (1, s), (1 - s, 1), (0, 1 - s)][k]
    worst, worst_smooth = 0.0, 0.0
    for e, lst in where.items():
        if len(lst) != 2:
            continue
        (f1, k1), (f2, k2) = lst
        for s in (0.1, 0.3, 0.5, 0.7, 0.9):
            n1 = nrm(patches[f1], *uv(k1, s))
            n2 = nrm(patches[f2], *uv(k2, 1 - s))
            ang = math.degrees(math.acos(max(-1, min(1, n1.dot(n2)))))
            worst = max(worst, ang)
            if m.s(*e) == 0:
                worst_smooth = max(worst_smooth, ang)
    return worst_smooth

# ---------------------------------------------------------------- STEP

def write_step(path, m, patches):
    ents = []
    def add(s):
        ents.append(s); return len(ents)
    def pt(p):
        return add(f"CARTESIAN_POINT('',({p[0]:.12g},{p[1]:.12g},{p[2]:.12g}))")
    vid = {}
    lim = {}
    for fi, f in enumerate(m.F):
        P = patches[fi]
        cs = [P[0, 0], P[3, 0], P[3, 3], P[0, 3]]
        for k in range(4):
            lim.setdefault(f[k], cs[k])
    for v, p in lim.items():
        vid[v] = add(f"VERTEX_POINT('',#{pt(p)})")
    eid = {}
    for fi, f in enumerate(m.F):
        P = patches[fi]
        rows = [P[:, 0], P[3, :], P[::-1, 3], P[0, ::-1]]
        for k in range(4):
            a, b = f[k], f[(k + 1) % 4]
            if ek(a, b) in eid:
                continue
            c = rows[k] if a < b else rows[k][::-1]
            cps = ','.join(f'#{pt(x)}' for x in c)
            cur = add(f"B_SPLINE_CURVE_WITH_KNOTS('',3,({cps}),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.)")
            lo, hi = ek(a, b)
            eid[ek(a, b)] = add(f"EDGE_CURVE('',#{vid[lo]},#{vid[hi]},#{cur},.T.)")
    faces = []
    for fi, f in enumerate(m.F):
        P = patches[fi]
        rows = ','.join('(' + ','.join(f'#{pt(P[i, j])}' for j in range(4)) + ')' for i in range(4))
        srf = add(f"B_SPLINE_SURFACE_WITH_KNOTS('',3,3,({rows}),.UNSPECIFIED.,.F.,.F.,.F.,(4,4),(4,4),(0.,1.),(0.,1.),.UNSPECIFIED.)")
        oes = []
        for k in range(4):
            a, b = f[k], f[(k + 1) % 4]
            oes.append(add(f"ORIENTED_EDGE('',*,*,#{eid[ek(a, b)]},{'.T.' if a < b else '.F.'})"))
        loop = add(f"EDGE_LOOP('',({','.join(f'#{x}' for x in oes)}))")
        bnd = add(f"FACE_OUTER_BOUND('',#{loop},.T.)")
        faces.append(add(f"ADVANCED_FACE('',(#{bnd}),#{srf},.T.)"))
    shell = add(f"CLOSED_SHELL('',({','.join(f'#{x}' for x in faces)}))")
    solid = add(f"MANIFOLD_SOLID_BREP('subd',#{shell})")
    o = pt((0, 0, 0))
    ax = add(f"AXIS2_PLACEMENT_3D('',#{o},$,$)")
    unc = add("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#%d,'distance_accuracy_value','')" % (len(ents) + 2))
    lu = add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))")
    au = add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))")
    su = add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())")
    ctx = add(f"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{lu},#{au},#{su}))REPRESENTATION_CONTEXT('',''))")
    add(f"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{ax},#{solid}),#{ctx})")
    with open(path, 'w') as fh:
        fh.write("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('subd','',(''),(''),'','','');\n"
                 "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n")
        for i, s in enumerate(ents, 1):
            fh.write(f"#{i}={s};\n")
        fh.write("ENDSEC;\nEND-ISO-10303-21;\n")

# ---------------------------------------------------------------- cages

def cube_cage(size=20.0):
    h = size / 2
    V = [(x, y, z) for z in (-h, h) for y in (-h, h) for x in (-h, h)]
    F = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]]
    return Mesh(V, F)


def creased_cube_cage(size=20.0):
    m = cube_cage(size)
    sharp = {e: INF for e in m.edge_faces if abs(m.V[e[0]][2] - size / 2) < 1e-9 and abs(m.V[e[1]][2] - size / 2) < 1e-9}
    return Mesh(m.V, m.F, sharp)


def blob_cage():
    """Lumpy closed cage: a 3x3x3-subdivided box with displaced points (many EV kinds after the step)."""
    pts, idx = [], {}
    n = 3
    def vid(i, j, k):
        key = (i, j, k)
        if key not in idx:
            x, y, z = (np.array([i, j, k], float) / n - 0.5) * 30
            r = 1 + 0.25 * math.sin(i * 1.7 + j * 0.9) * math.cos(k * 1.3)
            idx[key] = len(pts); pts.append((x * r, y * r * 0.8, z * 1.2))
        return idx[key]
    F = []
    for a in range(n):
        for b in range(n):
            F.append([vid(a, b, 0), vid(a, b + 1, 0), vid(a + 1, b + 1, 0), vid(a + 1, b, 0)])
            F.append([vid(a, b, n), vid(a + 1, b, n), vid(a + 1, b + 1, n), vid(a, b + 1, n)])
            F.append([vid(a, 0, b), vid(a + 1, 0, b), vid(a + 1, 0, b + 1), vid(a, 0, b + 1)])
            F.append([vid(a, n, b), vid(a, n, b + 1), vid(a + 1, n, b + 1), vid(a + 1, n, b)])
            F.append([vid(0, a, b), vid(0, a, b + 1), vid(0, a + 1, b + 1), vid(0, a + 1, b)])
            F.append([vid(n, a, b), vid(n, a + 1, b), vid(n, a + 1, b + 1), vid(n, a, b + 1)])
    return Mesh(pts, F)


def torus_cage(R=20.0, r=7.0, nu=8, nv=6):
    V, F = [], []
    for i in range(nu):
        a = 2 * math.pi * i / nu
        for j in range(nv):
            b = 2 * math.pi * j / nv
            V.append(((R + r * math.cos(b)) * math.cos(a), (R + r * math.cos(b)) * math.sin(a), r * math.sin(b)))
    for i in range(nu):
        for j in range(nv):
            a, b = i * nv + j, ((i + 1) % nu) * nv + j
            c, d = ((i + 1) % nu) * nv + (j + 1) % nv, i * nv + (j + 1) % nv
            F.append([a, b, c, d])
    return Mesh(V, F)


def ngon_cage():
    """Pentagonal prism: two 5-gons (valence-5 EV face points) and valence-3 corners."""
    V, F = [], []
    for z in (-8, 8):
        for i in range(5):
            a = 2 * math.pi * i / 5
            V.append((15 * math.cos(a), 15 * math.sin(a), z))
    F.append([4, 3, 2, 1, 0]); F.append([5, 6, 7, 8, 9])
    for i in range(5):
        j = (i + 1) % 5
        F.append([i, j, j + 5, i + 5])
    return Mesh(V, F)


CAGES = {'cube': cube_cage, 'creased_cube': creased_cube_cage, 'blob': blob_cage, 'torus': torus_cage, 'ngon': ngon_cage}


def run(name, level=2, k=3, step=None):
    t0 = time.time()
    m = CAGES[name]()
    for _ in range(level):
        m, _ = subdivide(m)
    h = Hierarchy(m, k + 1)
    lim_levels(h)
    patches, regular = build_patches(h, k)
    h.regular = regular
    t1 = time.time()
    dev = deviation(h, patches, k + 1)
    vol = sum(patch_volume(P) for P in patches)
    fine = h.levels[-1]
    v1 = poly_volume(h.lim_at[h.k], fine.F)
    v0 = poly_volume(h.lim_at[h.k - 1], h.levels[h.k - 1].F)
    vlim = v1 + (v1 - v0) / 3        # Richardson, O(h^2)
    diag = np.linalg.norm(m.V.max(0) - m.V.min(0))
    jump = normal_jump(m, patches)
    if step:
        write_step(step, m, patches)
    print(f"{name:13s} L={level} patches={len(patches):5d} regular={sum(regular):5d} "
          f"dev_regular={dev[0]:.2e} dev_ev={dev[1]:.2e} mm (diag {diag:.1f}) "
          f"vol={vol:.4f} limit_est={vlim:.4f} rel={abs(vol - vlim) / abs(vlim):.1e} "
          f"G1_jump_smooth={jump:.2f}deg build={t1 - t0:.1f}s")


if __name__ == '__main__':
    args = sys.argv[1:]
    level = int(args[args.index('--level') + 1]) if '--level' in args else 2
    step = args[args.index('--step') + 1] if '--step' in args else None
    names = [a for a in args if a in CAGES or a == 'all'] or ['all']
    if names == ['all']:
        names = list(CAGES)
    for nm in names:
        run(nm, level, step=step.replace('.step', f'_{nm}.step') if step and len(names) > 1 else step)
