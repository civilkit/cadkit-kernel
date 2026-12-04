// SubD cage editing: pure functions on the `subd` feature's cage (no kernel, no DOM).
// The kernel converts the cage (features/subd.rs); these helpers make and edit it the way a SubD modeller
// does: primitive cages, move points, extrude faces, insert an edge loop, crease / uncrease edges.
// Every edit returns a new SubdData; the input is not changed. Point numbers may change after an edit that
// removes points (extrude); the returned data is consistent (faces, creases and corners renumbered).

export type V3 = [number, number, number];
export interface SubdCage {
  points: V3[];
  /** faces of 3+ point numbers, counter-clockwise seen from outside */
  faces: number[][];
}
/** [a, b] crease, [a, b, s] semi-sharp (s > 0) */
export type SubdCrease = [number, number] | [number, number, number];
export interface SubdData {
  cage: SubdCage;
  creases?: SubdCrease[];
  corners?: number[];
}

const add = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: V3, b: V3): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scale = (a: V3, s: number): V3 => [a[0] * s, a[1] * s, a[2] * s];
const cross = (a: V3, b: V3): V3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a: V3) => Math.hypot(a[0], a[1], a[2]);
const ekey = (a: number, b: number) => (a < b ? `${a},${b}` : `${b},${a}`);

/** Area-weighted normal of a face (Newell), not normalised. */
export function faceNormal(c: SubdCage, f: number): V3 {
  const q = c.faces[f];
  let n: V3 = [0, 0, 0];
  for (let k = 0; k < q.length; k++) {
    const a = c.points[q[k]];
    const b = c.points[q[(k + 1) % q.length]];
    n = add(n, [(a[1] - b[1]) * (a[2] + b[2]), (a[2] - b[2]) * (a[0] + b[0]), (a[0] - b[0]) * (a[1] + b[1])]);
  }
  return scale(n, 0.5);
}

export function faceCentroid(c: SubdCage, f: number): V3 {
  const q = c.faces[f];
  return scale(q.reduce<V3>((s, i) => add(s, c.points[i]), [0, 0, 0]), 1 / q.length);
}

/** Problems that stop the kernel converting the cage (empty when it is a closed, consistently oriented manifold). */
export function checkCage(c: SubdCage): string[] {
  const out: string[] = [];
  const dir = new Map<string, number>();
  const count = new Map<string, number>();
  c.faces.forEach((q, f) => {
    if (q.length < 3) out.push(`face ${f} has fewer than 3 corners`);
    if (new Set(q).size !== q.length) out.push(`face ${f} uses a point twice`);
    q.forEach((a, k) => {
      const b = q[(k + 1) % q.length];
      if (a < 0 || a >= c.points.length) out.push(`face ${f} names point ${a}, the cage has ${c.points.length}`);
      const d = `${a}>${b}`;
      if (dir.has(d)) out.push(`faces ${dir.get(d)} and ${f} run the same way along edge ${a}-${b}`);
      dir.set(d, f);
      count.set(ekey(a, b), (count.get(ekey(a, b)) ?? 0) + 1);
    });
  });
  for (const [e, n] of count) if (n !== 2) out.push(`edge ${e} has ${n} face${n === 1 ? '' : 's'} (2 needed)`);
  return out;
}

/** Every edge of the cage once, [lo, hi]. */
export function cageEdges(c: SubdCage): [number, number][] {
  const seen = new Set<string>();
  const out: [number, number][] = [];
  for (const q of c.faces)
    q.forEach((a, k) => {
      const b = q[(k + 1) % q.length];
      const key = ekey(a, b);
      if (!seen.has(key)) {
        seen.add(key);
        out.push(a < b ? [a, b] : [b, a]);
      }
    });
  return out;
}

// ---------------------------------------------------------------- primitives

/** A box cage, `n` quads along each side (n >= 1), centred on `center`. */
export function boxCage(size: V3, n: [number, number, number] = [1, 1, 1], center: V3 = [0, 0, 0]): SubdCage {
  const [nx, ny, nz] = n.map((x) => Math.max(1, Math.round(x)));
  const points: V3[] = [];
  const idx = new Map<string, number>();
  const id = (i: number, j: number, k: number) => {
    const key = `${i},${j},${k}`;
    let v = idx.get(key);
    if (v === undefined) {
      v = points.length;
      idx.set(key, v);
      points.push([center[0] + (i / nx - 0.5) * size[0], center[1] + (j / ny - 0.5) * size[1], center[2] + (k / nz - 0.5) * size[2]]);
    }
    return v;
  };
  const faces: number[][] = [];
  for (let a = 0; a < nx; a++)
    for (let b = 0; b < ny; b++) {
      faces.push([id(a, b, 0), id(a, b + 1, 0), id(a + 1, b + 1, 0), id(a + 1, b, 0)]);
      faces.push([id(a, b, nz), id(a + 1, b, nz), id(a + 1, b + 1, nz), id(a, b + 1, nz)]);
    }
  for (let a = 0; a < nx; a++)
    for (let c = 0; c < nz; c++) {
      faces.push([id(a, 0, c), id(a + 1, 0, c), id(a + 1, 0, c + 1), id(a, 0, c + 1)]);
      faces.push([id(a, ny, c), id(a, ny, c + 1), id(a + 1, ny, c + 1), id(a + 1, ny, c)]);
    }
  for (let b = 0; b < ny; b++)
    for (let c = 0; c < nz; c++) {
      faces.push([id(0, b, c), id(0, b, c + 1), id(0, b + 1, c + 1), id(0, b + 1, c)]);
      faces.push([id(nx, b, c), id(nx, b + 1, c), id(nx, b + 1, c + 1), id(nx, b, c + 1)]);
    }
  return { points, faces };
}

/**
 * A ball-like cage: a 2 x 2 x 2 box cage pushed onto a sphere, scaled so the limit surface's mean distance from
 * the centre is close to `r`. It is not a sphere: measured at three subdivision steps, the limit points lie
 * between 0.98 r and 1.02 r from the centre.
 */
export function sphereCage(r: number, center: V3 = [0, 0, 0]): SubdCage {
  const c = boxCage([2, 2, 2], [2, 2, 2]);
  // 1.1925: cage radius / mean limit radius of this cage (limit radius 0.823..0.855, mean 0.8386, of the cage radius)
  const k = 1.1925 * r;
  c.points = c.points.map((p) => add(center, scale(p, k / len(p))));
  return c;
}

/** A cylinder-like cage: `sides`-gon caps, `rings` bands, axis along z from z0 to z0 + height. */
export function cylinderCage(radius: number, height: number, sides = 8, rings = 1, center: V3 = [0, 0, 0]): SubdCage {
  const s = Math.max(3, Math.round(sides));
  const nr = Math.max(1, Math.round(rings));
  const points: V3[] = [];
  for (let j = 0; j <= nr; j++)
    for (let i = 0; i < s; i++) {
      const a = (2 * Math.PI * i) / s;
      points.push([center[0] + radius * Math.cos(a), center[1] + radius * Math.sin(a), center[2] - height / 2 + (height * j) / nr]);
    }
  const faces: number[][] = [];
  faces.push(Array.from({ length: s }, (_, i) => s - 1 - i));
  faces.push(Array.from({ length: s }, (_, i) => nr * s + i));
  for (let j = 0; j < nr; j++)
    for (let i = 0; i < s; i++) {
      const i2 = (i + 1) % s;
      faces.push([j * s + i, j * s + i2, (j + 1) * s + i2, (j + 1) * s + i]);
    }
  return { points, faces };
}

// ---------------------------------------------------------------- edits

/** Move points by `delta`. */
export function movePoints(d: SubdData, ids: number[], delta: V3): SubdData {
  const set = new Set(ids);
  return { ...d, cage: { ...d.cage, points: d.cage.points.map((p, i) => (set.has(i) ? add(p, delta) : p)) } };
}

/** Points of the given faces / edges, once each. */
export function pointsOf(d: SubdData, sel: { faces?: number[]; edges?: [number, number][]; points?: number[] }): number[] {
  const s = new Set<number>(sel.points ?? []);
  for (const f of sel.faces ?? []) for (const p of d.cage.faces[f] ?? []) s.add(p);
  for (const [a, b] of sel.edges ?? []) {
    s.add(a);
    s.add(b);
  }
  return [...s];
}

/** Drop points no face uses; renumber faces, creases and corners. */
export function compact(d: SubdData): SubdData {
  const used = new Set<number>();
  for (const q of d.cage.faces) for (const p of q) used.add(p);
  const map = new Map<number, number>();
  const points: V3[] = [];
  d.cage.points.forEach((p, i) => {
    if (used.has(i)) {
      map.set(i, points.length);
      points.push(p);
    }
  });
  const faces = d.cage.faces.map((q) => q.map((p) => map.get(p)!));
  const creases = (d.creases ?? []).filter((c) => map.has(c[0]) && map.has(c[1])).map((c) => [map.get(c[0])!, map.get(c[1])!, ...c.slice(2)] as SubdCrease);
  const corners = (d.corners ?? []).filter((c) => map.has(c)).map((c) => map.get(c)!);
  return clean({ cage: { points, faces }, creases, corners });
}

function clean(d: SubdData): SubdData {
  const out: SubdData = { cage: d.cage };
  if (d.creases && d.creases.length) out.creases = d.creases;
  if (d.corners && d.corners.length) out.corners = d.corners;
  return out;
}

/**
 * Extrude faces by `distance` along their region's mean normal (each edge-connected region of the selection
 * moves as one piece). New side quads join the region's boundary to where it was. Returns the new data and
 * the face numbers of the extruded faces (the selection to keep).
 */
export function extrudeFaces(d: SubdData, faces: number[], distance: number): { data: SubdData; faces: number[] } {
  const c = d.cage;
  const sel = new Set(faces.filter((f) => f >= 0 && f < c.faces.length));
  if (!sel.size) return { data: d, faces: [] };
  // regions: faces joined by an edge
  const edgeFaces = new Map<string, number[]>();
  c.faces.forEach((q, f) => q.forEach((a, k) => {
    const key = ekey(a, q[(k + 1) % q.length]);
    edgeFaces.set(key, [...(edgeFaces.get(key) ?? []), f]);
  }));
  const region = new Map<number, number>();
  let nreg = 0;
  for (const f of sel) {
    if (region.has(f)) continue;
    const stack = [f];
    region.set(f, nreg);
    while (stack.length) {
      const g = stack.pop()!;
      const q = c.faces[g];
      q.forEach((a, k) => {
        for (const h of edgeFaces.get(ekey(a, q[(k + 1) % q.length])) ?? []) {
          if (sel.has(h) && !region.has(h)) {
            region.set(h, nreg);
            stack.push(h);
          }
        }
      });
    }
    nreg++;
  }
  const normals: V3[] = Array.from({ length: nreg }, () => [0, 0, 0] as V3);
  for (const f of sel) normals[region.get(f)!] = add(normals[region.get(f)!], faceNormal(c, f));
  const points = c.points.slice();
  const faces2 = c.faces.map((q) => q.slice());
  const dup = new Map<string, number>(); // `${region},${point}` -> new point
  const moved = (r: number, p: number) => {
    const key = `${r},${p}`;
    let v = dup.get(key);
    if (v === undefined) {
      const n = normals[r];
      const l = len(n) || 1;
      v = points.length;
      points.push(add(c.points[p], scale(n, distance / l)));
      dup.set(key, v);
    }
    return v;
  };
  const sides: number[][] = [];
  const creases = (d.creases ?? []).slice();
  for (const f of sel) {
    const r = region.get(f)!;
    const q = c.faces[f];
    q.forEach((a, k) => {
      const b = q[(k + 1) % q.length];
      const others = (edgeFaces.get(ekey(a, b)) ?? []).filter((h) => h !== f);
      const boundary = !others.some((h) => region.get(h) === r);
      if (boundary) sides.push([a, b, moved(r, b), moved(r, a)]);
    });
    faces2[f] = q.map((p) => moved(r, p));
  }
  // creases inside or on the rim of a region move with it
  const out: SubdCrease[] = [];
  for (const cr of creases) {
    let done = false;
    for (let r = 0; r < nreg && !done; r++) {
      const a = dup.get(`${r},${cr[0]}`);
      const b = dup.get(`${r},${cr[1]}`);
      if (a !== undefined && b !== undefined) {
        out.push([a, b, ...cr.slice(2)] as SubdCrease);
        done = true;
      }
    }
    if (!done) out.push(cr);
  }
  const keep = [...sel].sort((x, y) => x - y);
  const data = compact({ cage: { points, faces: [...faces2, ...sides] }, creases: out, corners: d.corners });
  return { data, faces: keep };
}

/**
 * Insert an edge loop through the quads across `edge` (a ring of quads walked through opposite edges, both
 * ways, stopping at a non-quad or where the ring closes). `t` (0..1) places the new points along each crossed
 * edge, measured from the side of `edge[0]`'s ring. Returns the data unchanged when `edge` is not an edge.
 */
export function insertEdgeLoop(d: SubdData, edge: [number, number], t = 0.5): SubdData {
  const c = d.cage;
  const edgeFaces = new Map<string, number[]>();
  c.faces.forEach((q, f) => q.forEach((a, k) => {
    const key = ekey(a, q[(k + 1) % q.length]);
    edgeFaces.set(key, [...(edgeFaces.get(key) ?? []), f]);
  }));
  const [e0, e1] = edge;
  if (!edgeFaces.has(ekey(e0, e1))) return d;
  // crossed edges, each oriented: first point on the side of e0
  const crossed: [number, number][] = [[e0, e1]];
  const cut = new Set<number>();
  const walk = () => {
    let [a, b] = [e0, e1];
    for (;;) {
      const f = (edgeFaces.get(ekey(a, b)) ?? []).find((g) => !cut.has(g));
      if (f === undefined || c.faces[f].length !== 4) return;
      const q = c.faces[f];
      cut.add(f);
      const ia = q.indexOf(a);
      const ib = q.indexOf(b);
      const a2 = q[(ia + 1) % 4] === b ? q[(ia + 3) % 4] : q[(ia + 1) % 4];
      const b2 = q[(ib + 1) % 4] === a ? q[(ib + 3) % 4] : q[(ib + 1) % 4];
      if (ekey(a2, b2) === ekey(e0, e1)) return;
      crossed.push([a2, b2]);
      [a, b] = [a2, b2];
    }
  };
  walk();
  walk(); // the other way round (nothing left when the ring closed)
  const points = c.points.slice();
  const mid = new Map<string, number>();
  const midOf = (a: number, b: number) => {
    const key = ekey(a, b);
    let v = mid.get(key);
    if (v === undefined) {
      // t from the e0 side: find the orientation recorded in a crossed pair
      const or = crossed.find(([x, y]) => (x === a && y === b) || (x === b && y === a)) ?? [a, b];
      const [p, q] = or;
      v = points.length;
      points.push(add(c.points[p], scale(sub(c.points[q], c.points[p]), t)));
      mid.set(key, v);
    }
    return v;
  };
  const crossedKeys = new Set(crossed.map(([x, y]) => ekey(x, y)));
  const faces: number[][] = [];
  c.faces.forEach((q, f) => {
    if (!cut.has(f)) {
      // a neighbour (non-cut face) sharing a crossed edge gets the new point inserted into that edge
      const out: number[] = [];
      q.forEach((a, k) => {
        out.push(a);
        const b = q[(k + 1) % q.length];
        if (crossedKeys.has(ekey(a, b))) out.push(midOf(a, b));
      });
      faces.push(out);
      return;
    }
    // split the quad between the midpoints of its two crossed edges
    const k0 = q.findIndex((a, k) => crossedKeys.has(ekey(a, q[(k + 1) % 4])));
    const r = [0, 1, 2, 3].map((i) => q[(k0 + i) % 4]); // r0-r1 crossed, r2-r3 crossed
    const m01 = midOf(r[0], r[1]);
    const m23 = midOf(r[2], r[3]);
    faces.push([r[0], m01, m23, r[3]]);
    faces.push([m01, r[1], r[2], m23]);
  });
  // creases on a crossed edge carry over to both halves
  const creases: SubdCrease[] = [];
  for (const cr of d.creases ?? []) {
    const m = mid.get(ekey(cr[0], cr[1]));
    if (m === undefined) creases.push(cr);
    else creases.push([cr[0], m, ...cr.slice(2)] as SubdCrease, [m, cr[1], ...cr.slice(2)] as SubdCrease);
  }
  return clean({ cage: { points, faces }, creases, corners: d.corners });
}

/** Set (sharpness `s`, Infinity or undefined = crease) or clear (`s` = 0) creases on edges. */
export function setCreases(d: SubdData, edges: [number, number][], s?: number): SubdData {
  const keys = new Set(edges.map(([a, b]) => ekey(a, b)));
  const kept = (d.creases ?? []).filter((c) => !keys.has(ekey(c[0], c[1])));
  if (s === 0) return clean({ ...d, creases: kept });
  const add: SubdCrease[] = edges.map(([a, b]) => (s === undefined || !Number.isFinite(s) ? [a, b] : [a, b, s]));
  return clean({ ...d, creases: [...kept, ...add] });
}
