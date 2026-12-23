// SubD cage editing: pure functions on the `subd` feature's cage (no kernel, no DOM).
// The kernel converts the cage (features/subd.rs); these helpers make and edit it the way a SubD modeller
// does: primitive cages, move points, extrude faces, insert an edge loop, crease / uncrease edges.
// Every edit returns a new SubdData; the input is not changed. Point numbers may change after an edit that
// removes points (extrude); the returned data is consistent (faces, creases and corners renumbered).
//
// Face ids: the kernel names a converted face `<id>.S<key>.<sub>` when the cage has `faceIds` (one stable id per cage
// face; `<id>.S<n>` by position without them). The edits that add or remove faces (extrudeFaces, insertEdgeLoop,
// splitFace, deleteFaces) carry the ids: a face that stays keeps its id, a new face gets a fresh one (`nextFaceId`, never
// given out twice), a split keeps the id on one half and records the other in `splitFrom` (which refDiff reports as
// `splitInto`). Given a cage without ids they start from the default ones (0..n-1, `withFaceIds`), so the first such edit
// of an old document renames its SubD faces once (refDiff's repair relinks the references to untouched faces).

export type V3 = [number, number, number];
export interface SubdCage {
  points: V3[];
  /** faces of 3+ point numbers, counter-clockwise seen from outside */
  faces: number[][];
  /** a stable id per face, all different (optional: absent, the faces are named by position) */
  faceIds?: number[];
  /** the next id to give out: above every id ever given (kept by the edits) */
  nextFaceId?: number;
  /** [child, parent]: face `child` was split off face `parent` (insertEdgeLoop, splitFace); read by refDiff */
  splitFrom?: [number, number][];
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

/**
 * Problems that stop the kernel converting the cage (empty when it is a consistently oriented manifold: closed, or
 * with `open: true` also open, every edge on one or two faces). A solid (`op` add / cut / newBody) needs a closed
 * cage; a sheet (`op: "surface"`) takes either.
 */
export function checkCage(c: SubdCage, opts: { open?: boolean } = {}): string[] {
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
  for (const [e, n] of count) {
    if (n === 1 && opts.open) continue;
    if (n !== 2) out.push(`edge ${e} has ${n} face${n === 1 ? '' : 's'} (${opts.open ? '1 or 2' : '2'} needed)`);
  }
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
  return clean({ cage: { ...idFields(d.cage), points, faces }, creases, corners });
}

/** The id fields of a cage (faceIds, nextFaceId, splitFrom), those present only. */
function idFields(c: SubdCage): Pick<SubdCage, 'faceIds' | 'nextFaceId' | 'splitFrom'> {
  const o: Pick<SubdCage, 'faceIds' | 'nextFaceId' | 'splitFrom'> = {};
  if (c.faceIds) o.faceIds = c.faceIds;
  if (c.nextFaceId !== undefined) o.nextFaceId = c.nextFaceId;
  if (c.splitFrom) o.splitFrom = c.splitFrom;
  return o;
}

/** The face ids of a cage: its `faceIds`, or the default ones (0..n-1). */
export function faceIdsOf(c: SubdCage): number[] {
  return c.faceIds ? c.faceIds.slice() : c.faces.map((_, i) => i);
}

/** The cage with ids: unchanged when it has `faceIds`, else the default ids 0..n-1 (the faces keep their names' cage
 *  faces; the names change scheme from `S<n>` to `S<id>.<sub>`) and `nextFaceId` n. */
export function withFaceIds(d: SubdData): SubdData {
  if (d.cage.faceIds) return d;
  return { ...d, cage: { ...d.cage, faceIds: d.cage.faces.map((_, i) => i), nextFaceId: d.cage.faces.length } };
}

/** Gives out fresh ids: above `nextFaceId`, every id in use and every id named in `splitFrom`. */
function idSource(c: SubdCage): { next: () => number; done: () => number } {
  let n = Math.max(c.nextFaceId ?? 0, ...(c.faceIds ?? c.faces.map((_, i) => i)).map((x) => x + 1), ...(c.splitFrom ?? []).flat().map((x) => x + 1), 0);
  return { next: () => n++, done: () => n };
}

/** An edit's cage: `faces` with `ids`, the next id and the splits so far plus `splits`. */
function withIds(c: SubdCage, points: V3[], faces: number[][], ids: number[], next: number, splits: [number, number][] = []): SubdCage {
  const out: SubdCage = { points, faces, faceIds: ids, nextFaceId: next };
  const sf = [...(c.splitFrom ?? []), ...splits];
  if (sf.length) out.splitFrom = sf;
  return out;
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
  const src = idSource(c);
  const ids = [...faceIdsOf(c), ...sides.map(() => src.next())];
  const data = compact({ cage: withIds(c, points, [...faces2, ...sides], ids, src.done()), creases: out, corners: d.corners });
  return { data, faces: keep };
}

/**
 * Insert an edge loop through the quads across `edge` (a ring of quads walked through opposite edges, both
 * ways, stopping at a non-quad or where the ring closes). `t` (0..1) places the new points along each crossed
 * edge, measured from the side of `edge[0]`'s ring. Returns the data unchanged when `edge` is not an edge.
 * Face ids: a split quad keeps its id on one half (the one holding the corner where its first crossed edge, in the
 * quad's corner order, starts) and the other half gets a fresh id, recorded in `splitFrom`.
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
  const oldIds = faceIdsOf(c);
  const ids: number[] = [];
  const splits: [number, number][] = [];
  const src = idSource(c);
  c.faces.forEach((q, f) => {
    if (!cut.has(f)) {
      ids.push(oldIds[f]);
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
    const fresh = src.next();
    ids.push(oldIds[f], fresh);
    splits.push([fresh, oldIds[f]]);
  });
  // creases on a crossed edge carry over to both halves
  const creases: SubdCrease[] = [];
  for (const cr of d.creases ?? []) {
    const m = mid.get(ekey(cr[0], cr[1]));
    if (m === undefined) creases.push(cr);
    else creases.push([cr[0], m, ...cr.slice(2)] as SubdCrease, [m, cr[1], ...cr.slice(2)] as SubdCrease);
  }
  return clean({ cage: withIds(c, points, faces, ids, src.done(), splits), creases, corners: d.corners });
}

/** An edit refused because of what refers to the cage: `code` and `detail` / `hint` as the kernel's `subdInvalid`. */
export class SubdEditError extends Error {
  readonly code = 'subdInvalid';
  readonly detail: string;
  readonly hint: string;
  /** the referenced cage face ids */
  readonly faces: number[];
  /** the features that refer to them */
  readonly features: string[];
  constructor(detail: string, hint: string, faces: number[] = [], features: string[] = []) {
    super(`${detail} (${hint})`);
    this.detail = detail;
    this.hint = hint;
    this.faces = faces;
    this.features = features;
  }
}

/**
 * Delete faces (by face number) from the cage; points no other face uses go, creases on edges that go are dropped. A
 * closed cage becomes open (a sheet, `op: "surface"`, until the hole is closed again). The remaining faces keep their
 * ids. `referenced` (from `subdFaceRefs`): the ids other features refer to, with the features; deleting one of them is
 * refused with a SubdEditError (the references would be lost): re-pick or remove those references first.
 */
export function deleteFaces(d: SubdData, faces: number[], opts: { referenced?: Map<number, string[]> } = {}): SubdData {
  const c = d.cage;
  const del = new Set(faces.filter((f) => f >= 0 && f < c.faces.length));
  if (!del.size) return d;
  const ids = faceIdsOf(c);
  const hit = [...del].map((f) => ids[f]).filter((id) => opts.referenced?.has(id));
  if (hit.length) {
    const by = [...new Set(hit.flatMap((id) => opts.referenced!.get(id)!))];
    throw new SubdEditError(
      `cage face${hit.length > 1 ? 's' : ''} ${hit.join(', ')} ${hit.length > 1 ? 'are' : 'is'} referenced by ${by.join(', ')}`,
      `re-pick or remove the references in ${by.join(', ')} first, or keep the face${hit.length > 1 ? 's' : ''}`,
      hit,
      by,
    );
  }
  const keep = c.faces.map((_, f) => f).filter((f) => !del.has(f));
  const kept = keep.map((f) => c.faces[f]);
  const edges = new Set<string>();
  for (const q of kept) q.forEach((a, k) => edges.add(ekey(a, q[(k + 1) % q.length])));
  const src = idSource(c);
  const cage = withIds(c, c.points, kept, keep.map((f) => ids[f]), src.done());
  return compact({ cage, creases: (d.creases ?? []).filter((cr) => edges.has(ekey(cr[0], cr[1]))), corners: d.corners });
}

/**
 * Split face `face` along a new edge between its corners `a` and `b` (point numbers, not neighbours in the face). The
 * part from `a` to `b` (in the face's order) keeps the face's id; the other gets a fresh id, recorded in `splitFrom`.
 * Returns the data unchanged when `a` or `b` is not a corner of the face or they are neighbours.
 */
export function splitFace(d: SubdData, face: number, a: number, b: number): SubdData {
  const c = d.cage;
  const q = c.faces[face];
  if (!q) return d;
  const ia = q.indexOf(a);
  const ib = q.indexOf(b);
  const n = q.length;
  if (ia < 0 || ib < 0 || ia === ib || (ia + 1) % n === ib || (ib + 1) % n === ia) return d;
  const run = (from: number, to: number) => {
    const out: number[] = [];
    for (let k = from; ; k = (k + 1) % n) {
      out.push(q[k]);
      if (k === to) return out;
    }
  };
  const ids = faceIdsOf(c);
  const src = idSource(c);
  const fresh = src.next();
  const faces = c.faces.map((x) => x.slice());
  faces[face] = run(ia, ib);
  faces.push(run(ib, ia));
  return clean({ cage: withIds(c, c.points, faces, [...ids, fresh], src.done(), [[fresh, ids[face]]]), creases: d.creases, corners: d.corners });
}

/** A SubD face name `<feature>.S<key>.<sub>` read back: `faceId` the cage face id in `key`, `mirrored` for `m<id>`
 *  (the mirror image, `symmetry`), `inner` / `wall` for the faces a `thickness` adds. Null for any other name (also
 *  `<feature>.S<n>`, a face of a cage without ids). */
export function parseSubdFaceName(name: string): { feature: string; key: string; faceId: number; sub: number; mirrored: boolean; inner: boolean; wall: boolean } | null {
  const m = /^([^.@]+)\.S((w?)(i?)(m?)(\d+)(?:e\d+)?)\.(\d+)(?:@.*)?$/.exec(name);
  if (!m) return null;
  if (m[3] && !/e\d+$/.test(m[2])) return null;
  return { feature: m[1], key: m[2], faceId: Number(m[6]), sub: Number(m[7]), mirrored: m[5] === 'm', inner: m[4] === 'i', wall: m[3] === 'w' };
}

/**
 * The cage face ids of the `subd` feature `subdId` that other features refer to (a face name `<subdId>.S<key>.<sub>`
 * anywhere in their JSON, an edge pick's faces included), with the ids of those features. For `deleteFaces`.
 */
export function subdFaceRefs(features: readonly unknown[], subdId: string): Map<number, string[]> {
  const out = new Map<number, string[]>();
  // an inserted part has its own ids: its document is not read, and `<subdId>.S..@<insert>.<k>` is a face of its subd
  const inserts = features.filter((f) => (f as { type?: unknown })?.type === 'insertPart').map((f) => `@${(f as { id?: unknown }).id}.`);
  const walk = (j: unknown, fid: string) => {
    if (typeof j === 'string') {
      const p = inserts.some((x) => j.includes(x)) ? null : parseSubdFaceName(j);
      if (p && p.feature === subdId) {
        const l = out.get(p.faceId) ?? [];
        if (!l.includes(fid)) l.push(fid);
        out.set(p.faceId, l);
      }
    } else if (Array.isArray(j)) j.forEach((x) => walk(x, fid));
    else if (j && typeof j === 'object') {
      const insert = (j as { type?: unknown }).type === 'insertPart';
      for (const [k, v] of Object.entries(j)) if (!(insert && k === 'part')) walk(v, fid);
    }
  };
  for (const f of features) {
    const id = (f as { id?: unknown })?.id;
    if (typeof id === 'string' && id !== subdId) walk(f, id);
  }
  return out;
}

/** Set (sharpness `s`, Infinity or undefined = crease) or clear (`s` = 0) creases on edges. */
export function setCreases(d: SubdData, edges: [number, number][], s?: number): SubdData {
  const keys = new Set(edges.map(([a, b]) => ekey(a, b)));
  const kept = (d.creases ?? []).filter((c) => !keys.has(ekey(c[0], c[1])));
  if (s === 0) return clean({ ...d, creases: kept });
  const add: SubdCrease[] = edges.map(([a, b]) => (s === undefined || !Number.isFinite(s) ? [a, b] : [a, b, s]));
  return clean({ ...d, creases: [...kept, ...add] });
}

// ---------------------------------------------------------------- panels: sections, symmetry, interpolation
//
// A body panel is an open sheet (`op: "surface"`): a structured grid of quads through section curves, so every inner
// point has valence 4 (no extraordinary points) and the outline's four corners are tagged. A symmetric panel holds
// one half; the kernel (and `mirrorCage` here, for previews) mirrors it in a plane.

/** A mirror plane: points within `tolerance` (default 0.001 mm) of it are the seam. */
export interface SymmetryPlane {
  origin: V3;
  normal: V3;
  tolerance?: number;
}

/** The car centre plane Y = 0 (X along the length, Z up): the kernel's default symmetry plane (`std` `xz`). */
export const CENTRE_PLANE: SymmetryPlane = { origin: [0, 0, 0], normal: [0, 1, 0] };

const dot = (a: V3, b: V3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const dist = (a: V3, b: V3) => len(sub(a, b));
const lerp = (a: V3, b: V3, t: number): V3 => add(a, scale(sub(b, a), t));

function unitNormal(p: SymmetryPlane): V3 {
  const l = len(p.normal);
  if (!(l > 0) || !Number.isFinite(l)) throw new Error('the symmetry plane has no normal');
  return scale(p.normal, 1 / l);
}

/** Signed distance of `x` from the plane (along its unit normal). */
export function planeDistance(p: SymmetryPlane, x: V3): number {
  return dot(sub(x, p.origin), unitNormal(p));
}

/** Mirror image of a point in the plane. */
export function reflect(p: SymmetryPlane, x: V3): V3 {
  const n = unitNormal(p);
  return sub(x, scale(n, 2 * dot(sub(x, p.origin), n)));
}

/**
 * `m` points along a polyline: evenly spaced by arc length (default), or evenly in the polyline's own point parameter
 * (`parameter`: point k of n at k / (n - 1)). Both ends are kept exactly.
 */
export function resample(poly: V3[], m: number, spacing: 'arcLength' | 'parameter' = 'arcLength'): V3[] {
  if (poly.length < 2) throw new Error('a section needs 2 or more points');
  if (!(m >= 2) || !Number.isInteger(m)) throw new Error(`points per section ${m}: a whole number of 2 or more`);
  const cum = [0];
  for (let i = 1; i < poly.length; i++) cum.push(cum[i - 1] + (spacing === 'parameter' ? 1 : dist(poly[i - 1], poly[i])));
  const total = cum[cum.length - 1];
  if (!(total > 0)) throw new Error('a section has zero length');
  const out: V3[] = [];
  let seg = 0;
  for (let k = 0; k < m; k++) {
    if (k === 0) { out.push(poly[0]); continue; }
    if (k === m - 1) { out.push(poly[poly.length - 1]); continue; }
    const s = (total * k) / (m - 1);
    while (seg < poly.length - 2 && cum[seg + 1] < s) seg++;
    const l = cum[seg + 1] - cum[seg];
    out.push(l > 0 ? lerp(poly[seg], poly[seg + 1], (s - cum[seg]) / l) : poly[seg]);
  }
  return out;
}

export interface SectionCageOptions {
  /** points per section (the grid's points along a section), default 7 */
  pointsPerSection?: number;
  spacing?: 'arcLength' | 'parameter';
  /** reverse the faces (the sheet's front side) */
  flip?: boolean;
  /** outline corners on this plane are not tagged (after mirroring they are inner points of the boundary) */
  symmetry?: SymmetryPlane;
  /**
   * The data being rebuilt ("Rebuild from sections"): when it has face ids they carry over, grid face k keeping the id of
   * the old face k when the grid has as many faces as before (the same sections count and points per section), every
   * face getting a fresh id otherwise (the old ones are then removed, which refDiff reports).
   */
  previous?: SubdData;
}

/**
 * A panel cage through sections (2 or more polylines, in order across the panel): each section resampled to `m`
 * points, a section reversed when its start is nearer the previous section's end, and an (n - 1) x (m - 1) grid of
 * quads; point `i * m + j` is sample j of section i. The faces' front is (along a section) x (from one section to the
 * next), or the other side with `flip`. The four outline corners are tagged (`corners`), except those on the
 * symmetry plane. The cage points are the samples: their limit surface does not pass through the sections until
 * `interpolateCage` moves them.
 */
export function sectionCage(sections: V3[][], opts: SectionCageOptions = {}): SubdData {
  const n = sections.length;
  if (n < 2) throw new Error(`${n} section${n === 1 ? '' : 's'}: 2 or more needed`);
  const m = opts.pointsPerSection ?? 7;
  const rows: V3[][] = [];
  sections.forEach((sec, i) => {
    if (sec.some((p) => p.length !== 3 || !p.every(Number.isFinite))) throw new Error(`section ${i} has a point that is not [x, y, z]`);
    let s = sec;
    if (i > 0) {
      const prev = rows[i - 1]; // the previous section as oriented (resampling keeps its ends)
      const [a, b] = [prev[0], prev[prev.length - 1]];
      const [c, d] = [s[0], s[s.length - 1]];
      if (dist(c, b) + dist(d, a) < dist(c, a) + dist(d, b)) s = s.slice().reverse();
    }
    rows.push(resample(s, m, opts.spacing));
  });
  const points = rows.flat();
  const id = (i: number, j: number) => i * m + j;
  const faces: number[][] = [];
  for (let i = 0; i < n - 1; i++)
    for (let j = 0; j < m - 1; j++) {
      const q = [id(i, j), id(i, j + 1), id(i + 1, j + 1), id(i + 1, j)];
      faces.push(opts.flip ? q.reverse() : q);
    }
  const tol = opts.symmetry?.tolerance ?? 1e-3;
  const corners = [id(0, 0), id(0, m - 1), id(n - 1, m - 1), id(n - 1, 0)].filter((c) => !opts.symmetry || Math.abs(planeDistance(opts.symmetry, points[c])) > tol);
  const prev = opts.previous?.cage;
  if (prev?.faceIds) {
    const src = idSource(prev);
    const same = prev.faces.length === faces.length;
    const ids = same ? prev.faceIds.slice() : faces.map(() => src.next());
    // a rebuild splits nothing: the splits of the old cage stay only for its faces that are still there
    return clean({ cage: withIds(same ? prev : { ...prev, splitFrom: undefined }, points, faces, ids, src.done()), corners });
  }
  return clean({ cage: { points, faces }, corners });
}

export interface Mirrored {
  data: SubdData;
  /** faces 0..halfFaces-1 are the given half, the rest their mirror images in the same order */
  halfFaces: number;
  /** points on the plane (snapped onto it, shared by both halves) */
  seam: number[];
  /** point i of the half -> its mirror image in `data` (itself on the seam) */
  map: number[];
  /** the key of each face of `data` in the kernel's face names `<id>.S<key>.<sub>`: the half's ids (`faceIdsOf`), then
   *  `m<id>` for their mirror images */
  faceKeys: string[];
}

/**
 * The whole cage of a symmetric half: the same expansion as the kernel's (`ck_geom::subd::mirror_cage`), for drawing
 * an edit before it is sent. Seam points (within the tolerance of the plane) are snapped onto it; the others get mirror
 * images numbered from `points.length` on, in order; faces are mirrored with their corners reversed; creases and
 * corners are mirrored (once on the seam). Throws, naming the points, when the half crosses the plane, a seam point is
 * not on an open edge of the half, the half touches the plane at a single point (no open edge along the plane leads to
 * it), an edge on the plane already has two faces, or a face lies in the plane.
 */
export function mirrorCage(d: SubdData, plane: SymmetryPlane): Mirrored {
  const c = d.cage;
  const n = unitNormal(plane);
  const tol = plane.tolerance ?? 1e-3;
  if (!(tol >= 0) || !Number.isFinite(tol)) throw new Error(`symmetry tolerance ${tol} (0 or more needed)`);
  const nv = c.points.length;
  const dd = c.points.map((p) => dot(sub(p, plane.origin), n));
  const seam = dd.map((x) => Math.abs(x) <= tol);
  const list = (v: number[]) => (v.length > 12 ? `${v.slice(0, 12).join(', ')} and ${v.length - 12} more` : v.join(', '));
  const pos = dd.flatMap((x, i) => (x > tol ? [i] : []));
  const neg = dd.flatMap((x, i) => (x < -tol ? [i] : []));
  if (pos.length && neg.length) throw new Error(`the half cage crosses the symmetry plane: points ${list(pos.length <= neg.length ? pos : neg)} lie on the other side of it`);
  const problems = checkCage(c, { open: true });
  if (problems.length) throw new Error(problems[0]);
  const count = new Map<string, number>();
  for (const q of c.faces) q.forEach((a, k) => count.set(ekey(a, q[(k + 1) % q.length]), (count.get(ekey(a, q[(k + 1) % q.length])) ?? 0) + 1));
  c.faces.forEach((q, i) => {
    if (q.every((p) => seam[p])) throw new Error(`face ${i} lies in the symmetry plane`);
  });
  const used = new Array<boolean>(nv).fill(false);
  const onOpen = new Array<boolean>(nv).fill(false);
  const onOpenInPlane = new Array<boolean>(nv).fill(false);
  for (const [e, k] of count) {
    const ends = e.split(',').map(Number);
    const inPlane = ends.every((x) => seam[x]);
    for (const x of ends) {
      used[x] = true;
      if (k === 1) onOpen[x] = true;
      if (k === 1 && inPlane) onOpenInPlane[x] = true;
    }
  }
  const inner = seam.flatMap((s, i) => (s && used[i] && !onOpen[i] ? [i] : []));
  if (inner.length) throw new Error(`points ${list(inner)} lie on the symmetry plane but not on an open edge of the half cage (the points on the plane must be on its open edge)`);
  const touch = seam.flatMap((s, i) => (s && used[i] && !onOpenInPlane[i] ? [i] : []));
  if (touch.length) throw new Error(`points ${list(touch)} lie on the symmetry plane, but no open edge along the plane leads to them: the half touches the plane there only, and the two halves would meet at a single point`);
  const doubled = [...count].filter(([e, k]) => k === 2 && e.split(',').every((x) => seam[Number(x)])).map(([e]) => e.replace(',', '-'));
  if (doubled.length) throw new Error(`edges ${doubled.slice(0, 12).join(', ')} lie in the symmetry plane with a face on each side already`);
  const points = c.points.map((p, i) => (seam[i] ? sub(p, scale(n, dd[i])) : p));
  const map: number[] = [];
  for (let i = 0; i < nv; i++) {
    if (seam[i]) map.push(i);
    else {
      map.push(points.length);
      points.push(sub(c.points[i], scale(n, 2 * dd[i])));
    }
  }
  const faces = [...c.faces.map((q) => q.slice()), ...c.faces.map((q) => q.map((p) => map[p]).reverse())];
  const creases: SubdCrease[] = (d.creases ?? []).slice();
  const seen = new Set(creases.map((cr) => ekey(cr[0], cr[1])));
  for (const cr of d.creases ?? []) {
    const [a, b] = [map[cr[0]], map[cr[1]]];
    if (!seen.has(ekey(a, b))) {
      seen.add(ekey(a, b));
      creases.push([a, b, ...cr.slice(2)] as SubdCrease);
    }
  }
  const corners = (d.corners ?? []).slice();
  for (const x of d.corners ?? []) if (!corners.includes(map[x])) corners.push(map[x]);
  const ids = faceIdsOf(c);
  const faceKeys = [...ids.map(String), ...ids.map((x) => `m${x}`)];
  return { data: clean({ cage: { points, faces }, creases, corners }), halfFaces: c.faces.length, seam: seam.flatMap((s, i) => (s ? [i] : [])), map, faceKeys };
}

/**
 * Limit positions of the cage points (the kernel's limit masks, all-quad cages): a smooth point of valence n
 * `(n^2 P + 4 sum E + sum F) / (n (n + 5))`, a crease or open-boundary point `(4 P + A + B) / 6`, a corner (tagged, or
 * 3 or more sharp edges) stays. Points with no closed-form mask (next to a semi-sharp edge, or a smooth point with
 * one crease ending at it) are listed in `skipped` and keep their position.
 */
export function cageLimitPoints(d: SubdData): { points: V3[]; skipped: number[] } {
  const rules = limitRules(d);
  return { points: rules.apply(d.cage.points), skipped: rules.skipped };
}

function limitRules(d: SubdData): { apply: (p: V3[]) => V3[]; skipped: number[] } {
  const c = d.cage;
  if (c.faces.some((q) => q.length !== 4)) throw new Error('the limit masks here need an all-quad cage');
  const nv = c.points.length;
  const faceCount = new Map<string, number>();
  for (const q of c.faces) q.forEach((a, k) => faceCount.set(ekey(a, q[(k + 1) % 4]), (faceCount.get(ekey(a, q[(k + 1) % 4])) ?? 0) + 1));
  const sharpness = new Map<string, number>();
  for (const cr of d.creases ?? []) sharpness.set(ekey(cr[0], cr[1]), cr.length > 2 && Number.isFinite((cr as number[])[2]) ? (cr as number[])[2] : Infinity);
  const nbrs: number[][] = Array.from({ length: nv }, () => []);
  const sharpNbrs: number[][] = Array.from({ length: nv }, () => []);
  const semi = new Array<boolean>(nv).fill(false);
  for (const [e, k] of faceCount) {
    const [a, b] = e.split(',').map(Number);
    nbrs[a].push(b);
    nbrs[b].push(a);
    const s = k === 1 ? Infinity : (sharpness.get(e) ?? 0);
    if (s > 0) {
      sharpNbrs[a].push(b);
      sharpNbrs[b].push(a);
      if (s !== Infinity) semi[a] = semi[b] = true;
    }
  }
  const diag: number[][] = Array.from({ length: nv }, () => []);
  for (const q of c.faces) q.forEach((v, k) => diag[v].push(q[(k + 2) % 4]));
  const corner = new Set(d.corners ?? []);
  const kind: ('smooth' | 'crease' | 'corner' | 'skip')[] = [];
  const skipped: number[] = [];
  for (let v = 0; v < nv; v++) {
    const ns = sharpNbrs[v].length;
    let k: 'smooth' | 'crease' | 'corner' | 'skip' = corner.has(v) || ns >= 3 ? 'corner' : ns === 2 ? 'crease' : ns === 0 ? 'smooth' : 'skip';
    if (semi[v] && k !== 'corner') k = 'skip';
    if (nbrs[v].length === 0) k = 'corner';
    kind.push(k);
    if (k === 'skip') skipped.push(v);
  }
  const apply = (p: V3[]): V3[] =>
    p.map((x, v) => {
      switch (kind[v]) {
        case 'smooth': {
          const n = nbrs[v].length;
          let s = scale(x, n * n);
          for (const e of nbrs[v]) s = add(s, scale(p[e], 4));
          for (const f of diag[v]) s = add(s, p[f]);
          return scale(s, 1 / (n * (n + 5)));
        }
        case 'crease': {
          const [a, b] = sharpNbrs[v];
          return scale(add(scale(x, 4), add(p[a], p[b])), 1 / 6);
        }
        default:
          return x;
      }
    });
  return { apply, skipped };
}

export interface InterpolateOptions {
  /** the cage is one half: interpolate the whole (mirrored) cage, return the half */
  symmetry?: SymmetryPlane;
  /** stop when every limit point is this close to its target, mm (default 1e-6) */
  tolerance?: number;
  maxIterations?: number;
}

/**
 * Move the cage points so that their limit points are `targets` (default: the points themselves, so the limit
 * surface passes through the given points): P += target - limit(P), repeated (the limit masks average, so this
 * contracts: by at most 8/9 per step on a regular grid). Returns the residual (largest |limit - target|, mm) and the
 * steps used; points without a closed-form mask (`skipped`) keep their position and are not counted. With `symmetry`
 * the whole cage is solved (seam points are inner points there) and the half returned, seam points kept on the plane.
 */
export function interpolateCage(d: SubdData, targets?: V3[], opts: InterpolateOptions = {}): { data: SubdData; residual: number; iterations: number; skipped: number[] } {
  const nv = d.cage.points.length;
  const want = targets ?? d.cage.points;
  if (want.length !== nv) throw new Error(`${want.length} targets for ${nv} points`);
  let work = d;
  let goal = want;
  let mir: Mirrored | undefined;
  if (opts.symmetry) {
    mir = mirrorCage(d, opts.symmetry);
    work = mir.data;
    const g: V3[] = work.cage.points.slice();
    const n = unitNormal(opts.symmetry);
    want.forEach((t, i) => {
      if (mir!.map[i] === i) g[i] = sub(t, scale(n, planeDistance(opts.symmetry!, t)));
      else {
        g[i] = t;
        g[mir!.map[i]] = reflect(opts.symmetry!, t);
      }
    });
    goal = g;
  }
  const rules = limitRules(work);
  const skip = new Set(rules.skipped);
  const tol = opts.tolerance ?? 1e-6;
  const maxIt = opts.maxIterations ?? 2000;
  let p = work.cage.points.slice();
  let residual = Infinity;
  let it = 0;
  for (; ; it++) {
    const l = rules.apply(p);
    residual = 0;
    const r = l.map((x, v) => {
      if (skip.has(v)) return [0, 0, 0] as V3;
      const e = sub(goal[v], x);
      residual = Math.max(residual, len(e));
      return e;
    });
    if (residual <= tol || it >= maxIt) break;
    p = p.map((x, v) => add(x, r[v]));
  }
  let points = p;
  let skipped = rules.skipped;
  if (mir) {
    const n = unitNormal(opts.symmetry!);
    points = p.slice(0, nv).map((x, i) => (mir!.map[i] === i ? sub(x, scale(n, planeDistance(opts.symmetry!, x))) : x));
    skipped = skipped.filter((v) => v < nv);
  }
  return { data: { ...d, cage: { ...d.cage, points } }, residual, iterations: it, skipped };
}

function closestOnTriangle(p: V3, a: V3, b: V3, c: V3): V3 {
  // Ericson, Real-Time Collision Detection 5.1.5
  const ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
  const d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return a;
  const bp = sub(p, b);
  const d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return b;
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return add(a, scale(ab, d1 / (d1 - d3)));
  const cp = sub(p, c);
  const d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return c;
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return add(a, scale(ac, d2 / (d2 - d6)));
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) return add(b, scale(sub(c, b), (d4 - d3) / (d4 - d3 + (d5 - d6))));
  const den = 1 / (va + vb + vc);
  return add(a, add(scale(ab, vb * den), scale(ac, vc * den)));
}

/**
 * Largest distance from the points to a triangle mesh (`positions` flat x,y,z; `indices` flat triangles), e.g. the
 * kernel's `subdMesh` of a panel: how far the section curves are from the surface between the cage points. The mesh is
 * a chordal approximation of the limit surface, so the number includes its own chord error; brute force (fine for
 * a few hundred points and meshes of up to about 10^5 triangles).
 */
export function maxDistanceToMesh(points: V3[], mesh: { positions: ArrayLike<number>; indices: ArrayLike<number> }): { max: number; worst: number } {
  const P = mesh.positions, I = mesh.indices;
  const at = (k: number): V3 => [P[3 * k], P[3 * k + 1], P[3 * k + 2]];
  let max = 0, worst = -1;
  points.forEach((p, pi) => {
    let best = Infinity;
    for (let t = 0; t + 2 < I.length; t += 3) {
      const q = closestOnTriangle(p, at(I[t]), at(I[t + 1]), at(I[t + 2]));
      const dd = dist(p, q);
      if (dd < best) best = dd;
    }
    if (best > max) {
      max = best;
      worst = pi;
    }
  });
  return { max, worst };
}
