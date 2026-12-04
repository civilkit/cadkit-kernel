import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { boxCage, checkCage, cylinderCage, extrudeFaces, faceNormal, insertEdgeLoop, movePoints, setCreases, sphereCage, cageEdges, sectionCage, interpolateCage, mirrorCage, cageLimitPoints, resample, maxDistanceToMesh, CENTRE_PLANE, type SubdData, type V3 } from './subd.js';

const euler = (d: SubdData) => d.cage.points.length - cageEdges(d.cage).length + d.cage.faces.length;

describe('subd cages', () => {
  it('primitives are closed oriented manifolds', () => {
    for (const c of [boxCage([10, 20, 30]), boxCage([10, 10, 10], [2, 3, 4]), sphereCage(5), cylinderCage(5, 10, 6, 2)]) {
      assert.deepEqual(checkCage(c), []);
      assert.equal(euler({ cage: c }), 2);
    }
    // outward: the top face of a box points +z
    const b = boxCage([2, 2, 2]);
    const top = b.faces.findIndex((q) => q.every((p) => b.points[p][2] > 0));
    assert.ok(faceNormal(b, top)[2] > 0);
  });

  it('extrude keeps the cage closed and moves the faces out', () => {
    const d: SubdData = { cage: boxCage([2, 2, 2]) };
    const top = d.cage.faces.findIndex((q) => q.every((p) => d.cage.points[p][2] > 0));
    const r = extrudeFaces(d, [top], 3);
    assert.deepEqual(checkCage(r.data.cage), []);
    assert.equal(r.data.cage.faces.length, 10);
    assert.equal(r.data.cage.points.length, 12);
    assert.ok(r.data.cage.faces[r.faces[0]].every((p) => Math.abs(r.data.cage.points[p][2] - 4) < 1e-12));
    // two adjacent faces extrude as one region: 6 + 6 side quads... 2 faces + 6 rim edges
    const g: SubdData = { cage: boxCage([2, 2, 2], [2, 1, 1]) };
    const tops = g.cage.faces.map((q, i) => (q.every((p) => g.cage.points[p][2] > 0) ? i : -1)).filter((i) => i >= 0);
    const r2 = extrudeFaces(g, tops, 1);
    assert.deepEqual(checkCage(r2.data.cage), []);
    assert.equal(r2.data.cage.faces.length, g.cage.faces.length + 6);
  });

  it('an edge loop splits the ring of quads and keeps creases', () => {
    const c = boxCage([2, 2, 2]);
    const e = cageEdges(c)[0];
    const d = setCreases({ cage: c }, cageEdges(c).filter(([a, b]) => c.points[a][2] > 0 && c.points[b][2] > 0));
    const r = insertEdgeLoop(d, e);
    assert.deepEqual(checkCage(r.cage), []);
    assert.equal(r.cage.faces.length, 10);
    assert.equal(r.cage.points.length, 12);
    assert.equal(euler(r), 2);
    // the loop crosses 2 of the 4 top edges: each crossed crease becomes two
    assert.equal(r.creases!.length, 6);
  });

  it('move and crease edits', () => {
    const d: SubdData = { cage: boxCage([2, 2, 2]) };
    const m = movePoints(d, [0], [1, 0, 0]);
    assert.deepEqual(m.cage.points[0], [0, -1, -1]);
    assert.deepEqual(d.cage.points[0], [-1, -1, -1]);
    const s = setCreases(d, [[0, 1]], 2);
    assert.deepEqual(s.creases, [[0, 1, 2]]);
    assert.equal(setCreases(s, [[1, 0]], 0).creases, undefined);
  });
});

// a crowned section across the car at station x: y from y0 to y1, dense polyline (point i at y0 + (y1 - y0) i / k)
const arc = (x: number, y0: number, y1: number, k: number): V3[] =>
  Array.from({ length: k + 1 }, (_, i) => {
    const y = y0 + ((y1 - y0) * i) / k;
    return [x, y, 400 - 40 * (y / 300) ** 2 - 25 * ((x - 500) / 500) ** 2] as V3;
  });
const d3 = (a: V3, b: V3) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
const key = (p: V3) => p.map((x) => (Math.abs(x) < 5e-7 ? 0 : x).toFixed(6)).join(',');

describe('subd panels', () => {
  it('checkCage allows open edges only when asked', () => {
    const d = sectionCage([arc(0, -300, 300, 60), arc(500, -300, 300, 60)], { pointsPerSection: 3 });
    assert.ok(checkCage(d.cage).length > 0);
    assert.deepEqual(checkCage(d.cage, { open: true }), []);
    // still refuses three faces on an edge
    const bad = { points: d.cage.points, faces: [...d.cage.faces, d.cage.faces[0].slice().reverse(), d.cage.faces[0]] };
    assert.ok(checkCage(bad, { open: true }).some((m) => m.includes('same way') || m.includes('3 faces')));
  });

  it('resample keeps the ends and spaces by arc length', () => {
    const r = resample([[0, 0, 0], [1, 0, 0], [1, 3, 0]], 5);
    assert.deepEqual(r[0], [0, 0, 0]);
    assert.deepEqual(r[4], [1, 3, 0]);
    assert.ok(d3(r[1], [1, 0, 0]) < 1e-12); // 1 of 4 along a length of 4
    const q = resample([[0, 0, 0], [1, 0, 0], [1, 3, 0]], 3, 'parameter');
    assert.deepEqual(q[1], [1, 0, 0]);
  });

  it('sectionCage makes an all-quad grid with the outline corners tagged', () => {
    const secs = [arc(0, -300, 300, 60), arc(333, 300, -300, 60), arc(667, -300, 300, 60), arc(1000, -300, 300, 60)];
    const d = sectionCage(secs, { pointsPerSection: 7 });
    assert.equal(d.cage.faces.length, 6 * 3);
    assert.equal(d.cage.points.length, 28);
    assert.deepEqual(checkCage(d.cage, { open: true }), []);
    assert.equal(d.corners!.length, 4);
    // the reversed second section was turned round: point 7 starts at y = -300 like point 0
    assert.ok(Math.abs(d.cage.points[7][1] + 300) < 1e-9);
    // every inner point has valence 4
    const val = new Map<number, number>();
    for (const [a, b] of cageEdges(d.cage)) {
      val.set(a, (val.get(a) ?? 0) + 1);
      val.set(b, (val.get(b) ?? 0) + 1);
    }
    for (let i = 1; i < 3; i++) for (let j = 1; j < 6; j++) assert.equal(val.get(i * 7 + j), 4);
    // the front is along the section x across: +y x +x = -z here; flip turns it
    assert.ok(faceNormal(d.cage, 0)[2] < 0);
    assert.ok(faceNormal(sectionCage(secs, { flip: true }).cage, 0)[2] > 0);
  });

  it('interpolateCage puts the limit points on the section points', () => {
    const d = sectionCage([arc(0, -300, 300, 60), arc(333, -300, 300, 60), arc(667, -300, 300, 60), arc(1000, -300, 300, 60)]);
    const before = cageLimitPoints(d).points;
    const shrink = Math.max(...before.map((p, i) => d3(p, d.cage.points[i])));
    const r = interpolateCage(d);
    assert.ok(r.residual <= 1e-6, `residual ${r.residual}`);
    assert.deepEqual(r.skipped, []);
    const after = cageLimitPoints(r.data).points;
    const worst = Math.max(...after.map((p, i) => d3(p, d.cage.points[i])));
    assert.ok(worst <= 1e-6, `${worst}`);
    assert.ok(shrink > 0.5, `the plain cage's limit surface is off the sections (${shrink} mm)`);
    console.log(`interpolateCage: ${r.iterations} steps, residual ${r.residual.toExponential(2)} mm (the plain cage was up to ${shrink.toFixed(3)} mm off)`);
  });

  it('mirrorCage of the half equals the full grid, and the symmetric interpolation the full one', () => {
    const xs = [0, 333, 667, 1000];
    const full = sectionCage(xs.map((x) => arc(x, -300, 300, 60)), { pointsPerSection: 7 });
    const half = sectionCage(xs.map((x) => arc(x, 0, 300, 30)), { pointsPerSection: 4, symmetry: CENTRE_PLANE });
    assert.equal(half.corners!.length, 2);
    const m = mirrorCage(half, CENTRE_PLANE);
    assert.equal(m.halfFaces, 9);
    assert.equal(m.seam.length, 4);
    assert.deepEqual(checkCage(m.data.cage, { open: true }), []);
    assert.deepEqual(new Set(m.data.cage.points.map(key)), new Set(full.cage.points.map(key)));
    assert.equal(m.data.corners!.length, 4);
    const a = interpolateCage(full);
    const b = interpolateCage(half, undefined, { symmetry: CENTRE_PLANE });
    assert.ok(b.residual <= 1e-6);
    const byKey = new Map(full.cage.points.map((p, i) => [key(p), a.data.cage.points[i]]));
    const worst = Math.max(...half.cage.points.map((p, i) => d3(byKey.get(key(p))!, b.data.cage.points[i])));
    assert.ok(worst < 1e-5, `${worst}`);
    for (const s of m.seam) assert.ok(Math.abs(b.data.cage.points[s][1]) < 1e-12);
  });

  it('mirrorCage refusals name the points', () => {
    const half = sectionCage([arc(0, 0, 300, 30), arc(500, 0, 300, 30)], { pointsPerSection: 4 });
    assert.throws(() => mirrorCage(half, { origin: [0, 150, 0], normal: [0, 1, 0] }), /crosses the symmetry plane/);
    const moved: SubdData = { ...half, cage: { ...half.cage, points: half.cage.points.map((p, i) => (i === 1 ? [p[0], 0, p[2]] : p)) } };
    // point 1 is on the open edge of the first section: allowed; inner points need a grid of 3 sections
    assert.doesNotThrow(() => mirrorCage(moved, CENTRE_PLANE));
    const three = sectionCage([arc(0, 0, 300, 30), arc(250, 0, 300, 30), arc(500, 0, 300, 30)], { pointsPerSection: 4 });
    const inner: SubdData = { ...three, cage: { ...three.cage, points: three.cage.points.map((p, i) => (i === 5 ? [p[0], 0, p[2]] : p)) } };
    assert.throws(() => mirrorCage(inner, CENTRE_PLANE), /points 5 lie on the symmetry plane/);
    assert.throws(() => mirrorCage(half, { origin: [0, 0, 0], normal: [0, 0, 0] }), /no normal/);
    // the half touches the plane at one point: section 1 lifted off it, so point 0 has no open edge along the plane
    const lifted: SubdData = { ...half, cage: { ...half.cage, points: half.cage.points.map((p, i) => (i === 4 ? [p[0], 10, p[2]] : p)) } };
    assert.throws(() => mirrorCage(lifted, CENTRE_PLANE), /points 0 lie on the symmetry plane, but no open edge/);
  });

  it('maxDistanceToMesh', () => {
    const mesh = { positions: [0, 0, 0, 10, 0, 0, 0, 10, 0], indices: [0, 1, 2] };
    const r = maxDistanceToMesh([[1, 1, 2], [20, 0, 0], [1, 1, 0]], mesh);
    assert.equal(r.worst, 1);
    assert.ok(Math.abs(r.max - 10) < 1e-12);
  });
});
