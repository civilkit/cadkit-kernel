import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { boxCage, checkCage, cylinderCage, extrudeFaces, faceNormal, insertEdgeLoop, movePoints, setCreases, sphereCage, cageEdges, sectionCage, interpolateCage, mirrorCage, cageLimitPoints, resample, maxDistanceToMesh, CENTRE_PLANE, type SubdData, type V3 } from './subd.js';
import * as subdModule from './subd.js';
import { deleteFaces, splitFace, withFaceIds, faceIdsOf, parseSubdFaceName, subdFaceRefs, SubdEditError } from './subd.js';
import { existsSync, readFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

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

describe('subd face ids', () => {
  const box = (): SubdData => ({ cage: boxCage([2, 2, 2], [2, 2, 2]) });
  const unique = (ids: number[]) => new Set(ids).size === ids.length;

  it('default ids are the face positions; edits that keep the faces keep no ids', () => {
    const d = box();
    assert.deepEqual(faceIdsOf(d.cage), d.cage.faces.map((_, i) => i));
    const w = withFaceIds(d);
    assert.deepEqual(w.cage.faceIds, d.cage.faces.map((_, i) => i));
    assert.equal(w.cage.nextFaceId, d.cage.faces.length);
    assert.equal(withFaceIds(w), w);
    // move / crease / interpolate: no ids added to a cage without them, kept on one with them
    assert.equal(movePoints(d, [0], [1, 0, 0]).cage.faceIds, undefined);
    assert.equal(setCreases(d, [[0, 1]]).cage.faceIds, undefined);
    assert.deepEqual(movePoints(w, [0], [1, 0, 0]).cage.faceIds, w.cage.faceIds);
    assert.deepEqual(setCreases(w, [[0, 1]]).cage.faceIds, w.cage.faceIds);
  });

  it('an edge loop keeps each split quad id on one half and gives the other a fresh id, in splitFrom', () => {
    const d = withFaceIds(box());
    const n = d.cage.faces.length;
    const r = insertEdgeLoop(d, cageEdges(d.cage)[0]);
    const ids = r.cage.faceIds!;
    assert.equal(ids.length, r.cage.faces.length);
    assert.ok(unique(ids));
    const added = r.cage.faces.length - n;
    assert.ok(added > 0);
    // every old id is still there, the new ones are n, n+1, .. and each is split off an old one
    for (let i = 0; i < n; i++) assert.ok(ids.includes(i), `id ${i}`);
    assert.deepEqual(ids.filter((x) => x >= n).sort((a, b) => a - b), Array.from({ length: added }, (_, k) => n + k));
    assert.equal(r.cage.splitFrom!.length, added);
    for (const [child, parent] of r.cage.splitFrom!) assert.ok(child >= n && parent < n);
    assert.equal(r.cage.nextFaceId, n + added);
    // an untouched face keeps its id and its corners
    const cut = new Set(r.cage.splitFrom!.map(([, p]) => p));
    for (let f = 0; f < n; f++) {
      if (cut.has(f)) continue;
      const g = ids.indexOf(f);
      assert.ok(d.cage.faces[f].every((p) => r.cage.faces[g].includes(p)), `face ${f}`);
    }
    // a cage without ids starts from the default ones
    const r0 = insertEdgeLoop(box(), cageEdges(d.cage)[0]);
    assert.deepEqual(r0.cage.faceIds, ids);
  });

  it('extrude keeps the extruded faces ids; the side quads get fresh ones', () => {
    const d = withFaceIds(box());
    const n = d.cage.faces.length;
    const top = d.cage.faces.map((q, i) => (q.every((p) => d.cage.points[p][2] > 0) ? i : -1)).filter((i) => i >= 0);
    const r = extrudeFaces(d, top, 1);
    const ids = r.data.cage.faceIds!;
    assert.ok(unique(ids));
    assert.deepEqual(ids.slice(0, n), d.cage.faceIds);
    assert.deepEqual(ids.slice(n), Array.from({ length: r.data.cage.faces.length - n }, (_, k) => n + k));
    assert.equal(r.data.cage.splitFrom, undefined);
  });

  it('delete removes the ids and never gives one out again; a referenced face is refused', () => {
    const d = withFaceIds(box());
    const n = d.cage.faces.length;
    const last = n - 1;
    const r = deleteFaces(d, [last, 0]);
    assert.equal(r.cage.faces.length, n - 2);
    assert.deepEqual(r.cage.faceIds, d.cage.faceIds!.slice(1, last));
    assert.deepEqual(checkCage(r.cage, { open: true }), []);
    assert.ok(checkCage(r.cage).length > 0, 'open now');
    // the next face made gets n, not the deleted last id
    const e = extrudeFaces(r, [0], 1).data;
    assert.ok(!e.cage.faceIds!.includes(last) && !e.cage.faceIds!.includes(0));
    assert.ok(e.cage.faceIds!.includes(n));
    // referenced: refused with the kernel's subdInvalid shape
    const features = [{ type: 'subd', id: 'F2' }, { type: 'deleteFace', id: 'F3', faces: ['F2.S5.1'] }, { type: 'fillet', id: 'F4', edges: [{ faces: ['F2.Sm5.0', 'F1.C0'], at: [0, 0, 0] }] }];
    const refs = subdFaceRefs(features, 'F2');
    assert.deepEqual([...refs], [[5, ['F3', 'F4']]]);
    assert.throws(() => deleteFaces(d, [5], { referenced: refs }), (e: unknown) => e instanceof SubdEditError && e.code === 'subdInvalid' && e.faces[0] === 5 && e.features.join() === 'F3,F4' && /re-pick/.test(e.hint));
    assert.equal(deleteFaces(d, [4], { referenced: refs }).cage.faces.length, n - 1);
  });

  it('splitFace keeps the id on the part from a to b', () => {
    const d = withFaceIds({ cage: boxCage([2, 2, 2]) });
    const q = d.cage.faces[3];
    const r = splitFace(d, 3, q[0], q[2]);
    assert.deepEqual(r.cage.faces[3], [q[0], q[1], q[2]]);
    assert.deepEqual(r.cage.faces[6], [q[2], q[3], q[0]]);
    assert.deepEqual(r.cage.faceIds, [0, 1, 2, 3, 4, 5, 6]);
    assert.deepEqual(r.cage.splitFrom, [[6, 3]]);
    assert.deepEqual(checkCage(r.cage), []);
    assert.equal(splitFace(d, 3, q[0], q[1]), d, 'neighbours: unchanged');
  });

  it('mirrored faces are m<id>; names read back', () => {
    const half = withFaceIds(sectionCage([[[0, 0, 0], [0, 10, 0], [0, 20, 1]], [[10, 0, 0], [10, 10, 0], [10, 20, 1]]], { pointsPerSection: 3, symmetry: CENTRE_PLANE }));
    const m = mirrorCage(half, CENTRE_PLANE);
    assert.deepEqual(m.faceKeys, ['0', '1', 'm0', 'm1']);
    assert.deepEqual(parseSubdFaceName('F2.Sm7.3'), { feature: 'F2', key: 'm7', faceId: 7, sub: 3, mirrored: true, inner: false, wall: false });
    assert.deepEqual(parseSubdFaceName('F2.Swim7e2.0@F9.1'), { feature: 'F2', key: 'wim7e2', faceId: 7, sub: 0, mirrored: true, inner: true, wall: true });
    for (const n of ['F2.S14', 'F1.S.e2', 'F2.S7', 'F2.Sw7.0']) assert.equal(parseSubdFaceName(n), null, n);
  });

  it('a rebuild from sections carries the ids when the grid is the same size', () => {
    const sec = (x: number, k: number) => Array.from({ length: k }, (_, i) => [x, 10 * i, 0] as V3);
    const a = withFaceIds(sectionCage([sec(0, 4), sec(10, 4), sec(20, 4)], { pointsPerSection: 4 }));
    const del = deleteFaces(a, [0]);
    const same = sectionCage([sec(0, 4), sec(12, 4), sec(20, 4)], { pointsPerSection: 4, previous: a });
    assert.deepEqual(same.cage.faceIds, a.cage.faceIds);
    // a different grid: all fresh ids, above every id given before
    const other = sectionCage([sec(0, 4), sec(10, 4), sec(20, 4), sec(30, 4)], { pointsPerSection: 4, previous: del });
    assert.deepEqual(other.cage.faceIds, Array.from({ length: 9 }, (_, k) => 6 + k));
    assert.equal(sectionCage([sec(0, 4), sec(10, 4)], { pointsPerSection: 4 }).cage.faceIds, undefined);
  });

  it('the kernel fixtures are what the helpers make (tools/subd/names_fixtures.mjs)', async () => {
    // the repo root: above this file (packages/part-model/src, or the build's dist/part-model/src), else above the cwd
    const up = (from: string) => {
      let dir = from;
      while (!existsSync(path.join(dir, 'tools/subd/names_fixtures.mjs')) && path.dirname(dir) !== dir) dir = path.dirname(dir);
      return dir;
    };
    let dir = up(path.dirname(fileURLToPath(import.meta.url)));
    if (!existsSync(path.join(dir, 'tools/subd/names_fixtures.mjs'))) dir = up(process.cwd());
    const gen = await import(pathToFileURL(path.join(dir, 'tools/subd/names_fixtures.mjs')).href);
    assert.equal(readFileSync(gen.FIXTURE, 'utf8'), gen.text(gen.build(subdModule)), 'run node --experimental-strip-types tools/subd/names_fixtures.mjs --write');
  });
});

describe('subdFaceRefs in an assembly', () => {
  it('does not read an inserted part, which has its own ids', () => {
    const features = [
      { type: 'insertPart', id: 'F3', part: { features: [{ type: 'sketch', id: 'F4', plane: 'F2.S1.0' }] } },
      { type: 'mate', id: 'F5', a: 'F2.S1.0@F3.1', b: 'F2.S2.0' },
    ];
    assert.deepEqual([...subdFaceRefs(features, 'F2')], [[2, ['F5']]]);
  });
});
