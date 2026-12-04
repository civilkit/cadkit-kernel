import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { boxCage, checkCage, cylinderCage, extrudeFaces, faceNormal, insertEdgeLoop, movePoints, setCreases, sphereCage, cageEdges, type SubdData } from './subd.js';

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
