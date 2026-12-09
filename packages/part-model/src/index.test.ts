import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { emptyPart, isSketchFeature, type Feature, type ExtrudeOp } from './index.js';
import type { CircularPatternFeature, CurvePatternFeature, LinearPatternFeature, RevolveFeature, SweepFeature, LoftFeature } from './features.js';

describe('part-model', () => {
  it('emptyPart returns the v1 envelope', () => {
    assert.deepEqual(emptyPart('X', 'aluminium'), {
      format: 'ck-part',
      version: 1,
      bodyRules: 2,
      name: 'X',
      features: [],
      seq: 1,
      rollback: null,
      material: 'aluminium',
      counters: {},
    });
  });

  it('isSketchFeature narrows on type', () => {
    const sk = { type: 'sketch', id: 'F1' } as Feature;
    const ex = { type: 'extrude', id: 'F2' } as Feature;
    assert.equal(isSketchFeature(sk), true);
    assert.equal(isSketchFeature(ex), false);
    if (isSketchFeature(sk)) assert.equal(sk.id, 'F1');
  });
});

describe('feature inventory', () => {
  it('covers every wire type the kernel dispatches on', async () => {
    const { FEATURE_TYPES } = await import('./features.js');
    const dispatch = ['sphere', 'sketch', 'sketch3d', 'extrude', 'revolve', 'sweep', 'loft', 'fillet', 'chamfer', 'draft', 'shell', 'hole', 'helix', 'rib', 'lip', 'lpattern', 'cpattern', 'mirror', 'trimSurface', 'surfacePlanar', 'surfaceRevolve', 'knit', 'fill', 'insertPart', 'mate', 'plane', 'deleteBody', 'combine', 'importStep', 'repairPart', 'cellGrid', 'sweepBody', 'offsetBody', 'box', 'matchSurface', 'hingeLine', 'foldCheck'];
    for (const t of dispatch) assert.ok((FEATURE_TYPES as readonly string[]).includes(t), t);
    assert.equal(FEATURE_TYPES.length, 85);
  });
});

describe('pattern skip list', () => {
  it('lpattern, cpattern and curvepattern take skip: copy numbers from 1', () => {
    const l: LinearPatternFeature = { type: 'lpattern', id: 'F5', seeds: ['F4'], dir: { kind: 'axis', axis: 'x' }, spacing: 15, count: 5, skip: [2] };
    const c: CircularPatternFeature = { type: 'cpattern', id: 'F6', seeds: ['F4'], axis: { kind: 'axis', axis: 'z' }, count: 6, skip: [1, 4] };
    const v: CurvePatternFeature = { type: 'curvepattern', id: 'F7', seeds: ['F4'], path: { kind: 'sketch', id: 'F3' }, count: 4, spacing: 20, skip: [3] };
    for (const f of [l, c, v]) {
      const back = JSON.parse(JSON.stringify(f)) as { skip?: number[] };
      assert.deepEqual(back.skip, f.skip);
      assert.ok(back.skip!.every((k) => Number.isInteger(k) && k >= 1));
    }
  });
});

describe('feature operations', () => {
  it('extrude, revolve, sweep and loft take op intersect', () => {
    const ops: ExtrudeOp[] = ['add', 'cut', 'newBody', 'intersect'];
    const rev: RevolveFeature['op'] = 'intersect';
    const sw: SweepFeature['op'] = 'intersect';
    const lo: LoftFeature['op'] = 'intersect';
    assert.deepEqual([...ops, rev, sw, lo].filter((o) => o === 'intersect').length, 4);
    const ex = { type: 'extrude', id: 'F2', op: 'intersect', sketch: 'F1', end: 'blind', depth: 5 } as Feature;
    assert.equal((ex as { op: string }).op, 'intersect');
  });
});
