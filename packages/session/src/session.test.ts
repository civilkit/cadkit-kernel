import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { existsSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Session, checkOp, checkFoldOpts, foldIssuesOf, referencers, checkBatch, refCheckNeeded, hasNameRefs, isCosmeticOp } from './session.js';
import { defaultWasmPath as wasmPath } from '../../kernel-client/src/worker.js';
import type { KernelReply } from '../../kernel-client/src/protocol.js';
import { emptyPart } from '../../part-model/src/index.js';
import type { KernelTransport } from '../../driver/src/verify.js';

const cleanBody = {
  faces: [{ id: 'F2.C0' }, { id: 'F2.S.e1' }],
  edges: [{ key: 'k1' }],
  box: { min: [0, 0, 0], max: [100, 60, 10] },
};

function fake(opts?: { errors?: Array<[string, { code: string; params: Record<string, unknown> }]> }): KernelTransport {
  return {
    async request(msg: Record<string, unknown>): Promise<KernelReply> {
      if (msg.type === 'regen') return { ok: true, result: { errors: opts?.errors ?? [], body: cleanBody } };
      if (msg.type === 'massProps') return { ok: true, result: { volume: 100, bodies: [{ volume: 100 }] } };
      if (msg.type === 'refDiff') return { ok: true, result: { warnings: [] } };
      if (msg.type === 'validate') return { ok: true, result: { ok: true, issues: [] } };
      if (msg.type === 'check') return { ok: true, result: { ok: true, passed: 1, failed: 0, results: [] } };
      throw new Error('unexpected ' + (msg.type as string));
    },
  };
}

function plateDoc() {
  return {
    ...emptyPart('P'),
    features: [
      { type: 'sketch', name: 'S', id: 'F1', plane: { kind: 'std', id: 'front' }, points: [], entities: [], constraints: [] },
      { type: 'extrude', op: 'add', sketch: 'F1', end: 'blind', depth: 10, id: 'F2' },
    ],
    seq: 3,
  } as ReturnType<typeof emptyPart>;
}

describe('session ops (pure)', () => {
  it('a batch reads add and move positions off the document as the earlier ops leave it', () => {
    const doc = { ...emptyPart(), features: [{ id: 'F1', type: 'sketch' }, { id: 'F2', type: 'extrude', sketch: 'F1' }] } as never;
    const add = (index: number) => ({ op: 'add', index, feature: { type: 'extrude', sketch: 'F1' } }) as never;
    assert.equal(checkBatch(doc, [add(2), add(3), add(4)]), null);
    assert.equal(checkBatch(doc, [{ op: 'remove', id: 'F2' } as never, add(1), add(2)]), null);
    assert.match(checkBatch(doc, [add(2), add(4)]) ?? '', /index 4 out of range/);
    assert.match(checkBatch(doc, [{ op: 'remove', id: 'F2' } as never, add(2)]) ?? '', /index 2 out of range/);
    assert.equal(checkBatch(doc, [add(2), { op: 'move', id: 'F2', to: 2 } as never]), null);
    assert.match(checkBatch(doc, [{ op: 'remove', id: 'F2' } as never, { op: 'move', id: 'F1', to: 1 } as never]) ?? '', /out of range/);
    assert.match(checkBatch(doc, [{ op: 'remove', id: 'F2' } as never, { op: 'move', id: 'F2', to: 0 } as never]) ?? '', /unknown feature F2/);
  });

  it('add assigns the next F-id; unknown types rejected', async () => {
    const s = new Session(plateDoc(), fake(), 't', 'tag');
    const r = await s.edit([{ op: 'add', feature: { type: 'fillet', radius: 1, edges: [] } }], 'round it');
    assert.equal(r.ok, true);
    assert.equal(r.record?.id, 'edit-1');
    assert.equal(r.record?.author, 't');
    assert.equal(r.record?.reason, 'round it');
    assert.equal(s.document.features.at(-1)?.id, 'F3');
    const bad = await s.edit([{ op: 'add', feature: { type: 'nope' } }]);
    assert.equal(bad.ok, false);
    assert.match(bad.schemaError ?? '', /unknown feature type/);
    assert.equal(s.document.features.length, 3);
  });

  it('set / move / replace work; id and type are protected', async () => {
    const s = new Session(plateDoc(), fake(), 't', 'tag');
    assert.equal((await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 5 }])).ok, true);
    assert.equal((s.document.features[1] as { depth: number }).depth, 5);
    assert.match((await s.edit([{ op: 'set', id: 'F9', path: 'depth', value: 5 }])).schemaError ?? '', /unknown feature/);
    assert.match((await s.edit([{ op: 'set', id: 'F2', path: 'id', value: 'F9' }])).schemaError ?? '', /cannot set/);
    assert.match((await s.edit([{ op: 'move', id: 'F2', to: 0 }])).schemaError ?? '', /referencing later feature F1/);
    assert.match((await s.edit([{ op: 'move', id: 'F2', to: 9 }])).schemaError ?? '', /out of range/);
    assert.equal((await s.edit([{ op: 'replace', id: 'F2', feature: { type: 'fillet', radius: 2, edges: [] } }])).ok, true);
    assert.equal(s.document.features[1].id, 'F2');
    assert.equal(s.document.features[1].type, 'fillet');
  });

  it('remove refuses referenced features without cascade', async () => {
    const s = new Session(plateDoc(), fake(), 't', 'tag');
    assert.deepEqual(referencers(s.document, 'F1'), ['F2']);
    const r = await s.edit([{ op: 'remove', id: 'F1' }]);
    assert.equal(r.ok, false);
    assert.match(r.schemaError ?? '', /still referenced by F2/);
    const c = await s.edit([{ op: 'remove', id: 'F1', cascade: true }], 'drop base');
    assert.equal(c.ok, true);
    assert.deepEqual(s.document.features.map((f) => f.id), []);
    assert.equal(s.history().length, 1);
  });

  it('remove with detach keeps referencing features in place', async () => {
    const s = new Session(plateDoc(), fake(), 't', 'tag');
    const r = await s.edit([
      { op: 'set', id: 'F2', path: 'frozenFrame', value: { o: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } },
      { op: 'remove', id: 'F1', detach: true },
    ], 'detach base');
    assert.equal(r.ok, true);
    assert.deepEqual(s.document.features.map((f) => f.id), ['F2']);
  });

  it('failed batches leave the document unchanged (atomic)', async () => {
    const s = new Session(plateDoc(), fake({ errors: [['F3', { code: 'filletChamfer', params: {} }]] }), 't', 'tag');
    const before = JSON.stringify(s.document);
    const r = await s.edit([{ op: 'add', feature: { type: 'fillet', radius: 99, edges: [] } }]);
    assert.equal(r.ok, false);
    assert.equal(r.record, null);
    assert.equal(r.hints?.[0].feature, 'F3');
    assert.equal(JSON.stringify(s.document), before);
    assert.equal(s.history().length, 0);
  });

  it('undo reverts the last N batches', async () => {
    const s = new Session(plateDoc(), fake(), 't', 'tag');
    await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 5 }], 'thin');
    await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 2 }], 'thinner');
    assert.equal((s.document.features[1] as { depth: number }).depth, 2);
    const u = await s.undo(2);
    assert.deepEqual(u.records.map((r) => r.reason), ['thin', 'thinner']);
    assert.equal(u.resynced, true);
    assert.equal((s.document.features[1] as { depth: number }).depth, 10);
    assert.equal(s.history().length, 0);
  });

  it('checkOp covers the guards', () => {
    const doc = plateDoc();
    assert.match(checkOp(doc, { op: 'add', feature: { type: 'x' } }) ?? '', /unknown feature type/);
    assert.match(checkOp(doc, { op: 'add', feature: { type: 'fillet', id: 'F2' } }) ?? '', /already exists/);
    assert.match(checkOp(doc, { op: 'remove', id: 'F9' }) ?? '', /unknown feature/);
    assert.match(checkOp(doc, { op: 'replace', id: 'F2', feature: { type: 'x' } }) ?? '', /unknown feature type/);
  });

  it('preview forwards opts.upTo to the regen request, and omits opts when absent', async () => {
    const seen: Array<Record<string, unknown>> = [];
    const kernel: KernelTransport = {
      async request(msg: Record<string, unknown>) {
        seen.push(msg);
        if (msg.type === 'regen') return { ok: true, result: { errors: [], body: cleanBody } };
        throw new Error('unexpected ' + String(msg.type));
      },
    };
    const s = new Session(plateDoc(), kernel, 't');
    await s.preview([], { upTo: 1 });
    const regen = seen.find((m) => m.type === 'regen');
    assert.deepEqual(regen?.opts, { upTo: 1 });

    seen.length = 0;
    await s.preview([]);
    const bare = seen.find((m) => m.type === 'regen');
    assert.equal(bare !== undefined && 'opts' in bare, false);
  });

  it('bodyForView shows a sketch-only part, and still returns null for an empty document', async () => {
    const frame = { o: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
    const withSketch = { async request(msg: Record<string, unknown>) { if (msg.type === 'regen') return { ok: true, result: { errors: [], body: null, sketches: [['F1', { frame, sketch: { type: 'sketch', id: 'F1' } }]] } }; throw new Error('unexpected'); } } as KernelTransport;
    const empty = { async request(msg: Record<string, unknown>) { if (msg.type === 'regen') return { ok: true, result: { errors: [], body: null } }; throw new Error('unexpected'); } } as KernelTransport;
    const v = await new Session(plateDoc(), withSketch, 't').bodyForView();
    assert.ok(v, 'a sketch-only part has a view');
    assert.equal(v!.mesh.positions.length, 0);
    assert.equal(v!.sketches.length, 1);
    assert.equal(await new Session(plateDoc(), empty, 't').bodyForView(), null);
  });

  it('a preview with no solid yet still returns its sketches', async () => {
    const frame = { o: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
    const kernel: KernelTransport = {
      async request(msg: Record<string, unknown>) {
        if (msg.type === 'regen') return { ok: true, result: { errors: [], body: null, sketches: [['F1', { frame, sketch: { type: 'sketch', id: 'F1' } }]] } };
        throw new Error('unexpected ' + String(msg.type));
      },
    };
    const s = new Session(plateDoc(), kernel, 't');
    const r = await s.preview([], { upTo: 1 });
    assert.equal(r.ok, true);
    assert.equal(r.body, null);
    assert.equal(r.sketches?.length, 1);
    assert.equal(r.sketches?.[0].id, 'F1');
  });

  it('a preview with no solid returns the curves, planes and sketches as bodyForView does once committed (layers)', async () => {
    const frame = { o: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
    const reply = {
      errors: [], body: null,
      sketches: [['F1', { frame, sketch: { type: 'sketch', id: 'F1' } }]],
      curves: [['F2', { pts: [[4, 0, 0], [0, 4, 1], [-4, 0, 2]] }]],
      planes: [['F3', { o: [0, 0, 10], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] }]],
      markers: [{ kind: 'm' }],
    };
    const kernel: KernelTransport = {
      async request(msg: Record<string, unknown>) {
        if (msg.type === 'regen') return { ok: true, result: reply };
        throw new Error('unexpected ' + String(msg.type));
      },
    };
    const s = new Session(plateDoc(), kernel, 't');
    const r = await s.preview([{ op: 'set', id: 'F2', path: 'depth', value: 3 }]);
    assert.equal(r.ok, true);
    assert.equal(r.body, null, 'no solid: body stays null');
    assert.deepEqual(r.curves, [{ id: 'F2', pts: [[4, 0, 0], [0, 4, 1], [-4, 0, 2]] }]);
    assert.deepEqual(r.planes, [{ id: 'F3', frame: { o: [0, 0, 10], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } }]);
    assert.deepEqual(r.markers, [{ kind: 'm' }]);
    assert.equal(r.sketches?.[0].id, 'F1');
    assert.ok(r.layers, 'layers carries the view');
    assert.equal(r.layers.mesh.positions.length, 0);
    assert.deepEqual(r.layers.mesh.faceIds, []);
    assert.deepEqual(r.layers.edges, []);
    assert.deepEqual(r.layers.box, { min: [0, 0, 0], max: [0, 0, 0] });
    assert.deepEqual(r.layers.curves, r.curves);
    assert.deepEqual(r.layers.planes, r.planes);
    assert.deepEqual(r.layers.sketches, r.sketches);
    // the same shape bodyForView gives for the committed document
    const v = await s.bodyForView();
    assert.ok(v);
    assert.deepEqual({ ...r.layers, mesh: null }, { ...v, mesh: null });
    assert.deepEqual(Object.keys(r.layers).sort(), Object.keys(v).sort());
  });

  it('a preview with a solid has no layers, and lists the curves and planes beside the body', async () => {
    const reply = { errors: [], body: cleanBody, curves: [['F5', { pts: [[0, 0, 0], [1, 1, 1]] }]], planes: [] };
    const kernel: KernelTransport = {
      async request(msg: Record<string, unknown>) {
        if (msg.type === 'regen') return { ok: true, result: reply };
        throw new Error('unexpected ' + String(msg.type));
      },
    };
    const r = await new Session(plateDoc(), kernel, 't').preview([]);
    assert.ok(r.body);
    assert.equal(r.layers, undefined);
    assert.deepEqual(r.body.curves, [{ id: 'F5', pts: [[0, 0, 0], [1, 1, 1]] }]);
    assert.deepEqual(r.curves, r.body.curves);
    assert.deepEqual(r.planes, []);
    assert.deepEqual(r.markers, []);
  });

  it('a preview with nothing to show has empty lists and no layers', async () => {
    const kernel: KernelTransport = {
      async request(msg: Record<string, unknown>) {
        if (msg.type === 'regen') return { ok: true, result: { errors: [], body: null } };
        throw new Error('unexpected ' + String(msg.type));
      },
    };
    const r = await new Session(plateDoc(), kernel, 't').preview([]);
    assert.equal(r.ok, true);
    assert.equal(r.body, null);
    assert.equal(r.layers, undefined);
    assert.deepEqual([r.sketches, r.curves, r.planes, r.markers], [[], [], [], []]);
  });

  it('preview forwards opts.featureTimeMs and opts.regenTimeMs', async () => {
    const seen: Array<Record<string, unknown>> = [];
    const kernel: KernelTransport = {
      async request(msg: Record<string, unknown>) {
        seen.push(msg);
        if (msg.type === 'regen') return { ok: true, result: { errors: [], body: cleanBody, sketches: [] } };
        throw new Error('unexpected ' + String(msg.type));
      },
    };
    const s = new Session(plateDoc(), kernel, 't');
    await s.preview([], { featureTimeMs: 4000, regenTimeMs: 9000 });
    assert.deepEqual(seen.find((m) => m.type === 'regen')?.opts, { featureTimeMs: 4000, regenTimeMs: 9000 });
  });

  it('a regen cut short by a time limit: preview and edit carry the featureTimes, the document is unchanged', async () => {
    const times = [{ id: 'F1', type: 'sketch', ms: 3 }, { id: 'F2', type: 'extrude', ms: 899000 }];
    const cut = { errors: [['F2', { code: 'regenBudgetExceeded', params: { budgetMs: 900000, elapsedMs: 900100 } }]], body: null, featureTimes: times };
    const kernel: KernelTransport = {
      async request(msg: Record<string, unknown>) {
        if (msg.type !== 'regen') throw new Error('unexpected ' + String(msg.type));
        const slow = (msg.part as { features: Array<{ depth?: number }> }).features[1]?.depth === 5;
        return { ok: true, result: slow ? cut : { errors: [], body: cleanBody, sketches: [] } };
      },
    };
    const s = new Session(plateDoc(), kernel, 't');
    const before = s.document;
    const p = await s.preview([{ op: 'set', id: 'F2', path: 'depth', value: 5 }], { featureTimes: true });
    assert.equal(p.ok, false);
    assert.deepEqual(p.featureTimes, times);
    const e = await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 5 }], 'slow', { lean: true, refCheck: 'none' });
    assert.equal(e.ok, false);
    assert.deepEqual(e.featureTimes, times);
    assert.deepEqual(s.document, before, 'a rejected edit leaves the document and its history as they were');
    assert.equal(s.history().length, 0);
    assert.equal((await s.regenReport()).featureTimes, undefined);
  });

  it('preview forwards opts.sketchStatus and returns the per-sketch status', async () => {
    const seen: Array<Record<string, unknown>> = [];
    const status = { dof: 0, fullyDefined: true, conflicts: [], redundant: [], solved: true, state: 'full', residual: 0 };
    const kernel: KernelTransport = {
      async request(msg: Record<string, unknown>) {
        seen.push(msg);
        if (msg.type === 'regen') return { ok: true, result: { errors: [], body: cleanBody, sketches: [['F1', { frame: { o: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] }, sketch: { type: 'sketch', id: 'F1' }, ...((msg.opts as { sketchStatus?: boolean } | undefined)?.sketchStatus ? { status } : {}) }]] } };
        throw new Error('unexpected ' + String(msg.type));
      },
    };
    const s = new Session(plateDoc(), kernel, 't');
    const r = await s.preview([], { upTo: 1, sketchStatus: true });
    assert.deepEqual(seen.find((m) => m.type === 'regen')?.opts, { upTo: 1, sketchStatus: true });
    assert.deepEqual(r.body?.sketches[0]?.status, status);
    const plain = await s.preview([]);
    assert.equal(plain.body?.sketches[0]?.status, undefined);
  });

  it('preview forwards opts.solveSketches to the kernel', async () => {
    const seen: Array<Record<string, unknown>> = [];
    const kernel: KernelTransport = {
      async request(msg: Record<string, unknown>) {
        seen.push(msg);
        if (msg.type === 'regen') return { ok: true, result: { errors: [], body: cleanBody, sketches: [] } };
        throw new Error('unexpected ' + String(msg.type));
      },
    };
    const s = new Session(plateDoc(), kernel, 't');
    await s.preview([], { upTo: 2, solveSketches: true });
    assert.deepEqual(seen.find((m) => m.type === 'regen')?.opts, { upTo: 2, solveSketches: true });
  });
});

describe('fold fraction and fold issues', () => {
  const collision = { code: 'foldCollision', severity: 'error', detail: 'panels P1 and P2 overlap from 41.0 percent of the fold on (by 0.500 mm when folded)', hint: 'shorten or move the panel', panels: ['P1', 'P2'], fraction: 0.41 };
  const thin = { code: 'hingeWebThin', severity: 'warning', detail: 'the hinge web is 0.2 mm, under the minimum of 0.4 mm', hint: 'raise hingeThickness' };
  const sheetMetal = [
    { id: 'C10', type: 'foldCheck', foldCheck: { ok: true, strict: false, steps: 12, issues: [thin] } },
    { id: 'C9', type: 'foldCheck', foldCheck: { ok: false, strict: false, steps: 40, issues: [collision] } },
    { id: 'R1', type: 'sheetRules', rule: {}, flatPattern: { outline: [] } },
  ];
  function recording() {
    const seen: Array<Record<string, unknown>> = [];
    const kernel: KernelTransport = {
      async request(msg: Record<string, unknown>) {
        seen.push(msg);
        if (msg.type === 'regen') return { ok: true, result: { errors: [], body: cleanBody, sketches: [], sheetMetal } };
        if (msg.type === 'massProps') return { ok: true, result: { volume: 100, bodies: [{ volume: 100 }] } };
        if (msg.type === 'refDiff') return { ok: true, result: { warnings: [] } };
        throw new Error('unexpected ' + String(msg.type));
      },
    };
    const regens = () => seen.filter((m) => m.type === 'regen');
    return { kernel, seen, regens };
  }
  // the checks C9 and C10 after the plate, in document order C9 then C10 (the kernel lists C10 first: id string order)
  function doc() {
    const d = plateDoc();
    d.features.push({ type: 'foldCheck', id: 'C9' } as never, { type: 'foldCheck', id: 'C10' } as never);
    return d;
  }

  it('checkFoldOpts accepts 0, 0.001 .. 1 and booleans, and names the field otherwise', () => {
    for (const f of [0, 0.001, 0.5, 1]) assert.equal(checkFoldOpts({ foldFraction: f }), null);
    assert.equal(checkFoldOpts({ foldUnion: true }), null);
    assert.equal(checkFoldOpts(undefined), null);
    for (const f of [-0.1, 1.01, 0.0005, NaN, Infinity, '0.5' as unknown as number]) assert.match(checkFoldOpts({ foldFraction: f }) ?? '', /foldFraction must be a number from 0 to 1/);
    assert.match(checkFoldOpts({ foldUnion: 1 as unknown as boolean }) ?? '', /foldUnion must be true or false/);
  });

  it('preview forwards foldFraction / foldUnion and refuses a value out of range without asking the kernel', async () => {
    const { kernel, regens } = recording();
    const s = new Session(plateDoc(), kernel, 't');
    await s.preview([], { foldFraction: 0.25, foldUnion: true });
    assert.deepEqual(regens()[0]?.opts, { foldFraction: 0.25, foldUnion: true });
    const bad = await s.preview([], { foldFraction: 1.5 });
    assert.equal(bad.ok, false);
    assert.match(bad.schemaError ?? '', /foldFraction/);
    assert.equal(regens().length, 1);
  });

  it('setFold reaches every regen: the document, its view and report, previews, edits and the commit of a preview', async () => {
    const { kernel, seen, regens } = recording();
    const s = new Session(plateDoc(), kernel, 't', 'tag');
    assert.throws(() => s.setFold({ foldFraction: 2 }), /foldFraction must be a number from 0 to 1/);
    assert.deepEqual(s.foldOpts, {});
    s.setFold({ foldFraction: 0.5 });
    assert.deepEqual(s.foldOpts, { foldFraction: 0.5 });
    await s.regenReport();
    await s.bodyForView();                                       // the kept reply of the same fold: no second regen
    assert.equal(regens().length, 1);
    assert.deepEqual(regens()[0].opts, { foldFraction: 0.5 });
    // a preview takes the session's fold; its own option wins
    await s.preview([{ op: 'set', id: 'F2', path: 'depth', value: 4 }]);
    assert.deepEqual(regens().at(-1)!.opts, { foldFraction: 0.5 });
    await s.preview([], { foldFraction: 0, upTo: 1 });
    assert.deepEqual(regens().at(-1)!.opts, { foldFraction: 0, upTo: 1 });
    // committing what the plain preview showed: the adopt request carries the fold too
    await s.preview([{ op: 'set', id: 'F2', path: 'depth', value: 4 }]);
    seen.length = 0;
    const e = await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 4 }], 'thinner', { lean: true });
    assert.equal(e.ok, true);
    assert.deepEqual(regens().map((m) => m.opts), [{ noView: true, foldFraction: 0.5 }]);
    // a new fold is a new state: the kept reply is not reused
    s.setFold({ foldFraction: 1, foldUnion: true });
    seen.length = 0;
    await s.regenReport();
    assert.deepEqual(regens().map((m) => m.opts), [{ foldFraction: 1, foldUnion: true }]);
    // an ordinary edit and the verify after it
    seen.length = 0;
    await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 3 }]);
    assert.ok(regens().length >= 1 && regens().every((m) => (m.opts as { foldFraction?: number }).foldFraction === 1), JSON.stringify(regens().map((m) => m.opts)));
    // back to the default: no opts at all
    s.setFold({});
    seen.length = 0;
    await s.regenReport();
    assert.equal('opts' in regens()[0], false);
  });

  it('foldIssues: every foldCheck issue with its feature, in document order, on regenReport and preview', async () => {
    const { kernel } = recording();
    const s = new Session(doc(), kernel, 't');
    const want = [{ feature: 'C9', ...collision }, { feature: 'C10', ...thin }];
    assert.deepEqual((await s.regenReport()).foldIssues, want);
    assert.deepEqual((await s.preview([])).foldIssues, want);
    assert.deepEqual(foldIssuesOf(sheetMetal), [{ feature: 'C10', ...thin }, { feature: 'C9', ...collision }]);
    assert.deepEqual(foldIssuesOf(undefined), []);
    assert.deepEqual(foldIssuesOf([null, { id: 'X', type: 'foldCheck' }]), []);
    // no sheet metal: an empty list
    const s2 = new Session(plateDoc(), fake(), 't');
    assert.deepEqual((await s2.regenReport()).foldIssues, []);
  });
});

describe('verify reuses the last regen', () => {
  function counting() {
    const counts: Record<string, number> = {};
    const k = fake();
    const kernel: KernelTransport = { request: (m) => { counts[m.type as string] = (counts[m.type as string] ?? 0) + 1; return k.request(m); } };
    return { kernel, counts };
  }
  it('sends no second regen when the document is unchanged, and does after edit / undo / setExpect / a foreign regen', async () => {
    const { kernel, counts } = counting();
    const s = new Session(plateDoc(), kernel, 't', 'tag');
    await s.regenReport();                                  // what Session.open does
    assert.equal(counts.regen, 1);
    const v1 = await s.verify();
    assert.equal(counts.regen, 1, 'unchanged: no regen');
    assert.equal(counts.validate, 1);
    assert.equal(counts.check, 1, 'validate and check run once');
    assert.equal(v1.ok, true);
    await s.verify();
    assert.equal(counts.regen, 1);
    assert.equal(counts.check, 1, 'a clean report of the same document and expectation is replayed');
    await s.verify([{ kind: 'volume', min: 1 }]);
    assert.equal(counts.check, 2, 'another expectation is checked');
    assert.equal(counts.regen, 1);
    const e = await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 5 }], 'x');
    assert.equal(e.ok, true);
    const afterEdit = counts.regen;
    await s.verify();
    assert.equal(counts.regen, afterEdit, 'edit regen is the one verify reuses');
    await s.undo();
    const afterUndo = counts.regen;
    assert.ok(afterUndo > afterEdit, 'undo regens');
    await s.verify();
    assert.equal(counts.regen, afterUndo, 'verify after undo reuses undo regen');
    const checks = counts.check;
    await s.verify();
    assert.equal(counts.check, checks, 'second verify after undo replays');
    s.setExpect([{ kind: 'valid' }]);
    await s.verify();
    assert.equal(counts.regen, afterUndo + 1, 'setExpect changes the document: regen');
    await (s as unknown as { kernel: KernelTransport }).kernel.request({ type: 'regen', tag: 'tag', part: plateDoc() });   // a viewer regens the tag directly
    const before = counts.regen;
    await s.verify();
    assert.equal(counts.regen, before + 1, 'foreign regen on the tag drops the kept reply');
  });
  it('a report whose validate or check did not answer is never replayed', async () => {
    let failValidate = true;
    const counts: Record<string, number> = {};
    const base = fake();
    const kernel: KernelTransport = {
      request: async (m) => {
        counts[m.type as string] = (counts[m.type as string] ?? 0) + 1;
        if (m.type === 'validate' && failValidate) return { ok: false, error: 'out of budget' };
        return base.request(m);
      },
    };
    const s = new Session(plateDoc(), kernel, 't', 'tag');
    await s.regenReport();
    await s.verify();
    await s.verify();
    assert.equal(counts.validate, 2, 'a validate that did not answer is asked again');
    failValidate = false;
    await s.verify();
    await s.verify();
    assert.equal(counts.validate, 3, 'once validate answers and the report is clean, it is replayed');
  });
  it('forgetReplies, a failing edit and an edit that changes the document drop the replayed report', async () => {
    const { kernel, counts } = counting();
    const s = new Session(plateDoc(), kernel, 't', 'tag');
    await s.verify();
    await s.verify();
    assert.equal(counts.check, 1);
    s.forgetReplies();
    await s.verify();
    assert.equal(counts.regen, 2, 'forgetReplies: the regen is asked again');
    assert.equal(counts.check, 2, 'and the report is made again');
    const bad = await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 7 }], 'y');
    assert.equal(bad.ok, true);
    const c = counts.check;
    await s.verify();
    assert.equal(counts.check, c + 1, 'a changed document is checked again, never answered with the old report');
  });
  it('a failed regen is still reported by verify', async () => {
    const kernel: KernelTransport = { request: async (m) => (m.type === 'regen' ? { ok: false, error: 'boom' } : { ok: true, result: {} }) };
    const s = new Session(plateDoc(), kernel, 't', 'tag');
    const v = await s.verify();
    assert.equal(v.ok, false);
    assert.equal(v.hints[0].code, 'regenFailed');
  });
});

describe('session live', { skip: !existsSync(wasmPath()) && 'no wasm built' }, () => {
  it('edits depth, diffs volume, undoes', async () => {
    const { Part } = await import('../../builder/src/index.js');
    const p = new Part('Plate', 'aluminium');
    const base = p.sketch('Outline', 'front', (sk) => sk.rect(0, 0, 100, 60));
    p.extrude({ sketch: base, op: 'add', end: 'blind', depth: 10, name: 'Plate' });
    const s = await Session.open(p.toJSON(), { author: 'agent' });
    try {
      const r = await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 5 }], 'halve it');
      assert.equal(r.ok, true);
      const close = (a: number | null, b: number) => assert.ok(a !== null && Math.abs(a - b) < 1e-6, `${a} ~= ${b}`);
      close(r.diff?.volume.before ?? null, 60000);
      close(r.diff?.volume.after ?? null, 30000);
      assert.deepEqual(r.refWarnings, []);
      const u = await s.undo();
      assert.equal(u.records.length, 1);
      close((await s.facts()).volume, 60000);
      const v = await s.verify();
      assert.equal(v.ok, true);
    } finally {
      await s.close();
    }
  });
});

describe('session printed hinges (wasm)', { skip: !existsSync(wasmPath()) && 'no wasm built' }, () => {
  // a box 60 x 40 with walls 20 high from a cross net whose walls are only 0.5 narrower at their ends: they collide when
  // folded (crates/ck-model/tests/sheet_hinge.rs, colliding_flaps_are_found)
  function crossBox(check: boolean) {
    const [lx, ly, g, h] = [60, 40, 0.5, 20];
    const pts = [[0, 0], [g, 0], [g, -h], [lx - g, -h], [lx - g, 0], [lx, 0], [lx, g], [lx + h, g], [lx + h, ly - g], [lx, ly - g], [lx, ly], [lx - g, ly], [lx - g, ly + h], [g, ly + h], [g, ly], [0, ly], [0, ly - g], [-h, ly - g], [-h, g], [0, g]];
    const hinge = (id: string, a: number[], b: number[]) => ({ type: 'hingeLine', id, line: [a, b], angle: 90, fixed: [30, 20] });
    return {
      ...emptyPart('Hinged'),
      features: [
        { type: 'sheetRules', id: 'R1', name: 'P', kind: 'printedHinge', thickness: 2, layerHeight: 0.2, hingeThickness: 0.4 },
        { type: 'sketch', id: 'S1', plane: { kind: 'std', id: 'front' }, points: pts.map(([x, y], i) => ({ id: `p${i + 1}`, x, y })), entities: pts.map((_, i) => ({ type: 'line', id: `e${i + 1}`, p1: `p${i + 1}`, p2: `p${((i + 1) % pts.length) + 1}` })), constraints: [] },
        { type: 'baseFlange', id: 'B1', sketch: 'S1' },
        hinge('H1', [0, 0], [lx, 0]), hinge('H2', [lx, 0], [lx, ly]), hinge('H3', [lx, ly], [0, ly]), hinge('H4', [0, ly], [0, 0]),
        ...(check ? [{ type: 'foldCheck', id: 'C1' }] : []),
      ],
    } as unknown as ReturnType<typeof emptyPart>;
  }

  it('the session fold reaches the kernel: flat the plate builds, folded it collides; foldIssues carry the collision', async () => {
    const s = await Session.open(crossBox(true));
    try {
      s.setFold({ foldFraction: 0 });
      const flat = await s.regenReport();
      assert.deepEqual(flat.errors, []);
      const col = flat.foldIssues.filter((i) => i.code === 'foldCollision');
      assert.ok(col.length > 0, JSON.stringify(flat.foldIssues));
      assert.equal(col[0].feature, 'C1');
      assert.equal(col[0].severity, 'error');
      assert.equal(col[0].panels?.length, 2);
      assert.ok(col[0].fraction! > 0 && col[0].fraction! < 1, String(col[0].fraction));
      const flatBox = (await s.facts()).box!;
      assert.ok(flatBox.max[2] - flatBox.min[2] < 2.01, JSON.stringify(flatBox));
      // a little folded: still no error, and the box grows in z
      s.setFold({ foldFraction: col[0].fraction! * 0.5 });
      const part = await s.regenReport();
      assert.deepEqual(part.errors, []);
      const partBox = (await s.facts()).box!;
      assert.ok(partBox.max[2] - partBox.min[2] > 2.01, JSON.stringify(partBox));
      // the default (folded all the way): the hinges refuse
      s.setFold({});
      const full = await s.regenReport();
      assert.ok(full.errors.some(([, e]) => e.code === 'foldCollision'), JSON.stringify(full.errors));
      // a preview's own fraction wins over the session's
      const pv = await s.preview([], { foldFraction: 0 });
      assert.equal(pv.ok, true);
      assert.ok(pv.foldIssues?.some((i) => i.code === 'foldCollision'));
    } finally {
      await s.close();
    }
  });
});

describe('session bodyForView', { skip: !existsSync(wasmPath()) && 'no wasm built' }, () => {
  it('an empty document returns null', async () => {
    const s = await Session.open(emptyPart('Empty'));
    try {
      assert.equal(await s.bodyForView(), null);
    } finally {
      await s.close();
    }
  });

  it('a plate returns a mesh with edges and its sketch frame', async () => {
    const { Part } = await import('../../builder/src/index.js');
    const p = new Part('Plate');
    const base = p.sketch('S', 'front', (sk) => sk.rect(0, 0, 10, 10));
    p.extrude({ sketch: base, op: 'add', end: 'blind', depth: 5 });
    const s = await Session.open(p.toJSON());
    try {
      const v = await s.bodyForView();
      assert.ok(v, 'expected a body');
      assert.ok(v.mesh.positions.length > 0);
      assert.ok(v.edges.length > 0);
      assert.ok(v.box.max.length === 3);
      assert.equal(v.sketches.length, 1);
      assert.equal(v.sketches[0].id, 'F1');
      assert.equal(v.sketches[0].sketch.entities.length, 4);
      assert.deepEqual(v.sketches[0].frame.o, [0, 0, 0]);
      assert.deepEqual(v.curves, []);
      assert.deepEqual(v.planes, []);
      assert.deepEqual(v.markers, []);
    } finally {
      await s.close();
    }
  });

  it('carries the body identity of the regen reply: faceBody per face and bodyNames per body', async () => {
    const { Part } = await import('../../builder/src/index.js');
    const p = new Part('Two');
    const a = p.sketch('A', 'front', (sk) => sk.rect(0, 0, 10, 10));
    const b = p.sketch('B', 'front', (sk) => sk.rect(40, 0, 10, 10));
    p.extrude({ sketch: a, op: 'add', end: 'blind', depth: 5 });
    p.extrude({ sketch: b, op: 'add', end: 'blind', depth: 5 });
    const doc = p.toJSON() as unknown as { features: Array<Record<string, unknown>> };
    const names = ['Left', 'Right'];
    doc.features.filter((f) => f.type === 'extrude').forEach((f, i) => { f.op = 'newBody'; f.body = names[i]; });
    const s = await Session.open(doc as never);
    try {
      const v = await s.bodyForView();
      assert.ok(v, 'expected a body');
      assert.ok(Array.isArray(v.faceBody) && Array.isArray(v.bodyNames), 'the identity fields arrive');
      assert.equal(v.faceBody.length, v.mesh.faceIds.length, 'one body index per face');
      assert.deepEqual([...v.bodyNames].sort(), ['Left', 'Right']);
      assert.deepEqual([...new Set(v.faceBody)].sort(), [0, 1]);
    } finally {
      await s.close();
    }
  });

  it('a helixed part returns the helix curve and datum planes', async () => {
    const { Part } = await import('../../builder/src/index.js');
    const p = new Part('Spring');
    const prof = p.sketch('C', 'front', (sk) => { sk.circle(0, 0, 4); });
    p.helix({ sketch: prof, pitch: 2, revolutions: 2, height: 4 });
    p.offsetPlane('top', 10, 'P');
    p.extrude({ sketch: prof, op: 'add', end: 'blind', depth: 5 });
    const s = await Session.open(p.toJSON());
    try {
      const v = await s.bodyForView();
      assert.ok(v, 'expected a body');
      assert.ok(v.curves.length >= 1, 'expected the helix curve');
      assert.ok(v.curves[0].pts.length > 2);
      assert.equal(v.curves[0].pts[0].length, 3);
      assert.equal(v.planes.length, 1, 'expected the datum plane');
      assert.equal(v.planes[0].id, 'F3');
      assert.equal(v.planes[0].frame.x.length, 3);
      assert.equal(v.sketches.length, 1, 'only the circle sketch, not the helix');
    } finally {
      await s.close();
    }
  });
});

describe('session preview', { skip: !existsSync(wasmPath()) && 'no wasm built' }, () => {
  async function plate() {
    const { Part } = await import('../../builder/src/index.js');
    const p = new Part('Plate');
    const base = p.sketch('S', 'front', (sk) => sk.rect(0, 0, 10, 10));
    p.extrude({ sketch: base, op: 'add', end: 'blind', depth: 5 });
    return Session.open(p.toJSON());
  }

  it('leaves the document and history() untouched', async () => {
    const s = await plate();
    try {
      const docBefore = JSON.stringify(s.document);
      const histBefore = JSON.stringify(s.history());

      const r = await s.preview([{ op: 'set', id: 'F2', path: 'depth', value: 12 }]);

      assert.equal(r.ok, true);
      assert.ok(r.body, 'expected a preview body');
      assert.ok(r.body.mesh.positions.length > 0);
      assert.equal(JSON.stringify(s.document), docBefore);
      assert.equal(JSON.stringify(s.history()), histBefore);
      // the session tag still answers for the un-previewed document
      assert.ok((await s.facts()).faces.length > 0);
    } finally {
      await s.close();
    }
  });

  it('a failing op reports the error and the hint', async () => {
    const s = await plate();
    try {
      const r = await s.preview([
        {
          op: 'add',
          feature: {
            type: 'sketch', name: 'Far', id: 'F9', plane: { kind: 'std', id: 'front' },
            points: [
              { id: 'O', x: 100, y: 0, fixed: true },
              { id: 'p1', x: 100, y: 0 },
              { id: 'p2', x: 110, y: 0 },
              { id: 'p3', x: 110, y: 10 },
              { id: 'p4', x: 100, y: 10 },
            ],
            entities: [
              { id: 'e5', type: 'line', p1: 'p1', p2: 'p2' },
              { id: 'e6', type: 'line', p1: 'p2', p2: 'p3' },
              { id: 'e7', type: 'line', p1: 'p3', p2: 'p4' },
              { id: 'e8', type: 'line', p1: 'p4', p2: 'p1' },
            ],
            constraints: [],
          },
        },
        { op: 'add', feature: { type: 'extrude', op: 'cut', sketch: 'F9', end: 'blind', depth: 5 } },
      ]);

      assert.equal(r.ok, false);
      assert.equal(r.body, null);
      assert.ok(r.errors.length > 0, 'expected regen errors');
      assert.ok(r.hints.some((h) => /cuts nothing/.test(h.hint)), 'expected the cutNoEffect hint');
    } finally {
      await s.close();
    }
  });

  it('a preview followed by the real edit gives the same body', async () => {
    const s = await plate();
    try {
      const ops = [{ op: 'set', id: 'F2', path: 'depth', value: 12 } as const];
      const pr = await s.preview(ops);
      const er = await s.edit([...ops]);
      assert.equal(er.ok, true);
      assert.ok(pr.body);
      const v = await s.bodyForView();
      assert.ok(v);
      assert.deepEqual(Array.from(v.mesh.positions), Array.from(pr.body.mesh.positions));
      assert.deepEqual(v.edges, pr.body.edges);
    } finally {
      await s.close();
    }
  });

  it('a sketch and a helix with no solid: the preview returns the helix curve and the sketch, as bodyForView after the edit', async () => {
    const { Part } = await import('../../builder/src/index.js');
    const p = new Part('Coil');
    const prof = p.sketch('C', 'front', (sk) => { sk.circle(0, 0, 4); });
    p.helix({ sketch: prof, pitch: 2, revolutions: 2, height: 4 });
    const s = await Session.open(p.toJSON());
    try {
      const helixId = s.document.features.find((f) => f.type === 'helix')!.id;
      const ops = [{ op: 'set', id: helixId, path: 'revolutions', value: 3 } as const];
      const r = await s.preview([...ops]);
      assert.equal(r.ok, true, JSON.stringify(r.errors));
      assert.equal(r.body, null, 'no solid');
      assert.ok(r.curves && r.curves.length >= 1, 'expected the helix curve');
      assert.equal(r.curves[0].id, helixId);
      assert.ok(r.curves[0].pts.length > 2);
      assert.equal(r.curves[0].pts[0].length, 3);
      assert.equal(r.sketches?.length, 1);
      assert.deepEqual(r.planes, []);
      assert.ok(r.layers, 'expected the view of the layers');
      assert.equal(r.layers.mesh.positions.length, 0);
      assert.deepEqual(r.layers.curves, r.curves);
      assert.deepEqual(r.layers.sketches, r.sketches);
      // the preview shows the candidate (3 turns), not the committed helix (2 turns)
      const before = await s.bodyForView();
      assert.ok(before);
      assert.notDeepEqual(r.curves[0].pts, before.curves[0].pts);
      const er = await s.edit([...ops]);
      assert.equal(er.ok, true);
      const v = await s.bodyForView();
      assert.ok(v);
      assert.deepEqual({ ...v, mesh: null }, { ...r.layers, mesh: null }, 'the committed view is what the preview showed');
    } finally {
      await s.close();
    }
  });

  it('two quick previews: the first result is dropped', async () => {
    const s = await plate();
    try {
      const depthBefore = (s.document.features.find((f) => f.id === 'F2') as { depth: number }).depth;
      const p1 = s.preview([{ op: 'set', id: 'F2', path: 'depth', value: 7 }]);
      const p2 = s.preview([{ op: 'set', id: 'F2', path: 'depth', value: 12 }]);
      const [r1, r2] = await Promise.all([p1, p2]);

      assert.equal(r1.stale, true);
      assert.equal(r1.body, null, 'the superseded preview carries no body');
      assert.notEqual(r2.stale, true);
      assert.ok(r2.body, 'the newest preview carries the body');
      assert.equal((s.document.features.find((f) => f.id === 'F2') as { depth: number }).depth, depthBefore);
    } finally {
      await s.close();
    }
  });
});

describe('session persistence', { skip: !existsSync(wasmPath()) && 'no wasm built' }, () => {
  it('saves, reopens with history, undoes and replays', async () => {
    const { mkdtempSync, readFileSync } = await import('node:fs');
    const { tmpdir } = await import('node:os');
    const dir = mkdtempSync(path.join(tmpdir(), 'ck-sess-'));
    const s = await Session.open(undefined, { author: 'agent' });
    try {
      assert.equal((await s.edit([{ op: 'add', feature: { type: 'sketch', name: 'S', plane: { kind: 'std', id: 'front' }, points: [{ id: 'O', x: 0, y: 0, fixed: true }, { id: 'p1', x: 0, y: 0 }, { id: 'p2', x: 10, y: 0 }, { id: 'p3', x: 10, y: 5 }, { id: 'p4', x: 0, y: 5 }], entities: [{ id: 'e5', type: 'line', p1: 'p1', p2: 'p2' }, { id: 'e6', type: 'line', p1: 'p2', p2: 'p3' }, { id: 'e7', type: 'line', p1: 'p3', p2: 'p4' }, { id: 'e8', type: 'line', p1: 'p4', p2: 'p1' }], constraints: [] } }], 'sketch it')).ok, true);
      assert.equal((await s.edit([{ op: 'add', feature: { type: 'extrude', op: 'add', sketch: 'F1', end: 'blind', depth: 2 } }], 'block it')).ok, true);
      const saved = await s.save(dir, 't1');
      assert.ok(saved.part.endsWith('t1.ckpart'));
      assert.ok(JSON.parse(readFileSync(saved.log, 'utf8')).entries.length === 2);

      const r = await Session.openSaved(dir, 't1');
      try {
        assert.deepEqual(r.document, s.document);
        assert.deepEqual(r.history().map((h) => [h.id, h.author, h.reason]), [['edit-1', 'agent', 'sketch it'], ['edit-2', 'agent', 'block it']]);
        const u = await r.undo();
        assert.equal(u.records.length, 1);
        assert.equal(r.document.features.length, 1);
      } finally {
        await r.close();
      }

      const fresh = await Session.open(undefined, { author: 'replay' });
      try {
        const { replaySteps } = await import('./session.js');
        const log = JSON.parse(readFileSync(saved.log, 'utf8'));
        const rep = await replaySteps(fresh, log);
        assert.equal(rep.failed, null);
        assert.equal(rep.applied, 2);
        assert.deepEqual(fresh.document, s.document);
      } finally {
        await fresh.close();
      }
    } finally {
      await s.close();
    }
  });
});

describe('session intent', () => {
  const docWithBody = () => plateDoc();

  function fake(checkResults: Array<Record<string, unknown>> = []): KernelTransport {
    return {
      async request(msg: Record<string, unknown>): Promise<KernelReply> {
        if (msg.type === 'regen') return { ok: true, result: { errors: [], body: cleanBody } };
        if (msg.type === 'massProps') return { ok: true, result: { volume: 100, bodies: [{ volume: 100 }] } };
        if (msg.type === 'refDiff') return { ok: true, result: { warnings: [] } };
        if (msg.type === 'validate') return { ok: true, result: { ok: true, issues: [] } };
        if (msg.type === 'check') {
          const failed = checkResults.filter((r) => !r.pass);
          return { ok: true, result: { ok: failed.length === 0, passed: checkResults.length - failed.length, failed: failed.length, results: checkResults } };
        }
        throw new Error('unexpected ' + (msg.type as string));
      },
    };
  }

  it('setExpect records history and survives undo', async () => {
    const s = new Session(docWithBody(), fake(), 't', 'tag');
    const rec = s.setExpect([{ kind: 'volume', min: 10 }], 'pin volume');
    assert.equal(rec.id, 'edit-1');
    assert.deepEqual(s.document.expect, [{ kind: 'volume', min: 10 }]);
    assert.equal(s.history().length, 1);
    await s.undo();
    assert.equal(s.document.expect, undefined);
  });

  it('flags edits that break document expectations without reverting', async () => {
    const s = new Session(docWithBody(), fake([{ index: 0, kind: 'volume', pass: false, measured: 5, expected: { min: 10 }, detail: 'low' }]), 't', 'tag');
    s.setExpect([{ kind: 'volume', min: 10 }]);
    const r = await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 5 }]);
    assert.equal(r.ok, true); // flagged, not reverted
    assert.equal(r.intent?.failed, 1);
    assert.equal(r.hints?.[0].code, 'expect:volume');
    assert.match(r.hints?.[0].hint ?? '', /edit-2/);
    assert.equal((s.document.features[1] as { depth: number }).depth, 5);
  });

  it('clean intent stays silent', async () => {
    const s = new Session(docWithBody(), fake([{ index: 0, kind: 'volume', pass: true }]), 't', 'tag');
    s.setExpect([{ kind: 'volume', min: 10 }]);
    const r = await s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 5 }]);
    assert.equal(r.ok, true);
    assert.equal(r.intent?.failed, 0);
    assert.equal(r.hints, undefined);
  });
});

/** A plate, a sketch and a fillet that name faces of it, a second block on its cap and a last fillet: references at several
 *  depths of the history (the Rust test refdiff_cache has the same part). */
function refDoc(): ReturnType<typeof emptyPart> {
  const sk = (id: string, pts: Array<[string, number, number]>, ents: unknown[], plane: unknown) => ({ type: 'sketch', id, plane, points: pts.map(([i, x, y]) => ({ id: i, x, y })), entities: ents, constraints: [] });
  const rect = [{ type: 'line', id: 'e1', p1: 'p1', p2: 'p2' }, { type: 'line', id: 'e2', p1: 'p2', p2: 'p3' }, { type: 'line', id: 'e3', p1: 'p3', p2: 'p4' }, { type: 'line', id: 'e4', p1: 'p4', p2: 'p1' }];
  return {
    ...emptyPart('R'),
    features: [
      sk('F1', [['p1', 0, 0], ['p2', 40, 0], ['p3', 40, 20], ['p4', 0, 20]], rect, { kind: 'std', id: 'top' }),
      { type: 'extrude', id: 'F2', op: 'add', sketch: 'F1', end: 'blind', depth: 10 },
      sk('F3', [['a', 10, 10]], [{ type: 'circle', id: 'e1', c: 'a', r: 3 }], { kind: 'face', id: 'F2.C1' }),
      { type: 'fillet', id: 'F4', radius: 1, edges: [{ faces: ['F2.C1', 'F2.S.e1'], at: [20, 0, 0] }] },
      sk('F5', [['b', 30, 10]], [{ type: 'circle', id: 'e1', c: 'b', r: 4 }], { kind: 'face', id: 'F2.C1' }),
      { type: 'extrude', id: 'F6', op: 'add', sketch: 'F5', end: 'blind', depth: 5 },
      { type: 'fillet', id: 'F7', radius: 0.5, edges: [{ faces: ['F2.C1', 'F2.S.e3'], at: [20, 20, 0] }] },
    ],
    seq: 8,
  } as unknown as ReturnType<typeof emptyPart>;
}

describe('deferred reference check', () => {
  it('knows which features name faces and edges', () => {
    assert.equal(hasNameRefs({ plane: { kind: 'face', id: 'F2.C1' } }), true);
    assert.equal(hasNameRefs({ edges: [{ faces: ['a', 'b'], at: [1, 2, 3] }] }), true);
    assert.equal(hasNameRefs({ sketch: 'F1', depth: 10, id: 'F2' }), false);
  });

  it('is skipped when no later feature names a face or edge, and when only appending', () => {
    const d = refDoc();
    const set = (id: string, path: string, value: unknown) => [{ op: 'set', id, path, value }] as never;
    const same = (ops: never) => refCheckNeeded(d, d, ops);
    assert.equal(same(set('F7', 'radius', 0.6)), false, 'last feature');
    assert.equal(same(set('F6', 'depth', 6)), true, 'F7 names faces after it');
    assert.equal(same(set('F2', 'depth', 12)), true);
    assert.equal(same([{ op: 'remove', id: 'F6' }] as never), true);
    assert.equal(same([{ op: 'move', id: 'F7', to: 2 }] as never), true);
    assert.equal(same([{ op: 'add', feature: { type: 'fillet' } }] as never), false, 'append');
    assert.equal(same([{ op: 'add', feature: { type: 'fillet' }, index: 2 }] as never), true);
  });

  it('is skipped for edits of labels only (folders, names)', () => {
    const d = refDoc();
    const f2 = d.features.find((f) => f.id === 'F2') as unknown as Record<string, unknown>;
    const same = (ops: never) => refCheckNeeded(d, d, ops);
    assert.equal(same([{ op: 'set', id: 'F2', path: 'group', value: 'Folder' }, { op: 'set', id: 'F3', path: 'group', value: 'Folder' }] as never), false);
    assert.equal(same([{ op: 'set', id: 'F2', path: 'name', value: 'Base' }, { op: 'set', id: 'F2', path: 'autoName', value: false }] as never), false);
    const { group: _g, ...rest } = { ...f2, group: 'Folder' };
    assert.equal(same([{ op: 'replace', id: 'F2', feature: rest }] as never), false, 'ungroup is a replace without the key');
    assert.equal(same([{ op: 'replace', id: 'F2', feature: { ...rest, depth: 99 } }] as never), true, 'a replace that changes more');
    assert.equal(same([{ op: 'set', id: 'F2', path: 'group', value: 'F' }, { op: 'set', id: 'F2', path: 'depth', value: 3 }] as never), true, 'mixed');
    assert.equal(same([{ op: 'set', id: 'F2', path: 'suppressed', value: true }] as never), true, 'suppressed is not a label');
    assert.equal(isCosmeticOp(d, { op: 'remove', id: 'F2' } as never), false);
  });

  function spy(): { k: KernelTransport; log: string[]; refDiffs: Array<{ base: unknown; part: unknown }> } {
    const log: string[] = [];
    const refDiffs: Array<{ base: unknown; part: unknown }> = [];
    const inner = fake();
    return { log, refDiffs, k: { request: async (m) => { log.push(m.type as string); if (m.type === 'refDiff') refDiffs.push({ base: m.base, part: m.part }); return inner.request(m); } } };
  }
  const lean = { lean: true };
  const edit6 = [{ op: 'set', id: 'F6', path: 'depth', value: 6 }] as never;

  it('does not run for an edit it cannot say anything about', async () => {
    const t = spy();
    const s = new Session(refDoc(), t.k);
    const r = await s.edit([{ op: 'set', id: 'F7', path: 'radius', value: 0.6 }], undefined, lean);
    assert.equal(r.refWarningsLater, undefined);
    assert.equal(t.refDiffs.length, 0);
  });

  it('waits for the session to be idle, then runs once', async () => {
    const t = spy();
    const s = new Session(refDoc(), t.k);
    s.refCheckIdleMs = 400;
    const r = await s.edit(edit6, undefined, lean);
    assert.ok(r.refWarningsLater);
    await new Promise((x) => setTimeout(x, 150));
    assert.equal(t.refDiffs.length, 0, 'not before the idle time');
    assert.deepEqual(await r.refWarningsLater, []);
    assert.equal(t.refDiffs.length, 1);
  });

  it('is dropped when anything reaches the kernel while it waits', async () => {
    const t = spy();
    const s = new Session(refDoc(), t.k);
    s.refCheckIdleMs = 400;
    const r = await s.edit(edit6, undefined, lean);
    await new Promise((x) => setTimeout(x, 100));
    await s.preview([{ op: 'set', id: 'F2', path: 'depth', value: 11 }]);
    assert.deepEqual(await r.refWarningsLater, []);
    await new Promise((x) => setTimeout(x, 600));
    assert.equal(t.refDiffs.length, 0, 'never started behind new work');
  });

  it('can be asked for on demand, and a non-lean edit still returns it', async () => {
    const t = spy();
    const s = new Session(refDoc(), t.k);
    await s.edit(edit6, undefined, lean);
    assert.deepEqual(await s.refWarnings(), []);
    assert.equal(t.refDiffs.length, 1);
    assert.equal((t.refDiffs[0].base as { features: Array<{ depth?: number }> }).features[5].depth, 5);
    assert.equal((t.refDiffs[0].part as { features: Array<{ depth?: number }> }).features[5].depth, 6);
    const t2 = spy();
    const s2 = new Session(refDoc(), t2.k);
    const r = await s2.edit([{ op: 'set', id: 'F7', path: 'radius', value: 0.6 }]);
    assert.equal(t2.refDiffs.length, 1, 'non-lean: always, in the edit');
    assert.deepEqual(r.refWarnings, []);
    const t3 = spy();
    const r3 = await new Session(refDoc(), t3.k).edit(edit6, undefined, { refCheck: 'none' });
    assert.equal(t3.refDiffs.length, 0);
    assert.deepEqual(r3.refWarnings, []);
  });
});

describe('skipped reference checks have no warnings', { skip: !existsSync(wasmPath()) && 'no wasm built' }, () => {
  it('matches the full path on edits, removals and moves', async () => {
    const { createWorkerKernel } = await import('../../kernel-client/src/worker.js');
    const k = await createWorkerKernel();
    try {
      const base = refDoc();
      const warnings = async (b: unknown, p: unknown, noCache: boolean) => {
        const r = await k.request({ type: 'refDiff', base: b, part: p, ...(noCache ? { noCache: true } : {}) });
        assert.equal(r.ok, true);
        return (r.result as { warnings: unknown[] }).warnings;
      };
      const cases: Array<[string, EditOpT[]]> = [
        ['last radius', [{ op: 'set', id: 'F7', path: 'radius', value: 0.6 }]],
        ['F6 depth', [{ op: 'set', id: 'F6', path: 'depth', value: 7 }]],
        ['F4 radius', [{ op: 'set', id: 'F4', path: 'radius', value: 1.4 }]],
        ['F2 depth', [{ op: 'set', id: 'F2', path: 'depth', value: 14 }]],
        ['F5 circle', [{ op: 'set', id: 'F5', path: 'points', value: [{ id: 'b', x: 25, y: 10 }] }]],
        ['plane', [{ op: 'set', id: 'F1', path: 'plane', value: { kind: 'std', id: 'front' } }]],
        ['suppress F6', [{ op: 'set', id: 'F6', path: 'suppressed', value: true }]],
        ['remove F2', [{ op: 'remove', id: 'F2', cascade: false }]],
        ['move F7', [{ op: 'move', id: 'F7', to: 2 }]],
        ['two sets', [{ op: 'set', id: 'F7', path: 'radius', value: 0.7 }, { op: 'set', id: 'F4', path: 'radius', value: 1.2 }]],
      ];
      let skipped = 0, needed = 0;
      for (const [name, ops] of cases) {
        const s = new Session(base, { request: async () => ({ ok: true, result: { errors: [], body: cleanBody } }) } as KernelTransport);
        const before = s.document;
        const applied = await s.edit(ops as never).catch(() => null);
        if (!applied?.ok) continue;
        const part = s.document;
        await k.request({ type: 'regen', tag: 'a', part: before });
        await k.request({ type: 'regen', tag: 'a', part });
        const full = await warnings(before, part, true);
        if (!refCheckNeeded(before, part, ops as never)) {
          skipped++;
          assert.deepEqual(full, [], `${name}: skipped but the full path warns`);
        } else {
          needed++;
          assert.deepEqual(await warnings(before, part, false), full, `${name}: cached path differs`);
        }
      }
      assert.ok(skipped >= 1 && needed >= 5, `${skipped} skipped, ${needed} checked`);
    } finally {
      await k.close();
    }
  });
});
type EditOpT = import('./session.js').EditOp;

describe('session repair of lost references', { skip: !existsSync(wasmPath()) && 'no wasm built' }, () => {
  const plate = async () => {
    const { Part } = await import('../../builder/src/index.js');
    const p = new Part('Plate', 'aluminium');
    const base = p.sketch('Outline', 'front', (sk) => sk.rect(0, 0, 100, 60));
    p.extrude({ sketch: base, op: 'add', end: 'blind', depth: 10, name: 'Plate' });
    const doc = p.toJSON() as unknown as { features: Array<Record<string, unknown>> };
    const sketch = doc.features.find((f) => f.type === 'sketch') as unknown as { id: string; entities: Array<{ id: string }> };
    const side = sketch.entities[0].id;
    // a shell that opens the wall made by the first sketch entity, so the document refers to that face by name
    doc.features.push({ type: 'shell', id: 'F9', faces: [`F2.S.${side}`], thickness: 2 });
    return { doc: doc as never, side, sketchId: sketch.id, sketch: JSON.stringify(sketch) };
  };

  it('a batch that renames the sketch entity behind a face is rejected, and says the one re-pointing that makes it build', async () => {
    const { doc, side, sketchId, sketch } = await plate();
    const s = await Session.open(doc, { author: 'agent' });
    try {
      const renamed = JSON.parse(sketch.split(`"${side}"`).join(`"${side}x"`));
      const r = await s.edit([{ op: 'replace', id: sketchId, feature: renamed }], 'rename an entity');
      assert.equal(r.ok, false);
      assert.ok(r.errors?.some(([, e]) => e.code === 'missingReference'), JSON.stringify(r.errors));
      assert.equal(r.repairs?.length, 1, JSON.stringify(r));
      assert.equal(r.repairs?.[0].feature, 'F9');
      assert.equal(r.repairs?.[0].to, `F2.S.${side}x`);
      assert.equal(r.repairOps?.[0].op, 'replace');
      // nothing was applied
      assert.equal((await s.verify()).ok, true);
    } finally {
      await s.close();
    }
  });

  it('with repair: true the same batch is applied together with the re-pointing, as ops in the record, and undoes in one step', async () => {
    const { doc, side, sketchId, sketch } = await plate();
    const s = await Session.open(doc, { author: 'agent' });
    try {
      const renamed = JSON.parse(sketch.split(`"${side}"`).join(`"${side}x"`));
      const r = await s.edit([{ op: 'replace', id: sketchId, feature: renamed }], 'rename an entity', { repair: true });
      assert.equal(r.ok, true, JSON.stringify(r));
      assert.equal(r.repairs?.length, 1);
      assert.equal(r.record?.ops.length, 2);
      assert.equal((await s.verify()).ok, true);
      const u = await s.undo();
      assert.equal(u.records.length, 1);
      assert.equal((await s.verify()).ok, true);
    } finally {
      await s.close();
    }
  });

  it('a redrawn revolve axis is re-pointed in the same edit', async () => {
    const line = (id: string, p1: string, p2: string) => ({ type: 'line', id, p1, p2 });
    const points = [[10, 0], [20, 0], [20, 30], [10, 30], [0, 0], [0, 30]].map(([x, y], i) => ({ id: `p${i}`, x, y }));
    const sides = [0, 1, 2, 3].map((i) => line(`e${i + 1}`, `p${i}`, `p${(i + 1) % 4}`));
    const sketch = { type: 'sketch', id: 'F1', plane: { kind: 'std', id: 'top' }, points, entities: [...sides, line('a1', 'p4', 'p5')], constraints: [] };
    const doc = { format: 'ck-part', version: 1, features: [sketch, { type: 'revolve', id: 'F2', op: 'add', sketch: 'F1', axis: 'a1', angle: 360 }] } as never;
    const s = await Session.open(doc, { author: 'agent' });
    try {
      const redrawn = { ...sketch, entities: [...sides, line('a2', 'p4', 'p5')] };
      const r = await s.edit([{ op: 'replace', id: 'F1', feature: redrawn }], 'redraw the axis', { repair: true });
      assert.equal(r.ok, true, JSON.stringify(r));
      assert.deepEqual(r.repairs, [{ feature: 'F2', from: 'a1', to: 'a2' }]);
    } finally {
      await s.close();
    }
  });

  it('a rejected edit with nothing that fits has no repairs', async () => {
    const { doc } = await plate();
    const s = await Session.open(doc, { author: 'agent' });
    try {
      const r = await s.edit([{ op: 'remove', id: 'F2', cascade: false }], 'drop the extrude');
      assert.equal(r.ok, false);
      assert.equal(r.repairs, undefined);
    } finally {
      await s.close();
    }
  });
});

describe('session serialisation and reference scan', () => {
  it('overlapping edits and undo run in call order and none is lost', async () => {
    const slow: KernelTransport = {
      async request(msg: Record<string, unknown>): Promise<KernelReply> {
        await new Promise((r) => setTimeout(r, 5));
        return fake().request(msg);
      },
    };
    const s = new Session(plateDoc(), slow, 't', 'tag');
    const [a, b, c] = await Promise.all([
      s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 5 }]),
      s.edit([{ op: 'set', id: 'F2', path: 'end', value: 'through' }]),
      s.edit([{ op: 'add', feature: { type: 'fillet', radius: 1, edges: [] } }]),
    ]);
    assert.deepEqual([a.ok, b.ok, c.ok], [true, true, true]);
    const f2 = s.document.features[1] as unknown as { depth: number; end: string };
    assert.equal(f2.depth, 5);
    assert.equal(f2.end, 'through');
    assert.equal(s.document.features.length, 3);
    assert.equal(s.history().length, 3);
    const [u, d] = await Promise.all([s.undo(1), s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 7 }])]);
    assert.equal(u.records.length, 1);
    assert.equal(d.ok, true);
    assert.equal(s.document.features.length, 2);
    assert.equal((s.document.features[1] as unknown as { depth: number }).depth, 7);
    // a failing call does not block the queue
    const bad = s.edit([{ op: 'set', id: 'nope', path: 'x', value: 1 }]);
    const ok = s.edit([{ op: 'set', id: 'F2', path: 'depth', value: 8 }]);
    assert.equal((await bad).ok, false);
    assert.equal((await ok).ok, true);
  });

  it('referencers reads reference positions, not labels, and sees face-name references', () => {
    const doc = plateDoc();
    (doc.features[1] as unknown as Record<string, unknown>).name = 'F1';
    assert.deepEqual(referencers(doc, 'F1'), ['F2']);
    const labelOnly = { ...doc, features: [doc.features[0], { type: 'extrude', op: 'add', sketch: 'X', depth: 1, id: 'F2', name: 'F1', group: 'F1' }] } as typeof doc;
    assert.deepEqual(referencers(labelOnly, 'F1'), []);
    const faceRef = { ...doc, features: [doc.features[0], { type: 'fillet', id: 'F3', radius: 1, edges: [{ faces: ['F1.C1', 'F1.C2'], at: [0, 0, 0] }] }] } as typeof doc;
    assert.deepEqual(referencers(faceRef, 'F1'), ['F3']);
    assert.deepEqual(referencers(faceRef, 'F10'), []);
  });
});

describe('references in an assembly: an inserted part keeps its own ids', () => {
  // three components whose parts all use F1..F3 inside, as parts do; a mate between F3 and F1
  const part = () => ({ ...emptyPart('p'), features: [
    { type: 'sketch', id: 'F1', plane: { kind: 'std', id: 'front' }, points: [], entities: [], constraints: [] },
    { type: 'extrude', id: 'F2', op: 'add', sketch: 'F1', end: 'blind', depth: 5 },
    { type: 'fillet', id: 'F3', radius: 1, edges: [{ faces: ['F2.C0', 'F2.S.e1'], at: [0, 0, 0] }] },
    { type: 'connector', id: 'F4', anchor: { kind: 'face', id: 'F2.C1' } },
  ], seq: 5 });
  const insert = (id: string) => ({ type: 'insertPart', id, name: id, part: part() });
  const assembly = (...extra: Array<Record<string, unknown>>) => ({ ...emptyPart('a'), features: [insert('F1'), insert('F2'), insert('F3'), ...extra], seq: 20 }) as unknown as ReturnType<typeof emptyPart>;
  const mate = { type: 'mate', id: 'F5', kind: 'coincident', a: 'F2.C0@F3.1', b: 'F2.C1@F1.1' };
  const ids = (s: Session) => s.document.features.map((f) => f.id);

  it('a component is not referenced by the features inside other components', async () => {
    const s = new Session(assembly(), fake(), 't', 'tag');
    for (const id of ['F1', 'F2', 'F3']) assert.deepEqual(referencers(s.document, id), []);
    const r = await s.edit([{ op: 'remove', id: 'F3' }]);
    assert.equal(r.ok, true, r.schemaError);
    assert.deepEqual(ids(s), ['F1', 'F2']);
  });

  it('cascade does not take other components with a component or a mate', async () => {
    const s = new Session(assembly(mate), fake(), 't', 'tag');
    assert.equal((await s.edit([{ op: 'remove', id: 'F5', cascade: true }])).ok, true);
    assert.deepEqual(ids(s), ['F1', 'F2', 'F3']);
    assert.equal((await s.edit([{ op: 'remove', id: 'F1', cascade: true }])).ok, true);
    assert.deepEqual(ids(s), ['F2', 'F3']);
  });

  it('mates, their face names and patterns still reference the component', async () => {
    const stretch = { type: 'mate', id: 'F6', kind: 'stretch', part: 'F2', toA: 'F1.C0@F2.1|F1.S.e1@F2.1', toB: 'F9.C0' };
    const doc = assembly(mate, stretch, { type: 'lpattern', id: 'F7', bodies: [{ face: 'F2.C0@F3.1' }] });
    assert.deepEqual(referencers(doc, 'F1'), ['F5']);
    assert.deepEqual(referencers(doc, 'F2'), ['F6']);
    assert.deepEqual(referencers(doc, 'F3'), ['F5', 'F7']);
    // a face of a patterned component belongs to the component and to the pattern
    const patterned = assembly({ type: 'mate', id: 'F8', a: 'F2.C0@F5.1@F3.1@F7.2', b: 'F12.C0' });
    assert.deepEqual(['F1', 'F2', 'F3', 'F5', 'F7', 'F12'].map((id) => referencers(patterned, id).length), [0, 0, 1, 0, 1, 1]);
    const s = new Session(doc, fake(), 't', 'tag');
    assert.match((await s.edit([{ op: 'remove', id: 'F1' }])).schemaError ?? '', /still referenced by F5/);
    assert.equal((await s.edit([{ op: 'remove', id: 'F3', cascade: true }])).ok, true);
    assert.deepEqual(ids(s), ['F1', 'F2', 'F6']);
  });

  it('a batch may remove the mates and then their component', async () => {
    const s = new Session(assembly(mate), fake(), 't', 'tag');
    assert.equal((await s.edit([{ op: 'remove', id: 'F3' }, { op: 'remove', id: 'F5' }])).ok, false);
    const r = await s.edit([{ op: 'remove', id: 'F5' }, { op: 'remove', id: 'F3' }]);
    assert.equal(r.ok, true, r.schemaError);
    assert.deepEqual(ids(s), ['F1', 'F2']);
  });

  it('a connector id inside a component is not a root feature', () => {
    const at = (a: Record<string, unknown>) => assembly({ type: 'connector', id: 'F9', anchor: { kind: 'std', id: 'top' } }, { type: 'mate', id: 'F5', kind: 'fastened', a, b: { kind: 'connector', id: 'F9' } });
    const named = at({ kind: 'connector', id: 'F4', component: 'F2' });
    named.features.push({ type: 'fillet', id: 'F4', radius: 1, edges: [] } as never);
    assert.deepEqual(referencers(named, 'F4'), []);
    assert.deepEqual(referencers(named, 'F2'), ['F5']);
    assert.deepEqual(referencers(named, 'F9'), ['F5']);
    // without `component` a mate takes the one component before it that has the connector
    const one = at({ kind: 'connector', id: 'F4' });
    one.features.splice(0, 2);
    assert.deepEqual(referencers(one, 'F3'), ['F5']);
  });
});

describe('connector references follow the kernel', () => {
  // the part has a connector F4, and so has the assembly
  const part = () => ({ ...emptyPart('p'), features: [{ type: 'box', id: 'F1' }, { type: 'connector', id: 'F4', anchor: { kind: 'std', id: 'top' } }], seq: 5 });
  const insert = (id: string, extra = {}) => ({ type: 'insertPart', id, part: part(), ...extra });
  const root = { type: 'connector', id: 'F4', anchor: { kind: 'std', id: 'front' } };
  const other = { type: 'connector', id: 'F5', anchor: { kind: 'std', id: 'right' } };
  const onRoot = { type: 'connector', id: 'F9', anchor: { kind: 'connector', id: 'F4' } };
  const mate = { type: 'mate', id: 'F20', kind: 'fastened', a: { kind: 'connector', id: 'F4' }, b: { kind: 'connector', id: 'F5' } };
  const session = (...features: unknown[]) => new Session({ ...emptyPart('a'), features, seq: 30 } as ReturnType<typeof emptyPart>, fake(), 't', 'tag');
  const ids = (s: Session) => s.document.features.map((f) => f.id);
  const remove = (s: Session, id: string, cascade = false) => s.edit([{ op: 'remove', id, cascade }]);

  it('a mate binds no component that comes after it or is suppressed', async () => {
    for (const s of [session(root, other, mate, insert('F11')), session(insert('F11', { suppressed: true }), root, other, mate)]) {
      assert.deepEqual(referencers(s.document, 'F11'), []);
      assert.deepEqual(referencers(s.document, 'F4'), ['F20']);
      assert.equal((await remove(s, 'F11', true)).ok, true);
      assert.deepEqual(ids(s), ['F4', 'F5', 'F20']);
    }
    const twin = session(insert('F10'), other, mate, insert('F11'));
    assert.deepEqual(referencers(twin.document, 'F10'), ['F20']);
    assert.deepEqual(referencers(twin.document, 'F11'), []);
  });

  it('a connector anchored on a root connector holds it, frozen frame or not', async () => {
    for (const anchored of [onRoot, { ...onRoot, frozenFrame: { o: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } }]) {
      const s = session(insert('F10'), root, anchored);
      assert.deepEqual(referencers(s.document, 'F4'), ['F9']);
      assert.match((await remove(s, 'F4')).schemaError ?? '', /still referenced by F9/);
    }
  });

  it('removing a component leaves a root connector anchored on a root connector', async () => {
    const s = session(insert('F10'), root, onRoot);
    assert.deepEqual(referencers(s.document, 'F10'), []);
    assert.equal((await remove(s, 'F10', true)).ok, true);
    assert.deepEqual(ids(s), ['F4', 'F9']);
  });

  it('cascade removing a root connector takes its mate', async () => {
    const s = session(other, root, mate, insert('F11'));
    assert.equal((await remove(s, 'F4', true)).ok, true);
    assert.deepEqual(ids(s), ['F5', 'F11']);
  });

  it('a batch is checked against the document its earlier ops leave', async () => {
    const box = (id: string) => ({ type: 'box', id });
    const s = session(box('F1'), box('F2'), { type: 'connector', id: 'F5', anchor: { kind: 'face', id: 'F1.C1' }, note: 'F2.C1' });
    const r = await s.edit([{ op: 'set', id: 'F5', path: 'note', value: '' }, { op: 'remove', id: 'F2', cascade: true }, { op: 'remove', id: 'F1' }]);
    assert.match(r.schemaError ?? '', /still referenced by F5/);
    assert.deepEqual(ids(s), ['F1', 'F2', 'F5']);
  });

  it('a batch cannot move, set or replace a feature an earlier op removed', async () => {
    const box = (id: string) => ({ type: 'box', id });
    for (const then of [{ op: 'move', id: 'F1', to: 0 }, { op: 'set', id: 'F1', path: 'name', value: 'x' }, { op: 'replace', id: 'F1', feature: box('F1') }]) {
      const s = session(box('F1'), box('F2'), box('F3'), box('F4'));
      const r = await s.edit([{ op: 'remove', id: 'F2' }, { op: 'remove', id: 'F1' }, then as never]);
      assert.equal(r.schemaError, 'unknown feature F1', then.op);
      assert.deepEqual(ids(s), ['F1', 'F2', 'F3', 'F4']);
    }
  });
});
