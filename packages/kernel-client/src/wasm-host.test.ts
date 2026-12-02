import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { existsSync, readFileSync } from 'node:fs';
import { WasmHost, linkImports, u32 } from './wasm-host.js';
import { defaultWasmPath } from './worker.js';
import { decodeReply, encodeRequest, type KernelProgress } from './protocol.js';
import { Part } from '../../builder/src/index.js';

describe('WasmHost', { skip: !existsSync(defaultWasmPath()) && 'no wasm built' }, () => {
  it('regens a plate and reboots after a trap-free call sequence', () => {
    const host = new WasmHost(new WebAssembly.Module(readFileSync(defaultWasmPath())));
    assert.ok(host.commit.length > 0);
    const p = new Part('Plate');
    p.extrude({ sketch: p.sketch('S', 'front', (s) => s.rect(0, 0, 10, 10)), op: 'add', end: 'blind', depth: 5 });
    const r = host.call(encodeRequest(1, { type: 'regen', tag: 't', part: p.toJSON() }));
    assert.equal(r.ok, true);
  });
});

describe('WasmHost progress', { skip: !existsSync(defaultWasmPath()) && 'no wasm built' }, () => {
  // 25 sketch + extrude pairs: 50 features. A stepping clock (+40 ms per read) makes the 250 ms throttle fire
  // mid-run and keeps the reply deterministic (its "ms" fields come from the same clock).
  const part = () => {
    const p = new Part('Strip');
    for (let k = 0; k < 25; k++) {
      p.extrude({ sketch: p.sketch(`S${k}`, 'front', (s) => s.rect(20 * k, 0, 10, 10)), op: 'add', end: 'blind', depth: 5 });
    }
    return p.toJSON();
  };
  const stepping = () => { let t = 0; return () => (t += 40); };
  const wasm = () => new WebAssembly.Module(readFileSync(defaultWasmPath()));

  it('posts rising indices that end at n, and the reply is byte-identical with and without a callback', () => {
    const body = encodeRequest(1, { type: 'regen', tag: 't', part: part() });
    assert.equal((JSON.parse(body).msg.part.features as unknown[]).length, 50);
    const mod = wasm();
    const plain = new WasmHost(mod, { now: stepping() }).callRaw(body);
    const seen: KernelProgress[] = [];
    const host = new WasmHost(mod, { now: stepping() });
    assert.deepEqual(host.stubbed, []);
    const withCb = host.callRaw(body, { onProgress: (p) => seen.push(p) });
    assert.deepEqual(Buffer.from(withCb), Buffer.from(plain));
    assert.ok(seen.length >= 3, `posts: ${seen.map((p) => p.i).join(',')}`);
    assert.ok(seen.length < 50, 'throttled');
    for (let k = 1; k < seen.length; k++) assert.ok(seen[k].i > seen[k - 1].i, `rising: ${seen.map((p) => p.i).join(',')}`);
    assert.equal(seen[0].i, 0);
    assert.equal(seen.at(-1)!.i, 50);
    assert.equal(seen.at(-2)!.i, 49, 'the last feature is always posted');
    for (const p of seen) {
      assert.equal(p.n, 50);
      assert.equal(p.reused, 0);
      assert.equal(p.phase, 'regen');
      assert.ok(typeof p.id === 'string' && typeof p.type === 'string' && typeof p.ms === 'number');
    }
    assert.ok(seen.at(-1)!.ms > seen[0].ms);
    assert.equal(decodeReply(withCb).value && (decodeReply(withCb).value as { ok: boolean }).ok, true);
  });

  it('a regen resumed from the cache starts at the resumed index', () => {
    const host = new WasmHost(wasm(), { now: stepping() });
    const doc = part();
    assert.equal(host.call(encodeRequest(1, { type: 'regen', tag: 't', part: doc })).ok, true);
    // change the last extrude only: the regen cache resumes near the end
    const features = doc.features as Array<Record<string, unknown>>;
    features[49] = { ...features[49], depth: 7 };
    const seen: KernelProgress[] = [];
    assert.equal(host.call(encodeRequest(2, { type: 'regen', tag: 't', part: doc }), { onProgress: (p) => seen.push(p) }).ok, true);
    assert.ok(seen.length >= 1);
    assert.equal(seen.at(-1)!.i, 50);
    assert.ok(seen[0].i > 0 && seen[0].i === seen[0].reused, `first post ${JSON.stringify(seen[0])}`);
  });
});

describe('u32', () => {
  it('turns a wasm i32 above 2 GiB (read as negative) into its unsigned pointer', () => {
    assert.equal(u32(8), 8);
    assert.equal(u32(-2147483648), 2147483648);
    assert.equal(u32(-1), 4294967295);
    assert.equal(u32(0x80001000 | 0), 0x80001000);
  });
});

/** A module that imports `env.ck_future: () -> i32` and exports `f` calling it (hand-assembled, no toolchain needed). */
const FUTURE = new Uint8Array([
  0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00,
  0x01, 0x05, 0x01, 0x60, 0x00, 0x01, 0x7f, // type 0: () -> i32
  0x02, 0x11, 0x01, 0x03, 0x65, 0x6e, 0x76, 0x09, 0x63, 0x6b, 0x5f, 0x66, 0x75, 0x74, 0x75, 0x72, 0x65, 0x00, 0x00, // import env.ck_future
  0x03, 0x02, 0x01, 0x00, // func 1: type 0
  0x07, 0x05, 0x01, 0x01, 0x66, 0x00, 0x01, // export "f" = func 1
  0x0a, 0x06, 0x01, 0x04, 0x00, 0x10, 0x00, 0x0b, // f: call 0
]);

describe('linkImports', () => {
  it('fills an import the host does not know with a no-op returning 0, so a newer wasm still links', () => {
    const mod = new WebAssembly.Module(FUTURE);
    assert.throws(() => new WebAssembly.Instance(mod, { env: {} }), WebAssembly.LinkError);
    const { imports, stubbed } = linkImports(mod, { env: { ck_now: () => 1 } });
    assert.deepEqual(stubbed, ['env.ck_future']);
    const f = new WebAssembly.Instance(mod, imports).exports.f as () => number;
    assert.equal(f(), 0);
  });

  it('keeps what the host gives', () => {
    const mod = new WebAssembly.Module(FUTURE);
    const { imports, stubbed } = linkImports(mod, { env: { ck_future: () => 7 } });
    assert.deepEqual(stubbed, []);
    assert.equal((new WebAssembly.Instance(mod, imports).exports.f as () => number)(), 7);
  });
});

describe('PendingCalls progress', () => {
  it('passes progress to the waiting call only, and drops it once the call is settled', async () => {
    const { PendingCalls } = await import('./pending.js');
    const p = new PendingCalls();
    const seen: number[] = [];
    const a = p.open((e) => seen.push(e.i));
    const b = p.open();
    const ev = (i: number) => ({ i, n: 3, reused: 0, id: 'F' + i, name: '', type: 'sketch', ms: 0, phase: 'regen' });
    p.progress(a.id, ev(0));
    p.progress(b.id, ev(9));
    p.progress(a.id, ev(3));
    p.settle(a.id, { ok: true });
    p.progress(a.id, ev(4));
    assert.deepEqual(seen, [0, 3]);
    assert.deepEqual(await a.reply, { ok: true });
  });

  it('a throwing listener does not break the call', async () => {
    const { PendingCalls } = await import('./pending.js');
    const p = new PendingCalls();
    const a = p.open(() => { throw new Error('ui bug'); });
    p.progress(a.id, { i: 0, n: 1, reused: 0, id: 'F1', name: '', type: 'x', ms: 0, phase: 'regen' });
    p.settle(a.id, { ok: true });
    assert.deepEqual(await a.reply, { ok: true });
  });
});
