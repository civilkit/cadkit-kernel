import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { existsSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { meshFromBody } from './mesh.js';
import { inflateSync } from 'node:zlib';
import { renderMesh, renderTurntable, turntableAzimuths, ISO_ELEVATION_DEG } from './render.js';
import { cameraAt } from './raster.js';
import type { MeshData } from './mesh.js';
import { defaultWasmPath as wasmPath } from '../../kernel-client/src/worker.js';

const OUT = process.env.CK_RENDER_OUT ?? null;

describe('render live', { skip: !existsSync(wasmPath()) && 'no wasm built' }, () => {
  it('renders the plate with a highlighted cap and legend', async () => {
    const { createWorkerKernel } = await import('../../kernel-client/src/worker.js');
    const { Part } = await import('../../builder/src/index.js');
    const p = new Part('Plate');
    const base = p.sketch('Outline', 'front', (sk) => sk.rect(0, 0, 100, 60));
    p.extrude({ sketch: base, op: 'add', end: 'blind', depth: 10 });
    const k = await createWorkerKernel();
    try {
      const r = await k.request({ type: 'regen', tag: 't', part: p.toJSON() });
      const body = (r.result as { body: Parameters<typeof meshFromBody>[0] }).body;
      const mesh = meshFromBody(body);
      assert.ok(mesh.faceIds.includes('F2.C1'));
      const out = renderMesh(mesh, { width: 320, height: 240, view: 'iso', highlights: ['F2.C1', 'nope'] });
      assert.deepEqual(out.png.subarray(0, 4), Buffer.from([137, 80, 78, 71]));
      assert.equal(out.legend.length, 1); // unknown ids ignored
      assert.equal(out.legend[0].face, 'F2.C1');
      // Highlight colour is actually on screen (scan above the legend strip).
      const [hr, hg, hb] = out.legend[0].color;
      let hits = 0;
      const frame = (await import('./raster.js')).renderTriangles(mesh, 'iso', 320, 240, new Map([[mesh.faceIds.indexOf('F2.C1'), out.legend[0].color]]));
      for (let i = 0; i < 320 * 220; i++) {
        if (frame.rgb[i * 3] === hr && frame.rgb[i * 3 + 1] === hg && frame.rgb[i * 3 + 2] === hb) hits++;
      }
      assert.ok(hits > 100, `only ${hits} highlight pixels`);
      if (OUT) writeFileSync(path.join(OUT, 'plate-iso.png'), out.png);
    } finally {
      await k.close();
    }
  });
});

/** Closed box mesh, one face id per side (normals outward). */
function boxMesh(min: number[], max: number[]): MeshData {
  const pos: number[] = [], nrm: number[] = [], tf: number[] = [];
  const faceIds: string[] = [];
  for (let axis = 0; axis < 3; axis++) {
    for (const side of [0, 1]) {
      const u = (axis + 1) % 3, v = (axis + 2) % 3;
      const corner = (a: number, b: number): number[] => {
        const p = [0, 0, 0];
        p[axis] = side ? max[axis] : min[axis];
        p[u] = a ? max[u] : min[u];
        p[v] = b ? max[v] : min[v];
        return p;
      };
      const n = [0, 0, 0]; n[axis] = side ? 1 : -1;
      const quad = [corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 0), corner(1, 1), corner(0, 1)];
      for (const q of quad) { pos.push(...q); nrm.push(...n); }
      tf.push(faceIds.length, faceIds.length);
      faceIds.push(`${side ? '+' : '-'}${'XYZ'[axis]}`);
    }
  }
  return { positions: new Float32Array(pos), normals: new Float32Array(nrm), triFace: new Int32Array(tf), faceIds };
}

/** Decode the encoder's own PNG (single IDAT, filter 0) back to rgb. */
function decodePng(png: Buffer): { w: number; h: number; rgb: Uint8Array } {
  const w = png.readUInt32BE(16), h = png.readUInt32BE(20);
  const len = png.readUInt32BE(33);
  assert.equal(png.toString('latin1', 37, 41), 'IDAT');
  const raw = inflateSync(png.subarray(41, 41 + len));
  const rgb = new Uint8Array(w * h * 3);
  for (let y = 0; y < h; y++) rgb.set(raw.subarray(y * (1 + w * 3) + 1, (y + 1) * (1 + w * 3)), y * w * 3);
  return { w, h, rgb };
}

describe('turntable', () => {
  // Long, off-origin box so the silhouette changes with azimuth.
  const mesh = boxMesh([100, 50, 0], [160, 70, 15]);

  it('azimuths step 360/frames with no duplicate end frame', () => {
    const a = turntableAzimuths({ frames: 12, startAzimuthDeg: 10 });
    assert.equal(a.length, 12);
    a.forEach((x, k) => assert.ok(Math.abs(x - (10 + 30 * k) % 360) < 1e-9));
    assert.equal(new Set(a.map((x) => x.toFixed(6))).size, 12);
    // Frame N would be start + 360: the same pose as frame 0.
    const n = cameraAt({ azimuthDeg: 10 + 360, elevationDeg: 25 }), z = cameraAt({ azimuthDeg: a[0], elevationDeg: 25 });
    n.dir.forEach((x, i) => assert.ok(Math.abs(x - z.dir[i]) < 1e-12));
    const cw = turntableAzimuths({ frames: 4, startAzimuthDeg: 0, direction: 'cw' });
    assert.deepEqual(cw, [0, 270, 180, 90]);
    assert.deepEqual(turntableAzimuths({ frames: 1 }), [45]);
  });

  it('refuses invalid input before drawing', () => {
    for (const frames of [0, -3, 2.5, NaN, Infinity]) {
      assert.throws(() => renderTurntable(mesh, { frames }), RangeError, String(frames));
    }
    assert.throws(() => renderTurntable(mesh, { frames: '12' as never }), RangeError);
    assert.throws(() => renderTurntable(mesh, { frames: 4, elevationDeg: 91 }), RangeError);
    assert.throws(() => renderTurntable(mesh, { frames: 4, elevationDeg: NaN }), RangeError);
    assert.throws(() => renderTurntable(mesh, { frames: 4, startAzimuthDeg: Infinity }), RangeError);
    assert.throws(() => renderTurntable(mesh, { frames: 4, direction: 'up' as never }), RangeError);
    assert.throws(() => renderMesh(mesh, { view: { azimuthDeg: 0, elevationDeg: -100 } }), RangeError);
  });

  it('named views and angle objects both work in renderMesh', () => {
    const named = renderMesh(mesh, { width: 64, height: 48, view: 'iso' });
    const angled = renderMesh(mesh, { width: 64, height: 48, view: { azimuthDeg: 45, elevationDeg: ISO_ELEVATION_DEG } });
    const a = decodePng(named.png).rgb, b = decodePng(angled.png).rgb;
    let diff = 0;
    for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) diff++;
    assert.ok(diff <= 0.001 * a.length, `${diff} bytes differ`); // equal up to rounding at edges
  });

  it('renders a 12-frame spin with a fixed fit, model inside every frame, frames differ', () => {
    const W = 160, H = 120;
    const frames = renderTurntable(mesh, { frames: 12, elevationDeg: 25, width: W, height: H });
    assert.equal(frames.length, 12);
    const seen = new Set<string>();
    for (const f of frames) {
      assert.deepEqual(f.fit, frames[0].fit, 'fit changed between frames');
      assert.equal(f.width, W); assert.equal(f.height, H);
      const { rgb } = decodePng(f.png);
      let x0 = W, x1 = -1, y0 = H, y1 = -1, n = 0;
      for (let y = 0; y < H; y++) {
        for (let x = 0; x < W; x++) {
          const i = (y * W + x) * 3;
          if (rgb[i] === 16 && rgb[i + 1] === 22 && rgb[i + 2] === 30) continue;
          n++;
          x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y);
        }
      }
      assert.ok(n > 500, `frame ${f.index}: only ${n} model pixels`);
      assert.ok(x0 > 0 && y0 > 0 && x1 < W - 1 && y1 < H - 1, `frame ${f.index} touches the edge: ${[x0, y0, x1, y1]}`);
      seen.add(Buffer.from(rgb).toString('base64'));
      if (OUT) writeFileSync(path.join(OUT, `turntable-${String(f.index).padStart(2, '0')}.png`), f.png);
    }
    assert.equal(seen.size, 12, 'some frames are identical');
  });
});
