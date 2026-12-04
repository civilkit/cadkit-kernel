// Example SubD parts, made with the part-model cage helpers (packages/part-model/src/subd.ts).
// usage: node --experimental-strip-types tools/subd/examples.mjs [out dir]   (default tools/subd/examples)
//        node tools/subd/examples.mjs --check <kernel.wasm>   regenerates each example and prints the conversion report
import { mkdirSync, writeFileSync, readFileSync, readdirSync } from 'node:fs';
import { join, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const args = process.argv.slice(2);

const part = (name, features) => ({ format: 'ck-part', version: 1, bodyRules: 2, name, features, seq: features.length + 1 });
const subdF = (id, d, extra = {}) => ({ type: 'subd', id, op: 'add', ...d, level: 1, ...extra });

async function make(out) {
  const s = await import('../../packages/part-model/src/subd.ts');
  mkdirSync(out, { recursive: true });
  const ex = {};
  const topOf = (c) => c.faces.map((q, i) => (q.every((p) => c.points[p][2] > 0) ? i : -1)).filter((i) => i >= 0);

  // 1. a soft box with a creased top rim
  {
    const c = s.boxCage([40, 30, 20], [2, 2, 1]);
    const rim = s.cageEdges(c).filter(([a, b]) => c.points[a][2] > 0 && c.points[b][2] > 0 && (Math.abs(c.points[a][0]) === 20 || Math.abs(c.points[a][1]) === 15) && (Math.abs(c.points[b][0]) === 20 || Math.abs(c.points[b][1]) === 15) && !(c.points[a][0] !== c.points[b][0] && c.points[a][1] !== c.points[b][1]));
    ex['subd-creased-box'] = part('SubD creased box', [subdF('F1', s.setCreases({ cage: c }, rim))]);
  }
  // 2. a boss: the middle of a 3 x 3 top extruded twice, the second time narrower
  {
    let d = { cage: s.boxCage([45, 45, 15], [3, 3, 1]) };
    const mid = topOf(d.cage).find((f) => Math.abs(s.faceCentroid(d.cage, f)[0]) < 1e-9 && Math.abs(s.faceCentroid(d.cage, f)[1]) < 1e-9);
    let r = s.extrudeFaces(d, [mid], 12);
    d = r.data;
    const pts = s.pointsOf(d, { faces: r.faces });
    const c0 = s.faceCentroid(d.cage, r.faces[0]);
    d = { ...d, cage: { ...d.cage, points: d.cage.points.map((p, i) => (pts.includes(i) ? [c0[0] + (p[0] - c0[0]) * 0.6, c0[1] + (p[1] - c0[1]) * 0.6, p[2]] : p)) } };
    r = s.extrudeFaces(d, r.faces, 8);
    ex['subd-boss'] = part('SubD boss', [subdF('F1', r.data)]);
  }
  // 3. a cylinder cage with an edge loop near each end (tighter ends)
  {
    let d = { cage: s.cylinderCage(15, 40, 8, 1) };
    const side = s.cageEdges(d.cage).find(([a, b]) => Math.abs(d.cage.points[a][2] - d.cage.points[b][2]) > 1);
    d = s.insertEdgeLoop(d, side, 0.15);
    const side2 = s.cageEdges(d.cage).find(([a, b]) => Math.abs(d.cage.points[a][2] - d.cage.points[b][2]) > 30);
    d = s.insertEdgeLoop(d, side2, 0.85);
    ex['subd-rounded-cylinder'] = part('SubD rounded cylinder', [subdF('F1', d)]);
  }
  // 4. a ball with a box cut from it (the boolean works on the converted faces)
  {
    ex['subd-ball-cut'] = part('SubD ball cut', [subdF('F1', { cage: s.sphereCage(20) }), { type: 'box', id: 'F2', op: 'cut', center: [15, 15, 15], size: [30, 30, 30] }]);
  }
  for (const [name, p] of Object.entries(ex)) {
    for (const f of p.features) if (f.type === 'subd') { const e = s.checkCage(f.cage); if (e.length) throw new Error(`${name}: ${e.join('; ')}`); }
    writeFileSync(join(out, name + '.ckpart'), JSON.stringify(p, null, 1) + '\n');
    console.log('wrote', join(out, name + '.ckpart'));
  }
}

async function check(wasm, dir) {
  const { Kernel } = await import('../kernel.mjs');
  const k = new Kernel(new WebAssembly.Module(readFileSync(wasm)));
  for (const f of readdirSync(dir).filter((x) => x.endsWith('.ckpart')).sort()) {
    const p = JSON.parse(readFileSync(join(dir, f), 'utf8'));
    const t = performance.now();
    const r = JSON.parse(k.request(JSON.stringify({ id: 1, msg: { type: 'regen', tag: 'main', part: p } })).json).result;
    const ms = performance.now() - t;
    const m = JSON.parse(k.request(JSON.stringify({ id: 2, msg: { type: 'massProps', tag: 'main' } })).json);
    const v = JSON.parse(k.request(JSON.stringify({ id: 3, msg: { type: 'validate', tag: 'main' } })).json);
    const rep = (r.subd ?? []).map((x) => `${x.id}: ${x.faces} faces (${x.exactFaces} exact), max deviation ${x.maxDeviation.toExponential(2)} mm, normal jump ${x.normalJumpDeg.toFixed(2)} deg`);
    console.log(f, `${ms.toFixed(0)} ms`, 'errors', JSON.stringify(r.errors ?? []), 'volume', m.result?.volume?.toFixed?.(3), 'validate', JSON.stringify(v.result ?? v.error).slice(0, 200), rep.join('; '));
  }
}

if (args[0] === '--check') await check(args[1], args[2] ?? join(here, 'examples'));
else await make(args[0] ?? join(here, 'examples'));
