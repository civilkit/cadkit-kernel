// The subd feature in the kernel wasm: regen time (convert + B-rep + tessellate for display) and the stateless
// subdMesh (limit mesh, no B-rep), on box / ball / cylinder / blob cages of about 50, 200, 1000 and 10000 faces.
// usage: node --experimental-strip-types tools/subd/bench_wasm.mjs <kernel.wasm> [sizes comma separated] [levels]
import { readFileSync } from 'node:fs';
import { Kernel } from '../kernel.mjs';

const [wasm, sizesArg, levelsArg] = process.argv.slice(2);
const s = await import('../../packages/part-model/src/subd.ts');
const k = new Kernel(new WebAssembly.Module(readFileSync(wasm)));
const req = (msg) => JSON.parse(k.request(JSON.stringify({ id: 1, msg })).json);
const sizes = (sizesArg ?? '50,200,1000,10000').split(',').map(Number);
const levels = (levelsArg ?? '1,2').split(',').map(Number);

function cage(kind, faces) {
  const n = Math.max(2, Math.round(Math.sqrt(faces / 6)));
  const c = s.boxCage([60, 60, 60], [n, n, n]);
  if (kind === 'box') return c;
  if (kind === 'ball') return { ...c, points: c.points.map((p) => { const l = Math.hypot(...p); return p.map((x) => (x / l) * 40); }) };
  if (kind === 'blob') return { ...c, points: c.points.map(([x, y, z]) => { const f = 1 + 0.15 * Math.sin(x * 0.2) * Math.cos(y * 0.15); return [x * f, y * f, z * f + (0.02 * x * y) / 6]; }) };
  const sides = Math.max(4, Math.round(Math.sqrt(faces)));
  return s.cylinderCage(25, 60, sides, Math.max(1, Math.floor(faces / sides)));
}

for (const kind of ['box', 'ball', 'cylinder', 'blob']) {
  for (const size of sizes) {
    const c = cage(kind, size);
    for (const level of levels) {
      const part = { format: 'ck-part', version: 1, bodyRules: 2, features: [{ type: 'subd', id: 'F1', op: 'add', cage: c, level }], seq: 2 };
      let t = performance.now();
      const r = req({ type: 'regen', tag: `b-${kind}-${size}-${level}`, part });
      const tRegen = performance.now() - t;
      const res = r.result ?? {};
      const rep = (res.subd ?? [])[0] ?? {};
      const tri = res.body?.mesh?.triFace;
      const tris = Array.isArray(tri) ? tri.length : (tri?.len ?? tri?.length ?? JSON.stringify(tri ?? null).slice(0, 60));
      t = performance.now();
      const m = req({ type: 'subdMesh', cage: c, steps: level + 1 });
      const tMesh = performance.now() - t;
      console.log(`${kind.padEnd(8)} cage ${String(c.faces.length).padStart(6)} faces level ${level}: regen ${tRegen.toFixed(0)} ms, ${rep.faces} B-rep faces (${rep.exactFaces} exact, fit ${rep.fit}), display triangles ${tris}, errors ${JSON.stringify(res.errors ?? r.error ?? [])} | subdMesh ${level + 1} steps: ${m.result?.triangles} triangles in ${tMesh.toFixed(0)} ms${m.error ? ' ' + JSON.stringify(m.error) : ''} | heap ${(process.memoryUsage().rss / 1e6).toFixed(0)} MB rss`);
    }
  }
}
