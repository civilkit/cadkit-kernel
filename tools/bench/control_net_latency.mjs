// Control-net drag latency through the wasm (docs/spike-control-net-latency.md).
//   node tools/bench/control_net_latency.mjs --wasm <ck_wasm.wasm> [--steps 30] [--only a1,b_chain] [--json out.json]
// Per case: a cold regen, then a drag (each step a new value of the dragged number, the regen cache warm from the step
// before, as the app sends it: the whole document in a `regen` request), the same drag with `noView` (regen only, no
// display meshes), and one `debug` regen (cache off) whose trace splits the time by feature type and the view snapshot.
// Times: `host` = request string + wasm call + reply copy + JSON.parse of the reply; `kernel` = the reply's own `ms`.
import fs from 'fs';
import path from 'path';
import { fileURLToPath } from 'url';
import { Kernel } from '../kernel.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));
const arg = (k, d) => { const i = process.argv.indexOf(k); return i > 0 ? process.argv[i + 1] : d; };
const wasm = arg('--wasm');
if (!wasm) { console.error('--wasm <ck_wasm.wasm> required'); process.exit(64); }
const STEPS = +arg('--steps', 30), WARM = 2;
const only = arg('--only', '').split(',').filter(Boolean);
const dir = arg('--cases', path.join(here, '..', 'cases', 'latency'));
const cases = JSON.parse(fs.readFileSync(path.join(dir, 'cases.json'), 'utf8')).filter((c) => !only.length || only.some((o) => c.name.startsWith(o)));
const mod = new WebAssembly.Module(fs.readFileSync(wasm));
const q = (a, p) => { const s = [...a].sort((x, y) => x - y); return s[Math.min(s.length - 1, Math.floor(p * (s.length - 1) + 0.5))]; };
const f1 = (x) => (x == null || Number.isNaN(x) ? '-' : x.toFixed(1));

function request(k, id, text, opts) {
  const t0 = performance.now();
  const body = `{"id":${id},"msg":{"type":"regen","tag":"main","part":${text},"opts":${JSON.stringify(opts)}}}`;
  const r = k.request(body);
  const t1 = performance.now();
  if (r.trap) return { trap: r.trap };
  const j = JSON.parse(r.json);
  const t2 = performance.now();
  return { j, host: t2 - t0, call: t1 - t0, parse: t2 - t1, reqBytes: body.length, replyBytes: r.total };
}

const out = { wasm: path.basename(wasm), steps: STEPS, cases: [] };
for (const c of cases) {
  const base = fs.readFileSync(path.join(dir, c.file), 'utf8');
  const at = (k) => base.replace(c.drag.text, c.drag.key + (c.drag.base + c.drag.step * k).toFixed(4) + c.drag.close);
  const k = new Kernel(mod, { now: () => performance.now() });
  const ping = JSON.parse(k.request('{"id":0,"msg":{"type":"ping"}}').json).result;
  if (c === cases[0]) console.log(`wasm ${path.basename(wasm)} build ${ping.build || 'unknown'} (${k.commit()}), node ${process.version}, ${STEPS} drag steps after ${WARM} warm-up steps; times in ms`);
  const cold = request(k, 1, base, { cacheStats: true });
  if (cold.trap) { console.log(`${c.name}: TRAP ${cold.trap}`); out.cases.push({ name: c.name, trap: cold.trap }); continue; }
  const res = cold.j.result || {};
  const errors = (res.errors || []).map((e) => `${e[0]}:${e[1].code}`);
  const surfaces = (res.surfaces || []).length, faces = (res.body?.faces?.length || 0) + (res.surfaces || []).reduce((s, x) => s + (x[1].faces?.length || 0), 0);
  const drag = (opts, n, from) => {
    const rows = [];
    for (let s = 0; s < n + WARM; s++) {
      const r = request(k, 10 + s, at(from + s), { cacheStats: true, ...opts });
      if (r.trap) { rows.push({ trap: r.trap }); break; }
      const st = r.j.result?.cacheStats || {};
      if (s >= WARM) rows.push({ host: r.host, kernel: r.j.ms, parse: r.parse, ran: st.ranFeatures, reused: st.reusedFeatures, tessLookups: st.tessFaceLookups, tessHits: st.tessFaceHits, replyBytes: r.replyBytes, reqBytes: r.reqBytes, errors: (r.j.result?.errors || []).length });
    }
    return rows;
  };
  const view = drag({}, STEPS, 1);
  const noView = drag({ noView: true }, Math.max(5, STEPS >> 1), 1.5);   // half steps: values between the drag's, never seen
  // one traced regen (the trace turns the regen cache off: every feature runs, the meshes are made from scratch)
  const tr = (() => { const r = k.request(`{"id":98,"msg":{"type":"regen","tag":"main","debug":true,"part":${at(STEPS / 2 + 0.25)},"opts":{}}}`); return r.trap ? [] : JSON.parse(r.json).trace || []; })();
  const byType = {};
  let regenMs = 0, snapMs = 0, tessMs = 0;
  for (const s of tr) {
    if (s.depth === 0 && s.label.startsWith('regenerate')) regenMs += s.ms;
    else if (s.depth === 0 && s.label.startsWith('snapshot')) snapMs += s.ms;
    else if (s.label.startsWith('tessellate')) tessMs += s.ms;
    else if (s.depth === 1) { const ty = (s.label.split(' ')[1] || '?').replace(/[:→].*/, ''); byType[ty] = (byType[ty] || 0) + s.ms; }
  }
  const stat = (rows, key) => { const v = rows.map((r) => r[key]).filter((x) => typeof x === 'number'); return v.length ? { p50: q(v, 0.5), p95: q(v, 0.95), max: Math.max(...v) } : null; };
  const rec = {
    name: c.name, what: c.what, build: ping.build || null, errors, surfaces, faces,
    cold: { host: cold.host, kernel: cold.j.ms, replyBytes: cold.replyBytes, reqBytes: cold.reqBytes },
    drag: { n: view.length, host: stat(view, 'host'), kernel: stat(view, 'kernel'), parse: stat(view, 'parse'), ran: view[0]?.ran, reused: view[0]?.reused, tessLookups: view[0]?.tessLookups, tessHits: view[0]?.tessHits, replyBytes: view[0]?.replyBytes, reqBytes: view[0]?.reqBytes, stepErrors: Math.max(0, ...view.map((r) => r.errors || 0)), trap: view.find((r) => r.trap)?.trap },
    dragNoView: { n: noView.length, host: stat(noView, 'host'), kernel: stat(noView, 'kernel') },
    trace: { regenMs, snapshotMs: snapMs, tessellateMs: tessMs, byType },
  };
  out.cases.push(rec);
  const d = rec.drag;
  console.log(`${c.name.padEnd(30)} cold ${f1(rec.cold.host)} ms | drag host p50 ${f1(d.host?.p50)} p95 ${f1(d.host?.p95)} (kernel p50 ${f1(d.kernel?.p50)}, JSON.parse p50 ${f1(d.parse?.p50)}) | noView p50 ${f1(rec.dragNoView.host?.p50)} p95 ${f1(rec.dragNoView.host?.p95)} | ran ${d.ran}/${(d.ran ?? 0) + (d.reused ?? 0)} tess hits ${d.tessHits}/${d.tessLookups} | req ${(d.reqBytes / 1024).toFixed(0)} KB reply ${(d.replyBytes / 1024).toFixed(0)} KB | errors ${errors.join(' ') || 'none'}${d.stepErrors ? ` step-errors ${d.stepErrors}` : ''}${d.trap ? ' TRAP ' + d.trap : ''}`);
  console.log(`${''.padEnd(30)} trace (cache off): regen ${f1(regenMs)} ms [${Object.entries(byType).sort((a, b) => b[1] - a[1]).map(([t, ms]) => `${t} ${f1(ms)}`).join(', ')}], snapshot ${f1(snapMs)} ms (tessellate ${f1(tessMs)})`);
}
const j = arg('--json');
if (j) fs.writeFileSync(j, JSON.stringify(out, null, 1));
