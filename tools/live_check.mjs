// Live drags against real rebuilds: node tools/live_check.mjs <wasm> <edits.tsv> [--frames n] [--seed k] [--only text] [--out file]
// Each line of the edits file: name \t document at s = 0 \t ... \t document at s = 1 (docs/live-path.md). Documents between them are made
// by blending the numbers that differ between the first and the last.
import fs from 'node:fs';
import { Kernel } from './kernel.mjs';
const arg = (k, d) => { const i = process.argv.indexOf('--' + k); return i > 0 ? process.argv[i + 1] : d; };
const [wasm, tsv] = process.argv.slice(2), only = arg('only', ''), frames = +arg('frames', 6), out = arg('out', ''), nSamples = +arg('samples', 5), step = +arg('step', 1), off = +arg('off', 0);
let seed = +arg('seed', 1); const rnd = () => { seed = (seed * 1103515245 + 12345) % 2147483648; return seed / 2147483648; };
const mod = new WebAssembly.Module(fs.readFileSync(wasm)), opt = { now: () => performance.now(), unixMs: () => Date.now() };
let k, k2; const boot = () => { k = new Kernel(mod, opt); k2 = new Kernel(mod, opt); };
const ask = (k, msg) => { const t = performance.now(), r = k.request(JSON.stringify({ id: 1, msg })); const wall = performance.now() - t; if (r.trap) return { trap: r.trap, wall }; const j = JSON.parse(r.json); return { ...(j.ok ? j.result : { error: j.error }), wall, bytes: r.bytes, total: r.total }; };
export const lerp = (a, b, s) => {
  if (typeof a === 'number' && typeof b === 'number') return a === b ? a : a + (b - a) * s;
  if (Array.isArray(a)) return a.map((x, i) => lerp(x, b[i], s));
  if (a && typeof a === 'object') { const o = {}; for (const q in a) o[q] = lerp(a[q], b[q], s); return o; }
  return a;
};
const q = (v, p) => { v = [...v].sort((a, b) => a - b); return v.length ? v[Math.min(v.length - 1, Math.floor(v.length * p))] : NaN; };
const rows = []; let bad = 0;
const lines = fs.readFileSync(tsv, 'utf8').split('\n').filter((l, i) => l && l.includes(only) && i % step === off);
boot();
for (const l of lines) {
  const c = l.split('\t'), name = c[0]; if (only && !name.includes(only)) continue;
  const d0 = JSON.parse(c[1]), d1 = JSON.parse(c.at(-1)), row = { name, samples: [], frames: [] };
  // the loop a caller runs: build what the kernel asks for, up to `nSamples`
  let trapped = false;
  const s0 = rnd();
  for (let n = 0; n < nSamples; n++) {
    const need = ask(k, { type: 'liveNeed', path: name, lo: 0, hi: 1, s: s0 }).need ?? [];
    if (!need.length) break;
    const r = ask(k, { type: 'liveSample', path: name, s: need[0], part: lerp(d0, d1, need[0]) });
    if (r.trap || r.error === undefined && !r.ok) { trapped = true; break; }
    row.samples.push({ s: need[0], topo: r.topo, ok: r.ok, err: r.error, wall: +r.wall.toFixed(1) });
    if (!r.ok) break;
  }
  if (trapped) { row.trap = true; boot(); rows.push(row); continue; }
  let since;
  for (let i = 0; i < frames; i++) {
    const s = rnd(), f = ask(k, { type: 'liveFrame', path: name, s, since, props: false }); since = f.frame;
    const p = ask(k, { type: 'liveFrame', path: name, s, mesh: false, props: true });
    if (f.trap || p.trap) { row.trap = f.trap ?? p.trap; boot(); break; }
    const real = ask(k2, { type: 'regen', part: lerp(d0, d1, s) }), rm = real.body ? ask(k2, { type: 'massProps' }) : {};
    const lf = ask(k2, { type: 'liveSample', path: 'real', s: 0, part: lerp(d0, d1, s) }); ask(k2, { type: 'liveClose', path: 'real' });
    const rel = (a, b) => Math.abs(a - b) / Math.max(1e-9, Math.abs(b));
    const fr = { s: +s.toFixed(4), kind: f.kind, proven: f.proven, err: f.err, why: f.why, ms: +f.wall.toFixed(2), full: f.full, propMs: +p.wall.toFixed(2), kb: f.total >> 10, dv: rel(p.volume, rm.volume), da: rel(p.area, rm.area), topo: f.topo === lf.topo, realErr: real.errors?.length };
    fr.agree = !!real.body && fr.topo && fr.dv < 1e-6 && fr.da < 1e-6;
    if (f.proven && !fr.agree) { bad++; fr.BAD = true; }
    row.frames.push(fr);
  }
  ask(k, { type: 'liveClose', path: name });
  rows.push(row);
  if (out) fs.appendFileSync(out, JSON.stringify(row) + '\n');
  if (process.argv.includes('-v')) console.log(name, row.samples.map(x => x.s + ':' + (x.topo ?? x.err).slice(0, 4)).join(' '), '\n   ', row.frames.map(f => `${f.s} ${f.kind}${f.proven ? '+' : '-'} err=${f.err?.toExponential(1)} dv=${f.dv.toExponential(1)} da=${f.da.toExponential(1)} ${f.topo ? '' : 'TOPO'} ${f.BAD ? 'BAD' : ''} ${f.ms}ms${f.full ? '(full)' : ''} ${f.why ?? ''}`).join('\n    '));
}
const F = rows.flatMap(r => r.frames), R = F.filter(f => f.kind !== 'none');
const sum = { edits: rows.length, trapped: rows.filter(r => r.trap).length, frames: F.length, replay: R.length, proven: F.filter(f => f.proven).length, provenWrong: bad, agreeUnproven: F.filter(f => !f.proven && f.agree).length, worstProvenDv: q(F.filter(f => f.proven).map(f => f.dv), 1), worstProvenDa: q(F.filter(f => f.proven).map(f => f.da), 1), ms50: q(R.filter(f => !f.full).map(f => f.ms), .5), ms90: q(R.filter(f => !f.full).map(f => f.ms), .9), full50: q(R.filter(f => f.full).map(f => f.ms), .5), full90: q(R.filter(f => f.full).map(f => f.ms), .9), prop50: q(R.map(f => f.propMs), .5), prop90: q(R.map(f => f.propMs), .9), why: {} };
for (const f of F) if (!f.proven) sum.why[f.why] = (sum.why[f.why] ?? 0) + 1;
console.log(JSON.stringify(sum, null, 1), 'load', fs.readFileSync('/proc/loadavg', 'utf8').slice(0, 14));
