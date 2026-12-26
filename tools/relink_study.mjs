// Redraw study for refDiff `repair`: how often do the references downstream of a sketch relink when the
// sketch is redrawn with new line ids?
//
//   node tools/relink_study.mjs <wasm> <folder of .ckpart> [--out results.json] [--only substring] [--scales 1.15,1.4] [--all-curves] [--split]
//
// --split also cuts the first line in use in two: nothing on that line may then be re-pointed (only wrong
// repairs are counted). --all-curves renames every curve (arcs, circles, splines too), as deleting a drawing and drawing it again does.
//
// For every part, every sketch whose lines are used downstream (a face id or a line id of it in a later
// feature) and every scale: the sketch points (and circle radii) are scaled, its constraints dropped and its
// line ids renamed, then refDiff { base: original, part: redrawn, repair: true } is asked once.
//
// Ground truth is known: `truth` is the same redraw with the line ids kept. A case is
//   right   the repaired part builds without errors with the volume of `truth` (to 1e-4)
//   broken  it does not build, or the volume differs and a warning is left that says so
//   silent  it builds, nothing is warned about, and the volume differs (must stay 0)
// and `wrong` counts repairs that re-pointed a reference to a face other than the one the redraw's id map
// names, whatever the volume says (must stay 0 as well).
import { readFileSync, readdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Kernel } from './kernel.mjs';

const args = process.argv.slice(2);
const opt = (name, dflt) => { const i = args.indexOf(name); if (i < 0) return dflt; const v = args[i + 1]; args.splice(i, 2); return v; };
const out = opt('--out', null), only = opt('--only', ''), scales = opt('--scales', '1.15,1.4').split(',').map(Number);
const allCurves = args.includes('--all-curves') && args.splice(args.indexOf('--all-curves'), 1).length > 0;
const split = args.includes('--split') && args.splice(args.indexOf('--split'), 1).length > 0;
const [wasm, dir] = args;
if (!wasm || !dir) { console.error('usage: node tools/relink_study.mjs <wasm> <folder> [--out f.json] [--only s] [--scales a,b]'); process.exit(64); }
const module = new WebAssembly.Module(readFileSync(wasm));
const clone = (x) => JSON.parse(JSON.stringify(x));
let k = new Kernel(module), id = 0;
const ask = (msg) => {
  const r = k.request(JSON.stringify({ id: ++id, msg }));
  if (r.trap) return { ok: false, error: r.trap };
  return JSON.parse(r.json);
};
/** errors and volume of a document, from a fresh kernel so nothing is carried between cases */
const build = (part) => {
  const r = ask({ type: 'regen', tag: 't', part });
  const errors = r.result ? (r.result.errors ?? []) : [['?', r.error]];
  const m = r.result ? ask({ type: 'massProps', tag: 't' }).result : null;
  return { errors, volume: m?.volume ?? 0 };
};
const same = (a, b) => Math.abs(a - b) <= 1e-4 * Math.max(Math.abs(a), Math.abs(b), 1);

/** every string under `j` (objects and arrays), with a setter */
const strings = (j, fn) => {
  if (Array.isArray(j)) j.forEach((x, i) => (typeof x === 'string' ? fn(x, (v) => (j[i] = v)) : strings(x, fn)));
  else if (j && typeof j === 'object') for (const [key, x] of Object.entries(j)) {
    if (typeof x === 'string') { if (key !== 'name' && key !== 'type') fn(x, (v) => (j[key] = v)); } else strings(x, fn);
  }
};

/** the curves a redraw gives new ids to */
const renamed = (e) => e.type === 'line' || (allCurves && e.type !== 'point' && e.type !== 'text');

function redraw(doc, sketchId, s) {
  const truth = clone(doc);
  const sk = truth.features.find((f) => f.id === sketchId);
  for (const p of sk.points) if (p.id !== 'O') { p.x *= s; p.y *= s; }
  for (const e of sk.entities) if (typeof e.r === 'number') e.r *= s;
  sk.constraints = [];
  const part = clone(truth);
  const psk = part.features.find((f) => f.id === sketchId);
  const map = new Map();
  for (const e of psk.entities) if (renamed(e)) { const to = `n${e.id}`; map.set(e.id, to); e.id = to; }
  let cut = null;
  if (split) {
    const users = new Set(doc.features.filter((f) => f.sketch === sketchId).map((f) => f.id));
    const all = JSON.stringify(doc.features.filter((f) => f.id !== sketchId));
    const e = sk.entities.find((x) => x.type === 'line' && [...users].some((u) => all.includes(`"${u}.S.${x.id}`)));
    if (e) {
      cut = e.id;
      const [a, b] = [e.p1, e.p2].map((id) => psk.points.find((p) => p.id === id));
      psk.points.push({ id: 'cutpoint', x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 });
      const i = psk.entities.findIndex((x) => x.id === map.get(e.id));
      const half = psk.entities[i];
      psk.entities.splice(i, 1, { ...half, p2: 'cutpoint' }, { ...half, id: `${half.id}b`, p1: 'cutpoint' });
      map.delete(e.id);
    }
  }
  return { truth, part, map, cut };
}

/** `Fn.S.<line>` (with what follows: `~2`, `@F6.1`) -> the face id after the rename, for the features built on the sketch */
const renameFace = (s, users, map) => s.replace(/\b(F\d+)\.S\.([A-Za-z]+\d*)/g, (m, f, e) => (users.has(f) && map.has(e) ? `${f}.S.${map.get(e)}` : m));

/** is this sketch's line naming used by anything after it? */
function used(doc, sketch) {
  const lines = new Set(sketch.entities.filter(renamed).map((e) => e.id));
  if (!lines.size) return false;
  const users = new Set(doc.features.filter((f) => f.sketch === sketch.id).map((f) => f.id));
  let hit = false;
  for (const f of doc.features) {
    if (f.id === sketch.id) continue;
    strings(f, (v) => {
      for (const m of v.matchAll(/\b(F\d+)\.S\.([A-Za-z]+\d*)/g)) if (users.has(m[1]) && lines.has(m[2])) hit = true;
      if (users.has(f.id) && lines.has(v)) hit = true;
    });
  }
  return hit;
}

const rows = [];
const line = (r) => `${r.result.padEnd(7)} ${r.file.padEnd(48)} ${r.sketch.padEnd(5)} x${r.scale} repairs ${r.repairs ?? '-'} left ${r.left?.length ?? '-'}${r.wrong?.length ? ` WRONG ${r.wrong.length}` : ''}${r.why ? ` ${r.why}` : ''}`;
for (const file of readdirSync(dir).filter((f) => f.endsWith('.ckpart') && f.includes(only)).sort()) {
  const doc = JSON.parse(readFileSync(join(dir, file), 'utf8'));
  for (const sketch of doc.features.filter((f) => f.type === 'sketch')) {
    if (!used(doc, sketch)) continue;
    for (const s of scales) {
      k = new Kernel(module);
      const { truth, part, map, cut } = redraw(doc, sketch.id, s);
      const t = build(truth);
      const base = build(doc);
      const row = { file, sketch: sketch.id, scale: s };
      rows.push(row);
      try {
      if (split && !cut) { row.result = 'skipped'; row.why = 'no line to cut'; continue; }
      if (base.errors.length || t.errors.length) { row.result = 'skipped'; row.why = `${base.errors.length ? 'original' : 'redraw with ids kept'} does not build: ${JSON.stringify((base.errors[0] ?? t.errors[0])).slice(0, 160)}`; continue; }
      const rd = ask({ type: 'refDiff', base: doc, part, repair: true });
      if (!rd.ok) { row.result = 'broken'; row.why = `refDiff failed: ${JSON.stringify(rd.error)}`; continue; }
      const fixed = rd.result.repaired ?? part;
      const got = build(fixed);
      const users = new Set(doc.features.filter((f) => f.sketch === sketch.id).map((f) => f.id));
      // a repair is right when it names what the id map says the old face (or curve) now is
      const expect = (v) => [v].flat().map((x) => map.get(x) ?? renameFace(x, users, map)).sort().join();
      // (a repair of anything on the line that was cut is a guess)
      const onCut = (v) => [v].flat().some((x) => cut && ((users.has(x.split('.S.')[0]) && x.split('.S.')[1]?.split(/[~@.]/)[0].replace(/(\d)[lr]$/, '$1') === cut) || x === cut));
      // (pieces of one side face that the resize joined again, `F2.S.e2~2` -> `F2.S.e2`, are the same face)
      const wrong = (rd.result.repairs ?? []).filter((r) => { const to = [r.to].flat().sort().join(); return onCut(r.from) || (to !== expect(r.from) && to !== expect(r.from).replace(/~\d+/g, '')); });
      // (the warnings are about `part` as given: what was repaired is no longer a problem)
      const repaired = new Set((rd.result.repairs ?? []).map((r) => `${r.feature} ${JSON.stringify([r.from].flat().sort())}`));
      const left = rd.result.warnings.filter((w) => !repaired.has(`${w.feature} ${JSON.stringify([w.ref?.faces ?? w.ref].flat().sort())}`));
      row.repairs = rd.result.repairs?.length ?? 0;
      row.wrong = wrong;
      row.left = left.map((w) => ({ code: w.code, feature: w.feature, ref: w.ref?.faces ?? w.ref, reason: w.reason, before: w.before, after: w.after, candidates: w.candidates }));
      row.errors = got.errors.slice(0, 3);
      row.volume = { got: got.volume, truth: t.volume };
      row.result = split ? (wrong.length ? 'silent' : 'right') : !got.errors.length && same(got.volume, t.volume) ? 'right' : !got.errors.length && !left.length ? 'silent' : 'broken';
      } finally {
        console.log(line(row));
        if (out) writeFileSync(out, JSON.stringify(rows, null, 1));
      }
    }
  }
}
const count = (r) => rows.filter((x) => x.result === r).length;
const n = rows.length - count('skipped');
console.log(`\ncases ${n}  right ${count('right')}  broken ${count('broken')}  silent ${count('silent')}  wrong repairs ${rows.reduce((a, r) => a + (r.wrong?.length ?? 0), 0)}  (skipped ${count('skipped')})`);
if (out) writeFileSync(out, JSON.stringify(rows, null, 1));
