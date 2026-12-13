// Near-miss / tolerance-sized boolean corpus (S01): operands that touch, overlap or stand apart by a tolerance-sized
// amount (1e-2 down to 1e-8 mm), near-coplanar (a wall turned by a tiny angle), near-tangent (a cylinder or ball
// pressed into a face by d) and a hole passing d beside a cylinder's seam. Every case runs at the origin and again
// 1 000 000 mm out on each axis. Each has an analytic expected volume (`want`) and, where the tiny feature could
// legitimately close, the volume of the snapped (d = 0) reading (`alt`).
//
// Outcome classes (a case is acceptable when the class starts with `ok`):
//   ok          valid, closed, volume equal to `want` (to 1e-9 of the body, or 1 % of the tiny change)
//   okNoted     the snapped volume `alt`, with a note on the feature (booleanFuzzy / booleanPerturbed / any warning)
//   okSnapTol   the snapped volume `alt` without a note, for d at most the linear tolerance (1e-6): coincident by definition
//   okNoEffect  `cutNoEffect` (error or warning) for a cut that removes at most a tolerance-sized layer, with the depth in its detail
//   okRefused   any other structured refusal (an error code with a detail or hint); counted, not wrong
//   wrongNoEffect   the cut reported "removes nothing" (or the body came back unchanged) although it removes more than a tolerance-sized layer
//   silentSnap  the snapped volume with no note although d is above the tolerance
//   wrongVolume / invalid / wrongLumps / trap   a wrong body (the silent-failure class S01 is about)
//   bareRefusal an error without a detail or hint
// usage: node tools/boolean_nearmiss.mjs [--wasm path] [--only substr] [--near-only] [--far-only] [--json out] [--md out] [--quiet]
// exit 1 when any case is wrong (not `ok*`, not `okRefused`).
import { readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Kernel } from './kernel.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));
const arg = (n) => { const i = process.argv.indexOf(n); return i > 0 ? process.argv[i + 1] : null; };
const flag = (n) => process.argv.includes(n);
const wasm = arg('--wasm') ?? path.join(here, '../target/wasm32-unknown-unknown/release/ck_wasm.wasm');
const only = arg('--only');
const mod = new WebAssembly.Module(readFileSync(wasm));
const PI = Math.PI;
const LIN_TOL = 1e-6;   // ck_core::linalg::EPS_LINEAR

// ---------------------------------------------------------------- geometry builders (shifted by O = [ox, oy, oz])
// Std planes: 'front': u=X, v=Y, w=Z. 'top': u=X, v=-Z, w=Y.
const bx = (u0, v0, u1, v1, w0, w1, pl = 'front') => ({ k: 'poly', pts: [[u0, v0], [u1, v0], [u1, v1], [u0, v1]], w0, w1, pl });
const poly = (pts, w0, w1, pl = 'front') => ({ k: 'poly', pts, w0, w1, pl });
const cy = (cu, cv, r, w0, w1, pl = 'front') => ({ k: 'cyl', cu, cv, r, w0, w1, pl });
const sp = (cx, cy_, cz, r) => ({ k: 'sph', cx, cy: cy_, cz, r });
const add = (p) => ({ op: 'add', p });
const cut = (p) => ({ op: 'cut', p });

function features(steps, O) {
  const f = [];
  let n = 0;
  for (const s of steps) {
    n++;
    const p = s.p;
    // shift into the plane's own coordinates
    const sh = p.pl === 'top' ? { u: O[0], v: -O[2], w: O[1] } : { u: O[0], v: O[1], w: O[2] };
    const pl = p.k === 'sph' ? 'front' : p.pl;
    const w0 = (p.k === 'sph' ? p.cz : p.w0) + (p.k === 'sph' ? O[2] : sh.w);
    let plane = { kind: 'std', id: pl };
    if (w0 !== 0) {
      f.push({ type: 'plane', id: `P${n}`, mode: 'offset', base: { kind: 'std', id: pl }, offset: w0 });
      plane = { kind: 'feature', id: `P${n}` };
    }
    const sid = `S${n}`, fid = `F${n}`;
    const flip = s.op === 'cut' ? { flip: true } : {};
    if (p.k === 'poly') {
      const points = p.pts.map(([x, y], i) => ({ id: `p${i}`, x: x + sh.u, y: y + sh.v }));
      const entities = p.pts.map((_, i) => ({ type: 'line', id: `e${i + 1}`, p1: `p${i}`, p2: `p${(i + 1) % p.pts.length}` }));
      f.push({ type: 'sketch', id: sid, plane, points, entities, constraints: [] });
      f.push({ type: 'extrude', id: fid, op: s.op, sketch: sid, end: 'blind', depth: p.w1 - p.w0, ...flip });
    } else if (p.k === 'cyl') {
      f.push({ type: 'sketch', id: sid, plane, points: [{ id: 'c', x: p.cu + sh.u, y: p.cv + sh.v }], entities: [{ type: 'circle', id: 'e1', c: 'c', r: p.r }], constraints: [] });
      f.push({ type: 'extrude', id: fid, op: s.op, sketch: sid, end: 'blind', depth: p.w1 - p.w0, ...flip });
    } else {
      const cx = p.cx + O[0], cyy = p.cy + O[1];
      f.push({ type: 'sketch', id: sid, plane,
        points: [{ id: 'c', x: cx, y: cyy }, { id: 'a', x: cx, y: cyy - p.r }, { id: 'b', x: cx, y: cyy + p.r }],
        entities: [{ type: 'arc', id: 'e1', c: 'c', p1: 'a', p2: 'b' }, { type: 'line', id: 'ax', p1: 'a', p2: 'b' }], constraints: [] });
      f.push({ type: 'revolve', id: fid, op: s.op, sketch: sid, axis: 'ax', angle: 360 });
    }
  }
  return f;
}

// ---------------------------------------------------------------- exact areas and volumes
const cylV = (r, h) => PI * r * r * h;
const sphV = (r) => 4 / 3 * PI * r ** 3;
// circular segment of sagitta h (0 <= h <= 2r), stable for tiny h: r^2 (t - sin t) / 2 with t = 2 asin(c / 2r)
function seg(r, h) {
  if (h <= 0) return 0;
  if (h >= 2 * r) return PI * r * r;
  if (h > r) return PI * r * r - seg(r, 2 * r - h);
  const t = 2 * Math.asin(Math.sqrt(h * (2 * r - h)) / r);
  const tms = t < 1e-2 ? t ** 3 / 6 - t ** 5 / 120 + t ** 7 / 5040 : t - Math.sin(t);
  return r * r * tms / 2;
}
// area of the intersection of two disks (radii a, b, centres D apart)
function lens(a, b, D) {
  if (D >= a + b) return 0;
  if (D <= Math.abs(a - b)) return PI * Math.min(a, b) ** 2;
  const x = (D * D + a * a - b * b) / (2 * D);   // chord line distance from centre a
  return seg(a, a - x) + seg(b, b - (D - x));
}
const capV = (r, h) => PI * h * h * (3 * r - h) / 3;
// convex polygon clip (Sutherland-Hodgman) and area
function clip(subject, clipper) {
  let out = subject;
  for (let i = 0; i < clipper.length; i++) {
    const a = clipper[i], b = clipper[(i + 1) % clipper.length];
    const inside = (p) => (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= 0;
    const inter = (p, q) => {
      const a1 = b[1] - a[1], b1 = a[0] - b[0], c1 = a1 * a[0] + b1 * a[1];
      const a2 = q[1] - p[1], b2 = p[0] - q[0], c2 = a2 * p[0] + b2 * p[1];
      const det = a1 * b2 - a2 * b1;
      return [(b2 * c1 - b1 * c2) / det, (a1 * c2 - a2 * c1) / det];
    };
    const inp = out; out = [];
    for (let j = 0; j < inp.length; j++) {
      const p = inp[j], q = inp[(j + 1) % inp.length];
      if (inside(q)) { if (!inside(p)) out.push(inter(p, q)); out.push(q); } else if (inside(p)) out.push(inter(p, q));
    }
    if (!out.length) break;
  }
  return out;
}
const area = (P) => Math.abs(P.reduce((s, p, i) => { const q = P[(i + 1) % P.length]; return s + p[0] * q[1] - q[0] * p[1]; }, 0)) / 2;
const rot = (pts, c, a) => pts.map(([x, y]) => [c[0] + (x - c[0]) * Math.cos(a) - (y - c[1]) * Math.sin(a), c[1] + (x - c[0]) * Math.sin(a) + (y - c[1]) * Math.cos(a)]);

// ---------------------------------------------------------------- the cases
// C(name, group, steps, want, o): o.alt = snapped volume, o.d = size of the near-miss (mm), o.lumps, o.altLumps,
// o.base = volume before the last feature (for the "unchanged" check), o.noEffectOk = a cut that may honestly remove nothing
const cases = [];
const C = (name, group, steps, want, o = {}) => cases.push({ name, group, steps, want, ...o });
const DS = [1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8];
const ds = (d) => d.toExponential(0);

for (const d of DS) {
  // A. pocket cut d deep into a top face; notch d into a side wall; slab d off the whole top
  C(`pocket ${ds(d)} deep into a top face`, 'depth', [add(bx(0, 0, 10, 10, 0, 10)), cut(bx(3, 3, 7, 7, 10 - d, 20))], 1000 - 16 * d, { alt: 1000, d, base: 1000, lumps: 1, area: 16 });
  C(`notch ${ds(d)} deep into a side wall`, 'depth', [add(bx(0, 0, 10, 10, 0, 10)), cut(bx(10 - d, 3, 20, 7, 3, 7))], 1000 - 16 * d, { alt: 1000, d, base: 1000, lumps: 1, area: 16 });
  C(`slab ${ds(d)} off the whole top`, 'depth', [add(bx(0, 0, 10, 10, 0, 10)), cut(bx(-1, -1, 11, 11, 10 - d, 20))], 1000 - 100 * d, { alt: 1000, d, base: 1000, lumps: 1, area: 100 });
  C(`pocket tool ${ds(d)} above the top face (miss)`, 'depth', [add(bx(0, 0, 10, 10, 0, 10)), cut(bx(3, 3, 7, 7, 10 + d, 20))], 1000, { d, base: 1000, noEffectOk: true, lumps: 1 });
  // B. fuse overlapping by d / apart by d
  C(`fuse boxes overlapping by ${ds(d)}`, 'fuse', [add(bx(0, 0, 10, 10, 0, 10)), add(bx(10 - d, 0, 20 - d, 10, 0, 10))], 2000 - 100 * d, { alt: 2000, d, lumps: 1, area: 100 });
  // the snapped reading closes the gap: one lump of 2000 + 100 d
  C(`fuse boxes ${ds(d)} apart`, 'fuse', [add(bx(0, 0, 10, 10, 0, 10)), add(bx(10 + d, 0, 20 + d, 10, 0, 10))], 2000, { alt: 2000 + 100 * d, d, lumps: 2, altLumps: 1, area: 100 });
  C(`fuse a small box ${ds(d)} into a face`, 'fuse', [add(bx(0, 0, 10, 10, 0, 10)), add(bx(3, 3, 7, 7, 10 - d, 15))], 1080, { d, lumps: 1, area: 16 });
  // D. equal cylinders side by side, walls overlapping by d
  C(`equal cylinders overlapping by ${ds(d)}, fuse`, 'cylpair', [add(cy(0, 0, 5, 0, 10)), add(cy(10 - d, 0, 5, 0, 10))], 2 * cylV(5, 10) - 10 * lens(5, 5, 10 - d), { alt: 2 * cylV(5, 10), d, lumps: 1, altLumps: 2 });
  C(`equal cylinders overlapping by ${ds(d)}, cut`, 'cylpair', [add(cy(0, 0, 5, 0, 10)), cut(cy(10 - d, 0, 5, -1, 11))], cylV(5, 10) - 10 * lens(5, 5, 10 - d), { alt: cylV(5, 10), d, base: cylV(5, 10), lumps: 1 });
  // E. coaxial walls d apart
  C(`bore r5 in a rod r5+${ds(d)} (wall ${ds(d)} thick)`, 'coaxial', [add(cy(0, 0, 5 + d, 0, 10)), cut(cy(0, 0, 5, -1, 11))], cylV(5 + d, 10) - cylV(5, 10), { alt: 0, d, base: cylV(5 + d, 10), lumps: 1 });
  C(`hole r5 re-drilled r5+${ds(d)}`, 'coaxial', [add(bx(-10, -10, 10, 10, 0, 10)), cut(cy(0, 0, 5, -1, 11)), cut(cy(0, 0, 5 + d, -1, 11))], 4000 - cylV(5 + d, 10), { alt: 4000 - cylV(5, 10), d, base: 4000 - cylV(5, 10), lumps: 1 });
  C(`plug r5-${ds(d)} in hole r5, fuse`, 'coaxial', [add(bx(-10, -10, 10, 10, 0, 10)), cut(cy(0, 0, 5, -1, 11)), add(cy(0, 0, 5 - d, 0, 10))], 4000 - cylV(5, 10) + cylV(5 - d, 10), { alt: 4000, d, lumps: 2, altLumps: 1 });
  // F. hole r1 crossing a cylinder's wall, its edge d beside the seam (the seam of an extruded circle is at +X)
  for (const sgn of [1, -1]) {
    const c = 1 + sgn * d, D = Math.hypot(10, c);
    C(`hole r1 ${sgn > 0 ? '' : 'over '}${ds(d)} ${sgn > 0 ? 'beside' : 'past'} the seam`, 'seam', [add(cy(0, 0, 10, 0, 10)), cut(cy(10, c, 1, -1, 11))], cylV(10, 10) - 10 * lens(10, 1, D), { d, base: cylV(10, 10), lumps: 1 });
  }
  C(`slot side ${ds(d)} beside the seam`, 'seam', [add(cy(0, 0, 10, 0, 10)), cut(bx(8, d, 12, 5, -1, 11))],
    cylV(10, 10) - 10 * ((y) => ((y * Math.sqrt(100 - y * y) + 100 * Math.asin(y / 10)) / 2 - 8 * y))(5) + 10 * ((y) => ((y * Math.sqrt(100 - y * y) + 100 * Math.asin(y / 10)) / 2 - 8 * y))(d), { d, base: cylV(10, 10), lumps: 1 });
  // H. near-tangent: a lying cylinder or a ball pressed d into a face; a hole whose wall is d from a side
  //   'top' plane: u = X, v = -Z, w = Y; a lying cylinder of r5 with its axis along Y at z = 5 - d
  C(`lying cylinder pressed ${ds(d)} into a block, fuse`, 'tangent', [add(bx(-10, -10, 10, 10, -10, 0)), add(cy(0, -(5 - d), 5, -8, 8, 'top'))], 4000 + cylV(5, 16) - 16 * seg(5, d), { alt: 4000 + cylV(5, 16), d, lumps: 1, altLumps: 2 });
  C(`lying cylinder pressed ${ds(d)} into a block, cut`, 'tangent', [add(bx(-10, -10, 10, 10, -10, 0)), cut(cy(0, -(5 - d), 5, -12, 12, 'top'))], 4000 - 20 * seg(5, d), { alt: 4000, d, base: 4000, lumps: 1 });
  C(`ball pressed ${ds(d)} into a block, cut`, 'tangent', [add(bx(-10, -10, 10, 10, -10, 0)), cut(sp(0, 0, 5 - d, 5))], 4000 - capV(5, d), { alt: 4000, d, base: 4000, lumps: 1 });
  C(`hole r3 leaving a wall ${ds(d)} thick`, 'tangent', [add(bx(0, 0, 20, 20, 0, 10)), cut(cy(3 + d, 10, 3, -1, 11))], 4000 - cylV(3, 10), { alt: 4000 - cylV(3, 10), d, base: 4000, lumps: 1 });
  C(`hole r3 breaking a wall by ${ds(d)}`, 'tangent', [add(bx(0, 0, 20, 20, 0, 10)), cut(cy(3 - d, 10, 3, -1, 11))], 4000 - cylV(3, 10) + 10 * seg(3, d), { alt: 4000 - cylV(3, 10), d, base: 4000, lumps: 1 });
}
// G. near-coplanar: a box turned by a tiny angle about its corner on the other box's side wall (the overlap is a thin wedge)
for (const a of [1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 1e-9]) {
  const A = [[0, 0], [10, 0], [10, 10], [0, 10]], B = rot([[10, 0], [20, 0], [20, 10], [10, 10]], [10, 0], a);
  const ov = area(clip(B, A));
  const dmax = 10 * Math.sin(a);
  C(`box turned ${a.toExponential(0)} rad against a side, fuse`, 'coplanar', [add(bx(0, 0, 10, 10, 0, 10)), add(poly(B, 0, 10))], 1000 + 10 * area(B) - 10 * ov, { alt: 2000, d: dmax, lumps: 1 });
  C(`box turned ${a.toExponential(0)} rad against a side, cut`, 'coplanar', [add(bx(0, 0, 10, 10, 0, 10)), cut(poly(B, -1, 11))], 1000 - 10 * ov, { alt: 1000, d: dmax, base: 1000, lumps: 1 });
}
// I. exact contact (d = 0), for reference
C('pocket tool standing on the top face (touch), cut', 'touch', [add(bx(0, 0, 10, 10, 0, 10)), cut(bx(3, 3, 7, 7, 10, 20))], 1000, { base: 1000, noEffectOk: true, d: 0, lumps: 1 });
C('boxes sharing a face, fuse', 'touch', [add(bx(0, 0, 10, 10, 0, 10)), add(bx(10, 0, 20, 10, 0, 10))], 2000, { d: 0, lumps: 1 });
C('lying cylinder on a block (line contact), cut', 'touch', [add(bx(-10, -10, 10, 10, -10, 0)), cut(cy(0, -5, 5, -12, 12, 'top'))], 4000, { base: 4000, noEffectOk: true, d: 0, lumps: 1 });
C('hole r1 centred on the seam', 'touch', [add(cy(0, 0, 10, 0, 10)), cut(cy(10, 0, 1, -1, 11))], cylV(10, 10) - 10 * lens(10, 1, 10), { base: cylV(10, 10), d: 0, lumps: 1 });

// ---------------------------------------------------------------- runner
function rq(k, msg) {
  const r = k.request(JSON.stringify({ id: 1, msg }));
  if (r.trap) return { trap: r.trap };
  try { return JSON.parse(r.json); } catch { return { trap: 'unparsable reply' }; }
}

function run(c, O) {
  const k = new Kernel(mod);
  const part = { format: 'ck-part', version: 1, features: features(c.steps, O) };
  if (arg('--dump') && c.name.includes(arg('--dump'))) writeFileSync(arg('--dumpto') ?? '/dev/stdout', JSON.stringify(part));
  const t0 = Date.now();
  const r = rq(k, { type: 'regen', tag: 'main', part });
  const ms = Date.now() - t0;
  if (r.trap) return { cls: 'trap', detail: r.trap, ms };
  const errs = (r.result?.errors ?? []).map(([id, e]) => ({ id, ...e }));
  const warns = (r.result?.warnings ?? []).map(([id, w]) => ({ id, ...w }));
  const last = part.features[part.features.length - 1].id;
  const lastErrs = errs.filter((e) => e.id === last), early = errs.filter((e) => e.id !== last);
  if (early.length) return { cls: 'setupFailed', detail: early.map((e) => `${e.id}:${e.code}`).join(' '), ms };
  const m = rq(k, { type: 'massProps', tag: 'main', bodies: true });
  const vol = m.ok ? m.result?.volume ?? 0 : 0;
  const lumps = m.result?.bodies?.length ?? null;
  const scale = Math.max(Math.abs(c.want), Math.abs(c.alt ?? 0), Math.abs(c.base ?? 0), 1);
  const eps = 1e-9 * scale;
  const tiny = (c.alt != null ? Math.abs(c.want - c.alt) : 0) || (c.base != null ? Math.abs(c.want - c.base) : 0);
  const slack = c.area && (c.d ?? 1) <= LIN_TOL ? Math.max(c.d, LIN_TOL) * c.area : 0;
  const near = (v, w) => Math.abs(v - w) <= eps + 0.01 * tiny + slack;
  const why = (e) => e.detail ?? e.hint ?? e.params?.detail ?? e.params?.hint ?? null;
  const fmt = (e) => `${e.code}${why(e) ? ': ' + String(why(e)).slice(0, 140) : ''}`;
  const removes = c.base != null ? c.base - c.want : null;   // what the last (cut) feature should remove
  if (lastErrs.length) {
    const e = lastErrs[0];
    if (e.code === 'cutNoEffect') {
      if (c.noEffectOk) return { cls: 'okNoEffect', detail: fmt(e), ms };
      // a cut that removes no more than a layer of the linear tolerance over its contact may honestly be "nothing"
      if (c.d != null && c.d <= 10 * LIN_TOL * (1 + 1e-9) && why(e)) return { cls: 'okNoEffect', detail: fmt(e), ms };
      if (removes != null && removes <= eps) return { cls: 'okNoEffect', detail: fmt(e), ms };
      return { cls: 'wrongNoEffect', detail: `${fmt(e)} (should remove ${removes?.toExponential(2)})`, ms };
    }
    if (!why(e) && !['booleanVolumeMismatch'].includes(e.code)) return { cls: 'bareRefusal', detail: e.code, ms };
    return { cls: 'okRefused', detail: fmt(e), ms };
  }
  const lastWarns = warns.filter((w) => w.id === last);
  const v = rq(k, { type: 'validate', tag: 'main' });
  const issues = v.result?.issues ?? [];
  if (issues.length) return { cls: 'invalid', detail: `${[...new Set(issues.map((i) => i.code))].join(',')} vol ${vol.toPrecision(12)}`, ms };
  const nw = lastWarns.length ? ' [' + lastWarns.map((w) => w.code).join(',') + ']' : '';
  if (near(vol, c.want)) {
    if (c.lumps != null && lumps !== c.lumps && !(c.altLumps != null && lumps === c.altLumps && (lastWarns.length || (c.d ?? 0) <= LIN_TOL))) return { cls: 'wrongLumps', detail: `${lumps} lumps, want ${c.lumps}${nw}`, ms };
    if (c.base != null && c.want !== c.base && Math.abs(vol - c.base) <= eps && Math.abs(c.want - c.base) > eps) return { cls: 'wrongNoEffect', detail: `unchanged ${vol}${nw}`, ms };
    return { cls: 'ok', detail: vol.toPrecision(12) + nw, ms };
  }
  if (c.alt != null && near(vol, c.alt)) {
    if (lastWarns.length) return { cls: 'okNoted', detail: vol.toPrecision(12) + nw, ms };
    if ((c.d ?? 0) <= LIN_TOL) return { cls: 'okSnapTol', detail: vol.toPrecision(12), ms };
    return { cls: 'silentSnap', detail: `${vol.toPrecision(12)} = snapped, want ${c.want.toPrecision(12)} (d ${c.d})`, ms };
  }
  if (c.base != null && Math.abs(vol - c.base) <= eps) return { cls: 'wrongNoEffect', detail: `unchanged ${vol.toPrecision(12)}, should remove ${removes.toExponential(2)}${nw}`, ms };
  return { cls: 'wrongVolume', detail: `${vol.toPrecision(12)} want ${c.want.toPrecision(12)}${c.alt != null ? ' or ' + c.alt.toPrecision(12) : ''} (diff ${(vol - c.want).toExponential(2)})${nw}`, ms };
}

const FAR = 1e6;
const places = flag('--near-only') ? [['origin', [0, 0, 0]]] : flag('--far-only') ? [['far', [FAR, FAR, FAR]]] : [['origin', [0, 0, 0]], ['far', [FAR, FAR, FAR]]];
const rows = [];
const T0 = Date.now();
for (const [where, O] of places) {
  for (const c of cases) {
    const full = `${c.name} @${where}`;
    if (only && !full.includes(only) && !c.group.includes(only)) continue;
    const res = run(c, O);
    rows.push({ name: c.name, where, group: c.group, ...res });
    const good = res.cls.startsWith('ok');
    if (!flag('--quiet') || !good) console.log(`${good ? (res.cls === 'okRefused' ? 'ref ' : 'ok  ') : 'FAIL'} [${c.group}] ${full}: ${res.cls} ${res.detail} (${res.ms} ms)`);
  }
}
const by = {};
for (const r of rows) by[r.cls] = (by[r.cls] ?? 0) + 1;
const good = rows.filter((r) => r.cls.startsWith('ok')).length;
const wrong = rows.length - good;
console.log(`boolean_nearmiss: ${rows.length} cases, ${good} acceptable (${rows.filter((r) => r.cls === 'okRefused').length} refused), ${wrong} wrong  ${JSON.stringify(by)}  ${((Date.now() - T0) / 1000).toFixed(1)} s`);
if (arg('--json')) writeFileSync(arg('--json'), JSON.stringify(rows, null, 1));
if (arg('--md')) writeFileSync(arg('--md'), ['| group | case | where | result | detail | ms |', '|---|---|---|---|---|---|', ...rows.map((r) => `| ${r.group} | ${r.name} | ${r.where} | ${r.cls} | ${String(r.detail).replace(/\|/g, '/')} | ${r.ms} |`), '', `${JSON.stringify(by)}`].join('\n') + '\n');
process.exit(wrong ? 1 : 0);
