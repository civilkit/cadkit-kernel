// Cases of the control-net drag latency spike (docs/spike-control-net-latency.md).
// `node tools/bench/control_net_cases.mjs` writes tools/cases/latency/<name>.ckpart and cases.json.
// Each case has one dragged number: `drag.text` occurs exactly once in the file; step k of a drag writes
// `drag.key + (drag.base + drag.step * k)` in its place (every step a distinct value, so no cache can replay it).
import fs from 'fs';
import path from 'path';
import { fileURLToPath } from 'url';

const OUT = path.join(path.dirname(fileURLToPath(import.meta.url)), '..', 'cases', 'latency');
const r3 = (x) => Math.round(x * 1000) / 1000;
const pt = (p) => `[${p.map(r3).join(',')}]`;
const patch = (id, rows, extra = '') => `{"type":"surfacePatch","id":"${id}","points":[${rows.map((r) => `[${r.map(pt).join(',')}]`).join(',')}]${extra}}`;
const doc = (features) => `{"format":"ck-part","version":1,"features":[\n${features.join(',\n')}\n]}\n`;
const freeform = (id, face, ij, dz) => `{"type":"freeform","id":"${id}","faces":["${face}"],"edits":[{"points":[[${ij[0]},${ij[1]}]],"frame":"world","dx":0,"dy":0,"dz":${dz}}]}`;

// (a) one bicubic patch: 5 x 5 control points, degree 3 (2 spans each way), domed
const A = [[0, 1, 2, 1, 0], [1, 3, 4, 3, 1], [2, 4, 6, 4, 2], [2, 4, 5, 4, 2], [1, 2, 3, 2, 1]];
const refA = (id = 'F1') => patch(id, A.map((row, i) => row.map((z, j) => [-30 + 7.5 * i, 7.5 * j, z])));

// (b) target of the match: a flat tilted 9 x 9 cubic sheet over x in [3, 33] (as tests/match_surface.rs target_b(9, 3))
const targetB = (id = 'F2') => patch(id, [...Array(9)].map((_, i) => [...Array(9)].map((_, j) => { const x = 3 + 30 * i / 8; return [x, 30 * j / 8, 0.5 + 0.25 * (x - 3)]; })), ',"degree":3');
// the trim tool: a gently bent upright sheet across the target near x = 24 (curved x curved: the trim needs SSI)
const toolB = (id) => patch(id, [...Array(5)].map((_, i) => [...Array(5)].map((_, j) => { const y = -5 + 10 * i, z = -10 + 10 * j; return [24 + 1.5 * Math.sin(y / 12) + 0.8 * Math.cos(z / 9), y, z]; })), ',"degree":3');

// (c), (d) a quilt of nx x ny bicubic tiles, 30 mm square, sharing their boundary rows exactly (so they knit)
const height = (x, y) => 6 * Math.sin(x / 70) * Math.cos(y / 55) + 0.01 * x;
const tile = (id, ix, iy) => patch(id, [...Array(5)].map((_, i) => [...Array(5)].map((_, j) => { const x = 30 * ix + 7.5 * i, y = 30 * iy + 7.5 * j; return [x, y, height(x, y)]; })));
function quilt(nx, ny, mode) {
  const n = nx * ny, ids = [...Array(n)].map((_, k) => `F${k + 1}`);
  const tiles = ids.map((id, k) => tile(id, k % nx, Math.floor(k / nx)));
  // the dragged tile is F1 (corner): `early` puts its freeform right after it (every other tile re-runs after an edit), `late` and
  // `knit` at the end (the regen cache resumes just before it: the lower bound of a dependency-aware regen); `knit` then knits all
  const ff = freeform(`F${n + 1}`, 'F1.S.top', [2, 2], 1.0001);
  if (mode === 'early') return [tiles[0], ff, ...tiles.slice(1)];
  const f = [...tiles, ff];
  if (mode === 'knit') f.push(`{"type":"knit","id":"F${n + 2}","surfaces":[${ids.map((i) => `"${i}"`).join(',')}]}`);
  return f;
}

const dz = { key: '"dz":', text: '"dz":1.0001', base: 1, step: 0.02 };
const cases = [
  // (a1) the app's path: a freeform point move on a sheet; (a2) the patch's own control point moved (no refit)
  { name: 'a1_one_surface_freeform', what: '(a) one bicubic surface, freeform point move', features: [refA(), freeform('F2', 'F1.S.top', [2, 2], 1.0001)], drag: dz },
  { name: 'a2_one_surface_patch_point', what: '(a) one bicubic surface, its own control point moved', features: [refA().replace('[-15,15,6]', '[-15,15,6.0001]')], drag: { key: '[-15,15,', text: '[-15,15,6.0001]', base: 6, step: 0.02, close: ']' } },
  // (b) a dragged reference with a chain of dependents: freeform -> match (G2) -> trim (SSI with a curved tool) -> knit -> thicken -> intersect (box)
  {
    name: 'b_chain_match_trim_intersect',
    what: '(b) freeform + 5 dependents: matchSurface G2, trimSurface (curved tool), knit, thicken, box intersect',
    features: [
      refA(), targetB(), toolB('F6'),
      freeform('F4', 'F1.S.top', [3, 2], 1.0001),
      '{"type":"matchSurface","id":"F3","target":{"faces":["F2.S.top"],"at":[3,15,0.5]},"reference":{"faces":["F1.S.top"],"at":[0,15,2.5]},"continuity":"G2"}',
      '{"type":"trimSurface","id":"F5","surface":"F2","toolSurface":"F6","flip":true}',
      '{"type":"knit","id":"F7","surfaces":["F1","F2"]}',
      '{"type":"thicken","id":"F8","surface":"F7","thickness":1,"side":"front"}',
      '{"type":"box","id":"F9","op":"intersect","center":[-5,15,0],"size":[40,26,40]}',
    ],
    drag: dz,
  },
  { name: 'c_50_early', what: '(c) 50 tiles, the dragged freeform 2nd in the tree (49 independent tiles after it)', features: quilt(10, 5, 'early'), drag: dz },
  { name: 'c_50_late', what: '(c) 50 tiles, the dragged freeform last (only it re-runs)', features: quilt(10, 5, 'late'), drag: dz },
  { name: 'c_50_knit', what: '(c) 50 tiles, freeform last, then a knit of all 50 (one 50-face body re-tessellated)', features: quilt(10, 5, 'knit'), drag: dz },
  { name: 'd_300_early', what: '(d) 300 tiles, the dragged freeform 2nd in the tree (299 independent tiles after it)', features: quilt(20, 15, 'early'), drag: dz },
  { name: 'd_300_late', what: '(d) 300 tiles, the dragged freeform last (only it re-runs)', features: quilt(20, 15, 'late'), drag: dz },
  { name: 'd_300_knit', what: '(d) 300 tiles, freeform last, then a knit of all 300 (one 300-face body re-tessellated)', features: quilt(20, 15, 'knit'), drag: dz },
];

fs.mkdirSync(OUT, { recursive: true });
const index = [];
for (const c of cases) {
  const text = doc(c.features);
  const hits = text.split(c.drag.text).length - 1;
  if (hits !== 1) throw new Error(`${c.name}: drag text found ${hits} times`);
  fs.writeFileSync(path.join(OUT, `${c.name}.ckpart`), text);
  index.push({ name: c.name, what: c.what, file: `${c.name}.ckpart`, drag: { close: '', ...c.drag } });
}
fs.writeFileSync(path.join(OUT, 'cases.json'), JSON.stringify(index, null, 1) + '\n');
console.log(`wrote ${index.length} cases to ${OUT}`);
