// `mbdRun` (docs/mbd.md) on a built wasm: closed forms, bad input, and the time of the largest run the limits allow.
// usage: node tools/mbd_check.mjs [--wasm path]
import { readFileSync } from 'node:fs';
import { performance } from 'node:perf_hooks';
import { Kernel } from './kernel.mjs';

const at = process.argv.indexOf('--wasm');
const wasm = at > 0 ? process.argv[at + 1] : 'target/wasm32-unknown-unknown/release/ck_wasm.opt.wasm';
const kernel = new Kernel(new WebAssembly.Module(readFileSync(wasm)));
let failed = 0;
const ok = (name, pass, detail = '') => {
  if (!pass) failed++;
  console.log(`${pass ? 'PASS' : 'FAIL'} ${name}${detail ? ` (${detail})` : ''}`);
};
const run = (req) => {
  const r = kernel.request(JSON.stringify({ id: 1, msg: { type: 'mbdRun', ...req } }));
  if (r.trap) throw new Error(`trap: ${r.trap}`);
  const j = JSON.parse(r.json);
  if (!j.ok) throw new Error(j.error);
  return j.result;
};

// four-bar in x-z: crank 100, coupler 300, rocker 250, ground 320, driven by the height of the crank tip
const [a, b, c, d] = [100, 300, 250, 320];
const tip = (t) => {
  const p = [a * Math.cos(t), a * Math.sin(t)];
  const l = Math.hypot(d - p[0], -p[1]);
  const u = [(d - p[0]) / l, -p[1] / l];
  const along = (b * b - c * c + l * l) / (2 * l);
  const up = Math.sqrt(b * b - along * along);
  return [p[0] + u[0] * along - u[1] * up, p[1] + u[1] * along + u[0] * up];
};
const t0 = Math.PI / 6;
const p0 = [a * Math.cos(t0), 0, a * Math.sin(t0)];
const q0 = [tip(t0)[0], 0, tip(t0)[1]];
const [lo, hi] = [-Math.PI / 3, (4 * Math.PI) / 9];
const four = run({
  bodies: [{ origin: p0 }, { origin: q0 }],
  joints: [
    { type: 'hinge', a: 0, b: null, at: [0, 0, 0], axis: [0, 1, 0] },
    { type: 'hinge', a: 1, b: null, at: [d, 0, 0], axis: [0, 1, 0] },
    { type: 'link', a: 0, pa: p0, b: 1, pb: q0 },
    { type: 'drive', body: 0, at: p0, dir: [0, 0, 1] },
  ],
  sweep: [{ joint: 3, from: a * Math.sin(lo), to: a * Math.sin(hi) }],
  steps: 29,
});
let worst = 0;
four.frames.forEach((f, i) => {
  const s = i / 28;
  const theta = Math.asin(Math.sin(lo) * (1 - s) + Math.sin(hi) * s);
  const want = tip(theta);
  const got = f.bodies[1].pos;
  const angle = (x, z) => (Math.atan2(z, x - d) * 180) / Math.PI;
  worst = Math.max(worst, Math.abs(angle(got[0], got[2]) - angle(want[0], want[1])));
});
ok('four-bar rocker angle', !four.error && four.frames.length === 29 && worst < 1e-8, `worst ${worst.toExponential(2)} deg`);

// lever on a hinge at the origin, propped at x = 400, loaded at (1000, 200, 0)
const lever = run({
  bodies: [{ origin: [0, 0, 0] }],
  joints: [
    { type: 'hinge', a: 0, b: null, at: [0, 0, 0], axis: [0, 1, 0] },
    { type: 'link', a: 0, pa: [400, 0, 0], b: null, pb: [400, 0, 300] },
  ],
  loads: [{ body: 0, at: [1000, 200, 0], force: [0, 50, -100] }],
}).frames[0];
const off = Math.max(
  Math.abs(lever.joints[1].tension - 250),
  ...lever.joints[0].reaction.map((v, k) => Math.abs(v - [0, -50, -150][k])),
  ...lever.forces[0].moment.map((v, k) => Math.abs(v - [20000, 0, -50000][k]) / 1000),
);
ok('lever tension, reaction and hinge moment', lever.held && off < 1e-8, `worst ${off.toExponential(2)}`);

const bad = [{ steps: 1e12 }, { bodies: [{ origin: [0, 0, 1e300] }] }, { joints: [{ type: 'ball', a: 9, b: null, at: [0, 0, 0] }] }];
ok('bad input', bad.every((r) => run(r).error?.code === 'badInput'));

// the largest run: 60 hinged arms (300 equations), as many steps as the work limit allows
const arms = [...Array(60).keys()];
const big = {
  bodies: arms.map((i) => ({ origin: [0, i, 0] })),
  joints: arms.map((i) => ({ type: 'hinge', a: i, b: null, at: [0, i, 0], axis: [0, 1, 0] })),
  steps: Math.floor(2e9 / 300 ** 3),
};
const start = performance.now();
const out = run(big);
ok('largest run is bounded', !out.error && out.frames.length === big.steps, `${big.steps} steps, ${((performance.now() - start) / 1000).toFixed(1)} s`);
// a serial chain near the equation limit: many retries of a large system, ended by the work limit
const links = [...Array(60).keys()];
const chain = {
  bodies: links.map((i) => ({ origin: [10 * i, 0, 0] })),
  joints: links.slice(0, 59).map((i) => ({ type: 'hinge', a: i, b: i ? i - 1 : null, at: [10 * i, 0, 0], axis: i % 2 ? [0, 0, 1] : [0, 1, 0] })),
  sweep: [{ joint: 59, from: 0, to: 100 }],
  steps: 2,
};
chain.joints.push({ type: 'drive', body: 58, at: [590, 0, 0], dir: [0, 0, 1] });
const t1 = performance.now();
const given = run(chain);
ok('a run that costs too much is given up', given.error?.code === 'unsolved' && given.error.message.startsWith('given up'), `${((performance.now() - t1) / 1000).toFixed(1)} s`);

// a lever on a spring: the resting angle against bisection, with the energy's slope written out
const squeeze = (t) => 300 - Math.hypot(250 * Math.cos(t) - 250, 250 * Math.sin(t) + 300);
const slope = (t) => (500 + 40 * squeeze(t)) * ((squeeze(t + 1e-6) - squeeze(t - 1e-6)) / 2e-6) + 2000 * 400 * Math.cos(t);
let [down, up] = [-0.45, 0];
for (let i = 0; i < 60; i++) {
  const mid = (down + up) / 2;
  if (slope(mid) > 0) up = mid;
  else down = mid;
}
const rest = run({
  bodies: [{ origin: [0, 0, 0] }],
  joints: [{ type: 'hinge', a: 0, b: null, at: [0, 0, 0], axis: [1, 0, 0] }],
  springs: [{ a: 0, pa: [0, 250, 0], b: null, pb: [0, 250, -300], rate: 40, preload: 500 }],
  loads: [{ body: 0, at: [0, 400, 0], force: [0, 0, -2000] }],
}).frames[0];
const angle = 2 * Math.atan2(rest.bodies[0].rot[1], rest.bodies[0].rot[0]);
ok('lever rests on its spring', rest.held && Math.abs(angle - down) < 1e-6, `off ${Math.abs(angle - down).toExponential(2)} rad`);

// the slowest search that finds nothing: 64 loose bodies falling, and one spring to start the search
const loose = [...Array(64).keys()];
const began = performance.now();
const fell = run({
  bodies: loose.map((i) => ({ origin: [0, 10 * i, 0] })),
  springs: [{ a: 0, pa: [0, 0, 0], b: null, pb: [0, 0, 100], rate: 1 }],
  loads: loose.slice(1).map((i) => ({ body: i, at: [0, 10 * i, 0], force: [0, 0, -1] })),
});
ok('a search with no end stops', fell.error?.code === 'unsolved', `${((performance.now() - began) / 1000).toFixed(1)} s`);
// pinion of radius 20 over a rack with 100 N on it, two turns: travel = -20 * angle, torque 2000 N mm
const rack = run({
  bodies: [{ origin: [0, 0, 0] }, { origin: [0, 0, -20] }],
  joints: [
    { type: 'hinge', a: 0, b: null, at: [0, 0, 0], axis: [0, 1, 0] },
    { type: 'slider', a: 1, b: null, at: [0, 0, -20], axis: [1, 0, 0] },
    { type: 'rack', pinion: 0, slider: 1, at: [0, 0, -20] },
    { type: 'drive', joint: 0 },
  ],
  loads: [{ body: 1, at: [0, 0, -30], force: [100, 0, 0] }],
  sweep: [{ joint: 3, from: 0, to: 720 }],
  steps: 3,
});
const end = rack.frames?.[2]?.joints ?? [];
ok('rack and pinion', !rack.error && Math.abs(end[1].travel + 80 * Math.PI) < 1e-7 && Math.abs(end[2].force + 100) < 1e-7 && Math.abs(end[3].effort - 2000) < 1e-6, JSON.stringify(end));

// motion over time: a 2 kg bob on 500 mm let go at 120 degrees is back after the period (elliptic integral)
const ellipK = (k) => {
  let [x, y] = [1, Math.sqrt(1 - k * k)];
  for (let i = 0; i < 12; i++) [x, y] = [(x + y) / 2, Math.sqrt(x * y)];
  return Math.PI / (2 * x);
};
const period = 4 * Math.sqrt(500 / 9806.65) * ellipK(Math.sin(Math.PI / 3));
const bob = [500 * Math.sin((2 * Math.PI) / 3), 0, -500 * Math.cos((2 * Math.PI) / 3)];
const pendulum = (dynamics) => ({
  bodies: [{ origin: [0, 0, 0], mass: 2, centre: bob }],
  joints: [{ type: 'hinge', a: 0, b: null, at: [0, 0, 0], axis: [0, 1, 0] }],
  dynamics,
});
const swing = run(pendulum({ duration: period, output: period / 4, tolerance: 1e-10 }));
const back = swing.frames?.[4]?.bodies[0].centre ?? [NaN, NaN, NaN];
const miss = Math.hypot(back[0] - bob[0], back[2] - bob[2]);
ok('pendulum period over time', !swing.error && miss < 1e-4 && swing.dynamics.energyError < 1e-5, `off ${miss.toExponential(2)} mm, energy ${swing.dynamics.energyError.toExponential(2)} N mm`);
// a motion over time that costs too much is given up, with the frames reached
const t2 = performance.now();
const long = run(pendulum({ duration: 1e5, output: 100, tolerance: 1e-12 }));
ok('a motion over time that costs too much is given up', long.error?.code === 'unsolved' && long.error.message.startsWith('given up') && long.frames.length === long.error.frame, `${long.frames.length} frames, ${((performance.now() - t2) / 1000).toFixed(1)} s`);
process.exit(failed ? 1 : 0);
