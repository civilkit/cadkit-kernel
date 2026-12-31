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
// a long chain on torsion springs with a load at every link's end comes to rest: each spring carries the moment of the
// loads beyond it (the slowest settle the stage 3 review found)
const rotate = (q, p) => {
  const [w, x, y, z] = q;
  const t = [2 * (y * p[2] - z * p[1]), 2 * (z * p[0] - x * p[2]), 2 * (x * p[1] - y * p[0])];
  return [p[0] + w * t[0] + (y * t[2] - z * t[1]), p[1] + w * t[1] + (z * t[0] - x * t[2]), p[2] + w * t[2] + (x * t[1] - y * t[0])];
};
const n55 = [...Array(55).keys()];
const t3 = performance.now();
const hung = run({
  bodies: n55.map((i) => ({ origin: [100 * i, 0, 0] })),
  joints: n55.map((i) => ({ type: 'hinge', a: i, b: i ? i - 1 : null, at: [100 * i, 0, 0], axis: [0, 1, 0] })),
  antiRollBars: n55.map((i) => ({ a: i, b: i ? i - 1 : null, axis: [0, 1, 0], rate: 2000 })),
  loads: n55.map((i) => ({ body: i, at: [100 * i + 100, 0, 0], force: [0, 0, -1] })),
});
const rested = hung.frames?.[0];
let chainOff = Infinity;
if (rested) {
  const ends = n55.map((i) => {
    const b = rested.bodies[i];
    const r = rotate(b.rot, [100, 0, 0]);
    return [b.pos[0] + r[0], b.pos[2] + r[2]];
  });
  chainOff = 0;
  n55.forEach((k) => {
    const hinge = k ? ends[k - 1] : [0, 0];
    const moment = n55.slice(k).reduce((m, i) => m + (ends[i][0] - hinge[0]), 0);
    chainOff = Math.max(chainOff, Math.abs(Math.abs(rested.antiRollBars[k].torque) - moment) / moment);
  });
}
ok('a long sprung chain rests', !hung.error && rested.held && chainOff < 1e-6, `off ${chainOff.toExponential(2)}, ${((performance.now() - t3) / 1000).toFixed(1)} s`);

// a four-corner vehicle (a body, per corner a carrier on a spring and damper, a wheel on a hinge with a tyre) settled
// on its tyres and run at speed for a second: the tyres carry the weight, the front ones by the lever rule. Each wheel
// starts spinning at the speed over its loaded radius (the radius less its static load over the tyre's stiffness), so
// nothing slips at the start
const corners = [[1200, 750], [1200, -750], [-1500, 750], [-1500, -750]];
const tyreOf = (body, x, y) => ({
  body, centre: [x, y, 310], axis: [0, 1, 0], radius: 310, stiffness: 250, damping: 0.3, lowSpeed: 500, lowSpeedDamping: 1, relaxation: { longitudinal: 300, lateral: 400 },
  longitudinal: { B: 12, C: 1.65, E: 0.1, mu: 1.1 }, lateral: { B: 10, C: 1.3, E: -0.6, mu: 0.95 },
  valid: { load: [500, 9000], slipAngle: 12, slipRatio: 0.2 },
});
const weightN = 1440 * 9.80665;
const centreX = (70 * 1200 + 70 * -1500) / 1440;
const loaded = (x) => 310 - ((x > 0 ? weightN * (centreX + 1500) : weightN * (1200 - centreX)) / 2700 / 2) / 250;
const vehicle = { bodies: [{ origin: [0, 0, 520], mass: 1300, inertia: [4.5e8, 1.6e9, 1.8e9, 0, 0, 0], velocity: [20000, 0, 0] }], joints: [], springs: [], dampers: [], tyres: [] };
corners.forEach(([x, y]) => {
  const carrier = vehicle.bodies.length;
  vehicle.bodies.push({ origin: [x, y, 310], mass: 15, inertia: [1e5, 1e5, 1e5, 0, 0, 0], velocity: [20000, 0, 0] });
  vehicle.bodies.push({ origin: [x, y, 310], mass: 20, inertia: [6e5, 1e6, 6e5, 0, 0, 0], velocity: [20000, 0, 0], angularVelocity: [0, (20000 / loaded(x)) * (180 / Math.PI), 0] });
  vehicle.joints.push({ type: 'slider', a: carrier, b: 0, at: [x, y, 310], axis: [0, 0, 1] });
  vehicle.joints.push({ type: 'hinge', a: carrier + 1, b: carrier, at: [x, y, 310], axis: [0, 1, 0] });
  vehicle.springs.push({ a: 0, pa: [x, y, 610], b: carrier, pb: [x, y, 310], rate: 60 });
  vehicle.dampers.push({ a: 0, pa: [x, y, 610], b: carrier, pb: [x, y, 310], damping: 4 });
  vehicle.tyres.push(tyreOf(carrier + 1, x, y));
});
const t4 = performance.now();
const drove = run({ ...vehicle, speeds: [{ body: 0, dir: [1, 0, 0], times: [0, 1], values: [20000, 20000] }], dynamics: { duration: 1, output: 0.5, start: 'rest', tolerance: 1e-8 } });
const last = drove.frames?.[2];
const weight = 1440 * 9.80665;
let carOff = Infinity;
if (last) {
  const total = last.tyres.reduce((s, t) => s + t.load, 0);
  const centre = last.bodies.reduce((c, b, i) => c + vehicle.bodies[i].mass * b.centre[0], 0) / 1440;
  const rear = (last.tyres[2].contact[0] + last.tyres[3].contact[0]) / 2;
  const front = (last.tyres[0].contact[0] + last.tyres[1].contact[0]) / 2;
  const want = (weight * (centre - rear)) / (front - rear);
  carOff = Math.max(Math.abs(total - weight) / weight, Math.abs(last.tyres[0].load + last.tyres[1].load - want) / want);
}
ok('a vehicle runs on its tyres', !drove.error && carOff < 1e-6 && drove.dynamics.tyres.length === 4, `off ${carOff.toExponential(2)}, ${((performance.now() - t4) / 1000).toFixed(1)} s`);
// how long vehicle runs take: parked for 5 s, and 20 m/s for 20 s
const t5 = performance.now();
const parked = run({ ...vehicle, bodies: vehicle.bodies.map((b) => ({ ...b, velocity: [0, 0, 0], angularVelocity: [0, 0, 0] })), dynamics: { duration: 5, output: 1, start: 'rest' } });
ok('a vehicle stays parked for 5 s', !parked.error && parked.frames.length === 6, `${parked.dynamics.steps} steps, ${((performance.now() - t5) / 1000).toFixed(1)} s`);
const t6 = performance.now();
const cruise = run({ ...vehicle, speeds: [{ body: 0, dir: [1, 0, 0], times: [0, 20], values: [20000, 20000] }], dynamics: { duration: 20, output: 1, start: 'rest' } });
ok('a vehicle runs 20 s at 20 m/s', !cruise.error && cruise.frames.length === 21, `${cruise.dynamics.steps} steps, ${((performance.now() - t6) / 1000).toFixed(1)} s${cruise.error ? ` (${cruise.error.message} at frame ${cruise.error.frame})` : ''}`);
process.exit(failed ? 1 : 0);
