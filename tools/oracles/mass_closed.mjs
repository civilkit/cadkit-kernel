// Closed-form mass references for the mass.brep re-base (tools/mass_reference.json), ported from tools/mass_reference_closed.py.
// Independent of both kernels: textbook formulas and composite Gauss-Legendre quadrature (tolerance ~1e-12).
// Each entry: { volume?, area?, com? } for the brep part of that name (tools/brep_cases.mjs). tools/mass_reference_check.mjs compares
// these values with the committed JSON. Not ported (python only): sweepCut, flangeBolt@13 thread cuts, chamferCorner3 area, loftConn area.
const PI = Math.PI;
// 16-point Gauss-Legendre nodes by Newton iteration on P16
const GL = (() => {
  const n = 16, x = [], w = [];
  for (let i = 0; i < n; i++) {
    let z = Math.cos((PI * (i + 0.75)) / (n + 0.5)), pp = 0;
    for (let it = 0; it < 100; it++) {
      let p1 = 1, p2 = 0;
      for (let j = 0; j < n; j++) { const p3 = p2; p2 = p1; p1 = ((2 * j + 1) * z * p2 - j * p3) / (j + 1); }
      pp = (n * (z * p1 - p2)) / (z * z - 1);
      const dz = p1 / pp; z -= dz; if (Math.abs(dz) < 1e-16) break;
    }
    x.push(z); w.push(2 / ((1 - z * z) * pp * pp));
  }
  return { x, w };
})();
const quad = (f, a, b, panels = 64) => {
  let s = 0; const h = (b - a) / panels;
  for (let k = 0; k < panels; k++) { const lo = a + k * h, m = lo + h / 2; for (let i = 0; i < GL.x.length; i++) s += GL.w[i] * f(m + (h / 2) * GL.x[i]); }
  return (s * h) / 2;
};
// ruled lateral area of the profile p(s) twisted by w rad per unit length about the origin over height h:
// |r_s x r_t|^2 = |p'|^2 (1 + w^2 |p|^2) - w^2 (p' . Jp)^2, independent of t
const lateral = (p, dp, s0, s1, w, h) => h * quad((s) => {
  const [px, py] = p(s), [dx, dy] = dp(s);
  const n2 = (dx * dx + dy * dy) * (1 + w * w * (px * px + py * py)) - w * w * (dx * -py + dy * px) ** 2;
  return Math.sqrt(Math.max(n2, 0));
}, s0, s1);
const polyLateral = (pts, ctr, w, h) => pts.reduce((t, a0, i) => {
  const a = [a0[0] - ctr[0], a0[1] - ctr[1]], b = [pts[(i + 1) % pts.length][0] - ctr[0], pts[(i + 1) % pts.length][1] - ctr[1]];
  return t + lateral((s) => [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s], () => [b[0] - a[0], b[1] - a[1]], 0, 1, w, h);
}, 0);
const circLateral = (c, r, w, h) => lateral((s) => [c[0] + r * Math.cos(s), c[1] + r * Math.sin(s)], (s) => [-r * Math.sin(s), r * Math.cos(s)], 0, 2 * PI, w, h);
// centroid of a twisted prism: mean rotation of the slice centroid over the twist (slices turn tw * t / depth)
const twistedCom = (cx, cy, ctr, tw, t0, t1) => {
  const d = t1 - t0, a0 = (tw * t0) / d, a1 = (tw * t1) / d;
  const mc = (Math.sin(a1) - Math.sin(a0)) / (a1 - a0), ms = (Math.cos(a0) - Math.cos(a1)) / (a1 - a0);
  const rx = cx - ctr[0], ry = cy - ctr[1];
  return [ctr[0] + mc * rx - ms * ry, ctr[1] + ms * rx + mc * ry];
};
const topWorld = ([sx, sy], t) => [sx, t, -sy]; // top plane: sketch (x, y) -> world (x, t, -y)
export const closed = {};
{
  const box = [[0, 0], [40, 0], [40, 20], [0, 20]];
  for (const [name, tw, ctr, t0, t1] of [['twistBox', PI / 2, [0, 0], 0, 10], ['twistBoxNeg', -PI / 2, [0, 0], -5, 5], ['twistBoxCentre', PI / 2, [20, 10], 0, 10]]) {
    const h = t1 - t0;
    closed[name] = { volume: 800 * h, area: 1600 + polyLateral(box, ctr, tw / h, h), com: topWorld(twistedCom(20, 10, ctr, tw, t0, t1), (t0 + t1) / 2) };
  }
  const Ar = PI * 100 - PI * 9, w = (2 * PI) / 10;
  closed.twistRing = {
    volume: Ar * 10, area: 2 * Ar + circLateral([5, 3], 10, w, 10) + circLateral([8, 5], 3, w, 10),
    com: topWorld(twistedCom((PI * 100 * 5 - PI * 9 * 8) / Ar, (PI * 100 * 3 - PI * 9 * 5) / Ar, [0, 0], 2 * PI, 0, 10), 5),
  };
  // sweepTwist: square (1,1)-(3,3) along the path x=5 (sketch (5,0)), y 0..20, twisted 90 deg about the path axis
  const sq = [[1, 1], [3, 1], [3, 3], [1, 3]];
  closed.sweepTwist = { volume: 80, area: 8 + polyLateral(sq, [5, 0], PI / 2 / 20, 20), com: topWorld(twistedCom(2, 2, [5, 0], PI / 2, 0, 20), 10) };
}
{
  // screw sweeps (pitch 2, 3 turns, helix axis radius 4): V = Theta int r dA, lateral = Theta int sqrt(r'^2 (r^2 + c^2) + z'^2 r^2) ds
  const c = 2 / (2 * PI), Th = 6 * PI;
  const trap = [[3.3, -0.5], [4.5, -0.3], [4.5, 0.3], [3.3, 0.5]], wd = (r) => 1 - (r - 3.3) / 3;
  let A = 2 * quad(wd, 3.3, 4.5);
  for (let i = 0; i < 4; i++) {
    const [r0, z0] = trap[i], [r1, z1] = trap[(i + 1) % 4];
    A += Th * quad((s) => Math.sqrt((r1 - r0) ** 2 * ((r0 + (r1 - r0) * s) ** 2 + c * c) + (z1 - z0) ** 2 * (r0 + (r1 - r0) * s) ** 2), 0, 1);
  }
  const V = Th * quad((r) => r * wd(r), 3.3, 4.5);
  closed.sweepHelixTrap = { volume: V, area: A, com: [0, 0, 3] };
  closed.sweepHelixRev = { volume: V, area: A, com: [0, 0, -3] };
  closed.sweepHelixLeft = { volume: V, area: A, com: [0, 0, 3] };
  closed.sweepHelixCircle = {
    volume: Th * 4 * PI * 0.25, com: [0, 0, 3],
    area: Th * quad((t) => Math.sqrt((0.5 * Math.sin(t)) ** 2 * ((4 + 0.5 * Math.cos(t)) ** 2 + c * c) + (0.5 * Math.cos(t)) ** 2 * (4 + 0.5 * Math.cos(t)) ** 2), 0, 2 * PI) + 2 * PI * 0.25,
  };
}
// chamfers on the 40 x 20 x 10 box (edge length 40) and the cylinder r10 h10: wedge 0.5 d1 d2 L, Pappus for the ring
closed.chamferDD = { volume: 8000 - 0.5 * 2 * 3 * 40 };
closed.chamferAD = { volume: 8000 - 0.5 * 2 * (2 * Math.tan((30 * PI) / 180)) * 40 };
closed.chamferCylTopDD = { volume: PI * 100 * 10 - 2 * PI * (10 - 1 / 3) * (0.5 * 1 * 2) };
