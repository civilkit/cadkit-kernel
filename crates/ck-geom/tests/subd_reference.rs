//! `ck_geom::subd` against an independent evaluator written here from the published subdivision rules
//! (Catmull-Clark 1978; semi-sharp creases after DeRose, Kass and Truong 1998), sharing no code with the module:
//! plain face lists and hash maps, every rule spelled out again.
//!
//! * One to three subdivision steps: every new point equal (to rounding) on cages with n-gons, creases, fractional
//!   and integer semi-sharp edges, corners and an open boundary.
//! * Limit positions and normals: the reference subdivides six more steps (no limit masks: the points converge to
//!   the limit surface on their own) and takes the normal of the tiny ring round each point.
use ck_geom::subd::{cages, Cage, Mesh, CREASE};
use ck_geom::Vec3;
use std::collections::HashMap;

/// The reference mesh: faces as point lists, sharpness per undirected edge, corner flags.
#[derive(Clone)]
struct Ref {
    p: Vec<Vec3>,
    f: Vec<Vec<usize>>,
    s: HashMap<(usize, usize), f64>,
    corner: Vec<bool>,
}

fn key(a: usize, b: usize) -> (usize, usize) {
    (a.min(b), a.max(b))
}

impl Ref {
    fn from(c: &Cage) -> Ref {
        let mut s = HashMap::new();
        for &(a, b, x) in &c.sharp {
            s.insert(key(a as usize, b as usize), x);
        }
        let mut corner = vec![false; c.v.len()];
        for &k in &c.corners {
            corner[k as usize] = true;
        }
        Ref { p: c.v.clone(), f: c.f.iter().map(|f| f.iter().map(|&x| x as usize).collect()).collect(), s, corner }
    }

    /// edge -> faces on it
    fn edge_faces(&self) -> HashMap<(usize, usize), Vec<usize>> {
        let mut m: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
        for (i, f) in self.f.iter().enumerate() {
            for k in 0..f.len() {
                m.entry(key(f[k], f[(k + 1) % f.len()])).or_default().push(i);
            }
        }
        m
    }

    /// sharpness of an edge: open edges are infinitely sharp
    fn sharp(&self, e: (usize, usize), ef: &HashMap<(usize, usize), Vec<usize>>) -> f64 {
        if ef[&e].len() == 1 {
            f64::INFINITY
        } else {
            self.s.get(&e).copied().unwrap_or(0.0)
        }
    }

    fn step(&self) -> (Ref, HashMap<(usize, usize), usize>, Vec<usize>) {
        let ef = self.edge_faces();
        let centroid = |f: &Vec<usize>| f.iter().fold(Vec3::ZERO, |a, &i| a + self.p[i]) * (1.0 / f.len() as f64);
        let fpt: Vec<Vec3> = self.f.iter().map(centroid).collect();
        // vertex -> incident edges and faces
        let mut ve: Vec<Vec<(usize, usize)>> = vec![vec![]; self.p.len()];
        for &e in ef.keys() {
            ve[e.0].push(e);
            ve[e.1].push(e);
        }
        let mut vf: Vec<Vec<usize>> = vec![vec![]; self.p.len()];
        for (i, f) in self.f.iter().enumerate() {
            for &v in f {
                vf[v].push(i);
            }
        }
        let mut out = Vec::new();
        // vertex points first (same numbering as before)
        for v in 0..self.p.len() {
            let p = self.p[v];
            let es = &ve[v];
            let n = es.len() as f64;
            let sharp: Vec<((usize, usize), f64)> = es.iter().map(|&e| (e, self.sharp(e, &ef))).filter(|x| x.1 > 0.0).collect();
            let other = |e: (usize, usize)| if e.0 == v { e.1 } else { e.0 };
            let smooth = || {
                let q = vf[v].iter().fold(Vec3::ZERO, |a, &f| a + fpt[f]) * (1.0 / vf[v].len() as f64);
                let r = es.iter().fold(Vec3::ZERO, |a, &e| a + (p + self.p[other(e)]) * 0.5) * (1.0 / n);
                (q + r * 2.0 + p * (n - 3.0)) * (1.0 / n)
            };
            let open = es.iter().any(|e| ef[e].len() == 1);
            let q = if self.corner[v] {
                p
            } else if sharp.len() < 2 {
                smooth()
            } else {
                let hard = if sharp.len() == 2 { (p * 6.0 + self.p[other(sharp[0].0)] + self.p[other(sharp[1].0)]) * 0.125 } else { p };
                let avg = sharp.iter().map(|x| x.1).sum::<f64>() / sharp.len() as f64;
                if avg >= 1.0 || open {
                    hard
                } else {
                    smooth() * (1.0 - avg) + hard * avg
                }
            };
            out.push(q);
        }
        let mut epi = HashMap::new();
        let mut keys: Vec<(usize, usize)> = ef.keys().copied().collect();
        keys.sort();
        for e in keys {
            let mid = (self.p[e.0] + self.p[e.1]) * 0.5;
            let s = self.sharp(e, &ef);
            let fs = &ef[&e];
            let q = if s >= 1.0 {
                mid
            } else {
                let sm = (self.p[e.0] + self.p[e.1] + fpt[fs[0]] + fpt[fs[1]]) * 0.25;
                sm * (1.0 - s) + mid * s
            };
            epi.insert(e, out.len());
            out.push(q);
        }
        let mut fpi = Vec::new();
        for &q in &fpt {
            fpi.push(out.len());
            out.push(q);
        }
        let mut faces = Vec::new();
        let mut s = HashMap::new();
        for (i, f) in self.f.iter().enumerate() {
            let n = f.len();
            for k in 0..n {
                let (a, b, z) = (f[k], f[(k + 1) % n], f[(k + n - 1) % n]);
                faces.push(vec![a, epi[&key(a, b)], fpi[i], epi[&key(z, a)]]);
            }
        }
        for (&e, &x) in &self.s {
            if ef.get(&e).map_or(false, |f| f.len() == 2) {
                let y = if x.is_infinite() { x } else { x - 1.0 };
                if y > 0.0 {
                    s.insert(key(e.0, epi[&e]), y);
                    s.insert(key(e.1, epi[&e]), y);
                }
            }
        }
        let mut corner = self.corner.clone();
        corner.resize(out.len(), false);
        (Ref { p: out, f: faces, s, corner }, epi, fpi)
    }
}

/// The cages: every rule appears at least once.
fn cases() -> Vec<(&'static str, Cage)> {
    let mut out = vec![("cube", cages::cube(20.0)), ("pentagonal prism", cages::prism(5, 15.0, 16.0)), ("torus", cages::torus(20.0, 7.0, 8, 6))];
    let mut c = cages::cube(20.0);
    c.sharp = vec![(4, 5, CREASE), (5, 7, CREASE), (7, 6, CREASE), (6, 4, CREASE)];
    out.push(("cube, creased top rim", c));
    let mut c = cages::cube(20.0);
    c.sharp = vec![(4, 5, 0.4), (5, 7, 1.7), (7, 6, 2.0), (0, 1, 0.5)];
    out.push(("cube, fractional and integer sharpness", c));
    let mut c = cages::prism(6, 12.0, 30.0);
    c.corners = vec![0, 9];
    c.sharp = vec![(0, 6, CREASE), (6, 7, 1.3)];
    out.push(("hexagonal prism, corners and a crease", c));
    let mut c = cages::grid_box(2, 20.0, |p| p);
    c.f.truncate(c.f.len() - 4); // one side open
    out.push(("open box", c));
    out
}

#[test]
fn every_new_point_follows_the_published_rules() {
    for (name, cage) in cases() {
        let mut ours = Mesh::from_cage(&cage).unwrap();
        let mut r = Ref::from(&cage);
        for level in 1..=3 {
            let next = ours.subdivide();
            let (rn, epi, fpi) = r.step();
            // our numbering: points, then one per edge in our edge order, then face points in face order
            let nv = ours.v.len();
            for v in 0..nv {
                assert!(next.v[v].dist(rn.p[v]) < 1e-11, "{name} level {level}: vertex point {v}: {:?} vs {:?}", next.v[v], rn.p[v]);
            }
            for (i, e) in ours.edges.iter().enumerate() {
                let j = epi[&key(e[0] as usize, e[1] as usize)];
                assert!(next.v[nv + i].dist(rn.p[j]) < 1e-11, "{name} level {level}: edge point {e:?}");
            }
            for f in 0..ours.num_faces() {
                assert!(next.v[nv + ours.edges.len() + f].dist(rn.p[fpi[f]]) < 1e-11, "{name} level {level}: face point {f}");
            }
            // renumber the reference to ours so the next step compares like with like
            let mut map = vec![0usize; rn.p.len()];
            for v in 0..nv {
                map[v] = v;
            }
            for (i, e) in ours.edges.iter().enumerate() {
                map[epi[&key(e[0] as usize, e[1] as usize)]] = nv + i;
            }
            for f in 0..ours.num_faces() {
                map[fpi[f]] = nv + ours.edges.len() + f;
            }
            let mut p = vec![Vec3::ZERO; rn.p.len()];
            let mut corner = vec![false; rn.p.len()];
            for (i, &m) in map.iter().enumerate() {
                p[m] = rn.p[i];
                corner[m] = rn.corner[i];
            }
            r = Ref {
                p,
                f: rn.f.iter().map(|f| f.iter().map(|&x| map[x]).collect()).collect(),
                s: rn.s.iter().map(|(&(a, b), &x)| (key(map[a], map[b]), x)).collect(),
                corner,
            };
            ours = next;
        }
    }
}

#[test]
fn limit_positions_and_normals_match_deep_subdivision() {
    for (name, cage) in cases() {
        if name == "open box" || name == "torus" {
            continue; // (the torus is all regular: its exact patches are checked in the unit tests)
        }
        // after one step every face is a quad (the limit masks need that); sharpness 2.0 or less has decayed by step 2
        let mut ours = Mesh::from_cage(&cage).unwrap();
        let mut r = Ref::from(&cage);
        for _ in 0..2 {
            ours = ours.subdivide();
            r = r.step().0;
        }
        let size = {
            let (mut lo, mut hi) = (Vec3::new(1e300, 1e300, 1e300), Vec3::new(-1e300, -1e300, -1e300));
            for &p in &ours.v {
                lo = lo.min(p);
                hi = hi.max(p);
            }
            lo.dist(hi)
        };
        let lim = ours.limit_points();
        let mut deep = r.clone();
        for _ in 0..6 {
            deep = deep.step().0; // old points keep their numbers
        }
        // the two numberings differ after a step (edge points are listed in a different order): match the points by
        // position (equal to rounding, see the test above)
        let mut worst = (0.0f64, 0.0f64);
        for v in 0..ours.v.len() {
            let rv = (0..r.p.len()).min_by(|&a, &b| r.p[a].dist(ours.v[v]).total_cmp(&r.p[b].dist(ours.v[v]))).unwrap();
            assert!(r.p[rv].dist(ours.v[v]) < 1e-9, "{name}: point {v} has no match");
            let d = lim[v].dist(deep.p[rv]);
            worst.0 = worst.0.max(d);
            assert!(d < 1e-3 * size, "{name}: limit of point {v} off by {d}");
            if let Some(n) = ours.limit_normal(v as u32) {
                // the normal of the tiny ring of quads round v after six more steps
                let mut acc = Vec3::ZERO;
                for f in &deep.f {
                    if let Some(k) = f.iter().position(|&x| x == rv) {
                        let (a, b) = (deep.p[f[(k + 1) % 4]] - deep.p[rv], deep.p[f[(k + 3) % 4]] - deep.p[rv]);
                        acc = acc + a.cross(b);
                    }
                }
                let ang = n.dot(acc.normalize()).clamp(-1.0, 1.0).acos().to_degrees();
                worst.1 = worst.1.max(ang);
                assert!(ang < 0.5, "{name}: normal at point {v} off by {ang} deg");
            }
        }
        eprintln!("{name}: limit positions within {:.1e} mm, normals within {:.2e} deg of 6 more steps", worst.0, worst.1);
    }
}
