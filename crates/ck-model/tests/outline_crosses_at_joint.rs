//! A block whose sketch outline crosses itself next to the joint of a line and a rounding arc (or of two arcs): it is the block it is a
//! hair to either side, and it is joined to another body.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

struct Exec(Brep);
impl regen::FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

type P = (f64, f64);
const TOP: &str = r#"{"kind":"std","id":"top"}"#;

/// The volume, and the shortest edge.
fn build(features: &[String]) -> Result<(f64, f64), String> {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    if let Some(e) = r.errors.first() {
        return Err(e.error.describe());
    }
    let b = ex.0.body.as_ref().ok_or("no body")?;
    let short = b.edge_ids().map(|e| b.edge(e)).filter(|e| e.v0 != e.v1 || e.curve.kind() == "line").map(|e| (e.curve.eval(e.t0) - e.curve.eval((e.t0 + e.t1) / 2.0)).len()).fold(f64::MAX, f64::min);
    Ok((ck_topo::mass::mass_props(b).volume, short))
}

/// Closed outlines of lines, their corners rounded by arcs (radius 0: sharp).
fn sketch(id: &str, plane: &str, loops: &[(&[P], &[f64])]) -> String {
    let (mut p, mut e) = (vec![], vec![]);
    for (q, (poly, round)) in loops.iter().enumerate() {
        let l = (poly.to_vec(), round.to_vec());
        for i in 0..4 {
            let mut pt = |k: char, at: P| p.push(format!(r#"{{"id":"{q}{k}{i}","x":{},"y":{}}}"#, at.0, at.1));
            let [a, b] = ends(&l, i);
            pt('a', a);
            if round[i] > 0.0 {
                let (c, [u, v], half) = corner(&l, i);
                let (m, h) = ((u.0 + v.0, u.1 + v.1), round[i] / half.sin());
                pt('b', b);
                pt('m', (c.0 + m.0 * h / m.0.hypot(m.1), c.1 + m.1 * h / m.0.hypot(m.1)));
                e.push(format!(r#"{{"type":"arc","id":"r{q}{i}","c":"{q}m{i}","p1":"{q}a{i}","p2":"{q}b{i}"}}"#));
            }
            e.push(format!(r#"{{"type":"line","id":"e{q}{i}","p1":"{q}{}{i}","p2":"{q}a{}"}}"#, if round[i] > 0.0 { 'b' } else { 'a' }, (i + 1) % 4));
        }
    }
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

fn extrude(id: &str, sk: &str, depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"add","sketch":"{sk}","end":"blind","depth":{depth}}}"#)
}

/// Both outlines, the second moved by `by`: alone, and on a plate.
fn both(a: &(Vec<P>, Vec<f64>), b: &(Vec<P>, Vec<f64>), by: P) -> [Result<(f64, f64), String>; 2] {
    let moved: Vec<P> = b.0.iter().map(|p| (p.0 + by.0, p.1 + by.1)).collect();
    let plate = [sketch("F1", TOP, &[(&[(-90.0, -90.0), (90.0, -90.0), (90.0, 90.0), (-90.0, 90.0)], &[0.0; 4])]), extrude("F2", "F1", 2.0)];
    let block = [sketch("F3", TOP, &[(&a.0, &a.1), (&moved, &b.1)]), extrude("F4", "F3", 9.0)];
    [build(&block), build(&[plate, block].concat())]
}

fn check(name: &str, a: &(Vec<P>, Vec<f64>), b: &(Vec<P>, Vec<f64>), at: P, off: P) -> Vec<String> {
    let mut bad = vec![];
    // (far enough beside for the crossing to be one of its own; that moves the volume by under 0.2)
    // (an outline that touches the other from inside is a hole on one side, and joined to it on the other: either will do)
    let beside = [3e-4, -3e-4].map(|d| both(a, b, (at.0 + d, at.1 + d * 4.0 / 3.0)));
    let here = both(a, b, (at.0 + off.0, at.1 + off.1));
    for (k, x) in here.iter().enumerate() {
        let on = ["alone", "on the plate"][k];
        let near: Vec<f64> = beside.iter().filter_map(|b| b[k].as_ref().ok()).map(|b| b.0).collect();
        match x {
            Ok(x) if !near.is_empty() && near.iter().all(|y| (x.0 - y).abs() > 0.5) => bad.push(format!("{name} {off:?} {on}: volume {} beside {near:?}", x.0)),
            Ok(x) if x.1 < 1e-6 => bad.push(format!("{name} {off:?} {on}: an edge of {:.1e}", x.1)),
            Err(e) if near.len() == 2 => bad.push(format!("{name} {off:?} {on}: {e}")),
            _ => {}
        }
    }
    bad
}

fn quad(x0: f64, x1: f64, y0: f64, y1: f64) -> Vec<P> {
    vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
}

#[test]
fn a_block_keeps_all_its_pieces() {
    // a rounded rectangle and a rectangle over its corner: at 5e-9 mm past the joint, 3,527 of 7,778 mm3 were gone without an error
    let a = (quad(-12.0, 12.0, -10.0, 10.0), vec![3.0; 4]);
    let b = (quad(9.0, 30.0, 0.0, 20.0), vec![0.0; 4]);
    // (both areas, counting once the shared part, 3 mm of the first, up to its rounding)
    let corner = 3.0f64.powi(2) * (1.0 - std::f64::consts::PI / 4.0);
    let want = 9.0 * (24.0 * 20.0 - 4.0 * corner + 21.0 * 20.0 - (3.0 * 10.0 - corner));
    for d in [0.0, 5e-9, 1e-7, 1e-6, -1e-6] {
        let [alone, joined] = both(&a, &b, (d, 0.0));
        let (v, w) = (alone.unwrap().0, joined.unwrap().0);
        assert!((v - want).abs() < 0.01, "{d}: {v} want {want}");
        assert!((w - (180.0 * 180.0 * 2.0 + want * 7.0 / 9.0)).abs() < 0.01, "{d} on the plate: {w}");
    }
}

#[test]
fn a_line_crosses_next_to_a_joint() {
    let a = (quad(-12.0, 12.0, -10.0, 10.0), vec![3.0; 4]);
    let b = (quad(9.0, 30.0, 0.0, 20.0), vec![0.0; 4]);
    let bad: Vec<String> = [1e-9, 5e-9, 5e-8, -5e-8, 5e-7, -5e-7, 3e-6, -3e-6, 9e-6, -9e-6, 1.1e-5, -1.1e-5].iter().flat_map(|d| check("line", &a, &b, (0.0, 0.0), (*d, 0.0))).collect();
    assert!(bad.is_empty(), "{bad:#?}");
}

#[test]
fn any_outline_over_any_joint() {
    let mut z = 0x9E3779B97F4A7C15u64;
    let mut rnd = |a: f64, b: f64| {
        z ^= z << 13;
        z ^= z >> 7;
        z ^= z << 17;
        a + (b - a) * ((z >> 11) as f64 / (1u64 << 53) as f64)
    };
    let mut bad = vec![];
    // (`N=2000` for a long run)
    let n: usize = std::env::var("N").map_or(150, |x| x.parse().unwrap());
    for k in 0..n {
        let mut any = |slant: f64| {
            let (w, h) = (rnd(8.0, 20.0), rnd(8.0, 20.0));
            let mut q = quad(-w, w, -h, h);
            q.iter_mut().for_each(|p| *p = (p.0 + rnd(-slant, slant), p.1 + rnd(-slant, slant)));
            (q, (0..4).map(|_| if rnd(0.0, 1.0) < 0.25 { 0.0 } else { rnd(0.5, 5.0) }).collect::<Vec<f64>>())
        };
        let (a, b) = (any(if k % 2 == 0 { 0.0 } else { 3.0 }), any(if k % 3 == 0 { 0.0 } else { 3.0 }));
        // a joint of the first on a point of the second: on a line, on a rounding, or on a joint of its own
        let (p, q) = (ends(&a, k % 4)[k / 4 % 2], ends(&b, k / 8 % 4));
        let c = ends(&b, (k / 8 + 1) % 4)[0];
        let q = match k % 5 {
            0 => q[0],
            1 => middle(&b, k / 8 % 4),
            _ => {
                let t = rnd(0.2, 0.8);
                (q[1].0 + (c.0 - q[1].0) * t, q[1].1 + (c.1 - q[1].1) * t)
            }
        };
        let (r, th) = (10f64.powf(rnd(-9.0, -4.7)), rnd(0.0, 6.28));
        bad.extend(check(&format!("{k}"), &a, &b, (p.0 - q.0, p.1 - q.1), (r * th.cos(), r * th.sin())));
    }
    // (open, docs/issues.md: the block is right, and joining it to the plate is refused with an error)
    let (on, alone): (Vec<&String>, Vec<&String>) = bad.iter().partition(|b| b.contains("on the plate"));
    assert!(alone.is_empty() && on.len() * 50 <= n && on.iter().all(|b| b.contains("Failed")), "{} of {n}: {bad:#?}", bad.len());
}

/// Where the rounding of corner `i` begins and ends.
fn ends(l: &(Vec<P>, Vec<f64>), i: usize) -> [P; 2] {
    let (b, [u, v], half) = corner(l, i);
    let d = l.1[i] / half.tan();
    [(b.0 + u.0 * d, b.1 + u.1 * d), (b.0 + v.0 * d, b.1 + v.1 * d)]
}

/// The middle of the rounding of corner `i`.
fn middle(l: &(Vec<P>, Vec<f64>), i: usize) -> P {
    let (b, [u, v], half) = corner(l, i);
    let m = (u.0 + v.0, u.1 + v.1);
    let d = l.1[i] * (1.0 / half.sin() - 1.0) / m.0.hypot(m.1);
    (b.0 + m.0 * d, b.1 + m.1 * d)
}

/// The corner, the ways to its neighbours, and half its angle.
fn corner(l: &(Vec<P>, Vec<f64>), i: usize) -> (P, [P; 2], f64) {
    let (a, b, c) = (l.0[(i + 3) % 4], l.0[i], l.0[(i + 1) % 4]);
    let u = |q: P| ((q.0 - b.0) / (q.0 - b.0).hypot(q.1 - b.1), (q.1 - b.1) / (q.0 - b.0).hypot(q.1 - b.1));
    let (u, v) = (u(a), u(c));
    (b, [u, v], (u.0 * v.0 + u.1 * v.1).clamp(-1.0, 1.0).acos() / 2.0)
}
