//! Near-miss booleans (S01), a quick subset of `tools/boolean_nearmiss.mjs`: operands that overlap, stand apart or are
//! turned by a tolerance-sized amount, each at the origin and again 1e6 mm out on every axis. A case passes when the result
//! is the exact body (volume to 1e-9 of the part), or the snapped body with a note on the feature, or a refusal in words
//! (an error with a detail). It fails on a wrong volume, an invalid body, a silent snap, or a cut that reports "removes
//! nothing" although it removes more than a tolerance-sized layer.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

struct Exec(Brep);
impl FeatureExec for Exec {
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

/// A prism on `front` (u = X, v = Y, extruded along Z from w0 to w1) or on `top` (u = X, v = -Z, along Y).
enum Shape {
    Poly(Vec<[f64; 2]>, f64, f64, &'static str),
    Cyl([f64; 2], f64, f64, f64, &'static str),
}

fn bx(u0: f64, v0: f64, u1: f64, v1: f64, w0: f64, w1: f64) -> Shape {
    Shape::Poly(vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]], w0, w1, "front")
}

/// The features of `steps` (op, shape), everything shifted by `o` mm on each axis.
fn part(steps: &[(&str, Shape)], o: f64) -> String {
    let mut f = vec![];
    for (n, (op, s)) in steps.iter().enumerate() {
        let (pl, w0) = match s {
            Shape::Poly(_, w0, _, pl) | Shape::Cyl(_, _, w0, _, pl) => (*pl, *w0),
        };
        // shift into the plane's own coordinates ('top': u = X, v = -Z, w = Y)
        let (su, sv, sw) = if pl == "top" { (o, -o, o) } else { (o, o, o) };
        f.push(format!(r#"{{"type":"plane","id":"P{n}","mode":"offset","base":{{"kind":"std","id":"{pl}"}},"offset":{}}}"#, w0 + sw));
        let (pts, ents, depth) = match s {
            Shape::Poly(p, w0, w1, _) => {
                let pts: Vec<String> = p.iter().enumerate().map(|(i, q)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, q[0] + su, q[1] + sv)).collect();
                let ents: Vec<String> = (0..p.len()).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % p.len())).collect();
                (pts.join(","), ents.join(","), w1 - w0)
            }
            Shape::Cyl(c, r, w0, w1, _) => (format!(r#"{{"id":"c","x":{},"y":{}}}"#, c[0] + su, c[1] + sv), format!(r#"{{"type":"circle","id":"e1","c":"c","r":{r}}}"#), w1 - w0),
        };
        f.push(format!(r#"{{"type":"sketch","id":"S{n}","plane":{{"kind":"feature","id":"P{n}"}},"points":[{pts}],"entities":[{ents}],"constraints":[]}}"#));
        let flip = if *op == "cut" { r#","flip":true"# } else { "" };
        f.push(format!(r#"{{"type":"extrude","id":"F{n}","op":"{op}","sketch":"S{n}","end":"blind","depth":{depth}{flip}}}"#));
    }
    format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, f.join(","))
}

struct Out {
    errs: Vec<String>,
    warns: Vec<String>,
    vol: f64,
    lumps: usize,
    valid: bool,
}

fn regen_at(steps: &[(&str, Shape)], o: f64) -> Out {
    let src = part(steps, o);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let b = ex.0.body.as_ref().unwrap();
    Out {
        errs: r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect(),
        warns: r.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect(),
        vol: ck_topo::mass::mass_props(b).volume,
        lumps: b.num_lumps(),
        valid: ck_check::validate(b, 1e-6).is_empty(),
    }
}

/// What a case may come out as.
struct Want {
    /// exact volume (and lump count)
    vol: f64,
    lumps: usize,
    /// the volume (and lump count) when the near miss closes (d = 0), acceptable with a note
    alt: Option<(f64, usize)>,
    /// a `cutNoEffect` refusal is acceptable when it gives a reason (the removed layer is tolerance-sized)
    no_effect_ok: bool,
}

fn check(name: &str, steps: &[(&str, Shape)], w: Want) -> Vec<String> {
    let mut bad = vec![];
    for o in [0.0, 1e6] {
        let r = regen_at(steps, o);
        let at = if o == 0.0 { "origin" } else { "far" };
        let eps = 1e-9 * w.vol.abs().max(w.alt.map_or(0.0, |a| a.0)).max(1.0);
        if let Some(e) = r.errs.first() {
            // a refusal must say why; "removes nothing" only for a tolerance-sized change
            let reasoned = e.contains("\"detail\"") || e.contains("\"hint\"");
            if !reasoned || (e.contains("cutNoEffect") && !w.no_effect_ok) {
                bad.push(format!("{name} @{at}: refused without a fitting reason: {e}"));
            }
            continue;
        }
        if !r.valid {
            bad.push(format!("{name} @{at}: invalid body (volume {})", r.vol));
        } else if (r.vol - w.vol).abs() <= eps && r.lumps == w.lumps {
            // exact
        } else if let Some((av, al)) = w.alt.filter(|a| (r.vol - a.0).abs() <= eps && r.lumps == a.1) {
            if r.warns.is_empty() {
                bad.push(format!("{name} @{at}: snapped silently to {av} ({al} lumps), want {} ({} lumps)", w.vol, w.lumps));
            }
        } else {
            bad.push(format!("{name} @{at}: volume {} in {} lumps, want {} in {} ({:?})", r.vol, r.lumps, w.vol, w.lumps, r.warns));
        }
    }
    bad
}

fn cyl_v(r: f64, h: f64) -> f64 {
    PI * r * r * h
}

/// Circular segment of sagitta h, stable for tiny h.
fn seg(r: f64, h: f64) -> f64 {
    let t = 2.0 * ((h * (2.0 * r - h)).sqrt() / r).asin();
    let tms = if t < 1e-2 { t.powi(3) / 6.0 - t.powi(5) / 120.0 } else { t - t.sin() };
    r * r * tms / 2.0
}

/// Area of the intersection of two disks (radii a, b; centres d apart, d > |a - b|).
fn lens(a: f64, b: f64, d: f64) -> f64 {
    let x = (d * d + a * a - b * b) / (2.0 * d);
    seg(a, a - x) + seg(b, b - (d - x))
}

#[test]
fn near_miss_subset() {
    let mut bad = vec![];
    // a pocket a thousandth deep is cut; one 1e-5 deep is merged away and refused with the depth
    bad.extend(check("pocket 1e-3 deep", &[("add", bx(0.0, 0.0, 10.0, 10.0, 0.0, 10.0)), ("cut", bx(3.0, 3.0, 7.0, 7.0, 10.0 - 1e-3, 20.0))], Want { vol: 1000.0 - 16e-3, lumps: 1, alt: None, no_effect_ok: false }));
    bad.extend(check("pocket 1e-5 deep", &[("add", bx(0.0, 0.0, 10.0, 10.0, 0.0, 10.0)), ("cut", bx(3.0, 3.0, 7.0, 7.0, 10.0 - 1e-5, 20.0))], Want { vol: 1000.0 - 16e-5, lumps: 1, alt: None, no_effect_ok: true }));
    // two boxes 1e-5 apart: two lumps, or one lump with a note that the gap was filled
    bad.extend(check("fuse boxes 1e-5 apart", &[("add", bx(0.0, 0.0, 10.0, 10.0, 0.0, 10.0)), ("add", bx(10.0 + 1e-5, 0.0, 20.0 + 1e-5, 10.0, 0.0, 10.0))], Want { vol: 2000.0, lumps: 2, alt: Some((2000.0 + 1e-3, 1)), no_effect_ok: false }));
    // a plug 1e-5 thinner than its hole
    let plate = 4000.0 - cyl_v(5.0, 10.0);
    bad.extend(check(
        "plug r5-1e-5 in hole r5",
        &[("add", bx(-10.0, -10.0, 10.0, 10.0, 0.0, 10.0)), ("cut", Shape::Cyl([0.0, 0.0], 5.0, -1.0, 11.0, "front")), ("add", Shape::Cyl([0.0, 0.0], 5.0 - 1e-5, 0.0, 10.0, "front"))],
        Want { vol: plate + cyl_v(5.0 - 1e-5, 10.0), lumps: 2, alt: Some((4000.0, 1)), no_effect_ok: false },
    ));
    // a hole re-drilled 1e-6 wider: cut, or refused in words
    bad.extend(check(
        "hole r5 re-drilled r5+1e-6",
        &[("add", bx(-10.0, -10.0, 10.0, 10.0, 0.0, 10.0)), ("cut", Shape::Cyl([0.0, 0.0], 5.0, -1.0, 11.0, "front")), ("cut", Shape::Cyl([0.0, 0.0], 5.0 + 1e-6, -1.0, 11.0, "front"))],
        Want { vol: 4000.0 - cyl_v(5.0 + 1e-6, 10.0), lumps: 1, alt: Some((plate, 1)), no_effect_ok: true },
    ));
    // a lying cylinder pressed 1e-4 into a block cuts a shallow groove
    bad.extend(check(
        "lying cylinder pressed 1e-4 in, cut",
        &[("add", bx(-10.0, -10.0, 10.0, 10.0, -10.0, 0.0)), ("cut", Shape::Cyl([0.0, -(5.0 - 1e-4)], 5.0, -12.0, 12.0, "top"))],
        Want { vol: 4000.0 - 20.0 * seg(5.0, 1e-4), lumps: 1, alt: None, no_effect_ok: false },
    ));
    // a hole r1 crossing the wall of a cylinder r10 with its edge 1e-5 beside the seam (+X)
    let c = 1.0 + 1e-5;
    bad.extend(check(
        "hole r1 1e-5 beside the seam",
        &[("add", Shape::Cyl([0.0, 0.0], 10.0, 0.0, 10.0, "front")), ("cut", Shape::Cyl([10.0, c], 1.0, -1.0, 11.0, "front"))],
        Want { vol: cyl_v(10.0, 10.0) - 10.0 * lens(10.0, 1.0, (100.0 + c * c).sqrt()), lumps: 1, alt: None, no_effect_ok: false },
    ));
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
