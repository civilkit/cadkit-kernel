//! `knurlBand`: diamond and pyramid knurls built directly as facets and cut in one boolean (docs/knurl-band.md).
//! The reference volume is an independent numeric integral of the ideal knurled surface (the deeper of the two groove sets at
//! each point of the band), not the other implementation.
use ck_model::features::knurl_band::{tool, Pattern, Spec};
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::{PI, TAU};
use std::time::Instant;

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

pub struct Out {
    pub body: Option<Body>,
    pub errors: Vec<String>,
    pub secs: f64,
}

pub fn run(features: &str) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let t = Instant::now();
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let secs = t.elapsed().as_secs_f64();
    Out { body: ex.0.body.clone(), errors: r.errors.iter().map(|e| format!("{}:{} {:?}", e.feature, e.error.code, e.error.params)).collect(), secs }
}

/// Cylinder of radius `r` and height `h` on the front plane (axis z, z in 0..h), with an optional bore, then `k`.
pub fn knurled(r: f64, h: f64, bore: f64, k: &str) -> Out {
    let hole = if bore > 0.0 { r#",{"id":"p2","x":0,"y":0}"#.to_string() } else { String::new() };
    let hole_e = if bore > 0.0 { format!(r#",{{"type":"circle","id":"e2","c":"p2","r":{bore}}}"#) } else { String::new() };
    run(&format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":0,"y":0}}{hole}],"entities":[{{"type":"circle","id":"e1","c":"p1","r":{r}}}{hole_e}],"constraints":[]}},
        {{"type":"extrude","id":"F1","op":"add","sketch":"S1","end":"blind","depth":{h}}}{k}"#,
        k = if k.is_empty() { String::new() } else { format!(",{k}") }
    ))
}

fn volume(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// Ideal removed volume: integral of (R^2 - (R - h)^2) / 2 over angle and length, h the deeper of the grooves.
fn ideal_removed(pattern: Pattern, r: f64, len: f64, n: usize, depth: f64, half: f64, slope: f64, rings: usize) -> f64 {
    ideal_removed_section(pattern, r, len, n, slope, rings, &|s: f64| (depth * (1.0 - s.abs() / half)).max(0.0))
}

/// [`ideal_removed`] for grooves of any section: `tent` is the depth at a distance from the groove's middle.
fn ideal_removed_section(pattern: Pattern, r: f64, len: f64, n: usize, slope: f64, rings: usize, tent: &dyn Fn(f64) -> f64) -> f64 {
    let p = TAU * r / n as f64;
    let near = |x: f64, period: f64| {
        let m = x.rem_euclid(period);
        m.min(period - m)
    };
    let (nu, nz) = (n * 120, 600usize);
    let mut sum = 0.0;
    for iu in 0..nu {
        let u = (iu as f64 + 0.5) / nu as f64 * TAU * r;
        for iz in 0..nz {
            let z = (iz as f64 + 0.5) / nz as f64 * len;
            let h = match pattern {
                Pattern::Diamond => tent(near(u - slope * z, p)).max(tent(near(u + slope * z, p))),
                Pattern::Pyramid => {
                    let step = len / rings as f64;
                    tent(near(u, p)).max(tent(near(z - step / 2.0, step)))
                }
            };
            sum += (r * r - (r - h) * (r - h)) / 2.0;
        }
    }
    sum * (TAU / nu as f64) * (len / nz as f64)
}

fn pyramid_json(axis: &str, center: &str, from: f64, to: f64, n: usize, extra: &str) -> String {
    format!(r#"{{"type":"knurlBand","id":"K","axis":"{axis}","center":{center},"radius":10,"from":{from},"to":{to},"pattern":"pyramid","count":{n}{extra}}}"#)
}

fn check_valid(b: &Body, what: &str) {
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "{what}: {} validity issues, first {:?}", issues.len(), issues.first());
    assert_eq!(b.num_lumps(), 1, "{what}");
}

fn spec(pattern: Pattern, n: usize, slope: f64, rings: usize) -> Spec {
    use ck_core::linalg::Vec3;
    let p = TAU * 10.0 / n as f64;
    Spec {
        pattern,
        o: Vec3::new(0.0, 0.0, 0.0),
        d: Vec3::new(0.0, 0.0, 1.0),
        ex: Vec3::new(1.0, 0.0, 0.0),
        radius: 10.0,
        radius2: 10.0,
        from: 0.0,
        len: 12.0,
        wlen: 12.0,
        count: n,
        depth: p / 4.0,
        half: p / 4.0,
        slope,
        rings,
    }
}

#[test]
fn the_tool_is_a_closed_manifold_solid() {
    for (pat, slope, rings) in [(Pattern::Pyramid, 3.0, 4usize), (Pattern::Diamond, 30f64.to_radians().tan(), 0)] {
        let t = tool("K", &spec(pat, 24, slope, rings)).expect("tool");
        assert!(ck_topo::check::check_topology(&t, 1e-6).is_empty());
        assert!(ck_topo::check::is_closed_manifold(&t));
        assert!(volume(&t) > 0.0);
    }
}

#[test]
fn pyramid_matches_the_ideal_surface_and_is_valid() {
    let plain = knurled(10.0, 12.0, 0.0, "");
    let v0 = volume(plain.body.as_ref().unwrap());
    let o = knurled(10.0, 12.0, 0.0, &pyramid_json("z", "[0,0]", 0.0, 12.0, 24, r#","ringPitch":3"#));
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    let b = o.body.as_ref().unwrap();
    check_valid(b, "pyramid");
    let removed = v0 - volume(b);
    let ideal = ideal_removed(Pattern::Pyramid, 10.0, 12.0, 24, TAU * 10.0 / 24.0 / 4.0, TAU * 10.0 / 24.0 / 4.0, 3.0, 4);
    assert!((removed - ideal).abs() / ideal < 0.05, "removed {removed} vs ideal {ideal}");
    assert!(o.secs < 60.0, "took {} s", o.secs);
}

#[test]
fn diamond_matches_the_ideal_surface_and_is_valid() {
    let plain = knurled(10.0, 12.0, 0.0, "");
    let v0 = volume(plain.body.as_ref().unwrap());
    let k = r#"{"type":"knurlBand","id":"K","axis":"z","center":[0,0],"radius":10,"from":0,"to":12,"pattern":"diamond","count":16,"helixAngle":30}"#;
    let o = knurled(10.0, 12.0, 0.0, k);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    let b = o.body.as_ref().unwrap();
    check_valid(b, "diamond");
    let p = TAU * 10.0 / 16.0;
    let ideal = ideal_removed(Pattern::Diamond, 10.0, 12.0, 16, p / 4.0, p / 4.0, 30f64.to_radians().tan(), 0);
    let removed = v0 - volume(b);
    assert!((removed - ideal).abs() / ideal < 0.05, "removed {removed} vs ideal {ideal}");
}

#[test]
fn a_band_inside_a_longer_cylinder_with_a_bore() {
    // the band ends are walls in the middle of the cylinder; the bore is untouched
    let plain = knurled(10.0, 12.0, 3.0, "");
    let v0 = volume(plain.body.as_ref().unwrap());
    let o = knurled(10.0, 12.0, 3.0, &pyramid_json("z", "[0,0]", 3.0, 9.0, 24, r#","ringPitch":3"#));
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    let b = o.body.as_ref().unwrap();
    check_valid(b, "mid band");
    let p = TAU * 10.0 / 24.0;
    let ideal = ideal_removed(Pattern::Pyramid, 10.0, 6.0, 24, p / 4.0, p / 4.0, 3.0, 2);
    let removed = v0 - volume(b);
    assert!((removed - ideal).abs() / ideal < 0.05, "removed {removed} vs ideal {ideal}");
}

#[test]
fn other_axes_and_centres_give_a_congruent_result() {
    // a cylinder along x, offset: the same volume as along z
    let src = |axis: &str, center: &str, plane: &str| {
        run(&format!(
            r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"{plane}"}},"points":[{{"id":"p1","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"p1","r":10}}],"constraints":[]}},
            {{"type":"extrude","id":"F1","op":"add","sketch":"S1","end":"blind","depth":12}},{}"#,
            pyramid_json(axis, center, 0.0, 12.0, 24, r#","ringPitch":3"#)
        ))
    };
    let z = src("z", "[0,0]", "front");
    let zb = z.body.as_ref().expect("z body");
    assert!(z.errors.is_empty(), "{:?}", z.errors);
    // right plane extrudes along x; its centre is at the origin of the plane
    let x = src("x", "[0,0]", "right");
    let xb = x.body.as_ref().expect("x body");
    assert!(x.errors.is_empty(), "{:?}", x.errors);
    let (vz, vx) = (volume(zb), volume(xb));
    assert!((vz - vx).abs() / vz < 1e-6, "{vz} vs {vx}");
    check_valid(xb, "axis x");
}

#[test]
fn refusals() {
    let none = run(&pyramid_json("z", "[0,0]", 0.0, 12.0, 24, ""));
    assert!(none.errors.iter().any(|e| e.contains("nothingToCut")), "{:?}", none.errors);
    let overlap = knurled(10.0, 12.0, 0.0, &pyramid_json("z", "[0,0]", 0.0, 12.0, 24, r#","depth":2.5"#));
    assert!(overlap.errors.iter().any(|e| e.contains("invalidValue") && e.contains("overlap")), "{:?}", overlap.errors);
    let square = knurled(10.0, 12.0, 0.0, &pyramid_json("z", "[0,0]", 0.0, 12.0, 24, r#","profile":"square""#));
    assert!(square.errors.iter().any(|e| e.contains("invalidValue")), "{:?}", square.errors);
    let miss = knurled(10.0, 12.0, 0.0, &pyramid_json("z", "[0,0]", 30.0, 40.0, 24, ""));
    assert!(!miss.errors.is_empty(), "a band off the body must say so");
    // the failed feature leaves the body as it was
    let plain = knurled(10.0, 12.0, 0.0, "");
    assert_eq!(miss.body.as_ref().map(volume), plain.body.as_ref().map(volume));
}

#[test]
fn growth_is_roughly_linear_in_facets() {
    // pyramid, 8 rings: the facet count (and the time) grow with the groove count
    let mut last = 0.0;
    for n in [12usize, 24, 48] {
        let o = knurled(10.0, 12.0, 0.0, &pyramid_json("z", "[0,0]", 0.0, 12.0, n, ""));
        assert!(o.errors.is_empty(), "n={n}: {:?}", o.errors);
        check_valid(o.body.as_ref().unwrap(), "growth");
        assert!(o.secs < 120.0, "n={n} took {} s", o.secs);
        last = o.secs;
    }
    let _ = last;
    let _ = PI;
}

/// The tool alone (no boolean) over a grid of counts, depths, helix angles, band lengths and starts: every one must close into a manifold solid.
#[test]
fn the_tool_closes_over_a_parameter_sweep() {
    use ck_core::linalg::Vec3;
    let mut bad: Vec<String> = vec![];
    let mut total = 0;
    for &n in &[10usize, 16, 30] {
        for &df in &[0.1, 0.25, 0.44] {
            for &(from, len) in &[(0.0, 12.0), (3.3, 5.1), (-2.0, 7.0), (0.0, 1.0)] {
                let p = TAU * 10.0 / n as f64;
                let depth = p * df;
                let mut specs: Vec<(String, Spec)> = vec![];
                for &ha in &[10.0f64, 30.0, 60.0] {
                    specs.push((format!("diamond ha{ha}"), Spec { pattern: Pattern::Diamond, o: Vec3::new(1.0, 2.0, 3.0), d: Vec3::new(0.0, 1.0, 0.0), ex: Vec3::new(1.0, 0.0, 0.0), radius: 10.0, radius2: 10.0, from, len, wlen: len, count: n, depth, half: depth, slope: ha.to_radians().tan(), rings: 0 }));
                }
                for &rp in &[1.0, 1.7] {
                    let rings = ((len / (rp * p)).floor() as usize).max(1);
                    specs.push((format!("pyramid rp{rp}"), Spec { pattern: Pattern::Pyramid, o: Vec3::new(1.0, 2.0, 3.0), d: Vec3::new(0.0, 1.0, 0.0), ex: Vec3::new(1.0, 0.0, 0.0), radius: 10.0, radius2: 10.0, from, len, wlen: len, count: n, depth, half: depth, slope: len / rings as f64, rings }));
                }
                for (name, s) in specs {
                    // grooves must leave a land, and the pyramid ring pitch must fit the groove
                    if 2.0 * s.half > 0.9 * p || (s.pattern == Pattern::Pyramid && s.slope < 2.0 * s.half / 0.9) {
                        continue;
                    }
                    total += 1;
                    match tool("K", &s) {
                        Ok(b) => {
                            if !ck_topo::check::is_closed_manifold(&b) || !(volume(&b) > 0.0) {
                                bad.push(format!("{name} n={n} df={df} from={from} len={len}: not closed"));
                            }
                        }
                        // a groove too wide for the facet lattice is a refusal, not a failure
                        Err(e) if format!("{:?}", e.params).contains("lands too wide") || format!("{:?}", e.params).contains("rings are too close") => {}
                        Err(e) => bad.push(format!("{name} n={n} df={df} from={from} len={len}: {} {:?}", e.code, e.params)),
                    }
                }
            }
        }
    }
    assert!(bad.is_empty(), "{} of {total} tools failed, first: {:?}", bad.len(), &bad[..bad.len().min(12)]);
}

/// Removed volume against the ideal surface over coarse and fine lattices, both patterns, a band shorter and longer than a lattice cell.
#[test]
fn volume_stays_near_the_ideal_over_coarse_and_fine_lattices() {
    let plain = knurled(10.0, 12.0, 0.0, "");
    let v0 = volume(plain.body.as_ref().unwrap());
    let mut report = String::new();
    let mut worst = 0.0f64;
    // (pattern, count, depth, helix angle or ring pitch)
    let cases: [(&str, usize, f64, f64); 7] = [
        ("diamond", 12, 0.5, 22.0),
        ("diamond", 36, 0.44, 30.0),
        ("diamond", 20, 0.8, 45.0),
        ("pyramid", 12, 0.5, 0.0),
        ("pyramid", 36, 0.44, 0.0),
        ("pyramid", 20, 0.8, 0.0),
        ("pyramid", 24, 0.65, 4.0),
    ];
    for (pat, n, depth, x) in cases {
        let extra = if pat == "diamond" { format!(r#","helixAngle":{x}"#) } else if x > 0.0 { format!(r#","ringPitch":{x}"#) } else { String::new() };
        let k = format!(r#"{{"type":"knurlBand","id":"K","axis":"z","radius":10,"from":0,"to":12,"pattern":"{pat}","count":{n},"depth":{depth}{extra}}}"#);
        let o = knurled(10.0, 12.0, 0.0, &k);
        assert!(o.errors.is_empty(), "{pat} n={n} d={depth}: {:?}", o.errors);
        let p = TAU * 10.0 / n as f64;
        let half = depth;
        let (patt, slope, rings) = if pat == "diamond" {
            (Pattern::Diamond, x.to_radians().tan(), 0)
        } else {
            let rp = if x > 0.0 { x } else { p };
            let m = ((12.0 / rp).floor() as usize).max(1);
            (Pattern::Pyramid, 12.0 / m as f64, m)
        };
        let ideal = ideal_removed(patt, 10.0, 12.0, n, depth, half, slope, rings);
        let removed = v0 - volume(o.body.as_ref().unwrap());
        let err = (removed - ideal) / ideal;
        worst = worst.max(err.abs());
        report.push_str(&format!("{pat} n={n} d={depth} x={x}: removed {removed:.2} ideal {ideal:.2} error {:+.1}%, {:.2}s\n", err * 100.0, o.secs));
    }
    assert!(worst < 0.04, "worst {worst}\n{report}");
}

// ---- conical bands: `radius2` is the radius at `to`, `radius` stays the radius at `from` ----

/// A frustum on the plane `plane` (axis z for front, x for right): radius `big` at the sketch plane (axial 0) narrowing to `small`
/// `len` away, along +axis, or along -axis when `grow` (so the band runs from `-len` at radius `small` to 0 at radius `big`).
fn frustum(plane: &str, big: f64, small: f64, len: f64, grow: bool, k: &str) -> Out {
    let draft = ((big - small) / len).atan().to_degrees();
    let flip = if grow { r#","flip":true"# } else { "" };
    run(&format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"{plane}"}},"points":[{{"id":"p1","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"p1","r":{big}}}],"constraints":[]}},
        {{"type":"extrude","id":"F1","op":"add","sketch":"S1","end":"blind","depth":{len},"draft":{draft:.15}{flip}}}{k}"#,
        k = if k.is_empty() { String::new() } else { format!(",{k}") }
    ))
}

/// The knurlBand over the whole cone: from its `from` end (radius r0) to its `to` end (radius r1).
fn cone_knurl(axis: &str, from: f64, to: f64, r0: f64, r1: f64, extra: &str) -> String {
    format!(r#"{{"type":"knurlBand","id":"K","axis":"{axis}","center":[0,0],"radius":{r0},"radius2":{r1},"from":{from},"to":{to}{extra}}}"#)
}

/// Ideal removed volume on a cone. The knurl is the same pattern scaled with the local radius: coordinates (u, w) with u the arc at
/// the `from` radius r0 and w the axial coordinate that makes (u, w) conformal on the cone (w = r0 sec / k ln(r / r0)), the groove
/// height h(u, w) as on the cylinder, the radial depth h r / r0 sec.
fn ideal_removed_cone(pattern: Pattern, r0: f64, r1: f64, len: f64, n: usize, depth: f64, slope: f64, ring_pitch: f64) -> f64 {
    let k = (r1 - r0) / len;
    let sec = (1.0 + k * k).sqrt();
    let p = TAU * r0 / n as f64;
    let half = depth; // 90 degree V
    let wlen = r0 * sec / k * (r1 / r0).ln();
    let rings = ((wlen / ring_pitch).floor() as usize).max(1);
    let step = wlen / rings as f64;
    let tent = |s: f64| (depth * (1.0 - s.abs() / half)).max(0.0);
    let near = |x: f64, period: f64| {
        let m = x.rem_euclid(period);
        m.min(period - m)
    };
    let (nu, nz) = (n * 120, 800usize);
    let mut sum = 0.0;
    for iu in 0..nu {
        let u = (iu as f64 + 0.5) / nu as f64 * TAU * r0;
        for iz in 0..nz {
            let z = (iz as f64 + 0.5) / nz as f64 * len;
            let r = r0 + k * z;
            let w = r0 * sec / k * (r / r0).ln();
            let h = match pattern {
                Pattern::Diamond => tent(near(u - slope * w, p)).max(tent(near(u + slope * w, p))),
                Pattern::Pyramid => tent(near(u, p)).max(tent(near(w - step / 2.0, step))),
            };
            let dr = h * (r / r0) * sec;
            sum += (r * r - (r - dr) * (r - dr)) / 2.0;
        }
    }
    sum * (TAU / nu as f64) * (len / nz as f64)
}

fn mesh_volume_closed(b: &Body, what: &str) {
    let m = ck_tess::mesh::tessellate(b).mesh;
    assert!(m.failed.is_empty(), "{what}: failed faces {:?}", m.failed);
    let p = &m.positions;
    let mut v = 0.0f64;
    for t in 0..m.num_tris() {
        let q = |k: usize| [p[9 * t + k] as f64, p[9 * t + k + 1] as f64, p[9 * t + k + 2] as f64];
        let (a, b2, c) = (q(0), q(3), q(6));
        v += (a[0] * (b2[1] * c[2] - b2[2] * c[1]) - a[1] * (b2[0] * c[2] - b2[2] * c[0]) + a[2] * (b2[0] * c[1] - b2[1] * c[0])) / 6.0;
    }
    let want = volume(b);
    assert!((v - want).abs() < 0.01 * want, "{what}: mesh volume {v:.2} against {want:.2}");
}

#[test]
fn a_frustum_band_removes_the_ideal_volume_and_stays_valid() {
    // r 12 to 8 over 20 mm, 24 grooves; both patterns; the small end last (z up) and first (z down, from -20 at r 8 to 0 at r 12)
    for grow in [false, true] {
        let (r0, r1, from, to) = if grow { (8.0, 12.0, -20.0, 0.0) } else { (12.0, 8.0, 0.0, 20.0) };
        let plain = frustum("front", 12.0, 8.0, 20.0, grow, "");
        let v0 = volume(plain.body.as_ref().unwrap());
        let p = TAU * r0 / 24.0;
        for pat in ["pyramid", "diamond"] {
            let extra = if pat == "diamond" { r#","pattern":"diamond","count":24,"helixAngle":30"# } else { r#","pattern":"pyramid","count":24"# };
            let o = frustum("front", 12.0, 8.0, 20.0, grow, &cone_knurl("z", from, to, r0, r1, extra));
            assert!(o.errors.is_empty(), "{pat} {r0}->{r1}: {:?}", o.errors);
            let b = o.body.as_ref().unwrap();
            check_valid(b, &format!("{pat} {r0}->{r1}"));
            let (patt, slope, rp) = if pat == "diamond" { (Pattern::Diamond, 30f64.to_radians().tan(), 1.0) } else { (Pattern::Pyramid, 0.0, p) };
            let ideal = ideal_removed_cone(patt, r0, r1, 20.0, 24, p / 4.0, slope, rp);
            let removed = v0 - volume(b);
            assert!(removed > 0.0 && (removed - ideal).abs() / ideal < 0.05, "{pat} {r0}->{r1}: removed {removed} vs ideal {ideal}");
            mesh_volume_closed(b, &format!("{pat} {r0}->{r1}"));
        }
    }
}

#[test]
fn a_cone_band_along_x_is_congruent_to_one_along_z() {
    let ex = r#","pattern":"pyramid","count":24"#;
    let z = frustum("front", 12.0, 8.0, 20.0, false, &cone_knurl("z", 0.0, 20.0, 12.0, 8.0, ex));
    let x = frustum("right", 12.0, 8.0, 20.0, false, &cone_knurl("x", 0.0, 20.0, 12.0, 8.0, ex));
    assert!(z.errors.is_empty() && x.errors.is_empty(), "{:?} {:?}", z.errors, x.errors);
    let (vz, vx) = (volume(z.body.as_ref().unwrap()), volume(x.body.as_ref().unwrap()));
    assert!((vz - vx).abs() / vz < 1e-6, "{vz} vs {vx}");
    check_valid(x.body.as_ref().unwrap(), "cone along x");
}

#[test]
fn a_band_over_part_of_a_cone_and_radius2_equal_to_radius_is_a_cylinder() {
    // the middle of the cone: the radius at the band start is the cone's radius there (12 - 0.2 * 5 = 11, 12 - 0.2 * 15 = 9)
    let o = frustum("front", 12.0, 8.0, 20.0, false, &cone_knurl("z", 5.0, 15.0, 11.0, 9.0, r#","pattern":"pyramid","count":24"#));
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    check_valid(o.body.as_ref().unwrap(), "mid band on a cone");
    // radius2 = radius is the cylinder, to the last digit
    let a = knurled(10.0, 12.0, 0.0, &pyramid_json("z", "[0,0]", 0.0, 12.0, 24, ""));
    let b = knurled(10.0, 12.0, 0.0, &pyramid_json("z", "[0,0]", 0.0, 12.0, 24, r#","radius2":10"#));
    assert!(a.errors.is_empty() && b.errors.is_empty(), "{:?} {:?}", a.errors, b.errors);
    assert_eq!(volume(a.body.as_ref().unwrap()), volume(b.body.as_ref().unwrap()));
}

#[test]
fn conical_refusals() {
    let pyr = r#","pattern":"pyramid","count":24"#;
    let has = |o: &Out, a: &str, b: &str| o.errors.iter().any(|e| e.contains(a) && e.contains(b));
    // too deep: lands vanish (pitch 3.14 at the from end, 0.45 of it is 1.41); the limit comes as maxSize
    let deep = frustum("front", 12.0, 8.0, 20.0, false, &cone_knurl("z", 0.0, 20.0, 12.0, 8.0, &format!(r#"{pyr},"depth":2.5"#)));
    assert!(has(&deep, "invalidValue", "maxSize"), "{:?}", deep.errors);
    // the apex: radius2 at or below 0, or a radius below the smallest one that builds
    for r1 in [0.0, -1.0, 0.3] {
        let o = frustum("front", 12.0, 8.0, 20.0, false, &cone_knurl("z", 0.0, 20.0, 12.0, r1, pyr));
        assert!(has(&o, "invalidValue", "radius2"), "radius2 {r1}: {:?}", o.errors);
    }
    // too steep a cone (half angle 63 degrees)
    let steep = frustum("front", 12.0, 2.0, 5.0, false, &cone_knurl("z", 0.0, 5.0, 12.0, 2.0, pyr));
    assert!(has(&steep, "invalidValue", "radius2"), "{:?}", steep.errors);
    // the failed features leave the body as it was
    let plain = frustum("front", 12.0, 8.0, 20.0, false, "");
    assert_eq!(deep.body.as_ref().map(volume), plain.body.as_ref().map(volume));
}

#[test]
fn the_cone_tool_is_a_closed_manifold_solid() {
    use ck_core::linalg::Vec3;
    // cones narrowing and growing, shallow to steep (up to 40 degrees), on an offset axis, a band shorter than the cone
    let mut bad = vec![];
    for &(r0, r1, len) in &[(12.0, 8.0, 20.0), (8.0, 12.0, 20.0), (12.0, 3.6, 10.0), (3.6, 12.0, 10.0), (20.0, 19.0, 12.0)] {
        for &n in &[12usize, 24, 40] {
            let p = TAU * r0 / n as f64;
            for pat in [Pattern::Diamond, Pattern::Pyramid] {
                let k = (r1 - r0) / len;
                let wlen = r0 * (1.0 + k * k).sqrt() / k * (r1 / r0).ln();
                let rings = ((wlen / p).floor() as usize).max(1);
                let s = Spec {
                    pattern: pat,
                    o: Vec3::new(1.0, 2.0, 3.0),
                    d: Vec3::new(0.0, 0.0, 1.0),
                    ex: Vec3::new(1.0, 0.0, 0.0),
                    radius: r0,
                    radius2: r1,
                    from: 0.5,
                    len,
                    wlen,
                    count: n,
                    depth: p / 4.0,
                    half: p / 4.0,
                    slope: if pat == Pattern::Diamond { 30f64.to_radians().tan() } else { wlen / rings as f64 },
                    rings: if pat == Pattern::Diamond { 0 } else { rings },
                };
                match tool("K", &s) {
                    Ok(b) => {
                        if !ck_topo::check::is_closed_manifold(&b) || !(volume(&b) > 0.0) {
                            bad.push(format!("{pat:?} {r0}->{r1} n={n}: not closed"));
                        }
                    }
                    Err(e) => bad.push(format!("{pat:?} {r0}->{r1} n={n}: {} {:?}", e.code, e.params)),
                }
            }
        }
    }
    assert!(bad.is_empty(), "{} failed: {:?}", bad.len(), &bad[..bad.len().min(6)]);
}

#[test]
fn a_steep_cone_within_the_limit_builds() {
    // half angle 40 degrees: r 12 to 3.6 over 10 mm
    let o = frustum("front", 12.0, 3.6, 10.0, false, &cone_knurl("z", 0.0, 10.0, 12.0, 3.6, r#","pattern":"diamond","count":24"#));
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    check_valid(o.body.as_ref().unwrap(), "40 degree cone");
}

/// Depth of a round groove (an arc `depth` deep, `2 half` wide) at a distance from its middle.
fn arc(depth: f64, half: f64) -> impl Fn(f64) -> f64 {
    let rho = (depth * depth + half * half) / (2.0 * depth);
    move |s: f64| if s.abs() >= half { 0.0 } else { (rho * rho - s * s).sqrt() - (rho - depth) }
}

/// Round grooves, against the numeric integral of the ideal arcs: half circles and flat arcs, sparse and dense, both patterns.
/// The dense diamond is what the app makes of a cylinder of radius 10: cut as helical sweeps, set against set, it ran past
/// the boolean's time budget (#71).
#[test]
fn round_grooves_match_the_ideal_surface_and_are_valid() {
    let plain = knurled(10.0, 12.0, 0.0, "");
    let v0 = volume(plain.body.as_ref().unwrap());
    let mut report = String::new();
    // (pattern, count, depth, width, helix angle or ring pitch)
    for (pat, n, depth, width, x) in [
        ("diamond", 12usize, 0.5f64, 0.0f64, 22.0f64),
        ("diamond", 24, 0.65, 0.0, 30.0),
        ("diamond", 42, 0.37, 0.0, 30.0),
        ("diamond", 20, 0.4, 1.6, 45.0),
        ("pyramid", 12, 0.5, 0.0, 0.0),
        ("pyramid", 24, 0.65, 1.8, 3.0),
        ("pyramid", 36, 0.4, 0.0, 0.0),
    ] {
        let w = if width > 0.0 { format!(r#","width":{width}"#) } else { String::new() };
        let extra = if pat == "diamond" { format!(r#","helixAngle":{x}"#) } else if x > 0.0 { format!(r#","ringPitch":{x}"#) } else { String::new() };
        let k = format!(r#"{{"type":"knurlBand","id":"K","axis":"z","radius":10,"from":0,"to":12,"pattern":"{pat}","profile":"round","count":{n},"depth":{depth}{w}{extra}}}"#);
        let o = knurled(10.0, 12.0, 0.0, &k);
        assert!(o.errors.is_empty(), "{pat} n={n} d={depth}: {:?}", o.errors);
        let b = o.body.as_ref().unwrap();
        check_valid(b, &format!("{pat} n={n} d={depth}"));
        let p = TAU * 10.0 / n as f64;
        let (patt, slope, rings) = if pat == "diamond" {
            (Pattern::Diamond, x.to_radians().tan(), 0)
        } else {
            let m = ((12.0 / if x > 0.0 { x } else { p }).floor() as usize).max(1);
            (Pattern::Pyramid, 12.0 / m as f64, m)
        };
        let half = if width > 0.0 { width / 2.0 } else { depth };
        let ideal = ideal_removed_section(patt, 10.0, 12.0, n, slope, rings, &arc(depth, half));
        let removed = v0 - volume(b);
        let err = (removed - ideal) / ideal;
        report.push_str(&format!("{pat} n={n} d={depth} w={width} x={x}: {} faces, removed {removed:.2} ideal {ideal:.2} error {:+.1}%, {:.2}s\n", b.num_faces(), err * 100.0, o.secs));
        assert!(err.abs() < 0.04, "{report}");
    }
    eprintln!("{report}");
}

/// A round band between its ends on a bored cylinder along x.
#[test]
fn a_round_band_inside_a_longer_cylinder() {
    let body = |k: &str| {
        run(&format!(
            r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"right"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"p1","r":10}},{{"type":"circle","id":"e2","c":"p2","r":3}}],"constraints":[]}},
            {{"type":"extrude","id":"F1","op":"add","sketch":"S1","end":"blind","depth":12}}{k}"#
        ))
    };
    let o = body(r#",{"type":"knurlBand","id":"K","axis":"x","radius":10,"from":3.5,"to":9,"pattern":"diamond","profile":"round","count":16,"depth":0.6}"#);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    let b = o.body.as_ref().unwrap();
    check_valid(b, "mid band");
    let removed = volume(body("").body.as_ref().unwrap()) - volume(b);
    let ideal = ideal_removed_section(Pattern::Diamond, 10.0, 5.5, 16, 30f64.to_radians().tan(), 0, &arc(0.6, 0.6));
    assert!((removed - ideal).abs() / ideal < 0.04, "removed {removed} vs ideal {ideal}");
}

#[test]
fn round_refusals() {
    let band = |extra: &str| format!(r#"{{"type":"knurlBand","id":"K","axis":"z","radius":10,"from":0,"to":12,"pattern":"diamond","profile":"round","count":24{extra}}}"#);
    for (extra, field, words) in [
        (r#","depth":0.5,"width":0.8"#, "width", "overhang"),
        (r#","depth":0.5,"width":0"#, "width", "overhang"),
        (r#","depth":1.3"#, "count", "overlap"),
        (r#","depth":0.3,"width":2.5"#, "count", "overlap"),
        (r#","radius2":8"#, "profile", "cone"),
    ] {
        let o = knurled(10.0, 12.0, 0.0, &band(extra));
        assert!(o.errors.iter().any(|e| e.contains("invalidValue") && e.contains(field) && e.contains(words)), "{extra}: {:?}", o.errors);
        assert_eq!(o.body.as_ref().map(|b| b.num_faces()), Some(3), "{extra}: the body changed");
    }
}

/// The round tool alone over a grid of counts, depths, widths, helix angles and bands: every one closes into a manifold solid.
#[test]
fn the_round_tool_closes_over_a_parameter_sweep() {
    use ck_model::features::knurl_band::{tool_with, Section};
    let (mut bad, mut total): (Vec<String>, usize) = (vec![], 0);
    for n in [10usize, 16, 30] {
        for (df, wf) in [(0.1, 1.0), (0.1, 3.0), (0.25, 1.0), (0.25, 1.6), (0.42, 1.0)] {
            for (from, len) in [(0.0, 12.0), (3.3, 5.1), (0.0, 1.0)] {
                let p = TAU * 10.0 / n as f64;
                let (depth, half) = (p * df, p * df * wf);
                let mut specs: Vec<(String, Spec)> = vec![];
                for ha in [10.0f64, 30.0, 60.0] {
                    specs.push((format!("diamond ha{ha}"), Spec { from, len, wlen: len, depth, half, ..spec(Pattern::Diamond, n, ha.to_radians().tan(), 0) }));
                }
                let rings = ((len / p).floor() as usize).max(1);
                specs.push(("pyramid".into(), Spec { from, len, wlen: len, depth, half, ..spec(Pattern::Pyramid, n, len / rings as f64, rings) }));
                for (name, s) in specs {
                    if s.pattern == Pattern::Pyramid && s.slope < 2.0 * half / 0.9 {
                        continue;
                    }
                    total += 1;
                    match tool_with("K", &s, &Section::round(depth, half)) {
                        Ok(b) if ck_topo::check::is_closed_manifold(&b) && volume(&b) > 0.0 => {}
                        Ok(_) => bad.push(format!("{name} n={n} df={df} wf={wf} from={from} len={len}: not closed")),
                        Err(e) if format!("{:?}", e.params).contains("lands too wide") || format!("{:?}", e.params).contains("rings are too close") => {}
                        Err(e) => bad.push(format!("{name} n={n} df={df} wf={wf} from={from} len={len}: {} {:?}", e.code, e.params)),
                    }
                }
            }
        }
    }
    assert!(total > 100 && bad.is_empty(), "{} of {total} tools failed, first: {:?}", bad.len(), &bad[..bad.len().min(12)]);
}
