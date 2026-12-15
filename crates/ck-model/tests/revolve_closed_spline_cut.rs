//! A revolve of a closed sketch spline (a ring with a lipped cross-section) cut by spheres on its rim and top.
//!
//! The sketch builds a closed spline as a two-lap curve (`bs(t) == bs(t + L)`). The revolve's faces keep that profile,
//! and the boolean only cut extruded profiles down to one lap: on a revolved one every intersection curve could be
//! trimmed as outside both faces, so a cut came back as `cutNoEffect` (a silent wrong no-op) or as an open arrangement
//! (`booleanFailed`), and an intersect of the same operands came back as an empty body. Revolved two-lap profiles are now
//! cut to one lap as well, and before a boolean answers "nothing removed" / "nothing left" an independent overlap check
//! (points on one operand's faces deep inside the other) must agree; when it finds overlap the boolean refuses.
//!
//! The checks: the cut result is valid, the removed volume equals the volume of an independent intersect of the same
//! operands, and cut + intersect add up to the ring (mass conservation). Besides these, the ring's volume and each
//! removed volume are checked against integrals that use only the profile curve's points (Pappus for the ring, a
//! scanline integral over the profile region for a ball's share of it), no kernel mass, boolean or containment code.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;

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

/// The ring: a closed 9-point spline in the XZ plane turned about Z.
const RING: &str = r#"{"type":"plane","id":"P1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1],"visible":false},
{"type":"sketch","id":"S1","plane":{"kind":"feature","id":"P1"},"points":[
{"id":"p1","x":52,"y":7},{"id":"p2","x":49,"y":11},{"id":"p3","x":42,"y":14},{"id":"p4","x":36,"y":14},{"id":"p5","x":28,"y":13},
{"id":"p6","x":24,"y":10},{"id":"p7","x":25,"y":6},{"id":"p8","x":38,"y":5},{"id":"p9","x":50,"y":6},
{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],
"entities":[{"type":"spline","id":"e1","pts":["p1","p2","p3","p4","p5","p6","p7","p8","p9"],"closed":true},
{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},
{"type":"revolve","id":"R1","op":"add","sketch":"S1","axis":"ax","angle":360}"#;

/// Regenerate `features` (a JSON list body without brackets): the body and the error descriptions.
fn regen(features: &str) -> (Option<Body>, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| format!("{} {}", e.error.code, e.error.describe())).collect();
    (ex.0.body.clone(), errs)
}

fn sphere(c: [f64; 3], r: f64, op: &str) -> String {
    format!(r#"{{"type":"sphere","id":"T1","op":"{op}","center":[{},{},{}],"radius":{r}}}"#, c[0], c[1], c[2])
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn ring() -> Body {
    let (b, e) = regen(RING);
    assert!(e.is_empty(), "{e:?}");
    b.unwrap()
}

fn ball(c: [f64; 3], r: f64) -> Body {
    let (b, e) = regen(&sphere(c, r, "add"));
    assert!(e.is_empty(), "{e:?}");
    b.unwrap()
}

/// The ring's cross-section as a closed polygon of (distance from the Z axis, z): 20000 points of one lap of the
/// revolution face's profile curve (the sketch's two-lap spline).
fn profile_poly(b: &Body) -> Vec<(f64, f64)> {
    use ck_geom::curve::Curve;
    use ck_geom::surface::Surface;
    for f in b.face_ids() {
        if let Surface::Revolution { profile, axis_o, axis } = &b.face(f).surface {
            let Curve::BSpline(bs) = &**profile else { continue };
            assert!(axis_o.len() < 1e-12 && (axis.normalize().z - 1.0).abs() < 1e-12, "the ring turns about Z");
            let (a, c) = bs.domain();
            let lap = 0.5 * (c - a);
            assert!(bs.eval(a).dist(bs.eval(a + lap)) < 1e-9, "a two-lap profile");
            let n = 20000;
            return (0..n)
                .map(|k| {
                    let p = bs.eval(a + lap * k as f64 / n as f64);
                    (p.x.hypot(p.y), p.z)
                })
                .collect();
        }
    }
    panic!("no revolution face")
}

/// Volume of the full turn of a closed (rho, z) polygon: Pappus by frustums, one per polygon edge.
fn pappus(poly: &[(f64, f64)]) -> f64 {
    let n = poly.len();
    let s: f64 = (0..n)
        .map(|i| {
            let ((r0, z0), (r1, z1)) = (poly[i], poly[(i + 1) % n]);
            (r0 * r0 + r0 * r1 + r1 * r1) / 3.0 * (z1 - z0)
        })
        .sum();
    (std::f64::consts::PI * s).abs()
}

/// Volume of the ring (the full turn of `poly`) inside the ball of radius `r` centred at distance `rc` from the axis,
/// height `zc`: the integral over the profile region of rho * theta(rho, z), where theta is the angle of the circle of
/// radius rho at height z that lies in the ball (closed form), by z slices and Simpson in rho.
fn ball_in_ring(poly: &[(f64, f64)], rc: f64, zc: f64, r: f64) -> f64 {
    let (zmin, zmax) = poly.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &(_, z)| (a.min(z), b.max(z)));
    let (z0, z1) = ((zc - r).max(zmin), (zc + r).min(zmax));
    if z1 <= z0 {
        return 0.0;
    }
    let nz = 3000;
    let dz = (z1 - z0) / nz as f64;
    let n = poly.len();
    let mut v = 0.0;
    for iz in 0..nz {
        let z = z0 + (iz as f64 + 0.5) * dz;
        let s2 = r * r - (z - zc) * (z - zc);
        if s2 <= 0.0 {
            continue;
        }
        let s = s2.sqrt();
        let theta = |rho: f64| {
            if rho <= 0.0 {
                return 0.0;
            }
            2.0 * ((rho * rho + rc * rc - s2) / (2.0 * rho * rc)).clamp(-1.0, 1.0).acos()
        };
        // where the slice crosses the profile: pairs of rho bound the region
        let mut xs = vec![];
        for i in 0..n {
            let ((r0, za), (r1, zb)) = (poly[i], poly[(i + 1) % n]);
            if (za <= z) != (zb <= z) {
                xs.push(r0 + (z - za) / (zb - za) * (r1 - r0));
            }
        }
        xs.sort_by(|a, b| a.total_cmp(b));
        for w in xs.chunks(2).filter(|w| w.len() == 2) {
            let (lo, hi) = (w[0].max(rc - s), w[1].min(rc + s));
            if hi <= lo {
                continue;
            }
            let m = 400;
            let h = (hi - lo) / m as f64;
            let g = |x: f64| x * theta(x);
            let mut acc = g(lo) + g(hi);
            for k in 1..m {
                acc += g(lo + k as f64 * h) * if k % 2 == 1 { 4.0 } else { 2.0 };
            }
            v += acc * h / 3.0 * dz;
        }
    }
    v
}

/// The ring's volume against Pappus on its own profile curve (independent of the kernel's mass code): 51354.287 mm3.
#[test]
fn ring_volume_by_pappus() {
    let a = ring();
    let p = pappus(&profile_poly(&a));
    let va = vol(&a);
    eprintln!("ring volume {va:.6}, Pappus {p:.6}");
    assert!((va - p).abs() < 1e-7 * p, "ring volume {va}, Pappus {p}");
    assert!((p - 51354.287).abs() < 1e-2, "Pappus {p}");
}

/// The sphere cuts on the rim (outer lip, several radii) and on the top of the ring: each is accepted, valid, removes
/// exactly the overlap an independent intersect finds, and cut + overlap is the ring's volume.
#[test]
fn sphere_cuts_on_a_revolved_closed_spline() {
    let a = ring();
    let va = vol(&a);
    let poly = profile_poly(&a);
    assert!(ck_check::validate(&a, 1e-6).is_empty());
    let cases: [([f64; 3], f64); 5] =
        [([54.0, 0.0, 9.0], 9.0), ([54.0, 0.0, 9.0], 10.0), ([-38.9, 38.9, 9.0], 12.0), ([0.0, -54.0, 9.0], 16.0), ([20.0, 30.0, 19.0], 6.0)];
    for (c, r) in cases {
        let (cut, errs) = regen(&format!("{RING},{}", sphere(c, r, "cut")));
        assert!(errs.is_empty(), "sphere {c:?} r={r}: {errs:?}");
        let cut = cut.unwrap();
        let issues = ck_check::validate(&cut, 1e-6);
        assert!(issues.is_empty(), "sphere {c:?} r={r}: {issues:?}");
        let removed = va - vol(&cut);
        let inter = boolean(&a, &ball(c, r), Op::Intersect, 1e-6).unwrap_or_else(|e| panic!("sphere {c:?} r={r}: intersect {e}"));
        assert!(!inter.no_effect && inter.body.num_faces() > 0, "sphere {c:?} r={r}: empty intersect");
        let vi = vol(&inter.body);
        eprintln!("sphere {c:?} r={r}: removed {removed:.6} intersect {vi:.6}");
        assert!(removed > 1.0, "sphere {c:?} r={r}: removed only {removed}");
        // (`removed` is the difference of two ring-sized volumes integrated separately: it agrees with the intersect to
        // about 1e-8 of the ring's volume, a few 1e-4 mm3 here)
        assert!((removed - vi).abs() < 1e-7 * va, "sphere {c:?} r={r}: removed {removed}, intersect {vi}");
        // mass conservation: what is left and what was removed make up the ring
        assert!((vol(&cut) + vi - va).abs() < 1e-7 * va, "sphere {c:?} r={r}: cut {} + intersect {vi} != ring {va}", vol(&cut));
        // the removed volume by an independent route: the ball's share of the ring, integrated over the profile region
        let ind = ball_in_ring(&poly, c[0].hypot(c[1]), c[2], r);
        eprintln!("sphere {c:?} r={r}: independent {ind:.6} (relative {:.2e})", (removed - ind).abs() / ind);
        assert!((removed - ind).abs() < 2e-4 * ind, "sphere {c:?} r={r}: removed {removed}, independent integral {ind}");
    }
}

/// The ring and a sphere on its lip intersect in a body, not in nothing.
#[test]
fn intersect_with_a_sphere_on_the_lip_is_not_empty() {
    let a = ring();
    let s = ball([54.0, 0.0, 9.0], 9.0);
    let out = boolean(&a, &s, Op::Intersect, 1e-6).unwrap();
    assert!(out.body.num_faces() > 0 && vol(&out.body) > 1.0, "intersect volume {}", vol(&out.body));
}

/// The safety net with the single-lap step switched off (the operands as the boolean saw them before): the lost
/// intersection must not come back as "nothing removed" or as an empty intersect; it is refused as `booleanFailed`
/// with `issue: overlapMissed`.
#[test]
fn lost_intersection_is_refused_not_a_no_op() {
    let a = ring();
    let s = ball([54.0, 0.0, 9.0], 9.0);
    let prev = ck_ops::offset::set_revolution_single_lap(false);
    let cut = boolean(&a, &s, Op::Cut, 1e-6);
    let inter = boolean(&a, &s, Op::Intersect, 1e-6);
    ck_ops::offset::set_revolution_single_lap(prev);
    for (what, r) in [("cut", &cut), ("intersect", &inter)] {
        match r {
            Ok(o) => {
                // a real result is fine; a no-op / empty one is not
                assert!(!(what == "cut" && o.no_effect), "{what}: no-op returned");
                assert!(o.body.num_faces() > 0, "{what}: empty body returned");
            }
            Err(e) => assert!(e.starts_with("booleanFailed"), "{what}: {e}"),
        }
    }
    // at least one of the two must have hit the net (the scene is the one that defeated the trim)
    let net = |r: &Result<ck_ops::boolean::apply::BoolOut, String>| matches!(r, Err(e) if e.contains("overlapMissed"));
    assert!(net(&cut) || net(&inter), "cut {:?} / intersect {:?}", cut.as_ref().map(|o| o.no_effect), inter.as_ref().map(|o| o.body.num_faces()));
}

/// The refusal as the feature reports it: `booleanFailed` with `issue`, `at`, `depth` and the message row.
#[test]
fn overlap_missed_feature_error() {
    let e = ck_model::regen::FeatureError::new("booleanFailed;overlapMissed=1.0000|2.0000|3.0000|5.0000e-1");
    assert_eq!(e.code, "booleanFailed");
    let d = e.describe();
    assert!(d.contains("overlapMissed") || e.params.iter().any(|(k, v)| k == "issue" && v.as_str() == Some("overlapMissed")), "{d}");
    assert!(e.params.iter().any(|(k, _)| k == "at"));
    assert!(e.params.iter().any(|(k, _)| k == "hint"));
}

/// Cuts that truly remove nothing still say so (`cutNoEffect`), the overlap check finding no point inside both.
#[test]
fn true_no_op_cuts_stay_cut_no_effect() {
    let blk = r#"{"type":"box","id":"B1","op":"add","center":[0,0,5],"size":[10,10,10]}"#;
    // far away
    let (_, e) = regen(&format!("{blk},{}", sphere([100.0, 0.0, 0.0], 3.0, "cut")));
    assert!(e.len() == 1 && e[0].starts_with("cutNoEffect"), "far: {e:?}");
    // touching the top face at one point from outside
    let (_, e) = regen(&format!("{blk},{}", sphere([0.0, 0.0, 13.0], 3.0, "cut")));
    assert!(e.len() == 1 && e[0].starts_with("cutNoEffect"), "point touch: {e:?}");
    // inside a hollow (a spherical void, then a smaller ball inside it)
    let void = r#"{"type":"sphere","id":"V1","op":"cut","center":[0,0,5],"radius":3}"#;
    let (b, e) = regen(&format!("{blk},{void},{}", sphere([0.0, 0.0, 5.0], 1.5, "cut")));
    assert!(e.len() == 1 && e[0].starts_with("cutNoEffect"), "in hollow: {e:?}");
    assert!((vol(&b.unwrap()) - (1000.0 - 4.0 / 3.0 * std::f64::consts::PI * 27.0)).abs() < 1e-3);
    // a ball in the air of a round-bottomed slot, level with the edges where the slot's flat walls run tangent into its
    // round bottom (those edges' pseudo-normals are near zero, so the nearest-feature side alone would call the ball's
    // points inside the block: the winding number decides)
    let slot = r#"{"type":"box","id":"B1","op":"add","center":[0,0,10],"size":[40,40,20]},
{"type":"plane","id":"P2","mode":"frame","origin":[0,0,0],"xDir":[0,1,0],"yDir":[0,0,1],"visible":false},
{"type":"sketch","id":"S2","plane":{"kind":"feature","id":"P2"},"points":[{"id":"c","x":0,"y":10},{"id":"a","x":-5,"y":10},{"id":"b","x":5,"y":10},{"id":"t1","x":5,"y":25},{"id":"t0","x":-5,"y":25}],
"entities":[{"type":"arc","id":"u0","c":"c","p1":"a","p2":"b"},{"type":"line","id":"u1","p1":"b","p2":"t1"},{"type":"line","id":"u2","p1":"t1","p2":"t0"},{"type":"line","id":"u3","p1":"t0","p2":"a"}],"constraints":[]},
{"type":"extrude","id":"X2","op":"cut","sketch":"S2","end":"mid","depth":50}"#;
    let (b, e) = regen(slot);
    assert!(e.is_empty(), "slot: {e:?}");
    let v_slot = vol(&b.unwrap());
    let want = 32000.0 - 40.0 * (12.5 * std::f64::consts::PI + 100.0);
    assert!((v_slot - want).abs() < 1e-6 * want, "slot volume {v_slot}, want {want}");
    let (_, e) = regen(&format!("{slot},{}", sphere([0.0, 0.0, 10.0], 2.0, "cut")));
    assert!(e.len() == 1 && e[0].starts_with("cutNoEffect"), "in the slot: {e:?}");
    // the ring: a ball in the hole of the ring, clear of it, and a ball above it
    let (_, e) = regen(&format!("{RING},{}", sphere([0.0, 0.0, 9.0], 15.0, "cut")));
    assert!(e.len() == 1 && e[0].starts_with("cutNoEffect"), "ring hole: {e:?}");
    let (_, e) = regen(&format!("{RING},{}", sphere([38.0, 0.0, 30.0], 5.0, "cut")));
    assert!(e.len() == 1 && e[0].starts_with("cutNoEffect"), "above the ring: {e:?}");
}

/// The overlap check itself: no witness for disjoint, point-touching and hollow-nested operands; a witness for two
/// overlapping boxes.
#[test]
fn overlap_witness_direct() {
    let bx = |c: [f64; 3], s: f64| {
        let (b, e) = regen(&format!(r#"{{"type":"box","id":"B1","op":"add","center":[{},{},{}],"size":[{s},{s},{s}]}}"#, c[0], c[1], c[2]));
        assert!(e.is_empty(), "{e:?}");
        b.unwrap()
    };
    let w = ck_ops::boolean::overlap::witness;
    let a = bx([0.0, 0.0, 0.0], 10.0);
    assert!(w(&a, &bx([30.0, 0.0, 0.0], 10.0), 1e-6).is_none());
    // face to face contact and edge contact
    assert!(w(&a, &bx([10.0, 0.0, 0.0], 10.0), 1e-6).is_none());
    assert!(w(&a, &bx([10.0, 10.0, 0.0], 10.0), 1e-6).is_none());
    assert!(w(&a, &ball([0.0, 0.0, 8.0], 3.0), 1e-6).is_none());
    assert!(w(&a, &bx([8.0, 0.0, 0.0], 10.0), 1e-6).is_some());
    assert!(w(&a, &ball([0.0, 0.0, 6.0], 3.0), 1e-6).is_some());
}

/// A refused no-op (`overlapMissed`) is not retried: with `autoFuzzy` and `retryPerturb` the feature makes the single
/// attempt it makes without them (the retries only came back with the same refusal, after 0.25 s to 3 s). Same error,
/// and the same deterministic effort (work and geometry evaluations) as the plain run.
#[test]
fn an_overlap_refusal_is_not_retried() {
    // each run on a fresh thread (its own caches and counters), the single-lap step switched off as above
    let run = |op: &'static str, retries: bool| {
        std::thread::spawn(move || {
            ck_ops::offset::set_revolution_single_lap(false);
            let opts = if retries { r#","autoFuzzy":true,"retryPerturb":true"# } else { r#","retryPerturb":false"# };
            let tool = format!(r#"{{"type":"sphere","id":"T1","op":"{op}","center":[54,0,9],"radius":9{opts}}}"#);
            let (_, errs) = regen(&format!("{RING},{tool}"));
            (errs, ck_core::budget::work() + ck_core::budget::evals())
        })
        .join()
        .unwrap()
    };
    let mut refused = 0;
    for op in ["cut", "intersect"] {
        let (plain, plain_effort) = run(op, false);
        if !plain.iter().any(|e| e.contains("overlapMissed")) {
            continue;
        }
        refused += 1;
        let (retried, retried_effort) = run(op, true);
        assert_eq!(retried, plain, "{op}: the same refusal");
        assert_eq!(retried_effort, plain_effort, "{op}: a single attempt, no retry");
    }
    assert!(refused > 0, "the scene no longer gives an overlap refusal");
}
