//! Variable fillets on the corner edges of a short drafted boss that stands on a plate (NIST FTC 07's `VarFillet3` and
//! `VarFillet1`: the picked edges end at the plate, whose material runs on past the foot of the edge).
//!
//! Reference: the same edges with a constant radius (the constant-radius builder). Without draft (the plate square to
//! the edge) a variable fillet whose radii differ by 1e-8 removes the same volume (2e-3 relative). With draft the plate
//! is oblique to the edge: the variable round runs on past the foot and is cut by the plate's plane, so it ends on the
//! plate at every point (FTC 07: VarFillet1 and VarFillet3 then remove the file's volume to 4e-7 and 1.2e-5), while the
//! constant round stops square to the edge and cuts a sliver of the plate (0.7 to 0.9 % more here). There the
//! near-constant variable fillet removes a little less than the constant one, within 1.2 %. Before the fix the
//! variable tool ran on into the plate by its radius: 4x the volume on the octagon (as on the file's solid).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use ck_geom::Vec3;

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

fn sketch(id: &str, plane: &str, pts: &[(f64, f64)]) -> String {
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p.0, p.1)).collect();
    let lines: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","p1":"p{i}","p2":"p{}","id":"e{}"}}"#, (i + 1) % pts.len(), i + 1)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, points.join(","), lines.join(","))
}

/// A 200 x 200 x 10 plate and, on its top, a boss extruded from `boss` with `draft` (degrees), `depth` tall; `extra`
/// features follow.
fn part(boss: &[(f64, f64)], depth: f64, draft: f64, extra: &[String]) -> String {
    let plate = [(-100.0, -100.0), (100.0, -100.0), (100.0, 100.0), (-100.0, 100.0)];
    let mut f = vec![
        sketch("F1", r#"{"kind":"std","id":"front"}"#, &plate),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#.to_string(),
        sketch("F3", r#"{"kind":"face","id":"F2.C1"}"#, boss),
        format!(r#"{{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":{depth},"draft":{draft}}}"#),
    ];
    f.extend(extra.iter().cloned());
    format!(r#"{{"format":"ck-part","features":[{}]}}"#, f.join(","))
}

fn run(src: &str) -> (Vec<String>, Option<Body>) {
    let p = Part::parse(src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&p, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().chain(&r.warnings).map(|e| format!("{}:{}", e.feature, e.error.describe())).collect();
    (errs, ex.0.body.clone())
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// The edge between two named faces: (foot end, top end), the foot the end on the plate (smaller z).
fn edge_ends(b: &Body, a: &str, c: &str) -> (Vec3, Vec3) {
    let (fa, fc) = (b.find_face(a).unwrap_or_else(|| panic!("{a}")), b.find_face(c).unwrap_or_else(|| panic!("{c}")));
    let e = b.edge_ids().find(|&e| {
        let fs = b.edge_faces(e);
        fs.contains(&fa) && fs.contains(&fc)
    });
    let ed = b.edge(e.expect("edge between the faces"));
    let (p, q) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
    if p.z <= q.z {
        (p, q)
    } else {
        (q, p)
    }
}

fn pick(b: &Body, a: &str, c: &str, near_foot: bool, radii: Option<[f64; 2]>) -> String {
    let (foot, top) = edge_ends(b, a, c);
    let at = if near_foot { foot + (top - foot) * 0.25 } else { foot + (top - foot) * 0.75 };
    let r = radii.map(|r| format!(r#","radii":[{},{}]"#, r[0], r[1])).unwrap_or_default();
    format!(r#"{{"faces":["{a}","{c}"],"at":[{},{},{}]{r}}}"#, at.x, at.y, at.z)
}

fn ok(errs: &[String], b: &Option<Body>, what: &str) -> f64 {
    assert!(errs.is_empty(), "{what}: {errs:?}");
    let b = b.as_ref().expect("body");
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "{what}: {:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>());
    vol(b)
}

/// Removed volume by a constant fillet of radius `r` and by variable ones (near-constant, and the file's radii with
/// the smooth law) of the corner edges between the side faces `pairs` of the boss.
fn compare(boss: &[(f64, f64)], depth: f64, draft: f64, pairs: &[(&str, &str)], r: f64, file_radii: [f64; 2]) {
    // drafted: the constant round over-cuts the plate at the foot (see the module note)
    let (below, above) = if draft == 0.0 { (2e-3, 2e-3) } else { (1.2e-2, 1e-6) };
    let (errs, bare) = run(&part(boss, depth, draft, &[]));
    let bare_v = ok(&errs, &bare, "bare");
    let bare = bare.unwrap();
    let picks = |radii: Option<[f64; 2]>| -> String {
        pairs.iter().map(|(a, c)| pick(&bare, &format!("F4.S.{a}"), &format!("F4.S.{c}"), true, radii)).collect::<Vec<_>>().join(",")
    };
    let cst = format!(r#"{{"type":"fillet","id":"F5","radius":{r},"edges":[{}]}}"#, picks(None));
    let (errs, b) = run(&part(boss, depth, draft, &[cst]));
    let rem_c = bare_v - ok(&errs, &b, "constant");
    for law in ["smooth", "linear"] {
        let near = format!(r#"{{"type":"fillet","id":"F5","filletType":"variable","radii":[{r},{}],"radiusLaw":"{law}","edges":[{}]}}"#, r + 1e-8, picks(None));
        let (errs, b) = run(&part(boss, depth, draft, &[near]));
        let rem_v = bare_v - ok(&errs, &b, &format!("near-constant {law}"));
        let rel = (rem_v - rem_c) / rem_c;
        eprintln!("{law}: constant {r} removes {rem_c:.6}, variable [{r}, {r}+1e-8] {rem_v:.6} (rel {rel:.2e})");
        assert!(rel > -below && rel < above, "{law}: near-constant variable removes {rem_v}, constant {rem_c} (rel {rel:.2e})");
    }
    // the file's radii (larger at the foot), smooth: a little more than the constant at the smaller radius, never 4x
    let lo = file_radii[0].min(file_radii[1]);
    let hi = file_radii[0].max(file_radii[1]);
    let var = format!(
        r#"{{"type":"fillet","id":"F5","filletType":"variable","radii":[{},{}],"radiusLaw":"smooth","edges":[{}]}}"#,
        file_radii[0],
        file_radii[1],
        picks(None)
    );
    let (errs, b) = run(&part(boss, depth, draft, &[var]));
    let rem_v = bare_v - ok(&errs, &b, "file radii");
    let k = (lo / r).powi(2) * (0.995 - below);
    let kk = (hi / r).powi(2) * 1.005;
    eprintln!("file radii {file_radii:?}: removes {rem_v:.6} (constant {r}: {rem_c:.6}; band {:.6}..{:.6})", k * rem_c, kk * rem_c);
    assert!(rem_v > k * rem_c && rem_v < kk * rem_c, "file radii remove {rem_v}, constant {r} {rem_c}");
}

/// VarFillet3's shape: an octagon (a rectangle with chamfered corners), 2 degree draft, 2.6435 tall; the eight corner
/// edges are filleted, 7.2136 mm at the foot and 7.12216 at the top.
#[test]
fn chamfered_octagon_boss_on_a_plate() {
    let boss = [(-40.0, -60.0), (40.0, -60.0), (60.0, -40.0), (60.0, 40.0), (40.0, 60.0), (-40.0, 60.0), (-60.0, 40.0), (-60.0, -40.0)];
    let pairs = [("e1", "e2"), ("e2", "e3"), ("e3", "e4"), ("e4", "e5"), ("e5", "e6"), ("e6", "e7"), ("e7", "e8"), ("e8", "e1")];
    compare(&boss, 2.6435, 2.0, &pairs, 7.12216, [7.2136, 7.12216]);
}

/// One corner edge of the octagon (the single-edge case).
#[test]
fn one_corner_of_an_octagon_boss() {
    let boss = [(-40.0, -60.0), (40.0, -60.0), (60.0, -40.0), (60.0, 40.0), (40.0, 60.0), (-40.0, 60.0), (-60.0, 40.0), (-60.0, -40.0)];
    compare(&boss, 2.6435, 2.0, &[("e2", "e3")], 7.12216, [7.2136, 7.12216]);
}

/// VarFillet1's shape: the 90 degree corners of a square block, 1 degree draft, 11.43 tall, 12.7 at the foot, 12.9 at
/// the top.
#[test]
fn square_block_corners_on_a_plate() {
    let boss = [(-50.0, -50.0), (50.0, -50.0), (50.0, 50.0), (-50.0, 50.0)];
    let pairs = [("e1", "e2"), ("e2", "e3"), ("e3", "e4"), ("e4", "e1")];
    compare(&boss, 11.43, 1.0, &pairs, 12.7, [12.7, 12.8995]);
}

/// Without draft: the octagon's corners, where the constant round is exact too.
#[test]
fn undrafted_octagon_boss_matches_the_constant_round() {
    let boss = [(-40.0, -60.0), (40.0, -60.0), (60.0, -40.0), (60.0, 40.0), (40.0, 60.0), (-40.0, 60.0), (-60.0, 40.0), (-60.0, -40.0)];
    let pairs = [("e1", "e2"), ("e2", "e3"), ("e3", "e4"), ("e4", "e5"), ("e5", "e6"), ("e6", "e7"), ("e7", "e8"), ("e8", "e1")];
    compare(&boss, 2.6435, 0.0, &pairs, 7.12216, [7.2136, 7.12216]);
}

/// Without draft: the square block's corners.
#[test]
fn undrafted_square_block_matches_the_constant_round() {
    let boss = [(-50.0, -50.0), (50.0, -50.0), (50.0, 50.0), (-50.0, 50.0)];
    let pairs = [("e1", "e2"), ("e2", "e3"), ("e3", "e4"), ("e4", "e1")];
    compare(&boss, 11.43, 0.0, &pairs, 12.7, [12.7, 12.8995]);
}
