//! A radial impeller: a hub turned from a polygon, a back-swept blade lofted through twelve thin sections on planes through
//! the axis, patterned about it, shorter splitter blades between them, and a bore. Five blades on a small hub used to give a
//! solid with edges off their surfaces; it must be one valid solid of the right volume.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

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

/// Hub radius at the nose, at the knee and at the back; knee height, hub height, bore radius.
const HUB: [f64; 6] = [7.0, 13.0, 16.0, 9.0, 12.0, 3.0];
/// Total turn of a blade (degrees), sections of a main blade, where a splitter starts (share of the blade's length).
const WRAP: f64 = 75.0;
const STATIONS: usize = 12;
const SPLIT_FROM: f64 = 0.45;

/// Hub radius and slope at the height `z` from the nose.
fn hub_at(z: f64) -> (f64, f64) {
    let [r0, r1, r2, zk, zb, _] = HUB;
    if z <= zk {
        let s = (r1 - r0) / zk;
        (r0 + s * z, s)
    } else {
        let s = (r2 - r1) / (zb - zk);
        (r1 + s * (z - zk), s)
    }
}

/// The section of a blade at the share `m` of its length, as (height, radius) corners: the line from 1 mm below the hub to
/// the tip, widened along the hub so that the blade is 2.5 mm thick at the nose and 0.8 mm at the back.
fn section(m: f64) -> [(f64, f64); 4] {
    let zb = HUB[4];
    let (z0, z1) = (zb * 0.0625, zb * 0.9375);
    let z = z0 + (z1 - z0) * m;
    let (r, slope) = hub_at(z);
    let (root, tip) = ((z, r - 1.0), (z + 0.6, r - 1.0 + 2.2));
    let thick = |r: f64| 2.5 + (0.8 - 2.5) * ((r - HUB[0]) / (HUB[2] - HUB[0])).clamp(0.0, 1.0);
    // half the thickness, turned into a shift along the hub line
    let half = |r: f64| thick(r) / 2.0 / (r * WRAP.to_radians()) * (z1 - z0);
    let at = |p: (f64, f64), s: f64| (p.0 + s * half(p.1), p.1 + s * half(p.1) * slope);
    [at(root, 1.0), at(tip, 1.0), at(tip, -1.0), at(root, -1.0)]
}

fn sketch(id: &str, plane: &str, pts: &[(f64, f64)]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let e: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % pts.len())).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"feature","id":"{plane}"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

/// A plane through the axis, `angle` degrees from the right plane.
fn meridian(id: &str, angle: f64) -> String {
    format!(r#"{{"type":"plane","id":"{id}","mode":"angle","base":{{"kind":"std","id":"right"}},"axis":{{"kind":"axis","axis":"z"}},"angle":{angle}}}"#)
}

/// The blade `id` through the sections at `ms`, turned by `phase` degrees, and its copies.
fn blade(id: &str, ms: &[f64], phase: f64, count: usize, out: &mut Vec<String>) {
    let mut names = vec![];
    for (i, &m) in ms.iter().enumerate() {
        // heights run down from the nose: x is minus the height
        let quad = section(m).map(|(z, r)| (-z, r));
        out.push(meridian(&format!("{id}P{i}"), 90.0 - WRAP * m - phase));
        out.push(sketch(&format!("{id}S{i}"), &format!("{id}P{i}"), &quad));
        names.push(format!(r#""{id}S{i}""#));
    }
    out.push(format!(r#"{{"type":"loft","id":"{id}","op":"add","sketches":[{}]}}"#, names.join(",")));
    if count > 1 {
        out.push(format!(r#"{{"type":"cpattern","id":"{id}C","seeds":["{id}"],"axis":{{"kind":"axis","axis":"z"}},"count":{count},"angle":360,"equal":true}}"#));
    }
}

/// Volume of the impeller with `main` blades and `split` splitters, checked to be one valid solid.
fn impeller(main: usize, split: usize, bore: bool) -> f64 {
    let [r0, r1, r2, zk, zb, rb] = HUB;
    let mut f = vec![meridian("HP", 90.0), sketch("HS", "HP", &[(0.0, 0.0), (0.0, r0), (-zk, r1), (-zb, r2), (-zb, 0.0)])];
    f.push(r#"{"type":"revolve","id":"HUB","op":"add","sketch":"HS","axis":"e4","end":"blind","angle":360}"#.into());
    let ms: Vec<f64> = (0..STATIONS).map(|i| (i as f64 + 0.5) / STATIONS as f64).collect();
    if main > 0 {
        blade("M", &ms, 0.0, main, &mut f);
    }
    if split > 0 {
        let tail: Vec<f64> = ms.iter().copied().filter(|&m| m >= SPLIT_FROM).collect();
        blade("T", &tail, 36.0, split, &mut f);
    }
    if bore {
        f.push(format!(
            r#"{{"type":"sketch","id":"BS","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{rb}}}],"constraints":[]}},
               {{"type":"extrude","id":"B","op":"cut","sketch":"BS","end":"throughBoth","depth":{zb}}}"#
        ));
    }
    let name = format!("{main} blades, {split} splitters, bore {bore}");
    let p = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"name":"impeller","features":[{}]}}"#, f.join(","))).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&p, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{name}: {:?}", res.errors.iter().map(|e| (&e.feature, e.error.describe())).collect::<Vec<_>>());
    let b = ex.0.body.as_ref().expect("a body");
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "{name}: {issues:?}");
    assert_eq!(b.lump_ids().count(), 1, "{name}: one solid");
    ck_topo::mass::mass_props(b).volume
}

#[test]
fn five_blades_and_five_splitters_make_one_valid_solid_of_the_right_volume() {
    let [r0, r1, r2, zk, zb, rb] = HUB;
    let cone = |a: f64, b: f64, h: f64| PI * h / 3.0 * (a * a + a * b + b * b);
    let hub = cone(r0, r1, zk) + cone(r1, r2, zb - zk);
    let plain = impeller(0, 0, false);
    assert!((plain - hub).abs() < 1e-6 * hub, "hub {plain}, closed form {hub}");
    // what one blade and one splitter stand out of the hub, built alone; the blades do not touch each other
    let (m, s) = (impeller(1, 0, false) - hub, impeller(0, 1, false) - hub);
    assert!(m > 5.0 && s > 2.0 && s < m, "blade {m}, splitter {s}");
    let want = hub - PI * rb * rb * zb + 5.0 * (m + s);
    let got = impeller(5, 5, true);
    assert!((got - want).abs() < 1e-5 * want, "volume {got}, expected {want}");
}
