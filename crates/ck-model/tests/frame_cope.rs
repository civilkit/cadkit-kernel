//! `frame` copes (features/frame.rs): an end that meets a round tube is cut by that tube (a saddle or fish-mouth), round tubes
//! of two sizes at a mitre corner become a cope, two ends landing on the side of a third member are tees on it (not a corner
//! with each other), a node of three or more ends honours `joints[].through`, ends beside a tube's axis that reach into it are
//! tees, and ends cut against one member at one node are trimmed against each other where they would overlap.
//!
//! The checks do not use the implementation: volumes from a quadrature of the saddle over the section, valid solids, one
//! lump per member, and no overlap between members (the union of all members keeps their summed volume).
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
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

struct M {
    seg: String,
    length: f64,
    ends: [String; 2],
    volume: f64,
    copes: Option<Json>,
}

struct Out {
    body: Option<Body>,
    errors: Vec<String>,
    members: Vec<M>,
}

impl Out {
    fn m(&self, seg: &str) -> &M {
        self.members.iter().find(|m| m.seg == seg).unwrap_or_else(|| panic!("no member {seg}"))
    }
}

type P = [f64; 3];

fn run(lines: &[(P, P)], profile: &str, extra: &str) -> Out {
    let ls: Vec<String> = lines.iter().map(|(a, b)| format!("[[{},{},{}],[{},{},{}]]", a[0], a[1], a[2], b[0], b[1], b[2])).collect();
    let feat = format!(r#"{{"type":"frame","id":"F1","lines":[{}],"profile":{profile}{extra}}}"#, ls.join(","));
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feat}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let wire = r.to_json();
    let mut members = vec![];
    if let Some(fr) = wire.get_arr("frames").and_then(|a| a.last()) {
        for m in fr.get_arr("members").unwrap() {
            let e = m.get_arr("ends").unwrap();
            members.push(M {
                seg: m.get_str("segment").unwrap().to_string(),
                length: m.get_f64("length").unwrap(),
                ends: [e[0].as_str().unwrap().to_string(), e[1].as_str().unwrap().to_string()],
                volume: m.get_f64("volume").unwrap(),
                copes: m.get("copes").cloned(),
            });
        }
    }
    Out { body: ex.0.body.clone(), errors: r.errors.iter().map(|e| format!("{}:{} {:?}", e.feature, e.error.code, e.error.params)).collect(), members }
}

fn tube(d: f64, t: f64) -> String {
    format!(r#"{{"id":"rt-{d}","kind":"roundTube","d":{d},"t":{t}}}"#)
}

fn area(d: f64, t: f64) -> f64 {
    PI / 4.0 * (d * d - (d - 2.0 * t).powi(2))
}

fn volume(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// Valid, one lump per member, members do not overlap (the union keeps the summed volume).
fn check_body(o: &Out, n: usize) {
    let b = o.body.as_ref().expect("a body");
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>());
    assert_eq!(b.num_lumps(), n);
    let sum: f64 = o.members.iter().map(|m| m.volume).sum();
    assert!((volume(b) - sum).abs() < 1e-6 * sum, "{} vs {sum}", volume(b));
    let lumps: Vec<Body> = b.lump_ids().map(|l| ck_ops::interference::extract_lump(b, l)).collect();
    for x in 0..lumps.len() {
        for y in x + 1..lumps.len() {
            let i = ck_ops::boolean::boolean(&lumps[x], &lumps[y], ck_ops::boolean::Op::Intersect, 1e-6).expect("intersect");
            let v = if i.body.num_faces() > 0 { volume(&i.body) } else { 0.0 };
            assert!(v.abs() < 1e-6 * sum, "members {} and {} overlap by {v}", o.members[x].seg, o.members[y].seg);
        }
    }
}

/// Volume a straight round tube (outer `d`, wall `t`) of length `len` loses to a square cope on a cylinder of radius `rc`
/// whose axis crosses this tube's axis at right angles at its end: at lateral position y across the axis the material starts
/// at sqrt(rc^2 - y^2) above the end. A quadrature over the annulus.
fn saddle_loss(d: f64, t: f64, rc: f64) -> f64 {
    let (ro, ri) = (d / 2.0, d / 2.0 - t);
    let n = 2000;
    let mut s = 0.0;
    for a in 0..n {
        let r = ri + (ro - ri) * (a as f64 + 0.5) / n as f64;
        for b in 0..n {
            let th = 2.0 * PI * (b as f64 + 0.5) / n as f64;
            let y = r * th.sin();
            s += (rc * rc - y * y).max(0.0).sqrt() * r;
        }
    }
    s * (ro - ri) / n as f64 * 2.0 * PI / n as f64
}

#[test]
fn unequal_round_tubes_at_a_mitre_are_coped() {
    // a 30 tube onto the end of a 44 tube at 90 deg: the 44 runs through, the 30 is coped onto it
    let o = run(&[([0.0, 0.0, 0.0], [300.0, 0.0, 0.0]), ([300.0, 0.0, 0.0], [300.0, 0.0, 300.0])], &tube(30.0, 1.5), &format!(r#","corner":"mitre","members":[{{"segment":"L0","profile":{}}}]"#, tube(44.0, 2.0)));
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.m("L0").ends, ["free".to_string(), "through".to_string()]);
    assert_eq!(o.m("L1").ends, ["cope".to_string(), "free".to_string()]);
    let c = o.m("L1").copes.as_ref().unwrap().as_arr().unwrap()[0].clone();
    assert_eq!(c.get_str("on"), Some("L0"));
    assert!((c.get_f64("d").unwrap() - 44.0).abs() < 1e-9 && (c.get_f64("angle").unwrap() - 90.0).abs() < 1e-6 && c.get_f64("offset").unwrap().abs() < 1e-6, "{c:?}");
    assert!(o.m("L1").copes.as_ref().unwrap().as_arr().unwrap()[1] == Json::Null);
    assert!(o.m("L0").copes.is_none());
    // the cope: the tube from the 44 tube's axis up, less the saddle; the stock runs to the long points (the 44 tube's surface
    // beside the 30 tube: sqrt(22^2 - 15^2) above its axis)
    let want = area(30.0, 1.5) * 300.0 - saddle_loss(30.0, 1.5, 22.01);
    assert!((o.m("L1").volume - want).abs() < 1e-3 * want, "{} vs {want}", o.m("L1").volume);
    let long = 300.0 - (22.01f64.powi(2) - 15.0f64.powi(2)).sqrt();
    assert!((o.m("L1").length - long).abs() < 1e-3, "{} vs {long}", o.m("L1").length);
    check_body(&o, 2);
}

#[test]
fn a_tee_on_a_round_tube_is_a_saddle_without_gaps() {
    // equal 30 tubes: the riser is cut by the through tube's own outside (to a knife edge at the sides), not by a flat plane
    let o = run(&[([-200.0, 0.0, 0.0], [200.0, 0.0, 0.0]), ([0.0, 0.0, 0.0], [0.0, 0.0, 300.0])], &tube(30.0, 2.0), r#","corner":"butt""#);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.m("L1").ends, ["cope".to_string(), "free".to_string()]);
    let want = area(30.0, 2.0) * 300.0 - saddle_loss(30.0, 2.0, 15.01);
    assert!((o.m("L1").volume - want).abs() < 1e-3 * want, "{} vs {want}", o.m("L1").volume);
    // the flat butt of before cut at 15 above the axis: the saddle keeps more (the material between the tube and that plane)
    assert!(o.m("L1").volume > area(30.0, 2.0) * 285.0 + 100.0);
    check_body(&o, 2);
}

// a diamond frame in side view (x forward, z up, mm): bottom bracket at the origin
const BB: P = [0.0, 0.0, 0.0];
const ST_TOP: P = [-170.0, 0.0, 560.0];
const HT_TOP: P = [410.0, 0.0, 640.0];
const HT_BOT: P = [440.0, 0.0, 520.0];
const DROP_L: P = [-420.0, 65.0, 0.0];
const DROP_R: P = [-420.0, -65.0, 0.0];

fn on_st(f: f64) -> P {
    [ST_TOP[0] * f, 0.0, ST_TOP[2] * f]
}

#[test]
fn two_ends_on_the_side_of_a_tube_are_tees_on_it() {
    // top tube and a stay start at one point on the seat tube: both are coped onto it (not a corner with each other)
    let n = on_st(0.9);
    let o = run(&[(BB, ST_TOP), (n, HT_TOP), (n, DROP_L)], &tube(30.0, 1.5), r#","corner":"butt""#);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.m("L1").ends[0], "cope");
    assert_eq!(o.m("L2").ends[0], "cope");
    assert_eq!(o.m("L0").ends, ["free".to_string(), "free".to_string()]);
    check_body(&o, 3);
}

#[test]
fn seat_stays_meet_on_the_seat_tube_and_are_trimmed_against_each_other() {
    let n = on_st(0.85);
    let o = run(&[(BB, ST_TOP), (DROP_L, n), (DROP_R, n)], &tube(26.0, 1.2), &format!(r#","corner":"butt","members":[{{"segment":"L1","profile":{0}}},{{"segment":"L2","profile":{0}}}]"#, tube(16.0, 1.0)));
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.m("L1").ends[1], "cope");
    assert_eq!(o.m("L2").ends[1], "cope");
    // mirror images: the same volume and stock
    assert!((o.m("L1").volume - o.m("L2").volume).abs() < 1e-6 * o.m("L1").volume);
    assert!((o.m("L1").length - o.m("L2").length).abs() < 1e-3);
    check_body(&o, 3);
}

#[test]
fn bottom_bracket_node_honours_through() {
    // seat tube, down tube and two chain stays at one node; the joint names the down tube as the member that runs through
    let lines = [(BB, ST_TOP), (BB, HT_BOT), (BB, DROP_L), (BB, DROP_R)];
    let prof = tube(28.6, 1.2);
    let extra = format!(
        r#","corner":"butt","members":[{{"segment":"L1","profile":{}}},{{"segment":"L2","profile":{1}}},{{"segment":"L3","profile":{1}}}],"joints":[{{"segments":["L0","L1"],"through":"L1"}}]"#,
        tube(35.0, 1.2),
        tube(22.0, 1.0)
    );
    let o = run(&lines, &prof, &extra);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.m("L1").ends[0], "through");
    for s in ["L0", "L2", "L3"] {
        assert_eq!(o.m(s).ends[0], "cope", "{s}");
        assert_eq!(o.m(s).copes.as_ref().unwrap().as_arr().unwrap()[0].get_str("on"), Some("L1"));
        eprintln!("{s}: {:?} stock {} copes {}", o.m(s).ends, o.m(s).length, ck_json::to_string(o.m(s).copes.as_ref().unwrap()));
    }
    check_body(&o, 4);
    // without the joint the first member (the seat tube) runs through, as before
    let o = run(&lines, &prof, &extra.replace(r#","joints":[{"segments":["L0","L1"],"through":"L1"}]"#, ""));
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.m("L0").ends[0], "through");
    check_body(&o, 4);
}

#[test]
fn stays_beside_the_seat_tube_are_tees() {
    // the stays' centre lines end 16 to the side of the seat tube's axis (its radius is 13): they still reach into it
    let side = |f: f64, y: f64| -> P { [on_st(f)[0], y, on_st(f)[2]] };
    let o = run(&[(BB, ST_TOP), (DROP_L, side(0.85, 16.0)), (DROP_R, side(0.85, -16.0))], &tube(26.0, 1.2), r#","corner":"butt""#);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.m("L1").ends[1], "cope");
    assert_eq!(o.m("L2").ends[1], "cope");
    let c = o.m("L1").copes.as_ref().unwrap().as_arr().unwrap()[1].clone();
    assert!(c.get_f64("offset").unwrap() > 1.0, "{c:?}");
    // stays that end well clear of it stay free
    let far = run(&[(BB, ST_TOP), (DROP_L, side(0.85, 60.0))], &tube(26.0, 1.2), r#","corner":"butt""#);
    assert_eq!(far.m("L1").ends, ["free".to_string(), "free".to_string()]);
    check_body(&o, 3);
}

#[test]
fn diamond_bicycle_frame_with_unequal_tubes() {
    // seat tube 28.6, down tube 35, top tube 31.8, head tube 44, chain stays 22, seat stays 16; the head tube runs through at
    // both of its ends, the seat tube at the bottom bracket
    let top = on_st(0.95);
    let stays = on_st(0.9);
    let lines = [(BB, ST_TOP), (BB, HT_BOT), (top, HT_TOP), (HT_BOT, HT_TOP), (BB, DROP_L), (BB, DROP_R), (DROP_L, stays), (DROP_R, stays)];
    let mem = |seg: &str, d: f64, t: f64| format!(r#"{{"segment":"{seg}","profile":{}}}"#, tube(d, t));
    let members = [mem("L1", 35.0, 1.2), mem("L2", 31.8, 1.0), mem("L3", 44.0, 1.5), mem("L4", 22.0, 1.0), mem("L5", 22.0, 1.0), mem("L6", 16.0, 1.0), mem("L7", 16.0, 1.0)];
    let extra = format!(r#","corner":"butt","members":[{}],"joints":[{{"segments":["L1","L3"],"through":"L3"}},{{"segments":["L2","L3"],"through":"L3"}}]"#, members.join(","));
    let o = run(&lines, &tube(28.6, 1.0), &extra);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    let want = [
        ("L0", ["through", "free"]),
        ("L1", ["cope", "cope"]),
        ("L2", ["cope", "cope"]),
        ("L3", ["through", "through"]),
        // chain stay and seat stay meet at the dropout: the chain stay (first in order) runs through, the seat stay is coped
        ("L4", ["cope", "through"]),
        ("L5", ["cope", "through"]),
        ("L6", ["cope", "cope"]),
        ("L7", ["cope", "cope"]),
    ];
    for (seg, ends) in want {
        assert_eq!([o.m(seg).ends[0].as_str(), o.m(seg).ends[1].as_str()], ends, "{seg}");
    }
    // every member keeps most of its tube: over 80% of its section times its centre line (copes take a little at each end),
    // and no more than that unless an end runs through (a through end runs on to cover the members it meets)
    let dims = [(28.6, 1.0), (35.0, 1.2), (31.8, 1.0), (44.0, 1.5), (22.0, 1.0), (22.0, 1.0), (16.0, 1.0), (16.0, 1.0)];
    for (k, (a, b)) in lines.iter().enumerate() {
        let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        let full = area(dims[k].0, dims[k].1) * len;
        let m = o.m(&format!("L{k}"));
        let through = m.ends.iter().any(|e| e == "through");
        assert!(m.volume > 0.8 * full && (through || m.volume < full), "L{k} volume {} vs {full}", m.volume);
        eprintln!("L{k}: {:?} stock {:.3} volume {:.1} ({:.4} of section x length)", m.ends, m.length, m.volume, m.volume / full);
    }
    check_body(&o, 8);
}

#[test]
fn main_triangle_and_stays_of_one_tube_size() {
    // the main triangle with butt corners: the seat tube runs through at the bottom bracket, the down tube and top tube are
    // coped onto it, the head tube onto the down tube and the top tube (first in order at each corner)
    let o = run(&[(BB, ST_TOP), (BB, HT_BOT), (on_st(0.9), HT_TOP), (HT_BOT, HT_TOP)], &tube(32.0, 1.5), r#","corner":"butt""#);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.m("L1").ends, ["cope".to_string(), "through".to_string()]);
    assert_eq!(o.m("L2").ends, ["cope".to_string(), "through".to_string()]);
    assert_eq!(o.m("L3").ends, ["cope".to_string(), "cope".to_string()]);
    check_body(&o, 4);
    // chain stays and seat stays of one size: three ends at the bottom bracket, two stays meeting on the seat tube
    let n = on_st(0.85);
    let o = run(&[(BB, ST_TOP), (BB, DROP_L), (BB, DROP_R), (DROP_L, n), (DROP_R, n)], &tube(26.0, 1.2), r#","corner":"butt""#);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.m("L1").ends, ["cope".to_string(), "through".to_string()]);
    assert_eq!(o.m("L3").ends, ["cope".to_string(), "cope".to_string()]);
    check_body(&o, 5);
}
