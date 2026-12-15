//! `stretch` mates (display-only axial scale in motion studies): a coil spring between a seat face on a fixed block and a retainer
//! that slides; the scale per pose against this file's own closed form (the coil's extremes from the helix, not from the mesh), the
//! seat end staying put and the retainer end staying on the retainer, a tilted assembly, a moved parent, the refusals at creation
//! and per pose, the independent check firing on a corrupted stretch, and a document without the stretch replying byte for byte
//! as before.

use ck_core::linalg::Vec3;
use ck_json::Json;
use ck_model::features::mate::Xf;
use ck_model::features::motion;
use ck_model::features::motion_stretch::{set_stretch_test_hook, Stretched};
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

struct Run {
    body: ck_topo::body::Body,
    asm: ck_model::features::mate::Assembly,
}

fn doc_text(features: &[String]) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))
}
fn run(features: &[String]) -> Run {
    let part = Part::parse(&doc_text(features)).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    Run { body: ex.brep.body.clone().unwrap(), asm: ex.brep.asm.clone() }
}
fn regen_errors(features: &[String]) -> Vec<String> {
    let part = Part::parse(&doc_text(features)).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    regen::regen(&part, &RegenOpts::default(), &mut ex).errors.iter().map(|e| e.error.describe()).collect()
}
fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}
fn pose(d: &[(&str, f64)]) -> Vec<(String, f64)> {
    d.iter().map(|(k, v)| (k.to_string(), *v)).collect()
}
fn place_of<'a>(p: &'a motion::Pose, id: &str) -> &'a Xf {
    &p.places.iter().find(|(c, _)| c == id).unwrap().1
}
fn code(p: &motion::Pose) -> Option<&str> {
    p.error.as_ref().map(|e| e.0.as_str())
}

fn part(f: &str) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#)
}
/// A cylinder of radius `r` along +y, y 0..h: side `F2.S.e1`, bottom `F2.C0` (normal -y), top `F2.C1` (normal +y).
fn cylp(r: f64, h: f64) -> String {
    part(&format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}"#
    ))
}
/// The coil spring: radius 8, wire radius 1, pitch 6, 4 turns along +y from y = 0 (wire centre), so its wire runs from about
/// y = -1 to y = 25 and its ends are discs square to the wire (no face square to the axis).
const COIL_R: f64 = 8.0;
const COIL_W: f64 = 1.0;
const COIL_P: f64 = 6.0;
const COIL_N: f64 = 4.0;
fn coil() -> String {
    part(&format!(r#"{{"type":"coil","id":"F1","op":"add","center":[0,0,0],"axis":[0,1,0],"radius":{COIL_R},"wireRadius":{COIL_W},"pitch":{COIL_P},"revolutions":{COIL_N}}}"#))
}
/// The coil's extremes along its axis (part frame), from the helix: the wire's circle is square to the helix, so the lowest point
/// of the start disc lies `wire x cos(lead)` below the helix start, and the highest of the end disc as far above its end.
fn coil_extremes() -> (f64, f64) {
    let lead = (COIL_P / (2.0 * std::f64::consts::PI * COIL_R)).atan();
    (-COIL_W * lead.cos(), COIL_P * COIL_N + COIL_W * lead.cos())
}

/// Insert fields: at height `dy` along the assembly's axis, upright or turned 30 degrees about z (the whole assembly tilted).
fn at(dy: f64, tilt: bool) -> String {
    if !tilt {
        return format!(r#","dy":{dy}"#);
    }
    let (c, s) = (30f64.to_radians().cos(), 30f64.to_radians().sin());
    format!(r#","place":{{"o":[{},{},0],"x":[{c},{s},0],"y":[{},{c},0],"z":[0,0,1]}}"#, -s * dy, c * dy, -s)
}
fn ins(id: &str, part: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{part}{extra}}}"#)
}
fn mate(id: &str, kind: &str, a: &str, b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":"{a}","b":"{b}"{extra}}}"#)
}
fn stretch(id: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"stretch","part":"F3","toA":"{SEAT}","toB":"{RET}"{extra}}}"#)
}
/// Seat: the top of the head `F1` (y = 10). Retainer face: the bottom of `F2`.
const SEAT: &str = "F2.C1@F1.1";
const RET: &str = "F2.C0@F2.1";

struct Doc {
    tilt: bool,
    spring: String,
    spring_fixed: bool,
    spring_dy: f64,
    /// sideways offset of the spring (upright only)
    spring_dx: f64,
    ret_dy: f64,
    before: Vec<String>,
    stretch: Option<String>,
    after: Vec<String>,
}
impl Doc {
    /// Head `F1` (fixed, radius 20, y 0..10), retainer `F2` (radius 15, 5 thick, bottom at y = 36) on slide `F4` along the head's
    /// axis (-8..8 mm), the coil `F3` (fixed) with its low end on the seat, and stretch `F5`.
    fn coil() -> Doc {
        Doc { tilt: false, spring: coil(), spring_fixed: true, spring_dy: 11.0, spring_dx: 0.0, ret_dy: 36.0, before: vec![], stretch: Some(stretch("F5", "")), after: vec![] }
    }
    /// The same with a stand-in spring: a plain cylinder of radius 8, y 10..35 (on the seat and under the retainer, free length
    /// 25), not fixed.
    fn stand_in() -> Doc {
        Doc { spring: cylp(8.0, 25.0), spring_fixed: false, spring_dy: 10.0, ret_dy: 35.0, ..Doc::coil() }
    }
    fn features(&self) -> Vec<String> {
        let mut f = vec![
            ins("F1", &cylp(20.0, 10.0), &format!("{},\"fixed\":true", at(0.0, self.tilt))),
            ins("F2", &cylp(15.0, 5.0), &at(self.ret_dy, self.tilt)),
            ins(
                "F3",
                &self.spring,
                &format!(
                    "{}{}{}",
                    at(self.spring_dy, self.tilt),
                    if self.spring_dx != 0.0 { format!(",\"dx\":{}", self.spring_dx) } else { String::new() },
                    if self.spring_fixed { ",\"fixed\":true" } else { "" }
                ),
            ),
            mate("F4", "slide", "F2.S.e1@F2.1", "F2.S.e1@F1.1", r#","min":-8,"max":8"#),
        ];
        f.extend(self.before.iter().cloned());
        f.extend(self.stretch.iter().cloned());
        f.extend(self.after.iter().cloned());
        f
    }
}

fn slide_axis(r: &Run, mate: &str) -> Vec3 {
    let d = motion::reply(&r.body, &r.asm, &ck_json::parse(r#"{"poses":[]}"#).unwrap()).get("drivers").cloned().unwrap();
    let e = d.as_arr().unwrap().iter().find(|e| e.get_str("mate") == Some(mate)).unwrap().clone();
    let a = e.get_arr("axis").unwrap();
    Vec3::new(a[0].as_f64().unwrap(), a[1].as_f64().unwrap(), a[2].as_f64().unwrap())
}
fn tilt_axis(tilt: bool) -> Vec3 {
    if tilt {
        Vec3::new(-30f64.to_radians().sin(), 30f64.to_radians().cos(), 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    }
}
fn only_stretch(p: &motion::Pose) -> &Stretched {
    assert_eq!(p.stretch.len(), 1, "{:?}", p.error);
    &p.stretch[0]
}

/// The coil between the seat and the slid retainer, upright or tilted: scale per pose against the closed form, the seat end and
/// the retainer end where they belong, in the world, computed from the helix's own extremes.
fn coil_follows(tilt: bool) {
    let r = run(&Doc { tilt, ..Doc::coil() }.features());
    let rec = &r.asm.stretches[0];
    let n = tilt_axis(tilt);
    let (lo, hi) = coil_extremes();
    let l_true = hi - lo;
    // the measured free length: the mesh's extremes lie on the wire and at most a chord inside the true ones
    assert!(rec.free_length <= l_true + 1e-9 && rec.free_length >= l_true - 2.0 * rec.chord - 1e-9, "free length {} vs {l_true}", rec.free_length);
    let u = slide_axis(&r, "F4");
    let vals: Vec<f64> = (-6..=6).map(|i| i as f64).chain([7.5, -7.5, 0.0, 3.25]).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &vals.iter().map(|v| pose(&[("F4", *v)])).collect::<Vec<_>>()).unwrap();
    let pf0 = *place_of(&ps[0], "F3");
    let mut seat0: Option<Vec3> = None;
    for (v, p) in vals.iter().zip(&ps) {
        assert!(p.error.is_none(), "{v}: {:?} {:?}", p.error, p.detail);
        let st = only_stretch(p);
        assert_eq!((st.mate.as_str(), st.part), ("F5", 2));
        let pf = place_of(p, "F3");
        assert_eq!(*pf, pf0, "the spring itself must not move");
        // the travel of the retainer along the seat's normal
        let dd = v * u.dot(n);
        assert!(near(st.s, 1.0 + dd / rec.free_length, 1e-9), "{v}: s {} want {}", st.s, 1.0 + dd / rec.free_length);
        assert!(near(st.s, 1.0 + dd / l_true, 2e-4), "{v}: s {} vs the helix's {}", st.s, 1.0 + dd / l_true);
        assert_eq!(st.free_length, rec.free_length);
        // the axis in the world is the seat normal; `about` is on the seat-end extreme
        let ax = pf.vec(st.axis);
        assert!(near(ax.dot(n), 1.0, 1e-9), "{v}: axis {ax:?}");
        assert!(near(st.about.y, lo, 2.0 * rec.chord), "{v}: about {:?}, helix low end {lo}", st.about);
        // seat end: the stretched part's lowest point is where it was (on the seat side)
        let seat = pf.point(st.about);
        let s0 = *seat0.get_or_insert(seat);
        assert!((seat - s0).len() <= 1e-9, "{v}: the seat end moved {:?}", seat - s0);
        // retainer end: the helix's top, scaled about `about` along the axis, lies as far below the retainer as at creation
        let top_local = st.about.y + st.s * (hi - st.about.y);
        let ret_face = place_of(p, "F2").point(Vec3::new(0.0, 0.0, 0.0));
        let top_world_h = (pf.point(Vec3::new(0.0, top_local, 0.0)) - ret_face).dot(n);
        let gap0 = 36.0 - (11.0 + hi);
        // (the mesh's top lies at most a chord below the helix's, and that difference is scaled by s - 1)
        assert!(near(-top_world_h, gap0, rec.chord * (st.s - 1.0).abs() + 1e-6), "{v}: retainer end {} below the retainer, want {gap0}", -top_world_h);
    }
    // seat gap at creation: the helix's low end is lo + 11, the seat is at 10
    assert!(near(rec.gap_a, 11.0 + lo - 10.0, 2.0 * rec.chord + 1e-9), "gap {}", rec.gap_a);
}

#[test]
fn a_coil_spring_follows_its_retainer() {
    coil_follows(false);
}

#[test]
fn a_tilted_coil_spring_stretches_along_its_tilted_axis() {
    coil_follows(true);
}

#[test]
fn the_reply_carries_the_stretch_in_the_parts_frame_and_nothing_else_changes() {
    let with = run(&Doc::coil().features());
    let without = run(&Doc { stretch: None, ..Doc::coil() }.features());
    let msg = ck_json::parse(r#"{"poses":[{"F4":0},{"F4":2.5},{"F4":-4},{"F4":9}],"contact":false}"#).unwrap();
    let a = motion::reply(&with.body, &with.asm, &msg);
    let b = motion::reply(&without.body, &without.asm, &msg);
    let bt = ck_json::to_string(&b);
    assert!(!bt.contains("stretch") && !bt.contains("detail"), "{bt}");
    // the stretch entry: on the spring only, with exactly these keys
    for (i, p) in a.get_arr("poses").unwrap().iter().enumerate() {
        for pl in p.get_arr("places").unwrap() {
            let st = pl.get("stretch");
            if pl.get_str("id") == Some("F3") && i < 3 {
                let st = st.expect("stretch on F3");
                let Json::Obj(kv) = st else { panic!() };
                let keys: Vec<&str> = kv.iter().map(|(k, _)| k.as_str()).collect();
                assert_eq!(keys, ["axis", "about", "s", "freeLength", "displayOnly"]);
                assert_eq!(st.get_bool("displayOnly"), Some(true));
                assert_eq!(st.get_f64("freeLength"), Some(with.asm.stretches[0].free_length));
            } else {
                assert!(st.is_none(), "{}", ck_json::to_string(pl));
            }
        }
    }
    // pose 4 is beyond the slide's range: refused as before, no stretch
    assert_eq!(a.get_arr("poses").unwrap()[3].get_str("error"), Some("outOfRange"));
    // with the stretch entries taken out, the reply is the one without the mate, byte for byte
    let mut stripped = a.clone();
    if let Some(Json::Arr(ps)) = match &mut stripped {
        Json::Obj(kv) => kv.iter_mut().find(|(k, _)| k.as_str() == "poses").map(|(_, v)| v),
        _ => None,
    } {
        for p in ps {
            if let Json::Obj(kv) = p {
                for (k, v) in kv.iter_mut() {
                    if let (true, Json::Arr(places)) = (k.as_str() == "places", v) {
                        for pl in places {
                            if let Json::Obj(f) = pl {
                                f.retain(|(k, _)| k.as_str() != "stretch");
                            }
                        }
                    }
                }
            }
        }
    }
    assert_eq!(ck_json::to_string(&stripped), bt);
    // the contact check keeps the rigid parts: the same contacts with and without the mate
    let msg = ck_json::parse(r#"{"poses":[{"F4":0},{"F4":-6}],"contact":true}"#).unwrap();
    let c = |r: &Run| -> Vec<String> {
        motion::reply(&r.body, &r.asm, &msg).get_arr("poses").unwrap().iter().map(|p| p.get("contact").map(ck_json::to_string).unwrap_or_default()).collect()
    };
    assert_eq!(c(&with), c(&without));
}

#[test]
fn a_spring_on_a_moving_head_moves_with_it_and_stretches_with_its_retainer() {
    // base `F0` fixed; the head `F1` slides on it (`F10`), the retainer on the head (`F4`), the stand-in spring locked to the head
    let mut d = Doc::stand_in();
    d.before = vec![mate("F12", "lock", "F2.C0@F3.1", "F2.C1@F1.1", "")];
    let mut f = d.features();
    f[0] = ins("F1", &cylp(20.0, 10.0), "");
    f.insert(0, ins("F0", &cylp(30.0, 5.0), r#","dy":-20,"fixed":true"#));
    f.insert(4, mate("F10", "slide", "F2.S.e1@F1.1", "F2.S.e1@F0.1", ""));
    let r = run(&f);
    let rec = &r.asm.stretches[0];
    assert!(near(rec.free_length, 25.0, 1e-9) && near(rec.gap_a, 0.0, 1e-9) && near(rec.gap_b, 0.0, 1e-9), "{rec:?}");
    let (u10, u4) = (slide_axis(&r, "F10"), slide_axis(&r, "F4"));
    let cases = [(0.0, 0.0), (5.0, 0.0), (5.0, 4.0), (-3.0, -2.0), (0.0, 6.0), (2.0, -7.0)];
    let ps = motion::solve_poses(&r.body, &r.asm, &cases.iter().map(|(a, b)| pose(&[("F10", *a), ("F4", *b)])).collect::<Vec<_>>()).unwrap();
    for ((h, v), p) in cases.iter().zip(&ps) {
        assert!(p.error.is_none(), "{h} {v}: {:?} {:?}", p.error, p.detail);
        let st = only_stretch(p);
        assert!(near(st.s, 1.0 + v * u4.y / 25.0, 1e-9), "{h} {v}: s {}", st.s);
        let pf = place_of(p, "F3");
        let seat = pf.point(st.about);
        assert!(near(seat.y, 10.0 + h * u10.y, 1e-6), "{h} {v}: seat end at {seat:?}");
        let top = pf.point(st.about + st.axis * (st.s * 25.0));
        let ret = place_of(p, "F2").point(Vec3::new(0.0, 0.0, 0.0)).y;
        assert!(near(ret, 35.0 + h * u10.y + v * u4.y, 1e-6), "{h} {v}: retainer at {ret}");
        assert!(near(top.y, ret, 1e-6), "{h} {v}: retainer end at {}, retainer at {ret}", top.y);
    }
}

#[test]
fn bad_stretches_are_refused_when_made() {
    let errs = |d: Doc| regen_errors(&d.features());
    let has = |e: &[String], c: &str, word: &str| e.iter().any(|x| x.starts_with(c) && x.contains(word));
    // retainer turned 3 degrees about x (fixed, no slide): not parallel to the seat
    let (c, s) = (3f64.to_radians().cos(), 3f64.to_radians().sin());
    let mut f = Doc { stretch: None, ..Doc::coil() }.features();
    f[1] = ins("F2", &cylp(15.0, 5.0), &format!(r#","fixed":true,"place":{{"o":[0,36,0],"x":[1,0,0],"y":[0,{c},{s}],"z":[0,{},{c}]}}"#, -s));
    f.pop();
    f.push(stretch("F5", ""));
    let e = regen_errors(&f);
    assert!(has(&e, "mateStretchTargetsNotParallel", "degrees"), "{e:?}");
    // axis off the normal; the reversed axis is the same line
    assert!(has(&errs(Doc { stretch: Some(stretch("F5", r#","axis":[0.01,1,0]"#)), ..Doc::coil() }), "mateStretchAxisMismatch", "F5"));
    assert!(errs(Doc { stretch: Some(stretch("F5", r#","axis":[0,-1,0]"#)), ..Doc::coil() }).is_empty());
    assert!(has(&errs(Doc { stretch: Some(stretch("F5", r#","axis":[0,0,0]"#)), ..Doc::coil() }), "invalidValue", "axis"));
    // faces on the spring: not supported
    let e = errs(Doc { stretch: Some(stretch("F5", r#","a":"F2.C0@F3.1""#)), ..Doc::coil() });
    assert!(has(&e, "mateGeometry", "not supported"), "{e:?}");
    // a target that is not flat, one that is not there, no part
    assert!(has(&errs(Doc { stretch: Some(r#"{"type":"mate","id":"F5","kind":"stretch","part":"F3","toA":"F2.S.e1@F1.1","toB":"F2.C0@F2.1"}"#.into()), ..Doc::coil() }), "mateGeometry", "planar"));
    assert!(has(&errs(Doc { stretch: Some(r#"{"type":"mate","id":"F5","kind":"stretch","part":"F3","toA":"F9.C1@F1.1","toB":"F2.C0@F2.1"}"#.into()), ..Doc::coil() }), "missingReference", "toA"));
    assert!(has(&errs(Doc { stretch: Some(r#"{"type":"mate","id":"F5","kind":"stretch","toA":"F2.C1@F1.1","toB":"F2.C0@F2.1"}"#.into()), ..Doc::coil() }), "missingReference", "part"));
    // the band: s = 1 at creation must lie in it; a band upside down
    assert!(has(&errs(Doc { stretch: Some(stretch("F5", r#","minScale":1.5"#)), ..Doc::coil() }), "mateStretchScaleOutOfBand", "scale"));
    assert!(has(&errs(Doc { stretch: Some(stretch("F5", r#","minScale":2,"maxScale":1"#)), ..Doc::coil() }), "invalidValue", "minScale"));
    // tol: the coil 1 mm above the seat (an air gap) is refused by default and with tol 0.5, accepted with tol 1.5; a negative
    // tol, an expression and a string are invalid (tol is a plain number)
    let raised = |extra: &str| Doc { spring_dy: 12.0, ret_dy: 37.0, stretch: Some(stretch("F5", extra)), ..Doc::coil() };
    let e = errs(raised(""));
    assert!(has(&e, "mateStretchGapTooLarge", "set tol"), "{e:?}");
    assert!(errs(raised(r#","tol":1.5"#)).is_empty());
    let e = errs(raised(r#","tol":0.5"#));
    assert!(has(&e, "mateStretchGapTooLarge", "1.0"), "{e:?}");
    for bad in [r#","tol":-1"#, r#","tol":"0/0""#, r#","tol":"1/0""#, r#","tol":"abc""#, r#","tol":[1]"#] {
        assert!(has(&errs(raised(bad)), "invalidValue", "tol"), "{bad}");
    }
    // the stand-in driven along the head by its own slide, or on a closed loop (locked to the head, parallel to the retainer)
    let e = errs(Doc { before: vec![mate("F6", "slide", "F2.S.e1@F3.1", "F2.S.e1@F1.1", "")], ..Doc::stand_in() });
    assert!(has(&e, "mateStretchPartMoved", "F6"), "{e:?}");
    let looped = vec![mate("F6", "lock", "F2.C0@F3.1", "F2.C1@F1.1", ""), mate("F7", "parallel", "F2.C1@F3.1", "F2.C0@F2.1", "")];
    let e = errs(Doc { before: looped, ..Doc::stand_in() });
    assert!(has(&e, "mateStretchInLoop", "F7"), "{e:?}");
}

/// A fixed part `id` of radius `r`, `h` long along y, at (`dx`, `dy`).
fn fixed_at(id: &str, r: f64, h: f64, dx: f64, dy: f64) -> String {
    ins(id, &cylp(r, h), &format!(r#","dx":{dx},"dy":{dy},"fixed":true"#))
}
fn stretch_of(id: &str, part: &str, to_a: &str, to_b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"stretch","part":"{part}","toA":"{to_a}","toB":"{to_b}"{extra}}}"#)
}

#[test]
fn stretches_that_would_be_drawn_off_their_faces_are_refused_when_made() {
    let errs = |d: Doc| regen_errors(&d.features());
    let has = |e: &[String], c: &str, word: &str| e.iter().any(|x| x.starts_with(c) && x.contains(word));
    // two stretches of one part (the stand-in between the seat and the slid retainer, and between the seat and a second fixed
    // retainer F7 beside it): the second is refused, whichever retainer it names
    let second = stretch_of("F6", "F3", SEAT, "F2.C0@F7.1", "");
    let e = errs(Doc { before: vec![fixed_at("F7", 15.0, 5.0, 60.0, 35.0)], after: vec![second], ..Doc::stand_in() });
    assert!(has(&e, "mateStretchTwice", "F5") && e.len() == 1, "{e:?}");
    // stacked: F8 (radius 3, y 35..40, overlapping the retainer: nothing here checks interference) on top of the stand-in, stretched from the stand-in's
    // top (a face on a stretched part) to the retainer's top
    let stacked = stretch_of("F6", "F8", "F2.C1@F3.1", "F2.C1@F2.1", "");
    let e = errs(Doc { before: vec![fixed_at("F8", 3.0, 5.0, 0.0, 35.0)], after: vec![stacked.clone()], ..Doc::stand_in() });
    assert!(has(&e, "mateStretchStacked", "toA is on part F3"), "{e:?}");
    // the same two mates made in the other order: the stand-in now carries a face of F6
    let e = errs(Doc { before: vec![fixed_at("F8", 3.0, 5.0, 0.0, 35.0), stacked], ..Doc::stand_in() });
    assert!(has(&e, "mateStretchStacked", "carries a face of stretch F6"), "{e:?}");
    // a part 200 mm to the side of both faces (on their planes, over neither face)
    let e = errs(Doc { spring_dx: 200.0, ..Doc::stand_in() });
    assert!(has(&e, "mateStretchOffFace", "seat end"), "{e:?}");
    // an air gap's `tol` does not let an end hang off the side of its face: a rod (radius 0.5, gaps of 1 mm) beside or across
    // the edge of the seat (radius 20) or the retainer (radius 15), each with a `tol` that covers its gaps
    let rod = |dx: f64, tol: f64| Doc {
        spring: cylp(0.5, 25.0),
        spring_dx: dx,
        spring_dy: 11.0,
        ret_dy: 37.0,
        stretch: Some(stretch("F5", &format!(r#","tol":{tol}"#))),
        ..Doc::stand_in()
    };
    for (dx, tol, end) in [(24.0, 10.0, "seat end"), (21.5, 10.0, "seat end"), (16.5, 3.0, "retainer end"), (15.5, 1.0, "retainer end"), (14.7, 1.0, "retainer end")] {
        let e = errs(rod(dx, tol));
        assert!(has(&e, "mateStretchOffFace", end), "rod at x {dx}, tol {tol}: {e:?}");
    }
    // the same rod well inside both faces, with the same tol: accepted
    assert!(errs(rod(10.0, 10.0)).is_empty());
    assert!(has(&errs(Doc { spring_dx: 200.0, stretch: Some(stretch("F5", r#","tol":20"#)), ..Doc::stand_in() }), "mateStretchOffFace", "seat end"));
    // tol is capped at the free length (25 here): 250, 1e308 and 25.5 are refused, 24 is accepted; -0 reads as 0
    for big in ["250", "1e308", "25.5"] {
        let e = errs(Doc { spring_dx: 200.0, stretch: Some(stretch("F5", &format!(r#","tol":{big}"#))), ..Doc::stand_in() });
        assert!(has(&e, "invalidValue", "free length"), "{big}: {e:?}");
    }
    assert!(errs(Doc { stretch: Some(stretch("F5", r#","tol":24"#)), ..Doc::stand_in() }).is_empty());
    let e = errs(Doc { spring_dy: 11.0, ret_dy: 36.0, stretch: Some(stretch("F5", r#","tol":-0"#)), ..Doc::stand_in() });
    assert!(has(&e, "mateStretchGapTooLarge", "tol 0.0000 mm"), "{e:?}");
    // gaps of 1 and 101 mm, an overlap of 1 mm: refused by default; the 1 mm gaps accepted with tol 1
    for (sdy, rdy, what) in [(11.0, 37.0, "1.0000 mm away"), (11.0, 137.0, "101.0000 mm away"), (9.0, 33.0, "overlaps by 1.0000 mm")] {
        let e = errs(Doc { spring_dy: sdy, ret_dy: rdy, ..Doc::stand_in() });
        assert!(has(&e, "mateStretchGapTooLarge", what), "{what}: {e:?}");
    }
    assert!(errs(Doc { spring_dy: 11.0, ret_dy: 37.0, stretch: Some(stretch("F5", r#","tol":1"#)), ..Doc::stand_in() }).is_empty());
    // the retainer put in place by a mate made after the stretch (at 49, 14 mm above the stand-in, then coincident onto a
    // fixed stop at 35): the gap at the time the stretch is made is refused, with the advice to make it after that mate
    let f = vec![
        ins("F1", &cylp(20.0, 10.0), r#","fixed":true"#),
        ins("F2", &cylp(15.0, 5.0), r#","dy":49"#),
        ins("F3", &cylp(8.0, 25.0), r#","dy":10,"fixed":true"#),
        fixed_at("F9", 3.0, 5.0, 60.0, 30.0),
        stretch("F5", ""),
        mate("F6", "coincident", "F2.C0@F2.1", "F2.C1@F9.1", ""),
    ];
    let e = regen_errors(&f);
    assert!(has(&e, "mateStretchGapTooLarge", "14.0000 mm away") && has(&e, "mateStretchGapTooLarge", "after the mates"), "{e:?}");
    // made after the coincident, the same stretch is fine
    let mut g = f.clone();
    g.swap(4, 5);
    assert!(regen_errors(&g).is_empty(), "{:?}", regen_errors(&g));
}

#[test]
fn poses_the_stretch_cannot_follow_are_refused_with_the_reason() {
    // out of the band: the retainer 6 mm away from the seat needs about 1.23
    let r = run(&Doc { stretch: Some(stretch("F5", r#","maxScale":1.1"#)), ..Doc::coil() }.features());
    let up = 6.0 * slide_axis(&r, "F4").y.signum();
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F4", 1.0)]), pose(&[("F4", up)]), pose(&[("F4", 0.0)])]).unwrap();
    assert!(ps[0].error.is_none() && ps[2].error.is_none(), "{:?} {:?}", ps[0].error, ps[2].error);
    assert_eq!(code(&ps[1]), Some("mateStretchScaleOutOfBand"));
    assert_eq!(ps[1].error.as_ref().unwrap().1.as_deref(), Some("F5"));
    assert!(ps[1].stretch.is_empty() && ps[1].detail.as_deref().is_some_and(|d| d.contains("scale")), "{:?}", ps[1].detail);
    let j = ck_json::to_string(&ps[1].to_json());
    assert!(j.contains(r#""mates":["F5"]"#) && j.contains(r#""detail":"stretch F5"#), "{j}");

    // a driver added after the stretch moves the stand-in: every pose refused, naming it
    let r = run(&Doc { after: vec![mate("F6", "slide", "F2.S.e1@F3.1", "F2.S.e1@F1.1", "")], ..Doc::stand_in() }.features());
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F4", 0.0)]), pose(&[("F6", 2.0)])]).unwrap();
    for p in &ps {
        assert_eq!(code(p), Some("mateStretchPartMoved"));
        assert_eq!(p.mates, ["F5", "F6"]);
    }
    // the stand-in locked to the retainer instead of the head: fine where the retainer is, refused once it moves
    let r = run(&Doc { before: vec![mate("F6", "lock", "F2.C1@F3.1", "F2.C0@F2.1", "")], ..Doc::stand_in() }.features());
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F4", 0.0)]), pose(&[("F4", 2.0)]), pose(&[("F4", 0.0)])]).unwrap();
    assert!(ps[0].error.is_none() && ps[2].error.is_none(), "{:?} {:?}", ps[0].error, ps[2].error);
    assert_eq!(code(&ps[1]), Some("mateStretchPartMoved"));
    assert!(ps[1].mates.contains(&"F6".to_string()) && ps[1].detail.as_deref().is_some_and(|d| d.contains("relative to F1")), "{:?} {:?}", ps[1].mates, ps[1].detail);
    // a closed loop made after the stretch: every pose refused
    let r = run(&Doc {
        before: vec![mate("F6", "lock", "F2.C0@F3.1", "F2.C1@F1.1", "")],
        after: vec![mate("F7", "parallel", "F2.C1@F3.1", "F2.C0@F2.1", "")],
        ..Doc::stand_in()
    }
    .features());
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F4", 0.0)]), pose(&[("F4", 1.0)])]).unwrap();
    for p in &ps {
        assert_eq!(code(p), Some("mateStretchInLoop"), "{:?}", p.detail);
        assert!(p.mates.first().map(String::as_str) == Some("F5") && p.mates.contains(&"F7".to_string()), "{:?}", p.mates);
    }
    // an assembly holding two stretches of one part (which a document cannot make: the second is refused when made) is refused
    // at every pose too
    let mut r = run(&Doc::stand_in().features());
    let mut twin = r.asm.stretches[0].clone();
    twin.id = "F9".into();
    r.asm.stretches.push(twin);
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F4", 0.0)]), pose(&[("F4", 1.0)])]).unwrap();
    for p in &ps {
        assert_eq!(code(p), Some("mateStretchTwice"), "{:?}", p.detail);
        assert_eq!(p.mates, ["F9", "F5"]);
    }
}

fn scale_off(s: &mut Stretched) {
    s.s *= 1.001;
}
fn about_off(s: &mut Stretched) {
    s.about.y += 0.01;
}
fn axis_off(s: &mut Stretched) {
    s.axis = (s.axis + Vec3::new(0.0, 0.0, 0.02)).normalize();
}
fn band_off(s: &mut Stretched) {
    s.s = 50.0;
}

#[test]
fn a_wrong_stretch_is_refused_by_the_check_never_returned() {
    for tilt in [false, true] {
        let r = run(&Doc { tilt, ..Doc::coil() }.features());
        // (at s = 1 a stretch is the identity whatever its axis and centre, so the poses move the retainer)
        let poses: Vec<_> = [3.0, -5.0, 6.5].iter().map(|v| pose(&[("F4", *v)])).collect();
        for hook in [scale_off as fn(&mut Stretched), about_off, axis_off, band_off] {
            set_stretch_test_hook(Some(hook));
            let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
            set_stretch_test_hook(None);
            for p in &ps {
                assert_eq!(code(p), Some("mateStretchCheckFailed"), "{:?}", p.detail);
                assert!(p.stretch.is_empty());
                assert!(!ck_json::to_string(&p.to_json()).contains("\"stretch\""));
            }
        }
        // the same poses without the hook pass
        let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
        assert!(ps.iter().all(|p| p.error.is_none() && p.stretch.len() == 1));
    }
}

#[test]
fn a_stretch_pose_settles_far_under_the_work_budget() {
    // the stretch adds no solver work: the same replies with no budget, the default one and a budget of 1000 units (a third of
    // the smallest default)
    let poses: Vec<_> = [0.0, 3.0, -5.0, 7.5].iter().map(|v| pose(&[("F4", *v)])).collect();
    let r = run(&Doc::coil().features());
    let reply = |b: motion::Budgets| -> String {
        let ps = motion::solve_poses_budget(&r.body, &r.asm, &poses, &motion::ContactOpts::off(), &b).unwrap();
        assert!(ps.iter().all(|p| p.error.is_none() && p.stretch.len() == 1), "{:?}", ps.iter().map(|p| &p.error).collect::<Vec<_>>());
        ps.iter().map(|p| ck_json::to_string(&p.to_json())).collect::<Vec<_>>().join("\n")
    };
    let unlimited = reply(motion::Budgets { pose_work: Some(0), pose_ms: 0.0, request_ms: 0.0 });
    assert_eq!(reply(motion::Budgets::default()), unlimited);
    assert_eq!(reply(motion::Budgets { pose_work: Some(1000), ..motion::Budgets::default() }), unlimited);
}
