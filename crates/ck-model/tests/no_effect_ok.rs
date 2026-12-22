//! `opts.noEffectOk`: a cut whose tool provably does not reach the body keeps the body as a success with the warning
//! `cutNoEffect {unchanged: true, ..}`; without the option (the default) the same cut is the error `cutNoEffect`. The
//! proof comes from the faces' geometry (`ck_ops::separation`), never from the boolean: a tool that really bites, even
//! 2e-5 deep, is not reported unchanged, and an intersect keeps its `intersectNoOverlap`.
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult};
use ck_model::Part;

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

struct Run {
    res: RegenResult,
    volume: f64,
    faces: usize,
}

fn run(features: &str, flag: bool) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts { no_effect_ok: flag, ..RegenOpts::default() }, &mut ex);
    let b = ex.0.body.as_ref().expect("a body");
    Run { res, volume: ck_topo::mass::mass_props(b).volume, faces: b.num_faces() }
}

fn errors(r: &Run) -> Vec<String> {
    r.res.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect()
}

/// The warning `cutNoEffect` of feature `id` that says the body was kept, with its params.
fn kept<'a>(r: &'a Run, id: &str) -> Option<&'a [(String, Json)]> {
    r.res
        .warnings
        .iter()
        .find(|w| w.feature == id && w.error.code == "cutNoEffect" && w.error.params.iter().any(|(k, v)| k == "unchanged" && *v == Json::Bool(true)))
        .map(|w| w.error.params.as_slice())
}

fn num(p: &[(String, Json)], k: &str) -> f64 {
    p.iter().find(|(n, _)| n == k).and_then(|(_, v)| v.as_f64()).unwrap_or(f64::NAN)
}

/// A torus about Z (R 30, r 8) at `c`, and a box cutting down to `gap` above its top (Z = c.z + 8 + gap), the case of the
/// `isect.torus_plane` family of the corpus.
fn torus_and_box(c: [f64; 3], gap: f64) -> String {
    let [x, y, z] = c;
    let bottom = z + 8.0 + gap;
    format!(
        r#"{{"type":"torus","id":"F1","op":"newBody","body":"A","center":[{x},{y},{z}],"axis":[0,0,1],"majorRadius":30,"minorRadius":8}},
{{"type":"box","id":"F2","op":"cut","target":[{{"body":"A"}}],"center":[{x},{y},{}],"size":[92,92,8]}}"#,
        bottom + 4.0
    )
}

const TORUS_VOLUME: f64 = 3840.0 * std::f64::consts::PI * std::f64::consts::PI;

#[test]
fn a_box_clear_of_a_torus_keeps_it_with_the_option_and_is_refused_without() {
    for (c, gap) in [([0.0, 0.0, 0.0], 1e-4), ([0.0, 0.0, 0.0], 2e-5), ([0.0, 0.0, 0.0], 1e-2), ([1e5, -2e5, 5e4], 2e-5), ([1e5, -2e5, 5e4], 1e-2)] {
        let doc = torus_and_box(c, gap);
        let off = run(&doc, false);
        let e = errors(&off);
        assert_eq!(e.len(), 1, "{c:?} {gap}: {e:?}");
        assert!(e[0].starts_with("F2:") && e[0].contains("cutNoEffect"), "{c:?} {gap}: {}", e[0]);
        assert!(kept(&off, "F2").is_none());

        let on = run(&doc, true);
        assert!(errors(&on).is_empty(), "{c:?} {gap}: {:?}", errors(&on));
        let w = kept(&on, "F2").unwrap_or_else(|| panic!("{c:?} {gap}: no kept warning in {:?}", on.res.warnings));
        let clear = num(w, "clearance");
        assert!(clear > 0.0 && clear <= gap * (1.0 + 1e-6), "{c:?} {gap}: clearance {clear}");
        assert!(clear >= 0.5 * gap, "{c:?} {gap}: the proved clearance {clear} is far below the gap");
        assert!((on.volume - TORUS_VOLUME).abs() <= 1e-9 * TORUS_VOLUME, "{c:?} {gap}: volume {}", on.volume);
        assert_eq!(on.faces, off.faces, "{c:?} {gap}: the body changed");
    }
}

/// A unit sphere and a cut whose floor is 5e-7 below its pole (solidcore #1382, `cut_graze_sphere.rs`): below what the
/// boolean resolves, and the cap it could take (at most the depth times the sphere's area) is within the volume tolerance.
#[test]
fn a_graze_below_the_resolution_keeps_the_body_with_the_option() {
    let cap = 5e-7;
    let doc = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"o","x":0,"y":0}},{{"id":"a","x":0,"y":-1}},{{"id":"b","x":0,"y":1}}],"entities":[{{"id":"arc","type":"arc","c":"o","p1":"a","p2":"b"}},{{"id":"ax","type":"line","p1":"b","p2":"a"}}],"constraints":[]}},
{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":{{"sketch":"F1","id":"ax"}},"angle":360}},
{{"type":"plane","id":"F3","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":{}}},
{{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{{"id":"p0","x":-2,"y":-2}},{{"id":"p1","x":2,"y":-2}},{{"id":"p2","x":2,"y":2}},{{"id":"p3","x":-2,"y":2}}],"entities":[{{"id":"e0","type":"line","p1":"p0","p2":"p1"}},{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p0"}}],"constraints":[]}},
{{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":1,"flip":true}}"#,
        1.0 - cap
    );
    let ball = 4.0 / 3.0 * std::f64::consts::PI;
    let off = run(&doc, false);
    let e = errors(&off);
    assert_eq!(e.len(), 1, "{e:?}");
    assert!(e[0].starts_with("F5:") && e[0].contains("cutNoEffect") && e[0].contains("only grazes"), "{}", e[0]);

    let on = run(&doc, true);
    assert!(errors(&on).is_empty(), "{:?}", errors(&on));
    let w = kept(&on, "F5").unwrap_or_else(|| panic!("no kept warning in {:?}", on.res.warnings));
    let depth = num(w, "depth");
    assert!(depth >= cap * (1.0 - 1e-6) && depth <= 1e-5, "depth {depth}");
    let at_most = num(w, "removedAtMost");
    let area = 4.0 * std::f64::consts::PI;
    // the true cap is pi h^2 (1 - h/3), about 8e-13; the bound is the depth times the area
    assert!(at_most >= std::f64::consts::PI * cap * cap && at_most <= 1e-6 * area, "removedAtMost {at_most}");
    assert!((on.volume - ball).abs() < 1e-9, "volume {}", on.volume);
}

/// Two parallel cylinders r 0.05, h 0.2, 0.09998 apart: the tool bites 2e-5 into the body (`contact.cyl_parallel` of the
/// corpus), twice what the boolean resolves. With the option it is still not reported as a cut that left the body as it
/// was: it is cut, or refused as before.
#[test]
fn a_real_bite_of_2e_5_is_never_kept_unchanged() {
    let cyl = |id: &str, x: f64, op: &str| {
        format!(
            r#"{{"type":"plane","id":"P{id}","mode":"frame","origin":[{x},0,0],"xDir":[1,0,0],"yDir":[0,1,0]}},
{{"type":"sketch","id":"S{id}","plane":{{"kind":"feature","id":"P{id}"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":0.05}}],"constraints":[]}},
{{"type":"extrude","id":"{id}","op":"{op}","sketch":"S{id}","end":"blind","depth":0.2{}}}"#,
            if op == "cut" { r#","flip":true"# } else { "" }
        )
    };
    let doc = format!("{},\n{}", cyl("A", 0.0, "add"), cyl("K", 0.09998, "cut"));
    let full = std::f64::consts::PI * 0.05 * 0.05 * 0.2;
    for flag in [false, true] {
        let r = run(&doc, flag);
        assert!(kept(&r, "K").is_none(), "flag {flag}: a 2e-5 bite was reported as removing nothing: {:?}", r.res.warnings);
        if errors(&r).is_empty() {
            // cut: the bite (about 5.3e-9 mm3) is gone
            assert!(full - r.volume > 1e-9, "flag {flag}: built with volume {} (full {full})", r.volume);
        } else {
            assert!(errors(&r)[0].starts_with("K:"), "{:?}", errors(&r));
            assert!((r.volume - full).abs() < 1e-12, "flag {flag}: volume {}", r.volume);
        }
    }
}

/// A torus R 3000, r 800 whose axis leans 1e-8 rad from Z, and a box whose floor is 1e-5 above where the top of an upright
/// torus would be: the lean lifts the top by R x 1e-8 = 3e-5, so the box bites 2e-5. The bound of the support function
/// sideways must not vanish for a direction that close to the axis (it did, with sqrt(1 - nz^2) rounding to 0), or the
/// option keeps the body with a false clearance.
#[test]
fn a_torus_leaning_1e_8_from_the_cut_direction_is_not_kept_with_a_false_clearance() {
    let doc = r#"{"type":"torus","id":"F1","op":"newBody","body":"A","center":[0,0,0],"axis":[0,1e-8,1],"majorRadius":3000,"minorRadius":800},
{"type":"box","id":"F2","op":"cut","target":[{"body":"A"}],"center":[0,0,1200.00001],"size":[9200,9200,800]}"#;
    let on = run(doc, true);
    assert!(kept(&on, "F2").is_none(), "a 2e-5 bite was kept as removing nothing: {:?}", on.res.warnings);
}

/// An intersect whose tool misses the body stays `intersectNoOverlap` with the option: it promises a result that is not the body.
#[test]
fn an_intersect_that_misses_is_refused_with_the_option_too() {
    let doc = r#"{"type":"torus","id":"F1","op":"newBody","body":"A","center":[0,0,0],"axis":[0,0,1],"majorRadius":30,"minorRadius":8},
{"type":"box","id":"F2","op":"intersect","target":[{"body":"A"}],"center":[0,0,12.0001],"size":[92,92,8]}"#;
    for flag in [false, true] {
        let r = run(doc, flag);
        let e = errors(&r);
        assert_eq!(e.len(), 1, "flag {flag}: {e:?}");
        assert!(e[0].starts_with("F2:") && e[0].contains("intersectNoOverlap"), "flag {flag}: {}", e[0]);
        assert!(r.res.warnings.iter().all(|w| w.feature != "F2"), "flag {flag}: {:?}", r.res.warnings);
    }
}

/// A hole drilled beside a block (it misses) is kept the same way; a hole that drills it is cut as always.
#[test]
fn a_hole_beside_the_block_keeps_it_with_the_option() {
    let doc = |x: f64| {
        format!(
            r#"{{"type":"box","id":"F1","op":"newBody","body":"A","center":[0,0,5],"size":[10,10,10]}},
{{"type":"plane","id":"P","mode":"frame","origin":[{x},0,10],"xDir":[1,0,0],"yDir":[0,1,0]}},
{{"type":"sketch","id":"S","plane":{{"kind":"feature","id":"P"}},"points":[{{"id":"h1","x":0,"y":0,"fixed":true}}],"entities":[{{"id":"e1","type":"point","p":"h1"}}],"constraints":[]}},
{{"type":"hole","id":"H","sketch":"S","end":"through","kind":"simple","diameter":2,"tip":false}}"#
        )
    };
    let miss = doc(20.0);
    let off = run(&miss, false);
    let e = errors(&off);
    assert_eq!(e.len(), 1, "{e:?}");
    assert!(e[0].starts_with("H:") && e[0].contains("cutNoEffect"), "{}", e[0]);
    let on = run(&miss, true);
    assert!(errors(&on).is_empty(), "{:?}", errors(&on));
    let w = kept(&on, "H").unwrap_or_else(|| panic!("no kept warning in {:?}", on.res.warnings));
    assert!(num(w, "clearance") > 13.9, "{w:?}");
    assert!((on.volume - 1000.0).abs() < 1e-9, "volume {}", on.volume);

    let hit = run(&doc(0.0), true);
    assert!(errors(&hit).is_empty(), "{:?}", errors(&hit));
    assert!(kept(&hit, "H").is_none());
    assert!((hit.volume - (1000.0 - std::f64::consts::PI * 10.0)).abs() < 1e-6, "volume {}", hit.volume);
}

/// The option changes nothing for a cut that removes material, nor for any document without such a cut.
#[test]
fn a_cut_that_bites_is_the_same_with_and_without_the_option() {
    let doc = torus_and_box([0.0, 0.0, 0.0], -2.0);
    let (off, on) = (run(&doc, false), run(&doc, true));
    assert!(errors(&off).is_empty() && errors(&on).is_empty(), "{:?} {:?}", errors(&off), errors(&on));
    assert_eq!(off.res.to_json(), on.res.to_json());
    assert!(on.volume < TORUS_VOLUME - 1.0);
}
