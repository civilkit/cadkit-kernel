//! `skip` on `lpattern`, `cpattern` and `curvepattern`: the listed copies are not made, the kept copies keep their
//! numbers (face names `@<pattern>.<k>`) and their places, the seed and bad lists are refused with `invalidValue`
//! (`field: "skip"`), and skipping every copy leaves the seed alone. Volumes are closed form (through holes of
//! diameter 4 in a 100 x 100 x 10 plate).
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts, RegenResult};
use ck_model::Part;
use std::collections::BTreeMap;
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

/// 100 x 100 x 10 plate (z 0..10), one through hole of diameter 4 at (hx, hy), then `tail`.
fn plate_at(hx: f64, hy: f64, tail: &str) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
  {{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[
     {{"id":"p1","x":0,"y":0}},{{"id":"p2","x":100,"y":0}},{{"id":"p3","x":100,"y":100}},{{"id":"p4","x":0,"y":100}}],
   "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},
     {{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
  {{"type":"extrude","id":"E2","op":"add","sketch":"S1","end":"blind","depth":10}},
  {{"type":"plane","id":"P3","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":10,"name":"top"}},
  {{"type":"sketch","id":"S4","plane":{{"kind":"feature","id":"P3"}},"points":[{{"id":"p1","x":{hx},"y":{hy}}}],
   "entities":[{{"type":"point","id":"e1","p":"p1"}}],"constraints":[]}},
  {{"type":"hole","id":"H5","sketch":"S4","kind":"simple","diameter":4,"end":"through"}}{tail}
 ]}}"#
    )
}
fn plate(tail: &str) -> String {
    plate_at(10.0, 10.0, tail)
}

const HOLE: f64 = PI * 4.0 * 10.0;
fn vol(holes: usize) -> f64 {
    100.0 * 100.0 * 10.0 - holes as f64 * HOLE
}

struct Run {
    res: RegenResult,
    body: ck_topo::body::Body,
}
impl Run {
    fn errors(&self) -> Vec<String> {
        self.res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    fn warnings(&self) -> Vec<String> {
        self.res.warnings.iter().map(|w| format!("{}:{}", w.feature, w.error.describe())).collect()
    }
    fn error(&self, code: &str) -> Option<&regen::FeatureError> {
        self.res.errors.iter().find(|w| w.error.code == code).map(|w| &w.error)
    }
    fn warning(&self, code: &str) -> Option<&regen::FeatureError> {
        self.res.warnings.iter().find(|w| w.error.code == code).map(|w| &w.error)
    }
    fn volume(&self) -> f64 {
        ck_topo::mass::mass_props(&self.body).volume
    }
    /// Every face id of the body, sorted.
    fn names(&self) -> Vec<String> {
        let mut v: Vec<String> = self.body.face_ids().map(|f| self.body.face(f).name.id()).collect();
        v.sort();
        v
    }
    /// The hole walls by the copy number of pattern `pat` their name carries (0: the seed, no `@<pat>.` in the
    /// name), each with its centre (x, y). A copy number seen at two places fails the test.
    fn copies(&self, pat: &str) -> BTreeMap<usize, (f64, f64)> {
        let mut out = BTreeMap::new();
        for f in self.body.face_ids() {
            let face = self.body.face(f);
            let Surface::Cylinder { frame, r } = &face.surface else { continue };
            if (*r - 2.0).abs() > 1e-9 {
                continue;
            }
            let pre = format!("@{pat}.");
            let k = face.name.suffix.split('@').skip(1).find_map(|t| t.strip_prefix(&pre[1..]).and_then(|r| r.parse::<usize>().ok())).unwrap_or(0);
            let c = (round(frame.o.x), round(frame.o.y));
            if let Some(old) = out.insert(k, c) {
                assert_eq!(old, c, "copy {k} of {pat} at two places");
            }
        }
        out
    }
}
fn round(x: f64) -> f64 {
    let r = (x * 1e6).round() / 1e6;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}

fn run(src: &str) -> Run {
    let part = Part::parse(src).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { res, body: ex.0.body.clone().expect("body") }
}

fn param<'a>(e: &'a regen::FeatureError, k: &str) -> Option<&'a Json> {
    e.params.iter().find(|p| p.0 == k).map(|p| &p.1)
}

fn clean(r: &Run) {
    assert!(r.errors().is_empty() && r.warnings().is_empty(), "{:?} {:?}", r.errors(), r.warnings());
}

/// `with` is `without` less the copies in `skip`: the kept copies have the same numbers at the same places, and every
/// face name of `with` is a face name of `without` (none renamed).
fn same_but_skipped(with: &Run, without: &Run, pat: &str, skip: &[usize]) {
    let mut want = without.copies(pat);
    for k in skip {
        assert!(want.remove(k).is_some(), "copy {k} is not made without skip");
    }
    assert_eq!(with.copies(pat), want);
    let all = without.names();
    for n in with.names() {
        assert!(all.contains(&n), "face {n} is not a face of the pattern without skip");
    }
    for k in skip {
        let tag = format!("@{pat}.{k}");
        let tok = format!("{pat}.{k}");
        assert!(!with.names().iter().any(|n| n.split('@').skip(1).any(|t| t == tok)), "a face of the skipped copy {tag}");
    }
    assert!((with.volume() - vol(without.copies(pat).len() - skip.len())).abs() < 1e-6, "volume {}", with.volume());
}

fn lp(extra: &str) -> String {
    format!(r#",{{"type":"lpattern","id":"L6","seeds":["H5"],"dir":{{"kind":"axis","axis":"x"}}{extra}}}"#)
}

// ---------- lpattern ----------

#[test]
fn lpattern_leaves_out_the_listed_copies() {
    let base = run(&plate(&lp(r#","spacing":15,"count":5"#)));
    clean(&base);
    assert_eq!(base.copies("L6").len(), 5);
    let r = run(&plate(&lp(r#","spacing":15,"count":5,"skip":[2]"#)));
    clean(&r);
    same_but_skipped(&r, &base, "L6", &[2]);
    // copy 3 keeps its number and its place: 3 x 15 from the seed
    assert_eq!(r.copies("L6")[&3], (55.0, 10.0));
    assert!(!r.copies("L6").contains_key(&2));
    // the order of the list does not matter
    let r = run(&plate(&lp(r#","spacing":15,"count":5,"skip":[4,1]"#)));
    clean(&r);
    same_but_skipped(&r, &base, "L6", &[1, 4]);
}

#[test]
fn lpattern_grid_numbers_cells_row_by_row() {
    // 3 x 2 grid: cell (i, j) is copy j * 3 + i; copy 4 is (1, 1) at (25, 30)
    let grid = r#","spacing":15,"count":3,"dir2":{"kind":"axis","axis":"y"},"spacing2":20,"count2":2"#;
    let base = run(&plate(&lp(grid)));
    clean(&base);
    assert_eq!(base.copies("L6")[&4], (25.0, 30.0));
    let r = run(&plate(&lp(&format!(r#"{grid},"skip":[4]"#))));
    clean(&r);
    same_but_skipped(&r, &base, "L6", &[4]);
    // the last copy of the grid is 5; 6 is past it
    let r = run(&plate(&lp(&format!(r#"{grid},"skip":[6]"#))));
    let e = r.error("invalidValue").expect("refused");
    assert_eq!(param(e, "allowed").map(|a| a.to_string()).as_deref(), Some("[1,5]"));
}

#[test]
fn lpattern_extent_and_to_object_keep_their_spacing() {
    // extent spreads count copies over the extent whether or not some are left out
    let base = run(&plate(&lp(r#","distanceType":"extent","extent":80,"count":5"#)));
    let r = run(&plate(&lp(r#","distanceType":"extent","extent":80,"count":5,"skip":[3]"#)));
    clean(&r);
    same_but_skipped(&r, &base, "L6", &[3]);
    assert_eq!(r.copies("L6")[&4], (90.0, 10.0));
    // to object: the last copy still reaches the plane at x = 80 when a middle copy is left out
    let plane = r#",{"type":"plane","id":"P9","mode":"offset","base":{"kind":"std","id":"right"},"offset":80}"#;
    let to = r#","count":3,"distanceType":"toObject","to":{"kind":"feature","id":"P9"}"#;
    let base = run(&plate(&format!("{plane}{}", lp(to))));
    clean(&base);
    assert_eq!(base.copies("L6")[&2], (80.0, 10.0));
    let r = run(&plate(&format!("{plane}{}", lp(&format!(r#"{to},"skip":[1]"#)))));
    clean(&r);
    same_but_skipped(&r, &base, "L6", &[1]);
}

// ---------- cpattern ----------

fn cp(extra: &str) -> String {
    format!(r#",{{"type":"cpattern","id":"R6","seeds":["H5"],"axis":{{"kind":"axis","point":[50,50,0],"dir":[0,0,1]}}{extra}}}"#)
}

#[test]
fn cpattern_leaves_out_the_listed_copies() {
    let base = run(&plate_at(80.0, 50.0, &cp(r#","count":6,"angle":360"#)));
    clean(&base);
    assert_eq!(base.copies("R6").len(), 6);
    assert!((base.volume() - vol(6)).abs() < 1e-6);
    let r = run(&plate_at(80.0, 50.0, &cp(r#","count":6,"angle":360,"skip":[1,4]"#)));
    clean(&r);
    same_but_skipped(&r, &base, "R6", &[1, 4]);
    // copy 3 is half a turn round: (20, 50)
    assert_eq!(r.copies("R6")[&3], (20.0, 50.0));
    // not equal: the step is the angle, numbering unchanged
    let base = run(&plate_at(80.0, 50.0, &cp(r#","count":4,"angle":30,"equal":false"#)));
    let r = run(&plate_at(80.0, 50.0, &cp(r#","count":4,"angle":30,"equal":false,"skip":[2]"#)));
    clean(&r);
    same_but_skipped(&r, &base, "R6", &[2]);
}

// ---------- curvepattern ----------

fn line_path(extra: &str) -> String {
    format!(
        r#",
  {{"type":"sketch","id":"S8","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"a","x":10,"y":10}},{{"id":"b","x":90,"y":10}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}}],"constraints":[]}},
  {{"type":"curvepattern","id":"C9","seeds":["H5"],"path":{{"kind":"sketch","id":"S8"}}{extra}}}"#
    )
}

fn arc_path(extra: &str) -> String {
    // arc of radius 40 about (50, 50) from (50, 10) anticlockwise to (50, 90)
    format!(
        r#",
  {{"type":"sketch","id":"S8","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c","x":50,"y":50}},{{"id":"a","x":50,"y":10}},{{"id":"b","x":50,"y":90}}],"entities":[{{"type":"arc","id":"e1","c":"c","p1":"a","p2":"b"}}],"constraints":[]}},
  {{"type":"curvepattern","id":"C9","seeds":["H5"],"path":{{"kind":"sketch","id":"S8"}}{extra}}}"#
    )
}

#[test]
fn curvepattern_leaves_out_the_listed_copies() {
    let base = run(&plate(&line_path(r#","count":5,"spacing":20"#)));
    clean(&base);
    let r = run(&plate(&line_path(r#","count":5,"spacing":20,"skip":[4]"#)));
    clean(&r);
    same_but_skipped(&r, &base, "C9", &[4]);
    assert_eq!(r.copies("C9")[&3], (70.0, 10.0));
    // follow the path: the kept copies are turned as before
    let x = r#","count":3,"distanceType":"extent","extent":125.66370614359172,"orientation":"tangent""#;
    let base = run(&plate_at(50.0, 20.0, &arc_path(x)));
    clean(&base);
    assert_eq!(base.copies("C9")[&2], (50.0, 80.0));
    let r = run(&plate_at(50.0, 20.0, &arc_path(&format!(r#"{x},"skip":[1]"#))));
    clean(&r);
    same_but_skipped(&r, &base, "C9", &[1]);
}

// ---------- every copy left out, empty list ----------

#[test]
fn skipping_every_copy_leaves_the_seed() {
    let r = run(&plate(&lp(r#","spacing":15,"count":3,"skip":[1,2]"#)));
    clean(&r);
    assert_eq!(r.copies("L6").keys().copied().collect::<Vec<_>>(), vec![0]);
    assert!((r.volume() - vol(1)).abs() < 1e-6);
    // the pattern is still a seed: a pattern of it copies the seed alone
    let r = run(&plate(&format!(
        r#"{},{{"type":"lpattern","id":"L7","seeds":["L6"],"dir":{{"kind":"axis","axis":"y"}},"spacing":20,"count":3}}"#,
        lp(r#","spacing":15,"count":3,"skip":[1,2]"#)
    )));
    clean(&r);
    assert_eq!(r.copies("L7").values().copied().collect::<Vec<_>>(), vec![(10.0, 10.0), (10.0, 30.0), (10.0, 50.0)]);
    assert!((r.volume() - vol(3)).abs() < 1e-6);
    for (kind, src) in [
        ("cpattern", plate_at(80.0, 50.0, &cp(r#","count":3,"angle":360,"skip":[1,2]"#))),
        ("curvepattern", plate(&line_path(r#","count":3,"spacing":20,"skip":[2,1]"#))),
    ] {
        let r = run(&src);
        clean(&r);
        assert!((r.volume() - vol(1)).abs() < 1e-6, "{kind}: {}", r.volume());
    }
}

#[test]
fn an_empty_or_absent_list_changes_nothing() {
    for (pat, a, b) in [
        ("L6", plate(&lp(r#","spacing":15,"count":4"#)), plate(&lp(r#","spacing":15,"count":4,"skip":[]"#))),
        ("R6", plate_at(80.0, 50.0, &cp(r#","count":5"#)), plate_at(80.0, 50.0, &cp(r#","count":5,"skip":null"#))),
        ("C9", plate(&line_path(r#","count":4,"spacing":20"#)), plate(&line_path(r#","count":4,"spacing":20,"skip":[]"#))),
    ] {
        let (a, b) = (run(&a), run(&b));
        clean(&a);
        clean(&b);
        assert_eq!(a.names(), b.names(), "{pat}");
        assert_eq!(a.copies(pat), b.copies(pat), "{pat}");
        assert_eq!(a.volume(), b.volume(), "{pat}");
        assert_eq!(a.body.num_faces(), b.body.num_faces(), "{pat}");
    }
}

// ---------- warnings ----------

#[test]
fn copies_no_effect_ignores_skipped_copies() {
    // reversed: both copies go off the plate; leave copy 1 out and only copy 2 is reported
    let r = run(&plate(&lp(r#","spacing":15,"count":3,"reverse":true,"skip":[1]"#)));
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    let w = r.warning("patternCopiesNoEffect").expect("warning");
    assert_eq!(param(w, "copies").map(|a| a.to_string()).as_deref(), Some("[2]"));
    assert_eq!(param(w, "of").and_then(|v| v.as_f64()), Some(1.0));
    // the copy that misses left out: no warning at all
    let r = run(&plate(&lp(r#","spacing":45,"count":3,"skip":[2]"#)));
    clean(&r);
    assert!((r.volume() - vol(2)).abs() < 1e-6);
}

// ---------- refusals ----------

fn refused(src: &str, detail: &str, allowed: Option<&str>) {
    let r = run(src);
    let e = r.error("invalidValue").unwrap_or_else(|| panic!("not refused: {:?}", r.errors()));
    assert_eq!(param(e, "field").and_then(|v| v.as_str()), Some("skip"));
    let d = param(e, "detail").and_then(|v| v.as_str()).unwrap_or("");
    assert!(d.contains(detail), "detail {d:?} lacks {detail:?}");
    assert_eq!(param(e, "allowed").map(|a| a.to_string()).as_deref(), allowed);
    // the pattern made nothing: only the seed hole
    assert!((r.volume() - vol(1)).abs() < 1e-6, "{}", r.volume());
    // the wire message: the registry row for the case, with the field to focus
    let wire = ck_model::messages::wire_params(e, ck_model::messages::Sev::Error);
    let get = |k: &str| wire.iter().find(|p| p.0 == k).map(|p| p.1.clone());
    let cause = get("cause").and_then(|c| c.as_str().map(String::from)).unwrap_or_default();
    let action = get("action").and_then(|c| c.as_str().map(String::from)).unwrap_or_default();
    assert!(cause.contains("leave out") || cause.contains("copies to leave out"), "cause {cause:?}");
    assert!(!cause.contains("skip") && !action.contains("skip"), "{cause} / {action}");
    if let Some(a) = allowed {
        if detail.contains("no copy numbered") {
            let last = a.trim_matches(['[', ']']).split(',').nth(1).unwrap();
            assert!(action.contains(&format!("1 to {last}")), "action {action:?}");
        }
    }
    assert_eq!(get("fields").map(|f| f.to_string()).filter(|f| f.contains("skip")).is_some(), true);
}

#[test]
fn bad_lists_are_refused() {
    refused(&plate(&lp(r#","spacing":15,"count":5,"skip":[0]"#)), "is the seed itself", Some("[1,4]"));
    refused(&plate(&lp(r#","spacing":15,"count":5,"skip":[5]"#)), "no copy numbered 5", Some("[1,4]"));
    refused(&plate(&lp(r#","spacing":15,"count":5,"skip":[-1]"#)), "no copy numbered -1", Some("[1,4]"));
    refused(&plate(&lp(r#","spacing":15,"count":5,"skip":[2,3,2]"#)), "listed twice in skip", Some("[1,4]"));
    refused(&plate(&lp(r#","spacing":15,"count":5,"skip":[1.5]"#)), "whole copy number", Some("[1,4]"));
    refused(&plate(&lp(r#","spacing":15,"count":5,"skip":["2"]"#)), "whole copy number", Some("[1,4]"));
    refused(&plate(&lp(r#","spacing":15,"count":5,"skip":2"#)), "whole copy number", Some("[1,4]"));
    refused(&plate(&lp(r#","spacing":15,"count":1,"skip":[1]"#)), "makes no copies", None);
    refused(&plate_at(80.0, 50.0, &cp(r#","count":6,"skip":[0,1]"#)), "is the seed itself", Some("[1,5]"));
    refused(&plate_at(80.0, 50.0, &cp(r#","count":6,"skip":[6]"#)), "no copy numbered 6", Some("[1,5]"));
    refused(&plate(&line_path(r#","count":4,"spacing":20,"skip":[0]"#)), "is the seed itself", Some("[1,3]"));
    refused(&plate(&line_path(r#","count":4,"spacing":20,"skip":[3,3]"#)), "listed twice", Some("[1,3]"));
}

#[test]
fn the_skip_field_round_trips() {
    let src = plate(&lp(r#","spacing":15,"count":5,"skip":[3,1]"#));
    let part = Part::parse(&src).unwrap();
    let f = part.features.iter().find(|f| f.id == "L6").unwrap();
    assert_eq!(f.raw.get("skip"), Some(&Json::Arr(vec![Json::Num(3.0), Json::Num(1.0)])));
}
