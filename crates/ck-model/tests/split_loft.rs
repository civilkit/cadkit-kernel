//! `split` of a lofted body (an egg lofted through circles, the seam of every section on the split plane at offset 0):
//! the half whose only vertices lie on the cut face was not told apart from the other one, so `keep: below | above`
//! failed with `missingReference` at the plane heights 0, 0.001 and -5, while 12 worked.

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
    body: Option<ck_topo::body::Body>,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    fn volume(&self) -> f64 {
        self.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume)
    }
    fn bbox(&self) -> (ck_core::linalg::Vec3, ck_core::linalg::Vec3) {
        let (lo, hi, _) = ck_ops::agent::exact_bbox(self.body.as_ref().unwrap(), false);
        (lo, hi)
    }
}

/// An egg along the front plane's normal: circles of radius 10, 18, 22, 18, 8 at offsets 0 .. 70.
fn egg() -> String {
    let st = [(0.0, 10.0), (15.0, 18.0), (35.0, 22.0), (55.0, 18.0), (70.0, 8.0)];
    let mut out = vec![];
    let mut sk = vec![];
    for (i, &(d, r)) in st.iter().enumerate() {
        out.push(format!(r#"{{"type":"plane","id":"P{i}","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":{d}}}"#));
        out.push(format!(
            r#"{{"type":"sketch","id":"S{i}","plane":{{"kind":"feature","id":"P{i}"}},"constraints":[],"points":[{{"id":"c","x":0,"y":0}}],
               "entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}]}}"#
        ));
        sk.push(format!(r#""S{i}""#));
    }
    out.push(format!(r#"{{"type":"loft","id":"L1","op":"add","sketches":[{}]}}"#, sk.join(",")));
    out.join(",")
}

fn run(extra: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}{extra}]}}"#, egg());
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { res, body: ex.0.body.clone() }
}

fn split(offset: f64, keep: &str) -> Run {
    run(&format!(r#",{{"type":"split","id":"SP","plane":{{"kind":"std","id":"top"}},"offset":{offset},"keep":"{keep}"}}"#))
}

#[test]
fn split_keeps_either_half_of_a_lofted_egg_at_any_height() {
    let whole = run("");
    assert!(whole.errors().is_empty(), "{:?}", whole.errors());
    let v = whole.volume();
    let (lo, hi) = whole.bbox();
    let n = ck_model::StdPlane::Top.frame().z;
    let comp = |p: ck_core::linalg::Vec3| p.dot(n);
    eprintln!("egg volume {v:.3}, top-plane normal {n:?}, extent {:.3} .. {:.3}", comp(lo), comp(hi));
    for off in [0.0, 0.001, -5.0, 12.0] {
        let below = split(off, "below");
        let above = split(off, "above");
        let both = split(off, "both");
        for (r, what) in [(&below, "below"), (&above, "above"), (&both, "both")] {
            assert!(r.errors().is_empty(), "offset {off} keep {what}: {:?}", r.errors());
            let issues = ck_check::validate(r.body.as_ref().unwrap(), 1e-6);
            assert!(issues.is_empty(), "offset {off} keep {what}: {:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>());
        }
        assert_eq!(both.body.as_ref().unwrap().num_lumps(), 2);
        let (vb, va) = (below.volume(), above.volume());
        if off.abs() >= 1.0 {
            assert_eq!(vb > va, off > 0.0, "offset {off}: below {vb}, above {va}");
        }
        assert!(((vb + va) - v).abs() < 1e-3 * v, "offset {off}: {vb} + {va} != {v}");
        // the kept half lies on its own side of the plane (the box of a free-form face may be a little larger than the face)
        assert!(comp(below.bbox().1) <= off + 0.05, "offset {off}: the below half reaches {}", comp(below.bbox().1));
        assert!(comp(above.bbox().0) >= off - 0.05, "offset {off}: the above half reaches {}", comp(above.bbox().0));
    }
}
