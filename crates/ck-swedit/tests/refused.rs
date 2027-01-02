//! A blend refused once in a reading is refused again without being tried, when it is the same blend on the same body.

use ck_json::Json;
use ck_swedit::refused::{given, set_blend_work};
use ck_swedit::session::{pooled, Session};

/// A 20 x 20 x 10 block (its extrude called `name`, which changes no geometry) with the upright edge at the origin
/// rounded by `r`, and a hole after it when `more`.
fn list(name: &str, w: f64, r: f64, more: bool) -> Vec<Json> {
    let rect = |id: &str, a: f64, b: f64| {
        format!(
            r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{a},"y":{a}}},{{"id":"p2","x":{b},"y":{a}}},{{"id":"p3","x":{b},"y":{b}}},{{"id":"p4","x":{a},"y":{b}}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
        )
    };
    let mut src = format!(
        r#"[{},{{"type":"extrude","id":"F2","name":"{name}","op":"add","sketch":"F1","end":"blind","depth":10}},{{"type":"fillet","id":"F3","edges":[{{"faces":["F2.S.e1","F2.S.e4"],"at":[0,0,5]}}],"radius":{r}}}"#,
        rect("F1", 0.0, w)
    );
    if more {
        src += &format!(r#",{},{{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":4,"flip":true}}"#, rect("F4", 8.0, 12.0));
    }
    let Json::Arr(fs) = ck_json::parse(&(src + "]")).unwrap() else { panic!("array expected") };
    fs
}

fn errors(feats: &[Json]) -> Vec<String> {
    let mut s = Session::new();
    s.rebuild(feats).unwrap();
    s.error_details()
}

#[test]
fn the_same_blend_on_the_same_body_is_refused_at_once() {
    assert_eq!(errors(&list("Block", 20.0, 2.0, true)), Vec::<String>::new(), "a round that fits is built");
    let plain = errors(&list("Block", 20.0, 45.0, true));
    assert!(plain.len() == 1 && plain[0].starts_with("F3"), "{plain:?}");
    assert_eq!(given(), 0, "nothing is kept outside a reading");
    pooled(|| {
        assert_eq!(errors(&list("Block", 20.0, 45.0, true)), plain);
        assert_eq!(given(), 0, "the first time it is tried");
        // (another list of features up to the blend, the same body: not a run the pool can go on from)
        assert_eq!(errors(&list("Boss", 20.0, 45.0, true)), plain);
        assert_eq!(given(), 1);
        // another radius, another body, another list around it: tried
        assert_eq!(errors(&list("Block 2", 20.0, 46.0, true)).len(), 1);
        assert_eq!(errors(&list("Block 3", 20.5, 45.0, true)).len(), 1);
        assert_eq!(errors(&list("Block 4", 20.0, 45.0, false)).len(), 1);
        assert_eq!(given(), 1);
        // the entity of a side face the blend does not list called otherwise: the same body to it; of one it lists: tried
        let renamed = |from: &str, to: &str| -> Vec<Json> {
            let src = ck_json::to_string(&Json::Arr(list("Block 6", 20.0, 45.0, true)));
            let Json::Arr(fs) = ck_json::parse(&src.replace(from, to)).unwrap() else { panic!("array expected") };
            fs
        };
        assert_eq!(errors(&renamed("\"id\":\"e2\"", "\"id\":\"line2\"")).len(), 1);
        assert_eq!(given(), 2);
        assert_eq!(errors(&renamed("e1\"", "line1\"")).len(), 1);
        assert_eq!(given(), 2);
        // a round that fits on the same body is built
        assert!(errors(&list("Block 5", 20.0, 2.0, true)).is_empty());
        assert_eq!(given(), 2);
    });
    pooled(|| assert_eq!(errors(&list("Boss", 20.0, 45.0, true)), plain));
    assert_eq!(given(), 2, "a new reading starts with nothing");
}

#[test]
fn a_blend_that_takes_too_much_work_is_given_up_while_a_history_is_read() {
    let part = list("Block", 20.0, 2.0, true);
    let usual = set_blend_work(1);
    assert!(errors(&part).is_empty(), "no limit outside a reading");
    pooled(|| {
        let e = errors(&part);
        assert!(e.len() == 1 && e[0].starts_with("F3") && e[0].contains("work limit"), "{e:?}");
        assert_eq!(given(), 0);
        assert_eq!(errors(&list("Boss", 20.0, 2.0, true)), e);
        assert_eq!(given(), 1, "the same refusal, without the work");
    });
    set_blend_work(usual);
    pooled(|| assert!(errors(&part).is_empty(), "the usual limit is far above what a round that builds needs"));
}

/// Three rounds at one corner, each a feature of its own, are built again as one at the last of them. With any limit the
/// reading gives that part or says that a round was given up: not the rounds built one by one, which leave a step there.
#[test]
fn a_run_of_rounds_cut_short_while_it_is_built_again_is_refused() {
    let mut part = list("Block", 20.0, 2.0, false);
    let cap = {
        let (b, _) = Session::new().rebuild(&part).unwrap();
        let b = b.unwrap();
        let top = b.face_ids().filter(|&f| b.face_id_str(f).starts_with("F2.C")).map(|f| b.face_id_str(f)).collect::<Vec<_>>();
        assert_eq!(top.len(), 2, "{top:?}");
        top[1].clone()
    };
    for (id, side) in [("F4", "F2.S.e1"), ("F5", "F2.S.e4")] {
        part.push(ck_json::parse(&format!(r#"{{"type":"fillet","id":"{id}","edges":[{{"faces":["{side}","{cap}"]}}],"radius":2}}"#)).unwrap());
    }
    let read = |limit: u64| {
        let usual = set_blend_work(limit);
        let out = pooled(|| {
            let mut s = Session::new();
            let (b, _) = s.rebuild(&part).unwrap();
            (s.error_details(), b.map_or(0.0, |b| ck_topo::mass::mass_props(&b).volume))
        });
        set_blend_work(usual);
        out
    };
    let (e, whole) = read(1 << 40);
    assert!(e.is_empty(), "{e:?}");
    let (mut given_up, mut built) = (0, 0);
    let mut limit = 200;
    while limit < 400_000 {
        let (e, v) = read(limit);
        if e.is_empty() {
            built += 1;
            assert!((v - whole).abs() < 1e-6 * whole, "limit {limit}: {v} without an error, {whole} without a limit");
        } else {
            given_up += 1;
            assert!(e.iter().all(|x| x.contains("work limit")), "limit {limit}: {e:?}");
        }
        limit += limit / 8;
    }
    assert!(given_up > 0 && built > 0, "{given_up} given up, {built} built");
}

/// A round that comes back built although the work ran out on the way (what came after the cut may be something else than what
/// was asked for) is refused, and leaves the body as it was.
#[test]
fn a_blend_that_ran_out_of_work_is_refused_whatever_it_gives_back() {
    use ck_model::regen::{self, FeatureError, FeatureExec, RegenOpts, RegenState};
    use ck_model::{features::Brep, Feature, Part};
    struct Exec(Brep, u64);
    impl FeatureExec for Exec {
        fn face_count(&self) -> Option<usize> {
            self.0.face_count()
        }
        fn face_frame(&mut self, s: &RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
            self.0.face_frame(s, face)
        }
        fn exec(&mut self, s: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
            let more = self.1;
            ck_swedit::refused::exec(&mut self.0, s, f, |br, s, f| {
                let r = br.exec(s, f);
                if f.type_name == "fillet" {
                    assert!(r.is_ok());
                    ck_core::budget::tick(more);
                }
                r
            })
        }
    }
    let feats: Vec<String> = list("Block", 20.0, 2.0, false).iter().map(|f| f.to_string()).collect();
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","))).unwrap();
    let read = |more: u64| {
        let mut ex = Exec(Brep::new(), more);
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        (res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect::<Vec<_>>(), ck_topo::mass::mass_props(ex.0.body.as_ref().unwrap()).volume)
    };
    let (e, v) = read(0);
    assert!(e.is_empty() && v < 3999.0, "{e:?} {v}");
    let (e, v) = read(ck_swedit::refused::BLEND_WORK);
    assert!(e.len() == 1 && e[0].starts_with("F3") && e[0].contains("work limit"), "{e:?}");
    assert!((v - 4000.0).abs() < 1e-9, "the block as it was: {v}");
}
