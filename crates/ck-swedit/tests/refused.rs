//! A blend refused once in a reading is refused again without being tried, when it is the same blend on the same body.

use ck_json::Json;
use ck_swedit::refused::given;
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
