//! Every refusal of `extend` says what about the picked edge or its sheet stands in the way (kernel #71): each open edge of
//! a range of sheets is extended in turn, and what is refused must not fall back on the general text. Nothing changes then.
use ck_model::features::Brep;
use ck_model::messages::{wire_params, Sev};
use ck_model::regen::{self, FeatureError, RegenOpts, RegenResult};
use ck_model::Part;
use ck_topo::body::Body;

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

fn run(features: &str) -> (RegenResult, Vec<(String, Body)>) {
    let part = Part::from_json(&ck_json::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#)).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (r, ex.0.surfs.iter().map(|(id, b)| (id.clone(), (*b).clone())).collect())
}

fn sheet(s: &[(String, Body)], id: &str) -> Body {
    s.iter().find(|x| x.0 == id).unwrap_or_else(|| panic!("no sheet {id}")).1.clone()
}

fn sketch(points: &str, entities: &str) -> String {
    format!(r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{points}],"entities":[{entities}],"constraints":[]}}"#)
}

/// Extend each open edge of the sheet `W` in turn (`more`: the extent); the causes of the refusals, and how many edges grew.
fn extend_each(features: &str, more: &str) -> (Vec<String>, usize) {
    let (r, s) = run(features);
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let w = sheet(&s, "W");
    let area = |b: &Body| ck_topo::mass::mass_props(b).area;
    let (mut causes, mut grown) = (vec![], 0);
    for e in w.edge_ids().filter(|&e| w.edge_coedges(e).len() == 1) {
        let ed = w.edge(e);
        let p = ed.curve.eval((ed.t0 + ed.t1) * 0.5);
        let face = w.face_id_str(w.edge_faces(e)[0]);
        let (r, s) = run(&format!(r#"{features},{{"type":"extend","id":"X","edges":[{{"faces":["{face}"],"at":[{},{},{}]}}],{more}}}"#, p.x, p.y, p.z));
        match r.errors.first() {
            None => {
                grown += 1;
                assert!(area(&sheet(&s, "X")) > area(&w));
            }
            Some(err) => {
                assert_eq!(err.error.code, "extendUnsupported", "{}", err.error.describe());
                assert!((area(&sheet(&s, "W")) - area(&w)).abs() < 1e-9, "a refused extend changed the sheet");
                let p = wire_params(&err.error, Sev::Error);
                let text = |k: &str| p.iter().find(|(n, _)| n == k).and_then(|(_, v)| v.as_str()).unwrap_or("").to_string();
                assert!(!text("cause").is_empty() && !text("action").is_empty(), "no text: {}", err.error.describe());
                assert!(!text("cause").starts_with("This edge can't be extended"), "only the general text for: {}", err.error.describe());
                if !causes.contains(&text("cause")) {
                    causes.push(text("cause"));
                }
            }
        }
    }
    (causes, grown)
}

const BY_3: &str = r#""distance":3"#;

fn extruded(points: &str, entities: &str) -> String {
    format!(r#"{},{{"type":"surfaceExtrude","id":"W","sketch":"S1","end":"blind","depth":5}}"#, sketch(points, entities))
}

#[test]
fn a_joined_sheet_says_which_rule_it_breaks() {
    // a flat leg that runs on into an arc: no edge of it extends, for the arc's sake
    let bent = extruded(
        r#"{"id":"a","x":-10,"y":0},{"id":"b","x":0,"y":0},{"id":"c","x":0,"y":6},{"id":"d","x":6,"y":6}"#,
        r#"{"id":"e1","type":"line","p1":"a","p2":"b"},{"id":"e2","type":"arc","c":"c","p1":"b","p2":"d"}"#,
    );
    let (causes, grown) = extend_each(&bent, BY_3);
    assert!(grown == 0 && causes.len() == 1 && causes[0].contains("all its faces are flat"), "{grown} {causes:?}");
    // an L: its two open ends grow, the rims along the fold do not
    let l = extruded(
        r#"{"id":"a","x":10,"y":0},{"id":"b","x":0,"y":0},{"id":"c","x":0,"y":8}"#,
        r#"{"id":"e1","type":"line","p1":"a","p2":"b"},{"id":"e2","type":"line","p1":"b","p2":"c"}"#,
    );
    let (causes, grown) = extend_each(&l, BY_3);
    assert!(grown == 2 && causes.len() == 1 && causes[0].contains("joined to another face"), "{grown} {causes:?}");
    let (causes, grown) = extend_each(&l, r#""distance":0"#);
    assert!(grown == 0 && causes.len() == 1 && causes[0].contains("too small"), "{grown} {causes:?}");
    let far = r#"{"type":"plane","id":"PF","mode":"offset","base":{"kind":"std","id":"right"},"offset":30},{"type":"sketch","id":"S2","plane":{"kind":"feature","id":"PF"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"id":"e1","type":"circle","c":"c","r":40}],"constraints":[]},{"type":"surfacePlanar","id":"T","sketch":"S2"}"#;
    let (causes, grown) = extend_each(&format!("{far},{l}"), r#""end":"surface","target":{"id":"T"}"#);
    assert!(grown == 0 && causes.len() == 1 && causes[0].contains("by a distance only"), "{grown} {causes:?}");
}

#[test]
fn a_single_face_says_why_its_edge_does_not_extend() {
    let disc = format!(r#"{},{{"type":"surfacePlanar","id":"W","sketch":"S1"}}"#, sketch(r#"{"id":"c","x":0,"y":0}"#, r#"{"id":"e1","type":"circle","c":"c","r":9}"#));
    let (causes, grown) = extend_each(&disc, BY_3);
    assert!(grown == 0 && causes.len() == 1 && causes[0].contains("curved edge of a flat surface"), "{grown} {causes:?}");
    // part of a ball and of a ring: an arc turned about an axis
    for (x, what) in [(0.0, "ball"), (20.0, "ring")] {
        let pts = format!(r#"{{"id":"c","x":{x},"y":0}},{{"id":"a","x":{},"y":-6}},{{"id":"b","x":{},"y":6}},{{"id":"o","x":0,"y":-10}},{{"id":"p","x":0,"y":10}}"#, x + 8.0, x + 8.0);
        let turned = format!(
            r#"{},{{"type":"surfaceRevolve","id":"W","sketch":"S1","axis":"ax","angle":90}}"#,
            sketch(&pts, r#"{"id":"e1","type":"arc","c":"c","p1":"a","p2":"b"},{"id":"ax","type":"line","p1":"o","p2":"p","construction":true}"#)
        );
        let (causes, grown) = extend_each(&turned, BY_3);
        assert!(grown == 0 && causes.len() == 1 && causes[0].contains("Only flat, cylindrical"), "{what}: {grown} {causes:?}");
    }
}

/// The refusals of a round face that is trimmed or notched, by the detail the operation gives.
#[test]
fn a_trimmed_round_face_has_its_own_text() {
    for (detail, word) in [
        ("the far edge of the cylinder face does not run square to its axis", "square at both ends"),
        ("the face is not bounded by circles about its axis and lines along its rulings", "square at both ends"),
        ("the face has no circular edge across from this one", "square at both ends"),
        ("the straight edge must run between two arcs about the axis", "square at both ends"),
        ("the face's circular edges lie at more than two heights", "notch"),
        ("the face has another edge along this circle: extend a face whose edge here is one circle or arc", "notch"),
        ("a cone's straight side does not extend: pick one of its circular edges", "round edges"),
    ] {
        let p = wire_params(&FeatureError::new("extendUnsupported").with("detail", ck_json::Json::Str(detail.into())), Sev::Error);
        let cause = p.iter().find(|(n, _)| n == "cause").and_then(|(_, v)| v.as_str()).unwrap_or("");
        assert!(cause.contains(word), "{detail}: {cause}");
    }
}
