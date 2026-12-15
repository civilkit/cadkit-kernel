//! `featureTimes` of an assembly with two or more distinct inserted parts: the pre-pass builds those parts before the
//! feature loop, and the first insert of each part counts that build as its own time (before, it was outside every
//! feature, so an assembly that took a minute listed its inserts at a few ms). The clock steps 1 ms per reading on this
//! thread only, so the times are deterministic.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::cell::Cell;

thread_local! { static NOW: Cell<f64> = const { Cell::new(0.0) }; }
fn stepping_clock() -> f64 {
    NOW.with(|t| {
        t.set(t.get() + 1.0);
        t.get()
    })
}

/// A block with a round hole through it (the cut reads the clock as it polls its budget).
fn holed_block(w: f64, r: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"p3","x":{w},"y":20}},{{"id":"p4","x":0,"y":20}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":{cx},"y":10}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}},
{{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth"}}]}}"#,
        cx = w / 2.0
    )
}

fn ins(id: &str, p: &str, at: f64) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{p},"place":{{"o":[{at},0,0],"x":[1,0,0],"y":[0,1,0],"z":[0,0,1]}}}}"#)
}

/// I1 (part a), I2 (part b, at `x2`), I3 (part a again).
fn three_inserts(a: &str, b: &str, x2: f64) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{},{},{}]}}"#, ins("I1", a, 0.0), ins("I2", b, x2), ins("I3", a, 200.0))
}

/// What the pre-pass build of a part takes, under the same clock.
fn nested(p: &str) -> f64 {
    let p = p.to_string();
    std::thread::spawn(move || {
        ck_core::budget::set_clock(stepping_clock);
        ck_model::features::mate::regen_nested(&Part::parse(&p).unwrap()).1.build_ms
    })
    .join()
    .unwrap()
}

fn timed(text: &str) -> regen::RegenResult {
    let text = text.to_string();
    std::thread::spawn(move || {
        ck_core::budget::set_clock(stepping_clock);
        let part = Part::parse(&text).unwrap();
        let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"featureTimes":true}"#).unwrap()));
        regen::regen(&part, &opts, &mut Brep::new())
    })
    .join()
    .unwrap()
}

#[test]
fn inserts_count_the_prepass_build_of_their_part() {
    let (a, b) = (holed_block(40.0, 4.0), holed_block(30.0, 3.0));
    let (ta, tb) = (nested(&a), nested(&b));
    assert!(ta > 20.0 && tb > 20.0, "the parts' builds: {ta} {tb}");
    let r = timed(&three_inserts(&a, &b, 100.0));
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    let ms = |id: &str| r.feature_times.iter().find(|t| t.id == id).unwrap_or_else(|| panic!("no time for {id}")).ms;
    // each first insert carries its part's build on top of what placing it takes (I3: the same part placed again, its
    // build already counted)
    let base = ms("I3");
    assert!((ms("I1") - base - ta).abs() <= 0.25 * ta, "I1 {} = I3 {base} + the build {ta}?", ms("I1"));
    assert!(ms("I2") - base >= 0.75 * tb, "I2 {} vs I3 {base} + the build {tb}", ms("I2"));
}

/// A run resumed from the regen-cache state stored after I1 (whose pre-pass built both parts), after I2 was moved: part b
/// is already in the restored cache, so this run builds nothing for I2, and its time must not carry the stored run's
/// build of b (the pre-pass times are cleared at the start of each run).
#[test]
fn a_resumed_run_does_not_charge_the_stored_runs_prepass() {
    let (a, b) = (holed_block(40.0, 4.0), holed_block(30.0, 3.0));
    let tb = nested(&b);
    let (doc1, doc2) = (three_inserts(&a, &b, 100.0), three_inserts(&a, &b, 150.0));
    let (resumed, cold) = std::thread::spawn(move || {
        ck_core::budget::set_clock(stepping_clock);
        struct Ck(Option<(ck_model::features::BrepSnap, regen::RegenResult, Vec<(String, (ck_geom::Vec3, ck_geom::Vec3))>)>);
        impl regen::Checkpoint for Ck {
            fn after(&mut self, i: usize, _ran: bool, state: &regen::RegenState, exec: &mut dyn regen::FeatureExec) {
                if i == 0 {
                    self.0 = Some((exec.save(None).unwrap(), state.result.clone(), state.axes.clone()));
                }
            }
        }
        let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"featureTimes":true}"#).unwrap()));
        let mut ck = Ck(None);
        regen::regen_from(&Part::parse(&doc1).unwrap(), &opts, &mut Brep::new(), None, Some(&mut ck as &mut dyn regen::Checkpoint));
        let (snap, result, axes) = ck.0.unwrap();
        let p2 = Part::parse(&doc2).unwrap();
        let mut brep = Brep::new();
        regen::FeatureExec::load(&mut brep, &snap);
        let resumed = regen::regen_from(&p2, &opts, &mut brep, Some(regen::Resume { next: 1, result, axes }), None);
        let cold = regen::regen(&p2, &opts, &mut Brep::new());
        (resumed, cold)
    })
    .join()
    .unwrap();
    assert!(resumed.errors.is_empty() && cold.errors.is_empty());
    let ms = |r: &regen::RegenResult, id: &str| r.feature_times.iter().find(|t| t.id == id).unwrap_or_else(|| panic!("no time for {id}")).ms;
    // the cold run charges b's build to I2; the resumed one only places it
    assert!(ms(&cold, "I2") - ms(&resumed, "I2") >= 0.75 * tb, "I2 resumed {} vs cold {} (the build {tb})", ms(&resumed, "I2"), ms(&cold, "I2"));
}
