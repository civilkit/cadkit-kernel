//! A round boss (r 40, 60 tall) with a tube (r 30) leaving it sideways from its axis, the tube exactly as tall as the
//! boss: its top and bottom lines lie in the boss's two cap planes. The tube-boss intersection curve (fitted) then
//! touches each cap rim tangentially where it leaves the boss, and its crossings with the rim come out as a cluster of
//! 2 to 4 roots within ~1e-3 of the touch, whose number and places depend on the last bits of sin / cos. The micro-edges
//! between them made a later bore through the boss fail with openEdge in the wasm build (the musl libm) and not natively
//! (an imported model). Swept over tube directions and boss places so that both math libraries meet
//! touches that fall either side of the weld distance, joined in both orders (the tube made first and the boss joined
//! to it is the other place in that model: it failed natively too, badPairing / nonManifoldEdge at the bottom touch).
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

struct Exec(Brep);
impl FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(
        &mut self,
        s: &mut regen::RegenState,
        f: &ck_model::Feature,
    ) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

/// Boss on the top plane (y 200 .. 260) centred at sketch (`cx`, `cy`), the tube from the boss axis at y = 230 along
/// the direction at angle `a` in the xz plane, joined (the tube into the boss, or with `tube_first` the boss into the
/// tube), then (when `bore`) a bore r 22 through the boss cut out. Returns (errors, volume, shortest edge length).
fn run(cx: f64, cy: f64, a: f64, tube_first: bool, bore: bool) -> (Vec<String>, f64, f64) {
    let (boss_body, tube_body, tool) = if tube_first {
        ("__tool3", "Frame", "__tool3")
    } else {
        ("Frame", "__tool6", "__tool6")
    };
    // the sketch's y runs along world -z on the top plane
    let (ox, oz) = (cx, -cy);
    let (c, s) = (a.cos(), a.sin());
    let bore = if bore {
        format!(
            r#",
{{"type":"plane","id":"F20","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":190}},
{{"type":"sketch","id":"F21","plane":{{"kind":"feature","id":"F20"}},"points":[{{"id":"c","x":{cx},"y":{cy}}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":22}}],"constraints":[]}},
{{"type":"extrude","id":"F22","op":"newBody","sketch":"F21","end":"blind","depth":80,"body":"__tool22"}},
{{"type":"combine","id":"F23","op":"cut","target":{{"body":"Frame"}},"tools":[{{"body":"__tool22"}}],"keepTools":false}}"#
        )
    } else {
        String::new()
    };
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"plane","id":"F1","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":200}},
{{"type":"sketch","id":"F2","plane":{{"kind":"feature","id":"F1"}},"points":[{{"id":"c","x":{cx},"y":{cy}}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":40}}],"constraints":[]}},
{{"type":"extrude","id":"F3","op":"newBody","sketch":"F2","end":"blind","depth":60,"body":"{boss_body}"}},
{{"type":"plane","id":"F4","mode":"frame","origin":[{ox},230,{oz}],"xDir":[{c},0,{s}],"yDir":[0,1,0]}},
{{"type":"sketch","id":"F5","plane":{{"kind":"feature","id":"F4"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":30}}],"constraints":[]}},
{{"type":"extrude","id":"F6","op":"newBody","sketch":"F5","end":"blind","depth":150,"body":"{tube_body}"}},
{{"type":"combine","id":"F7","op":"union","target":{{"body":"Frame"}},"tools":[{{"body":"{tool}"}}],"keepTools":false}}{bore}]}}"#
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let mut errs: Vec<String> = r
        .errors
        .iter()
        .map(|e| format!("{}: {}", e.feature, e.error.describe()))
        .collect();
    let b = ex.0.body.as_ref().unwrap();
    let issues = ck_check::validate(b, 1e-6);
    if !issues.is_empty() {
        errs.push(format!("invalid body: {issues:?}"));
    }
    // edge lengths as 32-chord polylines
    let shortest = b
        .edge_ids()
        .map(|e| {
            let ed = b.edge(e);
            (0..32)
                .map(|i| {
                    ed.curve
                        .eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 32.0)
                        .dist(
                            ed.curve
                                .eval(ed.t0 + (ed.t1 - ed.t0) * (i + 1) as f64 / 32.0),
                        )
                })
                .sum::<f64>()
        })
        .fold(f64::INFINITY, f64::min);
    (errs, ck_topo::mass::mass_props(b).volume, shortest)
}

/// Every placement joins into a valid body with no micro-edge at the touches (the curve's crossings with the rim and
/// the tube line's exact end on the rim are one vertex), and the bore cuts exactly its own volume (the tube stays
/// outside r 22). Before the fix the join left rim pieces of 1e-6 to 5e-3 at each touch with either math library.
#[test]
fn bore_through_boss_with_cap_tangent_tube() {
    sweep(false);
}

/// The same with the tube made first and the boss joined to it.
#[test]
fn bore_through_boss_joined_to_cap_tangent_tube() {
    sweep(true);
}

fn sweep(tube_first: bool) {
    let bore_vol = PI * 22.0 * 22.0 * 60.0;
    let mut bad = vec![];
    let mut n = 0;
    for &(cx, cy) in &[
        (400.0, 385.0),
        (345.0, -385.0),
        (0.0, 0.0),
        (-292.5, 117.25),
    ] {
        for k in 0..13 {
            // a tube frame x direction rounded to 9 digits, then turns not round in radians
            let a = if k == 0 {
                0.608076878f64.atan2(0.793878146)
            } else {
                0.6535 + k as f64 * 0.4321
            };
            let (e0, v0, short) = run(cx, cy, a, tube_first, false);
            let (e1, v1, _) = run(cx, cy, a, tube_first, true);
            n += 1;
            if !e0.is_empty() || !e1.is_empty() {
                bad.push(format!("({cx},{cy}) a={a}: join {e0:?} bore {e1:?}"));
            } else if short < 1e-3 {
                bad.push(format!(
                    "({cx},{cy}) a={a}: the join has an edge {short:e} long"
                ));
            } else if ((v0 - v1) - bore_vol).abs() > 1e-6 * v0 {
                bad.push(format!(
                    "({cx},{cy}) a={a}: bore removed {} want {bore_vol}",
                    v0 - v1
                ));
            }
        }
    }
    assert!(
        bad.is_empty(),
        "{} of {n} placements failed:\n{}",
        bad.len(),
        bad.join("\n")
    );
}
