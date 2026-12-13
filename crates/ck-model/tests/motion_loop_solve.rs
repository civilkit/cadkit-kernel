//! Closed kinematic loops in motion studies (`features::motion_loop`): a slider-crank built from face mates (crank hinge on a
//! fixed pivot, rod hinges on the crank pin and the piston pin bore, rod held off the crank by a distance mate, piston concentric
//! with a fixed bore) turns a full revolution, the piston where the closed form puts it; four such loops on one crank turn
//! together; a rod too short for the crank is refused with the mates that miss; an assembly without a loop solves exactly as
//! before (bit for bit).
//!
//! Parts are plates and cylinders. `top` sketches extrude along +y (the crank axis); the piston and the bore are `yz` sketches
//! extruded along +x (the bore axis). Crank angle t: piston pin x = r cos t + sqrt(l^2 - r^2 sin^2 t).

use ck_core::linalg::Vec3;
use ck_model::features::mate::{self, rows, Row, Xf};
use ck_model::features::{mate_kinds, motion, Brep};
use ck_model::regen::{regen, RegenOpts};
use ck_model::Part;

fn ins(id: &str, part: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{part}{extra}}}"#)
}
fn mate(id: &str, kind: &str, a: &str, b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":"{a}","b":"{b}"{extra}}}"#)
}
fn part(f: &str) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#)
}
fn rect_sk(id: &str, x0: f64, x1: f64, z0: f64, z1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{x0},"y":{z0}}},{{"id":"p2","x":{x1},"y":{z0}}},{{"id":"p3","x":{x1},"y":{z1}}},{{"id":"p4","x":{x0},"y":{z1}}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}
fn circle_sk(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}}"#)
}
fn extrude(id: &str, sk: &str, op: &str, end: &str, depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"{end}","depth":{depth}}}"#)
}

/// A 5 thick plate (y 0..5) along x with round holes along y (`F4`, `F6`, `F8`, ... in hole order, hole k at `holes[k]` on x).
fn plate(x0: f64, x1: f64, holes: &[f64], hole_r: f64) -> String {
    let mut f = vec![rect_sk("F1", x0, x1, -5.0, 5.0), extrude("F2", "F1", "add", "blind", 5.0)];
    for (k, hx) in holes.iter().enumerate() {
        let (sk, ex) = (format!("F{}", 3 + 2 * k), format!("F{}", 4 + 2 * k));
        f.push(circle_sk(&sk, "top", *hx, 0.0, hole_r));
        f.push(extrude(&ex, &sk, "cut", "throughBoth", 5.0));
    }
    part(&f.join(","))
}
/// Ground: a base plate (y 0..5, top face `F2.C1`) with a pivot pin of radius 3 along y at the origin (`F4.S.e1`).
fn ground() -> String {
    part(&[rect_sk("F1", -60.0, 60.0, -20.0, 20.0), extrude("F2", "F1", "add", "blind", 5.0), circle_sk("F3", "top", 0.0, 0.0, 3.0), extrude("F4", "F3", "add", "blind", 10.0)].join(","))
}
/// A cylinder of radius 6 along x (x 0..len, side face `F2.S.e1`); with `pin`, a pin hole of radius 2.2 along y at x = pin (`F4.S.e1`).
fn cyl_x(len: f64, pin: Option<f64>) -> String {
    let mut f = vec![circle_sk("F1", "yz", 0.0, 0.0, 6.0), extrude("F2", "F1", "add", "blind", len)];
    if let Some(px) = pin {
        f.push(circle_sk("F3", "top", px, 0.0, 2.2));
        f.push(extrude("F4", "F3", "cut", "throughBoth", 20.0));
    }
    part(&f.join(","))
}

/// The crank's hinge (`F` id `drv`) is the driver. Cylinder k: rod bottom 2 + 7k above the crank's top face, pin phase 0 or 180.
struct Engine {
    body: ck_topo::body::Body,
    asm: mate::Assembly,
    r: f64,
    l: f64,
    phases: Vec<f64>,
    pistons: Vec<String>,
}

const DRV: &str = "F100";

/// A crank of radius `r` (pins at +r and -r) on a fixed pivot, and one slider-crank of rod `l` per phase (0 or 180 degrees).
fn engine(r: f64, l: f64, phases: &[f64]) -> Engine {
    let mut feats = vec![ins("F1", &ground(), r#","fixed":true"#)];
    // crank: y 5..10, main hole F4 at 0, pin F6 at +r, pin F8 at -r
    feats.push(ins("F2", &plate(-r - 6.0, r + 6.0, &[0.0, r, -r], 3.2), r#","dy":5"#));
    let mut mates = vec![mate(DRV, "hinge", "F4.S.e1@F2.1", "F4.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#)];
    let mut pistons = vec![];
    for (k, ph) in phases.iter().enumerate() {
        let (rod, pis, bore) = (format!("F{}", 10 + 3 * k), format!("F{}", 11 + 3 * k), format!("F{}", 12 + 3 * k));
        let gap = 2.0 + 7.0 * k as f64;
        let y_rod = 10.0 + gap;
        let y_pin = y_rod + 2.5;
        let pin_x = if *ph == 0.0 { r } else { -r };
        let x0 = pin_x + l;
        feats.push(ins(&rod, &plate(-5.0, l + 5.0, &[0.0, l], 2.2), &format!(r#","dx":{pin_x},"dy":{y_rod}"#)));
        feats.push(ins(&pis, &cyl_x(16.0, Some(8.0)), &format!(r#","dx":{},"dy":{y_pin}"#, x0 - 8.0)));
        feats.push(ins(&bore, &cyl_x(400.0, None), &format!(r#","dx":-150,"dy":{y_pin},"fixed":true"#)));
        let crank_pin = if *ph == 0.0 { "F6.S.e1@F2.1" } else { "F8.S.e1@F2.1" };
        let m = 200 + 10 * k;
        mates.push(mate(&format!("F{m}"), "hinge", &format!("F4.S.e1@{rod}.1"), crank_pin, ""));
        mates.push(mate(&format!("F{}", m + 1), "distance", &format!("F2.C0@{rod}.1"), "F2.C1@F2.1", &format!(r#","distance":{gap}"#)));
        mates.push(mate(&format!("F{}", m + 2), "hinge", &format!("F6.S.e1@{rod}.1"), &format!("F4.S.e1@{pis}.1"), ""));
        mates.push(mate(&format!("F{}", m + 3), "concentric", &format!("F2.S.e1@{pis}.1"), &format!("F2.S.e1@{bore}.1"), ""));
        pistons.push(pis);
    }
    feats.extend(mates);
    let p = Part::parse(&part(&feats.join(","))).unwrap();
    let mut ex = Brep::new();
    let res = regen(&p, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| (&e.feature, e.error.describe())).collect::<Vec<_>>());
    assert!(ex.asm.conflicts.is_empty(), "{:?}", ex.asm.conflicts);
    Engine { body: ex.body.clone().unwrap(), asm: ex.asm.clone(), r, l, phases: phases.to_vec(), pistons }
}

impl Engine {
    /// Closed-form piston pin x of cylinder `k` at crank angle `deg`.
    fn want_x(&self, k: usize, deg: f64) -> f64 {
        let a = (deg + self.phases[k]).to_radians();
        self.r * a.cos() + (self.l * self.l - (self.r * a.sin()).powi(2)).sqrt()
    }
    /// Piston pin centre of cylinder `k` in a solved pose (its part-local point (8, 0, 0)).
    fn pin(&self, places: &[(String, Xf)], k: usize) -> Vec3 {
        places.iter().find(|(id, _)| *id == self.pistons[k]).unwrap().1.point(Vec3::new(8.0, 0.0, 0.0))
    }
    fn check_pose(&self, places: &[(String, Xf)], deg: f64, what: &str) {
        for k in 0..self.pistons.len() {
            let p = self.pin(places, k);
            let want = self.want_x(k, deg);
            assert!((p.x - want).abs() < 1e-6, "{what}: cylinder {k} at {deg} deg: pin x {} want {want}", p.x);
            // on the bore axis (z = 0, its own height)
            assert!(p.z.abs() < 1e-6 && (p.y - (14.5 + 7.0 * k as f64)).abs() < 1e-6, "{what}: cylinder {k} at {deg} deg: pin {p:?}");
        }
    }
}

/// Every mate's records, evaluated afresh from the runner's placed body (the test's own check, not the solver's).
fn residuals_ok(run: &motion::Runner) -> Result<(), String> {
    let b = run.br.body.as_ref().unwrap();
    for m in &run.br.asm.mates {
        let recs = if m.ext.is_some() { mate_kinds::recs_ext(&run.br.asm, b, m) } else { mate::mate_recs(b, m) }.map_err(|e| e.code)?;
        for rec in &recs {
            let mut rs: Vec<Row> = vec![];
            let (ang, pos) = rows(rec, &Xf::IDENTITY.r, Vec3::ZERO, Vec3::ZERO, &mut rs);
            if pos > 1e-6 || ang > 1e-8 {
                return Err(format!("{} misses: pos {pos:e} ang {ang:e}", m.id));
            }
        }
    }
    Ok(())
}

fn pose(deg: f64) -> Vec<(String, f64)> {
    vec![(DRV.to_string(), deg)]
}

#[test]
fn a_slider_crank_of_face_mates_turns_a_full_revolution() {
    let e = engine(25.0, 90.0, &[0.0]);
    let mut run = motion::Runner::new(&e.body, &e.asm);
    for i in 0..=120 {
        let deg = 3.0 * i as f64;
        let r = run.solve(&pose(deg));
        assert!(r.is_ok(), "{deg} deg: {r:?} {:?}", run.loop_conflict);
        residuals_ok(&run).unwrap_or_else(|m| panic!("{deg} deg: {m}"));
        let places: Vec<(String, Xf)> = run.br.asm.components.iter().map(|c| (c.id.clone(), c.place)).collect();
        e.check_pose(&places, deg, "sweep");
    }
    // independent re-solves: a fresh runner from the assembled pose, straight to the angle (or in two halves past a dead centre)
    for deg in [37.0, 133.0, 251.0, 318.0] {
        let mut fresh = motion::Runner::new(&e.body, &e.asm);
        let steps: Vec<f64> = if deg > 150.0 { vec![deg / 2.0, deg] } else { vec![deg] };
        for s in &steps {
            let r = fresh.solve(&pose(*s));
            assert!(r.is_ok(), "re-solve {s} deg: {r:?} {:?}", fresh.loop_conflict);
        }
        residuals_ok(&fresh).unwrap_or_else(|m| panic!("re-solve {deg}: {m}"));
        let places: Vec<(String, Xf)> = fresh.br.asm.components.iter().map(|c| (c.id.clone(), c.place)).collect();
        e.check_pose(&places, deg, "re-solve");
    }
}

#[test]
fn four_slider_cranks_on_one_crank_turn_together() {
    let e = engine(25.0, 90.0, &[0.0, 180.0, 180.0, 0.0]);
    let degs: Vec<f64> = (0..=72).map(|i| 5.0 * i as f64).collect();
    let poses: Vec<Vec<(String, f64)>> = degs.iter().map(|d| pose(*d)).collect();
    let ps = motion::solve_poses(&e.body, &e.asm, &poses).unwrap();
    for (p, deg) in ps.iter().zip(&degs) {
        assert!(p.error.is_none(), "{deg} deg: {:?} {:?}", p.error, p.mates);
        e.check_pose(&p.places, *deg, "4 cylinders");
    }
}

#[test]
fn a_rod_too_short_for_its_crank_is_refused_naming_the_mates() {
    // crank 40, rod 12: the loop closes only while |sin t| <= 12/40 (17.46 degrees)
    let e = engine(40.0, 12.0, &[0.0]);
    let degs = [0.0, 5.0, 10.0, 15.0, 25.0, 10.0];
    let ps = motion::solve_poses(&e.body, &e.asm, &degs.iter().map(|d| pose(*d)).collect::<Vec<_>>()).unwrap();
    for (p, deg) in ps.iter().zip(degs) {
        if deg == 25.0 {
            let (code, _) = p.error.as_ref().expect("25 degrees cannot close");
            assert_eq!(code, "mateConflict");
            assert!(!p.mates.is_empty() && p.mates.iter().all(|m| m.starts_with("F2")), "{:?}", p.mates);
            let j = ck_json::to_string(&p.to_json());
            assert!(j.contains(r#""mates":["#), "{j}");
        } else {
            assert!(p.error.is_none(), "{deg} deg: {:?} {:?}", p.error, p.mates);
            e.check_pose(&p.places, deg, "short rod");
        }
    }
}

#[test]
fn an_assembly_without_a_loop_solves_bit_for_bit_as_before() {
    // the crank and the rods without pistons: open chains, no loop
    let e = engine(25.0, 90.0, &[0.0, 180.0]);
    let keep: Vec<_> = e.asm.mates.iter().filter(|m| m.kind != ck_model::features::MateKind::Concentric && !m.id.ends_with('2')).cloned().collect();
    let mut asm = e.asm.clone();
    asm.mates = keep;
    let mut new = motion::Runner::new(&e.body, &asm);
    let mut old = motion::Runner::new(&e.body, &asm);
    old.br.asm.joint_loops = false;
    for i in 0..=24 {
        let deg = 15.0 * i as f64;
        let (a, b) = (new.solve(&pose(deg)), old.solve(&pose(deg)));
        assert_eq!(a, b, "{deg} deg");
        assert!(a.is_ok(), "{deg} deg: {a:?}");
        let pa: Vec<Xf> = new.places();
        let pb: Vec<Xf> = old.places();
        assert!(pa == pb, "{deg} deg: places differ");
    }
}
