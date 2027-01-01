//! Rounds on a pipe cut off by a tilted plane: a circle of radius 12 on the base plane, extruded (solid, or with a thin wall
//! of 0.79 inside) up to a plane tilted 40 degrees about x (`end: toObject`), its top rims then ellipses whose faces meet at an
//! angle that runs from 50 to 130 degrees round the rim.
//!
//! The cut used to leave each top rim as three edges of one ellipse; a fillet picked on it rounded one piece as an open run that
//! stopped at the smooth joints (refused at every radius, or built on a third of the rim). The rim is one edge now, and the
//! round's checks read the widest section of the rim (at the 50 degree point the round touches the top 2.14 r from the edge).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::f64::consts::{PI, TAU};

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

const R: f64 = 12.0;
const WALL: f64 = 0.79;
const DEG: f64 = 40.0;

/// The pipe (wall `t`, or solid when `t` is 0) up to the tilted plane, `extra` appended to the features.
fn part(t: f64, extra: &str) -> String {
    let thin = if t > 0.0 { format!(r#","thin":{{"thickness":{t},"side":"inside","ends":"flat","cornerStyle":"mitre"}}"#) } else { String::new() };
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"plane","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":60,"id":"F1"}},
{{"type":"plane","mode":"angle","base":{{"kind":"feature","id":"F1"}},"offset":10,"id":"F2","axis":{{"kind":"axis","axis":"x"}},"angle":{DEG}}},
{{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}}],"entities":[{{"id":"e1","type":"circle","c":"O","r":{R}}}],"constraints":[]}},
{{"type":"extrude","op":"add","sketch":"F3","end":"toObject","id":"F4","endRef":{{"kind":"feature","id":"F2"}}{thin}}}{extra}]}}"#
    )
}

struct Out {
    errs: Vec<String>,
    warns: Vec<String>,
    body: ck_topo::body::Body,
}

fn run(text: &str) -> Out {
    let part = Part::parse(text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let fmt = |v: &[regen::RegenError]| v.iter().map(|e| format!("{} {}", e.error.code, ck_json::to_string(&ck_json::Json::Obj(e.error.params.clone())))).collect();
    Out { errs: fmt(&res.errors), warns: fmt(&res.warnings), body: ex.0.body.clone().expect("a body") }
}

fn vol(b: &ck_topo::body::Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn blends(b: &ck_topo::body::Body) -> usize {
    b.face_ids().filter(|&f| matches!(b.face(f).name.role, ck_topo::body::Role::Blend(_))).count()
}

/// A fillet of radius `r` on the picks.
fn fillet(r: f64, picks: &[String]) -> String {
    format!(r#",{{"type":"fillet","id":"F5","radius":{r},"edges":[{}]}}"#, picks.join(","))
}

fn pick(fa: &str, fb: &str, p: [f64; 3]) -> String {
    format!(r#"{{"faces":["{fa}","{fb}"],"at":[{},{},{}]}}"#, p[0], p[1], p[2])
}

/// Height of the tilted plane over (x, y).
fn top_z(y: f64) -> f64 {
    let a = DEG.to_radians();
    (10.0 + a.sin() * y) / a.cos()
}

/// Picks: the faces are `F4.C0` (base), `F4.C1` (the tilted end), `F4.S.e1` (the solid's wall) or `F4.S.e1.W1` / `.W0` (the
/// thin wall's outer / inner face). Points on the far side (x < 0) of the rim.
fn bottom(wall: &str, rr: f64) -> String {
    pick("F4.C0", wall, [-rr, 0.0, 0.0])
}
fn top(wall: &str, rr: f64) -> String {
    pick("F4.C1", wall, [-rr, 0.0, top_z(0.0)])
}

/// Convex round of radius `r` on a 90 degree rim circle of radius `rr` (Pappus: the section `(1 - pi/4) r^2`, its centroid
/// `0.2234 r` from the corner towards the axis when `inward`, away from it otherwise).
fn rim90(rr: f64, r: f64, inward: bool) -> f64 {
    let k = (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
    TAU * (rr + if inward { -k * r } else { k * r }) * (1.0 - PI / 4.0) * r * r
}

/// The section of a round of radius `r` integrated along a tilted rim of radius `rr` (no correction for the rim's bend):
/// `r^2 (tan(a / 2) - a / 2)` for the faces turning by `a`, here `cos a = -sin 40 sin(phi)` round the rim.
fn rim_tilted(rr: f64, r: f64) -> f64 {
    let (s, t) = (DEG.to_radians().sin(), DEG.to_radians().tan());
    let n = 4000;
    (0..n)
        .map(|i| {
            let p = TAU * (i as f64 + 0.5) / n as f64;
            let a = (-s * p.sin()).acos();
            ((0.5 * a).tan() - 0.5 * a) * rr * (1.0 + t * t * p.cos() * p.cos()).sqrt() * TAU / n as f64
        })
        .sum::<f64>()
        * r
        * r
}

fn max_size(err: &str) -> Option<f64> {
    let j = ck_json::parse(err.split_once(' ')?.1).ok()?;
    j.get("maxSize").and_then(|m| m.get("value")).and_then(|v| v.as_f64())
}

#[test]
fn the_tilted_rim_is_one_edge() {
    for (t, walls) in [(0.0, vec!["F4.S.e1"]), (WALL, vec!["F4.S.e1.W0", "F4.S.e1.W1"])] {
        let o = run(&part(t, ""));
        assert!(o.errs.is_empty(), "{:?}", o.errs);
        let b = &o.body;
        for w in walls {
            let n = b
                .edge_ids()
                .filter(|&e| {
                    let mut fs: Vec<String> = b.edge_faces(e).into_iter().map(|f| b.face_id_str(f)).collect();
                    fs.sort();
                    fs == ["F4.C1".to_string(), w.to_string()]
                })
                .count();
            assert_eq!(n, 1, "wall {t}: the rim between F4.C1 and {w} is {n} edges");
        }
        assert!(ck_check::validate(b, 1e-6).is_empty(), "{:?}", ck_check::validate(b, 1e-6));
    }
}

/// The blend faces all belong to the fillet's pick `k` (a closed ring's round may be split in two faces at the wall's seam).
fn blend_faces_of(b: &ck_topo::body::Body, k: u32) -> usize {
    b.face_ids().filter(|&f| matches!(b.face(f).name.role, ck_topo::body::Role::Blend(i) if i == k)).count()
}

/// The refusal must be an overflow that names the largest radius, and that radius must build.
fn refused_with_max(o: &Out, what: &str) -> f64 {
    assert!(o.errs.len() == 1 && o.errs[0].starts_with("blendOverflow"), "{what}: {:?}", o.errs);
    max_size(&o.errs[0]).unwrap_or_else(|| panic!("{what}: no maxSize in {}", o.errs[0]))
}

#[test]
fn solid_rims() {
    let v0 = vol(&run(&part(0.0, "")).body);
    // bottom circle (the owner's pick): an exact torus
    let o = run(&part(0.0, &fillet(1.0, &[bottom("F4.S.e1", R)])));
    assert!(o.errs.is_empty(), "{:?}", o.errs);
    let dv = v0 - vol(&o.body);
    assert!((dv - rim90(R, 1.0, true)).abs() < 1e-6 * v0, "{dv} vs {}", rim90(R, 1.0, true));
    // the tilted top: one round all the way round, a little under the straight-section integral (the rim bends towards the
    // material, which shortens the inner side of the section)
    for r in [1.0, 0.3] {
        let o = run(&part(0.0, &fillet(r, &[top("F4.S.e1", R)])));
        assert!(o.errs.is_empty(), "r {r}: {:?}", o.errs);
        assert!(blend_faces_of(&o.body, 0) >= 1 && blends(&o.body) == blend_faces_of(&o.body, 0));
        assert!(ck_check::validate(&o.body, 1e-6).is_empty(), "r {r}: {:?}", ck_check::validate(&o.body, 1e-6));
        let (dv, est) = (v0 - vol(&o.body), rim_tilted(R, r));
        assert!(dv < est && dv > (1.0 - 0.025 * r) * est, "r {r}: removed {dv}, section integral {est}");
    }
}

#[test]
fn thin_pipe_bottom_rims() {
    let v0 = vol(&run(&part(WALL, "")).body);
    let (ri, o_, i_) = (R - WALL, "F4.S.e1.W1", "F4.S.e1.W0");
    // both rims, each well inside the wall: the two exact tori
    let o = run(&part(WALL, &fillet(0.3, &[bottom(o_, R), bottom(i_, ri)])));
    assert!(o.errs.is_empty(), "{:?}", o.errs);
    let want = rim90(R, 0.3, true) + rim90(ri, 0.3, false);
    assert!((v0 - vol(&o.body) - want).abs() < 1e-6 * v0, "{} vs {want}", v0 - vol(&o.body));
    // both rims, together wider than the wall: refused, naming a radius under half the wall that builds both
    let o = run(&part(WALL, &fillet(0.5, &[bottom(o_, R), bottom(i_, ri)])));
    let m = refused_with_max(&o, "bottom rims 0.5");
    assert!(m <= 0.5 * WALL && m > 0.45 * WALL, "{m}");
    let o = run(&part(WALL, &fillet(m, &[bottom(o_, R), bottom(i_, ri)])));
    assert!(o.errs.is_empty() && blends(&o.body) == 2, "{m}: {:?}", o.errs);
    let want = rim90(R, m, true) + rim90(ri, m, false);
    assert!((v0 - vol(&o.body) - want).abs() < 1e-6 * v0, "{m}: {} vs {want}", v0 - vol(&o.body));
    // one rim wider than the wall: refused like the tilted top (the round would run over the inner rim all the way round, the
    // base used up), naming the largest radius that stays on the base, just under the wall, which builds the exact torus
    for (wall, rr, inward) in [(o_, R, true), (i_, ri, false)] {
        let o = run(&part(WALL, &fillet(1.0, &[bottom(wall, rr)])));
        let m = refused_with_max(&o, wall);
        assert!(m <= WALL && m > 0.95 * WALL, "{wall}: max {m}, wall {WALL}");
        let o = run(&part(WALL, &fillet(m, &[bottom(wall, rr)])));
        assert!(o.errs.is_empty() && o.warns.is_empty() && blends(&o.body) >= 1, "{wall} at {m}: {:?} {:?}", o.errs, o.warns);
        assert!(ck_check::validate(&o.body, 1e-6).is_empty(), "{wall} at {m}: {:?}", ck_check::validate(&o.body, 1e-6));
        let want = rim90(rr, m, inward);
        assert!((v0 - vol(&o.body) - want).abs() < 1e-6 * v0, "{wall} at {m}: {} vs {want}", v0 - vol(&o.body));
    }
}

#[test]
fn thin_pipe_top_rims() {
    let v0 = vol(&run(&part(WALL, "")).body);
    let (ri, o_, i_) = (R - WALL, "F4.S.e1.W1", "F4.S.e1.W0");
    // each rim on its own: the round of the outer rim bends towards the material (a little less than the section integral),
    // the inner one away from it (a little more)
    let mut single = [0.0; 2];
    for (k, (wall, rr, sign)) in [(o_, R, -1.0), (i_, ri, 1.0)].into_iter().enumerate() {
        for r in [0.39, 0.3] {
            let o = run(&part(WALL, &fillet(r, &[top(wall, rr)])));
            assert!(o.errs.is_empty(), "{wall} r {r}: {:?}", o.errs);
            assert!(ck_check::validate(&o.body, 1e-6).is_empty(), "{wall} r {r}: {:?}", ck_check::validate(&o.body, 1e-6));
            let (dv, est) = (v0 - vol(&o.body), rim_tilted(rr, r));
            let lim = est * (1.0 + sign * 0.025 * r);
            assert!(if sign < 0.0 { dv < est && dv > lim } else { dv > est && dv < lim }, "{wall} r {r}: removed {dv}, section integral {est}");
            if r == 0.3 {
                single[k] = dv;
            }
        }
    }
    // a round wider than the tilted end (1.03 along the slope; where the faces meet at 50 degrees the round touches it 2.14 r
    // from the rim): refused, naming the largest radius that stays on it, which builds
    for (wall, rr) in [(o_, R), (i_, ri)] {
        let o = run(&part(WALL, &fillet(1.0, &[top(wall, rr)])));
        let m = refused_with_max(&o, wall);
        let fits = WALL / DEG.to_radians().cos() / (65f64.to_radians().tan());
        assert!(m <= fits && m > 0.9 * fits, "{wall}: max {m}, the end fits {fits}");
        let o = run(&part(WALL, &fillet(m, &[top(wall, rr)])));
        assert!(o.errs.is_empty() && blends(&o.body) >= 1, "{wall} at {m}: {:?}", o.errs);
    }
    // both top rims: the two rounds side by side
    let o = run(&part(WALL, &fillet(0.3, &[top(o_, R), top(i_, ri)])));
    assert!(o.errs.is_empty(), "{:?}", o.errs);
    assert!(((v0 - vol(&o.body)) - (single[0] + single[1])).abs() < 1e-6 * v0, "{} vs {}", v0 - vol(&o.body), single[0] + single[1]);
    // both top rims at 1: refused (the two tools do not join; at sizes where they would cross, as an overflow) with a radius
    // at which the two rounds still fit side by side, and which builds them
    let o = run(&part(WALL, &fillet(1.0, &[top(o_, R), top(i_, ri)])));
    // (or, where they do join, as not being the round asked for)
    let refused = ["blendOverflow", "blendFailed", "blendRadiusMismatch"];
    assert!(o.errs.len() == 1 && refused.iter().any(|c| o.errs[0].starts_with(c)), "{:?}", o.errs);
    let m = max_size(&o.errs[0]).unwrap_or_else(|| panic!("no maxSize in {}", o.errs[0]));
    assert!(m <= 0.4, "{m}");
    let o = run(&part(WALL, &fillet(m, &[top(o_, R), top(i_, ri)])));
    assert!(o.errs.is_empty() && blend_faces_of(&o.body, 0) >= 1 && blend_faces_of(&o.body, 1) >= 1, "{m}: {:?}", o.errs);
    // all four rims at 0.3: the four rounds
    let o = run(&part(WALL, &fillet(0.3, &[bottom(o_, R), bottom(i_, ri), top(o_, R), top(i_, ri)])));
    assert!(o.errs.is_empty(), "{:?}", o.errs);
    let want = rim90(R, 0.3, true) + rim90(ri, 0.3, false) + single[0] + single[1];
    assert!(((v0 - vol(&o.body)) - want).abs() < 1e-6 * v0, "{} vs {want}", v0 - vol(&o.body));
}

/// Every selection of the thin pipe at several radii, printed as a table (`cargo test -- --ignored --nocapture`; `ONLY` picks
/// selections by name, `RADII` the radii).
#[test]
#[ignore]
fn thin_pipe_table() {
    let v0 = vol(&run(&part(WALL, "")).body);
    let (ri, o_, i_) = (R - WALL, "F4.S.e1.W1", "F4.S.e1.W0");
    let sels: Vec<(&str, Vec<String>)> = vec![
        ("bottom outer", vec![bottom(o_, R)]),
        ("bottom inner", vec![bottom(i_, ri)]),
        ("both bottom", vec![bottom(o_, R), bottom(i_, ri)]),
        ("top outer", vec![top(o_, R)]),
        ("top inner", vec![top(i_, ri)]),
        ("both top", vec![top(o_, R), top(i_, ri)]),
        ("all four", vec![bottom(o_, R), bottom(i_, ri), top(o_, R), top(i_, ri)]),
    ];
    let only = std::env::var("ONLY").unwrap_or_default();
    let radii: Vec<f64> = std::env::var("RADII").ok().map_or(vec![1.0, 0.5, 0.39, 0.3], |v| v.split(',').filter_map(|x| x.parse().ok()).collect());
    for (name, p) in &sels {
        if !only.is_empty() && !name.contains(only.as_str()) {
            continue;
        }
        for &r in &radii {
            let t0 = std::time::Instant::now();
            let o = run(&part(WALL, &fillet(r, p)));
            let res = if o.errs.is_empty() {
                format!(
                    "builds, removes {:.4}, {} blend faces, warnings {:?}, validate {:?}",
                    v0 - vol(&o.body),
                    blends(&o.body),
                    o.warns.iter().map(|w| w.split(' ').next().unwrap_or("").to_string()).collect::<Vec<_>>(),
                    ck_check::validate(&o.body, 1e-6).len()
                )
            } else {
                o.errs[0].chars().take(500).collect()
            };
            eprintln!("| {name} | {r} | {:.1} s | {res} |", t0.elapsed().as_secs_f64());
        }
    }
}
