//! Sweep of the CHAMFER on the rim of the "blob" outline of `blend_onshape_outline.rs` (nine fit points, closed spline, 25 mm blind
//! extrude), and the chamfer / round combinations on the D and circle-with-flat shapes of `blend_spline_corner.rs`.
//!
//! Every case builds a valid solid whose removed volume matches an INDEPENDENT estimate, or is refused by name; the table is printed
//! with `--nocapture` (lines start with `SWEEP`). Forms of the chamfer feature (`exec_chamfer`, `features/blends.rs`):
//! `equal` (distance), `distances` (distance on the first face, distance2 on the second; `distanceDistance` is the long name),
//! `angle` (distance on the first face, angle to it; `angleDistance`), `variable` (straight edges only), `vertex`. The legs forms
//! here name the cap as the first face (`face`). The unequal legs forms (spline_rim.rs `hw`) are built and held to the estimate.
//!
//! Estimate: a point of the cap at distance `delta` from the rim (inside) is removed down to the depth `d2 (1 - delta / d1)` when
//! `delta < d1` (the chamfer plane; equal chamfer `c - delta`); this is the union of the swept per-section wedges whether or not they
//! overlap at tight bends. Midpoint rule on a 0.25 mm grid with the nearest rim segment from a bucket grid. For both rims the depths of
//! the two chamfers add up to at most the wall height. Tolerance: 1% of the removal plus 5e-6 of the volume.
//! The fast subset is always on; the full grid runs only with `CHAMFER_SWEEP_FULL=1` set (a no-op otherwise).
mod spline_corner_support;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::collections::HashMap;

const PTS: [(f64, f64); 9] = [
    (-12.9, 66.8),
    (61.2, 51.2),
    (71.3, -12.2),
    (21.4, 0.0),
    (-29.3, -24.8),
    (-71.8, -16.1),
    (-114.3, 13.5),
    (-72.7, 24.6),
    (-68.2, 59.1),
];
const H: f64 = 25.0;

fn doc(kind: &str, extra: &str) -> String {
    let p: Vec<String> = PTS.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let ids: Vec<String> = (0..PTS.len()).map(|i| format!(r#""p{i}""#)).collect();
    let deg = if kind == "cvspline" { r#","degree":3"# } else { "" };
    format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"F1","name":"S","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}},{}],"entities":[{{"id":"e1","type":"{kind}","pts":[{}],"closed":true{deg}}}],"constraints":[]}},{{"type":"extrude","op":"add","sketch":"F1","end":"blind","depth":{H},"id":"F2"}}{extra}]}}"#,
        p.join(","),
        ids.join(",")
    )
}

fn regen_doc(d: &str) -> (Option<Body>, Vec<String>) {
    let part = Part::parse(d).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect())
}

fn picks(b: &Body, face: &str) -> Vec<String> {
    let f = b.find_face(face).unwrap();
    let mut out = vec![];
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 || !fs.contains(&f) {
            continue;
        }
        let p = b.vertex(b.edge(e).v0).p;
        out.push(format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p.x, p.y, p.z));
    }
    out
}

fn rim_edges(b: &Body, face: &str) -> Vec<ck_topo::body::EdgeId> {
    let f = b.find_face(face).unwrap();
    b.edge_ids().filter(|&e| b.edge_faces(e).len() == 2 && b.edge_faces(e).contains(&f)).collect()
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// Removed depth of the cap at distance `delta` from the rim for the leg pair (`d1` on the cap, `d2` down the wall).
fn depth(delta: f64, d1: f64, d2: f64) -> f64 {
    if delta < d1 { d2 * (1.0 - delta / d1) } else { 0.0 }
}

/// Independent estimate (see the module docs). `rims`: the cap faces chamfered (`F2.C1` top, `F2.C0` bottom); with both the two
/// depths add up to at most the wall height `hgt`.
fn estimate(b: &Body, rims: &[&str], d1: f64, d2: f64, hgt: f64, h: f64) -> f64 {
    let cap = rims[0];
    let fr = match &b.face(b.find_face(cap).unwrap()).surface {
        ck_geom::surface::Surface::Plane { frame } => *frame,
        _ => panic!(),
    };
    let to2 = |p: ck_geom::Vec3| ((p - fr.o).dot(fr.x), (p - fr.o).dot(fr.y));
    let mut pts: Vec<(f64, f64)> = vec![];
    let mut segs: Vec<((f64, f64), (f64, f64))> = vec![];
    for e in rim_edges(b, cap) {
        let ed = b.edge(e);
        let len = ed.curve.length_between(ed.t0, ed.t1);
        let n = ((len / 0.1).ceil() as usize).max(8);
        let q: Vec<(f64, f64)> = (0..=n).map(|k| to2(ed.curve.derivs2_arr(ed.t0 + (ed.t1 - ed.t0) * k as f64 / n as f64)[0])).collect();
        for w in q.windows(2) {
            segs.push((w[0], w[1]));
        }
        pts.extend(q);
    }
    let (mut x0, mut x1, mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for p in &pts {
        x0 = x0.min(p.0);
        x1 = x1.max(p.0);
        y0 = y0.min(p.1);
        y1 = y1.max(p.1);
    }
    let cell = d1.max(1.0);
    let key = |x: f64, y: f64| (((x - x0) / cell).floor() as i64, ((y - y0) / cell).floor() as i64);
    let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, (a, c)) in segs.iter().enumerate() {
        let (ka, kc) = (key(a.0.min(c.0), a.1.min(c.1)), key(a.0.max(c.0), a.1.max(c.1)));
        for kx in ka.0..=kc.0 {
            for ky in ka.1..=kc.1 {
                grid.entry((kx, ky)).or_default().push(i);
            }
        }
    }
    let k = rims.len() as f64;
    let mut total = 0.0;
    let ny = ((y1 - y0) / h).ceil() as usize;
    let nx = ((x1 - x0) / h).ceil() as usize;
    for j in 0..ny {
        let y = y0 + (j as f64 + 0.5) * h;
        let mut xs: Vec<f64> = vec![];
        for (a, c) in &segs {
            if (a.1 <= y) != (c.1 <= y) {
                xs.push(a.0 + (y - a.1) / (c.1 - a.1) * (c.0 - a.0));
            }
        }
        xs.sort_by(|p, q| p.partial_cmp(q).unwrap());
        for i in 0..nx {
            let x = x0 + (i as f64 + 0.5) * h;
            if xs.iter().filter(|&&v| v < x).count() % 2 == 0 {
                continue;
            }
            let (kx, ky) = key(x, y);
            let mut d2s = f64::INFINITY;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(v) = grid.get(&(kx + dx, ky + dy)) {
                        for &si in v {
                            let (a, c) = segs[si];
                            let (ex, ey) = (c.0 - a.0, c.1 - a.1);
                            let t = (((x - a.0) * ex + (y - a.1) * ey) / (ex * ex + ey * ey)).clamp(0.0, 1.0);
                            let (px, py) = (a.0 + t * ex - x, a.1 + t * ey - y);
                            d2s = d2s.min(px * px + py * py);
                        }
                    }
                }
            }
            let dd = depth(d2s.sqrt(), d1, d2);
            total += (k * dd).min(hgt) * h * h;
        }
    }
    total
}

#[derive(Clone, Copy, Debug)]
enum Form {
    Equal,
    /// distance on the cap, distance2 down the wall
    Distances(f64),
    /// distance on the cap, angle (deg) to the cap
    Angle(f64),
}

impl Form {
    fn legs(self, c: f64) -> (f64, f64) {
        match self {
            Form::Equal => (c, c),
            Form::Distances(d2) => (c, d2),
            Form::Angle(a) => (c, c * a.to_radians().tan()),
        }
    }
    fn name(self) -> String {
        match self {
            Form::Equal => "equal".into(),
            Form::Distances(d2) => format!("dist2={d2}"),
            Form::Angle(a) => format!("angle={a}"),
        }
    }
}

struct Row {
    label: String,
    verdict: String,
    ok: bool,
}

/// One blob case: chamfer `c` (form `form`) on the rims `rims` (`F2.C1` top, `F2.C0` bottom), `chain` = tangent propagation.
fn blob_case(kind: &str, form: Form, c: f64, rims: &[&str], chain: bool) -> Row {
    legs_case(kind, &|x| doc(kind, x), H, form, c, rims, chain)
}

/// [`blob_case`] on any outline: `mk(extra)` is the part document with the features `extra` after the extrude of wall height `hgt`.
fn legs_case(kind: &str, mk: &dyn Fn(&str) -> String, hgt: f64, form: Form, c: f64, rims: &[&str], chain: bool) -> Row {
    let rl = match rims { [r] if *r == "F2.C1" => "top", [r] if *r == "F2.C0" => "bottom", _ => "both" };
    let label = format!("{kind} {} c={c} rim={rl} chain={}", form.name(), if chain { "on" } else { "off" });
    let b0 = regen_doc(&mk("")).0.expect("base");
    let e: Vec<String> = rims.iter().flat_map(|r| picks(&b0, r)).collect();
    let chain_s = if chain { r#","propagate":true"# } else { "" };
    let f = match form {
        Form::Equal => format!(r#",{{"id":"F3","type":"chamfer","distance":{c}{chain_s},"edges":[{}]}}"#, e.join(",")),
        Form::Distances(d2) => format!(r#",{{"id":"F3","type":"chamfer","chamferType":"distances","distance":{c},"distance2":{d2},"face":"{}"{chain_s},"edges":[{}]}}"#, rims[0], e.join(",")),
        Form::Angle(a) => format!(r#",{{"id":"F3","type":"chamfer","chamferType":"angle","distance":{c},"angle":{a},"face":"{}"{chain_s},"edges":[{}]}}"#, rims[0], e.join(",")),
    };
    // both rims with different `face` names is not one feature: legs forms take one named face, so run both rims as two features
    let f = if rims.len() == 2 && !matches!(form, Form::Equal) {
        let mut s = String::new();
        for (i, r) in rims.iter().enumerate() {
            let e = picks(&b0, r).join(",");
            let (ty, extra) = match form {
                Form::Distances(d2) => ("distances", format!(r#""distance2":{d2},"#)),
                Form::Angle(a) => ("angle", format!(r#""angle":{a},"#)),
                Form::Equal => unreachable!(),
            };
            s += &format!(r#",{{"id":"F{}","type":"chamfer","chamferType":"{ty}","distance":{c},{extra}"face":"{r}"{chain_s},"edges":[{e}]}}"#, 3 + i);
        }
        s
    } else {
        f
    };
    // the second feature's picks must be taken on the body after the first; regenerate for it
    let (out, errs) = if rims.len() == 2 && !matches!(form, Form::Equal) {
        let first = {
            let (ty, extra) = match form {
                Form::Distances(d2) => ("distances", format!(r#""distance2":{d2},"#)),
                Form::Angle(a) => ("angle", format!(r#""angle":{a},"#)),
                Form::Equal => unreachable!(),
            };
            format!(r#",{{"id":"F3","type":"chamfer","chamferType":"{ty}","distance":{c},{extra}"face":"{}"{chain_s},"edges":[{}]}}"#, rims[0], picks(&b0, rims[0]).join(","))
        };
        let (b1, e1) = regen_doc(&mk(&first));
        match b1.filter(|_| e1.is_empty()) {
            None => (None, e1),
            Some(b1) => {
                let (ty, extra) = match form {
                    Form::Distances(d2) => ("distances", format!(r#""distance2":{d2},"#)),
                    Form::Angle(a) => ("angle", format!(r#""angle":{a},"#)),
                    Form::Equal => unreachable!(),
                };
                let second = format!(r#"{first},{{"id":"F4","type":"chamfer","chamferType":"{ty}","distance":{c},{extra}"face":"{}"{chain_s},"edges":[{}]}}"#, rims[1], picks(&b1, rims[1]).join(","));
                regen_doc(&mk(&second))
            }
        }
    } else {
        let _ = &f;
        regen_doc(&mk(&f))
    };
    let Some(o) = out.filter(|_| errs.is_empty()) else {
        // both rims: the wall legs of the two chamfers add up to more than the wall is high, which is a refusal by name
        let (_, wall) = form.legs(c);
        if rims.len() == 2 && 2.0 * wall > hgt && errs.iter().all(|e| e.contains("blendTooLarge") && e.contains("the wall under this rim")) {
            return Row { label, verdict: "REFUSED by name (the two wall legs exceed the wall height)".into(), ok: true };
        }
        return Row { label, verdict: format!("REFUSED {}", errs.join(" ").chars().take(260).collect::<String>()), ok: false };
    };
    let issues = ck_check::validate(&o, 1e-6);
    if !issues.is_empty() {
        let t = issues.iter().take(3).map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect::<Vec<_>>().join("; ");
        return Row { label, verdict: format!("BUILT, INVALID ({} issues: {t})", issues.len()), ok: false };
    }
    // the display mesh: every face meshes and the mesh encloses the volume the solid has
    {
        let m = ck_tess::mesh::tessellate(&o).mesh;
        if !m.failed.is_empty() {
            return Row { label, verdict: format!("BUILT, MESH FAILED faces {:?} {:?}", m.failed, m.failed_why), ok: false };
        }
        let p = &m.positions;
        let mut mv = 0.0f64;
        for t in 0..m.num_tris() {
            let q = |k: usize| [p[9 * t + k] as f64, p[9 * t + k + 1] as f64, p[9 * t + k + 2] as f64];
            let (a, b2, c3) = (q(0), q(3), q(6));
            mv += (a[0] * (b2[1] * c3[2] - b2[2] * c3[1]) - a[1] * (b2[0] * c3[2] - b2[2] * c3[0]) + a[2] * (b2[0] * c3[1] - b2[1] * c3[0])) / 6.0;
        }
        if (mv - vol(&o)).abs() > 2e-3 * vol(&o) {
            return Row { label, verdict: format!("BUILT, MESH OPEN: mesh volume {mv:.2} against {:.2}", vol(&o)), ok: false };
        }
    }
    let (d1, d2) = form.legs(c);
    let want = estimate(&b0, rims, d1, d2, hgt, 0.25);
    let got = vol(&b0) - vol(&o);
    let pct = 100.0 * (got - want) / want;
    let ok = (got - want).abs() <= 0.01 * want + 5e-6 * vol(&b0);
    Row { label, verdict: format!("built, valid, removed {got:.1} vs estimate {want:.1} ({pct:+.2}%){}", if ok { "" } else { "  VOLUME OFF" }), ok }
}

fn report(rows: &[Row]) {
    for r in rows {
        eprintln!("SWEEP {}: {}", r.label, r.verdict);
    }
    let bad: Vec<&Row> = rows.iter().filter(|r| !r.ok).collect();
    assert!(bad.is_empty(), "{} of {} cases failed:\n{}", bad.len(), rows.len(), bad.iter().map(|r| format!("{}: {}", r.label, r.verdict)).collect::<Vec<_>>().join("\n"));
}

const TOP: [&str; 1] = ["F2.C1"];
const BOT: [&str; 1] = ["F2.C0"];
const BOTH: [&str; 2] = ["F2.C1", "F2.C0"];

/// Always on: a few sizes on the top, bottom and both rims, chain on and off.
#[test]
fn blob_chamfer_fast_subset() {
    let mut rows = vec![];
    for c in [1.0, 3.7, 10.0] {
        for chain in [false, true] {
            rows.push(blob_case("spline", Form::Equal, c, &TOP, chain));
        }
    }
    rows.push(blob_case("spline", Form::Equal, 5.0, &BOT, false));
    rows.push(blob_case("spline", Form::Equal, 5.0, &BOTH, true));
    rows.push(blob_case("spline", Form::Distances(2.0), 4.0, &TOP, false));
    rows.push(blob_case("spline", Form::Angle(30.0), 4.0, &TOP, false));
    // (cap distance, wall distance) = (2, 1), (1, 2), (8, 2)
    for (c, d2) in [(2.0, 1.0), (1.0, 2.0), (8.0, 2.0)] {
        rows.push(blob_case("spline", Form::Distances(d2), c, &TOP, false));
        rows.push(blob_case("spline", Form::Distances(d2), c, &BOT, true));
    }
    rows.push(blob_case("spline", Form::Distances(2.0), 1.0, &BOTH, false));
    rows.push(blob_case("spline", Form::Angle(60.0), 3.0, &TOP, true));
    rows.push(blob_case("spline", Form::Angle(30.0), 5.0, &BOTH, false));
    report(&rows);
}

/// The full grid: sizes x rims x chain for the equal chamfer, the cv spline at three sizes, the two legs forms.
#[test]
fn blob_chamfer_full_grid() {
    if std::env::var_os("CHAMFER_SWEEP_FULL").is_none() {
        return;
    }
    let mut rows = vec![];
    for c in [0.5, 1.0, 2.0, 3.7, 5.0, 7.0, 10.0, 15.0, 20.0, 24.9] {
        for rims in [&TOP[..], &BOT[..], &BOTH[..]] {
            for chain in [false, true] {
                rows.push(blob_case("spline", Form::Equal, c, rims, chain));
            }
        }
    }
    for c in [5.0, 10.0, 15.0] {
        for rims in [&TOP[..], &BOT[..], &BOTH[..]] {
            for chain in [false, true] {
                rows.push(blob_case("cvspline", Form::Equal, c, rims, chain));
            }
        }
    }
    for form in [Form::Distances(2.0), Form::Distances(8.0), Form::Angle(30.0), Form::Angle(60.0)] {
        for c in [1.0, 3.0, 5.0, 10.0] {
            for rims in [&TOP[..], &BOT[..], &BOTH[..]] {
                for chain in [false, true] {
                    rows.push(blob_case("spline", form, c, rims, chain));
                }
            }
        }
    }
    report(&rows);
}

// ---------------------------------------------------------------------------------------------------------------------------
// D shape and circle with flat

use spline_corner_support as sup;

fn corner_row(sh: &sup::Shape, label: &str, rims: &[&str], chamfer: bool, s: f64, vert: Option<(f64, bool)>, together: bool) -> Row {
    let o = sup::run(sh, rims, chamfer, s, vert, together);
    match sup::judge(sh, rims, chamfer, s, vert, together, &o) {
        Ok(()) => Row { label: format!("{} {label}", sh.name), verdict: format!("built, valid, volume ok ({:.2}s)", o.secs), ok: true },
        Err(e) => Row { label: format!("{} {label}", sh.name), verdict: format!("FAIL {}", e.chars().take(300).collect::<String>()), ok: false },
    }
}

fn corner_shapes() -> Vec<sup::Shape> {
    vec![sup::d_shape("D-sharp", 60.0, 18.0, 8), sup::circle_flat("circle-flat", 25.0, 0.6, 12)]
}

/// Rim only, vertical only, rim + vertical in one feature, vertical then rim, on the D and the circle with a flat.
#[test]
fn d_and_circle_flat_chamfers() {
    let mut rows = vec![];
    for sh in corner_shapes() {
        for s in [0.5, 1.0, 2.0, 5.0] {
            for (rl, rims) in [("top", &TOP[..]), ("bottom", &BOT[..]), ("both", &BOTH[..])] {
                rows.push(corner_row(&sh, &format!("rim chamfer {s} {rl}"), rims, true, s, None, false));
            }
            rows.push(corner_row(&sh, &format!("vertical chamfer {s}"), &[], true, s, Some((s, true)), false));
            rows.push(corner_row(&sh, &format!("rim+vertical chamfer {s} one feature"), &TOP, true, s, Some((s, true)), true));
            rows.push(corner_row(&sh, &format!("vertical chamfer {s} then top rim chamfer {s}"), &TOP, true, s, Some((s, true)), false));
        }
        // unequal: vertical bigger than the rim, vertical then rim
        for (rv, rr) in [(2.0, 0.5), (2.0, 1.0), (5.0, 1.0)] {
            rows.push(corner_row(&sh, &format!("vertical chamfer {rv} then top rim chamfer {rr}"), &TOP, true, rr, Some((rv, true)), false));
            rows.push(corner_row(&sh, &format!("vertical chamfer {rv} then top rim round {rr}"), &TOP, false, rr, Some((rv, true)), false));
            rows.push(corner_row(&sh, &format!("vertical round {rv} then top rim chamfer {rr}"), &TOP, true, rr, Some((rv, false)), false));
        }
    }
    report(&rows);
}

/// Two-distance and distance-and-angle chamfers on the rim of the D and the circle with a flat: the rim's two sharp corners are
/// mitred (every edge of the rim is picked). Held to the same independent estimate as the blob.
#[test]
fn d_and_circle_flat_unequal_chamfers() {
    let mut rows = vec![];
    for sh in corner_shapes() {
        let mk = |x: &str| sup::doc(&sh, x);
        for (form, c) in [(Form::Distances(1.0), 2.0), (Form::Distances(2.0), 1.0), (Form::Distances(1.5), 5.0), (Form::Angle(30.0), 3.0), (Form::Angle(60.0), 1.0)] {
            for rims in [&TOP[..], &BOT[..], &BOTH[..]] {
                rows.push(legs_case(&sh.name, &mk, sup::H, form, c, rims, false));
            }
        }
    }
    report(&rows);
}
