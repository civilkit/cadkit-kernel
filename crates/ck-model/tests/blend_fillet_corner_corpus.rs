//! Corners of two extrudes rounded in separate fillet features, against one fillet feature of all their edges: every
//! ordered split of the edges into features, with `propagate` (the app's default) and without. A split gives the part one
//! feature gives (the same face count and kinds, volume, area, validity and clean display mesh) with no warning, or it is
//! built as before and says so with `filletCornerStep`; it never differs silently. `CORPUS=1` prints the table.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

fn rect(id: &str, a: (f64, f64), b: (f64, f64)) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{},"y":{}}},{{"id":"p2","x":{},"y":{}}},{{"id":"p3","x":{},"y":{}}},{{"id":"p4","x":{},"y":{}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#,
        a.0, a.1, b.0, a.1, b.0, b.1, a.0, b.1
    )
}

/// A block (sketch x, y from `a` to `b`, height `h`) and a second one added on it (`c` to `d`, height `k`); a sketch's y
/// is the part's -z, heights are along y.
fn two(a: (f64, f64), b: (f64, f64), h: f64, c: (f64, f64), d: (f64, f64), k: f64) -> String {
    format!(
        r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":{h}}},{},{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":{k}}}"#,
        rect("F1", a, b),
        rect("F4", c, d)
    )
}

fn one(a: (f64, f64), b: (f64, f64), h: f64) -> String {
    format!(r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":{h}}}"#, rect("F1", a, b))
}

fn regen_doc(features: &str) -> (regen::RegenResult, Body) {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#)).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (res, br.body.unwrap())
}

/// The pick of the edge of `b` nearest `p` (its two faces and `p`).
fn pick_at(b: &Body, p: [f64; 3]) -> (String, ck_topo::body::EdgeId) {
    let q = ck_geom::Vec3::new(p[0], p[1], p[2]);
    let e = b
        .edge_ids()
        .filter(|&e| b.edge_faces(e).len() == 2)
        .min_by(|&x, &y| {
            let d = |e| {
                let ed = b.edge(e);
                ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), q).1
            };
            d(x).total_cmp(&d(y))
        })
        .unwrap();
    let fs = b.edge_faces(e);
    (format!(r#"{{"faces":["{}","{}"],"at":[{},{},{}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p[0], p[1], p[2]), e)
}

fn kind(b: &Body, f: ck_topo::body::FaceId) -> String {
    format!("{:?}", b.face(f).surface).split([' ', '{', '(']).next().unwrap_or("").to_string()
}

#[derive(Debug, Clone)]
struct Got {
    errs: Vec<String>,
    warns: Vec<String>,
    faces: usize,
    kinds: Vec<String>,
    volume: f64,
    area: f64,
    faults: usize,
    mesh: Vec<String>,
    small: f64,
}

fn mesh_faults(b: &Body) -> Vec<String> {
    let m = ck_tess::mesh::tessellate(b).mesh;
    let mut out = vec![];
    if !m.failed.is_empty() {
        out.push(format!("failed faces {:?}", m.failed));
    }
    if m.positions.len() == 9 * m.num_tris() {
        let p = |i: usize| ck_geom::Vec3::new(m.positions[3 * i] as f64, m.positions[3 * i + 1] as f64, m.positions[3 * i + 2] as f64);
        let n = |i: usize| ck_geom::Vec3::new(m.normals[3 * i] as f64, m.normals[3 * i + 1] as f64, m.normals[3 * i + 2] as f64);
        let folded = (0..m.num_tris())
            .filter(|&k| {
                let cr = (p(3 * k + 1) - p(3 * k)).cross(p(3 * k + 2) - p(3 * k));
                let vn = n(3 * k) + n(3 * k + 1) + n(3 * k + 2);
                cr.len() > 1e-10 && vn.len() > 1e-9 && cr.normalize().dot(vn.normalize()) < -0.2
            })
            .count();
        if folded > 0 {
            out.push(format!("{folded} folded"));
        }
    }
    let c = ck_tess::mesh::tessellate_check(b).mesh;
    out.extend(ck_check::tessellation::check_mesh_why(b, &c.positions, &c.tri_face, &c.failed, &c.failed_why).into_iter().map(|i| i.code.to_string()));
    out
}

fn got(res: &regen::RegenResult, b: &Body) -> Got {
    let mut kinds: Vec<String> = b.face_ids().map(|f| kind(b, f)).collect();
    kinds.sort();
    let mp = ck_topo::mass::mass_props(b);
    Got {
        errs: res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        warns: res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        faces: b.face_ids().count(),
        kinds,
        volume: mp.volume,
        area: mp.area,
        faults: ck_check::validate_strict(b, 1e-6).len(),
        mesh: mesh_faults(b),
        small: b.face_ids().map(|f| ck_topo::mass::face_area(b, f)).fold(f64::INFINITY, f64::min),
    }
}

/// Every ordered split of `n` letters into more than one non-empty feature.
fn splits(set: &str) -> Vec<Vec<String>> {
    fn rec(left: Vec<char>, cur: Vec<String>, out: &mut Vec<Vec<String>>) {
        if left.is_empty() {
            if cur.len() > 1 {
                out.push(cur);
            }
            return;
        }
        let n = left.len();
        for mask in 1..(1u32 << n) {
            let pick: String = (0..n).filter(|i| mask & (1 << i) != 0).map(|i| left[i]).collect();
            let rest: Vec<char> = (0..n).filter(|i| mask & (1 << i) == 0).map(|i| left[i]).collect();
            let mut next = cur.clone();
            next.push(pick);
            rec(rest, next, out);
        }
    }
    let mut out = vec![];
    rec(set.chars().collect(), vec![], &mut out);
    out
}

#[derive(Debug, PartialEq, Clone, Copy)]
enum Row {
    /// the one-feature part, no warning
    Same,
    /// with `propagate`: a later fillet's tangent chain ran through the end of an earlier round onto other edges, and the
    /// part is the one feature of all the edges rounded gives
    Full,
    /// a corner of two convex edges and a concave one, the concave edge rounded after a convex one: its round rolls along
    /// the earlier round, as the reference engine builds it (built as before, by intent, no warning)
    Rolled,
    /// built otherwise, with `filletCornerStep` (or another warning or error the one feature does not give)
    Warned,
    /// differs from the one feature with nothing said
    Silent,
    /// the one feature itself does not build cleanly: no reference
    NoReference,
}

fn same(g: &Got, want: &Got) -> bool {
    g.errs.is_empty()
        && g.warns.is_empty()
        && g.faces == want.faces
        && g.kinds == want.kinds
        && (g.volume - want.volume).abs() <= 1e-6 * want.volume
        && (g.area - want.area).abs() <= 1e-6 * want.area
        && g.faults <= want.faults
        && g.mesh.len() <= want.mesh.len()
        && g.small >= 0.5 * want.small
}

/// The edges of `base` (other than `picked`) that `out` no longer has: a tangent chain took them.
fn gone(base: &Body, out: &Body, picked: &[ck_topo::body::EdgeId]) -> Vec<String> {
    let mut v = vec![];
    for e in base.edge_ids() {
        let fs = base.edge_faces(e);
        if fs.len() != 2 || base.is_seam(e) || picked.contains(&e) {
            continue;
        }
        let ed = base.edge(e);
        let m = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        let (a, b) = (base.face_id_str(fs[0]), base.face_id_str(fs[1]));
        let pick = format!(r#"{{"faces":["{a}","{b}"],"at":[{},{},{}]}}"#, m.x, m.y, m.z);
        // (an edge of `out` through the midpoint: the edge, or what is left of it)
        let kept = out.edge_ids().any(|x| {
            let ed = out.edge(x);
            ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), m).1 < 1e-6
        });
        if !kept {
            v.push(pick);
        }
    }
    v
}

/// The pick `gone` gives the edge `e` of `base`.
fn pick_mid(base: &Body, e: ck_topo::body::EdgeId) -> String {
    let fs = base.edge_faces(e);
    let ed = base.edge(e);
    let m = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
    format!(r#"{{"faces":["{}","{}"],"at":[{},{},{}]}}"#, base.face_id_str(fs[0]), base.face_id_str(fs[1]), m.x, m.y, m.z)
}

/// The split table of `base` with the edges `edges` (letter, point on the edge), radius `r`. `corners`: the letters of
/// each corner of three edges and which of them are concave.
fn table(name: &str, base: &str, edges: &[(char, [f64; 3])], set: &str, r: f64, corners: &[(&str, &str)]) -> Vec<(String, Row, String)> {
    table_r(name, base, edges, set, (r, r), corners)
}

/// [`table`] with the first feature's radius `rs.0` and the later features' `rs.1` (the one feature: each edge with the
/// radius the split gives it).
fn table_r(name: &str, base: &str, edges: &[(char, [f64; 3])], set: &str, rs: (f64, f64), corners: &[(&str, &str)]) -> Vec<(String, Row, String)> {
    let r = rs.0;
    let (_, b0) = regen_doc(base);
    let picks: Vec<(char, (String, ck_topo::body::EdgeId))> = edges.iter().map(|(c, p)| (*c, pick_at(&b0, *p))).collect();
    let pick = |c: char| picks.iter().find(|x| x.0 == c).unwrap().1 .0.clone();
    let id = |c: char| picks.iter().find(|x| x.0 == c).unwrap().1 .1;
    let mut rows = vec![];
    let set_all = set.to_string();
    let mut sets = vec![set.to_string()];
    if set.len() == 3 {
        let cs: Vec<char> = set.chars().collect();
        for (i, j) in [(0, 1), (0, 2), (1, 2)] {
            sets.push(format!("{}{}", cs[i], cs[j]));
        }
    }
    for extra in ["", r#","propagate":true"#] {
        for set in &sets {
            for split in splits(set) {
                let fillets = |steps: &[Vec<String>]| {
                    let mut f = base.to_string();
                    // (a feature's radius is its edges' radius: the edges its tangent chain adds take it)
                    for (i, es) in steps.iter().enumerate() {
                        let r = if i == 0 { rs.0 } else { rs.1 };
                        f += &format!(r#",{{"type":"fillet","id":"G{}","radius":{r}{extra},"edges":[{}]}}"#, i + 1, es.join(","));
                    }
                    f
                };
                // (each pick carries its radius: the first feature's edges `rs.0`, the others' `rs.1`)
                let with_r = |p: String, r: f64| format!("{},\"radius\":{r}}}", &p[..p.len() - 1]);
                let steps: Vec<Vec<String>> = split.iter().enumerate().map(|(i, s)| s.chars().map(|c| with_r(pick(c), if i == 0 { rs.0 } else { rs.1 })).collect()).collect();
                let (wr, wb) = regen_doc(&fillets(&[steps.concat()]));
                let want = got(&wr, &wb);
                let (gr, gb) = regen_doc(&fillets(&steps));
                let g = got(&gr, &gb);
                let said = !g.errs.is_empty() || g.warns.iter().any(|w| !want.warns.contains(&w.replace(&format!("G{}:", split.len()), "G1:")));
                let clean = want.errs.is_empty() && want.faults == 0 && want.mesh.is_empty();
                // (with `propagate`, an edge of the table's set that no feature picks and the split no longer has was taken by
                // a later feature's tangent chain: it counts as rounded by the last feature)
                let taken: Vec<char> = if extra.is_empty() {
                    vec![]
                } else {
                    let ids: Vec<_> = split.concat().chars().map(id).collect();
                    let more = gone(&b0, &gb, &ids);
                    edges.iter().map(|e| e.0).filter(|c| !split.concat().contains(*c) && more.iter().any(|m| m == &pick_mid(&b0, id(*c)))).collect()
                };
                let index = |c: char| split.iter().position(|s| s.contains(c)).or(taken.contains(&c).then_some(split.len() - 1));
                let rolled = corners.iter().any(|(letters, concave)| {
                    let convex: Vec<usize> = letters.chars().filter(|c| !concave.contains(*c)).filter_map(index).collect();
                    concave.len() == 1 && letters.chars().all(|c| index(c).is_some()) && concave.chars().filter_map(index).any(|k| convex.iter().any(|&x| x < k))
                });
                let whole = || {
                    let (fr, fb) = regen_doc(&fillets(&[set_all.chars().map(|c| with_r(pick(c), if split[0].contains(c) { rs.0 } else { rs.1 })).collect()]));
                    same(&g, &got(&fr, &fb))
                };
                let full = !extra.is_empty() && g.errs.is_empty() && g.warns.is_empty() && (set.len() < set_all.len() && whole() || {
                    let more = gone(&b0, &gb, &split.concat().chars().map(id).collect::<Vec<_>>());
                    !more.is_empty() && {
                        let more: Vec<String> = more.into_iter().map(|p| with_r(p, rs.1)).collect();
                        let (fr, fb) = regen_doc(&fillets(&[[steps.concat(), more].concat()]));
                        same(&g, &got(&fr, &fb))
                    }
                });
                let row = if same(&g, &want) && clean {
                    Row::Same
                } else if full {
                    Row::Full
                } else if said {
                    Row::Warned
                } else if !clean {
                    Row::NoReference
                } else if rolled {
                    Row::Rolled
                } else {
                    Row::Silent
                };
                let tag = format!("{name} r{r}{}{} {}", if rs.1 != rs.0 { format!("/{}", rs.1) } else { String::new() }, if extra.is_empty() { "" } else { " prop" }, split.join(" "));
                let what = format!(
                    "{} faces {:.6} {:?} {:?} faults {} mesh {:?} | one {} faces {:.6} {:?} {:?} faults {} mesh {:?}",
                    g.faces, g.volume, g.errs, g.warns, g.faults, g.mesh, want.faces, want.volume, want.errs, want.warns, want.faults, want.mesh
                );
                if std::env::var("CORPUS").is_ok() {
                    eprintln!("{tag:36} {row:?} {what}");
                }
                rows.push((tag, row, what));
            }
        }
    }
    rows
}

fn check(rows: &[(String, Row, String)]) {
    let bad: Vec<String> = rows.iter().filter(|r| r.1 == Row::Silent || r.1 == Row::NoReference).map(|r| format!("{}: {}", r.0, r.2)).collect();
    assert!(bad.is_empty(), "differs silently: {bad:#?}");
}

/// The step (`blend_fillet_split_table.rs`): `h`, `v` inside edges, `c` the rim ending there.
#[test]
fn step() {
    let base = two((0.0, 0.0), (60.0, 40.0), 10.0, (20.0, 30.0), (100.0, 80.0), 20.0);
    let e = [('h', [40.0, 10.0, -30.0]), ('v', [60.0, 5.0, -30.0]), ('c', [60.0, 10.0, -15.0])];
    let mut rows = vec![];
    for r in [3.0, 1.0] {
        rows.extend(table("step", &base, &e, "chv", r, &[("chv", "hv")]));
    }
    check(&rows);
}

/// A taller block flush with the lower one's side (x = 0) and back: at (0, 10, -20) the lower rim `c` (along z), the upper
/// block's front vertical edge `u` and the inside edge `h` along its foot.
#[test]
fn flush_step() {
    let base = two((0.0, 0.0), (60.0, 40.0), 10.0, (0.0, 20.0), (30.0, 40.0), 20.0);
    let e = [('h', [15.0, 10.0, -20.0]), ('u', [0.0, 15.0, -20.0]), ('c', [0.0, 10.0, -10.0])];
    let mut rows = vec![];
    for r in [3.0, 1.0] {
        rows.extend(table("flush", &base, &e, "chu", r, &[("chu", "h")]));
    }
    // different radii: the first feature 3, the later ones 1
    rows.extend(table_r("flush", &base, &e, "chu", (3.0, 1.0), &[("chu", "h")]));
    check(&rows);
}

/// A boss flush with the plate's front (z = 0), in its middle: at (20, 10, 0) the plate's front rim `f` (along x), the
/// boss's front vertical edge `u` and the inside edge `s` along its side foot; `t` the boss's top front edge.
#[test]
fn flush_boss() {
    let base = two((0.0, 0.0), (60.0, 40.0), 10.0, (20.0, 0.0), (40.0, 20.0), 20.0);
    let e = [('f', [10.0, 10.0, 0.0]), ('u', [20.0, 15.0, 0.0]), ('s', [20.0, 10.0, -10.0]), ('t', [30.0, 20.0, 0.0])];
    let mut rows = vec![];
    for r in [2.0] {
        rows.extend(table("boss", &base, &e, "fus", r, &[("fus", "s")]));
        rows.extend(table("boss", &base, &e, "fut", r, &[("fus", "s")]));
    }
    check(&rows);
}

/// A box's top: its four top edges `a b c d` (three or four features, all convex, four corners).
#[test]
fn box_top() {
    let base = one((0.0, 0.0), (40.0, 30.0), 10.0);
    let e = [('a', [20.0, 10.0, 0.0]), ('b', [40.0, 10.0, -15.0]), ('c', [20.0, 10.0, -30.0]), ('d', [0.0, 10.0, -15.0])];
    let mut rows = vec![];
    rows.extend(table("boxtop", &base, &e, "abcd", 2.0, &[]));
    check(&rows);
}

/// Different heights side by side (an L of two blocks, the second taller and overlapping the first's end, their fronts
/// flush): `h` the inside edge on the lower top along the taller block's side; at its back end the inside edge `v` down
/// the lower block's back and the lower back rim `w` (a step), at its front end the lower front rim `f` and the taller
/// block's front vertical edge `u` (two convex edges and a concave one).
#[test]
fn l_blocks() {
    let base = two((0.0, 0.0), (40.0, 20.0), 8.0, (30.0, 0.0), (60.0, 40.0), 16.0);
    let e = [('h', [30.0, 8.0, -10.0]), ('v', [30.0, 4.0, -20.0]), ('w', [15.0, 8.0, -20.0]), ('f', [15.0, 8.0, 0.0]), ('u', [30.0, 12.0, 0.0])];
    let mut rows = vec![];
    rows.extend(table("L", &base, &e, "hvw", 2.0, &[("hvw", "hv"), ("hfu", "h")]));
    rows.extend(table("L", &base, &e, "hfu", 2.0, &[("hvw", "hv"), ("hfu", "h")]));
    rows.extend(table("L", &base, &e, "hvwu", 2.0, &[("hvw", "hv"), ("hfu", "h")]));
    check(&rows);
}
