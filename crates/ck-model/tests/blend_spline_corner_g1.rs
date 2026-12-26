//! `cornerStyle: "smooth"` on the rim round of an extruded profile with sharp corners (a D, a circle with a flat): the two rim
//! rounds meet in a corner patch tangent to both (`blend/corner_g1.rs`) instead of crossing in a mitre crease. Each result is
//! valid, its display mesh is closed, its volume lies between the mitre's and the equal-radius sphere corner's, and the normals
//! across the patch's boundaries agree to within a degree (the one point where the sharp vertical edge ends in the patch has no
//! normal, so samples within a hair of it are skipped).
//! `SPLINE_G1_PROBE=1` prints the numbers.
mod spline_corner_support;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use spline_corner_support::*;
use std::collections::HashMap;

/// Regenerates the shape with the rim fillet of size `s` on `rim`, in the given corner style (`None`: the field is absent).
fn build(sh: &Shape, rim: &str, s: f64, style: Option<&str>) -> (Option<Body>, Vec<String>) {
    let (b0, _) = regen_doc(&doc(sh, ""));
    let b0 = b0.unwrap();
    let picks = rim.split(',').flat_map(|r| rim_picks(&b0, r, None)).collect::<Vec<_>>().join(",");
    let cs = style.map(|c| format!(r#","cornerStyle":"{c}""#)).unwrap_or_default();
    let extra = format!(r#",{{"id":"F3","type":"fillet","radius":{s},"edges":[{picks}]{cs}}}"#);
    let d = doc(sh, &extra);
    let part = Part::parse(&d).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect())
}

/// Triangle edges of the display mesh that are not shared by exactly two triangles (vertices welded to 1e-4).
fn open_mesh_edges(b: &Body) -> (usize, usize) {
    let t = ck_tess::mesh::tessellate(b);
    let m = &t.mesh;
    let key = |i: usize| ((m.positions[3 * i] * 1e4).round() as i64, (m.positions[3 * i + 1] * 1e4).round() as i64, (m.positions[3 * i + 2] * 1e4).round() as i64);
    let mut cnt: HashMap<((i64, i64, i64), (i64, i64, i64)), i32> = HashMap::new();
    let nt = m.positions.len() / 9;
    for k in 0..nt {
        let v = [key(3 * k), key(3 * k + 1), key(3 * k + 2)];
        for j in 0..3 {
            let (a, c) = (v[j], v[(j + 1) % 3]);
            if a == c {
                continue;
            }
            let e = if a < c { (a, c) } else { (c, a) };
            *cnt.entry(e).or_insert(0) += 1;
        }
    }
    (cnt.values().filter(|&&c| c != 2).count(), m.failed.len())
}

/// Volume of the display mesh (divergence theorem over the triangle soup).
fn mesh_volume(b: &Body) -> f64 {
    let t = ck_tess::mesh::tessellate(b);
    let p = &t.mesh.positions;
    let mut v = 0.0f64;
    for k in 0..p.len() / 9 {
        let q: Vec<[f64; 3]> = (0..3).map(|i| [p[9 * k + 3 * i] as f64, p[9 * k + 3 * i + 1] as f64, p[9 * k + 3 * i + 2] as f64]).collect();
        v += (q[0][0] * (q[1][1] * q[2][2] - q[1][2] * q[2][1]) - q[0][1] * (q[1][0] * q[2][2] - q[1][2] * q[2][0]) + q[0][2] * (q[1][0] * q[2][1] - q[1][1] * q[2][0])) / 6.0;
    }
    v
}

/// The largest angle (degrees) between the normals of the two faces along every edge of the corner patches, and the number of patches.
fn patch_g1(b: &Body, r: f64) -> (f64, usize, usize, usize) {
    let mut worst = 0.0f64;
    let (mut samples, mut skipped) = (0usize, 0usize);
    let mut n = 0;
    for f in b.face_ids() {
        let name = b.face_id_str(f);
        let Some(k) = name.rsplit(".B").next().and_then(|x| x.parse::<u32>().ok()) else { continue };
        if k < 1_000_000 {
            continue;
        }
        n += 1;
        // the one point without a normal: where the sharp vertical edge ends (the vertex shared by the two edges on the walls)
        let mut wall_ends: Vec<ck_topo::body::VertexId> = vec![];
        for &lp in &b.face(f).loops {
            for &c in &b.lp(lp).coedges {
                let e = b.coedge(c).edge;
                let other = b.edge_coedges(e).into_iter().find(|&x| x != c).map(|x| b.face_id_str(b.coedge_face(x)));
                if other.is_some_and(|o| !o.contains(".B")) {
                    wall_ends.extend([b.edge(e).v0, b.edge(e).v1]);
                }
            }
        }
        let cone = wall_ends.iter().copied().find(|v| wall_ends.iter().filter(|x| *x == v).count() == 2);
        for &lp in &b.face(f).loops {
            for &c in &b.lp(lp).coedges {
                let ce = b.coedge(c);
                let ed = b.edge(ce.edge);
                let others: Vec<_> = b.edge_coedges(ce.edge).into_iter().filter(|&x| x != c).collect();
                if others.len() != 1 {
                    continue;
                }
                let o = b.coedge(others[0]);
                let (Some(p1), Some(p2)) = (&ce.pcurve, &o.pcurve) else { continue };
                let fo = b.coedge_face(others[0]);
                for i in 1..40 {
                    let t = ed.t0 + (ed.t1 - ed.t0) * i as f64 / 40.0;
                    let (a, c2) = (p1.eval(t), p2.eval(t));
                    let (n1, n2) = (b.outward_normal(f, a.x, a.y), b.outward_normal(fo, c2.x, c2.y));
                    let pt = ed.curve.eval(t);
                    if cone.is_some_and(|v| b.vertex(v).p.dist(pt) < 0.03 * r) {
                        skipped += 1;
                        continue;
                    }
                    samples += 1;
                    worst = worst.max(n1.dot(n2).clamp(-1.0, 1.0).acos().to_degrees());
                }
            }
        }
    }
    (worst, n, samples, skipped)
}

/// The largest angle (degrees) between the normals of two blend faces across any edge they share (strip to strip at a mitre, strip to
/// patch at a smooth corner), sampled along the edge.
fn max_blend_edge_angle(b: &Body) -> f64 {
    let mut worst = 0.0f64;
    for e in b.edge_ids() {
        let cs = b.edge_coedges(e);
        if cs.len() != 2 {
            continue;
        }
        let names: Vec<String> = cs.iter().map(|&c| b.face_id_str(b.coedge_face(c))).collect();
        if !names.iter().all(|n| n.contains(".B")) {
            continue;
        }
        let ed = b.edge(e);
        for i in 1..30 {
            let t = ed.t0 + (ed.t1 - ed.t0) * i as f64 / 30.0;
            let n: Vec<_> = cs.iter().map(|&c| {
                let uv = b.coedge(c).pcurve.as_ref().unwrap().eval(t);
                b.outward_normal(b.coedge_face(c), uv.x, uv.y)
            }).collect();
            worst = worst.max(n[0].dot(n[1]).clamp(-1.0, 1.0).acos().to_degrees());
        }
    }
    worst
}

fn removed(b0: &Body, b: &Body) -> f64 {
    vol(b0) - vol(b)
}

fn check(sh: &Shape, rim: &str, s: f64) -> String {
    let (b0, _) = regen_doc(&doc(sh, ""));
    let b0 = b0.unwrap();
    let (mit, em) = build(sh, rim, s, None);
    let (sm, es) = build(sh, rim, s, Some("smooth"));
    if !em.is_empty() {
        return "mitre refused".to_string();
    }
    if !es.is_empty() {
        return format!("SMOOTH REFUSED {es:?}");
    }
    let (mit, sm) = (mit.unwrap(), sm.unwrap());
    let bad = ck_check::validate(&sm, 1e-6);
    let (open, failed) = open_mesh_edges(&sm);
    let (g1, np, ns, nk) = patch_g1(&sm, s);
    let (rm, rs) = (removed(&b0, &mit), removed(&b0, &sm));
    let sph = run(sh, &rim.split(',').collect::<Vec<_>>(), false, s, Some((s, false)), true);
    let rsp = sph.body.as_ref().filter(|_| sph.errors.is_empty()).map(|b| removed(&b0, b));
    let mv = mesh_volume(&sm);
    let rel = (mv - vol(&sm)).abs() / vol(&sm);
    let (cm, cs) = (max_blend_edge_angle(&mit), max_blend_edge_angle(&sm));
    format!(
        "crease mitre={:.1}deg smooth={:.4}deg meshvol_rel_err={rel:.2e} valid={} open={open} failed={failed} patches={np} g1={g1:.4}deg over {ns} samples ({nk} skipped at the cone) removed mitre={rm:.5} smooth={rs:.5} diff={:.5} ({:.3}% of mitre) sphere-corner removed={rsp:?}",
        cm,
        cs,
        bad.is_empty(),
        rs - rm,
        100.0 * (rs - rm) / rm
    )
}

#[test]
fn probe() {
    if std::env::var_os("SPLINE_G1_PROBE").is_none() {
        return;
    }
    let shapes = vec![two_flats("two-flats", 50.0, 30.0, 6.0, 8), d_shape("D", 60.0, 18.0, 8), circle_flat("circle-flat", 25.0, 0.6, 12), d_shape("D-shallow", 60.0, 7.0, 8)];
    for sh in &shapes {
        for rim in ["F2.C1", "F2.C0", "F2.C1,F2.C0"] {
            for s in [0.5, 1.0, 2.0, 5.0] {
                println!("G1 {}/{rim}/{s}: {}", sh.name, check(sh, rim, s));
            }
        }
    }
}

/// One case judged: Ok, or why not.
fn judge_smooth(sh: &Shape, rim: &str, s: f64) -> Result<(), String> {
    let (b0, _) = regen_doc(&doc(sh, ""));
    let b0 = b0.unwrap();
    let (mit, em) = build(sh, rim, s, None);
    let (sm, es) = build(sh, rim, s, Some("smooth"));
    if !em.is_empty() {
        // the mitre is refused (size above the acute corner's reach): the smooth corner is refused alike, by name
        return if !es.is_empty() && es.iter().all(|e| e.contains("blendTooLarge")) { Ok(()) } else { Err(format!("mitre refused {em:?} but smooth gave {es:?}")) };
    }
    if !es.is_empty() {
        return Err(format!("smooth refused {es:?}"));
    }
    let (mit, sm) = (mit.unwrap(), sm.unwrap());
    let bad = ck_check::validate(&sm, 1e-6);
    if !bad.is_empty() {
        return Err(format!("invalid {:?}", bad.iter().map(|i| format!("{} {}", i.code, i.detail)).collect::<Vec<_>>()));
    }
    let (open, failed) = open_mesh_edges(&sm);
    if open != 0 || failed != 0 {
        return Err(format!("mesh: {open} open edges, {failed} failed faces"));
    }
    // the display mesh encloses the solid's volume to within the mitre result's own tessellation error plus 1e-3
    let rel = (mesh_volume(&sm) - vol(&sm)).abs() / vol(&sm);
    let rel_mitre = (mesh_volume(&mit) - vol(&mit)).abs() / vol(&mit);
    if rel > rel_mitre + 1e-3 {
        return Err(format!("mesh volume differs from the solid's by {rel:.2e} (the mitre result's mesh: {rel_mitre:.2e})"));
    }
    let (g1, np, ns, _) = patch_g1(&sm, s);
    // every edge between two blend faces of the smooth result is smooth too, while the mitre's crease is plainly visible to the measure
    let (cm, cs) = (max_blend_edge_angle(&mit), max_blend_edge_angle(&sm));
    if cs > 1.0 {
        return Err(format!("a blend-to-blend edge of the smooth result has a {cs:.3} degree crease (the mitre's: {cm:.1})"));
    }
    if np == 0 || ns == 0 {
        return Err("no corner patch measured".into());
    }
    if g1 > 1.0 {
        return Err(format!("normals across the patch differ by {g1:.3} degrees"));
    }
    // the volume: the patch only changes the corner region, its size is that of the corner (bounded by the sphere corner's)
    let (rm, rs) = (removed(&b0, &mit), removed(&b0, &sm));
    let sph = run(sh, &rim.split(',').collect::<Vec<_>>(), false, s, Some((s, false)), true);
    let rsp = sph.body.as_ref().filter(|_| sph.errors.is_empty()).map(|b| removed(&b0, b));
    let slack = 1e-5 * vol(&b0);
    if let Some(rsp) = rsp {
        if rs > rsp + slack {
            return Err(format!("smooth removes {rs:.5}, more than the sphere corner {rsp:.5}"));
        }
    }
    if rs < rm - slack {
        return Err(format!("smooth removes {rs:.5}, less than the mitre {rm:.5}"));
    }
    // (the mitre keeps the intersection of the two rounded solids: the patch lies within a corner cube of it, 2 corners at most)
    let cube = 2.0 * s * s * s;
    if (rs - rm).abs() > cube + slack {
        return Err(format!("smooth removes {rs:.5}, the mitre {rm:.5}: the difference is more than the corner cubes"));
    }
    Ok(())
}

#[test]
fn smooth_corner_builds_and_is_tangent() {
    let shapes = vec![d_shape("D", 60.0, 18.0, 8), circle_flat("circle-flat", 25.0, 0.6, 12), d_shape("D-shallow", 60.0, 7.0, 8), two_flats("two-flats", 50.0, 30.0, 6.0, 8)];
    let mut bad = vec![];
    for sh in &shapes {
        for rim in ["F2.C1", "F2.C0", "F2.C1,F2.C0"] {
            for s in [0.5, 1.0, 2.0, 5.0] {
                if let Err(e) = judge_smooth(sh, rim, s) {
                    bad.push(format!("{}/{rim}/{s}: {e}", sh.name));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

#[test]
fn default_and_mitre_are_identical() {
    let sh = d_shape("D", 60.0, 18.0, 8);
    let (a, ea) = build(&sh, "F2.C1", 2.0, None);
    let (b, eb) = build(&sh, "F2.C1", 2.0, Some("mitre"));
    assert!(ea.is_empty() && eb.is_empty());
    let (a, b) = (a.unwrap(), b.unwrap());
    assert_eq!(vol(&a).to_bits(), vol(&b).to_bits());
    assert_eq!(a.num_faces(), b.num_faces());
}

#[test]
fn chamfer_smooth_is_refused_by_name_and_a_bad_style_is_invalid() {
    let sh = d_shape("D", 60.0, 18.0, 8);
    let (b0, _) = regen_doc(&doc(&sh, ""));
    let picks = rim_picks(&b0.unwrap(), "F2.C1", None).join(",");
    for (ty, field, style, code) in [("chamfer", "distance", "smooth", "unsupported"), ("fillet", "radius", "round", "invalidValue")] {
        let extra = format!(r#",{{"id":"F3","type":"{ty}","{field}":1.0,"edges":[{picks}],"cornerStyle":"{style}"}}"#);
        let (_, errs) = regen_doc(&doc(&sh, &extra));
        assert!(errs.iter().any(|e| e.contains(code)), "{ty} {style}: {errs:?}");
    }
}
