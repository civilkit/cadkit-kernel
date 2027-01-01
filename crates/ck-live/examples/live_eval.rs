//! Blended frames against real rebuilds, from the bodies `live_dump` wrote: `live_eval <dir> [--only text] [--samples n] [--even] [-v]`.
//! `--even`: samples at even places (the ends, the middle, the quarters ...), not where the path asks for them.
use ck_live::{canon, path::PROVEN, Kind, Path};
use ck_topo::body::Body;
use ck_topo::codec::{self, R};
use std::collections::BTreeMap;
use std::rc::Rc;
fn load(p: &std::path::Path) -> Option<(String, Vec<(f64, String, Rc<Body>)>)> {
    let z = std::fs::read(p).ok()?;
    let mut r = R::new(&z);
    let name = r.str().ok()?;
    let mut v = vec![];
    while !r.at_end() {
        let (s, e) = (r.f64().ok()?, r.str().ok()?);
        let n = r.u32().ok()? as usize;
        v.push((s, e, Rc::new(codec::decode(r.bytes(n).ok()?).ok()?)));
    }
    Some((name, v))
}
/// How far corner `v` is from its place in the rebuilt body `b`; a corner that only cuts a curve between two faces may be anywhere on it.
fn apart(x: &Body, b: &Body, v: ck_topo::body::VertexId) -> f64 {
    let (p, d) = (x.vertex(v).p, (x.vertex(v).p - b.vertex(v).p).len());
    if d < 1e-5 {
        return d;
    }
    let es: Vec<_> = b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
    let fs = |e| { let mut f = b.edge_faces(e); f.sort(); f };
    if es.len() != 2 || fs(es[0]) != fs(es[1]) || es.iter().any(|&e| !matches!(b.edge(e).curve, ck_geom::curve::Curve::BSpline(_))) {
        return d;
    }
    es.iter().map(|&e| { let e = b.edge(e); (e.curve.eval(e.curve.closest_param(p).clamp(e.t0, e.t1)) - p).len() }).fold(f64::INFINITY, f64::min)
}

/// Largest distance of a vertex of `a` from the nearest one of `b`.
fn nearest(a: &Body, b: &Body) -> f64 {
    a.vertex_ids().map(|v| b.vertex_ids().map(|w| (a.vertex(v).p - b.vertex(w).p).len()).fold(f64::INFINITY, f64::min)).fold(0.0, f64::max)
}
fn pct(v: &mut Vec<f64>, p: f64) -> f64 {
    v.sort_by(|a, b| a.total_cmp(b));
    if v.is_empty() { f64::NAN } else { v[((v.len() as f64 * p) as usize).min(v.len() - 1)] }
}
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let arg = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
    let (only, max, v) = (arg("--only").unwrap_or_default(), arg("--samples").map_or(5, |x| x.parse().unwrap()), a.iter().any(|x| x == "-v"));
    let mut files: Vec<_> = std::fs::read_dir(&a[1]).unwrap().map(|x| x.unwrap().path()).filter(|p| p.extension().map_or(false, |e| e == "bin")).collect();
    files.sort_by_key(|p| p.file_stem().unwrap().to_string_lossy().parse::<usize>().unwrap_or(0));
    let (mut n, mut same, mut proven, mut wrong, mut edits, mut all_same) = (0, 0, 0, 0, 0, 0);
    let (mut lost, mut tm, mut tadd) = (BTreeMap::<String, usize>::new(), vec![], vec![]);
    let (mut wv, mut wm, mut builds) = (0f64, 0f64, 0usize);
    let even = a.iter().any(|x| x == "--even");
    let meshes = a.iter().any(|x| x == "--mesh");
    let (mut fresh, mut folded, mut tfresh, mut mesh_n, mut mesh_bad, mut mesh_w) = (0, 0, vec![], 0, 0, 0f64);
    for f in files {
        let Some((name, bodies)) = load(&f) else { continue };
        if !name.contains(&only) || bodies.len() < 10 {
            continue;
        }
        edits += 1;
        let t_all = std::time::Instant::now();
        // the real volumes and areas, integrated once and kept beside the bodies
        let mf = f.with_extension("mass");
        let real: Vec<(f64, f64)> = match std::fs::read_to_string(&mf) {
            Ok(t) => t.lines().map(|l| l.split_once(' ').map(|(a, b)| (a.parse().unwrap(), b.parse().unwrap())).unwrap()).collect(),
            _ => {
                let v: Vec<_> = bodies.iter().map(|b| ck_topo::mass::mass_props(&b.2)).map(|m| (m.volume, m.area)).collect();
                let _ = std::fs::write(&mf, v.iter().map(|m| format!("{:e} {:e}\n", m.0, m.1)).collect::<String>());
                v
            }
        };
        let topo: Vec<u64> = bodies.iter().map(|b| canon::topo_hash(&b.2) ^ canon::hash(b.1.as_bytes())).collect();
        if topo.iter().all(|t| *t == topo[0]) {
            all_same += 1;
        }
        let mut p = Path::default();
        let mut used = vec![];
        let mut tneed = 0.0;
        for k in 0..max {
            let t = std::time::Instant::now();
            // (enough: every gap is proven at its middle)
            if !even && used.len() >= 4 && p.samples().windows(2).all(|w| p.would_prove(0.5 * (w[0].s + w[1].s))) {
                break;
            }
            let places = if even { vec![[0.5, 0.0, 1.0, 0.25, 0.75, 0.125, 0.875][k.min(6)]] } else { p.need(0.0, 1.0, 0.37) };
            let Some(want) = places.into_iter().find_map(|s| {
                let i = (0..bodies.len()).min_by(|&i, &j| (bodies[i].0 - s).abs().total_cmp(&(bodies[j].0 - s).abs()))?;
                (!used.contains(&i)).then_some(i)
            }) else { break };
            used.push(want);
            tneed += t.elapsed().as_secs_f64() * 1e3;
            let t = std::time::Instant::now();
            p.add(bodies[want].0, bodies[want].2.clone(), &bodies[want].1);
            // (as a caller does it: frames while the samples still come in)
            let t1 = t.elapsed();
            p.frame(0.37, false, None, true);
            builds += 1;
            tadd.push(t1.as_secs_f64() * 1e3);
        }
        let mut line = vec![];
        let mut since = None;
        for (i, b) in bodies.iter().enumerate() {
            if used.contains(&i) {
                continue;
            }
            n += 1;
            let s = b.0;
            let _ = p.frame(s, false, None, true);
            let t = std::time::Instant::now();
            let fr = p.frame(s, true, since, false);
            let ms = t.elapsed().as_secs_f64() * 1e3;
            tm.push(ms);
            since = Some(fr.no);
            if let Some(m) = &fr.mesh {
                fresh += m.fresh as usize;
                folded += m.folded as usize;
                if m.fresh > 0 {
                    tfresh.push(*tm.last().unwrap());
                }
            }
            if meshes && fr.proven && fr.group == p.frame(s, false, None, false).group {
                let vol = |p: &[f32]| p.chunks_exact(9).map(|c| { let v = |i: usize| ck_geom::Vec3::new(c[i] as f64, c[i + 1] as f64, c[i + 2] as f64); (v(0).dot(v(3).cross(v(6))) / 6.0, (v(3) - v(0)).cross(v(6) - v(0)).len() * 0.5) }).fold((0.0, 0.0), |a, b| (a.0 + b.0, a.1 + b.1));
                let (x, y) = (vol(&p.frame(s, true, None, false).mesh.unwrap().positions), vol(&ck_tess::mesh::tessellate(&b.2).mesh.positions));
                let d = ((x.0 - y.0) / y.0).abs().max(((x.1 - y.1) / y.1).abs());
                mesh_n += 1;
                mesh_w = mesh_w.max(d);
                if d > 2e-3 {
                    mesh_bad += 1;
                    println!("   {name} {} s={s} MESH off by {d:.1e} (volume {} {}, area {} {})", f.file_name().unwrap().to_string_lossy(), x.0, y.0, x.1, y.1);
                }
            }
            let pr = p.frame(s, false, None, true);
            let m = &real[i];
            let rel = |a: f64, b: f64| (a - b).abs() / b.abs().max(1e-9);
            let (dv, da) = (rel(pr.volume, m.0), rel(pr.area, m.1));
            // the largest vertex distance, with the frame in the rebuild's arenas
            let al = fr.body.as_ref().and_then(|x| canon::align(&b.2, x));
            let dm = al.as_ref().map_or_else(|| fr.body.as_ref().map_or(f64::INFINITY, |x| nearest(x, &b.2).max(nearest(&b.2, x))), |x| b.2.vertex_ids().map(|v| apart(x, &b.2, v)).fold(0.0, f64::max));
            let st = fr.topo == topo[i];
            let near = |i: usize| used.iter().filter(|&&u| topo[u] == topo[i]).count();
            if st {
                same += 1;
            }
            let good = st && dv < 1e-6 && da < 1e-6 && dm < 1e-5;
            if v && st && dm < 1e-5 && matches!(pr.why, Some("edges leave their faces" | "an edge vanishes" | "a curve leaves its faces")) {
                // a hold for nothing: which edge
                let g = &p.groups[pr.group];
                let b = pr.body.as_ref().unwrap();
                for e in b.edge_ids() {
                    let ed = b.edge(e);
                    let had = g.cols.iter().map(|c| ck_live::check::edge_slack(&c.body, e)).fold(0.0, f64::max);
                    let off = |t: f64| b.edge_faces(e).iter().map(|f| b.face(*f).surface.closest_point(ed.curve.eval(t)).2.dist(ed.curve.eval(t))).fold(0.0, f64::max);
                    let ends = (ed.curve.eval(ed.t0) - b.vertex(ed.v0).p).len().max((ed.curve.eval(ed.t1) - b.vertex(ed.v1).p).len());
                    let d = ck_live::check::edge_slack(b, e);
                    if d > 1.5 * had + 1e-6 || ed.t1 <= ed.t0 {
                        line.push(format!("      E{} {} on {:?} slack {d:.0e} had {had:.0e} curve off {:.0e} ends {ends:.0e} t {:.4}..{:.4} free={}", e.idx(), ed.curve.kind(), b.edge_faces(e).iter().map(|f| b.face(*f).surface.kind()).collect::<Vec<_>>(), off(ed.t0).max(off(ed.t1)).max(off(0.5 * (ed.t0 + ed.t1))), ed.t0, ed.t1, g.free.iter().any(|f| f.e == e)));
                    }
                }
            }
            if pr.proven {
                proven += 1;
                wv = wv.max(dv.max(da));
                wm = wm.max(dm);
                if !good {
                    wrong += 1;
                    // which faces, and by how much
                    let mut b = p.frame(s, false, None, true).body.unwrap().as_ref().clone();
                    ck_live::conform::resolve(&mut b, &p.groups[fr.group].free);
                    for e in b.edge_ids() {
                        let ed = b.edge(e);
                        let ts: Vec<f64> = (0..=97).map(|k| ed.t0 + (ed.t1 - ed.t0) * k as f64 / 97.0).collect();
                        let off = |b: &Body, t: f64| b.edge_faces(e).iter().map(|f| b.face(*f).surface.closest_point(ed.curve.eval(t)).2.dist(ed.curve.eval(t))).fold(0.0, f64::max);
                        let trim = |t: f64| b.edge_coedges(e).iter().filter_map(|&c| { let q = b.coedge(c).pcurve.as_ref()?.eval(t); Some(b.face(b.coedge_face(c)).surface.eval(q.x, q.y).dist(ed.curve.eval(t))) }).fold(0.0, f64::max);
                        let (x, y) = (ts.iter().map(|&t| off(&b, t)).fold(0.0, f64::max), ts.iter().map(|&t| trim(t)).fold(0.0, f64::max));
                        if x.max(y) > 1e-6 {
                            println!("       {:?}", ts.iter().map(|&t| format!("{:.0e}", off(&b, t))).collect::<Vec<_>>().join(" "));
                            println!("       {:?} {:?}", ed.t0, b.edge_faces(e).iter().map(|f| format!("{:?}", b.face(*f).surface)).collect::<Vec<_>>());
                            println!("       {:?} {:?}", b.vertex(ed.v0).p, b.vertex(ed.v1).p);
                            println!("     edge {} {} {:?} off {x:.1e} trim {y:.1e} free={}", e.idx(), ed.curve.kind(), b.edge_faces(e).iter().map(|f| b.face_id_str(*f)).collect::<Vec<_>>(), p.groups[fr.group].free.iter().any(|f| f.e == e));
                        }
                    }
                    for x in b.face_ids() {
                        let m = |b: &Body, f| ck_topo::mass::faces_moments(b, &[f], ck_geom::Vec3::ZERO).area;
                        let id = b.face_id_str(x);
                        let own = m(&b, x);
                        let d = bodies[i].2.face_ids().filter(|y| bodies[i].2.face_id_str(*y) == id).map(|y| m(&bodies[i].2, y)).min_by(|p, q| (p - own).abs().total_cmp(&(q - own).abs()));
                        if d.map_or(true, |d| (d - own).abs() > 1e-6 * own) {
                            println!("     {id} area {own} here, {d:?} rebuilt; edges {:?}", b.face_edges(x).iter().map(|e| b.edge(*e).curve.kind()).collect::<Vec<_>>());
                        }
                    }
                }
            } else {
                *lost.entry(format!("{}{}", if topo.iter().all(|t| *t == topo[0]) { "same: " } else { "changes: " }, pr.why.unwrap_or("?"))).or_default() += 1;
            }
            line.push(format!("   s={s:.4} {:?}{} {:.2} ms fresh={} err={:.1e} dv={dv:.1e} da={da:.1e} dm={dm:.1e}{}{} have={} {}", fr.kind, if pr.proven { "+" } else { "-" }, ms, fr.mesh.as_ref().map_or(0, |m| m.fresh), fr.err, if st { "" } else { " TOPO" }, if pr.proven && !good { " WRONG" } else { "" }, near(i), pr.why.unwrap_or("")));
            let _ = (Kind::None, PROVEN);
        }
        eprintln!("{} {name} need {:.1} ms, all {:.1} s", f.file_stem().unwrap().to_string_lossy(), tneed, t_all.elapsed().as_secs_f64());
        for g in &p.groups {
            for c in g.clear.iter().filter(|c| c.bad.is_some()) {
                let f = |i: usize| { let b = &g.cols[0].body; let f = b.face_ids().nth(i).unwrap(); format!("{}:{}", b.face_id_str(f), b.face(f).surface.kind()) };
                eprintln!("   {name} crossing {:?} in {:?}: {:?}", c.bad, c.at, c.pair.map(|(x, y)| (f(x), f(y))));
            }
        }
        let bad = line.iter().any(|l| l.contains("WRONG"));
        if v || bad {
            println!("{name} {} used={:?} topo={:?}", f.file_name().unwrap().to_string_lossy(), used.iter().map(|&u| bodies[u].0).collect::<Vec<_>>(), topo.iter().map(|t| t % 997).collect::<Vec<_>>());
            for l in line.iter().filter(|l| v || l.contains("WRONG")) {
                println!("{l}");
            }
        }
    }
    println!("edits={edits} (one structure throughout: {all_same}) frames={n} structure right={same} proven={proven} proven wrong={wrong} worst proven dv/da={wv:.1e} vertex={wm:.1e} mm");
    println!("builds an edit {:.2}", builds as f64 / edits.max(1) as f64);
    println!("faces meshed afresh {fresh} (failed {folded}), such frames ms p50={:.2} p90={:.2}; meshes compared {mesh_n}, off by more than 2e-3: {mesh_bad}, worst {mesh_w:.1e}", pct(&mut tfresh, 0.5), pct(&mut tfresh, 0.9));
    println!("frame ms p50={:.3} p90={:.3} max={:.2}; add ms p50={:.2} p90={:.2}", pct(&mut tm, 0.5), pct(&mut tm, 0.9), pct(&mut tm, 1.0), pct(&mut tadd, 0.5), pct(&mut tadd, 0.9));
    for (k, c) in lost {
        println!("  unproven {k}: {c}");
    }
}
