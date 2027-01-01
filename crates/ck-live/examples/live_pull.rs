//! A pull written out as documents (`s \t document \t sample|frame` a line): its frames against rebuilds. `live_pull <file> [-v]`
//! For every frame held for an edge or a curve: the edges that are off, by how much, and what the samples around carry there.
use ck_live::{canon, check, Path};
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_topo::body::Body;
use std::collections::BTreeMap;
use std::rc::Rc;
struct Ex(Brep);
impl FeatureExec for Ex {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, f: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, f)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}
pub fn build(doc: &str) -> Option<(Rc<Body>, String)> {
    let part = ck_model::Part::from_json(&ck_json::parse(doc).ok()?).ok()?;
    let mut ex = Ex(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Some((Rc::new(ex.0.body?), r.errors.iter().map(|e| format!("{}:{};", e.feature, e.error.code)).collect()))
}
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let text = std::fs::read_to_string(&a[1]).unwrap();
    let verbose = a.get(2).is_some();
    let rows: Vec<(f64, &str, &str)> = text.lines().map(|l| { let c: Vec<&str> = l.split('\t').collect(); (c[0].parse().unwrap(), c[1], c[2]) }).collect();
    let mut p = Path::default();
    for r in rows.iter().filter(|r| r.2 == "sample") {
        if let Some((b, e)) = build(r.1) {
            if verbose {
                // the numbered pieces of split faces and the means of the corners they were numbered by
                let mut o = vec![];
                for f in b.face_ids().filter(|f| b.face(*f).name.region.is_some()) {
                    let l = b.lp(b.face(f).loops[0]);
                    let q = l.coedges.iter().fold(ck_geom::Vec3::ZERO, |a, &c| { let e = b.edge(b.coedge(c).edge); a + b.vertex(if b.coedge(c).rev { e.v1 } else { e.v0 }).p }) / l.coedges.len() as f64;
                    o.push(format!("{} {:.10?}", b.face_id_str(f), [q.x, q.y, q.z]));
                }
                o.sort();
                println!("pieces at {:.5}, structure {:x}: {}", r.0, canon::topo_hash(&b) & 0xffff, o.join(" "));
            }
            p.add(r.0, b, &e);
        }
    }
    if verbose {
        // the corners that do not go straight, by sample
        for g in p.groups.iter().filter(|g| g.cols.len() > 3) {
            // the faces that move, by their numbers
            for f in g.cols[0].body.face_ids() {
                let r: Vec<Vec<f64>> = g.cols.iter().filter_map(|c| ck_live::settle::numbers(&c.body.face(f).surface)).collect();
                let xs: Vec<f64> = g.cols.iter().map(|c| c.s).collect();
                if r.len() == xs.len() && r.iter().any(|x| *x != r[0]) && r[0].len() < 12 {
                    println!("face {} {} curved {}: {}", g.cols[0].body.face_id_str(f), g.cols[0].body.face(f).surface.kind(), ck_live::settle::curved(&xs, |k| &r[k][..]), r.iter().map(|x| format!("{x:.9?}")).collect::<Vec<_>>().join(" "));
                }
            }
            for v in g.cols[0].body.vertex_ids() {
                let q: Vec<_> = g.cols.iter().map(|c| c.laid.pts[v.idx()]).collect();
                let off = q.windows(3).map(|w| (w[0] + w[2] - w[1] * 2.0).len()).fold(0.0, f64::max);
                if off > 1e-9 {
                    for e in g.cols[0].body.edge_ids().filter(|e| { let x = g.cols[0].body.edge(*e); x.v0 == v || x.v1 == v }) {
                        println!("  edge {} slides {:?}", e.0, g.slide[g.skin.edge_pt[e.idx()] as usize..][..g.skin.frac[e.idx()].len().min(4)].to_vec());
                        for c in g.cols.iter().take(4) {
                            let x = c.body.edge(e);
                            println!("     {:.3} {:?} {} {}", c.s, x.curve, x.t0, x.t1);
                        }
                    }
                    println!("corner {} second differences to {off:.1e}, slide {}: {}", v.0, g.slide[v.idx()], q.iter().map(|q| format!("{:.7}/{:.7}/{:.7}", q.x, q.y, q.z)).collect::<Vec<_>>().join(" "));
                }
            }
        }
    }
    let mut n: BTreeMap<String, [usize; 2]> = BTreeMap::new();
    for r in rows.iter().filter(|r| r.2 == "frame") {
        let Some((t, e)) = build(r.1) else { continue };
        let f = p.frame(r.0, false, None, true);
        let same = f.topo == canon::topo_hash(&t) ^ canon::hash(e.as_bytes()) || { let mut q = Path::default(); q.add(0.0, t.clone(), &e); q.groups[0].topo == f.topo };
        let m = ck_topo::mass::mass_props(&t);
        let (dv, da) = ((f.volume / m.volume - 1.0).abs(), (f.area / m.area - 1.0).abs());
        let right = same && dv < 1e-6 && da < 1e-6;
        let why = if f.proven { "PROVEN" } else { f.why.unwrap_or("?") };
        n.entry(why.to_string()).or_default()[right as usize] += 1;
        if f.proven && !same {
            // what the rebuild has that the frame does not
            let kinds = |b: &Body| {
                let mut n: BTreeMap<String, i32> = BTreeMap::new();
                for e in b.edge_ids() {
                    let mut f: Vec<String> = b.edge_faces(e).iter().map(|f| b.face_id_str(*f).to_string()).collect();
                    f.sort();
                    let ed = b.edge(e);
                    let on = |v| b.edge_ids().filter(|x| b.edge(*x).v0 == v || b.edge(*x).v1 == v).count();
                    let mut ways: Vec<String> = b.edge_coedges(e).iter().map(|c| format!("{}{}{}", b.face_id_str(b.coedge_face(*c)), if b.coedge(*c).rev { "-" } else { "+" }, b.coedge(*c).pcurve.as_ref().map_or("none", |p| if matches!(p, ck_geom::curve2::Curve2::BSpline(_)) { "spline" } else { "other" }))).collect();
                    ways.sort();
                    *n.entry(format!("{} {} ends {} {} {}", ed.curve.kind(), f.join("|"), on(ed.v0), on(ed.v1), ways.join(" "))).or_default() += 1;
                }
                b.face_ids().for_each(|f| *n.entry(format!("face {}", b.face_id_str(f))).or_default() += 1);
                n
            };
            let (x, y) = (kinds(f.body.as_ref().unwrap()), kinds(&t));
            let d: Vec<String> = x.keys().chain(y.keys()).collect::<std::collections::BTreeSet<_>>().into_iter().filter(|k| x.get(*k) != y.get(*k)).map(|k| format!("{k}: {} -> {}", x.get(k).unwrap_or(&0), y.get(k).unwrap_or(&0))).collect();
            println!("  rebuild: {}; body structure {}, errors {e:?}", d.join(", "), f.body.as_ref().map(|b| canon::topo_hash(b)) == Some(canon::topo_hash(&t)));
            let rings = |b: &Body| {
                let mut o: Vec<String> = b.face_ids().map(|f| format!("{}: {}", b.face_id_str(f), b.face(f).loops.iter().map(|&l| b.lp(l).coedges.iter().map(|&c| { let e = b.coedge(c).edge; let mut g: Vec<String> = b.edge_faces(e).iter().map(|g| b.face_id_str(*g).to_string()).collect(); g.sort(); format!("{}{}", if b.coedge(c).rev { "-" } else { "+" }, g.join("|")) }).collect::<Vec<_>>().join(" ")).collect::<Vec<_>>().join(" / "))).collect();
                o.sort();
                o
            };
            let (x, y) = (rings(f.body.as_ref().unwrap()), rings(&t));
            x.iter().zip(&y).filter(|(a, b)| a != b).take(3).for_each(|(a, b)| println!("    frame   {a}\n    rebuild {b}"));
        }
        if verbose || f.proven && !right {
            println!("{:.5} {why}: err {:.1e} same {same} dv {dv:.1e} da {da:.1e}", r.0, f.err);
        }
        if verbose && !f.proven && why.contains("leave") {
            let g = &p.groups[f.group];
            let Some(b) = &f.body else { continue };
            for e in b.edge_ids() {
                let d = check::edge_slack(b, e);
                let own: Vec<f64> = g.cols.iter().map(|c| check::edge_slack(&c.body, e)).collect();
                if d > 1e-6 + 1.5 * own.iter().fold(0.0, |a: f64, b| a.max(*b)) {
                    let fs: Vec<String> = b.edge_faces(e).iter().map(|f| format!("{} {}", b.face_id_str(*f), b.face(*f).surface.kind())).collect();
                    let ed = b.edge(e);
                    for (v, t) in [(ed.v0, ed.t0), (ed.v1, ed.t1)] {
                        let q = b.vertex(v).p;
                        let on: std::collections::BTreeSet<String> = b.edge_ids().filter(|x| b.edge(*x).v0 == v || b.edge(*x).v1 == v).flat_map(|x| b.edge_faces(x).to_vec()).map(|f| {
                            let sf = &b.face(f).surface;
                            let (u, w) = sf.closest_param(q);
                            format!("{} {} {:.0e}", b.face_id_str(f), sf.kind(), sf.eval(u, w).dist(q))
                        }).collect();
                        println!("      end {:.1e} from its corner {:.4?}; corner on {:?}", ed.curve.eval(t).dist(q), [q.x, q.y, q.z], on);
                    }
                    println!("    {} of {}: off {d:.1e}, samples {}", b.edge(e).curve.kind(), fs.join(" | "), own.iter().map(|x| format!("{x:.0e}")).collect::<Vec<_>>().join(" "));
                }
            }
        }
    }
    println!("{}: {}", a[1], n.iter().map(|(k, v)| format!("{k}: {} right, {} not", v[1], v[0])).collect::<Vec<_>>().join("; "));
}
