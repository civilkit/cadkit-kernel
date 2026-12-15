//! Review probe: surfaceNet replies checked with an independent evaluator (Cox-de Boor recursion,
//! homogeneous rational sum, finite-difference normals) against the face's surface, its tessellation and its edges;
//! netCurvature against closed forms and an independent finite-difference curvature; malformed nets and timings.
//! By hand (about 90 s, printed report; `surface_net_probe` also asserts coverage):
//! `cargo test -p ck-model --test net_review_probe -- --ignored --nocapture`. The same assertions on smaller scenes run
//! every time in `tests/surface_net.rs`.
use ck_core::linalg::Vec3;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;
use ck_topo::body::{Body, FaceId, FaceName};
use std::time::Instant;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

fn build(features: &[String]) -> Result<(Body, Vec<(String, Body)>), String> {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).map_err(|e| format!("{e:?}"))?).map_err(|e| format!("{e:?}"))?;
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    if !r.errors.is_empty() {
        return Err(format!("regen errors: {:?}", r.errors.iter().map(|e| (&e.feature, &e.error.code)).collect::<Vec<_>>()));
    }
    Ok((ex.brep.body.clone().unwrap_or_else(Body::new), ex.brep.surfs.clone()))
}

fn sk(id: &str, plane: &str, points: &str, entities: &str) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{points}],"entities":[{entities}],"constraints":[]}}"#)
}

fn poly(id: &str, plane: &str, pts: &[(f64, f64)]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let e: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % pts.len())).collect();
    sk(id, plane, &p.join(","), &e.join(","))
}

const AXIS_PTS: &str = r#"{"id":"a1","x":0,"y":0},{"id":"a2","x":0,"y":10}"#;
const AXIS: &str = r#"{"type":"line","id":"ax","p1":"a1","p2":"a2","construction":true}"#;

/// a closed polygon profile plus the y axis, revolved by `angle`
fn rev_poly(pts: &[(f64, f64)], angle: f64) -> Vec<String> {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let e: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % pts.len())).collect();
    vec![
        sk("F1", "front", &format!("{},{AXIS_PTS}", p.join(",")), &format!("{},{AXIS}", e.join(","))),
        format!(r#"{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":{angle}}}"#),
    ]
}

fn cut(id: &str, plane: &str, pts: &[(f64, f64)]) -> Vec<String> {
    vec![poly(&format!("{id}s"), plane, pts), format!(r#"{{"type":"extrude","id":"{id}","op":"cut","sketch":"{id}s","end":"throughBoth","depth":10}}"#)]
}

// ------------------------------------------------------------------ independent evaluator

#[derive(Clone, Debug)]
struct Net {
    deg: [usize; 2],
    k: [Vec<f64>; 2],
    n: [usize; 2],
    p: Vec<[f64; 3]>,
    w: Vec<f64>,
}

fn basis(k: &[f64], p: usize, n: usize, t: f64) -> Vec<f64> {
    let m = k.len() - 1;
    let (lo, hi) = (k[p], k[n]);
    let t = t.clamp(lo, hi);
    let mut nb = vec![0.0; m];
    if t >= hi {
        let mut i = n - 1;
        while k[i] >= k[i + 1] {
            i -= 1;
        }
        nb[i] = 1.0;
    } else {
        for i in 0..m {
            if k[i] <= t && t < k[i + 1] {
                nb[i] = 1.0;
            }
        }
    }
    for d in 1..=p {
        let mut nn = vec![0.0; m - d];
        for i in 0..m - d {
            let a = if k[i + d] > k[i] { (t - k[i]) / (k[i + d] - k[i]) * nb[i] } else { 0.0 };
            let b = if k[i + d + 1] > k[i + 1] { (k[i + d + 1] - t) / (k[i + d + 1] - k[i + 1]) * nb[i + 1] } else { 0.0 };
            nn[i] = a + b;
        }
        nb = nn;
    }
    nb.truncate(n);
    nb
}

impl Net {
    fn from_reply(j: &Json) -> Net {
        let f = |x: &Json| x.as_f64_vec().unwrap();
        let d = f(j.get("degree").unwrap());
        let k = j.get_arr("knots").unwrap();
        let s = f(j.get("size").unwrap());
        let p: Vec<[f64; 3]> = j.get_arr("points").unwrap().iter().map(|p| p.as_vec3().unwrap()).collect();
        let n = [s[0] as usize, s[1] as usize];
        let w = match j.get("weights") {
            Some(Json::Null) | None => vec![1.0; n[0] * n[1]],
            Some(w) => f(w),
        };
        Net { deg: [d[0] as usize, d[1] as usize], k: [f(&k[0]), f(&k[1])], n, p, w }
    }
    fn from_bs(s: &BSplineSurface) -> Net {
        Net {
            deg: [s.deg_u, s.deg_v],
            k: [s.knots_u.clone(), s.knots_v.clone()],
            n: [s.nu, s.nv],
            p: s.ctrl.iter().map(|q| [q.x, q.y, q.z]).collect(),
            w: s.weights.clone().unwrap_or(vec![1.0; s.nu * s.nv]),
        }
    }
    fn dom(&self, d: usize) -> (f64, f64) {
        (self.k[d][self.deg[d]], self.k[d][self.n[d]])
    }
    fn eval(&self, a: f64, b: f64) -> Vec3 {
        let bu = basis(&self.k[0], self.deg[0], self.n[0], a);
        let bv = basis(&self.k[1], self.deg[1], self.n[1], b);
        let (mut x, mut y, mut z, mut w) = (0.0, 0.0, 0.0, 0.0);
        for i in 0..self.n[0] {
            if bu[i] == 0.0 {
                continue;
            }
            for j in 0..self.n[1] {
                let c = bu[i] * bv[j] * self.w[i * self.n[1] + j];
                let p = self.p[i * self.n[1] + j];
                x += c * p[0];
                y += c * p[1];
                z += c * p[2];
                w += c;
            }
        }
        Vec3::new(x / w, y / w, z / w)
    }
    /// first partials by central differences (one-sided at the ends)
    fn d1(&self, a: f64, b: f64) -> (Vec3, Vec3) {
        let ((a0, a1), (b0, b1)) = (self.dom(0), self.dom(1));
        let (ha, hb) = (1e-6 * (a1 - a0), 1e-6 * (b1 - b0));
        let (aa, ab) = ((a - ha).max(a0), (a + ha).min(a1));
        let (ba, bb) = ((b - hb).max(b0), (b + hb).min(b1));
        ((self.eval(ab, b) - self.eval(aa, b)) / (ab - aa), (self.eval(a, bb) - self.eval(a, ba)) / (bb - ba))
    }
    fn normal(&self, a: f64, b: f64) -> Option<Vec3> {
        let (su, sv) = self.d1(a, b);
        let c = su.cross(sv);
        if c.len() <= 1e-7 * su.len().max(sv.len()).powi(2) || c.len() == 0.0 {
            return None;
        }
        Some(c.normalize())
    }
    /// closest point: grid seed then Gauss-Newton
    fn closest(&self, q: Vec3) -> (f64, f64, f64) {
        let ((a0, a1), (b0, b1)) = (self.dom(0), self.dom(1));
        let g = 48;
        let mut seeds: Vec<(f64, f64, f64)> = vec![];
        for i in 0..=g {
            for j in 0..=g {
                let (a, b) = (a0 + (a1 - a0) * i as f64 / g as f64, b0 + (b1 - b0) * j as f64 / g as f64);
                seeds.push((self.eval(a, b).dist(q), a, b));
            }
        }
        seeds.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
        let mut best = (a0, b0, f64::INFINITY);
        for &(_, sa, sb) in seeds.iter().take(6) {
            let r = self.newton(q, sa, sb);
            if r.2 < best.2 {
                best = r;
            }
        }
        best
    }
    fn newton(&self, q: Vec3, sa: f64, sb: f64) -> (f64, f64, f64) {
        let ((a0, a1), (b0, b1)) = (self.dom(0), self.dom(1));
        let (mut ba, mut bb) = (sa, sb);
        let mut bestd = (ba, bb, self.eval(ba, bb).dist(q));
        for _ in 0..40 {
            let p = self.eval(ba, bb);
            let (su, sv) = self.d1(ba, bb);
            let r = q - p;
            let (e, f, gg) = (su.dot(su), su.dot(sv), sv.dot(sv));
            let det = e * gg - f * f;
            if !(det.abs() > 1e-300) {
                break;
            }
            let (x, y) = (r.dot(su), r.dot(sv));
            let da = (gg * x - f * y) / det;
            let db = (e * y - f * x) / det;
            ba = (ba + da).clamp(a0, a1);
            bb = (bb + db).clamp(b0, b1);
            let d = self.eval(ba, bb).dist(q);
            if d < bestd.2 {
                bestd = (ba, bb, d);
            }
            if da.abs() < 1e-15 * (a1 - a0) && db.abs() < 1e-15 * (b1 - b0) {
                break;
            }
        }
        bestd
    }
}

fn angle(a: Vec3, b: Vec3) -> f64 {
    a.normalize().dot(b.normalize()).clamp(-1.0, 1.0).acos()
}

// ------------------------------------------------------------------ surfaceNet probing

#[derive(Default)]
struct Worst {
    net_to_surf: f64,
    normal_ang: f64,
    cover_mesh: f64,
    cover_edge: f64,
    mesh_normal_ang: f64,
    accepted: usize,
    refused: usize,
    bad: Vec<String>,
    /// faces with mesh vertices outside the reply's window (the window does not hold the face)
    uncovered: Vec<String>,
    /// sphere faces refused for wrapping (a cap is one turn at most)
    wrongly_refused: Vec<String>,
}

fn probe_face(scene: &str, b: &Body, sheets: &[(String, Body)], f: FaceId, solid: &Body, w: &mut Worst, tess: &ck_tess::mesh::Tess) {
    let id = b.face_id_str(f);
    let face = b.face(f);
    let s = &face.surface;
    let t0 = Instant::now();
    let mut r = ck_ops::surface_net::reply(solid, sheets, &ck_json::parse(&format!(r#"{{"face":"{id}"}}"#)).unwrap());
    let mut fitted = false;
    if r.get_str("error") == Some("surfaceNetNotExact") {
        r = ck_ops::surface_net::reply(solid, sheets, &ck_json::parse(&format!(r#"{{"face":"{id}","fit":true}}"#)).unwrap());
        fitted = true;
    }
    let ms = t0.elapsed().as_secs_f64() * 1e3;
    if let Some(e) = r.get_str("error") {
        w.refused += 1;
        println!("PROBE {scene} {id} kind={} sense={} fit={fitted} REFUSED {e}: {} [{ms:.1} ms]", s.kind(), face.sense, r.get_str("detail").unwrap_or(""));
        if e == "surfaceNetPeriodic" && matches!(s, Surface::Sphere { .. } | Surface::Cone { .. }) {
            w.wrongly_refused.push(format!("{scene} {id}: {}", r.get_str("detail").unwrap_or("")));
        }
        return;
    }
    w.accepted += 1;
    let net = Net::from_reply(&r);
    let tol = r.get_f64("tol").unwrap();
    let exact = r.get_bool("exact").unwrap();
    let reversed = r.get_bool("reversed").unwrap();
    let sgn = if reversed { -1.0 } else { 1.0 };
    let fsgn = if face.sense { 1.0 } else { -1.0 };
    // (1) net -> surface and normals
    let ((a0, a1), (b0, b1)) = (net.dom(0), net.dom(1));
    let (mut d1max, mut n1max) = (0.0f64, 0.0f64);
    let g = 41;
    for i in 0..g {
        for j in 0..g {
            let (a, bb) = (a0 + (a1 - a0) * i as f64 / (g - 1) as f64, b0 + (b1 - b0) * j as f64 / (g - 1) as f64);
            let q = net.eval(a, bb);
            let (u, v) = s.closest_param(q);
            let d = s.eval(u, v).dist(q).min(s.distance(q));
            d1max = d1max.max(d);
            if let Some(nn) = net.normal(a, bb) {
                if !s.is_pole(u, v) {
                    let ang = angle(nn * sgn, s.normal(u, v) * fsgn);
                    n1max = n1max.max(ang);
                }
            }
        }
    }
    // (2) face coverage: tessellation vertices and edge samples
    let (mut cm, mut cn, mut ce) = (0.0f64, 0.0f64, 0.0f64);
    let mut nverts = 0;
    let (mut outside, mut out_max) = (0usize, 0.0f64);
    for fm in tess.faces.iter().flatten() {
        if fm.face != Some(f) {
            continue;
        }
        let step = (fm.pts.len() / 300).max(1);
        for k in (0..fm.pts.len()).step_by(step) {
            nverts += 1;
            // containment: the vertex's own surface parameters, shifted by periods, inside the reply's window?
            {
                let win = r.get_arr("window").unwrap();
                let (wu, wv) = (win[0].as_f64_vec().unwrap(), win[1].as_f64_vec().unwrap());
                let (pu, pv) = s.periods();
                let (u, v) = s.closest_param(fm.pts[k]);
                if s.eval(u, v).dist(fm.pts[k]) < 1e-6 * (1.0 + fm.pts[k].len()) && !s.is_pole(u, v) {
                    let inside = |x: f64, lo: f64, hi: f64, per: Option<f64>| -> f64 {
                        let e = 1e-6 * (hi - lo).abs().max(1.0);
                        match per {
                            Some(q) => {
                                let mut best = f64::INFINITY;
                                for m in -3..=3 {
                                    let y = x + m as f64 * q;
                                    best = best.min((lo - y).max(y - hi).max(0.0));
                                }
                                if best <= e { 0.0 } else { best }
                            }
                            None => { let o = (lo - x).max(x - hi).max(0.0); if o <= e { 0.0 } else { o } }
                        }
                    };
                    let out = inside(u, wu[0], wu[1], pu).max(inside(v, wv[0], wv[1], pv));
                    if out > 0.0 {
                        outside += 1;
                        out_max = out_max.max(out);
                    }
                }
            }
            let (a, bb, d) = net.closest(fm.pts[k]);
            cm = cm.max(d);
            if let Some(nn) = net.normal(a, bb) {
                cn = cn.max(angle(nn * sgn, fm.nrm[k]));
            }
        }
    }
    for e in b.face_edges(f) {
        let ed = b.edge(e);
        for k in 0..=16 {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 16.0);
            ce = ce.max(net.closest(p).2);
        }
    }
    let lim = if exact { 1e-6 } else { tol };
    let flag = outside > 0 || d1max > lim || cm > lim.max(1e-6) * 10.0 || ce > lim.max(1e-6) * 10.0 || n1max > 1e-3 || cn > 0.2;
    println!(
        "PROBE {scene} {id} kind={} sense={} exact={exact} rev={reversed} deg={:?} size={:?} tol={tol:.1e} rep_dev={:.2e} | own: net->surf {d1max:.2e} nrm {n1max:.2e} | cover mesh {cm:.2e} ({nverts} v) nrm {cn:.2e} edges {ce:.2e} OUTSIDE-WINDOW {outside} (max {out_max:.3}) window {} trimmed={:?} poles={} [{ms:.1} ms]{}",
        s.kind(),
        face.sense,
        net.deg,
        net.n,
        r.get_f64("maxDeviation").unwrap(),
        ck_json::to_string(r.get("window").unwrap()),
        r.get_bool("trimmed"),
        ck_json::to_string(r.get("poles").unwrap()),
        if flag { "  <<< FLAG" } else { "" }
    );
    if outside > 0 {
        w.uncovered.push(format!("{scene} {id} {} outside-window {outside} max {out_max:.3}", s.kind()));
    }
    if flag {
        w.bad.push(format!("{scene} {id} {} outside-window {outside} max {out_max:.3} net->surf {d1max:.2e} nrm {n1max:.2e} cover {cm:.2e} edges {ce:.2e} meshnrm {cn:.2e} window {}", s.kind(), ck_json::to_string(r.get("window").unwrap())));
    }
    if exact {
        w.net_to_surf = w.net_to_surf.max(d1max);
        w.cover_mesh = w.cover_mesh.max(cm);
        w.cover_edge = w.cover_edge.max(ce);
    }
    w.normal_ang = w.normal_ang.max(n1max);
    w.mesh_normal_ang = w.mesh_normal_ang.max(cn);
}

fn probe_scene(scene: &str, features: Vec<String>, w: &mut Worst) {
    match build(&features) {
        Err(e) => println!("PROBE {scene} BUILD FAILED {e}"),
        Ok((solid, sheets)) => probe_bodies(scene, &solid, &sheets, w),
    }
}

fn probe_bodies(scene: &str, solid: &Body, sheets: &[(String, Body)], w: &mut Worst) {
    let t = ck_tess::mesh::tessellate(solid);
    for f in solid.face_ids() {
        probe_face(scene, solid, sheets, f, solid, w, &t);
    }
    for (_, sb) in sheets {
        let t = ck_tess::mesh::tessellate(sb);
        for f in sb.face_ids() {
            probe_face(scene, sb, sheets, f, solid, w, &t);
        }
    }
}

fn bs(du: usize, dv: usize, ku: Vec<f64>, kv: Vec<f64>, weights: bool, seed: u64) -> BSplineSurface {
    let (nu, nv) = (ku.len() - du - 1, kv.len() - dv - 1);
    let mut st = seed;
    let mut rnd = || {
        st = st.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((st >> 33) as f64) / (1u64 << 31) as f64
    };
    let mut ctrl = vec![];
    let mut ws = vec![];
    for i in 0..nu {
        for j in 0..nv {
            ctrl.push(Vec3::new(10.0 * i as f64 + rnd(), 10.0 * j as f64 + rnd(), 8.0 * rnd() - 4.0));
            ws.push(0.3 + 3.0 * rnd());
        }
    }
    BSplineSurface::new(du, dv, ku, kv, nu, nv, ctrl, if weights { Some(ws) } else { None }).unwrap()
}

fn clamped(p: usize, inner: &[f64]) -> Vec<f64> {
    let mut k = vec![0.0; p + 1];
    k.extend_from_slice(inner);
    k.extend(vec![1.0; p + 1]);
    k
}

#[test]
#[ignore = "review probe, run by hand with --ignored"]
fn surface_net_probe() {
    let mut w = Worst::default();
    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
    let ext = |id: &str, sketch: &str, d: f64| format!(r#"{{"type":"extrude","id":"{id}","op":"add","sketch":"{sketch}","end":"blind","depth":{d}}}"#);
    // box with hole and fillet
    let mut f = vec![poly("F1", "front", &rect(0.0, 0.0, 40.0, 20.0)), ext("F2", "F1", 10.0)];
    f.push(sk("F3", "front", r#"{"id":"c","x":5,"y":5}"#, r#"{"type":"circle","id":"e1","c":"c","r":2}"#));
    f.push(r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth","depth":10}"#.into());
    f.push(r#"{"type":"fillet","id":"F5","radius":2,"edges":[{"faces":["F2.S.e0","F2.C1"],"at":[20,0,10]}]}"#.into());
    probe_scene("box_hole_fillet", f.clone(), &mut w);
    // the same rotated, mirrored, scaled
    let mut g = f.clone();
    g.push(r#"{"type":"moveBody","id":"M1","rotate":{"axis":[1,1,0.3],"origin":[3,0,0],"angle":37}}"#.into());
    probe_scene("box_rotated", g, &mut w);
    let mut g = f.clone();
    g.push(r#"{"type":"mirror","id":"M","body":true,"replace":true,"plane":{"kind":"std","id":"right"}}"#.into());
    probe_scene("box_mirrored", g, &mut w);
    // whole cylinder, tilted top cut
    let cyl = vec![sk("F1", "front", r#"{"id":"c","x":5,"y":3}"#, r#"{"type":"circle","id":"e1","c":"c","r":10}"#), ext("F2", "F1", 20.0)];
    probe_scene("cylinder", cyl.clone(), &mut w);
    let mut g = cyl.clone();
    g.extend(cut("C", "right", &[(-60.0, -50.0), (60.0, 70.0), (-60.0, 70.0)]));
    probe_scene("cylinder_tilted_cut", g, &mut w);
    // spheres
    let sph = |r: f64| vec![format!(r#"{{"type":"sphere","id":"S","radius":{r},"center":[0,0,0]}}"#)];
    probe_scene("sphere_r10", sph(10.0), &mut w);
    probe_scene("sphere_r1e-3", sph(1e-3), &mut w);
    probe_scene("sphere_r1e5", sph(1e5), &mut w);
    let mut g = sph(10.0);
    g.extend(cut("C", "front", &[(-20.0, -2.0), (20.0, 6.0), (20.0, 30.0), (-20.0, 30.0)]));
    probe_scene("sphere_tilted_cap_cut", g, &mut w);
    let mut g = sph(10.0);
    g.extend(cut("C", "front", &rect(-30.0, 4.0, 30.0, 30.0)));
    probe_scene("sphere_flat_cap_cut", g, &mut w);
    let mut g = sph(10.0);
    g.push(sk("H", "front", r#"{"id":"c","x":2,"y":1}"#, r#"{"type":"circle","id":"e1","c":"c","r":3}"#));
    g.push(r#"{"type":"extrude","id":"HC","op":"cut","sketch":"H","end":"throughBoth","depth":10}"#.into());
    probe_scene("sphere_hole", g, &mut w);
    let mut g = sph(10.0);
    g.push(sk("H", "top", r#"{"id":"c","x":0,"y":0},{"id":"q","x":3,"y":0}"#, r#"{"type":"circle","id":"e1","c":"c","r":3}"#));
    g.push(r#"{"type":"extrude","id":"HC","op":"cut","sketch":"H","end":"throughBoth","depth":10}"#.into());
    probe_scene("sphere_hole_through_poles", g, &mut w);
    let mut g = sph(10.0);
    g.push(sk("H", "front", r#"{"id":"c","x":2,"y":1}"#, r#"{"type":"circle","id":"e1","c":"c","r":3}"#));
    g.push(r#"{"type":"extrude","id":"HC","op":"cut","sketch":"H","end":"blind","depth":20}"#.into());
    probe_scene("sphere_one_hole", g, &mut w);
    let mut g = sph(10.0);
    g.extend(cut("C", "right", &[(-30.0, 3.0), (30.0, 9.0), (30.0, 30.0), (-30.0, 30.0)]));
    probe_scene("sphere_tilted_cut_other", g, &mut w);
    // hemisphere by revolve 180 of a half disc, and 360
    let half = |angle: f64| {
        let pts = format!(r#"{{"id":"c","x":0,"y":0}},{{"id":"s","x":0,"y":-10}},{{"id":"n","x":0,"y":10}},{AXIS_PTS}"#);
        let ents = format!(r#"{{"type":"arc","id":"e1","c":"c","p1":"s","p2":"n"}},{{"type":"line","id":"e2","p1":"n","p2":"s"}},{AXIS}"#);
        vec![sk("F1", "front", &pts, &ents), format!(r#"{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":{angle}}}"#)]
    };
    probe_scene("sphere_rev180", half(180.0), &mut w);
    probe_scene("sphere_rev360", half(360.0), &mut w);
    let mut g = half(360.0);
    g.push(r#"{"type":"mirror","id":"M","body":true,"replace":true,"plane":{"kind":"std","id":"right"}}"#.into());
    probe_scene("sphere_rev360_mirrored", g, &mut w);
    let mut g = sph(10.0);
    g.push(r#"{"type":"scale","id":"SC","factor":1000,"at":[0,0,0]}"#.into());
    probe_scene("sphere_scaled_1e3", g, &mut w);
    // tori
    let tor = vec![r#"{"type":"torus","id":"T","majorRadius":20,"minorRadius":5,"center":[0,0,0],"axis":[0,0,1]}"#.to_string()];
    probe_scene("torus", tor.clone(), &mut w);
    let mut g = tor.clone();
    g.extend(cut("C", "front", &rect(0.0, -40.0, 40.0, 40.0)));
    probe_scene("torus_half", g, &mut w);
    let mut g = tor.clone();
    g.extend(cut("C", "right", &[(-40.0, 1.0), (40.0, 3.0), (40.0, 30.0), (-40.0, 30.0)]));
    probe_scene("torus_top_cut", g, &mut w);
    let mut g = tor.clone();
    g.push(r#"{"type":"mirror","id":"M","body":true,"replace":true,"plane":{"kind":"std","id":"top"}}"#.into());
    probe_scene("torus_mirrored", g, &mut w);
    // cones
    probe_scene("cone_apex", rev_poly(&[(0.0, 0.0), (10.0, 0.0), (0.0, 15.0)], 360.0), &mut w);
    probe_scene("cone_truncated", rev_poly(&[(0.0, 0.0), (10.0, 0.0), (4.0, 15.0), (0.0, 15.0)], 360.0), &mut w);
    probe_scene("cone_partial", rev_poly(&[(0.0, 0.0), (10.0, 0.0), (4.0, 15.0), (0.0, 15.0)], 120.0), &mut w);
    let mut g = rev_poly(&[(0.0, 0.0), (10.0, 0.0), (0.0, 15.0)], 360.0);
    g.extend(cut("C", "front", &[(-30.0, 6.0), (30.0, 12.0), (30.0, 40.0), (-30.0, 40.0)]));
    probe_scene("cone_apex_tilted_cut", g, &mut w);
    let mut g = rev_poly(&[(0.0, 0.0), (10.0, 0.0), (0.0, 15.0)], 360.0);
    g.extend(cut("C", "front", &[(-30.0, -6.0), (30.0, 10.0), (30.0, -40.0), (-30.0, -40.0)]));
    probe_scene("cone_apex_tilted_base_cut", g, &mut w);
    let mut g = rev_poly(&[(0.0, 0.0), (10.0, 0.0), (4.0, 15.0), (0.0, 15.0)], 360.0);
    g.push(r#"{"type":"mirror","id":"M","body":true,"replace":true,"plane":{"kind":"std","id":"right"}}"#.into());
    probe_scene("cone_mirrored", g, &mut w);
    // revolution of a spline and of an ellipse; extrusion of a spline and of an ellipse
    let spl = |id: &str, plane: &str| {
        let pts = [[2.0, 0.0], [6.0, 3.0], [4.0, 7.0], [8.0, 11.0], [2.0, 14.0]];
        let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p[0], p[1])).collect();
        let ids: Vec<String> = (0..pts.len()).map(|i| format!(r#""p{i}""#)).collect();
        format!(
            r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"constraints":[],"points":[{},{AXIS_PTS}],"entities":[{{"type":"spline","id":"e1","pts":[{}]}},{{"type":"line","id":"e2","p1":"p4","p2":"p0"}},{AXIS}]}}"#,
            points.join(","),
            ids.join(",")
        )
    };
    probe_scene("revolve_spline", vec![spl("F1", "front"), r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":360}"#.into()], &mut w);
    probe_scene("revolve_spline_200", vec![spl("F1", "front"), r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":200}"#.into()], &mut w);
    probe_scene("extrude_spline", vec![spl("F1", "front"), ext("F2", "F1", 7.0)], &mut w);
    let ell = vec![sk("F1", "front", r#"{"id":"c","x":12,"y":5},{"id":"p","x":16,"y":5},{"id":"a1","x":0,"y":0},{"id":"a2","x":0,"y":10}"#, &format!(r#"{{"type":"ellipse","id":"e1","c":"c","p":"p","r":2}},{AXIS}"#))];
    let mut g = ell.clone();
    g.push(ext("F2", "F1", 6.0));
    probe_scene("extrude_ellipse", g, &mut w);
    let mut g = ell.clone();
    g.push(r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":150}"#.into());
    probe_scene("revolve_ellipse", g, &mut w);
    let mut g = ell.clone();
    g.push(r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":360}"#.into());
    probe_scene("revolve_ellipse_full", g, &mut w);
    // surface bodies: extrude / revolve / offset of sheets
    probe_scene("sheet_extrude_spline", vec![spl("F1", "front"), r#"{"type":"surfaceExtrude","id":"F3","sketch":"F1","end":"blind","depth":8}"#.into()], &mut w);
    let mut g = cyl.clone();
    g.push(r#"{"type":"surfaceOffset","id":"F3","faces":["F2.S.e1"],"distance":2}"#.into());
    probe_scene("offset_of_cylinder", g, &mut w);
    // B-spline sheets of several degrees, rational, interior knots, C0 knots, cut windows
    let cases: Vec<(&str, BSplineSurface)> = vec![
        ("bs_d1x1", bs(1, 1, clamped(1, &[0.3, 0.6]), clamped(1, &[0.5]), false, 1)),
        ("bs_d2x3_rat", bs(2, 3, clamped(2, &[0.25, 0.5]), clamped(3, &[0.4]), true, 2)),
        ("bs_d3x3_c0", bs(3, 3, clamped(3, &[0.5, 0.5, 0.5]), clamped(3, &[0.3, 0.7]), true, 3)),
        ("bs_d4x2_mult", bs(4, 2, clamped(4, &[0.2, 0.2, 0.6]), clamped(2, &[0.1, 0.1, 0.9]), false, 4)),
        ("bs_d5x5_rat", bs(5, 5, clamped(5, &[0.5]), clamped(5, &[0.2, 0.4]), true, 5)),
        ("bs_d3x1_nonuni", bs(3, 1, vec![-2.0, -2.0, -2.0, -2.0, -1.9, 0.5, 7.0, 7.0, 7.0, 7.0], vec![0.0, 0.0, 3.0, 3.0], true, 6)),
    ];
    for (name, s) in &cases {
        for (tag, range) in [("whole", None), ("cut", Some(((0.13, 0.81), (0.07, 0.66))))] {
            let range = if *name == "bs_d3x1_nonuni" { range.map(|_| ((-1.95, 3.0), (0.5, 2.5))) } else { range };
            match ck_ops::patch_solid::patch_sheet("P", s, range) {
                Ok(sh) => probe_bodies(&format!("{name}_{tag}"), &Body::new(), &[("P".to_string(), sh)], &mut w),
                Err(e) => println!("PROBE {name}_{tag} patch_sheet failed {e}"),
            }
        }
    }
    // weights with a large ratio
    let mut s = bs(3, 3, clamped(3, &[0.5]), clamped(3, &[]), true, 9);
    if let Some(ws) = s.weights.as_mut() {
        ws[5] = 1e3;
        ws[6] = 1e-2;
    }
    let sh = ck_ops::patch_solid::patch_sheet("P", &s, None).unwrap();
    probe_bodies("bs_weights_ratio", &Body::new(), &[("P".to_string(), sh)], &mut w);
    // reversed-sense bare face of a B-spline and of a sphere (no edges)
    let bare = |s: Surface, sense: bool| {
        let mut b = Body::new();
        let lump = b.add_lump();
        let shell = b.add_shell(lump);
        b.add_face(shell, s, sense, FaceName::side("T", "top"));
        b
    };
    let fr = ck_geom::Frame { o: Vec3::new(1.0, 2.0, 3.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    for sense in [true, false] {
        let b = bare(Surface::BSpline(Box::new(cases[1].1.clone())), sense);
        probe_bodies(&format!("bare_bs_sense_{sense}"), &b, &[], &mut w);
        let b = bare(Surface::Sphere { frame: fr, r: 3.0 }, sense);
        probe_bodies(&format!("bare_sphere_sense_{sense}"), &b, &[], &mut w);
        let b = bare(Surface::Torus { frame: fr, major: 6.0, minor: 2.0 }, sense);
        probe_bodies(&format!("bare_torus_sense_{sense}"), &b, &[], &mut w);
    }
    println!(
        "SUMMARY accepted {} refused {} | exact worst: net->surf {:.2e} cover mesh {:.2e} edges {:.2e} | normals: vs surface {:.2e} rad, vs mesh {:.2e} rad",
        w.accepted, w.refused, w.net_to_surf, w.cover_mesh, w.cover_edge, w.normal_ang, w.mesh_normal_ang
    );
    for b in &w.bad {
        println!("FLAGGED {b}");
    }
    // (the other flags are kept as printed diagnostics: closest-point searches and normals at kinks give false alarms)
    assert!(w.uncovered.is_empty(), "windows that do not hold their face: {:#?}", w.uncovered);
    assert!(w.wrongly_refused.is_empty(), "sphere / cone faces refused as wrapping: {:#?}", w.wrongly_refused);
}

// ------------------------------------------------------------------ netCurvature probing

fn net_json(s: &BSplineSurface, grid: [usize; 2]) -> String {
    let pts: Vec<String> = s.ctrl.iter().map(|p| format!("[{:?},{:?},{:?}]", p.x, p.y, p.z)).collect();
    let k = |v: &[f64]| v.iter().map(|x| format!("{x:?}")).collect::<Vec<_>>().join(",");
    let w = s.weights.as_ref().map(|w| format!(r#","weights":[{}]"#, k(w))).unwrap_or_default();
    format!(r#"{{"degree":[{},{}],"knots":[[{}],[{}]],"points":[{}]{w},"grid":[{},{}]}}"#, s.deg_u, s.deg_v, k(&s.knots_u), k(&s.knots_v), pts.join(","), grid[0], grid[1])
}

fn curv(msg: &str) -> (Json, f64) {
    let t = Instant::now();
    let j = ck_ops::surface_net::net_curvature_reply(&ck_json::parse(msg).unwrap());
    (j, t.elapsed().as_secs_f64() * 1e3)
}

/// my own curvature (k1 >= k2, positive where the surface bends away from Su x Sv) by central differences of my evaluator
fn own_curv(n: &Net, a: f64, b: f64, h: f64) -> Option<(f64, f64, Vec3)> {
    let ((a0, a1), (b0, b1)) = (n.dom(0), n.dom(1));
    let (ha, hb) = (h * (a1 - a0), h * (b1 - b0));
    let e = |x: f64, y: f64| n.eval(x, y);
    let p = e(a, b);
    let su = (e(a + ha, b) - e(a - ha, b)) / (2.0 * ha);
    let sv = (e(a, b + hb) - e(a, b - hb)) / (2.0 * hb);
    let suu = (e(a + ha, b) - p * 2.0 + e(a - ha, b)) / (ha * ha);
    let svv = (e(a, b + hb) - p * 2.0 + e(a, b - hb)) / (hb * hb);
    let suv = (e(a + ha, b + hb) - e(a + ha, b - hb) - e(a - ha, b + hb) + e(a - ha, b - hb)) / (4.0 * ha * hb);
    let c = su.cross(sv);
    if c.len() < 1e-9 * su.len().max(sv.len()).powi(2) {
        return None;
    }
    let nn = c.normalize();
    let (ee, ff, gg) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let (l, m, nv) = (suu.dot(nn), suv.dot(nn), svv.dot(nn));
    let det = ee * gg - ff * ff;
    let k = (l * nv - m * m) / det;
    let hm = -(ee * nv - 2.0 * ff * m + gg * l) / (2.0 * det);
    let disc = (hm * hm - k).max(0.0).sqrt();
    Some((hm + disc, hm - disc, nn))
}

/// compare a reply against my own curvature at every confirmed sample; `shift` moves the own sample into the span to the
/// right/above at knot samples. Returns (max relative k error, max normal angle, confirmed, singular, refused, knot)
fn compare_reply(n: &Net, r: &Json, exact: Option<&dyn Fn(Vec3) -> (f64, f64)>) -> (f64, f64, usize, usize, usize, usize) {
    let us = r.get("u").unwrap().as_f64_vec().unwrap();
    let vs = r.get("v").unwrap().as_f64_vec().unwrap();
    let k1 = r.get_arr("k1").unwrap();
    let k2 = r.get_arr("k2").unwrap();
    let nr = r.get_arr("normals").unwrap();
    let pts = r.get_arr("points").unwrap();
    let knots: Vec<usize> = r.get("knot").unwrap().as_f64_vec().unwrap().iter().map(|x| *x as usize).collect();
    let (mut ek, mut en) = (0.0f64, 0.0f64);
    let gv = vs.len();
    let ((a0, a1), (b0, b1)) = (n.dom(0), n.dom(1));
    for (idx, k) in k1.iter().enumerate() {
        let Some(k1v) = k.as_f64() else { continue };
        let k2v = k2[idx].as_f64().unwrap();
        let (u, v) = (us[idx / gv], vs[idx % gv]);
        // own sample: nudged inside the domain and to the right/upper side at knot samples
        let on_knot = knots.contains(&idx);
        let du = if on_knot || u - a0 < 2e-4 * (a1 - a0) { 1e-3 * (a1 - a0) } else if a1 - u < 2e-4 * (a1 - a0) { -1e-3 * (a1 - a0) } else { 0.0 };
        let dv = if on_knot || v - b0 < 2e-4 * (b1 - b0) { 1e-3 * (b1 - b0) } else if b1 - v < 2e-4 * (b1 - b0) { -1e-3 * (b1 - b0) } else { 0.0 };
        let p = pts[idx].as_vec3().unwrap();
        let p = Vec3::new(p[0], p[1], p[2]);
        let own_p = n.eval(u, v);
        let pe = own_p.dist(p) / (1.0 + p.len());
        if pe > 1e-9 {
            println!("  POINT MISMATCH at ({u}, {v}): reply {p:?} own {own_p:?} rel {pe:.2e}");
        }
        let (o1, o2, on) = if let Some(f) = exact {
            let (a, b) = f(p);
            (a, b, n.normal(u, v).unwrap_or(Vec3::Z))
        } else {
            match own_curv(n, u + du, v + dv, 2e-4) {
                Some(x) => x,
                None => continue,
            }
        };
        let tolk = if du != 0.0 || dv != 0.0 { 2e-2 } else { 1e-3 };
        let scale = o1.abs().max(o2.abs()).max(1e-12);
        let e = ((o1 - k1v).abs().max((o2 - k2v).abs())) / scale / tolk;
        if e > 1.0 {
            println!("  K MISMATCH at ({u}, {v}) nudged ({du:.1e}, {dv:.1e}) knot={on_knot}: reply ({k1v:.6e}, {k2v:.6e}) own ({o1:.6e}, {o2:.6e})");
        }
        ek = ek.max(e);
        if exact.is_some() || (du == 0.0 && dv == 0.0) {
            let rn = nr[idx].as_vec3().unwrap();
            en = en.max(angle(Vec3::new(rn[0], rn[1], rn[2]), on));
        }
    }
    let cnt = |k: &str| r.get_arr(k).unwrap().len();
    (ek, en, r.get_f64("confirmed").unwrap() as usize, cnt("singular"), cnt("refused"), cnt("knot"))
}

#[test]
#[ignore = "review probe, run by hand with --ignored"]
fn net_curvature_probe() {
    use ck_geom::convert::surface_to_nurbs;
    use std::f64::consts::{FRAC_PI_2, TAU};
    let fr = |o: Vec3| ck_geom::Frame { o, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    // closed forms (k1, k2) as functions of the point, sign: outward normal of the closed form = net Su x Sv
    let o = Vec3::new(1.0, 2.0, -3.0);
    let rr = 4.0;
    let report = |name: &str, s: &BSplineSurface, grid: [usize; 2], exact: Option<&dyn Fn(Vec3) -> (f64, f64)>| {
        let (r, ms) = curv(&net_json(s, grid));
        if let Some(e) = r.get_str("error") {
            println!("CURV {name} REFUSED {e}: {} [{ms:.2} ms]", r.get_str("detail").unwrap_or(""));
            return;
        }
        let n = Net::from_bs(s);
        let (ek, en, c, sg, rf, kn) = compare_reply(&n, &r, exact);
        let reasons: Vec<String> = r.get_arr("refused").unwrap().iter().take(2).map(|x| x.get_str("detail").unwrap_or("").to_string()).collect();
        println!(
            "CURV {name} grid {grid:?}: confirmed {c} singular {sg} refused {rf} knot {kn} | worst k err / tol {ek:.3} normal {en:.2e} [{ms:.2} ms]{}{}",
            if ek > 1.0 || en > 1e-4 { "  <<< FLAG" } else { "" },
            if reasons.is_empty() { String::new() } else { format!(" refusals e.g. {reasons:?}") }
        );
    };
    let sphere = surface_to_nurbs(&Surface::Sphere { frame: fr(o), r: rr }, (0.0, TAU), (-FRAC_PI_2, FRAC_PI_2)).unwrap();
    report("sphere", &sphere, [17, 17], Some(&|_p| (0.25, 0.25)));
    report("sphere_33", &sphere, [33, 33], Some(&|_p| (0.25, 0.25)));
    let cylinder = surface_to_nurbs(&Surface::Cylinder { frame: fr(o), r: 2.5 }, (0.3, 4.0), (0.0, 3.0)).unwrap();
    report("cylinder", &cylinder, [17, 17], Some(&|_p| (0.4, 0.0)));
    let (big, small) = (6.0, 2.0);
    let torus = surface_to_nurbs(&Surface::Torus { frame: fr(o), major: big, minor: small }, (0.0, TAU), (0.0, TAU)).unwrap();
    let tor_k = move |p: Vec3| {
        let q = p - o;
        let rho = (q.x * q.x + q.y * q.y).sqrt();
        let cosv = (rho - big) / small;
        let a = 1.0 / small;
        let b = cosv / rho;
        (a.max(b), a.min(b))
    };
    report("torus", &torus, [17, 17], Some(&tor_k));
    let plane = surface_to_nurbs(&Surface::Plane { frame: fr(o) }, (-3.0, 5.0), (1.0, 2.0)).unwrap();
    report("plane", &plane, [5, 5], Some(&|_p| (0.0, 0.0)));
    let (cr, ca) = (3.0, 0.4);
    let cone = surface_to_nurbs(&Surface::Cone { frame: fr(o), r: cr, semi_angle: ca }, (0.0, TAU), (-cr / ca.tan(), 4.0)).unwrap();
    // cone: k1 = cos a / rho (outward normal), 0; apex row singular
    let cone_k = move |p: Vec3| {
        let q = p - o;
        let rho = (q.x * q.x + q.y * q.y).sqrt();
        let k = ca.cos() / rho;
        (k.max(0.0), k.min(0.0))
    };
    report("cone_with_apex", &cone, [17, 17], Some(&cone_k));
    // general nets against own FD
    let g1 = bs(3, 2, clamped(3, &[0.21, 0.5, 0.77]), clamped(2, &[0.4]), true, 11);
    report("rational_3x2", &g1, [17, 17], None);
    report("rational_3x2_65", &g1, [65, 65], None);
    let g2 = bs(3, 3, clamped(3, &[0.5, 0.5, 0.5]), clamped(3, &[0.5, 0.5]), false, 12);
    report("c0_and_c1_knots", &g2, [17, 17], None);
    let g3 = bs(1, 1, clamped(1, &[0.25, 0.5, 0.75]), clamped(1, &[0.5]), false, 13);
    report("degree1", &g3, [17, 17], None);
    let g4 = bs(3, 3, vec![0.0, 0.0, 0.0, 0.0, 1e-4, 0.5, 1.0, 1.0, 1.0, 1.0], clamped(3, &[]), true, 14);
    report("tiny_span", &g4, [17, 17], None);
    let g5 = bs(2, 2, vec![0.0, 0.0, 0.0, 0.03, 0.3, 3.0, 30.0, 30.0, 30.0], vec![-5.0, -5.0, -5.0, 5.0, 5.0, 5.0], false, 15);
    report("nonuniform", &g5, [17, 17], None);
    let mut g6 = bs(3, 3, clamped(3, &[0.5]), clamped(3, &[0.5]), true, 16);
    if let Some(w) = g6.weights.as_mut() {
        w[7] = 1e4;
        w[8] = 1e-3;
    }
    report("weights_1e7_ratio", &g6, [17, 17], None);
    let scaled = |s: &BSplineSurface, f: f64| {
        let mut t = s.clone();
        t.ctrl.iter_mut().for_each(|p| *p = *p * f);
        t
    };
    report("huge_1e6", &scaled(&g1, 1e6), [17, 17], None);
    report("tiny_1e-6", &scaled(&g1, 1e-6), [17, 17], None);
    report("sphere_huge_1e6", &scaled(&sphere, 1e6), [17, 17], Some(&|_p| (0.25e-6, 0.25e-6)));
    report("sphere_tiny_1e-6", &scaled(&sphere, 1e-6), [17, 17], Some(&|_p| (0.25e6, 0.25e6)));
    // a collapsed row inside (not at the boundary)
    let mut g7 = bs(3, 3, clamped(3, &[0.3, 0.6]), clamped(3, &[]), false, 17);
    for j in 0..g7.nv {
        g7.ctrl[2 * g7.nv + j] = Vec3::new(20.0, 15.0, 0.0);
    }
    report("collapsed_inner_row", &g7, [17, 17], None);
    // a collapsed boundary row (pole)
    let mut g8 = bs(3, 3, clamped(3, &[0.5]), clamped(3, &[]), false, 18);
    for j in 0..g8.nv {
        g8.ctrl[j] = Vec3::new(0.0, 15.0, 1.0);
    }
    report("pole_row", &g8, [17, 17], None);
    // umbilic-free saddle with mirror orientation: reversed point order in u (normal flips, mean flips sign)
    let mut g9 = g1.clone();
    let nv = g9.nv;
    let rows: Vec<Vec<Vec3>> = (0..g9.nu).rev().map(|i| g9.ctrl[i * nv..(i + 1) * nv].to_vec()).collect();
    g9.ctrl = rows.concat();
    if let Some(w) = g9.weights.as_mut() {
        let rw: Vec<Vec<f64>> = (0..g9.nu).rev().map(|i| w[i * nv..(i + 1) * nv].to_vec()).collect();
        *w = rw.concat();
    }
    g9.knots_u = g9.knots_u.iter().rev().map(|k| 1.0 - k).collect();
    report("rational_3x2_flipped_u", &g9, [17, 17], None);
    {
        let (a, _) = curv(&net_json(&g1, [5, 5]));
        let (b, _) = curv(&net_json(&g9, [5, 5]));
        let ma = a.get_arr("mean").unwrap()[12].as_f64();
        let mb = b.get_arr("mean").unwrap()[12].as_f64();
        println!("CURV orientation: mean at the middle {ma:?} vs u-flipped {mb:?} (expect opposite sign)");
    }

    // ---------------- malformed nets: code and time
    let good = r#""degree":[2,2],"knots":[[0,0,0,1,1,1],[0,0,0,1,1,1]],"points":[[0,0,0],[0,1,0],[0,2,0],[1,0,0],[1,1,1],[1,2,0],[2,0,0],[2,1,0],[2,2,0]]"#;
    let big_pts = (0..5000).map(|_| "[0,0,0]").collect::<Vec<_>>().join(",");
    let big_knots = (0..200000).map(|i| format!("{i}")).collect::<Vec<_>>().join(",");
    let pts65: Vec<String> = (0..65 * 65).map(|k| format!("[{},{},0]", k / 65, k % 65)).collect();
    let k65 = format!("[0,0,0,0,{},62,62,62,62]", (1..62).map(|x| x.to_string()).collect::<Vec<_>>().join(","));
    let cases: Vec<(&str, String)> = vec![
        ("ok", format!("{{{good}}}")),
        ("no degree", r#"{"knots":[[0,1]],"points":[]}"#.into()),
        ("degree 0", format!("{{{}}}", good.replace(r#""degree":[2,2]"#, r#""degree":[0,2]"#))),
        ("degree 12", r#"{"degree":[12,2],"knots":[[0],[0]],"points":[]}"#.into()),
        ("degree frac", format!("{{{}}}", good.replace(r#""degree":[2,2]"#, r#""degree":[1.5,2]"#))),
        ("degree huge", format!("{{{}}}", good.replace(r#""degree":[2,2]"#, r#""degree":[1e300,2]"#))),
        ("degree neg", format!("{{{}}}", good.replace(r#""degree":[2,2]"#, r#""degree":[-1,2]"#))),
        ("knots dec", format!("{{{}}}", good.replace("[0,0,0,1,1,1],[0", "[0,0,1,0,1,1],[0"))),
        ("knots empty dom", format!("{{{}}}", good.replace("[0,0,0,1,1,1],[0", "[0,0,0,0,0,0],[0"))),
        ("knots short", format!("{{{}}}", good.replace("[0,0,0,1,1,1],[0", "[0,0,1,1,1],[0"))),
        ("knots NaN-ish str", format!("{{{}}}", good.replace("[0,0,0,1,1,1],[0", r#"[0,0,0,"a",1,1],[0"#))),
        ("knots mult>deg inner", r#"{"degree":[2,2],"knots":[[0,0,0,0.5,0.5,0.5,1,1,1],[0,0,0,1,1,1]],"points":[[0,0,0],[0,1,0],[0,2,0],[1,0,0],[1,1,1],[1,2,0],[2,0,0],[2,1,0],[2,2,0],[3,0,0],[3,1,0],[3,2,0],[4,0,0],[4,1,0],[4,2,0],[5,0,0],[5,1,0],[5,2,0]]}"#.into()),
        ("knots end mult>deg+1", r#"{"degree":[1,2],"knots":[[0,0,0,1,1],[0,0,0,1,1,1]],"points":[[0,0,0],[0,1,0],[0,2,0],[1,0,0],[1,1,1],[1,2,0],[2,0,0],[2,1,0],[2,2,0]]}"#.into()),
        ("points 8", format!("{{{}}}", good.replace(",[2,2,0]]", "]"))),
        ("point 2d", format!("{{{}}}", good.replace("[1,1,1]", "[1,1]"))),
        ("point str", format!("{{{}}}", good.replace("[1,1,1]", r#"[1,"x",1]"#))),
        ("point 1e400", format!("{{{}}}", good.replace("[1,1,1]", "[1,1,1e400]"))),
        ("weights 0", format!(r#"{{{good},"weights":[1,1,1,1,0,1,1,1,1]}}"#)),
        ("weights neg", format!(r#"{{{good},"weights":[1,1,1,1,-2,1,1,1,1]}}"#)),
        ("weights count", format!(r#"{{{good},"weights":[1,1,1]}}"#)),
        ("weights str", format!(r#"{{{good},"weights":"x"}}"#)),
        ("size mismatch", format!(r#"{{{good},"size":[4,2]}}"#)),
        ("size huge", format!(r#"{{{good},"size":[1e6,1e6]}}"#)),
        ("size zero", format!(r#"{{{good},"size":[0,0]}}"#)),
        ("grid 1x1", format!(r#"{{{good},"grid":[1,1]}}"#)),
        ("grid 10000", format!(r#"{{{good},"grid":[10000,10000]}}"#)),
        ("grid frac", format!(r#"{{{good},"grid":[2.5,3]}}"#)),
        ("grid str", format!(r#"{{{good},"grid":"a"}}"#)),
        ("grid 256", format!(r#"{{{good},"grid":[256,256]}}"#)),
        ("points 5000", format!(r#"{{"degree":[2,2],"knots":[[0],[0]],"points":[{big_pts}]}}"#)),
        ("knots 200000", format!(r#"{{"degree":[2,2],"knots":[[{big_knots}],[0,0,0,1,1,1]],"points":[[0,0,0]]}}"#)),
        ("net 65x65", format!(r#"{{"degree":[3,3],"knots":[{k65},{k65}],"points":[{}]}}"#, pts65.join(","))),
        ("knots not arrays", format!("{{{}}}", good.replace("[[0,0,0,1,1,1],[0,0,0,1,1,1]]", "[1,2]"))),
        ("knots 3 arrays", format!("{{{}}}", good.replace("[[0,0,0,1,1,1],[0,0,0,1,1,1]]", "[[0,0,0,1,1,1],[0,0,0,1,1,1],[0]]"))),
        ("empty msg", "{}".into()),
    ];
    for (name, msg) in &cases {
        match ck_json::parse(msg) {
            Err(e) => println!("MALFORMED {name}: json parse failed {e:?}"),
            Ok(_) => {
                let (r, ms) = curv(msg);
                println!("MALFORMED {name}: {} {} [{ms:.3} ms]", r.get_str("error").unwrap_or("OK"), r.get_str("detail").unwrap_or(&format!("confirmed {:?}", r.get_f64("confirmed"))));
            }
        }
    }
    // ---------------- timings: an 8 x 8 bicubic rational net, 17 and 65 grids; the largest accepted request
    let t8 = bs(3, 3, clamped(3, &[0.2, 0.4, 0.6, 0.8]), clamped(3, &[0.25, 0.5, 0.75]), true, 21);
    let (nu, nv) = (t8.nu, t8.nv);
    for g in [17usize, 65] {
        let msg = net_json(&t8, [g, g]);
        let mut times = vec![];
        for _ in 0..20 {
            times.push(curv(&msg).1);
        }
        times.sort_by(|a, b| a.partial_cmp(b).unwrap());
        println!("TIME {nu}x{nv} bicubic rational grid {g}x{g}: median {:.3} ms, min {:.3} ms, max {:.3} ms (incl. JSON-free reply build)", times[10], times[0], times[19]);
    }
    let kn = |p: usize| {
        let mut k = vec![0.0; p + 1];
        k.extend((1..64 - p).map(|i| i as f64));
        k.extend(vec![(64 - p) as f64; p + 1]);
        k
    };
    let mut st = 7u64;
    let ctrl: Vec<Vec3> = (0..64 * 64)
        .map(|k| {
            st = st.wrapping_mul(6364136223846793005).wrapping_add(1);
            Vec3::new((k / 64) as f64, (k % 64) as f64, ((st >> 40) as f64) / 1e7)
        })
        .collect();
    let big = BSplineSurface::new(11, 11, kn(11), kn(11), 64, 64, ctrl, Some(vec![1.5; 64 * 64])).unwrap();
    let (r, ms) = curv(&net_json(&big, [256, 256]));
    println!("TIME largest: 64x64 degree 11 rational, grid 256x256: {ms:.1} ms, error {:?}, confirmed {:?}, refused {}", r.get_str("error"), r.get_f64("confirmed"), r.get_arr("refused").map_or(0, |a| a.len()));
    let (r, ms) = curv(&net_json(&big, [17, 17]));
    println!("TIME 64x64 degree 11 grid 17x17: {ms:.2} ms confirmed {:?}", r.get_f64("confirmed"));
}

#[test]
#[ignore = "review probe, run by hand with --ignored"]
fn hemisphere_window_diag() {
    let half = {
        let pts = format!(r#"{{"id":"c","x":0,"y":0}},{{"id":"s","x":0,"y":-10}},{{"id":"n","x":0,"y":10}},{AXIS_PTS}"#);
        let ents = format!(r#"{{"type":"arc","id":"e1","c":"c","p1":"s","p2":"n"}},{{"type":"line","id":"e2","p1":"n","p2":"s"}},{AXIS}"#);
        vec![sk("F1", "front", &pts, &ents), r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":180}"#.to_string()]
    };
    let (b, _) = build(&half).unwrap();
    for f in b.face_ids() {
        let face = b.face(f);
        let Surface::Sphere { frame, .. } = &face.surface else { continue };
        println!("DIAG frame x {:?} y {:?} z {:?}", frame.x, frame.y, frame.z);
        for &l in &face.loops {
            for &ce in &b.lp(l).coedges {
                let (ta, tb) = b.coedge_params(ce);
                let uv: Vec<String> = (0..=4).map(|k| { let p = b.coedge_uv(ce, ta + (tb - ta) * k as f64 / 4.0, None); format!("({:.4},{:.4})", p.x, p.y) }).collect();
                let e = b.edge(b.coedge(ce).edge);
                let mid = e.curve.eval(0.5 * (e.t0 + e.t1));
                println!("DIAG coedge uv {} 3d-mid {:?}", uv.join(" "), mid);
            }
        }
        let t = ck_tess::mesh::tessellate(&b);
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for fm in t.faces.iter().flatten().filter(|m| m.face == Some(f)) {
            for p in &fm.pts {
                let (u, v) = face.surface.closest_param(*p);
                if v.abs() < 1.4 { lo = lo.min(u); hi = hi.max(u); }
            }
        }
        println!("DIAG mesh vertex u range (closest_param, [0, 2pi)) {lo:.4} .. {hi:.4}");
        let r = ck_ops::surface_net::reply(&b, &[], &ck_json::parse(&format!(r#"{{"face":"{}"}}"#, b.face_id_str(f))).unwrap());
        println!("DIAG reply window {} domain {} loops[0][..6] {:?}", ck_json::to_string(r.get("window").unwrap()), ck_json::to_string(r.get("domain").unwrap()), r.get_arr("loops").unwrap()[0].as_arr().unwrap().iter().take(6).map(|x| ck_json::to_string(x)).collect::<Vec<_>>());
        // a face point in the middle of the face (u = mid of mesh range, v = 0): on the net?
        let net = Net::from_reply(&r);
        for u in [lo + 0.05, 0.5 * (lo + hi), hi - 0.05] {
            let p = face.surface.eval(u, 0.3);
            println!("DIAG face point at u {u:.3} v 0.3 -> distance to the returned net {:.3e}", net.closest(p).2);
        }
    }
}
