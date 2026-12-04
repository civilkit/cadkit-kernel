//! Native regen of a .ckpart with per-feature timings (profiling aid).
//! usage: cargo run --release -p ck-model --example regen_part -- <part.ckpart> [upTo]
//! CK_LUMPS=<name>,<name>: after each feature, also print each named body's shells, faces and signed volume.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use std::time::Instant;

struct Timed(Brep);
impl FeatureExec for Timed {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        let t = Instant::now();
        let w = ck_core::budget::work();
        let r = self.0.exec(s, f);
        let w = ck_core::budget::work() - w;
        let spans: Vec<String> = std::mem::take(&mut self.0.spans).into_iter().map(|s| s.label).collect();
        eprintln!("{} {}: {:?} {:.3}s work={w} {:?} faces={:?}", f.id, f.type_name, r.as_ref().err().map(|e| e.describe()), t.elapsed().as_secs_f64(), spans, self.0.face_count());
        if let (Ok(names), Some(b)) = (std::env::var("CK_LUMPS"), self.0.body.as_ref()) {
            for l in b.lump_ids() {
                let Some(n) = b.lump(l).name.as_deref().filter(|n| names.split(',').any(|x| x == *n)) else { continue };
                let faces = ck_topo::mass::lump_faces(b, l);
                eprintln!("  LUMP {n}: shells={} faces={} volume={:.3}", b.lump(l).shells.len(), faces.len(), ck_topo::mass::signed_volume(b, &faces));
            }
        }
        r
    }
}

/// Milliseconds since the first reading: the native stand-in for the host clock the wasm build installs, so the time
/// budgets of a regeneration (a fillet's size search, the blend guard) apply in native runs too.
fn native_ms() -> f64 {
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1000.0
}

fn main() {
    // CK_NO_CLOCK=1: no host clock (as a native test): only the deterministic work limits apply
    if std::env::var_os("CK_NO_CLOCK").is_none() {
        ck_core::budget::set_clock(native_ms);
    }
    let a: Vec<String> = std::env::args().collect();
    let part = ck_model::Part::parse(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let mut opts = RegenOpts::default();
    opts.up_to = a.get(2).map(|s| s.parse().unwrap());
    let mut ex = Timed(Brep::new());
    regen::regen(&part, &opts, &mut ex);
    if let Some(b) = ex.0.body.as_ref() {
        let negative = b.lump_ids().filter(|&l| ck_topo::mass::signed_volume(b, &ck_topo::mass::lump_faces(b, l)) < 0.0).count();
        eprintln!("RESULT lumps={} negative-volume lumps={negative}", b.num_lumps());
        eprintln!("RESULT volume={:.6} faces={} issues={}", ck_topo::mass::mass_props(b).volume, b.num_faces(), ck_check::validate(b, 1e-6).len());
        // CK_ISSUES=1: the validator's issues
        if std::env::var_os("CK_ISSUES").is_some() {
            for i in ck_check::validate(b, 1e-6) {
                eprintln!("ISSUE {i:?}");
            }
        }
        // CK_NEAR=x,y,z,d: the edges with an end within d of the point, with their faces
        if let Ok(s) = std::env::var("CK_NEAR") {
            let v: Vec<f64> = s.split(',').map(|x| x.parse().unwrap()).collect();
            let p = ck_geom::Vec3::new(v[0], v[1], v[2]);
            for e in b.edge_ids() {
                let ed = b.edge(e);
                let (a, c) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
                if a.dist(p) <= v[3] || c.dist(p) <= v[3] {
                    let fs: Vec<String> = b.edge_faces(e).iter().map(|&f| format!("{}:{}", b.face_id_str(f), b.face(f).surface.kind())).collect();
                    eprintln!("NEAR {} {:?} -> {:?} mid {:?} {:?}", ed.curve.kind(), a, c, ed.curve.eval(0.5 * (ed.t0 + ed.t1)), fs);
                }
            }
        }
        // CK_FACES=1: every face's name, surface kind and area
        if std::env::var_os("CK_FACES").is_some() {
            for f in b.face_ids() {
                eprintln!("FACE {} {} area={:.6}", b.face_id_str(f), b.face(f).surface.kind(), ck_topo::mass::faces_moments(b, &[f], ck_geom::Vec3::ZERO).area);
            }
        }
    }
}
