//! How far a free-form face of a part file's saved state lies from the matching face of our rebuild (a research aid: a
//! drafted wall that leaves the rebuild a few mm3 off the file's state):
//!
//!     cargo run --profile fast -p ck-swedit --example face_dev -- <file.sldprt> <part.json> <sw feature name> <our feature id> <our face name>
//!
//! Regenerates `part.json` up to and including `our feature id`, takes the file's solid after `sw feature name`, and for every
//! B-spline face of that solid near our face samples a grid on its surface and prints the signed distance (along our face's
//! outward normal) of the samples to our face's surface: min, max, mean.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_swedit::{oracle, Tagged};

struct Exec(Brep);
impl FeatureExec for Exec {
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

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let imp = ck_sldprt::import_sldprt(&std::fs::read(&a[0]).unwrap()).unwrap();
    let t = Tagged::from_import(&imp);
    let f = t.features.iter().find(|f| f.name == a[2]).expect("feature");
    let st = oracle::after(&imp.body, f.id).expect("state");
    let part = ck_model::Part::parse(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let upto = part.features.iter().position(|x| x.id == a[3]).expect("our feature") + 1;
    let mut opts = RegenOpts::default();
    opts.up_to = Some(upto as u32);
    let mut ex = Exec(Brep::new());
    regen::regen(&part, &opts, &mut ex);
    let ours = ex.0.body.expect("our body");
    let g = ours.find_face(&a[4]).expect("our face");
    let sg = &ours.face(g).surface;
    let (glo, ghi) = ours.bbox_of_faces(&[g]);
    println!("ours {} {} area {:.6}", a[4], sg.kind(), ck_topo::mass::faces_moments(&ours, &[g], ck_geom::Vec3::ZERO).area);
    let b = &st.body;
    for h in b.face_ids() {
        let sf = &b.face(h).surface;
        if !matches!(sf, ck_geom::surface::Surface::BSpline(_)) {
            continue;
        }
        let (lo, hi) = b.bbox_of_faces(&[h]);
        if lo.x > ghi.x + 1.0 || hi.x < glo.x - 1.0 || lo.y > ghi.y + 1.0 || hi.y < glo.y - 1.0 || lo.z > ghi.z + 1.0 || hi.z < glo.z - 1.0 {
            continue;
        }
        let ((u0, u1), (v0, v1)) = sf.domain();
        let (mut mn, mut mx, mut sum, mut n) = (f64::INFINITY, f64::NEG_INFINITY, 0.0, 0usize);
        for i in 0..=60 {
            for j in 0..=10 {
                let p = sf.eval(u0 + (u1 - u0) * i as f64 / 60.0, v0 + (v1 - v0) * j as f64 / 10.0);
                let (u, v, q) = sg.closest_point(p);
                let nrm = ours.outward_normal(g, u, v).normalize();
                let d = (p - q).dot(nrm);
                mn = mn.min(d);
                mx = mx.max(d);
                sum += d;
                n += 1;
            }
        }
        println!(
            "file face {} area {:.6}: signed distance to ours min {:.3e} max {:.3e} mean {:.3e} ({n} samples)",
            b.face_id_str(h),
            ck_topo::mass::faces_moments(b, &[h], ck_geom::Vec3::ZERO).area,
            mn,
            mx,
            sum / n as f64
        );
    }
}
