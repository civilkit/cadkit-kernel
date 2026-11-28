//! The pcurves of chosen faces of an imported part against the face's surface domain (no files are part of the repository):
//!
//!     cargo run --release -p ck-sldprt --example face_pc -- <file.sldprt> <face name, as in `sldprt.F123`> [...]
//!
//! Per face: surface kind and domain, closed parameters, then per loop the (u, v) range of each coedge's pcurve and its
//! start and end, and the deviation of the pcurve from its edge.

use ck_geom::surface::Surface;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let bytes = std::fs::read(&args[0]).unwrap();
    let imp = ck_sldprt::import_sldprt(&bytes).unwrap();
    let b = &imp.body;
    for want in &args[1..] {
        for f in b.face_ids() {
            let face = b.face(f);
            if !format!("{:?}", face.name).contains(want.as_str()) {
                continue;
            }
            let s = &face.surface;
            println!("face {}: {} sense {} domain {:?} periods {:?} closed {:?}", face.name.id(), s.kind(), face.sense, s.domain(), s.periods(), ck_geom::pcurve::closed_periods(s));
            if let Surface::BSpline(bs) = s {
                println!("  bspline {}x{} degrees {} {} rational {}", bs.nu, bs.nv, bs.deg_u, bs.deg_v, bs.weights.is_some());
            }
            {
                let ((u0, u1), (v0, v1)) = s.domain();
                for (nm, v) in [("v0", v0), ("v1", v1)] {
                    let p: Vec<_> = (0..4).map(|k| s.eval(u0 + (u1 - u0) * k as f64 / 4.0, v)).collect();
                    println!("  isoline {nm}: {:.4?} {:.4?} {:.4?} {:.4?}", p[0], p[1], p[2], p[3]);
                }
            }
            for (li, &l) in face.loops.iter().enumerate() {
                println!(" loop {li}");
                for &c in &b.lp(l).coedges {
                    let ce = b.coedge(c);
                    let e = b.edge(ce.edge);
                    let Some(pc) = &ce.pcurve else {
                        println!("  coedge edge#{} rev {} NO PCURVE", ce.edge.idx(), ce.rev);
                        continue;
                    };
                    let (t0, t1) = (e.t0, e.t1);
                    let n = 24;
                    let (mut lo, mut hi) = ((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY));
                    let mut dev = 0.0f64;
                    for k in 0..=n {
                        let t = t0 + (t1 - t0) * k as f64 / n as f64;
                        let q = pc.eval(t);
                        lo = (lo.0.min(q.x), lo.1.min(q.y));
                        hi = (hi.0.max(q.x), hi.1.max(q.y));
                        dev = dev.max(s.eval(q.x, q.y).dist(e.curve.eval(t)));
                    }
                    let (a, z) = (pc.eval(if ce.rev { t1 } else { t0 }), pc.eval(if ce.rev { t0 } else { t1 }));
                    println!("  edge#{} rev {} u[{:.5},{:.5}] v[{:.5},{:.5}] start ({:.5},{:.5}) end ({:.5},{:.5}) dev {dev:.2e} len {:.4}", ce.edge.idx(), ce.rev, lo.0, hi.0, lo.1, hi.1, a.x, a.y, z.x, z.y, e.curve.eval(t0).dist(e.curve.eval(t1)));
                }
            }
        }
    }
}
