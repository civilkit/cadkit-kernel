//! Quadrature of a closed-spline face from the surface itself (native diagnostics, no mass_props):
//! area and divergence-theorem volume term (outward normal of the face) of
//!   * the islands: the uv interiors of the loops that close inside the domain,
//!   * the band between the domain start (v lowest) and the loop that winds the closed u direction,
//!   * the whole surface between v0 and v1 (the tube a wrapping loop could be read as bounding).
//!
//!     cargo run --profile fast -p ck-sldprt --example surf_area -- <file.sldprt> <face name, as in `sldprt.F123`> <v0> <v1>
use ck_geom::Vec2;

fn inside(poly: &[Vec2], q: Vec2) -> bool {
    let mut c = false;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            c = !c;
        }
    }
    c
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let imp = ck_sldprt::import_sldprt(&std::fs::read(&a[0]).unwrap()).unwrap();
    let b = &imp.body;
    let (v0, v1): (f64, f64) = (a[2].parse().unwrap(), a[3].parse().unwrap());
    for f in b.face_ids() {
        if b.face(f).name.id() != a[1] {
            continue;
        }
        let face = b.face(f);
        let s = &face.surface;
        let ((du0, du1), (dv0, _)) = s.domain();
        let mut islands: Vec<Vec<Vec2>> = vec![];
        let mut wrap: Vec<Vec2> = vec![];
        for &l in &face.loops {
            let mut poly: Vec<Vec2> = vec![];
            for &c in &b.lp(l).coedges {
                let (t0, t1) = b.coedge_params(c);
                for k in 0..=24 {
                    let t = t0 + (t1 - t0) * k as f64 / 24.0;
                    poly.push(b.coedge_uv(c, t, None));
                }
            }
            let (p, q) = (poly[0], *poly.last().unwrap());
            if (p.x - q.x).abs() > 0.5 * (du1 - du0) {
                wrap = poly;
            } else {
                islands.push(poly);
            }
        }
        wrap.sort_by(|p, q| p.x.total_cmp(&q.x));
        let band_top = |u: f64| -> f64 {
            let i = wrap.partition_point(|p| p.x < u).clamp(1, wrap.len() - 1);
            let (p, q) = (wrap[i - 1], wrap[i]);
            p.y + (q.y - p.y) * ((u - p.x) / (q.x - p.x).max(1e-300)).clamp(0.0, 1.0)
        };
        let (nu, nv) = (400usize, 2000usize);
        let (mut ia, mut iv, mut ba, mut bv, mut ta, mut tv) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let cell = |u: f64, v: f64, du: f64, dv: f64| -> (f64, f64) {
            let h = 1e-6;
            let su = (s.eval(u + h, v) - s.eval(u - h, v)) * (0.5 / h);
            let sv = (s.eval(u, v + h) - s.eval(u, v - h)) * (0.5 / h);
            let n = su.cross(sv);
            let no = b.outward_normal(f, u, v);
            let sgn = if n.dot(no) >= 0.0 { 1.0 } else { -1.0 };
            (n.len() * du * dv, s.eval(u, v).dot(n) * sgn / 3.0 * du * dv)
        };
        let (dv_lo, dv_hi) = (islands.iter().flatten().map(|p| p.y).fold(f64::MAX, f64::min), islands.iter().flatten().map(|p| p.y).fold(f64::MIN, f64::max));
        for i in 0..nu {
            for j in 0..nv {
                let u = du0 + (du1 - du0) * (i as f64 + 0.5) / nu as f64;
                // islands and the band live in different v ranges: sample each on its own grid
                let vi = dv_lo + (dv_hi - dv_lo) * (j as f64 + 0.5) / nv as f64;
                let (du, dvi) = ((du1 - du0) / nu as f64, (dv_hi - dv_lo) / nv as f64);
                if islands.iter().any(|p| inside(p, Vec2::new(u, vi))) {
                    let (x, y) = cell(u, vi, du, dvi);
                    ia += x;
                    iv += y;
                }
                if !wrap.is_empty() {
                    let top = band_top(u);
                    let vb = dv0 + (top - dv0) * (j as f64 + 0.5) / nv as f64;
                    let (x, y) = cell(u, vb, du, (top - dv0) / nv as f64);
                    ba += x;
                    bv += y;
                }
                let vt = v0 + (v1 - v0) * (j as f64 + 0.5) / nv as f64;
                let (x, y) = cell(u, vt, du, (v1 - v0) / nv as f64);
                ta += x;
                tv += y;
            }
        }
        let br = ck_topo::mass::face_integral::<2>(b, f, 1, &|p, n| [n.len(), p.dot(n) / 3.0]);
        println!("{}: {} islands, wrapping loop {}", a[1], islands.len(), !wrap.is_empty());
        println!("  islands:   area {ia:.4} volume term {iv:.4}");
        println!("  band below the wrapping loop: area {ba:.4} volume term {bv:.4}");
        println!("  whole surface v in [{v0},{v1}]: area {ta:.4} volume term {tv:.4}");
        println!("  mass.rs face_integral (area, volume term): {:.4} {:.4}", br[0], br[1]);
    }
}
