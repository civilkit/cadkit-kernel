//! Per-frame cost of `netCurvature` as the app calls it (through the request handler: JSON in, JSON reply out), on
//! drag-frame sized nets: bicubic 8 x 8 and 12 x 12 control points, polynomial and rational, on 17 x 17 and 33 x 33
//! grids. Prints the median and p95 per call over 100 calls, and the share of the independent finite-difference check
//! (`grid` minus the exact values alone, over the whole call). The bound is generous on purpose: this test reports the
//! numbers, it does not judge a machine's speed. Every sample of these smooth nets must be confirmed.

use ck_geom::analysis::surface_curvature;
use ck_geom::net_curvature::{grid, net_surface, SampleValue};
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::Vec3;
use ck_json::Json;
use std::time::Instant;

const CALLS: usize = 100;

fn knots(n: usize, p: usize) -> Vec<f64> {
    let inner = n - p - 1;
    let mut k = vec![0.0; p + 1];
    k.extend((1..=inner).map(|i| i as f64 / (inner + 1) as f64));
    k.extend(vec![1.0; p + 1]);
    k
}

/// A wavy bicubic net of `n` x `n` points over 100 x 100 mm (a part of a styled panel), weights between 0.7 and 1.3
/// when rational.
fn net(n: usize, rational: bool) -> (Vec<f64>, Vec<Vec3>, Option<Vec<f64>>) {
    let mut pts = vec![];
    let mut w = vec![];
    for i in 0..n {
        for j in 0..n {
            let (x, y) = (100.0 * i as f64 / (n - 1) as f64, 100.0 * j as f64 / (n - 1) as f64);
            pts.push(Vec3::new(x, y, 8.0 * (x / 23.0).sin() * (y / 31.0).cos() + 0.002 * (x - 50.0) * (y - 50.0)));
            w.push(1.0 + 0.3 * ((i * 7 + j * 3) as f64).sin());
        }
    }
    (knots(n, 3), pts, rational.then_some(w))
}

fn msg(n: usize, k: &[f64], pts: &[Vec3], w: &Option<Vec<f64>>, g: usize) -> String {
    let ks: Vec<String> = k.iter().map(|x| format!("{x}")).collect();
    let ks = ks.join(",");
    let ps: Vec<String> = pts.iter().map(|p| format!("[{},{},{}]", p.x, p.y, p.z)).collect();
    let ws = w.as_ref().map(|w| format!(r#","weights":[{}]"#, w.iter().map(|x| format!("{x}")).collect::<Vec<_>>().join(","))).unwrap_or_default();
    format!(
        r#"{{"id":1,"msg":{{"type":"netCurvature","degree":[3,3],"knots":[[{ks}],[{ks}]],"size":[{n},{n}],"points":[{}]{ws},"grid":[{g},{g}]}}}}"#,
        ps.join(",")
    )
}

fn stats(mut t: Vec<f64>) -> (f64, f64) {
    t.sort_by(|a, b| a.partial_cmp(b).unwrap());
    (t[t.len() / 2], t[(t.len() * 95).div_ceil(100) - 1])
}

fn time<F: FnMut()>(mut f: F) -> (f64, f64) {
    f();
    stats((0..CALLS).map(|_| {
        let t = Instant::now();
        f();
        t.elapsed().as_secs_f64() * 1e3
    }).collect())
}

/// The exact values alone (what `grid` computes before its check), for the check's share.
fn exact_only(s: &BSplineSurface, g: usize) -> usize {
    let ((u0, u1), (v0, v1)) = s.domain();
    let mut n = 0;
    for i in 0..g {
        for j in 0..g {
            let d = s.derivs2(u0 + (u1 - u0) * i as f64 / (g - 1) as f64, v0 + (v1 - v0) * j as f64 / (g - 1) as f64);
            n += usize::from(!surface_curvature(&d, false).singular);
        }
    }
    n
}

#[test]
fn net_curvature_per_frame_cost() {
    ck_wasm::engine::install();
    println!("netCurvature per call, native {} build through ck_server::handle, {CALLS} calls each (ms)", if cfg!(debug_assertions) { "debug" } else { "optimised" });
    println!("{:<22} {:>6} {:>9} {:>9} {:>11} {:>11} {:>9} {:>9}", "net", "grid", "median", "p95", "grid med", "exact med", "check %", "json %");
    for n in [8, 12] {
        for rational in [false, true] {
            let (k, pts, w) = net(n, rational);
            let s = net_surface([3, 3], [&k, &k], Some([n, n]), &pts, w.as_deref()).unwrap();
            for g in [17, 33] {
                let body = msg(n, &k, &pts, &w, g);
                // the reply is right before it is timed: every sample confirmed, none singular or refused
                let r = ck_server::handle(body.as_bytes());
                let (j, _) = ck_server::reply::decode(&r).unwrap();
                let j = ck_json::parse(j).unwrap();
                let res = j.get("result").unwrap();
                assert_eq!(res.get_f64("confirmed"), Some((g * g) as f64), "{:?}", res.get("refused"));
                assert!(res.get_arr("refused").is_some_and(|a| a.is_empty()) && res.get_arr("singular").is_some_and(|a| a.is_empty()));
                assert!(res.get_arr("k1").unwrap().iter().all(|x| matches!(x, Json::Num(_))));
                assert!(grid(&s, g, g).iter().all(|x| matches!(x.value, SampleValue::Ok { .. })));

                let (med, p95) = time(|| {
                    std::hint::black_box(ck_server::handle(std::hint::black_box(body.as_bytes())));
                });
                let (gmed, _) = time(|| {
                    std::hint::black_box(grid(std::hint::black_box(&s), g, g));
                });
                let (emed, _) = time(|| {
                    std::hint::black_box(exact_only(std::hint::black_box(&s), g));
                });
                let name = format!("{n}x{n} bicubic {}", if rational { "rational" } else { "poly" });
                println!(
                    "{name:<22} {:>6} {med:>9.3} {p95:>9.3} {gmed:>11.3} {emed:>11.3} {:>8.1}% {:>8.1}%",
                    format!("{g}x{g}"),
                    100.0 * (gmed - emed).max(0.0) / med,
                    100.0 * (med - gmed).max(0.0) / med
                );
                // generous: a drag frame needs well under this on any machine that runs the tests
                assert!(med < 1000.0, "{name} {g}x{g}: median {med} ms");
            }
        }
    }
}
