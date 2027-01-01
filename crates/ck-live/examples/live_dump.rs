//! Builds every edit of a file (`name \t part at 0 \t ... \t part at 1`, stdin) at a list of `s` values and writes the bodies to
//! `<dir>/<n>.bin`, so that the blending can be measured again and again without a rebuild (examples/live_eval.rs).
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_topo::codec::{self, W};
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
fn lerp(a: &Json, b: &Json, s: f64) -> Json {
    match (a, b) {
        (Json::Num(x), Json::Num(y)) => Json::Num(if x == y { *x } else { x + (y - x) * s }),
        (Json::Arr(x), Json::Arr(y)) if x.len() == y.len() => Json::Arr(x.iter().zip(y).map(|(x, y)| lerp(x, y, s)).collect()),
        (Json::Obj(x), Json::Obj(y)) if x.len() == y.len() => Json::Obj(x.iter().zip(y).map(|((k, x), (_, y))| (k.clone(), lerp(x, y, s))).collect()),
        _ => a.clone(),
    }
}
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (dir, step, off) = (&a[1], a[2].parse::<usize>().unwrap(), a[3].parse::<usize>().unwrap());
    std::panic::set_hook(Box::new(|_| {}));
    let mut seed = 0x9e37_79b9u64;
    for (n, l) in std::io::stdin().lines().enumerate() {
        let l = l.unwrap();
        let mut ss: Vec<f64> = vec![0.0, 1.0, 0.5, 0.25, 0.75, 0.125, 0.375, 0.625, 0.875];
        for _ in 0..5 {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ss.push((seed >> 33) as f64 / (1u64 << 31) as f64);
        }
        ss.extend((0..8).map(|i| (2 * i + 1) as f64 / 16.0));
        let file = format!("{dir}/{n}.bin");
        if n % step != off || std::path::Path::new(&file).exists() {
            continue;
        }
        let c: Vec<&str> = l.split('\t').collect();
        let (d0, d1) = (ck_json::parse(c[1]).unwrap(), ck_json::parse(c[c.len() - 1]).unwrap());
        let mut w = W::new();
        w.str(c[0]);
        let t0 = std::time::Instant::now();
        for (i, &s) in ss.iter().enumerate() {
            let t = t0.elapsed().as_secs_f64();
            if i >= 14 && t > 15.0 || t > 45.0 {
                break;
            }
            let doc = lerp(&d0, &d1, s);
            let r = std::panic::catch_unwind(|| {
                let part = ck_model::Part::from_json(&doc).ok()?;
                let mut ex = Ex(Brep::new());
                let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
                Some((ex.0.body?, r.errors.iter().map(|e| format!("{}:{};", e.feature, e.error.code)).collect::<String>()))
            });
            let Some((b, errs)) = r.ok().flatten() else { continue };
            w.f64(s);
            w.str(&errs);
            let z = codec::encode(&b);
            w.u32(z.len() as u32);
            w.buf.extend_from_slice(&z);
        }
        std::fs::write(&file, &w.buf).unwrap();
        println!("{n}\t{}\t{:.1}s", c[0], t0.elapsed().as_secs_f64());
    }
}
