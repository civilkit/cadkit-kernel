//! Random drags against rebuilds: `live_hunt <edits.tsv> [seed] [samples] [part k of n] [text]`.
//! Samples are built where the path asks for them, with the hand somewhere else each time; between them frames are asked for as a page does,
//! without volume. Every proven one is compared with a rebuild: structure, volume and area of the body, and what its triangles enclose.
use ck_json::Json;
use ck_live::{canon, Path};
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_topo::body::Body;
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
fn lerp(a: &Json, b: &Json, s: f64) -> Json {
    match (a, b) {
        (Json::Num(x), Json::Num(y)) => Json::Num(if x == y { *x } else { x + (y - x) * s }),
        (Json::Arr(x), Json::Arr(y)) if x.len() == y.len() => Json::Arr(x.iter().zip(y).map(|(x, y)| lerp(x, y, s)).collect()),
        (Json::Obj(x), Json::Obj(y)) if x.len() == y.len() => Json::Obj(x.iter().zip(y).map(|((k, x), (_, y))| (k.clone(), lerp(x, y, s))).collect()),
        _ => a.clone(),
    }
}
type Built = Option<(Rc<Body>, String, u64)>;
fn build(d0: &Json, d1: &Json, s: f64) -> Built {
    let doc = lerp(d0, d1, s);
    let r = std::panic::catch_unwind(|| {
        let part = ck_model::Part::from_json(&doc).ok()?;
        let mut ex = Ex(Brep::new());
        let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
        Some((ex.0.body?, r.errors.iter().map(|e| format!("{}:{};", e.feature, e.error.code)).collect::<String>()))
    });
    let (b, e) = r.ok().flatten()?;
    let t = canon::topo_hash(&b) ^ canon::hash(e.as_bytes());
    Some((Rc::new(b), e, t))
}
fn main() {
    std::panic::set_hook(Box::new(|_| {}));
    let a: Vec<String> = std::env::args().collect();
    let num = |k: usize, d: u64| a.get(k).map_or(d, |x| x.parse().unwrap());
    let (seed, samples, part, of) = (num(2, 1), num(3, 12), num(4, 0) as usize, num(5, 1) as usize);
    let only = a.get(6).cloned().unwrap_or_default();
    let (mut asked, mut proven, mut wrong, mut unsaid) = (0, 0, 0, 0);
    for (k, l) in std::fs::read_to_string(&a[1]).unwrap().lines().enumerate().filter(|(k, l)| k % of == part && l.contains(&only)) {
        let c: Vec<&str> = l.split('\t').collect();
        let (d0, d1) = (ck_json::parse(c[1]).unwrap(), ck_json::parse(c[c.len() - 1]).unwrap());
        let t0 = std::time::Instant::now();
        if build(&d0, &d1, 0.0).is_none() || t0.elapsed().as_secs_f64() > 0.5 {
            continue;
        }
        let mut z = 0x9E3779B97F4A7C15u64 ^ (seed << 20) ^ k as u64;
        let mut rnd = || {
            z ^= z << 13;
            z ^= z >> 7;
            z ^= z << 17;
            (z >> 11) as f64 / (1u64 << 53) as f64
        };
        for _ in 0..3 {
            rnd();
        }
        let mut p = Path::default();
        for n in 0..samples {
            let hand = rnd();
            let Some(&s) = p.need(0.0, 1.0, hand).first() else { break };
            let Some(b) = build(&d0, &d1, s) else { break };
            p.add(s, b.0, &b.1);
            if n < 2 {
                continue;
            }
            for i in 0..4 {
                // (half of them close to a sample next to a change)
                let sm = p.samples();
                let ends: Vec<f64> = sm.windows(2).filter(|w| w[0].group != w[1].group).flat_map(|w| [w[0].s, w[1].s]).collect();
                let s = if i % 2 == 0 && !ends.is_empty() { (ends[(rnd() * ends.len() as f64) as usize] + (rnd() - 0.5) * 0.2 * rnd()).clamp(0.0, 1.0) } else { rnd() };
                let f = p.frame(s, true, None, false);
                asked += 1;
                if !f.proven || f.kind == ck_live::Kind::Exact {
                    continue;
                }
                proven += 1;
                let Some(real) = build(&d0, &d1, s) else { continue };
                let g = p.frame(s, false, None, true);
                let m = ck_topo::mass::mass_props(&real.0);
                let own = ck_topo::mass::mass_props(f.body.as_ref().unwrap());
                let tri = |p: &[f32]| p.chunks_exact(9).map(|c| { let v = |i: usize| ck_geom::Vec3::new(c[i] as f64, c[i + 1] as f64, c[i + 2] as f64); v(0).dot(v(3).cross(v(6))) / 6.0 }).sum::<f64>();
                let (x, y) = (tri(&f.mesh.as_ref().unwrap().positions), tri(&ck_tess::mesh::tessellate(&real.0).mesh.positions));
                let off = |x: f64, y: f64| (x / y - 1.0).abs();
                let bad = f.topo != real.2 || off(own.volume, m.volume) > 1e-6 || off(own.area, m.area) > 1e-6 || off(x, y) > 5e-3;
                wrong += bad as usize;
                unsaid += (!g.proven) as usize;
                if bad || !g.proven {
                    println!("{} {} s={s} structure {} volume {:.6} area {:.6} triangles {:.6} err {:.1e} asked with volume: {:?} samples {:?}", if bad { "WRONG" } else { "held " }, c[0], f.topo == real.2, own.volume / m.volume, own.area / m.area, x / y, f.err, g.why, p.samples().iter().map(|x| (x.s, x.group)).collect::<Vec<_>>());
                }
            }
        }
    }
    println!("{asked} asked, {proven} proven, {wrong} wrong, {unsaid} not proven when the volume is asked for");
}
