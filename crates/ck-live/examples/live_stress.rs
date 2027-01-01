//! Many frames with mesh, most of them close to a change of structure, each with its time: `live_stress <dir> [frames an edit] [part k of n]`.
//! Reads the dumps of `live_dump`; prints the slowest frames and what the triangulations took.
use ck_live::Path;
use ck_topo::codec::{self, R};
use std::rc::Rc;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let num = |k: usize, d: usize| a.get(k).map_or(d, |x| x.parse().unwrap());
    let (per, part, of) = (num(2, 40), num(3, 0), num(4, 1));
    let mut files: Vec<_> = std::fs::read_dir(&a[1]).unwrap().map(|f| f.unwrap().path()).filter(|p| p.extension().map_or(false, |x| x == "bin")).collect();
    files.sort();
    let mut times: Vec<(f64, u64, String)> = vec![];
    let (mut fresh, mut none, mut proven, mut lost) = (0, 0, 0, 0);
    for f in files.iter().skip(part).step_by(of) {
        let z = std::fs::read(f).unwrap();
        let mut r = R::new(&z);
        let Ok(name) = r.str().map(|x| x.to_string()) else { continue };
        let mut v = vec![];
        while !r.at_end() {
            // (a dump may stop in the middle)
            let (Ok(s), Ok(e), Ok(n)) = (r.f64(), r.str().map(|x| x.to_string()), r.u32()) else { break };
            let Some(b) = r.bytes(n as usize).ok().and_then(|x| codec::decode(x).ok()) else { break };
            v.push((s, e, Rc::new(b)));
        }
        v.sort_by(|x, y| x.0.total_cmp(&y.0));
        if v.len() < 4 {
            continue;
        }
        // where the structure changes, between two places of the dump
        let t: Vec<u64> = v.iter().map(|x| ck_live::canon::topo_hash(&x.2)).collect();
        let ends: Vec<usize> = (1..v.len()).filter(|&i| t[i] != t[i - 1]).collect();
        for set in [4, 7, v.len()] {
            let mut p = Path::default();
            for k in 0..set {
                let x = &v[k * (v.len() - 1) / (set - 1)];
                p.add(x.0, x.2.clone(), &x.1);
            }
            let mut seed = 0x9E3779B97F4A7C15u64 ^ f.to_string_lossy().len() as u64;
            let mut rnd = || {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                (seed >> 11) as f64 / (1u64 << 53) as f64
            };
            for j in 0..per {
                let s = if j % 4 != 0 && !ends.is_empty() {
                    // (nearer and nearer to one of the places next to a change, from both sides)
                    let i = ends[j % ends.len()];
                    let (x, y) = (v[i - 1].0, v[i].0);
                    let near = 10f64.powf(-9.0 * rnd());
                    if rnd() < 0.5 { x + (y - x) * near } else { y - (y - x) * near }
                } else {
                    v[0].0 + (v[v.len() - 1].0 - v[0].0) * rnd()
                };
                let scope = ck_tess::cdt::StepScope::start(u64::MAX - 1);
                let t0 = std::time::Instant::now();
                match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| p.frame(s, true, None, false))) {
                    Ok(fr) => {
                        let ms = t0.elapsed().as_secs_f64() * 1e3;
                        let m = fr.mesh.as_ref();
                        fresh += m.map_or(0, |m| m.fresh);
                        none += m.map_or(0, |m| m.folded);
                        proven += usize::from(fr.proven);
                        times.push((ms, u64::MAX - 1 - ck_tess::cdt::StepScope::left().unwrap(), format!("{name} s={s} set {set} {:?}", fr.why)));
                    }
                    Err(_) => {
                        lost += 1;
                        println!("PANIC {name} s={s} set {set}");
                        break;
                    }
                }
                drop(scope);
            }
        }
    }
    let q = |v: &mut Vec<f64>| { v.sort_by(f64::total_cmp); [0.5, 0.9, 0.99, 0.999, 1.0].map(|p| v[((v.len() - 1) as f64 * p) as usize]) };
    println!("{} frames, {proven} proven, {fresh} faces meshed again, {none} without triangles, {lost} panics", times.len());
    println!("ms p50 p90 p99 p99.9 max: {:.2?}", q(&mut times.iter().map(|x| x.0).collect()));
    println!("steps of the triangulations: {:.0?}", q(&mut times.iter().filter(|x| x.1 > 0).map(|x| x.1 as f64).collect::<Vec<_>>().into_iter().chain([0.0]).collect()));
    for by in [0, 1] {
        times.sort_by(|x, y| if by == 0 { y.0.total_cmp(&x.0) } else { y.1.cmp(&x.1) });
        times.iter().take(6).for_each(|x| println!("{:9.1} ms {:9} steps  {}", x.0, x.1, x.2));
    }
}
