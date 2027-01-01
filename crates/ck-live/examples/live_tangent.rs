//! Random samples of small parts just past a tangency; every proven frame against a rebuild. `live_tangent [rounds] [seed]`
#[path = "../tests/part/mod.rs"]
mod part;
use ck_live::Path;
use part::*;

fn main() {
    let a: Vec<u64> = std::env::args().skip(1).map(|x| x.parse().unwrap()).collect();
    let (rounds, seed) = (a.first().copied().unwrap_or(200), a.get(1).copied().unwrap_or(1));
    let cut = |s: String, cap: f64| build(&[sketch("F1", "top", &PLATE, &[]), extrude("F2", "add", "F1", 10.0), s, if cap > 0.0 { extrude("F4", "add", "F3", cap) } else { extrude("F4", "cut", "F3", 1.0) }].join(","));
    // (tangent at s = 0 each)
    let kinds: Vec<(&str, Box<dyn Fn(f64) -> Built>)> = vec![
        ("notch", Box::new(move |s| cut(sketch("F3", "top", &[], &[(34.0 - 7.0 * s, 3.0, 4.0)]), 0.0))),
        ("boss", Box::new(move |s| cut(sketch("F3", "top", &[], &[(34.0 - 7.0 * s, 3.0, 4.0)]), 14.0))),
        ("grows", Box::new(move |s| cut(sketch("F3", "top", &[], &[(20.0, 3.0, 10.0 + 6.0 * s)]), 0.0))),
        ("two", Box::new(move |s| build(&[sketch("F1", "top", &PLATE, &[(0.0, 0.0, 5.0)]), extrude("F2", "add", "F1", 10.0), sketch("F3", "top", &[], &[(9.0 - 8.0 * s, 0.0, 4.0)]), extrude("F4", "cut", "F3", 1.0)].join(",")))),
        ("across", Box::new(move |s| build(&[sketch("F1", "top", &PLATE, &[]), extrude("F2", "add", "F1", 10.0), sketch("F3", "front", &[], &[(0.0, 13.0 - 5.0 * s, 3.0)]), extrude("F4", "cut", "F3", 1.0)].join(",")))),
    ];
    for (name, make) in &kinds {
        let (mut asked, mut proven, mut wrong) = (0, 0, 0);
        for r in 0..rounds {
            let mut z = 0x9E3779B97F4A7C15u64 ^ (seed << 32) ^ (r << 8);
            let mut rnd = || {
                z ^= z << 13;
                z ^= z >> 7;
                z ^= z << 17;
                (z >> 11) as f64 / (1u64 << 53) as f64
            };
            (0..3).for_each(|_| { rnd(); });
            let mut p = Path::default();
            let x0 = 10f64.powf(-5.0 + 4.0 * rnd());
            p.add(x0, make(x0), "");
            for _ in 0..2 + (rnd() * 7.0) as usize {
                let s = x0 + (0.95 - x0) * rnd().powi(2);
                p.add(s, make(s), "");
            }
            for _ in 0..12 {
                let s = x0 + (0.95 - x0) * rnd().powi(2);
                let f = p.frame(s, true, None, false);
                asked += 1;
                if !f.proven { continue; }
                proven += 1;
                let (m, own) = (ck_topo::mass::mass_props(&make(s)), ck_topo::mass::mass_props(f.body.as_ref().unwrap()));
                if (own.volume / m.volume - 1.0).abs() > 1e-6 || (own.area / m.area - 1.0).abs() > 1e-6 {
                    wrong += 1;
                    eprintln!("WRONG");
                    if wrong <= 3 {
                        let g = p.frame(s, false, None, true);
                        println!("{name} s={s:.6} volume {:.6} area {:.6} err {:.1e} with volume {:?} samples {:?}", own.volume / m.volume, own.area / m.area, f.err, g.why, p.samples().iter().map(|x| (x.s, x.group)).collect::<Vec<_>>());
                    }
                }
            }
        }
        println!("{name}: {asked} asked, {proven} proven, {wrong} wrong");
    }
}
