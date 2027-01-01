//! Where the time of a frame goes: `live_time <file.bin> [samples]`.
use ck_live::{canon, check, conform, Path};
use ck_topo::codec::{self, R};
use std::rc::Rc;
use std::time::Instant;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let z = std::fs::read(&a[1]).unwrap();
    let mut r = R::new(&z);
    let name = r.str().unwrap();
    let mut p = Path::default();
    let ms = |t: Instant| t.elapsed().as_secs_f64() * 1e3;
    let mut k = 0;
    while !r.at_end() && k < a.get(2).map_or(5, |x| x.parse().unwrap()) {
        let (s, e) = (r.f64().unwrap(), r.str().unwrap());
        let n = r.u32().unwrap() as usize;
        let b = Rc::new(codec::decode(r.bytes(n).unwrap()).unwrap());
        let t = Instant::now();
        canon::topo_hash(&b);
        let h = ms(t);
        let t = Instant::now();
        p.add(s, b, &e);
        println!("{name} add {s} {:.2} ms (hash {h:.2})", ms(t));
        k += 1;
    }
    let t = Instant::now();
    p.need(0.0, 1.0, 0.3);
    println!("need {:.2}", ms(t));
    for s in [0.31, 0.32, 0.33] {
        let g = p.frame(s, false, None, false).group;
        let g = &mut p.groups[g];
        let hi = g.cols.len();
        let once = |f: &mut dyn FnMut()| { let t = Instant::now(); f(); ms(t) };
        let best = |f: &mut dyn FnMut()| (0..5).map(|_| { let t = Instant::now(); f(); ms(t) }).fold(f64::INFINITY, f64::min);
        let (w, err) = g.pick(0, hi, s, 1e-7);
        let mut pts = g.blend(w.at, s);
        let t0 = best(&mut || drop(g.blend(w.at, s)));
        let mut b = None;
        let t1 = best(&mut || { let mut q = pts.clone(); b = g.body_at(0, hi, &w, s, &mut q).ok() });
        let mut b = g.body_at(0, hi, &w, s, &mut pts).unwrap_or_else(|_| b.unwrap());
        let mut ok = true;
        let t2 = best(&mut || { let mut q = pts.clone(); ok = g.polish(&b, w.at, s, &mut q) });
        g.polish(&b, w.at, s, &mut pts);
        let mut why = None;
        let t3 = best(&mut || why = check::body(g, w.at, &b, &pts));
        let free = g.free.clone();
        let mut fine = true;
        let t4 = best(&mut || { let mut c = b.clone(); fine = conform::resolve(&mut c, &free) });
        conform::resolve(&mut b, &free);
        let t5 = once(&mut || { g.mass(&b); });
        let no = p.frame(s - 0.004, true, None, false).no;
        let t6 = best(&mut || { p.frame(s, true, Some(no), false); });
        println!("s={s} err {err:.1e} blend {t0:.2} body {t1:.2} polish {t2:.2} {ok} check {t3:.2} {why:?} resolve {t4:.2} {fine} ({} curves, {} stations) mass {t5:.2} whole frame without mass {t6:.2}", free.len(), free.iter().map(|f| f.n).sum::<usize>());
    }
}
