//! How long a frame with its picture takes far outside the samples, where outlines fold over themselves: `live_far <pull files of live_pull>`.
//! Without a clock (none is installed here), so the steps alone have to end it.
#[path = "live_pull.rs"]
#[allow(dead_code)]
mod pull;
use ck_live::Path;
fn main() {
    let mut all: Vec<(f64, String)> = vec![];
    for file in std::env::args().skip(1) {
        let text = std::fs::read_to_string(&file).unwrap();
        let rows: Vec<(f64, &str)> = text.lines().filter(|l| l.ends_with("\tsample")).map(|l| { let c: Vec<&str> = l.split('\t').collect(); (c[0].parse().unwrap(), c[1]) }).collect();
        let mut p = Path::default();
        for r in &rows {
            if let Some((b, e)) = pull::build(r.1) {
                p.add(r.0, b, &e);
            }
        }
        let most = rows.iter().fold(0.0, |a: f64, r| a.max(r.0.abs()));
        let mut worst = (0.0, String::new());
        for k in -40..=40 {
            let s = most * (k as f64 * 0.1 + 0.013);
            let t = std::time::Instant::now();
            let f = p.frame(s, true, None, false);
            let ms = t.elapsed().as_secs_f64() * 1e3;
            if ms > worst.0 {
                worst = (ms, format!("{file} s {s:.4} ({:.2} of the range) {:?} picture {}", k as f64 * 0.1, f.why, f.mesh.is_some()));
            }
        }
        all.push(worst);
    }
    all.sort_by(|a, b| b.0.total_cmp(&a.0));
    all.iter().take(25).for_each(|x| println!("{:7.1} ms {}", x.0, x.1));
}
