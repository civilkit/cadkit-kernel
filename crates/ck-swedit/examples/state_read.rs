//! Each saved state of a `.sldprt` file read as a part of its own: the file's solid after feature k with the features up to
//! k (in the order the file rebuilt them), and whether that history rebuilds to the state.
//!
//!     cargo run --profile fast -p ck-swedit --example state_read -- <file> [first step] [last step]
use ck_sldprt::states::States;
use ck_sldprt::Limits;
use ck_swedit::{classify, oracle, rebuild_history, Class, Tagged};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(a) = args.first() else { return };
    let bytes = std::fs::read(a).unwrap();
    let imp = ck_sldprt::import_sldprt(&bytes).unwrap();
    let t = Tagged::from_import(&imp);
    let feats = oracle::regen_order(&imp.body, t.features).unwrap_or_else(|| t.features.to_vec());
    let st = States::open(&bytes, &Limits::default()).unwrap();
    let (lo, hi) = (args.get(1).and_then(|x| x.parse().ok()).unwrap_or(0usize), args.get(2).and_then(|x| x.parse().ok()).unwrap_or(usize::MAX));
    let mut n = 0;
    for (k, f) in feats.iter().enumerate() {
        if classify(f) == Class::Skip {
            continue;
        }
        n += 1;
        if n - 1 < lo || n - 1 > hi {
            continue;
        }
        let Some(back) = u16::try_from(f.id).ok().and_then(|id| st.after(id)).and_then(|m| m.back) else {
            println!("{:3} {} [{}]: no state", n - 1, f.kind, f.name);
            continue;
        };
        let (built, tags, _) = match st.tagged_at(back, &Limits::default()) {
            Ok(x) => x,
            Err(e) => {
                println!("{:3} {} [{}]: state does not build: {e:?}", n - 1, f.kind, f.name);
                continue;
            }
        };
        let own = tags.iter().filter(|v| v.iter().any(|t| t.0 == f.id)).count();
        let t2 = Tagged { body: &built.body, tags, features: &feats[..=k], unit_mm: t.unit_mm, start: None };
        let o = rebuild_history(&t2);
        let last = o.steps.last();
        println!(
            "{:3} {} [{}]: state faces {} (own {own}) volume {:.3}; read: exact {} close {} prefix {}/{} fallback {:?}; last step {:?} {}",
            n - 1,
            f.kind,
            f.name,
            built.body.num_faces(),
            ck_topo::mass::mass_props(&built.body).volume,
            o.exact(),
            o.close(),
            o.prefix,
            o.steps.len(),
            o.fallback.as_deref().map(|x| x.chars().take(140).collect::<String>()),
            last.map(|s| s.status.clone()),
            last.map_or(String::new(), |s| s.note.chars().take(300).collect::<String>())
        );
        if std::env::var("DUMP_FEATS").is_ok() {
            if let Some(r) = o.ranges.last() {
                for j in o.features.get(r.0..r.1).unwrap_or(&[]) {
                    println!("      {}", j.to_string());
                }
            }
        }
    }
}
