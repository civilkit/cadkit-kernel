//! The model states a part file keeps for its features (`states`): the marks of the main line, the mark each feature
//! record names, and the solid at each of those marks (faces, volume in mm^3, area in mm^2).
//!
//!     cargo run --release -p ck-sldprt --example dump_states -- <file.sldprt> [...]
//!
//! `STATES_ALL=1` builds the solid at every mark of the line, not only at the marks the features name.
use ck_sldprt::states::States;
use ck_sldprt::Limits;

fn main() {
    let limits = Limits::default();
    let all = std::env::var("STATES_ALL").is_ok();
    for a in std::env::args().skip(1) {
        let Ok(bytes) = std::fs::read(&a) else { continue };
        let st = match States::open(&bytes, &limits) {
            Ok(s) => s,
            Err(e) => {
                println!("{a}: {}: {}", e.code, e.message);
                continue;
            }
        };
        println!("{a}: stream {}, {} marks on the main line, {} feature marks", st.stream, st.line.len(), st.marks.len());
        println!("  line (current first): {}", st.line.iter().map(|m| format!("{}{}", m.id, if m.initial { "(initial)" } else if m.change.is_none() { "(no change)" } else { "" })).collect::<Vec<_>>().join(" "));
        let show = |back: usize| -> String {
            match st.built_at(back, &limits) {
                Ok((b, f)) => {
                    let mp = ck_topo::mass::mass_props(&b.body);
                    let refused: usize = b.parts.iter().map(|p| p.refused.len()).sum();
                    format!("faces {} volume {:.3} area {:.3} solids {}{}{}", b.body.num_faces(), mp.volume, mp.area, b.solids, if refused > 0 { format!(" refused {refused}") } else { String::new() }, if f.total() > 0 { format!(" FAULTS {f:?}") } else { String::new() })
                }
                Err(e) => format!("no solid: {}: {}", e.code, e.message.chars().take(120).collect::<String>()),
            }
        };
        for m in &st.marks {
            let state = match m.back {
                Some(b) => show(b),
                None => "mark not on the main line".to_string(),
            };
            println!("  after {:28} id {:5} mark {:6} back {:>3}: {state}", m.feature, m.id, m.mark, m.back.map_or("-".to_string(), |b| b.to_string()));
        }
        if all {
            for (b, m) in st.line.iter().enumerate() {
                if m.initial {
                    continue;
                }
                println!("  back {b:3} mark {:6}: {}", m.id, show(b));
            }
        }
    }
}
