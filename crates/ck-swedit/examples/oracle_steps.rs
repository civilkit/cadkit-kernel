//! The history steps of `.sldprt` files against the file's own solid after each feature (`ck_swedit::oracle`): one line
//! per step with the file's state (faces, volume) and, where the read kept it, the rebuilt body's volume.
//!
//!     cargo run --release -p ck-swedit --example oracle_steps -- <file> [<file> ...]
use ck_swedit::{oracle, rebuild_history, Tagged};

fn main() {
    for a in std::env::args().skip(1) {
        let Ok(bytes) = std::fs::read(&a) else { continue };
        let imp = match ck_sldprt::import_sldprt(&bytes) {
            Ok(i) => i,
            Err(e) => {
                println!("{a}: {e}");
                continue;
            }
        };
        let t = Tagged::from_import(&imp);
        let out = rebuild_history(&t);
        let states = oracle::steps(&imp.body, &out);
        println!("{a}: prefix {} of {} steps, exact {} close {}, fallback {:?}; the file keeps the state of {} steps", out.prefix, out.steps.len(), out.exact(), out.close(), out.fallback.as_deref().map(|f| f.chars().take(200).collect::<String>()), states.len());
        for (i, s) in out.steps.iter().enumerate() {
            let st = states.iter().find(|x| x.step == i);
            let file = st.map_or("-".to_string(), |x| format!("file: faces {} volume {:.3}", x.file.0, x.file.1));
            let ours = st.and_then(|x| x.rebuilt).map_or(String::new(), |v| format!(" rebuilt volume {v:.3}"));
            let verdict = match st.and_then(|x| x.agrees()) {
                Some(true) => " SAME",
                Some(false) => " DIFFERS",
                None => "",
            };
            let before = oracle::before(&imp.body, s.sw_id).map_or(String::new(), |b| format!(" (before: faces {} volume {:.3})", b.faces, b.volume()));
            // (how the step's sketch was taken: the file's own, placed by the frame of the stream or by matching)
            let sk = match (s.note.contains("the file's sketch"), s.note.contains("frame matched")) {
                (true, true) => " [file sketch, matched]",
                (true, false) => " [file sketch, stream frame]",
                _ => "",
            };
            println!("  {i:3} {:?} {} [{}] {file}{ours}{verdict}{before}{sk}", s.status, s.kind, s.name);
        }
    }
}
