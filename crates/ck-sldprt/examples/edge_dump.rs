//! Edges of an imported part by index: curve kind, ends, middle and the faces that use each (native diagnostics).
//!
//!     cargo run --profile fast -p ck-sldprt --example edge_dump -- <file.sldprt> <edge index> [...]
fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let bytes = std::fs::read(&args[0]).unwrap();
    let imp = ck_sldprt::import_sldprt(&bytes).unwrap();
    let b = &imp.body;
    for w in &args[1..] {
        let want: usize = w.parse().unwrap();
        for e in b.edge_ids() {
            if e.idx() != want {
                continue;
            }
            let ed = b.edge(e);
            let (t0, t1) = (ed.t0, ed.t1);
            let p = |t: f64| ed.curve.eval(t);
            println!("edge#{want}: {} t[{t0:.5},{t1:.5}] start {:.4?} mid {:.4?} end {:.4?}", ed.curve.kind(), p(t0), p(0.5 * (t0 + t1)), p(t1));
            for f in b.face_ids() {
                for &l in &b.face(f).loops {
                    for &c in &b.lp(l).coedges {
                        let ce = b.coedge(c);
                        if ce.edge == e {
                            println!("  used by {} loop {:?} rev {} pcurve {}", b.face(f).name.id(), l, ce.rev, ce.pcurve.is_some());
                        }
                    }
                }
            }
        }
    }
}
