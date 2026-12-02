//! Lists the streams and Parasolid transmits of a file and what each transmit holds, then builds the imported bodies the
//! way the import does for a part with an empty live partition: `container_diag FILE` (`DIAG_STREAMS=1`: the streams and
//! where the transmits are, nothing read or built).
use ck_sldprt::{container, error::Limits, ir, xt};
fn main() {
    let p = std::env::args().nth(1).unwrap();
    let bytes = std::fs::read(&p).unwrap();
    let limits = Limits::default();
    let c = container::open(&bytes, &limits).unwrap();
    println!("kind {:?}, {} streams, damaged {:?}", c.kind, c.streams.len(), c.damaged.iter().map(|d| format!("{}: {}", d.name, d.why)).collect::<Vec<_>>());
    println!("warnings {:?}", c.warnings);
    let mut names: Vec<_> = c.streams.iter().map(|s| (s.name.clone(), s.data.len(), s.crc_ok)).collect();
    names.sort();
    for (n, l, ok) in names.iter().take(80) { println!("  stream {n} {l} crc_ok={ok}"); }
    let ts = c.transmits(&limits).unwrap();
    println!("{} transmits", ts.len());
    if std::env::var("DIAG_STREAMS").is_ok() {
        // (only where the transmits are: nothing is read or built)
        for t in &ts {
            println!("  transmit {} {:?} {} bytes", t.stream, t.kind, t.data.len());
        }
        return;
    }
    for t in &ts {
        let r = xt::read_xt(&t.data, &limits);
        match r {
            Ok(x) => {
                let mut kinds: std::collections::BTreeMap<String, usize> = Default::default();
                for n in x.nodes.values() { *kinds.entry(format!("{:?}", xt::node_name(n.ty).unwrap_or("?"))).or_default() += 1; }
                let e = ir::extract(&x, &limits);
                println!("  transmit {} {:?} {} bytes, {} nodes, partition={} schema {}: extract {}", t.stream, t.kind, t.data.len(), x.nodes.len(), x.partition, x.schema_id, match &e { Ok(i) => format!("ok bodies={} solid_faces={} sheet_faces={}", i.bodies.len(), i.solid_faces(), i.sheet_faces()), Err(e) => format!("{}: {}", e.code, e.message) });
                let top: Vec<_> = kinds.iter().filter(|(k, _)| matches!(k.as_str(), "\"BODY\"" | "\"FACE\"" | "\"REGION\"" | "\"SHELL\"" | "\"EDGE\"" | "\"ASSEMBLY\"" | "\"INSTANCE\"" | "\"WORLD\"" | "\"PART\"" | "\"POINT\"")).collect();
                println!("      {:?}", top);
            }
            Err(e) => println!("  transmit {} {:?} {} bytes: read_xt {}: {}", t.stream, t.kind, t.data.len(), e.code, e.message),
        }
    }
    // the fallback of import_container (step 2): all solid bodies of the Part transmits built together
    let mut irs = vec![];
    for t in &ts {
        if t.kind != container::TransmitKind::Part { continue; }
        if let Ok(x) = xt::read_xt(&t.data, &limits) { if let Ok(i) = ir::extract(&x, &limits) { if i.solid_faces() > 0 { irs.push(i); } } }
    }
    let refs: Vec<&ir::Ir> = irs.iter().collect();
    println!("fallback: {} solid Part transmits, {} faces in all", refs.len(), refs.iter().map(|i| i.solid_faces()).sum::<usize>());
    let t0 = std::time::Instant::now();
    match ck_sldprt::build::build(&refs, &limits) {
        Ok(b) => println!("fallback build ok in {:?}: solids {} parts {} notes {:?}", t0.elapsed(), b.solids, b.parts.len(), b.notes.iter().take(5).collect::<Vec<_>>()),
        Err(e) => println!("fallback build FAILED in {:?}: {}: {}", t0.elapsed(), e.code, e.message),
    }
    // one at a time: which bodies fail alone
    let mut bad = 0;
    for (k, i) in refs.iter().enumerate() {
        if let Err(e) = ck_sldprt::build::build(&[*i], &limits) { bad += 1; if bad <= 5 { println!("  body #{k} ({} faces) alone: {}: {}", i.solid_faces(), e.code, e.message); } }
    }
    println!("{bad} of {} bodies fail alone", refs.len());
}
