//! One feature of a `.sldprt` file read on its own (`ck_swedit::one_step`): from the file's solid after it, run on the
//! file's solid before it. Prints the features read, the volume change and the centre of mass against the file's.
//!
//!     cargo run --profile fast -p ck-swedit --example one_step -- <file> <feature name> [<feature name> ...]
use ck_swedit::{one_step, Tagged};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let bytes = std::fs::read(&args[0]).expect("read");
    let imp = ck_sldprt::import_sldprt(&bytes).expect("import");
    let t = Tagged::from_import(&imp);
    for name in &args[1..] {
        match one_step(&t, name) {
            Ok(s) => {
                // ONE_STEP_DUMP=<dir>: the file's solid before the feature (`<name>.before.ckb`, ck_topo::codec) and the
                // features read, whole (`<name>.feats.json`), for the blend_probe example
                if let Ok(dir) = std::env::var("ONE_STEP_DUMP") {
                    let f = t.features.iter().find(|f| &f.name == name).unwrap();
                    if let Some(b0) = ck_swedit::oracle::before(t.body, f.id) {
                        let _ = std::fs::write(format!("{dir}/{name}.before.ckb"), ck_topo::codec::encode(&b0.body));
                    }
                    let js: Vec<String> = s.feats.iter().map(|j| j.to_string()).collect();
                    let _ = std::fs::write(format!("{dir}/{name}.feats.json"), format!("[{}]", js.join(",")));
                }
                println!("{name}: {}", s.note);
                for j in &s.feats {
                    println!("    {}", j.to_string().chars().take(1200).collect::<String>());
                }
                let c = |v: ck_geom::Vec3| format!("({:.4}, {:.4}, {:.4})", v.x, v.y, v.z);
                println!("  before {:.3} {}", s.before.0, c(s.before.1));
                println!("  file   {:.3} {}  delta {:.3}", s.file.0, c(s.file.1), s.file.0 - s.before.0);
                match s.ours {
                    Some((v, com)) => println!("  ours   {v:.3} {}  delta {:.3}  rel {:.2e}  same {}  errors {:?}", c(com), v - s.before.0, (v - s.file.0) / (s.file.0 - s.before.0), s.same, s.errors),
                    None => println!("  ours   no body; errors {:?}", s.errors),
                }
            }
            Err(e) => println!("{name}: {e}"),
        }
        // (`ALT=<json patch>`: the features read, with each one's fields replaced by the patch, run again: e.g.
        // `ALT='{"filletType":"constant","radius":7.12}'` or `ALT='{"radiusLaw":"linear"}'`)
        if let (Ok(alt), Ok(s)) = (std::env::var("ALT"), one_step(&t, name)) {
            let patch = ck_json::parse(&alt).expect("ALT json");
            let f = t.features.iter().find(|f| &f.name == name).unwrap();
            let b0 = ck_swedit::oracle::before(t.body, f.id).unwrap();
            let mut sess = ck_swedit::session::Session::with_start(Some(std::rc::Rc::new(b0.body.clone())));
            let mut feats = vec![ck_swedit::imported::start_feature("F1", "start")];
            for j in &s.feats {
                let mut j = j.clone();
                if let (ck_json::Json::Obj(kv), ck_json::Json::Obj(pv)) = (&mut j, &patch) {
                    for (k, v) in pv {
                        kv.retain(|x| &x.0 != k);
                        if *v != ck_json::Json::Null {
                            kv.push((k.clone(), v.clone()));
                        }
                    }
                    if patch.get("radii").is_some() || patch.get("radius").is_some() {
                        for (k, v) in kv.iter_mut() {
                            if k == "edges" {
                                if let ck_json::Json::Arr(es) = v {
                                    for e in es.iter_mut() {
                                        if let ck_json::Json::Obj(ev) = e {
                                            ev.retain(|x| x.0 != "radii");
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                feats.push(j);
            }
            match sess.rebuild(&feats) {
                Ok((Some(b), _)) => {
                    let mp = ck_topo::mass::mass_props(&b);
                    println!("  ALT {alt}: delta {:.3} issues {} errors {:?}", mp.volume - s.before.0, ck_check::validate(&b, 1e-6).len(), sess.error_details());
                }
                other => println!("  ALT {alt}: {:?}", other.map(|x| x.1)),
            }
        }
    }
}
