//! Which configuration a part file was saved in, and what the file holds per configuration (research aid; no files are
//! part of the repository):
//!
//!     cargo run --release -p ck-sldprt --example config_survey -- <file.sldprt> [...]
//!
//! Per file: the numbers `N` of the `Config-N-Partition` / `-StockBodies` / `-FeatureBodies` / `-ResolvedFeatures` streams,
//! the `Keywords` and `Configuration` elements of the feature tree, the configuration rows of every XML stream that names
//! `swMostRecentConfiguration`, the `SW-MassProp-Config-N` properties, the plane features of the tree, what
//! `meta::active_config` settles on and the stream the import takes. `SURVEY_XML=1` prints the head of each XML stream.
use ck_sldprt::{container, meta, Limits};

fn main() {
    let limits = Limits::default();
    let xml = std::env::var("SURVEY_XML").is_ok();
    for (n, a) in std::env::args().skip(1).enumerate() {
        println!("### {}", n + 1);
        let Ok(bytes) = std::fs::read(&a) else { continue };
        let c = match container::open(&bytes, &limits) {
            Ok(c) => c,
            Err(e) => {
                println!("open: {}", e.code);
                continue;
            }
        };
        let mut by_kind: std::collections::BTreeMap<String, Vec<String>> = Default::default();
        for s in &c.streams {
            let name = s.name.strip_suffix("__ZLB").unwrap_or(&s.name);
            let Some(at) = name.find("Config-") else { continue };
            let rest = &name[at + 7..];
            let digits = rest.bytes().take_while(|b| b.is_ascii_digit()).count();
            let kind = format!("{}Config-N{}", if name[..at].contains("VirtualComp") { "VC/" } else { "" }, &rest[digits..]);
            by_kind.entry(kind).or_default().push(rest[..digits].to_string());
        }
        for (k, v) in &by_kind {
            if ["Partition", "StockBodies", "FeatureBodies", "ResolvedFeatures", "Properties"].iter().any(|x| k.contains(x)) && !k.contains("Ghost") {
                println!("  streams {k}: {}", v.join(","));
            }
        }
        for s in &c.streams {
            let name = s.name.strip_suffix("__ZLB").unwrap_or(&s.name);
            if !(name.contains("Xml") || name.contains("xml") || name.contains("docProps")) {
                continue;
            }
            let Some(d) = c.data(name, &limits) else { continue };
            let t = meta::utf16_or_8(&d);
            if xml {
                println!("  xml {name} {} bytes: {}", t.len(), t.chars().take(300).collect::<String>().replace('\n', " "));
            }
            let mut i = 0;
            while let Some(k) = t[i..].find('<') {
                let at = i + k;
                let Some(end) = t[at..].find('>') else { break };
                let el = &t[at..at + end + 1];
                i = at + end + 1;
                let tag = el[1..].split(|ch: char| ch.is_whitespace() || ch == '>' || ch == '/').next().unwrap_or("");
                if tag == "Keywords" || tag == "Configuration" || tag == "swConfiguration" || el.contains("swMostRecentConfiguration") {
                    // (names are private: only the ids and flags are printed)
                    let attrs: Vec<String> = el.split_whitespace().filter(|w| ["id=", "swID=", "swMostRecentConfiguration=", "swConfigurationId=", "swModelRef="].iter().any(|p| w.starts_with(p))).map(|w| w.trim_end_matches(['>', '/']).to_string()).collect();
                    println!("  {name} <{tag}> {}", attrs.join(" "));
                }
                if el.contains("SW-MassProp-Config-") {
                    let at = el.find("SW-MassProp-Config-").unwrap();
                    println!("  {name} prop {}", el[at..].chars().take(24).collect::<String>());
                }
            }
        }
        let m = meta::read(&c, &limits);
        let planes: Vec<String> = m.features.iter().filter(|f| f.kind == "Plane" || f.kind == "RefPlane").take(6).map(|f| format!("{}:{}", f.id, if ["Front", "Top", "Right"].iter().any(|s| f.name.starts_with(s)) { f.name.as_str() } else { "(other)" })).collect();
        println!("  planes {}", planes.join(" "));
        println!("  active {:?} mass {:?}", m.active_config, m.mass.as_ref().map(|x| x.volume_m3));
        match ck_sldprt::import_sldprt(&bytes) {
            Ok(i) => {
                let valid = if std::env::var("SURVEY_VALID").is_ok() { ck_check::validate(&i.body, 1e-6).first().map_or("valid".to_string(), |x| x.code.to_string()) } else { "-".into() };
                let mp = ck_topo::mass::mass_props(&i.body);
                println!("  import {} solids {} sheets {} faces {} vol {:.3} com {:.3} {:.3} {:.3} {valid}", i.stream, i.solids, i.sheets, i.body.num_faces(), mp.volume, mp.com.x, mp.com.y, mp.com.z);
                println!("  tags faces {} with-feature {} bodies {}", i.face_tags.len(), i.face_tags.iter().filter(|t| t.sw_id.is_some()).count(), i.body_tags.len());
                for n in i.notes.iter().filter(|n| n.contains("configuration") || n.contains("partition") || n.contains("WARNING")) {
                    println!("  note {}", n.chars().take(160).collect::<String>());
                }
                if let Some(set) = &i.sketches {
                    // (a hash of everything read of the sketches, to compare two builds; and each sketch's plane and frame)
                    let mut h: u64 = 0xcbf29ce484222325;
                    for b in format!("{:?}", set.sketches).bytes() {
                        h = (h ^ b as u64).wrapping_mul(0x100000001b3);
                    }
                    println!("  sketches {} hash {h:016x}", set.sketches.len());
                    if std::env::var("SURVEY_FRAMES").is_ok() {
                        for s in &set.sketches {
                            println!("    sketch id {} {:?} frame {:?}", s.feature_id, s.plane, s.frame().map(|f| (f.x, f.y)));
                        }
                    }
                }
            }
            Err(e) => println!("  import error {}", e.code),
        }
    }
}
