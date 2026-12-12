//! Survey of assemblies' mates and their conversion to joints (manual checking on files outside the repository).
//!
//! `cargo run --example asm_mates -p ck-sldprt -- [--dump N] FILE...`: per file the tree (components, referenced files), the
//! version stamps, the mates by kind, their side records (versions, offsets, mate numbers), what `joints::convert` makes of
//! them (every leaf its own body), and the joint residual at the tree's placements. `--dump N` prints the bytes of mate N's
//! record of each file (hex, 32 per line) for layout work; `--raw DIR` (after `--dump`) writes each file's mate list
//! stream and tree XML to `DIR/<index>.mates` / `.tree`. Paths are printed as given.

use ck_sldprt::asm::AsmComponent;
use ck_sldprt::joints::{self, frame_by};
use ck_sldprt::{container, mate_sides, mates, Limits};
use std::collections::BTreeMap;

fn mul(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    let mut m = [0.0; 16];
    for r in 0..4 {
        for c in 0..4 {
            m[r * 4 + c] = (0..4).map(|k| a[r * 4 + k] * b[k * 4 + c]).sum();
        }
    }
    m
}

fn leaves(c: &[AsmComponent], parent: &[f64; 16], path: &str, out: &mut Vec<(String, [f64; 16], bool)>) {
    for x in c {
        let p = if path.is_empty() { x.name.clone() } else { format!("{path}/{}", x.name) };
        let w = mul(parent, &x.transform);
        if x.children.is_empty() {
            out.push((p, w, x.suppressed));
        } else {
            leaves(&x.children, &w, &p, out);
        }
    }
}

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut dump: Option<usize> = None;
    if args.first().map(|s| s.as_str()) == Some("--dump") {
        dump = args.get(1).and_then(|s| s.parse().ok());
        args.drain(..2);
    }
    let detail = args.first().map(|s| s.as_str()) == Some("--detail");
    if detail {
        args.remove(0);
    }
    let mut raw_dir: Option<String> = None;
    if args.first().map(|s| s.as_str()) == Some("--raw") {
        raw_dir = args.get(1).cloned();
        args.drain(..2);
    }
    let limits = Limits::default();
    for (fi, path) in args.iter().enumerate() {
        let bytes = match std::fs::read(path) {
            Ok(b) => b,
            Err(e) => {
                println!("{path}: {e}");
                continue;
            }
        };
        println!("==== {path} ({} bytes)", bytes.len());
        let c = match container::open(&bytes, &limits) {
            Ok(c) => c,
            Err(e) => {
                println!("  container: {e}");
                continue;
            }
        };
        let tree = match ck_sldprt::asm::read_container(&c, None, &limits) {
            Ok(t) => t,
            Err(e) => {
                println!("  tree: {e}");
                continue;
            }
        };
        if let Some(d) = c.data("swXmlContents/COMPINSTANCETREE", &limits) {
            let t = ck_sldprt::meta::utf16_or_8(&d);
            if let Some(i) = t.find("swVersion=\"") {
                let v: String = t[i + 11..].chars().take_while(|c| *c != '"').collect();
                println!("  tree swVersion {v}");
            }
        }
        let walk = tree.walk();
        let id = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        let mut lv = vec![];
        leaves(&tree.components, &id, "", &mut lv);
        let subs = walk.iter().filter(|x| !x.children.is_empty()).count();
        println!(
            "  config `{}` of {}, components {} (leaves {}, sub-assemblies {}, suppressed {}, hidden {}, flexible {}), referenced files {}, grounded {:?}",
            tree.configuration,
            tree.configurations.len(),
            tree.count,
            lv.len(),
            subs,
            walk.iter().filter(|x| x.suppressed).count(),
            walk.iter().filter(|x| x.hidden).count(),
            walk.iter().filter(|x| x.flexible).count(),
            tree.referenced_files().len(),
            tree.grounded().map(|g| g.name.clone())
        );
        for n in &tree.notes {
            println!("  note: {n}");
        }
        let lists = mates::read_container(&c, &limits);
        let cid = tree.configurations.iter().find(|x| x.name == tree.configuration).and_then(|x| x.id).or(if tree.configurations.is_empty() { Some(0) } else { None });
        println!("  mate lists {:?}, active id {:?}", lists.iter().map(|l| (l.config_id, l.mates.len())).collect::<Vec<_>>(), cid);
        let Some(list) = mates::list_for(&lists, cid) else {
            println!("  no mate list for the configuration");
            continue;
        };
        if let Some(dir) = &raw_dir {
            let name = c.streams.iter().find(|s| s.name.contains(&format!("Config-{}-MatesList", list.config_id))).map(|s| s.name.clone());
            if let Some(d) = name.and_then(|n| c.data(n.strip_suffix("__ZLB").unwrap_or(&n), &limits)) {
                let _ = std::fs::write(format!("{dir}/{fi}.mates"), &d);
            }
            if let Some(d) = c.data("swXmlContents/COMPINSTANCETREE", &limits) {
                let _ = std::fs::write(format!("{dir}/{fi}.tree"), ck_sldprt::meta::utf16_or_8(&d));
            }
        }
        let mut kinds: BTreeMap<&str, usize> = BTreeMap::new();
        let mut classes: BTreeMap<String, usize> = BTreeMap::new();
        let (mut sides_total, mut own2, mut versions, mut offs, mut geo_err) = (0, 0, BTreeMap::<u32, usize>::new(), BTreeMap::<usize, usize>::new(), BTreeMap::<String, usize>::new());
        let mut nums: BTreeMap<&str, usize> = BTreeMap::new();
        for m in &list.mates {
            *kinds.entry(m.kind).or_default() += 1;
            if let Some(cl) = &m.class {
                *classes.entry(cl.clone()).or_default() += 1;
            }
            sides_total += m.sides.len();
            let own = m.sides.iter().filter(|s| s.mate == m.id).count();
            if own == 2 {
                own2 += 1;
            }
            for s in &m.sides {
                *versions.entry(s.version).or_default() += 1;
                let k = if s.mate == m.id {
                    "own"
                } else if s.mate == mate_sides::UNSET {
                    "unset"
                } else {
                    "other"
                };
                *nums.entry(k).or_default() += 1;
                match &s.geometry {
                    Ok(_) => *offs.entry(s.offset).or_default() += 1,
                    Err(e) => *geo_err.entry(e.clone()).or_default() += 1,
                }
            }
        }
        println!("  mates {} (folders {}, suppressed {}), kinds {:?}", list.mates.len(), list.folders, list.mates.iter().filter(|m| m.suppressed).count(), kinds);
        println!("  declared classes {:?}", classes);
        println!("  side records {sides_total}, mates with exactly 2 own sides {own2}, side numbers {nums:?}, versions {versions:?}, geometry offsets {offs:?}, unread {geo_err:?}");
        let body = |p: &str| -> Result<(String, [f64; 16]), String> { lv.iter().find(|x| x.0 == p).map(|x| (x.0.clone(), x.1)).ok_or_else(|| format!("`{p}` is not a placed part")) };
        let conv = joints::convert(&tree, list, &body);
        let mut reasons: BTreeMap<String, usize> = BTreeMap::new();
        let mut conv_n = 0;
        for (m, o) in list.mates.iter().zip(conv.outcomes.iter()) {
            match (&o.joint, &o.reason) {
                (Some(_), _) => conv_n += 1,
                (None, Some(r)) => {
                    // group reasons by their text without the numbers and names in it
                    let key: String = r.split('`').enumerate().map(|(i, p)| if i % 2 == 1 { "<x>" } else { p }).collect::<String>();
                    let key: String = key.chars().map(|c| if c.is_ascii_digit() { '#' } else { c }).collect();
                    *reasons.entry(format!("{} | {}", m.kind, key)).or_default() += 1;
                }
                _ => {}
            }
        }
        let mut jk: BTreeMap<&str, usize> = BTreeMap::new();
        let mut worst = (0.0f64, 0.0f64);
        for j in &conv.joints {
            *jk.entry(j.kind.name()).or_default() += 1;
            let wa = body(&j.a).unwrap().1;
            let wb = body(&j.b).unwrap().1;
            let (p, a) = joints::joint_residual(j.kind, &frame_by(&wa, &j.local_a), &frame_by(&wb, &j.local_b));
            worst = (worst.0.max(p), worst.1.max(a));
            let names: Vec<String> = j.mates.iter().map(|&i| format!("{}:{}", list.mates[i].kind, list.mates[i].name)).collect();
            println!("    joint {} {} - {} by [{}]", j.kind.name(), j.a, j.b, names.join(", "));
        }
        println!("  converted {conv_n}, joints {} {:?}, worst joint residual {:.2e} mm {:.2e}", conv.joints.len(), jk, worst.0, worst.1);
        for (r, n) in &reasons {
            println!("    skipped {n:4} {r}");
        }
        if detail {
            for (m, o) in list.mates.iter().zip(conv.outcomes.iter()) {
                let Some(r) = &o.reason else { continue };
                if m.suppressed || !joints::converts_kind(m.kind) {
                    continue;
                }
                println!("   - {} `{}` id {}: {r}", m.kind, m.name, m.id);
                for s in &m.sides {
                    let t = s.placement.map(|p| [p[3], p[7], p[11]]);
                    let near: Vec<String> = s
                        .placement
                        .map(|p| lv.iter().filter(|x| (0..3).all(|k| (x.1[4 * k + 3] - p[4 * k + 3]).abs() < 1e-3)).map(|x| format!("{}{}", x.0, if x.2 { "(sup)" } else { "" })).collect())
                        .unwrap_or_default();
                    println!(
                        "       side at {} mate {} n {} kind {} v {} top-differs {} t {:?} name {:?} geom {:?} off {} near {:?}",
                        s.at, if s.mate == mate_sides::UNSET { -1 } else { s.mate as i64 }, if s.number == mate_sides::UNSET { -1 } else { s.number as i64 }, s.kind_word, s.version, s.top_placement != s.placement, t, s.name, s.geometry, s.offset, near
                    );
                }
            }
        }
        if let Some(k) = dump {
            let raw = c.streams.iter().find(|s| s.name.contains(&format!("Config-{}-MatesList", list.config_id))).map(|s| s.name.clone()).and_then(|n| c.data(n.strip_suffix("__ZLB").unwrap_or(&n), &limits));
            if let (Some(d), Some(m)) = (raw, list.mates.get(k)) {
                let lo = m.sides.iter().map(|s| s.at).min().unwrap_or(0).saturating_sub(700);
                let hi = (m.sides.iter().map(|s| s.at).max().unwrap_or(0) + 300).min(d.len());
                for (i, ch) in d[lo..hi].chunks(32).enumerate() {
                    let hex: Vec<String> = ch.iter().map(|b| format!("{b:02x}")).collect();
                    let asc: String = ch.iter().map(|&b| if (0x20..0x7f).contains(&b) { b as char } else { '.' }).collect();
                    println!("  {:7} {} {}", lo + 32 * i, hex.join(" "), asc);
                }
            }
            if let Some(m) = list.mates.get(k) {
                println!("  dump of mate {k} `{}` ({}), id {}, sides {:?}", m.name, m.kind, m.id, m.sides.iter().map(|s| (s.at, s.mate, s.number, s.version, s.placement.is_some(), s.name.clone(), s.geometry.clone(), s.offset)).collect::<Vec<_>>());
            }
        }
    }
}
