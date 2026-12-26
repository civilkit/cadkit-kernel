//! Message quality of the kernel's errors and warnings (rules M1 to M11 and M13 of the message-quality spec,
//! shared in `tools/msg-rules.json`), with a ratchet: `tools/ci/msg-baseline-kernel.txt` lists today's violations
//! and codes without text; the test fails on a new one, and on a baseline entry that no longer applies (remove it),
//! so the file only shrinks. `UPDATE_MSG_BASELINE=1` rewrites it (a reviewer approves a growing file).
//! `UPDATE_ERROR_CODES=1` rewrites `docs/error_codes.json` (see `tools/gen_error_codes.sh`).

use ck_json::Json;
use ck_model::messages::{self, Sev};
use ck_model::regen::FeatureError;
use std::collections::BTreeSet;
use std::path::PathBuf;

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn rules() -> Json {
    ck_json::parse(&std::fs::read_to_string(root().join("tools/msg-rules.json")).unwrap()).unwrap()
}

fn list(r: &Json, k: &str) -> Vec<String> {
    r.get(k).and_then(|a| a.as_arr()).map(|a| a.iter().filter_map(|x| x.as_str().map(str::to_lowercase)).collect()).unwrap_or_default()
}

fn is_alnum(c: char) -> bool {
    c.is_alphanumeric()
}

/// `word` occurs at a word start (and, for a short word, as a whole word).
fn has_word(low: &str, word: &str) -> bool {
    let mut from = 0;
    while let Some(i) = low[from..].find(word) {
        let at = from + i;
        let before_ok = low[..at].chars().next_back().is_none_or(|c| !is_alnum(c));
        let after = low[at + word.len()..].chars().next();
        let after_ok = word.len() > 3 || after.is_none_or(|c| !is_alnum(c));
        if before_ok && after_ok {
            return true;
        }
        from = at + word.len().max(1);
    }
    false
}

fn norm(s: &str) -> String {
    s.to_lowercase().chars().map(|c| if c.is_alphanumeric() { c } else { ' ' }).collect::<String>().split_whitespace().collect::<Vec<_>>().join(" ")
}

fn jaccard(a: &str, b: &str) -> f64 {
    let wa: BTreeSet<String> = norm(a).split(' ').filter(|w| w.len() > 2).map(String::from).collect();
    let wb: BTreeSet<String> = norm(b).split(' ').filter(|w| w.len() > 2).map(String::from).collect();
    if wa.is_empty() || wb.is_empty() {
        return 0.0;
    }
    wa.intersection(&wb).count() as f64 / wa.union(&wb).count() as f64
}

fn sentences(t: &str) -> usize {
    let b: Vec<char> = t.chars().collect();
    let mut n = 1;
    for i in 0..b.len().saturating_sub(2) {
        if matches!(b[i], '.' | '!' | '?') && b[i + 1] == ' ' && b[i + 2].is_uppercase() {
            n += 1;
        }
    }
    n
}

fn sig_digits(tok: &str) -> usize {
    let d: String = tok.chars().filter(|c| c.is_ascii_digit()).collect();
    d.trim_start_matches('0').trim_end_matches('0').len().max(if d.is_empty() { 0 } else { 1 })
}

/// Fill `{name}` placeholders with an example value.
fn example(t: &str) -> String {
    let mut s = String::new();
    let mut rest = t;
    while let Some(i) = rest.find('{') {
        s.push_str(&rest[..i]);
        let j = rest[i..].find('}').map(|j| i + j).unwrap_or(rest.len() - 1);
        s.push_str(match &rest[i + 1..j] {
            "max" | "min" => "4.2 mm",
            "field" => "depth",
            _ => "2.5",
        });
        rest = &rest[j + 1..];
    }
    s.push_str(rest);
    s
}

/// Rule ids a message (cause, action) breaks. `error`: a refusal, which needs an action.
fn violations(cause: &str, action: Option<&str>, error: bool) -> Vec<String> {
    let r = rules();
    let lim = |k: &str| r.get("limits").and_then(|l| l.get(k)).and_then(|v| v.as_f64()).unwrap() as usize;
    let c = example(cause);
    let a = action.map(example);
    let all = format!("{} {}", c, a.clone().unwrap_or_default());
    let low = all.to_lowercase();
    let mut out: BTreeSet<&str> = BTreeSet::new();
    // M1 duplicate sentence
    if let Some(a) = &a {
        if norm(&c) == norm(a) || jaccard(&c, a) >= 0.7 {
            out.insert("M1");
        }
    }
    // M2 forbidden word
    if list(&r, "forbidden_words").iter().any(|w| has_word(&low, w)) {
        out.insert("M2");
    }
    // M3 raw key or token
    if all.contains('`') || all.contains('{') || all.contains('}') {
        out.insert("M3");
    }
    for tok in all.split(|ch: char| ch.is_whitespace() || ",;()".contains(ch)) {
        let t = tok.trim_end_matches(['.', ':']);
        let b = t.as_bytes();
        // M4 internal id
        if (b.len() > 1 && b[0] == b'F' && b[1].is_ascii_digit()) || t.contains("edge#") || t.contains("face#") || t.contains('|') || t.contains(".B") && t.chars().any(|ch| ch.is_ascii_digit()) {
            out.insert("M4");
        }
        // M5 camelCase word
        let cs: Vec<char> = t.chars().collect();
        if cs.len() > 3 && cs.iter().all(|ch| ch.is_ascii_alphabetic()) && cs.windows(2).any(|w| w[0].is_lowercase() && w[1].is_uppercase()) {
            out.insert("M5");
        }
        // M13 numbers
        let numeric: String = t.chars().filter(|ch| ch.is_ascii_digit() || *ch == '.' || *ch == 'e' || *ch == '-').collect();
        if t.chars().next().is_some_and(|ch| ch.is_ascii_digit()) && numeric.len() == t.len()
            && (t.contains('e') || sig_digits(t) > lim("sig_digits")) {
                out.insert("M13");
            }
    }
    // M6 length and sentence count
    if c.len() > lim("cause") || sentences(&c) > 1 {
        out.insert("M6");
    }
    if let Some(a) = &a {
        if a.len() > lim("action") || sentences(a) > 1 {
            out.insert("M6");
        }
    }
    if all.len() > lim("visible") {
        out.insert("M6");
    }
    // M7 a refusal has an imperative action
    if error {
        match &a {
            None => {
                out.insert("M7");
            }
            Some(a) => {
                let first = a.split_whitespace().next().unwrap_or("").to_lowercase();
                if list(&r, "non_imperative_starts").contains(&first) {
                    out.insert("M7");
                }
            }
        }
    }
    // M8 generic fallback
    if list(&r, "generic_fallbacks").iter().any(|g| low.contains(g)) {
        out.insert("M8");
    }
    // M9 alarm
    if list(&r, "alarm_words").iter().any(|w| has_word(&low, w)) {
        out.insert("M9");
    }
    // M10 engine blame
    if list(&r, "engine_blame").iter().any(|w| low.contains(w)) {
        out.insert("M10");
    }
    // M11 glossary
    if list(&r, "glossary_forbidden").iter().any(|w| has_word(&low, w) || low.contains(w.as_str()) && w.starts_with('(')) || low.contains("the blend") || low.contains("a blend") {
        out.insert("M11");
    }
    if !c.chars().next().is_some_and(|ch| ch.is_uppercase()) || !c.ends_with('.') {
        out.insert("M6");
    }
    out.into_iter().map(String::from).collect()
}

/// Rows of the registry as `(code, row index, sev, cause, action)`.
fn registry_rows() -> Vec<(String, usize, Sev, &'static str, Option<&'static str>)> {
    let mut seen: std::collections::BTreeMap<&str, usize> = Default::default();
    let mut v = vec![];
    for code in all_codes() {
        for r in messages::rows(code) {
            let i = seen.entry(code).or_insert(0);
            v.push((code.to_string(), *i, r.sev, r.cause, if r.action.is_empty() { None } else { Some(r.action) }));
            *i += 1;
        }
    }
    v
}

fn all_codes() -> Vec<&'static str> {
    let mut c: Vec<&str> = messages::TABLE.iter().map(|r| r.code).collect();
    c.sort();
    c.dedup();
    c
}

/// Codes that reach the wire, found in the sources: `FeatureError::new("x")`, `BlendError::code/detail("x")`,
/// `code: "x"` and the `pub const NAME: &str = "x"` code constants.
fn source_codes() -> BTreeSet<String> {
    fn walk(dir: &std::path::Path, out: &mut Vec<PathBuf>) {
        for e in std::fs::read_dir(dir).into_iter().flatten().flatten() {
            let p = e.path();
            if p.is_dir() {
                walk(&p, out);
            } else if p.extension().is_some_and(|x| x == "rs") {
                out.push(p);
            }
        }
    }
    let mut files = vec![];
    walk(&root().join("crates/ck-model/src"), &mut files);
    walk(&root().join("crates/ck-ops/src"), &mut files);
    let not_codes = ["rimBound", "rimRefusal", "exactBound", "main", "Format", "O", "surfaceModel"];
    let mut out = BTreeSet::new();
    for f in files {
        let src = std::fs::read_to_string(&f).unwrap();
        let in_tests = src.find("#[cfg(test)]").unwrap_or(src.len());
        for line in src[..in_tests].lines() {
            let l = line.trim_start();
            if l.starts_with("//") {
                continue;
            }
            for pat in ["FeatureError::new(\"", "BlendError::code(\"", "BlendError::detail(\"", "coded(\"", "code: \""] {
                let mut rest = line;
                while let Some(i) = rest.find(pat) {
                    rest = &rest[i + pat.len()..];
                    let name: String = rest.chars().take_while(|c| c.is_ascii_alphanumeric()).collect();
                    if rest[name.len()..].starts_with('"') && name.chars().next().is_some_and(|c| c.is_ascii_lowercase()) {
                        out.insert(name);
                    }
                }
            }
            if l.starts_with("pub const ") && l.contains(": &str = \"") {
                let v = l.split(": &str = \"").nth(1).unwrap_or("");
                let name: String = v.chars().take_while(|c| c.is_ascii_alphanumeric()).collect();
                if v[name.len()..].starts_with('"') && name.chars().next().is_some_and(|c| c.is_ascii_lowercase()) {
                    out.insert(name);
                }
            }
        }
    }
    for n in not_codes {
        out.remove(n);
    }
    out
}

fn baseline_path() -> PathBuf {
    root().join("tools/ci/msg-baseline-kernel.txt")
}

fn current_findings() -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    let have: BTreeSet<&str> = all_codes().into_iter().collect();
    for c in source_codes() {
        if !have.contains(c.as_str()) {
            out.insert(format!("missing\t{c}"));
        }
    }
    for (code, i, sev, cause, action) in registry_rows() {
        for v in violations(cause, action, sev == Sev::Error) {
            out.insert(format!("{v}\t{code}#{i}"));
        }
    }
    out
}

#[test]
fn registry_file_is_current() {
    let want = messages::registry_json();
    let p = root().join("docs/error_codes.json");
    if std::env::var("UPDATE_ERROR_CODES").is_ok() {
        std::fs::write(&p, &want).unwrap();
        return;
    }
    let have = std::fs::read_to_string(&p).unwrap_or_default();
    assert!(have == want, "docs/error_codes.json is out of date: run tools/gen_error_codes.sh");
}

#[test]
fn messages_meet_the_rules_and_the_ratchet_only_shrinks() {
    let now = current_findings();
    if std::env::var("UPDATE_MSG_BASELINE").is_ok() {
        let mut s = String::from("# Kernel message-quality baseline (ratchet): rule<TAB>code#row, or missing<TAB>code. Only shrinks.\n");
        for l in &now {
            s.push_str(l);
            s.push('\n');
        }
        std::fs::write(baseline_path(), s).unwrap();
        return;
    }
    let base: BTreeSet<String> =
        std::fs::read_to_string(baseline_path()).unwrap_or_default().lines().filter(|l| !l.starts_with('#') && !l.trim().is_empty()).map(String::from).collect();
    let new: Vec<&String> = now.difference(&base).collect();
    let gone: Vec<&String> = base.difference(&now).collect();
    assert!(new.is_empty(), "new message-quality violations (fix the text, or add the code to the registry with a cause and an action):\n{}", new.iter().map(|s| s.as_str()).collect::<Vec<_>>().join("\n"));
    assert!(gone.is_empty(), "baseline entries that no longer apply: remove them from tools/ci/msg-baseline-kernel.txt:\n{}", gone.iter().map(|s| s.as_str()).collect::<Vec<_>>().join("\n"));
}

#[test]
fn the_checker_catches_what_it_should() {
    let v = |c: &str, a: Option<&str>| violations(c, a, true);
    assert!(v("The edit broke the model at F3.", Some("Undo it.")).contains(&"M9".to_string()));
    assert!(v("The edit broke the model at F3.", Some("Undo it.")).contains(&"M4".to_string()));
    assert!(v("The fillet failed.", None).contains(&"M7".to_string()));
    assert!(v("The fillet failed.", Some("The radius is too big.")).contains(&"M7".to_string()));
    assert!(v("A coedge has no pcurve.", Some("Use a smaller radius.")).contains(&"M2".to_string()));
    assert!(v("The blendOverflow happened.", Some("Use a smaller radius.")).contains(&"M5".to_string()));
    assert!(v("The fillet is 4.2000001 mm too wide.", Some("Use a smaller radius.")).contains(&"M13".to_string()));
    assert!(v("The fillet is wider than the face.", Some("Make the fillet wider than the face.")).contains(&"M1".to_string()));
    assert!(v("The fillet is wider than the face next to it.", Some("Use a radius of {max} or less.")).is_empty());
}

#[test]
fn split_body_and_targeted_volume_rows_match_their_details() {
    let cause = |fe: FeatureError| {
        let p = fe.wire_params(Sev::Error);
        p.iter().find(|(n, _)| n == "cause").and_then(|(_, v)| v.as_str().map(String::from)).unwrap()
    };
    let old_doc = FeatureError::new("ambiguousBody").with("detail", Json::Str("an earlier cut split the body wall in pieces, and under the body rules this document was written with (no bodyRules 2) the name stayed on one piece only, which is smaller than a piece without the name".into()));
    assert!(cause(old_doc).starts_with("An earlier cut split this body"));
    assert_eq!(cause(FeatureError::new("ambiguousBody")), "The name matches more than one body.");
    let targeted = FeatureError::new("booleanVolumeMismatch").with("detail", Json::Str("a targeted add or cut gave a part whose volume lies outside the window".into()));
    assert!(cause(targeted).starts_with("The result's volume was outside"));
    assert_eq!(cause(FeatureError::new("booleanVolumeMismatch")), "The combined body came out a different size than its parts allow.");
}

#[test]
fn a_wire_error_carries_cause_action_values_where_and_severity() {
    let fe = FeatureError::new("blendOverflow")
        .with("detail", Json::Str("F3.B0: spring leaves its face away from its edges".into()))
        .with("hint", Json::Str("agent text".into()))
        .with("maxSize", Json::Obj(vec![("param".into(), Json::Str("radius".into())), ("value".into(), Json::Num(4.2)), ("unit".into(), Json::Str("mm".into()))]));
    let p = fe.wire_params(Sev::Error);
    let get = |k: &str| p.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone());
    assert_eq!(get("cause").unwrap().as_str().unwrap(), "The fillet or chamfer is wider than the face next to it.");
    assert_eq!(get("action").unwrap().as_str().unwrap(), "Use a size of 4.2 mm or less.");
    assert_eq!(get("severity").unwrap().as_str().unwrap(), "error");
    assert_eq!(get("where").unwrap().as_arr().unwrap()[0].as_str().unwrap(), "F3.B0");
    assert_eq!(get("values").unwrap().get("max").unwrap().get("v").unwrap().as_f64().unwrap(), 4.2);
    // detail and hint stay as the developer / agent text
    assert!(get("detail").unwrap().as_str().unwrap().contains("F3.B0"));
    assert_eq!(get("hint").unwrap().as_str().unwrap(), "agent text");
    // no size known: the action still fits (a smaller size)
    let p = FeatureError::new("blendOverflow").wire_params(Sev::Error);
    assert!(p.iter().any(|(k, v)| k == "action" && v.as_str().unwrap().contains("smaller")));
}

#[test]
fn a_call_site_can_set_the_fields_itself_and_the_registry_does_not_override() {
    let fe = FeatureError::new("nothingToCut").cause("My cause.").action("Do this.").severity(Sev::Warning).fields(&["depth"]).at(&["F2.S.e1"]).value("depth", 3.0, "mm");
    let p = fe.wire_params(Sev::Error);
    let get = |k: &str| p.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone()).unwrap();
    assert_eq!(get("cause").as_str().unwrap(), "My cause.");
    assert_eq!(get("action").as_str().unwrap(), "Do this.");
    assert_eq!(get("severity").as_str().unwrap(), "warning");
    assert_eq!(p.iter().filter(|(k, _)| k == "cause").count(), 1);
}

#[test]
fn sub_cases_of_blend_unsupported_get_their_own_action() {
    let t = |d: &str| {
        let p = FeatureError::new("blendUnsupported").with("detail", Json::Str(d.into())).wire_params(Sev::Error);
        p.iter().find(|(k, _)| k == "action").unwrap().1.as_str().unwrap().to_string()
    };
    assert!(t("the rim is a closed smooth free-form curve; a round on a smooth closed spline rim is not supported yet").contains("before adding the feature"));
    // a concave round that ends on an earlier round says so, and what to do
    assert!(t("concave chain end is not on a planar face").contains("Make this fillet first"));
    // a chamfer is not offered where the wall of a thickened closed spline is the problem
    assert!(!t("the round runs along the rim of a closed-spline wall (a wall split in two faces at a seam)").contains("hamfer"));
    assert!(t("a two-distance chamfer on a spline rim is not supported yet").contains("equal-distance"));
}

/// A blend stopped by its time limit says that it was time, not that the edges cannot be blended.
#[test]
fn a_blend_that_ran_out_of_time_says_so() {
    let p = FeatureError::new("blendFailed").with("detail", Json::Str("the blend did not finish within 40 s; try fewer edges".into())).wire_params(Sev::Error);
    let get = |k: &str| p.iter().find(|(n, _)| n == k).unwrap().1.as_str().unwrap().to_string();
    assert!(get("cause").contains("took too long"));
    assert!(get("action").contains("fewer edges"));
    let p = FeatureError::new("blendFailed").with("detail", Json::Str("the blend did not finish within its work limit; try fewer edges".into())).wire_params(Sev::Error);
    assert!(p.iter().any(|(n, v)| n == "cause" && v.as_str().unwrap().contains("too big")));
}

/// The wire adds `cause`, `action`, `severity`, `values`, `where` and `fields` for the user, and a value a call site sets under
/// one of those names wins over the registry text. So no code may park a legacy param under such a name: a raw code like
/// `booleanFailed` in `cause` would reach the client as the user-facing cause (the budget errors keep it as `stoppedIn`).
#[test]
fn no_code_emits_a_wire_field_name_as_a_legacy_param() {
    let mut files = vec![];
    fn walk(dir: &std::path::Path, out: &mut Vec<PathBuf>) {
        for e in std::fs::read_dir(dir).into_iter().flatten().flatten() {
            let p = e.path();
            if p.is_dir() {
                walk(&p, out);
            } else if p.extension().is_some_and(|x| x == "rs") {
                out.push(p);
            }
        }
    }
    walk(&root().join("crates/ck-model/src"), &mut files);
    walk(&root().join("crates/ck-ops/src"), &mut files);
    let mut found = vec![];
    for f in files {
        let name = f.file_name().unwrap().to_string_lossy().to_string();
        let src = std::fs::read_to_string(&f).unwrap();
        let in_tests = src.find("#[cfg(test)]").unwrap_or(src.len());
        for (i, line) in src[..in_tests].lines().enumerate() {
            if line.trim_start().starts_with("//") {
                continue;
            }
            for w in messages::WIRE_FIELDS {
                for pat in [format!(".with(\"{w}\","), format!("(\"{w}\".into(), "), format!("(\"{w}\".to_string(), ")] {
                    if line.contains(&pat) {
                        found.push(format!("{name}:{}: {}", i + 1, line.trim()));
                    }
                }
            }
        }
    }
    // the allowed places: the typed builders on `FeatureError` (`cause()`, `action()`, `severity()`, `at()`, `fields()`,
    // `value()`), the wire assembly in messages.rs, and unknownField's `fields` (it names the unknown fields)
    found.retain(|l| {
        let allowed = ["Json::Str(s.to_string())", "Json::Arr(ids.iter()", "Json::Arr(f.iter()", "Json::Str(s.as_str()", "Json::Obj(vec![(name.to_string()", "Json::Arr(names.into_iter()"];
        !(l.starts_with("messages.rs") || allowed.iter().any(|a| l.contains(a)))
    });
    assert!(found.is_empty(), "a wire-field name is used as a legacy param (rename it, e.g. `stoppedIn`):\n{}", found.join("\n"));
}

#[test]
fn a_budget_error_keeps_the_registry_cause_and_the_original_code_as_stopped_in() {
    let fe = FeatureError::new("featureBudgetExceeded").with("stoppedIn", Json::Str("booleanFailed".into()));
    let p = fe.wire_params(Sev::Error);
    let cause = p.iter().find(|(k, _)| k == "cause").map(|(_, v)| v.as_str().unwrap().to_string()).unwrap();
    assert_eq!(cause, "This feature took too long to build and was stopped.");
    assert!(p.iter().any(|(k, v)| k == "stoppedIn" && v.as_str() == Some("booleanFailed")));
}
