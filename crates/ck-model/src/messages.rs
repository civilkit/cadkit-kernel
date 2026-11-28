//! The user-facing text of every kernel error and warning: one registry, one place the wire fields are made.
//!
//! Wire fields added to `params` (all additive; `detail` and `hint` stay developer / agent text):
//! `cause` (one plain sentence), `action` (what to do, fitted to the case), `values` (`{name: {v, unit}}`
//! numbers for the UI), `severity` (`error` / `warning` / `info`), `where` (entity ids for the highlight, never
//! printed), `fields` (editor fields to focus).
//!
//! A call site may set any of them with the [`FeatureError`] builder (`.cause()`, `.action()`, `.severity()`,
//! `.at()`, `.fields()`, `.value()`); what it does not set comes from [`TABLE`] by code. A code has one or more
//! rows: the first row whose `when` (a substring of `detail`, case-insensitive) and `needs` (a placeholder the
//! params can fill) both hold wins, so a sub-case gets its own cause and an action that fits it. An empty `action`
//! means no honest action exists (allowed for warnings and info; the quality test lists errors without one).
//!
//! `tools/gen_error_codes.sh` writes `error_codes.json` from this table; `tests/error_messages.rs` checks it.

use crate::regen::FeatureError;
use ck_json::Json;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sev {
    Error,
    Warning,
    Info,
}

impl Sev {
    pub fn as_str(self) -> &'static str {
        match self {
            Sev::Error => "error",
            Sev::Warning => "warning",
            Sev::Info => "info",
        }
    }
}

/// One row of the registry.
pub struct Msg {
    pub code: &'static str,
    pub sev: Sev,
    /// Substring of `detail` (lower case) the row needs; empty: any.
    pub when: &'static str,
    /// A placeholder (`max`, `min` or a numeric param name) that must be fillable; empty: none.
    pub needs: &'static str,
    pub cause: &'static str,
    pub action: &'static str,
    /// Editor fields to focus, comma separated.
    pub fields: &'static str,
}

const fn m(code: &'static str, sev: Sev, cause: &'static str, action: &'static str) -> Msg {
    Msg { code, sev, when: "", needs: "", cause, action, fields: "" }
}
const fn mf(code: &'static str, sev: Sev, cause: &'static str, action: &'static str, fields: &'static str) -> Msg {
    Msg { code, sev, when: "", needs: "", cause, action, fields }
}
const fn mw(code: &'static str, sev: Sev, when: &'static str, cause: &'static str, action: &'static str) -> Msg {
    Msg { code, sev, when, needs: "", cause, action, fields: "" }
}
const fn mwf(code: &'static str, sev: Sev, when: &'static str, cause: &'static str, action: &'static str, fields: &'static str) -> Msg {
    Msg { code, sev, when, needs: "", cause, action, fields }
}
const fn mn(code: &'static str, sev: Sev, needs: &'static str, cause: &'static str, action: &'static str) -> Msg {
    Msg { code, sev, when: "", needs, cause, action, fields: "" }
}
const fn mnf(code: &'static str, sev: Sev, needs: &'static str, cause: &'static str, action: &'static str, fields: &'static str) -> Msg {
    Msg { code, sev, when: "", needs, cause, action, fields }
}

use Sev::{Error as E, Info as I, Warning as W};

include!("messages_table.rs");

/// The wire params of a STEP import error or warning (`params` of `["import", {code, params}]`): `message` and
/// `entity` as before, plus cause, action and severity from [`IMPORT_TABLE`].
pub fn import_params(code: &str, message: &str, entity: Option<u32>, default_sev: Sev) -> Vec<(String, Json)> {
    let mut out = vec![("message".to_string(), Json::Str(message.to_string()))];
    if let Some(id) = entity {
        out.push(("entity".into(), Json::Num(id as f64)));
    }
    let row = IMPORT_TABLE.iter().find(|r| r.code == code);
    if let Some(r) = row {
        out.push(("cause".into(), Json::Str(r.cause.to_string())));
        if !r.action.is_empty() {
            out.push(("action".into(), Json::Str(r.action.to_string())));
        }
    }
    out.push(("severity".into(), Json::Str(row.map(|r| r.sev).unwrap_or(default_sev).as_str().to_string())));
    out
}

/// The rows of one code.
pub fn rows(code: &str) -> impl Iterator<Item = &'static Msg> + '_ {
    TABLE.iter().filter(move |r| r.code == code)
}

/// Three significant digits, no exponent, no trailing zeros.
pub fn fmt_num(x: f64) -> String {
    if !x.is_finite() {
        return "?".into();
    }
    if x == 0.0 {
        return "0".into();
    }
    let mag = x.abs().log10().floor() as i32;
    let dec = (2 - mag).clamp(0, 6) as usize;
    let s = format!("{:.*}", dec, x);
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s
    }
}

fn param<'a>(fe: &'a FeatureError, k: &str) -> Option<&'a Json> {
    fe.params.iter().find(|(n, _)| n == k).map(|(_, v)| v)
}

/// Value of a placeholder: `max` / `min` from `maxSize` / `minSize` (with unit), else a numeric or string param.
fn fill_value(fe: &FeatureError, name: &str) -> Option<(String, f64, String)> {
    let sized = |k: &str| {
        let o = param(fe, k)?;
        let v = o.get("value")?.as_f64()?;
        let u = o.get("unit").and_then(|u| u.as_str()).unwrap_or("").to_string();
        Some((if u.is_empty() { fmt_num(v) } else { format!("{} {}", fmt_num(v), u) }, v, u))
    };
    match name {
        "field" => {
            let f = param(fe, "field")?.as_str()?;
            Some((field_label(f), f64::NAN, String::new()))
        }
        "max" => sized("maxSize"),
        "min" => sized("minSize"),
        n => match param(fe, n)? {
            Json::Num(v) => Some((fmt_num(*v), *v, String::new())),
            Json::Str(s) if !s.is_empty() && s.len() < 40 && !s.contains(['{', '}']) => Some((s.clone(), f64::NAN, String::new())),
            _ => None,
        },
    }
}

/// A field name as the label the user sees: a few known ones, else the camelCase name in lower-case words.
pub fn field_label(f: &str) -> String {
    match f {
        "thin.thickness" => return "wall thickness".into(),
        "cboreDepth" => return "counterbore depth".into(),
        "cskDiameter" => return "countersink diameter".into(),
        "cboreDiameter" => return "counterbore diameter".into(),
        _ => {}
    }
    let mut out = String::new();
    for c in f.chars() {
        if c == '.' || c == '_' {
            out.push(' ');
        } else if c.is_ascii_uppercase() {
            out.push(' ');
            out.push(c.to_ascii_lowercase());
        } else {
            out.push(c);
        }
    }
    out
}

fn placeholders(t: &str) -> Vec<&str> {
    let mut out = vec![];
    let mut rest = t;
    while let Some(i) = rest.find('{') {
        let Some(j) = rest[i..].find('}') else { break };
        out.push(&rest[i + 1..i + j]);
        rest = &rest[i + j + 1..];
    }
    out
}

fn fill(t: &str, fe: &FeatureError) -> Option<String> {
    let mut s = t.to_string();
    for p in placeholders(t) {
        let (txt, _, _) = fill_value(fe, p)?;
        s = s.replace(&format!("{{{p}}}"), &txt);
    }
    Some(s)
}

fn row_applies(r: &Msg, fe: &FeatureError) -> bool {
    if !r.when.is_empty() {
        let d = param(fe, "detail").and_then(|d| d.as_str()).unwrap_or("").to_lowercase();
        if !d.contains(r.when) {
            return false;
        }
    }
    if !r.needs.is_empty() && fill_value(fe, r.needs).is_none() {
        return false;
    }
    placeholders(r.cause).into_iter().chain(placeholders(r.action)).all(|p| fill_value(fe, p).is_some())
}

/// Entity ids for the highlight: id-shaped params and ids named in `detail`.
fn where_ids(fe: &FeatureError) -> Vec<String> {
    let mut out: Vec<String> = vec![];
    let mut add = |s: &str| {
        if !s.is_empty() && !out.iter().any(|o| o == s) {
            out.push(s.to_string());
        }
    };
    for k in ["entity", "face", "edge", "hostFace", "toolFace", "body"] {
        if let Some(Json::Str(s)) = param(fe, k) {
            add(s);
        }
    }
    for k in ["faces", "edges"] {
        if let Some(Json::Arr(a)) = param(fe, k) {
            for j in a {
                if let Json::Str(s) = j {
                    add(s);
                }
            }
        }
    }
    if let Some(d) = param(fe, "detail").and_then(|d| d.as_str()) {
        for tok in d.split(|c: char| c.is_whitespace() || c == ',' || c == ';' || c == '(' || c == ')') {
            let t = tok.trim_end_matches([':', '.']);
            let b = t.as_bytes();
            if b.len() > 2 && b[0] == b'F' && b[1].is_ascii_digit() && t.contains('.') && t.chars().all(|c| c.is_ascii_alphanumeric() || ".~|".contains(c)) {
                add(t);
            }
        }
    }
    out
}

/// The params keys the wire adds for the user (they are not part of the oracle trace label).
pub const WIRE_FIELDS: &[&str] = &["cause", "action", "severity", "values", "where", "fields"];

/// The wire params of `fe`: its own, then the message fields it did not set itself.
/// `default_sev` is where it is reported: `Error` for the errors list, `Warning` for the warnings list.
pub fn wire_params(fe: &FeatureError, default_sev: Sev) -> Vec<(String, Json)> {
    let mut out = fe.params.clone();
    let has = |out: &Vec<(String, Json)>, k: &str| out.iter().any(|(n, _)| n == k);
    let row = rows(&fe.code).find(|r| row_applies(r, fe));
    // where it is reported decides: an entry of the errors list is an error; one of the warnings list is a warning, or
    // info when its row says so (a refusal that was downgraded to a warning stays a warning)
    let sev = match param(fe, "severity").and_then(|s| s.as_str()) {
        Some(s) => s.to_string(),
        None => match default_sev {
            Sev::Error => Sev::Error,
            _ => match rows(&fe.code).next().map(|r| r.sev) {
                Some(Sev::Info) => Sev::Info,
                _ => Sev::Warning,
            },
        }
        .as_str()
        .to_string(),
    };
    if let Some(r) = row {
        let mut used: Vec<&str> = vec![];
        if !has(&out, "cause") {
            if let Some(c) = fill(r.cause, fe) {
                used.extend(placeholders(r.cause));
                out.push(("cause".into(), Json::Str(c)));
            }
        }
        if !has(&out, "action") && !r.action.is_empty() {
            if let Some(a) = fill(r.action, fe) {
                used.extend(placeholders(r.action));
                out.push(("action".into(), Json::Str(a)));
            }
        }
        if !has(&out, "values") {
            let mut vals: Vec<(String, Json)> = vec![];
            for p in used {
                if let Some((_, v, u)) = fill_value(fe, p) {
                    if v.is_finite() && !vals.iter().any(|(n, _)| n == p) {
                        let mut o = vec![("v".to_string(), Json::Num(v))];
                        if !u.is_empty() {
                            o.push(("unit".into(), Json::Str(u)));
                        }
                        vals.push((p.to_string(), Json::Obj(o)));
                    }
                }
            }
            if !vals.is_empty() {
                out.push(("values".into(), Json::Obj(vals)));
            }
        }
        if !has(&out, "fields") {
            if !r.fields.is_empty() {
                out.push(("fields".into(), Json::Arr(r.fields.split(',').map(|s| Json::Str(s.to_string())).collect())));
            } else if let Some(Json::Str(f)) = param(fe, "field") {
                out.push(("fields".into(), Json::Arr(vec![Json::Str(f.clone())])));
            }
        }
    }
    if !has(&out, "severity") {
        out.push(("severity".into(), Json::Str(sev)));
    }
    if !has(&out, "where") {
        let w = where_ids(fe);
        if !w.is_empty() {
            out.push(("where".into(), Json::Arr(w.into_iter().map(Json::Str).collect())));
        }
    }
    out
}

/// The registry as JSON (`error_codes.json`): per code its rows with templates.
pub fn registry_json() -> String {
    let mut codes: Vec<&str> = TABLE.iter().map(|r| r.code).collect();
    codes.sort();
    codes.dedup();
    let mut s = String::from("{\n  \"note\": \"Generated by tools/gen_error_codes.sh from crates/ck-model/src/messages_table.rs. Do not edit.\",\n  \"codes\": {\n");
    for (i, c) in codes.iter().enumerate() {
        let rs: Vec<&Msg> = rows(c).collect();
        s.push_str(&format!("    {}: {{\"severity\": {}, \"rows\": [\n", ck_json::to_string(&Json::Str(c.to_string())), ck_json::to_string(&Json::Str(rs[0].sev.as_str().into()))));
        for (j, r) in rs.iter().enumerate() {
            let mut o = vec![];
            if !r.when.is_empty() {
                o.push(("when".to_string(), Json::Str(r.when.into())));
            }
            if !r.needs.is_empty() {
                o.push(("needs".into(), Json::Str(r.needs.into())));
            }
            o.push(("cause".into(), Json::Str(r.cause.into())));
            o.push(("action".into(), if r.action.is_empty() { Json::Null } else { Json::Str(r.action.into()) }));
            if !r.fields.is_empty() {
                o.push(("fields".into(), Json::Arr(r.fields.split(',').map(|x| Json::Str(x.into())).collect())));
            }
            s.push_str(&format!("      {}{}\n", ck_json::to_string(&Json::Obj(o)), if j + 1 < rs.len() { "," } else { "" }));
        }
        s.push_str(&format!("    ]}}{}\n", if i + 1 < codes.len() { "," } else { "" }));
    }
    s.push_str("  },\n  \"importCodes\": [\n");
    for (i, r) in IMPORT_TABLE.iter().enumerate() {
        let o = Json::Obj(vec![
            ("code".into(), Json::Str(r.code.into())),
            ("severity".into(), Json::Str(r.sev.as_str().into())),
            ("cause".into(), Json::Str(r.cause.into())),
            ("action".into(), if r.action.is_empty() { Json::Null } else { Json::Str(r.action.into()) }),
        ]);
        s.push_str(&format!("    {}{}\n", ck_json::to_string(&o), if i + 1 < IMPORT_TABLE.len() { "," } else { "" }));
    }
    s.push_str("  ]\n}\n");
    s
}

/// `nothingToCut` for a feature that needs a body to work on and finds none (the code is also used for a cut that
/// misses the body, which has its own row): the cause and action say what is actually missing.
pub fn no_body() -> FeatureError {
    FeatureError::new("nothingToCut").cause("There is no body for this feature to work on.").action("Create a solid first, or move this feature below one.")
}

/// Same for a sheet metal feature without a sheet metal body.
pub fn no_sheet() -> FeatureError {
    FeatureError::new("nothingToCut").cause("There is no sheet metal body for this feature to work on.").action("Start from a base flange.")
}
