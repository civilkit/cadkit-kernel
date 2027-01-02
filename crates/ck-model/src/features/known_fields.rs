//! Field names each feature type reads, for the `unknownField` warning: a misspelled field
//! (`depht` for `depth`) is otherwise ignored and the feature builds with the default.
//!
//! One table, [`TABLE`]; a type that is not in it is not checked. Keep it in step with what the
//! executors read (the field tables in the part-format book). The check only warns: older files
//! may carry fields this table does not know yet, and the result must not change.

use crate::Feature;
use ck_json::Json;

/// Fields that every feature may carry: identity, display and editor bookkeeping (cosmetic keys
/// of the regen cache), suppression, and the boolean tolerance read by the features that combine
/// a tool with the body. `origin` is a label an editor or script runner stamps on the features it creates (for example
/// `script#3`); it is not read, and it is not a cosmetic cache key, so a change to it simply regenerates.
/// Every field the regeneration cache ignores (`COSMETIC_KEYS` in ck-wasm) must be listed here: a cached reply replays the
/// warnings of the state it was made from, so a field that is ignored by the cache key but unknown here would warn on a cold
/// run and not on a hit.
const COMMON: &[&str] = &["id", "type", "num", "name", "suppressed", "group", "autoName", "visible", "userHidden", "color", "after", "tolerance", "autoFuzzy", "retryPerturb", "origin", "frozenFrame", "frozenAxis"];

/// Known fields per feature type, beyond [`COMMON`]. Nested keys (inside `thin`, `endRef`, the
/// edge picks, ...) are checked only where [`NESTED`] lists them.
pub const TABLE: &[(&str, &[&str])] = &[
    // `seq`, `prop` and `gear` are carried by the sketch editor and echoed back, as are the app's view data and records:
    // `dimPlacement` (where a dimension label was dragged), `refDims` (reference dimensions) and `cornerHoles`
    // (the corner-hole editor's record). The solver reads none of them. `splitOverlaps` (a Fusion import) makes the region finder split collinear overlapping lines.
    ("sketch", &["plane", "points", "entities", "constraints", "seq", "prop", "gear", "dimPlacement", "refDims", "cornerHoles", "splitOverlaps"]),
    ("connector", &["anchor", "offset", "rotate", "flip", "rotateZ"]),
    (
        "extrude",
        &["sketch", "op", "end", "depth", "flip", "draft", "draftOut", "twist", "twistCentre", "endScale", "regions", "regionAt", "thin", "endRef", "offset", "strictEnd", "body", "target", "endOffset", "start", "startRef", "startOffset"],
    ),
    (
        "loft",
        &["sketches", "op", "surface", "guides", "centreLine", "startNormal", "endNormal", "conditions", "startTangent", "endTangent", "startContinuity", "endContinuity", "connectors", "railSmoothing", "apexTangent", "developable", "twist", "body", "target"],
    ),
    ("revolve", &["sketch", "op", "axis", "angle", "end", "flip", "regions", "regionAt", "thin", "body", "target"]),
    (
        "fillet",
        &["radius", "edges", "profile", "propagate", "filletType", "radii", "radiusLaw", "points", "rho", "rhos", "shape", "side1", "center", "side2", "startOffset", "endOffset", "setback", "cornerStyle", "distance", "distance2", "overflow", "holdEdge"],
    ),
    ("cellGrid", &["face", "shape", "size", "web", "pitch", "stagger", "margin", "angle", "rows", "columns", "area", "sketch", "profiles", "depth", "keepPartial", "target", "body"]),
    ("subd", &["op", "body", "target", "cage", "creases", "corners", "level", "fit", "evRefine", "symmetry", "source", "thickness"]),
    ("torus", &["op", "body", "target", "center", "axis", "majorRadius", "minorRadius", "radius", "tubeRadius"]),
    ("surfacePatch", &["op", "body", "target", "degree", "degreeU", "degreeV", "knotsU", "knotsV", "points", "weights", "closeTo", "direction", "uRange", "vRange"]),
    ("pipe", &["op", "body", "target", "path", "radius", "wall"]),
    ("matchSurface", &["target", "reference", "continuity", "scope", "tangentMode", "weight", "tol"]),
    ("coil", &["op", "body", "target", "center", "axis", "radius", "wireRadius", "pitch", "revolutions", "height", "leftHand"]),
    ("boundingSolid", &["op", "body", "bodies", "target", "padding"]),
    ("wrap", &["sketch", "profiles", "face", "op", "depth", "method", "alongAxis", "around", "rotation", "taper", "flip", "direction", "target"]),
    ("dome", &["face", "faces", "height", "flip", "reverse", "tangent", "elliptical"]),
    ("sweepBody", &["bodies", "body", "target", "translate", "rotate", "along"]),
    ("importStep", &["blob", "step", "body", "heal"]),
    ("repairPart", &["target", "gap", "patchHoles"]),
    ("importBody", &["format", "blob", "replace", "regions", "body", "from", "reason", "steps", "state", "base", "basis", "names"]),
    ("meshToSolid", &["blob", "opts", "replace", "preview", "body", "source"]),
    ("frame", &["sketch", "segments", "lines", "profile", "rotate", "corner", "members", "joints", "hardware", "library"]),
    ("sheetRules", &["name", "thickness", "kFactor", "bendRadius", "reliefWidth", "reliefDepth", "cornerRelief", "cornerReliefShape", "hemGap", "gap", "active", "bendTable", "kind", "hingeThickness", "hingeShape", "hingeRadius", "minHinge", "layerHeight"]),
    ("baseFlange", &["sketch", "rule", "flip", "regions"]),
    ("edgeFlange", &["edges", "height", "angle", "radius", "heightFrom", "position", "flip", "then", "start", "length", "from", "to", "profile", "holes", "relief"]),
    ("hem", &["edges", "length", "gap", "flip", "start", "from", "to", "profile", "holes", "relief"]),
    ("fold", &["line", "points", "angle", "radius", "position", "fixed", "flip"]),
    ("contourFlange", &["sketch", "curves", "distance", "rule", "flip", "reverse"]),
    ("sheetConvert", &["thickness", "rule"]),
    ("sheetCut", &["sketch", "regions"]),
    ("sheetCorner", &["corners", "mode", "radius", "distance", "size"]),
    ("hingeLine", &["line", "points", "angle", "direction", "position", "fixed"]),
    ("foldCheck", &["strict"]),
    ("offsetBody", &["distance", "corners"]),
    ("unfold", &[]),
    ("refold", &[]),
    ("offsetCurve", &["curves", "curve", "sketch", "gapTolerance", "distance", "normal", "plane", "face"]),
    ("compositeCurve", &["curves", "curve", "sketch", "gapTolerance", "bridge"]),
    ("sweepSurface", &["profile", "path", "frame", "up", "caps", "gapTolerance"]),
    ("blendSurface", &["faces", "radius", "sides", "from", "to", "at"]),
    ("boundarySurface", &["boundaries", "continuity", "neighbours", "magnitude", "gapTolerance", "angleTolerance"]),
    ("chamfer", &["chamferType", "distance", "distance2", "distance3", "angle", "face", "flip", "propagate", "edges", "startOffset", "endOffset", "startDistance", "endDistance", "startDistance2", "endDistance2", "cornerStyle"]),
    (
        "hole",
        &["sketch", "standard", "size", "fit", "kind", "diameter", "end", "depth", "tip", "flip", "cboreDiameter", "cboreDepth", "cskDiameter", "cskAngle", "target", "endRef", "offset", "face", "at", "points", "around", "alongAxis"],
    ),
];

/// Keys of the entries of a list field: feature type, field, what an entry reads. A misspelled one counts as unset, so a
/// loft end asked to leave at `angel` 60 left at the default 90 and nothing said so.
const NESTED: &[(&str, &str, &[&str])] = &[("loft", "conditions", &["type", "angle", "weight", "face"])];

/// The fields of `f` that its type does not know, in document order, each with the known field it
/// is probably a misspelling of (a case difference or an edit distance of at most 2).
/// A key inside a list entry comes as `conditions[0].angel`, after the feature's own. Empty for a type that is not in [`TABLE`].
pub fn unknown_fields(f: &Feature) -> Vec<(String, Option<&'static str>)> {
    let (Some((_, known)), Json::Obj(members)) = (TABLE.iter().find(|(t, _)| *t == f.type_name), &f.raw) else { return vec![] };
    let meant = |k: &str, known: &[&'static str]| known.iter().copied().find(|c| c.eq_ignore_ascii_case(k)).or_else(|| nearest(k, known));
    let mut out: Vec<(String, Option<&'static str>)> =
        members.iter().map(|(k, _)| k.as_str()).filter(|k| !COMMON.contains(k) && !known.contains(k)).map(|k| (k.to_string(), meant(k, known))).collect();
    for (_, field, keys) in NESTED.iter().filter(|(t, _, _)| *t == f.type_name) {
        for (i, entry) in f.raw.get(field).and_then(|v| v.as_arr()).into_iter().flatten().enumerate() {
            let Json::Obj(entry) = entry else { continue };
            out.extend(entry.iter().filter(|(k, _)| !keys.contains(&k.as_str())).map(|(k, _)| (format!("{field}[{i}].{k}"), meant(k, keys))));
        }
    }
    out
}

/// The known field closest to `k` within an edit distance of 2 (and at most a third of its length,
/// so short names do not match everything); the first on a tie.
fn nearest(k: &str, known: &[&'static str]) -> Option<&'static str> {
    let k = k.to_ascii_lowercase();
    let mut best: Option<(usize, &'static str)> = None;
    for c in known {
        let d = distance(&k, &c.to_ascii_lowercase());
        if d <= 2 && d * 3 <= c.len() && best.is_none_or(|(b, _)| d < b) {
            best = Some((d, c));
        }
    }
    best.map(|(_, c)| c)
}

/// Edit distance counting a swap of two neighbouring letters as one edit (optimal string alignment).
fn distance(a: &str, b: &str) -> usize {
    let (a, b): (Vec<char>, Vec<char>) = (a.chars().collect(), b.chars().collect());
    let mut d = vec![vec![0usize; b.len() + 1]; a.len() + 1];
    for (i, row) in d.iter_mut().enumerate() {
        row[0] = i;
    }
    for j in 0..=b.len() {
        d[0][j] = j;
    }
    for i in 1..=a.len() {
        for j in 1..=b.len() {
            let cost = usize::from(a[i - 1] != b[j - 1]);
            d[i][j] = (d[i - 1][j] + 1).min(d[i][j - 1] + 1).min(d[i - 1][j - 1] + cost);
            if i > 1 && j > 1 && a[i - 1] == b[j - 2] && a[i - 2] == b[j - 1] {
                d[i][j] = d[i][j].min(d[i - 2][j - 2] + 1);
            }
        }
    }
    d[a.len()][b.len()]
}
