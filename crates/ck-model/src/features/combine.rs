//! `combine` (alias `bodyBoolean`): a boolean between whole lumps of one document.
//!
//! ```json
//! {"type":"combine","id":"F9","op":"cut","target":{"face":"F2.C1"},
//!  "tools":[{"face":"F4.S.e1"},{"lump":2}],"keepTools":false,
//!  "tolerance":1e-5,"autoFuzzy":true}
//! ```
//!
//! * `op`: `union` (`add`, `join`), `cut` (`subtract`), `intersect` (`common`), `split`, `exclude` (`xor`) or
//!   `divide` (`fragments`).
//! * `target` (also `a`): which lump is operated on: a face name (the bare string or `{face}`; the lump holding
//!   that face), `{lump: n}` (index in `components` order, as `massProps {bodies:true}` lists them) or `{body: name}`
//!   (every lump with that body name: a body is the set of lumps that carry its name; a `split` needs one lump, and
//!   several lumps with the name are `ambiguousBody {name, candidates}` there). `tools` (also `b`, a single selection
//!   or an array): the lumps that act on it (`{body: name}` selects every lump with the name). A body name that no
//!   lump carries but that a disjoint union consumed (see below) selects the lumps that tool became.
//! * `body` (optional): the name of the result (every result lump; only the first result lump of a `split`); default:
//!   the target's name, if it has one. A name that another lump that stays already has is `bodyNameConflict`.
//! * `union`: target united with every tool, one after the other (the machinery is binary, so the n-ary union is
//!   sequential, in the listed order; tools that only overlap each other still end up in one lump).
//!   `cut`: target minus every tool. `intersect`: target inside every tool (a lump of a several-lump target that no
//!   tool overlaps is gone; `combineEmpty` only when nothing is left). `split`: the target cut into the part outside
//!   all tools and the part inside them, two lumps. A several-lump target is cut and intersected lump by lump.
//! * `exclude`: the symmetric difference, pairwise in the listed order: `((target xor t1) xor t2) ...`, i.e. every
//!   point that lies in an odd number of the operands (for one tool: the target outside the tool plus the tool outside
//!   the target). The result is one body of several lumps (two boxes overlapping in the middle: two lumps; a tool wholly
//!   inside the target: the target with a sealed void; a tool that overlaps nothing: target and tool unchanged, warning
//!   `combineNoOverlap {op, tools}`); every lump takes the result name. Lumps are never fused: two pieces that touch
//!   on a face (bodies that only touch, or tools whose walls coincide) stay two lumps. Tools equal to the target leave
//!   nothing: `combineEmpty`.
//! * `divide`: every cell of the arrangement of the target and the tools, each its own lump. Built tool by tool in the
//!   listed order: every cell so far (at first the target's lumps) is split into its part outside the tool and its part
//!   inside, and the part of the tool outside every cell becomes a new cell, so with n tools the cells are the non-empty
//!   regions of the Venn diagram of the n + 1 bodies (a region that falls apart is several lumps). For one tool:
//!   target outside the tool, target inside the tool, tool outside the target. Neighbouring pieces share their walls
//!   exactly (they come from the same intersection curves). `pieces` (optional, an array of `outside`, `inside`,
//!   `tool`; default all three) keeps only those kinds: `outside` = target cells in no tool, `inside` = target cells in
//!   at least one tool, `tool` = tool cells outside the target; the others are dropped. Pieces come in that order
//!   (outside, inside, tool); the first takes the result name, the k-th (k >= 2) `<name>.<k>` (no name when the result
//!   has none). A target that overlaps no tool is `cutNoEffect` (as for `split`); no piece of the kinds asked for is
//!   `combineEmpty`.
//! * `exclude` and `divide` always consume their tools; `keepTools: true` is `invalidValue`. Neither moves a tool to
//!   rescue a boolean (no perturbation retry, no sliver nudge), so that the pieces of their several booleans fit each
//!   other. Every step is checked independently of the booleans: each cell's part outside a tool plus its part inside
//!   must give the cell's volume, the tool's parts inside the cells plus its rest must give the tool's volume, and each
//!   piece must be a closed solid with a positive volume and no more check issues than the operands; otherwise
//!   `combineCheckFailed {detail, expected, got}` and the body stays as it was.
//! * `keepTools` (default false): the tool lumps stay as they were next to the result; otherwise they are consumed.
//! * `union` of tools that do not touch the target (or each other): a boolean union cannot fuse them, so the result is
//!   one body of several lumps: the tools are consumed and every lump of the result takes the result name (`body`, else
//!   the target's), so a later cut, intersect, union, `deleteBody`, `moveBody` or `scale` by that name reaches all of
//!   them. The warning `unionDisjoint {tools, kept}` lists those tools. A later selection by a consumed tool's own name
//!   (documents written while such a tool kept its name) still selects the lumps it became, as long as no lump carries
//!   that name. `disjoint: "keep"` keeps the older rule: such tools stay separate lumps under their own names. A part
//!   written before this rule (no `bodyRules` at its top, see [`crate::BODY_RULES`]) defaults to `"keep"`, and there a
//!   one-lump cut or intersect names its first result piece only, so such a document regenerates as it was written.
//! * A `cut` or `intersect` that leaves nothing of a lump of its target warns `combineLumpDropped {op, lumps}`.
//!   With `keepTools` a tool that touches nothing is not merged (merging would duplicate it): it stays as the
//!   kept tool, listed in the warning with `kept: true`.
//! * `cut` whose tools remove nothing from the target (a tool that misses it, is tangent, touches only along an edge
//!   or a point, or lies wholly inside a cavity): not an error. The result is the target unchanged (same faces, names
//!   and lump), the tools are consumed unless `keepTools` (as in any cut), and the warning `cutNoEffect {tools, kept}`
//!   names the tools. `split` that changes nothing stays the error `cutNoEffect`: it promises two lumps.
//! * Faces keep their persistent names (a face split by the operation gets the usual `~k` suffix), so references to
//!   the faces of both operands survive; the result lumps come after the untouched lumps.
//! * `tolerance` / `autoFuzzy`: the fuzzy value of the boolean, as on every other boolean-capable feature.
//! * Errors: `nothingToCut` (no body), `missingReference` (selection not found), `invalidValue {detail}` (unknown op,
//!   no tools, a tool that is the target, `pieces` on another op, `keepTools` with `exclude` / `divide`),
//!   `booleanFailed`, `booleanVolumeMismatch`, `cutNoEffect` (split or divide changed nothing; for `cut` it is the
//!   warning above), `combineEmpty {detail}` (intersect of lumps that do not overlap, exclude of equal bodies, divide
//!   with no piece of the kinds asked for), `combineCheckFailed` (exclude / divide pieces failed the check above),
//!   `bodyNameConflict` (also for a `<name>.<k>` of a divide).

use super::{boolean_span, fuzzy_boolean, volume_mismatch, Brep, CUT_NO_EFFECT, TOL};
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_json::Json;
use ck_ops::boolean::Op as BOp;
use ck_topo::body::{Body, FaceId};

pub const COMBINE_EMPTY: &str = "combineEmpty";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CombineOp {
    Union,
    Cut,
    Intersect,
    Split,
    /// Symmetric difference: what lies in an odd number of the operands.
    Exclude,
    /// Every cell of the arrangement of the operands as its own lump.
    Divide,
}

/// Which cells of a `divide` are kept: `[outside, inside, tool]` (see the module doc).
pub type Pieces = [bool; 3];

fn invalid(detail: &str) -> FeatureError {
    FeatureError::new(codes::INVALID_VALUE).with("detail", Json::Str(detail.into()))
}

fn missing() -> FeatureError {
    FeatureError::new(codes::MISSING_REFERENCE)
}

/// One lump selector: a face name or a lump index.
#[derive(Debug, Clone, PartialEq)]
pub enum Sel {
    Face(String),
    /// A face name and a point on the face (`{face, at}`): the piece under the point of a face a later feature cut in pieces.
    FaceAt(String, ck_geom::Vec3),
    Lump(usize),
    Body(String),
}

fn sels(j: Option<&Json>) -> Result<Vec<Sel>, FeatureError> {
    let one = |j: &Json| -> Result<Sel, FeatureError> {
        if let Some(s) = j.as_str() {
            return Ok(Sel::Face(s.to_string()));
        }
        if let Some(s) = j.get_str("face") {
            if let Some(p) = j.get("at").and_then(super::extrude::json_pt) {
                return Ok(Sel::FaceAt(s.to_string(), p));
            }
            return Ok(Sel::Face(s.to_string()));
        }
        if let Some(n) = j.get("lump").and_then(|n| n.as_f64()) {
            return Ok(Sel::Lump(n as usize));
        }
        if let Some(n) = j.get_str("body") {
            return Ok(Sel::Body(n.to_string()));
        }
        Err(invalid("a selection is a face name, {face}, {lump} or {body}"))
    };
    match j {
        None | Some(Json::Null) => Ok(vec![]),
        Some(Json::Arr(a)) => a.iter().map(one).collect(),
        Some(j) => Ok(vec![one(j)?]),
    }
}

pub struct Spec {
    pub op: CombineOp,
    pub target: Vec<Sel>,
    pub tools: Vec<Sel>,
    /// `divide` only: the cells kept (default all three kinds).
    pub pieces: Pieces,
    pub keep_tools: bool,
    /// Name of the result lump.
    pub body: Option<String>,
    /// Union only (default; `disjoint: "keep"` turns it off): tools that touch nothing are consumed into the one
    /// result body.
    pub join_disjoint: bool,
    /// Body names that a joining union consumed, with the origin feature of the lump each became (see
    /// [`super::bodies::lumps_named_or_absorbed`]); set by the caller, empty after [`parse`].
    pub absorbed: Vec<(String, String)>,
    /// The part was written before [`crate::BODY_RULES`]: `disjoint` defaults to `"keep"`, and a cut or an intersect of
    /// one lump names its first result piece only.
    pub legacy: bool,
    /// The feature says `disjoint` itself (`"keep"` or `"join"`).
    pub disjoint_given: bool,
}

/// [`parse_with`] under the current body rules.
pub fn parse(raw: &Json) -> Result<Spec, FeatureError> {
    parse_with(raw, false)
}

/// Parse a combine; `legacy`: the part has no `bodyRules` (see [`crate::BODY_RULES`]).
pub fn parse_with(raw: &Json, legacy: bool) -> Result<Spec, FeatureError> {
    let op = match raw.get_str("op").unwrap_or("") {
        "union" | "add" | "join" | "unite" | "fuse" => CombineOp::Union,
        "cut" | "subtract" | "minus" => CombineOp::Cut,
        "intersect" | "common" => CombineOp::Intersect,
        "split" => CombineOp::Split,
        "exclude" | "xor" => CombineOp::Exclude,
        "divide" | "fragments" => CombineOp::Divide,
        other => return Err(invalid(&format!("unknown op {other:?} (union, cut, intersect, split, exclude, divide)"))),
    };
    let pieces = match raw.get("pieces") {
        None | Some(Json::Null) => [true; 3],
        Some(_) if op != CombineOp::Divide => return Err(invalid("pieces is an option of op divide")),
        Some(Json::Arr(a)) => {
            let mut p = [false; 3];
            for v in a {
                match v.as_str() {
                    Some("outside") => p[0] = true,
                    Some("inside") => p[1] = true,
                    Some("tool") => p[2] = true,
                    _ => return Err(invalid("pieces lists outside, inside and/or tool")),
                }
            }
            if p == [false; 3] {
                return Err(invalid("pieces lists at least one of outside, inside, tool"));
            }
            p
        }
        Some(_) => return Err(invalid("pieces is an array of outside, inside, tool")),
    };
    if matches!(op, CombineOp::Exclude | CombineOp::Divide) && crate::sketch::jtruthy(raw.get("keepTools")) {
        return Err(invalid("exclude and divide always consume the tools: keepTools is not accepted with them"));
    }
    let target = sels(raw.get("target").or_else(|| raw.get("a")))?;
    let tools = sels(raw.get("tools").or_else(|| raw.get("tool")).or_else(|| raw.get("b")))?;
    if target.len() != 1 {
        return Err(invalid("target selects exactly one lump"));
    }
    if tools.is_empty() {
        return Err(invalid("tools lists at least one lump"));
    }
    Ok(Spec { op, target, tools, pieces, keep_tools: crate::sketch::jtruthy(raw.get("keepTools")), body: super::bodies::body_name(raw)?, join_disjoint: match raw.get_str("disjoint") {
            Some("keep") => false,
            Some("join") => true,
            _ => !legacy,
        },
        absorbed: vec![],
        legacy,
        disjoint_given: matches!(raw.get_str("disjoint"), Some("keep" | "join")),
    })
}

/// Result of [`combine_bodies`].
pub struct Out {
    pub body: Body,
    /// Fuzzy value that decided one of the booleans, if any.
    pub tolerance_used: Option<f64>,
    /// Bounded perturbation that rescued one of the booleans, if any.
    pub perturb_used: Option<ck_ops::boolean::perturb::Perturbation>,
    pub spans: Vec<super::Span>,
    /// `union` tools that did not touch what they were united with (see [`UNION_DISJOINT`]).
    pub disjoint: Vec<String>,
    /// `cut` tools that removed nothing from the target, listed only when none of them did (see [`CUT_NO_EFFECT`]).
    pub no_effect: Vec<String>,
    /// One sentence per `no_effect` tool: why it removed nothing (misses, merged away within the tolerance, only touches).
    pub no_effect_why: Vec<String>,
    /// A `union` that came out larger than its operands together: the material added and the gap (see `booleanGapClosed`).
    pub gap_closed: Option<(f64, Option<f64>)>,
    /// (name, origin feature) of the named tools a joining union consumed that touched nothing: their lumps now carry
    /// the result name.
    pub absorbed: Vec<(String, String)>,
    /// Lumps of the target (name, or `lump n`) that a `cut` or an `intersect` left nothing of (see [`LUMP_DROPPED`]).
    pub dropped: Vec<String>,
    /// `exclude` tools that overlap nothing (see [`NO_OVERLAP`]).
    pub no_overlap: Vec<String>,
    /// An `intersect` whose tools enclose every lump of the target: the target is unchanged (see [`super::INTERSECT_NO_EFFECT`]).
    pub intersect_unchanged: bool,
}

/// Warning of an `exclude` whose tools (all or some) overlap neither the target nor an earlier tool: such a tool is
/// in the result unchanged, as a lump of its own. `{op: "exclude", tools: [name or "lump n", ..]}`.
pub const NO_OVERLAP: &str = "combineNoOverlap";

/// Error of an `exclude` or a `divide` whose pieces fail the check that is independent of the booleans that made
/// them: the volumes of the pieces of every step must add up to the volumes of the operands (a cell = its part outside
/// the tool + its part inside; a tool = its parts inside the cells + its rest), and every piece must be a closed solid
/// no less valid than the operands. `{detail, expected, got}`.
pub const COMBINE_CHECK_FAILED: &str = "combineCheckFailed";

/// Warning of a `cut` or an `intersect` that leaves nothing of one or more lumps of its target (a lump no tool
/// overlaps in an intersect, a lump wholly inside the tools of a cut): the volume of those lumps is gone.
/// `{op: "cut" | "intersect", lumps: [name or "lump n", ..]}`.
pub const LUMP_DROPPED: &str = "combineLumpDropped";

/// Warning of a `union` whose tool does not touch the target (or the earlier tools): the result holds it as a lump of
/// its own. `{tools: [name or "lump n", ..], kept: bool}`.
pub const UNION_DISJOINT: &str = "unionDisjoint";

/// Warning of a `cut` none of whose tools removed anything from the target: the result is the target unchanged.
/// `{tools: [name or "lump n", ..], kept: bool, detail, hint}` (`kept`: `keepTools`, the tools stay next to the target;
/// `detail` says, per tool, whether it misses the target, only touches it, or reaches into it by no more than the
/// tolerance and so was merged away, and whether the tools are gone).
pub const CUT_NO_EFFECT_WARNING: &str = CUT_NO_EFFECT;

fn comp_of(b: &Body, comps: &[Vec<FaceId>], s: &Sel, absorbed: &[(String, String)]) -> Result<usize, FeatureError> {
    match s {
        Sel::Lump(n) => (*n < comps.len()).then_some(*n).ok_or_else(missing),
        Sel::Face(name) | Sel::FaceAt(name, _) => {
            let at = if let Sel::FaceAt(_, p) = s { Some(*p) } else { None };
            let ix = face_comps(b, comps, name, at)?;
            if ix.len() > 1 {
                // the pieces of a face a later feature cut in pieces lie on several lumps: a point says which
                let pieces: Vec<Json> = ix.iter().filter_map(|&i| comps[i].iter().find(|&&f| crate::refs::face_pieces(b, name, None).contains(&f)).map(|&f| Json::Str(b.face_id_str(f)))).collect();
                return Err(FeatureError::new(codes::MISSING_REFERENCE)
                    .with("ref", Json::Str(name.clone()))
                    .with("candidates", Json::Arr(pieces))
                    .with("hint", Json::Str(format!("face {name} was cut in pieces that lie on {} bodies: name one piece, or give {{face, at}} with a point on the piece", ix.len()))));
            }
            Ok(ix[0])
        }
        Sel::Body(name) => {
            let ix = comps_of(b, comps, s, absorbed)?;
            if ix.len() > 1 {
                let lumps: Vec<_> = ix.iter().map(|&i| b.face_lump(comps[i][0])).collect();
                return Err(super::bodies::ambiguous(b, name, &lumps));
            }
            Ok(ix[0])
        }
    }
}

/// The components holding the faces a face selection stands for ([`crate::refs::face_pieces`]), in order, each once.
fn face_comps(b: &Body, comps: &[Vec<FaceId>], name: &str, at: Option<ck_geom::Vec3>) -> Result<Vec<usize>, FeatureError> {
    let fs = crate::refs::face_pieces(b, name, at);
    if fs.is_empty() {
        return Err(crate::refs::missing_face([b], name));
    }
    let ix: Vec<usize> = (0..comps.len()).filter(|&i| fs.iter().any(|f| comps[i].contains(f))).collect();
    if ix.is_empty() {
        return Err(missing());
    }
    Ok(ix)
}

/// Every component a selector selects (a `{body}` name may select several lumps, a face name a later feature cut in
/// pieces every lump holding a piece).
fn comps_of(b: &Body, comps: &[Vec<FaceId>], s: &Sel, absorbed: &[(String, String)]) -> Result<Vec<usize>, FeatureError> {
    match s {
        Sel::Body(name) => {
            let lumps = super::bodies::lumps_named_or_absorbed(Some(b), absorbed, name)?;
            let ix: Vec<usize> = (0..comps.len()).filter(|&i| comps[i].first().is_some_and(|&f| lumps.contains(&b.face_lump(f)))).collect();
            if ix.is_empty() {
                return Err(missing());
            }
            Ok(ix)
        }
        Sel::Face(name) => face_comps(b, comps, name, None),
        Sel::FaceAt(name, p) => face_comps(b, comps, name, Some(*p)),
        _ => Ok(vec![comp_of(b, comps, s, absorbed)?]),
    }
}

/// The faces of each lump, in `components` order of the lump's first component. A sealed void inside a lump is a
/// connected component of its own, but it belongs to the lump around it: merging them keeps the void with its solid
/// (a `{body}` selector must not read it as a second lump, and a cut must not treat it as a tool).
fn lump_components(b: &Body) -> Vec<Vec<FaceId>> {
    let mut out: Vec<Vec<FaceId>> = vec![];
    let mut lumps: Vec<ck_topo::body::LumpId> = vec![];
    for c in ck_topo::region::components(b) {
        let l = b.face_lump(c[0]);
        match lumps.iter().position(|&x| x == l) {
            Some(i) => {
                out[i].extend(c);
                out[i].sort();
            }
            None => {
                lumps.push(l);
                out.push(c);
            }
        }
    }
    out
}

fn extract(b: &Body, faces: &[FaceId]) -> Body {
    // whole lumps of `body`, copied unchanged: each void keeps its own lump's outer shell as its host
    ck_ops::boolean::assemble::rebuild_in_order_keeping_lumps(b, faces)
}

/// Run the operation on the lumps of `body`.
/// Faces of `b` that are planar with a mean width (twice the area over the perimeter) under `SLIVER_WIDTH`.
const SLIVER_WIDTH: f64 = 1e-5;
fn sliver_faces(b: &Body) -> usize {
    use ck_geom::surface::Surface;
    // (a part under a millimetre across has slivers in proportion: its whole faces are not 1e-5 mm wide)
    let (lo, hi) = b.bbox();
    let width = SLIVER_WIDTH * (hi - lo).len().min(1.0);
    b.face_ids()
        .filter(|&f| {
            let face = b.face(f);
            let Some(&l) = face.loops.first() else { return false };
            if !matches!(face.surface, Surface::Plane { .. }) {
                return false;
            }
            let area = ck_topo::orient::loop_uv_area(b, l).abs();
            let per: f64 = b.lp(l).coedges.iter().map(|&c| b.edge_length(b.coedge(c).edge)).sum();
            area > 0.0 && per > 0.0 && 2.0 * area / per < width
        })
        .count()
}

/// The same boolean with the tool moved by a small step (1e-4 mm) along each axis, the first
/// result that has fewer sliver faces, is no more invalid than the operands and keeps the volume to within 1e-3 of the first result's.
fn unsliver(a: &Body, b: &Body, op: BOp, first: &ck_ops::boolean::BoolOut) -> Option<ck_ops::boolean::BoolOut> {
    use ck_core::linalg::Vec3;
    // (the step in proportion for operands under a millimetre across: 1e-4 mm is a tenth of a 1e-3 mm part)
    let (lo, hi) = (a.bbox(), b.bbox());
    let size = (lo.1.max(hi.1) - lo.0.min(hi.0)).len();
    let step = 1e-4 * size.min(1.0);
    let base = ck_topo::check::check(a, TOL).len() + ck_topo::check::check(b, TOL).len();
    let v0 = ck_topo::mass::mass_props(&first.body).volume;
    let n0 = sliver_faces(&first.body);
    let mut best: Option<(usize, ck_ops::boolean::BoolOut)> = None;
    for d in [Vec3::new(0.0, 0.0, step), Vec3::new(0.0, 0.0, -step), Vec3::new(step, 0.0, 0.0), Vec3::new(-step, 0.0, 0.0), Vec3::new(0.0, step, 0.0), Vec3::new(0.0, -step, 0.0)] {
        let mut t = b.clone();
        t.transform(&ck_core::xform::Xform::translation(d));
        let Ok(o) = ck_ops::boolean::boolean(a, &t, op, TOL) else { continue };
        if o.no_effect || o.mismatch.is_some() || sliver_faces(&o.body) >= n0 || ck_topo::check::check(&o.body, TOL).len() > base {
            continue;
        }
        let v = ck_topo::mass::mass_props(&o.body).volume;
        if (v - v0).abs() > 1e-3 * v0.abs().max(1.0) {
            continue;
        }
        let key = sliver_faces(&o.body) * 100000 + o.body.num_faces();
        if best.as_ref().is_none_or(|(k, _)| key < *k) {
            best = Some((key, o));
        }
    }
    best.map(|(_, o)| o)
}

pub fn combine_bodies(body: &Body, spec: &Spec, fid: &str, fuzz: f64, auto: bool, retry_perturb: bool) -> Result<Out, FeatureError> {
    let comps = lump_components(body);
    let ab = spec.absorbed.as_slice();
    // a body name selects every lump that carries it; a split promises two lumps of one, so it takes one lump only
    let t_ixs: Vec<usize> = if spec.op == CombineOp::Split { vec![comp_of(body, &comps, &spec.target[0], ab)?] } else { comps_of(body, &comps, &spec.target[0], ab)? };
    let t_ix = t_ixs[0];
    let mut tool_ix: Vec<usize> = vec![];
    for s in &spec.tools {
        for i in comps_of(body, &comps, s, ab)? {
            if t_ixs.contains(&i) {
                return Err(invalid("a tool is the target lump"));
            }
            if !tool_ix.contains(&i) {
                tool_ix.push(i);
            }
        }
    }
    // the name of the result: `body`, else the target's own; a name a surviving lump has is a conflict
    let target_name = body.lump(body.face_lump(comps[t_ix][0])).name.clone();
    let result_name = spec.body.clone().or(target_name);
    if let Some(n) = &spec.body {
        let mut gone: Vec<ck_topo::body::LumpId> = t_ixs.iter().flat_map(|&i| comps[i].iter().map(|&f| body.face_lump(f))).collect();
        if !spec.keep_tools {
            gone.extend(tool_ix.iter().flat_map(|&i| comps[i].iter().map(|&f| body.face_lump(f))));
        }
        super::bodies::check_free(Some(body), n, fid, &gone)?;
    }
    // the target as one body (a union fuses all of it) and lump by lump (a cut or an intersect acts on each lump)
    let target = if t_ixs.len() == 1 {
        extract(body, &comps[t_ix])
    } else {
        let mut fs: Vec<FaceId> = t_ixs.iter().flat_map(|&i| comps[i].iter().copied()).collect();
        fs.sort();
        extract(body, &fs)
    };
    let target_lumps: Vec<Body> = if t_ixs.len() == 1 { vec![] } else { t_ixs.iter().map(|&i| extract(body, &comps[i])).collect() };
    let tools: Vec<Body> = tool_ix.iter().map(|&i| extract(body, &comps[i])).collect();
    // with several target lumps, a tool whose box misses a lump's box is not run against it
    let boxes_meet = |a: &Body, b: &Body| -> bool {
        let ((alo, ahi), (blo, bhi)) = (super::body_box(a), super::body_box(b));
        let pad = 1e-6 * (1.0 + alo.dist(ahi).max(blo.dist(bhi)));
        alo.x <= bhi.x + pad && blo.x <= ahi.x + pad && alo.y <= bhi.y + pad && blo.y <= ahi.y + pad && alo.z <= bhi.z + pad && blo.z <= ahi.z + pad
    };
    let mut spans = vec![];
    let mut used: Option<f64> = None;
    let mut perturb_used: Option<ck_ops::boolean::perturb::Perturbation> = None;

    // `exclude` and `divide` put the pieces of several booleans side by side: a tool moved to rescue one of them
    // (perturbation, the sliver nudge) would leave its pieces overlapping or apart from the others', so neither runs
    let shift_ok = !matches!(spec.op, CombineOp::Exclude | CombineOp::Divide);
    let mut run = |a: &Body, b: &Body, op: BOp| -> Result<ck_ops::boolean::BoolOut, FeatureError> {
        let (mut r, u, p) = fuzzy_boolean(a, b, op, TOL, fuzz, auto, retry_perturb && shift_ok);
        if u.is_some() {
            used = u;
        }
        if p.is_some() {
            perturb_used = p;
        }
        // a tool wall that runs through an edge of the host to within a few welding tolerances leaves a face
        // thinner than the tolerance in the result (a dovetail tail whose slanted wall ends on the corner of its
        // blank), which the next boolean on that body cannot close: move the tool a hair off the edge instead
        if let Ok(out) = &r {
            if shift_ok && !out.no_effect && fuzz == 0.0 && sliver_faces(&out.body) > sliver_faces(a).max(sliver_faces(b)) {
                if let Some(better) = unsliver(a, b, op, out) {
                    r = Ok(better);
                }
            }
        }
        match r {
            Ok(out) => {
                spans.push(boolean_span(op, a.num_faces(), b.num_faces(), out.body.num_faces()));
                match &out.mismatch {
                    Some(m) => Err(volume_mismatch(m)),
                    None => Ok(out),
                }
            }
            Err(e) => {
                spans.push(boolean_span(op, a.num_faces(), b.num_faces(), a.num_faces()));
                Err(FeatureError::new(&e))
            }
        }
    };

    let mut pieces: Vec<Body> = vec![];
    let mut disjoint: Vec<String> = vec![];
    let mut no_effect: Vec<String> = vec![];
    let mut no_effect_why: Vec<String> = vec![];
    let mut gap_closed: Option<(f64, Option<f64>)> = None;
    let mut intersect_unchanged = false;
    // tools (indices into `tool_ix`) that were united into the result; with `keepTools` a tool that touches nothing is
    // not merged, it stays the kept tool it is (merging it would duplicate it as a second lump)
    let mut merged = vec![true; tool_ix.len()];
    // target lumps (k-th of `t_ixs`) that come out of a cut or an intersect empty
    let mut dropped: Vec<String> = vec![];
    let label = |k: usize| match &body.lump(body.face_lump(comps[t_ixs[k]][0])).name {
        Some(n) => n.clone(),
        None => format!("lump {}", t_ixs[k]),
    };
    // union tools that touched nothing they were united with
    let mut was_disjoint = vec![false; tool_ix.len()];
    let mut no_overlap: Vec<String> = vec![];
    let tool_label = |i: usize| match &body.lump(body.face_lump(comps[i][0])).name {
        Some(n) => n.clone(),
        None => format!("lump {i}"),
    };
    match spec.op {
        CombineOp::Union => {
            let mut cur = target;
            for (k, t) in tools.iter().enumerate() {
                let out = run(&cur, t, BOp::Union)?;
                if !out.no_effect && fuzz == 0.0 && !auto {
                    // a join larger than its operands together filled a gap (see `booleanGapClosed`; a fuzzy join says so itself)
                    if let Some((added, gap)) = super::join_added(&cur, t, &out.body) {
                        gap_closed = Some(gap_closed.map_or((added, gap), |(a, g): (f64, Option<f64>)| (a + added, g.or(gap))));
                    }
                }
                if !out.no_effect {
                    // no lump gained or lost: the tool shares nothing with what it was united with
                    if out.body.num_lumps() >= cur.num_lumps() + t.num_lumps() {
                        was_disjoint[k] = true;
                        disjoint.push(match &body.lump(body.face_lump(comps[tool_ix[k]][0])).name {
                            Some(n) => n.clone(),
                            None => format!("lump {}", tool_ix[k]),
                        });
                        if spec.keep_tools {
                            merged[k] = false;
                            continue;
                        }
                    }
                    cur = out.body;
                }
            }
            pieces.push(cur);
        }
        CombineOp::Cut => {
            let mut changed = false;
            let one = [target];
            let lumps: &[Body] = if target_lumps.is_empty() { &one } else { &target_lumps };
            for (k, lump) in lumps.iter().enumerate() {
                let mut cur = lump.clone();
                for t in &tools {
                    if lumps.len() > 1 && !boxes_meet(&cur, t) {
                        continue;
                    }
                    let out = run(&cur, t, BOp::Cut)?;
                    if !out.no_effect {
                        changed = true;
                        cur = out.body;
                    }
                }
                if cur.num_faces() == 0 {
                    dropped.push(label(k));
                }
                pieces.push(cur);
            }
            // no tool removed anything (misses the target, tangent, touches along an edge or a point, lies in a
            // cavity): the target stays as it was and the warning names the tools; the tools are consumed unless
            // `keepTools`, exactly as in a cut that removes something
            if !changed {
                no_effect = tool_ix
                    .iter()
                    .map(|&i| match &body.lump(body.face_lump(comps[i][0])).name {
                        Some(n) => n.clone(),
                        None => format!("lump {i}"),
                    })
                    .collect();
                // why each tool removed nothing, in words (a tool merged away by the tolerance must not look like a miss)
                no_effect_why = tools
                    .iter()
                    .zip(&no_effect)
                    .map(|(t, name)| {
                        let met = lumps.iter().any(|l| boxes_meet(l, t));
                        let graze = lumps.iter().filter_map(|l| super::graze_depth(l, t, TOL.max(fuzz))).fold(None, |a: Option<f64>, d| Some(a.map_or(d, |a| a.max(d))));
                        match (met, graze) {
                            (false, _) => format!("{name} misses the target"),
                            (true, Some(d)) => format!("{name} reaches only {d:.1e} mm into the target, within the model's tolerance, so it is merged away"),
                            (true, None) => format!("{name} only touches the target (on a face, along an edge or at a point) or lies in a cavity of it"),
                        }
                    })
                    .collect();
            }
        }
        CombineOp::Intersect => {
            let one = [target];
            let lumps: &[Body] = if target_lumps.is_empty() { &one } else { &target_lumps };
            'lump: for (k, lump) in lumps.iter().enumerate() {
                let mut cur = lump.clone();
                for t in &tools {
                    // a lump of a several-lump target that a tool misses is gone (the warning `combineLumpDropped` names
                    // it); nothing left at all is the error below
                    if lumps.len() > 1 && !boxes_meet(&cur, t) {
                        dropped.push(label(k));
                        continue 'lump;
                    }
                    let out = run(&cur, t, BOp::Intersect)?;
                    if out.body.num_faces() == 0 || (out.no_effect && out.body.num_faces() == 0) {
                        if lumps.len() > 1 {
                            dropped.push(label(k));
                            continue 'lump;
                        }
                        return Err(FeatureError::new(COMBINE_EMPTY).with("detail", Json::Str("the lumps do not overlap".into())));
                    }
                    if !out.no_effect {
                        cur = out.body;
                    }
                }
                pieces.push(cur);
            }
            if pieces.is_empty() {
                return Err(FeatureError::new(COMBINE_EMPTY).with("detail", Json::Str("the lumps do not overlap".into())));
            }
            // every lump came out with its own volume: the tools enclose the target, which is returned unchanged (right,
            // but not a success that changed anything: the warning `intersectNoEffect` says so)
            if dropped.is_empty() && pieces.len() == lumps.len() {
                let v = |b: &Body| ck_topo::mass::mass_props(b).volume;
                intersect_unchanged = pieces.iter().zip(lumps).all(|(p, l)| (v(p) - v(l)).abs() <= 1e-9 * v(l).abs());
            }
        }
        CombineOp::Split => {
            let mut cutter = tools[0].clone();
            for t in &tools[1..] {
                let out = run(&cutter, t, BOp::Union)?;
                if !out.no_effect {
                    cutter = out.body;
                }
            }
            let outside = run(&target, &cutter, BOp::Cut)?;
            let inside = run(&target, &cutter, BOp::Intersect)?;
            if outside.no_effect || inside.no_effect || outside.body.num_faces() == 0 || inside.body.num_faces() == 0 {
                return Err(FeatureError::new(CUT_NO_EFFECT));
            }
            pieces.push(outside.body);
            pieces.push(inside.body);
        }
        CombineOp::Exclude | CombineOp::Divide => {
            let start: Vec<Body> = if target_lumps.is_empty() { vec![target] } else { target_lumps };
            let cells = arrangement(start, &tools, &mut run, &boxes_meet)?;
            let overlapped = cells.overlapped;
            let kept: Vec<Body> = if spec.op == CombineOp::Exclude {
                for (k, &i) in tool_ix.iter().enumerate() {
                    if !overlapped[k] {
                        no_overlap.push(tool_label(i));
                    }
                }
                cells.cells.into_iter().filter(|c| c.count % 2 == 1).map(|c| c.body).collect()
            } else {
                if !cells.cells.iter().any(|c| c.in_target && c.in_tool) {
                    return Err(FeatureError::new(CUT_NO_EFFECT).with("detail", Json::Str("the target overlaps no tool: there is nothing to divide".into())));
                }
                let kind = |c: &Cell| if !c.in_target { 2 } else if c.in_tool { 1 } else { 0 };
                let mut cs = cells.cells;
                cs.sort_by_key(kind);
                cs.into_iter().filter(|c| spec.pieces[kind(c)]).map(|c| c.body).collect()
            };
            if kept.is_empty() {
                let detail = if spec.op == CombineOp::Exclude { "every point lies in an even number of the bodies (the tools fill the target exactly)" } else { "no cell of the kinds asked for in pieces" };
                return Err(FeatureError::new(COMBINE_EMPTY).with("detail", Json::Str(detail.into())));
            }
            pieces.extend(kept);
        }
    }

    // untouched lumps first, then the result pieces, then (keepTools) the tools as they were
    let mut consumed = vec![false; body.faces.len()];
    for i in t_ixs.iter().copied().chain(tool_ix.iter().copied()) {
        for &f in &comps[i] {
            consumed[f.idx()] = true;
        }
    }
    let rest: Vec<FaceId> = body.face_ids().filter(|&f| !consumed[f.idx()]).collect();
    let mut out = if rest.is_empty() { Body::new() } else { extract(body, &rest) };
    // The lumps the operation did not touch keep their names as they are: `restore` (bodies.rs) gives a name back by
    // the lump's origin feature, which two lumps share when a result piece was cut from a lump that is also kept
    // (an intersect with `keepTools` made from the tool's own faces), and one of them would lose its name.
    if !rest.is_empty() {
        let by_face: std::collections::HashMap<String, String> = body
            .face_ids()
            .filter(|&f| !consumed[f.idx()])
            .filter_map(|f| Some((body.face_id_str(f), body.lump(body.face_lump(f)).name.clone()?)))
            .collect();
        let ls: Vec<ck_topo::body::LumpId> = out.lump_ids().collect();
        for l in ls {
            let name = ck_topo::mass::lump_faces(&out, l).into_iter().find_map(|f| by_face.get(&out.face_id_str(f)).cloned());
            out.lumps[l.idx()].name = name;
        }
    }
    let mut first_result: Option<ck_topo::body::LumpId> = None;
    let mut result_lumps: Vec<ck_topo::body::LumpId> = vec![];
    for p in &pieces {
        if p.num_faces() > 0 {
            let ids = out.append(p);
            first_result = first_result.or(ids.first().copied());
            result_lumps.extend(ids);
        }
    }
    if spec.keep_tools {
        for (t, &i) in tools.iter().zip(&tool_ix) {
            let name = body.lump(body.face_lump(comps[i][0])).name.clone();
            if let Some(&l) = out.append(t).first() {
                out.lumps[l.idx()].name = name;
            }
        }
    }
    renumber(&mut out);
    if let (Some(l), Some(n)) = (first_result, &result_name) {
        out.lumps[l.idx()].name = Some(n.clone());
    }
    // A body is the set of lumps with its name: every lump of the result takes it (the pieces a cut falls into, the
    // lumps of a several-lump target, and in a union a lump that touched nothing, i.e. a disjoint tool; the consumed
    // tools' own names are gone with them). A `split` names its first piece only; `disjoint: "keep"` leaves a disjoint
    // tool's lump under the tool's own name (the older rule).
    let mut absorbed: Vec<(String, String)> = vec![];
    // A part written before these rules (`spec.legacy`) named the first piece of a one-lump cut or intersect only, and a
    // union kept a disjoint tool under its own name; a several-lump target was refused then, so it follows the current
    // rules.
    let name_all = match spec.op {
        CombineOp::Split | CombineOp::Divide => false,
        CombineOp::Exclude => true,
        CombineOp::Union => spec.join_disjoint || (spec.legacy && !spec.disjoint_given && t_ixs.len() > 1),
        CombineOp::Cut | CombineOp::Intersect => !spec.legacy || t_ixs.len() > 1,
    };
    if name_all {
        for &l in &result_lumps {
            out.lumps[l.idx()].name = result_name.clone();
        }
        if spec.op == CombineOp::Union {
            for (k, &i) in tool_ix.iter().enumerate() {
                let l = body.face_lump(comps[i][0]);
                let Some(n) = body.lump(l).name.clone() else { continue };
                if merged[k] && was_disjoint[k] && result_name.as_ref() != Some(&n) {
                    if let Some(o) = super::bodies::origin(body, l) {
                        absorbed.push((n, o.to_string()));
                    }
                }
            }
        }
    }
    // `divide`: every piece is a body of its own: the first takes the result name, the k-th (k >= 2) `<name>.<k>`
    if let (CombineOp::Divide, Some(n)) = (spec.op, &result_name) {
        for (k, &l) in result_lumps.iter().enumerate().skip(1) {
            let name = format!("{n}.{}", k + 1);
            super::bodies::check_free(Some(&out), &name, fid, &result_lumps)?;
            out.lumps[l.idx()].name = Some(name);
        }
    }
    Ok(Out { body: out, tolerance_used: used, perturb_used, spans, disjoint, no_effect, no_effect_why, gap_closed, absorbed, dropped, no_overlap, intersect_unchanged })
}

/// One cell of the arrangement of a target and its tools ([`arrangement`]).
struct Cell {
    body: Body,
    /// How many of the operands (the target and the tools) hold the cell.
    count: usize,
    in_target: bool,
    in_tool: bool,
}

struct Arrangement {
    cells: Vec<Cell>,
    /// Per tool: it overlaps at least one cell that was there before it (the target or an earlier tool).
    overlapped: Vec<bool>,
}

/// The cells of the arrangement of `start` (the lumps of the target) and `tools`, built tool by tool in the listed
/// order: every cell is split into its part outside the tool and its part inside, and the part of the tool outside
/// every cell becomes a new cell. Each step is checked independently of the booleans that made it (by the volumes of
/// the operands it started from) and every cell must be a closed solid with a positive volume and no more check
/// issues than the operands have: anything else is [`COMBINE_CHECK_FAILED`].
fn arrangement(
    start: Vec<Body>,
    tools: &[Body],
    run: &mut dyn FnMut(&Body, &Body, BOp) -> Result<ck_ops::boolean::BoolOut, FeatureError>,
    boxes_meet: &dyn Fn(&Body, &Body) -> bool,
) -> Result<Arrangement, FeatureError> {
    let vol = |b: &Body| if b.num_faces() == 0 { 0.0 } else { ck_topo::mass::mass_props(b).volume };
    let issues = |b: &Body| ck_topo::check::check(b, TOL).len();
    let base: usize = start.iter().chain(tools).map(issues).sum();
    let scale: f64 = start.iter().chain(tools).map(|b| vol(b).abs()).sum();
    // the face integrals of a piece and of its operands agree to about 1e-9 of the volume on analytic faces and 1e-6
    // on free-form ones; a dropped or doubled region is far larger
    let eps = 1e-6 * scale + 1e-12;
    let fail = |detail: String, expected: f64, got: f64| FeatureError::new(COMBINE_CHECK_FAILED).with("detail", Json::Str(detail)).with("expected", Json::Num(expected)).with("got", Json::Num(got));
    let mut cells: Vec<Cell> = start.into_iter().map(|body| Cell { body, count: 1, in_target: true, in_tool: false }).collect();
    let mut overlapped = vec![false; tools.len()];
    for (k, t) in tools.iter().enumerate() {
        let vt = vol(t);
        let mut rem = t.clone();
        let mut inside = 0.0;
        let mut next: Vec<Cell> = vec![];
        for c in cells {
            if !boxes_meet(&c.body, t) {
                next.push(c);
                continue;
            }
            let vc = vol(&c.body);
            let i = run(&c.body, t, BOp::Intersect)?.body;
            let o = run(&c.body, t, BOp::Cut)?.body;
            let (vi, vo) = (vol(&i), vol(&o));
            if (vc - vo - vi).abs() > eps {
                return Err(fail(format!("tool {}: a piece's part outside the tool and its part inside do not add up to the piece", k + 1), vc, vo + vi));
            }
            if i.num_faces() == 0 || vi.abs() <= eps {
                // the tool does not overlap this cell (it misses, or touches it on a face, an edge or a point)
                next.push(c);
                continue;
            }
            overlapped[k] = true;
            inside += vi;
            rem = run(&rem, &c.body, BOp::Cut)?.body;
            if o.num_faces() > 0 {
                next.push(Cell { body: o, count: c.count, in_target: c.in_target, in_tool: c.in_tool });
            }
            next.push(Cell { body: i, count: c.count + 1, in_target: c.in_target, in_tool: true });
        }
        let vr = vol(&rem);
        if (vt - inside - vr).abs() > eps {
            return Err(fail(format!("tool {}: its parts inside the pieces and its rest do not add up to the tool", k + 1), vt, inside + vr));
        }
        if rem.num_faces() > 0 {
            next.push(Cell { body: rem, count: 1, in_target: false, in_tool: true });
        }
        cells = next;
    }
    for (n, c) in cells.iter().enumerate() {
        let v = vol(&c.body);
        if v <= eps {
            return Err(fail(format!("piece {} has no volume", n + 1), 0.0, v));
        }
        if issues(&c.body) > base {
            return Err(FeatureError::new(COMBINE_CHECK_FAILED).with("detail", Json::Str(format!("piece {} is not a valid closed solid", n + 1))));
        }
    }
    Ok(Arrangement { cells, overlapped })
}

fn renumber(b: &mut Body) {
    super::renumber_duplicates(b);
}

pub fn exec_combine(br: &mut Brep, _state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let Some(body) = br.body.as_ref() else { return Err(crate::messages::no_body()) };
    let mut spec = parse_with(&f.raw, br.legacy_bodies)?;
    spec.absorbed = br.absorbed.clone();
    let out = combine_bodies(body, &spec, &f.id, br.fuzz, br.auto_fuzz, br.retry_perturb)?;
    br.spans.extend(out.spans);
    br.absorbed.extend(out.absorbed);
    if !out.disjoint.is_empty() {
        let w = FeatureError::new(UNION_DISJOINT)
            .with("tools", Json::Arr(out.disjoint.iter().map(|n| Json::Str(n.clone())).collect()))
            .with("kept", Json::Bool(spec.keep_tools));
        _state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
    }
    if !out.dropped.is_empty() {
        let w = FeatureError::new(LUMP_DROPPED)
            .with("op", Json::Str(if spec.op == CombineOp::Cut { "cut" } else { "intersect" }.into()))
            .with("lumps", Json::Arr(out.dropped.iter().map(|n| Json::Str(n.clone())).collect()));
        _state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
    }
    if !out.no_overlap.is_empty() {
        let w = FeatureError::new(NO_OVERLAP).with("op", Json::Str("exclude".into())).with("tools", Json::Arr(out.no_overlap.iter().map(|n| Json::Str(n.clone())).collect()));
        _state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
    }
    if !out.no_effect.is_empty() {
        let fate = if spec.keep_tools { "the tools stay as they were" } else { "the tools are used up by the cut and are no longer in the part" };
        let hint = if spec.keep_tools { "move the tools into the target to cut it" } else { "move the tools into the target to cut it, or set keepTools to keep them" };
        let w = FeatureError::new(CUT_NO_EFFECT_WARNING)
            .with("tools", Json::Arr(out.no_effect.iter().map(|n| Json::Str(n.clone())).collect()))
            .with("kept", Json::Bool(spec.keep_tools))
            .with("detail", Json::Str(format!("the cut removes nothing: {}; {fate}", out.no_effect_why.join("; "))))
            .with("hint", Json::Str(hint.into()));
        _state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
    }
    if out.intersect_unchanged {
        let w = FeatureError::new(super::INTERSECT_NO_EFFECT)
            .with("detail", Json::Str("the tools enclose the target, so the intersect keeps all of it and the target did not change".into()))
            .with("hint", Json::Str("move or resize the tools so that they cut into the target, or drop the intersect".into()));
        _state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
    }
    if out.tolerance_used.is_some() {
        br.fuzz_used = out.tolerance_used;
    }
    if out.gap_closed.is_some() {
        br.gap_closed = out.gap_closed;
    }
    if out.perturb_used.is_some() {
        br.perturb_used = out.perturb_used;
    }
    br.body = (out.body.num_faces() > 0).then_some(out.body);
    Ok(())
}

/// The `bodyBoolean` request: the same operation on a copy of the current body, nothing committed. Reply:
/// `{ok, op, lumps, faces, volume, toleranceUsed?, perturbed?}` or `{ok:false, error:{code, ...}}`.
pub fn preview(body: &Body, msg: &Json) -> Json {
    use ck_json::Obj;
    let fuzz = msg.get("tolerance").and_then(|t| t.as_f64()).filter(|t| t.is_finite() && *t > 0.0).unwrap_or(0.0);
    let auto = crate::sketch::jtruthy(msg.get("autoFuzzy"));
    let retry_perturb = crate::sketch::jtruthy(msg.get("retryPerturb"));
    let r = parse(msg).and_then(|s| combine_bodies(body, &s, "bodyBoolean", fuzz, auto, retry_perturb));
    match r {
        Ok(o) => {
            let mp = ck_topo::mass::mass_props(&o.body);
            let faces: Vec<Json> = o.body.face_ids().map(|f| Json::Str(o.body.face_id_str(f))).collect();
            let mut ob = Obj::new()
                .put("ok", true)
                .put("lumps", ck_topo::region::components(&o.body).len() as f64)
                .put("volume", mp.volume)
                .put("area", mp.area)
                .put("faces", Json::Arr(faces));
            if let Some(t) = o.tolerance_used {
                ob = ob.put("toleranceUsed", t);
            }
            if let Some(p) = o.perturb_used {
                ob = ob.put(
                    "perturbed",
                    Obj::new()
                        .put("dx", p.translation.x)
                        .put("dy", p.translation.y)
                        .put("dz", p.translation.z)
                        .put("distance", p.distance_mm)
                        .put("rotation", p.rotation_rad)
                        .put("attempt", p.attempt as f64)
                        .build(),
                );
            }
            ob.build()
        }
        Err(e) => Obj::new().put("ok", false).put("error", Json::Obj(vec![("code".into(), Json::Str(e.code.clone())), ("params".into(), Json::Obj(e.wire_params(crate::messages::Sev::Error)))])).build(),
    }
}
