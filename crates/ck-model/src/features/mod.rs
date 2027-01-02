//! Feature definitions - the regen program of a part.
//!
//! A feature's payload is its `.ckpart` object; the `crate::Feature` envelope
//! holds `type`/`id`/`num`/`name`/`suppressed` and the raw DOM. Each module
//! implements the kernel-side application for one family; file layout
//! mirrors `rs_paths.txt`.
//!
//! Field tables below are pinned by the 4 sample .ckpart files (every field
//! of every feature they contain) plus the client's `newFeature()` defaults
//! table (app.pretty.js ~l.29884). Numeric fields are [`Expr`]s (JSON number
//! or `"=expr"` string). Parsing is lenient: missing fields take the client
//! defaults; types that are not typed here parse as [`FeatureKind::Other`]
//! (the raw DOM is always on the envelope).
//!
//! | type            | fields |
//! |-----------------|--------|
//! | sketch          | plane, points, entities, constraints, seq, visible |
//! | extrude         | op, sketch, end, depth, flip, draft, draftOut, regions |
//! | revolve         | op, sketch, axis ("e14"), end, angle, flip, regions |
//! | sweep           | op, sketch, path ({kind:curve}), surface |
//! | loft            | op, sketches, surface |
//! | fillet          | radius, edges[{faces,at,radius?,radii?}], filletType, radii, propagate |
//! | chamfer         | chamferType, distance, distance2, angle, face, flip, propagate, edges |
//! | draft           | neutral ({kind:face/std}), faces, angle, flip |
//! | shell           | faces, thickness, outward |
//! | hole            | sketch, standard, size, fit, kind, diameter, end, depth, tip, flip, cbore*/csk* |
//! | helix           | sketch, definedBy, pitch, revolutions, height, startAngle, leftHand, reverse, visible |
//! | rib             | sketch, thickness, flip |
//! | lip             | kind ("lip"), faces, edges, width, height |
//! | lpattern        | seeds, dir ({kind:axis}), spacing, count, reverse, distanceType, extent, to, toOffset; dir2 ... toOffset2, dir3 ... toOffset3 (see pattern_place.rs) |
//! | cpattern        | seeds, bodies, axis ({kind:axis}), count, angle, equal, reverse |
//! | curvepattern    | seeds, path ({kind:sketch\|curve}), count, spacing, distanceType, extent, start, startFraction, flip, orientation (see pattern_place.rs) |
//! | mirror          | seeds, plane ({kind:std}), body |
//! | trimSurface     | surface, surfaces, toolSurface, plane, mutual, flip, deleteTool |
//! | surfacePlanar   | sketch |
//! | surfaceRevolve  | sketch, axis, end, angle, flip, visible |
//! | knit            | surfaces, solid |
//! | fill            | edges, merge, continuity, fairing |
//! | insertPart      | part (nested .ckpart), source, place{o,x,y,z} or dx/dy/dz+axis+angle, fixed |
//! | mate            | kind, a, b, distance, flip; extended kinds: a2, b2, c, d (`center`), angle, ratio, pitch, radius, min, max, of, dir (see mate_kinds.rs) |
//! | plane           | mode ("offset"/"angle"/"perpendicular"/"mid"; others fall back to offset), base, offset, flip, axis, angle, base2, curves, visible, userHidden |
//! | deleteBody      | mode, bodies |
//! | offsetBody      | distance, corners (round / sharp), see offset_body.rs |
//! | moveFace        | faces, mode (offset / translate), distance, translate, flip (parsed from the raw DOM, see move_face.rs) |
//! | pressPull       | faces, continue (straight), distance, taper {type none / draft / scale, angle, endScale} (raw DOM, see press_pull.rs) |
//! | moveBody        | bodies ({face}/{surface}/{feature}), translate, rotate{axis,origin,angle}, copy (see move_body.rs) |
//! | sweepBody       | bodies as moveBody, translate or rotate{axis,origin,angle,rise}: the solid the bodies fill while they move (see sweep_body.rs) |
//! | scale           | factor (number or [sx,sy,sz]), at, bodies as moveBody (see scale.rs) |
//! | importStep      | blob (key into the part's `blobs`) or step (inline text), body, heal (see import_step.rs) |
//! | importBody      | format (sldprt / xt), blob (key into the part's `blobs`, base64 of the file), replace, body (see import_body.rs) |
//! | meshToSolid      | blob (key into the part's `blobs`, base64 of the mesh), opts (meshToSolid options), replace, preview, body, source (informational) (see mesh_solid.rs) |
//! | repairPart      | target (an importStep), gap, patchHoles (see repair_part.rs) |
//! | sheetRules      | name, thickness, kFactor, bendRadius, reliefWidth, reliefDepth, cornerRelief, cornerReliefShape, hemGap, gap, active, bendTable (see sheet_features.rs) |
//! | baseFlange      | sketch, rule, flip (see sheet_features.rs) |
//! | edgeFlange      | edges, height, angle, radius, heightFrom, position, flip, then (see sheet_features.rs) |
//! | hem             | edges, length, gap, flip (see sheet_features.rs) |
//! | fold            | line, points, angle, radius, position, fixed, flip (see sheet_features.rs) |
//! | sheetConvert    | thickness, rule (see sheet_convert.rs) |
//! | sheetCut        | sketch, regions (see sheet_features.rs) |
//! | sheetCorner     | corners, mode, radius, distance (see sheet_features.rs) |
//! | contourFlange   | sketch, curves, distance, rule, flip, reverse (see sheet_features.rs) |
//! | unfold, refold  | (none) |
//! | frame           | sketch, segments, lines, profile, rotate, corner, members, joints, hardware (see frame.rs) |
//! | wrap            | sketch, profiles, face, op, depth, method, alongAxis, around, rotation, taper, flip, tolerance (see wrap.rs) |
//! | cellGrid        | face, shape, size, web or pitch, stagger, margin, angle, rows + columns, area or sketch, depth (see cell_grid.rs) |
//! | subd            | cage {points, faces}, creases [[a,b(,sharpness)]], corners, level, op, body (see subd.rs) |
//! | knurlBand       | axis, center, radius, radius2, from, to, pattern, count, depth, profile, angle, width, helixAngle, ringPitch (see knurl_band.rs) |
//! | torus, pipe, coil, boundingSolid, dome | see solids.rs |
//! | thread          | face, standard, size, class, length, hand, start, modeled (parsed from the raw DOM, see thread.rs) |
//! | projectCurve    | sketch \| curve, faces, degree, tolerance, direction (see project_curve.rs) |
//! | surfaceOffset   | faces \| surface, distance, flip, keep (see surface_offset.rs) |
//! | splitLine       | faces, plane, offset, flip \| sketch, direction (see split_line.rs) |

pub mod blend_options;
pub mod blends;
pub mod boundary_surface;
pub mod box_full_round;
pub mod bodies;
pub mod central_validate;
pub mod combine;
pub mod curve_ref;
pub mod delete_body;
pub mod draft;
mod dome;
pub mod fillet_union;
pub mod edit_curve;
pub mod extrude;
pub mod extrude_object;
pub mod frame;
pub mod hole;
pub mod delete_face_heal;
pub mod hole_face;
pub mod known_fields;
pub mod built_cache;
pub mod import_body;
pub mod import_state;
pub mod mesh_solid;
pub mod import_step;
pub mod repair_part;
pub mod cell_grid;
pub mod knurl_band;
pub mod wrap;
pub mod wrap_tool;
pub mod lip;
pub mod match_surface;
pub mod max_size;
pub mod loft;
pub mod couple_table;
pub mod mate;
pub mod mate_kinds;
pub mod mbd_mates;
pub mod motion;
pub mod motion_contact;
pub mod motion_stretch;
pub(crate) mod motion_loop;
pub mod move_body;
pub mod move_face;
pub mod offset_body;
pub mod press_pull;
pub mod patch;
pub mod pattern;
pub mod pattern_place;
pub mod pipecut;
pub mod proc_curve;
pub mod proc_surface;
pub mod project_curve;
pub mod rib;
pub mod sheet;
pub mod sheet_export;
pub mod sheet_contour;
pub mod sheet_features;
pub mod sheet_fold;
pub mod sheet_roles;
pub mod sheet_convert;
pub mod sheet_tree;
pub mod sheet_tree3d;
pub mod sheet_hinge;
pub mod shell;
pub mod split;
pub mod split_line;
pub mod surface_extrude;
pub mod surface_offset;
pub mod surfaces;
pub mod sweep;
pub mod thin;
pub mod scale;
pub mod sweep_body;
mod sweep_along_body;
pub mod solids;
pub mod subd;
pub mod thread;

use crate::sketch::jtruthy;
use crate::{EdgeRef, Expr, GeomRef, Part, Ref, Sketch};
use ck_json::Json;

/// Envelope shared by all features (alias kept for API compatibility).
pub type FeatureDef = crate::Feature;

/// Every typed feature kind in the part-document vocabulary.
#[derive(Debug, Clone)]
pub enum FeatureKind {
    Sketch(Sketch),
    Sketch3(crate::sketch3::Sketch3),
    Extrude { op: Op, sketch: Option<Ref>, end: End, depth: Expr, flip: bool, draft: Option<Expr>, draft_out: bool },
    Revolve { op: Op, sketch: Option<Ref>, axis: Option<GeomRef>, end: End, angle: Expr, flip: bool },
    Sweep { op: Op, sketch: Option<Ref>, path: Option<GeomRef>, surface: bool },
    /// A ball: `center` and `radius` are read from the payload (expressions).
    Sphere { op: Op },
    Box { op: Op },
    Loft { op: Op, sketches: Vec<Ref>, surface: bool },
    Fillet {
        radius: Expr,
        edges: Vec<EdgeRef>,
        start_offset: Option<f64>,
        end_offset: Option<f64>,
        setback: Option<f64>,
    },
    Chamfer {
        chamfer_type: ChamferType,
        distance: Expr,
        distance2: Option<Expr>,
        angle: Option<Expr>,
        flip: bool,
        edges: Vec<EdgeRef>,
        start_offset: Option<f64>,
        end_offset: Option<f64>,
    },
    Draft { neutral: Option<GeomRef>, faces: Vec<Ref>, angle: Expr, flip: bool },
    Shell { faces: Vec<Ref>, thickness: Expr, outward: bool },
    Hole {
        sketch: Option<Ref>,
        standard: Option<String>,
        size: Option<String>,
        fit: Option<HoleFit>,
        kind: HoleKind,
        diameter: Option<Expr>,
        end: End,
        depth: Expr,
        tip: bool,
        flip: bool,
        cbore_diameter: Option<Expr>,
        cbore_depth: Option<Expr>,
        csk_diameter: Option<Expr>,
        csk_angle: Option<Expr>,
    },
    Helix {
        sketch: Option<Ref>,
        defined_by: DefinedBy,
        pitch: Expr,
        revolutions: Expr,
        height: Expr,
        start_angle: Expr,
        left_hand: bool,
        reverse: bool,
    },
    Rib { sketch: Option<Ref>, thickness: Expr, flip: bool },
    /// `kind` is `"lip"` in the samples/defaults.
    Lip { kind: String, faces: Vec<Ref>, edges: Vec<EdgeRef>, width: Expr, height: Expr },
    LPattern { seeds: Vec<Ref>, dir: Option<GeomRef>, spacing: Expr, count: Expr, reverse: bool },
    /// `bodies` entries look like `{"face":"..."}` (kept raw).
    CPattern { seeds: Vec<Ref>, bodies: Vec<Json>, axis: Option<GeomRef>, count: Expr, angle: Expr, equal: bool, reverse: bool },
    Mirror { seeds: Vec<Ref>, plane: Option<GeomRef>, body: bool },
    TrimSurface {
        surface: Option<Ref>,
        surfaces: Vec<Ref>,
        tool_surface: Option<Ref>,
        plane: Option<GeomRef>,
        mutual: bool,
        flip: bool,
        delete_tool: bool,
    },
    SurfacePlanar { sketch: Option<Ref> },
    SurfaceRevolve { sketch: Option<Ref>, axis: Option<GeomRef>, end: End, angle: Expr, flip: bool },
    Knit { surfaces: Vec<Ref>, solid: bool },
    Fill { edges: Vec<EdgeRef>, merge: bool, continuity: Continuity, fairing: Option<String> },
    /// `part` is `None` when missing/invalid (regen error `insertPartMissing`).
    InsertPart { part: Option<Box<Part>>, source: Option<String>, place: Placement, fixed: bool },
    /// `a2` / `b2` / `c`: extra face references of the multi-face kinds
    /// (width, symmetric, hinge, slot; see docs/spec-agent-interface.md).
    Mate { kind: MateKind, a: Option<Ref>, b: Option<Ref>, distance: Expr, flip: bool, a2: Option<Ref>, b2: Option<Ref>, c: Option<Ref> },
    /// Wire type `"plane"` (reference plane).
    RefPlane {
        mode: String,
        base: Option<GeomRef>,
        offset: Expr,
        flip: bool,
        axis: Option<GeomRef>,
        angle: Expr,
        base2: Option<GeomRef>,
        visible: bool,
    },
    DeleteBody { mode: String, bodies: Vec<Json> },
    /// Any other type (sketch3d, editCurve, projectCurve, freeform, dome,
    /// thicken, moveFace, splitLine, extend, pipeCut, ...): use `Feature::raw`.
    Other(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Op {
    Add,
    Cut,
    /// `newBody` (aliases `new`, `separate`): the result is its own lump, never united with the body.
    NewBody,
    /// `intersect` (alias `common`): only the volume the tool shares with the body is kept.
    Intersect,
}

/// End conditions (client error text lists: blind, through, throughBoth,
/// mid, upToNext, upToFace, offsetFromFace, upToPoint).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum End {
    Blind,
    Through,
    ThroughBoth,
    UpToNext,
    Mid,
    UpToFace,
    OffsetFromFace,
    UpToPoint,
    /// `toObject`: the end is any reference in `endRef` (features/extrude_object.rs).
    ToObject,
    /// Unrecognised value (raw string on `Feature::raw`).
    Unknown,
}

/// Whether an extrude names a start other than its sketch plane (`start` present, not null, not `"sketch"`).
pub fn has_start(f: &crate::Feature) -> bool {
    !matches!(f.raw.get("start"), None | Some(Json::Null)) && f.raw.get("start").and_then(|s| s.as_str()) != Some("sketch")
}

impl End {
    pub fn from_wire(s: &str) -> End {
        match s {
            "blind" => End::Blind,
            "through" => End::Through,
            "throughBoth" => End::ThroughBoth,
            "upToNext" => End::UpToNext,
            "mid" => End::Mid,
            "upToFace" => End::UpToFace,
            "offsetFromFace" => End::OffsetFromFace,
            "upToPoint" => End::UpToPoint,
            "toObject" => End::ToObject,
            _ => End::Unknown,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChamferType {
    Equal,
    AngleDistance,
    DistanceDistance,
    Vertex,
    Unknown,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DefinedBy {
    PitchRevs,
    PitchHeight,
    RevsHeight,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HoleFit {
    Normal,
    Tap,
    Close,
    Loose,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HoleKind {
    Simple,
    Cbore,
    /// Wire `csink`: legacy plain hole unless `cskDiameter` is given (hole.rs).
    Csink,
    /// Wire `countersink` / `csk`: always a cone (table head diameter by default).
    Countersink,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LipKind {
    Material,
    Move,
    Offset,
    Linear,
    Turn,
    Tension,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Continuity {
    G0,
    G1,
    G2,
    G3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MateKind {
    Coincident,
    Concentric,
    Distance,
    Angle,
    Parallel,
    Perpendicular,
    Tangent,
    Lock,
    Symmetric,
    Width,
    Center,
    Hinge,
    /// Concentric axes plus a drive distance along them (mm, measured from the pose at creation), like `hinge` for a turn.
    Slide,
    Slot,
    Screw,
    Gear,
    RackPinion,
    Limits,
    Fastened,
    Revolute,
    Slider,
    Cylindrical,
    Planar,
    /// A relation between two drivers (no geometry): the follower's value is `ratio` x the leader's + `offset`, or read off a
    /// `table` (see `mate_kinds::CoupleTable`).
    Couple,
    /// A display-only axial scale of one part between two parallel planar faces on other parts, computed after each motion pose
    /// (see `motion_stretch`); no geometry is solved.
    Stretch,
    Unknown,
}

impl MateKind {
    /// Kinds added after the oracle's five (no oracle behaviour to match).
    pub fn is_extended(self) -> bool {
        !matches!(self, MateKind::Coincident | MateKind::Concentric | MateKind::Distance | MateKind::Parallel | MateKind::Unknown)
    }
    /// Connector-based joint kinds (`fastened`, `revolute`, `slider`, `cylindrical`, `planar`).
    pub fn is_connector_joint(self) -> bool {
        matches!(self, MateKind::Fastened | MateKind::Revolute | MateKind::Slider | MateKind::Cylindrical | MateKind::Planar)
    }
    /// Wire name.
    pub fn name(self) -> &'static str {
        match self {
            MateKind::Coincident => "coincident",
            MateKind::Concentric => "concentric",
            MateKind::Distance => "distance",
            MateKind::Angle => "angle",
            MateKind::Parallel => "parallel",
            MateKind::Perpendicular => "perpendicular",
            MateKind::Tangent => "tangent",
            MateKind::Lock => "lock",
            MateKind::Symmetric => "symmetric",
            MateKind::Width => "width",
            MateKind::Center => "center",
            MateKind::Hinge => "hinge",
            MateKind::Slide => "slide",
            MateKind::Slot => "slot",
            MateKind::Screw => "screw",
            MateKind::Gear => "gear",
            MateKind::RackPinion => "rackPinion",
            MateKind::Limits => "limits",
            MateKind::Fastened => "fastened",
            MateKind::Revolute => "revolute",
            MateKind::Slider => "slider",
            MateKind::Cylindrical => "cylindrical",
            MateKind::Planar => "planar",
            MateKind::Couple => "couple",
            MateKind::Stretch => "stretch",
            MateKind::Unknown => "unknown",
        }
    }
}

/// insertPart placement: either an explicit frame (`place:{o,x,y,z}`) or a
/// translation `dx/dy/dz` plus rotation `axis` (`{kind:axis}`) + `angle` (deg).
#[derive(Debug, Clone, Default)]
pub struct Placement {
    pub dx: f64,
    pub dy: f64,
    pub dz: f64,
    pub axis: Option<GeomRef>,
    pub angle: Option<Expr>,
    pub frame: Option<ck_core::linalg::Frame>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Std {
    Iso,
}

// ---------------------------------------------------------------------------
// parsing helpers

fn s_opt(j: &Json, k: &str) -> Option<String> {
    j.get(k).and_then(|v| v.as_str()).map(|s| s.to_string())
}
fn r_opt(j: &Json, k: &str) -> Option<Ref> {
    s_opt(j, k).map(Ref)
}
fn refs(j: &Json, k: &str) -> Vec<Ref> {
    j.get(k)
        .and_then(|v| v.as_arr())
        .map(|a| a.iter().filter_map(|x| x.as_str().map(|s| Ref(s.to_string()))).collect())
        .unwrap_or_default()
}
fn edges(j: &Json, k: &str) -> Vec<EdgeRef> {
    j.get(k).and_then(|v| v.as_arr()).map(|a| a.iter().filter_map(EdgeRef::from_json).collect()).unwrap_or_default()
}
fn b(j: &Json, k: &str) -> bool {
    jtruthy(j.get(k))
}
fn b_or(j: &Json, k: &str, d: bool) -> bool {
    j.get(k).map_or(d, |v| jtruthy(Some(v)))
}
/// Numeric field; missing/non-number/non-string -> `Num(default)`.
fn e(j: &Json, k: &str, d: f64) -> Expr {
    j.get(k).and_then(Expr::from_json).unwrap_or(Expr::Num(d))
}
fn e_opt(j: &Json, k: &str) -> Option<Expr> {
    j.get(k).and_then(Expr::from_json)
}
fn g(j: &Json, k: &str) -> Option<GeomRef> {
    j.get(k).and_then(GeomRef::from_json)
}
fn op(j: &Json) -> Op {
    match j.get("op").and_then(|v| v.as_str()) {
        Some("cut") => Op::Cut,
        Some(s) if bodies::is_new_body_op(s) => Op::NewBody,
        Some(s) if bodies::is_intersect_op(s) => Op::Intersect,
        _ => Op::Add,
    }
}
fn end(j: &Json) -> End {
    End::from_wire(j.get("end").and_then(|v| v.as_str()).unwrap_or("blind"))
}
fn arr_raw(j: &Json, k: &str) -> Vec<Json> {
    j.get(k).and_then(|v| v.as_arr()).map(|a| a.to_vec()).unwrap_or_default()
}

fn frame_json(j: &Json) -> Option<ck_core::linalg::Frame> {
    use ck_core::linalg::{Frame, Vec3};
    let v = |k: &str| -> Option<Vec3> {
        let a = j.get(k)?.as_arr()?;
        Some(Vec3::new(a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?))
    };
    Some(Frame { o: v("o")?, x: v("x")?, y: v("y")?, z: v("z")? })
}

impl FeatureKind {
    /// Parse a feature payload by wire `type`.
    pub fn from_json(type_name: &str, j: &Json) -> FeatureKind {
        match type_name {
            "sketch" => FeatureKind::Sketch(Sketch::from_json(j)),
            "sketch3d" => FeatureKind::Sketch3(crate::sketch3::Sketch3::from_json(j)),
            "extrude" => FeatureKind::Extrude {
                op: op(j),
                sketch: r_opt(j, "sketch"),
                end: end(j),
                depth: e(j, "depth", 0.0),
                flip: b(j, "flip"),
                draft: e_opt(j, "draft"),
                draft_out: b(j, "draftOut"),
            },
            "revolve" => FeatureKind::Revolve {
                op: op(j),
                sketch: r_opt(j, "sketch"),
                axis: g(j, "axis"),
                end: end(j),
                angle: e(j, "angle", 360.0),
                flip: b(j, "flip"),
            },
            "sphere" => FeatureKind::Sphere { op: op(j) },
            "box" => FeatureKind::Box { op: op(j) },
            "sweep" => FeatureKind::Sweep { op: op(j), sketch: r_opt(j, "sketch"), path: g(j, "path"), surface: b(j, "surface") },
            "loft" => FeatureKind::Loft { op: op(j), sketches: refs(j, "sketches"), surface: b(j, "surface") },
            "fillet" => FeatureKind::Fillet {
                radius: e(j, "radius", 0.0),
                edges: edges(j, "edges"),
                start_offset: j.get("startOffset").or_else(|| j.get("start_offset")).and_then(|v| v.as_f64()),
                end_offset: j.get("endOffset").or_else(|| j.get("end_offset")).and_then(|v| v.as_f64()),
                setback: j.get("setback").and_then(|v| v.as_f64()),
            },
            "chamfer" => FeatureKind::Chamfer {
                chamfer_type: match j.get("chamferType").and_then(|v| v.as_str()).unwrap_or("equal") {
                    "equal" => ChamferType::Equal,
                    "angleDistance" => ChamferType::AngleDistance,
                    "distanceDistance" => ChamferType::DistanceDistance,
                    "vertex" => ChamferType::Vertex,
                    _ => ChamferType::Unknown,
                },
                distance: e(j, "distance", 0.0),
                distance2: e_opt(j, "distance2"),
                angle: e_opt(j, "angle"),
                flip: b(j, "flip"),
                edges: edges(j, "edges"),
                start_offset: j.get("startOffset").or_else(|| j.get("start_offset")).and_then(|v| v.as_f64()),
                end_offset: j.get("endOffset").or_else(|| j.get("end_offset")).and_then(|v| v.as_f64()),
            },
            "draft" => FeatureKind::Draft { neutral: g(j, "neutral"), faces: refs(j, "faces"), angle: e(j, "angle", 0.0), flip: b(j, "flip") },
            "shell" => FeatureKind::Shell { faces: refs(j, "faces"), thickness: e(j, "thickness", 0.0), outward: b(j, "outward") },
            "hole" => FeatureKind::Hole {
                sketch: r_opt(j, "sketch"),
                standard: s_opt(j, "standard"),
                size: s_opt(j, "size"),
                fit: s_opt(j, "fit").and_then(|f| match f.as_str() {
                    "normal" => Some(HoleFit::Normal),
                    "tap" => Some(HoleFit::Tap),
                    "close" => Some(HoleFit::Close),
                    "loose" => Some(HoleFit::Loose),
                    _ => None,
                }),
                kind: match j.get("kind").and_then(|v| v.as_str()) {
                    Some("cbore") => HoleKind::Cbore,
                    Some("csink") => HoleKind::Csink,
                    Some("countersink") | Some("csk") => HoleKind::Countersink,
                    _ => HoleKind::Simple,
                },
                diameter: e_opt(j, "diameter"),
                end: end(j),
                depth: e(j, "depth", 0.0),
                tip: b(j, "tip"),
                flip: b(j, "flip"),
                cbore_diameter: e_opt(j, "cboreDiameter"),
                cbore_depth: e_opt(j, "cboreDepth"),
                csk_diameter: e_opt(j, "cskDiameter"),
                csk_angle: e_opt(j, "cskAngle"),
            },
            "helix" => FeatureKind::Helix {
                sketch: r_opt(j, "sketch"),
                defined_by: match j.get("definedBy").and_then(|v| v.as_str()) {
                    Some("pitchHeight") => DefinedBy::PitchHeight,
                    Some("revsHeight") => DefinedBy::RevsHeight,
                    _ => DefinedBy::PitchRevs,
                },
                pitch: e(j, "pitch", 1.0),
                revolutions: e(j, "revolutions", 10.0),
                height: e(j, "height", 10.0),
                start_angle: e(j, "startAngle", 0.0),
                left_hand: b(j, "leftHand"),
                reverse: b(j, "reverse"),
            },
            "rib" => FeatureKind::Rib { sketch: r_opt(j, "sketch"), thickness: e(j, "thickness", 0.0), flip: b(j, "flip") },
            "lip" => FeatureKind::Lip {
                kind: s_opt(j, "kind").unwrap_or_else(|| "lip".into()),
                faces: refs(j, "faces"),
                edges: edges(j, "edges"),
                width: e(j, "width", 0.0),
                height: e(j, "height", 0.0),
            },
            "lpattern" => FeatureKind::LPattern {
                seeds: refs(j, "seeds"),
                dir: g(j, "dir"),
                spacing: e(j, "spacing", 0.0),
                count: e(j, "count", 0.0),
                reverse: b(j, "reverse"),
            },
            "cpattern" => FeatureKind::CPattern {
                seeds: refs(j, "seeds"),
                bodies: arr_raw(j, "bodies"),
                axis: g(j, "axis"),
                count: e(j, "count", 0.0),
                angle: e(j, "angle", 360.0),
                equal: b_or(j, "equal", true),
                reverse: b(j, "reverse"),
            },
            "mirror" => FeatureKind::Mirror { seeds: refs(j, "seeds"), plane: g(j, "plane"), body: b(j, "body") },
            "trimSurface" => FeatureKind::TrimSurface {
                surface: r_opt(j, "surface"),
                surfaces: refs(j, "surfaces"),
                tool_surface: r_opt(j, "toolSurface"),
                plane: g(j, "plane"),
                mutual: b(j, "mutual"),
                flip: b(j, "flip"),
                delete_tool: b_or(j, "deleteTool", true),
            },
            "surfacePlanar" => FeatureKind::SurfacePlanar { sketch: r_opt(j, "sketch") },
            "surfaceRevolve" => FeatureKind::SurfaceRevolve {
                sketch: r_opt(j, "sketch"),
                axis: g(j, "axis"),
                end: end(j),
                angle: e(j, "angle", 360.0),
                flip: b(j, "flip"),
            },
            "knit" => FeatureKind::Knit { surfaces: refs(j, "surfaces"), solid: b(j, "solid") },
            "fill" => FeatureKind::Fill {
                edges: edges(j, "edges"),
                merge: b(j, "merge"),
                continuity: match j.get("continuity").and_then(|v| v.as_str()) {
                    Some("G1") => Continuity::G1,
                    Some("G2") => Continuity::G2,
                    Some("G3") => Continuity::G3,
                    _ => Continuity::G0,
                },
                fairing: s_opt(j, "fairing"),
            },
            "insertPart" => FeatureKind::InsertPart {
                part: j.get("part").and_then(|p| Part::from_json(p).ok()).map(Box::new),
                source: s_opt(j, "source"),
                place: Placement {
                    dx: j.get("dx").and_then(|v| v.as_f64()).unwrap_or(0.0),
                    dy: j.get("dy").and_then(|v| v.as_f64()).unwrap_or(0.0),
                    dz: j.get("dz").and_then(|v| v.as_f64()).unwrap_or(0.0),
                    axis: g(j, "axis"),
                    angle: e_opt(j, "angle"),
                    frame: j.get("place").and_then(frame_json),
                },
                fixed: b(j, "fixed"),
            },
            "mate" => FeatureKind::Mate {
                kind: match j.get("kind").and_then(|v| v.as_str()).unwrap_or("coincident") {
                    "coincident" => MateKind::Coincident,
                    "concentric" => MateKind::Concentric,
                    "distance" => MateKind::Distance,
                    "angle" => MateKind::Angle,
                    "parallel" => MateKind::Parallel,
                    "perpendicular" => MateKind::Perpendicular,
                    "tangent" => MateKind::Tangent,
                    "lock" => MateKind::Lock,
                    "symmetric" => MateKind::Symmetric,
                    "width" => MateKind::Width,
                    "center" => MateKind::Center,
                    "hinge" => MateKind::Hinge,
                    "slide" => MateKind::Slide,
                    "slot" => MateKind::Slot,
                    "screw" => MateKind::Screw,
                    "gear" => MateKind::Gear,
                    "rackPinion" => MateKind::RackPinion,
                    "limits" => MateKind::Limits,
                    "fastened" => MateKind::Fastened,
                    "revolute" => MateKind::Revolute,
                    "slider" => MateKind::Slider,
                    "cylindrical" => MateKind::Cylindrical,
                    "planar" => MateKind::Planar,
                    "couple" => MateKind::Couple,
                    "stretch" => MateKind::Stretch,
                    _ => MateKind::Unknown,
                },
                a: r_opt(j, "a"),
                b: r_opt(j, "b"),
                distance: e(j, "distance", 0.0),
                flip: b(j, "flip"),
                a2: r_opt(j, "a2"),
                b2: r_opt(j, "b2"),
                c: r_opt(j, "c"),
            },
            "plane" => FeatureKind::RefPlane {
                mode: s_opt(j, "mode").unwrap_or_else(|| "offset".into()),
                base: g(j, "base"),
                offset: e(j, "offset", 0.0),
                flip: b(j, "flip"),
                axis: g(j, "axis"),
                angle: e(j, "angle", 0.0),
                base2: g(j, "base2"),
                visible: b_or(j, "visible", true),
            },
            "deleteBody" => FeatureKind::DeleteBody { mode: s_opt(j, "mode").unwrap_or_else(|| "delete".into()), bodies: arr_raw(j, "bodies") },
            other => FeatureKind::Other(other.to_string()),
        }
    }

    /// The sketch a sketch-driven feature consumes (`sketch` field).
    pub fn sketch_ref(&self) -> Option<&Ref> {
        match self {
            FeatureKind::Extrude { sketch, .. }
            | FeatureKind::Revolve { sketch, .. }
            | FeatureKind::Sweep { sketch, .. }
            | FeatureKind::Hole { sketch, .. }
            | FeatureKind::Helix { sketch, .. }
            | FeatureKind::Rib { sketch, .. }
            | FeatureKind::SurfacePlanar { sketch }
            | FeatureKind::SurfaceRevolve { sketch, .. } => sketch.as_ref(),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------- B-rep exec

/// Modelling tolerance handed to ck-ops. GUESS: 1e-6 (ck-ops tests).
pub const TOL: f64 = ck_core::linalg::EPS_LINEAR;

/// A debug-trace span produced inside a feature (drained into the regen
/// [`crate::regen::Tracer`] by [`Brep::flush_spans`], nested under the
/// feature's own span).
#[derive(Debug, Clone, PartialEq)]
pub struct Span {
    pub label: String,
    pub children: Vec<Span>,
}

impl Span {
    pub fn leaf(label: impl Into<String>) -> Span {
        Span { label: label.into(), children: vec![] }
    }
    fn emit(&self, t: &mut dyn crate::regen::Tracer) {
        let id = t.begin(&self.label);
        for c in &self.children {
            c.emit(t);
        }
        t.end(id);
    }
}

/// Oracle boolean span: `boolean Subtract (8 × 15 faces) → 13 faces` with
/// the stage children (kernel.strings
/// `locateimprintapplyclassifyassemblesimplifycheck`).
pub fn boolean_span(op: ck_ops::boolean::Op, na: usize, nb: usize, nout: usize) -> Span {
    let name = match op {
        ck_ops::boolean::Op::Union => "Unite",
        ck_ops::boolean::Op::Cut => "Subtract",
        ck_ops::boolean::Op::Intersect => "Intersect",
    };
    Span {
        label: format!("boolean {name} ({na} × {nb} faces) → {nout} faces"),
        children: ["locate", "imprint", "apply", "classify", "assemble", "simplify", "check"].iter().map(|s| Span::leaf(*s)).collect(),
    }
}

/// The geometry [`crate::regen::FeatureExec`]: owns the part's body during
/// a regen. Extrude / revolve tools are swept here (ck-topo) and combined
/// with the body by ck-ops booleans; mirror / patterns re-use the seed
/// features' tools ([`Brep::tools`]); fillets go to ck-ops blends.
#[derive(Default)]
pub struct Brep {
    pub body: Option<ck_topo::body::Body>,
    /// Tool of every body-making feature so far (feature id, tool).
    pub tools: Vec<(String, std::rc::Rc<extrude::Tool>)>,
    /// Trace spans of the feature being executed (see [`Brep::flush_spans`]).
    pub spans: Vec<Span>,
    /// Assembly components (insertPart / mate / component patterns).
    pub asm: mate::Assembly,
    /// Helix curves by feature id (sweep paths).
    pub helices: Vec<(String, ck_ops::helix::Helix)>,
    /// Procedural curves by feature id (`offsetCurve`, `compositeCurve`, procedural `projectCurve`; proc_curve.rs).
    pub proc_curves: Vec<(String, proc_curve::ProcCurve)>,
    /// Surface bodies by feature id (see `surfaces.rs`).
    pub surfs: Vec<(String, ck_topo::body::Body)>,
    /// Fuzzy value of the feature being executed (`tolerance`, mm; 0 = exact booleans), the `autoFuzzy`
    /// retry switch, and the opt-in `retryPerturb` bounded perturbation retry switch; set by [`Brep::exec`],
    /// read by [`Brep::combine_at`].
    pub fuzz: f64,
    pub auto_fuzz: bool,
    pub retry_perturb: bool,
    /// The fuzzy value that decided the last boolean of the feature (reported as the `booleanFuzzy` warning).
    pub fuzz_used: Option<f64>,
    /// A join that came out larger than its two operands together (reported as the `booleanGapClosed` warning): the
    /// material it added, and the gap between the operands' boxes when they are apart.
    pub gap_closed: Option<(f64, Option<f64>)>,
    /// The bounded perturbation that rescued a failing boolean of the feature (reported as the `booleanPerturbed` warning).
    pub perturb_used: Option<ck_ops::boolean::perturb::Perturbation>,
    /// Sheet rules and the sheet metal model (sheet_features.rs).
    pub sheet: sheet_features::SheetState,
    /// What the central result check found in the body the last feature left (see `central_validate.rs`); the baseline of the next one.
    pub validated: Option<central_validate::Verdict>,
    /// The result of a feature whose check was skipped ([`Brep::only_deciding_checks`]) by its key: the verdict the check
    /// would have left is that of the body with this key, judged when a later check needs it (`validated` is then `None`).
    pub owed: Option<central_validate::Key>,
    /// A nested part's regen (`mate::regen_nested`), whose warnings and verdicts nobody reads: in warn mode only the results
    /// whose check can change the outcome are judged, a blend's (refused when invalid) and an appending feature's (see
    /// `central_validate.rs`). The parts come out the same as when every result is judged, where no time limit decides: when a
    /// feature's or the document's time limit decides, the two can differ, because the check runs at a different moment.
    pub only_deciding_checks: bool,
    /// Test hook: damages the body of every feature that ran, before the central result check judges it.
    pub corrupt_for_test: Option<fn(&mut ck_topo::body::Body)>,
    /// Test switch: judge every result with the whole-body check, never by its appended part alone (see
    /// `central_validate.rs`), so a test can compare the two.
    pub whole_check_for_test: bool,
    /// How many results were judged by their appended part alone (counted for tests).
    pub appended_checks: usize,
    /// Body names a joining `combine` union consumed, with the origin feature of the lump each became
    /// (see [`bodies::lumps_named_or_absorbed`]).
    pub absorbed: Vec<(String, String)>,
    /// The part was written before [`crate::BODY_RULES`] (no `bodyRules`): the older body naming rules apply (a disjoint
    /// union keeps the tool's name, a cut names its first piece only); set by [`Brep::exec`].
    pub legacy_bodies: bool,
    /// The run of plain fillets the body comes from, and the one the fillet being executed leaves (`fillet_union.rs`).
    pub fillet_chain: Option<std::rc::Rc<fillet_union::Chain>>,
    fillet_pending: Option<fillet_union::Pending>,
}

/// Everything a [`Brep`] has accumulated, as cheaply shareable pieces: the
/// regen cache keeps one per feature and consecutive snapshots share the
/// pieces a feature did not change (`Rc` pointer-equal).
#[derive(Clone)]
pub struct BrepSnap {
    pub body: std::rc::Rc<Option<ck_topo::body::Body>>,
    pub tools: Vec<(String, std::rc::Rc<extrude::Tool>)>,
    pub asm: std::rc::Rc<mate::Assembly>,
    pub helices: std::rc::Rc<Vec<(String, ck_ops::helix::Helix)>>,
    pub proc_curves: std::rc::Rc<Vec<(String, proc_curve::ProcCurve)>>,
    pub surfs: std::rc::Rc<Vec<(String, ck_topo::body::Body)>>,
    pub sheet: std::rc::Rc<sheet_features::SheetState>,
    pub validated: Option<central_validate::Verdict>,
    pub owed: Option<central_validate::Key>,
    pub absorbed: std::rc::Rc<Vec<(String, String)>>,
    pub fillet_chain: Option<std::rc::Rc<fillet_union::Chain>>,
}

/// `a op b` under the feature's fuzzy value `fuzz` (0 = exact). With `auto`, a boolean that fails, comes out
/// implausible (volume / box check) or comes out invalid is retried with the fuzzy value 1e-7, 1e-5, 1e-3
/// (those above `fuzz`); the first retry that gives a plausible, valid result wins. With `retry_perturb`,
/// if the boolean still fails due to a geometric degeneracy (or comes out invalid/mismatched), it is retried
/// with a strictly bounded deterministic perturbation of `b` (`<= 1e-4 mm` / `<= 2e-6 rad`) and validated
/// via `ck_check::validate`. Returns `(result, fuzz_used, perturbation_used)`.
pub(crate) fn fuzzy_boolean(
    a: &ck_topo::body::Body,
    b: &ck_topo::body::Body,
    op: ck_ops::boolean::Op,
    tol: f64,
    fuzz: f64,
    auto: bool,
    retry_perturb: bool,
) -> (Result<ck_ops::boolean::BoolOut, String>, Option<f64>, Option<ck_ops::boolean::perturb::Perturbation>) {
    use ck_ops::boolean::fuzzy::{boolean_fuzzy, last_snapped};
    use ck_ops::boolean::perturb::{is_overlap_refusal, is_retryable_error, retry_perturbed};
    // One deterministic effort bound for the boolean and all its retries below: once a failing boolean has spent it
    // (its own robust retries included), no further fuzzy or perturbed attempt starts and the failure is reported.
    let _budget = ck_ops::boolean::apply::CallBudget::open(a, b);
    let spent = ck_ops::boolean::apply::CallBudget::spent;
    let mut r = boolean_fuzzy(a, b, op, tol, fuzz);
    let mut used = (fuzz > 0.0 && last_snapped() > 0).then_some(fuzz);
    if !auto && !retry_perturb {
        return (r, used, None);
    }
    let base_issues = std::cell::OnceCell::new();
    let invalid = |o: &ck_ops::boolean::BoolOut| {
        let base = *base_issues.get_or_init(|| ck_topo::check::check(a, TOL).len() + ck_topo::check::check(b, TOL).len());
        !o.no_effect && ck_topo::check::check(&o.body, TOL).len() > base
    };
    let bad = |r: &Result<ck_ops::boolean::BoolOut, String>| match r {
        // (a refused no-op comes back the same at every fuzzy value: not retried)
        Err(e) => e.starts_with("booleanFailed") && !is_overlap_refusal(e),
        Ok(o) => o.mismatch.is_some() || invalid(o),
    };
    if auto && bad(&r) {
        for z in [1e-7, 1e-5, 1e-3] {
            if z <= fuzz {
                continue;
            }
            if spent() {
                break;
            }
            let r2 = boolean_fuzzy(a, b, op, tol, z);
            if !bad(&r2) {
                r = r2;
                used = Some(z);
                break;
            }
        }
    }
    if retry_perturb {
        let needs_perturb = match &r {
            Err(e) => is_retryable_error(e),
            Ok(o) => {
                if o.mismatch.is_some() || invalid(o) {
                    true
                } else if !o.no_effect {
                    let base_valid = ck_check::validate(a, tol).len() + ck_check::validate(b, tol).len();
                    ck_check::validate(&o.body, tol).len() > base_valid
                } else {
                    false
                }
            }
        };
        if needs_perturb && !spent() {
            if let Some((out, p)) = retry_perturbed(a, b, op, tol, fuzz) {
                return (Ok(out), used, Some(p));
            }
        }
    }
    (r, used, None)
}

impl Brep {
    pub fn new() -> Brep {
        Brep::default()
    }

    /// Snapshot of the accumulated state; pieces equal to `prev`'s are shared
    /// instead of copied.
    pub fn save(&self, prev: Option<&BrepSnap>) -> BrepSnap {
        use std::rc::Rc;
        fn share<T: PartialEq + Clone>(prev: Option<&Rc<T>>, cur: &T) -> Rc<T> {
            match prev {
                Some(p) if **p == *cur => p.clone(),
                _ => Rc::new(cur.clone()),
            }
        }
        BrepSnap {
            body: share(prev.map(|p| &p.body), &self.body),
            tools: self.tools.clone(),
            asm: match prev {
                Some(p) if self.asm.is_empty() && p.asm.is_empty() => p.asm.clone(),
                _ => Rc::new(self.asm.clone()),
            },
            helices: share(prev.map(|p| &p.helices), &self.helices),
            proc_curves: share(prev.map(|p| &p.proc_curves), &self.proc_curves),
            surfs: share(prev.map(|p| &p.surfs), &self.surfs),
            sheet: share(prev.map(|p| &p.sheet), &self.sheet),
            validated: self.validated,
            owed: self.owed,
            absorbed: share(prev.map(|p| &p.absorbed), &self.absorbed),
            fillet_chain: self.fillet_chain.clone(),
        }
    }

    /// Estimated bytes of the body, the nested assembly results and the surface bodies (`Body::est_bytes`): a lower
    /// bound of what [`Brep::save`] would copy when nothing is shared, computed without copying.
    pub fn snap_bytes(&self) -> usize {
        self.body.as_ref().map_or(0, |b| b.est_bytes())
            + self.asm.cache.iter().map(|(_, n)| n.body.as_ref().map_or(0, |b| b.est_bytes())).sum::<usize>()
            + self.surfs.iter().map(|(_, b)| b.est_bytes()).sum::<usize>()
    }

    /// Replace the accumulated state by a snapshot (the pieces are copied, the
    /// snapshot stays intact).
    pub fn load(&mut self, s: &BrepSnap) {
        self.body = (*s.body).clone();
        self.tools = s.tools.clone();
        self.asm = (*s.asm).clone();
        self.helices = (*s.helices).clone();
        self.proc_curves = (*s.proc_curves).clone();
        self.surfs = (*s.surfs).clone();
        self.sheet = (*s.sheet).clone();
        self.validated = s.validated;
        self.owed = s.owed;
        self.absorbed = (*s.absorbed).clone();
        self.fillet_chain = s.fillet_chain.clone();
        self.fillet_pending = None;
        self.spans.clear();
    }

    /// Emit (and clear) the spans recorded by the last `exec`.
    pub fn flush_spans(&mut self, t: &mut dyn crate::regen::Tracer) {
        for s in std::mem::take(&mut self.spans) {
            s.emit(t);
        }
    }

    pub fn tool(&self, feature: &str) -> Option<&extrude::Tool> {
        self.tools.iter().rev().find(|(id, _)| id == feature).map(|(_, t)| &**t)
    }

    /// Combine `tool` with the body: the first add becomes the body, later
    /// ones go through a boolean (pinned: also for disjoint tools, the
    /// result is re-ordered by the boolean).
    pub fn combine(&mut self, tool: &ck_topo::body::Body, combine: extrude::Combine, warn_no_effect: bool) -> Result<(), crate::regen::FeatureError> {
        self.combine_at(tool, combine, warn_no_effect, TOL)
    }

    /// [`Brep::combine`] with the boolean's welding tolerance first tried at `tol`
    /// (the boolean still falls back to 10x and 100x). A tool that shares exact curves
    /// with the host (lip along a spline rim) meets the host's edges only to the accuracy
    /// of the marched intersection curves (~1e-5): trying `TOL` first costs a full failed
    /// boolean (tens of seconds) before the looser tolerance that always ends up used.
    pub fn combine_at(&mut self, tool: &ck_topo::body::Body, combine: extrude::Combine, warn_no_effect: bool, tol: f64) -> Result<(), crate::regen::FeatureError> {
        use crate::regen::FeatureError;
        use ck_ops::boolean::Op as BOp;
        match (&self.body, combine) {
            (None, extrude::Combine::Add | extrude::Combine::Separate) => {
                self.body = Some(tool.clone());
                Ok(())
            }
            (Some(_), extrude::Combine::Separate) => {
                // its own lump(s): the existing ones are untouched and the tool is not united with them
                // (they may overlap, as after `moveBody`)
                if let Some(b) = self.body.as_mut() {
                    b.append(tool);
                }
                Ok(())
            }
            (None, extrude::Combine::Cut | extrude::Combine::Intersect) => Err(crate::messages::no_body()),
            (Some(_), extrude::Combine::Intersect) => self.intersect_lumps(tool, None, tol),
            // several bodies that touch or overlap (the halves of a split, a body made on the face of another): each is cut on
            // its own, so a cut never welds two bodies into one
            // (unnamed lumps only when the tool reaches one of them: lumps that meet at a point or an edge, such as lugs on a
            // ring, are cut as one body as before, a tool across several of them cut lump by lump lost some of its holes)
            (Some(b), extrude::Combine::Cut) if self.asm.components.is_empty() && lumps_touch(b) && (bodies::any_named(b) || tool_reaches_one_lump(b, tool)) => {
                self.cut_lump_by_lump(tool, warn_no_effect, tol)
            }
            (Some(b), c) => {
                let op = if c == extrude::Combine::Cut { BOp::Cut } else { BOp::Union };
                let (r, used, perturbed) = fuzzy_boolean(b, tool, op, tol, self.fuzz, self.auto_fuzz, self.retry_perturb);
                // (a join decided by a fuzzy value or a perturbation already carries its own note)
                let plain = used.is_none() && perturbed.is_none();
                if used.is_some() {
                    self.fuzz_used = used;
                }
                if perturbed.is_some() {
                    self.perturb_used = perturbed;
                }
                match r {
                    Ok(out) => {
                        self.spans.push(boolean_span(op, b.num_faces(), tool.num_faces(), out.body.num_faces()));
                        if let Some(m) = &out.mismatch {
                            // two solids of revolution about one axis: their profiles' boolean, checked
                            if let Some(nb) = coaxial_fallback(b, tool, op) {
                                self.body = Some(nb);
                                return Ok(());
                            }
                            // wrong but valid: do not commit it, report it
                            return Err(volume_mismatch(m));
                        }
                        if op == BOp::Union && !out.no_effect && plain {
                            self.gap_closed = join_added(b, tool, &out.body);
                        }
                        // a hollow tool that envelops the body (the body sits in the tool's
                        // cavity) and removes nothing is a valid no-op: the body is unchanged.
                        // `cutNoEffect` stays for a tool that reaches the body (grazes, touches
                        // or splits faces) yet removes nothing, and for one that simply misses
                        // it from outside (the oracle's cutMiss).
                        if out.no_effect && out.disjoint && op == BOp::Cut {
                            let (blo, bhi) = body_box(b);
                            let (tlo, thi) = body_box(tool);
                            let eps = 1e-6 * (1.0 + (thi - tlo).len());
                            let envelops = blo.x >= tlo.x - eps && bhi.x <= thi.x + eps
                                && blo.y >= tlo.y - eps && bhi.y <= thi.y + eps
                                && blo.z >= tlo.z - eps && bhi.z <= thi.z + eps;
                            if envelops {
                                return Ok(());
                            }
                        }
                        // a cut the boolean found to remove nothing, of a pair of analytic solids that reduces to the plane (a
                        // cylinder bitten 2e-5 deep by a parallel one): the exact result instead (`reduce`, checked there)
                        if out.no_effect && op == BOp::Cut {
                            if let ck_ops::boolean::reduce::Reduced::Built(mut nb) = ck_ops::boolean::reduce::cut(b, tool, tol) {
                                renumber_duplicates(&mut nb);
                                self.body = Some(nb);
                                return Ok(());
                            }
                        }
                        if out.no_effect && op == BOp::Cut && warn_no_effect {
                            // pinned: body unchanged (original edge order)
                            return Err(no_effect_error(b, tool, tol));
                        }
                        if !out.no_effect && op == BOp::Cut && warn_no_effect && cut_left_nothing(b, &out.body) {
                            // a remnant thinner than the boolean's welding band, between solids of revolution about one axis
                            if let Some(nb) = coaxial_fallback(b, tool, op) {
                                self.body = Some(nb);
                                return Ok(());
                            }
                            // wrong but valid-looking: an empty body is not a result, keep the body as it was
                            return Err(removed_body_error(b, tool));
                        }
                        if !out.no_effect {
                            // between solids of revolution about one axis, a result that does not validate gives way to the
                            // profiles' boolean (checked there); anything else is kept as it was
                            if ck_ops::boolean::coaxial::shares_axis(b, tool, TOL) && !ck_check::validate(&out.body, TOL).is_empty() {
                                if let Some(nb) = coaxial_fallback(b, tool, op) {
                                    self.body = Some(nb);
                                    return Ok(());
                                }
                            }
                            let mut nb = out.body;
                            // a re-split piece keeps its old `~k`: re-rank the family
                            renumber_duplicates(&mut nb);
                            self.body = Some(nb);
                        }
                        Ok(())
                    }
                    Err(e) => {
                        // GUESS: failed boolean span label keeps the input counts
                        self.spans.push(boolean_span(op, b.num_faces(), tool.num_faces(), b.num_faces()));
                        if let Some(nb) = coaxial_fallback(b, tool, op) {
                            self.body = Some(nb);
                            return Ok(());
                        }
                        let several = self.asm.components.is_empty() && lumps_touch(b);
                        // a cut the boolean refused because it removed nothing while an independent witness found the
                        // operands overlapping (`overlapMissed`): a pair of analytic solids that reduces to the plane gets
                        // the exact result instead (`reduce`, checked there), as for a cut found to remove nothing
                        if op == BOp::Cut && ck_ops::boolean::perturb::is_overlap_refusal(&e) {
                            if let ck_ops::boolean::reduce::Reduced::Built(mut nb) = ck_ops::boolean::reduce::cut(b, tool, tol) {
                                renumber_duplicates(&mut nb);
                                self.body = Some(nb);
                                return Ok(());
                            }
                        }
                        // several lumps and an add that fails against all of them at once (a tool that spans bodies which only
                        // touch each other): unite the tool with the lumps it reaches one after the other
                        if op == BOp::Union {
                            if let Some(nb) = self.union_lump_by_lump(tool, tol) {
                                self.body = Some(nb);
                                return Ok(());
                            }
                        }
                        // a cut of several bodies whose boxes meet that fails on the whole body (bodies made over one another
                        // with `newBody` share volume, so the whole-body boolean meets faces lying inside material): a cut acts
                        // on each body, so cut them one at a time. Only after the whole-body cut failed, so nothing that built
                        // before changes; each lump's cut is a checked boolean of its own (valid, and inside the volume bounds
                        // of its operands). Any failure there keeps the body as it was and reports the first error.
                        if op == BOp::Cut && several {
                            let (spans, fuzz, pert) = (self.spans.len(), self.fuzz_used, self.perturb_used);
                            if self.cut_lump_by_lump(tool, warn_no_effect, tol).is_ok() {
                                return Ok(());
                            }
                            self.spans.truncate(spans);
                            self.fuzz_used = fuzz;
                            self.perturb_used = pert;
                        }
                        Err(FeatureError::new(&e))
                    }
                }
            }
        }
    }

    /// A cut of `tool` from a body of several lumps that touch or overlap, one lump at a time: each lump the tool reaches is
    /// cut on its own and its pieces keep its name, the others stay as they are, in their order. (One boolean with the whole
    /// body welded lumps that share a face, such as the two halves of a `split` or a body made on the face of another, into
    /// one.) A lump the cut leaves nothing of is gone. The rules of a whole-body cut hold for the cut as a whole:
    /// `cutNoEffect` when no lump changes (with `warn_no_effect`), `cutRemovedBody` when nothing is left.
    fn cut_lump_by_lump(&mut self, tool: &ck_topo::body::Body, warn_no_effect: bool, tol: f64) -> Result<(), crate::regen::FeatureError> {
        use crate::regen::FeatureError;
        use ck_ops::boolean::Op as BOp;
        let Some(b) = self.body.clone() else { return Err(crate::messages::no_body()) };
        let (tlo, thi) = body_box(tool);
        let t = TOL;
        let mut out = ck_topo::body::Body::new();
        let mut changed = false;
        for l in b.lump_ids().collect::<Vec<_>>() {
            let faces = ck_topo::mass::lump_faces(&b, l);
            let name = b.lump(l).name.clone();
            let mut sub = ck_ops::boolean::assemble::rebuild_in_order(&b, &faces);
            let (lo, hi) = b.bbox_of_faces(&faces);
            let apart = lo.x > thi.x + t || tlo.x > hi.x + t || lo.y > thi.y + t || tlo.y > hi.y + t || lo.z > thi.z + t || tlo.z > hi.z + t;
            if !apart {
                let (r, used, perturbed) = fuzzy_boolean(&sub, tool, BOp::Cut, tol, self.fuzz, self.auto_fuzz, self.retry_perturb);
                if used.is_some() {
                    self.fuzz_used = used;
                }
                if perturbed.is_some() {
                    self.perturb_used = perturbed;
                }
                let o = match r {
                    Ok(o) => o,
                    Err(e) => {
                        self.spans.push(boolean_span(BOp::Cut, sub.num_faces(), tool.num_faces(), sub.num_faces()));
                        return Err(FeatureError::new(&e));
                    }
                };
                self.spans.push(boolean_span(BOp::Cut, sub.num_faces(), tool.num_faces(), o.body.num_faces()));
                if let Some(m) = &o.mismatch {
                    return Err(volume_mismatch(m));
                }
                if !o.no_effect {
                    changed = true;
                    sub = o.body;
                }
            }
            for k in sub.lump_ids().collect::<Vec<_>>() {
                sub.lumps[k.idx()].name = name.clone();
            }
            out.append(&sub);
        }
        if !changed {
            return if warn_no_effect && !envelops(&b, tool) { Err(no_effect_error(&b, tool, tol)) } else { Ok(()) };
        }
        if warn_no_effect && cut_left_nothing(&b, &out) {
            return Err(removed_body_error(&b, tool));
        }
        renumber_duplicates(&mut out);
        self.body = Some(out);
        Ok(())
    }

    /// `op: "intersect"`: every lump (of `only`, when given; else of the whole body) that shares volume with `tool` becomes its
    /// common with the tool, one lump at a time, as a cut acts lump by lump: its pieces keep its name (and its place in the
    /// lump order), faces keep the persistent names of the face they came from (the body's or the tool's; a split face gets
    /// the usual `~k`). A lump the tool does not meet (no shared volume), and a lump that is not in `only`, stays as it is.
    /// `intersectNoOverlap` when the tool meets none of the lumps: the result would be empty; the body is left as it was.
    fn intersect_lumps(&mut self, tool: &ck_topo::body::Body, only: Option<&[ck_topo::body::LumpId]>, tol: f64) -> Result<(), crate::regen::FeatureError> {
        use crate::regen::FeatureError;
        use ck_ops::boolean::Op as BOp;
        let Some(b) = self.body.clone() else { return Err(crate::messages::no_body()) };
        let (tlo, thi) = body_box(tool);
        let t = TOL;
        use ck_ops::boolean::reduce::{self, Reduced};
        let mut out = ck_topo::body::Body::new();
        let mut met = false;
        // why a lump the boolean found nothing in common with could not be shown to be apart from the tool: then the refusal
        // must not say that they share no volume
        let mut unproven: Option<String> = None;
        for l in b.lump_ids().collect::<Vec<_>>() {
            let faces = ck_topo::mass::lump_faces(&b, l);
            let name = b.lump(l).name.clone();
            let mut sub = ck_ops::boolean::assemble::rebuild_in_order(&b, &faces);
            let (lo, hi) = b.bbox_of_faces(&faces);
            let boxes_apart = |lo: ck_core::linalg::Vec3, hi: ck_core::linalg::Vec3| lo.x > thi.x + t || tlo.x > hi.x + t || lo.y > thi.y + t || tlo.y > hi.y + t || lo.z > thi.z + t || tlo.z > hi.z + t;
            // a lump is passed over only when it is shown to be apart: the box of its vertices and edges misses the top of a
            // curved face between them (a torus leaning 1e-8, a ball turned off its seam). When both are made of planes,
            // balls, tori, cylinders and cones, whose support bounds are tight, a proved plane between them decides
            // (`separation`); otherwise (spline hulls are loose) the box of the face grids, as for the tool
            let analytic = |x: &ck_topo::body::Body| {
                x.face_ids().all(|f| {
                    use ck_geom::surface::Surface as S;
                    matches!(x.face(f).surface, S::Plane { .. } | S::Sphere { .. } | S::Torus { .. } | S::Cylinder { .. } | S::Cone { .. })
                })
            };
            let apart = boxes_apart(lo, hi)
                && if analytic(&sub) && analytic(tool) {
                    ck_ops::separation::separation(&sub, tool).is_some_and(|s| s.gap > 0.0)
                } else {
                    let (lo, hi) = body_box(&sub);
                    boxes_apart(lo, hi)
                };
            let wanted = only.is_none_or(|o| o.contains(&l));
            let v0 = ck_topo::mass::mass_props(&sub).volume;
            if wanted && !apart && v0 > 0.0 {
                let (r, used, perturbed) = fuzzy_boolean(&sub, tool, BOp::Intersect, tol, self.fuzz, self.auto_fuzz, self.retry_perturb);
                if used.is_some() {
                    self.fuzz_used = used;
                }
                if perturbed.is_some() {
                    self.perturb_used = perturbed;
                }
                let o = match r {
                    Ok(o) => o,
                    Err(e) => {
                        self.spans.push(boolean_span(BOp::Intersect, sub.num_faces(), tool.num_faces(), sub.num_faces()));
                        // a pair of analytic solids that reduces to the plane is decided exactly instead (`reduce`, checked
                        // there): built, or shown to share nothing
                        // (only a built result replaces the error: "nothing in common" is not taken from the reduction
                        // where the boolean itself failed)
                        match reduce::intersect(&sub, tool, tol) {
                            Reduced::Built(x) => {
                                met = true;
                                sub = x;
                            }
                            _ => return Err(FeatureError::new(&e)),
                        }
                        for k in sub.lump_ids().collect::<Vec<_>>() {
                            sub.lumps[k.idx()].name = name.clone();
                        }
                        out.append(&sub);
                        continue;
                    }
                };
                self.spans.push(boolean_span(BOp::Intersect, sub.num_faces(), tool.num_faces(), o.body.num_faces()));
                if let Some(m) = &o.mismatch {
                    return Err(volume_mismatch(m));
                }
                // an empty common (the tool misses the lump, or only touches it along a face, an edge or a point): not met
                let empty = o.body.num_faces() == 0 || ck_topo::mass::mass_props(&o.body).volume.abs() <= 1e-9 * v0;
                // (a result with faces but next to no volume did not pass the boolean's own overlap check, which judges
                // only a result without faces: it is judged here, the same way, before it counts as empty)
                if empty && o.body.num_faces() > 0 {
                    if let Some((p, depth)) = ck_ops::boolean::overlap::witness(&sub, tool, tol) {
                        return Err(FeatureError::new(&format!("booleanFailed;overlapMissed={:.4}|{:.4}|{:.4}|{depth:.4e}", p.x, p.y, p.z)));
                    }
                }
                if !empty {
                    met = true;
                    sub = o.body;
                } else {
                    // The boolean found nothing in common, which it can also say when it loses a small or far shared part
                    // (a lens 2e-5 thick, a cone tip 1e-4 into a plate, coaxial tori 1e5 from the origin). A pair of
                    // analytic solids that reduces to the plane is decided exactly; for any other the refusal says that
                    // nothing is shared only when the geometry shows it (`apart`).
                    match reduce::intersect(&sub, tool, tol) {
                        Reduced::Built(x) => {
                            met = true;
                            sub = x;
                        }
                        Reduced::Empty => {
                            // the plane problem says nothing is shared; believed only with a proof of its own
                            if !ck_ops::boolean::apart::proven_apart(&sub, tool, tol) {
                                unproven.get_or_insert_with(|| "the exact reduction found nothing shared, but no plane separates them and their faces could not be shown not to meet".to_string());
                            }
                        }
                        Reduced::Unbuildable(why) => {
                            unproven.get_or_insert(why);
                        }
                        Reduced::NotReducible => {
                            if !ck_ops::boolean::apart::proven_apart(&sub, tool, tol) {
                                unproven.get_or_insert_with(|| "no plane separates them and their faces could not be shown not to meet".to_string());
                            }
                        }
                    }
                }
            }
            for k in sub.lump_ids().collect::<Vec<_>>() {
                sub.lumps[k.idx()].name = name.clone();
            }
            out.append(&sub);
        }
        // (also when another lump was met: a lump left as it was must be one the tool does not meet)
        if let Some(why) = unproven {
            // (built directly: `FeatureError::new` would add the generic booleanFailed hint ahead of this one)
            return Err(FeatureError { code: "booleanFailed".into(), params: Vec::new() }
                .with("issue", Json::Str("overlapUnresolved".into()))
                .with("detail", Json::Str(format!("the boolean found no shared volume, but the tool and the body could not be shown to share none ({why}): the shared part could not be computed")))
                .with("hint", Json::Str("the boolean resolves an overlap down to about 1e-5 mm near the origin and less far from it: make the overlap larger, build the parts near the origin and move them afterwards, or build the shared shape directly".into())));
        }
        if !met {
            return Err(FeatureError::new(INTERSECT_NO_OVERLAP)
                .with("detail", Json::Str("the tool and the body share no volume, so nothing would be left".into()))
                .with("hint", Json::Str("move or flip the profile so that it overlaps the body (an intersect sketched on a face runs into the body, as a cut does), or aim target at a body it overlaps".into())));
        }
        renumber_duplicates(&mut out);
        self.body = Some(out);
        Ok(())
    }

    /// An add of `tool` to a body of several lumps, one lump at a time: the tool is united with every lump it
    /// merges with (a union that leaves the two apart is a lump it does not reach), until no further lump joins. The
    /// lumps it does not reach stay as they are, ahead of the result. `None`: the body has one lump, a boolean fails
    /// or the tool reaches no lump.
    fn union_lump_by_lump(&mut self, tool: &ck_topo::body::Body, tol: f64) -> Option<ck_topo::body::Body> {
        use ck_ops::boolean::Op as BOp;
        let b = self.body.as_ref()?;
        let comps = ck_topo::region::components(b);
        if comps.len() < 2 {
            return None;
        }
        let mut rest: Vec<ck_topo::body::Body> = comps.iter().map(|c| ck_ops::boolean::assemble::rebuild_in_order(b, c)).collect();
        let mut cur = tool.clone();
        let mut joined = false;
        loop {
            let mut progress = false;
            let mut i = 0;
            while i < rest.len() {
                let (r, used, perturbed) = fuzzy_boolean(&cur, &rest[i], BOp::Union, tol, self.fuzz, self.auto_fuzz, self.retry_perturb);
                let out = r.ok()?;
                if out.mismatch.is_some() {
                    return None;
                }
                if used.is_some() {
                    self.fuzz_used = used;
                }
                if perturbed.is_some() {
                    self.perturb_used = perturbed;
                }
                let (before, after) = (ck_topo::region::components(&cur).len() + 1, ck_topo::region::components(&out.body).len());
                if !out.no_effect && after < before {
                    cur = out.body;
                    rest.remove(i);
                    progress = true;
                    joined = true;
                } else {
                    i += 1;
                }
            }
            if !progress {
                break;
            }
        }
        if !joined {
            return None;
        }
        let mut nb = ck_topo::body::Body::new();
        for r in &rest {
            nb.append(r);
        }
        nb.append(&cur);
        renumber_duplicates(&mut nb);
        Some(nb)
    }

    /// `upToNext` (oracle probes): add -> `tool − body` (span `boolean
    /// Subtract (tool × body faces)`), cut -> `tool ∩ body` (`boolean
    /// Intersect`); the pieces touching the sketch plane become the tool,
    /// none -> `upToNextNone`. The tool is a `through` sweep.
    /// GUESS: "touching" = has a vertex on the sketch plane; for an add the
    /// piece must also be bounded by the body (a tool that misses -> none).
    fn up_to_next(&mut self, mut tool: extrude::Tool) -> Result<extrude::Tool, crate::regen::FeatureError> {
        use crate::regen::FeatureError;
        use ck_ops::boolean::Op as BOp;
        let body = self.body.as_ref().expect("upToNext with a body");
        let Some(extrude::Recipe::Extrude { profile, .. }) = &tool.recipe else { unreachable!() };
        let (o, n) = (profile.frame.o, profile.frame.z);
        let op = if tool.combine.needs_body() { BOp::Intersect } else { BOp::Cut };
        let none = || FeatureError::new(extrude::UP_TO_NEXT_NONE);
        let r = ck_ops::boolean::boolean(&tool.body, body, op, TOL).map_err(|e| FeatureError::new(&e))?;
        if let Some(m) = &r.mismatch {
            return Err(volume_mismatch(m));
        }
        self.spans.push(boolean_span(op, tool.body.num_faces(), body.num_faces(), r.body.num_faces()));
        // pinned: an add whose tool runs off without meeting the body
        // (missing it, or flipped away) -> upToNextOpen
        let open = || FeatureError::new(extrude::UP_TO_NEXT_OPEN);
        if op == BOp::Cut && r.no_effect {
            return Err(open());
        }
        let b = &r.body;
        let on_plane = |f: ck_topo::body::FaceId| {
            b.face_edges(f).into_iter().any(|e| {
                let ed = b.edge(e);
                [ed.v0, ed.v1].iter().any(|&v| (b.vertex(v).p - o).dot(n).abs() < 1e-6)
            })
        };
        let keep: Vec<ck_topo::body::FaceId> =
            ck_topo::region::components(b).into_iter().filter(|c| c.iter().any(|&f| on_plane(f))).flatten().collect();
        if keep.is_empty() {
            return Err(none());
        }
        if op == BOp::Cut && keep.len() == b.num_faces() && ck_topo::region::components(b).len() == 1 {
            // GUESS: the whole tool survived -> nothing bounds it
            return Err(open());
        }
        let mut order: Vec<ck_topo::body::FaceId> = b.face_ids().collect();
        order.retain(|f| keep.contains(f));
        let mut piece = ck_ops::boolean::assemble::rebuild_in_order(b, &order);
        // The `~k` split suffixes belong to the intermediate boolean; a
        // face left whole in the kept piece gets its tool name back
        // (pinned: `F4.S.e1`, not `F4.S.e1~1`).
        let orig: Vec<String> = tool.body.face_ids().map(|f| tool.body.face_id_str(f)).collect();
        let base = |n: &ck_topo::body::FaceName| {
            let mut m = n.clone();
            m.region = None;
            m
        };
        let names: Vec<ck_topo::body::FaceName> = piece.face_ids().map(|f| piece.face(f).name.clone()).collect();
        for f in piece.faces.iter_mut().filter(|f| f.alive) {
            let id = f.name.id();
            let b0 = base(&f.name);
            if f.name.region.is_some() && !orig.contains(&id) && orig.contains(&b0.id()) && names.iter().filter(|n| base(n) == b0).count() == 1 {
                f.name = b0;
            }
        }
        tool.body = piece;
        Ok(tool)
    }

    /// Trims a tool whose end plane is slanted against its sketch: cuts the half-space beyond the plane
    /// off the long extrusion. The new end face takes the name of the far cap it replaces.
    fn clip_tool(&mut self, f: &crate::Feature, mut tool: extrude::Tool, clip: extrude::EndClip) -> Result<extrude::Tool, crate::regen::FeatureError> {
        use crate::regen::FeatureError;
        use ck_core::linalg::Frame;
        use ck_geom::curve2::Curve2;
        use ck_geom::Vec2;
        use ck_topo::body::Role;
        use ck_topo::make::{extrude as make_extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
        let fail = |why: &str| FeatureError::new(extrude::END_CLIP_FAILED).with("detail", Json::Str(why.into()));
        let (lo, hi) = body_box(&tool.body);
        let r = lo.dist(hi) * 2.0 + 10.0;
        let c = (lo + hi) * 0.5;
        let cp = c - clip.w * (c - clip.p0).dot(clip.w);
        let fr = Frame::from_normal(cp, clip.w);
        let corner = |a: f64, b: f64| Vec2::new(a * r, b * r);
        let pts = [corner(-1.0, -1.0), corner(1.0, -1.0), corner(1.0, 1.0), corner(-1.0, 1.0)];
        let segs: Vec<ProfileSeg> = (0..4)
            .map(|i| {
                let (a, b): (Vec2, Vec2) = (pts[i], pts[(i + 1) % 4]);
                ProfileSeg { tag: format!("r{i}"), curve: Curve2::line_through(a, b), t0: 0.0, t1: (b - a).len(), rev: false }
            })
            .collect();
        let prof = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
        let bid = format!("{}.E", f.id);
        let block = make_extrude(&bid, &prof, ExtrudeOpts::blind(2.0 * r)).map_err(|e| fail(&e))?;
        // the far cap of the long tool (most towards the removed side) is the face the new end replaces
        let far = tool
            .body
            .face_ids()
            .filter(|&x| matches!(tool.body.face(x).name.role, Role::Cap(_)))
            .filter_map(|x| match &tool.body.face(x).surface {
                ck_geom::surface::Surface::Plane { frame } => Some((frame.o.dot(clip.w), tool.body.face(x).name.clone())),
                _ => None,
            })
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map(|x| x.1);
        let res = ck_ops::boolean::boolean(&tool.body, &block, ck_ops::boolean::Op::Cut, TOL).map_err(|e| fail(&e))?;
        if res.mismatch.is_some() || res.no_effect {
            return Err(fail("trim"));
        }
        self.spans.push(boolean_span(ck_ops::boolean::Op::Cut, tool.body.num_faces(), block.num_faces(), res.body.num_faces()));
        let mut out = res.body;
        // the cut leaves the rim of the new end in pieces of one ellipse where nothing else meets it: one edge again
        let ends: Vec<ck_topo::body::FaceId> = out.face_ids().filter(|&x| out.face(x).name.feature == bid).collect();
        join_rim_pieces(&mut out, &ends);
        if let Some(far) = far {
            for fc in out.faces.iter_mut().filter(|x| x.alive && x.name.feature == bid) {
                let mut n = far.clone();
                n.region = fc.name.region.or(far.region);
                fc.name = n;
            }
        }
        tool.body = out;
        Ok(tool)
    }

    /// `extrude` up to a face / a face offset / a point (`upToFace`, `offsetFromFace`, `upToPoint`):
    /// unreachable ends fall back to a blind extrude with an `endConditionFallback` warning.
    fn extrude_to_reference(&mut self, state: &mut crate::regen::RegenState, f: &crate::Feature) -> Result<extrude::Tool, crate::regen::FeatureError> {
        let mut extras = extrude::EndExtras::default();
        let mut tool = extrude::exec_extrude_ex(state, f, self.body.as_ref(), &mut extras)?;
        if let Some(clip) = extras.clip.take() {
            match self.clip_tool(f, tool, clip) {
                Ok(t) => tool = t,
                Err(e) => {
                    if matches!(f.raw.get("strictEnd"), Some(Json::Bool(true))) {
                        return Err(e);
                    }
                    extras = extrude::EndExtras { force_fallback: Some(e), ..Default::default() };
                    tool = extrude::exec_extrude_ex(state, f, self.body.as_ref(), &mut extras)?;
                }
            }
        }
        state.result.warnings.retain(|w| w.feature != f.id);
        for w in extras.warnings {
            state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
        }
        Ok(tool)
    }

    /// `extrude` with `end:"toObject"` or `start:"fromObject"` (extrude_object.rs): the slanted start and end trims and
    /// the body end. Every failure is a refusal (no fallback).
    fn extrude_to_object(&mut self, state: &mut crate::regen::RegenState, f: &crate::Feature) -> Result<extrude::Tool, crate::regen::FeatureError> {
        let mut extras = extrude::EndExtras::default();
        let mut tool = extrude::exec_extrude_ex(state, f, self.body.as_ref(), &mut extras)?;
        let clip_hint = |e: crate::regen::FeatureError| e.with("hint", Json::Str("the trim along the slanted plane failed; try a plane parallel to the sketch, or a small offset".into()));
        if let Some(c) = extras.start_clip.take() {
            tool = self.clip_tool(f, tool, c).map_err(clip_hint)?;
        }
        if let Some(c) = extras.clip.take() {
            tool = self.clip_tool(f, tool, c).map_err(clip_hint)?;
        }
        if let Some(tb) = extras.to_body.take() {
            tool = self.trim_to_body(tool, &tb)?;
        }
        state.result.warnings.retain(|w| w.feature != f.id);
        for w in extras.warnings {
            state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
        }
        Ok(tool)
    }

    /// To object on a body: the long tool less the named body's lumps, keeping the piece that touches the start plane.
    /// A tool that never meets the body is `endRefMissed`; one that the body does not cover runs on past it
    /// (`endRefOutside`).
    fn trim_to_body(&mut self, mut tool: extrude::Tool, tb: &extrude_object::ToBody) -> Result<extrude::Tool, crate::regen::FeatureError> {
        use crate::regen::FeatureError;
        use ck_ops::boolean::Op as BOp;
        let hint = |e: FeatureError, h: &str| e.with("field", Json::Str("endRef".into())).with("hint", Json::Str(h.into()));
        let targets: Vec<ck_topo::body::Body> = {
            let body = self.body.as_ref().ok_or_else(|| FeatureError::new(crate::regen::codes::MISSING_REFERENCE))?;
            let lumps = bodies::lumps_named_or_absorbed(Some(body), &self.absorbed, &tb.name).map_err(|e| hint(e, &format!("no body is named {}; pick the end again", tb.name)))?;
            lumps.into_iter().map(|l| ck_ops::interference::extract_lump(body, l)).collect()
        };
        let missed = || hint(FeatureError::new(extrude_object::END_REF_MISSED).with("name", Json::Str(tb.name.clone())), "the extrusion never meets that body; flip the direction, or move the profile under the body");
        let orig: Vec<String> = tool.body.face_ids().map(|f| tool.body.face_id_str(f)).collect();
        let mut cur = tool.body.clone();
        let mut met = false;
        for target in &targets {
            let r = ck_ops::boolean::boolean(&cur, target, BOp::Cut, TOL).map_err(|e| FeatureError::new(&e))?;
            if let Some(m) = &r.mismatch {
                return Err(volume_mismatch(m));
            }
            self.spans.push(boolean_span(BOp::Cut, cur.num_faces(), target.num_faces(), r.body.num_faces()));
            met |= !r.no_effect;
            cur = r.body;
        }
        if !met {
            return Err(missed());
        }
        let (p0, n) = tb.start;
        let on_start = |f: ck_topo::body::FaceId| {
            cur.face_edges(f).into_iter().any(|e| {
                let ed = cur.edge(e);
                [ed.v0, ed.v1].iter().any(|&v| (cur.vertex(v).p - p0).dot(n).abs() < 1e-6)
            })
        };
        let keep: Vec<ck_topo::body::FaceId> = ck_topo::region::components(&cur).into_iter().filter(|c| c.iter().any(|&f| on_start(f))).flatten().collect();
        if keep.is_empty() {
            return Err(missed());
        }
        let mut order: Vec<ck_topo::body::FaceId> = cur.face_ids().collect();
        order.retain(|f| keep.contains(f));
        let mut piece = ck_ops::boolean::assemble::rebuild_in_order(&cur, &order);
        if piece.vertex_ids().any(|v| (piece.vertex(v).p - tb.far).dot(tb.dir) > -1e-6) {
            return Err(hint(
                FeatureError::new(extrude_object::END_REF_OUTSIDE).with("name", Json::Str(tb.name.clone())),
                "the body does not cover the whole profile, so part of it would run on past the body; make the profile fit under the body, or end at a plane",
            ));
        }
        // a face left whole keeps its tool name (as upToNext): the `~k` suffix belongs to the intermediate boolean
        let base = |n: &ck_topo::body::FaceName| {
            let mut m = n.clone();
            m.region = None;
            m
        };
        let names: Vec<ck_topo::body::FaceName> = piece.face_ids().map(|f| piece.face(f).name.clone()).collect();
        for f in piece.faces.iter_mut().filter(|f| f.alive) {
            let id = f.name.id();
            let b0 = base(&f.name);
            if f.name.region.is_some() && !orig.contains(&id) && orig.contains(&b0.id()) && names.iter().filter(|n| base(n) == b0).count() == 1 {
                f.name = b0;
            }
        }
        tool.body = piece;
        Ok(tool)
    }

    /// Whether another lump has the volume and box of the lump that holds `face`, and as many faces.
    fn has_twin_lump(&self, face: &str) -> bool {
        use ck_topo::mass::{lump_faces, mass_props};
        let Some(body) = self.body.as_ref() else { return false };
        if body.lump_ids().count() < 2 || !self.asm.components.is_empty() {
            return false;
        }
        let Some(mine) = body.find_face(face).map(|f| body.face_lump(f)) else { return false };
        let of = |l: ck_topo::body::LumpId| ck_ops::boolean::assemble::rebuild_in_order(body, &lump_faces(body, l));
        let own = lump_faces(body, mine);
        let mut me: Option<(f64, (ck_core::linalg::Vec3, ck_core::linalg::Vec3))> = None;
        for l in body.lump_ids().filter(|&l| l != mine) {
            if lump_faces(body, l).len() != own.len() {
                continue;
            }
            let (a, b) = *me.get_or_insert_with(|| { let m = of(mine); (mass_props(&m).volume, body_box(&m)) });
            let other = of(l);
            let (v, (lo, hi)) = (mass_props(&other).volume, body_box(&other));
            let eps = 1e-6 * (1.0 + (b.1 - b.0).len());
            if (v - a).abs() <= 1e-6 * a.abs().max(1.0) && (lo - b.0).len() <= eps && (hi - b.1).len() <= eps {
                return true;
            }
        }
        false
    }

    /// The lumps a `target` selects, in the order the selection names them (each once). A `{face}` or a face name selects the
    /// lump holding it, a `{body}` every lump with that name (a body is the set of lumps that carry its name: the pieces an
    /// earlier cut split it into are all of it); a list selects each entry.
    /// An unknown body name is `missingReference {name, nearest, bodies}`: `bodies` lists the names the part has.
    ///
    /// Lumps, not face names: the lumps are taken together by [`Brep::apply_to`], and a lump is not found again by a name.
    pub(crate) fn target_lumps(&self, t: &Json) -> Result<Vec<ck_topo::body::LumpId>, crate::regen::FeatureError> {
        use crate::regen::FeatureError;
        let missing = || FeatureError::new(crate::regen::codes::MISSING_REFERENCE);
        let body = self.body.as_ref().ok_or_else(crate::messages::no_body)?;
        let list = match t {
            Json::Arr(a) if a.is_empty() => return Err(FeatureError::new(crate::regen::codes::INVALID_VALUE).with("detail", Json::Str("target lists at least one body".into()))),
            Json::Arr(a) => a.as_slice(),
            one => std::slice::from_ref(one),
        };
        let mut out: Vec<ck_topo::body::LumpId> = vec![];
        let mut add = |l: ck_topo::body::LumpId| {
            if !out.contains(&l) {
                out.push(l);
            }
        };
        for t in list {
            if let Some(n) = t.as_str().or_else(|| t.get_str("face")) {
                // a name a later feature cut in pieces (a face the plane of a `split` crossed) selects each body holding a
                // piece of it, or with `at` the body of the piece under that point
                let at = t.get("at").and_then(extrude::json_pt);
                let pieces = crate::refs::face_pieces(body, n, at);
                if pieces.is_empty() {
                    return Err(crate::refs::missing_face([body], n));
                }
                for f in pieces {
                    add(body.face_lump(f));
                }
                continue;
            }
            let Some(name) = t.get_str("body") else { return Err(missing()) };
            let lumps = bodies::lumps_named_or_absorbed(Some(body), &self.absorbed, name).map_err(|e| {
                let every: Vec<Json> = body.lump_ids().filter_map(|l| body.lump(l).name.clone()).fold(vec![], |mut v, n| {
                    if !v.contains(&n) {
                        v.push(n);
                    }
                    v
                }).into_iter().map(Json::Str).collect();
                e.with("bodies", Json::Arr(every)).with("hint", Json::Str("target names bodies made with newBody (or a body name); the bodies the part has are listed in bodies".into()))
            })?;
            // a document written before the rules for pieces: a cut that split the body left the name on one piece, which
            // need not be the body (a chip the cut left floating); the tool is not applied to it on a guess
            if self.legacy_bodies {
                if let Some(c) = bodies::name_on_a_smaller_piece(body, &lumps) {
                    return Err(bodies::ambiguous(body, name, &c)
                        .with("detail", Json::Str(format!("an earlier cut split the body {name} in pieces, and under the body rules this document was written with (no bodyRules 2) the name stayed on one piece only, which is smaller than a piece without the name: target cannot tell which piece is meant")))
                        .with("hint", Json::Str("target the piece by one of its faces ({\"face\": ..}), or save the document with \"bodyRules\": 2, under which every piece of a body keeps its name".into())));
                }
            }
            for l in lumps {
                add(l);
            }
        }
        if out.is_empty() {
            return Err(missing());
        }
        Ok(out)
    }

    /// [`Brep::apply`] for a tool that acts on the lumps `lumps` alone (the `target` field). They take the boolean together, as
    /// one body, while the other lumps stay as they are: a cut cuts each lump it reaches (`cutNoEffect` only when it reaches
    /// none), an add joins the tool once, to every target lump it meets (lumps it does not meet stay as they are; one that
    /// meets none adds the tool as a lump of its own, as an add without a target does). Nothing changes unless the whole
    /// feature works.
    ///
    /// The result is checked against the volumes before it, independently of how it was built: the whole part's volume must
    /// lie in the window the boolean of the part with the tool allows (a cut removes at most the tool, an add adds at most
    /// it); otherwise `booleanVolumeMismatch` and the body is put back.
    fn apply_to(&mut self, id: &str, tool: extrude::Tool, lumps: &[ck_topo::body::LumpId]) -> Result<(), crate::regen::FeatureError> {
        let r = match tool.combine {
            extrude::Combine::Add | extrude::Combine::Cut => {
                let before = self.body.clone();
                let (tb, c) = (&tool.body, tool.combine);
                let mut res = match blends::on_lumps(self, lumps, |br| br.combine(tb, c, true)) {
                    Some(r) => r,
                    None => self.combine(tb, c, true),
                };
                if res.is_ok() {
                    if let (Some(b0), Some(b1)) = (before.as_ref(), self.body.as_ref()) {
                        let op = if c == extrude::Combine::Cut { ck_ops::boolean::Op::Cut } else { ck_ops::boolean::Op::Union };
                        if let Some(m) = ck_ops::boolean::sanity::check_result(b0, tb, op, b1) {
                            res = Err(volume_mismatch_targeted(&m));
                        }
                    }
                }
                if res.is_err() {
                    self.body = before;
                }
                res
            }
            extrude::Combine::Intersect => {
                if self.body.is_none() {
                    Err(crate::messages::no_body())
                } else {
                    self.intersect_lumps(&tool.body, Some(lumps), TOL)
                }
            }
            _ => self.combine(&tool.body, tool.combine, true),
        };
        self.tools.push((id.to_string(), std::rc::Rc::new(tool)));
        r
    }

    /// Apply the tool of `f`: to the bodies its `target` names, else as [`Brep::apply_on`] does.
    pub(crate) fn apply_feature(&mut self, f: &crate::Feature, tool: extrude::Tool, on_face: Option<&str>) -> Result<(), crate::regen::FeatureError> {
        match f.raw.get("target").filter(|t| !matches!(t, Json::Null)) {
            Some(t) => {
                if tool.combine == extrude::Combine::Separate {
                    return Err(crate::regen::FeatureError::new(crate::regen::codes::INVALID_VALUE)
                        .with("detail", Json::Str("target names the bodies an add, cut or intersect acts on; a newBody feature has none".into()))
                        .with("hint", Json::Str("remove target, or set op to add, cut or intersect".into())));
                }
                let lumps = self.target_lumps(t)?;
                self.apply_to(&f.id, tool, &lumps)
            }
            None => self.apply_on(&f.id, tool, on_face),
        }
    }

    /// With several bodies, after the boolean with all of them failed: an Add goes to the body that owns the sketch face (only that one,
    /// a second copy of the tool would be added to every other body); a Cut goes to each body in turn, the owner of the sketch face
    /// first. A body the cut leaves as it is (it misses the tool, or the tool lies in a hole of it) is skipped, not an error; the cut
    /// fails (`cutNoEffect`) only when no body is touched, and a body whose boolean really fails fails the feature with that body's
    /// name in `body`. Nothing is changed unless the whole feature works. `None`: this does not apply (one body, an assembly, an Add
    /// without a sketch face), the first error stands.
    fn per_body(&mut self, tool: &extrude::Tool, face: Option<&str>) -> Option<Result<(), crate::regen::FeatureError>> {
        use crate::regen::FeatureError;
        use ck_topo::mass::lump_faces;
        let body = self.body.as_ref()?;
        if body.lump_ids().count() < 2 || !self.asm.components.is_empty() {
            return None;
        }
        let owner = face.and_then(|f| body.find_face(f)).map(|f| body.face_lump(f));
        // each lump is found again by a face whose name no other face has (a name two faces share finds the first in face
        // order, which may lie in another lump: that lump would be cut twice and this one not at all). A lump without such
        // a face: the whole-body boolean does the cut.
        let mut count: std::collections::HashMap<String, usize> = std::collections::HashMap::new();
        for f in body.face_ids() {
            *count.entry(body.face_id_str(f)).or_default() += 1;
        }
        let mut order: Vec<(String, String)> = vec![];   // a face of the lump, and what to call the body
        for l in body.lump_ids() {
            let fname = lump_faces(body, l).into_iter().map(|f| body.face_id_str(f)).find(|n| count.get(n) == Some(&1))?;
            let label = body.lump(l).name.clone().unwrap_or_else(|| fname.clone());
            if Some(l) == owner { order.insert(0, (fname, label)) } else { order.push((fname, label)) }
        }
        let c = tool.combine;
        if c == extrude::Combine::Add {
            order.truncate(usize::from(owner.is_some()));
            if order.is_empty() {
                return None;
            }
        }
        let before = self.body.clone();
        let (mut changed, mut real): (bool, Option<FeatureError>) = (false, None);
        for (name, label) in order {
            // (the name is still one face's: the lumps done so far took only faces of their own and of the tool)
            if self.body.as_ref().map_or(0, |b| b.face_ids().filter(|&f| b.face_id_str(f) == name).count()) != 1 {
                self.body = before;
                return None;
            }
            match blends::on_lump_of_face(self, &name, |br| br.combine(&tool.body, c, true)) {
                Some(Ok(())) => changed = true,
                Some(Err(e)) if e.code == CUT_NO_EFFECT => {}
                Some(Err(e)) => {
                    real = Some(e.with("body", ck_json::Json::Str(label)));
                    break;
                }
                None => {
                    self.body = before;
                    return None;
                }
            }
        }
        if let Some(e) = real {
            self.body = before;
            return Some(Err(e));
        }
        if !changed {
            self.body = before;
            return Some(Err(FeatureError::new(CUT_NO_EFFECT)));
        }
        Some(Ok(()))
    }

    fn apply(&mut self, id: &str, tool: extrude::Tool) -> Result<(), crate::regen::FeatureError> {
        self.apply_on(id, tool, None)
    }

    /// [`Brep::apply`] for a tool sketched on the face `face`. When another lump is an exact copy of the lump that holds the face
    /// (a converted part carries its original solid on top of the body its history builds), a boolean with the whole body cannot
    /// tell the two apart and fails or answers wrongly, so the tool is applied to the lump of the face alone and the other lumps
    /// are put back unchanged, as a blend does. Without such a copy nothing changes: the tool meets every lump it reaches.
    fn apply_on(&mut self, id: &str, tool: extrude::Tool, face: Option<&str>) -> Result<(), crate::regen::FeatureError> {
        let scoped = match face {
            Some(face) if matches!(tool.combine, extrude::Combine::Add | extrude::Combine::Cut) && self.has_twin_lump(face) => {
                let (tb, c) = (&tool.body, tool.combine);
                blends::on_lump_of_face(self, face, |br| br.combine(tb, c, true))
            }
            _ => None,
        };
        // named bodies that touch (the two halves of a `split`) would be welded into one lump by a boolean with the whole
        // body: a cut meets each of them on its own, and the whole-body boolean stays the fallback (bodies that touch are
        // cut one by one by `combine` itself, which keeps their order and names)
        let each = if scoped.is_none() && tool.combine == extrude::Combine::Cut && self.body.as_ref().is_some_and(|b| bodies::any_named(b) && b.lump_ids().count() > 1 && !lumps_touch(b)) {
            let before = self.body.clone();
            match self.per_body(&tool, face) {
                Some(Ok(())) => Some(Ok(())),
                _ => {
                    self.body = before;
                    None
                }
            }
        } else {
            None
        };
        let mut r = match (scoped, each) {
            (Some(r), _) => r,
            (None, Some(r)) => r,
            (None, None) => self.combine(&tool.body, tool.combine, true),
        };
        // the boolean with the whole body failed, and the part has several bodies: aim the tool at the bodies one at a time
        if r.is_err() && matches!(tool.combine, extrude::Combine::Add | extrude::Combine::Cut) {
            if let Some(fixed) = self.per_body(&tool, face) {
                r = fixed;
            }
        }
        // GUESS: the tool is remembered even when the combine fails.
        self.tools.push((id.to_string(), std::rc::Rc::new(tool)));
        r
    }
}

/// Feature warning: a cut that removes nothing (kernel.strings).
pub const CUT_NO_EFFECT: &str = "cutNoEffect";
/// Warning: an add whose shape lies wholly inside the body; the body is unchanged.
pub const ADD_NO_EFFECT: &str = "addNoEffect";
/// Warning: an intersect whose tool encloses the body (or the target); the body is unchanged.
pub const INTERSECT_NO_EFFECT: &str = "intersectNoEffect";
/// An add or intersect measured before its boolean ([`Brep::no_effect_probe`]): the operation, the body's volume and the
/// tool's. When the body's volume after is the same, the warning says the feature changed nothing.
#[derive(Clone, Copy)]
struct NoEffectProbe {
    combine: extrude::Combine,
    v0: f64,
    vt: f64,
}

impl NoEffectProbe {
    /// The body's volume after the boolean is the one before, to 1e-9 of the body (an intersect) or of the larger of the body
    /// and the tool (an add, whose tool may be the larger).
    fn unchanged(&self, v1: f64) -> bool {
        let scale = if self.combine == extrude::Combine::Add { self.v0.abs().max(self.vt) } else { self.v0.abs() };
        (v1 - self.v0).abs() <= 1e-9 * scale
    }

    /// `addNoEffect` (the tool lies wholly inside the body) or `intersectNoEffect` (the tool encloses the body).
    fn warning(&self) -> crate::regen::FeatureError {
        let vt = self.vt;
        match self.combine {
            extrude::Combine::Intersect => crate::regen::FeatureError::new(INTERSECT_NO_EFFECT)
                .with("detail", Json::Str("the shape encloses the body, so the intersect keeps all of it and the body did not change".into()))
                .with("hint", Json::Str("make the shape smaller than the body where it should trim it, or drop the intersect".into())),
            _ => crate::regen::FeatureError::new(ADD_NO_EFFECT)
                // a shape larger than the body cannot lie inside it: the boolean merged a difference below its tolerance
                .with("detail", Json::Str(if vt > self.v0.abs() * (1.0 + 1e-9) {
                    format!("the added shape ({vt:.6} mm3) is larger than the body ({:.6} mm3), yet the join left the volume unchanged: they differ by less than the boolean's tolerance keeps", self.v0)
                } else {
                    format!("the added shape ({vt:.6} mm3) lies wholly inside the body, so the body did not change")
                }))
                .with("hint", Json::Str("flip the direction so the shape runs out of the body, move the profile, or use cut or intersect".into())),
        }
    }
}

/// `intersectNoOverlap {detail, hint}`: an `op: "intersect"` whose tool shares no volume with the body (or with any body its
/// `target` names): the result would be empty, so the feature is refused and the body stays as it was.
pub const INTERSECT_NO_OVERLAP: &str = "intersectNoOverlap";
/// `cutRemovedBody {detail, hint}`: a cut whose result holds no solid (the tool took the whole body); the body stays as it was.
pub const CUT_REMOVED_BODY: &str = "cutRemovedBody";

/// `booleanGapClosed {added, gap?, detail, hint}`: a join whose result holds more material than its two operands together. The
/// welding of the boolean treats faces closer than its tolerance band (up to 1e-4 mm on its fallback ladder) as touching,
/// so a join of bodies 1e-5 apart (or a plug 1e-5 smaller than its hole) fills the gap. The body is kept, with this note.
pub const BOOLEAN_GAP_CLOSED: &str = "booleanGapClosed";

fn gap_closed_warning(added: f64, gap: Option<f64>) -> crate::regen::FeatureError {
    let between = match gap {
        Some(g) => format!("the bodies were {g:.1e} mm apart"),
        None => "the bodies' faces came within the model's tolerance band of each other without touching".into(),
    };
    let mut w = crate::regen::FeatureError::new(BOOLEAN_GAP_CLOSED).with("added", Json::Num(added));
    if let Some(g) = gap {
        w = w.with("gap", Json::Num(g));
    }
    w.with("detail", Json::Str(format!("joined across a gap: {between}, and the join filled it with {added:.2e} mm3 of material")))
        .with("hint", Json::Str("to keep them separate, move them more than 0.001 mm apart; to join them, overlap them by more than 0.001 mm".into()))
}

/// Material a join added beyond its operands: `v(result) - v(a) - v(b)`, when that is more than 1e-8 of the operands (the
/// face integrals of analytic faces are good to far better; the check is skipped for free-form faces and large bodies,
/// whose integrals are not). With the gap between the operands' boxes, when they are apart. Independent of how the
/// boolean was built: a union can never hold more than both operands.
fn join_added(a: &ck_topo::body::Body, b: &ck_topo::body::Body, r: &ck_topo::body::Body) -> Option<(f64, Option<f64>)> {
    use ck_geom::surface::Surface;
    let analytic = |x: &ck_topo::body::Body| x.face_ids().all(|f| matches!(x.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. }));
    if a.num_faces() + b.num_faces() > 400 || !analytic(a) || !analytic(b) || !analytic(r) {
        return None;
    }
    let (va, vb, vr) = (ck_topo::mass::body_volume(a), ck_topo::mass::body_volume(b), ck_topo::mass::body_volume(r));
    if !(va > 0.0 && vb > 0.0 && vr.is_finite()) {
        return None;
    }
    let added = vr - va - vb;
    if added <= 1e-8 * (va + vb) {
        return None;
    }
    let ((alo, ahi), (blo, bhi)) = (body_box(a), body_box(b));
    let gap = [blo.x - ahi.x, alo.x - bhi.x, blo.y - ahi.y, alo.y - bhi.y, blo.z - ahi.z, alo.z - bhi.z].into_iter().fold(f64::NEG_INFINITY, f64::max);
    Some((added, (gap > 0.0).then_some(gap)))
}

/// The boolean of two solids of revolution about one axis done on their meridian profiles
/// ([`ck_ops::boolean::coaxial`]), for the cases the general boolean refused, left empty or put outside its volume
/// bounds; checked there independently of the construction. Faces split by it are numbered `~k` as the boolean's are.
fn coaxial_fallback(b: &ck_topo::body::Body, tool: &ck_topo::body::Body, op: ck_ops::boolean::Op) -> Option<ck_topo::body::Body> {
    let mut nb = match ck_ops::boolean::coaxial::coaxial_why(b, tool, op, TOL) {
        Ok(nb) => nb,
        Err(why) => {
            if std::env::var_os("CK_COAXIAL_DEBUG").is_some() {
                eprintln!("coaxial fallback: {why}");
            }
            return None;
        }
    };
    renumber_duplicates(&mut nb);
    Some(nb)
}

/// `cutRemovedBody` for a cut of `tool` that left nothing of `b`. When the body's box reaches out of the tool's box by a
/// tolerance-sized amount only (a cut that stops 1e-7 short of the far face), the material the cut would leave is a layer
/// thinner than the tolerance, which no solid can hold: the error says so, with the thickness, rather than claiming the
/// tool covers the part.
pub(crate) fn removed_body_error(b: &ck_topo::body::Body, tool: &ck_topo::body::Body) -> crate::regen::FeatureError {
    let ((blo, bhi), (tlo, thi)) = (body_box(b), body_box(tool));
    let left = [tlo.x - blo.x, bhi.x - thi.x, tlo.y - blo.y, bhi.y - thi.y, tlo.z - blo.z, bhi.z - thi.z].into_iter().fold(0.0f64, f64::max);
    let fe = crate::regen::FeatureError::new(CUT_REMOVED_BODY);
    if left > 1e-12 * (1.0 + (bhi - blo).len()) && left <= 100.0 * TOL {
        return fe
            .with("detail", Json::Str(if left <= TOL * (1.0 + 1e-6) {
                format!("the cut would leave only a layer about {left:.1e} mm thick, below the model's tolerance ({TOL:.0e} mm), so nothing solid is left")
            } else {
                format!("the cut would leave only a layer about {left:.1e} mm thick, too thin for the boolean to keep as a solid, so nothing solid is left")
            }))
            .with("hint", Json::Str("stop the cut at least 0.001 mm short of the far face to keep a thin wall, or cut right through to remove the body".into()));
    }
    fe.with("detail", Json::Str("the cut removes the whole body: nothing solid is left".into()))
        .with("hint", Json::Str("make the cut smaller than the part (a countersink or counterbore head narrower than the part, a cut that leaves some material)".into()))
}

/// A cut of a solid body that leaves no faces, or only a sliver of zero volume. Surface bodies (no volume to begin with)
/// and bodies with material left never match.
/// `cutNoEffect` for a cut of `tool` that removes nothing from `b`: a tool whose box enters the body's by no more than a few
/// tolerances only grazes it (solidcore #1382: a plane 5e-7 below the pole of a unit sphere), which the error says.
fn no_effect_error(b: &ck_topo::body::Body, tool: &ck_topo::body::Body, tol: f64) -> crate::regen::FeatureError {
    let mut fe = crate::regen::FeatureError::new(CUT_NO_EFFECT);
    if let Some(depth) = graze_depth(b, tool, tol) {
        fe = fe
            .with("detail", Json::Str(format!("the tool only grazes the body: it reaches {depth:.2e} mm into it, below the model's tolerance, so the boolean merges it away and it removes nothing")))
            .with("hint", Json::Str("make the cut deeper than 0.001 mm, or move the tool away from the face".into()));
    }
    fe
}

/// The box of `tool` holds the box of `b`: a hollow tool round the body that removes nothing is a valid no-op.
fn envelops(b: &ck_topo::body::Body, tool: &ck_topo::body::Body) -> bool {
    let (blo, bhi) = body_box(b);
    let (tlo, thi) = body_box(tool);
    let eps = 1e-6 * (1.0 + (thi - tlo).len());
    blo.x >= tlo.x - eps && bhi.x <= thi.x + eps && blo.y >= tlo.y - eps && bhi.y <= thi.y + eps && blo.z >= tlo.z - eps && bhi.z <= thi.z + eps
}

/// The box of `tool` meets the box of exactly one lump of `b`.
fn tool_reaches_one_lump(b: &ck_topo::body::Body, tool: &ck_topo::body::Body) -> bool {
    let (tlo, thi) = body_box(tool);
    let t = TOL;
    let hit = |l| {
        let (lo, hi) = b.bbox_of_faces(&ck_topo::mass::lump_faces(b, l));
        !(lo.x > thi.x + t || tlo.x > hi.x + t || lo.y > thi.y + t || tlo.y > hi.y + t || lo.z > thi.z + t || tlo.z > hi.z + t)
    };
    b.lump_ids().filter(|&l| hit(l)).count() == 1
}

/// A body of several lumps of which two touch or overlap (their boxes come within the tolerance of each other).
fn lumps_touch(b: &ck_topo::body::Body) -> bool {
    if b.num_lumps() < 2 {
        return false;
    }
    let boxes: Vec<_> = b.lump_ids().map(|l| b.bbox_of_faces(&ck_topo::mass::lump_faces(b, l))).collect();
    let t = TOL;
    (0..boxes.len()).any(|i| {
        (i + 1..boxes.len()).any(|j| {
            let ((alo, ahi), (blo, bhi)) = (boxes[i], boxes[j]);
            !(alo.x > bhi.x + t || blo.x > ahi.x + t || alo.y > bhi.y + t || blo.y > ahi.y + t || alo.z > bhi.z + t || blo.z > ahi.z + t)
        })
    })
}

fn cut_left_nothing(before: &ck_topo::body::Body, after: &ck_topo::body::Body) -> bool {
    if after.num_faces() == 0 {
        return before.num_faces() > 0;
    }
    if after.num_faces() > 12 {
        return false;
    }
    let v0 = ck_topo::mass::body_volume(before);
    // (a cap a ten-thousandth high on a ball of radius 5 is 3e-10 of it and is material: only the noise of the integral,
    // well below a millionth of a millionth, is nothing)
    v0 > 0.0 && ck_topo::mass::body_volume(after).abs() <= 1e-13 * v0
}

/// Not in kernel.strings: a boolean whose closed, valid result lies outside
/// the volume (or box) bounds its operands allow, see `ck_ops::boolean::sanity`.
/// The body is left as it was before the feature. Params: `what`
/// (`volume` / `box`), `expected_min`, `expected_max`, `got`.
pub const BOOLEAN_VOLUME_MISMATCH: &str = "booleanVolumeMismatch";

pub(crate) fn volume_mismatch(m: &ck_ops::boolean::sanity::VolumeMismatch) -> crate::regen::FeatureError {
    use ck_json::Json;
    crate::regen::FeatureError::new(BOOLEAN_VOLUME_MISMATCH)
        .with("what", Json::Str(m.what.to_string()))
        .with("expected_min", Json::Num(m.expected_min))
        .with("expected_max", Json::Num(m.expected_max))
        .with("got", Json::Num(m.got))
        .with(
            "hint",
            Json::Str(
                "the boolean closed into a valid body whose volume is impossible for these operands, so material was dropped or added; the body was left as before this feature. A circle or edge of the tool lying exactly on the other solid's wall (tangent or coincident) is the usual cause: nudge the tool by 0.01, change the feature order, or split the tool".to_string(),
            ),
        )
}

/// [`volume_mismatch`] for an add or cut with a `target`: the whole part after it lies outside the window the part before
/// and the tool allow (`ck_ops::boolean::sanity::check_result`). Same params, with a `detail` the registry matches and a hint
/// that fits a targeted edit (the target or the tool placement, not a nudge of a tangent face).
pub(crate) fn volume_mismatch_targeted(m: &ck_ops::boolean::sanity::VolumeMismatch) -> crate::regen::FeatureError {
    use ck_json::Json;
    let mut e = volume_mismatch(m);
    e.params.retain(|(k, _)| k != "hint");
    e.with(
        "detail",
        Json::Str("a targeted add or cut gave a part whose volume lies outside the window the part before it and the tool allow; the feature was not applied and the body is unchanged".into()),
    )
    .with(
        "hint",
        Json::Str("check that target names the body or face meant and that the tool sits where it should; the check is independent of how the result was built, so a nudge of the tool rarely helps here".into()),
    )
}

/// Chord-height of the stand-in edge polylines relative to the body
/// diagonal (ck-topo README: oracle counts fit ≈ 3.74e-4 × diagonal).
pub const EDGE_SAG: f64 = 3.74e-4;

/// Bounds of vertices, edges and a uv grid over each face's pcurve box
/// (ck-topo's `bbox` only sees edges, which misses e.g. a revolved sphere).
/// How far the box of `tool` enters the box of `body` along the axis where they overlap least, when that is positive and no more
/// than 10 tolerances (at least 1e-9 of the body's size); `None` for a tool that is clear of the body's box or goes deeper.
fn graze_depth(body: &ck_topo::body::Body, tool: &ck_topo::body::Body, tol: f64) -> Option<f64> {
    let ((blo, bhi), (tlo, thi)) = (body_box(body), body_box(tool));
    let overlap = |a0: f64, a1: f64, b0: f64, b1: f64| a1.min(b1) - a0.max(b0);
    let o = [overlap(blo.x, bhi.x, tlo.x, thi.x), overlap(blo.y, bhi.y, tlo.y, thi.y), overlap(blo.z, bhi.z, tlo.z, thi.z)];
    let least = o.iter().cloned().fold(f64::INFINITY, f64::min);
    let limit = 10.0 * tol.max(1e-9 * (bhi - blo).len());
    // (a relative hair over the limit: 1e-5 deep at the origin and 1 km out must read the same)
    (least > 0.0 && least <= limit * (1.0 + 1e-6)).then_some(least)
}

/// Joins the pieces of one ellipse or circle that a boolean left as several edges between the same two faces, at vertices
/// where nothing else meets (only the two pieces end there), for edges that bound one of `faces`. A plane cutting a straight
/// extrusion of a circle leaves its rim as three arcs of one ellipse (split at the seam, at the ellipse's own start and at
/// one more point); a fillet picked on that rim then rounded only the piece under the pick, as an open run that stops at a
/// smooth joint. Joined, the rim is one edge (closed where the cylinder's seam meets it), as on a flat end. The pcurves of
/// the joined edge are refitted. Returns how many joints were removed.
fn join_rim_pieces(b: &mut ck_topo::body::Body, faces: &[ck_topo::body::FaceId]) -> usize {
    use ck_geom::curve::Curve;
    use ck_topo::body::{EdgeId, VertexId};
    let same_conic = |x: &Curve, y: &Curve| -> bool {
        let fr_eq = |a: &ck_core::linalg::Frame, c: &ck_core::linalg::Frame, s: f64| {
            a.o.dist(c.o) <= 1e-9 * s && a.x.dist(c.x) <= 1e-12 && a.y.dist(c.y) <= 1e-12 && a.z.dist(c.z) <= 1e-12
        };
        match (x, y) {
            (Curve::Ellipse { frame: f1, a: a1, b: b1 }, Curve::Ellipse { frame: f2, a: a2, b: b2 }) => {
                let s = 1.0 + a1.abs() + f1.o.len();
                fr_eq(f1, f2, s) && (a1 - a2).abs() <= 1e-12 * s && (b1 - b2).abs() <= 1e-12 * s
            }
            (Curve::Circle { frame: f1, r: r1 }, Curve::Circle { frame: f2, r: r2 }) => {
                let s = 1.0 + r1.abs() + f1.o.len();
                fr_eq(f1, f2, s) && (r1 - r2).abs() <= 1e-12 * s
            }
            _ => false,
        }
    };
    let tau = std::f64::consts::TAU;
    let mut joined = 0;
    'outer: loop {
        let edges: Vec<EdgeId> = b.edge_ids().collect();
        // edges at each vertex (a closed edge counts twice)
        let at = |b: &ck_topo::body::Body, v: VertexId| -> Vec<EdgeId> {
            let mut out = vec![];
            for &e in &edges {
                let ed = b.edge(e);
                if !ed.alive {
                    continue;
                }
                if ed.v0 == v {
                    out.push(e);
                }
                if ed.v1 == v {
                    out.push(e);
                }
            }
            out
        };
        for &e1 in &edges {
            let ed1 = b.edge(e1).clone();
            if !ed1.alive || ed1.v0 == ed1.v1 || !matches!(ed1.curve, Curve::Ellipse { .. } | Curve::Circle { .. }) || ed1.tol > 0.0 {
                continue;
            }
            let mut fs1 = b.edge_faces(e1);
            if fs1.len() != 2 || b.edge_coedges(e1).len() != 2 || !fs1.iter().any(|f| faces.contains(f)) {
                continue;
            }
            fs1.sort();
            let v = ed1.v1;
            let here = at(b, v);
            if here.len() != 2 {
                continue;
            }
            let Some(&e2) = here.iter().find(|&&x| x != e1) else { continue };
            let ed2 = b.edge(e2).clone();
            // e2 must start at v and run on along the same curve, between the same faces
            if ed2.v0 != v || ed2.v1 == v || ed2.tol > 0.0 || !same_conic(&ed1.curve, &ed2.curve) || b.edge_coedges(e2).len() != 2 {
                continue;
            }
            let mut fs2 = b.edge_faces(e2);
            fs2.sort();
            if fs1 != fs2 {
                continue;
            }
            let shift = ((ed1.t1 - ed2.t0) / tau).round() * tau;
            let (t0, t1) = (ed1.t0, ed2.t1 + shift);
            let scale = 1.0 + b.vertex(v).p.len();
            if (ed2.t0 + shift - ed1.t1).abs() > 1e-9 || ed1.curve.eval(ed1.t1).dist(b.vertex(v).p) > 1e-7 * scale || t1 - t0 > tau + 1e-9 {
                continue;
            }
            // the two coedges of each face must run the same way (one after the other in the loop)
            let c1 = b.edge_coedges(e1);
            let c2 = b.edge_coedges(e2);
            let mut pairs = vec![];
            for &a in &c1 {
                let f = b.coedge_face(a);
                if let Some(&bb) = c2.iter().find(|&&x| b.coedge_face(x) == f && b.coedge(x).lp == b.coedge(a).lp && b.coedge(x).rev == b.coedge(a).rev) {
                    pairs.push((a, bb));
                }
            }
            if pairs.len() != 2 {
                continue;
            }
            // the first piece's start in uv, per face: the joined pcurve starts there (a periodic face's seam)
            let starts: Vec<ck_geom::Vec2> = pairs.iter().map(|&(a, _)| b.coedge_uv(a, ed1.t0, None)).collect();
            {
                let e = &mut b.edges[e1.idx()];
                e.t0 = t0;
                e.t1 = t1;
                e.v1 = ed2.v1;
            }
            for (k, &(a, bb)) in pairs.iter().enumerate() {
                let lp = b.coedge(a).lp;
                b.loops[lp.idx()].coedges.retain(|&x| x != bb);
                b.coedges[bb.idx()].alive = false;
                let f = b.coedge_face(a);
                let surf = b.face(f).surface.clone();
                let pc = ck_geom::pcurve::pcurve_of(&surf, &ed1.curve, t0, t1, TOL).ok().map(|pc| {
                    // shift by whole periods onto the old start (the seam side the loop expects)
                    let s = pc.eval(t0);
                    let (pu, pv) = surf.periods();
                    let du = pu.map_or(0.0, |p| ((starts[k].x - s.x) / p).round() * p);
                    let dv = pv.map_or(0.0, |p| ((starts[k].y - s.y) / p).round() * p);
                    let d = ck_geom::Vec2::new(du, dv);
                    use ck_geom::curve2::Curve2;
                    match pc {
                        Curve2::Line { o, d: dd } => Curve2::Line { o: o + d, d: dd },
                        Curve2::Circle { c, x, r, ccw } => Curve2::Circle { c: c + d, x, r, ccw },
                        Curve2::Ellipse { c, x, a, b, ccw } => Curve2::Ellipse { c: c + d, x, a, b, ccw },
                        Curve2::BSpline(mut bs) => {
                            for p in bs.ctrl.iter_mut() {
                                *p = *p + d;
                            }
                            Curve2::BSpline(bs)
                        }
                    }
                });
                b.coedges[a.idx()].pcurve = pc;
            }
            b.edges[e2.idx()].alive = false;
            b.edges[e1.idx()].coedges.retain(|&x| b.coedges[x.idx()].alive);
            b.vertices[v.idx()].alive = false;
            joined += 1;
            continue 'outer;
        }
        break;
    }
    joined
}

pub fn body_box(b: &ck_topo::body::Body) -> (ck_core::linalg::Vec3, ck_core::linalg::Vec3) {
    use ck_core::linalg::Vec3;
    use ck_geom::Vec2;
    thread_local! {
        /// Per curved face: the box of its 33 x 33 surface grid over the uv extent of its trim (`None`: no finite extent).
        /// A pure function of the face's surface and trim (see `ck_topo::facekey`), so the faces an edit leaves alone are lookups.
        static MEMO: std::cell::RefCell<ck_core::memo::Memo<Option<(Vec3, Vec3)>>> = std::cell::RefCell::new(ck_core::memo::Memo::new(1 << 22));
    }
    let (mut lo, mut hi) = b.bbox();
    for f in b.face_ids() {
        let face = b.face(f);
        if matches!(face.surface, ck_geom::surface::Surface::Plane { .. }) {
            continue;
        }
        let mut key = Vec::with_capacity(256);
        ck_topo::facekey::push_face_trim(b, f, &mut key);
        let fb = ck_core::memo::cached(&MEMO, key, || {
            let (mut a, mut z) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
            for &l in &face.loops {
                for &c in &b.lp(l).coedges {
                    let (t0, t1) = b.coedge_params(c);
                    for k in 0..=8 {
                        let uv = b.coedge_uv(c, t0 + (t1 - t0) * k as f64 / 8.0, None);
                        a = Vec2::new(a.x.min(uv.x), a.y.min(uv.y));
                        z = Vec2::new(z.x.max(uv.x), z.y.max(uv.y));
                    }
                }
            }
            if !(a.x.is_finite() && z.x.is_finite()) {
                return None;
            }
            let n = 32;
            let us: Vec<f64> = (0..=n).map(|i| a.x + (z.x - a.x) * i as f64 / n as f64).collect();
            let vs: Vec<f64> = (0..=n).map(|j| a.y + (z.y - a.y) * j as f64 / n as f64).collect();
            let inf = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let (mut flo, mut fhi) = (inf, -inf);
            for p in face.surface.eval_grid(&us, &vs) {
                flo = flo.min(p);
                fhi = fhi.max(p);
            }
            Some((flo, fhi))
        });
        if let Some((flo, fhi)) = fb {
            lo = lo.min(flo);
            hi = hi.max(fhi);
        }
    }
    // Oracle (drafted box): the wire box is the union of the exact bounds
    // and the f32 display-mesh positions, e.g. min.z = f32(-20.87488663516974)
    // = -20.874887466430664 while min.x keeps the exact f64.
    let f = |x: f64| x as f32 as f64;
    let r = |p: ck_core::linalg::Vec3| ck_core::linalg::Vec3::new(f(p.x), f(p.y), f(p.z));
    (lo.min(r(lo)), hi.max(r(hi)))
}

/// `body.faces[]`: ck-topo's export with the planar `normal` re-normalised
/// the kernel's way (`sqrt(z² + (x² + y²))`, times `1/len`). Pinned by a
/// component pattern probe: a copy rotated 120° about x has frame z
/// `(0, −0.4999999999999999, 0.8660254037844389)` (dumped) and wire normal
/// `(0, 0.4999999999999998, −0.8660254037844387)` (sense flipped).
/// GUESS: applied only to `renorm` faces (assembly components, whose frames
/// went through the kernel's frame transform) - ck-topo's own frames already
/// print like the oracle (revolved cone cap) and would change.
pub fn faces_json(b: &ck_topo::body::Body, renorm: &dyn Fn(ck_topo::body::FaceId) -> bool) -> Json {
    let mut j = b.faces_json();
    if let Json::Arr(fs) = &mut j {
        for (f, o) in b.face_ids().zip(fs.iter_mut()) {
            if !renorm(f) {
                continue;
            }
            let Json::Obj(kv) = o else { continue };
            if let Some(slot) = kv.iter_mut().find(|(k, _)| k == "normal") {
                // pinned: the kernel prints normalize(x × y) of the frame
                let n = match &b.face(f).surface {
                    ck_geom::surface::Surface::Plane { frame } => mate::plane_normal(frame, b.face(f).sense),
                    _ => mate::knorm(b.planar_normal(f)),
                };
                slot.1 = Json::Arr(vec![Json::Num(n.x), Json::Num(n.y), Json::Num(n.z)]);
            }
        }
    }
    j
}

/// Kernel re-normalisation of a wire vector (see [`faces_json`]).
pub fn renorm(n: ck_core::linalg::Vec3) -> Option<Json> {
    let l = (n.z * n.z + (n.x * n.x + n.y * n.y)).sqrt();
    if !(l > 1e-300 && l.is_finite()) {
        return None;
    }
    let i = 1.0 / l;
    Some(Json::Arr(vec![Json::Num(n.x * i), Json::Num(n.y * i), Json::Num(n.z * i)]))
}

/// Re-normalise `circle.n` of the wire edges selected by `pick` (same rule
/// as the face normals: component pattern probe, circle normal
/// `(0, −0.4999999999999998, 0.8660254037844387)` on the oracle wire).
pub fn renorm_edges(b: &ck_topo::body::Body, edges: &mut Json, pick: &dyn Fn(ck_topo::body::EdgeId) -> bool) {
    let Json::Arr(es) = edges else { return };
    for (e, o) in b.wire_edges().into_iter().zip(es.iter_mut()) {
        if !pick(e) {
            continue;
        }
        let ck_geom::curve::Curve::Circle { frame, .. } = &b.edge(e).curve else { continue };
        let n = mate::plane_normal(frame, true);
        if let Json::Obj(kv) = o {
            if let Some((_, Json::Obj(c))) = kv.iter_mut().find(|(k, _)| k == "circle") {
                if let Some(slot) = c.iter_mut().find(|(k, _)| k == "n") {
                    slot.1 = Json::Arr(vec![Json::Num(n.x), Json::Num(n.y), Json::Num(n.z)]);
                }
            }
        }
    }
}

/// The geometry part of the wire `body`: `box`, `faces`, `edges` (in that
/// key order; the server appends `silhouette` and `mesh`). Edge `pts` use
/// ck-topo's `sample_edge` stand-in until ck-tess provides its own.
pub fn body_wire(b: &ck_topo::body::Body) -> Vec<(String, Json)> {
    body_wire_with(b, &|_| false)
}

/// [`body_wire`] with the faces whose normals are re-normalised.
pub fn body_wire_with(b: &ck_topo::body::Body, renorm: &dyn Fn(ck_topo::body::FaceId) -> bool) -> Vec<(String, Json)> {
    let (lo, hi) = body_box(b);
    let v = |p: ck_core::linalg::Vec3| Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)]);
    // GUESS: the oracle box comes from the display mesh (curved bodies show
    // f32 mesh coordinates); exact bounds match it for planar bodies.
    let bx = Json::Obj(vec![("min".into(), v(lo)), ("max".into(), v(hi))]);
    let tol = EDGE_SAG * lo.dist(hi);
    vec![
        ("box".into(), bx),
        ("faces".into(), faces_json(b, renorm)),
        ("edges".into(), b.edges_json(&|b, e| b.sample_edge(e, tol))),
    ]
}

impl crate::regen::FeatureExec for Brep {
    fn prepare(&mut self, state: &crate::regen::RegenState, features: &[&crate::Feature]) {
        Brep::prepare(self, state, features)
    }
    fn face_frame(&mut self, _state: &crate::regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        crate::refs::face_frame(self.body.as_ref()?, face)
    }
    fn face_connector_frame(&mut self, _state: &crate::regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        crate::refs::face_connector_frame(self.body.as_ref()?, face)
    }
    fn face_count(&self) -> Option<usize> {
        self.body.as_ref().map(|b| b.num_faces())
    }
    fn save(&self, prev: Option<&BrepSnap>) -> Option<BrepSnap> {
        Some(Brep::save(self, prev))
    }
    fn snap_bytes(&self) -> Option<usize> {
        Some(Brep::snap_bytes(self))
    }
    fn load(&mut self, snap: &BrepSnap) {
        Brep::load(self, snap)
    }
    fn edge_line(&mut self, _state: &crate::regen::RegenState, faces: &[String], at: Option<[f64; 3]>) -> Option<(ck_core::linalg::Vec3, ck_core::linalg::Vec3)> {
        use ck_core::linalg::Vec3;
        let b = self.body.as_ref()?;
        let at = at.map(|a| Vec3::new(a[0], a[1], a[2])).unwrap_or(Vec3::ZERO);
        let e = ck_ops::blend::build::find_edge(b, faces.first()?, faces.get(1)?, at)?;
        let ed = b.edge(e);
        match &ed.curve {
            // origin = the edge's start point (oracle-pinned)
            ck_geom::curve::Curve::Line { o, d } => Some((*o + *d * (b.vertex(ed.v0).p - *o).dot(*d), *d)),
            _ => None,
        }
    }
    fn edge_seg(&mut self, _state: &crate::regen::RegenState, faces: &[String], at: Option<ck_core::linalg::Vec3>) -> Option<ck_ops::sweep::PathSeg> {
        use ck_ops::sweep::PathSeg;
        let b = self.body.as_ref()?;
        let e = ck_ops::blend::build::find_edge(b, faces.first()?, faces.get(1)?, at.unwrap_or(ck_core::linalg::Vec3::ZERO))?;
        let ed = b.edge(e);
        match &ed.curve {
            ck_geom::curve::Curve::Line { .. } => Some(PathSeg::Line { a: b.vertex(ed.v0).p, b: b.vertex(ed.v1).p }),
            ck_geom::curve::Curve::Circle { frame, r } => Some(PathSeg::Arc { frame: *frame, r: *r, a0: ed.t0, a1: ed.t1 }),
            _ => None,
        }
    }
    fn vertex_point(&mut self, _state: &crate::regen::RegenState, faces: &[String], at: Option<ck_core::linalg::Vec3>) -> Option<ck_core::linalg::Vec3> {
        let b = self.body.as_ref()?;
        let ids: Vec<_> = faces.iter().map(|f| b.find_face(f)).collect::<Option<_>>()?;
        let at = at.unwrap_or(ck_core::linalg::Vec3::ZERO);
        let mut best: Option<(f64, ck_core::linalg::Vec3)> = None;
        // vertices that every named face touches
        let mut cands: Vec<ck_topo::body::VertexId> = vec![];
        for (i, f) in ids.iter().enumerate() {
            let mut vs = vec![];
            for e in b.face_edges(*f) {
                vs.push(b.edge(e).v0);
                vs.push(b.edge(e).v1);
            }
            if i == 0 {
                cands = vs;
            } else {
                cands.retain(|v| vs.contains(v));
            }
        }
        for v in cands {
            let p = b.vertex(v).p;
            let d = p.dist(at);
            if best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, p));
            }
        }
        best.map(|x| x.1)
    }
    fn face_surf(&mut self, _state: &crate::regen::RegenState, face: &str) -> Option<crate::regen::FaceSurf> {
        use crate::regen::FaceSurf;
        use ck_geom::surface::Surface;
        let b = self.body.as_ref()?;
        let f = b.find_face(face)?;
        Some(match &b.face(f).surface {
            Surface::Plane { frame } => FaceSurf::Plane(*frame),
            Surface::Cylinder { frame, r } => FaceSurf::Cylinder { o: frame.o, a: frame.z, r: *r, x: frame.x },
            Surface::Sphere { frame, r } => FaceSurf::Sphere { c: frame.o, r: *r, x: frame.x },
            _ => FaceSurf::Other,
        })
    }
    fn exec(&mut self, state: &mut crate::regen::RegenState, f: &crate::Feature) -> Result<(), crate::regen::FeatureError> {
        self.fuzz = if f.type_name == "editCurve" || f.type_name == "wrap" || f.type_name == "cellGrid" { 0.0 } else { crate::expr::eval_field(f.raw.get("tolerance"), &state.vars, 0.0).ok().filter(|t| t.is_finite() && *t > 0.0).unwrap_or(0.0) };
        self.auto_fuzz = crate::sketch::jtruthy(f.raw.get("autoFuzzy"));
        // a tilted tool against a free-form face (a hole along the local normal) often meets it in a degenerate way a bounded
        // perturbation (<= 1e-4 mm, reported as `booleanPerturbed`) resolves: on unless the feature says `retryPerturb: false`.
        // Only for a `hole`: `is_face_hole` reads the fields alone (a face and no sketch), which a thread and other features have
        // too; a modeled thread whose groove cannot be cut ran 16 perturbed copies of its boolean at each of its three helix
        // starts before it fell back to cosmetic (half an hour for an M3 groove of 40 turns)
        self.retry_perturb = match f.raw.get("retryPerturb") {
            Some(v) if !matches!(v, ck_json::Json::Null) => crate::sketch::jtruthy(Some(v)),
            _ => (f.type_name == "hole" && hole_face::is_face_hole(f)) || (f.type_name == "curvepattern" && f.raw.get_str("orientation") == Some("normal")),
        };
        self.fuzz_used = None;
        self.perturb_used = None;
        self.gap_closed = None;
        self.legacy_bodies = state.part.legacy_bodies();
        let prior = self.body.as_ref().map(bodies::named).unwrap_or_default();
        let central = self.central_before(state.validate, f);
        let n_components = self.asm.components.len();
        let n_ranges = (self.asm.face_ranges.len(), self.asm.edge_ranges.len());
        // an insert only appends: the arena lengths before it, to take a refused partial part off again
        let lens_before = (f.type_name == "insertPart").then(|| self.body.as_ref().map(|b| b.lens()));
        let verdict_before = (self.validated, self.owed);
        let r = self.exec_feature(state, f);
        let fillet = matches!(f.kind, FeatureKind::Fillet { .. });
        // an insert whose part failed to build but whose reached body was placed (`Brep::exec_insert`): its result is
        // named and judged as an insert that built, so the body's verdict stays the baseline of the next feature
        let placed_failed = matches!(&r, Err(e) if e.code == mate::INSERT_PART_ERRORS) && self.asm.components.len() > n_components;
        if r.is_ok() || placed_failed {
            self.keep_body_names(f, &prior);
        }
        if let (Some(hook), Some(b), true) = (self.corrupt_for_test, self.body.as_mut(), r.is_ok() || placed_failed) {
            hook(b);
        }
        let r = match r {
            Ok(()) => {
                let r = self.central_check(state, f, central);
                if r.is_err() && f.type_name == "insertPart" {
                    // an insert that built but that the check refuses (error mode): its body was put back, so its component
                    // and the face and edge ranges of the body it appended go too (no component without geometry)
                    self.take_off_insert(n_components, n_ranges);
                }
                r
            }
            Err(e) if placed_failed => {
                let n_warnings = state.result.warnings.len();
                let refused = self.central_check(state, f, central).is_err();
                let faulty = state.result.warnings[n_warnings.min(state.result.warnings.len())..].iter().any(|w| w.feature == f.id && (w.error.code == "resultInvalid" || w.error.code == "resultSuspect"));
                if refused || faulty {
                    // the placed part does not check clean in the assembly (the error mode refused it and put the body back,
                    // or the warn mode found a fault): it is taken off again, with no warning about a body that is not there
                    if !refused {
                        match lens_before.flatten() {
                            Some(n) => {
                                if let Some(b) = self.body.as_mut() {
                                    b.vertices.truncate(n[0]);
                                    b.edges.truncate(n[1]);
                                    b.coedges.truncate(n[2]);
                                    b.loops.truncate(n[3]);
                                    b.faces.truncate(n[4]);
                                    b.shells.truncate(n[5]);
                                    b.lumps.truncate(n[6]);
                                }
                            }
                            None => self.body = None,
                        }
                        state.result.warnings.truncate(n_warnings);
                    }
                    (self.validated, self.owed) = verdict_before;
                    self.take_off_insert(n_components, n_ranges);
                    let mut e = e;
                    e.params.retain(|(k, _)| k != "shownFaces");
                    Err(e
                        .with("notPlaced", Json::Str("what it builds is not a valid solid".into()))
                        .with("notPlacedDetail", Json::Str("it does not check clean in the assembly".into())))
                } else {
                    Err(e)
                }
            }
            e => e,
        };
        if let (Some(t), true) = (self.fuzz_used.take(), r.is_ok()) {
            let w = crate::regen::FeatureError::new("booleanFuzzy").with("tolerance", Json::Num(t));
            state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
        }
        if let (Some((added, gap)), true) = (self.gap_closed.take(), r.is_ok()) {
            state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: gap_closed_warning(added, gap) });
        }
        if let (Some(p), true) = (self.perturb_used.take(), r.is_ok()) {
            let w = crate::regen::FeatureError::new("booleanPerturbed")
                .with("dx", Json::Num(p.translation.x))
                .with("dy", Json::Num(p.translation.y))
                .with("dz", Json::Num(p.translation.z))
                .with("distance", Json::Num(p.distance_mm))
                .with("rotation", Json::Num(p.rotation_rad))
                .with("axis", Json::Arr(vec![Json::Num(p.axis.x), Json::Num(p.axis.y), Json::Num(p.axis.z)]))
                .with("attempt", Json::Num(p.attempt as f64))
                .with(
                    "detail",
                    Json::Str(format!(
                        "boolean succeeded after bounded tool perturbation (offset {:.3e} mm, rotation {:.3e} rad)",
                        p.distance_mm, p.rotation_rad
                    )),
                );
            state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
        }
        self.fuzz = 0.0;
        self.auto_fuzz = false;
        self.retry_perturb = false;
        // (any other feature ends the run of fillets: the body may no longer be the one they left)
        fillet_union::finish(self, fillet && r.is_ok());
        // a face reference that no longer resolves says which faces it may have become
        let r = match (r, self.body.as_ref()) {
            (Err(e), Some(body)) if e.code == crate::regen::codes::MISSING_REFERENCE => Err(hole_face::stale_name_hint(body, f, e)),
            (r, _) => r,
        };
        r
    }
}

impl Brep {
    /// Take an insert that is not placed off the assembly: the components and the appended-body ranges it added (an insert
    /// only appends, so they are the entries past the counts before it).
    fn take_off_insert(&mut self, n_components: usize, n_ranges: (usize, usize)) {
        self.asm.components.truncate(n_components);
        self.asm.face_ranges.truncate(n_ranges.0);
        self.asm.edge_ranges.truncate(n_ranges.1);
    }

    /// After a feature: the lumps it created with `op: newBody` get the feature's `body` name, and the names the
    /// lumps had before it follow their origin (see `bodies.rs`). Features that name lumps themselves (`combine`,
    /// `moveBody` with `copy`) have done so already.
    fn keep_body_names(&mut self, f: &crate::Feature, prior: &[bodies::Prior]) {
        let Some(b) = self.body.as_mut() else { return };
        if matches!(op(&f.raw), Op::NewBody) {
            if let Ok(Some(name)) = bodies::body_name(&f.raw) {
                bodies::stamp_origin(b, &f.id, &name);
            }
        }
        // a joining union (the default) names every lump of its result itself (and consumed tools must not get their names
        // back by origin)
        if matches!(f.type_name.as_str(), "combine" | "bodyBoolean") && combine::parse_with(&f.raw, self.legacy_bodies).is_ok_and(|s| s.op == combine::CombineOp::Union && s.join_disjoint) {
            return;
        }
        bodies::restore(b, prior, !self.legacy_bodies);
    }

    fn exec_feature(&mut self, state: &mut crate::regen::RegenState, f: &crate::Feature) -> Result<(), crate::regen::FeatureError> {
        bodies::check_feature(f)?;
        if matches!(op(&f.raw), Op::NewBody) && matches!(f.type_name.as_str(), "extrude" | "revolve" | "loft" | "sweep" | "sphere" | "box" | "torus" | "pipe" | "coil" | "boundingSolid" | "surfacePatch") {
            if let Some(name) = bodies::body_name(&f.raw)? {
                bodies::check_free(self.body.as_ref(), &name, &f.id, &[])?;
            }
        }
        let mut sheet_fallback = None;
        if sheet_features::plain_cut_is_sheet_cut(self, state, f) {
            // a cut the panel tree cannot take (a region with an island, a rebuild whose boolean fails) is still a plain cut of the solid:
            // the sheet cut leaves the body and the sheet model as they were when it fails, so the ordinary boolean runs on them
            match sheet_features::exec_sheet_cut(self, state, f) {
                Ok(()) => return Ok(()),
                Err(e) => sheet_fallback = Some(sheet_features::sheet_cut_fallback_warning(&e)),
            }
        }
        let tool = match &f.kind {
            FeatureKind::Extrude { end, .. } if *end == End::ToObject || has_start(f) => self.extrude_to_object(state, f)?,
            FeatureKind::Extrude { end: End::UpToNext, .. } if self.body.is_some() => {
                let t = extrude::exec_extrude(state, f, self.body.as_ref())?;
                self.up_to_next(t)?
            }
            FeatureKind::Extrude { end: End::UpToFace | End::OffsetFromFace | End::UpToPoint, .. } => self.extrude_to_reference(state, f)?,
            FeatureKind::Extrude { .. } => {
                let mut extras = extrude::EndExtras::default();
                let t = extrude::exec_extrude_ex(state, f, self.body.as_ref(), &mut extras)?;
                state.result.warnings.retain(|w| w.feature != f.id);
                for w in extras.warnings.into_iter().chain(sheet_fallback.take()) {
                    state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
                }
                t
            }
            FeatureKind::Revolve { .. } => extrude::exec_revolve(state, f, self.body.is_some())?,
            FeatureKind::Sphere { .. } => extrude::exec_sphere(state, f, self.body.is_some())?,
            FeatureKind::Box { .. } => extrude::exec_box(state, f, self.body.is_some())?,
            _ if f.type_name == "torus" => solids::exec_torus(state, f, self.body.is_some())?,
            _ if f.type_name == "surfacePatch" => match patch::exec_patch(self, state, f)? {
                Some(t) => t,
                None => return Ok(()),
            },
            _ if f.type_name == "subd" && subd::is_surface(f) => return subd::exec_subd_surface(self, state, f),
            _ if f.type_name == "subd" => subd::exec_subd(self, state, f)?,
            _ if f.type_name == "pipe" => solids::exec_pipe(self, state, f)?,
            _ if f.type_name == "coil" => solids::exec_coil(state, f, self.body.is_some())?,
            _ if f.type_name == "boundingSolid" => solids::exec_bounding_solid(self, state, f)?,
            _ if f.type_name == "dome" && dome::should_use_general_dome(self, f) => return dome::exec_dome(self, state, f),
            _ if f.type_name == "dome" => solids::exec_dome(self, state, f)?,
            FeatureKind::Mirror { .. } => return pattern::exec_mirror(self, state, f),
            FeatureKind::CPattern { seeds, bodies, .. } if seeds.is_empty() && !bodies.is_empty() && !self.asm.components.is_empty() => {
                return self.exec_component_pattern(state, f)
            }
            FeatureKind::LPattern { .. } | FeatureKind::CPattern { .. } => return pattern::exec_pattern(self, state, f),
            _ if f.type_name == "curvepattern" => return pattern::exec_pattern(self, state, f),
            FeatureKind::Fillet { .. } => {
                return fillet_union::exec(self, state, f, |br, state, g| {
                    let FeatureKind::Fillet { edges, .. } = &g.kind else { return blends::exec_fillet(br, state, g) };
                    blends::on_lump_of_picks(br, edges, |br| blends::exec_fillet(br, state, g))
                })
            }
            FeatureKind::Chamfer { edges, .. } => return blends::on_lump_of_picks(self, edges, |br| blends::exec_chamfer(br, state, f)),
            FeatureKind::Shell { .. } => return shell::exec_shell(self, state, f),
            FeatureKind::InsertPart { .. } => return self.exec_insert(state, f),
            FeatureKind::Hole { .. } => return hole::exec_hole(self, state, f),
            FeatureKind::Sweep { .. } => sweep::exec_sweep(self, state, f)?,
            FeatureKind::Helix { .. } => return sweep::exec_helix(self, state, f),
            FeatureKind::Mate { .. } => return mate::exec_mate(self, state, f),
            _ if surfaces::handles(f) => return surfaces::dispatch(self, state, f),
            FeatureKind::Rib { .. } => return rib::exec_rib(self, state, f),
            FeatureKind::Lip { .. } => return lip::exec_lip(self, state, f),
            FeatureKind::Draft { .. } => return draft::exec_draft(self, state, f),
            FeatureKind::Loft { .. } => return loft::exec_loft(self, state, f),
            _ if f.type_name == "importStep" => return import_step::exec_import_step(self, state, f),
            _ if f.type_name == "importBody" => return import_body::exec_import_body(self, state, f),
            _ if f.type_name == "meshToSolid" => return mesh_solid::exec_mesh_solid(self, state, f),
            _ if f.type_name == "repairPart" => return repair_part::exec_repair_part(self, state, f),
            _ if f.type_name == "cellGrid" => return cell_grid::exec_cell_grid(self, state, f),
            _ if f.type_name == "knurlBand" => return knurl_band::exec_knurl_band(self, state, f),
            _ if f.type_name == "wrap" => return wrap::exec_wrap(self, state, f),
            _ if f.type_name == "frame" => return frame::exec_frame(self, state, f),
            _ if f.type_name == "sheetRules" => return sheet_features::exec_sheet_rules(self, state, f),
            _ if f.type_name == "baseFlange" => return sheet_features::exec_base_flange(self, state, f),
            _ if f.type_name == "edgeFlange" => return sheet_features::exec_edge_flange(self, state, f),
            _ if f.type_name == "hem" => return sheet_features::exec_hem(self, state, f),
            _ if f.type_name == "fold" => return sheet_features::exec_fold(self, state, f),
            _ if f.type_name == "contourFlange" => return sheet_features::exec_contour_flange(self, state, f),
            _ if f.type_name == "sheetConvert" => return sheet_convert::exec_sheet_convert(self, state, f),
            _ if f.type_name == "sheetCut" => return sheet_features::exec_sheet_cut(self, state, f),
            _ if f.type_name == "sheetCorner" => return sheet_features::exec_sheet_corner(self, state, f),
            _ if f.type_name == "hingeLine" => return sheet_features::exec_hinge_line(self, state, f),
            _ if f.type_name == "foldCheck" => return sheet_features::exec_fold_check(self, state, f),
            _ if f.type_name == "unfold" => return sheet_features::exec_unfold(self, state, f),
            _ if f.type_name == "refold" => return sheet_features::exec_refold(self, state, f),
            _ if f.type_name == "thread" => return thread::exec_thread(self, state, f),
            _ if f.type_name == "split" => return split::exec_split(self, state, f),
            _ if f.type_name == "splitLine" => return split_line::exec_split_line(self, state, f),
            _ if f.type_name == "lipJoint" => return split::exec_lip_joint(self, state, f),
            _ if f.type_name == "combine" || f.type_name == "bodyBoolean" => return combine::exec_combine(self, state, f),
            _ if f.type_name == "moveBody" => return move_body::exec_move_body(self, state, f),
            _ if f.type_name == "sweepBody" => return sweep_body::exec_sweep_body(self, state, f),
            _ if f.type_name == "scale" => return scale::exec_scale(self, state, f),
            _ if f.type_name == "moveFace" => return move_face::exec_move_face(self, state, f),
            _ if f.type_name == "offsetBody" => return offset_body::exec_offset_body(self, state, f),
            _ if f.type_name == "pressPull" => return press_pull::exec_press_pull(self, state, f),
            _ if f.type_name == "pipeCut" => return pipecut::exec_pipecut(self, state, f),
            _ if f.type_name == "editCurve" => return edit_curve::exec_edit_curve(self, state, f),
            _ if f.type_name == "projectCurve" && f.raw.get_str("method") != Some("wrap") && proc_curve::is_procedural(f) => return proc_curve::exec_project_curve(self, state, f),
            _ if f.type_name == "projectCurve" => return project_curve::exec_project_curve(self, state, f),
            _ if f.type_name == "offsetCurve" => return proc_curve::exec_offset_curve(self, state, f),
            _ if f.type_name == "compositeCurve" => return proc_curve::exec_composite_curve(self, state, f),
            _ if f.type_name == "sweepSurface" => return proc_surface::exec_sweep_surface(self, state, f),
            _ if f.type_name == "blendSurface" => return proc_surface::exec_blend_surface(self, state, f),
            _ if f.type_name == "boundarySurface" => return boundary_surface::exec_boundary_surface(self, state, f),
            _ => return Err(crate::regen::FeatureError::new(&extrude::todo(&f.type_name))),
        };
        if let Some(extrude::Recipe::Extrude { profile, opts }) = &tool.recipe {
            if let Some(h) = draft::tip_depth(profile, opts) {
                state.result.limits.retain(|l| l.0 != f.id);
                state.result.limits.push((f.id.clone(), Json::Obj(vec![("maxHeight".into(), Json::Num(h))])));
            }
        }
        // an add / cut whose sketch lies on a face acts on the lump of that face when the boolean with the whole body fails
        let on_face = match (&f.kind, state.sketch(f.raw.get("sketch").and_then(|s| s.as_str()).unwrap_or(""))) {
            (FeatureKind::Extrude { .. }, Some(sk)) => match &sk.sketch.plane {
                Some(crate::GeomRef::Face(n)) => Some(n.clone()),
                _ => None,
            },
            _ => None,
        };
        let tool_box = body_box(&tool.body);
        // an add whose shape lies wholly in the body (a sweep or extrude run back into its own block), or an intersect whose
        // shape encloses the body, leaves the body as it was: right, but the feature must not read as a success that changed
        // something, so it says so. One measurement for both: the body's volume before and after the boolean, independent of it.
        let probe = self.no_effect_probe(&tool);
        let r = self.apply_feature(f, tool, on_face.as_deref());
        // (`opts.noEffectOk`: a cut proved to miss keeps the body, with a warning)
        let r = match r {
            Err(e) if e.code == CUT_NO_EFFECT && state.no_effect_ok => self.keep_unchanged(state, f, e),
            r => r,
        };
        if let (Ok(()), Some(p)) = (&r, probe) {
            let v1 = self.body.as_ref().map_or(f64::NAN, |b| ck_topo::mass::mass_props(b).volume);
            if p.unchanged(v1) {
                state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: p.warning() });
            }
        }
        match r {
            Err(e) if e.code == CUT_NO_EFFECT && !e.params.iter().any(|(k, _)| k == "detail") => Err(self.other_way_hint(state, f).unwrap_or_else(|| self.no_material_reason(e, tool_box))),
            r => r,
        }
    }

    /// With `opts.noEffectOk` ([`crate::regen::RegenOpts::no_effect_ok`]): the cut `f` that removed nothing (`err`, its
    /// `cutNoEffect`) succeeds with the body as it was and the warning `cutNoEffect {unchanged: true, ..}`, when the
    /// geometry alone proves that its tool does not reach the body (not the boolean's own verdict):
    /// - a plane between the body and the tool ([`ck_ops::separation`], bounds of every face's support function): the
    ///   warning's `clearance` is the gap it proves;
    /// - or a slab across which the two may overlap that is no deeper than ten tolerances (what the boolean resolves,
    ///   `depth`) and holds no more of the body than its volume tolerance (the tolerance times the body's area):
    ///   `removedAtMost` bounds the material the cut could have taken.
    ///
    /// Otherwise (no proof, the option off, another error) `err` stands. The tool is the one `f` registered.
    pub(crate) fn keep_unchanged(&self, state: &mut crate::regen::RegenState, f: &crate::Feature, err: crate::regen::FeatureError) -> Result<(), crate::regen::FeatureError> {
        if !state.no_effect_ok || err.code != CUT_NO_EFFECT {
            return Err(err);
        }
        let (Some(body), Some(tool)) = (self.body.as_ref(), self.tool(&f.id)) else { return Err(err) };
        if tool.combine != extrude::Combine::Cut {
            return Err(err);
        }
        let Some(s) = ck_ops::separation::separation(body, &tool.body) else { return Err(err) };
        let mut w = crate::regen::FeatureError::new(CUT_NO_EFFECT).with("unchanged", Json::Bool(true));
        if s.gap >= 0.0 {
            w = w.with("clearance", Json::Num(s.gap)).with(
                "detail",
                Json::Str(format!(
                    "the tool is at least {:.3e} mm clear of the body (a plane between them is proved from their faces), so the cut removes nothing; the body is kept as it was (regen option noEffectOk)",
                    s.gap
                )),
            );
        } else {
            let depth = -s.gap;
            if !(depth <= 10.0 * TOL) {
                return Err(err);
            }
            let Some(at_most) = ck_ops::separation::slab_volume_bound(body, &s) else { return Err(err) };
            let area = ck_topo::mass::mass_props(body).area.abs();
            if !(at_most <= TOL * area) {
                return Err(err);
            }
            w = w.with("depth", Json::Num(depth)).with("removedAtMost", Json::Num(at_most)).with(
                "detail",
                Json::Str(format!(
                    "the tool reaches at most {depth:.2e} mm into the body, below what the boolean resolves, and could take at most {at_most:.2e} mm3 of it, within the body's volume tolerance, so the cut removes nothing; the body is kept as it was (regen option noEffectOk)"
                )),
            );
        }
        // the error's own hint when it has one (the other-way trial already ran for it); the trial boolean only otherwise
        let hint = match err.params.iter().find(|(k, _)| k == "hint") {
            Some((_, v)) => Some(v.clone()),
            None => self.other_way_hint(state, f).and_then(|h| h.params.iter().find(|(k, _)| k == "hint").map(|(_, v)| v.clone())),
        };
        w = w.with("hint", hint.unwrap_or_else(|| Json::Str("move the tool onto the body if it should cut it".into())));
        state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
        Ok(())
    }

    /// A `cutNoEffect` with no reason yet, for a tool whose box runs well into the body's box (not a miss, not a graze): the
    /// tool lies where the body has no material, or meets it only on its surface. Said in words, so that a cut merged away
    /// because its faces come within the tolerance of the body's (a hole re-drilled 1e-6 wider) does not read as a miss.
    fn no_material_reason(&self, e: crate::regen::FeatureError, (tlo, thi): (ck_core::linalg::Vec3, ck_core::linalg::Vec3)) -> crate::regen::FeatureError {
        let Some(b) = self.body.as_ref() else { return e };
        let (blo, bhi) = body_box(b);
        let o = [thi.x.min(bhi.x) - tlo.x.max(blo.x), thi.y.min(bhi.y) - tlo.y.max(blo.y), thi.z.min(bhi.z) - tlo.z.max(blo.z)];
        let least = o.iter().cloned().fold(f64::INFINITY, f64::min);
        if least <= 0.0 {
            return e;
        }
        if least <= 100.0 * TOL {
            // (the boxes of curved faces are sampled, so a graze just past `graze_depth`'s limit lands here)
            return e
                .with("detail", Json::Str(format!("the tool only grazes the body: it reaches about {least:.1e} mm into it, below what the boolean resolves, so it is merged away and removes nothing")))
                .with("hint", Json::Str("make the cut deeper than 0.001 mm, or move the tool away from the face".into()));
        }
        e.with("detail", Json::Str("the tool lies where the body has no material: in a hole or pocket of it, or on its surface (faces that coincide with the body's, or come within the model's tolerance of them, as a hole re-drilled less than 0.001 mm wider)".into()))
            .with("hint", Json::Str("change the size or place of the cut by more than 0.001 mm, or leave it out".into()))
    }

    /// The body's volume before an add or an intersect that may leave it unchanged, for [`NoEffectProbe`]. An add can only
    /// change nothing when its tool's box lies within the body's box (cheap filter: no volume is integrated for an add that
    /// reaches out of it); an intersect is always measured (rare, and the case is an enclosing tool). `None` for every other
    /// operation, an assembly, or an empty body or tool.
    fn no_effect_probe(&self, tool: &extrude::Tool) -> Option<NoEffectProbe> {
        if !matches!(tool.combine, extrude::Combine::Add | extrude::Combine::Intersect) || !self.asm.components.is_empty() {
            return None;
        }
        let b = self.body.as_ref()?;
        if b.num_faces() == 0 || tool.body.num_faces() == 0 {
            return None;
        }
        if tool.combine == extrude::Combine::Add {
            let ((blo, bhi), (tlo, thi)) = (body_box(b), body_box(&tool.body));
            let eps = 1e-6 * (1.0 + (bhi - blo).len());
            let within = tlo.x >= blo.x - eps && thi.x <= bhi.x + eps && tlo.y >= blo.y - eps && thi.y <= bhi.y + eps && tlo.z >= blo.z - eps && thi.z <= bhi.z + eps;
            if !within {
                return None;
            }
        }
        let vt = ck_topo::mass::mass_props(&tool.body).volume;
        (vt > 0.0).then(|| NoEffectProbe { combine: tool.combine, v0: ck_topo::mass::mass_props(b).volume, vt })
    }

    /// For a blind or through extrude cut that removed nothing: when the same profile cut the other way removes material (a
    /// window sketched on the plane of the plate's bottom face, cut with the default direction, which runs against the sketch
    /// normal and so away from the plate), the `cutNoEffect` that says so. The other way is tried as a real boolean on a copy
    /// of the body, nothing is kept; `None` when it removes nothing either (or cannot be built), and the plain error stands.
    fn other_way_hint(&self, state: &crate::regen::RegenState, f: &crate::Feature) -> Option<crate::regen::FeatureError> {
        let FeatureKind::Extrude { op: Op::Cut, end: End::Blind | End::Through, flip, .. } = &f.kind else { return None };
        if f.raw.get("target").is_some_and(|t| !matches!(t, Json::Null)) || has_start(f) || !self.asm.components.is_empty() {
            return None;
        }
        let body = self.body.as_ref()?;
        let mut g = f.clone();
        if let FeatureKind::Extrude { flip: gf, .. } = &mut g.kind {
            *gf = !*flip;
        }
        let tool = extrude::exec_extrude_ex(state, &g, Some(body), &mut extrude::EndExtras::default()).ok()?;
        let mut trial = Brep { body: Some(body.clone()), ..Default::default() };
        trial.combine(&tool.body, extrude::Combine::Cut, true).ok()?;
        // removed material, measured on the result: more than a sliver of the body's volume
        let (v0, v1) = (ck_topo::mass::mass_props(body).volume, ck_topo::mass::mass_props(trial.body.as_ref()?).volume);
        if !(v0.is_finite() && v1.is_finite() && v0 - v1 > 1e-9 * v0.abs().max(1.0)) {
            return None;
        }
        let other = !*flip;
        Some(
            crate::regen::FeatureError::new(CUT_NO_EFFECT)
                .with("detail", Json::Str(format!("the cut runs away from the body (a cut runs against the sketch normal unless flip is set); cut the other way (flip {other}) it removes material")))
                .with("hint", Json::Str(format!("set flip to {other}"))),
        )
    }
}

/// A face split by the union (the shell floor cut by the rib) keeps its old
/// `~k` on both pieces; pinned: the whole family is re-ranked by control-box
/// centre (`F2.C0~1` outer, `~2`/`~3` the floor pieces).
pub(crate) fn renumber_duplicates(b: &mut ck_topo::body::Body) {
    use std::collections::{BTreeMap, HashMap};
    use std::hash::{Hash, Hasher};
    // Faces collide once their region is dropped, and `number_split_faces` only ever touches the
    // region, so a hash of the name fields finds the faces worth an exact id - which is the whole
    // walk for a body whose faces are all distinct, and most of a combine result is.
    let mut cand: HashMap<u64, Vec<ck_topo::body::FaceId>> = HashMap::with_capacity(b.faces.len());
    for fid in b.face_ids() {
        let n = &b.face(fid).name;
        let mut h = std::collections::hash_map::DefaultHasher::new();
        n.feature.hash(&mut h);
        n.role.hash(&mut h);
        n.suffix.hash(&mut h);
        cand.entry(h.finish()).or_default().push(fid);
    }
    let mut fam: BTreeMap<String, Vec<ck_topo::body::FaceId>> = BTreeMap::new();
    for fs in cand.into_values().filter(|fs| fs.len() > 1) {
        for fid in fs {
            let mut base = b.face(fid).name.clone();
            base.region = None;
            fam.entry(base.id()).or_default().push(fid);
        }
    }
    for (_, fs) in fam {
        // read here and not up front: an earlier family's `number_split_faces` numbers faces across
        // the whole body, and a family that is no longer a duplicate must not renumber again
        let mut ids: Vec<String> = fs.iter().map(|&x| b.face_id_str(x)).collect();
        ids.sort_unstable();
        if !ids.windows(2).any(|w| w[0] == w[1]) {
            continue;
        }
        for &x in &fs {
            b.faces[x.idx()].name.region = None;
        }
        b.number_split_faces();
    }
}

/// Structured numbers of an offset that cannot be made, as error params: `limit`
/// (`"curvature"` | `"thin"`), `minRadius` (smallest radius of curvature, or the narrowest gap
/// for `thin`), `maxThickness` (the largest thickness / distance that still works, 0 when
/// curvature is not the limit) and `face` (the limiting face).
pub(crate) fn offset_limit_params(mut fe: crate::regen::FeatureError, l: &ck_ops::offset::OffsetLimit) -> crate::regen::FeatureError {
    use ck_json::Json;
    fe = fe.with("limit", Json::Str(l.kind.to_string())).with("minRadius", Json::Num((l.min_radius * 1000.0).round() / 1000.0));
    fe = fe.with("maxThickness", Json::Num(l.max_thickness));
    if let Some(f) = &l.face {
        fe = fe.with("face", Json::Str(f.clone()));
    }
    fe
}

/// What to change for the `offsetUnsupported` cause that names an edge curve
/// type: the edge between the offset faces is an ellipse / conic - a fillet
/// on a drafted (oblique) edge - and the offset cannot rebuild it.
pub(crate) fn offset_unsupported_hint(mut fe: crate::regen::FeatureError, detail: &str) -> crate::regen::FeatureError {
    use ck_json::Json;
    if detail.contains("edge curve type") {
        fe = fe.with(
            "hint",
            Json::Str(
                "an edge between the offset faces is an ellipse or conic (a fillet on a drafted edge), which the offset cannot rebuild: shell before the fillet, or remove the draft from the filleted edges".into(),
            ),
        );
    }
    fe
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Part;

    const SAMPLES: [&str; 4] = ["bracket", "coupling-sample", "stepper-sample", "large-sample"];

    fn load(name: &str) -> Option<Part> {
        let p = format!("{}/../../../{}.ckpart", env!("CARGO_MANIFEST_DIR"), name);
        let src = std::fs::read_to_string(p).ok()?;
        Some(Part::parse(&src).expect("sample parses"))
    }

    fn walk(p: &Part, f: &mut dyn FnMut(&crate::Feature)) {
        for x in &p.features {
            f(x);
            if let FeatureKind::InsertPart { part: Some(sub), .. } = &x.kind {
                walk(sub, f);
            }
        }
    }

    /// Every feature in every sample parses to a typed kind (no `Other`), and
    /// the document round-trips through `to_json` unchanged.
    #[test]
    fn samples_parse_fully() {
        for name in SAMPLES {
            let Some(p) = load(name) else { continue };
            let mut n = 0;
            walk(&p, &mut |f| {
                n += 1;
                assert!(!matches!(f.kind, FeatureKind::Other(_)), "{name}: {} {}", f.id, f.type_name);
                if let FeatureKind::InsertPart { part, .. } = &f.kind {
                    assert!(part.is_some(), "{name}: {} nested part", f.id);
                }
            });
            assert!(n > 5, "{name}");
            assert_eq!(ck_json::to_string(&p.to_json()), ck_json::to_string(&p.raw), "{name} round-trip");
        }
    }

    #[test]
    fn bracket_fields() {
        let Some(p) = load("bracket") else { return };
        assert_eq!(p.name, "NEMA 17 motor bracket");
        assert_eq!(p.seq, 13);
        assert_eq!(p.rollback, None);
        assert_eq!(p.material, "aluminium");
        assert_eq!(p.counters[0], ("sketch".to_string(), 4));
        let f2 = p.feature("F2").unwrap();
        match &f2.kind {
            FeatureKind::Extrude { op, sketch, end, depth, .. } => {
                assert_eq!(*op, Op::Add);
                assert_eq!(sketch.as_ref().unwrap().as_str(), "F1");
                assert_eq!(*end, End::Mid);
                assert_eq!(depth.as_num(), Some(52.0));
            }
            k => panic!("{k:?}"),
        }
        match &p.feature("F11").unwrap().kind {
            FeatureKind::Fillet { radius, edges, .. } => {
                assert_eq!(radius.as_num(), Some(5.0));
                assert_eq!(edges.len(), 4);
                assert_eq!(edges[0].faces, vec!["F2.C0", "F2.S.e10"]);
                assert_eq!(edges[0].at, Some([-26.0, 58.0, 2.0]));
            }
            k => panic!("{k:?}"),
        }
        let s7 = p.feature("F7").unwrap().as_sketch().unwrap();
        assert_eq!(s7.plane, Some(GeomRef::Face("F2.C1".into())));
        match &p.feature("F10").unwrap().kind {
            FeatureKind::Mirror { plane, body, seeds } => {
                assert_eq!(*plane, Some(GeomRef::Std(crate::StdPlane::Right)));
                assert!(!body);
                assert_eq!(seeds[0].as_str(), "F8");
            }
            k => panic!("{k:?}"),
        }
    }

    #[test]
    fn assembly_fields() {
        let Some(p) = load("coupling-sample") else { return };
        let f2 = p.feature("F2").unwrap();
        match &f2.kind {
            FeatureKind::InsertPart { part, place, source, .. } => {
                let sub = part.as_ref().unwrap();
                assert_eq!(sub.name, "Flange coupling half");
                assert_eq!(place.dx, -40.0);
                assert_eq!(place.axis, Some(GeomRef::Axis("y".into())));
                assert_eq!(place.angle, Some(Expr::Num(150.0)));
                assert_eq!(source.as_deref(), Some("tests/real-parts/coupling-half.ckpart"));
                match &sub.feature("F12").unwrap().kind {
                    FeatureKind::RefPlane { mode, base, offset, visible, .. } => {
                        assert_eq!(mode, "offset");
                        assert_eq!(*base, Some(GeomRef::Std(crate::StdPlane::Top)));
                        assert_eq!(offset.as_num(), Some(20.0));
                        assert!(!visible);
                    }
                    k => panic!("{k:?}"),
                }
                match &sub.feature("F2").unwrap().kind {
                    FeatureKind::Revolve { axis, angle, .. } => {
                        assert_eq!(*axis, Some(GeomRef::Name("e14".into())));
                        assert_eq!(angle.as_num(), Some(360.0));
                    }
                    k => panic!("{k:?}"),
                }
            }
            k => panic!("{k:?}"),
        }
        let Some(n) = load("stepper-sample") else { return };
        assert!(n.is_assembly());
        match &n.feature("F30").unwrap().kind {
            FeatureKind::InsertPart { place, .. } => {
                let fr = place.frame.unwrap();
                assert_eq!(fr.o.x, 0.6);
                assert_eq!(fr.y.x, -1.0);
            }
            k => panic!("{k:?}"),
        }
    }

    #[test]
    fn format_errors() {
        for bad in [
            r#"{}"#,
            r#"{"format":"ck-part"}"#,
            r#"{"features":[]}"#,
            r#"{"format":"x","version":1,"features":[]}"#,
            r#"{"format":"ck-part","features":{}}"#,
            r#"[]"#,
        ] {
            assert_eq!(Part::parse(bad).unwrap_err(), "Format", "{bad}");
        }
        // version is not validated; junk in other fields is tolerated.
        for legacy in ["ck-part", "ck-part"] {
            let old = Part::parse(&format!(r#"{{"format":"{legacy}","features":[]}}"#)).unwrap();
            assert_eq!(old.format, "ck-part");
        }
        let p = Part::parse(r#"{"format":"ck-part","version":2,"features":[3,{"type":"bogus"}],"name":5,"seq":"x"}"#).unwrap();
        assert_eq!(p.features.len(), 2);
        assert_eq!(p.features[1].type_name, "bogus");
    }

    #[test]
    fn fillet_and_chamfer_setback_and_offsets_round_trip_and_regen() {
        let src = r#"{
            "format": "ck-part",
            "version": 1,
            "name": "BlendSetbackTest",
            "seq": 5,
            "rollback": null,
            "material": "steel",
            "counters": {},
            "features": [
                {
                    "id": "F1",
                    "type": "box",
                    "op": "add",
                    "center": [20, 5, -10],
                    "size": [40, 10, 20]
                },
                {
                    "id": "F2",
                    "type": "fillet",
                    "radius": 2,
                    "startOffset": 5,
                    "endOffset": 10,
                    "setback": 3.5,
                    "edges": [{"faces": ["F1.C1", "F1.S.e1"], "at": [20, 10, 0]}]
                },
                {
                    "id": "F3",
                    "type": "chamfer",
                    "chamferType": "equal",
                    "distance": 1.5,
                    "startOffset": 4,
                    "endOffset": 6,
                    "edges": [{"faces": ["F1.C1", "F1.S.e3"], "at": [20, 10, -20]}]
                },
                {
                    "id": "F4",
                    "type": "fillet",
                    "radius": 1,
                    "edges": [{"faces": ["F1.C0", "F1.S.e1"], "at": [20, 0, 0]}]
                }
            ]
        }"#;
        let part = Part::parse(src).expect("parse part");
        match &part.feature("F2").unwrap().kind {
            FeatureKind::Fillet { radius, start_offset, end_offset, setback, .. } => {
                assert_eq!(radius.as_num(), Some(2.0));
                assert_eq!(*start_offset, Some(5.0));
                assert_eq!(*end_offset, Some(10.0));
                assert_eq!(*setback, Some(3.5));
            }
            other => panic!("expected Fillet, got {other:?}"),
        }
        match &part.feature("F3").unwrap().kind {
            FeatureKind::Chamfer { distance, start_offset, end_offset, .. } => {
                assert_eq!(distance.as_num(), Some(1.5));
                assert_eq!(*start_offset, Some(4.0));
                assert_eq!(*end_offset, Some(6.0));
            }
            other => panic!("expected Chamfer, got {other:?}"),
        }
        // Backwards compatibility when omitted
        match &part.feature("F4").unwrap().kind {
            FeatureKind::Fillet { start_offset, end_offset, setback, .. } => {
                assert_eq!(*start_offset, None);
                assert_eq!(*end_offset, None);
                assert_eq!(*setback, None);
            }
            other => panic!("expected Fillet, got {other:?}"),
        }
        // JSON round-trip preserves present fields and omits None fields
        let rt_json = part.to_json();
        let rt_part = Part::from_json(&rt_json).expect("round-trip from_json");
        let f2_json = rt_part.feature("F2").unwrap().to_json();
        assert_eq!(f2_json.get("startOffset").and_then(|v| v.as_f64()), Some(5.0));
        assert_eq!(f2_json.get("endOffset").and_then(|v| v.as_f64()), Some(10.0));
        assert_eq!(f2_json.get("setback").and_then(|v| v.as_f64()), Some(3.5));
        let f4_json = rt_part.feature("F4").unwrap().to_json();
        assert!(f4_json.get("startOffset").is_none());
        assert!(f4_json.get("endOffset").is_none());
        assert!(f4_json.get("setback").is_none());
        assert!(known_fields::unknown_fields(rt_part.feature("F2").unwrap()).is_empty());
        assert!(known_fields::unknown_fields(rt_part.feature("F3").unwrap()).is_empty());

        // Regen integration check
        let mut br = Brep::default();
        let res = crate::regen::regen(&part, &crate::regen::RegenOpts::default(), &mut br);
        assert!(res.errors.is_empty(), "regen errors: {:?}", res.errors);
        // F2 asks for a setback on a single edge: no vertex of three selected edges, so exactly that warning and no other
        assert!(res.warnings.len() == 1 && res.warnings[0].feature == "F2" && res.warnings[0].error.code == "blendSetbackUnused", "regen warnings: {:?}", res.warnings);
        let body = br.body.as_ref().expect("regenerated body");
        assert!(ck_check::validate(body, TOL).is_empty());
    }
}
