//! ck-server: the request envelope, dispatch table and reply framing.
//!
//! One call = one message: `handle(body) -> reply bytes`. Everything here is
//! pinned by probing the original kernel.wasm (tools/q.mjs, tools/diff.mjs).
//!
//! Envelope rules (oracle):
//! 1. `start = ck_now()` (always sampled first).
//! 2. Body must parse as JSON, else `bad request: the body must be JSON {id, msg}`
//!    with `"ms":0` (no second clock sample).
//! 3. `msg` (first key wins) must be an object - top-level `null`, `[]`, `1`,
//!    `{}`, `{"msg":[]}` all give `bad request: msg must be an object`, `"ms":0`.
//!    `id` and every other envelope key (`session`, `debug`, ...) are ignored.
//! 4. `msg.debug === true` (boolean only) enables the trace: origin sampled
//!    now; the reply gains `"buffers":{"count","bytes"}` (ok replies only)
//!    and `"trace":[...]` after `"ms"`.
//! 5. `msg.type` must be a non-empty string, else `message without a type`.
//! 6. Unknown types: `unknown request <type>` (type echoed verbatim).
//! 7. `ms = elapsed(start, ck_now())`; reply
//!    `{"ok":true,"result":R,"ms":M}` / `{"ok":false,"error":E,"ms":M}`.
//!
//! The request-type list is exhaustive for the oracle: every identifier in
//! kernel.strings and app.pretty.js (107k candidates, all substrings) was
//! sent as a type; exactly these 17 are not "unknown request".

pub mod agent;
pub mod clock;
pub mod comb;
pub mod curvature;
pub mod drawing;
pub mod geometry;
pub mod live;
pub mod model;
pub mod query;
pub mod reply;
pub mod session;
pub mod trace;
pub mod view;

pub use reply::{BufType, Buffers};
pub use session::{Cx, Hooks, Session, State};
pub use trace::Trace;

use ck_json::{Json, Obj};

pub const BAD_BODY: &str = "bad request: the body must be JSON {id, msg}";
pub const BAD_MSG: &str = "bad request: msg must be an object";
pub const NO_TYPE: &str = "message without a type";
pub const UNKNOWN: &str = "unknown request ";

pub type Handler = fn(&mut Cx) -> Result<Json, String>;

/// Every request type the original kernel answers, and its handler.
pub const REQUEST_TYPES: &[(&str, Handler)] = &[
    ("ping", session::ping),
    ("regen", session::regen),
    ("matchEdges", model::match_edges),
    // Extension: live drags, bodies blended between a few built samples of a path (docs/live-path.md).
    ("liveSample", live::sample),
    ("liveExport", live::export),
    ("liveImport", live::import),
    ("liveFrame", live::frame),
    ("liveNeed", live::need),
    ("liveClose", live::close),
    ("drag", model::drag),
    // Extension: motion studies, a list of poses of drivable mates solved on a copy of the tag's assembly (docs/spec-motion-studies.md).
    ("solvePoses", model::solve_poses),
    // Extension: motion studies, walk a driver and find where it stops (limit, contact, solver, range).
    ("sweepDriver", model::sweep_driver),
    // Extension: mechanism simulation (ck-mbd), a whole mechanism in and frames out (stateless, docs/mbd.md).
    ("mbdRun", model::mbd_run),
    // Extension: the tag's assembly mates as mbdRun bodies and joints (docs/mbd-mates.md).
    ("mbdFromMates", model::mbd_from_mates),
    ("convert", model::convert),
    ("sketchOffset", model::sketch_offset),
    ("refCurve", model::ref_curve),
    ("measure", geometry::measure),
    ("massProps", geometry::mass_props),
    ("interference", geometry::interference),
    ("step", geometry::step),
    // Extension (not in the original kernel): independent solid validator.
    ("validate", geometry::validate),
    // Extension: shape healing (ck-heal) of the current body.
    ("heal", geometry::heal),
    ("importStep", geometry::import_step),
    // Extension: OCCT BRep text (the shapes stored in a FreeCAD document) -> a body in the tag's state, importStep's reply plus the file's face and edge numbers.
    ("importBrep", geometry::import_brep),
    // Extension: ACIS SAT import -> a body in the tag's state.
    ("importSat", geometry::import_sat),
    // Extension: SolidWorks part (.SLDPRT, base64) import -> a body in the tag's state.
    ("importSldprt", geometry::import_sldprt),
    // Extension: a bare Parasolid transmit (.x_t / .x_b) -> a body in the tag's state.
    ("importXt", geometry::import_xt),
    // Extension: feature history of a SolidWorks part (ck-swedit), read only.
    ("sldprtHistory", geometry::sldprt_history),
    // Extension: component tree of a SolidWorks assembly (.SLDASM), read only.
    ("sldasmTree", geometry::sldasm_tree),
    // Extension: thumbnail and stored display mesh of a SolidWorks part (no geometry read), read only.
    ("sldprtPreview", geometry::sldprt_preview),
    // Extension: the saved results of the expensive imports (importBody), for the app to keep with the document.
    ("builtExport", geometry::built_export),
    // Extension: SketchUp (.skp, base64) import -> a surface body of planar faces in the tag's state.
    ("importSkp", geometry::import_skp),
    // Extension: Fusion 360 (.f3d / .f3z container or a bare .smb body blob, base64) import -> the solids in the tag's state, the rest as surface bodies.
    ("importF3d", geometry::import_f3d),
    // Extension: Fusion design dumps (from ck_f3d.wasm's f3dDump) -> ck-part feature lists + the check against the import, read only.
    ("f3dFeatures", geometry::f3d_features),
    // Extension: a triangle mesh (STL / OBJ-like soup) -> a valid solid (planar faces merged, cylinders / cones / spheres refit).
    ("meshToSolid", geometry::mesh_to_solid),
    // Extension: quadric decimation of a triangle mesh within a deviation tolerance (stateless).
    ("meshDecimate", geometry::mesh_decimate),
    ("meshToFeatures", geometry::mesh_to_features),
    ("inspect", query::inspect),
    // Extension: Press Pull panel facts of flat faces (centre, normal, reach, the feature end they move with).
    ("faceRun", geometry::face_run),
    // Extension: which Fillet / Chamfer options the builders take for picked edges, with a plain reason for each refusal.
    ("blendOptions", geometry::blend_options),
    ("continuity", query::continuity),
    ("curvatureAt", curvature::curvature_at),
    ("curvatureMap", curvature::curvature_map),
    // Extension: the control net of any face (exact, or a fit on request), checked against the face.
    ("surfaceNet", curvature::surface_net),
    // Extension: the control net the Freeform feature would rebuild a face as (degree, spans), checked against the face.
    ("freeformNet", curvature::freeform_net),
    // Extension: exact curvature of a bare control net on a grid (stateless, for net editing).
    ("netCurvature", curvature::net_curvature),
    ("comb", comb::comb),
    ("drawing", drawing::drawing),
    // Extensions: agent interface (docs/agent-queries.md).
    ("check", agent::check),
    ("resolve", agent::resolve),
    // Extension: feature recognition (ck-recog) of an imported solid.
    ("recognize", agent::recognize),
    // Extension: facet fans of an imported mesh body refit as cylinders and cones (ck-ops fit_quadrics).
    ("fitQuadrics", agent::fit_quadrics),
    // Extension: fillets and rounds replaced by the sharp corners of their supports (ck-recog defillet).
    ("removeBlends", agent::remove_blends),
    ("describe", agent::describe),
    ("refDiff", agent::ref_diff),
    // Extensions: verification (docs/agent-queries.md "section / sections / probe"), read-only.
    ("section", agent::section),
    ("sections", agent::sections),
    ("probe", agent::probe),
    // Extensions: measurement and analysis (docs/agent-queries.md "Measurement"), read-only.
    ("distance", agent::distance),
    ("maxDistance", agent::max_distance),
    ("thickness", agent::thickness),
    ("thicknessAt", agent::thickness_at),
    ("closestPoint", agent::closest_point),
    ("angles", agent::angles),
    ("clearance", agent::clearance),
    ("symmetry", agent::symmetry),
    ("extrema", agent::extrema),
    // Extension: diagnostics, the certified check of the surface/surface intersection curves of two sets of faces.
    ("checkIntersection", agent::check_intersection),
    // Extension: thread standards as data (stateless, read-only).
    ("threadData", agent::thread_data),
    // Extension: sheet metal flat pattern export, DXF text and bend table (stateless: the flatPattern of a regen result in, text out).
    ("sheetDxf", agent::sheet_dxf),
    ("sheetBendTable", agent::sheet_bend_table),
    ("sheetSvg", agent::sheet_svg),
    ("sheetFold", agent::sheet_fold),
    // Extension: the limit surface of a SubD cage as a triangle mesh (stateless, for drawing a cage while it is edited).
    ("subdMesh", agent::subd_mesh),
    // Extension: lettering (ck-text), stateless.
    ("textMetrics", agent::text_metrics),
    ("textOutline", agent::text_outline),
    // Extension: equation curves, the fitted points of x(t), y(t) (stateless, the sketch editor preview).
    ("equationCurve", agent::equation_curve),
    // Extension: fonts for lettering, kept for the session (load from bytes, unload, list, subset to a string).
    ("loadFont", agent::load_font),
    ("unloadFont", agent::unload_font),
    ("listFonts", agent::list_fonts),
    ("subsetFont", agent::subset_font),
    // Extension: design-rule profiles (read-only).
    ("checkProfile", agent::check_profile),
    ("profiles", agent::profiles),
    // Extension: read-only sketch analysis (findings, chains, profile reason).
    ("sketchAnalyze", agent::sketch_analyze),
    ("sketchFreedoms", agent::sketch_freedoms),
    // Extension: design-for-manufacture queries (read-only; value, location, rule, structured refusals).
    ("dfmMinWall", agent::dfm_min_wall),
    ("dfmMinInternalRadius", agent::dfm_min_internal_radius),
    ("dfmPocketRatio", agent::dfm_pocket_ratio),
    ("dfmOverhang", agent::dfm_overhang),
    ("dfmConstantSection", agent::dfm_constant_section),
    // Extension: the mesh of the current body at an export tolerance (quality preset and/or absolute chord), read-only.
    ("exportMesh", geometry::export_mesh),
    // Extension: body-level boolean between lumps of the current body (preview, nothing committed).
    ("bodyBoolean", geometry::body_boolean),
];

pub fn handler_for(ty: &str) -> Option<Handler> {
    REQUEST_TYPES.iter().find(|(t, _)| *t == ty).map(|(_, h)| *h)
}

/// The kernel: session state + engine hooks.
#[derive(Default)]
pub struct Server {
    pub session: Session,
    pub hooks: Hooks,
}

impl Server {
    pub fn new() -> Server {
        Server::default()
    }

    /// Run one raw request body; returns the framed reply bytes.
    pub fn handle(&mut self, body: &[u8]) -> Vec<u8> {
        let start = clock::now();
        let Ok(env) = ck_json::parse_bytes(body) else {
            return error_reply(BAD_BODY, 0.0, None);
        };
        let msg = match env.get("msg") {
            Some(m @ Json::Obj(_)) => m,
            _ => return error_reply(BAD_MSG, 0.0, None),
        };
        let mut trace = if msg.get_bool("debug") == Some(true) { Trace::on() } else { Trace::off() };
        let mut bufs = Buffers::new();
        let mut warnings: Vec<String> = vec![];
        let result = match msg.get_str("type").filter(|t| !t.is_empty()) {
            None => Err(NO_TYPE.to_string()),
            Some(ty) => match handler_for(ty) {
                None => Err(format!("{UNKNOWN}{ty}")),
                Some(h) => {
                    let mut cx =
                        Cx { msg, session: &mut self.session, bufs: &mut bufs, trace: &mut trace, hooks: self.hooks, warnings: vec![] };
                    let r = h(&mut cx);
                    warnings = std::mem::take(&mut cx.warnings);
                    r
                }
            },
        };
        let ms = clock::elapsed_ms(start, clock::now());
        let tr = trace.enabled().then_some(&trace);
        match result {
            Ok(r) => ok_reply(r, ms, &bufs, tr, &warnings),
            Err(e) => error_reply(&e, ms, tr),
        }
    }
}

fn ok_reply(result: Json, ms: f64, bufs: &Buffers, trace: Option<&Trace>, warnings: &[String]) -> Vec<u8> {
    let mut o = Obj::new().put("ok", true).put("result", result).put("ms", ms);
    if !warnings.is_empty() {
        o = o.put("warnings", Json::Arr(warnings.iter().map(|w| Json::Str(w.clone())).collect()));
    }
    if let Some(t) = trace {
        o = o
            .put("buffers", Obj::new().put("count", bufs.count()).put("bytes", bufs.bytes()))
            .put("trace", t.to_json());
    }
    reply::encode(&ck_json::to_string(&o.build()), bufs.data())
}

fn error_reply(e: &str, ms: f64, trace: Option<&Trace>) -> Vec<u8> {
    let mut o = Obj::new().put("ok", false).put("error", e).put("ms", ms);
    if let Some(t) = trace {
        o = o.put("trace", t.to_json());
    }
    reply::encode(&ck_json::to_string(&o.build()), &[])
}

thread_local! {
    static SERVER: std::cell::RefCell<Server> = std::cell::RefCell::new(Server::new());
}

/// Run one request against the process-global server (what ck-wasm calls).
pub fn handle(body: &[u8]) -> Vec<u8> {
    SERVER.with(|s| s.borrow_mut().handle(body))
}

/// Install engine hooks on the global server.
pub fn set_hooks(h: Hooks) {
    SERVER.with(|s| s.borrow_mut().hooks = h);
}

#[cfg(test)]
mod tests;
