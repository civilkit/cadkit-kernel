//! Composition root: installs the ck-model engine into ck-server's hooks.
//! ck-server stays geometry-free; everything engine-side is reached from here.

use ck_json::{Json, Obj};
use ck_model::features::{body_wire_with, Brep};
use ck_model::regen::{self, RegenOpts, SketchResult, Tracer};
use ck_model::sketch::offset::sketch_offset_json;
use ck_model::{Part, PART_VERSION, Sketch};
use ck_server::session::{regen_label, Cx, Hooks, State, SNAPSHOT_LABEL};
use ck_server::trace::{SpanId, Trace};
use crate::regen_cache;
use crate::view_cache;
use ck_topo::body::Body;

pub fn install() {
    // wall-clock budget of the measurement requests (`elapsedMs`, `truncated`)
    ck_ops::analysis::set_clock(ck_server::clock::now);
    ck_core::budget::set_clock(ck_server::clock::now);
    ck_server::set_hooks(Hooks {
        f3d_features: Some(crate::f3d_features::f3d_features_hook),
        import_sat: Some(import_sat_hook),
        import_sldprt: Some(import_sldprt_hook),
        import_xt: Some(import_xt_hook),
        import_f3d: Some(import_f3d_hook),
        sldprt_history: Some(sldprt_history_hook),
        sldasm_tree: Some(crate::sldasm::sldasm_tree_hook),
        built_export: Some(built_export_hook),
        #[cfg(feature = "skp")]
        import_skp: Some(import_skp_hook),
        mesh_to_solid: Some(mesh_to_solid_hook),
        regen: Some(regen_hook),
        import_step: Some(import_hook),
        import_brep: Some(import_brep_hook),
        query: Some(query_hook),
        live: Some(crate::live::live_hook),
        sketch_offset: Some(sketch_offset_hook),
        match_edges: Some(match_edges_hook),
        ..Hooks::default()
    });
}

/// What a regen leaves behind for later requests on its tag.
pub struct Snapshot {
    pub body: Body,
    pub sketches: Vec<SketchResult>,
    /// Assembly state (components, mates) for `drag`.
    pub asm: ck_model::features::mate::Assembly,
    /// `heal` self-test memo: (tol, healthy at tol, volume) of `body`.
    pub heal_base: Option<(f64, bool, f64)>,
    /// Surface bodies of an import (the parts that did not make valid solids, see `ck_heal::honest`): kept beside the
    /// solid body so that `step` writes them too.
    pub surfaces: Vec<(String, Body)>,
    /// The ends of extrudes / revolves / sweeps that move with one of their inputs (`faceRun`).
    pub ends: Vec<ck_model::features::press_pull::MovingEnd>,
}

/// ck-server trace as a ck-model [`Tracer`].
pub(crate) struct TraceSink<'a> {
    trace: &'a mut Trace,
    ids: Vec<Option<SpanId>>,
}

impl<'a> TraceSink<'a> {
    pub(crate) fn new(trace: &'a mut Trace) -> Self {
        TraceSink { trace, ids: vec![] }
    }
}

impl Tracer for TraceSink<'_> {
    fn begin(&mut self, label: &str) -> usize {
        self.ids.push(Some(self.trace.begin(label)));
        self.ids.len() - 1
    }
    fn relabel(&mut self, id: usize, label: &str) {
        if let Some(s) = &self.ids[id] {
            self.trace.relabel(s, label);
        }
    }
    fn end(&mut self, id: usize) {
        if let Some(s) = self.ids[id].take() {
            self.trace.end(s);
        }
    }
}

/// [`Brep`] + the request's trace.
pub(crate) struct Exec<'a> {
    pub(crate) brep: Brep,
    pub(crate) sink: TraceSink<'a>,
    /// `opts.autoHeal`: tolerance to heal with after each feature that leaves
    /// validator issues (None = off, the default).
    pub(crate) auto_heal: Option<f64>,
}

impl regen::FeatureExec for Exec<'_> {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.sink)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, state: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(state, face)
    }
    fn face_connector_frame(&mut self, state: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_connector_frame(state, face)
    }
    fn edge_line(&mut self, state: &regen::RegenState, faces: &[String], at: Option<[f64; 3]>) -> Option<(ck_core::linalg::Vec3, ck_core::linalg::Vec3)> {
        self.brep.edge_line(state, faces, at)
    }
    fn edge_seg(&mut self, state: &regen::RegenState, faces: &[String], at: Option<ck_core::linalg::Vec3>) -> Option<ck_ops::sweep::PathSeg> {
        self.brep.edge_seg(state, faces, at)
    }
    fn vertex_point(&mut self, state: &regen::RegenState, faces: &[String], at: Option<ck_core::linalg::Vec3>) -> Option<ck_core::linalg::Vec3> {
        self.brep.vertex_point(state, faces, at)
    }
    fn face_surf(&mut self, state: &regen::RegenState, face: &str) -> Option<regen::FaceSurf> {
        self.brep.face_surf(state, face)
    }
    fn prepare(&mut self, state: &regen::RegenState, features: &[&ck_model::Feature]) {
        self.brep.prepare(state, features);
        self.brep.flush_spans(&mut self.sink);
    }
    fn save(&self, prev: Option<&ck_model::features::BrepSnap>) -> Option<ck_model::features::BrepSnap> {
        Some(self.brep.save(prev))
    }
    fn load(&mut self, snap: &ck_model::features::BrepSnap) {
        self.brep.load(snap)
    }
    fn snap_bytes(&self) -> Option<usize> {
        Some(self.brep.snap_bytes())
    }
    fn exec(&mut self, state: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        let r = self.brep.exec(state, f);
        self.brep.flush_spans(&mut self.sink);
        if let (Ok(()), Some(tol)) = (&r, self.auto_heal) {
            if let Some(body) = self.brep.body.as_mut() {
                auto_heal(body, tol, f, state);
            }
        }
        r
    }
}

/// `regen`: parse, run the feature program (continuing from the longest
/// cached prefix, see regen_cache.rs), snapshot.
fn regen_hook(part: &Json, cx: &mut Cx) -> Result<(Json, State), String> {
    let part_json = part;
    let part = Part::from_json(part)?;
    let opts = RegenOpts::from_json(cx.msg.get("opts"));
    let n = opts.up_to.map_or(part.features.len(), |u| part.features.len().min(u as usize));
    let o = cx.msg.get("opts");
    let flag = |k: &str| o.is_some_and(|o| o.get_bool(k) == Some(true));
    let auto_heal = o.filter(|o| o.get_bool("autoHeal") == Some(true)).map(|o| o.get_f64("healTol").unwrap_or(1e-5));
    if let Some(cap) = o.and_then(|o| o.get_f64("cacheCap")).filter(|c| *c >= 0.0) {
        regen_cache::with(|c| c.set_cap(cap as usize));
        // the display caches scale with it (defaults 128 MB faces + 96 MB snapshots next to the 256 MB of regen states)
        view_cache::with(|c| c.set_cap(cap as usize / 8 * 3));
        ck_tess::mesh::set_face_cache_cap(cap as usize / 2);
    }
    // debug requests want the real per-feature spans, so they never replay
    let use_cache = !flag("noCache") && !cx.trace.enabled() && o.and_then(|o| o.get_f64("cacheCap")) != Some(0.0);
    ck_ops::intersect::ss::set_grid_seeds(flag("ssiGridSeeds"));
    ck_ops::intersect::ss::set_orig_step(flag("ssiOrigStep"));
    let want_stats = flag("cacheStats");
    let run_n = regen::run_len(&part, &opts);
    let mut stats = (0usize, run_n); // (features reused, features in the run)
    let mut final_key: Option<regen_cache::Key> = None;
    let (mut result, body) = cx.span(regen_label(n), |cx| {
        let mut ex = Exec { brep: Brep::new(), sink: TraceSink { trace: &mut *cx.trace, ids: vec![] }, auto_heal };
        let mut resume = None;
        let mut rec = None;
        let mut run_opts = opts.clone();
        if use_cache && run_n > 0 {
            let ko = regen_cache::KeyOpts { sketch_status: opts.sketch_status, solve_sketches: opts.solve_sketches, auto_heal, fold: (opts.fold_fraction, opts.fold_union), no_effect_ok: opts.no_effect_ok };
            let keys = regen_cache::chain_keys(part_json, &ko, run_n);
            final_key = keys.last().copied();
            // a stored state is served only to a request whose time limits its build would have met (docs/kernel-interface.md)
            let (feature_ms, regen_ms) = opts.effective_limits();
            let hit = regen_cache::with(|c| c.lookup_within(&keys, regen_cache::Limits { feature_ms, regen_ms }));
            let mut times = (0.0, 0.0);
            let mut chained = None;
            if let Some(mut h) = hit {
                times = (h.cum_ms, h.max_ms);
                // the prefix's build time counts against the whole-regen limit, as in a cold run
                run_opts.spent_ms = h.cum_ms;
                regen_cache::refresh_cosmetic(&mut h.result, &part.features);
                ex.brep.load(&h.snap);
                stats.0 = h.next;
                chained = Some((h.result.clone(), h.snap));
                resume = Some(regen::Resume { next: h.next, result: h.result, axes: h.axes });
            }
            rec = Some(regen_cache::Recorder::new(keys, chained).resumed_times(times.0, times.1));
        }
        let ck = rec.as_mut().map(|r| r as &mut dyn regen::Checkpoint);
        let mut r = regen::regen_from(&part, &run_opts, &mut ex, resume, ck);
        r.assembly = ex.brep.finalize_assembly(flag("dofReport"));
        r.components = ex.brep.components_json();
        let rn = ex.brep.renorm_faces();
        let asm = ex.brep.asm.clone();
        let surfs = std::mem::take(&mut ex.brep.surfs);
        (r, (ex.brep.body, rn, asm, surfs))
    });
    let (body, renorm, asm, surfs) = body;
    let mut out = result.to_json();
    // the snapshot depends on the document only (see view_cache.rs), so the final chain key finds it again
    // a run a time limit cut short has a partial body that is not the document's: it neither reads nor fills the snapshot cache
    let cut_short = result.errors.iter().any(|e| e.error.code.ends_with("BudgetExceeded"));
    // per-feature build times: on request, and always when a limit cut the run short (to show which feature was slow)
    if opts.feature_times || cut_short {
        out.push("featureTimes", result.feature_times_json());
    }
    let view_key = if use_cache && run_n > 0 && !cut_short { final_key } else { None };
    let tess_before = ck_tess::mesh::face_cache_stats();
    let mut view_hit = false;
    // `noView`: the caller already holds the view of this very document (a preview it is now committing) and only wants the
    // kernel's tag state and the errors, so the snapshot (meshes, edges) is skipped and `body` / `surfaces` stay empty
    let lite = flag("noView");
    cx.span(SNAPSHOT_LABEL, |cx| {
        if lite {
            return;
        }
        let cached = view_key.and_then(|k| view_cache::with(|c| c.get(&k)));
        if let Some(v) = cached {
            view_hit = true;
            if let Some(bv) = &v.body {
                set_body(&mut out, attach_mesh(bv.json.clone(), &bv.mesh, cx));
            }
            let sj = v.surfaces.iter().map(|(id, bv)| Json::Arr(vec![Json::Str(id.clone()), attach_mesh(bv.json.clone(), &bv.mesh, cx)])).collect();
            set_key(&mut out, "surfaces", Json::Arr(sj));
            return;
        }
        let tess_of = |b: &Body| if use_cache { ck_tess::mesh::tessellate_memo(b) } else { ck_tess::mesh::tessellate(b) };
        let mut keep = view_cache::View { body: None, surfaces: vec![] };
        // room left in the snapshot cache: a snapshot larger than the whole cap is not stored, so it is not copied either
        // (the copy of a very large assembly's wire JSON is a large part of the reply's peak memory)
        let mut room = view_key.map(|_| view_cache::with(|c| c.cap()));
        let mut fits = |json: &Json, mesh: &ck_tess::mesh::Mesh| {
            let b = view_cache::body_bytes(json, mesh);
            room = room.and_then(|r| r.checked_sub(b));
            room.is_some()
        };
        if let Some(b) = &body {
            let t = cx.trace.begin(String::new());
            let tess = tess_of(b);
            cx.trace.relabel(&t, format!("tessellate {} faces → {} triangles", b.num_faces(), tess.mesh.tri_face.len()));
            cx.trace.end(t);
            let json = body_static(b, &tess, &renorm);
            if fits(&json, &tess.mesh) {
                set_body(&mut out, attach_mesh(json.clone(), &tess.mesh, cx));
                keep.body = Some(view_cache::BodyView { json, mesh: tess.mesh });
            } else {
                set_body(&mut out, attach_mesh(json, &tess.mesh, cx));
            }
        }
        // surface bodies follow the solid body (buffer order is pinned)
        let mut sj = vec![];
        for (id, sb) in &surfs {
            let t = tess_of(sb);
            let mut json = body_static(sb, &t, &(vec![(0, sb.faces.len())], vec![]));
            mark_surface_faces(&mut json);
            if fits(&json, &t.mesh) {
                sj.push(Json::Arr(vec![Json::Str(id.clone()), attach_mesh(json.clone(), &t.mesh, cx)]));
                keep.surfaces.push((id.clone(), view_cache::BodyView { json, mesh: t.mesh }));
            } else {
                sj.push(Json::Arr(vec![Json::Str(id.clone()), attach_mesh(json, &t.mesh, cx)]));
            }
        }
        set_key(&mut out, "surfaces", Json::Arr(sj));
        if let (Some(k), Some(_)) = (view_key, room) {
            view_cache::with(|c| c.put(k, keep));
        }
    });
    let tess_after = ck_tess::mesh::face_cache_stats();
    if want_stats {
        let (reused, total) = stats;
        let (entries, bytes, cap, st) = regen_cache::with(|c| (c.len(), c.bytes(), c.cap(), c.stats));
        let j = Obj::new()
            .put("enabled", use_cache)
            .put("reusedFeatures", reused as f64)
            .put("ranFeatures", (total - reused) as f64)
            .put("fullHit", use_cache && total > 0 && reused == total)
            .put("entries", entries as f64)
            .put("bytes", bytes as f64)
            .put("cap", cap as f64)
            .put("lookups", st.lookups as f64)
            .put("hits", st.hits as f64)
            .put("stored", st.stored as f64)
            .put("evicted", st.evicted as f64)
            .put("skipped", st.skipped as f64)
            .put("viewHit", view_hit)
            .put("tessFaceLookups", (tess_after.lookups - tess_before.lookups) as f64)
            .put("tessFaceHits", (tess_after.hits - tess_before.hits) as f64)
            .put("tessEntries", tess_after.entries as f64)
            .put("tessBytes", tess_after.bytes as f64)
            .put("viewEntries", view_cache::with(|c| c.len()) as f64)
            .put("viewBytes", view_cache::with(|c| c.bytes()) as f64)
            .build();
        if let Json::Obj(kv) = &mut out {
            kv.push(("cacheStats".into(), j));
        }
    }
    // Additive: a document written by a newer build still regens; the reply
    // then says so. Replies of files this kernel knows stay byte-identical.
    if part.version > PART_VERSION {
        out.push("partVersionNewer", Obj::new().put("file", part.version as f64).put("kernel", PART_VERSION as f64).build());
    }
    // surface bodies (surfaceExtrude, blendSurface, ...) are kept beside the solid body so that `step` writes them too; a
    // document of surface bodies only has an empty solid body
    let state = if body.is_some() || !surfs.is_empty() {
        let sketches = std::mem::take(&mut result.sketches);
        let body = body.unwrap_or_else(Body::new);
        State { has_body: true, data: Some(Box::new(Snapshot { body, sketches, asm, heal_base: None, surfaces: surfs, ends: ck_model::features::press_pull::moving_ends(&part) })) }
    } else {
        State::empty()
    };
    Ok((out, state))
}

/// Healing options of an import / heal request: `heal: "off"` disables it;
/// `heal: {tol, sew, fixSmall, fixOrientation, tolerant, cap}` or the flat
/// `healTolerance` (cap on edge / vertex tolerances, mm) tune it. `None` = off.
fn heal_opts(msg: &Json) -> Option<ck_heal::HealOpts> {
    let h = msg.get("heal");
    if matches!(h, Some(Json::Bool(false))) || h.and_then(Json::as_str) == Some("off") {
        return None;
    }
    let o = h.filter(|h| h.is_obj());
    let f = |k: &str| o.and_then(|o| o.get_f64(k));
    let b = |k: &str| o.and_then(|o| o.get_bool(k)).unwrap_or(true);
    let mut ho = ck_heal::HealOpts::new(f("tol").unwrap_or(1e-4));
    ho.sew = b("sew");
    ho.fix_small = b("fixSmall");
    ho.fix_orientation = b("fixOrientation");
    ho.tolerant = b("tolerant");
    ho.cap = f("cap").or_else(|| msg.get_f64("healTolerance")).unwrap_or(ck_check::DEFAULT_TOL_CAP);
    Some(ho)
}

/// `importStep`: STEP text -> the tag's body (regen-style result: `body`,
/// `errors` as `["import", {code, params:{entity, message}}]`, plus
/// `import:{solids, faces, unitScale, warnings}`).
fn import_hook(cx: &mut Cx, _name: &str, data: &str) -> Result<(Json, Option<State>), String> {
    let mut out = ck_server::session::empty_regen_result();
    match ck_io::step::read_step(data) {
        Err(e) => {
            set_key(&mut out, "errors", Json::Arr(vec![import_err_json(&e)]));
            Ok((out, None))
        }
        Ok(imp) => Ok(import_imported(cx, out, imp, vec![])),
    }
}

/// `["import", {code, params}]` of a reader error or warning (`message` and `entity`, plus cause, action and severity from
/// the registry).
fn import_err_json(e: &ck_io::step::ImportError) -> Json {
    let params = Json::Obj(ck_model::messages::import_params(e.code, &e.message, e.entity, ck_model::messages::Sev::Error));
    Json::Arr(vec![Json::Str("import".into()), Obj::new().put("code", e.code).put("params", params).build()])
}

/// What a reader that fills the STEP reader's `Imported` (STEP, BRep text) reports: each part judged on its own (a valid
/// solid joins the body, anything else is a surface body), `import:{solids, faces, unitScale, warnings, parts, heal?}` plus
/// `extra` keys of the format.
fn import_imported(cx: &mut Cx, out: Json, imp: ck_io::step::Imported, extra: Vec<(String, Json)>) -> (Json, Option<State>) {
    let (solids, scale) = (imp.solids, imp.length_scale);
    let warnings = Json::Arr(imp.warnings.iter().map(import_err_json).collect());
    let ho = heal_opts(cx.msg);
    // what healing did, measured over the whole file before the parts are sorted
    let heal_info = ho.as_ref().map(|ho| {
        let mut b = imp.body.clone();
        ck_topo::region::rebuild_lumps(&mut b);
        let rep = ck_heal::heal_with(&mut b, ho);
        Obj::new().put("fixed", rep.fixed.len() as f64).put("remaining", rep.remaining.len() as f64).put("toleranceUsed", ck_check::tolerance_used(&b)).build()
    });
    // each part on its own: a valid solid joins the body, anything else is a surface body of its faces (never a half-built solid)
    let r = ck_model::features::import_step::sort_step(imp, None, ho.as_ref());
    let mut parts = ck_model::features::import_step::parts_json("import", &r.sorted.parts);
    if let Json::Arr(items) = &mut parts {
        for (item, col) in items.iter_mut().zip(&r.part_colors) {
            if let (Json::Obj(kv), Some([cr, cg, cb])) = (item, col) {
                kv.push(("color".into(), Json::Arr(vec![Json::Num(*cr), Json::Num(*cg), Json::Num(*cb)])));
            }
        }
    }
    let surfaces: Vec<(String, Body)> = r.sorted.surfaces.into_iter().map(|(k, b)| (ck_model::features::import_step::surface_id("import", k), b)).collect();
    let body = r.sorted.solid;
    let faces = body.num_faces() + surfaces.iter().map(|s| s.1.num_faces()).sum::<usize>();
    let mut info = Obj::new().put("solids", solids as f64).put("faces", faces as f64).put("unitScale", scale).put("warnings", warnings).put("parts", parts).build();
    if let (Json::Obj(kv), Some(h)) = (&mut info, heal_info) {
        kv.push(("heal".into(), h));
    }
    if let Json::Obj(kv) = &mut info {
        kv.extend(extra);
    }
    import_reply(cx, out, body, surfaces, info)
}

/// `importBrep`: OCCT BRep text (the `.brp` shapes inside an FCStd document) -> the tag's body. The reply is `importStep`'s
/// (`body`, `surfaces`, `errors`, `warnings`, `import:{solids, faces, unitScale, warnings, parts, heal?}`) plus, in `import`,
/// `format:"brep"`, `root` (what the root shape is) and `sourceIndex:{faces, edges}`: the file's own numbering of faces and
/// edges (OCCT's map order, which FreeCAD's `Face<n>` / `Edge<n>` follow) with the id each face has in the body.
/// Options: `data` (the text), `heal` as for `importStep`, `unit` (only millimetres: the text has no units; a document
/// scales its bodies itself).
fn import_brep_hook(cx: &mut Cx, _name: &str, data: &str) -> Result<(Json, Option<State>), String> {
    let mut out = ck_server::session::empty_regen_result();
    let refuse = |out: &mut Json, e: ck_io::step::ImportError| {
        set_key(out, "errors", Json::Arr(vec![import_err_json(&e)]));
    };
    let unit_ok = match cx.msg.get("unit") {
        None | Some(Json::Null) => true,
        Some(Json::Str(s)) => matches!(s.as_str(), "mm" | "millimetre" | "millimeter"),
        Some(j) => j.as_f64() == Some(1.0),
    };
    if !unit_ok {
        refuse(&mut out, ck_io::step::ImportError::new("brepUnit", None, "BRep text has no units and is read as millimetres; only unit \"mm\" (or 1) is accepted"));
        return Ok((out, None));
    }
    match ck_io::brep_text::read_brep(data) {
        Err(e) => {
            refuse(&mut out, e);
            Ok((out, None))
        }
        Ok(mut r) => {
            // the file's own tolerances are on the vertices and edges already; measure the rest the way a native import does
            ck_topo::region::rebuild_lumps(&mut r.imported.body);
            ck_heal::heal_with(&mut r.imported.body, &ck_heal::tolerant_only());
            let f3 = |p: [f64; 3]| Json::Arr(p.iter().map(|&x| Json::Num(if x.is_finite() { x } else { 0.0 })).collect());
            let faces = Json::Arr(
                r.faces
                    .iter()
                    .map(|f| {
                        let o = Obj::new().put("index", f.index as f64).put("id", f.name.as_str()).put("part", f.part as f64).put("kind", f.kind);
                        match &f.status {
                            Ok(_) => o.put("status", "built").build(),
                            Err(m) => o.put("status", "refused").put("reason", m.as_str()).build(),
                        }
                    })
                    .collect(),
            );
            let edges = Json::Arr(
                r.edges
                    .iter()
                    .map(|e| {
                        Obj::new()
                            .put("index", e.index as f64)
                            .put("faces", Json::Arr(e.faces.iter().map(|&f| Json::Num(f as f64)).collect()))
                            .put("mid", f3(e.mid))
                            .put("start", f3(e.start))
                            .put("end", f3(e.end))
                            .put("kind", e.kind)
                            .put("length", e.length)
                            .put("degenerate", e.degenerate)
                            .build()
                    })
                    .collect(),
            );
            let extra = vec![
                ("format".to_string(), Json::Str("brep".into())),
                ("root".to_string(), Json::Str(r.root.into())),
                ("freeCurves".to_string(), Json::Num(r.free_curves as f64)),
                ("sourceIndex".to_string(), Obj::new().put("faces", faces).put("edges", edges).build()),
            ];
            Ok(import_imported(cx, out, r.imported, extra))
        }
    }
}

/// Standard base64 (also accepts url-safe letters, whitespace and a `data:...;base64,` prefix).
pub(crate) fn base64_decode(s: &str, what: &str) -> Result<Vec<u8>, String> {
    let s = s.find("base64,").map_or(s, |i| &s[i + 7..]);
    let mut out = Vec::with_capacity(s.len() / 4 * 3);
    let (mut acc, mut nb) = (0u32, 0u32);
    for c in s.bytes() {
        let v = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' | b'-' => 62,
            b'/' | b'_' => 63,
            b'=' | b' ' | b'\n' | b'\r' | b'\t' => continue,
            _ => return Err(format!("{what}: data is not base64 (byte 0x{c:02x})")),
        };
        acc = (acc << 6) | v as u32;
        nb += 6;
        if nb >= 8 {
            nb -= 8;
            out.push((acc >> nb) as u8);
            acc &= (1 << nb) - 1;
        }
    }
    Ok(out)
}

/// `importSldprt`: base64 of a SolidWorks part file -> the tag's body (result shaped like `importStep`: `body`,
/// `errors` as `["import", {code, params:{message}}]`, plus `import:{format, solids, faces, unitScale, container,
/// schema, approximations, notes}` and the file's metadata (`features`, `configurations`, `material`, properties, `units`,
/// `versions`, `thumbnail`, `faceAttributes`, `bodyAttributes`; see book/src/io/sldprt.md). A file whose body cannot be
/// imported still answers its metadata in `import` when the container opens.
fn import_sldprt_hook(cx: &mut Cx) -> Result<(Json, Option<State>), String> {
    let data = cx.msg.get_str("data").unwrap_or("").to_string();
    let name = cx.msg.get_str("name").unwrap_or("part").to_string();
    let mut out = ck_server::session::empty_regen_result();
    let bytes = base64_decode(&data, "importSldprt")?;
    match ck_sldprt::import_sldprt(&bytes) {
        Err(e) => {
            let err = Json::Arr(vec![Json::Str("import".into()), Obj::new().put("code", e.code).put("params", Obj::new().put("message", e.message.as_str()).build()).build()]);
            set_key(&mut out, "errors", Json::Arr(vec![err]));
            if let Ok(meta) = ck_sldprt::read_meta(&bytes) {
                let info = sldprt_meta_json(Obj::new().put("format", "sldprt").put("name", name.as_str()).put("swMassProps", sw_mass_json(&meta.mass)), &meta, None).build();
                if let Json::Obj(kv) = &mut out {
                    kv.push(("import".into(), info));
                }
            }
            Ok((out, None))
        }
        Ok(imp) => {
            let parasolid = imp.parasolid_version();
            let (body, surfaces, parts) = sort_sldprt(imp.body, &imp.parts, &imp.part_names);
            let approx = imp.approx.iter().map(|a| Obj::new().put("what", a.what.as_str()).put("maxErrorMm", a.max_err_mm).build()).collect();
            let info = Obj::new()
                .put("swMassProps", sw_mass_json(&imp.sw_mass))
                .put("format", "sldprt")
                .put("name", name.as_str())
                .put("solids", imp.solids as f64)
                .put("faces", (body.num_faces() + surfaces.iter().map(|s| s.1.num_faces()).sum::<usize>()) as f64)
                .put("parts", parts)
                .put("unitScale", imp.unit_scale)
                .put("container", if imp.container == ck_sldprt::Kind::Modern { "modern" } else { "ole2" })
                .put("schema", imp.schema.as_str())
                .put("stream", imp.stream.as_str())
                .put("nodes", imp.nodes as f64)
                .put("approximations", Json::Arr(approx))
                .put("notes", Json::Arr(imp.notes.iter().map(|n| Json::Str(n.clone())).collect()));
            let info = sldprt_meta_json(info, &imp.meta, parasolid)
                .put("faceAttributes", Json::Arr(imp.face_tags.iter().map(face_tag_json).collect()))
                .put("bodyAttributes", Json::Arr(imp.body_tags.iter().map(body_tag_json).collect()))
                .build();
            Ok(import_reply(cx, out, body, surfaces, info))
        }
    }
}

/// `importXt`: base64 of a Parasolid `.x_t` / `.x_b` file -> the tag's body (result shaped like `importSldprt`: `body`,
/// `surfaces`, `errors`, `warnings`, plus `import:{format:"xt", encoding, name, schema, versions, solids, sheets, faces,
/// unitScale, nodes, parts, approximations, notes, faceAttributes, bodyAttributes}`; see book/src/io/parasolid.md).
fn import_xt_hook(cx: &mut Cx) -> Result<(Json, Option<State>), String> {
    let data = cx.msg.get_str("data").unwrap_or("").to_string();
    let name = cx.msg.get_str("name").unwrap_or("part").to_string();
    let mut out = ck_server::session::empty_regen_result();
    let bytes = base64_decode(&data, "importXt")?;
    let imp = match ck_sldprt::import_xt(&bytes) {
        Ok(i) => i,
        Err(e) => {
            let err = Json::Arr(vec![Json::Str("import".into()), Obj::new().put("code", e.code).put("params", Obj::new().put("message", e.message.as_str()).build()).build()]);
            set_key(&mut out, "errors", Json::Arr(vec![err]));
            return Ok((out, None));
        }
    };
    let version = ck_sldprt::parasolid_version(&imp.schema);
    let (body, surfaces, parts) = sort_sldprt(imp.body, &imp.parts, &imp.part_names);
    let approx = imp.approx.iter().map(|a| Obj::new().put("what", a.what.as_str()).put("maxErrorMm", a.max_err_mm).build()).collect();
    let info = Obj::new()
        .put("format", "xt")
        .put("encoding", if imp.text { "text" } else { "binary" })
        .put("name", name.as_str())
        .put("schema", imp.schema.as_str())
        .put(
            "versions",
            Obj::new()
                .put("parasolid", version.as_ref().map_or(Json::Null, |v| Json::Str(v.1.clone())))
                .put("parasolidModeller", version.as_ref().map_or(Json::Null, |v| Json::Num(v.0 as f64)))
                .build(),
        )
        .put("solids", imp.solids as f64)
        .put("sheets", imp.sheets as f64)
        .put("faces", (body.num_faces() + surfaces.iter().map(|s| s.1.num_faces()).sum::<usize>()) as f64)
        .put("unitScale", ck_sldprt::build::SCALE)
        .put("nodes", imp.nodes as f64)
        .put("parts", parts)
        .put("approximations", Json::Arr(approx))
        .put("notes", Json::Arr(imp.notes.iter().map(|n| Json::Str(n.clone())).collect()))
        .put("faceAttributes", Json::Arr(imp.face_tags.iter().map(face_tag_json).collect()))
        .put("bodyAttributes", Json::Arr(imp.body_tags.iter().map(body_tag_json).collect()))
        .build();
    Ok(import_reply(cx, out, body, surfaces, info))
}

/// `builtExport`: see `ck_server::geometry::built_export`.
fn built_export_hook(cx: &mut Cx) -> Result<Json, String> {
    let only = cx.msg.get_str("feature").map(str::to_string);
    let entries = ck_model::features::built_cache::kept()
        .into_iter()
        .filter(|e| only.as_ref().is_none_or(|f| *f == e.feature))
        .map(|e| {
            let mut o = Obj::new()
                .put("feature", e.feature.as_str())
                .put("key", e.key.as_str())
                .put("source", if e.source == ck_model::features::built_cache::Source::Built { "built" } else { "saved" })
                .put("data", ck_text::base64_encode(&e.bytes).as_str());
            if let Some(r) = &e.rejected {
                o = o.put("rejected", r.as_str());
            }
            o.build()
        })
        .collect();
    Ok(Obj::new().put("ok", true).put("entries", Json::Arr(entries)).build())
}

/// `sldprtHistory`: base64 of a SolidWorks part file -> `{ok, part, complete, outcome}` when the feature history rebuilds
/// (`part`: a `ck-part` document; `complete`: it covers the whole history, else the document ends in an `importBody`
/// feature that stands for the rest of the file; `kept`: how many of the file's steps are in it as the file's own solids,
/// `importBody` features with `state`; the file is in `blobs` for both), else `{ok:false, reason, detail, outcome?}` (`reason`:
/// `import` the file cannot be read, `noHistory` nothing could be read back, `notEditable`). Never an error reply for a
/// file that does not rebuild: the caller keeps `importSldprt`. Read only. Every answer for a file that could be read
/// also holds `read`: `{bodies, solids, sheets, faces, bodyNames, features, sketches, stream, notes}`, what the file gave
/// (so a file with no history to rebuild still says what it holds).
fn sldprt_history_hook(cx: &mut Cx) -> Result<Json, String> {
    let data = cx.msg.get_str("data").unwrap_or("").to_string();
    let bytes = base64_decode(&data, "sldprtHistory")?;
    let no = |reason: &str, detail: String, outcome: Option<Json>| {
        Obj::new().put("ok", false).put("reason", reason).put("detail", detail.as_str()).put("outcome", outcome.unwrap_or(Json::Null)).build()
    };
    let imp = match ck_sldprt::import_sldprt(&bytes) {
        Ok(i) => i,
        Err(e) => return Ok(no("import", format!("{}: {}", e.code, e.message), None)),
    };
    let out = ck_swedit::rebuild_history(&ck_swedit::Tagged::from_import(&imp));
    let summary = out.json();
    // what the file gave, whatever became of its history: a reader that gets no feature can say what it did read
    let named: Vec<Json> = imp.part_names.iter().flatten().take(200).map(|n| Json::Str(n.clone())).collect();
    let read = Obj::new()
        .put("bodies", imp.parts.len() as f64)
        .put("solids", imp.solids as f64)
        .put("sheets", imp.sheets as f64)
        .put("faces", imp.body.num_faces() as f64)
        .put("bodyNames", Json::Arr(named))
        .put("features", imp.meta.features.len() as f64)
        .put("sketches", imp.sketches.as_ref().map_or(0, |s| s.sketches.len()) as f64)
        .put("stream", imp.stream.as_str())
        .put("notes", Json::Arr(imp.notes.iter().map(|n| Json::Str(n.clone())).collect()))
        .build();
    let with_read = |j: Json| match j {
        Json::Obj(mut kv) => {
            kv.push(("read".into(), read.clone()));
            Json::Obj(kv)
        }
        j => j,
    };
    if !out.editable() {
        let why = out.fallback.clone().unwrap_or_else(|| "no feature could be read back".to_string());
        return Ok(with_read(no(if out.features.is_empty() { "noHistory" } else { "notEditable" }, why, Some(summary))));
    }
    let complete = out.prefix == 0;
    let kept = out.steps.iter().filter(|s| s.status == ck_swedit::Status::Kept).count();
    Ok(with_read(Obj::new().put("ok", true).put("complete", complete).put("kept", kept as f64).put("part", out.part_json(Some(&bytes))).put("outcome", summary).build()))
}

/// The mass properties SolidWorks stored in the file (mm^3, mm^2, kg, mm), an independent check of the body.
fn sw_mass_json(m: &Option<ck_sldprt::SwMassProps>) -> Json {
    match m {
        Some(m) => Obj::new()
            .put("volumeMm3", m.volume_m3 * 1e9)
            .put("areaMm2", m.area_m2 * 1e6)
            .put("massKg", m.mass_kg)
            .put("comMm", Json::Arr(m.com_m.iter().map(|x| Json::Num(x * 1e3)).collect()))
            .build(),
        None => Json::Null,
    }
}

fn body_tag_json(b: &ck_sldprt::BodyTag) -> Json {
    Obj::new()
        .put("xtBody", b.xt_body)
        .put("density", b.density.map_or(Json::Null, Json::Num))
        .put("lastFeatureId", b.last_feature.map_or(Json::Null, |v| Json::Num(v as f64)))
        .put("name", b.name.as_ref().map_or(Json::Null, |n| Json::Str(n.clone())))
        .build()
}

fn face_tag_json(t: &ck_sldprt::FaceTag) -> Json {
    let num = |v: Option<i64>| v.map_or(Json::Null, |v| Json::Num(v as f64));
    Obj::new()
        .put("face", t.face.as_str())
        .put("xtFace", t.xt_face)
        .put("part", t.part as f64)
        .put("colour", t.colour.map_or(Json::Null, |c| Json::Arr(c.iter().map(|v| Json::Num(*v)).collect())))
        .put("featureId", num(t.sw_id.as_ref().map(|s| s.feature)))
        .put("feature", t.feature.as_deref().map_or(Json::Null, |n| Json::Str(n.to_string())))
        .put("kind", num(t.sw_id.as_ref().map(|s| s.kind)))
        .put("local", num(t.sw_id.as_ref().and_then(|s| s.local)))
        .build()
}

/// The metadata keys of an `importSldprt` reply (every key always present; `null` or `[]` when the file lacks the stream).
fn sldprt_meta_json(o: Obj, m: &ck_sldprt::SwMeta, parasolid: Option<(u32, String)>) -> Obj {
    let s = |v: &Option<String>| v.as_deref().map_or(Json::Null, |x| Json::Str(x.to_string()));
    let props = |v: &[(String, String)]| Json::Arr(v.iter().map(|(n, x)| Obj::new().put("name", n.as_str()).put("value", x.as_str()).build()).collect());
    let features = m
        .features
        .iter()
        .map(|f| {
            let dims = f.dims.iter().map(|d| Obj::new().put("name", d.name.as_str()).put("text", d.text.as_str()).put("value", d.value.map_or(Json::Null, Json::Num)).build()).collect();
            Obj::new().put("id", f.id).put("name", f.name.as_str()).put("type", f.kind.as_str()).put("dimensions", Json::Arr(dims)).build()
        })
        .collect();
    let configs = m.configurations.iter().map(|c| Obj::new().put("name", c.name.as_str()).put("material", s(&c.material)).build()).collect();
    let material = m.material.as_ref().map_or(Json::Null, |x| Obj::new().put("name", x.name.as_str()).put("densityKgM3", x.density_kg_m3.map_or(Json::Null, Json::Num)).build());
    let units = m.units.as_ref().map_or(Json::Null, |u| {
        Obj::new().put("system", s(&u.system)).put("length", s(&u.length)).put("angle", s(&u.angle)).put("lengthDecimals", u.length_decimals.map_or(Json::Null, |v| Json::Num(v as f64))).build()
    });
    let versions = Obj::new()
        .put("solidworks", m.sw_version.map_or(Json::Null, |v| Json::Num(v as f64)))
        .put("solidworksRelease", m.sw_release().map_or(Json::Null, |v| Json::Num(v as f64)))
        .put("parasolid", parasolid.as_ref().map_or(Json::Null, |p| Json::Str(p.1.clone())))
        .put("parasolidModeller", parasolid.as_ref().map_or(Json::Null, |p| Json::Num(p.0 as f64)))
        .build();
    let thumb = m.thumbnail.as_ref().map_or(Json::Null, |t| Obj::new().put("mime", "image/png").put("width", t.width).put("height", t.height).put("base64", ck_text::base64_encode(&t.png)).build());
    o.put("features", Json::Arr(features))
        .put("configurations", Json::Arr(configs))
        .put("material", material)
        .put("customProperties", props(&m.custom_properties))
        .put("configurationProperties", props(&m.config_properties))
        .put("units", units)
        .put("versions", versions)
        .put("thumbnail", thumb)
        .put("omittedForPrivacy", m.omitted)
}

/// `meshToSolid`: a triangle mesh -> the tag's body (ck-mesh: welded, checked, oriented, coplanar triangles merged into
/// planar faces, cylinders / cones / spheres refit where the facets fit them). Result shaped like `importSkp`: `body`,
/// `errors` as `["import", {code, params:{message, hint, ..}}]` on a refusal (the tag keeps its state), plus `import` (the
/// conversion report, docs/agent-queries.md "meshToSolid").
fn mesh_to_solid_hook(cx: &mut Cx) -> Result<(Json, Option<State>), String> {
    let name = cx.msg.get_str("name").unwrap_or("mesh").to_string();
    let mut out = ck_server::session::empty_regen_result();
    // opts.dryRun: the report and the triangles `opts.close` would invent, no body, the tag untouched
    if cx.msg.get("opts").and_then(|o| o.get_bool("dryRun")).unwrap_or(false) {
        match ck_mesh::request::run_preview(cx.msg) {
            Ok(rep) => {
                if let Json::Obj(kv) = &mut out {
                    kv.push(("dryRun".into(), Json::Bool(true)));
                    kv.push(("import".into(), ck_mesh::request::preview_json(&name, &rep)));
                }
            }
            Err(r) => {
                let err = Json::Arr(vec![Json::Str("import".into()), ck_mesh::request::refusal_json(&r)]);
                set_key(&mut out, "errors", Json::Arr(vec![err]));
            }
        }
        return Ok((out, None));
    }
    let conv = match ck_mesh::request::run(cx.msg) {
        Ok(c) => c,
        Err(r) => {
            let err = Json::Arr(vec![Json::Str("import".into()), ck_mesh::request::refusal_json(&r)]);
            set_key(&mut out, "errors", Json::Arr(vec![err]));
            return Ok((out, None));
        }
    };
    let body = conv.body;
    let tess = ck_tess::mesh::tessellate(&body);
    set_body(&mut out, body_json(&body, &tess, cx, &(vec![], vec![])));
    let info = ck_mesh::request::report_json(&name, &body, &conv.report);
    if let Json::Obj(kv) = &mut out {
        kv.push(("import".into(), info));
    }
    let snap = Snapshot { body, sketches: vec![], asm: Default::default(), heal_base: None, surfaces: vec![], ends: vec![] };
    Ok((out, Some(State { has_body: true, data: Some(Box::new(snap)) })))
}

#[cfg(feature = "skp")]
/// `importSkp`: base64 of a SketchUp file -> the tag's body (planar faces with holes, shared edges). Result shaped like
/// `importStep`: `body`, `errors` as `["import", {code, params:{message, offset?}}]`, plus `import:{format, container,
/// version, units, faces, lumps, materials, faceMaterials, ...}`. Hidden geometry is skipped unless `opts.hidden`.
/// `opts.up` ('z' default | 'y' | 'yFlip') rotates the model, see docs/skp.md.
fn import_skp_hook(cx: &mut Cx) -> Result<(Json, Option<State>), String> {
    let data = cx.msg.get_str("data").unwrap_or("").to_string();
    let name = cx.msg.get_str("name").unwrap_or("model").to_string();
    let hidden = cx.msg.get("opts").and_then(|o| o.get_bool("hidden")).unwrap_or(false);
    let max_faces = cx.msg.get("opts").and_then(|o| o.get_f64("maxFaces")).filter(|v| *v >= 1.0).map(|v| v as usize);
    // opts.up: 'z' (default, as in the file), 'y' or 'yFlip'; anything else is a request error
    let up = match cx.msg.get("opts").and_then(|o| o.get_str("up")) {
        None => ck_skp::Up::Z,
        Some(u) => ck_skp::Up::parse(u).ok_or_else(|| format!("importSkp: opts.up must be \"z\", \"y\" or \"yFlip\", got {u:?}"))?,
    };
    let mut out = ck_server::session::empty_regen_result();
    let bytes = base64_decode(&data, "importSkp")?;
    let fail = |out: &mut Json, e: &ck_skp::SkpError| {
        let mut p = Obj::new().put("message", e.message.as_str());
        if let Some(o) = e.offset {
            p = p.put("offset", o as f64);
        }
        let err = Json::Arr(vec![Json::Str("import".into()), Obj::new().put("code", e.code).put("params", p.build()).build()]);
        set_key(out, "errors", Json::Arr(vec![err]));
    };
    let lim = ck_skp::Limits::default();
    let model = match ck_skp::parse_with(&bytes, &lim) {
        Ok(m) => m,
        Err(e) => {
            fail(&mut out, &e);
            return Ok((out, None));
        }
    };
    let opt = ck_skp::BakeOptions { include_hidden: hidden, keep_polygons: true, up, ..Default::default() };
    let scene = match ck_skp::bake(&model, &lim, &opt) {
        Ok(s) => s,
        Err(e) => {
            fail(&mut out, &e);
            return Ok((out, None));
        }
    };
    let mut bopt = ck_skp::body::BodyOptions::default();
    if let Some(m) = max_faces {
        bopt.max_faces = m;
    }
    let sb = match ck_skp::body::build_body(&scene, &bopt) {
        Ok(b) => b,
        Err(e) => {
            fail(&mut out, &e);
            return Ok((out, None));
        }
    };
    let body = sb.body;
    let parts = skp_parts(&body);
    let tess = ck_tess::mesh::tessellate(&body);
    set_body(&mut out, body_json(&body, &tess, cx, &(vec![], vec![])));
    let materials = Json::Arr(
        sb.materials
            .iter()
            .map(|m| {
                Obj::new()
                    .put("color", Json::Arr(m.rgb.iter().map(|c| Json::Num(*c as f64)).collect()))
                    .put("opacity", m.opacity as f64)
                    .put("doubleSided", m.double_sided)
                    .put("textured", m.texture.is_some())
                    .build()
            })
            .collect(),
    );
    let (lo, hi) = body.bbox();
    let info = Obj::new()
        .put("format", "skp")
        .put("name", name.as_str())
        .put("container", if model.container == ck_skp::Container::Vff { "modern" } else { "classic" })
        .put("version", model.version.as_str())
        .put("units", model.units.as_deref().map_or(Json::Null, |u| Json::Str(u.to_string())))
        .put("unitScale", ck_skp::scene::INCHES_TO_MM)
        .put("up", up.name())
        .put("upMatrix", Json::Arr(up.matrix().iter().flatten().map(|v| Json::Num(*v)).collect()))
        .put("faces", body.num_faces() as f64)
        .put("lumps", body.num_lumps() as f64)
        .put("parts", parts)
        .put("openEdges", sb.open_edges as f64)
        .put("nonManifoldEdges", sb.non_manifold_edges as f64)
        .put("skippedFaces", sb.skipped_faces as f64)
        .put("hiddenSkipped", scene.stats.skipped_hidden as f64)
        .put("definitions", model.definitions.len() as f64)
        .put("instances", scene.stats.instances as f64)
        .put("materials", materials)
        .put("faceMaterials", Json::Arr(sb.face_materials.iter().map(|m| Json::Num(*m as f64)).collect()))
        .put("bboxMm", Json::Arr([lo.x, lo.y, lo.z, hi.x, hi.y, hi.z].iter().map(|v| Json::Num(*v)).collect()))
        .put("warnings", Json::Arr(model.warnings.iter().map(|w| Json::Str(format!("{}: {}", w.code, w.message))).chain(scene.warnings.iter().map(|w| Json::Str(w.clone()))).collect()))
        .build();
    if let Json::Obj(kv) = &mut out {
        kv.push(("import".into(), info));
    }
    let snap = Snapshot { body, sketches: vec![], asm: Default::default(), heal_base: None, surfaces: vec![], ends: vec![] };
    Ok((out, Some(State { has_body: true, data: Some(Box::new(snap)) })))
}

/// `importF3d`: a Fusion 360 file (`.f3d` / `.f3z`) or one `.smb` / `.smbh` ASM body blob -> the tag's bodies. Result
/// shaped like `importSldprt`: `body` (the valid closed solids, a lump each), `surfaces` (every other ASM body as the surface body of
/// the faces that were read), `errors` as `["import", {code, params:{message}}]` when the file cannot be read, the `importStepParts`
/// warning when a body is not a solid, plus `import:{format, name, container, unitScale, blobs, solids, surfaces, refused, faces,
/// facesTotal, parts, report, skippedFaces}`. `report` says in plain words what was read and what was left out; `opts.history` also
/// reads the history blob (`.smbh`) of a body that is saved as a plain blob too (both hold the same bodies). See docs/f3d.md.
///
/// This module has no decoder (docs/f3d-lazy.md): the request carries either `decoded` (`{solid, surfaces, info}`, what
/// ck_f3d.wasm's `decodeF3d` answers: bodies in the lossless `ck_topo::codec` form as base64), or `data` (the file's bytes as
/// base64), which only a build with feature `f3d` can decode; without it the reply is the error `f3d.decoderMissing`.
fn import_f3d_hook(cx: &mut Cx) -> Result<(Json, Option<State>), String> {
    let name = cx.msg.get_str("name").unwrap_or("model").to_string();
    let mut out = ck_server::session::empty_regen_result();
    if let Some(d) = cx.msg.get("decoded") {
        let body_of = |b64: &str, what: &str| -> Result<Body, String> {
            let bytes = base64_decode(b64, what)?;
            ck_topo::codec::decode(&bytes).map_err(|e| format!("{what}: {e}"))
        };
        let solid = body_of(d.get_str("solid").ok_or("importF3d: decoded.solid is required")?, "importF3d decoded.solid")?;
        let mut surfaces = vec![];
        for s in d.get("surfaces").and_then(|s| s.as_arr()).unwrap_or(&[]) {
            let (Some(id), Some(b)) = (s.as_arr().and_then(|a| a.first()).and_then(|v| v.as_str()), s.as_arr().and_then(|a| a.get(1)).and_then(|v| v.as_str())) else {
                return Err("importF3d: decoded.surfaces must be [[id, base64], ...]".to_string());
            };
            surfaces.push((id.to_string(), body_of(b, "importF3d decoded.surfaces")?));
        }
        let info = d.get("info").cloned().ok_or("importF3d: decoded.info is required")?;
        return Ok(import_reply(cx, out, solid, surfaces, info));
    }
    #[cfg(feature = "f3d")]
    {
        let data = cx.msg.get_str("data").unwrap_or("").to_string();
        let bytes = base64_decode(&data, "importF3d")?;
        let o = cx.msg.get("opts");
        let opts = ck_wasm_f3d::Options { history: o.and_then(|o| o.get_bool("history")).unwrap_or(false), all_bodies: o.and_then(|o| o.get_bool("allBodies")).unwrap_or(false) };
        match ck_wasm_f3d::decode(&bytes, &name, &opts) {
            Ok(d) => Ok(import_reply(cx, out, d.solid, d.surfaces, d.info)),
            Err(e) => {
                set_key(&mut out, "errors", import_error_list(&e.code, &e.message));
                Ok((out, None))
            }
        }
    }
    #[cfg(not(feature = "f3d"))]
    {
        let _ = name;
        set_key(
            &mut out,
            "errors",
            import_error_list("f3d.decoderMissing", "this kernel has no Fusion 360 decoder: decode the file with the separate ck_f3d.wasm (decodeF3d) and send the result as `decoded`"),
        );
        Ok((out, None))
    }
}

/// `[["import", {code, params:{message}}]]`: the structured error the importers answer with.
fn import_error_list(code: &str, message: &str) -> Json {
    Json::Arr(vec![Json::Arr(vec![Json::Str("import".into()), Obj::new().put("code", code).put("params", Obj::new().put("message", message).build()).build()])])
}

/// `importSat`: ACIS SAT text -> body snapshot. Reply = regen-shaped result
/// (`errors`, `body`, ...) plus `import` {format, name, units, sheet, faces}.
fn import_sat_hook(cx: &mut Cx) -> Result<(Json, Option<State>), String> {
    let data = cx.msg.get_str("data").unwrap_or("").to_string();
    let name = cx.msg.get_str("name").unwrap_or("part").to_string();
    let mut out = ck_server::session::empty_regen_result();
    match ck_io::sat::import_sat(&data) {
        Err(e) => {
            // the shape the other importers use: ["import", {code, params}]
            let params = Obj::new()
                .put("message", e.detail.as_str())
                .put("entity", e.entity_id().map_or(Json::Null, Json::Str))
                .put("kind", e.kind.as_str())
                .put("line", e.line as f64)
                .build();
            let err = Json::Arr(vec![Json::Str("import".into()), Obj::new().put("code", e.code).put("params", params).build()]);
            set_key(&mut out, "errors", Json::Arr(vec![err]));
            Ok((out, None))
        }
        Ok(imp) => {
            let body = imp.body;
            let sm = &imp.summary;
            let skipped = sm.skipped.iter().fold(Obj::new(), |o, (k, n)| o.put(k.as_str(), *n as f64)).build();
            let tess = ck_tess::mesh::tessellate(&body);
            let renorm = (vec![], vec![]);
            set_body(&mut out, body_json(&body, &tess, cx, &renorm));
            if let Json::Obj(kv) = &mut out {
                kv.push((
                    "import".into(),
                    Obj::new()
                        .put("format", "sat")
                        .put("name", name.as_str())
                        .put("units", imp.units)
                        .put("sheet", imp.sheet)
                        .put("faces", body.num_faces() as f64)
                        .put("version", sm.version as f64)
                        .put("records", sm.records as f64)
                        .put("bodies", sm.bodies as f64)
                        .put("lumps", sm.lumps as f64)
                        .put("shells", sm.shells as f64)
                        .put("skipped", skipped)
                        .build(),
                ));
            }
            let state = State { has_body: true, data: Some(Box::new(Snapshot { body, sketches: vec![], asm: Default::default(), heal_base: None, surfaces: vec![], ends: vec![] })) };
            Ok((out, Some(state)))
        }
    }
}

/// The reply and state of an import: the solid body (`body`), the surface bodies (`surfaces: [[id, body], ..]`, faces
/// marked `meta.surface`) and `import` (with `parts`: what became of each part of the file).
fn import_reply(cx: &mut Cx, mut out: Json, body: Body, surfaces: Vec<(String, Body)>, info: Json) -> (Json, Option<State>) {
    let tess = ck_tess::mesh::tessellate(&body);
    set_body(&mut out, body_json(&body, &tess, cx, &(vec![], vec![])));
    let mut sj = vec![];
    for (id, sb) in &surfaces {
        let t = ck_tess::mesh::tessellate(sb);
        let mut json = body_static(sb, &t, &(vec![(0, sb.faces.len())], vec![]));
        mark_surface_faces(&mut json);
        sj.push(Json::Arr(vec![Json::Str(id.clone()), attach_mesh(json, &t.mesh, cx)]));
    }
    set_key(&mut out, "surfaces", Json::Arr(sj));
    // a part that did not come in as a solid is said on the reply itself (the same `[feature, {code, params}]` pair a regen
    // reports), not only inside `import.parts[].reasons`: a surface body has no volume and a client that looks at `errors`
    // alone would show nothing wrong
    let warning = import_parts_warning(&info);
    if let Json::Obj(kv) = &mut out {
        kv.push(("import".into(), info));
        if let Some(w) = warning {
            kv.push(("warnings".into(), Json::Arr(vec![w])));
        }
    }
    let has = body.num_faces() > 0 || !surfaces.is_empty();
    let snap = Snapshot { body, sketches: vec![], asm: Default::default(), heal_base: None, surfaces, ends: vec![] };
    (out, Some(State { has_body: has, data: Some(Box::new(snap)) }))
}

/// The `importStepParts` warning of an import whose `parts` (in `info`) are not all solids: `["import", {code, params}]`.
fn import_parts_warning(info: &Json) -> Option<Json> {
    let Some(Json::Arr(parts)) = info.get("parts") else { return None };
    let count = |o: &str| parts.iter().filter(|p| matches!(p.get("outcome"), Some(Json::Str(s)) if s == o)).count();
    let (solids, surfaces, refused) = (count("solid"), count("surface"), count("refused"));
    if surfaces + refused == 0 {
        return None;
    }
    let detail = format!("needs repair: {} of {} part(s) of the file are not valid solids and came in as surface bodies of the faces that could be read (or not at all); Repair Part (repairPart) can try to make them solids", surfaces + refused, parts.len());
    let params = Obj::new()
        .put("detail", detail.as_str())
        .put("solids", solids as f64)
        .put("surfaces", surfaces as f64)
        .put("refused", refused as f64)
        .put("parts", Json::Arr(parts.clone()))
        .build();
    Some(Json::Arr(vec![Json::Str("import".into()), Obj::new().put("code", ck_model::features::import_step::IMPORT_STEP_PARTS).put("params", params).build()]))
}

/// The parts of a SolidWorks import sorted like a STEP import's (`ck_heal::honest`): (solid body, surface bodies, `parts`).
fn sort_sldprt(body: Body, parts: &[ck_sldprt::build::PartRead], names: &[Option<String>]) -> (Body, Vec<(String, Body)>, Json) {
    // the same sorting as the `importBody` feature's, so an editable import's remainder is this body
    let s = ck_model::features::import_body::sort_sldprt_named(body, parts, names, "import", None);
    let parts = ck_model::features::import_step::parts_json("import", &s.parts);
    (s.solid, s.surfaces, parts)
}

#[cfg(feature = "skp")]
/// What each piece (connected set of faces) of a SketchUp model is: a valid closed solid, or a surface with the reasons.
/// A SketchUp model is a surface model, so the body keeps every piece; this says which of them could be modelled on as
/// solids. Pieces are listed in lump order, at most 200 (`solid` / `surface` count all).
fn skp_parts(body: &Body) -> Json {
    use ck_heal::honest::{self, PartIn};
    let ins: Vec<PartIn> = body
        .lump_ids()
        .enumerate()
        .map(|(k, l)| {
            let faces = ck_topo::mass::lump_faces(body, l);
            PartIn { label: format!("piece {}", k + 1), faces_total: faces.len(), faces, reasons: vec![] }
        })
        .collect();
    let s = honest::sort(body, &ins, ck_check::DEFAULT_TOL_CAP);
    let n = |o| s.parts.iter().filter(|p| p.outcome == o).count() as f64;
    let shown: Vec<_> = s.parts.iter().take(200).cloned().collect();
    let mut list = ck_model::features::import_step::parts_json("import", &shown);
    // a piece is not split out of the body: no surface id to name
    if let Json::Arr(a) = &mut list {
        for p in a {
            if let Json::Obj(kv) = p {
                kv.retain(|(k, _)| k != "surface");
            }
        }
    }
    Obj::new().put("solid", n(honest::Outcome::Solid)).put("surface", n(honest::Outcome::Surface)).put("list", list).build()
}

fn set_body(result: &mut Json, body: Json) {
    set_key(result, "body", body)
}

/// Faces of a surface body carry `meta.surface: true` (oracle).
fn mark_surface_faces(body: &mut Json) {
    let Json::Obj(kv) = body else { return };
    let Some((_, Json::Arr(faces))) = kv.iter_mut().find(|(k, _)| k == "faces") else { return };
    for f in faces {
        let Json::Obj(fk) = f else { continue };
        if let Some((_, Json::Obj(meta))) = fk.iter_mut().find(|(k, _)| k == "meta") {
            meta.push(("surface".into(), Json::Bool(true)));
        }
    }
}

fn set_key(result: &mut Json, key: &str, v: Json) {
    if let Json::Obj(kv) = result {
        if let Some(slot) = kv.iter_mut().find(|(k, _)| k == key) {
            slot.1 = v;
        }
    }
}

/// Wire `body`: `{box, faces, edges, silhouette, mesh}`. Buffer creation
/// order is pinned (positions 0, normals 1, mids 2, triFace 3, silhouette 4,
/// silhouette serialised first). GUESS: until ck-tess lands every mesh
/// buffer is EMPTY (the client gets a valid but invisible mesh; the oracle
/// sends 3 f32 per vertex in positions/normals/mids and one i32 face index
/// per triangle in triFace, non-indexed triangle soup).
fn body_json(b: &Body, tess: &ck_tess::mesh::Tess, cx: &mut Cx, renorm: &(Vec<(usize, usize)>, Vec<(usize, usize)>)) -> Json {
    attach_mesh(body_static(b, tess, renorm), &tess.mesh, cx)
}

/// The mesh buffers of a body: `silhouette` and `mesh`. Buffer creation order is pinned (positions, normals, mids,
/// triFace, silhouette), and the `body` buffers come before the `surfaces` ones.
fn attach_mesh(mut body: Json, m: &ck_tess::mesh::Mesh, cx: &mut Cx) -> Json {
    let positions = cx.bufs.f32(&m.positions);
    let normals = cx.bufs.f32(&m.normals);
    let mids = cx.bufs.f32(&m.mids);
    let tri_face = cx.bufs.i32(&m.tri_face);
    let silhouette = cx.bufs.f32(&m.silhouette);
    if let Json::Obj(kv) = &mut body {
        kv.push(("silhouette".into(), silhouette));
        kv.push((
            "mesh".into(),
            Obj::new().put("positions", positions).put("normals", normals).put("mids", mids).put("triFace", tri_face).build(),
        ));
    }
    body
}

/// Everything of the wire body except the mesh buffers.
fn body_static(b: &Body, tess: &ck_tess::mesh::Tess, renorm: &(Vec<(usize, usize)>, Vec<(usize, usize)>)) -> Json {
    let m = &tess.mesh;
    let mut kv = body_wire_with(b, &|f| renorm.0.iter().any(|r| (r.0..r.1).contains(&f.idx())));
    // The oracle box is the union of the f32 display-mesh positions and the
    // f64 edge polyline points (pinned: brep cyl/zeroDepth/rev90 boxes take
    // each coordinate from whichever source is more extreme).
    let mut bounds = m.bbox();
    for e in b.wire_edges() {
        for p in tess.edge_polyline(b, e) {
            bounds = Some(match bounds {
                None => (p, p),
                Some((lo, hi)) => (
                    ck_core::linalg::Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                    ck_core::linalg::Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
                ),
            });
        }
    }
    if let Some((lo, hi)) = bounds {
        let v = |p: ck_core::linalg::Vec3| Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)]);
        kv[0].1 = Obj::new().put("min", v(lo)).put("max", v(hi)).build();
    }
    if let Some(slot) = kv.iter_mut().find(|(k, _)| k == "edges") {
        slot.1 = b.edges_json(&|b, e| tess.edge_polyline(b, e));
        ck_model::features::renorm_edges(b, &mut slot.1, &|e| renorm.1.iter().any(|r| (r.0..r.1).contains(&e.idx())));
    }
    // additive: the body (lump) index of each face, parallel to `faces` (docs/spec-agent-interface.md "Body identity")
    kv.push(("faceBody".into(), Json::Arr(ck_topo::mass::face_bodies(b).into_iter().map(|i| Json::Num(i as f64)).collect())));
    // additive: the name of each body, indexed like `faceBody` (null when unnamed)
    kv.push(("bodyNames".into(), Json::Arr(ck_topo::mass::body_names(b).into_iter().map(|n| n.map_or(Json::Null, Json::Str)).collect())));
    Json::Obj(kv)
}

/// Opt-in repair after a feature: keep the healed body only when it has
/// fewer validator issues, and record a `healed` warning on the feature.
fn auto_heal(body: &mut Body, tol: f64, f: &ck_model::Feature, state: &mut regen::RegenState) {
    let before = ck_check::validate(body, tol).len();
    if before == 0 {
        return;
    }
    let mut c = body.clone();
    let rep = ck_heal::heal(&mut c, tol);
    if rep.fixed.is_empty() || rep.remaining.len() >= before {
        return;
    }
    *body = c;
    // the feature already reported something (a warning): that message is kept
    if state.result.errors.iter().any(|e| e.feature == f.id) {
        return;
    }
    let mut codes: Vec<&str> = rep.fixed.iter().map(|x| x.code).collect();
    codes.dedup();
    let err = regen::FeatureError::new("healed")
        .with("fixed", Json::Num(rep.fixed.len() as f64))
        .with("codes", Json::Arr(codes.into_iter().map(|c| Json::Str(c.into())).collect()))
        .with("remaining", Json::Num(rep.remaining.len() as f64));
    state.result.put_error(regen::RegenError { feature: f.id.clone(), error: err });
}

/// `heal`: repair the current body in place (`dryRun` leaves it alone). The
/// optional `damage` kind (see `ck_heal::damage::KINDS`) breaks a COPY first
/// and reports whether healing restored it: the `heal.repair` gate metric.
fn heal_query(cx: &mut Cx) -> Result<Json, String> {
    let tol = cx.msg.get_f64("tol").unwrap_or(1e-5);
    let damage = cx.msg.get_str("damage").map(str::to_string);
    let dry = cx.msg.get_bool("dryRun") == Some(true);
    let tag = cx.tag();
    let snap = cx
        .session
        .get_mut(&tag)
        .and_then(|s| s.data.as_mut())
        .and_then(|d| d.downcast_mut::<Snapshot>())
        .ok_or_else(|| ck_server::session::todo("state without a snapshot"))?;
    let mut b = snap.body.clone();
    let (healthy, v0) = match snap.heal_base {
        Some((t, h, v)) if t == tol => (h, v),
        _ => {
            let base = (ck_check::validate(&b, tol).is_empty(), ck_topo::mass::mass_props(&b).volume);
            snap.heal_base = Some((tol, base.0, base.1));
            base
        }
    };
    // self-test only on bodies that are healthy at the healing tolerance
    let applied = damage.as_deref().map(|k| healthy && ck_heal::damage::apply(&mut b, k, 2e-6));
    let mut ho = heal_opts(cx.msg).unwrap_or_else(|| ck_heal::HealOpts::new(tol));
    if cx.msg.get_f64("tol").is_some() || cx.msg.get("heal").and_then(|h| h.get_f64("tol")).is_none() {
        ho.tol = tol;
    }
    let tol = ho.tol;
    ho.tolerant = ho.tolerant && damage.is_none();
    let rep = ck_heal::heal_with(&mut b, &ho);
    let v1 = ck_topo::mass::mass_props(&b).volume;
    let obj = |i: &ck_check::Issue| Obj::new().put("code", i.code).put("entity", i.entity.as_str()).put("detail", i.detail.as_str()).build();
    let fixed = rep.fixed.iter().map(|x| Obj::new().put("code", x.code).put("entity", x.entity.as_str()).put("detail", x.detail.as_str()).build()).collect();
    let remaining = rep.remaining.iter().map(obj).collect();
    let mut o = Obj::new()
        .put("fixed", Json::Arr(fixed))
        .put("remaining", Json::Arr(remaining))
        .put("volume", Obj::new().put("before", v0).put("after", v1).build());
    match &damage {
        Some(k) => {
            let clean = applied == Some(true)
                && (v1 - v0).abs() <= 1e-6 * v0.abs()
                && (if tol <= 1e-6 { rep.remaining.is_empty() } else { ck_check::validate(&b, 1e-6).is_empty() });
            o = o.put("damage", Obj::new().put("kind", k.as_str()).put("applied", applied == Some(true)).put("clean", clean).build());
        }
        None if !dry => {
            snap.body = b;
            snap.heal_base = None;
        }
        None => {}
    }
    Ok(o.build())
}

pub(crate) fn snapshot<'a>(cx: &'a Cx) -> Result<&'a Snapshot, String> {
    cx.state()?
        .data
        .as_ref()
        .and_then(|d| d.downcast_ref::<Snapshot>())
        .ok_or_else(|| ck_server::session::todo("state without a snapshot"))
}

/// Body-bearing requests.
fn query_hook(ty: &str, cx: &mut Cx) -> Result<Json, String> {
    match ty {
        "massProps" => {
            let s = snapshot(cx)?;
            let mut bodies = cx.msg.get("bodies").is_some_and(|b| matches!(b, Json::Bool(true)));
            let n = s.body.num_lumps();
            // `densities` implies `bodies:true`; a length that is not one per
            // lump is an error naming the expected count (was: silently dropped).
            let ds: Option<Vec<f64>> = match cx.msg.get_arr("densities") {
                None => None,
                Some(a) => {
                    let d: Vec<f64> = a.iter().map(|x| x.as_f64().unwrap_or(1.0)).collect();
                    if d.len() != n {
                        return Err(format!("massProps: densities has {} entries but the body has {n} lump(s) (expected {n})", d.len()));
                    }
                    bodies = true;
                    Some(d)
                }
            };
            Ok(ck_topo::mass::mass_props_json(&s.body, bodies, ds.as_deref()))
        }
        "validate" => {
            let tol = cx.msg.get_f64("tol").unwrap_or(1e-6);
            let cap = cx.msg.get_f64("healTolerance").unwrap_or(ck_check::DEFAULT_TOL_CAP);
            let body = &snapshot(cx)?.body;
            // `opts.validateTimeMs`: wall-clock budget in ms (default 60 s, `0` = unlimited); `opts.quick`: topology and bounding
            // checks only
            let vo = cx.msg.get("opts");
            let limit = vo.and_then(|o| o.get_f64("validateTimeMs")).unwrap_or(DEFAULT_VALIDATE_MS);
            let quick = vo.and_then(|o| o.get_bool("quick")).unwrap_or(false);
            let ctl = ck_check::Ctl::new(Some(limit));
            let mut iss = ck_check::validate_strict_ctl(body, tol, cap, quick, &ctl);
            let mut mesh_notes: Vec<String> = vec![];
            // an independent witness that the B-rep claim holds: the display mesh of a valid solid is watertight (the
            // validate request only, never regen; `mesh:false` skips it). Since the tessellator's periodic-face and
            // unclosed-loop fixes no gate-corpus part or kit sample fires it.
            if quick {
                for n in ["tessellation", "meshAreaWitness", "meshOpenEdges"] {
                    ctl.skip(n);
                }
            } else if cx.msg.get_bool("mesh") != Some(false) {
                // (faces narrower than the display chord meshed at their own width: `tessellate_check`)
                if let Some(mesh) = ctl.stage("tessellation", || ctl.within(|| ck_tess::mesh::tessellate_check(body).mesh)) {
                    let (mi, hairline) = ck_check::tessellation::check_mesh_ctl_notes(body, &mesh.positions, &mesh.tri_face, &mesh.failed, &mesh.failed_why, &ctl);
                    iss.extend(mi);
                    let ids: Vec<_> = body.face_ids().collect();
                    mesh_notes = mesh.notes.iter().filter_map(|(i, t)| ids.get(*i).map(|&f| format!("{}: {}", body.face_id_str(f), t))).collect();
                    mesh_notes.extend(hairline);
                } else {
                    ctl.skip("meshAreaWitness");
                    ctl.skip("meshOpenEdges");
                }
            }
            let arr = iss
                .iter()
                .map(|i| Obj::new().put("code", i.code).put("entity", i.entity.as_str()).put("detail", i.detail.as_str()).build())
                .collect();
            let used = ck_check::tolerance_used(body);
            // lumps that overlap are legal (`moveBody`, `newBody`): reported as info, never as an issue
            let mut overlap: Vec<Json> = vec![];
            if body.num_lumps() > 1 {
                if quick {
                    ctl.skip("overlap");
                } else if let Some(v) = ctl.stage("overlap", || overlap_info(body, limit)) {
                    overlap = v;
                }
            }
            let exceeded = ctl.exceeded();
            // a run cut short by its budget is not a clean bill of health: `ok` is false and `validateBudgetExceeded` says why
            let mut o = Obj::new().put("ok", iss.is_empty() && !exceeded).put("issues", Json::Arr(arr)).put("toleranceUsed", used);
            if exceeded {
                let names = |v: Vec<&'static str>| Json::Arr(v.into_iter().map(|n| Json::Str(n.to_string())).collect());
                o = o.put(
                    "validateBudgetExceeded",
                    Obj::new()
                        .put("budgetMs", ctl.limit_ms())
                        .put("elapsedMs", ctl.elapsed_ms())
                        .put("checksNotRun", names(ctl.not_run()))
                        .put("checksPartial", names(ctl.partial()))
                        .put("detail", "validate used up its time budget (opts.validateTimeMs); the checks listed did not run or stopped early, so issues found so far are reported but the body is not fully validated. Raise validateTimeMs (0 = unlimited) or use opts.quick")
                        .build(),
                );
            }
            if quick {
                o = o.put("quick", true).put("checksSkipped", Json::Arr(ctl.not_run().into_iter().map(|n| Json::Str(n.to_string())).collect()));
            }
            let mut st = Obj::new().put("totalMs", ctl.elapsed_ms());
            for (n, ms) in ctl.stats() {
                st = st.put(n, ms);
            }
            o = o.put("stats", st.build());
            if !mesh_notes.is_empty() {
                o = o.put("meshNotes", Json::Arr(mesh_notes.into_iter().map(Json::Str).collect()));
            }
            if !overlap.is_empty() {
                o = o.put("info", Json::Arr(overlap));
            }
            // opt-in: the closure of every closed shell of analytic faces (the measure behind `VECTOR_AREA_OPEN`)
            if vo.and_then(|o| o.get_bool("closureDetail")) == Some(true) {
                let rows = ck_topo::region::components(body)
                    .iter()
                    .filter_map(|comp| ck_check::closure::closure(body, comp))
                    .map(|c| {
                        Obj::new()
                            .put("faces", c.faces as f64)
                            .put("open", c.open)
                            .put("area", c.area)
                            .put("volume", c.volume)
                            .put("size", c.size)
                            .put("volumeShift", c.volume_shift())
                            .put("fails", c.fails())
                            .build()
                    })
                    .collect();
                o = o.put("closure", Json::Arr(rows));
            }
            if used > 0.0 {
                let note = format!("body carries edge/vertex tolerances up to {used:.3e} mm (cap {cap:.3e})");
                o = o.put("notes", Json::Arr(vec![Json::Str(note)]));
            }
            Ok(o.build())
        }
        "heal" => heal_query(cx),
        "check" => {
            let body = &snapshot(cx)?.body;
            let tol = cx.msg.get_f64("tol").unwrap_or(1e-6);
            Ok(ck_ops::agent::check(body, cx.msg, &|| ck_check::validate(body, tol).len()))
        }
        "section" => ck_ops::section::section_reply(&snapshot(cx)?.body, cx.msg),
        "sections" => {
            let body = &snapshot(cx)?.body;
            // `exact:false` skips the (slow on big bodies) massProps cross-check
            let exact = (cx.msg.get_bool("exact") != Some(false)).then(|| ck_topo::mass::mass_props(body).volume);
            ck_ops::section::sections_reply(body, cx.msg, exact)
        }
        "probe" => ck_ops::section::probe_reply(&snapshot(cx)?.body, cx.msg),
        "recognize" => recognize_query(cx),
        "fitQuadrics" => fit_quadrics_query(cx),
        "removeBlends" => remove_blends_query(cx),
        "distance" | "maxDistance" | "checkIntersection" => {
            let body = &snapshot(cx)?.body;
            // `tagB`: measure against the body of another tag (a rebuilt part against the original)
            let other = match cx.msg.get_str("tagB") {
                Some(t) => Some(
                    &cx.session
                        .get(t)
                        .and_then(|s| s.data.as_ref())
                        .and_then(|d| d.downcast_ref::<Snapshot>())
                        .ok_or_else(|| format!("{ty}: tagB {t:?} has no body"))?
                        .body,
                ),
                None => None,
            };
            if ty == "distance" {
                ck_ops::analysis::distance_reply(body, other, cx.msg)
            } else if ty == "checkIntersection" {
                ck_ops::analysis::check_intersection_reply(body, other, cx.msg)
            } else {
                ck_ops::analysis::max_distance_reply(body, other, cx.msg)
            }
        }
        "thickness" => ck_ops::analysis::thickness_reply(&snapshot(cx)?.body, cx.msg),
        "thicknessAt" => ck_ops::analysis::thickness_at_reply(&snapshot(cx)?.body, cx.msg),
        "closestPoint" => ck_ops::analysis::closest_point_reply(&snapshot(cx)?.body, cx.msg),
        "angles" => ck_ops::analysis::angles_reply(&snapshot(cx)?.body, cx.msg),
        "clearance" => ck_ops::analysis::clearance_reply(&snapshot(cx)?.body, cx.msg),
        "symmetry" => ck_ops::analysis::symmetry_reply(&snapshot(cx)?.body, cx.msg),
        "extrema" => ck_ops::analysis::extrema_reply(&snapshot(cx)?.body, cx.msg),
        "dfmMinWall" => ck_ops::dfm::min_wall_reply(&snapshot(cx)?.body, cx.msg),
        "dfmMinInternalRadius" => ck_ops::dfm::min_internal_radius_reply(&snapshot(cx)?.body, cx.msg),
        "dfmPocketRatio" => ck_ops::dfm::pocket_ratio_reply(&snapshot(cx)?.body, cx.msg),
        "dfmOverhang" => ck_ops::dfm::overhang_reply(&snapshot(cx)?.body, cx.msg),
        "dfmConstantSection" => ck_ops::dfm::constant_section_reply(&snapshot(cx)?.body, cx.msg),
        "resolve" => Ok(ck_ops::agent::resolve(&snapshot(cx)?.body, cx.msg)),
        "describe" => Ok(ck_ops::agent::describe(&snapshot(cx)?.body, cx.msg)),
        "refDiff" => crate::refdiff::reply(cx),
        "profiles" => Ok(crate::profile_q::profiles()),
        "checkProfile" => {
            if cx.msg.get("part").is_some() {
                crate::profile_q::check_profile(cx, None)
            } else {
                crate::profile_q::check_profile(cx, Some(&snapshot(cx)?.body))
            }
        }
        // Extension: read-only sketch findings (ck-model sketch::analyze).
        "sketchAnalyze" => crate::sketch_q::analyze_q(cx),
        "sketchFreedoms" => crate::sketch_q::freedoms_q(cx),
        "sheetDxf" => ck_model::features::sheet_export::dxf_reply(cx.msg),
        "sheetBendTable" => ck_model::features::sheet_export::bend_table_reply(cx.msg),
        "sheetSvg" => ck_model::features::sheet_export::svg_reply(cx.msg),
        "sheetFold" => ck_model::features::sheet_export::fold_reply(cx.msg),
        "subdMesh" => ck_model::features::subd::mesh_reply(cx.msg),
        "textMetrics" => ck_model::sketch::text::metrics_reply(cx.msg),
        "textOutline" => ck_model::sketch::text::outline_reply(cx.msg),
        "equationCurve" => ck_model::sketch::equation::reply(cx.msg),
        "meshDecimate" => crate::mesh_decimate::reply(cx),
        // Extension: thumbnail + stored display mesh of a SolidWorks part, without reading its geometry.
        "sldprtPreview" => crate::sldprt_preview::reply(cx),
        "meshToFeatures" => crate::mesh_features::reply(cx),
        "loadFont" => ck_model::sketch::text::load_font_reply(cx.msg),
        "unloadFont" => ck_model::sketch::text::unload_font_reply(cx.msg),
        "listFonts" => Ok(ck_model::sketch::text::list_fonts_reply()),
        "subsetFont" => ck_model::sketch::text::subset_font_reply(cx.msg),
        "threadData" => {
            let get = |k: &str| match cx.msg.get(k) {
                Some(Json::Str(s)) if !s.is_empty() => Ok(Some(s.as_str())),
                None | Some(Json::Null) => Ok(None),
                Some(_) => Err(format!("threadData: {k} must be a string")),
            };
            ck_model::threads::reply(get("standard")?, get("size")?)
        }
        "inspect" => inspect(cx),
        "continuity" => {
            // the solid's edges exactly as before, then those of the surface bodies (checked, `body: id`)
            let s = snapshot(cx)?;
            Ok(ck_ops::continuity::reply_with_surfaces(&s.body, &s.surfaces, cx.msg))
        }
        "measure" => Ok(ck_ops::measure::reply(&snapshot(cx)?.body, cx.msg)),
        "blendOptions" => ck_model::features::blend_options::reply(&snapshot(cx)?.body, cx.msg),
        "faceRun" => {
            let s = snapshot(cx)?;
            Ok(ck_model::features::press_pull::face_run(&s.body, cx.msg, &s.ends))
        }
        "drag" => {
            let s = snapshot(cx)?;
            Ok(crate::drag::reply(&s.body, &s.asm, cx.msg))
        }
        "sweepDriver" => {
            let s = snapshot(cx)?;
            Ok(ck_model::features::motion::sweep_reply(&s.body, &s.asm, cx.msg))
        }
        "mbdRun" => Ok(crate::mbd_q::reply_to(cx.msg)),
        "mbdFromMates" => {
            let s = snapshot(cx)?;
            Ok(ck_model::features::mbd_mates::reply(&s.body, &s.asm, cx.msg))
        }
        "solvePoses" => {
            let s = snapshot(cx)?;
            Ok(ck_model::features::motion::reply(&s.body, &s.asm, cx.msg))
        }
        "interference" => Ok(ck_ops::interference::reply(&snapshot(cx)?.body)),
        "bodyBoolean" => Ok(ck_model::features::combine::preview(&snapshot(cx)?.body, cx.msg)),
        "comb" => Ok(comb(&snapshot(cx)?.body, cx.msg)),
        "exportMesh" => {
            let body = &snapshot(cx)?.body;
            let quality = match cx.msg.get("quality") {
                None | Some(Json::Null) => None,
                Some(Json::Str(q)) => Some(q.as_str()),
                Some(_) => return Err("exportMesh: quality must be a string".to_string()),
            };
            let chord = match cx.msg.get("chord_mm") {
                None | Some(Json::Null) => None,
                Some(j) => Some(j.as_f64().ok_or_else(|| "exportMesh: chord_mm must be a number of millimetres".to_string())?),
            };
            let (tol, raised) = ck_tess::mesh::export_tol(body, quality, chord).map_err(|e| format!("exportMesh: {e}"))?;
            let m = ck_tess::mesh::tessellate_with(body, &tol).mesh;
            let ids: Vec<Json> = body.face_ids().map(|f| Json::Str(body.face_id_str(f))).collect();
            let fb = ck_topo::mass::face_bodies(body);
            let tri_body: Vec<i32> = m.tri_face.iter().map(|&t| fb.get(t as usize).copied().unwrap_or(-1)).collect();
            let failed: Vec<Json> = body.face_ids().enumerate().filter(|(i, _)| m.failed.contains(i)).map(|(_, f)| Json::Str(body.face_id_str(f))).collect();
            Ok(Obj::new()
                .put("chord", tol.chord)
                .put("angle", tol.angle)
                .put("chordRaised", raised)
                .put("triangles", m.num_tris() as f64)
                .put("faces", Json::Arr(ids))
                .put("faceBody", Json::Arr(fb.iter().map(|&i| Json::Num(i as f64)).collect()))
                .put("failed", Json::Arr(failed))
                .put("positions", cx.bufs.f32(&m.positions))
                .put("triFace", cx.bufs.i32(&m.tri_face))
                .put("triBody", cx.bufs.i32(&tri_body))
                .build())
        }
        "curvatureMap" => {
            let body = &snapshot(cx)?.body;
            let tess = ck_tess::mesh::tessellate(body);
            let m = ck_tess::curvmap::curvature_map(body, &tess);
            let ids: Vec<Json> = m.faces.iter().map(|&f| Json::Str(body.face_id_str(f))).collect();
            let failed: Vec<Json> = body.face_ids().enumerate().filter(|(i, _)| m.failed.contains(i)).map(|(_, f)| Json::Str(body.face_id_str(f))).collect();
            let mesh = Obj::new()
                .put("positions", cx.bufs.f32(&m.positions))
                .put("normals", cx.bufs.f32(&m.normals))
                .put("k", cx.bufs.f32(&m.k))
                .put("triFace", cx.bufs.i32(&m.tri_face))
                .build();
            let b = Obj::new().put("id", Json::Null).put("faces", Json::Arr(ids)).put("mesh", mesh).build();
            let mut bodies = vec![b];
            let mut failed = failed;
            // one entry per surface body (sheet, open shell), its id the feature's; every face's values are confirmed
            // independently, and a face that is not is left out and listed under `refused` with the reason
            let mut sheets = vec![];
            for (sid, sb) in &snapshot(cx)?.surfaces {
                let tess = ck_tess::mesh::tessellate(sb);
                let (m, refused) = ck_tess::curvmap::curvature_map_checked(sb, &tess);
                let fids: Vec<_> = sb.face_ids().collect();
                let ids: Vec<Json> = m.faces.iter().map(|&f| Json::Str(sb.face_id_str(f))).collect();
                failed.extend(m.failed.iter().filter_map(|&i| fids.get(i)).map(|&f| Json::Str(sb.face_id_str(f))));
                failed.extend(refused.iter().filter_map(|(i, _)| fids.get(*i)).map(|&f| Json::Str(sb.face_id_str(f))));
                let r: Vec<Json> = refused.iter().filter_map(|(i, why)| fids.get(*i).map(|&f| Obj::new().put("face", sb.face_id_str(f)).put("detail", why.as_str()).build())).collect();
                sheets.push((sid.clone(), ids, m, r));
            }
            for (sid, ids, m, r) in sheets {
                let mesh = Obj::new()
                    .put("positions", cx.bufs.f32(&m.positions))
                    .put("normals", cx.bufs.f32(&m.normals))
                    .put("k", cx.bufs.f32(&m.k))
                    .put("triFace", cx.bufs.i32(&m.tri_face))
                    .build();
                let mut o = Obj::new().put("id", sid).put("faces", Json::Arr(ids)).put("mesh", mesh);
                if !r.is_empty() {
                    o = o.put("refused", Json::Arr(r));
                }
                bodies.push(o.build());
            }
            Ok(Obj::new().put("bodies", Json::Arr(bodies)).put("failed", Json::Arr(failed)).build())
        }
        "convert" => {
            let s = snapshot(cx)?;
            Ok(match cx.msg.get("ref").and_then(|r| r.get_str("kind")) {
                Some("sketchCurve") => crate::sketch_q::convert(&s.sketches, cx.msg),
                _ => ck_ops::convert_proj::reply(&s.body, cx.msg),
            })
        }
        "refCurve" => {
            let s = snapshot(cx)?;
            let r = cx.msg.get("ref").unwrap_or(&Json::Null);
            Ok(match r.get_str("kind") {
                Some("edge") => ck_ops::ref_curve::edge_reply(&s.body, r),
                Some("sketchCurve") => crate::sketch_q::ref_curve(&s.sketches, r),
                _ => ck_ops::ref_curve::missing_reference(),
            })
        }
        "surfaceNet" => {
            // the control net of a face of the solid or of a surface body, checked against the face before it is returned
            let s = snapshot(cx)?;
            Ok(with_registry_text(ck_ops::surface_net::reply(&s.body, &s.surfaces, cx.msg)))
        }
        "freeformNet" => {
            // the net the Freeform feature would rebuild a face as, run on the body as it is (not changed), checked
            let s = snapshot(cx)?;
            Ok(with_registry_text(ck_ops::freeform_net::reply(&s.body, &s.surfaces, cx.msg)))
        }
        "netCurvature" => Ok(with_registry_text(ck_ops::surface_net::net_curvature_reply(cx.msg))),
        "curvatureAt" => {
            // a face of the solid answers as before; a face of a surface body is checked and carries `body`
            let s = snapshot(cx)?;
            Ok(ck_ops::curvature_at::reply_with_surfaces(&s.body, &s.surfaces, cx.msg))
        }
        "drawing" => {
            let s = snapshot(cx)?;
            Ok(ck_ops::drawing::reply(&s.body, cx.msg))
        }
        "step" => {
            // Reply: the whole STEP file as one JSON string (oracle); `name`
            // defaults to "part". Void shells must be split out first.
            let name = cx.msg.get_str("name").unwrap_or("part").to_string();
            let s = snapshot(cx)?;
            let mut body = s.body.clone();
            // Remember each face's lump name before `rebuild_lumps` rebuilds the lump table.
            let mut face_lump_name: std::collections::HashMap<ck_topo::body::FaceId, String> = std::collections::HashMap::new();
            for l in body.lump_ids() {
                if let Some(ln) = body.lump(l).name.as_deref().filter(|n| !n.is_empty()) {
                    for f in ck_topo::mass::lump_faces(&body, l) {
                        face_lump_name.insert(f, ln.to_string());
                    }
                }
            }
            // the surface bodies (an import's, or the document's surface features) are written too, as named surface
            // models: exporting never drops a part. `ranges` = the face index range of each, to name its shells.
            let mut ranges: Vec<(usize, usize, String)> = vec![];
            for (id, sb) in &s.surfaces {
                let at = body.faces.len();
                body.append(sb);
                ranges.push((at, body.faces.len(), id.clone()));
            }
            if body.num_faces() == 0 {
                return Err(ck_server::geometry::STEP_NOTHING_TO_EXPORT.to_string());
            }
            // (a void shell stays in its own body: with several bodies, a damaged or overlapping one could take it)
            ck_topo::region::rebuild_lumps_keeping_voids(&mut body);
            for l in body.lump_ids().collect::<Vec<_>>() {
                if let Some(ln) = ck_topo::mass::lump_faces(&body, l).into_iter().find_map(|f| face_lump_name.get(&f).cloned()) {
                    body.lumps[l.idx()].name = Some(ln);
                }
            }
            let surface_name = |f: ck_topo::body::FaceId| ranges.iter().find(|r| (r.0..r.1).contains(&f.idx())).map(|r| r.2.clone());
            let opts = ck_io::step::StepOpts { unix_ms: ck_server::clock::unix_ms() };
            let verify = cx.msg.get_bool("verify") != Some(false);
            let expect = verify.then(|| (body.num_faces(), ck_topo::mass::mass_props(&body).volume));
            let out = if let Some(Json::Obj(colors_kv)) = cx.msg.get("colors") {
                let mut meta = ck_io::step::StepExportMeta::default();
                let parse_rgb = |v: &Json| -> Option<[f64; 3]> {
                    let Json::Arr(a) = v else { return None };
                    if a.len() < 3 {
                        return None;
                    }
                    Some([a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?])
                };
                for (idx, l) in body.lump_ids().enumerate() {
                    let key_name = body.lump(l).name.as_deref();
                    let idx_str = idx.to_string();
                    let found = key_name
                        .and_then(|kn| colors_kv.iter().find(|(k, _)| k == kn).map(|(_, v)| v))
                        .or_else(|| colors_kv.iter().find(|(k, _)| k == &idx_str).map(|(_, v)| v));
                    if let Some(rgb) = found.and_then(parse_rgb) {
                        meta.body_colors.insert(l, rgb);
                    }
                }
                ck_io::step::try_write_step_with_meta(&body, &name, &opts, &meta, Some(&surface_name)).map(Json::Str)
            } else {
                ck_io::step::try_write_step_with_surfaces(&body, &name, &opts, &surface_name).map(Json::Str)
            };
            // the export reads its own file back: a file that does not give the body again is said so in the reply's
            // `warnings` (the result stays the STEP text). `verify: false` skips the check.
            if let (Ok(Json::Str(text)), Some((faces, vol))) = (&out, expect) {
                if let Some(w) = step_round_trip_warning(text, faces, vol) {
                    cx.warnings.push(w);
                }
            }
            out
        }
        _ => Err(ck_server::session::todo(ty)),
    }
}

/// A refusal record `{error: code, detail, ..}` of a query gains the registry's `cause`, `action` and `severity` for its
/// code (the first row whose `when` the detail contains and that needs no number); any other reply is returned as it is.
fn with_registry_text(j: Json) -> Json {
    let Json::Obj(mut kv) = j else { return j };
    let code = kv.iter().find(|(k, _)| k == "error").and_then(|(_, v)| v.as_str()).map(str::to_string);
    if let Some(code) = code {
        let detail = kv.iter().find(|(k, _)| k == "detail").and_then(|(_, v)| v.as_str()).unwrap_or("").to_lowercase();
        if let Some(r) = ck_model::messages::rows(&code).find(|r| r.needs.is_empty() && (r.when.is_empty() || detail.contains(r.when))) {
            kv.push(("cause".into(), Json::Str(r.cause.to_string())));
            if !r.action.is_empty() {
                kv.push(("action".into(), Json::Str(r.action.to_string())));
            }
            kv.push(("severity".into(), Json::Str(r.sev.as_str().to_string())));
        }
    }
    Json::Obj(kv)
}

/// What the STEP text `text` gets back as, against the body it was written from (`faces`, `volume`): `None` when it
/// reads back as the same body, else the sentence for the reply.
fn step_round_trip_warning(text: &str, faces: usize, volume: f64) -> Option<String> {
    let r = match ck_io::step::read_step(text) {
        Ok(r) => r,
        Err(e) => return Some(format!("the exported STEP file could not be read back ({e}): it may not hold this body")),
    };
    let refused: usize = r.parts.iter().map(|p| p.refused.len()).sum();
    let got = r.body.num_faces();
    let v = ck_topo::mass::mass_props(&r.body).volume;
    let off = (v - volume).abs() / volume.abs().max(1e-9);
    if refused == 0 && got == faces && off <= 1e-3 {
        return None;
    }
    Some(format!(
        "the exported STEP file does not read back as this body: {got} of {faces} faces ({refused} refused), volume {v:.6e} against {volume:.6e} (off by {:.2}%)",
        off * 100.0
    ))
}

/// `inspect` with a body: only `sketch` refs so far.
fn inspect(cx: &mut Cx) -> Result<Json, String> {
    let r = cx.msg.get("ref");
    let kind = r.and_then(|r| r.get_str("kind")).unwrap_or("");
    match kind {
        "sketch" => {
            let s = snapshot(cx)?;
            let id = r.and_then(|r| r.get_str("id")).unwrap_or("");
            let sk = s.sketches.iter().find(|k| k.id == id).ok_or_else(|| "sketch not found".to_string())?;
            let areas: Vec<Json> = sk.profiles.regions.iter().map(|g| Json::Num(region_area(g))).collect();
            let mut o = Obj::new()
                .put("type", "sketch")
                .put("frame", regen::frame_json(&sk.frame))
                .put("regions", sk.profiles.regions.len())
                .put("areas", Json::Arr(areas))
                .put("open", sk.profiles.open);
            // lettering: one entry per text entity (ink box in sketch coordinates, filled area)
            let texts = ck_model::sketch::text::layout_all(&sk.sketch);
            if !texts.is_empty() {
                o = o.put("texts", Json::Arr(texts.iter().map(|t| ck_model::sketch::text::info_json(&sk.sketch, t)).collect()));
            }
            Ok(o.build())
        }
        k => Err(ck_server::session::todo(&format!("inspect {k}"))),
    }
}

/// Region area (outer + signed holes): Green's theorem on the exact
/// segment curves (8 × 8-point Gauss-Legendre per segment).
/// GUESS: last-ulp rounding vs the oracle (40×20 -> 800.0000000000001).
fn region_area(r: &ck_model::sketch::profile::Region) -> f64 {
    const X: [f64; 4] = [0.1834346424956498, 0.525_532_409_916_329, 0.7966664774136267, 0.9602898564975363];
    const W: [f64; 4] = [0.362_683_783_378_362, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
    let lp = |l: &Vec<ck_model::sketch::profile::Seg>| -> f64 {
        let mut a = 0.0;
        for s in l {
            let g = &s.curve.geom;
            let (ta, tb) = (s.curve.ta, s.curve.tb);
            let k = 8;
            for i in 0..k {
                let (p, q) = (ta + (tb - ta) * i as f64 / k as f64, ta + (tb - ta) * (i + 1) as f64 / k as f64);
                let (m, h) = ((p + q) / 2.0, (q - p) / 2.0);
                for (x, w) in X.iter().zip(W) {
                    for t in [m - h * x, m + h * x] {
                        let (pt, d) = (g.eval(t), g.d1(t));
                        a += 0.5 * w * h * (pt[0] * d[1] - pt[1] * d[0]);
                    }
                }
            }
        }
        a
    };
    lp(&r.outer) + r.holes.iter().map(lp).sum::<f64>()
}

/// `sketchOffset {sketch, ids, distance}`.
fn sketch_offset_hook(cx: &mut Cx, distance: f64) -> Result<Json, String> {
    let sk = Sketch::from_json(cx.msg.get("sketch").unwrap_or(&Json::Null));
    let ids: Vec<String> = cx
        .msg
        .get_arr("ids")
        .map(|a| a.iter().filter_map(|j| j.as_str().map(str::to_string)).collect())
        .unwrap_or_default();
    Ok(sketch_offset_json(&sk, &ids, distance))
}

/// `comb {refs, density, lines, dir}`: one entry per ref.
fn comb(body: &Body, msg: &Json) -> Json {
    use ck_ops::measure::{resolve_ref, Ref};
    // oracle clamps: density 10..=300 (default 50), lines 1..=30 (default 5)
    let num = |k: &str, d: usize, lo: f64, hi: f64| msg.get_f64(k).map_or(d, |v| v.round().clamp(lo, hi) as usize);
    let (density, lines) = (num("density", 50, 10.0, 300.0), num("lines", 5, 1.0, 30.0));
    let dir = msg.get_str("dir").unwrap_or("uv");
    let curve_json = |c: ck_tess::comb::CombCurve| {
        let f = |v: &[f64]| Json::Arr(v.iter().map(|&x| Json::Num(x)).collect());
        let mut o = Obj::new().put("p", f(&c.p)).put("k", f(&c.k));
        if let Some(d) = c.dir {
            o = o.put("dir", d);
        }
        o.build()
    };
    let one = |r: &Json| -> Json {
        let err = |e: &str| Obj::new().put("error", e).build();
        match r.get_str("kind") {
            Some(k @ ("face" | "edge")) => match resolve_ref(body, r) {
                Some(Ref::Edge(e)) => {
                    let ed = body.edge(e);
                    let c = ck_tess::comb::edge_comb(&ed.curve, ed.t0, ed.t1, density);
                    Obj::new().put("curves", Json::Arr(vec![curve_json(c)])).build()
                }
                Some(Ref::Face(f)) => {
                    let cs = ck_tess::comb::face_comb(body, f, density, lines, dir);
                    Obj::new().put("curves", Json::Arr(cs.into_iter().map(curve_json).collect())).build()
                }
                None => {
                    let _ = k;
                    err("notFound")
                }
            },
            Some("curve") => err("notFound"),
            _ => err("notCurve"),
        }
    };
    Json::Arr(msg.get_arr("refs").unwrap_or(&[]).iter().map(one).collect())
}

/// `matchEdges` on a part with features: a private regen (span
/// "regenerate N features", nothing stored), then the edge matcher.
fn match_edges_hook(part_json: &Json, cx: &mut Cx) -> Result<Json, String> {
    let part = Part::from_json(part_json)?;
    let opts = RegenOpts { up_to: cx.msg.get_f64("upTo").filter(|v| *v >= 0.0).map(|v| v as u32), ..RegenOpts::default() };
    let n = opts.up_to.map_or(part.features.len(), |u| part.features.len().min(u as usize));
    let use_cache = cx.msg.get_bool("noCache") != Some(true) && !cx.trace.enabled();
    let body = cx.span(regen_label(n), |cx| {
        let mut ex = Exec { brep: Brep::new(), sink: TraceSink { trace: &mut *cx.trace, ids: vec![] }, auto_heal: None };
        // continue from the longest cached prefix (read only: this private regen stores nothing)
        let mut resume = None;
        let run_n = regen::run_len(&part, &opts);
        if use_cache && run_n > 0 {
            let ko = regen_cache::KeyOpts { sketch_status: false, solve_sketches: false, auto_heal: None, fold: (None, false), no_effect_ok: false };
            let keys = regen_cache::chain_keys(part_json, &ko, run_n);
            if let Some(h) = regen_cache::with(|c| c.lookup(&keys)) {
                ex.brep.load(&h.snap);
                resume = Some(regen::Resume { next: h.next, result: h.result, axes: h.axes });
            }
        }
        regen::regen_from(&part, &opts, &mut ex, resume, None);
        ex.brep.body
    });
    Ok(match body {
        Some(b) => ck_ops::match_edges::reply(&b, cx.msg),
        None => Json::Arr(vec![]),
    })
}

/// `recognize`: feature recognition of the tag's body; `apply` stores the rebuilt body under `<tag>.rebuilt`.
fn recognize_query(cx: &mut Cx) -> Result<Json, String> {
    let (out, rebuilt) = ck_recog::request::run(&snapshot(cx)?.body, cx.msg);
    if let Some(b) = rebuilt {
        let tag = format!("{}.rebuilt", cx.tag());
        let snap = Snapshot { body: b, sketches: vec![], asm: Default::default(), heal_base: None, surfaces: vec![], ends: vec![] };
        cx.session.put(&tag, State { has_body: true, data: Some(Box::new(snap)) });
    }
    Ok(out)
}

/// `removeBlends`: the fillets and rounds of the tag's body replaced by the sharp corners of their supports (ck-recog `defillet`);
/// `opts.minRadius` / `opts.maxRadius` pick a size band. The sharp body is stored under `<tag>.sharp` (the tag's own body stays).
fn remove_blends_query(cx: &mut Cx) -> Result<Json, String> {
    let (out, sharp) = ck_recog::defillet::run(&snapshot(cx)?.body, cx.msg);
    if let Some(b) = sharp {
        let tag = format!("{}.sharp", cx.tag());
        let snap = Snapshot { body: b, sketches: vec![], asm: Default::default(), heal_base: None, surfaces: vec![], ends: vec![] };
        cx.session.put(&tag, State { has_body: true, data: Some(Box::new(snap)) });
    }
    Ok(out)
}

/// `fitQuadrics`: facet fans of the tag's body refit as cylinders and cones (ck-ops `fit_quadrics`); the body is replaced when the fit is
/// kept (valid, volume within `opts.volumeTol`), unless `opts.dryRun`.
fn fit_quadrics_query(cx: &mut Cx) -> Result<Json, String> {
    let (out, fitted) = ck_ops::fit_quadrics::request(&snapshot(cx)?.body, cx.msg);
    if let Some(b) = fitted {
        let tag = cx.tag();
        if let Some(snap) = cx.session.get_mut(&tag).and_then(|s| s.data.as_mut()).and_then(|d| d.downcast_mut::<Snapshot>()) {
            snap.body = b;
            snap.heal_base = None;
        }
    }
    Ok(out)
}

/// Default `opts.validateTimeMs` (ms).
const DEFAULT_VALIDATE_MS: f64 = 60_000.0;

/// The overlap stage may use at most this share of the validate budget, and never more than [`OVERLAP_MAX_MS`].
const OVERLAP_SHARE: f64 = 0.25;
const OVERLAP_MAX_MS: f64 = 10_000.0;
/// Without a host clock: at most this many exact pair booleans.
const OVERLAP_MAX_PAIRS: usize = 12;

/// The `bodiesOverlap` info records of `validate`: one per pair of overlapping lumps. The check is information only
/// (it never changes `ok`), so it runs under its own cap (a quarter of the validate budget, at most 10 s; without a
/// clock 12 pair booleans), cheapest pairs first; when the cap stops it an `overlapCheckTruncated` record says how
/// many pairs were not checked.
fn overlap_info(body: &Body, validate_ms: f64) -> Vec<Json> {
    let ms = if validate_ms > 0.0 { (validate_ms * OVERLAP_SHARE).min(OVERLAP_MAX_MS) } else { OVERLAP_MAX_MS };
    let reply = ck_ops::interference::reply_budgeted(body, ck_ops::interference::Cap { ms, pairs: OVERLAP_MAX_PAIRS });
    let unchecked = reply.get_f64("uncheckedPairs");
    let mut out = overlap_records(&reply);
    if let Some(n) = unchecked {
        out.push(
            Obj::new()
                .put("code", "overlapCheckTruncated")
                .put("severity", "info")
                .put("uncheckedPairs", n)
                .put("detail", format!("overlap check stopped at its budget: {n} body pairs were not checked"))
                .build(),
        );
    }
    out
}

fn overlap_records(reply: &Json) -> Vec<Json> {
    reply
        .get_arr("pairs")
        .map(|ps| ps.to_vec())
        .unwrap_or_default()
        .into_iter()
        .filter(|p| p.get_f64("volume").is_some_and(|v| v.abs() > 1e-9))
        .map(|p| {
            let mut o = Obj::new().put("code", "bodiesOverlap").put("severity", "info");
            for k in ["a", "b", "aName", "bName"] {
                if let Some(v) = p.get(k) {
                    o = o.put(k, v.clone());
                }
            }
            o.put("volume", p.get_f64("volume").unwrap_or(0.0).abs()).build()
        })
        .collect()
}

#[cfg(test)]
mod step_verify_tests {
    use super::step_round_trip_warning;

    const TEXT: &str = include_str!("../../ck-io/tests/fixtures/occ_cylinder_and_box.step");

    #[test]
    fn a_file_that_reads_back_as_the_body_gives_no_warning_and_a_different_one_does() {
        let r = ck_io::step::read_step(TEXT).unwrap();
        let (faces, vol) = (r.body.num_faces(), ck_topo::mass::mass_props(&r.body).volume);
        assert_eq!(step_round_trip_warning(TEXT, faces, vol), None);
        let w = step_round_trip_warning(TEXT, faces, vol * 1.5).unwrap();
        assert!(w.contains("does not read back as this body") && w.contains("volume"), "{w}");
        assert!(step_round_trip_warning(TEXT, faces + 1, vol).is_some());
        assert!(step_round_trip_warning("not a step file", faces, vol).unwrap().contains("could not be read back"));
    }
}
