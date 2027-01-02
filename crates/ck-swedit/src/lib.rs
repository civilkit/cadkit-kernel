//! ck-swedit: an editable feature history for an imported SolidWorks part.
//!
//! The part file gives the exact body (`ck-sldprt`), the feature list with its types, order and dimension values
//! (`swXmlContents/KeyWords`, `ck_sldprt::meta`) and, on every face, the id of the feature that made it
//! (`FACE_ID_2001`). Nothing of the sketches needs decoding: for each feature, in tree order, the faces it left on
//! the final body are read back into the feature's own parameters:
//!
//! * extrude (boss or cut): the faces give the direction, the extent along it and the profile, taken from the
//!   outline of a cap face when the cap's rim is untouched by later features, else from the cycle of the side faces;
//! * fillet / chamfer: every strip face between two support faces gives one edge pick (the two supports plus a
//!   point on the sharp edge they would meet at) and the radius / distance;
//! * hole wizard: the hole groups of `ck-recog` restricted to the feature's faces;
//! * shell: the faces whose rim borders the shell's inner faces are the removed ones.
//!
//! Each step is emitted as a feature of our own part document (plane, sketch, extrude, fillet, chamfer, hole,
//! shell); the document is regenerated and the result compared with the imported body (`ck_recog::rebuild::verify`).
//! A feature that cannot be read back, a regen error or a failed verification stops the rebuild there: the steps
//! before it that pass their local checks stay editable and an `importBody` feature puts the file's own body in place
//! of theirs (`prefix.rs`, the remainder); with no such step the file keeps its plain solid. The reason is reported
//! per feature.

pub mod blend;
pub mod draft;
pub mod fastverify;
pub mod hole;
pub mod imported;
pub mod kept;
pub mod late;
pub mod loft;
mod reorder;
mod opening;
pub mod moveface;
pub mod oracle;
pub mod pattern;
pub mod prefix;
pub mod profile;
pub mod refused;
pub mod revolve;
pub mod session;
pub mod sheet;
pub mod shell;
pub mod sweep;
mod surface_cut;
mod swap;
pub mod sketch_profile;
mod staged;
pub use staged::{one_step, OneStep};
mod hoist;
pub mod later_draft;
pub mod rib;
pub mod thread;
pub mod undo;
mod unblend;
mod unmirror;

use ck_geom::Vec3;
use ck_json::{Json, Obj};
use ck_recog::emit::{n, Tree};
use ck_recog::model::{principal, Kind, Model, PlaneSpec};
use ck_sldprt::meta::SwFeature;
use ck_topo::body::{Body, FaceId};
use std::collections::HashMap;

/// Coincidence tolerance (mm).
pub const TOL: f64 = 1e-5;

/// The imported body with the SolidWorks feature id of every face and the feature list.
pub struct Tagged<'a> {
    pub body: &'a Body,
    /// Per face index (`FaceId::idx`): the (feature id, kind code) tags the face carries. A face two features share
    /// (a cut wall flush with a side, a side a later boss extended) carries one tag per feature. The kind code
    /// (`FACE_ID_2001[0]`): 40 is an extrude's end cap, 74 a side, 72 a fillet face.
    pub tags: Vec<Vec<(i64, i64)>>,
    pub features: &'a [SwFeature],
    /// Millimetres per display length unit of the file's dimensions (25.4 for an inch document).
    pub unit_mm: f64,
    /// The file's solid as an `importBody` feature `F1` puts it in our document (faces `F1.I<k>F<n>`), for a history
    /// that starts with imported bodies (`undo.rs`), or is nothing but imported bodies that are a valid solid only
    /// with tolerant edges (`imported::start_body`); `None` otherwise.
    pub start: Option<std::rc::Rc<Body>>,
}

/// Millimetres per display unit (`SwUnits::length` names: mm, cm, m, in, ft, ...).
pub fn unit_mm(meta: &ck_sldprt::SwMeta) -> f64 {
    match meta.units.as_ref().and_then(|u| u.length.as_deref()) {
        Some("cm") => 10.0,
        Some("m") => 1000.0,
        Some("in") => 25.4,
        Some("ft") => 304.8,
        Some("um") => 1e-3,
        Some("mil") => 0.0254,
        _ => 1.0,
    }
}

/// `FACE_ID_2001` kind code of an extrude's end cap (sample census: always a plane).
pub const KIND_CAP: i64 = 40;
/// Tag kind of a face a split line cut out of another feature's face.
pub const KIND_SPLIT: i64 = 62;

fn same_surface_kind(a: &Kind, b: &Kind) -> bool {
    blend::same_surface(a, b)
}

impl<'a> Tagged<'a> {
    pub fn from_import(imp: &'a ck_sldprt::SldprtImport) -> Tagged<'a> {
        let b = &imp.body;
        // face tags follow the order of the built faces (names repeat in a multi-body part, so not by name)
        let mut tags = vec![vec![]; b.faces.len()];
        let mut by_name: HashMap<&str, &ck_sldprt::FaceTag> = HashMap::new();
        for t in &imp.face_tags {
            by_name.entry(t.face.as_str()).or_insert(t);
        }
        let built: Vec<FaceId> = imp.parts.iter().flat_map(|p| p.faces.iter().copied()).collect();
        if built.len() == imp.face_tags.len() {
            for (f, t) in built.iter().zip(&imp.face_tags) {
                tags[f.idx()] = t.sw_ids.iter().map(|id| (id.feature, id.kind)).collect();
            }
        } else {
            for f in b.face_ids() {
                if let Some(t) = by_name.get(b.face_id_str(f).as_str()) {
                    tags[f.idx()] = t.sw_ids.iter().map(|id| (id.feature, id.kind)).collect();
                }
            }
        }
        let start = undo::start_body(imp, &tags).or_else(|| imported::start_body(imp, &tags));
        sketch_profile::set(imp.sketches.clone());
        oracle::set(imp);
        late::set(imp);
        Tagged { body: b, tags, features: &imp.meta.features, unit_mm: unit_mm(&imp.meta), start }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum Status {
    Rebuilt,
    /// The feature left no face on the final body: nothing to read back (and nothing to rebuild).
    Skipped,
    /// The feature could not be read back; the file falls back to its plain solid from here on.
    Unsupported,
    /// The feature could not be read back and is kept as the file's own solids before and after it (`kept.rs`); the steps
    /// after it go on from there.
    Kept,
}

#[derive(Debug, Clone)]
pub struct Step {
    pub sw_id: i64,
    pub name: String,
    pub kind: String,
    /// Faces of the final body the feature made.
    pub faces: usize,
    pub status: Status,
    pub note: String,
}

pub struct Outcome {
    /// Our part document's feature list (empty when nothing rebuilt).
    pub features: Vec<Json>,
    pub steps: Vec<Step>,
    pub body: Option<Body>,
    pub verify: Option<ck_recog::rebuild::Verify>,
    /// Regen errors (`feature: code`).
    pub errors: Vec<String>,
    /// Why the history does not rebuild to the end (first unsupported feature, regen error or verification): with
    /// `prefix > 0` the rest is the imported remainder, else the file falls back to its plain solid.
    pub fallback: Option<String>,
    pub notes: Vec<String>,
    /// SolidWorks steps (entries of `steps`) kept as editable features before the imported remainder; 0 = none.
    pub prefix: usize,
    /// What the `importBody` feature that ends `features` stands for (only with `prefix > 0`).
    pub remainder: Option<prefix::Remainder>,
    /// Local checks of the steps, from the first up to the one that failed (only for a history that does not rebuild
    /// to the end).
    pub checks: Vec<prefix::Check>,
    /// Our features of each entry of `steps` (`features[a..b]`; empty for a skipped or unsupported step).
    pub ranges: Vec<(usize, usize)>,
}

impl Outcome {
    /// The rebuild reproduces the imported body (symmetric difference and area below 1e-6 relative).
    pub fn exact(&self) -> bool {
        self.fallback.is_none() && self.verify.as_ref().is_some_and(|v| v.exact)
    }
    pub fn close(&self) -> bool {
        self.fallback.is_none() && self.verify.as_ref().is_some_and(|v| v.close)
    }

    /// The steps of the editable prefix that are close, not exact: each gives the file's solid after its feature only within
    /// the file's own fit of that solid's free-form faces (`prefix::Check::close`); empty for an exact prefix.
    pub fn prefix_close(&self) -> Vec<usize> {
        (0..self.prefix.min(self.checks.len())).filter(|&i| self.checks[i].close).collect()
    }

    /// The file has an editable history: rebuilt to the end (exact or close) or an editable prefix and the remainder.
    pub fn editable(&self) -> bool {
        self.exact() || self.close() || self.prefix > 0
    }

    /// Our part document: `features`, and with a remainder the `blobs` table holding `file` (the part file, as base64
    /// text) under the key the `importBody` feature names. Meant for an editable outcome ([`Outcome::editable`]).
    pub fn part_json(&self, file: Option<&[u8]>) -> Json {
        let mut feats = self.features.clone();
        let mut blobs = Obj::new();
        // (the remainder that ends the list, or the starting body of an imported part: any `importBody` with no blob yet)
        if let Some(bytes) = file {
            let text = ck_text::base64_encode(bytes);
            let key = ck_model::features::import_step::blob_key(&text);
            let mut used = false;
            for f in feats.iter_mut() {
                if let Json::Obj(kv) = f {
                    if kv.iter().any(|(k, v)| k == "type" && matches!(v, Json::Str(s) if s == "importBody")) {
                        if let Some(v) = kv.iter_mut().find(|(k, _)| k == "blob") {
                            v.1 = Json::Str(key.clone());
                            used = true;
                        }
                    }
                }
            }
            if used {
                blobs = blobs.put(key.as_str(), text.as_str());
            }
        }
        Obj::new().put("format", "ck-part").put("version", 1.0).put("bodyRules", ck_model::BODY_RULES as f64).put("blobs", blobs.build()).put("features", Json::Arr(feats)).build()
    }

    pub fn json(&self) -> Json {
        let steps: Vec<Json> = self
            .steps
            .iter()
            .map(|s| {
                Obj::new()
                    .put("id", s.sw_id as f64)
                    .put("name", s.name.as_str())
                    .put("kind", s.kind.as_str())
                    .put("faces", s.faces as f64)
                    .put("status", format!("{:?}", s.status).to_lowercase().as_str())
                    .put("note", s.note.as_str())
                    .build()
            })
            .collect();
        Obj::new()
            .put("exact", self.exact())
            .put("close", self.close())
            .put("fallback", self.fallback.as_deref().map_or(Json::Null, |x| Json::Str(x.into())))
            .put("prefix", self.prefix as f64)
            .put("prefixClose", Json::Arr(self.prefix_close().into_iter().map(|i| Json::Num(i as f64)).collect()))
            .put("remainder", self.remainder.as_ref().map_or(Json::Null, |r| r.json()))
            .put("checks", Json::Arr(self.checks.iter().map(|c| c.json()).collect()))
            .put("steps", Json::Arr(steps))
            .put("features", Json::Arr(self.features.clone()))
            .put("verify", self.verify.as_ref().map_or(Json::Null, |v| v.json()))
            .put("errors", Json::Arr(self.errors.iter().map(|e| Json::Str(e.clone())).collect()))
            .put("notes", Json::Arr(self.notes.iter().map(|e| Json::Str(e.clone())).collect()))
            .build()
    }
}

/// What a SolidWorks feature is for the rebuild.
#[derive(Debug, Clone, PartialEq)]
pub enum Class {
    /// Sketches, planes, axes, coordinate systems, folders: no geometry of their own.
    Skip,
    Extrude { cut: bool },
    Fillet,
    Chamfer,
    Hole,
    Shell,
    Rib,
    Revolve { cut: bool },
    /// Cosmetic features (threads): annotations on faces of earlier features, no geometry of their own.
    Cosmetic,
    /// A draft made after the fact (`later_draft.rs`).
    Draft,
    /// The sheet metal rules feature (`sheet.rs`): made no faces.
    SheetRules,
    /// The base flange of a sheet metal part (`sheet.rs`).
    BaseFlange,
    /// An edge flange of a sheet metal part (`sheet.rs`; its `EdgeBend` feature after it is skipped).
    EdgeFlange,
    /// A swept flange of a sheet metal part (`sheet.rs`: a rolled wall; its `Sweptbend1_` feature after it is skipped).
    SweptFlange,
    /// A body cut off at a surface (`surface_cut.rs`): a cut that leaves that surface.
    SurfaceCut,
    /// A body cut in two by a plane (`Split` by a plane, both bodies kept): our `split`.
    Split,
    Unsupported(String),
}

/// Classify a KeyWords feature by its type and name (`Extrusion` is the type of both `Boss-ExtrudeN` and `Cut-ExtrudeN`).
pub fn classify(f: &SwFeature) -> Class {
    let (k, name) = (f.kind.as_str(), f.name.as_str());
    let starts = |p: &str| name.starts_with(p) || k.starts_with(p);
    if sheet::is_rules(f) {
        return Class::SheetRules;
    }
    if sheet::is_inert(f) {
        return Class::Skip;
    }
    if sheet::is_base_flange(f) {
        return Class::BaseFlange;
    }
    if sheet::is_edge_flange(f) {
        return Class::EdgeFlange;
    }
    if sheet::is_edge_bend(f) || sheet::is_swept_bend(f) || sheet::is_mirror_bend(f) {
        return Class::Skip;
    }
    if sheet::is_swept_flange(f) {
        return Class::SweptFlange;
    }
    match k {
        "Sketch" | "Plane" | "RefPlane" | "Axis" | "RefAxis" | "Coordinate System" | "CoordSys" | "OriginProfileFeature" | "3DSketch" | "3DProfileFeature" | "Point" | "RefPoint" | "Split Line" | "SplitLine" => Class::Skip,
        _ if k.starts_with("Sketch") => Class::Skip,
        // a thin extrude (`Cut-Extrude-Thin`, `Boss-Extrude-Thin`) sweeps the wall between its sketch curve and the
        // curve's offset: the faces it left are read back as those of a plain extrude of that wall's outline (the
        // same solid; the wall thickness is not a parameter of the rebuilt step)
        "Boss-Extrude" | "Extrusion" | "Cut-Extrude" | "ICE" | "Extrude" | "Boss-Extrude-Thin" | "Cut-Extrude-Thin" => Class::Extrude { cut: starts("Cut") },
        _ if later_draft::is_draft(f) && k != "Sketch" => Class::Draft,
        "Fillet" | "VarFillet" => Class::Fillet,
        "Chamfer" => Class::Chamfer,
        "HoleWizard" | "Hole" => Class::Hole,
        // (a hole wizard feature named for its result: `M5 Clearance Slot`, `Ø15.0 (15) Diameter Slot`, `M5 Clearance Hole`)
        _ if k.ends_with(" Slot") || k.ends_with(" Hole") => Class::Hole,
        "Shell" => Class::Shell,
        "Split" => Class::Split,
        "Rib" => Class::Rib,
        "Revolve" | "RevCut" | "Revolution" | "Revolve-Cut" | "Cut-Revolve" => {
            if name.contains("Thin") || k.contains("Thin") {
                Class::Unsupported("thin revolve".into())
            } else {
                Class::Revolve { cut: k.contains("Cut") || starts("Cut") }
            }
        }
        "Thread" | "CosmeticThread" | "Cosmetic Thread" | "ThreadCosmetic" => Class::Cosmetic,
        "SurfaceCut" | "Cut With Surface" => Class::SurfaceCut,
        other => match sheet::unsupported_note(other) {
            Some(why) => Class::Unsupported(why),
            None => Class::Unsupported(format!("feature type {other}")),
        },
    }
}

/// A sketch frame: origin and axes in world space plus the `plane` reference of the sketch.
#[derive(Debug, Clone)]
pub struct Fr {
    pub o: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
    pub plane: Json,
}

impl Fr {
    pub fn xy(&self, p: Vec3) -> (f64, f64) {
        let d = p - self.o;
        (d.dot(self.x), d.dot(self.y))
    }
}

/// The rebuild in progress.
pub struct Cx<'a> {
    pub m: &'a Model<'a>,
    pub tags: &'a [Vec<(i64, i64)>],
    pub unit_mm: f64,
    pub tree: Tree,
    /// Name of every face of the imported body in our document, as far as it is known.
    pub names: HashMap<FaceId, String>,
    pub notes: Vec<String>,
    /// Faces a later `Draft` feature tilted, and the model with them as they were before it.
    pub later: Vec<later_draft::Later>,
    pub undrafted: Option<&'a Model<'a>>,
    /// The running regeneration of `tree.feats` (see [`session`]).
    pub sess: std::cell::RefCell<session::Session>,
    /// Planar faces read back at the place they had before a later move-face feature pushed them out along their normal:
    /// the distance each was moved (mm). Only the side traces of a profile (`profile::side_chain`) honour it.
    pub shift: HashMap<FaceId, f64>,
    /// The regeneration of the whole history ended with errors (set before the reordered readings are tried).
    pub regen_failed: bool,
    /// For a part that starts with imported bodies, the starting body's name of every face of the file's solid, also
    /// those a later step changed (`names` leaves them out): the supports of a blend fall back to it (`blend.rs`).
    pub start_names: HashMap<FaceId, String>,
}

impl<'a> Cx<'a> {
    /// The sketch plane normal to `z` through `at`: a standard plane (offset) when `z` is a principal axis, else a
    /// plane feature given by its frame. The frame's normal is the standard plane's (+axis), which may be `-z`.
    pub fn frame(&mut self, z: Vec3, at: Vec3) -> Fr {
        if let Some((i, _)) = principal(z) {
            let spec = PlaneSpec::for_axis(i);
            let level = at.dot(spec.zs);
            let plane = self.tree.plane(&spec, level);
            return Fr { o: spec.zs * level, x: spec.xs, y: spec.ys, z: spec.zs, plane };
        }
        let z = z.normalize();
        let a = [Vec3::X, Vec3::Y, Vec3::Z];
        let k = (0..3).min_by(|&i, &j| ck_recog::model::comp(z, i).abs().total_cmp(&ck_recog::model::comp(z, j).abs())).unwrap();
        let x = (a[k] - z * a[k].dot(z)).normalize();
        let y = z.cross(x);
        let o = z * at.dot(z);
        let id = self.tree.ids.next();
        self.tree.push(
            Obj::new()
                .put("type", "plane")
                .put("id", id.as_str())
                .put("mode", "frame")
                .put("origin", ck_recog::emit::vec3(o))
                .put("xDir", ck_recog::emit::vec3(x))
                .put("yDir", ck_recog::emit::vec3(y))
                .build(),
        );
        Fr { o, x, y, z, plane: Obj::new().put("kind", "feature").put("id", id.as_str()).build() }
    }

    /// The file tags the face as an end cap of feature `feat`.
    pub fn is_cap(&self, f: FaceId, feat: i64) -> bool {
        self.tags.get(f.idx()).is_some_and(|v| v.iter().any(|t| t.0 == feat && t.1 == KIND_CAP))
    }

    /// The feature that made a face of the imported body (its smallest tag).
    pub fn tag_of(&self, f: FaceId) -> Option<i64> {
        self.tags.get(f.idx()).and_then(|v| v.iter().map(|t| t.0).min())
    }

    /// Our name of a face of the imported body. A piece a split line cut out of a face (it carries the split line's
    /// tag only, and the split line is not rebuilt) is part of the face its same-surface neighbours across the split
    /// belong to, and so is named like it.
    pub fn name_of(&self, f: FaceId) -> Result<String, String> {
        self.lookup(f).ok_or_else(|| format!("face {} (feature {:?}) has no name in the rebuilt document", self.m.b.face_id_str(f), self.tag_of(f)))
    }

    /// [`Cx::name_of`] without the error.
    pub fn lookup(&self, f: FaceId) -> Option<String> {
        if let Some(n) = self.names.get(&f) {
            return Some(n.clone());
        }
        let split_only = |g: FaceId| self.tags.get(g.idx()).is_some_and(|v| !v.is_empty() && v.iter().all(|t| t.1 == KIND_SPLIT));
        if !split_only(f) {
            return None;
        }
        // walk the pieces: split-only neighbours on the same surface, until one is named
        let mut seen = vec![f];
        let mut todo = vec![f];
        while let Some(g) = todo.pop() {
            for e in self.m.edges(g) {
                let Some(h) = self.m.across(e, g) else { continue };
                if seen.contains(&h) || !same_surface_kind(self.m.kind(g), self.m.kind(h)) {
                    continue;
                }
                if let Some(n) = self.names.get(&h) {
                    return Some(n.clone());
                }
                if split_only(h) {
                    seen.push(h);
                    todo.push(h);
                }
            }
        }
        None
    }
}

/// Points of a face: its vertices, plus the mid point of every edge (so a face bounded by a closed circle has
/// points on it).
pub fn face_points(m: &Model, f: FaceId) -> Vec<Vec3> {
    let mut out = vec![];
    for e in m.b.face_edges(f) {
        out.push(m.p0(e));
        out.push(m.p1(e));
        out.push(m.mid(e));
    }
    out
}

/// Rebuild the history of a tagged body. When it stops on a chamfer or fillet, the blend is also tried earlier in
/// the history (see [`hoisted`]). A history that does not rebuild in the order of the file's feature list is read again in
/// the order the file itself rebuilt the features, where its saved states show another one (see [`oracle::regen_order`]).
pub fn rebuild_history(t: &Tagged) -> Outcome {
    // (a refused fillet or chamfer is not searched for the largest size that builds while the history is read: the reader
    // only asks whether a step builds, and each search costs several more builds of the blend; see `max_size.rs`)
    struct Search(bool);
    impl Drop for Search {
        fn drop(&mut self) {
            ck_model::features::max_size::set_blend_search(self.0);
        }
    }
    let _restore = Search(ck_model::features::max_size::blend_search_enabled());
    ck_model::features::max_size::set_blend_search(false);
    // (the reads below share their regenerations: `session::pooled`; the file's intermediate solids they build share the
    // reader's content memos: `ck_sldprt::build::keeping_memos`, and all the bodies are measured about one point, so a face
    // most of them have is measured once)
    let (o, kept) = session::pooled(|| {
        ck_sldprt::build::keeping_memos(|| {
            ck_topo::mass::about_one_point(ck_topo::mass::ref_point_of(t.body), || {
                let o = rebuild_history_in(t);
                let k = kept::with_kept_steps(t, &o);
                (o, k)
            })
        })
    });
    // (where nothing of the history is editable on its own, features read from the solid's shape are worth more than a
    // history that is mostly kept steps)
    match kept {
        Some(k) if o.editable() || kept::mostly_read(&k) => k,
        k => {
            let s = imported::or_by_shape(t, o);
            if s.editable() { s } else { k.unwrap_or(s) }
        }
    }
}

fn rebuild_history_in(t: &Tagged) -> Outcome {
    // a solid converted to sheet metal, seen as the sheet metal features that make its body (kept when they do)
    if let Some((feats, tags)) = sheet::convert_view(t.features, &t.tags, t.body, t.unit_mm) {
        let t2 = Tagged { body: t.body, tags, features: &feats, unit_mm: t.unit_mm, start: None };
        let mut o = rebuild_history_plain(&t2);
        if std::env::var("SW_CONVERT_DEBUG").is_ok() {
            eprintln!("CONVERT view: exact {} close {} prefix {} fallback {:?} errors {:?} verify {:?}", o.exact(), o.close(), o.prefix, o.fallback, o.errors, o.verify.as_ref().map(|v| (v.rel, v.area_rel)));
            for s in &o.steps {
                eprintln!("  {:?} {} [{}] {}", s.status, s.kind, s.name, s.note.chars().take(300).collect::<String>());
            }
        }
        if o.exact() || o.close() {
            for s in o.steps.iter_mut() {
                if let Some(f) = t.features.iter().find(|f| f.id == s.sw_id && f.kind != s.kind) {
                    s.note = format!("read as a {}: {}", s.kind, s.note);
                    s.kind = f.kind.clone();
                }
            }
            o.notes.push("a solid converted to sheet metal: its plate read as a base flange and its sketched bends as edge flanges (the same body; the solid as it was imported is not in the file)".to_string());
            return o;
        }
    }
    rebuild_history_plain(t)
}

fn rebuild_history_plain(t: &Tagged) -> Outcome {
    let out = rebuild_history_listed(t);
    if out.exact() || out.close() {
        return out;
    }
    let score = |o: &Outcome| if o.exact() { (3, 0) } else if o.close() { (2, 0) } else { (1, o.prefix) };
    let out = match oracle::regen_order(t.body, t.features) {
        Some(fs) => {
            let t2 = Tagged { body: t.body, tags: t.tags.clone(), features: &fs, unit_mm: t.unit_mm, start: t.start.clone() };
            let mut o2 = rebuild_history_listed(&t2);
            if score(&o2) >= score(&out) {
                o2.notes.push("features read in the order the file rebuilt them (its saved states), not the order of its feature list".to_string());
                o2
            } else {
                out
            }
        }
        None => out,
    };
    if out.exact() || out.close() || !staged_on() {
        return out;
    }
    // each feature from the file's own solid after it (`staged.rs`): with the file's sketches, then with sketches drawn from
    // the faces
    let mut best = out;
    for sketches in [true, false] {
        let prev = sketch_profile::prefer(sketches && sketch_profile::preferred());
        let before = sketch_profile::WRITTEN.with(|w| w.borrow()[0]);
        let o = staged::read(t, kept::Keep::default());
        // (a reading that wrote none of the file's sketches is the reading without them)
        let used = sketch_profile::WRITTEN.with(|w| w.borrow()[0]) > before;
        sketch_profile::prefer(prev);
        let Some((o, checked)) = o else {
            if std::env::var("SW_STAGED_DEBUG").is_ok() {
                eprintln!("STAGED: not read");
            }
            break;
        };
        let done = o.exact() || o.close();
        if std::env::var("SW_STAGED_DEBUG").is_ok() {
            eprintln!("STAGED (file sketches {sketches}): exact {} close {} prefix {} of {} fallback {:?} errors {:?}", o.exact(), o.close(), o.prefix, o.steps.len(), o.fallback, o.errors);
            for (i, s) in o.steps.iter().enumerate() {
                let c = o.checks.get(i);
                eprintln!("  {i:3} {:?} {} [{}] vol {:?} ok {:?} {}", s.status, s.kind, s.name, c.and_then(|c| c.vol), c.map(|c| c.ok()), s.note.chars().take(220).collect::<String>());
            }
        }
        // (an equal prefix: the reading whose every step has the file's own solid behind it)
        // (the reading without the file's sketches only when it does better: an equal one would drop their relations)
        if score(&o) > score(&best) || (score(&o) == score(&best) && checked && sketches) || (sketches && std::env::var("SW_STAGED_FORCE").is_ok()) {
            best = o;
        }
        if done || !prev || !used {
            break;
        }
    }
    best
}

thread_local! {
    static STAGED: std::cell::Cell<bool> = const { std::cell::Cell::new(true) };
}

/// Switch the reading from the file's states (`staged.rs`; returns the previous setting): the corpus compares with and without.
pub fn staged(on: bool) -> bool {
    STAGED.with(|x| x.replace(on))
}

fn staged_on() -> bool {
    STAGED.with(|x| x.get()) && std::env::var("SW_NO_STAGED").is_err()
}

fn rebuild_history_listed(t: &Tagged) -> Outcome {
    // the history carries the file's own sketches (dimensions, relations) where they give the profile the faces give; a body the
    // rebuild then fails to reproduce is rebuilt once more with sketches drawn from the faces, and the better outcome is kept
    if !sketch_profile::preferred() {
        return rebuild_history_with(t);
    }
    let written = || sketch_profile::WRITTEN.with(|w| w.borrow()[0]);
    let mut before = written();
    let prev = sketch_profile::prefer(true);
    // first with the sketches that are wider than the faces' profile as well (a sketch that runs past the stock); a body that
    // read does not reproduce is read again with only the sketches that draw the faces' profile
    let prev_wider = sketch_profile::wider(true);
    let taken = sketch_profile::WIDER_TAKEN.with(|c| c.get());
    let wide = rebuild_history_with(t);
    sketch_profile::wider(false);
    let none_taken = sketch_profile::WIDER_TAKEN.with(|c| c.get()) == taken;
    let with = if none_taken || wide.exact() || wide.close() {
        wide
    } else {
        // (the sketches counted are those of the read that is kept: a read that wrote none of the file's sketches is the read
        // without them, whatever the wider read before it wrote, and is not made a second time)
        // (the wider read stays when it keeps the longer prefix: a sketch wider than the faces' profile is the file's own
        // outline where a later feature filled part of what the cut took)
        let b0 = before;
        before = written();
        let narrow = rebuild_history_with(t);
        let score = |o: &Outcome| if o.exact() { (3, 0) } else if o.close() { (2, 0) } else { (1, o.prefix) };
        if score(&wide) > score(&narrow) {
            before = b0;
            wide
        } else {
            narrow
        }
    };
    sketch_profile::wider(prev_wider);
    let used = written() > before;
    let out = if used && !(with.exact() || with.close()) {
        sketch_profile::prefer(false);
        let without = rebuild_history_with(t);
        if std::env::var("SKETCH_DEBUG").is_ok() {
            let why = |o: &Outcome| format!("exact {} close {} prefix {} {:?} {:?}", o.exact(), o.close(), o.prefix, o.fallback.as_deref().map(|f| f.chars().take(160).collect::<String>()), o.steps.iter().find(|s| s.status == Status::Unsupported).map(|s| format!("{}: {}", s.name, s.note.chars().take(160).collect::<String>())));
            eprintln!("SKETCH_DEBUG with the file's sketches: {}; without: {}", why(&with), why(&without));
        }
        let score = |o: &Outcome| if o.exact() { (3, 0) } else if o.close() { (2, 0) } else { (1, o.prefix) };
        if score(&without) > score(&with) {
            without
        } else {
            with
        }
    } else {
        with
    };
    sketch_profile::prefer(prev);
    out
}

pub(crate) fn rebuild_history_with(t: &Tagged) -> Outcome {
    if let Some(o) = imported::rebuild(t) {
        return o;
    }
    // foreign bodies brought in after the part's own features: those features on their own bodies, then the foreign ones
    if let Some(o) = late::rebuild(t) {
        return o;
    }
    let o = rebuild_ordered(t);
    if o.exact() || o.close() {
        return o;
    }
    let o = hoisted(t, &o).unwrap_or(o);
    // imported bodies (at the start or joined later): the steps after them on the file's solid with their material undone
    match undo::rebuild(t) {
        Some(u) if u.exact() || u.close() || undo::kept(&u) > undo::kept(&o) => u,
        _ => o,
    }
}

/// A chamfer or fillet that SolidWorks ran after another blend can meet that blend's faces at a vertex where the
/// kernel ends it differently (a chamfer plane that runs on past the end of its edge, down the slanted faces of an
/// earlier chamfer, is capped at the edge's end): the blend picks its edges from faces of the base solid only, so
/// run before the earlier blends it cuts the same corner. A blend that removes the corner wedge (a planar cut) or
/// adds the corner round leaves the same solid in either order. The history is read again with the step that
/// stopped it moved before each earlier blend (nearest first) and kept only when the whole body then verifies.
thread_local! {
    /// Inside a trial read of `hoisted`: only a read that verifies whole is used, so the work that salvages a partial one
    /// (reformulations, the editable prefix) is skipped.
    static TRIAL: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

fn hoisted(t: &Tagged, o: &Outcome) -> Option<Outcome> {
    let id = o.remainder.as_ref()?.from.0;
    let blend = |f: &SwFeature| matches!(classify(f), Class::Fillet | Class::Chamfer);
    let p = t.features.iter().position(|f| f.id == id)?;
    if !blend(&t.features[p]) {
        return None;
    }
    // (a blend can only run before another to change the corner they make where the two meet on the final body)
    let model = Model::new(t.body);
    let earlier: Vec<usize> = (0..p).rev().filter(|&q| blend(&t.features[q]) && reorder::touches(t, &model, id, t.features[q].id)).take(3).collect();
    for q in earlier {
        let mut fs: Vec<SwFeature> = t.features.to_vec();
        let f = fs.remove(p);
        let name = f.name.clone();
        fs.insert(q, f);
        let t2 = Tagged { body: t.body, tags: t.tags.clone(), features: &fs, unit_mm: t.unit_mm, start: t.start.clone() };
        TRIAL.with(|t| t.set(true));
        let mut o2 = rebuild_ordered(&t2);
        TRIAL.with(|t| t.set(false));
        if o2.fallback.is_none() && (o2.exact() || o2.close()) {
            let before = t.features[q].name.clone();
            o2.notes.push(format!("{name} read back before {before} (geometry-equivalent, not the file's order)"));
            for s in o2.steps.iter_mut().filter(|s| s.sw_id == id) {
                s.note = format!("{} (before {before}: geometry-equivalent, not the file's order)", s.note);
            }
            return Some(o2);
        }
    }
    None
}


fn rebuild_ordered(t: &Tagged) -> Outcome {
    // a later draft turns its faces about a neutral plane that the file does not say: each candidate in turn
    let nv = later_draft::variants(&Model::new(t.body), &t.tags, t.features).max(1);
    let mut best = rebuild_ordered_v(t, 0);
    for v in 1..nv {
        if best.fallback.is_none() {
            break;
        }
        let o = rebuild_ordered_v(t, v);
        if o.fallback.is_none() || o.prefix > best.prefix {
            best = o;
        }
    }
    best
}

fn rebuild_ordered_v(t: &Tagged, variant: usize) -> Outcome {
    read_v(t, variant, None)
}

/// [`rebuild_ordered_v`], with the document started by `start` (the starting body of an imported part, `undo.rs`).
pub(crate) fn read_v(t: &Tagged, variant: usize, start: Option<&undo::Start>) -> Outcome {
    sheet::reset();
    let m = Model::new(t.body);
    let later = later_draft::find(&m, &t.tags, t.features, variant);
    let mu = if later.is_empty() { None } else { Some(m.with_kinds(&later.iter().map(|l| (l.face, l.before.clone())).collect::<Vec<_>>())) };
    let mut cx = Cx { m: &m, tags: &t.tags, unit_mm: t.unit_mm, tree: Tree::default(), names: HashMap::new(), notes: vec![], later, undrafted: mu.as_ref(), sess: Default::default(), shift: HashMap::new(), regen_failed: false, start_names: HashMap::new() };
    if start.is_some() {
        cx.sess = std::cell::RefCell::new(session::Session::with_start(t.start.clone()));
    }
    let mut groups: HashMap<i64, Vec<FaceId>> = HashMap::new();
    for &f in &m.faces {
        let mut ids: Vec<i64> = t.tags.get(f.idx()).map(|v| v.iter().map(|t| t.0).collect()).unwrap_or_default();
        ids.sort();
        ids.dedup();
        for id in ids {
            groups.entry(id).or_default().push(f);
        }
    }
    let mut holes: Option<Vec<ck_recog::holes::Hole>> = None;
    // feature ranges each rebuilt SolidWorks feature emitted (patterns and mirrors name their seeds through them)
    let mut made: HashMap<i64, (usize, usize)> = HashMap::new();
    let mut steps = vec![];
    // our features of each step (`cx.tree.feats[a..b]`)
    let mut ranges: Vec<(usize, usize)> = vec![];
    let mut fallback = None;
    let order = sheet::leg_round_order(&m, &t.tags, t.features);
    for f in order.into_iter().map(|i| &t.features[i]) {
        let class = classify(f);
        if class == Class::Skip {
            continue;
        }
        let faces = groups.get(&f.id).cloned().unwrap_or_default();
        if let Some(st) = start.filter(|st| st.src.contains(&f.id)) {
            // the starting body stands for every source feature: the first one holds the document's start features (in
            // place of the body so far: its faces are the starting body's from here on)
            let first = steps.iter().all(|s: &Step| !st.src.contains(&s.sw_id));
            let n = cx.tree.feats.len();
            if first {
                let (feats, names, all) = undo::place(st, &mut cx.tree.ids);
                cx.tree.feats.extend(feats);
                cx.names = names;
                cx.start_names = all;
            }
            let n1 = cx.tree.feats.len();
            ranges.push((n, n1));
            let (status, note) = if first { (Status::Rebuilt, st.note.clone()) } else { (Status::Skipped, "part of the starting body (the file's solid with the later steps undone)".to_string()) };
            steps.push(Step { sw_id: f.id, name: f.name.clone(), kind: f.kind.clone(), faces: faces.len(), status, note });
            made.insert(f.id, (n, n1));
            continue;
        }
        // after the starting body only steps whose material can be undone (extrudes, revolves, fillets, chamfers and
        // holes) are kept, so the read ends at the first other step that made faces (it would only be read on material it did
        // not make)
        if let Some(st) = start {
            let past = steps.iter().any(|s| st.src.contains(&s.sw_id));
            if past && !faces.is_empty() && !matches!(class, Class::Extrude { .. } | Class::Revolve { .. } | Class::Cosmetic | Class::Fillet | Class::Chamfer | Class::Hole) && f.kind != "Mirror" {
                let n = cx.tree.feats.len();
                ranges.push((n, n));
                let why = "after the starting body: a step whose material is not undone in it".to_string();
                fallback = Some(format!("{} ({}): {}", f.name, f.kind, why));
                steps.push(Step { sw_id: f.id, name: f.name.clone(), kind: f.kind.clone(), faces: faces.len(), status: Status::Unsupported, note: why });
                break;
            }
        }
        if class == Class::Draft {
            let first = cx.tree.feats.len();
            let mut step = Step { sw_id: f.id, name: f.name.clone(), kind: f.kind.clone(), faces: faces.len(), status: Status::Rebuilt, note: String::new() };
            match later_draft::rebuild(&mut cx, f) {
                Ok((note, status)) => {
                    step.note = note;
                    step.status = status;
                    made.insert(f.id, (first, cx.tree.feats.len()));
                    ranges.push((first, cx.tree.feats.len()));
                    steps.push(step);
                    continue;
                }
                Err(why) => {
                    cx.tree.feats.truncate(first);
                    ranges.push((first, first));
                    step.status = Status::Unsupported;
                    step.note = why.clone();
                    fallback = Some(format!("{} ({}): {}", f.name, f.kind, why));
                    steps.push(step);
                    break;
                }
            }
        }
        let mut step = Step { sw_id: f.id, name: f.name.clone(), kind: f.kind.clone(), faces: faces.len(), status: Status::Rebuilt, note: String::new() };
        if faces.is_empty() && f.kind == "Move Face" {
            if let Some(note) = moveface::rebuild(&mut cx, f, t.features, &steps, &mut ranges, &mut made, &groups) {
                step.note = note;
                let n = cx.tree.feats.len();
                made.insert(f.id, (n - 1, n));
                ranges.push((n - 1, n));
                steps.push(step);
                continue;
            }
        }
        if class == Class::SheetRules {
            let first = cx.tree.feats.len();
            match sheet::rules(&mut cx, f) {
                Ok(note) => {
                    step.note = note;
                    made.insert(f.id, (first, cx.tree.feats.len()));
                    ranges.push((first, cx.tree.feats.len()));
                    steps.push(step);
                    continue;
                }
                Err(why) => {
                    ranges.push((first, first));
                    step.status = Status::Unsupported;
                    step.note = why.clone();
                    fallback = Some(format!("{} ({}): {}", f.name, f.kind, why));
                    steps.push(step);
                    break;
                }
            }
        }
        if faces.is_empty() {
            step.status = Status::Skipped;
            // (a Move Face after the starting body leaves the faces it moved with the tags they had: the starting body is
            // the file's solid, so it holds them where the move left them)
            step.note = if f.kind == "Move Face" && start.is_some() { "no faces of its own on the final body: the faces it moved are part of the starting body, where the move left them".into() } else { "no faces on the final body".into() };
            let n = cx.tree.feats.len();
            ranges.push((n, n));
            steps.push(step);
            continue;
        }
        let first = cx.tree.feats.len();
        let r = read_class(&mut cx, t.features, f, &class, &faces, &groups, &made, &mut holes, start);
        match r {
            Ok(note) => {
                step.note = note;
                if matches!(class, Class::Cosmetic | Class::Fillet | Class::Extrude { .. }) && cx.tree.feats.len() == first {
                    step.status = Status::Skipped;
                }
                made.insert(f.id, (first, cx.tree.feats.len()));
                ranges.push((first, cx.tree.feats.len()));
            }
            Err(why) => {
                // what the failed read-back emitted is not part of any prefix
                cx.tree.feats.truncate(first);
                ranges.push((first, first));
                step.status = Status::Unsupported;
                step.note = why.clone();
                fallback = Some(format!("{} ({}): {}", f.name, f.kind, why));
                steps.push(step);
                break;
            }
        }
        steps.push(step);
    }
    // a history that stops (here or at its regen) may still read back in a geometry-equivalent order (`opening.rs`)
    let alt = |cx: &mut Cx, steps: &[Step], ranges: &[(usize, usize)]| {
        // (a trial read of the hoisting below only matters when it verifies whole: no further reordering inside it)
        if TRIAL.with(|t| t.get()) || start.is_some() {
            return None;
        }
        opening::reformulate(t, cx, steps, ranges, &groups).or_else(|| reorder::reformulate(t, cx, steps, ranges)).or_else(|| swap::reorder(t))
    };

    if fallback.is_some() {
        if let Some(o) = alt(&mut cx, &steps, &ranges) {
            return o;
        }
    }
    // features a step wants run earlier (the filler of a round, `hoist.rs`)
    let (mut ranges, mut hfeats) = (ranges, cx.tree.feats.clone());
    hoist::apply(&mut hfeats, &mut ranges, &steps);
    let mut out = Outcome { features: hfeats, steps, body: None, verify: None, errors: vec![], fallback, notes: std::mem::take(&mut cx.notes), prefix: 0, remainder: None, checks: vec![], ranges };
    if out.fallback.is_some() {
        if !TRIAL.with(|t| t.get()) && start.is_none() {
            keep_prefix(t, &mut out, &cx.sess);
        }
        return out;
    }
    if out.features.is_empty() {
        // (a body none of whose faces was made by a listed feature is not the body these features built: the file kept the
        // body of another configuration, whose features the list of the saved configuration does not have)
        let listed: std::collections::HashSet<i64> = t.features.iter().map(|f| f.id).collect();
        let foreign = t.tags.iter().filter(|v| !v.is_empty() && v.iter().all(|x| !listed.contains(&x.0))).count();
        out.fallback = Some(if foreign > 0 && foreign == t.body.num_faces() {
            format!("no feature rebuilt: none of the body's {foreign} faces was made by a feature of the feature list (they carry the ids of features the list does not have), so the body in the file is not the one these features built (the body of another configuration, say)")
        } else {
            "no feature rebuilt".into()
        });
        return out;
    }
    if start.is_some_and(|st| !st.verify) {
        out.fallback = Some("not verified (a first reading: which steps to undo)".into());
        return out;
    }
    full_regen_in(t, &mut out, &cx.sess);
    if out.fallback.is_some() {
        cx.regen_failed = !out.errors.is_empty();
        if let Some(o) = alt(&mut cx, &out.steps, &out.ranges) {
            return o;
        }
        if !TRIAL.with(|t| t.get()) && start.is_none() {
            keep_prefix(t, &mut out, &cx.sess);
        }
    }
    out
}

/// One feature read back from its faces `faces` of the body of `cx` (the features it emits go to `cx.tree`).
#[allow(clippy::too_many_arguments)]
pub(crate) fn read_class(
    cx: &mut Cx,
    features: &[SwFeature],
    f: &SwFeature,
    class: &Class,
    faces: &[FaceId],
    groups: &HashMap<i64, Vec<FaceId>>,
    made: &HashMap<i64, (usize, usize)>,
    holes: &mut Option<Vec<ck_recog::holes::Hole>>,
    start: Option<&undo::Start>,
) -> Result<String, String> {
if sheet::read_early_done(f.id) {
        return Ok("cut before the mirror of the sheet that copies it (the file rebuilds it there)".into());
    }
    match class {
        Class::Extrude { cut } => match if *cut { sheet::cut(cx, f, faces) } else { None } {
            Some(r) => r,
            None => draft::plain_or_drafted(cx, f, faces, *cut),
        },
        Class::Fillet => match sheet::rounds_onto_bends(cx, faces, features) {
            // (a round that runs from a leg onto a bend: the leg's outline has its corner back, the round is a fillet of it;
            // the feature's other rounds, if any, stay in the outlines they are part of)
            Some(Ok((rounds, saved))) => {
                let first = cx.tree.feats.len();
                // (the feature's other rounds must be corner rounds of a plate or a leg, which are part of their outlines)
                let rest: Vec<FaceId> = faces.iter().copied().filter(|g| !rounds.iter().any(|r| r.0 == *g)).collect();
                let r = if rest.is_empty() || sheet::fold_round(cx, &rest, features).is_some() { sheet::fillet_corners(cx, &rounds) } else { Err("its other rounds are not corner rounds of a plate or of a leg".into()) };
                match r {
                    Ok(note) => Ok(format!("{} round(s) that run from a leg onto a bend, read as a fillet of the corner the leg's outline had before it; {note}", rounds.len())),
                    Err(e) => {
                        cx.tree.feats.truncate(first);
                        sheet::undo_profiles(cx, saved);
                        Err(format!("a round that runs from a leg onto a bend: {e}"))
                    }
                }
            }
            Some(Err(e)) => Err(e),
            None => match sheet::fold_round(cx, faces, features) {
                Some(note) => Ok(note),
                None => blend::blend(cx, f, faces, false),
            },
        },
        Class::Chamfer => blend::blend(cx, f, faces, true),
        Class::Hole => {
            // (a slot that opens to the rim of the sheet of a sheet metal part is part of the plate's outline; a round hole through
            // it is a cut of its flat pattern, which later flanges can follow)
            let sheet_note = sheet::rim_cut(cx, faces).or_else(|| match sheet::round_hole_cut(cx, f, faces) {
                Some(Ok(note)) => Some(note),
                _ => None,
            });
            match sheet_note {
                Some(note) => Ok(note),
                None => {
                    let hs = holes.get_or_insert_with(|| ck_recog::holes::find_holes(cx.m, &mut Default::default()));
                    // a hole whose mouth is no plain circle (it breaks through an edge) is still a round cut
                    hole::hole(cx, f, faces, hs)
                        .or_else(|e| profile::extrude(cx, f, faces, true).map(|n| format!("as a cut ({e}): {n}")))
                        .or_else(|e| hole::hole_own(cx, f, faces).map_err(|g| format!("{e}; from its own faces: {g}")))
                }
            }
        }
        Class::Shell => shell::shell(cx, f, faces),
        Class::Split => split_body(cx, faces),
        Class::Rib => rib::rebuild(cx, f, faces),
        Class::BaseFlange => sheet::base_flange(cx, f, faces),
        Class::EdgeFlange => sheet::edge_flange(cx, f, faces, features),
        Class::SweptFlange => sheet::swept_flange(cx, f, faces, features),
        Class::Revolve { cut } => revolve::revolve(cx, f, faces, *cut),
        Class::SurfaceCut => surface_cut::rebuild(cx, f, faces),
        // (a thread that made faces of its own is modelled: swept along a helix, `thread.rs`)
        Class::Cosmetic => cosmetic(cx, f, faces).or_else(|e| thread::rebuild(cx, f, faces).map_err(|w| format!("{e}; {w}"))),
        // (after an imported starting body a mirror is undone only as a mirror of the whole body)
        // (a mirror of the whole sheet: joined to the sheet at the free end of a flange)
        Class::Unsupported(why) if start.is_none() && f.kind == "Mirror" && cx.tree.feats.iter().any(|j| j.get_str("type") == Some("baseFlange")) => {
            sheet_mirror(cx, f, features).unwrap_or_else(|| Err(format!("{why}; no plane mirrors the sheet onto the mirror's faces")))
        }
        Class::Unsupported(why) if start.is_some() && f.kind == "Mirror" => body_mirror(cx, f, &start.expect("checked").src).unwrap_or_else(|| Err(format!("{why}; no plane mirrors the body onto the mirror's faces"))),
        Class::Unsupported(why) => match pattern::rebuild(cx, f, faces, &pattern::Env { groups, made, features })
            .or_else(|| loft::rebuild(cx, f, faces))
            .or_else(|| sweep::rebuild(cx, f, faces))
        {
            // (a mirror whose faces are the image of the whole body, joined to it across the plane: a mirror of the body)
            Some(Err(e)) if f.kind == "Mirror" && start.is_none() => whole_mirror(cx, f).unwrap_or(Err(e)),
            None if f.kind == "Mirror" && start.is_none() => whole_mirror(cx, f).unwrap_or_else(|| Err(why.clone())),
            Some(r) => r,
            None => Err(why.clone()),
        },
        Class::Skip | Class::Draft | Class::SheetRules => unreachable!(),
    }
}

/// A `Split` that cuts the one body of the part in two by a plane and keeps both: the faces it made are the cut faces
/// of the two halves, one plane facing both ways. Written as our `split` in that plane (the plane as a standard plane
/// offset or a plane feature, `Cx::frame`); the cut faces take the names the rebuilt document gives them. Only a part
/// that is one body at that point, or of one body of several: that body by its name (the one holding the cut).
fn split_body(cx: &mut Cx, faces: &[FaceId]) -> Result<String, String> {
    let m = cx.m;
    if faces.is_empty() {
        return Err("no cut face of the split on the file's solid".into());
    }
    let Kind::Plane { n: n0, d: d0 } = m.kind(faces[0]).clone() else { return Err("a cut face of the split is not planar".into()) };
    for &g in faces {
        match m.kind(g) {
            Kind::Plane { n, d } if ((*n - n0).len() < 1e-7 && (d - d0).abs() < 1e-6 * (1.0 + d0.abs())) || ((*n + n0).len() < 1e-7 && (d + d0).abs() < 1e-6 * (1.0 + d0.abs())) => {}
            _ => return Err("the cut faces of the split do not lie on one plane".into()),
        }
    }
    let before = cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b);
    let lumps = before.as_ref().map(|b| b.lump_ids().count());
    // a split of one body of several: the body named, the one that holds a point inside a cut face
    let mut target: Option<String> = None;
    if let (Some(b), Some(k)) = (before.as_ref(), lumps) {
        if k > 1 {
            let pts = face_points(m, faces[0]);
            let mean = pts.iter().fold(Vec3::ZERO, |a, &p| a + p) * (1.0 / pts.len().max(1) as f64);
            let inside = |q: Vec3| matches!(ck_ops::boolean::classify::point_in_face(m.b, faces[0], q, 1e-6), ck_ops::boolean::classify::Where::In);
            let at = std::iter::once(mean).chain(pts.iter().map(|&p| p + (mean - p) * 0.01)).find(|&q| inside(q));
            let hold: Vec<_> = at
                .map(|q| {
                    b.lump_ids()
                        .filter(|&l| {
                            let one = ck_ops::interference::extract_lump(b, l);
                            ck_ops::contain::Containment::new(&one, 1e-6).classify_point(q, 1e-6) == ck_ops::contain::Loc::In
                        })
                        .collect()
                })
                .unwrap_or_default();
            // (an unnamed body made as a new body by one feature: that feature names it)
            let origin = |l| ck_topo::mass::lump_faces(b, l).into_iter().map(|g| b.face_id_str(g).split('.').next().unwrap_or("").to_string()).find(|o| !o.is_empty());
            target = match hold.as_slice() {
                [l] => b.lump(*l).name.clone().or_else(|| {
                    let o = origin(*l)?;
                    let one_lump = b.lump_ids().filter(|&x| origin(x).as_deref() == Some(o.as_str())).count() == 1;
                    let j = cx.tree.feats.iter_mut().find(|j| j.get_str("id") == Some(o.as_str()) && j.get_str("op") == Some("newBody")).filter(|_| one_lump)?;
                    let name = format!("body {o}");
                    j.set("body", name.as_str());
                    Some(name)
                }),
                _ => None,
            };
            if target.is_none() {
                return Err(format!("a split of one body of several ({k} bodies before it): no one body named or made as a new body holds the cut"));
            }
        }
    }
    if lumps.is_none() {
        return Err("a split with no body before it".into());
    }
    // (the plane's normal along a principal axis's positive direction, so that a standard plane offset serves)
    let (n, d) = match principal(n0) {
        Some((_, sg)) if sg < 0.0 => (-n0, -d0),
        _ => (n0, d0),
    };
    let plane = cx.frame(n, n * d).plane;
    let id = cx.tree.ids.next();
    let mut o = Obj::new().put("type", "split").put("id", id.as_str()).put("plane", plane);
    if let Some(t) = &target {
        o = o.put("target", Obj::new().put("body", t.as_str()).build());
    }
    cx.tree.push(o.build());
    // the cut faces, and the faces the plane cut in two (their old names now stand for two pieces), by the rebuilt
    // document's names: the face of the same surface under a point of each
    if let Ok((Some(b), _)) = cx.sess.borrow_mut().rebuild(&cx.tree.feats) {
        let mb = Model::new(&b);
        let live: std::collections::HashSet<String> = mb.faces.iter().map(|&h| b.face_id_str(h)).collect();
        // (only the cut faces: the faces the plane cut in two keep their old names, which select the piece under a
        // point, `{face, at}`; SolidWorks keeps a face's id on one piece, so a piece name carried by the tags could be
        // the other piece's)
        let _ = &live;
        let stale: Vec<FaceId> = faces.to_vec();
        for g in stale {
            let kg = m.kind(g).clone();
            let pts = face_points(m, g);
            // (the piece holding most of the face's boundary points: the pieces of a face cut in two share the points on
            // the cut)
            let hit = mb
                .faces
                .iter()
                .copied()
                .filter(|&h| crate::blend::same_surface(&kg, mb.kind(h)))
                .map(|h| (h, pts.iter().filter(|&&p| !matches!(ck_ops::boolean::classify::point_in_face(&b, h, p, 1e-6), ck_ops::boolean::classify::Where::Out)).count()))
                .filter(|&(_, k)| k == pts.len())
                .map(|(h, _)| h)
                .next();
            if std::env::var("SW_SPLIT_DEBUG").is_ok() {
                let c = pts.iter().fold(Vec3::ZERO, |a, &p| a + p) * (1.0 / pts.len().max(1) as f64);
                eprintln!("SPLIT {} {:?} at {:?} -> {:?}", m.b.face_id_str(g), cx.names.get(&g), c, hit.map(|h| b.face_id_str(h)));
            }
            if let Some(h) = hit {
                cx.names.insert(g, b.face_id_str(h));
            }
        }
    }
    Ok(format!("split in the plane n=({:.4}, {:.4}, {:.4}) at {:.4}, both bodies kept", n.x, n.y, n.z, d))
}

/// A mirror of the whole body after an imported starting body (`unmirror.rs`), as our `mirror` with `body: true`.
fn body_mirror(cx: &mut Cx, f: &SwFeature, src: &std::collections::HashSet<i64>) -> Option<Result<String, String>> {
    let fd = unmirror::find(cx.m, cx.tags, f.id, src)?;
    let plane = cx.frame(fd.n, fd.n * fd.c).plane;
    let id = cx.tree.ids.next();
    cx.tree.push(Obj::new().put("type", "mirror").put("id", id.as_str()).put("seeds", Json::Arr(vec![])).put("plane", plane).put("body", true).build());
    Some(Ok(format!("mirror of the body in the plane n=({:.4}, {:.4}, {:.4}) at {:.4}", fd.n.x, fd.n.y, fd.n.z, fd.c)))
}

/// A `Mirror` of the whole sheet of a sheet metal part: the plane that carries every face the mirror made onto a face
/// of the sheet before it, our `mirror` of the body there (the kernel joins the image to the sheet at the free end of
/// a flange that reaches the plane). The final body shows such a flange's leg merged with its image, so its outline
/// is cut back to the plane first.
///
/// A hole the file cuts before the mirror though its feature is listed after it (the mirror copies it) is cut in the
/// image here, read from the copy's own faces.
/// A `Mirror` of the whole solid (its faces the images of faces of every earlier feature, those across the plane joined
/// with their seeds), as our `mirror` with `body: true`.
fn whole_mirror(cx: &mut Cx, f: &SwFeature) -> Option<Result<String, String>> {
    let src: std::collections::HashSet<i64> = cx.tags.iter().flatten().map(|t| t.0).filter(|&id| id != f.id).collect();
    // (a face of the image whose seed a later step changed has no image on the final body: one in eight may miss, the
    // step's checks hold the plane to the rest)
    let n = cx.m.faces.iter().filter(|&&g| cx.tags.get(g.idx()).is_some_and(|v| v.iter().any(|t| t.0 == f.id))).count();
    let fd = unmirror::find_loose(cx.m, cx.tags, f.id, &src, 64, true, Some(1 + n / 8))?;
    let plane = cx.frame(fd.n, fd.n * fd.c).plane;
    let id = cx.tree.ids.next();
    cx.tree.push(Obj::new().put("type", "mirror").put("id", id.as_str()).put("seeds", Json::Arr(vec![])).put("plane", plane).put("body", true).build());
    Some(Ok(format!("mirror of the body in the plane n=({:.4}, {:.4}, {:.4}) at {:.4}", fd.n.x, fd.n.y, fd.n.z, fd.c)))
}

fn sheet_mirror(cx: &mut Cx, f: &SwFeature, features: &[SwFeature]) -> Option<Result<String, String>> {
    let src: std::collections::HashSet<i64> = cx.tags.iter().flatten().map(|t| t.0).filter(|&id| id != f.id).collect();
    let fd = unmirror::find_among(cx.m, cx.tags, f.id, &src, 64, true)?;
    // (a refusal leaves the features read so far as they were)
    let (saved, ids) = (cx.tree.feats.clone(), cx.tree.ids.0);
    let r = sheet_mirror_in(cx, f, features, &fd);
    if r.is_err() {
        cx.tree.feats = saved;
        cx.tree.ids.0 = ids;
    }
    Some(r)
}

fn sheet_mirror_in(cx: &mut Cx, f: &SwFeature, features: &[SwFeature], fd: &unmirror::Found) -> Result<String, String> {
    let cut = sheet::clip_legs(cx, fd.n, fd.c, -fd.side)?;
    let mut note = format!("mirror of the sheet in the plane n=({:.4}, {:.4}, {:.4}) at {:.4}; {cut} flange leg(s) cut back to the plane", fd.n.x, fd.n.y, fd.n.z, fd.c);
    // a hole or cut listed after the mirror whose walls the mirror copied: the file cuts it before the mirror, so it is
    // read here (a sheet cut is drawn in the flat layout, where the image's plate is not under its 3D place)
    let x = ck_core::xform::Xform::mirror(&ck_core::linalg::Plane::new(fd.n * fd.c, fd.n));
    let copies: Vec<FaceId> = cx.m.faces.iter().copied().filter(|&p| cx.tags.get(p.idx()).is_some_and(|v| v.iter().any(|t| t.0 == f.id)) && matches!(cx.m.kind(p), Kind::Cyl { .. })).collect();
    for g in features.iter().skip_while(|g| g.id != f.id).skip(1).filter(|g| g.kind.contains("Hole") || g.kind.starts_with("Cut")) {
        let own: Vec<FaceId> = cx.m.faces.iter().copied().filter(|&s| cx.tags.get(s.idx()).is_some_and(|v| v.iter().any(|t| t.0 == g.id))).collect();
        let seeds: Vec<FaceId> = own.iter().copied().filter(|&s| copies.iter().any(|&p| cx.m.kind(s).name() == cx.m.kind(p).name() && pattern::face_img(cx.m, s, &x, p))).collect();
        if seeds.is_empty() {
            continue;
        }
        if seeds.len() != own.len() {
            return Err(format!("{note}; {} of the {} faces of {} the mirror copies (the rest not)", seeds.len(), own.len(), g.name));
        }
        match sheet::cut(cx, g, &own) {
            Some(Ok(h)) => {
                sheet::read_early(g.id);
                note = format!("{note}; {} cut before the mirror (the file rebuilds it there, the mirror copies it): {h}", g.kind);
            }
            Some(Err(e)) => return Err(format!("{note}; {} before the mirror: {e}", g.kind)),
            None => return Err(format!("{note}; {} before the mirror: no cut through the sheet", g.kind)),
        }
    }
    let plane = cx.frame(fd.n, fd.n * fd.c).plane;
    let id = cx.tree.ids.next();
    cx.tree.push(Obj::new().put("type", "mirror").put("id", id.as_str()).put("seeds", Json::Arr(vec![])).put("plane", plane).put("body", true).build());
    Ok(note)
}

/// [`full_regen_in`] for a candidate order of the steps: the features are run a step at a time and the run stops at
/// the first step that errors (the candidate cannot verify then, and the steps after it only cascade the failure).
pub(crate) fn full_regen_early(t: &Tagged, out: &mut Outcome, sess: &std::cell::RefCell<session::Session>) {
    let mut ends: Vec<usize> = out.ranges.iter().map(|r| r.1).filter(|&e| e > 0 && e < out.features.len()).collect();
    ends.dedup();
    for e in ends {
        if let Ok((_, errs)) = sess.borrow_mut().rebuild(&out.features[..e]) {
            if !errs.is_empty() {
                out.errors = errs;
                out.fallback = Some(format!("regen: {}", out.errors.join(", ")));
                return;
            }
        }
    }
    full_regen_in(t, out, sess)
}

/// Regenerate the whole history and verify it against the imported body.
fn full_regen(t: &Tagged, out: &mut Outcome) {
    full_regen_in(t, out, &Default::default())
}

/// [`full_regen`] continuing the regeneration `sess` already ran (the features so far).
pub(crate) fn full_regen_in(t: &Tagged, out: &mut Outcome, sess: &std::cell::RefCell<session::Session>) {
    match sess.borrow_mut().rebuild(&out.features) {
        Ok((body, errs)) => {
            out.errors = errs;
            if !out.errors.is_empty() {
                out.fallback = Some(format!("regen: {}", out.errors.join(", ")));
            }
            match body {
                Some(b) => {
                    // SW_STEP_DIFF=1: the whole rebuild against the file's body, surface by surface
                    if std::env::var("SW_STEP_DIFF").is_ok() {
                        let (mo, mn) = (ck_topo::mass::mass_props(t.body), ck_topo::mass::mass_props(&b));
                        eprintln!("SW_STEP_DIFF whole: volume {:.6} / {:.6}, area {:.6} / {:.6}", mo.volume, mn.volume, mo.area, mn.area);
                        for l in fastverify::surface_diff(t.body, &b) {
                            eprintln!("SW_STEP_DIFF   {l}");
                        }
                    }
                    let mut v = fastverify::verify_split(t.body, &b, undo::merges(t, &b).unwrap_or_else(|| split_merges(t)));
                    if !v.close && out.features.iter().any(|f| f.get_str("type") == Some("baseFlange")) {
                        // (a sheet metal rebuild merges the coplanar faces SolidWorks keeps apart per feature)
                        if let Some(c) = fastverify::close_by_shell(t.body, &b, &v) {
                            v = c;
                        }
                    }
                    if out.fallback.is_none() && !v.close {
                        out.fallback = Some(format!("rebuilt body differs: relative error {:.2e}, area {:.2e}", v.rel, v.area_rel));
                    }
                    // (the same solid with its faces cut otherwise: say so, with the measured gap)
                    if v.close && !v.exact && t.body.num_faces() != b.num_faces() {
                        if let Some(gap) = v.sym_diff {
                            out.notes.push(format!(
                                "close, not exact: volume and area agree to {:.1e}, but the rebuild has {} faces where the file has {} (faces cut otherwise, such as fitted blend patches where the file has one torus per round); volume between the two boundaries {:.4} ({:.1e} of the volume)",
                                v.rel,
                                b.num_faces(),
                                t.body.num_faces(),
                                gap,
                                gap / v.vol_orig.abs().max(1e-12)
                            ));
                        }
                    }
                    out.verify = Some(v);
                    out.body = Some(b);
                }
                None => {
                    if out.fallback.is_none() {
                        out.fallback = Some("regen produced no body".into());
                    }
                }
            }
        }
        Err(e) => out.fallback = Some(format!("part: {e}")),
    }
}

/// How many faces fewer than the import the rebuild has for the split lines it does not rebuild: per group of
/// neighbouring faces on one surface joined through pieces a split line cut out (faces tagged by the split line only),
/// the group's size less one.
fn split_merges(t: &Tagged) -> usize {
    let m = Model::new(t.body);
    let split_only = |g: FaceId| t.tags.get(g.idx()).is_some_and(|v| !v.is_empty() && v.iter().all(|x| x.1 == KIND_SPLIT));
    let mut seen: std::collections::HashSet<FaceId> = Default::default();
    let mut merges = 0;
    for &f in m.faces.iter().filter(|&&f| split_only(f)) {
        if !seen.insert(f) {
            continue;
        }
        let (mut todo, mut size) = (vec![f], 1usize);
        while let Some(g) = todo.pop() {
            for e in m.edges(g) {
                let Some(h) = m.across(e, g) else { continue };
                if !seen.contains(&h) && (split_only(g) || split_only(h)) && same_surface_kind(m.kind(g), m.kind(h)) {
                    seen.insert(h);
                    size += 1;
                    todo.push(h);
                }
            }
        }
        merges += size - 1;
    }
    merges
}

/// The history does not rebuild to the end (`out.fallback`): keep the leading steps that pass their checks and end
/// with the imported remainder (`prefix.rs`). With no such step the outcome stays the plain-solid fallback.
pub(crate) fn keep_prefix(t: &Tagged, out: &mut Outcome, sess: &std::cell::RefCell<session::Session>) {
    keep_prefix_by(t, out, sess, None)
}

/// [`keep_prefix`]; with `state_backs` (per step: how many changes back the file's solid after the step's feature lies) a
/// step passes when the body rebuilt up to it has the volume of that solid, instead of the local checks on the final body.
pub(crate) fn keep_prefix_by(t: &Tagged, out: &mut Outcome, sess: &std::cell::RefCell<session::Session>, state_backs: Option<&[Option<usize>]>) {
    let ranges = out.ranges.clone();
    let n = out.steps.iter().position(|s| s.status == Status::Unsupported).unwrap_or(out.steps.len());
    if n == 0 || ranges.len() < n {
        return;
    }
    let (snaps, errs) = match sess.borrow_mut().snapshots(&out.features[..ranges[n - 1].1], &ranges[..n]) {
        Ok(x) => x,
        Err(e) => {
            out.notes.push(format!("prefix: {e}"));
            return;
        }
    };
    let checks = match state_backs {
        // each step against the file's own solid after its feature (a step the file keeps no state for passes)
        Some(backs) => (0..n)
            .map(|i| {
                let body = snaps.get(i).and_then(|b| b.as_ref());
                let vol = body.map(|b| ck_topo::mass::mass_props(b).volume);
                let regen = errs.get(i).filter(|e| !e.is_empty()).map(|e| e.join(", "));
                let file = backs.get(i).copied().flatten().and_then(|back| oracle::state(t.body, back)).filter(|s| s.sound());
                // SW_STEP_DIFF=1: where a step's body misses the file's solid after it, surface by surface
                if let (Some(b), Some(s), true) = (body, file.as_ref(), std::env::var("SW_STEP_DIFF").is_ok()) {
                    if !oracle::same_mass(b, s) {
                        let mp = ck_topo::mass::mass_props(b);
                        eprintln!("SW_STEP_DIFF step {i} {}: volume {:.6} / {:.6}, centre {:?} / {:?}", out.steps[i].kind, s.volume(), mp.volume, s.com(), mp.com);
                        for l in fastverify::surface_diff(&s.body, b) {
                            eprintln!("SW_STEP_DIFF   {l}");
                        }
                    }
                }
                let verdict = match (body, file.as_ref()) {
                    (Some(b), Some(s)) => Some(oracle::mass_match(b, s)),
                    _ => None,
                };
                let volume = match (body, file) {
                    (Some(_), Some(s)) if verdict == Some(oracle::MassMatch::Differs) => Some(format!("volume {:.3}, the file's solid after the feature has {:.3} (or the centre of mass differs)", vol.unwrap_or(0.0), s.volume())),
                    (None, Some(s)) if out.ranges[i].1 > out.ranges[i].0 => Some(format!("no body, the file's solid after the feature has {:.3}", s.volume())),
                    _ => None,
                };
                // (close: the volume agrees only within the file's fit of the state's free-form faces)
                prefix::Check { regen, settled: None, volume, faces: (0, 0), vol, close: verdict == Some(oracle::MassMatch::Close) }
            })
            .collect(),
        None => prefix::check_steps(&prefix::Input { body: t.body, tags: &t.tags, features: t.features, steps: &out.steps, snaps: &snaps, errs: &errs }),
    };
    let mut k = checks.iter().take_while(|c| c.ok()).count();
    let mut area_why: Option<String> = None;
    // every step passes its volume checks against the file's states, yet the whole does not verify: the first step whose
    // body misses the area of the file's solid after it (a round whose corners differ) ends the prefix
    if k >= out.steps.len() {
        if let Some(backs) = state_backs {
            let area_miss = (0..k.min(snaps.len())).find_map(|i| {
                let (Some(b), Some(s)) = (snaps.get(i).and_then(|b| b.as_ref()), backs.get(i).copied().flatten().and_then(|back| oracle::state(t.body, back)).filter(|s| s.sound())) else { return None };
                let (a0, a1) = (ck_topo::mass::mass_props(&s.body).area, ck_topo::mass::mass_props(b).area);
                ((a0 - a1).abs() > 1e-6 * a0.abs().max(1e-9)).then(|| (i, format!("area {a1:.3}, the file's solid after the feature has {a0:.3}")))
            });
            match area_miss {
                Some((i, why)) => {
                    k = i;
                    area_why = Some(why);
                }
                // (no step misses the file's state by volume, centre of mass or area: the last step, the one the whole
                // is not checked beyond, goes to the remainder)
                None if (1..k).rev().any(|i| out.steps[i].status == Status::Rebuilt) => {
                    k = (1..k).rev().find(|&i| out.steps[i].status == Status::Rebuilt).unwrap_or(k);
                    area_why = Some(format!("every step gives the file's solid after it, but the whole does not verify ({}): the last step is left to the remainder", out.fallback.clone().unwrap_or_default()));
                }
                None => {}
            }
        }
    }
    // the step that ends the prefix: the first to fail its checks, else the first not read back
    let fail = k;
    let reason = match checks.get(k) {
        Some(_) if area_why.is_some() => area_why.clone().unwrap_or_default(),
        Some(c) => c.failure().unwrap_or_default(),
        None => out.fallback.clone().unwrap_or_default(),
    };
    if k >= out.steps.len() {
        // every step passes its checks, yet the whole does not verify: the wrong step is not localised, keep none
        out.notes.push(format!("prefix: every step passes its checks but the history does not verify ({reason}); not kept"));
        k = 0;
    }
    out.checks = checks;
    // the prefix ends with its last rebuilt step: steps with no features of their own (skipped, cosmetic) after it
    // belong to the remainder, and a prefix of such steps only is no prefix
    while k > 0 && out.steps[k - 1].status != Status::Rebuilt {
        k -= 1;
    }
    if k == 0 {
        return;
    }
    // (the reason is the failed check, else why the history stops: the unsupported step, the regen or the verify)
    let s = &out.steps[fail.min(out.steps.len() - 1)];
    let at = t.features.iter().position(|f| f.id == out.steps[k].sw_id).unwrap_or(t.features.len());
    let rest = t.features[at..].iter().filter(|f| classify(f) != Class::Skip).map(|f| (f.id, f.name.clone(), f.kind.clone())).collect();
    let rem = prefix::Remainder { from: (s.sw_id, s.name.clone(), s.kind.clone()), reason, steps: rest };
    out.features.truncate(ranges[k - 1].1);
    out.ranges.truncate(k);
    let next = out.features.iter().filter_map(|f| f.get_str("id").and_then(|i| i.strip_prefix('F')).and_then(|n| n.parse::<usize>().ok())).max().unwrap_or(0) + 1;
    out.features.push(rem.feature(&format!("F{next}")));
    out.prefix = k;
    let close: Vec<&str> = out.prefix_close().into_iter().map(|i| out.steps[i].name.as_str()).collect();
    if !close.is_empty() {
        out.notes.push(format!("prefix close, not exact: {} give(s) the file's solid after the feature only within the file's fit of its free-form faces", close.join(", ")));
    }
    out.remainder = Some(rem);
    out.body = None;
}

/// A cosmetic feature (thread) puts no geometry on the body: its faces, if any, are the ones earlier features made.
/// Skipped (nothing to rebuild) and recorded in the step's note; a feature that made faces of its own is not cosmetic.
pub fn cosmetic(cx: &Cx, f: &SwFeature, faces: &[FaceId]) -> Result<String, String> {
    let own = faces.iter().filter(|&&g| cx.tag_of(g) == Some(f.id)).count();
    if own > 0 {
        return Err(format!("{} has {own} face(s) of its own (a modelled, not cosmetic, feature)", f.kind));
    }
    Ok(format!("cosmetic {}: no geometry, skipped ({} face(s) of earlier features annotated)", f.kind, faces.len()))
}

/// The first dimension of a feature whose name starts with `prefix` (e.g. `D1`, `Hole Dia.`), in mm.
pub fn dim(cx: &Cx, f: &SwFeature, prefix: &str) -> Option<f64> {
    f.dims.iter().find(|d| d.name.starts_with(prefix)).and_then(|d| d.value).map(|v| v * cx.unit_mm)
}

/// A note comparing a measured value (mm) with the dimension the file lists.
pub fn dim_note(cx: &Cx, f: &SwFeature, prefix: &str, what: &str, measured: f64) -> String {
    match dim(cx, f, prefix) {
        Some(v) if (v - measured).abs() <= 1e-3 * (1.0 + measured.abs()) => format!("{what} {measured:.4} = {}", f.dims.iter().find(|d| d.name.starts_with(prefix)).map(|d| d.text.as_str()).unwrap_or("")),
        Some(v) => format!("{what} {measured:.4} (file lists {prefix} = {v})"),
        None => format!("{what} {measured:.4} (no dimension listed)"),
    }
}

pub fn jn(v: f64) -> Json {
    n(v)
}
