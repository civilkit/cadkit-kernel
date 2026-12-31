//! A part whose geometry is one or more imported bodies (`Imported`, `Multi_CAD_Imported`: a foreign solid brought
//! into the part as its first feature) and nothing else: every face of the file's final body belongs to such a
//! feature. The file's solid IS the body of the history then, so the history is one `importBody` step holding it
//! (the same reader and sorting as the plain import) and the file reads as an exact, editable part with that start
//! body, instead of an anonymous plain solid.
//!
//! Where later features add or remove material (cuts and bosses on the imported body), the body at the imported
//! step is not in the file (only the final body is), so those files are left to the remainder logic.

use crate::{Outcome, Status, Step, Tagged};
use ck_json::{Json, Obj};
use ck_recog::rebuild::Verify;
use std::collections::HashSet;

/// The feature kinds that bring a foreign body in: an imported solid, or the base part of a derived part (`Stock`,
/// `Stock-<base part>-`: the body of another part file, inserted or mirrored; its history is in that file, not here).
pub fn is_imported(kind: &str) -> bool {
    matches!(kind, "Imported" | "Multi_CAD_Imported" | "Stock") || kind.starts_with("Stock-")
}

/// The `importBody` feature that starts a history (`blob` left empty: [`Outcome::part_json`] fills it).
pub fn start_feature(id: &str, name: &str) -> Json {
    Obj::new().put("type", "importBody").put("id", id).put("name", name).put("format", "sldprt").put("blob", "").put("replace", true).build()
}

/// The ids of the imported features, when every face of the body is theirs (no other listed feature made a face).
fn only_imported(features: &[crate::SwFeature], tags: &[Vec<(i64, i64)>], body: &ck_topo::body::Body) -> Option<HashSet<i64>> {
    let ids: HashSet<i64> = features.iter().filter(|f| is_imported(&f.kind)).map(|f| f.id).collect();
    if ids.is_empty() || body.num_faces() == 0 {
        return None;
    }
    // (a face may also carry the id of a feature the file's tree does not list, such as a copy of an imported body:
    // nothing reads it back, so it stays part of the imported body; at least one face must be an imported one's)
    let listed: HashSet<i64> = features.iter().map(|f| f.id).collect();
    let all = (0..body.faces.len()).all(|i| tags.get(i).is_some_and(|tg| !tg.is_empty() && tg.iter().all(|x| ids.contains(&x.0) || !listed.contains(&x.0))))
        && tags.iter().flatten().any(|x| ids.contains(&x.0));
    all.then_some(ids)
}

/// For a part of nothing but imported bodies whose body, as read, does not pass the validator at its strict tolerance:
/// the file's solid as the `importBody` step puts it in the document (the plain import's sorting: an edge that follows
/// its faces only to the file's accuracy gets a tolerance, as in a STEP import), when every face is then part of one
/// valid solid body. `None` when the body is valid as read (nothing to do), is no such part, or stays a surface body.
pub fn start_body(imp: &ck_sldprt::SldprtImport, tags: &[Vec<(i64, i64)>]) -> Option<std::rc::Rc<ck_topo::body::Body>> {
    only_imported(&imp.meta.features, tags, &imp.body)?;
    if imp.sheets > 0 || ck_check::validate(&imp.body, 1e-6).is_empty() {
        return None;
    }
    let s = ck_model::features::import_body::sort_sldprt_named(imp.body.clone(), &imp.parts, &imp.part_names, "F1", Some("F1"));
    (s.surfaces.is_empty() && s.solid.num_faces() == imp.body.num_faces()).then(|| std::rc::Rc::new(s.solid))
}

/// The history of a file whose whole body is the imported one: `None` when other features made faces. Where the bodies
/// as read are no valid solid, the answer is a history with no feature and the reason said in full ([`not_solid`]): the
/// import then comes in as solid and surface bodies and the plain import stays as it is.
pub fn rebuild(t: &Tagged) -> Option<Outcome> {
    let ids = only_imported(t.features, &t.tags, t.body)?;
    // (bodies whose edges follow their faces only to the file's accuracy are valid as the `importBody` step takes them,
    // with tolerant edges: `start_body`)
    let issues = if t.start.is_some() { vec![] } else { ck_check::validate(t.body, 1e-6) };
    if !issues.is_empty() {
        return Some(not_solid(t, &ids, issues.len()));
    }
    let first = t.features.iter().find(|f| ids.contains(&f.id))?;
    if let Some(o) = recognised(t, &ids, first.id) {
        return Some(o);
    }
    let mut steps = vec![];
    for f in t.features.iter().filter(|f| ids.contains(&f.id)) {
        let faces = t.tags.iter().filter(|v| v.iter().any(|x| x.0 == f.id)).count();
        let (status, note) = if f.id == first.id {
            (Status::Rebuilt, "the file's solid as the starting body (importBody)".to_string())
        } else {
            (Status::Skipped, "another imported body: already part of the file's solid".to_string())
        };
        steps.push(Step { sw_id: f.id, name: f.name.clone(), kind: f.kind.clone(), faces, status, note });
    }
    let v = ck_topo::mass::mass_props(t.body).volume;
    let verify = Verify { vol_orig: v, vol_new: v, sym_diff: Some(0.0), rel: 0.0, bbox_dev: 0.0, area_rel: 0.0, exact: true, close: true };
    let ranges = steps.iter().map(|s| if s.status == Status::Rebuilt { (0, 1) } else { (1, 1) }).collect();
    Some(Outcome {
        features: vec![start_feature("F1", &first.name)],
        steps,
        body: None,
        verify: Some(verify),
        errors: vec![],
        fallback: None,
        notes: if t.start.is_some() {
            vec!["the history is the imported body: the file's solid is the part's starting body (a valid solid with the tolerances the import gives edges that follow their faces only to the file's accuracy)".into()]
        } else {
            vec!["the history is the imported body: the file's solid is the part's starting body".into()]
        },
        prefix: 0,
        remainder: None,
        checks: vec![],
        ranges,
    })
}

/// The most faces a body is looked at for features of its own: beyond it a body is seldom a stack of plain features, and
/// the reading, its rebuild and the comparison would hold up the opening of the file.
const FACES: usize = 400;

/// [`crate::fastverify::verify`] without its rule that bodies of another face count are close at most: a file keeps one
/// cylinder in two halves, a rebuild in one face. The volume between the two boundaries, the volume and the area, each
/// within 1e-6, are what `exact` means for the plain comparison too; that one decides where the first was not measured.
pub fn same_solid(orig: &ck_topo::body::Body, new: &ck_topo::body::Body) -> Verify {
    let v = crate::fastverify::verify(orig, new);
    if v.exact || !v.close || v.rel >= 1e-6 || v.area_rel >= 1e-6 {
        return v;
    }
    match v.sym_diff {
        Some(d) => Verify { exact: d.abs() < 1e-6 * v.vol_orig.abs(), ..v },
        None => ck_recog::rebuild::verify(orig, new),
    }
}

/// The features of a solid read from its shape, when they rebuild it exactly, and what they are ("2 extrude, 1 hole").
fn by_shape(body: &ck_topo::body::Body) -> Option<(ck_recog::request::Found, String)> {
    if !RECOGNISE.with(|x| x.get()) || body.num_faces() > FACES {
        return None;
    }
    let f = ck_recog::request::search_with(body, &same_solid);
    if !f.exact() {
        return None;
    }
    let count = |ty: &str| f.rec.features.iter().filter(|x| x.get_str("type") == Some(ty)).count();
    let made: Vec<String> = ["extrude", "revolve", "hole", "fillet", "chamfer"].iter().filter_map(|&ty| Some(count(ty)).filter(|&k| k > 0).map(|k| format!("{k} {ty}"))).collect();
    Some((f, made.join(", ")))
}

/// A file whose own history gives nothing editable (`o`; the body of another configuration, a first feature that cannot be
/// read): its valid solid read from its shape, as an imported solid is, or `o` as it was.
pub(crate) fn or_by_shape(t: &Tagged, o: Outcome) -> Outcome {
    let Some(why) = o.fallback.clone().filter(|_| !o.editable()) else { return o };
    if t.body.num_faces() == 0 || t.body.num_faces() > FACES || !ck_check::validate(t.body, 1e-6).is_empty() {
        return o;
    }
    let Some((f, made)) = by_shape(t.body) else { return o };
    let n = f.rec.features.len();
    let mut steps = o.steps;
    for s in steps.iter_mut() {
        s.status = Status::Skipped;
        s.note = "not read: the features are recognised from the solid's shape".into();
    }
    Outcome {
        ranges: vec![(n, n); steps.len()],
        features: f.rec.features,
        steps,
        body: f.body,
        verify: f.verify,
        errors: vec![],
        fallback: None,
        notes: vec![format!("the file's own history cannot be used ({why}): the features are recognised from the solid's shape ({made}) and rebuild it exactly; they are not the steps it was designed with")],
        prefix: 0,
        remainder: None,
        checks: vec![],
    }
}

/// The imported solid as sketches, extrusions, holes and blends of our own (`ck_recog`), when they rebuild it exactly:
/// the file has no history of it, so what it is made of is read from its shape. Anything short of exact is not used.
fn recognised(t: &Tagged, ids: &HashSet<i64>, first: i64) -> Option<Outcome> {
    let (f, made) = by_shape(t.start.as_deref().unwrap_or(t.body))?;
    let n = f.rec.features.len();
    let steps: Vec<Step> = t
        .features
        .iter()
        .filter(|x| ids.contains(&x.id))
        .map(|x| Step {
            sw_id: x.id,
            name: x.name.clone(),
            kind: x.kind.clone(),
            faces: t.tags.iter().filter(|v| v.iter().any(|y| y.0 == x.id)).count(),
            status: if x.id == first { Status::Rebuilt } else { Status::Skipped },
            note: if x.id == first { format!("an imported solid without a history: features recognised from its shape ({made})") } else { "another imported body: part of the recognised features".into() },
        })
        .collect();
    let ranges = steps.iter().map(|s| if s.status == Status::Rebuilt { (0, n) } else { (n, n) }).collect();
    Some(Outcome {
        features: f.rec.features,
        steps,
        body: f.body,
        verify: f.verify,
        errors: vec![],
        fallback: None,
        notes: vec!["the file holds an imported solid and no history of it: the features are recognised from the solid's shape and rebuild it exactly; they are not the steps it was designed with".into()],
        prefix: 0,
        remainder: None,
        checks: vec![],
        ranges,
    })
}

thread_local! {
    static RECOGNISE: std::cell::Cell<bool> = const { std::cell::Cell::new(true) };
}

/// Switch the recognition of imported solids (returns the previous setting): with it off such a solid is one `importBody`.
pub fn recognise(on: bool) -> bool {
    RECOGNISE.with(|x| x.replace(on))
}

/// A file of nothing but imported bodies whose bodies, as read, are not all valid solids: there is no feature to rebuild
/// and the file's solid cannot be taken as the start body, so nothing is editable. The reason names what the file holds
/// (how many imported bodies, the first names), instead of the bare type of its first feature.
fn not_solid(t: &Tagged, ids: &HashSet<i64>, issues: usize) -> Outcome {
    let sources: Vec<&crate::SwFeature> = t.features.iter().filter(|f| ids.contains(&f.id)).collect();
    let with_faces = sources.iter().filter(|f| t.tags.iter().any(|v| v.iter().any(|x| x.0 == f.id))).count();
    let mut names: Vec<String> = sources.iter().take(3).map(|f| format!("`{}`", f.name)).collect();
    if sources.len() > 3 {
        names.push(format!("and {} more", sources.len() - 3));
    }
    let why = format!(
        "the part is {} imported bod{} ({}) and no other feature, so there is no feature history to rebuild; {} of them have faces on the part as read ({} faces), and these do not all make valid solids ({} problem(s) found), so the file is kept as its plain import: each body a solid or a surface body",
        sources.len(),
        if sources.len() == 1 { "y" } else { "ies" },
        names.join(", "),
        with_faces,
        t.body.num_faces(),
        issues
    );
    let steps: Vec<Step> = sources
        .iter()
        .map(|f| Step {
            sw_id: f.id,
            name: f.name.clone(),
            kind: f.kind.clone(),
            faces: t.tags.iter().filter(|v| v.iter().any(|x| x.0 == f.id)).count(),
            status: Status::Unsupported,
            note: "an imported body: it has no history in this file".into(),
        })
        .collect();
    let ranges = steps.iter().map(|_| (0, 0)).collect();
    Outcome { features: vec![], steps, body: None, verify: None, errors: vec![], fallback: Some(why), notes: vec![], prefix: 0, remainder: None, checks: vec![], ranges }
}
