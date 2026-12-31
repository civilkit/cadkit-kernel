//! A step of a part file's history that is kept as the file's own solids (`importBody` with `state` and `base`): the file
//! holds its solid after every feature of the last rebuild, so a feature that cannot be read back is still known by what
//! it changed.
//!
//! ```text
//! {"type":"importBody","id":"F9","format":"sldprt","blob":"<key>","state":3,"base":4,"basis":[...],
//!  "names":{"I1F2":"F3.S.e1"},"from":{...},"reason":"...","steps":[...]}
//! ```
//!
//! * `state` / `base`: the file's solid after and before the step, each as the number of changes back from the file's
//!   final solid (0 = that solid; `base` is the larger one).
//! * `basis`: [`digest`] of the body the step was read on. While the features before the step make that very body, the
//!   step gives the file's solid after it, exactly, with no boolean run.
//! * An edit before the step makes another body: then what the step changed (the file's solid before it less the one after
//!   it, and the other way round) is cut from and added to that body, with the warning [`FOLLOWED`]: what the step was
//!   meant to do is not known, only what it did. When it cannot be done, or comes out with other bodies or cavities than
//!   the step made in the file, the step fails with [`NOT_FOLLOWED`]; it never puts the file's solid over the edit.
//! * No `base` (the file has no whole solid before the step): the step stands only on the body of its `basis`.
//! * `names`: the faces of the solid after the step that were there before it, by the names they have in the document
//!   (`I<k>F<n>` as `importBody` names the faces of a file), so that features after the step find them; the step's own
//!   faces are `<id>.I<k>F<n>`.

use super::{extrude::Combine, Brep};
use crate::regen::FeatureError;
use crate::Feature;
use ck_core::budget::{Scope, Which};
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_json::Json;
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::{Body, FaceName};
use std::collections::HashMap;

/// The step cannot be applied to the edited body.
pub const NOT_FOLLOWED: &str = "keptStepNotFollowed";
/// Warning: the step was applied to an edited body.
pub const FOLLOWED: &str = "keptStepFollowed";

/// How far two digests of one body may lie apart: far above the rounding of a rebuild, far below what an edit of a
/// hundredth of a millimetre does to them.
const SAME: f64 = 1e-4;

/// The time a step may take to follow an edit (ms), where the limit around it leaves more: solids that share nearly all
/// their faces are the slow case of the booleans, and the answer has to come while the user waits for the edit.
const FOLLOW_MS: f64 = 15_000.0;

/// Three sums of waves over points: any point that moves shows in them.
#[derive(Default)]
struct Waves([f64; 3]);

impl Waves {
    fn add(&mut self, p: Vec3) {
        const W: [[f64; 4]; 3] = [[0.731, 0.419, 0.293, 0.3], [-0.317, 0.883, 0.521, 1.1], [0.177, -0.629, 0.947, 2.3]];
        if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
            for (x, w) in self.0.iter_mut().zip(&W) {
                *x += (w[0] * p.x + w[1] * p.y + w[2] * p.z + w[3]).sin();
            }
        }
    }
}

/// The edges of a body as numbers: how many faces and edges, and waves over five points of every edge, the same
/// whichever way round it runs (the ends and the middle alone miss a change of an ellipse's second axis).
pub fn edge_digest(b: &Body) -> Vec<f64> {
    let (mut w, mut edges) = (Waves::default(), 0.0);
    for e in b.edge_ids() {
        edges += 1.0;
        let ed = b.edge(e);
        for t in [0.0, 0.137, 0.5, 0.863, 1.0] {
            w.add(ed.curve.eval(ed.t0 + t * (ed.t1 - ed.t0)));
        }
    }
    vec![b.num_faces() as f64, edges, w.0[0], w.0[1], w.0[2]]
}

/// Numbers that tell a body from an edited one: its edges ([`edge_digest`]) and the shape of its faces between them (every
/// control point of a spline surface, two points of any other that its edges do not fix). Volume, area and moments would
/// not do: holes turned about the axis of a disc, or moved apart by the same amount, leave them as they were.
pub fn digest(b: &Body) -> Vec<f64> {
    let mut w = Waves::default();
    for g in b.face_ids() {
        match &b.face(g).surface {
            Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } => {}
            Surface::BSpline(s) => s.ctrl.iter().for_each(|&p| w.add(p)),
            s => {
                let at = |(a, b): (f64, f64), t: f64| if a.is_finite() && b.is_finite() { a + t * (b - a) } else { t };
                let (u, v) = s.domain();
                w.add(s.eval(at(u, 0.31), at(v, 0.62)));
                w.add(s.eval(at(u, 0.71), at(v, 0.23)));
            }
        }
    }
    let mut d = edge_digest(b);
    d.extend(w.0);
    d
}

fn same(a: &[f64], b: &[f64]) -> bool {
    !a.is_empty() && a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < SAME)
}

fn numbers(j: Option<&Json>) -> Vec<f64> {
    j.and_then(|j| j.as_arr()).map(|a| a.iter().filter_map(|x| x.as_f64()).collect()).unwrap_or_default()
}

/// `b` with the names `names` gives its faces (`<id>.<place>` becomes `names[place]`).
fn renamed(mut b: Body, id: &str, names: Option<&Json>) -> Body {
    let Some(Json::Obj(kv)) = names else { return b };
    let map: HashMap<&str, FaceName> = kv.iter().filter_map(|(k, v)| Some((k.as_str(), FaceName::parse(v.as_str()?)?))).collect();
    for f in b.faces.iter_mut() {
        let own = f.name.id();
        if let Some(n) = own.strip_prefix(id).and_then(|r| r.strip_prefix('.')).and_then(|r| map.get(r)) {
            f.name = n.clone();
        }
    }
    b
}

/// The bodies of `new` take the names the bodies of `old` had, by a face both have.
fn keep_body_names(new: &mut Body, old: &Body) {
    let mut of: HashMap<String, String> = HashMap::new();
    for g in old.face_ids() {
        if let Some(n) = &old.lump(old.face_lump(g)).name {
            of.insert(old.face_id_str(g), n.clone());
        }
    }
    let mut used: Vec<String> = vec![];
    for l in new.lump_ids().collect::<Vec<_>>() {
        let name = ck_topo::mass::lump_faces(new, l).into_iter().find_map(|g| of.get(&new.face_id_str(g)).cloned());
        if let Some(n) = name.filter(|n| !used.contains(n)) {
            used.push(n.clone());
            new.lumps[l.idx()].name = Some(n);
        }
    }
}

/// The numbers of bodies and of shells (a body with a cavity has two).
fn makeup(b: &Body) -> [i64; 2] {
    let shells: usize = b.lump_ids().map(|l| b.lump(l).shells.len()).sum();
    [b.lump_ids().count() as i64, shells as i64]
}

/// Apply what the step did to the file's solid (`before` to `after`) to the edited body of `br`.
fn follow(br: &mut Brep, id: &str, before: &Body, after: &Body) -> Result<(), FeatureError> {
    let no = |why: &str| Err(FeatureError::new(why));
    let less = |a: &Body, b: &Body| match boolean(a, b, Op::Cut, super::TOL) {
        Ok(o) if o.mismatch.is_some() => Err(FeatureError::new("booleanVolumeMismatch")),
        Ok(o) => Ok(o.body),
        Err(e) => Err(FeatureError::new(e.split(';').next().unwrap_or("booleanFailed"))),
    };
    let (gone, mut new) = (less(before, after)?, less(after, before)?);
    if gone.num_faces() == 0 && new.num_faces() == 0 {
        return no("noDifference");
    }
    // the two differences must make the one solid of the other
    let v = |b: &Body| if b.num_faces() == 0 { 0.0 } else { ck_topo::mass::mass_props(b).volume };
    let whole = v(after);
    if (v(before) - v(&gone) + v(&new) - whole).abs() > 1e-6 * whole.abs() {
        return no("differenceUnsound");
    }
    let was = br.body.as_ref().map(makeup).unwrap_or_default();
    // (piece by piece: one that meets nothing, a cut the edit moved the material away from, leaves the body as it was
    // without a word)
    for l in gone.lump_ids().collect::<Vec<_>>() {
        let d = br.body.as_ref().map(digest).unwrap_or_default();
        br.combine(&ck_heal::honest::extract_lump(&gone, l), Combine::Cut, false)?;
        if br.body.as_ref().is_none_or(|b| same(&digest(b), &d)) {
            return no("cutNoEffect");
        }
    }
    if new.num_faces() > 0 {
        // (a piece of a face that was there before the step: the edited body has a face of that name, which keeps it)
        for x in new.faces.iter_mut().filter(|x| x.name.feature != id) {
            x.name = FaceName::other(id, &format!("new.{}", x.name.id()));
        }
        br.combine(&new, Combine::Add, false)?;
    }
    // a boss whose wall moved away is left floating, a hole that no longer comes out is a cavity: other bodies or shells
    // than the step made in the file
    let (now, a, b) = (br.body.as_ref().map(makeup).unwrap_or_default(), makeup(before), makeup(after));
    if (0..2).any(|k| now[k] - was[k] != b[k] - a[k]) {
        return no("otherBodies");
    }
    Ok(())
}

/// Run the step on the body so far. `after` is the file's solid after the step (faces `<id>.I<k>F<n>`), `before` gives the
/// one before it (read only when the body was edited). True when it had to follow an edit.
pub fn step(br: &mut Brep, f: &Feature, after: &Body, before: impl FnOnce() -> Result<Body, FeatureError>) -> Result<bool, FeatureError> {
    let cur = br.body.clone().ok_or_else(crate::messages::no_body)?;
    let mut after = renamed(after.clone(), &f.id, f.raw.get("names"));
    if same(&digest(&cur), &numbers(f.raw.get("basis"))) {
        keep_body_names(&mut after, &cur);
        br.body = None;
        br.combine(&after, Combine::Separate, false)?;
        return Ok(false);
    }
    let mut before = before()?;
    // (told apart from the faces of the solid after the step: a wall of what was cut that ends inside the edited body)
    for x in before.faces.iter_mut() {
        x.name = FaceName::other(&f.id, &format!("before.{}", x.name.id()));
    }
    let limit = ck_core::budget::remaining_ms().is_none_or(|l| l > FOLLOW_MS).then(|| Scope::start(Which::Feature, Some(FOLLOW_MS)));
    let r = follow(br, &f.id, &before, &after);
    let late = limit.is_some() && ck_core::budget::ran_out();
    drop(limit);
    let Err(e) = r else { return Ok(true) };
    br.body = Some(cur);
    // (a refusal for want of time is not one of the geometry: the regen cache keeps none whose code says so)
    Err(if late { FeatureError::new("featureBudgetExceeded").with("stoppedIn", Json::Str(NOT_FOLLOWED.into())).with("budgetMs", Json::Num(FOLLOW_MS)) } else { FeatureError::new(NOT_FOLLOWED) }
        .with("detail", Json::Str(format!("this step is kept from the imported file, and what it changed could not be applied to the edited body ({})", e.code)))
        .with("reason", Json::Str(e.code.clone()))
        .with("hint", Json::Str("undo the edit before this step, or suppress this step and model what it did".into())))
}

/// The warning of a step that followed an edit.
pub fn followed() -> FeatureError {
    FeatureError::new(FOLLOWED).with("detail", Json::Str("this step is kept from the imported file; the body before it was edited, so what it changed in the file was applied to the edited body".into()))
}

/// The refusal of a step with no solid before it to work from (`base`).
pub fn no_base() -> FeatureError {
    FeatureError::new(NOT_FOLLOWED)
        .with("detail", Json::Str("this step is kept from the imported file, which has no solid before it to tell what it changed: it stands only on the body it was read on".into()))
        .with("reason", Json::Str("noBase".into()))
        .with("hint", Json::Str("undo the edit before this step, or suppress this step and model what it did".into()))
}
