//! Which round and chamfer options the builders take for a set of picked edges: the ONE table.
//!
//! The query `blendOptions` (the Fillet / Chamfer panel greys out what is refused) and the `fillet` feature itself (it refuses
//! a combination it knows it cannot build at once, instead of building for seconds and failing) both read [`unsupported`], so
//! they cannot drift. Every rule below is the guard of a builder, with the place it comes from:
//!
//! * `FilletConic` / `FilletCurvature` need edges that are not next to each other (ck-ops `rounds.rs`, "adjacent edges with a
//!   conic or curvature profile": the section splines of two neighbouring edges meet at a vertex, where the spline x spline
//!   intersection is not closed). The chordal profile has no such guard.
//! * Conic, chordal and curvature profiles are built by the analytic builder on straight and circular edges. A free-form (spline)
//!   edge goes to the free-form builder, which rounds with a circular section only: the combination was measured to run 8 to 25 s
//!   and end in "no blend face". Refused at once here.
//! * `FilletVariable` / `ChamferVariable`: `interp.rs blend_one` takes straight edges between two flat faces only.
//! * `ChamferDistances` / `ChamferAngle`: `analytic.rs` takes straight edges and circles (or a curve whose samples all lie on one
//!   circle); any other edge is refused ("only straight and circular edges are blended this way"). Only the circular round and
//!   the equal-distance chamfer have a builder for the rim of an extruded closed spline (`spline_rim.rs`); it takes the
//!   two-distance and distance-and-angle chamfers there too (when every pick is an edge of such a rim: not together with the
//!   profile's vertical edges).
//! * `cornerStyle` (not an option: a setting of the fillet, answered in the `fillet` group as `cornerStyle: {ok, reason?}`) is
//!   ok only for the rim of an extruded free-form profile with a sharp corner (`corner_style_unsupported`).
//! * `FilletFullRound` is `exec_full_round`: two straight edges that run along the two sides of one flat face, each between that
//!   face and one other flat face (the two side faces differ).
//!
//! What the table does not say is "this will build": a size that is too large, a corner the builders do not patch, a result that
//! fails the validity gate are still refused by the build itself. `ok: true` means "no known structural reason against it". The
//! reasons are one plain sentence for the user, with none of the kernel's own terms.

use crate::features::blends::select_edges_in;
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_json::{Json, Obj};
use ck_topo::body::{Body, EdgeId, FaceId};

/// The options of the Fillet and Chamfer panels.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BlendOpt {
    FilletCircular,
    FilletConic,
    FilletChordal,
    FilletCurvature,
    FilletVariable,
    FilletFullRound,
    ChamferEqual,
    ChamferDistances,
    ChamferAngle,
    ChamferVariable,
}

impl BlendOpt {
    pub const FILLET: [BlendOpt; 6] = [Self::FilletCircular, Self::FilletConic, Self::FilletChordal, Self::FilletCurvature, Self::FilletVariable, Self::FilletFullRound];
    pub const CHAMFER: [BlendOpt; 4] = [Self::ChamferEqual, Self::ChamferDistances, Self::ChamferAngle, Self::ChamferVariable];

    /// The key in the reply.
    pub fn key(self) -> &'static str {
        match self {
            Self::FilletCircular => "circular",
            Self::FilletConic => "conic",
            Self::FilletChordal => "chordal",
            Self::FilletCurvature => "curvature",
            Self::FilletVariable => "variableRadius",
            Self::FilletFullRound => "fullRound",
            Self::ChamferEqual => "equal",
            Self::ChamferDistances => "distances",
            Self::ChamferAngle => "angle",
            Self::ChamferVariable => "variable",
        }
    }
}

/// What the table needs to know of the picked edges (after the collinear run of a straight pick is added, as the features do).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Facts {
    /// straight edges
    pub straight: usize,
    /// circles, and curves that lie on one circle
    pub circle: usize,
    pub ellipse: usize,
    /// B-spline edges
    pub spline: usize,
    /// any other curve
    pub other: usize,
    /// two of the edges share a vertex
    pub adjacent: bool,
    /// a closed ring of two or more free-form links on an extruded wall with no corner (a rim of a closed spline)
    pub closed_smooth_ring: bool,
    /// every pick is an edge of the rim of an extruded free-form profile (the builder of `spline_rim.rs`)
    pub spline_rim: bool,
    /// every edge is straight and lies between two flat faces
    pub flat_straight: bool,
    /// the faces of a full round (side1, center, side2) when the picks make one
    pub full_round: Option<[String; 3]>,
}

const SPLINE: &str = "Not available on spline edges yet.";
const CURVED: &str = "Not available on elliptical or free-form edges yet.";
const CONIC_ADJACENT: &str = "Conic needs a single edge or edges that are not next to each other.";
const CURVATURE_ADJACENT: &str = "Curvature continuous needs a single edge or edges that are not next to each other.";
const FULL_ROUND: &str = "Full round needs two straight edges on opposite sides of one flat face.";

const CORNER_STYLE: &str = "Corner style applies only to the top or bottom edges of a profile with curved and straight sides; at other corners the fillets already meet in a rounded ball or a crease.";

/// `None` when the fillet's `cornerStyle` (`"smooth"`) can change the result for these picks, else the reason. The smooth corner
/// is built by the rim builder of an extruded free-form profile (`spline_rim.rs` with `corner_g1.rs`) at the sharp corners of its
/// rim: every pick an edge of such a rim, and the rim not a closed smooth ring (that has no corner). Anywhere else the rounds meet
/// in the rolling-ball corner or a mitre whatever the style, and `exec_fillet` warns `cornerStyleIgnored`.
pub fn corner_style_unsupported(f: &Facts) -> Option<&'static str> {
    (!f.spline_rim || f.closed_smooth_ring).then_some(CORNER_STYLE)
}

/// The facts of picks already resolved to `(face, face, point)` as the features resolve them.
pub fn facts(body: &Body, sel: &[(String, String, Vec3)]) -> Facts {
    let mut f = Facts::default();
    let mut eids: Vec<EdgeId> = vec![];
    for (a, b, at) in sel {
        if let Some(e) = ck_ops::blend::build::find_edge(body, a, b, *at) {
            if !eids.contains(&e) {
                eids.push(e);
            }
        }
    }
    f.flat_straight = !eids.is_empty();
    for &e in &eids {
        let ed = body.edge(e);
        match &ed.curve {
            Curve::Line { .. } => f.straight += 1,
            Curve::Ellipse { .. } => f.ellipse += 1,
            c if ck_ops::blend::build::curve_is_circle_like(c, ed.t0, ed.t1) => f.circle += 1,
            Curve::BSpline(_) => f.spline += 1,
            _ => f.other += 1,
        }
        let fs = body.edge_faces(e);
        let flat = |g: &FaceId| matches!(body.face(*g).surface, Surface::Plane { .. });
        if !matches!(ed.curve, Curve::Line { .. }) || fs.len() != 2 || !fs.iter().all(flat) {
            f.flat_straight = false;
        }
    }
    f.adjacent = eids.iter().enumerate().any(|(i, &e)| {
        let x = body.edge(e);
        eids[i + 1..].iter().any(|&g| {
            let z = body.edge(g);
            [x.v0, x.v1].iter().any(|v| *v == z.v0 || *v == z.v1)
        })
    });
    f.closed_smooth_ring = ck_ops::blend::freeform::smooth_freeform_ring(body, sel);
    f.spline_rim = ck_ops::blend::spline_rim::is_rim_selection(body, sel);
    f.full_round = full_round_faces(body, &eids);
    f
}

/// `(side1, center, side2)` when `eids` are the two edges a ball rolls over for a full round (see `exec_full_round`).
fn full_round_faces(body: &Body, eids: &[EdgeId]) -> Option<[String; 3]> {
    if eids.len() != 2 {
        return None;
    }
    let mut fs: Vec<Vec<FaceId>> = vec![];
    for &e in eids {
        if !matches!(body.edge(e).curve, Curve::Line { .. }) {
            return None;
        }
        let f = body.edge_faces(e);
        if f.len() != 2 || !f.iter().all(|g| matches!(body.face(*g).surface, Surface::Plane { .. })) {
            return None;
        }
        fs.push(f.to_vec());
    }
    let common: Vec<FaceId> = fs[0].iter().copied().filter(|g| fs[1].contains(g)).collect();
    let [c] = common[..] else { return None };
    let s1 = *fs[0].iter().find(|&&g| g != c)?;
    let s2 = *fs[1].iter().find(|&&g| g != c)?;
    (s1 != s2).then(|| [body.face_id_str(s1), body.face_id_str(c), body.face_id_str(s2)])
}

/// `None` when nothing structural is against the option for these edges, else the reason, a plain sentence.
pub fn unsupported(f: &Facts, o: BlendOpt) -> Option<&'static str> {
    let freeform = f.spline > 0;
    let spline_or_curved = if f.spline > 0 { SPLINE } else { CURVED };
    let not_analytic = f.ellipse + f.spline + f.other > 0;
    match o {
        BlendOpt::FilletCircular | BlendOpt::ChamferEqual => None,
        BlendOpt::FilletChordal if freeform => Some(SPLINE),
        BlendOpt::FilletConic | BlendOpt::FilletCurvature if freeform => Some(SPLINE),
        BlendOpt::FilletConic if f.adjacent => Some(CONIC_ADJACENT),
        BlendOpt::FilletCurvature if f.adjacent => Some(CURVATURE_ADJACENT),
        BlendOpt::FilletConic | BlendOpt::FilletChordal | BlendOpt::FilletCurvature => None,
        BlendOpt::FilletVariable | BlendOpt::ChamferVariable => {
            let fillet = o == BlendOpt::FilletVariable;
            if f.flat_straight {
                None
            } else if f.spline > 0 {
                Some(if fillet { "Variable radius is not available on spline edges yet." } else { "Variable chamfer is not available on spline edges yet." })
            } else if not_analytic {
                Some(if fillet { "Variable radius is not available on elliptical or free-form edges yet." } else { "Variable chamfer is not available on elliptical or free-form edges yet." })
            } else {
                Some(if fillet { "Variable radius needs straight edges between two flat faces." } else { "Variable chamfer needs straight edges between two flat faces." })
            }
        }
        BlendOpt::ChamferDistances | BlendOpt::ChamferAngle => (not_analytic && !(f.spline_rim && f.ellipse + f.other == 0)).then_some(spline_or_curved),
        BlendOpt::FilletFullRound => f.full_round.is_none().then_some(FULL_ROUND),
    }
}

/// The reply of the `blendOptions` query. `sel` are the resolved picks.
pub fn reply_for(body: &Body, sel: &[(String, String, Vec3)], kind: Option<&str>) -> Json {
    let f = facts(body, sel);
    let entry = |o: BlendOpt| {
        let r = unsupported(&f, o);
        let mut e = Obj::new().put("ok", r.is_none());
        if let Some(r) = r {
            e = e.put("reason", r);
        }
        if o == BlendOpt::FilletFullRound {
            if let (None, Some([a, b, c])) = (r, &f.full_round) {
                e = e.put("side1", a.as_str()).put("center", b.as_str()).put("side2", c.as_str());
            }
        }
        e.build()
    };
    let group = |opts: &[BlendOpt]| {
        let mut o = Obj::new();
        for &x in opts {
            o = o.put(x.key(), entry(x));
        }
        o.build()
    };
    let mut out = Obj::new()
        .put(
            "edgeKinds",
            Obj::new().put("straight", f.straight).put("circle", f.circle).put("ellipse", f.ellipse).put("spline", f.spline).put("other", f.other).build(),
        )
        .put("adjacent", f.adjacent)
        .put("closedSmoothRing", f.closed_smooth_ring);
    if let Some(lsr) = ck_ops::blend::cliff::largest_smooth_radius(body, sel) {
        out = out.put("largestSmoothRadius", lsr);
    }
    if kind != Some("chamfer") {
        // (not an option of the table: the corner style is a setting beside the profile, `{ok, reason?}` like the options)
        let mut g = Obj::new();
        for &x in &BlendOpt::FILLET {
            g = g.put(x.key(), entry(x));
        }
        let cs = corner_style_unsupported(&f);
        let mut e = Obj::new().put("ok", cs.is_none());
        if let Some(r) = cs {
            e = e.put("reason", r);
        }
        out = out.put("fillet", g.put("cornerStyle", e.build()).build());
    }
    if kind != Some("fillet") {
        out = out.put("chamfer", group(&BlendOpt::CHAMFER));
    }
    out.build()
}

/// The `blendOptions` query: `{tag, kind?: "fillet"|"chamfer", picks: [{faces, at}]}` against the body of the tag.
pub fn reply(body: &Body, msg: &Json) -> Result<Json, String> {
    let kind = match msg.get("kind") {
        None | Some(Json::Null) => None,
        Some(Json::Str(k)) if k == "fillet" || k == "chamfer" => Some(k.as_str()),
        Some(_) => return Err("blendOptions: kind must be \"fillet\" or \"chamfer\"".into()),
    };
    let picks = msg.get("picks").or_else(|| msg.get("edges")).and_then(|a| a.as_arr()).ok_or("blendOptions: picks must be an array of {faces, at}")?;
    let refs: Vec<crate::EdgeRef> = picks.iter().filter_map(crate::EdgeRef::from_json).collect();
    if refs.is_empty() || refs.len() != picks.len() {
        return Err("blendOptions: every pick needs faces: [a, b] (and at: [x, y, z])".into());
    }
    let sel = select_edges_in(body, &refs).map_err(|e| format!("blendOptions: {}", e.code))?;
    let sel = crate::features::blends::with_collinear_run(body, sel);
    Ok(reply_for(body, &sel, kind))
}
