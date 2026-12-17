//! Surface rebuild: refit a face's surface onto a degree × spans net,
//! keeping the edges (their pcurves stay valid — the rebuild preserves the
//! uv parameterisation over the face's uv window).
//!
//! Pinned by oracle probe rb1 (box F2, rebuild the top cap F2.C1 with
//! degreeU/V=3, spansU/V=2): the face's kind becomes `spline`, its name and
//! its 12 edges are unchanged, and massProps stays at volume 1000 / area
//! 600 (the oracle's own numbers sit ~2e-10 off the exact values — its
//! control net is a least-squares fit rather than an exact interpolation).
//!
//! Errors: `rebuildPeriodicFace` (a face on a surface that repeats: cylinder,
//! cone, sphere, torus, a closed revolution or extrusion), `rebuildTooFine`
//! (spans above the UI cap 50, GUESS; degree above 25, the work bound),
//! `rebuildFailed` ("The face cannot be rebuilt" / singular fit),
//! `rebuildDirectionEdge` (the net-direction edge is not one of the
//! face's edges — payload validation, Gate B).
//!
//! HOW TO WIRE (ck-model, Gate B): feature `freeform` with `edits: []`
//! (the rebuildFace preset: `degreeU/V, spansU/V, useTolerance, tolerance,
//! extend, shrink`) → resolve the faces, then
//! `rebuild::rebuild(&body, &faces, deg_u, deg_v, spans_u, spans_v, tol)`;
//! per-face continuity requirements (edges[]) belong to the feature layer
//! (rebuildContinuityDegree/Rows/Inner).

pub mod check;
pub mod deviation;
pub mod edits;
pub mod net;
pub mod replace;


use ck_topo::body::Body;

#[derive(Debug, Clone)]
pub struct RebuildError {
    pub code: &'static str,
    pub detail: String,
}

impl RebuildError {
    fn code(code: &'static str) -> RebuildError {
        RebuildError { code, detail: String::new() }
    }
}

impl std::fmt::Display for RebuildError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.detail.is_empty() {
            write!(f, "{}", self.code)
        } else {
            write!(f, "{}: {}", self.code, self.detail)
        }
    }
}

/// The most spans a rebuild takes in one direction (`rebuildTooFine` above it).
pub const MAX_SPANS: usize = 50;
/// The highest degree a rebuild takes in one direction (`rebuildTooFine` above it): it bounds the work of the fit (a
/// dense solve of `degree + spans` unknowns per row and column) and the size of the net before anything is allocated.
pub const MAX_DEGREE: usize = 25;

/// The refit of one face: its net (in the net's own parameters, `0..spans` each way), the face's uv window that the net
/// covers (the net's parameter `t` maps to `u = uw.0 + (uw.1 - uw.0) * t / spans_u`, likewise `v`; it holds every edge
/// of the face, see [`check::exact_form`]), and the proved bound [`check::check`] on the distance between net and face
/// over the window, with the number of Bezier cells it was proved on.
#[derive(Debug, Clone)]
pub struct FaceNet {
    pub net: ck_geom::nurbs::bsurf::BSplineSurface,
    pub uw: (f64, f64),
    pub vw: (f64, f64),
    pub max_dev: f64,
    pub cells: usize,
}

/// Refuse sizes the rebuild does not take (spans above [`MAX_SPANS`], degree above [`MAX_DEGREE`]), before any work.
pub fn check_sizes(deg_u: usize, deg_v: usize, spans_u: usize, spans_v: usize) -> Result<(), RebuildError> {
    if spans_u > MAX_SPANS || spans_v > MAX_SPANS {
        return Err(RebuildError {
            code: "rebuildTooFine",
            detail: format!("{} x {} spans asked for: the rebuild takes at most {MAX_SPANS} spans each way", spans_u, spans_v),
        });
    }
    if deg_u > MAX_DEGREE || deg_v > MAX_DEGREE {
        return Err(RebuildError {
            code: "rebuildTooFine",
            detail: format!("degree {} x {} asked for: the rebuild takes a degree of at most {MAX_DEGREE} each way", deg_u, deg_v),
        });
    }
    Ok(())
}

/// The refit net of face `f` of `body` (the body is not changed): what [`rebuild`] puts on the face.
pub fn face_net(
    body: &Body,
    f: ck_topo::body::FaceId,
    deg_u: usize,
    deg_v: usize,
    spans_u: usize,
    spans_v: usize,
    tol: f64,
) -> Result<FaceNet, RebuildError> {
    let face = body.face(f);
    let periodic = face.surface.periods().0.is_some() || face.surface.periods().1.is_some();
    if periodic {
        return Err(RebuildError {
            code: "rebuildPeriodicFace",
            detail: format!("the face's {} surface repeats round its axis: a rebuild needs a surface that does not", face.surface.kind()),
        });
    }
    let (form, uw, vw) = check::exact_form(body, f).map_err(|detail| RebuildError { code: "rebuildFailed", detail })?;
    let (cells, work) = check::work(&form, uw, vw, deg_u, deg_v, spans_u, spans_v);
    if work > check::MAX_CHECK_WORK {
        return Err(RebuildError {
            code: "rebuildTooFine",
            detail: format!(
                "checking this net against the face takes {work:.3e} point comparisons over {cells} cells, above the work bound {:.0e}: the face is too fine for a net this size",
                check::MAX_CHECK_WORK
            ),
        });
    }
    let surface = &face.surface;
    let bs = net::fit_surface(surface, uw, vw, deg_u, deg_v, spans_u, spans_v)
        .map_err(|e| RebuildError { code: "rebuildFailed", detail: format!("the fit of the net failed: {e}") })?;
    // a margin of 1e-12 mm for the rounding of the bound itself (about 2e-13 mm)
    let limit = tol - 1e-12;
    let c = check::check(&form, uw, vw, &bs, spans_u, spans_v, limit);
    if !(c.max <= limit) {
        return Err(RebuildError {
            code: "rebuildFailed",
            detail: format!(
                "the rebuilt net strays from the face beyond the tolerance {tol:.0e} mm: the proved bound reaches {:.3e} mm near {:?}",
                c.max,
                [c.at.x, c.at.y, c.at.z]
            ),
        });
    }
    Ok(FaceNet { net: bs, uw, vw, max_dev: c.max, cells: c.cells })
}

/// Refit each named face's surface onto the net. Returns the body with the
/// faces' surfaces replaced (edges untouched).
pub fn rebuild(
    body: &Body,
    faces: &[ck_topo::body::FaceId],
    deg_u: usize,
    deg_v: usize,
    spans_u: usize,
    spans_v: usize,
    tol: f64,
) -> Result<Body, RebuildError> {
    if faces.is_empty() {
        return Err(RebuildError::code("missingReference"));
    }
    check_sizes(deg_u, deg_v, spans_u, spans_v)?;
    let mut out = body.clone();
    for &f in faces {
        let fnet = face_net(&out, f, deg_u, deg_v, spans_u, spans_v, tol)?;
        replace::replace_face(&mut out, f, ck_geom::surface::Surface::BSpline(Box::new(fnet.net)));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ck_geom::curve::Curve;
    use ck_geom::surface::Surface;
    use ck_geom::Vec3;
    use ck_topo::body::{FaceName, Role};

    /// A unit-test box solid (10×10×10) like the probe: extrude F2 with
    /// caps C0 (z=0) / C1 (z=10) and side faces S.e0..e3, shared edges.
    fn box_body() -> Body {
        let mut b = Body::new();
        let lump = b.add_lump();
        let shell = b.add_shell(lump);
        let cap = |k: u32| FaceName { feature: "F2".into(), role: Role::Cap(k), region: None, suffix: String::new() };
        let side = |e: &str| FaceName { feature: "F2".into(), role: Role::Side(e.into()), region: None, suffix: String::new() };
        let p = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
        let bot: Vec<_> = p.iter().map(|&(x, y)| b.add_vertex(Vec3::new(x, y, 0.0))).collect();
        let top: Vec<_> = p.iter().map(|&(x, y)| b.add_vertex(Vec3::new(x, y, 10.0))).collect();
        let mut bot_e = Vec::new();
        let mut top_e = Vec::new();
        let mut rails = Vec::new();
        for i in 0..4 {
            let j = (i + 1) % 4;
            bot_e.push(b.add_edge(Curve::line_through(p[i].into3(0.0), p[j].into3(0.0)), 0.0, 10.0, bot[i], bot[j]));
            top_e.push(b.add_edge(Curve::line_through(p[i].into3(10.0), p[j].into3(10.0)), 0.0, 10.0, top[i], top[j]));
            rails.push(b.add_edge(Curve::line_through(p[i].into3(0.0), p[i].into3(10.0)), 0.0, 10.0, bot[i], top[i]));
        }
        let f0 = b.add_face(shell, Surface::plane(Vec3::new(0.0, 0.0, 0.0), -Vec3::Z), true, cap(0));
        {
            let lp = b.add_loop(f0);
            for i in 0..4 {
                b.add_coedge(lp, bot_e[i], true, None);
            }
        }
        let f1 = b.add_face(shell, Surface::plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z), true, cap(1));
        {
            let lp = b.add_loop(f1);
            for i in 0..4 {
                b.add_coedge(lp, top_e[i], false, None);
            }
        }
        let walls: [(&str, [f64; 3], [f64; 3]); 4] = [
            ("e0", [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
            ("e1", [10.0, 0.0, 0.0], [10.0, 10.0, 0.0]),
            ("e2", [10.0, 10.0, 0.0], [0.0, 10.0, 0.0]),
            ("e3", [0.0, 10.0, 0.0], [0.0, 0.0, 0.0]),
        ];
        for (k, (ent, a, c)) in walls.iter().enumerate() {
            let pa = Vec3::new(a[0], a[1], a[2]);
            let pb = Vec3::new(c[0], c[1], c[2]);
            let travel = (pb - pa).normalize();
            let nn = travel.cross(Vec3::Z);
            let f = b.add_face(shell, Surface::plane(pa, nn), true, side(ent));
            let lp = b.add_loop(f);
            b.add_coedge(lp, bot_e[k], false, None);
            b.add_coedge(lp, rails[(k + 1) % 4], false, None);
            b.add_coedge(lp, top_e[k], true, None);
            b.add_coedge(lp, rails[k], true, None);
        }
        b
    }

    trait Into3 {
        fn into3(self, z: f64) -> Vec3;
    }
    impl Into3 for (f64, f64) {
        fn into3(self, z: f64) -> Vec3 {
            Vec3::new(self.0, self.1, z)
        }
    }

    #[test]
    fn rebuild_box_cap_oracle() {
        // probe rb1: rebuild F2.C1 with degree 3, spans 2 both directions
        let body = box_body();
        let f = body.face_ids().find(|&f| body.face(f).name.id() == "F2.C1").unwrap();
        let b = rebuild(&body, &[f], 3, 3, 2, 2, 1e-6).unwrap();
        let rf = b.face_ids().find(|&f| b.face(f).name.id() == "F2.C1").unwrap();
        assert_eq!(b.face(rf).surface.kind(), "spline");
        assert_eq!(b.face_ids().count(), 6);
        assert_eq!(b.edge_ids().count(), 12);
        for (of, nf) in body.face_ids().zip(b.face_ids()) {
            assert_eq!(body.face(of).name.id(), b.face(nf).name.id());
        }
        let mp = ck_topo::mass::mass_props(&b);
        assert!((mp.volume - 1000.0).abs() < 1e-6, "volume {}", mp.volume);
        assert!((mp.area - 600.0).abs() < 1e-6, "area {}", mp.area);
    }

    #[test]
    fn rebuild_extruded_box_keeps_mass() {
        // an ck-topo built body (coedges carry pcurves): the refit cap must
        // keep the volume (oracle probe: freeform on a 40x20x10 box)
        use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
        use ck_geom::Vec2;
        let pts = [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0)];
        let segs = (0..4)
            .map(|i| ProfileSeg::line(&format!("e{}", i + 1), Vec2::new(pts[i].0, pts[i].1), Vec2::new(pts[(i + 1) % 4].0, pts[(i + 1) % 4].1)))
            .collect();
        let fr = ck_geom::Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let prof = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]);
        let body = extrude("F2", &prof, ExtrudeOpts::blind(10.0)).unwrap();
        let f = body.face_ids().find(|&f| body.face(f).name.id() == "F2.C1").unwrap();
        let b = rebuild(&body, &[f], 3, 3, 2, 2, 1e-6).unwrap();
        let mp = ck_topo::mass::mass_props(&b);
        assert!((mp.volume - 8000.0).abs() < 1e-5, "volume {}", mp.volume);
    }

    /// Faces with no exact polynomial form (a rational spline, an offset) are refused with that reason, before any fit.
    #[test]
    fn faces_without_an_exact_form_are_refused() {
        use crate::surfacing::knit::BodyExt;
        let body = box_body();
        let f = body.face_ids().find(|&f| body.face(f).name.id() == "F2.C1").unwrap();
        let plain = rebuild(&body, &[f], 3, 3, 2, 2, 1e-6).unwrap();
        let ck_geom::surface::Surface::BSpline(bs) = plain.face(f).surface.clone() else { panic!() };
        let mut rational = (*bs).clone();
        rational.weights = Some((0..rational.ctrl.len()).map(|k| if k == 1 { 2.0 } else { 1.0 }).collect());
        for (what, s) in [
            ("rational", Surface::BSpline(Box::new(rational))),
            ("offset", Surface::Offset { base: Box::new(Surface::plane(Vec3::new(0.0, 0.0, 9.0), Vec3::Z)), dist: 1.0 }),
        ] {
            let mut b = body.clone();
            b.face_mut(f).surface = s;
            let e = face_net(&b, f, 3, 3, 2, 2, 1e-6).unwrap_err();
            assert_eq!(e.code, "rebuildFailed", "{what}");
            assert!(e.detail.contains("no exact polynomial form"), "{what}: {}", e.detail);
        }
    }

    #[test]
    fn rebuild_errors() {
        let body = box_body();
        let f = body.face_ids().next().unwrap();
        // periodic faces -> rebuildPeriodicFace
        let mut cyl = body.clone();
        let sh = cyl.shell_ids().next().unwrap();
        let cf = cyl.add_face(
            sh,
            Surface::Cylinder { frame: ck_geom::Frame { o: Vec3::new(5.0, 5.0, 0.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, r: 1.0 },
            true,
            FaceName { feature: "F2".into(), role: Role::Side("e9".into()), region: None, suffix: String::new() },
        );
        let e = rebuild(&cyl, &[cf], 3, 3, 2, 2, 1e-6).unwrap_err();
        assert_eq!(e.code, "rebuildPeriodicFace");
        // spans above the cap -> rebuildTooFine (GUESS)
        let e = rebuild(&body, &[f], 3, 3, 51, 2, 1e-6).unwrap_err();
        assert_eq!(e.code, "rebuildTooFine");
        // empty ref list -> missingReference
        let e = rebuild(&body, &[], 3, 3, 2, 2, 1e-6).unwrap_err();
        assert_eq!(e.code, "missingReference");
    }
}
