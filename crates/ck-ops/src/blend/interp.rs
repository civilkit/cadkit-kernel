//! Variable-radius fillets (ck-ops/src/blend/interp.rs): the radius (or the
//! chord width, `rho`, ...) changes linearly along a straight edge between two
//! planar faces.
//!
//! Codes: `invalidValue` (a radius <= 0), `blendTooLarge` (a contact line
//! leaves its face), `blendUnsupported` (curved edge or face; an end section
//! too small for the loft, which would close it to a point), `missingEdge`,
//! `blendFailed` (also: the built body's volume disagrees with the section
//! integral of the law, see `section_volume_check`).
//! Oracle probes (docs/ck-ops-stubs.md, `var*` in tools/stub_cases.mjs):
//! * `radii: [a, b]` (`filletType: "variable"`): `a` at the end of the edge
//!   nearer the pick point, `b` at the other; every picked edge gets the same
//!   pair (by its own pick); [1, 3] on the 40 mm box edge removes
//!   0.2146 * (1 + 3 + 9) / 3 * 40 mm3 (7962.80235): the sections are exact
//!   circles of radius `r(t)`, i.e. the surface is the cone ruled between the
//!   two end sections;
//! * the same holds for `chord` (widths), `conic` (`rhos: [a, b]` or `rho`)
//!   and `curvature` (sections `r(t) * unit curve`): 7981.40117, 7973.76509 /
//!   7971.11111, 7953.84539.
//!
//! Radius law ([`SizeLaw`]): `linear` (the above; a pick may add radii at
//! inner points of the edge, piecewise linear between them) or `smooth`: the
//! cubic Hermite `r0 + (r1 - r0)(3s^2 - 2s^3)` between consecutive stations,
//! zero slope at both ends of the edge and constant past them (SolidWorks'
//! "smooth transition": its stored VarFillet faces of NIST FTC 07 follow this
//! law to 3e-7 mm, see an internal design note); at inner points the
//! slope is the monotone (Fritsch-Carlson) one, so the radius never leaves the
//! range of the two stations next to it.
//!
//! Construction: the tool is the loft (ruled, two stations) between the corner
//! sections at the two ends of the edge, extended by a margin past both ends
//! when the blend is convex (the radius is extrapolated linearly), except at an
//! end whose other face leans toward the material (the foot of a boss's edge):
//! there it stops square to the edge, or, on a plane oblique to the edge, runs
//! on a little and is cut by that plane. Any other
//! law is lofted through graded stations (dense next to every station of the
//! law and the edge ends, where the law's second derivative jumps); the loft's
//! rails are natural cubic splines through the sections, which are exact circles
//! tangent to both planes at every parameter, of a radius within about 2e-5 of
//! the radius change from the law (checked by `law_station_error` below). It is
//! applied by the boolean like the constant fillets, with the blend face
//! named `B<k>`; its pair with the two faces carries a `PairHook` (tangent
//! contact along the end rulings).

use super::build::{apply_tool_hooked, find_edge, FilletProfile};
use super::BlendError;
use crate::boolean::classify::{point_in_face, Where};
use crate::boolean::Op;
use crate::loft::{loft, LoftOpts, ProfileIn, SegIn};
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, FaceId, FaceName, Role};
use ck_topo::make::{curve2_to_3d, ProfileLoop, ProfileSeg};

/// Per-end section parameters of a variable blend.
#[derive(Debug, Clone, Copy)]
pub struct VarSpec {
    /// Radius (circular / conic / curvature) or chord width (chord) at the pick-near / far end.
    pub radii: [f64; 2],
    pub profile: FilletProfile,
    /// `conic`: `rho` at the near / far end.
    pub rhos: [f64; 2],
}

/// How a variable blend's size runs between its stations (`radiusLaw` on the wire).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RadiusLaw {
    /// Straight between stations; extrapolated along the end slope past the edge ends.
    #[default]
    Linear,
    /// Cubic Hermite between stations, zero slope at the edge ends, constant past them.
    Smooth,
}

/// The size (radius, chord width, chamfer distance) along one picked edge: `stations` are `(s, size)` with `s` the
/// fraction of the edge from its end nearer the pick, strictly increasing from exactly 0 to exactly 1.
#[derive(Debug, Clone, PartialEq)]
pub struct SizeLaw {
    pub law: RadiusLaw,
    pub stations: Vec<(f64, f64)>,
}

impl SizeLaw {
    /// `near` at the end nearer the pick, `far` at the other, nothing between.
    pub fn ends(near: f64, far: f64, law: RadiusLaw) -> SizeLaw {
        SizeLaw { law, stations: vec![(0.0, near), (1.0, far)] }
    }

    /// The two-station linear law (the exact cone of the original builder).
    pub fn is_two_linear(&self) -> bool {
        self.law == RadiusLaw::Linear && self.stations.len() == 2
    }

    pub fn near(&self) -> f64 {
        self.stations[0].1
    }

    pub fn far(&self) -> f64 {
        self.stations[self.stations.len() - 1].1
    }

    /// Largest and smallest size of the law on the edge (the smooth law does not overshoot its stations).
    pub fn range(&self) -> (f64, f64) {
        self.stations.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x.1), hi.max(x.1)))
    }

    /// Slopes (size per unit fraction) at the stations of the smooth law: 0 at both ends, the monotone
    /// Fritsch-Carlson weighted harmonic mean of the neighbouring secants inside (0 where they change sign).
    fn smooth_slopes(&self) -> Vec<f64> {
        let st = &self.stations;
        let n = st.len();
        let mut m = vec![0.0; n];
        for i in 1..n.saturating_sub(1) {
            let (h0, h1) = (st[i].0 - st[i - 1].0, st[i + 1].0 - st[i].0);
            let (d0, d1) = ((st[i].1 - st[i - 1].1) / h0, (st[i + 1].1 - st[i].1) / h1);
            if d0 * d1 > 0.0 {
                let (w0, w1) = (2.0 * h1 + h0, h1 + 2.0 * h0);
                m[i] = (w0 + w1) / (w0 / d0 + w1 / d1);
            }
        }
        m
    }

    /// The size at fraction `s` of the edge (any `s`: see [`RadiusLaw`] for what happens past the ends).
    pub fn at(&self, s: f64) -> f64 {
        let st = &self.stations;
        let n = st.len();
        match self.law {
            RadiusLaw::Linear => {
                let i = (1..n).find(|&i| s <= st[i].0).unwrap_or(n - 1);
                let (a, b) = (st[i - 1], st[i]);
                a.1 + (b.1 - a.1) * (s - a.0) / (b.0 - a.0)
            }
            RadiusLaw::Smooth => {
                if s <= 0.0 {
                    return st[0].1;
                }
                if s >= 1.0 {
                    return st[n - 1].1;
                }
                let m = self.smooth_slopes();
                let i = (1..n).find(|&i| s <= st[i].0).unwrap_or(n - 1);
                let (a, b) = (st[i - 1], st[i]);
                let h = b.0 - a.0;
                let u = (s - a.0) / h;
                let (u2, u3) = (u * u, u * u * u);
                a.1 * (2.0 * u3 - 3.0 * u2 + 1.0) + m[i - 1] * h * (u3 - 2.0 * u2 + u) + b.1 * (3.0 * u2 - 2.0 * u3) + m[i] * h * (u3 - u2)
            }
        }
    }

    /// Change of size per unit fraction, outward past the near (`true`) or far end.
    fn outward_slope(&self, near_end: bool) -> f64 {
        if self.law == RadiusLaw::Smooth {
            return 0.0;
        }
        let st = &self.stations;
        let n = st.len();
        if near_end {
            -(st[1].1 - st[0].1) / (st[1].0 - st[0].0)
        } else {
            (st[n - 1].1 - st[n - 2].1) / (st[n - 1].0 - st[n - 2].0)
        }
    }

    /// Fractions where the law's second derivative may jump (its stations).
    fn breaks(&self) -> Vec<f64> {
        self.stations.iter().map(|x| x.0).collect()
    }
}

/// Loft stations (distances along the edge from the near end) for a law that is not the two-station cone: dense
/// next to every station of the law (where its second derivative jumps), coarser between, and into the margins
/// `m0` / `m1` past the ends. The natural cubic rails of the loft then follow the law to about 2e-5 of its change.
fn graded_stations(law: &SizeLaw, len: f64, m0: f64, m1: f64) -> Vec<f64> {
    const IN: [f64; 11] = [0.01, 0.03, 0.07, 0.15, 0.3, 0.5, 0.7, 0.85, 0.93, 0.97, 0.99];
    const OUT: [f64; 5] = [0.01, 0.03, 0.07, 0.15, 0.3];
    let br = law.breaks();
    let mut t: Vec<f64> = vec![];
    for w in br.windows(2) {
        let (a, b) = (w[0] * len, w[1] * len);
        t.push(a);
        t.extend(IN.iter().map(|f| a + (b - a) * f));
    }
    t.push(len);
    // the margins: graded from the end, at the scale of the end segment, then the margin's end
    let first = (br[1] - br[0]) * len;
    let last = (br[br.len() - 1] - br[br.len() - 2]) * len;
    if m0 > 0.0 {
        t.extend(OUT.iter().map(|f| -f * first).filter(|x| -*x < 0.9 * m0));
        t.push(-m0);
    }
    if m1 > 0.0 {
        t.extend(OUT.iter().map(|f| len + f * last).filter(|x| *x - len < 0.9 * m1));
        t.push(len + m1);
    }
    t.sort_by(|a, b| a.partial_cmp(b).unwrap());
    t.dedup_by(|a, b| (*a - *b).abs() < 1e-9 * (1.0 + len));
    t
}

/// Variable-radius fillets of `edges` (one blend each, `B0, B1, ..` in selection order).
pub fn variable_fillet(b: &Body, edges: &[(String, String, Vec3)], v: VarSpec, feature: &str, tol: f64) -> Result<Body, BlendError> {
    let radii = vec![v.radii; edges.len()];
    variable_fillet_picks(b, edges, &radii, v, feature, tol)
}

/// As [`variable_fillet`] with a radius pair `[near, far]` per pick (`near` is the end of the picked
/// edge nearer its pick point). Edges that meet at a vertex must agree on the radius there
/// (`variableRadiusMismatch` otherwise). Every blend's tool is built on the INPUT body and applied
/// in turn to the running result, so the tools of edges that meet at a corner overlap and the
/// cuts meet in the intersection of the two blend surfaces (a mitre).
pub fn variable_fillet_picks(
    b: &Body,
    edges: &[(String, String, Vec3)],
    radii: &[[f64; 2]],
    v: VarSpec,
    feature: &str,
    tol: f64,
) -> Result<Body, BlendError> {
    let laws: Vec<SizeLaw> = radii.iter().map(|r| SizeLaw::ends(r[0], r[1], RadiusLaw::Linear)).collect();
    variable_picks_core(b, edges, &laws, v, feature, tol)
}

/// As [`variable_fillet_picks`] with a size law per pick (`laws[k]` for `edges[k]`; its stations are fractions of the
/// edge from the end nearer the pick). Edges that meet at a vertex must agree on the size there.
pub fn variable_fillet_laws(b: &Body, edges: &[(String, String, Vec3)], laws: &[SizeLaw], v: VarSpec, feature: &str, tol: f64) -> Result<Body, BlendError> {
    variable_picks_core(b, edges, laws, v, feature, tol)
}

/// Variable chamfers: the distance on both faces runs linearly from `d[0]` at the end of each picked edge nearer its
/// pick point to `d[1]` at the other end (`distances[k]` for `edges[k]`). The chamfer face stays planar; the tool is
/// built like a variable fillet's, so the corner, partial-edge (`start_offset`, `end_offset`) and error rules are the same.
pub fn variable_chamfer_picks(b: &Body, edges: &[(String, String, Vec3)], distances: &[[f64; 2]], feature: &str, tol: f64) -> Result<Body, BlendError> {
    let v = VarSpec { radii: [0.0, 0.0], profile: FilletProfile::Chamfer, rhos: [0.5, 0.5] };
    let laws: Vec<SizeLaw> = distances.iter().map(|r| SizeLaw::ends(r[0], r[1], RadiusLaw::Linear)).collect();
    variable_picks_core(b, edges, &laws, v, feature, tol)
}

fn variable_picks_core(
    b: &Body,
    edges: &[(String, String, Vec3)],
    laws: &[SizeLaw],
    v: VarSpec,
    feature: &str,
    tol: f64,
) -> Result<Body, BlendError> {
    let law_ok = |l: &SizeLaw| {
        let st = &l.stations;
        st.len() >= 2
            && st[0].0 == 0.0
            && st[st.len() - 1].0 == 1.0
            && st.windows(2).all(|w| w[1].0 > w[0].0)
            && st.iter().all(|x| x.1 > 0.0 && x.1.is_finite())
    };
    if laws.len() != edges.len() || !laws.iter().all(law_ok) {
        return Err(BlendError::code("invalidValue"));
    }
    if edges.is_empty() {
        return Err(BlendError::code("missingEdge"));
    }
    // radius at every vertex of the selection: shared vertices must agree
    let mut at_vertex: Vec<(ck_topo::body::VertexId, f64)> = vec![];
    // every (vertex, radius) of every pick
    let mut ends: Vec<(ck_topo::body::VertexId, f64)> = vec![];
    let mut eids: Vec<ck_topo::body::EdgeId> = vec![];
    for ((fa, fb, at), law) in edges.iter().zip(laws) {
        let rr = [law.near(), law.far()];
        let e = find_edge(b, fa, fb, *at).ok_or_else(|| BlendError::code("missingEdge"))?;
        eids.push(e);
        let ed = b.edge(e);
        let (near_v, far_v) = if at.dist(b.vertex(ed.v0).p) <= at.dist(b.vertex(ed.v1).p) { (ed.v0, ed.v1) } else { (ed.v1, ed.v0) };
        for (vx, r) in [(near_v, rr[0]), (far_v, rr[1])] {
            ends.push((vx, r));
            match at_vertex.iter().find(|x| x.0 == vx) {
                Some(&(_, r0)) if (r0 - r).abs() > 1e-9 * (1.0 + r0.abs()) => {
                    let p = b.vertex(vx).p;
                    return Err(BlendError::detail(
                        "variableRadiusMismatch",
                        &format!("radius {r0} and {r} at the vertex ({:.4}, {:.4}, {:.4})", p.x, p.y, p.z),
                    ));
                }
                Some(_) => {}
                None => at_vertex.push((vx, r)),
            }
        }
    }
    // mitre planes: at a vertex shared with another pick, the plane through it with normal d_i - d_j
    // (d = unit direction away from the vertex along the edge); pick i keeps the side of its own edge
    let away = |e: ck_topo::body::EdgeId, vx: ck_topo::body::VertexId| -> Vec3 {
        let ed = b.edge(e);
        let other = if ed.v0 == vx { ed.v1 } else { ed.v0 };
        (b.vertex(other).p - b.vertex(vx).p).normalize()
    };
    let mut cur = b.clone();
    for (k, ((fa, fb, at), law)) in edges.iter().zip(laws).enumerate() {
        let mut vk = v;
        vk.radii = [law.near(), law.far()];
        let ed = b.edge(eids[k]);
        let mut mitres: Vec<(Vec3, Vec3)> = vec![];
        for vx in [ed.v0, ed.v1] {
            for (j, &ej) in eids.iter().enumerate() {
                if j != k && ej != eids[k] && (b.edge(ej).v0 == vx || b.edge(ej).v1 == vx) {
                    let n = away(eids[k], vx) - away(ej, vx);
                    if n.len() > 1e-9 {
                        mitres.push((b.vertex(vx).p, n.normalize()));
                    }
                }
            }
        }
        cur = blend_one(b, &cur, fa, fb, *at, vk, law, feature, k as u32, tol, &mitres)?;
    }
    // three convex edges that meet with one radius at the vertex: the rolling ball's sphere patch `V<k>`
    // replaces the mitre (circular sections only; the cones are not exactly tangent to the ball)
    if v.profile == FilletProfile::Circular {
        let mut nv = 0;
        for corner in super::corner::find_corner(b, &eids) {
            if corner.concave || corner.curved {
                continue;
            }
            let rs: Vec<f64> = ends.iter().filter(|x| x.0 == corner.vertex).map(|x| x.1).collect();
            if rs.len() != 3 || rs.iter().any(|r| (r - rs[0]).abs() > 1e-9 * (1.0 + rs[0])) {
                continue;
            }
            let name = FaceName::other(feature, &format!("V{nv}"));
            let Ok(tool) = super::corner::sphere_corner_tool(b, &corner, rs[0], feature, &name, tol) else { continue };
            let Ok((mut cut, _)) = super::build::apply_tool(&cur, &tool, Op::Cut, &name, vec![], tol) else { continue };
            super::corner::fix_sphere_pcurves(&mut cut, &name.id());
            cur = cut;
            nv += 1;
        }
    }
    Ok(cur)
}

fn unsupported_var(m: &str, hint: &str) -> BlendError {
    super::diag::unsupported_hint(m, hint)
}

fn unsupported() -> BlendError {
    BlendError::code("blendUnsupported")
}

#[allow(clippy::too_many_arguments)]
fn blend_one(b: &Body, cur: &Body, fa: &str, fb: &str, at: Vec3, v: VarSpec, law: &SizeLaw, feature: &str, k: u32, tol: f64, mitres: &[(Vec3, Vec3)]) -> Result<Body, BlendError> {
    let e = find_edge(b, fa, fb, at).ok_or_else(|| BlendError::code("missingEdge"))?;
    let ed = b.edge(e).clone();
    if !matches!(ed.curve, Curve::Line { .. }) {
        return Err(unsupported_var(&format!("a variable chamfer on this {} edge is not supported: only straight edges are chamfered with a distance that changes along the edge", ed.curve.kind()), "chamferType \"variable\" needs a straight edge between two planar faces; use an equal, distances or angle chamfer on a circular edge"));
    }
    let faces: [FaceId; 2] = [b.find_face(fa).ok_or_else(|| BlendError::code("missingEdge"))?, b.find_face(fb).ok_or_else(|| BlendError::code("missingEdge"))?];
    if faces.iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. })) {
        return Err(unsupported_var("a variable chamfer on this edge is not supported: one of its faces is not planar", "chamferType \"variable\" needs a straight edge between two planar faces; only straight and circular edges are chamfered, and a circular one with an equal, distances or angle chamfer"));
    }
    let (pa, pb) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
    let len = pa.dist(pb);
    // `startOffset` is the end of the edge nearer the pick (the end `radii[0]` belongs to), `endOffset` the other
    let b_opts = super::rounds::blend_opts();
    let (s_near, s_far) = (b_opts.start_offset.unwrap_or(0.0), b_opts.end_offset.unwrap_or(0.0));
    if (s_near > 0.0 || s_far > 0.0) && s_near + s_far >= len - 10.0 * tol {
        let field = if s_near >= len - 10.0 * tol { "startOffset" } else { "endOffset" };
        return Err(super::rounds::offset_error(
            field,
            format!("startOffset {s_near} + endOffset {s_far} leave nothing of the {len:.6} mm long edge to blend"),
            "the two offsets must add up to less than the length of the edge",
            Some(len),
        ));
    }
    let dir_e = (pb - pa) / len;
    let near_is_v0 = at.dist(pa) <= at.dist(pb);
    let (near, far) = if near_is_v0 { (pa, pb) } else { (pb, pa) };
    let dir = (far - near) / len;
    let (n1, n2) = (b.planar_normal(faces[0]), b.planar_normal(faces[1]));
    let c12 = n1.dot(n2);
    if (1.0 - c12).abs() < 1e-9 || (1.0 + c12).abs() < 1e-9 {
        return Err(unsupported_var("a variable chamfer on this edge is not supported: its two faces are parallel", "the two faces of the edge must meet at an angle"));
    }
    let phi = c12.clamp(-1.0, 1.0).acos();
    let co = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == faces[0]).ok_or_else(|| BlendError::code("missingEdge"))?;
    let tdir = if b.coedge(co).rev { -dir_e } else { dir_e };
    let (leg1, leg2) = (n1.cross(tdir).normalize(), -n2.cross(tdir).normalize());
    let convex = n1.cross(tdir).dot(n2) < 0.0;
    let s = if convex { -1.0 } else { 1.0 };
    let name = FaceName::blend(feature, k);
    // radius at distance `t` from the near end
    let rho_slope = (v.rhos[1] - v.rhos[0]) / len;
    let rad_at = |t: f64| law.at(t / len);
    let rho_at = |t: f64| v.rhos[0] + rho_slope * t;
    // contact points of the section at distance t
    let contacts = |t: f64| -> Result<(Vec3, Vec3, Vec3, f64), BlendError> {
        let p = near + dir * t;
        let r = rad_at(t);
        match v.profile {
            FilletProfile::Curvature(sh) => {
                let d = super::g2::tangent_distance(r, sh, phi).ok_or_else(unsupported)?;
                Ok((p, p + leg1 * d, p + leg2 * d, r))
            }
            FilletProfile::Chamfer => Ok((p, p + leg1 * r, p + leg2 * r, r)),
            FilletProfile::Distances(k) => Ok((p, p + leg1 * r, p + leg2 * (r * k), r.max(r * k))),
            _ => {
                let rr = if v.profile == FilletProfile::Chord { r / (2.0 * (0.5 * phi).sin()) } else { r };
                let off = (n1 + n2) * (s * rr / (1.0 + c12));
                Ok((p, p + off - n1 * (s * rr), p + off - n2 * (s * rr), rr))
            }
        }
    };
    // the contact lines must stay on their faces (checked at both ends, and at the inner stations of the law, where
    // a larger radius than at the ends may sit)
    // An end face that is not normal to the edge (a drafted wall, a slanted cap) puts the end section's contact point a
    // little past the face's end, off the face, though the round is not too large: at an end, the contact line is
    // followed into the edge (up to half its length, at most twice the radius) before the point counts as off the face.
    let checks: Vec<f64> = law.stations.iter().map(|x| x.0 * len).collect();
    for t in checks {
        let (_, ta, tb, rr) = contacts(t)?;
        let toward = if t <= 0.0 { dir } else if t >= len { -dir } else { Vec3::ZERO };
        let reach = (0.5 * len).min(2.0 * rr);
        for (f, q) in [(faces[0], ta), (faces[1], tb)] {
            let on = |k: usize| point_in_face(b, f, q + toward * (reach * k as f64 / 32.0), tol) != Where::Out;
            if !on(0) && (toward == Vec3::ZERO || !(1..=32).any(on)) {
                return Err(BlendError::code("blendTooLarge"));
            }
        }
    }
    // stations: the edge ends, extended past them when the blend cuts
    let rmax = law.range().1 * if let FilletProfile::Distances(k) = v.profile { k.max(1.0) } else { 1.0 };
    let base_margin = if convex { rmax.max(len * 0.05) + 1.0 } else { 0.0 };
    let limit = |r_end: f64, grows_outward: f64| -> f64 {
        // radius extrapolated by `grows_outward` per unit: keep it above half the end value. (It was a fifth: then a small
        // end radius next to a large one, [0.1, 4] on a 40 mm edge, gave a 0.02 end section that the loft snaps to a
        // point (below SNAP_REL of its length), and the boolean with that pointed tool left the box uncut plus an
        // inside-out lump, 1.2e-5 off in volume, with no error.)
        if grows_outward < 0.0 {
            (0.5 * r_end / -grows_outward).min(base_margin)
        } else {
            base_margin
        }
    };
    let (mut m0, mut m1) = (limit(law.near(), law.outward_slope(true) / len), limit(law.far(), law.outward_slope(false) / len));
    // the tool runs on past an end only where the body ends there. An end whose one other face is a plane leaning
    // toward the material (the foot of a boss's corner edge on the plate it stands on, a rim edge into a pocket wall)
    // or a hole wall over the end bounds the tool flush, as for the constant-radius round: run on, the tool would cut
    // a notch of about its radius into the material behind that face.
    // An end plane oblique to the edge (a drafted boss on a flat plate) is not met by a flush end square to the edge: the
    // tool then runs on a little and is cut down by that plane, so the round ends on the face at every point.
    let mut end_clips: Vec<(Vec3, Vec3)> = vec![];
    if convex && v.profile != FilletProfile::Chamfer {
        // None: not flush; Some(None): flush square to the edge; Some(Some(n)): flush on the plane with outward normal n
        let flush_end = |vx: ck_topo::body::VertexId, out: Vec3| -> Option<Option<Vec3>> {
            let mut ends: Vec<FaceId> = vec![];
            for x in b.edge_ids().filter(|&x| b.edge(x).v0 == vx || b.edge(x).v1 == vx) {
                for f in b.edge_faces(x) {
                    if !faces.contains(&f) && !ends.contains(&f) {
                        ends.push(f);
                    }
                }
            }
            if ends.len() == 1 && matches!(b.face(ends[0]).surface, Surface::Plane { .. }) {
                let n = b.planar_normal(ends[0]).normalize();
                if n.dot(out) < -1e-9 {
                    return Some((n.cross(out).len() > 1e-9).then_some(n));
                }
            }
            super::ends::hole_wall_reflex_end(b, vx, &faces, out).then_some(None)
        };
        let (v_near, v_far) = if near_is_v0 { (ed.v0, ed.v1) } else { (ed.v1, ed.v0) };
        for (vx, out, near_end) in [(v_near, -dir, true), (v_far, dir, false)] {
            let Some(plane) = flush_end(vx, out) else { continue };
            // the section reaches about 3 rmax from the edge; past the plane by its tilt over that reach
            let m = match plane {
                Some(n) => {
                    end_clips.push((b.vertex(vx).p, n));
                    let tilt = n.cross(out).len() / n.dot(out).abs();
                    (3.0 * rmax * tilt + 0.05 * rmax).min(base_margin)
                }
                None => 0.0,
            };
            if near_end {
                m0 = m;
            } else {
                m1 = m;
            }
        }
    }
    if s_near > 0.0 {
        m0 = -s_near;
    }
    if s_far > 0.0 {
        m1 = -s_far;
    }
    // a conic whose rho changes is not a ruled family (the weights would be interpolated, not rho):
    // sample it at nine stations instead of two
    let n_st = if matches!(v.profile, FilletProfile::Conic(_)) && (v.rhos[0] - v.rhos[1]).abs() > 1e-9 { 9 } else { 2 };
    let stations: Vec<f64> = if law.is_two_linear() {
        (0..n_st).map(|i| -m0 + (len + m1 + m0) * i as f64 / (n_st - 1) as f64).collect()
    } else {
        // (a varying rho rides on the same graded stations)
        // (a partial edge, `startOffset` / `endOffset`: a negative margin, the stations start and end there)
        let eps = 1e-9 * (1.0 + len);
        let mut t: Vec<f64> = graded_stations(law, len, m0.max(0.0), m1.max(0.0)).into_iter().filter(|t| *t > -m0 + eps && *t < len + m1 - eps).collect();
        t.insert(0, -m0);
        t.push(len + m1);
        t
    };
    // the loft snaps an end section smaller than SNAP_REL of its length to a point (a cone to an apex, not the law's
    // sections): refuse such a tool instead of building it (the size is the widest of the section's corner and
    // contacts, at most its bounding box's diagonal, which the snap measures; a quarter more for margin)
    let tool_len = len + m0 + m1;
    for (i, &t) in [stations[0], stations[stations.len() - 1]].iter().enumerate() {
        let (p, ta, tb, _) = contacts(t)?;
        let size = p.dist(ta).max(p.dist(tb)).max(ta.dist(tb));
        let need = 1.25 * crate::loft::SNAP_REL * tool_len;
        if size < need {
            let (end, r_end) = if i == 0 { ("near", law.near()) } else { ("far", law.far()) };
            return Err(unsupported_var(
                &format!(
                    "{}: the variable round's size {r_end} at the {end} end is too small next to the {:.4} mm long edge and the size {} at the other end: the round's section there ({size:.3e} mm across) is below what the blend tool can carry ({need:.3e} mm), so it would close to a point instead of following the radius law",
                    name.id(),
                    len,
                    if i == 0 { law.far() } else { law.near() },
                ),
                &format!("give the {end} end a size of about {:.3} or more, or bring the two end sizes closer together", 1.1 * r_end * need / size),
            ));
        }
    }
    let mut profs: Vec<ProfileIn> = vec![];
    for &t in &stations {
        let (p, ta, tb, rr) = contacts(t.clamp(-m0, len + m1))?;
        let fr = Frame::from_normal(p, dir);
        let uv = |q: Vec3| {
            let w = fr.world_to_uv(q);
            Vec2::new(w.x, w.y)
        };
        let (cp, t1, t2) = (uv(p), uv(ta), uv(tb));
        let seg = match v.profile {
            FilletProfile::Conic(_) => super::g2::conic_segment(rho_at(t.clamp(0.0, len)), t1, cp, t2).ok_or_else(unsupported)?,
            FilletProfile::Curvature(sh) => super::g2::g2_segment(rad_at(t), sh, phi, t1, cp, t2).ok_or_else(unsupported)?,
            FilletProfile::Chamfer => ProfileSeg::line("arc", t1, t2),
            // the ellipse through both contacts, tangent to the faces there: the circular round's weight sin(a / 2) at the
            // corner (a = the angle between the legs), which an affine map keeps
            FilletProfile::Distances(_) => {
                let w = (0.5 * leg1.dot(leg2).clamp(-1.0, 1.0).acos()).sin();
                super::g2::conic_segment(w / (1.0 + w), t1, cp, t2).ok_or_else(unsupported)?
            }
            _ => {
                let off = (n1 + n2) * (s * rr / (1.0 + c12));
                let cc = uv(p + off);
                if (t1 - cc).cross(t2 - cc) > 0.0 {
                    ProfileSeg::arc("arc", cc, t1, t2)
                } else {
                    ProfileSeg::arc("arc", cc, t2, t1).reversed()
                }
            }
        };
        let lp = ProfileLoop::new(vec![ProfileSeg::line("l2", t2, cp), ProfileSeg::line("l1", cp, t1), seg]);
        let segs: Vec<SegIn> = lp
            .segs
            .iter()
            .map(|s| SegIn { tag: s.tag.clone(), curve: curve2_to_3d(&fr, &s.curve, Vec3::ZERO), t0: s.t0, t1: s.t1, rev: s.rev })
            .collect();
        profs.push(ProfileIn { frame: fr, closed: true, segs });
    }
    let mut tool = loft(feature, &profs, &LoftOpts::default()).map_err(|_| BlendError::code("blendFailed"))?.body;
    if !law.is_two_linear() {
        planarize_legs(&mut tool, p_edge_plane(pa, n1), p_edge_plane(pa, n2), dir, len.max(1.0));
    }
    for f in &mut tool.faces {
        if f.name.role == Role::Side("arc".into()) {
            f.name = name.clone();
        }
    }
    // edges that meet at a vertex: each convex tool keeps its own side of the mitre plane there, so the
    // cuts meet in a crease without an intersection of the two (oblique, tangent-singular) blend surfaces
    if convex {
        for &(o, n) in mitres.iter().chain(&end_clips) {
            tool = super::build::clip_halfspace(&tool, o, n, tol)?;
        }
    }
    let op = if convex { Op::Cut } else { Op::Union };
    // order: untouched; edge faces (ref order), end faces (start, end); other touched faces; blend
    let ends: Vec<FaceId> = [ed.v0, ed.v1]
        .iter()
        .flat_map(|&vtx| {
            b.edge_ids()
                .filter(move |&x| b.edge(x).v0 == vtx || b.edge(x).v1 == vtx)
                .flat_map(|x| b.edge_faces(x))
                .filter(|f| !faces.contains(f))
                .collect::<Vec<_>>()
        })
        .collect();
    let mut hint: Vec<String> = faces.iter().map(|&f| b.face_id_str(f)).collect();
    for f in ends {
        let id = b.face_id_str(f);
        if !hint.contains(&id) {
            hint.push(id);
        }
    }
    let blend_f = tool.face_ids().find(|&f| tool.face(f).name == name);
    // the two faces of the edge in the running body (earlier tools may have rebuilt the ids)
    let cur_faces: Vec<FaceId> = [fa, fb].iter().filter_map(|n| cur.find_face(n)).collect();
    let hook = |f: FaceId, g: FaceId| -> Option<Vec<Curve>> { (Some(g) == blend_f && cur_faces.contains(&f)).then(Vec::new) };
    let out = apply_tool_hooked(cur, &tool, op, &name, hint, tol, Some(&hook)).map(|x| x.0).map_err(|e| {
        if e.code == "blendFailed" && e.detail.is_none() {
            BlendError::detail("blendFailed", &format!("{}: {}", name.id(), super::build::last_fail()))
        } else {
            e
        }
    })?;
    // the independent volume check, where every section across the edge is the law's own (no mitre, no offset, ends
    // square to the edge)
    let square_ends = [ed.v0, ed.v1].iter().all(|&vx| {
        let out_dir = if (vx == ed.v0) == near_is_v0 { -dir } else { dir };
        end_face_square(b, vx, &faces, out_dir)
    });
    if s_near <= 0.0 && s_far <= 0.0 && mitres.is_empty() && end_clips.is_empty() && square_ends {
        section_volume_check(cur, &out, &name.id(), len, phi, convex, v.profile, law)?;
    }
    Ok(out)
}

/// The one face at the end vertex `vx` of the blended edge other than the edge's two `faces` is a plane square to the
/// edge, facing out of it along `out` (a box's end face): every section of the round then lies between the two ends.
fn end_face_square(b: &Body, vx: ck_topo::body::VertexId, faces: &[FaceId; 2], out: Vec3) -> bool {
    let mut ends: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == vx || b.edge(x).v1 == vx) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    ends.len() == 1 && matches!(b.face(ends[0]).surface, Surface::Plane { .. }) && b.planar_normal(ends[0]).normalize().dot(out) > 1.0 - 1e-12
}

/// Area of the section a round of size `r` removes from (convex) or adds to (concave) the corner of two planes whose
/// outward normals make the angle `phi`, for the profiles whose section has a closed form (`None` for the others).
fn section_area(profile: FilletProfile, r: f64, phi: f64) -> Option<f64> {
    // the wedge the section closes has the angle beta = pi - phi at the edge
    let beta = std::f64::consts::PI - phi;
    let circ = |rr: f64| rr * rr * (1.0 / (0.5 * beta).tan() - 0.5 * phi);
    match profile {
        FilletProfile::Circular => Some(circ(r)),
        FilletProfile::Chord => Some(circ(r / (2.0 * (0.5 * phi).sin()))),
        FilletProfile::Chamfer => Some(0.5 * r * r * beta.sin()),
        _ => None,
    }
}

/// Independent volume check of one variable round on a straight edge between two planes whose ends are planes square
/// to the edge (no mitre, no offset): every section across the edge then removes (adds) exactly `section_area(r(t))`,
/// so the volume changes by the integral of that area along the edge with the radius law (8-point Gauss-Legendre per
/// span of the law: exact, the area is a polynomial of degree <= 6 in t). The built body's volume is measured on its
/// faces (divergence theorem), not taken from the tool. A disagreement is refused (`blendFailed` with the numbers and a
/// hint): beyond 1e-7 of the volume (and 1e-4 of the change) for the two-station linear law, whose construction is
/// exact (a ruled cone); beyond 2e-3 of the change for the other laws, whose lofted rails follow the law to about
/// 2e-5 of its change and round the kink of a piecewise-linear law.
#[allow(clippy::too_many_arguments)]
fn section_volume_check(cur: &Body, out: &Body, blend: &str, len: f64, phi: f64, convex: bool, profile: FilletProfile, law: &SizeLaw) -> Result<(), BlendError> {
    let mut change = 0.0;
    for w in law.stations.windows(2) {
        let (t0, t1) = (w[0].0 * len, w[1].0 * len);
        for (x, wt) in ck_topo::mass::GL {
            let t = 0.5 * (t0 + t1) + 0.5 * (t1 - t0) * x;
            let Some(a) = section_area(profile, law.at(t / len), phi) else { return Ok(()) };
            change += 0.5 * (t1 - t0) * wt * a;
        }
    }
    let v_in = ck_topo::mass::mass_props(cur).volume;
    let v_out = ck_topo::mass::mass_props(out).volume;
    let want = if convex { v_in - change } else { v_in + change };
    let off = v_out - want;
    let tol = if law.is_two_linear() { (1e-7 * v_in.abs()).min(1e-4 * change).max(1e-10 * v_in.abs()) } else { (2e-3 * change).max(1e-10 * v_in.abs()) };
    if off.is_finite() && off.abs() <= tol {
        return Ok(());
    }
    let (lo, hi) = law.range();
    Err(BlendError {
        detail: Some(format!(
            "{blend}: the built round's volume {v_out:.6} mm3 is {off:.3e} mm3 ({:.2e} of the volume) off {want:.6} mm3, the volume its radius law gives (a section integral along the edge): sizes {lo} to {hi} (ratio {:.4}) were not built exactly",
            off / v_in,
            lo / hi
        )),
        params: vec![("hint".into(), "bring the end sizes closer together (the small one at least a tenth of the large one), or add an inner radius point between them".into())],
        ..BlendError::code("blendFailed")
    })
}

fn p_edge_plane(p: Vec3, n: Vec3) -> (Vec3, Vec3) {
    (p, n.normalize())
}

/// Through more than two stations whose contact rails are curved (any law but the two-station linear one), the loft
/// makes the two leg faces of the tool B-spline surfaces, although each lies in the plane of one face of the edge
/// (the contact rail and the edge line are both in it). The boolean then has a free-form face lying on a planar one,
/// which it does not merge (open edges). Each such face is made that plane again, its edges' pcurves the exact
/// projections of their 3D curves (same parameter).
fn planarize_legs(tool: &mut Body, a: (Vec3, Vec3), b: (Vec3, Vec3), along: Vec3, size: f64) {
    let faces: Vec<FaceId> = tool.face_ids().collect();
    for f in faces {
        if !matches!(tool.face(f).surface, Surface::BSpline(_)) {
            continue;
        }
        // every edge of the face on the plane (its curve's control points for a spline edge, else samples)
        let on = |o: Vec3, n: Vec3| {
            tool.face_edges(f).into_iter().all(|e| {
                let ed = tool.edge(e);
                let pts: Vec<Vec3> = match &ed.curve {
                    Curve::BSpline(c) => c.ctrl.clone(),
                    c => (0..=4).map(|i| c.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 4.0)).collect(),
                };
                pts.iter().all(|q| (*q - o).dot(n).abs() <= 1e-9 * size)
            })
        };
        let Some((o, n)) = [a, b].into_iter().find(|&(o, n)| on(o, n)) else { continue };
        // keep the face's outward side
        let face = tool.face(f);
        let ((u0, u1), (v0, v1)) = face.surface.domain();
        let sn = face.surface.normal(0.5 * (u0 + u1), 0.5 * (v0 + v1)) * if face.sense { 1.0 } else { -1.0 };
        let z = if sn.dot(n) >= 0.0 { n } else { -n };
        let x = (along - z * along.dot(z)).normalize();
        let frame = Frame { o, x, y: z.cross(x), z };
        let mut pcs: Vec<(usize, ck_geom::curve2::Curve2)> = vec![];
        let mut ok = true;
        for &l in &tool.face(f).loops {
            for &cid in &tool.lp(l).coedges {
                let ed = tool.edge(tool.coedge(cid).edge);
                let pc = match &ed.curve {
                    Curve::BSpline(c) => {
                        let ctrl: Vec<Vec2> = c.ctrl.iter().map(|q| Vec2::new((*q - o).dot(frame.x), (*q - o).dot(frame.y))).collect();
                        Some(ck_geom::curve2::Curve2::BSpline(ck_geom::nurbs::bspline::BSplineCurve { degree: c.degree, knots: c.knots.clone(), ctrl, weights: c.weights.clone() }))
                    }
                    c => ck_topo::make::plane_pcurve(&frame, c),
                };
                match pc {
                    Some(pc) => pcs.push((cid.idx(), pc)),
                    None => ok = false,
                }
            }
        }
        if !ok {
            continue;
        }
        let fm = &mut tool.faces[f.idx()];
        fm.surface = Surface::Plane { frame };
        fm.sense = true;
        for (i, pc) in pcs {
            tool.coedges[i].pcurve = Some(pc);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bx() -> Body {
        crate::boolean::tests::box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0)
    }

    fn pick(x: f64) -> Vec<(String, String, Vec3)> {
        vec![("F2.C1".into(), "F2.S.e1".into(), Vec3::new(x, 10.0, 0.0))]
    }

    fn vol(b: &Body) -> f64 {
        ck_topo::mass::mass_props(b).volume
    }

    fn spec(profile: FilletProfile, radii: [f64; 2]) -> VarSpec {
        VarSpec { radii, profile, rhos: [0.5, 0.5] }
    }

    /// Oracle: radii [1, 3] (circular 7962.80235, chord 7981.40117, conic rho .5 7971.11111,
    /// curvature shape .5 7953.84539); the pick end decides which end gets the first radius.
    #[test]
    fn linear_radius_volumes() {
        let b = bx();
        for x in [4.0, 36.0] {
            let out = variable_fillet(&b, &pick(x), spec(FilletProfile::Circular, [1.0, 3.0]), "F3", 1e-6).expect("var");
            assert_eq!(out.num_faces(), 7);
            assert!((vol(&out) - 7962.80235).abs() < 1e-4, "{}", vol(&out));
            assert!(ck_topo::check::check(&out, 1e-6).is_empty());
        }
        let out = variable_fillet(&b, &pick(4.0), spec(FilletProfile::Chord, [1.0, 3.0]), "F3", 1e-6).expect("chord");
        assert!((vol(&out) - 7981.40117).abs() < 1e-4, "{}", vol(&out));
        let out = variable_fillet(&b, &pick(4.0), spec(FilletProfile::Conic(0.5), [1.0, 3.0]), "F3", 1e-6).expect("conic");
        assert!((vol(&out) - 7971.11111).abs() < 1e-3, "{}", vol(&out));
        let out = variable_fillet(&b, &pick(4.0), spec(FilletProfile::Curvature(0.5), [1.0, 3.0]), "F3", 1e-6).expect("curv");
        assert!((vol(&out) - 7953.84539).abs() < 0.02, "{}", vol(&out));
        // the first radius sits at the near end: the contact on the side face is 1 from the edge at x = 0
        let out = variable_fillet(&b, &pick(4.0), spec(FilletProfile::Circular, [1.0, 3.0]), "F3", 1e-6).unwrap();
        let blend = out.face_ids().find(|&f| out.face_id_str(f) == "F3.B0").expect("blend face");
        let near0 = out.face_edges(blend).into_iter().map(|e| out.edge(e)).any(|ed| (0..=8).any(|i| {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 8.0);
            p.x.abs() < 1e-6 && (p.y - 9.0).abs() < 1e-6 && p.z.abs() < 1e-6
        }));
        assert!(near0, "contact at x=0 is 1 mm from the edge");
    }

    /// The smooth law on the 40 mm box edge: valid, one blend face, the volume of the integral of the removed section
    /// `(1 - pi/4) r(t)^2` (Simpson), and the radius of the built surface's sections against the law.
    #[test]
    fn smooth_law_box() {
        let b = bx();
        let law = SizeLaw::ends(1.0, 3.0, RadiusLaw::Smooth);
        let out = variable_fillet_laws(&b, &pick(4.0), &[law.clone()], spec(FilletProfile::Circular, [1.0, 3.0]), "F3", 1e-6).expect("smooth");
        let issues = ck_topo::check::check(&out, 1e-6);
        assert!(issues.is_empty(), "{issues:?}");
        assert_eq!(out.num_faces(), 7);
        let n = 2000;
        let rem: f64 = (0..=n)
            .map(|i| {
                let r = law.at(i as f64 / n as f64);
                let w = if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 };
                w * (1.0 - std::f64::consts::FRAC_PI_4) * r * r
            })
            .sum::<f64>()
            * 40.0
            / n as f64
            / 3.0;
        let want = 8000.0 - rem;
        eprintln!("smooth volume {} want {want} rel {:.3e}", vol(&out), (vol(&out) - want).abs() / rem);
        assert!((vol(&out) - want).abs() < 2e-5 * rem, "{} vs {want}", vol(&out));
        let e = law_station_error(&out, &law);
        eprintln!("law error two radii {e:.3e}");
        assert!(e < 2e-5 * 2.0, "two radii: {e:.3e}");
        // an inner point where the radius turns back (2 -> 4 -> 2) and a linear law with a kink
        let law = SizeLaw { law: RadiusLaw::Smooth, stations: vec![(0.0, 2.0), (0.5, 4.0), (1.0, 2.0)] };
        let out = variable_fillet_laws(&b, &pick(4.0), &[law.clone()], spec(FilletProfile::Circular, [2.0, 2.0]), "F3", 1e-6).expect("smooth point");
        assert!(ck_topo::check::check(&out, 1e-6).is_empty());
        let e = law_station_error(&out, &law);
        eprintln!("law error inner point {e:.3e}");
        assert!(e < 2e-5 * 2.0, "inner point: {e:.3e}");
    }

    /// Largest difference between the radius of the built blend face's sections (the circle through a surface point,
    /// centred at distance r from both planes of the edge, in the plane normal to the edge) and the law, over the edge.
    fn law_station_error(out: &Body, law: &SizeLaw) -> f64 {
        let f = out.face_ids().find(|&f| out.face_id_str(f) == "F3.B0").expect("blend face");
        let (o, d) = (Vec3::new(0.0, 10.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
        let (n1, n2) = (Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
        let m = -(n1 + n2) / (1.0 + n1.dot(n2));
        let sf = &out.face(f).surface;
        let ((u0, u1), (v0, v1)) = sf.domain();
        let mut worst = 0.0f64;
        let mut seen = 0;
        for i in 0..=60 {
            for j in 1..12 {
                let p = sf.eval(u0 + (u1 - u0) * i as f64 / 60.0, v0 + (v1 - v0) * j as f64 / 12.0);
                let t = (p - o).dot(d);
                if !(0.0..=40.0).contains(&t) {
                    continue;
                }
                let q = (p - o) - d * t;
                let (a2, b1, c0) = (m.len2() - 1.0, -2.0 * q.dot(m), q.len2());
                let disc = (b1 * b1 - 4.0 * a2 * c0).max(0.0).sqrt();
                let Some(r) = [(-b1 + disc) / (2.0 * a2), (-b1 - disc) / (2.0 * a2)].into_iter().find(|r| *r > 0.0 && (q - m * *r).dot(-m) > 0.0) else { continue };
                worst = worst.max((r - law.at(t / 40.0)).abs());
                seen += 1;
            }
        }
        assert!(seen > 100, "{seen} samples");
        worst
    }

    /// The independent volume check: it accepts the exact cone and refuses a body whose volume is not the section
    /// integral of the law (here: the uncut box), with the numbers and a hint.
    #[test]
    fn section_volume_check_refuses_a_wrong_body() {
        let b = bx();
        let law = SizeLaw::ends(1.0, 3.0, RadiusLaw::Linear);
        let half_pi = std::f64::consts::FRAC_PI_2;
        let out = variable_fillet(&b, &pick(4.0), spec(FilletProfile::Circular, [1.0, 3.0]), "F3", 1e-6).expect("var");
        assert!(section_volume_check(&b, &out, "F3.B0", 40.0, half_pi, true, FilletProfile::Circular, &law).is_ok());
        let e = section_volume_check(&b, &b, "F3.B0", 40.0, half_pi, true, FilletProfile::Circular, &law).unwrap_err();
        assert_eq!(e.code, "blendFailed");
        assert!(e.detail.as_deref().is_some_and(|d| d.contains("section integral")), "{:?}", e.detail);
        assert!(e.params.iter().any(|(k, _)| k == "hint"));
        // the closed forms: 90 degree round (1 - pi/4) r^2, chamfer r^2 / 2
        assert!((section_area(FilletProfile::Circular, 2.0, half_pi).unwrap() - 4.0 * (1.0 - std::f64::consts::FRAC_PI_4)).abs() < 1e-12);
        assert!((section_area(FilletProfile::Chamfer, 2.0, half_pi).unwrap() - 2.0).abs() < 1e-12);
    }

    #[test]
    fn errors_and_big_radii() {
        let b = bx();
        let e = variable_fillet(&b, &pick(4.0), spec(FilletProfile::Circular, [0.0, 3.0]), "F3", 1e-6).unwrap_err();
        assert_eq!(e.code, "invalidValue");
        // oracle varBig [1, 9]: 7739.61644; varTooBig [1, 12]: blendTooLarge
        let out = variable_fillet(&b, &pick(4.0), spec(FilletProfile::Circular, [1.0, 9.0]), "F3", 1e-6).expect("big");
        assert!((vol(&out) - 7739.61644).abs() < 1e-3, "{}", vol(&out));
        let e = variable_fillet(&b, &pick(4.0), spec(FilletProfile::Circular, [1.0, 12.0]), "F3", 1e-6).unwrap_err();
        assert_eq!(e.code, "blendTooLarge");
    }
}
