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
    // the end of each picked edge nearer its pick (where its law starts)
    let mut near_of: Vec<ck_topo::body::VertexId> = vec![];
    for ((fa, fb, at), law) in edges.iter().zip(laws) {
        let rr = [law.near(), law.far()];
        let e = find_edge(b, fa, fb, *at).ok_or_else(|| BlendError::code("missingEdge"))?;
        eids.push(e);
        let ed = b.edge(e);
        let (near_v, far_v) = if at.dist(b.vertex(ed.v0).p) <= at.dist(b.vertex(ed.v1).p) { (ed.v0, ed.v1) } else { (ed.v1, ed.v0) };
        near_of.push(near_v);
        for (vx, r) in [(near_v, rr[0]), (far_v, rr[1])] {
            // (a closed edge has both ends at one vertex: not a corner; `blend_one` refuses it as curved, by name)
            if ed.v0 == ed.v1 {
                continue;
            }
            ends.push((vx, r));
            match at_vertex.iter().find(|x| x.0 == vx) {
                Some(&(_, r0)) if (r0 - r).abs() > 1e-9 * (1.0 + r0.abs()) => {
                    let p = b.vertex(vx).p;
                    let at = format!("radius {r0} and {r} at the vertex ({:.4}, {:.4}, {:.4})", p.x, p.y, p.z);
                    return Err(BlendError::detail("variableRadiusMismatch", &at));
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
                        if BlendKind::of(v.profile) == BlendKind::VariableFillet {
                            mirror_corner(b, eids[k], ej, vx, n.normalize(), &FaceName::blend(feature, k as u32).id())?;
                        }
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
            // the independent check of the patch: the material it takes off, integrated over the corner's cube from the
            // three laws (the corner's three edges square to each other; any other corner is refused, not left unchecked)
            let vp = b.vertex(corner.vertex).p;
            let p = format!("({:.4}, {:.4}, {:.4})", vp.x, vp.y, vp.z);
            let mut rho: Vec<(SizeLaw, f64, bool)> = vec![];
            let mut dirs: Vec<Vec3> = vec![];
            for &e in &corner.edges {
                let Some(k) = eids.iter().position(|&x| x == e) else { break };
                let ed = b.edge(e);
                let other = if ed.v0 == corner.vertex { ed.v1 } else { ed.v0 };
                dirs.push((b.vertex(other).p - vp).normalize());
                rho.push((laws[k].clone(), b.vertex(other).p.dist(vp), near_of[k] == corner.vertex));
            }
            if rho.len() != 3 || (0..3).any(|i| dirs[i].dot(dirs[(i + 1) % 3]).abs() > 1e-9) {
                return Err(unchecked(&name.id(), format!("three rounds meet at the corner {p}, whose edges are not square to each other")));
            }
            let Ok(tool) = super::corner::sphere_corner_tool(b, &corner, rs[0], feature, &name, tol) else { continue };
            let Ok((mut cut, _)) = super::build::apply_tool(&cur, &tool, Op::Cut, &name, vec![], tol) else { continue };
            super::corner::fix_sphere_pcurves(&mut cut, &name.id());
            // (each law as a function of the distance from the corner along its edge)
            let from_corner = |x: &(SizeLaw, f64, bool), a: f64| x.0.at(if x.2 { a / x.1 } else { 1.0 - a / x.1 });
            let want: f64 = rho.iter().map(|x| sphere_patch_volume(rs[0], &|a: f64| from_corner(x, a))).sum();
            let (v0, v1) = (ck_topo::mass::mass_props(&cur).volume, ck_topo::mass::mass_props(&cut).volume);
            let band = 1e-3 * want + 1e-11 * v0.abs();
            let off = (v0 - v1) - want;
            super::diag::dbg(&format!("{}: sphere patch takes off {:.9}, reference {want:.9}, off {off:.3e}, band {band:.3e}", name.id(), v0 - v1));
            if !(off.abs() <= band) {
                return Err(BlendError {
                    detail: Some(format!(
                        "{}: the corner patch at {p} takes off {:.6} mm3, but the three rounds' laws and the ball of radius {} give {want:.6} mm3 (off {off:.3e})",
                        name.id(),
                        v0 - v1,
                        rs[0]
                    )),
                    params: vec![("hint".into(), "fillet the edges that meet at this corner in separate features, or give them one constant radius".into())],
                    ..BlendError::code("blendFailed")
                });
            }
            cur = cut;
            nv += 1;
        }
    }
    Ok(cur)
}

/// Which feature the shared builder is working for, for the words of its refusals.
#[derive(Clone, Copy, PartialEq)]
enum BlendKind {
    VariableChamfer,
    TwoDistanceFillet,
    VariableFillet,
}

impl BlendKind {
    fn of(p: FilletProfile) -> BlendKind {
        match p {
            FilletProfile::Chamfer => BlendKind::VariableChamfer,
            FilletProfile::Distances(_) => BlendKind::TwoDistanceFillet,
            _ => BlendKind::VariableFillet,
        }
    }

    fn noun(self) -> &'static str {
        match self {
            BlendKind::VariableChamfer => "a variable chamfer",
            BlendKind::TwoDistanceFillet => "a two-distance fillet",
            BlendKind::VariableFillet => "a variable fillet",
        }
    }

    fn straight_only(self) -> &'static str {
        match self {
            BlendKind::VariableChamfer => "only straight edges are chamfered with a distance that changes along the edge",
            BlendKind::TwoDistanceFillet => "only straight edges take a round with two distances",
            BlendKind::VariableFillet => "only straight edges take a radius that changes along the edge",
        }
    }

    fn curved_hint(self) -> &'static str {
        match self {
            BlendKind::VariableChamfer => "chamferType \"variable\" needs a straight edge between two planar faces; only straight and circular edges are chamfered, and a circular one with an equal, distances or angle chamfer",
            BlendKind::TwoDistanceFillet => "a two-distance fillet needs a straight edge between two planar faces; use a constant radius or a conic fillet on a curved edge",
            BlendKind::VariableFillet => "filletType \"variable\" needs a straight edge between two planar faces; use a constant radius on a curved edge or face",
        }
    }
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
    // (the variable chamfer, the variable fillet and the two-distance fillet share this builder: each refusal names the
    // feature it was asked for)
    let what = BlendKind::of(v.profile);
    if !matches!(ed.curve, Curve::Line { .. }) {
        return Err(unsupported_var(&format!("{} on this {} edge is not supported: {}", what.noun(), ed.curve.kind(), what.straight_only()), what.curved_hint()));
    }
    let faces: [FaceId; 2] = [b.find_face(fa).ok_or_else(|| BlendError::code("missingEdge"))?, b.find_face(fb).ok_or_else(|| BlendError::code("missingEdge"))?];
    if faces.iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. })) {
        return Err(unsupported_var(&format!("{} on this edge is not supported: one of its faces is not planar", what.noun()), what.curved_hint()));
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
        return Err(unsupported_var(&format!("{} on this edge is not supported: its two faces are parallel", what.noun()), "the two faces of the edge must meet at an angle"));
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
    // A variable fillet (not the chamfer or the two-distance fillet that share this builder) is checked independently
    // wherever it is built (`strict`): the contact lines are followed along the whole edge, not only at the law's
    // stations (a face that narrows between two stations), and the built volume is compared with the section integral
    // cut down to the ends and corners (`section_check`); where that reference cannot describe the input, the fillet is
    // refused instead of being returned unchecked.
    let strict = what == BlendKind::VariableFillet;
    if strict {
        strip_check(b, e, &faces, near, dir, len, (s_near.max(0.0), len - s_far.max(0.0)), law, &|t| contacts(t).ok().map(|(p, ta, tb, _)| (p, ta, tb)), &name.id(), &rad_at)?;
    }
    let station_checks: Vec<f64> = law.stations.iter().map(|x| x.0 * len).collect();
    let mut checks: Vec<(f64, bool)> = station_checks.iter().map(|&t| (t, false)).collect();
    if strict {
        // between the stations: the loft's own stations and an even spread, on the part of the edge that is rounded
        let (lo, hi) = (s_near.max(0.0), len - s_far.max(0.0));
        let mut more: Vec<f64> = graded_stations(law, len, 0.0, 0.0);
        more.extend((1..64).map(|i| len * i as f64 / 64.0));
        checks.extend(more.into_iter().filter(|t| *t > lo && *t < hi && !station_checks.iter().any(|x| (x - t).abs() < 1e-9 * (1.0 + len))).map(|t| (t, true)));
    }
    for (t, between) in checks {
        let (_, ta, tb, rr) = contacts(t)?;
        let reach = (0.5 * len).min(2.0 * rr);
        // (at an end, and between the stations within the reach of an end, where an end face not square to the edge puts
        // the contact point a little past the face's end)
        let toward = if t <= 0.0 || (between && t < reach) {
            dir
        } else if t >= len || (between && t > len - reach) {
            -dir
        } else {
            Vec3::ZERO
        };
        for (f, q) in [(faces[0], ta), (faces[1], tb)] {
            let on = |k: usize| point_in_face(b, f, q + toward * (reach * k as f64 / 32.0), tol) != Where::Out;
            if !on(0) && (toward == Vec3::ZERO || !(1..=32).any(on)) {
                if !between {
                    return Err(BlendError::code("blendTooLarge"));
                }
                return Err(BlendError {
                    detail: Some(format!(
                        "{}: the round of size {:.6} at {:.1}% of the edge ({:.4}, {:.4}, {:.4}) reaches past the face {}: the face is narrower there than the round",
                        name.id(),
                        rad_at(t),
                        100.0 * t / len,
                        q.x,
                        q.y,
                        q.z,
                        b.face_id_str(f)
                    )),
                    ..BlendError::code("blendTooLarge")
                });
            }
        }
    }
    // a law that is not the two-station cone is lofted through graded stations, and the loft's rails follow it only where
    // the size changes gently: a 3 mm rise over 0.044 mm of a 40 mm edge was built 4e-4 of the round off its law, all of
    // it within 0.1 mm of that stretch. Refused by name where the size changes faster than MAX_LAW_SLOPE.
    if strict && !law.is_two_linear() {
        if let Some((s0, s1, r0, r1, slope)) = steepest_stretch(law, len) {
            if slope > MAX_LAW_SLOPE {
                let run = (s1 - s0) * len;
                return Err(unsupported_var(
                    &format!(
                        "{}: the radius law changes too steeply between {:.2}% and {:.2}% of the edge: from {r0} to {r1} over {run:.4} mm, up to {slope:.3} mm of radius per mm of edge, where the round follows its law only up to {MAX_LAW_SLOPE} mm per mm",
                        name.id(),
                        100.0 * s0,
                        100.0 * s1,
                    ),
                    &format!("move those radius points apart (at least {:.4} mm of edge for this change) or bring their radii closer together", run * slope / MAX_LAW_SLOPE),
                ));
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
    let (v_near, v_far) = if near_is_v0 { (ed.v0, ed.v1) } else { (ed.v1, ed.v0) };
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
    // A variable fillet's check integrates the sections past each end out to where the end plane has cut all of the
    // section (`end_reach`, from the end face and the section alone); the tool must run on at least that far. A face that
    // leans far from square to the edge puts that reach well past the run-on above (3 tan(a) r for a box end leaning a;
    // a tool that stopped short of it left a notch standing in front of the face, and a check over the tool's own extent
    // agreed with it). Where the law's run-on cannot reach so far (a size that falls toward the end), refused by name.
    let mut ref_ext = [0.0f64; 2];
    if strict {
        let planes = end_planes(b, &faces, [(v_near, -dir), (v_far, dir)], &name.id())?;
        let sec = |t: f64| contacts(t).ok().map(|(p, ta, tb, _)| (p, ta, tb));
        for (i, &(vx, n, c)) in planes.iter().enumerate() {
            let (t_end, sgn, out) = if i == 0 { (0.0, -1.0, -dir) } else { (len, 1.0, dir) };
            let offset = if i == 0 { s_near } else { s_far };
            if offset > 0.0 {
                ref_ext[i] = -offset;
                continue;
            }
            if !convex {
                // (a concave tool stops at the vertex, on an end face square to the edge: see `reference_halves`)
                continue;
            }
            let p = b.vertex(vx).p;
            let at = format!("({:.4}, {:.4}, {:.4})", p.x, p.y, p.z);
            let Some(u) = end_reach(&sec, p, n, c, t_end, sgn, out) else {
                return Err(unsupported_var(
                    &format!("{}: past the end of the edge at {at} the round grows faster than the end face leans away from it: no run-on past the edge is long enough to leave the end face", name.id()),
                    LEANING_END_HINT,
                ));
            };
            ref_ext[i] = u;
            let m = if i == 0 { &mut m0 } else { &mut m1 };
            let want = u + 0.05 * rmax;
            if u > 1e-9 * (1.0 + len) && *m < want {
                let (r_end, g) = if i == 0 { (law.near(), law.outward_slope(true) / len) } else { (law.far(), law.outward_slope(false) / len) };
                let cap = if g < 0.0 { 0.5 * r_end / -g } else { f64::INFINITY };
                if want > cap {
                    let deg = c.abs().clamp(-1.0, 1.0).acos().to_degrees();
                    return Err(unsupported_var(
                        &format!(
                            "{}: the face at the end of the edge at {at} leans {deg:.2} degrees from square to it: the round would have to run on {u:.4} mm past the edge to leave the end face, but its size, falling toward that end, gives out after {cap:.4} mm",
                            name.id()
                        ),
                        LEANING_END_HINT,
                    ));
                }
                *m = want;
            }
        }
    }
    // The two-distance fillet (a constant section, not checked like the variable fillet) needs the same run-on at an end
    // face that leans away from the edge: stopped `rmax + 1` past the vertex, it left a notch in front of a face leaning
    // far from square (82.26 removed against 84.60 at 80 degrees, 3/3). Where the end is one plane leaning away (c > 0),
    // the tool runs on until that plane has cut its whole section (`end_reach`) and is cut by the plane itself, as the
    // constant round is: run on alone, it would carve whatever of the body lies beyond the plane (a step past a short end
    // face). Each end is judged alone; other ends keep the plain run-on.
    if what == BlendKind::TwoDistanceFillet && convex {
        let sec = |t: f64| contacts(t).ok().map(|(p, ta, tb, _)| (p, ta, tb));
        for (i, (vx, out)) in [(v_near, -dir), (v_far, dir)].into_iter().enumerate() {
            let (t_end, sgn, offset) = if i == 0 { (0.0, -1.0, s_near) } else { (len, 1.0, s_far) };
            let Ok((n, c)) = end_plane(b, &faces, vx, out, &name.id()) else { continue };
            // (a square end keeps the plain run-on: there is nothing to cut)
            if offset > 0.0 || c <= 0.0 || n.cross(out).len() <= 1e-9 {
                continue;
            }
            let p = b.vertex(vx).p;
            let Some(u) = end_reach(&sec, p, n, c, t_end, sgn, out) else {
                let at = format!("({:.4}, {:.4}, {:.4})", p.x, p.y, p.z);
                return Err(unsupported_var(
                    &format!("{}: past the end of the edge at {at} the round does not leave the end face: no run-on past the edge is long enough", name.id()),
                    LEANING_END_HINT,
                ));
            };
            end_clips.push((p, -n));
            let m = if i == 0 { &mut m0 } else { &mut m1 };
            *m = m.max(u + 0.05 * rmax);
        }
    }
    if s_near > 0.0 {
        m0 = -s_near;
    }
    if s_far > 0.0 {
        m1 = -s_far;
    }
    // where the independent check's sections run and what cuts them (refused here, before any building, when it cannot
    // describe the input)
    let reference: Option<Vec<Half>> = if strict { Some(reference_halves(b, &faces, [(v_near, -dir), (v_far, dir)], convex, mitres, &end_clips, &name.id())?) } else { None };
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
        let raw = e.detail.clone().unwrap_or_else(super::build::last_fail);
        if e.code == "blendFailed" && (e.detail.is_none() || raw.starts_with("check:")) {
            // (the boolean's own diagnosis, `check: [OpenEdge(..)]`, is for the debug log, not for the user)
            super::diag::dbg(&format!("{}: {raw}", name.id()));
            BlendError {
                detail: Some(format!("{}: the round's tool did not join the body into a closed solid (the radius law changes too sharply for the tool, or the round meets other edges of the body)", name.id())),
                params: vec![("hint".into(), "let the radius change more gently along the edge (radius points further apart, end sizes closer together), or fillet this edge before the features it meets".into())],
                ..BlendError::code("blendFailed")
            }
        } else {
            e
        }
    })?;
    if let Some(halves) = reference {
        // the independent volume check of a variable fillet: the section integral of the law from where the tool starts
        // to where it ends, each section cut down to the body's end planes, the mitre planes of a corner and the planes
        // that end the round on an oblique face
        // (exact: the ruled cone of a circular or chord section; the conic and curvature sections, whose lofted rails were
        // never checked before, take the band of the graded laws)
        let exact = law.is_two_linear() && matches!(v.profile, FilletProfile::Circular | FilletProfile::Chord);
        let poly = |t: f64, n: usize| -> Option<Vec<Vec3>> {
            let (p, ta, tb, rr) = contacts(t).ok()?;
            let mut pts = vec![p, ta];
            match v.profile {
                FilletProfile::Chamfer => {}
                FilletProfile::Circular | FilletProfile::Chord => {
                    // the arc about its centre, from the first contact to the second (the shorter way)
                    let cc = p + (n1 + n2) * (s * rr / (1.0 + c12));
                    let (a, w) = (ta - cc, tb - cc);
                    let e1 = a.normalize();
                    let e2 = (w - e1 * w.dot(e1)).normalize();
                    let th = w.dot(e2).atan2(w.dot(e1));
                    pts.extend((1..n).map(|i| {
                        let x = th * i as f64 / n as f64;
                        cc + (e1 * x.cos() + e2 * x.sin()) * a.len()
                    }));
                }
                _ => {
                    // (the conic, curvature and two-distance sections: the builder's own plane curve, sampled)
                    let fr = Frame::from_normal(p, dir);
                    let uv = |q: Vec3| {
                        let w = fr.world_to_uv(q);
                        Vec2::new(w.x, w.y)
                    };
                    let (cp, t1, t2) = (uv(p), uv(ta), uv(tb));
                    let seg = match v.profile {
                        FilletProfile::Conic(_) => super::g2::conic_segment(rho_at(t.clamp(0.0, len)), t1, cp, t2)?,
                        FilletProfile::Curvature(sh) => super::g2::g2_segment(rad_at(t), sh, phi, t1, cp, t2)?,
                        _ => {
                            let w = (0.5 * leg1.dot(leg2).clamp(-1.0, 1.0).acos()).sin();
                            super::g2::conic_segment(w / (1.0 + w), t1, cp, t2)?
                        }
                    };
                    let mut q: Vec<Vec3> = (1..n)
                        .map(|i| {
                            let w = seg.curve.eval(seg.t0 + (seg.t1 - seg.t0) * i as f64 / n as f64);
                            fr.o + fr.x * w.x + fr.y * w.y
                        })
                        .collect();
                    if q.first().is_some_and(|x| x.dist(tb) < x.dist(ta)) {
                        q.reverse();
                    }
                    pts.extend(q);
                }
            }
            pts.push(tb);
            Some(pts)
        };
        let area = |t: f64| -> f64 {
            let Some(tri) = poly(t, 1) else { return f64::NAN };
            // the section lies in the triangle of its corner and contacts: wholly on the kept side of every plane, it is the
            // law's own section (closed form where there is one)
            let scale = 1e-12 * (1.0 + tri[0].dist(tri[1]) + tri[0].dist(tri[2]));
            if halves.iter().all(|&(o, n)| tri.iter().all(|q| (*q - o).dot(n) >= -scale)) {
                if let Some(a) = section_area(v.profile, rad_at(t), phi) {
                    return a;
                }
            }
            if halves.iter().any(|&(o, n)| tri.iter().all(|q| (*q - o).dot(n) <= scale)) {
                return 0.0;
            }
            let cut = |n: usize| poly(t, n).map_or(f64::NAN, |pts| clipped_area(&pts, &halves, dir));
            // (polygons of 256 and 512 sides along the curve; their error falls as 1 / n^2)
            (4.0 * cut(512) - cut(256)) / 3.0
        };
        // (from where the round starts to where the end planes have cut all of its section, or the offsets: `ref_ext`, not
        // the tool's own run-on)
        let (a0, a1) = (-ref_ext[0], len + ref_ext[1]);
        let mut breaks: Vec<f64> = vec![a0, a1];
        breaks.extend(law.breaks().into_iter().map(|x| x * len).filter(|t| *t > a0 && *t < a1));
        // where a corner or contact of the section crosses a cutting plane, the area has a kink, often over a stretch far
        // shorter than the panels' node spacing (the foot of a drafted edge on a plate): those places are found on a fine
        // scan and bisected, and become panel ends, so no clipped stretch falls between the quadrature nodes
        let sides = |t: f64| -> Vec<bool> {
            let Some(tri) = poly(t, 1) else { return vec![] };
            halves.iter().flat_map(|&(o, n)| tri.iter().map(move |q| (*q - o).dot(n) >= 0.0).collect::<Vec<_>>()).collect()
        };
        let scan = 2048;
        let mut prev = (a0, sides(a0));
        for i in 1..=scan {
            let t = a0 + (a1 - a0) * i as f64 / scan as f64;
            let cur = sides(t);
            if cur != prev.1 {
                let (mut lo, mut hi) = (prev.0, t);
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if sides(mid) == prev.1 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                breaks.push(0.5 * (lo + hi));
            }
            prev = (t, cur);
        }
        let change = integrate_panels(&area, &mut breaks, 1e-7 * rmax * rmax * (a1 - a0).max(1.0), 4000);
        section_check(cur, &out, &name.id(), change, convex, exact, law)?;
    } else {
        // the two-distance fillet: the independent volume check where every section across the edge is the law's own (no
        // mitre, no offset, ends square to the edge)
        let square_ends = [ed.v0, ed.v1].iter().all(|&vx| {
            let out_dir = if (vx == ed.v0) == near_is_v0 { -dir } else { dir };
            end_face_square(b, vx, &faces, out_dir)
        });
        if s_near <= 0.0 && s_far <= 0.0 && mitres.is_empty() && end_clips.is_empty() && square_ends {
            section_volume_check(cur, &out, &name.id(), len, phi, convex, v.profile, law)?;
        }
    }
    Ok(out)
}

/// The kept side of a plane: the points `x` with `(x - o) . n >= 0`.
type Half = (Vec3, Vec3);

/// The strip each face of the edge gives up to the round (between the edge and the contact line, over the rounded part
/// `[lo, hi]` of the edge) must hold no boundary of that face: an edge of the face inside it (a slot or hole that crosses
/// the contact line, a step, a face that narrows) means the face is narrower there than the round (`blendTooLarge`, naming
/// where). The face's edges are tested exactly, not at sample points along the round: in the face's plane, with `u`
/// along the edge and `w` across it, a line edge is clipped to the strip's `u` range and `w > 0`, and the contact
/// distance less `w` is checked at the clipped ends, at the law's stations between them (where it is linear between them:
/// a linear law, exact) and at 64 points between (the smooth law's cubics). A curved edge is taken as the polyline of
/// 1024 points along it. The edges at the two ends of the blended edge belong to the end faces, which the check's end
/// planes take care of.
#[allow(clippy::too_many_arguments)]
fn strip_check(
    b: &Body,
    e: ck_topo::body::EdgeId,
    faces: &[FaceId; 2],
    near: Vec3,
    dir: Vec3,
    len: f64,
    (lo, hi): (f64, f64),
    law: &SizeLaw,
    contacts: &dyn Fn(f64) -> Option<(Vec3, Vec3, Vec3)>,
    blend: &str,
    rad_at: &dyn Fn(f64) -> f64,
) -> Result<(), BlendError> {
    let ed = b.edge(e);
    let eps = 1e-7 * (1.0 + len + law.range().1);
    let Some((pm, ta, tb)) = contacts(0.5 * (lo + hi)) else { return Err(BlendError::code("blendFailed")) };
    let breaks: Vec<f64> = law.breaks().iter().map(|x| x * len).collect();
    for (fi, &f) in faces.iter().enumerate() {
        let side = if fi == 0 { ta - pm } else { tb - pm }.normalize();
        let width = |u: f64| contacts(u).map_or(f64::NAN, |(p, a, c)| if fi == 0 { (a - p).dot(side) } else { (c - p).dot(side) });
        let uw = |q: Vec3| ((q - near).dot(dir), (q - near).dot(side));
        for x in b.face_edges(f) {
            let ex = b.edge(x);
            if x == e || [ex.v0, ex.v1].iter().any(|&v| v == ed.v0 || v == ed.v1) {
                continue;
            }
            let pts: Vec<Vec3> = if matches!(ex.curve, Curve::Line { .. }) {
                vec![b.vertex(ex.v0).p, b.vertex(ex.v1).p]
            } else {
                (0..=1024).map(|i| ex.curve.eval(ex.t0 + (ex.t1 - ex.t0) * i as f64 / 1024.0)).collect()
            };
            for w in pts.windows(2) {
                let (a, c) = (uw(w[0]), uw(w[1]));
                // (Liang-Barsky: the part of the segment with lo < u < hi and w > 0, by eps)
                let (mut l0, mut l1) = (0.0f64, 1.0f64);
                let mut keep = true;
                for (p, q) in [(-(c.0 - a.0), a.0 - (lo + eps)), (c.0 - a.0, (hi - eps) - a.0), (-(c.1 - a.1), a.1 - eps)] {
                    if p == 0.0 {
                        if q < 0.0 {
                            keep = false;
                        }
                    } else {
                        let r = q / p;
                        if p < 0.0 {
                            l0 = l0.max(r);
                        } else {
                            l1 = l1.min(r);
                        }
                    }
                }
                if !keep || l0 > l1 {
                    continue;
                }
                let at = |l: f64| (a.0 + (c.0 - a.0) * l, a.1 + (c.1 - a.1) * l);
                let mut ls: Vec<f64> = (0..=64).map(|i| l0 + (l1 - l0) * i as f64 / 64.0).collect();
                if (c.0 - a.0).abs() > 1e-300 {
                    ls.extend(breaks.iter().map(|u| (u - a.0) / (c.0 - a.0)).filter(|l| *l > l0 && *l < l1));
                }
                for l in ls {
                    let (u, wv) = at(l);
                    let d = width(u);
                    if wv < d - eps {
                        let q = w[0] + (w[1] - w[0]) * l;
                        return Err(BlendError {
                            detail: Some(format!(
                                "{blend}: the round of size {:.6} at {:.1}% of the edge reaches past the face {}: an edge of that face comes within {wv:.6} mm of the blended edge at ({:.4}, {:.4}, {:.4}), where the round needs {d:.6} mm: the face is narrower there than the round",
                                rad_at(u),
                                100.0 * u / len,
                                b.face_id_str(f),
                                q.x,
                                q.y,
                                q.z
                            )),
                            ..BlendError::code("blendTooLarge")
                        });
                    }
                }
            }
        }
    }
    Ok(())
}

/// Two variable rounds that meet at the vertex `vx` end on the mitre plane through it (normal `m`, the difference of the
/// edges' directions away from the vertex). Their sections meet there without a step only when the corner is its own
/// mirror image in that plane: the plane swaps the two edges and maps the face they share to itself, and it must swap
/// their other faces too (equal angles between the faces of each edge, placed alike). Two rounds of one size at a box
/// corner, or at an acute or obtuse corner of vertical walls, then meet in the intersection of their surfaces, which lies
/// in that plane. Elsewhere (a 90 degree edge meeting a 104 degree one on a wedge) the two sections differ on the plane
/// and the mitre leaves a step, which the check (cut at the same plane) cannot see: refused by name.
/// (A law that differs on the two edges near the vertex also meets in a mitre with a step: the convention of the
/// variable corner, reported as `cornerNotTangent`, against which the blend corpus holds OCCT's patch to 5e-4.)
fn mirror_corner(b: &Body, ek: ck_topo::body::EdgeId, ej: ck_topo::body::EdgeId, vx: ck_topo::body::VertexId, m: Vec3, blend: &str) -> Result<(), BlendError> {
    let (fk, fj) = (b.edge_faces(ek), b.edge_faces(ej));
    let shared: Vec<FaceId> = fk.iter().copied().filter(|f| fj.contains(f)).collect();
    let p = b.vertex(vx).p;
    let at = format!("({:.4}, {:.4}, {:.4})", p.x, p.y, p.z);
    if fk.len() != 2 || fj.len() != 2 || shared.len() != 1 {
        return Err(unchecked(blend, format!("two picked edges meet at the corner {at} without sharing one face")));
    }
    let (gk, gj) = (fk.iter().copied().find(|f| *f != shared[0]).unwrap(), fj.iter().copied().find(|f| *f != shared[0]).unwrap());
    if [shared[0], gk, gj].iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. })) {
        // (a curved face: the edge is refused by name when it is built)
        return Ok(());
    }
    let (ns, nk, nj) = (b.planar_normal(shared[0]).normalize(), b.planar_normal(gk).normalize(), b.planar_normal(gj).normalize());
    let mirror = |x: Vec3| x - m * (2.0 * x.dot(m));
    if (mirror(nk) - nj).len() > 1e-9 || (mirror(ns) - ns).len() > 1e-9 {
        let angle = |a: Vec3| 180.0 - a.dot(ns).clamp(-1.0, 1.0).acos().to_degrees();
        return Err(unchecked(
            blend,
            format!(
                "two rounds meet at the corner {at} between faces at different angles ({:.2} and {:.2} degrees) or not placed alike about the plane between the edges: their sections differ there and the mitre would leave a step",
                angle(nk),
                angle(nj)
            ),
        ));
    }
    Ok(())
}

/// The steepest a law that is not the two-station cone may change: mm of size per mm of edge. The graded loft follows
/// the ordinary laws to 1.4e-5 of their change (a linear kink of slope 0.1) and less; three laws just past the radius
/// points' 0.001 spacing, slopes 45 to 114, were built 1.1e-4 to 4.1e-4 of the round off the law.
const MAX_LAW_SLOPE: f64 = 1.0;

/// The stretch between two stations of `law` where its size changes fastest along an edge of length `len`:
/// `(s0, s1, size at s0, size at s1, the largest |d size / d length| on it)` (the smooth law sampled, 64 steps a stretch).
fn steepest_stretch(law: &SizeLaw, len: f64) -> Option<(f64, f64, f64, f64, f64)> {
    let mut best: Option<(f64, f64, f64, f64, f64)> = None;
    for w in law.stations.windows(2) {
        let (a, b) = (w[0], w[1]);
        let steps = if law.law == RadiusLaw::Linear { 1 } else { 64 };
        let mut slope = 0.0f64;
        for k in 0..steps {
            let (u0, u1) = (a.0 + (b.0 - a.0) * k as f64 / steps as f64, a.0 + (b.0 - a.0) * (k + 1) as f64 / steps as f64);
            slope = slope.max((law.at(u1) - law.at(u0)).abs() / ((u1 - u0) * len));
        }
        if slope.is_finite() && !best.is_some_and(|x| slope <= x.4) {
            best = Some((a.0, b.0, a.1, b.1, slope));
        }
    }
    best
}

/// The action for a round that cannot be run out through a steeply leaning end face.
const LEANING_END_HINT: &str = "fillet the edge before making the slanted end face, or make that face less oblique";

/// A variable fillet whose result the independent check cannot judge here (`blendUnsupported`, with the reason).
fn unchecked(blend: &str, why: String) -> BlendError {
    unsupported_var(
        &format!("{blend}: the variable fillet's result cannot be checked independently here: {why}"),
        "use a constant radius on this edge, or fillet the edges that meet at this corner in separate features",
    )
}

/// The planes that bound the sections of a variable round, for its independent check: the mitre planes of a corner and
/// the planes that end a convex round on an oblique end face (the tool keeps their positive side), and at each end of
/// the edge where the body ends (a convex edge whose one other face there leans away from the edge, a box's end face),
/// that face's plane (the material behind it). The round's sections run from where the tool starts to where it ends
/// (the margins, the flush ends and the offsets), so these planes are what cuts them. Refused (`blendUnsupported`,
/// "cannot be checked independently") where the reference does not describe the body: an end with more than one other
/// face or a curved one (an earlier round, a hole wall), an end face along the edge, a concave round whose end face is
/// not square to the edge (its tool stops square and would overhang or fall short), and a concave round that meets
/// another picked edge (concave tools are not mitred; they overlap).
fn reference_halves(b: &Body, faces: &[FaceId; 2], ends: [(ck_topo::body::VertexId, Vec3); 2], convex: bool, mitres: &[(Vec3, Vec3)], end_clips: &[(Vec3, Vec3)], blend: &str) -> Result<Vec<Half>, BlendError> {
    let mut halves: Vec<Half> = vec![];
    if convex {
        halves.extend(mitres.iter().chain(end_clips).copied());
    } else if !mitres.is_empty() {
        return Err(unchecked(blend, "a concave round meets another picked edge at a vertex, where the two rounds overlap".into()));
    }
    for (vx, n, c) in end_planes(b, faces, ends, blend)? {
        let p = b.vertex(vx).p;
        if convex {
            // the body ends at this face: the material is behind it (a face leaning toward the edge instead ends the tool:
            // flush, or by its plane in `end_clips`)
            if c > 0.0 {
                halves.push((p, -n));
            }
        } else if c.abs() < 1.0 - 1e-12 {
            // (a concave tool stops square to the edge: on an end face square to it, facing out along the edge (the top of
            // an L bracket, c = 1) or back into the edge (a pocket's side wall under its ceiling edge, c = -1), and nowhere else)
            let at = format!("({:.4}, {:.4}, {:.4})", p.x, p.y, p.z);
            return Err(unchecked(blend, format!("a concave round ends at {at} on a face that is not square to the edge")));
        }
    }
    Ok(halves)
}

/// The face that ends the blended edge at each of its two ends (`ends`: the vertex and the direction out of the edge
/// there): the vertex, the face's outward unit normal `n` and `c = n . out`. Refused ("cannot be checked
/// independently") where that is not one plane across the edge: an end with more than one other face or a curved one
/// (an earlier round, a hole wall), an end face along the edge.
fn end_planes(b: &Body, faces: &[FaceId; 2], ends: [(ck_topo::body::VertexId, Vec3); 2], blend: &str) -> Result<Vec<(ck_topo::body::VertexId, Vec3, f64)>, BlendError> {
    ends.into_iter().map(|(vx, out)| end_plane(b, faces, vx, out, blend).map(|(n, c)| (vx, n, c))).collect()
}

/// `end_planes` at one end: the face's outward unit normal and `n . out`.
fn end_plane(b: &Body, faces: &[FaceId; 2], vx: ck_topo::body::VertexId, out: Vec3, blend: &str) -> Result<(Vec3, f64), BlendError> {
    let p = b.vertex(vx).p;
    let mut others: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == vx || b.edge(x).v1 == vx) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !others.contains(&f) {
                others.push(f);
            }
        }
    }
    let at = format!("({:.4}, {:.4}, {:.4})", p.x, p.y, p.z);
    if others.len() != 1 {
        return Err(unchecked(blend, format!("the end of the edge at {at} meets {} other faces", others.len())));
    }
    if !matches!(b.face(others[0]).surface, Surface::Plane { .. }) {
        return Err(unchecked(blend, format!("the end of the edge at {at} is on a curved face")));
    }
    let n = b.planar_normal(others[0]).normalize();
    let c = n.dot(out);
    if c.abs() <= 1e-9 {
        return Err(unchecked(blend, format!("the face at the end of the edge at {at} runs along the edge")));
    }
    Ok((n, c))
}

/// How far past an end of the edge (`t_end`, 0 or the edge's length; `out` the direction out of the edge there) the
/// round's section must run before the end plane (through `v`, outward normal `n`, `c = n . out`) has cut all of it:
/// the smallest `u >= 0` at which the corner and both contacts of the section at `t_end + u` along `out` lie on the far
/// side of that plane (behind a face the body ends at, c > 0; inside the material a face leaning toward the edge bounds,
/// c < 0). Found from the end face and the section alone, not from the tool's run-on, so that the independent check
/// integrates the sections out to where the end plane takes them, wherever the tool stops. The size past the end follows
/// the law's own extrapolation; `None` when the sections grow out of the plane faster than it leans away from them.
fn end_reach(contacts: &dyn Fn(f64) -> Option<(Vec3, Vec3, Vec3)>, v: Vec3, n: Vec3, c: f64, t_end: f64, sgn: f64, out: Vec3) -> Option<f64> {
    // the far side: (q - v) . h <= 0, with h the kept side's normal; (p - v) . h = u (out . h) = -u |c|
    let h = if c > 0.0 { -n } else { n };
    let k = -out.dot(h);
    if !(k > 0.0) {
        return None;
    }
    let need = |u: f64| -> Option<f64> {
        let (p, ta, tb) = contacts(t_end + sgn * u)?;
        let off = (p - v).dot(h) + u * k;
        Some([ta - p, tb - p].iter().map(|w| (w.dot(h) + off) / k).fold(0.0, f64::max))
    };
    let mut u = need(0.0)?;
    for _ in 0..200 {
        let next = need(u)?;
        if next <= u * (1.0 + 1e-12) + 1e-12 {
            return Some(u);
        }
        u = next;
    }
    None
}

/// Area of the plane polygon `pts` (normal `axis`) cut down to the kept side of each of `halves`.
fn clipped_area(pts: &[Vec3], halves: &[Half], axis: Vec3) -> f64 {
    let mut poly: Vec<Vec3> = pts.to_vec();
    for &(o, n) in halves {
        let f = |q: Vec3| (q - o).dot(n);
        let mut next: Vec<Vec3> = Vec::with_capacity(poly.len() + 2);
        for i in 0..poly.len() {
            let (a, c) = (poly[i], poly[(i + 1) % poly.len()]);
            let (fa, fc) = (f(a), f(c));
            if fa >= 0.0 {
                next.push(a);
            }
            if (fa >= 0.0) != (fc >= 0.0) {
                next.push(a + (c - a) * (fa / (fa - fc)));
            }
        }
        poly = next;
        if poly.len() < 3 {
            return 0.0;
        }
    }
    let o = poly[0];
    let mut a = 0.0;
    for i in 1..poly.len() - 1 {
        a += (poly[i] - o).cross(poly[i + 1] - o).dot(axis);
    }
    0.5 * a.abs()
}

/// The integral of `f` over the panels between consecutive `breaks` (sorted here), each by 8-point Gauss-Legendre halved
/// until the halves agree with the whole to `tol` (scaled to the panel's share): exact at once for the closed-form
/// sections of a law between its stations, and it narrows in on the kinks where a cutting plane crosses the sections.
/// At most `budget` halvings in all (a sampled integrand's own noise must not split every panel down to the depth
/// limit): past that the panels keep their halved sums.
fn integrate_panels(f: &dyn Fn(f64) -> f64, breaks: &mut Vec<f64>, tol: f64, budget: usize) -> f64 {
    fn gl(f: &dyn Fn(f64) -> f64, a: f64, b: f64) -> f64 {
        ck_topo::mass::GL.iter().map(|(x, w)| 0.5 * (b - a) * w * f(0.5 * (a + b) + 0.5 * (b - a) * x)).sum()
    }
    fn adapt(f: &dyn Fn(f64) -> f64, a: f64, b: f64, whole: f64, tol: f64, depth: u32, left: &std::cell::Cell<usize>) -> f64 {
        let m = 0.5 * (a + b);
        let (l, r) = (gl(f, a, m), gl(f, m, b));
        if !(l + r).is_finite() || (l + r - whole).abs() <= tol || depth == 0 || left.get() == 0 {
            return l + r;
        }
        left.set(left.get() - 1);
        adapt(f, a, m, l, 0.5 * tol, depth - 1, left) + adapt(f, m, b, r, 0.5 * tol, depth - 1, left)
    }
    breaks.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
    let span = (breaks[breaks.len() - 1] - breaks[0]).max(1e-300);
    let left = std::cell::Cell::new(budget);
    breaks.windows(2).map(|w| adapt(f, w[0], w[1], gl(f, w[0], w[1]), tol * (w[1] - w[0]) / span, 30, &left)).sum()
}

/// The independent volume check of a variable fillet: the built body's volume, measured on its faces (divergence
/// theorem, not taken from the tool), against the input's less (convex) or plus (concave) `change`, the section integral
/// of the law cut down to the ends and corners. A disagreement is refused (`blendFailed` with the numbers and a hint):
/// beyond 1e-7 of the volume (and 1e-4 of the change) for an `exact` construction (the two-station linear law: a ruled
/// cone, cut by planes); beyond 5e-5 of the change for the other laws, whose lofted rails follow the law to about 2e-5 of
/// its change and round the kink of a piecewise-linear law (measured: 1.4e-5 of the change at a kink, 6e-6 for a fade from
/// 0.1 to 8 and back, 1e-6 on a drafted edge; the conic and curvature sections take this band too). (The band was 5e-4,
/// 35 times that: laws that changed too steeply for the rails, 1.1e-4 to 4.1e-4 off, passed it; those are now refused
/// before building, `MAX_LAW_SLOPE`, and this band would refuse them too.)
fn section_check(cur: &Body, out: &Body, blend: &str, change: f64, convex: bool, exact: bool, law: &SizeLaw) -> Result<(), BlendError> {
    let v_in = ck_topo::mass::mass_props(cur).volume;
    let v_out = ck_topo::mass::mass_props(out).volume;
    let want = if convex { v_in - change } else { v_in + change };
    let off = v_out - want;
    let tol = if exact { (1e-7 * v_in.abs()).min(1e-4 * change).max(1e-10 * v_in.abs()) } else { (5e-5 * change).max(1e-10 * v_in.abs()) };
    super::diag::dbg(&format!("{blend}: section check: volume {v_out:.9}, reference {want:.9} (change {change:.9}), off {off:.3e}, band {tol:.3e}"));
    if change.is_finite() && off.is_finite() && off.abs() <= tol {
        return Ok(());
    }
    let (lo, hi) = law.range();
    // (a law that is one size everywhere was not built exactly for a reason other than its law: say so, not "bring the
    // end sizes closer")
    let constant = hi - lo <= 1e-9 * hi;
    let (sizes, hint) = if constant {
        (
            format!("the round of size {hi} was not built as its law gives"),
            "something along the edge that the round meets (a hole, slot or step in the faces next to it) may not be accounted for: fillet this edge before adding that feature, or use a constant-radius fillet",
        )
    } else if law.stations.len() > 2 {
        // (radius points: the rails do not follow a stretch that changes too sharply, or a sharp kink between stretches)
        (
            format!("sizes {lo} to {hi} with {} radius points were not built exactly", law.stations.len() - 2),
            "let the radius change more gently: move the radius points further apart, or bring their radii closer together",
        )
    } else {
        (
            format!("sizes {lo} to {hi} (ratio {:.4}) were not built exactly", lo / hi),
            "bring the end sizes closer together (the small one at least a tenth of the large one), or add an inner radius point between them",
        )
    };
    Err(BlendError {
        detail: Some(format!(
            "{blend}: the built round's volume {v_out:.6} mm3 is {off:.3e} mm3 ({:.2e} of the volume) off {want:.6} mm3, the volume its radius law gives (a section integral along the edge, cut at its ends and corners; change {change:.6}): {sizes}",
            off / v_in,
        )),
        params: vec![("hint".into(), hint.into())],
        ..BlendError::code("blendFailed")
    })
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

/// The material the sphere patch at a corner of three mutually square convex edges takes off, in the sector of one of
/// them (the part of the corner's cube nearer that edge than the other two: the mitre planes), its round of radius
/// `rho(a)` at distance `a` from the vertex. In local coordinates `(a, b, w)` along the three edges from the vertex
/// (`b`, `w` the distances from the edge's two faces), the cube is `[0, r]^3` and the ball the patch keeps has its
/// centre at `(r, r, r)`; the mitred rounds have left the points of the sector with `b`, `w` <= `a` that are not in the
/// corner square of side `rho` outside the circle about `(rho, rho)`. The patch takes off those of them outside the
/// ball. Integrated over `w` in closed form, then over `b` and `a` (adaptive Gauss-Legendre). With `rho = r` the three
/// sectors add up to `(2 - sqrt 2 - pi / 6) r^3` (the three-cylinder solid's octant less the ball's).
fn sphere_patch_volume(r: f64, rho: &dyn Fn(f64) -> f64) -> f64 {
    let inner = |a: f64| -> f64 {
        let rh = rho(a);
        let len_w = |b: f64| -> f64 {
            // kept by the round: w in [lo, a]
            let lo = if b < rh { (rh - (rh * rh - (rh - b) * (rh - b)).max(0.0).sqrt()).min(a) } else { 0.0 };
            let kept = a - lo;
            // inside the ball: w in [r - h, r + h]
            let g = r * r - (a - r) * (a - r) - (b - r) * (b - r);
            if g <= 0.0 {
                return kept;
            }
            let h = g.sqrt();
            let both = ((r + h).min(a) - (r - h).max(lo)).max(0.0);
            kept - both
        };
        let mut br = vec![0.0, a];
        for x in [rh, r - (r * r - (a - r) * (a - r)).max(0.0).sqrt()] {
            if x > 0.0 && x < a {
                br.push(x);
            }
        }
        integrate_panels(&len_w, &mut br, 1e-11 * r * r, 300)
    };
    let mut br = vec![0.0, r];
    integrate_panels(&inner, &mut br, 1e-10 * r * r * r, 300)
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
        let out = variable_fillet_laws(&b, &pick(4.0), std::slice::from_ref(&law), spec(FilletProfile::Circular, [1.0, 3.0]), "F3", 1e-6).expect("smooth");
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
        let out = variable_fillet_laws(&b, &pick(4.0), std::slice::from_ref(&law), spec(FilletProfile::Circular, [2.0, 2.0]), "F3", 1e-6).expect("smooth point");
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

    /// The pieces of the independent check that cut sections down: a polygon clipped by planes, the panel integral, and
    /// the corner patch's reference, which for one radius everywhere is the closed form `(2 - sqrt 2 - pi / 6) r^3`
    /// (the three-cylinder solid's octant less the ball's).
    #[test]
    fn clipped_sections_panels_and_the_corner_patch() {
        let sq = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
        assert!((clipped_area(&sq, &[], Vec3::Z) - 1.0).abs() < 1e-15);
        let half = (Vec3::new(0.25, 0.0, 0.0), Vec3::X);
        assert!((clipped_area(&sq, &[half], Vec3::Z) - 0.75).abs() < 1e-15);
        let diag = (Vec3::ZERO, Vec3::new(1.0, -1.0, 0.0).normalize());
        assert!((clipped_area(&sq, &[half, diag], Vec3::Z) - (0.5 - 0.5 * 0.25 * 0.25)).abs() < 1e-15);
        assert_eq!(clipped_area(&sq, &[(Vec3::new(2.0, 0.0, 0.0), Vec3::X)], Vec3::Z), 0.0);
        // a kinked integrand: |t - 1| on [0, 3] is 2.5
        let mut br = vec![0.0, 3.0];
        let v = integrate_panels(&|t: f64| (t - 1.0).abs(), &mut br, 1e-12, 4000);
        assert!((v - 2.5).abs() < 1e-9, "{v}");
        for r in [1.0, 3.0, 12.7] {
            let v: f64 = (0..3).map(|_| sphere_patch_volume(r, &|_| r)).sum();
            let want = (2.0 - std::f64::consts::SQRT_2 - std::f64::consts::PI / 6.0) * r * r * r;
            assert!((v - want).abs() < 1e-6 * want, "r {r}: {v} vs {want}");
        }
        // the laws reach the reference: a round that grows away from the corner and one that shrinks move the patch's
        // volume to opposite sides of the one-radius value
        let grow: f64 = sphere_patch_volume(3.0, &|a: f64| 3.0 + 0.05 * a);
        let shrink: f64 = sphere_patch_volume(3.0, &|a: f64| 3.0 - 0.05 * a);
        let same: f64 = sphere_patch_volume(3.0, &|_| 3.0);
        assert!(grow != same && shrink != same && (grow - same) * (shrink - same) < 0.0, "{grow} {same} {shrink}");
    }
}
