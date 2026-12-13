//! Printed hinges: a plate printed flat and folded along hinge lines (docs/sheet-metal.md, "Printed hinges").
//!
//! A printed-hinge sheet is a panel tree like any other (`sheet_tree.rs`: panels, the bends between them, the flat layout); its bends
//! are hinges. A hinge of target angle `a` keeps a web of thickness `h` on the face away from the inside of the fold and removes a
//! groove above it. The web bends round an inside radius `r` with its mid-surface keeping its length, so the zone (the web's flat
//! length) is `w = a (r + h / 2)`. Above the centre of that bend every panel is cut back by a V of half-angle `a / 2`, so the two V
//! faces meet flush at the target angle and stop the fold there. The fold fraction `f` scales every angle: the web is the arc of
//! angle `f a` whose mid-surface is `w` long, the panels ride on it rigidly (at `f = 0` the web is flat: the printed plate).
//!
//! Nothing here returns a body that an independent check has not confirmed: the solid's volume is compared with the analytic
//! volume (panel areas times the thickness, less the V-grooves integrated from the flat polygons, plus the webs), and the panels are
//! tested for overlap with an exact convex test (each panel split into convex pieces: triangles of its polygon, and for every
//! groove the part under the V's bottom or behind the V face).

use super::extrude::Combine;
use super::sheet::{FlatPattern, HingeGeo, HingeRow, HingeSpec, Rule, P};
use super::sheet_features::{unsupported, xform_role, Model};
use super::sheet_roles::{cyl_role, plane_role, RoleGeo};
use super::sheet_tree::{clip_half, poly_area, pts_of, Flat3, Poly, TBend, Tree};
use super::sheet_tree3d::{bend_sec, ext_opts, frame_of, hole_loop, ring_loop};
use super::Brep;
use crate::regen::FeatureError;
use ck_core::linalg::{Mat3, Vec3};
use ck_core::xform::Xform;
use ck_geom::Vec2;
use ck_json::{Json, Obj};
use ck_topo::body::Body;
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};

/// Panels of a printed-hinge sheet overlap somewhere in the fold.
pub const COLLISION: &str = "foldCollision";
/// A groove does not fit the panel (too deep for the panel, or it meets another groove or the outline).
pub const TOO_WIDE: &str = "hingeTooWide";
/// A hole or cut-out meets the web of a hinge.
pub const MEETS_CUTOUT: &str = "hingeMeetsCutout";
/// The independent check of a printed-hinge solid failed (volume against the analytic value).
pub const CHECK_FAILED: &str = "hingeCheckFailed";

/// Smallest fold fraction above 0 (below it the web would be a cylinder of a radius above a thousand times its length).
pub const MIN_FRACTION: f64 = 1e-3;
/// Overlap of two panels (mm along the separating direction) below which they only touch.
pub const CONTACT_TOL: f64 = 1e-5;

pub fn err(code: &str, detail: impl Into<String>, hint: &str) -> FeatureError {
    FeatureError::new(code).with("detail", Json::Str(detail.into())).with("hint", Json::Str(hint.into()))
}

fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}

/// The printed-hinge numbers of a model's rule.
pub fn spec_of(m: &Model) -> Option<&HingeSpec> {
    m.sheet.rule.hinge()
}

/// The geometry of hinge `b` (its target angle and radius are the bend's).
pub fn geo_of(spec: &HingeSpec, t: f64, b: &TBend) -> HingeGeo {
    let w = b.z[1] - b.z[0];
    let v_height = (t - spec.web - b.radius).max(0.0);
    let reach = if v_height > 0.0 { v_height * (b.angle * 0.5).tan() } else { 0.0 };
    HingeGeo { w, radius: b.radius, web: spec.web, v_height, reach }
}

/// The web at fold fraction `f`: (inside radius, angle). `f = 1`: the target; `f = 0`: flat (angle 0).
pub fn web_at(geo: &HingeGeo, a: f64, f: f64) -> (f64, f64) {
    if f >= 1.0 {
        return (geo.radius, a);
    }
    if f <= 0.0 {
        return (f64::INFINITY, 0.0);
    }
    let af = a * f;
    (geo.w / af - geo.web * 0.5, af)
}

/// The fold fraction of the regen (`opts.foldFraction`, default 1), refused outside `{0} u [0.001, 1]`.
pub fn fraction_of(v: Option<f64>) -> Result<f64, FeatureError> {
    let f = v.unwrap_or(1.0);
    if !(f.is_finite() && (0.0..=1.0).contains(&f)) || (f > 0.0 && f < MIN_FRACTION) {
        return Err(super::sheet_features::invalid(
            "foldFraction",
            format!("foldFraction {f} is outside 0 (the flat plate) and {MIN_FRACTION}..1 (1: the target angles)"),
            "give 0 for the printed plate, or a fraction from 0.001 to 1",
        ));
    }
    Ok(f)
}

/// The rigid motion that takes the flat far side of hinge `b` to its place at fold fraction `f`, in the frame of the parent.
pub fn hinge_xform(fl: &Flat3, t: f64, spec: &HingeSpec, b: &TBend, f: f64) -> Xform {
    let geo = geo_of(spec, t, b);
    let (r, a) = web_at(&geo, b.angle, f);
    if a <= 0.0 {
        return Xform::IDENTITY;
    }
    let sec = bend_sec(fl, t, b);
    let h = spec.web;
    let c = Vec2::new(-b.z[0], r + h);
    let (s, co) = a.sin_cos();
    let e_end = c + Vec2::new(-s, -co) * (r + h);
    let (w2, n2) = (Vec2::new(-co, s), Vec2::new(s, co));
    let zs = sec.zs();
    let dir3 = |v: Vec2| sec.xs * v.x + sec.ys * v.y;
    let p0 = sec.pt(Vec2::new(-b.z[1], 0.0), 0.0);
    let e3 = sec.pt(e_end, 0.0);
    let flat = Mat3::from_cols(dir3(Vec2::new(-1.0, 0.0)), dir3(Vec2::new(0.0, 1.0)), zs);
    let folded = Mat3::from_cols(dir3(w2), dir3(n2), zs);
    let rot = folded.mul_mat(&flat.transpose());
    Xform::new(rot, e3 - rot.mul_vec(p0))
}

/// The transform of every panel at fold fraction `f`.
pub fn xforms_at(tree: &Tree, t: f64, spec: &HingeSpec, f: f64) -> Vec<Xform> {
    fn go(tree: &Tree, t: f64, spec: &HingeSpec, f: f64, i: usize, memo: &mut Vec<Option<Xform>>) -> Xform {
        if let Some(x) = memo[i] {
            return x;
        }
        let x = match tree.panels[i].via {
            None => Xform::IDENTITY,
            Some(k) => {
                let b = &tree.bends[k];
                go(tree, t, spec, f, b.parent, memo).compose(&hinge_xform(&tree.flat, t, spec, b, f))
            }
        };
        memo[i] = Some(x);
        x
    }
    let mut memo = vec![None; tree.panels.len()];
    (0..tree.panels.len()).map(|i| go(tree, t, spec, f, i, &mut memo)).collect()
}

/// The intervals along a line (`o + nu u + d v`, `v` free) that lie inside a polygon.
fn chord_at(poly: &[P], o: P, d: P, nu: P, u: f64) -> Vec<[f64; 2]> {
    let n = poly.len();
    let mut vs = vec![];
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let (ua, ub) = (dot(sub(a, o), nu) - u, dot(sub(b, o), nu) - u);
        if (ua < 0.0) != (ub < 0.0) {
            let t = ua / (ua - ub);
            let p = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
            vs.push(dot(sub(p, o), d));
        }
    }
    vs.sort_by(|a, b| a.total_cmp(b));
    vs.chunks(2).filter(|c| c.len() == 2).map(|c| [c[0], c[1]]).collect()
}

/// The ends of the hinges of feature `id` where the panel really is. The tree measures a zone's ends on its two edges; where the
/// outline steps exactly at the hinge line (a wall narrower than the side it stands on, as in a box net) the parent edge is the
/// whole side and the zone would reach past the wall. A hinge's web is as long as the material across the zone: its ends are
/// taken just inside the zone and carried to the edges along a straight end (exact for straight and oblique outline edges).
pub fn true_extents(tree: &mut Tree, before: &Poly, id: &str) {
    let ring = pts_of(before);
    for b in tree.bends.iter_mut().filter(|b| b.feature == id) {
        let w = b.z[1] - b.z[0];
        if w <= 0.0 {
            continue;
        }
        let dl = (w * 1e-3).min(1e-4);
        let pick = |u: f64, old: [f64; 2]| -> Option<[f64; 2]> {
            chord_at(&ring, b.o, b.d, b.nu, u)
                .into_iter()
                .map(|c| (c[1].min(old[1]) - c[0].max(old[0]), c))
                .filter(|(ov, _)| *ov > 0.0)
                .max_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, c)| c)
        };
        let (Some(a), Some(c)) = (pick(b.z[0] + dl, b.v0), pick(b.z[1] - dl, b.v1)) else { continue };
        let k = dl / (w - 2.0 * dl);
        let at0 = [a[0] - (c[0] - a[0]) * k, a[1] - (c[1] - a[1]) * k];
        let at1 = [c[0] + (c[0] - a[0]) * k, c[1] + (c[1] - a[1]) * k];
        // never wider than the tree's own ends
        b.v0 = [at0[0].max(b.v0[0]), at0[1].min(b.v0[1])];
        b.v1 = [at1[0].max(b.v1[0]), at1[1].min(b.v1[1])];
    }
}

// ------------------------------------------------------------------------------------------------ sides and grooves

/// One side of a hinge: the panel it cuts into, and its distance function `s(p) = n . p - c` (0 on the hinge's zone edge, growing
/// into the panel).
#[derive(Debug, Clone)]
pub struct Side {
    pub bend: usize,
    pub panel: usize,
    pub n: P,
    pub c: f64,
    /// Along the hinge: `v(p) = d . (p - o)`.
    pub o: P,
    pub d: P,
    pub geo: HingeGeo,
    pub up: bool,
    /// Tan of half the target angle.
    pub tan: f64,
    /// The span along the hinge the groove is cut over (`v`), once planned.
    pub span: [f64; 2],
}

impl Side {
    pub fn s(&self, p: P) -> f64 {
        dot(self.n, p) - self.c
    }
    pub fn v(&self, p: P) -> f64 {
        dot(self.d, sub(p, self.o))
    }
    /// How far the groove reaches into the panel at height `zr` above the web's outer face.
    pub fn g(&self, zr: f64) -> f64 {
        ((zr - self.geo.web - self.geo.radius) * self.tan).max(0.0)
    }
}

/// The two sides of every hinge of the tree.
pub fn sides(tree: &Tree, spec: &HingeSpec, t: f64) -> Vec<Side> {
    let mut out = vec![];
    for (k, b) in tree.bends.iter().enumerate() {
        let geo = geo_of(spec, t, b);
        let tan = (b.angle * 0.5).tan();
        let on = dot(b.nu, b.o);
        // parent: s = z0 - nu.(p - o); child: s = nu.(p - o) - z1
        out.push(Side { bend: k, panel: b.parent, n: [-b.nu[0], -b.nu[1]], c: -on - b.z[0], o: b.o, d: b.d, geo, up: b.up, tan, span: b.v0 });
        out.push(Side { bend: k, panel: b.child, n: b.nu, c: on + b.z[1], o: b.o, d: b.d, geo, up: b.up, tan, span: b.v1 });
    }
    out
}

/// The part of a polygon with `lo <= s <= hi` (several pieces for a concave polygon).
fn band(poly: &Poly, sd: &Side, lo: f64, hi: f64) -> Vec<Poly> {
    clip_half(poly, sd.n, sd.c + lo, "b").iter().flat_map(|q| clip_half(q, [-sd.n[0], -sd.n[1]], -(sd.c + hi), "b")).collect()
}

/// The part of a polygon with `lo <= v <= hi`.
fn span_clip(poly: &Poly, sd: &Side, lo: f64, hi: f64) -> Vec<Poly> {
    let dd = dot(sd.d, sd.o);
    clip_half(poly, sd.d, dd + lo, "v").iter().flat_map(|q| clip_half(q, [-sd.d[0], -sd.d[1]], -(dd + hi), "v")).collect()
}

fn vrange(sd: &Side, q: &Poly) -> [f64; 2] {
    q.iter().fold([f64::MAX, f64::MIN], |a, (p, _)| [a[0].min(sd.v(*p)), a[1].max(sd.v(*p))])
}

fn ring(h: &[P]) -> Poly {
    let r: Poly = h.iter().map(|p| (*p, String::new())).collect();
    if poly_area(&r) < 0.0 {
        r.into_iter().rev().collect()
    } else {
        r
    }
}

/// Plan the grooves: every side with a V gets the span along the hinge its groove is cut over (the part of the panel in the
/// groove's band that touches the hinge, with a margin), and the checks that the groove fits the panel. Names: `P<n>`, `H<k>`
/// (the hinge's feature).
pub fn plan_grooves(tree: &Tree, spec: &HingeSpec, t: f64) -> Result<Vec<Side>, FeatureError> {
    let mut out = sides(tree, spec, t);
    let hint = "make the panel deeper than the groove, move the hinge line, or use hingeShape \"round\" (no V) or a thinner plate";
    for sd in out.iter_mut() {
        let pn = &tree.panels[sd.panel];
        let b = &tree.bends[sd.bend];
        let name = &b.feature;
        let reach = sd.geo.reach;
        // the web zone must be clear of holes (a hole across the zone was turned into a cut by the fold)
        if reach <= 0.0 {
            continue;
        }
        let depth = pn.poly.iter().map(|(p, _)| sd.s(*p)).fold(f64::MIN, f64::max);
        if depth <= reach + 1e-6 {
            return Err(err(
                TOO_WIDE,
                format!("panel P{} reaches {depth:.3} mm from hinge {name}, but its V-groove reaches {reach:.3} mm into it (the hinge is wider than the panel)", sd.panel),
                hint,
            ));
        }
        let pieces = band(&pn.poly, sd, -1e-7, reach + 1e-6);
        let on_line = |q: &Poly| {
            let n = q.len();
            (0..n).any(|i| {
                let (a, c) = (q[i].0, q[(i + 1) % n].0);
                sd.s(a).abs() < 1e-6 && sd.s(c).abs() < 1e-6 && {
                    let (va, vc) = (sd.v(a), sd.v(c));
                    va.max(vc).min(sd.span[1]) - va.min(vc).max(sd.span[0]) > 1e-6
                }
            })
        };
        let (adj, other): (Vec<&Poly>, Vec<&Poly>) = pieces.iter().partition(|q| on_line(q));
        if adj.is_empty() {
            return Err(err(CHECK_FAILED, format!("the groove of hinge {name} finds no edge of panel P{} along the hinge", sd.panel), hint));
        }
        // the groove runs as long as the hinge (the zone's extent on this side). Where the panel's edge ends at the end of the
        // hinge the tool runs on past it by a margin (no face of the tool on a face of the panel), kept clear of the rest of the
        // panel in the band
        let zone = sd.span;
        let mut seen = [f64::MAX, f64::MIN];
        for q in &adj {
            let r = vrange(sd, q);
            seen = [seen[0].min(r[0]), seen[1].max(r[1])];
        }
        let mut gap = 1.0f64;
        for q in &other {
            if poly_area(q).abs() < 1e-12 {
                continue;
            }
            let r = vrange(sd, q);
            let g = (r[0] - zone[1]).max(zone[0] - r[1]);
            if g < 1e-6 {
                return Err(err(
                    TOO_WIDE,
                    format!("the outline of panel P{} comes back within {reach:.3} mm of hinge {name} (the reach of its V-groove), where the groove would cut it", sd.panel),
                    hint,
                ));
            }
            gap = gap.min(g * 0.5);
        }
        let lo = if seen[0] >= zone[0] - 1e-9 { zone[0] - gap } else { zone[0] };
        let hi = if seen[1] <= zone[1] + 1e-9 { zone[1] + gap } else { zone[1] };
        sd.span = [lo, hi];
    }
    // two grooves of one panel that run side by side must not meet (they would cut the panel between them through at the top)
    for i in 0..out.len() {
        for j in i + 1..out.len() {
            let (a, b) = (&out[i], &out[j]);
            if a.panel != b.panel || a.geo.reach <= 0.0 || b.geo.reach <= 0.0 {
                continue;
            }
            let par = (a.n[0] * b.n[1] - a.n[1] * b.n[0]).abs() < 1e-9 && dot(a.n, b.n) < 0.0;
            if !par {
                continue;
            }
            // distance between the two lines (both measured into the panel), and whether their spans run side by side
            let p_on_b = [b.n[0] * b.c, b.n[1] * b.c];
            let width = a.s(p_on_b);
            let ends = |v: f64| a.v([b.o[0] + b.d[0] * v, b.o[1] + b.d[1] * v]);
            let (e0, e1) = (ends(b.span[0]), ends(b.span[1]));
            let overlap = a.span[1].min(e0.max(e1)) - a.span[0].max(e0.min(e1)) > 1e-6;
            if overlap && width < a.geo.reach + b.geo.reach - 1e-9 {
                return Err(err(
                    TOO_WIDE,
                    format!(
                        "panel P{} is {width:.3} mm wide between hinges {} and {}, their V-grooves need {:.3} mm",
                        a.panel,
                        tree.bends[a.bend].feature,
                        tree.bends[b.bend].feature,
                        a.geo.reach + b.geo.reach
                    ),
                    hint,
                ));
            }
        }
    }
    Ok(out)
}

/// The web zones must not meet a cut-out: a hole that reached into a zone became a cut of the tree.
pub fn check_zones(tree: &Tree) -> Result<(), FeatureError> {
    for b in &tree.bends {
        let (pieces, holes) = tree.zone_pieces(b);
        let full = poly_area(&b.zone_poly().iter().map(|p| (*p, String::new())).collect());
        let left: f64 = pieces.iter().map(|q| poly_area(&q.iter().map(|p| (*p, String::new())).collect()).abs()).sum();
        if !holes.is_empty() || (left - full.abs()).abs() > 1e-9 * full.abs().max(1.0) {
            return Err(err(
                MEETS_CUTOUT,
                format!("a hole or cut-out meets the web of hinge {} (the strip {:.3} mm wide along the hinge line)", b.feature, b.z[1] - b.z[0]),
                "keep holes and cut-outs clear of the hinge line, or move the hinge",
            ));
        }
    }
    Ok(())
}

// ------------------------------------------------------------------------------------------------ the solid

/// The panel extruded by the thickness, its grooves cut away, in the flat layout.
fn panel_body(tree: &Tree, t: f64, i: usize, sides: &[Side], id: &str) -> Result<Body, FeatureError> {
    let pn = &tree.panels[i];
    let holes: Vec<ProfileLoop> = pn.holes.iter().enumerate().map(|(k, h)| hole_loop(h, &tree.arcs, &format!("h{k}"))).collect();
    let reg = ProfileRegion { outer: ring_loop(&pn.poly), holes };
    let prof = Profile::new(frame_of(&tree.flat), vec![reg]).normalized();
    let body = ck_topo::make::extrude(id, &prof, ext_opts(&tree.flat, t)).map_err(|e| FeatureError::new(&e))?;
    let mut br = Brep::new();
    br.body = Some(body);
    for (k, sd) in sides.iter().enumerate().filter(|(_, s)| s.panel == i && s.geo.reach > 0.0) {
        let b = &tree.bends[sd.bend];
        let sec = bend_sec(&tree.flat, t, b);
        // section of the tool, in the bend's section frame (x = -u, y = height above the web's outer face)
        let top = t + 1.0;
        let y0 = sd.geo.web + sd.geo.radius;
        let gtop = (top - y0) * sd.tan;
        let parent = sd.panel == b.parent && k % 2 == 0;
        let x0 = if parent { -b.z[0] } else { -b.z[1] };
        // x grows into the parent; the groove leans away from the zone into the panel
        let into = if parent { 1.0 } else { -1.0 };
        let pts = [Vec2::new(x0, y0), Vec2::new(x0 + into * gtop, top), Vec2::new(x0 - into, top), Vec2::new(x0 - into, y0)];
        let segs: Vec<ProfileSeg> = (0..4).map(|q| ProfileSeg::line(&format!("g{q}"), pts[q], pts[(q + 1) % 4])).collect();
        let tool_prof = Profile::new(sec.frame(), vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
        // the span along the hinge: v of the side runs along b.d from b.o, as the section's extrusion does
        let tool = ck_topo::make::extrude(&format!("{id}.g{k}"), &tool_prof, sec.span(sd.span[0], sd.span[1])).map_err(|e| FeatureError::new(&e))?;
        br.combine(&tool, Combine::Cut, false)?;
    }
    br.body.ok_or_else(|| err(CHECK_FAILED, format!("panel P{i} vanished when its grooves were cut"), "check the hinges of the panel"))
}

/// The web of hinge `k` at fold fraction `f` in the frame of its parent, with its roles.
fn web_body(tree: &Tree, t: f64, spec: &HingeSpec, k: usize, f: f64, roles: &mut Vec<RoleGeo>) -> Result<Option<Body>, FeatureError> {
    let b = &tree.bends[k];
    let geo = geo_of(spec, t, b);
    let (lo, hi) = ((b.v0[0] + b.v1[0]) * 0.5, (b.v0[1] + b.v1[1]) * 0.5);
    if hi - lo < 1e-9 || geo.w < 1e-12 {
        return Ok(None);
    }
    let sec = bend_sec(&tree.flat, t, b);
    let h = spec.web;
    let bb = -b.z[0];
    let (r, a) = web_at(&geo, b.angle, f);
    let id = format!("{}.w{}", b.feature, k);
    let (na, nb) = if b.up { ("front", "back") } else { ("back", "front") };
    let bn = k + 1;
    let segs: Vec<ProfileSeg> = if a <= 0.0 {
        let p = [Vec2::new(bb, 0.0), Vec2::new(bb - geo.w, 0.0), Vec2::new(bb - geo.w, h), Vec2::new(bb, h)];
        for (name, y) in [(na, 0.0), (nb, h)] {
            let pts: Vec<Vec3> = [lo, hi].iter().flat_map(|&al| [sec.pt(Vec2::new(bb, y), al), sec.pt(Vec2::new(bb - geo.w, y), al)]).collect();
            roles.extend(plane_role(&format!("B{bn}.{name}"), &pts));
        }
        (0..4).map(|q| ProfileSeg::line(&format!("w{q}"), p[q], p[(q + 1) % 4])).collect()
    } else {
        let c = Vec2::new(bb, r + h);
        let (s, co) = a.sin_cos();
        let dir = Vec2::new(-s, -co);
        let (a_s, a_e) = (Vec2::new(bb, 0.0), c + dir * (r + h));
        let mid = Vec2::new(-(a * 0.5).sin(), -(a * 0.5).cos());
        // outer face: clockwise from the start to the end in the section frame
        let outer = ProfileSeg::arc("o", c, a_e, a_s).reversed();
        let axis_pt = sec.pt(c, 0.0);
        let pts_o: Vec<Vec3> = [lo, hi].iter().flat_map(|&al| [sec.pt(a_s, al), sec.pt(c + mid * (r + h), al), sec.pt(a_e, al)]).collect();
        roles.push(cyl_role(&format!("B{bn}.{na}"), axis_pt, sec.d3, r + h, &pts_o));
        if r > 1e-9 {
            let (b_s, b_e) = (Vec2::new(bb, h), c + dir * r);
            let pts_i: Vec<Vec3> = [lo, hi].iter().flat_map(|&al| [sec.pt(b_s, al), sec.pt(c + mid * r, al), sec.pt(b_e, al)]).collect();
            roles.push(cyl_role(&format!("B{bn}.{nb}"), axis_pt, sec.d3, r, &pts_i));
            vec![outer, ProfileSeg::line("e1", a_e, b_e), ProfileSeg::arc("i", c, b_e, b_s), ProfileSeg::line("e0", b_s, a_s)]
        } else {
            // a sharp inside corner: the web is a sector about the hinge axis
            vec![outer, ProfileSeg::line("e1", a_e, c), ProfileSeg::line("e0", c, a_s)]
        }
    };
    let prof = Profile::new(sec.frame(), vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    let body = ck_topo::make::extrude(&id, &prof, sec.span(lo, hi)).map_err(|e| FeatureError::new(&e))?;
    Ok(Some(body))
}

/// The solid pieces of a printed-hinge sheet at fold fraction `f` (every piece touches one before it), with their roles.
pub fn parts(m: &Model, tree: &Tree, spec: &HingeSpec, f: f64, roles: &mut Vec<RoleGeo>) -> Result<Vec<Body>, FeatureError> {
    let t = m.sheet.rule.thickness;
    let fl = &tree.flat;
    let sides = plan_grooves(tree, spec, t)?;
    let xfs = xforms_at(tree, t, spec, f);
    enum Item {
        Panel(usize),
        Web(usize),
    }
    fn visit(tree: &Tree, i: usize, out: &mut Vec<Item>) {
        out.push(Item::Panel(i));
        for (k, b) in tree.bends.iter().enumerate() {
            if b.parent == i {
                out.push(Item::Web(k));
                visit(tree, b.child, out);
            }
        }
    }
    let mut items = vec![];
    for (i, p) in tree.panels.iter().enumerate() {
        if p.via.is_none() {
            visit(tree, i, &mut items);
        }
    }
    let mut out = vec![];
    for it in items {
        match it {
            Item::Panel(i) => {
                let pn = &tree.panels[i];
                if pn.area() < 1e-9 {
                    continue;
                }
                let mut body = panel_body(tree, t, i, &sides, &format!("{}.p{}", m.sheet.base, i))?;
                body.transform(&xfs[i]);
                out.push(body);
                let nn = pn.poly.len();
                let world = |p: P, h: f64| xfs[i].apply_point(fl.point(p, h));
                for (name, h) in [("front", 0.0), ("back", t)] {
                    let pts: Vec<Vec3> = pn.poly.iter().map(|(p, _)| world(*p, h)).collect();
                    roles.extend(plane_role(&format!("P{i}.{name}"), &pts));
                }
                for j in 0..nn {
                    let tag = &pn.poly[j].1;
                    if Tree::is_zone_tag(tag) || tag.starts_with("ra") || tag.starts_with("rl") {
                        continue;
                    }
                    let (a, b2) = (pn.poly[j].0, pn.poly[(j + 1) % nn].0);
                    let pts = [world(a, 0.0), world(b2, 0.0), world(b2, t), world(a, t)];
                    let name = if tag == "tip" { format!("P{i}.tip") } else { format!("P{i}.side.{tag}") };
                    roles.extend(plane_role(&name, &pts));
                }
            }
            Item::Web(k) => {
                let mut sub_roles = vec![];
                if let Some(mut body) = web_body(tree, t, spec, k, f, &mut sub_roles)? {
                    let xp = xfs[tree.bends[k].parent];
                    body.transform(&xp);
                    out.push(body);
                    for r in sub_roles {
                        roles.push(xform_role(&xp, r));
                    }
                }
            }
        }
    }
    if out.is_empty() {
        return Err(unsupported("the sheet has no material", "check the sheet features"));
    }
    Ok(out)
}

// ------------------------------------------------------------------------------------------------ the independent checks

/// Area of a polygon (absolute) minus nothing; pieces summed.
fn area_sum(ps: &[Poly]) -> f64 {
    ps.iter().map(|q| poly_area(q).abs()).sum()
}

/// Area of `poly` inside every groove band of `set` at height `zr` (the bands at that height, each limited to its span).
fn clip_all(poly: &Poly, set: &[&Side], zr: &[f64]) -> f64 {
    let mut cur: Vec<Poly> = vec![poly.clone()];
    for (sd, z) in set.iter().zip(zr) {
        let g = sd.g(*z);
        if g <= 0.0 {
            return 0.0;
        }
        let mut next = vec![];
        for q in &cur {
            for b in band(q, sd, 0.0, g) {
                next.extend(span_clip(&b, sd, sd.span[0], sd.span[1]));
            }
        }
        if next.is_empty() {
            return 0.0;
        }
        cur = next;
    }
    area_sum(&cur)
}

/// Volume the grooves remove from panel `i`: the integral over the height of the area of the panel (less its holes) inside the
/// union of the groove bands, by inclusion and exclusion over the sets of its grooves; Gauss-Legendre on short steps (exact for the
/// piecewise quadratic areas but at the heights where a corner of the outline enters a band).
fn groove_volume(tree: &Tree, t: f64, i: usize, sides: &[Side]) -> f64 {
    let mine: Vec<&Side> = sides.iter().filter(|s| s.panel == i && s.geo.reach > 0.0).collect();
    if mine.is_empty() {
        return 0.0;
    }
    let pn = &tree.panels[i];
    let holes: Vec<Poly> = pn.holes.iter().map(|h| ring(h)).collect();
    let n = mine.len();
    // 6-point Gauss-Legendre
    const X: [f64; 6] = [-0.932469514203152, -0.661209386466265, -0.238619186083197, 0.238619186083197, 0.661209386466265, 0.932469514203152];
    const W: [f64; 6] = [0.171324492379170, 0.360761573048139, 0.467913934572691, 0.467913934572691, 0.360761573048139, 0.171324492379170];
    let mut total = 0.0;
    for mask in 1u32..(1u32 << n) {
        let set: Vec<&Side> = (0..n).filter(|q| mask & (1 << q) != 0).map(|q| mine[q]).collect();
        let sign = if set.len() % 2 == 1 { 1.0 } else { -1.0 };
        // the heights (from the front face) where every groove of the set is open: a valley groove opens on the back face, from
        // its V's bottom up; a mountain groove on the front face, from its V's bottom down
        let lo = set.iter().filter(|s| s.up).map(|s| s.geo.web + s.geo.radius).fold(0.0, f64::max);
        let hi = set.iter().filter(|s| !s.up).map(|s| t - s.geo.web - s.geo.radius).fold(t, f64::min);
        if lo >= hi {
            continue;
        }
        let zr = |z: f64| -> Vec<f64> { set.iter().map(|s| if s.up { z } else { t - z }).collect() };
        // quick test: the bands must meet where they are widest
        let widest: Vec<f64> = vec![t; set.len()];
        if clip_all(&pn.poly, &set, &widest) <= 0.0 {
            continue;
        }
        let steps = 64;
        let dz = (hi - lo) / steps as f64;
        let mut v = 0.0;
        for k in 0..steps {
            let m = lo + (k as f64 + 0.5) * dz;
            for q in 0..6 {
                let z = m + X[q] * dz * 0.5;
                let zs = zr(z);
                let mut a = clip_all(&pn.poly, &set, &zs);
                for h in &holes {
                    a -= clip_all(h, &set, &zs);
                }
                v += W[q] * a * dz * 0.5;
            }
        }
        total += sign * v;
    }
    total
}

/// The volume a printed-hinge sheet must have (at any fold fraction): panels by their exact outlines times the thickness, less
/// the grooves, plus the webs (zone area times the web thickness).
pub fn analytic_volume(tree: &Tree, spec: &HingeSpec, t: f64, sides: &[Side]) -> Result<f64, FeatureError> {
    let mut v = 0.0;
    for (i, pn) in tree.panels.iter().enumerate() {
        if pn.area() < 1e-9 {
            continue;
        }
        let k = sides.iter().filter(|s| s.panel == i && s.geo.reach > 0.0).count();
        if k > 12 {
            return Err(err(TOO_WIDE, format!("panel P{i} has {k} V-grooves; the check of the solid takes up to 12 on one panel"), "split the panel, or use hingeShape \"round\" for some hinges"));
        }
        let mut a = ring_loop(&pn.poly).signed_area().abs();
        for (k, h) in pn.holes.iter().enumerate() {
            a -= hole_loop(h, &tree.arcs, &format!("h{k}")).signed_area().abs();
        }
        v += a * t - groove_volume(tree, t, i, sides);
    }
    for b in &tree.bends {
        v += poly_area(&b.zone_poly().iter().map(|p| (*p, String::new())).collect()).abs() * spec.web;
    }
    Ok(v)
}

// ------------------------------------------------------------------------------------------------ collisions

/// A convex piece of a panel (the intersection of half-spaces `a . x <= b`): its corners, face normals and edge directions.
#[derive(Debug, Clone)]
struct Piece {
    verts: Vec<Vec3>,
    normals: Vec<Vec3>,
    edges: Vec<Vec3>,
}

fn solve3(p: [(Vec3, f64); 3]) -> Option<Vec3> {
    let (a, b, c) = (p[0].0, p[1].0, p[2].0);
    let det = a.dot(b.cross(c));
    if det.abs() < 1e-12 {
        return None;
    }
    Some((b.cross(c) * p[0].1 + c.cross(a) * p[1].1 + a.cross(b) * p[2].1) * (1.0 / det))
}

impl Piece {
    fn new(planes: Vec<(Vec3, f64)>) -> Option<Piece> {
        let n = planes.len();
        let mut verts: Vec<Vec3> = vec![];
        for i in 0..n {
            for j in i + 1..n {
                for k in j + 1..n {
                    if let Some(x) = solve3([planes[i], planes[j], planes[k]]) {
                        if planes.iter().all(|(a, b)| a.dot(x) <= b + 1e-9) && !verts.iter().any(|v| v.dist(x) < 1e-9) {
                            verts.push(x);
                        }
                    }
                }
            }
        }
        if verts.len() < 4 {
            return None;
        }
        let on = |q: usize| -> Vec<usize> { (0..verts.len()).filter(|&v| (planes[q].0.dot(verts[v]) - planes[q].1).abs() < 1e-7).collect() };
        let ons: Vec<Vec<usize>> = (0..n).map(on).collect();
        let active: Vec<usize> = (0..n).filter(|&q| ons[q].len() >= 3).collect();
        let normals: Vec<Vec3> = active.iter().map(|&q| planes[q].0.normalize()).collect();
        let mut edges = vec![];
        for (x, &i) in active.iter().enumerate() {
            for &j in &active[x + 1..] {
                if ons[i].iter().filter(|v| ons[j].contains(v)).count() >= 2 {
                    let e = planes[i].0.cross(planes[j].0);
                    if e.len() > 1e-12 {
                        edges.push(e.normalize());
                    }
                }
            }
        }
        Some(Piece { verts, normals, edges })
    }
    fn moved(&self, x: &Xform) -> Piece {
        Piece {
            verts: self.verts.iter().map(|v| x.apply_point(*v)).collect(),
            normals: self.normals.iter().map(|v| x.apply_vec(*v)).collect(),
            edges: self.edges.iter().map(|v| x.apply_vec(*v)).collect(),
        }
    }
}

/// Overlap depth of two convex pieces (`None`: apart or touching).
fn sat(a: &Piece, b: &Piece) -> Option<f64> {
    let mut depth = f64::MAX;
    let mut test = |ax: Vec3| -> bool {
        let l = ax.len();
        if l < 1e-9 {
            return true;
        }
        let ax = ax * (1.0 / l);
        let (mut a0, mut a1, mut b0, mut b1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
        for v in &a.verts {
            let p = ax.dot(*v);
            a0 = a0.min(p);
            a1 = a1.max(p);
        }
        for v in &b.verts {
            let p = ax.dot(*v);
            b0 = b0.min(p);
            b1 = b1.max(p);
        }
        let o = a1.min(b1) - a0.max(b0);
        depth = depth.min(o);
        o > CONTACT_TOL
    };
    for n in a.normals.iter().chain(b.normals.iter()) {
        if !test(*n) {
            return None;
        }
    }
    for ea in &a.edges {
        for eb in &b.edges {
            if !test(ea.cross(*eb)) {
                return None;
            }
        }
    }
    Some(depth)
}

/// The triangles of a panel (its holes left out).
fn triangles(tree: &Tree, i: usize) -> Result<Vec<[P; 3]>, String> {
    let pn = &tree.panels[i];
    let mut pts: Vec<[f64; 2]> = vec![];
    let mut segs: Vec<(usize, usize)> = vec![];
    let mut push = |l: &[P]| {
        let s = pts.len();
        let n = l.len();
        pts.extend(l.iter().cloned());
        for k in 0..n {
            segs.push((s + k, s + (k + 1) % n));
        }
    };
    push(&pts_of(&pn.poly));
    for h in &pn.holes {
        push(h);
    }
    let tri = ck_tess::cdt::triangulate(&pts, &segs)?;
    if tri.cdt.failed > 0 {
        return Err(format!("panel P{i} could not be split into triangles"));
    }
    let out: Vec<[P; 3]> = tri.cdt.inside_tris().iter().map(|(_, v)| [tri.cdt.pts[v[0] as usize], tri.cdt.pts[v[1] as usize], tri.cdt.pts[v[2] as usize]]).collect();
    let want = pn.area().abs() - pn.holes.iter().map(|h| poly_area(&ring(h)).abs()).sum::<f64>();
    let got: f64 = out.iter().map(|t| ((t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0])).abs() * 0.5).sum();
    if (got - want).abs() > 1e-7 * want.max(1.0) {
        return Err(format!("panel P{i}: its triangles cover {got:.6} mm2 of {want:.6}"));
    }
    Ok(out)
}

/// Every panel as convex pieces in the flat layout: each triangle prism, split by each groove it meets into the part under the
/// V's bottom and the part behind the V face.
fn panel_pieces(tree: &Tree, t: f64, sides: &[Side]) -> Result<Vec<Vec<Piece>>, String> {
    let fl = &tree.flat;
    let n3 = fl.n;
    let o = fl.o;
    let mut out = vec![];
    for i in 0..tree.panels.len() {
        let mut pieces = vec![];
        if tree.panels[i].area() < 1e-9 {
            out.push(pieces);
            continue;
        }
        let mine: Vec<&Side> = sides.iter().filter(|s| s.panel == i && s.geo.reach > 0.0).collect();
        for tr in triangles(tree, i)? {
            let mut base: Vec<(Vec3, f64)> = vec![];
            let ccw = (tr[1][0] - tr[0][0]) * (tr[2][1] - tr[0][1]) - (tr[1][1] - tr[0][1]) * (tr[2][0] - tr[0][0]) > 0.0;
            for k in 0..3 {
                let (a, b) = if ccw { (tr[k], tr[(k + 1) % 3]) } else { (tr[(k + 1) % 3], tr[k]) };
                let e = sub(b, a);
                let nn = fl.dir([e[1], -e[0]]).normalize();
                base.push((nn, nn.dot(fl.point(a, 0.0))));
            }
            base.push((n3, n3.dot(o) + t));
            base.push((n3 * -1.0, -n3.dot(o)));
            // the grooves this triangle meets (its band, over the span)
            let hits: Vec<&&Side> = mine
                .iter()
                .filter(|sd| {
                    let q: Poly = tr.iter().map(|p| (*p, String::new())).collect();
                    let q = if poly_area(&q) < 0.0 { q.into_iter().rev().collect() } else { q };
                    band(&q, sd, 0.0, sd.geo.reach).iter().flat_map(|b| span_clip(b, sd, sd.span[0], sd.span[1])).any(|b| poly_area(&b).abs() > 1e-12)
                })
                .collect();
            // the material of the triangle is the prism less every groove; the complement of one groove (within the panel) is the
            // part under the V's bottom, or behind the V face, or (where the triangle runs past the groove's span) beyond the span
            if hits.len() > 6 {
                return Err(format!("a piece of panel P{i} lies in {} V-grooves at once; the collision test takes up to 6", hits.len()));
            }
            let k = hits.len();
            let alts: Vec<usize> = hits
                .iter()
                .take(k)
                .map(|sd| {
                    let vs: Vec<f64> = tr.iter().map(|p| sd.v(*p)).collect();
                    let past = vs.iter().any(|v| *v < sd.span[0] - 1e-9) || vs.iter().any(|v| *v > sd.span[1] + 1e-9);
                    if past {
                        4
                    } else {
                        2
                    }
                })
                .collect();
            let combos: usize = alts.iter().product();
            for mut code in 0..combos {
                let mut planes = base.clone();
                for (q, sd) in hits.iter().take(k).enumerate() {
                    let choice = code % alts[q];
                    code /= alts[q];
                    let d3 = fl.dir(sd.n);
                    let y0 = sd.geo.web + sd.geo.radius;
                    // height above the web's outer face: z for a valley hinge (web at the front), t - z for a mountain one
                    let (zdir, z_at_o) = if sd.up { (n3, 0.0) } else { (n3 * -1.0, t) };
                    let along = fl.dir(sd.d);
                    match choice {
                        // under the V's bottom: zr <= y0
                        0 => planes.push((zdir, y0 - z_at_o + zdir.dot(o))),
                        // behind the V face: s - (zr - y0) tan >= 0, s = d3.(x - o) - c,  zr = zdir.(x - o) + z_at_o
                        1 => {
                            let a = d3 * -1.0 + zdir * sd.tan;
                            let b = -sd.c + (y0 - z_at_o) * sd.tan + a.dot(o);
                            planes.push((a, b));
                        }
                        // before the span: v <= span0, v = along.(x - o) - along.(o3 of the line)
                        2 => planes.push((along, sd.span[0] + along.dot(fl.point(sd.o, 0.0)))),
                        _ => planes.push((along * -1.0, -sd.span[1] - along.dot(fl.point(sd.o, 0.0)))),
                    }
                }
                if let Some(p) = Piece::new(planes) {
                    pieces.push(p);
                }
            }
        }
        out.push(pieces);
    }
    Ok(out)
}

/// The collision model of a sheet: its convex pieces, built once and moved for every fold fraction.
pub struct Collider {
    pieces: Vec<Vec<Piece>>,
    /// Corners of every panel's polygon (flat 3D), for the step control.
    corners: Vec<Vec<Vec3>>,
    t: f64,
}

/// A pair of panels that overlap.
#[derive(Debug, Clone, PartialEq)]
pub struct Hit {
    pub a: usize,
    pub b: usize,
    pub depth: f64,
}

impl Collider {
    pub fn new(tree: &Tree, t: f64, sides: &[Side]) -> Result<Collider, FeatureError> {
        let pieces = panel_pieces(tree, t, sides).map_err(|d| err(CHECK_FAILED, d, "check the panels' outlines"))?;
        let corners = tree.panels.iter().map(|p| p.poly.iter().flat_map(|(q, _)| [tree.flat.point(*q, 0.0), tree.flat.point(*q, t)]).collect()).collect();
        Ok(Collider { pieces, corners, t })
    }

    /// The pairs of panels that overlap under the panel transforms `xfs`.
    pub fn hits(&self, xfs: &[Xform]) -> Vec<Hit> {
        let moved: Vec<Vec<Piece>> = self.pieces.iter().zip(xfs).map(|(ps, x)| ps.iter().map(|p| p.moved(x)).collect()).collect();
        let sphere = |ps: &[Piece]| -> Option<(Vec3, f64)> {
            let vs: Vec<Vec3> = ps.iter().flat_map(|p| p.verts.iter().cloned()).collect();
            if vs.is_empty() {
                return None;
            }
            let c = vs.iter().fold(Vec3::ZERO, |a, v| a + *v) * (1.0 / vs.len() as f64);
            Some((c, vs.iter().map(|v| v.dist(c)).fold(0.0, f64::max)))
        };
        let spheres: Vec<Option<(Vec3, f64)>> = moved.iter().map(|ps| sphere(ps)).collect();
        let mut out = vec![];
        for i in 0..moved.len() {
            for j in i + 1..moved.len() {
                let (Some(si), Some(sj)) = (spheres[i], spheres[j]) else { continue };
                if si.0.dist(sj.0) > si.1 + sj.1 {
                    continue;
                }
                let mut deep: Option<f64> = None;
                for pa in &moved[i] {
                    for pb in &moved[j] {
                        if let Some(d) = sat(pa, pb) {
                            deep = Some(deep.map_or(d, |x: f64| x.max(d)));
                        }
                    }
                }
                if let Some(d) = deep {
                    out.push(Hit { a: i, b: j, depth: d });
                }
            }
        }
        out
    }

    /// The largest distance a panel corner moves between two sets of transforms.
    fn moved_by(&self, x0: &[Xform], x1: &[Xform]) -> f64 {
        let mut m = 0.0f64;
        for (i, cs) in self.corners.iter().enumerate() {
            for c in cs {
                m = m.max(x0[i].apply_point(*c).dist(x1[i].apply_point(*c)));
            }
        }
        m
    }
}

/// The first collision of the fold from flat to `upto`: the fraction where it starts (to 1e-4) and the pairs that overlap there.
/// Steps are small enough that no corner moves more than half the thickness between two tests (so a panel cannot pass through
/// another unseen); `steps` is how many were taken.
pub struct Scan {
    pub first: Option<(f64, Vec<Hit>)>,
    pub steps: usize,
}

pub fn scan(tree: &Tree, spec: &HingeSpec, t: f64, col: &Collider, upto: f64) -> Scan {
    let at = |f: f64| xforms_at(tree, t, spec, f);
    let mut f0 = 0.0;
    let mut x0 = at(0.0);
    let mut steps = 0;
    let hits0 = col.hits(&x0);
    if !hits0.is_empty() {
        return Scan { first: Some((0.0, hits0)), steps: 1 };
    }
    let mut df = 0.02f64.min(upto);
    while f0 < upto - 1e-12 {
        let mut f1 = (f0 + df).min(upto);
        let mut x1 = at(f1);
        while col.moved_by(&x0, &x1) > col.t * 0.5 && f1 - f0 > 1e-6 {
            f1 = f0 + (f1 - f0) * 0.5;
            x1 = at(f1);
        }
        steps += 1;
        if steps > 20000 {
            break;
        }
        let h = col.hits(&x1);
        if !h.is_empty() {
            // bisect between the last clear fraction and this one
            let (mut lo, mut hi, mut hh) = (f0, f1, h);
            while hi - lo > 1e-4 {
                let mid = (lo + hi) * 0.5;
                let hm = col.hits(&at(mid));
                if hm.is_empty() {
                    lo = mid;
                } else {
                    hi = mid;
                    hh = hm;
                }
            }
            return Scan { first: Some((hi, hh)), steps };
        }
        df = (f1 - f0) * 1.5;
        f0 = f1;
        x0 = x1;
    }
    Scan { first: None, steps }
}

fn pair_name(h: &Hit) -> String {
    format!("P{} and P{}", h.a, h.b)
}

/// The refusal of a fold whose panels overlap at the built fraction `f`.
pub fn collision_error(tree: &Tree, spec: &HingeSpec, t: f64, col: &Collider, f: f64) -> Option<FeatureError> {
    let now = col.hits(&xforms_at(tree, t, spec, f));
    if now.is_empty() {
        return None;
    }
    let sc = scan(tree, spec, t, col, f);
    let (start, first) = sc.first.unwrap_or((f, now.clone()));
    let h = &first[0];
    let deepest = now.iter().fold(0.0f64, |a, x| a.max(x.depth));
    Some(
        err(
            COLLISION,
            format!(
                "panels {} overlap from {:.1} percent of the fold on (at {:.1} percent they overlap by up to {deepest:.3} mm)",
                pair_name(h),
                start * 100.0,
                f * 100.0
            ),
            "shorten or move the panel that swings into the other, give the corner a clearance of at least the plate thickness, or change the fold order or angles; regenerate with a smaller foldFraction to see the fold before the collision",
        )
        .with("panels", Json::Arr(vec![Json::Str(format!("P{}", h.a)), Json::Str(format!("P{}", h.b))]))
        .with("fraction", Json::Num(start)),
    )
}

// ------------------------------------------------------------------------------------------------ results

/// The flat pattern of a printed-hinge sheet: the bend rows are its hinges, with their grooves.
pub fn decorate(fp: &mut FlatPattern, tree: &Tree, rule: &Rule) {
    let Some(spec) = rule.hinge() else { return };
    fp.printed = true;
    fp.hinges = tree
        .bends
        .iter()
        .enumerate()
        .map(|(k, b)| {
            let (s, e) = b.line();
            let geo = geo_of(spec, rule.thickness, b);
            let lo = (b.v0[0] + b.v1[0]) * 0.5;
            let hi = (b.v0[1] + b.v1[1]) * 0.5;
            HingeRow { bend: k + 1, feature: b.feature.clone(), valley: b.up, angle: b.angle.to_degrees(), start: s, end: e, length: hi - lo, geo, shape: spec.shape }
        })
        .collect();
}

/// Where every panel is at fold fraction `f`: `{panel, matrix}` with the 3 x 4 matrix (rows) of the motion from the flat layout.
pub fn pose_json(tree: &Tree, spec: &HingeSpec, t: f64, f: f64) -> Json {
    let xfs = xforms_at(tree, t, spec, f);
    Json::Arr(
        xfs.iter()
            .enumerate()
            .map(|(i, x)| {
                let m: Vec<Json> = (0..3).flat_map(|r| {
                    let row = x.r.row(r);
                    let tv = [x.t.x, x.t.y, x.t.z][r];
                    [row.x, row.y, row.z, tv].into_iter().map(Json::Num).collect::<Vec<_>>()
                }).collect();
                Obj::new().put("panel", format!("P{i}")).put("matrix", Json::Arr(m)).build()
            })
            .collect(),
    )
}

/// The issues of a foldability check: collisions over the whole fold, and printability hints.
pub fn fold_check(tree: &Tree, rule: &Rule) -> Result<(bool, Vec<Json>, usize), FeatureError> {
    let spec = rule.hinge().ok_or_else(|| unsupported("foldCheck needs a printed-hinge sheet", "make the sheet with a sheetRules of kind printedHinge"))?;
    let t = rule.thickness;
    let sides = plan_grooves(tree, spec, t)?;
    let col = Collider::new(tree, t, &sides)?;
    let sc = scan(tree, spec, t, &col, 1.0);
    let mut issues = vec![];
    let issue = |code: &str, severity: &str, detail: String, hint: &str| Obj::new().put("code", code).put("severity", severity).put("detail", detail).put("hint", hint);
    if let Some((f0, hits)) = &sc.first {
        let end = col.hits(&xforms_at(tree, t, spec, 1.0));
        for h in hits {
            let at_end = end.iter().find(|e| e.a == h.a && e.b == h.b).map(|e| e.depth);
            let detail = match at_end {
                Some(d) => format!("panels {} overlap from {:.1} percent of the fold on (by {d:.3} mm when folded)", pair_name(h), f0 * 100.0),
                None => format!("panels {} pass through each other from {:.1} percent of the fold on (they are clear again when folded)", pair_name(h), f0 * 100.0),
            };
            issues.push(
                issue(COLLISION, "error", detail, "shorten or move the panel that swings into the other, give corners a clearance of at least the plate thickness, or change the angles")
                    .put("panels", Json::Arr(vec![Json::Str(format!("P{}", h.a)), Json::Str(format!("P{}", h.b))]))
                    .put("fraction", *f0)
                    .build(),
            );
        }
        // pairs that overlap only later
        for e in &end {
            if !hits.iter().any(|h| h.a == e.a && h.b == e.b) {
                issues.push(
                    issue(COLLISION, "error", format!("panels {} overlap by {:.3} mm when folded", pair_name(e), e.depth), "shorten or move one of the panels")
                        .put("panels", Json::Arr(vec![Json::Str(format!("P{}", e.a)), Json::Str(format!("P{}", e.b))]))
                        .put("fraction", 1.0)
                        .build(),
                );
            }
        }
    }
    let layer = spec.layer;
    if t < 3.0 * layer - 1e-9 {
        issues.push(issue("panelThin", "warning", format!("the plate is {t} mm thick, under 3 layers of {layer} mm"), "use a thicker plate or thinner layers").build());
    }
    if spec.web < spec.min_web - 1e-9 {
        issues.push(issue("hingeWebThin", "warning", format!("the hinge web is {} mm, under the minimum of {} mm", spec.web, spec.min_web), "raise hingeThickness, or lower minHinge if the printer makes thinner webs").build());
    }
    let layers = spec.web / layer;
    if (layers - layers.round()).abs() > 1e-6 {
        issues.push(
            issue("hingeWebLayers", "hint", format!("the hinge web is {} mm, not a whole number of {layer} mm layers: the printer makes it {:.2} mm", spec.web, layers.round().max(1.0) * layer), "make hingeThickness a multiple of layerHeight")
                .build(),
        );
    }
    let mountains: Vec<String> = tree.bends.iter().filter(|b| !b.up).map(|b| b.feature.clone()).collect();
    if !mountains.is_empty() {
        issues.push(
            issue(
                "grooveOnBed",
                "hint",
                format!("the mountain hinges ({}) have their groove on the face the plate is printed on (bridged over, the V faces print as overhangs)", mountains.join(", ")),
                "print the plate the other way up if most hinges are mountain folds",
            )
            .build(),
        );
    }
    for b in &tree.bends {
        if (b.v0[0] - b.v1[0]).abs() > 1e-7 || (b.v0[1] - b.v1[1]).abs() > 1e-7 {
            issues.push(
                issue("hingeObliqueEnd", "hint", format!("the outline meets hinge {} at an angle: the web's end is built square, a sliver of at most {:.4} mm off the bent shape", b.feature, (b.v0[0] - b.v1[0]).abs().max((b.v0[1] - b.v1[1]).abs()) * 0.5), "")
                    .build(),
            );
        }
    }
    for sd in sides.iter().filter(|s| s.geo.reach > 0.0) {
        let pn = &tree.panels[sd.panel];
        for h in &pn.holes {
            let r = ring(h);
            let hit = band(&r, sd, 0.0, sd.geo.reach).iter().flat_map(|b| span_clip(b, sd, sd.span[0], sd.span[1])).any(|b| poly_area(&b).abs() > 1e-9);
            if hit {
                issues.push(
                    issue("hingeNearCutout", "warning", format!("a hole of panel P{} reaches into the V-groove of hinge {}: the hinge is weaker there", sd.panel, tree.bends[sd.bend].feature), "move the hole away from the hinge by the groove's reach")
                        .build(),
                );
            }
        }
    }
    let ok = !issues.iter().any(|j| j.get_str("severity") == Some("error"));
    Ok((ok, issues, sc.steps))
}

/// The independent check of a built printed-hinge solid: no panels overlap at the built fraction, and the body's volume is the
/// analytic one. `Err` with the reason otherwise.
pub fn check_body(m: &Model, tree: &Tree, spec: &HingeSpec, f: f64, body: &Body) -> Result<(), FeatureError> {
    let t = m.sheet.rule.thickness;
    let sides = plan_grooves(tree, spec, t)?;
    let col = Collider::new(tree, t, &sides)?;
    if let Some(e) = collision_error(tree, spec, t, &col, f) {
        return Err(e);
    }
    let want = analytic_volume(tree, spec, t, &sides)?;
    let got = ck_topo::mass::mass_props(body).volume;
    if !((got - want).abs() <= 1e-6 * want.abs().max(1.0)) {
        return Err(err(
            CHECK_FAILED,
            format!("the folded solid has volume {got:.6} mm3, the hinges and panels give {want:.6} mm3"),
            "the solid was not returned; report the part (docs/sheet-metal.md, printed hinges)",
        ));
    }
    Ok(())
}
