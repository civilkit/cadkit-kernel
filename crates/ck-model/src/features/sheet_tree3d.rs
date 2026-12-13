//! Sheet metal, stage 3: the folded solid of a panel tree (docs/sheet-metal.md, "Stage 3").
//!
//! Every panel is the extrusion of its flat polygon by the thickness; every bend is the extrusion of the section of a bend of the
//! panel it hangs on (`sheet_features::strip`). Panels and bends are built in the flat layout and moved to their folded place by
//! the chain of bend transforms from the root. Roles (`P<n>.front`, `P<n>.side.<tag>`, `B<n>.front`, ...) are made from the same
//! corner points.

use super::sheet::{FlatPattern, LoopArc, Rule, P};
use super::sheet_features::{strip, unsupported, xform_role, Model, Sec, Step};
use super::sheet_roles::{plane_role, RoleGeo};
use super::sheet_tree::{Flat3, FlatArc, Panel, Poly, TBend, Tree};
use crate::regen::FeatureError;
use ck_core::linalg::{Frame, Mat3, Vec3};
use ck_core::xform::Xform;
use ck_geom::Vec2;
use ck_topo::body::Body;
use ck_topo::make::{ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};

fn v2(p: P) -> Vec2 {
    Vec2::new(p[0], p[1])
}

pub fn frame_of(fl: &Flat3) -> Frame {
    Frame { o: fl.o, x: fl.x, y: fl.y, z: fl.x.cross(fl.y) }
}

pub fn ext_opts(fl: &Flat3, t: f64) -> ExtrudeOpts {
    if fl.n.dot(fl.x.cross(fl.y)) > 0.0 {
        ExtrudeOpts::blind(t)
    } else {
        ExtrudeOpts::flipped(t)
    }
}

/// The section frame of a bend: `x` back over the parent, `y` the side the bend turns to, along the bend line `d3`.
pub fn bend_sec(fl: &Flat3, t: f64, b: &TBend) -> Sec {
    let nu3 = fl.dir(b.nu);
    let d3 = fl.dir(b.d);
    let h_axis = fl.n * if b.up { 1.0 } else { -1.0 };
    let o3 = fl.point(b.o, if b.up { 0.0 } else { t });
    Sec { o: o3, xs: -nu3, ys: h_axis, d3 }
}

/// The rigid motion that takes the flat far side of a bend to its folded place, in the frame of the parent.
pub fn bend_xform(fl: &Flat3, t: f64, b: &TBend) -> Xform {
    let sec = bend_sec(fl, t, b);
    let (r, a) = (b.radius, b.angle);
    let bb = -b.z[0];
    let c = Vec2::new(bb, r + t);
    let (s, co) = a.sin_cos();
    let e_end = c + Vec2::new(-s, -co) * (r + t);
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

/// The transform of every panel from the flat layout to the folded solid.
pub fn xforms(tree: &Tree, t: f64) -> Vec<Xform> {
    fn go(tree: &Tree, t: f64, i: usize, memo: &mut Vec<Option<Xform>>) -> Xform {
        if let Some(x) = memo[i] {
            return x;
        }
        let x = match tree.panels[i].via {
            None => Xform::IDENTITY,
            Some(k) => {
                let b = &tree.bends[k];
                go(tree, t, b.parent, memo).compose(&bend_xform(&tree.flat, t, b))
            }
        };
        memo[i] = Some(x);
        x
    }
    let mut memo = vec![None; tree.panels.len()];
    (0..tree.panels.len()).map(|i| go(tree, t, i, &mut memo)).collect()
}

fn circumcenter(a: P, b: P, c: P) -> Option<P> {
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    if d.abs() < 1e-12 {
        return None;
    }
    let (a2, b2, c2) = (a[0] * a[0] + a[1] * a[1], b[0] * b[0] + b[1] * b[1], c[0] * c[0] + c[1] * c[1]);
    Some([(a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d, (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d])
}

/// The profile loop of a panel ring: lines, and true arcs for the runs of edges tagged `ra<n>` (round corner reliefs).
pub fn ring_loop(poly: &Poly) -> ProfileLoop {
    let n = poly.len();
    let arc = |i: usize| poly[i].1.starts_with("ra");
    // a group starts where the previous edge has another tag
    let start = (0..n).find(|&i| !(arc(i) && arc((i + n - 1) % n) && poly[i].1 == poly[(i + n - 1) % n].1)).unwrap_or(0);
    let mut segs = vec![];
    let mut count = 0;
    let mut i = start;
    while count < n {
        if arc(i) {
            let mut m = 1;
            while count + m < n && arc((i + m) % n) && poly[(i + m) % n].1 == poly[i].1 {
                m += 1;
            }
            let (pa, pm, pb) = (poly[i].0, poly[(i + m / 2) % n].0, poly[(i + m) % n].0);
            match circumcenter(pa, pm, pb) {
                Some(c) => {
                    let ccw = (pm[0] - pa[0]) * (pb[1] - pm[1]) - (pm[1] - pa[1]) * (pb[0] - pm[0]) > 0.0;
                    let tag = poly[i].1.as_str();
                    if ccw {
                        segs.push(ProfileSeg::arc(tag, v2(c), v2(pa), v2(pb)));
                    } else {
                        segs.push(ProfileSeg::arc(tag, v2(c), v2(pb), v2(pa)).reversed());
                    }
                }
                None => {
                    for q in 0..m {
                        segs.push(ProfileSeg::line(&poly[i].1, v2(poly[(i + q) % n].0), v2(poly[(i + q + 1) % n].0)));
                    }
                }
            }
            i = (i + m) % n;
            count += m;
        } else {
            segs.push(ProfileSeg::line(&poly[i].1, v2(poly[i].0), v2(poly[(i + 1) % n].0)));
            i = (i + 1) % n;
            count += 1;
        }
    }
    ProfileLoop::new(segs)
}

/// The arcs the panel outlines were built with: every run of samples tagged `ra...` (a rounded corner, a round corner relief, a
/// curved plate edge), as `ring_loop` builds them into the folded solid. The tag, not the point positions, says it is an arc.
pub fn tagged_arcs(panels: &[Panel]) -> Vec<FlatArc> {
    let mut out = vec![];
    for pn in panels {
        let poly = &pn.poly;
        let n = poly.len();
        let arc = |i: usize| poly[i % n].1.starts_with("ra");
        let same = |i: usize, j: usize| arc(i) && arc(j) && poly[i % n].1 == poly[j % n].1;
        let Some(start) = (0..n).find(|&i| !same(i + n - 1, i)) else { continue };
        let mut k = 0;
        while k < n {
            let i = start + k;
            if !arc(i) {
                k += 1;
                continue;
            }
            let mut m = 1;
            while k + m < n && same(i + m - 1, i + m) {
                m += 1;
            }
            let pts: Vec<P> = (0..=m).map(|q| poly[(i + q) % n].0).collect();
            if let Some(c) = circumcenter(pts[0], pts[m / 2], pts[m]) {
                let r = (pts[0][0] - c[0]).hypot(pts[0][1] - c[1]);
                out.push(FlatArc { c, r, pts, closed: false });
            }
            k += m;
        }
    }
    out
}

/// A hole of a panel: lines, and true arcs or a circle only where its points are recorded samples of one of the tree's exact
/// arcs (`exact_loop`). Points that merely lie on a circle (a polygon with its corners on one) stay a polygon: the folded panels
/// are built from the same arcs as the flat solid.
pub fn hole_loop(h: &[P], arcs: &[FlatArc], tag: &str) -> ProfileLoop {
    let mut l = exact_loop(h, arcs, tag);
    // a whole circle keeps the hole's own tag
    if let [s] = l.segs.as_mut_slice() {
        s.tag = tag.to_string();
    }
    l
}

fn panel_body(tree: &Tree, i: usize, t: f64, id: &str) -> Result<Body, FeatureError> {
    let pn = &tree.panels[i];
    let holes: Vec<ProfileLoop> = pn.holes.iter().enumerate().map(|(k, h)| hole_loop(h, &tree.arcs, &format!("h{k}"))).collect();
    let reg = ProfileRegion { outer: ring_loop(&pn.poly), holes };
    let prof = Profile::new(frame_of(&tree.flat), vec![reg]).normalized();
    ck_topo::make::extrude(id, &prof, ext_opts(&tree.flat, t)).map_err(|e| FeatureError::new(&e))
}

/// The solid pieces of the tree, in an order in which every piece touches the ones before it, with their roles.
pub fn parts(m: &Model, tree: &Tree, roles: &mut Vec<RoleGeo>) -> Result<Vec<Body>, FeatureError> {
    let t = m.sheet.rule.thickness;
    let fl = &tree.flat;
    let xfs = xforms(tree, t);
    // walk: root, then for every bend (in order) the bend and the panel behind it
    enum Item {
        Panel(usize),
        Bend(usize),
    }
    fn visit(tree: &Tree, i: usize, out: &mut Vec<Item>) {
        out.push(Item::Panel(i));
        for (k, b) in tree.bends.iter().enumerate() {
            if b.parent == i {
                out.push(Item::Bend(k));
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
                let mut body = panel_body(tree, i, t, &format!("{}.p{}", m.sheet.base, i))?;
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
            Item::Bend(k) => {
                let b = &tree.bends[k];
                let sec = bend_sec(fl, t, b);
                let lo = (b.v0[0] + b.v1[0]) * 0.5;
                let hi = (b.v0[1] + b.v1[1]) * 0.5;
                if hi - lo < 1e-9 {
                    continue;
                }
                let step = Step { angle: b.angle, flip: false, leg: 0.0, bend_along: [lo, hi], leg_along: [lo, hi] };
                let id = |c: char, _j: usize| format!("{}.{}{}", b.feature, c, k);
                let mut sub_roles = vec![];
                let (mut bodies, _) = strip(&sec, &id, -b.z[0], b.radius, t, &[step], k + 1, 0, b.up, &mut sub_roles)?;
                for bd in bodies.iter_mut() {
                    bd.transform(&xfs[b.parent]);
                }
                for r in sub_roles {
                    roles.push(xform_role(&xfs[b.parent], r));
                }
                out.append(&mut bodies);
            }
        }
    }
    if out.is_empty() {
        return Err(unsupported("the sheet has no material", "check the sheet features"));
    }
    Ok(out)
}

/// Points of a loop and recorded arc samples closer than this are the same point; circles with centres and radii this close
/// are the same circle.
const ARC_T: f64 = 1e-7;

/// For every edge of a loop (edge `i` from `l[i]` to `l[i + 1]`), the recorded arc whose consecutive samples it joins.
fn arc_edges(l: &[P], arcs: &[FlatArc]) -> Vec<Option<usize>> {
    const T: f64 = ARC_T;
    let n = l.len();
    let key = |p: P| ((p[0] / T).round() as i64, (p[1] / T).round() as i64);
    let mut at: std::collections::HashMap<(i64, i64), Vec<(usize, usize)>> = std::collections::HashMap::new();
    for (a, arc) in arcs.iter().enumerate() {
        for (k, p) in arc.pts.iter().enumerate() {
            at.entry(key(*p)).or_default().push((a, k));
        }
    }
    let hits = |p: P| -> Vec<(usize, usize)> {
        let (kx, ky) = key(p);
        let mut out = vec![];
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(v) = at.get(&(kx + dx, ky + dy)) {
                    out.extend(v.iter().copied().filter(|(a, k)| {
                        let q = arcs[*a].pts[*k];
                        (q[0] - p[0]).hypot(q[1] - p[1]) <= T
                    }));
                }
            }
        }
        out
    };
    let hp: Vec<Vec<(usize, usize)>> = l.iter().map(|p| hits(*p)).collect();
    // edge i (l[i] to l[i+1]) lies on the arc whose samples it joins (adjacent sample indices, round the end of a closed one)
    (0..n)
        .map(|i| {
            hp[i].iter().find_map(|&(a, k)| {
                let m = arcs[a].pts.len();
                let wrap = arcs[a].closed && m > 2;
                let next = |k2: usize| k2 + 1 == k || k + 1 == k2 || (wrap && ((k2 + 1) % m == k || (k + 1) % m == k2));
                hp[(i + 1) % n].iter().any(|&(a2, k2)| a2 == a && k2 != k && next(k2)).then_some(a)
            })
        })
        .collect()
}

/// The exact circles of a closed flat-pattern loop, as `exact_loop` reads them: the runs of consecutive edges that join
/// recorded samples of one circle (`Tree::arcs`). An edge that is not such a sample pair is a line, whatever its points lie on.
pub fn loop_arcs(l: &[P], arcs: &[FlatArc]) -> Vec<LoopArc> {
    let n = l.len();
    if arcs.is_empty() || n < 2 {
        return vec![];
    }
    let on = arc_edges(l, arcs);
    let circ = |i: usize| on[i % n].map(|a| (arcs[a].c, arcs[a].r));
    let same = |i: usize, j: usize| match (circ(i), circ(j)) {
        (Some((ca, ra)), Some((cb, rb))) => (ca[0] - cb[0]).hypot(ca[1] - cb[1]) <= ARC_T && (ra - rb).abs() <= ARC_T,
        _ => false,
    };
    // start where a run begins (its predecessor is a line or another circle); none: the whole loop is on one circle
    let Some(start) = (0..n).find(|&i| !same(i + n - 1, i)) else {
        let (c, r) = circ(0).expect("an edge on a circle");
        return vec![LoopArc { from: 0, edges: n, c, r }];
    };
    let mut out = vec![];
    let mut k = 0;
    while k < n {
        let i = start + k;
        match circ(i) {
            Some((c, r)) => {
                let mut m = 1;
                while k + m < n && same(i + m - 1, i + m) {
                    m += 1;
                }
                out.push(LoopArc { from: i % n, edges: m, c, r });
                k += m;
            }
            None => k += 1,
        }
    }
    out
}

/// Record in a flat pattern the exact circles of its loops (`FlatPattern::arcs`), from the recorded arcs its points were sampled from.
pub fn set_flat_arcs(fp: &mut FlatPattern, arcs: &[FlatArc]) {
    fp.arcs = if arcs.is_empty() { vec![] } else { fp.outline.iter().map(|l| loop_arcs(l, arcs)).collect() };
}

/// A closed loop of the flat pattern as profile segments: lines, except where consecutive points are consecutive samples of one
/// of the tree's exact arcs (`Tree::arcs`). Such a run, joined with the runs next to it on the same circle, is one true arc; a
/// loop that goes round one circle is a circle. Only the recorded samples of an edge that was a true circle count: a run of
/// points that merely lies on a circle stays lines.
pub fn exact_loop(l: &[P], arcs: &[FlatArc], tag: &str) -> ProfileLoop {
    let n = l.len();
    let lines = || ProfileLoop::new((0..n).map(|i| ProfileSeg::line(&format!("{tag}{i}"), v2(l[i]), v2(l[(i + 1) % n]))).collect());
    if arcs.is_empty() || n < 2 {
        return lines();
    }
    const T: f64 = ARC_T;
    let on = arc_edges(l, arcs);
    if on.iter().all(|o| o.is_none()) {
        return lines();
    }
    let c_of = |a: usize| (arcs[a].c, arcs[a].r);
    let same = |a: usize, b: usize| {
        let ((ca, ra), (cb, rb)) = (c_of(a), c_of(b));
        (ca[0] - cb[0]).hypot(ca[1] - cb[1]) <= T && (ra - rb).abs() <= T
    };
    let step = |i: usize, c: P| {
        let (p, q) = (l[i], l[(i + 1) % n]);
        let (u, w) = ([p[0] - c[0], p[1] - c[1]], [q[0] - c[0], q[1] - c[1]]);
        (u[0] * w[1] - u[1] * w[0]).atan2(u[0] * w[0] + u[1] * w[1])
    };
    // edges i and i + 1 continue one arc: both on the same circle, turning the same way about it
    let joins = |i: usize| match (on[i], on[(i + 1) % n]) {
        (Some(a), Some(b)) => same(a, b) && step(i, arcs[a].c).signum() == step((i + 1) % n, arcs[a].c).signum(),
        _ => false,
    };
    // a loop that is one circle
    if (0..n).all(joins) {
        if let Some(a) = on[0] {
            let sweep: f64 = (0..n).map(|i| step(i, arcs[a].c)).sum();
            if (sweep.abs() - std::f64::consts::TAU).abs() < 1e-6 {
                return ProfileLoop::new(vec![ProfileSeg::circle(&format!("{tag}0"), v2(arcs[a].c), arcs[a].r)]);
            }
        }
        return lines();
    }
    let start = (0..n).find(|&i| !joins((i + n - 1) % n)).unwrap_or(0);
    let mut segs = vec![];
    let mut k = 0;
    while k < n {
        let i = (start + k) % n;
        match on[i] {
            Some(a) => {
                let mut m = 1;
                while k + m < n && joins((i + m - 1) % n) {
                    m += 1;
                }
                let c = arcs[a].c;
                let sweep: f64 = (0..m).map(|q| step((i + q) % n, c)).sum();
                let (pa, pb) = (l[i], l[(i + m) % n]);
                let name = format!("{tag}{i}");
                segs.push(if sweep > 0.0 { ProfileSeg::arc(&name, v2(c), v2(pa), v2(pb)) } else { ProfileSeg::arc(&name, v2(c), v2(pb), v2(pa)).reversed() });
                k += m;
            }
            None => {
                segs.push(ProfileSeg::line(&format!("{tag}{i}"), v2(l[i]), v2(l[(i + 1) % n])));
                k += 1;
            }
        }
    }
    ProfileLoop::new(segs)
}

/// The flat sheet: the flat pattern extruded by the thickness.
pub fn slab(m: &Model, tree: &Tree, rule: &Rule) -> Result<Body, FeatureError> {
    let fp = tree.flat_pattern(rule, true);
    let loops: Vec<ProfileLoop> = fp
        .outline
        .iter()
        .enumerate()
        .map(|(k, l)| exact_loop(l, &tree.arcs, &format!("u{k}_")))
        .collect();
    let mut it = loops.into_iter();
    let outer = it.next().ok_or_else(|| unsupported("empty flat pattern", "check the sheet"))?;
    let reg = ProfileRegion { outer, holes: it.collect() };
    let prof = Profile::new(frame_of(&tree.flat), vec![reg]).normalized();
    ck_topo::make::extrude(&format!("{}.flat", m.sheet.base), &prof, ext_opts(&tree.flat, rule.thickness)).map_err(|e| FeatureError::new(&e))
}

/// The panel and flat position of a world point lying on the folded sheet (within half a thickness of a panel's mid-surface
/// and inside its polygon, `tol` mm outside it allowed).
pub fn locate(tree: &Tree, xfs: &[Xform], t: f64, w: Vec3) -> Option<(usize, P)> {
    let mut best: Option<(f64, usize, P)> = None;
    for (i, pn) in tree.panels.iter().enumerate() {
        if pn.area() < 1e-9 {
            continue;
        }
        let local = xfs[i].inverse_rigid().apply_point(w);
        let (p, h) = tree.flat.flat_of(local);
        if h < -0.75 * t || h > 1.75 * t {
            continue;
        }
        let ring = super::sheet_tree::pts_of(&pn.poly);
        if super::sheet_tree::inside(&ring, p, 1e-6) {
            let score = (h - 0.5 * t).abs();
            if best.map_or(true, |b| score < b.0) {
                best = Some((score, i, p));
            }
        }
    }
    best.map(|b| (b.1, b.2))
}

/// The flat position of a world point on the folded panel `i` (its place before the panel was moved by the bends).
pub fn flat_on(tree: &Tree, xfs: &[Xform], i: usize, w: Vec3) -> P {
    let local = xfs[i].inverse_rigid().apply_point(w);
    tree.flat.flat_of(local).0
}

/// Distance from `w` to the segment `a`-`b`.
fn seg_dist3(w: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = b - a;
    let l2 = ab.dot(ab);
    let s = if l2 < 1e-24 { 0.0 } else { ((w - a).dot(ab) / l2).clamp(0.0, 1.0) };
    w.dist(a + ab * s)
}

/// The panel whose hole (window) has the edge nearest to a world point, and that distance (measured to the mid-thickness line of
/// the edge, as for `nearest_wall`).
pub fn nearest_hole_edge(tree: &Tree, xfs: &[Xform], t: f64, w: Vec3) -> Option<(usize, f64)> {
    let mut best: Option<(usize, f64)> = None;
    for (i, pn) in tree.panels.iter().enumerate() {
        if pn.area() < 1e-9 {
            continue;
        }
        for h in &pn.holes {
            let n = h.len();
            for j in 0..n {
                let a = xfs[i].apply_point(tree.flat.point(h[j], t * 0.5));
                let b = xfs[i].apply_point(tree.flat.point(h[(j + 1) % n], t * 0.5));
                let d = seg_dist3(w, a, b);
                if best.map_or(true, |x| d < x.1) {
                    best = Some((i, d));
                }
            }
        }
    }
    best
}

/// The wall of a panel nearest to a world point, whether the point is on the cap (back) side of that panel, and the distance.
pub fn nearest_wall(tree: &Tree, xfs: &[Xform], t: f64, w: Vec3) -> Option<(usize, usize, bool, f64)> {
    let mut best: Option<(f64, usize, usize, bool)> = None;
    for (i, pn) in tree.panels.iter().enumerate() {
        if pn.area() < 1e-9 {
            continue;
        }
        let n = pn.poly.len();
        let nrm = xfs[i].apply_vec(tree.flat.n);
        for j in 0..n {
            let tag = &pn.poly[j].1;
            if Tree::is_zone_tag(tag) || tag.starts_with("ra") || tag.starts_with("rl") {
                continue;
            }
            let a = xfs[i].apply_point(tree.flat.point(pn.poly[j].0, t * 0.5));
            let b = xfs[i].apply_point(tree.flat.point(pn.poly[(j + 1) % n].0, t * 0.5));
            let ab = b - a;
            let l2 = ab.dot(ab);
            let s = if l2 < 1e-24 { 0.0 } else { ((w - a).dot(ab) / l2).clamp(0.0, 1.0) };
            let c = a + ab * s;
            let dist = w.dist(c);
            if best.map_or(true, |b| dist < b.0 - 1e-9) {
                best = Some((dist, i, j, (w - c).dot(nrm) >= -1e-9));
            }
        }
    }
    best.map(|b| (b.1, b.2, b.3, b.0))
}

/// The tools that cut the bends: for every cut that crosses a bend zone, the wedges of the bend (sectors about its axis, extruded
/// along it) that the cut maps to. The cut is a region of the flat pattern; `u` across the zone is the angle `u / BA * a`, so a
/// region bounded by lines along and across the bend is one exact wedge and any other boundary is a staircase of wedges (slices
/// 0.25 mm of zone wide).
pub fn cut_tools(m: &Model, tree: &Tree) -> Result<Vec<Body>, FeatureError> {
    let t = m.sheet.rule.thickness;
    let xfs = xforms(tree, t);
    let mut out = vec![];
    for (k, b) in tree.bends.iter().enumerate() {
        let (lo, hi) = ((b.v0[0] + b.v1[0]) * 0.5, (b.v0[1] + b.v1[1]) * 0.5);
        let (u0, u1) = (b.z[0], b.z[1]);
        if u1 - u0 < 1e-9 {
            continue;
        }
        for (ci, region) in tree.cuts.iter().enumerate() {
            // the region in the (u, v) coordinates of the bend
            let q: Vec<P> = region.iter().map(|p| [(p[0] - b.o[0]) * b.nu[0] + (p[1] - b.o[1]) * b.nu[1], (p[0] - b.o[0]) * b.d[0] + (p[1] - b.o[1]) * b.d[1]]).collect();
            let (qmin_u, qmax_u) = q.iter().fold((f64::MAX, f64::MIN), |a, p| (a.0.min(p[0]), a.1.max(p[0])));
            if qmax_u <= u0 + 1e-9 || qmin_u >= u1 - 1e-9 {
                continue;
            }
            let n = (((u1 - u0) / 0.25).ceil() as usize).clamp(1, 60);
            let du = (u1 - u0) / n as f64;
            // slices: the v intervals of the region at the middle of each
            let mut slabs: Vec<(f64, f64, Vec<(f64, f64)>)> = vec![];
            for i in 0..n {
                let um = u0 + (i as f64 + 0.5) * du;
                let mut vs: Vec<f64> = vec![];
                let m_ = q.len();
                for j in 0..m_ {
                    let (a, c) = (q[j], q[(j + 1) % m_]);
                    if (a[0] - um) * (c[0] - um) < 0.0 {
                        vs.push(a[1] + (c[1] - a[1]) * (um - a[0]) / (c[0] - a[0]));
                    }
                }
                vs.sort_by(|x, y| x.total_cmp(y));
                let iv: Vec<(f64, f64)> = vs.chunks(2).filter(|c| c.len() == 2).map(|c| (c[0].max(lo), c[1].min(hi))).filter(|c| c.1 - c.0 > 1e-6).collect();
                if iv.is_empty() {
                    continue;
                }
                let (ua, ub) = (u0 + i as f64 * du, u0 + (i + 1) as f64 * du);
                match slabs.last_mut() {
                    Some(last) if (last.1 - ua).abs() < 1e-9 && last.2.len() == iv.len() && last.2.iter().zip(&iv).all(|(a, b2)| (a.0 - b2.0).abs() < 1e-6 && (a.1 - b2.1).abs() < 1e-6) => last.1 = ub,
                    _ => slabs.push((ua, ub, iv)),
                }
            }
            let sec = bend_sec(&tree.flat, t, b);
            let (r, ang) = (b.radius, b.angle);
            let c = Vec2::new(-b.z[0], r + t);
            for (si, (ua, ub, ivs)) in slabs.iter().enumerate() {
                let (ta, tb) = ((ua - u0) / (u1 - u0) * ang, (ub - u0) / (u1 - u0) * ang);
                let steps = (((tb - ta) / (std::f64::consts::PI / 6.0)).ceil() as usize).max(1);
                let step = (tb - ta) / steps as f64;
                let rr = (r + t + 2.0) / (step * 0.5).cos().max(0.2);
                let mut pts = vec![c];
                for s in 0..=steps {
                    let th = ta + step * s as f64;
                    pts.push(c + Vec2::new(-th.sin(), -th.cos()) * rr);
                }
                let nn = pts.len();
                let segs: Vec<ProfileSeg> = (0..nn).map(|i| ProfileSeg::line(&format!("w{i}"), pts[i], pts[(i + 1) % nn])).collect();
                let prof = Profile::new(sec.frame(), vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
                for (ii, (va, vb)) in ivs.iter().enumerate() {
                    let mut tool = ck_topo::make::extrude(&format!("cut{ci}.b{k}.{si}.{ii}"), &prof, sec.span(*va, *vb)).map_err(|e| FeatureError::new(&e))?;
                    tool.transform(&xfs[b.parent]);
                    out.push(tool);
                }
            }
        }
    }
    Ok(out)
}
