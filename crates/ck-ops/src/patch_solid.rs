//! A B-spline / Bezier surface patch from a control net, as a sheet or closed into a solid.
//!
//! `patch_sheet` is one face on the patch. `patch_solid` closes the patch like a block under a graph: from the four
//! boundary iso-curves it drops four walls along `dir` to a floor plane. A wall is a plane (the dropped edge is a
//! straight line, so the wall holds the boundary curve and `dir`); a boundary whose projection is curved would need
//! an extrusion wall with a variable height and is refused with a specific code. Face names: the patch `S.top`, the
//! walls `S.u0 / S.u1` (iso-curves at the low / high `u`) and `S.v0 / S.v1`, the floor `C0`.

use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, CoedgeId, EdgeId, FaceId, FaceName, VertexId};
use ck_topo::make::plane_line_pc;

/// The plane the patch is closed against, and the direction the walls drop in.
#[derive(Debug, Clone, Copy)]
pub struct PatchClose {
    /// Unit direction from the patch to the plane.
    pub dir: Vec3,
    pub plane_o: Vec3,
    pub plane_n: Vec3,
}

fn err(code: &str, detail: &str) -> String {
    format!("{code};detail={detail}")
}

/// The (u, v) rectangle of the patch the face uses: `None` is the whole domain.
pub type PatchRange = Option<((f64, f64), (f64, f64))>;

fn range_of(s: &BSplineSurface, r: PatchRange) -> Result<((f64, f64), (f64, f64)), String> {
    let d = s.domain();
    let Some(r) = r else { return Ok(d) };
    let ok = |(a, b): (f64, f64), (lo, hi): (f64, f64)| a >= lo - 1e-12 && b <= hi + 1e-12 && b - a > 1e-9;
    if !(ok(r.0, d.0) && ok(r.1, d.1)) {
        return Err(err("invalidValue", "the parameter range lies outside the patch's domain, or is empty"));
    }
    Ok(r)
}

/// One face on the patch, naming `<feature>.S.top`.
pub fn patch_sheet(feature: &str, s: &BSplineSurface, range: PatchRange) -> Result<Body, String> {
    let ((u0, u1), (v0, v1)) = range_of(s, range)?;
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    let f = b.add_face(shell, Surface::BSpline(Box::new(s.clone())), true, FaceName::side(feature, "top"));
    let cs = corners(s, ((u0, u1), (v0, v1)));
    let vs: Vec<VertexId> = cs.iter().map(|&p| b.add_vertex(p)).collect();
    let edges = top_edges(&mut b, s, ((u0, u1), (v0, v1)), &vs);
    let lp = b.add_loop(f);
    for (k, (e, rev, pc)) in top_loop(&edges, (u0, u1, v0, v1)).into_iter().enumerate() {
        let _ = k;
        b.add_coedge(lp, e, rev, Some(pc));
    }
    Ok(b)
}

/// Corner points A (u0,v0), B (u1,v0), C (u1,v1), D (u0,v1).
fn corners(s: &BSplineSurface, ((u0, u1), (v0, v1)): ((f64, f64), (f64, f64))) -> [Vec3; 4] {
    [s.eval(u0, v0), s.eval(u1, v0), s.eval(u1, v1), s.eval(u0, v1)]
}

/// Top boundary edges, all directed along increasing parameter: [A->B (v0), B->C (u1), D->C (v1), A->D (u0)].
pub(crate) fn top_edges(b: &mut Body, s: &BSplineSurface, ((u0, u1), (v0, v1)): ((f64, f64), (f64, f64)), vs: &[VertexId]) -> [EdgeId; 4] {
    let cv0 = s.iso_v(v0);
    let cu1 = s.iso_u(u1);
    let cv1 = s.iso_v(v1);
    let cu0 = s.iso_u(u0);
    [
        b.add_edge(Curve::BSpline(cv0), u0, u1, vs[0], vs[1]),
        b.add_edge(Curve::BSpline(cu1), v0, v1, vs[1], vs[2]),
        b.add_edge(Curve::BSpline(cv1), u0, u1, vs[3], vs[2]),
        b.add_edge(Curve::BSpline(cu0), v0, v1, vs[0], vs[3]),
    ]
}

/// The patch's loop A->B->C->D (counter-clockwise in (u, v)) with its exact iso-line pcurves.
pub(crate) fn top_loop(e: &[EdgeId; 4], (u0, u1, v0, v1): (f64, f64, f64, f64)) -> Vec<(EdgeId, bool, Curve2)> {
    vec![
        (e[0], false, Curve2::Line { o: Vec2::new(0.0, v0), d: Vec2::X }),
        (e[1], false, Curve2::Line { o: Vec2::new(u1, 0.0), d: Vec2::Y }),
        (e[2], true, Curve2::Line { o: Vec2::new(0.0, v1), d: Vec2::X }),
        (e[3], true, Curve2::Line { o: Vec2::new(u0, 0.0), d: Vec2::Y }),
    ]
}

/// Newell normal of a closed polyline.
fn newell(pts: &[Vec3]) -> Vec3 {
    let mut n = Vec3::ZERO;
    for i in 0..pts.len() {
        let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    n
}

/// Add `list` as the loop of `face`, reversed when its traversal is clockwise about `outward`.
fn add_oriented_loop(b: &mut Body, face: FaceId, outward: Vec3, mut list: Vec<(EdgeId, bool, Option<Curve2>)>) {
    let mut poly: Vec<Vec3> = vec![];
    for (e, rev, _) in &list {
        let mut p = b.sample_edge(*e, 1e-3 * b.edge_length(*e).max(1e-9));
        if *rev {
            p.reverse();
        }
        poly.extend(p.iter().take(p.len().saturating_sub(1)).copied());
    }
    if newell(&poly).dot(outward) < 0.0 {
        list = list.into_iter().rev().map(|(e, r, p)| (e, !r, p)).collect();
    }
    let lp = b.add_loop(face);
    for (e, r, p) in list {
        let _: CoedgeId = b.add_coedge(lp, e, r, p);
    }
}

fn project(p: Vec3, c: &PatchClose) -> Vec3 {
    let s = (c.plane_o - p).dot(c.plane_n) / c.dir.dot(c.plane_n);
    p + c.dir * s
}

/// The patch closed into a solid by walls dropped along `close.dir` to the plane.
pub fn patch_solid(feature: &str, s: &BSplineSurface, range: PatchRange, close: &PatchClose) -> Result<Body, String> {
    let d = close.dir;
    let n = close.plane_n;
    if d.dot(n).abs() < 1e-6 {
        return Err(err("patchPlaneParallel", "the drop direction runs parallel to the floor plane, so the walls never reach it"));
    }
    let scale = s.ctrl.iter().fold(1.0f64, |m, p| m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs()));
    let lo = 1e-7 * scale;
    // every point of the part of the patch used must lie in front of the plane: the control net bounds the whole patch
    // (convex hull), a trimmed patch is sampled on a grid instead
    let rg = range_of(s, range)?;
    let pts: Vec<Vec3> = if range.is_none() {
        s.ctrl.clone()
    } else {
        let ((a0, a1), (b0, b1)) = rg;
        let k = 48;
        (0..=k).flat_map(|i| (0..=k).map(move |j| (i, j))).map(|(i, j)| s.eval(a0 + (a1 - a0) * i as f64 / k as f64, b0 + (b1 - b0) * j as f64 / k as f64)).collect()
    };
    for p in &pts {
        let h = (close.plane_o - *p).dot(n) / d.dot(n);
        if h < lo {
            return Err(err("patchCrossesPlane", "a point of the patch is on or beyond the floor plane in the drop direction; move the floor plane away from the patch"));
        }
    }
    let ((u0, u1), (v0, v1)) = rg;
    let cs = corners(s, rg);
    let low: Vec<Vec3> = cs.iter().map(|&p| project(p, close)).collect();
    for k in 0..4 {
        if cs[k].dist(low[k]) < 1e-6 * scale.max(1.0) {
            return Err(err("patchCornerOnPlane", "a corner of the patch lies on the floor plane, so a wall has no height there"));
        }
    }
    let surf_n = {
        let (um, vm) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let dd = s.derivs(um, vm, 1);
        dd[1][0].cross(dd[0][1])
    };
    let top_sense = surf_n.dot(d) < 0.0;
    let top_out = if top_sense { surf_n } else { -surf_n };
    if top_out.len() < 1e-12 {
        return Err(err("patchDegenerate", "the patch has no normal at its middle (it folds or collapses there)"));
    }

    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    let va: Vec<VertexId> = cs.iter().map(|&p| b.add_vertex(p)).collect();
    let vb: Vec<VertexId> = low.iter().map(|&p| b.add_vertex(p)).collect();
    let top = top_edges(&mut b, s, rg, &va);
    // vertical edges A->a ...
    let vert: Vec<EdgeId> =
        (0..4).map(|k| b.add_edge(Curve::Line { o: cs[k], d }, 0.0, cs[k].dist(low[k]), va[k], vb[k])).collect();
    // floor edges in the same direction as their top edges
    let ends = [(0usize, 1usize), (1, 2), (3, 2), (0, 3)];
    let mut bot: Vec<EdgeId> = vec![];
    for &(p, q) in &ends {
        let len = low[p].dist(low[q]);
        if len < 1e-6 * scale.max(1.0) {
            return Err(err("patchWallDegenerate", "a boundary edge of the patch drops to a point on the floor (a vertical wall); the wall would have no width"));
        }
        let dir = (low[q] - low[p]) / len;
        bot.push(b.add_edge(Curve::Line { o: low[p], d: dir }, 0.0, len, vb[p], vb[q]));
    }
    // floor outward normal and the counter-clockwise order of the floor corners
    let nf = if n.dot(d) > 0.0 { n } else { -n };
    let ccw = newell(&low).dot(nf) > 0.0;

    // top face
    let f_top = b.add_face(shell, Surface::BSpline(Box::new(s.clone())), top_sense, FaceName::side(feature, "top"));
    add_oriented_loop(
        &mut b,
        f_top,
        top_out,
        top_loop(&top, (u0, u1, v0, v1)).into_iter().map(|(e, r, pc)| (e, r, Some(pc))).collect(),
    );

    // walls: edge k from corner p to q
    let names = ["v0", "u1", "v1", "u0"];
    for (k, &(p, q)) in ends.iter().enumerate() {
        let dir_b = (low[q] - low[p]).normalize();
        // the floor's counter-clockwise order of this edge: p->q when the corners run ccw along it
        let along_ccw = match k {
            0 | 1 => ccw,
            _ => !ccw,
        };
        let e_dir = if along_ccw { dir_b } else { -dir_b };
        let mut wz = dir_b.cross(d).normalize();
        if wz.dot(e_dir.cross(nf)) < 0.0 {
            wz = -wz;
        }
        let wx = dir_b;
        let fr = Frame { o: low[p], x: wx, y: wz.cross(wx), z: wz };
        let chk = (cs[p] - low[p]).dot(wz).abs() + (cs[q] - low[q]).dot(wz).abs();
        if chk > 1e-6 * scale.max(1.0) {
            return Err(err("patchWallCurved", "a boundary edge of the patch does not project to a straight line along the drop direction; its wall would be a curved extrusion, which a patch solid does not build"));
        }
        // the whole boundary curve must lie in the wall plane, not just its end points
        let Curve::BSpline(tc) = &b.edge(top[k]).curve else { unreachable!() };
        let off = tc.ctrl.iter().fold(0.0f64, |m, c| m.max((*c - low[p]).dot(wz).abs()));
        if off > 1e-6 * scale.max(1.0) {
            return Err(err("patchWallCurved", "a boundary curve of the patch bulges out of the plane holding its end points and the drop direction; its wall would be curved, which a patch solid does not build"));
        }
        let pc_top = {
            let c2 = tc.map(|c| Vec2::new((c - fr.o).dot(fr.x), (c - fr.o).dot(fr.y)));
            Curve2::BSpline(c2)
        };
        let f = b.add_face(shell, Surface::Plane { frame: fr }, true, FaceName::side(feature, names[k]));
        let lin = |c: &Curve| match c {
            Curve::Line { o, d } => plane_line_pc(&fr, *o, *d),
            _ => unreachable!(),
        };
        let (cp, cq) = (lin(&b.edge(vert[p]).curve.clone()), lin(&b.edge(vert[q]).curve.clone()));
        let cb = lin(&b.edge(bot[k]).curve.clone());
        add_oriented_loop(
            &mut b,
            f,
            wz,
            vec![
                (top[k], false, Some(pc_top)),
                (vert[q], false, Some(cq)),
                (bot[k], true, Some(cb)),
                (vert[p], true, Some(cp)),
            ],
        );
    }

    // floor
    let ff = Frame {
        o: close.plane_o,
        x: (low[1] - low[0]).normalize(),
        y: nf.cross((low[1] - low[0]).normalize()),
        z: nf,
    };
    let f_floor = b.add_face(shell, Surface::Plane { frame: ff }, true, FaceName::cap(feature, 0, None));
    let mut list = vec![];
    for k in 0..4 {
        let Curve::Line { o, d } = b.edge(bot[k]).curve.clone() else { unreachable!() };
        list.push((bot[k], false, Some(plane_line_pc(&ff, o, d))));
    }
    // floor boundary as a cycle: bottom edges are p->q with (0,1) (1,2) (3,2) (0,3); chain them
    let order = [(0usize, false), (1, false), (2, true), (3, true)];
    let list: Vec<_> = order.iter().map(|&(k, r)| (list[k].0, r, list[k].2.clone())).collect();
    add_oriented_loop(&mut b, f_floor, nf, list);
    Ok(b)
}
