//! Cheap checks of a blended body: each fails before a blend can pass for a body whose structure really changed.

use crate::group::Group;
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, EdgeId};

/// Extra distance a blended edge may keep from its faces and vertices, over what the built samples show (mm).
pub const SLACK: f64 = 1e-6;
/// Shortest edge a blended body may have (mm): below it two vertices are about to merge.
pub const SHORT: f64 = 1e-4;

/// Whether the curves and surfaces of `b` can be evaluated at all. Knots are blended like every other number, and far outside the samples they
/// can pass each other.
pub fn sound(b: &Body) -> bool {
    let up = |k: &[f64], degree: usize| {
        let n = k.len();
        n > 2 * degree + 1 && k.iter().all(|x| x.is_finite()) && k.windows(2).all(|w| w[0] <= w[1]) && k[degree] < k[n - 1 - degree]
    };
    fn curve(c: &Curve, up: &dyn Fn(&[f64], usize) -> bool) -> bool {
        !matches!(c, Curve::BSpline(c) if !up(&c.knots, c.degree))
    }
    b.edge_ids().all(|e| curve(&b.edge(e).curve, &up))
        && b.coedges.iter().all(|c| !matches!(&c.pcurve, Some(Curve2::BSpline(c)) if !up(&c.knots, c.degree)))
        && b.face_ids().all(|f| match &b.face(f).surface {
            Surface::BSpline(s) => up(&s.knots_u, s.deg_u) && up(&s.knots_v, s.deg_v),
            Surface::Revolution { profile, .. } | Surface::Extrusion { profile, .. } => curve(profile, &up),
            Surface::Screw { profile, urange, vrange, .. } => curve(profile, &up) && urange.0 < urange.1 && vrange.0 < vrange.1,
            _ => true,
        })
}

/// Largest distance of edge `e` from its end vertices and from its faces, at three places.
pub fn edge_slack(b: &Body, e: EdgeId) -> f64 {
    let ed = b.edge(e);
    let ts = [ed.t0, 0.5 * (ed.t0 + ed.t1), ed.t1];
    let ps = ts.map(|t| ed.curve.eval(t));
    let mut d = (ps[0] - b.vertex(ed.v0).p).len().max((ps[2] - b.vertex(ed.v1).p).len());
    for c in b.edge_coedges(e) {
        let ce = b.coedge(c);
        let surf = &b.face(b.coedge_face(c)).surface;
        for (t, p) in ts.iter().zip(&ps) {
            let q = match &ce.pcurve {
                Some(pc) => {
                    let uv = pc.eval(*t);
                    surf.eval(uv.x, uv.y)
                }
                None if !matches!(surf, ck_geom::surface::Surface::BSpline(_)) && !surf.is_procedural() => {
                    let (u, v) = surf.closest_param(*p);
                    surf.eval(u, v)
                }
                None => *p,
            };
            d = d.max((q - *p).len());
        }
    }
    d
}

pub fn slack_of(b: &Body) -> Vec<f64> {
    (0..b.edges.len()).map(|i| if b.edges[i].alive { edge_slack(b, EdgeId(i as u32)) } else { 0.0 }).collect()
}

/// Why the body `b`, blended from the columns `cols` of `g`, cannot be trusted; None when nothing is wrong.
pub fn body(g: &Group, cols: (usize, usize), b: &Body, pts: &[Vec3]) -> Option<&'static str> {
    for i in cols.0..cols.1 {
        g.cols[i].slack.get_or_init(|| slack_of(&g.cols[i].body));
    }
    for e in b.edge_ids() {
        let i = e.idx();
        let (p0, n) = (g.skin.edge_pt[i] as usize, g.skin.frac[i].len());
        let r = p0..p0 + n;
        if !r.clone().any(|p| g.pt_moving[p]) {
            continue;
        }
        let ed = b.edge(e);
        let len: f64 = pts[r].windows(2).map(|w| (w[1] - w[0]).len()).sum();
        let short = |x: f64| x < SHORT;
        if ed.t1 <= ed.t0 || short(len) && !(cols.0..cols.1).any(|c| short(poly_len(&g.cols[c].laid.pts[p0..p0 + n]))) {
            return Some("an edge vanishes");
        }
        if g.free.iter().any(|f| f.e == e) {
            continue; // (put on its faces by `Group::polish`)
        }
        let seen = (cols.0..cols.1).map(|c| g.cols[c].slack.get().unwrap()[i]).fold(0.0, f64::max);
        if edge_slack(b, e) > 1.5 * seen + SLACK {
            return Some("edges leave their faces");
        }
    }
    None
}

fn poly_len(p: &[Vec3]) -> f64 {
    p.windows(2).map(|w| (w[1] - w[0]).len()).sum()
}

/// Share of a face's area its turned triangles may have: slivers along a curved rim, nothing to see.
const TURNED: f64 = 1e-5;

/// Whether triangles of the face turned over, so that they no longer cover it. `nrm`: its vertex normals.
pub fn folded(fs: &crate::skin::FaceSkin, pts: &[Vec3], nrm: &[Vec3]) -> bool {
    let (mut all, mut bad) = (0.0, 0.0);
    for t in &fs.tris {
        let [a, b, c] = t.map(|k| pts[fs.pt[k as usize] as usize]);
        let n = (b - a).cross(c - a);
        let l = n.len();
        all += l;
        if n.dot(nrm[t[0] as usize] + nrm[t[1] as usize] + nrm[t[2] as usize]) < 0.0 {
            bad += l;
        }
    }
    bad > TURNED * all
}
