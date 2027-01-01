//! [`Skin`] and [`Laid`] as bytes. Nothing is trusted on the way back: every index is checked against what it points into.

use crate::mold::{get_f32s, get_f64s, put_f32s, put_f64s, u32s};
use crate::skin::{At, FaceSkin, Laid, Skin, WireEdge};
use ck_geom::{Vec2, Vec3};
use ck_tess::curvature::Tol;
use ck_tess::face::FaceCut;
use ck_tess::mesh::EdgeSampling;
use ck_topo::body::{Body, CoedgeId, FaceId};
use ck_topo::codec::{R, W};

fn opt(w: &mut W, x: Option<f64>) {
    w.bool(x.is_some());
    w.f64(x.unwrap_or(0.0));
}

fn get_opt(r: &mut R) -> Result<Option<f64>, String> {
    let (some, x) = (r.bool()?, r.f64()?);
    Ok(some.then_some(x))
}

fn ints(w: &mut W, v: &[u32]) {
    w.len(v.len());
    v.iter().for_each(|x| w.buf.extend_from_slice(&x.to_le_bytes()));
}

fn get_ints(r: &mut R) -> Result<Vec<u32>, String> {
    let n = r.count(4)?;
    u32s(r, n)
}

fn vec2s(z: Vec<f64>) -> Vec<Vec2> {
    z.chunks_exact(2).map(|c| Vec2::new(c[0], c[1])).collect()
}

fn vec3s(z: Vec<f64>) -> Vec<Vec3> {
    z.chunks_exact(3).map(|c| Vec3::new(c[0], c[1], c[2])).collect()
}

fn want(ok: bool, what: &str) -> Result<(), String> {
    ok.then_some(()).ok_or_else(|| format!("live block: {what}"))
}

impl Skin {
    pub fn encode(&self, w: &mut W) {
        [self.num_pts, self.inner0, self.num_vn, self.num_tris, self.num_sil].iter().for_each(|&n| w.len(n));
        w.len(self.frac.len());
        for f in &self.frac {
            w.len(f.len());
            put_f64s(w, f);
        }
        ints(w, &self.edge_pt);
        for i in 0..self.frac.len() {
            let v = self.how.virt.get(i).copied().unwrap_or_default();
            w.u8(v.0 as u8 | (v.1 as u8) << 1);
            w.f64(self.how.ssi.get(i).copied().unwrap_or(0.0));
        }
        w.len(self.how.cuts.len());
        for c in &self.how.cuts {
            opt(w, c.u);
            opt(w, c.v);
        }
        opt(w, self.tol.map(|t| t.chord));
        opt(w, self.tol.map(|t| t.angle));
        w.len(self.faces.len());
        for f in &self.faces {
            w.bool(f.is_some());
            let Some(f) = f else { continue };
            w.u32(f.face.0);
            [f.v0, f.t0, f.sil0].iter().for_each(|&n| w.len(n));
            w.bool(f.planar);
            for x in f.win {
                opt(w, x.map(|x| x.0));
                opt(w, x.map(|x| x.1));
            }
            ints(w, &f.pt);
            for (a, q) in f.at.iter().zip(&f.uv) {
                // (one record length for both kinds)
                match *a {
                    At::Rim(c, k) => {
                        w.u8(0);
                        w.f64(c.0 as f64);
                        w.f64(k as f64);
                    }
                    At::In(u, v) => {
                        w.u8(1);
                        w.f64(u);
                        w.f64(v);
                    }
                }
                w.f64(q.x);
                w.f64(q.y);
            }
            ints(w, &f.tris.concat());
            ints(w, &f.sil.iter().flat_map(|s| [s.0, s.1, s.2 as u32]).collect::<Vec<_>>());
        }
        w.len(self.edges.len());
        for e in &self.edges {
            w.str(&e.key);
            w.len(e.faces.len());
            e.faces.iter().for_each(|f| w.str(f));
            ints(w, &e.pts);
        }
    }

    pub fn decode(r: &mut R, b: &Body) -> Result<Skin, String> {
        let mut n = [0usize; 5];
        for x in &mut n {
            *x = r.u32()? as usize;
        }
        let [num_pts, inner0, num_vn, num_tris, num_sil] = n;
        // (later sizes come from these: no more than the mesh of a part can have)
        want(inner0 <= num_pts && n.iter().all(|&x| x < 1 << 26), "sizes")?;
        let ne = r.count(4)?;
        want(ne == b.edges.len(), "edges")?;
        let mut frac = Vec::with_capacity(ne);
        for _ in 0..ne {
            let k = r.count(8)?;
            frac.push(get_f64s(r, k)?);
        }
        let edge_pt = get_ints(r)?;
        want(edge_pt.len() == ne, "edges")?;
        for (i, (&p, f)) in edge_pt.iter().zip(&frac).enumerate() {
            want(!b.edges[i].alive || f.len() >= 2 && p as usize >= b.vertices.len() && p as usize + f.len() <= inner0, "edge points")?;
        }
        let (mut virt, mut ssi) = (Vec::with_capacity(ne), Vec::with_capacity(ne));
        for _ in 0..ne {
            let v = r.u8()?;
            virt.push((v & 1 != 0, v & 2 != 0));
            ssi.push(r.f64()?);
        }
        let k = r.count(18)?;
        want(k == b.faces.len(), "cuts")?;
        let cuts = (0..k).map(|_| Ok(FaceCut { u: get_opt(r)?, v: get_opt(r)? })).collect::<Result<Vec<_>, String>>()?;
        let tol = match (get_opt(r)?, get_opt(r)?) {
            (Some(chord), Some(angle)) => Some(Tol { chord, angle }),
            _ => None,
        };
        let nf = r.count(1)?;
        want(nf == b.face_ids().count(), "faces")?;
        let mut faces = Vec::with_capacity(nf);
        let mut end = [0usize; 3];
        for own in b.face_ids() {
            if !r.bool()? {
                faces.push(None);
                continue;
            }
            want(FaceId(r.u32()?) == own, "faces")?;
            let from = [r.u32()? as usize, r.u32()? as usize, r.u32()? as usize];
            want(from == end, "faces overlap")?;
            let planar = r.bool()?;
            want(planar == matches!(b.face(own).surface, ck_geom::surface::Surface::Plane { .. }), "flat")?;
            let mut win = [None, None];
            for x in &mut win {
                let (a, p) = (get_opt(r)?, get_opt(r)?);
                *x = a.zip(p);
            }
            let pt = get_ints(r)?;
            let (mut at, mut uv) = (Vec::with_capacity(pt.len()), Vec::with_capacity(pt.len()));
            for &p in &pt {
                let (kind, x, y) = (r.u8()?, r.f64()?, r.f64()?);
                uv.push(Vec2::new(r.f64()?, r.f64()?));
                if kind == 0 {
                    let (c, k) = (x as u32, y as u32);
                    let ce = b.coedges.get(c as usize).filter(|c| c.alive).ok_or("live block: rim")?;
                    want(b.edges[ce.edge.idx()].alive && (k as usize) < frac[ce.edge.idx()].len() && p < inner0 as u32, "rim")?;
                    at.push(At::Rim(CoedgeId(c), k));
                } else {
                    want((inner0..num_pts).contains(&(p as usize)), "inner point")?;
                    at.push(At::In(x, y));
                }
            }
            let tris: Vec<[u32; 3]> = get_ints(r)?.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).collect();
            want(tris.iter().flatten().all(|&i| (i as usize) < pt.len()), "triangles")?;
            let sil: Vec<(u32, u32, u8)> = get_ints(r)?.chunks_exact(3).map(|t| (t[0], t[1], t[2] as u8)).collect();
            want(sil.iter().all(|s| (s.0 as usize) < tris.len() && (s.1 as usize) < tris.len() && s.2 < 3), "silhouette")?;
            end = [end[0] + pt.len(), end[1] + tris.len(), end[2] + sil.len()];
            faces.push(Some(FaceSkin { face: own, v0: from[0], pt, at, uv, tris, t0: from[1], sil, sil0: from[2], planar, win }));
        }
        want(end == [num_vn, num_tris, num_sil], "sizes")?;
        let k = r.count(12)?;
        let mut edges = Vec::with_capacity(k);
        for _ in 0..k {
            let key = r.str()?;
            let m = r.count(4)?;
            let names = (0..m).map(|_| r.str()).collect::<Result<Vec<_>, _>>()?;
            let pts = get_ints(r)?;
            want(pts.iter().all(|&p| (p as usize) < num_pts), "edge points")?;
            edges.push(WireEdge { key, faces: names, pts });
        }
        let how = EdgeSampling { params: vec![], virt, ssi, cuts };
        Ok(Skin { frac, edge_pt, faces, edges, num_pts, inner0, num_vn, num_tris, num_sil, how, tol })
    }

    /// What of `l` does not follow from the body at once (flat faces have one normal and no corrections).
    pub fn encode_laid(&self, l: &Laid, w: &mut W) {
        put_f64s(w, &l.pts.iter().flat_map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>());
        put_f64s(w, &l.uv.iter().flat_map(|p| [p.x, p.y]).collect::<Vec<_>>());
        for f in self.faces.iter().flatten().filter(|f| !f.planar) {
            put_f64s(w, &l.nrm[f.v0..f.v0 + f.pt.len()].iter().flat_map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>());
            put_f32s(w, l.mids[f.t0..f.t0 + f.tris.len()].as_flattened());
            put_f32s(w, l.sil[f.sil0..f.sil0 + f.sil.len()].as_flattened());
        }
    }

    pub fn decode_laid(&self, b: &Body, r: &mut R) -> Result<Laid, String> {
        let pts = vec3s(get_f64s(r, 3 * self.num_pts)?);
        let uv = vec2s(get_f64s(r, 2 * (self.num_pts - self.inner0))?);
        let mut l = Laid { pts, uv, nrm: Vec::with_capacity(self.num_vn), mids: Vec::with_capacity(self.num_tris), sil: Vec::with_capacity(self.num_sil) };
        for f in self.faces.iter().flatten() {
            if f.planar {
                l.nrm.resize(f.v0 + f.pt.len(), b.planar_normal(f.face));
                l.mids.resize(f.t0 + f.tris.len(), [0.0; 9]);
                l.sil.resize(f.sil0 + f.sil.len(), [0.0; 6]);
                continue;
            }
            l.nrm.extend(vec3s(get_f64s(r, 3 * f.pt.len())?));
            l.mids.extend(get_f32s::<9>(r, f.tris.len())?);
            l.sil.extend(get_f32s::<6>(r, f.sil.len())?);
        }
        Ok(l)
    }
}
