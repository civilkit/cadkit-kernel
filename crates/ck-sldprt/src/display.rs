//! The display mesh a part file stores: the triangles SolidWorks drew the part with when it saved, read without the
//! Parasolid transmit. A quick picture of the part (a preview), never the model.
//!
//! Stream `Contents/DisplayLists` (`DisplayLists` in an OLE2 file) is an object stream. After the lights, line fonts and
//! appearances it holds one `uoTempFaceTessData_c` record per face of the configuration the file was saved in. A face
//! record, all little-endian:
//!
//! ```text
//! u32 triangles                      = sum(strip length - 2)
//! u32 strips s
//! u32 4, 8, 2, s                     array header (element size, element type, 2, count)
//! u32 length[s]                      vertices of each strip; their sum is n
//! u32 12, 100, 2, n                  array header of f32 triples
//! f32 position[n][3]                 metres, model space
//! u32 12, 100, 2, n
//! f32 normal[n][3]                   unit normals
//! ... trailer: edge ids per strip vertex, flags, the face's box, optional uv arrays, the face label, loops
//! ```
//!
//! * The triangles are strips with no index list: triangle `j` of a strip is its vertices `j, j+1, j+2`, the first two
//!   swapped when `j` is odd. That winding agrees with the stored normals (outward).
//! * A record with triangle count 0 is a polyline (a cosmetic thread), nested in the trailer of its face: not a face.
//! * The label. Display lists of version 11000 and later keep the Parasolid face tag in the trailer (after the three
//!   empty arrays `8,100,2,0` `12,100,2,0` `12,100,2,0`, the uv flag with its two arrays, and 12 zero bytes), which is the
//!   reader's face id `sldprt.F<tag>`. Version 9000 keeps it at the end of the record. Version 15000 also writes the
//!   face's persistent reference as a string, `mo<Kind>SurfIdRep_c,<feature id>,<local id>,...`: the `(feature, local)` pair the
//!   reader reports in its face attributes. A label that cannot be read is left out (`None`), never guessed.
//! * Body grouping and colours (`uoBodyPropInfo_c`, appearance slots) are not decoded.
//!
//! The layout is from our own reading of public sample files (NIST CTC / FTC parts and generated primitives).

use crate::container::{self, find, Container, Kind};
use crate::error::{Limits, SldprtError, R};
use crate::meta::{self, SwMassProps, SwThumbnail};

/// The persistent face reference of a version 15000 display list.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfId {
    /// The class of the reference without its `mo` prefix and `SurfIdRep_c` suffix (`FromSktEnt`, `EndFace`, `Fillet`, ...).
    pub kind: String,
    /// Id of the feature that made the face (as in the feature list).
    pub feature: i64,
    /// The face's number within that feature.
    pub local: Option<i64>,
    /// The whole reference as stored (`moFromSktEntSurfIdRep_c,32,4`).
    pub text: String,
}

/// One face of the display mesh: `count` triangles from triangle `first`, on vertices `first_vertex..first_vertex + vertices`.
#[derive(Debug, Clone, PartialEq)]
pub struct DisplayFace {
    /// Parasolid face tag (the reader's `sldprt.F<tag>`), where the record holds one.
    pub tag: Option<u32>,
    pub surf_id: Option<SurfId>,
    pub first: u32,
    pub count: u32,
    pub first_vertex: u32,
    pub vertices: u32,
}

/// The decoded mesh, in millimetres.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DisplayMesh {
    /// x, y, z per vertex, millimetres.
    pub positions: Vec<f32>,
    /// Unit normal per vertex.
    pub normals: Vec<f32>,
    /// Three vertex indices per triangle, counter-clockwise seen from outside.
    pub indices: Vec<u32>,
    pub faces: Vec<DisplayFace>,
    /// Polyline records passed over (cosmetic threads).
    pub polylines: usize,
    /// Faces whose strip winding disagreed with their stored normals and was turned round.
    pub flipped: usize,
}

/// Volume, area and centre of volume of a mesh (millimetres). The volume and centre mean something for a closed mesh only.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Measure {
    pub volume_mm3: f64,
    pub area_mm2: f64,
    pub centroid_mm: [f64; 3],
}

impl DisplayMesh {
    pub fn triangles(&self) -> usize {
        self.indices.len() / 3
    }

    fn point(&self, i: u32) -> [f64; 3] {
        let k = 3 * i as usize;
        [self.positions[k] as f64, self.positions[k + 1] as f64, self.positions[k + 2] as f64]
    }

    /// Box of the vertices, `[min, max]` (`None` for an empty mesh).
    pub fn bbox(&self) -> Option<[[f32; 3]; 2]> {
        let mut it = self.positions.chunks_exact(3);
        let first = it.next()?;
        let mut b = [[first[0], first[1], first[2]]; 2];
        for p in it {
            for k in 0..3 {
                b[0][k] = b[0][k].min(p[k]);
                b[1][k] = b[1][k].max(p[k]);
            }
        }
        Some(b)
    }

    /// Area of each face's triangles (mm^2), in face order. The stored mesh is what SolidWorks drew, so this is an
    /// independent measure of the size of each face of the model (slightly under the true area on curved faces).
    pub fn face_areas(&self) -> Vec<f64> {
        self.faces
            .iter()
            .map(|f| {
                let tris = &self.indices[3 * f.first as usize..3 * (f.first + f.count) as usize];
                tris.chunks_exact(3)
                    .map(|t| {
                        let [a, b, c] = [t[0], t[1], t[2]].map(|i| self.point(i));
                        let n = cross(sub(b, a), sub(c, a));
                        0.5 * dot(n, n).sqrt()
                    })
                    .sum()
            })
            .collect()
    }

    /// The area of each face a reader built (`(label, area in mm^2)`) against the stored mesh's face of the same label:
    /// the Parasolid face tag, or the `(feature, local)` reference where the reader's faces are given by that (a part of
    /// several bodies, whose tags repeat from body to body). Faces without that label, and labels that occur more than
    /// once on either side, are left out. A face built on the wrong part of a closed surface (the complementary band of a
    /// torus) leaves a body valid and shows here.
    pub fn area_ratios(&self, reader: &[(FaceKey, f64)]) -> Vec<AreaRatio> {
        let areas = self.face_areas();
        let mut mesh: std::collections::HashMap<FaceKey, Option<f64>> = Default::default();
        for (f, a) in self.faces.iter().zip(&areas) {
            let keys = [f.tag.map(|t| FaceKey::Tag(t as i64)), f.surf_id.as_ref().map(|s| FaceKey::SurfId { feature: s.feature, local: s.local })];
            for k in keys.into_iter().flatten() {
                mesh.entry(k).and_modify(|e| *e = None).or_insert(Some(*a));
            }
        }
        let mut seen: std::collections::HashMap<FaceKey, usize> = Default::default();
        for (k, _) in reader {
            *seen.entry(*k).or_default() += 1;
        }
        let mut out: Vec<AreaRatio> = reader
            .iter()
            .filter(|(k, _)| seen[k] == 1)
            .filter_map(|&(label, reader_mm2)| {
                let mesh_mm2 = mesh.get(&label).copied().flatten().filter(|a| *a > 0.0)?;
                Some(AreaRatio { label, mesh_mm2, reader_mm2, ratio: reader_mm2 / mesh_mm2 })
            })
            .collect();
        out.sort_by_key(|r| r.label);
        out
    }

    pub fn measure(&self) -> Measure {
        // about the box centre, so that the sum does not lose digits on a part far from the origin
        let o = self.bbox().map_or([0.0; 3], |b| [0, 1, 2].map(|k| 0.5 * (b[0][k] as f64 + b[1][k] as f64)));
        let (mut vol, mut area, mut c) = (0.0, 0.0, [0.0; 3]);
        for t in self.indices.chunks_exact(3) {
            let [a, b, d] = [t[0], t[1], t[2]].map(|i| {
                let p = self.point(i);
                [p[0] - o[0], p[1] - o[1], p[2] - o[2]]
            });
            let n = cross(sub(b, a), sub(d, a));
            area += 0.5 * dot(n, n).sqrt();
            let v = dot(a, cross(b, d)) / 6.0;
            vol += v;
            for k in 0..3 {
                c[k] += v * (a[k] + b[k] + d[k]) / 4.0;
            }
        }
        let centroid_mm = if vol.abs() > 1e-12 { [0, 1, 2].map(|k| o[k] + c[k] / vol) } else { o };
        Measure { volume_mm3: vol, area_mm2: area, centroid_mm }
    }
}

/// What a face is matched by between a reader's body and the stored mesh.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum FaceKey {
    /// Parasolid face tag (`sldprt.F<tag>`).
    Tag(i64),
    /// Feature id and the face's number within the feature (`featureId`, `local` of the face attributes).
    SurfId { feature: i64, local: Option<i64> },
}

impl std::fmt::Display for FaceKey {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FaceKey::Tag(t) => write!(f, "F{t}"),
            FaceKey::SurfId { feature, local: Some(l) } => write!(f, "{l} of feature {feature}"),
            FaceKey::SurfId { feature, local: None } => write!(f, "of feature {feature}"),
        }
    }
}

/// One face of [`DisplayMesh::area_ratios`]: `ratio` = reader area / stored mesh area.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AreaRatio {
    pub label: FaceKey,
    pub mesh_mm2: f64,
    pub reader_mm2: f64,
    pub ratio: f64,
}

impl AreaRatio {
    /// The band a face's ratio is expected in. Outside it the face is worth a warning, never an error: the stored mesh
    /// can be older than the model, and a small curved face is under-measured by its triangles.
    pub const EXPECTED: std::ops::RangeInclusive<f64> = 0.9..=1.1;

    pub fn is_outlier(&self) -> bool {
        !Self::EXPECTED.contains(&self.ratio)
    }

    /// The warning for an outlier (`None` for a face inside the band).
    pub fn warning(&self) -> Option<String> {
        self.is_outlier().then(|| format!("WARNING: face {} has {:.2} times the area of its stored display mesh ({:.1} mm^2 against {:.1} mm^2): the face may be built on the wrong part of its surface, or the display mesh is older than the model", self.label, self.ratio, self.reader_mm2, self.mesh_mm2))
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn u32at(d: &[u8], p: usize) -> Option<u32> {
    d.get(p..p.checked_add(4)?).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

const fn head(elem: u32, ty: u32) -> [u8; 12] {
    let (e, t) = (elem.to_le_bytes(), ty.to_le_bytes());
    [e[0], e[1], e[2], e[3], t[0], t[1], t[2], t[3], 2, 0, 0, 0]
}
/// Array header of u32 values, of f32 triples, of f64 values and of f32 values (without the count that follows).
const U32S: [u8; 12] = head(4, 8);
const VEC3: [u8; 12] = head(12, 100);
const F64S: [u8; 12] = head(8, 100);
const F32S: [u8; 12] = head(4, 100);

/// The array with header `h` at `p`: (count, offset of its data, offset after it).
fn array(d: &[u8], p: usize, h: &[u8; 12], elem: usize) -> Option<(usize, usize, usize)> {
    if d.get(p..p.checked_add(12)?)? != h {
        return None;
    }
    let n = u32at(d, p + 12)? as usize;
    let end = (p + 16).checked_add(n.checked_mul(elem)?)?;
    (end <= d.len()).then_some((n, p + 16, end))
}

struct Rec {
    /// Offset of the record's triangle count.
    start: usize,
    /// Offset after the normals (where the trailer starts).
    end: usize,
    tri: usize,
    lens: Vec<u32>,
    n: usize,
    pos: usize,
    nrm: usize,
}

/// The record whose strip-length array header is at `q`.
fn record_at(d: &[u8], q: usize) -> Option<Rec> {
    if q < 8 {
        return None;
    }
    let (s, at, p) = array(d, q, &U32S, 4)?;
    if s == 0 || u32at(d, q - 4)? as usize != s {
        return None;
    }
    let tri = u32at(d, q - 8)? as usize;
    let lens: Vec<u32> = d[at..p].chunks_exact(4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect();
    let n = lens.iter().try_fold(0usize, |a, &l| a.checked_add(l as usize))?;
    let (np, pos, pe) = array(d, p, &VEC3, 12)?;
    if np != n || n < 2 {
        return None;
    }
    let want: usize = lens.iter().map(|&l| (l as usize).saturating_sub(2)).sum();
    if tri == 0 {
        // a polyline: positions, and directions where the file gives them
        let end = array(d, pe, &VEC3, 12).filter(|a| a.0 == n).map_or(pe, |a| a.2);
        return Some(Rec { start: q - 8, end, tri, lens, n, pos, nrm: pos });
    }
    if tri != want {
        return None;
    }
    let (nn, nrm, end) = array(d, pe, &VEC3, 12)?;
    (nn == n).then_some(Rec { start: q - 8, end, tri, lens, n, pos, nrm })
}

fn f32s(d: &[u8], at: usize, n: usize) -> impl Iterator<Item = f32> + '_ {
    d[at..at + 4 * n].chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

/// The label of the face whose trailer is `d[w0..w1]` (`w1`: where the next face record starts, or the end of the faces).
fn label(d: &[u8], w0: usize, w1: usize, last: bool) -> (Option<u32>, Option<SurfId>) {
    let w = &d[..w1.min(d.len())];
    let mut tag = None;
    // `1 | 8,100,2,c | 1 | 12,100,2,c | 12,100,2,c | uv flag [| 4,100,2,n | 4,100,2,n]`, then the label block
    let mut anchor = [1u8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    anchor[4..].copy_from_slice(&F64S);
    let after = (|| {
        let a = find(w, &anchor, w0)?;
        let p = array(w, a + 4, &F64S, 8)?.2;
        if u32at(w, p)? != 1 {
            return None;
        }
        let p = array(w, p + 4, &VEC3, 12)?.2;
        let p = array(w, p, &VEC3, 12)?.2;
        match u32at(w, p)? {
            0 => Some(p + 4),
            1 => Some(array(w, array(w, p + 4, &F32S, 4)?.2, &F32S, 4)?.2),
            _ => None,
        }
    })();
    if let Some(p) = after.filter(|&p| w.get(p..p + 8).is_some_and(|z| z.iter().all(|&b| b == 0))) {
        let u16at = |q: usize| w.get(q..q + 2).map(|b| u16::from_le_bytes([b[0], b[1]]));
        if u32at(w, p + 8) == Some(0) && u32at(w, p + 40).is_some_and(|c| (4000..4100).contains(&c)) {
            // version 11000 and later: the tag, the surface's direction (3 f64) and its type code
            tag = u32at(w, p + 12);
        } else if u32at(w, p + 8) == Some(1) && u16at(p + 16) == Some(0) && u32at(w, p + 26) == Some(0) {
            // version 9000: `1 | appearance | u16 0 | u32 | u32 | 0 | tag` closes the record
            tag = u32at(w, p + 30);
        }
    }
    // otherwise the u32 that closes the record, before the two-byte marker of the next one
    // (a face with a nested polyline; taken only in the form `0 | tag | marker`: a wrong label is worse than none)
    if tag.is_none() && !last && w1 >= w0 + 10 && w1 <= d.len() && d[w1 - 1] == 0x80 && u32at(d, w1 - 10) == Some(0) {
        tag = u32at(d, w1 - 6);
    }
    (tag.filter(|&t| t != 0), surf_id(&w[w0.min(w.len())..]))
}

/// The first `mo<Kind>SurfIdRep_c,<feature>,<local>,...` string (`ff fe ff <len>` + UTF-16) in `w`.
fn surf_id(w: &[u8]) -> Option<SurfId> {
    let mut i = 0;
    while let Some(at) = find(w, &[0xff, 0xfe, 0xff], i) {
        i = at + 1;
        let Some(&len) = w.get(at + 3) else { break };
        let Some(raw) = w.get(at + 4..at + 4 + 2 * len as usize) else { continue };
        let units: Vec<u16> = raw.chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]])).collect();
        let Ok(s) = String::from_utf16(&units) else { continue };
        let text = s.trim().trim_end_matches(',').trim();
        let mut parts = text.split(',');
        let Some(kind) = parts.next().and_then(|c| c.strip_suffix("SurfIdRep_c")) else { continue };
        let Some(feature) = parts.next().and_then(|v| v.trim().parse::<i64>().ok()) else { continue };
        let local = parts.next().and_then(|v| v.trim().parse::<i64>().ok());
        return Some(SurfId { kind: kind.strip_prefix("mo").unwrap_or(kind).to_string(), feature, local, text: text.to_string() });
    }
    None
}

/// Decode the face records of a `DisplayLists` stream. `display.none` when it holds no face record.
pub fn decode(d: &[u8], limits: &Limits) -> R<DisplayMesh> {
    let mut recs: Vec<Rec> = vec![];
    let mut polylines = 0usize;
    let mut i = 8usize;
    while let Some(q) = find(d, &U32S, i) {
        match record_at(d, q) {
            Some(r) => {
                i = r.end.max(q + 1);
                if r.tri == 0 {
                    polylines += 1;
                } else if f32s(d, r.pos, 3 * r.n).all(f32::is_finite) {
                    recs.push(r);
                }
            }
            None => i = q + 1,
        }
    }
    if recs.is_empty() {
        return Err(SldprtError::new("display.none", "the display list holds no face tessellation (the file was saved without one, or in a layout this reader does not know)"));
    }
    if recs.len() > limits.max_faces {
        return Err(SldprtError::new("limit.faces", format!("the display list has {} faces, limit {}", recs.len(), limits.max_faces)));
    }
    // (checked sums: the counts are the file's; refused before anything is allocated for the mesh)
    let verts: Option<usize> = recs.iter().try_fold(0usize, |a, r| a.checked_add(r.n));
    let tris: Option<usize> = recs.iter().try_fold(0usize, |a, r| a.checked_add(r.tri));
    let (Some(verts), Some(tris)) = (verts.filter(|&v| v <= limits.max_mesh_verts), tris.filter(|&t| t <= limits.max_mesh_verts)) else {
        return Err(SldprtError::new("limit.mesh", format!("the display mesh has {} vertices and {} triangles, limit {} of each", verts.map_or("too many".into(), |v| v.to_string()), tris.map_or("too many".into(), |t| t.to_string()), limits.max_mesh_verts)));
    };
    let mut m = DisplayMesh { positions: Vec::with_capacity(3 * verts), normals: Vec::with_capacity(3 * verts), indices: Vec::with_capacity(3 * tris), faces: Vec::with_capacity(recs.len()), polylines, flipped: 0 };
    // the faces end where the body properties start
    let faces_end = find(d, b"uoBodyPropInfo_c", recs.last().map_or(0, |r| r.end)).unwrap_or(d.len());
    for (k, r) in recs.iter().enumerate() {
        let base = (m.positions.len() / 3) as u32;
        let first = (m.indices.len() / 3) as u32;
        m.positions.extend(f32s(d, r.pos, 3 * r.n).map(|v| v * 1000.0));
        m.normals.extend(f32s(d, r.nrm, 3 * r.n).map(|v| if v.is_finite() { v } else { 0.0 }));
        let mut b = base;
        for &l in &r.lens {
            for j in 0..l.saturating_sub(2) {
                let (a, c) = if j % 2 == 1 { (b + j + 1, b + j) } else { (b + j, b + j + 1) };
                m.indices.extend_from_slice(&[a, c, b + j + 2]);
            }
            b += l;
        }
        // the strip rule gives the winding of the stored normals; a face where it does not is turned round
        let (mut with, mut against) = (0usize, 0usize);
        for t in m.indices[3 * first as usize..].chunks_exact(3) {
            let [p0, p1, p2] = [t[0], t[1], t[2]].map(|i| m.point(i));
            let g = cross(sub(p1, p0), sub(p2, p0));
            let n: [f64; 3] = [0, 1, 2].map(|c| t.iter().map(|&i| m.normals[3 * i as usize + c] as f64).sum());
            let s = dot(g, n);
            if s > 0.0 {
                with += 1;
            } else if s < 0.0 {
                against += 1;
            }
        }
        if against > with {
            for t in m.indices[3 * first as usize..].chunks_exact_mut(3) {
                t.swap(1, 2);
            }
            m.flipped += 1;
        }
        let last = k + 1 == recs.len();
        let w1 = if last { faces_end } else { recs[k + 1].start };
        let (tag, surf_id) = label(d, r.end, w1.max(r.end), last);
        m.faces.push(DisplayFace { tag, surf_id, first, count: r.tri as u32, first_vertex: base, vertices: r.n as u32 });
    }
    Ok(m)
}

/// The cheap check of a display mesh against what else the file states without its geometry being read.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Check {
    /// What was compared, with the numbers, and what the mesh does not say.
    pub notes: Vec<String>,
    /// Set when the file itself says the display list is older than the model (the update stamps differ): the reason, in words.
    pub stale: Option<String>,
}

/// The update stamps of a file: the model's (`ModelStamps`: `u32 time | u32 stamp | u32`) and the one the display list was
/// written at (`_DL_VERSION_<n>/DLUpdateStamp`: `u32 stamp | u16`). In every public sample the two are equal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stamps {
    pub model: u32,
    pub display: u32,
}

/// What can be said about the mesh without reading the geometry.
///
/// * The update stamps: a display list written at another stamp than the model's is older than the model (`stale`).
/// * SolidWorks' stored mass properties of the saved configuration (volume, surface area, centre of mass) against the
///   mesh. They are written when someone asks for them and are often older than the model themselves (on the public
///   samples they disagree with meshes that match the imported body face for face), so a disagreement is a note, not `stale`.
pub fn check(mesh: &DisplayMesh, mass: Option<&SwMassProps>, stamps: Option<Stamps>) -> Check {
    let mut out = Check::default();
    match stamps {
        Some(s) if s.model != s.display => {
            out.stale = Some(format!("the display list was written at update stamp {} and the model is at {}: the mesh is older than the model and may differ from it", s.display, s.model));
        }
        Some(s) => out.notes.push(format!("the display list carries the model's update stamp ({})", s.model)),
        None => out.notes.push("the file has no update stamps: whether the mesh is as new as the model is not known".into()),
    }
    let unlabelled = mesh.faces.iter().filter(|f| f.tag.is_none() && f.surf_id.is_none()).count();
    if unlabelled > 0 {
        out.notes.push(format!("{unlabelled} of {} faces have no label", mesh.faces.len()));
    }
    let mut keys: Vec<(Option<u32>, Option<&str>)> = mesh.faces.iter().filter(|f| f.tag.is_some() || f.surf_id.is_some()).map(|f| (f.tag, f.surf_id.as_ref().map(|s| s.text.as_str()))).collect();
    let labelled = keys.len();
    keys.sort_unstable();
    keys.dedup();
    if keys.len() < labelled {
        out.notes.push(format!("{} faces share their label with another face: match those by their order as well", labelled - keys.len()));
    }
    if mesh.polylines > 0 {
        out.notes.push(format!("{} polyline records (cosmetic threads) are not in the mesh", mesh.polylines));
    }
    if mesh.flipped > 0 {
        out.notes.push(format!("{} faces had their triangles turned round to agree with the stored normals", mesh.flipped));
    }
    let Some(sw) = mass else {
        out.notes.push("the file stores no mass properties for the saved configuration: the mesh could not be checked against them".into());
        return out;
    };
    let m = mesh.measure();
    let mut off: Vec<String> = vec![];
    // stored values are rounded to six decimals of the SI unit: 1000 mm^3, 1 mm^2, 0.001 mm
    let (vol, area) = (sw.volume_m3 * 1e9, sw.area_m2 * 1e6);
    if vol >= 20_000.0 {
        let rel = (m.volume_mm3 - vol) / vol;
        out.notes.push(format!("volume: mesh {:.0} mm^3, stored {:.0} mm^3 ({:+.2} %)", m.volume_mm3, vol, 100.0 * rel));
        if (m.volume_mm3 - vol).abs() > 0.01 * vol + 600.0 {
            off.push(format!("volume {:+.1} %", 100.0 * rel));
        }
    } else {
        out.notes.push(format!("volume: mesh {:.0} mm^3; the stored volume ({:.0} mm^3) is rounded too coarsely to compare", m.volume_mm3, vol));
    }
    if area >= 100.0 {
        let rel = (m.area_mm2 - area) / area;
        out.notes.push(format!("area: mesh {:.0} mm^2, stored {:.0} mm^2 ({:+.2} %)", m.area_mm2, area, 100.0 * rel));
        if (m.area_mm2 - area).abs() > 0.01 * area + 2.0 {
            off.push(format!("area {:+.1} %", 100.0 * rel));
        }
    }
    if let Some(b) = mesh.bbox().filter(|_| vol >= 20_000.0 && m.volume_mm3 > 0.0) {
        let diag = (0..3).map(|k| (b[1][k] as f64 - b[0][k] as f64).powi(2)).sum::<f64>().sqrt();
        let dist = (0..3).map(|k| (m.centroid_mm[k] - 1000.0 * sw.com_m[k]).powi(2)).sum::<f64>().sqrt();
        out.notes.push(format!("centre of mass: mesh {:.3} mm from the stored one (box diagonal {:.1} mm)", dist, diag));
        if dist > 0.005 * diag + 0.01 {
            off.push(format!("centre of mass {dist:.2} mm away"));
        }
    }
    if !off.is_empty() {
        out.notes.push(format!("the mesh disagrees with the file's stored mass properties ({}): one of the two is older than the model, or the properties are overridden, or the part holds surface bodies", off.join(", ")));
    }
    out
}

/// What a part file gives before its geometry is read: the thumbnail, the display mesh and the check of the mesh.
#[derive(Debug, Clone)]
pub struct Preview {
    pub container: Kind,
    pub thumbnail: Option<SwThumbnail>,
    /// The mesh, or why there is none (`display.missing`: no stream; `display.none`: no face record; `limit.mesh`: more
    /// vertices or triangles than [`Limits::max_mesh_verts`]; `limit.faces`).
    pub mesh: Result<DisplayMesh, SldprtError>,
    /// `_DL_VERSION_<n>` of the file (9000, 11000, 15000).
    pub dl_version: Option<u32>,
    pub mass: Option<SwMassProps>,
    pub stamps: Option<Stamps>,
    pub check: Check,
}

fn wanted(name: &str) -> bool {
    name.ends_with("DisplayLists") || name == "PreviewPNG" || name.starts_with("_DL_VERSION_") || name == "ModelStamps" || name == "docProps/ISolidWorksInformation.xml" || name == "swXmlContents/Features"
}

/// Read the preview of a part file. Only the streams it needs are inflated (the display list, the PNG and two small
/// property streams), so the Parasolid transmit is never touched. An error only when the file is not a container.
pub fn preview(bytes: &[u8]) -> R<Preview> {
    preview_with(bytes, &Limits::default())
}

pub fn preview_with(bytes: &[u8], limits: &Limits) -> R<Preview> {
    let mut c = container::open_only(bytes, limits, &wanted)?;
    if c.kind == Kind::Modern && c.stream("DisplayLists").is_none() {
        c = container::open_only_every_marker(bytes, limits, &wanted)?;
    }
    Ok(preview_of(&c, limits))
}

/// The preview from an opened container (one that holds at least the streams [`preview`] reads).
pub fn preview_of(c: &Container, limits: &Limits) -> Preview {
    let m = meta::read(c, limits);
    let dl_version = c.streams.iter().filter_map(|s| s.name.strip_prefix("_DL_VERSION_")).filter_map(|r| r.split('/').next()?.parse::<u32>().ok()).max();
    let mesh = match c.data("DisplayLists", limits) {
        Some(d) => decode(&d, limits),
        None => Err(SldprtError::new(
            "display.missing",
            if c.kind == Kind::Ole2 { "the file has no display list stream this reader can decode (an OLE2 file of SolidWorks 2014 or earlier)" } else { "the file has no display list stream (Contents/DisplayLists)" },
        )),
    };
    let word = |name: &str, at: usize| c.stream(name).and_then(|s| u32at(&s.data, at));
    let stamps = word("ModelStamps", 4).zip(word("DLUpdateStamp", 0)).map(|(model, display)| Stamps { model, display });
    let check = mesh.as_ref().map(|x| check(x, m.mass.as_ref(), stamps)).unwrap_or_default();
    Preview { container: c.kind, thumbnail: m.thumbnail, mesh, dl_version, mass: m.mass, stamps, check }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn arr(out: &mut Vec<u8>, elem: u32, ty: u32, n: u32) {
        for v in [elem, ty, 2, n] {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }

    /// A face record of the given strips (vertices in metres, one normal for all) with a version-11000 trailer.
    fn face(out: &mut Vec<u8>, strips: &[&[[f32; 3]]], normal: [f32; 3], tag: u32, surf: Option<&str>) {
        let n: usize = strips.iter().map(|s| s.len()).sum();
        let tris: usize = strips.iter().map(|s| s.len() - 2).sum();
        out.extend_from_slice(&[0x38, 0x80]);
        out.extend_from_slice(&(tris as u32).to_le_bytes());
        out.extend_from_slice(&(strips.len() as u32).to_le_bytes());
        arr(out, 4, 8, strips.len() as u32);
        for s in strips {
            out.extend_from_slice(&(s.len() as u32).to_le_bytes());
        }
        arr(out, 12, 100, n as u32);
        for p in strips.iter().flat_map(|s| s.iter()) {
            out.extend(p.iter().flat_map(|v| v.to_le_bytes()));
        }
        arr(out, 12, 100, n as u32);
        for _ in 0..n {
            out.extend(normal.iter().flat_map(|v| v.to_le_bytes()));
        }
        // trailer: edge ids, a box, then the anchor arrays, the uv flag, 12 zero bytes, the tag, a direction, a type code
        arr(out, 4, 8, 2);
        out.extend_from_slice(&[7, 0, 0, 0, 9, 0, 0, 0]);
        out.extend_from_slice(&[0u8; 80]);
        out.extend_from_slice(&1u32.to_le_bytes());
        arr(out, 8, 100, 0);
        out.extend_from_slice(&1u32.to_le_bytes());
        arr(out, 12, 100, 0);
        arr(out, 12, 100, 0);
        out.extend_from_slice(&[0u8; 16]);
        out.extend_from_slice(&tag.to_le_bytes());
        out.extend_from_slice(&[0u8; 24]);
        out.extend_from_slice(&4001u32.to_le_bytes());
        out.extend_from_slice(&[0u8; 40]);
        if let Some(s) = surf {
            out.extend_from_slice(&[0xff, 0xfe, 0xff, s.encode_utf16().count() as u8]);
            out.extend(s.encode_utf16().flat_map(|u| u.to_le_bytes()));
        }
        out.extend_from_slice(&[0u8; 6]);
    }

    /// A box `a x b x c` metres from the origin as six faces of one strip each, outward.
    fn box_stream(a: f32, b: f32, c: f32, surf: bool) -> Vec<u8> {
        let mut d = b"....uoTempFaceTessData_c".to_vec();
        let quads: [([[f32; 3]; 4], [f32; 3]); 6] = [
            ([[0., 0., 0.], [0., b, 0.], [a, 0., 0.], [a, b, 0.]], [0., 0., -1.]),
            ([[0., 0., c], [a, 0., c], [0., b, c], [a, b, c]], [0., 0., 1.]),
            ([[0., 0., 0.], [a, 0., 0.], [0., 0., c], [a, 0., c]], [0., -1., 0.]),
            ([[0., b, 0.], [0., b, c], [a, b, 0.], [a, b, c]], [0., 1., 0.]),
            ([[0., 0., 0.], [0., 0., c], [0., b, 0.], [0., b, c]], [-1., 0., 0.]),
            ([[a, 0., 0.], [a, b, 0.], [a, 0., c], [a, b, c]], [1., 0., 0.]),
        ];
        for (k, (q, n)) in quads.iter().enumerate() {
            let s = format!("moFromSktEntSurfIdRep_c,32,{k}, \n");
            face(&mut d, &[&q[..]], *n, 100 + k as u32, surf.then_some(s.as_str()));
        }
        d.extend_from_slice(b"\xff\xff\x01\x00\x10\x00uoBodyPropInfo_c");
        d
    }

    #[test]
    fn a_box_of_strips_is_a_closed_outward_mesh_in_millimetres() {
        let m = decode(&box_stream(0.01, 0.02, 0.03, false), &Limits::default()).unwrap();
        assert_eq!((m.faces.len(), m.triangles(), m.positions.len(), m.flipped, m.polylines), (6, 12, 72, 0, 0));
        assert_eq!(m.bbox().unwrap(), [[0.0, 0.0, 0.0], [10.0, 20.0, 30.0]]);
        let q = m.measure();
        assert!((q.volume_mm3 - 6000.0).abs() < 1e-2 && (q.area_mm2 - 2200.0).abs() < 1e-2, "{q:?}");
        assert!((0..3).all(|k| (q.centroid_mm[k] - [5.0, 10.0, 15.0][k]).abs() < 1e-3), "{q:?}");
        for (k, f) in m.faces.iter().enumerate() {
            assert_eq!((f.tag, f.surf_id.as_ref(), f.first, f.count, f.first_vertex, f.vertices), (Some(100 + k as u32), None, 2 * k as u32, 2, 4 * k as u32, 4));
        }
    }

    #[test]
    fn strip_winding_alternates_and_a_face_against_its_normals_is_turned() {
        // one strip of five vertices in the plane z = 0, normals +z: three triangles, all counter-clockwise from +z
        let strip: [[f32; 3]; 5] = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [1., 1., 0.], [0., 2., 0.]];
        let mut d = b"........".to_vec();
        face(&mut d, &[&strip[..]], [0., 0., 1.], 5, None);
        let m = decode(&d, &Limits::default()).unwrap();
        assert_eq!(m.indices, vec![0, 1, 2, 2, 1, 3, 2, 3, 4]);
        assert_eq!(m.flipped, 0);
        // the same strip stored with normals -z: the triangles are turned to face -z
        let mut d = b"........".to_vec();
        face(&mut d, &[&strip[..]], [0., 0., -1.], 5, None);
        let m = decode(&d, &Limits::default()).unwrap();
        assert_eq!((m.indices.as_slice(), m.flipped), (&[0, 2, 1, 2, 3, 1, 2, 4, 3][..], 1));
    }

    #[test]
    fn labels_tag_and_persistent_reference() {
        let m = decode(&box_stream(0.01, 0.01, 0.01, true), &Limits::default()).unwrap();
        let s = m.faces[3].surf_id.clone().unwrap();
        assert_eq!((s.kind.as_str(), s.feature, s.local, s.text.as_str()), ("FromSktEnt", 32, Some(3), "moFromSktEntSurfIdRep_c,32,3"));
        assert_eq!(m.faces[3].tag, Some(103));
        // a face whose trailer is not the known layout keeps no tag from inside it: the closing u32 of the record is taken
        let strip: [[f32; 3]; 3] = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]];
        let mut d = b"........".to_vec();
        for tag in [41u32, 42] {
            d.extend_from_slice(&[0x38, 0x80]);
            d.extend_from_slice(&1u32.to_le_bytes());
            d.extend_from_slice(&1u32.to_le_bytes());
            arr(&mut d, 4, 8, 1);
            d.extend_from_slice(&3u32.to_le_bytes());
            for _ in 0..2 {
                arr(&mut d, 12, 100, 3);
                d.extend(strip.iter().flatten().flat_map(|v| v.to_le_bytes()));
            }
            d.extend_from_slice(&[9u8; 20]);
            d.extend_from_slice(&0u32.to_le_bytes());
            d.extend_from_slice(&tag.to_le_bytes());
        }
        let m = decode(&d, &Limits::default()).unwrap();
        assert_eq!(m.faces.iter().map(|f| f.tag).collect::<Vec<_>>(), vec![Some(41), None]);
    }

    #[test]
    fn polylines_are_passed_over_and_garbage_is_refused() {
        let mut d = box_stream(0.01, 0.01, 0.01, false);
        // a polyline record: triangle count 0, one strip of four points
        d.extend_from_slice(&0u32.to_le_bytes());
        d.extend_from_slice(&1u32.to_le_bytes());
        arr(&mut d, 4, 8, 1);
        d.extend_from_slice(&4u32.to_le_bytes());
        arr(&mut d, 12, 100, 4);
        d.extend_from_slice(&[0u8; 48]);
        let m = decode(&d, &Limits::default()).unwrap();
        assert_eq!((m.faces.len(), m.polylines), (6, 1));
        let lim = Limits::default();
        assert_eq!(decode(&[], &lim).unwrap_err().code, "display.none");
        assert_eq!(decode(b"uoTempFaceTessData_c with no records", &lim).unwrap_err().code, "display.none");
        // cut anywhere, and with any byte changed: an error or a mesh, never a panic, and indices stay inside the vertices
        let full = box_stream(0.01, 0.02, 0.03, true);
        for cut in (0..full.len()).step_by(7) {
            let _ = decode(&full[..cut], &lim);
        }
        for at in (0..full.len()).step_by(3) {
            let mut x = full.clone();
            x[at] ^= 0xff;
            if let Ok(m) = decode(&x, &lim) {
                assert!(m.indices.iter().all(|&i| (i as usize) < m.positions.len() / 3));
            }
        }
        assert_eq!(decode(&full, &Limits { max_faces: 5, ..Limits::default() }).unwrap_err().code, "limit.faces");
        // the box has 24 vertices and 12 triangles: refused one under either count, read at the count itself
        let cap = |n: usize| decode(&full, &Limits { max_mesh_verts: n, ..Limits::default() });
        let e = cap(23).unwrap_err();
        assert_eq!(e.code, "limit.mesh");
        assert!(e.message.contains("24 vertices and 12 triangles, limit 23"), "{e}");
        assert_eq!(cap(11).unwrap_err().code, "limit.mesh");
        assert_eq!(cap(24).unwrap().triangles(), 12);
    }

    #[test]
    fn face_areas_and_the_ratio_against_a_readers_faces() {
        let m = decode(&box_stream(0.01, 0.02, 0.03, false), &Limits::default()).unwrap();
        let a = m.face_areas();
        assert!(a.iter().zip([200.0, 200.0, 300.0, 300.0, 600.0, 600.0]).all(|(x, y)| (x - y).abs() < 1e-3), "{a:?}");
        // a reader whose face 104 is the wrong band (2.06 times the area), with a face the mesh lacks and a tag given twice
        let reader = [(100, 200.0), (101, 201.0), (104, 1236.0), (105, 600.0), (999, 5.0), (102, 300.0), (102, 300.0)].map(|(t, a)| (FaceKey::Tag(t), a));
        let r = m.area_ratios(&reader);
        assert_eq!(r.iter().map(|x| x.label).collect::<Vec<_>>(), [100, 101, 104, 105].map(FaceKey::Tag));
        let out: Vec<&AreaRatio> = r.iter().filter(|x| x.is_outlier()).collect();
        assert_eq!((out.len(), out[0].label), (1, FaceKey::Tag(104)));
        assert!((out[0].ratio - 2.06).abs() < 1e-3 && out[0].warning().unwrap().starts_with("WARNING: face F104 has 2.06 times the area"));
        assert!(r[1].warning().is_none() && AreaRatio { label: FaceKey::Tag(1), mesh_mm2: 10.0, reader_mm2: 4.0, ratio: 0.4 }.is_outlier());
        // by the persistent reference, where the file writes one
        let m = decode(&box_stream(0.01, 0.02, 0.03, true), &Limits::default()).unwrap();
        let r = m.area_ratios(&[(FaceKey::SurfId { feature: 32, local: Some(5) }, 630.0), (FaceKey::SurfId { feature: 33, local: Some(5) }, 1.0)]);
        assert_eq!((r.len(), r[0].label.to_string().as_str()), (1, "5 of feature 32"));
        assert!((r[0].ratio - 1.05).abs() < 1e-6 && !r[0].is_outlier());
    }

    #[test]
    fn the_check_reports_the_stamps_and_the_stored_mass_properties() {
        let m = decode(&box_stream(0.1, 0.1, 0.1, false), &Limits::default()).unwrap();
        let sw = |vol: f64, area: f64, com: f64| SwMassProps { com_m: [com; 3], volume_m3: vol, area_m2: area, mass_kg: 1.0 };
        let same = Some(Stamps { model: 326, display: 326 });
        let ok = check(&m, Some(&sw(0.001, 0.06, 0.05)), same);
        assert_eq!(ok.stale, None, "{:?}", ok.notes);
        assert!(ok.notes.iter().any(|n| n.starts_with("volume: mesh 1000000 mm^3, stored 1000000 mm^3")), "{:?}", ok.notes);
        assert!(!ok.notes.iter().any(|n| n.contains("disagrees")), "{:?}", ok.notes);
        // the display list was written before the model's last update: stale
        let old = check(&m, Some(&sw(0.001, 0.06, 0.05)), Some(Stamps { model: 65458, display: 65308 }));
        assert!(old.stale.as_deref().is_some_and(|s| s.contains("65308") && s.contains("65458")), "{old:?}");
        // stored mass properties that disagree are a note (they are often older than the model themselves)
        let off = check(&m, Some(&sw(0.0012, 0.068, 0.05)), same);
        assert!(off.stale.is_none() && off.notes.iter().any(|n| n.contains("disagrees") && n.contains("volume -16.7 %") && n.contains("area")), "{off:?}");
        // nothing stored: said, not flagged
        let none = check(&m, None, None);
        assert!(none.stale.is_none() && none.notes.iter().any(|n| n.contains("could not be checked")) && none.notes.iter().any(|n| n.contains("no update stamps")));
    }
}
