//! The faces of a closed shell bound a region, so their vector areas (the integral of the outward normal over each face) sum
//! to zero whatever the shape and wherever the origin. The open sum `c` is what the shell's volume depends on the origin
//! by: moved by `d`, the volume integral changes by `d . c / 3`. Across the shell's own size `D` (its box diagonal) the
//! volume is therefore only defined to `U = D |c| / (3 |V|)` of itself. A shell with `U` over [`CLOSURE_VOL`] is reported:
//! a witness, independent of the display mesh and of how the faces were built, that the faces' boundary integrals enclose
//! one region. `U` does not depend on where the body is (no allowance grows with the distance from the origin), nor on its
//! scale.
//!
//! The open sum of a sound body is not small against its area (fitted sections of booleans leave 1e-8 to 1e-5 of it, a
//! contact snapped shut on some faces and not others leaves gap times width), but what it leaves of the volume is: over the
//! last-stand corpus's bodies that ci/main validates and the bench accepts, `U` is at most 3.7e-4 (99.9 % under 1.9e-4); the
//! one above, 1.4e-2, is a ring 0.35 % light. Thin rings whose volume is wrong (a torus less a concentric sphere, 0.36 % to
//! 1620 % over, at the origin, turned or far away) have `U` from 4.3e-3 up. The bound, 1e-3, sits between.
//! It cannot see a body that is wrong but consistent (a slab missing from every face alike), nor a small error in a big body:
//! narrow faces are held to their width by the edge check, and the mesh to the exact areas by the area witness.
//! Only shells of analytic faces (plane, cylinder, cone, sphere, torus) are measured: a free-form face's integral is costly
//! and its fit error belongs to its own tolerance.
use crate::Issue;
use ck_geom::surface::Surface;
use ck_topo::body::{Body, FaceId};

/// The bound on `U`, how far the open sum leaves the shell's volume undefined across its size, relative to the volume.
pub const CLOSURE_VOL: f64 = 1e-3;

/// The closure of one closed shell.
#[derive(Debug, Clone, Copy)]
pub struct Closure {
    /// |sum of the faces' vector areas|
    pub open: f64,
    /// the shell's area (sum of the faces' areas)
    pub area: f64,
    /// the shell's volume (signed, about the centre of its box) and the diagonal of that box
    pub volume: f64,
    pub size: f64,
    pub faces: usize,
}

impl Closure {
    /// `U`: how far the open sum leaves the volume undefined across the shell's size, relative to the volume.
    pub fn volume_shift(&self) -> f64 {
        self.open * self.size / (3.0 * self.volume.abs())
    }
    /// Whether the shell fails to close: `U` over [`CLOSURE_VOL`] (or no volume to measure it against).
    pub fn fails(&self) -> bool {
        !(self.volume_shift() <= CLOSURE_VOL)
    }
}

/// The closure of the closed shell made of `faces` (a component of the body, [`ck_topo::region::components`]); `None` when it
/// is open, or has a face that is not analytic.
pub fn closure(b: &Body, faces: &[FaceId]) -> Option<Closure> {
    if faces.is_empty() || !faces.iter().all(|&f| matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. })) {
        return None;
    }
    let mut edges: Vec<ck_topo::body::EdgeId> = vec![];
    for &f in faces {
        for e in b.face_edges(f) {
            if b.edge_coedges(e).len() != 2 {
                return None;
            }
            if !edges.contains(&e) {
                edges.push(e);
            }
        }
    }
    let (lo, hi) = b.bbox_of_faces(faces);
    let ctr = (lo + hi) * 0.5;
    let (mut v, mut area, mut volume) = ([0.0f64; 3], 0.0f64, 0.0f64);
    for &f in faces {
        // (the normal, the area element and the moment of a cylinder or cone are polynomials in v: the tabulated path)
        let r = ck_topo::mass::face_integral_vpoly::<5>(b, f, 1, &|p, n| [n.x, n.y, n.z, n.len(), (p - ctr).dot(n) / 3.0]);
        for k in 0..3 {
            v[k] += r[k];
        }
        area += r[3].abs();
        volume += r[4];
    }
    let open = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    let size = (hi - lo).len();
    (open.is_finite() && area.is_finite() && volume.is_finite()).then_some(Closure { open, area, volume, size, faces: faces.len() })
}

pub fn check(b: &Body, ctl: &crate::Ctl, out: &mut Vec<Issue>) {
    for comp in ck_topo::region::components(b) {
        if ctl.poll() {
            return;
        }
        let Some(c) = closure(b, &comp) else { continue };
        if c.fails() {
            out.push(Issue {
                code: "VECTOR_AREA_OPEN",
                entity: format!("lump#{}", b.lump_index(b.face_lump(comp[0]))),
                detail: format!(
                    "the vector areas of the {} faces of a closed shell sum to {:.3e} ({:.2e} of their area {:.4e}), which leaves the volume {:.4e} undefined by {:.1e} of itself across the shell (at most {:.0e}): the faces' boundary integrals do not enclose one region",
                    c.faces,
                    c.open,
                    c.open / c.area,
                    c.area,
                    c.volume,
                    c.volume_shift(),
                    CLOSURE_VOL
                ),
            });
        }
    }
}
