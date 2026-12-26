//! The sides of a mate record in `Contents/Config-N-MatesList`: each side's stored component placement and its geometry in
//! the top assembly's coordinates.
//!
//! Format facts from the Mitcad project's SolidWorks reader (github.com/mitcad/Mitcad, MIT, commit 222893b8,
//! `core/sldprt/README.md` section "Mates" and the module documentation of `core/sldprt/src/mates.rs`); re-implemented here
//! from that description, no code copied (THIRD_PARTY.md). The layouts were then checked against the bytes of real
//! assemblies (trees of `swVersion` 15000; side records stamped 7000, 8000, 11000, 15000 and 36000), kept outside the
//! repository; where the real bytes differ from the description, the real bytes win and the difference is noted below. Our
//! fixtures stay synthetic, written to the layout as found. Nothing read here is used unless an independent check confirms it
//! ([`crate::joints`]: the placements must be the ones the component tree gives the component and its top-level component,
//! and the two sides' geometry must satisfy the mate).
//!
//! A side ("entity") ends with an anchor:
//!
//! * two placements: `01 00 r`, nine `f64` (a rotation, rows as in `COMPINSTANCETREE`'s `swTransform`) when `r` is 1, then
//!   the translation (three `f64`, metres) and the scale `1.0`; a byte `00` between the two. Mitcad describes them as two
//!   copies of the component's placement. In the files we checked they differ whenever the component sits in a
//!   sub-assembly: the first is the component's own placement in the top assembly, the second the placement of the
//!   top-level component it belongs to (the sub-assembly); for a top-level component the two are equal;
//! * up to 8 zero bytes, then nine bytes that are zero except the second (some files set it to 3, 4, 8, `0x33`, `0x3e`);
//! * `u32` mate number (the record's feature id; −12345 in some files, whose sides belong to the mate before); in newer
//!   files one more `u32` (the side's own entity number, counting up through the file); `u32` side number, `u32` kind word
//!   (below 16, meaning not known), `u32` version (5000 to 40000, a multiple of 1000).
//!
//! Records without a placement (13000 / 14000 files): −12345 three times, the kind word and the version.
//!
//! The geometry follows the anchor at once (older files) or 8 to 16 bytes on (12 in the 7000 to 15000 files we checked);
//! metres, top assembly coordinates:
//!
//! * face or axis: four `f64` (the face's extent), a point, a unit direction; then for a plane its frame (`01` and nine `f64`,
//!   or `00`; three `f64`; `1.0`); for a cylinder, circle or axis its radius and a byte `00`/`01`; for a cone (extent ending
//!   `1, -1`) its half-angle, its radius and a byte `00`/`01`;
//! * a line: `0`, its length, its start, its direction;
//! * an axis after a run of at least eight `ff` bytes and six more: point, direction, radius;
//! * a point: three `f64`, then the end of the mate (16 zero bytes and a string) or three class tags and `02 00`;
//! * a Parasolid piece (a wire of one edge): not read here.
//!
//! Other byte offsets (Mitcad tries every one up to 24) are not tried: such a side is reported unread, with its version.
//!
//! Newer files (13000 and up) also write, before a mate's placed sides, a record per side without a placement (−12345 three
//! times) after the side's `instance@assembly` name, with the same geometry: [`crate::joints`] takes a placed side's name
//! from the one such record whose geometry is the same.
//! Never panics; every read is bounds checked.

use crate::container::MARKER;

/// The mate number some files write in their sides (−12345).
pub const UNSET: u32 = 0xffff_cfc7;

/// Most sides kept per mate record.
pub const MAX_SIDES: usize = 16;

/// A side's geometry, millimetres, top assembly coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SideGeom {
    Plane { point: [f64; 3], normal: [f64; 3] },
    /// A cylinder, cone, circle or axis: its axis (and radius, not used).
    Axis { point: [f64; 3], direction: [f64; 3], radius: f64 },
    Line { point: [f64; 3], direction: [f64; 3] },
    Point { point: [f64; 3] },
}

/// One side of a mate.
#[derive(Debug, Clone, PartialEq)]
pub struct Side {
    /// Offset of the anchor in the stream.
    pub at: usize,
    /// Mate number the side carries ([`UNSET`] when the file writes −12345).
    pub mate: u32,
    /// Side number (0 for a record without a placement).
    pub number: u32,
    /// The kind word (meaning not decoded).
    pub kind_word: u32,
    /// SolidWorks version the record was written with.
    pub version: u32,
    /// The component's placement (4x4, row-major, column vectors, mm), when stored; `None` for a record without one.
    pub placement: Option<[f64; 16]>,
    /// The second stored placement: the top-level component's (the sub-assembly the component is in, or the component
    /// itself when it is not in one).
    pub top_placement: Option<[f64; 16]>,
    /// The first `instance@assembly` name before the anchor (newer files), as written.
    pub name: Option<String>,
    /// The geometry, or why it was not read.
    pub geometry: Result<SideGeom, String>,
    /// Bytes between the anchor and the geometry.
    pub offset: usize,
}

fn u32_at(d: &[u8], p: usize) -> Option<u32> {
    Some(u32::from_le_bytes(d.get(p..p.checked_add(4)?)?.try_into().ok()?))
}

fn f64_at(d: &[u8], p: usize) -> Option<f64> {
    Some(f64::from_le_bytes(d.get(p..p.checked_add(8)?)?.try_into().ok()?))
}

fn f64s<const N: usize>(d: &[u8], p: usize) -> Option<[f64; N]> {
    let mut out = [0.0; N];
    for (i, o) in out.iter_mut().enumerate() {
        *o = f64_at(d, p + 8 * i)?;
        if !o.is_finite() {
            return None;
        }
    }
    Some(out)
}

fn version_ok(v: u32) -> bool {
    v.is_multiple_of(1000) && (5000..=40000).contains(&v)
}

/// A placement (`01 00 r [9 f64] 3 f64 1.0`) at `s`: the 16 numbers as `swTransform` writes them (metres) and its end.
fn placement_at(d: &[u8], s: usize) -> Option<([f64; 16], usize)> {
    if *d.get(s)? != 1 || *d.get(s + 1)? != 0 || *d.get(s + 2)? > 1 {
        return None;
    }
    let mut p = s + 3;
    let mut rot = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    if d[s + 2] == 1 {
        rot = f64s::<9>(d, p)?;
        if rot.iter().any(|v| v.abs() > 1.000_001) {
            return None;
        }
        p += 72;
    }
    let t = f64s::<3>(d, p)?;
    if t.iter().any(|v| v.abs() >= 1e4) || f64_at(d, p + 24)? != 1.0 {
        return None;
    }
    let mut x = [0.0; 16];
    for r in 0..3 {
        for c in 0..3 {
            x[4 * r + c] = rot[3 * r + c];
        }
    }
    x[12..15].copy_from_slice(&t);
    x[15] = 1.0;
    Some((x, p + 32))
}

/// Row-vector placement (metres, `swTransform` order) to the column-vector matrix in millimetres.
pub fn to_mm(f: &[f64; 16]) -> [f64; 16] {
    let mut m = [0.0; 16];
    for r in 0..3 {
        for c in 0..3 {
            m[r * 4 + c] = f[c * 4 + r];
        }
        m[r * 4 + 3] = f[12 + r] * 1000.0;
    }
    m[15] = 1.0;
    m
}

/// The two placements stored before the zero run at `zeros` (up to 8 more zero bytes between): `(first, second)`.
fn placement_before(d: &[u8], zeros: usize) -> Option<([f64; 16], [f64; 16])> {
    for s in zeros.saturating_sub(260)..zeros {
        let Some((x, end)) = placement_at(d, s) else { continue };
        if d.get(end) != Some(&0) {
            continue;
        }
        let Some((y, end2)) = placement_at(d, end + 1) else { continue };
        if end2 <= zeros && zeros - end2 <= 8 && d[end2..zeros].iter().all(|b| *b == 0) {
            return Some((x, y));
        }
    }
    None
}

fn is_unit(v: [f64; 3]) -> bool {
    ((v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt() - 1.0).abs() <= 1e-6
}

fn mm(v: [f64; 3]) -> [f64; 3] {
    [v[0] * 1000.0, v[1] * 1000.0, v[2] * 1000.0]
}

/// A plane's frame at `q`: `01` and nine `f64`, or `00`; three `f64`; `1.0`.
fn frame_at(d: &[u8], q: usize) -> bool {
    let n = match d.get(q) {
        Some(1) => 12,
        Some(0) => 3,
        _ => return false,
    };
    (0..n).all(|i| f64_at(d, q + 1 + 8 * i).is_some_and(|v| v.is_finite() && v.abs() < 1e4)) && f64_at(d, q + 1 + 8 * n) == Some(1.0)
}

/// The byte offsets of the geometry after an anchor: at once (Mitcad, older files), or 8 to 16 bytes on. Real 15000 files
/// put it 12 bytes on; 4 bytes on, which Mitcad also lists, found a different (part-local) copy of the face in every real
/// side it matched (none agreed with the side's named copy), so it is not tried.
const OFFSETS: [usize; 4] = [0, 8, 12, 16];

/// The geometry after an anchor ending at `g`, and the offset it was found at.
fn geometry_after(d: &[u8], g: usize, version: u32) -> (Result<SideGeom, String>, usize) {
    let window = d.get(g..(g + 80 + MARKER.len()).min(d.len())).unwrap_or(&[]);
    if window.windows(MARKER.len()).any(|w| w == MARKER) {
        return (Err(format!("the side's geometry is stored as a Parasolid piece, which is not read (version {version})")), 0);
    }
    for k in OFFSETS {
        let p = g + k;
        let Some(v) = f64s::<10>(d, p) else { continue };
        if !v[..7].iter().all(|x| x.abs() < 100.0) {
            continue;
        }
        let dir = [v[7], v[8], v[9]];
        if !is_unit(dir) {
            continue;
        }
        let point = mm([v[4], v[5], v[6]]);
        let after = p + 80;
        if frame_at(d, after) {
            return (Ok(SideGeom::Plane { point, normal: dir }), k);
        }
        if let (Some(angle), Some(r)) = (f64_at(d, after), f64_at(d, after + 8)) {
            if v[2] == 1.0 && v[3] == -1.0 && angle > 0.0 && angle < std::f64::consts::FRAC_PI_2 && r > 1e-6 && r < 100.0 && matches!(d.get(after + 16), Some(0 | 1)) {
                return (Ok(SideGeom::Axis { point, direction: dir, radius: r * 1000.0 }), k);
            }
        }
        if let Some(r) = f64_at(d, after) {
            if r > 1e-6 && r < 100.0 && matches!(d.get(after + 8), Some(0 | 1)) {
                return (Ok(SideGeom::Axis { point, direction: dir, radius: r * 1000.0 }), k);
            }
        }
    }
    for k in OFFSETS {
        let Some(v) = f64s::<8>(d, g + k) else { continue };
        let dir = [v[5], v[6], v[7]];
        if v[..5].iter().all(|x| x.abs() < 100.0) && v[0] == 0.0 && v[1] > 0.0 && is_unit(dir) {
            return (Ok(SideGeom::Line { point: mm([v[2], v[3], v[4]]), direction: dir }), k);
        }
    }
    // an axis after a run of eight or more ff bytes and six more bytes
    let window = d.get(g..(g + 80).min(d.len())).unwrap_or(&[]);
    if let Some(at) = window.windows(8).position(|w| w == [0xff; 8]) {
        let mut q = g + at + 8;
        while d.get(q) == Some(&0xff) {
            q += 1;
        }
        if let Some(v) = f64s::<7>(d, q + 6) {
            let dir = [v[3], v[4], v[5]];
            if v[..3].iter().all(|x| x.abs() < 100.0) && is_unit(dir) && v[6] > 1e-6 && v[6] < 100.0 {
                return (Ok(SideGeom::Axis { point: mm([v[0], v[1], v[2]]), direction: dir, radius: v[6] * 1000.0 }), q + 6 - g);
            }
        }
    }
    if let (Some(v), Some(tail)) = (f64s::<3>(d, g), d.get(g + 24..g + 43)) {
        let ends = tail[..16].iter().all(|b| *b == 0) && tail[16..19] == [0xff, 0xfe, 0xff];
        let tags = tail[1] & 0x80 != 0 && tail[3] & 0x80 != 0 && tail[5] & 0x80 != 0 && tail[6..8] == [2, 0];
        if v.iter().all(|x| x.abs() < 100.0) && (ends || tags) {
            return (Ok(SideGeom::Point { point: mm(v) }), 0);
        }
    }
    (Err(format!("the side's geometry is in a layout this reader does not know (version {version})")), 0)
}

/// The first `x@y` string in `d[from..to]` (no folder separators).
fn first_name(d: &[u8], from: usize, to: usize) -> Option<String> {
    let mut p = from;
    while p + 4 <= to.min(d.len()) {
        if d[p..p + 3] == [0xff, 0xfe, 0xff] {
            let n = d[p + 3] as usize;
            if n != 0xff {
                if let Some(b) = d.get(p + 4..p + 4 + 2 * n) {
                    let u: Vec<u16> = b.chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect();
                    let s = String::from_utf16_lossy(&u);
                    if s.contains('@') && !s.contains('\\') {
                        return Some(s);
                    }
                    p += 4 + 2 * n;
                    continue;
                }
            }
        }
        p += 1;
    }
    None
}

/// The sides recorded in `d[from..to]` (one mate record's span), in order.
pub fn sides_in(d: &[u8], from: usize, to: usize) -> Vec<Side> {
    let to = to.min(d.len());
    let mut out = vec![];
    let mut p = from;
    let mut previous = from;
    while p + 25 <= to && out.len() < MAX_SIDES {
        // a record without a placement: -12345 three times, the kind word, the version
        if d[p..p + 12].chunks(4).all(|w| w == UNSET.to_le_bytes()) {
            if let (Some(kind), Some(version)) = (u32_at(d, p + 12), u32_at(d, p + 16)) {
                if kind < 16 && version_ok(version) {
                    let g = p + 20;
                    let (geometry, offset) = geometry_after(d, g, version);
                    out.push(Side { at: p, mate: UNSET, number: 0, kind_word: kind, version, placement: None, top_placement: None, name: first_name(d, previous, p), geometry, offset });
                    previous = g;
                    p = g;
                    continue;
                }
            }
        }
        if d[p] != 0 || d[p + 2..p + 9].iter().any(|b| *b != 0) {
            p += 1;
            continue;
        }
        // the mate number, then (newer files) the side's entity number, then the side number, the kind word, the version
        let mut found = None;
        for extra in [4usize, 0] {
            let base = p + 9;
            let rest = base + 4 + extra;
            if let (Some(mate), Some(number), Some(kind), Some(version)) = (u32_at(d, base), u32_at(d, rest), u32_at(d, rest + 4), u32_at(d, rest + 8)) {
                // mate number 0: the mate's own header record (version stamps), not a side
                if mate != 0 && kind < 16 && version_ok(version) {
                    found = Some((mate, number, kind, version, rest + 12));
                    break;
                }
            }
        }
        let Some((mate, number, kind_word, version, g)) = found else {
            p += 1;
            continue;
        };
        let pl = placement_before(d, p);
        let (geometry, offset) = geometry_after(d, g, version);
        out.push(Side {
            at: p,
            mate,
            number,
            kind_word,
            version,
            placement: pl.map(|x| to_mm(&x.0)),
            top_placement: pl.map(|x| to_mm(&x.1)),
            name: first_name(d, previous, p),
            geometry,
            offset,
        });
        previous = g;
        p = g;
    }
    out
}

/// Test and fixture writer: the bytes of one placed side as the files we have seen write it (placement twice, the nine
/// bytes, the numbers with the entity number, then the geometry at once). `placement` is the `swTransform` order (metres); geometry in metres.
#[doc(hidden)]
pub fn write_side(out: &mut Vec<u8>, placement: &[f64; 16], mate: u32, number: u32, version: u32, geom: &SideGeomM) {
    write_side_in(out, placement, placement, mate, number, version, geom);
}

/// [`write_side`] for a component in a sub-assembly: `top` is the placement of the top-level component it belongs to.
#[doc(hidden)]
pub fn write_side_in(out: &mut Vec<u8>, own: &[f64; 16], top: &[f64; 16], mate: u32, number: u32, version: u32, geom: &SideGeomM) {
    out.extend_from_slice(&0x7bu32.to_le_bytes());
    for (copy, placement) in [own, top].into_iter().enumerate() {
        if copy == 1 {
            out.push(0);
        }
        let turned = (0..3).any(|r| (0..3).any(|c| placement[4 * r + c] != if r == c { 1.0 } else { 0.0 }));
        out.extend_from_slice(&[1, 0, turned as u8]);
        if turned {
            for r in 0..3 {
                for c in 0..3 {
                    out.extend_from_slice(&placement[4 * r + c].to_le_bytes());
                }
            }
        }
        for v in &placement[12..15] {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.extend_from_slice(&1.0f64.to_le_bytes());
    }
    // the nine bytes after the placement: zero except the second (set in the files we have seen)
    out.extend_from_slice(&[0, 1, 0, 0, 0, 0, 0, 0, 0]);
    // the mate number, the side's entity number, the side number, the kind word, the version
    for v in [mate, 180 + number, number, 2, version] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    write_geom(out, geom);
}

/// Test and fixture writer: a record without a placement (`-12345` three times, kind word, version) and its geometry.
#[doc(hidden)]
pub fn write_unplaced_side(out: &mut Vec<u8>, version: u32, geom: &SideGeomM) {
    for _ in 0..3 {
        out.extend_from_slice(&UNSET.to_le_bytes());
    }
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&version.to_le_bytes());
    write_geom(out, geom);
}

/// Geometry for the test writer, metres.
#[doc(hidden)]
#[derive(Debug, Clone, Copy)]
pub enum SideGeomM {
    Plane([f64; 3], [f64; 3]),
    Axis([f64; 3], [f64; 3], f64),
    Line([f64; 3], [f64; 3]),
    Point([f64; 3]),
}

fn put(out: &mut Vec<u8>, v: &[f64]) {
    for x in v {
        out.extend_from_slice(&x.to_le_bytes());
    }
}

fn write_geom(out: &mut Vec<u8>, g: &SideGeomM) {
    match *g {
        SideGeomM::Plane(p, n) => {
            put(out, &[0.01, -0.01, 0.01, -0.01]);
            put(out, &p);
            put(out, &n);
            out.push(1);
            put(out, &[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        }
        SideGeomM::Axis(p, d, r) => {
            put(out, &[0.01, -0.01, 0.01, -0.01]);
            put(out, &p);
            put(out, &d);
            put(out, &[r]);
            out.push(1);
            out.extend_from_slice(&[0x77; 8]);
        }
        SideGeomM::Line(p, d) => {
            put(out, &[0.0, 0.01]);
            put(out, &p);
            put(out, &d);
            out.extend_from_slice(&[0x77; 8]);
        }
        SideGeomM::Point(p) => {
            put(out, &p);
            out.extend_from_slice(&[0xc5, 0x88, 0x06, 0x81, 0x88, 0x80, 0x02, 0x00]);
            out.extend_from_slice(&[0x77; 8]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ID: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

    fn moved(t: [f64; 3]) -> [f64; 16] {
        let mut x = ID;
        x[12..15].copy_from_slice(&t);
        x
    }

    #[test]
    fn placed_sides_read_with_their_placement_and_geometry() {
        // a half turn about x (rows as swTransform), 0.1 m along x
        let turned = [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.1, 0.0, 0.0, 1.0];
        let mut d = vec![0x55; 12];
        write_side(&mut d, &moved([0.0, 0.0, 0.05]), 20, 0, 7000, &SideGeomM::Axis([0.0, 0.0, 0.05], [0.0, 0.0, 1.0], 0.005));
        write_side(&mut d, &turned, 20, 1, 7000, &SideGeomM::Plane([0.0, 0.0, 0.01], [0.0, 0.0, -1.0]));
        write_side(&mut d, &ID, 21, 2, 5000, &SideGeomM::Line([0.0, 0.001, 0.0], [1.0, 0.0, 0.0]));
        write_side(&mut d, &ID, 21, 3, 5000, &SideGeomM::Point([0.002, 0.003, 0.01]));
        // the record goes on after a point (its end is read to recognise the point)
        d.extend_from_slice(&[0x55; 8]);
        let s = sides_in(&d, 0, d.len());
        assert_eq!(s.len(), 4, "{s:?}");
        assert_eq!((s[0].mate, s[0].number, s[0].version, s[0].offset), (20, 0, 7000, 0));
        let p0 = s[0].placement.unwrap();
        assert_eq!([p0[3], p0[7], p0[11]], [0.0, 0.0, 50.0]);
        assert_eq!(s[0].geometry, Ok(SideGeom::Axis { point: [0.0, 0.0, 50.0], direction: [0.0, 0.0, 1.0], radius: 5.0 }));
        // the half turn: y -> -y, z -> -z (column vectors), 100 mm along x
        let p1 = s[1].placement.unwrap();
        assert_eq!((p1[5], p1[10], p1[3]), (-1.0, -1.0, 100.0));
        assert_eq!(s[1].geometry, Ok(SideGeom::Plane { point: [0.0, 0.0, 10.0], normal: [0.0, 0.0, -1.0] }));
        assert_eq!(s[2].geometry, Ok(SideGeom::Line { point: [0.0, 1.0, 0.0], direction: [1.0, 0.0, 0.0] }));
        assert_eq!(s[3].geometry, Ok(SideGeom::Point { point: [2.0, 3.0, 10.0] }));
        assert!(s.iter().all(|x| x.top_placement == x.placement));
    }

    #[test]
    fn top_level_placement_unknown_layouts_and_unplaced_records() {
        // a component in a sub-assembly: its own placement first, the sub-assembly's second
        let mut d = vec![0x55; 12];
        write_side_in(&mut d, &moved([0.0, 0.0, 0.05]), &moved([0.0, 0.0, 0.06]), 20, 0, 7000, &SideGeomM::Plane([0.0; 3], [0.0, 0.0, 1.0]));
        let s = sides_in(&d, 0, d.len());
        assert_eq!(s.len(), 1);
        let (own, top) = (s[0].placement.unwrap(), s[0].top_placement.unwrap());
        assert_eq!((own[11], top[11]), (50.0, 60.0));
        // geometry bytes that match no documented layout: read as unread, with the version in the reason
        let mut f = vec![0x55; 12];
        write_side(&mut f, &ID, 20, 0, 9000, &SideGeomM::Plane([0.0; 3], [0.0, 0.0, 1.0]));
        let g = f.len() - (4 * 8 + 6 * 8 + 1 + 13 * 8);
        for b in &mut f[g..] {
            *b = 0x41;
        }
        let s = sides_in(&f, 0, f.len());
        assert_eq!(s.len(), 1);
        assert!(s[0].geometry.as_ref().unwrap_err().contains("9000"), "{:?}", s[0].geometry);
        // a record without a placement
        let mut u = vec![0x55; 8];
        write_unplaced_side(&mut u, 13000, &SideGeomM::Axis([0.01, 0.02, 0.03], [0.0, 0.0, 1.0], 0.005));
        let s = sides_in(&u, 0, u.len());
        assert_eq!(s.len(), 1);
        assert_eq!((s[0].mate, s[0].placement), (UNSET, None));
        assert_eq!(s[0].geometry, Ok(SideGeom::Axis { point: [10.0, 20.0, 30.0], direction: [0.0, 0.0, 1.0], radius: 5.0 }));
    }

    #[test]
    fn geometry_a_few_bytes_on_and_a_version_out_of_range() {
        let mut d = vec![0x55; 12];
        write_side(&mut d, &ID, 20, 0, 12000, &SideGeomM::Plane([0.0; 3], [1.0, 0.0, 0.0]));
        // 12 bytes between the anchor's numbers and the geometry (newer files)
        let anchor_end = 12 + 4 + 2 * (3 + 32) + 1 + 9 + 20;
        let mut e = d[..anchor_end].to_vec();
        e.extend_from_slice(&[0x33; 12]);
        e.extend_from_slice(&d[anchor_end..]);
        let s = sides_in(&e, 0, e.len());
        assert_eq!((s.len(), s[0].offset), (1, 12));
        assert_eq!(s[0].geometry, Ok(SideGeom::Plane { point: [0.0; 3], normal: [1.0, 0.0, 0.0] }));
        // a version outside 5000..40000 is no anchor at all
        let mut f = vec![0x55; 12];
        write_side(&mut f, &ID, 20, 0, 41000, &SideGeomM::Plane([0.0; 3], [1.0, 0.0, 0.0]));
        assert!(sides_in(&f, 0, f.len()).is_empty());
    }

    #[test]
    fn names_before_a_side_and_noise() {
        let mut d = vec![0x55; 4];
        let name = "Plate-1@TOP";
        d.extend_from_slice(&[0xff, 0xfe, 0xff, name.len() as u8]);
        for u in name.encode_utf16() {
            d.extend_from_slice(&u.to_le_bytes());
        }
        write_side(&mut d, &ID, 20, 0, 7000, &SideGeomM::Plane([0.0; 3], [1.0, 0.0, 0.0]));
        let s = sides_in(&d, 0, d.len());
        assert_eq!(s[0].name.as_deref(), Some("Plate-1@TOP"));
        for cut in 0..d.len() {
            let _ = sides_in(&d[..cut], 0, cut);
        }
        let mut z = d.clone();
        for i in (0..z.len()).step_by(5) {
            z[i] ^= 0x5a;
            let _ = sides_in(&z, 0, z.len());
        }
        assert!(sides_in(&[0u8; 200], 0, 200).is_empty());
        assert!(sides_in(&d, 50, 10).is_empty());
    }
}
