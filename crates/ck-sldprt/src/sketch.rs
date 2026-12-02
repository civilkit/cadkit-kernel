//! Sketches and their feature parameters, read from `Config-N-ResolvedFeatures`.
//!
//! The stream is a serialized object graph in the layout of the MFC `CArchive` object format (a new class is
//! `FF FF <schema u16> <name length u16> <ASCII name>`, a later object of a known class is `0x8000 | class number`, text
//! is `FF FE FF <u8 length> <UTF-16LE>`). Its field layouts are per class and are not all known, so this reader does not
//! walk the object graph: it finds the records it understands by their fixed shape and ignores the rest. The shapes were
//! derived from sample parts (see `docs/sldprt-sketch.md` for each record, what was checked against which geometry, and
//! the doubts that remain); lengths are metres and angles radians, as stored.
//!
//! What is read, per sketch (a "profile feature": a named feature record followed by sketch entity records):
//!
//! * points (`u32 id`, an entity header, the point's x and y as doubles in the sketch plane, the curve handles it lies on);
//! * the curve table (a record per line, arc or circle naming its end points by their position in the point list);
//! * the dimension parameters (`D1`, ... with their value) and the extrude parameters of the features that follow.
//!
//! The sketch plane is reported as the id of the plane feature the sketch refers to (`PlaneRef`), not as a frame: where
//! the frame is stored it is stored next to records whose meaning is not settled (see the doc).
//!
//! Never panics: every read is bounds-checked and the work is capped by [`Limits`] (`max_stream`) and the entity caps
//! below. Errors carry stable codes: `sketch.no_stream`, `sketch.malformed`, `limit.sketch_entities`.

use crate::container::Container;
use crate::error::{Limits, SldprtError, R};
use std::collections::HashMap;

/// Most entity records (points and curves) read from one stream.
pub const MAX_ENTITIES: usize = 2_000_000;
/// Most feature-name records read from one stream.
pub const MAX_FEATURES: usize = 200_000;

/// A handle to a curve a point lies on, as written in the point's record: the class (known by name or by tag) and the
/// curve's id within its class.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HandleClass {
    Point,
    Line,
    Arc,
    /// A curve class with a name this reader does not interpret (ellipse, spline, ...), or a tag it could not place.
    Other,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CurveHandle {
    pub class: HandleClass,
    pub id: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PointRole {
    /// A point of the sketch (an end point, a centre, a free point).
    Free,
    /// The point a circle is stored by (a point on the circle, its record carries the circle's handle).
    Rim,
    /// A reference to something outside the sketch (the origin, an edge of another feature): `name` is its name.
    External,
    /// The centre or an axis end point an ellipse is stored with (not a candidate for the centre of an arc or circle).
    Axis,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SkPoint {
    /// The id stored in the record (not the position; positions are used by the curve table).
    pub id: u32,
    /// Sketch plane coordinates, metres. `(0, 0)` and `located == false` for a reference to something with no coordinates
    /// of its own in the record (a temporary axis); such a record still takes its place in the point list.
    pub x: f64,
    pub y: f64,
    pub located: bool,
    pub role: PointRole,
    /// For an external reference, its name (`Point1@Origin`).
    pub name: Option<String>,
    /// The two small counters after the coordinates (meaning not settled; `(0, n)` for a plain point on `n` curves,
    /// `(6, 0)` for the origin reference, `(2, 2)` for the rim point of a circle).
    pub counters: (u16, u16),
    pub on: Vec<CurveHandle>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum SkCurve {
    /// A line between two points (indices into [`Sketch::points`]).
    Line { a: usize, b: usize, construction: bool, handle: Option<u16>, sense: Option<i32> },
    /// An arc from `start` to `end` about `centre`. `stored` is the centre index the record itself holds, as read (it may name
    /// no usable point: `centre` is the one in use).
    Arc { start: usize, end: usize, centre: Option<usize>, centre_certain: bool, construction: bool, handle: Option<u16>, sense: Option<i32>, stored: Option<usize> },
    /// A full circle stored by one point on it.
    Circle { rim: usize, centre: Option<usize>, centre_certain: bool, construction: bool, handle: Option<u16>, sense: Option<i32>, stored: Option<usize> },
    /// A full ellipse stored by a point on it (`rim`), its centre and the end points of its axes (the stream gives the indices of
    /// four points; two of them, each perpendicular to the other from the centre, are on the axes). `major` is the point at the
    /// end of the major semi-axis, `minor` the minor semi-axis in metres. Only an ellipse whose points all check is read.
    Ellipse { rim: usize, centre: usize, major: usize, minor: f64, construction: bool, handle: Option<u16> },
    /// A curve whose class could not be told (the end points are given).
    Unresolved { a: usize, b: usize, construction: bool },
}

/// What a geometric relation says. The type codes below were checked against the geometry of every sample sketch whose
/// targets decode (counts in `docs/sldprt-sketch.md`): a code whose records all satisfy one predicate is named for it. Any
/// other code is kept as [`RelationKind::Other`] with its number (17, the commonest, takes a single line, arc or point and
/// is probably a fix; 13 relates two lines and a point; 7, 16 and 32 relate two lines that are construction lines, whose
/// handles this reader cannot match).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RelationKind {
    /// Type 4: a line is horizontal in the sketch.
    Horizontal,
    /// Type 5: a line is vertical.
    Vertical,
    /// Type 9: two points coincide, or a point lies on a line or arc.
    Coincident,
    /// Type 27: two lines are collinear.
    Collinear,
    /// Types 14 and 57: two lines have equal length, or two arcs equal radius (the two codes were not told apart).
    Equal,
    /// Type 6: a line and an arc, or two arcs, are tangent.
    Tangent,
    /// Type 12: a point is the midpoint of a line.
    Midpoint,
    /// Type 11: two points are symmetric about a line.
    Symmetric,
    /// Type 25: two points have the same y.
    HorizontalPoints,
    /// Type 26: two points have the same x.
    VerticalPoints,
    Other(u32),
}

/// What a relation refers to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RelTarget {
    /// A point, by index into [`Sketch::points`] (the point handle's id is the record position).
    Point(usize),
    /// A line or arc by the id of its handle (see the `handle` of [`SkCurve`]).
    Line(u16),
    Arc(u16),
    /// A handle of a class this reader did not place.
    Other(u16),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Relation {
    pub kind: RelationKind,
    pub targets: Vec<RelTarget>,
}

/// A named parameter with a numeric value (a sketch dimension `D2` or an extrude depth).
#[derive(Debug, Clone, PartialEq)]
pub struct Param {
    pub name: String,
    /// SI value as stored: metres or radians.
    pub value: f64,
    /// Byte offset in the stream (for ordering).
    pub offset: usize,
    /// Byte offset just after the value.
    pub end: usize,
    /// For a dimension, the measure code of the record's trailer (the numbers of SolidWorks' public constraint list: 1 a
    /// distance, 2 an angle, 3 a radius, 15 a diameter, 41 a distance shown doubled, as a diameter across a centre line);
    /// `None` where the trailer has another shape (a feature's own parameter).
    pub measure: Option<u32>,
}

/// What a dimension measures. The kind is settled by the operands and the value: the value must equal the measure on the
/// geometry the sketch stores (see [`Dimension`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DimKind {
    /// Distance between two points, or from a point to a line.
    Distance,
    /// Horizontal / vertical distance between two points (along the sketch's x / y axis).
    HDist,
    VDist,
    /// Radius or diameter of a circle or arc.
    Radius,
    Diameter,
    /// Angle between two lines (radians).
    Angle,
    /// A distance shown doubled (measure code 41: the diameter of a turned profile, dimensioned across its centre line): the
    /// value is twice the distance of the two operands (two points, or a point and a line).
    DoubleDistance,
}

/// A driving dimension of a sketch: the operands are the handles written after the parameter record, and the dimension is kept
/// only when the measure it names on the sketch's geometry equals the parameter's value (to 1e-6 relative). The distance of two
/// parallel lines is given with the start point of the first line in place of that line.
#[derive(Debug, Clone, PartialEq)]
pub struct Dimension {
    /// The parameter's own name (`D1`).
    pub name: String,
    pub kind: DimKind,
    /// Metres or radians as stored.
    pub value: f64,
    pub targets: Vec<RelTarget>,
    /// Stream offset of the parameter record.
    pub offset: usize,
}

/// The plane a sketch is on, as far as the stream says. The stream lists every plane or feature the sketch refers to (its
/// own plane, the planes of dimension anchors, the feature whose face it sits on); which one is the sketch's own is settled
/// here only when exactly one of them is a plane feature and none is another feature.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlaneRef {
    /// A plane feature (the id as in the feature tree; 2, 3 and 4 are Front, Top and Right in the parts looked at).
    Plane(u32),
    /// A feature that is not a plane (the sketch is on one of its faces).
    OnFeature(u32),
    /// Several candidates; [`Sketch::plane_refs`] lists them.
    Ambiguous,
    /// Not resolved yet, or no reference record found.
    Unknown,
}

/// Where a sketch's axes point in model space (metres; the sketch plane through the model origin, the offset along the normal
/// is not part of the frame).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneFrame {
    /// Model direction of the sketch's x axis and y axis.
    pub x: [f64; 3],
    pub y: [f64; 3],
    /// The model point of sketch `(0, 0)` (metres): zero for the standard planes, the stored translation for a plane the
    /// stream gives a transform for.
    pub o: [f64; 3],
    /// True when sample bodies confirm the mapping (a sketch with points off the origin matched body vertices under it and
    /// under no other of the eight axis assignments); false when it follows from the plane convention alone.
    pub verified: bool,
}

impl PlaneRef {
    /// The frame of the three standard planes where they are the features 2, 3 and 4 (Front, Top, Right), as in most parts:
    /// [`PlaneRef::principal_frame`] with those ids. A part numbers them otherwise when another feature took an id before them
    /// (see [`principal_planes`]); [`Sketch::frame`] is right for every part.
    pub fn standard_frame(self) -> Option<PlaneFrame> {
        self.principal_frame([2, 3, 4])
    }

    /// The frame of the three standard planes, `ids` being the feature ids of Front, Top and Right in this part. Front (x to
    /// +X, y to +Y) and Right (x to -Z, y to +Y) are confirmed on sample bodies. Top (x to +X, y to -Z, normal +Y) is the
    /// right-handed choice with SolidWorks' +Y normal and was not told apart from its mirror by any sample (the Top sketches
    /// of the samples are symmetric about the origin). Offset planes and faces: `None`.
    pub fn principal_frame(self, ids: [u32; 3]) -> Option<PlaneFrame> {
        let PlaneRef::Plane(i) = self else { return None };
        match ids.iter().position(|k| *k == i)? {
            0 => Some(PlaneFrame { x: [1.0, 0.0, 0.0], y: [0.0, 1.0, 0.0], o: [0.0; 3], verified: true }),
            1 => Some(PlaneFrame { x: [1.0, 0.0, 0.0], y: [0.0, 0.0, -1.0], o: [0.0; 3], verified: true }),
            _ => Some(PlaneFrame { x: [0.0, 0.0, -1.0], y: [0.0, 1.0, 0.0], o: [0.0; 3], verified: true }),
        }
    }
}

/// The feature ids of the Front, Top and Right planes of a part, from the ids of its plane features (`planes`, any order).
/// Every part starts with these three planes, made one after the other before any other plane: they are the three lowest
/// plane ids and follow each other. Most parts number them 2, 3 and 4; a part whose template made another feature first
/// numbers them 3, 4 and 5 (a lights folder took 2), an old one 1, 2 and 3. Their names do not tell them (a part in another
/// language, or renamed planes: `Plane1`, `Plane2`, `Plane3`). `None` when the three lowest plane ids do not follow each
/// other and are not 2, 3 and 4 either (not the standard planes: no frame is assumed).
pub fn principal_planes(planes: &[u32]) -> Option<[u32; 3]> {
    let mut p = planes.to_vec();
    p.sort_unstable();
    p.dedup();
    match p[..] {
        [a, b, c, ..] if b == a + 1 && c == a + 2 => Some([a, b, c]),
        // (the usual numbers, with a plane of a lower id in front of them)
        _ if [2, 3, 4].iter().all(|k| p.contains(k)) => Some([2, 3, 4]),
        _ => None,
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Sketch {
    pub name: String,
    /// The feature id of the sketch (as in the `KeyWords` tree and the `FACE_ID` tags).
    pub feature_id: u16,
    pub plane: PlaneRef,
    /// Every feature id the sketch's plane-reference records name, in stream order (small numbers; save stamps and `-1`
    /// are dropped). The first is often the origin reference record's own id, not a plane.
    pub plane_refs: Vec<u32>,
    /// The transform stored with a plane reference (feature id, row-major rotation with the axes as columns, translation): the
    /// records of the sketch's plane references that carry one (a `1` flag byte).
    pub plane_frames: Vec<(u32, [f64; 12])>,
    /// The frame the stream gives the sketch's plane when it is not one of the three standard ones (see [`Sketch::frame`]).
    pub stored_frame: Option<PlaneFrame>,
    /// The sketch's own transform, written at the end of its object (see [`own_frame`]): where the sketch's axes and origin lie
    /// in the model. `None` when the record is not found, and for a 3D sketch (its points are model points).
    pub own_frame: Option<PlaneFrame>,
    /// The source feature id and the plane selector of that record (selector 3 Front, 2 Top, 1 Right, 0 any other plane or a
    /// face; the id is 0 where the record names none).
    pub own_ref: Option<(u32, u32)>,
    /// The frame of the sketch's plane when it is the part's Front, Top or Right plane (settled by
    /// [`Sketch::resolve_plane`] from the plane ids of the part, see [`principal_planes`]).
    pub principal: Option<PlaneFrame>,
    pub points: Vec<SkPoint>,
    pub curves: Vec<SkCurve>,
    /// Dimension parameters found in the sketch's range of the stream.
    pub params: Vec<Param>,
    /// Geometric relations (horizontal, coincident, ...) in the order the stream lists them.
    pub relations: Vec<Relation>,
    /// Driving dimensions whose operands decoded and whose value matches the geometry.
    pub dims: Vec<Dimension>,
    /// The operands found after each parameter record (the parameter's index in [`Sketch::params`] and its operands), kept to
    /// classify the dimensions again once the circle centres are settled.
    pub raw_dims: Vec<(usize, Vec<RelTarget>)>,
    /// Stream offset of the sketch's feature record.
    pub offset: usize,
    /// What could not be read exactly (a curve with no end points, a centre that is a guess, ...); empty for a sketch that
    /// decoded cleanly.
    pub notes: Vec<String>,
}

impl Sketch {
    /// True when every curve is resolved and every arc and circle centre is certain.
    pub fn exact(&self) -> bool {
        self.notes.is_empty()
            && self.curves.iter().all(|c| match c {
                SkCurve::Line { .. } => true,
                SkCurve::Arc { centre_certain, centre, .. } | SkCurve::Circle { centre_certain, centre, .. } => *centre_certain && centre.is_some(),
                SkCurve::Ellipse { .. } => true,
                SkCurve::Unresolved { .. } => false,
            })
    }

    /// Settles [`Sketch::plane`] from the ids of the plane features and of all features of the file (the feature tree of
    /// `SwMeta`): see [`PlaneRef`]. `ignore` are ids that are named by every sketch without being its plane (the origin).
    pub fn resolve_plane(&mut self, planes: &[u32], features: &[u32], ignore: &[u32]) {
        let own = self.feature_id as u32;
        let mut pl: Vec<u32> = self.plane_refs.iter().copied().filter(|r| planes.contains(r)).collect();
        pl.dedup();
        pl.sort_unstable();
        pl.dedup();
        let mut ft: Vec<u32> = self.plane_refs.iter().copied().filter(|r| *r != own && features.contains(r) && !planes.contains(r) && !ignore.contains(r)).collect();
        ft.sort_unstable();
        ft.dedup();
        self.plane = match (pl.as_slice(), ft.as_slice()) {
            ([p], []) => PlaneRef::Plane(*p),
            ([], [f]) => PlaneRef::OnFeature(*f),
            ([], []) => PlaneRef::Unknown,
            _ => PlaneRef::Ambiguous,
        };
        // a plane that is not a standard one: the transform stored with the reference to it (the sketch point `s` is at
        // `R (s - t)` in the model: the axes are the columns of `R`, the origin `-R t`)
        // (the three standard planes by their ids in this part; a part with no plane feature listed is read as numbered 2, 3, 4)
        let principal = if planes.is_empty() { Some([2, 3, 4]) } else { principal_planes(planes) };
        self.principal = principal.and_then(|ids| self.plane.principal_frame(ids));
        let id = match self.plane {
            PlaneRef::Plane(i) | PlaneRef::OnFeature(i) if self.principal.is_none() => Some(i),
            _ => None,
        };
        self.stored_frame = id.and_then(|i| {
            let mut found = self.plane_frames.iter().filter(|(k, _)| *k == i).map(|(_, m)| *m).collect::<Vec<_>>();
            found.dedup();
            let [m] = found[..] else { return None };
            let t = [m[9], m[10], m[11]];
            let r = |a: usize| -> f64 { -(m[3 * a] * t[0] + m[3 * a + 1] * t[1] + m[3 * a + 2] * t[2]) };
            Some(PlaneFrame { x: [m[0], m[3], m[6]], y: [m[1], m[4], m[7]], o: [r(0), r(1), r(2)], verified: false })
        });
    }

    /// The frame of the sketch's plane: the sketch's own transform ([`Sketch::own_frame`]); else one of the three standard
    /// planes' (by the plane feature's id), else the transform stored with the sketch's plane reference
    /// ([`Sketch::stored_frame`]).
    pub fn frame(&self) -> Option<PlaneFrame> {
        if !before_own_frame() {
            if let Some(f) = self.own_frame {
                return Some(f);
            }
        }
        self.principal.or(self.stored_frame)
    }

    /// The model-space position (metres) of sketch point `(x, y)`, when the plane's frame is known.
    pub fn to_model(&self, x: f64, y: f64) -> Option<[f64; 3]> {
        let f = self.frame()?;
        Some([f.x[0] * x + f.y[0] * y + f.o[0], f.x[1] * x + f.y[1] * y + f.o[1], f.x[2] * x + f.y[2] * y + f.o[2]])
    }

    /// The radius of a circle or arc (metres), when its centre is known.
    pub fn radius(&self, c: &SkCurve) -> Option<f64> {
        let (p, ctr) = match c {
            SkCurve::Arc { start, centre: Some(ct), .. } => (*start, *ct),
            SkCurve::Circle { rim, centre: Some(ct), .. } => (*rim, *ct),
            _ => return None,
        };
        let (a, b) = (self.points.get(p)?, self.points.get(ctr)?);
        Some((a.x - b.x).hypot(a.y - b.y))
    }
}

/// A feature record of the stream: a named object followed by its fields up to the next one.
#[derive(Debug, Clone, PartialEq)]
pub struct FeatureRec {
    pub name: String,
    pub id: u16,
    /// The three bytes after the name's four zero bytes: for an extrusion the family word (`0x0140` boss, `0x01ca` cut) and
    /// an operation byte; zero for most other classes (the same fields `classes.rs` reads to tell a cut from a boss).
    pub word: u16,
    pub op: u8,
    /// Start of the record (the class tag in front of the name) and of the next feature record (or the stream end).
    pub offset: usize,
    pub end: usize,
    /// Class names declared inside the record (the first object of a class declares it; later objects use a tag, so an
    /// empty list does not mean the feature has no such class).
    pub classes: Vec<String>,
    /// The parameters (`D1`, ...) written inside the record, in order.
    pub params: Vec<Param>,
    /// The end type word of the feature's `moEndSpec_c` (an extrusion) or `moRevEndSpec_c` (a revolve): the u32 sixteen bytes
    /// after the object's class token. What each value means is settled against the bodies (`docs/sldprt-sketch.md`).
    pub end_type: Option<u32>,
    /// The start type word of the feature's `moFromEndSpec_c` (0: the sketch plane).
    pub from_type: Option<u32>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SketchSet {
    /// The stream numbers its objects from a start number in a u32 header (SolidWorks 2015 and later); older streams
    /// have a u16 header and slightly different entity records.
    pub modern: bool,
    pub features: Vec<FeatureRec>,
    pub sketches: Vec<Sketch>,
}

impl SketchSet {
    /// The sketch of feature `id`.
    pub fn sketch(&self, id: u16) -> Option<&Sketch> {
        self.sketches.iter().find(|s| s.feature_id == id)
    }

    /// The feature record named `name` (the first).
    pub fn feature(&self, name: &str) -> Option<&FeatureRec> {
        self.features.iter().find(|f| f.name == name)
    }

    /// The sketch a feature at stream position `index` of [`SketchSet::features`] is built on: the nearest sketch before it
    /// that no other feature of the same kind used. Plain adjacency: the stream does not say (a reference record exists
    /// but its layout is not settled), so the caller must verify the choice against the body.
    pub fn sketch_before(&self, index: usize) -> Option<&Sketch> {
        let at = self.features.get(index)?.offset;
        self.sketches.iter().filter(|s| s.offset < at).max_by_key(|s| s.offset)
    }
}

/// `SKETCH_NO_OWN_FRAME=1` gives the reading from before the sketch's own transform, the selector word and the measure code
/// were read (for before / after counts).
fn before_own_frame() -> bool {
    std::env::var_os("SKETCH_NO_OWN_FRAME").is_some()
}

fn u16_at(d: &[u8], i: usize) -> Option<u16> {
    Some(u16::from_le_bytes(d.get(i..i + 2)?.try_into().ok()?))
}
fn u32_at(d: &[u8], i: usize) -> Option<u32> {
    Some(u32::from_le_bytes(d.get(i..i + 4)?.try_into().ok()?))
}
fn i32_at(d: &[u8], i: usize) -> Option<i32> {
    Some(i32::from_le_bytes(d.get(i..i + 4)?.try_into().ok()?))
}
fn f64_at(d: &[u8], i: usize) -> Option<f64> {
    Some(f64::from_le_bytes(d.get(i..i + 8)?.try_into().ok()?))
}

/// The stream's header kind: a u32 start number then a u16 then the first class (modern), or a u16 then the first class.
fn is_modern(d: &[u8]) -> bool {
    d.get(6..8) == Some(&[0xff, 0xff]) && d.get(4..6) != Some(&[0xff, 0xff])
}

/// `FF FF 01 00 <len u16> <ASCII name>` at `i`: the class name and the position after it.
fn class_decl(d: &[u8], i: usize) -> Option<(&str, usize)> {
    if d.get(i..i + 4)? != [0xff, 0xff, 0x01, 0x00] {
        return None;
    }
    let l = u16_at(d, i + 4)? as usize;
    if !(3..=64).contains(&l) {
        return None;
    }
    let s = d.get(i + 6..i + 6 + l)?;
    if !s[0].is_ascii_alphabetic() && s[0] != b'_' || !s.iter().all(|c| c.is_ascii_alphanumeric() || *c == b'_') {
        return None;
    }
    Some((std::str::from_utf8(s).ok()?, i + 6 + l))
}

/// `FF FE FF <len> <UTF-16LE>` at `i`: the text and the position after it.
fn text_at(d: &[u8], i: usize) -> Option<(String, usize)> {
    if d.get(i..i + 3)? != [0xff, 0xfe, 0xff] {
        return None;
    }
    let l = *d.get(i + 3)? as usize;
    if l == 0 || l > 120 {
        return None;
    }
    let raw = d.get(i + 4..i + 4 + 2 * l)?;
    let u: Vec<u16> = raw.chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect();
    if u.iter().any(|&x| x < 32) {
        return None;
    }
    Some((String::from_utf16_lossy(&u), i + 4 + 2 * l))
}

/// What follows a text field that names an object: four zero bytes, three bytes that are zero for most classes (an extrusion
/// writes a family word `0x0140` boss / `0x01ca` cut and an operation byte there), a flag byte (`0x40`, `0xc0`), then for a
/// feature a u16 id and two zero bytes; for a parameter `FF FF FF FF`.
enum Named {
    Feature { id: u16, word: u16, op: u8 },
    Param { value: f64, end: usize },
}

fn named_after(d: &[u8], j: usize, modern: bool) -> Option<Named> {
    if d.get(j..j + 4)? != [0; 4] {
        return None;
    }
    let flag = *d.get(j + 7)?;
    if !matches!(flag, 0x40 | 0x80 | 0xc0) {
        return None;
    }
    let mut k = j + 8;
    if d.get(k..k + 4)? == [0xff; 4] {
        // parameter: ff ff ff ff, then (modern) 4 zero bytes, an empty text, 2 zero bytes; older streams: 2 zero bytes. Then the value.
        k += 4;
        if modern {
            if d.get(k..k + 4)? != [0; 4] {
                return None;
            }
            k += 4;
            if d.get(k..k + 3) == Some(&[0xff, 0xfe, 0xff]) {
                k += 4 + 2 * (*d.get(k + 3)? as usize);
            }
        }
        if d.get(k..k + 2)? != [0, 0] {
            return None;
        }
        let v = f64_at(d, k + 2)?;
        if !v.is_finite() {
            return None;
        }
        return Some(Named::Param { value: v, end: k + 10 });
    }
    let id = u16_at(d, k)?;
    if d.get(k + 2..k + 4)? != [0, 0] {
        return None;
    }
    Some(Named::Feature { id, word: u16_at(d, j + 4)?, op: *d.get(j + 6)? })
}

/// Walks the stream the way `CArchive` numbers its objects (a new class takes a number and its first object the next, a
/// later object of a known class takes one), to give each class its tag. Fields whose layout is unknown can hold a
/// two-byte value that looks like a tag, so the numbers drift in big streams: callers treat the result as an estimate.
fn class_tags(d: &[u8], modern: bool) -> Vec<(String, u16)> {
    let mut out: Vec<(String, u16)> = vec![];
    let (start, mut pos) = if modern { (u32_at(d, 0).unwrap_or(0) as usize, 6) } else { (0, 2) };
    let mut num = start.saturating_sub(1);
    let mut known: HashMap<usize, ()> = HashMap::new();
    let n = d.len();
    while pos + 1 < n {
        if d[pos] == 0xff && d[pos + 1] == 0xff {
            if let Some((name, next)) = class_decl(d, pos) {
                num += 1;
                if num < 0x7fff {
                    out.push((name.to_string(), 0x8000 | num as u16));
                }
                known.insert(num, ());
                num += 1;
                pos = next;
                continue;
            }
        }
        if let Some(t) = u16_at(d, pos) {
            let k = (t & 0x7fff) as usize;
            if t & 0x8000 != 0 && t != 0xffff && (known.contains_key(&k) || (start > 0 && k > 0 && k < start)) {
                num += 1;
                pos += 2;
                continue;
            }
        }
        pos += 1;
    }
    out
}

fn handle_class_of(name: &str) -> HandleClass {
    if name == "sgPointHandle" {
        return HandleClass::Point;
    }
    curve_class_of(name).unwrap_or(HandleClass::Other)
}

fn curve_class_of(name: &str) -> Option<HandleClass> {
    match name {
        "sgLineHandle" => Some(HandleClass::Line),
        "sgArcHandle" => Some(HandleClass::Arc),
        n if n.starts_with("sg") && n.ends_with("Handle") && ["Ellipse", "Spline", "Parabola", "Conic", "Curve"].iter().any(|k| n.contains(k)) => Some(HandleClass::Other),
        _ => None,
    }
}

/// Raw entity record before classes are resolved.
struct RawPoint {
    id: u32,
    x: f64,
    y: f64,
    located: bool,
    name: Option<String>,
    counters: (u16, u16),
    handles: Vec<(Tag, u16)>,
    at: usize,
    /// The record's coordinate mask is `1F 00` (the point of the origin feature).
    origin: bool,
    /// The record holds three coordinates (a point of a 3D sketch, in model space).
    space: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Tag {
    /// Class brought in inline by the handle (its name).
    Inline(HandleClass),
    /// A class tag of the stream.
    Tag(u16),
}

struct RawSeg {
    /// The six u16 after the sense: an arc or circle has its centre's index and then `FFFE FFFF` (four i32 -2); an ellipse its
    /// centre's index and the indices of the four end points of its axes.
    tail: [u16; 6],
    sense: Option<i32>,
    a: u16,
    c: u16,
    flag: u16,
    at: usize,
    /// The selector word of the record's head (`None` in a record that carries a reference object, whose head is longer).
    sel: Option<u16>,
}

enum RawEnt {
    P(RawPoint),
    S(RawSeg),
}

/// Parses the handles listed after a point's counters: `<tag or class declaration> <u16 id> FF FF FF FF` (modern: then four
/// zero bytes). Stops at the first thing that is not a handle.
fn parse_handles(d: &[u8], mut k: usize, end: usize, modern: bool) -> Vec<(Tag, u16)> {
    let mut out = vec![];
    while out.len() < 4096 && k + 8 <= end {
        let tag = if d.get(k..k + 2) == Some(&[0xff, 0xff]) {
            match class_decl(d, k) {
                Some((name, next)) => {
                    k = next;
                    Tag::Inline(handle_class_of(name))
                }
                None => break,
            }
        } else {
            let t = match u16_at(d, k) {
                Some(t) if t & 0x8000 != 0 && t != 0xffff => t,
                _ => break,
            };
            k += 2;
            Tag::Tag(t)
        };
        let Some(id) = u16_at(d, k) else { break };
        if d.get(k + 2..k + 6) != Some(&[0xff; 4]) {
            break;
        }
        k += 6;
        // four zero bytes follow in newer streams (and in the relations of every version); a class tag always has its high
        // bit set, so the next handle cannot be mistaken for them
        if d.get(k..k + 4) == Some(&[0; 4]) {
            k += 4;
        } else if modern {
            break;
        }
        out.push((tag, id));
    }
    out
}

/// Entity records: `u32 id`, then the header `FF FF <schema u16> <version u8> FF*8`, fixed fields, `F0 3F` (the double 1.0's
/// top bytes), and either a point (`1E 00` then x and y) or a curve (three u16: first end, last end, flag; 0 = construction).
fn entities(d: &[u8], modern: bool, limit: usize) -> R<Vec<RawEnt>> {
    // headers
    let mut heads = vec![];
    let mut i = 4usize;
    while i + 13 <= d.len() {
        // (the two u16 after the i32 -1 are `FF FF` in most records and a small number in some: such a record is told by the
        // f32 -1 that follows them)
        if d[i] == 0xff && d[i + 1] == 0xff && d[i + 2] <= 0x40 && d[i + 3] == 0 && (1..=8).contains(&d[i + 4]) && d[i + 5..i + 9] == [0xff; 4] && (d[i + 9..i + 13] == [0xff; 4] || d.get(i + 13..i + 17) == Some(&[0, 0, 0x80, 0xbf])) {
            heads.push(i);
            if heads.len() > limit {
                return Err(SldprtError::new("limit.sketch_entities", format!("more than {limit} sketch entity records")));
            }
            i += 13;
        } else {
            i += 1;
        }
    }
    // The 8 zero bytes after `F0 3F` are there in the newest streams only: decide by the points of the whole stream.
    let (mut with, mut without) = (0usize, 0usize);
    for &h in &heads {
        let end = (h + 4096).min(d.len());
        if let Some(rel) = d.get(h + 13..end).and_then(|s| s.windows(2).position(|w| w == [0xf0, 0x3f])) {
            let k = h + 13 + rel + 2;
            if point_mask(d, k).is_some() {
                without += 1;
            } else if d.get(k..k + 8) == Some(&[0; 8]) && point_mask(d, k + 8).is_some() {
                with += 1;
            }
        }
    }
    let zeros = if with + without == 0 { modern } else { with >= without };
    let mut out = vec![];
    for (n, &h) in heads.iter().enumerate() {
        let end = heads.get(n + 1).copied().unwrap_or(d.len()).min(h + 4096);
        let Some(id) = u32_at(d, h - 4) else { continue };
        // the fixed fields of a point or curve record; other records with the same header (sketch headers, ...) have zeros there
        if d.get(h + 13..h + 17) != Some(&[0, 0, 0x80, 0xbf]) || d.get(h + 33..h + 35) != Some(&[0x80, 0xbf]) {
            continue;
        }
        // right after them: two zero bytes in a plain record, a class tag or declaration in a reference to another object
        if d.get(h + 35..h + 37).map_or(false, |s| s != [0, 0]) {
            let found = d.get(h + 35..end).and_then(|s| {
                (0..s.len().saturating_sub(2)).filter(|&o| s[o..o + 2] == [0xf0, 0x3f]).find_map(|o| {
                    let mut k = h + 35 + o + 2;
                    if zeros {
                        if d.get(k..k + 8) != Some(&[0; 8]) {
                            return None;
                        }
                        k += 8;
                    }
                    // (a curve converted from an edge of the model carries its reference the same way: told by its double -1.0)
                    if f64_at(d, k + 8) == Some(-1.0) {
                        return Some((k, f64::NAN, f64::NAN));
                    }
                    let third = point_mask(d, k)?;
                    let (x, y) = (f64_at(d, k + 2)?, f64_at(d, k + 10)?);
                    (x.is_finite() && y.is_finite()).then_some((k + third, x, y))
                })
            });
            if let Some((k, _, _)) = found.filter(|f| f.1.is_nan()) {
                if let (Some(a), Some(c), Some(fl)) = (u16_at(d, k), u16_at(d, k + 2), u16_at(d, k + 4)) {
                    out.push(RawEnt::S(RawSeg { tail: std::array::from_fn(|i| u16_at(d, k + 20 + 2 * i).unwrap_or(0xffff)), sense: i32_at(d, k + 16), a, c, flag: fl, at: h, sel: None }));
                }
                continue;
            }
            let name = d.get(h + 35..found.map_or(end, |f| f.0)).and_then(|s| (0..s.len()).find_map(|o| text_at(s, o).map(|t| t.0)).filter(|t| t.contains('@')));
            let (x, y, located, c, hs) = match found {
                Some((k, x, y)) => (x, y, true, (u16_at(d, k + 18).unwrap_or(0), u16_at(d, k + 20).unwrap_or(0)), parse_handles(d, k + 22, end, modern)),
                None => (0.0, 0.0, false, (0, 0), vec![]),
            };
            out.push(RawEnt::P(RawPoint { id, x, y, located, name, counters: c, handles: hs, at: h, origin: false, space: false }));
            continue;
        }
        // the first `F0 3F` after the fixed fields
        let Some(rel) = d.get(h + 13..end).and_then(|s| s.windows(2).position(|w| w == [0xf0, 0x3f])) else { continue };
        let f = h + 13 + rel;
        let mut k = f + 2;
        if zeros {
            if d.get(k..k + 8) != Some(&[0; 8]) {
                continue;
            }
            k += 8;
        }
        // a curve record has the double -1.0 eight bytes on (its first end's index can be 30, 31 or 14, the numbers a point's
        // coordinate mask takes, so the mask alone does not tell a point); a point record has its coordinate mask here
        let curve = f64_at(d, k + 8) == Some(-1.0);
        if let Some(third) = point_mask(d, k).filter(|_| !curve) {
            let (Some(x), Some(y)) = (f64_at(d, k + 2), f64_at(d, k + 10)) else { continue };
            if !(x.is_finite() && y.is_finite()) {
                continue;
            }
            let origin = u16_at(d, k) == Some(0x1f);
            let k = k + third;
            let c1 = u16_at(d, k + 18).unwrap_or(0);
            let c2 = u16_at(d, k + 20).unwrap_or(0);
            // an external reference carries the name of what it refers to between the header and the coordinates
            let name = d.get(h + 13..f).and_then(|s| {
                (0..s.len()).find_map(|o| text_at(s, o).map(|t| t.0)).filter(|t| t.contains('@'))
            });
            let handles = parse_handles(d, k + 22, end, modern);
            out.push(RawEnt::P(RawPoint { id, x, y, located: true, name, counters: (c1, c2), handles, at: h, origin, space: third == 8 }));
        } else if let (true, Some(a), Some(c), Some(fl)) = (curve, u16_at(d, k), u16_at(d, k + 2), u16_at(d, k + 4)) {
            out.push(RawEnt::S(RawSeg { tail: std::array::from_fn(|i| u16_at(d, k + 20 + 2 * i).unwrap_or(0xffff)), sense: i32_at(d, k + 16), a, c, flag: fl, at: h, sel: u16_at(d, h + 37) }));
        }
    }
    Ok(out)
}

/// The coordinate mask of a point record at `k` (a u16: `1E 00` in most records; `1F 00`, `1A 00` and `12 00` also occur: two
/// coordinates; with bit 4 clear, `0E 00`, a third follows): the length of the third coordinate (0 or 8), `None` when the
/// word is no mask.
fn point_mask(d: &[u8], k: usize) -> Option<usize> {
    match u16_at(d, k)? {
        0x10..=0x1f => Some(0),
        0x08..=0x0f => Some(8),
        _ => None,
    }
}

/// Feature records and parameter records: a text field preceded by a class tag (high bit set), followed by `Named`.
fn named_records(d: &[u8], modern: bool, limit: usize) -> R<(Vec<(usize, String, u16, u16, u8)>, Vec<Param>)> {
    let mut feats = vec![];
    let mut params = vec![];
    let mut i = 4usize;
    while i + 4 < d.len() {
        if d[i] == 0xff && d[i + 1] == 0xfe && d[i + 2] == 0xff {
            if let Some((name, j)) = text_at(d, i) {
                let tagged = u16_at(d, i - 2).map_or(false, |t| t & 0x8000 != 0 && t != 0xffff);
                if tagged {
                    match named_after(d, j, modern) {
                        Some(Named::Feature { id, word, op }) => {
                            feats.push((i - 2, name, id, word, op));
                            if feats.len() > limit {
                                return Err(SldprtError::new("limit.sketch_entities", format!("more than {limit} feature records")));
                            }
                        }
                        Some(Named::Param { value, end }) => {
                            params.push(Param { name, value, offset: i, end, measure: measure_code(d, end) });
                            if params.len() > limit {
                                return Err(SldprtError::new("limit.sketch_entities", "too many parameter records"));
                            }
                        }
                        None => {}
                    }
                }
                i = j;
                continue;
            }
        }
        i += 1;
    }
    Ok((feats, params))
}

/// The measure code in the trailer of a dimension's parameter record that ends at `e`: three zero bytes, the u32 object id,
/// fourteen zero bytes, a u16 0 or 1, the code (u32), the operand count (u16, 1 to 4).
fn measure_code(d: &[u8], e: usize) -> Option<u32> {
    if d.get(e..e + 3)? != [0; 3] || d.get(e + 7..e + 21)?.iter().any(|&b| b != 0) || u16_at(d, e + 21)? > 1 {
        return None;
    }
    let (code, count) = (u32_at(d, e + 23)?, u16_at(d, e + 27)?);
    (code > 0 && code < 256 && (1..=4).contains(&count)).then_some(code)
}

/// The plane feature a sketch refers to: the u32 before the file's save stamp in the last plane-reference record of its
/// range. A plane reference is the sub-record tag found after the first `moCompRefPlane_c` declaration, `02 00`, 41 zero
/// bytes, 16 bytes of `FF`, zeros, then the feature id and the stamp.
fn plane_refs(d: &[u8]) -> (Vec<u8>, Vec<(usize, u32, Option<[f64; 12]>)>) {
    let key = b"moCompRefPlane_c";
    let declared = d.windows(key.len()).position(|w| w == key).and_then(|p| d.get(p + key.len()..p + key.len() + 4)).filter(|s| s[2..] == [2, 0]).map(|s| s.to_vec());
    // a stream that does not declare the class (it is declared in the configuration's other stream, with which this one shares
    // its class numbers) still writes the sub-record: its tag is the one most often found in front of the sub-record's fixed
    // start, `02 00`, 41 zero bytes and 16 bytes of `FF`
    let Some(sub) = declared.or_else(|| {
        let mut count: HashMap<[u8; 2], usize> = HashMap::new();
        let mut i = 2;
        while i + 59 <= d.len() {
            if d[i] == 2 && d[i + 1] == 0 && d[i - 1] & 0x80 != 0 && d[i - 2..i] != [0xff, 0xff] && d[i + 2..i + 43].iter().all(|&b| b == 0) && d[i + 43..i + 59].iter().all(|&b| b == 0xff) {
                *count.entry([d[i - 2], d[i - 1]]).or_default() += 1;
                i += 59;
            } else {
                i += 1;
            }
        }
        let mut v: Vec<([u8; 2], usize)> = count.into_iter().collect();
        v.sort_by_key(|x| std::cmp::Reverse(x.1));
        match v.as_slice() {
            [(t, c), rest @ ..] if *c >= 2 && rest.first().map_or(true, |r| *c >= 3 * r.1) => Some(vec![t[0], t[1], 2, 0]),
            _ => None,
        }
    }) else {
        return (vec![], vec![]);
    };
    let mut out = vec![];
    let mut i = 0;
    while i + 4 < d.len() {
        if d[i..i + 4] == sub[..] {
            // 16 bytes of 0xff within 120 bytes
            if let Some(r) = d.get(i + 4..(i + 140).min(d.len())).and_then(|s| s.windows(16).position(|w| w.iter().all(|&b| b == 0xff))) {
                let mut j = i + 4 + r + 16;
                let z = j;
                while d.get(j) == Some(&0) && j < z + 40 {
                    j += 1;
                }
                if let Some(id) = u32_at(d, j) {
                    // after the save stamp: `00 00`, the plane object's id, `00 00`, a flag byte, and with flag 1 twelve f64: the
                    // rotation (row by row, the axes as columns) and the translation
                    let fr = (d.get(j + 14) == Some(&1)).then(|| (0..12).map(|k| f64_at(d, j + 15 + 8 * k)).collect::<Option<Vec<f64>>>()).flatten().and_then(|v| {
                        let m: [f64; 12] = v.try_into().ok()?;
                        let col = |c: usize| [m[c], m[3 + c], m[6 + c]];
                        let (u, w, n) = (col(0), col(1), col(2));
                        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
                        let unit = |a: [f64; 3]| (dot(a, a) - 1.0).abs() < 1e-6;
                        (m.iter().all(|x| x.is_finite() && x.abs() < 100.0) && unit(u) && unit(w) && unit(n) && dot(u, w).abs() < 1e-6 && dot(u, n).abs() < 1e-6 && dot(w, n).abs() < 1e-6).then_some(m)
                    });
                    out.push((i, id, fr));
                }
            }
            i += 4;
        } else {
            i += 1;
        }
    }
    (sub, out)
}

/// The sketch's own transform, from the record at the end of a sketch object in `d[a..b]`: `u32` source feature id (0 when the
/// sketch is on a face), `u32` save stamp, `00 00`, `u32` plane selector (3 Front, 2 Top, 1 Right, 0 other), a flag byte, with
/// flag 1 nine f64 (the rotation row by row, its columns the sketch's x axis, y axis and normal in the model), then three f64
/// (a translation `t`) and the f64 1.0. A sketch point `s` is at `R (s - t)` in the model, so the origin is `-R t`; flag 0
/// stores no rotation (the identity: the Front plane, or a face parallel to it). The record is found from the object's end:
/// after its 1.0 come `00 00 00`, or `00`, `u32` 1, 23 zero bytes, the f64 1.0 and `00`; then a small `u32`, a `u32` between
/// -5 and -1 and four zero bytes. Returns the source id, the selector and the frame; the last such record of the range.
fn own_frame(d: &[u8], a: usize, b: usize) -> Option<(u32, u32, PlaneFrame)> {
    let one = 1.0f64.to_le_bytes();
    let is_one = |i: usize| d.get(i..i + 8) == Some(&one[..]);
    let zeros = |i: usize, n: usize| d.get(i..i + n).map_or(false, |s| s.iter().all(|&x| x == 0));
    let b = b.min(d.len());
    let mut e = b.saturating_sub(12);
    while e >= a + 64 && e + 12 <= b {
        let mark = (1..=8).contains(&d[e]) && d[e + 1..e + 4] == [0, 0, 0] && (0xfb..=0xff).contains(&d[e + 4]) && d[e + 5..e + 8] == [0xff; 3] && d[e + 8..e + 12] == [0; 4];
        // the position of the record's closing 1.0
        let p = if !mark {
            None
        } else if zeros(e - 3, 3) && is_one(e - 11) {
            Some(e - 11)
        } else if e >= a + 64 && d[e - 1] == 0 && is_one(e - 9) && zeros(e - 32, 23) && d.get(e - 37..e - 32) == Some(&[0, 1, 0, 0, 0]) && is_one(e - 45) {
            Some(e - 45)
        } else {
            None
        };
        if let Some(p) = p.filter(|p| *p >= a + 24 + 73 + 14) {
            let v = |i: usize| f64_at(d, i).filter(|x| x.is_finite() && x.abs() < 1e4);
            if let (Some(t0), Some(t1), Some(t2)) = (v(p - 24), v(p - 16), v(p - 8)) {
                let t = [t0, t1, t2];
                // with a rotation: the flag byte 1 and nine f64 in front of the translation, an orthonormal matrix
                let rot = (d[p - 97] == 1).then(|| (0..9).map(|k| v(p - 96 + 8 * k)).collect::<Option<Vec<f64>>>()).flatten().filter(|m| {
                    let col = |c: usize| [m[c], m[3 + c], m[6 + c]];
                    let dot = |x: [f64; 3], y: [f64; 3]| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
                    let (u, w, n) = (col(0), col(1), col(2));
                    (dot(u, u) - 1.0).abs() < 1e-6 && (dot(w, w) - 1.0).abs() < 1e-6 && (dot(n, n) - 1.0).abs() < 1e-6 && dot(u, w).abs() < 1e-6 && dot(u, n).abs() < 1e-6 && dot(w, n).abs() < 1e-6
                });
                let has = rot.is_some();
                let (m, head) = match rot {
                    Some(m) => (m, p - 97),
                    None => (vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], p - 25),
                };
                if rot_ok(d, head) && (has || d[head] == 0) {
                    let o = |r: usize| -(m[3 * r] * t[0] + m[3 * r + 1] * t[1] + m[3 * r + 2] * t[2]);
                    let (src, sel) = (u32_at(d, head - 14)?, u32_at(d, head - 4)?);
                    return Some((src, sel, PlaneFrame { x: [m[0], m[3], m[6]], y: [m[1], m[4], m[7]], o: [o(0), o(1), o(2)], verified: false }));
                }
            }
        }
        if e == 0 {
            break;
        }
        e -= 1;
    }
    None
}

/// The head of an own-transform record in front of its flag byte at `head`: the flag is 0 or 1, the selector at most 3 and
/// the two bytes before the selector zero.
fn rot_ok(d: &[u8], head: usize) -> bool {
    head >= 14 && d[head] <= 1 && u32_at(d, head - 4).map_or(false, |s| s <= 3) && d[head - 6..head - 4] == [0, 0]
}

/// Maps the tags seen in point handle lists to curve classes. The classes brought in inline by the lists are curve classes in
/// the order the stream declares them; observed tags are ordered the same way. When several classes are declared the observed
/// tags are matched to them in order (the nearest-by-number choice when fewer tags than classes were seen).
fn resolve_tags(observed: &mut Vec<u16>, declared: &[(String, u16)]) -> HashMap<u16, HandleClass> {
    observed.sort_unstable();
    observed.dedup();
    // curve classes in declaration order with their estimated tag
    let classes: Vec<(HandleClass, u16)> = declared.iter().filter_map(|(n, t)| curve_class_of(n).map(|c| (c, *t))).collect();
    let mut map = HashMap::new();
    if classes.is_empty() {
        return map;
    }
    // choose the monotone injective assignment of observed tags to classes with the least total distance
    fn best(obs: &[u16], cls: &[(HandleClass, u16)], i: usize, j: usize, cost: u64, cur: &mut Vec<(u16, HandleClass)>, out: &mut (u64, Vec<(u16, HandleClass)>)) {
        if i == obs.len() {
            if cost < out.0 {
                *out = (cost, cur.clone());
            }
            return;
        }
        if obs.len() - i > cls.len() - j.min(cls.len()) {
            return;
        }
        for k in j..cls.len() {
            let dist = (obs[i] as i64 - cls[k].1 as i64).unsigned_abs();
            cur.push((obs[i], cls[k].0));
            best(obs, cls, i + 1, k + 1, cost + dist, cur, out);
            cur.pop();
        }
    }
    if observed.len() <= classes.len() {
        let mut out = (u64::MAX, vec![]);
        best(observed, &classes, 0, 0, 0, &mut vec![], &mut out);
        for (t, c) in out.1 {
            map.insert(t, c);
        }
    }
    map
}

/// Reads the sketches of a `Config-N-ResolvedFeatures` stream.
pub fn parse(d: &[u8], limits: &Limits) -> R<SketchSet> {
    if d.len() > limits.max_stream {
        return Err(SldprtError::new("limit.stream", format!("feature stream of {} bytes exceeds the limit", d.len())));
    }
    if d.len() < 16 {
        return Err(SldprtError::new("sketch.malformed", "feature stream too short"));
    }
    let modern = is_modern(d);
    let ents = entities(d, modern, MAX_ENTITIES)?;
    let (feats, params) = named_records(d, modern, MAX_FEATURES)?;
    let declared = class_tags(d, modern);
    let mut observed: Vec<u16> = vec![];
    for e in &ents {
        if let RawEnt::P(p) = e {
            for (t, _) in &p.handles {
                if let Tag::Tag(t) = t {
                    observed.push(*t);
                }
            }
        }
    }
    let mut tag_class = resolve_tags(&mut observed, &declared);
    let (_, planes) = plane_refs(d);

    // feature ranges
    let mut features: Vec<FeatureRec> = vec![];
    let mut classes_at: Vec<(usize, usize, &str)> = vec![];
    let mut i = 0;
    while i + 6 < d.len() {
        if d[i] == 0xff && d[i + 1] == 0xff {
            if let Some((n, next)) = class_decl(d, i) {
                classes_at.push((i, next, n));
                i = next;
                continue;
            }
        }
        i += 1;
    }
    for (n, (off, name, id, word, op)) in feats.iter().enumerate() {
        let end = feats.get(n + 1).map_or(d.len(), |f| f.0);
        features.push(FeatureRec {
            name: name.clone(),
            id: *id,
            word: *word,
            op: *op,
            offset: *off,
            end,
            // a class is declared right before the first object of that class: the declaration that ends where a record starts is
            // that record's, not the previous one's
            classes: classes_at.iter().filter(|(o, e, _)| (o >= off && *e != end) || *e == *off).map(|(_, _, n)| n.to_string()).filter({
                let _ = &end;
                |_| true
            }).collect(),
            params: params.iter().filter(|p| p.offset >= *off && p.offset < end).cloned().collect(),
            end_type: None,
            from_type: None,
        });
    }

    // the class token of `moEndSpec_c`: the walk of `class_tags` drifts in a big stream, so the token is taken from the stream itself:
    // the one that stands in front of the object's fixed start (`00 00 01 00`, an end type below 16 sixteen bytes on), as often as
    // there are extrusion features after the first (which declares the class instead of using a token), nearest the estimate
    let n_ext = features.iter().filter(|f| f.word == 0x0140 || f.word == 0x01ca).count();
    let est_end = declared.iter().find(|(n, _)| n == "moEndSpec_c").map(|(_, t)| *t);
    let end_tag = if n_ext > 1 {
        let mut count: HashMap<u16, usize> = HashMap::new();
        for i in 0..d.len().saturating_sub(24) {
            let t = u16::from_le_bytes([d[i], d[i + 1]]);
            if t & 0x8000 != 0 && t != 0xffff && d[i + 2..i + 6] == [0, 0, 1, 0] && u32_at(d, i + 18).map_or(false, |v| v < 16) {
                *count.entry(t).or_default() += 1;
            }
        }
        // (a token is a small class number: the high bytes of a negative double look like one, `0xbfxx`, and are left out)
        let near = |t: u16| est_end.map_or(true, |e| (t as i64 - e as i64).abs() < 0x1000) && t < 0xbc00;
        let best = count.iter().filter(|(t, &c)| near(**t) && c >= ((n_ext - 1) / 2).max(1) && c <= n_ext).map(|(t, c)| (*t, *c)).max_by_key(|(t, c)| (*c, std::cmp::Reverse(est_end.map_or(0, |e| (*t as i64 - e as i64).abs()))));
        best.map(|b| b.0).or(est_end)
    } else {
        est_end
    };
    let mut declared_end = declared.clone();
    if let Some(t) = end_tag {
        declared_end.retain(|(n, _)| n != "moEndSpec_c");
        declared_end.push(("moEndSpec_c".to_string(), t));
    }
    for f in features.iter_mut() {
        f.end_type = object_word(d, f, &declared_end, if f.classes.iter().any(|c| c == "moRevEndSpec_c") { "moRevEndSpec_c" } else { "moEndSpec_c" }, 16, &[0, 0, 1, 0]).or_else(|| object_word(d, f, &declared, "moRevEndSpec_c", 0, &[]));
        f.from_type = object_word(d, f, &declared, "moFromEndSpec_c", 0, &[]);
    }
    // the curve records say which class a handle tag is (the estimate above drifts with the class numbers in a big stream)
    for (t, c) in tags_by_records(&features, &ents) {
        tag_class.insert(t, c);
    }
    let point_tag = point_tag_by_relations(d, &features, &ents, modern, &tag_class);
    let mut sketches = vec![];
    for f in &features {
        let in_range: Vec<&RawEnt> = ents.iter().filter(|e| {
            let at = match e {
                RawEnt::P(p) => p.at,
                RawEnt::S(s) => s.at,
            };
            at >= f.offset && at < f.end
        }).collect();
        let pts: Vec<&RawPoint> = in_range.iter().filter_map(|e| if let RawEnt::P(p) = e { Some(p) } else { None }).collect();
        if pts.is_empty() {
            continue;
        }
        let segs: Vec<&RawSeg> = in_range.iter().filter_map(|e| if let RawEnt::S(s) = e { Some(s) } else { None }).collect();
        // (the origin feature holds one point and no curve: not a sketch)
        if segs.is_empty() && pts.iter().all(|p| p.origin) {
            continue;
        }
        let mut sk = build_sketch(f, &pts, &segs, &tag_class, &planes);
        if !pts.iter().any(|p| p.space) {
            if let Some((src, sel, fr)) = own_frame(d, f.offset, f.end.min(d.len())) {
                sk.own_frame = Some(fr);
                sk.own_ref = Some((src, sel));
            }
        }
        let (rels, raw_dims) = relations(d, f, modern, &tag_class, &declared, point_tag);
        sk.relations = rels;
        resolve_centres(&mut sk);
        sk.dims = classify_dims(&sk, &f.params, &raw_dims, &|_| true);
        sk.raw_dims = raw_dims;
        sketches.push(sk);
    }
    Ok(SketchSet { modern, features, sketches })
}

/// The u32 at `at` bytes after the first object of class `name` inside the feature record `f`: the object is introduced by its
/// class declaration (the first object of the class in the stream) or by the class token the walk of `class_tags` gave it (a
/// token is an estimate, so the bytes right after it must start with `prefix`).
fn object_word(d: &[u8], f: &FeatureRec, declared: &[(String, u16)], name: &str, at: usize, prefix: &[u8]) -> Option<u32> {
    let end = f.end.min(d.len());
    let mut i = f.offset;
    let tag = declared.iter().find(|(n, _)| n == name).map(|(_, t)| *t);
    while i + 6 < end {
        if d[i] == 0xff && d[i + 1] == 0xff {
            if let Some((n, next)) = class_decl(d, i) {
                if n == name {
                    return u32_at(d, next + at);
                }
                i = next;
                continue;
            }
        }
        if Some(u16_at(d, i)?) == tag && d.get(i + 2..i + 2 + prefix.len()) == Some(prefix) && !prefix.is_empty() {
            return u32_at(d, i + 2 + at);
        }
        i += 1;
    }
    None
}

/// The class of each handle tag as the curve records show it: a line or arc record is the `k`-th of its class in its sketch,
/// and its two end points list the handle `<tag> k` of that class. A tag is placed when the records that name it this way
/// agree (nine in ten of them).
fn tags_by_records(features: &[FeatureRec], ents: &[RawEnt]) -> HashMap<u16, HandleClass> {
    // tag -> (as a line's, as an arc's)
    let mut votes: HashMap<u16, [usize; 2]> = HashMap::new();
    let at = |e: &RawEnt| match e {
        RawEnt::P(p) => p.at,
        RawEnt::S(s) => s.at,
    };
    let mut i = 0;
    for f in features {
        while i < ents.len() && at(&ents[i]) < f.offset {
            i += 1;
        }
        let from = i;
        while i < ents.len() && at(&ents[i]) < f.end {
            i += 1;
        }
        let pts: Vec<&RawPoint> = ents[from..i].iter().filter_map(|e| if let RawEnt::P(p) = e { Some(p) } else { None }).collect();
        let mut n = [0u16; 2];
        for e in &ents[from..i] {
            let RawEnt::S(s) = e else { continue };
            let k = match own_class(s) {
                Some(HandleClass::Line) => 0,
                Some(HandleClass::Arc) => 1,
                _ => continue,
            };
            if s.flag > 1 {
                continue;
            }
            let slot = n[k];
            n[k] += 1;
            let (Some(a), Some(c)) = (pts.get(s.a as usize), pts.get(s.c as usize)) else { continue };
            if s.a == s.c {
                // (a circle: the point it is stored by lists its handle)
                for h in &a.handles {
                    if let (Tag::Tag(t), true, 1) = (h.0, h.1 == slot, k) {
                        votes.entry(t).or_default()[1] += 1;
                    }
                }
                continue;
            }
            for h in &a.handles {
                if let (Tag::Tag(t), true, true) = (h.0, h.1 == slot, c.handles.contains(h)) {
                    votes.entry(t).or_default()[k] += 1;
                }
            }
        }
    }
    let mut out = HashMap::new();
    for (t, v) in votes {
        let (k, best, other) = if v[0] >= v[1] { (HandleClass::Line, v[0], v[1]) } else { (HandleClass::Arc, v[1], v[0]) };
        if best >= 1 && best >= 9 * other {
            out.insert(t, k);
        }
    }
    out
}

/// The tag of the point handles, as the relations of the whole stream show it: the relations between points (coincident,
/// midpoint, same x, same y, symmetric) name points by a handle of a class no point's curve list uses, so the tag is the one
/// those relations use most among the tags that are not a line's or an arc's. `None` unless one tag clearly leads (the
/// estimate from the class numbering then stands).
fn point_tag_by_relations(d: &[u8], features: &[FeatureRec], ents: &[RawEnt], modern: bool, tc: &HashMap<u16, HandleClass>) -> Option<u16> {
    let mut seen: HashMap<u16, usize> = HashMap::new();
    let at = |e: &RawEnt| match e {
        RawEnt::P(p) => p.at,
        RawEnt::S(s) => s.at,
    };
    let mut i = 0;
    for f in features {
        while i < ents.len() && at(&ents[i]) < f.offset {
            i += 1;
        }
        let from = i;
        while i < ents.len() && at(&ents[i]) < f.end {
            i += 1;
        }
        let n = ents[from..i].iter().filter(|e| matches!(e, RawEnt::P(_))).count();
        if n == 0 {
            continue;
        }
        for (t, hs) in raw_relations(d, f, modern) {
            if !matches!(t, 9 | 11 | 12 | 25 | 26) {
                continue;
            }
            for (tag, id) in hs {
                if let Tag::Tag(tag) = tag {
                    if !tc.contains_key(&tag) && (id as usize) < n {
                        *seen.entry(tag).or_default() += 1;
                    }
                }
            }
        }
    }
    let mut v: Vec<(u16, usize)> = seen.into_iter().collect();
    v.sort_by_key(|x| std::cmp::Reverse(x.1));
    match v.as_slice() {
        [(t, c), rest @ ..] if *c >= 2 && rest.first().map_or(true, |r| *c >= 3 * r.1) => Some(*t),
        _ => None,
    }
}

fn class_of(t: Tag, m: &HashMap<u16, HandleClass>) -> HandleClass {
    match t {
        Tag::Inline(c) => c,
        Tag::Tag(t) => m.get(&t).copied().unwrap_or(HandleClass::Other),
    }
}

fn build_sketch(f: &FeatureRec, pts: &[&RawPoint], segs: &[&RawSeg], tc: &HashMap<u16, HandleClass>, planes: &[(usize, u32, Option<[f64; 12]>)]) -> Sketch {
    let mut notes = vec![];
    let mut points: Vec<SkPoint> = pts
        .iter()
        .map(|p| SkPoint {
            id: p.id,
            x: p.x,
            y: p.y,
            located: p.located,
            role: if p.name.is_some() || p.counters.0 == 6 { PointRole::External } else if p.counters == (2, 2) { PointRole::Rim } else { PointRole::Free },
            name: p.name.clone(),
            counters: p.counters,
            on: p.handles.iter().map(|(t, id)| CurveHandle { class: class_of(*t, tc), id: *id }).collect(),
        })
        .collect();
    let n = points.len();
    let mut curves = vec![];
    // handles already given to a curve: two curves over the same end points (a line and the arc of a half circle) each take one
    let mut used: Vec<CurveHandle> = vec![];
    let mut skipped = 0usize;
    // a curve's handle id is its position among the records of its class (lines; arcs and circles) in the sketch, counted over
    // every record of the lists, also those whose end points this reader cannot place
    let (mut n_line, mut n_arc) = (0u16, 0u16);
    for s in segs {
        let (a, c) = (s.a as usize, s.c as usize);
        // the record's own type word (the low half of `sense`): 0 a line, 1 or 0xffff an arc or circle, which also stores its centre
        let own = own_class(s);
        let slot = match own {
            Some(HandleClass::Line) if s.flag <= 1 => {
                n_line += 1;
                Some(CurveHandle { class: HandleClass::Line, id: n_line - 1 })
            }
            Some(HandleClass::Arc) if s.flag <= 1 => {
                n_arc += 1;
                Some(CurveHandle { class: HandleClass::Arc, id: n_arc - 1 })
            }
            _ => None,
        };
        let construction = s.flag == 0;
        // a curve record's flag is 0 (construction) or 1; other values and indices outside the point list belong to records
        // of the same shape that are not sketch curves (counted, not read)
        if s.flag > 1 || a >= n || c >= n {
            // (a record whose selector has bit 0 set and which is in no contour is not a curve of the sketch: every record of the
            // local corpora with an index past the point list is one of these, so it is no gap in the reading)
            if before_own_frame() || !(s.flag == 0 && s.sel.map_or(false, |x| x & 1 != 0)) {
                skipped += 1;
            }
            continue;
        }
        // (an arc or circle record has `FFFE FFFF` after its centre's index; an ellipse the indices of four distinct points)
        let axes = &s.tail[1..5];
        if a == c && s.tail[1] != 0xfffe && axes.iter().all(|&k| (k as usize) < n) && (0..4).all(|i| (0..i).all(|j| axes[i] != axes[j])) {
            // an ellipse: the rim point, the centre and the axis points are listed
            match ellipse_of(&points, a, &s.tail) {
                Some((centre, major, minor)) => {
                    for k in [centre, major] {
                        points[k].role = PointRole::Axis;
                    }
                    for &k in &s.tail[1..5] {
                        if (k as usize) < n && points[k as usize].role == PointRole::Free {
                            points[k as usize].role = PointRole::Axis;
                        }
                    }
                    let handle = points[a].on.iter().find(|h| !used.contains(h)).copied();
                    used.extend(handle);
                    points[a].role = PointRole::Rim;
                    curves.push(SkCurve::Ellipse { rim: a, centre, major, minor, construction, handle: handle.map(|h| h.id) });
                }
                None => {
                    notes.push("an ellipse whose axis points do not check".into());
                    curves.push(SkCurve::Unresolved { a, b: c, construction });
                }
            }
            continue;
        }
        // an arc or circle whose stored centre is a point with no id (`FFFFFFFF`) is a record the sketch no longer uses (a
        // fillet that was replaced: a line then spans its ends): it keeps its place in the count and is not a curve
        if a != c && own == Some(HandleClass::Arc) && stored_centre(s).and_then(|k| points.get(k)).map_or(false, |p| p.id == u32::MAX) {
            continue;
        }
        // the handle: the record's position in its class (a point's own list of handles holds only some of its curves, so it
        // cannot contradict the position); a record with no type this reader knows takes a handle both ends list
        let by_slot = |_pts: &[SkPoint], used: &[CurveHandle]| -> Option<CurveHandle> { slot.filter(|h| !used.contains(h)) };
        if a == c {
            points[a].role = PointRole::Rim;
            let handle = by_slot(&points, &used).filter(|h| h.class == HandleClass::Arc).or_else(|| points[a].on.iter().find(|h| h.class == HandleClass::Arc && !used.contains(h)).copied());
            used.extend(handle);
            curves.push(SkCurve::Circle { rim: a, centre: None, centre_certain: false, construction, handle: handle.map(|h| h.id), sense: s.sense, stored: stored_centre(s) });
            continue;
        }
        // the class: a handle both end points list and no earlier curve took
        let shared = by_slot(&points, &used).or_else(|| points[a].on.iter().find(|h| points[c].on.contains(h) && !used.contains(h)).copied());
        used.extend(shared);
        match own.or(shared.map(|h| h.class)) {
            Some(HandleClass::Arc) => {
                curves.push(SkCurve::Arc { start: a, end: c, centre: None, centre_certain: false, construction, handle: shared.map(|h| h.id), sense: s.sense, stored: stored_centre(s) });
            }
            Some(HandleClass::Line) | None => curves.push(SkCurve::Line { a, b: c, construction, handle: shared.map(|h| h.id), sense: s.sense }),
            Some(_) => {
                notes.push("a curve of a class this reader does not read (ellipse, spline, ...)".into());
                curves.push(SkCurve::Unresolved { a, b: c, construction });
            }
        }
    }
    if skipped > 0 {
        notes.push(format!("{skipped} curve-shaped records were not curves of this sketch"));
    }
    let plane_refs: Vec<u32> = planes.iter().filter(|(o, id, _)| *o >= f.offset && *o < f.end && *id <= 0xffff).map(|(_, id, _)| *id).collect();
    let plane_frames: Vec<(u32, [f64; 12])> = planes.iter().filter(|(o, id, _)| *o >= f.offset && *o < f.end && *id <= 0xffff).filter_map(|(_, id, fr)| fr.map(|m| (*id, m))).collect();
    Sketch { name: f.name.clone(), feature_id: f.id, plane: PlaneRef::Unknown, plane_refs, plane_frames, stored_frame: None, own_frame: None, own_ref: None, principal: None, points, curves, params: f.params.clone(), relations: vec![], dims: vec![], raw_dims: vec![], offset: f.offset, notes }
}

/// The class a curve record states itself: its type word (the u16 after the double -1.0, the low half of `sense`) is 0 for a
/// line and 1 or `FFFF` for an arc or circle, whose record also stores its centre.
fn own_class(s: &RawSeg) -> Option<HandleClass> {
    match s.sense? as u32 & 0xffff {
        0 => Some(HandleClass::Line),
        1 | 0xffff if stored_centre(s).is_some() => Some(HandleClass::Arc),
        _ => None,
    }
}

/// The centre index an arc or circle record stores (its first tail word, followed by `FFFE FFFF`), when the record has that shape.
fn stored_centre(s: &RawSeg) -> Option<usize> {
    (s.tail[1] == 0xfffe && s.tail[2] == 0xffff).then_some(s.tail[0] as usize)
}

/// The centre, the end of the major semi-axis and the minor semi-axis of the ellipse the record names: among the points the
/// record lists (the rim point and the four axis end points) two lie perpendicular to each other from the centre, and every
/// listed point lies on the ellipse with those semi-axes.
fn ellipse_of(points: &[SkPoint], rim: usize, tail: &[u16; 6]) -> Option<(usize, usize, f64)> {
    let centre = tail[0] as usize;
    let c = points.get(centre).filter(|p| p.located)?;
    let mut cands: Vec<usize> = vec![rim];
    for &k in &tail[1..5] {
        let k = k as usize;
        if k != centre && !cands.contains(&k) {
            cands.push(k);
        }
    }
    let at = |k: usize| points.get(k).filter(|p| p.located).map(|p| (p.x - c.x, p.y - c.y));
    let vs: Vec<(usize, (f64, f64))> = cands.iter().filter_map(|&k| at(k).map(|v| (k, v))).collect();
    if vs.len() != cands.len() {
        return None;
    }
    for i in 0..vs.len() {
        for j in i + 1..vs.len() {
            let (u, v) = (vs[i].1, vs[j].1);
            let (lu, lv) = (u.0.hypot(u.1), v.0.hypot(v.1));
            if lu < 1e-12 || lv < 1e-12 || (u.0 * v.0 + u.1 * v.1).abs() > 1e-9 * lu * lv {
                continue;
            }
            let (eu, ev) = ((u.0 / lu, u.1 / lu), (v.0 / lv, v.1 / lv));
            let ok = vs.iter().all(|(_, w)| {
                let (x, y) = ((w.0 * eu.0 + w.1 * eu.1) / lu, (w.0 * ev.0 + w.1 * ev.1) / lv);
                (x * x + y * y - 1.0).abs() < 1e-6
            });
            if ok {
                return Some(if lu >= lv { (centre, vs[i].0, lv) } else { (centre, vs[j].0, lu) });
            }
        }
    }
    None
}

/// The relations of a sketch: `u32 type`, `02 00 00 00 00 00 FE FF 00 00`, then the handles of what is related. The point
/// handle tag is estimated from the numbering (its distance below the line tag in the CArchive count is stable) because points
/// are named only by this handle class.
fn relations(d: &[u8], f: &FeatureRec, modern: bool, tc: &HashMap<u16, HandleClass>, declared: &[(String, u16)], point_tag: Option<u16>) -> (Vec<Relation>, Vec<(usize, Vec<RelTarget>)>) {
    let raw = raw_relations(d, f, modern);
    let end = f.end.min(d.len());
    // the handles written after each parameter record (the operands of a dimension): the first handle found after the value
    let mut raw_dims: Vec<(usize, Vec<(Tag, u16)>)> = vec![];
    for (pi, p) in f.params.iter().enumerate() {
        let stop = f.params.get(pi + 1).map_or(end, |q| q.offset).min(p.end + 240).min(end);
        let mut k = p.end;
        let mut found = vec![];
        while k + 8 <= stop {
            let hs = parse_handles(d, k, stop, modern);
            if !hs.is_empty() {
                found = hs;
                break;
            }
            k += 1;
        }
        raw_dims.push((pi, found));
    }
    relations_of(raw, raw_dims, tc, declared, point_tag)
}

/// The relation records of a feature's range: the type and the handles as written.
fn raw_relations(d: &[u8], f: &FeatureRec, modern: bool) -> Vec<(u32, Vec<(Tag, u16)>)> {
    let mut raw: Vec<(u32, Vec<(Tag, u16)>)> = vec![];
    let end = f.end.min(d.len());
    let mut i = f.offset;
    let weak = std::env::var_os("SKETCH_ROW_FLAG1").is_some();
    while i + 16 <= end {
        // `<u32 type> 02 00 00 00`, two (2015 to 2022 streams) or four (2016 streams) zero bytes, `FE FF 00 00`
        // (a row whose flag word is 1 is not read: `SKETCH_ROW_FLAG1=1` reads those rows too, for the research counts of how many
        // of them hold on the geometry)
        if d[i + 4..i + 8] == [2, 0, 0, 0] || (weak && d[i + 4..i + 8] == [2, 0, 1, 0]) {
            let zc = if d[i + 8..i + 14] == [0, 0, 0xfe, 0xff, 0, 0] {
                Some(2)
            } else if d.get(i + 8..i + 16) == Some(&[0, 0, 0, 0, 0xfe, 0xff, 0, 0]) {
                Some(4)
            } else {
                None
            };
            if let (Some(zc), Some(t)) = (zc, u32_at(d, i)) {
                if t < 4096 {
                    let at = i + 8 + zc + 4;
                    raw.push((t, parse_handles(d, at, end.min(at + 200), modern)));
                    i = at;
                    continue;
                }
            }
        }
        i += 1;
    }
    raw
}

fn relations_of(raw: Vec<(u32, Vec<(Tag, u16)>)>, raw_dims: Vec<(usize, Vec<(Tag, u16)>)>, tc: &HashMap<u16, HandleClass>, declared: &[(String, u16)], point_tag: Option<u16>) -> (Vec<Relation>, Vec<(usize, Vec<RelTarget>)>) {
    let est = |n: &str| declared.iter().find(|(c, _)| c == n).map(|(_, t)| *t as i64);
    let obs = |c: HandleClass| tc.iter().filter(|(_, k)| **k == c).map(|(t, _)| *t as i64).min();
    let anchor = [("sgLineHandle", HandleClass::Line), ("sgArcHandle", HandleClass::Arc)].iter().find_map(|(n, c)| Some((est(n)?, obs(*c)?)));
    let want = match (est("sgPointHandle"), anchor) {
        (Some(p), Some((e, o))) => Some(o - (e - p)),
        _ => None,
    };
    let tag_of = |(t, _): &(Tag, u16)| if let Tag::Tag(t) = t { Some(*t) } else { None };
    let rel_unknown: Vec<u16> = raw.iter().flat_map(|(_, h)| h.iter()).filter_map(tag_of).filter(|t| !tc.contains_key(t)).collect();
    let dim_unknown: Vec<u16> = raw_dims.iter().flat_map(|(_, h)| h.iter()).filter_map(tag_of).filter(|t| !tc.contains_key(t)).collect();
    let pick = |unknown: &[u16]| want.and_then(|w| unknown.iter().copied().filter(|t| (*t as i64 - w).abs() <= 6).min_by_key(|t| (*t as i64 - w).abs()));
    // (the point handle tag comes from the relations; the dimensions' handles are used only where the relations give none)
    // (the tag the stream's own point relations settle comes first: see `point_tag_by_relations`)
    let pt_tag = point_tag.or_else(|| pick(&rel_unknown)).or_else(|| pick(&dim_unknown));
    let target = |(tag, id): (Tag, u16)| match tag {
        Tag::Inline(HandleClass::Point) => RelTarget::Point(id as usize),
        Tag::Inline(HandleClass::Line) => RelTarget::Line(id),
        Tag::Inline(HandleClass::Arc) => RelTarget::Arc(id),
        Tag::Inline(_) => RelTarget::Other(id),
        Tag::Tag(t) if Some(t) == pt_tag => RelTarget::Point(id as usize),
        Tag::Tag(t) => match tc.get(&t) {
            Some(HandleClass::Line) => RelTarget::Line(id),
            Some(HandleClass::Arc) => RelTarget::Arc(id),
            // (a class whose first object was declared inline in a point's list has no observed tag: the number the walk of
            // `class_tags` gave its declaration, exact in a small stream)
            _ => match declared.iter().find(|(_, x)| *x == t).map(|(n, _)| n.as_str()) {
                Some("sgLineHandle") => RelTarget::Line(id),
                Some("sgArcHandle") => RelTarget::Arc(id),
                Some("sgPointHandle") => RelTarget::Point(id as usize),
                _ => RelTarget::Other(id),
            },
        },
    };
    let dims: Vec<(usize, Vec<RelTarget>)> = raw_dims.into_iter().map(|(i, hs)| (i, hs.into_iter().map(target).collect())).collect();
    let rels = raw
        .into_iter()
        .map(|(t, hs)| Relation {
            kind: match t {
                4 => RelationKind::Horizontal,
                5 => RelationKind::Vertical,
                9 => RelationKind::Coincident,
                27 => RelationKind::Collinear,
                14 | 57 => RelationKind::Equal,
                6 => RelationKind::Tangent,
                12 => RelationKind::Midpoint,
                11 => RelationKind::Symmetric,
                25 => RelationKind::HorizontalPoints,
                26 => RelationKind::VerticalPoints,
                o => RelationKind::Other(o),
            },
            targets: hs.into_iter().map(target).collect(),
        })
        .collect();
    (rels, dims)
}

/// The dimensions whose operands decoded and whose parameter value is the measure of those operands on the sketch's own geometry.
/// A parameter record is written for the driving value and again for its display: the first that matches is kept, one dimension
/// per set of operands and kind.
fn classify_dims(sk: &Sketch, params: &[Param], raw: &[(usize, Vec<RelTarget>)], keep: &dyn Fn(&Param) -> bool) -> Vec<Dimension> {
    let mut out: Vec<Dimension> = vec![];
    let pt = |i: usize| sk.points.get(i).filter(|p| p.located).map(|p| (p.x, p.y));
    let line = |h: u16| sk.curves.iter().find_map(|c| match c {
        SkCurve::Line { a, b, handle: Some(x), .. } if *x == h => Some((pt(*a)?, pt(*b)?)),
        _ => None,
    });
    let arc = |h: u16| sk.curves.iter().find(|c| matches!(c, SkCurve::Arc { handle: Some(x), .. } | SkCurve::Circle { handle: Some(x), .. } if *x == h));
    let line_start = |h: u16| sk.curves.iter().find_map(|c| match c {
        SkCurve::Line { a, handle: Some(x), .. } if *x == h => Some(*a),
        _ => None,
    });
    let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 + 1e-7 * b.abs();
    for (pi, targets) in raw {
        let Some(p) = params.get(*pi) else { continue };
        if !keep(p) {
            continue;
        }
        let v = p.value;
        if !v.is_finite() || targets.is_empty() || targets.iter().any(|t| matches!(t, RelTarget::Other(_))) {
            continue;
        }
        // (measure code 41: the value is twice the distance of the operands)
        let doubled = p.measure == Some(41) && !before_own_frame();
        let kind = match targets.as_slice() {
            [RelTarget::Arc(h)] => arc(*h).and_then(|c| sk.radius(c)).and_then(|r| if close(v, r) { Some(DimKind::Radius) } else if close(v, 2.0 * r) { Some(DimKind::Diameter) } else { None }),
            [RelTarget::Point(a), RelTarget::Point(b)] => match (pt(*a), pt(*b)) {
                (Some(p), Some(q)) => {
                    let (dx, dy) = ((q.0 - p.0).abs(), (q.1 - p.1).abs());
                    if doubled {
                        close(v, 2.0 * dx.hypot(dy)).then_some(DimKind::DoubleDistance)
                    } else if close(v, dx.hypot(dy)) {
                        Some(DimKind::Distance)
                    } else if close(v, dx) {
                        Some(DimKind::HDist)
                    } else if close(v, dy) {
                        Some(DimKind::VDist)
                    } else {
                        None
                    }
                }
                _ => None,
            },
            [RelTarget::Point(a), RelTarget::Line(h)] => match (pt(*a), line(*h)) {
                (Some(p), Some((l0, l1))) => {
                    let (ux, uy) = (l1.0 - l0.0, l1.1 - l0.1);
                    let l = ux.hypot(uy);
                    let dist = if l > 0.0 { ((p.0 - l0.0) * uy - (p.1 - l0.1) * ux).abs() / l } else { f64::NAN };
                    if doubled {
                        close(v, 2.0 * dist).then_some(DimKind::DoubleDistance)
                    } else {
                        close(v, dist).then_some(DimKind::Distance)
                    }
                }
                _ => None,
            },
            [RelTarget::Line(h1), RelTarget::Line(h2)] => match (line(*h1), line(*h2)) {
                (Some((a0, a1)), Some((b0, b1))) => {
                    let (ux, uy) = (a1.0 - a0.0, a1.1 - a0.1);
                    let (wx, wy) = (b1.0 - b0.0, b1.1 - b0.1);
                    let (lu, lw) = (ux.hypot(uy), wx.hypot(wy));
                    if lu > 0.0 && lw > 0.0 {
                        let th = ((ux * wx + uy * wy) / (lu * lw)).clamp(-1.0, 1.0).acos();
                        let parallel = (ux * wy - uy * wx).abs() < 1e-9 * lu * lw;
                        let gap = ((b0.0 - a0.0) * uy - (b0.1 - a0.1) * ux).abs() / lu;
                        if doubled {
                            (parallel && close(v, 2.0 * gap)).then_some(DimKind::DoubleDistance)
                        } else if parallel && close(v, gap) {
                            Some(DimKind::Distance)
                        } else if (close(v, th) || close(v, std::f64::consts::PI - th) || close(v, std::f64::consts::TAU - th)) && v < 7.0 {
                            Some(DimKind::Angle)
                        } else {
                            None
                        }
                    } else {
                        None
                    }
                }
                _ => None,
            },
            _ => None,
        };
        if let Some(kind) = kind {
            // the distance of two parallel lines is given as the distance from the first line's start point to the second line
            // (the same measure, in the operands of a point-to-line distance)
            let targets = match (kind, targets.as_slice()) {
                (DimKind::Distance | DimKind::DoubleDistance, [RelTarget::Line(h1), l2 @ RelTarget::Line(_)]) if !before_own_frame() => match line_start(*h1) {
                    Some(a) => vec![RelTarget::Point(a), *l2],
                    None => targets.clone(),
                },
                _ => targets.clone(),
            };
            if !out.iter().any(|d| d.kind == kind && d.targets == targets) {
                out.push(Dimension { name: p.name.clone(), kind, value: v, targets, offset: p.offset });
            }
        }
    }
    out
}

fn dist(points: &[SkPoint], a: usize, b: usize) -> f64 {
    (points[a].x - points[b].x).hypot(points[a].y - points[b].y)
}

/// A point that can be a centre: stored with no curve handle (a centre lies on no curve), not an end point.
fn centre_candidates(points: &[SkPoint]) -> Vec<usize> {
    (0..points.len()).filter(|&i| points[i].on.is_empty() && points[i].role != PointRole::Rim).collect()
}

/// Chooses the centre of every arc and circle of a sketch (the stream stores none: an arc is stored by its two end points, a
/// circle by one point on it, and a centre is an ordinary point with no curve handle).
///
/// * An arc's candidates are the handle-less points equidistant from both ends. A circle has no such test: its candidate is
///   the handle-less point written just before its rim point (in every sample), else the sketch's origin reference.
/// * Relations constrain the choice: arcs related as equal have the same radius, a tangent line is at the radius from the
///   centre, tangent arcs have their centres at the sum or difference of the radii. The assignments of candidates that satisfy
///   all of them are searched; when exactly one does, an arc's centre is certain.
/// * A circle's centre is certain only when it is the sketch's only possible centre (one circle, no arcs, one handle-less
///   point), or when a dimension of the sketch equals its diameter or radius ([`confirm_radius`]).
fn resolve_centres(s: &mut Sketch) {
    struct Item {
        curve: usize,
        /// The point the radius is measured from (an arc's start, a circle's rim) and the other end of an arc.
        p: usize,
        q: Option<usize>,
        handle: Option<u16>,
        cands: Vec<usize>,
        prefer: Option<usize>,
        /// The centre index the record itself stores, when it names a usable point (see `stored_centre`).
        stored: Option<usize>,
    }
    let n = s.points.len();
    let d = |a: usize, b: usize| (s.points[a].x - s.points[b].x).hypot(s.points[a].y - s.points[b].y);
    let free: Vec<usize> = (0..n).filter(|&i| s.points[i].located && s.points[i].on.is_empty() && s.points[i].role == PointRole::Free).collect();
    let origin = (0..n).find(|&k| s.points[k].role == PointRole::External && s.points[k].located && s.points[k].name.as_deref().map_or(false, |m| m.contains("Origin")));
    let mut items: Vec<Item> = vec![];
    for (ci, c) in s.curves.iter().enumerate() {
        match c {
            SkCurve::Arc { start, end, handle, stored, .. } => {
                let (a, b) = (*start, *end);
                let tol = 1e-9 * d(a, b).max(1e-3);
                let eq = |k: usize| k != a && k != b && (d(k, a) - d(k, b)).abs() <= tol && d(k, a) > tol;
                let mut cands: Vec<usize> = free.iter().copied().filter(|&k| eq(k)).collect();
                if let Some(o) = origin.filter(|&o| eq(o)) {
                    cands.push(o);
                }
                let prefer = a.max(b).checked_sub(1).filter(|p| cands.contains(p));
                // the centre the record stores: a located point that is neither end, equidistant from both ends
                let st = stored.filter(|&k| k < n && s.points[k].located && eq(k));
                items.push(Item { curve: ci, p: a, q: Some(b), handle: *handle, cands, prefer, stored: st });
            }
            SkCurve::Circle { rim, handle, stored, .. } => {
                let r = *rim;
                let cands: Vec<usize> = match r.checked_sub(1).filter(|&p| free.contains(&p) && d(p, r) > 1e-12) {
                    Some(p) => vec![p],
                    None => origin.filter(|&o| d(o, r) > 1e-12).into_iter().collect(),
                };
                let prefer = cands.first().copied();
                // the stored centre of a circle: a located free point (no curve handle of its own as a centre; the origin
                // reference is stored under a different number) other than the rim; used where the search below is not certain
                // (a stored point that has curves of its own, or is another circle's rim, counts when a dimension of the sketch
                // equals the radius or diameter it gives)
                let st = stored.filter(|&k| {
                    k < n && k != r && s.points[k].located && s.points[k].role != PointRole::External && d(k, r) > 1e-12 && {
                        let clean = s.points[k].on.is_empty() && s.points[k].role == PointRole::Free;
                        let rad = d(k, r);
                        clean || s.params.iter().any(|p| (p.value - rad).abs() < 1e-9 || (p.value - 2.0 * rad).abs() < 1e-9)
                    }
                });
                items.push(Item { curve: ci, p: r, q: None, handle: *handle, cands, prefer, stored: st });
            }
            _ => {}
        }
    }
    if items.is_empty() {
        return;
    }
    let item_of = |h: u16| items.iter().position(|i| i.handle == Some(h));
    let line_of = |h: u16| s.curves.iter().find_map(|c| if let SkCurve::Line { a, b, handle: Some(x), .. } = c { (*x == h).then_some((*a, *b)) } else { None });
    #[derive(Clone, Copy)]
    enum Con {
        EqualR(usize, usize),
        TanLine(usize, (usize, usize)),
        TanArc(usize, usize),
    }
    let mut cons: Vec<Con> = vec![];
    for r in &s.relations {
        match (r.kind, r.targets.as_slice()) {
            (RelationKind::Equal, [RelTarget::Arc(a), RelTarget::Arc(b)]) => {
                if let (Some(i), Some(j)) = (item_of(*a), item_of(*b)) {
                    cons.push(Con::EqualR(i, j));
                }
            }
            (RelationKind::Tangent, [RelTarget::Arc(a), RelTarget::Line(l)] | [RelTarget::Line(l), RelTarget::Arc(a)]) => {
                if let (Some(i), Some(ln)) = (item_of(*a), line_of(*l)) {
                    cons.push(Con::TanLine(i, ln));
                }
            }
            (RelationKind::Tangent, [RelTarget::Arc(a), RelTarget::Arc(b)]) => {
                if let (Some(i), Some(j)) = (item_of(*a), item_of(*b)) {
                    cons.push(Con::TanArc(i, j));
                }
            }
            _ => {}
        }
    }
    let radius = |it: &Item, c: usize| d(it.p, c);
    let ok = |asg: &[Option<usize>], k: usize| -> bool {
        let eps = |r: f64| 1e-9 * r.max(1e-3);
        cons.iter().all(|c| match *c {
            Con::EqualR(i, j) if i == k || j == k => match (asg[i], asg[j]) {
                (Some(a), Some(b)) => (radius(&items[i], a) - radius(&items[j], b)).abs() <= eps(radius(&items[i], a)),
                _ => true,
            },
            Con::TanLine(i, (la, lb)) if i == k => match asg[i] {
                Some(ctr) => {
                    let (u, v) = ((s.points[lb].x - s.points[la].x), (s.points[lb].y - s.points[la].y));
                    let len = u.hypot(v).max(1e-30);
                    let off = ((s.points[ctr].x - s.points[la].x) * v - (s.points[ctr].y - s.points[la].y) * u).abs() / len;
                    (off - radius(&items[i], ctr)).abs() <= eps(off)
                }
                None => true,
            },
            Con::TanArc(i, j) if i == k || j == k => match (asg[i], asg[j]) {
                (Some(a), Some(b)) => {
                    let (r1, r2, dc) = (radius(&items[i], a), radius(&items[j], b), d(a, b));
                    (dc - (r1 + r2)).abs() <= eps(dc) || (dc - (r1 - r2).abs()).abs() <= eps(dc)
                }
                _ => true,
            },
            _ => true,
        })
    };
    // depth-first search over the items that have candidates, fewest first
    let order: Vec<usize> = {
        let mut o: Vec<usize> = (0..items.len()).filter(|&i| !items[i].cands.is_empty()).collect();
        o.sort_by_key(|&i| items[i].cands.len());
        o
    };
    fn dfs(order: &[usize], at: usize, items: &[Item], asg: &mut Vec<Option<usize>>, ok: &dyn Fn(&[Option<usize>], usize) -> bool, sols: &mut Vec<Vec<Option<usize>>>, nodes: &mut usize) {
        if sols.len() >= 2 || *nodes > 50_000 {
            return;
        }
        *nodes += 1;
        let Some(&i) = order.get(at) else {
            sols.push(asg.clone());
            return;
        };
        for &c in &items[i].cands {
            asg[i] = Some(c);
            if ok(asg, i) {
                dfs(order, at + 1, items, asg, ok, sols, nodes);
            }
        }
        asg[i] = None;
    }
    let mut sols: Vec<Vec<Option<usize>>> = vec![];
    let (mut asg, mut nodes) = (vec![None; items.len()], 0usize);
    dfs(&order, 0, &items, &mut asg, &ok, &mut sols, &mut nodes);
    let unique = sols.len() == 1 && nodes <= 50_000;
    let choice: Vec<Option<usize>> = match sols.first() {
        Some(sol) if unique || sols.len() > 1 => sol.clone(),
        _ => items.iter().map(|i| i.prefer.or(i.cands.first().copied())).collect(),
    };
    let arcs = items.iter().filter(|i| i.q.is_some()).count();
    let circles = items.len() - arcs;
    let mut choice = choice;
    for (k, it) in items.iter().enumerate() {
        let (mut centre, mut certain) = (choice[k], false);
        if let Some(_c) = centre {
            certain = if it.q.is_some() {
                unique || it.cands.len() == 1 && sols.len() <= 1
            } else {
                unique && it.cands.len() == 1 && circles == 1 && arcs == 0 && free.len() == 1
            };
        }
        // the centre the record stores itself is the first evidence there is: it settles an arc whose centre the search left open
        // (the relations must still hold with it), and it confirms the choice where both name the same point. A circle's stored
        // number is not an index when the circle is centred on the origin reference (the corpus stores 0 and larger junk there):
        // there the search's choice, confirmed by a dimension, stands.
        // (research knob: the centres as the search alone left them, for the before / after counts of the notes)
        if let Some(st) = it.stored.filter(|_| std::env::var_os("SKETCH_NO_STORED_CENTRE").is_none()) {
            let agrees = centre == Some(st);
            if agrees {
                certain = true;
            } else if !certain {
                let mut asg = choice.clone();
                asg[k] = Some(st);
                // (a circle's stored index passed the filter above: a free located point with no curve of its own; in the corpus
                // every such index agrees with the radius dimension where the sketch has one, and with the search's choice
                // wherever that was settled by a dimension)
                let settled = if it.q.is_some() { ok(&asg, k) } else { true };
                if settled {
                    centre = Some(st);
                    certain = true;
                    choice[k] = centre;
                }
            }
        }
        match &mut s.curves[it.curve] {
            SkCurve::Arc { centre: c, centre_certain, .. } | SkCurve::Circle { centre: c, centre_certain, .. } => {
                *c = centre;
                *centre_certain = certain;
            }
            _ => {}
        }
    }
}

/// Marks the centres of circles as certain where a parameter of the sketch equals their diameter or radius (both stored in
/// metres; a diameter dimension `D` stores the diameter). Returns how many were confirmed.
pub fn confirm_radius(s: &mut Sketch) -> usize {
    let mut n = 0;
    let vals: Vec<f64> = s.params.iter().map(|p| p.value).collect();
    for k in 0..s.curves.len() {
        let SkCurve::Circle { rim, centre: Some(c), centre_certain: false, .. } = s.curves[k].clone() else { continue };
        let r = dist(&s.points, rim, c);
        if vals.iter().any(|v| (v - r).abs() < 1e-9 || (v - 2.0 * r).abs() < 1e-9) {
            if let SkCurve::Circle { centre_certain, .. } = &mut s.curves[k] {
                *centre_certain = true;
                n += 1;
            }
        }
    }
    n
}

/// The `KeyWords` tree lists lengths in the document's display unit: how many of them are a metre, for the units the tree is
/// compared in.
pub fn tree_scale(unit: Option<&str>) -> Option<f64> {
    match unit? {
        "mm" => Some(1e3),
        "cm" => Some(1e2),
        "m" => Some(1.0),
        "in" => Some(1.0 / 0.0254),
        "ft" => Some(1.0 / 0.3048),
        _ => None,
    }
}

/// The `Contents/Config-<n>-ResolvedFeatures` stream of an opened container (the lowest-numbered configuration).
pub fn read(c: &Container, limits: &Limits) -> R<SketchSet> {
    read_config(c, limits, "")
}

/// `Config-<n>-` of a stream name (`Contents/Config-6-Partition` gives `Config-6-`).
fn config_prefix(name: &str) -> Option<&str> {
    let at = name.find("Config-")?;
    let rest = &name[at + 7..];
    let digits = rest.bytes().take_while(|b| b.is_ascii_digit()).count();
    (digits > 0 && rest[digits..].starts_with('-')).then(|| &name[at..at + 7 + digits + 1])
}

/// The sketches of the configuration a body was read from: `body_stream` is the name of the body's stream
/// (`Contents/Config-6-Partition`), and the feature stream of the same configuration is read when the file has one (a part with
/// several configurations stores one feature stream each, with that configuration's dimensions and sketch geometry); else the
/// lowest-numbered one, as [`read`].
pub fn read_config(c: &Container, limits: &Limits, body_stream: &str) -> R<SketchSet> {
    let names = || c.streams.iter().map(|s| s.name.as_str()).filter(|n| n.contains("Config-") && n.contains("ResolvedFeatures"));
    let own = config_prefix(body_stream).and_then(|p| names().find(|n| config_prefix(n) == Some(p)));
    // (no body stream named: the configuration the file was saved in, see `meta::active_config`)
    let saved = || crate::meta::active_config(c, limits).and_then(|a| names().find(|n| crate::meta::config_of(n) == Some(a)));
    let base = own.or_else(saved).or_else(|| names().min_by_key(|n| (!n.contains("Config-0-"), n.len())));
    let Some(b) = base else { return Err(SldprtError::new("sketch.no_stream", "the file has no ResolvedFeatures stream")) };
    let d = c.data(b.strip_suffix("__ZLB").unwrap_or(b), limits).ok_or_else(|| SldprtError::new("sketch.no_stream", "the ResolvedFeatures stream cannot be unpacked"))?;
    let mut set = parse(&d, limits)?;
    let meta = crate::meta::read(c, limits);
    let scale = tree_scale(meta.units.as_ref().and_then(|u| u.length.as_deref()));
    let planes: Vec<u32> = meta.features.iter().filter(|f| f.kind == "Plane" || f.kind == "RefPlane").filter_map(|f| u32::try_from(f.id).ok()).collect();
    let all: Vec<u32> = meta.features.iter().filter_map(|f| u32::try_from(f.id).ok()).collect();
    let origin: Vec<u32> = set.features.iter().filter(|f| f.classes.iter().any(|c| c == "moOriginProfileFeature_c")).map(|f| f.id as u32).collect();
    for s in &mut set.sketches {
        confirm_radius(s);
        // (a circle's centre may have changed: the dimensions are read again against the settled geometry)
        // the file's own tree lists each sketch's dimensions by name and value (millimetres, degrees): of the parameter records
        // that carry a dimension's name (a display record has another number), the one with the listed value is the driving one
        let tree: Vec<(String, f64)> = if scale.is_some() { meta.features.iter().filter(|kf| kf.name == s.name).flat_map(|kf| kf.dims.iter()).filter_map(|d| Some((d.name.clone(), d.value?))).collect() } else { vec![] };
        let keep = |p: &Param| {
            let listed: Vec<f64> = tree.iter().filter(|(n, _)| *n == p.name).map(|(_, v)| *v).collect();
            // (a parameter the tree does not list is not contradicted by it; one it lists must have a listed value, as millimetres or degrees)
            listed.is_empty() || listed.iter().any(|v| [p.value * scale.unwrap_or(1e3), p.value.to_degrees()].iter().any(|x| (x - v).abs() <= 1e-3 * (1.0 + v.abs())))
        };
        let (params, raw) = (s.params.clone(), s.raw_dims.clone());
        s.dims = classify_dims(s, &params, &raw, &keep);
        s.resolve_plane(&planes, &all, &origin);
    }
    Ok(set)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn le32(v: u32) -> [u8; 4] {
        v.to_le_bytes()
    }
    fn f(v: f64) -> [u8; 8] {
        v.to_le_bytes()
    }
    fn decl(name: &str) -> Vec<u8> {
        let mut o = vec![0xff, 0xff, 1, 0];
        o.extend((name.len() as u16).to_le_bytes());
        o.extend(name.as_bytes());
        o
    }
    fn text(s: &str) -> Vec<u8> {
        let mut o = vec![0xff, 0xfe, 0xff, s.len() as u8];
        for u in s.encode_utf16() {
            o.extend(u.to_le_bytes());
        }
        o
    }
    fn feature(tag: u16, name: &str, id: u16) -> Vec<u8> {
        let mut o = tag.to_le_bytes().to_vec();
        o.extend(text(name));
        o.extend([0u8; 7]);
        o.push(0x40);
        o.extend(id.to_le_bytes());
        o.extend([0, 0]);
        o
    }
    fn header(id: u32, modern: bool) -> Vec<u8> {
        let mut o = le32(id).to_vec();
        o.extend([0xff, 0xff, 0x1f, 0, 3]);
        o.extend([0xff; 8]);
        o.extend([0, 0, 0x80, 0xbf, 1, 0, 0, 0, 0, 0, 4, 0, 2, 0, 1, 0, 0, 0, 0, 0, 0x80, 0xbf, 0, 0, 4, 0, 0, 0]);
        o.extend([0; 17]);
        o.extend([0xf0, 0x3f]);
        if modern {
            o.extend([0; 8]);
        }
        o
    }
    fn point(id: u32, x: f64, y: f64, c: (u16, u16), handles: &[(u16, u16)]) -> Vec<u8> {
        let mut o = header(id, true);
        o.extend([0x1e, 0]);
        o.extend(f(x));
        o.extend(f(y));
        o.extend(c.0.to_le_bytes());
        o.extend(c.1.to_le_bytes());
        for (t, i) in handles {
            o.extend(t.to_le_bytes());
            o.extend(i.to_le_bytes());
            o.extend([0xff; 4]);
            o.extend([0; 4]);
        }
        o.extend([0u8; 30]);
        o
    }
    fn seg(id: u32, a: u16, c: u16, flag: u16) -> Vec<u8> {
        let mut o = header(id, true);
        o.extend(a.to_le_bytes());
        o.extend(c.to_le_bytes());
        o.extend(flag.to_le_bytes());
        // (two padding bytes and the double -1.0 every curve record has; the type word after it is 0, a line's)
        o.extend([0, 0]);
        o.extend(f(-1.0));
        o.extend([0u8; 30]);
        o
    }
    fn param(tag: u16, name: &str, v: f64) -> Vec<u8> {
        let mut o = tag.to_le_bytes().to_vec();
        o.extend(text(name));
        o.extend([0u8; 7]);
        o.push(0x40);
        o.extend([0xff; 4]);
        o.extend([0; 4]);
        o.extend([0xff, 0xfe, 0xff, 0]);
        o.extend([0, 0]);
        o.extend(f(v));
        o
    }

    /// A modern stream with a 10 x 6 mm rectangle sketch (id 26), a circle of radius 2 mm about (5, 3) in it, and a
    /// feature with a depth parameter. Class tags follow the CArchive numbering: start 109, so `moProfileFeature_c` is 109,
    /// its object 110, the base-class tag 111, `sgPointHandle` 112 (0x8070), `sgLineHandle` 114 (0x8072), `sgArcHandle` 116 (0x8074).
    fn stream() -> Vec<u8> {
        let mut d = le32(109).to_vec();
        d.extend([0x13, 0]);
        d.extend(decl("moProfileFeature_c"));
        d.extend(feature(0x8004, "Sketch1", 26));
        d.extend(decl("sgPointHandle"));
        d.extend(decl("sgLineHandle"));
        d.extend(decl("sgArcHandle"));
        d.extend(point(1, 0.0, 0.0, (0, 2), &[(0x8072, 1), (0x8072, 2)]));
        d.extend(point(2, 0.010, 0.006, (0, 2), &[(0x8072, 3), (0x8072, 4)]));
        d.extend(point(3, 0.0, 0.006, (0, 2), &[(0x8072, 2), (0x8072, 3)]));
        d.extend(point(4, 0.010, 0.0, (0, 2), &[(0x8072, 1), (0x8072, 4)]));
        d.extend(point(6, 0.005, 0.003, (0, 3), &[]));
        d.extend(point(5, 0.007, 0.003, (2, 2), &[(0x8074, 0)]));
        // a second handle-less point: the circle's centre is no longer the sketch's only possible one
        d.extend(point(7, 0.001, 0.001, (0, 1), &[]));
        d.extend(seg(1, 0, 3, 1));
        d.extend(seg(2, 0, 2, 1));
        d.extend(seg(3, 2, 1, 1));
        d.extend(seg(4, 3, 1, 1));
        d.extend(seg(1, 5, 5, 1));
        d.extend(param(0x8004, "D1", 0.004));
        d.extend(decl("moExtrusion_c"));
        d.extend(feature(0x80c2, "Boss-Extrude1", 32));
        d.extend(param(0x8004, "D1", 0.025));
        d
    }

    #[test]
    fn reads_a_rectangle_and_a_circle() {
        let set = parse(&stream(), &Limits::default()).unwrap();
        assert!(set.modern);
        assert_eq!(set.features.len(), 2);
        let s = set.sketch(26).expect("sketch 26");
        assert_eq!(s.name, "Sketch1");
        assert_eq!(s.points.len(), 7);
        assert_eq!(s.points[1].x, 0.010);
        let lines = s.curves.iter().filter(|c| matches!(c, SkCurve::Line { .. })).count();
        assert_eq!(lines, 4);
        let circ = s.curves.iter().find_map(|c| if let SkCurve::Circle { centre, rim, .. } = c { Some((*centre, *rim)) } else { None }).unwrap();
        assert_eq!(circ, (Some(4), 5));
        assert!((s.radius(s.curves.last().unwrap()).unwrap() - 0.002).abs() < 1e-12);
        // the parameter D1 = 4 mm is the circle's diameter: confirms the centre
        let mut s2 = s.clone();
        assert!(!s2.exact());
        assert_eq!(confirm_radius(&mut s2), 1);
        assert!(s2.exact());
        // the extrude feature's own parameter
        let e = set.feature("Boss-Extrude1").unwrap();
        assert_eq!(e.params.len(), 1);
        assert_eq!(e.params[0].value, 0.025);
        assert_eq!(set.sketch_before(1).unwrap().feature_id, 26);
    }

    #[test]
    fn the_standard_planes_are_the_three_lowest_plane_features_whatever_their_ids() {
        // most parts: 2, 3, 4; a part whose template made another folder first: 3, 4, 5; an old part: 1, 2, 3
        assert_eq!(principal_planes(&[4, 2, 3, 57]), Some([2, 3, 4]));
        assert_eq!(principal_planes(&[3, 4, 5, 40, 41]), Some([3, 4, 5]));
        assert_eq!(principal_planes(&[1, 2, 3]), Some([1, 2, 3]));
        assert_eq!(principal_planes(&[5, 9, 12]), None);
        assert_eq!(principal_planes(&[]), None);
        let front = PlaneFrame { x: [1.0, 0.0, 0.0], y: [0.0, 1.0, 0.0], o: [0.0; 3], verified: true };
        let top = PlaneFrame { x: [1.0, 0.0, 0.0], y: [0.0, 0.0, -1.0], o: [0.0; 3], verified: true };
        let right = PlaneFrame { x: [0.0, 0.0, -1.0], y: [0.0, 1.0, 0.0], o: [0.0; 3], verified: true };
        assert_eq!(PlaneRef::Plane(3).standard_frame(), Some(top));
        assert_eq!(PlaneRef::Plane(3).principal_frame([3, 4, 5]), Some(front));
        assert_eq!(PlaneRef::Plane(5).principal_frame([3, 4, 5]), Some(right));
        assert_eq!(PlaneRef::Plane(2).principal_frame([3, 4, 5]), None);
        assert_eq!(PlaneRef::OnFeature(3).principal_frame([3, 4, 5]), None);
        // a sketch on feature `id`, in a part whose plane features are `planes`
        let on = |id: u32, planes: &[u32]| {
            let mut s = Sketch { name: "Sketch1".into(), feature_id: 30, plane: PlaneRef::Unknown, plane_refs: vec![id], plane_frames: vec![], stored_frame: None, own_frame: None, own_ref: None, principal: None, points: vec![], curves: vec![], params: vec![], relations: vec![], dims: vec![], raw_dims: vec![], offset: 0, notes: vec![] };
            let all: Vec<u32> = (1..=60).collect();
            s.resolve_plane(planes, &all, &[]);
            (s.plane, s.frame())
        };
        // numbered 3, 4, 5: a sketch on Front (3) is not on Top, one on Top (4) not on Right, one on Right (5) has a frame
        assert_eq!(on(3, &[3, 4, 5]), (PlaneRef::Plane(3), Some(front)));
        assert_eq!(on(4, &[3, 4, 5]), (PlaneRef::Plane(4), Some(top)));
        assert_eq!(on(5, &[3, 4, 5]), (PlaneRef::Plane(5), Some(right)));
        // numbered 2, 3, 4, with a later plane 5 of the user's: unchanged
        assert_eq!(on(3, &[2, 3, 4, 5]), (PlaneRef::Plane(3), Some(top)));
        assert_eq!(on(4, &[2, 3, 4, 5]), (PlaneRef::Plane(4), Some(right)));
        assert_eq!(on(5, &[2, 3, 4, 5]), (PlaneRef::Plane(5), None));
        // numbered 1, 2, 3
        assert_eq!(on(1, &[1, 2, 3]), (PlaneRef::Plane(1), Some(front)));
        assert_eq!(on(3, &[1, 2, 3]), (PlaneRef::Plane(3), Some(right)));
    }

    #[test]
    fn never_panics_on_truncation_or_noise() {
        let d = stream();
        for n in 0..d.len() {
            let _ = parse(&d[..n], &Limits::default());
        }
        let mut x = d.clone();
        for i in 0..x.len() {
            let keep = x[i];
            x[i] = x[i].wrapping_add(0x55);
            let _ = parse(&x, &Limits::default());
            x[i] = keep;
        }
    }

    #[test]
    fn limits_and_errors_have_codes() {
        let l = Limits { max_stream: 10, ..Limits::default() };
        assert_eq!(parse(&stream(), &l).unwrap_err().code, "limit.stream");
        assert_eq!(parse(&[0; 4], &Limits::default()).unwrap_err().code, "sketch.malformed");
    }

    #[test]
    fn a_curve_is_classed_by_its_own_record_and_numbered_by_its_place() {
        // a triangle whose lines are the second to fourth of the list (the first is a construction line, whose ends list no
        // handle), with a handle tag (0x8999) the class numbering cannot place, and a point whose coordinate mask is `1A 00`
        let mut d = le32(109).to_vec();
        d.extend([0x13, 0]);
        d.extend(decl("moProfileFeature_c"));
        d.extend(feature(0x8004, "Sketch1", 26));
        let mut masked = point(1, 0.0, 0.0, (0, 2), &[(0x8999, 1), (0x8999, 3)]);
        let at = masked.windows(2).position(|w| w == [0x1e, 0]).unwrap();
        masked[at] = 0x1a;
        d.extend(masked);
        d.extend(point(2, 0.010, 0.0, (0, 2), &[(0x8999, 1), (0x8999, 2)]));
        d.extend(point(3, 0.0, 0.010, (0, 2), &[(0x8999, 2), (0x8999, 3)]));
        d.extend(point(4, 0.005, 0.005, (0, 0), &[]));
        d.extend(point(5, 0.007, 0.007, (0, 0), &[]));
        d.extend(seg(1, 3, 4, 0));
        d.extend(seg(2, 0, 1, 1));
        d.extend(seg(3, 1, 2, 1));
        d.extend(seg(4, 2, 0, 1));
        let set = parse(&d, &Limits::default()).unwrap();
        let s = &set.sketches[0];
        assert_eq!(s.points.len(), 5, "the point with the other mask keeps its place");
        assert!(s.notes.is_empty(), "{:?}", s.notes);
        let lines: Vec<(usize, usize, bool, Option<u16>)> = s.curves.iter().map(|c| match c {
            SkCurve::Line { a, b, construction, handle, .. } => (*a, *b, *construction, *handle),
            c => panic!("{c:?}"),
        }).collect();
        assert_eq!(lines, vec![(3, 4, true, Some(0)), (0, 1, false, Some(1)), (1, 2, false, Some(2)), (2, 0, false, Some(3))]);
        assert!(s.points[0].on.iter().all(|h| h.class == HandleClass::Line), "{:?}", s.points[0].on);
    }

    #[test]
    fn an_arc_gets_its_centre_from_the_record_before_its_last_end() {
        // points: centre (0,0), start (0.01,0), end (0,0.01); arc handles on both ends
        let mut d = le32(109).to_vec();
        d.extend([0x13, 0]);
        d.extend(decl("moProfileFeature_c"));
        d.extend(feature(0x8004, "Sketch1", 26));
        d.extend(decl("sgPointHandle"));
        d.extend(decl("sgLineHandle"));
        d.extend(decl("sgArcHandle"));
        d.extend(point(2, 0.0, 0.0, (0, 1), &[]));
        d.extend(point(1, 0.010, 0.0, (0, 1), &[(0x8074, 0)]));
        d.extend(point(3, 0.0, 0.010, (0, 1), &[(0x8074, 0)]));
        // (an arc record: type 1, its centre's index, `FFFE FFFF` ...)
        d.extend(seg_full(1, 1, 2, 1, 1, [0, 0xfffe, 0xffff, 0xfffe, 0xffff, 0xfffe]));
        let set = parse(&d, &Limits::default()).unwrap();
        let s = &set.sketches[0];
        match &s.curves[0] {
            SkCurve::Arc { centre, centre_certain, .. } => {
                assert_eq!(*centre, Some(0));
                assert!(*centre_certain);
            }
            c => panic!("{c:?}"),
        }
    }

    fn seg_full(id: u32, a: u16, c: u16, flag: u16, sense: i32, tail: [u16; 6]) -> Vec<u8> {
        let mut o = header(id, true);
        o.extend(a.to_le_bytes());
        o.extend(c.to_le_bytes());
        o.extend(flag.to_le_bytes());
        o.extend([0, 0]);
        o.extend(f(-1.0));
        o.extend(sense.to_le_bytes());
        for t in tail {
            o.extend(t.to_le_bytes());
        }
        o.extend([0u8; 20]);
        o
    }
    fn handle(tag: u16, id: u16) -> Vec<u8> {
        let mut o = tag.to_le_bytes().to_vec();
        o.extend(id.to_le_bytes());
        o.extend([0xff; 4]);
        o.extend([0; 4]);
        o
    }

    /// An arc from (10, 0) to (0, 10) mm whose two possible centres, (0, 0) and (10, 10), are both free points equidistant from
    /// its ends; the record's stored centre index (`tail`) names one of them.
    fn two_centre_arc(tail: [u16; 6]) -> Vec<u8> {
        let mut d = le32(109).to_vec();
        d.extend([0x13, 0]);
        d.extend(decl("moProfileFeature_c"));
        d.extend(feature(0x8004, "Sketch1", 26));
        d.extend(decl("sgPointHandle"));
        d.extend(decl("sgLineHandle"));
        d.extend(decl("sgArcHandle"));
        d.extend(point(2, 0.0, 0.0, (0, 1), &[]));
        d.extend(point(1, 0.010, 0.0, (0, 1), &[(0x8074, 0)]));
        d.extend(point(3, 0.0, 0.010, (0, 1), &[(0x8074, 0)]));
        d.extend(point(4, 0.010, 0.010, (0, 1), &[]));
        d.extend(seg_full(1, 1, 2, 1, 1, tail));
        d
    }

    #[test]
    fn the_stored_centre_index_settles_an_arc_with_two_possible_centres() {
        let arc = |d: Vec<u8>| match &parse(&d, &Limits::default()).unwrap().sketches[0].curves[0] {
            SkCurve::Arc { centre, centre_certain, stored, .. } => (*centre, *centre_certain, *stored),
            c => panic!("{c:?}"),
        };
        // without a stored index (tail words other than `FFFE FFFF`) the search has two answers and settles on neither
        let (c, certain, st) = arc(two_centre_arc([0; 6]));
        assert!(c.is_some() && !certain && st.is_none());
        // the stored index names the free point (10, 10) mm, or (0, 0): either settles it
        for k in [3u16, 0] {
            let (c, certain, st) = arc(two_centre_arc([k, 0xfffe, 0xffff, 0xfffe, 0xffff, 0xfffe]));
            assert_eq!((c, certain, st), (Some(k as usize), true, Some(k as usize)));
        }
        // a stored index that is no point of the sketch, or one that is not equidistant from the ends (an end point itself), is not used
        for k in [9u16, 1] {
            let (_, certain, st) = arc(two_centre_arc([k, 0xfffe, 0xffff, 0xfffe, 0xffff, 0xfffe]));
            // (the field keeps what the record stores; the centre stays the search's uncertain one)
            assert!(!certain && st == Some(k as usize));
        }
    }

    #[test]
    fn the_stored_centre_index_settles_a_circle_the_search_could_not() {
        // the `stream()` sketch with a second circle-less free point: the search prefers the point written right before the rim
        // (5, 3) mm; the record stores the other one, (1, 1) mm, as its centre
        let with = |tail: [u16; 6]| {
            let mut d = le32(109).to_vec();
            d.extend([0x13, 0]);
            d.extend(decl("moProfileFeature_c"));
            d.extend(feature(0x8004, "Sketch1", 26));
            d.extend(decl("sgPointHandle"));
            d.extend(decl("sgLineHandle"));
            d.extend(decl("sgArcHandle"));
            d.extend(point(1, 0.0, 0.0, (0, 2), &[(0x8072, 1), (0x8072, 2)]));
            d.extend(point(7, 0.001, 0.001, (0, 1), &[]));
            d.extend(point(6, 0.005, 0.003, (0, 3), &[]));
            d.extend(point(5, 0.007, 0.003, (2, 2), &[(0x8074, 0)]));
            d.extend(seg_full(1, 3, 3, 1, 1, tail));
            match &parse(&d, &Limits::default()).unwrap().sketches[0].curves[0] {
                SkCurve::Circle { centre, centre_certain, .. } => (*centre, *centre_certain),
                c => panic!("{c:?}"),
            }
        };
        // no stored index: the point before the rim, not certain (two free points)
        assert_eq!(with([0; 6]), (Some(2), false));
        // the stored index names the other free point: it is the centre
        assert_eq!(with([1, 0xfffe, 0xffff, 0xfffe, 0xffff, 0xfffe]), (Some(1), true));
        // naming the point the search chose too confirms it
        assert_eq!(with([2, 0xfffe, 0xffff, 0xfffe, 0xffff, 0xfffe]), (Some(2), true));
        // a stored index naming a point with curves of its own (here the origin corner) is not taken without a dimension
        assert_eq!(with([0, 0xfffe, 0xffff, 0xfffe, 0xffff, 0xfffe]), (Some(2), false));
    }

    /// A circle of radius 2 mm about (5, 3) whose diameter dimension (D1 = 4 mm) names the circle's handle, and a distance
    /// between two points named by two point handles.
    fn dimensioned() -> Vec<u8> {
        let mut d = le32(109).to_vec();
        d.extend([0x13, 0]);
        d.extend(decl("moProfileFeature_c"));
        d.extend(feature(0x8004, "Sketch1", 26));
        d.extend(decl("sgPointHandle"));
        d.extend(decl("sgLineHandle"));
        d.extend(decl("sgArcHandle"));
        d.extend(point(1, 0.0, 0.0, (0, 1), &[(0x8072, 1)]));
        d.extend(point(2, 0.010, 0.0, (0, 1), &[(0x8072, 1)]));
        d.extend(point(6, 0.005, 0.003, (0, 3), &[]));
        d.extend(point(5, 0.007, 0.003, (2, 2), &[(0x8074, 0)]));
        d.extend(seg(1, 0, 1, 1));
        d.extend(seg(1, 3, 3, 1));
        // the circle's diameter: the value, then the handle of the circle
        d.extend(param(0x8004, "D1", 0.004));
        d.extend([0u8; 30]);
        d.extend(handle(0x8074, 0));
        // the length of the line: two point handles
        d.extend(param(0x8004, "D2", 0.010));
        d.extend([0u8; 30]);
        d.extend(handle(0x8070, 0));
        d.extend(handle(0x8070, 1));
        // a value that no measure of the sketch equals: not kept
        d.extend(param(0x8004, "D3", 0.0123));
        d.extend([0u8; 30]);
        d.extend(handle(0x8074, 0));
        d.extend(decl("moExtrusion_c"));
        d.extend(feature(0x80c2, "Boss-Extrude1", 32));
        d
    }

    #[test]
    fn a_dimension_keeps_its_operands_when_the_value_is_their_measure() {
        let set = parse(&dimensioned(), &Limits::default()).unwrap();
        let s = set.sketch(26).expect("sketch 26");
        assert_eq!(s.params.len(), 3);
        let names: Vec<_> = s.dims.iter().map(|d| (d.name.as_str(), d.kind)).collect();
        assert!(names.contains(&("D1", DimKind::Diameter)), "{names:?} {:?}", s.dims);
        assert!(!s.dims.iter().any(|d| d.name == "D3"), "{names:?}");
        let d1 = s.dims.iter().find(|d| d.name == "D1").unwrap();
        assert_eq!(d1.targets, vec![RelTarget::Arc(0)]);
    }

    /// The record at the end of a sketch object: source id, stamp, selector, flag, rotation (with flag 1), translation, 1.0 and
    /// the end of the object (`long`: the form with a second, empty transform before the end mark).
    fn own_record(src: u32, sel: u32, rot: Option<[f64; 9]>, t: [f64; 3], long: bool) -> Vec<u8> {
        let mut o = vec![0u8; 40];
        o.extend(le32(src));
        o.extend(le32(0x5174_b66a));
        o.extend([0, 0]);
        o.extend(le32(sel));
        o.push(rot.is_some() as u8);
        for v in rot.iter().flatten() {
            o.extend(f(*v));
        }
        for v in t {
            o.extend(f(v));
        }
        o.extend(f(1.0));
        if long {
            o.push(0);
            o.extend(le32(1));
            o.extend([0u8; 23]);
            o.extend(f(1.0));
            o.push(0);
        } else {
            o.extend([0, 0, 0]);
        }
        o.extend(le32(4));
        o.extend([0xff; 4]);
        o.extend([0; 4]);
        o.extend(le32(0x6a));
        o
    }

    fn sketch_with(tail: Vec<u8>, space: bool) -> Vec<u8> {
        let mut d = le32(109).to_vec();
        d.extend([0x13, 0]);
        d.extend(decl("moProfileFeature_c"));
        d.extend(feature(0x8004, "Sketch1", 26));
        let mut p = point(1, 0.0, 0.0, (0, 1), &[(0x8072, 0)]);
        if space {
            // (a point of a 3D sketch: mask `0E 00` and a third coordinate)
            let at = p.windows(2).position(|w| w == [0x1e, 0]).unwrap();
            p[at] = 0x0e;
            p.splice(at + 18..at + 18, f(0.0));
        }
        d.extend(p);
        d.extend(point(2, 0.010, 0.0, (0, 1), &[(0x8072, 0)]));
        d.extend(seg(1, 0, 1, 1));
        d.extend(tail);
        d.extend(decl("moExtrusion_c"));
        d.extend(feature(0x80c2, "Boss-Extrude1", 32));
        d
    }

    #[test]
    fn the_transform_at_the_end_of_a_sketch_is_its_frame() {
        // a sketch on a face parallel to the Right plane: x along -Z, y along +Y, normal +X; the translation is in sketch axes
        let rot = [0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0];
        let set = parse(&sketch_with(own_record(0, 0, Some(rot), [-0.025, 0.125, 0.03], false), false), &Limits::default()).unwrap();
        let s = &set.sketches[0];
        assert_eq!(s.own_ref, Some((0, 0)));
        let fr = s.frame().expect("a frame");
        assert_eq!((fr.x, fr.y), ([0.0, 0.0, -1.0], [0.0, 1.0, 0.0]));
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < 1e-12);
        assert!(near(fr.o, [-0.03, -0.125, -0.025]), "{:?}", fr.o);
        // the sketch point (10, 0) mm lies 10 mm along -Z from the origin
        assert!(near(s.to_model(0.010, 0.0).unwrap(), [-0.03, -0.125, -0.035]));
        // no rotation stored (the Front plane, selector 3, its feature id 2): the identity; both forms of the object's end
        for long in [false, true] {
            let set = parse(&sketch_with(own_record(2, 3, None, [0.0; 3], long), false), &Limits::default()).unwrap();
            let s = &set.sketches[0];
            assert_eq!(s.own_ref, Some((2, 3)), "long {long}");
            let fr = s.frame().unwrap();
            assert_eq!((fr.x, fr.y, fr.o), ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0; 3]));
        }
        // a matrix that is no rotation is not a frame; nor is the record of a 3D sketch (its points are model points)
        let skew = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.5, 0.0, 1.0];
        assert!(parse(&sketch_with(own_record(0, 0, Some(skew), [0.0; 3], false), false), &Limits::default()).unwrap().sketches[0].own_frame.is_none());
        assert!(parse(&sketch_with(own_record(0, 0, Some(rot), [0.0; 3], false), true), &Limits::default()).unwrap().sketches[0].own_frame.is_none());
        // truncations and noise never panic
        let d = sketch_with(own_record(0, 0, Some(rot), [-0.025, 0.125, 0.03], true), false);
        for n in 0..d.len() {
            let _ = parse(&d[..n], &Limits::default());
        }
    }

    #[test]
    fn an_ellipse_record_is_read_when_its_points_lie_on_it() {
        // centre (0, 0); axis ends (+-6, 0) and (0, +-3); the rim point (3, 3*sqrt(3)/2) lies on x^2/36 + y^2/9 = 1
        let rim = (0.003, 0.003 * 3f64.sqrt() / 2.0);
        let mut d = le32(109).to_vec();
        d.extend([0x13, 0]);
        d.extend(decl("moProfileFeature_c"));
        d.extend(feature(0x8004, "Sketch1", 26));
        d.extend(decl("sgPointHandle"));
        d.extend(point(1, rim.0, rim.1, (2, 2), &[]));
        d.extend(point(2, 0.0, 0.0, (0, 1), &[]));
        d.extend(point(3, 0.006, 0.0, (0, 1), &[]));
        d.extend(point(4, 0.0, 0.003, (0, 1), &[]));
        d.extend(point(5, -0.006, 0.0, (0, 1), &[]));
        d.extend(point(6, 0.0, -0.003, (0, 1), &[]));
        d.extend(seg_full(1, 0, 0, 1, 1, [1, 2, 3, 4, 5, 0]));
        let set = parse(&d, &Limits::default()).unwrap();
        let s = &set.sketches[0];
        match &s.curves[0] {
            SkCurve::Ellipse { centre, major, minor, .. } => {
                assert_eq!((*centre, *major), (1, 2));
                assert!((minor - 0.003).abs() < 1e-12);
            }
            c => panic!("{c:?}"),
        }
        assert!(s.exact());
        // a rim point off the ellipse: refused, the sketch is not exact
        let mut e = d.clone();
        let at = e.windows(8).position(|w| w == f(rim.1)).unwrap();
        e[at..at + 8].copy_from_slice(&f(rim.1 + 0.001));
        let s = &parse(&e, &Limits::default()).unwrap().sketches[0];
        assert!(!s.exact());
    }
}
