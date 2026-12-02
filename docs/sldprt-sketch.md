# SolidWorks sketches and feature parameters (`ck_sldprt::sketch`)

`Contents/Config-<n>-ResolvedFeatures` holds, per feature, the object the SolidWorks feature tree keeps in memory. Until now
`ck-sldprt` read only the feature class names from it (`classes.rs`). `ck_sldprt::sketch` reads the sketches (points, lines,
arcs, circles, relations, dimension parameters) and the parameters of the features that follow them (an extrude's depth, a
revolve's angle). It is a reader for what the parts in the local corpus show, not a parser of the object graph: the field layout
of most classes is not known, so records are found by their fixed shape and everything else is skipped.

Source: `crates/ck-sldprt/src/sketch.rs`. Tests: unit tests with small synthetic streams in the module,
`crates/ck-sldprt/tests/sketch.rs` (the four committed fixture parts; the local corpus when `SW_CORPUS` or `corpus-local/` is
there). Research aids: `examples/dump_rf.rs` (writes the stream of each file), `examples/dump_sketch.rs` (prints the decoded
sketches; `V=1` for every point and curve).

Derivation: the layouts were first sketched from the MIT-licensed `sw2sc` converter's notes (read only, nothing run, nothing
copied; see `THIRD_PARTY.md`) and then re-derived and checked on our own sample parts. Where this document and that project differ
the corpus decided: two findings are ours (curve records index points by their position in the record list, not by id; a
point handle in a relation is that position too).

The format notes of the cadmpeg project (`docs/formats/sldprt.md` of github.com/cadmpeg/cadmpeg, CC BY 4.0; sections "Sketch
objects", "Extrusion feature objects", "Principal-plane profile placement" and the plane-frame paragraphs of section 2) were read
as hypotheses, as knowledge only: no text or code is copied. Each one used below (the arc sense, the plane transform stored with
a plane reference, the offset plane's frame, the ellipse record, the end specification word, the operand handles of a dimension)
was re-derived from our own streams and checked against the geometry, the bodies or the `KeyWords` tree before it was used; what
the corpus did not show is marked as unverified. Attribution: `THIRD_PARTY.md`.

## API

```rust
let set = ck_sldprt::sketch::read(&container, &limits)?;       // or sketch::parse(stream_bytes, &limits)
for s in &set.sketches {                                          // in stream order
    s.name; s.feature_id; s.plane; s.plane_refs;                  // PlaneRef: Plane(id) | OnFeature(id) | Ambiguous | Unknown
    s.points;   // SkPoint { id, x, y (metres, sketch plane), located, role, counters, on: [CurveHandle] }
    s.curves;   // Line | Arc { start, end, centre, centre_certain } | Circle { rim, centre, centre_certain } | Ellipse { rim, centre, major, minor } | Unresolved
    s.relations;// Relation { kind: RelationKind, targets: [RelTarget] }
    s.params;   // dimension parameters D1, D2, ... (metres or radians)
    s.dims;     // Dimension { name, kind: Distance|HDist|VDist|Radius|Diameter|Angle, value, targets }: operands decoded, value = measure
    s.own_frame; s.own_ref;  // the sketch's own transform (the record at the end of its object) and its (source id, selector)
    s.frame();  // PlaneFrame { x, y, o }: the sketch's own transform; else the three standard planes or the plane reference's
    // (sketch_profile.rs of ck-swedit places a sketch with no frame by matching it to the faces' profile)
    s.exact();  // every curve resolved and every centre certain, no notes
}
set.features;   // FeatureRec { name, id, word, op, params, classes, offset, end, end_type, from_type }: every named feature record
set.feature("Boss-Extrude1").unwrap().params[0].value;           // the extrude depth, metres
set.sketch_before(i);                                             // plain adjacency; the caller must verify
```

Errors (never a panic; `SldprtError::code`): `sketch.no_stream` (no ResolvedFeatures stream), `sketch.malformed` (too short),
`limit.stream` (the stream is over `Limits::max_stream`), `limit.sketch_entities` (over 2 000 000 entity records or 200 000
feature records). Truncated and byte-flipped copies of the fixtures are parsed in the tests and must give an error or a result.

## What was found

All numbers are little-endian; lengths are metres, angles radians. "Modern" is a stream that starts `u32 start number, u16, FF FF`
(SolidWorks 2015 and later, `_MO_VERSION_9000` and up); older streams start `u16, FF FF`.

**Class table and tags.** A new class is `FF FF <schema u16> <len u16> <ASCII name>`; the first object of the class follows. Later
objects of the class start with `0x8000 | class number`. A class takes the next number, its first object the one after, every
later object one. The numbers drift in big files (a tag-looking value inside a field this reader does not know is counted), so
`class_tags` is an estimate. It is used only to order classes: the tags seen in point handle lists (usually two: lines and arcs)
are matched to the curve classes in declaration order, nearest estimated number when fewer tags than classes were seen
(`resolve_tags`). Spline and text handles are told apart from lines and arcs but not read (curves of those classes come out as
`Unresolved`); an ellipse is read (below).

**Feature records.** `<class tag, high bit> FF FE FF <len u8> <UTF-16LE name>`, then four zero bytes, three bytes that are zero
except for an extrusion (a family word `0x0140` boss / `0x01ca` cut and an operation byte: the fields `classes.rs` reads to tell
a cut from a boss), a flag byte (`0x40`, `0x80`, `0xc0`), the feature id (u16) and two zero bytes. The id is the id of the
`KeyWords` tree and of the `FACE_ID` tags (checked: sketch 26 is the first sketch of every SolidWorks 2022 sample part). A
feature record runs to the next one.

**Parameter records** (`D1`, `Hole Dia.`, ...) have the same name shape followed by `FF FF FF FF` after the flag byte; then,
modern: four zero bytes, an empty text (`FF FE FF 00`), two zero bytes; older: two zero bytes; then the value as a double. The
name is the dimension's own (`D1@Sketch1`'s `D1`), not unique in the file. They sit inside the record of the feature that owns
them. Checked: 689 feature dimensions of the corpus compared with the `KeyWords` values (millimetres, degrees, as displayed)
agree (0 differ) after leaving out instances (`Sketch2<3>`) and integer parameters (a pattern count is not a double).

**Entity records** (points and curves). `u32 id`, then the header `FF FF <schema u16> <version u8> FF*8` (schema `0x1f` or `0`,
version 1 or 3 in the corpus), the fixed fields `00 00 80 BF`, six bytes, `04 00 02 00 01 00` (or the `05 00 01 00 01 00`
variant), `00 00 00 00`, `80 BF`, and then `F0 3F`, the top bytes of a double 1.0 (everything between is the same in every
sample bar a few flag bytes; two records of the same header carry zeros there and are not points or curves). After the `F0 3F`:

* SolidWorks 2022 streams put eight zero bytes next, older ones do not; the reader decides per stream by a vote of the point
  records (the SolidWorks 2016 streams of the corpus have the newer header and the older record).
* a point: `1E 00`, x (f64), y (f64), `u16 a`, `u16 n`, then the handles of the curves it lies on. A handle is `<tag, or an
  inline class declaration> <u16 id> FF FF FF FF` and, modern, `00 00 00 00`. The counters `(a, n)` are `(0, k)` for a point on
  `k` curves (the handle list can be shorter: a construction line's end points do not list it), `(6, 0)` for the origin
  reference, `(2, 2)` for the point a circle is stored by (its rim). A reference to something outside the sketch (a projected
  edge, a temporary axis) has a class tag or declaration where a plain record has `00 00` after the fixed fields: the origin
  reference carries coordinates and a name (`Point1@Origin`); a temporary axis reference carries none (`located = false`) but
  still takes its place in the point list, which the relations count.
* a curve: `u16 first, u16 last, u16 flag`, then two padding bytes, a double -1.0 and an i32 *sense*: for the 183 arcs 1 (120) or -1
  (50) (13 read other values: not an arc record of this shape), for circles 1, for lines 0. The sense is the arc direction (see below). The two numbers are positions in the sketch's point records, not ids (a rectangle's
  records are in id order and the two coincide; the circle sketches' and the sphere's do not), `flag` is 0 for construction
  geometry and 1 otherwise. A circle has `first == last`, its rim point. A line and the arc of a half circle over the same two
  points are two records with the same numbers; each takes one of the handles both end points list.
* what tells the records apart (found on the NIST test parts, where the earlier reading lost records): the two words of the
  head after its i32 -1 are `FF FF FF FF` in most records and a small number in some (`04 00 FF FF`), so a head is told by the
  f32 -1 after them; a curve record has the double -1.0 eight bytes after its first index, and that is tested first, because
  a first index of 30 reads as the point mask `1E 00`; a point's coordinate mask is `1E 00` in most records and `1F 00` (the
  origin feature's point), `1A 00` or `12 00` in others (bit 4 set: two coordinates; clear, `0E 00`: three). A point record
  that is skipped shifts every later index of the sketch (the arcs of one NIST part named points one to three places off).
  A curve converted from a model edge carries its reference object like an external point and is read as a curve.
* the curve's class is in its own record: the u16 after the double -1.0 (the low half of the *sense*) is 0 for a line and 1
  or `FFFF` for an arc or circle (a line can have 1 in the high half). The id of a curve's handle is its position among the
  records of its class in the sketch (lines; arcs and circles), counted from 0 over every record, construction lines and
  the records whose indices lie outside the point list included (checked: wherever both ends list handles, they list that
  one). So a relation that names a construction line is matched, and the handle tags are classed by the records that use
  them (`tags_by_records`) instead of by the drifting class numbers.
* the stream of the body's configuration: a part with several configurations stores one `Config-N-ResolvedFeatures` each
  (with that configuration's dimension values and sketch coordinates); `read_config` takes the one whose `N` is the `N` of the
  partition the body came from (`import_sldprt` does), `read` the lowest.
* the head of a record, from its `FF FF`: +17 a u32 (the order of the curve in its contour), +23 `04 00 02 00` or `05 00 01 00`,
  +27 a u16 role (1; 2 for construction geometry), +29 a u16 state (1: in a profile contour; mirrored by the curve's `flag`),
  +35 a u16 that is not zero when a reference object follows, +37 the selector word. In front of the head: a u16 (1 with a
  reference object, 2 or 4 on some construction records), the contour ordinal (u32) and the id (u32). In the local corpora
  (NIST and the private parts: 166 distinct streams, 14 721 curve records without a reference object) the state and the
  curve's `flag` are always equal, and the selector is 4 with state 1 for 5704 records; bit 3 (8, 12, 13, ...) marks
  construction geometry: 6648 records, all with state 0. Bit 0 does *not* mean "not a sketch curve" here, as the cadmpeg notes
  have it: 667 records with bit 0 are in a contour (state 1) and are real lines of the profile (the fourth side of a rectangle
  in one NIST part). With state 0 (2142 records) a record with bit 0 is no curve of the sketch: 46 of the 50 records whose
  index lies past the point list (or whose flag is above 1) are of this kind, so such a record is skipped without a note (the
  other 4 keep the note). `construction` stays "state 0": bit 3, the bit 0 records in no contour, and 181 records with
  selector 4 and state 0 (real geometry in no contour, some of them a copy of a contour line).
* the compact record generation of the cadmpeg notes (`FF FF 07 00 01`, every field 14 bytes earlier) is not in the corpora:
  the 3834 records with schema `07` have the layout of the others and were always read.
* sketches: the records between one feature record and the next. The sketch's own header record (`first = 31`) and records with
  other flags or numbers outside the point list belong to other kinds of record and are counted in a note, not read.

**Arc centres and circles.** The stream stores an arc by its two end points and a circle by one point on it; the centre is an
ordinary point with no curve handle (counter `(0, k)`). The record itself names it: the first u16 after the sense (`tail[0]`, the
word before `FFFE FFFF FFFE FFFF FFFE`, the "four i32 -2" the cadmpeg notes give an arc record after its sense, section "Sketch objects"
of the cadmpeg `docs/formats/sldprt.md`; the same slot holds the centre's index in their ellipse record) is the centre's index in the sketch's
point records (`SkCurve::{Arc, Circle}::stored`). It was found by comparing it with the centres the search below had settled, then
checked on the whole local corpus:

* arcs: 170 records have the shape; 169 name a point equidistant from both ends, and for 167 of them it is the point the search had
  settled (2 others: the relations had settled another point equidistant from the ends, kept; the 170th record names no equidistant
  point); the radius it gives is a radius of the body's cylinders, cones, spheres or tori for 168 of the 170 (the other two: an arc
  a later feature removed, and the record whose index is not equidistant). Before it was used, the search left 61 arcs uncertain; 9 remain.
* circles: 83 records have the shape. For 61 the stored index is the centre in use. The 22 where it is not are circles centred on
  the sketch's origin reference or on a point with curves of its own (all in the pendulum parts): the stored number is then 0 or
  another small or large number that names no centre (0, 43, 78), and the search's choice, confirmed by a dimension equal to the
  radius, stands. Where the search had no answer or a wrong one (a circle written after several free points), the stored index
  was the free point whose distance to the rim is the radius dimension of the sketch in every case that has such a dimension
  (9 of 9 in the local corpus). Uncertain circles: 15 before, 4 after.

`resolve_centres` therefore finds the candidates as before (handle-less points equidistant from both ends for an arc; the record
written just before the rim point, else the origin reference, for a circle) and applies the relations (equal radii, tangent lines and
arcs): when exactly one assignment satisfies all of them an arc's centre is certain (`centre_certain`). The stored index is the
first evidence where the search is not certain: an arc takes it when it is equidistant from the ends and the relations still hold;
a circle takes it when it names a free handle-less point other than the rim (or a point with curves of its own, or another circle's
rim, when a dimension of the sketch equals the radius or diameter it gives); where it names the point the search chose, that point is
certain. A circle's centre is also certain when it is the sketch's only possible centre or a dimension equals its radius or
diameter (`confirm_radius`, run by `read`). A rounded rectangle was the case that needed the relations: its fillet arcs are
semicircles whose chord midpoint is also equidistant from another arc's ends. (`SKETCH_NO_STORED_CENTRE=1` gives the search alone,
for before / after counts.)

**Relations.** `u32 type`, `02 00 00 00`, two zero bytes (2018 and 2022 streams) or four (2011 and 2016 streams), `FE FF 00 00`, then the handles of what is related: lines and arcs by handle id,
points by position in the point records. Type meanings were found by testing each code against the geometry of all 289
sketches in all four versions (`tests/sketch.rs`): a code is named only when every record that could be tested satisfies one predicate.

| code | meaning | targets | records tested |
|---|---|---|---|
| 4 | horizontal | line | all satisfy |
| 5 | vertical | line | all satisfy |
| 9 | coincident | point, point (also point on a line or arc) | all satisfy (86 point pairs; point on line 21 of 21 resolved) |
| 27 | collinear (not parallel: all 34 resolved are collinear) | line, line | all satisfy |
| 14, 57 | equal (length for lines, radius for arcs); two codes, not told apart | line, line / arc, arc | all satisfy (14: 60 of 60; 57: 12 of 12) |
| 6 | tangent | arc, line / arc, arc | all satisfy (79 arc-line, 6 arc-arc) |
| 12 | midpoint | point, line | 20 of 20 |
| 11 | symmetric about a line | point, point, line | 4 of 4 (the other 138 name a construction line) |
| 25 / 26 | same y / same x | point, point | 40 of 40 / 22 of 22 |
| 17 | probably fix (one line, arc or point; 260 records) | one target | no predicate to test |
| 7, 10, 13, 16, 32, 53, 65, 66 | not identified | | their lines are construction lines or the targets did not decode |

`Other(code)` keeps the rest with the targets. Lines that are construction lines have no curve handle in their end points, so a
relation naming only construction lines cannot be matched to a curve (the "not identified" rows).

**Sketch plane.** The records name every plane or feature the sketch refers to (its plane, the origin, the planes of dimension
anchors, the feature whose face it is on): after the sub-record tag found behind the first `moCompRefPlane_c`, `02 00`, zeros,
16 bytes of `FF` and zeros come the feature id and a save stamp. `Sketch::plane_refs` keeps the ids (stamps and -1 dropped);
`resolve_plane(planes, features, ignore)` (run by `read` with the `KeyWords` plane features and the origin feature) gives
`PlaneRef::Plane(id)` when exactly one reference is a plane feature and none is another feature, `OnFeature(id)` when exactly
one is a non-plane feature, else `Ambiguous` or `Unknown`. In the 2022 streams all 13 sketches resolve to a plane (2 is Front, 3
Top, 4 Right in these parts; an offset plane resolves to its own id). The three standard planes are not numbered 2, 3, 4 in
every part: they are the first three plane features a part makes, so their ids follow each other, but a part whose template
made another folder first numbers them 3, 4, 5 and an old part 1, 2, 3 (one file each in the local corpora). `principal_planes`
takes the three lowest plane ids of the `KeyWords` tree when they follow each other, and `Sketch::frame` gives the Front, Top
and Right frames by that place, not by the number (their names are no guide: other languages, and `Plane1` to `Plane3`). In the 2018 streams 15 of 240 resolve to a plane, 5 to a
feature, 10 are ambiguous and 210 are `Unknown`: most of those streams do not declare `moCompRefPlane_c` at all (the class was
declared in another section), so the marker is not found. 2011 and 2016 streams: `Unknown`.

*Frame.* A plane reference record carries the plane's transform: after the feature id and the save stamp come `00 00`, the plane
object's id, `00 00`, a flag byte and, with flag `1`, twelve f64: the rotation row by row with the plane's x axis, y axis and
normal as its columns, then a translation `t` (a sketch point `s` is at `R (s - t)` in the model, its origin at `-R t`); flag `0`
is the Front plane and stores zeros. `plane_refs` keeps these (`Sketch::plane_frames`) and `resolve_plane` takes the one of the
sketch's own plane (`Sketch::stored_frame`, `Sketch::frame`, `Sketch::to_model`, `PlaneFrame { x, y, o }`). Checked on the
corpus: the Top records of the 4 Top sketches store `1 0 0, 0 0 1, 0 -1 0` (x = +X, y = -Z, normal +Y) and the Right records
`0 0 1, 0 1 0, -1 0 0` (x = -Z, y = +Y, normal +X): the frames the bodies had settled for Front and Right
(`examples/cal_frames.rs`: each sketch's points mapped into model space under the eight in-plane axis assignments and counted
against the body's vertices; Front: x to +X, y to +Y, confirmed weakly because the cube sketches are squares; Right, 6, 6 and 4
matching vertices of three sketches against 0 under every other assignment). Top could not be told from its mirror by a body (its
sketches in the samples are symmetric); the file's own transform says x = +X, y = -Z, which is also what the cadmpeg notes give for
the Top selector, so `verified` is now true for all three. Offset planes: the 4 sketches of the corpus on a plane other than the
three standard ones whose reference carries a transform give a frame with the parent plane's axes and an origin off the origin:
(0, 0.01, 0) m for the loft sample's sketch on `Plane1` (whose own `D1` is 10 mm: the plane lists the distance), (0, 0.06604, 0),
(0, 0.13335, 0) and one with an origin that is not on the normal through the model origin ((0.0615, 0.029, 0) m) for NIST parts
(the plane's own `D1` is the offset from the plane it was made from, not from the origin plane). Sketches on a face have a
transform only where the face reference carries one (none of the 4 `OnFeature` sketches of the corpus does).
The cadmpeg notes also name an offset plane's data object (point, unit normal, flag) after its reference: not used, the stored
transform of the sketch's own reference is enough (unverified: a sketch on an offset plane whose reference has no transform).
Plane normals from cylinder sketches: plane 2 about +Z, 4 about X, 3 about Y.

*The sketch's own transform (30 Nov 2026).* Every sketch object ends with a record that places the sketch in the model, in
all the versions of the corpus (it is what the cadmpeg notes call the principal component record; found here from the end of
the object, so no class token is needed):

| bytes | field |
|---|---|
| u32 | source feature id: the plane's (2 for Front in most parts), 0 or 1 where the sketch is on a face |
| u32 | save stamp (0 with source 0) |
| `00 00` | |
| u32 | plane selector: 3 Front, 2 Top, 1 Right, 0 any other plane or a face |
| u8 | 1 when a rotation follows, 0 for none (the identity: Front, or a face parallel to it) |
| 9 f64 | with flag 1: the rotation row by row; its columns are the sketch's x axis, y axis and normal in the model |
| 3 f64 | a translation `t`, in the sketch's axes |
| f64 | 1.0 |

A sketch point `s` is at `R (s - t)` in the model and the sketch origin at `-R t` (the same reading as the plane reference's
transform below). After the record come `00 00 00`, or `00`, a u32 1, 23 zero bytes, the f64 1.0 and `00`; then the mark the
reader finds it by: a u32 between 1 and 8, a u32 between -5 and -1, four zero bytes. Checks on the corpus:

* the selector agrees with the rotation wherever it is not 0: selector 3 stores no rotation, selector 2 stores
  `1 0 0, 0 0 1, 0 -1 0` and selector 1 `0 0 1, 0 1 0, -1 0 0` (the Top and Right frames found before), in every record;
* the origin `-R t` is the point of the plane data written earlier in the same sketch (point, unit normal, flag, the same
  matrix), which tells rows from columns on a face that is not symmetric;
* `ck-swedit` places a sketch with this frame and compares it with the profile of the faces (numbers below);
* the selectors 3, 2 and 1 always come with the source ids 2, 3 and 4 in these corpora (no part numbers its planes otherwise).

`Sketch::own_frame` holds it, `Sketch::own_ref` the source id and the selector, and `Sketch::frame` takes it first: the plane
found by elimination among the plane references (`resolve_plane`) was another plane's for 14 of the 40 NIST sketches where
both are read (a dimension anchored on Top in a sketch that lies on a face), and the standard frames by feature id are right
only in parts that number Front, Top and Right 2, 3 and 4. A 3D sketch (points with three coordinates) gets none: its points
are model points. `SKETCH_NO_OWN_FRAME=1` gives the reading without the record, the selector and the measure code.

*No frame in the stream.* Sketches whose object does not end in the usual way (instances `Sketch2<3>`, derived sketches,
sketch folders) have no own transform; `ck-swedit` then places the sketch by matching it to the profile the faces give (below).

*Dimensions.* The operands of a dimension are written right after its parameter record: `<tag> <u16 slot> FF FF FF FF 00 00 00 00`
(the handle shape of the relation records; first found within 240 bytes of the value, before the next parameter record). A
dimension has two parameter records with its name (`D1`), in either order: one holds a display quantity, the other the driving
value; each is followed by the operands. The relation class written in front of the first one of the stream (`sgPntPntDist`, `sgLLDist`, `sgPntLineDist`,
`sgPntPntHorDist`, `sgPntPntVertDist`, `sgCircleDim`, `sgAnglDim`, `sgValG3Dim`, `sgOffsetDim`, `sgSkOffsetDim`, `sgPoint3DPlaneDist`,
`sgCircularPattCntDim`, `sgLinearPattCntDim`) uses a token afterwards that drifts like every other: the classes are not used. The kind
is told by the operands and settled by the value: a two-point operand list is a distance, a horizontal or a vertical distance
(`DimKind::Distance`, `HDist`, `VDist`), an arc or circle a radius or a diameter, two lines an angle or the distance of parallel
lines, a point and a line a distance; the dimension is kept (`Sketch::dims`, `Dimension`) only when the stored value equals that
measure on the sketch's own geometry (to 1e-7 relative). In `read` the parameter record whose number the `KeyWords` tree lists for
that sketch and name (millimetres, degrees) is the driving one, so a display record that happens to equal a measure is never taken
for it, and a dimension the tree lists under another number is never kept.
The trailer of a dimension's parameter record states what it measures (`Param::measure`): after the value three zero bytes,
the u32 object id, fourteen zero bytes, a u16 0 or 1, then the measure code (u32) and the operand count (u16). The codes are
the numbers of SolidWorks' public constraint list: 1 distance, 2 angle, 3 radius, 15 diameter, 41 a distance shown doubled (the
diameter of a turned profile, dimensioned across its centre line), also 16 and 47 (not read). The code is used for 41 only
(`DimKind::DoubleDistance`: the value is twice the distance of the operands); the other kinds stay settled by operands and
value, because a few records with code 3 hold a diameter. The distance of two parallel lines is given with the start point of
the first line in place of that line (the operands of a point-to-line distance, which the history writes).
Kinds that are not read: three-entity angles (`sgValG3Dim`), offset distances, pattern counts, point to plane distances. Corpus: 534 dimensions are kept over the 289 sketches (below).

*Ellipses.* A curve record with first = last (like a circle's, the point the curve is stored by) whose six u16 after the sense are
not `centre FFFE FFFF ...` but the centre's index followed by the indices of four distinct points is an ellipse (`SkCurve::Ellipse`,
the 104-byte ellipse record of the cadmpeg notes; the notes' u16 `0` before the centre is the centre's index when it is point 0).
It is read only when two of the listed points are perpendicular from the centre and every listed point, the rim point included,
lies on the ellipse with those semi-axes (`major` is the end of the longer one, `minor` the shorter semi-axis in metres). Corpus: one
ellipse in the 38 files (one of the NIST test cases: a sketch whose centre is point 0 and whose axes end at (+-90, 0) and (0, +-120) mm). Splines
(`cptsSplineList_c` after the curve type of 0x40 in the notes): no file of the corpus has a spline handle or such a record, so the
record is not read (unverified, nothing to check it against).

*Extrusion end specification.* The `moEndSpec_c` object (first object of the class declared in the stream, later ones by token)
stores the end type as a u32 sixteen bytes after its token (`FeatureRec::end_type`; `from_type` is the start type word of
`moFromEndSpec_c`, 0 for the sketch plane). The estimate of the token drifts in big streams, so it is taken from the stream: the
token that stands in front of `00 00 01 00` and a small word as often as there are extrusions after the first. The numbers follow
SolidWorks' public end condition enumeration (0 blind, 1 through all, 2 up to next, 3 up to vertex, 4 up to surface, 5 offset from
surface, 6 mid plane, 7 up to body, 9 through all both ways); the corpus checks (`ck-swedit` corpus test, "END SPECS": the word against
the rebuilt step) are in the section on the rebuild. Verified there: 0, 1 and 6; 2, 4 and 5 are consistent with whether a depth is
listed but the rebuild reads them as blind; 3, 7 and 9, a second direction (the extra bytes after types 1 and 2) and a start type
other than 0 (`from_type`) do not occur in the corpus: unverified.

## Corpus results

Local corpus: 38 part files (the NIST test cases, the pendulum parts, the SW2011/SW2022 controlled models), both containers.

* 38 of 38 streams decode (no error); 289 sketches, 1862 lines, 183 arcs, 90 circles, 747 relations whose geometry was tested
  (0 violated), 689 feature parameters compared with `KeyWords` (0 differ).
* 204 of 289 sketches decode exactly (every curve resolved, every centre certain; 186 before the stored centre index was used,
  see "Arc centres and circles"). The other 85: 71 carry the "curve-shaped records that are not curves of this sketch" note (the
  later curve lists of a sketch, whose records do not fit the point numbering of the first list: the next lever), 4 have curves of
  a class not read (text, offset) and 11 have an arc (4 sketches, 9 arcs) or a circle (7 sketches) whose centre the stored index,
  the relations and the dimensions leave open (the notes overlap).
* Dimensions (`Sketch::dims`, `read`): 534 driving dimensions decode with their operands and are kept (322 distances, 74
  horizontal, 32 vertical, 44 radii, 36 diameters, 26 angles); 480 of them are listed by name and value in the `KeyWords` tree
  (the other 54 are in sketches or under names the tree does not list: hole wizard sketches, a sketch with no dimension list; none
  is listed there with another value: 0 contradicted). `tests/sketch_dims.rs` recomputes the measure of every one.
* Frames: 15 sketches on Front, 4 on Top, 4 on Right, 4 on another plane that carries a stored transform; the Top and Right
  transforms are the ones used for the standard frames; 244 sketches have no plane reference the reader can find.
* End types of the 101 rebuilt extrusion steps (`ck-swedit` corpus test, "END SPECS"): 0 for 78 (all of them list a depth), 1 for
  11 (none lists a depth), 2 for 2 and 4 for 7 (none lists one), 5 for 2 and 6 for 1 (they list one).
* Against the imported body (`corpus_sketches_against_the_body`): 65 of 71 circles whose centre is certain have the radius of a
  cylinder, cone, sphere or torus of the body; the lines of each part's first sketch have the length of a body edge in the
  share the test prints (a later cut or fillet removes edges). The fixtures: the cube sketch's area times the extrude depth is
  the body's volume to 1e-9, the hole sketch's circle (centre (5, 5), radius 2.5 mm) gives the body's volume to 1e-6, the cone
  triangle turned about its axis (Pappus) gives the cone's volume.
* Versions (the `_MO_VERSION_<n>` of the file): 4700 (SolidWorks 2011, OLE2, 10 files), 9000 (2016, 7 files), 11000 (2018, 10
  files) and 15000 (2022, 11 files) all decode points, curves, relations and parameters. A plane reference decodes in the 2022
  streams and in 5 of the 2018 files' sketches; older streams and the other 2018 sketches give `Unknown` (the record is there
  but the marker class is not declared in this stream, or the nested layout differs).

## The own transform, the selector and the measure code (30 Nov 2026)

Measured with `examples/dump_sketch` (the reader alone) and `ck-swedit`'s `examples/dump_steps` with `SKETCH_JSON=1
SKETCH_DEBUG=1` (the history), each with and without `SKETCH_NO_OWN_FRAME=1`, on the 11 NIST test cases and on a private
corpus of 100 parts. The reading without the switch's features is byte for byte the output of the build before the change.

| | NIST before | NIST after | private before | private after |
|---|---|---|---|---|
| sketches read | 242 | 242 | 464 | 464 |
| sketches with a frame | 42 | 234 | 58 | 245 |
| sketches that decode exactly | 221 | 235 | 445 | 446 |
| curves read | 2252 | 2252 | 4655 | 4655 |
| relations (with a target not placed) | 1459 (15) | 1459 (15) | 2777 (10) | 2777 (10) |
| dimensions kept | 991 | 1130 | 1100 | 1244 |
| of them doubled distances (code 41) | 0 | 139 | 0 | 144 |
| dimension names with a dimension, of those the sketches list | 863 of 1338 | 919 of 1338 | 1017 of 1441 | 1128 of 1441 |
| history: sketches with constraints, of the sketches written | 52 of 154 | 52 of 154 | 34 of 80 | 34 of 80 |
| history: constraints | 656 | 730 | 383 | 405 |
| history: steps with the file's sketch placed by the stream's frame / by matching | 11 / 43 | 42 / 12 | 19 / 10 | 27 / 2 |
| histories complete | 8 of 11 | 8 of 11 | 76 of 100 | 76 of 100 |

* The sketches with no frame after: 3D sketches (7 and 84) and objects that end another way (1 and 135: derived sketches
  named after another part, instances, the sketch a transformation feature moves).
* The frame against the body: a step takes the file's sketch only when the sketch, placed by the frame, draws the profile the
  faces give, piece on piece, where the faces are. That holds for the 42 and 27 steps above (11 and 19 before, when the frame
  came from the plane reference). Of the 12 NIST steps still placed by matching, 8 are sketches of several contours (the
  frame path of `sketch_profile::build_for` does not choose contours; the matching path does), 1 is the first sketch of a part
  whose body a Move/Copy feature shifts by 62.5 mm afterwards (the frame is where the sketch was drawn, the faces are where
  the body ended: matching hides the move), and 3 have no own transform. No step was found where the frame is wrong: every
  sketch whose frame did not draw the profile and which was then placed by matching is one of these.
* Where the frame does not draw the faces' profile and the step does not take the sketch (NIST 24, private 24 sketches), the
  sketch is not the feature's profile: the cross-section sketch of a hole (perpendicular to the face, "not parallel": 7 and
  12), a sketch with more than the profile, or the wrong sketch by adjacency. These cases are the same before and after.
* The file's own states (`examples/oracle_steps`): of the steps that take the file's sketch by the stream's frame and have a
  state before and after on both sides, the step changes the volume as the file's does in 9 of 14 (NIST) and 11 of 15
  (private). The others are steps on a body that already differs from the file's (the drafted bosses of two NIST parts) and
  are the same with the sketch drawn from the faces: the rebuilt step is made from the faces' profile, so this oracle checks
  the step, and the sketch only through "draws the same profile in place".
* The gain in constraints is the distances of parallel lines, now written (74 and 22). Doubled distances are read but not
  written by `ck-swedit` yet (no constraint of that kind there).

## Not read, and doubts

* Relation rows with the row flag 1 (`<u32 type> 02 00 01 00 00 00 FE FF 00 00`; the reader takes flag 0 only): 411 in the
  NIST streams and 3243 in the private ones, most of them coincidences (151 and 1854). The cadmpeg notes say such rows often
  do not hold; not tested here.
* Derived sketches end with another record (the mark's second word is -7); not read.
* Dimension names still without a dimension are mostly those of hole wizard sketches, which hold several sets of records under
  one name (only the set that fits the geometry is kept), and display-only records.

* Splines (no file of the corpus has a spline handle or a `cptsSplineList_c`: the cadmpeg notes' record is not read, unverified),
  text (the `sgTextHandle` records of three NIST parts, `moDimText_c`), offset entities and their `sgOffsetDim` / `sgSkOffsetDim`
  dimensions, circular and linear sketch patterns (`sgCircularPattCntDim`, `sgLinearPattCntDim`, the polygon and pattern entries of
  the cadmpeg notes): present in some parts of the corpus, only counted. 33 curve records come out `Unresolved`.
* The later curve lists of a sketch: 71 of the 85 sketches that do not decode exactly in the local corpus carry records of the
  curve shape (`u16 first, u16 last, u16 flag` and the sense word) that the first list's point numbering does not fit (an end
  index outside the point records, or a flag above 1; the records of the runs that are read look like construction geometry in the
  one sketch looked at closely, with sense words such as 0x20000). The cadmpeg notes put a 12-byte header (u32 `0` or `0x10000`, a u32, u32 `1`)
  or a 16-byte one before each later run of curve records, and a different tail for a run of ellipses: the likely reason is that the
  record layout after such a header is shifted, so they are only counted (`sketch_profile` uses a sketch with this note when the
  curves it does read draw the faces' profile). Not decoded; the biggest remaining lever for the file's own sketches.
* Dimensions: only the kinds listed above; the relation class of a dimension is not used (see "Dimensions"), so a distance between
  two parallel lines and a point-to-line distance are told by their operands. An angle's sense (which of the four angles between
  two lines) is not read: `ck-swedit` tries the four sign choices of the sketch angle constraint and keeps the one the geometry
  satisfies.
* Arc direction: the i32 after the curve type (1 counter-clockwise, -1 clockwise; the cadmpeg notes say the same, and it agrees
  with the face-derived profile on every sketch the rebuild matched, 104 profiles) is the sense; a record without one is refused.
* Tag classification can fail in a stream whose handle tags drift further than the spacing between curve classes (the big NIST
  files agree because the ordering rule does not depend on the drift); a failure shows as `Unresolved` curves, or as a dimension
  whose operands are `Other` (not kept).
* Relation codes 14 and 57 both mean equal; 17 is unnamed; construction-line relations are not matched.
* Which sketch an extrude uses is by adjacency (`sketch_before`); the reference record's layout is not settled. `ck-swedit` accepts
  the sketch only where it draws the profile the faces give.
* The revolve's axis reference (`moLineRef_w` after the sketch, a point, a direction) is not decoded; the axis is the line of the
  sketch that lies on the axis the faces give (below).
* One configuration's stream is read: the one of the body (`read_config`), else of the configuration the file was saved in
  (`meta::active_config`), else the lowest-numbered.

## Using it for the editable rebuild (`ck-swedit`)

*Since the record fixes (see "What was found").* Three additions to what this section describes: (1) the plane sub-record's tag is
found without the `moCompRefPlane_c` declaration (the tag most often in front of `02 00`, 41 zero bytes, 16 `FF`), so the 2018
streams give plane references and frames too; a frame from the stream that does not draw the faces' profile (the reference
taken for the sketch's own by elimination was another one, or the plane is not parallel) falls back to matching. (2) A sketch
that is *wider* than the faces' profile is taken as well (`explains`: the faces' outline lies in the sketch's region and at
least half of its pieces, two or more, lie on sketch curves: a sketch that runs past the stock, which the body clips); the
read with such sketches is kept only when the whole history verifies, else the history is read again without them. (3) Points
drawn at the same place that no relation read from the file ties (the centres of the concentric arcs of an offset outline)
get a coincidence, and points and arcs whose record has no id (`FFFFFFFF`: left over from an edit) are not written. (4) A sketch
whose curves meet at T-junctions (several regions, of which the feature uses some) does not chain into loops: with the faces'
profile to go by, the curves that lie on it are the profile and the sketch's other curves are written as construction
geometry (`place_on`; the file's own selection, `moContourChooser_c`, is not read). Where a line of the sketch runs on past
a junction, so that the faces use only part of it, the sketch is still refused ("the sketch outline does not close").

`crates/ck-swedit/src/sketch_profile.rs`. `profile::extrude` reads the profile from the faces as before. It also places the file's
sketch (the nearest sketch before the feature in the stream; every non-construction curve resolved) in the frame of the profile:
with the plane frame of the stream (`Sketch::frame`) where there is one, else by *matching*: of the eight placements of the
sketch's axes along the frame's (four quarter turns, each also mirrored) with the origin where the model origin projects, or else
with a vertex of the sketch on a vertex of the faces' profile, the ones under which the sketch draws the faces' profile (same
length, each piece of one on a piece of the other, `same_profile`) are kept and the one that keeps most of the file's relations and
dimensions true is used. Where the sketch draws that profile with one piece for each piece of the faces', the history carries the
file's sketch (`"source": "sldprt"`): its points and curves in the frame of the profile (arc sense and centres as read), the
circle / arc / line / ellipse entities, its relations (horizontal, vertical, coincident, point on line or circle, collinear,
equal, tangent, midpoint, symmetric, same x or y) and its dimensions (distance, horizontal and vertical distance, radius,
diameter, angle, point-to-line distance) as sketch constraints, with the dimension's name (`D1`) in a `name` field. Every
constraint is solved against the drawn points before it is kept (`holds`: the sketch builds as a solver system and each equation
is satisfied to 1e-6 mm); the ones the geometry does not satisfy are dropped, so the carried sketch is the drawn one and a changed
dimension moves the geometry. The origin reference becomes the fixed point `O`. The faces' sides are named after the entity of the
file's sketch that lies under them (`F<n>.S.<entity>`), as before for the entities drawn from the faces. The faces' profile stays
the fallback and is what the rest of the read-back sees; a sketch that does not draw it, or cannot be placed, changes nothing.
`rebuild_history` reads the history with the file's sketches and, only when that outcome is not exact or close, once more with the
sketches drawn from the faces (`sketch_profile::prefer`), and keeps the better outcome: never worse by construction, at the cost of
a second read of the files that do not rebuild whole (3 of the 42 imported files).

A revolve takes the file's sketch the same way (`revolve.rs`): the profile the faces give is compared with the sketch's loops, and
the axis is the line of the sketch that lies on the axis the faces give (the profile's own edge on the axis, or a construction
line), else a construction line is added there; the boundary guard is the one of every step.

Corpus (`cargo test --release -p ck-swedit --test corpus`, the 63 files of `corpus-local`, 38 of them parts): the outcomes are
unchanged by the stored centres: exact 34, close 5, fallback 3 (editable prefix kept for all 3: 36 rebuilt steps kept of 58 read
back, as before), not imported 21 (the downloaded fixtures with no Parasolid). In the histories of the files that have a sketch (200
sketches in all, the starting body and prefixes included): 70 are the file's own sketches (was 67; 65 in the 38 part files: the rest
are the copies of the committed fixtures), 36 of those with at least one dimension, 73 dimensions and 216 relations written (the
same as before: the three sketches gained are slots and notches whose arcs the file draws about a centre it shares with a
construction circle, without dimensions). Of the extrude steps where the faces gave a profile, the file's sketch drew the same
profile in 108 (was 104) and was not usable in 100 (was 104): (reasons, `SKETCH_DEBUG=1` prints each) the plane frame is not in
the stream and no placement draws the profile (95: sketches whose profile is not the sketch before the feature, a sketch that
holds more than the feature's profile, outlines that do not close because the sketch's later curve lists are not read), text or
offset curves (4), an arc with no sense (1). Trying the three sketches before the nearest one found no further sketch that draws a
feature's profile (tried on 154 files, dropped). Revolves: 7 of the 11 revolve steps take the file's sketch (the others have a
sketch the reader cannot settle, the sphere's, or a profile the faces draw differently).

Wider local corpus (`corpus 2` of [sldprt.md](sldprt.md), 91 files, 847 sketches): 499 sketches decode exactly with the search alone
and 643 with the stored index (`SKETCH_NO_STORED_CENTRE=1` gives the first); 643 arcs have the record shape, 577 name an
equidistant point (the other 66 are not diagnosed: they are in sketches with the later curve lists, whose point numbering is not the first list's), 567 end up with the stored centre. In the histories (178 sketches):
the file's own sketches 86 -> 93, those with dimensions 44 -> 49, dimensions written 63 -> 69, relations 159 -> 171, extrude
steps where the sketch drew the faces' profile 171 -> 192 and where it was unusable 150 -> 142; the outcomes of the 91 files
(exact 32, fallback 58, not imported 1) are unchanged.

Two things the stored centre showed in the writer: a rim point of a construction circle can be the centre of an arc (the slot whose
two end circles are drawn as construction), so the history's sketch keeps a rim point that another curve uses; and the file's own
sketch of a step is dropped, as before, when the history built with it does not verify (`rebuild_history`): the first draw of the
stored centres lost one sketch that way (its slot arcs had no centre point in the history's sketch, so the profile did not close)
until the writer kept that point.

End specifications (the cadmpeg notes' table; `ck-swedit` corpus test "END SPECS" gives the word against the rebuilt step, over
the 101 rebuilt extrusion steps that have one): the end type is shown in each step's note, with where the file's sketch plane
lies on the span the faces give.

| word | meaning | steps | what the corpus shows |
|---|---|---|---|
| 0 | blind | 78 | a depth is listed in all 78; the sketch plane is at an end of the span in 8 of the 9 steps where it is known (and in the middle once: a boss whose sketch lies on the mid plane of a symmetric part) |
| 1 | through all | 11 | no depth listed in all 11; 7 of the 11 read as through cuts (the others end on a face a later feature made) |
| 2 | up to next | 2 | no depth listed; read as blind |
| 4 | up to surface | 7 | no depth listed; read as blind (3) or through (3), one with the sketch plane outside the span |
| 5 | offset from surface | 2 | a depth is listed (the offset); read as blind |
| 6 | mid plane | 1 | a depth is listed and the file's sketch plane is at the middle of the span of the faces: verified; the boss is written blind from its low end, not as a mid plane extrude (the sketch of that step is not the one-to-one match the history takes, so a mid plane boss was not exercised) |
| 3, 7, 9 | up to vertex, up to body, through all both ways | 0 | not in the corpus: unverified |

The end type is only a note: the end of every rebuilt step still comes from the faces and the boolean guard. 0 and 1 are as the
cadmpeg notes say (end type at +16 of `moEndSpec_c`; types 0, 5, 6 and 9 are 24 bytes long); the names of the other numbers are
SolidWorks' public enumeration, consistent with whether a depth is listed.

