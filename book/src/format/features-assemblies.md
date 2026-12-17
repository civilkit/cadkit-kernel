# Parts and assemblies

An assembly is a part whose features insert other parts as components and constrain them with mates. This chapter covers `insertPart`, the placement of a component, the `mate` constraints and their kinds, the degrees-of-freedom report, and how a component pattern copies components.

An assembly document is an ordinary part; the top-level field `"kind": "assembly"` marks it for editors but the kernel does not need it.

## insertPart

Puts a copy of another part in the assembly.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `part` | part document | required | The part, embedded in full: a document with `format`, `features` and the other [top-level fields](overview.md). If it is missing or cannot be read (it fails the [format check](overview.md#what-is-checked-when-a-document-is-read)) the feature is `insertPartMissing`. |
| `place` | `{o, x, y, z}` | none | The placement frame: four vectors of three plain numbers. The component's world origin maps to `o` and its axes to `x`, `y`, `z`. |
| `dx`, `dy`, `dz` | number | `0` | A translation, used when there is no `place`. Plain numbers; expressions are not evaluated here. |
| `axis` | `{"kind": "axis", "axis": "x"}` | none | Rotation axis for the `angle` form: a world axis through the origin. |
| `angle` | number or expression | `0` | Degrees about `axis`. The rotation is applied first, then the translation `dx, dy, dz`. |
| `fixed` | boolean | `false` | A fixed component never moves: its degrees of freedom are 0, and mates move the other component. |
| `source` | string | none | A label for where the part came from. Read and kept, not used by the kernel. |

The embedded part is regenerated on its own, with its own `rollback` ignored, and its body becomes the component. Two inserts of the same part document regenerate it once. Components are appended to the body as separate bodies; they are never united, so components may overlap.

Every face of a component is renamed with the id of the insert feature: `E1.C0` in the part becomes `E1.C0@F1.1` for the insert `F1`. Names the part already had after `@` stay in front (`F8.S.h1@F9.1@F1.1`). These are the names mates and later features use.

The regen reply lists the components in `components`, sorted by id: `{id, dof, place}`, where `dof` is 6 for a free component and 0 for a fixed one (mates lower it) and `place` is the frame the component now has.

```json
{
  "format": "ck-part", "version": 1, "kind": "assembly",
  "features": [
    {
      "type": "insertPart", "id": "F1",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "fixed": true
    },
    {
      "type": "insertPart", "id": "F2",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "dx": 50, "dy": 0, "dz": 0, "axis": {"kind": "axis", "axis": "y"}, "angle": 90
    }
  ]
}
```

Run result: no errors; 6 faces, volume 3141.5927 mm³. Components in the reply: `F1` dof 0, origin [0,0,0]; `F2` dof 6, origin [50,0,0]. The faces of the body are `E1.C0@F1.1`, `E1.C1@F1.1`, `E1.S.e1@F1.1`, `E1.C0@F2.1`, `E1.C1@F2.1`, `E1.S.e1@F2.1`. The volume is the sum of the two pins (3141.5927); nothing is united.


A placement frame instead of `dx, dy, dz`:

```json
{
  "format": "ck-part", "version": 1, "kind": "assembly",
  "features": [
    {
      "type": "insertPart", "id": "F1",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "place": {"o": [0, 0, 50], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}
    }
  ]
}
```

Run result: no errors; 3 faces, volume 1570.7963 mm³. Component: `F1` dof 6, origin [0,0,50].


Errors and edge cases:

| Situation | Result |
|---|---|
| No `part`, or an unreadable one | `insertPartMissing`. |
| The part reports errors when regenerated | `insertPartErrors` with `params.detail` set to `"<feature id>: <code>"` of the first error (by feature id), and `params.innerDetail` (`"J1 > F4: missingSketch"`) when that error is itself a failing inserted part. The body the part's own build reached (every feature that built, the failing ones left out, as the part shows when opened) is still placed as the component, marked `partial: true` in `components`, with `params.shownFaces` (its face count). It is not placed when a feature of the part ran out of time, when the part's first solid feature failed, when its place cannot be found, or when the body does not pass every check of the result check, run in full under a work limit; `params.notPlaced` then gives the reason in plain words. |
| The part has no features, or builds no solid body | No error and no component. |

```json
{"format": "ck-part", "version": 1, "features": [{"type": "insertPart", "id": "F1"}]}
```

Run result: errors `F1`: `insertPartMissing`; no solid body.


```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "insertPart", "id": "F1",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S9", "end": "blind", "depth": 5}
        ]
      }
    }
  ]
}
```

Run result: errors `F1`: `insertPartErrors` `{"detail":"E1: missingSketch"}`; no solid body (the part reached none, so there is nothing to place).


## mate

A mate constrains two components by one face on each. The mate moves the component of `a` onto the component of `b`; when that component is `fixed`, the other one moves instead. Mates are solved in order and each later mate keeps the earlier ones satisfied where it can. The solution is iterative (a damped Gauss-Newton on the placement of the moving component), so positions are accurate to about 1e-9 rather than exact.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `kind` | string | `"coincident"` | See the table of kinds. |
| `a` | face name | required | A face of the moving component, in its component name (`E1.C0@F2.1`). |
| `b` | face name | required | A face of the other component. |
| `distance` | number or expression | `0` | Offset for `distance`, the stop offset of `hinge`. |
| `flip` | boolean | `false` | Reverses the contact side or the direction, depending on the kind. |
| `a2`, `b2` | face names | none | Second faces (width, hinge stop, slot wall). |
| `c` | face name | none | The mirror face of `symmetric`. |
| `angle` | number or expression | kind dependent | Degrees: the angle of an `angle` mate, or the drive of `gear`, `rackPinion` and `screw`. |
| `ratio`, `pitch`, `radius` | number or expression | `1`, `1`, none | Gear ratio, screw pitch (length per turn), pinion pitch radius. |
| `min`, `max`, `of` | | | `limits`: the range, and `of: "distance"` (default) or `"angle"`. `hinge` (degrees), `slot` and `slide` (mm): the range of the drive value in motion studies. |
| `dir` | `[x, y, z]` | none | Travel direction of a planar rack. |

Kinds. "Leaves" is the freedom a free component keeps when mated once to a fixed one (an observed value for the examples run; a second mate removes more):

| `kind` | Faces | Constraint | Leaves |
|---|---|---|---|
| `coincident` | plane, plane | Normals opposed (or aligned with `flip`), the planes touch. | 3 |
| `distance` | plane, plane | As `coincident`, at `distance`. | 3 |
| `parallel` | plane or axis pairs | Directions parallel. | 4 |
| `concentric` | cylinder, cylinder | Axes on one line. | 2 |
| `angle` | plane, cylinder or cone | The angle between the two directions equals `angle`. | 5 |
| `perpendicular` | plane or axis pairs | Directions at 90 degrees. | 5 |
| `tangent` | cylinder or sphere against plane; cylinder or sphere pairs | Contact. `flip` takes the other side of a plane, or internal contact between round faces. | 4 for a cylinder on a plane |
| `lock` | any face of each | The relative pose at the time of the mate is kept. | 0 |
| `symmetric` | plane/plane, cylinder/cylinder, sphere/sphere, and `c` | `a` is the mirror image of `b` about `c` (the component of `c` is treated as fixed). | 3 for a plane pair |
| `width` | `a`, `a2` parallel planes of a tab; `b`, `b2` of a slot | The tab centred in the slot. | 3 |
| `hinge` | cylinders or cones; optional `a2`, `b2` stop planes | Concentric axes, and the stop faces in contact at `distance`. | 1 turn (2 without the stop) |
| `slot` | `a` a pin (cylinder); `b` (and `b2`) planar slot walls | Pin parallel to the walls and centred between them. | 4 |
| `slide` | cylinders or cones (a stem and its guide) | Concentric axes, as `concentric`, plus a drive distance along them in motion studies (see below). | 2 (the slide and a turn about the axis) |
| `screw` | cylinders (screw, nut) | Concentric, advance = `pitch` x turns; with `angle` the nut is placed that far along the thread. | 1; 0 with `angle` |
| `gear` | cylinders | The follower turns by `-angle / ratio` about its axis for a drive `angle` of `a`, measured from the pose at the time of the mate. | one coupling |
| `rackPinion` | pinion cylinder, rack cylinder or plane with `dir` | Rack travel = `radius` x pinion angle. | one coupling |
| `limits` | two planes, or two directions with `of: "angle"` | The measured value is clamped into `[min, max]`; inside the range the mate removes no freedom. | 6 inside the range |
| `stretch` | `part`, and `toA`, `toB` parallel planes on other parts (no `a`, `b`) | Nothing in the solve: a display-only axial scale of `part` per motion pose (see stretch below and `docs/kernel-interface.md`). | unchanged |

Couplings (`gear`, `rackPinion`, `screw`) are measured from the placements the components have when the mate is made (after earlier mates were solved), so a later mate that moves the driver drags the follower. The follower is the component of `b`; if that one is fixed, `gear` and `screw` swap the roles, and `rackPinion` is refused with `mateFixed`. Not supported (`mateGeometry`): `symmetric` with `c` on a moving component, `tangent` with a cylinder in `a` and a sphere in `b`, a rack that is neither a cylinder nor a plane with `dir`. An unknown `kind` is `mateGeometry`.

A cap against a cap. `F2` slides on the cap of `F1` (it keeps three freedoms: two translations along the plane and one rotation about the normal):

```json
{
  "format": "ck-part", "version": 1, "kind": "assembly",
  "features": [
    {
      "type": "insertPart", "id": "F1",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "fixed": true
    },
    {
      "type": "insertPart", "id": "F2",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "dx": 100
    },
    {"type": "mate", "id": "F3", "kind": "coincident", "a": "E1.C0@F2.1", "b": "E1.C1@F1.1"}
  ]
}
```

Run result: no errors; 6 faces, volume 3141.5927 mm³. The cap of `F2` lies on the cap of `F1`: `F1` dof 0, origin [0,0,0]; `F2` dof 3, origin [100,0,19.999999998] (z = 20). It can still slide in x and y and turn about z, so it keeps 3 of its 6 freedoms. The position is converged to about 1e-9, not exact.


Axis on axis, leaving a slide and a turn along the axis:

```json
{
  "format": "ck-part", "version": 1, "kind": "assembly",
  "features": [
    {
      "type": "insertPart", "id": "F1",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "fixed": true
    },
    {
      "type": "insertPart", "id": "F2",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "dx": 100
    },
    {"type": "mate", "id": "F3", "kind": "concentric", "a": "E1.S.e1@F2.1", "b": "E1.S.e1@F1.1"}
  ]
}
```

Run result: no errors; 6 faces, volume 3141.5927 mm³. The axis of `F2` is on the axis of `F1`: `F1` dof 0, origin [0,0,0]; `F2` dof 2, origin [0,0,0].


### slide

A `slide` puts the axis of `a` on the axis of `b` (the same records as `concentric`, so at regen it leaves the slide and the turn
about the axis) and makes the slide along the axis a driver, as `hinge` does for the turn:

- **Zero.** The drive value is 0 at the pose the mate leaves the parts in when it is made (after it is solved), exactly as a hinge's
  zero angle. A value moves the component of `a` (the mover; the component of `b` when `a` is fixed) along `b`'s axis by that many
  mm from there, carried with `b` wherever `b` goes; a driven slide also holds the turn about the axis at its zero pose.
- **Direction.** Positive along the axis direction of `b`'s face. `solvePoses` lists it in `drivers` as
  `{ mate, kind: "distance", unit: "mm", value: 0, axis: [x, y, z] }`, `axis` the world direction a positive value moves the
  mover.
- **Limits.** `min` / `max` (mm) bound the drive value: a value beyond them is refused (`outOfRange`), and `sweepDriver` stops there
  with a `limit` stop.
- **Refusals.** `mateGeometry` (`detail` "slide: a and b must be cylindrical or conical faces ...") when a face has no axis;
  `mateSlideNotCoaxial` (`detail` with the gap in mm and degrees, `mates` the slide and the earlier mates on its parts) when the two
  axes do not lie on one line where the mates leave the parts, checked afresh from the faces after the solve (within 1e-6 mm and
  1e-8 rad), for example a part that already turns on a hinge whose axis is off the guide's.

```json
{"type": "mate", "id": "F13", "kind": "slide", "a": "F2.S.e1@F8.1", "b": "F2.S.e1@F4.1", "min": -1, "max": 8}
```

### stretch

A display-only axial scale of one part (a spring) per motion pose, between a seat face `toA` and a retainer face `toB` on other parts.
Fields: `part` (insertPart id), `toA`, `toB` (parallel planar faces), `minScale` (0.2), `maxScale` (5), `axis` (part frame,
optional), `tol` (mm, a plain number of at most the free length, default `max(10 x chord, 1e-3 x L0)`; the creation gaps must be within it; it is an axial allowance only). The part's ends are its extremes along the axis; it needs no face of its own. The scale per pose
is `s = (D - gapA - gapB) / freeLength`, about the seat-end extreme, and each stretched pose is checked against the posed faces before
it is returned. Contact, mass, measurements, sweeps and exports keep the rigid part. Full description, checks and refusals:
`docs/kernel-interface.md` (section "`stretch` mate").

### couple

A `couple` relates two drivers (mates a motion study can drive: hinge, slide, slot, distance, angle, revolute, slider, gear, screw,
rackPinion); it places nothing itself. `leader` and `follower` are the two mate ids. Values are in each driver's own unit: degrees
for a hinge, revolute, angle, gear, screw or rackPinion drive, mm for a slide, slot, slider or distance. Whenever a motion pose sets
the leader, the follower is set from it; a follower may follow one couple only, and couples may chain but not form a cycle.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `leader`, `follower` | mate ids | required | The two drivers. |
| `ratio`, `offset` | number or expression | `1`, `0` | Linear: follower = `ratio` x leader + `offset`. |
| `table` | `[[leader, follower], ...]` | none | The follower read off a curve through these rows instead (not together with `ratio` / `offset`). |
| `period` | number or expression | none | With `table`: the curve repeats every `period` of the leader. |

A linear couple from a hinge to a slide has `ratio` in mm per degree: a rocker arm of length `L` mm lifting a valve gives
`ratio = L x pi / 180` (the rack-and-pinion `ratio` in `drivers` is in the same unit).

**Table.** At least 4 rows of two finite numbers, leader values strictly rising. The curve is a monotone piecewise cubic Hermite
(Fritsch-Carlson, the "PCHIP" of numerical libraries): between two rows the cubic through both rows with a slope at each row, the
slope the weighted harmonic mean of the chord slopes on either side (0 where they differ in sign or one is flat). It passes through
every row exactly, its slope is continuous (the follower's speed has no jumps), and it never overshoots the rows: a flat run stays
flat, rising rows give a rising curve. Without a `period` the two end slopes are the one-sided three-row estimate, and a leader value
outside `[first, last]` is refused in the pose (`outOfRange`, `mate` the couple). With a `period` P the rows must lie within one
period (`last - first < P`; a last row at exactly `first + P` must repeat the first row's value and is then dropped), the curve
closes from the last row to the first row + P with the slopes taken across the wrap, and any leader value is read at its place in
`[first, first + P)`. A cam that turns once per two crank turns is a table on the cam's hinge with `period: 360`, its hinge led by
the crank with `ratio: 0.5`.

**Driving the follower.** A pose that sets a follower and not its leader sets the leader from it, in every assembly: through the
inverse of the table, or (follower - offset) / ratio for a linear couple, and further up a chain (a follower is never moved alone
while its leader stays, which would return a pose that does not meet the couple). A table has an inverse only when it has no
`period` and its follower values strictly rise (or strictly fall) row to row; the leader is then found by bisection between the
bracketing rows and accepted only when the curve gives the value back. Otherwise the pose is refused with `coupleNotInvertible` (a
periodic table, a table that rises and falls, a value outside the follower's rows, a linear couple with a ratio of 0). A pose that
lists both sides of a couple, lists a follower whose leader another listed value sets (down a chain, or a second follower of the
same leader), or sets a driver from two sides to values that disagree, is `mateConflict`: drive one side only. A leader found from
its follower that something else holds (a gear from a driven hinge, for example) is refused the same way when the two disagree.

**Checked.** In every assembly with a couple, every couple whose two drivers a pose sets is measured from the placed parts after
the solve: the leader at its value (hinge and revolute within 1e-8 rad, modulo a turn; slide, slot and slider within 1e-6 mm) and
the follower at the couple's value for it; a miss is `mateConflict`. Couples are relations between drivers, not mates between parts,
so they take no part in the closed-loop solve: their drivers are placed by their drives, and the loop solver then closes the loops.

Refusals in a pose (`solvePoses`, and `sweepDriver` as a `solver` stop) carry `coupling` (the couple), `mates` (`[leader, follower]`)
and `detail`. Refusals at regen: `coupleTableInvalid` with `detail` naming the row or value (fewer than 4 rows, a row that is not two
finite numbers, a repeated or falling leader value, a period that is not positive or shorter than the rows' span, a closing row
whose value differs, a table with `ratio` / `offset`, a `period` without a table), `missingReference` (no such mate), `mateGeometry`
(a mate that is not a driver, a mate following itself, a second couple on one follower, a cycle).

```json
{"type": "mate", "id": "F15", "kind": "couple", "leader": "F11", "follower": "F12", "period": 360,
 "table": [[0,0],[60,0],[100,4],[140,9],[175,10],[220,9],[260,4],[300,0]]}
```

A hinge with a stop face leaves one turn:

```json
{
  "format": "ck-part", "version": 1, "kind": "assembly",
  "features": [
    {
      "type": "insertPart", "id": "F1",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "fixed": true
    },
    {
      "type": "insertPart", "id": "F2",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "dx": 100
    },
    {
      "type": "mate", "id": "F3", "kind": "hinge", "a": "E1.S.e1@F2.1", "b": "E1.S.e1@F1.1",
      "a2": "E1.C0@F2.1", "b2": "E1.C1@F1.1"
    }
  ]
}
```

Run result: no errors; 6 faces, volume 3141.5927 mm³. `F2` sits on top of `F1` on the same axis and can only turn: the `assembly` object says {"total":1,"translational":0,"rotational":1}.


### Errors

| Code | When |
|---|---|
| `missingReference` | A face name does not exist (or `b` is empty). |
| `mateSameBody` | Both faces belong to one component. |
| `mateFixed` | Both components are fixed (and for `rackPinion` a fixed rack). |
| `mateGeometry {detail}` | The kind cannot use the geometry of these faces, or the kind is unknown. |
| `mateConflict` | The solver cannot satisfy this mate together with the earlier ones. |
| `mateSlideNotCoaxial {detail}` | A `slide` whose two axes do not lie on one line where the mates leave the parts. |
| `coupleTableInvalid {detail}` | A `couple` table or period that cannot be used (see couple). |
| `mateStretchTargetsNotParallel {detail, mates}` | A `stretch` whose `toA` and `toB` are not parallel within 1e-6 rad (also per motion pose). |
| `mateStretchAxisMismatch {detail, mates}` | A `stretch` `axis` not along the normal of `toA` and `toB`. |
| `mateStretchScaleOutOfBand {detail, mates}` | Scale 1 (creation) or a pose's scale outside `[minScale, maxScale]`, or `toB` reaching `toA`. |
| `mateStretchCheckFailed {detail, mates}` | The stretched part's ends do not land on `toA` / `toB` (independent check, or a gap above `tol`). |
| `mateStretchPartMoved {detail, mates}` | A driver moves the stretched part, or (per pose) it moved relative to the part of `toA`. |
| `mateStretchInLoop {detail, mates}` | A mate of the stretched part lies on a closed loop of mates. |
| `mateStretchTwice {detail, mates}` | A second `stretch` on a part that already has one. |
| `mateStretchStacked {detail, mates}` | A `stretch` face on a stretched part, or a stretched part carrying another stretch's face. |
| `mateStretchGapTooLarge {detail, mates}` | At creation an end is farther from its face than `tol` (default `max(10 x chord, 1e-3 x L0)`); make the stretch after the mates that place the faces, or set `tol` for an air gap. |
| `mateStretchOffFace {detail, mates}` | An end of the stretched part does not lie over its face's outline within the mesh error, whatever `tol` is (creation or pose). |
| `nothingToCut` | The document has no body yet. |

A rejected mate leaves every component where the earlier mates put it, and the other mates still run.

```json
{
  "format": "ck-part", "version": 1, "kind": "assembly",
  "features": [
    {
      "type": "insertPart", "id": "F1",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "fixed": true
    },
    {
      "type": "insertPart", "id": "F2",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "fixed": true, "dx": 100
    },
    {"type": "mate", "id": "F3", "kind": "coincident", "a": "E1.C0@F2.1", "b": "E1.C1@F1.1"}
  ]
}
```

Run result: errors `F3`: `mateFixed`; 6 faces, volume 3141.5927 mm³.


```json
{
  "format": "ck-part", "version": 1, "kind": "assembly",
  "features": [
    {
      "type": "insertPart", "id": "F1",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "fixed": true
    },
    {
      "type": "insertPart", "id": "F2",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "dx": 100
    },
    {
      "type": "mate", "id": "F3", "kind": "distance", "a": "E1.C0@F2.1", "b": "E1.C1@F1.1",
      "distance": 5
    },
    {
      "type": "mate", "id": "F4", "kind": "distance", "a": "E1.C0@F2.1", "b": "E1.C1@F1.1",
      "distance": 9
    }
  ]
}
```

Run result: errors `F4`: `mateConflict`; 6 faces, volume 3141.5927 mm³. The second mate is rejected and `F2` stays where the first put it (z = 25): `F1` dof 0, origin [0,0,0]; `F2` dof 3, origin [100,0,24.999999998].


## The degrees-of-freedom report

When the document uses a mate kind beyond `coincident`, `concentric`, `distance` and `parallel`, or the `regen` request has `opts.dofReport: true`, the reply carries an `assembly` object next to `components`. This is the report of the hinge example above:

```json
{"assembly": {
  "dof": {"total": 1, "translational": 0, "rotational": 1},
  "components": [{"id": "F1", "fixed": true, "dof": 0, "translational": 0, "rotational": 0},
                 {"id": "F2", "fixed": false, "dof": 1, "translational": 0, "rotational": 1}],
  "overConstrained": false,
  "redundant": [],
  "conflicts": []
}}
```

- `dof.total` is the dimension of the motion space of all floating components left by all mates together. `rotational` is the rank of the rotation part, `translational` the rest. Each component's own numbers are the motions it can still make; fixed components report 0.
- `redundant` lists mates that add no constraint (their rows depend on the earlier mates). They are harmless and make `overConstrained` true.
- `conflicts` lists each rejected mate as `{"mate": id, "with": [earlier mates on the same components]}`, with the matching `mateConflict` error.
- The rank comes from a numeric Jacobian of the mate residuals at the solved pose, so a nearly singular pose can be misreported. With more than 30 floating components the null-space part is skipped and the object carries `"truncated": true`.

The same number appears as `components[].dof` once an added kind is present.

## Component patterns

A `cpattern` with an empty `seeds` list and `bodies` set copies whole components around an axis (see [patterns and transforms](features-patterns.md)). `bodies` is a list of `{"face": "<component face>"}`: every component that owns one of the faces is copied.

| Field | Meaning |
|---|---|
| `bodies` | `[{"face": "E1.C0@F1.1"}]`: a face of each component to copy. |
| `axis`, `count`, `angle`, `equal`, `reverse` | As for a circular pattern. |

The copies are new bodies named with the pattern id after the component suffix (`E1.C0@F1.1@F2.1`); they are not listed in `components`.

```json
{
  "format": "ck-part", "version": 1, "kind": "assembly",
  "features": [
    {
      "type": "insertPart", "id": "F1",
      "part": {
        "format": "ck-part", "version": 1,
        "features": [
          {
            "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}],
            "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 5}], "constraints": []
          },
          {"type": "extrude", "id": "E1", "op": "add", "sketch": "S1", "end": "blind", "depth": 20}
        ]
      },
      "dx": 30
    },
    {
      "type": "cpattern", "id": "F2", "seeds": [], "bodies": [{"face": "E1.C0@F1.1"}],
      "axis": {"kind": "axis", "axis": "z"}, "count": 3, "angle": 360
    }
  ]
}
```

Run result: no errors; 9 faces, volume 4712.389 mm³. Three pins around the z axis. The copies are named `E1.C0@F1.1@F2.1`, `E1.C1@F1.1@F2.1`, ... and are not listed in `components` (1 component).


## importStep

Holds a body that came from a STEP file, so that sketches, cuts and fillets later in the history can work on it. The STEP text is kept inside the part, so the part does not depend on a file next to it.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `blob` | string | none | Key of an entry in the part's top-level `blobs` table. The entry is the STEP text and the key is the SHA-256 of that text in lower-case hex (of its UTF-8 bytes). |
| `step` | string | none | The STEP text written in the feature itself. Meant for small files; use `blob` for anything large. `blob` wins when both are given. |
| `body` | string | none | Name for the body. When the file holds several solids they are named `<body>`, `<body> 2`, `<body> 3`, in file order. |

```json
{
  "format": "ck-part", "version": 1,
  "blobs": {"9f2c...e1": "ISO-10303-21;\nHEADER;\n..."},
  "features": [{"type": "importStep", "id": "F1", "blob": "9f2c...e1", "body": "Case"}]
}
```

How it behaves:

- The kernel reads the file with its STEP reader. Lengths are converted to millimetres using the units the file declares (millimetre, centimetre, metre, inch and so on).
- Every solid in the file becomes its own body. Following the rule for new bodies, the solids are added beside any bodies that already exist and are not joined to them.
- Faces are named `<feature id>.I<solid>F<n>`, for example `F1.I1F7`. The solid number and the face number follow the order in the file, so the names are the same on every run and after the part is saved and opened again. Later features refer to these faces like any other face (see [identifiers and references](references.md)).
- The key is checked against the text every time the feature runs. Because the regeneration cache only sees the key and not the text, a large file adds a few bytes to a cache key, and the same file used by two features is stored once.
- Keep the `blobs` entry as long as a feature uses it. Editors should remove entries that no feature names.

Errors and edge cases:

| Situation | Result |
|---|---|
| No `blob` and no `step` | `importStepInvalid` with `params.detail`. |
| The key is missing from `blobs`, or does not match the text | `importStepInvalid` with `params.detail`. |
| The text is not a STEP file, is cut short or uses something the reader cannot build | `importStepInvalid`; `params.detail` is the reader's message, `params.reason` its code and `params.entity` the STEP entity number when it names one. |
| The file holds no solid | `importStepInvalid`. |
| A `body` name already used by another body | `bodyNameConflict`. |

## See also

- [Overview of the part format](overview.md)
- [Patterns and transforms](features-patterns.md)
- [Identifiers and references](references.md)
- [Mass properties and interference](../validation/analysis.md)
