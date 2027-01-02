# Solids from sketches

These features build a new solid from sketch profiles or from nothing, and combine it with the body made so far: `extrude`, `revolve`, `sphere`, `sweep`, `loft`, `rib` and `helix` (a curve that `sweep` can follow). The `sketch` feature itself is in [sketches](sketches.md) and `hole`, which cuts holes at sketch points, is in [edge and face edits](features-edits.md).

## Operations and the body

The features that build a tool solid take an `op` that says how the tool meets the body:

| `op` | Effect |
|---|---|
| `add` (default) | The tool is united with the body. The first `add` on an empty body becomes the body. |
| `cut` | The tool is subtracted. A cut with no body is `nothingToCut`. A cut that removes nothing is `cutNoEffect` and leaves the body unchanged. |
| `newBody` (read aliases `new`, `separate`) | The tool becomes a separate body in the same part, not united with what it touches. |
| `intersect` (read alias `common`) | Only the volume the tool shares with the body is kept (a boolean common of the body and the tool). An intersect with no body is `nothingToCut`. A tool that shares no volume with the body (it misses it, or only touches a face, an edge or a point) is `intersectNoOverlap {detail, hint}`: the result would be empty, so the feature is refused and the body stays as it was. |

Any other value reads as `add`. `newBody` is accepted by `extrude`, `revolve`, `sweep`, `loft` and `sphere`; any other feature that is given `newBody` fails with `invalidValue`. A `body` name on one of these features, with `op: "newBody"`, names the new body (`bodyNameConflict` if the name is taken; `invalidValue` if `body` is given without `newBody` or is not a non-empty string). See [patterns and transforms](features-patterns.md) for selecting bodies by name.

More about `intersect`:

- `extrude`, `revolve`, `loft`, `sweep`, `sphere`, `box`, `torus`, `pipe`, `coil` and `subd` take it; `boundingSolid` and `wrap` refuse it with `invalidValue`. A `body` name with it is `invalidValue` (a name belongs to a `newBody`).
- An extrude intersect runs against the sketch normal unless `flip`, as a cut does: sketched on a face, it runs into the body.
- Several bodies (the rule of a cut): without `target` the intersect reaches every body the tool meets (shares volume with), and each of them becomes its common with the tool; the bodies it does not meet stay as they are. With `target`, only the named bodies; a named body the tool misses stays as it is, and `intersectNoOverlap` only when it meets none of them.
- A body the intersect leaves in several pieces keeps its name on every piece, in its place in the body order, as after a cut.
- Faces keep the persistent name of the face they came from: the body's faces their names (`F2.C1`, `F2.S.e2`), the faces the tool brings the tool's names (`F4.S.e1`); a face the boolean splits gets the usual `~k`.
- A `lpattern`, `cpattern`, `curvepattern` or `mirror` whose seed is an intersect is `invalidValue`: copies of the tool elsewhere would keep only what lies inside all of them. Pattern the bodies instead.

```json
{"type": "extrude", "id": "F4", "op": "intersect", "sketch": "F3", "end": "blind", "depth": 20, "flip": true}
```

On a box 20 x 10 x 10 made by `F2` on the same plane, a circle of radius 4 in the middle leaves the cylinder of radius 4 and height 10 (volume pi 4² 10 = 502.65), with the faces `F2.C0`, `F2.C1` (the box's ends) and `F4.S.e1` (the tool's wall).

Every feature of this chapter that combines with the body also reads the fuzzy-boolean fields `tolerance` and `autoFuzzy`; they are described in [features](features.md#fields-every-feature-reads). A boolean that cannot be completed is `booleanFailed`, and a result whose volume is impossible for its operands is `booleanVolumeMismatch`; in both cases the body is left as it was.

## extrude

Sweeps the profile of a sketch along its normal.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketch` | feature id | required | The sketch. A missing or unknown sketch is `missingSketch`. |
| `op` | string | `"add"` | See above. |
| `end` | string | `"blind"` | The end condition (table below). |
| `depth` | number or expression | `0` | Length in mm. Zero or negative is clamped to `1e-6` (a sliver, not a usable solid), and a `blind` or `mid` extrude says so with the warning `extrudeZeroDepth {depth, built, hint}`; give a non-zero depth, or drop the feature. |
| `flip` | boolean | `false` | Extrude against the sketch normal. |
| `draft` | number or expression | none | Taper angle in degrees; the profile shrinks towards the end. `draftOut` reverses it. |
| `draftOut` | boolean | `false` | Taper outwards. |
| `twist` | number or expression | `0` | Degrees of rotation over the whole depth, counter-clockwise about the sketch normal. Not combinable with `draft` or `upToNext` (`draftUnsupported`). |
| `twistCentre` | `[x, y]` | sketch origin | The axis of the twist, in sketch coordinates. |
| `regions` | list of entity ids | all regions | Selects which closed regions are swept (see below). |
| `thin` | object | none | Sweeps a wall around the profile curves instead of the filled regions (see below). |
| `endRef` | see below | none | The target of `upToFace`, `offsetFromFace` and `upToPoint`. |
| `offset` | number or expression | `0` | `offsetFromFace`: distance from the face along its outward normal. |
| `strictEnd` | boolean | `false` | Report an unreachable end condition as an error instead of falling back. |
| `body` | string | none | Name of the new body (with `op: "newBody"`). |
| `target` | selection or list | none | The bodies an `add`, `cut` or `intersect` acts on, as `{"body":"A"}` or `{"face":"F2.C1"}` (a list acts on each; `{"face": .., "at": [x, y, z]}` picks the piece under the point of a face a later feature cut in pieces, which the bare old name selects all of: see [split](features-edits.md#split)). The named bodies take the boolean together: a cut cuts each of them it reaches, an add joins the tool once, to each named body it meets (bodies it joins become one body, with the name of the oldest), and the other bodies stay as they are. A body an earlier cut split in pieces is still one body: every piece keeps its name, so `{"body":"A"}` is all of the pieces (a cut reaches each, an add is not repeated per piece). In a document without `"bodyRules": 2` only one piece of a split body keeps the name; when that piece is smaller than a piece without it, a target by the name is refused with `ambiguousBody` (`candidates`, `detail`, `hint`) rather than applied to what may be a chip of the body. The result's volume is checked against the part before and the tool (a cut removes at most the tool, an add adds at most it); outside that, `booleanVolumeMismatch` and nothing changes. Without it a cut reaches every body it meets. A name that does not exist is refused with the names that do; a cut that reaches none of the named bodies is `cutNoEffect`; with `op: "newBody"` it is `invalidValue`. `extrude`, `revolve`, `loft`, `sweep` and `hole` take it. |

End conditions:

| `end` | Extent |
|---|---|
| `blind` | `depth` along the normal (or against it with `flip`). |
| `mid` | `depth` in total, centred on the sketch plane. |
| `through` | Through the whole body: from the sketch plane for a length computed from the body's extent. On an empty body 1000 mm. |
| `throughBoth` | Through the whole body on both sides. On an empty body 1000 mm each way. |
| `upToNext` | To the next face of the body: the tool is a through tool trimmed by the body. With no body: `nothingToCut`. No face to stop at: `upToNextNone`; an add that never meets the body: `upToNextOpen`. |
| `upToFace` | To a planar face named by `endRef`. |
| `offsetFromFace` | To the plane of a face moved by `offset` along the face's outward normal (negative moves into the material). |
| `upToPoint` | To the plane through a point, parallel to the sketch plane. |
| any other | `unknownEnd` with `params.end` holding the value. |

The direction of a `cut` is reversed first: a cut goes against the sketch normal unless `flip` is set, so a sketch on the top face cuts into the material. A cut that runs the wrong way removes nothing and reports `cutNoEffect`.

The face names are `C0` for the cap whose outward normal opposes the sketch normal and `C1` for the other, and `S.<entity>` for the wall made from each profile entity. A profile with several regions numbers them `~1`, `~2`. After a cut, the faces left in the body are the tool's: the floor of a blind pocket cut from a top face is `C0`.

Appended to the plate of [the overview](overview.md) (a sketch on its top face, then the cut):

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "c", "x": 20, "y": 10}],
    "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 4}], "constraints": []
  },
  {"type": "extrude", "id": "F4", "op": "cut", "sketch": "F3", "end": "blind", "depth": 4}
]
```

Run result: no errors; 8 faces, volume 7798.9381 mm³. The pocket faces are `F4.C0`, `F4.S.e1`.


`flip`, `mid` and `through`, applied to the plate rectangle (the sketch lies in z = 0 with normal +z):

| Feature fields | z range of the plate |
|---|---|
| `"end": "blind", "depth": 10` | 0 to 10 |
| `"end": "blind", "depth": 10, "flip": true` | -10 to 0 |
| `"end": "mid", "depth": 10` | -5 to 5 |
| `"end": "through"` | 0 to 1000 |
| `"end": "throughBoth"` | -1000 to 1000 |
| `"end": "blind", "depth": 0` | 0 to 0.000001 |

### Taper and twist

`draft` tapers the walls inwards by the given angle; `draftOut: true` tapers outwards. A taper that closes the profile before the depth is reached is `draftTooLarge`. For a profile made of one circle (a cone) the error carries `maxHeight`, the depth at which the taper closes to a point, and a successful drafted extrude of such a profile adds `limits: [["F2", {"maxHeight": h}]]` to the regen reply so an editor can limit its depth field. A depth equal to `maxHeight` builds a cone with one apex and no top cap. A drafted extrude with `end` `mid` or `throughBoth` is not built: it fails with the code `notImplemented` (`what`: `mid-plane drafted extrude (boolean unite)`).

Added after the rectangle sketch `F1` of the plate (without its extrude):

```json
{"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10, "draft": 5}
```

Run result: no errors; 6 faces, volume 7485.2737 mm³. The 40 x 20 face at the sketch plane shrinks towards the top; box [0,0,0] to [40,20,10].


`twist` turns the profile as it extrudes. The side faces are screw surfaces (exact cylinders for circles about the axis, fitted B-splines otherwise); the volume stays area times depth.

Likewise:

```json
{"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10, "twist": 45}
```

Run result: no errors; 6 faces, volume 8000 mm³. The twisted prism keeps the volume of the straight one (40 x 20 x 10 = 8000).


### End references

`endRef` names the target of `upToFace` and `offsetFromFace` (a face) and `upToPoint` (a point).

| End | Forms of `endRef` |
|---|---|
| `upToFace`, `offsetFromFace` | `{"kind": "face", "id": "F4.C0", "at": [x, y, z]}` or the bare face id `"F4.C0"`. `at` is a point on the face: it lets the kernel find the face again if its name has changed (warning `endRefRelinked`). |
| `upToPoint` | `[x, y, z]`, `{"kind": "point", "at": [x, y, z]}` or `{"kind": "vertex", "faces": ["F2.C1", "F2.S.e4", "F2.S.e1"], "at": [x, y, z]}` (the vertex shared by the faces, nearest to `at`). |

The target face must be planar. A plane slanted against the sketch is supported: the tool is trimmed by a boolean and the new end face takes the name of the cap it replaces. Non-planar targets are `upToFaceUnsupported`. A missing or unresolved `endRef` is `missingReference` with `params.field: "endRef"`.

When the end cannot be reached (`upToFaceBehind`: the face is not ahead of the whole profile; `upToFaceOutside`: the face does not cover the profile; `upToFaceUnsupported`; `upToPointBehind`), the feature does not fail. It runs as a blind extrude of `depth` and the reply carries a warning `endConditionFallback {end, reason, fallback: "blind", depth}`. With `"strictEnd": true` the reason becomes the error instead. A missing `endRef` is never downgraded.

Two discs of radius 20, one on the front plane (z 0 to 10) and one above it on a plane at z = 30 (z 30 to 35). `F5` is a small circle on the top face of the lower disc; the rod will start there and end at the underside of the upper disc:

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"},
      "points": [{"id": "c", "x": 0, "y": 0}],
      "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 20}], "constraints": []
    },
    {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10},
    {
      "type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "front"},
      "offset": 30
    },
    {
      "type": "sketch", "id": "F3", "plane": {"kind": "feature", "id": "P1"},
      "points": [{"id": "c", "x": 0, "y": 0}],
      "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 20}], "constraints": []
    },
    {"type": "extrude", "id": "F4", "op": "add", "sketch": "F3", "end": "blind", "depth": 5},
    {
      "type": "sketch", "id": "F5", "plane": {"kind": "face", "id": "F2.C1"},
      "points": [{"id": "c", "x": 0, "y": 0}],
      "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 4}], "constraints": []
    }
  ]
}
```


Appended to that document:

```json
{
  "type": "extrude", "id": "F6", "op": "add", "sketch": "F5", "end": "upToFace",
  "endRef": {"kind": "face", "id": "F4.C0"}
}
```

Run result: no errors; 7 faces, volume 19854.8656 mm³. The rod runs from z = 10 to the underside of the upper disc at z = 30 and joins the two discs: pi 20² 15 + pi 4² 20 = 19854.8656.


With a target that is behind the sketch (the bottom face of the lower disc), the extrude falls back to its `depth`:

```json
{
  "type": "extrude", "id": "F6", "op": "add", "sketch": "F5", "end": "upToFace", "endRef": "F2.C0",
  "depth": 3
}
```

Run result: no errors; warnings `F6`: `endConditionFallback` `{"end":"upToFace","reason":"upToFaceBehind","fallback":"blind","depth":3}`; 8 faces, volume 19000.3524 mm³. The rod is a blind extrude of 3 mm.


### Selecting regions

By default all closed regions of the sketch are swept. `regions` is a list of sketch entity ids; a region is selected when any listed id is a segment of its outer boundary. A selected region keeps its holes; an id that bounds a hole (a circle inside a rectangle) selects that hole as a disc. Names are numbered as if the selection were the whole sketch. Errors: `extrudeRegionUnknown {ids}` (ids that are not entities of the sketch), `extrudeRegionNone {regions}` (an empty list, or ids that bound no region), `invalidValue {field: "regions"}` (not a list of strings). `revolve` takes the same field.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 40, "y": 0},
        {"id": "c", "x": 40, "y": 20},
        {"id": "d", "x": 0, "y": 20},
        {"id": "h", "x": 60, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"},
        {"type": "circle", "id": "e5", "c": "h", "r": 6}
      ],
      "constraints": []
    },
    {
      "type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 4,
      "regions": ["e5"]
    }
  ]
}
```

Run result: no errors; 3 faces, volume 452.3893 mm³. Only the disc is built: `F2.C0`, `F2.C1`, `F2.S.e5`.


### Thin walls

`thin` sweeps a wall around the curves of the profile. An open chain gives a wall in one step; a closed loop gives a hollow wall.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `thickness` | number or expression | `1` | Wall thickness; must be above 0. |
| `side` | string | `"inside"` | `inside`, `outside`, `both` or `mid` (centred). Closed loops are oriented counter-clockwise; for an open chain `inside` is the left of the direction that turns counter-clockwise. |
| `thickness2` | number or expression | `thickness` | Thickness on the second side, for `both`. Zero or more. |
| `ends` | string | `"flat"` | `flat` or `round` (half-disc caps on an open chain). |
| `cornerStyle` | string | `"mitre"` | `mitre` (also spelt `miter`) or `round`. |
| `enabled` | boolean | `true` | `false` keeps the settings but switches the wall off. A `null` or `false` `thin` is off too. |

Offsets are exact for lines, arcs and circles and fitted (within 1e-5) for ellipses and splines. Errors: `thinTooThick {limit, minRadius, maxThickness, thickness, face}` when the offset passes a centre of curvature or a short segment is eaten; `invalidValue {field}` with `thin.thickness`, `thin.side`, `thin.ends` or `thin.cornerStyle`. `thin` also works on `revolve`. It is not available on `sweep`, `loft` or `hole`.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"}
      ],
      "constraints": []
    },
    {
      "type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 4,
      "thin": {"thickness": 2, "side": "mid"}
    }
  ]
}
```

Run result: no errors; 8 faces, volume 240 mm³. The 2 mm wall along the L-shaped chain has the faces `F2.C0`, `F2.C1`, `F2.S.e1.W1`, `F2.S.e2.W1`, `F2.S.e2.E1`, `F2.S.e2.W0`, `F2.S.e1.W0`, `F2.S.e1.E0`.


### Separate bodies

A second block next to the plate, as its own body (appended to the plate):

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "std", "id": "front"},
    "points": [
      {"id": "a", "x": 60, "y": 0},
      {"id": "b", "x": 80, "y": 0},
      {"id": "c", "x": 80, "y": 20},
      {"id": "d", "x": 60, "y": 20}
    ],
    "entities": [
      {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
      {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
      {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
      {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
    ],
    "constraints": []
  },
  {
    "type": "extrude", "id": "F4", "op": "newBody", "body": "Block", "sketch": "F3", "end": "blind",
    "depth": 5
  }
]
```

Run result: no errors; 12 faces, volume 10000 mm³. The block is a second body next to the plate: 8000 + 2000 = 10000.


### Errors of extrude

| Code | When |
|---|---|
| `missingSketch` | `sketch` names no regenerated sketch. |
| `badExpression` | A numeric field holds a bad expression. |
| `invalidValue` | A sketch point is not finite (`params.point`, `detail`, `hint`); bad `regions`, `thin` or `body` values. |
| `noClosedProfile` | The sketch has no closed region (an open chain, no curves, construction only). |
| `unknownEnd` | `end` is not one of the names above. |
| `missingReference` | An end condition needs a reference that is missing or does not resolve. |
| `nothingToCut` | A cut, or `upToNext`, with no body. |
| `cutNoEffect` | A cut removed nothing. |
| `upToNextNone`, `upToNextOpen` | `upToNext` found no face to stop at. |
| `upToFaceBehind`, `upToFaceOutside`, `upToFaceUnsupported`, `upToPointBehind` | With `strictEnd`; otherwise warnings (see above). |
| `extrudeRegionUnknown`, `extrudeRegionNone` | Bad `regions`. |
| `thinTooThick` | The wall is too thick for the profile. |
| `draftTooLarge`, `draftUnsupported` | A taper that closes, or `twist` with `draft`. |
| `booleanFailed`, `booleanVolumeMismatch` | The boolean with the body failed. |

## revolve

Sweeps the profile about an axis.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketch` | feature id | required | The profile sketch. |
| `axis` | string or object | required | A line entity of the profile's own sketch, by id (it may be a construction line), or a line of another sketch as `{"sketch": "<sketch id>", "id": "<line id>"}` (entity ids restart in each sketch, so the owner is named). Its direction is from `p1` to `p2`. Any other form, an unknown sketch or an unknown line is `missingAxis`. |
| `op` | string | `"add"` | See above. |
| `angle` | number or expression | `360` | Degrees; positive turns right-handed about the axis direction, negative the other way; 360 or more is a full turn. Zero is `invalidValue`. |
| `end` | string | | Only `mid` is read: the sweep is centred on the sketch plane. |
| `flip` | boolean | `false` | Reverses the direction of the sweep. |
| `regions`, `thin`, `body` | | | As for `extrude`. |

A profile must lie on one side of the axis: a region that crosses it is `profileCrossesAxis`. A revolve cut does not reverse its direction (unlike an extrude cut).

Faces: `S.<entity>` for each profile entity; `C0` (at the start, in the sketch plane) and `C1` (at the end) for a partial turn. A full turn has no caps.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "o", "x": 0, "y": 0},
        {"id": "p", "x": 0, "y": 20},
        {"id": "a", "x": 5, "y": 0},
        {"id": "b", "x": 15, "y": 0},
        {"id": "c", "x": 15, "y": 20},
        {"id": "d", "x": 5, "y": 20}
      ],
      "entities": [
        {"type": "line", "id": "ax", "p1": "o", "p2": "p", "construction": true},
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    }
  ]
}
```


The profile above is a rectangle from x = 5 to 15 and y = 0 to 20 and a construction line `ax` on the Y axis. Appended:

```json
{"type": "revolve", "id": "F2", "op": "add", "sketch": "F1", "axis": "ax", "end": "blind", "angle": 360}
```

Run result: no errors; 4 faces, volume 12566.3706 mm³. A tube with outer radius 15 and inner radius 5 and height 20: volume pi (15² - 5²) 20 = 12566.3706. Faces `F2.S.e1`, `F2.S.e2`, `F2.S.e3`, `F2.S.e4`; no caps for a full turn.


```json
{"type": "revolve", "id": "F2", "op": "add", "sketch": "F1", "axis": "ax", "angle": 90}
```

Run result: no errors; 6 faces, volume 3141.5927 mm³. A quarter of the tube, with faces `F2.C0`, `F2.C1`, `F2.S.e1`, `F2.S.e2`, `F2.S.e3`, `F2.S.e4`.


The axis can be drawn in a different sketch. With the construction line `ax` moved into its own sketch `F0` (the same plane, a line from (0, 0) to (0, 20)) and left out of `F1`:

```json
{"type": "revolve", "id": "F2", "op": "add", "sketch": "F1", "axis": {"sketch": "F0", "id": "ax"}, "angle": 360}
```

Run result: no errors; 4 faces, volume 12566.3706 mm³, the same tube as with the axis inside `F1`. The axis line is read at its solved position in `F0` and placed by `F0`'s plane. `surfaceRevolve` takes the same forms.


Moving the profile points `a` and `d` to x = -5 puts the profile on both sides of the axis:

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "o", "x": 0, "y": 0},
        {"id": "p", "x": 0, "y": 20},
        {"id": "a", "x": -5, "y": 0},
        {"id": "b", "x": 15, "y": 0},
        {"id": "c", "x": 15, "y": 20},
        {"id": "d", "x": -5, "y": 20}
      ],
      "entities": [
        {"type": "line", "id": "ax", "p1": "o", "p2": "p", "construction": true},
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "revolve", "id": "F2", "op": "add", "sketch": "F1", "axis": "ax", "angle": 360}
  ]
}
```

Run result: errors `F2`: `profileCrossesAxis`; no solid body.


Errors: `missingSketch`, `missingAxis`, `profileCrossesAxis`, `noClosedProfile`, `invalidValue` (angle 0), `nothingToCut`, `badExpression`, and the boolean errors of `extrude`.

## sphere

A ball. It needs no sketch.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `center` | `[x, y, z]` | `[0, 0, 0]` | The centre, each component a number or expression. |
| `radius` | number or expression | `0` | Must be above 0, otherwise `invalidValue` with a `detail`. |
| `op` | string | `"add"` | `add`, `cut`, `newBody` or `intersect` (see [above](#operations-and-the-body)). |
| `body` | string | none | Name of the body, with `newBody`. |

The poles lie along +Y. The single face is `S.e1`.

```json
{
  "format": "ck-part", "version": 1,
  "features": [{"type": "sphere", "id": "F1", "op": "add", "center": [0, 0, 0], "radius": 10}]
}
```

Run result: no errors; 1 face, volume 4188.7902 mm³. One spherical face, `F1.S.e1`; the volume is 4/3 pi 10³ = 4188.7902.


## subd

A SubD (Catmull-Clark subdivision) solid, or with `op: "surface"` a sheet. The cage, a control net of points and
faces, is what you edit and what the document stores. The kernel makes the B-rep from the cage at every regeneration, as B-spline faces.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `cage` | `{points, faces, faceIds?, nextFaceId?, splitFrom?}` | required | `points`: `[[x, y, z], ...]`. `faces`: lists of 3 or more point numbers, counter-clockwise seen from outside. Two faces on an edge run opposite ways along it. A solid needs a closed cage (every edge on two faces); a sheet (`op: "surface"`) also takes an open one, whose edges with one face are its boundary and stay sharp (a crease). `faceIds` (optional): a stable id per face, whole numbers, all different; it names the converted faces (see [face names](#subd-face-names)). `nextFaceId` (optional): the next id to give out, above every id. `splitFrom` (optional): `[[child, parent], ...]`, faces split off another face; read by `refDiff`, not by the conversion. The cage helpers keep all three. |
| `creases` | `[[a, b], [a, b, s], ...]` | none | `[a, b]` is a crease: the edge stays sharp. `[a, b, s]` is semi-sharp with sharpness `s` above 0: sharp for `s` subdivision steps, then smooth (fractions blend). |
| `corners` | `[i, ...]` | none | Points that stay where they are. |
| `level` | whole number 1..4 | `1` | Catmull-Clark steps before conversion. Each quad of that level becomes one face: a quad of the cage gives 4^level faces, an n-sided face gives n * 4^(level-1). |
| `fit` | string | `"auto"` | How the approximated faces are fitted: `tangent` (edge curves end in the limit tangent plane at smooth points, inner points also follow the limit tangent across edges: usually smaller normal jumps, larger deviation), `closest` (positions only: smaller deviation) or `auto` (both are made; tangent is kept when its normal jump is smaller and its deviation at most twice closest's). The result's `fit` says which was used. |
| `op` | string | `"add"` | `add`, `cut`, `newBody` or `intersect` (see [above](#operations-and-the-body)); or `surface`: the result is a sheet in `surfaces` (named by the feature id), not combined with the body. Like other sheets (a surface loft), it is not put through the solid check after regeneration. |
| `body` | string | none | Name of the body, with `newBody`. |
| `symmetry` | object | none | The cage holds one half; the kernel mirrors it before converting. `{plane, tolerance}` with a `std` plane, a plane feature or a planar face of the solid (faces of sheets in `surfaces` are not found) (default the Y = 0 plane, also taken for `symmetry: true`, `{"kind": "std", "id": "xz"}`: car axes, X along the length, Z up), or `{origin: [x, y, z], normal: [x, y, z], tolerance}`. Points within `tolerance` (default 0.001 mm) of the plane are the seam: moved onto it and shared by both halves. They must lie along the half's open edge: a half that touches the plane at one point only is refused. Every other point gets a mirror image, every face a mirrored face, and creases and corners are mirrored. |
| `thickness` | object | none | `{t, side}`: a solid panel from an open cage (the sheet). An inner skin is fitted so that its limit surface lies `t` from the sheet's along the limit normal, on the back of the faces (`side: "back"`, default) or the front; a wall joins the two boundaries; the boundary loops and the wall edges at outline corners are creased. `op` is then `add`, `cut` or `newBody` (`surface` is refused). The report carries the measured range `thicknessMin` .. `thicknessMax` (inner limit points against the outer limit surface along its normal, (2^4 + 1)^2 samples per cage quad), `thicknessSamples`, `innerFitResidual` and `skinFaces`. Refused with the numbers: a closed cage, `t` not above 0, a cage of more than about 37 000 faces, and a sheet that bends tighter than `t` on the thickness side (the inner skin folds or shrinks below a fifth of the sheet's area somewhere). Only the cage points' limit points are fitted, so the thickness is near-constant where the cage has no extraordinary points; next to one it can thin: on an open box (valence-3 corners) the skin measured 0.92 t to 0.93 t there at every cage density (a closest-point check agrees), which the reported range shows. Not detected: two parts of the sheet closer than `t` to each other (a spiral, a clip whose arms nearly touch): the skins overlap there. Faces are numbered sheet first, then the inner skin, then the wall (with `faceIds`: `S<key>`, `Si<key>`, `Sw<key>e<k>`); the report's `cage` is the sheet, its `faces` count the solid's. |
| `source` | object | none | Not read by the kernel: where the cage came from, for the app's "Rebuild from sections" (`{kind: "sections", sections: [{sketch}], pointsPerSection, interpolate, spacing}`). Rebuilding replaces the cage, hand edits included. |

How the faces are made:

- **Regular quads.** A quad whose four corners are smooth points with four edges each, with no sharp edge in its
  3 x 3 neighbourhood, gets the bicubic B-spline patch of its 16 surrounding points. That patch is the
  Catmull-Clark limit surface there, exactly.
- **Quads at creases and the open boundary.** A quad whose corners are regular for their kind (smooth with four
  edges; a point of the open boundary with two faces; a point of a crease inside, with the crease running straight
  through it; a tagged corner of the open boundary with one face) also gets the exact bicubic: the control points
  across the crease are reflected (`2 P_edge - P_inner`). Creases must be full creases; a semi-sharp edge keeps its
  quads fitted, and so does the turn of a crease (the corner of an L), which the crease rule rounds.
- **Face numbers.** Because more faces are exact, `evRefine` can refine a different set of faces next to creases and
  the open boundary than earlier versions did, so the `<id>.S<n>` numbers of such a cage (one with extraordinary
  points near a crease or the boundary) can change. No shipped example refers to SubD faces by name.
- **All other quads.** These are the quads next to a point with other than four edges, a semi-sharp edge, an
  untagged corner of the boundary or a corner with more faces. They get a bicubic patch fitted by least squares to
  limit points:
  - Each edge curve is shared with the neighbouring face, so the faces meet without gaps (G0).
  - With the tangent fit, the curves at a smooth point end in its limit tangent plane, and across smooth edges the
    fit also follows the limit surface's tangent. The normals stay close there, but they are not equal.
- **Measured, not assumed.** The deviation of these faces is measured against limit points on a grid twice as fine
  as the fit, and reported.

Raising `level` makes the approximated regions smaller.

<a id="subd-face-names"></a>**Face names.** How the converted faces are named depends on whether the cage has `faceIds`:

- **Without `faceIds`** (every document made before them): `<id>.S<n>`, `n` the face's position, in cage face order;
  with `symmetry` the mirrored half's faces follow the given half's. An edit that adds or removes cage faces (an
  edge loop, an extrusion, a deleted face) renumbers every face after it, so a reference by name can end up on
  another face. These names are unchanged: such a document regenerates with exactly the names it had.
- **With `faceIds`**: `<id>.S<key>.<sub>`. `key` is the cage face's id (`F2.S7.0`); `m<id>` for the mirror image of
  face `id` with `symmetry` (`F2.Sm7.0`); with `thickness`, `i<key>` for the inner skin's copy of a face and
  `w<key>e<k>` for the wall quad along the open edge that starts at corner `k` of face `key`. `sub` numbers the faces
  made from that cage face: its quads at the converted level in order (child `k` of a quad is the one at its corner
  `k`, level by level; an n-sided face's corner quads first), each followed by the faces `evRefine` makes inside it.
  A face keeps its name while its cage face keeps its id, and keeps its shape while the cage round it does: an edge
  loop, an extrusion or a deleted face elsewhere, symmetry added, or a rebuild from sections of the same grid leave
  the names and patches of the faces whose neighbourhood they do not touch exactly as they were. Changing `level`
  changes `sub` (the cage face ids stay). The default ids are `0..n-1`: the cage helpers start from them on the first
  edit that adds or removes faces, so an old document's SubD faces are renamed once then (`refDiff` with `repair`
  relinks the references to the faces that did not change).
- The cage helpers in `packages/part-model/src/subd.ts` carry the ids: a face that stays keeps its id; a new face gets
  a fresh one (never one given out before); `insertEdgeLoop` and `splitFace` keep a split face's id on one half and
  record the other in `splitFrom`; `deleteFaces` drops the id and refuses to delete a face other features refer to
  (`subdFaceRefs`), with a `subdInvalid`-shaped error and a hint.
- A reference to a face whose cage face is no longer in the cage fails with `missingReference`: `ref`, `subdFace`
  (the key), `candidates` (faces of cage faces that remain) and a hint that says the cage face was deleted.
- `refDiff` reports the cage faces an edit split or removed (by `faceIds` and `splitFrom`): `subdFaces: [{feature,
  face, splitInto: [ids]}, {feature, face, removed: true}]`. A warning on a reference into such a face carries the
  same object as `subd`; a reference that still resolves to a face of the same shape on a split cage face is flagged
  `referenceSplit` (the face it means may now be one of the new ones).

The regen result carries one entry per `subd` feature in `subd`: `{id, level, fit, faces, exactFaces, maxDeviation,
normalDeviation, normalJumpDeg, worstFace, cage}`, plus `open: true` for an open cage, `halfFaces` and `seamPoints`
with `symmetry` (`cage` is then the whole, mirrored cage), and with `faceIds` `faceKeys`: the key of each face of
`cage` (`"7"`, `"m7"`).
- `maxDeviation` is in mm: the largest distance between a patch and the limit surface at the same parameters, which
  is an upper bound of the distance to the surface. It also counts the parametrisation sliding sideways along the
  surface, which does not change the shape, so it can be many times the shape error.
- `normalDeviation` is in mm: the part of that distance along the patch normal, the shape error to first order. It is
  an estimate, not a bound.
- `normalJumpDeg` is the largest angle between the normals of two faces along a smooth edge.

Errors: `subdInvalid` with a `detail` and a `hint`, for any of:
- a malformed cage, an edge with more than two faces, or an open cage with `add`, `cut` or `newBody` (the hint
  points to `op: "surface"`);
- with `symmetry`: a half with points on both sides of the plane, a seam point that is not on an open edge of the
  half, an edge in the plane that already has two faces, a face in the plane, or a plane that cannot be found (the
  detail names the points);
- faces that run the same way along an edge;
- a level outside 1..4;
- more than 400 000 faces.

An open all-quad grid (a body panel) with its outline corners tagged converts with every face exact: on a crowned
1000 x 600 mm panel cage of 6 x 4 quads (`crates/ck-model/tests/subd.rs`) `exactFaces` equals `faces` at levels 1
to 3, the exact patches lie within 5e-13 mm of independently sampled limit points, and the sheet's area equals the
limit surface's (extrapolated) to 1e-10. With the corners left untagged they round off (crease points), and the corner quads measured
`maxDeviation` 0.14 mm, `normalDeviation` 0.00047 mm, normal jump 0.0077 deg. The tangent fit is worse on a regular
boundary than `closest` (1.2e-3 mm on the same panel's fitted corner quads). A thickened panel (closed cage) has
its quads at the creased boundary loops exact too; 248 of 272 faces on that panel at level 1, the rest are next to
the outline corners, where three faces meet. A thickened open cage can be up to about 8 % thinner than the set thickness next to a point of the cage where three
faces meet (such as the corner of a box-like panel), whatever the cage density; the reported thickness range shows it.
With `thickness` the same panel measured 0.99970 .. 1.00026 mm at `t: 1`, 2.99909 .. 3.00077 mm at `t: 3` (back) and
1.99939 .. 2.00052 mm at `t: 2` (front); every converted face was within 1e-12 mm of the limit surface, and the
volume was area x t to within the curvature term (-4.1e-4 x t per mm on the back of this crown, +4.1e-4 on the
front). A flat sheet thickens into a box of exactly area x t. The panel helpers in `packages/part-model/src/subd.ts` (`sectionCage`, `interpolateCage`,
`mirrorCage`, `checkCage(c, {open: true})`) make such cages from section curves.

`evRefine` (whole number 0..4, default 2) makes that many extra subdivision steps, but only inside the approximated
faces round extraordinary points, and only where every neighbour is exact or refined too. Each step makes three of
the four new quads exact and halves the approximated region. Coarse faces meet the finer ones along split edges, and
the solid stays one valid shell. The reply's `faces` and `exactFaces` count the faces after refinement.

A stateless request draws a cage without making a B-rep: `{type:"subdMesh", cage, creases?, corners?, symmetry?,
steps?}` (`symmetry` with a `std` plane or `origin` and `normal`, mirrored as in the feature). It
returns the limit surface as a triangle mesh: `steps` (1..6, default 3) Catmull-Clark steps with every point moved to
its limit position. The reply is `{positions, normals, indices, triangles, points}`, flat number arrays. Normals are
averaged from the triangles.

```json
{
  "format": "ck-part", "version": 1,
  "features": [{"type": "subd", "id": "F1", "level": 1,
    "cage": {"points": [[-10,-10,-10],[10,-10,-10],[-10,10,-10],[10,10,-10],[-10,-10,10],[10,-10,10],[-10,10,10],[10,10,10]],
             "faces": [[0,2,3,1],[4,5,7,6],[0,1,5,4],[2,6,7,3],[0,4,6,2],[1,3,7,5]]}}]
}
```

Run result: no errors; 24 faces (none exact: every quad of a cube cage after one step touches an extraordinary point), volume 2614.94 mm³ with the tangent fit chosen by `auto`. The limit surface encloses about 2620.41 mm³ (extrapolated from subdivided limit points); `maxDeviation` is about 0.05 mm. At `level: 2` the 96 faces (24 exact) enclose 2620.16 mm³ with the tangent fit, or 2620.44 mm³ with `fit: "closest"`.

## sweep

Moves the profile along a path.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketch` | feature id | required | The profile. It must lie on a plane perpendicular to the path at its start: `sweepProfileNotNormal` otherwise. |
| `path` | reference | required | `{"kind": "sketch", "id": "F1"}` for an open chain of lines and arcs in a sketch, or a `sketch3d` that holds one spline or an open chain of lines and arcs in space (a tube bent in several planes); or `{"kind": "curve", "id": "F5"}` for a helix or another curve feature. A missing or unusable path is `missingPath`. |
| `op` | string | `"add"` | See above. A sweep cut is not reversed. |
| `target` | selection or list | none | The bodies a sweep `add` or `cut` acts on; see `target` under extrude. |
| `twist` | number or expression | `0` | Degrees of rotation of the profile along the path. |
| `guides` | list of curve references | none | Guide curves (`{"kind": ...}` with `sketchCurve`, `edge` or `curve`) that the profile follows. |
| `guideMode` | string | `"scale"` | `scale`, `turn` or `stretch`. |
| `surface` | boolean | `false` | A sheet sweep. Not built: the error code is `notImplemented` (`what`: `surface sweep (open profile -> sheet body)`). |
| `body` | string | none | Name of the new body. |

The path is walked from its free end. Consecutive path pieces must be joined end to end; corners between two lines are mitred. A corner between a line and an arc, or two arcs, that is not tangent is not built (`notImplemented`, `what`: `mitre joint other than line-line (turn < 166 deg)`); make the arc tangent.

Faces: `C0` and `C1` for the profile ends and `S.<profile entity>` for the surface swept by each profile entity. A side face is split `~1`, `~2`, ... along the pieces of the path.

A path of several pieces need not lie in one plane: a `sketch3d` chain of `line` and `arc` entities bends in space (injection lines, hoses, a tube bender's output). A 3D `arc` (`c`, `p1`, `p2`) is the shorter arc from `p1` to `p2` about `c`, in the plane of the three points; a half circle has no plane of its own (`sweepPathInvalid`), so a 180 degree bend is drawn as two arcs. Every piece carries the profile by its own rigid motion: a translation along a line, a rotation about an arc's axis (the normal of its plane). With tangent joints this is the rotation-minimizing frame of the path, so the profile does not twist; a circle gives straight cylinders and torus pieces. The body of a multi-piece sweep is returned only when its volume equals the sum the profile sweeps along the pieces (area times the distance its centroid travels; for a circle of radius r on a centre line of length L, pi r² L). A path that comes closer to itself than the profile is wide, so that the body would run into itself, is refused (`sweepPathInvalid`, naming the two pieces); a mitre between two short lines whose planes cross inside the profile is refused the same way. `pipe` (a tube of `radius`, optional `wall`) takes the same paths and builds its circle square to the path start.

A circle swept along a path made of a line, an arc and a line (a handle). The document is complete:

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "F1", "name": "Handle path", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "p1", "x": 0, "y": 0},
        {"id": "p2", "x": 0, "y": 14},
        {"id": "p3", "x": 30, "y": 14},
        {"id": "p4", "x": 30, "y": 0},
        {"id": "p5", "x": 15, "y": 14}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "p1", "p2": "p2"},
        {"type": "arc", "id": "e2", "c": "p5", "p1": "p3", "p2": "p2"},
        {"type": "line", "id": "e3", "p1": "p3", "p2": "p4"}
      ],
      "constraints": []
    },
    {
      "type": "sketch", "id": "F2", "plane": {"kind": "std", "id": "top"},
      "points": [{"id": "c", "x": 0, "y": 0}],
      "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 3.5}], "constraints": []
    },
    {"type": "sweep", "id": "F3", "op": "add", "sketch": "F2", "path": {"kind": "sketch", "id": "F1"}}
  ]
}
```

Run result: no errors; 5 faces, volume 2891.1061 mm³. The caps are `F3.C0` and `F3.C1`; the three path pieces (line, arc, line) give three side faces named after the profile circle `e1`: `F3.S.e1~1`, `F3.S.e1~2`, `F3.S.e1~3`.

A tube bent in two planes: up 40, a 90 degree bend of radius 10 over to +X, along +X 30, a 90 degree bend of radius 10 in another plane (from +X towards (0, 0.6, -0.8)), then 40 sideways and down. The profile, a circle of radius 3, lies on the front plane, square to the path at its start:

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch3d", "id": "P",
      "points": [
        {"id": "a", "x": 0, "y": 0, "z": 0},
        {"id": "b", "x": 0, "y": 0, "z": 40},
        {"id": "k1", "x": 10, "y": 0, "z": 40},
        {"id": "c", "x": 10, "y": 0, "z": 50},
        {"id": "d", "x": 40, "y": 0, "z": 50},
        {"id": "k2", "x": 40, "y": 6, "z": 42},
        {"id": "e", "x": 50, "y": 6, "z": 42},
        {"id": "f", "x": 50, "y": 30, "z": 10}
      ],
      "entities": [
        {"type": "line", "id": "l1", "p1": "a", "p2": "b"},
        {"type": "arc", "id": "r1", "c": "k1", "p1": "b", "p2": "c"},
        {"type": "line", "id": "l2", "p1": "c", "p2": "d"},
        {"type": "arc", "id": "r2", "c": "k2", "p1": "d", "p2": "e"},
        {"type": "line", "id": "l3", "p1": "e", "p2": "f"}
      ],
      "constraints": []
    },
    {
      "type": "sketch", "id": "F2", "plane": {"kind": "std", "id": "front"},
      "points": [{"id": "c", "x": 0, "y": 0}],
      "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 3}], "constraints": []
    },
    {"type": "sweep", "id": "F3", "op": "add", "sketch": "F2", "path": {"kind": "sketch", "id": "P"}}
  ]
}
```

Run result: no errors; 7 faces, volume 3998.4411 mm³ (pi 3² (110 + 10 pi)). Faces `F3.C0`, `F3.C1` and `F3.S.e1~1` to `F3.S.e1~5`: cylinders on the lines, tori on the bends. A profile anywhere along the path can be placed with a `normal` plane on the 3D sketch (`{"type": "plane", "mode": "normal", "path": "P"}`, `"atEnd": true` for the far end).


A helix as a path (a coil of wire):

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "H1", "plane": {"kind": "std", "id": "top"},
      "points": [{"id": "c", "x": 0, "y": 0}],
      "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 10}], "constraints": []
    },
    {"type": "helix", "id": "F1", "sketch": "H1", "pitch": 4, "revolutions": 5},
    {
      "type": "sketch", "id": "F2", "plane": {"kind": "std", "id": "front"},
      "points": [{"id": "c", "x": 10, "y": 0}],
      "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 1.5}], "constraints": []
    },
    {"type": "sweep", "id": "F3", "op": "add", "sketch": "F2", "path": {"kind": "curve", "id": "F1"}}
  ]
}
```

Run result: no errors; 4 faces, volume 2220.661 mm³.


Errors: `missingSketch`, `missingPath`, `sweepPathInvalid` (the path sketch is not one open chain), `sweepProfileNotNormal`, `noClosedProfile`, `nothingToCut`, `sweepFailed`, `sweepGuideMissing`, `sweepGuidesTwist` (twist with guides), `sweepGuideShort`, `sweepGuideStretchTwo` and the other guide codes, `booleanFailed`.

## loft

Joins two or more sections.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketches` | list | required | The sections, in order: sketch ids, or flat body faces as `{"kind": "face", "id": "F2.C1"}` (an optional `"at": [x, y, z]` picks the piece of a face a later feature cut in pieces). Fewer than two is `loftProfiles`. A face section is the face's outline (lines, arcs, circles, ellipses or splines); refused with `loftProfile {face, detail, hint}`: a face with holes, the same face twice in a row, two neighbouring sections that touch or cross (neither lies wholly on one side of the other's plane), and, for `add` and `newBody`, a face that looks away from the other section (the loft would run back through its own solid). A face that is not flat is `loftProfileNotPlanar`, one that does not exist `missingReference {field, name}`. Surface lofts take sketches only. Two end faces of separate blocks bridged with `op: "add"` join the blocks into one solid. |
| `op` | string | `"add"` | Ignored for `surface: true`. |
| `surface` | boolean | `false` | Build a sheet (placed in `surfaces`, not in `body`). Sections may then be open chains. |
| `guides` | list | none | Guide curves: `{"sketch": "G1", "influence": "next"}` or a bare sketch id. Only sketch guides with influence `next` are supported. |
| `centreLine` | `{"sketch": id}` | none | A planar open chain the sections follow. |
| `startNormal`, `endNormal` | number or `true` | none | Tension of the normal at the ends (`true` is 1). |
| `conditions` | list | none | End conditions, one entry per section (same length as `sketches`; `null`, a missing value or `{"type":"free"}` = free). Entry: `{"type": "free"\|"directional"\|"tangent"\|"curvature", "angle"?: degrees, "weight"?: number, "face"?: ref}`. Only the first and last entry may be non-free (an inner one is `loftConditionInterior`). `directional`: `angle` is measured from the profile plane in degrees, `0 < angle < 180`, default 90; `weight` is the tension, above 0, default 1. At 90 the rails leave the profile along its normal (identical to `startNormal` / `endNormal` with that tension). Below 90 the rails lean outward (the solid flares out of the profile), above 90 inward; the same at both ends (at the last section the rail arrives from the outside for an angle below 90). The rail tangent at an outline point is `weight * (sin(angle) * n + cos(angle) * o)`, `n` the profile normal pointing into the loft, `o` the in-plane unit normal of the outline pointing out of the section (at the last section `o` is negated, see above). `tangent` and `curvature` parse (a `face` may be given) and fail with `loftTangentEdges`. A non-free entry wins over `startNormal` / `endNormal` of the same end. Plain lofts only: with guides, a centre line or a point end it fails with `loftConditionCombo`; an angle other than 90 also needs closed sections with a smooth outline (`loftConditionCorner` at a corner). Example: `"conditions": [{"type":"directional","angle":60,"weight":1.5}, null, {"type":"directional"}]`. |
| `startTangent`, `endTangent`, `startContinuity`, `endContinuity` | | none | Tangency to the faces next to the loft ends. Not available: any value other than `false` or `null` fails with `loftTangentEdges`. |
| `connectors` | list | none | One entry per section: the start point as a fraction (0 to 1) of that section's length, or `null` for automatic. `0` is the fraction 0 (a fixed start), not automatic; a missing entry is automatic. A solid loft whose surface crosses itself is refused (`loftInvalidResult`) when `connectors` or `twist` is set, and otherwise built with the warning `loftSelfCross {detail, hint}`. |
| `railSmoothing` | `"natural"`, `"local"`, `"auto"` | `"natural"` | How the rails run through three or more sections. `natural`: the natural cubic spline (C2); with a widest middle section it bulges past it. `local`: shape-preserving rails (C1) that never leave the range of their two sections (plain lofts only: with an end condition, guides, a centre line or a point end the rails stay natural and the warning `loftRailSmoothingIgnored` says so). `auto`: natural, local when the solid leaves the sections' box by more than 6 % of the largest section's diagonal. A bulge of that size is reported in any mode as the warning `loftOvershoot {overshoot, detail, hint}` on the feature. Any other value is refused (`invalidValue`). |
| `apexTangent` | number | `1` | For a point end: 0 to 2, how wide the taper is at the apex. |
| `twist` | number (degrees) or `"auto"` | none | A twisted loft: two straight-sided sections on parallel planes, joined while the section turns about the plane normal by `twist` degrees from the first section to the second; its centre moves on the line between the two area centroids and its size changes linearly. Every corner runs on a spiral and every wall is ruled between two neighbouring spirals (no intermediate sections needed: the section at any height is exact). Each corner of the first section is paired with the corner of the second whose turn is nearest `twist` (so a square to the same square turned 30 degrees with `twist: 30` turns 30; with `twist: 120` it turns 120). `"auto"` takes the smallest turn that pairs the corners (a smooth bridge between two faces turned against each other). Sections with different corner counts are matched by splitting the longest sides. Refused with `loftFailed {detail, hint}`: a section with an arc or curved side, sections not on parallel planes or in one plane, a corner at the section centre, a twist that makes the sides cross at some height (checked on the sections), holes, guides, a centre line, end conditions, `developable` or `surface`, more than two sections, and a body whose measured volume differs from the integral of the section area (relative 1e-6). A value that is not a number or `"auto"` is `invalidValue {field: "twist"}`. Where like sections, whose corners can pair exactly, cannot turn by `twist` (the average turn differs by more than 0.5 degrees: 45 between two aligned squares builds the plain loft) the loft is built at the nearest turn that pairs them, with the warning `loftTwistSnapped {detail, hint}` naming the angles that pair. |
| `body` | string | none | Name of the new body. |

Each section must be one closed region (`loftProfile` for several, `noClosedProfile` for none). Sections whose regions have inner loops make a hollow loft: the outline loft minus the loft of the holes (matched across sections by nearest centroid); the numbers of holes must agree, otherwise `loftProfile`. The first or last section may be a sketch holding exactly one `point` entity: the loft ends in a point and has no cap there.

The face names come from the entities of the first section: `S.<entity>`, `C0` and `C1` (no cap at a point end).

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": -10, "y": -10},
        {"id": "b", "x": 10, "y": -10},
        {"id": "c", "x": 10, "y": 10},
        {"id": "d", "x": -10, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {
      "type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "front"},
      "offset": 30
    },
    {
      "type": "sketch", "id": "S2", "plane": {"kind": "feature", "id": "P1"},
      "points": [
        {"id": "a", "x": -5, "y": -5},
        {"id": "b", "x": 5, "y": -5},
        {"id": "c", "x": 5, "y": 5},
        {"id": "d", "x": -5, "y": 5}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "loft", "id": "F5", "op": "add", "sketches": ["S1", "S2"]}
  ]
}
```

Run result: no errors; 6 faces, volume 7000 mm³. A frustum: (400 + 100 + sqrt(400 x 100)) x 30 / 3 = 7000. Faces `F5.S.e1`, `F5.S.e2`, `F5.S.e3`, `F5.S.e4`, `F5.C0`, `F5.C1`.


```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": -10, "y": -10},
        {"id": "b", "x": 10, "y": -10},
        {"id": "c", "x": 10, "y": 10},
        {"id": "d", "x": -10, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {
      "type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "front"},
      "offset": 30
    },
    {
      "type": "sketch", "id": "S2", "plane": {"kind": "feature", "id": "P1"},
      "points": [{"id": "p", "x": 0, "y": 0}], "entities": [{"type": "point", "id": "e1", "p": "p"}],
      "constraints": []
    },
    {"type": "loft", "id": "F5", "op": "add", "sketches": ["S1", "S2"]}
  ]
}
```

Run result: no errors; 5 faces, volume 4000 mm³. A pyramid: 400 x 30 / 3 = 4000. It has no cap at the apex: `F5.S.e1`, `F5.S.e2`, `F5.S.e3`, `F5.S.e4`, `F5.C0`.


```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": -10, "y": -10},
        {"id": "b", "x": 10, "y": -10},
        {"id": "c", "x": 10, "y": 10},
        {"id": "d", "x": -10, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {
      "type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "front"},
      "offset": 30
    },
    {
      "type": "sketch", "id": "S2", "plane": {"kind": "feature", "id": "P1"},
      "points": [
        {"id": "a", "x": -5, "y": -5},
        {"id": "b", "x": 5, "y": -5},
        {"id": "c", "x": 5, "y": 5},
        {"id": "d", "x": -5, "y": 5}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "loft", "id": "F5", "surface": true, "sketches": ["S1", "S2"]}
  ]
}
```

Run result: no errors; no solid body. The loft is a sheet: `surfaces` holds `F5` with the faces `F5.S.e1`, `F5.S.e2`, `F5.S.e3`, `F5.S.e4`.


Errors: `missingSketch`, `loftProfiles` (fewer than two sections, or all in one plane), `loftProfile` (with `detail` and `hint`), `loftProfileOpen` (mixed open and closed sections), `loftProfileNotPlanar`, `loftFailed`, `loftInvalidResult`, `loftProfileSelfIntersect`, `loftSectionTooSmall`, `loftGuideInvalid`, `loftCentreLineInvalid` (and `...Kink`, `...Reach`, `...Tight`, `...Apex`, `...Guides`), `loftTangentEdges` (any tangency field set, or a `tangent` / `curvature` end condition; tangency on loft ends is always refused), `loftConditionInvalid` (a malformed `conditions` entry or list, with `detail`, `hint`), `loftConditionInterior`, `loftConditionCombo`, `loftConditionCorner`, `nothingToCut`, `booleanFailed`. Loft errors carry `detail` and, when there is one, a `hint`.

## rib

A thin wall from an open sketch chain to the body.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketch` | feature id | required | A sketch with an open chain and no closed region. |
| `thickness` | number or expression | `2` | Total thickness, centred on the sketch plane. Must be above 0. |
| `flip` | boolean | `false` | Which side of the chain is tried first. A successful result does not depend on it. |
| `side` | `both` \| `right` \| `left` | `both` | Where the thickness goes across the sketch plane. `both` centres it on the plane (`C0` at -thickness/2, `C1` at +thickness/2); `right` puts all of it on the side the sketch normal points to (`C0` on the plane, `C1` at +thickness); `left` puts it against the normal (`C0` at -thickness, `C1` on the plane). |
| `draft` | number or expression | `0` | Taper of the two side faces in degrees, from 0 to 45. The wall is `thickness` thick at the free edge and wider by `2 * tan(draft)` per unit of distance toward the body, so the rib can be released from a mould. It needs a sketch that is one straight line (`draftUnsupported` otherwise). With `side` `right` or `left` both faces still tilt away from the plane. |
| `fillet` | number or expression | `0` | Radius of a round on the two edges of the free face (the kernel fillet of those edges, after the rib is united). Must be above 0 and below half the thickness. The round ends on the faces the rib meets. The blend faces are named like any fillet (`B<k>`). |
| `target` | body selection or list | all bodies | The body or bodies the rib extends to, as for `extrude`: `{"body": "Name"}`, a face name, or a list of them. The other bodies are not touched. The named bodies are taken together (all the pieces of a body an earlier cut split); `ribNoContact` when the rib touches none of them. An unknown name is `missingReference` with the bodies the part has. |

The wall fills the space between the chain and the body, extended past the ends of the chain until it meets the body, and is united with the body. The extension stops at the outer wall of the body: a piece of the extended wall that lies in a void of the body, such as the bore of a boss the line runs through, is not part of the rib, only the pieces that border the chain itself are kept. So a rib made before or after the bore cut gives the same body. Faces: `C0` and `C1` (the two sides), `S.<entity>r` for the free edge along the chain. Errors: `nothingToCut` (no body), `missingSketch`, `invalidValue` (thickness, or `side`, `draft` or `fillet` out of range, with `detail` and `hint`), `draftUnsupported` (draft on a chain that is not one straight line), `ribNeedsOpenSketch` (the sketch has a closed region or no chain), `ribNoContact` (nothing encloses the rib), a fillet refusal (`blendFailed` and friends) when the round does not fit.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 40, "y": 0},
        {"id": "c", "x": 40, "y": 20},
        {"id": "d", "x": 0, "y": 20}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10},
    {"type": "shell", "id": "F3", "faces": ["F2.C1"], "thickness": 2}
  ]
}
```


Appended to the shelled box above (the plate with its top face removed and 2 mm walls):

```json
[
  {"type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "top"}, "offset": 10},
  {
    "type": "sketch", "id": "F4", "plane": {"kind": "feature", "id": "P1"},
    "points": [{"id": "a", "x": 5, "y": -5}, {"id": "b", "x": 35, "y": -5}],
    "entities": [{"type": "line", "id": "e1", "p1": "a", "p2": "b"}], "constraints": []
  },
  {"type": "rib", "id": "F5", "sketch": "F4", "thickness": 2}
]
```

Run result: no errors; 15 faces, volume 3608 mm³. The rib adds 216 mm³ to the shelled box (3392). Its faces: `F5.C0`, `F5.C1`, `F5.S.e1r`.


## helix

A helix curve, for use as a `sweep` path or as a reference for planes and projections. It adds no body.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketch` | feature id | required | A sketch whose first circle gives the radius and the centre. No circle is `helixNeedsCircle`. |
| `definedBy` | string | `"pitchRevs"` | Which two of the three sizes are used: `pitchRevs` (`pitch`, `revolutions`), `heightRevs` (`height`, `revolutions`) or `heightPitch` (`height`, `pitch`). Any other value reads as `pitchRevs`. |
| `pitch` | number or expression | `1` | Rise per turn, mm. |
| `revolutions` | number or expression | `10` | Number of turns. |
| `height` | number or expression | `10` | Total rise, mm. |
| `startAngle` | number or expression | `0` | Degrees from the sketch x axis at which the helix starts. |
| `leftHand` | boolean | `false` | Turn the other way. |
| `reverse` | boolean | `false` | Rise against the sketch normal. |

A helix makes a curve and no faces. The axis is the normal of the sketch plane through the circle's centre. A pitch, number of turns or radius that is not above 0 is `invalidValue`. The reply lists the curve in `curves` as `[id, {pts, axis: false, t0: 0, t1: angle, helix: {o, a, x, y, k, r, angle}}]`: `o` is the centre, `a` the axis, `x` the start direction, `y` the direction the helix turns towards, `k = pitch / (2 pi)`, `r` the radius and `angle` the total turn in radians.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "H1", "plane": {"kind": "std", "id": "top"},
      "points": [{"id": "c", "x": 0, "y": 0}],
      "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 10}], "constraints": []
    },
    {
      "type": "helix", "id": "F1", "sketch": "H1", "definedBy": "pitchRevs", "pitch": 4,
      "revolutions": 5
    }
  ]
}
```

Run result: no errors; no solid body. `curves` holds `F1` with 161 points; `helix` is {"o":[0,0,0],"a":[0,1,0],"k":0.6366,"r":10,"angle":31.4159}: axis +Y (the normal of the top plane), 20 mm tall.


## frame

A structural frame (weldment): every straight segment of a skeleton becomes a member, a standard section swept along it, and the ends where members meet are cut to fit. Each member is its own body, named `<id> M<k>`. The payload (`sketch` or `lines`, `profile`, `members`, `joints`, `hardware`) is described at the top of `crates/ck-model/src/features/frame.rs`; this section describes how the ends are cut.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `corner` | string | `"mitre"` | `mitre` (both members cut on the bisecting plane), `butt` (one member runs through, the other is cut against it) or `cope` (the same, with the cut end shaped to the outside of the member it meets). |
| `joints` | array | `[]` | `[{segments, corner?, through?}]`. `segments` names the two members of a corner, or two or more members of a node where three or more ends meet. `through` names the member that runs through; without it the first member in order runs through (at a `cope` corner of two members, the larger section). |

How each end is cut, in this order:

1. **Tee.** An end that lands strictly inside another member's segment is a tee on it, even when other ends land at the same point (two seat stays, or a top tube and a stay, meeting on a seat tube are each a tee on it, not a corner with each other).
2. **Beside a member.** An end that meets no other end and lies on no segment, but whose section reaches into a member beside it (its distance from that member's axis is less than the two sections' reach towards each other), is a tee on that member. An end clear of every member stays `free`.
3. **Two ends at a node.** `mitre`, `butt` or `cope` as the corner says. Two round sections of different diameters at a `mitre` are coped instead (one plane cannot fit two different ellipses): the larger runs through.
4. **Three or more ends at a node.** One member runs through (the node's joint `through`, else the first in order) and the others are cut against it.

An end cut against a round member (`roundTube`, `roundBar`), or at a `cope` corner, is a **cope**: it is cut by that member's outside, filled in (no bore), and where this member is wider than that one or passes beside its axis, also on the plane through its axis. On a round member the cut is made 0.01 mm outside its surface, so the two bodies never share a surface. Against a member with flat sides and no `cope` corner the end is cut on the plane of the side it meets (end kind `butt` or `tee`). Ends cut against the same member at one node that would still overlap each other (chain stays at a bottom bracket, seat stays meeting on a seat tube) are also cut on the plane that bisects them.

The reply's `frames` entry lists each member as `{segment, body, profile, label, length, angles, ends, volume, holes?, copes?}`. `length` is the stock length, long point to long point (read off the cut body for a coped member). `ends` holds one of `free`, `mitre`, `butt`, `through`, `tee`, `inline` or `cope` per end. `copes`, present when an end is coped, has one entry per end, `null` for an end that is not:

| Field | Meaning |
|---|---|
| `on` | The segment of the member the end is coped onto. |
| `d` | Its outer diameter (round members only). |
| `angle` | Angle between the two axes, degrees (90: square). |
| `offset` | Distance between the two axes where they pass closest (0 when they cross). |
| `phase` | Direction of the other member's axis across this one, degrees from this member's section x axis (two copes on one tube differ by their phase). |

```json
{"type": "frame", "id": "F1", "corner": "butt",
 "lines": [[[0, 0, 0], [-170, 0, 560]], [[0, 0, 0], [440, 0, 520]], [[0, 0, 0], [-420, 65, 0]], [[0, 0, 0], [-420, -65, 0]]],
 "profile": {"kind": "roundTube", "d": 28.6, "t": 1.2},
 "members": [{"segment": "L1", "profile": {"kind": "roundTube", "d": 35, "t": 1.2}},
             {"segment": "L2", "profile": {"kind": "roundTube", "d": 22, "t": 1}},
             {"segment": "L3", "profile": {"kind": "roundTube", "d": 22, "t": 1}}],
 "joints": [{"segments": ["L0", "L1"], "through": "L1"}]}
```

Run result: the down tube `L1` runs through the bottom bracket node (`"ends": ["through", "free"]`); the seat tube `L0` and the chain stays `L2`, `L3` are coped onto it, and the two chain stays are also cut on the plane between them. The seat tube reads `"ends": ["cope", "free"], "length": 575.092153, "copes": [{"on": "L1", "d": 35, "angle": 57.123149, "offset": 0, "phase": 90}, null]`; each chain stay has `angle` 50.331634 and stock 411.369343. The four members are valid solids and do not overlap.

## hole

`hole` cuts holes at the `point` entities of a sketch. It is documented with the other edits that remove material from the body, in [edge and face edits](features-edits.md#hole).

## See also

- [Sketches](sketches.md)
- [Edge and face edits](features-edits.md)
- [Patterns and transforms](features-patterns.md)
- [Surfaces and curves](features-surfaces.md)
- [Features](features.md)
- [Operations](../kernel/operations.md)
