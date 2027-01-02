# Surfaces and curves

Besides solids, a part can hold sheets (surface bodies) and curves. This chapter covers the features that make sheets (`surfacePlanar`, `surfaceExtrude`, `surfaceRevolve`, and on procedural surfaces `sweepSurface`, `blendSurface`), combine and change them (`knit`, `trimSurface`, `fill`, `thicken`, `extend`, `deleteFace`, `freeform`, `pipeCut`), the features that make curves (`projectCurve`, `editCurve`, `offsetCurve`, `compositeCurve`; `helix` is in [solids from sketches](features-solids.md)) and 3D sketches (`sketch3d`). A `loft` with `"surface": true` also makes a sheet.

## Sheets in the reply

A sheet is a body whose faces are open. The regen reply keeps sheets apart from the solid: `body` holds the solid, and `surfaces` is a list of `[feature id, body]` pairs, one per sheet. A feature that consumes sheets removes them from the list. A sheet that turns out to be a closed shell becomes the solid body (`knit` with `solid: true`, `fill` with `merge: true` that closes a shell).

Face references work across the solid and all sheets: a name such as `F2.S.e1` is looked up in whichever body holds it. A feature that takes a sheet accepts the id of the feature that made it, or the name of any of its faces.

## surfacePlanar

A flat sheet bounded by a sketch profile.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketch` | feature id | required | The sketch. `missingSketch` if it is not found. |

The sheet has one face, `P`, with the normal of the sketch plane and the edges of the profile.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10},
        {"id": "d", "x": 0, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "surfacePlanar", "id": "F2", "sketch": "S1"}
  ]
}
```

Run result: no errors; no solid body. Surfaces: `F2`: `F2.P`.


## surfaceExtrude

A sheet swept from a profile, without caps.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketch` | feature id | required | Closed regions or open chains. An open chain is closed by a chord for the sweep and the chord's face is dropped. A missing sketch is `noClosedProfile`. |
| `depth` | number or expression | `10` | Length in mm. |
| `end` | string | `"blind"` | `mid` centres the sheet on the sketch plane; any other value is blind. |
| `flip` | boolean | `false` | Sweep against the sketch normal. |

Faces: `S.<entity>`, one per profile entity. Errors: `noClosedProfile`, `badExpression`.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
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
    {"type": "surfaceExtrude", "id": "F2", "sketch": "S1", "end": "blind", "depth": 5}
  ]
}
```

Run result: no errors; no solid body. The reply has no `body`; `surfaces` holds `F2`: `F2.S.e1`, `F2.S.e2`. `F2` spans [0,0,0] to [20,10,5].


## surfaceRevolve

A sheet revolved about an axis.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketch` | feature id | required | The profile (regions or open chains). |
| `axis` | string or object | required | A line entity of the sketch by id, or `{"sketch", "id"}` for a line of another sketch, as for `revolve`. |
| `angle` | number or expression | `360` | Degrees. |
| `end`, `flip` | | | As for `revolve`. |

Faces: `S.<entity>`. Errors: `missingSketch`, `missingAxis`, `profileCrossesAxis`, `noClosedProfile`, `invalidValue`.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "o", "x": 0, "y": 0},
        {"id": "p", "x": 0, "y": 20},
        {"id": "a", "x": 10, "y": 0},
        {"id": "b", "x": 10, "y": 20}
      ],
      "entities": [
        {"type": "line", "id": "ax", "p1": "o", "p2": "p", "construction": true},
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"}
      ],
      "constraints": []
    },
    {"type": "surfaceRevolve", "id": "F2", "sketch": "S1", "axis": "ax", "angle": 360}
  ]
}
```

Run result: no errors; no solid body. A cylindrical sheet: `F2`: `F2.S.e1`.


## knit

Joins sheets along their shared edges.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `surfaces` | list of ids | required | Sheets to join (feature ids or face names). Entries that do not resolve are skipped; if none does the feature is `missingReference`. |
| `solid` | boolean | `false` | Require a closed shell and make a solid of it. |

The inputs are consumed. Without `solid` the result is one sheet registered under the id of the knit; with `solid` it becomes the solid body (united with an existing body). The faces keep their names. Errors: `missingReference`, `knitNotClosed {open, points}` (with `solid`, the shell has `open` open edges; `points` lists their midpoints), `knitNearMiss`, `knitInvalid {detail}` (with `solid`, the sewn solid fails a check).

Three sheets that make a box:

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10},
        {"id": "d", "x": 0, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "surfaceExtrude", "id": "F2", "sketch": "S1", "end": "blind", "depth": 5},
    {"type": "surfacePlanar", "id": "F3", "sketch": "S1"},
    {"type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "front"}, "offset": 5},
    {
      "type": "sketch", "id": "S2", "plane": {"kind": "feature", "id": "P1"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10},
        {"id": "d", "x": 0, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "surfacePlanar", "id": "F5", "sketch": "S2"}
  ]
}
```

Run result: no errors; no solid body. Surfaces: `F2`: `F2.S.e1`, `F2.S.e2`, `F2.S.e3`, `F2.S.e4`; `F3`: `F3.P`; `F5`: `F5.P`.


```json
{"type": "knit", "id": "F6", "surfaces": ["F2", "F3", "F5"], "solid": true}
```

Run result: no errors; 6 faces, volume 1000 mm³. The three sheets are consumed and the closed shell becomes the solid body, keeping the face names: `F2.S.e1`, `F2.S.e2`, `F2.S.e3`, `F2.S.e4`, `F3.P`, `F5.P`.


Leaving out the top leaves four open edges:

```json
{"type": "knit", "id": "F6", "surfaces": ["F2", "F3"], "solid": true}
```

Run result: errors `F6`: `knitNotClosed` `{"open":4,"points":[[10,0,5],[20,5,5],[10,10,5],[0,5,5]]}`; no solid body.


## fill

Patches a hole bounded by a chain of edges.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `edges` | list of edge picks | required | `{"faces": [face], "at": [x, y, z]}`: with one face, the open boundary edge of that face nearest `at`; with two faces, the edge they share. All edges must be in one body and form a closed chain. |
| `merge` | boolean | `false` | Add the patch to the body it borders. A result that closes a shell becomes the solid body. Without it the patch is a sheet of its own. |
| `continuity` | string | `"G0"` | `G0`, `G1`, `G2` or `G3`: how smoothly the patch must join the faces round it. The join is measured on the result before it is returned (see below). A single-face patch is a plane on a planar boundary and a ruled surface elsewhere, so it reaches `G1` or above only beside faces in its own plane; asked for more, it is refused. |
| `fairing` | string | `"meowNURBS"` | `meowNURBS`, `plate`, `curvature` or `variation`. Anything else, like any other `continuity` than `G0` to `G3`, is refused (`invalidValue {field, detail, hint}`). |
| `guideStrength` | number | `0.5` | Strength of the fairing guide (0 to 1). Read, but it does not change the shape today (see below). |
| `patch` | string | `"single"` | `single` or `nSided`. `nSided` fills a closed ring of at least 3 edges with N bicubic faces round a centre vertex instead of one planar or ruled face (`continuity` is then `G0` or `G1`; `fairing` and `guideStrength` are not used). |
| `patchTolerance` | number | `1e-4` | `nSided` only: the largest distance of a patch side from the edge it stands for, in mm. |

The patch is one face, `F`. Errors: `missingReference`, `fillNotClosed {detail}` (the chain is open), `fillInvalid` (the edges do not form one chain), `fillFailed {detail}`.

**`fairing` and `guideStrength` are read but not built.** On a planar boundary every choice gives the same plane. On any other boundary there is one patch fit, so a `fairing` other than `meowNURBS`, or a `guideStrength` other than 0.5, comes back with the warning `fillFairingIgnored {fairing, guideStrength, detail}`.

**The join is checked.** Every edge the patch shares with an older face is measured on the result at samples at most a quarter millimetre apart on an edge up to 100 mm long (length / 400 beyond; a defect narrower than that between two samples is not seen) (gap 0.01 mm, normal angle 0.1 degrees; curvature 5 % and curvature rate 10 % by the `continuity` query's analysis when `G2` / `G3` are asked for). For `patch: "nSided"` the gap allowed is 0.01 mm or twice `patchTolerance`, whichever is larger. Picked edges that already bound two faces are refused. A fill that meets the asked `continuity` everywhere comes back exactly as before. Otherwise it is refused with `fillContinuityNotReached {detail, hint, requested, reached, measured: {gap, angle, curvature, rate}, at, tol}`: a single-face patch asked for `G1` to `G3` beside faces it only touches (the hint points to `patch: "nSided"` for `G1` and to `matchSurface` for `G1` to `G3`), or any patch that does not even touch its neighbours within the gap tolerance. It is never returned at a lower continuity without saying so.

With `patch: "nSided"` each ring edge is split at its parameter midpoint, N inner seam edges run from those midpoints to a new centre vertex, and the faces are `F5.N0` to `F5.N<N-1>`, numbered along the ring in the order of the picks. With `G1` each edge that borders a face leaves tangent to it at its middle; at a ring corner where two neighbouring faces meet at an angle no surface can be tangent to both, so the patch turns away there. Such a patch is returned with what it reached in the markers, `[id, {fill: {patch: "nSided", continuity: "G1", reached: "G0", measured, cornerAngle, tangentShare, at, tol}}]` (`tangentShare`: the share of the joined length that is tangent, reported, not required; `measured.angle`: the largest angle found along the edges away from their end points; `cornerAngle`: the largest at the end points, where the patch's normal at a ring corner can be degenerate). It is accepted when it touches everywhere and is tangent at one sample at least on every joined edge; otherwise it is refused (`fillContinuityNotReached`). Extra errors: `fillContinuity` (`G2` and `G3` are refused), `fillInvalid` for a tolerance that is not positive, a ring of fewer than 3 edges or an unknown `patch`, `fillFailed {detail}` when the patches cannot meet the boundary within `patchTolerance`.

An open box (walls and floor knitted into a sheet `F4`), then the four rim edges filled:

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10},
        {"id": "d", "x": 0, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "surfaceExtrude", "id": "F2", "sketch": "S1", "end": "blind", "depth": 5},
    {"type": "surfacePlanar", "id": "F3", "sketch": "S1"},
    {"type": "knit", "id": "F4", "surfaces": ["F2", "F3"]}
  ]
}
```

Run result: no errors; no solid body. One open shell `F4` (the walls and the floor). `F4`: `F2.S.e1`, `F2.S.e2`, `F2.S.e3`, `F2.S.e4`, `F3.P`.


```json
{
  "type": "fill", "id": "F5",
  "edges": [
    {"faces": ["F2.S.e1"], "at": [10, 0, 5]},
    {"faces": ["F2.S.e2"], "at": [20, 5, 5]},
    {"faces": ["F2.S.e3"], "at": [10, 10, 5]},
    {"faces": ["F2.S.e4"], "at": [0, 5, 5]}
  ],
  "merge": true, "continuity": "G0"
}
```

Run result: no errors; 6 faces, volume 1000 mm³. The patch `F5.F` closes the shell, so the result is a solid of volume 1000: `F2.S.e1`, `F2.S.e2`, `F2.S.e3`, `F2.S.e4`, `F3.P`, `F5.F`.


```json
{
  "type": "fill", "id": "F5",
  "edges": [
    {"faces": ["F2.S.e1"], "at": [10, 0, 5]},
    {"faces": ["F2.S.e2"], "at": [20, 5, 5]},
    {"faces": ["F2.S.e3"], "at": [10, 10, 5]},
    {"faces": ["F2.S.e4"], "at": [0, 5, 5]}
  ],
  "merge": false
}
```

Run result: no errors; no solid body. Without `merge` the patch is a sheet of its own: `F4`: `F2.S.e1`, `F2.S.e2`, `F2.S.e3`, `F2.S.e4`, `F3.P`; `F5`: `F5.F`.


## trimSurface

Cuts sheets with another sheet or a plane, keeping one side.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `surface` | id | | The sheet to trim (feature id or face name). |
| `surfaces` | list of ids | | Several sheets; used instead of `surface` when present. |
| `toolSurface` | id | | A sheet that cuts. |
| `plane` | plane reference | | A plane that cuts, used when there is no `toolSurface`. |
| `flip` | boolean | `false` | Keep the other side. The kept side is the one the tool normal points to. |
| `mutual` | boolean | `false` | Return the tool, uncut, in the same result. |
| `deleteTool` | boolean | `false` | Remove the tool sheet. An absent field keeps the tool; only an explicit `true` removes it. |

The result is one sheet registered under the id of the trim; the kept piece keeps the face names. The trim is built for planar sheets cut by a plane or by another planar sheet. A target that is curved, or a tool that does not cross the target, is not trimmed. Errors: `missingReference`, `trimNoIntersection {detail}`, `trimNothingLeft`, `trimPieceLoop`.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "right"},
      "offset": 10
    },
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10},
        {"id": "d", "x": 0, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "surfacePlanar", "id": "F3", "sketch": "S1"},
    {"type": "trimSurface", "id": "F4", "surface": "F3", "plane": {"kind": "feature", "id": "P1"}}
  ]
}
```

Run result: no errors; no solid body. The tool plane is x = 10 and the sheet keeps the side its normal points to: `F4` spans [10,0,0] to [20,10,0].


```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "right"},
      "offset": 10
    },
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10},
        {"id": "d", "x": 0, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "surfacePlanar", "id": "F3", "sketch": "S1"},
    {
      "type": "trimSurface", "id": "F4", "surface": "F3", "plane": {"kind": "feature", "id": "P1"},
      "flip": true
    }
  ]
}
```

Run result: no errors; no solid body. `F4` spans [0,0,0] to [10,10,0].


```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "right"},
      "offset": 30
    },
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10},
        {"id": "d", "x": 0, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "surfacePlanar", "id": "F3", "sketch": "S1"},
    {"type": "trimSurface", "id": "F4", "surface": "F3", "plane": {"kind": "feature", "id": "P1"}}
  ]
}
```

Run result: errors `F4`: `trimNoIntersection` `{"detail":"the tool does not cut the surface"}`; no solid body.


## thicken

Gives a sheet thickness, making a solid.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `surface` | id | required | The sheet. `missingReference` if it is not found. |
| `thickness` | number or expression | `2` | Thickness in mm. |
| `side` | string | `"front"` | `front` (along the face normal), `back` or `both` (half each way). |
| `thicknessAt` | object | none | A taper instead of `thickness`: `{"along": [x, y, z], "stops": [[s, t], ...]}` with two to six stops, `s` ascending and each `t` above 0. The thickness at a point is interpolated along the direction `along`. |

The sheet is consumed and the solid is united with the body. Faces: `W0`, `W1`, ... for the walls along the sheet's boundary; the sheet's own faces keep their name with `~1` (the side that was thickened) and `~2` (the offset side). Errors: `missingReference`, `thickenFailed`, `thickenTooThick`, `thickenReach`, `offsetTooLarge {limit, ...}`, `invalidValue {detail, hint}` (bad `thicknessAt`). Offsets of curved sheets that would pass a centre of curvature carry the `minRadius` and `maxThickness` fields of `shellTooThick`.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10},
        {"id": "d", "x": 0, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "surfacePlanar", "id": "F2", "sketch": "S1"},
    {"type": "thicken", "id": "F3", "surface": "F2", "thickness": 2, "side": "front"}
  ]
}
```

Run result: no errors; 6 faces, volume 400 mm³. The sheet is consumed; the slab has the faces `F2.P~1`, `F2.P~2`, `F3.W0`, `F3.W1`, `F3.W2`, `F3.W3` and volume 400.


## extend

Extends a sheet past one or more boundary edges.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `edges` | list of edge picks | required | Boundary edges of a sheet (`{"faces": [face], "at": [..]}`). An edge of a solid is `missingReference`. |
| `distance` | number or expression | `5` | How far to extend. |
| `end` | string | `"distance"` | `distance`, or `surface` with `target: {"id": ...}` to extend up to another sheet. |
| `shape` | string | `"same"` | Only `same` (continue the surface) is built; other values fail with `TODO(rebuild): extend shape other than same needs ck-ops`. |

**Joined faces.** On a sheet of several faces (an L-shaped extrude), a flat rectangle can be extended by a distance across an edge whose two side edges are open too, such as the free end of a leg: nothing shared with the neighbour moves. An edge whose sides are shared (the top or bottom rim of one leg) is `extendUnsupported`, and an extension that would reach another face is `extendFolds`.

The faces keep their names. Errors: `missingReference`, `extendNotBoundary`, `extendNoTarget`, `extendPointBehind`, `extendFolds`, `extendUnsupported`.

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10},
        {"id": "d", "x": 0, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "surfacePlanar", "id": "F2", "sketch": "S1"},
    {"type": "extend", "id": "F3", "edges": [{"faces": ["F2.P"], "at": [10, 0, 0]}], "distance": 3}
  ]
}
```

Run result: no errors; no solid body. The sheet grows 3 mm at its bottom edge: `F3` spans [0,-3,0] to [20,10,0].


## deleteFace

Removes faces from a solid or sheet. With `mode: "delete"` a solid that loses a face becomes a sheet; with `mode: "heal"` the solid stays a solid: the neighbouring faces are extended until they meet and close the gap (delete and patch).

| Field | Type | Default | Meaning |
|---|---|---|---|
| `faces` | list of face names | required | Faces to remove, all of one body. An empty or unresolved list is `missingReference`. |
| `mode` | string | `"delete"` | `"delete"`: leave the rest as an open sheet. `"heal"`: close the gap from the neighbours (solids only). `"fill"` is not implemented yet (`notImplemented`); any other value, or a value that is not a text, is `invalidValue`. |

The remaining faces keep their names.

**Heal.** Per connected group of deleted faces: a gap whose edges lie wholly on one surviving face that has other loops (a hole wall, a whole boss or pocket with its cap or floor) is dropped from that face; two rings, each on one face (a round about a cylinder's rim, a counterbore step), are glued; a round or chamfer along an edge (one loop of two to four runs of edges) is closed by gluing the two blended faces, whose surfaces are extended to their intersection (plane, cylinder, cone and free-form neighbours). The faces may be of any origin, the faces of an imported body (`importStep`, `importBody`) included. The result must be a valid closed solid with the same number of bodies, else the feature is refused and the model is unchanged:

* `healGap {detail, faces}`: the neighbours do not meet (parallel faces, such as the wall of a blind hole without its floor, or one side wall of a boss without its cap) or the result is not a valid solid; `faces` names the neighbours that stop it.
* `healUnsupported {detail}`: a surface body, deleted faces that meet only at a corner, more than four runs of edges round one gap.

```json
{"type": "deleteFace", "id": "D1", "faces": ["F2.B1"], "mode": "heal"}
```

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
      "points": [
        {"id": "a", "x": 0, "y": 0},
        {"id": "b", "x": 20, "y": 0},
        {"id": "c", "x": 20, "y": 10},
        {"id": "d", "x": 0, "y": 10}
      ],
      "entities": [
        {"type": "line", "id": "e1", "p1": "a", "p2": "b"},
        {"type": "line", "id": "e2", "p1": "b", "p2": "c"},
        {"type": "line", "id": "e3", "p1": "c", "p2": "d"},
        {"type": "line", "id": "e4", "p1": "d", "p2": "a"}
      ],
      "constraints": []
    },
    {"type": "surfaceExtrude", "id": "F2", "sketch": "S1", "end": "blind", "depth": 5},
    {"type": "deleteFace", "id": "F3", "faces": ["F2.S.e1"]}
  ]
}
```

Run result: no errors; no solid body. `F3`: `F2.S.e2`, `F2.S.e3`, `F2.S.e4`.


## freeform

Re-fits faces as B-spline surfaces and applies control-point edits.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `faces` | list of face names | required | The faces to rebuild. |
| `degreeU`, `degreeV` | number | `3` | Degrees of the new surface (at most 25: `rebuildTooFine`). |
| `spansU`, `spansV` | number | `2` | Spans in each direction (at most 50: `rebuildTooFine`). |
| `edits` | list of objects | none | Control-point edits; they work on exactly one face (`freeformOneFace`). |

The faces keep their names. The reply gains a marker for the feature with the control net of each face. Faces on a surface that repeats (any cylinder, cone, sphere or torus face, whole or not) are refused with `rebuildPeriodicFace`. A refit is accepted only when a proved bound (Bezier patches of the face and the net on their merged knots) keeps it within 1e-6 mm of the face everywhere, else `rebuildFailed`; a high degree on few spans, which oscillates, and a net that misses a local bump are refused this way. Faces with no exact polynomial form (rational splines, offsets, sweeps, blends, screws) are refused. The `freeformNet` query answers the net the feature would build for a face and settings, without building it. The edits are not described further here.

## pipeCut

Rolls a ball along picked edges, or around the rim of picked faces, and cuts away everything it touches. The body becomes a sheet.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `radius` | number or expression | `0` | Ball radius; must be above 0 (`invalidValue`). |
| `edges` | list of edge picks | none | Edges to follow. |
| `faces` | list of face names | none | Faces whose rim edges are followed. |

The picks may sit in the solid or in a sheet; the result replaces that body and is registered under the feature id; the faces that remain keep their names. Errors: `invalidValue`, `missingReference`, `alignPipeCutOneBody` (picks in more than one body), `pipeCutRadius {detail, max}`, `pipeCutNothingLeft`, `pipeCutFailed`.

Appended to the plate of [the overview](overview.md):

```json
{
  "type": "pipeCut", "id": "F3", "radius": 1,
  "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10]}]
}
```

Run result: no errors; no solid body. The solid is replaced by a surface body registered under `F3` (6 faces).


## projectCurve

Projects a sketch, or a planar curve, perpendicular to its plane onto faces and fits one B-spline through the result.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketch` | feature id | | The sketch to project (its non-construction curves). |
| `curve` | feature id | | A curve feature (`editCurve`, `projectCurve`) to project instead. It wins when both are given. |
| `faces` | list of face names | all faces | Faces of the solid or of sheets that receive the curve. Empty or missing means every face. |
| `degree` | number | `3` | B-spline degree, 2 to 9. |
| `tolerance` | number | `0.001` | Largest distance of the fit from the projected data (mm), above 0. More control points (up to 400) are used until it is met. |
| `direction` | string | `"both"` | `both`, `forward` (along the sketch normal) or `reverse`. |
| `method` | string | `"project"` | `project` (above) or `wrap` (below). |
| `alongAxis`, `around`, `rotation`, `flip`, `entities` | | `0`, `0`, `0`, `false`, all | `wrap` only. |

Every sample of the curve is cast along the normal against the chosen faces and all crossings inside the trimmed faces are kept. The pieces must form one connected chain; several chains are `projectCurveSeveral {count, points}`. It makes a curve and no faces: the faces it is projected on are not split. The result appears in `curves` as `[id, {pts, axis: false, t0: 0, t1: 1}]` and in `markers` as `{degree, count, deviation, length, pieces, corners, closed}`.

Errors, in the order they are checked: `projectCurveNoFaces` (no solid and no sheet), `projectCurveNoInput` (neither `sketch` nor `curve`, or a sketch with nothing to project), `missingReference` (an unresolved `curve` or face), `projectCurvePlane` (a `curve` that is not planar), `missingSketch`, `editCurveDegree {min, max}`, `invalidValue` (tolerance or `direction`), `badExpression`, `projectCurveMisses`, `projectCurveSeveral`, `projectCurveFailed`.

### `method: "wrap"`

The sketch is laid on ONE cylindrical face by length along the surface instead of being projected: sketch arc length is arc length on the face (`theta = s / r`, `z = y`), the same map as the solid [`wrap`](#wrap). `faces` must name exactly one cylindrical face (outside of a boss or the wall of a bore; a plane, a cone or anything else is `wrapFaceUnsupported {faceKind, hint}`). `curve` inputs and `procedural: true` are not wrapped. `degree` and `tolerance` work as for the projection (`direction` is not read). Open or closed curves; a curve may run past one turn (a helical path is the point). Fields: `alongAxis` (mm along the axis), `around` (degrees about it), `rotation` (degrees about the middle of the curves, in the sketch, applied first), `flip` (mirror along the circumference), `entities` (optional list of sketch entity ids; default every non-construction entity), all as in `wrap`. The result is the same `curves` entry and marker, plus `turns` (the span of the curve along the circumference divided by the circumference). Disjoint curves give `projectCurveSeveral`. Errors: `wrapNoInput` (no `sketch`), `wrapPlane` (sketch plane perpendicular to the axis), `wrapProfileOffFace {profile, at, entity, hint}` (a point of an entity is off the trimmed face; the part is not dropped, the length would lie), `wrapCurveTooLong {length, maxControlPoints, deviation, tolerance, hint}` (the fit does not reach `tolerance` in 400 control points: split the curve or raise the tolerance), `invalidValue {field, detail}` (`method`, `tolerance`, `procedural`), `missingReference` (a face, or an `entities` id that is not in the sketch).

```json
{"type": "projectCurve", "id": "F5", "sketch": "S2", "faces": ["F1.S.e1"], "method": "wrap", "alongAxis": 0, "around": 0, "rotation": 0}
```

A circle on a plane 20 mm above the plate (`F3`), projected onto the top face only. Appended to the plate of [the overview](overview.md):

```json
[
  {"type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "front"}, "offset": 20},
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "feature", "id": "P1"},
    "points": [{"id": "c", "x": 20, "y": 10}],
    "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 6}], "constraints": []
  },
  {"type": "projectCurve", "id": "F4", "sketch": "F3", "faces": ["F2.C1"]}
]
```

Run result: no errors; 6 faces, volume 8000 mm³. `curves` holds `F4` (121 points) and `markers` the fit: degree 3, 15 control points, deviation 0.000705, closed true.


Without `faces` the circle also hits the bottom face, which makes two separate chains (same document, `faces` left out):

```json
[
  {"type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "front"}, "offset": 20},
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "feature", "id": "P1"},
    "points": [{"id": "c", "x": 20, "y": 10}],
    "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 6}], "constraints": []
  },
  {"type": "projectCurve", "id": "F4", "sketch": "F3"}
]
```

Run result: errors `F4`: `projectCurveSeveral` `{"count":2,"points":[]}`; 6 faces, volume 8000 mm³.

### Procedural projection

With `"procedural": true` the projection is kept as its definition (a projected curve: the foot of every point of the input on the surface) instead of a fitted B-spline, onto exactly one face. Without the option, or with `false`, everything above holds unchanged.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `procedural` | boolean | `false` | Keep the projection as a procedural curve. |
| `curves`, `curve`, `sketch` | | | The input, read as for [`offsetCurve`](#offsetcurve): curve references in chain order, else a curve feature, else a sketch whose curves form one chain. |
| `faces` | list of one face name | required | The face to project onto. None or several is `invalidValue` (`field: "faces"`). |
| `along` | `"normal"` or `[x, y, z]` | plane normal | `"normal"` projects to the closest point of the surface; a direction projects along it. Without it: the normal of the sketch plane, or of the plane of the curve; a curve in no plane goes to the closest point. |
| `tolerance` | number | `0.001` | Bound of the B-spline the definition converts to (mm). |
| `gapTolerance` | number | `1e-5` | Largest gap between consecutive input pieces (mm). |

`degree` and `direction` are not read. The projection must exist along the whole input and stay inside the trimmed face, else `projectCurveMisses {face, at, detail, hint}`. The result is published like the other procedural curves (see [`offsetCurve`](#offsetcurve)) with `kind: "projected"`, and `face`, `mode` (`normal` or `direction`) and `along` in the marker.

Errors, in order: `projectCurveNoFaces`, `invalidValue` (`gapTolerance`), `projectCurveNoInput`, `missingReference` (input), `missingSketch`, `projectCurveGap`, `projectCurveNotChain`, `invalidValue` (`tolerance`, `faces`), `missingReference` (the face), `invalidValue` (`along`), `projectCurveMisses`, `projectCurveFailed`.

A circle 20 mm above the plate projected straight down onto its top face, kept as a projected curve (appended to the plate of [the overview](overview.md)):

```json
[
  {"type": "plane", "id": "P1", "mode": "offset", "base": {"kind": "std", "id": "front"}, "offset": 20},
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "feature", "id": "P1"},
    "points": [{"id": "c", "x": 20, "y": 10}],
    "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 6}], "constraints": []
  },
  {"type": "projectCurve", "id": "F4", "procedural": true, "sketch": "F3", "faces": ["F2.C1"]}
]
```

Run result: no errors. The marker of `F4`: kind `projected`, mode `direction`, length 37.699 (12π), closed true; every point of the curve is at z = 10.


## offsetCurve

Offsets a curve, or a chain of curves, by a distance in a plane or along a face, and keeps the offset as its definition (an offset curve over the input).

| Field | Type | Default | Meaning |
|---|---|---|---|
| `curves` | list of curve references | | `{"kind": "sketchCurve", "sketch", "entity"}`, `{"kind": "edge", "faces", "at"}` or `{"kind": "curve", "id"}`, in chain order. Each piece is turned to start where the previous one ends. Wins over `curve` and `sketch`. |
| `curve` | feature id | | An earlier curve feature (`helix`, `editCurve`, `projectCurve`, `offsetCurve`, `compositeCurve`). |
| `sketch` | feature id | | A sketch: its non-construction curves, walked into one chain from a free end. |
| `distance` | number | required | Offset distance (mm), not 0. Positive moves along unit(C′ × N): to the right of the direction of travel seen from the side N points to. |
| `normal` | `[x, y, z]` | | N, the normal of the offset plane. |
| `plane` | plane reference | | N from a standard plane, plane feature or planar face. |
| `face` | face name | | Offset in the tangent planes of this face instead (N its outward normal at each point): a curve on a curved face stays on it to first order. |
| `tolerance` | number | `0.001` | Bound of the B-spline the definition converts to (mm). |
| `gapTolerance` | number | `1e-5` | Largest gap between consecutive input pieces (mm). |

Without `normal`, `plane` or `face`, N is the normal of the sketch plane (a `sketch` input) or of the plane the curve lies in. A sketch line drawn from left to right with N = +z therefore moves down (−y) for a positive distance, and a counter-clockwise circle grows.

The offset of lines and circle arcs in their own plane is exact (lines and arcs again); anything else stays an offset curve, evaluated from its definition. The input is read exactly: sketch lines, arcs, circles, ellipses and control-point splines as they are, a through-point spline and a curve feature that is not procedural (`editCurve`, a plain `projectCurve`) as a cubic B-spline through it, a helix from its formula.

Refusals (the ways an offset fails, each with `detail`, `at` and a `hint`):

- `offsetCurveCorner {index, at}`: the input has a tangent discontinuity (a corner between two pieces, at the closing joint of a closed chain, or inside a B-spline), so its offset would have a gap.
- `offsetCurveFold {distance, at, radius}`: the distance passes the radius of curvature (the offset reverses), or the offset of a plane curve runs closer than the distance to another part of the curve (it intersects itself). `radius` is the radius of curvature where it reverses.
- `offsetCurveDirection {at}`: no offset direction: a zero tangent, a tangent along N, or N zero.
- `offsetCurvePlane`: no `normal`, `plane` or `face`, and the curve does not lie in one plane (or is a straight line).

The result appears in `curves` as `[id, {pts, axis: false, t0: 0, t1: 1, procedural: "offset"}]`, with `pts` evaluated on the definition (each line by its ends, every other piece by 128 points). The marker is `{kind, length, closed, pieces, corners, continuity, degree, count, deviation, distance, normal | face}`: `continuity` is the weakest joint (`C0`, `G1`, `C1`, `G2`, `C2`); `degree`, `count` and `deviation` describe the B-spline the definition converts to (deviation 0 when it is exact). A definition that cannot be converted within `tolerance` is `offsetCurveFailed {detail, tolerance}`.

Every feature that takes a curve feature (`{"kind": "curve", "id"}`: the `sweep` and `pipe` path, sweep guides, `curvepattern`, `plane` mode `curve`, `editCurve`, `projectCurve`) takes the result like any other curve; a path made only of lines and arcs is swept along those pieces exactly.

Errors, in order: `invalidValue` (`gapTolerance`), `offsetCurveNoInput`, `missingReference {curve, index}`, `missingSketch`, `offsetCurveGap`, `offsetCurveNotChain`, `invalidValue` (`tolerance`, `distance`), `badExpression`, `offsetCurveCorner`, `missingReference` (`face`, `plane`), `invalidValue` (`normal`), `offsetCurvePlane`, `offsetCurveDirection`, `offsetCurveFold`, `offsetCurveFailed`.

A line and a quarter arc of radius 10, offset 5 toward the centre of the arc, and a tube swept along the offset:

```json
[
  {
    "type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"},
    "points": [{"id": "a", "x": 0, "y": -5}, {"id": "b", "x": 20, "y": -5}, {"id": "c", "x": 20, "y": 5}, {"id": "d", "x": 30, "y": 5}],
    "entities": [{"type": "line", "id": "e1", "p1": "a", "p2": "b"}, {"type": "arc", "id": "e2", "c": "c", "p1": "b", "p2": "d"}],
    "constraints": []
  },
  {"type": "offsetCurve", "id": "O1", "sketch": "S1", "distance": -5},
  {
    "type": "sketch", "id": "S9", "plane": {"kind": "std", "id": "right"},
    "points": [{"id": "c", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 1}], "constraints": []
  },
  {"type": "sweep", "id": "W1", "op": "add", "sketch": "S9", "path": {"kind": "curve", "id": "O1"}}
]
```

Run result: no errors. The marker of `O1`: 2 pieces, length 27.854 (20 + 2.5π), deviation 0 (a line and an arc of radius 5); the tube has volume π · 27.854 = 87.51 mm³. A distance of −12 is `offsetCurveFold` with `radius` 10.


## compositeCurve

Joins curves end to end into one curve and keeps it as a composite (the pieces, each with its own parameter, and the continuity of every joint).

| Field | Type | Default | Meaning |
|---|---|---|---|
| `curves`, `curve`, `sketch` | | | The input, as for [`offsetCurve`](#offsetcurve). |
| `gapTolerance` | number | `1e-5` | Largest distance between the end of a piece and the start of the next (mm). |
| `tolerance` | number | `0.001` | Bound of the B-spline the definition converts to (mm). |

The pieces are taken in the order listed, each turned to run on from the previous one. A gap above `gapTolerance` is `compositeCurveGap {index, gap, tolerance, at}` (`index` the piece after the gap); a sketch whose curves do not form one chain is `compositeCurveNotChain {count, left, points}`. Lines, arcs, circles, ellipses and B-splines convert exactly (deviation 0). The result is published as for `offsetCurve`, with `kind: "composite"`; `corners` counts the joints that are not tangent continuous.

Errors, in order: `invalidValue` (`gapTolerance`), `compositeCurveNoInput`, `missingReference {curve, index}` (or the face of an edge reference), `missingSketch`, `compositeCurveGap`, `compositeCurveNotChain`, `invalidValue` (`tolerance`), `compositeCurveFailed`.

Two edges of the top face of the plate, joined (appended to the plate of [the overview](overview.md)):

```json
{
  "type": "compositeCurve", "id": "C1",
  "curves": [
    {"kind": "edge", "faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10]},
    {"kind": "edge", "faces": ["F2.C1", "F2.S.e2"], "at": [40, 10, 10]}
  ]
}
```

Run result: no errors. The marker of `C1`: 2 pieces, length 60, 1 corner, continuity `C0`.


## sweepSurface

A sheet whose one face is a profile swept along a path, kept as its definition (a procedural sweep surface: S(u, v) = path(u) + M(u) · L(v), L the profile in the frame at the path start, so the face starts exactly on the profile).

| Field | Type | Default | Meaning |
|---|---|---|---|
| `profile` | curve input | required | A string (an earlier curve feature, else a sketch whose non-construction curves form one chain), one curve reference (`{"kind": "sketchCurve", "sketch", "entity"}`, `{"kind": "edge", "faces", "at"}`, `{"kind": "curve", "id"}`) or a list of them in chain order. Several pieces are joined into one composite. |
| `path` | curve input | required | As `profile`. A procedural curve feature (`offsetCurve`, `compositeCurve`, procedural `projectCurve`) is swept along its definition. |
| `frame` | string | `"tangent"` | `tangent`: the profile turns with the path (x = the path tangent, y = unit(up × x), z = x × y). `translate`: the profile is carried without turning. |
| `up` | `[x, y, z]` | see below | Tangent frame only. Never along the path tangent. |
| `caps` | boolean | `false` | Close a closed planar profile on an open path with plane faces at both ends. |
| `tolerance` | number | `0.001` | Bound of the B-spline the definition converts to (mm). |
| `gapTolerance` | number | `1e-5` | Largest gap between consecutive pieces of an input chain (mm). |

Without `up`, the tangent frame takes the normal of the plane the path lies in (the frame then turns only about it), the world axis furthest from a straight path, and +z for any other path.

The sheet is one face `<id>.W` over the whole parameter rectangle: its edges are the profile at the path start, the profile moved rigidly to the path end, and the two rails (the path translated for a `translate` sweep, the exact iso lines of the definition otherwise). A closed profile or a closed path gives a seam instead of two sides; both closed (a circle round a circle) give a closed sheet. With `caps` the end faces are `<id>.C0` (start) and `<id>.C1` (end) and the sheet is a closed shell with outward normals; caps on a closed path are not needed and are not added. The sheet stays a surface body (`knit` with `solid: true` makes a solid of a closed one).

The marker is `{kind: "sweep", faces, area, frame, closed: [path, profile], caps, pathLength, up, volume, degree: [du, dv], count: [nu, nv], deviation}`: `up` for the tangent frame, `volume` with caps; `degree`, `count` and `deviation` describe the B-spline the definition converts to (what STEP export writes).

Refusals, each with a `hint`:

- `sweepSurfaceNoInput {field}`: no `profile` or no `path` (or a sketch with nothing to use).
- `sweepSurfaceFrame {at, up, detail}`: the up direction is along the path tangent somewhere.
- `sweepSurfaceDegenerate {at, detail}`: the path has no tangent somewhere, or the surface has no area (the profile runs along the sweep direction).
- `sweepSurfaceFold {at, radius, distance}`: turning with the path, the profile reaches past the path's centre of curvature (`radius`), so the surface folds over itself.
- `sweepSurfaceCaps {detail}`: `caps` on an open or non-planar profile.
- `sweepSurfaceFailed {detail, tolerance}`: the definition does not convert to a B-spline within `tolerance`.

Errors, in order: `invalidValue` (`gapTolerance`), `missingReference {curve, index}`, `missingSketch`, `sweepSurfaceGap`, `sweepSurfaceNotChain`, `sweepSurfaceNoInput`, `invalidValue` (`tolerance`, `frame`, `up`), `sweepSurfaceDegenerate` (path), `sweepSurfaceFrame`, `sweepSurfaceFold`, `sweepSurfaceDegenerate` (area), `sweepSurfaceCaps`, `sweepSurfaceFailed`. A self-intersection of parts far apart along the path (a path that comes back near itself) is not detected.

A circle of radius 1.5 square to an arc of radius 6 at its start, swept a quarter turn with caps:

```json
[
  {"type": "plane", "id": "P3", "mode": "frame", "origin": [6, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
  {"type": "sketch", "id": "S3", "plane": {"kind": "feature", "id": "P3"}, "points": [{"id": "c", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 1.5}], "constraints": []},
  {
    "type": "sketch", "id": "S4", "plane": {"kind": "std", "id": "front"},
    "points": [{"id": "c", "x": 0, "y": 0}, {"id": "a", "x": 6, "y": 0}, {"id": "b", "x": 0, "y": 6}],
    "entities": [{"type": "arc", "id": "e1", "c": "c", "p1": "a", "p2": "b"}], "constraints": []
  },
  {"type": "sweepSurface", "id": "W1", "profile": "S3", "path": "S4", "caps": true}
]
```

Run result: no errors. Surfaces: `W1`: `W1.W`, `W1.C0`, `W1.C1`. The marker of `W1`: area 88.826 (2π · 1.5 · 6 · π/2), volume 66.620 (π · 1.5² · 6 · π/2), closed `[false, true]`, up `[0, 0, 1]`.


## blendSurface

A sheet whose one face is the rolling-ball blend between two faces, kept as its definition: at each point of the spine a ball of the radius there touches both faces, and the section is the circular arc of the ball from the contact on the first face to the contact on the second.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `faces` | `[face, face]` | required | The two faces the ball rolls on (of the solid or of sheets). |
| `radius` | number or `[start, end]` | required | Ball radius (mm), or a radius varying linearly along the spine from `start` to `end`. Expressions allowed. |
| `sides` | `[s1, s2]` | toward each other | For each face +1 when the ball lies on the side its outward normal points to, −1 against it. The default turns each face toward the other one: on a convex edge of a solid the ball is inside both (a round), on a concave corner outside both (a fillet). |
| `from`, `to` | `[x, y, z]` | | The span: the spine is the line between them. |
| `at` | `[x, y, z]` | | Without `from` / `to` the spine is the edge the two faces share; `at` picks the nearest when they share several. |
| `tolerance` | number | `0.001` | Bound of the B-spline the definition converts to (mm). |

The ball centre at each spine point lies in the plane through it square to the spine. The sheet is one face `<id>.R` bounded by the two contact curves (exact iso lines of the definition, on the two faces) and the two end arcs (circles). Its outward normal agrees with the first face where the ball touches it (away from the ball centre for a round). A closed spine (a circular edge all the way round) gives a seam.

The marker is `{kind: "blend", faces, area, radius: [start, end], sides, span: "edge" | "points", spineLength, closed, degree, count, deviation}`.

Refusals, each with a `hint`:

- `blendSurfaceNoInput`: no `faces`.
- `blendSurfaceSpan {detail}`: the faces share no edge and there is no `from` / `to`, only one of them, or the same point twice.
- `blendSurfaceSides {face, detail}`: the default sides are undefined (one face lies in the surface of the other).
- `blendSurfaceNoContact {at, u, detail}`: no ball of any radius up to the given one touches both faces inside them along the span (wrong `sides`, faces too far apart, a span off the faces).
- `blendSurfaceRadius {radius, maxRadius, at, detail}`: a smaller ball rolls but this one does not (its contact runs off a face, or it does not fit): `maxRadius` is the largest that fits (the radius law scaled down to it).
- `blendSurfaceFailed {detail, tolerance}`: the definition does not convert to a B-spline within `tolerance`.

Errors, in order: `blendSurfaceNoInput`, `invalidValue` (`faces`: not two different faces), `missingReference`, `invalidValue` (`radius`, `tolerance`, `from`, `to`, `at`), `blendSurfaceSpan`, `blendSurfaceSides`, `invalidValue` (`sides`), `blendSurfaceRadius`, `blendSurfaceNoContact`, `blendSurfaceFailed`.

The round of the top front edge of the plate of [the overview](overview.md) (top `F2.C1` at z = 10, front `F2.S.e1` at y = 0, 40 long), appended to it:

```json
{"type": "blendSurface", "id": "B1", "faces": ["F2.C1", "F2.S.e1"], "radius": 3}
```

Run result: no errors. Surfaces: `B1`: `B1.R`, a quarter cylinder about the line y = 3, z = 7. The marker of `B1`: area 188.496 (π · 3 · 40 / 2), sides `[-1, -1]`, span `edge`. A radius of 12 is `blendSurfaceRadius` with `maxRadius` 10 (the front face is 10 high).


## boundarySurface

A sheet on ONE four-sided Coons patch through four boundary curves: a bicubically blended Coons patch (the blending of the `fill` n-sided patches, here on the four curves themselves), sampled and interpolated by a bicubic B-spline. Each boundary is sampled by arc length, so a curve whose speed changes sharply (crowded knots, the clamped end spans of a spline on many points) is followed without its samples sliding along it. A boundary without a tangency condition takes the cross derivative of the bilinearly blended Coons patch, so a surface ruled between two opposite sides comes out exactly: four straight sides give the plane or the bilinear (saddle) patch, two parallel arcs and two lines the cylinder.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `boundaries` | `[input, input, input, input]` | required | Four curve inputs in order round the loop, each as `sweepSurface` reads `profile` (a curve or sketch id, one curve reference, or a list of references joined into one side). Each is turned to start where the one before ends. |
| `continuity` | `"G0"` \| `"G1"` or an array of four | `"G0"` | Per boundary. `G1`: the patch is tangent to the boundary's neighbouring face. `G2`/`G3` are refused. |
| `neighbours` | array of four (face name or `null`) | | The face a `G1` boundary is tangent to. Without it, a `G1` boundary given as an edge reference with one face (`{"kind": "edge", "faces": [face]}`, a sheet's free edge) uses that face. |
| `tolerance` | number | `0.001` | Largest distance (mm) of the patch's sides from the boundary curves. |
| `gapTolerance` | number | `1e-5` | Largest gap (mm) between the ends of two boundaries at a corner, and between the pieces of one boundary. |
| `angleTolerance` | number | `0.1` | Largest angle (degrees) between the patch and a `G1` neighbour along their boundary. |

The sheet is one face `<id>.P` on the B-spline over `[0, 1]²`: boundary 0 is the side v = 0 (u running along it), boundary 1 is u = 1, boundary 2 is v = 1 and boundary 3 is u = 0; the edges are the patch's iso lines. The normal follows the boundaries in the order given by the right-hand rule. A `G1` boundary's cross derivative is `normal × tangent` of the neighbour (pointing into the loop); at its two corners the adjacent boundaries must leave in the neighbour's tangent plane.

**What the check guarantees.** Nothing is returned unless checks independent of the construction pass on the built patch: every side lies within `tolerance` of its boundary curve, measured both ways: from the curve to the patch at 65 even points and at every break of the curve's own structure (each knot of a B-spline, each piece end of a chain) with three points inside each span between them, so a feature of the curve however narrow is seen; and from the patch to the curve at four points per span of the patch's own grid; the patch corners lie on the loop's corners; the patch does not fold (on a grid at least as fine as the patch, 4 samples per span of its own grid and at least 33 × 33, the area element never vanishes but at a corner and the normal never turns over between neighbouring samples: this also catches a fold that stays in one plane); the patch does not pass through itself (a 24 × 24 mesh of it does not cross itself); every `G1` side is within `angleTolerance` of its neighbour at 41 points and, at every one of them but the corners, leaves on the side of the edge away from the face (the face's outward normal crossed with the direction its loop runs along that edge points into the face); a `G1` side that runs along no edge of the face is refused where it lies inside the face, or where a step of 1e-3 of the face's size along the patch's way out lands on the face; the sheet's edges and loop are valid. A side further than `tolerance` from its curve, or a `G1` side above `angleTolerance`, is first built again on a finer grid (up to 129 samples) and refused only if that does not help.

**Inputs refused because the check cannot see them.** The side check needs to know where a boundary curve may change its shape. It knows this for lines, circles, ellipses, conics, sinusoids (their quarter waves), B-splines (their knots), chains (their pieces), offset curves in a plane or along a plane, cylinder, cone, sphere or torus face, curves projected onto such faces (the base curve's breaks: they share its parameter) and edges that are iso lines of such faces or of B-spline faces (the face's knots). Any other boundary (a curve projected onto or offset along a free-form face, an edge of a sweep or blend sheet, any other procedural curve) is refused with `boundarySurfaceCurveType`: convert it to a spline first. A boundary with more than 5000 spans is refused with `boundarySurfaceTooDetailed`, so the whole check stays well under a second.

The marker is `{kind: "boundary", faces, area, continuity: [4], boundaryDeviation, angles: [4], cornerAngles: [4], samples, degree, count, deviation}`: `boundaryDeviation` is the measured largest distance of the sides from the curves, `angles` the measured largest angle (degrees) to each `G1` neighbour (`null` for `G0`), `cornerAngles` the angle between the two boundaries at each corner (at the start of boundary k), `samples` the grid the patch interpolates (17 to 129 per direction).

Refusals, each with `detail` and `hint`:

- `boundarySurfaceNoInput {field, index?}`: no `boundaries`, or a boundary with no curve.
- `boundarySurfaceSides {count}`: not four boundaries.
- `boundarySurfaceGap {gap, gapTolerance, boundaries, at}`: two boundaries do not quite meet at a corner (the gap is above `gapTolerance` but below 5% of the shorter one); the same code with `index` and no `boundaries` is a gap inside one boundary's chain. With `tolerance` instead of `gapTolerance`: a corner gap that `gapTolerance` accepts but that is wider than `tolerance` (the patch's side cannot lie within `tolerance` of both curves there; raise `tolerance` to at least the gap). A gap up to `tolerance` is built.
- `boundarySurfaceNotClosed {gap, boundaries, at}`: the boundaries do not close a loop (an open loop, or the boundaries listed out of loop order).
- `boundarySurfaceCorner {boundaries | boundary, angle, at}`: a boundary of no length, or a corner where the two boundaries are within 2 degrees of tangent: a cusp (they leave in the same direction) or a smooth run-on (no corner; fill a smooth outline with `fill` and `patch: "nSided"`).
- `boundarySurfaceCrossing {boundaries, at}`: a boundary crosses itself, or two boundaries cross or touch (within `tolerance`) away from their shared corner (a bow tie).
- `boundarySurfaceContinuity {boundary, face, angle, angleTolerance, at}`: `G2`/`G3` asked; a `G1` boundary with no neighbouring face, not on its face, or whose adjacent boundary leaves a corner out of the face's tangent plane; the measured angle above `angleTolerance`; or the patch turning back over the face.
- `boundarySurfaceDeviation {deviation, tolerance, boundary | boundaries, at}`: a side or a corner of the patch further than `tolerance` from the curves.
- `boundarySurfaceFolds {at}`: the patch folds over itself (its normal turns over, or its area element vanishes inside it: a non-convex quad with straight sides, for example) or passes through itself.
- `boundarySurfaceCurveType {boundary}`: a boundary whose structure the side check cannot know (see above); convert it to a spline first.
- `boundarySurfaceTooDetailed {boundary, spans}`: a boundary with more than 5000 spans between its control points or pieces; split it or refit it with fewer points.
- `boundarySurfaceFailed {detail}`: no patch could be built, or the sheet is not valid.

Errors, in order: `boundarySurfaceNoInput`, `invalidValue` (`boundaries`), `boundarySurfaceSides`, `invalidValue` (`gapTolerance`, `tolerance`, `angleTolerance`, `continuity`, `neighbours`), `boundarySurfaceContinuity` (G2/G3), `missingReference`, `missingSketch`, `boundarySurfaceGap` and `boundarySurfaceNotChain` (a boundary's own chain), `boundarySurfaceGap` (a corner), `boundarySurfaceNotClosed`, `boundarySurfaceGap` (wider than `tolerance`), `boundarySurfaceCorner`, `boundarySurfaceCrossing`, `boundarySurfaceContinuity` (neighbours), `boundarySurfaceDeviation` or `boundarySurfaceFailed` (build), `boundarySurfaceCurveType`, `boundarySurfaceTooDetailed`, then the checks: `boundarySurfaceDeviation`, `boundarySurfaceFolds`, `boundarySurfaceContinuity`, `boundarySurfaceFailed`. Not covered: two- and three-sided loops (use `fill` with `patch: "nSided"`), curvature (G2) continuity, a loop that closes on itself in one direction (a tube).

Known limits (refused, not built wrong): a side whose speed is zero at an end (x = t⁵) is `boundarySurfaceCorner` (no direction there); the default tolerances are absolute, so a loop about 1e-3 mm across needs a smaller `tolerance` (else `boundarySurfaceCrossing`, whose detail then says so) and one about 1e6 mm across a larger one (else `boundarySurfaceDeviation`); a side with detail finer than 129 samples can carry (a wiggle every 1.7 mm on 100 mm) is `boundarySurfaceDeviation`.

The four top edges of the plate of [the overview](overview.md) (top `F2.C1` at z = 10, sides `F2.S.e1` to `F2.S.e4`, 40 × 20), appended to it:

```json
{"type": "boundarySurface", "id": "B1", "boundaries": [
  {"kind": "edge", "faces": ["F2.C1", "F2.S.e1"]}, {"kind": "edge", "faces": ["F2.C1", "F2.S.e2"]},
  {"kind": "edge", "faces": ["F2.C1", "F2.S.e3"]}, {"kind": "edge", "faces": ["F2.C1", "F2.S.e4"]}]}
```

Run result: no errors. Surfaces: `B1`: `B1.P`, the plane z = 10 over the top. The marker of `B1`: area 800. The same with `"continuity": ["G1", "G0", "G0", "G0"], "neighbours": ["F2.S.e1", null, null, null]` is `boundarySurfaceContinuity`: the adjacent top edges leave the corners at 90 degrees to the front face's plane.


## editCurve

Rebuilds picked curves as one B-spline and lets a client reshape it by its control points.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `curves` | list of curve references | required | `{"kind": "curve", "id": ...}` (an earlier curve feature), `{"kind": "sketchCurve", "sketch": ..., "entity": ...}` or `{"kind": "edge", "faces": [..], "at": [..]}`. |
| `method` | string | | `count` (a fixed number of control points) or `tolerance`. |
| `degree` | number | `5` | B-spline degree. |
| `count` | number | | Control points, for `method: "count"`. |
| `tolerance` | number | `0.01` | For `method: "tolerance"`. |
| `keepEnds` | boolean | `true` | Keep the end points. |
| `keepTangents`, `keepCorners` | boolean | `false` | Keep end tangents / corners. |
| `entries`, `planar`, `plane` | | | Control-point edits and planar constraint. |

It makes a curve and no faces. The result is a curve in `curves` and a marker with the control net, weights, knots and the deviation. Errors: `editCurveNoInput`, `editCurveInputMissing {curve}`, `editCurveDegree`, `editCurveNotChain`, `editCurveNotSmooth`, `editCurveTooFewPoints`, `editCurveTooManyPoints`, `editCurveWeight`, `editCurveNoPlane`.

Appended to the document of the projection above:

```json
{
  "type": "editCurve", "id": "F5", "curves": [{"kind": "curve", "id": "F4"}], "method": "count",
  "count": 8, "degree": 3
}
```

Run result: no errors; 6 faces, volume 8000 mm³. Marker of `F5`: degree 3, 8 control points, deviation 0.033297.


## 3D sketches

A `sketch3d` feature holds points with three coordinates, curves in space and constraints. It is not on a plane, so it has no `plane` field and no profiles; it serves as a path (`sweep`, `normal` planes) and as a place to draw curves.

| Field | Type | Meaning |
|---|---|---|
| `points` | array | `{"id", "x", "y", "z", "fixed"}`. Missing coordinates read as 0. |
| `entities` | array | `line` (`p1`, `p2`), `arc` (`c`, `p1`, `p2`), `spline` (`pts`, `closed`), `cvspline` (`pts`, `degree`, `knots`, `closed`), `point` (`p`) and `ref` (a curve of another sketch with its own B-spline definition). Circles and ellipses are not part of 3D sketches and are dropped. |
| `constraints` | array | Same shape as the 2D constraints, with `fix` taking `[x, y, z]`. |

3D constraint types: `coincident`, `alongX`, `alongY`, `alongZ`, `parallel`, `perpendicular`, `equal`, `collinear`, `pointOnLine`, `midpoint`, `corner`, `fix`, `onPlane`, `tangent`, `g1`, `g2`, `g3`, `onCurve`, `tension`, `distance`, `radius` and `angle`. `alongX` makes a line (or two points) parallel to the X axis, and likewise for Y and Z; the others follow the 2D constraints of the same name. As in 2D, a constraint with an `expr` is re-solved when its value changes and the solved sketch is returned; otherwise the points are used as written.

The reply lists each 3D sketch in `sketches3` as `[id, {sketch}]`, normalised like a 2D sketch (missing arrays added, coordinates converted).

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch3d", "id": "F1",
      "points": [
        {"id": "a", "x": 0, "y": 0, "z": 0, "fixed": true},
        {"id": "b", "x": 10, "y": 1, "z": 1}
      ],
      "entities": [{"type": "line", "id": "e1", "p1": "a", "p2": "b"}],
      "constraints": [
        {"id": "k1", "type": "distance", "refs": ["a", "b"], "value": 10, "expr": "=12"},
        {"id": "k2", "type": "alongX", "refs": ["e1"]}
      ]
    }
  ]
}
```

Run result: no errors; no solid body. `sketches3` holds the solved sketch: `b` moved from (10, 1, 1) to (12, 0, 0).


As a sweep path, a 3D sketch holds an open chain of `line` and `arc` entities joined end to end, tangent at every joint that involves an arc (see [sweep](features-solids.md#sweep): a tube bent in space), or exactly one open `spline` (plus points and lines that give its end tangents through `tangent` constraints). The profile is carried along by a rotation-minimising frame. The profile must be normal to the spline's start direction, which a tangent line can fix:

```json
{
  "format": "ck-part", "version": 1,
  "features": [
    {
      "type": "sketch3d", "id": "F1",
      "points": [
        {"id": "a", "x": 0, "y": 0, "z": 0},
        {"id": "b", "x": 0, "y": 10, "z": 3},
        {"id": "c", "x": 0, "y": 20, "z": 8},
        {"id": "d", "x": 0, "y": 30, "z": 20},
        {"id": "t", "x": 0, "y": -5, "z": 0}
      ],
      "entities": [
        {"type": "spline", "id": "e1", "pts": ["a", "b", "c", "d"]},
        {"type": "line", "id": "e2", "p1": "a", "p2": "t"}
      ],
      "constraints": [{"id": "k1", "type": "tangent", "refs": ["e1", "e2"]}]
    },
    {
      "type": "sketch", "id": "F2", "plane": {"kind": "std", "id": "top"},
      "points": [{"id": "c", "x": 0, "y": 0}],
      "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 2}], "constraints": []
    },
    {"type": "sweep", "id": "F3", "op": "add", "sketch": "F2", "path": {"kind": "sketch", "id": "F1"}}
  ]
}
```

Run result: no errors; 4 faces, volume 470.6909 mm³. The tangent line fixes the start direction of the spline (along -y from `t` to `a`), which is normal to the top plane where the profile lies. Faces `F3.S.e1~2`, `F3.S.e1~1`, `F3.C0`, `F3.C1`.


## Not built

The feature types `surfaceOffset`, `cutWithSurface`, `dome` and `splitLine` are accepted as names (they are not `unknownFeature`) but are not implemented: they fail with the error code `TODO(rebuild): <type> needs ck-ops`.

## See also

- [Solids from sketches](features-solids.md)
- [Edge and face edits](features-edits.md)
- [Sketches](sketches.md)
- [Planes](planes.md)
- [Persistent names](../kernel/naming.md)
