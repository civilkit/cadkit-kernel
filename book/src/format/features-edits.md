# Edge and face edits

These features change the body that earlier features made: they round or bevel edges (`fillet`, `chamfer`), tilt faces (`draft`), hollow the body (`shell`), cut holes and threads (`hole`, `thread`), add or cut a band along a rim (`lip`), push faces (`moveFace`) and remove whole bodies (`deleteBody`). They refer to faces by name and to edges by the two faces that meet there (see [identifiers and references](references.md)). The examples append a feature to the plate of [the overview](overview.md) (40 x 20 x 10 mm, faces `F2.C0`, `F2.C1`, `F2.S.e1` ... `F2.S.e4`).

A failed edit leaves the body as it was before the feature.

## fillet

Rounds edges with a circular arc.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `radius` | number or expression | `0` | Radius in mm. It must be above 0 (`invalidValue`). |
| `edges` | list of edge picks | required | `{"faces": [a, b], "at": [x, y, z]}`; optional `radius` or `radii` per pick. No edges, or an edge that cannot be found, is `missingEdge`. |
| `profile` | string | `"circular"` | `circular`, `conic` (`rho` between 0 and 1, default 0.5; `filletRho` otherwise), `chord` (the radius is the chord width `w`: on an edge whose faces turn by `phi` the round is the circular one of radius `w / (2 sin(phi / 2))`, so when every picked edge turns by the same angle the result is that circular round, corners included; a corner where picks of different angles meet is refused, `blendCorner`) or `curvature` (`shape` between 0.1 and 1, default 0.5; `filletShape` otherwise). `filletType: "distances"` and `"fullRound"` have a section of their own and do not use it: they build as without it, with the warning `filletProfileIgnored`. |
| `propagate` | boolean | `false` | Grow the selection along edges that continue the picked ones tangentially (the outline of a rounded rectangle from one pick). |
| `filletType` | string | omitted | Leave it out for a constant radius. `"variable"` (see below) and `"fullRound"` are the only accepted values; any other string, including `"circular"`, is `unsupported`. |
| `radii` | `[near, far]` | none | `variable`: the radius at the end of each picked edge nearer the pick point, and at the other end. Both at least 0, not both 0. |
| `radiusLaw` | string | `"linear"` | `variable`: how the radius runs between the radii. `"linear"`: straight. `"smooth"`: a cubic with no slope at the ends of the edge (SolidWorks' smooth transition), `near + (far - near)(3s² - 2s³)` with `s` the fraction of the edge from its near end; at inner `points` the slope is monotone, so the radius never leaves the two radii next to it. Any other value is `invalidValue {field, detail, hint}`. |
| `points` | list of `{at, radius}` | none | `variable`: radii at inner points of every picked edge, `at` the fraction of the edge from its near end (strictly between 0 and 1, increasing), `radius` above 0; a pick may carry its own `points`. Bad entries are `invalidValue {field: "points", detail, hint}`; a radius too large for the faces is `blendTooLarge`. |
| `side1`, `center`, `side2` | face names | none | `fullRound`: the three faces the ball rolls between. |
| `startOffset`, `endOffset` | number or expression, mm | none (0) | Partial edge: the round stops this far from the end of each picked edge that is nearer its pick point (`startOffset`) and from the other end (`endOffset`). Each at least 0; together they must leave part of the edge (`invalidValue {field, detail, hint, length}`). Not with `propagate`. See "Partial edges" below. |
| `cornerStyle` | string | `"mitre"` | `"mitre"` or `"smooth"`: at the sharp corners of the rim of an extruded profile with curved and straight sides, the two rim rounds cross in a crease (`mitre`) or meet in a patch tangent to both (`smooth`). Elsewhere the rounds meet in the rolling-ball corner or a crease either way, and `smooth` gives the same body with the warning `cornerStyleIgnored`. The `blendOptions` query answers `fillet.cornerStyle: {ok, reason?}`. |
| `setback` | number or expression, mm | none (automatic) | Distance along each edge from a vertex where three rounded edges meet to the corner patch. 0 or absent: the rolling-ball sphere patch. See "Corner setback" below. |

A pick may carry its own `radius` (that edge is rounded with it; the feature's `radius` is the default) or, for a variable fillet, its own `radii` and `points`. Edges that meet at a vertex with different radii end in a mitre and the feature carries a `cornerNotTangent {deviation}` warning with the largest normal jump in degrees. Edges that meet at a vertex of a variable fillet must have the same radius there (`variableRadiusMismatch`).

Faces: `B0`, `B1`, ... one per rounded edge in the order of the picks; `V0`, ... for the spherical patch where three rounded edges meet at a convex corner (the setback patch, with `setback`).

### Partial edges

`startOffset` and `endOffset` (fillet and chamfer) make the blend run along only part of each picked edge. The offsets are distances in mm along the edge, counted from the end nearer the pick point (`startOffset`) and from the other end (`endOffset`), the same convention as `radii: [near, far]`; pick the edge near the end you mean. They apply to every edge of the feature. The blend ends in a flat cut square to the edge, so a partial blend leaves a step; the blend is a cylinder (fillet) or plane (chamfer) over `length - startOffset - endOffset`, and the volume removed is that length times the section ((1 - pi/4) r² for a round, d²/2 for an equal chamfer). A circular edge is offset along its arc. Where an offset stops a blend short of a vertex, no corner patch is built there. Offsets are refused with `propagate` and, for a round, on free-form (B-spline) edges (`blendUnsupported`).

```json
{
  "type": "fillet", "id": "F3", "radius": 2, "startOffset": 5, "endOffset": 10,
  "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10]}]
}
```

Run result: no errors; volume 8000 - 25 x (4 - pi) = 7978.5398 mm³ (the 40 mm edge, 25 mm blended).

### Corner setback

`setback` (fillet) sets where the three rounds of a vertex end and the corner patch begins, measured along each edge from the vertex. The natural setback of equal rounds on a right-angle corner is the radius: that gives the rolling-ball sphere patch, and a setback at or below it changes nothing (warning `blendSetbackAdjusted` when it was below). A larger setback builds a six-sided free-form patch `V<k>` that meets each round along its arc and the legs between them, which blends the corner more softly; unequal radii at the vertex are then blended with this patch instead of a mitre. The setback is limited to 0.45 of the shortest of the three edges. Warnings: `blendSetbackAdjusted {requested, applied, min, max, detail}` (the value was moved into the range the radii and edges allow) and `blendSetbackUnused {requested, detail}` (no vertex of the selection has exactly three selected edges between planes, so nothing used it). A setback that cannot be built at a vertex is the blend error of the cause (`blendTooLarge`, `blendUnsupported`) with the vertex in `detail`. Chamfers take no `setback`.

```json
{
  "type": "fillet", "id": "F3", "radius": 2,
  "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10]}]
}
```

Run result: no errors; 7 faces, volume 7965.6637 mm³. The new face is `F3.B0`. The removed material is 40 x (4 - pi 2²) / 4 = 34.3363 mm³.


A pick may set its own radius:

```json
{
  "type": "fillet", "id": "F3", "radius": 2,
  "edges": [
    {"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10], "radius": 1},
    {"faces": ["F2.C1", "F2.S.e3"], "at": [20, 20, 10]}
  ]
}
```

Run result: no errors; 8 faces, volume 7957.0796 mm³. Faces `F3.B0`, `F3.B1`: the first edge has radius 1 and the second the default 2.


A variable radius, 1 mm at the end of the edge nearer the pick and 3 mm at the other:

```json
{
  "type": "fillet", "id": "F3", "filletType": "variable", "radii": [1, 3],
  "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10]}]
}
```

Run result: no errors; 7 faces, volume 7962.8023 mm³.


`propagate` follows tangent edges; here the second pick is the next edge of the outline:

```json
{
  "type": "fillet", "id": "F3", "radius": 2, "propagate": true,
  "edges": [
    {"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10]},
    {"faces": ["F2.C1", "F2.S.e2"], "at": [40, 10, 10]}
  ]
}
```

Run result: no errors; 8 faces, volume 7949.2625 mm³. Faces `F3.B0`, `F3.B1`.


`fullRound` rolls a ball between two side faces and a centre face; the centre face vanishes:

```json
{
  "type": "fillet", "id": "F3", "filletType": "fullRound", "side1": "F2.S.e1", "center": "F2.C1",
  "side2": "F2.S.e3"
}
```

Run result: no errors; 4 faces, volume 6283.1853 mm³. The 10 mm high plate becomes a half cylinder of radius 10: pi 10² / 2 x 40 = 6283.1853. The top face is gone and one round face `F3.B0` remains.


A radius the faces cannot take:

```json
{
  "type": "fillet", "id": "F3", "radius": 15,
  "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10]}]
}
```

Run result: errors `F3`: `blendOverflow` `{"detail":"F3.B0: spring leaves its face away from its edges"}`; 6 faces, volume 8000 mm³.


Errors: `invalidValue` (radius not above 0, bad `radii`, a negative or too long `startOffset` / `endOffset` / `setback`: `{field, detail, hint}`), `missingEdge`, `blendOverflow {detail}` (the round leaves its faces), `blendTooLarge`, `blendFailed {detail}`, `blendUnsupported` (also a variable fillet with an end radius of 0), `unsupported {what}`, `filletRho`, `filletShape`, `variableRadiusMismatch`, `fullRoundUnsupported`, `missingReference` (a face of `fullRound`), `badExpression`. Warnings: `blendSetbackAdjusted`, `blendSetbackUnused`, `cornerNotTangent`, `cornerStyleIgnored {detail}` (`cornerStyle: "smooth"` where it does not apply; the result is the mitre's), `filletProfileIgnored {detail}` (a `profile` other than circular on a two-distance fillet or a full round; the result is the same without it).

## chamfer

Bevels edges.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `chamferType` | string | `"equal"` | `equal`, `distances` (alias `distanceDistance`), `angle` (alias `angleDistance`), `vertex`. Any other value is `unsupported {what: "chamfer <type>"}`. |
| `distance` | number or expression | `0` | The leg length. Must be above 0. |
| `distance2` | number or expression | `distance` | `distances`: the leg on the second face. |
| `angle` | number or expression | none | `angle`: degrees between the chamfer and the first face. |
| `face` | face name | first face of each pick | The face on which `distance` is measured. Every pick must border it. |
| `flip` | boolean | `false` | Swaps the two legs. |
| `propagate` | boolean | `false` | As for `fillet`. |
| `edges` | list of edge picks | required | For `vertex`: one pick `{"faces": [f1, f2, f3], "at": [..]}` naming the three faces of the corner. |
| `distance3` | number or expression | `distance` | `vertex`: the third leg (`distance2` is the second). |
| `startOffset`, `endOffset` | number or expression, mm | none (0) | Partial edge, as for `fillet`: the chamfer stops this far from the end of each picked edge nearer its pick point (`startOffset`) and from the other end (`endOffset`). |

A chamfer has constant legs along its edge: there is no variable chamfer (setbacks that differ at the two ends of an edge). A variable `fillet` has `radii`. The order of the `edges` list does not change the result.

For `distances` and `angle`, `distance` is measured on the first face of the pick (the first entry of `faces`) unless `face` names it. Picks of one feature must agree on which face comes first (mixed orders are `unsupported`); naming `face` makes a ring of edges agree.

A circular edge beside a ball (a sphere face centred on the edge's axis: a hemisphere's rim, a bore through a ball, a ball on a plate) takes `equal`, `distances` and `angle`. On the ball a distance is the straight-line chord from the edge to where the chamfer meets the ball, not a length along its surface. An `angle` is measured on the face that is not the ball: when the ball is the first face, name the other face with `face` (an angle measured from the ball is `blendUnsupported`). A distance that reaches past the end of its face, onto its far rim, or to the axis (past a cap's apex) is `blendOverflow`.

Faces: `B0`, `B1`, ... per chamfered edge.

```json
{
  "type": "chamfer", "id": "F3", "chamferType": "equal", "distance": 2,
  "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10]}]
}
```

Run result: no errors; 7 faces, volume 7920 mm³. Removed: 40 x 2 x 2 / 2 = 80 mm³. New face `F3.B0`.


Two distances; `distance` is on the first face of the pick:

```json
{
  "type": "chamfer", "id": "F3", "chamferType": "distances", "distance": 2, "distance2": 3,
  "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10]}]
}
```

Run result: no errors; 7 faces, volume 7880 mm³. Removed: 40 x 2 x 3 / 2 = 120 mm³; 2 mm on `F2.C1` (the first face of the pick) and 3 mm on `F2.S.e1`.


A distance and an angle:

```json
{
  "type": "chamfer", "id": "F3", "chamferType": "angle", "distance": 2, "angle": 30,
  "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 10]}]
}
```

Run result: no errors; 7 faces, volume 7953.812 mm³.


A vertex chamfer cuts off a corner:

```json
{
  "type": "chamfer", "id": "F3", "chamferType": "vertex", "distance": 2,
  "edges": [{"faces": ["F2.C1", "F2.S.e1", "F2.S.e4"], "at": [0, 0, 10]}]
}
```

Run result: no errors; 7 faces, volume 7998.6667 mm³.


Errors: `invalidValue` (distance not above 0), `missingEdge`, `unsupported`, `chamferVertexEdges` (the corner does not have three edges), `blendTooLarge`, `blendOverflow`, `blendFailed`, `blendUnsupported`.

## draft

Tilts faces about a neutral plane.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `neutral` | plane reference | required | The plane that stays put: a standard plane, a plane feature or a planar face. Its normal is the pull direction (reversed by `flip`). A face neutral pulls into its material. |
| `faces` | list of face names | required | The faces to tilt. A name without `~k` selects every piece. Faces that continue a drafted face tangentially are drafted with it. |
| `angle` | number or expression | `0` | Degrees. |
| `flip` | boolean | `false` | Reverses the pull direction. |

Faces that can be drafted: planes (they turn about the line where they meet the neutral plane), cylinders whose axis is the pull direction (they become cones), and the walls of an extruded ellipse or spline swept along the pull direction (closed or open). Such a wall becomes a ruled B-spline surface: each point of the section moves along the pull and in or out by `tan(angle)` per unit of height from the neutral plane, as a plane face would. The surface is exact along the pull; across it the offset direction is fitted through 257 points of the section. Other faces (spheres, tori, free-form surfaces, an extrusion not swept along the pull) give `draftUnsupported` or `draftAxisNotParallel`.

Face names do not change. An `angle` of 0 (also the default when `angle` is missing) is `invalidValue`. Errors: `nothingToCut` (no body), `missingReference` (neutral or faces), `noFaces`, `draftParallelFace`, `draftAxisNotParallel`, `draftUnsupported`, `draftTangentFaces`, `draftTooLarge {detail}` (an edge turns over; for tapers that close to a point `maxHeight`), `draftFailed`, `invalidValue`.

```json
{
  "type": "draft", "id": "F3", "neutral": {"kind": "std", "id": "front"}, "faces": ["F2.S.e1"],
  "angle": 5
}
```

Run result: no errors; 6 faces, volume 7825.0227 mm³. The face `F2.S.e1` keeps its name and leans by 5 degrees; the volume drops by 174.9773 mm³.


With a face as neutral plane, the four sides tilt towards the bottom:

```json
{
  "type": "draft", "id": "F3", "neutral": {"kind": "face", "id": "F2.C0"},
  "faces": ["F2.S.e1", "F2.S.e2", "F2.S.e3", "F2.S.e4"], "angle": 5
}
```

Run result: no errors; 6 faces, volume 7485.2737 mm³.


An angle that turns an edge over:

```json
{
  "type": "draft", "id": "F3", "neutral": {"kind": "std", "id": "front"}, "faces": ["F2.S.e1"],
  "angle": 80
}
```

Run result: errors `F3`: `draftTooLarge` `{"detail":"edge between F2.S.e2 and F2.C1 turns over"}`; 6 faces, volume 8000 mm³.


## shell

Hollows the body to a wall thickness, removing the listed faces.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `faces` | list of face names | required | The faces to open. An empty list closes the cavity. A name that does not exist is `missingReference`. |
| `thickness` | number or expression | `0` | Wall thickness; must be above 0. |
| `outward` | boolean | `false` | Grow the wall outwards instead of inwards. |

Every wall face is doubled: the outer face and the face of the cavity share a name and are told apart as `~1` and `~2` (see [identifiers and references](references.md)). A body with several bodies in it shells only the body that holds the opened faces.

```json
{"type": "shell", "id": "F3", "faces": ["F2.C1"], "thickness": 2}
```

Run result: no errors; 11 faces, volume 3392 mm³. Volume 40 x 20 x 10 - 36 x 16 x 8 = 3392. Faces `F2.C0~1`, `F2.S.e1~1`, `F2.S.e2~2`, `F2.S.e3~2`, `F2.S.e4~1`, `F2.C1`, `F2.C0~2`, `F2.S.e1~2`, `F2.S.e2~1`, `F2.S.e3~1`, `F2.S.e4~2`.


```json
{"type": "shell", "id": "F3", "faces": ["F2.C1"], "thickness": 2, "outward": true}
```

Run result: no errors; 11 faces, volume 4672 mm³. The walls grow outwards: box [-2,-2,-2] to [42,22,10].


Errors carry numbers when the limit is known: `shellTooThick {detail, limit, minRadius, maxThickness, face}` where `limit` is `"curvature"` (the offset passes a centre of curvature) or `"thin"` (two sheets closer than twice the thickness) and `maxThickness` a thickness that works. Others: `nothingToCut`, `invalidValue`, `missingReference`, `shellUnsupported`, `shellFailed`, `offsetUnsupported` and `offsetTooLarge` (both with `detail`).

```json
{"type": "shell", "id": "F3", "faces": ["F2.C1"], "thickness": 12}
```

Run result: errors `F3`: `shellTooThick` `{"detail":"an edge reverses","limit":"thin","minRadius":19.5,"maxThickness":9.26}`; 6 faces, volume 8000 mm³.


## hole

Cuts holes at the `point` entities of a sketch, into the face the sketch lies on.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `sketch` | feature id | required | A sketch with `point` entities. The holes go against the sketch normal (into the material of a sketch on a face). A sketch with no points is `holeNoPoints`. |
| `standard` | string | | Read and ignored: the only table is ISO. |
| `size` | string | none | `M2`, `M2.5`, `M3`, `M4`, `M5`, `M6`, `M8`, `M10`, `M12`, `M16`, `M20` or `M24`. |
| `fit` | string | `"normal"` | `normal`, `tap` (simple holes only), `close` or `loose`. |
| `kind` | string | `"simple"` | `simple`, `cbore` (counterbore), `countersink` (alias `csk`) or `csink` (the older spelling: a plain hole unless `cskDiameter` is given). |
| `diameter` | number or expression | none | A plain diameter instead of `size`/`fit` for a simple hole; also for the other kinds when the table does not apply (see below). |
| `end` | string | `"blind"` | `blind` uses `depth`; any other value is through the whole body. |
| `depth` | number or expression | `0` | Depth of a blind hole. A blind hole needs a depth above 0: with `depth` missing or 0 the cut has no volume and the feature fails with `booleanFailed` (`params.issue: "openEdge"`, `params.faces` the face the sketch lies on), a misleading code for a missing depth. |
| `tip` | boolean | `false` | A blind hole ends in a 118 degree drill-point cone. |
| `flip` | boolean | `false` | Cut along the sketch normal instead of against it. |
| `target` | selection or list | none | Drill only the named bodies (`{"body":"A"}`); see `target` in [solids](features-solids.md). Without it the holes cut every body they meet. |
| `cboreDiameter`, `cboreDepth` | number or expression | table | Counterbore size. Each is independent. |
| `cskDiameter`, `cskAngle` | number or expression | table, `90` | Countersink head diameter and included angle in degrees. |

**Many points.** One `hole` feature takes any number of points; the cost grows about in step with the number of holes. Each hole is a separate tool solid; a hole is united with another only when the two overlap or touch, and all the tools are then cut from the body in one step. (Earlier builds folded every hole into one growing union, which made the time grow with the square of the number of points: 10 x 10 holes took 7.6 s, 20 x 20 about 131 s and 30 x 30 about 748 s.) On the build machine a 30 x 30 grid of through holes in one feature (900 holes, 906 faces) now takes about 3.3 s, 20 x 20 about 1.2 s and 10 x 10 under 0.1 s. The faces, their names and the volume are the same as before. Above a few hundred points the default feature time limit (when a clock is present) can still trip on a slow machine; split the points over several `hole` features or raise the limit.

The hole diameter by size and fit, and the head sizes (mm):

| Size | `tap` | `close` | `normal` | `loose` | Counterbore diameter | Counterbore depth | Countersink head |
|---|---|---|---|---|---|---|---|
| M2 | 1.6 | 2.2 | 2.4 | 2.6 | 4.3 | 2.3 | 4.4 |
| M2.5 | 2.05 | 2.7 | 2.9 | 3.1 | 5.0 | 2.8 | 5.5 |
| M3 | 2.5 | 3.2 | 3.4 | 3.6 | 6.5 | 3.4 | 6.5 |
| M4 | 3.3 | 4.3 | 4.5 | 4.8 | 8.0 | 4.4 | 8.6 |
| M5 | 4.2 | 5.3 | 5.5 | 5.8 | 10.0 | 5.4 | 10.4 |
| M6 | 5.0 | 6.4 | 6.6 | 7.0 | 11.0 | 6.4 | 12.4 |
| M8 | 6.8 | 8.4 | 9.0 | 10.0 | 15.0 | 8.6 | 16.4 |
| M10 | 8.5 | 10.5 | 11.0 | 12.0 | 18.0 | 10.6 | 20.4 |
| M12 | 10.2 | 13.0 | 13.5 | 14.5 | 20.0 | 12.6 | 24.4 |
| M16 | 14.0 | 17.0 | 17.5 | 18.5 | 26.0 | 16.6 | 32.4 |
| M20 | 17.5 | 21.0 | 22.0 | 24.0 | 33.0 | 20.6 | 40.4 |
| M24 | 21.0 | 25.0 | 26.0 | 28.0 | 40.0 | 24.8 | 48.4 |

For counterbore and countersink holes the `tap` fit reads as `normal`. A countersink cone starts with the head diameter at the top face and tapers to the hole diameter; its depth is `(head - d) / 2 / tan(angle / 2)`.

A `diameter` also serves a counterbore or countersink when no table `size` applies, but then the step or cone must be given (`cboreDiameter` and `cboreDepth`, or `cskDiameter`). If one is missing the hole is drilled as a simple hole of `diameter` and the reply carries a warning `holeDowngraded {requested, built: "simple", missing, detail, hint}`.

Faces made by one hole (the top disc lies in the existing face and has no name), with `~k` appended per point when the sketch has several:

| Kind | Faces |
|---|---|
| `simple` | `h1` wall, `h2` bottom (the cone with `tip`). |
| `cbore` | `h1` counterbore wall, `h2` step floor, `h3` hole wall, `h4` bottom. |
| `countersink` | `K0` cone, `h1` wall, `h2` bottom. |

A `through` hole has no bottom face. All faces are written `<feature>.S.<tag>`, for example `F4.S.h1`.

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "p1", "x": 10, "y": 10}], "entities": [{"type": "point", "id": "e1", "p": "p1"}],
    "constraints": []
  },
  {
    "type": "hole", "id": "F4", "sketch": "F3", "standard": "iso", "size": "M6", "fit": "normal",
    "kind": "simple", "end": "blind", "depth": 6
  }
]
```

Run result: no errors; 8 faces, volume 7794.7283 mm³. Diameter 6.6, depth 6: 205.2717 mm³ removed = pi 3.3² 6. Faces `F4.S.h2`, `F4.S.h1`.


Counterbore:

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "p1", "x": 10, "y": 10}], "entities": [{"type": "point", "id": "e1", "p": "p1"}],
    "constraints": []
  },
  {
    "type": "hole", "id": "F4", "sketch": "F3", "standard": "iso", "size": "M5", "fit": "normal",
    "kind": "cbore", "end": "blind", "depth": 8
  }
]
```

Run result: no errors; 10 faces, volume 7514.1134 mm³. Faces `F4.S.h4`, `F4.S.h3`, `F4.S.h2`, `F4.S.h1`.


Countersink, through:

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "p1", "x": 10, "y": 10}], "entities": [{"type": "point", "id": "e1", "p": "p1"}],
    "constraints": []
  },
  {
    "type": "hole", "id": "F4", "sketch": "F3", "standard": "iso", "size": "M5", "fit": "normal",
    "kind": "countersink", "end": "through"
  }
]
```

Run result: no errors; 8 faces, volume 7695.159 mm³. Faces `F4.S.K0`, `F4.S.h1`.


Two holes from one sketch:

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "p1", "x": 10, "y": 10}, {"id": "p2", "x": 30, "y": 10}],
    "entities": [{"type": "point", "id": "e1", "p": "p1"}, {"type": "point", "id": "e2", "p": "p2"}],
    "constraints": []
  },
  {
    "type": "hole", "id": "F4", "sketch": "F3", "standard": "iso", "size": "M6", "fit": "tap",
    "kind": "simple", "end": "blind", "depth": 6
  }
]
```

Run result: no errors; 10 faces, volume 7764.3806 mm³. Faces `F4.S.h2~1`, `F4.S.h1~1`, `F4.S.h2~2`, `F4.S.h1~2`.


A plain diameter without the step dimensions downgrades a counterbore:

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "p1", "x": 10, "y": 10}], "entities": [{"type": "point", "id": "e1", "p": "p1"}],
    "constraints": []
  },
  {
    "type": "hole", "id": "F4", "sketch": "F3", "kind": "cbore", "diameter": 7.5, "end": "blind",
    "depth": 6
  }
]
```

Run result: no errors; warnings `F4`: `holeDowngraded` `{"requested":"counterbore","built":"simple","missing":["cboreDiameter","cboreDepth"],"detail":"the counterbore has no cboreDiameter or cboreDepth to build it from, so a plain hole of the given diameter was drilled","hint`; 8 faces, volume 7734.9281 mm³.


An unknown size:

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "p1", "x": 10, "y": 10}], "entities": [{"type": "point", "id": "e1", "p": "p1"}],
    "constraints": []
  },
  {
    "type": "hole", "id": "F4", "sketch": "F3", "standard": "iso", "size": "M7", "end": "blind",
    "depth": 6
  }
]
```

Run result: errors `F4`: `holeInvalid` `{"detail":"the simple hole has no size for the standard table","hint":"give a standard size (e.g. M6), or a plain diameter"}`; 6 faces, volume 8000 mm³.


Errors: `missingSketch`, `holeNoPoints`, `holeInvalid {detail, hint}` (no size and no diameter, an unknown size, a diameter of 0 or less), `holeCboreInvalid {hint, ...}` (counterbore diameter not larger than the hole, depth 0 or less, or not shallower than the hole), `holeCskDiameter {hint, ...}` (head diameter not larger than the hole, angle outside 0 to 180, cone deeper than the hole), `nothingToCut`, `cutNoEffect` (the hole misses the body or points away from it), `badExpression`.

## thread

Puts a thread on a cylindrical face: the wall of a hole or a shaft. By default it is cosmetic (data for drawings and checks); with `modeled` it cuts a helical groove.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `face` | face name | required | A cylindrical face, for example `F4.S.h1`. A missing face is `missingReference`; a face that is not a cylinder is `threadFaceNotCylinder`. |
| `standard` | string | required | `metric`, `metric-fine`, `UNC`, `UNF`, `BSP`, `BSPT`, `NPT`, `Tr` or `Acme` (aliases such as `ISO`, `G` are accepted). |
| `size` | string | required | A designation from the table of the standard, for example `M6`, `1/4-20`, `G1/4`, `R1/4`. The `threadData` request lists them. |
| `class` | string | `6H`, `6g`, `2B`, `2A`, ... | Tolerance class. Recorded; it does not change the geometry. |
| `length` | number, expression or `"full"` | `"full"` | Thread length in mm, clamped to the face. Zero or less is `invalidValue`. |
| `hand` | string | `"right"` | `right` or `left`. |
| `start` | string | the open end | `top` or `bottom`: the end of the face with the higher or lower coordinate along its axis. |
| `modeled` | boolean | `false` | Cut the real groove. |
| `clearance` | number or expression | `0` | Printed-fit clearance in mm, signed, at most 1 in size (more is `invalidValue`). Positive is looser, negative tighter. It changes the modeled groove only: an internal thread's groove reaches `clearance` further out, an external thread's goes `clearance` deeper (the thread's diameters move by twice that). A groove is never wider than 0.9 of the pitch, so an external thread wants the shaft drawn near the loosened major (nominal major minus twice the clearance); a shaft left at the nominal major is `threadModelFallback`. The `threads` entry carries `clearance` when it is not zero. |

Internal or external is read from the face (concave is internal). A cosmetic thread changes nothing in the body; the reply gains a `threads` list sorted by feature id, one entry per thread with `id`, `face`, `standard`, `size`, `class`, `pitch`, `major`, `minor`, `pitchDiameter`, `angle`, `length`, `hand`, `internal`, `modeled`, `tapered`, `diameter` (of the face), and `start` and `dir` (a point on the axis and the unit direction into the face).

A modeled thread cuts a trapezoidal groove (flank angle 60 for ISO and UN, 55 for BSP, 30 for Tr, 29 for Acme) with flat crests and roots. The groove faces are `T0` to `T5` (`T0` the inner or outer surface, `T1` and `T3` the flanks, `T2` root or bottom, `T4` and `T5` the end caps); those that lie in the void do not remain in the body. A thread that cannot be modeled stays cosmetic and the feature carries `threadModelFallback {reason, hint}`: tapered threads (BSPT, NPT), a groove of more than 60 turns, a length shorter than one turn, a bore or shaft that does not match the thread, or a failed boolean.

An internal thread wants the face diameter within 3 percent of the tap drill, an external one within 3 percent of the major diameter; otherwise the feature carries a warning `threadDiameterMismatch {expected, actual, size, standard, internal, nearest, hint}`. `BSP` is the parallel pipe thread G (ISO 228, G1/16 to G4); `BSPT` is the tapered pipe thread of ISO 7 (sizes `R1/16` to `R4`, and `Rp1/4` or `Rc1/4` find the same size). Both use the 55 degree form; a tapered size has a 1:16 taper on the diameter but is recorded as cosmetic data (`tapered: true`) and the real taper is not cut. Patterns and mirrors carry the threads of their seeds onto the copies (see [patterns and transforms](features-patterns.md)).

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "p1", "x": 10, "y": 10}], "entities": [{"type": "point", "id": "e1", "p": "p1"}],
    "constraints": []
  },
  {
    "type": "hole", "id": "F4", "sketch": "F3", "standard": "iso", "size": "M6", "fit": "tap",
    "kind": "simple", "end": "through"
  },
  {"type": "thread", "id": "F5", "face": "F4.S.h1", "standard": "metric", "size": "M6"}
]
```

Run result: no errors; 7 faces, volume 7803.6505 mm³. The `threads` list of the reply: `[{"id":"F5","face":"F4.S.h1","standard":"metric","size":"M6","class":"6H","pitch":1,"major":6,"minor":4.917468,"pitchDiameter":5.350481,"angle":60,"length":10,"hand":"right","internal":true,"modeled":false,"tapered":false,"diameter":5,"start":[10,10,10],"dir":[0,0,-1]}]`.


```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "p1", "x": 10, "y": 10}], "entities": [{"type": "point", "id": "e1", "p": "p1"}],
    "constraints": []
  },
  {
    "type": "hole", "id": "F4", "sketch": "F3", "standard": "iso", "size": "M6", "fit": "tap",
    "kind": "simple", "end": "through"
  },
  {"type": "thread", "id": "F5", "face": "F4.S.h1", "standard": "metric", "size": "M6", "modeled": true}
]
```

Run result: no errors; 10 faces, volume 7768.6672 mm³. Groove faces: `F5.T0`, `F5.T1`, `F5.T2`.


An unknown size lists the nearest ones:

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "p1", "x": 10, "y": 10}], "entities": [{"type": "point", "id": "e1", "p": "p1"}],
    "constraints": []
  },
  {
    "type": "hole", "id": "F4", "sketch": "F3", "standard": "iso", "size": "M6", "fit": "tap",
    "kind": "simple", "end": "through"
  },
  {"type": "thread", "id": "F5", "face": "F4.S.h1", "standard": "metric", "size": "M99"}
]
```

Run result: errors `F5`: `threadSizeUnknown` `{"standard":"metric","size":"M99","suggestions":["M39","M1","M2","M3","M4"],"hint":"\"M99\" is not a metric size; closest: M39, M1, M2, M3, M4 (request threadData for the list)"}`; 7 faces, volume 7803.6505 mm³.


A thread on a hole of the wrong size is built but flagged:

```json
[
  {
    "type": "sketch", "id": "F3", "plane": {"kind": "face", "id": "F2.C1"},
    "points": [{"id": "p1", "x": 10, "y": 10}], "entities": [{"type": "point", "id": "e1", "p": "p1"}],
    "constraints": []
  },
  {
    "type": "hole", "id": "F4", "sketch": "F3", "standard": "iso", "size": "M6", "fit": "tap",
    "kind": "simple", "end": "through"
  },
  {"type": "thread", "id": "F5", "face": "F4.S.h1", "standard": "metric", "size": "M8"}
]
```

Run result: no errors; warnings `F5`: `threadDiameterMismatch` `{"expected":6.8,"actual":5,"size":"M8","standard":"metric","internal":true,"nearest":"M6","hint":"hole is 5, M8 tap drill is 6.8: drill the hole to 6.8, or choose M6 (tap drill 5)"}`; 7 faces, volume 7803.6505 mm³.


Errors: `threadSizeUnknown {standard, size, suggestions, hint}`, `threadFaceNotCylinder {face, surface, hint}`, `missingReference`, `invalidValue {field}`.

## lip

Adds a raised band (a lip) along rim edges, or cuts a groove into the rim face.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `kind` | string | `"lip"` | `lip` raises the band out of the rim face; `groove` cuts it into the rim face. |
| `faces` | list of face names | required | The rim face. A name without `~k` selects every piece. |
| `edges` | list of edge picks | required | The rim edges to follow: `{"faces": [rim face, neighbour face], "at": [..]}`. |
| `width` | number or expression | `1` | Width of the band, measured inwards from the path. Must be above 0. |
| `height` | number or expression | `1` | Height out of (lip) or depth into (groove) the rim face. Must be above 0. |
| `inset` | number or expression | `0` | Distance from the path to the band, measured inwards. With `0` the band touches the path and merges with the wall; above 0 the band stands clear of the outer wall (a centred tongue in a wall) and needs a closed loop of rim edges. |
| `clearance` | number or expression | `0` | Groove only: the groove is wider by `clearance` on each side (its `inset` shrinks by it, its width grows by twice it) and deeper by `clearance`, so a lip and a groove given the same `inset`, `width` and `height` fit with this gap. With `inset` above 0 it may not exceed `inset` (`invalidValue {field: "clearance"}`); with `inset` 0 the band is wider by `clearance` on its free side only. |

The rim face must be planar. Faces: `C1` (the top of a lip) or `C0` (the floor of a groove), and `S.<neighbour face>l` for the inner wall of the band along each edge. The outer side of the band merges with the existing wall.

On the plate shelled with 2 mm walls (the faces of the shell keep the names `F2.S.e1~1` for the outer walls):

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


Four rim picks, appended to the shelled document above:

```json
{
  "type": "lip", "id": "F4", "kind": "lip", "faces": ["F2.C1"],
  "edges": [
    {"faces": ["F2.C1", "F2.S.e1~1"], "at": [20, 0, 10]},
    {"faces": ["F2.C1", "F2.S.e2~2"], "at": [40, 10, 10]},
    {"faces": ["F2.C1", "F2.S.e3~2"], "at": [20, 20, 10]},
    {"faces": ["F2.C1", "F2.S.e4~1"], "at": [0, 10, 10]}
  ],
  "width": 1, "height": 1.5
}
```

Run result: no errors; 16 faces, volume 3566 mm³. Volume 3566 (3392 + the 1 mm wide, 1.5 mm high band). Faces `F4.C1`, `F4.S.F2.S.e4l`, `F4.S.F2.S.e3l`, `F4.S.F2.S.e2l`, `F4.S.F2.S.e1l`.


```json
{
  "type": "lip", "id": "F4", "kind": "groove", "faces": ["F2.C1"],
  "edges": [
    {"faces": ["F2.C1", "F2.S.e1~1"], "at": [20, 0, 10]},
    {"faces": ["F2.C1", "F2.S.e2~2"], "at": [40, 10, 10]},
    {"faces": ["F2.C1", "F2.S.e3~2"], "at": [20, 20, 10]},
    {"faces": ["F2.C1", "F2.S.e4~1"], "at": [0, 10, 10]}
  ],
  "width": 1, "height": 1.5
}
```

Run result: no errors; 16 faces, volume 3218 mm³. Volume 3218. Faces `F4.C0`, `F4.S.F2.S.e4l`, `F4.S.F2.S.e3l`, `F4.S.F2.S.e2l`, `F4.S.F2.S.e1l`.


Errors: `nothingToCut` (no body), `lipFace` (no rim face), `invalidValue` (width, height, `inset` or `clearance`), `missingReference` (an edge pick), `booleanFailed`. A rim that is not planar, or several rim faces in different planes, is not built: the code is `TODO(rebuild): lip on a curved / several rim faces needs ck-ops`; so is an `inset` along edges that do not close into a loop.

A tongue 0.5 mm in from the outer wall of the 2 mm wall, with `"inset": 0.5` on the lip above (1 mm wide, 1.5 mm high), adds 168 mm³ (1.5 times the area between the outlines offset by 0.5 and by 1.5). The matching groove, `"kind": "groove"` with the same `width`, `height` and `inset` and `"clearance": 0.2`, removes 266.56 mm³ (a band 0.2 mm wider on each side and 0.2 mm deeper: 1.7 times the area between the outlines offset by 0.3 and by 1.7). For both halves of a case in one step see [lipJoint](#lipjoint).

## split

Cuts a body by a plane into two bodies. It is a `combine` of op `split` with a half-space tool the kernel builds for you.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `plane` | plane reference | required | `{"kind":"std","id":"front"}`, a reference plane `{"kind":"feature","id":..}` or a planar face `{"kind":"face","id":..}`. |
| `offset` | number or expression | `0` | Moves the plane along its normal. |
| `flip` | boolean | `false` | Reverses the normal (the offset then also runs the other way). |
| `target` | `{"body": name}` or name | the only body | The body to cut. Needed when the part has several bodies (`invalidValue {field: "target"}`). |
| `names` | `[below, above]` | none | Names of the two halves: "below" is the half the plane normal points away from. Without `names` the part keeps the target's name (if it has one) on the lower half and the upper half gets `<name> 2`. Equal or blank names are `invalidValue`; a name another body already has is `bodyNameConflict`. |
| `keep` | string | `both` | `below` or `above` drops the other half. |

The cut face of each half is a planar face of the split feature; every other face keeps its name (a face the plane crosses gets `~k` on both halves). Errors: `nothingToCut`, `invalidValue {field, detail}`, `missingReference` (the plane), `cutNoEffect` (the plane misses the body or lies on a face of it), `bodyNameConflict`, `booleanFailed`.

**Faces and bodies after a split.** A face the plane crosses is gone under its old name: its pieces are `<name>~1`, `<name>~2` (numbered as every split face is, by the centre of the piece's box, x then y then z; for a side wall crossed by a horizontal plane the lower piece is `~1`). Later features may still name the face by its old name (another CAD system keeps the old name on one of the pieces, so a reader of its history has only that name):

* a body selection (`target` of `extrude`, `revolve`, `hole`, `rib`, ..., `combine` `target` and `tools`, `{"face": ..}` or the bare name) by the old name stands for every body that holds a piece of the face; with a point, `{"face": "F2.S.e1", "at": [x, y, z]}`, for the body of the piece under that point (a point on no piece is `missingReference`). A `combine` `split`, which needs one body, refuses an old name with pieces on several bodies with `missingReference {ref, candidates, hint}`, the pieces in `candidates`;
* a fillet or chamfer pick (`faces` and `at`) finds the pieces by its point and works on the one body the edge lies on;
* a body name (`names` of the split, then `{"body": name}`) is the plainest way to name a half.

A cut on a part whose bodies touch (the two halves of a split, a body made on a face of another) cuts each body on its own: bodies never weld into one through a cut, whether it is an extrude, a hole or the image of a cut in a `mirror` or pattern.

On the plate shelled open at the top with 2 mm walls (the document of [lip](#lip), without the lip):

```json
{"type": "split", "id": "F4", "plane": {"kind": "std", "id": "front"}, "offset": 5, "names": ["Base", "Lid"]}
```

Two bodies: `Lid`, the 5 mm high ring of the walls (1120 mm³), and `Base`, the floor and lower walls (2272 mm³); together 3392 mm³, the volume of the shelled plate.

## lipJoint

A `split` that also gives the two halves a tongue and a groove along the walls: one half carries a centred tongue, the other a groove wider and deeper by a clearance, so the halves fit with that gap all round.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `plane`, `offset`, `flip`, `target`, `names` | | | As for `split`. |
| `height` | number or expression | required | How far the tongue stands out of its half, mm. The groove is `height + clearance` deep. |
| `width` | number or expression | none | Tongue width, mm. |
| `widthRatio` | number or expression | `0.5` | Tongue width as a fraction of the wall thickness, used when `width` is absent (0 to 1, exclusive). |
| `inset` | number or expression | centred | Distance from the outer wall to the tongue, mm. By default the tongue is centred in the wall: `(wall - width) / 2`. |
| `clearance` | number or expression | `0.2` | The groove is wider by `clearance` on each side and deeper by `clearance`. |
| `tongue` | string | `below` | `below` or `above`: the half that carries the tongue. |

The wall thickness is measured on the cut face as the narrowest distance from its outer boundary to its inner boundary. A cut face with no inner boundary (a solid body) has no wall: give `width` and `inset` in mm. The tongue and the groove follow the outer boundary of the cut face and are made with [lip](#lip) (`inset` and `clearance`), so a curved or several-plane rim is refused in the same way. Errors: those of `split`, `invalidValue {field, detail}` when `height`, `width`, `widthRatio`, `inset`, `clearance` or `tongue` is wrong or `inset + width + clearance` is more than the wall, and a `lip` error with `step: "tongue"` or `"groove"`.

On the same plate:

```json
{"type": "lipJoint", "id": "F4", "plane": {"kind": "std", "id": "front"}, "offset": 5,
 "height": 1.5, "width": 1, "clearance": 0.2, "names": ["Base", "Lid"]}
```

Two bodies, both valid. The tongue (inset 0.5 mm, 1 mm wide, 1.5 mm high) adds 168 mm³ to `Base` (2440 mm³); the groove (0.3 to 1.7 mm from the outer wall, 1.7 mm deep) removes 266.56 mm³ from `Lid` (853.44 mm³). The total is 3392 + 168 - 266.56 = 3293.44 mm³, and the two bodies do not overlap: the void left around the tongue, 98.56 mm³, is the clearance.

## moveFace

Pushes or pulls faces; their neighbours follow.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `faces` | list of face names | required | Faces of the solid. A name without `~k` selects every piece. An empty list is `noFaces`. |
| `mode` | string | `"offset"` | `offset`: each face moves along its outward normal by `distance` (positive adds material: a pushed plane grows the part, a cylinder gets a larger radius, a hole wall shrinks the hole). `translate`: each planar face moves by the component of `translate` along its outward normal. |
| `distance` | number or expression | `0` | Offset distance. 0 is a no-op. |
| `translate` | `[x, y, z]` | none | Translation for `translate` mode. |
| `flip` | boolean | `false` | Negates `distance`. |

Planes, cylinders, cones, spheres, tori and extruded walls are supported in `offset` mode; `translate` is for planar faces. The unselected neighbours keep their surfaces and are extended or trimmed to meet the moved faces. Faces keep their names, so later references still resolve. Fillets that are tangent to a pushed plane travel with it.

```json
{"type": "moveFace", "id": "F3", "faces": ["F2.C1"], "mode": "offset", "distance": 2.5}
```

Run result: no errors; 6 faces, volume 10000 mm³. The plate is now 12.5 mm high; the face names are unchanged: `F2.C0`, `F2.C1`, `F2.S.e1`, `F2.S.e2`, `F2.S.e3`, `F2.S.e4`.


```json
{"type": "moveFace", "id": "F3", "faces": ["F2.S.e2"], "mode": "translate", "translate": [3, 0, 0]}
```

Run result: no errors; 6 faces, volume 8600 mm³. The right side moves out by 3: box [0,0,0] to [43,20,10].


Errors: `nothingToCut`, `noFaces`, `missingReference {ref}`, `invalidValue {detail}` (bad mode, `translate` missing, non-finite), `moveFaceUnsupported {detail}` (a free-form face, a curved face in `translate` mode, a face of a surface body) and `moveFaceFailed {detail}` (an edge collapses or reverses, the result is not valid, the volume goes the wrong way). Not supported: translating a cylinder sideways (moving a hole), and moving a face past other geometry is not checked against unrelated parts of the body.

```json
{"type": "moveFace", "id": "F3", "faces": ["F2.C1"], "distance": -12}
```

Run result: errors `F3`: `moveFaceFailed` `{"detail":"an edge reverses"}`; 6 faces, volume 8000 mm³.


## pressPull

Continues a flat face straight out of the solid (joined) or into it (cut), as if the face were extruded, with the new walls optionally leaning (a draft) or the whole outline growing or shrinking (a scale). Where `moveFace` slides the face and lets its neighbours follow, `pressPull` adds or removes a piece of its own.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `faces` | list of face names | required | Flat faces of the solid. A name without `~k` selects every piece. Each face continues on its own, in the order given. An empty list is `noFaces`. |
| `continue` | string | `"straight"` | `straight`: the face is carried along its outward normal, unturned. `along` (the end follows a bend in the walls) is not built yet and is refused. |
| `distance` | number or expression | required | Run length in mm, not 0. Positive runs out of the material and the piece is joined; negative runs into it and the piece is cut. |
| `taper` | object | `{"type":"none"}` | `none`; `draft` with `angle` in degrees (-85 to 85); `scale` with `endScale` above 0. |

`draft`: each new wall leans from its edge on the face by `t * tan(angle)` at run length `t`, positive outward, so the outline grows and holes shrink (the reverse sign of `extrude` `draft`, which tapers inward). It is built as `extrude` builds a draft and has the same limits and corner behaviour. `scale`: the outline, holes included, scales about the area centre of the face, linearly with the run length, to `endScale` at the end (1.1 is 110 %); walls on lines are planes, walls on circles about the centre are cones.

Names: the moved end keeps the persistent name of the face, so sketches and features that referred to the face find it at its new place. The cap on the old face is consumed. New walls are named as the extrusion of the face names them, `<id>.S.<tag>`, with the tag made from the name of the face across each edge (`F2.S.e1` gives `F2_S_e1`). A straight run on walls it continues merges into them (no new faces); a taper gives new walls.

```json
{"type": "pressPull", "id": "F3", "faces": ["F2.C1"], "continue": "straight", "distance": 10, "taper": {"type": "scale", "endScale": 1.1}}
```

Run result on a 5 mm radius, 30 mm long rod: no errors; faces `F2.C0`, `F2.C1`, `F2.S.c1`, `F3.S.F2_S_c1`; volume 2356.19 + 10 * pi / 3 * (25 + 27.5 + 30.25) = 3222.74 mm³ (a frustum from radius 5 to 5.5 on the end).

Errors (the model is unchanged on any): `nothingToCut`, `noFaces`, `missingReference {ref}`, `invalidValue {field, detail, hint}` (distance 0 or not finite, `endScale` not above 0 or below 1e-6, `angle` outside -85..85 or missing, unknown `taper.type`, `continue` other than `straight`), `pressPullUnsupported {detail}` (a face that is not flat, a face of a surface body), `draftTooLarge` (a draft that closes the face before the end of the run: `maxHeight` for a round face, else `maxSize` in degrees), and `moveFaceFailed {detail}` with `maxSize` (`distance`, the sign kept) where a shorter run builds: a cut through the body, a join into other material, a result that is not valid or splits the body.

### faceRun

`{"type": "faceRun", "tag": "t", "faces": ["F2.C1"]}` answers, per face, what the Press Pull panel needs: `found`, `flat`, `centre` (the area centre), `normal` (outward), `reach` (mm, how far the outline reaches from the centre at its farthest point), `area`, and `endOf`: `{feature, kind, input}` when the face is the moving end of an `extrude` (`depth`), `revolve` (`angle`) or `sweep` (`path`), else `null`, so the panel can open that feature instead of adding a press pull. The readout for a scale is `atan(reach * (endScale - 1) / distance)`. A face that is not flat answers `flat: false` and its `surface`. No body: `null`.

## deleteBody

Removes whole bodies.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `bodies` | list of selectors | required | `{"body": "Block"}` (every body with that name), `{"face": "F4.C1"}` (the body that holds the face) or `{"surface": "F7"}` (a surface body made by feature F7). An empty list is `noBodies`. |
| `mode` | string | `"delete"` | `delete` removes the selected bodies; `keep` removes all the others. |

Errors: `noBodies`, `missingReference` (a selector matches nothing; a `{body}` selector adds `params.name` and `params.nearest`, up to three existing names).

The plate with a second body `Block` made with `newBody`; the two examples below are appended to this document:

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
}
```


```json
{"type": "deleteBody", "id": "F5", "mode": "delete", "bodies": [{"body": "Block"}]}
```

Run result: no errors; 6 faces, volume 8000 mm³. Only the plate is left.


```json
{"type": "deleteBody", "id": "F5", "mode": "keep", "bodies": [{"face": "F4.C1"}]}
```

Run result: no errors; 6 faces, volume 2000 mm³. Only the block is left: box [60,0,0] to [80,20,5].


## See also

- [Solids from sketches](features-solids.md)
- [Patterns and transforms](features-patterns.md)
- [Identifiers and references](references.md)
- [Feature errors and diagnostics](../validation/diagnostics.md)
- [Topology and geometry checks](../validation/checks.md)
