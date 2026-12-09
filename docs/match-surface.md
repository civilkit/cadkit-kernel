# matchSurface: meet another surface at G0, G1, G2 or G3

`matchSurface` moves the control rows of a sheet face next to one of its edges so that the face meets a reference
face along a reference edge at the asked continuity. The reference never moves. It is a feature in the history tree:
when the reference or the target change earlier in the tree, the match runs again on the new shapes, so the two
surfaces stay joined while either is edited.

Code: `crates/ck-ops/src/surfacing/match_surface.rs` (construction and check),
`crates/ck-model/src/features/match_surface.rs` (wire), tests `crates/ck-model/tests/match_surface.rs`.

## Wire

```json
{"type":"matchSurface","id":"F9",
 "target":{"faces":["F4.S.top"],"at":[x,y,z]},
 "reference":{"faces":["F2.S.top"],"at":[x,y,z]},
 "continuity":"G2","scope":3,"tangentMode":"keepParam"}
```

| field | meaning |
|---|---|
| `target` | `{faces:[f], at}`: the face to move and, nearest `at`, its edge to match (an open edge of a sheet). |
| `reference` | `{faces:[g], at}` or `{faces:[g, h], at}`: the face to meet (`g`) and its edge nearest `at` (with two faces: the edge they share). A face of a solid or of a sheet. |
| `continuity` | `G0` position, `G1` tangent, `G2` curvature, `G3` curvature rate. Default `G2`. |
| `scope` | Rows counted from the edge that may move. Default: the minimum the level needs (level + 1). More rows follow the last matched row with a linear fall-off. At most the net's rows less one (the far row never moves). |
| `tangentMode` | `keepParam` (default): the target's cross tangent keeps its length and its component along the edge and is turned about the edge into the reference's tangent plane. `project`: the cross tangent is laid along the reference iso-line that runs most across the edge (length kept). |
| `weight` | Only `0`: all the movement is on the target. |
| `tol` | `{gap, angle, curvature, rate}`: the check's tolerances, default as the `continuity` request (0.01 mm, 0.1 deg, 0.05, 0.1). |

The result replaces the target's surface body under the feature id; face names are kept.

## Reply

`markers` gets `[id, {matchSurface: {...}, faces: [...]}]`:

```json
{"matchSurface":{"target":"F4.S.top","reference":"F2.S.top","continuity":"G2","reached":"G3",
   "measured":{"gap":2e-6,"angle":0.004,"curvature":0.002,"rate":0.03,"samples":49},
   "tol":{"gap":0.01,"angle":0.1,"curvature":0.05,"rate":0.1},
   "side":"u0","reversed":false,"rows":3,"scope":3,"tangentMode":"keepParam"},
 "faces":[{"face":"F4.S.top","degree":[3,3],"spans":[2,2],"size":[5,5],"net":[[x,y,z],...]}]}
```

`measured` holds the maxima over the edge of the same numbers the `continuity` request reports (gap, angle in
degrees, relative curvature difference, relative curvature-rate sum; `rate` is null where it cannot be measured),
taken on the result. `reached` is the highest level whose numbers, and all lower ones, are within `tol`; it can be
above the asked level. The kit can draw its continuity bar from this without a second request. `faces` is the moved
net, in the same form as the `freeform` marker.

## How it is built

The net is viewed with the matched side as row 0. For a clamped B-spline the k-th cross derivative at the edge uses
rows 0..k only, so the rows are solved in order: row 0 onto the reference edge (G0), row 1 so the cross tangent lies in
the reference tangent plane (G1), row 2 from the curvature (G2), row 3 from the curvature rate (G3). The reference
gives the derivatives of a smooth continuation across the edge (a straight line in its uv space, in the direction of
the target's cross tangent), so joining to it with matching derivatives gives the geometric continuity. Each row is a
least-squares fit along the edge (many samples, the two end points pinned to the reference edge's ends).

The target's parameter along the edge is mapped linearly onto the reference edge's own parameter (a polynomial row follows the edge best in its own pacing: exact on a spline edge with the same spans, uniform in angle on a circle); a target running the other way along the edge is detected from the
end points (`reversed`). The target's other edges are lifted onto the moved surface.

## The check: nothing is returned that was not measured

After the construction the moved face and the reference face are put in a probe body that shares the reference
edge, and `continuity::judge_edge` (the analysis behind the `continuity` request) measures it; the moved boundary is
also measured against the reference edge directly. The result is returned only when every level up to the asked one is
within `tol`. Otherwise the feature fails:

* `matchNeedsMoreFreedom {requested, reached, degreeU, degreeV, spansU, spansV, needed:{degree:[u,v], spans:[u,v]},
  measured, tol, detail, hint}`: the net cannot reach the level. `needed` is found by re-fitting the target (as
  `freeform` would rebuild it: degree raised across the edge to the level if lower, spans across so that level + 2
  rows exist, then more spans along the edge) and measuring each candidate with the same check; the first net that
  passes is reported. `reached` is the level the attempt on the current net measured (null: not even G0).
  Typical: G3 on a degree 2 net (needs degree 3 across), G3 on a single-span bicubic (needs 2 spans across: the four
  rows would include the far edge), G0 onto a circular edge with too few spans along.
* `matchNotReached {requested, reached, ..., needed: null}`: no candidate up to 50 spans reached it.

No silent clamping or downgrade: a G3 request that only reaches G2 is refused, with `reached: "G2"` and the net that
would reach G3.

## Edge cases (decided)

| case | behaviour |
|---|---|
| Corner on the reference (normal or edge tangent jumps along the edge, e.g. a crease in a B-spline) | G1 and above: `matchReferenceCorner {at, angle, detail, hint}`; split the reference edge there. G0 is allowed. |
| Trimmed target (the edge is a trim curve, or covers only part of a net side) | `matchTrimmedTarget`: matching along a trim curve is not supported. Rebuild the face as a new net first. |
| Target not a polynomial B-spline (plane, analytic, rational net) | `matchTargetNotSpline`; rebuild it with `freeform` first. |
| Target edges shared (a knitted sheet, a face of a solid) | `matchTargetShared`: the moved surface would leave its neighbours behind. Match before knitting. |
| Collapsed side, collapsed first rows, rows running along the edge, reference degenerate along the edge (pole) | `matchDegenerateEdge {detail}`. |
| Periodic reference (cylinder, torus, a fillet face) | Supported: the reference uv is followed continuously along the edge. A periodic target net cannot occur (rebuilt nets are open). |
| Reversed orientation of the two edges | Supported (`reversed: true` in the reply). Sheets facing opposite ways are oriented for the check only. |
| Target folding back over the reference | `matchFailed` (the check's probe cannot be oriented). |
| Two matches on adjacent sides of one target | Each feature keeps its own edge; the later one may disturb the earlier one near the shared corner (the corner rows belong to both). The reply measures only its own edge. |
| `weight` other than 0 | `invalidValue` (the reference never moves). |
| `scope` below level + 1, or reaching the far row | `invalidValue` with the allowed range in `detail` and `hint`. |

A `freeform` placed AFTER the match on the target re-fits the face and does not keep the match: put target edits
before the match.
