# Spec: agent interface

Status: Proposed. Describes a thin server that lets a language model (or any
program) build and edit models through the kernel. Implements ADR 0001-0003.
Nothing here requires kernel changes except where marked **(kernel)**.
The kernel pieces `check`, `resolve`, `describe` and the reference-change
warning (`refDiff`) are implemented: see `docs/agent-queries.md`.

## Goals

- An agent can create, edit, check and export a model using only structured
  messages. No screen coordinates, no hidden state.
- Every step returns enough information to decide the next step without a
  human: what changed, what failed, and whether the result is right.
- A person can watch and intervene in the same document.

## Shape

A small server (stdio or HTTP) wrapping the kernel module. It owns sessions;
each session holds one document (the feature tree) and the kernel state.

### Tools

| Tool | Input | Output |
|---|---|---|
| `open` / `new` | name or part JSON | session id, document, regen result |
| `read` | session, optional feature ids | document (or slice), per-feature status, a short text summary |
| `edit` | session, list of edit ops (below), `dryRun?` | new status, diff of the document, regen result; applied atomically or not at all |
| `query` | session, kind: `massProps`, `inspect`, `measure`, `interference`, `validate`, `names` | the kernel reply, trimmed |
| `resolve` | session, face/edge description(s) | matching persistent names, ambiguity flags (ADR 0002) |
| `describe` | session, names | readable description of each entity |
| `check` | session, expectations (volume, bbox, mass, counts) | per-expectation pass or fail with the measured value |
| `render` | session, view(s), highlight names | PNG image(s) and the mapping from highlights to names (see below) |
| `export` / `import` | format (`step`, `sat`), data | file or new document; import returns validate and heal results |
| `history` / `undo` | session | edit log; revert the last N edits |
| `fold` | session, `foldFraction?` (0..1), `foldUnion?` | sets the session's fold (below), then the regen report: errors, hints, warnings, `foldIssues` |

### Edit ops

`add` (feature JSON, position), `set` (feature id, field path, value),
`remove` (feature id, `cascade?`), `move` (feature id, new position),
`replace` (feature id, feature JSON). Each op is validated against the
feature schema before it reaches the kernel. Each applied batch gets an edit
record `{id, author, time, ops, reason}` so edits are attributable and
reviewable. `reason` is free text supplied by the agent.

### Results the agent sees

- Per-feature status with error code and parameters (ADR 0003).
- A diff of resulting body facts: face, edge and solid counts, volume, bbox,
  and which named faces appeared or disappeared. This answers "did my edit
  change something I did not mean to" directly (the main failure mode of
  edit tasks).
- Warnings, including "reference changed after reorder or delete".
- Timing, so the agent can notice slow features.

### What a preview returns (`@ck/session`)

`Session.preview(ops, opts)` regens a copy of the document with `ops` applied on a scratch tag and answers a
`PreviewResult`. The view parts have the same shape as `Session.bodyForView()` (`ViewBody`), which is what the committed
document gives; both are built by one function, so a preview and the view after the commit cannot differ in shape.

- `body: ViewBody | null`: the view of the candidate when it has a solid (mesh, edges, box, and its sketches, curves,
  planes and markers); `null` when it has none.
- `sketches`, `curves`, `planes`, `markers` (on every successful preview, with or without a solid; `[]` when there are none):
  the same entries as the `ViewBody` fields of those names. `curves` holds the polylines of helices, 3D sketches and other
  wire features, `planes` the frames of datum planes.
- `layers?: ViewBody`: only on a successful preview with no solid that still has sketches, curves or planes (a sketch and a
  helix, a datum plane, `upTo` stopping before the first solid). It is exactly what `bodyForView` returns for that document
  once committed: an empty mesh (no positions, `faceIds: []`), `edges: []`, `box` `{min:[0,0,0], max:[0,0,0]}`, and the
  layers. Absent when there is a solid (`body` is the view) or nothing to show. A viewer shows `body ?? layers`.
- `surfaces`, `threads`, `warnings`, `foldIssues` of the same regen; `errors` and `hints` when it failed (`ok: false`,
  `body: null`, no view fields); `stale: true` when a newer preview superseded this one.

A circle sketch on `front` and a helix on it (pitch 2, 2 turns), no solid. The helix polyline has 65 points (two shown);
`positions` / `normals` are empty `Float32Array`s and `triFace` an empty `Int32Array`:

```json
{"ok":true,"errors":[],"hints":[],"body":null,
 "sketches":[{"id":"F1","frame":{"o":[0,0,0],"x":[1,0,0],"y":[0,1,0],"z":[0,0,1]},"sketch":{"type":"sketch","id":"F1","...":"..."}}],
 "curves":[{"id":"F2","pts":[[4,0,0],[3.9231,0.7804,0.0625],"..."]}],"planes":[],"markers":[],
 "layers":{"mesh":{"positions":[],"normals":[],"triFace":[],"faceIds":[]},"edges":[],"box":{"min":[0,0,0],"max":[0,0,0]},
   "sketches":["(the same entries as sketches)"],"curves":["(the same entries as curves)"],"planes":[],"markers":[]},
 "surfaces":[],"threads":[],"warnings":[],"foldIssues":[]}
```

### Printed hinges in a session: `foldFraction` and `foldIssues` (`@ck/session`)

How far printed-hinge sheets are folded (docs/sheet-metal.md, "Fold fraction") is a regen option, not part of the document:

- `RegenCallOpts.foldFraction?: number` (0 the printed plate .. 1 the target angles; the kernel's default is 1) and
  `RegenCallOpts.foldUnion?: boolean`, for one `preview(ops, opts)`.
- `Session.setFold({foldFraction?, foldUnion?})` sets them for every regen the session makes from then on: the committed
  document's regen (`bodyForView`, `mesh`, `facts`, `regenReport`, `verify`), edits, undo, previews (a preview's own option
  wins) and the commit of a previewed edit. `setFold({})` goes back to the kernel's default. `Session.foldOpts` reads them.
  The document is unchanged: a part is always saved folded. A slider needs no editor open: `setFold` then `bodyForView`.
- Values the kernel would refuse (outside 0..1, or above 0 and below 0.001; `foldUnion` not a boolean) are refused before
  the kernel is asked: `setFold` throws, `preview` returns `schemaError`. `checkFoldOpts(opts)` gives the reason or null.
- The MCP tool `fold` sets the session's fold and returns the regen report.

The findings of `foldCheck` features are in ONE place: `foldIssues: FoldIssue[]` on `Session.regenReport()` and on a
successful `PreviewResult` (beside `warnings`; `[]` when there are none). The kernel puts them in the `foldCheck` of the
feature's `sheetMetal` entry (which has no `flatPattern`); the session reads every such entry, adds the feature id, and lists
them in document order (`foldIssuesOf(sheetMetal, featureIds)` does the same for a raw reply):

```json
{"feature":"C1","code":"foldCollision","severity":"error","detail":"panels P1 and P4 overlap from 41.3 percent of the fold on (by 0.500 mm when folded)",
 "hint":"shorten or move the panel that swings into the other, ...","panels":["P1","P4"],"fraction":0.4127}
```

`severity` is `error`, `warning` or `hint`; `panels` and `fraction` come with `foldCollision`. A `foldCheck` with
`strict: true` also fails with its first error in `errors`. `hingeTooWide`, `hingeMeetsCutout`, `hingeCheckFailed` and a
`foldCollision` at the built fraction are errors of the `hingeLine` (or `sheetCut` / `sheetCorner`) feature: they are in
`errors` (with `detail`, `hint`, and for a collision `panels` / `fraction` in `params`), never in `foldIssues`.

## Visual feedback

Images help but are not required for correctness. `render` produces
orthographic and isometric views with optional highlighting of named
faces or edges and a legend that lists the names. A headless renderer is
needed (tessellation already comes from the kernel as binary buffers).

## Guardrails

- Edit batches are size-limited; features are schema-checked; numeric fields
  are range-checked before regen.
- Regen has a time budget; long features report a timeout error instead of
  hanging the session.
- The server never exposes the filesystem except through explicit `import` and
  `export`.
- Destructive operations (`remove` with `cascade`, overwrite on export)
  require an explicit flag.

## Authoring guidance served with the tools

A short, versioned document the server exposes to the agent: feature list and
field tables, the naming grammar, common recipes (plate with hole pattern,
revolve profile, shell), error code meanings with usual fixes, and the rule
"prefer referencing caps and sketch-entity sides over positions".

## Region selection (`extrude` / `revolve` `regions`)

By default `extrude` and `revolve` sweep every closed region of the referenced
sketch. The optional field `regions` (list of sketch entity ids) picks some of
them, so several shapes in one sketch can be used by different features:

```json
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10,"regions":["e5"]}
{"type":"extrude","id":"F3","op":"cut","sketch":"F1","end":"blind","depth":4,"regions":["e1","e6"],"flip":true}
{"type":"revolve","id":"F4","op":"add","sketch":"F1","axis":"ax","angle":360,"regions":["g"]}
```

Rules:

- A region is selected when ANY entity id in `regions` is a segment of its
  OUTER boundary (a GUI can pass whatever the user clicked; duplicates and
  several ids of one loop are fine). The selected region keeps all its holes.
- Nesting follows the sketch profile rules: a loop inside a region's outer loop
  is that region's hole; a loop inside a hole (an island) is a region of its
  own. Only regions named by `regions` are built, so selecting the outer ring
  leaves the island out, and selecting the island leaves the ring out.
- An id that bounds no region's outer loop but a hole loop (a circle drawn
  inside a rectangle) selects that hole's filled disc, without holes. Selecting
  the rectangle alone keeps the circle as a hole; add the circle's id for the
  disc. Such discs come after the real regions in the order.
- Absent field: every region, exactly as before. The field is optional and
  documents without it are unchanged.
- Errors (never a silent fallback to all regions): `extrudeRegionUnknown
  {ids}` (ids that are no entity of the sketch), `extrudeRegionNone
  {regions}` (empty list, or ids that bound no outer or hole loop, e.g. a
  construction line), `invalidValue {field:"regions"}` (not a list of strings).
- Works for `op` add and cut and every end condition (draft, flip, mid, ...);
  the regen cache keys on the whole feature JSON, so changing `regions`
  invalidates from that feature on.
- Persistent face names: the swept profile contains only the selected regions
  in sketch order, so one selected region is named exactly as if it were alone
  in the sketch (`F2.C0`, `F2.S.e5`, no `~k`); several selected regions get the
  `~1..~n` suffixes numbered over the selection, as multi-region sketches do
  today. Editing the selection can therefore renumber the `~k` of the other
  selected regions (not of other features' faces).
- Not covered: `sweep`, `loft`, `hole` and surface extrudes still use all regions.
  Check: `tools/region_select_check.mjs`, `crates/ck-model/tests/region_select.rs`.

## Thin wall (`extrude` / `revolve` `thin`)

`extrude` (add or cut) and `revolve` take an optional `thin` object: the profile CURVES are offset in the sketch plane
and the band between them is swept instead of the sketch regions, so an OPEN curve (a C-shaped spline arc) gives a wall in
one step and a closed loop gives a hollow wall. End conditions, `draft`, `flip`, `regions`, `angle` and the revolve axis
rules are unchanged.

```json
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30,"thin":{"thickness":3,"side":"mid","ends":"flat","cornerStyle":"mitre"}}
{"type":"revolve","id":"F4","op":"add","sketch":"F3","axis":"ax","angle":360,"thin":{"thickness":"=wall","side":"outside"}}
```

Fields (all but `thickness` optional): `thickness` (number or `=expression`, > 0); `side` `inside` (default) | `outside`
| `both` | `mid`; `thickness2` (`both` only: the thickness on the second side, default `thickness`); `ends` `flat` (default) |
`round` (open chains: half-disc caps); `cornerStyle` `mitre` (default) | `round`; `enabled:false` keeps the settings but
switches the wall off (a `null` or `false` `thin` is off too).

Rules:

- Chains: the closed region loops of the sketch (outer and hole loops, each once), then the open chains made of entities
  that bound no region (lines, arcs, circles, ellipses, splines and cv-splines, joined end to end, tangent-continuous or
  with corners). `regions` (entity ids) picks chains the same way it picks regions, with the same errors.
- Side: closed loops are oriented counter-clockwise, `inside` is the interior. Open chains are oriented so that they turn
  counter-clockwise (a straight chain keeps the sketch direction); `inside` is the left of that direction, i.e. the inside
  of the bend. `both` is `thickness` on that side plus `thickness2` on the other, `mid` is `thickness` centred on the curve.
- Offsetting is exact for lines, arcs and circles; ellipses and splines are fitted (cubic B-spline, within 1e-5). Inner
  corners are trimmed at the crossing of the offsets, outer corners are mitred (very sharp ones, over 4 thicknesses, are
  bevelled) or rounded about the corner point.
- Persistent face names (`<id>` = the feature): `Fn.S.<entity>.W0` the offset side (with `both`, the left offset),
  `Fn.S.<entity>.W1` the original curve (with `both`, the right offset), `Fn.S.<entity>.E0` / `.E1` the end caps of an open
  chain (at its first / last entity), `Fn.S.<entity>.W0r` / `.W0m` / `.W0b` round / mitre-connector / bevel pieces of a
  corner, `Fn.C0` / `Fn.C1` the usual caps. The names follow the sketch entities, so they survive edits that keep the
  entities.
- Errors: `thinTooThick {limit, minRadius, maxThickness, thickness, face}`: the offset passes a centre of curvature, a short
  segment is eaten by an inner corner or the wall overlaps itself. `limit` is `curvature` or `corner`, `minRadius` the
  tightest radius on the offset side, `maxThickness` a thickness that works (found by bisection, 2% safety), `face` the first
  entity of the chain. Never a panic. `invalidValue {field:"thin.thickness"|"thin.side"|"thin.ends"|"thin.cornerStyle"}`
  for bad input; a sketch without curves is `noClosedProfile`.
- Without `thin`, an open sketch is still `noClosedProfile` ("sketch profile is not closed").
- Not covered: `thin` on `sweep`, `loft`, `hole` and surface extrudes; non-uniform thickness.
  Check: `tools/thin_extrude_check.mjs` (wasm, run by `tools/land.sh`), `crates/ck-model/tests/thin_extrude.rs`.

## Variable thickness (`thicken` `thicknessAt`)

A surface `thicken` may taper instead of standing at one thickness: `thicknessAt` replaces `thickness` with a field that is
sampled per point of the sheet (each point moves along its own face normal by its own thickness), so a blade tapers root to
tip in one step. Both layers of the wall follow the ramp: a `both` body is the sheet moved by half the local thickness each
way.

```json
{"type":"thicken","id":"F2","surface":"F1","thicknessAt":{"along":[0,0,1],"stops":[[0,4],[48,1]]},"side":"both"}
```

Fields: `along` a non-zero direction (the ramp axis); `stops` two to six `[s, t]` pairs, `s` ascending, each `t` > 0 and
finite. The thickness at a sheet point `p` is the linear interpolation of the stops at `s = p·â` (`â` the unit `along`),
clamped to the first and last stop; `side` is as for `thickness` (`front` default).

Rules:

- `thickness` and `thicknessAt` are alternatives. `thickness` keeps its constant behaviour exactly (bodies and face names
  bit-identical); a `thicknessAt` whose stops all hold one thickness is routed to the same path.
- The stops must cover the sheet along `â`: a sheet point outside the stops' range is refused before any geometry runs
  (`invalidValue {detail: "the thicknessAt stops cover ... but the sheet spans ...", hint}`), with a hint to add a stop at
  each end. A stop list that is not 2..=6 ascending pairs of finite numbers, or a non-positive stop thickness, is
  `invalidValue {detail, hint}` at parse time.
- Thickness limits are per point: wherever a local thickness reaches its local radius of curvature the offset is
  `offsetTooLarge {limit: {minRadius, maxThickness, ...}, detail, hint}` on the tightest face (`maxThickness` a thickness
  that works there, in terms of the feature's thickness; the hint suggests reducing the stops or thickening the other
  way). Creases miter per point (`thickenReach` when an offset face cannot meet its neighbour, as for a constant
  thicken).
- Geometry: a variable thicken always runs the free-form offset machinery with per-point distances — surfaces, rim edges,
  crease miters and walls alike — so even an analytic sheet (plane, cylinder) is fitted (cubic, within 1e-5) and the face
  names follow the free-form convention. The constant path's exact quadric offsets do not apply.
- Not covered: variable `thin` walls, `moveFace`. Check: `crates/ck-model/tests/variable_thicken.rs`,
  `crates/ck-ops/src/surfacing/thicken.rs` (`surfacing::thicken::tests`), `tools/prop_probe.mjs`
  (`cap7_variable_thicken`, `ours-only` against the original kernel).

## Loft point sections (`loft` apex ends)

The first and/or last section of a solid `loft` can be a single POINT, so a hull bow, a cone-like body or a sail tip tapers to
a true point. A point section is a sketch that holds exactly ONE `point` entity and no other (non-construction) entity; the
point's position in the sketch plane is the apex. There is no extra field.

```json
{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"P2"},"points":[{"id":"p","x":0,"y":0}],"entities":[{"type":"point","id":"e1","p":"p"}],"constraints":[]}
{"type":"loft","id":"F3","op":"add","sketches":["F1","F2"]}
```

Rules:

- End conditions (`conditions`, step 1 of the Fusion-style conditions): optional list aligned with the sections (same length as
  `sketches`; `null` / missing / `{"type":"free"}` = free), entry `{"type":"free"|"directional"|"tangent"|"curvature",
  "angle"?: degrees, "weight"?: number, "face"?: ref}`. Only the first and last entry may be non-free (`loftConditionInterior`);
  a malformed list or entry is `loftConditionInvalid {detail, hint}`. `directional`: `angle` is measured from the profile plane
  (0 < angle < 180, default 90 = along the profile normal) and `weight` is the tension (> 0, default 1). In words: seen from
  the side of the loft, 90 leaves straight along the normal; 60 leans 30 degrees outward from that normal (the solid flares
  out of the profile, a cylinder between equal circles bulges); 120 leans inward (it necks in). The same at both ends: at the
  last section an angle below 90 means the rail arrives from the outside. The rail tangent is `weight * (sin(angle) * n +
  cos(angle) * o)`, `n` the unit profile normal into the loft and `o` the unit in-plane outline normal pointing out of the
  section (negated at the last section). Angle 90 with weight w equals `startNormal` / `endNormal` = w; a non-free entry wins
  over the legacy flag of its end. `tangent` / `curvature` parse and fail with `loftTangentEdges`. With guides, a centre line
  or a point end: `loftConditionCombo`; an angle other than 90 on an outline with a corner: `loftConditionCorner`. A steep
  angle or heavy weight that bulges the solid past its sections is reported by the `loftOvershoot` warning (and a result that
  fails validation is `loftInvalidResult`). Example: `"conditions":[{"type":"directional","angle":60,"weight":1.5},null,
  {"type":"directional"}]`.
- Only the first and the last section can be a point (not both: that is `loftProfiles`). A point section in the middle,
  guide curves with a point section and a `surface` loft with a point section are `loftFailed {detail}`.
- Geometry: the lateral surface of each piece of the neighbouring section converges to the apex (the B-spline loft surface
  with its last control-point row collapsed to the apex, same degree, knots and weights as the neighbour, so a circle to a
  point is an exact cone and a polygon to a point is a pyramid of planar triangles). `startNormal` / `endNormal` are ignored
  at the point end. Several stations (a hull) are interpolated as usual and end in the apex.
- Topology: one vertex for the apex shared by every rail, NO cap face and NO end edges at a point end; each lateral face has
  a pole in its loop (the loop closes in 3D, in uv it jumps along the collapsed iso-line, the same convention as a cone apex
  or a sphere pole). A circle to a point is 3 faces (two lateral halves + the cap), a square to a point is 5. Face names are
  the usual `Fn.S.<entity>[~k]`, `Fn.C0` / `Fn.C1` only for the end that has a cap.
- Automatic snap: a non-point END section whose bounding box is smaller than 1e-3 of the loft length (end-to-end centroid
  distance) is treated as a point at its centroid, so shrinking a section to nothing does not leave a degenerate cap.
- Structured error instead of an invalid solid: a section whose outline crosses itself is `loftProfileSelfIntersect
  {detail}`, or `loftSectionTooSmall {detail}` when it is also small against the loft length (under 1e-2); the hint says to
  make the section a simple closed curve or a point section. Previously such a loft returned `ok` with an invalid body.
- Validation gate: a solid loft is checked with the same validity check as the `validate` query before it is returned. An
  invalid result is rebuilt under alternative section matchings (even cut distribution, shifted start points, flipped
  orientation); when none is valid the loft is `loftInvalidResult {detail, hint}`. An end section whose cap outline folds
  back on itself at a scale the coarse crossing test misses (a spline with a double-clicked point) reports that in the
  detail. Loft errors carry `hint` when they have one. `tools/loft_fuzz.mjs --strict [--mode guides|point|centre|tangent]`
  asserts no trap and ok-implies-valid.
- A surface that passes through itself keeps a closed shell and a positive volume, so the gate also reads the finished
  solid for that (`ck_check::cross`: sampled triangles, each hit confirmed on the exact surfaces), for a face pinched to a
  point and for a solid that encloses nothing. With `connectors` or `twist` set, a crossing loft is `loftInvalidResult`
  with "crosses itself" in the detail (not re-matched). Without them the solid is still built and carries the warning
  `loftSelfCross {detail, hint}`. A solid that encloses nothing is always refused. Surface lofts are not checked, nor is a crossing smaller than the
  sampling or a contact without crossing elsewhere than such a pinch.
- Display mesh: no cracks at the pole and unit normals (the limit normal is used at the apex). STEP export writes the faces as
  rational B-spline surfaces with a repeated control-point row; re-import (pcurves of edges that reach the pole stay on the
  iso-line) gives the same volume to 1e-6 and a clean `validate`.
- Rails at the apex: with three or more sections the rails arriving at the point are clamped to the chord from the neighbouring
  section (speed `apexTangent` times the chord speed) instead of the natural spline end (zero second derivative), which let the
  surface overshoot into a dent and, for sections that shrink quickly towards a far apex, made the cross-section area grow again
  (a fold). `apexTangent` (0 to 2, default 1) is the loft option: 1 = the straight cone taper at the tip, smaller = a narrower
  spike, larger = a wider tip angle (for a hull that tapers to its bow the body gets slimmer as the factor grows). With two sections the loft is the straight cone either way.
  Check: `tools/loft_apex_check.mjs` (hull variants, far apex, `apexTangent`, exact cones).
- Not covered: guide curves through the tip, `startTangent` / `endTangent` at a point, a surface (sheet) loft to a point,
  booleans whose intersection curve passes THROUGH the apex (a cut away from the tip works).
  Check: `tools/loft_point_check.mjs` (wasm), `crates/ck-wasm/tests/loft_point.rs`, unit tests in `crates/ck-ops/src/loft.rs`.

## Loft correspondence and sections with inner loops

- Correspondence: every section's start points and orientation are decided against the PREVIOUS section (the first section
  decides for itself), never against a fixed first section. Sections on planes that rotate about a common axis (a stack
  turned past 90 degrees) therefore keep their pieces matched through a full turn; the old compare-against-the-first rule
  flipped the tail sections at the 90 degree crossing while the start points still matched, pairing mismatched halves and
  folding the loft (valid body, wrong volume: issue #2847, the 180 degree Pappus stack came out at 246.7 instead of 4441.3).
  Check: `crates/ck-wasm/tests/loft_rotated_sections.rs` (90 / 120 / 180 degrees, Pappus to 1e-3).
- Inner loops: a solid loft whose sections are regions with inner loops is hollow — the loft of the outlines minus the loft
  of the inner loops, hole j matched across sections by nearest centroid (a section may move its holes; a point section
  contributes its apex to every hole loft, so a ring plus a point is a hollow cone). Sections whose inner-loop counts
  disagree are refused: `loftProfile {detail, hint}` (the detail names the sections). A `surface` loft takes the outlines
  only — there is nothing to subtract. The marker's `loops` / `starts` list the outlines (the subtraction is an
  operation, not sketch wire).
  Check: `crates/ck-wasm/tests/loft_ring_sections.rs` (hollow tube, hollow cone, refusal), issue #1184.

## End references (`extrude` `upToFace`, `offsetFromFace`, `upToPoint`)

`extrude` (add or cut) can stop at a face, at a face moved by a distance, or at a point's plane.
The end condition names its target in `endRef`:

```json
{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"upToFace","endRef":{"kind":"face","id":"F2.C1","at":[10,20,-3]}}
{"type":"extrude","id":"F4","op":"cut","sketch":"F3","flip":true,"end":"offsetFromFace","endRef":"F2.C1","offset":-2.5}
{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"upToPoint","endRef":[0,12,0]}
{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"upToPoint","endRef":{"kind":"vertex","faces":["F2.C1","F2.S.e4","F2.S.e1"],"at":[0,20,0]}}
```

- `endRef` for the face ends: `{"kind":"face","id":<persistent face id>,"at":[x,y,z]?}` or the bare id string.
  `at` is optional: a point on the face when it was picked (see "Persistence" below).
- `endRef` for `upToPoint`: `[x,y,z]`, `{"kind":"point","at":[x,y,z]}`, or `{"kind":"vertex","faces":[ids],"at":[x,y,z]}`
  (the vertex shared by the named faces nearest `at`; follows the faces when the model is edited). The end plane is
  parallel to the sketch plane through the point.
- `offset` (expression, `offsetFromFace` only): the end plane is the face's plane moved along the face's OUTWARD normal
  by `offset`; negative moves into the material. Default 0.
- Direction: as for `blind`: along the sketch normal, `flip` reverses; for `op:"cut"` the sketch normal is reversed first
  (so a cut that must go along +normal needs `flip:true`, same as every cut).
- Targets: planar faces only. A plane that is slanted against the sketch is supported (the tool is trimmed with a boolean
  and the new end face takes the end cap's name `<id>.C<k>`). Cylinders, cones etc. are `upToFaceUnsupported`.
- Coverage: `upToFace` needs the face to cover the whole profile along the extrusion direction (`upToFaceOutside`);
  `offsetFromFace` and `upToPoint` use the (offset) plane without that test.
- Errors (oracle codes): `missingReference {field:"endRef", face?}` (absent, malformed or unresolvable `endRef`, or a
  face end with no body; this one is NEVER downgraded), `upToFaceBehind` (the face is not ahead of the whole profile
  or parallel to the direction), `upToFaceOutside {face}`, `upToFaceUnsupported {face}`, `upToPointBehind`.
- Fallback (REBUILD-ONLY): the four "unreachable" codes above are NOT errors by default. The feature runs as a blind
  extrude of `depth` and the regen result gets a warning
  `endConditionFallback {end, reason, fallback:"blind", depth, ...reason params}` (wire `warnings`, `[featureId, {code, params}]`).
  A GUI shows it as a yellow badge on the feature. `"strictEnd":true` on the feature turns it back into the error.
  A trim boolean that fails on a slanted end falls back the same way (`reason:"endClipFailed"`).
- Persistence: a face id that no longer exists is looked up again: first the unique face of the same `~k` family
  (`F2.C1~2` finds `F2.C1`), then, when `endRef.at` is given, the one planar face through that point. Both give a
  warning `endRefRelinked {from, to}`. An ambiguous anchor (a corner or an edge point) is `missingReference`. The
  normal case needs no relink: face ids come from the feature id, so editing parameters of earlier features (depth of
  the block, sketch dimensions) keeps `F2.C1` and the end follows the face. GUIs should store `at` with every picked face.
- `upToNext` is unchanged (already implemented: a through tool trimmed by the next faces of the body).
- Tool memory: a trimmed (slanted) tool has no `Recipe`, so mirror and pattern features reflect the finished body.
- Check: `tools/end_reference_check.mjs` (wasm, run by `tools/land.sh`), `crates/ck-model/tests/end_references.rs`.

## To object / From object (`extrude` `end:"toObject"`, `start:"fromObject"`)

An extrude or cut can end (and start) at any reference. The reference is resolved again on every regen, so the end follows
it when it moves (a Plane feature whose offset changes, a face of an earlier feature that grows, a sketch point that moves).

```json
{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"toObject","endRef":{"kind":"feature","id":"P1"},"endOffset":2}
{"type":"extrude","id":"F4","op":"cut","sketch":"F3","flip":true,"end":"toObject","endRef":"F2.C1"}
{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"toObject","endRef":{"kind":"body","name":"Lid"}}
{"type":"extrude","id":"F4","op":"add","sketch":"F3","start":"fromObject","startRef":{"kind":"face","id":"F2.C1"},"startOffset":2,"end":"blind","depth":5}
```

- `endRef` / `startRef`: a face (`"F2.C1"` or `{"kind":"face","id":..}`; flat faces only, its plane is used, it need not
  cover the profile), a plane (`{"kind":"std","id":"front"|"top"|"right"}`, `{"kind":"feature","id":<Plane feature>}`),
  a point (`{"kind":"sketchPoint","sketch":..,"point":..}`, `{"kind":"vertex","faces":[..],"at":[x,y,z]}`,
  `{"kind":"point","at":[x,y,z]}` or `[x,y,z]`: the plane through it parallel to the sketch), or, for an end only, a body
  (`{"kind":"body","name":..}`: the tool runs until it meets that body's surface, which may be curved).
- `endOffset` / `startOffset` (expressions, mm): move the plane along the extrusion direction (positive = further along).
  A body end takes no offset (`invalidValue {field:"endOffset", hint}`).
- `start:"fromObject"` works with `end` `blind` (depth measured from the start; a slanted start gives a parallel slanted
  end) and `toObject`; with any other end it is `invalidValue {field:"start", hint}`. `start` absent or `"sketch"` is the
  sketch plane. The profile is carried along the extrusion direction onto the start.
- A plane at an angle to the sketch is reached exactly: the long tool is trimmed along it (the new face takes the cap's name).
- Direction: as for `blind` (`flip`; a cut goes against the sketch normal unless `flip`).
- Strict, every failure is an error with a `hint` param (no `endConditionFallback`, no `strictEnd` needed):
  `missingReference {field, hint, face?|plane?|name?}` (absent or malformed reference, a face id that no longer exists,
  no body yet, a Plane feature that is gone or comes later in the timeline, a deleted sketch point, a body name not in
  the part), `upToFaceUnsupported {field, face, hint}` (a curved face), `endRefNoEnd {field, hint}` (the plane holds the
  extrusion direction), `endRefBehind {field, hint}` (the end is not ahead of the start for the whole profile),
  `endRefMissed {name, hint}` (the tool never meets the body), `endRefOutside {name, hint}` (the body does not cover the
  whole profile), `endClipFailed {detail, hint}` (the slanted trim failed).
- Persistence: a face id must exist. The only re-find is by name: the one face of the same `~k` family (`F2.C1~2` finds
  `F2.C1`, warning `endRefRelinked`). A picked `at` point is never used to re-find a lost face by position.
- Check: `crates/ck-model/tests/extrude_to_object.rs`.

## Hole: end conditions

`end` decides how far each centre's hole runs along the drill direction (into the sketch face, or out of it with
`flip`). Every centre gets its own length.

- `blind` (default in the builder): `depth` mm. `depth` is read for `blind` only.
- `through`, `throughBoth`: through the whole part (both exactly as before; `throughBoth` still drills one way only).
  `mid`, `upToPoint`, `toObject` are accepted and drill through all, as before.
- `upToNext`: to where the hole's axis first leaves the body. The axis may start in the body, on its face, or short of
  it across a gap; a shelled part is drilled through the near wall only. The bore runs a hair past that wall (as a blind
  hole ending at the far side does) so no film is left. A centre whose axis never leaves the body (it misses it, or
  drills away from it) is refused: `upToNextNone {point, detail, hint}` (`point` = 1-based centre index).
  **Changed:** before this, `upToNext` drilled through all like `through`; a saved part with `upToNext` on a body with
  more than one wall along a hole now keeps the walls past the first.
- `upToFace` with `endRef` (a face id, or `{id, at}`, resolved like an extrude's `upToFace`): to the plane of that face,
  measured along each centre's axis (a slanted face gives each centre its own length; the hole bottom is flat across
  the bore at the axis point). `offsetFromFace`: the same plane moved by `offset` mm along the face's outward normal
  (negative = into the material). A plane at the far side of the body gives a hole all the way there.
- Errors: no `endRef`, or a face that does not exist: `missingReference {field: "endRef"}`. `holeEndFace {detail,
  hint, ..}`: the face is not planar (`face`), its plane is parallel to the hole axis, or it lies behind the sketch
  plane of a centre (`point`, `distance`).
- `tip` (118 degree drill point) sits below the end for `blind` (unless the hole comes out the far side),
  `upToNext`, `upToFace` and `offsetFromFace`; never on a through hole.
- Check: `crates/ck-model/tests/hole_end.rs`.

## Hole: counterbore and countersink dimensions

`hole` cuts one tool per sketch `point`. Standard sizes (`size` M2..M24 with
`fit`) give the hole diameter `d`; `kind` picks the head shape.

- `kind:"simple"`: plain hole (or `diameter` instead of `size`).
- A plain `diameter` also works for `cbore` and `countersink` when no table `size` applies (a `size` that is in the
  table still wins and `diameter` is ignored). The step or cone must then be given explicitly: `cboreDiameter` and
  `cboreDepth` for a counterbore, `cskDiameter` (and optionally `cskAngle`) for a countersink. All given: built exactly as
  asked, no warning. Any missing: the hole is drilled as a SIMPLE hole of `diameter` and the regen result gets a warning
  `holeDowngraded {requested: "counterbore"|"countersink", built: "simple", missing: [field names], detail, hint}` under
  `warnings` (not an error; the body is built). With neither `size` nor `diameter` the hole is still refused
  (`holeInvalid {detail, hint}`), the hint naming what to give for the kind asked.
- `kind:"cbore"`: counterbore. `cboreDiameter` and `cboreDepth` (mm or
  expressions) override the ISO 4762 table values of the size; each is
  independent (absent: that table value, so documents without them are
  unchanged). Errors `holeCboreInvalid {hint, ...}`: `cboreDiameter <= d`,
  `cboreDepth <= 0`, or (only when a field is given) `cboreDepth >= hole depth`.
- `kind:"countersink"` (alias `"csk"`): always a cone. Head diameter
  `cskDiameter` (default: ISO 10642 table value of the size), included angle
  `cskAngle` in degrees (default 90, 0 < angle < 180). The cone starts with
  the head diameter at the top face and tapers at half the angle to `d`; cone
  depth = `(cskDiameter - d) / 2 / tan(cskAngle / 2)`.
- `kind:"csink"` (the legacy wire spelling): a plain hole, exactly as before,
  UNLESS `cskDiameter` is present, then it is cut like `countersink`
  (`cskAngle` alone does not switch the cone on). A document that has
  `csink` without `cskDiameter` therefore never changes; new documents should
  use `countersink`.
- Errors `holeCskDiameter {cskDiameter|cskAngle, holeDiameter|coneDepth,
  holeDepth, hint}`: head diameter <= `d`, angle outside (0,180), or the cone
  deeper than the hole. `hint` is a one-line fix.
- Persistent face names (tags after `<id>.S.`, `~k` per point as before):
  simple `h1` wall, `h2` bottom (`tip` cone); cbore `h1` counterbore wall,
  `h2` step floor, `h3` hole wall, `h4` bottom; countersink `K0` cone,
  `h1` hole wall, `h2` bottom. The top disc lies in the existing face and has
  no name. Names do not depend on the dimensions.

```json
{"type":"hole","id":"F4","sketch":"F3","standard":"iso","size":"M8","fit":"close","kind":"cbore","end":"blind","depth":20,"cboreDiameter":15,"cboreDepth":8.6}
{"type":"hole","id":"F5","sketch":"F3","standard":"iso","size":"M5","fit":"normal","kind":"countersink","end":"through","cskDiameter":10.4,"cskAngle":90}
{"type":"hole","id":"F6","sketch":"F3","standard":"iso","size":"M6","fit":"normal","kind":"countersink","end":"through"}
```

Check: `tools/hole_dims_check.mjs`, `crates/ck-model/tests/hole_dims.rs`.

## Threads: `threadData` request and `thread` feature

### `threadData` (read-only, stateless)

The thread tables live in the kernel (`crates/ck-model/src/threads.rs`), so a
GUI fills its "standard" and "size" dropdowns from this request instead of
hard-coding them, and an agent uses the same data. No session state is needed
(no `tag`). All lengths are mm.

```json
{"type":"threadData"}
-> {"units":"mm","standards":[{"id":"metric","description":"ISO metric coarse, M1 to M68 (60 degrees)","count":40,"sizes":["M1","M1.2", "..."]}, {"id":"UNC",...}]}

{"type":"threadData","standard":"UNC"}
-> {"standard":"UNC","units":"mm","sizes":[{"size":"1/4-20","standard":"UNC","major":6.35,"pitch":1.27,"tpi":20,
    "minorInternal":4.9,"minorExternal":4.77,"pitchDiameter":5.5256,"angle":60,"tapDrill":5.105,"tapDrillName":"#7",
    "classInternal":"2B","classExternal":"2A","tapered":false}, ...]}

{"type":"threadData","standard":"BSP","size":"G1/4"}      // one entry
```

Standard ids: `metric` (coarse, `M6`; the full ISO 261 coarse series M1 to M68), `metric-fine` (`M10x1.25`; the ISO 261 fine series, 99 sizes from `M1x0.2` to `M64x4`, e.g. `M44x1.5`, `M48x0.75`), `UNC`, `UNF`
(`1/4-20`, `#10-24`), `BSP` (parallel G, `G1/4`), `NPT` (`1/4 NPT`, tapered
1:16), `Tr` (`Tr20x4`), `Acme` (`Acme 1/2-10`). Aliases are accepted
(`ISO`, `G`, `bspp`, case-insensitive). `major` is the nominal diameter (for
NPT the pipe outside diameter, `pitchDiameter` the gauge-plane value);
`minorInternal` is D1 (the crest of an internal thread), `minorExternal` is d3
(the root of an external thread); `tapDrill` is the bore an internal thread is
cut into. An unknown standard or size is a wire error listing the choices.

### `thread` feature

A thread on a cylindrical face: the wall of a hole (internal) or a shaft
(external). Built from a `hole` feature, a circle cut through a body, or an
extruded circle: pick the face by its persistent name.

```json
{"type":"thread","id":"F5","face":"F4.S.c1","standard":"metric","size":"M6"}
{"type":"thread","id":"F6","face":"F2.S.c1","standard":"UNC","size":"1/4-20","length":12,"hand":"left","start":"top","modeled":true}
{"type":"thread","id":"F7","face":"F4.S.c1","standard":"metric-fine","size":"M12x1.5","class":"6H","length":"full"}
```

Fields: `face` (cylindrical face name), `standard` and `size` (a designation from
`threadData`, validated against the table), `class` (optional, default `6H` /
`6g`, `2B` / `2A`, `7H` / `7e`, ...; recorded, it does not change the geometry),
`length` (mm, or `"full"` = the whole face, the default; clamped to the face),
`hand` (`"right"` default, `"left"`), `start` (`"top"` / `"bottom"`: the end of
the face with the higher / lower coordinate along the axis, the axis oriented so
its dominant world component is positive; default the OPEN end: a hole's mouth,
a shaft's free end; `"top"` when both or neither end is open), `modeled`
(bool, default false). Internal or external is read from the face: concave =
internal, convex = external (reported as `internal`; it cannot be overridden).

**Cosmetic** (`modeled` false): no geometry change. The regen result gets, only
when there is at least one thread, a `threads` list (sorted by feature id):

```json
"threads":[{"id":"F5","face":"F4.S.c1","standard":"metric","size":"M6","class":"6H","pitch":1,"major":6,
  "minor":4.917468,"pitchDiameter":5.350481,"angle":60,"length":20,"hand":"right","internal":true,
  "modeled":false,"tapered":false,"diameter":5,"start":[20,20,-20],"dir":[0,-1,0]}]
```

`minor` is D1 for an internal thread, d3 for an external one; `diameter` is the
face's actual diameter; `start` / `dir` are the point on the axis where the
thread starts and the unit direction into the face. Drawings, a BOM and validation
read this list.

**Taper limits** (a `limits` list of `[featureId, {"maxHeight": h}]`, sorted by feature id, only when non-empty).
An `extrude` with `draft` (inward) on a profile that is one circle without holes (the "Cone" shape) reports
`maxHeight`: the extrude `depth` at which the taper closes to a point (`radius / tan(draft)`, less the start
offset). A UI can clamp its height field to it without recomputing:

```json
"limits":[["F3",{"maxHeight":12.5}]]
```

A depth equal to `maxHeight` (within 1e-9 of the radius) builds a valid cone with one apex vertex and no top cap;
a smaller one keeps the flat top; a larger one fails with `draftTooLarge {detail:"the taper closes to a point at
height H", maxHeight:H}` (also for the `draft` feature on a cylinder wall, where `maxHeight` is measured from the
neutral plane). Other profiles (a polygon whose edge collapses, several loops) keep the plain `draftTooLarge
{detail}` with no `maxHeight` and no `limits` entry.

**Warnings** (a `warnings` list of `[featureId, {code, params}]`, same shape as
`errors`, only when non-empty; the document still regenerates and `ok` stays true):

- `threadDiameterMismatch {expected, actual, size, standard, internal, nearest,
  hint}`: an internal thread wants the face diameter within 3 percent of the tap
  drill (or of the minor diameter), an external one within 3 percent of the major
  diameter. `hint` is actionable, e.g. `hole is 6.5, M6 tap drill is 5: drill the
  hole to 5, or choose M8 (tap drill 6.8)`, `shaft is 7, M8 major diameter is 8:
  turn the shaft to 8, or choose M7 (major diameter 7)`.
- `threadModelFallback {reason, hint}`: `modeled` was asked for but not built;
  the feature stays cosmetic (see the fallback rules below).

**Errors** (per feature, the rest of the document regenerates):
`threadSizeUnknown {standard, size, suggestions, hint}` (unknown standard or
size; suggestions are the nearest designations, or the standard ids),
`threadFaceNotCylinder {face, surface, hint}`, `missingReference` (no / unknown
`face`, or no solid yet), `invalidValue {field}` (`length` <= 0, bad `hand` /
`start`).

**Modeled** (`modeled` true): the real helical groove, cut with the helix-sweep
and boolean machinery.

- Profile: a straight-flank trapezoid with the standard flank angle (ISO / UN 60,
  BSP 55, Tr 30, Acme 29 degrees). SIMPLIFICATION: crests and roots are the
  flats of the basic profile (P/8 for ISO / UN, 0.1665 P BSP, 0.366 P Tr,
  0.3707 P Acme), never the rounded roots of the real standards. An internal
  thread cuts from just inside the bore out to the major diameter (the bore stays
  the actual face diameter, so a bore at the tap drill gives the usual slightly
  truncated crests); an external thread cuts from the minor diameter d3 out past
  the shaft surface. Left hand mirrors the helix.
- The groove starts a little outside an open start end so it runs out cleanly,
  and stops with a flat end inside the face (the thread length).
- Persistent names: the groove tool's faces are renamed `<id>.T0` ... `<id>.T5`:
  `T0` inner (internal) / outer (external) surface of the groove, `T1` lower
  flank, `T2` root (internal) / bottom (external), `T3` upper flank, `T4` start
  cap, `T5` end cap. The inner / outer surface lies in the void, so after the cut
  the body carries `T1`, `T2`, `T3` and, where the groove ends inside the
  material, `T4` / `T5`.
- Fallback rules (the regen never fails because of a modeled thread): the
  feature stays cosmetic, `modeled` reads false, the body is exactly as before and
  a `threadModelFallback {reason}` warning says why: the thread is tapered (NPT;
  modeled tapered threads are not built), the groove would need more than 60
  turns (the stand-in for a time budget: there is no clock in the kernel), the
  thread length is shorter than one groove, the bore is not smaller than the
  major diameter or is too small for the groove to reach it (a hole far under the
  minor diameter), the shaft is smaller than the root or so far over the major
  that the groove cannot clear it, the groove would cross an earlier modeled
  thread of the same face over more than 36 turn crossings (turns of the new
  groove x turns of the old one over the stretch both cover; refused before
  any boolean runs, the reason names the other thread and both turn counts), the
  boolean fails at every helix start tried, the result is an invalid solid or splits
  into several lumps, or the removed volume is not within 0.4x-1.6x of the
  analytic groove volume.
- Retries: the boolean can fail to close the intersection of a groove flank with the
  rim for one start position of the helix and not for the next (an M10x1 on a 30 mm
  shaft failed, 29 and 31 mm did not). The cut is therefore tried at up to three
  helix starts (0, 0.37 and 0.71 turns round the axis; the later ones also overshoot an
  open end by a different amount). The first is the default, so a thread that cuts
  at once is unchanged. The fallback reason says that the other starts failed too.
  Known limit: two modeled threads over the same stretch of one face (a left-hand
  thread over a right-hand one) are not built; the boolean fails on the crossing
  grooves even for a few turns (about 3 s) and for 20 x 20 turns ran for over a minute,
  so the second falls back and its warning says why.
- Volume: the removed volume equals the analytic groove volume (ring integral of
  the groove width over the cut radii, per pitch, times length / pitch); the
  tests check it to 5 percent for full-length threads and to 10 percent for partial
  lengths (the flat groove end).
- Check: `tools/thread_check.mjs`, `crates/ck-model/tests/thread_feature.rs`.

### Thread end treatment (`end`)

`end` (modeled threads only): `"plain"` (default, byte-identical to leaving it out: the groove just stops at the end
face) or `"chamfer"`: a 45 degree lead chamfer at each open end the thread reaches. On a shaft the end is cut by a cone
that starts on the end face at the root (minor) diameter less 0.03 pitch and meets the shaft surface, so the crest is
cut away to the root; in a hole the mouth gets a countersink opening to the major diameter at the end face and meeting
the bore. A thread that stops short of an open end (a `length`) gets no chamfer at that end. The chamfer is checked
against the volume of its cone; a failed cut keeps the plain thread and warns `threadEndFallback {reason}`. The
`threads` entry gets `"end":"chamfer"` when it was cut. Any other value is `invalidValue {field:"end"}`. A runout
(thread depth fading over about one pitch) and modelled taper are not built yet.

### Threads in patterns and mirrors

A pattern (`lpattern`, `cpattern`) or `mirror` carries the threads of its seeds onto every
instance, so the copies of a threaded hole, boss or shaft are threaded too.

- Which threads: a `thread` feature whose `face` was made by a seed (`thread.face` starts with the
  seed's id: `F4.S.h1` is a face of seed `F4`) is carried automatically, whether it comes before
  the pattern in the history or after it (a thread added later to an already patterned hole is
  copied onto the existing instances; patterns are walked in history order, so a pattern of a
  pattern picks up the new copies). A thread feature can also be listed in `seeds` (`["F4","F5"]`): that
  copies exactly that thread, even with `carryThreads:false`; a thread seed that produced no
  entry (failed, suppressed) is a `threadNotCarried` warning. `carryThreads:false` on the
  pattern / mirror switches the automatic part off (default true). A thread can still be put on
  one instance face by hand (`F4.S.h1@F7.2`). `mirror` with `body:true` copies every thread of
  the body (only when the thread precedes the mirror).
- Result: one `threads` entry per instance, named `<thread id>@<pattern id>.<k>` (`F5@F7.1`),
  with `face` the persistent instance face (`F4.S.h1@F7.1`), `start` / `dir` transformed by the
  instance transform, the same standard / size / class / length / hand (a mirrored right-hand
  thread is again right-hand), and the extra fields `instanceOf` (the source thread id),
  `pattern` (the pattern id) and `instance` (`F7.1`). A pattern of a pattern chains the names
  (`F5@F7.1@F8.2`) and `instanceOf` stays the root thread.
- Modeled threads: the groove is cut again on each instance wall (the thread is rebuilt on the
  instance face from the same request, so the same fallback rules apply, per instance). The
  groove faces are named like the source's with the instance suffix: `F5.T1@F7.1`. Removed volume
  is N x one groove (tests: 1e-3). `modelRequested:true` on an entry records that the groove was
  asked for even where it fell back.
- Warnings (`warnings`, keyed by the pattern id): `threadNotCarried {thread, face, reason, hint}`
  when an instance face cannot carry the thread (the instance hole was cut away by another
  feature, the face is no longer a cylinder, the size is unknown); the other instances still get
  theirs. Modeled fallbacks of an instance appear as `threadModelFallback` with the extra param
  `thread` (the instance entry id).
- Editing the source thread (size, length, hand, modeled) or the hole regenerates the instances:
  they are derived, not stored. Check: `tools/thread_pattern_check.mjs`,
  `crates/ck-model/tests/thread_pattern.rs`.
## Direct manipulation: `moveFace` and `moveBody`

Two ordinary features for GUI handles (drag a face arrow, drag the move / rotate gizmo of a
body). Both fail with a structured error and leave the model unchanged.

### `moveFace`

```json
{"type":"moveFace","id":"F7","faces":["F2.C1"],"mode":"offset","distance":2.5}
{"type":"moveFace","id":"F8","faces":["F2.S.e1"],"mode":"translate","translate":[3,0,0]}
```

- `faces`: persistent face names of the solid (a face split into `<id>~k` pieces is named by
  its base id). `mode: "offset"` (default): each face moves along its OUTWARD normal by
  `distance` (numbers or `"=expr"`; `flip: true` negates). Positive adds material: a pushed
  plane grows the part, a cylinder's radius grows, and a hole wall with a positive distance
  shrinks the hole. `mode: "translate"`: planar faces move by the component of `translate`
  `[x,y,z]` along their outward normal (the sliding part changes nothing); curved faces are
  `moveFaceUnsupported` in this mode. A distance of 0 is a no-op.
- Supported surfaces: planes, cylinders, cones, spheres, tori, extruded walls (spline outlines, see "Offset limits"). Unselected neighbours keep
  their surfaces and are extended or trimmed: vertices are re-solved on the incident
  surfaces and edges follow (ck-ops `move_faces_body`, the machinery shell uses). Round
  faces (fillets, cylinders) tangent to a pushed plane travel with it (translate rigidly) so
  the blend stays tangent; if that gives no valid body, the plain extension is tried.
- Topology, face order and every persistent name are unchanged, so references and later
  features (sketches on the moved face, fillets) keep working. Pcurves are rebuilt.
- Result checks: edges must not collapse or reverse, `ck-check` finds no new issue, the
  volume moves the way the faces do (all growing: not smaller; all shrinking: not larger).
- Errors (`regen.errors`): `nothingToCut` (no solid), `noFaces`, `missingReference`,
  `invalidValue {detail}` (bad mode, missing `translate`, non-finite), `moveFaceUnsupported
  {detail}` (free-form or other surface, an edge of a kind the solve cannot follow such as
  the ellipse a chamfer leaves, translate mode on a curved face, a face of a surface body),
  `moveFaceFailed {detail}` (an edge collapses or reverses, the result is not valid, the
  volume went the wrong way; e.g. pushing a 10 mm slab face in by 12, or the radius of a
  fillet next to its tangent planes).
- Not done: translating a cylinder sideways (moving a hole), carrying chamfers, a face
  moved past other geometry (no interference check against unrelated parts of the body),
  surface-body faces.

### `pressPull`

```json
{"type":"pressPull","id":"F9","faces":["F2.S.e5"],"continue":"straight","distance":10,"taper":{"type":"scale","endScale":1.1}}
{"type":"pressPull","id":"F9","faces":["F2.S.e5"],"continue":"straight","distance":-10,"taper":{"type":"draft","angle":-3}}
```

A flat face continued as if it were extruded (`press_pull.rs`). `faces`: flat faces by persistent name (a
`~k` split family by its base id, every piece continues); each continues on its own, in order. `continue`:
`"straight"` only (`"along"` is refused `invalidValue {field:"continue"}`, kept for later). `distance`: mm or
`"=expr"`, not 0; positive joins a piece (out of the material), negative cuts one (into it). `taper.type`:
`none` (default), `draft` (`angle` degrees, -85..85, outward positive: the outline grows, holes shrink; built by
`drafted_extrude`, so the same limits and corners as `extrude` `draft` with the opposite sign) or `scale`
(`endScale` > 0, about the face's area centre, holes included, linear in the run length; built by
`scaled_extrude`). Built as an extrude of the face outline (the face to profile conversion is internal), united
or cut with the same checks `moveFace` applies to a step (volume, validity, lump count).
- Names: the moved end keeps the face's name; the cap on the old face is consumed; new walls are
  `<id>.S.<tag>`, the tag the name of the face across the edge with `.` as `_` and `~` as `p`
  (`F2.S.e1` gives `F2_S_e1`). A straight run on walls it continues merges into them.
- Errors (model unchanged): `nothingToCut`, `noFaces`, `missingReference`, `invalidValue {field, detail, hint}`
  (distance 0 / not finite, `endScale` <= 0 or below 1e-6, `angle` out of range, unknown type, `continue`),
  `pressPullUnsupported {detail}` (not flat, surface body), `draftTooLarge` (`maxHeight` for a round face,
  `maxSize {param:"draft", unit:"deg"}` otherwise), `moveFaceFailed {detail}` with `maxSize {param:"distance"}`
  (a cut through the body, a join into other material, an invalid or splitting result).
- Query `faceRun {tag, faces}` -> `{items:[{face, found, flat, centre, normal, reach, area, endOf}]}`: `endOf` is
  `{feature, kind: extrude|revolve|sweep, input: depth|angle|path}` when the face is the moving end of one of those
  (the panel edits that feature), else null. The readout for a scale is `atan(reach * (endScale - 1) / distance)`.
- Not done: `continue: "along"`, twist with scale.
  Check: `crates/ck-model/tests/press_pull.rs`, `crates/ck-wasm/tests/face_run.rs`.

### `moveBody`

```json
{"type":"moveBody","id":"F9","bodies":[{"face":"F2.C1"}],
 "translate":[10,0,0],"rotate":{"axis":[0,0,1],"origin":[0,0,0],"angle":30},"copy":false}
```

- `bodies` (also `target`, and `body` when it is an object / array, or a string while `copy` is not true; an array, an
  object or a string): `{"body": name}` selects every lump with that body name (see "Separate bodies"),
  `{"face": name}` or the
  bare name selects the lump holding that face, `{"feature": id}` (or a bare id that is not a
  face name, i.e. has no `.`) selects every lump holding a face made by that feature — the face
  names `F17.*` (caps, walls, blends alike, so the GUI need not know which) including instance
  and patterned copies (`F17.*@F9.1`, an `insertPart` component `@F17.1`, a patterned row
  `F17.*@F2.3`); several entries add up; a feature with no such face is `missingReference`.
  `{"surface": featureId}` a surface body. Missing or empty: every lump of the solid.
- Motion: the rotation first (`rotate.axis` a vector, `"x"|"y"|"z"` or `{kind:"axis",axis:"x"}`;
  `origin` default the world origin; `angle` in degrees), then `translate`. Numbers or
  `"=expr"`. The older `dx/dy/dz` + `axis` + `angle` keys still read. No motion is a no-op.
- Placement of a library part: one `moveBody` at the end of the inserted group rotates and
  translates everything built so far as one rigid body (`rotate.axis` through `rotate.origin`,
  90-degree steps or any angle). Select only the inserted group with `bodies` when the document
  already holds other solids. Names are unchanged, so references made after it still resolve
  (`crates/ck-model/tests/move_features.rs`, `bldc_rotates_*`, `face_references_after_a_bldc_transform`).
- `copy: true` leaves the original and appends a moved copy whose face names get the
  instance suffix `@<id>.1`; otherwise the entities move in place and all names are unchanged. With `copy: true`, a
  string `body` names the copies (`bodyNameConflict` when the name is taken).
- Moved bodies are not united with what they touch or cross: the result may hold overlapping
  lumps (use a boolean feature after it).
- Errors: `nothingToCut`, `missingReference`, `invalidValue {detail}` (non-finite numbers,
  zero rotation axis, vector with the wrong length).

Checks: `crates/ck-model/tests/move_features.rs` (analytic volumes, names, the fillet carry,
a sweep of every face of several parts that must end valid or in a structured error),
`tools/move_check.mjs` (wasm, run by `tools/land.sh`).

## Offset limits: `shell` and `moveFace` hints, free-form walls

Shell and face offsets of extruded free-form walls (a closed sketch spline, a kidney / bean outline;
ck-ops `offset`, `shell`). The wall of such a part is an extrusion of a B-spline; its offset is the
extrusion of the offset curve (`offset_extrusion`: sampled along the profile, cubic interpolant refined to
1e-5 mm, no tensor grid), and the cap edge between that wall and a plane normal to the extrusion is the
offset profile placed in the plane (exact, no sampling).

- A closed sketch spline is a two-lap curve (domain twice the loop, split into two wall faces); a closed
  `cvspline` is one lap whose seam point is both end parameters. Every closest-parameter search on such a
  curve has two answers one lap apart, which scrambled pcurves and classification in the boolean (the
  generic `shellFailed`). `shell` and `moveFace` first cut those curves down to the lap window each face / edge
  uses (`offset::single_lap_body`, parameters kept).
- Errors now carry numbers (`shellTooThick`, `shellFailed`, `moveFaceFailed`, `moveFaceUnsupported`):
  `detail` (a sentence naming the face), `limit` (`"curvature"`: the offset passes a centre of curvature;
  `"thin"`: two sheets closer than twice the offset), `minRadius` (smallest radius of curvature found, or
  the narrowest gap for `thin`, mm), `maxThickness` (largest thickness / distance that works, 0.8 of the
  radius or 0.4 of the gap, rounded down to 0.01 mm; 0 when curvature is not the limit) and `face` (the limiting
  face). Example: `F2.S.e1~1 curves too tightly for an offset of 12.00 mm: its smallest radius of curvature
  is 7.04 mm, use at most 5.62 mm`. A cavity the boolean could not cut is diagnosed the same way: tightest
  free-form radius against the wall, then parallel planar faces closer than the wall allows (`thin`), else a
  `shellFailed` that says curvature is not the limit (and carries the boolean's own report).
- `shell` does not return a hollowed body that fails validation where the solid passed: `shellFailed` whose
  `detail` starts "the hollowed body is not valid", names the first issue, and ends with the wall that builds.
- A revolved free-form face (spline shoulder) shells: its seam edge moves onto the offset profile; an edge the
  fit cannot rebuild names the two faces it joins (`edge between A and B: ...`). Checks:
  `crates/ck-model/tests/shell_bottle.rs` (PET bottle, torus corner, drafted-groove cup).
- `moveFace` accepts extruded walls (any extrusion surface) in `offset` mode and reports the same hints.
- Checks: `crates/ck-model/tests/shell_spline_wall.rs` (analytic wall volumes of inward / outward, open /
  closed shells of spline and cvspline kidneys against an independently offset polygon; the too-thick hint
  with the suggested thickness shelling; moveFace of the wall), `tools/spline_shell_check.mjs` (wasm, run by
  `tools/land.sh`).
- Limits: the suggested thickness is a safe fraction, not the exact limit; a part thinner than the wall
  reports the plane gap only after the curvature limit is met; free-form faces other than extrusions
  (B-spline surfaces) report a sampled radius (40 x 40 grid) and still fit through the tensor grid (slow for
  long faces); thickness larger than the part height with an opened face is reported from the plane gap.

## Booleans on free-form walls and spheres on faces

- A pocket, boss or ring cut whose profile is a closed spline, on a solid whose walls are extruded closed
  splines (or any solid), used to fail with `booleanFailed`. Two causes: the section of the tool's wall with the
  other body's cap plane was marched instead of taken exactly (a plane perpendicular to an extrusion's rulings
  cuts it in the profile itself: `intersect::ss::plane_extrusion_perp`, exact and fast), and the two-lap
  closest-parameter ambiguity of a closed sketch spline made "this edge lies on that face" tests and the uv
  loops of the wall faces wrong. `boolean` now cuts both operands' two-lap curves down to their lap window first
  (`offset::single_lap_body`, shared with `shell` / `moveFace`).
- A lone sphere (a revolved semicircle) whose pole lies on a surface of the other body (the typical sphere
  centred on a face with its axis in the face plane) met it in a circle through the poles, which the face's uv
  polygon cannot hold: the sphere fragments collapsed and the sphere face was dropped (an error, or a silently
  wrong volume). The sphere is now turned about its centre until no pole is on the other body
  (`apply::unpole`; same point set, the face keeps its name, only seam and poles move). The union box check of
  the sanity test uses the loose box of the result (a hemisphere bulge has no edge on it).
- Checks: `crates/ck-model/tests/spline_boolean.rs` (ring cut, pocket, boss, through pocket on a spline and a
  cvspline kidney, analytic volumes against the standalone inner extrusion; spline pocket in a block),
  `crates/ck-model/tests/sphere_on_face.rs` (hemisphere face area 2 pi r^2, volume, validity, add and cut, six
  faces, both axes in the sketch, sketch on the face), `tools/spline_boolean_check.mjs` (wasm, run by `tools/land.sh`).
- Limits: the pole rotation applies to a body that is a single sphere face; a sphere that was already trimmed
  and then cut again on a pole-containing plane is not rotated. Splines whose section with a tilted plane is
  needed still march.

## Boolean robustness: robust mode and the `booleanFailed` report

- `boolean()` runs its ordinary attempts first (welding tolerance 10x, 1x, 100x as before). Only when every one of them
  fails to assemble a closed manifold does it run three more attempts in **robust mode** (`boolean::robust()`, a
  thread-local switch set by `RobustGuard`; 10x, 1x, 100x the tolerance) with three sliver-tolerant steps that would
  change, and slow, operations that already work: `imprint::cut_crossings` splits two cut curves of one face pair where
  they cross each other in their interiors (the branches of two equal tubes meeting symmetrically meet at a singular
  point; without a vertex there one edge is met from four directions); edge pieces between the same two vertices that
  stay within 100 tol of each other are one edge (a cut curve running 7e-4 beside a rim where two surfaces touch
  tangentially); a fragment whose sample lies within max(100 tol, 5e-4) of a face of the other solid is classified by the
  majority of all six rays (winding number on a near tie), because single rays disagree on a sliver lens. Operations that
  succeed without it are bit-identical to before. BenchCAD propeller (four crossed lofted blades) went from
  `booleanFailed` to a valid body (tools/bench/FINDINGS.md B4-3; `crates/ck-model/tests/propeller_boolean.rs`).
- A boolean that still fails reports `booleanFailed` with params that say where. Free-form walls that nearly coincide:
  `hostFace`, `toolFace`, `gap` (as before). Otherwise: `faces` (the faces bordering the open / non-manifold edges of the
  assembled result, up to 8, for example `["F8.S.e1~1@F9.1", "F8.S.e1~1@F9.3"]`), `issue` (`openEdge`,
  `nonManifoldEdge`, `badPairing`), `at` (`[x, y, z]`, a point on the first bad edge) and `hint` (a one-line remedy:
  move the tool by about 0.01, unite the bodies that touch each other first, or make near-coincident faces exactly
  coincident). The driver's fix hint (`packages/driver/src/verify.ts`) quotes them.
- Reference tool: `node tools/sample_sweep.mjs --wasm <wasm> --dir <samples> --out run.json` regenerates every kit
  sample (errors, volume, validity, CPU time) and `--compare before.json after.json` flags a sample that now errors, whose
  volume moves by more than 1e-6 relative, or that is more than 20 percent (and 0.3 s) slower; run it before and after a
  kernel change (a past change made swept-handle 79 s).

## Fuzzy tolerance and body-level booleans

Three additions to the boolean machinery. The coincidence corpus that measures them is `tools/boolean_corpus.mjs`
(`docs/boolean-corpus.md`).

### Fuzzy `tolerance` and `autoFuzzy` (every boolean-capable feature)

Any feature that combines a tool with the body (`extrude`, `revolve`, `sweep`, `loft`, `hole`, `thread`, patterns,
`combine`) reads two optional fields:

```json
{"type":"extrude","id":"F5","op":"add","sketch":"S4","end":"blind","depth":10,"tolerance":1e-5,"autoFuzzy":false}
```

- `tolerance` (mm, number or `"=expr"`, default 0 = exact booleans exactly as before): geometry of the tool that lies
  closer than `tolerance` to the body's geometry is treated as coincident. Mechanism (`ck-ops/src/boolean/fuzzy.rs`):
  before the boolean, every planar, cylindrical or spherical face of the tool whose surface is within `tolerance` of an
  equal-kind surface of the body (parallel plane, same axis and a radius within `tolerance`, same sphere centre) is moved
  onto that surface exactly with the move-face offset machinery (vertices and edges re-solved, pcurves rebuilt). The
  boolean then sees exactly coincident faces and its coincident-face merging (identical surfaces, orientation voting,
  the `touch` classification) applies. Nothing else changes. A snap that fails, makes the tool invalid or changes its
  volume by more than 4 x `tolerance` x area is discarded and the plain boolean runs.
- Suggested values: 1e-6 .. 1e-3 mm. The result differs from the exact boolean of the unsnapped inputs by at most
  `tolerance` in position; a cut whose remaining sliver is thinner than `tolerance` is removed entirely, a gap thinner
  than `tolerance` is closed.
- `autoFuzzy: true`: if the boolean fails (`booleanFailed`), comes out implausible (the post-boolean volume / box check)
  or comes out with more validity issues than its operands had, it is retried with `tolerance` 1e-7, 1e-5, 1e-3 (those
  above the given `tolerance`); the first retry that is plausible and valid wins. A result that fails the sanity check is
  never accepted: if no retry passes, the original error (`booleanFailed`, `booleanVolumeMismatch`) stands.
- Warning `booleanFuzzy {tolerance}` (in `warnings`, on the feature) says which fuzzy value decided the result, whenever
  the fuzzy value moved at least one face or a retry was needed. No warning: the boolean was exact.
- The `booleanFailed` hint now names these fields.

### `combine` feature (alias `bodyBoolean`): booleans between lumps of one document

A document can hold several lumps (separate bodies: a feature that does not touch the existing body adds a lump;
`moveBody` can leave lumps overlapping). `combine` operates on whole lumps:

```json
{"type":"combine","id":"F9","op":"cut","target":{"face":"F2.C1"},"tools":[{"face":"F4.C1"},{"lump":2}],
 "keepTools":false,"tolerance":1e-5,"autoFuzzy":true}
```

- `op`: `union` (`add`, `join`), `cut` (`subtract`), `intersect` (`common`), `split`, `exclude` (`xor`), `divide` (`fragments`).
- `target` (also `a`): a face name (bare string or `{face}`: the lump holding that face), `{lump: n}` (index in
  `massProps {bodies:true}` order) or `{body: name}`: every lump with the name (a body is the set of lumps that carry its
  name; a cut or an intersect acts on each lump, a union fuses what it can). `split` takes one lump only
  (`ambiguousBody` when several lumps have the name). `tools` (also `tool`, `b`): one or more lumps, same selectors
  (`{body}` takes every lump with the name); a tool may not be the target. `body` (optional): the name of the result
  (every lump of it; the first piece of a `split`), default the target's name.
- `union`: target united with each tool in turn (the arrangement is binary, so the n-ary union is sequential in the listed
  order; tools that overlap each other still end up in one lump). `cut`: target minus each tool. `intersect`: target inside
  every tool. `split`: the target cut into the part outside all tools and the part inside them (two lumps; the tools are
  united first).
- `exclude` (alias `xor`): the symmetric difference, pairwise in the listed order, `((target xor t1) xor t2) ...`: the
  points that lie in an odd number of the operands (one tool: the target outside the tool plus the tool outside the
  target). One body of several lumps, every lump with the result name; lumps are never fused (two pieces that touch on a
  face stay two lumps). Two boxes overlapping in the middle give two lumps; a tool wholly inside the target gives the
  target with a sealed void; a tool that overlaps nothing stays unchanged in the result with the warning
  `combineNoOverlap {op, tools}`; tools equal to the target are `combineEmpty`.
- `divide` (alias `fragments`): every cell of the arrangement of the target and the tools as its own lump, built tool by
  tool in the listed order (each cell so far split into its part outside the tool and its part inside, the tool's part
  outside every cell a new cell), so the cells are the non-empty regions of the Venn diagram of the bodies. One tool:
  target outside the tool, target inside it, tool outside the target. Neighbouring pieces share their walls exactly.
  `pieces` (array of `outside`, `inside`, `tool`; default all) keeps only those kinds (`outside`: target cells in no tool,
  `inside`: target cells in a tool, `tool`: tool cells outside the target). Pieces come in that order; the first takes
  the result name, the k-th `<name>.<k>`. A target that overlaps no tool is `cutNoEffect`; no piece of the kinds asked
  for is `combineEmpty`. Example:
  `{"type":"combine","id":"F9","op":"divide","target":{"body":"Block"},"tools":[{"body":"Pin"}],"body":"Part","pieces":["outside","inside","tool"]}`.
- `exclude` and `divide` always consume their tools (`keepTools: true` is `invalidValue`) and never move a tool to rescue
  a boolean (no perturbation, no sliver nudge). Every step is checked by volumes independent of the booleans (a cell =
  its part outside the tool + its part inside; a tool = its parts inside the cells + its rest), and every piece must be
  a closed solid with a positive volume: otherwise `combineCheckFailed {detail, expected, got}`. Tests:
  `crates/ck-model/tests/combine_exclude_divide.rs`.
- `keepTools` (default false): tool lumps stay as they were next to the result; otherwise they are consumed.
- `union` of tools that do not touch the target (or each other): a boolean union cannot fuse them, so the union is ONE
  body of several lumps: the tools are consumed, every lump of the result takes the result name (`body`, else the
  target's; unnamed stays unnamed), and `{body: name}` (combine, a targeted extrude / hole cut, `deleteBody`, `moveBody`,
  `scale`) and `massProps {bodies:true}` see it as that one body. The warning `unionDisjoint {tools:[name | "lump n"],
  kept}` lists the tools that touched nothing. A later `{body}` selection by such a consumed tool's own name, while no
  lump carries that name, selects the lumps the tool became (documents written while those tools kept their own names
  still work). `"disjoint":"keep"` keeps that older rule: the tools stay separate lumps under their own names
  (`"disjoint":"join"`, the older opt-in, is the default now). That default, and the naming of every piece of a cut,
  apply to documents with `"bodyRules": 2` at the top (every new document; see the book's Versions chapter); a document
  without it keeps the older rules (`disjoint` defaults to `"keep"`, a one-lump cut names its first piece only), so it
  regenerates as it was written. A cut or an intersect that leaves nothing of a lump of its target warns
  `combineLumpDropped {op, lumps}`. With
  `keepTools: true` a tool that touches nothing is not merged either way (merging would have duplicated it as a second
  lump); it stays as the kept tool under its own name and is listed with `kept: true`. A union where every tool touches is
  unchanged (one lump, no warning). The pieces a cut falls into all keep the body's name. Tests:
  `crates/ck-model/tests/body_identity.rs`, `crates/ck-model/tests/disjoint_union_name.rs`.
- A `cut` none of whose tools removes anything from the target (a tool that misses it, is tangent, touches only along
  an edge or a point, sits a hair away, or lies wholly inside a cavity) is not an error: the result is the target
  unchanged (same faces, names, lump) and the warning `cutNoEffect {tools: [name or "lump n", ..], kept: bool}` lists the
  tools. The tools are consumed unless `keepTools` (as in a cut that removes something; `kept` echoes `keepTools`), and
  `body` still names the result. If at least one tool cuts, there is no warning. A `split` that changes nothing stays the
  error `cutNoEffect` (it promises two lumps), as do the extrude / revolve / hole / split-plane cuts. Tests:
  `crates/ck-model/tests/combine_cut_noop.rs`.
- Persistent names: result faces keep the names of the faces they come from (target faces and tool faces keep their own
  feature ids; a face split by the operation gets the usual `~k` suffix), so references on both operands survive. Lumps not
  involved stay untouched and first in lump order; the result lumps follow.
- Errors: `nothingToCut` (no body), `missingReference`, `invalidValue {detail}` (unknown op, not exactly one target, no
  tools, tool is the target, `pieces` on another op, `keepTools` with exclude / divide), `booleanFailed`, `booleanVolumeMismatch`, `cutNoEffect` (a `split` changed nothing; a
  `cut` that removes nothing is the warning below; a `divide` whose target overlaps no tool), `combineEmpty` (intersect of
  lumps that do not overlap, exclude of equal bodies, divide with no piece of the kinds asked for), `combineCheckFailed`
  (exclude / divide), `bodyNameConflict`. An error leaves the body as it was.
- Kit-facing JSON shape: exactly the object above; the kit builds it from the selected lumps' face names or lump indices.

### `bodyBoolean` request (preview, nothing committed)

`{"type":"bodyBoolean","tag":"main","op":"intersect","target":"F2.C1","tools":["F4.C1"],"tolerance":1e-5,"autoFuzzy":true}`
runs the same operation on a copy of the current body and answers
`{"ok":true,"lumps":n,"volume":v,"area":a,"faces":[...],"toleranceUsed"?:t}` or
`{"ok":false,"error":{"code":..,"params":{..}}}`. The state is not changed; to keep the result, add the `combine` feature.

### Body identity: `index` and `name` of a body, `faceBody` / `triBody` of the meshes

A body is a lump (what `massProps {bodies:true}` lists, surface/sheet lumps included). Its `index` is the lump's rank among
the live lumps; it is the same number in every reply below.

- `massProps {bodies:true}` (also with `densities`): `result.bodies[i] = {volume, area, com, name, index[, mass]}`;
  `name` is the document's body name (`newBody`, `combine` `body`, `moveBody` copy `body`, ...) or `null`; `index` is `i`.
- The regen / render reply's `body` (and each `surfaces[k][1]`, a separate imported surface body whose lumps are its own and
  not in `massProps`): `body.faceBody` is an int array parallel to `body.faces` (and to `triFace` values): the `index` of
  the body each face belongs to. `body.faces[i].lump` (present when the part has several lumps) is the same number.
  Per triangle: `faceBody[triFace[t]]`. Next to it, `body.bodyNames` is `[string|null]`, one entry per body (index -> body
  name, `null` when unnamed, the same order and indexes as `massProps` `bodies[].index`, so `bodyNames[faceBody[f]]` names a face's
  body without a `massProps` query); `surfaces[k][1]` carries its own `bodyNames` for its own lumps (the same convention as its `faceBody`).
- `exportMesh`: `faceBody` parallel to `faces`, and `triBody`, an int32 buffer (after `triFace`) with the `index` of each
  triangle's body (parallel to `triFace`).
- Consistency: all of them come from `ck_topo::mass::face_bodies` / the same lump order as `massProps`; surface bodies made
  by features are lumps of the one body and appear in all of them. Tests: `crates/ck-wasm/tests/body_identity_mesh.rs`.
- Gate: the original kernel has none of these keys; `tools/gate.mjs` drops `faceBody`, `bodyNames`, `bodies[].index` and a null `name`
  from both replies before the byte comparison (`dropAdditive`), the baseline is not lowered.

### Separate bodies: `op: "newBody"` and body names

Decision record: `docs/adr/0004-multiple-bodies-in-one-part.md` (step 1). Tests: `crates/ck-model/tests/new_body.rs`,
`crates/ck-wasm/tests/new_body_wire.rs`.

```json
{"type":"extrude","id":"F3","op":"newBody","body":"Case","sketch":"S3","end":"blind","depth":10}
{"type":"moveBody","id":"F5","bodies":[{"body":"Case"}],"translate":[0,30,0],"copy":true,"body":"Case2"}
{"type":"combine","id":"F6","op":"cut","target":{"body":"Case"},"tools":[{"body":"Tool"}],"body":"Case"}
```

- `op: "newBody"` (read aliases `new`, `separate`; written `newBody`) on `extrude`, `revolve`, `loft`, `sweep` (profile
  regions, `thin`, `draft` and every end condition keep working): the result is added as its own lump and is NOT united
  with lumps it touches or crosses; the existing lumps are untouched. Overlapping lumps are legal in a result (as after
  `moveBody`). With no body yet it is a plain solid with the same faces and names as `add`. Face names are those of the same
  feature with `add`. Every other solid-producing feature (`rib`, `thread`, `hole`, `lip`, patterns, `surface*`, ...)
  refuses an `op` of `newBody` with `invalidValue {detail: "operation newBody is not supported by <type>", hint}`.
- `op: "intersect"` (read alias `common`) on `extrude`, `revolve`, `loft`, `sweep` and the solid primitives keeps only the
  volume the tool shares with the body, as a cut keeps what lies outside it; same `target` rule as a cut (no target: every
  body it meets). A tool that shares no volume is refused with `intersectNoOverlap {detail, hint}` (body unchanged). Book:
  features-solids.md, "Operations and the body". Tests: `crates/ck-model/tests/intersect_op.rs`.
- `body` (optional string) names the lump(s) a feature creates: on a `newBody` extrude / revolve / loft / sweep; on
  `moveBody` with `copy: true` (names the copies, the original keeps its name; every copy of one `moveBody` gets the
  name); on `combine` (names the result lump, the first one of a `split`; default: the target's name stays, if it has
  one). A `body` on an extrude / revolve / loft / sweep whose `op` is not `newBody` is `invalidValue {detail}`. On
  `moveBody`, a string `body` without `copy: true` keeps its older meaning (an alias of `bodies`, a selection), so
  documents written before this step read as before; `body` as an object or array is always the selection alias.
- The name is stored on the lump. It follows the lump through later features: a cut, a fillet, a regen after an unrelated
  edit. The rule is the lump's origin, the lowest-numbered feature that owns one of its faces (a face made inside an
  instance, `F2.C1@F9.1`, is owned by the feature that made the instance, `F9`); `combine` gives its result the target's
  name (or its own `body`) explicitly. Unnamed lumps behave exactly as before. A feature whose result merges two named
  lumps keeps the name of the lump with the lowest origin.
- `moveBody` with `copy: true` also takes `mirror: <plane>` (a standard plane, a plane feature or a planar face): the copies
  are the mirror images about the plane (then moved by the motion, if any). Solid bodies only. A `mirror` feature whose
  seed's tool has no recipe (a hole, loft or sweep) reflects the tool body itself.
- Selector `{"body": "<name>"}` next to `{face}`, `{feature}`, `{lump}`: `moveBody.bodies`, `combine.target` and `tools`,
  `deleteBody.bodies`. Where several lumps are allowed it selects every lump with the name (a copy made from two lumps by
  one `moveBody` shares one name); `combine.target` takes exactly one.
- A cut limited to one body is a composition: a `newBody` tool, then `combine` `cut` with `target {body}` and the tool.
- Reporting: `massProps {bodies:true}` entries carry `name` when the lump has one (absent otherwise). `interference` pairs
  carry `aName` / `bName` likewise. `validate` does not report overlapping lumps as issues: `ok` and `issues` are
  unchanged, and when lumps overlap the reply gets an `info` array of
  `{"code":"bodiesOverlap","severity":"info","a":<face id>,"b":<face id>,"aName"?,"bName"?,"volume":<common volume>}`
  (the key is absent when nothing overlaps); run a `combine` to resolve it.
- Errors (`regen.errors`, the feature fails and the body is as it was):
  - `bodyNameConflict {name, features:[id, id]}`: a live lump already has the name; `features` lists the feature that made
    that lump (its origin) and the feature that asked for the name.
  - `missingReference {name, nearest:[names]}`: a `{body}` selector matches no lump; `nearest` are up to three existing
    names, closest first.
  - `ambiguousBody {name, candidates:[{lump, face}]}`: the target of a `split` named several lumps (`lump` is the wire index,
    `face` one face id of it).
  - `invalidValue {detail, hint?}`: `newBody` on a feature that does not take it, `body` that is not a non-empty string,
    `body` without `newBody` on extrude / revolve / loft / sweep.
- Limits: a `fillet` or `chamfer` whose picks all lie on one lump acts on that lump alone (the other lumps, a coincident
  copy for one, take no part and are put back unchanged); picks spread over lumps that overlap still fail with
  `blendFailed` (independent of names): `combine` the lumps first, or keep them apart. In an assembly (`insertPart`
  components) the blend sees the whole body as before. A pattern whose seed is a `newBody` feature copies it as separate lumps
  (unnamed). `targets` on `cut` / `intersect` / `join` is not part of this step.

### Edge contact in results

Two solids (or two parts of one result) that touch along an edge used to make a four-face edge: a union of two boxes
sharing only an edge was `booleanFailed`, and a later boolean on a body with such a contact could return an invalid body.
Now the union of two solids whose faces are all kept whole is the two lumps side by side, and any other four-face edge of
a result is split into two coincident two-face edges, one per material wedge (`ck-ops/src/boolean/contact.rs`: the faces
around the edge are sorted by angle, the consecutive pairs that bound material keep the edge and its twin). The pieces
stay joined at the end vertices only; the edge-contact corpus cases and 600 random grid sequences
(`crates/ck-ops/tests/boolean_grid_fuzz.rs`) give valid bodies of exactly the cell-count volume.

### Whole-sphere operands

Two whole spheres meet in a circle that crosses the seam of a sphere once only when its axis lies along the line of
centres; the sphere is turned to that axis before the boolean (face names unchanged), which makes overlapping balls
unite / cut. The post-boolean volume check no longer confuses a flipped whole sphere (a spherical void) with the
unflipped one (face-volume memo key includes the sense for seam-only faces), so a ball void in a block is accepted.

## Design rules: `profiles` and `checkProfile`

A rule engine on top of `validate` / `check` (crates/ck-ops/src/profile). A
**profile** is a named list of rules, each with parameters and a severity. Every
**issue** names the failing faces and edges by persistent name, so the GUI
Diagnostics tab, a viewport heat map / highlight and an LLM agent all read the
same list. Both requests are read-only; no tag state changes. All lengths mm,
angles degrees, areas mm2.

### `profiles` (stateless)

Lists the built-in profiles (with the parameter values each uses) and the rule
catalogue, so a GUI can build a settings form from `params`.

```json
{"type":"profiles"}
-> {"profiles":[{"id":"fdm-print","name":"FDM 3D printing","description":"...","rules":[
      {"id":"minWall","title":"Minimum wall thickness","description":"...","severity":"error",
       "params":[{"name":"min","type":"number","default":1.2,"value":1.2,"unit":"mm","min":0,"description":"Thinnest wall allowed"}]},
      {"id":"overhang","severity":"warn","params":[
        {"name":"angle","type":"number","default":45,"value":45,"unit":"deg","min":0,"max":90,"description":"..."},
        {"name":"direction","type":"vec3","default":[0,1,0],"value":[0,1,0],"unit":"","description":"Build direction (up)"},
        {"name":"minArea","type":"number","default":0.5,"value":0.5,"unit":"mm2"}]}, ...]},
     {"id":"cnc-3axis",...}, {"id":"injection",...}],
    "rules":[{"id":"openShell","title":"Watertight","description":"...","severity":"error","params":[]}, ...]}
```

`value` is what the profile uses, `default` what the rule uses on its own.

### `checkProfile`

```json
{"type":"checkProfile","tag":"main","profile":"fdm-print","opts":{"samples":3000,"maxIssues":100}}
{"type":"checkProfile","part":<part>,"profile":{"id":"mine","name":"Mine","rules":[
   {"id":"minWall","params":{"min":2},"severity":"error"},{"id":"draft","params":{"minAngle":2,"direction":[0,0,1]}}]}}
```

* `profile`: a built-in id (`fdm-print`, `cnc-3axis`, `injection`) or an inline
  `{id?, name?, rules:[{id, params?, severity?}]}`. Rules not listed do not run;
  omitted `params` keep the rule defaults; `severity` is `error|warn|info`.
  Unknown profile / rule / parameter, a wrong type or an out-of-range value are
  wire errors that list the valid choices.
* Subject: the tag's regenerated body (`tag`, default `main`; no body gives
  `null` like `check`), or `part`: the document is regenerated privately
  through the same incremental regen cache as `regen`, so re-checking an edited
  document only replays the changed tail (and a tag is neither created nor
  changed). A part that makes no body returns `{profile, noBody:true, errors}`.
* `opts.samples` (default 3000): surface samples for the ray rules.
  `opts.maxIssues` (default 100): cap per rule, the rest is counted in
  `summary.truncated`.

```json
-> {"profile":{"id":"fdm-print","name":"FDM 3D printing","rules":[...effective rules and parameters...]},
    "ok":false,
    "issues":[
     {"rule":"minWall","severity":"error",
      "message":"Wall between F2.C1 and F4.C1 is 0.50 mm thick, under the 1.20 mm minimum: thicken it by 0.70 mm.",
      "faces":["F2.C1","F4.C1"],"edges":[],"value":0.5,"limit":1.2,"unit":"mm","at":[10.33,0.67,10]},
     {"rule":"minInternalRadius","severity":"warn",
      "message":"Sharp internal corner F2.S.e1|F4.S.e0#9 (radius 0) between ...",
      "faces":["F4.S.e0","F4.S.e1"],"edges":["F4.S.e0|F4.S.e1#9"],"value":0,"limit":1,"unit":"mm"}],
    "summary":{"errors":5,"warnings":1,"infos":0,"total":6,
      "rules":[{"rule":"minWall","severity":"error","issues":5,"passed":false}, ...],
      "truncated":[],"skippedFaces":[],"samples":3000}}
```

Issue fields: `rule`, `severity`, `message` (actionable, with the numbers),
`faces` (persistent face names, usable in `describe` / `resolve` and as
highlight targets), `edges` (persistent edge keys `faceA|faceB#n`, as in
`body.edges[].key`), `value` (what was measured) and `limit` (what was allowed),
`unit`, and `at` (a point on the part to focus on, when known). `ok` is true when
there is no `error`. `skippedFaces` lists faces whose triangulation failed (the
sampled rules cannot see them). Issues are ordered worst first within a rule.

### Built-in profiles and rules

| Profile | Rules (default severity; main defaults) |
|---|---|
| `fdm-print` | `openShell` (error), `bodyCount` (warn), `minWall` (error, 1.2), `overhang` (warn, 45 deg, +Y up), `bridge` (warn, 10 mm), `minFeature` (warn, 0.8 hole/pin diameter and gap), `plateContact` (warn, 20 mm2) |
| `cnc-3axis` | `openShell`, `minInternalRadius` (warn, cutter radius 1.0, tool axis +Z), `minWall` (warn, 1.0), `undercut` (error, from +Z) |
| `injection` | `openShell`, `draft` (warn, 1 deg, pull +Z), `uniformWall` (warn, +-25%), `minWall` (info, 0.8) |

Accuracy and limits (the rules are a first slice, not a certification):

* **Exact** (from the B-rep): hole and pin diameters (`minFeature`, cylinder
  radius, full-circle barrels only, blend faces ignored), concave cylinder
  radii and sharp concave edges parallel to the tool axis
  (`minInternalRadius`), watertightness (`openShell`: open / non-manifold
  edges, inside-out solids by volume sign) and solid count (`bodyCount`).
* **Mesh based** (the display triangulation, error about 4e-4 of the part
  diagonal): `overhang`, `bridge`, `plateContact`, `draft` and the facing-away
  half of `undercut` are exact for planes (constant normal) and a per-triangle
  area-weighted measure for curved faces. `draft` of a plane, a cone and an
  axis-parallel cylinder is exact; a face is flagged when at least half of its
  area is under the limit. `overhang` measures from vertical (0 wall, 90 flat
  ceiling) and ignores triangles lying on the build plate (lowest height).
  `bridge` takes a flat (within `flatTolerance`) downward face above the plate
  and reports its narrowest horizontal width as the span; it does not look for
  supports underneath.
* **Sampled** (rays from area-proportional samples, `opts.samples`):
  `minWall` (inward ray to the opposite wall; the hit must face along the ray
  within about 45 degrees), the gap half of `minFeature` (outward rays that
  meet a wall facing back), the hidden-under-material half of `undercut`, and
  `uniformWall` (median thickness per pair of faces against the part's median;
  only pairs much wider than their separation count as walls, so plate ends and
  solid blocks are ignored). A feature thinner than the sample spacing can be
  missed.
  Thickness is the straight distance along the surface normal, not the
  inscribed-sphere thickness: at the edge of a thin plate it reports the
  length, at a sharp wedge tip it reports the distance across.
* Not covered yet: sheet-metal rules (bend radius, flange length, flat
  pattern), custom user rules, draft sign / parting line, tool reach and
  stock, support volume, build orientation suggestion.

Checks: `crates/ck-model/tests/profile.rs` (native, small known parts: a box
with 0.5 mm walls, a 45 degree underside, a 0.5 mm hole, a 0.4 mm slot, drafted
and straight extrudes), `tools/profile_check.mjs` (wasm, run by `tools/land.sh`;
`--bench` sweeps the BenchCAD parts: no failures, every run under 5 s).

## Assembly mates and the degrees-of-freedom report

`mate` features constrain inserted components (`insertPart`). A mate has `a` and `b`, persistent face references
(`F2.C0@F2.1`: face of component `F2`), and moves the component of `a` onto the component of `b`; if that
component is `fixed` the other one moves. Both fixed is `mateFixed`; both faces on one component is
`mateSameBody`; an unresolved face is `missingReference`; geometry a kind cannot use is `mateGeometry`
with `params.detail` saying why; a mate the solver cannot satisfy together with the earlier ones is
`mateConflict` (below). No mate ever panics, and a rejected mate leaves every component where the earlier
mates put it.

Oracle kinds (`coincident`, `concentric`, `distance`, `parallel`) are unchanged. Kinds added here (the "Leaves"
column is the remaining freedom of a free component mated to a fixed one):

| `kind` | Fields (besides `a`, `b`) | Faces | Constraint | Leaves |
|---|---|---|---|---|
| `angle` | `angle` (degrees, default 0), `flip` (supplementary angle) | plane / cylinder / cone (normal or axis) | angle between the two directions | 5 |
| `perpendicular` | | plane or axis pairs; plane + axis puts the axis along the normal | directions at 90 degrees | 5 |
| `tangent` | `flip` | cylinder or sphere (a) on plane (b); plane (a) on cylinder / sphere (b); cylinder-cylinder (parallel axes), sphere-sphere, sphere on cylinder (sphere in `a`) | contact; the side of a plane is the one the faces start on, `flip` takes the other; `flip` on two round faces is internal contact (radius difference) instead of external (sum) | cylinder on plane 4 |
| `lock` | | any face of each component | relative pose when the mate is made, kept when either moves | 0 |
| `symmetric` | `c` (planar mirror face) | plane+plane, cylinder+cylinder, sphere+sphere | `a` is the mirror image of `b` about `c` (`c`'s component is treated as fixed) | plane pair 3 |
| `width` | `a2`, `b2` | `a`, `a2` parallel planes of the tab; `b`, `b2` parallel planes of the slot | tab mid-plane on slot mid-plane, normals parallel | 3 |
| `center` | `c`, `d` (here `a`, `b` are the two reference faces and `c`, `d` the two faces of the part to centre) | all four planar; `a`, `b` parallel and different, `c`, `d` parallel and different, on two components (`a`, `b` on one, `c`, `d` on the other) | mid-plane of `c`, `d` on the mid-plane of `a`, `b` (signed distance of `c` to `a` equals that of `d` to `b`), normals kept parallel; the part moves unless it is fixed (then the reference does). Re-solved on every regen, so the part stays centred when the gap changes (a `distance` mate keeps its offset from one wall) | 3 |
| `hinge` | `a2`, `b2` optional, `distance` (stop offset) | cylinders / cones (concentric); `a2` / `b2` planes (axial stop) | concentric axes, stop faces in contact | 1 rotation (2 without the stop) |
| `slot` | `b2` optional, `flip` | `a` pin (cylinder), `b` (and `b2`) planar slot wall(s) | pin axis parallel to the walls and centred between `b` and `b2` (or resting on `b`) | 4 |
| `screw` | `pitch` (length per turn, default 1), `angle` (drive, degrees, may exceed 360), `flip` (left hand) | `a` screw and `b` nut cylinders | concentric, and advance = pitch * turns; with `angle` the nut is placed that far along the thread | 1 helical; 0 with `angle` |
| `gear` | `ratio` (turns of `a` per turn of `b`, default 1), `angle` (drive of `a`, degrees), `flip` (same direction) | `a` driver and `b` follower axes (cylinders) | `b` turns `-angle / ratio` about its axis, measured from the pose when the mate was made | one coupling row, one more with `angle` |
| `rackPinion` | `radius` (pitch radius), `angle` (drive of the pinion), `dir` (unit vector, for a planar rack), `flip` | `a` pinion (cylinder), `b` rack: cylinder (its axis is the travel direction) or plane with `dir` | rack travel = radius * pinion angle | one coupling row |
| `limits` | `of` (`"distance"` default, or `"angle"`), `min`, `max` (length, or degrees) | two planes (distance along `b`'s normal), or two directions (angle) | the measured value is clamped into the range, by translating the mover (distance) or rotating it about the origin of face `a` (angle); inside the range the mate consumes no freedom. An angle between two components joined by a `hinge` or `revolute` (faces across its axis) is signed about that axis and the range may pass 180 (a value is turned by 360 only when that puts it inside the range); a missing `min` is then 0 and a missing `max` 180. Positive is the way the joint's value grows: a hinge moves the part of its `a` (of its `b` when that one is fixed) and grows right-handed about the axis direction of its other face (a revolute about its target connector's z). So the fixed part and the face directions decide the side; write `-110..0` for the other one. When the pose the limit was made in, clamped as an unsigned angle, only reads in range mirrored, the other side counts as positive (never for a negative `max`). Otherwise the angle is unsigned (0 to 180) | 6 inside the range |

`center` errors (all on the mate, `params` empty): `mateCenterNotPlanar` (one of the four faces is not a plane), `mateCenterSameFace` (a pair is one face, or two faces in one plane), `mateCenterNotParallel` (a pair is not parallel), `mateCenterSplit` (the faces of a pair are on different components); a missing `c` or `d` is `missingReference`, reference and part on one component `mateSameBody`, both fixed `mateFixed`, and a `center` the earlier mates of the part contradict is `mateConflict`.

Couplings (`gear`, `rackPinion`, `screw`) are measured from the placements the components have when the mate
is made (after the earlier mates were solved), so a later mate that moves the driver drags the follower. The
follower is the component of `b` (if `b` is fixed, `gear` and `screw` swap roles and invert the relation;
`rackPinion` then answers `mateFixed`). The rotation of a driver is read modulo 360 degrees; `angle` itself is
not (a screw with `angle: 1080` is three full turns). Not supported (`mateGeometry`): `symmetric` with `c` on a
moving component, `tangent` with the cylinder in `a` and a sphere in `b`, a rack that is neither a cylinder
nor a plane with `dir`.

Examples:

```json
{"type":"mate","id":"F5","kind":"hinge","a":"F2.S.e1@F2.1","b":"F2.S.e1@F1.1","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1"}
{"type":"mate","id":"F7","kind":"gear","a":"F2.S.e1@F2.1","b":"F2.S.e1@F3.1","ratio":2,"angle":40}
{"type":"mate","id":"F8","kind":"screw","a":"F2.S.e1@F1.1","b":"F2.S.e1@F2.1","pitch":2,"angle":1080}
{"type":"mate","id":"F9","kind":"limits","a":"F2.C0@F2.1","b":"F2.C1@F1.1","min":0,"max":15}
{"type":"mate","id":"F10","kind":"center","a":"F2.C0@F1.1","b":"F2.C1@F1.1","c":"F2.C0@F2.1","d":"F2.C1@F2.1"}
{"type":"mate","id":"F6","kind":"width","a":"F2.C0@F2.1","a2":"F2.C1@F2.1","b":"F2.C0@F1.1","b2":"F2.C1@F1.1"}
```

### Degrees of freedom: `assembly` in the regen reply

When the document has a mate of an added kind (or a rejected one), or when the request has `opts.dofReport:
true`, the regen reply carries an `assembly` object next to `components` (assemblies of oracle kinds only keep
the oracle reply byte for byte unless asked):

```json
"assembly": {
  "dof": {"total": 2, "translational": 1, "rotational": 1},
  "components": [{"id": "F1", "fixed": true, "dof": 0, "translational": 0, "rotational": 0},
                 {"id": "F2", "fixed": false, "dof": 2, "translational": 1, "rotational": 1}],
  "overConstrained": true,
  "redundant": ["F4"],
  "conflicts": [{"mate": "F5", "with": ["F3", "F4"]}]
}
```

* `dof.total` is the dimension of the motion space of all floating components left by all mates together
  (couplings count once). `rotational` is the part that rotates (the rank of the rotation block of the motion
  space), `translational` the rest. Each component's own numbers are the motions it can still make, so a
  component locked to a floating one reports the freedoms of that one. Fixed components report 0.
  `components[].dof` in the regen reply carries the same number once an added kind is present.
* `redundant` lists mates that add no constraint (their rows depend on the earlier mates): harmless, but they
  are why `overConstrained` is true.
* `conflicts` lists each mate the solver rejected (also an error `mateConflict` on that mate, whose
  `params.mates` is the mate followed by its neighbours) with the earlier mates on the same components. A
  rejected mate is dropped and the components return to the pose before it.
* The rank comes from a numeric Jacobian of the mate residuals at the solved pose (singular values below
  1e-6 of the largest count as zero), so a near-singular pose can misreport. Assemblies of more than 30
  floating components skip the null-space part (`truncated: true`).
* Solve order is deterministic: the new mate's mover first, then the other components in insertion order,
  each against its own mates with the rest frozen, repeated until nothing moves (at most `8 n` moves, else
  `mateConflict`).

Native checks: `crates/ck-model/tests/mates_ext.rs` (hinge leaves one rotation, gear 2:1 turns the follower by
half, screw advance, rack travel, tangent distances, limits clamping, conflicts and redundancy named, structured
errors); wasm: `tools/mate_check.mjs` (run by `tools/land.sh`).

## Wrap: text and closed profiles on a cylindrical face (`wrap`)

`{"type":"wrap","id":"F9","sketch":"F8","profiles":["t1"],"face":"F1.S.e3","op":"cut","depth":0.4,"method":"auto","alongAxis":0,"around":0,"rotation":0,"taper":0,"flip":false,"direction":null,"target":null,"tolerance":0.001}`.
Design and later phases: `docs/proposals/wrap-feature.md`. Phase 1 builds cylindrical faces only (the outside of a boss, the wall of a bore);
a plane is `wrapFaceUnsupported` (hint: use `extrude`), so are a cone, a sphere, a torus, free-form faces and `method: "project"` (not built yet).
All numbers take `"=expr"`.

| Field | Meaning |
|---|---|
| `sketch`, `profiles` | the sketch feature whose closed regions (text outlines, loops) are wrapped; `profiles` (optional) picks regions by the id of an outer boundary entity, a text entity id picks all its glyphs. Open curves are ignored |
| `face` | one cylindrical face name |
| `op`, `depth` | `add` (raise) or `cut` (engrave); height / depth along the face normals, mm, > 0 (`newBody` is `invalidValue`) |
| `method` | `auto` / `wrap` (the development of the cylinder); `project` is `wrapFaceUnsupported` for now |
| `alongAxis` | mm along the axis direction whose largest component is positive |
| `around` | degrees about the axis, along the reading direction (positive = to the reader's right) |
| `rotation` | degrees, counter-clockwise in the sketch, about the middle of the selected profiles (applied first) |
| `flip` | mirror along the circumference, about the middle of the selected profiles |
| `taper` | degrees, -45..45: positive widens the profile as it rises from the face; 0 = walls along the face normals |
| `target` | as `extrude` (default: the body that owns `face`) |
| `tolerance` | mm, default 0.001: bound of the fit of curved edges (this is not the boolean tolerance) |

Placement. The sketch is read in its plane's directions `e_z` (the axis projected into the plane) and `e_s = e_z x normal`, about the sketch
origin; the profile lands where the face is nearest the plane (a plane through the axis: the side its normal points to). Arc length on the
face is the sketch's length (widths are kept), and the lettering reads correctly seen from the side the face normal points to: from outside
for a boss, from inside for a bore. A sketch plane perpendicular to the axis is `wrapPlane`.

Result. Walls `<id>.S.<tag>` (`~k` numbers equal names), the cap that stays in the result (a cut's floor, an add's top) `<id>.C0`. Edges
parallel to the axis or round it are exact planar walls (`deviation` 0, untapered); every other edge is a ruled B-spline wall within
`tolerance`. `markers[] = [id, {profiles, turns, deviation, method:"wrap", surface:"cylinder"}]` (`turns`: widest profile extent / circumference).

Errors: `wrapNoInput {hint}` (no `sketch`, or no closed region), `missingSketch`, `nothingToCut`, `missingReference`, `wrapFaceUnsupported
{faceKind, hint}`, `wrapPlane {detail, hint}`, `wrapProfileTooWide {profile, extent, circumference, hint}` (a profile or the whole selection spans a
full turn), `wrapProfileOffFace {profile, at, hint}` (an outline sample off the trimmed face, or a rim / hole boundary inside the profile),
`wrapProfilesOverlap {profiles}`, `wrapDepthTooLarge {depth, max, hint}` (an add into a bore of depth >= radius; a cut or add that would reach
the axis), `wrapTaperTooLarge {profile, maxTaper, hint}`, `wrapToolInvalid {detail}`, `invalidValue {field, detail}`, and the boolean errors. On any
error the body is left as it was. Warnings: `wrapApproximated {maxDeviation, tolerance}` (a fit stopped at 400 points), `wrapCutThrough {profile,
wall}` (an engraving deeper than the wall: pierces, valid result).

Limits of phase 1: a very fine tapered outline (text with taper above a degree or so) can be refused with `wrapTaperTooLarge` or fail the boolean;
the offset is sampled, not trimmed. A circular wall longer than 0.4 turn is built in pieces (same faces, `~k` names).

### Wrap phase 2: open curves, `projectCurve` with `method: "wrap"`

`{"type":"projectCurve","id":"F5","sketch":"S2","faces":["F1.S.e1"],"method":"wrap","entities":["e0"],"alongAxis":0,"around":0,"rotation":0,"flip":false,"degree":3,"tolerance":0.001}`.
The same feature as today's `projectCurve` (same `curves[]` entry `[id,{pts,axis:false,t0:0,t1:1}]` and marker, so every consumer works: `sweep`
`path` / `guides`, `plane` mode `curve`, `editCurve`, `curve` of another `projectCurve`), with `method` `project` (default, unchanged) or `wrap`.
`wrap` lays the non-construction curves of the sketch (`entities[]` optional subset; open or closed; lines, arcs, circles, splines) on ONE cylindrical
face of `faces[]` by length along the surface (`theta = s / r`, `z = y`; the same map, offsets and sign rules as the solid `wrap`, so a curve and a wrap of
the same sketch coincide). A curve may run many turns (a 3-turn line is a helix). `alongAxis` mm, `around` degrees, `rotation` degrees about the middle of
the curves, `flip` as in `wrap`. `degree` / `tolerance` as `projectCurve`; `direction`, `curve`, `procedural: true` are not used with `wrap`
(`procedural` is `invalidValue`, `curve` without `sketch` is `wrapNoInput`). The marker is the `projectCurve` marker plus `turns` (span along the
circumference / circumference). Errors: `wrapFaceUnsupported {faceKind, hint}` (`faces` is not exactly one cylindrical face), `wrapNoInput`, `wrapPlane`,
`wrapProfileOffFace {profile, entity, at, hint}` (a sample of an entity is off the trimmed face: nothing is dropped), `wrapCurveTooLong {length,
maxControlPoints, deviation, tolerance, hint}` (the fit needs more than 400 control points), `projectCurveSeveral` (disjoint entities), `missingReference`
(face, or an `entities` id), `missingSketch`, `invalidValue`. Tests: `crates/ck-model/tests/wrap.rs` (open curves, helix, sweep, offsets, bore, refusals),
corpus cases `curve ...` in `tools/wrap_corpus.mjs`.

## Lettering: the sketch `text` entity, `textMetrics`, `textOutline`

Engraved / embossed text on parts. A sketch entity `{type:"text", string, font?:"gauge"|"engrave", height (cap height),
at:[x,y] | p:<point id>, anchor?:[h, v], angle?, spacing?, mirror?, polyline?, path?:<entity id>, pathOffset?, pathFlip?, arc?:{centre|c, radius, angleCentre?,
side?:"outside"|"inside"}}` is fixed geometry (no constraints; the anchor point `p` may be constrained) whose outlines
are closed profile loops (letters with holes and islands are regions with holes) for `extrude` add / cut and the other
profile consumers. Stateless requests `textMetrics {string, font?, height, spacing?}` (advance, ink box) and
`textOutline {<entity fields>}` (polylines for a preview) size and preview it; `inspect` of a sketch lists its `texts`.
Errors `textEmpty`, `textNothingToDraw`, `textFontNotLoaded`, `textFontMismatch`, `textBadHeight`, `textBadArc`, `textBadPath`, `textBadValue`;
warnings `textTooSmall`, `textMissingGlyph`, `textTruncated`, `textOverlap`, `textSpacingAdjusted`. Two OFL fonts (`gauge`,
`engrave`) are compiled in; any other TTF / OTF is registered for the session with `loadFont {name, data:<base64>, replace?}`
(reply `{name, hash, glyphs, supported:[blocks], coverage, warnings, ..}`; errors `fontNameConflict`, `fontReserved`,
`fontBadName`, `fontBadData`, `fontTooLarge`, `fontTooMany`), `unloadFont {name}`, `listFonts {}` and
`subsetFont {name, text}` (TTF bytes with just those glyphs). Fonts are keyed by name and file hash; the hash is part of the regen
cache key and an entity may pin it with `fontHash`.
Details, limits and checks: `docs/text.md`; corpus `tools/text_corpus.mjs`.

## `importSkp` orientation: `opts.up`

`{type:"importSkp", data, opts:{up?:"z"|"y"|"yFlip"}}` (additive; absent means `"z"`, the file's own Z-up axes, so existing callers are
unchanged). `"y"` maps (x, y, z) -> (x, z, -y) (SketchUp Z becomes our Y, right-handed, SketchUp's front faces +Z), `"yFlip"` maps
(x, y, z) -> (-x, -z, -y) (upside-down fix). Face names, areas, normals relative to the geometry and edge counts are unchanged. The
reply's `import` gains `up` (the applied value) and `upMatrix` (row-major 3x3, nine numbers). Any other `up` is an error reply.
Details in `docs/skp.md`.

## Sketch analysis: `sketchAnalyze`

Read-only structural analysis of one sketch, so an agent gets exact,
structured feedback instead of a bare `noClosedProfile`. The oracle kernel
has no equivalent query (searched: `strings` of `kernel.wasm` and the wasm2c
dump — no sketch-analysis or finding names near sketch code; the original
client derives "fully defined" itself with pin-and-solve probes), so the
finding names are ours.

```json
{"type":"sketchAnalyze","featureId":"F1"}
{"type":"sketchAnalyze","featureId":"F1","tolerance":0.05,"tiny":0.01}
{"type":"sketchAnalyze","part":<part json>,"featureId":"F1"}
```

Fields: `featureId` (the sketch feature's id, e.g. `F1`), `tolerance`
(near-coincident distance mm, default `0.01`; `<= 0` disables), `tiny`
(tiny-segment length mm, default `0.001`; `<= 0` disables). The sketch comes
from the tag's regenerated state, or — with `part` — from a private regen of
that part through the incremental regen cache (the `checkProfile` pattern,
and the way to analyse a document whose regen produced no body, e.g. one
failing `noClosedProfile`). With neither a body nor `part`: `null` (like the
other body queries). Errors: `sketchAnalyze: featureId must be a string`
(missing / not a string), `sketchAnalyze: sketch F9 not found`.

```json
-> {"tolerance":0.01,"tiny":0.001,
    "findings":[{"kind":"openEnd","entities":["e3"],"points":["p4","p5"],"at":[0,10],
                 "gap":0.02,"nearest":"e4"}, {"kind":"nearCoincident", ...}],
    "chains":[{"entities":["e1","e2","e3","e4"],"closed":false,"construction":false}],
    "profile":{"closedChains":0,
               "reason":{"kind":"openEnd","entities":["e4"],"points":["p5","p4"],"at":[0,10.02],
                         "gap":0.02,"nearest":"e3"}}}
```

Every finding carries `kind`, plus `entities` / `points` (the ids it names)
and `at` `[x, y]` (sketch coordinates) where a location makes sense:

| kind | fires when | extra fields |
|---|---|---|
| `openEnd` | an entity end touches nothing (its point carries one end) | `gap` = distance to the nearest other open end, `nearest` = that entity's id, `points` = `[own, other]`; without another open end only the own fields appear. The `profile.reason` carries the biggest gap; a tie resolves to the later finding |
| `nearCoincident` | two distinct points closer than `tolerance` with no `coincident` / `concentric` constraint between them (a `suppressed` one does not count) | `distance`, `at` = midpoint |
| `duplicate` | two entities of the same kind on the same referenced points (line ends in either order; circle = same centre + radius; arc = same centre + ends) | |
| `overlap` | two collinear lines whose interiors intersect (both ends of one within `tolerance` of the other's line) | |
| `zeroLength` | a curve of length / radius `<= 0` | |
| `tinySegment` | `0 < length < tiny` | `length`, `at` = midpoint |
| `branch` | more than two entity ends at one point | `degree`, `points: [point]` |
| `isolatedPoint` | a point no entity references (lettering anchors count) | |
| `splineTangent` | a spline whose `tangents` entries the regen refuses (`splineTangentBad` / `splineTangentCheck`) | |
| `selfIntersection` | two entities cross inside their interiors (circles / ellipses too; crossings within `tolerance` of a shared endpoint are touches) | |

`chains` are connected components over shared endpoint point ids (circles,
ellipses, closed splines and lettering are chains of their own), each
`{entities, closed, construction}`; `closed` = no dangling end,
`construction` = every entity of the chain is construction geometry.

`profile.closedChains` counts closed, non-construction chains — what a
profile can be built from. When it is 0, `profile.reason` says why: the
biggest `openEnd` finding (largest `gap`, with its location — so a
`noClosedProfile` error can point at it), `{"kind":"empty"}` when the sketch
has no curves, or `{"kind":"constructionOnly"}` when every closed chain is
construction geometry. When a closed chain exists there is no `reason`.

Fixtures (unit tests in `crates/ck-model/src/sketch/analyze.rs`): open square
with a 0.02 mm gap, duplicate line, overlapping collinear lines, tee
junction, zero-length line, self-crossing bow-tie, a clean square (no
findings).

## Sketch freedoms: `sketchFreedoms`

What the solver can still move in one sketch — per point, per radius and
per entity — from the null space of the Jacobian at the solution. The
build, convergence and rank are the regen `status` block's
(`opts.sketchStatus: true`), so `dof` is exactly its `dof`; a constraint
flagged `suppressed` (see `docs/sketch-status.md`) is outside the system
everywhere.

```json
{"type":"sketchFreedoms","featureId":"F1"}
{"type":"sketchFreedoms","part":<part json>,"featureId":"F1"}
```

```json
-> {"dof":1,"solved":true,
    "points":[{"id":"o","free":0},{"id":"p","free":1,"dir":[0,1]}],
    "radii":[{"id":"e1","free":false}],
    "entities":[{"id":"e1","kind":"circle","free":0}]}
```

* `points` (every sketch point, document order): `free` is the rank of the
  point's projected motions in the null space — `0` fixed or fully
  determined, `1` exactly `dir` (unit sketch direction, sign-normalised:
  the larger component positive, ties to x), `2` any direction in the
  plane. A pinned point of a rigid body reports `free: 0`; a point moving
  only along one line of a wider null space reports `1`.
* `radii` (circles, ellipses, arcs): `free` when some null-space motion
  changes the radius — circles/ellipses through their `r` unknown (an
  `ext`/`from` driven radius has no unknown and is never free), arcs
  through `dr = u·(motion of p1 - motion of c)` at the solved coordinates
  (arcs carry no radius unknown).
* `entities` (every entity, document order): `free` = the sum of the
  referenced points' `free` plus 1 for its own free radius — a free circle
  counts 3 (centre 2 + radius 1); a point shared by two lines counts in
  both.
* `dof` = unknowns - rank; `solved` as in `status`. If the system cannot
  be built every non-fixed point counts 2, no radius is free and `solved`
  is false (the `status` fallback).

Errors carry the `sketchFreedoms:` prefix with the `sketchAnalyze` texts;
null without a body or `part` behaves like `sketchAnalyze`.

Fixtures (unit tests in `crates/ck-model/src/sketch/analyze.rs`): a free
point (2), a horizontal line pinned at one end (the free end moves in x),
a fully defined rectangle (0), a corner-pinned rectangle (width and
height modes), a circle (centre 2 + radius) against the same circle with
a radius constraint (radius not free), a point on a radius-constrained
circle (tangent direction), an arc whose centre and end are fixed
(radius not free), and an unbuildable sketch (fallback).

## Part document version (`partVersionNewer`)

A part document carries `version` (the file format's version; the kernel's own is `PART_VERSION` in
`crates/ck-model/src/lib.rs`, the same number as `PART_VERSION` in the kit's
`apps/cad/src/partVersion.ts`). The kernel reads a file with any `version` — like the format name, which
has been `ck-part` since it was `ck-part` — and a document whose `version` is higher than the
kernel's still regenerates. The regen reply then carries one additive field, next to `errors` / `body`:

```json
"partVersionNewer": {"file": 2, "kernel": 1}
```

`file` is the document's `version`, `kernel` the one this build knows. The field is absent for every
document this kernel knows, so existing replies stay byte identical (the wire gate pins them). A missing
or non-numeric `version` counts as `PART_VERSION`.

Wasm: `crates/ck-wasm/tests/part_version.rs`.

## DFM queries: `dfmMinWall`, `dfmMinInternalRadius`, `dfmPocketRatio`, `dfmOverhang`, `dfmConstantSection`

Read-only design-for-manufacture feedback on the tag's body (`tag`, like the other body queries; no body: `null`).
Unlike `checkProfile` (which runs a bundle of rules with defaults) each request takes the limit as a required
argument, answers one rule, and returns the measured value, where it is (stable face names, an edge key where an
edge is the thing, and a point `[x, y, z]`) and which rule was broken. Replies are deterministic (no timings) and
numbers are rounded to 1e-6. The oracle kernel has no equivalent, so these requests are not in `tools/cases.mjs`
(byte-diffed against the original); their wire cases are `tools/dfm_check.mjs` (a `--checks dfm` step of
`tools/remote_build.sh`) and `crates/ck-wasm/tests/dfm.rs`.

Common reply fields: `rule` `{id, <limit>, unit, description}`, `supported` (`true`), `pass`, and a `violations`
list whose entries each repeat `rule` (the id), the measured value and the `limit`. Bad arguments are errors with
the request name prefix (`dfmMinWall: threshold must be a positive number`).

**Structured refusals.** A body the query cannot judge is not guessed at:

```json
-> {"rule":{"id":"pocketRatio"},"supported":false,"pass":null,
    "refusal":{"code":"nonAnalyticFaces","reason":"...","faces":["L.S.e1","L.S.e1~1"]}}
```

| code | when | requests |
|---|---|---|
| `emptyBody` | the body has no faces | all |
| `nonAnalyticFaces` | a face is B-spline, screw or offset (or an extrusion / revolution of a spline profile): lofts, free-form and most imported bodies; `faces` lists them | `dfmMinInternalRadius`, `dfmPocketRatio`, `dfmConstantSection` (they classify faces by exact surface kind) |
| `tessellationFailed` | some faces could not be meshed (`faces`) | `dfmOverhang`, `dfmConstantSection` (they read the display mesh) |

`dfmMinWall` is ray based and `dfmOverhang` mesh based, so both still answer on free-form bodies.

### `dfmMinWall`

```json
{"type":"dfmMinWall","tag":"t","threshold":1.2}
{"type":"dfmMinWall","tag":"t","threshold":1.2,"opts":{"samples":20000}}
```

The `thickness` query (inward ray from surface samples to the opposite wall, default 6000 samples) against
`threshold` (mm, `> 0`).

```json
-> {"rule":{"id":"minWall","min":1.2,"unit":"mm","description":"..."},"supported":true,"pass":false,"threshold":1.2,
    "minimum":{"thickness":0.8,"faces":["F2.S.e1","F3.S.e1"],"point":[0,10,-5],"farPoint":[0.8,10,-5]},
    "violations":[{"rule":"minWall","thickness":0.8,"limit":1.2,"faces":["F2.S.e1","F3.S.e1"],"point":[...],"farPoint":[...]}],
    "samples":6000,"truncated":false}
```

`violations` has one entry per distinct thin region (clustered like `thickness`, thinnest first, at most 200),
`faces` = the face the ray starts on and the face it exits through. `minimum` is `null` when no ray found an exit.
Sampled: the value is exact for parallel plane pairs and a hair above the true minimum where the minimum is a
single line (a hole next to an edge); a sliver thinner than the sample spacing can be missed. `truncated` is the
`thickness` time budget flag.

### `dfmMinInternalRadius`

```json
{"type":"dfmMinInternalRadius","tag":"t","toolRadius":3}
{"type":"dfmMinInternalRadius","tag":"t","toolRadius":3,"direction":[0,1,0]}
```

Concave corners whose axis is parallel (within 5 degrees) to `direction` (the tool axis, default `[0,0,1]`):
concave cylinders give their exact radius (`kind:"fillet"`), sharp concave straight edges radius 0
(`kind:"sharp"`, with the edge key). Full cylinders (drilled holes) are not corners; floor edges are not parallel
to the tool axis and are not reported.

```json
-> {"rule":{"id":"minInternalRadius","toolRadius":3,"unit":"mm","description":"..."},"supported":true,"pass":false,
    "toolRadius":3,"direction":[0,1,0],
    "minimum":{"rule":"minInternalRadius","radius":2,"limit":3,"kind":"fillet","faces":["F5.B0"],"point":[10,14,-15]},
    "corners":[...all, ascending radius, at most 200...],"violations":[...radius < toolRadius...]}
```

`minimum` is `null` (and `pass` true) when the body has no such corner.

### `dfmPocketRatio`

```json
{"type":"dfmPocketRatio","tag":"t","maxRatio":4}
```

A pocket is a planar floor whose every boundary edge is a concave corner (or a tangent concave fillet): closed
pockets and flat-bottomed blind holes, including the inside of a shelled box. `depth` = height of the wall faces
above the floor along the floor normal, `width` = the floor outline's narrowest caliper width (a single circle
edge: its diameter; straight outlines use the exact vertices), `ratio = depth / width`. Open slots (a floor with a
convex edge), steps, through holes and cone- or free-form-bottomed holes are not pockets.

```json
-> {"rule":{"id":"pocketRatio","maxRatio":4,"unit":"","description":"..."},"supported":true,"pass":false,"maxRatio":4,
    "maximum":{<the first pocket>},
    "pockets":[{"rule":"pocketRatio","floor":"F4.C0","walls":["F4.S.e1","..."],"faces":["F4.C0","..."],
                "depth":12,"width":10,"ratio":1.2,"limit":4,"fails":false,"point":[20,8,-20]}],
    "violations":[...pockets with ratio > maxRatio...]}
```

`pockets` is sorted by ratio, deepest first; `point` is on the floor. `maximum` is `null` with no pocket.

### `dfmOverhang`

```json
{"type":"dfmOverhang","tag":"t","direction":[0,1,0],"angle":45}
{"type":"dfmOverhang","tag":"t","direction":[0,1,0],"angle":45,"minArea":1}
```

`direction` is the build direction (up), `angle` degrees in `[0, 90]` measured from vertical like the `overhang`
profile rule (0 = wall, 90 = flat ceiling): a downward-facing surface is flagged when its angle exceeds `angle`.
Triangles lying on the build plate (the lowest height) are ignored. `minArea` (default 0) drops faces with less
overhanging area.

```json
-> {"rule":{"id":"overhang","angle":45,"unit":"deg","description":"..."},"supported":true,"pass":false,
    "direction":[0,0,-1],"angle":45,
    "faces":[{"rule":"overhang","face":"F2.S.e6","faces":["F2.S.e6"],"overhangAngle":90,"limit":45,
              "overhangArea":100,"faceArea":100,"supportVolume":500,"point":[5,5,-5]}],
    "overhangArea":200,"supportVolume":1000,"supportVolumeMethod":"..."}
```

`faces` by overhanging area, largest first; `overhangAngle` is the worst triangle of the face, `point` the centre of its
largest overhanging triangle. `supportVolume` is rough: the sum over overhanging triangles of projected area times the
height down to the first surface below (a ray) or the build plate; whatever is below counts as support contact.

### `dfmConstantSection`

```json
{"type":"dfmConstantSection","tag":"t","axis":[0,1,0]}
```

Is the body a constant extrusion along `axis`? True when every face is a side wall parallel to the axis (a plane,
cylinder or extrusion surface along it) or a plane cap perpendicular to it at the two ends, so a through hole along
the axis keeps it constant. Otherwise the first station along the axis where the section changes: the lowest
interior cap (a step ledge, a blind pocket floor) or the lowest point of a face that is not parallel to the axis
(taper, cone, a hole across the axis). Edge-bounded extremes of lines and circles are exact; interior extremes of
curved faces are the mesh's.

```json
-> {"rule":{"id":"constantSection","unit":"","description":"..."},"supported":true,"axis":[0,0,1],
    "start":-10,"end":0,"length":10,"pass":false,"constant":false,
    "station":{"position":-5,"offset":5,"faces":["F2.S.e4"],"point":[30,5,-5],
               "sectionAreaBefore":200,"sectionAreaAfter":400}}
-> {...,"pass":true,"constant":true,"station":null,"sectionArea":776.0,"loops":2}
```

`position` is the coordinate along the axis, `offset` the distance from the body's start (`start`); the section areas
are the `section` query's at the middle of the span before and after the station (omitted when the station is the
start or the end).

Fixtures (`crates/ck-wasm/tests/dfm.rs`, `tools/dfm_check.mjs`): plate with a through hole (wall 6 hole-to-edge, hole
is not a corner, constant along its axis, first station 26 across it), stepped block (wall 5, a step is not a pocket,
ledge station 5 in, areas 200 / 400), L bracket (wall 3, sharp inside corner at the right point), pocketed block
(ratio 12/10, with 2 mm corner fillets: radius 2), T section (two 100 mm2 wing undersides, support volume 1000),
plain box (constant along every edge axis, not along a diagonal), thin-walled shell (0.8 wall fails 1.2; inside is a
19.2 / 28.4 pocket), a spline loft (refused as `nonAnalyticFaces`).

## Export mesh: `exportMesh`

`{"type":"exportMesh","tag":"main","quality":"coarse","chord_mm":0.05}` meshes the tag's current body at the tolerance an export asks for, without touching the display mesh the regen reply carries. Both options are optional; with neither the mesh is the viewer's.

- `quality`: `coarse` (chord ten times the viewer's, angle 0.6 rad), `normal` (the viewer's, the default) or `fine` (a quarter of the chord, angle 0.15 rad). The viewer's chord is the regen chord, 4e-4 of the body's box diagonal (never below 1e-3 mm), so a preset follows the size of the part.
- `chord_mm`: an absolute chord height in millimetres (the most a facet may sit off the true surface). It replaces the preset's chord and keeps its angle. A value of 0 or below, or not a number, is refused (`exportMesh: chord_mm must be a positive number of millimetres`); one below a millionth of the box diagonal is raised to that and the reply says `chordRaised: true`. An unknown `quality` is refused with the three names.
- Reply: `{chord, angle, chordRaised, triangles, faces, faceBody, failed, positions, triFace, triBody}` (`faceBody` / `triBody`: body index of each face / triangle, see "Body identity"). `positions` is a float32 buffer of 9 numbers per triangle, `triFace` an int32 buffer with the index into `faces` (the face ids, in body order) of each triangle; `failed` lists the ids of faces that could not be meshed (they are missing from the mesh). No normals are sent. Null when the tag's state holds no body; a tag the session does not hold is an error, as for every query.

## Mesh to solid: `meshToSolid`

`{"type":"meshToSolid","tag":"m","name":"part","positions":[x,y,z,...],"indices":[a,b,c,...],"opts":{...}}` turns a triangle mesh
(STL / OBJ / the kit's imported mesh record) into a valid solid in the tag, like an import: planar faces where triangles are
coplanar, one cylinder, cone or sphere face where a smooth region of facets fits one, facets elsewhere (crate `ck-mesh`).

- Input: `positions` (numbers, x y z per vertex) or `positionsF32` / `positionsF64` (base64 of a little-endian Float32Array /
  Float64Array); `indices` (numbers) or `indicesU32` (base64 Uint32Array), three per triangle; without indices every three
  vertices are a triangle (a soup). Model units are millimetres.
- `opts`: `weldTol` (mm, default 1e-6 of the bounding-box diagonal), `planeTol` (mm, largest distance of a merged triangle's
  corner from its face's plane, default 1e-5 of the diagonal), `angleTolDeg` (largest angle between a merged triangle and its
  face, default 0.05), `maxTriangles` (default 200000), `maxFaces` (faces of the result, default 50000), `analytic` (refit
  cylinders / cones / spheres, default true), `tol` (chord sag a facet may have from a fitted surface, default 0.5 % of the
  diagonal), `fitTol` (largest distance of a facet corner from a fitted surface, default 2e-5 of the diagonal), `deviation`
  (measure the result against the mesh, default true), `close` (see below; off by default). Noisy meshes (scans) need
  `planeTol`, `angleTolDeg` and `fitTol` above their noise.
- `opts.close`: `true` or `{tolerance, fill, maxHoleEdges, maxHoleArea, planarTol}` closes an open mesh before the watertight
  check, and says so in the reply. `tolerance` (mm, default 1e-4 of the diagonal): vertices on open edges closer than this,
  sharing no triangle, are merged, and a boundary vertex that close to an open edge splits it (cracks, T-junctions). `fill`
  (default true): the remaining holes are filled when they have at most `maxHoleEdges` edges (default 500) and an area of at
  most `maxHoleArea` (default 0.25) of the mesh's surface: planar loops (within `planarTol` = 1e-3 of the loop diameter of
  their plane) by a planar cap, other loops by the minimum-area triangulation (up to 50 edges) or ear clipping in the best-fit
  plane. Fill triangles run opposite to their neighbours. Without `close` an open mesh is refused as before.
- Reply: regen-shaped (`body`, `errors`) plus `import`: `{format:"mesh", name, triangles, vertices, weldedVertices, diagonal,
  weldTol, planeTol, angleTolDeg, collapsed, duplicates, slivers, flipped, insideOut, components, lumps, voids, planarFaces,
  faces, faceTypes:{plane, cylinder, cone, sphere}, volume:{mesh, body, relative}, issues, healFixes, analytic:{applied,
  reason?, planes, cylinders, cones, spheres, faceted, tol, fitTol, rounds, fitted:[{kind, face, triangles, origin, axis?,
  radius | halfAngle, maxResidual, rmsResidual}], declined:[{reason, detail}]}, deviation:{max, rms, meshToBody, bodyToMesh,
  samples, chord, at}, closing}`. `closing` (only with `opts.close`): `{tol, openEdges, mergedVertices, droppedTriangles,
  stitched, reoriented, filledHoles, filledTriangles, filledArea, holes:[{edges, area, planar, maxPlaneDev, triangles, method:
  "ear"|"minArea"|"earProjected", at}]}`. `volume.relative` compares the result with the mesh: 0 for a faceted result, the chord error of the
  tessellation (the mesh is inscribed) where faces were refit.
- Refusals (`errors: [["import", {code, params:{message, hint, ...}}]]`, `body: null`, the tag keeps its state):
  `meshNotWatertight {openEdges, openLoops, positions}` (midpoints of the first 20 open edges), `meshNonManifold
  {nonManifoldEdges, openEdges, positions}` or `{reason:"nonOrientable", positions}`, `meshDegenerate` (no volume, too few
  triangles, a component of zero volume or only zero-area triangles), `meshTooLarge {triangles, limit}` or `{triangles, faces,
  limit}` (its hint names `opts.decimate`), `meshBadInput` (not a multiple of 3, index out of range, NaN, coordinates beyond 1e12, bad base64). With
  `opts.close`, what cannot be closed: `meshHoleTooLarge {reason:"edges"|"area", failedHoles, holes, positions}`,
  `meshHoleSelfIntersects {reason:"loopCrossesItself"|"fillIntersectsItself"|"fillIntersectsFill"|"fillIntersectsMesh"|
  "noTriangulation", ...}`, `meshGapAmbiguous {reason:"weldNonManifold"|"pinchedLoop"|"brokenLoop", positions}` (each with
  `message` and `hint`; `holes` lists `{code, reason, edges, area, at}` of every failing hole).
- `opts.maxSeconds` (alias `refitSeconds`; default 3, 0 = unlimited): the work budget of the analytic refit's seed loop, counted in work units
  (`UNITS_PER_SECOND` = 1.5e7 points evaluated against a surface or facets tested per second of a native machine, so it holds on
  a host without a clock) and, where the host has a clock, also as a time limit. When it runs out the loop stops: what is fitted
  stays, the rest stays faceted, and `import.analytic` says `budgetExhausted: true`, `fittedFraction` (triangles in fitted faces /
  triangles) and `workUnits`. A scan-like free-form mesh of 50000 triangles used to spend 10 to 40 s there; it now spends about
  the budget. `import.stagesMs` (only where the host has a clock): `{weld, close?, orient, regions, faces, refit, validate,
  deviation}` in ms.
- `opts.dryRun: true` (preview for the closing dialog): the conversion stops after the closing stage and the watertight check,
  builds nothing and leaves the tag alone. Reply: `{dryRun:true, errors, import}` with no `body`; `import` is `{format, name,
  dryRun:true, triangles, vertices, weldedVertices, diagonal, weldTol, collapsed, duplicates, closing}` where each entry of
  `closing.holes` also has `fill:{positions:[x,y,z,..], indices:[a,b,c,..]}`, the triangles `opts.close` would invent for that hole
  (corners listed once per hole, the winding is the fill's). A mesh the conversion would refuse comes back with the same refusal.
  The normal report never carries `fill`.
- Time budget: between its stages (weld, close, orient, merge, refit, validate, deviation) the conversion polls the regen's time
  budget (`ck_core::budget`, `opts.featureTimeMs` / `regenTimeMs`) and stops with `meshBudgetExceeded`, which the regen driver
  turns into `featureBudgetExceeded` / `regenBudgetExceeded`. The wire request has no clock, so it is never cut short. The app's
  Cancel kills and restarts the worker (a running wasm call cannot be interrupted); see book/src/io/mesh-to-solid.md, "Cancelling".
- As a feature: `meshToSolid` keeps the mesh in the part and converts on every regen (book/src/io/mesh-to-solid.md, "As a feature").
- Repairs, reported, never silent: welding, collapsed and duplicate triangles dropped (an opposite pair, a wall between two
  glued solids, both), zero-height triangles merged into a neighbour, triangles flipped to agree with their component, inside-out
  components turned, voids (a component inside another) turned inward. Holes are filled only with `opts.close`, and then reported.
- Not converted (kept as facets, valid): tori, free-form surfaces, sphere patches bounded by circles on different axes (a
  rounded box corner), cylinders cut by oblique planes (ellipses), crossing cylinders; a region whose boundary to its neighbours
  is not an exact circle or line stays faceted together with what depends on it.

### Decimation of scans: `meshDecimate` and `opts.decimate`

A scan of a free-form object (noise, no flat panels) keeps one face per triangle, so a 120k-triangle scan is refused as
`meshTooLarge` (`maxFaces`, default 50000). Quadric edge-collapse decimation within a deviation tolerance (crate `ck-mesh`,
`decimate`) is the way out, either as a separate request or as a first step of `meshToSolid`.

`{"type":"meshDecimate","positions":[..] | "positionsF32"|"positionsF64":"<base64>","indices":[..]? | "indicesU32":"<base64>"?,
"opts":{"tol":0.05,"targetTriangles":15000,"keepAngleDeg":30,"weldTol":1e-4}}`. Stateless (no `tag`, nothing is stored).
Input as `meshToSolid`. The mesh is welded (`weldTol`, default 1e-6 of the diagonal; collapsed and duplicate triangles are
dropped) and must be manifold; it need not be closed or consistently wound.

- `opts.tol` (mm, required, > 0): the largest distance of the result from the input surface. Hard bound, see below.
- `opts.targetTriangles` (default: as far as `tol` allows): stop at this many triangles (at least 4).
- `opts.keepAngleDeg` (default none): edges whose two faces meet at more than this angle stay creases: a vertex on a crease only
  moves along it and a vertex where creases end or branch does not move, so a box-like part keeps its edges and corners.
- Open meshes are decimated as they are: boundary edges are feature lines like creases (kept, simplified along themselves
  within `tol`), the reply says `watertight:false` and `boundaryEdges`.
- Reply: `{triangles, vertices, inputTriangles, inputVertices, collapses, tol, internalTol, attempts, stoppedBy:"target"|
  "tolerance"|"verification", watertight, boundaryEdges, creaseEdges, refused:{topology, flip, deviation, clearance},
  deviation:{max, rms, samples, inputToResult, resultToInput}, selfIntersections, inputSelfIntersections?, errors:[],
  positions, indices}`. `positions` is a Float32 buffer (3 per vertex, `$buf` as in `exportMesh`), `indices` a Uint32 buffer
  (3 per triangle); orientation of the input is kept. Refusals: `errors: [["import", {code, params:{message, hint, ..}}]]`,
  `meshBadInput` (no or bad `tol`, bad arrays), `meshNonManifold {nonManifoldEdges, positions}` (an edge of more than two
  triangles), `meshDegenerate`; no other fields then.
- `opts.decimate` of `meshToSolid`: `{tol, targetTriangles?, keepAngleDeg?}` runs the same decimation right after the weld;
  `import.decimation` of the reply is the report above (without the buffers). With `opts.decimate` the input may exceed
  `maxTriangles` (the limit then applies to the decimated mesh). `meshTooLarge` hints name `opts.decimate` / `meshDecimate`.
  With `opts.close` the decimation comes first, the closing after it.

Guarantees. (1) Topology: collapses obey the link condition and are refused when they leave a tetrahedron or a lone triangle,
turn a face over (normal dot below 0.05) or make a sliver, so a manifold input stays manifold with the same winding; the
result's edges are re-counted. (2) Deviation: every original vertex is tracked to the vertex it was merged into and a collapse
is accepted only when all original vertices of the vertices it touches stay within `internalTol` (0.85 x `tol`) of the new
triangles; the finished mesh is then measured independently both ways (original vertices and triangle centroids to the result
by BVH, and the result's to the original): `deviation.max` is that measurement and is at most `tol`; when it is not, the run
is repeated with a tighter `internalTol` (up to 5 runs), and when none fits the input is returned unchanged
(`stoppedBy:"verification"`). The positions of the reply are f32 (about 1e-7 relative rounding on top). (3) Sheets: a scan has
places where two layers of the surface are a hair apart (a tyre and its wheel arch); a collapse that would bring the new
triangles closer than 0.8 x min(their current distance, `tol`) to a triangle that does not touch the collapse is refused
(`refused.clearance`), and a result with crossing triangles that the input did not have is rejected like a deviation overshoot
(`selfIntersections`). Deterministic: the same input gives the same bits.

## Acceptance

- A scripted agent session (no human) builds the benchmark parts in
  `tools/bench` from text descriptions with a success rate that is reported by
  family.
- Every tool call returns within a bounded time on the benchmark set.
- The protocol lint passes for the server layer.
- Edit atomicity: a failing batch leaves the document unchanged.

## Fillet and chamfer: a blend larger than the face beside its edge

A round or chamfer whose size is larger than the face it rolls onto now builds when at least one of its two contacts stays on its face (before, it was refused with `blendOverflow`). The body is built as if the face continued, and what the blend takes beyond the face is cut from the body. The regen result carries a warning `blendRanOffFace {detail, faces}` (wire `warnings`, `[featureId, {code, params}]`), where `faces` lists the face ids the blend ran off. When both contacts run off their faces the feature is still refused with `blendOverflow`.

## Fillet and chamfer: partial edges and corner setback

Wire fields of `fillet` and `chamfer` (numbers or `=expression`, mm; absent or 0 = off):

- `startOffset`, `endOffset` (fillet and chamfer): the blend runs along only part of each picked edge. `startOffset` is the distance from the end of the edge NEARER the pick point `at`, `endOffset` from the other end (the convention of `radii: [near, far]`; a pick near the middle of the edge is ambiguous, so pick near the end you mean). They are per feature, applying to every edge of `edges`; to blend different edges differently use two features. The blend ends in a flat cut square to the edge. Circular edges are offset along the arc (a closed ring has its seam as the start).
- `setback` (fillet only): the distance along each edge from a vertex where exactly three selected edges meet between planes to the corner patch `V<k>`. Absent or 0: automatic (the rolling-ball sphere for equal rounds). The natural setback of equal rounds on a right-angle corner is the radius; a smaller request is raised to it, a larger one builds the G1 setback patch (three B-spline faces `V<k>`, `V<k>b`, `V<k>c`, tangent to the rounds and the faces; the rounds stop at the setback; docs/blend-vertex-g1.md), with the earlier six-sided harmonic patch as the fallback. Unequal radii get that G1 patch at an automatic setback even without `setback` (before: a mitre and `cornerNotTangent`, still the fallback when the patch cannot be made). The upper limit is 0.45 of the shortest of the three edges.

Errors, all `invalidValue {field, detail, hint}` (`field` is `startOffset`, `endOffset` or `setback`): negative or non-finite value; `startOffset` + `endOffset` not below the edge length (adds `length`, the edge length in mm; `field` is `startOffset` when that alone uses the edge up, else `endOffset`); offsets together with `propagate: true`. `blendUnsupported {detail, hint}`: offsets on a free-form edge. A setback that cannot be built at a vertex is the underlying blend error (`blendTooLarge`, `blendUnsupported`) with the vertex in `detail`.

Warnings (`[featureId, {code, params}]`): `blendSetbackAdjusted {requested, applied, min, max, detail}` (the setback was outside the range these radii and edges allow; `applied` was used), `blendSetbackUnused {requested, detail}` (no vertex of the selection took a setback patch). `blendRanOffFace` is unchanged and still applies to a partial blend larger than the face beside it. Faces: `B<k>` per edge, `V<k>` per corner patch (`V<k>`, `V<k>b`, `V<k>c` for a G1 setback patch).

Checks: `crates/ck-model/tests/blend_setback.rs` (closed-form volumes: partial round 8000 - 25 (4 - pi) = 7978.5398, partial chamfer 8000 - 20 x 2 = 7960, the sphere corner), `tools/blend_corpus.mjs` section 11, `docs/blend-corpus.md`.
