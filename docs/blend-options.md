# blendOptions: which Fillet / Chamfer options the picked edges take

A cheap read-only query (no blend is built) that tells the Fillet / Chamfer panel, for the edges picked, which options the kernel
builds today and, for the others, a one-sentence reason to show next to the greyed option. The `fillet` feature reads the same
table, so a combination the table refuses is refused at once with the same sentence instead of after a build.

Source of the table: `crates/ck-model/src/features/blend_options.rs` (`unsupported`). The test
`crates/ck-model/tests/blend_options.rs` checks it against real builds (`table_agrees_with_real_builds`).

## Request

```json
{ "type": "blendOptions", "tag": "main", "kind": "fillet",
  "picks": [ { "faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 30] } ] }
```

`picks` is the pick format of the `fillet` / `chamfer` features (`edges`). `kind` is optional: `"fillet"` answers the `fillet` group
only, `"chamfer"` the `chamfer` group only, omitted both. A pick that names no edge is an error reply. No body: `null`.

## Reply

```json
{ "edgeKinds": { "straight": 4, "circle": 0, "ellipse": 0, "spline": 0, "other": 0 },
  "adjacent": true,
  "closedSmoothRing": false,
  "fillet": {
    "circular":       { "ok": true },
    "conic":          { "ok": false, "reason": "Conic needs a single edge or edges that are not next to each other." },
    "chordal":        { "ok": true },
    "curvature":      { "ok": false, "reason": "Curvature continuous needs a single edge or edges that are not next to each other." },
    "variableRadius": { "ok": true },
    "fullRound":      { "ok": false, "reason": "Full round needs two straight edges on opposite sides of one flat face." },
    "cornerStyle":    { "ok": false, "reason": "Corner style applies only to the top or bottom edges of a profile with curved and straight sides; at other corners the fillets already meet in a rounded ball or a crease." } },
  "chamfer": {
    "equal":     { "ok": true },
    "distances": { "ok": true },
    "angle":     { "ok": true },
    "variable":  { "ok": true } } }
```

`edgeKinds` counts the edges after a straight pick's collinear run is added (as the features do); a circle includes a curve that lies
on one circle. `adjacent`: two picked edges share a vertex. `closedSmoothRing`: the picks close a smooth ring of free-form edges
(the rim of a closed spline). When `fullRound.ok` is true it also carries `side1`, `center`, `side2`: the face names to give the
`fillet` feature (`filletType: "fullRound"`).

`ok: true` means no known structural reason against the option. It does not promise a build: a size that is too large, a corner the
builders do not patch, or sizes at adjacent edges that disagree (variable) are still refused by the build, with their own error.

## The table

| Option (reply key) | Feature fields | Refused when | Reason shown |
|---|---|---|---|
| fillet.circular | `radius` | never | |
| fillet.conic | `profile: "conic"`, `rho` | a spline edge; or two picked edges share a vertex | Not available on spline edges yet. / Conic needs a single edge or edges that are not next to each other. |
| fillet.chordal | `profile: "chord"` | a spline edge | Not available on spline edges yet. |
| fillet.curvature (G2) | `profile: "curvature"`, `shape` | a spline edge; or two picked edges share a vertex | Not available on spline edges yet. / Curvature continuous needs a single edge or edges that are not next to each other. |
| fillet.variableRadius | `filletType: "variable"`, `radii` | any edge that is not straight between two flat faces | Variable radius is not available on spline edges yet. / Variable radius is not available on elliptical or free-form edges yet. / Variable radius needs straight edges between two flat faces. |
| fillet.fullRound | `filletType: "fullRound"`, `side1`, `center`, `side2` | the picks are not exactly two straight edges that share one flat face, each also on one other flat face (the two differ) | Full round needs two straight edges on opposite sides of one flat face. |
| fillet.cornerStyle (a setting, not a profile) | `cornerStyle: "smooth"` | a pick that is not an edge of the rim of an extruded free-form profile, or a rim that is a closed smooth ring (no corner) | Corner style applies only to the top or bottom edges of a profile with curved and straight sides; at other corners the fillets already meet in a rounded ball or a crease. |
| chamfer.equal | `chamferType: "equal"`, `distance` | never | |
| chamfer.distances | `chamferType: "distances"`, `distance`, `distance2` | an edge that is neither straight nor a circle, unless every pick is an edge of the rim of an extruded free-form profile (built in place; not together with that profile's vertical edges) | Not available on spline edges yet. / Not available on elliptical or free-form edges yet. |
| chamfer.angle | `chamferType: "angle"`, `distance`, `angle` | as distances | as distances |
| chamfer.variable | `chamferType: "variable"`, `startDistance`, `endDistance` | as fillet.variableRadius | the same sentences with "Variable chamfer" in place of "Variable radius" |

Known gaps that make the table "conservative" (open in the table, refused by the build): variable sizes whose ends disagree at a
shared vertex (`variableRadiusMismatch`); distances / angle chamfers of picks whose two faces come in different orders (name the
first face with `face`, or pick in a consistent order); the equal chamfer and circular round of a free-form edge that is not the rim of
an extruded profile.

## How the UI uses it

1. When the selection changes (or the panel opens), send `blendOptions` with the picks in the order the feature will get them.
2. Grey out each option whose `ok` is false and show its `reason` as the tooltip or hint line. If the chosen option turns unavailable,
   fall back to `circular` (fillet) or `equal` (chamfer).
3. Mapping to the panel: Fillet type *Constant radius* uses `circular` / `conic` / `chordal` / `curvature` as the profile
   (`profile: circular | conic | chord | curvature`); *Variable radius* is `variableRadius`; *Full round* is `fullRound`
   (use its `side1` / `center` / `side2`). The *Sharp corners* setting (Crease / Smooth, `cornerStyle`) is greyed when `fillet.cornerStyle.ok` is false: a `fillet` asked for `"smooth"` there builds the mitre's body and warns `cornerStyleIgnored`. Chamfer types *Equal distance* / *Two distances* / *Distance and angle* / *Variable* are
   `equal` / `distances` / `angle` / `variable`.
4. The query is cheap (edge classification only), so it can run on every pick change. It does not give a largest size: that still
   comes from a refused build (`maxSize` in the error).

A feature that asks for an option the table refuses answers `blendUnsupported` with the reason as `detail` (conic, chordal and
curvature profiles, and a variable radius), fast.
