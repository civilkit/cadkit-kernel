# features/

One module per feature family (file layout = rs_paths.txt). Each module
implements: payload parsing (ck-json), validation with the EXACT error
strings from kernel.strings, and dispatch to ck-ops/ck-topo.

## Payload field table (confirmed from .ckpart samples + app.pretty.js)

| type | fields |
|---|---|
| sketch | plane, points[{id,x,y,fixed}], entities[{type:id,...}], constraints[{type,refs,value,offset}], seq, visible |
| extrude | op(add/cut), sketch, end(blind/through/throughBoth/upToNext/mid), depth(expr), flip, draft(expr), draftOut, twist(expr, deg), twistCentre([x,y]; also the point endScale scales about), endScale(expr, 1 = none: the profile scales linearly to this factor at the far end), regions([entity ids], optional), regionAt([[x,y],..] in the sketch plane, optional: also picks the region or fill that has each point inside, for one no entity id picks alone; `extrudeRegionNone` {regionAt} when a point is in none) |
| revolve | op, sketch, axis, end, angle(expr), flip, regions([entity ids], optional), regionAt (as for extrude); a profile line almost perpendicular to the axis over so long a radius that its cone would be off by more than the validator allows there is refused: `revolveDegenerate` {segment, detail, hint}; regions on both sides of the axis whose swept rings overlap (same radii and heights) are refused: `revolveSidesOverlap` {regions, hint} |
| sphere | op(add/cut/newBody/intersect), center([x,y,z], exprs), radius(expr, above 0), body; no sketch: the revolve of a half disc about +Y through the centre, one face `<id>.S.e1` (a true sphere); `extrude.rs exec_sphere` |
| sweep | op, sketch, path ({kind: curve or sketch, id}; a `sketch` id may name a `sketch3d` holding one `spline` (tangent-constrained end lines allowed) or a connected chain of `line` / `arc` entities in space (a 3D arc is the shorter arc about `c`; the multi-piece body must match the Pappus volume of its pieces, a path that runs into itself is refused); a chain's joints are tangent or a corner between two lines, and a composite's pieces may be as far apart as the composite's `gapTolerance`), twist (deg), (+guides, guideMode, surface: not reconstructed) |
| loft | op, sketches[], surface, guides[{sketch, influence next only}], centreLine ({sketch}: a planar open chain the loft follows, a moving frame carries the sections (ck-ops `loft/centre.rs`); a straight one is a no-op; errors loftCentreLineInvalid / Kink / Reach / Tight / Apex / Guides, each with detail + hint), startNormal / endNormal (tension; `true` = 1), connectors[null\|fraction]; startTangent / *Continuity -> `loftTangentEdges` (sketch profiles); regions with inner loops loft HOLLOW (outer loft minus the per-hole lofts, holes matched by centroid, a point section is the apex of each hole loft, inner-loop counts must agree else loftProfile {detail, hint}) |
| fillet | radius(expr), edges[] (a pick may carry radius, or radii [near, far] and points with filletType "variable"), propagate; variable: radiusLaw linear (default) / smooth, points [{at, radius}] (docs/kernel-interface.md); filletType "distances": distance (first face of the pick), distance2 (second; default distance), an ellipse-arc section, straight edges between planes; see docs/blend-corpus.md |
| chamfer | chamferType(equal/distances=distanceDistance/angle=angleDistance/vertex/variable), distance, angle, distance2, startDistance + endDistance (variable: distance runs linearly from the end nearer the pick to the other; a pick may carry its own), face, flip, propagate, edges[]; see docs/blend-corpus.md |
| draft | neutral, faces[], angle(expr), flip |
| shell | faces[], thickness(expr) |
| hole | sketch, standard(iso), size, diameter (simple holes only: plain diameter instead of size), fit(normal/tap), kind(simple/cbore/csink), end, depth, tip, flip |
| projectCurve | method(project/wrap: wrap lays the sketch's curves on ONE cylindrical face by arc length, with alongAxis, around, rotation, flip, entities[]), sketch \| curve (an earlier curve feature; wins over sketch), faces[] (empty/missing = every face of the solid and the surface bodies), degree(2..9, 3), tolerance(>0, 0.001), direction(both/forward/reverse); see project_curve.rs and docs/project-curve.md |
| offsetCurve | curves[] (curve refs in chain order) \| curve \| sketch, distance (not 0; + along C' x N), normal \| plane \| face (support face: offset in its tangent planes), tolerance (0.001: bound of the B-spline), gapTolerance (1e-5); a procedural `Curve::Offset` kept on `Brep::proc_curves`; errors offsetCurveNoInput / Gap / NotChain / Corner / Fold / Direction / Plane / Failed (proc_curve.rs, tests/procedural_curves.rs) |
| compositeCurve | curves[] \| curve \| sketch, gapTolerance (1e-5), tolerance; a `Curve::Composite`; errors compositeCurveNoInput / Gap / NotChain / Failed (proc_curve.rs) |
| sweepSurface | profile, path (curve input: id \| ref \| [refs]), frame (tangent \| translate), up, caps, tolerance, gapTolerance; a sheet `<id>.W` (+ `C0`/`C1`) on `Surface::Sweep`; errors sweepSurfaceNoInput / Frame / Degenerate / Fold / Caps / Failed (proc_surface.rs, tests/procedural_surfaces.rs) |
| blendSurface | faces [2], radius (n \| [start, end]), sides [+-1, +-1], from/to \| shared edge (at), tolerance; a sheet `<id>.R` on `Surface::Blend`; errors blendSurfaceNoInput / Span / Sides / NoContact / Radius {radius, maxRadius} / Failed (proc_surface.rs) |
| boundarySurface | boundaries [4 curve inputs in any order, or 2 profiles: the sides are built], continuity (G0 \| G1 \| [one each]), neighbours [face \| null each], magnitude (1), tolerance (0.001), gapTolerance (1e-5), angleTolerance (0.1 deg); one Coons patch (`ck_geom::nsided::coons_patch`), sheet `<id>.P`, checked independently (sides both ways, corners, fold, self-intersection, G1 angle); errors boundarySurfaceNoInput / Sides / Gap / NotChain / NotClosed / Corner / Crossing / Continuity / Deviation / Folds / CurveType / TooDetailed / Failed (boundary_surface.rs, tests/boundary_surface.rs) |
| projectCurve + procedural:true | input as offsetCurve, faces [exactly one], along ("normal" = closest point \| [x,y,z]; default plane normal), tolerance; a `Curve::Projected`; projectCurveMisses when it leaves the face (proc_curve.rs) |
| helix | sketch, definedBy(pitchRevs/heightRevs/heightPitch), pitch, revolutions, height, startAngle, leftHand, reverse |
| sweepBody | bodies/target (as moveBody; none: every lump), translate [x,y,z] or rotate {axis, origin, angle (deg, up to 1440), rise}; replaces each selected lump by the solid it fills while it slides, turns or screws: the body united with the sweeps of its flat faces that the motion carries outward (ck-ops `sweep_solid.rs`; a turn over half a turn is two united halves; flat faces, cylinders slid along their axis, drums slid square to it or turned about a parallel axis, balls slid; a face moving partly inward in a turn is refused; the union is checked and tried in other orders); new faces `<id>.S.<src>_<tag>`, unique; errors nothingToCut, missingReference, invalidValue, sweepBodyUnsupported {detail, hint}, sweepBodyFailed {detail} (sweep_body.rs, tests/sweep_body.rs) |
| offsetBody | distance (positive grows, negative shrinks), corners "round" (default; the edges a rolling ball rounds are rounded, exact offset) or "sharp" (every face just moves); built as the sharp offset plus a fillet of radius |distance| (a hole the grow fills: the filled body grown, less the horn or spindle torus dimple over each open end; a turned body the regular build refuses: its half-section offset in the plane and turned), checked against the exact offset volume (offsetBodyRoundFailed / offsetBodyInexact refuse) |
| scale | factor (number or [sx,sy,sz]; `factors` too), at (`origin`), bodies / body / target as moveBody; exact for planes, cylinders and cones stretched along their axis, B-spline faces, and (uniform) spheres and tori; the rest is refused `invalidValue` with detail and hint (`scale.rs`) |
| rib | sketch, thickness(expr) |
| lip | kind(lip/groove), faces[], edges[], width, height, inset, clearance (groove) |
| split | plane, offset, flip, target, names[below, above], keep(both/below/above); a plane cut into two bodies (split.rs) |
| lipJoint | plane, offset, flip, target, names, height, width or widthRatio, inset, clearance, tongue(below/above); split plus a centred tongue and a groove wider and deeper by the clearance (split.rs) |
| lpattern | seeds[], dir, spacing(expr), count, reverse |
| cpattern | seeds[], axis, count, angle(expr), equal, reverse |
| mirror | seeds[], plane, body |
| trimSurface | surface, toolSurface, mutual, flip |
| surfacePlanar | sketch |
| surfaceRevolve | sketch, axis, end, angle |
| knit | surfaces[], solid |
| fill | edges[], merge, continuity(G0/G1/G2) |
| matchSurface | target {faces, at} (a sheet edge), reference {faces, at}, continuity (G0..G3, default G2), scope (rows from the edge that move, default level + 1), tangentMode (keepParam / project), weight (0 only), tol {gap, angle, curvature, rate}; moves the target's rows so it meets the reference, checked with the continuity analysis, achieved numbers in `markers`; errors matchNeedsMoreFreedom {requested, reached, needed, measured} / NotReached / TargetNotSpline / TargetShared / TrimmedTarget / DegenerateEdge / ReferenceCorner {at, angle} / Failed (match_surface.rs, docs/match-surface.md) |
| insertPart | part(nested .ckpart), place/source, fixed, dx,dy,dz, axis, angle |
| mate | kind(coincident/concentric/distance/angle/parallel), a, b, distance(expr), flip |
| refPlane | mode, base, offset, flip, visible |
| deleteBody | bodies[] ({face}/{surface}/{body}) |
| thread | face (cylinder face name), standard, size (validated against `crate::threads`), class, length (number or "full"), hand, start, modeled. Cosmetic: a `threads` entry + `warnings` (threadDiameterMismatch, threadModelFallback) in the regen result; modeled: helical groove tool cut from the body, faces `<id>.T0..T5`; `explicit` {o, axis, x, profile [[r,s]..], angle, rise, op add/cut, tail} instead of face/standard/size: a profile swept on a screw motion and united or cut (a modelled thread read back from a SolidWorks file, ck-swedit) |
| importStep | blob (SHA-256 key into the part's top-level `blobs` table of STEP texts) or step (inline text), body (names of the solids); faces `<id>.I<solid>F<n>` (import_step.rs, book: features-assemblies) |
| importBody | format (`sldprt`; `xt` for a bare Parasolid file), blob (SHA-256 key into the part's `blobs` table; the entry is the part file as base64 text), replace (remove the bodies so far first), body; faces `<id>.I<solid>F<n>`; the remainder of an editable SolidWorks import (import_body.rs, docs/sldprt-editable-wp4.md) |
| meshToSolid | blob (SHA-256 key into the part's `blobs` table; the entry is the mesh as base64 text: the app's packed `CKM2` payload or `u32 nVerts, u32 nTris, f32 xyz.., u32 idx..`, either optionally deflated), opts (the `meshToSolid` options: close, weldTol, planeTol, angleTolDeg, maxTriangles, maxFaces, analytic, deviation, tol, fitTol), replace (default false), preview (default false: dry run, builds nothing), body, source ({name, format}, informational only); faces `<id>.I1F<n>`; not an importer (the app reads the file format and hands over triangles); the result is cached in `built` (mesh_solid.rs, book: io/mesh-to-solid) |
| torus, pipe, coil, boundingSolid, dome | sketch-free solids: a ring (majorRadius, minorRadius, axis, center), a tube along a path (path, radius, wall), a helical wire (radius, wireRadius, pitch, revolutions or height, leftHand), the box around bodies (bodies, padding), a cap on a round planar face (face, height) (solids.rs) |
| subd | cage {points, faces, faceIds?, nextFaceId?, splitFrom?}, creases [[a,b(,sharpness)]], corners, level (1..4), fit (auto/tangent/closest), evRefine (0..4), op (add/cut/newBody/intersect, or surface: a sheet in `surfaces`, open cages allowed), body, symmetry ({plane, tolerance} or {origin, normal, tolerance}: the cage is one half, mirrored), source (not read: the app's provenance), thickness ({t, side}: a solid panel from an open cage, inner skin fitted, measured thicknessMin/Max); a Catmull-Clark cage converted to B-spline faces, exact on regular quads, measured approximations elsewhere; faces `<id>.S<n>` by position, or with cage.faceIds `<id>.S<key>.<sub>` by stable cage face id (`m<id>` mirrored); result `subd`, written only when the feature succeeds (subd.rs, ck-geom subd.rs) |
| wrap | sketch, profiles[], face (a cylindrical face), op(add/cut), depth, method(auto/wrap; project not built), alongAxis, around, rotation, taper, flip, target, tolerance; text / closed profiles laid on the face by length along the surface, one boolean; faces `<id>.S.<tag>`, `<id>.C0` (wrap.rs, wrap_tool.rs, docs/spec-agent-interface.md) |
| cellGrid | face, shape(rect/circle/hex/slot), size, web or pitch, stagger, margin, angle, rows + columns, area {width, height, offset} or sketch (+ profiles), depth(number or "through"), keepPartial(flat faces: cells crossing the face edge are cut trimmed; marker partialCells, droppedSlivers; refused on cylinders). A grid of cells cut through a planar face or round a cylinder wall in one boolean; walls `<id>.S.c<j>r<i>e<k>`; errors cellGridCellsOverlap / WebTooThin / Empty / OutsideFace / TooMany / FaceUnsupported / Solid / Failed (cell_grid.rs, docs/kernel-interface.md) |
| knurlBand | axis, center[2], radius, radius2 (radius at `to`: a cone or frustum; absent = cylinder), from, to, pattern(diamond/pyramid), count or pitch, depth, angle, helixAngle, ringPitch; a diamond or pyramid knurl built as faces and cut in one boolean, faces `<id>.K<n>` (knurl_band.rs, docs/knurl-band.md) |
| moveFace | faces[], mode(offset/translate), distance, translate[x,y,z], flip. Offsets / translates faces via ck-ops `move_faces_body`; neighbours extend, tangent fillets travel, names unchanged; errors noFaces, missingReference, moveFaceUnsupported, moveFaceFailed (move_face.rs) |
| pressPull | faces[], continue(straight), distance(expr, not 0; + joins, - cuts), taper {type none/draft/scale, angle (deg, -85..85, outward +), endScale (> 0)}. A flat face continued as an extrude of its outline (draft: as extrude draft, opposite sign; scale about the face area centre); the moved end keeps the face name, new walls `<id>.S.<tag>`; errors noFaces, missingReference, invalidValue, pressPullUnsupported, draftTooLarge, moveFaceFailed (+ maxSize); query `faceRun` (press_pull.rs) |
| moveBody | bodies[]({face}/{surface}/{feature}/{body}, default all), translate[x,y,z], rotate{axis,origin,angle deg}, copy, body (name of the copies when copy:true); rigid, names unchanged (copy: `@<id>.1`); `{feature}`/bare non-face id = lumps of faces made by that feature incl. `@...` copies (move_body.rs) |
| frame | sketch (skeleton: every non-construction line, sketch or sketch3d), segments[], lines[[a,b]] (world), profile {kind rectTube/rect/roundTube/roundBar/angle/channel (optional tf, tw, r)/ibeam (w,h,tf,tw,r)/tslot + dims, id, label}, rotate (deg), corner (mitre/butt), members[{segment, profile, rotate}], joints[{segments:[a,b], corner, through}]; one body per member `<id> M<k>`, faces `<id>.M<k>.*`; corners mitred / butted, an end on the middle of a member is a tee; mitre and oblique butt ends are cut with a half-space boolean, square ends are exact; regen result `frames` = cut list (length long point to long point, angles from square, ends, volume); error frameInvalid {detail} (frame.rs, tests/frame.rs) |
| pipeCut | radius(expr), edges[{faces,at}], faces[] (all their rim edges); the picks may sit in the solid or in a surface body; the result is a SURFACE body registered under the feature id (solid disappears) |

## Separate bodies (`bodies.rs`, docs/adr/0004)

- `op: "newBody"` (aliases `new`, `separate`) on extrude / revolve / loft / sweep / sphere: `Op::NewBody` -> `Combine::Separate`,
  the tool is appended as its own lump (`Brep::combine_at`), never united. Any other feature type with that op:
  `invalidValue {detail, hint}` (`bodies::check_feature`, run first in `exec_feature`).
- `body` (string) names the lump(s) a feature creates: newBody features, `moveBody` with `copy:true`, `combine` (result;
  default the target's name). Stored in `Lump::name` (ck-topo); `Brep::exec` puts the names of the lumps present before a
  feature back on the lumps with the same origin afterwards (`bodies::restore`), so every feature keeps them.
- `target` on extrude / revolve / sweep / loft (op add or cut): the bodies the feature acts on, the others stay as they are. One
  selection (`{body: name}`, `{face: name}` or a face name) or a list of them (a body name stands for every lump of that name: a
  body is the set of lumps that carry its name). With a list, a body the tool misses is skipped; `cutNoEffect` only when
  it changes none; nothing changes unless the whole feature works. An unknown name: `missingReference {name, nearest, bodies,
  hint}` (`bodies` = the names the part has). With `op: newBody`: `invalidValue`. Without `target` the feature acts on every body
  it overlaps. Tests: `tests/cut_from_bodies.rs`, `tests/coincident_lumps.rs`.
- `op: "intersect"` (alias `common`) on extrude / revolve / loft / sweep / sphere / box / torus / pipe / coil / subd: `Op::Intersect` ->
  `Combine::Intersect`, `Brep::intersect_lumps`: every lump the tool shares volume with (of `target`'s lumps when given) becomes
  its common with the tool, lump by lump like a cut (pieces keep the lump name and place); lumps it does not meet stay.
  Meets none: `intersectNoOverlap {detail, hint}`, body unchanged. No body: `nothingToCut`. An extrude intersect runs against
  the sketch normal like a cut. boundingSolid / wrap: `invalidValue`; a pattern or mirror whose seed is an intersect:
  `invalidValue` (`pattern::seed_tools`). Tests: `tests/intersect_op.rs`.
- `combine` `cut` whose tools remove nothing (miss, tangent, edge / point contact, inside a cavity): not an error; the target stays
  unchanged, the tools are consumed unless `keepTools`, warning `cutNoEffect {tools, kept}` (`Out::no_effect`). `split` that changes
  nothing stays the error. Tests: `tests/combine_cut_noop.rs`.
- Selector `{body: name}` in moveBody.bodies, combine target / tools, deleteBody.bodies: every lump with the name. A `combine`
  union of a tool that touches nothing joins it as another lump of the target body (`unionDisjoint` warning; `disjoint: "keep"`
  for the older rule, the tool keeps its own name); the consumed tool's name, while no lump carries it, still selects the lumps it
  became (`Brep::absorbed`, `bodies::lumps_named_or_absorbed`). The pieces a cut falls into keep the body's name
  (`bodies::restore`). Errors: `bodyNameConflict {name, features}`, `missingReference {name, nearest}`, `ambiguousBody {name,
  candidates}` (a `split` target that names several lumps). Tests: `tests/disjoint_union_name.rs`. These rules hold for
  parts with `bodyRules: 2` (`ck_model::BODY_RULES`, every new document); a part without it keeps the older ones
  (`Brep::legacy_bodies`: `disjoint` defaults to `"keep"`, a one-lump cut or intersect names its first piece only,
  `bodies::restore` gives a name to one lump). Tests: `tests/body_rules.rs`.
- `massProps {bodies:true}` entries and `interference` pairs carry the name; `validate` adds `info: [bodiesOverlap]`.

## Error strings (kernel.strings, verbatim per feature)

- sweep: sweepPathInvalid (params `message`, `supported`, `path` = piece types, `joint` = first bad joint / piece, `at` = where, `hint`; also on `pipe`), notImplemented for a corner other than line-line (same params), sweepProfileNotNormal, sweepGuideMissing,
  sweepGuidesTwist, sweepGuideShort, sweepGuideStretchTwo, sweepFailed
- loft: loftProfile, loftProfileOpen, loftProfileChains, loftGuideInvalid, loftGuideMiss,
  loftGuideOrder, loftGuideTangency, loftCentreLineInvalid/Tight/Reach/Kink/Apex/Guides, loftFailed, loftInvalidResult
- shell: shellTooThick, shellUnsupported, shellFailed, offsetUnsupported (shellTooThick / shellFailed / moveFace* carry `limit`, `minRadius`, `maxThickness`, `face` when known)
- draft: draftParallelFace, draftAxisNotParallel, draftUnsupported,
  draftTangentFaces, draftTooLarge, draftFailed (draftTooLarge from a closing taper carries `maxHeight`; a
  drafted circle extruded exactly to its tip builds a one-apex cone; the regen result lists `limits`
  `[[id, {maxHeight}]]` for such extrudes, see docs/spec-agent-interface.md "Taper limits")
- hole: holeNoPoints, holeInvalid, holeClose/Loose (fit); warning holeDowngraded (counterbore/countersink with a plain `diameter` but without its explicit step/cone dimensions is drilled as a simple hole)
- rib: ribNeedsOpenSketch, ribNoContact, invalidValue (side, draft, fillet), draftUnsupported (draft on more than one straight line)
- knit: knitNotClosed, knitNearMiss, knitFailed, knitted
- fill: fillNotClosed, fillInvalid, fillFailed, fillCrosses, fillContinuity, fillContinuityNotReached (the measured join is below the request)
- thicken: thickenFailed, thickenPointedPole, thickenReach
- importStep: importStepInvalid {detail, hint, reason?, entity?}
- importBody: importBodyInvalid {detail, hint?, reason?}, keptStepFollowed (warning) {detail}, keptStepNotFollowed {detail, reason, hint} (a step kept as the file's solids, after an edit before it); warning importBodyParts
- meshToSolid: the refusal codes of meshToSolid (meshNotWatertight, meshNonManifold, meshHoleTooLarge, meshHoleSelfIntersects, meshGapAmbiguous, meshTooLarge, meshDegenerate, meshBadInput) with params {detail, message, hint, positions?, holes?, ..}; meshToSolidInvalid {detail, hint}; warnings meshToSolidReport {detail, report} (every successful run) and meshToSolidPreview {detail, report} (`preview: true`)
- wrap: wrapCurveTooLong (projectCurve method wrap), wrapNoInput, wrapFaceUnsupported, wrapPlane, wrapProfileTooWide, wrapProfileOffFace, wrapProfilesOverlap, wrapDepthTooLarge, wrapTaperTooLarge, wrapToolInvalid, invalidValue {field, detail}, missingSketch, missingReference, nothingToCut, cutNoEffect, booleanFailed (warnings wrapApproximated, wrapCutThrough)
- knurlBand: invalidValue {field, detail} (a cone: radius2 not positive, near the apex, half angle above 45 degrees), knurlBandTooLarge, knurlBandInvalid {detail}, nothingToCut, cutNoEffect, booleanFailed
- thread: threadSizeUnknown, threadFaceNotCylinder (warnings: threadDiameterMismatch, threadModelFallback)
- pipeCut: pipeCutRadius, pipeCutFailed, pipeCutNothingLeft, alignPipeCutOneBody
- projectCurve: projectCurveNoInput, projectCurveNoFaces, projectCurveMisses,
  projectCurveSeveral, projectCurveFailed, projectCurvePlane
  (payload: sketch|curve, faces[], degree, tolerance, direction both/forward/reverse); also editCurveDegree {min, max}
  and invalidValue (tolerance <= 0, unknown direction), missingSketch / missingReference; order in docs/project-curve.md
- extend: extendNotBoundary, extendTargetSelf, extendOneSurface,
  extendUnsupported, extendReflectTooFar, extendPointBehind, extendFolds
- blends: blendUnsupported {detail, hint} for a variable fillet with an end radius of 0 (a round closing to a sharp corner; never replaced by a stand-in radius; both ends 0 / negative stay invalidValue with detail + hint), filletChamfer, chamferVertexEdges(two/points), chamferType+filletType,
  "edge of blend X is gone after an earlier blend", "X collapses and cannot be removed"
- assembly: mirrorOntoItself, mirrorNotKnitted
- boolean: booleanFailed (params `hostFace`, `toolFace`, `gap` when the failure is two nearly coincident free-form walls: the tool
  outline follows a wall to 1e-4..1e-2 but not exactly, so the section crosses it back and forth; use the sketch's own curve for the
  tool outline or keep it clear of the wall; raising the welding tolerance to 2-5x the gap was tried and still leaves open edges, so the
  walls are not merged in the kernel), cutNoEffect; `booleanVolumeMismatch` (ours, not in kernel.strings):
  the boolean closed into a valid body whose volume (or, for a union, box)
  falls outside what the operands allow (`ck_ops::boolean::sanity`: union
  between va+vb-overlap and va+vb, cut between va-overlap and va, overlap
  capped by the operands' box overlap). Params `what` (`volume`/`box`),
  XX  feature. Hint text lives in packages/driver/src/verify.ts.

## Surface bodies, rib, lip (reconstruction notes)

- `Brep::surfs` holds the surface (sheet) bodies by feature id; the wire
  `surfaces: [[id, body], ..]` follows the solid `body` (engine.rs adds
  `meta.surface: true` to every face and re-normalises plane normals).
  Consumers remove their inputs: knit (all inputs), trim (targets, + tool
  with `mutual`/`deleteTool`; an absent `deleteTool` keeps the tool), thicken,
  deleteFace; extend / rebuild / fill-merge append the result; a closed
  result (`fill {merge}` closing a knit skin, `knit {solid}`) is the solid body.
- Sheets are the solid sweep minus caps (`sheet()`); an open sketch chain is
  swept as `chain + closing chord` (chord faces/edges dropped, a clockwise
  revolve chain is reversed to CCW as a plain reverse). Probe parts: brep_cases
  `surf*`, `knit*`, `fill*`, `trim*`, `thicken*`, `extend*`, `deleteBody*`.
- Known gaps: trimSurface of curved surfaces (needs SSI), extend shapes
  linear/soft/reflective (separate `X<k>` spline face), freeform marker
  (`deviation`, `edges`, `bound`, `frames`), surface extrude draft / upTo ends,
  rib/lip with curved rim faces or chains that leave the plane.
- rib: thin wall (`thickness`, centred on the sketch plane) between the open
  chain and the body, extended to contact; errors `nothingToCut`,
  `missingSketch`, `invalidValue`, `ribNeedsOpenSketch`, `ribNoContact`.
- lip: band of `width` along the rim edges, `height` out of (lip) / into
  (groove) the rim face; errors `nothingToCut`, `lipFace`, `invalidValue`,
  `missingReference`.
- extrude `twist` (not an oracle option): degrees over the FULL depth, positive
  = counter-clockwise about the sketch normal; the rotation is zero at the
  sketch plane (so `mid` / `flip` twist on either side of it) about the axis
  through `twistCentre` (sketch xy, default the sketch origin; area per slice
  is preserved, so volume = area * depth). Side faces keep the extrude names
  (`F.S.e<k>`, caps `F.C0` / `F.C1`; a closed loop not about the axis is split
  `~1` / `~2`); they are screw surfaces: exact cylinders for circles about
  the axis, interpolated B-splines otherwise (volume error ~1e-8). Cannot be
  combined with `draft` or `upToNext` (`draftUnsupported`). A twisted CUT
  tool whose caps are coplanar with body faces currently fails with
  `booleanFailed`: let it overshoot the body (scale `twist` with `depth`).
- hole `diameter` (not an oracle option; counterbore/countersink only when no table `size` applies, see docs/spec-agent-interface.md "Hole"): plain diameter
  (expr) used instead of `size`/`fit`; `<= 0` -> `holeInvalid`.
