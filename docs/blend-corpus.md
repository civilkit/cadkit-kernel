# Blend corpus: fillets and chamfers against OCCT

`tools/blend_corpus.mjs` runs 60+ fillet and chamfer cases through the wasm and compares each result with the volume OCCT
(`BRepFilletAPI_MakeFillet` / `MakeChamfer`) gives for the same base body and the same edges. Per case the check is: no
feature error, `validate` ok, volume within `1e-5` (planar bodies) or `1e-4` (cylinders, cones, rounded outlines, variable
radius: the radius law is not the same function in OCCT and here, see below) relative to OCCT. Two groups have wider bands,
marked "ok within band" in the table: variable radius at corners (`var_corner*`, `var_ring_top`: 5e-4, a planar mitre and a
slightly different radius law) and unequal radii at a vertex (`*unequal*`: 3e-4, a mitre where OCCT blends a patch). A case with
`expect` must produce that error code. A case whose shortfall is documented below carries `known: '<reason>'`: it is reported
as `known` and never fails the run, while a case that newly breaks still does. The corpus runs inside the `gate` check of
`tools/remote_build.sh`, so every gate runs it (145 ok, 7 known, 2 without reference as of this writing).

What the variable corner cases (`var_corner2`, `var_corner3`, `var_ring_top`) do and do not confirm:
- The band of 5e-4 is of the whole body's volume. On these 20 mm boxes that is about 4 mm3, roughly 7% of the material
  the rounds take off (about 53 mm3 for `var_corner2`): it shows the result is the right kind of body, not that its
  corner is right to the band the other cases hold.
- Where two picked edges' laws differ at a shared corner, the rounds meet in the mitre plane with a step between their
  sections. That step convention is the kernel's own choice; nothing independent confirms it (OCCT blends a patch there
  instead, hence the wider band).
- The kernel's own check of such a corner (the section integral, `section_check` in `ck-ops/src/blend/interp.rs`) cuts
  the sections with the same mitre plane the builder uses, so it confirms the body follows the laws up to that mitre,
  not that the mitre is the right place to stop.
- The `cornerNotTangent` warning these cases give does not single out a real step: it reports the normal jump across
  the mitre, which every mitred corner has, so it also fires where the two laws' slopes match (x `[3, 2.98]` beside y
  `[3, 2.99]` warns). It is not made to tell a step apart here; read it as "rounds meet in a mitre at this corner".

```
node tools/blend_corpus.mjs [--wasm path] [--only substr] [--json out.json]     # run (exit 1 on any failure)
node tools/blend_corpus.mjs --emit DIR [--wasm path]                            # base bodies as STEP + cases.json
python3.12 tools/blend_reference.py DIR [--only substr]                         # OCCT volumes -> tools/blend_reference.json
node tools/blend_corpus.mjs --edges <base>                                      # edge list of a base body (to author picks)
```

A pick is a point on the edge; both engines take the edge of the base body nearest to it. The base bodies are built by the
kernel, exported with `step`, and read by OCCT, so both start from the same geometry. Where OCCT's chamfer builder fails
(plane / cone edges) the reference is the Pappus integral of the removed triangle (`source: analytic` in the JSON).

## Conventions added with this work

* **Chamfer legs.** `chamferType` `distances` / `distanceDistance` (`distance`, `distance2`) and `angle` / `angleDistance`
  (`distance`, `angle` in degrees). `distance` is measured on the FIRST face: the face named by the feature's `face` (a face
  id, or `{kind:"face", id}`; every pick must border it, else `missingEdge`), else the first of each pick's `faces`. For `angle`
  the angle is between the chamfer and that first face and `distance` lies on it (OCCT: `Add(d1, d2, E, F)` and
  `AddDA(d, angle, E, F)` with `F` = `face`). `flip: true` swaps the legs (the other face becomes the first). Picks that list
  the two faces in different orders and no `face` are `unsupported`; naming `face` makes a ring of edges around one face agree.
  Works on planar, cylindrical and conical neighbours (the existing curved-edge machinery).
* **`propagate: true`** (fillet, chamfer): the selection grows along edges that continue the picked ones tangentially (same
  face on one side, parallel tangent at the shared vertex). OCCT does this for every selected edge; here it is opt-in so that
  existing parts keep their meaning.
* **Variable radius at corners.** `radii: [near, far]` as before (`near` is the end of the edge nearer the pick); a pick may
  carry its own `radii`. Edges that meet at a vertex must have the same radius there, else `variableRadiusMismatch` (with the
  vertex in `detail`). Every blend's tool is built on the input body, then the tools are applied one after the other, so
  edges that meet at a corner end in a mitre; three convex edges with one radius at the vertex get the rolling ball's sphere
  patch `V<k>`. Several edges with one constant radius through the variable path use the constant-radius builder.
* **Unequal radii.** `edges[i].radius` on a constant fillet. Equal radii take the old path; different radii use the same
  tool-per-edge construction as above. Where blend faces of different radii meet along a mitre the result is valid but not
  tangent-continuous: the feature gets a `cornerNotTangent` warning with `deviation` (the largest normal jump in degrees).
* **Mixed vertices** (`blend/mixed.rs`). A vertex whose three edges are all selected, two convex and one concave: the concave
  edge is filleted first (the corner cylinder), then the two rim edges and the arc where the cylinder meets the top face are
  filleted as one tangent chain (the ball rolls round the filled corner: a torus patch of major radius `2r`). This is the
  surface structure OCCT produces and does not depend on the selection order.


## What each fix was

1. **Two-distance and distance-angle chamfers.** The machinery was already there under the names `distances` and `angle`
   (planar, cylindrical and conical neighbours, rings, concave edges); the gap was the names (`distanceDistance`,
   `angleDistance` answered `unsupported`) and the face convention. They are now aliases, `face` names the face the first
   distance is measured on, and `flip` swaps. `face` is resolved per edge (`build::chamfer_legs_on_face`), so a chain whose
   edges list their faces in different orders works. 31 of the 32 chamfer cases match OCCT to 1e-5 (1e-4 on curved bodies) or better, the exception is the 3-edge
   corner below. OCCT's own chamfer builder fails on plane/cone edges (`Build failed`); the three cone cases use the Pappus
   volume of the removed triangle and agree with the kernel to 1e-15.
2. **Chains of tangent edges.** `propagate: true` closes the selection under tangent continuation (a rounded outline picked
   by one edge). Fillets need the tools of tangent neighbours to stop flush at the junction (a straight tool run on past the
   junction would cut outside the arc's band): `TANGENT_FLUSH` in `blend/build.rs`, also used for chamfers.
3. **Variable radius at corners** (`blend/interp.rs`). It failed because the tool of the second edge was built on the body the
   first tool had already cut, and its contact lines were tested against the cut faces (`blendTooLarge` / `blendFailed`).
   Now every tool is built on the input body. The two ruled (oblique-cone) tool surfaces of edges that meet at a vertex touch
   the same plane tangentially at one point, which the marching intersection cannot resolve, so each convex tool is clipped
   by the bisector plane through the shared vertex (`clip_halfspace`) and the cuts meet in a crease; three convex edges with
   one radius at the vertex also get the sphere patch. `variableRadiusMismatch` is reported before any geometry is built.
4. **Mixed vertices** (`blend/mixed.rs`): see above. The old result depended on the selection order (28770.81 or 28775.96 for
   OCCT's 28772.67 at r = 2); now 28772.665457 for every order, and r = 1, 2, 3 agree with OCCT to 1e-15.
5. **Reflex corners of two selected convex edges** (an L-bracket outline, a pocket rim): the two tools used to stop flush
   (fillet: a wedge was left, up to 3.8 mm3) or ran on past the vertex into the other leg (chamfer: `d^3` too much removed).
   OCCT trims both cylinders (planes, for chamfers) at the bisector plane through the vertex; so do we now (`Junc::mitre`).
   `lbr_*` and `pocket_rim_ring_r2` went from 1e-4..8e-4 off to exact.
   Since 2026-12-23 the two fillet cases, `lbr_fillet_top_outline` and `pocket_rim_ring_r2`, no longer mitre there: the ball
   rolls round the upright edge (a horn torus, docs/blend-notes.md), `(1 - pi/4)(5/3 - pi/2) r^3` more per corner than OCCT
   (5883.0554 for OCCT's 5882.8908; 28728.9179 for 28728.2596), and they are held to the closed forms. Chamfers still mitre.
6. **Unequal radii** (`edges[i].radius`, `build::fillet_unequal`). The radius is per edge through the ordinary builder (analytic
   cylinders, same rounds and junction rules). Two edges at a vertex match OCCT to 3e-9; three edges end in a mitre where
   OCCT blends a patch, so the volume is within 2e-4 (convex), 6e-5 (concave), 5e-5 (mixed) and the feature gets
   `cornerNotTangent {deviation}` (53 degrees for the convex 3/4/5 corner, 28 for the concave 1/2/3 one).

7. **Mixed vertex with different radii** (wall radius and rim radius): the same two-stage build with the wall radius in stage A and the
   rim radius in stage B (torus of major radius `r_wall + r_rim`); exact against OCCT (`lbr_mixed_rim*_wall*`, `pocket_mixed_rim*_wall*`). Rims with
   different radii fall back to the per-edge builder (valid, 1.6e-4 off).
8. **Open display-mesh edges.** The corpus now counts mesh edges used by exactly one triangle (up to T-junctions of different tessellations,
   tolerance 1e-3 of the box diagonal) and fails a case that has any: a face missing from the result while `validate` passes. No case in the
   corpus (L bracket and pocket, same and different radii 1 to 4 mm) shows one; the half-disc hole seen in the app was not reproduced by
   these configurations, so the cause there is still open (see below).
9. **Rim loops of rounded rectangles** (4 lines + 4 tangent arcs, all edges picked): `blendOverflow` / `blendFailed` because a straight tool ran
   on past the junction into the arc's band. A failed multi-edge selection is now retried with the ends of tangent-continuing edges stopping flush
   (selections that worked are unchanged, so the gate is untouched); `propagate` does the same from one pick. R5 and R6 prisms, top and bottom loops,
   with a unioned arm, fillet and chamfer, match OCCT to 1e-7.

## Overhang corner (block overhanging a wall): where today's step comes from

Four straight edges meet at a vertex as two collinear pairs that flip convex/concave (fixture
`crates/ck-model/tests/fixtures/overhang/bad_overhang_fillets.ckpart`, r = 2, corner at (25, 27, 9.193)).
The stripes are built independently: the concave coves run on to the vertex plane (their extrusion has no
margin) and the convex rounds pierce it with their margin, so at the corner the cove A ends with its full
arc in the vertex plane, the round C is clipped 2 mm short with a planar cap (`F7.C0`, area 4 - pi), the
round B's profile leg face survives as the uncut floor square `F7.S.l1` (r^2) and its cap as the wall
triangle `F7.C1` (4 - pi) between D's end arc and the vertex. That step is the 1.71 mm3 gap to the
analytic edge-only volume. OCCT instead trims every stripe at distance r from the vertex and closes the
gap with one B-spline corner patch (~19.9 mm^2) whose boundary is the four end arcs plus the two spring
lines on the walls, pinched along the body's sharp vertical edge through the vertex.

## Overhang corner: what the branch builds, and the close-up check

The corner now closes the way the diagnosis above says OCCT does: every stripe stops at distance r from the vertex plane and
the four end arcs plus the two spring lines bound one spline patch. The result of `overhang_all_r2` has 17 faces, as OCCT's
does: 4 cylinders (`F9.B0..B3`), the patch (`F9.P0`, kind `spline`), 11 planes. Cases `overhang_*` are in
`tools/blend_corpus.mjs` with OCCT volumes in `tools/blend_reference.json` and run in the gate; `node tools/blend_corpus.mjs
--only overhang` gives 5 ok / 0 failed / 2 without reference - `overhang_concave_r2` and `overhang_three_r2`, where OCCT
itself reports `Build failed` - and `overhang_skew_refused`, which expects the refusal. Volumes are 1.2e-7 to 2.2e-7
relative to OCCT. `crates/ck-model/tests/blend_overhang.rs` checks the face count and, on the result body, G1 from the patch
to each stripe along its arc (`assert_wraps`); `g1Defect` in the corpus does not look at `P0` (`isBlend` only matches `.B`
and `.V` faces), so those seams are covered by the Rust tests alone.

Close-ups of the r = 2 corner at (25, 27, 9.193), framed on the vertex (6.5 mm), azimuth/elevation 180/30 and 225/30, kit
snapshot renderer over the wasm built from this branch: `overhang_r2_a1.png`, `overhang_r2_a2.png`. By eye every seam is
clean: the cove under the ledge and the round on the wall run into their spring lines with no gap and no step, in both views,
and the band ends stop short of the vertex plane as OCCT's do.

The patch's display mesh used to crinkle at the pinch - of its 6064 triangles 1100 shared edges had a signed dihedral over
90 deg, 616 were wound against the average of their neighbours and 260 against their own vertex normals, which is what drew
the dark scribble at the tip in both pictures. The cause was not the tessellator but the patch's own parametrisation: both
boundary chains turn through about 90 deg where two hexagon sides meet (s = 0.5, at (23, 27, 7.193) and (27, 27, 11.193)),
and the Coons blend propagates that corner along the whole line between them as a fold, which the depth refinement in
`ck-tess` then chases into 3750 needle triangles whose geometric normals flip at random. `patch_surface` now fills the
interior with the discrete Dirichlet Laplace solution of the same four chains (`harmonic_fill`), which confines the corner
to the boundary the way OCCT's degree-8 plate does: the crease along u = 0.5 falls from 10.7 deg at the boundary to 0.0 in
the middle instead of sitting at 13 to 15 deg the whole way, and projecting the grid on to OCCT's patch gives a mean normal
difference of 7.4 deg (max 16.5) instead of 5.5 (max 46.6). The patch is now 636 triangles with a mean dihedral of 8.6 deg,
2 wound against their own vertex normals and 4 against their neighbours' average. Of the 10 edges over 90 deg - all within
3 mm of the vertex - four at 92 to 95 deg sit where a curved chain turns near a hexagon corner (the boundary itself turns
there) and six at 180 deg sit on the two straight side chains, where the remaining 4 zero-area and 10 hairline triangles
are: invisible, and both close-ups are clean. The flat fill moved where the depth refinement lands, and it used to leave
boundary samples and the refinement points hugging them a few ulps apart - 182 triangles whose corners collapsed to one
f32 point (the old blend emitted none), which the wire rounds to zero area and the renderer then draws with a meaningless
facet normal. `ck-tess` joins each new vertex to an already-emitted one within `CK_SNAP_TOL` (default 1e-4, the f32
resolution at these coordinates) *and* within 1e-3 in the parameters, looked up as every vertex is emitted so that all
triangles mentioning either of a near pair get one id and the mesh stays closed - merging only where two vertices co-occur
in one triangle leaves the neighbouring edges unmatched, and merging two copies of a point either side of a periodic cut
sends an edge's uv midpoint half a period away, which the shading correction then measures as a huge normal step. Volumes
improve marginally. `CK_PATCH_FILL=coons` restores the old blend for comparison in native runs (the wasm build always
takes the default); the seams (`assert_wraps`), face count and volumes are unaffected either way. The gate's one soft
drop (`regen.brep.mesh` -1) is the pre-existing `flangeBolt@13` tessellation-open issue, present on `kernel.wasm` too
and unrelated to this change.

Unequal radii on the two pairs build the patch too - `overhang_unequal_r2_r3` (picks 1, 3 at 3, picks 0, 2 at the
feature's 2): OCCT gives 80462.85413551705 and 17 faces, ours 80462.8290 (3.1e-7 relative) and the same topology, G1 at
every seam. Each stripe is cut at the *other* pair's radius along its own edge - the cross-trim OCCT uses - so the four
arc ends still pair up and the hexagon closes; the zone box takes its faces from the hexagon's own extremes, which with
unequal radii puts the two spring-line faces at different distances (the box is per-side along the third axis). The G1
band widens with the radius: 7 lines at r = 2 (the tuned default), 9 at r = 3, where a 7-line band leaves the seam 0.028
rad off against the 0.02 budget. Radii that disagree *within* a pair still fall back to the ordinary stepped build.

## What remains

* **Equal chamfer at a convex 3-edge corner** (`cube_ch_equal_corner3`): OCCT closes the corner with a triangular face through
  the three points where the chamfer faces meet the face planes (`x + y + z = 2d` for a cube corner) and so removes `d^3 / 12`
  more (5.33 mm3 for d = 4). The kernel keeps the union of the three cuts, the behaviour of the program it was reconstructed
  from; the wire gate compares against it, so this is left as a documented difference.
* **Variable radius** agrees with OCCT to 9e-5 on an isolated edge and 2e-4 .. 4e-4 at corners: the radius law is the same
  linear function but the section surface differs slightly (the kernel's is the pinned ruled cone, 7962.80235 for radii 1 -> 3
  on the 40 mm edge; OCCT gives 7962.09), plus the planar mitre. Conic, chord and curvature profiles at corners are still
  `blendUnsupported`; a variable edge ending at a concave corner is not mitred.
* **Rounded rectangle with corner radius 2 and fillet 1.5** (`rrect2_fillet_*_loop_r1_5`): 1.6e-4 off (torus of major radius 0.5).
* **The app's half-disc hole** at the foot of a concave/convex junction: not reproduced; the `lbr_mixed_*` and `pocket_mixed_*` cases pass the open-edge check.
* **Unequal radii**: the overhang corner builds the patch when each antipodal pair shares one radius and the two pairs
  differ (cross-trimmed, see above); radii differing *within* a pair, and mixed vertices generally, use the mitre.
* **Face-face fillets** (two faces that share no edge) and **conic / curvature fillets at corners**: not started.
* **Chamfers**: only equal chamfers are checked against OCCT at corners; asymmetric chamfers at a 3-edge corner follow the
  union rule above.
* **Chamfers over a narrow neighbour face** (`chamfer_narrow_*`: a 1 mm strip, a boss cylinder 1 mm high, a 1 mm rib top
  with both its edges chamfered, the edge of a 1 mm plate; distance 1.5 to 2). OCCT's `MakeChamfer` fails on all four
  (`Build failed`). A chamfer larger than the face beside its edge now builds when one contact stays on its face (warning
  `blendRanOffFace`), so `chamfer_narrow_planar` and `chamfer_narrow_curved` are checked against analytic volumes (`vol`:
  15600 - 80, and plate + boss less the revolved chamfer triangle, 16148.0476; the kernel matches to 1e-15) and are valid with a
  closed mesh. `chamfer_narrow_meets_chamfer` (both rib edges) still refuses with `blendOverflow`. `chamfer_narrow_unreachable`
  now also builds (its other contact, the top face, stays on its face) and stays `known` until its expectation is revisited.

## Cases, before and after

"before" is `kernel main` at the start of this work (the wasm built from `496286e`), "after" the branch. Cells: `ok`, or the
signed volume difference to OCCT (relative).

| case | OCCT volume | before | after |
|---|---|---|---|
| `box_ch_equal_edge` | 7920.0000 | ok | ok |
| `box_ch2_top_edge` | 7880.0000 | unsupported | ok |
| `box_ch2_side_edge` | 7880.0000 | unsupported | ok |
| `box_ch2_vertical_edge` | 7970.0000 | unsupported | ok |
| `box_ch2_ring_top` | 7656.0000 | unsupported | ok |
| `box_ch2_ring_bottom` | 7765.3333 | unsupported | ok |
| `box_ch2_two_adjacent` | 7824.0000 | unsupported | ok |
| `box_ch2_two_opposite` | 7880.0000 | unsupported | ok |
| `box_ch2_big` | 7680.0000 | unsupported | ok |
| `box_chA_top_edge` | 7953.8120 | unsupported | ok |
| `box_chA_side_edge` | 7688.2309 | unsupported | ok |
| `box_chA_ring_top` | 7399.3562 | unsupported | ok |
| `box_chA_vertical` | 7980.0000 | unsupported | ok |
| `lbr_ch2_concave_edge` | 6030.0000 | unsupported | ok |
| `lbr_ch2_top_outline` | 5862.6667 | unsupported | ok |
| `lbr_ch_equal_top_outline` | 5847.0000 | diff -3.3750 (5.8e-4) | ok |
| `lbr_fillet_top_outline` | 5882.8908 | diff 0.7670 (1.3e-4) | ok |
| `lbr_ch2_two_edges_reflex` | 5949.3333 | unsupported | ok |
| `cube_ch_equal_corner3` | 26322.6667 | diff 5.3333 (2.0e-4) | diff 5.3333 (2.0e-4) |
| `boss_ch2_top_rim` | 18969.8523 | unsupported | ok |
| `boss_ch2_top_rim_cyl_first` | 18967.7579 | unsupported | ok |
| `boss_chA_top_rim` | 18962.7242 | unsupported | ok |
| `boss_ch2_base_rim` | 19116.0672 | unsupported | ok |
| `holed_ch2_rim` | 14792.4503 | unsupported | ok |
| `holed_chA_rim` | 14798.7304 | unsupported | ok |
| `cone_ch2_top_rim` | 5882.3907 | unsupported | ok |
| `cone_ch2_top_rim_cone_first` | 5882.3907 | unsupported | ok |
| `cone_chA_bottom_rim` | 5729.2248 | unsupported | ok |
| `cone_ch2_bore_rim` | 5874.7783 | unsupported | ok |
| `cone_fillet_top_rim` | 5910.7945 | ok | ok |
| `holed_ch2_bottom_rim` | 14829.2331 | unsupported | ok |
| `rounded_ch_propagate` | 11548.5961 | diff 106.4457 (9.2e-3) | ok |
| `rounded_ch2_propagate` | 11565.4630 | unsupported | ok |
| `rounded_chA_propagate` | 11515.2068 | unsupported | ok |
| `rounded_fillet_propagate` | 11629.3641 | diff 46.4664 (4.0e-3) | ok |
| `rrect5_fillet_top_loop_r1_5` | 9727.7885 | ok | ok |
| `rrect5_fillet_bottom_loop_r1_5` | 9727.7885 | blendFailed | ok |
| `rrect5_chamfer_top_loop_d1_5` | 9652.3395 | ok | ok |
| `rrect2_fillet_top_loop_r1_5` | 9905.5671 | diff 1.5529 (1.6e-4) | diff 1.5529 (1.6e-4) |
| `rrect2_fillet_bottom_loop_r1_5` | 9905.5671 | diff 1.5529 (1.6e-4) | diff 1.5529 (1.6e-4) |
| `rrect2_chamfer_top_loop_d1_5` | 9826.8108 | missingEdge | ok |
| `rrect6_fillet_top_loop_r1_5` | 9634.1926 | ok | ok |
| `rrect6_fillet_bottom_loop_r1_5` | 9634.1926 | blendFailed | ok |
| `rrect6_chamfer_top_loop_d1_5` | 9559.8461 | ok | ok |
| `rrect5_fillet_top_loop_r2` | 9683.5833 | blendOverflow(F9.B4: spring leaves its face away from its ed | ok |
| `rrect6_fillet_top_loop_r2` | 9590.6322 | ok | ok |
| `rrect5_fillet_propagate_r2` | 9683.5833 | diff 72.9432 (7.5e-3) | ok |
| `rrect6_fillet_propagate_r2` | 9590.6322 | diff 72.9460 (7.6e-3) | ok |
| `rrectarm_fillet_top_loop_r2` | 10883.5833 | blendOverflow(F9.B4: spring leaves its face away from its ed | ok |
| `rrectarm_fillet_top_loop_r1` | 10959.6433 | ok within band: diff 0.0247 (2.3e-06) | ok within band: diff 0.0247 (2.3e-06) |
| `box_fillet_edge` | 7965.6637 | ok | ok |
| `box_fillet_corner3` | 26701.6872 | ok | ok |
| `box_fillet_ring_top` | 7900.0590 | ok | ok |
| `lbr_fillet_concave` | 6008.5841 | ok | ok |
| `boss_fillet_base` | 19061.4867 | ok | ok |
| `boss_fillet_top` | 18975.1902 | ok | ok |
| `holed_fillet_rim` | 14849.8070 | ok | ok |
| `var_isolated` | 7962.0949 | ok within band: diff 0.7074 (8.9e-05) | ok within band: diff 0.7074 (8.9e-05) |
| `var_concave_isolated` | 6009.4763 | ok within band: diff -0.1768 (2.9e-05) | ok within band: diff -0.1768 (2.9e-05) |
| `var_corner2` | 7944.8780 | blendFailed | ok within band: diff 1.7754 (2.2e-04) |
| `var_corner2_equal_ends` | 7949.2625 | blendFailed | ok |
| `var_corner3` | 7934.4619 | blendFailed | ok within band: diff 3.0355 (3.8e-04) |
| `var_corner3_equal_ends` | 26830.6924 | blendFailed | ok |
| `var_ring_top` | 7891.2548 | blendTooLarge | ok within band: diff 2.2557 (2.9e-04) |
| `var_two_vertical_far` | 7981.0475 | ok within band: diff 0.3537 (4.4e-05) | ok within band: diff 0.3537 (4.4e-05) |
| `var_corner2_mismatch` | 7942.4593 | expect variableRadiusMismatch, got blendFailed | ok |
| `pocket_mixed_r2` | 28772.6655 | diff -1.8513 (6.4e-5) | ok |
| `pocket_mixed_r1` | 28793.1496 | ok within band: diff -0.2314 (8.0e-06) | ok |
| `pocket_mixed_r3` | 28738.6486 | diff -6.2482 (2.2e-4) | ok |
| `pocket_mixed_r2_reversed_order` | 28772.6655 | diff 3.2991 (1.1e-4) | ok |
| `pocket_mixed_wall_first` | 28772.6655 | diff 3.2991 (1.1e-4) | ok |
| `pocket_rim_ring_r2` | 28728.2596 | diff -3.7994 (1.3e-4) | ok |
| `pocket_walls_concave3_r2` | 28839.8643 | ok | ok |
| `cube_unequal_corner3` | 26687.3950 | diff -149.3236 (5.6e-3) | ok within band: diff 5.3208 (2.0e-04) |
| `pocket_unequal_concave3` | 28835.7954 | diff 52.3927 (1.8e-3) | ok within band: diff -1.7932 (6.2e-05) |
| `pocket_unequal_mixed3` | 28794.5167 | diff -62.1163 (2.2e-3) | ok within band: diff -0.9570 (3.3e-05) |
| `cube_unequal_two_edges` | 26786.4698 | diff -96.3887 (3.6e-3) | ok |
| `lbr_mixed_r1` | 5991.4327 | invalid solid, vol 5991.4159 | ok |
| `lbr_mixed_r2` | 5965.7982 | invalid solid, vol 5965.6637 | ok |
| `lbr_mixed_r3` | 5923.1972 | invalid solid, vol 5922.7433 | ok |
| `lbr_mixed_r4` | 5863.7308 | invalid solid, vol 5862.6548 | ok |
| `lbr_mixed_outline_r2` | 5892.3764 | invalid solid, vol 5892.2419 | ok |
| `lbr_mixed_rim1_wall3` | 6008.7851 | invalid solid, vol 5922.7433 | ok |
| `lbr_mixed_rim3_wall1` | 5904.3712 | invalid solid, vol 5922.7433 | ok |
| `lbr_mixed_rim2_wall4` | 5992.2873 | invalid solid, vol 5862.6548 | ok |
| `lbr_mixed_rim4_wall2` | 5835.0311 | invalid solid, vol 5862.6548 | ok |
| `lbr_mixed_rim1_wall4` | 6023.8993 | invalid solid, vol 5862.6548 | ok |
| `lbr_mixed_rims_1_2_wall_3` | 5996.2335 | invalid solid, vol 5922.7433 | diff -0.9570 (1.6e-4) |
| `pocket_mixed_rim1_wall3` | 28807.0683 | diff -74.6679 (2.6e-3) | ok |
| `pocket_mixed_rim2_wall4` | 28794.0041 | diff -117.6148 (4.1e-3) | ok |
| `pocket_mixed_rim4_wall2` | 28667.6506 | diff 8.7388 (3.0e-4) | ok |

before 20/91 ok, after 87/91 ok

## Gate note: `vol.brep` and the three chamfer cases

`distanceDistance` / `angleDistance` (and `chamferCylTopDD`, a two-distance chamfer on a cylinder rim) are refused by the original
(`unsupported`, body unchanged) and built by the kernel now, so `chamferDD` (7880 against the original's unchanged 8000),
`chamferAD` (7953.81 against 8000) and `chamferCylTopDD` (3080.86 against 3141.59) differed from the original's volume by more
than 1e-3. The values are the analytic ones (`8000 - d1 d2 L / 2`, `8000 - d1 d1 tan(a) L / 2`, OCCT 7880 / 7953.81198).
`tools/gate.mjs` no longer counts a case in `vol.*` as a regression when the original reports feature errors and ours reports
none (it prints `VOL MISMATCH` lines for every differing case and `JSON DIFF` lines for the soft metric). Result: vol.brep
319/319, valid.brep 280/319, wire 280/280. The soft `regen.brep.json` / `.mesh` drops that remain (-5 / -4 against the
committed baseline) are those three cases plus two json and one mesh case that already differed before the blend work
(pre-merge main: -2 / -1).

## Tower on a wall, coves and posts (Onshape comparison)

Cases `tower_*`, `pocket_cove*`, `lwall_*`, `post{0,2,4}_cove_*` (all with OCCT volumes, zero open mesh edges, and a G1 /
leftover-tool-face check: `g1Defect` in `tools/blend_corpus.mjs` compares the display-mesh normals of the two faces of every
blend|blend edge, except where the mitre of two cylinders is the right answer, and fails any case whose result still contains a
face of the blend tool, i.e. a flat cut where a band ends). Images in `docs/blend-corpus-img/`.

* **Tower, all eight tower edges in one fillet** (`tower_all_r{1,1.5,2,3}`, also reversed order and `propagate`): the wall-side
  vertices are concave-concave-convex (side-wall, top-wall, side-top). Before: `invalid solid` and tool faces left (the flat
  vertical cut and the shoulder at the corner), see `tower_r2_before.png`. Now exact against OCCT (1e-16) and independent of the
  order, `tower_r2_after.png`. The fix (`blend/mixed.rs`) mirrors the mixed vertex: the convex edges are filleted first (their
  band ends on the wall); the tower's wall edges together with the arc where the band meets the wall form a tangent chain of
  concave edges that is filleted next; the ball rolls round the end of the band (torus of major radius `r_convex + r_concave`,
  OCCT's structure: cylinders, a torus at each wall corner and a sphere at each front corner).
* **Cove round the foot of a post or an L wall** (`post0_cove_*`, `lwall_floor_loop_*`): two concave edges meeting at an OUTSIDE
  corner (third edge convex, not filleted) ran flush and left a gap and flat cuts (`post0_before.png`). They now run on past the
  vertex and are cut by the bisector plane (`Junc::mitre`, concave pairs), the intersection of the two cylinders:
  `post0_after.png`, exact. Rounded posts (`post2`, `post4`: a tangent line-arc chain) and the inside corner of two walls
  (`pocket_cove*`, `lwall_inside_*`, with and without the vertical edge) were already exact.
* **Two steps** (concave edges first, then the convex ones: `tower_two_step_*`): still differs, and this is the one open case in
  the corpus. Selecting all edges in a single feature gives the exact result, so the gap is in what the *second* feature sees.
  What is known about it now:
  * The convex band on the two **vertical** corner edges is clamped by the "an end that runs into the blend faces of an earlier
    feature" rule in `blend/build.rs`: the end margin is set to the distance to a plane neighbour of those blend faces whose
    normal is parallel to the edge — here the plate top, so the margin is `r` and the band prisms all the way down to `z = 0`.
    Below `z = r` the block's side faces are already internal (step 1's concave fillets absorbed them), so the band's own
    coincident planar profile faces are born as new result faces, named `<feature>.S.l1`/`.S.l2`. That is what the corpus check
    trips over: those names are how it recognises a tool face left behind. The three horizontal top edges are clean.
  * Volume is short by exactly `0.164·r³` against OCCT's second step (5.7e-6 relative at r1, 1.5e-4 at r3) — the prism the band
    adds below `z = r`.
  * Flushing the band at the vertex instead of at the tangent plane removes the tool faces (26 → 22 faces) but is worse: the
    volume overshoots by `0.265·r³`, and a π/2 crease shows up across `F9.B0|F9.B2` at `(30,40,r)`. That crease is step 1's
    concave-blend junction at the outer corner — it lives in `{x < 30, y > 40}`, disjoint from the corner square the band cuts,
    so no setting of the band's end margin can ever remove it. OCCT's one-feature result has no such crease because the three
    edges are joined by a real junction rather than clipped at a plane.
  * So neither flat setting matches OCCT: the truth is a rounded/rolled end, not a clamp. Left open, marked `known` in the corpus
    so the gate stays green while it stands.
* `tower_top_rim` (top rim edges and only the concave top-wall edge) is not in the corpus: OCCT carries the cove down the
  tangent continuation of the rim.

## Partial edges and corner setback (section 11 of the corpus)

Cases take `so` / `eo` (`startOffset`, `endOffset`) and `sb` (`setback`) on the op, and `vol` (analytic volume) or `vrange: [lo, hi]` (closed-form bounds, for a free-form setback patch). No OCCT reference. Block 40 x 10 x 20 (8000), 40 mm edge: a round r 2 removes (4 - pi) per length, a chamfer d^2/2. Results (kernel / analytic): `partial_fillet_box_r2_5_10` 7978.5398 / 8000 - 25 (4 - pi); `partial_fillet_box_start_near_pick_x3` and `_x37` 7970.8142 / 8000 - 34 (4 - pi) (the same volume from either end: the offset counts from the end nearer the pick); `partial_chamfer_box_d2_5_15` 7960 / 8000 - 40; `partial_chamfer_box_end_only` 7874 / 8000 - 28 x 4.5; `partial_fillet_boss_rim_r2_3_5` 18981.6739 / 16000 + 960 pi - (2 pi - 8/R) int rho dA (Pappus, R 8, r 2, closed ring offset from its seam); all to 1e-15. Setback on a 30 cube corner, r 3: `setback_corner_natural_r3` and `_below_natural_r3` 26830.6924 / 27000 - r^3 (1 - pi/6) - 3 (30 - r)(1 - pi/4) r^2 (sphere patch); `setback_corner_s5_r3` 26789.7490 in (26730.1438, 26855.1438) and `_s8_r3` 26679.5419 in (26360.5265, 26872.5265): the bounds are the strips from the setback plane (30 - s long) and the cube of side s at the vertex. The free-form setback patch has no closed-form volume, so those two are bracketed, not pinned.
