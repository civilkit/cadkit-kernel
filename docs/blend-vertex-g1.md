# G1 corner patch for three rounds of different radii

Code: `crates/ck-ops/src/blend/corner_patch.rs` (the patch), `corner.rs` (`setback_corner_tool`, `g1_tool`,
`auto_setback`), `rounds.rs` (where the rounds stop and the fallback). Tests: `crates/ck-model/tests/blend_vertex_g1.rs`,
unit tests in `corner_patch.rs`.

## What changed

Three selected rounds meeting at a vertex of three planes:

| case | before | now |
|---|---|---|
| equal radii, natural setback | sphere patch `V<k>` | unchanged |
| different radii, no `setback` | the rounds end in a mitre, warning `cornerNotTangent` (50 to 100 degrees) | G1 setback patch, three faces `V<k>`, `V<k>b`, `V<k>c`, no warning |
| `setback` larger than the natural one | one harmonic patch, tangent to nothing (G0) | the same G1 patch at that setback; the harmonic patch stays as the fallback |

Convex and concave (all three edges concave, a pocket's inner corner) corners; square, drafted and sloped walls.

## Construction

1. **Setback.** The rounds stop on the planes square to their edges at the setback `s` (the tools get `CornerTrim`s
   through `vp + s u_i`, the same mechanism the oblique sphere corner uses). Without a `setback` field `s` is the smallest
   the largest ball allows plus 5 %, 25 %, 50 % or 100 % of the largest radius: the first at which the patch below can be
   built and stays behind the three faces.
2. **Hexagon.** Each round ends in an arc (from its spring point on one face to the other). On each face the two rounds'
   end points are joined by a rational quadratic tangent to both spring lines (control point where the spring lines cross),
   so every hexagon corner is square. A straight chord (what the earlier harmonic patch used) meets the arcs at a slant;
   then the cross-boundary twists at the corner cannot agree and the patch bulges out past the face (seen as 4e-3 to
   1e-2 mm with radii in ratio 3).
3. **Patch.** Three four-sided pieces about a centre `C` (on the ball of the mean radius, toward the vertex; deeper when
   needed), split by cubic seams from `C` to every other hexagon vertex (the other alternation is tried too). Each piece is
   a bicubically blended Coons patch with Hermite cross-boundary derivatives and Gregory's rational twists (Gregory 1974;
   boolean-sum form as in Barnhill, Brown and Klucewicz 1978). Cross derivatives lie in the cylinder's tangent plane along an
   arc, in the face plane along an end curve, and in one tangent-plane field shared by both pieces along a seam, so the
   continuous patch is G1 everywhere. Their lengths follow the distance across the piece away from the corners (a long arc
   next to a short end curve otherwise overshoots). Written from the papers; no code from another kernel.
4. **Fit.** Each piece is sampled on a grid crowded toward its corners (smootherstep spacing; Gregory corners bend fastest
   there) and interpolated by a bicubic B-spline, refined (17 to 65 samples a side) until the sides are within 5 % of the
   tolerance and the normals along the sides within 2e-4 rad. The seams are the fitted pieces' own iso-curves.
5. **Tool.** Outer planes, the setback planes through the arcs, on each face the extrusion of the end curve along the face
   normal, and the three pieces; cut from (or for a concave corner, joined to) the body whose rounds stop at the setback.
   The pieces are hooked out of the intersection (they only touch the body along their boundary).

If the patch cannot be built or the cut does not give a valid solid, the whole selection is built again without trims
and the corner keeps its mitre and `cornerNotTangent`, as before.

## Measured (native, fast profile)

| part | volume | reference | G1 across the patch's edges |
|---|---|---|---|
| 30 mm cube, radii 3 / 4 / 5 | 26687.5359 | OCCT 26687.3950 (5.3e-6; the mitre was 2.0e-4) | under 1e-4 degree |
| pocket inner corner, radii 1 / 2 / 3 (concave) | 28835.2477 | OCCT 28835.7954 (1.9e-5; the mitre was 6.2e-5) | under 1e-4 degree |
| cube 2 / 2 / 3, cube 1 / 3 / 1.5, drafted (5 degrees) 2 / 3 / 4, sloped wall 2 / 3 / 4 and 4 / 2 / 3 | fine-mesh integral within 6e-6 | between the corners of the smallest and the largest radius | under 1e-4 degree |

OCCT builds its own corner patch, so its volume is a reference for the order of magnitude, not an identity.

## NIST CTC 05 and FTC 07 (not unblocked by this)

Reproduced on the staged history documents. Neither refused fillet is a three-round corner of planes:

* **FTC 07 Fillet1** (r 3.048, 12 edges). The four bottom corners (three planes, drafted 1 degree) build as sphere corners.
  What fails is the drafted vertical corner edge, which meets the slanted thin-cut edge at a 4-valent vertex with a kink
  of about 20 degrees and two edges that are not picked: alone it fails the extent check (its round runs on past that
  vertex); the slanted edge alone gives open edges. An end condition at a kinked 4-valent vertex, not a corner patch.
* **CTC 05 Fillet1** (r 6.35, 29 edges). Refused at the four vertices where the top plane, a boss wall and the part's big
  cylinder meet: the arc (top/cylinder) and the wall/cylinder line are convex, the wall/top line is concave. A mixed vertex
  with a cylinder, which `torus_corner::fillet_mixed_curved` does not take.

## Follow-ups on branch corner2 (the NIST blockers)

* **Concave plane-plane-cylinder corner** (CTC 05's plate / rib wall / boss vertex). `find_cyl_corner` now also takes a
  corner whose three edges are all concave; `cyl_corner_geom` puts the ball in the open (`r` above both planes, `rc + r`
  from the boss axis) and the block is pushed into the material (on the cylinder side by its sag over the block too), then
  the block minus the ball is joined. Tests: `crates/ck-model/tests/blend_cyl_corner_concave.rs` (one corner at r 2, 3, 5,
  both ends of a rim arc, a rib right across the boss at r 2 and 6.35; each round alone against an independent quadrature
  of its section, to 1e-5; the corner's share of the volume scales as -0.107 r^3). On the real CTC 05 body the corner builds
  alone, but Fillet1 as a whole still does not: its rib/boss junction ring has B-spline edges, so the selection goes to the
  free-form builder, which refuses ("concave chain end is not on a planar face"), and the analytic corners are never reached.
* **Kink at a 4-valent vertex** (FTC 07's drafted corner edge into the flared thin-cut faces). A straight convex round that
  ends at a vertex where an edge left sharp is concave now gets a retry with that end flush (`KINK_FLUSH`, after the
  ordinary build failed). Test: `crates/ck-model/tests/blend_kink_vertex.rs`. On the FTC 07 repro Fillet1 now builds valid
  (volume 1727386.499, the file's 1727384.484; the replay's fallback moves on to Fillet2) in 0.2 s. It took 31 minutes
  before the tessellation fix below.
* **Nearly flat ellipse edges** (ck-tess `curvature.rs`). The slanted rounds' spring lines are ellipses of extreme
  eccentricity (a plane meeting the round's cylinder a degree off its axis). Ellipse sampling took its step from the
  curvature at the ends of the major axis, so a 13 mm edge got the 100 000-sample cap, its faces meshed at 470 000
  triangles and the joint guard's crossing check ran for half an hour. An ellipse that would take more than 1000 uniform
  segments is now sampled by chord and angle bisection; ordinary ellipses keep the pinned uniform count.
* **CTC 05, the rib/boss junction ring.** Even without the plate corners the ring cannot be rounded: the ring alone is a
  "branching blend selection" for the free-form builder, and its B-spline links alone (rib top cylinder against the boss)
  fail with "centre did not converge" after 14 s. That free-form junction, not the corner, is what blocks CTC 05 Fillet1.
* **Reference integrals.** On these coves the fine display mesh and the ray-containment integral disagree with the B-rep
  by up to 20 mm3, while closed-form section quadratures agree with it to 1e-5: those two tools are not reliable
  references for thin coves and tori.

## NIST FTC 07 past Fillet1

* **Kink, rolling-ball result.** Near the kink vertex the body is the union of two wedges, `W` (the base's corner) and
  `U` (the flare's), and the concave waist edges span a plane `P` that separates them (`W` holds `U` below it, `U` holds
  `W` above). Rounding both convex edges by the rolling ball gives `W` and `U` each rounded along its whole edge line, and
  their union. In the kink retry each tool now runs on past the vertex and is cut by `P` (`rounds::kink_waist_plane`,
  `KINK_WAIST`): exact but for a thin piece next to the waist edges that the flare's round keeps below `P` (0.0116 mm3 per
  corner at r 3.048 and a 14 degree kink, a small planar face on `P` instead). Checked against a grid integral of the
  opening (difference with the flush ends 0.496 mm3 per corner, four corners 1.985 against the measured 2.015). FTC 07
  Fillet1: 1727386.499 (flush) -> 1727384.435, the file 1727384.484. Subtracting the partner's rounded wedge from each
  tool instead (exact) was tried: the boolean leaves slivers along the waist, so the plane cut stays.
* **Ends on a leaning spring line** (`ends::spring_line_end`). A straight round whose end lies on the spring line of an
  earlier round (one of its faces rolls on into that round's cylinder) where the spring line is not square to the edge
  (a drafted wall): the flush end left a sliver against the spring line; the tool now runs on a little and is cut by the
  plane through the spring line square to that face. FTC 07 Fillet2 (the waist rounds, ending on Fillet1's corner rounds)
  builds: 1727390.215, the file 1727390.481 (the file also rounds on along the curved waist past the spring line).
* **Concave end at a smooth curved run-on.** A concave round whose wall rolls into a curved face (a variable cove) whose
  boundary leans back over the edge ends where that boundary first comes within the leg (from ftc07f2).
* **Oblique concave corners** of three planes get the ball-centre trims in a retry, and a trim no longer reaches an edge
  from a collinear corner further along its line (the mirror corner across the part).
* **Free-form feet.** A ball-centre foot on a plane of a set that mixes planes and curved faces is taken inside its face
  when another face of the set gives one (`freeform::foot_set`): the floor round along the foot of a variable cove now
  converges.
* **Concave round standing at a slant on its floor** (a drafted groove's corner edge): runs on into the floor and is cut
  by its plane (FTC 07 Fillet4 adds the file's 64.272; it left eight square caps of 3.04 mm2 before).
* **FTC 07 after these** (staged replay, native): equal prefix 23 -> 26 (Fillet1, Fillet2, VarFillet1 now the file's
  solid within the check). Open: Fillet3 builds but adds 10.48 mm3 more than the file's 515.106: the file's Fillet3 also
  rounds the tangent chains floor | variable cove and cap | cove (16 spline faces), which the reader reads as corner
  patches. Picked, the selection is a "branching blend selection" for the free-form builder (straight and curved links
  with three-edge corners at the chain ends); the chain alone fails at its ends ("the section does not clear the end
  plane"). Fillet5 (r 0.4318, 24 edges) is refused the same way ("concave chain end is not on a planar face", on
  VarFillet3's spline). A mixed analytic and free-form build of one selection is the missing piece for both.
