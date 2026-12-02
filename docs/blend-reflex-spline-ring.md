# Rim round at a reflex corner of a mixed spline / line / arc outline

Status: not built. The in-place builder (`crates/ck-ops/src/blend/spline_rim.rs`) declines the ring with the dispatcher
reason `reflex corner` (see `CK_BLEND_DEBUG=1`), and the general free-form path then builds an invalid result (code
`blendResultInvalid`). Pinned by the matrix row "reflex corner (L outline with a spline edge)" in
`crates/ck-model/tests/blend_closed_ring_general.rs`, which flips to a build when this lands. The same layout is the
third-party issue with a pad whose outline mixes spline and straight edges and has notch corners (the panic that issue
showed in an older build, an out-of-bounds index on a quadratic rim piece, is already fixed on main).

## Where it stops

`apply_ring` classifies each ring vertex: `Join::Smooth` (same offset normal on both sides), `Join::Sharp` (a convex corner:
each edge leaves on the inner side of the other's wall; the two offset curves meet at `offset_meet` and the two strips cross
along a mitre crease), `Join::G1` (the smooth corner patch of `corner_g1.rs`). A vertex where `tgb.dot(na) > -1e-9 ||
tga.dot(nb) > -1e-9` is reflex and returns `nm("reflex corner")`.

## What the construction needs

At a reflex outline vertex the inward cap contact offsets of the two edges do not meet: they run on past the corner and
cross (it is the convex case with the roles of "gap" and "overlap" exchanged). The result the reference engine gives
(`docs/blend-reference-petal.md`, and `rim_reflex.rs` for line + arc) is: both strips run on past the vertex and the blend
surface in the corner zone is the higher of the two, so the two blend faces meet along their intersection curve, which runs
from the point where the two cap contact lines cross down to the wall edge at height `H - r`. No corner face. In detail:

1. `offset_meet` for the reflex side: the parameters `(ta, tb)` where the two OUTWARD-extended cap contact curves cross
   (the inward offsets cross on the far side of the corner, on the material side). A Newton solve on two curves, the
   same as the convex one with the sign of the offset on one side flipped; the swallowtail guard (`find_fans`) applies.
2. Each strip is extended past the vertex to its crossing parameter (a spline link is extended along its own end tangent
   or by clamped knot insertion; a line is trivially extended; an arc along its circle).
3. The intersection curve of the two strip surfaces in the corner zone. For walls square on the cap and a circular section the
   height of a round at plan distance `d` from its wall is one function of `d`, so the curve is the set of plan points at
   equal distance from both walls: for a line/line corner the bisector, for a spline link it is the locus
   `dist(p, wall_a) = dist(p, wall_b)`, sampled and interpolated (the mitre code in `Miter.xs` already does this for convex
   corners, with `uv` on both strips).
4. Trim both strips to that curve (`Miter` already carries `uv` per strip), cap vertex = crossing point, wall vertex at
   `H - r` on the vertical edge, and close the shell exactly as the convex mitre does but with the intersection edge
   convex-to-the-outside of the corner (the dihedral at the crease is concave in the material, so the crease edge is a
   concave edge between two blend faces).
5. Zone limit: as in `rim_reflex.rs`, the construction needs both edges to leave the vertex at least 90 degrees apart
   (an obtuse reflex corner); a sharper one reaches past the wall planes and needs the walls clipped as well.

Estimate: 3 to 5 working days for lines, arcs and splines with obtuse reflex corners (mostly step 3 and the shell
closing); sharper corners another 2 to 3 days. Tests needed before it lands: the L-outline row (build + validate + volume
sign), a spline/line/arc mixture with two reflex corners, a chamfer variant, the obtuse-angle limit refusal.

## Survey result that goes with it (28 Nov 2026)

Rows added to the matrix show the builders agree where they overlap. The one disagreement left is a junction or rim round
taller than the wall (r12 on a 10 mm boss): the circle, rounded-rect and ellipse bosses build (analytic / free-form paths), the
spline boss is refused by the in-place builder (`blendTooLarge`, wall height). A fall-back to the free-form path was tried and
does not help: the free-form chain for the spline junction is open ("3 links, closed=false", then "concave chain end is not
on a planar face"), so the fall-back cannot build it either. Making the free-form chain closed over the seams of a split
spline wall is the precondition for that case. The 3, 5 and 9 mm junction rows on the box base are not disagreements: the
spline boss sits 2 mm from the base edge, so the round runs off the base top.
Also found: an elliptic boss rim at r9 is refused only after about 100 s and at r12 after minutes (free-form size search).
