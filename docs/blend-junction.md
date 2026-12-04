# A concave round across the faces of a rib that runs into a boss

Code: `crates/ck-ops/src/blend/junction.rs` (path `junction` in the blend dispatch). Tests: unit tests in that file
(`blend::junction::tests`).

## The selection

A rib stands on a plate and runs into a cylindrical boss. Its section has side walls, a curved top (a cylinder along the
rib) and perhaps a flat in the middle. Where it meets the boss, the picked edges on the boss face form a chain:

    boss / wall line, boss / curved top (a spline), boss / flat top (an arc), boss / curved top, boss / wall line

All are concave. Two neighbours meet at a vertex of three edges; the third edge is the crease between their two rib faces
(wall / top, top / flat). It is not picked and it is convex. The plate's edges under the chain's ends (plate / wall,
plate / boss) may be picked too.

Before, this was refused: three picked edges at the bottom vertices made it a "branching blend selection" for the
free-form builder; without them the station solve had no root ("centre did not converge"), because it measures the
distance to the nearest of the pooled faces on their untrimmed surfaces, and across a convex crease the next face's
surface, extended, lies in the void in front of the current one.

## What happens at a crease

**Rolling ball (pivot).** On a face the ball rolls touching the hub (the boss) and the face. When its foot on the face
reaches the crease, it pivots on the crease line, touching the hub and the line, until it lies on the next face. The
centre curve is tangent-continuous through this (the offset of a face and the tube of radius `r` about its edge are
tangent along a line), so the round is one G1 band of canal surfaces: run, pivot patch, run, ... A pivot patch has a piece
of the crease as one of its sides.

**Mitre.** The other answer, and the one the reference files of this part family hold (checked on the stored solid: a
wall round's area is that of its cylinder up to the cut with its neighbour, 103.067 mm2, not up to the crease, 88.457):
each round is continued past the crease on its own face EXTENDED, which is a legal place for the ball (it touches the hub
only), up to the ball that touches the hub and both faces, and the two canal surfaces are cut against each other. The
mitre runs from that ball's contact on the hub to the contact line of the round whose contact reached the crease nearer
the vertex. That nearer face grows a small facet above the crease, bounded by its own round's contact line, the crease
and the farther round's cut with the face's extension. When the crease is square to the hub (the base of a boss on a
plane) both contacts reach it in one point: no facet, and the pivot's patch would have a pole there.

The mitre keeps a little more material than the pivot (what no ball of the two extended families reaches; the pivoting
ball reaches more): 0.02 r^3 at a right-angled corner on a plane, 2.4 mm3 at a 70 degree crease at r 6.35.

Built: the mitre, where its facet is at least 0.01 mm high (or there is none and both rounds are exact cylinders or tori).
The reference files mitre even a 9 degree crease (NIST CTC 05, the block's curved top against its flat top: facet 0.021 mm
high; the flat's torus is 630.688 mm2 there, the mitred torus, against 626.966 for the torus up to the crease and a pivot
patch of 3.733). A chain built with facets under 0.15 mm (which could not always be told inside from outside by the
boolean) is checked as a solid (`check_solid`, no more validator issues than before); where it fails, the chain is built
again with the pivot at every crease whose facet is under 0.15 mm.

## Construction

1. **Chains** (`find_chains`). A crease joint is a vertex of three edges, two picked and concave on one common face (the
   hub), the third convex, not picked, between their other two faces. Chains are walked through crease joints; an edge
   that carries a picked edge on between the same two faces (the other arc of a circle the hub's seam splits) joins its
   run whether picked or not. Closed rings are not taken.
2. **Ends** (`end_at`). A chain ends flush on a plane that the hub and the face are both square to (a plate whose edges
   are not picked), runs on 1.5 r into the material where its edge runs into a wall (an inside corner whose third edge
   is concave: the neighbour's round then meets it in the ordinary concave mitre of two joined tools), or ends at a
   concave vertex of three picked edges over planes and cylinders: there the corner block of
   `concave_vertex.rs` (block minus ball) is joined first, and the band then ends flush on the block's plane through the
   ball centre, tangent to its sphere.
3. **Key stations.** At a crease, the ball `r` from the hub and from the face with its foot on the crease
   (`crease_station`). "Distance `r` from the crease" cannot be the third equation: the tube about the crease touches the
   face's offset along a line, so that system is singular at its root. The equation used says the centre's offset from the
   crease's nearest point has no component along the face across the crease.
4. **Stations** (`march`). Each piece is marched from its first key station to its last along the centre curve's own
   tangent `(c - a) x (c - b)`: predict a step along it, solve the centre on the plane through the prediction square to
   the tangent (Newton on the two distances and the plane, exact normals for planes and cylinders, closest point for
   other surfaces), halve the step when the tangent turns more than 20 degrees. The picked edge's parameterisation is
   not used at all.
5. **Fit** (`refine`). Stations are added until the fitted contact curves are within 1.2e-5 mm of their supports and the
   middle of the fitted arc within the same of the ball.
6. **Tool** (`build_tool`). One closed shell: per piece the blend patch and the faces of three legs that run into the
   material (as the strip tool of `freeform.rs`), consecutive pieces sharing the section between them, a planar cap at
   both ends. It is joined to the body in one boolean. The imprint is told the contacts: none between a patch and the
   faces it is tangent to, the contact curve where a leg crosses its face, and along a pivot the crease itself (patch and
   leg both meet the two faces beside the crease there and nowhere else; the imprint merges the cut with the body's own
   edge).
7. **Mitre** (`find_mitre`, `wedge_fit`, the `Wedge` part of `build_tool`). The ball on the hub and both faces by Newton
   on the three distances; each round's stations from its crease station to that ball; for each of 33 fractions of the
   nearer round's section, the parameter where its point enters the farther round's tube (bisection on the distance to the
   farther family's nearest ball, itself a station solved on the plane through the point). The two patches are fitted
   through rows that run from the section at the crease to the mitre points: straight in the nearer round's own
   coordinates, a Coons blend in the farther round's (its side at the crease follows the cut with the nearer face's
   extension; a section can cross that extension twice, the cut is the crossing at its far end). Where both rounds are
   exact (plane and plane: a cylinder; plane and a cylinder square to it: a torus; cylinder and a plane along it: a
   cylinder) the faces carry those surfaces and the fits only give the edges. In the tool a mitre is two patches, the
   facet (on the nearer face's own surface) and five faces that close it in the material; it shares the sections at the
   crease with the runs beside it.
   **One face per round.** A run whose round is exact (the cases above) carries that surface; a free-form run with a mitre
   beside it is fitted once more over its own stations AND the mitre paths' stations beyond its ends, and carries that
   surface. Each patch of a mitre takes the surface and the name of the run on its side, so that the boolean fuses them,
   and what it does not fuse is merged after it (`merge_round_patches`: the shared edges dropped, the loops traced
   again). The round is then one face from mitre to mitre, as in the reference files (NIST CTC 05 Fillet1: the floor
   rounds round a boss are 8 faces, 568.0463, 1573.0527, 288.5418, 889.5620 mm2 and a 1377.3724 torus, each equal to the
   file's; the rib rounds a 103.067 cylinder, a 407.114 free-form face and a 630.687 torus per side).
8. **Rest.** The other picks (the plate's edges, anything else in the selection) are built by the ordinary path on the
   result; their rounds end on the corner blocks' planes.

Names: a run's face is `B<k>` of its lowest pick (with the mitre patches merged into it); pivot patches, the patches of a
mitre beside a run that has no surface of its own, and corner spheres are `V<n>`.

Any failure returns `None` and the selection goes on to the builders that took it before (which refuse it).
