# Blend notes

## A corner of three picks beside a free-form round: the exact corner or a refusal, never creases (2027-01-02)

One fillet of every rim of a wedge with rounded thin corners gave a valid body with no warning, in which the three rounds at each
box corner had run into each other: six creases of 60 degrees, 0.22 mm proud of the ball's sphere at r 1. The rim of the sloping
face runs over the corner rounds along ellipses, so it takes the free-form builder; its straight edges came within 5 r of the
straight edges of the next rim, so `pick_groups` (`rounds.rs`) put both rims in one group and the free-form builder got the box
corners too. It has no patch for a corner: the whole selection failed (`branching blend selection`), and the retry that builds
each smooth run on its own (`split_sharp`, `freeform.rs`) let the runs cross. Before the sloping rim built at all, the retry failed
too and the fillet was refused.

- **Grouping.** A run of analytic picks with a corner of three or more no longer joins a run with free-form picks that it does not
  touch. The analytic builder makes the corner's sphere, whatever the order of the picks.
- **Order.** Free-form groups are built first (an analytic group before them cuts up the walls their builder judges by), except
  that a group with such a corner whose rounds come near the free-form group's is built before it. Both run over the same corner
  rounds. After the sloping rim's round has cut a corner round of R, the analytic rounds of r from about R / 2 up did not close,
  or closed wrong without an error, by the order of the picks: end faces with no mesh (R 3 r 1.5, R 2 r 1.2, R 4 r 2), 16.8 mm3
  too much (R 2 r 1), creases (R 3 r 1.5). Before it they close at every radius tried. (The sloping rim's own round still
  depends a little on the order of its picks, by where it starts: up to 0.037 mm3 and a kink at a joint, for that rim alone too.)
- **Guard.** A split build that leaves a crease (over 2 degrees) between two of its rounds at a corner of three or more picks is
  refused as `branching blend selection`, with the corner in the hint. Such a corner on the sloping rim itself is refused this way.
- **Left as they were.** The mitre of two picks beside an edge left sharp; chamfers; and the corner of two end edges and the
  helical edge of a twisted extrusion (issue 67), which has no patch builder: its three mitres are creases of 50 to 65 degrees at
  twists of 5 to 30 degrees, where the plain extrusion has the sphere.

Test: `crates/ck-model/tests/blend_corner_beside_slope.rs`, against Steiner's formula for the part with every edge rounded.

## Fillets added one after another at one corner (2026-12-25)

A tool per edge stops flush where its edge ends, so rounding the three edges of a box corner in separate features left a
step and part of the earlier round standing (a valid body with slivers, no error), where one feature with all three
edges gives the rolling-ball corner. Every order was wrong.

The regen still has the body from before the earlier fillets, so the corner is now built as if its edges had been picked
together (`features/fillet_union.rs`). The executor keeps a "run" of plain fillets: the body before the first of them
(shared, `Rc`, by every state of the run and counted once by the regen cache), the edges each one rounded on that body
(with their radii), and which of them are rounded together. A fillet whose picks complete a convex corner of that base
body (every edge at one of its vertices is convex and rounded by the run, some by an earlier fillet of it) puts the
fillets with an edge at that corner in one group, with every group one of them is already in. Only those are rounded
together: a fillet of the run that meets none of them at a completed corner stays as it was built (a two-edge junction
elsewhere keeps its open tangent end).

The run is built once, at its last fillet (the next feature the regen runs, with `upTo` and rollback, is not a plain
fillet): from the base body, each group as one fillet (where its first fillet stood), each edge with its own radius, and
every other fillet of the run on its own, in their order. The rounds of each fillet get that feature's id and numbers
back (`B<k>`, by pick order), and the corner balls belong to the fillet that completed the group. Before the last fillet
the fillets are built as they always were, so a run costs its fillets plus about one feature with all their edges, not a
rebuild at every corner (`rounding_edge_by_edge_costs_a_small_multiple_of_one_feature`: the box's twelve edges one per
feature, equal and mixed radii, 1.8 times the work of one feature; a hexagonal prism's top and vertical edges taken
alternately, 2.7 times). A fillet that fails on its own but completes a group is built with the run instead, and a run
that ends at a fillet that cannot join it (or fails) is built first.

Anything else is built as it always was:

* a fillet with options (a type other than constant radius, a profile, offsets, setback, smooth corners), and any feature
  between the fillets that changes the body (it ends the run, even one that fails or changes nothing);
* picks that are not edges of the base body (an edge of an earlier round, a propagated chain through one), or an edge
  the run rounded already; a pick on a piece of a face that a fillet of the run split or trimmed (`F3.S.e2~1`, as the app
  picks on the body as it is) is the base edge between the same two faces that its point lies on, when there is exactly
  one such edge (never another edge);
* a corner of concave edges only, and a convex and a concave edge rounded with the corner's third edge sharp, in either
  order (see "Every split of a corner" below; both with `filletCornerStep`);
* with `propagate`, a fillet whose tangent chain runs on along the rounds of earlier convex edges
  (`rounded_fillet_propagate`): built as before;
* a body of several lumps.

When the build of the run fails, comes out less valid than the base body, loses a round's name, or takes more than its
share of work (20 times what the run's fillets took on their own, at least 2,000,000 work units: a work count, the same on
every machine), the run stays as it was built, with the warning `filletCornerStep`. When the feature's or the regen's time
limit runs out while the run is built, the fillet stops with that limit's error, as any feature does, rather than stay
as it was built (which would make the shape depend on the machine's speed; the regen cache does not store such a state).
A fillet that would take a run past 48 edges starts a new run, and the run before it is built first. A warning
the group's fillet gives (`cornerNotTangent` at a corner of unequal radii) is given as it is: it is the corner one
feature gives.

Every split of a corner (2026-12-26, `blend_fillet_split_table`): a box's outside corner (three convex edges) and a
step's corner (a block standing on a lower one: two concave inside edges `h`, `v` and the lower block's rim `c` that
ends at them), every split of all three edges and of each pair into ordered features, against one feature with the same
edges. A corner of two concave edges and a convex one, all of them rounded, is rounded as one fillet in any order and
split (the rim first used to leave the wall's round rolling along the rim's round, silently unlike the one feature,
which rounds the corner with a torus); so are the step's two inside edges with the rim sharp (`v h` came out 15 faces
against 13). A corner of one concave edge between two convex ones is rounded as one fillet only when the concave edge
was rounded first: rounded after the rim, the wall's round rolls along the rim's round, which is what the reference
engine gives (`blend_table`, `daisy-*-rim-then-wall`, twelve cases that one fillet would move off the reference, and
`blend_inplace_proto`'s bracket), so that order stays as built, without a warning: it is the intended part.
An edge that `propagate` adds along a round of the run is left out of the run (one fillet from the base body builds that
corner); a fillet that loses such an edge joins the run only where it completes a corner with a concave edge.

What still differs is never silent. A convex and a concave edge, the corner's third edge sharp (`c h`, `c v`, `h c`,
`v c`, the base edge of a boss and a vertical edge at its end), stay as built, with `filletCornerStep`: built one after
the other they leave part of a tool standing (the boss's base edge then its vertical edge leaves the cap `G2.C0`). The
part they should give is well defined, but our one fillet of such a pair is no sound reference either: it depends on
the order of its picks (`ch` 15 faces, `hc` 14, different volumes) and leaves a face of its tool standing (`G1.C0` on
the boss; on the step, the convex edge first, a plane meeting the rounds at 180 degrees). That is a bug of the
one-fillet build, not of the run; until it is fixed the run does not round such a pair together.
When the members of a run meet at a vertex they are not rounded together at (these aside), the run's last fillet gets
`filletCornerStep`. With `propagate`, a pair's later fillet follows its tangent chain through the earlier round on to
the corner's third edge and gives the one-feature corner of all three edges (as before), and a later pick that an
earlier chain took is `missingEdge` (as before; `v c h` also gives `blendRanOffFace`).

Where a fillet built on its own after the others already gives the run's part (the same volume and face count), that
part is kept, with the names each fillet gave its faces, and no warning: a tangent chain round the foot of a boss whose
vertical edges an earlier fillet rounded gave the same solid as the run with its faces renumbered, which would have
moved saved references (`boss_foot_after_its_vertical_edges_keeps_its_names`). This is decided when the fillet runs,
not only at the end of the run: a fillet whose `propagate` chain left out edges along earlier rounds and closed a corner
with them is compared with the run built again at once, and where they are the same part the run ends there as built,
so a fillet that follows (a corner of the plate, the top arc of a vertical round) neither renames its faces nor warns
(`boss_foot_then_another_fillet`). The run's last fillet is compared the same way at the end of a run with a group.
That costs one more build of that fillet, or of the run; a lone fillet does no more work than before.

Two convex edges of a three-edge corner in separate fillets, the third edge left sharp, are a corner too (2026-12-26):
the later round stopped flush where the earlier one began, a lip over a ledge or an open tangent end, where one fillet of
both mitres them. They are now rounded as one fillet, in either order and with different radii (with the one fillet's
`cornerNotTangent`); a pair the one fillet refuses stays as built, with `filletCornerStep`
(`two_edges_of_a_corner_in_either_order`, `two_edges_of_a_corner_with_different_radii`). A vertex of more than three
edges needs all of them rounded. Two concave edges with a concave third (a pocket's corner) stay as built, now with
`filletCornerStep`: one fillet of two concave edges matches on a square pocket, but at a drafted pocket's corner rounds
the run left part of a tool standing (`concave_floor_edge_ends_on_drafted_corner_rounds`). `convex_top_edge_ends_on_leaning_spring_lines` now has a hole between the corner rounds
and the top edge, so it still pins the open tangent end of a fillet built on its own.

Picks made the way the app makes them (2026-12-27, `blend_fillet_app_picks`): each fillet's edges picked on the body
as it is before that fillet, with the app's tangent chain on and off, at four corners (a box, a step, a block flush on a
plate's corner, a boss on a plate), every ordered split, equal and unequal radii. A pick on a trimmed piece of a face is
traced back to its base edge (above), and the end arc of an earlier round that the app's tangent chain stored with a
fillet's picks is left out where one fillet of the run's edges builds that end itself: an edge of a round of the run that
tangent propagation from the fillet's other picks reaches, touching one of them of the same radius (as the same edge found
by `propagate` is left out). Both are used only where the fillet then completes a corner the run rounds as one fillet,
with fillets in no group yet and no pick on a round from before the run; otherwise the fillet is built as it was. On the
step this gives the one-fillet part for `h v c` (before, three faces of the rim's tool stood: 17 faces against 15) and,
with the chain on, `h vc` and `v hc` (before, a tool cap standing, or `blendOverflow`).

A corner that does not finish cleanly says so (2026-12-27): after a fillet, `filletCornerStep` (with the parameter
`toolFaces`) when a face of a fillet's tool (its cap `G3.C1`, or a straight side of its section `G3.S.l1`) stands in the
part that did not stand before it, where the fillet meets another fillet (their faces share an edge). Not checked: a
fillet that meets no other fillet (one feature's own result, as before), the caps of a fillet with `startOffset` or
`endOffset`, a fillet whose selection stops part of the way along a tangent chain of plain edges (its round ends there
with its cap, as the user chose), a concave fillet whose `propagate` chain runs on along earlier rounds, a member of a run
that meets the others only at corners rolled as the reference engine rolls them, and a body the run builds again later
(its fillets built on their own meanwhile; the run's last fillet is checked once the run is built). A warning whose tool
faces a later fillet removed is taken back. With no tool face standing, a round of a later fillet whose edges carry on
along the end of an earlier round (an edge on that round among its picks: the app's tangent chain) and that meets that
round with a jump in normal of more than half a degree gets `filletCornerStep` too: a later round larger than the earlier
one meets it in a crease where OCCT and SMLib roll a smooth corner patch. A warning only: the part is unchanged. Checked
on `blend_fillet_app_picks` (no row with a tool face standing and another part than one fillet says nothing), every
fillet test and the gate's parts and blend corpus (no new warning there). The daisy and L bracket `rim-then-wall` cases of
`blend_table` warn: their wall round's cap `F90.C1` stands where the reference engine rolls the corner (15 of the 27 are
off its volume, the rest within tolerance with the same sign).

A spline rim rounded before the vertical edges of its corners (refused by name before, `blend_spline_corner`) now gives
the corner the two in one feature give.

The run is part of the executor's state and of the regen cache snapshots, so a regen continued from the cache builds what
a cold one builds; suppressing or editing either fillet rebuilds from that feature on as any edit does. The state after a
fillet depends on one fact about the features after it: whether the next feature that changes the body (passing over
sketches, planes, axes, connectors and suppressed features, within `upTo` and `rollback`) is a plain fillet. That bit is
part of the fillet's regen cache key (`fillet_union::run_ends_after`, used by `regen_cache::chain_keys`), so adding a
fillet after the last one, or suppressing, deleting or replacing the fillet after it, or rolling back to it, builds that
fillet again instead of reusing its state from where the run ended (or went on) there.

## The end of a concave edge left sharp: the rolled-ball corner, not a mitre (2026-12-23)

Two equal convex rounds that meet where an unpicked concave edge ends (the top edges of an L at its inside corner) used
to run on past the vertex and meet in a mitre. A rolling ball swings round the concave edge's line instead, so the two
rounds are now joined by a part of a horn torus (`blend/horn_corner.rs`, face `<id>.H<i>_<j>`,
named by the two rounds `B<i>` and `B<j>` it joins): for a right-angled L with
radius r, `(1 - pi/4)(5/3 - pi/2) r^3` more volume than the mitre at each such vertex. This is the default.

It applies to a constant circular radius (with or without `propagate`) with no offsets or setback; a vertex of three straight edges
between planes; and a concave edge square to the face the two picked edges share. Selections that also pick a concave
edge elsewhere keep their own builders. The mitre also stays when the second blend the joint needs does not fit the
feature's budget, when the sliver is within integration noise (a very small radius on a large body) or when the joint
does not build to its closed form. The second blend runs on the budget's clock, so a machine near the feature's time
limit may keep the mitre where a faster one rolls the corner.

Saved references: every face of the mitred body keeps its name (a joint that would lose one is not taken). What no
longer resolves is the mitre's crease, the edge between the two round faces `<id>.B<i>` and `<id>.B<j>`, and its two
vertices. New edges: each round against `<id>.H<i>_<j>`, and that face against the shared face. The spring edges of the two
rounds on the shared face now end on the planes through the old vertex, so they are shorter by r. Wire `#n` edge
ordinals shift on a horned body (the joint is cut after the in-place numbering).

Release note: Fillets now roll the ball round the end of a sharp inside edge instead of mitring the two rounds there;
references to the old mitre crease need to be picked again.

## NIST CTC 02: the exact joint of a straight round and an arc's round; the tower foot on a drafted wall (2026-12-05)

- **Exact joint.** Where a straight round ends on the spring line of an earlier round that is not square to its edge, and the chain
  goes on along the elliptical arc where that round meets the face (`mixed::staged_arcs`), the G1 joint of the two rounds is the
  straight round's circular section square to its edge through the ball centre whose foot lies on the spring line: there the ball
  touches both planes and the earlier round (`ends::spring_line_junction`). Both tools are now cut by that plane first; the plane
  through the spring line square to the wall is the fallback. The file's own faces confirm it: CTC 02 Fillet1's straight rounds have
  the file's areas (5249.003 vs 5249.0028; were 5.6 mm2 larger), its kink patches 688.101 (file 688.108; were 676.83), the feature's
  volume change is 0.14 mm3 off (was 0.53). The same construction gives the file's contact points at the tower feet of Fillet3 to
  1e-3 (529.5744 round: z_min -38.079, x_min 248.670, y_max 39.498).
- **Tower foot on a drafted wall (Fillet3, open).** Two concave edges (wall-side, wall-bottom) and the convex edge between the
  tower's side and its bottom, all picked, the wall drafted 2 degrees and the tower too: the file has a 294.07 mm2 spline patch
  (the ball rolling on the wall and the convex round) between the two straight concave rounds. The kernel's tower path
  (`mixed.rs`, taken when the selection has curved picks elsewhere, as Fillet3 has) rounds the convex edges first with a square end
  at the foot vertex, so the round does not end on the wall; stage B then leaves stage-A tool faces and runs the foot rounds on to a
  mitre (+2298.6 mm3 over the file for the 8 feet and 4 inner corners, 506 faces vs 437). Cutting the convex round by the wall
  (`analytic::CONVEX_END_ON_PLANE`, as for the inner kink corner) plus the exact joint builds one foot of a tower exactly (529.5788 /
  1694.4129 / 1090.9788 / 294.0646 vs the file's 529.5744 / 1694.4129 / 1090.9794 / 294.0681) but not the other: the joint's circle is
  tangent to the wall at the ball's contact, and the free-form tool's imprint, welded at the loose free-form tolerance, merges about
  0.14 mm of it into the wall (an edge used by three faces), or the arc tool's rail misses the spring line's split point by 0.01 mm
  (open edges). Which foot closes changes with the run-on station spacing: not a fix. It needs the joint imprinted from known curves
  (the joint circle and the rails ending exactly at the spring line's split points) or the patch spliced in place. One chain of
  lines and arcs through the free-form builder refuses (`centre did not converge` where the ball changes from the plane to the round).

## NIST CTC 02 rounds: drafted pocket floor, mixed kinks, groups, fast refusals (2026-12-04)

- **Planes a hair off parallel.** A concave round's tool face on a drafted wall turned 1.6e-12 rad against the wall about
  their shared end line. `ss::plane_plane` treats only |n1 x n2| < 1e-12 as parallel, so the pair was cut in a line, the wall
  was never imprinted with the tool face and its strip stayed (open and non-manifold edges). `ss::near_coincident_planes`: normals
  1e-12 to 1e-9 apart and within tol / 2 of each other over the pair's box are coincident. CTC 02 Fillet2 (R6 round the floor of a
  drafted pocket with 6.43 corners: tori with the tube wider than the ring) then builds with the file's 12 face areas.
- **Mixed kinks, both kinds, drafted.** `mixed.rs` now takes the outer (concave corner edge between convex feet) and inner (convex
  corner edge between concave floor edges) vertices of one kink in one selection. The inner corner round is cut by the floor
  (`analytic::CONVEX_END_ON_PLANE`). On drafted walls the arcs where the corner rounds meet the floor are ellipses: the straight
  picks go first, then the arcs alone through the free-form builder, each tool run on a little and cut by the plane the straight
  round beside it was cut by (`freeform::FLUSH_SECTION_ENDS`; flush in its own end section when that does not close). CTC 02
  Fillet1: the file's 343 faces, 0.53 mm3 off (the junction lies 0.14 mm further into the arc than SW's).
- **Groups.** A selection of free-form picks and analytic picks apart from them is built group by group (`rounds::build_groups`),
  free-form groups first and together; also the last resort after every attempt failed. CTC 02 Fillet3 builds; its pockets' far
  corners still leave tool faces where SW has spline patches (2300 mm3 off).
- **Refusals fail fast by work, not time.** `ck_core::budget::work()` counts polls and closest-point searches; a refused blend whose
  build did more than 3M units is not searched for a size, a search stops after 6M and cuts each trial at 2M (`max_size.rs`).

## Rim of an extruded closed spline: built in place (2026-11-26)

`crates/ck-ops/src/blend/spline_rim.rs`, hooked at the top of `blend_edges`. A round or an equal chamfer on the cap rim of an extruded
smooth closed free-form profile (closed `spline` or `cvspline` sketch curve, straight extrusion, plane cap) is a closed form: with C(t) the rim,
n(t) its outward normal in the cap plane and u the direction into the wall, the wall contact is C + r u, the corner is C and the cap contact is
C - r n. The blend face is the B-spline strip over those three rows (weights 1, 1/sqrt 2, 1 across for a round; two rows for a chamfer) and the
solid is edited in place (no tool, no boolean), see `docs/dead-ends.md` (2026-11-26). Picking one edge of the smooth rim rounds the whole rim.
Refusals, all by name and instant: the size does not fit the tightest bend of the profile (`it bends with a radius of about X`, the inside of the
round turns inside out where 1 - r kappa <= 0), the wall under the rim is not taller than the size (`only X high`), the offset runs into another
part of the rim (a neck narrower than 2 r), the round reaches another loop of the cap. Numbers (`blend_closed_spline_families`, 756 cases of the
bean matrix families, 10 mm walls): 578 build, 178 refused (42 of them both rims at r = 5), none broken; the repro part (6 points, 20 mm) builds at every size
up to 14.25 (the tightest bend), top, bottom and both rims. There is no `docs/blend-limits.md` or `tools/blend_limits` in this tree: those numbers come
from the test above, not from a corpus run.

## Spline and line profiles: sharp corners, tangent joins, vertical edges and the three-way corner (2026-11-26)

`blend/spline_rim.rs` (ring builder) and `blend/spline_vertical.rs` (vertical corner edges), tests `blend_spline_corner` (quick) and
`blend_spline_corner_families`. Profiles made of splines, lines and arcs, extruded straight with plane caps (a D, a circle with a flat, two arcs
and two flats; at least one spline run).

- **Links.** The cap loop is a ring of links: a B-spline on an extruded B-spline wall, a line on a plane wall, an arc on a cylinder wall. Each link
  gets the same strip of rows (wall contact, corner, cap contact; cubic pieces of the rim, an arc cut fine enough for 5e-8 mm). A line or arc keeps
  its exact edge curves (translated line, circle of radius rho - r); only the strip is piecewise cubic.
- **Tangent joins** (spline leaves the line along it, within 3e-7/r): the ring is smooth, one pick rounds all of it, the shared edge is the section
  arc, exactly as for a smooth closed spline.
- **Sharp convex corners** (spline meets line at an angle, any angle the offsets allow): the two strips are crossed at a mitre. The cap contact
  curves are cut where the two inward offsets meet (2D Newton), and the edge between the two blend faces is the intersection of the strips, found by
  3x3 Newton on the strips' own formulas (the rational quadratic section, or the chamfer segment) at 24 values of the section parameter, carried
  as an interpolating cubic with the two pcurves interpolated through the same samples. All edges of the loop must be picked (else the old path).
  Reflex corners are left to the old path.
- **Smooth corner** (`cornerStyle: "smooth"` on the fillet, default `"mitre"`, rounds only; a chamfer refuses it by name: `unsupported`, its faces are
  not tangent to the walls). The strips stop where their cap contact curves meet (the same parameters, point `P`, as the mitre) and a patch
  (`blend/corner_g1.rs`) fills the corner: the strip's own rational quadratic section with the cap-contact row collapsed to `P`, over a base that
  runs along the first link's wall contact curve to the wall vertex `W0` on the sharp vertical edge and on along the second link's. Every section
  is a quarter ellipse from the wall (tangent vertical) to `P` (tangent horizontal); at the two ends it is the strip's end circle and `dS/ds` has
  no component in the section plane, so the patch is G1 to both strips there, tangent to the walls along the base and to the cap at `P`. For a
  right angle the middle section is the mitre curve itself. Two points have no normal, as they cannot: `W0` (the vertical edge ends in a cone of normals)
  and the collapsed apex `P`. Topology: each wall contact edge is cut at a new vertex where its strip stops (`W_A`, `W_B`), the stretch to the
  corner becomes an edge of the patch (and gets a coedge in the wall's loop), each strip ends in its own section arc (no mitre edge).
  Numbers (`crates/ck-model/tests/blend_spline_corner_g1.rs`, D 60 x 18 / D 60 x 7 / circle 25 with a flat / two flats, rim top, bottom and both,
  sizes 0.5, 1, 2, 5): every result valid, display mesh closed, mesh volume within 2.3e-3 of the solid's; normals across every edge of a patch agree
  to under 5e-5 degrees (the mitre's crease on the same shapes: 41 to 125 degrees); volume removed is the mitre's plus 0.00 to 1.0 % (the patch lies
  inside the mitre's ridge: 3.07 of 686.6 for the D at 5; 1.03 of 102.4 for the acute D at 2) and always below the equal-radius sphere corner's.
  Sizes the mitre refuses (an acute corner's reach) are refused the same way. Not tested: reflex corners (old path), a corner whose other vertical edge is also picked in the same fillet, arcs (cylinder walls) as a corner link, a corner between two splines.
- **Vertical corner edges** (round: an exact cylinder whose axis is where the two inward offsets of the walls meet; chamfer: a plane through the points
  at arc length d on each wall) are built in place; the two rim edges are cut back to the contact points and the arc or chord becomes an edge of
  each cap loop. What is left is a loop of splines, lines and arcs that the ring builder rounds.
- **Three-way corner.** Vertical round of radius rv then rim round of radius rr, rv >= rr: the arc link's strip is a torus-like B-spline strip
  (offset circle rho - rr). Where rv = rr the offset circle collapses to the arc's centre and the arc link's face is a spherical triangle: its
  cap contact edge disappears and the two cap vertices coincide. Picked in one fillet (the vertical picks may carry their own radius) the same two
  stages run; vertical chamfers leave short chords whose mitred ends the ring builder handles, so chamfer + chamfer, round + chamfer and chamfer +
  round combine freely. Names: the vertical face is `B<k>` of its pick; the faces of unpicked links of the ring take indices after the picks.
- **Checks and refusals** (named, instant): the result must pass `ck_check::validate`; size above the tightest bend or the acute corner's reach
  (`offset curves ... do not meet`, `bends with a radius of about X`), an edge shorter than its mitres (`shorter than the mitres at its two
  ends need`), wall not taller than the size, neck narrower than 2 r, vertical radius smaller than the rim's (the strip's inward offset turns inside
  out at the arc: `bends with a radius of about rv`), rim rounded before the vertical edge (the old path refuses it, see dead-ends).
- **Numbers**: see the probe tables in the tests. Independent estimate: Pappus per rim with the mitre term `xr * 2 tan(theta/2)` per sharp
  corner, the vertical cut's area (polygon of the sampled walls and the contact arc) times the height, and the changed rim length.
  The mass integral of a body is good to about 2e-6 of its volume, which is the floor for small removals (a vertical round on a nearly tangent corner).

## Fan shroud F48 / F49 and the conduit lip: a clean-up that reached 20 mm, and a translation that picked two edges too many (2026-11-20)

- Fan shroud (`tools/cases/perf/fan_shroud.ckpart`, app sample `fan-shroud-filleted`): F48 (r 2) built with no error but
  the body failed `validate` (8 `EDGE_OFF_SURFACE`, 7.5e-4, on grille faces F2 / F9 / F12 / F15 about 20 mm from the
  blend), and F49 (r 0.5) then failed (`blendFailed`, an edge used by four faces). The same in the 0.8.3 kernel, so not
  new. Cause: after its boolean the free-form blend collapsed every edge of the WHOLE result shorter than `6 FF_TOL`
  (6e-3); the grille ring has a 7.5e-4 mm model edge, so its neighbours' ends moved by that much and
  `refit_edges_on_faces` re-fitted them without pcurves, off their faces. Fix: an edge whose two ends are vertices of the
  input is never collapsed (`collapse_short_edges_keeping`). Both fillets now build, the body validates. Test
  `blend_far_sliver`. The guard has a new check, `collateral`: an edge away from the blend (on no new face, more than
  `3 r` outside the new faces' box) that lies off its faces where the input's edge with the same ends did not is
  refused (unit test in `guard.rs`).
- Conduit snap-clip (`tools/bench/brepjs/conduit-snap-clip.ckpart.json`, app sample `brepjs-conduit_snap_clip`): F7 built
  1.37 % below the reference volume with no error. The kernel was right: the translation rounded the two bore-end arcs
  as well as the two lip lines; the reference rounds the lips only (its STEP has two r 1.44 cylinders, no torus). The
  lips alone match the reference volume and area to 1e-6; the arcs alone remove exactly the analytic 37.0732 mm3. No
  guard can flag this: it is a correct blend of a different selection. Fixed the bench translation; test
  `blend_conduit_lip` pins both numbers.

## Part of a petal outline: a step at the flank / tip junction, pick order (2026-11-04)

Report: on a five-petal body, a selection round one petal and its neighbour (rim flanks, tip arc, hub arcs, wall
edges) left a small step in the rim fillet where a straight flank runs into the tip arc, and one selected flank was
reported left sharp. Reproduced on `daisy-ring10-5` (hub radius 10, tip arc 8.83, 10 thick) with every combination
of one petal's rim (flank, tip, flank), its two hub arcs and its two wall edges, for one, two and all five petals, at
r 0.8 and 1, picked forward and reversed, compared with the reference engine (and analytic volumes where they exist),
face census, and a new per-edge check (`"sharp": true` rows; `BLEND_SHARP=1` for any row: points along each selected
edge must leave the result's boundary). Three causes; the rows are `daisy-ring-n5-{petal1-rim,petal1-rimhub(-rev),
flank1,flank1tip}-r*`.

### Cause

- The step (`petal1-rim`: +1.33 %, 29 faces instead of 25; r 1 refused). A convex rim edge that runs into the hub
  cylinder ends on it (`end_cylinder_solid`: the tool is cut by the cylinder's solid). That solid was extruded in the
  hub face's own frame, whose seam lies at the arc's start. For the flank that ends where the next hub arc starts
  (one flank of every petal) the seam ran through the corner, where the tool's end meets the cylinder, and the cut
  lost the hub face (open edges). The flush (tangent chain) attempt failed, and `blend_edges` retried with ordinary
  ends, in which the flank and tip tools run on past the tangent points: a step at both flank / tip junctions. At r 1
  the retry failed too. Fix: the clip's seam on the far side of the axis.
- Pick order at a reflex rim corner (`petal1-rimhub-rev`: +0.51 / +0.64 %, 30 faces instead of 27; picked rim first
  it was right). A hub arc's tool ends flush on the radial plane, which is the flank's plane: applied before the
  flank's tool, that end face merges into the flank face and the flank's rim edge now runs on to the hub fillet's
  contact line. The flank tool stopped at the edge's new end, `r` past the corner, and left a stray step face. Fix
  (`analytic.rs`): a flank tool ends at the selection's flush vertex when that vertex lies inside its (lengthened)
  edge, so every tool is the same solid whatever the order. The all-petal rim + hub set picked petal by petal had
  the same fault at one corner (+0.11 %, 45 faces instead of 42; inside the 0.2 % tolerance).
- Part of a tangent chain (`flank1` +7.19 %, r 1 refused; `flank1tip` +4.96 %): a flank picked without the tip arc it
  runs into (or the tip without the flank) ran its tool on by the convex margin past the tangent point and cut into
  the rim of the unselected edge (an overlapping end). Fix (`ends.rs`, `open_tangent_ends`): such an end vertex is
  a flush end; the fillet stops on the plane normal to the edge there. Both reference engines propagate a pick along
  the tangent chain (one flank alone gives the whole rim, 9.908 mm3), so the reference is analytic: the rim section
  swept from the tangent point to the hub cylinder (and Pappus on the tip arc), which matches the reference engine to
  1e-6 on the whole rim.

Table: 8 new rows (7 failed before, all pass now), 97 pass, 63 expected_fail, 16 hard.

### Not changed, not reproduced

- Rim + wall edge with the hub arc at that corner not selected (`petal1-rimwall`, a mixed hub / wall petal): the
  reference engine removes 0.21 mm3 less per such corner. That is the difference the `VTB` reference notes between the
  reference engine and the third-party kernel at the same corner (bottom of the `VTB` petal, +0.42 for two); the torus
  corner matches the third-party kernel, so no row.
- A selected edge left sharp: no synthetic selection left one (before or after the fixes). The step cause above hits
  exactly one flank of every petal, the one that ends where the next hub arc starts, so it may be the same fault on
  the reported part; that needs the part itself.
- Selecting the vertical tangent seams between a flank face and its tip face refuses (`branching blend selection`).

What did not work:

- `open_tangent_ends` on every selected edge: it also stopped the end arcs of the wall fillets that run on past an
  unselected rim at a `VTB` bottom corner (by design, `torus_corner.rs`), and `daisy-ring-n5-VTB-r0.8-ref` lost 0.15
  mm3 (-0.28 %). Edges on a blend face are left out.
- (considered, not tried) ordering the tools, flank before hub arc at every reflex corner, instead of pinning the
  flank tool's end: the `T` rows already apply some hub arcs before their flank and are right, so the order alone is
  not the fault; it was the tool's end.

## A rim arc into a reflex corner whose neighbour is not rounded (2026-11-04)

`daisy-ring-n5-hubrim-r0.8` / `-r1`: the rim edge of one hub arc only (top / hub cylinder), the flank rim edges and
the wall edges at its ends not selected. The convex arc tool (`analytic.rs`, revolved section) ran on past both
ends by the convex margin `(r + 1) / R` radians, so it cut a groove into the walls of both petals: 53 to 58 % more
removed than the flush result. A straight edge already stopped flush at such an end (`flush_end`: the only other face
there is a plane leaning toward the material); the arc had no such rule. Now `reflex_end_plane` (`ends.rs`) finds that
plane and the arc tool ends on it: flush when the plane is radial (the daisy flanks), else run on and clipped by the
plane. Reference: the rim section swept over the arc's angle (Pappus); both rows match it to 1e-4 mm3.

## The daisy rim corners: T, VT, VTB (2026-11-03)

Where a radial flank leaves the hub, the outline has a reflex corner and the body a concave vertical (wall) edge. The
reference results are in `docs/blend-reference-petal.md`. Two different corners come out of it:

- wall edge sharp (`T`): no corner face. The two rim fillets run on past the corner and meet along their intersection
  curve (the crease), from the corner of the two top contact lines down to the wall edge at `H - r`. In the corner
  square the result is the higher of the two fillet surfaces.
- wall edge filleted too (`VT`, `VTB`): the rim ball rolls round the wall fillet on a torus of major radius `2r`
  and minor radius `r` about the wall fillet's axis; the wall fillet ends at `H - r`.

The task brief asked for the torus patch in `T` as well; the reference has none there, and the volumes decide it.
For `daisy-ring-n5-T-r0.8-ref` the straight sections (Pappus on the arcs) remove 54.150 mm3 and the reference 54.645,
so the 10 corners remove 0.0495 each, 0.0966 r^3. The crease (max of the two fillet surfaces over the corner square,
flat-wall estimate) gives 0.0959 r^3; the true rolling-ball opening (a horn torus of major radius `r` about the sharp
edge) gives 0.0753 r^3, 0.11 mm3 short (0.2 % of the change); the flat mitre (min of the two) 0.333 r^3.

### Cause

- `T`: the flank tool ran on past the corner into the hub and was cut by the hub cylinder (`end_cylinder_solid`),
  while the hub arc's revolved tool ran on past both of its corners by the convex margin (`(r + 1) / R` radians) into
  the petals and cut a groove above the hub fillet's surface there: 5.7 to 10.8 % too much removed, or open edges
  where the overrunning tools met (`blendFailed`, `edge used by 4`). `mitre_pairs` (clip both tools at the bisector
  plane) only covers two straight edges between planes.
- `VT` / `VTB`: the wall edges (a line between a plane and a cylinder) go to the free-form builder, whose chains refuse
  a degree-3 vertex (`branching blend selection`). The planar mixed-vertex builder (`blend/mixed.rs`: wall fillets
  first, then the rim plus their end arcs as one tangent chain) only accepted lines between planes.

### Fix

- `blend/torus_corner.rs` (`VT`, `VTB`): `fillet_mixed` hands a selection that is not all lines between planes to
  `fillet_mixed_curved`: a wall line (concave, plane / convex cylinder parallel to it) with one or both rim edges at
  an end selected is filleted first, as an exact analytic cylinder (the analytic line builder, while `WALL` is set:
  ball centre at `r` from the plane and `R + r` from the hub axis; the tool's leg on the hub side is the chord, which
  lies inside the hub), then the rim edges and the wall fillets' end arcs go through `mixed::run` as one tangent
  chain. A wall end with only one rim edge selected (the bottom of a `VTB` petal) gets the same torus, run on past
  the sharp hub edge and trimmed by the hub wall. Results: the reference census and volume to 4e-4 mm3.
- `blend/rim_reflex.rs` (`T`): at a reflex corner between a straight rim edge (top / radial flank) and a rim arc
  (top / hub cylinder) whose wall edge is not selected, both rim tools stop flush at the corner vertex (the flank tool
  on the plane normal to the flank, the hub tool on the radial plane, which is the flank plane). After the round a
  wedge is cut: the flank tool run on into the hub, intersected with the hub tool run on past the corner (its section
  widened `r` beyond the hub wall), clipped to the flank tool's end plane. Every non-fillet face of the wedge lies on
  the top plane or on one of the two flush end planes, so the cut only adds the crease. The crease is given to both
  booleans in closed form through a pair hook (`d = r (1 - cos a)`, height `H - r + r sin a`, plan point at `d` from
  the flank on the circle of radius `R - d`).
- `boolean/assemble.rs`: while `MERGE_TORI` is set (only for the wedge cut), `coincident` recognises one torus. It
  asks the surface/surface intersection, which never reports coincident tori, so the wedge's piece of a hub fillet
  stayed a separate face (52 faces instead of 42). Done for every boolean it broke four tests that rely on torus
  fragments staying apart (`blend_curved_ends` arc-edge boss: 8 blend faces instead of 9; `tess_open` torus band
  spanning a period; `regen_cache`), so it is scoped to the wedge.

Table: 39 rows flip to pass (48 -> 87): 25 `T` (with the reference case), 12 `VT` and the `VT` / `VTB` reference
cases. Still failing, all `hard` (the reference engine and the second kernel fail them too), all on the `daisy-ring`
bases with hub radius 4: `T` r1 (a wedge cut whose result loses about 95 mm3, refused by the boolean sanity check),
`T` r2 (`r` = 2: the hub fillet is a horn torus, major radius 4 - 2 = 2 = minor), `VT` r1 / r2 (on n5 the two wall
fillets of one gap would need 23 degrees of a 20.4 degree hub arc; the builder fails and the free-form path refuses
the branching selection). The `rim-then-wall`
rows now get their rim right and fail on the next step (`concave chain end is not on a planar face`: the wall fillet
ending on the rim fillet, the in-place corner's case, `docs/blend-inplace-prototype.md`).

What did not work:

- Clipping each tool at the bisector, as `mitre_pairs` does for two planes: for a plane and a hub cylinder the
  bisector is a vertical parabolic cylinder (focus on the hub axis), and a planar clip leaves the flat facets. With the
  exact bisector the second tool's clip face coincides with the step the first one left (a coincident free-form face
  pair the boolean does not resolve); any two sequential cuts that meet along the crease have that problem, which is
  why the wedge is a third cut whose extra faces are all planar and coincide with flush end faces.
- Letting the booleans march the crease: at its top end both fillet surfaces are tangent to the top plane and to each
  other; the march followed the tangency (spline edges a few 1e-5 below the top) and left open edges on the
  smaller hubs. The closed-form crease fixed all of these.
- One corner of `daisy-hub-n5-T-r0.3` did not close (a fragment of the flank tool beyond the hub tool kept by the
  wedge's intersection) with the hub tool swept symmetrically about the corner and also with it swept from its own
  start meridian; trying other run-on lengths (2r / 3r, 1.5r / 2.5r, 2.5r / 3.5r) does. The root cause is not known.
- The free-form (B-spline) wall fillet as stage 1 of `VT`: the arc it leaves on the top is not a circle between a
  plane and a coaxial cylinder, so the rim chain cannot take it as an analytic edge.

## The daisy V sets: contact-edge fit deviation (2026-11-03)

The daisy V rows used to refuse with `blendFailed (normal 1)` (and some `normal 2` / `foot 1`).
Each concave vertical edge filleted fine alone; selecting several failed because each chain's blend is a
boolean that rebuilds the body, and the per-face `HINTS`/`BOXES` caches were keyed by `FaceId`. Between chains
the ids changed meaning, so a stale box or warm start pruned the wrong face or aimed `closest_point_near` at
another edge's surface. Clearing both caches for each chain fixes the refusals.

After that the rows stopped refusing but still failed validation: `EDGE_OFF_SURFACE` on the contact edges.
The boolean fits a pcurve on the blend surface for each new edge; on a contact edge the two faces are tangent
by construction, so `refit_edges_on_faces` leaves the fitted pcurve alone. Dropping those pcurves (once, after
all chains, on every blend face of the feature) then left the validator projecting the 3D curve, whose fit
from the boolean's intersection curve disagrees with the B-spline blend surface by about 2e-4 on the petals.
That is just over the validator's limit (`tol * scale * 10`; ~1.6e-4 for a 1e-6 model tolerance).

Fix: for every edge that carries a dropped blend-face pcurve, measure the edge / face deviation and carry it
into `Edge::tol` (capped at 0.04). `ck_check::validate` accepts a deviation up to `max(model tol, edge tol)`,
and the edge tolerance is the designed record of a fitted curve's fit error. All 32 daisy V rows
(`daisy-hub` and `daisy-ring`, N = 5..8, r = 0.3/0.5/1/2) now build, validate and sit within 0.002-0.006 % of
their reference volumes. No pass regressed.

What did not work:

- Clearing only the pcurve without recording the deviation: the projection then fails `EDGE_OFF_SURFACE`.
- Raising the model tolerance globally: it hides unrelated edges and changes the gate's `valid` numbers.
- Dropping the pcurve per chain: a later chain's boolean re-fits pcurves on an earlier chain's blend face.

The rim-only T sets and the branching VT/VTB sets are separate tasks (A2 and the vertex-blend/branching work):
the reference builds the rim corner as the rim blend continued as a torus about the vertical fillet's axis,
which the tool + boolean path does not reproduce; see `docs/blend-reference-petal.md`.
