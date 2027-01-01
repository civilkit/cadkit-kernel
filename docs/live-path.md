# Live drags: bodies between samples

A drag is a path `s -> document`: one number (or a few that move together) changes and the user watches the part follow. A rebuild takes
10 to 1000 ms, a screen frame 16. `crates/ck-live` builds a few documents of the path for real (**samples**) and blends every body
between them, in well under a frame. The requests are `liveSample`, `liveExport`, `liveImport`, `liveNeed`, `liveFrame`, `liveClose`
(`crates/ck-wasm/src/live.rs`; ck-server only passes them on).

## Why it works

While the structure of the part stays the same (same faces, edges, corners and names), every number of the encoded body
(`codec::encode_marked` says where they are) is a smooth function of `s`, and mostly a straight line: a wall that moves along its
normal moves every corner linearly. Two samples give the line, a third says whether it is one.

## How a frame is made

1. **Same arenas** (`canon.rs`). A rebuild may store the same body in another order. Faces are known by their names, everything else by a
   colouring that spreads from the names over the neighbours until it is unique; `align` then writes the body in the order of the first
   sample (the template). `topo_hash` hashes the colours: equal hash, equal structure, whatever the order.
2. **Same curves** (`conform.rs`). An intersection curve of two crossing faces is fitted with as many knots as it takes, so two samples
   differ in size. Such a curve is written again as a cubic through `n` stations at even shares of its length, each station on both faces
   to 1e-7 and with the exact tangent. In a frame its points are put back on the two blended faces, so no error of the blending stays.
   A closed curve that crosses a seam is cut there, and once more where the march of the rebuild began, which is another place every time. A corner
   with only the same two faces around it says nothing about the shape, so every sample cuts the curve at the same shares of its length as the first one
   does (`Free::cut`, `Free::at`). A frame may therefore have such a corner elsewhere on the curve than a rebuild at the same place.
   The rebuild numbers the pieces of a split face (`~1`, `~2`) by the mean of their rim corners, these among them. Where two pieces tie, the numbers come out by
   chance; if a sample did cut a curve elsewhere, a frame with such a tie is held: "two faces may swap their names" (`twins.rs`).
3. **Same branches** (`settle.rs`, `branches`). A trim curve at `u = 0` in one sample and `u = 2 pi` in another is shifted by whole turns.
4. **Blend** (`interp.rs`, `group.rs`). Polynomials through 3 to 7 samples around `s`.
   Two samples of one structure within 3e-7 mm count as one (`Path::beside`): a polynomial through both divides their last digits by that distance.
5. **What does not move straight** (`settle.rs`). A tilting wall has a unit normal that is no polynomial; a corner on a round wall slides by
   a square root. But the wall's corners move straight, and so do the wall and the cylinder that make the corner. So a turning plane is laid
   through three of its corners again, a bending corner is placed on the three faces that meet there (or on two faces and a plane in
   which it stays: a seam, or the plane its own bend shows), its edges follow, and points inside a face are evaluated on the face. A cone goes through its two rims, an ellipse is
   cut again from its plane and cylinder, an arc begins and ends at its corners, the middle of a short one is put on both faces. A cylinder counts as straight wherever along its axis it begins
   (the tool of a cut through everything is as long as the part is large), and a round face whose zero angle turns gets a square frame again. A fillet of
   one radius along a straight way (`roll.rs`) has its axis one radius from both faces it touches, so it is computed from them, and so are the corners
   where its lines of contact end. None of it proves
   anything: the checks below look at the result.
   A corner where faces only touch is anywhere within the noise in the built bodies (up to 2e-4 mm along the contact, 1e-8 mm off the faces): a polynomial would add
   that up. When the samples scatter like this, it is placed between the two next to it and has to lie on every one of its faces to 1e-6 mm.
   Faces that turn together about one axis (a revolve angle, a bend) are found from their planes and turned, not blended (`turn.rs`).
6. **Mesh** (`skin.rs`). The template is meshed once. A mesh vertex is a sample of an edge or a place in the box of its face's (u, v), so
   the same triangles go on every body of the structure. Faces that no sample moves are never sent again. A face whose triangles turn over (a hole
   moved past a corner of the triangulation) gets others, which are kept. All faces of a frame share one budget for that, 500,000 steps or 60 ms (`FRAME_STEPS`, `FRAME_MS`), and one face half of the
   steps: the outline of a body in between can fold over itself, and a triangulation of that has no natural end. A step is a triangle looked at; exact signs,
   evaluations and points put into the outline count more (`ck_tess::cdt::Meter`), and every loop whose length follows from the blended numbers has to pay before it
   runs. Past the budget the frame is held and has no picture ("a face has no triangles" when nothing else was wrong). This is known only when the mesh is asked
   for. A frame in which an edge vanished never has one.
   A mesh is as fine as the first body asks. An arc that is a sliver there and most of a circle on another sample (two holes that change places)
   would be drawn with the two or three points of the sliver: the body and its numbers right, the picture a chord. So every sample is looked at
   once when it comes in (`fine.rs`): its curves against their points, its walls against the normals between them, the triangles of every face
   against the area of the body's face. A frame has its curves looked at. The limit is that of a rebuild, for the body of the frame: points at most
   1.25 times as far apart (`WIDE`). At 1 every arc that grows at all would be meshed anew (186 of 624 frames of 38 pulls, 93 at 1.25). Where they do not show it, or where they do not show a sample next to the
   frame, the picture is made of triangles of its own, from the body of the frame, and sent whole. Up to four such meshes are kept for the places
   beside. Which frames are proven does not change by this, unless no such mesh can be made: then the frame is held.
   Holding the area of every face against the body on every frame too took p90 from 1.3 to 13 ms and more, so that is done for samples only.
  Triangles kept from one place for another (`Group::others`), and those made anew for a single face, count only when they cover the face and are fine
  enough: a flat one has the area within its outline (`Skin::fills`, asked of every flat face that moves on every frame; it takes no integral), another
  the area of the body's face, less what lies between its rim and the chords there (`Skin::covers`; that strip is computed, not bounded, or 5 % too much
  would pass on a face with many edges). Where a face cannot be covered on the mold's rims, the frame gets a mesh of its own. A mesh that ran out of steps
  is not used for it and not remembered (`StepScope::cuts`): the face cache had kept such coarse faces, and a rebuild after a drag got them too.

## Taking a sample

What all samples of a structure share is its **mold** (`mold.rs`): the arenas, the mesh, the list of station-form curves. Making it, and writing
a further sample in it, is the dear part, and none of it needs the kernel that shows the drag. So a block of `liveExport` can bring the
mold (`mold: true`), and a worker that holds the mold of the showing kernel (`like`) sends only the numbers that differ from the mold's first sample.
Either way the frames are the same bytes as from a body built in place (`tests/blocks.rs`). `take.rs` does the work in pieces, so that
`liveImport` can stop after `budgetMs`: the path stays as it was until the sample is whole and the stretches beside it are looked at.
Nothing in a block is trusted: every count and index is checked, a damaged one is an error.

## When a frame is `proven`

All of these, else `why` says which one failed:

- `s` lies between two neighbouring samples of the same structure;
- three samples or more, and the error estimate is at most 1e-6 mm: the largest top divided difference of any point times the product
  of the distances to the samples but the farthest. That difference is nothing by symmetry when the samples lie evenly about the middle of an odd or even
  motion (0, 1/2, 1 do not tell a tangent from a straight line). So three even samples prove nothing, and for more the windows with one sample less have to agree too. Points placed on their faces by step 2 or 5 are left out: they are checked by the next line;
- the blended body holds together: no edge vanishes, every moving edge lies on its two faces and ends in its corners to 1e-6 mm
  more than in the samples (`check.rs`);
- no edge, no face and no rim runs backwards (`turned.rs`). Two samples of one structure do not say that the same structure lies between them: a short
  piece of wall between two round ones shrinks to nothing and grows again further on, and in between a blended frame has it from its end to its start.
  All edges lie on their faces and the volume is right to 1e-9. So the ends of every edge are held against the two samples next to `s`, the side every
  face looks to too, and on a flat face whose triangles turned over the rim must not cross itself. Where that stretch lies is worked out with the
  crossing faces: `liveNeed` asks for a sample in its middle and tells its two ends as `change`;
- no two faces that share no edge cut through each other anywhere near `s` (`cross.rs`). Looked at once for every interval on 6 to 24
  places. This is what catches a hole that passes over a slot, with the same structure on both sides;
- the part has no surface bodies (they are not blended);
- its samples did not fail where the one nearest to `s = 0` was built whole: a feature that is missing on two samples may be there between them ("a
  feature failed here");
- when volume and area are asked for (`props`): they follow the built samples, whose own were integrated whole (`Group::told`). The volume goes on a polynomial through them.
  The area of a leaning wall does not, so the triangles of the frame are added up, and only what the samples have over the same triangles goes on a polynomial.
  Where this does not tell both to 1e-7, the blended body is integrated; the result has to agree with what the samples tell, and the same way of
  integrating has to give the whole integral on the two nearest samples.

What this does not see: a change of structure that begins and ends between two samples without two faces cutting through each other on the grid
of places; errors a feature would report only in between. The rebuild when the user lets go stays the truth.

## Which samples to build

`liveNeed {path, lo, hi, s}` answers with a place off the middle (0.4 of the way), the place of the hand, the ends; then, nearest to `s` first, the middle of every
interval that is not proven. Ask again after every sample.

Most changes of structure happen at a place that can be computed (`change.rs`): an edge shrinks to nothing, a corner or a wall reaches a flat face, a
round wall a flat or a round one. Two samples of one structure give the straight motion, and that the place, also before any sample lies past it.
`liveNeed` asks just before and just after it, and tells it: `change: [{s, side, kind, margin}]`. Nothing found: an interval across which the structure
changes is halved. What does not move straight, and faces that turn, are not foreseen. A wrong place costs a build and no more.

Between two structures there is no proven frame. The nearer side is shown, but one with two samples or more goes before a lone one.

## Volume and area without waiting

`liveFrame` with `props` and `budgetMs` answers with the picture and `propsDone: false` when integrals are missing; asked again without the mesh it does
them a face at a time (one face is never split). Such an answer brings `course: {volume, area, off}`: what the built samples tell, and an estimate, not a bound, of
how far that is off (relative; 9.4e-6 was seen where it said 9.3e-6). The frame is kept meanwhile. Without `budgetMs` it waits for all of them.

## Measuring

- `cargo run -p ck-live --example live_dump -- <dir> 1 0 < edits.tsv` builds every edit (`name \t document at 0 \t ... \t document at 1`)
  at 22 places; `live_eval <dir> [--samples n] [--mesh] [-v]` then compares every blended frame with the built body: volume, area,
  corners, structure, and with `--mesh` the mesh volume and area.
- `live_diff`, `live_faces`, `live_why`, `live_mass` look at one edit.
- `live_stress <dir> [n]` asks for many frames with mesh, 3 in 4 right beside a change of structure, and prints the slowest and any panic. 56,700 frames: no panic, p99 45 ms, longest 0.64 s.
- `node tools/live_check.mjs <wasm> <edits.tsv>` does the same through the wasm requests, against `regen` and `massProps`.

25 December 2026, a machine shared with other jobs (load 10 to 20 on 4 cores, so times are high). Edits of the sample parts: one number, 15 % either
way, wide (to 4 times, or through zero), or a random number of a sketch.

| | |
|---|---|
| Edits, frames compared with a rebuild (native, at most 7 samples an edit, 4.7 built on average) | 313, 5,152 |
| Edits whose structure is the same throughout; their frames proven | 209; 95.8 % of 3,697 |
| Proven frames of all edits | 4,272 |
| of these with other counts than the rebuild, same volume and area to 1e-9 | 3: the rebuild has one split more at just that number, its neighbours have not |
| of these with another volume, 1.2e-4 | 1 (`bench-snap_clip` F3.r): every corner within 1e-8 mm. The cone `F5.B0` has one shape at all places, but the rebuild integrates to 1.37713 or to 1.37616 mm², and a finer mesh gives 1.37712 at both. Where it is wrong, the trim curve `E54` begins 5e-5 beside the corner in (u, v): so the loop is open there. The frame is right |
| Worst of the others: volume or area, corner | 1.8e-8 relative, 3.1e-7 mm |
| Frames held although the rebuild has the same structure and the same corners | 304: near a change 149, "faces run into each other" 42 (the work bound of `cross.rs`, not a crossing), no third sample 39, others |
| Picture in wasm with `props` and `budgetMs`, about 250 frames (load 5 to 6.5) | p50 0.5 ms, p90 6.0 ms |
| the same with volume and area | p90 7.4 ms, longest 1.5 s (one face, once) |

Not in these: parts whose rebuilds take longest (their dumps stop after 45 s), and most of the 384 edits of the list.

In wasm under node (`live_check.mjs`, 6 samples): 384 frames of 64 edits, 260 proven, one of them with another count as above; a moving frame p50 0.5 ms, p90 6 ms, a full
one 2.9 and 26 ms. `liveImport` on the showing kernel (66 samples of 12 edits, load 20): the first of a structure p50 0.4, p90 2.8 ms with the mold in the block, 13 and 133
without; a further one 0.5 and 5.9 ms with `like`, 1.1 and 26 without.


## A shape that is wrong although every edge fits

Next to a place where a round wall only touches another one, corners and the angles of arcs go like a root. A polynomial through samples close to
that place shoots past, for angles by whole turns. Until wasm d4606a02 the turn of an arc was taken from that polynomial: ends right, edges on their
faces, names right, but the arc ran round the other way too, and the frame was proven with 25 to 81 % of its volume. Only frames asked for with
their volume were stopped. Which samples were in decided it, so it came and went. Now:

- on which turn an arc or a trim curve is, and at which of two meeting places a corner is, the two samples next to the frame tell (`settle.rs`);
- the proof looks for it by itself, whoever asks (`judged` in `path.rs`): arcs and trim curves on the turn of these two samples, curves through the
  points of the picture, and the area of every face and the volume within the triangles between those of the two samples or on a course the samples
  agree on (`Group::on_turn`, `passes`, `encloses`). No integral is needed for that, and it is no question of time;
- asking for the volume changes no verdict of these: the integral has to be on the samples' course, or between the two samples next to it and about as
  far from the triangles as theirs (`mass_holds`). Before, right frames next to a tangency were refused once the volume was asked for;
- the body is blended from the samples the frame is judged by, or from more only when these say the same (`one_course`).

## Limits

- A blended body is for the screen and for measuring. Exports and the document use the rebuild.
- Paths of one kernel hold at most 256 MB; the ones used longest ago go first.
- The corner where a rebuild cuts a closed curve at a place of its choice may be elsewhere on that curve in a frame (up to 2.5 mm along it on the parts of
  the comparison). Curve and faces are the same. Nothing should snap to such a corner or measure from it until the rebuild has replaced the frame.
- Frames whose pieces may swap names are held (see "Same curves"). **A possible fix, not made:** a rebuild compares the means of the rim corners with a tie
  limit of 1e-9 mm (`number_split_faces` in `ck-topo/src/body.rs`, the region suffixes in `ck-ops/src/boolean/assemble.rs`), and the marched corners in these means are good to about
  that. The case: `brepjs-modular_hose_segment`, the height of the top face F8.C1 pulled by a few mm; the halves of the cross bore, `F21.S.e1~1` and `~2`, lie at y = +-5.55 with the same x to
  1e-10..2e-9 and are numbered the other way round in 6 of 17 rebuilds. `bench-shaft_collar` F2.C1 (`F7.S.e1~1`, `~2`) does the same. A limit of about 1e-6 mm, or a mean without the
  corners that only cut a curve, would steady them. It would also change what a rebuild gives back for documents that name such faces, so it needs a decision of its own.
- Chained bends of an edge on a free-form face that itself bends (an offset of a spline wall) need more samples; they end as "the samples disagree".
