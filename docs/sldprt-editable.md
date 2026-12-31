# Editable SolidWorks import (`ck-swedit`, spike)

`crates/ck-swedit` turns an imported SolidWorks part (`ck-sldprt`) into one of our part documents: a feature history
(planes, sketches, extrudes, fillets, chamfers, holes, shells) that regenerates to the same body. It is a spike: the
numbers below say what rebuilds and why the rest does not.

## Idea

The file gives three things we already read, and nothing of the sketches needs decoding:

1. the exact Parasolid body (`import_sldprt`);
2. the feature tree in order, with types and dimension values (`swXmlContents/KeyWords`, `SwMeta::features`);
3. on every face, the feature that made it (`FACE_ID_2001`, `FaceTag::sw_ids`; a face two features share, such as a
   cut wall flush with a side, carries one tag per feature; the tag's kind code 40 marks an extrude's end cap).

For each feature in tree order the faces it left on the final body are read back into the feature's own parameters:

| feature | read back from its faces |
|---|---|
| boss / cut extrude | direction: the one that makes every face a cap (plane normal to it) or a side (plane or cylinder along it), decided by the cap tags, then by the extent that equals the listed `D1`; extent: between the caps, else the faces' extent; profile: the outline of a cap whose rim borders only the feature's own sides (inner loops of other features are left out), else the cycles of the side faces through their edges along the direction, else the side *traces* (every side's infinite line / circle in the sketch plane, with its two ends; ends are paired across sides at the intersection of their traces nearest to both, cheapest first, which recovers corners a later fillet, chamfer or slot removed, and continuation across a side a later cut split; two ends left over are joined by a line, the side a flush face of another feature absorbed); a cut without caps reaching the body's extent is `through`; the sketch sits at the bottom of a boss and at the mouth of a cut |
| drafted boss / cut (`draft.rs`) | tried when the plain read-back fails on tilted sides: direction: a cap normal or cone axis about which every side (tilted plane, cone) makes the same `n . d` (`sin` of the draft); sign: towards the tool's travel is `draft` (inward), away `draftOut`; extent between the caps, with one cap and sides that end short the listed `D1` from the cap; profile at the sketch level (the neutral plane): a clean cap there, else the cycle of the sides through their shared edges (each side's trace at the level: plane -> line, cone -> circle, meeting at the corner nearest the shared edge), else the traces with ends carried down the sides' rulings and paired as for the plain extrude (corners a later fillet removed); a through cut is blind a little past the body. A separate SolidWorks `Draft` feature on the base leaves its faces tagged with the extrude, so it reads back as the extrude's draft and the `Draft` step has no faces. Tests: `tests/draft.rs` (drafted base boss with round corners, boss on a box, outward boss, pocket, round-cornered pocket, filleted drafted corners, far end from `D1`) |
| fillet | every strip face (cylinder / torus; spheres are corner patches) with the two neighbours it is tangent to; the pick point is the sharp edge the supports would meet at (`c - r (nA + nB) / (1 + nA.nB)`, `c` on the rolling ball's centre curve); one feature per radius |
| chamfer | every strip plane / cone with the two neighbours of its longest edges; pick point on the supports' intersection line / circle; `distance` and `distance2` measured from each rail to the other support (`chamferType: distances` when unequal) |
| hole wizard | the `ck-recog` hole groups made of the feature's faces (diameter, through / depth, drill tip, counterbore, countersink); identical holes share one sketch; a hole the grouper refuses (its mouth breaks an edge) is rebuilt as a round cut |
| shell | removed faces: planar faces outside the feature with an inner loop bordering only the shell's faces; thickness: the listed `D1`, else the offset between an inner plane and its parallel |

Sketch planes are standard planes with an offset when the direction is a principal axis, else a `frame` plane.
Dimensions are scaled by the document's length unit (`SwUnits::length`). Support faces of fillets and chamfers are
named by the extrude that made them (`F3.S.e2`, `F3.C1`); `ck-ops` resolves a pick by the faces' features and the
pick point even when the names moved, so a strip between two earlier blends resolves too.

The document is regenerated (`ck_recog::rebuild`) and compared with the imported body (`verify`: symmetric
difference by our booleans, area, bounding box). The first feature that cannot be read back (or a regen error or a
failed verification) stops the rebuild there: the steps before it that pass their local checks stay editable and an
`importBody` feature (`replace`) puts the file's own body in place of theirs, so the final body is exactly the plain
import (`prefix.rs`, design and numbers in `sldprt-editable-wp4.md`); with no such step the file keeps its plain
solid. Every step is reported (`Outcome::steps`, `Outcome::checks`).

## Tests

`crates/ck-swedit/tests/prefix.rs`: the kept prefix (unsupported third step, nothing to keep, wrong depth and regen
error localised to their step, a cut that adds material, a committed fixture whose composed document regenerates to
the import). `crates/ck-swedit/tests/synthetic.rs`: round trips on parts made in-test (box; boss, pocket and through slot;
fillet, chamfer and holes; shell; an oblique extrusion; an unsupported feature that falls back).
`tests/corpus.rs` runs over a local directory of part files (`SW_CORPUS`, default `corpus-local/` at the workspace
root, not in the repository) and writes a Markdown report (`SWEDIT_OUT`).

## Results on the local corpus (38 part files; test fixtures without a body are not counted)

Current state: 23 of 38 files rebuild completely (21 exact, symmetric difference and area below 1e-6; 2 close), 15 are
partial (the rebuilt features followed by the file's own solid for the rest), and none fall back to the plain solid
alone. No file rebuilds to a wrong body: the verification never had to reject one. On the earlier 41-file corpus the
same run gave 23 complete, 15 partial and 3 plain fallbacks; the 3 files that were the fallbacks held foreign bodies and
were removed from the corpus. (The first measurement, 16 of 45 complete, predates the revolve, pattern, loft and blend
work.)

Why the 15 partial files stop: blend regeneration (`missingEdge` on 4 files, `blendOverflow` on 1, an unnamed fillet
face on 1, a rebuilt body 28% off on 1); extrude profile or direction not recovered (5: a spline face, no side faces
in 2, no shared direction, no profile); modelled threads (2); an off-axis linear pattern (1); a counterbore cap (1).

The two tables below are from that earlier 45-file run and are kept as a record of the feature-level gaps at that time;
the revolve, pattern and loft rows no longer describe the current state.

Per feature step over all files (a file stops at its first unsupported feature, so later features are not counted):

| type | rebuilt | unsupported |
|---|---|---|
| boss / cut extrude | 63 | 8 |
| fillet | 7 | 1 |
| chamfer | 2 | 2 |
| hole wizard | 3 | 0 |
| shell | 3 | 0 |
| revolve | 0 | 9 |
| imported body | 0 | 3 |
| linear pattern | 0 | 2 |
| loft | 0 | 2 (now 2 close, see Lofts) |
| thread | 0 | 1 |

Fallback causes, ranked: revolve not implemented (9 files, 6 of them whole-body cone / sphere / torus test parts);
extrude profile not recovered (5: sides consumed by later features in ways the trace pairing does not close, an arc
side whose samples leave no free gap, a feature whose faces sit at three levels); imported bodies (3: there is no
history to rebuild); drafted extrudes (2: the base's sides are tilted planes); linear patterns (2); lofts (2);
chamfers (2: supports chosen wrong on a chamfer between parallel planes, a support face of an earlier blend);
a fillet strip tangent to only one neighbour (1); a thread (1, cosmetic, should be skipped); one part regenerates
with `missingEdge` on its chamfers (the pick points land off the rebuilt edges).

The realistic parts (the NIST test cases and the pendulum parts) rebuild their first 1 to 8 features before stopping;
the base extrude of every one of them is now recovered except the two drafted ones.

## Patterns and mirrors (`pattern.rs`)

`LPattern`, `CirPattern` and `Mirror` features are read back from the faces tagged with the pattern's own id (the
seed keeps its tag; the feature list names no seed and lists spacings rounded for display). A candidate transform comes
from pairs (face of an earlier feature, face of the pattern) of the same surface type and size: a translation along a
world axis, a rotation about a world axis through the origin, a reflection in a plane. It is accepted when every
pattern face is the image (as a surface: plane, cylinder, cone, sphere, torus) of a face of an earlier feature under
one of the instance transforms and at least one such face moved. Counts come from the dimensions (`D1`, `D2`), the
spacing from the geometry. The seeds are the earlier extrude / hole / pattern features, chosen greedily by the
pattern faces their moved faces explain. Emitted as `lpattern` (one or two directions) / `cpattern` / `mirror`; the
copies' faces are named `<seed face>@<pattern>.<k>` so later blends can pick them. Limits: our `lpattern` direction and
`cpattern` axis are world axes (a circular pattern about any other axis falls back); the mirror plane may be any plane;
fillets or other features inside the pattern's faces make it fall back.

## Lofts (`loft.rs`)

`Loft` features (boss; a name starting `Cut` or a cut loft type is a cut) are read back from their faces: the lateral
faces are the feature's faces except its planar end caps (`FACE_ID_2001` kind 77). The edges of the lateral faces that
border any other face form closed planar loops; loops in one plane are one section (largest = outline, the others
inner loops, a hollow loft). Two section planes give a two-section loft; one plane whose rails meet at a single vertex
gives a loft to a point. SolidWorks splits the section curves where the lateral faces meet, so both sections carry the
same piece count and the kernel's start matching pairs them as SolidWorks did. Pieces become lines, arcs / circles
(also B-spline edges that run on a line or circle) or `cvspline`s (non-rational B-splines with their control points and
knots). Straight rails are a plain (ruled) loft; curved rails that are single cubic spans leaving a section along its
normal are `startNormal` / `endNormal` with the tension `3 |C1 - C0| / L` (`L` the chord between the section
centroids, the kernel's loft parameter). The section on earlier material (no cap) is the first sketch, else the lower
one along the loft's main axis; the order matters for our loft's surfaces. Not read back (the file falls back):
more than two sections, guide curves, tangency to adjacent faces, rational spline sections, thin lofts. Faces:
`<loft>.S.<entity of the first section>`, caps `C0` / `C1`. Tests: `tests/loft.rs` (square to circle, normal end
constraints, boss on a block, cut into a block, to a point, hollow, three sections falling back).

On the local corpus both saves of the loft test part rebuild `close` (relative error 1e-5 and 4e-5): SolidWorks
stores the circle-side of every lateral face as a cubic approximation of the arc, ours is the exact rational arc. Their
verification goes through the boolean symmetric difference (spline faces are not matched by `fastverify`) and takes
over a minute per file.

## Profiles and blend supports later features consumed (`profile.rs`, `blend.rs`, `shell.rs`)

On the large realistic parts most extrudes lose part of their outline to later features. The read-back now:

* closes side-trace ends nothing meets with chords the material justifies: a boss's chord through material the
  features rebuilt so far made (any closing there gives the same union; the ends may first run on along their sides
  into that material), or nowhere through the final body (a later cut removed that stretch); a cut's chord nowhere
  through the earlier material (the cut breaks out of the body; its ends run on outwards first). The two free ends of
  one open chain are tried before ends of two chains, cheapest first; then a side interrupted in the middle continues
  along its own trace. The earlier material is the document rebuilt so far (`ck_recog::rebuild`), queried with
  `ck_ops::contain`. Ends no safe chord reaches stay unrecoverable (the walls and the cap there are both gone);
* rejects outlines that are no simple polygon (crossing, sides running back over a neighbour, overlapping
  collinear sides, loops without area), drops sides of zero length, and pairs two sides at most once per corner;
* merges faces covering the same stretch of one trace (a side split along the direction) into one side, and finds
  the ends of an arc side despite sample points a hair outside them (a blend trimming the side across the direction);
* retries with the faces the feature made itself when its tagged faces include walls it only shares;
* takes the union of the cap outlines of one level (one cap per region: a cut of two holes);
* with one cap between the ends of the faces, or a boss whose sides end short of the listed depth, measures the far
  end as the listed `D1` from the cap;
* counts faces a split line cut out of a side (tagged with the split line only) as sides, names unclaimed
  split-line faces lying on a side after it; `Split Line` features themselves are skipped (no geometry).

Faces keep the name of the earlier feature they are flush with (sides and caps). Blends: a neighbour a later feature
made is no support (unless that leaves fewer than two); a planar chamfer strip's supports are the two planes whose
intersection runs in the strip with rails parallel to it (never the caps across its ends); a torus between a support
and a later face is a corner patch; the pick point lies on both support surfaces; the supports are named as the
document rebuilt so far names the faces of its edge at the pick point (merged and split faces included); blend faces
are named `B<k>` by edge order. Shell: the rim of a removed face may also border faces of later features.

Tests: `tests/recovery.rs` (two tabs whose inner ends sit in the base, two notches cut out of an edge, chamfer on a
short vertical edge between caps, chamfer whose rail a later chamfer cut back, concave fillet at a boss foot).

## Cuts whose tool lies outside their faces, and bodies told close without the boolean (`revolve.rs`, `profile.rs`, `blend.rs`, `fastverify.rs`)

Readings added for histories that stopped on a cut whose faces do not bound the removed material:

- **Revolve cut closed outside the body.** A groove turned into a rim from outside, whose sketch runs along the rim to
  the body's ends: the rim beside the groove carries the cut's tag, so the chain of generatrices ends on the rim. When
  neither the axis nor the direct line puts the region on the faces' material side, the chain closes from its ends straight
  out past the body and round.
- **Revolve cut in several pieces.** Faces that make chains that do not join (the rounds of both ends of a head turned in
  one feature): one region per chain, each closed as a single chain would be. Only for cuts.
- **Whole profiles.** A face without edges on a stored surface of revolution: the probe point comes from the profile; a
  whole circle or ellipse clear of the axis is the sketch's circle or ellipse (a ring), a circle about its own axis the half
  circle of a ball. An ellipse about its own axis (a spheroid) is given as the whole ellipse, which the kernel's revolve
  refuses for now (`profileCrossesAxis`: the sketch has no elliptic arc).
- **Revolve kept as a body of its own.** A revolved boss whose faces are a whole body of the file's solid (SolidWorks'
  merge result off: a ball sitting inside the wheel it belongs to) is written `newBody`, as an extrude's already is
  (`profile::body_scope`); united, it would add only what lies outside the other body. The verification of a part of
  several bodies takes the boolean difference body by body (bodies paired by volume and centre of mass), since our
  boolean of two multi-body solids whose bodies overlap does not finish; and two faces on stored surfaces of revolution
  pair up when the profile of each, turned about the shared axis, lies on the other (a spheroid has no surface
  parameters to compare).
- **Boss walls carried down to a round.** A convex round whose contact line on a support plane runs under a boss
  standing on that plane: SolidWorks carries the boss's walls on down to the round and keeps the material under the
  boss's footprint, where our round cuts the whole wedge and leaves the boss overhanging. Seen in the file as a wall of
  the boss, square to the support plane, bordering the strip and reaching below the plane. Read from the file's state
  after the round only: the boss's own sketch is extruded back into the round, the radius deep, and kept when it adds
  material that lies inside that state and brings the step's volume nearer to it.
- **Extrude cut that takes the outside of its profile** (SolidWorks' flip side to cut: a hexagon cut round a turned
  head). Every wall of the closed cycle faces away from the region it bounds. The kit's cut takes the inside, so the profile
  gets an outer rectangle past the material before the cut and the cycle is its hole. Taken only when every piece of the
  loops is a wall and no material lies before the mouth next to a wall (walls a later feature trimmed do not say where the
  cut started).
- **Slit.** A cut that left two walls on parallel planes facing each other has no cap and no direction from its own
  planes: it runs along the one direction the faces its walls end on share (a plane's normal, a cylinder's axis).
- **Open cut through a rim.** The closing of an open profile through air is refused when a point of its test grid is
  material; a point counts as material only when the ray count and two more rays of other directions agree (the ray count
  alone took a point just outside a rim for material).
- **Fillet strip kept as a spun arc.** The round of an edge where it turns a corner of a radius less than twice the
  round's own is a torus whose tube is wider than its ring; the file stores it as a surface of revolution. Read as that
  torus when it rests on a plane and a cylinder; between other supports it stays unread (the kernel refuses that fillet
  after a long size search).

Verification (`fastverify::verify`), before the boolean difference: two bodies whose every surface is a surface of the
other and carries the same area to 5e-4, with volume and area inside 1e-5, are `close` (not `exact`). That is the rebuild
that splits a torus face at its seam, or whose booleans cut the edges of a torus tangent to a plane or of a cone to their
own tolerance (a few 1e-6 of an area). A face of the file on a stored surface of revolution pairs with the cylinder,
sphere or torus it is. The boolean difference of two such bodies, all faces coincident, ran for minutes.

The boolean difference itself has a time limit (20 s, `fastverify::COMPARE_MS`). A comparison cut short has shown nothing: the
rebuild is not close, whatever its volume and area.

A fillet or chamfer the kernel refuses is not tried again on the same body in the same reading (`refused.rs`): the reads that
part before it can meet in the very same solid, and refusing a round on a few hundred edges takes up to a minute.

Diagnostics: `SW_STEP_DIFF=1` prints, surface by surface, where a step's body misses the file's solid after it and where
the whole rebuild misses the file's body; `dump_steps` with `DUMP_TAGS=1` lists the stored faces with their feature tags.

## Imported bodies (`imported.rs`, `undo.rs`, `late.rs`) and swept wires (`sweep.rs`)

* **Nothing but imported bodies** (`imported.rs`): the file says nothing of how the solid was made. It is read from
  its shape (`ck_recog::request::search`, `recognition.md`): when sketches, extrusions, holes and blends rebuild it exactly, with
  every face accounted for, they are the history, and the step's note says that they were recognised and are not the steps the
  part was designed with. At most 400 faces; `imported::recognise(false)` switches it off. The same is tried for a valid
  solid whose own history gives nothing editable (`or_by_shape`: the body of another configuration, a first feature that
  cannot be read). Otherwise the history is one
  `importBody` of the file's solid. The body is taken
  as that feature takes it: an edge that follows its faces only to the file's accuracy gets a tolerance (the plain
  import's sorting), so a body with such edges is a valid start body too; only a body that stays a surface body there
  has no history.
* **An imported start body and steps after it** (`undo.rs`): a hole wizard step is undone by healing its walls over;
  where that does not regenerate (`healGap`), by its own plug, a round boss of the hole's size added to the file's solid
  (simple blind holes with a flat end). A Move Face after the start body leaves no faces of its own (the faces it moved
  keep their tags): it is part of the starting body. So is a feature right after the imported bodies whose every face
  also carries an imported body's tag (a boss over the body's own outline: its sides merged into the body's faces, its
  caps on them), and a `DeleteFace` with no faces on the final body: neither left anything of its own to read back.
* **Foreign bodies brought in after features of the part's own** (`late.rs`: an `Imported` feature in the middle of the
  history, then mates, body moves and patterns of the imported body): when every face from that feature on lies on
  regions of the file that hold no face of an earlier feature, the earlier features are read back and verified on the
  part's own regions alone, and the foreign regions follow as one `importBody` with `regions` (the bodies of the file to
  join, `replace` off). A later step that leaves a face on the part's own bodies keeps the usual remainder.
* **A round section along a planar path of lines and arcs** (`sweep.rs::wire`, a bent wire or tube): cylinders of one
  radius, tori of that tube radius with parallel axes, a flat cap at an end. The path is read off the surfaces (a line
  from the foot of one neighbouring torus's centre on the cylinder's axis to the next, or to the cap's plane; an arc
  about the torus's centre between its two feet, on the side its faces lie) and written as a path sketch, the section
  circle on a cap's plane and a `sweep`. The kernel builds the straight pieces as surfaces of extrusion of the circle:
  the comparison takes such a face as the cylinder it is (`fastverify::model`). The file keeps a bend in two faces, the
  rebuild in one, so the verdict is `close`.
* A body none of whose faces was made by a listed feature (the file kept the body of another configuration) has no
  history; the reason says so.

Diagnostics: `examples/feature_faces` (the faces each feature left, with every tag), `examples/regen_check` (the part
document regenerated whole, with the file in its `blobs`, against the file's solid).

## Sheet metal parts (`sheet.rs`)

A SolidWorks sheet metal part is read as editable sheet metal as far as the tree can be read back; the rest stays the
imported remainder (`sldprt-editable-wp4.md`), so the body is always the file's own.

| SolidWorks feature | ours | how |
|---|---|---|
| `Sheet-Metal` with a `Thickness` dimension (the rules; no faces) | `sheetRules` | `Thickness`, `D1` = bend radius, `D2` = k-factor (kept only in 0..1; else the kernel default) |
| `Sheet-MetalN` (no dimensions), `Flat-Pattern`, `Cut list`, bend-line / bounding-box sketches | skipped | no geometry |
| `Base-Flange` | `baseFlange` on the rules | the faces are read like a boss extrude (`profile::extrude`) with the cap outline as the later features left it (corner rounds and cuts into the rim baked in, holes later features cut left out); the extrude depth must equal the rule's thickness |
| `Fillet` whose faces are round corners of the plate or of the leg of an edge flange (cylinders about the normal of a base flange or edge flange cap that meet that cap) | no feature | already in the outline of the base flange or of the leg (read from the final cap); a corner round that carries a lower id than the flange it rounds is read after that flange (`leg_round_order`: ids are not the history's order there) |
| `Cut-Extrude` / hole wizard slot square to the plate, into its rim | no feature | already in the base flange outline |
| `Cut-Extrude` square to the plate, inside it, through the sheet | `sheetCut` | the cut's sketch (an extrude cut converted) |
| round hole wizard hole through the plate | `sheetCut` | so that flanges can follow it (the kernel refuses a flange after a plain hole) |
| other hole wizard slots and holes (kinds `HoleWizard`, `... Slot`, `... Hole`) | the hole / cut chain of plain parts | |
| `Edge-Flange` (+ the `EdgeBend` features after it, one per flange of the feature, no steps of their own) | one `edgeFlange` per bend, with `profile`, `from` / `to`, `angle`, `radius`, `position: outside` | see below |
| `Cut-Extrude` / hole wizard hole square to the leg of an edge flange, every wall on the outline or a hole of that leg's cap | no feature | already in the flange's `profile` and `holes` (`sheet::leg_cut`) |
| `Swept Flange` (+ the `Sweptbend1_` feature after it, no step of its own) whose path is one arc: a rolled wall | `edgeFlange` with no leg after its bend: `angle`, `radius`, `height` = `(r + t) tan(a / 2)`, `from` / `to`, `position: outside` | see below; any other swept flange is unsupported |
| `Convert-Solid` (a solid converted to sheet metal) with a `Sketched Bend` + `SketchBend` per bend | `baseFlange` of the solid's plate, one `edgeFlange` per bend | see below; kept only when it rebuilds the file's body |
| `Miter-Flange`, `Hem`, `Jog`, `Sketched-Bend`, ... | unsupported | the step stops the read; the steps before it are the editable prefix, the file's body the remainder |

**Edge flanges** (`sheet::edge_flange`). The `EdgeBend` feature holds the bend: two cylinders about one axis whose radii differ by the
thickness (the smaller is the `radius`). The angle the leg turns through is the angle between the radius vectors of the inner
cylinder's two tangent lines; the flange turns towards the axis (which tells the side of the parent: the pick point is put on that
side of the parent's mid-plane); the bend's extent along the axis is the span on the parent edge (`from` / `to`, on the parent's
mid-plane at the bend's start line). The leg is the outline of the flange's inner cap face (the face tangent to the inner
cylinder) in `(v, h)` coordinates, `h` from the outer virtual sharp (`h = leg + (r + t) tan(a / 2)`), lines and arcs as they are
(`profile`); its inner loops are `holes` (circles, or polygons of lines; a hole with other curves is not read back exactly and
stops the read there). The flange hangs on the parent exactly where the bend starts, so the position is `outside` (nothing of the
parent moves) and the parent is found by the pick: the base's outline edge at the bend, or the edge of an earlier flange's leg
(its outline was read from the final cap, which ends where the next bend starts). SolidWorks's own `height` / offset
dimensions are not used: only the faces. What does not read back stops the history there (the editable prefix and the imported
remainder, as for every other feature): a flange whose bend or leg face has been split or cut through, a leg with a hole that has
other curves than a circle, a bend with a non-uniform radius.

One `Edge-Flange` feature can hold several flanges (one per picked edge, on one plate or on several: a foot on each of two
legs). Each has an `EdgeBend` feature of its own. A bend belongs to the flange whose leg meets its cylinders (`sheet::bend_owner`:
of the edge flanges whose faces meet the bend along a straight edge, the one made last; the other is the earlier leg the bend
starts from), not to the flange it is listed after: a file can list the `EdgeBend` features of several flanges after the last of
them. Every bend of the feature is read, each with the leg that meets its inner cylinder (the legs of two such flanges can lie in one plane), and written as an `edgeFlange` of
its own (so the legs keep no corner gap from each other). The legs read are remembered: a later cut or hole whose walls all
stand square to such a leg on edges of its cap face is already in that flange's outline or holes and adds no feature. Test:
`crates/ck-swedit/tests/sheet.rs`.

Because panels, bends and legs are united in our solid, coplanar faces that SolidWorks keeps apart per feature (a bend's end
face beside the leg's side face) are one face here. The verification (`fastverify::close_by_shell`, only for parts with a base
flange) takes volume and area within 1e-6 and every surface of the file carrying the same total area in the rebuild as `close`
(not `exact`). A bend whose line is not square to the edge it starts from ends in spline patches in the file and in planes here,
which puts volume and area a few 1e-6 off: with both inside 1e-5, every analytic surface of the file carrying the same area in
the rebuild to 5e-4 and the rebuild's other surfaces having the area of the file's free-form faces (to 1e-4 of the whole), the
rebuild is `close` as well.

Three versions of one private sheet metal part (V3, V4, V5; 133 to 193 tree entries) read back as follows (test:
`crates/ck-wasm/tests/sldprt_sheet.rs`, skipped when the files are absent; `CK_SLDPRT_SHEET_DIR` names their directory and
`CK_SLDPRT_SHEET_STEM` the file-name stem the versions share):

| part | Edge-Flange steps with faces / in the tree | result |
|---|---|---|
| V5 | 5 of 17 (the other twelve are suppressed in the file's configuration: no faces, skipped) | the whole history: rules, base flange, 5 edge flanges (a round hole in one leg, arcs in two legs, one on the leg of another), the corner rounds, the sheet cuts and slots; no remainder; volume error 4e-13 of the file's |
| V4 | 7 of 17 | the whole history (5 edge flanges and 2 sheet cuts for the 7 Edge-Flange steps), no remainder; volume error 8e-13 |
| V3 | 8 of 17 | the whole history (8 edge flanges), no remainder; it regenerates to 3.3e-6 of the volume (the oblique bend ends are free-form faces in the file and planes here, so the faces do not pair one to one): `close`, not `exact`, by the rule above |

**A solid converted to sheet metal** (`sheet::convert_view`). `Convert-Solid` makes no geometry: it declares an imported solid a
sheet, every face of the solid carries its tag, and the solid as it was imported is not in the file. The reader looks at such a
part as the sheet metal features that make the same body: the plate (the two largest facing planes a thickness apart, with the
walls between them) as a `Base-Flange`, each `Sketched Bend` (the two faces of a leg) as an `Edge-Flange` and its `SketchBend` (the
bend) as the `EdgeBend`; the walls of a leg carry the conversion's tag and go to the leg they stand on. That view is read like
any sheet metal part and kept only when it rebuilds the file's body (`exact` or `close`); the steps keep the file's feature types,
their notes say what they were read as. Otherwise the part is read as before (the rules and the imported remainder). Test:
`crates/ck-swedit/tests/sheet.rs`. The corpus part that has this stays at its rules and the imported remainder (found with
`SW_CONVERT_DEBUG=1`): its bend is the root of a tab cut free inside the plate, so the bend line is an edge of a window (an inner
loop of the plate). The kernel refuses an `edgeFlange` picked there (`sheetMetalUnsupported`: a flange is built only on an
outline edge), and its `sheetConvert`, run on the file's solid, looks for bends on the outline ring of each panel only and
answers "the body has panels that no bend connects to the first one". A tab bent up inside a window needs one of the two in
the kernel.

**A swept flange that is a rolled wall** (`sheet::swept_flange`). A `Swept Flange` whose path is one arc and whose profile is a
line across the thickness makes a bend with no flat leg after it: the feature's faces are two cylinders about one axis, a
thickness apart, and the free end, a plane through that axis; the `Sweptbend1_` feature after it holds the cylinders and the
two side faces. It is read as an `edgeFlange` on the edge the wall starts from (where the inner cylinder is tangent to a face
of the sheet, the side of a leg, say): `radius` and `angle` from the cylinders and the end plane, `from` / `to` the span between
the side faces, `height` the minimum `(r + t) tan(a / 2)`, which the kernel builds as a bend alone. A swept flange with a flat
leg, a path of several edges or a profile that is not straight stays unsupported. On the corpus part with two such walls
each adds the volume the file's own states show for it, with its centre of mass where they have it, to the six decimals
printed. Test: `swept_flange_of_one_arc_is_a_bend_with_no_leg`.

Two things follow a rolled wall in that part and are read as follows.

* **Cuts after a feature that is no sheet feature.** A fillet of the wall's corners is a plain `fillet` (the kernel has no
  corner round on a bend zone), after which the body is no longer a sheet the kernel cuts through its flat pattern. A cut
  square to the plate that comes after it stays the plain `extrude` cut it was read as (`sheet::not_live`), not a `sheetCut`
  (which the kernel refuses there: "another feature changed the sheet body").
* **A round that runs from a leg onto a bend** (`sheet::rounds_onto_bends`, `sheet::fillet_corners`). A concave round between
  the side of a leg and the side face of a wall that starts on the leg ends on the wall, past the leg's edge: the leg's cap face
  holds only a piece of its arc, so it is not a corner round of the leg's outline. The leg's `profile` gets its corner back
  (the arc is replaced by the lines of the round's two supports) and the round is written as a `fillet` of that corner, kept
  only when the file's round lies on the rebuilt one. On the corpus part it does not yet: the kernel's fillet ends at the two
  faces of the leg (a straight filler as wide as the sheet is thick), where the file's round follows the wall and is cut by its
  cylinders. The step is then unsupported with that reason, the leg keeps its outline as read, and the history stops there
  (prefix and remainder).

**Foreign bodies in a sheet metal part** (`late.rs`). A part can bring a bought-in body in half way (an `Imported` feature, its
mates and body moves) and go on with flanges and cuts of its own. Where the later steps leave the foreign bodies alone (no face
of theirs on a foreign region of the file, and no pattern or mirror among them), the part's own features are read back as one
history on the part's own bodies, and the foreign regions follow after them as one `importBody` (`regions`): the same bodies,
though not at the place the file brought them in.

Not read back: a hem, miter flange, jog or sketched bend (no corpus part has one); an edge flange on a curved edge; a bend that
SolidWorks cuts through later with a feature that is not square to the plate (the cut, not the flange, stops the read).

## Not done (next steps, in order of value)

1. revolves (whole-body cone / sphere / torus parts and revolve features: the `ck-recog` revolve chain restricted to
   the feature's faces about the axis its faces share);
2. extrudes whose sides were drafted later (the faces are cones / tilted planes tagged with the extrude);
3. patterns and mirrors (faces tagged with the pattern carry the seed's shape; emit `lpattern` / `cpattern` /
   `mirror` over the seed feature);
4. fillets approximated as B-spline blends in the import (rolling-ball faces), variable fillets, threads, lofts,
   sweeps; cosmetic threads are no geometry and should be skipped rather than stop the rebuild;
5. per-feature fallback: done (WP4, `sldprt-editable-wp4.md`) as prefix + replace-body remainder, and for a file that keeps
   its solids after each feature as single steps in the middle of the history (below).

## Steps kept as the file's own solids (`kept.rs`)

A file with saved states (`ck_sldprt::states`) holds its solid after every feature, so a feature that cannot be read back is
still known by what it changed. When no other reading gives the whole history, `staged::read` runs once more with `Keep`:
a step it cannot read, or one that reads but does not give the file's solid after it, becomes an `importBody` with
`state` and `base`, and the next feature is read on the file's solid like any other. Such a step has status `kept`; the
outcome is exact with `prefix` 0, and a note lists the steps that were kept.

* Neighbouring steps that cannot be read make one feature. A step whose own solid is missing or unsound waits for the next
  one that has a sound solid.
* A kept step hides whatever is wrong with the body under it, so that body has to be one of the file's solids (volume,
  centre of mass, area). The features read since the last body that was shown to be one (steps the file keeps no solid
  after) are kept with the step when the file's solid before it does not bear them out.
* The document's step (`ck_model::features::import_state`) gives the file's solid after it, exactly and with no boolean, as
  long as the body before it is the one it was read on (`basis`, a digest of its edges and faces). After an edit it cuts
  and adds the difference of the file's two solids instead, with the warning `keptStepFollowed`. Where that fails, where a
  piece of the cut meets nothing, or where it leaves other bodies or cavities than in the file, the step is the error
  `keptStepNotFollowed` and the edited body stays: it never puts the file's solid over an edit. With no sound solid of the
  file before the step (`basis` and no `base`) it stands on the body it was read on alone.
* The faces that were there before keep their names (`names`), matched by the file's face ids, and by where they lie for a
  face the document has in several pieces; the features after the step refer to them as usual.
* Taken only when it gives the file's solid and no fewer steps are editable than without it. Where nothing is editable
  without it, features recognised from the solid's shape come first unless at least half of the steps are read back. A step may take 6 s and the
  reading 20 s, after which the steps left are kept as one; a reading not two steps ahead after 8 s is given up, and so is one whose
  comparison with the file's solid does not end in 15 s (volume and area alone are not proof).

Not followed well yet: edits before a kept step on free-form faces (the two solids share nearly all their faces, the slow
and fragile case of the booleans). Files without saved states still end in the remainder of WP4.
