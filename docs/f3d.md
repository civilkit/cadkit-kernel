# Fusion 360 import (`ck-asm`, request `importF3d`)

`crates/ck-asm` reads Fusion 360 `.f3d` documents and `.f3z` packages, or one bare `.smb` / `.smbh` ASM body blob, into
`ck-topo` bodies. The reader of the ASM B-rep is MitCad's (MIT, commit 806a421, see `crates/ck-asm/NOTICE` and
`THIRD_PARTY.md`); what is ours is the container, the Zstandard decoder, the builder into `ck-topo` and the report.
No Autodesk library is used and the crate has no dependency outside the workspace (it replaces MitCad's `ruzstd` dependency
by its own decoder, `src/zstd.rs`, so nothing has to be fetched, audited or compiled for wasm).

```
{type:"importF3d", tag:"t", name:"part", data:"<base64 of the .f3d / .f3z file, or of one .smb / .smbh blob>",
 opts:{history?:bool, allBodies?:bool}}
```

The reply is regen-shaped like `importSldprt`:

| Key | Meaning |
|---|---|
| `body` | the valid closed solids of the file, one lump each (the tag's body) |
| `surfaces` | `[["import.P<k>", body], ...]`: every other ASM body (a sheet, or a body with a face the reader could not make) as the surface body of the faces that came in |
| `errors` | `[["import", {code, params:{message}}]]` when the file cannot be read (`f3d.container`: not a zip or a bad entry; `f3d.asm`: not an ASM blob; `f3d.empty`: no body blob in the file); the tag is left alone |
| `warnings` | the `importStepParts` warning of the other imports when a body is not a solid |
| `import` | `format:"f3d"`, `name`, `container` (`zip` / `blob`), `unitScale` 10, `blobs[]` (`entry`, `guid`, `history`, `asmVersion`), `bodies`, `solids`, `surfaces`, `refused`, `faces`, `facesTotal`, `parts[]` (as `importStep`: `label`, `outcome`, `faces`, `facesTotal`, `surface?`, `reasons[]`), `skippedFaces[]` (at most 200: `body`, `face`, `code`, `message`) and `report[]` |

`import.report` is the report in plain English, one line each: the summary ("Read 2 body blob(s) holding 145 ASM
bodies: 63 valid solid(s), 82 surface bodies ..."), the faces left out by kind of surface or curve, every body that did
not come in as a solid with the reason, the tolerances and seam splits applied, and a note for a blob of the untested
`BinaryFile8` variant. Face names are `f3d.b<blob>r<record>f<n>` (`n` = the face's index in the reader's body).

## What is read

Surfaces: plane, cylinder, cone, sphere, torus, B-spline. Curves: line, circle, ellipse, B-spline (the `intcurve` of
the file, exact when it stores a B-spline). Units: the file is in centimetres, bodies come out in millimetres (x10). A face
on any other surface (extrusion, revolution, ruled, rolling-ball blend, offset, unknown) or with an edge on any other
curve (helix, interpolated, curve on a surface) is left out, never approximated, and the body is then reported as a
surface body with the reason, because it is not a closed solid. So are the faces that do not build consistently: a
vertex more than 0.01 mm off its surface or curve, loops that cannot be joined over a seam, a B-spline surface closed in
u or v (its seam is not made), an edge across the seam of a periodic B-spline curve. Nothing is ever kept as a solid that
is not one (`ck_heal::honest`).

ASM stores periodic faces without seam edges, so the seam is made here (as the SAT importer does): a line between the
two loops that wrap a cylinder or cone, a meridian between those of a sphere or torus, the seam to the apex or pole for a
cap. Where the two loops have no vertices at a common angle, an edge is split there (shared with the neighbouring faces).
Edges and vertices whose file geometry deviates from itself by more than a micrometre get a tolerance
(`ck_heal::tolerant_only`), as in any native import.

A `.smbh` (history) blob holds the bodies of the design as it stands; the plain `.smb` blobs of the same document keep the
bodies of earlier timeline steps. By default only the design's own bodies are read: the top-level bodies of the document's
history blob(s), or, for a document without one, the top-level bodies of its plain blobs (bodies that only own a face or an
edge the design refers to are not parts either). The report says how many bodies were not read; `opts.allBodies` reads every
body of every blob, and then a history body that has an identical twin (same counts and box) in a plain `.smb` blob is read
once, `opts.history` reading all of them. The ASM
history itself (undo states) and the design (timeline, sketches, parameters) are not read.

## The corpus

`crates/ck-asm/tests/corpus_all.rs` reads every `.f3d` / `.f3z` under `$CK_F3D_CORPUS` (62 third-party files, kept outside the
repository; the test passes when the variable is unset) with the app's defaults and holds the totals in
`tools/f3d_corpus_baseline.json` (`corpus`): solids built against the solids the reader finds, per read path
(`design` = the app's default, `all`, `history`), the faces built, the volume of the solids and of their mesh, the faces that do
not tessellate, and the design solids of each file as a floor. `CK_F3D_REPORT=<path>` writes the per-file report, with the
causes by surface or curve type of every reader solid that did not come out as a solid; `CK_F3D_LOST=1` lists them one by one;
`CK_F3D_UPDATE_BASELINE=1` rewrites the baseline.

What is left out, by cause, is in the report of each import. Still not imported: ruled and arc-sweep surfaces and helix
edges (threads), a self-intersecting torus (minor radius not below the major), a closed B-spline surface whose face crosses
or wraps its seam (other than a revolved cap, which is closed through its pole), and edges off their end vertices or faces
off their surface by more than 0.05 mm.

## Known gap: BinaryFile8

Only Windows-written files (`ASM BinaryFile4`, ASM 232.5) exist in the corpus. The macOS writer produces `BinaryFile8`
(8-byte integers); the reader has the code for it from MitCad but nothing here has been tested on such a file. The report
says so when it meets one.

## Corpus and gate

Three real files (Windows, `BinaryFile4`; third-party, so not in the repository): `1WireRGBWController.f3d` (Zstandard
entries, method 93) and the packages `f3d/F30a.f3z`, `f3d/F30b.f3z` (deflate), from the `cadmpeg` corpus. MitCad's
reader gives, over all blobs: 6 blobs, 153 bodies (67 solids), 1951 faces, 0 skipped, 0 issues. `ck-asm` gives the same
and builds every face (`crates/ck-asm/tests/corpus.rs`): every body builds, the 67 solids are valid with positive volume
(the whole file's solids: 652,276.5 mm^3, 10,000 mm^3 and 10,000 mm^3), a body is a solid exactly when MitCad's reader
says so, and the solids' mesh has no failed face and encloses the same volume to 0.2 %. The numbers, with the volume of
each solid, are in `tools/f3d_corpus_baseline.json` (`CK_F3D_UPDATE_BASELINE=1 cargo test -p ck-asm --test corpus`
rewrites it).

The test finds the files in `$CK_F3D_CORPUS`, else `crates/ck-asm/tests/corpus-local/` (same layout, gitignored, never
committed). With neither it prints `skipped: <file> not
found` and passes. **How the gate gets them:** `tools/remote_build.sh` syncs the untracked work tree to the box, so a copy
in `crates/ck-asm/tests/corpus-local/` reaches the CI box with the quick tier (and any other `remote_build.sh` run); a
worktree without it skips the corpus tests there. The full gate on `main` runs from a checkout that does not have the
directory: put the three files in a directory on the box and set `CK_F3D_CORPUS` in its `ci.env` (or pass
`--env CK_F3D_CORPUS=<dir>` to `remote_build.sh --cargo-test`), otherwise the corpus tests skip.

Tests of the crate that need no corpus: the vendored reader's own 90 tests (synthetic ASM blobs), the zip and
Zstandard decoders (fixtures made with the `zstd` tool, a flipped-byte fuzz that must never panic), and the builder on a
cube, a cylinder (seam), a cone with its apex and a body with a face of unknown geometry (`tests/synthetic.rs`); the wire
request in `crates/ck-wasm/tests/import_f3d.rs`.

## Phase B crates (design import)

`ck-f3d-dump` (the design dump IR, `Dump` and its records, JSON through serde; schema in `crates/ck-f3d-dump/SCHEMA.md`) and
`ck-f3d-file` (the document inside the `.f3d` / `.f3z` zip: `F3dFile::from_bytes`, segments, body blobs, display meshes
in `ogs`, appearance packages in `protein`, mesh bodies in `paramesh`) are MitCad's `dump` and `f3d-file` crates, adapted
(see their NOTICE files and THIRD_PARTY.md). They are the first crates with dependencies outside the workspace:
`serde` and `serde_json` through `[workspace.dependencies]` (`serde.workspace = true`), pinned by the committed
Cargo.lock. `ck-core`, `ck-geom`, `ck-topo`, `ck-wasm` and every other crate still have none, and ck-wasm links the new
crates only when it depends on one. `ck-f3d-file` has no zip dependency either: its `zip` module is MitCad's zip API on
ck-asm's decoders, and `F3dFile::open(path)` is not built on wasm32 (use `from_bytes`). The corpus tests of
`ck-f3d-file` (`tests/corpus.rs`) read the same untracked files as ck-asm's (`CK_F3D_CORPUS`) and skip when absent.

`ck-f3d-names` (names of the B-rep entities in the ASM body blobs and the entities that feature inputs name: `NamedState`, `EdgeTail`, `surface` point-in-face; MitCad's `f3d-names`, see its NOTICE) depends on `ck-asm` and `ck-f3d-dump` only.
`ck-f3d-decode` (MitCad's `f3d-decode`: `stream` for MetaStream.dat and the object framing of BulkStream.dat, `classes`,
`decode`, `sketch` and `unicode` for the records and sketches, `recipe` and `curve` for the entity recipes and stored
curves, `mesh`, `learn`, and `writer` for synthetic streams in tests) depends on ck-asm, ck-f3d-dump, ck-f3d-names and
serde_json; its tests are inline.
`ck-f3d-design` is MitCad's `f3d-design` crate (the design segment decoded into the dump IR). Its entry point from bytes is
`ck_f3d_design::decode_bytes(bytes, "name.f3d")` (an `.f3z` is told by the name): one `FileDesign` per design, each with
`dump: Option<ck_f3d_dump::Dump>`; `package_from_bytes`, `decode_document` and `resolve_inputs` are the pieces. The
path-based `decode_path`, `package` and `documents` are not built on wasm32. The inputs and appearance passes use
`std::thread::scope` with a fallback to the calling thread when a thread does not start, so wasm32 (no threads) runs them
serially. It depends on `ck-f3d-names` and `ck-f3d-decode`, whose `scan-count` feature its tests turn on.

## Feature history (`ck-f3d-features`)

`timeline_to_features(&Dump) -> FeatureImport` maps a design's timeline to a ck-part feature list (`part()` gives
`{"format":"ck-part","version":1,"features":[...]}`): sketches (points, lines, arcs, circles, ellipses, fitted splines;
on a standard plane or a `plane` feature given by its frame), construction planes, extrudes (blind, symmetric, through-all
cuts; join, cut, new body; profiles picked by `regions`, a hole's disc by an id of the hole), revolves (full turn or
symmetric), fillets of a constant radius and equal-distance chamfers. Everything else is a suppressed `placeholder` naming
the Fusion type and the reason; `items` carries one report per timeline item and `notes` the reasons.

- **Components.** A component placed once in the design is built where its occurrence is (the occurrence's `transform2`,
  rigid only); one placed several times (all placements rigid) is built at its first occurrence and its bodies are copied to the others with `moveBody` copies (the rotation and translation that take the first placement to the other, written after the last item of the design so the blends of other items regenerate without them); one with a scaled, sheared or mirrored occurrence, or with no usable placement, stays a placeholder. When bodies
  are made in more than one component each component's first body is named after it and its later joins and cuts act on it
  (`body` / `target`), so components do not merge (an add or cut of a component with several bodies targets all of them by name, so it cannot fuse with a body of a neighbouring component). A cut in a component that has no body of its own stays a placeholder.
- **Fillets and chamfers.** A Fusion edge is named by the file's own entity names, which a part cannot select, but it also
  carries its middle point and length. The history written so far is regenerated with the kernel, the edge with that point
  and length is found in the body, and the two faces that meet there (by the kernel's names) and the point are the pick.
  A fillet after an item that did not map stays a placeholder (the edges are not those of the file); so does one whose edge
  is not in the regenerated body. Variable-radius, full-round, asymmetric, two-distance and distance-and-angle blends are
  not mapped. The decoder gives no data for some chamfers (the item then says it names no edges).
- **Through-all cuts.** The decoder's `isPositiveDirection` flag 0 runs *against* the sketch normal (the schema says along
  it; the one design that verifies needs it that way, and the cuts that regenerated with `cutNoEffect` the other way were
  all this case). A distance given with a symmetric extent type is taken as the length to each side (Fusion's default
  measurement; not yet confirmed by a verified design, and the guard decides).
- **Face profiles.** An extrude whose profile is a planar face of the history (join out of the body with a positive
  distance, cut into it with a negative one, blind) is a `pressPull` of that face: the face is found in the history
  regenerated so far by the reference's point on the face and normal (so, like blends, only when every earlier item
  mapped). An extrude to a planar face (`ToEntity`) is an `upToFace` end with that face as `endRef`. Not mapped: new-body or
  intersect from a face, two-sided or symmetric, tapered, through-all from a face, to a non-planar entity or a chain.
  Extrudes that start away from the profile (an `OffsetStart`) stay placeholders: a part's extrude has no start offset,
  so it needs the sketch re-made on an offset plane.
- **Mirror and patterns.** Mapped since slice 6 where exact (see the slice 6 section); the part's mirror and pattern
  features take feature ids as seeds, while Fusion's inputs are bodies, faces or features by the file's own names. A circular pattern whose inputs are an extrude and its fillet or chamfer (a gear tooth) repeats the extrude and makes the same blend on the copies' edges, one copy at a time (slice 8).
- **Profiles.** A profile is picked by an id of its outer loop that only its region carries (`regions`); a region none of
  whose curves is its own (the lens of two overlapping outlines, a region whose every edge also bounds a neighbour) is
  picked by a point well inside it (`regionAt`, sketch-plane coordinates, an extrude / revolve field of the part: it picks
  the region or fill that has the point inside; a point in none is `extrudeRegionNone`). Regions that are all outlined by
  the same curve ids (a lens and its two crescents) cannot be told apart by the file's outline: when the file picks as many
  profiles with that outline as the kernel has regions with it, every one of them is picked; otherwise the item stays a
  placeholder (before slice 5 the last of them was taken, right or wrong).

`guard::verify(&import, reference)` regenerates the features with the kernel and compares volume and box with the ASM
reader's body (`guard::measure_import`): `Verdict::Unverified` with the deltas when they differ. A design is only
`Verified` when that check passes; a history with placeholders can still verify when the placeholders change nothing of the
final body, but none of the corpus does yet. 65 of the 124 designs are in `.f3z` packages whose bodies are read together
for all their designs, so they have no per-design reference and are never compared ("the imported body could not be built
to compare with"). Corpus numbers (aggregate, no names): `tools/f3d_features_baseline.json` (`CK_F3D_CORPUS`,
`CK_F3D_UPDATE_BASELINE=1`; `CK_F3D_DEBUG=1` prints why a profile outline is not found). Not wired into ck-wasm yet.

Corpus before and after slice 2 (6766 timeline items in 124 designs of 62 files; verified = regenerated volume within 0.2 %
and box within tolerance of the imported body):

| | slice 1 | slice 2 |
|---|---|---|
| items mapped | 1149 (17 %) | 3080 (46 %) |
| designs mapped completely | 4 | 10 |
| designs verified (of 43 comparable) | 0 | 1 |
| `.f3z` package designs (65, never compared): items mapped / fully mapped | 381 of 1273 / 4 | 552 of 1273 / 9 |
| single `.f3d` designs (43): items mapped / fully mapped / verified | 768 of 5493 / 0 / 0 | 2528 of 5493 / 1 / 1 |
| the five designs of 300+ items: items mapped | 332 of 3468 | 1641 of 3468 |
| Sketch / Extrude / Revolve / ConstructionPlane mapped | 720 / 204 / 10 / 215 | 1427 / 924 / 12 / 682 |
| Fillet / Chamfer mapped | 0 / 0 | 35 / 0 |

Slice 3 (same corpus; timeline items in 124 designs): multiply placed components, face profiles and extrudes to a face.
The `.f3z` / single `.f3d` split was not recomputed.

| | slice 2 | slice 3 |
|---|---|---|
| items mapped | 3080 (46 %) | 3381 (50 %) |
| designs mapped completely | 10 | 14 |
| designs verified (of 43 comparable) | 1 | 1 |
| Sketch mapped | 1427 | 1529 |
| Extrude mapped | 924 | 1025 |
| ConstructionPlane mapped | 682 | 780 |
| Fillet mapped | 35 | 35 |
| "placed N times" placeholders | 301 | 0 |
| "an earlier item did not map, so the faces ..." | 0 | 310 |

The face extrudes that would map (about 280) are mostly held back by the same rule as the blends: any earlier item that
did not map (390 + 310 items now wait on it). No new design verified: the multi-component designs that now map completely
differ from the imported body (the history builds fewer solids than the file, cuts that have no effect), which the guard
reports. What remains, by size: `BaseFeature` (439, an imported or direct-modelling body: the largest cause of "an
earlier item did not map") and Combine (187), Move (109) and CopyPaste (194), which change the body and so block every
later blend and face extrude; profiles that ids cannot select (118); `FixedSpline` and control-point splines; blends after an item that did not map
(400, they follow the rest); Move/Joint/Occurrence/CopyPaste items (they change the final placement), mirror and patterns,
combine, shell, hole, loft, sweep. Items that do not map keep their placeholder and note, and the app shows the history in
a folder next to the imported body, which stays the reference.

Slice 4 (same corpus): verification first. The numbers above said "1 verified" because the guard compared only a *single*
design file; the 65 designs of the `.f3z` packages were never compared ("the imported body could not be built to compare
with"). A package's designs are separate documents, each with body blobs of its own, so `guard::measure_documents` now reads
each document of a package on its own (in the order `decode_bytes` gives the designs) and every design has a reference of
its own. A reference with no closed solid is "no reference" (before, an empty body made every delta infinite).
The second cause was the profile mapping: a profile the file builds of several regions (a chord across a region
splits it in two) carries them as `children` beside the merged `loops`; the merged outline matched only one kernel region
(the best partial match), so the extrude lost the other, and the volume came out short. Each child is now a profile of
its own.

| | slice 3 | slice 4 |
|---|---|---|
| designs compared (a reference body exists) | 43 | 96 |
| designs verified | 1 | 13 |
| fully mapped designs | 14 | 12 |
| fully mapped designs verified | 1 | 10 |
| items mapped | 3381 | 3359 |
| Extrude mapped | 1025 | 1003 |

Why mapped fell by 22: those extrudes were mapped to one region of a profile of several, wrongly (the volume was short);
now each region is found on its own, and one with no curve that no other region has stays a placeholder ("shares all its
curves with other regions", 119 -> 144). Two fully mapped designs went with them.

Why the 14 fully mapped designs of slice 3 did not verify (13 of them were package designs, never compared): the 13
package designs were not compared at all; of the 12 fully mapped now, 10 verify. The 2 left are the same design (found in
two packages): its last item is a cut of a planar face with a negative distance that the kernel's press-pull cannot build
(`moveFaceFailed`), although the body before it already has the volume and box of the imported one (the file's cut removes
nothing there, or the face's direction is the other one). Designs with placeholders still do not verify because the
placeholders change the body.

Unverified reasons now (of 124): history builds no body 18 (nothing mapped builds one), `cutNoEffect` 14 (a cut that
misses the body: a body that is missing, or a cut targeting the wrong one in a multi-body design), volume short 28 and
volume over 14 (items left out), no reference 12 (design has no closed solid), `booleanFailed` 3, `booleanTangent` 2,
`moveFaceFailed` 2, `blendFailed` 1, `profileCrossesAxis` 1.

`lost`: items that only place or copy whole components (`ComponentFromBodies`, `CopyPasteOccurrence`, `DerivedInstance`,
`GeometricRelationship`) no longer mark the history as lost (they change no face or edge of a body); this unblocked nothing
in the corpus yet (the item before them is the cause). `BaseFeature` stays a placeholder and keeps `lost`: it holds a
direct-modelling body (the tool bodies of the `CombineFeature`s that follow are "not in the history state"), whose shape the
timeline does not give, so skipping it would build later joins and cuts on a body that is missing. `Move` changes where a
body is, and `Combine` joins, cuts or intersects bodies by the file's entity names, which a part cannot select: both also
stay.

Slice 5 (same corpus; branch `f3d-slice5`):

| | slice 4 | slice 5 |
|---|---|---|
| items mapped | 3359 | 3476 |
| Extrude mapped (of 1666) | 1003 | 1111 |
| Revolve mapped | 12 | 13 |
| Fillet mapped | 35 | 43 |
| designs compared | 96 | 96 |
| designs verified | 13 | 17 |
| fully mapped designs | 12 | 13 |
| fully mapped designs verified | 10 | 13 |

Unverified reasons (of the 91 designs with a timeline that do not verify, the 12 with no reference among them; slice 4 in brackets): history builds no body 15 (18),
`cutNoEffect` 16 (14), volume short 24 (28), volume over 14 (14), no reference 12 (12), `booleanFailed` 4 (3),
`booleanTangent` 2 (2), `blendFailed` 1 (1), `blendOverflow` 1 (0), `blendUnsupported` 1 (0), `profileCrossesAxis` 1 (1),
`moveFaceFailed` 0 (2). The "cutNoEffect" count rose and "history builds no body" fell because designs that built nothing now
build part of their body and stop on the next cut (items map that did not).

What changed:

- **A region with no curve of its own is picked by a point inside it.** The part's extrude and revolve take `regionAt`
  (`ck-model`, `extrude.rs`; `Region::contains` and `Region::interior_point` in `sketch/profile.rs`). The mapping gives a
  point only when exactly one region of the kernel contains it. This recovered the "shares all its curves with other
  regions" items (144 in slice 4: 0 now), mapped except where the outline is ambiguous (next point). A design that was 52 % short now verifies.
- **Ambiguous outlines are no longer guessed.** An outline equal to the outline of several kernel regions picked the last of
  them (right or wrong). It is now picked only when the file has as many such profiles as the kernel regions (all of them),
  else a placeholder (24 items now, they were mapped by luck before; none of the designs that verify depended on a guess).
- **The face-profile cut that failed `moveFaceFailed`** (the design that is in two packages). The file's cut is right as
  mapped, the kernel's press-pull is not: the face lies 1.4e-5 mm inside the opposite wall (the file's volume is the volume
  before the cut minus 1.2e-4 mm^3, 1.4e-5 mm x the face's 8.9 mm^2), so the cut removes a sliver the kernel cannot build
  (it refuses with a non-manifold edge). A cut of a face with no material 1e-3 mm behind it (the face's point shifted against
  its outward normal, tested with the kernel's containment) is kept as a suppressed `pressPull` with the reason in the note;
  the guard still compares the volume and box (both packages' designs verify). The direction was not the problem (reversing
  it would add 10 mm of material).
- **A sketch region the kernel lost** (`sketch/profile.rs`): a chord whose end overshoots the side it ends on by less than the
  vertex tolerance (here 6.6e-7 mm, a plate side a hair off vertical) left a stub shorter than a vertex past the crossing:
  a piece on a single vertex, which pruning does not remove and which broke the face next to it. The face was missing from
  the sketch's regions, so the extrude of it stayed a placeholder and the design came out 78 % over. Such a piece is now
  not made. The design verifies (a keyboard plate, 36 items, all mapped).

`cutNoEffect` (16 designs): traced for the five smallest, in each the cut is mapped as the file has it and misses because an
earlier item that makes or moves material did not map: a spline sketch and a Form / Thicken (the ghost keychain: items 3 to 6
and 9), a mesh base feature, a Move and an ambiguous profile (the keyboard plate), a fillet whose edge is not in the history, an
ambiguous profile and a Mirror (the robot), a sketch whose projected curves are not in the dump so its profile outline names
curves the sketch does not have (the nozzle brush: 47 items corpus-wide say "outline is not a region the kernel finds"),
an `ExternalDerived` item and a circular pattern (the hat). None is a mapping bug of an item that mapped; the next lever for
all of them is the item that did not.

Volume short / over: the designs with a single kind of placeholder left are a circular pattern (2 designs, 19 with others), a
Hole feature (1, +4.4 %: a simple hole mapped as a cut would settle it), a tapered extrude (the Choc keycaps: `draft` of the
part would take it, not mapped yet; +480 % because the tapered first extrude is a placeholder). The rest have several kinds
(Fillet 17, Occurrence 16, Group 14, Move 10, OffsetFaces 9, Chamfer 8 designs).

`BaseFeature` is not mapped, and is not a design-count lever: its 440 items are in 7 designs (418 of them in one), two of those
designs are a lone BaseFeature (the whole design is the direct-modelling body). What it needs: (1) a body feature for it in the
part (`importBody` reads only `.sldprt` now; an f3d format would have to carry the ASM blob and `ck-model` would depend on
`ck-asm`, which has no place in the part kernel's wasm today), (2) the ASM history state that holds the body the item made
(`ck_asm::history_states::StateWalk` walks the states of a `.smbh` back from the current one and says which bodies are the
same; the item to state link is only in the face names' `found ... before state N` strings, not on the item), (3) Combine and
CopyPasteBodies on bodies by the file's names, which a part cannot select. None can be done exactly in this slice, so
BaseFeature, Combine and CopyPasteBodies stay placeholders (and BaseFeature keeps `lost`).

Next lever: the items the five traced designs wait on, by count: circular pattern (36 items), fixed-spline sketches (85), the
projected curves a sketch has that the dump lacks (47 items of "outline is not a region"), Move (109), tapered extrude and Hole,
then a body source for `BaseFeature` as above.

Slice 6 (same corpus; branch `f3d-slice6`):

| | slice 5 | slice 6 |
|---|---|---|
| items mapped | 3476 | 3539 |
| Sketch mapped | 1529 | 1566 |
| Extrude mapped | 1111 | 1137 |
| designs verified (of 96 compared) | 17 | 17 (the same designs) |
| fully mapped designs / verified | 13 / 13 | 13 / 13 |
| `FixedSpline` curves not mapped (items) | 85 | 0 |
| `ControlPointSpline` curves not mapped (items) | 5 | 0 |
| rational splines not mapped (items) | 0 | 52 |

Unverified reasons moved by one design (history builds no body 15 -> 14, `cutNoEffect` 16 -> 17: a design now builds part of its
body and stops on its next cut). Nothing was marked verified without the guard; no guard threshold changed.

What was mapped, and what each is worth in the corpus:

- **FixedSpline and ControlPointSpline curves** (`sketch.rs`): the file gives each as a non-rational B-spline (control points
  in the sketch plane, degree, knots), which is the part sketch's `cvspline` with `degree` and `knots`; the control points are
  written as sketch points `<curve>_cv<k>`. A curve is refused when it is periodic or rational (52 items: the rational ones
  need weights, which `cvspline` has not), when its control points leave the sketch plane or its knots do not fit. This
  mapped 85 + 5 sketch items less the 52 now refused as rational, and the extrudes that wait on them (+26 extrudes). No
  design changed its verdict: the designs that gained splines still have other placeholders.
- **Tapered extrude** (`solid.rs`): the taper of the one blind side is the part's `draft` (degrees, inward) with `draftOut`
  for a negative angle; a second side, a symmetric or two-sided extrude, a to-face or through-all extent, and a tapered extrude
  of a face stay placeholders. 2 items in the corpus (the keycap design and its copy). The sign convention (a positive angle
  narrows, as in Fusion's dialog) cannot be checked by the corpus: the one design's reference body is a small part that the
  taper does not touch, so the mapped item says so in its note. Synthetic test: a frustum of known volume, both signs.
- **Circular and rectangular patterns, mirror of features and of the one body, Move of the one body** (`pattern.rs`): the
  mapping exists and its synthetic tests pass (a ring of four holes, a 3 x 2 grid by spacing and by extent, a mirrored hole, a
  mirrored body joined to the original, a body moved by a rotation and a translation), but **no corpus item maps through
  it yet**. Why, by count (items):
  - circular pattern 36: the gear-tooth pattern (an extrude and a fillet, 11 + 1) cannot be seeded, because the part's pattern
    repeats a feature's tool body and a fillet leaves none; 18 are in designs whose bodies are in several components (a
    pattern acts on the one body); 9 are patterns of bodies or faces by the file's names; 6 are symmetric.
  - rectangular pattern 13: bodies or faces (8), multi-component designs, and the rest wait on an item before them.
  - mirror 18: 12 are mirrors of bodies in designs with more than one body or after an item that did not map; the feature
    mirrors (5) are in multi-component designs or follow an unmapped item.
  - Move 109: every one is in a design with several bodies or after an item that did not map; a part's `moveBody` with no
    body named moves the whole body, which is exact only for a design with one body, so the others stay placeholders (the file
    names bodies by its own names, and a placement is not guessed).
  What each mapped item needs: a seed that is an extrude or revolve that mapped (found by the timeline index the file
  gives), the pattern axis from the decoder's `_f3d_axis` (origin and direction), a full turn, no suppressed or symmetric
  instances; a rectangular pattern's `directionOne` / `directionTwo` as vectors and its extent or spacing; a mirror plane's own
  geometry; a body mirror only when the file joins the image (`isCombine`) and the design has one body and nothing unmapped
  before it.

Not done, and why:

- **Projected curves missing from the sketch dump** (47 items): the dump's `counts` of a sketch agree with the curves it lists,
  so the missing curves are not in what the decoder reads from the sketch record at all (they are made by the projection
  and stored elsewhere); this is decoder work in `ck-f3d-decode`, not a mapping.
- **Hole feature** (12 items, 1 design +4.4 %): the dump gives a diameter, a tip angle, a distance and positions on a plane, but
  not whether the distance is measured to the tip or the end of the full diameter, nor whether `isDefaultDirection` runs
  into the body; guessing either would give a hole of the wrong depth. Left as a placeholder until a hole with a known
  result in the corpus settles both.
- **Rational splines** (52): need weights in the part's `cvspline`.

Next lever: the 11 gear-tooth patterns want a fillet-seeded or edge-pick pattern in the part; the multi-component patterns
(18 circular) want the pattern's `target` body naming in a design with several components; Move and body mirror wait on a body
list the part can select by the file's names (the same gap as `Combine` and `BaseFeature`).

Slice 7 (same corpus; branch `f3d-slice7`): bodies selected by the file's own names.

| | slice 6 | slice 7 |
|---|---|---|
| items mapped | 3539 | 3613 |
| CombineFeature mapped (of 187) | 0 | 6 |
| CopyPasteBodies mapped (of 66) | 0 | 16 |
| MoveFeature mapped (of 110) | 0 | 52 |
| designs verified (of 96 compared) | 17 | 17 (the same designs) |
| fully mapped designs / verified | 13 / 13 | 13 / 13 |
| "a move is mapped only for a design with one body ..." (items) | 109 | 1 |
| unverified, volume short / over (designs) | 24 / 14 | 22 / 16 |
| unverified, `cutNoEffect` (designs) | 17 | 17 |

No design newly verifies: every design that gained a Combine, a paste or a Move still has placeholders of other kinds (BaseFeature
above all). Nothing was marked verified without the guard and no threshold changed; the 17 verified designs are the same
17. (A first run of this slice had two designs stop on `missingReference`: a cut after a combine named the tool the combine
had consumed among its component's bodies. That was a bug of mine, found by the guard; the consumed names are now tracked and
the synthetic test `a_combine_inside_a_component...` covers it.)

**How a body is selected.** The decoder gives every body reference of a feature input `_f3d.producer` (the timeline index of
the item that made the body) and `_f3d.body_index` (its index among that item's bodies). `bodies.rs` uses that pair as the
file's name for a body. In a design that has a Combine, a CopyPasteBodies, or a Move whose inputs are bodies with a producer
(`Builder::named`), every body a mapped extrude or revolve makes is a named body of the part (`B<item>` in a design with bodies in
one component, the component's own names otherwise), a paste's copy is `B<item>` (`B<item>.<n>`), and `Builder::bodies` takes
(item, index) to the part's name and component. A feature selects through that table; a reference to a body the history did not make
(an item not mapped, a Loft / Split / BaseFeature / Box item whose bodies the part has no name for, a tool consumed by an earlier
combine, a suppressed one, one in another component) is a placeholder with that reason, never a guess. Before a combine, a
paste or a move is written the history so far is regenerated and every body it names must be exactly one lump: an extrude
of several separate profiles makes several lumps under one name, and (item, index) then selects none of them (7 items).
Designs without these features are unchanged (the naming is off), which is why the verified designs did not move.

- **Combine** (`bodies::combine`): join, cut and intersect (`union`, `cut`, `intersect` of the part's `combine`), the target
  selected by its (item, index), every tool likewise, `isKeepToolBodies` as `keepTools`; the result keeps the target's name and the
  consumed tools leave the table. A combine into a new component stays a placeholder. Synthetic tests: join / cut / intersect
  volumes of two overlapping plates, kept tools, a consumed tool named again, an unknown producer, a second index, a body
  with no producer, a body that is its own tool, a combine inside one component of a design with several.
  Corpus: 6 of 187 map. The rest, by cause (items): 71 + 68 + 15 + 8 + 4 name a body made by a CopyPasteBodies, BaseFeature,
  Extrude (not made by a mapped item), Split or Loft item; 4 name no target (the decoder gives none); at least 134 of the 187 are in
  the one design built on `BaseFeature` bodies, which cannot map until BaseFeature does.
- **Participant bodies of an extrude or revolve.** In a named design a join or cut acts on the file's participant bodies when the
  history names every one of them (`target`), else on whatever it touches as before.
- **CopyPasteBodies** (`bodies::copy_paste`): a `moveBody` with `copy` and no motion per source body (a paste is in place; the
  kernel documents that a copy with no motion still makes the copy), named `B<item>`. 16 of 66 map. 29 name no producer (the
  decoder has no ASM state for the item: "the item has no ASM state"), 8 are in another component than their source (the paste
  would need the occurrences' placement), the others copy a body of an unmapped item.
- **Move of bodies** (`bodies::move_named`): the matrix of the item (row-major, cm; rotation about the origin and then the
  translation, as for the one-body move of slice 6) as a `moveBody` on the bodies selected by name; a component placed away from the
  origin stays a placeholder. 52 of 110 map (slice 6: 0). The cadmpeg note (class `Move`, rigid-transform record: row-major
  4 x 4, centimetres, orthonormal basis, positive determinant = rotation about the origin then the translation) agrees with what the
  dump gives. No verified design depends on it (none of the designs with a mapped move verifies yet), so it is "consistent with the
  note" and not yet confirmed by a regenerate-and-compare pass.

**What the cadmpeg notes were worth** (`docs/formats/f3d.md` of the public cadmpeg project, CC BY 4.0, read as hypotheses; no
code or text copied; attribution in THIRD_PARTY.md):

- Combine operation codes: held in meaning (join / cut / intersect; the notes have two numberings by prologue, the dump already
  names them `JoinFeatureOperation` / `CutFeatureOperation` / `IntersectFeatureOperation`, so the codes themselves were not
  needed). The note that the target comes first and the tools in source order held (the dump lists them that way). The note
  that a combine of kept tools in the standard prologue is a Cut when no solid is deleted concerns decoding the record, not
  the dump (which already carries `operation` and `isKeepToolBodies` from the stored prologue). The note that a tool that is
  another component's body is not in the history state of the combine, so it is bound through the feature that generated
  it, matches the dump (`found: "the body is not in the history state"`, with the generating item as `producer`): the producer is
  the right key, and that is the key used.
- Move: row-major matrix in cm, rotation then translation: consistent, see above.
- BaseFeature result-body frames: **did not give a way in this slice**. The note says the result bodies of a Base Feature
  scope are a stored snapshot identified by the history-state transitions of the scope (its current and previous history-state
  identities are in the scope frame, three frame forms of 491, 707 and 711 bytes). Our decoder (`ck-f3d-decode`) reads none of
  that frame: the item's detail is `{}` for all 440 corpus items, so the item to ASM state link does not exist in our data
  (the only place a state number appears is the `found ... before state N` of a body reference, which is the state before a
  *later* item, not the one the base feature made). Reading those frames is decoder work, and even with the body the part has no
  feature that carries an ASM body (`importBody` is `.sldprt` only; `importStep` would round-trip the body through STEP text and
  could not be called exact). So `BaseFeature` stays a placeholder and keeps `lost`.
- Thicken: 0 items with that type in the corpus (the decoder gives no `ThickenFeature` item, so any Thicken is among the 61
  items of unknown type); the kernel has no thicken feature either. Coil: 1 item (a bottle cap's thread, a triangle section on a helix): the kernel's `coil`
  is a round-wire helix (`wireRadius`), not a triangular section, so it would be a different body; not mapped. Form (T-spline,
  among the 61 unknown-type items): not mapped, no data.

What remains, by size: `BaseFeature` (440 items, 7 designs; decoder frames + a body-carrying part feature), the bodies of
Loft / Split / Sweep / Box items (the part has no name for them: a feature that makes a body for the table), the components
(`Occurrence`, joints, `CopyPasteOccurrence`) and the multi-lump bodies of one feature.

Slice 8 (same corpus; branch `f3d-slice8`): why designs stay unverified, and what that found.
**Method.** `crates/ck-f3d-features/tests/probe_sketch.rs` (env-gated, silent without its variables; none of it names a file in the
repository) writes each design's dump as JSON (`CK_F3D_DUMP_DIR`), the volume and lump count of the regenerated history after each
written feature (`CK_F3D_STEPS`), the file's blend edges against the nearest edges of the history before them (`CK_F3D_EDGES`), the
class and id attributes of every sketch entity (`CK_F3D_ATTRS`) and the curve ids that no sketch lists (`CK_F3D_ORPHANS`). With the
per-design reasons (`CK_F3D_NAMES=1`, now with the placeholders by Fusion type and the reference's and history's volume and lumps) each
unverified design was traced to the first written feature at which the history leaves the file's body. Cause table of the 20 smallest
designs with a volume that is short or over, a `cutNoEffect`, or a feature that fails (by class; the design count is in brackets):

| Cause | Designs | What was done |
|---|---|---|
| Gear-tooth circular pattern: the pattern's inputs are the tooth extrude *and its fillet*, and a part's pattern repeats only a feature's tool body (-4 to -35 % volume) | 13 (a parametric gear template, 11 of them; the rest have other blockers) | mapped: the seeds are the extrudes; the fillet is made on the file's edges turned by each step, one fillet per copy (`pattern.rs`). 9 verify |
| Lines drawn along the edge of a plate (Fusion splits both lines at the other's ends; the oracle-pinned region finder ignores collinear overlaps), so the picked "region" is the whole plate: a cut removes 98 % (the six designs of one voron-style frame), or a stacked join fails `booleanTangent` (3) | 12 designs have such sketches | new sketch field `splitOverlaps` (kernel, opt-in; the importer sets it only for a sketch whose lines overlap within 5e-7 mm). 2 designs newly verify; one design that was unverified anyway now stops at an `openProfile` (its overlapping lines are a long chain; a region of them does not close) |
| Reference incomplete: the ASM reader cannot build the filleted body (rolling-ball blend faces), so the "imported body" is a stray pin (+696 %) | 5 | the guard names it (`Measure::unread`); such a design can no longer be compared, equal or not |
| Taper sign: a keycap pin extruded -3.8 mm with a -0.5 degree taper narrows away from its sketch in the file (its edges, read from the history, are 0.033 mm closer in at the far end); the mapping widened it | 2 | fixed: the taper's sign turns with a negative length; the corpus now settles what slice 6 could not |
| A fillet or chamfer of a full circle: the file's edge starts at the other side of the circle than the kernel's, so the middle points differ by a diameter | 4 items (1 design +20 %) | fixed: a closed edge is found by any point of it |
| Revolve of two profiles on the two sides of the axis (a case back: `profileCrossesAxis`, then a solid inside out) | 2 | fixed in the kernel: the check is per region, and in a profile with regions on both sides those on the far side revolve about the reversed axis through the reversed angles (a profile on one side is revolved as before: the oracle goldens pin it) |
| Extrude of the letters of a sketch text (the font's outlines are not in the file): mapped as "every region of the sketch", which has none (`noClosedProfile`) or others | 10 items in 5 designs | now a placeholder with the reason (a mapping bug; mapped fell by 10) |
| Rational splines (52 items): the sketch's `cvspline` had no weights | 52 items | `weights` added (below); 52 sketch items and 12 extrudes map |
| Circular pattern of bodies or faces (a revolve's body ring), a pattern of a body feature | 5 | not mapped (needs body names in patterns) |
| Hole feature: a 2 mm hole called 3 mm deep removes 12.57 mm^3 = pi x 1 x 4 from a 286.7 mm^3 part, so the stored depth is not the cylinder's length (the tip, a 1 mm offset?) | 3 | left a placeholder; the one design that pins it still has the pattern of bodies before it |
| Thread (4 items) and the fillets after them (+7.4 %) | 1 | placeholder |
| Fillet edge that the kernel holds as two (a join leaves a vertex where a coplanar face meets, the kernel keeps same-plane faces split: a 7 mm edge is 5 + 2) | 3 (one bracket: +2.4 %) | not done: a chain of collinear kernel edges would have to be one pick |
| Form / T-spline items (type unknown to the decoder) and a mesh base feature before a cut | 2 (a keychain, a keyboard plate) | nothing mapped is wrong; the cut misses |
| `booleanTangent` / `booleanFailed` of mapped joins and cuts (two walls that touch without crossing) | 5 | kernel boolean; not touched |
| Press-pull cut of a toothed face (60 teeth) takes the kernel more than ten minutes | 1 (a 60-tooth ring gear) | ends in the feature budget (`featureBudgetExceeded`); the corpus test now installs a clock so it cannot hold the run |

**Fixes, each with a synthetic test** (`tests/synthetic.rs`): the gear-tooth fillet pattern (the copies' fillets against a plate built with
the tooth but no fillet: twelve convex vertical edges of radius 0.5 mm lose (1 - pi/4) r^2 h each); the closed-circle chamfer (Pappus);
revolve regions on both sides of the axis (two rings); the taper's sign on a negative length; text profiles; lines along an edge (a
notch region of 100 mm^2); a rational quarter disc (exact area against the parabola of the same control points, and bad weights refused);
the guard on an incomplete reference.

**Rational splines.** `cvspline` takes an optional `weights` (one positive finite weight per control point; else ignored). The
`ck-geom` B-spline was rational already, so the sketch profile (`profile.rs`: de Boor on weighted points), the extrude's profile
segment and the curve references of sweeps and paths (`curve_ref.rs`, `proc_curve.rs`) evaluate it exactly; the 2D sketch solver does not
use the weights (a constraint on a rational spline sees its control polygon). `packages/part-model` has the field (`kit_typecheck` is
not needed: the field is optional). A part without it is unchanged.

**Projected curves (step 2): the records are not there.** The probe lists, for every sketch of the corpus, the classes of its entity list
and the sketch-curve objects that no sketch lists: none in any of the corpus' documents (`curves no sketch lists: {}`); and, for the
design with the most such records (the 16 of 30), no object of the whole design stream carries a curve id (`crv_primary_id`, the id a
profile names a curve by) outside a sketch's list. So projected, intersection and offset curves are not a class the decoder skips. Of the 138 profile records of the corpus that name a curve the sketch table lacks, 109 name an id that **no
object of the file carries** (the sketch has no such entity at all), 22 name an id that another sketch of the same document has
(a profile of a sketch that lists curves of another), 7 match only a primary id. The projected geometry is stored, if at all, as the
extrude's result (the loop of the profile in the ASM history), not in the sketch records. Not decodable from the sketch; a reading of
the profile's cap-face boundary from the history state is the way (see next lever).
Cadmpeg's `docs/formats/f3d.md` (CC BY 4.0, cadmpeg project) has no layout for projected curves either (its sketch sections list them only
inside curve and construction records); nothing from it was used.

**Perf.** A fillet of the 188 edges of a 94-tooth gear in one feature does not finish in the kernel's 120 s feature budget; one fillet per
copy does (a few seconds each). The corpus test installs a wall clock (`ck_core::budget::set_clock`) so that a feature the kernel works
on for minutes ends with `featureBudgetExceeded`, as in the app.

| | slice 7 | slice 8 |
|---|---|---|
| items mapped | 3613 | 3693 |
| designs verified (of 96 compared) | 17 | 28 |
| fully mapped designs / verified | 13 / 13 | 15 / 15 |
| Sketch mapped (of 1653) | 1566 | 1616 |
| Extrude mapped (of 1666) | 1137 | 1158 |
| Revolve mapped (of 16) | 13 | 14 |
| CircularPattern mapped (of 36) | 0 | 11 |
| Chamfer mapped (of 82) | 0 | 2 |
| Fillet mapped (of 379) | 43 | 38 |
| "a rational spline is not mapped yet" (items) | 52 | 0 |
| "an extrude of the letters of a sketch text is not mapped yet" | 0 | 10 |
| "an input feature (FilletFeature) is not an extrude or revolve that mapped" | 11 | 0 |
| unverified: history builds no body / `cutNoEffect` | 14 / 17 | 13 / 11 |
| unverified: volume short / over (designs) | 22 / 16 | 18 / 13 |
| unverified: imported body not the whole design (new reason) | 0 | 5 |
| unverified: `featureBudgetExceeded` (new) / `booleanTangent` | 0 / 2 | 1 / 1 |

The 17 designs verified at slice 7 are the same 17; the 11 new ones are the 9 gear designs and the 2 with lines along an edge. Nothing is
verified without the regenerate-and-compare check and no threshold moved. Fillet mapped fell by 5: the 10 text-letter extrudes became
placeholders, which marks the history lost and makes the blends after them wait (392 items now say "an earlier item did not map").
Open: one design that failed at a boolean now fails at an `openProfile` of its overlapping lines (it stays unverified), and the 60-tooth ring's
press-pull cut ends in the time budget.

**Next lever.** Two things block most of what is left, and both are in the history rather than the sketch: (1) the profile outline of an
extrude whose sketch has projected geometry (the 109 records no object carries; 31 items still say "outline is not a region the kernel
finds", and the cuts after them make most of the remaining `cutNoEffect` designs) can be read from the cap face of the extruded body
in the ASM state after the item: its boundary edges carry the file's own names, and the sketch then needs the loop as geometry (lines,
arcs, splines of the cap's edges, in the sketch plane); (2) body names for Loft, Sweep, Split and Box items (about 130 items, and the
circular patterns of bodies) need a feature that makes a body the table can name. BaseFeature (440 items in 7 designs) still needs
the scope frame the decoder does not read; it is the lowest yield per effort of the three.

Slice 9 (same corpus; branch `f3dnight`): bodies of threads and spindle tori, and the file's stored bodies where the timeline does
not map (Phase C's fallback).

**Bodies.** `ck-asm`'s builder now makes three more kinds of face (each with a unit test in `build::tests`), and the default
import reads a body once where it was read twice (`tests/twins.rs`):

- *Ruled surfaces and arc sweeps* between helices or B-splines (the flanks and roots of modelled threads): the B-spline surface whose
  rows are the sections' B-splines, which share their knots (the reader makes the helices of one surface with the same range and
  spans), so the surface is exact for them; a *helix edge* is its degree-7 B-spline (`Helix::bspline`, nanometres off the helix).
- *Self-intersecting (spindle) tori* (minor radius not below the major one): the revolution of the tube circle about the axis
  (exact), its normal turned to the torus's, with the torus's seams (`spindle_torus`).
- *Faces that cross the seam of a closed B-spline surface*: built again, once, on the same surface with its seam moved to the widest
  gap of the face's boundary parameters (`reseam_u`: the part after the new seam, then the part before it moved on by the period,
  joined C0 at the old seam). Faces that wrap the surface (two loops round it) still need a seam edge and stay out.
- *Closed (not periodic) B-spline faces, follow-up*: three more causes of the "crosses or wraps the seam" refusal were not the
  face at all. (1) `pcurve_of` on such a surface: the warm start of a sample came from the previous, unwrapped parameter, a
  period outside the domain, where the surface is evaluated at the domain's end, so a whole-turn edge ending on the seam
  "converged" a span short (0.59 mm off its vertex); and the knot-midpoint samples were not unwrapped against the path.
  (2) A loop whose first coedge runs along the closing isoline (at both ends of the domain) was placed a whole period beside
  the domain: it is moved in as a whole. A vertex on the seam may project 1.5e-6 of the period past it (slack 1e-4 now).
  (3) A loop that closes through the collapsed isoline of a revolved B-spline (an apex) jumps along it in the parameters:
  no gap when that segment is one point in space. Corpus: design solids 1597 -> 1599, all 4863 -> 4871, history 5750 -> 5758;
  one solid's exact volume moved from 47 % to 4.7 % off its own mesh (its face has an edge 1.2 mm off its surface in the file).
  (4) A whole-turn face with its own seam edges away from the surface's seam (a wheel's tyre) crossed the seam whatever
  the period shift: the surface's seam is moved to the loop's start (`reseam_u`, exact). (5) Edge splits for the seams of
  periodic faces are made all at once per pass (one per edge), not one per pass: a 763-face body needed more than 64.
  Corpus after (4) and (5): design solids 1601, all 4873, history 5760.
  Left: faces whose edges lie 0.05 to 0.085 mm off their surfaces with no file tolerance (above the 0.05 mm heal cap).
- *Bodies in two history blobs of one document* (a body made into a component of its own, `ComponentFromBodies`, stays in
  the blob it came from and is in the new component's too, at the same place): read once (a top-level body with an identical
  twin, counts and box to 1e-6, in another history blob of the document; a warning says so). 55 design bodies of 9 files were
  read twice before.

| | slice 8 | slice 9 |
|---|---|---|
| design bodies (app default) | 1733 | 1678 (55 read twice before) |
| valid design solids / reader solids among the design bodies | 1629 / 1678 | 1597 / 1623 |
| reader solids that do not come in as solids | 50 | 27 |
| surface bodies | 94 | 71 |
| faces built / total | 61 779 / 62 745 | 60 493 / 61 342 |
| faces that do not tessellate | 6 | 5 |
| closed display meshes matched by a solid of the same volume (1 %), of 520 | 472 | 478 |

The display meshes (`OGS` scene, written by Fusion for every body it shows) are an oracle independent of the ASM reader:
`crates/ck-f3d-features/tests/display_oracle.rs` matches them one to one by volume with the valid solids (35 of the 124 documents
have a scene). The new solids' tessellated volume is 0.01 to 0.5 % under their exact volume, the usual chord loss.

**History states.** A timeline item's result number (`_f3d.result_no`) is the number of the ASM delta state it made: 3152 of the
3153 corpus items that have one are a state of a history blob (`tests/probe_states.rs`). `ck_asm::import::ImportOptions::state`
reads the design's bodies right after a state (the history blob rolled back over the later states; bodies a later operation
deleted are read from their copies); `importBody` takes `format: "f3d"` with `state` and the `.smbh` blob in the part's `blobs`.

**Stored-body fallback.** `timeline_to_features_from(dump, doc)` / `timeline_to_features_checked(dump, doc, reference, rounds)`:
an item that changes a body and does not map is followed by an `importBody` of the file's stored bodies at its state (`replace`),
so the items after it map on the file's own geometry instead of waiting on it ("an earlier item did not map" was 711 items). The
checked form also compares the regenerated history with the design's body and, when they differ, replaces the first mapped item
whose result differs from its stored state (binary search over the items; or the feature that fails to regenerate) and maps the
timeline again, at most `rounds` times. In a design whose bodies are in several components each component is linked to the history
blob that holds its items' states; the item's component's bodies are deleted, its stored bodies read under its body names and moved
to its occurrence. The import lists the items replaced (`stored`); `f3dFeatures` does it when the decoder's `f3dDump` sends the
design's history blobs (`histories`), and reports those items with status `stored`. A design that verifies with stored bodies is
counted apart from one that verifies without (`verifiedDesignsWithoutStoredBodies`, `verifiedDesignsEndingInAParametricFeature`).

The guard's regenerations resume from the previous one when its features are the first features of the new one
(`regen_cached`: Brep snapshot, regen result, axes): the mapping regenerates the history so far before every blend and face
extrude, so this makes it about five times faster on a design of 60 items, with the same results.

Checks of the stored states (`tests/probe_states.rs`, designs of at most 80 items with one history blob): the bodies read at the last
item's state are the default import's in 61 of 61 designs (10 more have no closed solid either way). Mapped items against their own
stored state, the mapping alone: 191 agree, 74 differ (almost all after an earlier item that did not map), 6 have no stored body. The
same probe found that a symmetric extrude of one distance can be the whole length in the file (a 100 mm cube: the mapping gave twice
its volume) with the flags of extrudes measured to each side, so the stored body now decides it (`settle_symmetric`).

Replay over the corpus (the checked mapping with the designs' documents; 24 rounds for designs of at most 150 items, 3 above;
`tests/corpus.rs`; the last 6 large designs run on their own with 3 rounds; 1 of them, unverified at slice 8, did not finish in
the night and is counted with its slice 8 numbers):

| | slice 8 (main) | slice 9 |
|---|---|---|
| items mapped (of 6766) | 3682 | 3933 |
| items followed by the file's stored body | 0 | 928 (in 73 designs) |
| designs whose history has the volume and box of the file's body (of 96 comparable) | 28 | 64 |
| of them with no stored body | 28 | 25 (3 now take a stored body for a placeholder and still verify) |
| fully mapped designs / verified | 15 / 15 | 15 / 15 |
| designs verified before and not now | | 0 |

A design that verifies with stored bodies is right as a whole but only partly parametric: the items before and between the stored
bodies are the part's own features. What still does not verify is mostly designs with bodies in several components (component
placement, a body name conflict after a stored body in one design) and 12 designs whose own body has no closed solid to compare
with.
