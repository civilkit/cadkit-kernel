# SolidWorks part import (`ck-sldprt`, request `importSldprt`)

`crates/ck-sldprt` reads a SolidWorks part file (`.SLDPRT`) and builds an `ck-topo` body directly; there is no STEP hop. The
wasm request `importSldprt` returns the same kind of result as `importStep` and leaves the body in the tag, so
`massProps`, `validate`, `inspect`, `step` and the rest work on it.

```
{type:"importSldprt", tag:"t", name:"part", data:"<base64 of the .SLDPRT file>"}
 -> result: {body, errors:[], import:{format:"sldprt", name, solids, faces, unitScale:1000,
             container:"modern"|"ole2", schema, stream, nodes, approximations:[{what, maxErrorMm}], notes:[],
             swMassProps, features:[{id, name, type, dimensions:[{name, text, value}]}], configurations:[{name, material}],
             material:{name, densityKgM3}|null, customProperties:[{name, value}], configurationProperties:[{name, value}],
             units:{system, length, angle, lengthDecimals}|null,
             versions:{solidworks, solidworksRelease, parasolid, parasolidModeller},
             thumbnail:{mime, width, height, base64}|null, omittedForPrivacy,
             faceAttributes:[{face, xtFace, colour, featureId, feature, kind, local}],
             bodyAttributes:[{xtBody, density, lastFeatureId}]}, ...}
 -> failure: body:null, errors:[["import", {code, params:{message}}]] (the tag keeps its previous state), plus import:{format,
             name, swMassProps, features, ..., thumbnail} when the container opens (metadata only)

Metadata (`meta.rs`) comes from plain streams (KeyWords XML, MATERIALTREE, docProps XML or OLE property sets, PreviewPNG);
user names and absolute paths the file records are never returned (book/src/io/sldprt.md, "Privacy"). Face colour and feature
id come from the XT attributes `SDL/TYSA_COLOUR` and `FACE_ID_2001` (`ir.rs`), keyed by the kernel face id `sldprt.F<n>`.
```

Check script over a directory of parts: `node tools/sldprt_check.mjs --dir DIR [--refs DIR] [--filter S] [--strict]` prints,
per file, faces, volume, area, bbox, validity, milliseconds and the volume compared with a reference (see its header).

## Pipeline

| Phase | Module | What it does |
|---|---|---|
| A container | `container.rs`, `inflate.rs` | OLE2 / CFB (SolidWorks 2014 and older) or the modern block container (2015+) to named streams; own bounded DEFLATE / zlib decoder, CRC-32; GUID-wrapped Parasolid transmits inside the streams |
| B XT + IR | `xt.rs`, `ir.rs` | Parasolid XT neutral-binary reader (base schema SCH_13006 plus the embedded edit scripts), then the intermediate representation: bodies, regions, shells, faces, loops, fins, edges, vertices, surfaces and curves in metres |
| C kernel body | `build.rs` | IR to `ck-topo::Body` in millimetres: solid regions only (the void region is skipped), carriers, edge parameter ranges from the vertices, fin senses to coedge reversals, seams for periodic faces, loop ordering, pcurves, shell orientation |
| D request | `ck-server` `importSldprt`, `ck-wasm` hook | base64 in, regen-shaped result out |

### Version detection (`container::detect`)

1. first 8 bytes `D0 CF 11 E0 A1 B1 1A E1`: OLE2 compound file, SolidWorks 2014 and older (zlib frames inside the streams);
2. else the block marker `14 00 06 00 08 00` occurs: modern container (2015+; bytes 4..8 are the big-endian version word
   `00 00 00 04`). Every block is `marker, type u32, crc32 u32, compressed u32, inflated u32, name length u32, nibble-swapped name,
   raw DEFLATE`. A marker hit is accepted only if the sizes are plausible, the DEFLATE data inflates to exactly the declared
   size and the CRC-32 of the result matches, so the fixed-size cache cells between blocks (which reuse the marker) and chance
   matches are dropped (`skipped_hits`);
3. otherwise `container.format`.

### Limits and robustness (`error::Limits`, all configurable)

File size 256 MiB, 256 MiB per inflated stream, 768 MiB inflated in total, 4096 streams, 4 000 000 XT nodes, 50 000 faces. The
decoder writes into a capped buffer, so a decompression bomb is an error (`limit.*`), not an allocation. CFB chains are checked
for cycles and bounds. The crate is `#![forbid(unsafe_code)]`; every read is bounds checked and errors carry stable codes
(`container.*`, `inflate.*`, `limit.*`, `xt.*`, `topology.*`, `geometry.*`, `unsupported.*`). `tests/import.rs::fuzz_no_panic`
feeds 130 truncated, bit-flipped, zeroed and garbage-padded copies of every fixture and requires an error or a body, never a panic.

### Which body is "the part"

The live partition (`Config-0-Partition`, `(partition)` transmit) wins; its body is the part. The `(deltas)` transmit that
follows it in the same stream is decoded (below) but not applied: it is the partition's undo history, and the partition already
sits at the mark the deltas call current. The ghost partition is used only as a last resort. If the partition holds no solid
(parts whose geometry is an imported body), the solid bodies of the free-standing part transmits are taken instead, as the open
readers do. Such a part (one `Imported` feature) has an empty live partition (about 300 bytes, no BODY), its solid in
`Config-0-FeatureBodies/LocalBodies` and a ghost partition holding one small template sheet face; that ghost sheet is not
imported as surfaces while a part transmit holds a solid (`sheets_from_partition`). `examples/list_bodies.rs` lists a file's
streams, transmits and bodies.

### Deltas (`xt::read_deltas`)

The `(deltas)` transmit has the partition's header (counted `PS`, a description holding `(deltas)`, `SCH_<modeller>_<schema>_13006`
and the maximum node type) and first-use schema information, but every pointer is followed by a status byte (`00` or `01`, not
part of the reference) and a Hvec is eleven doubles (the first three are the position). After the header come a PARTITION node
(type 3: `xmt`, current PMARK reference, `highest_id`), the current PMARK (type 4: `preceding`, `first_following`,
`next_sibling`, `prev_sibling`, counts of new / deleted / copied-or-modified nodes, `delta_key`, `delta_is_forward`, `identifier`)
and then sections, each closed by `00 01 00 01`:

```text
leading       = node* T
map section   = (xmt kind)* 00 01 00 00 <word> node* T     (the word equals the node count on every sample)
pmark section = PMARK+ node* T
stream        = leading map (pmark map)* [pmark]           (ends at the end of the stream)
```

A node is any type except 1, 3 and 4. All 38 corpus files frame to the end of the stream with no bytes left over; none has an
empty deltas transmit (the smallest holds two nodes and a 29-entry map). Three facts hold on every file and are tested:

- the WORLD `current_id` and `highest_id` of the partition equal the identifier of the deltas' current PMARK and its PARTITION
  `highest_id`, so the partition is already at the current mark;
- every change has `delta_is_forward = 0`, and the mark identifiers fall along the chain (`preceding`) down to the initial mark
  (null `preceding`): the chain runs from the current mark back in time;
- the nodes a change holds are earlier versions of nodes the partition also has (most are byte-identical, the rest differ in
  chain and owner pointers), the deleted nodes (attributes, value arrays) and the map's `(xmt, kind)` pairs, which name nodes
  the change created. The BODY copies carry smaller `highest_node_id` values the further down the chain they sit.

So a change takes the partition one mark back. Three rules were scored over the corpus (`examples/deltas_rules.rs`): the
partition alone (the behaviour), every delta node laid over the partition in physical order (replace an existing type and xmt
key, add a new one), and rolling back N changes from the current mark (drop the nodes the change created, restore what it
deleted or changed). Against SolidWorks' stored volume and area:

| file | partition | all nodes laid over | one change back |
|---|---|---|---|
| nist_ftc_09 | -0.405 % / +0.39 % | +14.0 % / +9.8 % (14 faces) | +0.008 % / 0.000 % |
| nist_ctc_01 | -0.015 % / +0.11 % | +63 % (58 faces) | -0.001 % / 0.000 % |
| nist_ctc_03 | -0.18 % / +0.05 % | -13 % | -0.10 % / 0.000 % |
| nist_ftc_06 | -0.044 % / +0.27 % | -7.5 % | -0.010 % / 0.000 % |
| nist_ftc_10 | +0.17 % / +0.01 % | +180 % | +0.025 % / +0.58 % |

Laying every node over the partition mixes states from all marks: the face count collapses (139 to 58, 125 to 14) or grows
(272 to 191 with a six times larger volume) and the volume leaves the stored value by 7 to 560 percent on every NIST part. It is wrong. Rolling one change back lands within the rounding of the stored values on the NIST parts,
because the last feature of those parts (a cut with 34 new faces in six of them: the newest feature id among the faces drops
from the last cut to the feature before it) postdates the stored mass properties, or they were stored with that feature rolled
back. The partition holds the finished feature tree: `ck-swedit` rebuilds the whole tree, last cut included, to the partition's
solid on 24 of the 38 files. One change back is not usable as a rule either: on parts with a single feature (`pend_pole`,
`nist_ftc_11`, the loft sample) it leaves no solid, on the cube with a fillet it removes the fillet, and on `pend_mount_table_sharft_holder`
it moves the volume further from the stored value. **No rule is adopted: the partition stays the part.** The stored volume of
`nist_ftc_09` is a feature behind the finished body, not a deltas effect. A forward change (`delta_is_forward = 1`) never occurs in
the corpus; if one turns up, the current mark would not be the partition's and this needs another look.

### XT to kernel mapping

| XT | Kernel | Notes |
|---|---|---|
| PLANE, CYLINDER, CONE, SPHERE, TORUS | `Surface::{Plane,Cylinder,Cone,Sphere,Torus}` | exact; cone semi-angle = atan2(sin, cos) |
| B_SURFACE (NURBS) | `Surface::BSpline` | exact; rational weights divided out of the homogeneous vertices |
| SWEPT_SURF, SPUN_SURF, OFFSET_SURF | `Extrusion`, `Revolution`, `Offset` | exact; offset sign follows the base surface sense |
| BLENDED_EDGE (rolling ball) | `BSpline` | approximated: spine sections, circular cross-sections, cubic interpolation; deviation reported |
| LINE, CIRCLE, ELLIPSE, B_CURVE | `Curve::{Line,Circle,Ellipse,BSpline}` | exact |
| TRIMMED_CURVE | basis curve restricted to the range | |
| INTERSECTION (chart points) | `BSpline` | chart points projected onto both supports and refined; deviation reported |
| SP_CURVE | `BSpline` | surface evaluated along the parameter curve; deviation reported |
| tolerant edges (curve only on the fins) | fin curve | |
| face.sense == surface.sense | `Face.sense` | |
| REGION type `V` (void) | skipped | only `S` regions' shells are read; a second shell in a solid region is a cavity, oriented inward |
| fin.vertex is the END vertex; the `+` fin gives the edge direction | | verified on the cube fixtures |

Fix-up passes in `build.rs`: periodic faces have no seam in Parasolid, so two wrapping loops are joined by a seam line (cylinder,
cone) or meridian circle (torus, sphere band), a cone cap or sphere cap gets a seam to the apex / pole, full spheres and tori get
the standard two / four coedge loop; when the two loops share no vertex azimuth the building runs twice, the first pass recording the
edge split points and the second pass splitting those edges for every face that uses them; planar faces order loops by signed
area (outer first), others by extent; each shell's orientation is fixed by its signed volume (outer positive, cavities negative).

A B-spline face closed in one parameter with no seam edge (a rounded wire, a blend round a closed rim) has its closing isoline moved
into a gap of the face's non-wrapping loops, so that none of them straddles it (a straddling closed hole has a pcurve that leaves
the surface's domain, and `Surface::BSpline` is not evaluated periodically). When exactly one loop wraps the closed parameter (the
rim of the wire's end) it crosses the isoline wherever that is: it is split there in the second pass and starts at the isoline.
Two wrapping loops get the seam edge as before. A part that now validates is still only accepted as a solid when its display mesh is
closed and its volume agrees with the B-rep volume; the cable-hook class (a closed spline face with one wrapping rim and a row of
closed holes along the seam) validates (no `EDGE_OFF_SURFACE`) but its face still meshes with a hole (`TESSELLATION_OPEN`, 2 percent
volume difference): `ck-tess` does not yet close the boundary of a closed-spline strip with one wound loop plus holes.

## Results

Run of `node tools/sldprt_check.mjs` over the 41 public sample parts (46 files in the spike set minus the private ones): 39 import, 33 are valid in the kernel, 32 of 37 volume comparisons match. Expected volume = the sldprt2step STEP when it imports valid, else SolidWorks' own STEP (`sw`), tolerance 1e-4 (1e-3 for spline-heavy parts). Notes: the SolidWorks STEP of the cone imports with half the volume in the kernel (the true value is pi r^2 h / 3 = 261.80, which this reader gives); on nist_ftc_06 and nist_ftc_10 this reader is closer to the volume stored in the file by SolidWorks (3.3247e6 and about 1.883e5 mm3) than sldprt2step; the `SW area diff` column compares with the area stored in the file (NIST parts only; the older pendulum parts carry stale mass properties). Timings include tessellation of the reply, on a loaded machine.

| part | faces | volume mm3 | area mm2 | valid | ms | expected (source) | rel diff | SW area diff |
|---|---|---|---|---|---|---|---|---|
| drone_157 | 4 | 18.11442 | 68.65951 | ok | 87 | 18.11442 (s2s) | 0.0e+0 | - |
| drone_qfn | 6 | 36 | 96 | ok | 7 | 36 (s2s) | 0.0e+0 | - |
| dump_SW2011_C00_cube_10mm | 6 | 1000 | 600 | ok | 7 | 1000 (sw) | 0.0e+0 | - |
| dump_SW2011_C03_cube_fillet_1mm | 7 | 997.854 | 595.2788 | ok | 8 | 997.854 (s2s) | 0.0e+0 | - |
| dump_SW2011_C04_cube_hole_5mm | 7 | 803.6505 | 717.8097 | ok | 12 | 803.6505 (s2s) | 0.0e+0 | - |
| dump_SW2011_C10_cube_shell_1mm | 11 | 424 | 888 | ok | 6 | 424 (s2s) | 0.0e+0 | - |
| dump_SW2011_C13_cone | 2 | 261.7994 | 254.1602 | ok | 31 | 130.8997 (sw) | 1.0e+0 DIFF | - |
| dump_SW2011_C14_sphere | 1 | 523.5988 | 314.1593 | ok | 124 | 523.5988 (sw) | 0.0e+0 | - |
| dump_SW2011_C15_torus | 1 | 394.7842 | 394.7842 | ok | 134 | 394.7842 (sw) | 0.0e+0 | - |
| dump_SW2011_C16_loft_spline | 6 | 893.8272 | 530.7091 | INVALID EDGE_OFF_SURFACE | 101 | 893.8272 (s2s*) | 3.8e-16 | - |
| dump_SW2011_C20_cylinders_crossed | 8 | 2474.926 | 1170.796 | ok | 114 | 2474.926 (sw) | 5.6e-9 | - |
| dump_SW2011_C21_cylinder_fillet | 4 | 778.9574 | 457.3102 | ok | 44 | 778.9574 (sw) | 5.8e-16 | - |
| dump_SW2022_C00_cube_10mm | 6 | 1000 | 600 | ok | 10 | 1000 (s2s) | 0.0e+0 | - |
| dump_SW2022_C03_cube_fillet_1mm | 7 | 997.854 | 595.2788 | ok | 13 | 997.854 (s2s) | 0.0e+0 | - |
| dump_SW2022_C04_cube_hole_5mm | 7 | 803.6505 | 717.8097 | ok | 17 | 803.6505 (s2s) | 0.0e+0 | - |
| dump_SW2022_C10_cube_shell_1mm | 11 | 424 | 888 | ok | 12 | 424 (s2s) | 0.0e+0 | - |
| dump_SW2022_C13_cone | 2 | 261.7994 | 254.1602 | ok | 39 | 130.8997 (sw) | 1.0e+0 DIFF | - |
| dump_SW2022_C14_sphere | 1 | 523.5988 | 314.1593 | ok | 178 | 523.5988 (sw) | 0.0e+0 | - |
| dump_SW2022_C15_torus | 1 | 394.7842 | 394.7842 | ok | 173 | 394.7842 (sw) | 0.0e+0 | - |
| dump_SW2022_C16_loft_spline | 6 | 739.8188 | 474.7807 | INVALID EDGE_OFF_SURFACE | 72 | 739.8188 (s2s*) | 1.5e-16 | - |
| dump_SW2022_C20_cylinders_crossed | 8 | 2474.926 | 1170.796 | ok | 123 | 2474.926 (s2s) | 2.6e-9 | - |
| dump_SW2022_C21_cylinder_fillet | 4 | 778.9574 | 457.3102 | ok | 36 | 778.9574 (s2s) | 0.0e+0 | - |
| nist_ctc_01 | 139 | 1.4643e+7 | 8.0797e+5 | ok | 386 | 1.4627e+7 (sw*) | 1.1e-3 DIFF | 1.1e-3 |
| nist_ctc_02 | 488 | 4.7102e+7 | 2.4818e+6 | ok | 3300 | 4.7101e+7 (OCCT) | 2.3e-5 | - |  (2026-11-15: imports and is valid; the lemon torus reads as a revolution; a closed blend spine was the real defect, fixed in `build.rs` `blend_surface`)
| nist_ctc_03 | 139 | 3.3139e+5 | 3.5496e+5 | ok | 195 | 3.3139e+5 (s2s) | 1.4e-15 | 5.3e-4 |
| nist_ctc_04 | 406 | 1.7519e+7 | 1.0231e+6 | ok | 1210 | 1.7519e+7 (sw) | 1.1e-5 | 5.8e-4 |
| nist_ctc_05 | 156 | 1.2695e+7 | 8.5799e+5 | INVALID EDGE_OFF_SURFACE | 1434 | - | - | 3.8e-3 |
| nist_ftc_06 | 144 | 3.3235e+6 | 2.8342e+5 | ok | 338 | 3.2871e+6 (s2s) | 1.1e-2 DIFF | 2.7e-3 |
| nist_ftc_07 | - | - | - | FAIL | 438 | geometry.invalid: face #5276: vertex (149.4477, -0.3860, 107.9419) is 2.543e0 mm off its spline surface | | |
| nist_ftc_08 | 249 | 5.0363e+5 | 1.9171e+5 | ok | 1436 | 5.0363e+5 (s2s) | 3.3e-11 | 3.1e-7 |
| nist_ftc_09 | 125 | 1.3645e+5 | 96614.23 | ok | 470 | 1.3645e+5 (s2s) | 0.0e+0 | 3.9e-3 |
| nist_ftc_10 | 206 | 1.8832e+5 | 48495.7 | INVALID EDGE_OFF_SURFACE | 1437 | 1.8786e+5 (s2s) | 2.4e-3 DIFF | 7.5e-4 |
| nist_ftc_11 | 6 | 5129.386 | 5474.478 | ok | 64 | 5129.386 (s2s) | 1.4e-15 | - |
| pend_small_motor_385 | 88 | 23560.76 | 5285.207 | ok | 72 | 23560.76 (s2s) | 0.0e+0 | - |
| pend_bearing_holder | 26 | 15287.81 | 5476.146 | ok | 54 | 15287.81 (s2s) | 1.2e-16 | - |
| pend_bolt | 14 | 8356.315 | 5528.882 | INVALID VERTEX_OFF_CURVE,EDGE_OFF_SURFACE | 3741 | 8356.348 (s2s*) | 3.9e-6 | - |
| pend_encoder | 28 | 41653.8 | 10075.57 | ok | 198 | 41653.8 (s2s) | 0.0e+0 | - |
| pend_spoked_wheel_12T | 73 | 71323.69 | 31229.46 | ok | 392 | - | - | - |
| pend_mount_table_sharft_holder | 23 | 7848.474 | 3580.293 | INVALID EDGE_OFF_SURFACE | 4016 | 7848.447 (s2s*) | 3.4e-6 | - |
| pend_pole | 3 | 3392.92 | 2318.495 | ok | 15 | 3392.92 (s2s) | 0.0e+0 | - |
| pend_table_mount | 56 | 52608.15 | 19282.96 | ok | 80 | 52608.15 (s2s) | 2.8e-16 | - |

Not imported: none of the NIST parts (as of 2026-11-15 nist_ctc_02 and nist_ftc_07 both import and are valid; see the table row for nist_ctc_02). The rows marked INVALID EDGE_OFF_SURFACE in the table above (the two loft parts, nist_ctc_05, nist_ftc_10, pend_bolt, pend_mount_table_sharft_holder) were reported valid when re-measured on 26 Nov 2026 with `import_sldprt` + `validate(1e-6)` (the sample set is not in this checkout, so the table rows above are not regenerated and the claim is not re-checked against the current head; the file's tolerant edges carry their own edge tolerance, `build.rs::tolerant_edges`, and `ck-check` has a test that an edge tolerance widens acceptance for that edge only). Private test parts (not in the repo): three import and match sldprt2step; one file made only of surface bodies answers unsupported.body; one with a variable blend is refused (blend deviation above 0.05 mm).

## Gaps (what this reader does not do)

| Area | State |
|---|---|
| Assemblies (`.SLDASM`) | the component tree (nested sub-assemblies, per-instance transform, referenced file names, suppressed / hidden flags, configuration names) is read from `swXmlContents/COMPINSTANCETREE` by `ck-sldprt::asm` and request `sldasmTree` (book/src/io/sldprt.md); mates are read from `Contents/Config-N-MatesList` (type, name, operands, suppressed flag; see the Mates section) and the ones between principal planes are checked; in-context references and the parts' geometry are not read |
| Feature tree, sketches, dimensions, PMI, configurations | the feature list with its dimensions is read from the `KeyWords` tree, the sketches (points, lines, arcs, circles, ellipses, relations, dimensions) and the extrude / revolve parameters from the feature stream (`ck_sldprt::sketch`, [sldprt-sketch.md](sldprt-sketch.md)), and `ck-swedit` rebuilds the history from them (the section below); splines, text and offset curves in sketches, PMI and the other configurations are not read: only the body of the first / active partition (`Config-0-Partition`) is imported, other configurations (`Config-N-*`) are separate streams that are ignored. The part's stored mass properties are returned in `import.swMassProps` (from `docProps/ISolidWorksInformation.xml`) as an independent check |
| Sheet metal | the folded body imports as an ordinary solid; flat pattern, bend table and sheet-metal features are not read |
| Surface (sheet) and wire bodies | not imported; a file with only such bodies answers `unsupported.body` (the CANivore-style file made of 11 surface bodies) |
| Parasolid deltas | the `(deltas)` transmit is decoded (`xt::read_deltas`) but not applied: it holds backward undo records ending at the partition's own mark, so the partition is the current state (see Deltas). The stored mass of `nist_ftc_09` (0.4 percent above the partition body) matches the state one change back, which lacks the last cut feature |
| SolidWorks 2023 and later | only SW2022 samples (modern container, display-list version 15000) and older were available; the container and XT layers are version agnostic (schema edit scripts), but newer files are untested |
| Surfaces | not supported: cliff-edge and variable-radius blends, foreign (PE) geometry, mesh bodies |
| Approximation | rolling-ball blends, intersection curves and SP-curves are interpolated B-splines; each is reported with its maximum deviation and refused above 0.05 mm. A few parts then fail the kernel validator's tight edge / surface check (`EDGE_OFF_SURFACE`, tolerance about 1e-5 relative) although volume and area match SolidWorks to 1e-3 or better |
| Spheres | a hemisphere bounded by a great circle through the poles is re-expressed with a new axis; patches whose boundary arcs cannot be pole-free for any of 96 candidate axes are left alone |
| Speed | the reader itself takes 5 to 700 ms per part (largest NIST parts 0.3 to 0.7 s); `importSldprt` also tessellates the result for the reply, which dominates on 400-face parts (several seconds, the same cost as `importStep` of the same part) |

## Editable rebuild coverage (`ck-swedit`, 26 Nov 2026)

`cargo test --release -p ck-swedit --test corpus` over a directory of parts (`SW_CORPUS`, default `corpus-local`) imports each file,
rebuilds its feature history and verifies the rebuilt body against the file's by boolean difference. Exact = the whole history
rebuilds to the file's body; close = to within the file's own approximated carriers (relative error under 1e-3 by volume, area, box and symmetric difference); fallback = the
rebuild stops at a step and the file keeps its plain solid, with the steps before the stop as an editable prefix when they verify.
Two local corpora (files described by class; none is in the repository):

**Corpus 1, 63 files** (the sample set the numbers of `sldprt-sketch.md` use): exact 34, close 5, fallback 3, not imported 21.

| class | files | result and why |
|---|---|---|
| decoder project's test stubs | 21 | not imported, `container.no_parasolid`: 247 to 772 byte containers made by another project's writer, one stream of an XT-shaped partition (544 to 952 bytes, invented schema name, no `(partition)` description, not wrapped in the GUID block the real files use) and in some a few metadata streams. Not SolidWorks files, not parts: nothing to import |
| generated test parts (two SolidWorks versions, 20 files, plus 4 copies of them in the downloaded set) | 24 | 22 exact; 2 close (the lofts, 1.3e-5 and 4.2e-5: the file's own loft faces are approximated carriers) |
| NIST test cases | 11 | 7 exact; 1 close (25 steps, all rebuilt, 2.4e-8); 3 fallback (below) |
| pendulum and drone-style parts | 7 | 5 exact; 2 close (a modelled thread, 1.6e-7; blends on approximated carriers, 5.7e-6): every step rebuilt |

The 3 fallbacks, each keeping an editable prefix whose composition with the file's own body is exact: a model with nine drafts
(six of them skipped because no earlier face is tilted by their angle, the ninth not reproduced by either sign; the prefix ends
at a mirror whose faces the rebuilt body lacks), a draft whose faces are named by an earlier feature's cut (the face is not in the
rebuilt document), and a blend that regenerates as `blendUnsupported` (a variable or corner blend the kernel does not make). Nothing else stops a
history in the 39 parts: the steps that are not rebuilt are features with no faces on the final body (the origin 42, 3D points 28,
cosmetic threads 13, one combine, one body copy, one boss and one chamfer later consumed). So in corpus 1 there is no real part the
importer fails to import, and the rebuild stops are the draft and blend families.

**Corpus 2, 91 files** (parts from public CAD projects: gearbox and gear parts, student coursework, NIST and hobby parts; 0.04 to 66 MB): exact 32, close 0, fallback 58,
not imported 1 (`unsupported.body`: the file holds only surface bodies). 31 of the 58 fallbacks keep an editable prefix (89
steps kept of 108 read back); the rest keep the plain import. The first step that stops each fallback, by class (files):

| first stop | files | what it is |
|---|---|---|
| `Imported` / `Multi_CAD_Imported` first feature, then own features | 13 | the history starts from a foreign body (STEP or another CAD's part) and goes on with cuts, bosses, mirrors and combines on it; the body at the imported step is not in the file, so the steps are read on the final body with their material undone (`undo.rs`); in these 13 files (11 have a valid starting body) that keeps no step. Not diagnosed per file: the largest have 20 000 to 27 000 faces, mostly the imported body's and `Combine` / `Mirror` copies |
| `Combine` (bodies joined, subtracted or intersected) | 7 | a combine of several bodies; the operand bodies are not in the file and the undo does not cover a combine (it treats it as a source) |
| extrude or cut whose profile the faces do not give | 9 | no cap outline and no closed side cycles (cap rims touched by later features, side faces without edges along the direction, a floor that does not cut), one with faces that do not share a direction |
| revolve or revolve cut | 5 | generatrices with open ends, no surface of revolution among the faces, no closure of the profile on the material side |
| blend naming | 4 | a fillet strip with one tangent support left on the final body, or a face the document does not name |
| boss whose profile has spline sides (a gear tooth) and an end `up to vertex` | 3 | the profile read from the faces has the bore and the outer circle only (the spline sides are not profile segments), so the rebuilt body is the ring without teeth: refused by the verification, correctly. The only class here that is a missing curve type, not a missing feature |
| rebuilt body differs | 1 | a revolved barrel that rebuilds to within 1.1e-5 in volume and is still refused by the boolean difference |
| loft with a non-planar section | 3 | the sections are not planar; tried as a revolve, an extrude and a ruled loft |
| cut or boss on an undone start body whose material is not undone | 3 | |
| regen error in the rebuilt document | 2 | `booleanFailed`, `missingEdge` after a circular pattern or a sweep cut |
| mirror with no plane | 2 | no plane mirrors the body onto the mirror's faces |
| wrap | 2 | |
| drafted extrude, circular pattern, surface feature, nothing rebuilt | 4 | one each |

Where they stop, every one of the 58 files still imports to the file's exact solid (31 with an editable prefix in front of it); none is refused. The per-file table behind these counts is
produced by the corpus test (`SWEDIT_OUT=<file>.md`: result and, per step, kind, status and the reason).

**What the importer does not fail on.** No file of either corpus that holds a SolidWorks solid fails `importSldprt` except the one
surface-only file. All the "not imported" counts of earlier notes (21 of 63) are the test stubs above.

## Assembly trees (`ck-sldprt::asm`, request `sldasmTree`)

Written from our own reading of 16 sample assemblies (two products' CAD sets, all SolidWorks 2015+ container, 2 to 380 references each). Stream list of an assembly: the part's streams plus `swXmlContents/COMPINSTANCETREE` (XML, `sw2003` schema), `Contents/Config-N-MatesList` (mates, see below) and `Contents/DisplayLists` (large, not read).

Layout of the tree (see the module docs of `crates/ck-sldprt/src/asm.rs`): `swHeader/swFile` lists every document (type, path), `swModelList/swModel` has one entry per (document, configuration) in use, an assembly model holds `swReference` children (one per instance, with `swModelRef`, `swTransform`, `swSuppressed`, `swHidden`, `swIsVirtualComponent`, `swConfigurationName`, ...), and `swConfigurationList` names the top assembly's configurations (`swMostRecentConfiguration` marks the saved one). The top assembly is the model no reference points to; a top assembly with N configurations has N such models, one per configuration (the 16 samples have between 1 and 10).

`swTransform` is a row-vector 4x4 in metres, relative to the parent assembly. The orientation (rows are the images of the axes, not columns) was settled on the sample whose five placed parts reproduce the assembly's stored bounding box only with the row reading; on the rest of the set (symmetric rotations) both readings agree.

Results (fast profile, laptop): all 16 samples read in every configuration (871 components in the active configurations; 6 files have several configurations, up to 10), every transform is finite, a proper rotation (|det| = 1 within 1e-6) with last column `0 0 0 1`, every instance names a file, and the component count matches the tree. `asPart` gives 2 to 266 `insertPart` features per file and every document regenerates with no errors (0 to 6 ms). `sldasmTree` takes 1 to 250 ms per file, except the files with a very large display-list stream (0.8 to 1.7 s, almost all of it the container inflating the stream, up to 55 MB).

Not decoded: mate values and alignment (see Mates below), in-context references, exploded views, per-instance display state, equations, patterns of components as such (each instance is listed). Old-format (OLE2) assemblies go through the same code (the stream is read through `Container::data`, which unwraps `__ZLB`), but no OLE2 assembly was available to test it.

## Mates (`ck-sldprt::mates`, in the `sldasmTree` reply)

`Contents/Config-N-MatesList` is an object archive of the family the part feature streams use (class declarations `ff ff <schema u16> <len u16> <name>`, class references `0x8000 | n`, strings `ff fe ff <len u8> <UTF-16LE>`). Pointer: the cadmpeg notes (`docs/formats/sldprt.md` section 11.3, CC BY 4.0) name the stream and the `moMate*` classes; that is all they say, so the record layout was derived from the sample assemblies and checked against the component tree (THIRD_PARTY.md).

What was found and how it was checked:

| Fact | Evidence |
|---|---|
| `N` is the `swConfigurationId` of a configuration's assembly model in the tree (not its position in the list) | in all 16 samples (21 lists) every list's `N` equals the id of exactly one configuration of the top assembly (ids 0, 3, 4, 5, 6, 7, 9, 50 occur); a configuration without a list stores no mates of its own |
| A mate record is identified by the 19 bytes after its name string: `00 flag 00x5 b id 00x5 ff fe ff`, `b` = `40` or `c0`, `id` = 24-bit feature id (the `u32` at `b` shifted right by 8) | the pattern finds every mate the default names (`Coincident12`) find, plus renamed mates and the folder records, in all lists |
| The class of a record is the declaration before it (first record of a class) or a `u16` reference shared by all records of the class; the type is the declared class (`moMateCoincident`, `Concentric`, `Parallel`, `Perpendicular`, `Tangent`, `Symmetric`, `Coordinate`, `DistanceDim_c`, `PlanarAngleDim_c`) or, for a reference, the majority default name of the records sharing it | the reference values and the default names agree for every record that has both (no list has two types under one reference) |
| `suppressed` is the byte at offset 32 after the name | the same mate differs in exactly this byte between the lists of two configurations of one file (34 flagged in a "free" configuration, 7 in "left", none in the rest); not confirmed against SolidWorks itself |
| Operands: face references `moXxxSurfIdRep_c,<feature>,<n>,...` then `<instance>@<assembly path>`; named planes `Front Plane@<instance>@<assembly path>` | 1715 of 2526 operands name a component that exists in the tree of the list's configuration (the rest: 300 mates with an unresolved operand, 116 naming a component the configuration does not have, and operands stored as back-references); the `<assembly path>` is the path from the top assembly, so the tree path of a part in a sub-assembly is `Sub-1/Part-2` |
| Mates between principal planes can be checked from the tree's transforms (Front: normal z, Top: y, Right: x, through the part origin) | 10 mates qualify (unsuppressed, both operands principal planes of placed components, type coincident / parallel / perpendicular); all 10 hold within 1e-3 mm and 1e-6 rad, 0 are violated. The set is small and its transforms are mostly the identity, so it confirms the component naming and the operand pairing more than it confirms the transform reading (that was settled on the bounding boxes) |

Corpus result (16 assemblies, 21 mate lists, 1289 mates, 248 of them suppressed in their configuration): coincident 516, concentric 467, parallel 186, distance 57, angle 28, tangent 23, symmetric 6, perpendicular 3, coordinate 3, unknown 0 (mate folder records are skipped). Checks: 10 hold, 0 violated, 1279 unchecked (face operand 447, operand unresolved 300, suppressed 248, component suppressed in the configuration 168, component missing from the configuration 116). The geometric check therefore validates only 0.8% of the mates; the type, name, id, suppressed flag and operand strings are decoded, but whether a face mate holds is not established.

Not decoded (reply fields `value` and `alignment` are `null`): the aligned / anti-aligned flag, lock flags, distance and angle values, mate limits, the geometry stored with each face reference (local geometry and the component's transform; the layout depends on the face kind), and mates inside sub-assemblies (they live in the sub-assembly's own file). An operand whose component was written earlier in the stream is stored as an object back-reference, not a string: it is listed without a component (`component: null`). Checking face and edge mates needs the part geometry and a resolver from the feature id and index to a face; neither exists, so those mates are reported `unchecked` (reason `face-operand`) and are not claimed to hold.

The kernel has the mates the SolidWorks types map to (`mate` feature kinds coincident, concentric, distance, angle, parallel, perpendicular, tangent, lock, symmetric, width, ... in `crates/ck-model/src/features/mate.rs`), but a kernel `mate` joins two faces of the inserted parts by persistent name (`F2.S.e1@F1.1`). A SolidWorks mate names its faces by the feature that made them, and a principal plane is not a face, so `asPart` writes no `mate` feature (the reply says `mateMapping.mapped: 0` with the reason). The gap is the face resolver: from `moFromSktEntSurfIdRep_c,<feature>,<n>` to a face of the inserted part; with it, coincident / concentric / distance / parallel mates whose check holds can be written as kernel mates.

