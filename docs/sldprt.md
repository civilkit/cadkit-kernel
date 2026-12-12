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
             faceAttributes:[{face, xtFace, part, colour, featureId, feature, kind, local}],
             bodyAttributes:[{xtBody, density, lastFeatureId, name}]}, ...}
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

### The oldest saves: imploded body streams (`implode`)

Files whose Parasolid transmit is version 13 (schema name `SCH_<modeller>_13006`: three parts, no embedded schema) have no
partition: each configuration's bodies are one part transmit in the stream `Contents/Config-<id>-Body`, a little-endian u32
length and then that many bytes compressed with PKWare DCL "implode" (byte 0: literals Huffman coded (1) or plain (0); byte 1:
dictionary size code 4, 5 or 6; then fixed Huffman codes for literals, copy lengths and distances, bits taken from each byte's
low end and each code bit stored inverted; the copy length 519 ends the data; the algorithm as zlib's `contrib/blast`
describes it). `implode::explode` decompresses it into a capped buffer (`limit.inflate`; damage is `inflate.implode`), and
`Container::transmits` returns the transmit as that configuration's partition, so the part is chosen as for any other file.
A body stream that does not decompress, in a file with no other transmit, is `container.corrupt` naming the stream.

Such a transmit's header has no node-type count after the schema name and its nodes carry no schema info: every node follows
the base schema `SCH_13006` (`xt::base_layout`), whose BODY is the version-13 one (it ends at `vertex`; the `index_map_offset`,
`index_map`, `node_id_index_map` and `schema_embedding_map` fields of later versions are absent). A node type the base schema
lacks is `xt.schema`. Both facts (the stream and its codec, and the short version-13 BODY) are from the Mitcad project's notes
(github.com/mitcad/Mitcad, MIT, `core/sldprt/README.md` and `core/xt/README.md`); the decoder is our own, and the tests implode
a version-13 rewrite of the 10 mm cube fixture with a small test encoder. No real version-13 file was available to check
against.

### Limits and robustness (`error::Limits`, all configurable)

File size 256 MiB, 256 MiB per inflated stream, 768 MiB inflated in total, 4096 streams, 4 000 000 XT nodes, 50 000 faces. The
decoder writes into a capped buffer, so a decompression bomb is an error (`limit.*`), not an allocation. CFB chains are checked
for cycles and bounds. The crate is `#![forbid(unsafe_code)]`; every read is bounds checked and errors carry stable codes
(`container.*`, `inflate.*`, `limit.*`, `xt.*`, `topology.*`, `geometry.*`, `unsupported.*`). `tests/import.rs::fuzz_no_panic`
feeds 130 truncated, bit-flipped, zeroed and garbage-padded copies of every fixture and requires an error or a body, never a panic.

### Which body is "the part"

The live partition of the configuration the file was saved in (`Config-N-Partition`, `(partition)` transmit) wins; its body is
the part. A file keeps one live partition per configuration it has rebuilt, each a different shape of the part, and `N` is not
always 0: the manifest `swXmlContents/Features` lists the configurations as `swConfiguration` rows, each with its stream number
`swID`, and marks the saved one `swMostRecentConfiguration="YES"` (`meta::active_config`, `SwMeta::active_config`). The feature
stream (`Config-N-ResolvedFeatures`), the configuration properties and the stored mass properties (`SW-MassProp-Config-N`) read
are those of the same `N`. Never the part (`Candidates` in `lib.rs`): a `Config-N-StockBodies` stream (the source body of an
inserted or mirrored part, under a partition header of its own), a stream under `VirtualComp/` (a part an assembly holds inside
itself; stated by the open format notes, no sample here has one), and the part transmits nested in the feature stream. The
partition of another configuration is tried only when nothing is found for the saved one, after its imported bodies and before
the ghost partition, and the import then says so in a `WARNING` note. A file with no manifest row marked (old files) has the
configuration of its partitions when they are all of one, else the largest partition first, as before. The `(deltas)` transmit that
follows it in the same stream is decoded (below) but not applied: it is the partition's undo history, and the partition already
sits at the mark the deltas call current. The ghost partition is used only as a last resort. If the partition holds no solid
(parts whose geometry is an imported body), the solid bodies of the free-standing part transmits are taken instead, as the open
readers do. Such a part (one `Imported` feature) has an empty live partition (about 300 bytes, no BODY), its solid in
`Config-0-FeatureBodies/LocalBodies` and a ghost partition holding one small template sheet face; that ghost sheet is not
imported as surfaces while a part transmit holds a solid (`sheets_from_partition`). `examples/list_bodies.rs` lists a file's
streams, transmits and bodies.

A part of nothing but imported bodies (an assembly saved as a part: one base-body feature, dozens of bodies) is the same case
with many transmits: an imported body has no state of its own in the partition, so with no later feature the partition stays
empty and every body is a part transmit of `Config-N-FeatureBodies/LocalBodies`. The rules of this fallback
(`import_container`, `build_bodies`):

- only the transmits of the `FeatureBodies` streams are taken, and of those only the saved configuration's
  (`Config-N-FeatureBodies/LocalBodies`): the part transmits nested in the feature stream are support snapshots and profile
  sheets, not bodies of the part, and another configuration's imported bodies are another shape of it;
- each body is built on its own and the bodies are then put together (they share nothing). Built in one call, the build keys
  an edge split by `body index * 1e9 + edge`, which overflows a 32-bit `usize` from the sixth body on: under wasm the splits
  of those bodies were lost and the whole build failed, while the same file imported natively;
- every transmit numbers its faces from the same start, so the XT face ids repeat from body to body (in a part of 77 such
  bodies, 2713 faces shared 1344 ids, and the face tags of the later bodies were looked up under the first body's faces).
  The first body keeps its XT numbers and each later body's are shifted past the highest number used before it, so every
  face id `sldprt.F<n>` of the part is its own; `faceAttributes[].xtFace` stays the file's number and `part` says which
  entry of `import.parts` the face belongs to. Tags are looked up by (transmit, body, face);
- a body is named: the transmit's own name (the UTF-16 name stored before an imported body's blob), else, in a part of
  several bodies, the name of the last feature that changed the body (`SldprtImport::part_names`). The name is the part's
  `label` in `import.parts`, `bodyAttributes[].name`, and the name of the body in the solid (`body.bodyNames`; a name met
  twice gets a number), also through an `importBody` feature and a STEP export;
- a body that does not build is left out with a `WARNING` note naming it and the first reason; the others still make the part;
- when no path gives a body, the error is the imported bodies' own (with the empty partition named), not the partition's
  `xt.empty`, which is the reason only for a file that holds no imported body either (`final_error`);
- a `Config-N-StockBodies` stream carries a partition header too, but holds the source body of an inserted or mirrored part:
  it is never taken.

Not done: the active configuration is not looked up (the largest live partition is taken; the configuration id is in the
Keywords stream), and a partition whose faces live only in its deltas has not been met. `examples/container_diag.rs` prints a
file's streams and transmits and runs this fallback on its own.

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
- every change has `delta_is_forward = 0`, and the chain of `preceding` marks runs from the current mark back in time to the
  initial mark (null `preceding`) with no mark met twice. The identifiers fall along it on the 38 files first measured; a
  sample of the wider corpus has them out of order, and the sections of a stream are not always in chain order either, so
  the chain is followed (`states::main_line`), not the identifiers or the stream order;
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

### Feature states (`states`)

The deltas are not applied to the part, but they are read for the history. Each backward change belongs to a mark, and a
feature record of `Config-N-ResolvedFeatures` holds a mark record whose first word is the identifier of the mark set after
that feature. Rolling the partition back to that mark gives the solid as the file had it after the feature; the mark before
gives the solid before it. `ck-swedit` uses these solids as an oracle (`oracle.rs`).

- **Main line** (`states::main_line`): from the current mark, follow `preceding` to the initial mark (null `preceding`, or
  the last mark of a final PMARK section with no map section after it). The change of the current mark is the leading
  section with the first map section; the change of a PMARK section's last mark is that section with the map section after
  it. A mark that shares its PMARK section with a later one has no change of its own. The order of the sections in the
  stream is not relied on.
- **One step back** (`states::step_back`): remove the nodes the change's map names (the change created them), restore the
  nodes of its leading or PMARK section (it deleted them), replace the nodes of its map section by these earlier images. What
  the rules do not allow (a map entry naming an absent node, a restored node that is present, an image of an absent node) is
  counted in `StepFaults`; the state is still produced, and a caller that needs a sound state checks for zero.
- **Mark records** (`states::mark_records`): the record's class is declared in another stream, so in the feature stream a
  record is its class token (u16 `8000 | index`, or `7fff` and u32 `80000000 | index`) and a twelve-byte head: u32 mark,
  u32 form, u32 word. The form is 0 or 1 (the word is then any value), or any value with the word 1 (a draft or a fillet
  writes a large form there). The token is not known: of all tokens in front of such a head, the one whose heads name the most distinct
  marks of the main line is taken, if it names at least two, most of its heads name a mark of the line and no other token
  names as many. The initial mark and the one after it (the empty part before its first feature) are named by no record
  and are left out of the match: their small identifiers occur as words of other records.
- **Which feature** (`States::marks`): the record follows the name of its feature in the stream, so its holder is the last
  feature record before it that is not a sketch or a cosmetic thread (these are stored inside their parent's record and set
  no mark).
  `States::after(id)` is the feature's state, `States::before(id)` the state one change before the feature's earliest mark.

Measured on the NIST PMI test cases (`examples/dump_states.rs`): every state named by a feature builds with no fault. The
fixture cube with a hole gives the plain cube (6 faces, 1000 mm3) one change back, and no body before the first feature.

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
| Assemblies (`.SLDASM`) | the component tree (nested sub-assemblies, per-instance transform, referenced file names, suppressed / hidden flags, configuration names) is read from `swXmlContents/COMPINSTANCETREE` by `ck-sldprt::asm` and request `sldasmTree` (book/src/io/sldprt.md); mates are read from `Contents/Config-N-MatesList` (type, name, operands, suppressed flag, side records; see the Mates sections) and the ones between principal planes are checked; with `joints: true` the mates that give an exact connector joint at the stored placements are written as joints; in-context references and the parts' geometry are not read |
| Feature tree, sketches, dimensions, PMI, configurations | the feature list with its dimensions is read from the `KeyWords` tree, the sketches (points, lines, arcs, circles, ellipses, relations, dimensions) and the extrude / revolve parameters from the feature stream (`ck_sldprt::sketch`, [sldprt-sketch.md](sldprt-sketch.md)), and `ck-swedit` rebuilds the history from them (the section below); splines, text and offset curves in sketches, PMI and the other configurations are not read: only the body of the configuration the file was saved in (`Config-N-Partition`, see "Which body is the part") is imported, the other configurations (`Config-M-*`) are separate streams that are ignored. The part's stored mass properties are returned in `import.swMassProps` (the `SW-MassProp-Config-N` property of the saved configuration in `docProps/ISolidWorksInformation.xml`; none when that configuration was never weighed) as an independent check |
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

### The file's own states as an oracle (`ck-swedit::oracle`, 30 Nov 2026)

The history is read from the final body, and a step is checked by local rules (it regenerates, its settled faces are the
file's, the volume moves the right way). The file also keeps the solid after each feature of its last rebuild (Feature
states, above), and `oracle.rs` reads them on demand (one build of the body per state asked for, kept for the part):

- `oracle::after(body, id)` / `before(body, id)`: the file's solid after / before a feature, with the surface of every face
  by the file's face id. Only for the body of the import the history is being read from.
- `oracle::steps(body, outcome)`: each step against the file's solid after that feature (`examples/oracle_steps.rs` prints
  the table). This is a diagnostic: the outcome is not changed by it.
- `oracle::regen_order`: the feature list follows the order the features were made in; a feature moved up the tree later
  still stands where it was made. The states are in the order of the rebuild, so a history that does not rebuild in the
  list's order is read again in the states' order and kept when it does at least as well (`rebuild_history`).
- `later_draft`: where the states before and after a draft show it tilting a face, a face that lay on the same plane before
  the draft is not that draft's, and of the planes a face can have turned from, the one it lay on is taken.

What it shows on the three NIST PMI test cases that do not rebuild to the end (volumes in mm3; "same" is 1e-6 relative):

| file | steps whose body is the file's | first step that is not | at the step that stops the read |
|---|---|---|---|
| ctc_02 | Boss-Extrude1, Draft1, Shell1 | Boss-Extrude3: 40 061 789 rebuilt, 40 188 852 in the file | before Fillet2 the rebuilt body is 46 651 341, the file's 47 066 074: the fillet is tried on another body than the file's |
| ctc_05 | all 17 up to Mirror1, once the tapped hole is read before the mirror (the file's order) | Chamfer1: takes 17 424 off, the file's takes 22 791 | Fillet1 is refused by the kernel (`blendUnsupported`) on a body 5 368 off the file's |
| ftc_07 | none | Boss-Extrude1: 7 677 107 rebuilt, 7 807 981 in the file | Draft5; the file rebuilds Draft5 before Boss-Extrude5, the list has it after |

So the editable prefix of ctc_02 and ftc_07 passes the local checks with bodies that are not the file's, and a kernel fillet
is not what keeps ctc_02 or ctc_05 from completing: the steps before it have to give the file's body first. The way there is
to read each feature from the file's solid after that feature (where its faces are whole) instead of from the final body;
the states and the face ids for that are here, the readers still take the final body.

### Each feature read from its own state (`ck-swedit::staged`, 30 Nov 2026)

`staged.rs` does that. For every feature, in the order the file rebuilt them, the body the readers see is the file's solid
after that feature, with the feature tags its faces had then (`States::tagged_at`): the feature is the last one of that
solid, so all its faces are there as it made them. The readers are the same ones (`read_class`), run on that solid.

- Names: a face keeps its id in the file from state to state, so the name the rebuilt document gives a face is carried by
  that id; a piece a later feature cut off a face (a new id) is named like the face of its surface and feature.
- A draft is the set of planar faces that lie on another plane in the solid before the feature than in the one after. Each
  turns about the line its two planes share; the neutral plane is the planar face that holds that line of the most faces.
- After a step that emitted features the body rebuilt so far is compared with the file's solid (`oracle::same_mass`: volume
  1e-6 relative and the centre of mass, which tells a feature put on the wrong side of a symmetric part). An extrude that
  misses is read once more with its ends from its faces alone, not from the listed depth (`profile::listed_depth`).
- A blend takes every edge of the rebuilt body between a strip's two supports that lies under the strip
  (`blend::all_edges`), not only the edge at the strip's pick point: one strip of the file can run over several edges of
  the rebuilt body (the arcs of a circle that cuts divide).
- The editable prefix of a staged read is the leading steps whose body is the file's (`keep_prefix_by`), not the local
  checks on the final body.
- A state with a face built with next to no area (`StateBody::sound` false) has a wrong volume and is not used as a check.
- Several bodies. A boss whose faces are a whole body of the file's solid after it is a body of its own (merge result off):
  `op: "newBody"`, for the drafted extrude as for the plain one (`profile::body_scope`); an add or cut whose faces lie on
  one body of several names that body as its `target`. An open cut profile on such a body closes round that body alone,
  the short way or the long way, whichever leaves the body's material after the cut untouched (`profile::open_closure`).
- A mirror whose faces are whole bodies of the solid is a `moveBody` with `copy` and `mirror` of the bodies it copied (each
  the image of another body: equal volume, mirrored centre of mass); the bodies are named by a face of the document rebuilt
  so far. A `Combine` after which the solid has fewer bodies is a `combine` union of the bodies of the rebuilt document.
- A body move gives the body and all its faces new ids in the file. The motion is found from two planar faces and the faces
  of their areas in the solid after it, and taken when it carries every face onto one of the same area (`staged::motion`);
  it is written as `moveBody`, and the names go over by the faces the motion pairs.

`rebuild_history` tries it after the listed order and the file's order, for a history that does not rebuild to the end,
and takes it when it is complete, has a longer prefix, or has the same prefix with every step checked against a sound
state. `examples/state_read.rs` reads each state as a part of its own; `SW_STAGED_DEBUG=1` prints the staged steps and,
for a step that misses the file's solid, its features and faces; `SW_STAGED_FORCE=1` takes the staged read regardless; `SW_STAGED_WRITE=<file>` writes every feature the staged read
emitted as a part document (`ck-model` example `regen_part` rebuilds it feature by feature, with each feature's error).

What it gives on the three files (steps whose body is the file's, staged read):

| file | staged | where it stops |
|---|---|---|
| ctc_05 | 23 of 26 (was 17): Chamfer1 and Chamfer2 now the file's (each ring chamfered whole) | Fillet1 (29 edges, 4 corner patches): the kernel refuses it, `blendUnsupported`, on the file's body |
| ctc_02 | Boss-Extrude3 and 4 are the file's (volume and centre of mass); from Boss-Extrude5 on the states are unsound | the side of the elliptical bosses is built with area 0.0001 in the states, so their volume is wrong; the read still stops at Fillet2 (`fillet face is a revolution`) |
| ftc_07 | 22 of 29 features, every one the file's solid in volume and centre of mass: Boss-Extrude3 as a body of its own (it added 10 932.5 as a joined boss, the file's whole frustum is 11 000.2), the cut on that body, the two mirrors of whole bodies, Combine2, Draft5, Boss-Extrude5, seven hole features, the body move | Fillet1 (12 edges, 4 corner patches, radius 3.048): the kernel refuses it, `blendFailed`, on the file's body (alone, the 4 edges between the slanted cut faces fail the same way and the 4 drafted corner edges fail the extent check; the 4 bottom edges build); VarFillet1 after it is a type the reader does not write |

### Variable-radius fillets (`VarFillet`, `blend::var_pick`, 1 Dec 2026)

A `VarFillet` is read like a `Fillet` (`Class::Fillet`), except its strips that are not round: the spline (or cone) strip
of an edge whose radius runs along it. Each such strip rests on two tangent supports, which must be planes (other supports
are refused with the reason: the kernel's variable fillet takes straight edges between two planes). The radius along the
strip is solved from its rail on the first support (the section circle normal to the edge touches that plane at the rail
point and the other plane at distance r: `r = |s_b(p)| / (1 - n_a . n_b)`), each rail point placed along the sharp edge,
whose ends are where the edge meets the strip's end faces. Both laws the kernel builds are fitted (`linear`, `smooth`:
`r0 + (r1 - r0)(3s^2 - 2s^3)`, constant past the ends); the one that fits is written, else the step is refused (radii at
inner points are not read). The feature is a `fillet` with `filletType: "variable"`, `radiusLaw`, and per pick
`radii: [near, far]`, the pick a quarter of the edge from its near end. The radii are the fitted ones: the dimensions the
file lists can be rounded (NIST FTC 07 lists 0.5079 in for a strip of 0.507855 in).

`ck_swedit::one_step(tagged, name)` reads one feature alone, from the file's solid after it, on the file's solid before it
as the start body, and runs it (`examples/one_step.rs`, `ALT=<json>` reruns the features read with fields replaced). On
NIST FTC 07: VarFillet1, 4 edges, smooth, 12.8995 -> 12.7 mm (fit residual 3e-14 mm), edge 11.4335 mm; VarFillet3, 8 edges,
smooth, 7.1222 -> 7.2136 mm, edge 2.6435 mm. The volume those numbers remove (the section area integrated along the edges)
is 1608.007 and 23.377 mm3, the file's 1607.522 and 23.324 (3e-4 and 2.3e-3; the caps of these drafted edges are not normal
to them). The kernel does not build them on the file's solids yet: VarFillet1 `blendFailed` (non-manifold and open edges),
VarFillet3 builds valid but removes 96.897 mm3 (a constant 7.12216 round on the same picks removes 23.187, the variable one
with radii 7.12216 / 7.12216001 removes 93.954). Test `tests/varfillet.rs` (the reading; the kernel's build printed).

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

The kernel has the mates the SolidWorks types map to (`mate` feature kinds coincident, concentric, distance, angle, parallel, perpendicular, tangent, lock, symmetric, width, ... in `crates/ck-model/src/features/mate.rs`), but a kernel face `mate` joins two faces of the inserted parts by persistent name (`F2.S.e1@F1.1`). A SolidWorks mate names its faces by the feature that made them, and a principal plane is not a face, so face mates are not written. With `joints: true` the mates whose stored geometry gives an exact connector joint are written as connector joints instead (next sections); without it `mateMapping.mapped` is 0 with the reason.

## Assembly structure in the part document (`sldasmTree asPart`, 12 Dec 2026)

- **Sub-assemblies.** `subassemblies: "flatten"` (the default, what the batch converter uses) places every part on its own with its composed world placement, and `partNotes` says so. `subassemblies: "nested"` keeps each rigid sub-assembly as one `insertPart` whose `part` is a nested assembly document (its parts placed relative to it, `subassembly: true` on the feature); the kernel regenerates such a document as one rigid component. A flexible sub-assembly (`swFlexible`) is flattened in that mode, with a note naming it (its parts move on their own in SolidWorks, which a nested component cannot do). Sub-assemblies below a rigid one are nested too (rigid as a whole). Mates stored inside a sub-assembly's own file are not read (the file is not opened); its parts keep their stored placements.
- **Hidden.** `hidden` is read per component and carried on its `insertPart`; a component inside a hidden sub-assembly is hidden too (flattened mode). The kernel does not act on it: hiding is the app's.
- **Grounded.** The tree stream has no fixed flag (none was found in `COMPINSTANCETREE`, and Mitcad reports the candidate byte in the mate list unconfirmed, 45 of 67 two-part assemblies). SolidWorks fixes the first component placed in a new assembly, and the tree keeps placing order, so the first component that is not suppressed is taken as grounded (`grounded: {name, by: "first-component"}` in the reply) and its `insertPart` gets `fixed: true` (every part of it, when it is a flattened sub-assembly). A file whose user fixed another component, or floated the first, is not told apart.
- **Suppressed** components (and everything under them) are skipped as before (`suppressedSkipped`).
- **Missing files.** `referenced` lists every document the components that are not suppressed refer to (`file`, `kind`, `supplied`); `unresolved` the part files that were not supplied (each such part is an empty stand-in that regenerates to nothing).

## Mates to joints (`ck-sldprt::mate_sides`, `ck-sldprt::joints`, `sldasmTree joints: true`, 12 Dec 2026)

**Source of the format facts.** The side layout of a mate record is taken from the Mitcad project's SolidWorks reader (github.com/mitcad/Mitcad, MIT, commit 222893b8: `core/sldprt/README.md` section "Mates" and the module documentation of `core/sldprt/src/mates.rs`; THIRD_PARTY.md). The code is our own, re-implemented from that description. **Checked against real files (12 Dec 2026).** The layouts were then checked byte by byte against 16 real assemblies outside the repository (62 KB to 55 MB; trees of `swVersion` 15000, side records stamped 7000, 8000, 11000, 15000 and 36000; 891 mates). Where the real bytes differ from Mitcad's description, the real bytes win; the differences are listed below. Our fixtures stay synthetic (`mate_sides::write_side`, `write_side_in`), written to the layout as found. Nothing read from a side is used until an independent check confirms it.

**Side records** (each side of a mate, module docs of `crates/ck-sldprt/src/mate_sides.rs`): two placements (`01 00 r`, nine `f64` of rotation when `r` is 1, the translation in metres and the scale `1.0`, rows as in `swTransform`; a byte `00` between them), up to 8 zero bytes, nine bytes zero but the second, then `u32` mate number (the record's feature id), in newer files the side's own entity number (a `u32` counting up through the file), the side number, a kind word below 16 and the version (5000 to 40000, a multiple of 1000). Records without a placement are −12345 three times, the kind word and the version. The geometry follows at once or 8 to 16 bytes on, in metres and top assembly coordinates: a face or axis as four `f64` of extent, a point and a unit direction, then a plane's frame, or an axis's radius, or a cone's half-angle and radius; a line as `0, length, start, direction`; an axis after a run of `ff` bytes; a point. A side kept as a Parasolid piece, or at another byte offset, is reported unread with its version (Mitcad also tries every offset up to 24; we do not guess). We also relaxed the record header to the flags Mitcad documents (byte 0 is 0 or 2, byte 4 is 0 or 1; our samples had both 0).

What the real files showed (all 16 files, every mate record):

- *Where the mate number sits.* The extra `u32` of newer files comes **after** the mate number, not before it: `mate, entity, side, kind, version`. Read the other way round, not one side in the 16 files carried its mate's number; read this way, exactly 2 sides carry it in 865 of the 891 mates (the other 26 have one, none, or three for a symmetric mate). A record with mate number 0 is the mate's own header (version stamps), not a side.
- *The two placements are not two copies.* They are equal for a top-level component. For a component inside a sub-assembly the first is the component's own placement in the top assembly and the second the placement of the top-level component it belongs to (the sub-assembly). Treating them as copies refused every side on a sub-assembly's part; now a side's component must sit at the first and belong to a top-level component at the second, which also tells a sub-assembly's part from a top-level part at the same spot.
- *Geometry offset.* 12 bytes on for every side stamped 7000 to 15000 (and the `ff`-run axis layout on 18 sides). The 4-bytes-on reading Mitcad lists matched 67 sides and gave a different (part-local) copy of the face on every one that could be compared (none of 61 agreed with the side's named copy), so it is no longer tried. 0, 8 and 16 bytes on never matched and are kept only for the older layout.
- *Names.* Files stamped 13000 and up write, before the placed sides, one record per side without a placement (−12345 three times) after the side's `instance@assembly` name, with the same geometry. A placed side takes its name from the one such record with the same geometry (899 of 974 comparable sides agree to 1e-6 mm; most of the rest are mates out of date with the tree or copies in a sub-assembly's own coordinates). Names use both spellings (`Part-2@Top/Sub-1` and `Sub-1@Top/Part-2@Sub`); a renamed sub-assembly file leaves its old name in the side, and such a side is refused (`does not name`).
- *Versions.* Side records in these files carry 7000, 8000, 11000, 15000 and 36000, whatever the tree's `swVersion`; a record keeps the version of the SolidWorks that last rewrote it. The layout above held for 7000, 8000, 11000 and 15000; the three 36000 sides were not read (reported with the version).

**Conversion** (`joints::convert`, pure math; a mate either becomes part of a joint or is skipped with a reason in `mates[].outcome`):

1. Suppressed mates (our flag byte) are skipped. Kinds with no joint counterpart are skipped: tangent, symmetric, coordinate, width, slot, unknown classes.
2. The mate needs exactly two side records carrying its own number; otherwise it is skipped with the versions found.
3. Each side's component is the component the tree places at the side's first stored placement (rotation within 1e-6, translation within 1e-3 mm) inside a top-level component at its second. A side without a placement, at no component's placement (the mate is out of date with the tree), or at several components that neither its name (its own, or the named record with the same geometry) nor the mate's operand strings single out, is refused. A side's name (`instance@assembly`, either spelling) must name the component found. Sides on suppressed components are refused.
4. The mate must hold between its two sides' geometry at the stored placement (1e-3 mm, 1e-6 rad): coincident planes coplanar, coincident points equal, a point on a plane or line, a line in a plane, collinear lines; concentric axes coaxial; parallel and perpendicular directions so. Distance (between parallel planes) and angle (between directions that are not parallel) take the stored separation and angle as their value (the dimension values are not decoded). A coincident mate between two axes, or an axis and a plane, is refused: a circular edge cannot be told from a cylinder's axis, and the two give different joints.
5. Each mate is a set of constraint rows on the relative motion of its two rigid bodies (a component, or in `nested` mode the rigid sub-assembly it is in). The rows of all mates of a pair give the free motions (null space, Jacobi on the 6x6 normal matrix, lengths scaled by the pair's size). A joint is written only when the free motions are exactly a kernel connector joint's: none (fastened), one turn (revolute), one slide (slider), a turn and the slide along its axis (cylindrical), a turn about a normal and the two slides across it (planar). A screw, a ball, a pin in a slot, or more freedom skips the pair's mates with that reason (e.g. a parallel mate alone leaves 4 free motions).
6. The joint's own rows, written from its kind and frame by separate code, must span exactly the mates' rows.
6a. A pair's joint must stand for all of the pair's mates. When a mate that is skipped (any reason but suppression) may join the same two bodies (its sides' components by placement or name, or a side that cannot be told at all), the pair's other mates are skipped too, naming it: a revolute from a concentric and a coincident mate is wrong when a tangent or a stale mate of the same two parts also holds them. On the real files this kept 102 mates out of joints.
7. In ck-wasm, each joint is then checked with the kernel's own connector records (`ck_model::features::mate_kinds::connector_joint_residual`) at the placements the document gives the two bodies (1e-6 mm, 1e-9 rad); a joint between two grounded bodies is dropped (the kernel refuses it).

**What is written.** Per joint, a `connector` feature (anchor `kind: "frame"`, the joint frame in the body's own coordinates) appended to each body's part document (the nested sub-assembly document in `nested` mode), and a `mate` of the joint's kind between the two connectors (`a`/`b` `{kind: "connector", id, component}`), after the `insertPart` features. The document regenerates with no component moved (test `crates/ck-wasm/tests/sldasm_tree.rs`: a concentric and a coincident mate give a revolute joint; the free part keeps 1 degree of freedom). Connectors are fixed frames, not anchored on faces: a later edit of the part does not move them.

**Results on the 16 real assemblies** (manual check, files outside the repository, `cargo run --example asm_mates -p ck-sldprt -- --detail FILE...`): 891 mates (125 suppressed in the active configuration); 301 converted into 226 joints (84 cylindrical, 84 planar, 45 revolute, 13 fastened, 0 slider); every joint's residual at the stored placements is below 1e-13 mm and 1e-15 rad. Joint kinds follow the mate sets: a concentric and a coincident mate (screws, washers, shafts) give a revolute, a lone concentric a cylindrical, a lone coincident a planar, three mates locking a pair a fastened. Skipped (unsuppressed mates): on a suppressed component 129, pair rule 102, out of date with the tree 69, several components at the placement 42, no placement (mates to the assembly's own planes) 37, geometry layout not read 25, no joint counterpart 24 (tangent 18, symmetric 4, coordinate 2), mate number not on two sides 15, stale name 8, does not hold 7, other 7. Mitcad reports 2,795 of 4,125 mates to 1,588 joints on its private corpus; it pairs ambiguous sides by heuristics, which we do not.

**Not done.** Face records (feature id, stamp, place) are not matched to faces, so joints are not anchored on faces; mates to the assembly's own planes (sides without placements: the most common skip after suppression, typically the first part's three plane mates) are skipped, though they could become grounding; mates whose kinds combine into a ball, a pin-slot or a screw have no kernel joint; tangent, symmetric and coordinate mates have no counterpart; mate limits, alignment flags and the dimension values are not decoded; the 36000 side layout is not read.

## Preview from the stored display mesh (`ck-sldprt::display`, request `sldprtPreview`, 1 Dec 2026)

A part file stores what SolidWorks last drew: a PNG thumbnail (`PreviewPNG`) and, in `Contents/DisplayLists` (`DisplayLists__ZLB` in an OLE2 file), one triangle mesh per face. `display::preview` reads both without touching the Parasolid transmit, and request `sldprtPreview` answers them, so the app can show the part at once and replace the picture when `importSldprt` is done. It is a preview: the mesh is not the model.

**Container.** `container::open_only(bytes, limits, want)` inflates only the blocks whose name `want` accepts (the display list, the PNG, `ModelStamps`, the `_DL_VERSION_<n>` stamps and two small property streams) and steps over every other block by the size in its header. Should the display list not be found that way, `open_only_every_marker` looks at every marker. An OLE2 file is read whole.

**Face records** (`uoTempFaceTessData_c`; layout in the module docs of `crates/ck-sldprt/src/display.rs`): triangle count, strip lengths, `f32` positions in metres and unit normals, then a trailer. The triangles are strips without an index list; triangle `j` of a strip is vertices `j, j+1, j+2` with the first two swapped for odd `j`, which is the winding of the stored normals on every face of every sample (a face where it were not is turned round and counted). Records with triangle count 0 are polylines of cosmetic threads, nested in the trailer of their face; they are passed over. Records are found by their array headers and accepted only when the counts agree (triangles = sum of strip length - 2, both arrays as long as the strips), which gave no false record on any sample.

**Labels.** Read from the trailer after the three empty arrays `8,100,2,0` `12,100,2,0` `12,100,2,0`, the uv flag and its two `f32` arrays:

| Display list | Files | Label |
|---|---|---|
| 15000 (SolidWorks 2022) | generated primitives, fixtures | the Parasolid face tag, and the persistent reference `mo<Kind>SurfIdRep_c,<feature>,<local>` (the `featureId` and `local` of `faceAttributes`) |
| 11000 (2018) | the 11 NIST parts | the Parasolid face tag (followed by the surface's direction and a type code 4001..., which is what the reader checks before it takes the tag) |
| 9000 (2016) | 8 public parts | the Parasolid face tag at the end of the record: exactly the reader's face ids on 6 of the 8 files; not found on faces that carry their own appearance (the other two files: no face, and 24 of 28 faces, labelled) |
| 4700 (2011, OLE2) | generated primitives | not read (the mesh is) |

A label that is not found in a checked layout is left out, never guessed.

**Is the mesh as new as the model?** Two cheap checks, neither reads the geometry:

- *Update stamps.* `ModelStamps` is `u32 time | u32 stamp | u32`, `_DL_VERSION_<n>/DLUpdateStamp` is `u32 stamp | u16`. In all 29 public files that have a display list and both stamps, the two stamps are equal (two public files without a display list have a display stamp behind the model's). In one large private file they differ (the display list is 150 updates behind). Unequal stamps set `stale` with the two numbers. This reading of the stamps is ours, from those files; no file was available where SolidWorks itself was known to have saved a stale list.
- *Stored mass properties* (`SW-MassProp-Config-N`: volume, area, centre of mass) against the mesh. Reported in `notes` only. They are written when someone asks for them and are often older than the model: on the public parts they disagree with a mesh that matches the imported body (stored volume 5000 against 8282 mm^3 of both the mesh and the reader on one part, 6000 against 3354 on another; the centre of mass of nist_ftc_10 is 62 mm off while volume and area agree to 0.3 %).

Neither check proves the mesh equal to the body the reader builds. On the 77-body private file the stamps are equal and four faces of two ring bodies still reach 6 to 8 mm past the reader's body.

**Stored face area as a check of the reader** (`DisplayMesh::face_areas`, `DisplayMesh::area_ratios`, `AreaRatio::warning`). The mesh says how large SolidWorks drew each face. A face the reader builds on the wrong part of a closed surface (the complementary band of a torus) leaves the body valid, and its area is then far from the stored one. `area_ratios` takes the reader's face areas by label (face tag, or `(feature, local)` where tags repeat from body to body) and gives reader / stored per face; outside 0.9 to 1.1 is a warning (`AreaRatio::EXPECTED`), never an error, because the list can be stale and triangles under-measure a small curved face. The `sldprtPreview` reply carries the stored `area` of every face so the comparison can be made after the import; the request itself cannot make it (it does not read the geometry).

Results on kernel `main` eb310175 (fast profile, laptop; test `crates/ck-sldprt/tests/display.rs`, `SW_CORPUS` set):

| file | file MB | faces (= reader) | stored triangles | reader triangles | volume vs reader's mesh | box diff mm | face area reader / stored | decode ms |
|---|---|---|---|---|---|---|---|---|
| nist_ctc_01 | 0.52 | 139 | 2886 | 2620 | -0.043 % | 0.000 | 0.999 to 1.009 | 2.8 |
| nist_ctc_02 | 1.21 | 488 | 21232 | 22631 | -0.022 % | 0.000 | 0.994 to 1.014 | 14.4 |
| nist_ctc_03 | 0.41 | 139 | 3368 | 2800 | +0.035 % | 0.000 | 0.999 to 1.004 | 2.7 |
| nist_ctc_04 | 0.85 | 406 | 14014 | 11796 | -0.006 % | 0.000 | 0.998 to 1.014 | 7.3 |
| nist_ctc_05 | 0.46 | 156 | 6816 | 9252 | -0.023 % | 0.339 | 0.996 to 1.012 | 4.6 |
| nist_ftc_06 | 0.61 | 144 | 7098 | 9376 | -0.033 % | 0.000 | 0.997 to 1.014 | 4.9 |
| nist_ftc_07 | 1.02 | 272 | 9842 | 34118 | -0.005 % | 0.002 | 0.990 to 1.014 | 7.6 |
| nist_ftc_08 | 0.90 | 249 | 7502 | 5476 | -0.001 % | 0.000 | 1.000 to 1.014 | 6.6 |
| nist_ftc_09 | 0.80 | 125 | 6454 | 4196 | -0.010 % | 0.000 | 1.000 to 1.007 | 5.6 |
| nist_ftc_10 | 0.98 | 206 | 10954 | 23678 | -0.032 % | 0.009 | 0.997 to 1.014 | 9.2 |
| nist_ftc_11 | 0.27 | 6 | 3550 | 11592 | +0.030 % | 0.019 | 1.000 to 1.004 | 2.6 |

On all 11 the tags are exactly the reader's face ids, every face is compared, no face area is more than 2 % from the reader's and the stamps are equal. "decode ms" is `display::preview` alone (container, inflate, decode, check). The 0.339 mm of nist_ctc_05 is the reader's box falling short of 279.4 mm (11 in), not the mesh. The other 28 public parts with a display list (primitives of 2011 and 2022, 8 parts of 2016) have the reader's face count and its mesh volume within 0.6 %.

Request `sldprtPreview` (fast profile, native, the whole request with its base64 and JSON): nist_ctc_01 7 ms, nist_ftc_07 15 ms (reply 0.2 and 0.5 MB, of which 58 KB JSON, the rest typed buffers). Two large private parts: a 52 MB file with a 9.8 MB display list (1711 faces, 150 299 triangles) decodes in 70 ms, and a 6 MB file of 77 bodies with a 15 MB display list (2716 faces, 242 222 triangles) in 90 to 130 ms; every face of both carries a tag and a reference (display lists 13000 and 15000). The request around the decode costs what any request with the file in it costs: 540 ms in all for the 52 MB file, almost all of it the base64 and JSON of the message, which `importSldprt` pays as well. Not measured in the wasm build.

Not done: bodies are not told apart and colours are not read (`uoBodyPropInfo_c`, appearance slots); labels of display lists 4700 and of 9000 faces with an appearance; edges (the per-vertex edge ids are in the trailer); other configurations (the list is the saved one only). SolidWorks can save without the display list: the answer is then `display.missing` or `display.none`.
