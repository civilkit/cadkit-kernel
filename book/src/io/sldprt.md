 "notes":["a preview: the triangles SolidWorks stored when the file was saved ...",
          "bodies and colours are not told apart: every face of every body is in the one mesh",
          "the display list carries the model's update stamp (106)",
          "the file stores no mass properties for the saved configuration: the mesh could not be checked against them"]}
# SolidWorks

The `importSldprt` request reads a SolidWorks part file (`.SLDPRT`) and builds a body directly from the geometry stored in it. There is no STEP file in between. The reader is the crate `crates/ck-sldprt`, which uses no SolidWorks or Parasolid library; it decodes the file's container and the Parasolid transmit data inside it.

## Request

```json
{"type":"importSldprt","tag":"s","name":"part","data":"<base64 of the .SLDPRT file>"}
```

| Field | Type | Default | Meaning |
|---|---|---|---|
| `tag` | string | `"main"` | State that receives the body |
| `name` | string | `"part"` | Echoed as `import.name` |
| `data` | string | required | Base64 of the file (URL-safe letters, whitespace and a `data:...;base64,` prefix are accepted) |

The reply has the shape of a `regen` result with `body`, `errors` and an `import` summary. A failed import answers `body: null` with `errors: [["import", {code, params:{message}}]]` and leaves the tag's state unchanged. On success the tag holds the body, so `massProps`, `validate`, `heal`, `recognize`, `drawing` and `step` work on it.

## Pipeline

| Stage | Module | What it does |
|---|---|---|
| Container | `container.rs`, `inflate.rs` | Opens the file and extracts named streams, with an own bounded DEFLATE decoder and CRC-32 |
| Transmit | `xt.rs` | Reads the Parasolid neutral binary transmit (schema `SCH_13006` plus the embedded schema edits) |
| Intermediate form | `ir.rs` | Bodies, regions, shells, faces, loops, fins, edges, vertices, and their surfaces and curves, in metres; face colours and feature tags, body density |
| Kernel body | `build.rs` | Converts to millimetres and builds the body: solid regions only, edge ranges from the vertices, fin senses to coedge directions, seams on periodic faces, loop ordering, shell orientation |
| Metadata | `meta.rs` | Feature list, configurations, material, properties, units, versions and preview from the plain streams |

### Containers

| Kind | `import.container` | Files | Detection |
|---|---|---|---|
| OLE2 compound file | `"ole2"` | SolidWorks 2014 and earlier | First 8 bytes `D0 CF 11 E0 A1 B1 1A E1`; streams hold zlib frames |
| Block container | `"modern"` | SolidWorks 2015 and later | A block marker `14 00 06 00 08 00`; every block carries a name, sizes, a CRC-32 and raw DEFLATE data. A block is accepted only if its data inflate to the declared size and the CRC matches |

Any other file is `container.format`. The geometry sits in Parasolid transmits inside the streams, wrapped in GUIDs. The reader takes the live partition (`Contents/Config-0-Partition`). If it holds no solid, as in parts whose geometry is an imported body, the solid bodies of the free-standing part transmits are used instead (and a note says so).

## Reply fields

Real output for a 10 mm cube saved by SolidWorks 2011 (OLE2 container), with the face list shortened to two of its six entries:

```json
{"format":"sldprt","name":"part","solids":1,"faces":6,
 "unitScale":1000,"container":"ole2","schema":"SCH_2201236_20000_13006",
 "stream":"Contents/Config-0-Partition","nodes":165,
 "approximations":[],"notes":[],"swMassProps":null,
 "features":[{"id":2,"name":"Front Plane","type":"Plane","dimensions":[]},
             {"id":3,"name":"Top Plane","type":"Plane","dimensions":[]},
             {"id":4,"name":"Right Plane","type":"Plane","dimensions":[]},
             {"id":5,"name":"Origin","type":"Origin","dimensions":[]},
             {"id":18,"name":"Sketch1","type":"Sketch","dimensions":[]},
             {"id":24,"name":"Boss-Extrude1","type":"Boss-Extrude",
              "dimensions":[{"name":"D1","text":"10","value":10}]}],
 "configurations":[{"name":"Default","material":null}],
 "material":null,"customProperties":[],"configurationProperties":[],"units":null,
 "versions":{"solidworks":4700,"solidworksRelease":2011,"parasolid":"22.01","parasolidModeller":2201236},
 "thumbnail":{"mime":"image/png","width":640,"height":480,"base64":"iVBORw0KGgo..."},
 "omittedForPrivacy":0,
 "faceAttributes":[{"face":"sldprt.F1","xtFace":1,"colour":[0.792,0.820,0.933],
                    "featureId":24,"feature":"Boss-Extrude1","kind":40,"local":1},
                   {"face":"sldprt.F85","xtFace":85,"colour":[0.792,0.820,0.933],
                    "featureId":24,"feature":"Boss-Extrude1","kind":74,"local":4}],
 "bodyAttributes":[{"xtBody":2,"density":1000,"lastFeatureId":24}]}
```

| Field | Meaning |
|---|---|
| `solids`, `faces` | Solid bodies and faces built |
| `unitScale` | Millimetres per file unit; Parasolid stores metres, so 1000 |
| `container` | `"ole2"` or `"modern"` |
| `schema` | Parasolid schema name of the transmit that was read |
| `stream` | The stream the body came from |
| `nodes` | Parasolid node count |
| `approximations` | Carriers that were fitted, each `{what, maxErrorMm}`, below |
| `notes` | Free-text notes (for example that the live partition was empty) |
| `swMassProps` | Mass properties SolidWorks stored in the file (property `SW-MassProp-Config-0`, either container, when present): `volumeMm3`, `areaMm2`, `massKg`, `comMm`. An independent check of the body; `null` in the bundled samples |
| `features`, `configurations`, `material`, `customProperties`, `configurationProperties`, `units`, `versions`, `thumbnail`, `omittedForPrivacy` | The file's metadata, below |
| `faceAttributes`, `bodyAttributes` | Colour and feature of each face, attributes of each body, below |

Every metadata key is always present: a stream the file does not have gives `null` or `[]`, never an error.

## Metadata

Besides the body, a part file holds its feature tree, properties and a preview. They are read from plain streams, with no decoding of SolidWorks' own object archive:

| Field | Stream | Content |
|---|---|---|
| `features` | `swXmlContents/KeyWords` (XML; zlib-wrapped in OLE2) | The feature tree in id order: `{id, name, type, dimensions:[{name, text, value}]}`. `id` is SolidWorks' feature id, the one the faces carry. `type` is the feature type (`Boss-Extrude`, `Extrusion`, `Fillet`, `HoleWizard`, `Revolve`, `Sketch`, `Plane`, ...). `text` is the dimension as SolidWorks displays it, in the document's display units (`10`, `R1`, `360°`, `Ø20`); `value` is its number. The fixed folders of every tree (annotations, lights, bodies, equations, notes, material, favourites, history, user folders) are left out |
| `configurations` | `KeyWords` | `{name, material}` per configuration; `material` is `null` when none is assigned |
| `material` | `swXmlContents/MATERIALTREE` (UTF-16 XML), else `KeyWords` | `{name, densityKgM3}`: the material's name without its library prefix, and its mass density in kg/m^3 (`null` when only the name is known) |
| `customProperties`, `configurationProperties` | `docProps/custom.xml` and `docProps/Config-0-Properties.xml` (modern); the user-defined sections of `DocumentSummaryInformation` and `Config-0-Properties` (OLE2 property sets) | `{name, value}` of the user-defined file properties and of the first configuration's. SolidWorks' own `SW-*` file properties are not listed |
| `units` | `docProps/ISolidWorksInformation.xml` (modern) or the `ISolidWorksInformation` property set | `{system, length, angle, lengthDecimals}`: `MMGS`, `CGS`, `MKS`, `IPS` or `custom`; `mm`, `cm`, `m`, `in`, `ft`, ...; `deg` or `rad`. `null` when the file does not record them (the SolidWorks 2011 samples) |
| `versions` | `_MO_VERSION_<n>` streams; the transmit's schema name | `solidworks`: the file's version number (4700, 9000, 10000, 11000, 15000 in the samples); `solidworksRelease`: its year (2007 + n / 1000: 2011, 2016, 2017, 2018, 2022); `parasolid`: the modeller version of the transmit read (`22.01` to `33.01`) and `parasolidModeller` its number |
| `thumbnail` | `PreviewPNG` | `{mime, width, height, base64}`, the 640 by 480 preview SolidWorks saved, with any text chunks removed; `null` when the file has none |

### Face colour and feature

Every face of the Parasolid body carries attributes SolidWorks wrote: its colour and the id of the feature that built it. The kernel body has no per-face colour, so both are reported in `faceAttributes`, one entry per face built, keyed by the face's id in `body.faces`:

| Field | Meaning |
|---|---|
| `face` | The face id (`sldprt.F<n>`), unique in the part |
| `xtFace` | The Parasolid face node id. It is `n`, except in a part made of several imported bodies: each of those numbers its faces from the same start, so the later bodies' faces are renumbered to keep `face` unique |
| `part` | Index into `import.parts` of the body the face belongs to |
| `colour` | RGB in 0..1 (attribute `SDL/TYSA_COLOUR`), `null` if the face has none |
| `featureId`, `feature` | The feature that built the face (attribute `FACE_ID_2001`) and its name from `features` |
| `kind`, `local` | Two more fields of `FACE_ID_2001`. Their meaning is inferred from sample files, not documented: `kind` 40 is an end cap, 74 a side face of an extrusion or revolution, 72 a fillet face; `local` numbers the faces a feature made |

In the 41 sample parts every face carries both attributes, and every feature id is in the feature list. The 10 mm cube with a 5 mm hole tags its six box faces with `Boss-Extrude1` and the hole's cylinder with `Cut-Extrude1`.

`bodyAttributes` lists each solid body read: `{xtBody, density, lastFeatureId, name}`. `lastFeatureId` is the last feature that changed the body. `name` is the body's name where the file gives one: an imported body's own name, else, in a part of several bodies, the name of that last feature (the name the body shows under in SolidWorks); `null` otherwise. The same name is the body's `label` in `import.parts` and its entry in `body.bodyNames`. `density` is the value stored on the body (attribute `SDL/TYSA_DENSITY`); its unit is not established (the 2011 samples store 1000 and the later ones 1.0, whatever the material), so use `material.densityKgM3` for mass.

### Privacy

The same files record Windows user names (last saved by, author) and absolute paths (the folder the part was saved in, the save history). The reader does not read those fields or streams (`SW-Folder Name`, `SW-Last Saved By`, `SW-Author`, the `swXmlContents/Features` path list, `_MO_VERSION_<n>/Biography` and `History`, `ModelHeader`). Every string it does return is checked: a value that looks like an absolute path (a drive letter, a UNC prefix, a home directory) or that contains a user name the file records is left out, and `omittedForPrivacy` counts what was left out. The preview PNG is passed on without its text chunks. Tests check this on the fixtures (the user names and folders they record are read from the raw streams and must not appear in the reply) and on synthetic files with a user name and paths in their custom properties.

### A file without a body

When the body cannot be imported (`errors` is set, `body` is `null`), the reply still carries `import` with `format`, `name`, `swMassProps` and the metadata keys above, as long as the container opens. The feature list and thumbnail of a part the kernel cannot build are still available.

## Examples

The four sample parts in `crates/ck-sldprt/tests/fixtures`, imported and checked in this chapter:

| File | Container | Faces | Volume (mm3) | Area (mm2) | `validate` |
|---|---|---|---|---|---|
| 10 mm cube, SolidWorks 2011 | ole2 | 6 | 1000.000 | 600.000 | clean |
| 10 mm cube with a 5 mm hole, SolidWorks 2022 | modern | 7 | 803.650 | 717.810 | clean |
| 10 mm cube, SolidWorks 2022 | modern | 6 | 1000.000 | 600.000 | clean |
| Cone, radius 5, height 10, SolidWorks 2022 | modern | 2 | 261.799 | 254.160 | clean |

The cone's volume is the closed form pi r^2 h / 3 = 261.799. A file that is not a SolidWorks file answers `container.format`: `neither an OLE2 compound file nor a SolidWorks block container`.

## Geometry mapping

| Parasolid | Kernel | Notes |
|---|---|---|
| Plane, cylinder, cone, sphere, torus | The same analytic surfaces | Exact |
| B-surface | B-spline surface | Exact; rational weights are divided out |
| Swept, spun, offset surfaces | Extrusion, revolution, offset surfaces | Exact |
| Rolling-ball blend surface | B-spline surface | Approximated (spine sections, circular cross-sections, cubic interpolation); the deviation is reported |
| Line, circle, ellipse, B-curve | The same curves | Exact |
| Trimmed curve | Basis curve restricted to the range | |
| Intersection curve, surface-parameter curve | B-spline curve | Approximated; the deviation is reported |
| Void region | Skipped | Only solid regions are read; a second shell in a solid region is a cavity |

Parasolid has no seams. The builder adds them: a seam line on cylinders and cones, a meridian on tori and sphere bands, an apex or pole edge on caps, and the standard loops on full spheres and tori. Planar faces order their loops by signed area, curved ones by extent, and each shell is oriented by its signed volume.

Each approximated carrier is listed in `import.approximations` with its maximum deviation. An approximation that deviates by more than 0.05 mm makes the import fail with `geometry.invalid`.

## Errors

Codes are stable strings:

| Prefix | Raised when |
|---|---|
| `container.*` | `format` (neither container), `cfb` (damaged OLE2 structure), `empty`, `no_parasolid` |
| `inflate.*` | Corrupt DEFLATE or zlib data |
| `limit.*` | A safety limit: file 256 MiB, 256 MiB per stream, 768 MiB inflated in total, compression ratio above 2000, 4096 streams, 4 million Parasolid nodes, 50 000 faces |
| `xt.*` | The transmit is empty, has a bad header, schema, stream or topology |
| `topology.*`, `geometry.*` | The faces cannot be assembled, or a surface is outside what can be built |
| `unsupported.*` | `body` (the file holds only sheet or wire bodies), `geometry` (for example a self-intersecting torus) |

The reader does not panic on malformed input. A test feeds truncated, bit-flipped, zeroed and garbage-padded copies of every fixture and requires an error or a body.

## Results on a larger sample set

`tools/sldprt_check.mjs` was run over 41 public sample parts (cubes, cones, spheres, tori, lofts, blends, and the NIST test parts). Only the four fixtures above are in the repository, so the figures below (39 of 41 imported, and the rest) cannot be re-run from the repository. 39 of 41 imported. 33 passed the kernel validator. Of the 37 parts that had a reference volume (computed from a STEP export of the same part), 32 matched to the tolerance (1e-4, or 1e-3 for spline-heavy parts). Parts that failed:

- a part with a self-intersecting (lemon-shaped) torus: `unsupported.geometry`;
- a part with a B-surface whose vertices fall outside the NURBS domain: `geometry.invalid` (a vertex 2.5 mm off its spline surface);
- parts that imported but failed the strict edge-to-surface check (`EDGE_OFF_SURFACE`), all on approximated blend or intersection carriers whose deviations are at most 1e-3 mm, although volume and area match the stored SolidWorks values to 1e-3 or better.

## Limits

- Only the active configuration's body is read. `importSldprt` returns the feature tree as a list (names, types, ids and dimension values, see Metadata); equations and annotations are not read, and other configurations are listed by name only. The editable history comes from the separate [`sldprtHistory`](#feature-history-sldprthistory) request, which rebuilds sketches, extrudes and cuts, fillets, chamfers, holes, shells, patterns, mirrors, revolves and simple lofts where it can. A feature it cannot read back, or a rebuild that does not verify against the file's solid, ends the history there and the rest of the part is the file's exact solid; a part it cannot rebuild at all stays the plain imported solid.
- Only the `(partition)` transmit is applied. The `(deltas)` transmit that follows it is read but not applied: it holds the partition's undo history, ending at the mark the partition already sits at, so the partition is the finished part. On several sample parts SolidWorks' stored volume matches the state one change back (the last cut feature is missing from it), up to 0.4 percent away from the imported solid; the import follows the feature tree, not the stored mass.
- Sheet and wire bodies are not imported. A file with only such bodies answers `unsupported.body`.
- Sheet-metal parts import as the folded solid; the flat pattern and bend table are not read.
- Not supported: self-intersecting tori, B-surfaces with periodic or extended domains whose vertices fall outside the NURBS domain, variable-radius and cliff-edge blends, foreign geometry and mesh bodies.
- The oldest sample is SolidWorks 2011 and the newest SolidWorks 2022. Newer files are untested; the container and schema layers do not depend on the version.
- Speed: the reader takes 5 to 700 ms per part. The `importSldprt` reply also tessellates the body, which dominates on parts with hundreds of faces.

## Feature history: `sldprtHistory`

```json
{"type":"sldprtHistory","name":"part","data":"<base64 of the .SLDPRT file>"}
```

Rebuilds the feature history of the part (sketches, extrudes, fillets, chamfers, holes, shells ...; the crate `crates/ck-swedit`, see `docs/sldprt-editable.md`) as a part document. Read only: no tag, no state. The reply is `{ok, complete, part, outcome}` when the history is editable: `part` is a `ck-part` document that regenerates to the body `importSldprt` reads, `complete` is true when every feature is ours (false: the document ends in an `importBody` feature that stands for the rest of the file and holds the file in `blobs`), `outcome` lists every step and its check. A file that does not rebuild is not an error: the reply is `{ok:false, reason, detail, outcome}` with `reason` `import` (the file cannot be read), `noHistory` (nothing could be read back) or `notEditable`, and the caller keeps `importSldprt`. A missing `data` is an error reply.

Every reply for a file that could be read also has `read`: `{bodies, solids, sheets, faces, bodyNames, features, sketches, stream, notes}`, what the file gave whatever became of its history. A part that is nothing but imported bodies (an assembly saved as a part) has no feature to rebuild: where its bodies make one valid solid body set, the history is one `importBody` feature; where they do not all make valid solids, the reply is `noHistory` and `detail` says so in full (how many imported bodies, the first names, how many faces), instead of naming the type of the first feature.

## Preview: `sldprtPreview`

A part file stores the picture SolidWorks last drew of it: a 640 x 480 PNG thumbnail and a triangle mesh of every face (the display list). `sldprtPreview` returns both without reading the geometry, so it answers in milliseconds where `importSldprt` takes seconds or minutes on a large part. It is a preview to show while the import runs. It is not the model: nothing can be measured or picked exactly on it.

```json
{"type":"sldprtPreview","data":"<base64 of the .SLDPRT file>"}
```

Read only: no tag, no state. The reply:

```json
{"ok":true,
 "thumbnail":{"mime":"image/png","width":640,"height":480,"base64":"iVBORw0KGgo..."},
 "displayListVersion":15000,
 "mesh":{"units":"mm",
         "positions":{"$buf":0,"type":"f32","len":72,"offset":0},
         "indices":{"$buf":1,"type":"u32","len":36,"offset":288},
         "normals":{"$buf":2,"type":"f32","len":72,"offset":432},
         "faces":[{"label":{"kind":"surfId","featureId":32,"local":4,"rep":"FromSktEnt",
                            "text":"moFromSktEntSurfIdRep_c,32,4","tag":90},
                   "first":0,"count":2,"area":100}],
         "bbox":[[0,0,0],[10,10,10]],"triangles":12,"vertices":24},
 "notes":["a preview: the triangles SolidWorks stored when the file was saved ...",
          "volume: mesh 1000 mm^3; the stored volume (1000 mm^3) is rounded too coarsely to compare"]}
```

| Field | Meaning |
|---|---|
| `ok` | `true` when the reply has a `mesh`. |
| `code`, `reason` | With `ok:false`: why there is no mesh. `display.missing` (the file has no display list stream), `display.none` (the list holds no face mesh), `container.format` (not a SolidWorks file), `limit.*`. |
| `thumbnail` | The file's PNG preview, the same object as `import.thumbnail` of `importSldprt`. Present whenever the file has one, also with `ok:false`. |
| `displayListVersion` | The file's display-list version (4700 = SolidWorks 2011, 9000 = 2016, 11000 = 2018, 15000 = 2022). |
| `mesh.units` | Always `"mm"`: positions are in millimetres, in the part's own frame (the frame of the imported body). |
| `mesh.positions`, `mesh.normals` | Typed buffers of `f32`, three per vertex. Normals are the stored unit normals. |
| `mesh.indices` | Typed buffer of `u32`, three per triangle, counter-clockwise seen from outside. |
| `mesh.faces` | One entry per face, in file order: its triangles are `first .. first + count` (triangle numbers, not index offsets). |
| `faces[].area` | Area of the face's triangles in mm^2: what SolidWorks drew for the face. Compare it with the area of the imported face of the same label; a ratio (imported / stored) outside 0.9 to 1.1 is worth a warning (a face built on the wrong part of its surface leaves the body valid and shows only here), never an error. |
| `faces[].label` | `{"kind":"tag","tag":n}`: the Parasolid face tag, so the face is `sldprt.F<n>` of the imported body. `{"kind":"surfId","featureId","local","rep","text","tag"?}`: the persistent reference SolidWorks 2022 files write (`featureId` and `local` are the `featureId` and `local` of `faceAttributes`), with the tag where the record has it. `null` when the record has no label this reader finds (every face of a SolidWorks 2011 file, and the faces of a 2016 file that carry their own appearance). |
| `mesh.bbox` | `[min, max]` of the vertices, millimetres. |
| `notes` | Plain sentences: what the mesh is, what was compared (the update stamps; the mesh's volume, area and centre of mass against the mass properties the file stores), what is missing (faces without a label, labels shared by several faces, cosmetic threads left out). |
| `stale` | Present only when the file itself says the display list is older than the model: the list is written with the model's update stamp, and the two differ. The reason is the value. Show the preview with that warning. |

Only a missing `data`, or data that is not base64, is an error reply. Every other case answers `ok` with a reason.

The stored mass properties are compared in `notes` only. SolidWorks writes them when someone asks for them, so they are often older than the model: on the public sample parts they disagree with meshes that match the imported body face for face. A mesh with matching stamps can still differ from the imported body; the per-face `area` is the check for that once the import is there.

What the preview does not give: the mesh is the configuration the file was saved in; bodies are not told apart (all faces of all bodies are in the one mesh) and colours are not read; there are no edges; a label can repeat on files with patterns and copied bodies (`notes` says how many), so match those faces by their order as well. SolidWorks can save a part without its display list; the reply is then `ok:false`.

## Assemblies: `sldasmTree`

A `.SLDASM` file is the same container as a part; its component tree is the plain XML stream `swXmlContents/COMPINSTANCETREE`. `sldasmTree` reads it (read only: no tag, no state, no geometry, the referenced parts are not opened):

```json
{"type":"sldasmTree","data":"<base64 of the .SLDASM file>","configuration":"name?","asPart":false}
```

answers `{ok:true, name, configuration, configurations:[{name, active, id}], count, components, notes, mates, matesStream, mateSummary, mateNotes}`. `configuration` picks the configuration of the top assembly (default: the one the file was saved in). `components` is a tree; each entry is

| Field | Meaning |
|---|---|
| `name` | instance name as in the SolidWorks tree (`Plate-1`) |
| `model` | name of the document it is an instance of |
| `part` | file name of that document (`Plate.SLDPRT` or `Sub.SLDASM`, no folders), `null` when the tree names none |
| `kind` | `part`, `assembly` or `null` |
| `configuration` | configuration of the referenced document this instance uses |
| `transform` | 16 numbers: a 4x4 matrix, row-major, for column vectors (`p' = M p`, translation in the last column), millimetres, relative to the parent assembly |
| `suppressed`, `hidden`, `virtual`, `excludeFromBom`, `flexible` | the flags of the instance |
| `bbox` | `[xmin,ymin,zmin,xmax,ymax,zmax]` of the referenced model in its own coordinates, mm, or `null` |
| `children` | the components of a sub-assembly (a sub-assembly is expanded where it is used, once per instance) |

The file stores the transform as 16 numbers for row vectors (rows 0 to 2 are the images of the part's x, y and z axes, row 3 the origin in metres). This was checked against the assembly's own stored bounding box: placing the stored part boxes by the file's matrices reproduces the assembly box with this reading and not with the transpose (the check needs a non-symmetric rotation; the sample set has such components). The reply's matrix is the transposed, millimetre form. Only the file name of each referenced document is returned, never the folders it came from.

With `"asPart":true` the reply also has `part`: a `ck-part` document of one `insertPart` feature per placed part (sub-assemblies flattened, each part's `place` frame `{o,x,y,z}` composed through its parents; suppressed components skipped and counted in `suppressedSkipped`; `hidden` and `configuration` kept on the feature). A referenced part is a file the reply does not hold, so each feature's nested `part` is an empty `ck-part` stand-in with `"unresolved":true` and `source` the file name; it regenerates to nothing and without an error, and `unresolved` (top level) lists the file names to supply. To resolve them pass `"parts":{"<file name>":<ck-part document>}` (for example the `part` of `sldprtHistory` for that file); a supplied document replaces the stand-in (names compared without case).

More `asPart` options and fields (docs/sldprt.md, "Assembly structure in the part document"):

- `"subassemblies":"nested"` keeps each rigid sub-assembly as one `insertPart` (`subassembly: true`) whose `part` is a nested assembly document; flexible ones are flattened with a note. The default `"flatten"` places every part on its own; `partNotes` says when sub-assemblies were flattened. Any other value answers `{ok:false, code:"request.option"}`.
- `grounded: {name, by:"first-component"}` (also without `asPart`): the first component that is not suppressed; the file has no fixed flag that was confirmed. Its `insertPart` has `fixed: true`.
- `referenced: [{file, kind, supplied}]`: every document the components that are not suppressed refer to.
- `hidden` on an `insertPart` is also set when a parent sub-assembly is hidden (flattened mode).

### Mates

`mates` lists the mates of the selected configuration (read from `Contents/Config-N-MatesList`, where `N` is the configuration's `id`; `matesStream` names the stream, `null` when the configuration stores none). `"mates":false` leaves the block out. Each entry:

| Field | Meaning |
|---|---|
| `type` | `coincident`, `concentric`, `parallel`, `perpendicular`, `tangent`, `distance`, `angle`, `symmetric`, `coordinate` or `unknown` (mate folders are not listed; `mateSummary.folders` counts them) |
| `name`, `id`, `class` | the mate's name, its feature id, and the class declared in the stream (only the first mate of a class carries it) |
| `a`, `b` | the first two operands: `{component, ref, kind}`. `component` is the tree path (`Sub-1/Part-2`, as in `components`) or `null` when the stream only refers back to it; `ref` is a plane name (`Front Plane`) or a face reference (`moFromSktEntSurfIdRep_c,163,4`: the feature that made the face, and its index); `kind` is `plane`, `face`, `named` or `component`. `more` holds any further operands |
| `suppressed` | suppressed in this configuration |
| `value`, `alignment` | always `null`: distance, angle and alignment are not decoded |
| `check` | `{status, reason, residual}`: `holds`, `violated` (the tree's transforms break the mate) or `unchecked` with a `reason` (`suppressed`, `operand-unresolved`, `component-missing`, `component-suppressed`, `face-operand`, `value-not-decoded`, `type-not-checked`). Only coincident, parallel and perpendicular mates between two principal planes are checked; `residual` is the plane distance in mm or the angle error in degrees |

`mateSummary` gives `total`, `suppressed`, `folders`, `byType`, `holds`, `violated`, `unchecked`; `mateNotes` lists what the reply cannot say. Each mate also has `sides`, the number of side records found in its record. With `asPart`, the reply has `mateMapping: {mapped: 0, reason}`: the kernel face `mate` joins faces of the inserted parts by persistent name, and a SolidWorks mate names its faces by the feature that made them, so no face mate is written (the placements already satisfy the mates the file stores). See `docs/sldprt.md` (Mates) for how the stream was decoded.

### Mates as joints: `"joints":true`

With `"asPart":true,"joints":true` (and the mates not switched off; otherwise `{ok:false, code:"request.option"}`) the mates whose stored side geometry gives an exact kernel connector joint are converted (docs/sldprt.md, "Mates to joints"): one joint per pair of rigid bodies (`fastened`, `revolute`, `slider`, `cylindrical` or `planar`), written as a `connector` feature (a fixed frame) in each body's part document and a `mate` of that kind between the two connectors (`J1`, `J2`, ... after the `insertPart` features). Each mate gets

| `outcome` | Meaning |
|---|---|
| `{status:"converted", joint, components, residual}` | part of joint `joint`; `components` the tree paths of its two sides, `residual` `{distance (mm), angle (rad)}` of the mate at the stored placement |
| `{status:"skipped", reason, components?, residual?}` | not converted, and why (no counterpart for the kind, side layout not read with its version, a side not at its component's placement, does not hold, the pair's mates leave freedom no joint kind has, another mate of the same pair was skipped so the joint would leave the pair freer than the file, a part not supplied, both bodies grounded, ...) |

`mateSummary` adds `converted` and `skipped`; `mateMapping` becomes `{mapped, skipped, joints, reason}` where each joint is `{id, kind, a:{component, name, connector}, b:{...}, mates:[names], frame:{o,x,y,z}, residual:{distance, angle}}` (`component` the `insertPart` feature id, `frame` in the assembly, mm; `residual` the kernel's own check of the joint at the stored placements). Only mates whose sides were read and checked are converted; a wrong joint is worse than a skipped mate, so on any doubt the mate is skipped.

A file that is not a readable assembly answers `{ok:false, code, reason}` with a stable code: `container.*` (not a SolidWorks file), `asm.no_tree` (a part, or the tree block is damaged), `asm.format`, `asm.not_assembly`, `asm.configuration` (unknown name), `asm.cycle`, `limit.depth` (sub-assemblies nested over 64 levels), `limit.components` (over 100 000 component instances in the expanded tree, or four times that many references), and the container's own `limit.*`. Malformed input never panics.

Not read: mate values and alignment (below), in-context references, exploded views, equations, assembly features, per-instance display state, the parts' geometry. Only the top assembly's configurations are listed; a sub-assembly is read in the configuration the tree uses it in.

## Keeping the built body: `built` and `builtExport`

An `importBody` feature builds its body from the file held in the part's `blobs`; on a spline-rich part that takes minutes. The result can be kept with the document so that the next open does not build it:

```json
{"type":"builtExport","feature":"F9"}
```

answers `{ok, entries:[{feature, key, source, data, rejected?}]}`: the results of `importBody` features built from their file (`source: "built"`) or read from the document (`"saved"`) since the process started, newest last (at most four; `feature` narrows to one). Store `data` (base64 text; it may be compressed for storage) in the part's top-level `built` table under `key`:

```json
{"format":"ck-part","version":1,"blobs":{"<blob key>":"<base64 file>"},"built":{"<key>":"<base64 result>"},"features":[...]}
```

The entry is a cache and never an input. The feature computes the key itself (from the file's blob key, its own id, the kernel version and the format version), and reads the entry only when the key, a checksum and the structure of the stored body all hold; with no entry, a damaged one or one from another kernel version it builds from the file as before and the part comes out the same. The restored body is identical to the built one (same faces and names, same volume, same validity). `rejected` says why an entry under the right key was not used. See `docs/regen-cache.md`, "Saved bodies".

## See also

- [STEP](step.md), [SketchUp](skp.md), [ACIS SAT](sat.md)
- [Feature recognition](recognition.md)
- [Healing](../validation/healing.md)
- [Tolerances](../validation/tolerances.md)
