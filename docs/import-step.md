# importStep: a STEP body held by the part

## Problem

A part could only be built from sketches and operations. A file converted from another CAD system often starts from a solid that exists only as a STEP body, followed by sketches and operations that act on it. Without a feature that holds such a body, the importer had to drop it and everything after it had nothing to act on.

## Decision

A feature `importStep` carries STEP text and yields its solids as bodies when the part is regenerated.

- Where the text lives: a top-level `blobs` table in the part, `{ "<sha-256 hex>": "<STEP text>" }`, and the feature names a key (`blob`). Inline `step` text is also accepted for small files. A table was chosen over inline text because the regen cache key hashes the JSON of each feature on every request; a 50 MB file inline would be hashed every time. With a key the feature adds 64 characters to the hash.
- Cache soundness: the table is not part of any cache key, only the key the feature names is. So the kernel checks, each time the feature runs, that the key is the SHA-256 of the text. A cached state therefore always belongs to the data its key names. Hashing only happens when the feature runs, not on a cache hit.
- Text, not base64: STEP is text, and JSON stores it directly. The file keeps its size apart from escapes. Parts that hold large blobs should be stored compressed by whatever container the application uses.
- Reader: the existing `ck-io` STEP reader (the one behind the `importStep` protocol message). `ck-model` now depends on `ck-io`; there is no cycle. Units are converted by the reader.
- Naming: faces are `<feature id>.I<solid>F<n>` from file order. The reader numbers them deterministically, and the names are rebuilt from the file on every run, so they survive a save and a load. Edges have no names of their own and are picked by their faces like everywhere else.
- Several solids: each solid is a lump; `body` names them `<body>`, `<body> 2`, ... The solids are added with the separate-bodies rule, so a feature in the middle of a history does not unite them with existing bodies.
- Errors: `importStepInvalid` with `detail` (and `reason`, `entity` when the reader gives them). Truncated or hostile text returns this error; the tests cut a real file at many places.
- Healing is a choice of the feature, `heal: true`; without it the body is the reader's result after the lumps are rebuilt, as before. The protocol message heals by default; a feature that changed geometry silently would be surprising inside a history, so the part says so. A converter that restates a part's geometry as STEP can write some faces turned the other way: read as it is, the solid is open or has a wrong volume (a cube with one face turned reads at two thirds of its volume), healed it is the solid of the source. `heal: true` runs the message's repair (`ck-heal`, all fixers, tolerant edges) after reading and before the lumps are rebuilt again; the flag is part of the feature, so it is part of the regen cache key. Leave it off for the STEP of the program that made the part.

## Parts that are not solids, and Repair Part (2026-10-31)

An import never keeps a mesh or a half-built solid.

- The STEP and SolidWorks readers leave out a face they cannot build (with its reason: code, face id, message, and the surface it lay on when that could be read) instead of failing the whole file; the file is refused only when nothing could be read. STEP surface models (`SHELL_BASED_SURFACE_MODEL`) are read as parts too.
- Each part is then checked on its own (`ck_heal::honest::sort`, validator at 1e-6): a valid solid joins the solid body; any other part with faces becomes a surface body of exactly those faces; a part with none is refused. Every part carries its reasons in plain words.
- `importStep` feature: surface bodies are `<id>.P<k>` (k = the part's place in the file) and the feature carries the warning `importStepParts {detail, solids, surfaces, refused, parts}` (the "needs repair" mark). The `importStep`, `importSldprt` and `importSkp` messages reply `import.parts` the same way (STEP / SolidWorks: the valid solids as `body`, the others in `surfaces`; SketchUp keeps every piece in the body and only reports which pieces are solids). `step` on an import tag writes its surface bodies too.
- `repairPart {target, gap = 0.2, patchHoles = true}` (modelled on SolidCraft's Repair Part, PR #8676): rebuilds the left-out faces on their own surface, sews free edges within `gap` (at most 1 mm), fills flat holes, and reports per surface body what it did (`repairReport`). A part that comes out valid joins the solid body. Curved holes are reported, not filled (no curved patch yet). Refusals: `repairTarget`, `repairNothing`, `repairGap`.
- A time limit that runs out during the read (`featureTimeMs`, default 120 s where the host has a clock, as in the app) refuses the read: `importStepInvalid` with `reason: "budget"`, reported by the regen as `featureBudgetExceeded` (with `stoppedIn`). Before (2026-12-11), the measures behind the per-part check gave up quietly once the limit had passed (a signed volume stops at 0), so every solid failed `VOLUME_NONPOSITIVE` and came in as a surface body: a large multi-body file held with `heal` regenerated to volume 0 with no error. Raise `featureTimeMs` for such a file.
- SolidWorks solids get the tolerance-only pass (`ck_heal::tolerant_only`) before they are judged, as a healed STEP import does: edges that follow their faces only to the file's accuracy get a tolerance, nothing else changes.

## importBrep: the shape a FreeCAD document stores (BRep text)

An FCStd document keeps the result of every feature as OCCT BRep text (the `*.brp` members). When the app cannot rebuild a feature tree it can fall back to that stored shape: `{type: "importBrep", tag?, name?, data: "<BRep text>", heal?, unit?}` reads it into the tag's state with the reply of `importStep` (`body`, `surfaces`, `errors`, `warnings`, `import: {solids, faces, unitScale, warnings, parts, heal?}`), sorted the same way (`ck_heal::honest`): a valid solid joins `body`, any other part is a surface body `<id>.P<k>` with the `importStepParts` warning. Reader: `crates/ck-io/src/brep_text/` (`parse.rs` the text, `geom.rs` curves and surfaces, `build.rs` the shape graph). Written from the format itself; the text is data only.

Options. `heal` is `importStep`'s (on by default; `false` or `"off"`, or `{tol, sew, fixSmall, fixOrientation, tolerant, cap}`). `unit` is only `"mm"` (or `1`): the text has no units and FreeCAD stores millimetres; anything else is refused with `brepUnit` (scale the body afterwards). The tolerant-geometry pass (`ck_heal::tolerant_only`) always runs after the read, as for a SolidWorks part, on top of the file's own vertex and edge tolerances (kept when above 1e-6 mm, capped at the validation cap).

Numbering. OCCT numbers faces and edges in order of first appearance in a depth-first walk of the shape (the same record placed by the same location is one), and FreeCAD's `Face5` / `Edge12` are those numbers. The reader keeps them: face `n` is named `I<part>.F<n>` (`part` = the solid or surface the file puts it in, from 1) and `import.sourceIndex` lists them:

- `faces: [{index, id, part, kind, status: "built" | "refused", reason?}]`, in map order; `kind` is the file's surface kind. A refused face is left out of its part (which then comes in as a surface body) with the reason.
- `edges: [{index, faces: [face index...], mid, start, end, kind, length, degenerate}]`, in map order. An edge has no name in the body; pick it by the faces that use it (`I1.F5`, `I1.F7`) and its `mid` point, as the fillet and chamfer features do. A degenerate edge (a pole or cone apex) has no curve and no counterpart in the body, but keeps its number.
- `import.root` says what the root shape is (`solid`, `compound`, `compsolid`, `shell`, `face`); `import.freeCurves` counts the wires, edges and vertices that belong to no face (a sketch's shape is only those; it is refused with `noSolid`).

What is read: planes, cylinders, cones, spheres, tori, surfaces of linear extrusion and revolution, Bezier and B-spline surfaces (rational and periodic), offset surfaces over those; lines, circles, ellipses, parabolas, hyperbolas, Bezier and B-spline curves (rational, periodic); the pcurve of every edge on every face (a seam edge's two) when the file has them, else computed (planes and other non-periodic faces); nested locations; vertex and edge tolerances; face, wire and edge orientations; compounds, compsolids, shells (one lump per solid, faces-only shapes as one surface body per shell and one for loose faces). A left-handed placement of a cylinder, cone, sphere or torus (a mirrored part) is read as the right-handed frame with `u` reversed, and a cone's `v` (along the generator in OCCT) is turned into the kernel's (along the axis).

Not read (the face, or the whole shape, is refused with the reason): offset curves, 2D parabola / hyperbola pcurves, a location with scale or mirror, an edge without a 3D curve, an offset of a cone, of a left-handed surface or of another offset, a parabola or hyperbola as the profile of an extrusion or revolution, a face on a periodic surface whose edges have no usable pcurve. Triangulations and polygons in the file are a cache and ignored.

## Not done

- Importing only some solids of a file, and moving or rotating the body at import: use `moveBody` after the feature.
- Removing unused blobs: left to editors.
