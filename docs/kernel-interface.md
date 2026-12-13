# Kernel interface

A summary of how a host talks to the kernel. The full reference is the book in `book/src/protocol/`
(overview, replies and buffers, regeneration, queries, errors, native service); this page is the short
version, checked against `crates/ck-wasm/src/lib.rs`, `crates/ck-server/src/lib.rs` and
`crates/ck-server/src/reply.rs`.

The transport is one JSON request in, one framed reply out. The same call is served by the WebAssembly
module (`ck-wasm`) and by the local HTTP service (`ck-native`), which wraps the same `ck_server::handle`.

## WebAssembly exports and imports

| Export | Meaning |
|---|---|
| `memory` | linear memory |
| `ck_alloc(n) -> ptr` | allocate `n` bytes (at least 1) for a request body; ownership passes to `ck_request` |
| `ck_request(ptr, len) -> u32` | run one request; returns the length in bytes of the whole reply frame |
| `ck_reply() -> ptr` | pointer to the last reply frame |
| `ck_commit() -> ptr`, `ck_commit_len() -> u32` | a static build identifier string |

| Import (module `env`) | Meaning |
|---|---|
| `ck_panic(ptr, len)` | called with the panic text before the module traps |
| `ck_now() -> f64` | a millisecond clock, used for `ms`, the time budgets and the progress throttle |
| `ck_unix_ms() -> f64` | wall-clock milliseconds (time stamps in exported files) |
| `ck_host(kind: u32, ptr: u32, len: u32) -> i32` | an event from inside a running request; `kind` 1 is regen progress (below). Return 0; non-zero is reserved (a future "stop"). Added in December 2026. |

Every import is required at link time: a host that lacks one gets a `LinkError`, so a host should fill any
function import it does not know with a no-op returning 0 (`WebAssembly.Module.imports(mod)`; `WasmHost` in
`packages/kernel-client` does). The release profile uses `panic = "abort"`, so after a panic the host should
discard the instance and create a new one. A constant clock works but disables the time budgets.

**Progress (`ck_host` kind 1).** While a regen runs, the outermost regen posts a UTF-8 JSON object at
`ptr`/`len`, for example
`{"i":1234,"n":2828,"reused":800,"id":"f1234","name":"Fillet 12","type":"fillet","ms":251300,"phase":"regen"}`:
`i` of `n` features are done (features resumed from the regen cache or suppressed count as done, so a resumed
regen starts at e.g. 2400 / 2828), `reused` of them came from the cache, `id`/`name`/`type` are the feature about
to run, `ms` is the time since the regen started (0 with a constant clock). Posts go out for the first feature,
then at most one per 250 ms of the kernel clock, for the last feature, and once at the end with `i == n`. Copy
the bytes out during the call. Nested regens (inserted parts, mates) do not post, and the reply is the same
whatever the host does with the events. Design: `docs/regen-progress.md`.

A call is: `ck_alloc(len)`, copy the UTF-8 request body to the returned pointer, `ck_request(ptr, len)`, then
read that many bytes at `ck_reply()`.

## Request

```json
{"id": 7, "msg": {"type": "regen", "tag": "main", "part": { ... }, "opts": {"upTo": 3}}}
```

- `id` is ignored and not echoed.
- `msg` must be an object and `msg.type` a non-empty string. `msg.tag` names the kernel state the message
  uses (default `main`); `msg.debug: true` adds timing information to the reply.
- Failures of the envelope itself are error replies, not traps: `bad request: the body must be JSON {id, msg}`,
  `bad request: msg must be an object`, `message without a type`, `unknown request <type>`.

The kernel answers 64 request types (the `REQUEST_TYPES` table in `crates/ck-server/src/lib.rs`), for example
`ping`, `regen`, `massProps`, `measure`, `step`, `importStep`, `importBrep`, `validate`, `heal`, `inspect`, `describe`,
`resolve`, `check`, `refDiff`, `section`, `probe` and the `dfm*` queries. Feature operations (extrude, fillet,
shell and so on) are not request types: they are feature types inside the part document sent with `regen`.
A part is a JSON document with `format: "ck-part"` and a `features` array; see `book/src/format/`.

## Reply frame

```
[u32 LE: json_len][json bytes][spaces up to a multiple of 8][buffer 0][buffer 1]...
```

- The JSON is `{"ok":true,"result":...,"ms":...}` or `{"ok":false,"error":"...","ms":...}`. An error reply
  has no binary area. `ok: true` only means the request ran; failures the request models (a feature that cannot
  be built, validator findings, an unparseable import) are reported inside `result`.
- Bulk arrays are views into the binary area: `{"$buf": i, "type": "f32|f64|u32|i32|u8", "len": n,
  "offset": o}`. Buffers start at the 8-aligned end of the padded JSON and are packed in creation order;
  `offset` is a byte offset from the start of the binary area.
- A `regen` result's `body.mesh` (`positions`, `normals`, `mids`, `triFace`) and `body.silhouette` are
  buffer-backed.

## `regen` result

`regen` runs a part document, stores the body under its tag for later queries, and returns an object whose
first keys are always present:

```jsonc
{
  "errors": [],       // failed features: [featureId, {code, params}]; a failing feature does not fail the request
  "components": [],   // inserted parts: {id, dof, place}
  "planes": [], "markers": [], "sketches": [], "sketches3": [], "curves": [],
  "body": null,       // the solid, or null when the document makes none
  "surfaces": []      // sheet bodies: [featureId, body]
}
```

`body` carries the bounding box, the faces (id, kind, whether planar, the feature and entity that made it),
the edges, the silhouette and the display mesh. Optional keys follow when they have content: `threads`,
`limits`, `assembly`, `warnings`, `featureTimes`, `cacheStats`, `partVersionNewer`. Options in `opts` include `upTo`
(regenerate only the first n features), `solveSketches`, `sketchStatus`, `featureTimeMs` (default 120 s),
`regenTimeMs` (default 15 min), `featureTimes` (adds the per-feature build times `featureTimes:
[{id, type, ms, reused?}]`; also added unasked when a time limit cut the run short), `autoHeal`, `noCache`, `noView`,
`cacheStats` and `validate`. The complete field list is in `book/src/protocol/regen.md`.

### Regen cache and time limits

`featureTimeMs` and `regenTimeMs` are not part of the regen cache key, so one document keeps its cached states whatever
the limits. Each stored state remembers what building it took (the host clock, summed over the chain of features from the
first one, plus its slowest single feature). A request is served from a stored state only if that build would have met its
limits: total time <= `regenTimeMs` and slowest feature <= `featureTimeMs` (the default feature limit counts; `0` or none =
unlimited; the default regen limit counts too). Otherwise that state is skipped, a shorter stored prefix may serve
instead, and the rest is rebuilt under the request's limits, with the stored prefix's build time already counted against
`regenTimeMs`, so a repeated preview with a tighter limit stops with `featureBudgetExceeded` / `regenBudgetExceeded`
exactly as a cold run would, never an instant `ok`. Without a host clock times are 0 and every state fits. A run a limit cut
short stores no state and no display snapshot, so it cannot be replayed later. Test: `crates/ck-wasm/tests/regen_cache_limits.rs`.

### Result check (`opts.validate`)

After every feature that changed the body, the kernel judges the result and blames the feature only for faults it added
(compared with the body after the previous feature, so imported defects are not repeated). `opts.validate` is `"off"`,
`"warn"` (default) or `"error"`. Topology faults (open or non-manifold shell, open loop, inside-out solid) give a
`resultInvalid` entry; deeper findings (edge or vertex off its surface, crossing loops; only on bodies under 300 faces)
give `resultSuspect`. Both carry `detail`, `check` (the first fault's code), `entity` and `count`. In `warn` both are
warnings and the body is kept. In `error` a `resultInvalid` fails the feature (the body rolls back); `resultSuspect`
stays a warning. The deeper checks stop after 300 ms, so they can only be skipped, never time out a regen. The topology checks
have their own larger limit (1500 ms). If even they could not finish on the clock, the feature is "not judged": one
`resultUnchecked` info warning is given (`detail` names the checks that did not finish), no fault count is recorded, `error`
mode does not refuse the feature, and the next feature is not blamed for what the unchecked one left.

Verdicts are keyed by the body's arena lengths and a digest of every entity: topology, alive flags, tolerances, vertex
positions, edge curves, pcurves, face surfaces and senses. A feature that flips a face or raises a tolerance is
therefore judged again, even when the vertex counts and coordinates are unchanged. A feature counts as "left the body
as it was" only when the key is unchanged.

An `insertPart` only appends the part's lumps to the body. In that case the check can look at the appended part only and
keep the previous counts, but only when all of these hold:
- the previous verdict is of exactly the body before the insert (same key), found no topology (tier-1) fault, and
  measured every lump from its own faces;
- the earlier entities are unchanged (same lengths and digest), and no entity refers across the boundary between old
  and new;
- the part checks clean on the clock, and every lump in it is also measured from its own faces.

"Measured from its own faces" means the lump's volume is the per-face sum from the origin. It is not that when the lump
is not exactly its own closed components, or when the quick sum cancels. The volume is then integrated about the
bounding-box centre of the whole body, so another part far away can change that lump's verdict.

Every other check is a sum over single entities or over groups joined by shared topology, so under these conditions the
result equals the whole-body check. In any other case the whole body is checked, which reports the fault in the usual
words. Without the shortcut, a document of N inserts cost N whole-body checks, which grows quadratically.

Tests:
- `central_validate::tests` (unit, including the counterexamples of a review: a lump split across lumps, an open patch
  measured about the centre, a thin plate far away);
- `inserted_parts_are_judged_the_same_by_their_part_alone_as_by_the_whole_body` in
  `crates/ck-model/tests/central_validate.rs`.

### Exact bounds and `boundsPartial`

The bounding box in a `check` reply (`measured.bbox`) is exact: edge extrema plus a search of the curved faces for
peaks inside their trim. That search obeys the work budget (`featureTimeMs` / `regenTimeMs`). When the budget runs out
before every curved face was searched, the box can be smaller than the body, and the reply says so with
`measured.boundsPartial: true`. The key is absent when the box is complete. Treat a partial box as a lower bound only
(do not conclude that a part fits an envelope from it). In the crate, `ck_ops::bbox::widen_by_faces` and
`ck_ops::agent::exact_bbox` return a `complete` flag for the same reason.

## `cellGrid`: vents, grilles and perforations

One feature cuts a regular grid of cells through a flat face or round the wall of a cylinder (`crates/ck-model/src/features/cell_grid.rs`,
tests `crates/ck-model/tests/cell_grid.rs`). It is a cut: the cells are built as one tool (a lump per cell) and removed in a single boolean, so
there is one history entry, one set of parameters and stable names however many cells there are. Round a cylinder the cell outlines are laid on the
developed wall by the `wrap` machinery (walls radial, cells keep their arc length at the face radius).

```jsonc
{"type":"cellGrid","id":"G","face":"F2.C1",              // a planar or cylindrical face (name or {face})
 "shape":"hex","size":8,"web":1.5,"margin":4,           // rect | circle | hex | slot
 "stagger":true,"angle":0,"depth":"through",
 "area":{"width":60,"height":40,"offset":[0,0]}}         // or "sketch":"S3" (+ "profiles"), or "rows":4,"columns":6
```

| field | meaning |
|---|---|
| `face` | required. A planar face (cells go against its outward normal), or a cylindrical face, outside or a bore (cells go into the wall) |
| `shape`, `size` | `rect`: `size` number (square) or `[width, height]`; `circle`: diameter; `hex`: distance across flats (two flats parallel to the grid x axis); `slot`: `[length, width]`, long side along x, round ends |
| `web` | wall left between neighbouring cells (default half the smaller cell size). Sets the pitch: `size + web` in x and y; for a staggered hexagon the honeycomb pitch `(size + web) * 0.866` by `size + web` |
| `pitch` | `[px, py]` (or one number) between cell centres; wins over `web` |
| `stagger` | every second column moves half a row pitch (default true for `hex`) |
| `margin` | clear distance from the area boundary to every cell (default `web`) |
| `angle` | degrees, turns grid and cells about the area centre |
| `rows` + `columns` | exactly that many, centred on the area; both or neither. Without them the grid fills the area with the most whole cells (lattice offsets for even and odd counts are tried) |
| `area` | `{width, height, offset:[dx,dy]}`: a rectangle centred on the face bounding box middle, moved by `offset`; omitted sides default to the face size. No `area` and no `sketch`: the whole face (cells stay `margin` from its edges and holes) |
| `sketch`, `profiles` | flat faces only: the closed regions of a sketch in the plane of the face are the area (a hole in a region stays uncut) |
| `depth` | a number (blind, mm) or `"through"` / absent. Round a cylinder "through" measures the wall at the cells and stops 15 % (at least 0.1 mm) beyond it |
| `keepPartial` | default `false` (whole cells only). `true` on a flat face also cuts the cells that cross the face's outline or a hole, trimmed to the face (the face edge keeps no margin). Left out as slivers: a cell wholly inside that would leave a wall thinner than `web` to an edge, and a crossing cell with less than `max(web^2, 0.25 mm^2)` left on the face. An explicit `area` or `sketch` still holds whole cells; only the face edge trims. The marker adds `partialCells` and `droppedSlivers`. Round a cylinder `true` is refused (`invalidValue` on `keepPartial`) |

Cylinder: `area.width` is arc length (mm) at the face radius, `height` is along the axis, `offset` is `[arc, axial]` from the angle 0 of the face and the
middle of its length. Without `width` the area is a RING: the column count is `floor(circumference / px)` (made even for a staggered grid so the
pattern closes), the pitch is widened to `circumference / columns`, and the seam of the face falls between two columns. A ring cannot be turned.

Names. The walls of a cell are `<id>.S.c<j>r<i>e<k>`: column `j` and row `i` counted from the middle of the lattice (a minus sign is written `m`,
`cm2r1e0`), `e<k>` the k-th edge of the outline (rect 0-3, circle 0, hex 0-5, slot 0-3: bottom line, right arc, top line, left arc). A cell keeps its
name when the web, size or area change as long as it stays at the same lattice position. Blind flat cells also leave floors `<id>.C1~<n>` (n over the cells in row-major order).
The regen `markers` carry `[id, {cells, columns, rows, pitch:[px,py], shape, surface:"plane"|"cylinder"}]` (the live cell count).

Errors (each has a cause and an action in the registry): `nothingToCut` (no body), `missingReference` (face), `invalidValue {field, detail}` (bad parameter),
`cellGridFaceUnsupported {faceKind}` (not flat or cylindrical), `cellGridCellsOverlap {gap, pitch, size}` (cells larger than their pitch: the
wall between two neighbours is 0 or negative), `cellGridWebTooThin {gap, min}` (wall under 0.02 mm), `cellGridEmpty` (no whole cell fits),
`cellGridOutsideFace {cells}` (the counts or area need more room than the face gives), `cellGridTooMany {count, max}` (over 1000 cells),
`cellGridSolid` (a through cut on a solid cylinder: give a depth), `cellGridFailed {detail}` (the cut would leave an invalid body or split it, the depth
reaches the axis, a tool could not be built) and the boolean errors. A failed feature leaves the body as it was. Round a cylinder, hexagon, circle and
slot cells have curved or slanted tool walls built as B-spline rails within 0.001 mm (`wrapApproximated` warning when the fit stops early); rectangles are exact.

Limits: `keepPartial` on flat faces only (a cylinder cuts whole cells); a partial cell that would split the part in pieces is refused with `cellGridFailed`; no cell shapes from a sketch (a Voronoi or sketched cell is C01); cylinders only (no cones, spheres, free-form
faces); a sketch outline only on flat faces.

## Variable fillets: radius law and points

A `fillet` with `filletType: "variable"` rounds each picked edge with a radius that changes along it
(`crates/ck-ops/src/blend/interp.rs`, tests `crates/ck-model/tests/blend_variable_law.rs`,
`blend_variable_ftc07.rs`). The fields are additive: a document without `radiusLaw` and `points` builds as before.

```jsonc
{"type":"fillet","id":"F3","filletType":"variable",
 "radii":[12.7, 12.9],                    // [near, far]: near = the end of each edge nearer its pick point
 "radiusLaw":"smooth",                    // "linear" (default) | "smooth"
 "points":[{"at":0.5,"radius":14}],       // optional inner radii, at = fraction of the edge from the near end
 "edges":[{"faces":["F2.S.e1","F2.S.e2"],"at":[60,0,1]}]}   // a pick may carry its own "radii" and "points"
```

| field | meaning |
|---|---|
| `radiusLaw` | `"linear"`: straight between the radii (two radii: the round is an exact cone, as before). `"smooth"`: `r0 + (r1 - r0)(3s^2 - 2s^3)` between consecutive radii, `s` the fraction of the span; no slope at the two ends of the edge and constant past them (SolidWorks' smooth transition: the VarFillet faces of NIST FTC 07 follow it to 3e-7 mm); at an inner point the slope is the monotone (Fritsch-Carlson) one, so the radius never leaves the two radii next to it |
| `points` | `[{at, radius}]`, `0 < at < 1` increasing, `radius > 0`, numbers or expressions; on the feature (every edge) or on one pick (that edge, in place of the feature's) |

The sections are circles in the planes normal to the edge, tangent to both faces. Built by lofting the tool through
stations graded towards the radius points and the edge ends; the radius of the built surface follows the law to about
6e-6 of the radius change, and the volume agrees with the integral of the section area along the edge to 1e-7 of the
removed volume (box edge, radii 1 and 3). Same limits as before: straight edges between two planar faces (other edges
answer `blendUnsupported` with the reason), edges that meet at a vertex must agree on the radius there
(`variableRadiusMismatch`). An edge end whose end face is not normal to the edge (a drafted wall) is accepted.

Refusals: `invalidValue {field: "radiusLaw", detail, hint}` (any other law), `invalidValue {field: "points", detail,
hint}` (a point off `(0, 1)`, out of order, a radius not above 0, not a list), `blendTooLarge` (a radius, also at an inner
point, wider than a face of the edge).

## Local service

`ck-native` serves the same messages over HTTP on `127.0.0.1` (default port 7461), with a token and optional
browser pairing; one session per worker thread, each with its own kernel state. See
`book/src/protocol/native-service.md` and `docs/native-service.md`.

## History

The wire format was originally matched against an earlier build of the kernel; the regression gate can
still compare against such a build when one is available, but it is not required (see the README).
