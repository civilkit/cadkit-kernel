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
  "components": [],   // inserted parts: {id, dof, place, partial?}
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
`cacheStats`, `validate` and `noEffectOk` (a cut proved to miss the body keeps it, with the warning `cutNoEffect`
instead of the error). The complete field list is in `book/src/protocol/regen.md`.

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
mode does not refuse the feature, and the next feature is not blamed for what the unchecked one left. A feature that
succeeds only after its own time limit (`featureTimeMs`) or the regen's has passed is not judged either (`detail` says
so): the checks would read a cut-short volume as an inside-out solid. A fillet or chamfer is still judged, on a clean
time budget of its own. Every check (including one owed by a skipped result in a nested part) runs on such a clean budget, so a limit passing
while it runs cannot cut it short.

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

Inside an inserted part's own regen (always `warn`), only the results whose check can change the outcome are judged: a
fillet's or chamfer's (refused with `blendResultInvalid` when invalid) and an `insertPart`'s. The other results' warnings
and verdicts were never read (the nested regen keeps only the part's body, errors and connectors), so they are not
judged. Their verdict is still owed by the body's key: when a judged feature follows on that same body, the body is
judged whole then, exactly as the skipped feature's check would have judged it, and that is the baseline the blend is
held to. The inserted part comes out the same where no time limit decides (when a feature's or the document's time limit
decides, the two can differ, because the check runs at a different moment), and the insert's own check still judges it as
placed. Tests:
`only_the_deciding_checks_give_the_same_errors_blend_verdicts_and_bodies` (`crates/ck-model/tests/central_validate.rs`) and
`crates/ck-wasm/tests/nested_checks.rs` (whole regen replies against hashes saved from the code before).

An inserted part that fails to build (`insertPartErrors`) keeps its place: the body its own build reached (the features
that built, the failing ones left out) is placed as the component, and its entry in `components[]` carries
`partial: true`. The error then has `shownFaces` (its face count) and the cause "shown as far as it builds". It is not
placed, and the error has `notPlaced` (the reason in plain words, used in the cause) and `notPlacedDetail` (developer
text), when:
- a feature of the part ran out of time (`...BudgetExceeded`): what it reached would depend on the machine;
- the part's first solid feature (the first that is not a sketch, plane, axis, connector or curve) failed: what built
  after it is not the part (a part that inserts parts has no such feature);
- its place cannot be found;
- the placed body does not pass every check of the central check (tier 1 and tier 2, whatever its size), run to the end
  under a work limit of 200000 loop polls (`PARTIAL_CHECK_WORK`; `ck_check::Ctl::work_limited`). The limit never reads
  the clock, so a document gets the same answer on every machine, and a check cut short by the limit refuses. This
  check is needed because the nested regen judges few of its results and the insert's own check runs only on a feature
  that succeeded. It is stricter than the check of a part that builds, which keeps a faulty result with a warning and
  runs tier 2 only below 300 faces and within 300 ms. What it guarantees is what the checks look for: shell and loop
  topology, edges and vertices on their curves and faces, loop crossings, closed lumps of positive volume. It does not
  guarantee the body is what the part was meant to be;
- the placed part, judged by the central check like an insert that builds (so its verdict stays the baseline of the next
  feature), is refused (`error` mode) or gets `resultInvalid` / `resultSuspect` (`warn` mode): it is taken off again.

An insert whose part builds but whose placed result the central check refuses (`error` mode, `resultInvalid`) has its
body rolled back, and its entry in `components[]` and the face and edge ranges of the body it appended are taken off with
it, as for a placed failed part: no component is left without its geometry. In `warn` mode the result is kept with the
warning, and so is its component.

A failure in a part inserted in the inserted part also carries `innerDetail`, the path down to the failing feature
(`J1 > F4: missingSketch`). The kernel only marks the component. Drawing a partial component differently, and warning
on export, mass properties or a BOM while one is present, is the client's job.
Tests: `crates/ck-model/tests/insert_failed_part.rs`.

### Exact bounds and `boundsPartial`

The bounding box in a `check` reply (`measured.bbox`) is exact: edge extrema plus a search of the curved faces for
peaks inside their trim. That search obeys the work budget (`featureTimeMs` / `regenTimeMs`). When the budget runs out
before every curved face was searched, the box can be smaller than the body, and the reply says so with
`measured.boundsPartial: true`. The key is absent when the box is complete. Treat a partial box as a lower bound only
(do not conclude that a part fits an envelope from it). In the crate, `ck_ops::bbox::widen_by_faces` and
`ck_ops::agent::exact_bbox` return a `complete` flag for the same reason.

### Booleans that change nothing are checked: `issue: "overlapMissed"`

A cut that removes nothing (`cutNoEffect`) and an intersect that leaves nothing (`intersectNoOverlap`, `combineEmpty`)
are answers about the operands sharing no volume, and the boolean reached them from its intersection curves. Before
either is returned, an independent check (`ck_ops::boolean::overlap::witness`) samples a grid of points on each
operand's faces, kept inside the face's own trim loops, and tests them against the other solid: a cheap screen (the
distance to the other solid's nearest boundary feature and the side it gives), then ray parity against the other's faces
in six fixed directions (at least three inside, none outside). A point inside the other solid farther than a clear
margin (2000 times the welding tolerance, at least 1e-4 of the operands' size) from its boundary proves an overlap; the
boolean then fails with `booleanFailed` and `params.issue: "overlapMissed"`, `at` (the point), `depth` (its distance
from the other solid's boundary), `detail` and `hint`, instead of the wrong no-op. A tool that misses, touches at a point
or along a face, lies in a hollow, or overlaps by less than the margin keeps `cutNoEffect`. The check runs only on those
no-op answers, and only when both operands are closed. An intersect feature whose result has faces but next to no volume
(1e-9 of the lump's or less, which the feature treats as empty) is checked the same way before it counts as empty.
Revolved closed sketch splines, whose two-lap profile used to lose every intersection curve this way, are cut to one lap
before the boolean, as extruded ones were. Booleans on such rings that used to fail or come back as a silent no-op now
succeed, so features after them are reached for the first time: a fillet or chamfer on the arcs where a plane meets the
ring's revolved face can leave its trim edges 1e-3 to 3e-3 off that face, which the blend keeps with a `resultSuspect`
warning (blends are refused only above 1e-2, `ck_ops::blend::guard::WELD_OFF`). Tests: `crates/ck-model/tests/revolve_closed_spline_cut.rs`,
`crates/ck-model/tests/boolean_no_op_cost.rs`.

Cost. Only the faces whose box meets the other operand's box are sampled, the grid per face shrinks (from 20 x 20 to no
fewer than 4 x 4) once many faces are sampled, at most 400 points per side are screened (the nearest-feature search
visits the other solid's faces in the order of their box distance and stops at the first box farther than the best
feature found), and at most 64 per side go on to the ray test. A no-op cut next to a body of several hundred faces costs
milliseconds to tens of milliseconds, not seconds.

What it does not catch. It is a sampled search, not a proof of disjointness:
- An overlap that falls between the grid points can be missed. Measured: a box of 10 with a ball of radius 3 sunk 0.02
  into it is missed (found from a depth of 0.05); a plate of 1000 with a ball of radius 1 sunk 0.15 is missed (the margin
  there is 0.14; found from 0.2); two crossing 1 x 1 bars of length 20 or more, which share 1 mm3 at a depth of 0.5, are
  missed (found at lengths 5 and 10); two balls of radius 50 that overlap by 1 mm (a 78 mm3 lens) are missed (the grid on a
  sphere face is 18 by 9 degrees, the lens cap 8 degrees).
- The grid is coarser beside a body with many faces near the other operand (n x n per face with n = sqrt(24000 / faces
  sampled), from 20 down to 4), so more overlaps are missed there than the figures above suggest. Measured: a 60 x 40 x 4
  plate carrying a cell grid (918 faces, grid 5 x 5), tilted 4 degrees and dipping 0.2 or 0.3 into the top of a box
  (11 and 22 mm3 shared) is missed; the plain 6-face plate in the same place is found, and at 1 and 2 degrees of tilt
  both are found. A full 20 x 20 grid on every face found the 4 degree dips but cost seconds per no-op cut on such
  bodies.
- Unions are not checked, and neither is a cut or intersect that changed the body: the check judges only the no-op
  answers. A boolean that loses intersection curves can still return a wrong changed body; where such a body is invalid,
  the feature's central result check reports it (`resultInvalid` / `resultSuspect`), otherwise nothing does.

### Small and far overlaps of analytic solids are built exactly: `issue: "overlapUnresolved"`

The boolean loses shared parts that are small against the operands or their distance from the origin (a lens of two
balls 2e-5 thick, a cone's tip 1e-4 into a block, coaxial tori overlapping by 0.01, balls 1e5 from the origin) and the
sampled check above does not see them. So when an intersect finds nothing in common, a cut finds nothing removed or a
split cannot be made, and both operands are analytic solids that reduce to a plane problem (`ck_ops::boolean::reduce`),
the result is built exactly instead:
- two solids of revolution about one axis (balls, ring tori, cylinders, cones, a box with a face square to the axis
  whose sides stay clear of the result): the common part of their meridian sections, revolved;
- two prisms along one direction (cylinders, boxes): the common part of their sections (or a cylinder's section less a
  parallel cylinder's that spans its height), extruded over the heights both span;
- a prism split square to its axis: its section extruded over each side of the plane.

The solids are recognised from their faces alone and confirmed by their closed-form volumes; the result must have the
closed-form volume of its plane region (Pappus' rule or area times height, to 1e-6), validate clean, mesh cleanly (the
validate request's witness) and be one solid (two for a split), or it is not returned. Its faces carry the names of
the operand faces they lie on. An intersect that finds nothing is refused as `intersectNoOverlap` ("share no volume")
only when that is shown: by the exact reduction, by a plane between the operands (`ck_ops::separation`, bounds of each
face's support function), or by faces of the two that nowhere meet with each boundary outside the other solid (a tool in
a cavity; `ck_ops::boolean::apart`). Otherwise it is `booleanFailed` with `issue: "overlapUnresolved"`, `detail` (why it
could not be shown) and `hint`. A lump the boolean never runs on (its box is clear of the tool's) is passed over only
when a plane is proved between them from the faces' support bounds (both made of planes, balls, tori, cylinders and
cones); with any other face, the box of the face grids decides, as for the tool. The reduction's own "nothing in common" is believed only after the boolean found nothing and
with that proof too, never in place of a boolean error. One consequence: in a part of several bodies, a body with faces
the proof cannot bound (screw, sweep, offset, blend or spline-revolution faces) whose box meets the tool's is not shown
to be untouched, so such an intersect is refused as `overlapUnresolved` where it used to keep that body as it was.
Tests: `crates/ck-model/tests/exact_small_overlaps.rs`.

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
A law that is one radius everywhere (both radii, every point, one conic `rho`) on an edge the variable builder does not
take (a circle or ellipse rim, a spline) builds the constant fillet of that radius, checked as the constant fillet is.

Every variable fillet is checked independently where it is built (tests `blend_variable_gaps.rs`): the body's volume
against the section integral of the law, each section cut down to the end faces (square or oblique, flush on a plate),
the mitre planes of a corner and the rounded part of a partial edge (`startOffset` / `endOffset`); a corner of three
rounds against the material its ball patch takes off. Where that reference does not describe the body the fillet is
refused (`blendUnsupported`, detail "cannot be checked independently" and why): an edge end on a curved face or on more
than one other face (an earlier round, a hole wall), a concave round meeting another picked edge or ending on a face not
square to it (square facing either way along the edge is accepted: the side walls under a pocket's ceiling edge), three
rounds at a corner whose edges are not square to each other, and two rounds at a corner that is not its own mirror image
in the plane between the two edges (a 90 degree edge meeting a 104 degree one: the mitre would leave a step). Past an
end where the body ends at a plane leaning from square, the check's sections run out to where that plane has cut all of
the section, found from the end face and the section alone, and the tool runs on at least that far; where the law's
run-on cannot reach (a size falling toward that end) the fillet is refused (`blendUnsupported`, detail "...to leave the
end face"). (The constant fillet's straight tool runs on as far too, `r tan(lean)` past the vertex on a square edge, and is cut
by the end plane itself; it used to stop r + 1 past it and leave a notch in front of a face leaning more than about 53
degrees, or carve up to r + 1 into material the body has beyond a short end face. Such a round that takes material
beyond its end face's plane is refused (`blendUnsupported`, detail "...beyond the plane of the face its edge ends
on..."). An edge that stands at a slant on a floor the body goes on past (a drafted boss's corner edge on its plate,
where every other edge at the foot is concave) is run on the same way and cut by the floor's plane; it used to stop
flush with a cap square to the edge that dug into the floor (0.156 deep at r 3 on a 3 degree draft). The same check
refuses a round that takes the floor's material past its plane: at an end that is not such a foot (the corner of a
basin's rim, whose other rim edge is convex) the round still stops flush, and where that takes material past the end
wall's plane it is refused. An equal-distance chamfer runs on to a leaning end plane and is cut there like the round;
chamfers have no check of material past their end planes, and curved floors are not checked. Its exact volume check covers these ends, and two convex rounds at a corner of the face they share with the
third edge sharp, `A c90 r / tan(theta / 2)` less per edge; such a corner that is not square is built as the mitre of the
two rounds on the bisector plane. Two rounds of two radii at such a corner are cut one after the other, each tool ending at the
plane of the face its edge ends on: they are the union of the two rounds; run on past that plane, the second tool kept
up to 4% of the change inside the rounds. The second tool's end sits on the first round's surface, so its plane is
taken from the face the edge ended on before the feature; without it an obtuse corner (150 to 170 degrees) was left
part-cut. After the build, sample points along both edges out to where the second round's spring line crosses the first,
`r / sin(phi)` plus 2 r, are checked against the union of the two rounds, and a body that differs is refused
(`blendVolumeMismatch`, detail "at the corner ... where two rounds of radius ... meet ..."). Limit: a corner of two
radii that this check cannot judge (an edge shorter than about 4 r, more than 24 such corners in one fillet, or a point
the classifier's rays split on) is refused (`blendUnsupported`, "... a corner of rounds of unequal radii is built only
where it can be checked ..."); a short second edge at an obtuse corner kept up to 3 mm3 of its round. One radius at
such a corner is not affected.) Where two
picked edges' laws differ off a shared corner, the rounds still meet in the mitre plane with a step between their sections
(`cornerNotTangent`; OCCT blends a patch, within 5e-4 of the volume in the blend corpus). Bands: the two-station linear
law (a ruled cone) 1e-7 of the volume; every other law 5e-5 of the material the round takes off (the graded loft follows
the ordinary laws to 1.4e-5 of it). A law other than the two-station linear one whose size changes by more than 1 mm per
mm of edge anywhere (radius points close together with very different radii) is refused before building
(`blendUnsupported`, detail "...changes too steeply..." naming the stretch, the hint the spacing it needs): a 3 mm rise
over 0.044 mm of a 40 mm edge was built 4e-4 of the round off its law.

Refusals: `invalidValue {field: "radiusLaw", detail, hint}` (any other law), `invalidValue {field: "points", detail,
hint}` (a point off `(0, 1)`, out of order, closer than 0.001 of the edge to another point or to an end, a radius not
above 0, not a list), `invalidValue {field: "radii", detail,
hint}` (also a pick's own radii that do not evaluate to finite numbers), `blendTooLarge` (a radius, also at an inner
point or between two radius stations, wider than a face of the edge; an edge of either face inside the strip the round
takes from it, a slot or hole across the contact line, found exactly rather than at sample points; with a detail naming
where).

## `boundarySurface`: one Coons patch on four boundary curves

A sheet (a surface body under the feature id, like `sweepSurface`) on ONE four-sided, bicubically blended Coons patch
through four boundary curves, optionally tangent (G1) to neighbouring faces. It reuses the Coons blending of the n-sided
`fill` (`ck_geom::nsided::coons_patch`) and its cross-tangent builder (`cross_from_normals`).

```json
{"type": "boundarySurface", "id": "B1",
 "boundaries": [{"kind": "edge", "faces": ["F2.C1", "F2.S.e1"]}, "S2", "S3", "S4"],
 "continuity": ["G1", "G0", "G0", "G0"], "neighbours": ["F2.C1", null, null, null]}
```

| Field | Default | Meaning |
|---|---|---|
| `boundaries` | required | Four curve inputs in any order (each a curve or sketch id, one curve reference `{kind: sketchCurve \| edge \| curve}`, or a list of references making one side). They are put in loop order and each is turned to start where the one before it ends; the per-boundary arrays, the marker and the errors keep the order as listed. |
| `continuity` | `"G0"` | `"G0"` \| `"G1"`, or an array of four. `G2`/`G3` are refused (`boundarySurfaceContinuity`). |
| `neighbours` | | Array of four: the face a `G1` boundary is tangent to, or `null`. A `G1` boundary given as an edge reference with one face uses that face. |
| `tolerance` | `0.001` | Largest distance (mm) of the patch's sides from the curves. |
| `gapTolerance` | `1e-5` | Largest gap (mm) between boundary ends at a corner (and inside one boundary's chain). |
| `angleTolerance` | `0.1` | Largest angle (degrees) to a `G1` neighbour along the boundary. |

Result: surfaces `[[id, sheet]]` with one face `<id>.P` (in loop order from boundary 0 the sides are v = 0, u = 1,
v = 1, u = 0; the loop runs from boundary 0 to the earlier listed of the two boundaries it meets, and the normal follows
it by the right-hand rule). Marker `[id, {kind: "boundary", faces, area, continuity,
boundaryDeviation, angles, cornerAngles, samples, degree, count, deviation}]`: `boundaryDeviation` and `angles` (per
boundary, degrees; `null` for G0) are measured on the built patch.

**What the check guarantees.** The sheet is returned only when checks independent of the construction pass: each side
within `tolerance` of its curve both ways (curve to patch at 65 even points and at every knot / piece end of the curve
with three points inside each span, so a narrow feature of the curve cannot fall between samples; patch to curve at 4
points per span of the patch's grid), the patch corners on the loop corners, no fold (area element and normal on a grid
at least as fine as the patch; this also catches a fold in one plane), no self-intersection (24 × 24 mesh), the G1
angle at 41 points per G1 side, the patch leaving each G1 side away from the face (outward normal × loop direction of
the face's own edge; a G1 side along no edge is refused where it lies inside the face or where a step of 1e-3 of the
face's size lands on it), and edge/loop validity. Before the build the loop itself is checked (four sides, closed,
gaps, a corner gap wider than `tolerance` refused as `boundarySurfaceGap`, crossings, corner angles away from 0 and 180
degrees, a G1 boundary on its face and the adjacent boundaries in the face's tangent plane at its corners).

**Refused because the check cannot see them:** a boundary whose shape structure is not known: anything but lines,
circles, ellipses, conics, sinusoids, B-splines, chains of these, offsets in a plane or along a plane / cylinder / cone /
sphere / torus face, projections onto such faces, and iso-line edges of such faces or of B-spline faces
(`boundarySurfaceCurveType`; convert the curve to a spline first), and a boundary with more than 5000 spans
(`boundarySurfaceTooDetailed`; the whole check then stays under a second).

Refusals (each with `detail` and `hint`; registered in `messages_table.rs` and `docs/error_codes.json`):
`boundarySurfaceNoInput`, `boundarySurfaceSides {count}`, `boundarySurfaceGap {gap, gapTolerance, boundaries, at}`,
`boundarySurfaceNotChain`, `boundarySurfaceNotClosed {gap, boundaries, at}`, `boundarySurfaceCorner {angle, at}`,
`boundarySurfaceCrossing {boundaries, at}`, `boundarySurfaceContinuity {boundary, face, angle, angleTolerance, at}`,
`boundarySurfaceDeviation {deviation, tolerance, at}`, `boundarySurfaceFolds {at}`, `boundarySurfaceCurveType {boundary}`, `boundarySurfaceTooDetailed {boundary, spans}`, `boundarySurfaceFailed`. Two- and
three-sided loops are not offered (use `fill` with `patch: "nSided"`); there is no G2. The new type adds a feature kind
only: existing documents reply byte for byte as before. TypeScript: `BoundarySurfaceFeature` in
`packages/part-model/src/features.ts`. Book: `book/src/format/features-surfaces.md#boundarysurface`.

## `solvePoses`: `values`, each driver at the solved pose

An ok pose carries `values`, an object `{"<mateId>": number}` with one entry for every hinge and slider mate (mate kinds
`hinge`, `revolute`, `slot`, `slide`, `slider`), driven by the pose or not; degrees or mm, with the sign and turn convention of a
request and of `drivers`, measured from the placed parts. A refused pose (`ok:false`) has no `values`. `distance`, `angle`,
`gear`, `screw` and `rackPinion` mates are not listed (they have no value measured from the parts).

```jsonc
{"ok":true,"places":[...],"values":{"M1":90,"M2":90}}
```

A hinge value past 180 that the request set comes back as set. A hinge the pose did not set is counted on from the pose before:
where its whole turns are not known (on a closed loop, on a moving part), by less than half a turn, so in one pose that sets M1
to 200 a second hinge on the same axis reads -160. A mate whose value cannot be measured (no creation pose or connector frame,
a slot with no direction) is left out. The values can be sent back as a pose, except both sides of a coupling (`couple`, gear,
rack, screw): drive one side only.

## `stretch` mate: a spring that compresses and extends in motion studies

Motion places parts rigidly. A `stretch` mate adds an optional, display-only axial scale of one part per motion pose, so a spring
between a seat and a moving retainer is drawn compressed or extended. It adds no unknown to the solve: the scale is computed from
the solved pose. Code: `crates/ck-model/src/features/motion_stretch.rs`; tests `crates/ck-model/tests/motion_stretch.rs`.

```jsonc
{"type":"mate","id":"F20","kind":"stretch",
 "part":"F7",                  // the part to stretch: its insertPart id (or a face of it)
 "toA":"F2.C1@F1.1",           // planar face on another part: the seat (stays put relative to the part)
 "toB":"F2.C0@F5.1",           // planar face on another part: the retainer (usually on a part that moves)
 "minScale":0.2, "maxScale":5, // optional band of the scale (defaults shown)
 "axis":[0,0,1],               // optional: the stretch direction in the part's own frame
 "tol":0.5}                    // optional, a plain number: how far (mm) each end may lie from its face
```

- **No faces on the part.** A real spring (a wire swept along a helix) has no face square to its axis: its ends are small discs cut
  square to the wire, and the coil touches the seat and the retainer only tangentially. The part's ends are therefore its
  extremes along the axis. A mate with `a` or `b` is refused (`mateGeometry`, detail "faces a and b on the part are not supported;
  its ends are its extremes along the axis").
- **Axis.** The shared normal of `toA` and `toB`, which must be parallel or anti-parallel within 1e-6 rad
  (`mateStretchTargetsNotParallel`, detail with the angle). With `axis` (part frame) the extremes are taken along it; it must agree
  with that normal within the same angle (`mateStretchAxisMismatch`); either sign.
- **At creation** (the pose the earlier mates leave): the part is meshed (chord 1e-4 of its diagonal, between 0.001 and 0.05 mm);
  the mesh vertices and the part's vertices give the seat-end and retainer-end extremes. `freeLength` L0 = their distance along
  the axis; `gapA` = seat extreme to `toA`, `gapB` = `toB` to retainer extreme (signed, usually near zero for a tangent coil). The
  true extremes lie at most one chord beyond the mesh's. Refused: a part with no length along the axis, `toA` and `toB` in one
  plane, a face of the part that does not mesh (`mateGeometry`); scale 1 outside the band (`mateStretchScaleOutOfBand`); the
  creation pose failing the check below (`mateStretchCheckFailed`, `mateStretchOffFace`); `minScale`/`maxScale` not finite,
  `minScale` <= 0 or above `maxScale`, `tol` not a plain number of 0 or more (an expression string such as "0/0" is refused)
  or larger than the free length L0 (`tol: 1e308` would switch the landing test off), `axis` not three numbers or zero
  (`invalidValue`).
- **The ends must touch the faces when the mate is made.** `tol` defaults to `max(10 x chord, 1e-3 x L0)` (about 0.03 mm for a
  40 mm spring). A creation gap or overlap larger than `tol` at either end is refused (`mateStretchGapTooLarge`, detail with both
  gaps: "place the stretch mate after the mates that put the part and the faces in place, or set tol if an air gap is
  intended"). The gaps are measured at the regen state where the stretch mate stands, so **make the stretch mate after the mates
  that put the seat, the retainer and the part in place**: a retainer brought onto the spring by a later mate leaves a large gap
  at creation and is refused. An intended air gap (a spring that sits loose) needs an explicit `tol` at least that large. This
  rule is new in the fix of the first version (`stretch-fix`); a document whose spring was made with a gap and no `tol` used to
  be accepted and is now refused. Each end must also sit over its face: every point of the end (the part's points within the
  sideways allowance below of its extreme along the axis), projected onto the face's plane, must lie inside the face's own
  outline (its trimming, not the infinite plane) within the mesh and rounding error, `chord x max(1, s) + t`
  (`mateStretchOffFace`). That allowance does not grow with `tol`: an air gap's `tol` never lets an end hang off the side of
  its face. Known limit (a conservative refusal): only the end's own points are tested, so a wire end that straddles the edge
  of a hole in the seat (part of it over the hole) is refused although a real wire would rest on the edge.
- **One stretch per part, no stacking.** A second stretch mate on a part that already has one is refused (`mateStretchTwice`). A
  stretch whose `toA` or `toB` lies on a stretched part, or whose part carries `toA` / `toB` of another stretch, is refused
  (`mateStretchStacked`): a stretched part's faces are drawn somewhere other than where its mates hold them. Both are refused
  when the later mate is made (either order) and checked again for every motion request.
- **Per pose**, after the solve: D = distance between the posed `toA` and `toB` planes along the axis; s = (D - gapA - gapB) / L0;
  the part is scaled by s along the axis about the seat-end extreme (which stays put), so the retainer-end extreme keeps its gap
  to `toB`.
- **The stretched part must hang off the part of `toA`.** Refused for every pose (and at creation for the mates made before it):
  a driver (hinge, slide, slot, distance, ...) moves the part (`mateStretchPartMoved`), or one of its mates lies on a closed loop
  (`mateStretchInLoop`). Refused at a pose: the part moved more than 1e-6 mm (plus 1e-9 of its size) relative to the part of `toA`
  since creation (`mateStretchPartMoved`, e.g. it is locked to the retainer).

**Independent check (every pose and the creation pose).** Nothing is returned unless a check that does not use the formula
confirms it: the part's mesh points are moved exactly as the viewer will draw them, `place * T(about) * S(axis, s) * T(-about)`,
and measured against the posed faces. The seat-end extreme must keep `gapA` to `toA` and the retainer-end extreme `gapB` to `toB`
within `t = 1e-9 x (|toA point| + reach) + 2e-6 x reach` mm (rounding and the 1e-6 rad parallel tolerance; reach = the farthest
point from either face point); each end must lie on its face within `tol` plus the chord x max(1, s) plus t; s must lie in
`[minScale, maxScale]` and the axis must be a unit vector (`mateStretchCheckFailed`); and every drawn point of each end, projected
onto the posed face, must lie inside that face's outline within `chord x max(1, s) + t`, whatever `tol` is
(`mateStretchOffFace`). A pose whose faces have
turned out of parallel is `mateStretchTargetsNotParallel`; s outside the band, or `toB` reaching `toA`, is
`mateStretchScaleOutOfBand`.

**Reply.** In `solvePoses`, the stretched part's entry in `places` carries

```jsonc
{"id":"F7","place":{...},"stretch":{"axis":[0,0,1],"about":[0,0,-0.993],"s":0.84,"freeLength":25.99,"displayOnly":true}}
```

`axis` (unit) and `about` (a point on the seat-end extreme) are in the part's own frame; the viewer draws the part as
`place * T(about) * S(axis, s) * T(-about)`, with `S` a scale by `s` along `axis` only. `freeLength` is L0 in mm. Nothing else is
sent (no matrices). A refused pose is `{ok:false, places, error, mate, mates, detail}`: `mate` the stretch mate, `mates` the stretch
first, then the mates involved (the driver, the loop's mates, the mates that move the part), `detail` the reason with the numbers.

**Display only.** Contact (the scene keeps the rigid part), mass, measurements, `sweepDriver` (its stops) and the MJCF/URDF export
keep using the rigid part; `sweepDriver` does not compute stretches. A uniform axial scale spaces the coils evenly but also thins or
thickens the wire along the axis by the same factor.

**Unchanged replies.** A document without a `stretch` mate replies byte for byte as before (no `stretch` or new `detail` keys;
`values`, added later, is stripped before hashing): the
whole-reply FNV-1a goldens of the existing motion tests (`motion_face_index`, `motion_contact_tree`, `motion_couple_same`,
`motion_couple_dir`, `motion_couple_refuse`) pass unchanged, and `motion_stretch` checks that the reply of the same document with
the mate, its `stretch` entries removed, is the reply without the mate, byte for byte.

## `fill`: the continuity asked for is measured, never assumed

`fill {edges, merge, continuity, patch, patchTolerance, fairing, guideStrength}` (book: `format/features-surfaces.md`). Before a
fill result is returned, every edge the patch shares with an older face is measured on the result
(`ck_ops::surfacing::fill_check::measure`). The construction's own claim is not used.

- Samples: `clamp(ceil(length / 0.25 mm), 48, 400)` per edge, uniform in the edge parameter, end points included; then the worst
  gap and the worst angle are refined by a golden-section search between their neighbouring samples. **The guarantee is
  sampled:** the spacing is at most 0.25 mm on an edge up to 100 mm long and length / 400 beyond that (5 mm on a 2000 mm
  edge). A defect narrower than the spacing that lies between two samples is not seen: on a 48 mm edge (spacing 0.25 mm) a
  kink 0.10 to 0.20 mm wide reads G1 and a gap bump 0.15 mm wide reads G0. Only the worst sample's neighbourhood is refined.
- Gap: the edge point's distance to each face's surface, summed. Each foot is the nearest of the global closest point and the
  feet a bounded descent (damped Gauss-Newton inside the domain) reaches from it and from the neighbouring samples' feet (walked
  both ways), so a global search that falls to a domain corner of a spline patch cannot report a gap that is not there; every
  foot is a surface point, so the gap is never under-reported.
- Angle: between the two faces' outward normals at those feet. Curvature and its rate (G2, G3) only when asked for and the angle
  is met: the continuity analysis (`continuity::judge_edge`, the `continuity` query's measure) at the same sample count, its
  refined per-level maxima included; G3 needs both rates measured.
- Tolerances: gap 0.01 mm (for an n-sided patch 0.01 mm or twice `patchTolerance`, whichever is larger, so a large
  `patchTolerance` widens what counts as touching; the value is in the marker's and the error's `tol`), normal angle 0.1 degrees,
  relative curvature difference 5 %, relative curvature-rate difference 10 %. A value equal to its tolerance (within 1e-9
  relative) meets it. Each sample gets the highest level it meets; the result's level is the lowest sample's.

| Request | Measured | Reply |
|---|---|---|
| any | at or above the request everywhere | unchanged (no new key; the reply is byte for byte the old one) |
| single face, G1 to G3 | lower (the patch is the plane or the ruled surface, so it is G1 or better only beside coplanar faces) | refused: `fillContinuityNotReached` |
| any, G0 not met (a gap over the tolerance) | | refused: `fillContinuityNotReached` |
| n-sided G1 | G0 everywhere, and tangent (within 0.1 degrees) at one sample at least on every joined edge, but not everywhere | returned, with a marker `[id, {fill: {patch: "nSided", continuity: "G1", reached: "G0", measured: {gap, angle, curvature, rate}, cornerAngle, tangentShare, at, tol}}]` |
| n-sided G1 | not tangent at any sample of one of its joined edges | refused: `fillContinuityNotReached` |
| any | a picked edge already bounds two faces (the patch would be a third face on it), or a joined edge has no second face | refused: `fillContinuityNotReached` (detail says which) |
| n-sided G2 / G3 | (not built) | refused: `fillContinuity`, as before |

An n-sided G1 patch is usually returned with the marker: at a ring corner where two neighbouring faces meet at an angle no
surface can be tangent to both, so the patch is built tangent at the middle of each ring edge and turns away towards the corners.
That is all the acceptance checks: no minimum share of the ring has to be tangent (on the test dishes of
`crates/ck-model/tests/fill_strict.rs` the share runs from 0.03 on saddle rings to 0.27 on drafted walls). `tangentShare` is the share of the joined length whose samples
are within the gap and angle tolerances. In the marker `measured.angle` is the largest angle (degrees) found along the joined
edges away from their end points (samples, and a refinement about the worst of them), so a lower bound of the true largest
angle there; `cornerAngle` is the largest angle at the end points themselves (the ring corners and the ring-edge midpoints),
reported apart because the patch's normal at a ring corner can be degenerate (up to 180 degrees on a saddle ring) without the
patch facing the other way along the join. In `fillContinuityNotReached` `measured.angle` is the largest of both. `at` is the
worst point (it can be a corner). The patch's own inner seams (between its N faces)
are not part of the join and are not checked.

`fillContinuityNotReached {detail, hint, requested, reached, measured: {gap, angle, curvature, rate}, at, tol: {gap, angle,
curvature, rate}}`: `reached` is `"G0".."G3"` or null (not even touching). For a single-face patch the detail starts "a single face
patch reaches only G<n> here" and the hint names the n-sided patch (`patch: "nSided"`, G1) and `matchSurface` (G1 to G3), as owner
decision D1 settled: such a fill is refused, never returned silently at G0, and is not switched to the n-sided patch on its own.

**Unchanged replies.** Fills that met their request (the gate's G0 fills `fillTop`, `fillTopLoose`, `fillBoth`, the large sample's
parting face, the n-sided G0 dishes, a single-face fill between coplanar faces) reply byte for byte as before;
`crates/ck-model/tests/fill_strict.rs` pins FNV-1a hashes of the whole regen reply and the bodies for them, taken before the change.
Code: `crates/ck-model/src/features/surfaces.rs` (`exec_fill`, `judge_fill_join`), `crates/ck-ops/src/surfacing/fill_check.rs`.

## Exact analysis on surface bodies: `curvatureAt`, `curvatureMap`, `continuity`

The three exact analysis queries used to read only the solid. They now also read the document's surface bodies (sheets and
open shells: `deleteFace`, `loft`, `sweepSurface`, `fill`, `patch`, `trimSurface`, imported surfaces), so the GUI can run exact
curvature and continuity on surfaces. The reply shapes are unchanged; the additions are optional fields that are absent for
solids. Replies for documents without surface bodies are byte-identical to before: `crates/ck-wasm/tests/analysis_reply_hashes.rs`
holds FNV-1a hashes of every whole reply of the three queries on the 68 solid parts of the query golden file, recorded on the
code before the change.

- `curvatureAt`: a face id not on the solid is looked up on the surface bodies; the record gains `body: "<surface id>"` (and
  `singular: true` when the values are those a hair inside a pole). Refusals `{error, detail, body}`: `outsideFace` (the
  closest point of the untrimmed surface is outside the trimmed face, e.g. over a hole), `singularPoint` (apex, collapsed
  edge), `curvatureUnconfirmed` (the check below disagrees, e.g. on a knot line where the curvature jumps), `degenerateFace`
  (no finite point). `notFound` is unchanged.
- `curvatureMap`: after the solid's `{id: null}` entry, one entry per surface body `{id: "<surface id>", faces, mesh}` with its
  own four buffers; a face whose values are not confirmed is left out, listed in `failed`, and named in the entry's
  `refused: [{face, detail}]`.
- `continuity`: after the solid's edges, the selected edges of each surface body, judged between the two faces of that body
  that share them, with `body: "<surface id>"`. A free boundary edge is `kind: "open"` with `free: true` and a `detail`; an edge
  of three or more faces is `open` with a `detail`; no neighbour is invented. A sheet edge that cannot be confirmed is
  `kind: "refused"`, `error: "continuityUnconfirmed"`, `detail`, no measurements. G3 is not confirmed independently: on a sheet
  edge `required: "G3"` is refused and below it `rate`, `g3` and `max[3]` are `null`.

Strictness: nothing on a surface body is returned unless an independent check confirms it
(`crates/ck-geom/src/curvature_check.rs`). Curvature: normal, `k1`, `k2`, `gaussian`, `mean` against the closed form of planes,
spheres, cylinders and tori, otherwise against principal curvatures from finite differences of point evaluations on a 3 x 3
stencil (one-sided at the end of a bounded range; no analytic derivatives), and `d1` by the finite-difference normal curvature
along it; tolerance 1e-6 / mm plus 2e-3 of the largest curvature, normals within 1e-5 rad. `curvatureMap` checks up to 256
vertices per face. Continuity: every sample, the worst one and the sample behind each `max` are measured again by projecting the
edge point onto both surfaces (no parameter curves) with finite-difference normals and curvatures across the edge; gap, angle,
both curvatures, `g2` and the mid normal must agree. Code: `crates/ck-ops/src/curvature_at.rs` (`reply_with_surfaces`,
`probe_sheet`), `crates/ck-ops/src/continuity.rs` (`reply_with_surfaces`, `sheet_edge_json`, `confirm_sample`),
`crates/ck-tess/src/curvmap.rs` (`curvature_map_checked`), wired in `crates/ck-wasm/src/engine.rs`. Tests:
`crates/ck-model/tests/surface_analysis.rs`, `crates/ck-wasm/tests/surface_analysis_queries.rs`.

Not covered: `checkIntersection` and the other measurement queries still read only the solid; an edge between a sheet and the
solid (two bodies) is not judged; a face id present on both the solid and a surface body answers for the solid.


## Control nets: `surfaceNet`, `netCurvature`, `freeformNet`

- `surfaceNet {face, fit?, tol?}` answers the B-spline net of any face of the solid or a surface body (the lookup of
  `curvatureAt`): `{face, body?, kind, exact, reparametrised, cut, periodic, closed, seam, poles, ties, degree, knots, size,
  points (row by row, i * nv + j), weights|null, domain, window, reversed, trimmed, loops, maxDeviation, samples, tol}`.
  B-spline faces give their stored net (cut by knot insertion when the face covers part of the surface, `cut: true`).
  Planes, cylinders, cones, spheres, tori and revolutions / extrusions of line, circle, ellipse or spline profiles give the
  exact rational form over the face's window (`ck_geom::convert::surface_to_nurbs`), `reparametrised: true` where an angle
  direction is a rational arc; `ck_geom::convert::arc_param` / `arc_angle` map angles to net parameters exactly, and
  `loops` (the boundary polylines) are in net parameters. Screw, offset, sweep and blend faces (and other profiles) are
  refused `surfaceNetNotExact` unless `fit: true` (then `exact: false`, measured `maxDeviation`). A face that goes more than
  once round a periodic surface, or a spline with unclamped knots, is refused `surfaceNetPeriodic`; a bare unbounded
  surface `surfaceNetUnbounded`; a failed conversion `surfaceNetFailed`.
- `exact: true` means the net reproduces the face's surface over `window` and `window` holds the whole face. The second
  part is checked apart from the window's construction (`surface_net::face_outside_window`): the face's tessellation
  vertices, projected onto the surface and shifted by periods into the window, must be within `tol`
  of the surface at their clamped window parameters, else `surfaceNetMismatch`. A periodic direction's range is the
  rest of the period after the largest gap between the face's edge samples and mesh vertices that no edge piece or mesh
  side crosses (pole points do not count); no such gap means a whole turn from the surface's seam. The window's extent
  comes from the edges (dense samples, extremes refined), not from the mesh, so the mesh check is independent of it. Known conservative
  refusals: offsets of analytic surfaces without `fit`, unclamped spline knots.
- Strictness: the net is evaluated against the face's own surface (9 x 9 over the window, dense edge samples, 9 x 9 over the
  net's domain mapped back, closed-form distance for the five quadric/torus kinds) and refused `surfaceNetMismatch
  {maxDeviation, at, tol}` above `tol` (default 1e-6 mm; a fit 1e-6 of its size when larger). Flags: `closed` (first and
  last lines one curve with equal weights), `poles` (collapsed boundary lines), `ties` and `seam`, by the rule of
  `crates/ck-geom/src/net_ties.rs` (adapted from solidcore, Apache-2.0).
- `netCurvature {degree, knots, points, weights?, size?, grid?}` (stateless): exact `k1, k2, gaussian, mean, d1, d2`, the
  normal Su x Sv and the point on a `grid` (default 17 x 17, at most 256 a side) over the net's domain, each value confirmed
  by finite differences inside the knot span holding the sample (`ck_geom::curvature_check::fd_partials_within`,
  `confirm_with`); `singular` (degenerate tangent plane), `knot` (on a knot line of reduced continuity: right / upper span's
  values) and `refused` (`curvatureUnconfirmed`) list samples whose values are `null`. A malformed net is refused:
  `netInvalid`, `netKnotsInvalid`, `netSizeMismatch`, `netNotFinite`, `netWeightInvalid`, `netTooLarge` (over 64 x 64).
- Refusals of both are `{error, detail, hint, ...}` plus the registry's `cause`, `action`, `severity`. Types:
  `ControlNet` (packages/part-model), `surfaceNet` / `netCurvature` (packages/session/src/queries.ts). Code:
  `crates/ck-ops/src/surface_net.rs`, `crates/ck-geom/src/net_curvature.rs`; tests `crates/ck-model/tests/surface_net.rs`,
  `crates/ck-wasm/tests/net_queries.rs`.
- `freeformNet {face, degreeU?, degreeV?, spansU?, spansV?}` (defaults 3, 3, 2, 2, as the `freeform` feature's) answers the
  net the `freeform` feature would rebuild the face as, with those settings and no edits, without building anything: the
  feature's own refit (`surfacing::rebuild::face_net`) runs on the body as it is (not changed, nothing cached). The face is
  found as the feature finds it (surface bodies first, then the solid). Reply `{face, body?, kind, degree, spans, knots,
  size, points (row by row, i * nv + j, world coordinates), weights: null, domain ([0, spansU] x [0, spansV]), window (the
  face's uv window in its surface's own parameters; net parameter t is u = window_u0 + (window_u1 - window_u0) * t /
  spansU, likewise v), reversed, trimmed, loops (boundary polylines in net parameters), maxDeviation (the proved bound
  below), cells, tol}` (tol is the feature's, 1e-6 mm). `points` equal bit for bit the `net` of the feature's marker
  `{face, degree, spans, size, net}` when the feature then runs with the same settings. Refusals are the feature's:
  `rebuildTooFine` (spans above 50 or degree above 25, before any work; the degree bound also applies to the feature;
  and, detail "... above the work bound ...", when the check would take more than `MAX_CHECK_WORK` (2e6) point comparisons,
  cells of the merged grid x (larger degree + 1)^2 each way, a function of the input only, decided before the fit),
  `rebuildPeriodicFace` (a face on a cylinder, cone, sphere, torus or other repeating surface), `rebuildFailed` (a face
  with no exact polynomial form, an edge with no certified bound, a failed fit, or the net strays above the tolerance;
  `detail` gives the bound and where); plus `notFound` and `invalidValue` (a degree or span count that is not a whole
  number of at least 1; the feature truncates such values, 2.7 to 2 and 0 to 1, the query refuses them).
- The rebuild's check (`surfacing::rebuild::check`, used by the feature and so by the query) is a proof, not samples
  (any fixed samples miss a local bump narrower than their spacing). The face's surface is taken in an exact polynomial
  tensor form: a plane or a line extrusion bilinear over the window, a polynomial B-spline face its own net over its whole
  domain (the window), an extrusion of a polynomial B-spline profile the profile times a line. The form, mapped into the
  net's parameters, and the net are cut into Bezier patches on the merged knot grid (knot insertion), elevated to the same
  degree, and the largest distance between corresponding control points bounds the distance between face and net
  everywhere in each cell (convex hull). The check stops at the first cell over the tolerance (less 1e-12 mm for the
  rounding of the bound); an accepted net has been bounded on every cell. Other faces (rational splines, offsets, sweeps, blends, screws, extrusions of other
  curves) are refused, "no exact polynomial form". The window of a plane or a line extrusion holds every edge by certified
  bounds of the edge's extent (exact for lines, circles and ellipses; control points subdivided until tight for splines);
  an edge of another kind (conic, sinusoid, procedural) is refused, "no certified bound". Code
  `crates/ck-ops/src/freeform_net.rs`; tests
  `crates/ck-model/tests/freeform_net.rs`, `crates/ck-wasm/tests/net_queries.rs`; wrapper `freeformNet`
  (packages/session/src/queries.ts).

## Local service

`ck-native` serves the same messages over HTTP on `127.0.0.1` (default port 7461), with a token and optional
browser pairing; one session per worker thread, each with its own kernel state. See
`book/src/protocol/native-service.md` and `docs/native-service.md`.

## History

The wire format was originally matched against an earlier build of the kernel; the regression gate can
still compare against such a build when one is available, but it is not required (see the README).
