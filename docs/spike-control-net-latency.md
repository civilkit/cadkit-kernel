# Spike: control-net edit latency

Question: can the kernel re-solve and re-tessellate quickly enough while the user drags one control point of a surface
that sits at the start of a chain of dependent features (a matchSurface, a trim, an intersect), at 50 and at 300
surfaces?

This was a measurement spike. No feature work was done. Everything below was measured with the benchmark in this
branch unless it is marked **estimate** or **composite**. A composite is the sum of parts that were each measured
separately, not an end-to-end run.

## How it was measured

- Cases: `tools/bench/control_net_cases.mjs` writes them to `tools/cases/latency/`. Each case has one dragged number.
  Each drag step writes a new value, so no cache can replay a step it has seen before.
  - **a1**: one 5 x 5 bicubic patch (degree 3, 2 spans each way) and a `freeform` move of control point [2,2].
  - **a2**: the same patch, with its own control point moved (`surfacePatch.points`, no refit).
  - **b**: a freeform on patch F1, then 5 dependents: `matchSurface` (a 9 x 9 cubic target, G2 to F1), `trimSurface`
    (a curved tool sheet, so the trim needs surface-surface intersection), `knit`, `thicken` (1 mm) and a `box` with
    `op: "intersect"`. The run ends with no errors.
  - **c**: 50 tiles of 30 mm, each a separate bicubic sheet sharing its boundary rows with its neighbours, with a
    freeform on tile F1. There are three variants:
    - `early`: the freeform comes second in the tree, so 49 independent tiles follow it.
    - `late`: the freeform comes last, so only it re-runs. This is the lower bound of a dependency-aware regen, since
      the existing regen cache resumes just before the freeform.
    - `knit`: `late`, then a knit of all 50 tiles into one 50-face body.
  - **d**: the same three variants with 300 tiles (20 x 15).
- Drag: a cold regen, 2 warm-up steps, then 30 timed steps. Each step is a full `regen` request, as the app sends it:
  the whole document, with the regen cache and the view caches warm from the step before. The run then does 15 steps
  with `noView` (regen only, no display meshes) and one `debug` regen. The trace turns the cache off, so that regen
  gives the time per feature and the time of the view snapshot.
- Native: `crates/ck-wasm/tests/control_net_latency.rs` (runs only with `CK_LATENCY_BENCH=1`) uses `ck_server::handle`,
  which is the whole request path: request JSON, regen with cache, view snapshot and reply. It also times the
  tessellation by itself on the bodies of two neighbouring drag values in four ways:
  - from scratch;
  - with the per-face cache warm;
  - at the `coarse` export quality (chord x 10, angle 0.6);
  - only the bodies whose mesh moved.

  It also times the request's JSON parse and the regen cache's chain keys.
- Wasm: `tools/bench/control_net_latency.mjs` runs the same drag through `ck_request`.
  - `host` time: building the request string, the wasm call, copying the reply out and `JSON.parse` of the reply.
  - `kernel` time: the reply's own `ms`.
- Where it ran:
  - build machine: 16 cores, Linux, node 20. One job: release wasm and native `--profile fast` (release without LTO).
    Another agent's job may have shared the box.
  - Mac: Apple M1, node 22. Wasm only, no native build there. The machine was heavily loaded by other builds (load
    average 18 at the start and 39 at the end), so its p95 values are noisy.
- The wasm in every row: built on the build machine from commit 2d0a604a. That is matchsurf (e1747d9d) plus this benchmark;
  the kernel code is the same as matchsurf's. Its `ping` reports `build 2d0a604a0d01`.

## Results (ms per drag step)

| case | native box p50 / p95 | wasm box p50 / p95 | wasm Mac p50 / p95 | regen only (`noView`), native p50 | reply per step |
|---|---|---|---|---|---|
| a1 one surface, freeform | **23.9 / 24.7** | 36.5 / 38.8 | 28.4 / 44.1 | 1.0 | 539 KB |
| a2 one surface, own point | 22.2 / 23.8 | 34.1 / 36.3 | 24.7 / 52.4 | 0.1 | 542 KB |
| b chain (match, trim, knit, thicken, intersect) | **3591 / 3723** | 5034 / 5345 | 6547 / 13972 | 3460 | 1.7 MB |
| c 50 tiles, early | 107 / 135 | 132 / 150 | 90 / 123 | 17.2 | 26 MB |
| c 50 tiles, late | **87 / 88** | 112 / 135 | 116 / 207 | 4.5 | 26 MB |
| c 50 tiles, knit | 31.7 / 33.4 | 46.6 / 52.3 | 32.8 / 49.4 | 7.9 | 5.2 MB |
| d 300 tiles, early | 8092 / 8568 | 11692 / 11985 | 12844 / 25112 | 256 | 155 MB |
| d 300 tiles, late | **8371 / 8684** | 11546 / 11772 | 8781 / 30468 | 38.4 | 155 MB |
| d 300 tiles, knit | 124 / 135 | 138 / 147 | 177 / 452 | 82.3 | 6.1 MB |

Cold (first) regen, native: a1 27 ms, b 3.7 s, c 0.46 to 1.4 s, d 0.76 to 8.2 s.

### Where the time goes (native, build machine)

| case | regen per feature type (trace, cache off) | tessellation: fresh / face cache warm / coarse | changed bodies only: fresh / coarse | request parse + chain keys |
|---|---|---|---|---|
| a1 | freeform 0.9 | 21.2 (3274 tris) / 0.2 / 5.3 (502 tris) | 1 of 1: 21.6 / 5.3 | 0.02 + 0.04 |
| b | **box intersect 2046, thicken 1209**, matchSurface 94, trimSurface 71, freeform 0.9, knit 0.2 | 87.9 (11338 tris) / 7.7 / 45.4 | 1 of 2: 64.4 / 38.3 | 0.1 + 0.2 |
| c late | freeform 0.9, 50 patches 0.7 | 1239 (178786 tris) / 8.2 / 312 | 1 of 50: 29.2 / 7.8 | 0.8 + 1.3 |
| c knit | knit 3.3, freeform 0.9 | 417 (35636 tris) / 3.8 / 4.8 | 1 of 1: 419 / 4.9 | 0.8 + 1.4 |
| d late | freeform 0.9, 300 patches 6.4 | 8087 (1067725 tris) / **8094 (no hits)** / 2052 | 1 of 300: 31.5 / 8.4 | 6.3 + 8.4 |
| d knit | knit 58.5, freeform 0.9 | 539 (40630 tris) / 17.0 / 29.2 | see note | 6.4 + 8.4 |

Wasm, build machine, trace (cache off), b chain: box 2867, thicken 1745, matchSurface 141, trimSurface 95; view snapshot 147.
The wasm is about 1.3 to 1.5 times slower than native on the same box.

Note: on d knit, the "changed bodies" check found the knit mesh identical between the two drag values (0 of 1). This
was not explained. The drag rows for d knit come from the end-to-end runs, which show one face-cache miss per step.

### Bottlenecks, in order

1. **Solid-making features in the chain (b).**
   - `box` intersect (a boolean against spline faces) takes 2.0 s and `thicken` takes 1.2 s of the 3.6 s step.
   - `matchSurface` (94 ms) and the curved `trimSurface` (71 ms) are next.
   - `matchSurface` re-runs its continuity analysis on a probe body every time, and that check is part of what it
     returns. The cost of the check alone was not separated out.
   - The view costs about 130 ms (`drag` minus `noView`).
2. **Re-sending and re-assembling every body's mesh on every step (c, d).**
   - The reply carries the meshes of all bodies, changed or not. Almost all of it is binary buffers (about 170 bytes
     per triangle); the JSON part is small, 2 KB for a2 and 22 KB for c knit.
   - c late: regen is 4.5 ms and the face cache serves 49 of 50 faces (8.2 ms), yet the step costs 87 ms. About 75 ms
     goes into rebuilding and copying the 26 MB view of 49 unchanged sheets.
3. **Each sheet is meshed to its own size.**
   - The chord is 4e-4 of each body's bounding-box diagonal, so a 30 mm tile gets 3.5k triangles whatever the model
     size.
   - 300 separate tiles make 1.07 M triangles and 155 MB per step. The same tiles knitted into one body make 40k
     triangles.
4. **Face cache too small at 300 sheets.** d late got 0 hits from 300 lookups (the warm pass took as long as a fresh
   one), so all 300 tiles are re-meshed on every step (8 s). c, with 50 tiles, got 49 of 50.
5. **The regen cache does not resume early in a long document.**
   - d early re-ran all 301 features (`ran 301/301`). The cache keeps a checkpoint only every `stride`-th feature in a
     long run, so it had none just before the freeform.
   - The cost here is small (256 ms against 38 ms for late). It would grow with features costlier than patches.
6. **Tessellating one untrimmed bicubic is slow.** 21 ms for 3.3k triangles natively, 22 to 33 ms in the wasm. This is
   all of (a)'s budget. The coarse quality cuts it to 5.3 ms.
7. **The request JSON round trip is small.** Parse plus chain keys cost 0.06 ms at a1 and 15 ms at 300 tiles (the whole
   143 KB document is parsed and hashed on every step). `JSON.parse` of the reply costs 22 to 31 ms in node at 300
   separate tiles and under 3 ms otherwise.
8. **Unaffected features re-running costs little.** c early against late: +20 ms. d early against late: +218 ms of
   regen, which the 8 s of meshing hides.

## Is an incremental path worth building?

Yes for sheets. It is not enough for chains that rebuild solids. The incremental path was not built. Its gain was
measured through stand-ins:

- the `late` ordering (only the dependents re-run);
- tessellating only the changed bodies;
- the coarse quality.

The resulting per-step numbers (native, build machine) are **composites**:

| case | composite step | made of |
|---|---|---|
| c, 50 sheets | about 34 ms | regen 4.5 + changed body 29.2 |
| c, 50 sheets, coarse preview | about 12 ms | regen 4.5 + coarse changed body 7.8 |
| d, 300 sheets | about 70 ms | regen 38.4 + changed body 31.5 |
| d, 300 sheets, coarse preview | about 47 ms | regen 38.4 + coarse changed body 8.4 |

Against that, today's end-to-end steps are 87 ms for c and 8.4 s for d. The composites leave out the reply assembly for
one body and the host-side upload, so they are not end-to-end measurements.

What to build, in order of value per effort:

1. **Return only changed meshes.** The reply would list the body ids whose mesh did not change, and the kit would keep
   the meshes it already holds. This removes bottleneck 2 and most of bottleneck 4's cost to the host.
   **Estimate: 3 to 5 days**, kernel and kit, including the wire change and its tests.
2. **One mesh tolerance for the whole model while dragging** (or always for sheets), instead of one per body; plus a
   coarse preview during the drag and an exact mesh on release. This removes bottleneck 3 and makes (a) cheap.
   **Estimate: 2 to 3 days.**
3. **A face cache sized to the model** (or keyed so it does not thrash), and a regen-cache checkpoint just before the
   feature being dragged. Bottlenecks 4 and 5. **Estimate: 1 to 2 days.**
4. **A drag preview that stops before solid-making features.** Run the sheet chain (freeform, match, trim, knit) on
   every step, and skip thicken and booleans until release. Also let `matchSurface` skip its continuity re-check while
   previewing. Without these, (b) cannot meet 100 ms: thicken and the intersect alone take 3.3 s natively.
   **Estimate: 3 to 5 days.** Whether match plus trim then fit in 100 ms was not measured; today they take 165 ms
   natively with the check included.

## Go / no-go

| target | measured today | verdict |
|---|---|---|
| (a) one bicubic, under 33 ms | native 23.9 p50 / 24.7 p95: **met**. Wasm 36.5 / 38.8 (build machine): **missed by about 4 ms**. Mac wasm 28.4 p50 (loaded). | **GO.** With the coarse preview the meshing drops from 21 to 5 ms. The 6 to 10 ms native step is a composite, not measured end-to-end. Item 2. |
| (b) chain of about 5 dependents, under 100 ms | native 3591 p50 / 3723 p95; wasm 5034 / 5345 | **NO-GO as built.** Booleans and thicken during a drag cost seconds. Under 100 ms is realistic only for a sheet-only preview (item 4), and that was not measured. |
| (c) 50 surfaces | native 87 ms (dependents only) / 107 ms (whole tail re-run); 32 ms when knitted into one body | **Realistic now for about 10 fps.** With items 1 and 2: about 34 ms, or about 12 ms coarse (composites). |
| (d) 300 surfaces | native 8.1 to 8.4 s as 300 separate sheets; 124 ms knitted into one body | **Not usable today.** With items 1 to 3: about 70 ms, or about 47 ms coarse (composites), when the dragged sheet's dependents are sheet operations. "Instant" across a 300-surface car is reachable only for sheet-level dependents; any boolean or thicken in the dependent set brings back the seconds of (b). |

Overall: **GO** for building the incremental path (items 1 to 3, about 1.5 to 2 weeks of kernel and kit work, an
estimate). It makes (a), (c) and (d) interactive for sheet models. **NO-GO** on promising interactive drags through
solid-making chains until a sheet-only preview mode (item 4) exists and is measured.

## Reproduce

```
node tools/bench/control_net_cases.mjs        # writes tools/cases/latency/
tools/remote_build.sh --cargo-test ck-wasm --test control_net_latency --checks none --test-timeout 3600 \
  --env CK_LATENCY_BENCH=1 --env CK_LATENCY_NODE=1          # native, then the wasm it built with node (on the box)
node tools/bench/control_net_latency.mjs --wasm <ck_wasm.wasm> [--steps 30] [--only a1,b_]   # wasm anywhere
```

The box job took about 32 minutes of test time; the two 300-tile cases account for most of it.
