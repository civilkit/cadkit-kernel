# Robustness: no traps, no hangs

Purpose: an LLM drives the kernel and must get exact feedback about what it can and cannot do. A wasm trap
(panic) gives no feedback at all, and a request that never returns gives none either. So every failure is a
structured error with a precise code, and every long computation either finishes or stops with a structured
budget error.

`panic = "abort"` is set for the release profile, so a Rust panic is a wasm `unreachable` trap and cannot be
caught at the request boundary (`catch_unwind` does nothing under abort, and unwinding on
`wasm32-unknown-unknown` needs an unstable toolchain). There is therefore no generic safety net in
`crates/ck-wasm`: the rule below is the only defence.

## The rule

* No `unwrap()`, `expect()`, slice index or `map[&key]` on data that comes from a user document or from
  geometry (topology lookups, a curve fit, an intersection result, a parsed parameter). Use `get`, `first`,
  `ok_or_else` and return an error.
* The error has a precise code, a message saying WHAT failed and, where possible, a hint on what to change
  (see `shellUnsupported`, `blendOverflow`, `boolean_failed_params`: `FeatureError::with("hint", ...)`, or
  `ThickenError::detail(code, message)` for the ops crates).
* Do not just catch and ignore. If a missing key means a real logic bug, fix the logic and add a test (the
  thicken panic was one: the seam edge of a cylinder sheet had no offset image). If the input is genuinely
  unsupported, return the structured refusal.
* Every loop whose trip count depends on the geometry has a bound or a progress check. A loop that can run
  long polls the work budget (below) and returns an error when it is out of time.
* A hang is a result or a structured error. Slow is not a hang, but unbounded is.

## Work budgets (`ck_core::budget`)

Wall-clock limits, active only where the host installs a clock (`ck-wasm` does, from `ck_now`; native tests
and tools without a clock are never cut short, so unit tests stay deterministic):

| option (regen `opts`) | default | meaning |
|---|---|---|
| `featureTimeMs` | 120000 | one feature; `0` = unlimited |
| `regenTimeMs` | 900000 | the whole document (15 min); `0` = unlimited |

The feature default is 120 s so that a result does not depend on machine load: the same pattern that takes 5 s on a
quiet machine took over 30 s on a busy one and made the edit fail with `featureBudgetExceeded`. The whole-document default
is 15 min (`ck_core::budget::DEFAULT_REGEN_MS`), so that a document of many slow features ends in `regenBudgetExceeded`
instead of running for hours: well above the largest real models measured (a 3,472-part engine assembly builds in about
4 min since `region::classify` stopped integrating the winding number for far points), and above the feature default so
one slow feature still meets its own limit first. A kit that wants a tighter or looser limit passes
`opts: {featureTimeMs, regenTimeMs}` on its `regen` request (milliseconds; `0` = no limit); `Session` sends no options,
so it runs with these defaults. The budget stays: a feature that really runs away still ends in a structured error.

The whole-document limit is set by the outermost regen of a thread (`ck_core::budget::RegenScope`): the regen of a part
nested in another (an inserted or mated part) runs under the outer document's limit, and can neither lift nor extend it
(before, a nested regen without a limit removed the outer one while it ran). A regen that continues from a cached state
counts the time that state took to build against the limit (`RegenOpts::spent_ms`), so a resumed run stops where a cold
run would. When a limit cuts a run short, the reply carries `featureTimes` (the build time of every feature that started)
so the caller can show which feature took the time; it is also there on request (`opts.featureTimes: true`). Every
feature after the cut is listed with `regenBudgetExceeded`, the document itself is the caller's and is untouched, and
nothing of the cut run is cached, so the same document (or an edit of it) builds again in full once time allows.

Loops poll `ck_core::budget::poll()` (cheap: reads the clock every 16th call) or `expired()` and stop when it
returns true. Polled today: every boolean attempt and the retry ladder, the imprint face-pair loop, the pattern
instance loop. A feature that fails while a limit is running out reports the limit, whatever its own code was.

The retries of a boolean whose plain ladder failed are bounded by deterministic effort, not time. Effort is the polled
work (`ck_core::budget::work`) plus the curve and surface evaluations (`ck_core::budget::evals`, which also follow the
marched intersections). The bound is `RETRY_EFFORT_BASE + RETRY_EFFORT_PER_FACE` times the operands' face count (ck-ops
`boolean/apply.rs`). It covers the three robust retries, and, under a `CallBudget`, every retry a caller makes of the same
boolean: the `autoFuzzy` tolerances and the `retryPerturb` attempts. Once it is spent no further attempt starts and the
boolean fails as the geometry's failure, `booleanFailed` with the diagnosis of its last attempt. (Before, the gate was
12 s of host clock: a boolean that needed a robust retry passed on a quiet machine and failed under load.)

So the boolean itself, with its retries, takes the same course for the same input on every machine, under any load and
with or without a host clock. That holds for the boolean, not for the whole pipeline: these limits still read the host
clock and can change a result under load:

- `featureTimeMs` / `regenTimeMs` (the outer safety net: `featureBudgetExceeded`, `regenBudgetExceeded`, or
  `booleanBudgetExceeded` from a boolean they stop);
- the blend's own 120 s limit (`blend/rounds.rs` `BLEND_BUILD_MS`; its work limit `BLEND_BUILD_WORK` usually does not pass first), its 20 s retry gate (`RETRY_MS`) and the
  free-form blend's 1.5 / 2.5 s gates (`blend/freeform.rs`); these measure time including the booleans inside them;
- the shell's wall search (`shell.rs` `SEARCH_SKIP_MS`, `SEARCH_MS`, 3 s);
- the max-size search (`features/max_size.rs`: `SEARCH_MS`, `TRIAL_MS` and the others, alongside its deterministic
  `SEARCH_WORK` / `TRIAL_WORK` work scopes);
- the motion study's pose, bisection and request limits (`features/motion.rs`) and central validation (`LIMIT_MS`).

## Error codes added

| code | when | params |
|---|---|---|
| `featureBudgetExceeded` | a feature ran past `featureTimeMs`; its result is not applied | `budgetMs`, `elapsedMs`, `hint`, `stoppedIn` (the code the feature would have reported; not `cause`, which is the user-facing sentence) |
| `regenBudgetExceeded` | the document ran past `regenTimeMs`; this and the following features were not run | same |
| `booleanBudgetExceeded` | a boolean was stopped by a limit: `featureTimeMs` / `regenTimeMs`, a scope of its caller (the blend's work and time scopes, the max-size search's time and work scopes). The retry bound of a failing boolean does not report it (`booleanFailed` instead) | `budgetMs`, `elapsedMs`, `hint` |
| `thickenFailed` (new details) | thicken: an edge has no offset image, the offset boundary does not chain, the offset vertices do not weld (sheet extremely large or small against the tolerance), or the volume is not positive | `detail` (message plus hint) |

## Fixed in this work

* thicken of a seamed cylinder sheet panicked (238 of the 5000 fuzz cases): the offset layer never imaged the
  cylinder's seam edge. The seam now moves radially with the surface, and a loop holding a seam keeps the sheet's
  order and directions (head-to-tail chaining cannot orient closed rings). The free-form thicken and the trim
  snapshots no longer index maps by key.
* `ck_geom::fit::interpolate_with` built a dense (n+1)^2 matrix. For the thousands of samples of a long projected
  or propagated curve this is gigabytes: it made the fillet sweep template `rrect_loop` run for minutes and then
  trap, and dominated pattern-then-fillet documents (33 s to 10 s). It now solves from row windows with the same
  operations in the same order (bit-identical, tested). `fit.rs` still has dense systems in
  `interpolate_cubic_tangents` and `approximate_with`; they are not on a failing path yet.
* Time budgets, above.

## Results (seed 7, 5000 cases, release wasm)

| class | before (kit wasm) | after, `--budget-ms 400 --timeout 6000` | after, default budgets, `--timeout 10000` |
|---|---:|---:|---:|
| ok | 647 | 668 | 675 |
| structured-error | ~4018 | 4290 | 4270 |
| trap | 238 | 0 | 0 |
| hang | 58 (1.5 s timeout) | 3 | 16 |
| invalid-result | 24 | 24 | 24 |

A second seed (13, 6000 cases) found 0 traps. The 3 budgeted "hangs" run in 2 to 3.5 s when run alone; they only
cross the 6 s mark with 8 workers sharing the machine. Remaining slow cases, by cause:

* `case_34` (thin revolve, mirror, chamfers, thicken) and `case_644`, `case_2668`: the sliver-heavy display mesh of
  the final body; regen is 0.7 to 1.1 s, validate (tessellation and mesh check) 1.2 to 2.2 s in wasm. Near
  degenerate bodies (a 5e-4 high disc of radius 3) tessellate into ten thousands of triangles.
* with the default budget (120 s per feature) a linear pattern with count 100 of a revolve or cylinder, followed by
  fillet/chamfer on the result, still takes 5 to 30 s on a quiet machine; it ends in `featureBudgetExceeded` or a result, never a trap.
  The cost is the boolean of a 100-instance tool, a matter of speed, not of a missing bound.
* `invalid-result` (24): `TESSELLATION_OPEN` / `VOLUME_NONPOSITIVE` / `EDGE_OFF_SURFACE` on mirrored or revolved
  near-degenerate bodies; not crashes, unchanged by this work.
* `wrong-answer` (seed 13, one case): extrude then extrude with volume 1.8e-19 and area -9.7e-21 (noise on a
  zero-size body).

## Tests

`crates/ck-model/tests/robust_*.rs`; the shared runner is `tests/robust_common/mod.rs` (runs a regen on a worker
thread with a time limit, so a hang fails the test; `ck_core::budget` is driven by a counter clock in
`robust_budget.rs`). `robust_cases.rs` runs every file in `tools/cases/crash/` and fails on a panic, a hang or an
error with an empty code.

## Adding a fuzz case

1. Find it: `node tools/crash_fuzz.mjs --cases 5000 --seed 7 --budget-ms 400 --timeout 6000 --json out.json`
   (omit `--no-shrink` to shrink every distinct trap/hang group; or `--shrink-input out.json`). `--budget-ms N`
   sets `featureTimeMs=N`, `regenTimeMs=2N`; leave it off to test the default behaviour with `--timeout 30000`.
   The worker uses a real clock, which the kernel budgets need.
2. Save the minimal document (`minimal[].features` of the output) as
   `tools/cases/crash/<id>.json`: `{"id":"...","was":"trap|hang","key":"short description","features":[...]}`.
   No private paths, hosts or customer data in it.
3. Run it natively: `cargo test --profile fast -p ck-model --test robust_cases` (all cases) or point
   `ROBUST_CASE_DIR` at a directory to try a case before committing; `ROBUST_TIMING=1` prints features that take
   over 0.3 s, `ROBUST_VALIDATE=1` also validates the result.
4. Add an assertion for the intended outcome in a `robust_<area>.rs` test (a valid result, or a specific error
   code), not only "does not panic".
5. Refresh the baseline: `node tools/crash_fuzz.mjs --cases 5000 --seed 7 --budget-ms 400 --timeout 6000
   --update-baseline tools/crash_fuzz_baseline.json --wasm-label <label> --wasm <wasm>`. `--check` exits non-zero
   when a case that was ok or a structured error is now a trap, hang or invalid result.

## Wrong but valid results: the blend guard

A result that validates is not yet a correct one: a fillet whose tool ran on past a corner left a thin sheet over the
top face, passed `validate()` and changed the volume by a plausible amount. Every fillet and chamfer result is therefore
judged by the properties a correct blend has (`crates/ck-ops/src/blend/guard.rs`, run from the validity gate on every
attempt and on the mixed-corner builder): the new faces stay within reach of the blended edges (section width beside an
edge, the mitre's run-on `r / tan(t / 2)` past an end), do not cross faces they do not border, lie inside the input for a
convex-only selection (outside it for a concave-only one), and are not slivers. A result that fails is refused with
`blendResultInvalid`, the failing check in `params.check`, the place in `detail`, a hint, and the largest size that builds
when one is found. Tests that pin the properties for corner joints: `crates/ck-model/tests/blend_joint_props.rs`.

**Size hints of a refused blend are checked, not assumed monotonic.** Passing is not monotonic in a blend's radius (a pipe tee builds
at 0.2 to 1.87 mm, fails at 1.9 to 3.1 and builds again from 3.2). The size search (`features/max_size.rs`) finds a radius that
builds, then a sweep of at most 6 more builds (counted by attempts; sizes from a quarter of it to twice it, never at or above the
asked one) checks around it, only on the refusal path. When no checked size is refused below one that builds the refusal reads as
before (`the largest radius that builds is X mm`, `maxSize {param:"radius", value:X, unit:"mm"}`). Otherwise it reads `a radius of X
mm builds (checked: builds at ...; refused at ...); larger radii may fail and smaller ones are not guaranteed to build`, `maxSize`
is still the largest radius that was built, and `sizeChecks {builds:[...], refused:[...]}` carries the two lists. The kit reads
only `maxSize {param, value, unit}`. The rim limit of a swept tube (`the radius exceeds what the rim allows`) names the radius at which
the ball still marches round the rim, floored to 0.01 (it used to be rounded to 0.1, which could name a radius above the one checked).
