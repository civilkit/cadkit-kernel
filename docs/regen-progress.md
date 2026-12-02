# Regen progress and cancel: design note

Problem: a program of 2828 features takes 550 to 830 s to regenerate and the app shows nothing until the reply
arrives. The app wants a counter while regen runs (feature index, total, current feature id and name, elapsed
time) and, ideally, a Stop button. This note says how the kernel can provide that and what it costs. No code
has changed yet.

## How a regen runs today

- **Loop.** `ck_model::regen::regen_from` walks `part.features[..n]` (`n` from `upTo` / `rollback`, see
  `run_len`). Each feature runs inside a `budget::Scope` (feature limit), within one regen-wide scope. A
  regen-cache hit resumes at `resume.next`, so the first features may be skipped. After every feature the loop
  calls `Checkpoint::after(i, ran, ...)`; the regen cache's `Recorder` (ck-wasm `regen_cache.rs`) uses this hook
  to store states. Nested regens (`insertPart`, mates, `features/mod.rs`) call `regen()` with no checkpoint.
- **Budgets.** `ck_core::budget` keeps the clock (`fn() -> f64`), the deadlines and the latched expiry in
  thread-locals. Long loops call `poll()`, which reads the clock on every 16th call. The regen loop calls
  `expired()` before each feature. Once a limit expires it stays latched until its scope ends, so everything up
  the stack unwinds with a `...BudgetExceeded` error. This is already a working cooperative stop path.
- **Wasm ABI.** `ck-wasm/src/lib.rs` imports `env.ck_panic`, `env.ck_now` and `env.ck_unix_ms`. `ck_now` reaches
  `budget` through `ck_server::clock::set_now`, and `engine::install` calls `budget::set_clock`. A request is one
  synchronous `ck_request` call.
- **Hosts.** `packages/kernel-client/src/wasm-host.ts` builds `env` and runs the call. `browser-worker.ts` (the
  path the kit uses, through `createBrowserKernel`) and the Node `worker-host.ts` post `{kind:'done', id, reply}`
  when the call ends. `PendingCalls` matches replies to requests by id. The native service (`ck-native`) runs one
  thread per session; its HTTP rpc blocks until `ck_server::handle` returns.

## Mechanism

**Host hook in `ck_core`, the same pattern as the clock.** Add `budget::set_progress(fn(&Progress) -> bool)`
next to `set_clock`. `Progress` holds `{ index, total, reused, id, name, type, elapsed_ms, phase }`, and the
returned `bool` means "stop". ck-model calls it, ck-wasm and ck-native install it, and ck-model gets no new
dependency.

**Where it fires.** At the top of each loop iteration in `regen_from` (the feature about to run), and once at the
end. Only the outermost regen reports; a thread-local depth counter keeps nested `insertPart` and mate regens
quiet. The loop already reads the clock once per feature (`Scope::start`, `expired()`), so throttling
needs no extra host call. The hook fires when 250 ms have passed since the last post, and always for the first
and the last feature. The feature strings are copied only when a post fires.

**Wasm import.** Add one generic import, `env.ck_host(kind: u32, ptr, len) -> i32`, rather than a
progress-only import. Kind 1 is progress, with a small JSON payload such as
`{"i":1234,"n":2828,"reused":800,"id":"f1234","name":"Fillet 12","type":"fillet","ms":251300,"phase":"regen"}`.
A non-zero return value means "stop". Later events (log lines, the snapshot or tessellation phase) can be added
as new kinds without another ABI change.

**From the worker to the main thread.** A running synchronous wasm call cannot receive messages, but it can send
them. In `WasmHost`, `ck_host` decodes the payload and calls an `onEvent` callback. The worker posts
`{kind:'progress', id, ...}` with the id of the call in flight. `browser.ts` and `worker.ts` pass the message to
an optional `request(msg, { onProgress })` callback held next to the pending call. `HostResponse` gets one new
variant, and an old main thread that receives it ignores it.

**Native path.** `ck-native` installs a Rust hook that writes the latest `Progress` into the session (for
example `Arc<Mutex<Option<Progress>>>`). A new `GET /session/<id>/progress` reads that value from another
connection thread; the service already runs one thread per connection. The client polls it about twice a second
while an rpc is pending. Hook calls cost nanoseconds.

## Cancel

The hook's return value is the stop signal. When it returns `true`, the kernel latches a third budget state,
`Which::Cancel`. After that, `poll()` and `expired()` return true, so the current feature unwinds through the
same paths a budget expiry already uses. Each remaining feature fails at once with a new code, `regenCancelled`.
The reply carries the partial result. Two follow-ups are needed:

- The regen-cache and view-cache code that skips storing a cut-short run checks
  `code.ends_with("BudgetExceeded")` (`regen_cache.rs`, `engine.rs`); it must also treat `regenCancelled` as cut
  short.
- The states stored before the stop stay in the cache, so the next regen resumes from them and the work already
  done is kept.

How the host learns that the user pressed Stop:

| Host | Stop flag the import can read | Notes |
|---|---|---|
| Node `worker_threads` | `SharedArrayBuffer` + `Atomics.load`, passed in `init` | always available; the gate and tools get cancel |
| Browser worker, cross-origin isolated | the same SAB | needs COOP/COEP headers on the app; the kit does not set them today |
| Browser worker, not isolated | none | the only stop is `worker.terminate()` plus a reboot, which loses the wasm caches |
| Native service | `AtomicBool` per session, set by `POST /session/<id>/cancel` | straightforward |

**Stop latency.** A stop takes effect when the hook is next called. If the hook runs only between features, a
single 60 s feature delays the stop by up to 60 s. To fix that, have `budget::check_now` (already called on every
16th `poll()` inside long loops) also call the hook when 250 ms have passed. That gives a heartbeat inside slow
features (same index, growing elapsed time) and lets a stop arrive within about 250 ms.

## Cost

- **Per feature, when no post fires:** one float compare against a clock value the loop has already read.
- **Per post:** format about 100 bytes, decode them with `TextDecoder`, then `postMessage` a small object (a
  structured clone, roughly 10 to 50 microseconds). At 4 posts/s over a 600 s regen that is about 2400 posts, or
  about 0.1 s in total, under 0.02%. Even without throttling, 2828 posts would cost about the same. The real
  reason to throttle is the main thread: re-rendering the status 2828 times wastes frames, so the kit should also
  update the UI at most once per animation frame.
- **Heartbeat in `check_now`:** this adds no clock reads, only a compare.

## Compatibility

Wasm imports are mandatory: a host that does not supply `env.ck_host` gets a `LinkError` when it instantiates.

- **Old wasm, new host:** extra imports are ignored, so this case is safe.
- **New wasm, old host:** this breaks. In this repo the hosts that build `env` by hand are `wasm-host.ts`,
  `book/tools/run.mjs` and `tools/{kernel,golden,q,qall,runlog,cdtcmp,sketch2_oracle,sketch3_oracle}.mjs`, and
  all of them must gain the one-line import in the same commit. External hosts must add it too: CivilKit
  (`docs/civilkit-integration-spec.md`) and anyone following `docs/kernel-interface.md`. Note the change in that
  ABI table and in the release notes.
- **Future-proofing:** `WasmHost` can fill any import it does not know with a no-op, using
  `WebAssembly.Module.imports(mod)`. Later additions then never break this host again.
- **The kit's stale copy:** the kit's copy of `public/kernel/` must move together with `@ck/kernel-client`, as
  already required.
- **No opt-in field:** because the cost is negligible, no request option is needed. A host whose import does
  nothing just returns 0.

## What the kit would do with it

- **Status display:** show "Regenerating 1234 / 2828 · Fillet 12 · 4:11" in the status bar or as an overlay on
  the viewport. Start the bar at `reused` so cache hits show up as instant progress. Highlight the current
  feature in the tree.
- **Time estimate:** treat any ETA as rough, since feature costs vary by orders of magnitude.
- **Stall warning:** when there is no heartbeat for more than 10 s, say "Fillet 12 is taking long".
- **Stop button:** a soft stop where a flag is available (Node, native, isolated browser). Otherwise "Stop
  (restarts the kernel)", which calls `terminate()` and reboots.

## Recommendation

Use the generic `ck_host` import plus the `budget::set_progress` hook, which reuses the existing clock and budget
machinery. Do not use polling from outside, which a synchronous wasm call cannot serve, or wasm threads.

**Smallest first step** (progress only, no cancel; one kernel branch):

1. In `ck_core::budget`, add `set_progress` and a throttled `report_progress`. In `regen_from`, call it before
   each feature and at the end, outermost regen only.
2. In `ck-wasm`, add the `env.ck_host` import. Add it in `wasm-host.ts` (with a no-op fill for unknown imports)
   and in every `tools/*.mjs` and book host. Update `docs/kernel-interface.md`.
3. In kernel-client, add the `HostResponse` variant `{kind:'progress', id, ...}`, forward it in both workers, and
   add `request(msg, { onProgress })`.
4. Add a test in kernel-client that regenerates a 50-feature part with the throttle at 0, then checks that the
   indices it receives are increasing, that it ends at `n`, and that the reply is unchanged.

**Next steps:** the return value as stop (`Which::Cancel`, `regenCancelled`, the cache checks), the SAB flag for
Node and the browser, the heartbeat in `check_now`, then the native `/progress` and `/cancel` endpoints.
