# Binary interface to the kernel wasm (design note)

Status: proposal, not implemented. Owner decision needed on the points in the last section.

## Present state

The wasm module (`crates/ck-wasm/src/lib.rs`) has one request path:

| export / import | role |
|---|---|
| `ck_alloc(n) -> ptr` | allocates `max(n, 1)` bytes; ownership passes to `ck_request`. Panics (so traps) if memory cannot grow. |
| `ck_request(ptr, len) -> u32` | takes the buffer, runs `ck_server::handle(body)`, frees the body, stores the encoded reply in a thread-local `REPLY` and returns its length. |
| `ck_reply() -> ptr` | pointer to the last reply; valid until the next `ck_request`. |
| `ck_commit()`, `ck_commit_len()` | static build id `"ck <revision>"`. |
| import `ck_panic(ptr, len)` | panic hook text; with `panic = abort` the call then traps. |
| imports `ck_now`, `ck_unix_ms` | clocks for the time budget (`ck_core::budget`). |

The request body is JSON text `{id, msg}`. The reply is already partly binary (`crates/ck-server/src/reply.rs`): `[u32 LE json_len][json][spaces to 8-byte boundary][buffer 0][buffer 1]...`, where JSON objects `{"$buf":i,"type":"f32","len":n,"offset":o}` point into the buffer area. Errors are `{"ok":false,"error":"<code or text>","ms":..}` with the same framing.

Host side (`packages/kernel-client/src/wasm-host.ts`): `callRaw` encodes the string, `ck_alloc`, copies in, `ck_request`, then `slice`s the whole reply out of `memory.buffer`. Every pointer and length is passed through `u32(n) = n >>> 0`, because a wasm i32 above 2 GiB reads as negative in JS. On any exception the host records the panic text, re-instantiates the module and throws; all kernel state (the per-tag `Session`) is lost. `decodeReply` copies each `$buf` into its own `ArrayBuffer` so it can be transferred across the worker boundary.

Costs this leaves:

- Large inputs travel as JSON text: triangle soups for `meshToSolid` / `meshDecimate` as number arrays (2 to 3 times the binary size, plus parse time), file imports (`importSldprt`, `importSkp`, `importF3d`, `loadFont`) as base64 (+33 %, then decoded into a second copy).
- Nothing but a tag's `State` lives across calls. A mesh or file used by two requests is sent twice.
- A reply is built whole in wasm memory, then copied whole into JS (`slice`), then each buffer copied again by `decodeReply`. A several hundred MB reply needs about three times that at its peak, and one reply cannot exceed what a single JS `ArrayBuffer` and the 4 GiB wasm32 memory allow.

## Goals

1. Large inputs as typed arrays or raw bytes, copied once into wasm memory, no text encoding.
2. Object handles: the host can keep a kernel-side object (an imported file, a mesh, a body, an encoded document) and name it in later requests.
3. Chunked replies: a large result is pulled by the host in bounded pieces instead of one buffer.
4. The same handlers, time budget and error codes as the JSON path.

## Non-goals

- Replacing the JSON interface or the JSON message schema. `msg` stays JSON; only bulk data moves out of it.
- wasm64 / memory64, threads, or shared memory.
- Persisting handles across a trap, a reload or a document reopen.
- Changing the native service (`docs/native-service.md`) in the first phase.

## Proposed exports

All integers little-endian. Pointers and lengths are u32 (the host keeps applying `u32()`).

| export | meaning |
|---|---|
| `ck_bin_version() -> u32` | binary protocol version (1). Absent export = no binary path. |
| `ck_try_alloc(n) -> ptr` | like `ck_alloc` but returns 0 when memory cannot grow, instead of trapping. |
| `ck_bin_request(ptr, len) -> u32` | runs one framed request (layout below); takes ownership of the buffer like `ck_request`. Returns the length of the reply at `ck_reply()`. |
| `ck_bin_pull(stream, max) -> u32` | copies the next at most `max` bytes of a chunked reply into the reply slot; returns the byte count (0 = finished, the stream is released). |
| `ck_bin_release(handle) -> u32` | releases one handle; 0 = released, 1 = unknown or stale. |
| `ck_bin_release_all() -> u32` | releases every handle; returns how many. |

`ck_reply()` is reused: after `ck_bin_request` or `ck_bin_pull` it points at that call's bytes, valid until the next call of any request export.

### Request frame

```
offset size field
0      4    magic "CKB1" (0x43 0x4B 0x42 0x31)
4      2    version (1)
6      2    kind (1 = call; others reserved)
8      4    flags (bit 0: allow chunked reply)
12     4    chunk_max: largest reply the host accepts in one piece, bytes (0 = kernel default)
16     4    json_len
20     4    n_inputs
24     json_len bytes   UTF-8 JSON {id, msg}, padded with spaces to 8
..     16 * n_inputs    input descriptors
..     input area, each input 8-aligned
```

Input descriptor (16 bytes): `u8 type` (same codes as reply buffers: 0 f32, 1 f64, 2 u32, 3 i32, 4 u8), `u8[3]` zero, `u32 count` (elements), `u32 offset` (from the start of the input area), `u32` zero.

Inside `msg`, `{"$in": i}` stands for input `i` and `{"$h": n}` for a handle, wherever the JSON form accepts an array or a base64 string. Example: `{"type":"meshToSolid","positions":{"$in":0},"indices":{"$in":1}}`.

### Reply frame

```
0   4  magic "CKB1"
4   2  version
6   2  kind: 1 = whole reply, 2 = head of a chunked reply
8   4  flags (0)
12  4  reserved (0)
16  .. the existing reply bytes: [u32 json_len][json][pad][buffers]   (kind 1)
16  .. [u32 json_len][json][pad]                                       (kind 2)
```

For kind 2 the JSON is the normal envelope plus `"stream":{"$h":n,"bytes":total}`. The `total` bytes the host then pulls are exactly the buffer area of a kind 1 reply, so the `$buf` offsets in the head JSON apply unchanged. The host can allocate one `ArrayBuffer` of `total` bytes (or one per `$buf`) and fill it chunk by chunk.

## Handles

- A handle is a nonzero u32: low 24 bits slot, high 8 bits generation. A released slot gets a new generation, so a stale handle is detected, not misread.
- Kinds: `bytes` (an uploaded file), `mesh`, `body` (a copy of a body taken out of a tag's state), `document` (an encoded export), `stream` (a chunked reply). A request asks for one with `"keep": true` (or a request type made for it, such as `holdInput`), and the reply carries `{"$h": n, "kind": "mesh", "bytes": b}`.
- Tags stay as they are. A tag is named, mutable document state; a handle is an immutable value. Handlers that take a body from a tag today can take `{"$h": n}` instead.
- Release is explicit. The kit releases on document close and calls `ck_bin_release_all` when it resets a session. A stream releases itself when fully pulled.
- Limits: at most 4096 live handles and a held-bytes cap (default 1 GiB, counted by the kernel). Over a limit the request fails with `handleLimit` and nothing is created.
- A trap invalidates every handle. The host keeps an instance epoch, increments it on reboot, and stores handles as `{epoch, id}`; a handle from an old epoch is refused on the JS side before it reaches the kernel.

## Errors, panics, budget

- Same envelope, same error strings and codes as JSON (`BAD_MSG`, `NO_TYPE`, `unknown request ...`, the handlers' own codes, `*BudgetExceeded`). New codes only for frame problems: `badFrame` (magic, length or descriptor out of range), `unsupportedVersion`, `badInput` (`$in` index or type wrong for the field), `staleHandle`, `handleLimit`.
- A frame error is answered as a normal error reply (kind 1); the kernel never trusts an offset before checking it against `len`.
- The time budget is the same: handlers run through the same `Cx` and `ck_core::budget`. Pulling chunks does no geometry work and has no budget.
- Panics are unchanged: `ck_panic` text, trap, host reboots, all state and handles gone, pending pulls fail with the trap message.

## Memory limits

- wasm32 memory is at most 4 GiB. The kernel's own data, the request, held handles and a buffered reply all share it. Above 2 GiB every pointer and length is negative as a JS number, so `u32()` stays mandatory on every value returned by an export (already tested in `wasm-host.test.ts`).
- All lengths in the frames are u32; one input or one reply buffer is limited to below 4 GiB by the format and to 1 GiB by policy (`badInput` above).
- Binary input removes the text and base64 copies: an uploaded file costs its size once in wasm memory instead of about 2.3 times (base64 string plus decoded bytes).
- Chunking bounds the JS side: no single `slice` of the whole reply, no extra per-buffer copy. In phase 1 the kernel still holds the whole encoded reply while it is pulled (see the open decisions).
- `ck_try_alloc` turns an out-of-memory on the request buffer into an error the host can show, instead of a trap that loses the session.

## Backwards compatibility

- `ck_alloc`, `ck_request`, `ck_reply`, `ck_commit*` and the JSON reply framing do not change. `KERNEL_PROTOCOL` stays 1; the binary path has its own version in the frame.
- `ck_bin_request` decodes the frame into the same `Json` message (with `$in` / `$h` placeholders) and calls the same handler table. A handler that does not understand a placeholder answers `badInput`, so handlers can move over one at a time.
- Hosts detect the path with `"ck_bin_request" in exports`; an older wasm simply lacks it and the kit keeps using JSON.
- The native service keeps serving JSON. Binary over HTTP is a later step.

## Kit adoption, step by step

1. Kernel: the exports, frame encode and decode, handles table, a `ping` round trip and a frame fuzz test. No handler changes. Host: `WasmHost.callBin(json, inputs)` with feature detection.
2. Chunked replies for the biggest existing replies (regen snapshot with display meshes, exports). The worker fills transferable `ArrayBuffer`s directly from pulls, so `decodeReply`'s extra copy goes away for that path.
3. Binary inputs for the base64 imports (`importSldprt`, `importSkp`, `importF3d`, `loadFont`) and the mesh requests (`meshToSolid`, `meshDecimate`, `meshToFeatures`). The worker message `HostRequest` gains `{kind: 'callBin', id, body, inputs}` with the inputs in the transfer list.
4. Handles: keep an imported file as `bytes` so a re-import or `builtExport` does not resend it; keep a mesh across `meshToSolid` and `meshToFeatures`. Release on document close.
5. Measure peak wasm memory and wall time on the largest test documents before and after each step; keep the JSON path as fallback until the binary path has run through one release.

## Open decisions for the owner

1. **Scalar exports for pull and release, or everything framed?** Recommendation: frame only `ck_bin_request`; pull and release take plain integers.
2. **Buffered or lazily generated chunks?** Buffered keeps the whole reply in wasm memory while it is pulled; lazy (per body or per mesh) bounds the kernel side too but needs handlers that produce output incrementally. Recommendation: buffered in phase 1, lazy only for the display mesh if measurements show the need.
3. **Default chunk size.** Recommendation: 16 MiB, overridable per request with `chunk_max`.
4. **Handle release: explicit only, or also a JS `FinalizationRegistry`?** Recommendation: explicit release plus release-all on document close; use a finalizer only to log leaks in development.
5. **Should handles replace tags?** Recommendation: no. Tags are document state, handles are values; keep both.
6. **Policy cap on one buffer (1 GiB) and held bytes (1 GiB).** Recommendation: as proposed, revisit after measuring the largest real imports.
7. **Binary frames in the native service.** Recommendation: not in phase 1; later the same frame as an HTTP body with its own content type, chunks as follow-up GETs on the stream handle.
8. **Add `ck_try_alloc` now?** Recommendation: yes, in step 1; it is small and also lets the JSON path report out-of-memory without a trap.
