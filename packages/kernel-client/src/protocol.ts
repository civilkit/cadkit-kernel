// Binary reply envelope for the wasm kernel: [u32 json_len][json][pad to 8]
// [buffer 0][buffer 1]... Any JSON object shaped {$buf, type, len, offset}
// points at a bulk array. Mirrors tools/meshdump.mjs, except $buf payloads
// stay TypedArrays (structured-cloneable across the worker boundary) instead
// of expanding to plain arrays.

export type BufType = 'f32' | 'f64' | 'u32' | 'i32' | 'u8';

const CTORS = {
  f32: Float32Array,
  f64: Float64Array,
  u32: Uint32Array,
  i32: Int32Array,
  u8: Uint8Array,
} as const;

export type BufArray =
  | Float32Array | Float64Array | Uint32Array | Int32Array | Uint8Array;

/** A decoded bulk buffer: the $buf marker fields plus the typed data. */
export interface DecodedBuf {
  $buf: number;
  type: BufType;
  len: number;
  data: BufArray;
}

export function encodeRequest(id: number, msg: Record<string, unknown>): string {
  return JSON.stringify({ id, msg });
}

/** Split a raw reply into its JSON text and the decoded value ($bufs resolved). */
export function decodeReply(bytes: Uint8Array): { json: string; value: unknown } {
  const jl = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength).getUint32(0, true);
  const json = new TextDecoder().decode(bytes.subarray(4, 4 + jl));
  const base = (4 + jl + 7) & ~7;
  const dec = (v: unknown): unknown => {
    if (Array.isArray(v)) return v.map(dec);
    if (v && typeof v === 'object') {
      const o = v as Record<string, unknown>;
      if ('$buf' in o && typeof o.type === 'string' && o.type in CTORS) {
        const C = CTORS[o.type as BufType];
        const n = o.len as number;
        const data = new C(bytes.slice(base + (o.offset as number), base + (o.offset as number) + n * C.BYTES_PER_ELEMENT).buffer);
        return { $buf: o.$buf, type: o.type, len: n, data } as DecodedBuf;
      }
      return Object.fromEntries(Object.entries(o).map(([k, x]) => [k, dec(x)]));
    }
    return v;
  };
  return { json, value: dec(JSON.parse(json)) };
}

/** The kernel's envelope once parsed: ok/result or ok:false/error. */
export interface KernelReply {
  ok: boolean;
  result?: unknown;
  error?: string;
  trap?: string;
}

export function toKernelReply(parsed: { ok?: unknown; result?: unknown; error?: unknown }): KernelReply {
  if (parsed.ok) return { ok: true, result: parsed.result };
  return { ok: false, error: typeof parsed.error === 'string' ? parsed.error : 'unknown error' };
}

/**
 * A progress event the kernel posts while a long request runs (`env.ck_host` kind 1; docs/regen-progress.md).
 * `i` features of `n` are done (cache-resumed and suppressed ones count as done), so the first event of a resumed
 * regen already reads e.g. 2400 / 2828, and the last one has `i === n`. `reused` is how many came from the regen
 * cache. `id`, `name` and `type` are the feature about to run (the last feature in the final event). `ms` is the
 * time since the regen started (0 when the kernel has no clock). Additive: unknown fields may appear later.
 */
export interface KernelProgress {
  i: number;
  n: number;
  reused: number;
  id: string;
  name: string;
  type: string;
  ms: number;
  phase: string;
}

/** Options of one `request`. */
export interface RequestOptions {
  /** Progress events of this call, in order, before its reply arrives. Throttled by the kernel (about 4 per second). */
  onProgress?: (p: KernelProgress) => void;
}

/** Messages between the main thread and the wasm worker host. */
export type HostRequest =
  | { kind: 'init'; wasmPath: string }   // node worker: read from disk
  | { kind: 'init'; wasmUrl: string }    // browser worker: fetched
  | { kind: 'call'; id: number; body: string };

/** A main thread that does not know a `kind` ignores the message (an older client meets `progress` this way). */
export type HostResponse =
  | { kind: 'ready'; commit: string }
  | { kind: 'fail'; error: string }
  | { kind: 'progress'; id: number; progress: KernelProgress }
  | { kind: 'done'; id: number; reply: KernelReply };

/** The wire-protocol version this client was built against. A local native kernel service reports its own in `GET /version`;
 *  the app refuses a service whose number differs, so two kernels never mix inside one document. Bump together with the
 *  server's constant whenever a message or reply changes shape. */
export const KERNEL_PROTOCOL = 1;

/**
 * The ArrayBuffers behind the typed arrays in a reply (the display mesh is
 * several MB), for a postMessage transfer list so they are handed over, not
 * copied. Skips views onto a SharedArrayBuffer and empty ones.
 */
export function transferList(reply: unknown): ArrayBuffer[] {
  const bufs = new Set<ArrayBuffer>();
  const walk = (v: unknown): void => {
    if (ArrayBuffer.isView(v)) { if (v.buffer instanceof ArrayBuffer && v.byteLength > 0) bufs.add(v.buffer); return; }
    if (Array.isArray(v)) { for (const x of v) walk(x); return; }
    if (v && typeof v === 'object') for (const x of Object.values(v)) walk(x);
  };
  walk(reply);
  return [...bufs];
}
