// wasm-host.ts: one wasm instance, call(body) -> KernelReply, reboots after a trap.
// No Node or DOM imports, so the Node worker and the browser worker share it.
import { decodeReply, toKernelReply, type KernelProgress, type KernelReply } from './protocol.js';

interface WasmExports {
  memory: WebAssembly.Memory;
  ck_alloc(n: number): number;
  ck_request(ptr: number, len: number): number;
  ck_reply(): number;
  ck_commit(): number;
  ck_commit_len(): number;
}

/** A pointer or length from wasm is an i32 that JS sees as signed: above 2 GiB it reads negative, so every one is made unsigned before use. */
export const u32 = (n: number): number => n >>> 0;

/** `env.ck_host` event kinds (docs/kernel-interface.md). */
export const CK_HOST_PROGRESS = 1;

/** Options of one call. */
export interface CallOptions {
  /** Called during the call with each progress event the kernel posts (a long regen: about every 250 ms, plus the first and last feature). */
  onProgress?: (p: KernelProgress) => void;
}

/**
 * The import object for `mod`: `given`, plus a no-op returning 0 for every function the module imports that `given`
 * lacks, so a newer kernel wasm with an import this host does not know still links. Returns the names it filled.
 */
export function linkImports(
  mod: WebAssembly.Module,
  given: Record<string, Record<string, unknown>>,
): { imports: WebAssembly.Imports; stubbed: string[] } {
  const imports: Record<string, Record<string, unknown>> = {};
  for (const [m, o] of Object.entries(given)) imports[m] = { ...o };
  const stubbed: string[] = [];
  for (const imp of WebAssembly.Module.imports(mod)) {
    if (imp.kind !== 'function') continue;
    const ns = (imports[imp.module] ??= {});
    if (!(imp.name in ns)) {
      ns[imp.name] = () => 0;
      stubbed.push(`${imp.module}.${imp.name}`);
    }
  }
  return { imports: imports as WebAssembly.Imports, stubbed };
}

export class WasmHost {
  private inst!: WasmExports;
  private panic: string | null = null;
  private onProgress: ((p: KernelProgress) => void) | null = null;
  commit = '';
  /** Imports the module asked for that this host does not provide (filled with no-ops). */
  stubbed: string[] = [];

  /** `opts.now` replaces the monotonic clock (`performance.now`), for example a stepping clock in tests. */
  constructor(private readonly mod: WebAssembly.Module, private readonly opts: { now?: () => number } = {}) {
    this.boot();
  }

  /** `env.ck_host(kind, ptr, len) -> i32`: an event from inside a running call. The payload is copied out before
   *  anything else runs; a bad payload or a throwing callback never reaches the kernel. Returns 0 (non-zero is
   *  reserved for "stop"). */
  private host(kind: number, ptr: number, len: number): number {
    if (kind !== CK_HOST_PROGRESS || this.onProgress === null) return 0;
    try {
      const text = new TextDecoder().decode(new Uint8Array(this.inst.memory.buffer, u32(ptr), u32(len)).slice());
      this.onProgress(JSON.parse(text) as KernelProgress);
    } catch { /* progress is advisory */ }
    return 0;
  }

  private boot(): void {
    const env = {
      ck_now: this.opts.now ?? (() => performance.now()),
      ck_unix_ms: () => Date.now(),
      ck_panic: (p: number, l: number) => {
        this.panic = new TextDecoder().decode(new Uint8Array(this.inst.memory.buffer, u32(p), u32(l)));
      },
      ck_host: (kind: number, p: number, l: number) => this.host(kind, p, l),
    };
    const { imports, stubbed } = linkImports(this.mod, { env });
    this.stubbed = stubbed;
    this.inst = new WebAssembly.Instance(this.mod, imports).exports as unknown as WasmExports;
    this.commit = new TextDecoder().decode(
      new Uint8Array(this.inst.memory.buffer, u32(this.inst.ck_commit()), u32(this.inst.ck_commit_len())),
    );
  }

  /** One request; returns the raw framed reply bytes (what a native service sends over the wire). Throws on a trap (the instance is rebooted first). */
  callRaw(body: string, opts: CallOptions = {}): Uint8Array {
    const b = new TextEncoder().encode(body);
    this.panic = null;
    this.onProgress = opts.onProgress ?? null;
    try {
      const x = this.inst;
      const p = u32(x.ck_alloc(b.length));
      new Uint8Array(x.memory.buffer, p, b.length).set(b);
      const total = u32(x.ck_request(p, b.length));
      const o = u32(x.ck_reply());
      return new Uint8Array(x.memory.buffer).slice(o, o + total);
    } catch (e) {
      const trap = `${(e as Error).message}${this.panic ? ' panic=' + this.panic : ''}`;
      try { this.boot(); } catch { /* leave the old instance; next call traps again */ }
      throw new Error(trap);
    } finally {
      this.onProgress = null;
    }
  }

  call(body: string, opts: CallOptions = {}): KernelReply {
    try {
      return toKernelReply(decodeReply(this.callRaw(body, opts)).value as { ok?: unknown; result?: unknown; error?: unknown });
    } catch (e) {
      return { ok: false, trap: (e as Error).message };
    }
  }
}
