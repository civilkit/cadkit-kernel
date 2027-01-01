// Minimal host for a kernel wasm (original or rebuilt), mirroring
// kernelworker.js: env imports ck_now / ck_unix_ms / ck_panic / ck_host, re-instantiate
// after a trap.
export class Kernel {
  constructor(mod, { now = () => 0, unixMs = () => 0 } = {}) {
    this.mod = mod;
    this.env = {
      ck_now: now, ck_unix_ms: unixMs,
      ck_host: () => 0,   // events from a running request (kind 1: progress); 0 = carry on
      ck_panic: (p, l) => { this.panic = new TextDecoder().decode(new Uint8Array(this.x.memory.buffer, p >>> 0, l >>> 0)); },
    };
    this.boot();
  }
  boot() { this.x = new WebAssembly.Instance(this.mod, { env: this.env }).exports; }
  commit() { return new TextDecoder().decode(new Uint8Array(this.x.memory.buffer, this.x.ck_commit() >>> 0, this.x.ck_commit_len() >>> 0)); }
  /** Bytes for the next request (liveImport), instead of base64 in it. */
  attach(z) { const p = this.x.ck_alloc(z.length); new Uint8Array(this.x.memory.buffer, p, z.length).set(z); this.x.ck_attach(p, z.length); }
  request(body) {
    const b = new TextEncoder().encode(body.replace(/"format"\s*:\s*"ck-part"/g, '"format":"ck-part"')); this.panic = null;   // the original kernel.wasm only accepts the format's old name; ours reads both
    try {
      const p = this.x.ck_alloc(b.length) >>> 0;
      new Uint8Array(this.x.memory.buffer, p, b.length).set(b);
      const total = this.x.ck_request(p, b.length) >>> 0, o = this.x.ck_reply() >>> 0;
      const bytes = new Uint8Array(this.x.memory.buffer.slice(o, o + total));
      const jl = new DataView(bytes.buffer).getUint32(0, true);
      return { total, bytes, json: new TextDecoder().decode(bytes.subarray(4, 4 + jl)) };
    } catch (e) { const r = { trap: `${e.message}${this.panic ? ' panic=' + this.panic : ''}`, json: null, total: 0 }; this.boot(); return r; }
  }
}
