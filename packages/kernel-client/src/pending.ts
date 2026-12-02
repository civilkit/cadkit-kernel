// pending.ts: the table of calls in flight on a worker. Once the worker is
// gone (error, exit, messageerror, timeout) every waiting call is answered
// with the same `{ ok: false, trap }` shape a wasm trap uses, and every later
// call is answered at once, so a dead worker never leaves a caller hanging.
import type { KernelProgress, KernelReply } from './protocol.js';

export class PendingCalls {
  private readonly waiting = new Map<number, (r: KernelReply) => void>();
  private readonly listeners = new Map<number, (p: KernelProgress) => void>();
  private nextId = 1;
  private deadReason: string | null = null;

  /** Why the worker is unusable, or null while it is alive. */
  get dead(): string | null { return this.deadReason; }
  get size(): number { return this.waiting.size; }

  /** Register a call; returns its id and the promise, or an already-settled promise when dead. */
  open(onProgress?: (p: KernelProgress) => void): { id: number; reply: Promise<KernelReply> } {
    const id = this.nextId++;
    if (this.deadReason !== null) return { id, reply: Promise.resolve({ ok: false, trap: this.deadReason }) };
    if (onProgress) this.listeners.set(id, onProgress);
    return { id, reply: new Promise<KernelReply>((resolve) => { this.waiting.set(id, resolve); }) };
  }

  /** A progress event of call `id`: passed to its listener while the call waits; dropped otherwise. A throwing listener does not stop the call. */
  progress(id: number, p: KernelProgress): void {
    const l = this.listeners.get(id);
    if (!l || !this.waiting.has(id)) return;
    try { l(p); } catch { /* progress is advisory */ }
  }

  settle(id: number, reply: KernelReply): void {
    this.listeners.delete(id);
    const w = this.waiting.get(id);
    if (!w) return;
    this.waiting.delete(id);
    w(reply);
  }

  /** Mark the worker dead (first reason wins) and answer everything waiting. */
  fail(reason: string): void {
    if (this.deadReason === null) this.deadReason = reason;
    const trap = this.deadReason;
    const all = [...this.waiting.values()];
    this.waiting.clear();
    this.listeners.clear();
    for (const w of all) w({ ok: false, trap });
  }
}
