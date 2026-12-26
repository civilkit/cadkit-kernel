// node --test tools/kernel.test.mjs
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Kernel } from './kernel.mjs';

test('pointers above 2 GB, returned as negative numbers, are read unsigned', () => {
  const memory = { buffer: new ArrayBuffer(2 ** 31 + 4096) };
  const put = (at, text) => new Uint8Array(memory.buffer, at).set(new TextEncoder().encode(text));
  const request = 2 ** 31, reply = 2 ** 31 + 1024, commit = 2 ** 31 + 2048;
  new DataView(memory.buffer).setUint32(reply, 2, true);
  put(reply + 4, '{}');
  put(commit, 'abc');
  const k = Object.create(Kernel.prototype);
  k.x = { memory, ck_alloc: () => request | 0, ck_request: () => 6, ck_reply: () => reply | 0, ck_commit: () => commit | 0, ck_commit_len: () => 3 };
  k.boot = () => {};
  assert.equal(k.commit(), 'abc');
  const r = k.request('hi');
  assert.equal(r.trap, undefined);
  assert.equal(r.json, '{}');
});
