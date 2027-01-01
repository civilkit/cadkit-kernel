//! The wasm ABI boundary (cdylib). Matches kernelworker.js exactly:
//!
//! exports: `memory`, `ck_alloc(n) -> ptr`, `ck_request(ptr, len) -> u32`,
//!          `ck_reply() -> ptr`, `ck_commit() -> ptr`, `ck_commit_len() -> u32`
//! imports (module `env`): `ck_panic(ptr, len)`, `ck_now() -> f64`,
//!          `ck_unix_ms() -> f64`, `ck_host(kind, ptr, len) -> i32`
//!
//! `ck_host` carries events from inside a running request (docs/kernel-interface.md): kind 1 is regen
//! progress, a small JSON object `{i, n, reused, id, name, type, ms, phase}` (see [`progress`]); the host copies
//! the bytes out during the call. Its return value is reserved (a future "stop"); a host returns 0.
//!
//! Evidence (kernel.wat):
//! - `ck_alloc` (type i32->i32): one-time init, then allocates `max(n, 1)`
//!   bytes with align 1, panicking on failure;
//! - `ck_request` (i32,i32->i32): one-time init, borrows the global server
//!   (RefCell flag @8527280) and takes ownership of the request buffer
//!   (capacity `max(len, 1)` - it is freed after the call);
//! - `ck_reply`: borrows the global reply Vec (RefCell flag @8527208) and
//!   returns its data pointer;
//! - `ck_commit` returns a static string, `ck_commit_len` its length: `"ck <revision>"`, the revision being
//!   `CK_COMMIT` at build time, else `git rev-parse HEAD`, else `unknown` (see `build.rs`). Consumers compare
//!   only its last token, as a hex prefix.
//! - panics reach the host through `ck_panic` as the std PanicHookInfo
//!   Display text, e.g. "panicked at /rustc/<hash>/library/core/src/time.rs:
//!   962:23:\ncannot convert float seconds to Duration: value is either too
//!   big or NaN" (oracle with ck_now returning Infinity); then `panic=abort`
//!   traps (`unreachable`) and the host re-instantiates.

use std::cell::RefCell;

/// The build id `ck_commit` reports: `ck <revision>` (set `CK_COMMIT` to override the git revision).
pub const COMMIT: &str = concat!("ck ", env!("CK_WASM_COMMIT"));

pub mod drag;
pub mod engine;
pub mod live;
pub mod mbd_q;
pub mod mesh_decimate;
pub mod mesh_features;
pub mod profile_q;
pub mod refdiff;
mod relink;
pub mod regen_cache;
pub mod view_cache;
pub mod sketch_q;
pub mod f3d_features;
pub mod sldasm;
pub mod sldprt_preview;

#[cfg(target_arch = "wasm32")]
mod host {
    #[link(wasm_import_module = "env")]
    extern "C" {
        pub fn ck_panic(ptr: *const u8, len: usize);
        pub fn ck_now() -> f64;
        pub fn ck_unix_ms() -> f64;
        pub fn ck_host(kind: u32, ptr: *const u8, len: usize) -> i32;
    }
}

#[cfg(not(target_arch = "wasm32"))]
mod host {
    //! Native stand-ins so the rlib links in tests.
    pub unsafe fn ck_panic(ptr: *const u8, len: usize) {
        let s = std::str::from_utf8(std::slice::from_raw_parts(ptr, len)).unwrap_or("?");
        eprintln!("ck_panic: {s}");
    }
    pub unsafe fn ck_now() -> f64 {
        0.0
    }
    pub unsafe fn ck_unix_ms() -> f64 {
        0.0
    }
    pub unsafe fn ck_host(_kind: u32, _ptr: *const u8, _len: usize) -> i32 {
        0
    }
}

fn now() -> f64 {
    unsafe { host::ck_now() }
}

fn unix_ms() -> f64 {
    unsafe { host::ck_unix_ms() }
}

/// `ck_host` event kind of a regen progress post.
pub const HOST_PROGRESS: u32 = 1;

/// The JSON payload of a progress post: `{"i","n","reused","id","name","type","ms","phase"}`.
pub fn progress_json(p: &ck_core::budget::Progress) -> String {
    let o = ck_json::Obj::new()
        .put("i", p.index as f64)
        .put("n", p.total as f64)
        .put("reused", p.reused as f64)
        .put("id", p.id)
        .put("name", p.name)
        .put("type", p.type_name)
        .put("ms", p.elapsed_ms.round())
        .put("phase", p.phase);
    ck_json::to_string(&o.build())
}

/// The progress hook the wasm installs: posts each throttled progress event to the host through `ck_host`.
fn progress(p: &ck_core::budget::Progress) -> bool {
    let s = progress_json(p);
    unsafe { host::ck_host(HOST_PROGRESS, s.as_ptr(), s.len()) != 0 }
}

thread_local! {
    static ATTACHED: RefCell<Option<Vec<u8>>> = const { RefCell::new(None) };
    static REPLY: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

fn init() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        std::panic::set_hook(Box::new(|info| {
            let s = info.to_string();
            unsafe { host::ck_panic(s.as_ptr(), s.len()) }
        }));
        ck_server::clock::set_now(now);
        ck_server::clock::set_unix_ms(unix_ms);
        engine::install();
        // the wasm entry only: native hosts (ck-native, tests) call engine::install and get no progress hook
        ck_core::budget::set_progress(Some(progress));
    });
}

/// Room for a request body of `n` bytes (ownership passes to `ck_request`).
#[no_mangle]
pub extern "C" fn ck_alloc(n: usize) -> *mut u8 {
    init();
    let mut v: Vec<u8> = Vec::with_capacity(n.max(1));
    let p = v.as_mut_ptr();
    std::mem::forget(v);
    p
}

/// Run one request; returns the total reply length (see [`ck_reply`]).
///
/// # Safety
/// `ptr` must come from [`ck_alloc`] with `n >= len`.
#[no_mangle]
pub unsafe extern "C" fn ck_request(ptr: *mut u8, len: usize) -> u32 {
    init();
    // GUESS (consistent with the WAT): the buffer was allocated with
    // capacity max(len, 1) - hosts always alloc exactly `len` bytes.
    let body = Vec::from_raw_parts(ptr, len, len.max(1));
    let reply = ck_server::handle(&body);
    // (bytes nobody took are not for a later request)
    attached();
    drop(body);
    let n = reply.len() as u32;
    REPLY.with(|r| *r.borrow_mut() = reply);
    n
}

/// Bytes for the next request to use as they are (`liveImport` without `data`), instead of base64 in its message.
///
/// # Safety
/// `ptr` must come from [`ck_alloc`] with `n >= len`.
#[no_mangle]
pub unsafe extern "C" fn ck_attach(ptr: *mut u8, len: usize) {
    let z = Vec::from_raw_parts(ptr, len, len.max(1));
    ATTACHED.with(|a| *a.borrow_mut() = Some(z));
}

/// What [`ck_attach`] left, once.
pub fn attached() -> Option<Vec<u8>> {
    ATTACHED.with(|a| a.borrow_mut().take())
}

/// Pointer to the last reply (`ck_request`'s return value bytes long).
#[no_mangle]
pub extern "C" fn ck_reply() -> *const u8 {
    REPLY.with(|r| r.borrow().as_ptr())
}

#[no_mangle]
pub extern "C" fn ck_commit() -> *const u8 {
    COMMIT.as_ptr()
}

#[no_mangle]
pub extern "C" fn ck_commit_len() -> u32 {
    COMMIT.len() as u32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn abi_roundtrip() {
        let body = br#"{"id":1,"msg":{"type":"ping"}}"#;
        let p = ck_alloc(body.len());
        unsafe { std::ptr::copy_nonoverlapping(body.as_ptr(), p, body.len()) };
        let n = unsafe { ck_request(p, body.len()) } as usize;
        let r = unsafe { std::slice::from_raw_parts(ck_reply(), n) };
        assert_eq!(n, 48);
        assert_eq!(&r[4..45], br#"{"ok":true,"result":{"pong":true},"ms":0}"#);
        assert_eq!(ck_commit_len() as usize, COMMIT.len());
        assert!(COMMIT.starts_with("ck ") && COMMIT.len() > 3);
    }

    #[test]
    fn progress_payload() {
        let p = ck_core::budget::Progress { index: 1234, total: 2828, reused: 800, id: "f1234", name: "Fillet \"12\"", type_name: "fillet", elapsed_ms: 251300.4, phase: "regen" };
        assert_eq!(progress_json(&p), r#"{"i":1234,"n":2828,"reused":800,"id":"f1234","name":"Fillet \"12\"","type":"fillet","ms":251300,"phase":"regen"}"#);
    }
}
