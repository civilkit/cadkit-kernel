//! Effort in place of wall time, for tests that bound how long the kernel works: counts that are the same on an idle and on a
//! loaded machine (a wall-clock bound measures the load of the test machine as much as the code).
//!
//! * [`allocs`]: heap allocations of the calling thread. Nearly every loop of the kernel allocates (a polygon per pair of cells, the
//!   mate records per part solve), so this also sees a stretch that polls no budget and evaluates no geometry, which
//!   `ck_core::budget`'s own counts cannot see.
//! * [`effort`]: the allocations plus the polled work and the curve and surface evaluations of `ck_core::budget`.
//! * [`clock_ms`]: a host clock for `ck_core::budget::set_clock` that runs on the effort, so a limit in "ms" falls at the same point
//!   of the same build in every run.
//! * [`within`]: runs a closure on its own thread and fails once it has allocated more than its limit, so a loop that does not
//!   end fails the test instead of stalling it.
//!
//! What none of this sees is a loop that does not end and neither allocates, polls nor evaluates: the time limit CI puts on every test
//! binary is what ends that.
//!
//! A test binary that has `mod effort;` runs on the counting allocator below.
#![allow(dead_code)]
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::mpsc;
use std::time::Duration;

struct Counting;

#[global_allocator]
static ALLOCATOR: Counting = Counting;

thread_local! {
    /// This thread's allocation count (`None` until the thread first asks for it: not counted before). Only the thread itself
    /// writes it; [`within`] reads it from outside.
    static COUNTER: Cell<Option<&'static AtomicU64>> = const { Cell::new(None) };
    /// The last sum of `ck_core::budget`'s counts seen by [`effort`], and what its resets took off them so far.
    static SEEN: Cell<(u64, u64)> = const { Cell::new((0, 0)) };
}

fn count() {
    let _ = COUNTER.try_with(|c| {
        if let Some(n) = c.get() {
            n.store(n.load(Relaxed) + 1, Relaxed);
        }
    });
}

// SAFETY: every call goes to the system allocator unchanged; counting touches a thread-local `Cell` and an atomic, and allocates nothing.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        count();
        System.alloc(l)
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        count();
        System.alloc_zeroed(l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        count();
        System.realloc(p, l, n)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        System.dealloc(p, l)
    }
}

fn counter() -> &'static AtomicU64 {
    COUNTER.with(|c| match c.get() {
        Some(n) => n,
        None => {
            // (one counter per thread that asks, kept for the life of the test process)
            let n: &'static AtomicU64 = Box::leak(Box::new(AtomicU64::new(0)));
            c.set(Some(n));
            n
        }
    })
}

/// Heap allocations of this thread since it first asked.
pub fn allocs() -> u64 {
    counter().load(Relaxed)
}

/// Allocations, polled work and geometry evaluations of this thread so far; never decreases.
pub fn effort() -> u64 {
    // `budget::unbilled` puts its counts back after the call it does not bill: what it took off is added again here, so the clock
    // below does not run backwards (`unbilled` takes the time of that call off the clock itself, as it does with a real one)
    let now = ck_core::budget::work() + ck_core::budget::evals();
    let (last, mut lost) = SEEN.with(Cell::get);
    lost += last.saturating_sub(now);
    SEEN.with(|s| s.set((now, lost)));
    allocs() + now + lost
}

/// Units of [`effort`] to one "ms" of [`clock_ms`]: about what a native build of a blend or a boolean does in a real one (measured
/// 1 000 to 4 000).
pub const PER_MS: f64 = 2_500.0;

/// A host clock that runs on [`effort`] (see [`PER_MS`]).
pub fn clock_ms() -> f64 {
    effort() as f64 / PER_MS
}

/// Run `f` on its own thread; fail when it makes more than `limit` allocations, while it still runs or at its end.
pub fn within<R: Send + 'static>(limit: u64, what: &str, f: impl FnOnce() -> R + Send + 'static) -> R {
    let (tx, rx) = mpsc::channel();
    let (tx_n, rx_n) = mpsc::channel();
    std::thread::spawn(move || {
        let _ = tx_n.send(counter());
        let _ = tx.send(f());
    });
    let n = rx_n.recv().expect("the thread started");
    loop {
        let r = rx.recv_timeout(Duration::from_millis(50));
        let spent = n.load(Relaxed);
        assert!(spent <= limit, "{what}: {spent} allocations{}, at most {limit} expected", if r.is_err() { " and still running" } else { "" });
        match r {
            Ok(r) => {
                eprintln!("{what}: {spent} allocations, limit {limit}");
                return r;
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => panic!("{what}: failed (see the panic above)"),
        }
    }
}
