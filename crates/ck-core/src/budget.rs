//! Work budgets: a wall-clock deadline that long loops poll so a slow request ends with a structured error
//! instead of running for minutes.
//!
//! Two nested limits, both off until a clock is installed (`set_clock`; ck-wasm wires the host clock, native
//! tests install none, so they are never cut short):
//! * the regen limit (`opts.regenTimeMs`, default [`DEFAULT_REGEN_MS`]): the whole document, set by the outermost
//!   regen of a thread ([`RegenScope`]; a nested regen keeps it);
//! * the feature limit (`opts.featureTimeMs`, default [`DEFAULT_FEATURE_MS`]): one feature.
//!
//! A loop calls [`poll`] once per iteration (cheap: the clock is read every [`STRIDE`] calls) and, when it
//! returns `true`, stops and returns its own `...BudgetExceeded` error. Once a limit has passed it stays passed
//! until its scope ends, so the callers up the stack all see it and unwind.
use std::cell::Cell;

/// Default per-feature budget (ms) when the host has a clock.
pub const DEFAULT_FEATURE_MS: f64 = 120_000.0;
/// Default whole-regen budget (ms) when the host has a clock: long enough for the largest assemblies measured (a
/// 3,472-part engine builds in about 4 minutes), short enough that a runaway document ends in `regenBudgetExceeded`
/// instead of a hang.
pub const DEFAULT_REGEN_MS: f64 = 900_000.0;
/// The clock is read on every `STRIDE`-th poll.
const STRIDE: u32 = 16;

type Clock = fn() -> f64;

struct BudgetState {
    clock: Cell<Option<Clock>>,
    /// (deadline ms, start ms, limit ms) of the regen and of the feature scope.
    regen: Cell<Option<(f64, f64, f64)>>,
    feature: Cell<Option<(f64, f64, f64)>>,
    /// Latched expiry of the regen and of the feature scope.
    exp_regen: Cell<bool>,
    exp_feature: Cell<bool>,
    tick: Cell<u32>,
    /// Deterministic work done on this thread: one unit per [`poll`], [`STRIDE`] per [`expired`] (the loops that call
    /// them), whether or not a clock is installed.
    work: Cell<u64>,
    /// Geometry evaluations on this thread (see [`evals`]).
    evals: Cell<u64>,
    /// The work count past which the running work limit ([`WorkScope`]) has run out, and its latched expiry.
    work_limit: Cell<Option<u64>>,
    exp_work: Cell<bool>,
    /// The last clock reading of this thread ([`last_reading`]).
    last: Cell<Option<f64>>,
    unbilled: Cell<f64>,
    /// How many [`RegenScope`]s are live on this thread (only the outermost sets the regen limit).
    regen_depth: Cell<u32>,
}

impl BudgetState {
    const fn new() -> Self {
        Self {
            clock: Cell::new(None),
            regen: Cell::new(None),
            feature: Cell::new(None),
            exp_regen: Cell::new(false),
            exp_feature: Cell::new(false),
            tick: Cell::new(0),
            work: Cell::new(0),
            evals: Cell::new(0),
            work_limit: Cell::new(None),
            exp_work: Cell::new(false),
            last: Cell::new(None),
            unbilled: Cell::new(0.0),
            regen_depth: Cell::new(0),
        }
    }

    #[inline]
    fn latched(&self) -> bool {
        self.exp_regen.get() || self.exp_feature.get() || self.exp_work.get()
    }

    #[inline]
    fn count_work(&self, n: u64) -> bool {
        let v = self.work.get().wrapping_add(n);
        self.work.set(v);
        match self.work_limit.get() {
            Some(limit) if v > limit => {
                self.exp_work.set(true);
                true
            }
            _ => false,
        }
    }

    #[inline]
    fn now(&self) -> Option<f64> {
        let t = self.clock.get().map(|f| f() - self.unbilled.get());
        if t.is_some() {
            self.last.set(t);
        }
        t
    }

    #[inline]
    fn check_now(&self) -> bool {
        let Some(t) = self.now() else { return false };
        if let Some((deadline, _, _)) = self.regen.get() {
            if t > deadline {
                self.exp_regen.set(true);
            }
        }
        if let Some((deadline, _, _)) = self.feature.get() {
            if t > deadline {
                self.exp_feature.set(true);
            }
        }
        self.latched()
    }

    #[inline]
    fn limit_cells(&self, which: Which) -> (&Cell<Option<(f64, f64, f64)>>, &Cell<bool>) {
        match which {
            Which::Regen => (&self.regen, &self.exp_regen),
            Which::Feature => (&self.feature, &self.exp_feature),
        }
    }
}

thread_local! {
    static STATE: BudgetState = const { BudgetState::new() };
}

/// Which limit ran out.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Which {
    Regen,
    Feature,
}

/// Install the monotonic clock (ms).
pub fn set_clock(f: Clock) {
    STATE.with(|s| s.clock.set(Some(f)));
}

/// The most host-clock time one [`unbilled`] call takes off the clock: what it runs beyond this counts, so wall time stays
/// close to the limits.
const MAX_UNBILLED_MS: f64 = 1_000.0;

/// Run `f` outside the budgets: its time (up to [`MAX_UNBILLED_MS`]) and work are not counted, and no limit expires or cuts its searches short while it
/// runs. For a check on a finished result, which must not turn a build that was in time into a refusal.
pub fn unbilled<T>(f: impl FnOnce() -> T) -> T {
    let (w, limit, exp_work, ev, regen, feature, exp_regen, exp_feature, started) = STATE.with(|s| {
        let w = s.work.get();
        let limit = s.work_limit.replace(None);
        let exp_work = s.exp_work.get();
        let ev = s.evals.get();
        let regen = s.regen.replace(None);
        let feature = s.feature.replace(None);
        let exp_regen = s.exp_regen.get();
        let exp_feature = s.exp_feature.get();
        let started = s.now();
        (w, limit, exp_work, ev, regen, feature, exp_regen, exp_feature, started)
    });
    let out = f();
    STATE.with(|s| {
        if let (Some(a), Some(b)) = (started, s.now()) {
            s.unbilled.set(s.unbilled.get() + (b - a).clamp(0.0, MAX_UNBILLED_MS));
        }
        s.regen.set(regen);
        s.feature.set(feature);
        s.exp_regen.set(exp_regen);
        s.exp_feature.set(exp_feature);
        s.exp_work.set(exp_work);
        s.work_limit.set(limit);
        s.work.set(w);
        s.evals.set(ev);
    });
    out
}

/// The host clock less the time spent in [`unbilled`] calls.
fn now() -> Option<f64> {
    STATE.with(BudgetState::now)
}

/// The most recent clock reading on this thread (by any limit, poll or [`mark`]), without reading the clock again: a
/// host clock may be a test's stepping clock, where every reading moves time on (and so moves the time-based progress
/// throttle), so a measurement that can reuse a reading just taken should. `None` without a clock.
pub fn last_reading() -> Option<f64> {
    STATE.with(|s| {
        s.clock.get()?;
        s.last.get()
    })
}

/// A scope restores the previous limit when dropped.
pub struct Scope {
    which: Which,
    prev: Option<(f64, f64, f64)>,
    prev_exp: bool,
}

impl Scope {
    /// Start a limit of `ms` (none, zero, negative or non-finite: no limit). Without a clock there is no limit.
    pub fn start(which: Which, ms: Option<f64>) -> Scope {
        Scope::start_spent(which, ms, 0.0)
    }

    /// [`Scope::start`] with `spent` ms of the limit already used (work done earlier that counts against it): the limit
    /// passes `ms - spent` from now, and [`report`] counts the spent time as elapsed.
    pub fn start_spent(which: Which, ms: Option<f64>, spent: f64) -> Scope {
        STATE.with(|s| {
            let (limit, exp) = s.limit_cells(which);
            let prev = limit.get();
            let prev_exp = exp.replace(false);
            let spent = if spent.is_finite() { spent.max(0.0) } else { 0.0 };
            let new = match (s.now(), ms) {
                (Some(t), Some(ms)) if ms.is_finite() && ms > 0.0 => Some((t + ms - spent, t - spent, ms)),
                _ => None,
            };
            limit.set(new);
            Scope { which, prev, prev_exp }
        })
    }
}

impl Drop for Scope {
    fn drop(&mut self) {
        STATE.with(|s| {
            let (limit, exp) = s.limit_cells(self.which);
            limit.set(self.prev);
            exp.set(self.prev_exp);
        });
    }
}

/// The whole-document limit of one regen run. The outermost run on a thread sets it (`ms`; `spent`: ms of it already used
/// by the cached prefix the run continues from, so a resumed run stops where a cold run would). A regen started inside
/// another (an inserted or mated part) keeps the limit of the one around it: a nested part can neither lift nor extend
/// the document's limit, whatever its own options say.
pub struct RegenScope {
    _inner: Option<Scope>,
}

impl RegenScope {
    pub fn start(ms: Option<f64>, spent: f64) -> RegenScope {
        let depth = STATE.with(|s| s.regen_depth.replace(s.regen_depth.get() + 1));
        RegenScope { _inner: (depth == 0).then(|| Scope::start_spent(Which::Regen, ms, spent)) }
    }
}

impl Drop for RegenScope {
    fn drop(&mut self) {
        STATE.with(|s| s.regen_depth.set(s.regen_depth.get().saturating_sub(1)));
    }
}

/// Has a limit already run out? Unlike [`expired`] this neither counts work nor reads the clock, so asking changes nothing.
pub fn ran_out() -> bool {
    STATE.with(BudgetState::latched)
}

/// Is it the work limit ([`WorkScope`]) that has run out?
pub fn work_ran_out() -> bool {
    STATE.with(|s| s.exp_work.get())
}

/// Whether a clock limit has run out, whatever became of the work limit. Counts no work; reads the clock when there is a limit.
pub fn time_ran_out() -> bool {
    STATE.with(|s| {
        let over = || s.exp_regen.get() || s.exp_feature.get();
        if !over() && (s.regen.get().is_some() || s.feature.get().is_some()) {
            s.check_now();
        }
        over()
    })
}

/// Count `n` units of work done outside a polling loop (a closest-point search: the blend builders spend most of their
/// time in those without polling). A work limit that this passes is noticed by the next [`poll`] / [`expired`].
#[inline]
pub fn tick(n: u64) {
    STATE.with(|s| {
        s.count_work(n);
    });
}

/// The work count of this thread so far: a deterministic measure of how much the polling loops have done, the same on
/// every machine and with or without a host clock (for comparing the cost of two builds, see [`WorkScope`]).
pub fn work() -> u64 {
    STATE.with(|s| s.work.get())
}

/// Count one evaluation of a curve or surface (its point or derivatives). Called by the geometry evaluators; nothing
/// polls or limits on it here.
#[inline]
pub fn count_eval() {
    STATE.with(|s| s.evals.set(s.evals.get().wrapping_add(1)));
}

/// The number of curve and surface evaluations on this thread so far. Unlike [`work`], which counts the polled loops and
/// closest-point searches, this also follows the marched intersections, where most of a slow boolean's time goes; it is
/// as deterministic (the same input does the same evaluations on every machine) and is read only by callers that want
/// a measure of effort independent of the host clock, so it changes no [`WorkScope`] or clock limit.
pub fn evals() -> u64 {
    STATE.with(|s| s.evals.get())
}

/// A deterministic limit: once `units` more of work ([`work`]) have been done inside it, [`poll`] and [`expired`] report it
/// as run out, exactly as a clock limit, until the scope ends (a nested work scope cannot outlast the one around it). The
/// limit does not depend on the host clock, so a refusal path bounded by it takes the same course on every machine.
pub struct WorkScope {
    prev: Option<u64>,
    prev_exp: bool,
}

impl WorkScope {
    pub fn start(units: u64) -> WorkScope {
        STATE.with(|s| {
            let prev = s.work_limit.get();
            let prev_exp = s.exp_work.replace(false);
            let mine = s.work.get().saturating_add(units);
            s.work_limit.set(Some(prev.map_or(mine, |p| p.min(mine))));
            WorkScope { prev, prev_exp }
        })
    }
}

impl Drop for WorkScope {
    fn drop(&mut self) {
        STATE.with(|s| {
            s.work_limit.set(self.prev);
            s.exp_work.set(self.prev_exp);
        });
    }
}

/// Has a limit run out? Reads the clock every [`STRIDE`]-th call (and always when a limit already ran out).
pub fn poll() -> bool {
    STATE.with(|s| {
        if s.latched() {
            return true;
        }
        if s.count_work(1) {
            return true;
        }
        if s.regen.get().is_none() && s.feature.get().is_none() {
            return false;
        }
        let v = s.tick.get().wrapping_add(1);
        s.tick.set(v);
        if !v.is_multiple_of(STRIDE) {
            return false;
        }
        s.check_now()
    })
}

/// Like [`poll`] but always reads the clock (for loops whose iterations are already expensive).
pub fn expired() -> bool {
    STATE.with(|s| {
        if s.latched() {
            return true;
        }
        if s.count_work(STRIDE as u64) {
            return true;
        }
        s.check_now()
    })
}

/// The host clock reading in ms, if a clock is installed (for measuring a stretch of work with [`since`]).
pub fn mark() -> Option<f64> {
    now()
}

/// Ms elapsed since a [`mark`] (0 without a clock).
pub fn since(mark: Option<f64>) -> f64 {
    match (mark, now()) {
        (Some(a), Some(b)) => (b - a).max(0.0),
        _ => 0.0,
    }
}

/// Ms left before the nearest running limit (regen or feature) passes; `None` when no limit is running (no clock, or
/// no limit set). Never negative.
pub fn remaining_ms() -> Option<f64> {
    STATE.with(|s| {
        let t = s.now()?;
        [s.regen.get(), s.feature.get()].into_iter().flatten().map(|(deadline, _, _)| (deadline - t).max(0.0)).reduce(f64::min)
    })
}

/// Which limit ran out (the regen's wins), with its limit and the time spent since its start, in ms:
/// `(which, limit, elapsed)`.
pub fn report() -> Option<(Which, f64, f64)> {
    STATE.with(|s| {
        let which = if s.exp_regen.get() {
            Which::Regen
        } else if s.exp_feature.get() {
            Which::Feature
        } else {
            return None;
        };
        let (_, start, limit) = s.limit_cells(which).0.get()?;
        Some((which, limit, (s.now().unwrap_or(start) - start).max(0.0)))
    })
}

/// One progress post of a long regen (docs/regen-progress.md): `index` of `total` features are done (features
/// resumed from a cache or suppressed count as done), `reused` came from the cache, and `id`/`name`/`type_name` are
/// the feature about to run (the last one in the final post, where `index == total`). `elapsed_ms` is the time since
/// the regen started (0 without a clock).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Progress<'a> {
    pub index: usize,
    pub total: usize,
    pub reused: usize,
    pub id: &'a str,
    pub name: &'a str,
    pub type_name: &'a str,
    pub elapsed_ms: f64,
    pub phase: &'a str,
}

/// The host's progress hook; the returned `bool` is reserved for "stop" and ignored for now.
pub type ProgressHook = fn(&Progress) -> bool;

/// Least time between two progress posts (ms), apart from the forced first and last ones.
pub const PROGRESS_EVERY_MS: f64 = 250.0;

thread_local! {
    static PROGRESS: Cell<Option<ProgressHook>> = const { Cell::new(None) };
    /// How many [`ProgressRun`]s are live on this thread: only the outermost (depth 0 at its start) reports.
    static PROGRESS_DEPTH: Cell<u32> = const { Cell::new(0) };
}

/// Install (or with `None` remove) the progress hook. Native hosts install none, so they never pay for it.
pub fn set_progress(f: Option<ProgressHook>) {
    PROGRESS.with(|c| c.set(f));
}

/// The progress reporter of one regen run. Created at the top of the run and dropped at its end; a run started
/// while another is live on the thread (a nested regen of an inserted part or a mate) stays quiet.
///
/// Posts are throttled by the kernel clock to one per [`PROGRESS_EVERY_MS`]; the first feature, the last feature and
/// the final post (`index == total`) always go out. Without a hook it does nothing; without a clock only the forced
/// posts go out.
pub struct ProgressRun {
    hook: Option<ProgressHook>,
    total: usize,
    reused: usize,
    start: Option<f64>,
    last: Option<f64>,
    posted: bool,
}

impl ProgressRun {
    pub fn start(total: usize, reused: usize) -> ProgressRun {
        let depth = PROGRESS_DEPTH.with(|d| d.replace(d.get() + 1));
        let hook = if depth == 0 { PROGRESS.with(|c| c.get()) } else { None };
        let start = if hook.is_some() { now() } else { None };
        ProgressRun { hook, total, reused, start, last: start, posted: false }
    }

    /// Feature `index` (in the whole program) is about to run; `last` marks the last feature of the run.
    pub fn feature(&mut self, index: usize, id: &str, name: &str, type_name: &str, last: bool) {
        let Some(hook) = self.hook else { return };
        let t = now();
        let due = !self.posted || last || matches!((t, self.last), (Some(t), Some(l)) if t - l >= PROGRESS_EVERY_MS);
        if due {
            self.post(hook, t, index, id, name, type_name);
        }
    }

    /// The run is over: the final post, `index == total` (`id`/`name`/`type_name`: the last feature, or empty).
    pub fn finish(&mut self, id: &str, name: &str, type_name: &str) {
        let Some(hook) = self.hook else { return };
        self.post(hook, now(), self.total, id, name, type_name);
    }

    fn post(&mut self, hook: ProgressHook, t: Option<f64>, index: usize, id: &str, name: &str, type_name: &str) {
        self.posted = true;
        if t.is_some() {
            self.last = t;
        }
        let elapsed_ms = match (self.start, t) {
            (Some(a), Some(b)) => (b - a).max(0.0),
            _ => 0.0,
        };
        let _stop = hook(&Progress { index, total: self.total, reused: self.reused, id, name, type_name, elapsed_ms, phase: "regen" });
    }
}

impl Drop for ProgressRun {
    fn drop(&mut self) {
        PROGRESS_DEPTH.with(|d| d.set(d.get().saturating_sub(1)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    thread_local! { static T: Cell<f64> = const { Cell::new(0.0) }; }
    fn fake() -> f64 {
        T.with(|t| t.get())
    }

    #[test]
    fn feature_limit_expires_and_clears() {
        set_clock(fake);
        T.with(|t| t.set(0.0));
        assert!(!expired());
        {
            let _s = Scope::start(Which::Feature, Some(100.0));
            assert!(!expired());
            T.with(|t| t.set(150.0));
            assert!(expired());
            assert!(poll());
            let (w, limit, el) = report().unwrap();
            assert_eq!((w, limit, el), (Which::Feature, 100.0, 150.0));
        }
        assert!(!expired());
        assert!(!poll());
        STATE.with(|s| s.clock.set(None));
    }

    #[test]
    fn regen_limit_survives_feature_scopes() {
        set_clock(fake);
        T.with(|t| t.set(0.0));
        let _r = Scope::start(Which::Regen, Some(1000.0));
        {
            let _f = Scope::start(Which::Feature, Some(100.0));
            T.with(|t| t.set(1500.0));
            assert!(expired());
            assert_eq!(report().unwrap().0, Which::Regen);
        }
        assert!(expired());
        STATE.with(|s| s.clock.set(None));
    }

    /// The outermost regen sets the limit, counting time already spent (a resumed cached prefix) as elapsed; a nested
    /// regen keeps the outer limit even when it asks for none or for a longer one.
    #[test]
    fn a_regen_scope_counts_spent_time_and_a_nested_one_keeps_the_outer_limit() {
        set_clock(fake);
        T.with(|t| t.set(0.0));
        {
            let _r = RegenScope::start(Some(1000.0), 900.0);
            assert_eq!(remaining_ms(), Some(100.0));
            {
                let _nested = RegenScope::start(None, 0.0);
                assert_eq!(remaining_ms(), Some(100.0));
                let _nested2 = RegenScope::start(Some(1e9), 0.0);
                assert_eq!(remaining_ms(), Some(100.0));
                T.with(|t| t.set(150.0));
                assert!(expired());
                assert_eq!(report().unwrap(), (Which::Regen, 1000.0, 1050.0));
            }
            // the nested scopes ended: the outer limit is still the one that ran out
            assert!(expired());
        }
        assert_eq!(remaining_ms(), None);
        assert!(!expired());
        // after all of them ended, a new outermost regen sets its own limit again
        {
            let _r = RegenScope::start(Some(500.0), 0.0);
            assert_eq!(remaining_ms(), Some(500.0));
        }
        STATE.with(|s| s.clock.set(None));
    }

    #[test]
    fn remaining_is_the_nearest_limit() {
        set_clock(fake);
        T.with(|t| t.set(0.0));
        assert_eq!(remaining_ms(), None);
        let _r = Scope::start(Which::Regen, Some(1000.0));
        assert_eq!(remaining_ms(), Some(1000.0));
        let _f = Scope::start(Which::Feature, Some(300.0));
        T.with(|t| t.set(100.0));
        assert_eq!(remaining_ms(), Some(200.0));
        T.with(|t| t.set(5000.0));
        assert_eq!(remaining_ms(), Some(0.0));
        STATE.with(|s| s.clock.set(None));
    }

    thread_local! { static POSTS: std::cell::RefCell<Vec<(usize, usize, usize, String, f64)>> = const { std::cell::RefCell::new(Vec::new()) }; }
    fn record(p: &Progress) -> bool {
        POSTS.with(|v| v.borrow_mut().push((p.index, p.total, p.reused, p.id.to_string(), p.elapsed_ms)));
        false
    }
    fn posts() -> Vec<(usize, usize, usize, String, f64)> {
        POSTS.with(|v| std::mem::take(&mut *v.borrow_mut()))
    }

    /// Features at 100 ms each, resumed at 2 of 10: the first feature, every 250 ms after the last post, the last
    /// feature and the final `index == total` post.
    #[test]
    fn progress_is_throttled_by_the_clock_and_forces_first_and_last() {
        set_clock(fake);
        set_progress(Some(record));
        T.with(|t| t.set(1000.0));
        {
            let mut run = ProgressRun::start(10, 2);
            for i in 2..10 {
                run.feature(i, &format!("F{i}"), "", "x", i == 9);
                T.with(|t| t.set(t.get() + 100.0));
            }
            run.finish("F9", "", "x");
        }
        let got: Vec<(usize, f64)> = posts().iter().map(|p| (p.0, p.4)).collect();
        // posts at t=0 (first), 300 (>=250 since 0), 600, 700 (last feature), 800 (final)
        assert_eq!(got, vec![(2, 0.0), (5, 300.0), (8, 600.0), (9, 700.0), (10, 800.0)]);
        set_progress(None);
        STATE.with(|s| s.clock.set(None));
    }

    #[test]
    fn progress_reports_from_the_outermost_run_only() {
        set_clock(fake);
        set_progress(Some(record));
        T.with(|t| t.set(0.0));
        {
            let mut outer = ProgressRun::start(3, 0);
            outer.feature(0, "A", "", "x", false);
            {
                // a nested regen (an inserted part) inside feature 0, even a slow one
                let mut inner = ProgressRun::start(5, 0);
                for i in 0..5 {
                    T.with(|t| t.set(t.get() + 1000.0));
                    inner.feature(i, "inner", "", "x", i == 4);
                }
                inner.finish("inner", "", "x");
            }
            outer.feature(1, "B", "", "x", false);
            outer.feature(2, "C", "", "x", true);
            outer.finish("C", "", "x");
        }
        let ids: Vec<(usize, String)> = posts().into_iter().map(|p| (p.0, p.3)).collect();
        assert_eq!(ids, vec![(0, "A".into()), (1, "B".into()), (2, "C".into()), (3, "C".into())]);
        // the depth is back to 0: the next run reports again
        {
            let mut again = ProgressRun::start(1, 1);
            again.finish("", "", "");
        }
        assert_eq!(posts(), vec![(1, 1, 1, String::new(), 0.0)]);
        set_progress(None);
        STATE.with(|s| s.clock.set(None));
    }

    #[test]
    fn progress_without_a_clock_posts_first_and_last_only() {
        STATE.with(|s| s.clock.set(None));
        set_progress(Some(record));
        {
            let mut run = ProgressRun::start(4, 0);
            for i in 0..4 {
                run.feature(i, "F", "", "x", i == 3);
            }
            run.finish("F", "", "x");
        }
        let idx: Vec<usize> = posts().into_iter().map(|p| p.0).collect();
        assert_eq!(idx, vec![0, 3, 4]);
        set_progress(None);
    }

    #[test]
    fn a_work_limit_runs_out_without_a_clock_and_clears() {
        STATE.with(|s| s.clock.set(None));
        {
            let _w = WorkScope::start(40);
            for _ in 0..40 {
                assert!(!poll());
            }
            assert!(poll());
            assert!(expired());
            {
                // a nested scope cannot extend the one around it, and ends with its own state
                let _inner = WorkScope::start(1_000);
                assert!(poll());
            }
            assert!(expired());
        }
        assert!(!expired());
        assert!(!poll());
        let w = work();
        expired();
        assert_eq!(work(), w + STRIDE as u64);
    }

    #[test]
    fn no_clock_no_limit() {
        STATE.with(|s| s.clock.set(None));
        let _s = Scope::start(Which::Feature, Some(1.0));
        assert!(!expired());
        assert!(!poll());
    }
}

#[cfg(test)]
mod unbilled_tests {
    use super::*;

    /// Work done in an unbilled call counts against no limit and no tally.
    #[test]
    fn unbilled_work_is_not_counted() {
        let _limit = WorkScope::start(100);
        let (w, ev) = (work(), evals());
        unbilled(|| {
            (0..1000).for_each(|_| assert!(!expired()));
            count_eval();
        });
        assert_eq!((work(), evals()), (w, ev));
        assert!(!ran_out());
    }
}
