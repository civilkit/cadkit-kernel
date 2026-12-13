//! Memory of a many-part assembly (synthetic): `N` `insertPart` features of `D` distinct small parts, regenerated through
//! the full server path. A counting allocator gives the peak and the retained live bytes; on Linux the process peak RSS
//! (`VmHWM`) is printed too.
//!
//! Bench (runs only with `CK_ASM_N` set): `CK_ASM_N=3472 CK_ASM_D=600 cargo test --profile fast -p ck-wasm --test assembly_memory -- --nocapture`
//! runs each mode in its own process (so caches of one mode do not count against another) and prints one line per mode.
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

struct Counting;
static CUR: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);
static ALLOCS: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let p = unsafe { System.alloc(l) };
        if !p.is_null() {
            let c = CUR.fetch_add(l.size(), Relaxed) + l.size();
            PEAK.fetch_max(c, Relaxed);
            ALLOCS.fetch_add(1, Relaxed);
        }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        unsafe { System.dealloc(p, l) };
        CUR.fetch_sub(l.size(), Relaxed);
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        let q = unsafe { System.realloc(p, l, n) };
        if !q.is_null() {
            if n >= l.size() {
                let c = CUR.fetch_add(n - l.size(), Relaxed) + (n - l.size());
                PEAK.fetch_max(c, Relaxed);
            } else {
                CUR.fetch_sub(l.size() - n, Relaxed);
            }
        }
        q
    }
}

#[global_allocator]
static A: Counting = Counting;

fn mb(b: usize) -> f64 {
    b as f64 / (1 << 20) as f64
}

fn vm_hwm() -> String {
    std::fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| s.lines().find(|l| l.starts_with("VmHWM")).map(|l| l.split_whitespace().nth(1).unwrap_or("?").to_string()))
        .map_or("n/a".into(), |kb| format!("{:.0} MB", kb.parse::<f64>().unwrap_or(0.0) / 1024.0))
}

/// A small part, variant `v`: a plate with a round boss and a through hole (planar and cylindrical faces).
fn part(v: usize) -> String {
    let w = 20.0 + (v % 37) as f64 * 0.5;
    let h = 10.0 + (v / 37) as f64 * 0.25;
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
 {{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"a","x":0,"y":0}},{{"id":"b","x":{w},"y":0}},{{"id":"c","x":{w},"y":{w}}},{{"id":"d","x":0,"y":{w}}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}}],"constraints":[]}},
 {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}},
 {{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"o","x":{c},"y":{c}}}],"entities":[{{"type":"circle","id":"e1","c":"o","r":5}}],"constraints":[]}},
 {{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":{hb}}},
 {{"type":"sketch","id":"F5","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"o","x":{c},"y":{c}}}],"entities":[{{"type":"circle","id":"e1","c":"o","r":2}}],"constraints":[]}},
 {{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"throughBoth"}}]}}"#,
        c = w / 2.0,
        hb = h + 6.0,
    )
}

/// `n` inserts of `d` distinct parts on a grid with room between them (no two touch).
fn assembly(n: usize, d: usize) -> String {
    let parts: Vec<String> = (0..d).map(part).collect();
    let side = (n as f64).sqrt().ceil() as usize;
    let feats: Vec<String> = (0..n)
        .map(|i| {
            let (x, y) = ((i % side) as f64 * 60.0, (i / side) as f64 * 60.0);
            let fixed = if i == 0 { r#","fixed":true"# } else { "" };
            format!(r#"{{"type":"insertPart","id":"F{}","name":"P{}","part":{},"dx":{x},"dy":{y}{fixed}}}"#, i + 1, i + 1, parts[i % d])
        })
        .collect();
    format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","))
}

struct Run {
    secs: f64,
    peak: usize,
    retained: usize,
    allocs: usize,
    errors: usize,
    stats: String,
}

fn run(n: usize, d: usize, opts: &str) -> Run {
    ck_wasm::engine::install();
    let doc = assembly(n, d);
    let base = CUR.load(Relaxed);
    PEAK.store(base, Relaxed);
    let a0 = ALLOCS.load(Relaxed);
    let t = std::time::Instant::now();
    let r = ck_server::handle(format!(r#"{{"id":1,"msg":{{"type":"regen","tag":"asm","part":{doc},"opts":{{"cacheStats":true{opts}}}}}}}"#).as_bytes());
    let secs = t.elapsed().as_secs_f64();
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    let j = ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap();
    let res = j.get("result").unwrap_or(&j);
    let errors = res.get_arr("errors").map_or(0, |e| e.len());
    let stats = res.get("cacheStats").map_or(String::new(), |s| {
        let g = |k: &str| s.get_f64(k).unwrap_or(-1.0);
        format!(
            "entries {} est {:.0} MB stored {} evicted {} skipped {} tess {:.0} MB view {:.0} MB",
            g("entries"),
            mb(g("bytes") as usize),
            g("stored"),
            g("evicted"),
            g("skipped"),
            mb(g("tessBytes") as usize),
            mb(g("viewBytes") as usize)
        )
    });
    let stats = format!("{stats} reply {:.0} MB", mb(r.len()));
    drop(r);
    let peak = PEAK.load(Relaxed) - base;
    let retained = CUR.load(Relaxed).saturating_sub(base);
    Run { secs, peak, retained, allocs: ALLOCS.load(Relaxed) - a0, errors, stats }
}

fn report(label: &str, n: usize, d: usize, r: &Run) {
    println!(
        "{label:10} n {n} d {d}: {:6.1}s peak {:8.1} MB retained {:8.1} MB allocs {:>10} VmHWM {} errors {} | {}",
        r.secs,
        mb(r.peak),
        mb(r.retained),
        r.allocs,
        vm_hwm(),
        r.errors,
        r.stats
    );
}

/// `cap16`: a cache cap below the size of the assembly's state (16 MB; the display caches scale with it), the regime of a
/// real assembly whose body alone is larger than the default cap.
const MODES: [(&str, &str); 4] =
    [("default", ""), ("cap16", r#","cacheCap":16777216"#), ("noStore", r#","cacheCap":0"#), ("noView", r#","noView":true"#)];

/// One mode in this process (`CK_ASM_MODE`), or every mode, each in a child process.
#[test]
fn assembly_memory_bench() {
    // a bench, not a check: runs only when asked (the box runner has no `--ignored`)
    if std::env::var("CK_ASM_N").is_err() {
        return;
    }
    let n: usize = std::env::var("CK_ASM_N").ok().and_then(|v| v.parse().ok()).unwrap_or(1000);
    let d: usize = std::env::var("CK_ASM_D").ok().and_then(|v| v.parse().ok()).unwrap_or(200);
    if let Ok(m) = std::env::var("CK_ASM_MODE") {
        let (label, opts) = MODES.iter().find(|x| x.0 == m).copied().unwrap_or((Box::leak(m.clone().into_boxed_str()), ""));
        let r = std::thread::Builder::new().stack_size(256 << 20).spawn(move || run(n, d, opts)).unwrap().join().unwrap();
        report(label, n, d, &r);
        return;
    }
    let exe = std::env::current_exe().unwrap();
    let only = std::env::var("CK_ASM_MODES").unwrap_or_default();
    for (m, _) in MODES.iter().filter(|(m, _)| only.is_empty() || only.split(',').any(|o| o == *m)) {
        let out = std::process::Command::new(&exe)
            .args(["--exact", "assembly_memory_bench", "--nocapture", "--test-threads", "1"])
            .env("CK_ASM_MODE", m)
            .output()
            .unwrap();
        let s = String::from_utf8_lossy(&out.stdout);
        for l in s.lines().filter(|l| l.contains(" n ")) {
            println!("{l}");
        }
        if !out.status.success() {
            println!("{m}: child failed: {}", String::from_utf8_lossy(&out.stderr).lines().last().unwrap_or(""));
        }
    }
}

/// Regular tier, seconds: an assembly whose state is larger than the cache caps (`cacheCap: 4096`; the display caches
/// scale with it). Such a state or view snapshot would be dropped as soon as it is stored, so the caches must not copy
/// it, nor hold an earlier copy: the peak and the retained memory stay those of a run with the caches off. Both with
/// `noView` (the peak is then set while the features run: regen states) and with the view (snapshot copies).
#[test]
fn a_state_larger_than_the_cap_is_not_copied() {
    let (n, d) = (200, 8);
    let go = |opts: &'static str| std::thread::Builder::new().stack_size(256 << 20).spawn(move || run(n, d, opts)).unwrap().join().unwrap();
    for (label, off, tiny) in [
        ("states", r#","noView":true,"cacheCap":0"#, r#","noView":true,"cacheCap":4096"#),
        ("view", r#","cacheCap":0"#, r#","cacheCap":4096"#),
    ] {
        let (off, tiny) = (go(off), go(tiny));
        report(&format!("{label} off"), n, d, &off);
        report(&format!("{label} 4096"), n, d, &tiny);
        assert_eq!((off.errors, tiny.errors), (0, 0));
        assert!(tiny.stats.contains("entries 0 "), "{}", tiny.stats);
        let near = |a: usize, b: usize| a as f64 <= b as f64 * 1.05 + (1 << 19) as f64;
        assert!(
            near(tiny.peak, off.peak),
            "{label}: peak with a cap below one state {:.1} MB, caches off {:.1} MB: something is copied only to be dropped",
            mb(tiny.peak),
            mb(off.peak)
        );
        assert!(
            near(tiny.retained, off.retained),
            "{label}: retained with a cap below one state {:.1} MB, caches off {:.1} MB: something above the cap is kept",
            mb(tiny.retained),
            mb(off.retained)
        );
    }
}
