//! Wall seconds of each phase of the app's part-file open, printed as each phase ends (so a run that is killed still
//! shows how far it got): read (`import_sldprt`), sort (solids / surface bodies), tessellate, volume, history
//! (`rebuild_history`), STEP write, STEP read with heal. `SKIP=history,step` leaves phases out (`sort` too, with
//! `tess,volume,step`: they measure the sorted solid). On Linux `PROF=FILE`
//! samples the call stack every 10 ms of CPU time (SIGPROF, no perf needed) into FILE (raw addresses) and FILE.maps,
//! for `tools/prof_report.py`; build with `CARGO_PROFILE_RELEASE_DEBUG=line-tables-only` to get line numbers.
//!
//!     cargo run --release -p ck-swedit --example open_phases -- <file>
use std::io::Write;
use std::time::Instant;

#[cfg(target_os = "linux")]
mod prof {
    use std::ffi::c_void;
    use std::sync::atomic::{AtomicI32, Ordering};
    static FD: AtomicI32 = AtomicI32::new(-1);
    extern "C" {
        fn backtrace(buf: *mut *mut c_void, size: i32) -> i32;
        fn write(fd: i32, buf: *const u8, n: usize) -> isize;
        fn setitimer(which: i32, new: *const [i64; 4], old: *mut [i64; 4]) -> i32;
        fn signal(sig: i32, h: extern "C" fn(i32)) -> usize;
    }
    // only async-signal-safe work: unwind into a stack buffer and write it out
    extern "C" fn on_prof(_: i32) {
        let fd = FD.load(Ordering::Relaxed);
        if fd < 0 {
            return;
        }
        let mut buf = [std::ptr::null_mut(); 96];
        let n = unsafe { backtrace(buf.as_mut_ptr(), 96) }.max(0) as usize;
        let mut rec = [0u64; 97];
        rec[0] = n as u64;
        for i in 0..n {
            rec[i + 1] = buf[i] as u64;
        }
        unsafe { write(fd, rec.as_ptr() as *const u8, (n + 1) * 8) };
    }
    pub fn start(path: &str) {
        use std::os::fd::IntoRawFd;
        let fd = std::fs::File::create(path).unwrap().into_raw_fd();
        let mut b = [std::ptr::null_mut(); 4];
        unsafe { backtrace(b.as_mut_ptr(), 4) }; // loads the unwinder before the first signal
        std::fs::copy("/proc/self/maps", format!("{path}.maps")).unwrap();
        FD.store(fd, Ordering::Relaxed);
        unsafe {
            signal(27, on_prof); // SIGPROF
            setitimer(2, &[0, 10_000, 0, 10_000], std::ptr::null_mut()); // ITIMER_PROF, 10 ms
        }
    }
}

fn main() {
    #[cfg(target_os = "linux")]
    if let Ok(p) = std::env::var("PROF") {
        prof::start(&p);
    }
    let skip = std::env::var("SKIP").unwrap_or_default();
    let on = |p: &str| !skip.split(',').any(|s| s == p);
    for a in std::env::args().skip(1) {
        let bytes = std::fs::read(&a).unwrap();
        let all = Instant::now();
        let say = |phase: &str, t: Instant, extra: String| {
            println!("{phase:>10} {:9.2}s  {extra}", t.elapsed().as_secs_f64());
            std::io::stdout().flush().ok();
        };
        let t = Instant::now();
        let imp = match ck_sldprt::import_sldprt(&bytes) {
            Ok(i) => i,
            Err(e) => {
                println!("ERR {} {}", e.code, e.message);
                continue;
            }
        };
        say("read", t, format!("faces {} parts {} solids {}", imp.body.num_faces(), imp.parts.len(), imp.solids));
        let t = Instant::now();
        let s = if on("sort") { ck_model::features::import_body::sort_sldprt_named(imp.body.clone(), &imp.parts, &imp.part_names, "import", None) } else { ck_model::features::import_body::Sorted { solid: Default::default(), surfaces: vec![], parts: vec![], note: None } };
        say("sort", t, format!("solid faces {} surfaces {}", s.solid.num_faces(), s.surfaces.len()));
        if on("tess") {
            let t = Instant::now();
            let m = ck_tess::mesh::tessellate(&s.solid);
            for (_, sb) in &s.surfaces {
                let _ = ck_tess::mesh::tessellate(sb);
            }
            say("tess", t, format!("tris {}", m.mesh.tri_face.len()));
        }
        if on("volume") {
            let t = Instant::now();
            let v = ck_topo::mass::mass_props(&s.solid).volume;
            say("volume", t, format!("{v:.6}"));
        }
        if on("history") {
            let t = Instant::now();
            let tg = ck_swedit::Tagged::from_import(&imp);
            let out = ck_swedit::rebuild_history(&tg);
            say("history", t, format!("steps {} prefix {} features {} fallback {:?}", out.steps.len(), out.prefix, out.features.len(), out.fallback));
            // DUMP=FILE: the whole outcome as text, to compare two builds' readings
            if let Ok(d) = std::env::var("DUMP") {
                let mut s = String::new();
                for f in &out.features {
                    s += &format!("feature {f}\n");
                }
                for st in &out.steps {
                    s += &format!("step {st:?}\n");
                }
                for c in &out.checks {
                    s += &format!("check {c:?}\n");
                }
                let body = out.body.as_ref().map(|b| (b.num_faces(), ck_topo::mass::mass_props(b).volume.to_bits()));
                s += &format!("body {body:?}\nerrors {:?}\nfallback {:?}\nnotes {:?}\nprefix {}\nverify {:?}\n", out.errors, out.fallback, out.notes, out.prefix, out.verify.as_ref().map(|v| (v.vol_orig.to_bits(), v.vol_new.to_bits(), v.sym_diff.map(f64::to_bits), v.rel.to_bits(), v.bbox_dev.to_bits(), v.area_rel.to_bits(), v.exact, v.close)));
                std::fs::write(d, s).unwrap();
            }
        }
        if on("step") {
            let t = Instant::now();
            let step = ck_io::step::write::write_step(&s.solid, "part", &ck_io::step::write::StepOpts { unix_ms: 0.0 });
            say("stepWrite", t, format!("{} bytes", step.len()));
            let t = Instant::now();
            let back = ck_model::features::import_step::read_parts("F1", &step, true).map(|r| (r.sorted.solid.num_faces(), ck_topo::mass::mass_props(&r.sorted.solid).volume));
            say("stepRead", t, format!("{:?}", back.ok()));
        }
        say("total", all, String::new());
    }
}
