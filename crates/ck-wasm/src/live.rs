//! The `live*` requests: samples of a drag built by the ordinary regen, frames between them by `ck-live` (docs/live-path.md).

use crate::engine::{base64_decode, Exec, TraceSink};
use crate::regen_cache;
use ck_json::{Json, Obj};
use ck_live::{path::FrameMesh, Kind, Path, Take};
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_server::session::Cx;
use ck_topo::body::Body;
use std::cell::RefCell;
use std::rc::Rc;

/// Bytes all paths together may hold; the ones used longest ago are dropped first.
pub const CAP: usize = 256 << 20;

#[derive(Default)]
struct Paths {
    /// Oldest use first.
    list: Vec<(String, Path)>,
    /// Blocks that are being taken a piece at a time: path, block size.
    taking: Vec<(String, usize, Take)>,
}

/// Most blocks being taken at once.
const TAKING: usize = 32;

impl Paths {
    fn touch(&mut self, id: &str) -> Option<&mut Path> {
        let i = self.list.iter().position(|p| p.0 == id)?;
        let p = self.list.remove(i);
        self.list.push(p);
        self.list.last_mut().map(|p| &mut p.1)
    }
    fn open(&mut self, id: &str) -> &mut Path {
        if self.touch(id).is_none() {
            self.list.push((id.to_string(), Path::default()));
        }
        &mut self.list.last_mut().unwrap().1
    }
    /// Drop old paths past the cap; true when the path in use is itself too large and went too.
    fn trim(&mut self) -> bool {
        let mut sizes: Vec<usize> = self.list.iter().map(|p| p.1.bytes()).collect();
        while sizes.iter().sum::<usize>() > CAP && !sizes.is_empty() {
            self.list.remove(0);
            sizes.remove(0);
        }
        sizes.is_empty()
    }
}

thread_local! {
    static PATHS: RefCell<Paths> = RefCell::new(Paths::default());
}

pub fn live_hook(ty: &str, cx: &mut Cx) -> Result<Json, String> {
    let id = cx.msg.get_str("path").ok_or("path must be a string")?.to_string();
    let num = |k: &str| cx.msg.get_f64(k).filter(|x| x.is_finite()).ok_or_else(|| format!("{k} must be a number"));
    match ty {
        "liveSample" => sample(&id, num("s")?, cx),
        "liveExport" => {
            let s = num("s")?;
            let mold = cx.msg.get_bool("mold") == Some(true);
            let block = PATHS.with(|p| p.borrow_mut().touch(&id).and_then(|p| p.export(s, mold)));
            match block {
                Some(b) => Ok(Obj::new().put("ok", true).put("bytes", b.len() as f64).put("block", cx.bufs.u8(&b)).build()),
                None => Ok(Obj::new().put("ok", false).put("error", "noSample").build()),
            }
        }
        "liveImport" => import(&id, cx),
        "liveFrame" => frame(&id, num("s")?, cx),
        "liveNeed" => {
            let (lo, hi, s) = (num("lo")?, num("hi")?, num("s")?);
            let late = late(cx);
            let (need, done, change) = PATHS
                .with(|p| p.borrow_mut().touch(&id).map(|p| { let (n, d) = p.need_within(lo, hi, s, &late); (n, d, if d { p.next_changes(lo, hi, s) } else { [None; 2] }) }))
                .unwrap_or_else(|| (Path::default().need(lo, hi, s), true, [None; 2]));
            let change = change.into_iter().zip(["down", "up"]).filter_map(|(c, side)| c.map(|c| Obj::new().put("s", c.at).put("side", side).put("kind", c.kind).put("margin", c.margin((hi - lo).abs())).build()));
            Ok(Obj::new().put("need", Json::Arr(need.into_iter().map(Json::Num).collect())).put("done", done).put("change", Json::Arr(change.collect())).build())
        }
        "liveClose" => {
            let had = PATHS.with(|p| {
                let mut p = p.borrow_mut();
                let n = p.list.len();
                p.list.retain(|x| x.0 != id);
                p.taking.retain(|x| x.0 != id);
                n != p.list.len()
            });
            Ok(Obj::new().put("ok", true).put("closed", had).build())
        }
        _ => Err(format!("unknown live request {ty}")),
    }
}

/// Whether the time a request may take (`budgetMs`) is over; never without one.
fn late(cx: &Cx) -> impl Fn() -> bool {
    let t0 = ck_server::clock::now();
    let budget = cx.msg.get_f64("budgetMs").filter(|x| *x >= 0.0);
    move || budget.map_or(false, |b| ck_server::clock::now() - t0 >= b)
}

/// Take a block. With `budgetMs` it is done in pieces: `done: false` until the sample is in; the same request without `data`
/// goes on with it. Frames use the samples there were in the meantime.
fn import(id: &str, cx: &mut Cx) -> Result<Json, String> {
    let t0 = ck_server::clock::now();
    let late = late(cx);
    let at = cx.msg.get_f64("s").filter(|x| x.is_finite());
    let whole = cx.msg.get_f64("budgetMs").is_none();
    PATHS.with(|p| {
        let mut p = p.borrow_mut();
        let data = match (crate::attached(), cx.msg.get_str("data")) {
            (_, Some(d)) => Some(base64_decode(d, "live block")?),
            (z, None) => z,
        };
        let (n, mut take) = match data {
            Some(data) => {
                let mut t = Take::from_block(&data)?;
                t.s = at.unwrap_or(t.s);
                p.taking.retain(|x| x.0 != id || x.2.s != t.s);
                (data.len(), t)
            }
            None => {
                let i = p.taking.iter().position(|x| x.0 == id && at.map_or(true, |s| x.2.s == s)).ok_or("no block: neither data (base64) nor attached bytes")?;
                let x = p.taking.remove(i);
                (x.1, x.2)
            }
        };
        let path = p.open(id);
        let groups = path.groups.len();
        let topo = take.topo();
        let done = match if whole { take.finish(path).map(|_| true) } else { take.go_on(path, &late) } {
            Ok(d) => d,
            Err(e) if e == ck_live::take::NO_MOLD => return Ok(Obj::new().put("ok", false).put("done", true).put("error", e.as_str()).build()),
            Err(e) => return Err(e),
        };
        if !done {
            if p.taking.len() >= TAKING {
                return Err("too many blocks at once".into());
            }
            p.taking.push((id.to_string(), n, take));
            return Ok(Obj::new().put("ok", true).put("done", false).put("ms", ck_server::clock::now() - t0).build());
        }
        let fresh = path.groups.len() > groups;
        if p.trim() {
            return Ok(Obj::new().put("ok", false).put("error", "tooLarge").build());
        }
        Ok(taken(&take.errors, topo, n, t0).put("done", true).put("fresh", fresh).build())
    })
}

fn hex(t: u64) -> String {
    format!("{t:016x}")
}

/// The ordinary regen of `part` (its cache used and filled), without the view.
fn build(part_json: &Json, cx: &mut Cx) -> Result<(Option<Body>, Vec<regen::RegenError>, usize), String> {
    let part = Part::from_json(part_json)?;
    let opts = RegenOpts::from_json(cx.msg.get("opts"));
    let n = regen::run_len(&part, &opts);
    let mut ex = Exec { brep: Brep::new(), sink: TraceSink::new(&mut *cx.trace), auto_heal: None };
    let mut run_opts = opts.clone();
    let (mut resume, mut rec) = (None, None);
    if n > 0 {
        let ko = regen_cache::KeyOpts { sketch_status: opts.sketch_status, solve_sketches: opts.solve_sketches, auto_heal: None, fold: (opts.fold_fraction, opts.fold_union), no_effect_ok: opts.no_effect_ok };
        let keys = regen_cache::chain_keys(part_json, &ko, n);
        let (feature_ms, regen_ms) = opts.effective_limits();
        let mut times = (0.0, 0.0);
        let mut chained = None;
        if let Some(mut h) = regen_cache::with(|c| c.lookup_within(&keys, regen_cache::Limits { feature_ms, regen_ms })) {
            times = (h.cum_ms, h.max_ms);
            run_opts.spent_ms = h.cum_ms;
            regen_cache::refresh_cosmetic(&mut h.result, &part.features);
            ex.brep.load(&h.snap);
            chained = Some((h.result.clone(), h.snap));
            resume = Some(regen::Resume { next: h.next, result: h.result, axes: h.axes });
        }
        rec = Some(regen_cache::Recorder::new(keys, chained).resumed_times(times.0, times.1));
    }
    let ck = rec.as_mut().map(|r| r as &mut dyn regen::Checkpoint);
    let mut r = regen::regen_from(&part, &run_opts, &mut ex, resume, ck);
    r.assembly = ex.brep.finalize_assembly(false);
    Ok((ex.brep.body, r.errors, ex.brep.surfs.len()))
}

fn sample(id: &str, s: f64, cx: &mut Cx) -> Result<Json, String> {
    let t0 = ck_server::clock::now();
    let part = cx.msg.get("part").ok_or("no part")?;
    let (body, errors, sheets) = build(part, cx)?;
    let mut sig = String::new();
    for e in &errors {
        sig.push_str(&format!("{}:{};", e.feature, e.error.code));
    }
    if sheets > 0 {
        sig.push_str("sheets;");
    }
    let Some(body) = body else {
        return Ok(Obj::new().put("ok", false).put("error", "noBody").put("errors", errors.len() as f64).put("ms", ck_server::clock::now() - t0).build());
    };
    let bytes = body.est_bytes();
    // (measured where it is built: frames go by these numbers)
    let mass = Some({ let m = ck_topo::mass::mass_props(&body); (m.volume, m.area) });
    let like = cx.msg.get_str("like").map(|x| x.to_string());
    let (topo, dropped) = PATHS.with(|p| {
        let mut p = p.borrow_mut();
        // (written in the arenas another path has for this structure, so that who gave those reads it at once)
        let mold = like.and_then(|l| p.touch(&l).cloned());
        let t = match mold {
            Some(l) => p.open(id).add_like(&l, s, Rc::new(body), &sig, mass),
            None => p.open(id).add_measured(s, Rc::new(body), &sig, mass),
        };
        (t, p.trim())
    });
    if dropped {
        return Ok(Obj::new().put("ok", false).put("error", "tooLarge").build());
    }
    Ok(taken(&sig, topo, bytes, t0).build())
}

fn taken(sig: &str, topo: u64, bytes: usize, t0: f64) -> Obj {
    let errors = Json::Arr(sig.split(';').filter(|x| !x.is_empty()).map(|x| Json::Str(x.to_string())).collect());
    Obj::new().put("ok", true).put("errors", errors).put("topo", hex(topo)).put("ms", ck_server::clock::now() - t0).put("bytes", bytes as f64)
}

fn frame(id: &str, s: f64, cx: &mut Cx) -> Result<Json, String> {
    let mesh = cx.msg.get_bool("mesh") != Some(false);
    let props = cx.msg.get_bool("props") == Some(true);
    let since = cx.msg.get_f64("since").filter(|x| *x >= 0.0).map(|x| x as u64);
    let face = cx.msg.get_str("face").map(|x| x.to_string());
    let (late, budget) = (late(cx), cx.msg.get_f64("budgetMs").is_some());
    PATHS.with(|p| {
        let mut p = p.borrow_mut();
        let Some(path) = p.touch(id) else {
            return Ok(Obj::new().put("kind", "none").put("proven", false).put("err", Json::Null).put("why", "no sample").build());
        };
        // with a budget the picture does not wait for the integrals; asked without one, a face at least is done in every call
        let mut first = !(mesh && budget);
        let measured = !props || path.measure(s, &mut || std::mem::take(&mut first) || !(mesh && budget) && !late());
        let f = path.frame(s, mesh, since, props && measured);
        let mut o = Obj::new()
            .put("kind", match f.kind {
                Kind::Exact => "exact",
                Kind::Replay => "replay",
                Kind::None => "none",
            })
            .put("proven", f.proven)
            .put("err", if f.err.is_finite() { Json::Num(f.err) } else { Json::Null })
            .put("why", f.why.map_or(Json::Null, |w| Json::Str(w.into())))
            .put("topo", hex(f.topo))
            .put("frame", f.no as f64);
        if props && measured {
            o = o.put("volume", f.volume).put("area", f.area);
        }
        if !measured {
            o = o.put("propsDone", false);
            // (what the samples say meanwhile, with how far off it may be)
            if let Some((v, a, off)) = path.course(s) {
                o = o.put("course", Obj::new().put("volume", v).put("area", a).put("off", off).build());
            }
        }
        if let (Some(id), Some(b)) = (&face, &f.body) {
            o = o.put("plane", plane(b, id));
        }
        if let Some(m) = &f.mesh {
            o = o.put("full", m.full).put("changedFaces", Json::Arr(m.faces.iter().map(|&i| Json::Num(i as f64)).collect()));
            if m.full {
                if let Some(b) = &f.body {
                    o = o.put("faces", b.faces_json()).put("faceBody", Json::Arr(ck_topo::mass::face_bodies(b).into_iter().map(|i| Json::Num(i as f64)).collect()));
                }
                let g = &path.groups[f.group];
                let names = |v: &[String]| Json::Arr(v.iter().map(|x| Json::Str(x.clone())).collect());
                o = o.put("edges", Json::Arr(g.skin.edges.iter().map(|e| Obj::new().put("key", e.key.as_str()).put("faces", names(&e.faces)).build()).collect()));
            }
            o = o.put("mesh", mesh_json(m, cx));
        }
        Ok(o.build())
    })
}

/// A point and the outward normal of a flat face.
fn plane(b: &Body, id: &str) -> Json {
    let Some(f) = b.find_face(id) else { return Json::Null };
    let ck_geom::surface::Surface::Plane { frame } = &b.face(f).surface else { return Json::Null };
    let v = |p: ck_geom::Vec3| Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)]);
    Obj::new().put("o", v(frame.o)).put("n", v(b.planar_normal(f))).build()
}

fn mesh_json(m: &FrameMesh, cx: &mut Cx) -> Json {
    Obj::new()
        .put("positions", cx.bufs.f32(&m.positions))
        .put("normals", cx.bufs.f32(&m.normals))
        .put("mids", cx.bufs.f32(&m.mids))
        .put("triFace", cx.bufs.i32(&m.tri_face))
        .put("silhouette", cx.bufs.f32(&m.silhouette))
        .put("triCounts", cx.bufs.u32(&m.tris))
        .put("silCounts", cx.bufs.u32(&m.sils))
        .put("edges", cx.bufs.u32(&m.edges))
        .put("edgeCounts", cx.bufs.u32(&m.edge_pts))
        .put("edgePts", cx.bufs.f32(&m.edge_xyz))
        .build()
}
