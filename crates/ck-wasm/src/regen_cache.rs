//! Incremental regen: a bounded cache of the complete regen state after each
//! feature, keyed by a hash of the document prefix. See docs/regen-cache.md.
//!
//! Correctness rule: an entry is only ever found through a key that covers
//! everything the state after feature `i` depends on (document-level
//! settings, the full JSON of features `0..=i`, regen options that change
//! results, kernel version). A hit restores that state and the regen
//! continues with the first feature that differs, so the result is
//! byte-identical to a cold regen.

use ck_json::Json;
use ck_model::features::BrepSnap;
use ck_model::regen::{Checkpoint, FeatureExec, RegenResult, RegenState};
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

/// Bump when the meaning of a cached state changes without the version.
const FORMAT: u32 = 1;

/// Default cap of estimated cached state, bytes. The large sample part (50
/// features, ~2.8 MB estimated per distinct body state) needs ~60 MB for a
/// full chain; 256 MB keeps a few documents' worth of history while the
/// wasm linear memory stays far below the 4 GB limit (docs/regen-cache.md).
pub const DEFAULT_CAP: usize = 256 << 20;

pub type Key = [u8; 32];

use ck_text::sha256;

// -------------------------------------------------------------------- keys

/// What decides whether a cached state may be reused, besides the features.
pub struct KeyOpts {
    pub sketch_status: bool,
    pub solve_sketches: bool,
    pub auto_heal: Option<f64>,
    /// `opts.foldFraction` and `opts.foldUnion` (printed-hinge sheets fold to them); in the key only when given.
    pub fold: (Option<f64>, bool),
    /// `opts.noEffectOk` (a cut that provably misses keeps the body as a success); in the key only when set.
    pub no_effect_ok: bool,
}

/// Fingerprints (`name=<sha256 | missing>[^pin]`) of the fonts used by `text` entities anywhere in `j`.
fn text_fonts(j: &Json, out: &mut Vec<String>) {
    match j {
        Json::Obj(m) => {
            if j.get_str("type") == Some("text") {
                let name = j.get_str("font").unwrap_or("gauge");
                out.push(ck_text::font_fingerprint(name, j.get_str("fontHash")));
            }
            for (_, v) in m {
                text_fonts(v, out);
            }
        }
        Json::Arr(a) => a.iter().for_each(|v| text_fonts(v, out)),
        _ => {}
    }
}

/// Feature keys that no regen code path reads: they only label a feature in the tree (docs/regen-cache.md,
/// "Cosmetic fields"). They are left out of the hash of a feature, so editing one (grouping into a folder, a rename,
/// hiding a plane) keeps every key and the cached states valid. The only place they reach a reply is the echo of a
/// sketch / sketch3d feature, which [`refresh_cosmetic`] rewrites from the current document on every hit.
pub const COSMETIC_KEYS: [&str; 6] = ["group", "name", "autoName", "visible", "userHidden", "color"];

fn is_cosmetic(k: &str) -> bool {
    COSMETIC_KEYS.contains(&k)
}

/// The feature as hashed: the object without its cosmetic keys (the same bytes as before when it has none).
fn hashed_form(f: &Json) -> String {
    match f {
        Json::Obj(m) if m.iter().any(|(k, _)| is_cosmetic(k)) => {
            ck_json::to_string(&Json::Obj(m.iter().filter(|(k, _)| !is_cosmetic(k)).cloned().collect()))
        }
        _ => ck_json::to_string(f),
    }
}

/// `stored` is a cached echo of a feature (its object as received, normalised by appending missing arrays); `current`
/// is the same feature in the document now, equal in every non-cosmetic key. The echo of the current document:
/// the keys of `current` in its order (cosmetic ones from `current`, the rest from `stored`), then whatever the
/// normalisation appended. `None` when `stored` already is that.
fn refresh_echo(stored: &Json, current: &Json) -> Option<Json> {
    let (Json::Obj(sm), Json::Obj(cm)) = (stored, current) else { return None };
    let mut out: Vec<(String, Json)> = Vec::with_capacity(sm.len() + 1);
    for (k, v) in cm {
        if is_cosmetic(k) {
            out.push((k.clone(), v.clone()));
        } else if let Some(sv) = stored.get(k) {
            out.push((k.clone(), sv.clone()));
        }
    }
    for (k, v) in sm {
        if !is_cosmetic(k) && !cm.iter().any(|(ck, _)| ck == k) {
            out.push((k.clone(), v.clone()));
        }
    }
    let same = out.len() == sm.len() && out.iter().zip(sm).all(|(a, b)| a.0 == b.0 && a.1 == b.1);
    if same {
        None
    } else {
        Some(Json::Obj(out))
    }
}

/// A restored state echoes the cosmetic keys of the document that built it (inside the `sketch` of every sketch and
/// sketch3d entry). Make the echoes those of `feats`, so a hit replies exactly as a cold run of this document.
pub fn refresh_cosmetic(r: &mut RegenResult, feats: &[ck_model::Feature]) {
    let cur = |id: &str| feats.iter().rev().find(|f| f.id == id).map(|f| &f.raw);
    for s in r.sketches.iter_mut() {
        if let Some(c) = cur(&s.id) {
            if let Some(j) = refresh_echo(&s.sketch.raw, c) {
                s.sketch.set_cosmetic_raw(j);
            }
        }
    }
    for (id, j) in r.sketches3.iter_mut() {
        if let Some(n) = cur(id).and_then(|c| refresh_echo(j, c)) {
            *j = n;
        }
    }
}

/// `keys[i]` = key of the state after `features[..i]` (`keys[0]` is the
/// document key; `keys.len() == n + 1`). Each key chains the previous one
/// with the full JSON of one more feature, so equal keys mean equal
/// documents up to that feature (SHA-256, collisions are not a concern).
/// One state depends on a later feature: a fillet's, on whether a plain fillet comes next (the run of fillets goes on,
/// docs/blend-notes.md); that bit is part of the fillet's key, within the `n` features the run covers.
///
/// Document level: only `format`, `version`, `kind` and
/// `variables` (the part fields the engine reads besides `features`);
/// `name`, `material` (a label, never read by regen), `seq`, `counters`, `rollback` and unknown keys do not affect
/// geometry and are deliberately left out so renames and feature-counter
/// bumps keep the cache warm.
pub fn chain_keys(part: &Json, o: &KeyOpts, n: usize) -> Vec<Key> {
    let doc: Vec<(String, Json)> = ["format", "version", "kind", "variables"]
        .iter()
        .map(|k| (k.to_string(), part.get(k).cloned().unwrap_or(Json::Null)))
        .collect();
    let heal = o.auto_heal.map_or(String::from("-"), |t| format!("{:016x}", t.to_bits()));
    let head = format!(
        "ck-regen-cache/{FORMAT}/{}/status={}/solve={}/heal={}/{}",
        env!("CARGO_PKG_VERSION"),
        o.sketch_status,
        o.solve_sketches,
        heal,
        ck_json::to_string(&Json::Obj(doc))
    );
    let head = match o.fold {
        (None, false) => head,
        (f, u) => format!("{head}/fold={}/union={u}", f.map_or(String::from("-"), |v| format!("{:016x}", v.to_bits()))),
    };
    let head = if o.no_effect_ok { format!("{head}/noEffectOk") } else { head };
    let mut keys = Vec::with_capacity(n + 1);
    keys.push(sha256(&[head.as_bytes()]));
    let feats = part.get("features").and_then(|f| f.as_arr()).unwrap_or(&[]);
    let feats = &feats[..n.min(feats.len())];
    for (i, f) in feats.iter().enumerate() {
        let mut s = hashed_form(f);
        // a fillet that a plain fillet follows leaves the run of fillets for the next one to build: its state is not the
        // state of the same fillet at the end of its run (ck-model `fillet_union::run_ends_after`)
        if f.get("type").and_then(|t| t.as_str()) == Some("fillet") && !ck_model::features::fillet_union::run_ends_after(&feats[i + 1..]) {
            s.push_str("\u{0}filletRunGoesOn");
        }
        // lettering: the content hash of every font the feature names (a loaded font can change under its name)
        let mut fonts = vec![];
        text_fonts(f, &mut fonts);
        if !fonts.is_empty() {
            fonts.sort();
            fonts.dedup();
            s.push_str("\u{0}fonts:");
            s.push_str(&fonts.join(","));
        }
        let prev = *keys.last().unwrap();
        keys.push(sha256(&[&prev, s.as_bytes()]));
    }
    keys
}

// ------------------------------------------------------------------- cache

pub struct Entry {
    result: Rc<RegenResult>,
    axes: Vec<(String, (ck_core::linalg::Vec3, ck_core::linalg::Vec3))>,
    snap: BrepSnap,
    last_used: u64,
    /// What building this state took (host clock, ms; 0 without a clock): the whole chain from the first feature, and its
    /// slowest single feature. A lookup serves the entry only to a request whose time limits that build would have met.
    cum_ms: f64,
    max_ms: f64,
    /// Shared pieces this entry holds (pointer, bytes) and its own bytes.
    pieces: Vec<(usize, usize)>,
}

#[derive(Default, Clone, Copy)]
pub struct Stats {
    pub lookups: u64,
    pub hits: u64,
    pub stored: u64,
    pub evicted: u64,
    /// States not stored because they alone were larger than the cap (they would have been evicted at once).
    pub skipped: u64,
}

pub struct RegenCache {
    entries: HashMap<Key, Entry>,
    /// piece pointer -> (bytes, number of entries holding it)
    pieces: HashMap<usize, (usize, u32)>,
    bytes: usize,
    cap: usize,
    tick: u64,
    pub stats: Stats,
}

impl Default for RegenCache {
    fn default() -> Self {
        RegenCache { entries: HashMap::new(), pieces: HashMap::new(), bytes: 0, cap: DEFAULT_CAP, tick: 0, stats: Stats::default() }
    }
}

/// What a lookup hands back: the state after `next` features.
pub struct Hit {
    pub next: usize,
    pub result: RegenResult,
    pub axes: Vec<(String, (ck_core::linalg::Vec3, ck_core::linalg::Vec3))>,
    pub snap: BrepSnap,
    /// The build time of the state (see [`Entry`]); a run that continues from this hit adds its own time to it.
    pub cum_ms: f64,
    pub max_ms: f64,
}

/// Time limits a hit must fit (`RegenOpts::effective_limits`: `(feature, regen)`, `None` = unlimited).
#[derive(Clone, Copy, Default)]
pub struct Limits {
    pub feature_ms: Option<f64>,
    pub regen_ms: Option<f64>,
}

impl Limits {
    fn admit(&self, cum_ms: f64, max_ms: f64) -> bool {
        self.regen_ms.is_none_or(|l| cum_ms <= l) && self.feature_ms.is_none_or(|l| max_ms <= l)
    }
}

fn ptr<T: ?Sized>(r: &Rc<T>) -> usize {
    Rc::as_ptr(r) as *const () as usize
}

fn json_bytes(j: &Json) -> usize {
    match j {
        Json::Arr(a) => 24 + a.iter().map(json_bytes).sum::<usize>(),
        Json::Obj(m) => 24 + m.iter().map(|(k, v)| 24 + k.len() + json_bytes(v)).sum::<usize>(),
        Json::Str(s) => 32 + s.len(),
        _ => 16,
    }
}

fn result_bytes(r: &RegenResult) -> usize {
    use std::mem::size_of_val;
    let sk: usize = r
        .sketches
        .iter()
        .map(|s| {
            s.sketch.points.len() * 64
                + s.sketch.entities.len() * 128
                + s.sketch.constraints.len() * 160
                + json_bytes(&s.sketch.raw)
                + s.profiles.regions.len() * 512
                + 512
        })
        .sum();
    sk + r.errors.len() * 200
        + r.planes.len() * 160
        + r.components.iter().chain(&r.markers).chain(&r.curves).chain(&r.surfaces).map(json_bytes).sum::<usize>()
        + r.sketches3.iter().map(|(_, j)| 64 + json_bytes(j)).sum::<usize>()
        + r.subd.iter().map(|(_, j)| 64 + json_bytes(j)).sum::<usize>()
        + r.body.as_ref().map_or(0, json_bytes)
        + size_of_val(r)
}

fn snap_pieces(s: &BrepSnap) -> Vec<(usize, usize)> {
    let mut v = Vec::with_capacity(4 + s.tools.len());
    v.push((ptr(&s.body), std::mem::size_of::<Option<ck_topo::body::Body>>() + s.body.as_ref().as_ref().map_or(0, |b| b.est_bytes())));
    v.push((ptr(&s.asm), 256 + s.asm.cache.iter().map(|(k, _)| k.len()).sum::<usize>() + s.asm.components.len() * 256));
    // (an inserted part's geometry is shared by every state that holds it: counted once)
    v.extend(s.asm.cache.iter().filter_map(|(_, n)| n.body.as_ref()).map(|b| (ptr(b), b.est_bytes())));
    v.push((ptr(&s.helices), 64 + s.helices.len() * 128));
    v.push((ptr(&s.proc_curves), 64 + s.proc_curves.len() * 2048));
    v.push((ptr(&s.surfs), 64 + s.surfs.iter().map(|(_, b)| b.est_bytes()).sum::<usize>()));
    for (_, t) in &s.tools {
        v.push((ptr(t), 1024 + t.body.est_bytes()));
    }
    // (the run of fillets: its base body is shared by every state of the run)
    if let Some(c) = &s.fillet_chain {
        v.push((ptr(c), 256 + c.members.iter().map(|m| 64 + m.id.len() + m.picks.iter().map(|p| 64 + p.0 .0.len() + p.0 .1.len()).sum::<usize>()).sum::<usize>()));
        v.push((ptr(&c.base), c.base.est_bytes()));
    }
    v
}

impl RegenCache {
    pub fn cap(&self) -> usize {
        self.cap
    }
    pub fn bytes(&self) -> usize {
        self.bytes
    }
    pub fn len(&self) -> usize {
        self.entries.len()
    }
    pub fn set_cap(&mut self, cap: usize) {
        self.cap = cap;
        self.evict_to_cap(None);
    }
    pub fn contains(&self, k: &Key) -> bool {
        self.entries.contains_key(k)
    }
    pub fn clear(&mut self) {
        self.entries.clear();
        self.pieces.clear();
        self.bytes = 0;
    }

    /// Longest cached prefix `i` (1..keys.len()), restored as a [`Hit`].
    pub fn lookup(&mut self, keys: &[Key]) -> Option<Hit> {
        self.lookup_within(keys, Limits::default())
    }

    /// Like [`lookup`](Self::lookup), but only an entry whose build time meets `limits` is served: a state that took longer
    /// than the request's limit is rebuilt, so the limit applies to it as to a cold run (a shorter prefix may still serve).
    pub fn lookup_within(&mut self, keys: &[Key], limits: Limits) -> Option<Hit> {
        self.stats.lookups += 1;
        self.tick += 1;
        let tick = self.tick;
        for i in (1..keys.len()).rev() {
            if let Some(e) = self.entries.get_mut(&keys[i]) {
                if !limits.admit(e.cum_ms, e.max_ms) {
                    continue;
                }
                e.last_used = tick;
                self.stats.hits += 1;
                return Some(Hit { next: i, result: (*e.result).clone(), axes: e.axes.clone(), snap: e.snap.clone(), cum_ms: e.cum_ms, max_ms: e.max_ms });
            }
        }
        None
    }

    fn times(&self, k: &Key) -> Option<(f64, f64)> {
        self.entries.get(k).map(|e| (e.cum_ms, e.max_ms))
    }

    /// The shared state of an entry (used to chain snapshots), touching it.
    fn touch(&mut self, k: &Key) -> Option<(Rc<RegenResult>, BrepSnap)> {
        self.tick += 1;
        let t = self.tick;
        self.entries.get_mut(k).map(|e| {
            e.last_used = t;
            (e.result.clone(), e.snap.clone())
        })
    }

    fn insert(&mut self, key: Key, result: Rc<RegenResult>, axes: Vec<(String, (ck_core::linalg::Vec3, ck_core::linalg::Vec3))>, snap: BrepSnap, times: (f64, f64)) {
        if self.entries.contains_key(&key) {
            return;
        }
        self.tick += 1;
        let mut pieces = snap_pieces(&snap);
        pieces.push((ptr(&result), result_bytes(&result)));
        for &(p, b) in &pieces {
            let slot = self.pieces.entry(p).or_insert((b, 0));
            if slot.1 == 0 {
                self.bytes += b;
            }
            slot.1 += 1;
        }
        self.entries.insert(key, Entry { result, axes, snap, last_used: self.tick, cum_ms: times.0, max_ms: times.1, pieces });
        self.stats.stored += 1;
        self.evict_to_cap(Some(key));
    }

    /// Drop least-recently-used entries until under the cap (never `keep`).
    fn evict_to_cap(&mut self, keep: Option<Key>) {
        while self.bytes > self.cap {
            let victim = self.entries.iter().filter(|(k, _)| Some(**k) != keep).min_by_key(|(_, e)| e.last_used).map(|(k, _)| *k);
            let Some(v) = victim else {
                // only `keep` is left and it alone exceeds the cap: drop it too
                if let Some(k) = keep {
                    self.remove(&k);
                }
                break;
            };
            self.remove(&v);
        }
    }

    fn remove(&mut self, k: &Key) {
        if let Some(e) = self.entries.remove(k) {
            self.stats.evicted += 1;
            for (p, _) in e.pieces {
                if let Some(slot) = self.pieces.get_mut(&p) {
                    slot.1 -= 1;
                    if slot.1 == 0 {
                        self.bytes -= slot.0;
                        self.pieces.remove(&p);
                    }
                }
            }
        }
    }
}

thread_local! {
    static CACHE: RefCell<RegenCache> = RefCell::new(RegenCache::default());
}

pub fn with<T>(f: impl FnOnce(&mut RegenCache) -> T) -> T {
    CACHE.with(|c| f(&mut c.borrow_mut()))
}

/// Most states one run stores. Saving a state copies the result and the body, so storing one after every feature of a
/// document with thousands of them costs far more than the regen itself (quadratic in the feature count); a run longer
/// than this stores every `stride`-th state instead, and an edit resumes from the nearest stored one before it.
const MAX_CHECKPOINTS: usize = 256;

/// Stores the state after every feature of a run (every `stride`-th, and the last, for a very long one) under the prefix keys.
pub struct Recorder {
    keys: Vec<Key>,
    stride: usize,
    prev: Option<(Rc<RegenResult>, BrepSnap)>,
    /// `prev` is the state after `features[..prev_at]` (`None`: not known to be the state right before some feature, e.g.
    /// the hit a run resumed from). A suppressed feature reuses `prev` only when it is the state right before it.
    prev_at: Option<usize>,
    /// Build time so far (chain total and slowest feature, ms) and the clock reading at the last checkpoint.
    cum_ms: f64,
    max_ms: f64,
    last: Option<f64>,
}

impl Recorder {
    /// `resumed`: the hit the run continues from, if any (its state chains the
    /// first new snapshot).
    pub fn new(keys: Vec<Key>, resumed: Option<(RegenResult, BrepSnap)>) -> Recorder {
        let stride = (keys.len().saturating_sub(1)).div_ceil(MAX_CHECKPOINTS).max(1);
        Recorder { keys, stride, prev: resumed.map(|(r, s)| (Rc::new(r), s)), prev_at: None, cum_ms: 0.0, max_ms: 0.0, last: ck_core::budget::mark() }
    }

    /// The run continues from a state that took `cum_ms` to build (slowest feature `max_ms`).
    pub fn resumed_times(mut self, cum_ms: f64, max_ms: f64) -> Recorder {
        self.cum_ms = cum_ms;
        self.max_ms = max_ms;
        self
    }
}

impl Checkpoint for Recorder {
    fn after(&mut self, i: usize, ran: bool, state: &RegenState, exec: &mut dyn FeatureExec) {
        // the reading regen_from took just before this call (no reading of its own: a stepping host clock moves on each)
        let now = ck_core::budget::last_reading();
        let took = match (self.last, now) {
            (Some(a), Some(b)) => (b - a).max(0.0),
            _ => 0.0,
        };
        self.last = now;
        self.cum_ms += took;
        self.max_ms = self.max_ms.max(took);
        // a time limit ran out: the failure depends on the machine and the moment, not on the document, so neither this
        // state nor any after it is stored (a later run of the same document must get its own chance)
        if state.result.errors.iter().any(|e| e.error.code.ends_with("BudgetExceeded")) {
            return;
        }
        let key = self.keys[i + 1];
        // positions are absolute, so a later run of the same document stores at the same places
        if !(i + 1).is_multiple_of(self.stride) && i + 2 < self.keys.len() {
            return;
        }
        // an identical prefix is already stored: just continue from it
        if let Some(p) = with(|c| c.touch(&key)) {
            // the stored state keeps its own build time
            if let Some((c, m)) = with(|c| c.times(&key)) {
                (self.cum_ms, self.max_ms) = (c, m);
            }
            self.prev = Some(p);
            self.prev_at = Some(i + 1);
            return;
        }
        let (result, snap) = match &self.prev {
            // suppressed feature right after the stored state: nothing changes (with a stride > 1 the stored state can be
            // several features older, and then it is not the state after this feature)
            Some(p) if !ran && self.prev_at == Some(i) => p.clone(),
            _ => {
                // a state larger than the whole cap would be evicted again as soon as it is stored: do not copy it, and do
                // not hold on to an older one either (memory of very large assemblies; docs/regen-cache.md)
                let cap = with(|c| c.cap());
                if exec.snap_bytes().is_some_and(|b| b > cap) {
                    with(|c| c.stats.skipped += 1);
                    self.prev = None;
                    self.prev_at = None;
                    return;
                }
                let Some(snap) = exec.save(self.prev.as_ref().map(|p| &p.1)) else { return };
                (Rc::new(state.result.clone()), snap)
            }
        };
        with(|c| c.insert(key, result.clone(), state.axes.clone(), snap.clone(), (self.cum_ms, self.max_ms)));
        // an entry over the cap on its own is dropped at once: keeping it only for sharing would hold the copy alive
        if with(|c| c.contains(&key)) {
            self.prev = Some((result, snap));
            self.prev_at = Some(i + 1);
        } else {
            self.prev = None;
            self.prev_at = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(k: &Key) -> String {
        k.iter().map(|b| format!("{b:02x}")).collect()
    }

    #[test]
    fn sha256_vectors() {
        assert_eq!(hex(&sha256(&[b""])), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
        assert_eq!(hex(&sha256(&[b"abc"])), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        // multi-block, split across parts
        let long = vec![b'a'; 1000];
        assert_eq!(sha256(&[&long]), sha256(&[&long[..37], &long[37..500], &long[500..]]));
        assert_eq!(hex(&sha256(&[b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"])), "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    }

    /// The relation `known_fields.rs` documents: every key the regen cache ignores (`COSMETIC_KEYS`) is a known field of every
    /// feature type in `TABLE`, so a cached reply and a cold run warn the same (`unknownField`).
    #[test]
    fn cosmetic_keys_are_known_fields_of_every_type() {
        for (ty, _) in ck_model::features::known_fields::TABLE {
            let mut members = vec![("type".to_string(), Json::Str(ty.to_string()))];
            members.extend(COSMETIC_KEYS.iter().map(|k| (k.to_string(), Json::Str("x".into()))));
            let f = ck_model::Feature::from_json(&Json::Obj(members));
            let unknown = ck_model::features::known_fields::unknown_fields(&f);
            assert!(unknown.is_empty(), "feature type {ty}: cosmetic keys unknown to known_fields: {unknown:?}");
        }
    }

    /// An `importStep` feature names its data by a key: the table of data (`blobs`) is not part of any key, however big it is,
    /// and the key the feature names is.
    #[test]
    fn import_step_keys_do_not_hash_the_blob_table() {
        let o = KeyOpts { sketch_status: false, solve_sketches: false, auto_heal: None, fold: (None, false), no_effect_ok: false };
        let part = |blobs: &str, key: &str| {
            ck_json::parse(&format!(r#"{{"format":"ck-part","version":1,"blobs":{{"k1":"{blobs}"}},"features":[{{"type":"importStep","id":"F1","blob":"{key}"}}]}}"#)).unwrap()
        };
        let small = chain_keys(&part("x", "k1"), &o, 1);
        let big = chain_keys(&part(&"y".repeat(1 << 20), "k1"), &o, 1);
        assert_eq!(small, big);
        assert_ne!(small[1], chain_keys(&part("x", "k2"), &o, 1)[1]);
    }
}
