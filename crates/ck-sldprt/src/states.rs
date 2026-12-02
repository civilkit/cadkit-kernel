//! The model states a part file keeps for its features (docs/sldprt.md, "Feature states").
//!
//! The partition is the model at the current mark and the `(deltas)` transmit holds one backward change per mark of the
//! main line (`xt::read_deltas`). A feature record of the feature stream holds a mark record whose first word is the
//! identifier of the mark set after that feature. Rolling the partition back along `preceding` to that mark gives the
//! solid as it was after the feature, and one mark further back the solid before it. The history reader uses this as an
//! oracle: a rebuilt step can be compared with the file's own intermediate solid.
//!
//! Nothing here is used by the plain import: the partition stays the part.

use crate::build::{self, Built};
use crate::container::{self, Container, TransmitKind};
use crate::error::{Limits, SldprtError};
use crate::sketch;
use crate::xt::{self, DeltaSection, Deltas, XtFile};
use std::collections::{HashMap, HashSet};

type R<T> = Result<T, SldprtError>;

fn serr(msg: impl Into<String>) -> SldprtError {
    SldprtError::new("states.unread", msg)
}

/// One mark of the main line, from the current mark back in time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mark {
    /// The mark's identifier (what a feature's mark record names).
    pub id: i64,
    /// Which change of the deltas leads from this mark to the one before it: 0 is the leading section with the first map
    /// section, `i > 0` the PMARK section `i - 1` with the map section `i`. `None` for the initial mark, and for a mark that shares its PMARK
    /// section with a later one (no change of its own is stored: the state is the same as at the mark before it).
    pub change: Option<usize>,
    /// The mark the line starts from (its state holds no body).
    pub initial: bool,
}

/// The marks from the current one back to the initial one, following `preceding` (the sections of the stream are not
/// always in that order, and sections of marks off the line can sit between them).
pub fn main_line(d: &Deltas) -> R<Vec<Mark>> {
    let cur = d.current_pmark.as_ref().ok_or_else(|| serr("the deltas hold no current mark"))?;
    // node index of a mark -> (identifier, preceding, change, forward, initial)
    let mut by_index: HashMap<i64, (i64, i64, Option<usize>, bool, bool)> = HashMap::new();
    by_index.insert(cur.index, (cur.i("identifier"), cur.i("preceding"), (!d.maps.is_empty()).then_some(0), cur.i("delta_is_forward") != 0, false));
    for (i, s) in d.pmark_sections.iter().enumerate() {
        let n = s.pmarks.len();
        for (k, p) in s.pmarks.iter().enumerate() {
            // the section's change is its last mark's; a section with no map after it holds the initial mark
            let last = k + 1 == n;
            let change = (last && d.maps.len() > i + 1).then_some(i + 1);
            by_index.entry(p.index).or_insert((p.i("identifier"), p.i("preceding"), change, p.i("delta_is_forward") != 0, last && change.is_none()));
        }
    }
    let mut out = vec![];
    let mut seen = HashSet::new();
    let mut at = cur.index;
    loop {
        if !seen.insert(at) {
            return Err(serr("the marks' `preceding` links form a cycle"));
        }
        let Some(&(id, prev, change, forward, initial)) = by_index.get(&at) else {
            return Err(serr(format!("mark node {at} named by `preceding` is not in the deltas")));
        };
        if forward && change.is_some() {
            return Err(serr(format!("mark {id} of the main line holds a forward change")));
        }
        let initial = initial || prev <= 0;
        out.push(Mark { id, change, initial });
        if initial {
            break;
        }
        at = prev;
    }
    Ok(out)
}

/// What a step back found that the rules of a change do not allow (the state is still produced; a caller that needs a
/// sound state checks that all are zero).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct StepFaults {
    /// Map entries naming a node that is absent or of another type.
    pub created_absent: usize,
    /// Restored nodes that were already present.
    pub restored_present: usize,
    /// Earlier images of a node that is absent or of another type.
    pub image_without_node: usize,
}

impl StepFaults {
    pub fn total(&self) -> usize {
        self.created_absent + self.restored_present + self.image_without_node
    }
    fn add(&mut self, o: StepFaults) {
        self.created_absent += o.created_absent;
        self.restored_present += o.restored_present;
        self.image_without_node += o.image_without_node;
    }
}

fn sections(d: &Deltas, change: usize) -> Option<(&DeltaSection, &DeltaSection)> {
    let map = d.maps.get(change)?;
    let restored = if change == 0 { &d.leading } else { d.pmark_sections.get(change - 1)? };
    Some((restored, map))
}

/// Takes `x` one change back: the nodes the change created are removed, the ones it deleted are restored and the ones it
/// changed take their earlier image.
pub fn step_back(x: &mut XtFile, d: &Deltas, change: usize) -> R<StepFaults> {
    let (restored, map) = sections(d, change).ok_or_else(|| serr(format!("the deltas hold no change {change}")))?;
    let mut f = StepFaults::default();
    for (xmt, kind) in &map.map {
        if x.nodes.get(xmt).map_or(false, |n| n.ty == *kind) {
            x.nodes.remove(xmt);
        } else {
            f.created_absent += 1;
        }
    }
    for n in &restored.nodes {
        if x.nodes.insert(n.index, n.clone()).is_some() {
            f.restored_present += 1;
        }
    }
    for n in &map.nodes {
        match x.nodes.get(&n.index) {
            Some(old) if old.ty == n.ty => {
                x.nodes.insert(n.index, n.clone());
            }
            _ => {
                f.image_without_node += 1;
                x.nodes.insert(n.index, n.clone());
            }
        }
    }
    Ok(f)
}

/// The head of a mark record of the feature stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MarkRec {
    /// Where the record's class token starts in the stream.
    pub offset: usize,
    pub mark: u32,
    /// 0 or 1 (with any `word`), or another value with the `word` 1.
    pub form: u32,
    pub word: u32,
}

fn u32_at(d: &[u8], i: usize) -> Option<u32> {
    Some(u32::from_le_bytes(d.get(i..i + 4)?.try_into().ok()?))
}

/// The mark records of a feature stream. The record's class is declared in another stream, so a record opens with that
/// class's token (u16 `8000 | index`, or `7fff` and u32 `80000000 | index`) and the index is not known here: of all the
/// tokens that stand in front of a plausible head, the one whose heads name the most distinct marks of `line` is taken,
/// if it names at least two, most of its heads name such a mark and no other token names as many.
pub fn mark_records(d: &[u8], line: &[i64]) -> Vec<MarkRec> {
    let on_line: HashSet<u32> = line.iter().filter_map(|&m| u32::try_from(m).ok()).collect();
    if on_line.is_empty() {
        return vec![];
    }
    // token -> (heads of a plausible shape, the ones naming a mark of the line)
    let mut by_token: HashMap<u32, (usize, Vec<MarkRec>)> = HashMap::new();
    let mut k = 0usize;
    while k + 14 <= d.len() {
        let t = u16::from_le_bytes([d[k], d[k + 1]]);
        let (token, head) = if t & 0x8000 != 0 && t != 0xffff {
            ((t & 0x7fff) as u32, k + 2)
        } else if t == 0x7fff && u32_at(d, k + 2).map_or(false, |w| w & 0x8000_0000 != 0 && w != u32::MAX) {
            (u32_at(d, k + 2).unwrap_or(0) & 0x7fff_ffff, k + 6)
        } else {
            k += 1;
            continue;
        };
        if let (Some(mark), Some(form), Some(word)) = (u32_at(d, head), u32_at(d, head + 4), u32_at(d, head + 8)) {
            // (form 0 or 1 with any word, or the id-range form: any form with the word 1)
            let shape = mark > 0 && (form <= 1 || word == 1);
            if shape {
                let e = by_token.entry(token).or_default();
                e.0 += 1;
                if on_line.contains(&mark) {
                    e.1.push(MarkRec { offset: k, mark, form, word });
                }
            }
        }
        k += 1;
    }
    let distinct = |v: &[MarkRec]| v.iter().map(|r| r.mark).collect::<HashSet<_>>().len();
    let mut best: Option<(usize, u32)> = None;
    let mut tie = false;
    for (t, (shaped, recs)) in &by_token {
        let n = distinct(recs);
        if n == 0 || 2 * recs.len() < *shaped {
            continue;
        }
        match best {
            Some((b, _)) if n < b => {}
            Some((b, _)) if n == b => tie = true,
            _ => {
                best = Some((n, *t));
                tie = false;
            }
        }
    }
    match best {
        // (one record alone proves no token: a part of one feature has no state worth reading anyway)
        Some((n, t)) if !tie && n >= 2 => by_token.remove(&t).map(|e| e.1).unwrap_or_default(),
        _ => vec![],
    }
}

/// The state a feature left: the mark its record names.
#[derive(Debug, Clone, PartialEq)]
pub struct FeatureMark {
    /// The feature record holding the mark record (name and id of the feature stream).
    pub feature: String,
    pub id: u16,
    pub mark: i64,
    /// Changes back from the current mark to this one (0: the partition itself). `None`: the mark is not on the main line.
    pub back: Option<usize>,
}

/// The bytes the states are read from, kept with an import so that the states can be read when the history asks for them
/// (reading them is not free, and the plain import does not need them).
#[derive(Debug, Clone, PartialEq)]
pub struct Raw {
    /// Stream the partition came from.
    pub stream: String,
    pub partition: Vec<u8>,
    pub deltas: Vec<u8>,
    /// The feature stream of the partition's configuration.
    pub features: Option<Vec<u8>>,
    /// Ids of the features the file's tree lists as sketches or cosmetic threads: they set no mark of their own (a mark record
    /// that follows such a record is the parent feature's, whose record they are stored in).
    pub sketches: Vec<u32>,
}

impl Raw {
    /// The partition transmit `tp` of `c` with its deltas, the `(deltas)` transmit of the same stream among `deltas` (`None`
    /// when the partition has none).
    pub fn of(c: &Container, tp: &container::Transmit, deltas: &[container::Transmit], limits: &Limits) -> Option<Raw> {
        let stream = tp.stream.as_str();
        let td = deltas.iter().find(|t| t.kind == TransmitKind::Deltas && t.stream == stream)?;
        let sketches = crate::meta::read(c, limits).features.iter().filter(|f| f.kind.starts_with("Sketch") || f.kind == "3DSketch" || (f.kind.contains("Thread") && (f.kind.contains("Hole") || f.kind.contains("Cosmetic")))).filter_map(|f| u32::try_from(f.id).ok()).collect();
        Some(Raw { stream: stream.to_string(), partition: tp.data.clone(), deltas: td.data.clone(), features: feature_stream(c, limits, stream), sketches })
    }
}

/// The states of the body's configuration: the partition, its deltas and the marks of the features.
#[derive(Debug)]
pub struct States {
    /// Stream the partition came from.
    pub stream: String,
    partition: Vec<u8>,
    deltas: Deltas,
    /// The main line, current mark first.
    pub line: Vec<Mark>,
    /// The feature marks in stream order (the order of the feature tree).
    pub marks: Vec<FeatureMark>,
}

impl States {
    /// Reads the states of a part file (the live partition of the saved configuration, as the import takes it).
    pub fn open(bytes: &[u8], limits: &Limits) -> R<States> {
        States::read(&container::open(bytes, limits)?, limits)
    }

    pub fn read(c: &Container, limits: &Limits) -> R<States> {
        let ts = c.transmits(limits)?;
        // (the partition of the configuration the file was saved in, as the import takes it; else the largest)
        let active = crate::meta::active_config(c, limits);
        let live = || ts.iter().filter(|t| t.kind == TransmitKind::Partition && !t.stream.contains("Ghost") && !t.stream.contains("StockBodies") && !t.stream.contains("VirtualComp"));
        let own = live().filter(|t| active.is_some() && crate::meta::config_of(&t.stream) == active).max_by_key(|t| t.data.len());
        let tp = own.or_else(|| live().max_by_key(|t| t.data.len())).ok_or_else(|| serr("the file has no partition"))?;
        let raw = Raw::of(c, tp, &ts, limits).ok_or_else(|| serr("the partition has no deltas"))?;
        States::from_raw(&raw, limits)
    }

    pub fn from_raw(raw: &Raw, limits: &Limits) -> R<States> {
        let deltas = xt::read_deltas(&raw.deltas, limits)?;
        let line = main_line(&deltas)?;
        let ids: Vec<i64> = line.iter().map(|m| m.id).collect();
        let mut marks = vec![];
        if let Some(d) = &raw.features {
            // (no record names the initial mark or the one after it, the empty part before its first feature; left in, their
            // small identifiers are matched by words of other records in a part with few marks)
            let named: Vec<i64> = line.iter().take(line.len().saturating_sub(2)).map(|m| m.id).collect();
            let recs = mark_records(d, &named);
            if let Ok(set) = sketch::parse(d, limits) {
                let sketches: HashSet<u16> = set.sketches.iter().map(|s| s.feature_id).chain(raw.sketches.iter().filter_map(|&i| u16::try_from(i).ok())).collect();
                for r in &recs {
                    // the record's holder: the feature record it lies in; a sketch or a cosmetic thread folds into the feature before it
                    let holder = set.features.iter().filter(|f| f.offset <= r.offset && !sketches.contains(&f.id)).last();
                    let Some(f) = holder else { continue };
                    marks.push(FeatureMark { feature: f.name.clone(), id: f.id, mark: r.mark as i64, back: ids.iter().position(|&m| m == r.mark as i64) });
                }
            }
        }
        Ok(States { stream: raw.stream.clone(), partition: raw.partition.clone(), deltas, line, marks })
    }

    /// The node set `back` changes before the current mark, and what the steps found amiss.
    pub fn xt_at(&self, back: usize, limits: &Limits) -> R<(XtFile, StepFaults)> {
        let mut x = xt::read_xt(&self.partition, limits)?;
        let mut faults = StepFaults::default();
        if back >= self.line.len() {
            return Err(serr(format!("the main line has {} marks; no state {back} changes back", self.line.len())));
        }
        for m in self.line.iter().take(back) {
            if m.initial {
                return Err(serr("the initial mark has no state before it"));
            }
            if let Some(change) = m.change {
                faults.add(step_back(&mut x, &self.deltas, change)?);
            }
        }
        Ok((x, faults))
    }

    /// The solid `back` changes before the current mark, built as the import builds the partition.
    pub fn built_at(&self, back: usize, limits: &Limits) -> R<(Built, StepFaults)> {
        let (x, faults) = self.xt_at(back, limits)?;
        let ir = crate::ir::extract(&x, limits)?;
        Ok((build::build(&[&ir], limits)?, faults))
    }

    /// [`States::built_at`] with the feature tags of every face of the state, by face index of the built body (feature id,
    /// kind code): a state carries the tags its faces had then, also of faces a later feature removed or cut up.
    pub fn tagged_at(&self, back: usize, limits: &Limits) -> R<(Built, Vec<Vec<(i64, i64)>>, StepFaults)> {
        let (x, faults) = self.xt_at(back, limits)?;
        let ir = crate::ir::extract(&x, limits)?;
        let built = build::build(&[&ir], limits)?;
        let mut by: std::collections::HashMap<(i64, i64), &crate::ir::IrFace> = Default::default();
        for b in &ir.bodies {
            for f in b.regions.iter().flat_map(|r| &r.shells).flat_map(|s| &s.faces) {
                by.entry((b.id, f.id)).or_insert(f);
            }
        }
        let mut tags = vec![vec![]; built.body.faces.len()];
        for p in &built.parts {
            for (f, xt) in p.faces.iter().zip(&p.face_xt) {
                if let (Some(t), Some(i)) = (tags.get_mut(f.idx()), by.get(&(p.body, *xt))) {
                    *t = i.sw_ids.iter().map(|s| (s.feature, s.kind)).collect();
                }
            }
        }
        Ok((built, tags, faults))
    }

    /// The last mark record of feature `id` (a feature can hold more than one; the last is its finished state).
    pub fn after(&self, id: u16) -> Option<&FeatureMark> {
        self.marks.iter().filter(|m| m.id == id && m.back.is_some()).min_by_key(|m| m.back)
    }

    /// How many changes back the state before feature `id` lies: one change before the earliest mark the feature names (a
    /// feature can hold more than one record). A feature whose record was not found has its mark unnamed on the line, so the
    /// state another feature left further back is not taken for it: the mark just before is.
    pub fn before(&self, id: u16) -> Option<usize> {
        let own = self.marks.iter().filter(|m| m.id == id).filter_map(|m| m.back).max()?;
        (own + 1 < self.line.len()).then_some(own + 1)
    }
}

/// The feature stream of the configuration the partition `body_stream` belongs to (else the lowest-numbered one).
fn feature_stream(c: &Container, limits: &Limits, body_stream: &str) -> Option<Vec<u8>> {
    let prefix = |n: &str| -> Option<String> {
        let at = n.find("Config-")?;
        let rest = &n[at + 7..];
        let digits = rest.bytes().take_while(|b| b.is_ascii_digit()).count();
        (digits > 0).then(|| n[at..at + 7 + digits].to_string())
    };
    let names: Vec<&str> = c.streams.iter().map(|s| s.name.as_str()).filter(|n| n.contains("Config-") && n.contains("ResolvedFeatures")).collect();
    let own = prefix(body_stream).and_then(|p| names.iter().find(|n| prefix(n).as_deref() == Some(p.as_str())).copied());
    let saved = || crate::meta::active_config(c, limits).and_then(|a| names.iter().find(|n| crate::meta::config_of(n) == Some(a)).copied());
    let name = own.or_else(saved).or_else(|| names.iter().min_by_key(|n| (!n.contains("Config-0-"), n.len())).copied())?;
    c.data(name.strip_suffix("__ZLB").unwrap_or(name), limits)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rec(token: u16, mark: u32, form: u32, word: u32) -> Vec<u8> {
        let mut v = token.to_le_bytes().to_vec();
        v.extend(mark.to_le_bytes());
        v.extend(form.to_le_bytes());
        v.extend(word.to_le_bytes());
        v
    }

    #[test]
    fn the_token_that_names_the_most_marks_of_the_line_is_the_mark_record() {
        let mut d = vec![0u8; 7];
        // another class whose first word happens to be a mark of the line, twice the same
        d.extend(rec(0x8123, 12, 0, 0));
        d.extend([0u8; 5]);
        d.extend(rec(0x80ab, 12, 0, 0));
        d.extend([1u8, 2, 3]);
        d.extend(rec(0x8123, 12, 0, 0));
        d.extend(rec(0x80ab, 15, 440, 1));
        d.extend([9u8; 11]);
        d.extend(rec(0x80ab, 21, 1, 0));
        // a head naming a mark off the line is not a record of the line
        d.extend(rec(0x80ab, 99, 0, 0));
        d.extend([0u8; 16]);
        let r = mark_records(&d, &[21, 15, 12, 3]);
        assert_eq!(r.iter().map(|x| x.mark).collect::<Vec<_>>(), vec![12, 15, 21]);
        assert_eq!((r[1].form, r[1].word), (440, 1));
        // two tokens naming equally many marks: unread
        let mut e = rec(0x8001, 5, 0, 0);
        e.extend(rec(0x8001, 6, 0, 0));
        e.extend(rec(0x8002, 5, 0, 0));
        e.extend(rec(0x8002, 6, 0, 0));
        e.extend([0u8; 16]);
        assert!(mark_records(&e, &[6, 5]).is_empty());
        assert!(mark_records(&d, &[]).is_empty());
    }
}
