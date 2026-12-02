//! Foreign bodies brought into the part after features of its own (an `Imported` body in the middle of the history,
//! then the mates and body moves that place it and the patterns that copy it): hardware set into a plate, say.
//!
//! The file keeps each body as a region of its own. When every face from the imported feature on lies on regions that
//! hold no face of an earlier feature, the part falls in two: the regions the earlier features built, read back as for
//! any part (and verified against those regions alone), and the foreign regions, which have no history in this file.
//! The history is then the earlier steps followed by one `importBody` of the foreign regions (`regions`, without
//! `replace`: they join beside the bodies built so far), exactly the file's bodies.
//!
//! The part's own features may go on after the foreign bodies came in (more flanges on a sheet that carries a bought-in
//! part, say), as long as they leave the foreign bodies alone: their faces lie on the part's own regions only. The history
//! is then all of the part's own steps, in the file's order, and the foreign regions after them (not at the place the file
//! brought them in: the bodies are the same either way, and the features of a sheet stay one unbroken run). A later step
//! that leaves a face on a foreign body, or copies the part's own faces (a pattern, a mirror), leaves the file to the usual
//! remainder.

use crate::{classify, imported, Class, Outcome, Status, Step, Tagged};
use ck_json::{Json, Obj};
use ck_sldprt::meta::SwFeature;
use ck_topo::body::FaceId;
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};

thread_local! {
    /// The faces of each region of the file being read (`SldprtImport::parts`, in the file's order: region `k + 1` of an
    /// `importBody`).
    static PARTS: RefCell<Vec<Vec<FaceId>>> = const { RefCell::new(Vec::new()) };
}

/// Remember the regions of the import being read (`Tagged::from_import`).
pub fn set(imp: &ck_sldprt::SldprtImport) {
    PARTS.with(|p| *p.borrow_mut() = imp.parts.iter().map(|x| x.faces.clone()).collect());
}

/// A step that brings foreign bodies in, places them or copies them: nothing of it is read back.
fn is_late(f: &SwFeature) -> bool {
    imported::is_imported(&f.kind) || f.kind.starts_with("Body-Move") || matches!(f.kind.as_str(), "LPattern" | "CirPattern" | "Mirror" | "MirrorPattern")
}

/// Where the part falls in two: the index of the first imported feature with faces, and the regions (indices into
/// `parts`) that are foreign. `None` when the part does not fall in two cleanly (see the module docs).
pub fn split(features: &[SwFeature], tags: &[Vec<(i64, i64)>], parts: &[Vec<FaceId>]) -> Option<(usize, Vec<usize>)> {
    let with_faces: HashSet<i64> = tags.iter().flatten().map(|t| t.0).collect();
    let p = features.iter().position(|f| imported::is_imported(&f.kind) && with_faces.contains(&f.id))?;
    let made = |f: &SwFeature| with_faces.contains(&f.id) && classify(f) != Class::Skip;
    if !features[..p].iter().any(made) {
        return None;
    }
    // (the steps from the imported feature on that bring in, place or copy bodies; the part's own steps among them, flanges
    // and cuts, are read back with the earlier ones)
    let late: HashSet<i64> = features[p..].iter().filter(|f| is_late(f)).map(|f| f.id).collect();
    // (a face of such steps alone is foreign; one with no tag of them is the part's own)
    let foreign = |g: &FaceId| tags.get(g.idx()).map(|v| (!v.is_empty() && v.iter().all(|t| late.contains(&t.0)), v.iter().any(|t| late.contains(&t.0))));
    let mut late = vec![];
    for (k, faces) in parts.iter().enumerate() {
        let fl: Vec<(bool, bool)> = faces.iter().map(|g| foreign(g)).collect::<Option<_>>()?;
        if fl.is_empty() {
            continue;
        }
        if fl.iter().all(|x| x.0) {
            late.push(k);
        } else if fl.iter().any(|x| x.1) {
            // a region with faces of both: a later step changed a body of the part's own
            return None;
        }
    }
    (!late.is_empty() && late.len() < parts.iter().filter(|x| !x.is_empty()).count()).then_some((p, late))
}

/// The part's own features: all but the steps from index `p` on that bring in, place or copy bodies.
fn own_features(features: &[SwFeature], p: usize) -> Vec<SwFeature> {
    features.iter().enumerate().filter(|(i, f)| *i < p || !is_late(f)).map(|(_, f)| f.clone()).collect()
}

/// The history of a part whose later steps only bring foreign bodies in; `None` when it is no such part or the
/// earlier steps do not rebuild their bodies whole.
pub fn rebuild(t: &Tagged) -> Option<Outcome> {
    let parts = PARTS.with(|p| p.borrow().clone());
    if parts.len() < 2 || parts.iter().map(|x| x.len()).sum::<usize>() != t.body.num_faces() || parts.iter().flatten().any(|g| g.idx() >= t.body.faces.len()) {
        return None;
    }
    let (p, late) = split(t.features, &t.tags, &parts)?;
    let gone: HashSet<FaceId> = late.iter().flat_map(|&k| parts[k].iter().copied()).collect();
    // the part's own bodies (`rebuild_in_order` keeps the face order: face i of the result is `left[i]`)
    let left: Vec<FaceId> = t.body.face_ids().filter(|g| !gone.contains(g)).collect();
    let own = ck_ops::boolean::assemble::rebuild_in_order(t.body, &left);
    if own.num_faces() != left.len() {
        return None;
    }
    let tags: Vec<Vec<(i64, i64)>> = left.iter().map(|g| t.tags[g.idx()].clone()).collect();
    let feats = own_features(t.features, p);
    let after = feats.len() > p;
    let t2 = Tagged { body: &own, tags, features: &feats, unit_mm: t.unit_mm, start: None };
    let mut o = crate::rebuild_history_with(&t2);
    if !(o.exact() || o.close()) {
        return None;
    }
    let next = o.features.iter().filter_map(|f| f.get_str("id")?.strip_prefix('F')?.parse::<usize>().ok()).max().unwrap_or(0) + 1;
    let first = &t.features[p];
    let regions: Vec<Json> = late.iter().map(|&k| Json::Num((k + 1) as f64)).collect();
    let n = o.features.len();
    o.features.push(Obj::new().put("type", "importBody").put("id", format!("F{next}").as_str()).put("name", first.name.as_str()).put("format", "sldprt").put("blob", "").put("replace", false).put("regions", Json::Arr(regions)).build());
    for f in t.features[p..].iter().filter(|f| classify(f) != Class::Skip && is_late(f)) {
        let faces = t.tags.iter().filter(|v| v.iter().any(|x| x.0 == f.id)).count();
        let (status, note, range) = if f.id == first.id {
            (Status::Rebuilt, format!("{} foreign bod{} of the file as they are (importBody of the file's regions, beside the bodies built so far)", late.len(), if late.len() == 1 { "y" } else { "ies" }), (n, n + 1))
        } else if faces > 0 {
            (Status::Skipped, "its faces are faces of the foreign bodies: already part of them as imported".to_string(), (n + 1, n + 1))
        } else {
            (Status::Skipped, "no faces on the final body".to_string(), (n + 1, n + 1))
        };
        o.steps.push(Step { sw_id: f.id, name: f.name.clone(), kind: f.kind.clone(), faces, status, note });
        o.ranges.push(range);
    }
    // (the comparison was made on the part's own bodies; the foreign ones are the file's on both sides)
    if let Some(v) = o.verify.as_mut() {
        let extra = ck_topo::mass::mass_props(t.body).volume - ck_topo::mass::mass_props(&own).volume;
        v.vol_orig += extra;
        v.vol_new += extra;
    }
    o.body = None;
    if after {
        o.notes.push(format!("the part's own bodies rebuild from its own features; the foreign bodies the file brings in at its listed feature {} ({} region(s) of the file) follow after them as one importBody (the same bodies, not the file's order)", p + 1, late.len()));
    } else {
        o.notes.push(format!("the part's own bodies rebuild from its first {p} listed feature(s); the foreign bodies brought in after them ({} region(s) of the file) follow as one importBody", late.len()));
    }
    Some(o)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feat(id: i64, kind: &str, name: &str) -> SwFeature {
        SwFeature { id, name: name.into(), kind: kind.into(), dims: vec![] }
    }

    #[test]
    fn a_part_falls_in_two_where_only_foreign_bodies_follow() {
        let ids = |r: std::ops::Range<u32>| r.map(FaceId).collect::<Vec<_>>();
        // a plate (6 faces), an imported body (4 faces) and a pattern's copy of it (4 faces)
        let mut tags: Vec<Vec<(i64, i64)>> = vec![vec![(1, 74)]; 6];
        tags.extend(vec![vec![(3, 55)]; 4]);
        tags.extend(vec![vec![(5, 57)]; 4]);
        let parts = vec![ids(0..6), ids(6..10), ids(10..14)];
        let mut fs = vec![feat(1, "Boss-Extrude", "Boss-Extrude1"), feat(2, "Sketch", "Sketch2"), feat(3, "Imported", "Nut"), feat(4, "Concentric", "Concentric1"), feat(5, "LPattern", "LPattern1")];
        assert_eq!(split(&fs, &tags, &parts), Some((2, vec![1, 2])));
        // a later cut that leaves a face on the plate alone: one of the part's own steps, read back with the earlier ones
        fs.push(feat(6, "Cut-Extrude", "Cut-Extrude1"));
        let mut cut = tags.clone();
        cut[0] = vec![(6, 83)];
        assert_eq!(split(&fs, &cut, &parts), Some((2, vec![1, 2])));
        // (the mate has no faces and stays in the list: nothing reads it)
        assert_eq!(own_features(&fs, 2).iter().map(|f| f.id).collect::<Vec<_>>(), vec![1, 2, 4, 6]);
        // a later cut that also leaves a face on a foreign body: that body is no longer the file's region as imported
        cut[7] = vec![(6, 83)];
        assert_eq!(split(&fs, &cut, &parts), None);
        // a later step that left its tag on a face of the plate beside the plate's own (a mirror across it)
        fs.pop();
        let mut shared = tags.clone();
        shared[0].push((5, 57));
        assert_eq!(split(&fs, &shared, &parts), None);
        // nothing of the part's own before the imported body: the usual imported start, not this
        assert_eq!(split(&fs[2..], &tags[6..], &[ids(0..4), ids(4..8)]), None);
    }
}
