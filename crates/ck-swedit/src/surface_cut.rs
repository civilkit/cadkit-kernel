//! Cut With Surface (a SolidWorks feature that takes off all of a body on one side of a surface body).
//!
//! The surface itself is not in the file's solids, but where the cut went through the material it left a face on it. One flat
//! or round face is the side of an extruded cut, or the turned one of a revolved cut, that runs past the body at its open ends;
//! whether it takes off what the file's feature did is for the check against the file's solid after it to say.

use crate::{draft, revolve, Cx};
use ck_recog::model::Kind;
use ck_sldprt::meta::SwFeature;
use ck_topo::body::FaceId;

pub fn rebuild(cx: &mut Cx, f: &SwFeature, faces: &[FaceId]) -> Result<String, String> {
    if faces.is_empty() || faces.iter().any(|&g| matches!(cx.m.kind(g), Kind::Other(_))) {
        return Err("a cut with a free-form surface".into());
    }
    let (ids, nfeat, nnotes, names) = (cx.tree.ids.0, cx.tree.feats.len(), cx.notes.len(), cx.names.clone());
    let plain = match draft::plain_or_drafted(cx, f, faces, true) {
        Ok(note) => return Ok(format!("a cut with a surface, as an extruded cut: {note}")),
        Err(e) => e,
    };
    cx.tree.ids.0 = ids;
    cx.tree.feats.truncate(nfeat);
    cx.notes.truncate(nnotes);
    cx.names = names;
    revolve::revolve(cx, f, faces, true).map(|note| format!("a cut with a surface, as a revolved cut: {note}")).map_err(|e| format!("as an extruded cut: {plain}; as a revolved cut: {e}"))
}
