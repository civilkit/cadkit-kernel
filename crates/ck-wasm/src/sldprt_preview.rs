//! `sldprtPreview`: what a SolidWorks part file shows before its geometry is read: the PNG thumbnail and the display
//! mesh the file stores (`ck_sldprt::display`). Only the container and the display list are read, never the Parasolid
//! transmit, so the answer takes milliseconds where `importSldprt` takes seconds. Stateless: no tag is read or written.
//!
//! Reply (docs/sldprt.md "Preview"; every key but `ok` and `notes` is optional):
//! `{ok, code?, reason?, thumbnail?: {mime, width, height, base64}, mesh?: {units: "mm", positions, indices, normals,
//! faces: [{label, first, count, area}], bbox: [min, max], triangles, vertices}, displayListVersion?, notes: [..], stale?}`.
//! `ok` says whether there is a mesh. A file without a display list answers `ok:false` with the reason (and the thumbnail
//! where it has one); only a request without `data`, or with data that is not base64, is an error reply.

use ck_json::{Json, Obj};
use ck_server::session::Cx;

pub fn reply(cx: &mut Cx) -> Result<Json, String> {
    let Some(data) = cx.msg.get_str("data") else { return Err("sldprtPreview: data (the .SLDPRT file as base64) is required".to_string()) };
    let bytes = crate::engine::base64_decode(data, "sldprtPreview")?;
    let pre = match ck_sldprt::display::preview(&bytes) {
        Ok(p) => p,
        Err(e) => return Ok(Obj::new().put("ok", false).put("code", e.code).put("reason", e.message.as_str()).put("notes", Json::Arr(vec![])).build()),
    };
    Ok(reply_of(&pre, cx.bufs))
}

/// The reply for a preview that was read: `ok` with the mesh, or `ok:false` with the code and reason of the mesh's refusal
/// (`display.*`, `limit.mesh`, ...); the thumbnail in both cases where the file has one.
pub fn reply_of(pre: &ck_sldprt::display::Preview, bufs: &mut ck_server::reply::Buffers) -> Json {
    let mut o = Obj::new().put("ok", pre.mesh.is_ok());
    if let Some(t) = &pre.thumbnail {
        o = o.put("thumbnail", Obj::new().put("mime", "image/png").put("width", t.width).put("height", t.height).put("base64", ck_text::base64_encode(&t.png)).build());
    }
    if let Some(v) = pre.dl_version {
        o = o.put("displayListVersion", v);
    }
    let mut notes: Vec<String> = vec![];
    match &pre.mesh {
        Err(e) => o = o.put("code", e.code).put("reason", e.message.as_str()),
        Ok(m) => {
            let areas = m.face_areas();
            let faces = m
                .faces
                .iter()
                .zip(&areas)
                .map(|(f, area)| {
                    let label = match (&f.surf_id, f.tag) {
                        (Some(s), tag) => {
                            let mut l = Obj::new().put("kind", "surfId").put("featureId", s.feature).put("local", s.local.map_or(Json::Null, |v| Json::Num(v as f64))).put("rep", s.kind.as_str()).put("text", s.text.as_str());
                            if let Some(t) = tag {
                                l = l.put("tag", t);
                            }
                            l.build()
                        }
                        (None, Some(t)) => Obj::new().put("kind", "tag").put("tag", t).build(),
                        (None, None) => Json::Null,
                    };
                    Obj::new().put("label", label).put("first", f.first).put("count", f.count).put("area", *area).build()
                })
                .collect();
            let b = m.bbox().unwrap_or([[0.0; 3]; 2]);
            let corner = |p: [f32; 3]| Json::Arr(p.iter().map(|&v| Json::Num(v as f64)).collect());
            let mesh = Obj::new()
                .put("units", "mm")
                .put("positions", bufs.f32(&m.positions))
                .put("indices", bufs.u32(&m.indices))
                .put("normals", bufs.f32(&m.normals))
                .put("faces", Json::Arr(faces))
                .put("bbox", Json::Arr(vec![corner(b[0]), corner(b[1])]))
                .put("triangles", m.triangles())
                .put("vertices", m.positions.len() / 3)
                .build();
            o = o.put("mesh", mesh);
            notes.push("a preview: the triangles SolidWorks stored when the file was saved (the configuration it was saved in), not the model; nothing can be measured or picked exactly on it".into());
            notes.push("bodies and colours are not told apart: every face of every body is in the one mesh".into());
        }
    }
    notes.extend(pre.check.notes.iter().cloned());
    o = o.put("notes", Json::Arr(notes.into_iter().map(Json::Str).collect()));
    if let Some(s) = &pre.check.stale {
        o = o.put("stale", s.as_str());
    }
    o.build()
}
