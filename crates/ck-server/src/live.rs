//! Live drag requests (`liveSample`, `liveFrame`, ...): blended bodies between a few built ones (docs/live-path.md). They keep
//! their own state by path id and leave the tags alone.

use crate::session::{check_part, todo, Cx};
use ck_json::Json;

fn hook(ty: &str, cx: &mut Cx) -> Result<Json, String> {
    match cx.hooks.live {
        Some(h) => h(ty, cx),
        None => Err(todo(ty)),
    }
}

/// `{path, s, part, opts?}`: build `part` and keep its body as the sample at `s`.
pub fn sample(cx: &mut Cx) -> Result<Json, String> {
    check_part(cx.msg.get("part"))?;
    hook("liveSample", cx)
}

/// `{path, s}` -> the sample as a binary block.
pub fn export(cx: &mut Cx) -> Result<Json, String> {
    hook("liveExport", cx)
}

/// `{path, s, data}`: take a block another worker exported.
pub fn import(cx: &mut Cx) -> Result<Json, String> {
    hook("liveImport", cx)
}

/// `{path, s, mesh?, since?, props?}` -> the frame at `s`.
pub fn frame(cx: &mut Cx) -> Result<Json, String> {
    hook("liveFrame", cx)
}

/// `{path, lo, hi, s}` -> which samples to build next.
pub fn need(cx: &mut Cx) -> Result<Json, String> {
    hook("liveNeed", cx)
}

/// `{path}`: forget it.
pub fn close(cx: &mut Cx) -> Result<Json, String> {
    hook("liveClose", cx)
}
