//! `meshToFeatures`: a triangle mesh in, an editable feature list out (issue 10). Stateless, like `meshDecimate`.
//!
//! The chain: `meshToSolid` (weld, check, planar faces, analytic refit with cylinders, cones, spheres and tori), then
//! `recognize` (holes, prismatic extrude or revolve, blends left out and recorded as fillet / chamfer features), then the
//! recognised features are rebuilt and the result is accepted only when it is a faithful copy: the rebuilt volume within
//! `opts.volumeTol` (relative, default 0.01) of the mesh volume and at most `opts.maxUnexplained` (default 0.02) of the
//! solid's area left unexplained. A refusal says which test failed; nothing is invented.

use ck_json::{Json, Obj};
use ck_server::session::Cx;

pub fn reply(cx: &mut Cx) -> Result<Json, String> {
    Ok(run(cx.msg))
}

pub fn run(msg: &Json) -> Json {
    let opts = msg.get("opts");
    let g = |k: &str, d: f64| opts.and_then(|o| o.get_f64(k)).unwrap_or(d);
    let (vol_tol, max_unexplained) = (g("volumeTol", 0.01), g("maxUnexplained", 0.02));
    let name = msg.get_str("name").unwrap_or("mesh").to_string();
    let conv = match ck_mesh::request::run(msg) {
        Ok(c) => c,
        Err(r) => {
            let err = Json::Arr(vec![Json::Str("import".into()), ck_mesh::request::refusal_json(&r)]);
            return Obj::new().put("accepted", false).put("stage", "meshToSolid").put("errors", Json::Arr(vec![err])).build();
        }
    };
    let import = ck_mesh::request::report_json(&name, &conv.body, &conv.report);
    let mesh_volume = conv.report.mesh_volume.abs();
    let refuse = |stage: &str, why: String, extra: Vec<(&str, Json)>| {
        let mut o = Obj::new().put("accepted", false).put("stage", stage).put("reason", why.as_str()).put("import", import.clone()).put("errors", Json::Arr(vec![]));
        for (k, v) in extra {
            o = o.put(k, v);
        }
        o.build()
    };
    let apply = Obj::new().put("apply", true).build();
    let (rec, rebuilt) = ck_recog::request::run(&conv.body, &apply);
    let unexplained = rec.get_f64("unexplainedAreaFraction").unwrap_or(1.0);
    let features = rec.get("features").cloned().unwrap_or(Json::Arr(vec![]));
    let nfeat = features.as_arr().map_or(0, |a| a.len());
    let Some(rb) = rebuilt else {
        return refuse("recognize", "no editable features could be recognised on this solid (no extrude, revolve or hole structure was found)".into(), vec![("features", features), ("unexplainedAreaFraction", Json::Num(unexplained))]);
    };
    let rebuilt_volume = ck_topo::mass::mass_props(&rb).volume.abs();
    let rel = (rebuilt_volume - mesh_volume).abs() / mesh_volume.max(1e-12);
    let vols = Obj::new().put("mesh", mesh_volume).put("solid", conv.report.body_volume).put("rebuilt", rebuilt_volume).put("relativeError", rel).build();
    let accepted = rel <= vol_tol && unexplained <= max_unexplained && nfeat > 0;
    let mut o = Obj::new()
        .put("accepted", accepted)
        .put("features", features.clone())
        .put("volumes", vols)
        .put("unexplainedAreaFraction", unexplained)
        .put("verify", rec.get("verify").cloned().unwrap_or(Json::Null))
        .put("import", import.clone())
        .put("errors", Json::Arr(vec![]));
    if !accepted {
        let why = if rel > vol_tol {
            format!("the rebuilt part differs from the mesh by {:.3}% of its volume (limit {:.3}%)", rel * 100.0, vol_tol * 100.0)
        } else if unexplained > max_unexplained {
            format!("{:.1}% of the solid's surface is not explained by the recognised features (limit {:.1}%)", unexplained * 100.0, max_unexplained * 100.0)
        } else {
            "no features were recognised".into()
        };
        o = o.put("stage", "accept").put("reason", why.as_str());
    }
    o.build()
}
