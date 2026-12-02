//! Probe (env-gated, silent without `CK_F3D_PART_FILE`): regenerates a part document written by the corpus test
//! (`CK_F3D_PART`) up to each feature named in `CK_F3D_UPTO` (comma-separated ids) and prints the body names and errors.

#[test]
fn body_names_along_a_part() {
    let Ok(path) = std::env::var("CK_F3D_PART_FILE") else { return };
    let text = std::fs::read_to_string(path).expect("reads");
    let part: serde_json::Value = serde_json::from_str(&text).expect("json");
    let ids: Vec<String> = std::env::var("CK_F3D_UPTO").unwrap_or_default().split(',').map(str::to_owned).collect();
    let features = part["features"].as_array().cloned().unwrap_or_default();
    for id in ids {
        let Some(end) = features.iter().position(|f| f["id"].as_str() == Some(id.as_str())) else { continue };
        let mut p = part.clone();
        p["features"] = serde_json::Value::Array(features[..=end].to_vec());
        let body = ck_f3d_features::guard::regenerate_body(&p);
        let (_, errors) = ck_f3d_features::guard::regenerate(&p).unwrap_or((None, vec![]));
        let names: Vec<String> = body.as_ref().map(|b| b.lump_ids().map(|l| b.lump(l).name.clone().unwrap_or_else(|| "-".into())).collect()).unwrap_or_default();
        eprintln!("after {id}: bodies {names:?} errors {errors:?}");
    }
}
