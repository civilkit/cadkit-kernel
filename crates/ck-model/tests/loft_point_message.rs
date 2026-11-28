//! A loft to a point with guide curves is refused by design; the message says so (it used to ask for matching segment counts).
use ck_json::Json;
use ck_model::messages::Sev;
use ck_model::regen::FeatureError;

fn text(detail: &str) -> (String, String, Vec<String>) {
    let p = FeatureError::new("loftFailed").with("detail", Json::Str(detail.into())).wire_params(Sev::Error);
    let get = |k: &str| p.iter().find(|(n, _)| n == k).and_then(|(_, v)| v.as_str().map(str::to_string)).unwrap_or_default();
    let fields = p.iter().find(|(n, _)| n == "fields").and_then(|(_, v)| v.as_arr().map(|a| a.iter().filter_map(|x| x.as_str().map(str::to_string)).collect())).unwrap_or_default();
    (get("cause"), get("action"), fields)
}

#[test]
fn guide_curves_with_a_point_section_name_the_cause_and_the_way_out() {
    let (cause, action, fields) = text("guide curves are not supported with a point section");
    assert!(cause.contains("point") && cause.contains("guide"), "{cause}");
    assert!(action.contains("Remove the guide curves"), "{action}");
    assert!(!action.contains("segments"), "{action}");
    assert_eq!(fields, vec!["guides".to_string()]);
}

#[test]
fn a_point_in_the_middle_of_the_sections_is_named() {
    let (cause, _, _) = text("only the first and the last section can be a point");
    assert!(cause.contains("first or the last"), "{cause}");
}

#[test]
fn other_loft_failures_keep_the_segment_advice() {
    let (_, action, _) = text("section 2 has 3 segments, the first has 4");
    assert!(action.contains("same number of segments"), "{action}");
}
