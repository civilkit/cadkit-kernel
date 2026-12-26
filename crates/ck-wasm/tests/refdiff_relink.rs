//! `refDiff` on a sketch redrawn with new curve ids: what is followed, and what is left alone because following it
//! would be a guess (ties, split, merged and removed edges, another drawing).

use ck_json::Json;

fn call(msg: &str) -> Json {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    let j = ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap();
    assert_eq!(j.get("ok"), Some(&Json::Bool(true)), "{}", ck_json::to_string(&j));
    j.get("result").unwrap().clone()
}

/// A sketch `F1` from `(line id, from, to)`; equal positions share a point.
fn sketch(lines: &[(&str, [f64; 2], [f64; 2])]) -> String {
    let mut pts: Vec<[f64; 2]> = vec![];
    let mut at = |p: [f64; 2]| {
        pts.iter().position(|q| *q == p).unwrap_or_else(|| {
            pts.push(p);
            pts.len() - 1
        })
    };
    let ents: Vec<String> = lines
        .iter()
        .map(|(id, a, b)| {
            let c = if id.starts_with("ax") || id.starts_with("zx") { r#","construction":true"# } else { "" };
            format!(r#"{{"type":"line","id":"{id}","p1":"p{}","p2":"p{}"{c}}}"#, at(*a), at(*b))
        })
        .collect();
    let pts: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p[0], p[1])).collect();
    format!(r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, pts.join(","), ents.join(","))
}

/// A closed polygon through `p`, its edges named by `ids`.
fn poly(ids: &[&str], p: &[[f64; 2]]) -> String {
    assert_eq!(ids.len(), p.len());
    sketch(&(0..p.len()).map(|i| (ids[i], p[i], p[(i + 1) % p.len()])).collect::<Vec<_>>())
}

fn part(sketch: &str, rest: &str) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{sketch},{rest}]}}"#)
}

/// A 10 deep prism, opened at the side faces `open`.
fn shelled(sketch: &str, open: &[&str]) -> String {
    let faces: Vec<String> = open.iter().map(|e| format!(r#""F2.S.{e}""#)).collect();
    part(sketch, &format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},{{"type":"shell","id":"F3","faces":[{}],"thickness":1}}"#, faces.join(",")))
}

fn diff(base: &str, new: &str) -> Json {
    call(&format!(r#"{{"type":"refDiff","base":{base},"part":{new},"repair":true}}"#))
}

fn repairs(r: &Json) -> Vec<(String, String, String)> {
    let text = |j: &Json| j.as_str().map(String::from).unwrap_or_else(|| ck_json::to_string(j));
    r.get_arr("repairs").unwrap().iter().map(|x| (x.get_str("feature").unwrap().into(), text(x.get("from").unwrap()), text(x.get("to").unwrap()))).collect()
}

fn warnings(r: &Json) -> &[Json] {
    r.get_arr("warnings").unwrap()
}

fn volume(part: &Json) -> f64 {
    let r = call(&format!(r#"{{"type":"regen","tag":"v","part":{}}}"#, ck_json::to_string(part)));
    assert_eq!(r.get_arr("errors").map_or(0, |e| e.len()), 0, "{}", ck_json::to_string(&r));
    call(r#"{"type":"massProps","tag":"v"}"#).get_f64("volume").unwrap()
}

fn assert_left_alone(r: &Json) {
    assert_eq!(repairs(r), vec![], "{}", ck_json::to_string(r));
    assert!(!warnings(r).is_empty(), "{}", ck_json::to_string(r));
    for w in warnings(r) {
        assert!(w.get("suggest").is_none(), "{}", ck_json::to_string(w));
    }
}

const RECT: [[f64; 2]; 4] = [[0., 0.], [40., 0.], [40., 20.], [0., 20.]];
const OLD: [&str; 4] = ["e1", "e2", "e3", "e4"];
const NEW: [&str; 4] = ["e5", "e6", "e7", "e8"];

fn scaled(p: &[[f64; 2]], sx: f64, sy: f64) -> Vec<[f64; 2]> {
    p.iter().map(|q| [q[0] * sx, q[1] * sy]).collect()
}

#[test]
fn a_resized_redraw_is_followed_to_the_same_side() {
    for (sx, sy) in [(1.15, 1.15), (1.4, 1.4), (0.5, 3.0)] {
        let p = scaled(&RECT, sx, sy);
        let base = shelled(&poly(&OLD, &RECT), &["e2"]);
        // drawn starting from another corner: the ids go round in another order
        let new = poly(&["e7", "e8", "e5", "e6"], &p);
        let r = diff(&base, &shelled(&new, &["e2"]));
        assert_eq!(repairs(&r), vec![("F3".into(), "F2.S.e2".into(), "F2.S.e8".into())], "{}", ck_json::to_string(&r));
        assert_eq!(warnings(&r)[0].get_str("code"), Some("referenceLost"));
        assert_eq!(warnings(&r)[0].get("suggest").unwrap().get_str("id"), Some("F2.S.e8"));
        let want = volume(&ck_json::parse(&shelled(&poly(&OLD, &p), &["e2"])).unwrap());
        let got = volume(r.get("repaired").unwrap());
        assert!((got - want).abs() < 1e-6 * want, "{got} {want}");
    }
}

#[test]
fn a_square_is_followed_by_position() {
    let square = [[0., 0.], [20., 0.], [20., 20.], [0., 20.]];
    let r = diff(&shelled(&poly(&OLD, &square), &["e3"]), &shelled(&poly(&NEW, &scaled(&square, 1.4, 1.4)), &["e3"]));
    assert_eq!(repairs(&r), vec![("F3".into(), "F2.S.e3".into(), "F2.S.e7".into())]);
}

#[test]
fn a_split_edge_is_not_followed() {
    let base = shelled(&poly(&OLD, &RECT), &["e1"]);
    let split = poly(&["e5", "e9", "e6", "e7", "e8"], &[[0., 0.], [15., 0.], [40., 0.], [40., 20.], [0., 20.]]);
    assert_left_alone(&diff(&base, &shelled(&split, &["e1"])));
}

#[test]
fn merged_edges_are_not_followed() {
    let five = [[0., 0.], [15., 0.], [40., 0.], [40., 20.], [0., 20.]];
    let base = shelled(&poly(&["e1", "e9", "e2", "e3", "e4"], &five), &["e9"]);
    assert_left_alone(&diff(&base, &shelled(&poly(&NEW, &RECT), &["e9"])));
}

#[test]
fn a_removed_edge_is_not_given_to_the_face_that_looks_most_like_it() {
    // the chamfered corner goes: the slope e9 has no successor, and e2's face must not be taken for it
    let five = [[0., 0.], [40., 0.], [40., 12.], [32., 20.], [0., 20.]];
    let base = shelled(&poly(&["e1", "e2", "e9", "e3", "e4"], &five), &["e2"]);
    assert_left_alone(&diff(&base, &shelled(&poly(&NEW, &RECT), &["e2"])));
}

#[test]
fn another_drawing_is_not_followed() {
    // a step that moves from the right end to the left one
    let ids = ["e1", "e2", "e3", "e4", "e5", "e6"];
    let right = [[0., 0.], [40., 0.], [40., 10.], [30., 10.], [30., 20.], [0., 20.]];
    let left = [[0., 0.], [40., 0.], [40., 20.], [10., 20.], [10., 10.], [0., 10.]];
    let base = shelled(&poly(&ids, &right), &["e2"]);
    let new = poly(&["n1", "n2", "n3", "n4", "n5", "n6"], &left);
    assert_left_alone(&diff(&base, &shelled(&new, &["e2"])));
}

#[test]
fn ids_that_now_mean_another_curve_stop_the_match() {
    let base = shelled(&poly(&OLD, &RECT), &["e1"]);
    // e3 and e4 are used again, for other sides
    let r = diff(&base, &shelled(&poly(&["e3", "e4", "e5", "e6"], &RECT), &["e1"]));
    assert_left_alone(&r);
}

/// A tube: the rectangle x 10..20, y 0..30 turned about the line x = 0.
fn turned(axis: &[(&str, [f64; 2], [f64; 2])], named: &str, angle: f64) -> String {
    let p = [[10., 0.], [20., 0.], [20., 30.], [10., 30.]];
    let mut lines: Vec<(&str, [f64; 2], [f64; 2])> = (0..4).map(|i| (["s1", "s2", "s3", "s4"][i], p[i], p[(i + 1) % 4])).collect();
    lines.extend_from_slice(axis);
    part(&sketch(&lines), &format!(r#"{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"{named}","angle":{angle}}}"#))
}

const UP: ([f64; 2], [f64; 2]) = ([0., 0.], [0., 30.]);

#[test]
fn a_redrawn_axis_is_followed() {
    let base = turned(&[("ax1", UP.0, UP.1)], "ax1", 90.);
    let r = diff(&base, &turned(&[("ax2", UP.0, UP.1)], "ax1", 90.));
    assert_eq!(repairs(&r), vec![("F2".into(), "ax1".into(), "ax2".into())], "{}", ck_json::to_string(&r));
    assert!((volume(r.get("repaired").unwrap()) - volume(&ck_json::parse(&base).unwrap())).abs() < 1e-6);
}

#[test]
fn two_axes_on_one_place_are_a_tie() {
    let base = turned(&[("ax1", UP.0, UP.1)], "ax1", 360.);
    // the old axis drawn twice, and one more removed line so that there are as many as before
    let two = [("ax1", UP.0, UP.1), ("zx1", UP.0, UP.1)];
    let base2 = turned(&two, "ax1", 360.);
    let r = diff(&base2, &turned(&[("ax2", UP.0, UP.1), ("zx2", UP.0, UP.1)], "ax1", 360.));
    assert_eq!(repairs(&r), vec![], "{}", ck_json::to_string(&r));
    let w = &warnings(&r)[0];
    assert!(w.get("suggest").is_none());
    let tied: Vec<&str> = w.get_arr("tied").unwrap().iter().map(|t| t.get_str("id").unwrap()).collect();
    assert_eq!(tied, ["ax2", "zx2"]);
    // one axis redrawn as two: the number of curves differs, nothing is matched
    assert_eq!(repairs(&diff(&base, &turned(&[("ax2", UP.0, UP.1), ("zx2", UP.0, UP.1)], "ax1", 360.))), vec![]);
}

#[test]
fn an_axis_drawn_the_other_way_only_follows_a_full_turn() {
    let back = [("ax2", UP.1, UP.0)];
    let r = diff(&turned(&[("ax1", UP.0, UP.1)], "ax1", 360.), &turned(&back, "ax1", 360.));
    assert_eq!(repairs(&r), vec![("F2".into(), "ax1".into(), "ax2".into())], "{}", ck_json::to_string(&r));
    // part of a turn would sweep the other way
    let r = diff(&turned(&[("ax1", UP.0, UP.1)], "ax1", 90.), &turned(&back, "ax1", 90.));
    assert_left_alone(&r);
}

/// Offered, never followed: no repair, no `suggest`, and the one match in `tied`.
fn assert_offered(r: &Json, face: &str) {
    assert_left_alone(r);
    let tied: Vec<&str> = warnings(r)[0].get_arr("tied").unwrap_or(&[]).iter().filter_map(|t| t.get_str("id")).collect();
    assert_eq!(tied, [face], "{}", ck_json::to_string(r));
}

/// A `w` x 20 plate with round holes, opened at the face `named`.
fn holed(w: f64, holes: &[(&str, [f64; 2], f64)], ids: &[&str; 4], named: &str) -> String {
    let p = [[0., 0.], [w, 0.], [w, 20.], [0., 20.]];
    let mut pts: Vec<String> = p.iter().enumerate().map(|(i, q)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, q[0], q[1])).collect();
    let mut es: Vec<String> = (0..4).map(|i| format!(r#"{{"type":"line","id":"{}","p1":"p{i}","p2":"p{}"}}"#, ids[i], (i + 1) % 4)).collect();
    for (i, (id, c, rr)) in holes.iter().enumerate() {
        pts.push(format!(r#"{{"id":"c{i}","x":{},"y":{}}}"#, c[0], c[1]));
        es.push(format!(r#"{{"type":"circle","id":"{id}","c":"c{i}","r":{rr}}}"#));
    }
    shelled(&format!(r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, pts.join(","), es.join(",")), &[named])
}

#[test]
fn a_deleted_hole_is_not_given_to_a_different_one() {
    let base = holed(40., &[("h1", [8., 8.], 2.)], &OLD, "h1");
    assert_offered(&diff(&base, &holed(40., &[("h2", [30., 12.], 7.)], &OLD, "h1")), "F2.S.h2");
    // in the same place but another size, beside sides that did not move
    assert_offered(&diff(&base, &holed(40., &[("h2", [8., 8.], 7.)], &OLD, "h1")), "F2.S.h2");
    // the whole plate and its hole resized together is followed
    let r = diff(&base, &holed(60., &[("h2", [12., 8.], 2.)], &NEW, "h1"));
    assert_eq!(repairs(&r), vec![("F3".into(), "F2.S.h1".into(), "F2.S.h2".into())], "{}", ck_json::to_string(&r));
}

#[test]
fn a_mirrored_trapezoid_does_not_move_a_reference_to_the_other_slope() {
    let a = [[0., 0.], [40., 0.], [30., 20.], [5., 20.]];
    let m = [[0., 0.], [40., 0.], [35., 20.], [10., 20.]];
    assert_offered(&diff(&shelled(&poly(&OLD, &a), &["e2"]), &shelled(&poly(&NEW, &m), &["e2"])), "F2.S.e6");
}

#[test]
fn holes_that_move_among_one_another_are_not_followed() {
    let base = holed(60., &[("h1", [5., 8.], 2.), ("h2", [30., 12.], 2.)], &OLD, "h1");
    // mirrored: the order along x flips between the two holes
    let mirrored = holed(60., &[("k1", [55., 8.], 2.), ("k2", [30., 12.], 2.)], &NEW, "h1");
    assert_left_alone(&diff(&base, &mirrored));
    let shifted = holed(60., &[("k1", [30., 8.], 2.), ("k2", [55., 12.], 2.)], &NEW, "h1");
    assert_offered(&diff(&base, &shifted), "F2.S.k1");
}

/// A U channel along z with a rib across it, wall to wall at mid height of the extrusion, and a sketch on the side of
/// the rib named `on`. The rib line `lines` runs between the points `a` and `b` (`m` half way).
fn ribbed(lines: &str, on: &str) -> String {
    let u = poly(&["u1", "u2", "u3", "u4", "u5", "u6", "u7", "u8"], &[[0., 0.], [40., 0.], [40., 20.], [36., 20.], [36., 4.], [4., 4.], [4., 20.], [0., 20.]]);
    part(
        &u,
        &format!(
            r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}},{{"type":"plane","id":"P","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":15}},{{"type":"sketch","id":"F3","plane":{{"kind":"feature","id":"P"}},"points":[{{"id":"a","x":4,"y":12}},{{"id":"b","x":36,"y":12}},{{"id":"m","x":20,"y":12}}],"entities":[{lines}],"constraints":[]}},{{"type":"rib","id":"F4","sketch":"F3","thickness":2}},{{"type":"sketch","id":"F5","plane":{{"kind":"face","id":"{on}"}},"points":[],"entities":[],"constraints":[]}}"#
        ),
    )
}

#[test]
fn the_side_of_a_rib_follows_its_curve_only_when_drawn_the_same_way() {
    let line = |id: &str, a: &str, b: &str| format!(r#"{{"type":"line","id":"{id}","p1":"{a}","p2":"{b}"}}"#);
    let base = ribbed(&line("e1", "a", "b"), "F4.S.e1r");
    // the fixture builds, so the named face exists
    volume(&ck_json::parse(&base).unwrap());
    let r = diff(&base, &ribbed(&line("e2", "a", "b"), "F4.S.e1r"));
    assert_eq!(repairs(&r), vec![("F5".into(), "F4.S.e1r".into(), "F4.S.e2r".into())], "{}", ck_json::to_string(&r));
    volume(r.get("repaired").unwrap());
    // drawn from the other end: which side is `l` and which `r` may have changed, so it is only offered
    assert_offered(&diff(&base, &ribbed(&line("e2", "b", "a"), "F4.S.e1r")), "F4.S.e2r");
    // cut in two
    let cut = format!("{},{}", line("e2", "a", "m"), line("e3", "m", "b"));
    assert_left_alone(&diff(&base, &ribbed(&cut, "F4.S.e1r")));
}

#[test]
fn many_curves_on_one_place_list_only_a_few() {
    let many = |p: &str| {
        let ids: Vec<String> = (0..40).map(|i| format!("{p}{i:02}")).collect();
        let mut lines = vec![("s1", [10., 0.], [20., 0.]), ("s2", [20., 0.], [20., 30.]), ("s3", [20., 30.], [10., 30.]), ("s4", [10., 30.], [10., 0.])];
        lines.extend(ids.iter().map(|id| (id.as_str(), UP.0, UP.1)));
        part(&sketch(&lines), &format!(r#"{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax00","angle":360}}"#))
    };
    let r = diff(&many("ax"), &many("zx"));
    assert_eq!(repairs(&r), vec![], "{}", ck_json::to_string(&r));
    assert_eq!(warnings(&r)[0].get_arr("tied").unwrap().len(), 8);
}

/// A 40 x 20 x 10 plate, a second sketch `F3` of loops cut through it, and a fillet on the top edge of the cut face
/// `named`, picked at `at`.
fn drilled(loops: &[Loop], named: &str, at: [f64; 2]) -> String {
    let mut pts: Vec<String> = vec![];
    let mut es: Vec<String> = vec![];
    let mut point = |p: [f64; 2]| {
        let id = format!("q{}", pts.len());
        pts.push(format!(r#"{{"id":"{id}","x":{},"y":{}}}"#, p[0], p[1]));
        id
    };
    for l in loops {
        match *l {
            Loop::Hole(id, c, r) => es.push(format!(r#"{{"type":"circle","id":"{id}","c":"{}","r":{r}}}"#, point(c))),
            // the lines `<id>1` (bottom) to `<id>4` (left)
            Loop::Slot(id, [x, y], [w, h]) => {
                let q = [[x, y], [x + w, y], [x + w, y + h], [x, y + h]].map(&mut point);
                es.extend((0..4).map(|i| format!(r#"{{"type":"line","id":"{id}{}","p1":"{}","p2":"{}"}}"#, i + 1, q[i], q[(i + 1) % 4])));
            }
        }
    }
    part(
        &poly(&OLD, &RECT),
        &format!(
            r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},{{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":10,"flip":true}},{{"type":"fillet","id":"F5","radius":0.5,"edges":[{{"faces":["F2.C1","{named}"],"at":[{},{},10]}}]}}"#,
            pts.join(","),
            es.join(","),
            at[0],
            at[1]
        ),
    )
}

#[derive(Clone, Copy)]
enum Loop {
    Hole(&'static str, [f64; 2], f64),
    Slot(&'static str, [f64; 2], [f64; 2]),
}
use Loop::{Hole, Slot};

/// The fixture builds, and the redraw is neither followed nor suggested.
fn assert_not_moved(old: &[Loop], new: &[Loop], named: &str, at: [f64; 2]) -> Json {
    let base = drilled(old, named, at);
    volume(&ck_json::parse(&base).unwrap());
    let r = diff(&base, &drilled(new, named, at));
    assert_left_alone(&r);
    r
}

#[test]
fn a_lone_hole_is_followed_only_to_the_same_place() {
    let r = assert_not_moved(&[Hole("h1", [8., 8.], 2.)], &[Hole("h2", [30., 12.], 5.)], "F4.S.h1", [10., 8.]);
    assert!(warnings(&r)[0].get_arr("tied").is_some(), "{}", ck_json::to_string(&r));
    let base = drilled(&[Hole("h1", [8., 8.], 2.)], "F4.S.h1", [10., 8.]);
    let r = diff(&base, &drilled(&[Hole("h2", [8., 8.], 2.)], "F4.S.h1", [10., 8.]));
    assert_eq!(repairs(&r).len(), 1, "{}", ck_json::to_string(&r));
    volume(r.get("repaired").unwrap());
}

#[test]
fn one_hole_of_two_deleted_and_another_drawn_is_not_followed() {
    let (a, b) = (Hole("h1", [8., 8.], 2.), Hole("h2", [30., 12.], 2.));
    assert_not_moved(&[a, b], &[b, Hole("h3", [3., 3.], 2.)], "F4.S.h1", [10., 8.]);
    assert_not_moved(&[a, b], &[a, Hole("h3", [36., 17.], 2.)], "F4.S.h2", [32., 12.]);
}

#[test]
fn three_holes_resized_together_are_followed() {
    // three values on each axis: the one move means something
    let old = [Hole("h1", [8., 6.], 2.), Hole("h2", [20., 10.], 2.), Hole("h3", [32., 14.], 2.)];
    let new = [Hole("k1", [9., 7.], 2.), Hole("k2", [19., 10.], 2.), Hole("k3", [29., 13.], 2.)];
    let r = diff(&drilled(&old, "F4.S.h1", [10., 6.]), &drilled(&new, "F4.S.h1", [11., 7.]));
    let to: Vec<String> = repairs(&r).into_iter().map(|x| x.2).collect();
    assert_eq!(to.len(), 1, "{}", ck_json::to_string(&r));
    assert!(to[0].contains("F4.S.k1"), "{to:?}");
}

#[test]
fn a_deleted_and_a_new_slot_among_other_loops_are_not_exchanged() {
    let hole = Hole("h1", [34., 10.], 2.);
    let (a, b) = (Slot("a", [4., 4.], [4., 4.]), Slot("b", [16., 12.], [4., 4.]));
    let c = Slot("c", [2., 1.], [4., 2.]);
    let on_a = ("F4.S.a1", [6., 4.]);
    assert_not_moved(&[a, hole], &[Slot("n", [20., 12.], [6., 4.]), hole], on_a.0, on_a.1);
    assert_not_moved(&[a, b], &[b, c], on_a.0, on_a.1);
    assert_not_moved(&[a, b], &[a, c], "F4.S.b1", [18., 12.]);
    assert_not_moved(&[a, b, hole], &[b, c, hole], on_a.0, on_a.1);
}

#[test]
fn a_rectangle_whose_width_and_height_swapped_is_only_offered() {
    let tall = [[0., 0.], [20., 0.], [20., 40.], [0., 40.]];
    assert_offered(&diff(&shelled(&poly(&OLD, &RECT), &["e1"]), &shelled(&poly(&NEW, &tall), &["e1"])), "F2.S.e5");
    // the same turn with a resize
    assert_offered(&diff(&shelled(&poly(&OLD, &RECT), &["e1"]), &shelled(&poly(&NEW, &scaled(&tall, 1.3, 1.3)), &["e1"])), "F2.S.e5");
}

#[test]
fn a_resized_profile_takes_its_axis_along() {
    // the axis is a lone line, but the closed profile spans both axes
    let base = turned(&[("ax1", UP.0, UP.1)], "ax1", 360.);
    let p = [[15., 0.], [30., 0.], [30., 45.], [15., 45.]];
    let mut lines: Vec<(&str, [f64; 2], [f64; 2])> = (0..4).map(|i| (["n1", "n2", "n3", "n4"][i], p[i], p[(i + 1) % 4])).collect();
    lines.push(("ax2", [0., 0.], [0., 45.]));
    let new = part(&sketch(&lines), r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax1","angle":360}"#);
    let r = diff(&base, &new);
    assert_eq!(repairs(&r), vec![("F2".into(), "ax1".into(), "ax2".into())], "{}", ck_json::to_string(&r));
}

#[test]
fn radii_that_did_not_scale_alike_are_not_followed() {
    let base = holed(40., &[("h1", [8., 8.], 2.), ("h2", [30., 12.], 4.)], &OLD, "h2");
    // the smaller hole kept its size, the larger one did not
    assert_offered(&diff(&base, &holed(40., &[("k1", [8., 8.], 2.), ("k2", [30., 12.], 7.)], &NEW, "h2")), "F2.S.k2");
}

#[test]
fn an_id_used_again_stops_the_match() {
    // e4 is now the right side and e3 stays: the bottom alone would still find its successor
    let base = shelled(&poly(&OLD, &RECT), &["e1"]);
    assert_left_alone(&diff(&base, &shelled(&poly(&["e5", "e4", "e3", "e6"], &RECT), &["e1"])));
}

#[test]
fn a_face_that_became_another_kind_is_not_suggested() {
    // the same redraw, and the extrusion became a quarter turn: the side at x = 20 is a cylinder now
    let p = [[10., 0.], [20., 0.], [20., 30.], [10., 30.]];
    let doc = |ids: [&str; 4], feature: &str| {
        let mut lines: Vec<(&str, [f64; 2], [f64; 2])> = (0..4).map(|i| (ids[i], p[i], p[(i + 1) % 4])).collect();
        lines.push(("ax", UP.0, UP.1));
        part(&sketch(&lines), &format!(r#"{feature},{{"type":"shell","id":"F3","faces":["F2.S.s2"],"thickness":1}}"#))
    };
    let base = doc(["s1", "s2", "s3", "s4"], r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#);
    let new = doc(["t1", "t2", "t3", "t4"], r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":90}"#);
    assert_left_alone(&diff(&base, &new));
}

#[test]
fn nothing_is_suggested_behind_a_failed_feature_after_a_redraw() {
    // F4's face (the top cap, F3.C1) belongs to F3, a slightly taller boss on the same outline, which no longer builds:
    // the plate's own top is the one face left like it
    let boss = poly(&["b1", "b2", "b3", "b4"], &RECT).replace("\"F1\"", "\"G\"");
    let doc = |sketch: &str, depth: u32| {
        part(
            sketch,
            &format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},{boss},{{"type":"extrude","id":"F3","op":"add","sketch":"G","end":"blind","depth":{depth}}},{{"type":"shell","id":"F4","faces":["F3.C1"],"thickness":1}}"#),
        )
    };
    volume(&ck_json::parse(&doc(&poly(&OLD, &RECT), 11)).unwrap());
    let r = diff(&doc(&poly(&OLD, &RECT), 11), &doc(&poly(&NEW, &RECT), 0));
    assert_left_alone(&r);
    assert_eq!(warnings(&r)[0].get_arr("candidates").map(|c| c.len()), Some(1), "{}", ck_json::to_string(&r));
}

#[test]
fn a_row_of_holes_shifted_by_one_pitch_is_not_followed() {
    let old = [Hole("h1", [8., 4.], 2.), Hole("h2", [16., 8.], 2.), Hole("h3", [24., 12.], 2.)];
    let new = [Hole("k1", [16., 8.], 2.), Hole("k2", [24., 12.], 2.), Hole("k3", [32., 16.], 2.)];
    // the first and second may be where they were; the third's own place is taken by a new hole
    for (named, at) in [("F4.S.h1", [10., 4.]), ("F4.S.h2", [18., 8.]), ("F4.S.h3", [26., 12.])] {
        assert_not_moved(&old, &new, named, at);
    }
}

#[test]
fn a_row_of_slots_shifted_by_one_pitch_is_not_followed() {
    let slot = |id, x| Slot(id, [x, 4.], [4., 4.]);
    let (old, new) = ([slot("a", 4.), slot("b", 14.)], [slot("c", 14.), slot("d", 24.)]);
    // the sides that run up and down: each may be the slot that is still there
    assert_not_moved(&old, &new, "F4.S.a4", [4., 6.]);
    assert_not_moved(&old, &new, "F4.S.b4", [14., 6.]);
}
