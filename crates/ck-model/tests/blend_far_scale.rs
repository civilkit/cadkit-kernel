//! Fillets and chamfers on far-pose and extreme-scale (`0.01x` and `1000x`) bodies:
//! `with_normalized` shifts to the origin and scales uniformly into nominal range (`diag ≈ 100`)
//! so tolerances stay scale-invariant, then maps the result back cleanly.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

fn box_fillet(center: [f64; 3], size: [f64; 3], r: f64) -> (Vec<String>, f64, usize) {
    let [cx, cy, cz] = center;
    let [sx, sy, sz] = size;
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"op":"newBody","body":"A","type":"box","center":[{cx},{cy},{cz}],"size":[{sx},{sy},{sz}],"id":"F1"}},
{{"type":"fillet","radius":{r},"edges":[{{"faces":["F1.C1","F1.S.e1"],"at":[{},{},{}]}}],"id":"F2"}}]}}"#,
        cx,
        cy - 0.5 * sy,
        cz + 0.5 * sz
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = res.errors.iter().map(|e| e.error.describe()).collect();
    let b = ex.body.as_ref().unwrap();
    assert!(ck_check::validate(b, 1e-6 * sx.max(sy).max(sz).max(1.0)).is_empty(), "invalid body");
    (errs, ck_topo::mass::mass_props(b).volume, b.num_lumps())
}

#[test]
fn fillet_far_pose_and_extreme_scales() {
    let pi = std::f64::consts::PI;
    // scale = 0.01 at far pose (100000, -200000, 50000)
    let (errs, v, lumps) = box_fillet([100_000.0, -200_000.0, 50_000.0], [0.6, 0.4, 0.25], 0.05);
    let want = 0.6 * 0.4 * 0.25 - (1.0 - pi * 0.25) * 0.05 * 0.05 * 0.6;
    assert!(errs.is_empty(), "far tiny fillet errors: {errs:?}");
    assert_eq!(lumps, 1);
    assert!((v - want).abs() < 1e-6 * want, "far tiny vol {v} vs {want}");

    // scale = 1000 at far pose
    let (errs, v, lumps) = box_fillet([100_000.0, -200_000.0, 50_000.0], [60_000.0, 40_000.0, 25_000.0], 5_000.0);
    let want = 60_000.0 * 40_000.0 * 25_000.0 - (1.0 - pi * 0.25) * 5_000.0 * 5_000.0 * 60_000.0;
    assert!(errs.is_empty(), "far huge fillet errors: {errs:?}");
    assert_eq!(lumps, 1);
    assert!((v - want).abs() < 1e-6 * want, "far huge vol {v} vs {want}");

    // scale = 1 at far pose
    let (errs, v, lumps) = box_fillet([100_000.0, -200_000.0, 50_000.0], [60.0, 40.0, 25.0], 5.0);
    let want = 60.0 * 40.0 * 25.0 - (1.0 - pi * 0.25) * 25.0 * 60.0;
    assert!(errs.is_empty(), "far nominal fillet errors: {errs:?}");
    assert_eq!(lumps, 1);
    assert!((v - want).abs() < 1e-6 * want, "far nominal vol {v} vs {want}");
}

#[test]
fn small_scale_fillets_never_return_invalid_body() {
    // Repro 1 (STATUS.md): L-bracket at 1/100 scale, fillet r=0.02 on all 6 top-outline edges
    let lbr = r#"{"format":"ck-part","version":1,"features":[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[
  {"id":"p1","x":0,"y":0},{"id":"p2","x":0.4,"y":0},{"id":"p3","x":0.4,"y":0.1},
  {"id":"p4","x":0.1,"y":0.1},{"id":"p5","x":0.1,"y":0.3},{"id":"p6","x":0,"y":0.3}
],"entities":[
  {"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},
  {"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p5"},
  {"id":"e5","type":"line","p1":"p5","p2":"p6"},{"id":"e6","type":"line","p1":"p6","p2":"p1"}
],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":0.1},
{"type":"fillet","id":"F3","radius":0.02,"edges":[
  {"faces":["F2.C1","F2.S.e1"],"at":[0.2,0,0.1]},
  {"faces":["F2.C1","F2.S.e2"],"at":[0.4,0.05,0.1]},
  {"faces":["F2.C1","F2.S.e3"],"at":[0.25,0.1,0.1]},
  {"faces":["F2.C1","F2.S.e4"],"at":[0.1,0.2,0.1]},
  {"faces":["F2.C1","F2.S.e5"],"at":[0.05,0.3,0.1]},
  {"faces":["F2.C1","F2.S.e6"],"at":[0,0.15,0.1]}
]}]}"#;
    let part = Part::from_json(&ck_json::parse(lbr).unwrap()).unwrap();
    let mut ex = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let b = ex.body.as_ref().unwrap();
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "lbr 0.01x returned invalid body: {issues:?} (errs={:?})", res.errors);

    // Repro 2 (STATUS.md): 0.04 x 0.02 x 0.01 box, one edge r = 0.009999
    let tiny = r#"{"format":"ck-part","version":1,"features":[
{"op":"newBody","body":"A","type":"box","center":[0.02,0.01,0.005],"size":[0.04,0.02,0.01],"id":"F1"},
{"type":"fillet","radius":0.009999,"edges":[{"faces":["F1.C1","F1.S.e1"],"at":[0.02,0.0,0.01]}],"id":"F2"}]}"#;
    let part = Part::from_json(&ck_json::parse(tiny).unwrap()).unwrap();
    let mut ex = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let b = ex.body.as_ref().unwrap();
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "tiny box r=0.009999 returned invalid body: {issues:?} (errs={:?})", res.errors);
}

#[test]
fn drafted_boss_far_pose_matches_origin_faces_and_volume() {
    let run_pose = |shift: [f64; 3]| {
        let [dx, dy, dz] = shift;
        let move_feat = if dx != 0.0 || dy != 0.0 || dz != 0.0 {
            format!(r#"{{"type":"moveBody","id":"F6","translate":[{dx},{dy},{dz}]}},"#)
        } else {
            String::new()
        };
        let src = format!(
            r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[
  {{"id":"p1","x":0,"y":0}},{{"id":"p2","x":60,"y":0}},{{"id":"p3","x":60,"y":60}},{{"id":"p4","x":0,"y":60}}
],"entities":[
  {{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},
  {{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}
],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{{"type":"plane","id":"F3","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":10}},
{{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[
  {{"id":"p1","x":20,"y":20}},{{"id":"p2","x":40,"y":20}},{{"id":"p3","x":40,"y":40}},{{"id":"p4","x":20,"y":40}}
],"entities":[
  {{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},
  {{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}
],"constraints":[]}},
{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":15,"draft":3}},
{move_feat}
{{"type":"fillet","id":"F9","radius":3,"edges":[
  {{"faces":["F5.S.e1","F5.S.e2"],"at":[{},{},{}]}},
  {{"faces":["F5.S.e2","F5.S.e3"],"at":[{},{},{}]}},
  {{"faces":["F5.S.e3","F5.S.e4"],"at":[{},{},{}]}},
  {{"faces":["F5.S.e4","F5.S.e1"],"at":[{},{},{}]}},
  {{"faces":["F2.C1","F5.S.e1"],"at":[{},{},{}]}},
  {{"faces":["F2.C1","F5.S.e2"],"at":[{},{},{}]}},
  {{"faces":["F2.C1","F5.S.e3"],"at":[{},{},{}]}},
  {{"faces":["F2.C1","F5.S.e4"],"at":[{},{},{}]}}
]}}]}}"#,
            40.0 + dx, 20.0 + dy, 17.5 + dz,
            40.0 + dx, 40.0 + dy, 17.5 + dz,
            20.0 + dx, 40.0 + dy, 17.5 + dz,
            20.0 + dx, 20.0 + dy, 17.5 + dz,
            30.0 + dx, 20.0 + dy, 10.0 + dz,
            40.0 + dx, 30.0 + dy, 10.0 + dz,
            30.0 + dx, 40.0 + dy, 10.0 + dz,
            20.0 + dx, 30.0 + dy, 10.0 + dz,
        );
        let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
        let mut ex = Brep::new();
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        assert!(res.errors.is_empty(), "shift {shift:?} errors: {:?}", res.errors);
        let b = ex.body.as_ref().unwrap();
        let issues = ck_check::validate(b, 1e-6);
        eprintln!("shift {shift:?}: faces={} vol={:.6} issues={issues:?}", b.num_faces(), ck_topo::mass::mass_props(b).volume);
        (b.num_faces(), ck_topo::mass::mass_props(b).volume, issues.len())
    };
    let (nf0, v0, i0) = run_pose([0.0, 0.0, 0.0]);
    let (nf1, v1, i1) = run_pose([100_000.0, -200_000.0, 50_000.0]);
    assert_eq!(i1, i0, "far-pose drafted boss issues {i1} != origin {i0}");
    assert_eq!(nf1, nf0, "far-pose drafted boss face count {nf1} != origin {nf0}");
    assert!((v1 - v0).abs() < 1e-6 * v0, "far-pose drafted boss volume {v1} != origin {v0}");
}

#[test]
fn vertex_chamfer_far_pose_and_small_scale_distance3() {
    // R2-1: vertex chamfer with feature-level `at` at a far pose must cut the requested corner, not the wrong one.
    let run_vc = |s: f64, shift: [f64; 3], corner: [f64; 3]| {
        let [dx, dy, dz] = shift;
        let [cx, cy, cz] = [corner[0] * s + dx, corner[1] * s + dy, corner[2] * s + dz];
        let move_feat = if dx != 0.0 || dy != 0.0 || dz != 0.0 {
            format!(r#"{{"type":"moveBody","id":"F3","translate":[{dx},{dy},{dz}]}},"#)
        } else {
            String::new()
        };
        let src = format!(
            r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[
  {{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"p3","x":{w},"y":{h}}},{{"id":"p4","x":0,"y":{h}}}
],"entities":[
  {{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},
  {{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}
],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{d}}},
{move_feat}
{{"type":"chamfer","id":"F4","chamferType":"vertex","distance":{d1},"distance2":{d2},"distance3":{d3},"at":[{cx},{cy},{cz}],"edges":[]}}]}}"#,
            w = 40.0 * s,
            h = 20.0 * s,
            d = 10.0 * s,
            d1 = 2.0 * s,
            d2 = 3.0 * s,
            d3 = 4.0 * s,
        );
        let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
        let mut ex = Brep::new();
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        assert!(res.errors.is_empty(), "s={s} shift={shift:?} errors={:?}", res.errors);
        let b = ex.body.as_ref().unwrap();
        assert!(ck_check::validate(b, 1e-6).is_empty(), "s={s} shift={shift:?} invalid");
        let mp = ck_topo::mass::mass_props(b);
        (mp.volume / (s * s * s), [
            (mp.com.x - dx) / s,
            (mp.com.y - dy) / s,
            (mp.com.z - dz) / s,
        ])
    };
    let (v_ref, c_ref) = run_vc(1.0, [0.0, 0.0, 0.0], [40.0, 10.0, 0.0]);
    assert!((v_ref - 7996.0).abs() < 1e-6, "origin vertex chamfer vol {v_ref}");

    // Far pose: must cut (40,10,0), NOT (40,0,0) -> centroid must match origin!
    let (v_far, c_far) = run_vc(1.0, [100_000.0, -200_000.0, 50_000.0], [40.0, 10.0, 0.0]);
    assert!((v_far - 7996.0).abs() < 1e-4, "far vertex chamfer vol {v_far}");
    for i in 0..3 {
        assert!((c_far[i] - c_ref[i]).abs() < 1e-4, "far vertex chamfer cut wrong corner: centroid {c_far:?} vs {c_ref:?}");
    }

    // R2-2: Small scale 0.01 and 0.001 -> distance3 must be scaled, giving vol/S^3 = 7996 (not 7999.98)!
    for s in [0.01, 0.001] {
        let (v_s, c_s) = run_vc(s, [0.0, 0.0, 0.0], [40.0, 10.0, 0.0]);
        assert!((v_s - 7996.0).abs() < 1e-3, "s={s} vertex chamfer vol/S^3 = {v_s}, expected 7996");
        for i in 0..3 {
            assert!((c_s[i] - c_ref[i]).abs() < 1e-3, "s={s} centroid {c_s:?} vs {c_ref:?}");
        }
    }
}

#[test]
fn variable_fillet_small_scale_radius_points_and_per_pick_radii() {
    // R2-3: variable fillet with feature `points: [{at: 0.5, radius: 3*S}]` and per-pick `points`/`radii`
    let run_vf = |s: f64, shift: [f64; 3], per_pick: bool| {
        let [dx, dy, dz] = shift;
        let move_feat = if dx != 0.0 || dy != 0.0 || dz != 0.0 {
            format!(r#"{{"type":"moveBody","id":"F3","translate":[{dx},{dy},{dz}]}},"#)
        } else {
            String::new()
        };
        let pick_extra = if per_pick {
            format!(r#","radii":[{r1},{r1}],"points":[{{"at":0.5,"radius":{rm}}}]"#, r1 = 1.0 * s, rm = 3.0 * s)
        } else {
            String::new()
        };
        let feat_points = if per_pick {
            String::new()
        } else {
            format!(r#","points":[{{"at":0.5,"radius":{rm}}}]"#, rm = 3.0 * s)
        };
        let src = format!(
            r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[
  {{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"p3","x":{w},"y":{h}}},{{"id":"p4","x":0,"y":{h}}}
],"entities":[
  {{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},
  {{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}
],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{d}}},
{move_feat}
{{"type":"fillet","id":"F4","filletType":"variable","radii":[{r1},{r1}]{feat_points},"edges":[
  {{"faces":["F2.C1","F2.S.e1"],"at":[{ex},{ey},{ez}]{pick_extra}}}
]}}]}}"#,
            w = 40.0 * s,
            h = 20.0 * s,
            d = 10.0 * s,
            r1 = 1.0 * s,
            ex = 20.0 * s + dx,
            ey = 10.0 * s + dy,
            ez = 0.0 * s + dz,
        );
        let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
        let mut ex = Brep::new();
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        assert!(res.errors.is_empty(), "s={s} shift={shift:?} per_pick={per_pick} errors={:?}", res.errors);
        let b = ex.body.as_ref().unwrap();
        assert!(ck_check::validate(b, 1e-6).is_empty(), "s={s} invalid");
        ck_topo::mass::mass_props(b).volume / (s * s * s)
    };
    let v_ref = run_vf(1.0, [0.0, 0.0, 0.0], false);
    assert!((v_ref - 7962.8015).abs() < 0.05, "ref variable fillet vol {v_ref}");
    for (s, shift, pp) in [
        (0.01, [0.0, 0.0, 0.0], false),
        (0.01, [100_000.0, -200_000.0, 50_000.0], false),
        (0.001, [0.0, 0.0, 0.0], false),
        (0.01, [0.0, 0.0, 0.0], true),
        (0.01, [100_000.0, -200_000.0, 50_000.0], true),
    ] {
        let v = run_vf(s, shift, pp);
        assert!((v - v_ref).abs() < 0.05, "s={s} shift={shift:?} pp={pp}: vol/S^3 = {v} vs ref {v_ref}");
    }
}

#[test]
fn small_scale_rounds_cross_warning_in_world_units() {
    // Thin plate 10x1x10 scaled by 0.01 (thickness 0.01), both edges rounded r = 0.006 -> blendRoundsCross
    // Warning must report world units (width ~0.01, radii ~[0.006, 0.006], meetRadius ~0.005), not frame units.
    let src = r#"{"format":"ck-part","version":1,"features":[
{"op":"newBody","body":"A","type":"box","center":[0.05,0.005,0.05],"size":[0.1,0.01,0.1],"id":"F1"},
{"type":"fillet","id":"F2","radius":0.006,"edges":[
  {"faces":["F1.S.e1","F1.C1"],"at":[0.05,0.0,0.1]},
  {"faces":["F1.S.e3","F1.C1"],"at":[0.05,0.01,0.1]}
]}]}"#;
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "errors: {:?}", res.errors);
    let w = res.warnings.iter().find(|w| w.error.code == "blendRoundsCross").expect("expected blendRoundsCross warning");
    let width = w.error.params.iter().find(|(k, _)| k == "width").and_then(|(_, v)| v.as_f64()).unwrap();
    let meet = w.error.params.iter().find(|(k, _)| k == "meetRadius").and_then(|(_, v)| v.as_f64()).unwrap();
    assert!((width - 0.01).abs() < 1e-4, "blendRoundsCross width={width}, expected 0.01 (not frame units)");
    assert!((meet - 0.005).abs() < 1e-4, "blendRoundsCross meetRadius={meet}, expected 0.005");
}
