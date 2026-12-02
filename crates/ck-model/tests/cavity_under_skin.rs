//! Two pockets cut from inside a block leave sealed cavities whose walls are 2e-5 thick (each cavity's every vertex lies a
//! hair under the skin, closer than the nearest-feature cut-off). Every later combine rebuilds the lumps of the bodies it
//! lifts out; the cavities must stay voids of their own block (never a negative-volume body, never handed to another body
//! that overlaps them) and placing them must not fall back to a winding number on the surface, which never converges.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

struct Exec(Brep);
impl regen::FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

const T: f64 = 2e-5;

fn features() -> String {
    let h = 10.0 - 2.0 * T;
    let mut f = vec![
        r#"{"type":"box","id":"F1","op":"newBody","body":"Block","center":[0,0,5],"size":[40,20,10]}"#.to_string(),
        format!(r#"{{"type":"box","id":"F2","op":"newBody","body":"PocketA","center":[-8,0,5],"size":[10,10,{h}]}}"#),
        r#"{"type":"combine","id":"C3","op":"cut","target":{"body":"Block"},"tools":[{"body":"PocketA"}]}"#.to_string(),
        format!(r#"{{"type":"box","id":"F4","op":"newBody","body":"PocketB","center":[8,0,5],"size":[10,10,{h}]}}"#),
        r#"{"type":"combine","id":"C5","op":"cut","target":{"body":"Block"},"tools":[{"body":"PocketB"}]}"#.to_string(),
        // a smaller body that overlaps the first cavity: the plain host search would hand that cavity to it
        r#"{"type":"box","id":"F6","op":"newBody","body":"Plug","center":[-8,0,5],"size":[12,12,12]}"#.to_string(),
    ];
    // holes in the block's end, away from the cavities
    for k in 0..4 {
        let y = -6.0 + 4.0 * k as f64;
        f.push(format!(r#"{{"type":"sphere","id":"H{k}","op":"newBody","body":"Hole{k}","center":[-20,{y},5],"radius":1.5}}"#));
        f.push(format!(r#"{{"type":"combine","id":"K{k}","op":"cut","target":{{"body":"Block"}},"tools":[{{"body":"Hole{k}"}}]}}"#));
    }
    // a combine of two other bodies: the block and the plug are only carried along
    f.push(r#"{"type":"sphere","id":"S1","op":"newBody","body":"Ball","center":[60,0,0],"radius":3}"#.to_string());
    f.push(r#"{"type":"sphere","id":"S2","op":"newBody","body":"Bead","center":[63,0,0],"radius":2}"#.to_string());
    f.push(r#"{"type":"combine","id":"U1","op":"union","target":{"body":"Ball"},"tools":[{"body":"Bead"}]}"#.to_string());
    f.join(",")
}

#[test]
fn cavities_a_hair_under_the_skin_stay_voids_of_their_block() {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features());
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let clock = std::time::Instant::now();
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let dt = clock.elapsed().as_secs_f64();
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    let b = ex.0.body.as_ref().expect("body");
    let lumps: Vec<(Option<String>, usize, usize, f64)> = b
        .lump_ids()
        .map(|l| {
            let faces = ck_topo::mass::lump_faces(b, l);
            (b.lump(l).name.clone(), b.lump(l).shells.len(), faces.len(), ck_topo::mass::signed_volume(b, &faces))
        })
        .collect();
    let named = |n: &str| lumps.iter().find(|x| x.0.as_deref() == Some(n)).unwrap_or_else(|| panic!("{n} in {lumps:?}"));
    let hemi = 2.0 / 3.0 * std::f64::consts::PI * 1.5f64.powi(3);
    let block = named("Block");
    // outer shell (6 faces + 4 hole faces) and the two cavities (6 faces each)
    assert_eq!((block.1, block.2), (3, 22), "{lumps:?}");
    let want = 8000.0 - 2.0 * 100.0 * (10.0 - 2.0 * T) - 4.0 * hemi;
    assert!((block.3 - want).abs() < 1e-3, "block volume {} (want {want})", block.3);
    let plug = named("Plug");
    assert_eq!((plug.1, plug.2), (1, 6), "{lumps:?}");
    assert!((plug.3 - 1728.0).abs() < 1e-6, "plug volume {}", plug.3);
    assert!(lumps.iter().all(|x| x.3 > 0.0), "a negative-volume body: {lumps:?}");
    assert_eq!(lumps.len(), 3, "{lumps:?}");
    assert!(dt < 10.0, "regen took {dt:.1} s");
    eprintln!("regen {dt:.2} s");
}

/// The same inside a host with a free-form wall: a kidney outline (a closed spline, extruded 5) with a box pocket sealed
/// 2e-5 under both caps and 2e-5 under the spline wall at the dip of the outline between its two humps (found by
/// bisection on the built solid). The cavity's points are judged against the spline wall by the nearest-feature side;
/// it must stay in the kidney as a void with the right volume, and placing it must stay cheap.
#[test]
fn a_cavity_a_hair_under_a_spline_wall_stays_a_void() {
    use ck_geom::Vec3;
    const KIDNEY: [(f64, f64); 7] = [(-30.0, 0.0), (-20.0, 15.0), (0.0, 9.0), (20.0, 15.0), (30.0, 0.0), (15.0, -15.0), (-15.0, -15.0)];
    let pts: Vec<String> = KIDNEY.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let ids: Vec<String> = (0..KIDNEY.len()).map(|i| format!("\"p{i}\"")).collect();
    let kidney = [
        format!(
            r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}],"constraints":[]}}"#,
            pts.join(","),
            ids.join(",")
        ),
        r#"{"type":"extrude","id":"F2","op":"newBody","body":"Kidney","sketch":"F1","end":"blind","depth":5}"#.to_string(),
    ];
    let run = |f: &[String]| {
        let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, f.join(","));
        let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
        ex.0.body.unwrap()
    };
    let solid = run(&kidney);
    let (lo, hi) = solid.bbox();
    assert!(lo.z.abs() < 1e-9 && (hi.z - 5.0).abs() < 1e-9, "{lo:?} {hi:?}");
    let v_solid = ck_topo::mass::mass_props(&solid).volume;
    // the wall above (0, 3) at mid height, by bisection
    let (mut a, mut b) = (3.0, hi.y + 1.0);
    for _ in 0..80 {
        let m = 0.5 * (a + b);
        if ck_topo::region::classify(&solid, Vec3::new(0.0, m, 2.5), 0.0) == ck_topo::region::Containment::Inside {
            a = m;
        } else {
            b = m;
        }
    }
    let dip = a;
    let (w, y0, y1) = (0.1, 3.0, dip - T);
    let mut f = kidney.to_vec();
    f.push(format!(r#"{{"type":"box","id":"F3","op":"newBody","body":"Pocket","center":[0,{},2.5],"size":[{w},{},{}]}}"#, 0.5 * (y0 + y1), y1 - y0, 5.0 - 2.0 * T));
    f.push(r#"{"type":"combine","id":"C4","op":"cut","target":{"body":"Kidney"},"tools":[{"body":"Pocket"}]}"#.to_string());
    let b = run(&f);
    let comps = ck_topo::region::components(&b);
    assert_eq!(comps.len(), 2, "the pocket leaves a sealed cavity");
    let (outer, void) = if ck_topo::mass::signed_volume(&b, &comps[0]) > 0.0 { (&comps[0], &comps[1]) } else { (&comps[1], &comps[0]) };
    assert!(outer.iter().any(|&f| !matches!(b.face(f).surface, ck_geom::surface::Surface::Plane { .. })), "a free-form wall");
    // the case is the one it means: every vertex of the cavity lies within the nearest-feature cut-off of the host, and
    // its top face lies a hair under the spline wall
    let host = ck_ops::boolean::assemble::rebuild_in_order(&b, outer);
    let mut vs: Vec<_> = void.iter().flat_map(|&f| b.face_edges(f)).flat_map(|e| [b.edge(e).v0, b.edge(e).v1]).collect();
    vs.sort();
    vs.dedup();
    let far = vs.iter().map(|&v| ck_topo::region::nearest_boundary_distance(&host, b.vertex(v).p).unwrap()).fold(0.0f64, f64::max);
    assert!(far < 1e-4, "farthest cavity vertex {far} from the skin");
    let spline_gap = ck_topo::region::nearest_boundary_distance(&host, Vec3::new(0.0, y1, 2.5)).unwrap();
    assert!(spline_gap < 1e-4, "the cavity's top wall is {spline_gap} under the spline");
    assert_eq!(b.num_lumps(), 1);
    let l = b.lump_ids().next().unwrap();
    assert_eq!(b.lump(l).shells.len(), 2);
    let want = v_solid - w * (y1 - y0) * (5.0 - 2.0 * T);
    let v = ck_topo::mass::signed_volume(&b, &ck_topo::mass::lump_faces(&b, l));
    assert!(v > 0.0 && (v - want).abs() < 1e-6 * want, "volume {v} (want {want})");
    let mut c = b.clone();
    let clock = std::time::Instant::now();
    ck_topo::region::rebuild_lumps(&mut c);
    let dt = clock.elapsed().as_secs_f64();
    assert_eq!((c.num_lumps(), c.lump(c.lump_ids().next().unwrap()).shells.len()), (1, 2));
    assert!(dt < 0.5, "placing the cavity took {dt} s");
    eprintln!("farthest cavity vertex {far:.2e} from the skin, top wall {spline_gap:.2e} under the spline, rebuild_lumps {:.1} ms", dt * 1e3);
}
