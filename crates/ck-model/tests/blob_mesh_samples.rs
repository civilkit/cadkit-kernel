use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;


const PTS: [(f64, f64); 9] = [(-12.9, 66.8), (61.2, 51.2), (71.3, -12.2), (21.4, 0.0), (-29.3, -24.8), (-71.8, -16.1), (-114.3, 13.5), (-72.7, 24.6), (-68.2, 59.1)];

fn doc(extra: &str) -> String {
    let p: Vec<String> = PTS.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let ids: Vec<String> = (0..PTS.len()).map(|i| format!(r#""p{i}""#)).collect();
    format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"F1","name":"S","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}},{}],"entities":[{{"id":"e1","type":"spline","pts":[{}],"closed":true}}],"constraints":[]}},{{"type":"extrude","op":"add","sketch":"F1","end":"blind","depth":25,"id":"F2"}}{extra}]}}"#,
        p.join(","),
        ids.join(",")
    )
}

fn regen_doc(d: &str) -> (Option<Body>, Vec<String>) {
    let part = Part::parse(d).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect())
}

/// The owner's blob (nine-point closed spline, 25 mm extrude), one top-rim edge rounded with 15 and with 24.9: the display mesh is
/// closed and no edge carries more than a few thousand samples. The contact curve over the trimmed swallowtails has dozens of
/// tangent kinks, and every kink was cut to the full depth (131 000 samples on one edge, half a minute to mesh).
#[test]
fn blob_round_meshes_with_bounded_edge_samples() {
    let b = regen_doc(&doc("")).0.unwrap();
    let cap = b.find_face("F2.C1").unwrap();
    for r in [15.0, 24.9] {
        let e = b.edge_ids().find(|&e| b.edge_faces(e).len() == 2 && b.edge_faces(e).contains(&cap)).unwrap();
        let (fs, p) = (b.edge_faces(e), b.vertex(b.edge(e).v0).p);
        let pick = format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p.x, p.y, p.z);
        let (out, errs) = regen_doc(&doc(&format!(r#",{{"type":"fillet","radius":{r},"id":"F3","edges":[{pick}]}}"#)));
        assert!(errs.is_empty(), "r{r}: {errs:?}");
        let o = out.unwrap();
        let tol = ck_tess::mesh::body_tol(&o);
        let edges = ck_tess::mesh::sample_edges(&o, &tol);
        let most = edges.params.iter().map(|p| p.len()).max().unwrap();
        assert!(most < 5000, "r{r}: an edge has {most} samples");
        let m = ck_tess::mesh::tessellate(&o).mesh;
        let open = ck_check::tessellation::check_mesh(&o, &m.positions, &m.tri_face, &m.failed);
        assert!(open.is_empty(), "r{r}: {:?}", open.iter().map(|i| i.detail.clone()).collect::<Vec<_>>());
    }
}
