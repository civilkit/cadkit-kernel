//! Diagnosis: delete the walls of through holes (concave cylinders between two planes) of an imported part with heal, one
//! at a time and four at once.  cargo run --profile fast -p ck-model --example heal_holes -- <file>
use ck_geom::surface::Surface;
use ck_topo::body::{Body, FaceId};

fn holes(b: &Body) -> Vec<Vec<FaceId>> {
    // concave cylinder faces: the outward normal points at the axis
    let concave = |f: FaceId| -> bool {
        let Surface::Cylinder { frame, .. } = &b.face(f).surface else { return false };
        let e = b.face_edges(f)[0];
        let ed = b.edge(e);
        let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        let (u, v) = b.face(f).surface.closest_param(p);
        let n = b.outward_normal(f, u, v);
        let d = p - frame.o;
        let radial = d - frame.z * d.dot(frame.z);
        n.dot(radial) < 0.0
    };
    let cyl: Vec<FaceId> = b.face_ids().filter(|&f| concave(f)).collect();
    // group by axis
    let mut groups: Vec<Vec<FaceId>> = vec![];
    for &f in &cyl {
        let Surface::Cylinder { frame, r } = &b.face(f).surface else { continue };
        let found = groups.iter_mut().find(|g| {
            let Surface::Cylinder { frame: f2, r: r2 } = &b.face(g[0]).surface else { return false };
            (r - r2).abs() < 1e-6 && frame.z.cross(f2.z).len() < 1e-6 && (frame.o - f2.o).cross(frame.z).len() < 1e-6
        });
        match found {
            Some(g) => g.push(f),
            None => groups.push(vec![f]),
        }
    }
    // through holes: every neighbour not in the group is a plane
    groups.retain(|g| g.iter().all(|&f| b.face_neighbors(f).iter().all(|n| g.contains(n) || matches!(b.face(*n).surface, Surface::Plane { .. }))));
    groups
}

fn main() {
    let a = std::env::args().nth(1).expect("file");
    let bytes = std::fs::read(&a).unwrap();
    let imp = ck_sldprt::import_sldprt(&bytes).unwrap();
    let s = ck_model::features::import_body::sort_sldprt_named(imp.body, &imp.parts, &imp.part_names, "import", None);
    let b = s.solid;
    let hs = holes(&b);
    println!("faces {} through-hole candidates {}", b.num_faces(), hs.len());
    let pre = ck_check::validate(&b, ck_model::features::TOL);
    println!("source issues at TOL: {} {:?}", pre.len(), pre.iter().take(4).map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    let mut ok = vec![];
    for (i, h) in hs.iter().enumerate() {
        match ck_model::features::delete_face_heal::heal_faces(&b, h) {
            Ok(_) => ok.push(i),
            Err(e) => println!("hole {i} ({} faces): {}", h.len(), e.detail),
        }
    }
    println!("single holes healed: {} of {}", ok.len(), hs.len());
    let good: Vec<Vec<FaceId>> = ok.iter().map(|&i| hs[i].clone()).collect();
    for w in good.chunks(4).take(5) {
        let all: Vec<FaceId> = w.iter().flatten().copied().collect();
        match ck_model::features::delete_face_heal::heal_faces(&b, &all) {
            Ok(_) => println!("{} holes at once: ok", w.len()),
            Err(e) => {
                println!("{} holes at once: {}", w.len(), e.detail);
                for i in 0..w.len() {
                    for j in i + 1..w.len() {
                        let two: Vec<FaceId> = w[i].iter().chain(&w[j]).copied().collect();
                        if let Err(e) = ck_model::features::delete_face_heal::heal_faces(&b, &two) {
                            let d = |h: &Vec<FaceId>| h.iter().map(|&f| format!("{}{:?}", b.face_id_str(f), b.face_neighbors(f).iter().map(|&n| b.face_id_str(n)).collect::<Vec<_>>())).collect::<Vec<_>>();
                            println!("  pair fails: {:?} + {:?}: {}", d(&w[i]), d(&w[j]), e.detail);
                        }
                    }
                }
                break;
            }
        }
    }
}
