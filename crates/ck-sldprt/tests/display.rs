//! The stored display mesh (`ck_sldprt::display`) against the reader's B-rep: the fixtures always, and the public NIST CTC /
//! FTC parts of the local corpus where present (`SW_CORPUS`, default `<repo>/corpus-local/samples`; not committed). The mesh
//! must have the reader's faces, carry the reader's face ids as labels, enclose the volume of the reader's own mesh within
//! 0.1 % and have its box within 0.5 mm.

use ck_sldprt::display::{self, DisplayMesh, FaceKey};
use ck_sldprt::{import_sldprt, SldprtImport};
use std::path::PathBuf;
use std::time::Instant;

fn fixture(name: &str) -> Vec<u8> {
    std::fs::read(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(format!("tests/fixtures/{name}.sldprt"))).unwrap()
}

/// Triangles, volume and box of the reader's own mesh of the imported body.
fn reader_mesh(imp: &SldprtImport) -> (usize, f64, [[f64; 3]; 2]) {
    let m = ck_tess::mesh::tessellate(&imp.body).mesh;
    assert_eq!(m.positions.len(), 9 * m.tri_face.len());
    let mut b = [[f64::MAX; 3], [f64::MIN; 3]];
    let mut vol = 0.0;
    for t in m.positions.chunks_exact(9) {
        let p = |k: usize| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64];
        let (a, c, d) = (p(0), p(1), p(2));
        vol += (a[0] * (c[1] * d[2] - c[2] * d[1]) - a[1] * (c[0] * d[2] - c[2] * d[0]) + a[2] * (c[0] * d[1] - c[1] * d[0])) / 6.0;
        for q in [a, c, d] {
            for k in 0..3 {
                b[0][k] = b[0][k].min(q[k]);
                b[1][k] = b[1][k].max(q[k]);
            }
        }
    }
    (m.tri_face.len(), vol, b)
}

/// Area of every face the reader built, by its Parasolid face tag and, where the face has one, by its (feature, local)
/// reference (the key that stays unique in a part of several bodies).
fn reader_face_areas(imp: &SldprtImport) -> Vec<(FaceKey, f64)> {
    let mut out = vec![];
    for (k, p) in imp.parts.iter().enumerate() {
        for (f, xt) in p.faces.iter().zip(&p.face_xt) {
            let area = ck_topo::mass::face_integral(&imp.body, *f, 4, &|_, n| [n.len()])[0].abs();
            out.push((FaceKey::Tag(*xt), area));
            if let Some(sw) = imp.face_tags.iter().find(|t| t.part == k && t.xt_face == *xt).and_then(|t| t.sw_id.as_ref()) {
                out.push((FaceKey::SurfId { feature: sw.feature, local: sw.local }, area));
            }
        }
    }
    out
}

/// The reader's face areas against the stored mesh's, face by face: printed (how many faces, the spread, every face beyond
/// 2 %), and the count of faces outside the 0.9 to 1.1 band returned. Never a failure: a warning.
fn area_report(name: &str, mesh: &DisplayMesh, imp: &SldprtImport) -> usize {
    let all = mesh.area_ratios(&reader_face_areas(imp));
    // a face matched by both labels counts once: by tag where there is one
    let by_tag = all.iter().filter(|x| matches!(x.label, FaceKey::Tag(_))).count();
    let by_ref = all.len() - by_tag;
    let r: Vec<_> = if by_ref > by_tag { all.iter().filter(|x| !matches!(x.label, FaceKey::Tag(_))).collect() } else { all.iter().filter(|x| matches!(x.label, FaceKey::Tag(_))).collect() };
    let (lo, hi) = r.iter().fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(x.ratio), hi.max(x.ratio)));
    let beyond: Vec<String> = r.iter().filter(|x| (x.ratio - 1.0).abs() > 0.02).map(|x| format!("face {} {:.3} ({:.1} / {:.1} mm^2)", x.label, x.ratio, x.reader_mm2, x.mesh_mm2)).collect();
    let warn = r.iter().filter(|x| x.is_outlier()).count();
    println!("{name}: area reader / stored mesh on {} of {} faces (by {}): {lo:.3} to {hi:.3}; beyond 2 %: {}; outside 0.9 to 1.1: {warn}", r.len(), mesh.faces.len(), if by_ref > by_tag { "reference" } else { "tag" }, beyond.len());
    for b in beyond.iter().take(40) {
        println!("    {b}");
    }
    warn
}

struct Row {
    faces: usize,
    tris: usize,
    reader_tris: usize,
    vol_rel: f64,
    box_mm: f64,
    ms: f64,
}

/// The checks every file with a display list must pass. `labels`: the tags must be exactly the reader's face ids;
/// `vol_tol`: how far the volume may be from that of the reader's own mesh.
fn compare(name: &str, bytes: &[u8], labels: bool, vol_tol: f64) -> Row {
    let t = Instant::now();
    let pre = display::preview(bytes).unwrap();
    let ms = t.elapsed().as_secs_f64() * 1e3;
    let mesh: &DisplayMesh = pre.mesh.as_ref().unwrap_or_else(|e| panic!("{name}: {e}"));
    let imp = import_sldprt(bytes).unwrap();
    assert_eq!(mesh.faces.len(), imp.body.num_faces(), "{name}: faces");
    assert_eq!(mesh.faces.iter().map(|f| f.count as usize).sum::<usize>(), mesh.triangles(), "{name}: triangle counts");
    assert!(mesh.faces.iter().all(|f| f.count > 0 && f.vertices >= 3), "{name}");
    assert!(mesh.indices.iter().all(|&i| (i as usize) < mesh.positions.len() / 3), "{name}");
    assert_eq!(mesh.positions.len(), mesh.normals.len(), "{name}");
    assert_eq!(mesh.flipped, 0, "{name}: the strip rule gives the winding of the stored normals");
    if labels {
        let mut dl: Vec<i64> = mesh.faces.iter().map(|f| f.tag.unwrap_or_else(|| panic!("{name}: a face without a tag")) as i64).collect();
        let mut rd: Vec<i64> = imp.face_tags.iter().map(|t| t.xt_face).collect();
        dl.sort_unstable();
        rd.sort_unstable();
        assert_eq!(dl, rd, "{name}: the tags are the reader's face ids");
        // where the file writes the persistent reference too, it is the reader's (feature, local) of that face
        for f in mesh.faces.iter().filter(|f| f.surf_id.is_some()) {
            let s = f.surf_id.as_ref().unwrap();
            let t = imp.face_tags.iter().find(|t| t.xt_face == f.tag.unwrap() as i64).unwrap();
            let sw = t.sw_id.as_ref().unwrap_or_else(|| panic!("{name}: face {} has no feature tag in the reader", t.face));
            assert_eq!((s.feature, s.local), (sw.feature, sw.local), "{name}: {} vs {:?}", s.text, sw);
        }
    }
    let (reader_tris, rvol, rbox) = reader_mesh(&imp);
    let q = mesh.measure();
    let vol_rel = (q.volume_mm3 - rvol) / rvol;
    assert!(vol_rel.abs() < vol_tol, "{name}: mesh volume {} vs the reader's mesh {rvol}", q.volume_mm3);
    let b = mesh.bbox().unwrap();
    let box_mm = (0..2).flat_map(|s| (0..3).map(move |k| (s, k))).map(|(s, k)| (b[s][k] as f64 - rbox[s][k]).abs()).fold(0.0, f64::max);
    assert!(box_mm < 0.5, "{name}: box differs by {box_mm} mm: {b:?} vs {rbox:?}");
    assert_eq!(pre.check.stale, None, "{name}: {:?}", pre.check.notes);
    assert!(pre.stamps.map_or(!labels, |s| s.model == s.display), "{name}: {:?}", pre.stamps);
    Row { faces: mesh.faces.len(), tris: mesh.triangles(), reader_tris, vol_rel, box_mm, ms }
}

#[test]
fn fixtures_mesh_matches_the_reader() {
    for (name, faces) in [("sw2022_cube_10mm", 6), ("sw2022_cube_hole_5mm", 7), ("sw2022_cone", 2)] {
        let bytes = fixture(name);
        // (primitives of a few millimetres: the two tessellations of a cone differ by more than those of a real part)
        let r = compare(name, &bytes, true, 1e-2);
        assert_eq!(r.faces, faces, "{name}");
        let pre = display::preview(&bytes).unwrap();
        assert_eq!(pre.dl_version, Some(15000), "{name}");
        let t = pre.thumbnail.unwrap();
        assert!(t.png.starts_with(b"\x89PNG") && t.width > 0 && t.height > 0, "{name}");
        // version 15000 writes the persistent reference on every face
        assert!(pre.mesh.unwrap().faces.iter().all(|f| f.surf_id.is_some()), "{name}");
    }
    let cube = display::preview(&fixture("sw2022_cube_10mm")).unwrap().mesh.unwrap();
    assert_eq!((cube.triangles(), cube.bbox().unwrap()), (12, [[0.0, 0.0, 0.0], [10.0, 10.0, 10.0]]));
}

/// A file of SolidWorks 2011 (OLE2, display list version 4700) stores the mesh too (its stream is zlib-wrapped): the faces
/// and the box are the reader's. The face labels of that layout are not read.
#[test]
fn an_ole2_file_gives_its_mesh_without_labels() {
    let bytes = fixture("sw2011_cube_10mm_ole2");
    let pre = display::preview(&bytes).unwrap();
    assert_eq!((pre.container, pre.dl_version), (ck_sldprt::Kind::Ole2, Some(4700)));
    let r = compare("sw2011_cube_10mm_ole2", &bytes, false, 1e-5);
    assert_eq!((r.faces, r.tris), (6, 12));
    let m = pre.mesh.unwrap();
    assert!(m.faces.iter().all(|f| f.tag.is_none() && f.surf_id.is_none()));
    assert!(pre.check.notes.iter().any(|n| n == "6 of 6 faces have no label"), "{:?}", pre.check.notes);
}

/// A file without a display list is refused with a reason, not a failure, and still gives its thumbnail.
#[test]
fn a_file_without_a_display_list_is_refused_politely() {
    let lim = ck_sldprt::Limits::default();
    let mut c = ck_sldprt::container::open(&fixture("sw2022_cube_10mm"), &lim).unwrap();
    c.streams.retain(|s| !s.name.ends_with("DisplayLists"));
    let pre = display::preview_of(&c, &lim);
    assert_eq!(pre.mesh.as_ref().unwrap_err().code, "display.missing");
    assert!(pre.thumbnail.is_some() && pre.check.stale.is_none() && pre.check.notes.is_empty());
    // a display list with no face record (a part saved without its tessellation)
    for s in c.streams.iter_mut().filter(|s| s.name == "PreviewPNG") {
        s.name = "Contents/DisplayLists".into();
    }
    assert_eq!(display::preview_of(&c, &lim).mesh.unwrap_err().code, "display.none");
    // not a part file at all
    assert_eq!(display::preview(b"not a solidworks file").unwrap_err().code, "container.format");
}

/// A mesh over the vertex / triangle limit is refused before it is built; the rest of the preview is still there.
#[test]
fn a_mesh_over_the_limit_is_refused_and_the_thumbnail_kept() {
    let bytes = fixture("sw2022_cube_hole_5mm");
    let whole = display::preview(&bytes).unwrap().mesh.unwrap();
    let (verts, tris) = (whole.positions.len() / 3, whole.triangles());
    let with = |n: usize| display::preview_with(&bytes, &ck_sldprt::Limits { max_mesh_verts: n, ..Default::default() }).unwrap();
    let over = with(verts.max(tris) - 1);
    assert_eq!(over.mesh.as_ref().unwrap_err().code, "limit.mesh");
    assert!(over.thumbnail.is_some() && over.check.stale.is_none() && over.check.notes.is_empty());
    assert_eq!(with(verts.max(tris)).mesh.unwrap(), whole);
    assert_eq!(ck_sldprt::Limits::default().max_mesh_verts, 20_000_000);
}

/// Truncated and corrupted copies of a fixture: an error or a preview, never a panic.
#[test]
fn damaged_files_never_panic() {
    let full = fixture("sw2022_cube_hole_5mm");
    for cut in (0..full.len()).step_by(997) {
        let _ = display::preview(&full[..cut]);
    }
    for at in (0..full.len()).step_by(211) {
        let mut x = full.clone();
        x[at] ^= 0x5a;
        if let Ok(p) = display::preview(&x) {
            if let Ok(m) = p.mesh {
                assert!(m.indices.iter().all(|&i| (i as usize) < m.positions.len() / 3));
            }
        }
    }
}

/// The selective container read gives the same streams as the full one, without inflating the rest.
#[test]
fn only_the_wanted_streams_are_inflated() {
    let lim = ck_sldprt::Limits::default();
    let bytes = fixture("sw2022_cube_10mm");
    let all = ck_sldprt::container::open(&bytes, &lim).unwrap();
    let want = |n: &str| n == "Contents/DisplayLists" || n == "PreviewPNG";
    for some in [ck_sldprt::container::open_only(&bytes, &lim, &want).unwrap(), ck_sldprt::container::open_only_every_marker(&bytes, &lim, &want).unwrap()] {
        assert_eq!(some.streams.iter().map(|s| s.name.as_str()).collect::<Vec<_>>().len(), 2);
        for s in &some.streams {
            assert_eq!(Some(&s.data), all.stream(&s.name).map(|a| &a.data), "{}", s.name);
        }
    }
}

#[test]
fn nist_corpus_mesh_matches_the_reader() {
    let dir = std::env::var("SW_CORPUS").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../corpus-local/samples"));
    let names = ["nist_ctc_01", "nist_ctc_02", "nist_ctc_03", "nist_ctc_04", "nist_ctc_05", "nist_ftc_06", "nist_ftc_07", "nist_ftc_08", "nist_ftc_09", "nist_ftc_10", "nist_ftc_11"];
    let mut seen = 0;
    for name in names {
        let Ok(bytes) = std::fs::read(dir.join(name).join("part.SLDPRT")) else { continue };
        seen += 1;
        let r = compare(name, &bytes, true, 1e-3);
        // the preview alone, timed over a few runs (the first above also paid for the page faults)
        let t = Instant::now();
        for _ in 0..5 {
            std::hint::black_box(display::preview(std::hint::black_box(&bytes)).unwrap());
        }
        let ms = (t.elapsed().as_secs_f64() * 1e3 / 5.0).min(r.ms);
        println!("{name}: file {:.2} MB, faces {}, triangles {} (reader {}), volume {:+.3} %, box {:.3} mm, preview {ms:.1} ms", bytes.len() as f64 / 1e6, r.faces, r.tris, r.reader_tris, 100.0 * r.vol_rel, r.box_mm);
        // stored face area against the reader's, by face tag (a warning check: printed)
        area_report(name, display::preview(&bytes).unwrap().mesh.as_ref().unwrap(), &import_sldprt(&bytes).unwrap());
    }
    println!("{seen} of {} NIST parts found under {}", names.len(), dir.display());
}

/// Every other part of the local corpus: the preview never fails on a file the container opens, and where the reader
/// imports the part too, the mesh has its faces. Printed, not asserted (the corpus holds files this reader refuses).
#[test]
fn corpus_previews_are_listed() {
    let Ok(dir) = std::env::var("SW_CORPUS") else { return };
    let mut files = vec![];
    for e in std::fs::read_dir(&dir).into_iter().flatten().flatten() {
        if e.file_name().to_string_lossy().starts_with("nist_") {
            continue;
        }
        for f in std::fs::read_dir(e.path()).into_iter().flatten().flatten().map(|f| f.path()) {
            if f.extension().is_some_and(|x| x.eq_ignore_ascii_case("sldprt")) && std::fs::metadata(&f).is_ok_and(|m| m.len() < 8 << 20) {
                files.push(f);
            }
        }
    }
    files.sort();
    for f in files {
        let bytes = std::fs::read(&f).unwrap();
        let name = f.parent().and_then(|p| p.file_name()).map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        match display::preview(&bytes) {
            Err(e) => println!("{name}: {e}"),
            Ok(p) => match &p.mesh {
                Err(e) => println!("{name}: no mesh ({}), thumbnail {}", e.code, p.thumbnail.is_some()),
                Ok(m) => {
                    let tagged = m.faces.iter().filter(|f| f.tag.is_some()).count();
                    let q = m.measure();
                    let stored = p.mass.map(|s| s.volume_m3 * 1e9);
                    let reader = import_sldprt(&bytes).ok().map(|i| {
                        let rv = reader_mesh(&i).1;
                        print!("[volume: mesh {:.0}, reader {:.0}, stored {:?}] ", q.volume_mm3, rv, stored.map(|v| v.round()));
                        let mut rd: Vec<i64> = i.face_tags.iter().map(|t| t.xt_face).collect();
                        let mut dl: Vec<i64> = m.faces.iter().filter_map(|f| f.tag.map(|t| t as i64)).collect();
                        rd.sort_unstable();
                        dl.sort_unstable();
                        (i.body.num_faces(), rd == dl)
                    });
                    println!("{name}: version {:?}, faces {} (tagged {tagged}, reader {reader:?}), triangles {}, stale {:?}", p.dl_version, m.faces.len(), m.triangles(), p.check.stale);
                }
            },
        }
    }
}

/// Stored face area against the reader's on any other files of this machine (`CK_SLDPRT_AREA_LIST`: a text file of paths,
/// one per line). Printed by position in the list, never by name; numbers only.
#[test]
fn listed_files_face_areas() {
    let Ok(list) = std::env::var("CK_SLDPRT_AREA_LIST").and_then(|p| std::fs::read_to_string(p).map_err(|_| std::env::VarError::NotPresent)) else { return };
    for (k, path) in list.lines().map(str::trim).filter(|l| !l.is_empty()).enumerate() {
        let Ok(bytes) = std::fs::read(path) else { continue };
        let name = format!("file {k}");
        let Ok(mesh) = display::preview(&bytes).and_then(|p| p.mesh) else {
            println!("{name}: no mesh");
            continue;
        };
        let t = Instant::now();
        match import_sldprt(&bytes) {
            Err(e) => println!("{name}: not imported ({})", e.code),
            Ok(imp) => {
                println!("{name}: imported in {:.0} s, reader faces {}, mesh faces {}", t.elapsed().as_secs_f64(), imp.body.num_faces(), mesh.faces.len());
                area_report(&name, &mesh, &imp);
            }
        }
    }
}
