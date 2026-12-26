use super::*;
use crate::xt::synth::{cube, file, file_as, node, square, without_field, NULL};
use crate::xt::Val;

fn volume(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

const ENCODINGS: [(bool, bool); 4] = [(false, false), (false, true), (true, false), (true, true)];

#[test]
fn a_cube_reads_in_every_encoding() {
    for (text, embedded) in ENCODINGS {
        let r = import_xt(&file(&cube(1, 0.0, Some("Block")), text, embedded)).unwrap_or_else(|e| panic!("text {text} embedded {embedded}: {e}"));
        assert_eq!((r.text, r.solids, r.sheets, r.body.num_faces()), (text, 1, 0, 6));
        assert!((volume(&r.body) - 1000.0).abs() < 1e-6, "{}", volume(&r.body));
        assert_eq!(r.part_names, vec![Some("Block".to_string())]);
        assert_eq!(r.face_tags.iter().filter(|t| t.colour == Some([1.0, 0.5, 0.0])).count(), 1);
        assert!(r.parts[0].refused.is_empty());
    }
}

/// The bytes of the files the `ck-wasm` tests read are these (set `CK_XT_WRITE=1` to write them again): a named cube and a
/// sheet body.
#[test]
fn the_committed_fixtures_are_what_the_writer_gives() {
    let mut nodes = cube(1, 0.0, Some("Block"));
    nodes.extend(square(1000));
    for (name, bytes) in [("synthetic_cube_sheet.x_t", file(&nodes, true, true)), ("synthetic_cube_sheet.x_b", file(&nodes, false, true))] {
        let path = format!("{}/tests/fixtures/{name}", env!("CARGO_MANIFEST_DIR"));
        if std::env::var_os("CK_XT_WRITE").is_some() {
            std::fs::write(&path, &bytes).unwrap();
        }
        assert_eq!(std::fs::read(&path).unwrap(), bytes, "{name}");
    }
}

#[test]
fn solids_and_sheets_come_in_together_with_their_own_face_names() {
    // (every body numbers its faces from the same ids)
    let mut nodes = cube(1, 0.0, Some("A"));
    nodes.extend(cube(1000, 0.02, None));
    nodes.extend(square(2000));
    let r = import_xt(&file(&nodes, true, false)).unwrap();
    assert_eq!((r.solids, r.sheets, r.body.num_faces()), (2, 1, 13), "{:?} {:?}", r.notes, r.parts.iter().map(|p| (p.body, p.sheet, p.faces_total, p.refused.clone())).collect::<Vec<_>>());
    assert_eq!(r.part_names, vec![Some("A".to_string()), None, Some("Sheet".to_string())]);
    let names: std::collections::HashSet<String> = r.body.face_ids().map(|f| r.body.face(f).name.id()).collect();
    assert_eq!(names.len(), 13);
}

/// The transmits SolidWorks wrote into the sample parts are neutral binary XT: behind a preamble each is an `.x_b`, and
/// written again in characters an `.x_t`. Both must give the body the part file gives.
#[test]
fn real_transmits_read_the_same_bare_and_as_text() {
    for name in ["sw2022_cube_10mm", "sw2022_cube_hole_5mm", "sw2022_cone", "sw2011_cube_10mm_ole2"] {
        let bytes = std::fs::read(format!("{}/tests/fixtures/{name}.sldprt", env!("CARGO_MANIFEST_DIR"))).unwrap();
        let limits = Limits::default();
        let want = crate::import_sldprt(&bytes).unwrap();
        let c = crate::container::open(&bytes, &limits).unwrap();
        let t = c.transmits(&limits).unwrap().into_iter().find(|t| t.stream == want.stream && t.kind == crate::container::TransmitKind::Partition).unwrap();
        let x = xt::read_xt(&t.data, &limits).unwrap();
        let mut idx: Vec<i64> = x.nodes.keys().copied().collect();
        idx.sort_unstable();
        let nodes: Vec<xt::Node> = idx.iter().map(|i| x.nodes[i].clone()).filter(|n| n.ty != 3).collect();
        // (the stream itself says it is a partition: give it a part's header)
        let text = file_as(&nodes, true, &x.schema_id, ": TRANSMIT FILE created by modeller version 3000000");
        let text = import_xt(&text).unwrap_or_else(|e| panic!("{name}: {e}"));
        let binary = file_as(&nodes, false, &x.schema_id, ": TRANSMIT FILE created by modeller version 3000000");
        let binary = import_xt(&binary).unwrap_or_else(|e| panic!("{name}: {e}"));
        for got in [&text, &binary] {
            assert_eq!((got.solids, got.body.num_faces()), (want.solids, want.body.num_faces()), "{name}");
            assert!((volume(&got.body) - volume(&want.body)).abs() < 1e-6, "{name}");
        }
    }
}

#[test]
fn what_would_need_a_guess_is_refused() {
    let code = |b: &[u8]| import_xt(b).unwrap_err().code;
    let solid = cube(1, 0.0, None);
    let part = ": TRANSMIT FILE created by modeller version 3000000";
    for text in [false, true] {
        // a base schema other than 13006, with and without an embedded schema
        assert_eq!(code(&file_as(&solid, text, "SCH_1200000_12006", part)), "xt.schema");
        assert_eq!(code(&file_as(&solid, text, "SCH_3000000_30000_14000", part)), "xt.schema");
        assert_eq!(code(&file_as(&solid, text, "SCH_1300135_13006", ": TRANSMIT FILE (partition) created by modeller version 3000000")), "unsupported.partition");
        // a schema that no longer has a field the reader takes
        let changed: Vec<_> = solid.iter().map(|n| if n.ty == 50 { without_field(n.clone(), "normal") } else { n.clone() }).collect();
        let e = import_xt(&file(&changed, text, true)).unwrap_err();
        assert_eq!(e.code, "xt.schema");
        assert!(e.message.contains("normal"), "{e}");
        let odd: Vec<_> = solid.iter().map(|n| if n.ty == 14 { node(14, n.index, &[("sense", Val::C(b' '))]) } else { n.clone() }).collect();
        assert_eq!(code(&file(&odd, text, false)), "xt.stream");
        let mut asm = solid.clone();
        asm.push(node(11, 900, &[]));
        assert_eq!(code(&file(&asm, text, true)), "unsupported.assembly");
    }
    assert_eq!(code(b"PS\0\x01xxxx"), "xt.header");
    assert_eq!(code(b"B...."), "xt.header");
    assert_eq!(code(b"ISO-10303-21;"), "xt.header");
    assert_eq!(code(b""), "xt.header");
    assert_eq!(code(b"**PART1; no end"), "xt.header");
    // no preamble: the stream alone is read
    let whole = file(&solid, true, false);
    let at = whole.windows(3).position(|w| w == b"\nT5").unwrap();
    assert_eq!(import_xt(&whole[at + 1..]).unwrap().solids, 1);
}

#[test]
fn text_is_read_across_line_breaks_and_escapes() {
    let whole = file(&cube(1, 0.0, Some("a\\b c         d")), true, false);
    let at = whole.windows(3).position(|w| w == b"\nT5").unwrap() + 1;
    let joined: Vec<u8> = whole[at..].iter().copied().filter(|&c| c != b'\n').collect();
    for width in [1usize, 7, 33] {
        let mut b = whole[..at].to_vec();
        for l in joined.chunks(width) {
            b.extend_from_slice(l);
            b.extend_from_slice(b"\r\n");
        }
        assert_eq!(import_xt(&b).unwrap().part_names, vec![Some("a\\b c         d".to_string())], "width {width}");
    }
    // the nine-space escape
    let s = String::from_utf8(joined).unwrap().replace("         d", "\\9d");
    assert_eq!(import_xt(s.as_bytes()).unwrap().part_names, vec![Some("a\\b c         d".to_string())]);
}

#[test]
fn a_truncated_or_damaged_file_is_an_error_never_a_panic() {
    for (text, embedded) in ENCODINGS {
        let whole = file(&cube(1, 0.0, Some("Block")), text, embedded);
        // (the last bytes of a text file are a line break and a space that may be missing)
        for cut in 0..whole.len() - 3 {
            assert!(import_xt(&whole[..cut]).is_err(), "text {text} embedded {embedded} cut {cut}");
        }
        // damaged bytes anywhere after the preamble: any answer, no panic
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let start = whole.len() / 8;
        for _ in 0..3000 {
            let mut b = whole.clone();
            for _ in 0..3 {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                let at = start + (seed as usize % (b.len() - start));
                b[at] = if text { b"0123456789 -?TFZ.e\n\\"[(seed >> 32) as usize % 20] } else { (seed >> 40) as u8 };
            }
            let _ = import_xt(&b);
        }
    }
}

#[test]
fn huge_counts_and_cycles_end() {
    // counts far past the file
    for s in ["T3 abc17 SCH_1300135_130060 82 2000000000 1 ", "T3 abc17 SCH_1300135_130060 79 -1 1 ", "T3000000000 ", "T3 abc17 SCH_1300135_130060 29 99999999999999999999 "] {
        assert!(import_xt(s.as_bytes()).is_err(), "{s}");
    }
    // offset surfaces that name each other through blends: every path through them would be 2^32 walks
    let mut nodes = cube(1, 0.0, None);
    for i in 0..40 {
        nodes.push(node(56, 5000 + i, &[("blend_type", Val::C(b'R')), ("surface", Val::AI(vec![5000 + (i + 1) % 40, 5000 + (i + 2) % 40]))]));
    }
    let plane = nodes.iter().position(|n| n.ty == 14).unwrap();
    let face = node(14, nodes[plane].index, &[("node_id", Val::I(2)), ("tolerance", Val::F(NULL)), ("loop", Val::I(nodes[plane].i("loop"))), ("surface", Val::I(5000)), ("next", Val::I(nodes[plane].i("next")))]);
    nodes[plane] = face;
    let _ = import_xt(&file(&nodes, false, false));
    // many bodies that share one face chain
    let mut nodes = cube(1, 0.0, None);
    let region = nodes[0].i("region");
    for i in 0..5000 {
        nodes.push(node(12, 10_000 + i, &[("body_type", Val::I(1)), ("region", Val::I(region))]));
    }
    assert_eq!(import_xt(&file(&nodes, false, false)).unwrap_err().code, "xt.topology");
}

/// Faces on a surface that is an offset of an offset of ..., as long as the file likes: refused, on a stack as small as the
/// one the browser gives.
#[test]
fn a_long_chain_of_offset_surfaces_ends() {
    const N: i64 = 20_000;
    let mut nodes = vec![
        node(12, 1, &[("body_type", Val::I(3)), ("region", Val::I(2))]),
        node(19, 2, &[("type", Val::C(b'V')), ("shell", Val::I(3))]),
        node(13, 3, &[("face", Val::I(1_000_000))]),
        node(50, 4, &[("normal", Val::V3([0.0, 0.0, 1.0])), ("x_axis", Val::V3([1.0, 0.0, 0.0])), ("sense", Val::C(b'+'))]),
    ];
    for k in 0..N {
        let next = if k + 1 < N { 1_000_000 + k + 1 } else { 0 };
        nodes.push(node(14, 1_000_000 + k, &[("surface", Val::I(2_000_000 + k)), ("next", Val::I(next)), ("sense", Val::C(b'+')), ("tolerance", Val::F(NULL))]));
        nodes.push(node(60, 2_000_000 + k, &[("surface", Val::I(if k == 0 { 4 } else { 2_000_000 + k - 1 })), ("offset", Val::F(1e-6)), ("sense", Val::C(b'+'))]));
    }
    let bytes = file(&nodes, false, false);
    std::thread::Builder::new().stack_size(1 << 20).spawn(move || drop(import_xt(&bytes))).unwrap().join().unwrap();
}

#[test]
fn numbers_that_are_not_finite_are_refused() {
    for v in [f64::NAN, f64::INFINITY] {
        let mut nodes = cube(1, 0.0, None);
        let at = nodes.iter().position(|n| n.ty == 29).unwrap();
        nodes[at] = node(29, nodes[at].index, &[("pvec", Val::V3([v, 0.0, 0.0]))]);
        assert_eq!(import_xt(&file(&nodes, false, false)).unwrap_err().code, "xt.stream", "{v}");
    }
}

/// An embedded schema that gives a type 250 array fields, all empty: a few bytes a node, kilobytes once read.
#[test]
fn a_schema_of_very_wide_nodes_is_refused_early() {
    let mut o = b"T3 abc23 SCH_3000000_30000_13006205 0 200 250 1 N1 d".to_vec();
    for _ in 0..250 {
        o.extend_from_slice(b"1 a0 1 1 dT");
    }
    o.extend_from_slice(b"0 10 ");
    for k in 1..20_000 {
        o.extend_from_slice(format!("200 0 {} ", 10 + k).as_bytes());
    }
    o.extend_from_slice(b"1 0 ");
    assert_eq!(import_xt(&o).unwrap_err().code, "limit.nodes");
}

/// One chart of many points named by every edge curve of the cube: copied for each, a small file would take gigabytes.
#[test]
fn curves_that_share_far_more_data_than_the_file_holds_are_refused() {
    let mut nodes = cube(1, 0.0, None);
    let chart = 100_000;
    for n in nodes.iter_mut() {
        if n.ty == 30 {
            *n = node(38, n.index, &[("sense", Val::C(b'+')), ("chart", Val::I(chart))]);
        }
    }
    nodes.push(node(40, chart, &[("hvec", Val::AV(vec![[0.0; 3]; 1_000_000]))]));
    assert_eq!(import_xt(&file(&nodes, true, false)).unwrap_err().code, "limit.nodes");
}

/// One curve of many points under many edges: each edge holds its own copy.
#[test]
fn edges_that_share_one_large_curve_are_refused() {
    let mut nodes = cube(1, 0.0, None);
    let curve = 100_000;
    for n in nodes.iter_mut() {
        if n.ty == 16 {
            let set = [("node_id", Val::I(n.i("node_id"))), ("tolerance", Val::F(NULL)), ("halfedge", Val::I(n.i("halfedge"))), ("curve", Val::I(curve))];
            *n = node(16, n.index, &set);
        }
    }
    nodes.push(node(38, curve, &[("sense", Val::C(b'+')), ("chart", Val::I(curve + 1))]));
    nodes.push(node(40, curve + 1, &[("hvec", Val::AV((0..1_000_000).map(|k| [k as f64 * 1e-6, 0.0, 0.0]).collect()))]));
    assert_eq!(import_xt(&file(&nodes, true, false)).unwrap_err().code, "limit.nodes");
}

/// `faces` faces over one B-surface of 100x100 points (and one B-curve of as many): each on the surface itself
/// (`wrapper` 0), or on its own offset of it (60), sweep (67) or spin (68) of the curve, or sweep of its own trim of the
/// curve (133).
fn faces_over_one_surface(faces: i64, wrapper: u16) -> Vec<u8> {
    let n = 100i64;
    let mut nodes = vec![
        node(12, 1, &[("body_type", Val::I(3)), ("region", Val::I(2))]),
        node(19, 2, &[("type", Val::C(b'V')), ("shell", Val::I(3))]),
        node(13, 3, &[("face", Val::I(100_000))]),
        node(124, 4, &[("nurbs", Val::I(9000)), ("sense", Val::C(b'+'))]),
        node(126, 9000, &[("u_degree", Val::I(1)), ("v_degree", Val::I(1)), ("n_u_vertices", Val::I(n)), ("n_v_vertices", Val::I(n)), ("vertex_dim", Val::I(3)), ("bspline_vertices", Val::I(9001)), ("u_knot_mult", Val::I(9002)), ("v_knot_mult", Val::I(9002)), ("u_knots", Val::I(9003)), ("v_knots", Val::I(9003))]),
        node(45, 9001, &[("vertices", Val::AF((0..n * n).flat_map(|i| [(i / n) as f64 * 1e-4, (i % n) as f64 * 1e-4, 0.0]).collect()))]),
    ];
    let mut mult = vec![1i64; n as usize];
    mult[0] = 2;
    mult[n as usize - 1] = 2;
    nodes.push(node(127, 9002, &[("mult", Val::AI(mult))]));
    nodes.push(node(128, 9003, &[("knots", Val::AF((0..n).map(|i| i as f64).collect()))]));
    let m = n * n;
    nodes.push(node(134, 5, &[("nurbs", Val::I(9004)), ("sense", Val::C(b'+'))]));
    nodes.push(node(136, 9004, &[("degree", Val::I(1)), ("n_vertices", Val::I(m)), ("vertex_dim", Val::I(3)), ("bspline_vertices", Val::I(9001)), ("knot_mult", Val::I(9005)), ("knots", Val::I(9006))]));
    let mut mult = vec![1i64; m as usize];
    mult[0] = 2;
    mult[m as usize - 1] = 2;
    nodes.push(node(127, 9005, &[("mult", Val::AI(mult))]));
    nodes.push(node(128, 9006, &[("knots", Val::AF((0..m).map(|i| i as f64).collect()))]));
    for i in 0..faces {
        let own = 200_000 + i;
        match wrapper {
            60 => nodes.push(node(60, own, &[("surface", Val::I(4)), ("offset", Val::F(1e-6 * (i + 1) as f64)), ("sense", Val::C(b'+'))])),
            67 => nodes.push(node(67, own, &[("section", Val::I(5)), ("sweep", Val::V3([0.0, 0.0, 1.0])), ("sense", Val::C(b'+'))])),
            68 => nodes.push(node(68, own, &[("profile", Val::I(5)), ("axis", Val::V3([0.0, 0.0, 1.0])), ("sense", Val::C(b'+'))])),
            133 => {
                nodes.push(node(133, 300_000 + i, &[("basis_curve", Val::I(5)), ("sense", Val::C(b'+'))]));
                nodes.push(node(67, own, &[("section", Val::I(300_000 + i)), ("sweep", Val::V3([0.0, 0.0, 1.0])), ("sense", Val::C(b'+'))]));
            }
            _ => {}
        }
        let surf = if wrapper == 0 { 4 } else { own };
        let next = if i + 1 < faces { 100_001 + i } else { 0 };
        nodes.push(node(14, 100_000 + i, &[("surface", Val::I(surf)), ("next", Val::I(next)), ("sense", Val::C(b'+')), ("tolerance", Val::F(NULL))]));
    }
    file(&nodes, false, false)
}

/// Each offset, sweep or spin holds its own copy of what it is made from: thousands over one large surface would take gigabytes.
/// A couple of hundred faces on one large surface are an ordinary file.
#[test]
fn wrappers_of_one_large_surface_or_curve_are_counted_as_copies() {
    let code = |bytes: Vec<u8>| import_xt(&bytes).map(|_| ()).map_err(|e| e.code);
    for wrapper in [60, 67, 68, 133] {
        assert_eq!(code(faces_over_one_surface(2000, wrapper)), Err("limit.nodes"), "{wrapper}");
    }
    assert_ne!(code(faces_over_one_surface(200, 0)), Err("limit.nodes"));
}

/// Offsets each of the one before, and trims likewise, built bottom up through the edges of one loop and only then used
/// by a face: what walks a geometry's references ends where the chain was cut, on a stack as small as the browser's.
#[test]
fn a_long_chain_held_only_at_its_end_does_not_overflow() {
    const N: i64 = 30_000;
    for trims in [false, true] {
        let mut nodes = vec![
            node(12, 1, &[("body_type", Val::I(3)), ("region", Val::I(2))]),
            node(19, 2, &[("type", Val::C(b'V')), ("shell", Val::I(3))]),
            node(13, 3, &[("face", Val::I(5))]),
            node(50, 4, &[("normal", Val::V3([0.0, 0.0, 1.0])), ("x_axis", Val::V3([1.0, 0.0, 0.0])), ("sense", Val::C(b'+'))]),
            node(14, 5, &[("surface", Val::I(4)), ("loop", Val::I(6)), ("next", Val::I(7)), ("sense", Val::C(b'+')), ("tolerance", Val::F(NULL))]),
            node(15, 6, &[("halfedge", Val::I(1_000_000))]),
            node(30, 8, &[("direction", Val::V3([1.0, 0.0, 0.0])), ("sense", Val::C(b'+'))]),
            node(40, 9, &[("hvec", Val::AV(vec![[0.0; 3], [0.01, 0.0, 0.0]]))]),
        ];
        // edge k of the first face's loop reaches link k of the chain, through the surfaces of its intersection curve
        for k in 0..N {
            let next = if k + 1 < N { 1_000_000 + k + 1 } else { 1_000_000 };
            nodes.push(node(17, 1_000_000 + k, &[("forward", Val::I(next)), ("edge", Val::I(2_000_000 + k)), ("sense", Val::C(b'+'))]));
            nodes.push(node(16, 2_000_000 + k, &[("halfedge", Val::I(1_000_000 + k)), ("curve", Val::I(3_000_000 + k)), ("tolerance", Val::F(NULL))]));
            // link k is an offset of the surface below, or a sweep of a trim of the curve below
            if trims {
                let below = if k == 0 { 8 } else { 4_000_000 + k - 1 };
                nodes.push(node(133, 4_000_000 + k, &[("basis_curve", Val::I(below)), ("sense", Val::C(b'+'))]));
                nodes.push(node(67, 5_000_000 + k, &[("section", Val::I(4_000_000 + k)), ("sweep", Val::V3([0.0, 0.0, 1.0])), ("sense", Val::C(b'+'))]));
            } else {
                let below = if k == 0 { 4 } else { 5_000_000 + k - 1 };
                nodes.push(node(60, 5_000_000 + k, &[("surface", Val::I(below)), ("offset", Val::F(1e-9)), ("sense", Val::C(b'+'))]));
            }
            nodes.push(node(38, 3_000_000 + k, &[("chart", Val::I(9)), ("surface", Val::AI(vec![5_000_000 + k, 4])), ("sense", Val::C(b'+'))]));
        }
        nodes.push(node(14, 7, &[("surface", Val::I(5_000_000 + N - 1)), ("sense", Val::C(b'+')), ("tolerance", Val::F(NULL))]));
        let bytes = file(&nodes, false, false);
        std::thread::Builder::new().stack_size(1 << 20).spawn(move || drop(import_xt(&bytes))).unwrap().join().unwrap();
    }
}

/// A ball whose one face points inwards in the file: the solid is reported, not quietly turned over.
#[test]
fn a_solid_that_is_inside_out_in_the_file_is_reported() {
    for (sense, inside_out) in [(b'+', false), (b'-', true)] {
        let nodes = vec![
            node(12, 1, &[("body_type", Val::I(1)), ("region", Val::I(2))]),
            node(19, 2, &[("type", Val::C(b'V')), ("next", Val::I(3))]),
            node(19, 3, &[("type", Val::C(b'S')), ("shell", Val::I(4))]),
            node(13, 4, &[("node_id", Val::I(1)), ("face", Val::I(5))]),
            node(14, 5, &[("node_id", Val::I(2)), ("tolerance", Val::F(NULL)), ("surface", Val::I(6)), ("sense", Val::C(sense))]),
            node(53, 6, &[("node_id", Val::I(3)), ("sense", Val::C(b'+')), ("radius", Val::F(0.01)), ("axis", Val::V3([0.0, 0.0, 1.0])), ("x_axis", Val::V3([1.0, 0.0, 0.0]))]),
        ];
        let got = import_xt(&file(&nodes, false, false)).unwrap();
        assert_eq!(got.parts[0].inside_out, inside_out, "{:?}", got.parts[0].refused);
    }
}
