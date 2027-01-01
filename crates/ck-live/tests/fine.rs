//! What is drawn has the area of the faces it shows: holes that meet, lie on top of each other and change places, and walls that open.
mod part;
use ck_live::{Path, Take};
use part::*;
use std::collections::BTreeMap;

const AT: [f64; 13] = [0.02, 0.13, 0.27, 0.41, 0.46, 0.49, 0.52, 0.55, 0.63, 0.71, 0.84, 0.93, 0.99];

/// Two holes of one feature, 8 mm apart along y at 0 and as far the other way at 1; they meet at 6.6 mm.
fn swap(s: f64) -> Built {
    let y = 4.0 - 8.0 * s;
    let centres = format!(r#"{{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"h1","x":0,"y":{y}}},{{"id":"h2","x":0,"y":{}}}],"entities":[{{"type":"point","id":"e1","p":"h1"}},{{"type":"point","id":"e2","p":"h2"}}],"constraints":[]}}"#, -y);
    build(&[sketch("F1", "top", &PLATE, &[]), extrude("F2", "add", "F1", 10.0), centres, r#"{"type":"hole","id":"F4","sketch":"F3","kind":"simple","diameter":6.6,"end":"through","flip":true}"#.into()].join(","))
}

/// A round notch in the side of the plate: a sliver of an arc at 0, most of a circle at 1.
fn notch(s: f64) -> Built {
    build(&[sketch("F1", "top", &PLATE, &[]), extrude("F2", "add", "F1", 10.0), sketch("F3", "top", &[], &[(0.0, 24.9 - 9.0 * s, 5.0)]), extrude("F4", "cut", "F3", 30.0)].join(","))
}

/// A disc under a block that uncovers its rim: 26 degrees of it at 0, 309 at 1.
fn rim(s: f64) -> Built {
    let x = 9.6 - 18.4 * s;
    let block = [(-30.0, -15.0), (x, -15.0), (x, 15.0), (-30.0, 15.0)];
    build(&[sketch("F1", "top", &block, &[]), extrude("F2", "add", "F1", 10.0), sketch("F3", "top", &[], &[(0.0, 0.0, 9.85)]), extrude("F4", "add", "F3", 6.0)].join(","))
}

/// A narrow tab at a plate whose end comes near two holes, and passes them from 1.2 on.
fn tab(s: f64) -> Built {
    let x = 60.0 - 40.0 * s;
    let plate = [(-30.0, -20.0), (0.0, -20.0), (0.0, -7.0), (x, -7.0), (x, 7.0), (0.0, 7.0), (0.0, 20.0), (-30.0, 20.0)];
    build(&[sketch("F1", "top", &plate, &[(16.0, 3.5, 2.0), (16.0, -3.5, 2.0)]), extrude("F2", "add", "F1", 5.0)].join(","))
}

/// A box with a round hole in a round boss: the wall between them is 4 - s thick.
fn wall(s: f64) -> Built {
    let plate = [(-30.0, -30.0), (30.0, -30.0), (30.0, 30.0), (-30.0, 30.0)];
    let boss = [sketch("F3", "top", &[], &[(0.0, 0.0, 20.0)]), extrude("F4", "add", "F3", 25.0), sketch("F5", "top", &[], &[(0.0, 0.0, 16.0 + s)]), extrude("F6", "cut", "F5", 40.0)];
    build(&[vec![sketch("F1", "top", &plate, &[]), extrude("F2", "add", "F1", 5.0)], boss.to_vec()].concat().join(","))
}

/// Area of the triangles of every face, in the order the faces come in.
fn drawn(positions: &[f32], tris: &[u32]) -> Vec<f64> {
    let mut at = positions.chunks(9).map(|t| {
        let t: Vec<f64> = t.iter().map(|&x| x as f64).collect();
        let p = |k: usize| ck_geom::Vec3::new(t[3 * k], t[3 * k + 1], t[3 * k + 2]);
        0.5 * (p(1) - p(0)).cross(p(2) - p(0)).len()
    });
    tris.iter().map(|&n| at.by_ref().take(n as usize).sum()).collect()
}

/// The points of every edge drawn, in the order they come in.
fn lines(m: &ck_live::path::FrameMesh) -> Vec<(u32, Vec<ck_geom::Vec3>)> {
    let mut at = m.edge_xyz.chunks(3).map(|p| ck_geom::Vec3::new(p[0] as f64, p[1] as f64, p[2] as f64));
    m.edges.iter().zip(&m.edge_pts).map(|(&e, &n)| (e, at.by_ref().take(n as usize).collect())).collect()
}

/// Length of a line through points, and the longest stretch between two of them.
fn length(p: &[ck_geom::Vec3]) -> (f64, f64) {
    p.windows(2).map(|w| (w[1] - w[0]).len()).fold((0.0, 0.0), |a, l| (a.0 + l, a.1.max(l)))
}

/// Draws `at` one after the other, each as what changed since the last; how many are proven. Every one of those shows each face with its
/// area to 3 %, and each arc with points about as close as a rebuild has them.
fn check(p: &mut Path, make: fn(f64) -> Built, at: &[f64]) -> usize {
    let (mut n, mut since, mut held, mut edges) = (0, None, BTreeMap::new(), BTreeMap::new());
    for &s in at {
        let f = p.frame(s, true, since, true);
        let Some(m) = f.mesh else {
            assert!(!f.proven);
            continue;
        };
        if m.full {
            held.clear();
            edges.clear();
        }
        held.extend(m.faces.iter().copied().zip(drawn(&m.positions, &m.tris)));
        edges.extend(lines(&m));
        since = Some(f.no);
        if !f.proven {
            continue;
        }
        n += 1;
        let (b, real) = (f.body.unwrap(), make(s));
        let names: Vec<_> = b.face_ids().collect();
        assert_eq!(held.len(), names.len());
        for (i, a) in &held {
            let id = b.face_id_str(names[*i as usize]);
            let own = real.face_ids().find(|g| real.face_id_str(*g) == id).unwrap();
            let want = ck_topo::mass::faces_moments(&real, &[own], ck_geom::Vec3::ZERO).area;
            assert!((a - want).abs() < 0.03 * want + 0.05, "{id} at {s}: {a} drawn, {want} built");
        }
        let mut built = ck_live::Path::default();
        built.add(s, real, "");
        for (_, p) in lines(&built.frame(s, true, None, false).mesh.unwrap()) {
            // (the same line: as long, with the same ends)
            let same = |q: &&Vec<ck_geom::Vec3>| [q[0], q[q.len() - 1]].iter().zip([p[0], p[p.len() - 1]]).all(|(a, b)| (*a - b).len() < 1e-4) && (length(q).0 / length(&p).0 - 1.0).abs() < 0.2;
            let near = edges.values().filter(same).map(|q| length(q).1).fold(f64::INFINITY, f64::min);
            assert!(p.len() < 3 || near <= 1.3 * length(&p).1, "at {s} points {near} apart, {} in a rebuild", length(&p).1);
        }
    }
    n
}

#[test]
fn holes_that_change_places() {
    // whatever sample comes first
    for order in [[0.0, 0.3, 0.45, 0.48, 0.53, 0.56, 0.7, 1.0], [0.48, 0.53, 0.0, 1.0, 0.45, 0.56, 0.3, 0.7], [1.0, 0.48, 0.7, 0.45, 0.53, 0.0, 0.3, 0.56], [0.5, 0.48, 0.53, 0.45, 0.56, 0.3, 0.7, 1.0]] {
        let mut p = Path::default();
        let mut sent = Path::default();
        for s in order {
            p.add(s, swap(s), "");
            let mut own = Path::default();
            own.add_like(&sent, s, swap(s), "", None);
            Take::from_block(&own.export(s, true).unwrap()).unwrap().finish(&mut sent).unwrap();
        }
        assert_eq!(check(&mut p, swap, &order), 8);
        assert_eq!(check(&mut sent, swap, &order), 8);
        let n = check(&mut p, swap, &AT);
        assert_eq!(check(&mut sent, swap, &AT), n);
        assert!(n >= 2, "{n} proven of {order:?}");
    }
}

#[test]
fn a_rim_that_comes_free() {
    for order in [[0.0, 0.2, 0.4, 0.6, 0.8, 1.0], [0.8, 0.0, 1.0, 0.4, 0.6, 0.2]] {
        let mut p = Path::default();
        order.iter().for_each(|&s| { p.add(s, rim(s), ""); });
        assert_eq!(check(&mut p, rim, &order), 6);
        let n = check(&mut p, rim, &AT);
        assert!(n >= 8, "{n} proven");
    }
}

#[test]
fn triangles_made_where_a_hole_was_gone_are_not_kept() {
    let mut p = Path::default();
    p.add(0.0, tab(0.0), "");
    p.add(1.0, tab(1.0), "");
    p.add(0.4, tab(0.4), "");
    // out past the holes and back again
    for far in [1.5, 2.0, 2.8, 4.0] {
        assert_eq!(check(&mut p, tab, &[1.0, far, 1.0, 0.7, 0.2, 0.0, 0.9]), 6, "after {far}");
    }
}

#[test]
fn a_wall_thinner_than_the_mesh_is_fine() {
    let mut p = Path::default();
    for s in [0.0, 3.99, 1.3] {
        p.add(s, wall(s), "");
    }
    // (at 3.99 the wall is thinner than the chords of its rims are off them)
    assert_eq!(check(&mut p, wall, &[3.99, 0.5, 3.0]), 3);
}

#[test]
fn an_arc_that_grows() {
    for order in [[0.0, 0.2, 0.4, 0.6, 0.8, 1.0], [1.0, 0.0, 0.6, 0.2, 0.8, 0.4]] {
        let mut p = Path::default();
        order.iter().for_each(|&s| { p.add(s, notch(s), ""); });
        assert_eq!(check(&mut p, notch, &order), 6);
        check(&mut p, notch, &AT);
    }
}
