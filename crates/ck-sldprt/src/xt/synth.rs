//! Test-only writer of bare part files, neutral binary and text, and the small synthetic bodies the tests read.

use super::*;

pub const NULL: f64 = NULL_REAL;

pub fn node(ty: u16, index: i64, set: &[(&str, Val)]) -> Node {
    let layout = base_layout(ty).unwrap();
    let vals = layout
        .iter()
        .map(|f| set.iter().find(|s| s.0 == f.name).map(|s| s.1.clone()).unwrap_or_else(|| zero(f)))
        .collect();
    for (name, _) in set {
        assert!(layout.iter().any(|f| f.name == *name), "type {ty} has no field {name}");
    }
    Node { index, ty, layout: Rc::new(layout), vals }
}

/// Like [`node`], with the schema changed: the field `name` is renamed, as a later version might drop it.
pub fn without_field(mut n: Node, name: &str) -> Node {
    let mut l = (*n.layout).clone();
    l.iter_mut().find(|f| f.name == name).unwrap().name = format!("{name}_2");
    n.layout = Rc::new(l);
    n
}

fn zero(f: &Field) -> Val {
    let k = if f.n == VAR { 0 } else { f.n as usize };
    match (f.kind, f.n) {
        (b'f', 1) => Val::F(0.0),
        (b'f', _) => Val::AF(vec![0.0; k]),
        (b'v' | b'h', 1) => Val::V3([0.0; 3]),
        (b'v' | b'h', _) => Val::AV(vec![[0.0; 3]; k]),
        (b'i', 1) => Val::V2([0.0; 2]),
        (b'b', 1) => Val::V6([0.0; 6]),
        (b'c', 1) => Val::C(b'+'),
        (b'c', _) => Val::AS(vec![0; k]),
        (b'l', 1) => Val::B(false),
        (b'l', _) => Val::AB(vec![false; k]),
        (_, 1) => Val::I(0),
        _ => Val::AI(vec![0; k]),
    }
}

/// The encoder: `text` or neutral binary.
struct W {
    text: bool,
    o: Vec<u8>,
}

impl W {
    fn num(&mut self, t: String) {
        self.o.extend_from_slice(t.as_bytes());
        self.o.push(b' ');
    }
    fn u8(&mut self, v: i64) {
        if self.text { self.num(v.to_string()) } else { self.o.push(v as u8) }
    }
    fn i16(&mut self, v: i64) {
        if !self.text { self.o.extend_from_slice(&(v as i16).to_be_bytes()) } else if v == NULL_INT { self.o.push(b'?') } else { self.num(v.to_string()) }
    }
    fn u16(&mut self, v: i64) {
        if self.text { self.num(v.to_string()) } else { self.o.extend_from_slice(&(v as u16).to_be_bytes()) }
    }
    fn i32(&mut self, v: i64) {
        if !self.text { self.o.extend_from_slice(&(v as i32).to_be_bytes()) } else if v == NULL_INT { self.o.push(b'?') } else { self.num(v.to_string()) }
    }
    fn f64(&mut self, v: f64) {
        if !self.text { self.o.extend_from_slice(&v.to_be_bytes()) } else if v == NULL_REAL { self.o.push(b'?') } else { self.num(format!("{v:e}")) }
    }
    fn vec3(&mut self, v: [f64; 3]) {
        if self.text && v == [NULL_REAL; 3] {
            self.o.push(b'?');
        } else {
            v.iter().for_each(|&x| self.f64(x));
        }
    }
    fn logical(&mut self, b: bool) {
        self.o.push(if self.text { if b { b'T' } else { b'F' } } else { b as u8 });
    }
    fn chars(&mut self, s: &[u8]) {
        for &c in s {
            match c {
                0 if self.text => self.o.extend_from_slice(b"\\0"),
                b'\n' if self.text => self.o.extend_from_slice(b"\\r"),
                b'\r' if self.text => self.o.extend_from_slice(b"\\n"),
                b'\\' if self.text => self.o.extend_from_slice(b"\\\\"),
                c => self.o.push(c),
            }
        }
    }
    fn index(&mut self, v: i64) {
        if self.text { self.num(v.to_string()) } else { super::write13::index(&mut self.o, v) }
    }
    fn string(&mut self, s: &str) {
        self.u8(s.len() as i64);
        self.chars(s.as_bytes());
    }
    fn field_def(&mut self, f: &Field) {
        self.string(&f.name);
        let ptr = f.kind == b'p';
        self.u16(if ptr { 12 } else { 0 });
        self.index(match f.n {
            VAR => 1,
            1 => 0,
            n => n as i64,
        });
        if !ptr {
            self.string(std::str::from_utf8(&[f.kind]).unwrap());
        }
        if f.n == VAR {
            self.logical(true);
        }
    }
    /// Schema info of a type's first node: "as the base" or an edit script that deletes every base field and inserts the
    /// node's own; a full definition for a type the base lacks.
    fn schema_info(&mut self, n: &Node) {
        let base = base_layout(n.ty);
        let same = base.as_ref().is_some_and(|b| b.len() == n.layout.len() && b.iter().zip(n.layout.iter()).all(|(a, b)| a.name == b.name && a.kind == b.kind && a.n == b.n));
        if same {
            return self.u8(255);
        }
        self.u8(n.layout.len() as i64);
        match base {
            Some(b) => {
                b.iter().for_each(|_| self.o.push(b'D'));
                for f in n.layout.iter() {
                    self.o.push(b'I');
                    self.field_def(f);
                }
                self.o.push(b'Z');
            }
            None => {
                self.string("NAME");
                self.string("description");
                n.layout.iter().for_each(|f| self.field_def(f));
            }
        }
    }
    fn value(&mut self, f: &Field, v: &Val) {
        match v {
            Val::I(x) => self.int(f.kind, *x),
            Val::AI(a) => a.iter().for_each(|&x| self.int(f.kind, x)),
            Val::F(x) => self.f64(*x),
            Val::AF(a) => a.iter().for_each(|&x| self.f64(x)),
            Val::V2(a) => a.iter().for_each(|&x| self.f64(x)),
            Val::V6(a) => a.iter().for_each(|&x| self.f64(x)),
            Val::V3(a) => self.vec3(*a),
            Val::AV(a) => a.iter().for_each(|&x| self.vec3(x)),
            Val::B(b) => self.logical(*b),
            Val::AB(a) => a.iter().for_each(|&b| self.logical(b)),
            Val::C(c) => self.chars(&[*c]),
            Val::AS(a) => self.chars(a),
        }
    }
    fn int(&mut self, kind: u8, x: i64) {
        match kind {
            b'p' => self.index(x),
            b'd' | b't' => self.i32(x),
            b'n' => self.i16(x),
            b'w' => self.u16(x),
            _ => self.u8(x),
        }
    }
}

/// How many elements the variable field of `n` holds.
fn var_len(n: &Node) -> Option<usize> {
    let f = n.layout.iter().position(|f| f.n == VAR)?;
    Some(match &n.vals[f] {
        Val::AI(a) => a.len(),
        Val::AF(a) => a.len(),
        Val::AV(a) => a.len(),
        Val::AB(a) => a.len(),
        Val::AS(a) => a.len(),
        _ => 0,
    })
}

/// A file of `nodes`, behind the text preamble. `embedded`: with a base-13006 schema embedded, else a version-13 transmit
/// (whose nodes must be in the base layouts).
pub fn file(nodes: &[Node], text: bool, embedded: bool) -> Vec<u8> {
    let schema = if embedded { "SCH_3000000_30000_13006" } else { "SCH_1300135_13006" };
    file_as(nodes, text, schema, ": TRANSMIT FILE created by modeller version 3000000")
}

pub fn file_as(nodes: &[Node], text: bool, schema: &str, modeller: &str) -> Vec<u8> {
    let embedded = schema.split('_').count() == 4;
    let mut w = W { text, o: vec![] };
    if text {
        w.o.push(b'T');
        w.num(modeller.len().to_string());
        w.chars(modeller.as_bytes());
        w.num(schema.len().to_string());
        w.chars(schema.as_bytes());
    } else {
        w.o.extend_from_slice(b"PS\0\0");
        w.i16(modeller.len() as i64);
        w.chars(modeller.as_bytes());
        w.i32(schema.len() as i64);
        w.chars(schema.as_bytes());
    }
    if embedded {
        w.u16(205);
    }
    w.i32(0); // user field size
    let mut seen = std::collections::HashSet::new();
    for n in nodes {
        w.u16(n.ty as i64);
        if embedded && seen.insert(n.ty) {
            w.schema_info(n);
        }
        if let Some(k) = var_len(n) {
            w.i32(k as i64);
        }
        w.index(n.index);
        for (f, v) in n.layout.iter().zip(&n.vals) {
            w.value(f, v);
        }
    }
    w.u16(1);
    w.index(0);
    let mut out = format!("**ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz**************************\n**PARASOLID !\"#$%&'()*+,-./:;<=>?@[\\]^_`{{|}}~0123456789**************************\n**PART1;\nAPPL=test;FORMAT={};\n**PART2;\nSCH={schema};\nUSFLD_SIZE=0;\n**PART3;\n**END_OF_HEADER*****************************************************************\n", if text { "text" } else { "binary" }).into_bytes();
    if text {
        for line in w.o.chunks(80) {
            out.extend_from_slice(line);
            out.push(b'\n');
        }
    } else {
        out.extend_from_slice(&w.o);
    }
    out
}

// ------------------------------------------------------------------ synthetic bodies

struct Gen {
    nodes: Vec<Node>,
    next: i64,
}

impl Gen {
    fn take(&mut self, k: usize) -> Vec<i64> {
        let v: Vec<i64> = (0..k as i64).map(|i| self.next + i).collect();
        self.next += k as i64;
        v
    }
    fn attribute(&mut self, owner: i64, name: &str, values: (u16, Val)) {
        let [a, d, s, v] = self.take(4)[..] else { unreachable!() };
        self.nodes.push(node(81, a, &[("definition", Val::I(d)), ("owner", Val::I(owner)), ("fields", Val::AI(vec![v]))]));
        self.nodes.push(node(80, d, &[("identifier", Val::I(s)), ("fields", Val::AI(vec![2]))]));
        self.nodes.push(node(79, s, &[("string", Val::AS(name.as_bytes().to_vec()))]));
        self.nodes.push(node(values.0, v, &[("values", values.1)]));
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn unit(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    [a[0] / l, a[1] / l, a[2] / l]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// A body of planar faces: `faces` lists the points of each, counter-clockwise seen from outside. `solid`: a closed solid,
/// else a sheet body. `first` is the first node index used; node ids count from 1 in every body.
pub fn planar_body(first: i64, points: &[[f64; 3]], faces: &[Vec<usize>], solid: bool, name: Option<&str>) -> Vec<Node> {
    let mut g = Gen { nodes: vec![], next: first };
    let [body, void, inner] = g.take(3)[..] else { unreachable!() };
    let shell = g.take(1)[0];
    let nf = faces.len();
    let (fs, loops, planes) = (g.take(nf), g.take(nf), g.take(nf));
    let (verts, pts) = (g.take(points.len()), g.take(points.len()));
    // edges by vertex pair, in the direction first met; the fins of each face in order
    let mut edges: Vec<(usize, usize)> = vec![];
    let mut fins: Vec<Vec<(usize, bool)>> = vec![];
    for f in faces {
        let mut ring = vec![];
        for i in 0..f.len() {
            let (a, b) = (f[i], f[(i + 1) % f.len()]);
            match edges.iter().position(|&e| e == (b, a)) {
                Some(e) => ring.push((e, false)),
                None => {
                    edges.push((a, b));
                    ring.push((edges.len() - 1, true));
                }
            }
        }
        fins.push(ring);
    }
    let (es, lines) = (g.take(edges.len()), g.take(edges.len()));
    let plus = g.take(edges.len());
    let minus = g.take(edges.len());
    let fin_id = |e: usize, forward: bool| if forward { plus[e] } else { minus[e] };

    g.nodes.push(node(12, body, &[("body_type", Val::I(if solid { 1 } else { 3 })), ("region", Val::I(void))]));
    g.nodes.push(node(19, void, &[("type", Val::C(b'V')), ("next", Val::I(if solid { inner } else { 0 })), ("shell", Val::I(if solid { 0 } else { shell }))]));
    if solid {
        g.nodes.push(node(19, inner, &[("type", Val::C(b'S')), ("shell", Val::I(shell))]));
    }
    g.nodes.push(node(13, shell, &[("node_id", Val::I(1)), ("face", Val::I(fs[0]))]));
    for (k, f) in faces.iter().enumerate() {
        let id = |n: usize| Val::I(n as i64);
        g.nodes.push(node(14, fs[k], &[("node_id", id(k + 2)), ("tolerance", Val::F(NULL)), ("next", Val::I(*fs.get(k + 1).unwrap_or(&0))), ("loop", Val::I(loops[k])), ("surface", Val::I(planes[k])), ("sense", Val::C(b'+'))]));
        g.nodes.push(node(15, loops[k], &[("node_id", id(100 + k)), ("halfedge", Val::I(fin_id(fins[k][0].0, fins[k][0].1))), ("face", Val::I(fs[k]))]));
        let x = unit(sub(points[f[1]], points[f[0]]));
        let n = unit(cross(x, sub(points[f[2]], points[f[0]])));
        g.nodes.push(node(50, planes[k], &[("node_id", id(200 + k)), ("sense", Val::C(b'+')), ("pvec", Val::V3(points[f[0]])), ("normal", Val::V3(n)), ("x_axis", Val::V3(x))]));
        let ring = &fins[k];
        for (i, &(e, forward)) in ring.iter().enumerate() {
            let next = ring[(i + 1) % ring.len()];
            let (a, b) = edges[e];
            g.nodes.push(node(
                17,
                fin_id(e, forward),
                &[("loop", Val::I(loops[k])), ("forward", Val::I(fin_id(next.0, next.1))), ("vertex", Val::I(verts[if forward { b } else { a }])), ("other", Val::I(fin_id(e, !forward))), ("edge", Val::I(es[e])), ("sense", Val::C(if forward { b'+' } else { b'-' }))],
            ));
        }
    }
    // a boundary edge of a sheet has a fin of no loop for its other side, which carries the second vertex
    for (e, &(a, _)) in edges.iter().enumerate() {
        if !fins.iter().flatten().any(|&f| f == (e, false)) {
            g.nodes.push(node(17, minus[e], &[("vertex", Val::I(verts[a])), ("other", Val::I(plus[e])), ("edge", Val::I(es[e])), ("sense", Val::C(b'-'))]));
        }
    }
    for (i, p) in points.iter().enumerate() {
        g.nodes.push(node(18, verts[i], &[("node_id", Val::I(300 + i as i64)), ("point", Val::I(pts[i])), ("tolerance", Val::F(NULL))]));
        g.nodes.push(node(29, pts[i], &[("pvec", Val::V3(*p))]));
    }
    for (e, &(a, b)) in edges.iter().enumerate() {
        g.nodes.push(node(16, es[e], &[("node_id", Val::I(400 + e as i64)), ("tolerance", Val::F(NULL)), ("halfedge", Val::I(plus[e])), ("curve", Val::I(lines[e]))]));
        g.nodes.push(node(30, lines[e], &[("node_id", Val::I(500 + e as i64)), ("sense", Val::C(b'+')), ("pvec", Val::V3(points[a])), ("direction", Val::V3(unit(sub(points[b], points[a]))))]));
    }
    if let Some(n) = name {
        g.attribute(body, "SDL/TYSA_NAME", (84, Val::AS(n.as_bytes().to_vec())));
    }
    g.attribute(fs[0], "SDL/TYSA_COLOUR", (83, Val::AF(vec![1.0, 0.5, 0.0])));
    g.nodes
}

/// A 10 mm cube (the file is in metres) with its corner at `x` metres.
pub fn cube(first: i64, x: f64, name: Option<&str>) -> Vec<Node> {
    let s = 0.01;
    let points: Vec<[f64; 3]> = (0..8).map(|i| [x + s * (i & 1) as f64, s * ((i >> 1) & 1) as f64, s * ((i >> 2) & 1) as f64]).collect();
    let faces: Vec<Vec<usize>> = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]].iter().map(|f| f.to_vec()).collect();
    planar_body(first, &points, &faces, true, name)
}

/// A 10 x 10 mm square sheet body.
pub fn square(first: i64) -> Vec<Node> {
    let points = [[0.0, 0.0, 0.05], [0.01, 0.0, 0.05], [0.01, 0.01, 0.05], [0.0, 0.01, 0.05]];
    planar_body(first, &points, &[vec![0, 1, 2, 3]], false, Some("Sheet"))
}
