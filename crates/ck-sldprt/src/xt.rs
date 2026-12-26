//! Phase B (part 1): Parasolid XT transmit reader, neutral binary and text (the same node stream; see [`Rd`]).
//!
//! Physical layout (see the open sources listed in THIRD_PARTY.md; the structure of the reader, the base schema
//! SCH_13006 field tables and the edit-script rules follow BlinkingSun/sldprt2step, Apache-2.0):
//!
//! * header `PS 00 00`, short-prefixed modeller string, int-prefixed schema name `SCH_<modeller>_<schema>_<base>`, a
//!   short (max node types), an int (user field size, must be 0);
//! * nodes: u16 type; on the first occurrence of a type the embedded schema info (`0xFF` = identical to the base
//!   schema, else an edit script `C`opy / `D`elete / `I`nsert / `A`ppend ... `Z` against the base layout, or a full
//!   definition for types the base does not know); for variable-length types an i32 element count; the node index;
//!   then the fields;
//! * terminator: type 1 followed by index 0;
//! * pointers and positive integers: i16 `r`; if negative a second i16 `q` follows; value = q*32767 + |r| - 1.
//!   Null markers: int -32764, double -3.14158e13.
//!
//! Every read is bounds-checked; errors are structured (`xt.*`).

use crate::error::{Limits, SldprtError, R};
use std::collections::HashMap;
use std::rc::Rc;

pub const VAR: i32 = -1;

#[derive(Debug, Clone)]
pub struct Field {
    pub name: String,
    pub kind: u8,
    pub n: i32,
}

fn f(name: &str, kind: char, n: i32) -> Field {
    Field { name: name.to_string(), kind: kind as u8, n }
}
fn f1(name: &str, kind: char) -> Field {
    f(name, kind, 1)
}

pub type Layout = Vec<Field>;

#[derive(Debug, Clone, PartialEq)]
pub enum Val {
    I(i64),
    F(f64),
    B(bool),
    C(u8),
    V3([f64; 3]),
    V2([f64; 2]),
    V6([f64; 6]),
    AI(Vec<i64>),
    AF(Vec<f64>),
    AV(Vec<[f64; 3]>),
    AB(Vec<bool>),
    AS(Vec<u8>),
}

#[derive(Debug, Clone)]
pub struct Node {
    pub index: i64,
    pub ty: u16,
    layout: Rc<Layout>,
    vals: Vec<Val>,
}

impl Node {
    pub fn val(&self, name: &str) -> Option<&Val> {
        self.layout.iter().position(|x| x.name == name).map(|i| &self.vals[i])
    }
    /// Integer / pointer field (0 when absent).
    pub fn i(&self, name: &str) -> i64 {
        match self.val(name) {
            Some(Val::I(v)) => *v,
            Some(Val::C(c)) => *c as i64,
            Some(Val::B(b)) => *b as i64,
            _ => 0,
        }
    }
    pub fn f(&self, name: &str) -> f64 {
        match self.val(name) {
            Some(Val::F(v)) => *v,
            _ => 0.0,
        }
    }
    pub fn b(&self, name: &str) -> bool {
        matches!(self.val(name), Some(Val::B(true)))
    }
    pub fn c(&self, name: &str) -> u8 {
        match self.val(name) {
            Some(Val::C(c)) => *c,
            _ => 0,
        }
    }
    /// `+` sense chars.
    pub fn plus(&self, name: &str) -> bool {
        self.c(name) == b'+'
    }
    pub fn v3(&self, name: &str) -> [f64; 3] {
        match self.val(name) {
            Some(Val::V3(v)) => *v,
            _ => [0.0; 3],
        }
    }
    pub fn af(&self, name: &str) -> &[f64] {
        match self.val(name) {
            Some(Val::AF(v)) => v,
            _ => &[],
        }
    }
    pub fn ai(&self, name: &str) -> &[i64] {
        match self.val(name) {
            Some(Val::AI(v)) => v,
            _ => &[],
        }
    }
    pub fn av(&self, name: &str) -> &[[f64; 3]] {
        match self.val(name) {
            Some(Val::AV(v)) => v,
            _ => &[],
        }
    }
    pub fn pair(&self, name: &str) -> [f64; 2] {
        match self.val(name) {
            Some(Val::V2(v)) => *v,
            Some(Val::AF(v)) if v.len() >= 2 => [v[0], v[1]],
            _ => [0.0; 2],
        }
    }
    /// All fields with their names (debugging / census tools).
    pub fn dump(&self) -> Vec<(&str, &Val)> {
        self.layout.iter().zip(self.vals.iter()).map(|(f, v)| (f.name.as_str(), v)).collect()
    }
    pub fn name(&self) -> String {
        node_name(self.ty).map(|s| s.to_string()).unwrap_or_else(|| format!("TYPE_{}", self.ty))
    }
}

#[derive(Debug, Default)]
pub struct XtFile {
    pub modeller: String,
    pub schema_id: String,
    pub partition: bool,
    pub nodes: HashMap<i64, Node>,
    pub root_index: i64,
    pub trailing_bytes: usize,
    pub schema_log: Vec<String>,
    /// The file embeds its schema (`SCH_<modeller>_<schema>_13006`, version 14 and later). `false` for a transmit of
    /// version 13 or before (`SCH_<modeller>_13006`), whose nodes follow the base schema with no schema info at all.
    pub embedded: bool,
}

impl XtFile {
    pub fn get(&self, index: i64) -> Option<&Node> {
        if index <= 0 {
            None
        } else {
            self.nodes.get(&index)
        }
    }
    /// Node referenced by pointer field `field` of `n`.
    pub fn deref(&self, n: &Node, field: &str) -> Option<&Node> {
        self.get(n.i(field))
    }
    /// Follow `next_field` from `head` (cycle- and length-safe).
    pub fn chain<'a>(&'a self, head: Option<&'a Node>, next_field: &str) -> Vec<&'a Node> {
        let mut out = vec![];
        let mut seen = std::collections::HashSet::new();
        let mut cur = head;
        while let Some(n) = cur {
            if !seen.insert(n.index) || out.len() > 5_000_000 {
                break;
            }
            out.push(n);
            cur = self.deref(n, next_field);
        }
        out
    }
    pub fn census(&self) -> Vec<(String, usize)> {
        let mut m: std::collections::BTreeMap<String, usize> = Default::default();
        for n in self.nodes.values() {
            *m.entry(n.name()).or_default() += 1;
        }
        m.into_iter().collect()
    }
}

pub fn node_name(t: u16) -> Option<&'static str> {
    Some(match t {
        2 => "WORKSPACE", 3 => "PARTITION", 4 => "PMARK", 10 => "ASSEMBLY", 11 => "INSTANCE", 12 => "BODY", 13 => "SHELL", 14 => "FACE", 15 => "LOOP", 16 => "EDGE", 17 => "HALFEDGE",
        18 => "VERTEX", 19 => "REGION", 29 => "POINT", 30 => "LINE", 31 => "CIRCLE", 32 => "ELLIPSE", 38 => "INTERSECTION", 40 => "CHART",
        41 => "LIMIT", 45 => "BSPLINE_VERTICES", 50 => "PLANE", 51 => "CYLINDER", 52 => "CONE", 53 => "SPHERE", 54 => "TORUS",
        56 => "BLENDED_EDGE", 59 => "BLEND_BOUND", 60 => "OFFSET_SURF", 67 => "SWEPT_SURF", 68 => "SPUN_SURF", 70 => "LIST",
        74 => "POINTER_LIS_BLOCK", 79 => "ATT_DEF_ID", 80 => "ATTRIB_DEF", 81 => "ATTRIBUTE", 82 => "INT_VALUES", 83 => "REAL_VALUES",
        84 => "CHAR_VALUES", 85 => "POINT_VALUES", 86 => "VECTOR_VALUES", 87 => "AXIS_VALUES", 88 => "TAG_VALUES",
        89 => "DIRECTION_VALUES", 90 => "FEATURE", 91 => "MEMBER_OF_FEATURE", 98 => "UNICODE_VALUES", 99 => "FIELD_NAMES",
        100 => "TRANSFORM", 101 => "WORLD", 102 => "KEY", 120 => "PE_SURF", 121 => "INT_PE_DATA", 122 => "EXT_PE_DATA",
        124 => "B_SURFACE", 125 => "SURFACE_DATA", 126 => "NURBS_SURF", 127 => "KNOT_MULT", 128 => "KNOT_SET", 130 => "PE_CURVE",
        133 => "TRIMMED_CURVE", 134 => "B_CURVE", 135 => "CURVE_DATA", 136 => "NURBS_CURVE", 137 => "SP_CURVE", 141 => "GEOMETRIC_OWNER",
        163 => "HELIX_SU_FORM", 176 => "PART_XMT_BLOCK", 184 => "HELIX_CU_FORM", 185 => "POLYLINE_DATA", 189 => "PSM_MESH",
        200 => "POLYLINE", 201 => "MESH", 204 => "INTERSECTION_DATA", 229 => "TRANSFORM_PRECISION",
        _ => return None,
    })
}

fn common() -> Layout {
    vec![f1("node_id", 'd'), f1("attributes_features", 'p'), f1("owner", 'p'), f1("next", 'p'), f1("previous", 'p'), f1("geometric_owner", 'p'), f1("sense", 'c')]
}

fn cat(mut a: Layout, b: Layout) -> Layout {
    a.extend(b);
    a
}

/// Base schema SCH_13006 layouts. Types not listed are carried in full by the file. Fields added after V13 are not here:
/// files deliver them as embedded edits.
pub fn base_layout(t: u16) -> Option<Layout> {
    let p = |n: &str| f1(n, 'p');
    let v = |n: &str| f1(n, 'v');
    let fl = |n: &str| f1(n, 'f');
    let d = |n: &str| f1(n, 'd');
    Some(match t {
        2 => vec![f("ws", 'c', VAR)],
        3 => vec![p("current_pmark"), d("highest_id")],
        4 => vec![p("preceding"), p("first_following"), p("next_sibling"), p("prev_sibling"), d("n_new_nodes"), d("n_del_nodes"), d("n_copy_mod_nodes"), d("delta_key"), f1("delta_is_forward", 'u'), d("identifier")],
        10 => vec![d("highest_node_id"), p("attributes_features"), p("attribute_chains"), p("list"), p("surface"), p("curve"), p("point"), p("key"), fl("res_size"), fl("res_linear"), p("ref_instance"), p("next"), p("previous"), f1("state", 'u'), p("owner"), f1("type", 'u'), p("sub_instance")],
        11 => vec![d("node_id"), p("attributes_features"), f1("type", 'u'), p("part"), p("transform"), p("assembly"), p("next_in_part"), p("prev_in_part"), p("next_of_part"), p("prev_of_part")],
        12 => vec![d("highest_node_id"), p("attributes_features"), p("attribute_chains"), p("surface"), p("curve"), p("point"), p("key"), fl("res_size"), fl("res_linear"), p("ref_instance"), p("next"), p("previous"), f1("state", 'u'), p("owner"), f1("body_type", 'u'), f1("nom_geom_state", 'u'), p("shell"), p("boundary_surface"), p("boundary_curve"), p("boundary_point"), p("region"), p("edge"), p("vertex")],
        13 => vec![d("node_id"), p("attributes_features"), p("body"), p("next"), p("face"), p("edge"), p("vertex"), p("region"), p("front_face")],
        14 => vec![d("node_id"), p("attributes_features"), fl("tolerance"), p("next"), p("previous"), p("loop"), p("shell"), p("surface"), f1("sense", 'c'), p("next_on_surface"), p("previous_on_surface"), p("next_front"), p("previous_front"), p("front_shell")],
        15 => vec![d("node_id"), p("attributes_features"), p("halfedge"), p("face"), p("next")],
        16 => vec![d("node_id"), p("attributes_features"), fl("tolerance"), p("halfedge"), p("previous"), p("next"), p("curve"), p("next_on_curve"), p("previous_on_curve"), p("owner")],
        17 => vec![p("attributes_features"), p("loop"), p("forward"), p("backward"), p("vertex"), p("other"), p("edge"), p("curve"), p("next_at_vx"), f1("sense", 'c')],
        18 => vec![d("node_id"), p("attributes_features"), p("halfedge"), p("previous"), p("next"), p("point"), fl("tolerance"), p("owner")],
        19 => vec![d("node_id"), p("attributes_features"), p("body"), p("next"), p("previous"), p("shell"), f1("type", 'c')],
        29 => vec![d("node_id"), p("attributes_features"), p("owner"), p("next"), p("previous"), v("pvec")],
        30 => cat(common(), vec![v("pvec"), v("direction")]),
        31 => cat(common(), vec![v("centre"), v("normal"), v("x_axis"), fl("radius")]),
        32 => cat(common(), vec![v("centre"), v("normal"), v("x_axis"), fl("major_radius"), fl("minor_radius")]),
        38 => cat(common(), vec![f("surface", 'p', 2), p("chart"), p("start"), p("end")]),
        40 => vec![fl("base_parameter"), fl("base_scale"), d("chart_count"), fl("chordal_error"), fl("angular_error"), f("parameter_error", 'f', 2), f("hvec", 'h', VAR)],
        41 => vec![f1("type", 'c'), f("hvec", 'h', VAR)],
        45 => vec![f("vertices", 'f', VAR)],
        50 => cat(common(), vec![v("pvec"), v("normal"), v("x_axis")]),
        51 => cat(common(), vec![v("pvec"), v("axis"), fl("radius"), v("x_axis")]),
        52 => cat(common(), vec![v("pvec"), v("axis"), fl("radius"), fl("sin_half_angle"), fl("cos_half_angle"), v("x_axis")]),
        53 => cat(common(), vec![v("centre"), fl("radius"), v("axis"), v("x_axis")]),
        54 => cat(common(), vec![v("centre"), v("axis"), fl("major_radius"), fl("minor_radius"), v("x_axis")]),
        56 => cat(common(), vec![f1("blend_type", 'c'), f("surface", 'p', 2), p("spine"), f("range", 'f', 2), f("thumb_weight", 'f', 2), f("boundary", 'p', 2), p("start"), p("end")]),
        59 => cat(common(), vec![f1("boundary", 'n'), p("blend")]),
        60 => cat(common(), vec![f1("check", 'c'), f1("true_offset", 'l'), p("surface"), fl("offset"), fl("scale")]),
        67 => cat(common(), vec![p("section"), v("sweep"), fl("scale")]),
        68 => cat(common(), vec![p("profile"), v("base"), v("axis"), v("start"), v("end"), fl("start_param"), fl("end_param"), v("x_axis"), fl("scale")]),
        70 => vec![d("node_id"), p("owner"), p("next"), p("previous"), f1("list_type", 'u'), d("list_length"), d("block_length"), d("size_of_entry"), p("list_block")],
        74 => vec![d("n_entries"), p("next_block"), f("entries", 'p', VAR)],
        79 => vec![f("string", 'c', VAR)],
        80 => vec![p("next"), p("identifier"), d("type_id"), f("actions", 'u', 8), p("field_names"), f("legal_owners", 'l', 14), f("fields", 'u', VAR)],
        81 => vec![d("node_id"), p("definition"), p("owner"), p("next"), p("previous"), p("next_of_type"), p("previous_of_type"), f("fields", 'p', VAR)],
        82 => vec![f("values", 'd', VAR)],
        83 => vec![f("values", 'f', VAR)],
        84 => vec![f("values", 'c', VAR)],
        85 | 86 | 87 | 89 => vec![f("values", 'v', VAR)],
        88 => vec![f("values", 't', VAR)],
        90 => vec![d("node_id"), p("attributes_features"), p("owner"), p("next"), p("previous"), f1("type", 'u'), p("first_member")],
        91 => vec![d("dummy_node_id"), p("owning_feature"), p("owner"), p("next"), p("previous"), p("next_member"), p("previous_member")],
        98 => vec![f("values", 'w', VAR)],
        99 => vec![f("names", 'p', VAR)],
        100 => vec![d("node_id"), p("owner"), p("next"), p("previous"), f("rotation_matrix", 'f', 9), v("translation_vector"), fl("scale"), d("flag"), v("perspective_vector")],
        101 => vec![p("assembly"), p("attribute"), p("body"), p("transform"), p("surface"), p("curve"), p("point"), f1("alive", 'l'), p("attrib_def"), d("highest_id"), d("current_id")],
        102 => vec![f("string", 'c', VAR)],
        120 => cat(common(), vec![f1("type", 'c'), p("data"), p("tf"), f("internal_geom", 'p', VAR)]),
        121 => vec![d("geom_type"), p("real_array"), p("int_array")],
        122 => vec![p("key"), p("real_array"), p("int_array")],
        124 => cat(common(), vec![p("nurbs"), p("data")]),
        125 => vec![f1("original_uint", 'i'), f1("original_vint", 'i'), f1("extended_uint", 'i'), f1("extended_vint", 'i'), f1("self_int", 'u'), f1("original_u_start", 'c'), f1("original_u_end", 'c'), f1("original_v_start", 'c'), f1("original_v_end", 'c'), f1("extended_u_start", 'c'), f1("extended_u_end", 'c'), f1("extended_v_start", 'c'), f1("extended_v_end", 'c'), f1("analytic_form_type", 'c'), f1("swept_form_type", 'c'), f1("spun_form_type", 'c'), f1("blend_form_type", 'c'), p("analytic_form"), p("swept_form"), p("spun_form"), p("blend_form")],
        126 => vec![f1("u_periodic", 'l'), f1("v_periodic", 'l'), f1("u_degree", 'n'), f1("v_degree", 'n'), d("n_u_vertices"), d("n_v_vertices"), f1("u_knot_type", 'u'), f1("v_knot_type", 'u'), d("n_u_knots"), d("n_v_knots"), f1("rational", 'l'), f1("u_closed", 'l'), f1("v_closed", 'l'), f1("surface_form", 'u'), f1("vertex_dim", 'n'), p("bspline_vertices"), p("u_knot_mult"), p("v_knot_mult"), p("u_knots"), p("v_knots")],
        127 => vec![f("mult", 'n', VAR)],
        128 => vec![f("knots", 'f', VAR)],
        130 => cat(common(), vec![f1("type", 'c'), p("data"), p("tf"), f("internal_geom", 'p', VAR)]),
        133 => cat(common(), vec![p("basis_curve"), v("point_1"), v("point_2"), fl("parm_1"), fl("parm_2")]),
        134 => cat(common(), vec![p("nurbs"), p("data")]),
        135 => vec![f1("self_int", 'u'), p("analytic_form")],
        136 => vec![f1("degree", 'n'), d("n_vertices"), f1("vertex_dim", 'n'), d("n_knots"), f1("knot_type", 'u'), f1("periodic", 'l'), f1("closed", 'l'), f1("rational", 'l'), f1("curve_form", 'u'), p("bspline_vertices"), p("knot_mult"), p("knots")],
        137 => cat(common(), vec![p("surface"), p("b_curve"), p("original"), fl("tolerance_to_original")]),
        141 => vec![p("owner"), p("next"), p("previous"), p("shared_geometry")],
        163 => vec![v("axis_pt"), v("axis_dir"), f1("hand", 'c'), f1("turns", 'i'), fl("pitch"), fl("gap"), fl("tol")],
        184 => vec![v("axis_pt"), v("axis_dir"), v("point"), f1("hand", 'c'), f1("turns", 'i'), fl("pitch"), fl("tol")],
        _ => return None,
    })
}

fn is_variable(l: &Layout) -> bool {
    l.last().is_some_and(|x| x.n == VAR)
}

fn xerr(msg: impl Into<String>) -> SldprtError {
    SldprtError::new("xt.stream", msg)
}

/// The null values of the format (an integer and a double); a text transmit writes either as `?`.
const NULL_INT: i64 = -32764;
const NULL_REAL: f64 = -3.14158e13;

/// The node stream in either encoding. `text`: `b` is a text transmit with its line breaks removed; numbers are written in
/// characters and followed by one space, characters and logicals (`F` / `T`) by none, a null number is `?`, and in
/// character data `\\0` `\\n` `\\r` `\\\\` and `\\9` (nine spaces) are escapes (XT Format Reference, "Text").
struct Rd<'a> {
    b: &'a [u8],
    pos: usize,
    text: bool,
    /// Field values read into nodes so far.
    vals: usize,
}

impl<'a> Rd<'a> {
    fn raw(&mut self, k: usize) -> R<&'a [u8]> {
        let end = self.pos.checked_add(k).filter(|&e| e <= self.b.len()).ok_or_else(|| xerr(format!("truncated stream at offset {} (need {k} bytes)", self.pos)))?;
        let s = &self.b[self.pos..end];
        self.pos = end;
        Ok(s)
    }
    fn bytes<const N: usize>(&mut self) -> R<[u8; N]> {
        let mut a = [0u8; N];
        a.copy_from_slice(self.raw(N)?);
        Ok(a)
    }
    fn skip_spaces(&mut self) {
        while self.b.get(self.pos) == Some(&b' ') {
            self.pos += 1;
        }
    }
    /// The `?` of a null number (text only); consumed when there.
    fn null(&mut self) -> bool {
        if !self.text {
            return false;
        }
        self.skip_spaces();
        let null = self.b.get(self.pos) == Some(&b'?');
        self.pos += null as usize;
        null
    }
    /// One number of a text stream, up to and including its space.
    fn token(&mut self) -> R<&'a str> {
        self.skip_spaces();
        let at = self.pos;
        while self.b.get(self.pos).is_some_and(|&c| c != b' ') {
            if self.pos - at > 64 {
                return Err(xerr(format!("number too long at offset {at}")));
            }
            self.pos += 1;
        }
        let t = std::str::from_utf8(&self.b[at..self.pos]).map_err(|_| xerr(format!("bad number at offset {at}")))?;
        if t.is_empty() {
            return Err(xerr(format!("truncated stream at offset {at} (number expected)")));
        }
        self.pos += (self.pos < self.b.len()) as usize;
        Ok(t)
    }
    fn int(&mut self, lo: i64, hi: i64) -> R<i64> {
        let at = self.pos;
        let t = self.token()?;
        t.parse::<i64>().ok().filter(|v| (lo..=hi).contains(v)).ok_or_else(|| xerr(format!("bad integer `{t}` at offset {at}")))
    }
    fn u8(&mut self) -> R<u8> {
        if self.text {
            return Ok(self.int(0, 255)? as u8);
        }
        Ok(self.raw(1)?[0])
    }
    /// A character.
    fn ch(&mut self) -> R<u8> {
        let c = self.raw(1)?[0];
        if !self.text || c != b'\\' {
            return Ok(c);
        }
        match self.raw(1)?[0] {
            b'0' => Ok(0),
            b'n' => Ok(b'\r'),
            b'r' => Ok(b'\n'),
            b'\\' => Ok(b'\\'),
            o => Err(xerr(format!("unknown escape \\{} at offset {}", o as char, self.pos - 2))),
        }
    }
    /// `n` characters.
    fn chars(&mut self, n: usize) -> R<Vec<u8>> {
        if !self.text {
            return Ok(self.raw(n)?.to_vec());
        }
        let mut out = vec![];
        while out.len() < n {
            if self.b[self.pos.min(self.b.len())..].starts_with(b"\\9") {
                self.pos += 2;
                out.extend_from_slice(&[b' '; 9]);
            } else {
                out.push(self.ch()?);
            }
        }
        if out.len() != n {
            return Err(xerr(format!("a run of spaces runs past its string at offset {}", self.pos)));
        }
        Ok(out)
    }
    fn logical(&mut self) -> R<bool> {
        if !self.text {
            return Ok(self.raw(1)?[0] != 0);
        }
        self.skip_spaces();
        match self.raw(1)?[0] {
            b'T' => Ok(true),
            b'F' => Ok(false),
            _ => Err(xerr(format!("bad logical at offset {}", self.pos - 1))),
        }
    }
    fn i16(&mut self) -> R<i16> {
        if self.text {
            return Ok(if self.null() { NULL_INT as i16 } else { self.int(i16::MIN as i64, i16::MAX as i64)? as i16 });
        }
        Ok(i16::from_be_bytes(self.bytes()?))
    }
    fn u16(&mut self) -> R<u16> {
        if self.text {
            return Ok(self.int(0, u16::MAX as i64)? as u16);
        }
        Ok(u16::from_be_bytes(self.bytes()?))
    }
    fn i32(&mut self) -> R<i32> {
        if self.text {
            return Ok(if self.null() { NULL_INT as i32 } else { self.int(i32::MIN as i64, i32::MAX as i64)? as i32 });
        }
        Ok(i32::from_be_bytes(self.bytes()?))
    }
    fn f64(&mut self) -> R<f64> {
        if self.text {
            if self.null() {
                return Ok(NULL_REAL);
            }
            let at = self.pos;
            let t = self.token()?;
            return t.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(|| xerr(format!("bad number `{t}` at offset {at}")));
        }
        Ok(f64::from_be_bytes(self.bytes()?))
    }
    /// A position or direction; a null one is a single `?` in text.
    fn vec3(&mut self) -> R<[f64; 3]> {
        if self.null() {
            return Ok([NULL_REAL; 3]);
        }
        Ok([self.f64()?, self.f64()?, self.f64()?])
    }
    fn index(&mut self) -> R<i64> {
        if self.text {
            return self.int(0, i32::MAX as i64);
        }
        let mut r = self.i16()? as i64;
        let mut q = 0i64;
        if r < 0 {
            q = self.i16()? as i64;
            r = -r;
        }
        Ok(q * 32767 + r - 1)
    }
    fn short_string(&mut self) -> R<String> {
        let k = self.u8()? as usize;
        Ok(self.chars(k)?.iter().map(|&c| c as char).collect())
    }
}

fn read_field_def(r: &mut Rd) -> R<Field> {
    let name = r.short_string()?;
    let ptr_class = r.u16()?;
    let n_elts = r.index()?;
    let kind = if ptr_class == 0 {
        let t = r.short_string()?;
        t.bytes().last().unwrap_or(b'd')
    } else {
        b'p'
    };
    let n = if n_elts == 1 {
        r.logical()?;
        VAR
    } else if n_elts == 0 {
        1
    } else if !(0..=1_000_000).contains(&n_elts) {
        return Err(xerr(format!("bad field element count {n_elts}")));
    } else {
        n_elts as i32
    };
    Ok(Field { name, kind, n })
}

fn read_schema_info(r: &mut Rd, ty: u16, log: &mut Vec<String>) -> R<Layout> {
    let first = r.u8()?;
    let tname = node_name(ty).map(String::from).unwrap_or_else(|| format!("TYPE_{ty}"));
    let base = base_layout(ty);
    if first == 0xFF {
        let b = base.ok_or_else(|| xerr(format!("node type {ty} ({tname}) flagged identical to the base schema but unknown")))?;
        log.push(format!("{tname}: base"));
        return Ok(b);
    }
    let nfields = first as usize;
    let nxt = *r.b.get(r.pos).ok_or_else(|| xerr("truncated schema info"))?;
    if let (Some(base), true) = (&base, matches!(nxt, b'C' | b'D' | b'I' | b'A' | b'Z')) {
        let mut out: Layout = vec![];
        let mut bi = 0usize;
        loop {
            let op = r.ch()?;
            match op {
                b'Z' => break,
                b'C' => {
                    out.push(base.get(bi).ok_or_else(|| xerr(format!("{tname}: edit script copies past end of base layout")))?.clone());
                    bi += 1;
                }
                b'D' => {
                    if bi >= base.len() {
                        return Err(xerr(format!("{tname}: edit script deletes past end of base layout")));
                    }
                    bi += 1;
                }
                b'I' | b'A' => out.push(read_field_def(r)?),
                o => return Err(xerr(format!("{tname}: bad edit op 0x{o:02x} at offset {}", r.pos - 1))),
            }
            if out.len() > 4096 {
                return Err(xerr("edit script too long"));
            }
        }
        if out.len() != nfields {
            return Err(xerr(format!("{tname}: edit script yields {} fields, header says {nfields}", out.len())));
        }
        log.push(format!("{tname}: edited ({} fields)", out.len()));
        return Ok(out);
    }
    let _name = r.short_string()?;
    let _desc = r.short_string()?;
    let mut out = vec![];
    for _ in 0..nfields {
        out.push(read_field_def(r)?);
    }
    log.push(format!("{tname}: full definition ({} fields)", out.len()));
    Ok(out)
}

fn read_value(r: &mut Rd, fld: &Field, count: usize, status: bool) -> R<Val> {
    let scalar = fld.n == 1;
    let n = if scalar { 1 } else { count };
    // guard absurd counts before allocating
    if n > r.b.len() {
        return Err(xerr(format!("array of {n} elements in field {}", fld.name)));
    }
    let k = fld.kind;
    let val = match k {
        b'p' => {
            // the deltas transmit follows every pointer by a status byte (00 or 01) that is not part of the reference
            let one = |r: &mut Rd| -> R<i64> {
                let v = r.index()?;
                if status {
                    r.u8()?;
                }
                Ok(v)
            };
            if scalar { Val::I(one(r)?) } else { Val::AI((0..n).map(|_| one(r)).collect::<R<_>>()?) }
        }
        b'd' | b't' => {
            if scalar { Val::I(r.i32()? as i64) } else { Val::AI((0..n).map(|_| r.i32().map(|x| x as i64)).collect::<R<_>>()?) }
        }
        b'n' => {
            if scalar { Val::I(r.i16()? as i64) } else { Val::AI((0..n).map(|_| r.i16().map(|x| x as i64)).collect::<R<_>>()?) }
        }
        b'w' => {
            if scalar { Val::I(r.u16()? as i64) } else { Val::AI((0..n).map(|_| r.u16().map(|x| x as i64)).collect::<R<_>>()?) }
        }
        b'u' => {
            if scalar { Val::I(r.u8()? as i64) } else { Val::AI((0..n).map(|_| r.u8().map(|x| x as i64)).collect::<R<_>>()?) }
        }
        b'f' => {
            if scalar { Val::F(r.f64()?) } else { Val::AF((0..n).map(|_| r.f64()).collect::<R<_>>()?) }
        }
        b'h' if status => {
            // a deltas Hvec is a carrier of eleven doubles; the first three are the position
            let one = |r: &mut Rd| -> R<[f64; 3]> {
                let p = [r.f64()?, r.f64()?, r.f64()?];
                for _ in 0..8 {
                    r.f64()?;
                }
                Ok(p)
            };
            if scalar { Val::V3(one(r)?) } else { Val::AV((0..n).map(|_| one(r)).collect::<R<_>>()?) }
        }
        b'v' | b'h' => {
            let one = |r: &mut Rd| r.vec3();
            if scalar { Val::V3(one(r)?) } else { Val::AV((0..n).map(|_| one(r)).collect::<R<_>>()?) }
        }
        b'i' => {
            if scalar { Val::V2([r.f64()?, r.f64()?]) } else { Val::AF((0..2 * n).map(|_| r.f64()).collect::<R<_>>()?) }
        }
        b'b' => {
            if scalar { Val::V6([r.f64()?, r.f64()?, r.f64()?, r.f64()?, r.f64()?, r.f64()?]) } else { Val::AF((0..6 * n).map(|_| r.f64()).collect::<R<_>>()?) }
        }
        b'l' => {
            if scalar { Val::B(r.logical()?) } else { Val::AB((0..n).map(|_| r.logical()).collect::<R<_>>()?) }
        }
        b'c' => {
            if scalar { Val::C(r.ch()?) } else { Val::AS(r.chars(n)?) }
        }
        o => return Err(xerr(format!("unknown field kind {:?} for field {}", o as char, fld.name))),
    };
    let finite = match &val {
        Val::F(v) => v.is_finite(),
        Val::V3(v) => v.iter().all(|x| x.is_finite()),
        Val::V2(v) => v.iter().all(|x| x.is_finite()),
        Val::V6(v) => v.iter().all(|x| x.is_finite()),
        Val::AF(v) => v.iter().all(|x| x.is_finite()),
        Val::AV(v) => v.iter().flatten().all(|x| x.is_finite()),
        _ => true,
    };
    if !finite {
        return Err(xerr(format!("a number that is not finite in field {}", fld.name)));
    }
    Ok(val)
}

fn read_header(buf: &[u8]) -> R<(Rd<'_>, XtFile)> {
    let mut r = Rd { b: buf, pos: 0, text: false, vals: 0 };
    if r.raw(2)? != b"PS" {
        return Err(SldprtError::new("xt.header", "not a binary XT stream (no PS flag)"));
    }
    if r.raw(2)? != [0, 0] {
        return Err(SldprtError::new("xt.header", "unsupported XT binary flavour (only neutral binary is supported)"));
    }
    let mut xt = XtFile::default();
    let mlen = r.i16()?;
    if mlen < 0 {
        return Err(SldprtError::new("xt.header", "negative modeller string length"));
    }
    xt.modeller = r.raw(mlen as usize)?.iter().map(|&c| c as char).collect();
    let slen = r.i32()?;
    read_schema_name(&mut r, &mut xt, slen as i64)?;
    Ok((r, xt))
}

/// The header of a text transmit (line breaks already removed): `T`, the modeller string and the schema name, each after its
/// length.
fn read_text_header(buf: &[u8]) -> R<(Rd<'_>, XtFile)> {
    let mut r = Rd { b: buf, pos: 0, text: true, vals: 0 };
    if r.raw(1)? != b"T" {
        return Err(SldprtError::new("xt.header", "not a text XT stream (no T flag)"));
    }
    let mut xt = XtFile::default();
    let mlen = r.int(0, 4096)? as usize;
    xt.modeller = r.chars(mlen)?.iter().map(|&c| c as char).collect();
    let slen = r.int(0, 4096)?;
    read_schema_name(&mut r, &mut xt, slen)?;
    Ok((r, xt))
}

/// The rest of either header, from the schema name of length `slen`.
fn read_schema_name(r: &mut Rd, xt: &mut XtFile, slen: i64) -> R<()> {
    xt.partition = xt.modeller.contains("partition");
    if !(0..4096).contains(&slen) {
        return Err(SldprtError::new("xt.header", "bad schema name length"));
    }
    xt.schema_id = r.chars(slen as usize)?.iter().map(|&c| c as char).collect();
    let parts: Vec<&str> = xt.schema_id.split('_').collect();
    if parts.len() >= 4 && parts[0] == "SCH" {
        let base: i64 = parts[3].parse().unwrap_or(0);
        r.u16()?; // maximum number of node types
        if base != 13006 {
            return Err(SldprtError::new("xt.schema", format!("unsupported base schema {base} (only SCH_13006 embedding is supported)")));
        }
        xt.embedded = true;
    } else if parts.len() == 3 && parts[0] == "SCH" && parts[2] == "13006" {
        // version 13 and before: the base schema itself, nothing embedded and no node type count
        xt.embedded = false;
    } else {
        return Err(SldprtError::new("xt.schema", format!("XT stream without embedded schema ({}) is not supported", xt.schema_id)));
    }
    if r.i32()? != 0 {
        return Err(SldprtError::new("xt.schema", "XT user fields are not supported"));
    }
    Ok(())
}

const SPARE_VALS: usize = 1 << 18;

fn read_node(r: &mut Rd, ty: u16, layouts: &mut HashMap<u16, Rc<Layout>>, log: &mut Vec<String>, status: bool, embedded: bool) -> R<Node> {
    let at = r.pos;
    read_node_inner(r, ty, layouts, log, status, embedded).map_err(|mut e| {
        if !e.message.contains("kind ") {
            e.message = format!("{} (kind {ty} node at offset {at})", e.message);
        }
        e
    })
}

fn read_node_inner(r: &mut Rd, ty: u16, layouts: &mut HashMap<u16, Rc<Layout>>, log: &mut Vec<String>, status: bool, embedded: bool) -> R<Node> {
    let layout = match layouts.get(&ty) {
        Some(l) => l.clone(),
        None => {
            // (a file that embeds no schema writes no schema info: every node follows the base schema, whose BODY is
            // the version-13 one, without the index map and schema embedding map fields later versions append)
            let l = if embedded {
                Rc::new(read_schema_info(r, ty, log)?)
            } else {
                let b = base_layout(ty).ok_or_else(|| SldprtError::new("xt.schema", format!("node type {ty} is not in the base schema, and the file embeds no schema")))?;
                log.push(format!("{}: base (no embedded schema)", node_name(ty).map(String::from).unwrap_or_else(|| format!("TYPE_{ty}"))));
                Rc::new(b)
            };
            layouts.insert(ty, l.clone());
            l
        }
    };
    let mut count = 0usize;
    if is_variable(&layout) {
        let c = r.i32()?;
        if c < 0 {
            return Err(xerr(format!("negative variable length at offset {}", r.pos - 4)));
        }
        count = c as usize;
    }
    let idx = r.index()?;
    // a field takes at least a byte of the file, but for empty arrays: a schema of many such fields must not turn a small
    // file into gigabytes of nodes
    r.vals = r.vals.saturating_add(layout.len());
    if r.vals > r.b.len() + SPARE_VALS {
        return Err(SldprtError::new("limit.nodes", "the nodes have far more fields than the file has bytes"));
    }
    // PARTITION and PMARK carry no status bytes
    let st = status && ty != 3 && ty != 4;
    let mut vals = Vec::with_capacity(layout.len());
    for fld in layout.iter() {
        let v = read_value(r, fld, if fld.n == VAR { count } else { fld.n as usize }, st).map_err(|e| xerr(format!("while reading {} #{idx}: {}", node_name(ty).unwrap_or("?"), e.message)))?;
        vals.push(v);
    }
    Ok(Node { index: idx, ty, layout, vals })
}

/// The base-schema fields [`crate::ir`] reads, per node type.
const READ_FIELDS: &[(u16, &[&str])] = &[
    (12, &["body_type", "region"]),
    (13, &["node_id", "face", "front_face", "next"]),
    (14, &["node_id", "next", "loop", "surface", "sense", "next_front"]),
    (15, &["node_id", "halfedge", "next"]),
    (16, &["node_id", "tolerance", "halfedge", "curve"]),
    (17, &["forward", "vertex", "other", "edge", "curve", "sense"]),
    (18, &["node_id", "point", "tolerance"]),
    (19, &["next", "shell", "type"]),
    (29, &["pvec"]),
    (30, &["sense", "pvec", "direction"]),
    (31, &["sense", "centre", "normal", "x_axis", "radius"]),
    (32, &["sense", "centre", "normal", "x_axis", "major_radius", "minor_radius"]),
    (38, &["sense", "surface", "chart", "start", "end"]),
    (40, &["chordal_error", "hvec"]),
    (41, &["type", "hvec"]),
    (45, &["vertices"]),
    (50, &["sense", "pvec", "normal", "x_axis"]),
    (51, &["sense", "pvec", "axis", "radius", "x_axis"]),
    (52, &["sense", "pvec", "axis", "radius", "sin_half_angle", "cos_half_angle", "x_axis"]),
    (53, &["sense", "centre", "radius", "axis", "x_axis"]),
    (54, &["sense", "centre", "axis", "major_radius", "minor_radius", "x_axis"]),
    (56, &["sense", "blend_type", "surface", "spine", "range", "start", "end"]),
    (59, &["boundary", "blend"]),
    (60, &["sense", "surface", "offset"]),
    (67, &["sense", "section", "sweep"]),
    (68, &["sense", "profile", "base", "axis"]),
    (80, &["identifier"]),
    (81, &["definition", "owner", "fields"]),
    (82, &["values"]),
    (83, &["values"]),
    (84, &["values"]),
    (124, &["sense", "nurbs"]),
    (126, &["u_periodic", "v_periodic", "u_degree", "v_degree", "n_u_vertices", "n_v_vertices", "rational", "vertex_dim", "bspline_vertices", "u_knot_mult", "v_knot_mult", "u_knots", "v_knots"]),
    (127, &["mult"]),
    (128, &["knots"]),
    (133, &["sense", "basis_curve", "point_1", "point_2", "parm_1", "parm_2"]),
    (134, &["sense", "nurbs"]),
    (136, &["degree", "n_vertices", "vertex_dim", "periodic", "closed", "rational", "bspline_vertices", "knot_mult", "knots"]),
    (137, &["sense", "surface", "b_curve"]),
];

/// Refuses a transmit whose own schema has removed or retyped a field the reader takes: it would read as zero, and a body
/// built from it would be wrong rather than missing. A sense or a region type that is none of the values the format has
/// is refused too: the reader takes anything but `+` as `-` and anything but `S` as void.
pub fn check_read_fields(x: &XtFile) -> R<()> {
    let mut seen = std::collections::HashSet::new();
    for n in x.nodes.values() {
        // (a fin of no edge, the fin of a loop that is one vertex, has no sense: `?`)
        let unset = n.ty == 17 && n.i("edge") == 0;
        let bad_sense = !unset && matches!(n.val("sense"), Some(Val::C(c)) if !matches!(c, b'+' | b'-'));
        if bad_sense || (n.ty == 19 && !matches!(n.c("type"), b'S' | b'V')) {
            return Err(xerr(format!("bad sense or region type in {} #{}", n.name(), n.index)));
        }
        if !seen.insert(n.ty) {
            continue;
        }
        let Some((_, names)) = READ_FIELDS.iter().find(|r| r.0 == n.ty) else { continue };
        let base = base_layout(n.ty).unwrap_or_default();
        for name in *names {
            let want = base.iter().find(|f| f.name == *name);
            let got = n.layout.iter().find(|f| f.name == *name);
            if !matches!((want, got), (Some(w), Some(g)) if w.kind == g.kind && w.n == g.n) {
                return Err(SldprtError::new("xt.schema", format!("this schema ({}) changes the field `{name}` of {} nodes, which this reader does not know how to read", x.schema_id, n.name())));
            }
        }
    }
    Ok(())
}

/// One section of the `(deltas)` transmit.
#[derive(Debug, Default)]
pub struct DeltaSection {
    /// `(xmt, kind)` pairs of a map section.
    pub map: Vec<(i64, u16)>,
    /// Terminal word of the map tail.
    pub map_tail: u16,
    /// Primary PMARK nodes (type 4) heading a PMARK section.
    pub pmarks: Vec<Node>,
    /// Ordinary nodes in physical order.
    pub nodes: Vec<Node>,
}

/// A `(deltas)` transmit: header, PARTITION and current PMARK prefix, then sections
/// `leading map (pmark map)* [pmark]` each closed by the terminator `00 01 00 01`.
#[derive(Debug, Default)]
pub struct Deltas {
    pub schema_id: String,
    pub partition: Option<Node>,
    pub current_pmark: Option<Node>,
    /// sections in physical order: `leading`, then alternating `map` and `pmark` sections
    pub leading: DeltaSection,
    pub maps: Vec<DeltaSection>,
    pub pmark_sections: Vec<DeltaSection>,
    pub final_terminator: bool,
    pub trailing_bytes: usize,
}

impl Deltas {
    pub fn node_count(&self) -> usize {
        self.leading.nodes.len() + self.maps.iter().chain(self.pmark_sections.iter()).map(|s| s.nodes.len()).sum::<usize>()
    }
    /// All ordinary nodes in physical order.
    pub fn all_nodes(&self) -> impl Iterator<Item = &Node> {
        std::iter::once(&self.leading).chain(self.sections_in_order()).flat_map(|s| s.nodes.iter())
    }
    fn sections_in_order(&self) -> impl Iterator<Item = &DeltaSection> {
        let mut v: Vec<&DeltaSection> = vec![];
        for i in 0..self.maps.len() {
            v.push(&self.maps[i]);
            if let Some(p) = self.pmark_sections.get(i) {
                v.push(p);
            }
        }
        v.into_iter()
    }
}

fn read_nodes_to_terminator(r: &mut Rd, layouts: &mut HashMap<u16, Rc<Layout>>, log: &mut Vec<String>, sec: &mut DeltaSection, limits: &Limits, total: &mut usize, embedded: bool) -> R<()> {
    loop {
        let ty = r.u16()?;
        if ty == 1 {
            if r.u16()? != 1 {
                return Err(xerr(format!("bad section terminator at offset {}", r.pos - 4)));
            }
            return Ok(());
        }
        if ty == 3 || ty == 4 {
            return Err(xerr(format!("unexpected kind {ty} inside a deltas section at offset {}", r.pos - 2)));
        }
        *total += 1;
        if *total > limits.max_nodes {
            return Err(SldprtError::new("limit.nodes", "too many XT nodes"));
        }
        sec.nodes.push(read_node(r, ty, layouts, log, true, embedded)?);
    }
}

/// How the `(deltas)` transmit is combined with the partition (experiment switch; see docs/sldprt.md, "Deltas").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeltaRule {
    /// The partition alone (the current behaviour).
    PartitionOnly,
    /// Every delta node replaces the partition node with the same (type, xmt) key, an absent key adds one, in physical order.
    Overlay,
    /// Go back `n` pmark edges from the current mark: drop the nodes the edge created, restore the nodes it deleted or changed.
    RollBack(usize),
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct DeltaStats {
    pub replaced: usize,
    pub added: usize,
    pub removed: usize,
    pub kind_conflicts: usize,
}

fn put(x: &mut XtFile, n: &Node, st: &mut DeltaStats) {
    match x.nodes.get(&n.index) {
        Some(old) if old.ty != n.ty => st.kind_conflicts += 1,
        Some(_) => {
            st.replaced += 1;
            x.nodes.insert(n.index, n.clone());
        }
        None => {
            st.added += 1;
            x.nodes.insert(n.index, n.clone());
        }
    }
}

/// Apply `d` to the partition image `x` under `rule`.
pub fn apply_deltas(x: &mut XtFile, d: &Deltas, rule: DeltaRule) -> DeltaStats {
    let mut st = DeltaStats::default();
    match rule {
        DeltaRule::PartitionOnly => {}
        DeltaRule::Overlay => {
            for n in d.all_nodes() {
                put(x, n, &mut st);
            }
        }
        DeltaRule::RollBack(k) => {
            for i in 0..k.min(d.maps.len()) {
                let m = &d.maps[i];
                for (xmt, kind) in &m.map {
                    if x.nodes.get(xmt).is_some_and(|n| n.ty == *kind) {
                        x.nodes.remove(xmt);
                        st.removed += 1;
                    }
                }
                let deleted = if i == 0 { &d.leading } else { &d.pmark_sections[i - 1] };
                for n in deleted.nodes.iter().chain(m.nodes.iter()) {
                    put(x, n, &mut st);
                }
            }
        }
    }
    st
}

/// Parse a `(deltas)` transmit into its sections (grammar: see docs/sldprt.md, "Deltas").
pub fn read_deltas(buf: &[u8], limits: &Limits) -> R<Deltas> {
    let (mut r, xt) = read_header(buf)?;
    let mut d = Deltas { schema_id: xt.schema_id.clone(), ..Default::default() };
    let mut layouts: HashMap<u16, Rc<Layout>> = HashMap::new();
    let mut log = vec![];
    let mut total = 0usize;
    if r.u16()? != 3 {
        return Err(xerr("deltas stream does not start with a PARTITION node"));
    }
    d.partition = Some(read_node(&mut r, 3, &mut layouts, &mut log, true, xt.embedded)?);
    if r.u16()? != 4 {
        return Err(xerr("deltas PARTITION is not followed by the current PMARK"));
    }
    d.current_pmark = Some(read_node(&mut r, 4, &mut layouts, &mut log, true, xt.embedded)?);
    read_nodes_to_terminator(&mut r, &mut layouts, &mut log, &mut d.leading, limits, &mut total, xt.embedded)?;
    loop {
        // map section (required)
        let mut m = DeltaSection::default();
        loop {
            let x = r.index()?;
            if x == 0 {
                if r.u16()? != 0 {
                    return Err(xerr(format!("bad map tail at offset {}", r.pos - 2)));
                }
                m.map_tail = r.u16()?;
                break;
            }
            let k = r.u16()?;
            if m.map.len() > limits.max_nodes {
                return Err(SldprtError::new("limit.nodes", "too many map entries"));
            }
            m.map.push((x, k));
        }
        read_nodes_to_terminator(&mut r, &mut layouts, &mut log, &mut m, limits, &mut total, xt.embedded)?;
        d.maps.push(m);
        if r.pos >= buf.len() {
            return Err(xerr("deltas stream ends after a closed map section"));
        }
        let ty = r.u16()?;
        if ty == 1 {
            if r.u16()? != 1 {
                return Err(xerr("bad final terminator"));
            }
            d.final_terminator = true;
            break;
        }
        if ty != 4 {
            return Err(xerr(format!("expected a PMARK section or final terminator at offset {}, found kind {ty}", r.pos - 2)));
        }
        let mut p = DeltaSection::default();
        p.pmarks.push(read_node(&mut r, 4, &mut layouts, &mut log, true, xt.embedded)?);
        // further primary PMARKs, then ordinary nodes
        loop {
            let ty = r.u16()?;
            if ty == 1 {
                if r.u16()? != 1 {
                    return Err(xerr("bad section terminator"));
                }
                break;
            }
            if ty == 4 && p.nodes.is_empty() {
                p.pmarks.push(read_node(&mut r, 4, &mut layouts, &mut log, true, xt.embedded)?);
                continue;
            }
            if ty == 3 || ty == 4 {
                return Err(xerr(format!("unexpected kind {ty} inside a PMARK section")));
            }
            total += 1;
            if total > limits.max_nodes {
                return Err(SldprtError::new("limit.nodes", "too many XT nodes"));
            }
            p.nodes.push(read_node(&mut r, ty, &mut layouts, &mut log, true, xt.embedded)?);
        }
        d.pmark_sections.push(p);
        if r.pos >= buf.len() {
            break;
        }
    }
    d.trailing_bytes = buf.len() - r.pos;
    Ok(d)
}

/// Parse one neutral-binary XT transmit (part or partition) stream.
pub fn read_xt(buf: &[u8], limits: &Limits) -> R<XtFile> {
    let (r, xt) = read_header(buf)?;
    read_body(r, xt, limits)
}

/// [`read_xt`] for a text transmit: `buf` starts at the `T` flag (after the file's text preamble); line breaks are not
/// significant and are removed here.
pub fn read_xt_text(buf: &[u8], limits: &Limits) -> R<XtFile> {
    let joined: Vec<u8> = buf.iter().copied().filter(|&c| c != b'\r' && c != b'\n').collect();
    let (r, xt) = read_text_header(&joined)?;
    read_body(r, xt, limits)
}

fn read_body(mut r: Rd, mut xt: XtFile, limits: &Limits) -> R<XtFile> {
    let mut layouts: HashMap<u16, Rc<Layout>> = HashMap::new();
    let mut first = true;
    loop {
        let ty = r.u16()?;
        if ty == 1 {
            // (the index 0: two bytes of value 1 in binary, the character 0 in text)
            if r.index()? != 0 {
                return Err(xerr(format!("bad terminator at offset {}", r.pos)));
            }
            break;
        }
        let node = read_node(&mut r, ty, &mut layouts, &mut xt.schema_log, false, xt.embedded)?;
        let idx = node.index;
        if xt.nodes.len() >= limits.max_nodes {
            return Err(SldprtError::new("limit.nodes", "too many XT nodes"));
        }
        if xt.nodes.insert(idx, node).is_some() {
            return Err(xerr(format!("duplicate node index {idx}")));
        }
        if first {
            xt.root_index = idx;
            first = false;
        }
    }
    xt.trailing_bytes = r.b.len() - r.pos;
    Ok(xt)
}

/// A writer of version-13 transmits (base schema, nothing embedded), for tests only.
#[cfg(test)]
pub(crate) mod write13 {
    use super::*;

    pub fn index(o: &mut Vec<u8>, v: i64) {
        if v + 1 <= 32767 {
            o.extend_from_slice(&((v + 1) as i16).to_be_bytes());
        } else {
            o.extend_from_slice(&(-((v % 32767 + 1) as i16)).to_be_bytes());
            o.extend_from_slice(&((v / 32767) as i16).to_be_bytes());
        }
    }

    pub fn header(o: &mut Vec<u8>, modeller: &str, schema: &str) {
        o.extend_from_slice(b"PS\0\0");
        o.extend_from_slice(&(modeller.len() as i16).to_be_bytes());
        o.extend_from_slice(modeller.as_bytes());
        o.extend_from_slice(&(schema.len() as i32).to_be_bytes());
        o.extend_from_slice(schema.as_bytes());
        o.extend_from_slice(&0i32.to_be_bytes()); // user field size
    }

    pub fn terminator(o: &mut Vec<u8>) {
        o.extend_from_slice(&1u16.to_be_bytes());
        index(o, 0);
    }

    fn ints(v: Option<&Val>) -> Vec<i64> {
        match v {
            Some(Val::I(x)) => vec![*x],
            Some(Val::C(c)) => vec![*c as i64],
            Some(Val::B(b)) => vec![*b as i64],
            Some(Val::AI(a)) => a.clone(),
            Some(Val::AS(a)) => a.iter().map(|&c| c as i64).collect(),
            Some(Val::AB(a)) => a.iter().map(|&b| b as i64).collect(),
            _ => vec![],
        }
    }
    fn reals(v: Option<&Val>) -> Vec<f64> {
        match v {
            Some(Val::F(x)) => vec![*x],
            Some(Val::V3(x)) => x.to_vec(),
            Some(Val::V2(x)) => x.to_vec(),
            Some(Val::V6(x)) => x.to_vec(),
            Some(Val::AF(a)) => a.clone(),
            Some(Val::AV(a)) => a.iter().flatten().copied().collect(),
            _ => vec![],
        }
    }

    /// Doubles per element of a field kind (0: an integer kind).
    fn width(k: u8) -> usize {
        match k {
            b'f' => 1,
            b'i' => 2,
            b'v' | b'h' => 3,
            b'b' => 6,
            _ => 0,
        }
    }

    /// `n` written in the version-13 base layout of its type (`None` for a type the base schema lacks). A field the
    /// node does not have is written as zero / the null pointer.
    pub fn node(o: &mut Vec<u8>, n: &Node) -> Option<()> {
        let layout = base_layout(n.ty)?;
        let count = |f: &Field| -> usize {
            let v = n.val(&f.name);
            match width(f.kind) {
                0 => ints(v).len(),
                w => reals(v).len() / w,
            }
        };
        o.extend_from_slice(&n.ty.to_be_bytes());
        let var = if is_variable(&layout) { count(layout.last().unwrap()) } else { 0 };
        if is_variable(&layout) {
            o.extend_from_slice(&(var as i32).to_be_bytes());
        }
        index(o, n.index);
        for f in &layout {
            let k = if f.n == VAR { var } else { f.n as usize };
            let v = n.val(&f.name);
            match width(f.kind) {
                0 => {
                    let mut a = ints(v);
                    a.resize(k, 0);
                    for x in a {
                        match f.kind {
                            b'p' => index(o, x),
                            b'd' | b't' => o.extend_from_slice(&(x as i32).to_be_bytes()),
                            b'n' => o.extend_from_slice(&(x as i16).to_be_bytes()),
                            b'w' => o.extend_from_slice(&(x as u16).to_be_bytes()),
                            _ => o.push(x as u8),
                        }
                    }
                }
                w => {
                    let mut a = reals(v);
                    a.resize(k * w, 0.0);
                    for x in a {
                        o.extend_from_slice(&x.to_be_bytes());
                    }
                }
            }
        }
        Some(())
    }

    /// `x` (any transmit we read) written again as a version-13 transmit: nodes of types the base schema lacks are left
    /// out, fields later versions added are dropped. Returns the bytes and the number of nodes written.
    pub fn transmit(x: &XtFile) -> (Vec<u8>, usize) {
        let mut o = vec![];
        header(&mut o, ": TRANSMIT FILE created by modeller version 1300135", "SCH_1300135_13006");
        let mut idx: Vec<i64> = x.nodes.keys().copied().collect();
        idx.sort_by_key(|&i| (i != x.root_index, i));
        let mut n = 0;
        for i in idx {
            if node(&mut o, &x.nodes[&i]).is_some() {
                n += 1;
            }
        }
        terminator(&mut o);
        (o, n)
    }
}

#[cfg(test)]
mod tests {
    use super::write13::*;
    use super::*;

    fn point(o: &mut Vec<u8>, index_: i64, p: [f64; 3]) {
        o.extend_from_slice(&29u16.to_be_bytes());
        index(o, index_);
        o.extend_from_slice(&0i32.to_be_bytes()); // node_id
        for _ in 0..4 {
            index(o, 0); // attributes, owner, next, previous
        }
        for c in p {
            o.extend_from_slice(&c.to_be_bytes());
        }
    }

    #[test]
    fn a_version_13_transmit_reads_with_the_base_schema() {
        let lim = Limits::default();
        let mut o = vec![];
        header(&mut o, ": TRANSMIT FILE created by modeller version 1300135", "SCH_1300135_13006");
        point(&mut o, 7, [1.0, 2.0, 3.0]);
        point(&mut o, 40000, [4.0, 5.0, 6.0]); // a two-short index
        // a BODY of version 13: 23 fields, the last the vertex pointer, nothing after it
        o.extend_from_slice(&12u16.to_be_bytes());
        index(&mut o, 2);
        o.extend_from_slice(&99i32.to_be_bytes()); // highest_node_id
        for _ in 0..6 {
            index(&mut o, 0);
        }
        o.extend_from_slice(&1e-8f64.to_be_bytes());
        o.extend_from_slice(&1e-11f64.to_be_bytes());
        for _ in 0..3 {
            index(&mut o, 0);
        }
        o.extend_from_slice(&[1]); // state
        index(&mut o, 0); // owner
        o.extend_from_slice(&[1, 0]); // body_type, nom_geom_state
        for k in 0..7 {
            index(&mut o, if k == 6 { 7 } else { 0 });
        }
        terminator(&mut o);
        let x = read_xt(&o, &lim).unwrap();
        assert!(!x.embedded);
        assert_eq!((x.nodes.len(), x.trailing_bytes, x.root_index), (3, 0, 7));
        assert_eq!(x.get(40000).unwrap().v3("pvec"), [4.0, 5.0, 6.0]);
        let b = x.get(2).unwrap();
        assert_eq!((b.i("highest_node_id"), b.i("vertex"), b.f("res_size")), (99, 7, 1e-8));
        assert!(b.val("index_map_offset").is_none());
        // a node of a type the base schema does not have: no layout to read it with
        let mut bad = o[..o.len() - 4].to_vec();
        bad.extend_from_slice(&229u16.to_be_bytes());
        index(&mut bad, 9);
        terminator(&mut bad);
        assert_eq!(read_xt(&bad, &lim).unwrap_err().code, "xt.schema");
        // cut short anywhere: an error, never a panic
        for cut in 0..o.len() {
            assert!(read_xt(&o[..cut], &lim).is_err(), "cut {cut}");
        }
        // a schema name of neither form
        let mut odd = vec![];
        header(&mut odd, "x", "SCH_1300135_12000");
        terminator(&mut odd);
        assert_eq!(read_xt(&odd, &lim).unwrap_err().code, "xt.schema");
    }

    #[test]
    fn an_ellipse_has_its_sense_before_its_centre() {
        // the files write a curve's sense right after its geometric owner, the ellipse's too (the format reference lists
        // the ellipse's centre first; read so, centres come out absurd)
        for t in [30u16, 31, 32, 133, 134] {
            let l = base_layout(t).unwrap();
            let at = |n: &str| l.iter().position(|f| f.name == n);
            assert_eq!(at("sense"), Some(6), "type {t}");
            assert_eq!(at("geometric_owner"), Some(5), "type {t}");
        }
        let l = base_layout(32).unwrap();
        let names: Vec<&str> = l.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(&names[6..], ["sense", "centre", "normal", "x_axis", "major_radius", "minor_radius"]);
        // and read so from a stream
        let mut o = vec![];
        header(&mut o, "m", "SCH_1300135_13006");
        o.extend_from_slice(&32u16.to_be_bytes());
        index(&mut o, 5);
        o.extend_from_slice(&0i32.to_be_bytes());
        for _ in 0..5 {
            index(&mut o, 0);
        }
        o.push(b'-');
        for v in [10.0, 20.0, 30.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 5.0, 2.0f64] {
            o.extend_from_slice(&v.to_be_bytes());
        }
        terminator(&mut o);
        let x = read_xt(&o, &Limits::default()).unwrap();
        let e = x.get(5).unwrap();
        assert_eq!((e.c("sense"), e.v3("centre"), e.v3("normal"), e.f("major_radius"), e.f("minor_radius")), (b'-', [10.0, 20.0, 30.0], [0.0, 0.0, 1.0], 5.0, 2.0));
    }
}

#[cfg(test)]
pub(crate) mod synth;
