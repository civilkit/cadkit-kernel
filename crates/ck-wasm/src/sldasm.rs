//! `sldasmTree`: the component tree of a SolidWorks assembly (`.SLDASM`) as JSON, and optionally as a part document of
//! `insertPart` features (ck-sldprt `asm`). Read only. See book/src/io/sldprt.md.

use ck_json::{Json, Obj};
use ck_server::session::Cx;
use ck_sldprt::asm::AsmComponent;
use ck_sldprt::mates::{self, MateOperand};

fn num_arr(v: &[f64]) -> Json {
    Json::Arr(v.iter().map(|&x| Json::Num(if x == 0.0 { 0.0 } else { x })).collect())
}

fn component_json(c: &AsmComponent) -> Json {
    let mut o = Obj::new()
        .put("name", c.name.as_str())
        .put("model", c.model.as_str())
        .put("part", c.part.as_deref().map_or(Json::Null, Json::from))
        .put("kind", c.kind.map_or(Json::Null, Json::from))
        .put("configuration", c.configuration.as_str())
        .put("transform", num_arr(&c.transform))
        .put("suppressed", c.suppressed)
        .put("hidden", c.hidden)
        .put("virtual", c.virtual_component)
        .put("excludeFromBom", c.exclude_from_bom)
        .put("flexible", c.flexible);
    o = o.put("bbox", c.bbox.map_or(Json::Null, |b| num_arr(&b)));
    o.put("children", Json::Arr(c.children.iter().map(component_json).collect())).build()
}

/// 4x4 row-major column-vector matrices: `a * b`.
fn mul(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    let mut m = [0.0; 16];
    for r in 0..4 {
        for c in 0..4 {
            m[r * 4 + c] = (0..4).map(|k| a[r * 4 + k] * b[k * 4 + c]).sum();
        }
    }
    m
}

struct Ctx<'a> {
    /// Parts the caller supplied, by referenced file name (case-insensitive): documents inserted in place of the empty stand-in.
    parts: &'a [(String, Json)],
    /// Rigid sub-assemblies become one `insertPart` of a nested assembly document (`subassemblies: "nested"`).
    nested: bool,
    /// Path of the grounded component (the first top-level one that is not suppressed).
    grounded: Option<String>,
    unresolved: Vec<String>,
    skipped: usize,
    notes: Vec<String>,
    /// Every placed part instance: its tree path, the top-level `insertPart` that carries it (its rigid body), the world
    /// transform of that body, and whether its part was supplied.
    members: Vec<Member>,
}

/// A part instance of the converted document.
#[derive(Clone)]
pub(crate) struct Member {
    pub path: String,
    /// Feature id of the top-level `insertPart` that carries the instance (its own, or its rigid sub-assembly's).
    pub body: String,
    pub body_world: [f64; 16],
    pub resolved: bool,
}

fn empty_part(name: &str) -> Json {
    Obj::new().put("format", "ck-part").put("version", 1).put("bodyRules", ck_model::BODY_RULES as f64).put("name", name).put("features", Json::Arr(vec![])).build()
}

fn place_json(w: &[f64; 16]) -> Json {
    let col = |k: usize| num_arr(&[w[k], w[4 + k], w[8 + k]]);
    Obj::new().put("o", num_arr(&[w[3], w[7], w[11]])).put("x", col(0)).put("y", col(1)).put("z", col(2)).build()
}

/// The `insertPart` features of `comps` (placed relative to `parent`, which is `world` in the top assembly). `top` is the
/// top-level feature id the features belong to when they go into a nested document (`None` at the top level).
#[allow(clippy::too_many_arguments)]
fn build(cx: &mut Ctx, comps: &[AsmComponent], parent: &[f64; 16], world: &[f64; 16], path: &str, hidden: bool, top: Option<(&str, &[f64; 16])>, out: &mut Vec<Json>) {
    for c in comps {
        if c.suppressed {
            cx.skipped += 1;
            continue;
        }
        let path_name = if path.is_empty() { c.name.clone() } else { format!("{path}/{}", c.name) };
        let local = mul(parent, &c.transform);
        let w = mul(world, &c.transform);
        let hid = hidden || c.hidden;
        let id = format!("F{}", out.len() + 1);
        let fixed = top.is_none() && cx.grounded.as_deref() == Some(path_name.as_str());
        if !c.children.is_empty() {
            let rigid = cx.nested && (!c.flexible || top.is_some());
            if !rigid {
                if cx.nested {
                    cx.notes.push(format!("flexible sub-assembly `{path_name}` is flattened: its components are placed one by one"));
                }
                let before = cx.members.len();
                build(cx, &c.children, &local, &w, &path_name, hid, top, out);
                if fixed {
                    // a grounded sub-assembly that is flattened: all of its parts are grounded
                    let ids: Vec<String> = cx.members[before..].iter().map(|m| m.body.clone()).collect();
                    for f in out.iter_mut() {
                        if let Json::Obj(kv) = f {
                            if kv.iter().any(|(k, v)| k == "id" && v.as_str().map_or(false, |s| ids.iter().any(|i| i == s))) {
                                for (k, v) in kv.iter_mut() {
                                    if k == "fixed" {
                                        *v = Json::Bool(true);
                                    }
                                }
                            }
                        }
                    }
                }
                continue;
            }
            // a rigid sub-assembly: one insertPart of a nested assembly document, its parts placed relative to it
            let identity = IDENTITY;
            let mut inner = vec![];
            let before = cx.members.len();
            let body = top.map(|t| (t.0.to_string(), *t.1)).unwrap_or_else(|| (id.clone(), w));
            build(cx, &c.children, &identity, &w, &path_name, false, Some((&body.0, &body.1)), &mut inner);
            let resolved = cx.members[before..].iter().any(|m| m.resolved);
            let file = c.part.clone().unwrap_or_else(|| c.model.clone());
            let doc = Obj::new().put("format", "ck-part").put("version", 1).put("bodyRules", ck_model::BODY_RULES as f64).put("name", c.model.as_str()).put("features", Json::Arr(inner)).build();
            out.push(
                Obj::new()
                    .put("type", "insertPart")
                    .put("id", id.as_str())
                    .put("name", path_name.as_str())
                    .put("part", doc)
                    .put("source", file.as_str())
                    .put("place", place_json(&local))
                    .put("fixed", fixed)
                    .put("hidden", hid)
                    .put("subassembly", true)
                    .put("unresolved", !resolved)
                    .put("configuration", c.configuration.as_str())
                    .build(),
            );
            continue;
        }
        let file = c.part.clone().unwrap_or_else(|| c.model.clone());
        let given = cx.parts.iter().find(|(k, _)| k.eq_ignore_ascii_case(&file)).map(|p| p.1.clone());
        let resolved = given.is_some();
        // an unsupplied part is an empty `ck-part` document: it regenerates to nothing (no component, no error) and is marked
        let part = given.unwrap_or_else(|| empty_part(&c.model));
        if !resolved {
            cx.unresolved.push(file.clone());
        }
        let (body, body_world) = match top {
            Some((t, tw)) => (t.to_string(), *tw),
            None => (id.clone(), w),
        };
        cx.members.push(Member { path: path_name.clone(), body, body_world, resolved });
        out.push(
            Obj::new()
                .put("type", "insertPart")
                .put("id", id.as_str())
                .put("name", path_name.as_str())
                .put("part", part)
                .put("source", file.as_str())
                .put("place", place_json(&local))
                .put("fixed", fixed)
                .put("hidden", hid)
                .put("unresolved", !resolved)
                .put("configuration", c.configuration.as_str())
                .build(),
        );
    }
}

const IDENTITY: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// Most mates listed in the reply (the counts cover all).
const MAX_MATES_REPLY: usize = 5000;

fn operand_json(o: &MateOperand) -> Json {
    Obj::new().put("component", o.component.as_deref().map_or(Json::Null, Json::from)).put("ref", o.reference.as_deref().map_or(Json::Null, Json::from)).put("kind", o.kind).build()
}

/// The mate list of the configuration read, if the file has one (and a note when the configuration has none of its own).
fn mate_list(c: &ck_sldprt::container::Container, tree: &ck_sldprt::AsmTree, limits: &ck_sldprt::Limits) -> (Option<ck_sldprt::MateList>, Vec<String>) {
    let lists = mates::read_container(c, limits);
    let id = tree.configurations.iter().find(|x| x.name == tree.configuration).and_then(|x| x.id).or(if tree.configurations.is_empty() { Some(0) } else { None });
    match mates::list_for(&lists, id) {
        Some(l) => (Some(l.clone()), vec![]),
        None if !lists.is_empty() => (None, vec!["the selected configuration has no mate list stream (its mates are not stored separately)".to_string()]),
        None => (None, vec![]),
    }
}

/// What became of each mate when joints were asked for: `(outcome json per mate, converted count, skipped count)`.
struct Outcomes {
    per_mate: Vec<Json>,
    converted: usize,
    skipped: usize,
}

/// Adds `mates`, `matesStream`, `mateSummary` and `mateNotes` for the configuration read (with `outcome` per mate when joints
/// were converted).
fn mates_json(o: Obj, list: Option<&ck_sldprt::MateList>, mut notes: Vec<String>, tree: &ck_sldprt::AsmTree, outcomes: Option<&Outcomes>) -> Obj {
    let Some(list) = list else {
        return o
            .put("mates", Json::Arr(vec![]))
            .put("matesStream", Json::Null)
            .put("mateSummary", Obj::new().put("total", 0).build())
            .put("mateNotes", Json::Arr(notes.into_iter().map(Json::Str).collect()));
    };
    let checks = mates::check_mates(tree, list);
    let (mut by_type, mut holds, mut violated, mut unchecked, mut suppressed) = (std::collections::BTreeMap::<&str, usize>::new(), 0, 0, 0, 0);
    let mut arr = vec![];
    for (k, (m, ck)) in list.mates.iter().zip(checks.iter()).enumerate() {
        *by_type.entry(m.kind).or_default() += 1;
        match ck.status {
            "holds" => holds += 1,
            "violated" => violated += 1,
            _ => unchecked += 1,
        }
        suppressed += m.suppressed as usize;
        if arr.len() < MAX_MATES_REPLY {
            let side = |k: usize| m.operands.get(k).map_or(Json::Null, operand_json);
            let check = Obj::new().put("status", ck.status).put("reason", ck.reason.map_or(Json::Null, Json::from)).put("residual", ck.residual.map_or(Json::Null, Json::Num)).build();
            let mut e = Obj::new()
                .put("type", m.kind)
                .put("name", m.name.as_str())
                .put("id", m.id)
                .put("class", m.class.as_deref().map_or(Json::Null, Json::from))
                .put("a", side(0))
                .put("b", side(1))
                .put("more", Json::Arr(m.operands.iter().skip(2).map(operand_json).collect()))
                .put("value", Json::Null)
                .put("alignment", Json::Null)
                .put("suppressed", m.suppressed)
                .put("sides", m.sides.len())
                .put("check", check);
            if let Some(oc) = outcomes.and_then(|x| x.per_mate.get(k)) {
                e = e.put("outcome", oc.clone());
            }
            arr.push(e.build());
        }
    }
    if list.mates.len() > MAX_MATES_REPLY {
        notes.push(format!("{} mates listed of {}", MAX_MATES_REPLY, list.mates.len()));
    }
    notes.extend(list.notes.iter().cloned());
    notes.push("`value` (distance, angle) and `alignment` are not decoded; faces are named by the part feature that made them, so only mates between principal planes are checked".to_string());
    let mut summary = Obj::new()
        .put("total", list.mates.len())
        .put("suppressed", suppressed)
        .put("folders", list.folders)
        .put("byType", Json::Obj(by_type.into_iter().map(|(k, v)| (k.to_string(), Json::from(v))).collect()))
        .put("holds", holds)
        .put("violated", violated)
        .put("unchecked", unchecked);
    if let Some(x) = outcomes {
        summary = summary.put("converted", x.converted).put("skipped", x.skipped);
    }
    o.put("mates", Json::Arr(arr)).put("matesStream", format!("Config-{}-MatesList", list.config_id).as_str()).put("mateSummary", summary.build()).put("mateNotes", Json::Arr(notes.into_iter().map(Json::Str).collect()))
}

fn frame3_json(f: &ck_sldprt::joints::Frame3) -> Json {
    Obj::new().put("o", num_arr(&f.o)).put("x", num_arr(&f.x)).put("y", num_arr(&f.y)).put("z", num_arr(&f.z)).build()
}

fn to_frame(f: &ck_sldprt::joints::Frame3) -> ck_core::linalg::Frame {
    use ck_core::linalg::{Frame, Vec3};
    let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    Frame { o: v(f.o), x: v(f.x), y: v(f.y), z: v(f.z) }
}

/// Largest joint residual accepted at the stored placements: position (mm) and direction rows (radians).
const JOINT_TOL: (f64, f64) = (1e-6, 1e-9);

/// The part document of the given features with connectors and connector mates for the converted joints. Every joint is
/// checked with the kernel's own records of its kind at the placements the document gives (`connector_joint_residual`);
/// one that does not hold is dropped and its mates are skipped with the residual.
fn add_joints(features: &mut Vec<Json>, members: &[Member], tree: &ck_sldprt::AsmTree, list: &ck_sldprt::MateList) -> (Outcomes, Vec<Json>) {
    use ck_sldprt::joints::{self, JointKind};
    let fixed: Vec<String> = features.iter().filter(|f| f.get("fixed").and_then(|v| v.as_bool()) == Some(true)).filter_map(|f| f.get("id").and_then(|v| v.as_str()).map(|s| s.to_string())).collect();
    let body_of = |path: &str| -> Result<(String, [f64; 16]), String> {
        if let Some(m) = members.iter().find(|m| m.path == path) {
            if !m.resolved {
                return Err(format!("the part of `{path}` was not supplied"));
            }
            return Ok((m.body.clone(), m.body_world));
        }
        // a body by its own name (the converter asks for the pair's bodies by name too)
        if let Some(m) = members.iter().find(|m| m.body == path && m.resolved) {
            return Ok((m.body.clone(), m.body_world));
        }
        Err(format!("`{path}` is not placed in the converted document"))
    };
    let conv = joints::convert(tree, list, &body_of);
    let mut reasons: Vec<Option<String>> = conv.outcomes.iter().map(|o| o.reason.clone()).collect();
    let mut joint_ids: Vec<Option<String>> = vec![None; conv.outcomes.len()];
    let mut out_joints = vec![];
    let mut mate_feats = vec![];
    let name_of = |id: &str| features.iter().find(|f| f.get("id").and_then(|v| v.as_str()) == Some(id)).and_then(|f| f.get("name").and_then(|v| v.as_str()).map(|s| s.to_string())).unwrap_or_default();
    let mut connectors: Vec<(String, Json)> = vec![];
    for (k, j) in conv.joints.iter().enumerate() {
        let names: Vec<String> = j.mates.iter().map(|&i| list.mates[i].name.clone()).collect();
        let fail = |reasons: &mut Vec<Option<String>>, why: String| {
            for &i in &j.mates {
                reasons[i] = Some(why.clone());
            }
        };
        if fixed.contains(&j.a) && fixed.contains(&j.b) {
            fail(&mut reasons, format!("both `{}` and `{}` are grounded: the joint would tie two fixed components", name_of(&j.a), name_of(&j.b)));
            continue;
        }
        // the kernel's own check, at the placements the document gives the two bodies
        let wa = members.iter().find(|m| m.body == j.a).map(|m| m.body_world);
        let wb = members.iter().find(|m| m.body == j.b).map(|m| m.body_world);
        let (Some(wa), Some(wb)) = (wa, wb) else {
            fail(&mut reasons, "a body of the joint is not in the converted document".to_string());
            continue;
        };
        let kind = match j.kind {
            JointKind::Fastened => ck_model::features::MateKind::Fastened,
            JointKind::Revolute => ck_model::features::MateKind::Revolute,
            JointKind::Slider => ck_model::features::MateKind::Slider,
            JointKind::Cylindrical => ck_model::features::MateKind::Cylindrical,
            JointKind::Planar => ck_model::features::MateKind::Planar,
        };
        let fa = joints::frame_by(&wa, &j.local_a);
        let fb = joints::frame_by(&wb, &j.local_b);
        let res = ck_model::features::mate_kinds::connector_joint_residual(kind, to_frame(&fa), to_frame(&fb));
        match res {
            Some((p, a)) if p <= JOINT_TOL.0 && a <= JOINT_TOL.1 => {}
            Some((p, a)) => {
                fail(&mut reasons, format!("the {} joint does not hold at the stored placements (kernel residual {p:.3e} mm, {a:.3e} rad)", j.kind.name()));
                continue;
            }
            None => {
                fail(&mut reasons, format!("the kernel has no connector joint `{}`", j.kind.name()));
                continue;
            }
        }
        let id = format!("J{}", out_joints.len() + 1);
        let (ca, cb) = (format!("SW{id}A"), format!("SW{id}B"));
        let conn = |cid: &str, f: &ck_sldprt::joints::Frame3| {
            Obj::new()
                .put("type", "connector")
                .put("id", cid)
                .put("name", cid)
                .put("anchor", Obj::new().put("kind", "frame").put("origin", num_arr(&f.o)).put("xDir", num_arr(&f.x)).put("zDir", num_arr(&f.z)).build())
                .build()
        };
        connectors.push((j.a.clone(), conn(&ca, &j.local_a)));
        connectors.push((j.b.clone(), conn(&cb, &j.local_b)));
        let end = |cid: &str, body: &str| Obj::new().put("kind", "connector").put("id", cid).put("component", body).build();
        mate_feats.push(
            Obj::new()
                .put("type", "mate")
                .put("id", id.as_str())
                .put("name", names.join(" + ").as_str())
                .put("kind", j.kind.name())
                .put("a", end(&ca, &j.a))
                .put("b", end(&cb, &j.b))
                .build(),
        );
        for &i in &j.mates {
            joint_ids[i] = Some(id.clone());
        }
        out_joints.push(
            Obj::new()
                .put("id", id.as_str())
                .put("kind", j.kind.name())
                .put("a", Obj::new().put("component", j.a.as_str()).put("name", name_of(&j.a).as_str()).put("connector", ca.as_str()).build())
                .put("b", Obj::new().put("component", j.b.as_str()).put("name", name_of(&j.b).as_str()).put("connector", cb.as_str()).build())
                .put("mates", Json::Arr(names.iter().map(|n| Json::Str(n.clone())).collect()))
                .put("frame", frame3_json(&j.frame))
                .put("residual", Obj::new().put("distance", res.map_or(0.0, |r| r.0)).put("angle", res.map_or(0.0, |r| r.1)).build())
                .build(),
        );
        let _ = k;
    }
    // the connectors go into the part (or nested sub-assembly) document of their body
    for f in features.iter_mut() {
        let Some(fid) = f.get("id").and_then(|v| v.as_str()).map(|s| s.to_string()) else { continue };
        let mine: Vec<Json> = connectors.iter().filter(|c| c.0 == fid).map(|c| c.1.clone()).collect();
        if mine.is_empty() {
            continue;
        }
        if let Json::Obj(kv) = f {
            for (k, v) in kv.iter_mut() {
                if k == "part" {
                    if let Json::Obj(pkv) = v {
                        for (pk, pv) in pkv.iter_mut() {
                            if pk == "features" {
                                if let Json::Arr(a) = pv {
                                    a.extend(mine.iter().cloned());
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    features.extend(mate_feats);
    let mut per_mate = vec![];
    let (mut converted, mut skipped) = (0, 0);
    for (i, oc) in conv.outcomes.iter().enumerate() {
        let mut e = match (&joint_ids[i], &reasons[i]) {
            (Some(j), _) => {
                converted += 1;
                Obj::new().put("status", "converted").put("joint", j.as_str())
            }
            (None, r) => {
                skipped += 1;
                Obj::new().put("status", "skipped").put("reason", r.as_deref().unwrap_or("not converted"))
            }
        };
        if let Some((a, b)) = &oc.components {
            e = e.put("components", Json::Arr(vec![Json::from(a.as_str()), Json::from(b.as_str())]));
        }
        if let Some((d, a)) = oc.residual {
            e = e.put("residual", Obj::new().put("distance", d).put("angle", a).build());
        }
        per_mate.push(e.build());
    }
    (Outcomes { per_mate, converted, skipped }, out_joints)
}

pub fn sldasm_tree_hook(cx: &mut Cx) -> Result<Json, String> {
    let data = cx.msg.get_str("data").unwrap_or("").to_string();
    let bytes = crate::engine::base64_decode(&data, "sldasmTree")?;
    let wanted = cx.msg.get_str("configuration").map(|s| s.to_string());
    let limits = ck_sldprt::Limits::default();
    let fail = |e: ck_sldprt::SldprtError| Ok(Obj::new().put("ok", false).put("code", e.code).put("reason", e.message.as_str()).build());
    let refuse = |why: String| Ok(Obj::new().put("ok", false).put("code", "request.option").put("reason", why.as_str()).build());
    let container = match ck_sldprt::container::open(&bytes, &limits) {
        Ok(c) => c,
        Err(e) => return fail(e),
    };
    let tree = match ck_sldprt::asm::read_container(&container, wanted.as_deref(), &limits) {
        Ok(t) => t,
        Err(e) => return fail(e),
    };
    let as_part = cx.msg.get_bool("asPart") == Some(true);
    let want_mates = cx.msg.get_bool("mates") != Some(false);
    let want_joints = cx.msg.get_bool("joints") == Some(true);
    if want_joints && !(as_part && want_mates) {
        return refuse("`joints: true` needs `asPart: true` and the mates (`mates` not false)".to_string());
    }
    let nested = match cx.msg.get_str("subassemblies") {
        None | Some("flatten") => false,
        Some("nested") => true,
        Some(other) => return refuse(format!("`subassemblies` is `flatten` or `nested`, not `{other}`")),
    };
    let grounded = tree.grounded().map(|c| c.name.clone());
    let mut o = Obj::new()
        .put("ok", true)
        .put("name", tree.name.as_str())
        .put("configuration", tree.configuration.as_str())
        .put("configurations", Json::Arr(tree.configurations.iter().map(|c| Obj::new().put("name", c.name.as_str()).put("active", c.active).put("id", c.id.map_or(Json::Null, |v| Json::from(v as usize))).build()).collect()))
        .put("count", tree.count)
        .put("components", Json::Arr(tree.components.iter().map(component_json).collect()))
        .put("grounded", grounded.as_deref().map_or(Json::Null, |g| Obj::new().put("name", g).put("by", ck_sldprt::asm::GROUNDED_BY).build()))
        .put("notes", Json::Arr(tree.notes.iter().map(|n| Json::Str(n.clone())).collect()));
    let (list, list_notes) = if want_mates { mate_list(&container, &tree, &limits) } else { (None, vec![]) };
    let mut outcomes: Option<Outcomes> = None;
    if as_part {
        let supplied: Vec<(String, Json)> = match cx.msg.get("parts") {
            Some(Json::Obj(kv)) => kv.clone(),
            _ => vec![],
        };
        let mut c = Ctx { parts: &supplied, nested, grounded, unresolved: vec![], skipped: 0, notes: vec![], members: vec![] };
        let mut features = vec![];
        build(&mut c, &tree.components, &IDENTITY, &IDENTITY, "", false, None, &mut features);
        let mut un = c.unresolved.clone();
        un.sort();
        un.dedup();
        let referenced: Vec<Json> = tree
            .referenced_files()
            .into_iter()
            .map(|(f, kind)| {
                let supplied = kind == Some("assembly") || supplied.iter().any(|(k, _)| k.eq_ignore_ascii_case(&f));
                Obj::new().put("file", f.as_str()).put("kind", kind.map_or(Json::Null, Json::from)).put("supplied", supplied).build()
            })
            .collect();
        let mut part_notes: Vec<String> = vec![];
        for n in &c.notes {
            if !part_notes.contains(n) {
                part_notes.push(n.clone());
            }
        }
        if !nested && tree.walk().iter().any(|x| !x.children.is_empty()) {
            part_notes.push("sub-assemblies are flattened: each part is placed on its own (`subassemblies: \"nested\"` keeps rigid ones as one component)".to_string());
        }
        let mut joints_json: Option<Vec<Json>> = None;
        if want_joints {
            match &list {
                Some(l) => {
                    let (oc, js) = add_joints(&mut features, &c.members, &tree, l);
                    outcomes = Some(oc);
                    joints_json = Some(js);
                }
                None => joints_json = Some(vec![]),
            }
        }
        let part = Obj::new().put("format", "ck-part").put("version", 1).put("bodyRules", ck_model::BODY_RULES as f64).put("name", tree.name.as_str()).put("features", Json::Arr(features)).build();
        o = o
            .put("part", part)
            .put("unresolved", Json::Arr(un.into_iter().map(Json::Str).collect()))
            .put("referenced", Json::Arr(referenced))
            .put("partNotes", Json::Arr(part_notes.into_iter().map(Json::Str).collect()))
            .put("suppressedSkipped", c.skipped);
        if want_mates {
            let mapping = match (&joints_json, &outcomes) {
                (Some(js), Some(oc)) => Obj::new()
                    .put("mapped", oc.converted)
                    .put("skipped", oc.skipped)
                    .put("joints", Json::Arr(js.clone()))
                    .put("reason", "each pair of rigid bodies gets at most one connector joint (fastened, revolute, slider, cylindrical, planar) whose constraints are exactly its mates'; every mate is checked at the stored placements first and the joint again with the kernel's own records; the rest are skipped with a reason in `mates[].outcome`")
                    .build(),
                (Some(_), None) => Obj::new().put("mapped", 0).put("skipped", 0).put("joints", Json::Arr(vec![])).put("reason", "the configuration has no mate list").build(),
                _ => Obj::new()
                    .put("mapped", 0)
                    .put("reason", "the kernel `mate` feature joins faces of the inserted parts by their persistent names; a SolidWorks mate names its faces by the part feature that made them (and a principal plane has no face): the references are not resolved to kernel faces, so no mate feature is written (see `mates` for the decoded mates and their checks; `joints: true` converts the mates whose stored geometry gives an exact connector joint)")
                    .build(),
            };
            o = o.put("mateMapping", mapping);
        }
    }
    if want_mates {
        o = mates_json(o, list.as_ref(), list_notes, &tree, outcomes.as_ref());
    }
    Ok(o.build())
}
