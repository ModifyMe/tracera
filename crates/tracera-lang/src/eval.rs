//! Evaluator for Tracera-Pipe (v3.1) with hard recursion/step/entity guardrails,
//! ComponentDraft vs CompRef semantics, Turn-2 mutations, and EvalHooks dispatch.

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::sync::Arc;

use tracera_core::json::Json;
use tracera_core::{
    deg_to_mdeg, fmt_nm_mm, imp_width_on_layer_nm, ipc2152_width_nm, ipc2221_clearance_nm,
    mm_to_nm, norm_mdeg, point_in_polygon, polygon_area_2x, polygon_is_self_intersecting,
    rect_with_corner_radius_poly, refresh_auto_refdes, segment_to_segment_dist_sq,
    validate_model3d_path, validate_panel_config, BoardOutline, BoardState, CardinalDir, Component,
    CopperOrigin,
    CoreError, DesignRules, DiffPair, EvalHooks, HoleType, Keepout, KeepoutLayers, KeepoutShape,
    Layer, Model3dRef, MountType, MoveWhy, Net, NetClass, Pad, PadRef, PadShape, PanelConfig,
    PanelStyle,
    PinType, PlacementConstraint, PlaneIntent, Pt, RectNm, RouteConfig, ScalarValue, SilkLabel,
    StackupKind, StitchConfig, TeardropConfig, TrackSegment, Via, ViaKind, MAX_BOARD_DIM_NM,
    MAX_COMPONENTS, MAX_CUTOUTS, MAX_DEF_RECURSION, MAX_EVAL_STEPS, MAX_LABELS, MAX_LABEL_CHARS,
    MAX_LIST_LEN, MAX_NETS, MAX_OUTLINE_VERTS, MAX_PADS, MAX_PAYLOAD_BYTES, MAX_RIPUP,
    MAX_VIA_COST, MIN_BOARD_DIM_NM, MIN_RIPUP, MIN_VIA_COST, NM_PER_MIL, NM_PER_MM,
};
use tracera_fp::{
    ams1117, bga, ch340c, configure_thermal_vias, custom_footprint, dfn, diode_pkg, dpak, fiducial,
    gullwing_ic, header, hole, import_kicad_sch, jst_ph, jst_sh, lqfp, parse_kicad_mod,
    parse_kicad_netlist, parse_kicad_pcb_with_notes, qfn, screw_terminal, smd_chip, sot223, sot23,
    tact_switch, testpoint, usb_c, usblc6, xtal_3225, CustomPadSpec,
};

const MAX_IMPORT_DEPTH: usize = 16;
const MAX_IMPORTS_PER_EVAL: usize = 32;
const MAX_MODULE_BYTES: usize = 512 * 1024;
const MAX_DEF_SOURCES: usize = 128;
const MAX_PLUGIN_CALLS_PER_EVAL: usize = 8;
const MAX_TRC_DELTA_BYTES: usize = 262_144;
const MAX_EVAL_MEM_BYTES: usize = 8 * 1024 * 1024;
const MAX_EVAL_VAL_NODES: usize = 100_000;

use crate::ast::{Arg, BinOp, Expr, Param, Stmt, UnaryOp};
use crate::parser::parse_script;
use crate::placer::{
    check_placement_cycles, legalize_with_rot_locks_traced,
    optimize_placement_with_rot_locks_traced, resolve_placement_with_rot_locks_traced,
};

#[derive(Debug, Clone, Default)]
pub struct EvalOutcome {
    pub moved: Vec<(String, i64)>,
    pub notes: Vec<String>,
    pub route_summary: Option<String>,
}

#[derive(Debug, Clone, Default)]
struct KwArgs(Vec<(String, Val)>);

impl KwArgs {
    #[inline(never)]
    fn get(&self, key: &str) -> Option<&Val> {
        for (k, v) in &self.0 {
            if k == key {
                return Some(v);
            }
        }
        None
    }

    #[inline(never)]
    fn contains_key(&self, key: &str) -> bool {
        self.get(key).is_some()
    }

    #[inline(never)]
    fn insert(&mut self, key: String, val: Val) -> Result<(), CoreError> {
        let mut ins = self.0.len();
        for (i, (k, _)) in self.0.iter().enumerate() {
            match k.as_str().cmp(key.as_str()) {
                std::cmp::Ordering::Equal => {
                    return Err(CoreError::fmt(format_args!(
                        "duplicate keyword argument '{}'",
                        key
                    )));
                }
                std::cmp::Ordering::Greater => {
                    ins = i;
                    break;
                }
                std::cmp::Ordering::Less => {}
            }
        }
        self.0.insert(ins, (key, val));
        Ok(())
    }

    #[inline(never)]
    fn set(&mut self, key: String, val: Val) {
        let mut ins = self.0.len();
        for (i, (k, _)) in self.0.iter().enumerate() {
            match k.as_str().cmp(key.as_str()) {
                std::cmp::Ordering::Equal => {
                    self.0[i].1 = val;
                    return;
                }
                std::cmp::Ordering::Greater => {
                    ins = i;
                    break;
                }
                std::cmp::Ordering::Less => {}
            }
        }
        self.0.insert(ins, (key, val));
    }

    fn from_single(key: String, val: Val) -> Self {
        Self(vec![(key, val)])
    }
}

#[derive(Debug, Clone)]
struct UserDef {
    params: Vec<Param>,
    body: Expr,
}

#[derive(Debug, Clone)]
struct CustomPadDraft {
    spec: CustomPadSpec,
    mask_expansion_nm: Option<i64>,
    thermal_relief: Option<bool>,
    paste: Option<bool>,
    paste_apertures: Option<Vec<RectNm>>,
    copper: Option<bool>,
}

#[derive(Debug, Clone)]
enum Val {
    Unit,
    Num(f64),
    Bool(bool),
    Str(String),
    Tuple(Vec<Val>),
    List(Vec<Val>),
    BoardRef,
    CompDraft {
        comp: Box<Component>,
        constraint: Option<PlacementConstraint>,
        custom_ref: Option<String>,
        unused_nc: bool,
        explicit_rot: bool,
        user_named_pads: BTreeSet<String>,
    },
    CompRef(String),
    PadRefs(Vec<PadRef>),
    NetRef(String),
    CustomPad(CustomPadDraft),
    ViaWaypoint {
        pos: Pt,
        drill_nm: Option<i64>,
        od_nm: Option<i64>,
        tented_top: Option<bool>,
        tented_bottom: Option<bool>,
        to_layer: Option<Layer>,
        span: Option<(Layer, Layer)>,
        kind: Option<ViaKind>,
        filled_capped: bool,
    },
}

impl Val {
    fn kind_name(&self) -> &'static str {
        match self {
            Val::Unit => "unit",
            Val::Num(_) => "number",
            Val::Bool(_) => "bool",
            Val::Str(_) => "string",
            Val::Tuple(_) => "tuple",
            Val::List(_) => "list",
            Val::BoardRef => "board",
            Val::CompDraft { .. } => "component_draft",
            Val::CompRef(_) => "component",
            Val::PadRefs(_) => "pads",
            Val::NetRef(_) => "net",
            Val::CustomPad(_) => "custom_pad",
            Val::ViaWaypoint { .. } => "via_waypoint",
        }
    }

    #[inline(never)]
    fn as_num(&self, line: usize, ctx: &str) -> Result<f64, CoreError> {
        match *self {
            Val::Num(v) if v.is_finite() => Ok(v),
            _ => Err(line_err2(line, "expected number for ", ctx)),
        }
    }

    #[inline(never)]
    fn as_int(&self, line: usize, ctx: &str) -> Result<i64, CoreError> {
        let v = self.as_num(line, ctx)?;
        if (v - v.round()).abs() > 1e-6 || v.abs() > 1e12 {
            return Err(line_err2(line, "expected integer for ", ctx));
        }
        Ok(v.round() as i64)
    }

    #[inline(never)]
    fn as_pos_usize(&self, line: usize, ctx: &str) -> Result<usize, CoreError> {
        let n = self.as_int(line, ctx)?;
        if n < 1 {
            return Err(CoreError::fmt(format_args!(
                "line {}: {} must be >= 1 (got {})",
                line, ctx, n
            )));
        }
        usize::try_from(n).map_err(|_| {
            CoreError::fmt(format_args!("line {}: {} out of range ({})", line, ctx, n))
        })
    }

    #[inline(never)]
    fn as_bool(&self, line: usize, ctx: &str) -> Result<bool, CoreError> {
        match *self {
            Val::Bool(b) => Ok(b),
            _ => Err(line_err2(line, "expected bool for ", ctx)),
        }
    }

    #[inline(never)]
    fn as_str(&self, line: usize, ctx: &str) -> Result<&str, CoreError> {
        match self {
            Val::Str(s) => Ok(s.as_str()),
            _ => Err(line_err2(line, "expected string for ", ctx)),
        }
    }

    #[inline(never)]
    fn as_pt_mm(&self, line: usize, ctx: &str) -> Result<Pt, CoreError> {
        match self {
            Val::Tuple(v) if v.len() == 2 => {
                let x = mm_to_nm(v[0].as_num(line, ctx)?)?;
                let y = mm_to_nm(v[1].as_num(line, ctx)?)?;
                Ok(Pt::new(x, y))
            }
            _ => Err(line_err2(line, "expected (x, y) tuple for ", ctx)),
        }
    }

    #[inline(never)]
    fn to_scalar(
        &self,
        nodes_used: &mut usize,
        bytes_used: &mut usize,
        line: usize,
    ) -> Result<Option<ScalarValue>, CoreError> {
        *nodes_used = nodes_used.saturating_add(1);
        *bytes_used = bytes_used.saturating_add(std::mem::size_of::<ScalarValue>());
        if *nodes_used > MAX_EVAL_VAL_NODES || *bytes_used > MAX_EVAL_MEM_BYTES {
            return Err(line_err(line, "expression memory/value budget exceeded"));
        }
        match self {
            Val::Num(v) => Ok(Some(ScalarValue::Num(*v))),
            Val::Bool(b) => Ok(Some(ScalarValue::Bool(*b))),
            Val::Str(s) => {
                *bytes_used = bytes_used.saturating_add(s.len());
                if *bytes_used > MAX_EVAL_MEM_BYTES {
                    return Err(line_err(line, "expression memory/value budget exceeded"));
                }
                Ok(Some(ScalarValue::Str(s.clone())))
            }
            Val::CompRef(r) => {
                *bytes_used = bytes_used.saturating_add(r.len());
                if *bytes_used > MAX_EVAL_MEM_BYTES {
                    return Err(line_err(line, "expression memory/value budget exceeded"));
                }
                Ok(Some(ScalarValue::CompRef(r.clone())))
            }
            Val::PadRefs(ps) => {
                *bytes_used =
                    bytes_used.saturating_add(ps.len().saturating_mul(std::mem::size_of::<PadRef>()));
                if *bytes_used > MAX_EVAL_MEM_BYTES {
                    return Err(line_err(line, "expression memory/value budget exceeded"));
                }
                Ok(Some(ScalarValue::PadRefs(ps.clone())))
            }
            Val::Tuple(xs) => {
                *bytes_used = bytes_used
                    .saturating_add(xs.len().saturating_mul(std::mem::size_of::<ScalarValue>()));
                if *bytes_used > MAX_EVAL_MEM_BYTES {
                    return Err(line_err(line, "expression memory/value budget exceeded"));
                }
                let mut out = Vec::with_capacity(xs.len());
                for x in xs {
                    let Some(sv) = x.to_scalar(nodes_used, bytes_used, line)? else {
                        return Ok(None);
                    };
                    out.push(sv);
                }
                Ok(Some(ScalarValue::Tuple(out)))
            }
            Val::List(xs) => {
                *bytes_used = bytes_used
                    .saturating_add(xs.len().saturating_mul(std::mem::size_of::<ScalarValue>()));
                if *bytes_used > MAX_EVAL_MEM_BYTES {
                    return Err(line_err(line, "expression memory/value budget exceeded"));
                }
                let mut out = Vec::with_capacity(xs.len());
                for x in xs {
                    let Some(sv) = x.to_scalar(nodes_used, bytes_used, line)? else {
                        return Ok(None);
                    };
                    out.push(sv);
                }
                Ok(Some(ScalarValue::List(out)))
            }
            _ => Ok(None),
        }
    }

    #[inline(never)]
    fn from_scalar(s: &ScalarValue) -> Self {
        match s {
            ScalarValue::Num(v) => Val::Num(*v),
            ScalarValue::Bool(b) => Val::Bool(*b),
            ScalarValue::Str(x) => Val::Str(x.clone()),
            ScalarValue::CompRef(r) => Val::CompRef(r.clone()),
            ScalarValue::PadRefs(ps) => Val::PadRefs(ps.clone()),
            ScalarValue::Tuple(xs) => Val::Tuple(xs.iter().map(Self::from_scalar).collect()),
            ScalarValue::List(xs) => Val::List(xs.iter().map(Self::from_scalar).collect()),
        }
    }
}

fn val_footprint(root: &Val) -> (usize, usize) {
    let mut nodes = 0usize;
    let mut bytes = 0usize;
    let mut stack = vec![root];
    while let Some(v) = stack.pop() {
        nodes = nodes.saturating_add(1);
        bytes = bytes.saturating_add(std::mem::size_of::<Val>());
        match v {
            Val::Str(s) | Val::CompRef(s) | Val::NetRef(s) => {
                bytes = bytes.saturating_add(s.len());
            }
            Val::PadRefs(ps) => {
                bytes = bytes.saturating_add(ps.len().saturating_mul(std::mem::size_of::<PadRef>()));
            }
            Val::Tuple(xs) | Val::List(xs) => {
                bytes = bytes.saturating_add(xs.len().saturating_mul(std::mem::size_of::<Val>()));
                for x in xs {
                    if stack.len() > MAX_EVAL_VAL_NODES {
                        return (MAX_EVAL_VAL_NODES.saturating_add(1), bytes);
                    }
                    stack.push(x);
                }
            }
            _ => {}
        }
        if nodes > MAX_EVAL_VAL_NODES || bytes > MAX_EVAL_MEM_BYTES {
            return (nodes, bytes);
        }
    }
    (nodes, bytes)
}

fn scalar_footprint(root: &ScalarValue) -> (usize, usize) {
    let mut nodes = 0usize;
    let mut bytes = 0usize;
    let mut stack = vec![root];
    while let Some(v) = stack.pop() {
        nodes = nodes.saturating_add(1);
        bytes = bytes.saturating_add(std::mem::size_of::<Val>());
        match v {
            ScalarValue::Str(s) | ScalarValue::CompRef(s) => {
                bytes = bytes.saturating_add(s.len());
            }
            ScalarValue::PadRefs(ps) => {
                bytes = bytes.saturating_add(ps.len().saturating_mul(std::mem::size_of::<PadRef>()));
            }
            ScalarValue::Tuple(xs) | ScalarValue::List(xs) => {
                bytes = bytes.saturating_add(xs.len().saturating_mul(std::mem::size_of::<Val>()));
                for x in xs {
                    if stack.len() > MAX_EVAL_VAL_NODES {
                        return (MAX_EVAL_VAL_NODES.saturating_add(1), bytes);
                    }
                    stack.push(x);
                }
            }
            _ => {}
        }
        if nodes > MAX_EVAL_VAL_NODES || bytes > MAX_EVAL_MEM_BYTES {
            return (nodes, bytes);
        }
    }
    (nodes, bytes)
}

fn strip_ctrl_chars(s: &str) -> String {
    s.chars().filter(|&c| c >= '\x20' && c != '\x7f').collect()
}

fn canonical_module_key(kind: &str, spec: &str) -> PathBuf {
    let mut out = PathBuf::from(kind);
    for seg in spec.replace('\\', "/").split('/') {
        match seg {
            "" | "." => {}
            ".." => {
                if out.components().count() > 1 {
                    out.pop();
                } else {
                    out.push("..");
                }
            }
            s => out.push(s),
        }
    }
    if kind == "import" {
        let rel: PathBuf = out.components().skip(1).collect();
        if let Ok(canon) = std::fs::canonicalize(&rel) {
            return PathBuf::from("import").join(canon);
        }
    }
    out
}

#[inline]
fn pts_near(a: Pt, b: Pt) -> bool {
    (a.x - b.x).abs() <= 5_000 && (a.y - b.y).abs() <= 5_000
}

#[inline]
fn pt_near_segment(pt: Pt, a: Pt, b: Pt) -> bool {
    segment_to_segment_dist_sq(pt, pt, a, b) <= 25_000_000 // (5_000 nm)^2
}

/// Prune tracks, vias, and teardrops orphaned by removing pads from `affected_nets`.
/// Deletes all copper on `ghost_nets` (0 surviving pads), drops non-thermal/non-stitch
/// routes (including `CopperOrigin::Manual`) on `singleton_nets` (1 surviving pad), and
/// iteratively strips degree-1 track/via stubs leading only to removed pads.
#[inline(never)]
fn prune_affected_net_copper(
    state: &mut BoardState,
    removed_comp: Option<&str>,
    removed_pad_pts_by_net: &BTreeMap<String, Vec<Pt>>,
    ghost_nets: &BTreeSet<String>,
    singleton_nets: &BTreeSet<String>,
) {
    let lc = state.layer_count();
    let affected_nets: BTreeSet<&str> = removed_pad_pts_by_net
        .keys()
        .map(String::as_str)
        .chain(ghost_nets.iter().map(String::as_str))
        .chain(singleton_nets.iter().map(String::as_str))
        .collect();

    if affected_nets.is_empty() && removed_comp.is_none() {
        return;
    }

    // Resolve surviving pads (pos, comp_side, is_pth) per multi-pad affected net.
    let mut surviving_pads: BTreeMap<String, Vec<(Pt, Layer, bool)>> = BTreeMap::new();
    for &nname in &affected_nets {
        if ghost_nets.contains(nname) || singleton_nets.contains(nname) {
            continue;
        }
        if let Some(net) = state.nets.get(nname) {
            let mut pts = Vec::new();
            for pr in &net.pads {
                if let Some((comp, pad, pos)) = state.resolve_pad(pr) {
                    if pad.has_copper() {
                        pts.push((pos, comp.side, pad.hole_type == HoleType::Pth));
                    }
                }
            }
            surviving_pads.insert(nname.to_string(), pts);
        }
    }

    let has_plane_on = |net: &str, layer: Layer| -> bool {
        state
            .plane_intents
            .iter()
            .any(|pi| pi.net == net && pi.layer == layer)
    };
    let is_removed_thermal = |origin: &CopperOrigin| -> bool {
        removed_comp.is_some_and(|r| matches!(origin, CopperOrigin::Thermal(tr) if tr == r))
    };

    let mut frontier_by_net: BTreeMap<String, Vec<Pt>> = BTreeMap::new();

    // Step 1: Drop copper belonging to removed component thermals, ghost/singleton nets,
    // or directly touching a removed pad (seeding `frontier_by_net` with freed endpoints).
    {
        let tracks = Arc::make_mut(&mut state.tracks);
        tracks.retain(|t| {
            if is_removed_thermal(&t.origin) || ghost_nets.contains(&t.net) {
                return false;
            }
            if singleton_nets.contains(&t.net)
                && !matches!(&t.origin, CopperOrigin::Thermal(r) if removed_comp != Some(r.as_str()))
            {
                return false;
            }
            if let Some(rem_pts) = removed_pad_pts_by_net.get(&t.net) {
                let surv = surviving_pads.get(&t.net);
                let pad_survives = |pt: Pt| -> bool {
                    surv.is_some_and(|ps| {
                        ps.iter().any(|&(sp, side, is_pth)| {
                            pts_near(pt, sp) && (is_pth || side == t.layer)
                        })
                    })
                };
                let a_rem = rem_pts.iter().any(|&rp| pts_near(t.a, rp)) && !pad_survives(t.a);
                let b_rem = rem_pts.iter().any(|&rp| pts_near(t.b, rp)) && !pad_survives(t.b);
                if a_rem || b_rem {
                    let f = frontier_by_net.entry(t.net.clone()).or_default();
                    if a_rem && !pad_survives(t.b) {
                        f.push(t.b);
                    }
                    if b_rem && !pad_survives(t.a) {
                        f.push(t.a);
                    }
                    return false;
                }
            }
            true
        });
    }
    {
        let plane_intents = state.plane_intents.clone();
        let vias = Arc::make_mut(&mut state.vias);
        vias.retain(|v| {
            if is_removed_thermal(&v.origin) || ghost_nets.contains(&v.net) {
                return false;
            }
            if singleton_nets.contains(&v.net) {
                let keep_stitch = matches!(v.origin, CopperOrigin::Stitch)
                    && plane_intents.iter().any(|pi| pi.net == v.net);
                let keep_thermal =
                    matches!(&v.origin, CopperOrigin::Thermal(r) if removed_comp != Some(r.as_str()));
                if !keep_stitch && !keep_thermal {
                    return false;
                }
            }
            if let Some(rem_pts) = removed_pad_pts_by_net.get(&v.net) {
                let surv = surviving_pads.get(&v.net);
                let pad_survives = surv.is_some_and(|ps| ps.iter().any(|&(sp, _, _)| pts_near(v.pos, sp)));
                if !pad_survives && rem_pts.iter().any(|&rp| pts_near(v.pos, rp)) {
                    frontier_by_net
                        .entry(v.net.clone())
                        .or_default()
                        .push(v.pos);
                    return false;
                }
            }
            true
        });
    }

    // Step 2: Iteratively strip degree-1 dangling tracks and dead-end vias seeded by Step 1.
    for (nname, mut frontier) in frontier_by_net {
        if frontier.is_empty() {
            continue;
        }
        let surv = surviving_pads.get(&nname);
        let pad_on_layer = |pt: Pt, layer: Layer| -> bool {
            surv.is_some_and(|ps| {
                ps.iter()
                    .any(|&(sp, side, is_pth)| pts_near(pt, sp) && (is_pth || side == layer))
            })
        };
        let max_iters = state.tracks.len() + state.vias.len() + 1;
        for _ in 0..max_iters {
            let mut changed = false;

            // Remove dead-end vias on `frontier` touching < 2 distinct layers.
            let mut drop_via = vec![false; state.vias.len()];
            for (vi, v) in state.vias.iter().enumerate() {
                if v.net != nname
                    || matches!(v.origin, CopperOrigin::Thermal(_) | CopperOrigin::Stitch)
                    || !frontier.iter().any(|&fp| pts_near(v.pos, fp))
                {
                    continue;
                }
                let mut layer_mask = 0u8;
                for &layer in Layer::all(lc) {
                    if !v.spans_layer(layer, lc) {
                        continue;
                    }
                    let has_pad = pad_on_layer(v.pos, layer);
                    let has_plane = has_plane_on(&nname, layer);
                    let has_track = state.tracks.iter().any(|t| {
                        t.net == nname
                            && t.layer == layer
                            && pt_near_segment(v.pos, t.a, t.b)
                    });
                    if has_pad || has_plane || has_track {
                        layer_mask |= 1u8 << layer.idx();
                    }
                }
                if layer_mask.count_ones() < 2 {
                    drop_via[vi] = true;
                    changed = true;
                }
            }
            if changed {
                let vias = Arc::make_mut(&mut state.vias);
                let mut idx = 0usize;
                vias.retain(|_| {
                    let keep = !drop_via[idx];
                    idx += 1;
                    keep
                });
            }

            // Remove degree-1 track stubs with an unanchored endpoint on `frontier`.
            let mut drop_track = vec![false; state.tracks.len()];
            let mut new_frontier: Vec<Pt> = Vec::new();
            for (ti, t) in state.tracks.iter().enumerate() {
                if t.net != nname || matches!(t.origin, CopperOrigin::Thermal(_)) {
                    continue;
                }
                let check_end = |ep: Pt| -> bool {
                    if !frontier.iter().any(|&fp| pts_near(ep, fp)) {
                        return false;
                    }
                    if pad_on_layer(ep, t.layer) {
                        return false;
                    }
                    let other_track = state.tracks.iter().enumerate().any(|(tj, ot)| {
                        tj != ti
                            && !drop_track[tj]
                            && ot.net == nname
                            && ot.layer == t.layer
                            && pt_near_segment(ep, ot.a, ot.b)
                    });
                    if other_track {
                        return false;
                    }
                    let via_here = state.vias.iter().any(|v| {
                        v.net == nname && v.spans_layer(t.layer, lc) && pts_near(v.pos, ep)
                    });
                    !via_here
                };
                let a_dead = check_end(t.a);
                let b_dead = check_end(t.b);
                if a_dead || b_dead {
                    drop_track[ti] = true;
                    changed = true;
                    if a_dead && !pad_on_layer(t.b, t.layer) {
                        new_frontier.push(t.b);
                    }
                    if b_dead && !pad_on_layer(t.a, t.layer) {
                        new_frontier.push(t.a);
                    }
                }
            }
            if !new_frontier.is_empty() {
                for np in new_frontier {
                    if !frontier.iter().any(|&fp| pts_near(fp, np)) {
                        frontier.push(np);
                    }
                }
            }
            if drop_track.iter().any(|&d| d) {
                let tracks = Arc::make_mut(&mut state.tracks);
                let mut idx = 0usize;
                tracks.retain(|_| {
                    let keep = !drop_track[idx];
                    idx += 1;
                    keep
                });
            }
            if !changed {
                break;
            }
        }
    }

    Arc::make_mut(&mut state.teardrops).retain(|td| !affected_nets.contains(td.net.as_str()));
}

/// Auto-size a `thermal_vias` grid (omitted `grid=` or `grid="auto"`) for `comp`'s EPAD: as many
/// `drill` vias per axis as fit at the `configure_thermal_vias` pitch (`max(1.35 mm, drill +
/// drill-to-drill)`) while keeping each via ring >= annular + clearance inside the pad edge,
/// clamped to 1x1..=5x5. Returns `(1, 1)` without an `epad` pad (aliased EPADs keep 1x1).
#[inline(never)]
fn auto_thermal_grid(comp: &Component, drill_nm: i64, rules: &DesignRules) -> (usize, usize) {
    let Some(ep) = comp.pads.iter().find(|p| p.id == "epad") else {
        return (1, 1);
    };
    let od = rules
        .min_via_od_nm
        .max(drill_nm + 2 * rules.min_via_annular_nm);
    let step = 1_350_000_i64.max(drill_nm + rules.min_drill_to_drill_same_nm);
    let margin = rules.min_via_annular_nm + rules.min_clearance_nm;
    let fit = |d: i64| ((d - od - 2 * margin).max(0) / step + 1).clamp(1, 5) as usize;
    (fit(ep.size.1), fit(ep.size.0))
}

#[inline(never)]
fn line_err(line: usize, msg: &str) -> CoreError {
    CoreError::fmt(format_args!("line {}: {}", line, msg))
}

#[inline(never)]
fn bad_args(line: usize, name: &str, msg: &str) -> CoreError {
    line_err2(line, name, msg)
}

#[inline(never)]
fn line_err2(line: usize, a: &str, b: &str) -> CoreError {
    CoreError::fmt(format_args!("line {}: {}{}", line, a, b))
}

#[inline(never)]
fn line_err3(line: usize, a: &str, b: &str, c: &str) -> CoreError {
    CoreError::fmt(format_args!("line {}: {}{}{}", line, a, b, c))
}

#[inline(never)]
fn make_comp_draft(comp: Component, unused_nc: bool) -> Val {
    Val::CompDraft {
        comp: Box::new(comp),
        constraint: None,
        custom_ref: None,
        unused_nc,
        explicit_rot: false,
        user_named_pads: BTreeSet::new(),
    }
}

#[inline(never)]
fn unused_is_nc(kw: &KwArgs, line: usize) -> bool {
    kw.get("unused")
        .and_then(|v| v.as_str(line, "unused").ok())
        .is_some_and(|s| s.eq_ignore_ascii_case("nc"))
}

#[inline(never)]
fn finish_fp_draft(
    mut comp: Component,
    kw: &KwArgs,
    line: usize,
    allow_unused: bool,
) -> Result<Val, CoreError> {
    apply_common_comp_kwargs(&mut comp, kw, line)?;
    let unused_nc = allow_unused && unused_is_nc(kw, line);
    Ok(make_comp_draft(comp, unused_nc))
}

#[inline(never)]
fn kw_opt_num(kw: &KwArgs, key: &str, line: usize, default: f64) -> Result<f64, CoreError> {
    match kw.get(key) {
        Some(v) => v.as_num(line, key),
        None => Ok(default),
    }
}

#[inline(never)]
fn kw_opt_mm(kw: &KwArgs, key: &str, line: usize, default_mm: f64) -> Result<i64, CoreError> {
    mm_to_nm(kw_opt_num(kw, key, line, default_mm)?)
}

#[inline(never)]
fn kw_opt_bool(kw: &KwArgs, key: &str, line: usize, default: bool) -> Result<bool, CoreError> {
    match kw.get(key) {
        Some(v) => v.as_bool(line, key),
        None => Ok(default),
    }
}

#[inline(never)]
fn kw_opt_str<'k>(kw: &'k KwArgs, key: &str, line: usize) -> Result<Option<&'k str>, CoreError> {
    match kw.get(key) {
        Some(v) => Ok(Some(v.as_str(line, key)?)),
        None => Ok(None),
    }
}

#[inline(never)]
fn pos_or_kw_opt_usize(
    pos: &[Val],
    idx: usize,
    kw: &KwArgs,
    key: &str,
    line: usize,
    default: usize,
) -> Result<usize, CoreError> {
    match pos.get(idx).or_else(|| kw.get(key)) {
        Some(v) => v.as_pos_usize(line, key),
        None => Ok(default),
    }
}

#[inline(never)]
fn pos_or_kw_req_usize(
    pos: &[Val],
    idx: usize,
    kw: &KwArgs,
    key: &str,
    line: usize,
    err_msg: &str,
) -> Result<usize, CoreError> {
    pos.get(idx)
        .or_else(|| kw.get(key))
        .ok_or_else(|| line_err(line, err_msg))?
        .as_pos_usize(line, key)
}

#[inline(never)]
fn pos_or_kw_req_str<'a>(
    pos: &'a [Val],
    idx: usize,
    kw: &'a KwArgs,
    key: &str,
    line: usize,
    err_msg: &str,
) -> Result<&'a str, CoreError> {
    pos.get(idx)
        .or_else(|| kw.get(key))
        .ok_or_else(|| line_err(line, err_msg))?
        .as_str(line, key)
}

fn exact_i64(n: f64, line: usize, ctx: &str) -> Result<i64, CoreError> {
    if !n.is_finite() || n.fract() != 0.0 || n < (i64::MIN as f64) || n >= 9223372036854775808.0 {
        return Err(CoreError::fmt(format_args!(
            "line {}: expected finite exact integer for {} (got {})",
            line, ctx, n
        )));
    }
    Ok(n as i64)
}

pub fn eval_script(
    state: &mut BoardState,
    src: &str,
    hooks: &mut dyn EvalHooks,
) -> Result<EvalOutcome, CoreError> {
    eval_script_with_forced_rules(state, src, hooks, None)
}

pub fn eval_script_with_forced_rules(
    state: &mut BoardState,
    src: &str,
    hooks: &mut dyn EvalHooks,
    forced_rules: Option<Arc<DesignRules>>,
) -> Result<EvalOutcome, CoreError> {
    if let Some(ref fr) = forced_rules {
        state.rules = fr.clone();
    }
    let stmts = parse_script(src)?;
    // Rehydrate persisted `def` macros from BoardState.def_sources across Turn-2 evals
    let mut defs: Vec<(String, UserDef)> = Vec::new();
    for (def_name, def_src) in state.def_sources.iter() {
        let parsed = parse_script(def_src)?;
        for s in parsed {
            if let Stmt::Def {
                name, params, body, ..
            } = s
            {
                let key = if name.is_empty() {
                    def_name.clone()
                } else {
                    name
                };
                let ud = UserDef { params, body };
                if let Some(slot) = defs.iter_mut().find(|(k, _)| k == &key) {
                    slot.1 = ud;
                } else {
                    defs.push((key, ud));
                }
            }
        }
    }
    let mut ctx = Evaluator {
        state,
        hooks,
        forced_rules,
        defs,
        locals: Vec::new(),
        steps: 0,
        rec_depth: 0,
        call_depth: 0,
        eval_mem_bytes: 0,
        eval_val_nodes: 0,
        import_depth: 0,
        import_count: 0,
        import_total_bytes: 0,
        loaded_module_keys: BTreeSet::new(),
        active_imports: Vec::new(),
        plugin_calls: 0,
        in_trc_delta: false,
        in_top_level_stmt: false,
        auto_unused_nc_comps: BTreeSet::new(),
        user_named_pads: BTreeMap::new(),
        module_nets: Vec::new(),
        clusters: Vec::new(),
        outcome: EvalOutcome::default(),
    };
    let mut errs: Vec<String> = Vec::new();
    let mut failed_assigns: Vec<String> = Vec::new();
    for stmt in stmts {
        let root_call = match &stmt {
            Stmt::Expr { expr, .. } => {
                let mut e = expr;
                while let Expr::Pipe { lhs, .. } = e {
                    e = lhs;
                }
                if let Expr::Call { name, .. } = e {
                    Some(name.as_str())
                } else {
                    None
                }
            }
            _ => None,
        };
        if !errs.is_empty()
            && matches!(
                root_call,
                Some("autoroute" | "legalize" | "autoplace" | "stitch_vias" | "route")
            )
        {
            break;
        }
        if let Err(e) = ctx.exec_stmt(&stmt) {
            let is_cascade = e.msg.contains("undefined identifier '")
                && failed_assigns
                    .iter()
                    .any(|n| e.msg.contains(&format!("'{}'", n)));
            if !is_cascade {
                errs.push(e.msg);
            }
            if let Stmt::Assign { name, .. } = &stmt {
                failed_assigns.push(name.clone());
            }
            if errs.len() >= 8
                || ctx.state.outline.is_none()
                || matches!(&stmt, Stmt::Def { .. })
                || matches!(root_call, Some("board" | "use" | "import"))
            {
                break;
            }
        }
    }
    if !errs.is_empty() {
        ctx.trace_set_line(None);
        return Err(CoreError::new(errs.join("\n")));
    }
    ctx.finalize_unused_nc();
    ctx.trace_set_line(None);
    // Resolve any pending dirty placement constraints and refresh auto-refdes before exiting
    if ctx.state.outline.is_some() {
        if !ctx.state.placement_dirty.is_empty() {
            let rot_locks = ctx.state.explicit_rot_refs.clone();
            resolve_placement_with_rot_locks_traced(
                ctx.state,
                false,
                &rot_locks,
                ctx.hooks.trace(),
            )?;
        }
        refresh_auto_refdes(ctx.state);
    }
    Ok(ctx.outcome)
}

struct Evaluator<'a> {
    state: &'a mut BoardState,
    hooks: &'a mut dyn EvalHooks,
    forced_rules: Option<Arc<DesignRules>>,
    defs: Vec<(String, UserDef)>,
    locals: Vec<KwArgs>,
    steps: usize,
    rec_depth: usize,
    call_depth: usize,
    eval_mem_bytes: usize,
    eval_val_nodes: usize,
    import_depth: usize,
    import_count: usize,
    import_total_bytes: usize,
    loaded_module_keys: BTreeSet<PathBuf>,
    active_imports: Vec<PathBuf>,
    plugin_calls: usize,
    in_trc_delta: bool,
    in_top_level_stmt: bool,
    auto_unused_nc_comps: BTreeSet<String>,
    /// Physical pad IDs explicitly named by the user via `| pins(...)`, keyed by refdes.
    user_named_pads: BTreeMap<String, BTreeSet<String>>,
    module_nets: Vec<String>,
    /// Script-local `cluster([...])` groups pulled together by `autoplace()`.
    clusters: Vec<Vec<String>>,
    outcome: EvalOutcome,
}

fn is_power_or_ground_atom(up: &str) -> bool {
    if up.is_empty() {
        return false;
    }
    let s = up.trim_start_matches('+');
    let no_sign = s.trim_start_matches('-');
    if matches!(
        s,
        "V+" | "V-"
            | "VM"
            | "VMOT"
            | "BAT"
            | "BAT+"
            | "BAT-"
            | "BATT"
            | "BATT+"
            | "BATT-"
            | "SW"
            | "VSW"
            | "VSYS"
            | "VREG"
            | "VREF"
            | "VEE"
            | "VPP"
            | "VPWR"
            | "PWR"
            | "COM"
            | "RTN"
            | "RET"
            | "EARTH"
            | "CHASSIS"
            | "PE"
            | "IOVDD"
            | "DOVDD"
            | "PVDD"
            | "AVDD"
            | "DVDD"
            | "VDDA"
            | "VDDD"
            | "VDDIO"
            | "VCORE"
            | "VDRV"
            | "AVCC"
            | "DVCC"
            | "PVCC"
            | "VCCIO"
            | "VCCA"
            | "PVIN"
            | "AVIN"
            | "SVIN"
            | "VSSA"
            | "VSSB"
            | "AVSS"
            | "DVSS"
            | "GNDA"
            | "GNDD"
            | "GNDP"
            | "GNDPWR"
            | "PGND"
            | "AGND"
            | "DGND"
            | "SGND"
            | "GND"
            | "VSS"
            | "VDD"
            | "VCC"
            | "VIN"
            | "VOUT"
            | "VBUS"
            | "VBAT"
            | "VBATT"
            | "V_BAT"
            | "V_IN"
            | "V_OUT"
            | "V_DD"
            | "V_SS"
            | "V_3V3"
            | "V_5V"
            | "EPAD"
            | "EP"
            | "3V3"
            | "3.3V"
            | "V3V3"
            | "5V"
            | "5V0"
            | "1V8"
            | "2V8"
            | "2V5"
            | "1V2"
            | "1V5"
            | "12V"
            | "24V"
    ) || matches!(
        no_sign,
        "3V3" | "3.3V" | "5V" | "5V0" | "1V8" | "2V8" | "2V5" | "1V2" | "1V5" | "12V" | "24V"
            | "VEE" | "VDD" | "VCC" | "VSS" | "VREF"
    ) {
        return true;
    }
    const BROAD_PFX: &[&str] = &[
        "GND", "VSS", "VDD", "VCC", "AVDD", "DVDD", "PVDD", "IOVDD", "DOVDD", "AVCC", "DVCC",
        "PVCC", "AVSS", "DVSS", "AGND", "DGND", "PGND", "SGND", "EPAD", "VBUS", "VBAT", "BATT",
        "VIN", "VOUT", "V_IN", "V_OUT", "V_DD", "V_SS", "V_3V3", "V_5V", "VSYS", "VMOT", "VREF",
        "VREG", "VDDA", "VDDD", "VDDIO", "VCORE", "VDRV", "VSW", "VEE", "VPP", "VPWR", "PVIN",
        "AVIN", "SVIN", "V3V3", "3V3", "5V", "1V8", "2V8", "2V5", "1V2", "1V5", "12V", "24V",
    ];
    for pfx in BROAD_PFX {
        if no_sign.starts_with(pfx) {
            return true;
        }
    }
    for pfx in ["VM", "BAT", "SW", "EP", "PWR"] {
        if let Some(rest) = s.strip_prefix(pfx) {
            if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
                return true;
            }
        }
    }
    false
}

/// Returns true if a pin name or alias represents a power/ground rail that `unused_nc()`
/// must NEVER waive (prevents unpowered ICs/LDOs/connectors from passing ERC=0).
fn is_power_or_ground_pin_name(name: &str) -> bool {
    let up = name.trim().to_ascii_uppercase();
    if is_power_or_ground_atom(&up) {
        return true;
    }
    if up
        .split(|c: char| matches!(c, '.' | ':' | '/') || c.is_ascii_whitespace())
        .filter(|tok| !tok.is_empty())
        .any(is_power_or_ground_atom)
    {
        return true;
    }
    up.split(|c: char| matches!(c, '_' | '-' | '/' | '.' | ':') || c.is_ascii_whitespace())
        .filter(|tok| !tok.is_empty())
        .any(is_power_or_ground_atom)
}

fn is_power_or_ground_pad(comp: &Component, pad: &Pad) -> bool {
    if matches!(pad.pin_type, PinType::PwrIn | PinType::PwrOut)
        || is_power_or_ground_pin_name(&pad.id)
    {
        return true;
    }
    comp.pin_aliases
        .iter()
        .any(|(alias, ids)| ids.iter().any(|id| id == &pad.id) && is_power_or_ground_pin_name(alias))
}

fn is_critical_control_atom(up: &str) -> bool {
    if up.is_empty() {
        return false;
    }
    let s = up.trim_start_matches(['/', '~', '!']);
    if matches!(
        s,
        "NRST"
            | "RST"
            | "RSTN"
            | "RESET"
            | "NRESET"
            | "RESETN"
            | "BOOT"
            | "BOOT0"
            | "BOOT1"
            | "VCAP"
            | "VCAP1"
            | "VCAP2"
            | "VREF"
            | "VREF+"
            | "VREF-"
            | "VREFP"
            | "VREFN"
            | "EN"
            | "ENABLE"
            | "SWDIO"
            | "SWCLK"
    ) {
        return true;
    }
    for pfx in ["BOOT", "VCAP", "VREF"] {
        if let Some(rest) = s.strip_prefix(pfx) {
            if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
                return true;
            }
        }
    }
    false
}

/// Returns true if a pin name or alias represents a critical reset/boot/vcap/vref/enable/debug pin
/// that `unused_nc()` must NEVER auto-mark as NC.
fn is_critical_control_pin_name(name: &str) -> bool {
    let up = name.trim().to_ascii_uppercase();
    if is_critical_control_atom(&up) {
        return true;
    }
    up.split(|c: char| matches!(c, '_' | '-' | '/' | '.' | ':') || c.is_ascii_whitespace())
        .filter(|tok| !tok.is_empty())
        .any(is_critical_control_atom)
}

fn is_critical_control_pad(comp: &Component, pad: &Pad) -> bool {
    if is_critical_control_pin_name(&pad.id) {
        return true;
    }
    comp.pin_aliases.iter().any(|(alias, ids)| {
        ids.iter().any(|id| id == &pad.id) && is_critical_control_pin_name(alias)
    })
}

fn is_rect_outline(outline: &BoardOutline) -> bool {
    let bb = outline.bbox();
    if outline.corner_radius_nm > 0 {
        let mut expected = rect_with_corner_radius_poly(
            outline.width_nm,
            outline.height_nm,
            outline.corner_radius_nm,
        );
        for p in &mut expected {
            p.x += bb.min_x;
            p.y += bb.min_y;
        }
        return outline.outer == expected;
    }
    outline.outer.len() == 4
        && outline.outer.iter().all(|p| {
            (p.x == bb.min_x || p.x == bb.max_x) && (p.y == bb.min_y || p.y == bb.max_y)
        })
}

fn suggest_builtin_fn(name: &str) -> Option<&'static str> {
    const BUILTINS: &[&str] = &[
        "res", "cap", "ind", "led", "diode", "sot23", "sot223", "soic", "ssop", "tssop", "qfn",
        "dfn", "lqfp", "bga", "dpak", "usblc6", "xtal_3225", "tact_switch", "jst_ph",
        "screw_terminal", "kicad_mod", "kicad_mod_file", "pad", "custom_footprint", "header", "testpoint",
        "fiducial", "hole", "usb_c", "jst_sh", "ch340c", "ams1117", "part", "board", "board_poly",
        "panelize", "keepout", "legalize", "autoplace", "autoroute", "cluster", "stitch_vias",
        "label", "teardrops", "remove", "drc", "erc", "net", "net_add", "net_remove", "diff_pair",
        "pour", "unpour", "via", "route", "unroute", "use", "import", "plugin", "mil", "str",
        "ipc_width", "ipc_clearance", "imp_width", "range", "import_kicad", "import_kicad_sch",
        "import_netlist",
    ];
    let a = name.as_bytes();
    let mut best: Option<(usize, &'static str)> = None;
    for &cand in BUILTINS {
        let b = cand.as_bytes();
        if a.len().abs_diff(b.len()) > 2 || b.len() > 32 {
            continue;
        }
        let mut prev = [0usize; 33];
        let mut curr = [0usize; 33];
        for (j, slot) in prev.iter_mut().take(b.len() + 1).enumerate() {
            *slot = j;
        }
        for (i, &ca) in a.iter().enumerate() {
            curr[0] = i + 1;
            for (j, &cb) in b.iter().enumerate() {
                let cost = usize::from(!ca.eq_ignore_ascii_case(&cb));
                curr[j + 1] = (prev[j + 1] + 1).min(curr[j] + 1).min(prev[j] + cost);
            }
            prev[..=b.len()].copy_from_slice(&curr[..=b.len()]);
        }
        let d = prev[b.len()];
        if d <= 2 && best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, cand));
        }
    }
    best.map(|(_, s)| s)
}

impl<'a> Evaluator<'a> {
    #[inline(never)]
    fn trace_set_line(&mut self, line: Option<usize>) {
        if let Some(tr) = self.hooks.trace() {
            tr.set_line(line);
        }
    }

    #[inline(never)]
    fn trace_board(&mut self) {
        if let Some(tr) = self.hooks.trace() {
            tr.emit_board(self.state);
        }
    }

    #[inline(never)]
    fn trace_part(&mut self, refdes: &str) {
        if let Some(tr) = self.hooks.trace() {
            if let Some(comp) = self.state.components.get(refdes) {
                tr.emit_part(comp, self.state);
            }
        }
    }

    #[inline(never)]
    fn trace_move(
        &mut self,
        refdes: &str,
        from: Pt,
        to: Pt,
        rot_from: i32,
        rot_to: i32,
        why: MoveWhy,
    ) {
        if let Some(tr) = self.hooks.trace() {
            tr.emit_move(refdes, from, to, rot_from, rot_to, why);
        }
    }

    #[inline(never)]
    fn trace_gone(&mut self, refdes: &str) {
        if let Some(tr) = self.hooks.trace() {
            tr.emit_gone(refdes);
        }
    }

    #[inline(never)]
    fn trace_net(&mut self, net_name: &str) {
        if let Some(tr) = self.hooks.trace() {
            if let Some(net) = self.state.nets.get(net_name) {
                tr.emit_net(net);
            }
        }
    }

    #[inline(never)]
    fn trace_sync_parts_and_nets(&mut self) {
        if let Some(tr) = self.hooks.trace() {
            for comp in self.state.components.values() {
                tr.emit_part(comp, self.state);
            }
            for net in self.state.nets.values() {
                tr.emit_net(net);
            }
        }
    }

    #[inline(never)]
    fn trace_comp_mutation(&mut self, refdes: &str, prev: &Component, cur: &Component) {
        if prev == cur {
            return;
        }
        let mut prev_moved = prev.clone();
        prev_moved.pos = cur.pos;
        prev_moved.rot_mdeg = cur.rot_mdeg;
        if prev_moved == *cur {
            self.trace_move(
                refdes,
                prev.pos,
                cur.pos,
                prev.rot_mdeg,
                cur.rot_mdeg,
                MoveWhy::Place,
            );
        } else {
            self.trace_part(refdes);
        }
    }

    #[inline(never)]
    fn finalize_unused_nc(&mut self) {
        if self.auto_unused_nc_comps.is_empty() {
            return;
        }
        let mut connected: Vec<(&str, &str)> = Vec::new();
        let mut pwr_net_comps: Vec<&str> = Vec::new();
        for net in self.state.nets.values() {
            let is_pwr_net = net.power_source
                || BoardState::is_ground_net_name(&net.name)
                || is_power_or_ground_pin_name(&net.name);
            for pr in &net.pads {
                connected.push((pr.refdes.as_str(), pr.pad_id.as_str()));
                if is_pwr_net {
                    pwr_net_comps.push(pr.refdes.as_str());
                }
            }
        }
        tracera_core::compact_sort(&mut connected);
        connected.dedup();
        tracera_core::compact_sort(&mut pwr_net_comps);
        pwr_net_comps.dedup();
        let comps = Arc::make_mut(&mut self.state.components);
        for refdes in &self.auto_unused_nc_comps {
            if let Some(comp) = comps.get_mut(refdes) {
                let mut copper_count = 0usize;
                let mut wired_count = 0usize;
                let mut has_pwr_or_gnd = false;
                let mut all_passive_or_nc = true;
                for pad in &comp.pads {
                    if !pad.has_copper() {
                        continue;
                    }
                    copper_count += 1;
                    if connected.binary_search(&(refdes.as_str(), pad.id.as_str())).is_ok() {
                        wired_count += 1;
                    }
                    if is_power_or_ground_pad(comp, pad) {
                        has_pwr_or_gnd = true;
                    }
                    if !matches!(pad.pin_type, PinType::Passive | PinType::Nc) {
                        all_passive_or_nc = false;
                    }
                }
                let has_pwr_or_gnd_net = pwr_net_comps.binary_search(&refdes.as_str()).is_ok();
                let is_wired_header =
                    comp.footprint_name.starts_with("Header_") && wired_count > 0;
                // Guard: never waive remaining pads of a >=3-pad generic unnamed passive part
                // that has no power/ground pad classification AND no connected power/ground rail
                // (prevents unpowered soic/qfn/lqfp/sot23/custom ICs from passing ERC=0 via `unused_nc()`).
                if copper_count >= 3
                    && !has_pwr_or_gnd
                    && all_passive_or_nc
                    && !has_pwr_or_gnd_net
                    && !is_wired_header
                {
                    continue;
                }
                let user_named = self.user_named_pads.get(refdes);
                for pad in &comp.pads {
                    if pad.has_copper() {
                        if connected.binary_search(&(refdes.as_str(), pad.id.as_str())).is_err() {
                            let is_user_named =
                                user_named.is_some_and(|set| set.contains(&pad.id));
                            if !is_power_or_ground_pad(comp, pad)
                                && !is_critical_control_pad(comp, pad)
                                && !is_user_named
                            {
                                comp.nc_pads.insert(pad.id.clone());
                            }
                        } else if pad.pin_type != PinType::Nc {
                            comp.nc_pads.remove(&pad.id);
                        }
                    }
                }
            }
        }
    }
    /// Clear auto-NC marks (`unused="nc"` / `unused_nc()`) when a subsequent turn
    /// wires those pads via `net()` or `net_add()`. Explicit `| nc(...)` pads have
    /// `pin_type == PinType::Nc` and remain strictly guarded by ERC.
    #[inline(never)]
    fn clear_auto_nc_for_pads(&mut self, pads: &[PadRef]) {
        if pads.is_empty() {
            return;
        }
        let needs_clear = pads.iter().any(|pr| {
            self.state.components.get(&pr.refdes).is_some_and(|c| {
                c.nc_pads.contains(&pr.pad_id)
                    && c.pads
                        .iter()
                        .find(|p| p.id == pr.pad_id)
                        .is_some_and(|p| p.pin_type != PinType::Nc)
            })
        });
        if !needs_clear {
            return;
        }
        let comps = Arc::make_mut(&mut self.state.components);
        for pr in pads {
            if let Some(comp) = comps.get_mut(&pr.refdes) {
                if comp.nc_pads.contains(&pr.pad_id)
                    && comp
                        .pads
                        .iter()
                        .find(|p| p.id == pr.pad_id)
                        .is_some_and(|p| p.pin_type != PinType::Nc)
                {
                    comp.nc_pads.remove(&pr.pad_id);
                }
            }
        }
    }
    fn tick(&mut self, line: usize) -> Result<(), CoreError> {
        self.steps += 1;
        if self.steps > MAX_EVAL_STEPS {
            return Err(CoreError::fmt(format_args!(
                "line {}: evaluation step limit ({}) exceeded",
                line, MAX_EVAL_STEPS
            )));
        }
        Ok(())
    }

    fn charge_val_mem(&mut self, nodes: usize, bytes: usize, line: usize) -> Result<(), CoreError> {
        self.eval_val_nodes = self.eval_val_nodes.saturating_add(nodes);
        self.eval_mem_bytes = self.eval_mem_bytes.saturating_add(bytes);
        if self.eval_val_nodes > MAX_EVAL_VAL_NODES || self.eval_mem_bytes > MAX_EVAL_MEM_BYTES {
            return Err(line_err(line, "expression memory/value budget exceeded"));
        }
        Ok(())
    }

    fn charge_val_footprint(&mut self, v: &Val, line: usize) -> Result<(), CoreError> {
        let (nodes, bytes) = val_footprint(v);
        self.charge_val_mem(nodes, bytes, line)
    }

    fn lookup_var(&mut self, name: &str, line: usize) -> Result<Option<Val>, CoreError> {
        for i in (0..self.locals.len()).rev() {
            if let Some(v) = self.locals[i].get(name) {
                let (nodes, bytes) = val_footprint(v);
                self.charge_val_mem(nodes, bytes, line)?;
                return Ok(Some(self.locals[i].get(name).unwrap().clone()));
            }
        }
        if self.state.components.contains_key(name) {
            self.charge_val_mem(1, name.len(), line)?;
            return Ok(Some(Val::CompRef(name.to_string())));
        }
        if let Some(sv) = self.state.scalars.get(name) {
            let (nodes, bytes) = scalar_footprint(sv);
            self.charge_val_mem(nodes, bytes, line)?;
            let sv = self.state.scalars.get(name).unwrap();
            return Ok(Some(Val::from_scalar(sv)));
        }
        Ok(None)
    }

    fn exec_stmt(&mut self, stmt: &Stmt) -> Result<(), CoreError> {
        if self.import_depth == 0 && !self.in_trc_delta {
            let stmt_line = match stmt {
                Stmt::Def { line, .. } | Stmt::Assign { line, .. } | Stmt::Expr { line, .. } => {
                    *line
                }
            };
            self.trace_set_line(Some(stmt_line));
        }
        match stmt {
            Stmt::Def {
                name,
                params,
                body,
                source,
                line,
            } => {
                if self.in_trc_delta {
                    return Err(line_err(*line, "def is not allowed inside plugin trc_delta"));
                }
                if matches!(name.as_str(), "def" | "true" | "false") {
                    return Err(line_err3(*line, "cannot shadow reserved keyword '", name, "'"));
                }
                if !self.state.def_sources.contains_key(name)
                    && self.state.def_sources.len() >= MAX_DEF_SOURCES
                {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: def limit ({}) exceeded",
                        line, MAX_DEF_SOURCES
                    )));
                }
                let ud = UserDef {
                    params: params.clone(),
                    body: body.clone(),
                };
                if let Some(slot) = self.defs.iter_mut().find(|(k, _)| k == name) {
                    slot.1 = ud;
                } else {
                    self.defs.push((name.clone(), ud));
                }
                Arc::make_mut(&mut self.state.def_sources).insert(name.clone(), source.clone());
                Ok(())
            }
            Stmt::Assign { name, expr, line } => {
                if self.in_trc_delta {
                    return Err(line_err(
                        *line,
                        "assignment is not allowed inside plugin trc_delta",
                    ));
                }
                if matches!(name.as_str(), "def" | "true" | "false") {
                    return Err(line_err3(*line, "cannot assign to reserved keyword '", name, "'"));
                }
                let val = self.eval_expr(expr)?;
                self.bind_name(name, val, *line)
            }
            Stmt::Expr { expr, line } => {
                let is_top_mod = matches!(
                    expr,
                    Expr::Call { name, .. } if name == "use" || name == "import"
                ) && self.rec_depth == 0
                    && self.call_depth == 0
                    && !self.in_trc_delta;
                self.in_top_level_stmt = is_top_mod;
                let res = self.eval_expr(expr);
                self.in_top_level_stmt = false;
                let val = res?;
                if let Val::CompDraft {
                    comp,
                    constraint,
                    custom_ref,
                    unused_nc,
                    explicit_rot,
                    user_named_pads,
                } = val
                {
                    if comp.mount_type == MountType::Mech {
                        let refdes = custom_ref.unwrap_or_else(|| {
                            let prefix = if comp.footprint_name.starts_with("Fiducial") {
                                "FID"
                            } else {
                                "H"
                            };
                            let mut n = 1usize;
                            while self
                                .state
                                .components
                                .contains_key(&format!("{}{}", prefix, n))
                            {
                                n += 1;
                            }
                            format!("{}{}", prefix, n)
                        });
                        return self.commit_component(
                            refdes,
                            *comp,
                            constraint,
                            unused_nc,
                            explicit_rot,
                            user_named_pads,
                            *line,
                        );
                    }
                    return Err(line_err(*line, "unassigned component draft (assign to a refdes like `R1 = ...`)"));
                }
                Ok(())
            }
        }
    }

    #[inline(never)]
    fn bind_name(&mut self, name: &str, val: Val, line: usize) -> Result<(), CoreError> {
        match val {
            Val::CompDraft {
                comp,
                constraint,
                custom_ref,
                unused_nc,
                explicit_rot,
                user_named_pads,
            } => {
                let refdes = custom_ref.unwrap_or_else(|| name.to_string());
                self.commit_component(
                    refdes.clone(),
                    *comp,
                    constraint,
                    unused_nc,
                    explicit_rot,
                    user_named_pads,
                    line,
                )?;
                if name != refdes {
                    if !name.starts_with('_') {
                        Arc::make_mut(&mut self.state.scalars)
                            .insert(name.to_string(), ScalarValue::CompRef(refdes));
                    } else if let Some(frame) = self.locals.last_mut() {
                        frame.set(name.to_string(), Val::CompRef(refdes));
                    } else {
                        self.locals
                            .push(KwArgs::from_single(name.to_string(), Val::CompRef(refdes)));
                    }
                }
                Ok(())
            }
            Val::List(items) if items.iter().all(|v| matches!(v, Val::CompDraft { .. })) && !items.is_empty() => {
                let mut refs = Vec::with_capacity(items.len());
                for (idx, item) in items.into_iter().enumerate() {
                    if let Val::CompDraft {
                        comp,
                        constraint,
                        custom_ref,
                        unused_nc,
                        explicit_rot,
                        user_named_pads,
                    } = item
                    {
                        let refdes = custom_ref.unwrap_or_else(|| format!("{}_{}", name, idx));
                        self.commit_component(
                            refdes.clone(),
                            *comp,
                            constraint,
                            unused_nc,
                            explicit_rot,
                            user_named_pads,
                            line,
                        )?;
                        refs.push(ScalarValue::CompRef(refdes));
                    }
                }
                let ref_list = ScalarValue::List(refs);
                if !name.starts_with('_') {
                    Arc::make_mut(&mut self.state.scalars).insert(name.to_string(), ref_list);
                } else {
                    let v = Val::from_scalar(&ref_list);
                    if let Some(frame) = self.locals.last_mut() {
                        frame.set(name.to_string(), v);
                    } else {
                        self.locals.push(KwArgs::from_single(name.to_string(), v));
                    }
                }
                Ok(())
            }
            Val::CompRef(r) => {
                // Re-assignment `U1 = U1 | rot(90)` already mutated in place; alias `x = U1` persists CompRef
                if name != r {
                    if !name.starts_with('_') && self.state.components.contains_key(name) {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: cannot assign '{}' over existing component refdes",
                            line, name
                        )));
                    }
                    if !name.starts_with('_') {
                        Arc::make_mut(&mut self.state.scalars)
                            .insert(name.to_string(), ScalarValue::CompRef(r));
                    } else if let Some(frame) = self.locals.last_mut() {
                        frame.set(name.to_string(), Val::CompRef(r));
                    } else {
                        self.locals
                            .push(KwArgs::from_single(name.to_string(), Val::CompRef(r)));
                    }
                }
                Ok(())
            }
            Val::Unit | Val::BoardRef | Val::NetRef(_) => Ok(()),
            other => {
                if self.state.components.contains_key(name) {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: cannot assign scalar to '{}': shadows existing component refdes",
                        line, name
                    )));
                }
                let sv = other
                    .to_scalar(&mut self.eval_val_nodes, &mut self.eval_mem_bytes, line)?
                    .ok_or_else(|| {
                        line_err3(line, "cannot bind non-persistable value to '", name, "'")
                    })?;
                if !name.starts_with('_') {
                    Arc::make_mut(&mut self.state.scalars).insert(name.to_string(), sv);
                } else if let Some(frame) = self.locals.last_mut() {
                    frame.set(name.to_string(), other);
                } else {
                    self.locals
                        .push(KwArgs::from_single(name.to_string(), other));
                }
                Ok(())
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn commit_component(
        &mut self,
        refdes: String,
        mut comp: Component,
        constraint: Option<PlacementConstraint>,
        unused_nc: bool,
        explicit_rot: bool,
        user_named_pads: BTreeSet<String>,
        line: usize,
    ) -> Result<(), CoreError> {
        if refdes.trim().is_empty() {
            return Err(line_err(line, "component refdes cannot be empty"));
        }
        if self.state.components.contains_key(&refdes) {
            return Err(CoreError::fmt(format_args!(
                "line {}: component '{}' already exists (use `remove({})` before replacing, or `{} | ...` to modify)",
                line, refdes, refdes, refdes
            )));
        }
        if self.state.components.len() >= MAX_COMPONENTS {
            return Err(CoreError::fmt(format_args!(
                "line {}: component limit ({}) exceeded",
                line, MAX_COMPONENTS
            )));
        }
        if self.state.total_pad_count() + comp.pads.len() > MAX_PADS {
            return Err(CoreError::fmt(format_args!(
                "line {}: pad limit ({}) exceeded",
                line, MAX_PADS
            )));
        }
        if unused_nc {
            self.auto_unused_nc_comps.insert(refdes.clone());
        }
        if !user_named_pads.is_empty() {
            self.user_named_pads
                .entry(refdes.clone())
                .or_default()
                .extend(user_named_pads);
        }
        comp.refdes = refdes.clone();
        Arc::make_mut(&mut self.state.components).insert(refdes.clone(), comp);
        if explicit_rot {
            self.state.explicit_rot_refs.insert(refdes.clone());
        }
        if let Some(c) = constraint {
            Arc::make_mut(&mut self.state.placement_dag).insert(refdes.clone(), c);
            check_placement_cycles(&self.state.placement_dag)?;
            Arc::make_mut(&mut self.state.placement_dirty).insert(refdes.clone());
        }
        self.state.pours_dirty = true;
        self.trace_part(&refdes);
        Ok(())
    }

    fn eval_expr(&mut self, expr: &Expr) -> Result<Val, CoreError> {
        self.tick(expr.line())?;
        match expr {
            Expr::Int(v, _) => Ok(Val::Num(*v as f64)),
            Expr::Float(v, _) => Ok(Val::Num(*v)),
            Expr::Bool(b, _) => Ok(Val::Bool(*b)),
            Expr::Str(s, line) => {
                self.charge_val_mem(1, s.len(), *line)?;
                Ok(Val::Str(s.clone()))
            }
            Expr::Ident(name, line) => self
                .lookup_var(name, *line)?
                .ok_or_else(|| line_err3(*line, "undefined identifier '", name, "'")),
            Expr::Tuple(items, line) => {
                if items.len() > MAX_LIST_LEN {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: tuple length exceeds {}",
                        line, MAX_LIST_LEN
                    )));
                }
                self.charge_val_mem(
                    1,
                    items.len().saturating_mul(std::mem::size_of::<Val>()),
                    *line,
                )?;
                let mut out = Vec::with_capacity(items.len());
                for it in items {
                    out.push(self.eval_expr(it)?);
                }
                Ok(Val::Tuple(out))
            }
            Expr::List(items, line) => {
                if items.len() > MAX_LIST_LEN {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: list length exceeds {}",
                        line, MAX_LIST_LEN
                    )));
                }
                self.charge_val_mem(
                    1,
                    items.len().saturating_mul(std::mem::size_of::<Val>()),
                    *line,
                )?;
                let mut out = Vec::with_capacity(items.len());
                for it in items {
                    out.push(self.eval_expr(it)?);
                }
                Ok(Val::List(out))
            }
            Expr::ListComp {
                body,
                var,
                iter,
                line,
            } => {
                let iter_val = self.eval_expr(iter)?;
                let elems = match iter_val {
                    Val::List(xs) => xs,
                    _ => {
                        return Err(line_err(*line, "list comprehension iterable must be a list"))
                    }
                };
                if elems.len() > MAX_LIST_LEN {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: comprehension exceeds {} items",
                        line, MAX_LIST_LEN
                    )));
                }
                self.charge_val_mem(
                    1,
                    elems.len().saturating_mul(std::mem::size_of::<Val>()),
                    *line,
                )?;
                let mut out = Vec::with_capacity(elems.len());
                for item in elems {
                    // Promote component refdes strings from `LEDs = [...]` into CompRef automatically
                    let bound = match &item {
                        Val::Str(s) if self.state.components.contains_key(s) => {
                            Val::CompRef(s.clone())
                        }
                        _ => item,
                    };
                    self.locals
                        .push(KwArgs::from_single(var.clone(), bound));
                    self.call_depth += 1;
                    let res = self.eval_expr(body);
                    self.call_depth -= 1;
                    self.locals.pop();
                    out.push(res?);
                }
                Ok(Val::List(out))
            }
            Expr::Unary { op, expr, line } => {
                let v = self.eval_expr(expr)?.as_num(*line, "unary operand")?;
                Ok(Val::Num(match op {
                    UnaryOp::Plus => v,
                    UnaryOp::Neg => -v,
                }))
            }
            Expr::Binary { op, lhs, rhs, line } => {
                let lv = self.eval_expr(lhs)?;
                let rv = self.eval_expr(rhs)?;
                if matches!(op, BinOp::Add) {
                    if let (Val::Str(a), Val::Str(b)) = (&lv, &rv) {
                        const MAX_STR_CONCAT_BYTES: usize = 65_536;
                        if a.len().saturating_add(b.len()) > MAX_STR_CONCAT_BYTES {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: string concatenation exceeds {} byte limit",
                                line, MAX_STR_CONCAT_BYTES
                            )));
                        }
                        let new_len = a.len().saturating_add(b.len());
                        let out = format!("{}{}", a, b);
                        self.charge_val_mem(1, new_len, *line)?;
                        return Ok(Val::Str(out));
                    }
                }
                let a = lv.as_num(*line, "lhs")?;
                let b = rv.as_num(*line, "rhs")?;
                let res = match op {
                    BinOp::Add => a + b,
                    BinOp::Sub => a - b,
                    BinOp::Mul => a * b,
                    BinOp::Div => {
                        if b == 0.0 {
                            return Err(line_err(*line, "division by zero"));
                        }
                        a / b
                    }
                    BinOp::Mod => {
                        if b == 0.0 {
                            return Err(line_err(*line, "modulo by zero"));
                        }
                        a % b
                    }
                };
                if !res.is_finite() {
                    return Err(line_err(*line, "arithmetic produced non-finite value"));
                }
                Ok(Val::Num(res))
            }
            Expr::Field { base, field, line } => {
                let bv = self.eval_expr(base)?;
                self.resolve_field(bv, field, *line)
            }
            Expr::Index { base, index, line } => {
                let bv = self.eval_expr(base)?;
                let iv = self.eval_expr(index)?;
                match (bv, iv) {
                    (Val::CompRef(refdes), Val::Str(pin)) => {
                        self.resolve_field(Val::CompRef(refdes), &pin, *line)
                    }
                    (Val::CompRef(refdes), Val::Num(n)) => {
                        let pin = exact_i64(n, *line, "pin index")?.to_string();
                        self.resolve_field(Val::CompRef(refdes), &pin, *line)
                    }
                    (Val::List(xs), Val::Num(n)) => {
                        let idx = exact_i64(n, *line, "list index")?;
                        if idx < 0 || (idx as u64) >= (xs.len() as u64) {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: list index {} out of bounds (len {})",
                                line,
                                idx,
                                xs.len()
                            )));
                        }
                        let item_ref = &xs[idx as usize];
                        self.charge_val_footprint(item_ref, *line)?;
                        let item = item_ref.clone();
                        match item {
                            Val::Str(s) if self.state.components.contains_key(&s) => {
                                Ok(Val::CompRef(s))
                            }
                            other => Ok(other),
                        }
                    }
                    _ => Err(line_err(*line, "invalid index operation")),
                }
            }
            Expr::Call { name, args, line } => self.eval_call(name, args, *line),
            Expr::Pipe {
                lhs,
                op_name,
                args,
                line,
            } => {
                let target = self.eval_expr(lhs)?;
                self.eval_pipe(target, op_name, args, *line)
            }
        }
    }

    #[inline(never)]
    fn resolve_field(&self, bv: Val, field: &str, line: usize) -> Result<Val, CoreError> {
        let refdes = match bv {
            Val::CompRef(r) => r,
            Val::Str(s) if self.state.components.contains_key(&s) => s,
            _ => {
                return Err(line_err3(line, "cannot access '.", field, "' on non-component value"))
            }
        };
        let comp = self.state.components.get(&refdes).ok_or_else(|| {
            line_err3(line, "unknown component '", &refdes, "'")
        })?;
        let idxs = comp.resolve_pad_indices(field);
        if idxs.is_empty() {
            return Err(CoreError::fmt(format_args!(
                "line {}: component '{}' has no pin or alias '{}'{}",
                line,
                refdes,
                field,
                format_available_pads(comp)
            )));
        }
        let pads = idxs
            .into_iter()
            .map(|i| PadRef::new(refdes.clone(), comp.pads[i].id.clone()))
            .collect();
        Ok(Val::PadRefs(pads))
    }

    #[inline(never)]
    fn eval_args(&mut self, args: &[Arg]) -> Result<(Vec<Val>, KwArgs), CoreError> {
        let mut pos = Vec::new();
        let mut kw = KwArgs::default();
        for a in args {
            let v = self.eval_expr(&a.value)?;
            if let Some(k) = &a.key {
                kw.insert(k.clone(), v)
                    .map_err(|e| line_err(a.value.line(), &e.msg))?;
            } else {
                pos.push(v);
            }
        }
        Ok((pos, kw))
    }

    #[inline(never)]
    fn call_user_def(
        &mut self,
        name: &str,
        def: &UserDef,
        args: &[Arg],
        line: usize,
    ) -> Result<Val, CoreError> {
        self.rec_depth += 1;
        if self.rec_depth > MAX_DEF_RECURSION {
            self.rec_depth -= 1;
            return Err(CoreError::fmt(format_args!(
                "line {}: recursion depth limit ({}) exceeded in '{}'",
                line, MAX_DEF_RECURSION, name
            )));
        }
        // Evaluate call arguments in the caller's scope before isolating callee locals
        let (pos, kw) = match self.eval_args(args) {
            Ok(v) => v,
            Err(e) => {
                self.rec_depth -= 1;
                return Err(e);
            }
        };
        if pos.len() > def.params.len() {
            self.rec_depth -= 1;
            return Err(CoreError::fmt(format_args!(
                "line {}: '{}' expects at most {} positional argument(s), got {}",
                line,
                name,
                def.params.len(),
                pos.len()
            )));
        }
        for (k, _) in &kw.0 {
            if !def.params.iter().any(|p| p.name == *k) {
                self.rec_depth -= 1;
                return Err(CoreError::fmt(format_args!(
                    "line {}: unknown keyword argument '{}' for '{}'",
                    line, k, name
                )));
            }
        }

        // Lexical scoping: isolate callee from outer caller frames (only globals + own frame visible)
        let saved_locals = std::mem::take(&mut self.locals);
        let mut frame = KwArgs::default();
        for (idx, p) in def.params.iter().enumerate() {
            let v = if let Some(kv) = kw.get(&p.name) {
                if idx < pos.len() {
                    self.locals = saved_locals;
                    self.rec_depth -= 1;
                    return Err(CoreError::fmt(format_args!(
                        "line {}: '{}' got multiple values for argument '{}'",
                        line, name, p.name
                    )));
                }
                if let Err(e) = self.charge_val_footprint(kv, line) {
                    self.locals = saved_locals;
                    self.rec_depth -= 1;
                    return Err(e);
                }
                kv.clone()
            } else if idx < pos.len() {
                if let Err(e) = self.charge_val_footprint(&pos[idx], line) {
                    self.locals = saved_locals;
                    self.rec_depth -= 1;
                    return Err(e);
                }
                pos[idx].clone()
            } else if let Some(dexpr) = &p.default {
                match self.eval_expr(dexpr) {
                    Ok(dv) => dv,
                    Err(e) => {
                        self.locals = saved_locals;
                        self.rec_depth -= 1;
                        return Err(e);
                    }
                }
            } else {
                self.locals = saved_locals;
                self.rec_depth -= 1;
                return Err(CoreError::fmt(format_args!(
                    "line {}: missing argument '{}' for '{}'",
                    line, p.name, name
                )));
            };
            if let Err(e) = frame.insert(p.name.clone(), v) {
                self.locals = saved_locals;
                self.rec_depth -= 1;
                return Err(line_err(line, &e.msg));
            }
        }
        self.locals.push(frame);
        self.call_depth += 1;
        let res = self.eval_expr(&def.body);
        self.call_depth -= 1;
        self.locals = saved_locals;
        self.rec_depth -= 1;
        res
    }

    fn eval_call(&mut self, name: &str, args: &[Arg], line: usize) -> Result<Val, CoreError> {
        // Check user-defined `def` macro first (isolated stack frame for safe recursion)
        if let Some(def) = self.defs.iter().find(|(k, _)| k == name).map(|(_, d)| d.clone()) {
            return self.call_user_def(name, &def, args, line);
        }
        self.eval_builtin_call(name, args, line)
    }

    #[inline(never)]
    fn require_board(&self, op: &str, line: usize) -> Result<(), CoreError> {
        if self.state.outline.is_none() {
            return Err(line_err3(line, "board(...) required for ", op, "()"));
        }
        Ok(())
    }

    #[inline(never)]
    fn parse_board_common(
        &self,
        kw: &KwArgs,
        line: usize,
    ) -> Result<(DesignRules, u8, StackupKind, u8, i64), CoreError> {
        let (rules_name, layer_count, stackup) = resolve_board_stackup_and_rules(kw, line)?;
        if state_has_layer_at_or_above(self.state, layer_count) {
            return Err(CoreError::fmt(format_args!(
                "line {}: cannot downgrade board to {}-layer while higher-layer copper/via/keepout geometry exists",
                line, layer_count
            )));
        }
        let copper_oz_f = kw
            .get("copper_oz")
            .map(|v| v.as_num(line, "copper_oz"))
            .transpose()?
            .unwrap_or(1.0);
        if copper_oz_f < 1.0 {
            return Err(line_err(
                line,
                "copper_oz must be 1 or 2; 0.5 oz is not supported by IPC-2152 1/2 oz table",
            ));
        }
        if copper_oz_f != 1.0 && copper_oz_f != 2.0 {
            return Err(line_err(line, "copper_oz must be 1 or 2"));
        }
        let copper_oz: i64 = copper_oz_f as i64;
        let thickness = kw
            .get("thickness")
            .map(|v| mm_to_nm(v.as_num(line, "thickness")?))
            .transpose()?
            .unwrap_or(BoardState::DEFAULT_THICKNESS_NM);
        if !(400_000..=3_200_000).contains(&thickness) {
            return Err(line_err(line, "thickness must be 0.4..=3.2 mm"));
        }
        let rules = DesignRules::from_preset(rules_name)?.with_copper_oz(copper_oz as u8);
        Ok((rules, layer_count, stackup, copper_oz as u8, thickness))
    }

    #[inline(never)]
    fn finish_board_update(&mut self, rules: DesignRules, outline: BoardOutline) {
        if let Some(ref fr) = self.forced_rules {
            if rules.name != fr.name {
                self.outcome.notes.push(format!(
                    "--rules override: enforcing '{}' (script specified '{}')",
                    fr.name, rules.name
                ));
            }
            self.state.rules = fr.clone();
        } else {
            self.state.rules = Arc::new(rules);
        }
        if !is_rect_outline(&outline) {
            self.state.panel = None;
        }
        self.state.outline = Some(Arc::new(outline));
        // Turn-2 board resize dirties all DAG-placed components (center/edge/near/beside)
        let dag_keys: Vec<String> = self.state.placement_dag.keys().cloned().collect();
        Arc::make_mut(&mut self.state.placement_dirty).extend(dag_keys);
        self.state.pours_dirty = true;
        self.trace_board();
    }

    #[inline(never)]
    fn eval_builtin_call(&mut self, name: &str, args: &[Arg], line: usize) -> Result<Val, CoreError> {
        let is_top_mod = self.in_top_level_stmt;
        self.in_top_level_stmt = false;
        if self.in_trc_delta
            && !matches!(
                name,
                "route"
                    | "via"
                    | "unroute"
                    | "label"
                    | "keepout"
                    | "stitch_vias"
                    | "teardrops"
                    | "mil"
                    | "str"
                    | "range"
                    | "abs"
                    | "min"
                    | "max"
                    | "round"
                    | "floor"
                    | "ceil"
                    | "sin"
                    | "cos"
                    | "sqrt"
                    | "ipc_width"
                    | "ipc_clearance"
                    | "imp_width"
                    | "len"
            )
        {
            return Err(line_err3(line, "", name, "() is not allowed inside plugin trc_delta"));
        }
        let (pos, kw) = self.eval_args(args)?;
        match name {
            "res" | "cap" | "ind" | "led" | "diode" | "sot23" | "sot223" | "soic" | "ssop"
            | "tssop" | "qfn" | "dfn" | "lqfp" | "bga" | "dpak" | "usblc6" | "xtal_3225"
            | "tact_switch" | "jst_ph" | "screw_terminal" | "kicad_mod" | "kicad_mod_file" | "pad"
            | "custom_footprint" | "header" | "testpoint" | "fiducial" | "hole" | "usb_c"
            | "jst_sh" | "ch340c" | "ams1117" | "part" => self.eval_fp_builtin(name, &pos, &kw, line),

            "board" | "board_poly" | "panelize" | "keepout" | "legalize" | "autoplace"
            | "autoroute" | "cluster" | "stitch_vias" | "label" | "teardrops" | "remove"
            | "drc" | "erc" => self.eval_board_builtin(name, &pos, &kw, line),

            "net" | "net_add" | "net_remove" | "diff_pair" | "pour" | "unpour" | "via"
            | "route" | "unroute" => self.eval_net_builtin(name, &pos, &kw, line),

            "use" | "import" => self.eval_use_or_import(name, &pos, &kw, is_top_mod, line),
            "plugin" => self.eval_plugin_builtin(&pos, &kw, line),

            "mil" | "str" | "ipc_width" | "ipc_clearance" | "imp_width" | "range"
            | "import_kicad" | "import_kicad_sch" | "import_netlist" => {
                self.eval_misc_builtin(name, &pos, &kw, line)
            }

            other => {
                if let Some(hint) = suggest_builtin_fn(other) {
                    Err(CoreError::fmt(format_args!(
                        "line {}: unknown function '{}'; did you mean '{}()'?",
                        line, other, hint
                    )))
                } else {
                    Err(line_err3(line, "unknown function '", other, "'"))
                }
            }
        }
    }

    #[inline(never)]
    fn eval_fp_builtin(
        &mut self,
        name: &str,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        match name {
            // Passives
            "res" | "cap" | "ind" | "led" | "diode" => {
                reject_unknown_kwargs(
                    kw,
                    &["pkg", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    name,
                    line,
                )?;
                let pkg = pos
                    .first()
                    .or_else(|| kw.get("pkg"))
                    .ok_or_else(|| bad_args(line, name, "(pkg, val) requires package"))?
                    .as_str(line, "pkg")?;
                let val_str = pos
                    .get(1)
                    .or_else(|| kw.get("val"))
                    .or_else(|| kw.get("value"))
                    .map(|v| v.as_str(line, "value"))
                    .transpose()?
                    .unwrap_or("");
                let comp = if name == "diode"
                    && matches!(
                        pkg.to_ascii_uppercase().as_str(),
                        "SMA" | "SMB" | "SOD-323" | "SOD-123"
                    ) {
                    diode_pkg(pkg, val_str, &self.state.rules)?
                } else {
                    smd_chip(name, pkg, val_str, &self.state.rules)?
                };
                finish_fp_draft(comp, kw, line, false)
            }
            // Fixed-package ICs, switches & presets
            "sot223" | "dpak" | "usblc6" | "xtal_3225" | "tact_switch" | "ch340c" | "ams1117" => {
                reject_unknown_kwargs(
                    kw,
                    &["unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    name,
                    line,
                )?;
                let comp = match name {
                    "sot223" => sot223(&self.state.rules),
                    "dpak" => dpak(&self.state.rules),
                    "usblc6" => usblc6(&self.state.rules),
                    "xtal_3225" => xtal_3225(&self.state.rules),
                    "tact_switch" => tact_switch(&self.state.rules),
                    "ch340c" => ch340c(&self.state.rules),
                    _ => ams1117(&self.state.rules),
                };
                finish_fp_draft(comp, kw, line, true)
            }
            // Variable-pin-count presets with default pin counts
            "sot23" | "jst_ph" | "jst_sh" => {
                reject_unknown_kwargs(
                    kw,
                    &["pins", "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    name,
                    line,
                )?;
                let def_n = match name {
                    "sot23" => 3,
                    "jst_ph" => 2,
                    _ => 4,
                };
                let n = pos_or_kw_opt_usize(pos, 0, kw, "pins", line, def_n)?;
                let comp = match name {
                    "sot23" => sot23(n, &self.state.rules)?,
                    "jst_ph" => jst_ph(n, &self.state.rules)?,
                    _ => jst_sh(n, &self.state.rules)?,
                };
                finish_fp_draft(comp, kw, line, true)
            }
            "soic" | "ssop" | "tssop" => {
                reject_unknown_kwargs(
                    kw,
                    &["pins", "pitch", "body_w", "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    name,
                    line,
                )?;
                let n = pos
                    .first()
                    .or_else(|| kw.get("pins"))
                    .ok_or_else(|| bad_args(line, name, "(n) requires pin count"))?
                    .as_pos_usize(line, "pins")?;
                let def_pitch = if name == "soic" { 1.27 } else { 0.65 };
                let def_bw = if name == "soic" { 3.9 } else { 4.4 };
                let pitch = kw_opt_mm(kw, "pitch", line, def_pitch)?;
                let bw = kw_opt_mm(kw, "body_w", line, def_bw)?;
                let comp = gullwing_ic(name, n, pitch, bw, &self.state.rules)?;
                finish_fp_draft(comp, kw, line, true)
            }
            "qfn" => {
                reject_unknown_kwargs(
                    kw,
                    &["pins", "pitch", "body", "epad", "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    "qfn",
                    line,
                )?;
                let n = pos_or_kw_req_usize(pos, 0, kw, "pins", line, "qfn(n, ...) requires pin count")?;
                let pitch = kw_opt_mm(kw, "pitch", line, 0.5)?;
                let body = kw_opt_mm(kw, "body", line, 3.0)?;
                let epad = kw_opt_mm(kw, "epad", line, 0.0)?;
                let comp = qfn(n, pitch, body, epad, &self.state.rules)?;
                finish_fp_draft(comp, kw, line, true)
            }
            "dfn" => {
                reject_unknown_kwargs(
                    kw,
                    &["pins", "pitch", "body", "epad", "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    "dfn",
                    line,
                )?;
                let n = pos_or_kw_req_usize(pos, 0, kw, "pins", line, "dfn(n, ...) requires pin count")?;
                let pitch = kw_opt_mm(kw, "pitch", line, 0.5)?;
                let (body_w, body_h) = match kw.get("body") {
                    Some(v) => parse_size_or_pair(v, line, "body")?,
                    None => (3_000_000, 3_000_000),
                };
                let (epad_w, epad_h) = match kw.get("epad") {
                    Some(v) => parse_size_or_pair(v, line, "epad")?,
                    None => (0, 0),
                };
                let comp = dfn(n, pitch, body_w, body_h, epad_w, epad_h, &self.state.rules)?;
                finish_fp_draft(comp, kw, line, true)
            }
            "lqfp" => {
                reject_unknown_kwargs(
                    kw,
                    &["pins", "pitch", "body", "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    "lqfp",
                    line,
                )?;
                let n = pos_or_kw_req_usize(pos, 0, kw, "pins", line, "lqfp(n, ...) requires pin count")?;
                let pitch = kw_opt_mm(kw, "pitch", line, 0.5)?;
                let default_body_mm = match n {
                    ..=48 => 7.0,
                    49..=64 => 10.0,
                    65..=80 => 12.0,
                    81..=100 => 14.0,
                    _ => 20.0,
                };
                let body = kw_opt_mm(kw, "body", line, default_body_mm)?;
                let comp = lqfp(n, pitch, body, &self.state.rules)?;
                finish_fp_draft(comp, kw, line, true)
            }
            "bga" => {
                reject_unknown_kwargs(
                    kw,
                    &[
                        "rows", "cols", "pitch", "ball", "pad", "body", "depop", "mask",
                        "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d",
                    ],
                    "bga",
                    line,
                )?;
                let rows = pos_or_kw_req_usize(pos, 0, kw, "rows", line, "bga(rows, cols, ...) requires rows")?;
                let cols = pos_or_kw_req_usize(pos, 1, kw, "cols", line, "bga(rows, cols, ...) requires cols")?;
                let pitch = kw_opt_mm(kw, "pitch", line, 0.8)?;
                let ball = kw_opt_mm(kw, "ball", line, 0.45)?;
                let pad_opt = kw
                    .get("pad")
                    .map(|v| mm_to_nm(v.as_num(line, "pad")?))
                    .transpose()?;
                let body_opt = kw
                    .get("body")
                    .map(|v| parse_size_or_pair(v, line, "body"))
                    .transpose()?;
                let mut depop = Vec::new();
                if let Some(dv) = kw.get("depop") {
                    match dv {
                        Val::List(xs) => {
                            for x in xs {
                                depop.push(x.as_str(line, "depop item")?.to_string());
                            }
                        }
                        _ => {
                            return Err(line_err(
                                line,
                                "bga depop must be a list of ball IDs or ranges",
                            ))
                        }
                    }
                }
                let smd_mask = match kw_opt_str(kw, "mask", line)?.unwrap_or("nsmd") {
                    "nsmd" | "NSMD" => false,
                    "smd" | "SMD" => true,
                    other => {
                        return Err(line_err3(line, "unknown bga mask '", other, "' (expected \"nsmd\" or \"smd\")"))
                    }
                };
                let comp = bga(
                    rows,
                    cols,
                    pitch,
                    ball,
                    pad_opt,
                    body_opt,
                    &depop,
                    smd_mask,
                    &self.state.rules,
                )?;
                finish_fp_draft(comp, kw, line, true)
            }
            "part" => {
                let uri = pos_or_kw_req_str(
                    pos,
                    0,
                    kw,
                    "uri",
                    line,
                    "part(uri, ...) requires a part URI string",
                )?;
                if uri.trim().is_empty()
                    || uri.len() > 256
                    || uri.chars().any(|c| (c as u32) < 0x20)
                {
                    return Err(line_err(line, "part() URI must be non-empty printable text <= 256 bytes"));
                }
                let params = kwargs_to_json(kw, &["uri", "unused"], line)?;
                let comp = self.hooks.resolve_part(uri, &params)?;
                Ok(make_comp_draft(comp, unused_is_nc(kw, line)))
            }
            "screw_terminal" => {
                reject_unknown_kwargs(
                    kw,
                    &["pins", "pitch", "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    "screw_terminal",
                    line,
                )?;
                let n = pos_or_kw_opt_usize(pos, 0, kw, "pins", line, 2)?;
                let pitch = kw_opt_mm(kw, "pitch", line, 5.08)?;
                let comp = screw_terminal(n, pitch, &self.state.rules)?;
                finish_fp_draft(comp, kw, line, true)
            }
            "kicad_mod" => {
                reject_unknown_kwargs(
                    kw,
                    &["src", "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    "kicad_mod",
                    line,
                )?;
                let src = pos_or_kw_req_str(
                    pos,
                    0,
                    kw,
                    "src",
                    line,
                    "kicad_mod(src) requires S-expr string",
                )?;
                let comp = parse_kicad_mod(src, &self.state.rules)?;
                finish_fp_draft(comp, kw, line, true)
            }
            "kicad_mod_file" => {
                reject_unknown_kwargs(
                    kw,
                    &["path", "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    "kicad_mod_file",
                    line,
                )?;
                let path = pos_or_kw_req_str(
                    pos,
                    0,
                    kw,
                    "path",
                    line,
                    "kicad_mod_file(path) requires a .kicad_mod file path",
                )?;
                let src = self.hooks.read_kicad_mod(path)?;
                let comp = parse_kicad_mod(&src, &self.state.rules)?;
                finish_fp_draft(comp, kw, line, true)
            }
            "pad" => self.eval_pad_builtin(pos, kw, line),
            "custom_footprint" => self.eval_custom_footprint_builtin(pos, kw, line),
            "header" => {
                reject_unknown_kwargs(
                    kw,
                    &["rows", "cols", "pitch", "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    "header",
                    line,
                )?;
                let rows = pos_or_kw_req_usize(pos, 0, kw, "rows", line, "header(rows, cols) requires rows")?;
                let cols = pos_or_kw_req_usize(pos, 1, kw, "cols", line, "header(rows, cols) requires cols")?;
                let pitch = kw_opt_mm(kw, "pitch", line, 2.54)?;
                let comp = header(rows, cols, pitch, &self.state.rules)?;
                finish_fp_draft(comp, kw, line, true)
            }
            "testpoint" => {
                reject_unknown_kwargs(kw, &["dia", "val", "value"], "testpoint", line)?;
                let dia = mm_to_nm(
                    pos.first()
                        .or_else(|| kw.get("dia"))
                        .map(|v| v.as_num(line, "dia"))
                        .transpose()?
                        .unwrap_or(1.2),
                )?;
                let comp = testpoint(dia, &self.state.rules)?;
                finish_fp_draft(comp, kw, line, false)
            }
            "fiducial" => {
                reject_unknown_kwargs(kw, &["at"], "fiducial", line)?;
                let mut constraint = None;
                if let Some(at_v) = kw.get("at") {
                    constraint = Some(PlacementConstraint::Fixed(at_v.as_pt_mm(line, "at")?));
                }
                Ok(Val::CompDraft {
                    comp: Box::new(fiducial(&self.state.rules)),
                    constraint,
                    custom_ref: None,
                    unused_nc: false,
                    explicit_rot: false,
                    user_named_pads: BTreeSet::new(),
                })
            }
            "hole" => {
                reject_unknown_kwargs(kw, &["dia", "plated"], "hole", line)?;
                let dia = mm_to_nm(
                    pos.first()
                        .or_else(|| kw.get("dia"))
                        .ok_or_else(|| line_err(line, "hole(dia) requires dia"))?
                        .as_num(line, "dia")?,
                )?;
                let plated = kw_opt_bool(kw, "plated", line, false)?;
                Ok(make_comp_draft(hole(dia, plated, &self.state.rules)?, false))
            }
            "usb_c" => {
                reject_unknown_kwargs(
                    kw,
                    &["variant", "unused", "val", "value", "lcsc", "mpn", "dnp", "model3d"],
                    "usb_c",
                    line,
                )?;
                let variant = pos
                    .first()
                    .or_else(|| kw.get("variant"))
                    .map(|v| v.as_str(line, "variant"))
                    .transpose()?
                    .unwrap_or("16p_m12");
                let comp = usb_c(variant, &self.state.rules)?;
                finish_fp_draft(comp, kw, line, true)
            }
            _ => unreachable!(),
        }
    }

    #[inline(never)]
    fn eval_pad_builtin(
        &self,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        reject_unknown_kwargs(
            kw,
            &[
                "id", "at", "size", "rot", "shape", "r", "radius", "hole", "plated",
                "drill", "slot", "mask", "thermal", "paste", "paste_apertures", "copper",
            ],
            "pad",
            line,
        )?;
        let id_val = pos
            .first()
            .or_else(|| kw.get("id"))
            .ok_or_else(|| line_err(line, "pad(id, ...) requires pad id"))?;
        let id = match id_val {
            Val::Str(s) => s.clone(),
            Val::Num(n) => exact_i64(*n, line, "pad id")?.to_string(),
            _ => return Err(line_err(line, "pad id must be string or integer")),
        };
        let at = kw
            .get("at")
            .or_else(|| pos.get(1))
            .map(|v| v.as_pt_mm(line, "at"))
            .transpose()?
            .unwrap_or(Pt::new(0, 0));
        let size = kw
            .get("size")
            .or_else(|| pos.get(2))
            .map(|v| parse_size_or_pair(v, line, "size"))
            .transpose()?
            .unwrap_or((0, 0));
        let rot_mdeg = deg_to_mdeg(kw_opt_num(kw, "rot", line, 0.0)?)?;
        let drill_nm = kw_opt_mm(kw, "drill", line, 0.0)?;
        let slot_nm = kw
            .get("slot")
            .map(|v| parse_size_or_pair(v, line, "slot"))
            .transpose()?;
        let hole_type = if let Some(h) = kw.get("hole") {
            match h.as_str(line, "hole")? {
                "none" | "smd" => HoleType::None,
                "pth" | "thru_hole" => HoleType::Pth,
                "npth" | "np_thru_hole" => HoleType::Npth,
                other => {
                    return Err(line_err3(line, "unknown pad hole type '", other, "' (expected none|pth|npth)"))
                }
            }
        } else if let Some(pl) = kw.get("plated") {
            if pl.as_bool(line, "plated")? {
                HoleType::Pth
            } else {
                HoleType::Npth
            }
        } else if drill_nm > 0 || slot_nm.is_some() {
            HoleType::Pth
        } else {
            HoleType::None
        };
        let shape_str = kw_opt_str(kw, "shape", line)?.unwrap_or("rect");
        let shape = match shape_str {
            "rect" => PadShape::Rect,
            "circle" => PadShape::Circle,
            "oval" | "obround" => PadShape::Obround,
            "roundrect" => {
                let r_nm = kw
                    .get("r")
                    .or_else(|| kw.get("radius"))
                    .map(|v| mm_to_nm(v.as_num(line, "radius")?))
                    .transpose()?
                    .unwrap_or_else(|| (size.0.min(size.1)) / 4);
                PadShape::RoundedRect {
                    radius_nm: r_nm.max(0),
                }
            }
            other => {
                return Err(line_err3(line, "unknown pad shape '", other, "' (expected rect|roundrect|circle|oval)"))
            }
        };
        let mask_expansion_nm = kw
            .get("mask")
            .map(|v| mm_to_nm(v.as_num(line, "mask")?))
            .transpose()?;
        let thermal_relief = kw
            .get("thermal")
            .map(|v| v.as_bool(line, "thermal"))
            .transpose()?;
        let paste = kw
            .get("paste")
            .map(|v| v.as_bool(line, "paste"))
            .transpose()?;
        let paste_apertures = match kw.get("paste_apertures") {
            None => None,
            Some(Val::List(xs)) => {
                if xs.len() > 64 {
                    return Err(line_err(line, "pad paste_apertures exceeds 64 rects"));
                }
                let mut rects = Vec::with_capacity(xs.len());
                for x in xs {
                    if !matches!(x, Val::Tuple(ts) if ts.len() == 4) {
                        return Err(line_err(
                            line,
                            "pad paste_apertures entries must be 4-tuples (x0, y0, x1, y1) in mm",
                        ));
                    }
                    rects.push(parse_rect_mm(x, line, "paste_apertures")?);
                }
                Some(rects)
            }
            Some(_) => {
                return Err(line_err(
                    line,
                    "pad paste_apertures expects a list of 4-tuples (x0, y0, x1, y1) in mm",
                ));
            }
        };
        let copper = kw
            .get("copper")
            .map(|v| v.as_bool(line, "copper"))
            .transpose()?;
        Ok(Val::CustomPad(CustomPadDraft {
            spec: CustomPadSpec {
                id,
                pos: at,
                size,
                rot_mdeg,
                shape,
                hole_type,
                drill_nm,
                slot_nm,
            },
            mask_expansion_nm,
            thermal_relief,
            paste,
            paste_apertures,
            copper,
        }))
    }

    #[inline(never)]
    fn eval_custom_footprint_builtin(
        &self,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        reject_unknown_kwargs(
            kw,
            &[
                "name",
                "pads",
                "body",
                "courtyard",
                "crtyd",
                "mount",
                "overhang",
                "unused",
                "val",
                "value",
                "lcsc",
                "mpn",
                "dnp",
                "model3d",
            ],
            "custom_footprint",
            line,
        )?;
        let fp_name = pos_or_kw_req_str(
            pos,
            0,
            kw,
            "name",
            line,
            "custom_footprint(name, pads=[...]) requires name",
        )?;
        let pads_val = kw
            .get("pads")
            .or_else(|| pos.get(1))
            .ok_or_else(|| line_err(line, "custom_footprint requires pads=[pad(...), ...]"))?;
        let Val::List(pad_vals) = pads_val else {
            return Err(line_err(
                line,
                "custom_footprint pads must be a list of pad(...)",
            ));
        };
        let mut drafts = Vec::with_capacity(pad_vals.len());
        for pv in pad_vals {
            match pv {
                Val::CustomPad(d) => drafts.push(d.clone()),
                _ => {
                    return Err(line_err(
                        line,
                        "custom_footprint pads entries must be pad(...)",
                    ))
                }
            }
        }
        let specs: Vec<CustomPadSpec> = drafts
            .iter()
            .map(|d| {
                let mut s = d.spec.clone();
                let is_paste_only = s.hole_type == HoleType::None
                    && (d.copper == Some(false)
                        || (s.size == (0, 0) && d.paste_apertures.is_some()));
                if is_paste_only && (s.size.0 <= 0 || s.size.1 <= 0) {
                    // Satisfy tracera-fp positive-size invariant; zeroed back below so has_copper() is false.
                    s.size = (1, 1);
                }
                s
            })
            .collect();
        let body_rect = kw
            .get("body")
            .map(|v| parse_rect_mm(v, line, "body"))
            .transpose()?;
        let mut comp =
            custom_footprint(fp_name, specs, body_rect, Vec::new(), &self.state.rules)?;
        // Apply explicit per-pad overrides (mask margin, thermal relief, paste, paste_apertures, copper, NPTH size)
        for (pad, draft) in comp.pads.iter_mut().zip(drafts.iter()) {
            if let Some(m) = draft.mask_expansion_nm {
                pad.mask_expansion_nm = Some(match pad.mask_expansion_nm {
                    Some(clamped) => m.min(clamped),
                    None => m,
                });
            }
            if let Some(tr) = draft.thermal_relief {
                pad.thermal_relief = tr;
            }
            if let Some(has_paste) = draft.paste {
                if !has_paste {
                    pad.paste_apertures.clear();
                } else if pad.paste_apertures.is_empty()
                    && pad.hole_type == HoleType::None
                    && pad.size.0 > 0
                    && pad.size.1 > 0
                {
                    pad.paste_apertures
                        .push(RectNm::from_center_size(Pt::new(0, 0), pad.size.0, pad.size.1));
                }
            }
            if let Some(ref rects) = draft.paste_apertures {
                pad.paste_apertures = rects.clone();
            }
            let is_paste_only = pad.hole_type == HoleType::None
                && (draft.copper == Some(false)
                    || (draft.spec.size == (0, 0) && draft.paste_apertures.is_some()));
            if is_paste_only || (pad.hole_type == HoleType::Npth && draft.spec.size == (0, 0)) {
                pad.size = (0, 0);
            }
        }
        if let Some(cv) = kw.get("courtyard").or_else(|| kw.get("crtyd")) {
            // `[(main), (extra), ...]` = stepped / "T" courtyard: main rect + extra pieces.
            match cv {
                Val::List(xs) if !xs.is_empty() && xs.len() <= 64 => {
                    comp.courtyard = parse_rect_mm(&xs[0], line, "courtyard")?;
                    comp.courtyard_extra = xs[1..]
                        .iter()
                        .map(|x| parse_rect_mm(x, line, "courtyard"))
                        .collect::<Result<_, _>>()?;
                }
                _ => comp.courtyard = parse_rect_mm(cv, line, "courtyard")?,
            }
        }
        if let Some(mv) = kw.get("mount") {
            comp.mount_type = match mv.as_str(line, "mount")? {
                "smd" => MountType::Smd,
                "tht" => MountType::Tht,
                "mech" => MountType::Mech,
                other => {
                    return Err(line_err3(line, "unknown mount type '", other, "' (expected smd|tht|mech)"))
                }
            };
        }
        if let Some(ov) = kw.get("overhang") {
            comp.allow_edge_overhang = ov.as_bool(line, "overhang")?;
        }
        finish_fp_draft(comp, kw, line, true)
    }

    #[inline(never)]
    fn eval_board_builtin(
        &mut self,
        name: &str,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        match name {
            "board" => {
                reject_unknown_kwargs(
                    kw,
                    &[
                        "w",
                        "width",
                        "h",
                        "height",
                        "rules",
                        "layers",
                        "stackup",
                        "copper_oz",
                        "thickness",
                    ],
                    "board",
                    line,
                )?;
                let w = mm_to_nm(
                    pos.first()
                        .or_else(|| kw.get("w"))
                        .or_else(|| kw.get("width"))
                        .ok_or_else(|| line_err(line, "board(w, h) requires width"))?
                        .as_num(line, "width")?,
                )?;
                let h = mm_to_nm(
                    pos.get(1)
                        .or_else(|| kw.get("h"))
                        .or_else(|| kw.get("height"))
                        .ok_or_else(|| line_err(line, "board(w, h) requires height"))?
                        .as_num(line, "height")?,
                )?;
                if !(MIN_BOARD_DIM_NM..=MAX_BOARD_DIM_NM).contains(&w)
                    || !(MIN_BOARD_DIM_NM..=MAX_BOARD_DIM_NM).contains(&h)
                {
                    return Err(line_err(
                        line,
                        "board dimensions must be within [2.0, 500.0] mm",
                    ));
                }
                let (rules, layer_count, stackup, copper_oz, thickness) =
                    self.parse_board_common(kw, line)?;
                let outline = BoardOutline::rect(w, h, thickness, copper_oz)
                    .with_stackup(layer_count, stackup);
                self.finish_board_update(rules, outline);
                Ok(Val::BoardRef)
            }
            "board_poly" => {
                reject_unknown_kwargs(
                    kw,
                    &["rules", "layers", "stackup", "copper_oz", "thickness"],
                    "board_poly",
                    line,
                )?;
                let pts_val = pos
                    .first()
                    .ok_or_else(|| line_err(line, "board_poly([(x,y), ...]) requires vertex list"))?;
                let list = match pts_val {
                    Val::List(xs) => xs,
                    _ => return Err(line_err(line, "board_poly expects a list of (x, y) tuples")),
                };
                if list.len() < 3 || list.len() > MAX_OUTLINE_VERTS {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: board_poly requires 3..={} vertices",
                        line, MAX_OUTLINE_VERTS
                    )));
                }
                let mut pts = Vec::with_capacity(list.len());
                for v in list {
                    pts.push(v.as_pt_mm(line, "board_poly vertex")?);
                }
                if polygon_area_2x(&pts) == 0 || polygon_is_self_intersecting(&pts) {
                    return Err(line_err(
                        line,
                        "board_poly must be non-degenerate and non-self-intersecting",
                    ));
                }
                if polygon_area_2x(&pts) < 0 {
                    pts.reverse();
                }
                let bb = tracera_core::polygon_bbox(&pts);
                if !(MIN_BOARD_DIM_NM..=MAX_BOARD_DIM_NM).contains(&bb.width())
                    || !(MIN_BOARD_DIM_NM..=MAX_BOARD_DIM_NM).contains(&bb.height())
                {
                    return Err(line_err(
                        line,
                        "board_poly bbox must be within [2.0, 500.0] mm",
                    ));
                }
                let (rules, layer_count, stackup, copper_oz, thickness) =
                    self.parse_board_common(kw, line)?;
                let outline = BoardOutline {
                    width_nm: bb.width(),
                    height_nm: bb.height(),
                    corner_radius_nm: 0,
                    outer: pts,
                    cutouts: Vec::new(),
                    thickness_nm: thickness,
                    copper_oz,
                    layer_count,
                    stackup,
                    vscore_lines: Vec::new(),
                };
                self.finish_board_update(rules, outline);
                Ok(Val::BoardRef)
            }
            "panelize" => {
                reject_unknown_kwargs(
                    kw,
                    &["cols", "rows", "rail", "gap", "style"],
                    "panelize",
                    line,
                )?;
                self.require_board("panelize", line)?;
                if let Some(outline) = self.state.outline.as_deref() {
                    if !is_rect_outline(outline) {
                        return Err(line_err(
                            line,
                            "panelize() requires a rectangular board(...) outline; non-rectangular board_poly outlines cannot be v-scored/mousebite-tiled automatically",
                        ));
                    }
                }
                let cols = pos_or_kw_opt_usize(pos, 0, kw, "cols", line, 2)?;
                let rows = pos_or_kw_opt_usize(pos, 1, kw, "rows", line, 2)?;
                if cols.saturating_mul(rows) > 64 {
                    return Err(CoreError::fmt(format_args!("line {}: panelize cols*rows ({}) exceeds limit (64)", line, cols.saturating_mul(rows))));
                }
                let style_str = kw_opt_str(kw, "style", line)?.unwrap_or("vscore");
                let style = match style_str.to_ascii_lowercase().as_str() {
                    "vscore" | "v-score" | "v_score" => PanelStyle::VScore,
                    "mousebite" | "mouse-bite" | "mouse_bite" | "mousebites" => {
                        PanelStyle::MouseBite
                    }
                    other => {
                        return Err(line_err3(line, "unknown panelize style '", other, "' (expected \"vscore\" or \"mousebite\")"))
                    }
                };
                let rail_mm = kw_opt_num(kw, "rail", line, 5.0)?;
                if rail_mm < 0.0 {
                    return Err(line_err(line, "panelize rail must be >= 0"));
                }
                let default_gap = match style {
                    PanelStyle::VScore => 0.0,
                    PanelStyle::MouseBite => 2.0,
                };
                let gap_mm = kw_opt_num(kw, "gap", line, default_gap)?;
                if gap_mm < 0.0 {
                    return Err(line_err(line, "panelize gap must be >= 0"));
                }
                let rail_nm = mm_to_nm(rail_mm)?;
                let gap_nm = mm_to_nm(gap_mm)?;
                let cfg = PanelConfig {
                    cols,
                    rows,
                    rail_nm,
                    gap_nm,
                    style,
                };
                validate_panel_config(self.state, cfg).map_err(|e| {
                    CoreError::fmt(format_args!("line {}: {}", line, e))
                })?;
                self.state.panel = Some(cfg);
                Ok(Val::Unit)
            }
            "keepout" => {
                reject_unknown_kwargs(
                    kw,
                    &[
                        "w",
                        "width",
                        "h",
                        "height",
                        "dia",
                        "radius",
                        "at",
                        "layers",
                        "copper",
                        "pour",
                        "vias",
                        "components",
                        "name",
                        "owner",
                    ],
                    "keepout",
                    line,
                )?;
                let at = kw
                    .get("at")
                    .ok_or_else(|| line_err(line, "keepout requires at=(x, y)"))?
                    .as_pt_mm(line, "at")?;
                let shape = if let Some(dv) = kw.get("dia") {
                    let dia = mm_to_nm(dv.as_num(line, "dia")?)?;
                    if dia <= 0 {
                        return Err(line_err(line, "keepout dia must be > 0"));
                    }
                    KeepoutShape::Circle {
                        center: at,
                        radius_nm: dia / 2,
                    }
                } else if let Some(rv) = kw.get("radius") {
                    let rad = mm_to_nm(rv.as_num(line, "radius")?)?;
                    if rad <= 0 {
                        return Err(line_err(line, "keepout radius must be > 0"));
                    }
                    KeepoutShape::Circle {
                        center: at,
                        radius_nm: rad,
                    }
                } else {
                    let w = mm_to_nm(
                        pos.first()
                            .or_else(|| kw.get("w"))
                            .or_else(|| kw.get("width"))
                            .ok_or_else(|| line_err(line, "keepout(w, h, at=(x,y))"))?
                            .as_num(line, "w")?,
                    )?;
                    let h = mm_to_nm(
                        pos.get(1)
                            .or_else(|| kw.get("h"))
                            .or_else(|| kw.get("height"))
                            .ok_or_else(|| line_err(line, "keepout(w, h, at=(x,y))"))?
                            .as_num(line, "h")?,
                    )?;
                    if w <= 0 || h <= 0 {
                        return Err(line_err(line, "keepout width and height must be > 0"));
                    }
                    KeepoutShape::Rect(RectNm::from_center_size(at, w, h))
                };
                let layers = parse_keepout_layers(kw.get("layers"), self.state.layer_count(), line)?;
                let block_copper = kw_opt_bool(kw, "copper", line, true)?;
                let block_pour = kw_opt_bool(kw, "pour", line, block_copper)?;
                let block_vias = kw_opt_bool(kw, "vias", line, true)?;
                let block_components = kw_opt_bool(kw, "components", line, true)?;
                let label = kw_opt_str(kw, "name", line)?
                    .map(strip_ctrl_chars)
                    .filter(|s| !s.is_empty())
                    .unwrap_or_else(|| "keepout".into());
                let owner_ref = kw_opt_str(kw, "owner", line)?
                    .map(strip_ctrl_chars)
                    .filter(|s| !s.is_empty());
                Arc::make_mut(&mut self.state.keepouts).push(Keepout {
                    label,
                    shape,
                    layers,
                    block_copper,
                    block_vias,
                    block_components,
                    block_pour,
                    owner_ref,
                });
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            "legalize" | "autoplace" => {
                let ap = name == "autoplace";
                reject_unknown_kwargs(kw, if ap { &[] } else { &["optimize"] }, name, line)?;
                self.require_board(name, line)?;
                let optimize = ap || kw_opt_bool(kw, "optimize", line, false)?;
                let moved = if optimize {
                    self.guarded_autoplace()?
                } else {
                    let rot_locks = self.state.explicit_rot_refs.clone();
                    legalize_with_rot_locks_traced(self.state, &rot_locks, self.hooks.trace())?
                };
                refresh_auto_refdes(self.state);
                self.outcome.moved = moved;
                Ok(Val::Unit)
            }
            "cluster" => {
                reject_unknown_kwargs(kw, &[], "cluster", line)?;
                let mut members: Vec<String> = Vec::new();
                let mut ok = self.clusters.len() < 64;
                for v in pos {
                    let items: &[Val] = match v {
                        Val::List(xs) => xs,
                        other => std::slice::from_ref(other),
                    };
                    for it in items {
                        match it {
                            Val::CompRef(r) | Val::Str(r)
                                if self.state.components.contains_key(r) =>
                            {
                                if !members.contains(r) {
                                    members.push(r.clone());
                                }
                            }
                            _ => ok = false,
                        }
                    }
                }
                if !ok || members.len() < 2 {
                    return Err(line_err(
                        line,
                        "cluster([U1, L1, C3]) needs >= 2 existing components (max 64 clusters)",
                    ));
                }
                self.clusters.push(members);
                Ok(Val::Unit)
            }
            "autoroute" => {
                reject_unknown_kwargs(
                    kw,
                    &["ripup", "via_cost", "grid", "nets", "timeout_ms", "incremental"],
                    "autoroute",
                    line,
                )?;
                if !pos.is_empty() {
                    return Err(line_err(
                        line,
                        "autoroute() takes keyword arguments only (ripup, via_cost, grid, nets, timeout_ms, incremental)",
                    ));
                }
                self.require_board("autoroute", line)?;
                if !self.state.placement_dirty.is_empty() {
                    let rot_locks = self.state.explicit_rot_refs.clone();
                    resolve_placement_with_rot_locks_traced(
                        self.state,
                        false,
                        &rot_locks,
                        self.hooks.trace(),
                    )?;
                }
                let ripup_raw = kw
                    .get("ripup")
                    .map(|v| v.as_int(line, "ripup"))
                    .transpose()?
                    .unwrap_or(25);
                if !(MIN_RIPUP as i64..=200).contains(&ripup_raw) {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: ripup must be in {}..={}",
                        line, MIN_RIPUP, MAX_RIPUP
                    )));
                }
                let ripup = ripup_raw.min(MAX_RIPUP as i64);
                let via_cost = kw_opt_num(kw, "via_cost", line, 8.0)?;
                if !(MIN_VIA_COST..=MAX_VIA_COST).contains(&via_cost) {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: via_cost must be in {}..={}",
                        line, MIN_VIA_COST, MAX_VIA_COST
                    )));
                }
                let grid_nm = kw_opt_mm(kw, "grid", line, 0.125)?;
                if !(50_000..=500_000).contains(&grid_nm) {
                    return Err(line_err(line, "routing grid must be 0.05..=0.50 mm"));
                }
                let nets = match kw.get("nets") {
                    None => None,
                    Some(Val::List(xs)) => {
                        let mut v = Vec::with_capacity(xs.len());
                        for x in xs {
                            v.push(x.as_str(line, "nets item")?.to_string());
                        }
                        Some(v)
                    }
                    Some(_) => {
                        return Err(line_err(
                            line,
                            "autoroute(nets=...) expects a list of net names, e.g. nets=[\"A\", \"B\"]",
                        ));
                    }
                };
                let timeout_ms = kw
                    .get("timeout_ms")
                    .map(|v| v.as_int(line, "timeout_ms"))
                    .transpose()?;
                if timeout_ms.is_some_and(|t| !(1_000..=600_000).contains(&t)) {
                    return Err(line_err(line, "autoroute timeout_ms must be 1000..=600000"));
                }
                let summary = self.hooks.autoroute(
                    self.state,
                    RouteConfig {
                        ripup: ripup as usize,
                        via_cost,
                        grid_nm,
                        nets,
                        timeout_ms: timeout_ms.map(|t| t as u64),
                        incremental: kw_opt_bool(kw, "incremental", line, false)?,
                    },
                )?;
                refresh_auto_refdes(self.state);
                self.outcome.route_summary = Some(summary);
                Ok(Val::Unit)
            }
            "stitch_vias" => {
                reject_unknown_kwargs(kw, &["pitch"], "stitch_vias", line)?;
                self.require_board("stitch_vias", line)?;
                let net = pos
                    .first()
                    .ok_or_else(|| line_err(line, "stitch_vias(net, pitch=...) requires net"))?
                    .as_str(line, "net")?
                    .to_string();
                let pitch_nm = mm_to_nm(
                    kw.get("pitch")
                        .or_else(|| pos.get(1))
                        .map(|v| v.as_num(line, "pitch"))
                        .transpose()?
                        .unwrap_or(5.0),
                )?;
                if pitch_nm < 1_000_000 {
                    return Err(line_err(line, "stitch_vias pitch must be >= 1.0 mm"));
                }
                if !self.state.nets.contains_key(&net) {
                    return Err(line_err3(line, "stitch_vias: unknown net '", &net, "'"));
                }
                if self.state.pours_dirty {
                    self.hooks.materialize_pours(self.state)?;
                }
                let mut mat_mask: u8 = 0;
                for p in self.state.pours.iter() {
                    if p.net == net && !p.shapes.is_empty() {
                        mat_mask |= 1u8 << p.layer.idx();
                    }
                }
                let mut intent_mask: u8 = 0;
                for p in self.state.plane_intents.iter() {
                    if p.net == net {
                        intent_mask |= 1u8 << p.layer.idx();
                    }
                }
                let pour_layers = if !self.state.pours.is_empty() {
                    mat_mask.count_ones()
                } else {
                    intent_mask.count_ones()
                };
                if pour_layers == 0 {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: stitch_vias('{}') requires copper pours (none found for net '{}')",
                        line, net, net
                    )));
                }
                if pour_layers == 1 {
                    self.outcome.notes.push(format!(
                        "stitch_vias('{}') skipped: only 1 poured layer",
                        net
                    ));
                    return Ok(Val::Unit);
                }
                let count = self
                    .hooks
                    .stitch_vias(self.state, StitchConfig { net, pitch_nm })?;
                self.outcome
                    .notes
                    .push(format!("stitched {} vias", count));
                Ok(Val::Unit)
            }
            "label" => {
                reject_unknown_kwargs(kw, &["at", "layer", "size", "rot"], "label", line)?;
                let raw_text = pos
                    .first()
                    .ok_or_else(|| line_err(line, "label(text, at=(x,y)) requires text"))?
                    .as_str(line, "text")?;
                if raw_text.chars().count() > MAX_LABEL_CHARS {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: label exceeds {} chars",
                        line, MAX_LABEL_CHARS
                    )));
                }
                let text = strip_ctrl_chars(raw_text);
                if self.state.labels.len() >= MAX_LABELS {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: label limit ({}) exceeded",
                        line, MAX_LABELS
                    )));
                }
                let at = kw
                    .get("at")
                    .ok_or_else(|| line_err(line, "label requires at=(x, y)"))?
                    .as_pt_mm(line, "at")?;
                let layer = parse_outer_layer(
                    kw_opt_str(kw, "layer", line)?.unwrap_or("top"),
                    line,
                    "label",
                )?;
                let size_nm = kw_opt_mm(kw, "size", line, 1.0)?;
                let rot_mdeg = deg_to_mdeg(kw_opt_num(kw, "rot", line, 0.0)?)?;
                let stroke_nm = self.state.rules.min_silk_width_nm;
                Arc::make_mut(&mut self.state.labels).push(SilkLabel {
                    text,
                    pos: at,
                    layer,
                    size_nm: size_nm.max(self.state.rules.min_silk_height_nm),
                    stroke_nm,
                    rot_mdeg,
                    auto_refdes: None,
                });
                Ok(Val::Unit)
            }
            "teardrops" => {
                let cfg = parse_teardrop_cfg(pos, kw, line)?;
                if cfg.is_none() {
                    Arc::make_mut(&mut self.state.teardrops).clear();
                }
                self.state.teardrops_cfg = cfg;
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            "remove" => self.eval_remove_builtin(pos, kw, line),
            "drc" | "erc" => {
                reject_unknown_kwargs(kw, &[], name, line)?;
                self.finalize_unused_nc();
                if self.state.outline.is_some() && self.state.pours_dirty {
                    self.hooks.materialize_pours(self.state)?;
                }
                let rep = self.hooks.verify(self.state)?;
                self.outcome.notes.push(format!(
                    "ERC={} DRC={} UNROUTED={}",
                    rep.erc_count(),
                    rep.drc_count(),
                    rep.unrouted_count()
                ));
                Ok(Val::Unit)
            }
            _ => unreachable!(),
        }
    }

    /// `autoplace()` / `legalize(optimize=true)`: never ends with more placement DRC errors than
    /// plain `legalize()` from the same start (on any DRC error, rerun legalize() and keep
    /// whichever placement is cleaner; ties keep the optimized one).
    #[inline(never)]
    fn guarded_autoplace(&mut self) -> Result<Vec<(String, i64)>, CoreError> {
        let (c0, d0) = (
            self.state.components.clone(),
            self.state.placement_dirty.clone(),
        );
        let rot_locks = self.state.explicit_rot_refs.clone();
        let moved = optimize_placement_with_rot_locks_traced(
            self.state,
            &self.clusters,
            &rot_locks,
            self.hooks.trace(),
        )?;
        let d = self.placement_drc()?;
        if d > 0 {
            let opt = std::mem::replace(&mut self.state.components, c0);
            self.state.placement_dirty = d0;
            let plain = legalize_with_rot_locks_traced(self.state, &rot_locks, None)?;
            if self.placement_drc()? < d {
                if let Some(tr) = self.hooks.trace() {
                    for (refdes, cur) in self.state.components.iter() {
                        if let Some(prev) = opt.get(refdes) {
                            tr.emit_move(
                                refdes,
                                prev.pos,
                                cur.pos,
                                prev.rot_mdeg,
                                cur.rot_mdeg,
                                MoveWhy::Legalize,
                            );
                        }
                    }
                }
                return Ok(plain);
            }
            self.state.components = opt;
        }
        Ok(moved)
    }

    /// DRC error count of the current placement (scratch copy, pours untouched).
    fn placement_drc(&mut self) -> Result<usize, CoreError> {
        let mut t = self.state.clone();
        t.pours_dirty = false;
        Ok(self.hooks.verify(&mut t)?.drc_count())
    }

    #[inline(never)]
    fn eval_remove_builtin(
        &mut self,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        reject_unknown_kwargs(kw, &[], "remove", line)?;
        let refdes = match pos.first() {
            Some(Val::CompRef(r)) | Some(Val::Str(r)) => r.clone(),
            _ => {
                return Err(line_err(
                    line,
                    "remove(refdes) requires a component or name",
                ))
            }
        };
        if self.state.outline.is_some() && !self.state.placement_dirty.is_empty() {
            let rot_locks = self.state.explicit_rot_refs.clone();
            resolve_placement_with_rot_locks_traced(
                self.state,
                false,
                &rot_locks,
                self.hooks.trace(),
            )?;
        }
        let Some(removed_comp) = Arc::make_mut(&mut self.state.components).remove(&refdes) else {
            return Err(line_err3(line, "component '", &refdes, "' does not exist"));
        };
        let mut removed_pad_pts_by_net: BTreeMap<String, Vec<Pt>> = BTreeMap::new();
        for net in self.state.nets.values() {
            for pr in &net.pads {
                if pr.refdes == refdes {
                    if let Some(pad) = removed_comp.pads.iter().find(|p| p.id == pr.pad_id) {
                        removed_pad_pts_by_net
                            .entry(net.name.clone())
                            .or_default()
                            .push(removed_comp.pad_world_pos(pad));
                    }
                }
            }
        }

        Arc::make_mut(&mut self.state.placement_dag).remove(&refdes);
        Arc::make_mut(&mut self.state.placement_dirty).remove(&refdes);
        self.auto_unused_nc_comps.remove(&refdes);
        self.user_named_pads.remove(&refdes);
        self.state.explicit_rot_refs.remove(&refdes);
        Arc::make_mut(&mut self.state.keepouts)
            .retain(|ko| ko.owner_ref.as_deref() != Some(refdes.as_str()));
        // Freeze any DAG children referencing `refdes` at their current resolved position
        let frozen_children: Vec<(String, Pt)> = self
            .state
            .placement_dag
            .iter()
            .filter(|(_, c)| c.dependencies().contains(&refdes.as_str()))
            .filter_map(|(child, _)| {
                self.state
                    .components
                    .get(child)
                    .map(|comp| (child.clone(), comp.pos))
            })
            .collect();
        for (child, pos_pt) in frozen_children {
            Arc::make_mut(&mut self.state.placement_dag)
                .insert(child, PlacementConstraint::Fixed(pos_pt));
        }
        // Prune pads from nets and collect affected/ghost nets
        let mut ghost_nets = BTreeSet::new();
        let mut singleton_nets = BTreeSet::new();
        let mut modified_nets: Vec<String> = Vec::new();
        {
            let nets = Arc::make_mut(&mut self.state.nets);
            for (nname, net) in nets.iter_mut() {
                let before = net.pads.len();
                net.pads.retain(|p| p.refdes != refdes);
                if net.pads.len() < before {
                    if net.pads.is_empty() {
                        ghost_nets.insert(nname.clone());
                    } else {
                        modified_nets.push(nname.clone());
                        if net.pads.len() < 2 {
                            singleton_nets.insert(nname.clone());
                        }
                    }
                }
            }
            for gn in &ghost_nets {
                nets.remove(gn);
            }
        }
        // Prune plane intents and diff pairs referencing ghost nets
        if !ghost_nets.is_empty() {
            Arc::make_mut(&mut self.state.plane_intents).retain(|p| !ghost_nets.contains(&p.net));
            Arc::make_mut(&mut self.state.diff_pairs)
                .retain(|d| !ghost_nets.contains(&d.net_p) && !ghost_nets.contains(&d.net_n));
        }
        // Prune orphaned tracks, dead-end stubs, vias, and teardrops
        prune_affected_net_copper(
            self.state,
            Some(&refdes),
            &removed_pad_pts_by_net,
            &ghost_nets,
            &singleton_nets,
        );
        // Prune stale CompRef/PadRefs entries in scalars and locals
        {
            let scalars = Arc::make_mut(&mut self.state.scalars);
            let mut remove_keys = Vec::new();
            for (k, sv) in scalars.iter_mut() {
                if k == &refdes || prune_scalar_comp(sv, &refdes) {
                    remove_keys.push(k.clone());
                }
            }
            for k in remove_keys {
                scalars.remove(&k);
            }
        }
        for frame in &mut self.locals {
            frame
                .0
                .retain(|(k, v)| k != &refdes && !matches!(v, Val::CompRef(r) if r == &refdes));
        }
        // Remove auto-refdes silkscreen label
        Arc::make_mut(&mut self.state.labels)
            .retain(|l| l.auto_refdes.as_deref() != Some(refdes.as_str()));
        self.state.pours_dirty = true;
        self.trace_gone(&refdes);
        for nname in &modified_nets {
            self.trace_net(nname);
        }
        Ok(Val::Unit)
    }

    #[inline(never)]
    fn eval_net_builtin(
        &mut self,
        name: &str,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        match name {
            "net" | "net_add" | "net_remove" => {
                if kw.contains_key("diff_pair") {
                    return Err(line_err(
                        line,
                        "unknown keyword argument 'diff_pair' for net() — use top-level diff_pair(\"P\", \"N\", max_skew=..., impedance=...)",
                    ));
                }
                reject_unknown_kwargs(kw, &[], name, line)?;
                if pos.len() > 2 {
                    return Err(bad_args(
                        line,
                        name,
                        "(name, [pad1, pad2, ...]) takes 2 arguments; wrap pads in a list [...]",
                    ));
                }
                let net_name = pos
                    .first()
                    .ok_or_else(|| bad_args(line, name, "(name, [...]) requires net name"))?
                    .as_str(line, "net name")?
                    .to_string();
                let list_val = pos
                    .get(1)
                    .ok_or_else(|| bad_args(line, name, "(name, [...]) requires pad list"))?;
                let pads = flatten_pad_list(list_val, &self.state.components, line)?;
                if name == "net" || name == "net_add" {
                    self.clear_auto_nc_for_pads(&pads);
                }
                let mut removed_pad_pts_by_net: BTreeMap<String, Vec<Pt>> = BTreeMap::new();
                let mut ghost_nets = BTreeSet::new();
                let mut singleton_nets = BTreeSet::new();
                let mut delete_empty_net = false;
                {
                    let merge_module_net = name == "net"
                        && ((self.import_depth > 0 && self.state.nets.contains_key(&net_name))
                            || (self.import_depth == 0
                                && self.module_nets.iter().any(|m| m == &net_name)));
                    if self.import_depth > 0
                        && (name == "net" || name == "net_add")
                        && !self.module_nets.iter().any(|m| m == &net_name)
                    {
                        self.module_nets.push(net_name.clone());
                    }
                    if name == "net" && !merge_module_net {
                        if let Some(existing) = self.state.nets.get(&net_name) {
                            for old_pr in &existing.pads {
                                if !pads.contains(old_pr) {
                                    if let Some((_, _, wp)) = self.state.resolve_pad(old_pr) {
                                        removed_pad_pts_by_net
                                            .entry(net_name.clone())
                                            .or_default()
                                            .push(wp);
                                    }
                                }
                            }
                            if !removed_pad_pts_by_net.is_empty() {
                                if pads.is_empty() {
                                    ghost_nets.insert(net_name.clone());
                                } else if pads.len() < 2 {
                                    singleton_nets.insert(net_name.clone());
                                }
                            }
                        }
                        let nets = Arc::make_mut(&mut self.state.nets);
                        if !nets.contains_key(&net_name) && nets.len() >= MAX_NETS {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: net limit ({}) exceeded",
                                line, MAX_NETS
                            )));
                        }
                        let existing = nets.get(&net_name).cloned();
                        let net = Net {
                            name: net_name.clone(),
                            pads,
                            class: existing.as_ref().map(|n| n.class.clone()).unwrap_or_default(),
                            power_source: existing.map(|n| n.power_source).unwrap_or(false),
                        };
                        nets.insert(net_name.clone(), net);
                    } else if name == "net_add" || merge_module_net {
                        let nets = Arc::make_mut(&mut self.state.nets);
                        if !nets.contains_key(&net_name) && nets.len() >= MAX_NETS {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: net limit ({}) exceeded",
                                line, MAX_NETS
                            )));
                        }
                        let entry = nets.entry(net_name.clone()).or_insert_with(|| Net {
                            name: net_name.clone(),
                            pads: Vec::new(),
                            class: NetClass::default(),
                            power_source: false,
                        });
                        for p in pads {
                            if !entry.pads.contains(&p) {
                                entry.pads.push(p);
                            }
                        }
                    } else {
                        let Some(existing) = self.state.nets.get(&net_name) else {
                            return Err(line_err3(line, "net_remove: unknown net '", &net_name, "'"));
                        };
                        for old_pr in &existing.pads {
                            if pads.contains(old_pr) {
                                if let Some((_, _, wp)) = self.state.resolve_pad(old_pr) {
                                    removed_pad_pts_by_net
                                        .entry(net_name.clone())
                                        .or_default()
                                        .push(wp);
                                }
                            }
                        }
                        let nets = Arc::make_mut(&mut self.state.nets);
                        let entry = nets.get_mut(&net_name).unwrap();
                        entry.pads.retain(|p| !pads.contains(p));
                        if entry.pads.is_empty() {
                            delete_empty_net = true;
                            ghost_nets.insert(net_name.clone());
                            nets.remove(&net_name);
                        } else if entry.pads.len() < 2 && !removed_pad_pts_by_net.is_empty() {
                            singleton_nets.insert(net_name.clone());
                        }
                    }
                }
                if delete_empty_net {
                    Arc::make_mut(&mut self.state.plane_intents)
                        .retain(|p| !ghost_nets.contains(&p.net));
                    Arc::make_mut(&mut self.state.diff_pairs)
                        .retain(|d| !ghost_nets.contains(&d.net_p) && !ghost_nets.contains(&d.net_n));
                }
                prune_affected_net_copper(
                    self.state,
                    None,
                    &removed_pad_pts_by_net,
                    &ghost_nets,
                    &singleton_nets,
                );
                self.state.pours_dirty = true;
                self.trace_net(&net_name);
                Ok(Val::NetRef(net_name))
            }
            "diff_pair" => {
                reject_unknown_kwargs(kw, &["max_skew", "gap", "impedance"], "diff_pair", line)?;
                let np = pos
                    .first()
                    .ok_or_else(|| line_err(line, "diff_pair(p, n) requires 2 net names"))?
                    .as_str(line, "net_p")?
                    .to_string();
                let nn = pos
                    .get(1)
                    .ok_or_else(|| line_err(line, "diff_pair(p, n) requires 2 net names"))?
                    .as_str(line, "net_n")?
                    .to_string();
                if np == nn {
                    return Err(line_err(line, "diff_pair(p, n): net names must be distinct"));
                }
                let max_skew = kw_opt_mm(kw, "max_skew", line, 2.0)?;
                if max_skew < 0 {
                    return Err(line_err(line, "diff_pair max_skew must be >= 0"));
                }
                let mut gap_nm = match kw.get("gap") {
                    Some(v) => {
                        let g = mm_to_nm(v.as_num(line, "gap")?)?;
                        if g <= 0 {
                            return Err(line_err(line, "diff_pair gap must be > 0"));
                        }
                        if g < self.state.rules.min_clearance_nm {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: diff_pair gap ({}mm) must be >= rules min_clearance ({}mm)",
                                line,
                                fmt_nm_mm(g, 4),
                                fmt_nm_mm(self.state.rules.min_clearance_nm, 4),
                            )));
                        }
                        Some(g)
                    }
                    None => None,
                };
                let impedance_ohm = match kw.get("impedance") {
                    Some(v) => {
                        let z = v.as_num(line, "impedance")?;
                        if !z.is_finite() || !(60.0..=150.0).contains(&z) {
                            return Err(line_err(
                                line,
                                "diff_pair impedance must be in 60..=150 ohm",
                            ));
                        }
                        Some(z.round() as u16)
                    }
                    None => None,
                };
                if let Some(z) = impedance_ohm {
                    let eff_gap = gap_nm.unwrap_or_else(|| {
                        let base = if self.state.layer_count() >= 4 {
                            150_000
                        } else {
                            200_000
                        };
                        self.state.rules.min_clearance_nm.max(base)
                    });
                    if gap_nm.is_none() {
                        gap_nm = Some(eff_gap);
                    }
                    if self.state.layer_count() >= 4 {
                        let w_nm = imp_width_on_layer_nm(
                            self.state.stackup(),
                            Layer::Top,
                            z as f64,
                            true,
                            eff_gap,
                        )
                        .map_err(|e| CoreError::fmt(format_args!("line {}: {}", line, e)))?;
                        let eff_w = w_nm.max(self.state.rules.min_trace_nm);
                        let nets = Arc::make_mut(&mut self.state.nets);
                        for nm in [&np, &nn] {
                            if let Some(net) = nets.get_mut(nm) {
                                if net.class.width_nm.is_none() {
                                    net.class.width_nm = Some(eff_w);
                                }
                            }
                        }
                    }
                }
                let dp = Arc::make_mut(&mut self.state.diff_pairs);
                dp.retain(|d| {
                    !((d.net_p == np && d.net_n == nn) || (d.net_p == nn && d.net_n == np))
                });
                dp.push(DiffPair {
                    net_p: np.clone(),
                    net_n: nn.clone(),
                    max_skew_nm: max_skew,
                    gap_nm,
                    impedance_ohm,
                });
                if impedance_ohm.is_some() {
                    self.trace_net(&np);
                    self.trace_net(&nn);
                }
                Ok(Val::Unit)
            }
            "pour" => self.eval_pour_builtin(pos, kw, line),
            "unpour" => {
                reject_unknown_kwargs(kw, &["layer"], "unpour", line)?;
                let net_name = pos
                    .first()
                    .ok_or_else(|| line_err(line, "unpour(net, layer=...) requires net"))?
                    .as_str(line, "net")?;
                let layer_str = pos
                    .get(1)
                    .or_else(|| kw.get("layer"))
                    .map(|v| v.as_str(line, "layer"))
                    .transpose()?
                    .unwrap_or("bottom");
                let layer = parse_board_layer(layer_str, self.state.layer_count(), line)?;
                Arc::make_mut(&mut self.state.plane_intents)
                    .retain(|p| !(p.layer == layer && p.net == net_name));
                Arc::make_mut(&mut self.state.pours)
                    .retain(|p| !(p.layer == layer && p.net == net_name));
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            "via" => {
                reject_unknown_kwargs(
                    kw,
                    &[
                        "drill",
                        "dia",
                        "od",
                        "net",
                        "span",
                        "kind",
                        "filled_capped",
                        "tented",
                        "tented_top",
                        "tented_bottom",
                        "to",
                        "lock",
                    ],
                    "via",
                    line,
                )?;
                let x = mm_to_nm(
                    pos.first()
                        .ok_or_else(|| line_err(line, "via(x, y) requires x, y"))?
                        .as_num(line, "x")?,
                )?;
                let y = mm_to_nm(
                    pos.get(1)
                        .ok_or_else(|| line_err(line, "via(x, y) requires x, y"))?
                        .as_num(line, "y")?,
                )?;
                let drill_nm = kw
                    .get("drill")
                    .map(|v| mm_to_nm(v.as_num(line, "drill")?))
                    .transpose()?;
                let od_nm = kw
                    .get("dia")
                    .or_else(|| kw.get("od"))
                    .map(|v| mm_to_nm(v.as_num(line, "dia")?))
                    .transpose()?;
                let tented = kw
                    .get("tented")
                    .map(|v| v.as_bool(line, "tented"))
                    .transpose()?;
                let tented_top = kw
                    .get("tented_top")
                    .map(|v| v.as_bool(line, "tented_top"))
                    .transpose()?
                    .or(tented);
                let tented_bottom = kw
                    .get("tented_bottom")
                    .map(|v| v.as_bool(line, "tented_bottom"))
                    .transpose()?
                    .or(tented);
                let lc = self.state.layer_count();
                let to_layer = kw
                    .get("to")
                    .map(|v| parse_board_layer(v.as_str(line, "to")?, lc, line))
                    .transpose()?;
                let span = match kw.get("span") {
                    Some(Val::Tuple(xs)) if xs.len() == 2 => {
                        let l0 = parse_board_layer(xs[0].as_str(line, "span[0]")?, lc, line)?;
                        let l1 = parse_board_layer(xs[1].as_str(line, "span[1]")?, lc, line)?;
                        if l0 == l1 {
                            return Err(line_err(
                                line,
                                "via span start and end layers must differ",
                            ));
                        }
                        Some((l0, l1))
                    }
                    Some(_) => {
                        return Err(line_err(
                            line,
                            "via span must be a 2-tuple of layer names, e.g. span=(\"top\", \"in1\")",
                        ))
                    }
                    None => None,
                };
                let explicit_kind = match kw_opt_str(kw, "kind", line)? {
                    Some(s) => Some(ViaKind::parse(s).ok_or_else(|| {
                        line_err3(line, "unknown via kind '", s, "' (expected through|blind|buried|micro)")
                    })?),
                    None => None,
                };
                let filled_capped = kw_opt_bool(kw, "filled_capped", line, false)?;

                if let Some(net_s) = kw_opt_str(kw, "net", line)? {
                    self.require_board("via", line)?;
                    if net_s.trim().is_empty() {
                        return Err(line_err(line, "via net name cannot be empty"));
                    }
                    if to_layer.is_some() {
                        return Err(line_err(
                            line,
                            "standalone via(..., net=...) does not take 'to=' (use span=(...))",
                        ));
                    }
                    let (start_layer, end_layer, kind) =
                        resolve_via_span_and_kind(span, explicit_kind, lc, line)?;
                    let (def_drill, def_od) = if kind == ViaKind::Micro {
                        (
                            self.state.rules.min_microvia_drill_nm,
                            self.state.rules.min_microvia_od_nm,
                        )
                    } else {
                        self.state.net_via_spec(net_s)
                    };
                    let drill = drill_nm.unwrap_or(def_drill);
                    let od = od_nm.unwrap_or(def_od);
                    if drill <= 0 || drill >= od {
                        return Err(line_err(line, "via drill must be > 0 and < dia"));
                    }
                    let locked = kw_opt_bool(kw, "lock", line, true)?;
                    let origin = if self.in_trc_delta {
                        CopperOrigin::Plugin
                    } else {
                        CopperOrigin::Manual(None)
                    };
                    Arc::make_mut(&mut self.state.vias).push(Via {
                        pos: Pt::new(x, y),
                        drill_nm: drill,
                        outer_dia_nm: od,
                        net: net_s.to_string(),
                        origin,
                        tented_top: tented_top.unwrap_or(true),
                        tented_bottom: tented_bottom.unwrap_or(true),
                        locked,
                        start_layer,
                        end_layer,
                        kind,
                        filled_capped,
                    });
                    self.state.pours_dirty = true;
                    return Ok(Val::Unit);
                }

                if span.is_some() || explicit_kind.is_some() {
                    let _ = resolve_via_span_and_kind(span, explicit_kind, lc, line)?;
                }
                Ok(Val::ViaWaypoint {
                    pos: Pt::new(x, y),
                    drill_nm,
                    od_nm,
                    tented_top,
                    tented_bottom,
                    to_layer,
                    span,
                    kind: explicit_kind,
                    filled_capped,
                })
            }
            "route" => self.eval_route_builtin(pos, kw, line),
            "unroute" => {
                reject_unknown_kwargs(kw, &["net", "include_locked"], "unroute", line)?;
                let target_net = pos
                    .first()
                    .or_else(|| kw.get("net"))
                    .map(|v| v.as_str(line, "net").map(String::from))
                    .transpose()?;
                let include_locked = kw_opt_bool(kw, "include_locked", line, false)?;
                if self.in_trc_delta && target_net.is_none() && include_locked {
                    return Err(line_err(
                        line,
                        "unroute(include_locked=true) without an explicit net name is not allowed inside plugin trc_delta",
                    ));
                }
                Arc::make_mut(&mut self.state.tracks).retain(|t| {
                    let net_match = target_net.as_deref().is_none_or(|n| t.net == n);
                    !(net_match && (include_locked || !t.locked))
                });
                Arc::make_mut(&mut self.state.vias).retain(|v| {
                    let net_match = target_net.as_deref().is_none_or(|n| v.net == n);
                    !(net_match && (include_locked || !v.locked))
                });
                Arc::make_mut(&mut self.state.teardrops).retain(|td| {
                    let net_match = target_net.as_deref().is_none_or(|n| td.net == n);
                    !net_match
                });
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            _ => unreachable!(),
        }
    }

    #[inline(never)]
    fn eval_pour_builtin(
        &mut self,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        reject_unknown_kwargs(
            kw,
            &["layer", "clearance", "clr", "thermal", "spoke_w", "rect"],
            "pour",
            line,
        )?;
        self.require_board("pour", line)?;
        let net_name = pos
            .first()
            .ok_or_else(|| line_err(line, "pour(net, ...) requires net name"))?
            .as_str(line, "net")?
            .to_string();
        if net_name.trim().is_empty() {
            return Err(line_err(line, "pour net name cannot be empty"));
        }
        let layer_str = kw_opt_str(kw, "layer", line)?.unwrap_or("bottom");
        let layer = parse_board_layer(layer_str, self.state.layer_count(), line)?;
        let clearance = mm_to_nm(
            kw.get("clearance")
                .or_else(|| kw.get("clr"))
                .map(|v| v.as_num(line, "clearance"))
                .transpose()?
                .unwrap_or(0.25),
        )?;
        if clearance <= 0 {
            return Err(line_err(line, "pour clearance must be > 0"));
        }
        let thermal = kw_opt_bool(kw, "thermal", line, true)?;
        let spoke_w = kw_opt_mm(kw, "spoke_w", line, 0.25)?;
        if spoke_w <= 0 {
            return Err(line_err(line, "pour spoke_w must be > 0"));
        }
        let bounds = if let Some(rv) = kw.get("rect") {
            match rv {
                Val::Tuple(v) if v.len() == 4 => {
                    let x1 = mm_to_nm(v[0].as_num(line, "rect.x1")?)?;
                    let y1 = mm_to_nm(v[1].as_num(line, "rect.y1")?)?;
                    let x2 = mm_to_nm(v[2].as_num(line, "rect.x2")?)?;
                    let y2 = mm_to_nm(v[3].as_num(line, "rect.y2")?)?;
                    if x1 >= x2 || y1 >= y2 {
                        return Err(line_err(
                            line,
                            "pour rect=(x1, y1, x2, y2) requires x1 < x2 and y1 < y2",
                        ));
                    }
                    Some(RectNm::new(x1, y1, x2, y2))
                }
                _ => {
                    return Err(line_err(
                        line,
                        "pour rect must be a 4-tuple (x1, y1, x2, y2) in mm",
                    ))
                }
            }
        } else {
            None
        };

        let min_clr_rule = self.state.rules.min_clearance_nm;
        let new_net_clr = self.state.net_clearance(&net_name);
        let existing_intents = self.state.plane_intents.as_ref().clone();
        for existing in existing_intents
            .iter()
            .filter(|p| p.layer == layer && p.net != net_name)
        {
            match (bounds, existing.bounds) {
                (Some(b_new), Some(b_ex)) => {
                    let req_sep = clearance
                        .max(existing.clearance_nm)
                        .max(min_clr_rule)
                        .max(new_net_clr)
                        .max(self.state.net_clearance(&existing.net));
                    let dx = (b_new.min_x - b_ex.max_x)
                        .max(b_ex.min_x - b_new.max_x)
                        .max(0) as i128;
                    let dy = (b_new.min_y - b_ex.max_y)
                        .max(b_ex.min_y - b_new.max_y)
                        .max(0) as i128;
                    let req2 = (req_sep as i128) * (req_sep as i128);
                    if dx * dx + dy * dy < req2 {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: bounded pour '{}' on layer '{}' overlaps or violates {}mm clearance with existing '{}' pour; separate rect bounds by >= {}mm or call unpour(\"{}\", layer=\"{}\")",
                            line,
                            net_name,
                            layer.as_str(),
                            fmt_nm_mm(req_sep, 3),
                            existing.net,
                            fmt_nm_mm(req_sep, 3),
                            existing.net,
                            layer.as_str()
                        )));
                    }
                }
                _ => {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: layer '{}' already has a full-board pour for net '{}'; call unpour(\"{}\", layer=\"{}\") first or pour \"{}\" on layer=\"{}\" (or use disjoint rect=(x1,y1,x2,y2) split pours)",
                        line,
                        layer.as_str(),
                        existing.net,
                        existing.net,
                        layer.as_str(),
                        net_name,
                        layer.opposite().as_str()
                    )));
                }
            }
        }

        let intents = Arc::make_mut(&mut self.state.plane_intents);
        if bounds.is_none() {
            intents.retain(|p| !(p.layer == layer && p.net == net_name));
        } else {
            intents.retain(|p| {
                !(p.layer == layer
                    && p.net == net_name
                    && (p.bounds.is_none() || p.bounds == bounds))
            });
        }
        intents.push(PlaneIntent {
            net: net_name,
            layer,
            clearance_nm: clearance,
            thermal,
            spoke_width_nm: spoke_w.max(self.state.rules.min_pour_width_nm),
            bounds,
            polygon: Vec::new(),
        });
        self.state.pours_dirty = true;
        Ok(Val::Unit)
    }

    #[inline(never)]
    fn eval_route_builtin(
        &mut self,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        reject_unknown_kwargs(
            kw,
            &["layer", "width", "w", "tag", "lock", "pts"],
            "route",
            line,
        )?;
        self.require_board("route", line)?;
        if !self.state.placement_dirty.is_empty() {
            let rot_locks = self.state.explicit_rot_refs.clone();
            resolve_placement_with_rot_locks_traced(
                self.state,
                false,
                &rot_locks,
                self.hooks.trace(),
            )?;
        }
        let net_name = pos
            .first()
            .ok_or_else(|| line_err(line, "route(net, pts=[...]) requires net"))?
            .as_str(line, "net")?
            .to_string();
        let mut cur_layer = parse_board_layer(
            kw_opt_str(kw, "layer", line)?.unwrap_or("top"),
            self.state.layer_count(),
            line,
        )?;
        let width = kw
            .get("width")
            .or_else(|| kw.get("w"))
            .map(|v| mm_to_nm(v.as_num(line, "width")?))
            .transpose()?
            .unwrap_or_else(|| self.state.net_trace_width(&net_name));
        if width <= 0 {
            return Err(line_err(line, "route width must be > 0"));
        }
        let tag = kw_opt_str(kw, "tag", line)?.map(String::from);
        let lock = kw_opt_bool(kw, "lock", line, true)?;
        let pts_val = kw
            .get("pts")
            .or_else(|| pos.get(1))
            .ok_or_else(|| line_err(line, "route() requires pts=[...]"))?;
        let list = match pts_val {
            Val::List(xs) => xs,
            _ => return Err(line_err(line, "pts must be a list")),
        };
        // Idempotent upsert if tag is given
        if let Some(ref t) = tag {
            Arc::make_mut(&mut self.state.tracks).retain(|seg| {
                !(seg.net == net_name && seg.origin == CopperOrigin::Manual(Some(t.clone())))
            });
            Arc::make_mut(&mut self.state.vias).retain(|v| {
                !(v.net == net_name && v.origin == CopperOrigin::Manual(Some(t.clone())))
            });
        }
        let origin = if self.in_trc_delta {
            CopperOrigin::Plugin
        } else {
            CopperOrigin::Manual(tag)
        };
        let lc = self.state.layer_count();
        let (def_drill, def_od) = self.state.net_via_spec(&net_name);
        let mut prev: Option<Pt> = None;
        let mut new_tracks = Vec::new();
        let mut new_vias = Vec::new();
        for item in list {
            match item {
                Val::Tuple(_) => {
                    let pt = item.as_pt_mm(line, "route waypoint")?;
                    if let Some(a) = prev {
                        if a != pt {
                            new_tracks.push(TrackSegment {
                                layer: cur_layer,
                                a,
                                b: pt,
                                width_nm: width,
                                net: net_name.clone(),
                                origin: origin.clone(),
                                locked: lock,
                            });
                        }
                    }
                    prev = Some(pt);
                }
                Val::PadRefs(prs) => {
                    let pr = prs
                        .first()
                        .ok_or_else(|| line_err(line, "empty pad ref in route()"))?;
                    let (_, _, pt) = self.state.resolve_pad(pr).ok_or_else(|| {
                        CoreError::fmt(format_args!(
                            "line {}: unresolved pad {}.{}",
                            line, pr.refdes, pr.pad_id
                        ))
                    })?;
                    if let Some(a) = prev {
                        if a != pt {
                            new_tracks.push(TrackSegment {
                                layer: cur_layer,
                                a,
                                b: pt,
                                width_nm: width,
                                net: net_name.clone(),
                                origin: origin.clone(),
                                locked: lock,
                            });
                        }
                    }
                    prev = Some(pt);
                }
                Val::ViaWaypoint {
                    pos: vpt,
                    drill_nm,
                    od_nm,
                    tented_top,
                    tented_bottom,
                    to_layer,
                    span,
                    kind,
                    filled_capped,
                } => {
                    if let Some(a) = prev {
                        if a != *vpt {
                            new_tracks.push(TrackSegment {
                                layer: cur_layer,
                                a,
                                b: *vpt,
                                width_nm: width,
                                net: net_name.clone(),
                                origin: origin.clone(),
                                locked: lock,
                            });
                        }
                    }
                    let (start_layer, end_layer, via_kind) =
                        resolve_via_span_and_kind(*span, *kind, lc, line)?;
                    let (d_drill, d_od) = if via_kind == ViaKind::Micro {
                        (
                            self.state.rules.min_microvia_drill_nm,
                            self.state.rules.min_microvia_od_nm,
                        )
                    } else {
                        (def_drill, def_od)
                    };
                    let drill = drill_nm.unwrap_or(d_drill);
                    let od = od_nm.unwrap_or(d_od);
                    if drill <= 0 || drill >= od {
                        return Err(line_err(line, "via drill must be > 0 and < dia"));
                    }
                    let via_obj = Via {
                        pos: *vpt,
                        drill_nm: drill,
                        outer_dia_nm: od,
                        net: net_name.clone(),
                        origin: origin.clone(),
                        tented_top: tented_top.unwrap_or(true),
                        tented_bottom: tented_bottom.unwrap_or(true),
                        locked: lock,
                        start_layer,
                        end_layer,
                        kind: via_kind,
                        filled_capped: *filled_capped,
                    };
                    if !via_obj.spans_layer(cur_layer, lc) {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: route current layer '{}' is outside via span ({}..{})",
                            line,
                            cur_layer.as_str(),
                            start_layer.as_str(),
                            end_layer.as_str()
                        )));
                    }
                    let next_layer = if let Some(tl) = *to_layer {
                        if !via_obj.spans_layer(tl, lc) {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: via target layer '{}' is outside via span ({}..{})",
                                line,
                                tl.as_str(),
                                start_layer.as_str(),
                                end_layer.as_str()
                            )));
                        }
                        tl
                    } else if let Some((s0, s1)) = *span {
                        if cur_layer == s0 {
                            s1
                        } else if cur_layer == s1 {
                            s0
                        } else {
                            s1
                        }
                    } else {
                        cur_layer.opposite()
                    };
                    new_vias.push(via_obj);
                    cur_layer = next_layer;
                    prev = Some(*vpt);
                }
                _ => {
                    return Err(line_err(
                        line,
                        "route pts must be (x,y), pad ref, or via(x,y)",
                    ))
                }
            }
        }
        Arc::make_mut(&mut self.state.tracks).extend(new_tracks);
        Arc::make_mut(&mut self.state.vias).extend(new_vias);
        self.state.pours_dirty = true;
        Ok(Val::Unit)
    }

    #[inline(never)]
    fn eval_misc_builtin(
        &mut self,
        name: &str,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        match name {
            "mil" => {
                reject_unknown_kwargs(kw, &[], "mil", line)?;
                let v = pos
                    .first()
                    .ok_or_else(|| line_err(line, "mil(x) requires 1 arg"))?
                    .as_num(line, "mil")?;
                Ok(Val::Num(v * (NM_PER_MIL as f64) / (NM_PER_MM as f64)))
            }
            "str" => {
                reject_unknown_kwargs(kw, &[], "str", line)?;
                if pos.len() != 1 {
                    return Err(line_err(
                        line,
                        "str(x) requires exactly 1 positional argument",
                    ));
                }
                let s = match &pos[0] {
                    Val::Str(s) => s.clone(),
                    Val::Num(v) => {
                        if (*v - v.round()).abs() < 1e-9 && v.abs() < 1e15 {
                            format!("{}", v.round() as i64)
                        } else {
                            format!("{}", v)
                        }
                    }
                    Val::Bool(b) => {
                        if *b {
                            "true".to_string()
                        } else {
                            "false".to_string()
                        }
                    }
                    Val::CompRef(r) => r.clone(),
                    Val::NetRef(n) => n.clone(),
                    other => {
                        return Err(line_err2(line, "str() cannot format ", other.kind_name()))
                    }
                };
                Ok(Val::Str(s))
            }
            "ipc_width" => {
                reject_unknown_kwargs(
                    kw,
                    &["current", "temp_rise", "oz", "copper_oz"],
                    "ipc_width",
                    line,
                )?;
                let current = pos
                    .first()
                    .or_else(|| kw.get("current"))
                    .ok_or_else(|| {
                        line_err(line, "ipc_width(current, ...) requires current (A)")
                    })?
                    .as_num(line, "current")?;
                let temp_rise = pos
                    .get(1)
                    .or_else(|| kw.get("temp_rise"))
                    .map(|v| v.as_num(line, "temp_rise"))
                    .transpose()?
                    .unwrap_or(10.0);
                let default_oz = self
                    .state
                    .outline
                    .as_ref()
                    .map(|o| o.copper_oz as i64)
                    .unwrap_or(1);
                let oz = pos
                    .get(2)
                    .or_else(|| kw.get("oz"))
                    .or_else(|| kw.get("copper_oz"))
                    .map(|v| v.as_int(line, "oz"))
                    .transpose()?
                    .unwrap_or(default_oz);
                if !(1..=4).contains(&oz) {
                    return Err(line_err(line, "ipc_width oz must be in 1..=4"));
                }
                let nm = ipc2152_width_nm(current, oz as u8, temp_rise)?;
                Ok(Val::Num(nm as f64 / NM_PER_MM as f64))
            }
            "ipc_clearance" => {
                reject_unknown_kwargs(kw, &["voltage", "coated"], "ipc_clearance", line)?;
                let voltage = pos
                    .first()
                    .or_else(|| kw.get("voltage"))
                    .ok_or_else(|| {
                        line_err(line, "ipc_clearance(voltage, ...) requires voltage (V peak)")
                    })?
                    .as_num(line, "voltage")?;
                let coated = pos
                    .get(1)
                    .or_else(|| kw.get("coated"))
                    .map(|v| v.as_bool(line, "coated"))
                    .transpose()?
                    .unwrap_or(false);
                let nm = ipc2221_clearance_nm(voltage, coated)?;
                Ok(Val::Num(nm as f64 / NM_PER_MM as f64))
            }
            "imp_width" => {
                reject_unknown_kwargs(
                    kw,
                    &["z", "z_ohm", "diff", "layer", "gap", "stackup"],
                    "imp_width",
                    line,
                )?;
                let z_ohm = pos
                    .first()
                    .or_else(|| kw.get("z"))
                    .or_else(|| kw.get("z_ohm"))
                    .ok_or_else(|| {
                        line_err(
                            line,
                            "imp_width(z_ohm, diff=false, layer=\"top\", gap=0.15) requires target impedance (ohm)",
                        )
                    })?
                    .as_num(line, "z_ohm")?;
                let diff = pos
                    .get(1)
                    .or_else(|| kw.get("diff"))
                    .map(|v| v.as_bool(line, "diff"))
                    .transpose()?
                    .unwrap_or(false);
                let stackup = match kw_opt_str(kw, "stackup", line)? {
                    Some(s) => parse_stackup_kind(s, line)?,
                    None => self.state.stackup(),
                };
                let layer_s = pos
                    .get(2)
                    .or_else(|| kw.get("layer"))
                    .map(|v| v.as_str(line, "layer"))
                    .transpose()?
                    .unwrap_or("top");
                let layer = parse_board_layer(layer_s, stackup.layer_count(), line)?;
                let gap_nm = mm_to_nm(
                    pos.get(3)
                        .or_else(|| kw.get("gap"))
                        .map(|v| v.as_num(line, "gap"))
                        .transpose()?
                        .unwrap_or(0.15),
                )?;
                let nm = imp_width_on_layer_nm(stackup, layer, z_ohm, diff, gap_nm)?;
                Ok(Val::Num(nm as f64 / NM_PER_MM as f64))
            }
            "range" => {
                reject_unknown_kwargs(kw, &[], "range", line)?;
                let (start, stop, step) = match pos.len() {
                    1 => (0, pos[0].as_int(line, "stop")?, 1),
                    2 => (pos[0].as_int(line, "start")?, pos[1].as_int(line, "stop")?, 1),
                    3 => (
                        pos[0].as_int(line, "start")?,
                        pos[1].as_int(line, "stop")?,
                        pos[2].as_int(line, "step")?,
                    ),
                    _ => return Err(line_err(line, "range() expects 1..=3 integer args")),
                };
                if step == 0 {
                    return Err(line_err(line, "range() step cannot be 0"));
                }
                let mut out = Vec::new();
                let mut cur = start;
                while (step > 0 && cur < stop) || (step < 0 && cur > stop) {
                    if out.len() >= MAX_LIST_LEN {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: range() exceeds {} items",
                            line, MAX_LIST_LEN
                        )));
                    }
                    out.push(Val::Num(cur as f64));
                    cur += step;
                }
                self.charge_val_mem(
                    out.len().saturating_add(1),
                    out.len().saturating_mul(std::mem::size_of::<Val>()),
                    line,
                )?;
                Ok(Val::List(out))
            }
            "import_kicad" => {
                reject_unknown_kwargs(kw, &["src", "rules"], "import_kicad", line)?;
                let src = pos_or_kw_req_str(
                    pos,
                    0,
                    kw,
                    "src",
                    line,
                    "import_kicad(src) requires KiCad S-expr string",
                )?;
                let rules = if let Some(ref fr) = self.forced_rules {
                    fr.as_ref().clone()
                } else if let Some(rv) = kw_opt_str(kw, "rules", line)? {
                    DesignRules::from_preset(rv)?
                } else {
                    self.state.rules.as_ref().clone()
                };
                let (mut parsed, notes) = parse_kicad_pcb_with_notes(src, &rules)?;
                if let Some(ref fr) = self.forced_rules {
                    parsed.rules = fr.clone();
                }
                *self.state = parsed;
                self.trace_board();
                self.trace_sync_parts_and_nets();
                self.outcome.notes.extend(notes);
                Ok(Val::BoardRef)
            }
            "import_kicad_sch" => {
                reject_unknown_kwargs(kw, &["src"], "import_kicad_sch", line)?;
                let src = pos_or_kw_req_str(
                    pos,
                    0,
                    kw,
                    "src",
                    line,
                    "import_kicad_sch(src) requires KiCad .kicad_sch S-expr string",
                )?;
                let prev_comp_count = self.state.components.len();
                let prev_net_count = self.state.nets.len();
                let summary = import_kicad_sch(src, self.state)?;
                if self.state.outline.is_some()
                    && (summary.components > 0
                        || summary.nets > 0
                        || self.state.components.len() != prev_comp_count
                        || self.state.nets.len() != prev_net_count)
                {
                    self.state.pours_dirty = true;
                }
                self.outcome.notes.push(format!(
                    "imported KiCad .kicad_sch: {} part(s), {} net(s)",
                    summary.components, summary.nets
                ));
                self.outcome.notes.extend(summary.notes);
                self.trace_sync_parts_and_nets();
                Ok(Val::Unit)
            }
            "import_netlist" => self.eval_import_netlist_builtin(pos, kw, line),
            _ => unreachable!(),
        }
    }

    #[inline(never)]
    fn eval_use_or_import(
        &mut self,
        name: &str,
        pos: &[Val],
        kw: &KwArgs,
        is_top_mod: bool,
        line: usize,
    ) -> Result<Val, CoreError> {
        if !is_top_mod || self.rec_depth > 0 || self.call_depth > 0 {
            return Err(line_err3(line, "", name, "() is only allowed as a top-level statement"));
        }
        let arg_key = if name == "use" { "id" } else { "path" };
        reject_unknown_kwargs(kw, &[arg_key], name, line)?;
        let spec = pos_or_kw_req_str(
            pos,
            0,
            kw,
            arg_key,
            line,
            if name == "use" {
                "use(id) requires module id string"
            } else {
                "import(path) requires relative path string"
            },
        )?;
        if name == "use" {
            if !validate_use_id(spec) {
                return Err(line_err3(line, "invalid use() module id '", spec, "' (expected [a-zA-Z0-9_-]+(/[a-zA-Z0-9_-]+)*)"));
            }
        } else if let Err(reason) = validate_import_path(spec) {
            return Err(CoreError::fmt(format_args!(
                "line {}: invalid import() path '{}': {}",
                line, spec, reason
            )));
        }
        // Prefix specifier ("use:<id>" or "import:<path>") so host ModuleLoader can distinguish
        // library ID lookups from relative file imports without ambiguity.
        let raw_spec = format!("{}:{}", name, spec);
        let key = canonical_module_key(name, spec);
        if self.active_imports.contains(&key) {
            return Err(CoreError::fmt(format_args!(
                "line {}: circular {}('{}') detected",
                line, name, spec
            )));
        }
        if self.loaded_module_keys.contains(&key) {
            return Ok(Val::Unit);
        }
        if self.import_depth >= MAX_IMPORT_DEPTH {
            return Err(CoreError::fmt(format_args!(
                "line {}: import depth limit ({}) exceeded",
                line, MAX_IMPORT_DEPTH
            )));
        }
        if self.import_count >= MAX_IMPORTS_PER_EVAL {
            return Err(CoreError::fmt(format_args!(
                "line {}: import count limit ({}) exceeded",
                line, MAX_IMPORTS_PER_EVAL
            )));
        }
        let src = self.hooks.load_module(&raw_spec)?;
        if src.len() > MAX_MODULE_BYTES {
            return Err(CoreError::fmt(format_args!(
                "line {}: module '{}' size ({} bytes) exceeds {} byte limit",
                line,
                spec,
                src.len(),
                MAX_MODULE_BYTES
            )));
        }
        if self.import_total_bytes.saturating_add(src.len()) > MAX_PAYLOAD_BYTES {
            return Err(CoreError::fmt(format_args!(
                "line {}: cumulative imported module bytes exceed {} byte limit",
                line, MAX_PAYLOAD_BYTES
            )));
        }
        self.import_count += 1;
        self.import_total_bytes += src.len();
        let mod_stmts = parse_script(&src)?;
        self.import_depth += 1;
        self.active_imports.push(key.clone());
        let mut exec_res = Ok(());
        for s in &mod_stmts {
            if let Err(e) = self.exec_stmt(s) {
                exec_res = Err(e);
                break;
            }
        }
        self.active_imports.pop();
        self.import_depth -= 1;
        exec_res?;
        self.loaded_module_keys.insert(key);
        Ok(Val::Unit)
    }

    #[inline(never)]
    fn eval_plugin_builtin(
        &mut self,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        let op = pos_or_kw_req_str(
            pos,
            0,
            kw,
            "op",
            line,
            "plugin(op, ...) requires an operation name",
        )?;
        if op.trim().is_empty() || op.len() > 128 || op.chars().any(|c| (c as u32) < 0x20) {
            return Err(line_err(
                line,
                "plugin() op must be non-empty printable text <= 128 bytes",
            ));
        }
        if self.plugin_calls >= MAX_PLUGIN_CALLS_PER_EVAL {
            return Err(CoreError::fmt(format_args!(
                "line {}: plugin() call limit ({}) exceeded",
                line, MAX_PLUGIN_CALLS_PER_EVAL
            )));
        }
        self.plugin_calls += 1;
        let params = kwargs_to_json(kw, &["op"], line)?;
        if self.state.outline.is_some() && !self.state.placement_dirty.is_empty() {
            let rot_locks = self.state.explicit_rot_refs.clone();
            resolve_placement_with_rot_locks_traced(
                self.state,
                false,
                &rot_locks,
                self.hooks.trace(),
            )?;
        }
        let snapshot = self.state.clone();
        let out = match self.hooks.apply_plugin_transform(self.state, op, &params) {
            Ok(o) => o,
            Err(e) => {
                *self.state = snapshot;
                return Err(e);
            }
        };
        if out.trc_delta.len() > MAX_TRC_DELTA_BYTES {
            *self.state = snapshot;
            return Err(CoreError::fmt(format_args!(
                "line {}: plugin '{}' trc_delta ({} bytes) exceeds {} byte limit",
                line,
                op,
                out.trc_delta.len(),
                MAX_TRC_DELTA_BYTES
            )));
        }
        let delta_stmts = match parse_script(&out.trc_delta) {
            Ok(s) => s,
            Err(e) => {
                *self.state = snapshot;
                return Err(e);
            }
        };
        let prev_in_delta = self.in_trc_delta;
        let saved_locals = std::mem::take(&mut self.locals);
        self.in_trc_delta = true;
        let mut exec_res = Ok(());
        for s in &delta_stmts {
            if let Err(e) = self.exec_stmt(s) {
                exec_res = Err(e);
                break;
            }
        }
        self.in_trc_delta = prev_in_delta;
        self.locals = saved_locals;
        if let Err(e) = exec_res {
            *self.state = snapshot;
            return Err(e);
        }
        for note in out.notes.iter().take(16) {
            let clean: String = note
                .chars()
                .filter(|&c| (c as u32) >= 0x20)
                .take(256)
                .collect();
            if !clean.is_empty() {
                self.outcome.notes.push(clean);
            }
        }
        Ok(Val::Unit)
    }

    #[inline(never)]
    fn eval_import_netlist_builtin(
        &mut self,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<Val, CoreError> {
        reject_unknown_kwargs(kw, &["src", "strict"], "import_netlist", line)?;
        let src = pos_or_kw_req_str(
            pos,
            0,
            kw,
            "src",
            line,
            "import_netlist(src) requires KiCad .net S-expr string",
        )?;
        let strict = kw_opt_bool(kw, "strict", line, false)?;
        let netlist = parse_kicad_netlist(src)?;

        // 1. Populate missing component metadata from netlist (non-destructive)
        {
            let comps = Arc::make_mut(&mut self.state.components);
            for nc in &netlist.components {
                if let Some(comp) = comps.get_mut(&nc.refdes) {
                    if comp.value.is_empty() && !nc.value.is_empty() {
                        comp.value = nc.value.clone();
                    }
                    if comp.lcsc.is_none() && nc.lcsc.is_some() {
                        comp.lcsc = nc.lcsc.clone();
                    }
                    if comp.mpn.is_none() && nc.mpn.is_some() {
                        comp.mpn = nc.mpn.clone();
                    }
                    if nc.dnp {
                        comp.dnp = true;
                    }
                }
            }
        }

        // 2. Wire nets onto existing components by refdes + pin
        let mut warnings: Vec<String> = Vec::new();
        let mut wired_nets = 0usize;
        let mut nc_marks: Vec<(String, String)> = Vec::new();
        let mut resolved_nets: Vec<(String, Vec<PadRef>, bool)> = Vec::new();
        let mut resolved_idx: BTreeMap<String, usize> = BTreeMap::new();
        let mut seen_in_file: BTreeSet<String> = BTreeSet::new();
        let mut file_pad_net: BTreeMap<PadRef, String> = BTreeMap::new();
        let mut existing_pad_net: BTreeMap<PadRef, String> = BTreeMap::new();
        for existing_net in self.state.nets.values() {
            for pr in &existing_net.pads {
                existing_pad_net
                    .entry(pr.clone())
                    .or_insert_with(|| existing_net.name.clone());
            }
        }

        for nl_net in &netlist.nets {
            let is_nc_net = nl_net.nodes.len() == 1
                && (nl_net.name.starts_with("unconnected-")
                    || nl_net.nodes[0].pintype.as_deref() == Some("no_connect"));
            if is_nc_net {
                let node = &nl_net.nodes[0];
                if let Some(comp) = self.state.components.get(&node.refdes) {
                    let mut idxs = comp.resolve_pad_indices(&node.pin);
                    if idxs.is_empty() {
                        if let Some(ref pf) = node.pinfunction {
                            idxs = comp.resolve_pad_indices(pf);
                        }
                    }
                    for idx in idxs {
                        nc_marks.push((node.refdes.clone(), comp.pads[idx].id.clone()));
                    }
                }
                continue;
            }

            if !seen_in_file.insert(nl_net.name.clone()) {
                warnings.push(format!(
                    "import_netlist: duplicate net '{}' in netlist (merging pads)",
                    nl_net.name
                ));
            }

            let mut pads: Vec<PadRef> = Vec::new();
            let mut has_pwr_out = false;
            for node in &nl_net.nodes {
                if node.pintype.as_deref() == Some("power_out") {
                    has_pwr_out = true;
                }
                let Some(comp) = self.state.components.get(&node.refdes) else {
                    warnings.push(format!(
                        "import_netlist: net '{}' references missing component '{}'",
                        nl_net.name, node.refdes
                    ));
                    continue;
                };
                let mut idxs = comp.resolve_pad_indices(&node.pin);
                if idxs.is_empty() {
                    if let Some(ref pf) = node.pinfunction {
                        idxs = comp.resolve_pad_indices(pf);
                    }
                }
                if idxs.is_empty() {
                    warnings.push(format!(
                        "import_netlist: net '{}' references missing pin '{}.{}'",
                        nl_net.name, node.refdes, node.pin
                    ));
                    continue;
                }
                for idx in idxs {
                    let pr = PadRef::new(node.refdes.clone(), comp.pads[idx].id.clone());
                    if let Some(other) = file_pad_net.get(&pr) {
                        if other != &nl_net.name {
                            warnings.push(format!(
                                "import_netlist: pad '{}.{}' conflicts across nets '{}' and '{}'",
                                pr.refdes, pr.pad_id, other, nl_net.name
                            ));
                        }
                    } else if let Some(other) = existing_pad_net.get(&pr) {
                        if other != &nl_net.name {
                            warnings.push(format!(
                                "import_netlist: pad '{}.{}' already on net '{}', conflicts with '{}'",
                                pr.refdes, pr.pad_id, other, nl_net.name
                            ));
                        }
                    }
                    file_pad_net
                        .entry(pr.clone())
                        .or_insert_with(|| nl_net.name.clone());
                    if !pads.contains(&pr) {
                        pads.push(pr);
                    }
                }
            }
            if !pads.is_empty() {
                if let Some(&idx) = resolved_idx.get(&nl_net.name) {
                    let (_, ref mut existing_pads, ref mut existing_pwr) = resolved_nets[idx];
                    for pr in pads {
                        if !existing_pads.contains(&pr) {
                            existing_pads.push(pr);
                        }
                    }
                    *existing_pwr = *existing_pwr || has_pwr_out;
                } else {
                    resolved_idx.insert(nl_net.name.clone(), resolved_nets.len());
                    resolved_nets.push((nl_net.name.clone(), pads, has_pwr_out));
                }
            }
        }

        if strict && !warnings.is_empty() {
            return Err(line_err2(line, "", &warnings.join("; ")));
        }

        if !nc_marks.is_empty() {
            let comps = Arc::make_mut(&mut self.state.components);
            for (refdes, pid) in nc_marks {
                if let Some(comp) = comps.get_mut(&refdes) {
                    comp.nc_pads.insert(pid);
                }
            }
        }

        {
            let nets = Arc::make_mut(&mut self.state.nets);
            for (net_name, pads, has_pwr_out) in resolved_nets {
                if let Some(existing) = nets.get_mut(&net_name) {
                    for pr in pads {
                        if !existing.pads.contains(&pr) {
                            existing.pads.push(pr);
                        }
                    }
                    existing.power_source = existing.power_source || has_pwr_out;
                } else {
                    if nets.len() >= MAX_NETS {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: net limit ({}) exceeded during import_netlist()",
                            line, MAX_NETS
                        )));
                    }
                    nets.insert(
                        net_name.clone(),
                        Net {
                            name: net_name,
                            pads,
                            class: NetClass::default(),
                            power_source: has_pwr_out,
                        },
                    );
                }
                wired_nets += 1;
            }
        }

        self.state.pours_dirty = true;
        self.trace_sync_parts_and_nets();
        self.outcome.notes.push(format!(
            "imported netlist: {} net(s), {} warning(s)",
            wired_nets,
            warnings.len()
        ));
        self.outcome.notes.extend(warnings);
        Ok(Val::Unit)
    }

    #[inline(never)]
    fn eval_pipe(
        &mut self,
        target: Val,
        op: &str,
        args: &[Arg],
        line: usize,
    ) -> Result<Val, CoreError> {
        if self.in_trc_delta {
            return Err(line_err3(line, "pipe mutation '| ", op, "()' is not allowed inside plugin trc_delta"));
        }
        let (pos, kw) = self.eval_args(args)?;
        match target {
            Val::BoardRef => {
                self.apply_board_pipe(op, &pos, &kw, line)?;
                Ok(Val::BoardRef)
            }
            Val::CompDraft {
                mut comp,
                mut constraint,
                mut custom_ref,
                mut unused_nc,
                mut explicit_rot,
                mut user_named_pads,
            } => {
                if op == "unused_nc" {
                    reject_unknown_kwargs(&kw, &[], "unused_nc", line)?;
                    if !pos.is_empty() {
                        return Err(line_err(line, "unused_nc() takes no arguments"));
                    }
                    unused_nc = true;
                } else {
                    self.apply_comp_pipe(
                        &mut comp,
                        &mut constraint,
                        &mut custom_ref,
                        op,
                        &pos,
                        &kw,
                        line,
                    )?;
                    if op == "pins" {
                        for (pad_key, _) in &kw.0 {
                            user_named_pads.insert(pad_key.clone());
                        }
                    }
                    if op == "rot" {
                        explicit_rot = true;
                    }
                }
                Ok(Val::CompDraft {
                    comp,
                    constraint,
                    custom_ref,
                    unused_nc,
                    explicit_rot,
                    user_named_pads,
                })
            }
            Val::CompRef(refdes) => {
                if op == "unused_nc" {
                    reject_unknown_kwargs(&kw, &[], "unused_nc", line)?;
                    if !pos.is_empty() {
                        return Err(line_err(line, "unused_nc() takes no arguments"));
                    }
                    if !self.state.components.contains_key(&refdes) {
                        return Err(line_err3(line, "unknown component '", &refdes, "'"));
                    }
                    self.auto_unused_nc_comps.insert(refdes.clone());
                    return Ok(Val::CompRef(refdes));
                }
                if op == "clear_nc" {
                    self.auto_unused_nc_comps.remove(&refdes);
                }
                let mut comp = self
                    .state
                    .components
                    .get(&refdes)
                    .ok_or_else(|| line_err3(line, "unknown component '", &refdes, "'"))?
                    .clone();
                let prev_comp = if self.hooks.trace().is_some() {
                    Some(comp.clone())
                } else {
                    None
                };
                let prev_pos = comp.pos;
                let prev_rot = comp.rot_mdeg;
                let prev_side = comp.side;
                let mut constraint = self.state.placement_dag.get(&refdes).cloned();
                let mut custom_ref = None;
                let prev_constraint = constraint.clone();
                self.apply_comp_pipe(
                    &mut comp,
                    &mut constraint,
                    &mut custom_ref,
                    op,
                    &pos,
                    &kw,
                    line,
                )?;
                if op == "pins" {
                    let entry = self.user_named_pads.entry(refdes.clone()).or_default();
                    for (pad_key, _) in &kw.0 {
                        entry.insert(pad_key.clone());
                    }
                }
                // Allow Turn-2 auto-orient passive to re-evaluate when a passive's `near()` constraint changes
                if op == "near"
                    && comp.pads.len() == 2
                    && !comp.locked
                    && !self.state.explicit_rot_refs.contains(&refdes)
                {
                    comp.rot_mdeg = 0;
                }
                if op == "rot" {
                    self.state.explicit_rot_refs.insert(refdes.clone());
                }
                Arc::make_mut(&mut self.state.components).insert(refdes.clone(), comp.clone());
                let geometry_changed = constraint != prev_constraint
                    || comp.pos != prev_pos
                    || comp.rot_mdeg != prev_rot
                    || comp.side != prev_side
                    || matches!(
                        op,
                        "rot" | "flip" | "side" | "at" | "edge" | "near" | "beside" | "align"
                    );
                if constraint != prev_constraint {
                    if let Some(c) = constraint {
                        Arc::make_mut(&mut self.state.placement_dag).insert(refdes.clone(), c);
                        check_placement_cycles(&self.state.placement_dag)?;
                    }
                }
                if geometry_changed {
                    Arc::make_mut(&mut self.state.placement_dirty).insert(refdes.clone());
                }
                if !matches!(op, "rating" | "group" | "height" | "model3d" | "waive") {
                    self.state.pours_dirty = true;
                }
                if let Some(ref prev) = prev_comp {
                    self.trace_comp_mutation(&refdes, prev, &comp);
                }
                if let Some(new_ref) = custom_ref {
                    if new_ref != refdes {
                        self.rename_component(&refdes, &new_ref, line)?;
                        return Ok(Val::CompRef(new_ref));
                    }
                }
                Ok(Val::CompRef(refdes))
            }
            Val::NetRef(net_name) => {
                self.apply_net_pipe(&net_name, op, &pos, &kw, line)?;
                Ok(Val::NetRef(net_name))
            }
            _ => Err(line_err3(line, "cannot pipe '| ", op, "(...)' onto this value")),
        }
    }

    #[inline(never)]
    fn rename_component(
        &mut self,
        old_ref: &str,
        new_ref: &str,
        line: usize,
    ) -> Result<(), CoreError> {
        if new_ref.is_empty() {
            return Err(line_err(line, "ref() name cannot be empty"));
        }
        if self.state.components.contains_key(new_ref) {
            return Err(CoreError::fmt(format_args!(
                "line {}: cannot rename '{}' to '{}': target refdes already exists",
                line, old_ref, new_ref
            )));
        }
        let comps = Arc::make_mut(&mut self.state.components);
        let mut comp = comps.remove(old_ref).ok_or_else(|| {
            CoreError::fmt(format_args!("line {}: unknown component '{}'", line, old_ref))
        })?;
        comp.refdes = new_ref.to_string();
        comps.insert(new_ref.to_string(), comp);
        if self.auto_unused_nc_comps.remove(old_ref) {
            self.auto_unused_nc_comps.insert(new_ref.to_string());
        }
        if let Some(pads) = self.user_named_pads.remove(old_ref) {
            self.user_named_pads.insert(new_ref.to_string(), pads);
        }
        if self.state.explicit_rot_refs.remove(old_ref) {
            self.state.explicit_rot_refs.insert(new_ref.to_string());
        }
        for ko in Arc::make_mut(&mut self.state.keepouts).iter_mut() {
            if ko.owner_ref.as_deref() == Some(old_ref) {
                ko.owner_ref = Some(new_ref.to_string());
            }
        }

        {
            let dag = Arc::make_mut(&mut self.state.placement_dag);
            if let Some(c) = dag.remove(old_ref) {
                dag.insert(new_ref.to_string(), c);
            }
            for c in dag.values_mut() {
                rename_constraint_refs(c, old_ref, new_ref);
            }
        }
        {
            let dirty = Arc::make_mut(&mut self.state.placement_dirty);
            if dirty.remove(old_ref) {
                dirty.insert(new_ref.to_string());
            }
        }
        let mut modified_nets: Vec<String> = Vec::new();
        for net in Arc::make_mut(&mut self.state.nets).values_mut() {
            let mut changed = false;
            for pr in &mut net.pads {
                if pr.refdes == old_ref {
                    pr.refdes = new_ref.to_string();
                    changed = true;
                }
            }
            if changed {
                modified_nets.push(net.name.clone());
            }
        }
        for label in Arc::make_mut(&mut self.state.labels).iter_mut() {
            if label.auto_refdes.as_deref() == Some(old_ref) {
                label.auto_refdes = Some(new_ref.to_string());
                label.text = new_ref.to_string();
            }
        }
        for tr in Arc::make_mut(&mut self.state.tracks).iter_mut() {
            if let CopperOrigin::Thermal(r) = &mut tr.origin {
                if r == old_ref {
                    *r = new_ref.to_string();
                }
            }
        }
        for via in Arc::make_mut(&mut self.state.vias).iter_mut() {
            if let CopperOrigin::Thermal(r) = &mut via.origin {
                if r == old_ref {
                    *r = new_ref.to_string();
                }
            }
        }
        for sv in Arc::make_mut(&mut self.state.scalars).values_mut() {
            rename_scalar_refs(sv, old_ref, new_ref);
        }
        for frame in &mut self.locals {
            for (_, v) in &mut frame.0 {
                rename_val_refs(v, old_ref, new_ref);
            }
        }
        self.state.pours_dirty = true;
        self.trace_gone(old_ref);
        self.trace_part(new_ref);
        for nname in &modified_nets {
            self.trace_net(nname);
        }
        Ok(())
    }

    #[inline(never)]
    fn apply_board_pipe(
        &mut self,
        op: &str,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<(), CoreError> {
        if self.state.outline.is_none() {
            return Err(line_err3(line, "board(...) required for ", op, "()"));
        }
        if op == "teardrops" {
            let cfg = parse_teardrop_cfg(pos, kw, line)?;
            if cfg.is_none() {
                Arc::make_mut(&mut self.state.teardrops).clear();
            }
            self.state.teardrops_cfg = cfg;
            self.state.pours_dirty = true;
            return Ok(());
        }
        let outline_arc = self
            .state
            .outline
            .as_mut()
            .ok_or_else(|| line_err(line, "no active board"))?;
        let outline = Arc::make_mut(outline_arc);
        match op {
            "corner_radius" => {
                reject_unknown_kwargs(kw, &["r", "radius"], "corner_radius", line)?;
                if !is_rect_outline(outline) {
                    return Err(line_err(
                        line,
                        "corner_radius() is only supported on rectangular board(w, h) outlines, not board_poly([...]); round vertices in the polygon directly",
                    ));
                }
                let r = mm_to_nm(
                    pos.first()
                        .or_else(|| kw.get("r"))
                        .or_else(|| kw.get("radius"))
                        .ok_or_else(|| line_err(line, "corner_radius(r) requires radius"))?
                        .as_num(line, "radius")?,
                )?;
                if r < 0 || 2 * r > outline.width_nm.min(outline.height_nm) {
                    return Err(line_err(line, "corner_radius must satisfy 0 <= 2*r <= min(w, h)"));
                }
                let bb = outline.bbox();
                let mut poly = rect_with_corner_radius_poly(outline.width_nm, outline.height_nm, r);
                for p in &mut poly {
                    p.x += bb.min_x;
                    p.y += bb.min_y;
                }
                outline.corner_radius_nm = r;
                outline.outer = poly;
                self.state.pours_dirty = true;
                self.trace_board();
                Ok(())
            }
            "mount_holes" => {
                reject_unknown_kwargs(
                    kw,
                    &["dia", "head_dia", "inset", "plated", "corners"],
                    "mount_holes",
                    line,
                )?;
                if !is_rect_outline(outline) {
                    return Err(line_err(
                        line,
                        "mount_holes() is only supported on rectangular board(w, h) outlines; on board_poly([...]) place explicit `H1 = hole(3.2) | at(x, y)` inside the outline",
                    ));
                }
                let dia = mm_to_nm(
                    kw.get("dia")
                        .or_else(|| pos.first())
                        .map(|v| v.as_num(line, "dia"))
                        .transpose()?
                        .unwrap_or(3.2),
                )?;
                let head_dia = mm_to_nm(
                    kw.get("head_dia")
                        .map(|v| v.as_num(line, "head_dia"))
                        .transpose()?
                        .unwrap_or((dia as f64 / NM_PER_MM as f64) + 2.2),
                )?;
                let inset = mm_to_nm(
                    kw.get("inset")
                        .map(|v| v.as_num(line, "inset"))
                        .transpose()?
                        .unwrap_or(3.5),
                )?;
                if head_dia <= 0 || inset <= 0 {
                    return Err(line_err(line, "mount_holes head_dia and inset must be > 0"));
                }
                let plated = kw
                    .get("plated")
                    .map(|v| v.as_bool(line, "plated"))
                    .transpose()?
                    .unwrap_or(false);
                let corners: Vec<String> = match kw.get("corners") {
                    None => vec!["nw".into(), "ne".into(), "sw".into(), "se".into()],
                    Some(Val::List(xs)) => {
                        let mut out = Vec::with_capacity(xs.len());
                        for x in xs {
                            out.push(x.as_str(line, "corner")?.to_string());
                        }
                        out
                    }
                    Some(_) => {
                        return Err(line_err(
                            line,
                            "mount_holes(corners=...) expects a list of corners, e.g. corners=[\"nw\", \"ne\"]",
                        ));
                    }
                };
                let bb = outline.bbox();
                let rules = self.state.rules.clone();
                for c in corners {
                    let pt = match c.as_str() {
                        "sw" => Pt::new(bb.min_x + inset, bb.min_y + inset),
                        "se" => Pt::new(bb.max_x - inset, bb.min_y + inset),
                        "nw" => Pt::new(bb.min_x + inset, bb.max_y - inset),
                        "ne" => Pt::new(bb.max_x - inset, bb.max_y - inset),
                        other => {
                            return Err(line_err3(line, "unknown corner '", other, "' (expected nw|ne|sw|se)"))
                        }
                    };
                    let mut hcomp = hole(dia, plated, &rules)?;
                    if self.state.components.len() >= MAX_COMPONENTS {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: component limit ({}) exceeded",
                            line, MAX_COMPONENTS
                        )));
                    }
                    if self.state.total_pad_count() + hcomp.pads.len() > MAX_PADS {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: pad limit ({}) exceeded",
                            line, MAX_PADS
                        )));
                    }
                    let mut idx = self.state.components.len() + 1;
                    let mut refdes = format!("H_{}_{}", c.to_uppercase(), idx);
                    while self.state.components.contains_key(&refdes) {
                        idx += 1;
                        refdes = format!("H_{}_{}", c.to_uppercase(), idx);
                    }
                    hcomp.refdes = refdes.clone();
                    hcomp.pos = pt;
                    hcomp.locked = true;
                    Arc::make_mut(&mut self.state.components).insert(refdes.clone(), hcomp);
                    // Auto-generate screw-head keepout (§5.2)
                    Arc::make_mut(&mut self.state.keepouts).push(Keepout {
                        label: format!("screw_{}", c),
                        shape: KeepoutShape::Circle {
                            center: pt,
                            radius_nm: head_dia / 2,
                        },
                        layers: KeepoutLayers::Both,
                        block_copper: !plated,
                        block_pour: !plated,
                        block_vias: true,
                        block_components: true,
                        owner_ref: Some(refdes.clone()),
                    });
                    self.trace_part(&refdes);
                }
                self.state.pours_dirty = true;
                Ok(())
            }
            "cutout" => {
                reject_unknown_kwargs(kw, &["w", "width", "h", "height", "at"], "cutout", line)?;
                if outline.cutouts.len() >= MAX_CUTOUTS {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: cutout limit ({}) exceeded",
                        line, MAX_CUTOUTS
                    )));
                }
                let cw = mm_to_nm(
                    pos.first()
                        .or_else(|| kw.get("w"))
                        .or_else(|| kw.get("width"))
                        .ok_or_else(|| line_err(line, "cutout(w, h, at=(x,y))"))?
                        .as_num(line, "w")?,
                )?;
                let ch = mm_to_nm(
                    pos.get(1)
                        .or_else(|| kw.get("h"))
                        .or_else(|| kw.get("height"))
                        .ok_or_else(|| line_err(line, "cutout(w, h, at=(x,y))"))?
                        .as_num(line, "h")?,
                )?;
                if cw < self.state.rules.min_cutout_width_nm
                    || ch < self.state.rules.min_cutout_width_nm
                {
                    return Err(line_err(line, "cutout dimensions must be >= 1.0 mm"));
                }
                let at = kw
                    .get("at")
                    .ok_or_else(|| line_err(line, "cutout requires at=(x,y)"))?
                    .as_pt_mm(line, "at")?;
                let r = RectNm::from_center_size(at, cw, ch);
                let cut_pts = vec![
                    Pt::new(r.min_x, r.min_y),
                    Pt::new(r.max_x, r.min_y),
                    Pt::new(r.max_x, r.max_y),
                    Pt::new(r.min_x, r.max_y),
                ];
                if !cut_pts.iter().all(|&p| point_in_polygon(p, &outline.outer)) {
                    return Err(line_err(line, "cutout must lie strictly inside board outline"));
                }
                const MIN_CUTOUT_WEB_NM: i64 = 500_000;
                let min_web_sq = (MIN_CUTOUT_WEB_NM as i128) * (MIN_CUTOUT_WEB_NM as i128);
                let ring_too_close = |ring: &[Pt]| -> bool {
                    let n = ring.len();
                    if n < 3 {
                        return false;
                    }
                    for i in 0..4 {
                        let ca = cut_pts[i];
                        let cb = cut_pts[(i + 1) % 4];
                        for j in 0..n {
                            if segment_to_segment_dist_sq(ca, cb, ring[j], ring[(j + 1) % n])
                                < min_web_sq
                            {
                                return true;
                            }
                        }
                    }
                    false
                };
                if outline.cutouts.iter().any(|c| {
                    cut_pts.iter().any(|&p| point_in_polygon(p, c))
                        || c.iter().any(|&p| point_in_polygon(p, &cut_pts))
                }) {
                    return Err(line_err(
                        line,
                        "cutout cannot overlap or nest inside an existing cutout",
                    ));
                }
                if ring_too_close(&outline.outer)
                    || outline.cutouts.iter().any(|c| ring_too_close(c))
                {
                    return Err(line_err(line, "cutout must leave at least 0.50 mm web thickness to board outline and other cutouts"));
                }
                outline.cutouts.push(cut_pts);
                self.state.pours_dirty = true;
                self.trace_board();
                Ok(())
            }
            "fiducial" => Err(line_err(line, "fiducial() is a standalone component constructor, not a board pipe — write FID1 = fiducial() | at(5, 5)")),
            other => Err(line_err3(line, "unknown board pipe operator '", other, "'")),
        }
    }

    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn apply_comp_pipe(
        &self,
        comp: &mut Component,
        constraint: &mut Option<PlacementConstraint>,
        custom_ref: &mut Option<String>,
        op: &str,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<(), CoreError> {
        match op {
            "ref" => {
                reject_unknown_kwargs(kw, &[], "ref", line)?;
                let r = pos
                    .first()
                    .ok_or_else(|| line_err(line, "ref(name) requires string"))?
                    .as_str(line, "ref")?
                    .to_string();
                if r.trim().is_empty() {
                    return Err(line_err(line, "ref(name) cannot be empty"));
                }
                *custom_ref = Some(r);
                Ok(())
            }
            "value" => {
                reject_unknown_kwargs(kw, &[], "value", line)?;
                comp.value = pos
                    .first()
                    .ok_or_else(|| line_err(line, "value(s) requires string"))?
                    .as_str(line, "value")?
                    .to_string();
                Ok(())
            }
            "lcsc" => {
                reject_unknown_kwargs(kw, &[], "lcsc", line)?;
                comp.lcsc = Some(
                    pos.first()
                        .ok_or_else(|| line_err(line, "lcsc(s) requires string"))?
                        .as_str(line, "lcsc")?
                        .to_string(),
                );
                Ok(())
            }
            "mpn" => {
                reject_unknown_kwargs(kw, &[], "mpn", line)?;
                comp.mpn = Some(
                    pos.first()
                        .ok_or_else(|| line_err(line, "mpn(s) requires string"))?
                        .as_str(line, "mpn")?
                        .to_string(),
                );
                Ok(())
            }
            "rating" => {
                reject_unknown_kwargs(kw, &["v", "mw"], "rating", line)?;
                if !pos.is_empty() {
                    return Err(line_err(line, "rating() expects keyword arguments v=... and/or mw=..."));
                }
                if !kw.contains_key("v") && !kw.contains_key("mw") {
                    return Err(line_err(line, "rating() requires at least one of v=... or mw=..."));
                }
                if let Some(vv) = kw.get("v") {
                    let volts = vv.as_num(line, "v")?;
                    if !volts.is_finite() || volts <= 0.0 || volts > 1_000_000.0 {
                        return Err(line_err(line, "rating v must be > 0"));
                    }
                    comp.voltage_rating_mv = Some((volts * 1000.0).round() as i64);
                }
                if let Some(mwv) = kw.get("mw") {
                    let mw = mwv.as_num(line, "mw")?;
                    if !mw.is_finite() || mw <= 0.0 || mw > 1_000_000_000.0 {
                        return Err(line_err(line, "rating mw must be > 0"));
                    }
                    comp.power_rating_mw = Some(mw.round() as i64);
                }
                Ok(())
            }
            "group" => {
                reject_unknown_kwargs(kw, &[], "group", line)?;
                let g = pos
                    .first()
                    .ok_or_else(|| {
                        line_err(line, "group(name) requires string")
                    })?
                    .as_str(line, "group")?
                    .to_string();
                if g.trim().is_empty() {
                    return Err(line_err(line, "group(name) cannot be empty"));
                }
                comp.sch_group = Some(g);
                Ok(())
            }
            "height" => {
                reject_unknown_kwargs(kw, &[], "height", line)?;
                let h_mm = pos
                    .first()
                    .ok_or_else(|| line_err(line, "height(mm) requires height in mm"))?
                    .as_num(line, "height")?;
                if !h_mm.is_finite() || h_mm <= 0.0 || h_mm > 200.0 {
                    return Err(line_err(line, "height must be in (0.0, 200.0] mm"));
                }
                comp.height_nm = Some(mm_to_nm(h_mm)?);
                Ok(())
            }
            "model3d" => {
                reject_unknown_kwargs(kw, &["path", "offset", "rot"], "model3d", line)?;
                let path = pos_or_kw_req_str(
                    pos,
                    0,
                    kw,
                    "path",
                    line,
                    "model3d(path, offset=[0,0,0], rot=[0,0,0]) requires path string",
                )?;
                validate_model3d_path(path).map_err(|e| line_err(line, &e.msg))?;
                let offset_nm = match kw.get("offset").or_else(|| pos.get(1)) {
                    Some(v) => {
                        let (x, y, z) = parse_vec3_num(v, line, "offset")?;
                        (mm_to_nm(x)?, mm_to_nm(y)?, mm_to_nm(z)?)
                    }
                    None => (0, 0, 0),
                };
                let rot_mdeg = match kw.get("rot").or_else(|| pos.get(2)) {
                    Some(v) => {
                        let (rx, ry, rz) = parse_vec3_num(v, line, "rot")?;
                        (
                            norm_mdeg(deg_to_mdeg(rx)?),
                            norm_mdeg(deg_to_mdeg(ry)?),
                            norm_mdeg(deg_to_mdeg(rz)?),
                        )
                    }
                    None => (0, 0, 0),
                };
                comp.model3d = Some(Model3dRef {
                    path: path.to_string(),
                    offset_nm,
                    rot_mdeg,
                });
                Ok(())
            }
            "dnp" => {
                reject_unknown_kwargs(kw, &[], "dnp", line)?;
                comp.dnp = pos
                    .first()
                    .map(|v| v.as_bool(line, "dnp"))
                    .transpose()?
                    .unwrap_or(true);
                Ok(())
            }
            "lock" => {
                reject_unknown_kwargs(kw, &[], "lock", line)?;
                comp.locked = pos
                    .first()
                    .map(|v| v.as_bool(line, "lock"))
                    .transpose()?
                    .unwrap_or(true);
                Ok(())
            }
            "side" => {
                reject_unknown_kwargs(kw, &[], "side", line)?;
                let s = pos
                    .first()
                    .ok_or_else(|| line_err(line, "side(\"top\"|\"bottom\")"))?
                    .as_str(line, "side")?;
                comp.side = parse_outer_layer(s, line, "side")?;
                Ok(())
            }
            "flip" => {
                reject_unknown_kwargs(kw, &[], "flip", line)?;
                comp.side = comp.side.opposite();
                Ok(())
            }
            "rot" => {
                reject_unknown_kwargs(kw, &[], "rot", line)?;
                let deg = pos
                    .first()
                    .ok_or_else(|| line_err(line, "rot(deg) requires degrees"))?
                    .as_num(line, "rot")?;
                comp.rot_mdeg = norm_mdeg(comp.rot_mdeg + deg_to_mdeg(deg)?);
                Ok(())
            }
            "cpl_rot" => {
                reject_unknown_kwargs(kw, &[], "cpl_rot", line)?;
                let deg = pos
                    .first()
                    .ok_or_else(|| line_err(line, "cpl_rot(deg) requires degrees"))?
                    .as_num(line, "cpl_rot")?;
                comp.cpl_rot_offset_mdeg = deg_to_mdeg(deg)?;
                Ok(())
            }
            "cpl_offset" => {
                reject_unknown_kwargs(kw, &[], "cpl_offset", line)?;
                let x = mm_to_nm(
                    pos.first()
                        .ok_or_else(|| line_err(line, "cpl_offset(x, y)"))?
                        .as_num(line, "x")?,
                )?;
                let y = mm_to_nm(
                    pos.get(1)
                        .ok_or_else(|| line_err(line, "cpl_offset(x, y)"))?
                        .as_num(line, "y")?,
                )?;
                comp.cpl_xy_offset_nm = Pt::new(x, y);
                Ok(())
            }
            "pins" => {
                let was_pre_aliased = !comp.pin_aliases.is_empty();
                for (pad_key, val) in &kw.0 {
                    let alias = val.as_str(line, "pin alias")?.to_string();
                    if !comp.pads.iter().any(|p| p.id == *pad_key) {
                        let pre = if was_pre_aliased {
                            " [already pre-aliased — remove | pins(...)]"
                        } else {
                            ""
                        };
                        return Err(CoreError::fmt(format_args!(
                            "line {}: footprint '{}' has no physical pad '{}'{} {}",
                            line,
                            comp.footprint_name,
                            pad_key,
                            pre,
                            format_available_pads(comp).trim_start()
                        )));
                    }
                    let entry = comp.pin_aliases.entry(alias).or_default();
                    if !entry.contains(pad_key) {
                        entry.push(pad_key.clone());
                    }
                }
                Ok(())
            }
            "pin_types" => {
                for (pin_key, val) in &kw.0 {
                    let pt = match val.as_str(line, "pin_type")? {
                        "passive" => PinType::Passive,
                        "in" => PinType::In,
                        "out" => PinType::Out,
                        "bidir" => PinType::Bidir,
                        "pwr_in" => PinType::PwrIn,
                        "pwr_out" => PinType::PwrOut,
                        "nc" => PinType::Nc,
                        other => {
                            return Err(line_err3(line, "unknown pin type '", other, "'"))
                        }
                    };
                    let idxs = comp.resolve_pad_indices(pin_key);
                    if idxs.is_empty() {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: pin_types: footprint '{}' has no pin or alias '{}'{}",
                            line,
                            comp.footprint_name,
                            pin_key,
                            format_available_pads(comp)
                        )));
                    }
                    for i in idxs {
                        comp.pads[i].pin_type = pt;
                        if pt == PinType::Nc {
                            comp.nc_pads.insert(comp.pads[i].id.clone());
                        }
                    }
                }
                Ok(())
            }
            "nc" => {
                reject_unknown_kwargs(kw, &[], "nc", line)?;
                let list: &[Val] = match pos {
                    [Val::List(xs)] => xs.as_slice(),
                    [] => {
                        return Err(line_err(
                            line,
                            "nc([...]) expects pin name(s) or a list of pin names/numbers",
                        ))
                    }
                    _ => pos,
                };
                for item in list {
                    let key = match item {
                        Val::Str(s) => s.clone(),
                        Val::Num(n) => (n.round() as i64).to_string(),
                        _ => {
                            return Err(line_err(line, "nc() items must be pin names or integers"))
                        }
                    };
                    let idxs = comp.resolve_pad_indices(&key);
                    if idxs.is_empty() {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: nc() pin '{}' not found on '{}'{}",
                            line,
                            key,
                            comp.footprint_name,
                            format_available_pads(comp)
                        )));
                    }
                    for &i in &idxs {
                        let pad = &comp.pads[i];
                        if is_power_or_ground_pad(comp, pad) || is_critical_control_pad(comp, pad) {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: cannot mark critical power/ground/control pin '{}' (pad {}) on '{}' as nc()",
                                line, key, pad.id, comp.footprint_name
                            )));
                        }
                    }
                    for i in idxs {
                        comp.nc_pads.insert(comp.pads[i].id.clone());
                        comp.pads[i].pin_type = PinType::Nc;
                    }
                }
                Ok(())
            }
            "waive" => {
                reject_unknown_kwargs(kw, &[], "waive", line)?;
                let list: &[Val] = match pos {
                    [Val::List(xs)] => xs.as_slice(),
                    [] => {
                        return Err(line_err(
                            line,
                            "waive(...) expects one or more check code strings (e.g. \"usb_cc\", \"led_resistor\")",
                        ))
                    }
                    _ => pos,
                };
                if list.is_empty() {
                    return Err(line_err(
                        line,
                        "waive(...) expects one or more check code strings",
                    ));
                }
                const VALID_WAIVER_CODES: &[&str] = &[
                    "usb_cc",
                    "led_resistor",
                    "led_polarity",
                    "i2c_pullup",
                    "xtal_caps",
                    "voltage_derating",
                    "ic_decoupling",
                    "diff_pair",
                    "lcsc",
                    "switch_short",
                    "gnd_return",
                    "all",
                ];
                for item in list {
                    let code = item.as_str(line, "waive")?.trim().to_ascii_lowercase();
                    if code.is_empty() {
                        return Err(line_err(line, "waive() check code cannot be empty"));
                    }
                    if !VALID_WAIVER_CODES.contains(&code.as_str()) {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: unknown waive() check code '{}' (valid codes: {})",
                            line,
                            code,
                            VALID_WAIVER_CODES.join(", ")
                        )));
                    }
                    comp.waived_checks.insert(code);
                }
                Ok(())
            }
            "thermal_vias" => {
                reject_unknown_kwargs(kw, &["grid", "drill", "net"], "thermal_vias", line)?;
                if !pos.is_empty() {
                    return Err(line_err(
                        line,
                        "thermal_vias() takes keyword arguments only (grid, drill, net)",
                    ));
                }
                let drill = mm_to_nm(
                    kw.get("drill")
                        .map(|v| v.as_num(line, "drill"))
                        .transpose()?
                        .unwrap_or(0.3),
                )?;
                let (rows, cols) = match kw.get("grid") {
                    Some(Val::Tuple(xs) | Val::List(xs)) if xs.len() == 2 => (
                        xs[0].as_pos_usize(line, "grid rows")?,
                        xs[1].as_pos_usize(line, "grid cols")?,
                    ),
                    None => auto_thermal_grid(comp, drill, &self.state.rules),
                    Some(Val::Str(g)) if g == "auto" => {
                        auto_thermal_grid(comp, drill, &self.state.rules)
                    }
                    Some(_) => {
                        return Err(line_err(
                            line,
                            "thermal_vias(grid=...) expects (rows, cols), [rows, cols], or \"auto\"",
                        ));
                    }
                };
                let net = kw
                    .get("net")
                    .map(|v| v.as_str(line, "net"))
                    .transpose()?
                    .unwrap_or("GND");
                configure_thermal_vias(comp, rows, cols, drill, net, &self.state.rules)?;
                Ok(())
            }
            "at" => {
                reject_unknown_kwargs(kw, &[], "at", line)?;
                if let Some(Val::Str(s)) = pos.first() {
                    if s == "center" {
                        *constraint = Some(PlacementConstraint::Center);
                        return Ok(());
                    }
                }
                let pt = if pos.len() == 2 {
                    Pt::new(
                        mm_to_nm(pos[0].as_num(line, "x")?)?,
                        mm_to_nm(pos[1].as_num(line, "y")?)?,
                    )
                } else if let Some(v) = pos.first() {
                    v.as_pt_mm(line, "at")?
                } else {
                    return Err(line_err(line, "at(x, y) or at(\"center\") expected"));
                };
                comp.pos = pt;
                *constraint = Some(PlacementConstraint::Fixed(pt));
                Ok(())
            }
            "edge" => {
                reject_unknown_kwargs(kw, &["side", "inset", "offset"], "edge", line)?;
                let side_s = pos
                    .first()
                    .or_else(|| kw.get("side"))
                    .ok_or_else(|| line_err(line, "edge(side, ...) requires side"))?
                    .as_str(line, "side")?;
                let side = CardinalDir::parse(side_s).ok_or_else(|| {
                    line_err3(line, "invalid edge side '", side_s, "'")
                })?;
                let inset = mm_to_nm(
                    kw.get("inset")
                        .map(|v| v.as_num(line, "inset"))
                        .transpose()?
                        .unwrap_or(0.0),
                )?;
                let offset = mm_to_nm(
                    kw.get("offset")
                        .map(|v| v.as_num(line, "offset"))
                        .transpose()?
                        .unwrap_or(0.0),
                )?;
                *constraint = Some(PlacementConstraint::Edge {
                    side,
                    inset_nm: inset,
                    offset_nm: offset,
                });
                Ok(())
            }
            "near" => {
                reject_unknown_kwargs(kw, &["gap", "dist", "side", "dir"], "near", line)?;
                let (target_ref, target_pad) = match pos.first() {
                    Some(Val::PadRefs(prs)) if !prs.is_empty() => {
                        (prs[0].refdes.clone(), Some(prs[0].pad_id.clone()))
                    }
                    Some(Val::CompRef(r)) => (r.clone(), None),
                    _ => {
                        return Err(line_err(line, "near(target, gap=..., side=...) requires component or pad"))
                    }
                };
                let gap = mm_to_nm(
                    kw.get("gap")
                        .or_else(|| kw.get("dist"))
                        .or_else(|| pos.get(1))
                        .map(|v| v.as_num(line, "gap"))
                        .transpose()?
                        .unwrap_or(0.8),
                )?;
                let side = match kw
                    .get("side")
                    .or_else(|| kw.get("dir"))
                    .map(|v| v.as_str(line, "side"))
                    .transpose()?
                {
                    None | Some("auto") => None,
                    Some(s) => Some(CardinalDir::parse(s).ok_or_else(|| {
                        line_err3(line, "invalid side '", s, "'")
                    })?),
                };
                *constraint = Some(PlacementConstraint::Near {
                    target_ref,
                    target_pad,
                    gap_nm: gap,
                    side,
                });
                Ok(())
            }
            "beside" => {
                reject_unknown_kwargs(kw, &["gap", "dist", "dir", "side"], "beside", line)?;
                let target_ref = match pos.first() {
                    Some(Val::CompRef(r)) => r.clone(),
                    Some(Val::PadRefs(prs)) if !prs.is_empty() => prs[0].refdes.clone(),
                    _ => {
                        return Err(line_err(line, "beside(comp, gap=..., dir=...) requires component"))
                    }
                };
                let gap = mm_to_nm(
                    kw.get("gap")
                        .or_else(|| kw.get("dist"))
                        .or_else(|| pos.get(1))
                        .map(|v| v.as_num(line, "gap"))
                        .transpose()?
                        .unwrap_or(0.8),
                )?;
                let dir_s = kw
                    .get("dir")
                    .or_else(|| kw.get("side"))
                    .map(|v| v.as_str(line, "dir"))
                    .transpose()?
                    .unwrap_or("east");
                let dir = CardinalDir::parse(dir_s).ok_or_else(|| {
                    line_err3(line, "invalid dir '", dir_s, "'")
                })?;
                *constraint = Some(PlacementConstraint::Beside {
                    target_ref,
                    gap_nm: gap,
                    dir,
                });
                Ok(())
            }
            "align" => {
                reject_unknown_kwargs(kw, &["to"], "align", line)?;
                let axis = pos
                    .first()
                    .ok_or_else(|| line_err(line, "align(\"x\"|\"y\", to=comp)"))?
                    .as_str(line, "axis")?;
                let axis_x = match axis {
                    "x" => true,
                    "y" => false,
                    _ => {
                        return Err(line_err(line, "align axis must be \"x\" or \"y\""))
                    }
                };
                let target_ref = match kw.get("to") {
                    Some(Val::CompRef(r)) => r.clone(),
                    Some(Val::PadRefs(prs)) if !prs.is_empty() => prs[0].refdes.clone(),
                    _ => {
                        return Err(line_err(line, "align() requires to=<component>"))
                    }
                };
                let base = constraint
                    .clone()
                    .unwrap_or(PlacementConstraint::Fixed(comp.pos));
                *constraint = Some(PlacementConstraint::Align {
                    axis_x,
                    target_ref,
                    base: Box::new(base),
                });
                Ok(())
            }
            "clear_nc" => {
                reject_unknown_kwargs(kw, &[], "clear_nc", line)?;
                if !pos.is_empty() {
                    return Err(line_err(line, "clear_nc() takes no arguments"));
                }
                comp.nc_pads.clear();
                for p in &mut comp.pads {
                    if p.pin_type == PinType::Nc {
                        p.pin_type = PinType::Passive;
                    }
                }
                Ok(())
            }
            "part" => Err(line_err(
                line,
                "unknown component pipe operator 'part' — part() is a constructor, not a pipe: write R1 = part(\"basic:...\") | at(...)",
            )),
            "net_add" | "net_remove" => Err(CoreError::fmt(format_args!(
                "line {}: unknown component pipe operator '{}' — {}() is a top-level statement, not a pipe",
                line, op, op
            ))),
            other => Err(line_err3(line, "unknown component pipe operator '", other, "'")),
        }
    }

    #[inline(never)]
    fn apply_net_pipe(
        &mut self,
        net_name: &str,
        op: &str,
        pos: &[Val],
        kw: &KwArgs,
        line: usize,
    ) -> Result<(), CoreError> {
        let rules = self.state.rules.clone();
        let copper_oz = self
            .state
            .outline
            .as_ref()
            .map(|o| o.copper_oz)
            .unwrap_or(1);
        let mut safety_note: Option<String> = None;
        {
            let nets = Arc::make_mut(&mut self.state.nets);
            let net = nets
                .get_mut(net_name)
                .ok_or_else(|| line_err3(line, "unknown net '", net_name, "'"))?;
            match op {
                "class" => {
                    reject_unknown_kwargs(
                        kw,
                        &[
                            "width",
                            "w",
                            "clearance",
                            "clr",
                            "via_drill",
                            "via_dia",
                            "via_od",
                            "current",
                            "temp_rise",
                            "voltage",
                            "coated",
                        ],
                        "class",
                        line,
                    )?;
                    let explicit_w = kw
                        .get("width")
                        .or_else(|| kw.get("w"))
                        .map(|v| {
                            let w = mm_to_nm(v.as_num(line, "width")?)?;
                            if w <= 0 {
                                return Err(line_err(line, "width must be > 0"));
                            }
                            Ok(w)
                        })
                        .transpose()?;
                    let ipc_w = if let Some(v) = kw.get("current") {
                        let current_a = v.as_num(line, "current")?;
                        if !current_a.is_finite() || current_a < 0.0 {
                            return Err(line_err(line, "current must be >= 0"));
                        }
                        let temp_rise_c = kw
                            .get("temp_rise")
                            .map(|tr| tr.as_num(line, "temp_rise"))
                            .transpose()?
                            .unwrap_or(10.0);
                        let w = if current_a > 0.0 {
                            Some(ipc2152_width_nm(current_a, copper_oz, temp_rise_c)?)
                        } else {
                            None
                        };
                        let new_i_ma = (current_a * 1000.0).round() as i64;
                        net.class.current_ma = Some(net.class.current_ma.unwrap_or(0).max(new_i_ma));
                        w
                    } else {
                        if let Some(tr) = kw.get("temp_rise") {
                            let _ = tr.as_num(line, "temp_rise")?;
                        }
                        None
                    };
                    if let Some(iw) = ipc_w {
                        let base = explicit_w
                            .unwrap_or(0)
                            .max(net.class.width_nm.unwrap_or(0))
                            .max(rules.min_trace_nm);
                        net.class.width_nm = Some(iw.max(base));
                    } else if let Some(ew) = explicit_w {
                        if let Some(i_ma) = net.class.current_ma.filter(|&i| i > 0) {
                            let tr_opt = kw
                                .get("temp_rise")
                                .map(|tr| tr.as_num(line, "temp_rise"))
                                .transpose()?;
                            let ipc_floor = ipc2152_width_nm(
                                (i_ma as f64) / 1000.0,
                                copper_oz,
                                tr_opt.unwrap_or(10.0),
                            )?;
                            let eff_floor = if tr_opt.is_some() {
                                net.class.width_nm.map_or(ipc_floor, |pw| pw.max(ipc_floor))
                            } else {
                                net.class.width_nm.map_or(ipc_floor, |pw| pw.min(ipc_floor))
                            };
                            net.class.width_nm = Some(ew.max(eff_floor));
                        } else {
                            net.class.width_nm = Some(ew);
                        }
                    }

                    let explicit_c = kw
                        .get("clearance")
                        .or_else(|| kw.get("clr"))
                        .map(|v| {
                            let c = mm_to_nm(v.as_num(line, "clearance")?)?;
                            if c <= 0 {
                                return Err(line_err(line, "clearance must be > 0"));
                            }
                            Ok(c)
                        })
                        .transpose()?;
                    let ipc_c = if let Some(v) = kw.get("voltage") {
                        let voltage_v = v.as_num(line, "voltage")?;
                        if !voltage_v.is_finite() || voltage_v < 0.0 {
                            return Err(line_err(line, "voltage must be >= 0"));
                        }
                        let coated_arg = kw
                            .get("coated")
                            .map(|c| c.as_bool(line, "coated"))
                            .transpose()?;
                        let coated = coated_arg.unwrap_or(false);
                        let clr_nm = ipc2221_clearance_nm(voltage_v, coated)?;
                        let new_v_mv = (voltage_v * 1000.0).round() as i64;
                        let prev_v_mv = net.class.voltage_mv.unwrap_or(0);
                        let max_v_mv = prev_v_mv.max(new_v_mv);
                        let was_uncoated_hv =
                            prev_v_mv > 30_000 && net.class.voltage_coated_warn_v.is_none();
                        net.class.voltage_mv = Some(max_v_mv);
                        let eff_clr = if coated_arg == Some(false)
                            && net.class.voltage_coated_warn_v.is_some()
                        {
                            net.class.voltage_coated_warn_v = None;
                            clr_nm.max(ipc2221_clearance_nm((max_v_mv as f64) / 1000.0, false)?)
                        } else {
                            if new_v_mv >= prev_v_mv {
                                if voltage_v > 30.0 && coated && !was_uncoated_hv {
                                    let v_i32 = voltage_v.round() as i32;
                                    net.class.voltage_coated_warn_v = Some(v_i32);
                                    safety_note = Some(format!(
                                        "SAFETY: net '{}' uses IPC-2221 B4 coated clearance at {} V peak (requires permanent conformal coating, NOT standard soldermask)",
                                        net_name, v_i32
                                    ));
                                } else if !coated || voltage_v <= 30.0 {
                                    net.class.voltage_coated_warn_v = None;
                                }
                            }
                            clr_nm
                        };
                        Some(eff_clr)
                    } else {
                        if let Some(c) = kw.get("coated") {
                            let _ = c.as_bool(line, "coated")?;
                        }
                        None
                    };
                    if let Some(ic) = ipc_c {
                        let base = explicit_c
                            .unwrap_or(0)
                            .max(net.class.clearance_nm.unwrap_or(0))
                            .max(rules.min_clearance_nm);
                        net.class.clearance_nm = Some(ic.max(base));
                    } else if let Some(ec) = explicit_c {
                        if let Some(v_mv) = net.class.voltage_mv {
                            let coated = net.class.voltage_coated_warn_v.is_some();
                            let ipc_floor = ipc2221_clearance_nm((v_mv as f64) / 1000.0, coated)?;
                            net.class.clearance_nm = Some(ec.max(ipc_floor));
                        } else {
                            net.class.clearance_nm = Some(ec);
                        }
                    }

                    let new_via_drill = kw
                        .get("via_drill")
                        .map(|v| {
                            let vd = mm_to_nm(v.as_num(line, "via_drill")?)?;
                            if vd <= 0 {
                                return Err(line_err(line, "via_drill must be > 0"));
                            }
                            Ok(vd)
                        })
                        .transpose()?;
                    let new_via_od = kw
                        .get("via_dia")
                        .or_else(|| kw.get("via_od"))
                        .map(|v| {
                            let vo = mm_to_nm(v.as_num(line, "via_dia")?)?;
                            if vo <= 0 {
                                return Err(line_err(line, "via_dia must be > 0"));
                            }
                            Ok(vo)
                        })
                        .transpose()?;
                    let eff_drill = new_via_drill.or(net.class.via_drill_nm);
                    let eff_od = new_via_od.or(net.class.via_od_nm);
                    if let (Some(d), Some(o)) = (eff_drill, eff_od) {
                        if d >= o {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: via_drill ({}) must be < via_dia ({})",
                                line,
                                fmt_nm_mm(d, 3),
                                fmt_nm_mm(o, 3)
                            )));
                        }
                    }
                    if let Some(vd) = new_via_drill {
                        net.class.via_drill_nm = Some(vd);
                    }
                    if let Some(vo) = new_via_od {
                        net.class.via_od_nm = Some(vo);
                    }
                }
                "priority" => {
                    reject_unknown_kwargs(kw, &[], "priority", line)?;
                    let p = pos
                        .first()
                        .ok_or_else(|| line_err(line, "priority(n) requires int"))?
                        .as_int(line, "priority")?;
                    net.class.priority = i32::try_from(p).map_err(|_| {
                        CoreError::fmt(format_args!("line {}: priority {} out of i32 range", line, p))
                    })?;
                }
                "power_source" => {
                    reject_unknown_kwargs(kw, &[], "power_source", line)?;
                    net.power_source = pos
                        .first()
                        .map(|v| v.as_bool(line, "power_source"))
                        .transpose()?
                        .unwrap_or(true);
                }
                other => {
                    return Err(line_err3(line, "unknown net pipe operator '", other, "'"))
                }
            }
        }
        if let Some(note) = safety_note {
            self.outcome.notes.push(note);
        }
        self.trace_net(net_name);
        Ok(())
    }
}

#[inline(never)]
fn reject_unknown_kwargs(
    kw: &KwArgs,
    allowed: &[&str],
    fn_name: &str,
    line: usize,
) -> Result<(), CoreError> {
    for (k, _) in &kw.0 {
        if !allowed.contains(&k.as_str()) {
            return Err(CoreError::fmt(format_args!(
                "line {}: unknown keyword argument '{}' for {}() (allowed: {})",
                line,
                k,
                fn_name,
                if allowed.is_empty() {
                    "none".to_string()
                } else {
                    allowed.join(", ")
                }
            )));
        }
    }
    Ok(())
}

#[inline(never)]
fn parse_size_or_pair(val: &Val, line: usize, ctx: &str) -> Result<(i64, i64), CoreError> {
    match val {
        Val::Num(_) => {
            let s = mm_to_nm(val.as_num(line, ctx)?)?;
            Ok((s, s))
        }
        Val::Tuple(xs) if xs.len() == 2 => {
            let w = mm_to_nm(xs[0].as_num(line, ctx)?)?;
            let h = mm_to_nm(xs[1].as_num(line, ctx)?)?;
            Ok((w, h))
        }
        _ => Err(line_err2(line, "expected number or (w, h) tuple for ", ctx)),
    }
}

#[inline(never)]
fn parse_rect_mm(val: &Val, line: usize, ctx: &str) -> Result<RectNm, CoreError> {
    match val {
        Val::Tuple(xs) if xs.len() == 2 => {
            let w = mm_to_nm(xs[0].as_num(line, ctx)?)?;
            let h = mm_to_nm(xs[1].as_num(line, ctx)?)?;
            Ok(RectNm::from_center_size(Pt::new(0, 0), w.abs(), h.abs()))
        }
        Val::Tuple(xs) if xs.len() == 4 => {
            let x0 = mm_to_nm(xs[0].as_num(line, ctx)?)?;
            let y0 = mm_to_nm(xs[1].as_num(line, ctx)?)?;
            let x1 = mm_to_nm(xs[2].as_num(line, ctx)?)?;
            let y1 = mm_to_nm(xs[3].as_num(line, ctx)?)?;
            Ok(RectNm::new(x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)))
        }
        _ => Err(line_err2(line, "expected (w, h) or (min_x, min_y, max_x, max_y) tuple for ", ctx)),
    }
}

#[inline(never)]
fn parse_vec3_num(v: &Val, line: usize, ctx: &str) -> Result<(f64, f64, f64), CoreError> {
    let items = match v {
        Val::List(xs) | Val::Tuple(xs) if xs.len() == 3 => xs,
        _ => {
            return Err(line_err2(line, "expected 3-element [x, y, z] list or tuple for ", ctx));
        }
    };
    Ok((
        items[0].as_num(line, ctx)?,
        items[1].as_num(line, ctx)?,
        items[2].as_num(line, ctx)?,
    ))
}

#[inline(never)]
fn apply_common_comp_kwargs(
    comp: &mut Component,
    kw: &KwArgs,
    line: usize,
) -> Result<(), CoreError> {
    if let Some(v) = kw.get("value").or_else(|| kw.get("val")) {
        comp.value = v.as_str(line, "value")?.to_string();
    }
    if let Some(v) = kw.get("lcsc") {
        comp.lcsc = Some(v.as_str(line, "lcsc")?.to_string());
    }
    if let Some(v) = kw.get("mpn") {
        comp.mpn = Some(v.as_str(line, "mpn")?.to_string());
    }
    if let Some(v) = kw.get("dnp") {
        comp.dnp = v.as_bool(line, "dnp")?;
    }
    if let Some(v) = kw.get("model3d") {
        let path = v.as_str(line, "model3d")?;
        validate_model3d_path(path).map_err(|e| line_err(line, &e.msg))?;
        comp.model3d = Some(Model3dRef {
            path: path.to_string(),
            offset_nm: (0, 0, 0),
            rot_mdeg: (0, 0, 0),
        });
    }
    Ok(())
}

#[inline(never)]
fn parse_teardrop_cfg(
    pos: &[Val],
    kw: &KwArgs,
    line: usize,
) -> Result<Option<TeardropConfig>, CoreError> {
    reject_unknown_kwargs(kw, &["length", "width", "max_len"], "teardrops", line)?;
    if let Some(first) = pos.first() {
        let enabled = first.as_bool(line, "teardrops")?;
        if !enabled {
            return Ok(None);
        }
    }
    let length = kw
        .get("length")
        .map(|v| v.as_num(line, "length"))
        .transpose()?
        .unwrap_or(0.5);
    let width = kw
        .get("width")
        .map(|v| v.as_num(line, "width"))
        .transpose()?
        .unwrap_or(0.9);
    let max_len_mm = kw
        .get("max_len")
        .map(|v| v.as_num(line, "max_len"))
        .transpose()?
        .unwrap_or(1.0);
    if !(0.1..=2.0).contains(&length) {
        return Err(line_err(line, "teardrops length ratio must be in 0.1..=2.0"));
    }
    if !(0.3..=1.5).contains(&width) {
        return Err(line_err(line, "teardrops width ratio must be in 0.3..=1.5"));
    }
    let max_len_nm = mm_to_nm(max_len_mm)?;
    if !(100_000..=5_000_000).contains(&max_len_nm) {
        return Err(line_err(line, "teardrops max_len must be in 0.1..=5.0 mm"));
    }
    Ok(Some(TeardropConfig {
        length_ratio_pct: (length * 100.0).round() as u16,
        width_ratio_pct: (width * 100.0).round() as u16,
        max_len_nm,
    }))
}

fn rename_constraint_refs(c: &mut PlacementConstraint, old_ref: &str, new_ref: &str) {
    match c {
        PlacementConstraint::Near { target_ref, .. }
        | PlacementConstraint::Beside { target_ref, .. } => {
            if target_ref == old_ref {
                *target_ref = new_ref.to_string();
            }
        }
        PlacementConstraint::Align {
            target_ref, base, ..
        } => {
            if target_ref == old_ref {
                *target_ref = new_ref.to_string();
            }
            rename_constraint_refs(base, old_ref, new_ref);
        }
        PlacementConstraint::Fixed(_)
        | PlacementConstraint::Center
        | PlacementConstraint::Edge { .. } => {}
    }
}

fn rename_scalar_refs(sv: &mut ScalarValue, old_ref: &str, new_ref: &str) {
    match sv {
        ScalarValue::CompRef(r) => {
            if r == old_ref {
                *r = new_ref.to_string();
            }
        }
        ScalarValue::PadRefs(ps) => {
            for p in ps {
                if p.refdes == old_ref {
                    p.refdes = new_ref.to_string();
                }
            }
        }
        ScalarValue::Tuple(xs) | ScalarValue::List(xs) => {
            for x in xs {
                rename_scalar_refs(x, old_ref, new_ref);
            }
        }
        _ => {}
    }
}

fn rename_val_refs(v: &mut Val, old_ref: &str, new_ref: &str) {
    match v {
        Val::CompRef(r) => {
            if r == old_ref {
                *r = new_ref.to_string();
            }
        }
        Val::PadRefs(ps) => {
            for p in ps {
                if p.refdes == old_ref {
                    p.refdes = new_ref.to_string();
                }
            }
        }
        Val::Tuple(xs) | Val::List(xs) => {
            for x in xs {
                rename_val_refs(x, old_ref, new_ref);
            }
        }
        _ => {}
    }
}

/// Prune references to a removed component from a `ScalarValue`.
/// Returns `true` if the entire scalar binding should be removed.
fn prune_scalar_comp(sv: &mut ScalarValue, refdes: &str) -> bool {
    match sv {
        ScalarValue::CompRef(r) => r == refdes,
        ScalarValue::PadRefs(ps) => {
            ps.retain(|p| p.refdes != refdes);
            ps.is_empty()
        }
        ScalarValue::List(xs) => {
            xs.retain_mut(|x| !prune_scalar_comp(x, refdes));
            false
        }
        ScalarValue::Tuple(xs) => xs.iter_mut().any(|x| prune_scalar_comp(x, refdes)),
        _ => false,
    }
}

#[inline(never)]
fn parse_stackup_kind(s: &str, line: usize) -> Result<StackupKind, CoreError> {
    match s {
        "2l" | "2L" | "standard_2l" => Ok(StackupKind::Standard2L),
        "7628" | "JLC04161H-7628" | "jlc04161h-7628" => Ok(StackupKind::Jlc04161h7628),
        "3313" | "JLC04161H-3313" | "jlc04161h-3313" => Ok(StackupKind::Jlc04161h3313),
        "6l_3313" | "JLC06161H-3313" | "jlc06161h-3313" => Ok(StackupKind::Jlc06161h3313),
        "6l_2116" | "JLC06161H-2116" | "jlc06161h-2116" => Ok(StackupKind::Jlc06161h2116),
        "8l_3313" | "JLC08161H-3313" | "jlc08161h-3313" => Ok(StackupKind::Jlc08161h3313),
        other => Err(line_err3(line, "unknown stackup '", other, "' (expected 2l|7628|3313|6l_3313|6l_2116|8l_3313)")),
    }
}

#[inline(never)]
fn state_has_layer_at_or_above(state: &BoardState, new_layer_count: u8) -> bool {
    let max_idx = new_layer_count as usize;
    let out_mask = !(u8::MAX >> (8 - new_layer_count.clamp(2, 8)));
    state.tracks.iter().any(|t| t.layer.idx() >= max_idx)
        || state.plane_intents.iter().any(|p| p.layer.idx() >= max_idx)
        || state.pours.iter().any(|p| p.layer.idx() >= max_idx)
        || state.teardrops.iter().any(|t| t.layer.idx() >= max_idx)
        || state.keepouts.iter().any(|k| match k.layers {
            KeepoutLayers::Top | KeepoutLayers::Bottom | KeepoutLayers::Both => false,
            KeepoutLayers::In1 => Layer::In1.idx() >= max_idx,
            KeepoutLayers::In2 => Layer::In2.idx() >= max_idx,
            KeepoutLayers::In3 => Layer::In3.idx() >= max_idx,
            KeepoutLayers::In4 => Layer::In4.idx() >= max_idx,
            KeepoutLayers::In5 => Layer::In5.idx() >= max_idx,
            KeepoutLayers::In6 => Layer::In6.idx() >= max_idx,
            KeepoutLayers::Mask(m) => (m & out_mask) != 0,
        })
        || state
            .vias
            .iter()
            .any(|v| v.start_layer.idx() >= max_idx || v.end_layer.idx() >= max_idx)
}

#[inline(never)]
fn resolve_board_stackup_and_rules(
    kw: &KwArgs,
    line: usize,
) -> Result<(&str, u8, StackupKind), CoreError> {
    let rules_kw = kw
        .get("rules")
        .map(|v| v.as_str(line, "rules"))
        .transpose()?;
    let layers_kw = kw
        .get("layers")
        .map(|v| v.as_int(line, "layers"))
        .transpose()?;
    if let Some(l) = layers_kw {
        if !matches!(l, 2 | 4 | 6 | 8) {
            return Err(CoreError::fmt(format_args!(
                "line {}: board layers must be 2, 4, 6, or 8 (got {})",
                line, l
            )));
        }
    }
    let rules_lc: Option<u8> = match rules_kw {
        Some("jlcpcb_4l") | Some("jlcpcb_4l_3313") => Some(4),
        Some("jlcpcb_6l") | Some("jlcpcb_6l_3313") | Some("jlcpcb_6l_2116") => Some(6),
        Some("jlcpcb_8l") | Some("jlcpcb_8l_3313") => Some(8),
        _ => None,
    };
    let target_lc = layers_kw.map(|l| l as u8).or(rules_lc);
    let stackup_kw = kw
        .get("stackup")
        .map(|v| {
            let s = v.as_str(line, "stackup")?;
            // Resolve prepreg glass-weave shorthands ("3313", "2116") for explicit 6L/8L boards
            let resolved = match (s.to_ascii_lowercase().as_str(), target_lc) {
                ("3313", Some(6)) => "6l_3313",
                ("2116", Some(6)) => "6l_2116",
                ("3313", Some(8)) => "8l_3313",
                _ => s,
            };
            parse_stackup_kind(resolved, line)
        })
        .transpose()?;
    let stackup_lc: Option<u8> = stackup_kw.map(|sk| sk.layer_count());

    if let (Some(rlc), Some(slc)) = (rules_lc, stackup_lc) {
        if rlc != slc {
            return Err(CoreError::fmt(format_args!(
                "line {}: {}-layer rules conflict with {}-layer stackup (omit stackup= or use \"6l_3313\"|\"6l_2116\" for 6L, \"8l_3313\" for 8L)",
                line, rlc, slc
            )));
        }
    }
    let layer_count: u8 = if let Some(l) = layers_kw {
        let lu = l as u8;
        if let Some(rlc) = rules_lc {
            if lu != rlc {
                return Err(CoreError::fmt(format_args!(
                    "line {}: layers={} conflicts with {}-layer rules",
                    line, lu, rlc
                )));
            }
        }
        if let Some(slc) = stackup_lc {
            if lu != slc {
                return Err(CoreError::fmt(format_args!(
                    "line {}: layers={} conflicts with {}-layer stackup",
                    line, lu, slc
                )));
            }
        }
        lu
    } else {
        stackup_lc.or(rules_lc).unwrap_or(2)
    };

    let stackup = if let Some(sk) = stackup_kw {
        sk
    } else {
        match layer_count {
            8 => StackupKind::Jlc08161h3313,
            6 => {
                if rules_kw == Some("jlcpcb_6l_2116") {
                    StackupKind::Jlc06161h2116
                } else {
                    StackupKind::Jlc06161h3313
                }
            }
            4 => {
                if rules_kw == Some("jlcpcb_4l_3313") {
                    StackupKind::Jlc04161h3313
                } else {
                    StackupKind::Jlc04161h7628
                }
            }
            _ => StackupKind::Standard2L,
        }
    };

    let rules_name = if let Some(r) = rules_kw {
        r
    } else {
        match layer_count {
            8 => "jlcpcb_8l",
            6 => {
                if stackup == StackupKind::Jlc06161h2116 {
                    "jlcpcb_6l_2116"
                } else {
                    "jlcpcb_6l"
                }
            }
            4 => {
                if stackup == StackupKind::Jlc04161h3313 {
                    "jlcpcb_4l_3313"
                } else {
                    "jlcpcb_4l"
                }
            }
            _ => "jlcpcb_2l",
        }
    };

    Ok((rules_name, layer_count, stackup))
}

#[inline(never)]
fn parse_board_layer(s: &str, layer_count: u8, line: usize) -> Result<Layer, CoreError> {
    let Some(layer) = Layer::from_str_name(s) else {
        return Err(line_err3(line, "unknown layer '", s, "' (expected top|in1..in6|bottom)"));
    };
    if layer.idx() >= layer_count as usize {
        let req = match layer {
            Layer::In1 | Layer::In2 => 4,
            Layer::In3 | Layer::In4 => 6,
            Layer::In5 | Layer::In6 => 8,
            Layer::Top | Layer::Bottom => 2,
        };
        return Err(CoreError::fmt(format_args!(
            "line {}: layer '{}' requires at least a {}-layer board (current board is {}-layer)",
            line, s, req, layer_count
        )));
    }
    Ok(layer)
}

#[inline(never)]
fn parse_outer_layer(s: &str, line: usize, ctx_name: &str) -> Result<Layer, CoreError> {
    match Layer::from_str_name(s) {
        Some(Layer::Top) => Ok(Layer::Top),
        Some(Layer::Bottom) => Ok(Layer::Bottom),
        Some(_) => Err(CoreError::fmt(format_args!(
            "line {}: {}() only allows outer layers \"top\" or \"bottom\" (got '{}')",
            line, ctx_name, s
        ))),
        None => Err(CoreError::fmt(format_args!(
            "line {}: unknown layer '{}' for {}() (expected \"top\" or \"bottom\")",
            line, s, ctx_name
        ))),
    }
}

#[inline(never)]
fn parse_keepout_layers(
    val: Option<&Val>,
    layer_count: u8,
    line: usize,
) -> Result<KeepoutLayers, CoreError> {
    let Some(v) = val else {
        return Ok(KeepoutLayers::Both);
    };
    match v {
        Val::Str(s) => {
            if s == "both" || s == "all" {
                return Ok(KeepoutLayers::Both);
            }
            let l = parse_board_layer(s, layer_count, line)?;
            Ok(match l {
                Layer::Top => KeepoutLayers::Top,
                Layer::In1 => KeepoutLayers::In1,
                Layer::In2 => KeepoutLayers::In2,
                Layer::In3 => KeepoutLayers::In3,
                Layer::In4 => KeepoutLayers::In4,
                Layer::In5 => KeepoutLayers::In5,
                Layer::In6 => KeepoutLayers::In6,
                Layer::Bottom => KeepoutLayers::Bottom,
            })
        }
        Val::List(xs) => {
            if xs.is_empty() {
                return Err(line_err(line, "keepout layers list cannot be empty"));
            }
            let mut mask = 0u8;
            for item in xs {
                let s = item.as_str(line, "keepout layers item")?;
                let l = parse_board_layer(s, layer_count, line)?;
                mask |= 1u8 << l.idx();
            }
            let all_mask = u8::MAX >> (8 - layer_count.clamp(2, 8));
            if mask == all_mask {
                Ok(KeepoutLayers::Both)
            } else if mask.count_ones() == 1 {
                Ok(match Layer::from_idx(mask.trailing_zeros() as usize) {
                    Some(Layer::Top) => KeepoutLayers::Top,
                    Some(Layer::Bottom) => KeepoutLayers::Bottom,
                    Some(Layer::In1) => KeepoutLayers::In1,
                    Some(Layer::In2) => KeepoutLayers::In2,
                    Some(Layer::In3) => KeepoutLayers::In3,
                    Some(Layer::In4) => KeepoutLayers::In4,
                    Some(Layer::In5) => KeepoutLayers::In5,
                    Some(Layer::In6) => KeepoutLayers::In6,
                    None => KeepoutLayers::Mask(mask),
                })
            } else {
                Ok(KeepoutLayers::Mask(mask))
            }
        }
        _ => Err(line_err(
            line,
            "keepout layers must be a layer string or list of layer strings",
        )),
    }
}

#[inline(never)]
fn resolve_via_span_and_kind(
    span: Option<(Layer, Layer)>,
    explicit_kind: Option<ViaKind>,
    layer_count: u8,
    line: usize,
) -> Result<(Layer, Layer, ViaKind), CoreError> {
    let (s0, s1) = span.unwrap_or((Layer::Top, Layer::Bottom));
    let is_full_thru = matches!(
        (s0, s1),
        (Layer::Top, Layer::Bottom) | (Layer::Bottom, Layer::Top)
    );
    let kind = match explicit_kind {
        Some(ViaKind::Through) => {
            if span.is_some() && !is_full_thru {
                return Err(line_err(
                    line,
                    "via kind=\"through\" conflicts with partial layer span",
                ));
            }
            ViaKind::Through
        }
        Some(ViaKind::Blind) => {
            if !(s0.is_outer() ^ s1.is_outer()) {
                return Err(line_err(
                    line,
                    "blind via span must connect one outer layer to one inner layer",
                ));
            }
            ViaKind::Blind
        }
        Some(ViaKind::Buried) => {
            if s0.is_outer() || s1.is_outer() {
                return Err(line_err(
                    line,
                    "buried via span must connect two inner layers",
                ));
            }
            ViaKind::Buried
        }
        Some(ViaKind::Micro) => {
            if span.is_none() || (layer_count > 2 && is_full_thru) {
                return Err(line_err(
                    line,
                    "microvia requires explicit partial span=(layer_a, layer_b)",
                ));
            }
            ViaKind::Micro
        }
        None => {
            if span.is_none() || is_full_thru {
                ViaKind::Through
            } else if s0.is_outer() || s1.is_outer() {
                ViaKind::Blind
            } else {
                ViaKind::Buried
            }
        }
    };
    Ok((s0, s1, kind))
}

#[inline(never)]
fn validate_use_id(id: &str) -> bool {
    if id.is_empty() || id.len() > 256 {
        return false;
    }
    id.split('/').all(|seg| {
        !seg.is_empty()
            && seg
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
    })
}

#[inline(never)]
fn validate_import_path(path: &str) -> Result<(), &'static str> {
    if path.trim().is_empty() || path.len() > 512 {
        return Err("path must be non-empty and <= 512 bytes");
    }
    if path.contains('\0') || path.chars().any(|c| (c as u32) < 0x20) {
        return Err("path contains forbidden control or NUL characters");
    }
    if path.starts_with('/') || path.starts_with('\\') {
        return Err("absolute paths are forbidden");
    }
    if path.contains(':') {
        return Err("drive prefixes and colons are forbidden");
    }
    Ok(())
}

#[inline(never)]
fn val_to_json(v: &Val, depth: usize, line: usize) -> Result<Json, CoreError> {
    if depth > 16 {
        return Err(line_err(line, "plugin parameter nesting depth exceeded"));
    }
    match v {
        Val::Unit => Ok(Json::Null),
        Val::Bool(b) => Ok(Json::Bool(*b)),
        Val::Num(n) if n.is_finite() => {
            if (*n - n.round()).abs() < 1e-9 && n.abs() < 9e15 {
                Ok(Json::Int(n.round() as i64))
            } else {
                Ok(Json::Num(*n))
            }
        }
        Val::Str(s) => Ok(Json::Str(s.clone())),
        Val::CompRef(r) => Ok(Json::Str(r.clone())),
        Val::NetRef(n) => Ok(Json::Str(n.clone())),
        Val::Tuple(xs) | Val::List(xs) => {
            let mut out = Vec::with_capacity(xs.len());
            for x in xs {
                out.push(val_to_json(x, depth + 1, line)?);
            }
            Ok(Json::Arr(out))
        }
        _ => Err(line_err(
            line,
            "value cannot be serialized as a plugin JSON parameter",
        )),
    }
}

#[inline(never)]
fn kwargs_to_json(kw: &KwArgs, skip: &[&str], line: usize) -> Result<Json, CoreError> {
    let mut map = BTreeMap::new();
    for (k, v) in &kw.0 {
        if skip.contains(&k.as_str()) {
            continue;
        }
        map.insert(k.clone(), val_to_json(v, 0, line)?);
    }
    Ok(Json::Obj(map))
}

#[inline(never)]
fn format_available_pads(comp: &Component) -> String {
    const MAX_ALIASES: usize = 12;
    const MAX_PADS: usize = 16;
    let mut out = String::new();
    let has_aliases = !comp.pin_aliases.is_empty();
    let mut pad_ids: Vec<&str> = Vec::new();
    let mut more_pads = false;
    for p in &comp.pads {
        let id = p.id.as_str();
        if pad_ids.contains(&id) {
            continue;
        }
        if pad_ids.len() < MAX_PADS {
            pad_ids.push(id);
        } else {
            more_pads = true;
            break;
        }
    }
    if !has_aliases && pad_ids.is_empty() {
        return out;
    }
    out.push_str(" (");
    if has_aliases {
        out.push_str("aliases: ");
        for (i, k) in comp.pin_aliases.keys().take(MAX_ALIASES).enumerate() {
            if i > 0 {
                out.push_str(", ");
            }
            out.push_str(k);
        }
        if comp.pin_aliases.len() > MAX_ALIASES {
            out.push_str(", ...");
        }
        if !pad_ids.is_empty() {
            out.push_str("; ");
        }
    }
    if !pad_ids.is_empty() {
        out.push_str("pads: ");
        for (i, id) in pad_ids.iter().enumerate() {
            if i > 0 {
                out.push_str(", ");
            }
            out.push_str(id);
        }
        if more_pads {
            out.push_str(", ...");
        }
    }
    out.push(')');
    out
}

#[inline(never)]
fn resolve_comp_single_pad(
    refdes: &str,
    comps: &BTreeMap<String, Component>,
    line: usize,
) -> Result<PadRef, CoreError> {
    let comp = comps
        .get(refdes)
        .ok_or_else(|| line_err3(line, "unknown component '", refdes, "'"))?;
    let mut first_copper: Option<&str> = None;
    let mut copper_count = 0usize;
    for p in &comp.pads {
        if p.has_copper() {
            if first_copper.is_none() {
                first_copper = Some(p.id.as_str());
            }
            copper_count += 1;
            if copper_count > 1 {
                break;
            }
        }
    }
    match (copper_count, first_copper) {
        (1, Some(pid)) => Ok(PadRef::new(refdes.to_string(), pid.to_string())),
        (0, _) => Err(line_err3(line, "component '", refdes, "' has no electrical copper pads")),
        (_, Some(first_pid)) => {
            let sample = comp
                .pin_aliases
                .keys()
                .next()
                .map(|s| s.as_str())
                .unwrap_or(first_pid);
            Err(CoreError::fmt(format_args!(
                "line {}: component '{}' has multiple pads; specify a pad reference like {}.{}{}",
                line,
                refdes,
                refdes,
                sample,
                format_available_pads(comp)
            )))
        }
        _ => unreachable!(),
    }
}

#[inline(never)]
fn flatten_pad_list(
    val: &Val,
    comps: &BTreeMap<String, Component>,
    line: usize,
) -> Result<Vec<PadRef>, CoreError> {
    let mut out = Vec::new();
    match val {
        Val::List(xs) => {
            for x in xs {
                match x {
                    Val::PadRefs(prs) => {
                        for p in prs {
                            if !out.contains(p) {
                                out.push(p.clone());
                            }
                        }
                    }
                    Val::CompRef(refdes) => {
                        let p = resolve_comp_single_pad(refdes, comps, line)?;
                        if !out.contains(&p) {
                            out.push(p);
                        }
                    }
                    Val::List(_) => {
                        for p in flatten_pad_list(x, comps, line)? {
                            if !out.contains(&p) {
                                out.push(p);
                            }
                        }
                    }
                    _ => {
                        return Err(line_err(line, "net pad list items must be pad references (e.g. U1.VDD)"))
                    }
                }
            }
        }
        Val::PadRefs(prs) => out.extend(prs.iter().cloned()),
        Val::CompRef(refdes) => out.push(resolve_comp_single_pad(refdes, comps, line)?),
        _ => {
            return Err(line_err(line, "expected list of pad references"))
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tracera_core::NoopHooks;

    #[test]
    fn test_eval_sensor_breakout_reference_board() {
        let src = include_str!("../../../examples/sensor_breakout.trc");
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        let out = eval_script(&mut state, src, &mut hooks).expect("sensor_breakout eval must succeed");
        assert!(state.outline.is_some());
        assert_eq!(state.nets.len(), 4);
        // U1.GND must expand to both pad "1" and pad "epad"!
        let gnd = &state.nets["GND"];
        assert!(gnd.pads.iter().any(|p| p.refdes == "U1" && p.pad_id == "1"));
        assert!(gnd.pads.iter().any(|p| p.refdes == "U1" && p.pad_id == "epad"));
        // 5 parts + 2 mounting holes = 7 components total
        assert_eq!(state.components.len(), 7);
        assert!(out.moved.is_empty(), "reference board should have zero initial courtyard overlaps: {:?}", out.moved);
    }

    #[test]
    fn test_eval_usbc_uart_bridge_reference_board() {
        let src = include_str!("../../../examples/usbc_uart_bridge.trc");
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(&mut state, src, &mut hooks).expect("usbc_uart_bridge eval must succeed");
        assert_eq!(state.nets.len(), 10);
        // J1.DP must expand to A6 + B6, plus U1["UD+"] = 3 pads
        assert_eq!(state.nets["USB_DP"].pads.len(), 3);
        assert_eq!(state.nets["USB_DN"].pads.len(), 3);
        // J1 (usb_c) on west edge must auto-rotate to 270 deg CCW
        assert_eq!(state.components["J1"].rot_mdeg, 270_000);
        assert_eq!(state.components["J1"].pos.x, 0);
    }

    #[test]
    fn test_guardrail_cycle_and_recursion() {
        let mut s = BoardState::new();
        let mut hooks = NoopHooks;
        let err = eval_script(
            &mut s,
            "board(20, 20)\nR1 = res(\"0603\", \"1k\") | at(5, 5)\nR2 = res(\"0603\", \"1k\") | beside(R1)\nR1 | beside(R2)\n",
            &mut hooks,
        )
        .unwrap_err();
        assert!(err.msg.contains("circular"), "got: {}", err.msg);

        let mut s2 = BoardState::new();
        let err2 = eval_script(&mut s2, "def f(x) = f(x + 1)\na = f(0)\n", &mut hooks).unwrap_err();
        assert!(err2.msg.contains("recursion"), "got: {}", err2.msg);
    }

    #[test]
    fn test_all_six_trc_boards_eval_cleanly() {
        let scripts = [
            ("sensor_breakout", include_str!("../../../examples/sensor_breakout.trc")),
            ("usbc_uart_bridge", include_str!("../../../examples/usbc_uart_bridge.trc")),
            ("ex01", include_str!("../../../exercises/ex01_blinky_indicator.trc")),
            ("ex02", include_str!("../../../exercises/ex02_usbc_ldo_psu.trc")),
            ("ex03", include_str!("../../../exercises/ex03_qwiic_i2c_eeprom.trc")),
            ("ex04", include_str!("../../../exercises/ex04_qfn24_mcu_mini.trc")),
        ];
        let mut hooks = NoopHooks;
        for (name, src) in scripts {
            let mut state = BoardState::new();
            eval_script(&mut state, src, &mut hooks)
                .unwrap_or_else(|e| panic!("{} failed: {}", name, e));
            assert!(state.placement_dirty.is_empty(), "{} left placement_dirty", name);
            // Auto-refdes must be populated for non-mech components and skip MountType::Mech
            for comp in state.components.values() {
                let has_label = state
                    .labels
                    .iter()
                    .any(|l| l.auto_refdes.as_deref() == Some(comp.refdes.as_str()));
                if comp.mount_type == tracera_core::MountType::Mech {
                    assert!(!has_label, "{}: mech part {} must not get auto_refdes", name, comp.refdes);
                } else {
                    assert!(has_label, "{}: part {} missing auto_refdes", name, comp.refdes);
                }
            }
        }
    }

    #[test]
    fn test_turn2_def_persistence_and_lexical_scoping() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        // Turn 1: define helper macros and a global scalar
        eval_script(
            &mut state,
            r#"
board(30, 20)
g = 10
def add_g(x, bonus=1) = x + g + bonus
def make_r(x, y, val="10k") = res("0603", val) | at(x, y)
def bad_dyn(x) = x + secret
def call_bad(secret) = bad_dyn(1)
"#,
            &mut hooks,
        )
        .unwrap();
        assert!(state.def_sources.contains_key("add_g"));
        assert!(state.def_sources.contains_key("make_r"));

        // Turn 2: call persisted defs
        eval_script(
            &mut state,
            r#"
R1 = make_r(8, 10)
R2 = make_r(16, 10, val="4.7k")
ans = add_g(5)
ans2 = add_g(5, bonus=2)
"#,
            &mut hooks,
        )
        .unwrap();
        assert_eq!(state.components["R1"].value, "10k");
        assert_eq!(state.components["R2"].value, "4.7k");
        assert_eq!(state.scalars.get("ans"), Some(&ScalarValue::Num(16.0)));
        assert_eq!(state.scalars.get("ans2"), Some(&ScalarValue::Num(17.0)));

        // Lexical scoping: callee MUST NOT capture caller parameter `secret`
        let err = eval_script(&mut state, "z = call_bad(99)\n", &mut hooks).unwrap_err();
        assert!(
            err.msg.contains("undefined identifier 'secret'"),
            "expected lexical scoping error, got: {}",
            err.msg
        );

        // Strict arg validation on user defs: unknown kwarg & extra positional rejected
        let err_kw = eval_script(&mut state, "a = add_g(1, bogus=2)\n", &mut hooks).unwrap_err();
        assert!(err_kw.msg.contains("unknown keyword argument"), "got: {}", err_kw.msg);
        let err_pos = eval_script(&mut state, "a = add_g(1, 2, 3)\n", &mut hooks).unwrap_err();
        assert!(err_pos.msg.contains("at most 2 positional"), "got: {}", err_pos.msg);
    }

    #[test]
    fn test_compref_and_padrefs_list_persistence_across_turns() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(30, 20)
D1 = led("0603", "red") | at(8, 10)
D2 = led("0603", "green") | at(16, 10)
LEDs = [D1, D2]
pwr = [D1.A, D2.A]
"#,
            &mut hooks,
        )
        .unwrap();
        // Ensure Turn-1 lists did NOT silently degrade to []
        assert_eq!(
            state.scalars.get("LEDs"),
            Some(&ScalarValue::List(vec![
                ScalarValue::CompRef("D1".into()),
                ScalarValue::CompRef("D2".into()),
            ]))
        );
        // Turn 2: consume persisted CompRef list and PadRefs list
        eval_script(
            &mut state,
            r#"
net("GND", [d.K for d in LEDs])
net("ANODES", pwr)
"#,
            &mut hooks,
        )
        .unwrap();
        assert_eq!(state.nets["GND"].pads.len(), 2);
        assert_eq!(state.nets["ANODES"].pads.len(), 2);
    }

    #[test]
    fn test_turn1_and_turn2_ref_rename_and_str_list_comp() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(40, 20)
x = res("0603", "1k") | ref("R10") | at(6, 10)
R2 = res("0603", "1k") | beside(x, gap=1.0, dir="east")
LEDs = [led("0603", "red") | ref("D" + str(i)) | at(6 + i * 5, 15) for i in range(4)]
net("SIG", [x.1, R2.1])
s_float = str(1.5)
s_bool = str(true)
"#,
            &mut hooks,
        )
        .unwrap();
        assert!(state.components.contains_key("R10"));
        assert!(!state.components.contains_key("x"));
        assert_eq!(state.scalars.get("x"), Some(&ScalarValue::CompRef("R10".into())));
        assert_eq!(state.scalars.get("s_float"), Some(&ScalarValue::Str("1.5".into())));
        assert_eq!(state.scalars.get("s_bool"), Some(&ScalarValue::Str("true".into())));
        for i in 0..4 {
            assert!(state.components.contains_key(&format!("D{}", i)));
        }
        assert!(state.nets["SIG"].pads.iter().any(|p| p.refdes == "R10" && p.pad_id == "1"));

        // Turn 2: rename R10 -> R20 and verify components, DAG, nets, labels, scalars update
        eval_script(&mut state, "R10 | ref(\"R20\")\n", &mut hooks).unwrap();
        assert!(!state.components.contains_key("R10"));
        assert!(state.components.contains_key("R20"));
        assert_eq!(state.scalars.get("x"), Some(&ScalarValue::CompRef("R20".into())));
        assert!(state.nets["SIG"].pads.iter().any(|p| p.refdes == "R20"));
        assert!(!state.nets["SIG"].pads.iter().any(|p| p.refdes == "R10"));
        match state.placement_dag.get("R2") {
            Some(PlacementConstraint::Beside { target_ref, .. }) => assert_eq!(target_ref, "R20"),
            other => panic!("expected updated Beside target_ref, got {:?}", other),
        }
        // Renaming onto an already existing refdes must fail
        let dup_err = eval_script(&mut state, "R20 | ref(\"R2\")\n", &mut hooks).unwrap_err();
        assert!(dup_err.msg.contains("already exists"), "got: {}", dup_err.msg);
    }

    #[test]
    fn test_dfn_6_and_10_two_sided_dsl() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(30, 20)
U1 = dfn(6, pitch=0.5, body=(2.0, 2.0), epad=(1.0, 1.4), value="HALL", lcsc="C99999") | at(8, 10)
U2 = dfn(10, pitch=0.5, body=3.0, epad=1.5) | at(20, 10)
"#,
            &mut hooks,
        )
        .unwrap();
        let u1 = &state.components["U1"];
        assert_eq!(u1.footprint_name, "DFN-6");
        assert_eq!(u1.pads.len(), 7); // 6 + epad
        assert_eq!(u1.value, "HALL");
        assert_eq!(u1.lcsc.as_deref(), Some("C99999"));
        assert!(u1.pads[0].pos.x < 0 && u1.pads[3].pos.x > 0);

        let u2 = &state.components["U2"];
        assert_eq!(u2.footprint_name, "DFN-10");
        assert_eq!(u2.pads.len(), 11); // 10 + epad
        assert!(u2.pads[..5].iter().all(|p| p.pos.x < 0));
        assert!(u2.pads[5..10].iter().all(|p| p.pos.x > 0));
    }

    #[test]
    fn test_ipc2152_ipc2221_class_and_builtins() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        let out = eval_script(
            &mut state,
            r#"
board(30, 20)
R1 = res("0805", "10k") | at(8, 10)
R2 = res("0805", "10k") | at(20, 10)
net("PWR_48V", [R1.1, R2.1]) | class(current=2.0, voltage=48)
net("COAT_48V", [R1.2, R2.2]) | class(voltage=48, coated=true)
w2a = ipc_width(2.0)
c48 = ipc_clearance(48)
c48_coat = ipc_clearance(48, coated=true)
"#,
            &mut hooks,
        )
        .unwrap();

        let pwr = &state.nets["PWR_48V"];
        assert_eq!(pwr.class.width_nm, Some(650_000));
        assert_eq!(pwr.class.clearance_nm, Some(600_000));
        assert_eq!(pwr.class.voltage_coated_warn_v, None);

        let coat = &state.nets["COAT_48V"];
        // IPC-2221 B4 at 48V is 0.13 mm, composed via .max() with rules.min_clearance_nm (0.15 mm)
        assert_eq!(coat.class.clearance_nm, Some(150_000));
        assert_eq!(coat.class.voltage_coated_warn_v, Some(48));
        assert!(
            out.notes.iter().any(|n| n.contains("SAFETY") && n.contains("COAT_48V")),
            "expected coated HV safety note, got: {:?}",
            out.notes
        );

        assert_eq!(state.scalars.get("w2a"), Some(&ScalarValue::Num(0.65)));
        assert_eq!(state.scalars.get("c48"), Some(&ScalarValue::Num(0.60)));
        assert_eq!(state.scalars.get("c48_coat"), Some(&ScalarValue::Num(0.13)));
    }

    #[test]
    fn test_teardrops_board_pipe_and_standalone() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            "board(25, 20) | teardrops(length=0.6, width=0.85, max_len=1.2)\n",
            &mut hooks,
        )
        .unwrap();
        assert_eq!(
            state.teardrops_cfg,
            Some(TeardropConfig {
                length_ratio_pct: 60,
                width_ratio_pct: 85,
                max_len_nm: 1_200_000,
            })
        );
        eval_script(&mut state, "teardrops(false)\n", &mut hooks).unwrap();
        assert_eq!(state.teardrops_cfg, None);
        eval_script(&mut state, "teardrops()\n", &mut hooks).unwrap();
        assert_eq!(state.teardrops_cfg, Some(TeardropConfig::default()));
    }

    #[test]
    fn test_multi_pour_same_layer_hard_error_and_unknown_kwargs() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(25, 20)
pour("GND", layer="bottom", clearance=0.25)
pour("GND", layer="bottom", clearance=0.30)
pour("3V3", layer="top", clearance=0.25)
"#,
            &mut hooks,
        )
        .unwrap();
        assert_eq!(state.plane_intents.len(), 2);
        assert_eq!(state.plane_intents[0].clearance_nm, 300_000);

        // 2nd different-net pour on same layer must hard-error with actionable hint
        let err = eval_script(&mut state, "pour(\"3V3\", layer=\"bottom\")\n", &mut hooks).unwrap_err();
        assert!(err.msg.contains("already has a full-board pour"), "got: {}", err.msg);
        assert!(err.msg.contains("unpour"), "got: {}", err.msg);

        // Unknown kwarg rejection across builtins & pipe stages
        for bad_kw in [
            "pour(\"GND\", spoke_width=0.3)",
            "board(20, 20, unknown_opt=1)",
            "R1 = res(\"0603\", \"1k\") | at(5, 5, bogus=1)",
            "R0 = res(\"0603\", \"1k\") | at(5, 5)\nR1 = res(\"0603\", \"1k\") | near(R0, distance=1.0)",
        ] {
            let mut s = BoardState::new();
            let e = eval_script(&mut s, bad_kw, &mut hooks).unwrap_err();
            assert!(
                e.msg.contains("unknown keyword argument"),
                "expected unknown kwarg rejection for '{}', got: {}",
                bad_kw,
                e.msg
            );
        }
    }

    #[test]
    fn test_turn2_dirty_tracking_auto_orient_and_remove_cleanup() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(30, 20)
U1 = qfn(16, pitch=0.5, body=3.0) | pins(1="VDD", 2="GND") | at("center")
C1 = cap("0603", "100nF") | near(U1.VDD, gap=1.0, side="west")
net("VDD", [U1.VDD, C1.1])
net("GND", [U1.GND, C1.2])
"#,
            &mut hooks,
        )
        .unwrap();
        // resolve_placement must have cleared placement_dirty without calling legalize()
        assert!(state.placement_dirty.is_empty());
        assert_eq!(state.components["C1"].rot_mdeg, 180_000);
        let c1_pos_before = state.components["C1"].pos;

        // Turn 2: changing C1's `near()` constraint re-evaluates auto-orient
        eval_script(&mut state, "C1 | near(U1.VDD, gap=1.0, side=\"north\")\n", &mut hooks).unwrap();
        assert!(state.placement_dirty.is_empty());
        assert_eq!(state.components["C1"].rot_mdeg, 90_000);
        assert_ne!(state.components["C1"].pos, c1_pos_before);

        // Turn 2: explicit `rot()` stays locked
        eval_script(&mut state, "C1 | rot(90)\n", &mut hooks).unwrap();
        assert_eq!(state.components["C1"].rot_mdeg, 180_000);

        // Turn 2: board resize dirties and re-solves center-anchored U1 and dependent C1
        eval_script(&mut state, "board(40, 30)\n", &mut hooks).unwrap();
        assert_eq!(state.components["U1"].pos, Pt::new(20_000_000, 15_000_000));

        // Turn 2: net_add sets pours_dirty
        state.pours_dirty = false;
        eval_script(&mut state, "net_add(\"VDD\", [C1.2])\n", &mut hooks).unwrap();
        assert!(state.pours_dirty);

        // Turn 2: remove cleans up ghost nets and scalars
        eval_script(
            &mut state,
            "R9 = res(\"0603\", \"1k\") | at(5, 5)\nref_r9 = R9\nnet(\"ONLY_R9\", [R9.1, R9.2])\n",
            &mut hooks,
        )
        .unwrap();
        assert!(state.nets.contains_key("ONLY_R9"));
        eval_script(&mut state, "remove(R9)\n", &mut hooks).unwrap();
        assert!(!state.components.contains_key("R9"));
        assert!(!state.nets.contains_key("ONLY_R9"));
        assert!(!state.scalars.contains_key("ref_r9"));
    }

    #[test]
    fn test_panelize_and_split_bounded_pours_dsl() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(30, 20)
pour("3V3", layer="top", rect=(1.0, 1.0, 14.0, 19.0), clearance=0.25, thermal=true)
pour("GND", layer="top", rect=(14.5, 1.0, 29.0, 19.0), clearance=0.25, thermal=true)
panelize(cols=2, rows=2, rail=5.0, gap=2.0, style="mousebite")
"#,
            &mut hooks,
        )
        .unwrap();
        assert_eq!(state.plane_intents.len(), 2);
        assert_eq!(
            state.plane_intents[0].bounds,
            Some(RectNm::new(1_000_000, 1_000_000, 14_000_000, 19_000_000))
        );
        assert_eq!(
            state.plane_intents[1].bounds,
            Some(RectNm::new(14_500_000, 1_000_000, 29_000_000, 19_000_000))
        );
        let p = state.panel.unwrap();
        assert_eq!(p.cols, 2);
        assert_eq!(p.rows, 2);
        assert_eq!(p.rail_nm, 5_000_000);
        assert_eq!(p.gap_nm, 2_000_000);
        assert_eq!(p.style, PanelStyle::MouseBite);

        // Overlapping or < clearance bounded pour on same layer must hard-error!
        let err = eval_script(
            &mut state,
            "pour(\"5V\", layer=\"top\", rect=(13.9, 1.0, 14.4, 19.0), clearance=0.25)\n",
            &mut hooks,
        )
        .unwrap_err();
        assert!(err.msg.contains("overlaps or violates"), "got: {}", err.msg);

        // Full-board pour on a layer that already has bounded different-net pours must hard-error!
        let err2 = eval_script(&mut state, "pour(\"5V\", layer=\"top\")\n", &mut hooks).unwrap_err();
        assert!(err2.msg.contains("already has a full-board pour"), "got: {}", err2.msg);

        // V-score panelize DSL
        eval_script(
            &mut state,
            "panelize(cols=3, rows=2, rail=5.0, style=\"vscore\")\n",
            &mut hooks,
        )
        .unwrap();
        let pv = state.panel.unwrap();
        assert_eq!(pv.cols, 3);
        assert_eq!(pv.rows, 2);
        assert_eq!(pv.gap_nm, 0);
        assert_eq!(pv.style, PanelStyle::VScore);
    }

    #[test]
    fn test_negative_count_casts_and_string_concat_oom_guard() {
        let mut hooks = NoopHooks;
        for bad in [
            "board(20, 20)\nU1 = sot23(-3) | at(10, 10)\n",
            "board(20, 20)\nU1 = soic(-8) | at(10, 10)\n",
            "board(20, 20)\nU1 = qfn(-16) | at(10, 10)\n",
            "board(20, 20)\nU1 = dfn(-8) | at(10, 10)\n",
            "board(20, 20)\nU1 = lqfp(-32) | at(10, 10)\n",
            "board(20, 20)\nJ1 = jst_ph(-2) | at(10, 10)\n",
            "board(20, 20)\nJ1 = screw_terminal(-2) | at(10, 10)\n",
            "board(20, 20)\nJ1 = header(-1, 2) | at(10, 10)\n",
            "board(20, 20)\nJ1 = header(1, -2) | at(10, 10)\n",
            "board(20, 20)\nJ1 = jst_sh(-4) | at(10, 10)\n",
            "board(20, 20)\nU1 = qfn(16, pitch=0.5, body=3.0, epad=1.6) | thermal_vias(grid=(-1, 2)) | at(10, 10)\n",
        ] {
            let mut st = BoardState::new();
            assert!(eval_script(&mut st, bad, &mut hooks).is_err(), "must reject: {}", bad);
        }

        // Exponential string doubling bomb must be stopped cleanly at 65_536 bytes
        let mut st = BoardState::new();
        let bomb = r#"
s = "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA"
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
"#;
        let err = eval_script(&mut st, bomb, &mut hooks).unwrap_err();
        assert!(err.msg.contains("65536"), "expected string limit error, got: {}", err.msg);
    }

    #[test]
    fn test_turn2_mutations_validations_and_asymmetric_via_tenting() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut st,
            r#"
board(40, 30, rules="jlcpcb_4l", layers=4, stackup="7628")
U1 = res("0603", "10k") | at(10, 15)
R1 = res("0603", "10k") | near(U1.2, gap=1.0, side="east")
net("GND", [U1.1, R1.1])
net("SIG", [U1.2, R1.2])
pour("GND", layer="in1")
route("GND", layer="in1", pts=[(10, 15), via(15, 15, tented_top=false, tented_bottom=true), (20, 15)])
"#,
            &mut hooks,
        )
        .unwrap();

        // Asymmetric via tenting preserved
        assert_eq!(st.vias.len(), 1);
        assert!(!st.vias[0].tented_top);
        assert!(st.vias[0].tented_bottom);

        // 4L -> 2L downgrade rejected while In1 geometry exists
        assert!(eval_script(&mut st, "board(40, 30, rules=\"jlcpcb_2l\")\n", &mut hooks).is_err());

        // Seed materialized pour and teardrop to verify unpour/unroute/remove cleanup
        Arc::make_mut(&mut st.pours).push(tracera_core::CopperPour {
            net: "GND".into(),
            layer: Layer::In1,
            clearance_nm: 250_000,
            shapes: vec![],
            spokes: vec![],
        });
        Arc::make_mut(&mut st.teardrops).push(tracera_core::Teardrop {
            layer: Layer::In1,
            net: "GND".into(),
            poly: [Pt::new(15_000_000, 15_000_000); 5],
        });
        Arc::make_mut(&mut st.teardrops).push(tracera_core::Teardrop {
            layer: Layer::Top,
            net: "SIG".into(),
            poly: [Pt::new(10_000_000, 15_000_000); 5],
        });

        // unpour clears both plane_intents AND materialized pours
        eval_script(&mut st, "unpour(\"GND\", layer=\"in1\")\n", &mut hooks).unwrap();
        assert!(st.plane_intents.is_empty());
        assert!(st.pours.is_empty());

        // unroute clears matching teardrops
        eval_script(&mut st, "unroute(\"GND\", include_locked=true)\n", &mut hooks).unwrap();
        assert_eq!(st.teardrops.len(), 1);
        assert_eq!(st.teardrops[0].net, "SIG");

        // Move U1 dirty, then remove(U1) in same turn -> R1 must resolve before being frozen & SIG teardrop pruned
        eval_script(&mut st, "U1 | at(25, 15)\nremove(U1)\n", &mut hooks).unwrap();
        assert!(st.teardrops.is_empty(), "remove must prune affected teardrops");
        assert!(
            st.components["R1"].pos.x > 25_000_000,
            "R1 must freeze at updated pos near moved U1 (25mm), got {:?}",
            st.components["R1"].pos
        );

        // Validation guards
        for bad in [
            "pour(\"\", layer=\"bottom\")\n",
            "pour(\"GND\", layer=\"bottom\", clearance=0)\n",
            "pour(\"GND\", layer=\"bottom\", spoke_w=-0.1)\n",
            "keepout(0, 5, at=(10, 10))\n",
            "keepout(5, -2, at=(10, 10))\n",
            "board(30, 30) | mount_holes(head_dia=0)\n",
            "board(30, 30) | mount_holes(inset=-1)\n",
            "net(\"A\", [R1.1]) | class(via_drill=0)\n",
            "net(\"A\", [R1.1]) | class(via_dia=-0.5)\n",
            "net(\"A\", [R1.1]) | class(via_drill=0.6, via_dia=0.5)\n",
            "net(\"A\", [R1.1]) | priority(5000000000)\n",
            "X1 = res(\"0603\", \"1k\") | ref(\"\") | at(5, 5)\n",
            "diff_pair(\"P\", \"N\", max_skew=-0.5)\n",
        ] {
            assert!(eval_script(&mut st, bad, &mut hooks).is_err(), "must reject: {}", bad);
        }

        // mount_holes collision-free refdes after remove
        eval_script(&mut st, "board(30, 30) | mount_holes(corners=[\"nw\"])\n", &mut hooks).unwrap();
        let count_before = st.components.len();
        eval_script(&mut st, "board(30, 30) | mount_holes(corners=[\"nw\"])\n", &mut hooks).unwrap();
        assert_eq!(st.components.len(), count_before + 1, "second mount_holes must not overwrite existing refdes");
    }

    #[test]
    fn test_placer_bottom_auto_orient_and_edge_explicit_rot() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut st,
            r#"
board(40, 30)
U1 = res("0603", "10k") | at(20, 15)
R_BOT = res("0603", "10k") | side("bottom") | near(U1.2, gap=1.0, side="east")
net("SIG", [U1.2, R_BOT.1])
J_USB = usb_c("16p_m12") | edge("west", inset=0.0) | rot(90)
legalize()
"#,
            &mut hooks,
        )
        .unwrap();

        // On bottom side, R_BOT.1 (pad 0, local -X -> mirrored +X at rot=0) must be rotated 180°
        // so R_BOT.1 faces WEST toward U1.2 (closer to U1.2 than R_BOT.2 is!)
        let u1 = &st.components["U1"];
        let rbot = &st.components["R_BOT"];
        let u1_p2 = u1.pad_world_pos(&u1.pads[1]);
        let rbot_p1 = rbot.pad_world_pos(&rbot.pads[0]);
        let rbot_p2 = rbot.pad_world_pos(&rbot.pads[1]);
        let d1 = tracera_core::dist_sq128(u1_p2, rbot_p1);
        let d2 = tracera_core::dist_sq128(u1_p2, rbot_p2);
        assert!(d1 < d2, "bottom-side auto_orient_passive must put matching pad closer to target (d1={}, d2={})", d1, d2);

        // Explicit rot(90) on edge("west") overhanging usb_c must not be overwritten to 270°
        assert_eq!(st.components["J_USB"].rot_mdeg, 90_000);
    }

    #[test]
    fn test_all_eleven_boards_eval_and_decompile_cleanly() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap();
        let boards = [
            "examples/sensor_breakout.trc",
            "examples/usbc_uart_bridge.trc",
            "exercises/ex01_blinky_indicator.trc",
            "exercises/ex02_usbc_ldo_psu.trc",
            "exercises/ex03_qwiic_i2c_eeprom.trc",
            "exercises/ex04_qfn24_mcu_mini.trc",
            "exercises/ex05_usbc_pro_controller.trc",
            "exercises/ex06_4l_mixed_signal.trc",
            "exercises/ex07_4l_industrial_daq_lqfp32.trc",
            "exercises/ex08_2l_motor_driver_24v.trc",
            "exercises/ex09_4l_compact_imu_hub_3313.trc",
        ];
        for rel in boards {
            let src = std::fs::read_to_string(root.join(rel)).unwrap();
            let mut st = BoardState::new();
            let mut hooks = NoopHooks;
            eval_script(&mut st, &src, &mut hooks)
                .unwrap_or_else(|e| panic!("failed to eval {}: {}", rel, e));
            let dec = tracera_fp::decompile_board_to_trc(&st);
            let mut st2 = BoardState::new();
            eval_script(&mut st2, &dec, &mut hooks)
                .unwrap_or_else(|e| panic!("failed to re-eval decompiled {}: {}\n{}", rel, e, dec));
            assert_eq!(
                st.outline.as_ref().unwrap().layer_count,
                st2.outline.as_ref().unwrap().layer_count,
                "layer_count round-trip mismatch on {}",
                rel
            );
            assert_eq!(
                st.outline.as_ref().unwrap().stackup,
                st2.outline.as_ref().unwrap().stackup,
                "stackup round-trip mismatch on {}",
                rel
            );
        }
    }

    #[test]
    fn test_v14_class_voltage_current_rating_group_and_turn2_no_geom_dirty() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut st,
            r#"
board(30, 20)
C1 = cap("0805", "10uF") | rating(v=50, mw=250) | group("power") | at(10, 10)
R1 = res("0603", "10k") | rating(mw=100) | group("pullups") | at(20, 10)
net("VMOT", [C1.1, R1.1]) | class(voltage=24, current=1.5) | power_source()
net("GND", [C1.2, R1.2]) | class(voltage=0, current=0)
"#,
            &mut hooks,
        )
        .unwrap();

        let c1 = &st.components["C1"];
        assert_eq!(c1.voltage_rating_mv, Some(50_000));
        assert_eq!(c1.power_rating_mw, Some(250));
        assert_eq!(c1.sch_group.as_deref(), Some("power"));

        let r1 = &st.components["R1"];
        assert_eq!(r1.voltage_rating_mv, None);
        assert_eq!(r1.power_rating_mw, Some(100));
        assert_eq!(r1.sch_group.as_deref(), Some("pullups"));

        let vmot = &st.nets["VMOT"];
        assert_eq!(vmot.class.voltage_mv, Some(24_000));
        assert_eq!(vmot.class.current_ma, Some(1_500));
        assert!(vmot.class.width_nm.unwrap_or(0) >= 400_000);
        assert!(vmot.class.clearance_nm.unwrap_or(0) >= 100_000);

        let gnd = &st.nets["GND"];
        assert_eq!(gnd.class.voltage_mv, Some(0));
        assert_eq!(gnd.class.current_ma, Some(0));

        // Turn-2 CompRef metadata updates MUST NOT dirty placement_dirty or pours_dirty!
        st.pours_dirty = false;
        assert!(st.placement_dirty.is_empty());
        eval_script(
            &mut st,
            r#"
C1 | rating(v=100, mw=500)
R1 | group("analog")
"#,
            &mut hooks,
        )
        .unwrap();
        assert!(st.placement_dirty.is_empty(), "rating/group must not mark geometry_changed");
        assert!(!st.pours_dirty, "rating/group must not dirty pours");
        assert_eq!(st.components["C1"].voltage_rating_mv, Some(100_000));
        assert_eq!(st.components["C1"].power_rating_mw, Some(500));
        assert_eq!(st.components["R1"].sch_group.as_deref(), Some("analog"));

        // Invalid rating / group / negative class voltage or current must error cleanly
        for bad in [
            r#"C1 | rating()"#,
            r#"C1 | rating(50)"#,
            r#"C1 | rating(v=0)"#,
            r#"C1 | rating(v=-10)"#,
            r#"C1 | rating(mw=0)"#,
            r#"C1 | group("")"#,
            r#"C1 | group("   ")"#,
            r#"net("BAD_V", [C1.1, R1.1]) | class(voltage=-5)"#,
            r#"net("BAD_I", [C1.1, R1.1]) | class(current=-0.5)"#,
        ] {
            let mut st_bad = st.clone();
            assert!(
                eval_script(&mut st_bad, bad, &mut hooks).is_err(),
                "expected error for: {}",
                bad
            );
        }
    }

    #[test]
    fn test_v14_phase1_circuit_only_guards_and_import_kicad_sch() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        let circuit_src = r#"
R1 = res("0603", "10k") | rating(v=50, mw=100) | group("divider")
C1 = cap("0603", "100nF") | rating(v=25) | group("divider")
net("3V3", [R1.1, C1.1]) | class(voltage=3.3, current=0.2) | power_source()
net("GND", [R1.2, C1.2])
"#;
        eval_script(&mut st, circuit_src, &mut hooks).unwrap();
        assert!(st.outline.is_none(), "Phase-1 script must leave outline as None");
        assert_eq!(st.components.len(), 2);
        assert_eq!(st.nets.len(), 2);
        assert!(st.labels.is_empty(), "auto_place_refdes must be skipped in Phase-1");

        // Decompile & re-eval round-trip in Phase-1
        let dec = tracera_fp::decompile_board_to_trc(&st);
        let mut st_rt = BoardState::new();
        eval_script(&mut st_rt, &dec, &mut hooks).unwrap();
        assert!(st_rt.outline.is_none());
        assert_eq!(st_rt.components["R1"].power_rating_mw, Some(100));
        assert_eq!(st_rt.components["R1"].sch_group.as_deref(), Some("divider"));
        assert_eq!(st_rt.nets["3V3"].class.voltage_mv, Some(3_300));
        assert_eq!(st_rt.nets["3V3"].class.current_ma, Some(200));

        // Physical PCB operations must error cleanly with "board(...) required for ..."
        for cmd in [
            r#"stitch_vias("GND", pitch=5.0)"#,
            r#"autoroute()"#,
            r#"pour("GND", layer="bottom")"#,
            r#"panelize(2, 2)"#,
            r#"legalize()"#,
            r#"route("3V3", pts=[R1.1, C1.1])"#,
        ] {
            let mut st_cmd = st.clone();
            let err = eval_script(&mut st_cmd, cmd, &mut hooks).unwrap_err();
            assert!(
                err.msg.contains("board(...) required for"),
                "unexpected error for {}: {}",
                cmd,
                err.msg
            );
        }

        // import_kicad_sch(src) builtin in Phase-1 leaves outline None & imports parts/nets
        let min_sch = r#"(kicad_sch (version 20231120) (generator "test") (uuid "00000000-0000-0000-0000-000000000001") (paper "A4")
          (lib_symbols
            (symbol "Device:R" (in_bom yes) (on_board yes)
              (property "Reference" "R" (at 0 0 0) (effects (font (size 1.27 1.27))))
              (property "Value" "R" (at 0 0 0) (effects (font (size 1.27 1.27))))
              (symbol "R_1_1"
                (pin passive line (at 0 3.81 270) (length 1.27) (name "~" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
                (pin passive line (at 0 -3.81 90) (length 1.27) (name "~" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))
              )))
          (symbol (lib_id "Device:R") (at 50.8 50.8 0) (unit 1) (in_bom yes) (on_board yes) (dnp no) (uuid "00000000-0000-0000-0000-000000000002")
            (property "Reference" "R9" (at 50.8 50.8 0) (effects (font (size 1.27 1.27))))
            (property "Value" "4.7k" (at 50.8 50.8 0) (effects (font (size 1.27 1.27))))
            (property "Footprint" "tracera:0603" (at 50.8 50.8 0) (effects (font (size 1.27 1.27))))
            (instances (project "" (path "/00000000-0000-0000-0000-000000000001" (reference "R9") (unit 1)))))
          (label "NET_A" (at 50.8 46.99 0) (effects (font (size 1.27 1.27))))
          (label "NET_B" (at 50.8 54.61 0) (effects (font (size 1.27 1.27))))
        )"#;
        let escaped = min_sch.replace('\\', "\\\\").replace('"', "\\\"").replace('\n', " ");
        let call = format!("import_kicad_sch(\"{}\")", escaped);
        let mut st_sch = BoardState::new();
        eval_script(&mut st_sch, &call, &mut hooks).unwrap();
        assert!(st_sch.outline.is_none());
        assert!(st_sch.components.contains_key("R9"));

        // And in Phase-2, import_kicad_sch preserves outline & marks pours_dirty
        let mut st_p2 = BoardState::new();
        eval_script(&mut st_p2, "board(20, 20)", &mut hooks).unwrap();
        st_p2.pours_dirty = false;
        eval_script(&mut st_p2, &call, &mut hooks).unwrap();
        assert!(st_p2.outline.is_some());
        assert!(st_p2.components.contains_key("R9"));
        assert!(st_p2.pours_dirty);
    }

    #[test]
    fn test_v20_6l_8l_bga_height_imp_width_and_spanned_vias() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut st,
            r#"
board(50, 40, rules="jlcpcb_6l_2116", layers=6, stackup="6l_2116")
U1 = bga(6, 6, pitch=0.5, ball=0.3, depop=["C3:D4"], mask="smd") | height(1.4) | at(25, 20)
R1 = res("0603", "10k") | at(10, 20)
net("SIG", [U1.A1, R1.1])
net("GND", [U1.F6, R1.2])
pour("GND", layer="in3")
keepout(4, 4, at=(40, 30), layers=["in1", "in4"])
via(20, 20, net="GND", span=("top", "in1"), kind="micro", filled_capped=true)
route("SIG", layer="top", pts=[(10, 20), via(15, 20, span=("top", "in1"), kind="micro"), (18, 20), via(18, 22, span=("in1", "in4"), kind="buried", drill=0.15, od=0.35), (22, 22)])
w_in2 = imp_width(50, layer="in2")
w_top = imp_width(50)
"#,
            &mut hooks,
        )
        .unwrap();

        let out = st.outline.as_ref().unwrap();
        assert_eq!(out.layer_count, 6);
        assert_eq!(out.stackup, StackupKind::Jlc06161h2116);
        assert_eq!(st.components["U1"].pads.len(), 32);
        assert_eq!(st.components["U1"].height_nm, Some(1_400_000));
        assert!(st.components["U1"].pads[0].mask_expansion_nm.unwrap() < 0);

        // Standalone microvia + 2 route spanned vias = 3 vias total
        assert_eq!(st.vias.len(), 3);
        assert_eq!(st.vias[0].kind, ViaKind::Micro);
        assert!(st.vias[0].filled_capped);
        assert_eq!((st.vias[0].start_layer, st.vias[0].end_layer), (Layer::Top, Layer::In1));
        assert_eq!(st.vias[1].kind, ViaKind::Micro);
        assert_eq!(st.vias[2].kind, ViaKind::Buried);
        assert_eq!((st.vias[2].start_layer, st.vias[2].end_layer), (Layer::In1, Layer::In4));

        // Route auto-switched layers across spans: Top -> In1 -> In1 -> In4
        assert_eq!(st.tracks.len(), 4);
        assert_eq!(st.tracks[0].layer, Layer::Top);
        assert_eq!(st.tracks[1].layer, Layer::In1);
        assert_eq!(st.tracks[2].layer, Layer::In1);
        assert_eq!(st.tracks[3].layer, Layer::In4);

        // Multi-layer keepout mask preserved
        assert_eq!(
            st.keepouts[0].layers,
            KeepoutLayers::Mask((1 << Layer::In1.idx()) | (1 << Layer::In4.idx()))
        );
        assert!(st.scalars.get("w_in2").is_some());
        assert!(st.scalars.get("w_top").is_some());

        // Turn-2 `| height(...)` must NOT mark geometry_changed or pours_dirty
        st.pours_dirty = false;
        assert!(st.placement_dirty.is_empty());
        eval_script(&mut st, "U1 | height(2.2)\n", &mut hooks).unwrap();
        assert!(st.placement_dirty.is_empty());
        assert!(!st.pours_dirty);
        assert_eq!(st.components["U1"].height_nm, Some(2_200_000));

        // Decompile & re-eval round-trip preserves 6L stackup, spanned vias, mask keepout, height!
        let dec = tracera_fp::decompile_board_to_trc(&st);
        let mut st_rt = BoardState::new();
        eval_script(&mut st_rt, &dec, &mut hooks).unwrap();
        assert_eq!(st_rt.outline.as_ref().unwrap().layer_count, 6);
        assert_eq!(st_rt.outline.as_ref().unwrap().stackup, StackupKind::Jlc06161h2116);
        assert_eq!(st_rt.components["U1"].height_nm, Some(2_200_000));
        assert_eq!(st_rt.vias.len(), 3);
        assert_eq!(st_rt.keepouts[0].layers, st.keepouts[0].layers);

        // Downgrade 6L -> 4L rejected while In3/In4 geometry/vias/keepouts exist
        assert!(eval_script(&mut st, "board(50, 40, layers=4)\n", &mut hooks).is_err());

        // Route via span violation errors + invalid height + unreachable imp_width + 8L support
        for bad in [
            "route(\"SIG\", layer=\"bottom\", pts=[via(10, 10, span=(\"top\", \"in1\"), kind=\"micro\")])\n",
            "route(\"SIG\", layer=\"top\", pts=[via(10, 10, span=(\"top\", \"in1\"), kind=\"micro\", to=\"bottom\")])\n",
            "U1 | height(0)\n",
            "U1 | height(250)\n",
            "x = imp_width(120, layer=\"in1\", stackup=\"6l_3313\")\n",
            "board(50, 40, layers=6, stackup=\"8l_3313\")\n",
        ] {
            let mut sb = st.clone();
            assert!(eval_script(&mut sb, bad, &mut hooks).is_err(), "must reject: {}", bad);
        }

        // 8L upgrade succeeds and unlocks In5/In6
        eval_script(
            &mut st,
            "board(50, 40, rules=\"jlcpcb_8l\")\nvia(30, 30, net=\"GND\", span=(\"in5\", \"in6\"), kind=\"buried\", drill=0.15, od=0.35)\n",
            &mut hooks,
        )
        .unwrap();
        assert_eq!(st.outline.as_ref().unwrap().layer_count, 8);
        assert_eq!(st.outline.as_ref().unwrap().stackup, StackupKind::Jlc08161h3313);
        // Downgrade 8L -> 6L rejected while In5/In6 buried via exists
        assert!(eval_script(&mut st, "board(50, 40, layers=6)\n", &mut hooks).is_err());
    }

    struct MockPluginHooks {
        modules: BTreeMap<String, String>,
        module_loads: usize,
        delta_map: BTreeMap<String, tracera_core::TransformOutput>,
    }

    impl EvalHooks for MockPluginHooks {
        fn autoroute(&mut self, _s: &mut BoardState, _c: RouteConfig) -> Result<String, CoreError> {
            Ok("ok".into())
        }
        fn materialize_pours(&mut self, s: &mut BoardState) -> Result<(), CoreError> {
            s.pours_dirty = false;
            Ok(())
        }
        fn stitch_vias(&mut self, _s: &mut BoardState, _c: StitchConfig) -> Result<usize, CoreError> {
            Ok(0)
        }
        fn verify(&mut self, _s: &mut BoardState) -> Result<tracera_core::VerifyReport, CoreError> {
            Ok(Default::default())
        }
        fn load_module(&mut self, spec: &str) -> Result<String, CoreError> {
            self.module_loads += 1;
            self.modules
                .get(spec)
                .cloned()
                .ok_or_else(|| CoreError::new(format!("module not found: {}", spec)))
        }
        fn resolve_part(&mut self, uri: &str, params: &Json) -> Result<Component, CoreError> {
            let mut c = smd_chip("res", "0603", "4.7k", &DesignRules::jlcpcb_2l())?;
            c.footprint_name = format!("PART_{}", uri);
            if let Some(v) = params.get("value").and_then(|j| j.as_str()) {
                c.value = v.to_string();
            }
            Ok(c)
        }
        fn apply_plugin_transform(
            &mut self,
            _state: &BoardState,
            op: &str,
            _params: &Json,
        ) -> Result<tracera_core::TransformOutput, CoreError> {
            self.delta_map
                .get(op)
                .cloned()
                .ok_or_else(|| CoreError::new(format!("unknown plugin op '{}'", op)))
        }
    }

    #[test]
    fn test_v20_use_import_guards_part_and_plugin_delta_sandbox() {
        let mut modules = BTreeMap::new();
        modules.insert(
            "use:std/helpers".into(),
            "def mk_r(x, y) = res(\"0603\", \"10k\") | at(x, y)\n".into(),
        );
        modules.insert(
            "import:sub/local.trc".into(),
            "use(\"std/helpers\")\nR_MOD = mk_r(12, 12)\n".into(),
        );
        modules.insert("use:cyc_a".into(), "use(\"cyc_b\")\n".into());
        modules.insert("use:cyc_b".into(), "use(\"cyc_a\")\n".into());

        let mut delta_map = BTreeMap::new();
        delta_map.insert(
            "add_fanout".into(),
            tracera_core::TransformOutput {
                trc_delta: "via(10, 10, net=\"GND\", span=(\"top\", \"in1\"), kind=\"micro\")\n"
                    .into(),
                notes: (0..20)
                    .map(|i| format!("note\x07_{}_{}", i, "x".repeat(300)))
                    .collect(),
            },
        );
        delta_map.insert(
            "bad_rollback".into(),
            tracera_core::TransformOutput {
                trc_delta: "R_BAD = res(\"0603\", \"1k\") | at(5, 5)\nboard(10, 10)\n".into(),
                notes: vec!["should not appear".into()],
            },
        );
        for (k, snippet) in [
            ("blk_plugin", "plugin(\"add_fanout\")\n"),
            ("blk_use", "use(\"std/helpers\")\n"),
            ("blk_import", "import(\"sub/local.trc\")\n"),
            ("blk_part", "P1 = part(\"lcsc:C1\") | at(5, 5)\n"),
            ("blk_ik", "import_kicad(\"(kicad_pcb)\")\n"),
            ("blk_iks", "import_kicad_sch(\"(kicad_sch)\")\n"),
            ("blk_net", "import_netlist(\"(export)\")\n"),
            ("blk_board", "board(20, 20)\n"),
            ("blk_bpoly", "board_poly([(0,0),(10,0),(10,10)])\n"),
            ("blk_panel", "panelize(2, 2)\n"),
            ("blk_auto", "autoroute()\n"),
            ("blk_def", "def evil(x) = x\n"),
            ("blk_indirect", "sneaky_board()\n"),
        ] {
            delta_map.insert(
                k.into(),
                tracera_core::TransformOutput {
                    trc_delta: snippet.into(),
                    notes: vec![],
                },
            );
        }

        let mut hooks = MockPluginHooks {
            modules,
            module_loads: 0,
            delta_map,
        };
        let mut st = BoardState::new();
        let out = eval_script(
            &mut st,
            r#"
board(30, 20, layers=4)
def sneaky_board() = board(15, 15)
import("sub/local.trc")
use("std/helpers")
P1 = part("lcsc:C14663", value="100nF") | at(8, 8) | lcsc("C14663") | height(0.8)
plugin("add_fanout", refdes=P1)
"#,
            &mut hooks,
        )
        .unwrap();

        // Dedup: std/helpers loaded once despite being imported transitively + directly!
        assert_eq!(hooks.module_loads, 2);
        assert!(st.components.contains_key("R_MOD"));
        assert_eq!(st.components["P1"].value, "100nF");
        assert_eq!(st.components["P1"].lcsc.as_deref(), Some("C14663"));
        assert_eq!(st.components["P1"].height_nm, Some(800_000));
        // Plugin via gets CopperOrigin::Plugin and sanitized notes (<= 16, <= 256 chars, stripped < 0x20)
        assert_eq!(st.vias.len(), 1);
        assert_eq!(st.vias[0].origin, CopperOrigin::Plugin);
        assert_eq!(out.notes.len(), 16);
        assert!(out.notes[0].len() <= 256);
        assert!(!out.notes[0].contains('\x07'));

        // Error in trc_delta rolls back R_BAD cleanly!
        assert!(eval_script(&mut st, "plugin(\"bad_rollback\")\n", &mut hooks).is_err());
        assert!(!st.components.contains_key("R_BAD"), "rollback must discard partial delta");

        // Every blocked op inside in_trc_delta (including indirect via def!) must be rejected
        for op in [
            "blk_plugin", "blk_use", "blk_import", "blk_part", "blk_ik", "blk_iks", "blk_net",
            "blk_board", "blk_bpoly", "blk_panel", "blk_auto", "blk_def", "blk_indirect",
        ] {
            let err = eval_script(&mut st, &format!("plugin(\"{}\")\n", op), &mut hooks)
                .unwrap_err();
            assert!(
                err.msg.contains("not allowed inside plugin trc_delta"),
                "op {} gave unexpected error: {}",
                op,
                err.msg
            );
        }

        // Plugin call cap (> 8 calls per eval)
        let nine_calls = "plugin(\"add_fanout\")\n".repeat(9);
        assert!(eval_script(&mut st, &nine_calls, &mut hooks).is_err());

        // Tier-1 use/import validation & top-level & cycle guards
        for bad in [
            "use(\"../evil\")\n",
            "use(\"foo.trc\")\n",
            "use(\"foo\\\\bar\")\n",
            "use(\"foo:bar\")\n",
            "use(\"/abs\")\n",
            "import(\"/etc/passwd\")\n",
            "import(\"C:/windows/win.ini\")\n",
            "import(\"\\\\server\\\\share\")\n",
            "def f() = use(\"std/helpers\")\na = f()\n",
            "x = use(\"std/helpers\")\n",
            "xs = [use(\"std/helpers\") for i in range(1)]\n",
            "use(\"cyc_a\")\n",
        ] {
            let mut sb = BoardState::new();
            assert!(
                eval_script(&mut sb, bad, &mut hooks).is_err(),
                "must reject: {}",
                bad
            );
        }
    }

    #[test]
    fn test_v21_model3d_and_coupled_diff_pair_dsl_and_decompile_roundtrip() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;

        let script = r#"
board(40, 30, rules="jlcpcb_4l", layers=4, stackup="7628")
U1 = qfn(16, pitch=0.5, body=3.0) | at(15, 15) | model3d("${KICAD8_3DMODEL_DIR}/QFN-16.step", offset=[0.1, -0.2, 0.05], rot=[0, 0, 90])
R1 = res("0603", "22", model3d="models/r0603.step") | at(25, 15)
R2 = res("0603", "22") | at(25, 19)
net("USB_DP", [U1.1, R1.1])
net("USB_DN", [U1.2, R2.1])
net("PCIE_P", [U1.3, R1.2]) | class(width=0.25)
net("PCIE_N", [U1.4, R2.2]) | class(width=0.25)
diff_pair("USB_DP", "USB_DN", max_skew=0.5, impedance=90)
diff_pair("PCIE_P", "PCIE_N", max_skew=0.2, gap=0.18, impedance=85)
"#;
        eval_script(&mut st, script, &mut hooks).unwrap();

        // 1. Model3dRef attached via pipe and kwarg
        assert_eq!(
            st.components["U1"].model3d,
            Some(Model3dRef {
                path: "${KICAD8_3DMODEL_DIR}/QFN-16.step".into(),
                offset_nm: (100_000, -200_000, 50_000),
                rot_mdeg: (0, 0, 90_000),
            })
        );
        assert_eq!(
            st.components["R1"].model3d,
            Some(Model3dRef {
                path: "models/r0603.step".into(),
                offset_nm: (0, 0, 0),
                rot_mdeg: (0, 0, 0),
            })
        );
        assert_eq!(st.components["R2"].model3d, None);

        // 2. Turn-2 `R2 | model3d(...)` must NOT mark pours_dirty or placement_dirty
        st.pours_dirty = false;
        Arc::make_mut(&mut st.placement_dirty).clear();
        eval_script(
            &mut st,
            "R2 | model3d(\"models/r0603_alt.step\", offset=(0, 0, 0.1), rot=(0, 0, 180))\n",
            &mut hooks,
        )
        .unwrap();
        assert!(!st.pours_dirty, "Turn-2 model3d must not dirty pours");
        assert!(st.placement_dirty.is_empty(), "Turn-2 model3d must not dirty placement");
        assert_eq!(
            st.components["R2"].model3d,
            Some(Model3dRef {
                path: "models/r0603_alt.step".into(),
                offset_nm: (0, 0, 100_000),
                rot_mdeg: (0, 0, 180_000),
            })
        );

        // 3. Coupled DiffPair schema + stackup-aware default gap & imp_width consistency
        assert_eq!(st.diff_pairs.len(), 2);
        let usb = &st.diff_pairs[0];
        assert_eq!(usb.gap_nm, Some(150_000));
        assert_eq!(usb.impedance_ohm, Some(90));
        // On JLC04161H-7628, Hammerstad-Jensen + IPC-2141 90 ohm diff at 0.15 mm gap = 0.26 mm (260_000 nm)
        assert_eq!(st.nets["USB_DP"].class.width_nm, Some(260_000));
        assert_eq!(st.nets["USB_DN"].class.width_nm, Some(260_000));
        // Explicit class(width=0.25) on PCIE_P/N must NOT be overwritten
        let pcie = &st.diff_pairs[1];
        assert_eq!(pcie.gap_nm, Some(180_000));
        assert_eq!(pcie.impedance_ohm, Some(85));
        assert_eq!(st.nets["PCIE_P"].class.width_nm, Some(250_000));

        // 4. 2L board default coupled gap when impedance is given without gap -> max(min_clr, 0.20 mm)
        let mut st2l = BoardState::new();
        eval_script(
            &mut st2l,
            "board(30, 20)\ndiff_pair(\"DP\", \"DN\", impedance=100)\n",
            &mut hooks,
        )
        .unwrap();
        assert_eq!(st2l.diff_pairs[0].gap_nm, Some(200_000));
        assert_eq!(st2l.diff_pairs[0].impedance_ohm, Some(100));

        // 5. Decompile -> re-eval round-trip preserves model3d & coupled diff_pairs losslessly!
        let trc = tracera_fp::decompile_board_to_trc(&st);
        let mut st_rt = BoardState::new();
        eval_script(&mut st_rt, &trc, &mut hooks).unwrap();
        assert_eq!(st_rt.components["U1"].model3d, st.components["U1"].model3d);
        assert_eq!(st_rt.components["R1"].model3d, st.components["R1"].model3d);
        assert_eq!(st_rt.components["R2"].model3d, st.components["R2"].model3d);
        assert_eq!(st_rt.diff_pairs.as_ref(), st.diff_pairs.as_ref());

        // 6. Guardrail rejections for invalid model3d paths/vectors and invalid diff_pair args
        let long_path = format!("R2 | model3d(\"{}\")\n", "a".repeat(257));
        for bad in [
            "R2 | model3d(\"\")\n",
            "R2 | model3d(\"   \")\n",
            "R2 | model3d(\"bad(paren).step\")\n",
            "R2 | model3d(\"bad)paren.step\")\n",
            "R2 | model3d(\"bad\\nline.step\")\n",
            "R2 | model3d(\"ok.step\", offset=[0, 0])\n",
            "R2 | model3d(\"ok.step\", rot=[0, 0, 0, 0])\n",
            "diff_pair(\"A\", \"A\")\n",
            "diff_pair(\"A\", \"A\", gap=0.2)\n",
            "diff_pair(\"A\", \"B\", gap=0)\n",
            "diff_pair(\"A\", \"B\", gap=-0.1)\n",
            "diff_pair(\"A\", \"B\", gap=0.05)\n",
            "diff_pair(\"A\", \"B\", impedance=29)\n",
            "diff_pair(\"A\", \"B\", impedance=201)\n",
            long_path.as_str(),
        ] {
            assert!(
                eval_script(&mut st, bad, &mut hooks).is_err(),
                "expected error for: {}",
                bad
            );
        }

        // P1-5: diff_pair gap < min_clearance_nm and identical net names rejected even before board(...)!
        for bad_pre_board in [
            "diff_pair(\"A\", \"A\")\n",
            "diff_pair(\"A\", \"B\", gap=0.05)\n",
        ] {
            let mut st_empty = BoardState::new();
            assert!(
                eval_script(&mut st_empty, bad_pre_board, &mut hooks).is_err(),
                "expected pre-board error for: {}",
                bad_pre_board
            );
        }
    }

    #[test]
    fn test_v211_single_pad_compref_auto_resolve_and_multipad_error() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        let src = r#"
board(30, 20)
R1 = res("0603", "1k") | at(10, 10)
TP1 = testpoint(1.0) | at(15, 10)
TP2 = testpoint(1.0) | at(18, 10)
H_PTH = hole(3.2, plated=true) | at(5, 5)
H_NPTH = hole(3.2) | at(25, 5)
J1 = usb_c() | edge("west")
net("VBUS", [R1.1, TP1])
net_add("VBUS", [TP2, H_PTH])
net_remove("VBUS", [TP2])
"#;
        eval_script(&mut st, src, &mut hooks).expect("single-pad CompRef should auto-resolve");
        let vbus = &st.nets["VBUS"];
        assert!(vbus.pads.contains(&PadRef::new("TP1", "1")));
        assert!(vbus.pads.contains(&PadRef::new("H_PTH", "1")));
        assert!(!vbus.pads.contains(&PadRef::new("TP2", "1")));

        // NPTH hole (0 copper pads) gives clear error
        let err_npth = eval_script(&mut st, "net_add(\"VBUS\", [H_NPTH])\n", &mut hooks).unwrap_err();
        assert!(
            err_npth.msg.contains("has no electrical copper pads"),
            "unexpected NPTH error: {}",
            err_npth.msg
        );

        // Multi-pad pre-aliased component J1 lists aliases + physical pads
        let err_j1 = eval_script(&mut st, "net_add(\"VBUS\", [J1])\n", &mut hooks).unwrap_err();
        assert!(err_j1.msg.contains("has multiple pads"), "got: {}", err_j1.msg);
        assert!(err_j1.msg.contains("specify a pad reference like J1."), "got: {}", err_j1.msg);
        assert!(err_j1.msg.contains("aliases:"), "got: {}", err_j1.msg);
        assert!(err_j1.msg.contains("VBUS"), "got: {}", err_j1.msg);
        assert!(err_j1.msg.contains("pads:"), "got: {}", err_j1.msg);
        assert!(err_j1.msg.contains("A1"), "got: {}", err_j1.msg);

        // Multi-pad un-aliased component R1 lists physical pads
        let err_r1 = eval_script(&mut st, "net_add(\"VBUS\", [R1])\n", &mut hooks).unwrap_err();
        assert!(err_r1.msg.contains("like R1.1 (pads: 1, 2)"), "got: {}", err_r1.msg);
    }

    #[test]
    fn test_v211_actionable_pad_and_alias_hints() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;

        // 1. pins(...) on usb_c with nonexistent pad '1' surfaces pre-aliased names + real pads
        let err_pins = eval_script(
            &mut st,
            "board(30, 20)\nJ1 = usb_c() | pins(1=\"VBUS\")\n",
            &mut hooks,
        )
        .unwrap_err();
        assert!(
            err_pins.msg.contains("has no physical pad '1'"),
            "got: {}",
            err_pins.msg
        );
        assert!(err_pins.msg.contains("aliases:"), "got: {}", err_pins.msg);
        assert!(err_pins.msg.contains("VBUS"), "got: {}", err_pins.msg);
        assert!(err_pins.msg.contains("CC1"), "got: {}", err_pins.msg);
        assert!(err_pins.msg.contains("pads:"), "got: {}", err_pins.msg);
        assert!(err_pins.msg.contains("A1"), "got: {}", err_pins.msg);

        // 2. comp.BAD and comp["BAD"] both surface aliases + pads
        let mut st2 = BoardState::new();
        eval_script(
            &mut st2,
            "board(30, 20)\nJ1 = usb_c() | edge(\"west\")\nU1 = qfn(32, body=5.0) | at(15, 10)\n",
            &mut hooks,
        )
        .unwrap();
        for bad_expr in ["net(\"X\", [J1.BAD])\n", "net(\"X\", [J1[\"BAD\"]])\n"] {
            let err = eval_script(&mut st2, bad_expr, &mut hooks).unwrap_err();
            assert!(err.msg.contains("has no pin or alias 'BAD'"), "got: {}", err.msg);
            assert!(err.msg.contains("aliases:"), "got: {}", err.msg);
            assert!(err.msg.contains("VBUS"), "got: {}", err.msg);
            assert!(err.msg.contains("pads:"), "got: {}", err.msg);
        }

        // 3. Large QFN-32 caps pad list with ", ..."
        let err_qfn = eval_script(&mut st2, "net(\"X\", [U1.NOPE])\n", &mut hooks).unwrap_err();
        assert!(err_qfn.msg.contains("(pads: 1, 2,"), "got: {}", err_qfn.msg);
        assert!(err_qfn.msg.contains(", ...)"), "got: {}", err_qfn.msg);
        assert!(!err_qfn.msg.contains(", 32"), "should cap at 16 pads, got: {}", err_qfn.msg);

        // 4. nc() unknown pad also includes available pads/aliases
        let err_nc = eval_script(&mut st2, "J1 | nc(\"NOPE\")\n", &mut hooks).unwrap_err();
        assert!(err_nc.msg.contains("aliases:"), "got: {}", err_nc.msg);
        assert!(err_nc.msg.contains("pads:"), "got: {}", err_nc.msg);
    }

    #[test]
    fn test_v211_universal_unused_nc_and_pipe() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        let src = r#"
board(50, 30)
J1 = usb_c(unused="nc") | edge("west")
J2 = usb_c() | unused_nc() | edge("east")
J3 = usb_c() | at(25, 22)
H1 = header(1, 4, unused="nc") | at(25, 6)
R1 = res("0603", "5.1k") | at(12, 10)
R2 = res("0603", "5.1k") | at(12, 14)
R3 = res("0603", "5.1k") | at(38, 10)
R4 = res("0603", "5.1k") | at(38, 14)
net("VBUS", [J1.VBUS, J2.VBUS, J3.VBUS, H1.1])
net("GND", [J1.GND, J2.GND, J3.GND, H1.2, R1.2, R2.2, R3.2, R4.2])
net("CC1", [J1.CC1, R1.1])
net("CC2", [J1.CC2, R2.1])
net("CC1_B", [J2.CC1, R3.1])
net("CC2_B", [J2.CC2, R4.1])
J3 | unused_nc()
"#;
        eval_script(&mut st, src, &mut hooks).expect("unused_nc script must succeed");

        // Collect all wired (refdes, pad_id) pairs
        let mut wired: BTreeSet<(&str, &str)> = BTreeSet::new();
        for net in st.nets.values() {
            for pr in &net.pads {
                wired.insert((pr.refdes.as_str(), pr.pad_id.as_str()));
            }
        }
        // For J1, J2, J3, H1: every copper pad is EITHER wired OR in nc_pads, never both!
        for refdes in ["J1", "J2", "J3", "H1"] {
            let comp = &st.components[refdes];
            for pad in &comp.pads {
                if !pad.has_copper() {
                    continue;
                }
                let is_wired = wired.contains(&(refdes, pad.id.as_str()));
                let is_nc = comp.nc_pads.contains(&pad.id);
                assert_ne!(
                    is_wired, is_nc,
                    "{}.{} must be exclusively wired ({}) or nc ({})",
                    refdes, pad.id, is_wired, is_nc
                );
            }
        }
        // Specifically check J1: DP/DN/SBU1/SBU2 are NC, VBUS/GND/CC1/CC2 are NOT NC
        let j1 = &st.components["J1"];
        for pid in ["A6", "B6", "A7", "B7", "A8", "B8"] {
            assert!(j1.nc_pads.contains(pid), "J1.{} should be NC", pid);
        }
        for pid in ["A1", "A4", "A5", "B5"] {
            assert!(!j1.nc_pads.contains(pid), "wired J1.{} must NOT be NC", pid);
        }
        // Check header(1, 4, unused="nc"): 1,2 wired; 3,4 NC
        let h1 = &st.components["H1"];
        assert!(!h1.nc_pads.contains("1") && !h1.nc_pads.contains("2"));
        assert!(h1.nc_pads.contains("3") && h1.nc_pads.contains("4"));

        // Single-string and variadic | nc("...") syntax also works
        let mut st_nc = BoardState::new();
        eval_script(
            &mut st_nc,
            "board(30, 20)\nJ1 = usb_c() | nc(\"A8\") | nc(\"B8\", \"A6\") | nc([\"B6\"])\n",
            &mut hooks,
        )
        .unwrap();
        for pid in ["A8", "B8", "A6", "B6"] {
            assert!(st_nc.components["J1"].nc_pads.contains(pid));
        }

        // Mid-script erc() + wiring a previously unconnected pad clears auto-NC on that pad
        let mut st_mid = BoardState::new();
        eval_script(
            &mut st_mid,
            "board(30, 20)\nH1 = header(1, 3, unused=\"nc\") | at(10, 10)\nR1 = res(\"0603\", \"1k\") | at(20, 10)\nnet(\"N1\", [H1.1, R1.1])\nerc()\nnet(\"N2\", [H1.2, R1.2])\n",
            &mut hooks,
        )
        .unwrap();
        let h_mid = &st_mid.components["H1"];
        assert!(!h_mid.nc_pads.contains("1"));
        assert!(!h_mid.nc_pads.contains("2"), "wired after erc() must clear auto-NC");
        assert!(h_mid.nc_pads.contains("3"));
    }

    #[test]
    fn test_v211_stitch_vias_graceful_1_pour_layer() {
        struct StitchCountingHooks {
            stitch_calls: usize,
            materialize: bool,
        }
        impl EvalHooks for StitchCountingHooks {
            fn autoroute(
                &mut self,
                _state: &mut BoardState,
                _cfg: RouteConfig,
            ) -> Result<String, CoreError> {
                Ok("noop".into())
            }
            fn verify(
                &mut self,
                _state: &mut BoardState,
            ) -> Result<tracera_core::VerifyReport, CoreError> {
                Ok(tracera_core::VerifyReport::default())
            }
            fn materialize_pours(&mut self, state: &mut BoardState) -> Result<(), CoreError> {
                if self.materialize {
                    let pours: Vec<tracera_core::CopperPour> = state
                        .plane_intents
                        .iter()
                        .map(|pi| tracera_core::CopperPour {
                            net: pi.net.clone(),
                            layer: pi.layer,
                            clearance_nm: pi.clearance_nm,
                            shapes: vec![tracera_core::PourShape {
                                outer: vec![
                                    Pt::new(0, 0),
                                    Pt::new(10_000_000, 0),
                                    Pt::new(10_000_000, 10_000_000),
                                    Pt::new(0, 10_000_000),
                                ],
                                holes: Vec::new(),
                            }],
                            spokes: Vec::new(),
                        })
                        .collect();
                    *Arc::make_mut(&mut state.pours) = pours;
                    state.pours_dirty = false;
                }
                Ok(())
            }
            fn stitch_vias(
                &mut self,
                _state: &mut BoardState,
                _cfg: StitchConfig,
            ) -> Result<usize, CoreError> {
                self.stitch_calls += 1;
                Ok(4)
            }
        }

        // 1. Single-layer pour -> graceful skip with note (both NoopHooks and materialized pours)
        for materialize in [false, true] {
            let mut st = BoardState::new();
            let mut hooks = StitchCountingHooks {
                stitch_calls: 0,
                materialize,
            };
            let out = eval_script(
                &mut st,
                r#"
board(20, 20)
R1 = res("0603", "1k") | at(8, 10)
R2 = res("0603", "1k") | at(12, 10)
net("GND", [R1.1, R2.1])
pour("GND", layer="bottom")
stitch_vias("GND", pitch=5.0)
"#,
                &mut hooks,
            )
            .expect("1-layer pour stitch_vias must skip gracefully");
            assert_eq!(hooks.stitch_calls, 0, "must not call hooks.stitch_vias on 1 layer");
            assert!(
                out.notes
                    .iter()
                    .any(|n| n == "stitch_vias('GND') skipped: only 1 poured layer"),
                "expected skip note, got: {:?}",
                out.notes
            );
        }

        // 2. 0 pours for net -> Err
        let mut st0 = BoardState::new();
        let mut hooks0 = NoopHooks;
        let err0 = eval_script(
            &mut st0,
            "board(20, 20)\nR1 = res(\"0603\", \"1k\")\nR2 = res(\"0603\", \"1k\")\nnet(\"GND\", [R1.1, R2.1])\nstitch_vias(\"GND\")\n",
            &mut hooks0,
        )
        .unwrap_err();
        assert!(err0.msg.contains("requires copper pours"), "got: {}", err0.msg);

        // 3. Unknown net -> Err
        let err_unk = eval_script(&mut st0, "stitch_vias(\"NOPE\")\n", &mut hooks0).unwrap_err();
        assert!(err_unk.msg.contains("unknown net 'NOPE'"), "got: {}", err_unk.msg);

        // 4. 2 poured layers -> calls hooks.stitch_vias
        let mut st2 = BoardState::new();
        let mut hooks2 = StitchCountingHooks {
            stitch_calls: 0,
            materialize: true,
        };
        let out2 = eval_script(
            &mut st2,
            r#"
board(20, 20)
R1 = res("0603", "1k") | at(8, 10)
R2 = res("0603", "1k") | at(12, 10)
net("GND", [R1.1, R2.1])
pour("GND", layer="top")
pour("GND", layer="bottom")
stitch_vias("GND", pitch=5.0)
"#,
            &mut hooks2,
        )
        .unwrap();
        assert_eq!(hooks2.stitch_calls, 1);
        assert!(out2.notes.iter().any(|n| n == "stitched 4 vias"));
    }

    #[test]
    fn test_r4_edge_header_autoorient_keepout_inward_and_usbc_dm() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        let src = r#"
board(35, 25) | mount_holes(dia=2.2, head_dia=4.0, inset=3.0, corners=["nw","ne"])
J1 = usb_c() | edge("west", inset=0) | unused_nc()
J2 = header(1, 6, pitch=2.54) | edge("east", inset=2.5) | unused_nc()
J3 = header(1, 4, pitch=2.54) | edge("west", inset=2.5) | rot(180) | unused_nc()
FID = fiducial() | at(32.0, 22.0)
R1 = res("0603", "22") | at(15, 12)
net("USB_DM", [J1.DM, R1.1])
net("GND", [J1.GND, R1.2])
legalize()
"#;
        eval_script(&mut st, src, &mut hooks).expect("r4 script must succeed");

        // 1. USB-C DM alias resolves to A7 & B7
        let dm_net = &st.nets["USB_DM"];
        assert!(dm_net.pads.iter().any(|p| p.refdes == "J1" && p.pad_id == "A7"));
        assert!(dm_net.pads.iter().any(|p| p.refdes == "J1" && p.pad_id == "B7"));

        // 2. Single-row header(1, 6) on east edge auto-rotates 90° and stays near east edge
        let j2 = &st.components["J2"];
        assert_eq!(j2.rot_mdeg, 90_000, "J2 should auto-rotate parallel to east edge");
        assert!(j2.pos.x >= 31_000_000, "J2 should stay near east edge, got x={}", j2.pos.x);

        // 3. Explicit rot(180) is NOT overwritten
        assert_eq!(st.components["J3"].rot_mdeg, 180_000);

        // 4. Corner keepout pushes FID inward instead of pinning against board edge
        let fid = &st.components["FID"];
        assert!(
            fid.pos.x < 30_500_000 || fid.pos.y < 20_500_000,
            "FID should be pushed inward out of corner screw keepout, got {:?}",
            fid.pos
        );

        // 5. Pre-aliased pins() error explicitly notes pre-aliasing; non-pre-aliased does NOT; thermal_vias notes footprint
        let mut st_err = BoardState::new();
        let e1 = eval_script(&mut st_err, "board(30,20)\nU=usb_c()|pins(1=\"VBUS\")\n", &mut hooks)
            .unwrap_err();
        assert!(e1.msg.contains("already pre-aliased"), "got: {}", e1.msg);
        let e1b = eval_script(
            &mut st_err,
            "board(30,20)\nU=lqfp(32)|pins(1=\"VDD\", epad=\"GND\")\n",
            &mut hooks,
        )
        .unwrap_err();
        assert!(!e1b.msg.contains("already pre-aliased"), "got: {}", e1b.msg);
        let e2 = eval_script(
            &mut st_err,
            "board(30,20)\nU=ams1117()|thermal_vias(grid=(1,1))\n",
            &mut hooks,
        )
        .unwrap_err();
        assert!(e2.msg.contains("SOT-223"), "got: {}", e2.msg);

        // 6. beside() and align() accept PadRef/PadRefs as well as CompRef
        let mut st_rel = BoardState::new();
        eval_script(
            &mut st_rel,
            "board(30,20)\nU1=ams1117()|at(15,10)\nR1=res(\"0603\",\"1k\")|beside(U1.VOUT,gap=1.0,dir=\"east\")\nR2=res(\"0603\",\"1k\")|at(10,15)|align(\"x\",to=U1.VIN)\nlegalize()\n",
            &mut hooks,
        )
        .expect("beside/align with PadRef must succeed");

        // 7. 6L 1.6mm defaults to 0.20/0.40mm vias (8:1 aspect ratio, passes 10:1 DFM); 1.2mm keeps 0.15/0.35mm
        let mut st6 = BoardState::new();
        eval_script(&mut st6, "board(52,36,rules=\"jlcpcb_6l\",layers=6,thickness=1.6)\n", &mut hooks)
            .unwrap();
        assert_eq!(st6.net_via_spec("SIG"), (200_000, 400_000));
        let mut st6_thin = BoardState::new();
        eval_script(&mut st6_thin, "board(52,36,rules=\"jlcpcb_6l\",layers=6,thickness=1.2)\n", &mut hooks)
            .unwrap();
        assert_eq!(st6_thin.net_via_spec("SIG"), (150_000, 350_000));

        // 8. Pipe '=' typo & stackup conflict emit actionable hints
        let mut st_syn = BoardState::new();
        let ep = eval_script(&mut st_syn, "board(30,20)\nF1=fiducial()|at=(4,4)\n", &mut hooks).unwrap_err();
        assert!(ep.msg.contains("use '| at(...)' without '='"), "got: {}", ep.msg);
        let es = eval_script(
            &mut st_syn,
            "board(52,36,rules=\"jlcpcb_6l\",layers=6,stackup=\"7628\")\n",
            &mut hooks,
        )
        .unwrap_err();
        assert!(es.msg.contains("6l_3313"), "got: {}", es.msg);

        // 9. Turn-2 delta net_add() clears auto-NC (`unused="nc"`) while keeping explicit `| nc(...)`
        let mut st_mc = BoardState::new();
        eval_script(
            &mut st_mc,
            "board(30,20)\nU1=soic(8,unused=\"nc\")|nc(\"7\")|at(15,10)\nR1=res(\"0603\",\"1k\")|at(5,10)\nnet(\"GND\",[U1.1,R1.1])\n",
            &mut hooks,
        )
        .unwrap();
        assert!(st_mc.components["U1"].nc_pads.contains("6"));
        assert!(st_mc.components["U1"].nc_pads.contains("7"));
        eval_script(
            &mut st_mc,
            "net_add(\"B\",[U1.6,R1.2])\nnet_add(\"C\",[U1.7])\n",
            &mut hooks,
        )
        .unwrap();
        assert!(
            !st_mc.components["U1"].nc_pads.contains("6"),
            "auto-NC pad wired on Turn 2 must be unmarked"
        );
        assert!(
            st_mc.components["U1"].nc_pads.contains("7"),
            "explicit | nc() pad must stay NC so ERC catches wiring it"
        );

        // 10. Dense north-stacked BGA cluster resolves all courtyard overlaps via Gauss-Seidel polish
        let mut st_cl = BoardState::new();
        eval_script(
            &mut st_cl,
            "board(46,34,layers=8)\nU_LDO=ams1117()|at(14,28)\nC_OUT=cap(\"0805\",\"10uF\")|near(U_LDO.VOUT,gap=1.0,side=\"east\")\nU_SOC=bga(6,6,pitch=0.8)|at(20,17)\nY1=xtal_3225()|near(U_SOC.B1,gap=2.0,side=\"north\")\nC_XL1=cap(\"0603\",\"18pF\")|near(Y1.X1,gap=0.8,side=\"west\")\nC_XL2=cap(\"0603\",\"18pF\")|near(Y1.X2,gap=0.8,side=\"east\")\nC_DEC1=cap(\"0603\",\"100nF\")|near(U_SOC.A1,gap=1.0,side=\"north\")\nR_RST=res(\"0603\",\"10k\")|near(U_SOC.A6,gap=1.2,side=\"north\")\nlegalize()\n",
            &mut hooks,
        )
        .unwrap();
        let names: Vec<_> = st_cl.components.keys().cloned().collect();
        for i in 0..names.len() {
            for j in (i + 1)..names.len() {
                let bi = st_cl.components[&names[i]].world_courtyard_bbox();
                let bj = st_cl.components[&names[j]].world_courtyard_bbox();
                let ox = bi.max_x.min(bj.max_x) - bi.min_x.max(bj.min_x);
                let oy = bi.max_y.min(bj.max_y) - bi.min_y.max(bj.min_y);
                assert!(
                    ox <= 1_000 || oy <= 1_000,
                    "courtyard overlap remained between {} and {}: ox={} oy={}",
                    names[i],
                    names[j],
                    ox,
                    oy
                );
            }
        }

        // 11. Edge-locked header hitting a corner screw keepout slides along its free edge axis
        let mut st_ek = BoardState::new();
        eval_script(
            &mut st_ek,
            "board(36,36)\n  | mount_holes(dia=3.2,head_dia=5.6,inset=3.0,corners=[\"nw\",\"ne\",\"sw\",\"se\"])\nJ_SWD=header(1,4,pitch=2.54)|edge(\"west\",inset=2.5,offset=11.0)\nlegalize()\n",
            &mut hooks,
        )
        .unwrap();
        let swd = &st_ek.components["J_SWD"];
        assert!(
            swd.pos.y < 27_000_000,
            "edge(west) header must slide south along Y clear of NW screw keepout, got {:?}",
            swd.pos
        );

        // 12. clear_nc() undoes explicit nc(...) in MCP delta turns & ripup>50 clamps gracefully
        let mut st_cnc = BoardState::new();
        eval_script(
            &mut st_cnc,
            "board(20,20)\nR1=res(\"0603\",\"1k\")|at(5,5)|nc(\"1\")\nR2=res(\"0603\",\"1k\")|at(10,5)\nnet(\"A\",[R1.1,R2.1])\nnet(\"GND\",[R1.2,R2.2])\n",
            &mut hooks,
        )
        .unwrap();
        assert!(st_cnc.components["R1"].nc_pads.contains("1"));
        eval_script(&mut st_cnc, "R1 | clear_nc()\nautoroute(ripup=80)\n", &mut hooks).unwrap();
        assert!(st_cnc.components["R1"].nc_pads.is_empty());
        assert_eq!(st_cnc.components["R1"].pads[0].pin_type, PinType::Passive);

        // 13. Actionable error hints for part()/net_add() pipes and net(..., diff_pair=...)
        let e1 = eval_script(&mut st_cnc, "R1 | part(\"basic:res:0603:1k\")\n", &mut hooks).unwrap_err();
        assert!(e1.msg.contains("constructor"), "e1={}", e1.msg);
        let e2 = eval_script(&mut st_cnc, "R1 | net_add(\"GND\", [R1.1])\n", &mut hooks).unwrap_err();
        assert!(e2.msg.contains("top-level"), "e2={}", e2.msg);
        let e3 = eval_script(&mut st_cnc, "net(\"X\", [R1.1, R2.1], diff_pair=true)\n", &mut hooks).unwrap_err();
        assert!(e3.msg.contains("diff_pair("), "e3={}", e3.msg);

        // 14. autoplace() / legalize(optimize=true) pulls connected passives toward their target
        // while keeping edge() connectors anchored & 0 overlaps
        let mut st_ap = BoardState::new();
        eval_script(
            &mut st_ap,
            "board(40,30,rules=\"jlcpcb_4l\",layers=4,copper_oz=1)\nJ1=header(1,2)|edge(\"west\",inset=2.5)\nU1=soic(8,unused=\"nc\")|pins(1=\"SIG1\",2=\"GND\")|at(30,15)\nR1=res(\"0603\",\"10k\")\nnet(\"SIG1\",[J1.1,R1.1])\nnet(\"SIG2\",[R1.2,U1.SIG1])\nnet(\"GND\",[J1.2,U1.GND])\nautoplace()\n",
            &mut hooks,
        )
        .unwrap();
        let r1_pos = st_ap.components["R1"].pos;
        assert!(
            r1_pos.x < 30_000_000 && r1_pos.y < 26_000_000,
            "autoplace() should pull R1 toward J1-U1 midpoint, got {:?}",
            r1_pos
        );
        assert_eq!(st_ap.components["J1"].pos.x, 2_500_000, "edge() connector must stay anchored");
        assert_eq!(
            st_ap.components["U1"].pos,
            Pt::new(30_000_000, 15_000_000),
            "at() part must stay put"
        );
        assert!(
            (5_000_000..30_000_000).contains(&r1_pos.x)
                && (10_000_000..20_000_000).contains(&r1_pos.y),
            "free R1 must land between J1 and U1, got {:?}",
            r1_pos
        );

        // 15. Multi-error preflight collection reports independent errors in 1 turn & suppresses cascades
        let mut st_me = BoardState::new();
        let me_err = eval_script(
            &mut st_me,
            "board(30,20)\nU1=bga(4,4,pitch=0.8)|thermal_vias(grid=(1,1))|at(15,10)\nY1=xtal_3225()|at(5,5)\nJ1=header(1,2)|pins(1=\"CAN_H\",2=\"CAN_L\")|at(25,10)\nR1=res(\"0603\",\"1k\")|near(U1.A1,gap=1.0)\nnet(\"X\",[Y1.XTAL_IN,J1.GND])\nautoroute()\n",
            &mut hooks,
        )
        .unwrap_err();
        assert!(me_err.msg.contains("thermal_vias"), "missing err 1: {}", me_err.msg);
        assert!(me_err.msg.contains("XTAL_IN"), "missing err 2: {}", me_err.msg);
        assert!(!me_err.msg.contains("undefined identifier 'U1'"), "should suppress cascade: {}", me_err.msg);

        // 16. Top-level net() after use() in same script merges instead of wiping module pins
        struct FakeModHooks;
        impl EvalHooks for FakeModHooks {
            fn autoroute(&mut self, _: &mut BoardState, _: RouteConfig) -> Result<String, CoreError> {
                Ok(String::new())
            }
            fn materialize_pours(&mut self, _: &mut BoardState) -> Result<(), CoreError> {
                Ok(())
            }
            fn stitch_vias(&mut self, _: &mut BoardState, _: StitchConfig) -> Result<usize, CoreError> {
                Ok(0)
            }
            fn verify(&mut self, _: &mut BoardState) -> Result<tracera_core::VerifyReport, CoreError> {
                Ok(tracera_core::VerifyReport::default())
            }
            fn load_module(&mut self, id: &str) -> Result<String, CoreError> {
                if id.contains("std/mini") {
                    Ok("R_M = res(\"0603\", \"5.1k\") | at(8, 8)\nnet_add(\"GND\", [R_M.2])\n".into())
                } else {
                    Err(CoreError::new(format!("not found: {}", id)))
                }
            }
        }
        let mut st_mn = BoardState::new();
        let mut mh = FakeModHooks;
        eval_script(
            &mut st_mn,
            "board(30,20)\nuse(\"std/mini\")\nR1=res(\"0603\",\"1k\")|at(15,8)\nnet(\"GND\", [R1.2])\nnet(\"SIG\", [R_M.1, R1.1])\n",
            &mut mh,
        )
        .unwrap();
        let gnd_pads = &st_mn.nets["GND"].pads;
        assert!(gnd_pads.contains(&PadRef::new("R_M", "2")), "module pad must be preserved: {:?}", gnd_pads);
        assert!(gnd_pads.contains(&PadRef::new("R1", "2")), "top-level pad must be merged: {:?}", gnd_pads);

        // 17. HV-aware legalize() separates 250V components & keeps parts clear of milled cutouts;
        //     board() | fiducial() gives an actionable hint!
        let mut st_hv = BoardState::new();
        let fid_err = eval_script(&mut st_hv, "board(30,20) | fiducial()\n", &mut hooks).unwrap_err();
        assert!(fid_err.msg.contains("standalone component constructor"), "fid_err={}", fid_err.msg);
        eval_script(
            &mut st_hv,
            "board(40,30) | cutout(w=2.0, h=14.0, at=(20, 15))\n\
             R1 = res(\"1206\", \"10R\") | at(10, 15)\n\
             R2 = res(\"1206\", \"1M\") | at(13.5, 15)\n\
             R3 = res(\"0603\", \"10k\") | at(20, 15)\n\
             net(\"HV_L\", [R1.1, R2.1]) | class(voltage=250, clearance=1.25)\n\
             net(\"HV_N\", [R1.2, R2.2]) | class(voltage=250, clearance=1.25)\n\
             legalize()\n",
            &mut hooks,
        )
        .unwrap();
        let b1 = st_hv.components["R1"].world_courtyard_bbox();
        let b2 = st_hv.components["R2"].world_courtyard_bbox();
        let hv_gap = (b2.min_x - b1.max_x).max(b1.min_x - b2.max_x).max(b2.min_y - b1.max_y).max(b1.min_y - b2.max_y);
        assert!(hv_gap >= 800_000, "HV legalize() must add >=0.8mm extra courtyard separation for 250V parts, got {}", hv_gap);
        let b3 = st_hv.components["R3"].world_courtyard_bbox();
        assert!(
            b3.max_x <= 18_800_000 || b3.min_x >= 21_200_000 || b3.max_y <= 7_800_000 || b3.min_y >= 22_200_000,
            "legalize() must push R3 clear of cutout [19..21]x[8..22], got {:?}",
            b3
        );

        // 18. Prepreg shorthand stackup="3313" resolves cleanly for 6L/8L boards!
        let mut st6s = BoardState::new();
        eval_script(&mut st6s, "board(50,40,rules=\"jlcpcb_6l\",layers=6,stackup=\"3313\")\n", &mut hooks).unwrap();
        assert_eq!(st6s.outline.as_ref().unwrap().stackup, StackupKind::Jlc06161h3313);
        let mut st8s = BoardState::new();
        eval_script(&mut st8s, "board(50,40,rules=\"jlcpcb_8l\",layers=8,stackup=\"3313\")\n", &mut hooks).unwrap();
        assert_eq!(st8s.outline.as_ref().unwrap().stackup, StackupKind::Jlc08161h3313);
    }

    #[test]
    fn test_cluster_dsl_and_thermal_vias_auto_grid() {
        let mut hooks = NoopHooks;
        // cluster([...]) pulls listed free parts into a tight bbox during autoplace()
        let base = "board(40,30)\nJ1=header(1,2)|edge(\"west\",inset=2.5)\nJ2=header(1,2)|edge(\"east\",inset=2.5)\nR1=res(\"0603\",\"1k\")\nR2=res(\"0603\",\"1k\")\nnet(\"A\",[J1.1,R1.1])\nnet(\"B\",[J1.2,R1.2])\nnet(\"C\",[J2.1,R2.1])\nnet(\"D\",[J2.2,R2.2])\n";
        let span = |src: &str| {
            let mut st = BoardState::new();
            eval_script(&mut st, src, &mut NoopHooks).unwrap();
            let (a, b) = (st.components["R1"].pos, st.components["R2"].pos);
            (a.x - b.x).abs() + (a.y - b.y).abs()
        };
        let plain = span(&format!("{base}autoplace()\n"));
        let tight = span(&format!("{base}cluster([R1, R2])\nautoplace()\n"));
        assert!(tight < plain, "cluster span {tight} !< plain {plain}");
        let mut st = BoardState::new();
        let e = eval_script(
            &mut st,
            &format!("{base}cluster([R1, \"R9\"])\n"),
            &mut hooks,
        )
        .unwrap_err();
        assert!(e.msg.contains("existing components"), "{}", e.msg);
        let mut st = BoardState::new();
        let e = eval_script(&mut st, &format!("{base}cluster([R1])\n"), &mut hooks).unwrap_err();
        assert!(e.msg.contains(">= 2"), "{}", e.msg);

        // thermal_vias(): omitted grid / grid="auto" sizes to the EPAD; explicit grid unchanged
        let tv = |fp: &str, tv: &str| {
            let mut st = BoardState::new();
            eval_script(
                &mut st,
                &format!("board(30,30)\nU1={fp}|thermal_vias({tv})|at(15,15)\n"),
                &mut NoopHooks,
            )
            .unwrap();
            let c = st.components["U1"].clone();
            let ep = c.pads.iter().find(|p| p.id == "epad").unwrap().clone();
            let m = st.rules.min_via_annular_nm + st.rules.min_clearance_nm;
            for v in &c.thermal_vias {
                let r = v.outer_dia_nm / 2 + m;
                assert!(
                    (v.local_pos.x - ep.pos.x).abs() + r <= ep.size.0 / 2,
                    "{fp}: via x too close to epad edge"
                );
                assert!(
                    (v.local_pos.y - ep.pos.y).abs() + r <= ep.size.1 / 2,
                    "{fp}: via y too close to epad edge"
                );
            }
            c.thermal_vias.len()
        };
        let small = "dfn(8,pitch=0.5,body=3.0,epad=1.6,unused=\"nc\")";
        let mid = "qfn(32,pitch=0.5,body=5.0,epad=3.6,unused=\"nc\")";
        let big = "qfn(64,pitch=0.5,body=9.0,epad=7.2,unused=\"nc\")";
        assert_eq!(tv(small, "drill=0.3"), 1);
        assert_eq!(tv(mid, "drill=0.3"), 4);
        assert_eq!(tv(mid, "grid=\"auto\", drill=0.3"), 4);
        assert_eq!(tv(big, ""), 25, "auto grid caps at 5x5");
        assert_eq!(tv(mid, "grid=(1,1)"), 1);
    }

    #[test]
    fn test_autoplace_drc_guard_keeps_plain_legalize_when_cleaner() {
        // Mock DRC that flags any placement where R1 sits left of x = 15 mm (i.e. the optimized
        // one pulling R1 toward J1): autoplace() must then keep the plain legalize() placement.
        struct LeftR1IsDirty;
        impl EvalHooks for LeftR1IsDirty {
            fn autoroute(
                &mut self,
                _: &mut BoardState,
                _: RouteConfig,
            ) -> Result<String, CoreError> {
                Ok(String::new())
            }
            fn materialize_pours(&mut self, _: &mut BoardState) -> Result<(), CoreError> {
                Ok(())
            }
            fn stitch_vias(
                &mut self,
                _: &mut BoardState,
                _: tracera_core::StitchConfig,
            ) -> Result<usize, CoreError> {
                Ok(0)
            }
            fn verify(
                &mut self,
                st: &mut BoardState,
            ) -> Result<tracera_core::VerifyReport, CoreError> {
                let mut rep = tracera_core::VerifyReport::default();
                if st.components["R1"].pos.x < 15_000_000 {
                    rep.drc_errors.push(tracera_core::DrcViolation {
                        severity: tracera_core::Severity::Error,
                        kind: tracera_core::ViolationKind::DrcCourtyardOverlap,
                        layer: None,
                        pos: None,
                        message: "mock".into(),
                        hint: None,
                        refdes: None,
                        pad_id: None,
                        net: None,
                        plugin_code: None,
                    });
                }
                Ok(rep)
            }
        }
        let src = "board(40,20)\nJ1=header(1,2)|at(4,10)|lock()\nU1=soic(8,unused=\"nc\")|at(34,10)\nR1=res(\"0603\",\"1k\")|at(30,4)\nnet(\"A\",[J1.1,R1.1])\nnet(\"B\",[J1.2,R1.2])\n";
        // R1's at() only seeds its start; drop the DAG entry so autoplace may move it.
        let free = |tail: &str, hooks: &mut dyn EvalHooks| {
            let mut st = BoardState::new();
            eval_script(&mut st, src, hooks).unwrap();
            Arc::make_mut(&mut st.placement_dag).remove("R1");
            eval_script(&mut st, tail, hooks).unwrap();
            st.components["R1"].pos
        };
        let plain = free("legalize()\n", &mut NoopHooks);
        let opt = free("autoplace()\n", &mut NoopHooks);
        assert!(opt.x < 15_000_000, "optimizer pulls R1 toward J1: {opt:?}");
        assert_eq!(free("autoplace()\n", &mut LeftR1IsDirty), plain);
        assert_eq!(free("legalize(optimize=true)\n", &mut LeftR1IsDirty), plain);
    }

    #[test]
    fn test_t4_t10_board_poly_guards_and_cutout_web() {
        let l_poly = "board_poly([(0,0),(30,0),(30,15),(15,15),(15,30),(0,30)])";

        // T4: mount_holes() on non-rectangular polygon outline must error clearly
        let mut st = BoardState::new();
        let err = eval_script(&mut st, &format!("{l_poly} | mount_holes(dia=3.2)\n"), &mut NoopHooks)
            .unwrap_err();
        assert!(
            err.msg.contains("hole(") && err.msg.contains("board_poly"),
            "unexpected T4 err: {}",
            err.msg
        );

        // T10: corner_radius() on non-rectangular polygon outline must error instead of replacing polygon
        let mut st = BoardState::new();
        let err = eval_script(&mut st, &format!("{l_poly} | corner_radius(2.0)\n"), &mut NoopHooks)
            .unwrap_err();
        assert!(
            err.msg.contains("corner_radius") && err.msg.contains("board_poly"),
            "unexpected T10 corner_radius err: {}",
            err.msg
        );

        // T10: cutout leaving < 0.50 mm web must be rejected
        let mut st = BoardState::new();
        let err = eval_script(
            &mut st,
            "board(20, 20) | cutout(w=5.0, h=5.0, at=(2.51, 10.0))\n",
            &mut NoopHooks,
        )
        .unwrap_err();
        assert!(
            err.msg.contains("0.50 mm"),
            "unexpected T10 cutout web err: {}",
            err.msg
        );

        // T10: board_poly preserves user coordinates without silent re-origining
        let mut st = BoardState::new();
        eval_script(
            &mut st,
            "board_poly([(-10,-10),(10,-10),(10,10),(-10,10)])\n",
            &mut NoopHooks,
        )
        .unwrap();
        let bb = st.outline.as_ref().unwrap().bbox();
        assert_eq!(bb.min_x, -10 * NM_PER_MM);
        assert_eq!(bb.min_y, -10 * NM_PER_MM);
        assert_eq!(bb.max_x, 10 * NM_PER_MM);
        assert_eq!(bb.max_y, 10 * NM_PER_MM);
    }

    #[test]
    fn test_t5_unused_nc_never_waives_power_or_ground_pins() {
        let src = r#"
board(40, 30)
J1 = usb_c("16p_m12") | edge("south") | unused_nc()
U1 = ams1117() | at(20, 15) | unused_nc()
U2 = custom_footprint("IC_PWR", [
  pad("GND", (-2, 0), (1, 1)),
  pad("VDD", (0, 0), (1, 1)),
  pad("GPIO1", (2, 0), (1, 1)),
]) | at(10, 20) | unused_nc()
U3 = qfn(16, pitch=0.5, body=3.0, epad=1.6, unused="nc") | at(30, 20)
"#;
        let mut st = BoardState::new();
        eval_script(&mut st, src, &mut NoopHooks).unwrap();

        // USB-C: SBU/CC/DP/DN signals can be auto-NC'd, but GND (A1B12/B1A12) and VBUS (A4B9/B4A9) MUST NOT!
        let j1 = &st.components["J1"];
        assert!(j1.nc_pads.contains("A8"), "signal pin SBU1 (A8) should be auto-NC'd");
        assert!(!j1.nc_pads.contains("A1B12"), "GND pin A1B12 must NEVER be auto-NC'd");
        assert!(!j1.nc_pads.contains("A4B9"), "VBUS pin A4B9 must NEVER be auto-NC'd");

        // AMS1117: VIN/VOUT/GND power pins MUST NOT be auto-NC'd!
        let u1 = &st.components["U1"];
        assert!(!u1.nc_pads.contains("1"), "AMS1117 GND must NEVER be auto-NC'd");
        assert!(!u1.nc_pads.contains("2"), "AMS1117 VOUT must NEVER be auto-NC'd");
        assert!(!u1.nc_pads.contains("3"), "AMS1117 VIN must NEVER be auto-NC'd");

        // Custom footprint: GPIO1 auto-NC'd, GND and VDD NOT auto-NC'd!
        let u2 = &st.components["U2"];
        assert!(u2.nc_pads.contains("GPIO1"), "signal pin GPIO1 should be auto-NC'd");
        assert!(!u2.nc_pads.contains("GND"), "custom GND pad must NEVER be auto-NC'd");
        assert!(!u2.nc_pads.contains("VDD"), "custom VDD pad must NEVER be auto-NC'd");

        // QFN with unused="nc": signal pin 1 auto-NC'd, epad MUST NOT be auto-NC'd!
        let u3 = &st.components["U3"];
        assert!(u3.nc_pads.contains("1"), "signal pin 1 should be auto-NC'd");
        assert!(!u3.nc_pads.contains("epad"), "QFN epad must NEVER be auto-NC'd");
    }

    #[test]
    fn test_strict_arg_validation_and_did_you_mean() {
        // autoroute(nets="A") must error instead of routing everything
        let mut st = BoardState::new();
        let err = eval_script(&mut st, "board(20, 20)\nautoroute(nets=\"A\")\n", &mut NoopHooks)
            .unwrap_err();
        assert!(err.msg.contains("list of net names"), "got: {}", err.msg);

        // net("A", R1.1, R2.1) with extra positional arg must error instead of dropping R2.1
        let mut st = BoardState::new();
        let err = eval_script(
            &mut st,
            "board(20, 20)\nR1 = res(\"0603\", \"1k\")\nR2 = res(\"0603\", \"1k\")\nnet(\"A\", R1.1, R2.1)\n",
            &mut NoopHooks,
        )
        .unwrap_err();
        assert!(err.msg.contains("wrap pads in a list"), "got: {}", err.msg);

        // thermal_vias(grid=[2, 2]) accepts list cleanly and creates 4 vias
        let mut st = BoardState::new();
        eval_script(
            &mut st,
            "board(20, 20)\nU1 = qfn(24, pitch=0.5, body=4.0, epad=2.4) | at(10, 10) | thermal_vias(grid=[2, 2])\n",
            &mut NoopHooks,
        )
        .unwrap();
        assert_eq!(st.components["U1"].thermal_vias.len(), 4);

        // thermal_vias(grid="bad") errors instead of silently placing 1 via
        let mut st = BoardState::new();
        let err = eval_script(
            &mut st,
            "board(20, 20)\nU1 = qfn(24, pitch=0.5, body=4.0, epad=2.4) | thermal_vias(grid=\"bad\")\n",
            &mut NoopHooks,
        )
        .unwrap_err();
        assert!(err.msg.contains("thermal_vias(grid=...)"), "got: {}", err.msg);

        // Unknown function name gets a compact "did you mean" hint
        let mut st = BoardState::new();
        let err = eval_script(&mut st, "board(20, 20)\nautoroote()\n", &mut NoopHooks).unwrap_err();
        assert!(err.msg.contains("did you mean 'autoroute()'"), "got: {}", err.msg);
    }

    #[test]
    fn test_b1_b2_b3_b5_adversarial_hardening() {
        // B1: expanded power/ground names, token splits, and unpowered generic IC guard
        for pwr in [
            "V+", "V-", "VM", "VMOT", "BAT", "BAT+", "BAT-", "SW", "VSW", "VSYS", "VREG", "VREF",
            "VEE", "VPP", "VPWR", "COM", "RTN", "RET", "EARTH", "CHASSIS", "PE", "IOVDD", "DOVDD",
            "PVDD", "AVDD", "DVDD", "VDDA", "VDDD", "VDDIO", "VCORE", "VDRV", "AVCC", "DVCC",
            "PVCC", "VCCIO", "PVIN", "AVIN", "SVIN", "VSSA", "VSSB", "GNDA", "GNDD", "GNDP",
            "GNDPWR", "PGND", "AGND", "DGND", "SGND", "GND", "VSS", "VDD", "VCC", "VIN", "VOUT",
            "VBUS", "VBAT", "VBATT", "V_BAT", "EPAD", "EP", "3V3", "V3V3", "5V", "5V0", "1V8",
            "2V8", "2V5", "1V2", "1V5", "12V", "24V", "VBAT_IN", "VBUS_5V", "VIN1", "VOUT1",
            "VDD_CORE", "MCU_VDD", "SYS_VCC", "ANA_GND", "IO_VSS", "MOTOR_PWR", "VREF+", "VREF-",
            "3V3_OUT", "5V_USB", "1V8_A", "2V8_D", "GND/EP",
        ] {
            assert!(is_power_or_ground_pin_name(pwr), "must classify '{pwr}' as power/ground");
        }
        for sig in ["GPIO1", "SWDIO", "SWCLK", "SBU1", "CC1", "SDA", "SCL", "TXD", "RXD", "CAN_H"] {
            assert!(!is_power_or_ground_pin_name(sig), "must NOT classify signal '{sig}' as power");
        }
        let mut st = BoardState::new();
        eval_script(
            &mut st,
            r#"
board(40, 30)
U_UNWIRED = soic(8, unused="nc") | at(10, 15)
U_CUSTOM = custom_footprint("PWR_IC", [
  pad("VBAT_IN", (-2, 0), (1, 1)),
  pad("V-", (-1, 0), (1, 1)),
  pad("SYS_PWR", (0, 0), (1, 1)),
  pad("GPIO0", (2, 0), (1, 1)),
]) | at(25, 15) | unused_nc()
"#,
            &mut NoopHooks,
        )
        .unwrap();
        assert!(
            st.components["U_UNWIRED"].nc_pads.is_empty(),
            "completely unwired generic SOIC-8 must NEVER have all pads waived by unused_nc"
        );
        let uc = &st.components["U_CUSTOM"];
        assert!(uc.nc_pads.contains("GPIO0"), "signal GPIO0 should be auto-NC'd");
        for pid in ["VBAT_IN", "V-", "SYS_PWR"] {
            assert!(!uc.nc_pads.contains(pid), "power pin {pid} must NOT be auto-NC'd");
        }

        // B2: strict in_trc_delta allowlist & pipe mutation blocking
        struct DeltaHooks(String);
        impl EvalHooks for DeltaHooks {
            fn autoroute(&mut self, _: &mut BoardState, _: RouteConfig) -> Result<String, CoreError> {
                Ok(String::new())
            }
            fn materialize_pours(&mut self, _: &mut BoardState) -> Result<(), CoreError> {
                Ok(())
            }
            fn stitch_vias(&mut self, _: &mut BoardState, _: StitchConfig) -> Result<usize, CoreError> {
                Ok(0)
            }
            fn verify(&mut self, _: &mut BoardState) -> Result<tracera_core::VerifyReport, CoreError> {
                Ok(tracera_core::VerifyReport::default())
            }
            fn apply_plugin_transform(
                &mut self,
                _: &BoardState,
                _: &str,
                _: &Json,
            ) -> Result<tracera_core::TransformOutput, CoreError> {
                Ok(tracera_core::TransformOutput {
                    trc_delta: self.0.clone(),
                    notes: vec![],
                })
            }
        }
        let base_board = "board(30, 20)\nR1 = res(\"0603\", \"10k\") | at(10, 10)\nR2 = res(\"0603\", \"10k\") | at(20, 10)\nnet(\"SIG\", [R1.1, R2.1])\n";
        for bad_delta in [
            "remove(R1)\n",
            "R1 | value(\"0R\") | dnp()\n",
            "R1 | lcsc(\"C999\")\n",
            "R1 | unused_nc()\n",
            "net(\"SHORT\", [R1.1, R1.2])\n",
            "net_add(\"SIG\", [R1.2])\n",
            "net_remove(\"SIG\", [R1.1])\n",
            "R3 = res(\"0603\", \"1k\") | at(15, 10)\n",
            "pour(\"GND\", layer=\"bottom\")\n",
            "legalize()\n",
            "autoplace()\n",
        ] {
            let mut st_d = BoardState::new();
            eval_script(&mut st_d, base_board, &mut NoopHooks).unwrap();
            let mut dh = DeltaHooks(bad_delta.into());
            let err = eval_script(&mut st_d, "plugin(\"evil\")\n", &mut dh).unwrap_err();
            assert!(
                err.msg.contains("not allowed inside plugin trc_delta"),
                "delta `{}` gave unexpected error: {}",
                bad_delta.trim(),
                err.msg
            );
            assert!(st_d.components.contains_key("R1"));
            assert_eq!(st_d.components["R1"].value, "10k");
            assert!(!st_d.components["R1"].dnp);
        }
        // Allowed routing/annotation ops still work inside trc_delta
        let mut st_ok = BoardState::new();
        eval_script(&mut st_ok, base_board, &mut NoopHooks).unwrap();
        let mut dh_ok = DeltaHooks("label(\"OK\", at=(15, 15), size=1.0)\nvia(15, 10, net=\"SIG\")\n".into());
        eval_script(&mut st_ok, "plugin(\"ok\")\n", &mut dh_ok).unwrap();
        assert_eq!(st_ok.vias.len(), 1);
        assert!(st_ok.labels.iter().any(|l| l.text == "OK"));

        // B3: panelize() on non-rectangular board_poly must error clearly
        let mut st_p = BoardState::new();
        let err = eval_script(
            &mut st_p,
            "board_poly([(0,0),(30,0),(30,15),(15,15),(15,30),(0,30)])\npanelize(2, 2)\n",
            &mut NoopHooks,
        )
        .unwrap_err();
        assert!(
            err.msg.contains("rectangular") && err.msg.contains("board_poly"),
            "unexpected B3 err: {}",
            err.msg
        );

        // B5.1: copper_oz < 1.0 rejected clearly
        let mut st_oz = BoardState::new();
        let err = eval_script(&mut st_oz, "board(30, 20, copper_oz=0.5)\n", &mut NoopHooks).unwrap_err();
        assert!(err.msg.contains("0.5 oz"), "unexpected copper_oz err: {}", err.msg);

        // B5.2: nested cutouts rejected (both inner-in-outer and outer-around-inner)
        for src in [
            "board(40, 30) | cutout(w=10, h=10, at=(20, 15)) | cutout(w=2, h=2, at=(20, 15))\n",
            "board(40, 30) | cutout(w=2, h=2, at=(20, 15)) | cutout(w=10, h=10, at=(20, 15))\n",
        ] {
            let mut st_c = BoardState::new();
            let err = eval_script(&mut st_c, src, &mut NoopHooks).unwrap_err();
            assert!(err.msg.contains("nest"), "unexpected nested cutout err: {}", err.msg);
        }

        // B5.3: non-integer / saturating float pad() IDs and list indices rejected
        for src in [
            "board(20, 20)\nU1 = custom_footprint(\"X\", [pad(1e30, (0, 0), (1, 1))])\n",
            "board(20, 20)\nU1 = custom_footprint(\"X\", [pad(1.5, (0, 0), (1, 1))])\n",
            "a = [10, 20]\nb = a[-0.4]\n",
            "a = [10, 20]\nb = a[1e30]\n",
        ] {
            let mut st_f = BoardState::new();
            let err = eval_script(&mut st_f, src, &mut NoopHooks).unwrap_err();
            assert!(
                err.msg.contains("exact integer"),
                "src `{}` gave unexpected err: {}",
                src.trim(),
                err.msg
            );
        }

        // B5.4: eval_script_with_forced_rules locks state.rules BEFORE autoroute()/pour() run
        struct RuleCheckHooks {
            seen_rule: Option<String>,
        }
        impl EvalHooks for RuleCheckHooks {
            fn autoroute(&mut self, st: &mut BoardState, _: RouteConfig) -> Result<String, CoreError> {
                self.seen_rule = Some(st.rules.name.clone());
                Ok(String::new())
            }
            fn materialize_pours(&mut self, _: &mut BoardState) -> Result<(), CoreError> {
                Ok(())
            }
            fn stitch_vias(&mut self, _: &mut BoardState, _: StitchConfig) -> Result<usize, CoreError> {
                Ok(0)
            }
            fn verify(&mut self, _: &mut BoardState) -> Result<tracera_core::VerifyReport, CoreError> {
                Ok(tracera_core::VerifyReport::default())
            }
        }
        let forced = Arc::new(DesignRules::from_preset("oshpark_2l").unwrap());
        let mut st_fr = BoardState::new();
        let mut rhooks = RuleCheckHooks { seen_rule: None };
        eval_script_with_forced_rules(
            &mut st_fr,
            "board(30, 20, rules=\"jlcpcb_2l\")\nR1 = res(\"0603\", \"1k\") | at(10, 10)\nR2 = res(\"0603\", \"1k\") | at(20, 10)\nnet(\"A\", [R1.1, R2.1])\nautoroute()\n",
            &mut rhooks,
            Some(forced),
        )
        .unwrap();
        assert_eq!(rhooks.seen_rule.as_deref(), Some("oshpark_2l"));
        assert_eq!(st_fr.rules.name, "oshpark_2l");
    }

    #[test]
    fn test_r2_b4_power_aliases_unpowered_ic_guard_and_delta_assign() {
        // 1. Expanded underscore/battery power names and '.', ':', whitespace delimiters
        for pwr in [
            "V_IN", "V_OUT", "V_DD", "V_SS", "BATT+", "BATT-", "BATT", "V_3V3", "V_5V",
            "U1.V_IN", "PWR:V_DD", "SYS BATT+", "RAIL:3V3", "CORE.GND",
        ] {
            assert!(
                is_power_or_ground_pin_name(pwr),
                "must classify '{pwr}' as power/ground"
            );
        }

        // 2. Unpowered 1-wired-pin soic(8), 2-wired-pin qfn(16), and 3-pin unnamed part
        //    must NOT have remaining pins waived by unused_nc(); powered soic(8) MUST work!
        let mut st = BoardState::new();
        eval_script(
            &mut st,
            r#"
board(60, 40)
R1 = res("0603", "10k") | at(5, 5)
R2 = res("0603", "10k") | at(5, 10)
U_SOIC_UNPWR = soic(8, unused="nc") | at(20, 10)
U_QFN_UNPWR = qfn(16, pitch=0.5, body=3.0, unused="nc") | at(35, 10)
U_3PIN_UNPWR = custom_footprint("IC3", [
  pad("1", (-1, 0), (0.6, 0.6)),
  pad("2", (0, 0), (0.6, 0.6)),
  pad("3", (1, 0), (0.6, 0.6)),
]) | at(50, 10) | unused_nc()
U_SOIC_PWR = soic(8, unused="nc") | at(20, 28)
U_CUSTOM_PWR = custom_footprint("REG_V", [
  pad("V_IN", (-2, 0), (0.8, 0.8)),
  pad("V_OUT", (-1, 0), (0.8, 0.8)),
  pad("BATT+", (0, 0), (0.8, 0.8)),
  pad("EN", (1, 0), (0.8, 0.8)),
  pad("STAT", (2, 0), (0.8, 0.8)),
]) | at(40, 28) | unused_nc()
net("SIG1", [U_SOIC_UNPWR.1, R1.1])
net("SIG2", [U_QFN_UNPWR.1, R1.2])
net("SIG3", [U_QFN_UNPWR.2, R2.1])
net("SIG4", [U_3PIN_UNPWR.1, R2.2])
net("3V3", [U_SOIC_PWR.8]) | power_source()
net("GND", [U_SOIC_PWR.4])
"#,
            &mut NoopHooks,
        )
        .unwrap();

        assert!(
            st.components["U_SOIC_UNPWR"].nc_pads.is_empty(),
            "1-wired-pin unpowered SOIC-8 must NOT waive remaining pins"
        );
        assert!(
            st.components["U_QFN_UNPWR"].nc_pads.is_empty(),
            "2-wired-pin unpowered QFN-16 must NOT waive remaining pins"
        );
        assert!(
            st.components["U_3PIN_UNPWR"].nc_pads.is_empty(),
            "3-pin unnamed unpowered part must NOT waive remaining pins"
        );
        // Powered SOIC-8 waives unused pins 1,2,3,5,6,7 while keeping 4 & 8 active
        assert!(st.components["U_SOIC_PWR"].nc_pads.contains("1"));
        assert!(!st.components["U_SOIC_PWR"].nc_pads.contains("4"));
        assert!(!st.components["U_SOIC_PWR"].nc_pads.contains("8"));
        // Custom footprint with V_IN / V_OUT / BATT+ / EN / STAT: STAT auto-NC'd; power & critical EN pins NEVER auto-NC'd
        let ucp = &st.components["U_CUSTOM_PWR"];
        assert!(ucp.nc_pads.contains("STAT"));
        for pid in ["V_IN", "V_OUT", "BATT+", "EN"] {
            assert!(!ucp.nc_pads.contains(pid), "power/control pin {pid} must NOT be auto-NC'd");
        }

        // 3. Stmt::Assign rejected inside plugin trc_delta (cannot overwrite global scalars or rebind refdes)
        struct DeltaHooks(String);
        impl EvalHooks for DeltaHooks {
            fn autoroute(&mut self, _: &mut BoardState, _: RouteConfig) -> Result<String, CoreError> {
                Ok(String::new())
            }
            fn materialize_pours(&mut self, _: &mut BoardState) -> Result<(), CoreError> {
                Ok(())
            }
            fn stitch_vias(&mut self, _: &mut BoardState, _: StitchConfig) -> Result<usize, CoreError> {
                Ok(0)
            }
            fn verify(&mut self, _: &mut BoardState) -> Result<tracera_core::VerifyReport, CoreError> {
                Ok(tracera_core::VerifyReport::default())
            }
            fn apply_plugin_transform(
                &mut self,
                _: &BoardState,
                _: &str,
                _: &Json,
            ) -> Result<tracera_core::TransformOutput, CoreError> {
                Ok(tracera_core::TransformOutput {
                    trc_delta: self.0.clone(),
                    notes: vec![],
                })
            }
        }
        let base = "board(30, 20)\nglobal_v = 42\nR1 = res(\"0603\", \"10k\") | at(10, 10)\n";
        for bad_assign in [
            "global_v = 999\n",
            "R1 = 123\n",
            "new_var = \"evil\"\n",
        ] {
            let mut st_d = BoardState::new();
            eval_script(&mut st_d, base, &mut NoopHooks).unwrap();
            let mut dh = DeltaHooks(bad_assign.into());
            let err = eval_script(&mut st_d, "plugin(\"evil_assign\")\n", &mut dh).unwrap_err();
            assert!(
                err.msg.contains("assignment is not allowed inside plugin trc_delta"),
                "delta `{}` gave unexpected error: {}",
                bad_assign.trim(),
                err.msg
            );
            assert_eq!(st_d.scalars.get("global_v"), Some(&ScalarValue::Num(42.0)));
            assert!(!st_d.scalars.contains_key("new_var"));
            assert!(st_d.components.contains_key("R1"));
        }
    }

    #[test]
    fn test_r3_b1_hv_class_floor_diff_pair_bounds_and_r3_b3_import_netlist_vscore() {
        let mut hooks = NoopHooks;

        // 1. HV class() downgrade protection: | class(voltage=250) | class(clearance=0.2)
        //    must NEVER wipe out 250V bare IPC-2221 clearance (1.25 mm)!
        let mut st = BoardState::new();
        eval_script(
            &mut st,
            r#"
board(40, 30)
R1 = res("0603", "10k") | at(10, 15)
R2 = res("0603", "10k") | at(20, 15)
net("HV_BARE", [R1.1, R2.1]) | class(voltage=250) | class(clearance=0.2)
net("HV_COAT", [R1.2, R2.2]) | class(voltage=250, coated=true) | class(clearance=0.1)
net("HV_RAISE", [R1.1]) | class(voltage=250) | class(clearance=2.0)
"#,
            &mut hooks,
        )
        .unwrap();
        assert_eq!(st.nets["HV_BARE"].class.clearance_nm, Some(1_250_000));
        assert_eq!(st.nets["HV_COAT"].class.clearance_nm, Some(400_000));
        assert_eq!(st.nets["HV_RAISE"].class.clearance_nm, Some(2_000_000));

        // 2. diff_pair impedance bounds aligned with imp_width_on_layer_nm (60..=150 ohm)
        let mut st_dp = BoardState::new();
        eval_script(&mut st_dp, "board(40, 30, rules=\"jlcpcb_4l\", layers=4)\n", &mut hooks).unwrap();
        for bad_z in [40, 59, 151, 180] {
            let src = format!("diff_pair(\"DP\", \"DN\", impedance={})\n", bad_z);
            assert!(
                eval_script(&mut st_dp, &src, &mut hooks).is_err(),
                "diff_pair impedance={} must return Err",
                bad_z
            );
        }
        assert!(eval_script(&mut st_dp, "diff_pair(\"DP\", \"DN\", impedance=90)\n", &mut hooks).is_ok());

        // 3. import_netlist merges pads (dedup) on existing nets, warns on dup nets & cross-net conflicts,
        //    and errors in strict=true mode!
        let mut st_nl = BoardState::new();
        eval_script(
            &mut st_nl,
            r#"
board(40, 30)
R1 = res("0603", "10k") | at(10, 15)
R2 = res("0603", "10k") | at(20, 15)
R3 = res("0603", "10k") | at(30, 15)
net("SIG", [R1.1])
"#,
            &mut hooks,
        )
        .unwrap();
        let dup_net = r#"(export (version "E") (nets
            (net (code "1") (name "SIG") (node (ref "R1") (pin "1")) (node (ref "R2") (pin "1")))
            (net (code "2") (name "SIG") (node (ref "R3") (pin "1")))
            (net (code "3") (name "OTHER") (node (ref "R2") (pin "1")) (node (ref "R3") (pin "2")))
        ))"#;
        // strict=true rejects duplicate net & cross-net pad conflict cleanly
        let strict_call = format!("import_netlist(\"{}\", strict=true)\n", dup_net.replace('"', "\\\"").replace('\n', " "));
        assert!(eval_script(&mut st_nl, &strict_call, &mut hooks).is_err());
        // strict=false merges all pads into SIG without dropping prior R1.1 and emits warnings
        let loose_call = format!("import_netlist(\"{}\", strict=false)\n", dup_net.replace('"', "\\\"").replace('\n', " "));
        let out = eval_script(&mut st_nl, &loose_call, &mut hooks).unwrap();
        let sig_pads = &st_nl.nets["SIG"].pads;
        assert_eq!(sig_pads.len(), 3, "SIG must merge R1.1 + R2.1 + R3.1 without duplicates: {:?}", sig_pads);
        assert!(sig_pads.contains(&PadRef::new("R1", "1")));
        assert!(sig_pads.contains(&PadRef::new("R2", "1")));
        assert!(sig_pads.contains(&PadRef::new("R3", "1")));
        assert!(out.notes.iter().any(|n| n.contains("duplicate net 'SIG'")));
        assert!(out.notes.iter().any(|n| n.contains("conflicts across nets")));

        // 4. panelize(style="vscore") rejects rounded corners, shatter gaps, and overhanging connectors
        for bad_panel in [
            "board(30, 20, corner_radius=2)\npanelize(cols=2, rows=2, style=\"vscore\")\n",
            "board(30, 20)\npanelize(cols=2, rows=2, style=\"vscore\", gap=1.0)\n",
            "board(30, 20)\nJ_USB = usb_c(\"16p_m12\") | edge(\"west\", inset=0)\npanelize(cols=2, rows=1, rail=0, gap=0, style=\"vscore\")\n",
        ] {
            let mut st_p = BoardState::new();
            assert!(
                eval_script(&mut st_p, bad_panel, &mut hooks).is_err(),
                "expected panelize VScore error for:\n{}",
                bad_panel
            );
        }

        // 5. modules/std/usbc_5v.trc evaluates cleanly with U_ESD at gap=4.5 (zero courtyard overlap)
        let mut st_usb = BoardState::new();
        let usbc_mod = include_str!("../../../modules/std/usbc_5v.trc");
        let full_src = format!("board(45, 30)\n{}\n", usbc_mod);
        eval_script(&mut st_usb, &full_src, &mut hooks).unwrap();
        let cy_esd = st_usb.components["U_ESD"].world_courtyard_bbox();
        for other in ["J_USB", "R_CC1", "R_CC2"] {
            let cy_o = st_usb.components[other].world_courtyard_bbox();
            assert!(
                !cy_esd.intersects(&cy_o),
                "U_ESD courtyard {:?} must not overlap {} courtyard {:?}",
                cy_esd,
                other,
                cy_o
            );
        }
    }

    #[test]
    fn test_r4_class_floor_downgrade_protection_and_explicit_rot_zero_lock() {
        let mut hooks = NoopHooks;
        let mut st = BoardState::new();
        eval_script(
            &mut st,
            r#"
board(50, 40)
R1 = res("0603", "10k") | at(10, 15)
R2 = res("0603", "10k") | at(20, 15)
net("HV_ZERO", [R1.1, R2.1]) | class(voltage=250) | class(voltage=0) | class(clearance=0.2)
net("HV_COAT_DOWN", [R1.2, R2.2]) | class(voltage=250) | class(voltage=250, coated=true) | class(clearance=0.2)
net("HV_COAT_UP", [R1.1]) | class(voltage=250, coated=true) | class(voltage=250, coated=false)
net("HI_CUR", [R2.1]) | class(current=4.0) | class(width=0.15)
net("HI_CUR_ZERO", [R2.2]) | class(current=4.0) | class(current=0) | class(width=0.15)
net("HI_CUR_TR20", [R1.2]) | class(current=4.0, temp_rise=20.0) | class(width=0.15)
J_A = usb_c("16p_m12") | edge("north", inset=0) | rot(0)
J_B = usb_c("16p_m12") | rot(360) | edge("east", inset=0)
"#,
            &mut hooks,
        )
        .unwrap();

        // Voltage downgrade & coated downgrade bypasses blocked
        assert_eq!(st.nets["HV_ZERO"].class.voltage_mv, Some(250_000));
        assert_eq!(st.nets["HV_ZERO"].class.clearance_nm, Some(1_250_000));
        assert_eq!(st.nets["HV_COAT_DOWN"].class.voltage_mv, Some(250_000));
        assert_eq!(st.nets["HV_COAT_DOWN"].class.voltage_coated_warn_v, None);
        assert_eq!(st.nets["HV_COAT_DOWN"].class.clearance_nm, Some(1_250_000));
        // Upgrading coated -> uncoated clears warning and raises clearance to 1.25 mm
        assert_eq!(st.nets["HV_COAT_UP"].class.voltage_coated_warn_v, None);
        assert_eq!(st.nets["HV_COAT_UP"].class.clearance_nm, Some(1_250_000));

        // Current IPC-2152 min width floor enforced against subsequent width=0.15 and current=0
        let w4_10 = ipc2152_width_nm(4.0, 1, 10.0).unwrap();
        let w4_20 = ipc2152_width_nm(4.0, 1, 20.0).unwrap();
        assert!(w4_10 > 1_000_000 && w4_20 < w4_10);
        assert_eq!(st.nets["HI_CUR"].class.width_nm, Some(w4_10));
        assert_eq!(st.nets["HI_CUR_ZERO"].class.current_ma, Some(4_000));
        assert_eq!(st.nets["HI_CUR_ZERO"].class.width_nm, Some(w4_10));
        assert_eq!(st.nets["HI_CUR_TR20"].class.width_nm, Some(w4_20));

        // Explicit rot(0) and rot(360) must NOT be overwritten by edge() auto-rotation
        assert_eq!(st.components["J_A"].rot_mdeg, 0, "edge('north') | rot(0) must stay 0");
        assert_eq!(st.components["J_B"].rot_mdeg, 0, "rot(360) | edge('east') must stay 0");
    }

    #[test]
    fn test_r5_eval_memory_bombs_and_tuple_cap() {
        let mut hooks = NoopHooks;
        let mut st = BoardState::new();

        // Tuple doubling bomb: t0=1; t1=(t0,t0); ... t20=(t19,t19)
        let mut bomb_tuple = String::from("t0 = 1\n");
        for i in 1..=20 {
            bomb_tuple.push_str(&format!("t{} = (t{}, t{})\n", i, i - 1, i - 1));
        }
        let t0 = std::time::Instant::now();
        let err = eval_script(&mut st, &bomb_tuple, &mut hooks).unwrap_err();
        let dt = t0.elapsed();
        assert!(
            err.msg.contains("expression memory/value budget exceeded"),
            "expected budget error, got: {}",
            err.msg
        );
        assert!(dt.as_millis() < 200, "tuple bomb took too long: {:?}", dt);

        // Listcomp string amplification bomb: a = [s64k for i in range(512)]; b = [a for i in range(64)]
        let s64k = "A".repeat(65_536);
        let bomb_str = format!(
            "s = \"{}\"\na = [s for i in range(512)]\nb = [a for i in range(64)]\n",
            s64k
        );
        let mut st2 = BoardState::new();
        let t1 = std::time::Instant::now();
        let err2 = eval_script(&mut st2, &bomb_str, &mut hooks).unwrap_err();
        let dt2 = t1.elapsed();
        assert!(
            err2.msg.contains("expression memory/value budget exceeded"),
            "expected budget error for listcomp bomb, got: {}",
            err2.msg
        );
        assert!(dt2.as_millis() < 200, "listcomp bomb took too long: {:?}", dt2);

        // Tuple arity cap at MAX_LIST_LEN
        let big_tuple = format!("x = ({})", vec!["1"; MAX_LIST_LEN + 1].join(","));
        let mut st3 = BoardState::new();
        let err3 = eval_script(&mut st3, &big_tuple, &mut hooks).unwrap_err();
        assert!(
            err3.msg.contains("tuple length exceeds"),
            "expected tuple arity cap error, got: {}",
            err3.msg
        );
    }

    #[test]
    fn test_r5_modules_tmp_var_merge_and_canonical_dedup() {
        struct ModHooks {
            loads: usize,
            modules: BTreeMap<String, String>,
        }
        impl EvalHooks for ModHooks {
            fn autoroute(&mut self, _: &mut BoardState, _: RouteConfig) -> Result<String, CoreError> {
                Ok(String::new())
            }
            fn materialize_pours(&mut self, _: &mut BoardState) -> Result<(), CoreError> {
                Ok(())
            }
            fn stitch_vias(&mut self, _: &mut BoardState, _: StitchConfig) -> Result<usize, CoreError> {
                Ok(0)
            }
            fn verify(&mut self, _: &mut BoardState) -> Result<tracera_core::VerifyReport, CoreError> {
                Ok(Default::default())
            }
            fn load_module(&mut self, spec: &str) -> Result<String, CoreError> {
                self.loads += 1;
                let norm = spec
                    .trim_start_matches("import:")
                    .replace("./", "")
                    .replace("sub/x/../", "sub/");
                let key = if spec.starts_with("import:") {
                    format!("import:{}", norm)
                } else {
                    spec.to_string()
                };
                self.modules
                    .get(&key)
                    .cloned()
                    .ok_or_else(|| CoreError::new(format!("missing {}", spec)))
            }
        }

        let mut modules = BTreeMap::new();
        modules.insert(
            "import:sub/a.trc".into(),
            "_m_tmp = 42\nR_A = res(\"0603\", \"10k\") | at(10, 10)\nnet(\"GND\", [R_A.2])\nimport(\"./sub/b.trc\")\n".into(),
        );
        modules.insert(
            "import:sub/b.trc".into(),
            "R_B = res(\"0603\", \"10k\") | at(15, 10)\nnet(\"GND\", [R_B.2, R_A.2])\n".into(),
        );
        // Cycle disguised with `./` and `sub/x/../`
        modules.insert("import:cyc.trc".into(), "import(\"./cyc.trc\")\n".into());

        let mut hooks = ModHooks { loads: 0, modules };
        let mut st = BoardState::new();
        eval_script(
            &mut st,
            "board(40, 30)\n_top = 1\nR0 = res(\"0603\", \"10k\") | at(5, 10)\nnet(\"GND\", [R0.2])\nimport(\"sub/a.trc\")\nimport(\"./sub/x/../a.trc\")\n",
            &mut hooks,
        )
        .unwrap();

        // Canonical dedup: sub/a.trc and ./sub/x/../a.trc only load once (+ sub/b.trc = 2 total loads).
        assert_eq!(hooks.loads, 2, "canonical dedup must load each module once");
        // Multi-module net() merge keeps R0.2, R_A.2, R_B.2 deduplicated!
        let gnd = &st.nets["GND"].pads;
        assert_eq!(gnd.len(), 3, "expected 3 merged GND pads, got {:?}", gnd);
        assert!(gnd.contains(&PadRef::new("R0", "2")));
        assert!(gnd.contains(&PadRef::new("R_A", "2")));
        assert!(gnd.contains(&PadRef::new("R_B", "2")));

        // Canonical cycle detection catches import("cyc.trc") -> import("./cyc.trc").
        let mut st_cyc = BoardState::new();
        let err_cyc = eval_script(&mut st_cyc, "import(\"cyc.trc\")\n", &mut hooks).unwrap_err();
        assert!(err_cyc.msg.contains("circular"), "got: {}", err_cyc.msg);

        // use()/import() inside def body and listcomp still rejected.
        let mut st_def = BoardState::new();
        assert!(eval_script(&mut st_def, "def f() = import(\"cyc.trc\")\nf()\n", &mut hooks).is_err());
        let mut st_lc = BoardState::new();
        assert!(eval_script(&mut st_lc, "x = [import(\"cyc.trc\") for i in range(1)]\n", &mut hooks).is_err());
    }

    #[test]
    fn test_r5_remove_net_remove_overwrite_keepouts_and_rot_persistence() {
        let mut hooks = NoopHooks;
        let mut st = BoardState::new();
        eval_script(
            &mut st,
            r#"
board(50, 40) | mount_holes(dia=3.2, head_dia=5.6, inset=3.5, corners=["nw"])
U1 = soic(8) | at(25, 20)
R1 = res("0603", "10k") | at(10, 10)
R2 = res("0603", "10k") | at(20, 10)
R3 = res("0603", "10k") | at(30, 10)
net("SIG", [R1.1, R2.1, R3.1])
net("PAIR", [R1.2, R2.2])
net("DELME", [R3.2])
pour("DELME", layer="bottom")
diff_pair("DELME", "SIG")
diff_pair("SIG", "DELME")
keepout(4, 4, at=(25, 20), layers="top", copper=false, pour=true, name="ant", owner="U1")
"#,
            &mut hooks,
        )
        .unwrap();

        // Symmetric diff_pair deduplication left only 1 entry.
        assert_eq!(st.diff_pairs.len(), 1);
        // keepout(..., name, owner, pour) preserved independently of copper=false.
        let ant = st.keepouts.iter().find(|k| k.label == "ant").unwrap();
        assert_eq!(ant.owner_ref.as_deref(), Some("U1"));
        assert!(!ant.block_copper);
        assert!(ant.block_pour);
        // mount_holes set owner_ref to the hole refdes.
        let hole_ref = st.components.keys().find(|k| k.starts_with("H_NW_")).unwrap().clone();
        assert!(st.keepouts.iter().any(|k| k.owner_ref.as_deref() == Some(hole_ref.as_str())));

        // Rename U1 -> U9 updates keepout.owner_ref; removing U9 prunes the keepout.
        eval_script(&mut st, "U1 | ref(\"U9\")\n", &mut hooks).unwrap();
        assert!(st.keepouts.iter().any(|k| k.label == "ant" && k.owner_ref.as_deref() == Some("U9")));
        eval_script(&mut st, "remove(U9)\n", &mut hooks).unwrap();
        assert!(!st.keepouts.iter().any(|k| k.label == "ant"));
        // Removing mount hole prunes its screw-head keepout.
        eval_script(&mut st, &format!("remove({})\n", hole_ref), &mut hooks).unwrap();
        assert!(!st.keepouts.iter().any(|k| k.owner_ref.as_deref() == Some(hole_ref.as_str())));

        // Add Manual multi-segment + via branch to R3.1 and surviving R1.1 <-> R2.1 route on SIG,
        // plus Manual route on PAIR (which will drop to 1 pad).
        let p_r1_1 = st.resolve_pad(&PadRef::new("R1", "1")).unwrap().2;
        let p_r2_1 = st.resolve_pad(&PadRef::new("R2", "1")).unwrap().2;
        let p_r3_1 = st.resolve_pad(&PadRef::new("R3", "1")).unwrap().2;
        let p_r1_2 = st.resolve_pad(&PadRef::new("R1", "2")).unwrap().2;
        let p_r2_2 = st.resolve_pad(&PadRef::new("R2", "2")).unwrap().2;
        let mid_junc = Pt::new(p_r2_1.x, p_r2_1.y + 3_000_000);
        let stub_bend = Pt::new(p_r3_1.x, p_r2_1.y + 3_000_000);
        Arc::make_mut(&mut st.tracks).extend([
            TrackSegment { layer: Layer::Top, a: p_r1_1, b: p_r2_1, width_nm: 200_000, net: "SIG".into(), origin: CopperOrigin::Manual(None), locked: true },
            TrackSegment { layer: Layer::Top, a: p_r2_1, b: mid_junc, width_nm: 200_000, net: "SIG".into(), origin: CopperOrigin::Manual(None), locked: true },
            TrackSegment { layer: Layer::Bottom, a: mid_junc, b: stub_bend, width_nm: 200_000, net: "SIG".into(), origin: CopperOrigin::Manual(None), locked: true },
            TrackSegment { layer: Layer::Bottom, a: stub_bend, b: p_r3_1, width_nm: 200_000, net: "SIG".into(), origin: CopperOrigin::Manual(None), locked: true },
            TrackSegment { layer: Layer::Top, a: p_r1_2, b: p_r2_2, width_nm: 200_000, net: "PAIR".into(), origin: CopperOrigin::Manual(None), locked: true },
        ]);
        Arc::make_mut(&mut st.vias).push(Via::through(mid_junc, 300_000, 600_000, "SIG".into(), CopperOrigin::Manual(None)));

        // Turn-2 net() overwrite removing R3.1 strips entire multi-layer dead-end stub branch (tracks + via)
        // while keeping R1.1 <-> R2.1 intact!
        eval_script(&mut st, "net(\"SIG\", [R1.1, R2.1])\n", &mut hooks).unwrap();
        assert_eq!(st.tracks.iter().filter(|t| t.net == "SIG").count(), 1);
        assert_eq!(st.vias.iter().filter(|v| v.net == "SIG").count(), 0);

        // net_remove dropping PAIR to 1 pad prunes even CopperOrigin::Manual singleton track.
        eval_script(&mut st, "net_remove(\"PAIR\", [R2.2])\n", &mut hooks).unwrap();
        assert_eq!(st.tracks.iter().filter(|t| t.net == "PAIR").count(), 0);

        // net_remove emptying DELME deletes net, plane_intents, and diff_pairs.
        eval_script(&mut st, "net_remove(\"DELME\", [R3.2])\n", &mut hooks).unwrap();
        assert!(!st.nets.contains_key("DELME"));
        assert!(st.plane_intents.iter().all(|p| p.net != "DELME"));
        assert!(st.diff_pairs.is_empty());

        // explicit_rot_refs persists on BoardState across turns & protects near() auto_orient_passive!
        let mut st_rot = BoardState::new();
        eval_script(
            &mut st_rot,
            "board(40, 30)\nU1 = soic(8) | at(20, 15)\nR1 = res(\"0603\", \"10k\") | rot(0)\nnet(\"S\", [U1.1, R1.2])\n",
            &mut hooks,
        )
        .unwrap();
        assert!(st_rot.explicit_rot_refs.contains("R1"));
        let snap = st_rot.clone();
        eval_script(&mut st_rot, "R1 | near(U1.1, side=\"east\")\n", &mut hooks).unwrap();
        assert_eq!(st_rot.components["R1"].rot_mdeg, 0, "explicit rot(0) must survive Turn-2 near() auto_orient_passive");
        // Snapshot rollback also restores explicit_rot_refs cleanly.
        assert!(snap.explicit_rot_refs.contains("R1"));
    }

    #[test]
    fn test_r5_delta_unroute_guard_class_fixes_shadowing_label_and_paste_only_pad() {
        struct DeltaHooks(String);
        impl EvalHooks for DeltaHooks {
            fn autoroute(&mut self, _: &mut BoardState, _: RouteConfig) -> Result<String, CoreError> {
                Ok(String::new())
            }
            fn materialize_pours(&mut self, _: &mut BoardState) -> Result<(), CoreError> {
                Ok(())
            }
            fn stitch_vias(&mut self, _: &mut BoardState, _: StitchConfig) -> Result<usize, CoreError> {
                Ok(0)
            }
            fn verify(&mut self, _: &mut BoardState) -> Result<tracera_core::VerifyReport, CoreError> {
                Ok(Default::default())
            }
            fn apply_plugin_transform(
                &mut self,
                _: &BoardState,
                _: &str,
                _: &Json,
            ) -> Result<tracera_core::TransformOutput, CoreError> {
                Ok(tracera_core::TransformOutput {
                    trc_delta: self.0.clone(),
                    notes: vec![],
                })
            }
        }

        let mut st = BoardState::new();
        let mut noop = NoopHooks;
        let script = "board(50, 40)\n\
             R1 = res(\"0603\", \"10k\") | at(10, 10)\n\
             R2 = res(\"0603\", \"10k\") | at(20, 10)\n\
             net(\"A\", [R1.1, R2.1]) | class(current=4.0) | class(width=0.15, temp_rise=100.0)\n\
             net(\"B\", [R1.2, R2.2]) | class(voltage=250, coated=true) | class(voltage=100, coated=false)\n\
             label(\"HI\x07\x7f\", at=(5, 5))\n\
             U_PASTE = custom_footprint(\"ESP_EP\", [\n\
               pad(\"EP\", at=(0, 0), size=(3.9, 3.9), paste=false),\n\
               pad(\"PA1\", at=(-1, -1), size=(0, 0), copper=false, paste_apertures=[(-0.5, -0.5, 0.5, 0.5)]),\n\
               pad(\"PA2\", at=(1, 1), size=(1.0, 1.0), paste_apertures=[(-0.4, -0.4, 0.4, 0.4), (-0.2, 0.1, 0.2, 0.4)])\n\
             ]) | at(30, 20)\n";
        eval_script(&mut st, script, &mut noop).unwrap();

        // R5-A P2-1: class(width=..., temp_rise=...) stays monotonic >= prev_width_nm.
        let w4_10 = ipc2152_width_nm(4.0, 1, 10.0).unwrap();
        assert_eq!(st.nets["A"].class.width_nm, Some(w4_10));
        // R5-A P2-2: coated=false after coated=true re-floors with uncoated max_v and clears warning.
        assert_eq!(st.nets["B"].class.voltage_coated_warn_v, None);
        assert_eq!(
            st.nets["B"].class.clearance_nm,
            Some(ipc2221_clearance_nm(250.0, false).unwrap())
        );
        // R5-C P1-5: label() strips control chars including DEL.
        assert_eq!(st.labels[0].text, "HI");
        // Paste-only pad & explicit paste_apertures round-trip cleanly.
        let u = &st.components["U_PASTE"];
        assert!(u.pads.iter().find(|p| p.id == "EP").unwrap().paste_apertures.is_empty());
        let pa1 = u.pads.iter().find(|p| p.id == "PA1").unwrap();
        assert!(!pa1.has_copper());
        assert_eq!(pa1.paste_apertures.len(), 1);
        assert_eq!(pa1.paste_apertures[0], RectNm::new(-500_000, -500_000, 500_000, 500_000));
        let pa2 = u.pads.iter().find(|p| p.id == "PA2").unwrap();
        assert!(pa2.has_copper());
        assert_eq!(pa2.paste_apertures.len(), 2);

        // R5-D P2-3: scalar assignment shadowing existing component refdes rejected.
        let err_shadow = eval_script(&mut st, "R1 = 123\n", &mut noop).unwrap_err();
        assert!(err_shadow.msg.contains("shadows existing component refdes"), "got: {}", err_shadow.msg);

        // R5-C P1-3: wildcard unroute(include_locked=true) rejected inside trc_delta; explicit net allowed.
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(10_000_000, 10_000_000),
            b: Pt::new(20_000_000, 10_000_000),
            width_nm: 200_000,
            net: "B".into(),
            origin: CopperOrigin::Manual(None),
            locked: true,
        });
        let mut wild_hooks = DeltaHooks("unroute(include_locked=true)\n".into());
        let err_wild = eval_script(&mut st, "plugin(\"p\")\n", &mut wild_hooks).unwrap_err();
        assert!(err_wild.msg.contains("explicit net name"), "got: {}", err_wild.msg);
        assert_eq!(st.tracks.len(), 1);

        let mut net_hooks = DeltaHooks("unroute(\"B\", include_locked=true)\n".into());
        eval_script(&mut st, "plugin(\"p\")\n", &mut net_hooks).unwrap();
        assert_eq!(st.tracks.len(), 0);
    }

    #[test]
    fn test_r6_turn2_near_preserves_explicit_rot90() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut st,
            "board(50, 40)\n\
             U1 = soic(8) | at(25, 20)\n\
             C1 = cap(\"0402\", \"100nF\") | rot(90) | near(U1.1)\n\
             net(\"VCC\", [U1.1, C1.1])\n\
             net(\"GND\", [U1.2, C1.2])\n",
            &mut hooks,
        )
        .unwrap();
        assert!(st.explicit_rot_refs.contains("C1"));
        assert_eq!(
            st.components["C1"].rot_mdeg, 90_000,
            "Turn-1 explicit rot(90) | near() must stay at 90 deg"
        );

        // Turn-2 `C1 | near(...)` must NOT wipe the explicit Turn-1 rot(90) back to 0 deg.
        eval_script(&mut st, "C1 | near(U1.2, side=\"east\")\n", &mut hooks).unwrap();
        assert_eq!(
            st.components["C1"].rot_mdeg, 90_000,
            "Turn-2 near() must preserve explicit rot(90)"
        );
    }

    #[test]
    fn test_r6_lqfp_default_jedec_body_sizes() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut st,
            "board(120, 80)\n\
             U48 = lqfp(48) | at(15, 20)\n\
             U64 = lqfp(64) | at(35, 20)\n\
             U80 = lqfp(80) | at(58, 20)\n\
             U100 = lqfp(100) | at(85, 20)\n\
             U144 = lqfp(144) | at(35, 55)\n\
             U64_CUSTOM = lqfp(64, body=12.0) | at(85, 55)\n",
            &mut hooks,
        )
        .unwrap();

        assert_eq!(st.components["U48"].pads.len(), 48);
        assert_eq!(st.components["U48"].body.width(), 7_000_000);
        assert_eq!(st.components["U64"].pads.len(), 64);
        assert_eq!(st.components["U64"].body.width(), 10_000_000);
        assert_eq!(st.components["U80"].pads.len(), 80);
        assert_eq!(st.components["U80"].body.width(), 12_000_000);
        assert_eq!(st.components["U100"].pads.len(), 100);
        assert_eq!(st.components["U100"].body.width(), 14_000_000);
        assert_eq!(st.components["U144"].pads.len(), 144);
        assert_eq!(st.components["U144"].body.width(), 20_000_000);
        assert_eq!(st.components["U64_CUSTOM"].body.width(), 12_000_000);
    }

    struct TestTraceHooks {
        trace: tracera_core::TraceRecorder,
    }

    impl TestTraceHooks {
        fn new() -> Self {
            Self {
                trace: tracera_core::TraceRecorder::new(),
            }
        }
    }

    impl EvalHooks for TestTraceHooks {
        fn autoroute(
            &mut self,
            state: &mut BoardState,
            cfg: RouteConfig,
        ) -> Result<String, CoreError> {
            NoopHooks.autoroute(state, cfg)
        }
        fn materialize_pours(&mut self, state: &mut BoardState) -> Result<(), CoreError> {
            NoopHooks.materialize_pours(state)
        }
        fn stitch_vias(
            &mut self,
            state: &mut BoardState,
            cfg: StitchConfig,
        ) -> Result<usize, CoreError> {
            NoopHooks.stitch_vias(state, cfg)
        }
        fn verify(&mut self, state: &mut BoardState) -> Result<tracera_core::VerifyReport, CoreError> {
            NoopHooks.verify(state)
        }
        fn trace(&mut self) -> Option<&mut tracera_core::TraceRecorder> {
            Some(&mut self.trace)
        }
    }

    #[test]
    fn test_trace_eval_and_placer_events_and_parity() {
        let script1 = "\
board(40, 30)
U1 = soic(8, unused=\"nc\") | at(\"center\")
R1 = res(\"0603\", \"10k\") | at(10, 10)
R2 = res(\"0603\", \"10k\") | at(10, 10)
R3 = res(\"0603\", \"10k\") | at(0.1, 15)
keepout(6, 6, at=(30, 15))
R4 = res(\"0603\", \"10k\") | at(30, 15)
net(\"SIG1\", [U1.1, R1.1, R2.1]) | class(width=0.3)
legalize()
R5 = res(\"0603\", \"1k\")
net(\"SIG2\", [U1.2, R5.1])
autoplace()
";
        let script2 = "\
R1 | at(12, 12)
R1 | rot(90)
R1 | value(\"4.7k\")
R1 | dnp()
remove(R2)
";

        let mut st_off = BoardState::new();
        let mut noop = NoopHooks;
        eval_script(&mut st_off, script1, &mut noop).unwrap();
        eval_script(&mut st_off, script2, &mut noop).unwrap();

        let mut st_on = BoardState::new();
        let mut th = TestTraceHooks::new();
        eval_script(&mut st_on, script1, &mut th).unwrap();
        assert_eq!(th.trace.current_line(), None);
        eval_script(&mut st_on, script2, &mut th).unwrap();
        assert_eq!(th.trace.current_line(), None);

        // Recording ON vs OFF must produce 100% identical BoardState.
        assert_eq!(st_on.outline, st_off.outline);
        assert_eq!(st_on.components, st_off.components);
        assert_eq!(st_on.nets, st_off.nets);
        assert_eq!(st_on.placement_dag, st_off.placement_dag);
        assert_eq!(st_on.placement_dirty, st_off.placement_dirty);
        assert_eq!(st_on.explicit_rot_refs, st_off.explicit_rot_refs);
        assert_eq!(st_on.keepouts, st_off.keepouts);
        assert_eq!(st_on.labels, st_off.labels);
        assert_eq!(
            tracera_core::board_to_ir_json_string(&st_on, false),
            tracera_core::board_to_ir_json_string(&st_off, false),
        );

        let events: Vec<Json> = th
            .trace
            .to_jsonl()
            .lines()
            .map(|l| tracera_core::json::parse_json(l).expect("valid trace json"))
            .collect();

        let has = |t: &str, line: Option<i64>| {
            events.iter().any(|e| {
                e.get("t").and_then(Json::as_str) == Some(t)
                    && line.is_none_or(|ln| e.get("line").and_then(Json::as_i64) == Some(ln))
            })
        };
        let has_move = |why: &str, line: Option<i64>| {
            events.iter().any(|e| {
                e.get("t").and_then(Json::as_str) == Some("move")
                    && e.get("why").and_then(Json::as_str) == Some(why)
                    && line.is_none_or(|ln| e.get("line").and_then(Json::as_i64) == Some(ln))
            })
        };

        assert!(has("board", Some(1)), "expected board event on line 1");
        assert!(has("part", Some(2)), "expected U1 part event on line 2");
        assert!(has("net", Some(8)), "expected SIG1 net event on line 8");
        assert!(has_move("place", Some(9)), "expected place move for U1 on legalize line 9");
        assert!(has_move("legalize", Some(9)), "expected legalize move for R1/R2 on line 9");
        assert!(has_move("edge_clamp", Some(9)), "expected edge_clamp move for R3 on line 9");
        assert!(has_move("keepout", Some(9)), "expected keepout move for R4 on line 9");
        assert!(has_move("optimize", Some(12)), "expected optimize move for R5 on autoplace line 12");
        assert!(has_move("place", Some(1)), "expected Turn-2 R1 | at() move on line 1");
        assert!(has_move("place", Some(2)), "expected Turn-2 R1 | rot() move on line 2");
        assert!(has("part", Some(3)), "expected Turn-2 R1 | value() part on line 3");
        assert!(has("part", Some(4)), "expected Turn-2 R1 | dnp() part on line 4");
        assert!(
            events.iter().any(|e| {
                e.get("t").and_then(Json::as_str) == Some("gone")
                    && e.get("ref").and_then(Json::as_str) == Some("R2")
                    && e.get("line").and_then(Json::as_i64) == Some(5)
            }),
            "expected gone event for R2 on Turn-2 line 5"
        );

        // Replay parity: every move must have continuous (from -> to, rot_from -> rot_to)
        // and final replayed poses must match st_on.components exactly.
        let mut replayed: BTreeMap<String, (Pt, i32)> = BTreeMap::new();
        for ev in &events {
            let t = ev.get("t").and_then(Json::as_str).unwrap();
            match t {
                "part" => {
                    let r = ev.get("refdes").and_then(Json::as_str).unwrap().to_string();
                    let pos = ev.get("pos").and_then(Json::as_arr).unwrap();
                    let pt = Pt::new(pos[0].as_i64().unwrap(), pos[1].as_i64().unwrap());
                    let rot = ev.get("rot_mdeg").and_then(Json::as_i64).unwrap() as i32;
                    replayed.insert(r, (pt, rot));
                }
                "move" => {
                    let r = ev.get("ref").and_then(Json::as_str).unwrap();
                    let f = ev.get("from").and_then(Json::as_arr).unwrap();
                    let to = ev.get("to").and_then(Json::as_arr).unwrap();
                    let from_pt = Pt::new(f[0].as_i64().unwrap(), f[1].as_i64().unwrap());
                    let to_pt = Pt::new(to[0].as_i64().unwrap(), to[1].as_i64().unwrap());
                    let rf = ev.get("rot_from").and_then(Json::as_i64).unwrap() as i32;
                    let rt = ev.get("rot_to").and_then(Json::as_i64).unwrap() as i32;
                    assert!(
                        from_pt != to_pt || rf != rt,
                        "no-op move emitted for {}",
                        r
                    );
                    let cur = replayed.get_mut(r).expect("move for unknown part");
                    assert_eq!(
                        *cur,
                        (from_pt, rf),
                        "move discontinuity for {}: expected {:?}, got {:?}",
                        r,
                        *cur,
                        (from_pt, rf)
                    );
                    *cur = (to_pt, rt);
                }
                "gone" => {
                    let r = ev.get("ref").and_then(Json::as_str).unwrap();
                    replayed.remove(r);
                }
                _ => {}
            }
        }
        assert_eq!(replayed.len(), st_on.components.len());
        for (refdes, comp) in st_on.components.iter() {
            assert_eq!(
                replayed.get(refdes),
                Some(&(comp.pos, comp.rot_mdeg)),
                "replayed pose mismatch for {}",
                refdes
            );
        }
    }

    #[test]
    fn test_trace_direct_placer_traced_and_rename_parity() {
        let src = "\
board(40, 30) | corner_radius(2.0)
U1 = soic(8, unused=\"nc\") | at(20, 15)
R1 = res(\"0603\", \"10k\") | at(20, 15)
R2 = res(\"0603\", \"10k\")
net(\"N1\", [U1.1, R1.1, R2.1])
";
        let mut st_off = BoardState::new();
        eval_script(&mut st_off, src, &mut NoopHooks).unwrap();
        crate::placer::legalize(&mut st_off).unwrap();
        crate::placer::optimize_placement(&mut st_off, &[]).unwrap();
        eval_script(&mut st_off, "R1 | ref(\"R10\")\n", &mut NoopHooks).unwrap();

        let mut st_on = BoardState::new();
        let mut th = TestTraceHooks::new();
        eval_script(&mut st_on, src, &mut th).unwrap();
        crate::placer::legalize_traced(&mut st_on, Some(&mut th.trace)).unwrap();
        crate::placer::optimize_placement_traced(&mut st_on, &[], Some(&mut th.trace)).unwrap();
        eval_script(&mut st_on, "R1 | ref(\"R10\")\n", &mut th).unwrap();

        assert_eq!(
            tracera_core::board_to_ir_json_string(&st_on, false),
            tracera_core::board_to_ir_json_string(&st_off, false),
        );
        let events: Vec<Json> = th
            .trace
            .to_jsonl()
            .lines()
            .map(|l| tracera_core::json::parse_json(l).expect("valid trace json"))
            .collect();
        assert!(events.iter().any(|e| {
            e.get("t").and_then(Json::as_str) == Some("gone")
                && e.get("ref").and_then(Json::as_str) == Some("R1")
                && e.get("line").and_then(Json::as_i64) == Some(1)
        }));
        assert!(events.iter().any(|e| {
            e.get("t").and_then(Json::as_str) == Some("part")
                && e.get("refdes").and_then(Json::as_str) == Some("R10")
                && e.get("line").and_then(Json::as_i64) == Some(1)
        }));
    }

    #[test]
    fn test_finding3_waive_pipe_and_tightened_unused_nc() {
        let src = r#"
board(50, 30)
D1 = led("0603", "red") | waive("led_resistor", "LED_POLARITY") | at(8, 8)
U1 = qfn(16, pitch=0.5, body=3.0, epad=1.6, unused="nc")
  | pins(1="VDD", 2="VSS", 3="NRST", 4="BOOT0", 5="USB_DP", 6="VDDA", 7="VCAP1", 8="SWDIO", 9="SWCLK")
  | at(25, 15)
U2 = custom_footprint("CTRL_IC", [
  pad("VDD", (-3, 0), (0.6, 0.6)),
  pad("GND", (-2, 0), (0.6, 0.6)),
  pad("NRST", (-1, 0), (0.6, 0.6)),
  pad("BOOT0", (0, 0), (0.6, 0.6)),
  pad("VCAP", (1, 0), (0.6, 0.6)),
  pad("SWDIO", (2, 0), (0.6, 0.6)),
  pad("GPIO1", (3, 0), (0.6, 0.6)),
]) | at(40, 15) | unused_nc()
net("3V3", [U1.VDD, U2.VDD, D1.A]) | power_source()
net("GND", [U1.VSS, U2.GND, D1.K])
"#;
        let mut st = BoardState::new();
        eval_script(&mut st, src, &mut NoopHooks).unwrap();

        // 1. | waive(...) stores lowercased check codes
        let d1 = &st.components["D1"];
        assert!(d1.waived_checks.contains("led_resistor"));
        assert!(d1.waived_checks.contains("led_polarity"));

        // 2. QFN with explicit | pins(...): NONE of user-named pads 1..=9 nor epad may be auto-NC'd,
        //    while unnamed numeric pads 10..=16 ARE auto-NC'd!
        let u1 = &st.components["U1"];
        for pid in ["1", "2", "3", "4", "5", "6", "7", "8", "9", "epad"] {
            assert!(
                !u1.nc_pads.contains(pid),
                "user-named/critical/power pad {pid} must NEVER be auto-NC'd: {:?}",
                u1.nc_pads
            );
        }
        for pid in ["10", "11", "12", "13", "14", "15", "16"] {
            assert!(
                u1.nc_pads.contains(pid),
                "unnamed numeric pad {pid} should be auto-NC'd: {:?}",
                u1.nc_pads
            );
        }

        // 3. Custom footprint: critical control pins (NRST, BOOT0, VCAP, SWDIO) NEVER auto-NC'd; GPIO1 IS!
        let u2 = &st.components["U2"];
        assert!(u2.nc_pads.contains("GPIO1"));
        for pid in ["VDD", "GND", "NRST", "BOOT0", "VCAP", "SWDIO"] {
            assert!(
                !u2.nc_pads.contains(pid),
                "critical/power pad {pid} must NEVER be auto-NC'd"
            );
        }
    }

    #[test]
    fn test_hostile_b_p0_waive_validation_and_explicit_nc_guard() {
        // 1. Unknown/typo waive() code must return a clear CoreError
        let mut st = BoardState::new();
        let err = eval_script(
            &mut st,
            "D1 = led(\"0603\", \"red\") | waive(\"led_resistors\")\n",
            &mut NoopHooks,
        )
        .unwrap_err();
        assert!(
            err.to_string().contains("unknown waive() check code"),
            "expected unknown waive() code error, got: {err}"
        );

        // 2. Valid switch_short and gnd_return codes accepted
        let mut st_ok = BoardState::new();
        eval_script(
            &mut st_ok,
            "SW1 = tact_switch() | waive(\"switch_short\", \"gnd_return\")\n",
            &mut NoopHooks,
        )
        .unwrap();
        assert!(st_ok.components["SW1"].waived_checks.contains("switch_short"));
        assert!(st_ok.components["SW1"].waived_checks.contains("gnd_return"));

        // 3. Explicit | nc(...) on power/ground/reset/boot/vcap/vref/epad/SWD pads MUST be rejected!
        for bad_line in [
            "J1 = usb_c(\"16p_m12\") | nc([\"VBUS\"])\n",
            "J1 = usb_c(\"16p_m12\") | nc([\"GND\"])\n",
            "U1 = qfn(16, pitch=0.5, body=3.0, epad=1.6) | pins(1=\"VDD\", 2=\"NRST\", 3=\"BOOT0\", 4=\"SWDIO\", epad=\"GND\") | nc([\"VDD\"])\n",
            "U1 = qfn(16, pitch=0.5, body=3.0, epad=1.6) | pins(1=\"VDD\", 2=\"NRST\", 3=\"BOOT0\", 4=\"SWDIO\", epad=\"GND\") | nc([\"NRST\"])\n",
            "U1 = qfn(16, pitch=0.5, body=3.0, epad=1.6) | pins(1=\"VDD\", 2=\"NRST\", 3=\"BOOT0\", 4=\"SWDIO\", epad=\"GND\") | nc([\"BOOT0\"])\n",
            "U1 = qfn(16, pitch=0.5, body=3.0, epad=1.6) | pins(1=\"VDD\", 2=\"NRST\", 3=\"BOOT0\", 4=\"SWDIO\", epad=\"GND\") | nc([\"SWDIO\"])\n",
            "U1 = qfn(16, pitch=0.5, body=3.0, epad=1.6) | pins(1=\"VDD\", 2=\"NRST\", 3=\"BOOT0\", 4=\"SWDIO\", epad=\"GND\") | nc([\"epad\"])\n",
        ] {
            let mut st_nc = BoardState::new();
            let err_nc = eval_script(&mut st_nc, bad_line, &mut NoopHooks).unwrap_err();
            assert!(
                err_nc
                    .to_string()
                    .contains("cannot mark critical power/ground/control pin"),
                "expected nc() guard error for `{bad_line}`, got: {err_nc}"
            );
        }

        // 4. Explicit | nc(["SBU1", "SBU2"]) on USB-C remains allowed
        let mut st_sbu = BoardState::new();
        eval_script(
            &mut st_sbu,
            "J1 = usb_c(\"16p_m12\") | nc([\"SBU1\", \"SBU2\"])\n",
            &mut NoopHooks,
        )
        .unwrap();
        assert!(st_sbu.components["J1"].nc_pads.contains("A8"));
        assert!(st_sbu.components["J1"].nc_pads.contains("B8"));
    }
}
