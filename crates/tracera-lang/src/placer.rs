//! Constraint DAG cycle detection, topological placement solver, post-net
//! passive auto-orientation, and damped layer/keepout/overhang-aware legalizer (§5.2).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use tracera_core::{
    BoardState, CardinalDir, Component, CoreError, Keepout, KeepoutLayers, KeepoutShape, Layer,
    MoveWhy, PlacementConstraint, Pt, RectNm, TraceRecorder, MAX_LEGALIZE_ITERS,
};

/// Detect any cycle in `state.placement_dag` via deterministic 3-color DFS.
pub fn check_placement_cycles(dag: &BTreeMap<String, PlacementConstraint>) -> Result<(), CoreError> {
    // 0 = unvisited, 1 = visiting, 2 = visited (index-aligned to sorted `dag` keys)
    let keys: Vec<&str> = dag.keys().map(String::as_str).collect();
    let mut color: Vec<u8> = vec![0; keys.len()];
    let mut stack: Vec<&str> = Vec::new();

    fn dfs<'a>(
        idx: usize,
        keys: &[&'a str],
        dag: &'a BTreeMap<String, PlacementConstraint>,
        color: &mut [u8],
        stack: &mut Vec<&'a str>,
    ) -> Result<(), CoreError> {
        let node = keys[idx];
        color[idx] = 1;
        stack.push(node);
        if let Some(c) = dag.get(node) {
            for dep in c.dependencies() {
                if dep == node {
                    return Err(CoreError::new(format!(
                        "circular placement dependency: {} -> {}",
                        node, node
                    )));
                }
                if let Ok(didx) = keys.binary_search(&dep) {
                    match color[didx] {
                        1 => {
                            let start = stack.iter().position(|&s| s == dep).unwrap_or(0);
                            let mut cycle: Vec<&str> = stack[start..].to_vec();
                            cycle.push(dep);
                            return Err(CoreError::new(format!(
                                "circular placement dependency: {}",
                                cycle.join(" -> ")
                            )));
                        }
                        0 => dfs(didx, keys, dag, color, stack)?,
                        _ => {}
                    }
                }
            }
        }
        stack.pop();
        color[idx] = 2;
        Ok(())
    }

    for i in 0..keys.len() {
        if color[i] == 0 {
            dfs(i, &keys, dag, &mut color, &mut stack)?;
        }
    }
    Ok(())
}

/// Topological order of all nodes in `dag` (dependencies first).
fn topo_order(dag: &BTreeMap<String, PlacementConstraint>) -> Result<Vec<String>, CoreError> {
    check_placement_cycles(dag)?;
    let keys: Vec<&str> = dag.keys().map(String::as_str).collect();
    let mut visited: Vec<bool> = vec![false; keys.len()];
    let mut order: Vec<String> = Vec::with_capacity(keys.len());

    fn visit(
        idx: usize,
        keys: &[&str],
        dag: &BTreeMap<String, PlacementConstraint>,
        visited: &mut [bool],
        order: &mut Vec<String>,
    ) {
        if visited[idx] {
            return;
        }
        visited[idx] = true;
        let node = keys[idx];
        if let Some(c) = dag.get(node) {
            for dep in c.dependencies() {
                if let Ok(didx) = keys.binary_search(&dep) {
                    visit(didx, keys, dag, visited, order);
                }
            }
        }
        order.push(node.to_string());
    }

    for i in 0..keys.len() {
        visit(i, &keys, dag, &mut visited, &mut order);
    }
    Ok(order)
}

/// Compute all DAG nodes that depend (transitively) on any dirty node.
fn dirty_closure(
    dag: &BTreeMap<String, PlacementConstraint>,
    dirty: &BTreeSet<String>,
) -> BTreeSet<String> {
    let mut out = dirty.clone();
    loop {
        let mut added = false;
        for (k, c) in dag {
            if !out.contains(k) && c.dependencies().iter().any(|d| out.contains(*d)) {
                out.insert(k.clone());
                added = true;
            }
        }
        if !added {
            break;
        }
    }
    out
}

/// Resolve dirty placement constraints (or all constraints if `force_all`).
pub fn resolve_placement(state: &mut BoardState, force_all: bool) -> Result<(), CoreError> {
    resolve_placement_with_rot_locks(state, force_all, &BTreeSet::new())
}

/// Resolve dirty placement constraints while preserving explicit `| rot(...)` angles
/// (including `rot(0)` / `rot(360)`).
pub(crate) fn resolve_placement_with_rot_locks(
    state: &mut BoardState,
    force_all: bool,
    explicit_rot_refs: &BTreeSet<String>,
) -> Result<(), CoreError> {
    resolve_placement_with_rot_locks_traced(state, force_all, explicit_rot_refs, None)
}

/// Traced variant of [`resolve_placement_with_rot_locks`]; strictly observational when `trace` is `Some`.
#[inline(never)]
pub(crate) fn resolve_placement_with_rot_locks_traced(
    state: &mut BoardState,
    force_all: bool,
    explicit_rot_refs: &BTreeSet<String>,
    mut trace: Option<&mut TraceRecorder>,
) -> Result<(), CoreError> {
    let outline = state
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::new("board(...) must be declared before placement"))?
        .clone();
    let dag = state.placement_dag.as_ref().clone();
    let order = topo_order(&dag)?;
    let to_solve = if force_all {
        if order.is_empty() {
            return Ok(());
        }
        None
    } else {
        let dc = dirty_closure(&dag, &state.placement_dirty);
        if dc.is_empty() {
            return Ok(());
        }
        Some(dc)
    };

    let bbox = outline.bbox();
    let nets_snapshot = state.nets.clone();
    let comps = Arc::make_mut(&mut state.components);

    for refdes in order {
        if let Some(ref set) = to_solve {
            if !set.contains(&refdes) {
                continue;
            }
        }
        let Some(constraint) = dag.get(&refdes) else {
            continue;
        };
        if !comps.contains_key(&refdes) {
            continue;
        }
        let (prev_pos, prev_rot) = {
            let c = &comps[&refdes];
            (c.pos, c.rot_mdeg)
        };
        let new_pos = solve_single(
            &refdes,
            constraint,
            comps,
            bbox,
            &outline.outer,
            &nets_snapshot,
            explicit_rot_refs,
        )?;
        let new_rot = if let Some(comp) = comps.get_mut(&refdes) {
            comp.pos = new_pos;
            comp.rot_mdeg
        } else {
            prev_rot
        };
        if let Some(tr) = trace.as_deref_mut() {
            tr.emit_move(&refdes, prev_pos, new_pos, prev_rot, new_rot, MoveWhy::Place);
        }
    }
    Arc::make_mut(&mut state.placement_dirty).clear();
    state.pours_dirty = true;
    Ok(())
}

fn is_axis_aligned_rect(outer: &[Pt], bb: RectNm) -> bool {
    outer.len() == 4
        && outer
            .iter()
            .all(|p| (p.x == bb.min_x || p.x == bb.max_x) && (p.y == bb.min_y || p.y == bb.max_y))
}

fn local_copper_pad_bbox(comp: &Component) -> Option<RectNm> {
    let mut bb: Option<RectNm> = None;
    for pad in &comp.pads {
        if !pad.has_copper() {
            continue;
        }
        let pb = if tracera_core::norm_mdeg(pad.rot_mdeg) == 0 {
            RectNm::from_center_size(pad.pos, pad.size.0, pad.size.1)
        } else {
            tracera_core::OrientedRoundRect::new(pad.pos, pad.size.0, pad.size.1, 0, pad.rot_mdeg)
                .bbox()
        };
        bb = Some(match bb {
            Some(cur) => cur.union(&pb),
            None => pb,
        });
    }
    bb
}

/// Infer which local body face overhangs past the copper pads (e.g. `+Y` / `North` for
/// `pkg:esp32_s3_wroom_1`, `-Y` / `South` for `usb_c("16p_m12")` and `jst_sh`).
fn local_overhang_face(comp: &Component) -> CardinalDir {
    let Some(pad_bbox) = local_copper_pad_bbox(comp) else {
        return CardinalDir::South;
    };
    let pos_y = comp.body.max_y - pad_bbox.max_y;
    let neg_y = pad_bbox.min_y - comp.body.min_y;
    let pos_x = comp.body.max_x - pad_bbox.max_x;
    let neg_x = pad_bbox.min_x - comp.body.min_x;
    let max_x = pos_x.max(neg_x);
    let max_y = pos_y.max(neg_y);
    if max_x > max_y + 500_000 {
        if pos_x > neg_x + 500_000 {
            CardinalDir::East
        } else {
            CardinalDir::West
        }
    } else if pos_y > neg_y + 500_000 {
        CardinalDir::North
    } else {
        CardinalDir::South
    }
}

fn dir_angle_mdeg(dir: CardinalDir) -> i32 {
    match dir {
        CardinalDir::East => 0,
        CardinalDir::North => 90_000,
        CardinalDir::West => 180_000,
        CardinalDir::South => 270_000,
    }
}

fn eff_local_dir_for_side(dir: CardinalDir, is_bottom: bool) -> CardinalDir {
    if is_bottom {
        match dir {
            CardinalDir::East => CardinalDir::West,
            CardinalDir::West => CardinalDir::East,
            other => other,
        }
    } else {
        dir
    }
}

/// Shift an unset `(0, 0)` edge datum past any copper pads protruding toward `overhang_face`
/// (with 0.50 mm margin) so `edge(..., inset=0)` keeps all copper pads safely inside the board.
fn effective_edge_datum_local(comp: &Component, overhang_face: CardinalDir) -> Pt {
    if !comp.allow_edge_overhang || comp.edge_datum_local != Pt::new(0, 0) {
        return comp.edge_datum_local;
    }
    let Some(pad_bbox) = local_copper_pad_bbox(comp) else {
        return comp.edge_datum_local;
    };
    const PAD_EDGE_MARGIN_NM: i64 = 500_000;
    match overhang_face {
        CardinalDir::North if pad_bbox.max_y > 0 => {
            Pt::new(0, pad_bbox.max_y + PAD_EDGE_MARGIN_NM)
        }
        CardinalDir::South if pad_bbox.min_y < 0 => {
            Pt::new(0, pad_bbox.min_y - PAD_EDGE_MARGIN_NM)
        }
        CardinalDir::East if pad_bbox.max_x > 0 => {
            Pt::new(pad_bbox.max_x + PAD_EDGE_MARGIN_NM, 0)
        }
        CardinalDir::West if pad_bbox.min_x < 0 => {
            Pt::new(pad_bbox.min_x - PAD_EDGE_MARGIN_NM, 0)
        }
        _ => comp.edge_datum_local,
    }
}

fn inferred_overhang_dir(comp: &Component, board_bbox: RectNm, edge_margin: i64) -> Option<CardinalDir> {
    if !comp.allow_edge_overhang {
        return None;
    }
    let eff_local = eff_local_dir_for_side(local_overhang_face(comp), comp.is_bottom());
    let local_vec = match eff_local {
        CardinalDir::East => Pt::new(1_000, 0),
        CardinalDir::North => Pt::new(0, 1_000),
        CardinalDir::West => Pt::new(-1_000, 0),
        CardinalDir::South => Pt::new(0, -1_000),
    };
    let wv = tracera_core::rotate_pt(local_vec, comp.rot_mdeg);
    let world_dir = if wv.x.abs() >= wv.y.abs() {
        if wv.x >= 0 {
            CardinalDir::East
        } else {
            CardinalDir::West
        }
    } else if wv.y >= 0 {
        CardinalDir::North
    } else {
        CardinalDir::South
    };

    // Only allow overhang if all copper pads are already inside the board outline bbox
    // while the component body extends past `world_dir`.
    let mut has_copper = false;
    for pad in &comp.pads {
        if !pad.has_copper() {
            continue;
        }
        has_copper = true;
        let pb = comp.pad_world_oriented(pad).bbox();
        if pb.min_x < board_bbox.min_x
            || pb.max_x > board_bbox.max_x
            || pb.min_y < board_bbox.min_y
            || pb.max_y > board_bbox.max_y
        {
            return None;
        }
    }
    if !has_copper {
        return None;
    }
    let body_bb = comp.world_body_oriented().bbox();
    let overhangs = match world_dir {
        CardinalDir::North => body_bb.max_y > board_bbox.max_y - edge_margin,
        CardinalDir::South => body_bb.min_y < board_bbox.min_y + edge_margin,
        CardinalDir::East => body_bb.max_x > board_bbox.max_x - edge_margin,
        CardinalDir::West => body_bb.min_x < board_bbox.min_x + edge_margin,
    };
    overhangs.then_some(world_dir)
}

fn solve_single(
    refdes: &str,
    constraint: &PlacementConstraint,
    comps: &mut BTreeMap<String, Component>,
    board_bbox: RectNm,
    outline_outer: &[Pt],
    nets: &BTreeMap<String, tracera_core::Net>,
    explicit_rot_refs: &BTreeSet<String>,
) -> Result<Pt, CoreError> {
    match constraint {
        PlacementConstraint::Fixed(pt) => Ok(*pt),
        PlacementConstraint::Center => Ok(board_bbox.center()),
        PlacementConstraint::Edge {
            side,
            inset_nm,
            offset_nm,
        } => {
            let comp = comps.get_mut(refdes).unwrap();
            let overhang_face = local_overhang_face(comp);
            // Auto-orient overhanging parts so their inferred overhang face aligns with `side`,
            // and align single-row THT headers / screw terminals parallel to the chosen edge,
            // without overwriting an explicit user rotation (including `rot(0)`).
            if comp.rot_mdeg == 0 && !explicit_rot_refs.contains(refdes) {
                if comp.allow_edge_overhang {
                    let eff_face = eff_local_dir_for_side(overhang_face, comp.is_bottom());
                    comp.rot_mdeg = tracera_core::norm_mdeg(
                        dir_angle_mdeg(*side) - dir_angle_mdeg(eff_face),
                    );
                } else if comp.mount_type == tracera_core::MountType::Tht && comp.pads.len() >= 2 {
                    let row_horiz = comp.pads.iter().all(|p| p.pos.y == 0);
                    let row_vert = comp.pads.iter().all(|p| p.pos.x == 0);
                    if (row_horiz && matches!(side, CardinalDir::East | CardinalDir::West))
                        || (row_vert && matches!(side, CardinalDir::North | CardinalDir::South))
                    {
                        comp.rot_mdeg = 90_000;
                    }
                }
            }
            let cx = (board_bbox.min_x + board_bbox.max_x) / 2;
            let cy = (board_bbox.min_y + board_bbox.max_y) / 2;
            let datum_target = match side {
                CardinalDir::South => Pt::new(cx + *offset_nm, board_bbox.min_y + *inset_nm),
                CardinalDir::North => Pt::new(cx + *offset_nm, board_bbox.max_y - *inset_nm),
                CardinalDir::West => Pt::new(board_bbox.min_x + *inset_nm, cy + *offset_nm),
                CardinalDir::East => Pt::new(board_bbox.max_x - *inset_nm, cy + *offset_nm),
            };
            if outline_outer.len() >= 3 && !is_axis_aligned_rect(outline_outer, board_bbox) {
                let probe = match side {
                    CardinalDir::South => Pt::new(datum_target.x, datum_target.y + 100_000),
                    CardinalDir::North => Pt::new(datum_target.x, datum_target.y - 100_000),
                    CardinalDir::West => Pt::new(datum_target.x + 100_000, datum_target.y),
                    CardinalDir::East => Pt::new(datum_target.x - 100_000, datum_target.y),
                };
                if !tracera_core::point_in_polygon(probe, outline_outer) {
                    let side_name = match side {
                        CardinalDir::North => "north",
                        CardinalDir::South => "south",
                        CardinalDir::East => "east",
                        CardinalDir::West => "west",
                    };
                    return Err(CoreError::new(format!(
                        "edge(\"{}\") target for '{}' falls outside non-rectangular board outline (e.g. concave notch/cutout); use explicit at(x, y) or adjust offset=",
                        side_name, refdes
                    )));
                }
            }
            // Shift so effective local edge datum maps to datum_target
            let datum_local = effective_edge_datum_local(comp, overhang_face);
            let datum_off = tracera_core::local_to_board(
                datum_local,
                Pt::new(0, 0),
                comp.rot_mdeg,
                comp.is_bottom(),
            );
            Ok(datum_target.sub(datum_off))
        }
        PlacementConstraint::Near {
            target_ref,
            target_pad,
            gap_nm,
            side,
        } => {
            let target = comps.get(target_ref).ok_or_else(|| {
                CoreError::new(format!("near() target component '{}' not found", target_ref))
            })?;
            let t_box = target.world_courtyard_bbox();
            let t_anchor = if let Some(pad_key) = target_pad {
                let idxs = target.resolve_pad_indices(pad_key);
                if let Some(&idx) = idxs.first() {
                    target.pad_world_pos(&target.pads[idx])
                } else {
                    target.pos
                }
            } else {
                target.pos
            };
            let chosen_side = side.unwrap_or_else(|| {
                let dx = t_anchor.x - target.pos.x;
                let dy = t_anchor.y - target.pos.y;
                if dx.abs() >= dy.abs() {
                    if dx >= 0 {
                        CardinalDir::East
                    } else {
                        CardinalDir::West
                    }
                } else if dy >= 0 {
                    CardinalDir::North
                } else {
                    CardinalDir::South
                }
            });

            // Auto-orient 2-pin SMD passives to minimize airwire length to target pad
            auto_orient_passive(
                refdes,
                target_ref,
                target_pad.as_deref(),
                chosen_side,
                comps,
                nets,
                explicit_rot_refs,
            );

            let self_comp = comps.get(refdes).unwrap();
            let self_box_at_origin = {
                let mut tmp = self_comp.clone();
                tmp.pos = Pt::new(0, 0);
                tmp.world_courtyard_bbox()
            };
            let pos = match chosen_side {
                CardinalDir::West => {
                    let x = t_box.min_x - *gap_nm - self_box_at_origin.max_x;
                    Pt::new(x, t_anchor.y)
                }
                CardinalDir::East => {
                    let x = t_box.max_x + *gap_nm - self_box_at_origin.min_x;
                    Pt::new(x, t_anchor.y)
                }
                CardinalDir::North => {
                    let y = t_box.max_y + *gap_nm - self_box_at_origin.min_y;
                    Pt::new(t_anchor.x, y)
                }
                CardinalDir::South => {
                    let y = t_box.min_y - *gap_nm - self_box_at_origin.max_y;
                    Pt::new(t_anchor.x, y)
                }
            };
            Ok(pos)
        }
        PlacementConstraint::Beside {
            target_ref,
            gap_nm,
            dir,
        } => {
            let target = comps.get(target_ref).ok_or_else(|| {
                CoreError::new(format!(
                    "beside() target component '{}' not found",
                    target_ref
                ))
            })?;
            let t_box = target.world_courtyard_bbox();
            let t_pos = target.pos;
            let self_comp = comps.get(refdes).unwrap();
            let self_box = {
                let mut tmp = self_comp.clone();
                tmp.pos = Pt::new(0, 0);
                tmp.world_courtyard_bbox()
            };
            let pos = match dir {
                CardinalDir::East => Pt::new(t_box.max_x + *gap_nm - self_box.min_x, t_pos.y),
                CardinalDir::West => Pt::new(t_box.min_x - *gap_nm - self_box.max_x, t_pos.y),
                CardinalDir::North => Pt::new(t_pos.x, t_box.max_y + *gap_nm - self_box.min_y),
                CardinalDir::South => Pt::new(t_pos.x, t_box.min_y - *gap_nm - self_box.max_y),
            };
            Ok(pos)
        }
        PlacementConstraint::Align {
            axis_x,
            target_ref,
            base,
        } => {
            let mut pos = solve_single(
                refdes,
                base,
                comps,
                board_bbox,
                outline_outer,
                nets,
                explicit_rot_refs,
            )?;
            let target = comps.get(target_ref).ok_or_else(|| {
                CoreError::new(format!(
                    "align() target component '{}' not found",
                    target_ref
                ))
            })?;
            if *axis_x {
                pos.x = target.pos.x;
            } else {
                pos.y = target.pos.y;
            }
            Ok(pos)
        }
    }
}

/// If `refdes` is a 2-pin SMD passive whose rotation hasn't been explicitly locked,
/// pick a 90 deg rotation placing the pad that shares `target_pad`'s net closest to `t_anchor`.
fn auto_orient_passive(
    refdes: &str,
    target_ref: &str,
    target_pad: Option<&str>,
    side: CardinalDir,
    comps: &mut BTreeMap<String, Component>,
    nets: &BTreeMap<String, tracera_core::Net>,
    explicit_rot_refs: &BTreeSet<String>,
) {
    let Some(comp) = comps.get(refdes) else {
        return;
    };
    if comp.pads.len() != 2
        || comp.locked
        || comp.rot_mdeg != 0
        || explicit_rot_refs.contains(refdes)
    {
        return;
    }
    // Find which pad of `refdes` shares a net with `(target_ref, target_pad)`
    let target_pad_ids: Vec<String> = match (comps.get(target_ref), target_pad) {
        (Some(tc), Some(pk)) => tc
            .resolve_pad_indices(pk)
            .into_iter()
            .map(|i| tc.pads[i].id.clone())
            .collect(),
        _ => Vec::new(),
    };
    let mut matching_pad_idx: Option<usize> = None;
    for net in nets.values() {
        let touches_target = if target_pad_ids.is_empty() {
            net.pads.iter().any(|p| p.refdes == target_ref)
        } else {
            net.pads
                .iter()
                .any(|p| p.refdes == target_ref && target_pad_ids.contains(&p.pad_id))
        };
        if touches_target {
            if let Some(pr) = net.pads.iter().find(|p| p.refdes == refdes) {
                if let Some(idx) = comp.pads.iter().position(|p| p.id == pr.pad_id) {
                    matching_pad_idx = Some(idx);
                    break;
                }
            }
        }
    }
    let Some(pidx) = matching_pad_idx else {
        return;
    };
    // Default orientation points the matching pad toward t_anchor.
    // On Bottom layer, local_to_board mirrors X before rotating, swapping pads 0 (-X) and 1 (+X).
    let eff_pidx = if comp.is_bottom() { 1 - pidx } else { pidx };
    let preferred_rot = match (side, eff_pidx) {
        (CardinalDir::West, 0) => 180_000, // eff pad 0 at -X -> rotate 180 so it faces +X (east toward target)
        (CardinalDir::West, 1) => 0,       // eff pad 1 at +X already faces east toward target
        (CardinalDir::East, 0) => 0,       // eff pad 0 at -X already faces west toward target
        (CardinalDir::East, 1) => 180_000,
        (CardinalDir::North, 0) => 90_000, // eff pad 0 at -X -> rotate 90 -> -Y (south toward target)
        (CardinalDir::North, 1) => 270_000,
        (CardinalDir::South, 0) => 270_000, // eff pad 0 at -X -> rotate 270 -> +Y (north toward target)
        (CardinalDir::South, 1) => 90_000,
        _ => 0,
    };
    if let Some(c) = comps.get_mut(refdes) {
        c.rot_mdeg = preferred_rot;
    }
}

fn layers_collide(a: &Component, b: &Component) -> bool {
    a.occupies_both_sides() || b.occupies_both_sides() || a.side == b.side
}

fn keepout_applies_to_comp(k: &tracera_core::Keepout, c: &Component) -> bool {
    if !k.block_components {
        return false;
    }
    k.layers.applies_to(c.side)
        || (c.occupies_both_sides()
            && (k.layers.applies_to(Layer::Top) || k.layers.applies_to(Layer::Bottom)))
}

fn nearest_poly_edge_proj(p: Pt, outer: &[Pt], ccw: bool, edge_margin: i64) -> (i128, i64, i64) {
    let mut best_d2 = i128::MAX;
    let mut best_dx = 0_i64;
    let mut best_dy = 0_i64;
    for k in 0..outer.len() {
        let a = outer[k];
        let b2 = outer[(k + 1) % outer.len()];
        let ex = (b2.x - a.x) as f64;
        let ey = (b2.y - a.y) as f64;
        let len2 = ex * ex + ey * ey;
        let t = if len2 > 0.0 {
            (((p.x - a.x) as f64 * ex + (p.y - a.y) as f64 * ey) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let qx = a.x + (ex * t).round() as i64;
        let qy = a.y + (ey * t).round() as i64;
        let dx = qx - p.x;
        let dy = qy - p.y;
        let d2 = (dx as i128) * (dx as i128) + (dy as i128) * (dy as i128);
        if d2 < best_d2 {
            best_d2 = d2;
            let len = len2.sqrt().max(1.0);
            // Inward unit normal for CCW polygon is (-ey, ex)/len (opposite for CW)
            let (nx, ny) = if ccw {
                (-ey / len, ex / len)
            } else {
                (ey / len, -ex / len)
            };
            best_dx = dx + (nx * edge_margin as f64).round() as i64;
            best_dy = dy + (ny * edge_margin as f64).round() as i64;
        }
    }
    (best_d2, best_dx, best_dy)
}

fn eval_poly_outside(
    pos: Pt,
    rel: RectNm,
    outer: &[Pt],
    ccw: bool,
    edge_margin: i64,
) -> (usize, f64, Option<(i128, i64, i64)>) {
    let cb = shifted(rel, pos);
    let pts = [
        pos,
        Pt::new(cb.min_x, cb.min_y),
        Pt::new(cb.max_x, cb.min_y),
        Pt::new(cb.max_x, cb.max_y),
        Pt::new(cb.min_x, cb.max_y),
    ];
    let mut out_count = 0usize;
    let mut total_dist = 0.0_f64;
    let mut worst: Option<(i128, i64, i64)> = None;
    for p in pts {
        if tracera_core::point_in_polygon(p, outer) {
            continue;
        }
        out_count += 1;
        let (d2, dx, dy) = nearest_poly_edge_proj(p, outer, ccw, edge_margin);
        total_dist += (d2 as f64).sqrt();
        if worst.is_none_or(|(wd2, _, _)| d2 > wd2) {
            worst = Some((d2, dx, dy));
        }
    }
    (out_count, total_dist, worst)
}

fn polygon_interior_hub(outer: &[Pt], bb: RectNm, ccw: bool) -> Pt {
    let mut best = bb.center();
    let mut best_d2: i128 = if tracera_core::point_in_polygon(best, outer) {
        nearest_poly_edge_proj(best, outer, ccw, 0).0
    } else {
        -1
    };
    for gx in 1..=7 {
        let x = bb.min_x + (bb.width() as i128 * gx as i128 / 8) as i64;
        for gy in 1..=7 {
            let y = bb.min_y + (bb.height() as i128 * gy as i128 / 8) as i64;
            let p = Pt::new(x, y);
            if tracera_core::point_in_polygon(p, outer) {
                let d2 = nearest_poly_edge_proj(p, outer, ccw, 0).0;
                if d2 > best_d2 {
                    best_d2 = d2;
                    best = p;
                }
            }
        }
    }
    best
}

#[inline(never)]
fn clamp_comp_to_board(
    comp: &mut Component,
    edge_lock: Option<CardinalDir>,
    board_bbox: RectNm,
    outer: &[Pt],
    edge_margin: i64,
) -> bool {
    let old = comp.pos;
    let b = comp.world_courtyard_bbox();
    let overhang_dir = if comp.allow_edge_overhang {
        edge_lock.or_else(|| inferred_overhang_dir(comp, board_bbox, edge_margin))
    } else {
        None
    };
    if overhang_dir != Some(CardinalDir::West) && b.min_x < board_bbox.min_x + edge_margin {
        comp.pos.x += (board_bbox.min_x + edge_margin) - b.min_x;
    }
    if overhang_dir != Some(CardinalDir::East) && b.max_x > board_bbox.max_x - edge_margin {
        comp.pos.x -= b.max_x - (board_bbox.max_x - edge_margin);
    }
    if overhang_dir != Some(CardinalDir::South) && b.min_y < board_bbox.min_y + edge_margin {
        comp.pos.y += (board_bbox.min_y + edge_margin) - b.min_y;
    }
    if overhang_dir != Some(CardinalDir::North) && b.max_y > board_bbox.max_y - edge_margin {
        comp.pos.y -= b.max_y - (board_bbox.max_y - edge_margin);
    }
    // Concave / non-rectangular polygon outline (including triangles, diamonds, trapezoids,
    // rounded boards, L/U notches): project outside courtyard corners back inside while
    // preserving edge_lock axis and preventing narrow-arm oscillation.
    if outer.len() >= 3 && !is_axis_aligned_rect(outer, board_bbox) && overhang_dir.is_none() {
        let ccw = tracera_core::polygon_area_2x(outer) > 0;
        let rel = rel_box(comp);
        let mut hub: Option<Pt> = None;
        let lock_step = |mut dx: i64, mut dy: i64| -> (i64, i64) {
            if let Some(edir) = edge_lock {
                match edir {
                    CardinalDir::West | CardinalDir::East => dx = 0,
                    CardinalDir::North | CardinalDir::South => dy = 0,
                }
            }
            (dx, dy)
        };
        let improves = |cc: usize, cd: f64, cur_c: usize, cur_d: f64| -> bool {
            cc < cur_c || (cc == cur_c && cd + 1.0 < cur_d)
        };
        for _ in 0..8 {
            let (cur_c, cur_d, worst) = eval_poly_outside(comp.pos, rel, outer, ccw, edge_margin);
            let Some((_, raw_dx, raw_dy)) = worst else {
                break;
            };
            let (dx, dy) = lock_step(raw_dx, raw_dy);
            let mut accepted = false;
            for (sdx, sdy) in [(dx, dy), (dx / 2, dy / 2)] {
                if sdx == 0 && sdy == 0 {
                    continue;
                }
                let cand = Pt::new(comp.pos.x + sdx, comp.pos.y + sdy);
                let (cc, cd, _) = eval_poly_outside(cand, rel, outer, ccw, edge_margin);
                if improves(cc, cd, cur_c, cur_d) {
                    comp.pos = cand;
                    accepted = true;
                    break;
                }
            }
            if accepted {
                continue;
            }
            let h = *hub.get_or_insert_with(|| polygon_interior_hub(outer, board_bbox, ccw));
            let (hx, hy) = lock_step(h.x - comp.pos.x, h.y - comp.pos.y);
            if hx == 0 && hy == 0 {
                break;
            }
            let mut moved_hub = false;
            for div in [4_i64, 2, 1] {
                let cand = Pt::new(comp.pos.x + hx / div, comp.pos.y + hy / div);
                if cand == comp.pos {
                    continue;
                }
                let (cc, cd, _) = eval_poly_outside(cand, rel, outer, ccw, edge_margin);
                if improves(cc, cd, cur_c, cur_d) {
                    comp.pos = cand;
                    moved_hub = true;
                    break;
                }
            }
            if !moved_hub {
                let cand = Pt::new(comp.pos.x + hx / 2, comp.pos.y + hy / 2);
                if cand != comp.pos && cur_c == 5 {
                    comp.pos = cand;
                } else {
                    break;
                }
            }
        }
    }
    comp.pos != old
}

#[inline(never)]
fn keepout_push(
    k: &tracera_core::Keepout,
    ci_pos: Pt,
    bi: RectNm,
    board_bbox: RectNm,
    locked_edge: Option<CardinalDir>,
) -> Option<(i64, i64, i64)> {
    let kb = k.shape.bbox();
    let ox = bi.max_x.min(kb.max_x) - bi.min_x.max(kb.min_x);
    let oy = bi.max_y.min(kb.max_y) - bi.min_y.max(kb.min_y);
    if ox <= 0 || oy <= 0 {
        return None;
    }
    if let KeepoutShape::Circle { center, radius_nm } = k.shape {
        let cx = center.x.clamp(bi.min_x, bi.max_x);
        let cy = center.y.clamp(bi.min_y, bi.max_y);
        let dx = (center.x - cx) as f64;
        let dy = (center.y - cy) as f64;
        if dx * dx + dy * dy >= (radius_nm as f64) * (radius_nm as f64) {
            return None;
        }
    }
    let kcenter = kb.center();
    let bcenter = board_bbox.center();
    // Respect edge-normal lock: an East/West edge component can only slide along Y,
    // and a North/South edge component can only slide along X.
    let push_x = match locked_edge {
        Some(CardinalDir::East | CardinalDir::West) => false,
        Some(CardinalDir::North | CardinalDir::South) => true,
        None => ox <= oy,
    };
    let (sx, sy) = if push_x {
        let near_edge = (kcenter.x - bcenter.x).abs() * 4 >= board_bbox.width();
        let dir = if ci_pos.x == kcenter.x || near_edge {
            if bcenter.x >= kcenter.x { 1 } else { -1 }
        } else if ci_pos.x < kcenter.x {
            -1
        } else {
            1
        };
        (dir * (ox + 100_000), 0)
    } else {
        let near_edge = (kcenter.y - bcenter.y).abs() * 4 >= board_bbox.height();
        let dir = if ci_pos.y == kcenter.y || near_edge {
            if bcenter.y >= kcenter.y { 1 } else { -1 }
        } else if ci_pos.y < kcenter.y {
            -1
        } else {
            1
        };
        (0, dir * (oy + 100_000))
    };
    Some((sx, sy, ox.min(oy)))
}

#[inline(never)]
fn trace_push_and_clamp(
    trace: &mut Option<&mut TraceRecorder>,
    name: &str,
    rot_mdeg: i32,
    before_push: Pt,
    after_push: Pt,
    after_clamp: Pt,
    push_why: MoveWhy,
) {
    let Some(tr) = trace.as_deref_mut() else {
        return;
    };
    if after_clamp == before_push {
        return;
    }
    if after_push == before_push {
        tr.emit_move(name, before_push, after_clamp, rot_mdeg, rot_mdeg, MoveWhy::EdgeClamp);
    } else {
        tr.emit_move(name, before_push, after_push, rot_mdeg, rot_mdeg, push_why);
        if after_clamp != after_push {
            tr.emit_move(name, after_push, after_clamp, rot_mdeg, rot_mdeg, MoveWhy::EdgeClamp);
        }
    }
}

/// Damped iterative courtyard/keepout/outline legalizer (§5.2).
/// Returns `(refdes, displacement_nm)` for every component moved > 10 um.
pub fn legalize(state: &mut BoardState) -> Result<Vec<(String, i64)>, CoreError> {
    legalize_traced(state, None)
}

/// Traced variant of [`legalize`]; strictly observational when `trace` is `Some`.
pub fn legalize_traced(
    state: &mut BoardState,
    trace: Option<&mut TraceRecorder>,
) -> Result<Vec<(String, i64)>, CoreError> {
    legalize_with_rot_locks_traced(state, &BTreeSet::new(), trace)
}

#[allow(dead_code)]
pub(crate) fn legalize_with_rot_locks(
    state: &mut BoardState,
    explicit_rot_refs: &BTreeSet<String>,
) -> Result<Vec<(String, i64)>, CoreError> {
    legalize_with_rot_locks_traced(state, explicit_rot_refs, None)
}

pub(crate) fn legalize_with_rot_locks_traced(
    state: &mut BoardState,
    explicit_rot_refs: &BTreeSet<String>,
    trace: Option<&mut TraceRecorder>,
) -> Result<Vec<(String, i64)>, CoreError> {
    legalize_impl(state, &[], explicit_rot_refs, trace)
}

/// legalize() core; `pin[i]` additionally pins the i-th (sorted) component in place
/// (autoplace pins explicit placements in its first pass, follower-carrying roots in its last).
#[inline(never)]
fn legalize_impl(
    state: &mut BoardState,
    pin: &[bool],
    explicit_rot_refs: &BTreeSet<String>,
    mut trace: Option<&mut TraceRecorder>,
) -> Result<Vec<(String, i64)>, CoreError> {
    // 1. Resolve any dirty placement DAG subtrees first
    resolve_placement_with_rot_locks_traced(state, false, explicit_rot_refs, trace.as_deref_mut())?;

    let outline = state
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::new("board(...) must be declared before legalize()"))?
        .clone();
    let board_bbox = outline.bbox();
    let edge_margin = 250_000_i64; // 0.25 mm courtyard edge margin

    // Identify pinned components (locked OR attached to Manual/locked traces) using
    // index-aligned Vecs over already-sorted `state.components` (zero map allocations).
    let names: Vec<String> = state.components.keys().cloned().collect();
    let n_comps = names.len();
    let mut pinned: Vec<bool> = vec![false; n_comps];
    let mut edge_lock: Vec<Option<CardinalDir>> = vec![None; n_comps];
    let mut initial_pos: Vec<Pt> = Vec::with_capacity(n_comps);
    for (i, (name, comp)) in state.components.iter().enumerate() {
        initial_pos.push(comp.pos);
        if comp.locked || pin.get(i) == Some(&true) || state.has_locked_route(name) {
            pinned[i] = true;
        }
        if let Some(c) = state.placement_dag.get(name) {
            edge_lock[i] = c.locks_edge_axis();
        }
    }
    // High-voltage clearance awareness: components carrying nets with clearance >= 0.50 mm
    // (e.g. 120V/250V IPC-2221) get extra pairwise separation so legalize() honors HV spacing.
    let hv_extra = hv_extras(state, &names);
    // Treat milled board cutouts as all-layer placement keepouts so legalize() never shoves
    // components across HV isolation slots or mechanical cutouts.
    let keepouts = placement_keepouts(state, &outline, edge_margin);
    let comps = Arc::make_mut(&mut state.components);

    // 2. Damped projection loop (damping = 0.6, max MAX_LEGALIZE_ITERS iterations)
    let mut last_max_overlap = 0_i64;
    let mut deltas: Vec<(i64, i64)> = vec![(0, 0); n_comps];
    let mut has_overlap: Vec<bool> = if trace.is_some() {
        vec![false; n_comps]
    } else {
        Vec::new()
    };
    for _iter in 0..MAX_LEGALIZE_ITERS {
        deltas.fill((0, 0));
        if !has_overlap.is_empty() {
            has_overlap.fill(false);
        }
        let mut max_overlap = 0_i64;

        // 2a. Pairwise component courtyard overlap
        for i in 0..n_comps {
            for j in (i + 1)..n_comps {
                let ni = &names[i];
                let nj = &names[j];
                let ci = &comps[ni];
                let cj = &comps[nj];
                if !layers_collide(ci, cj) {
                    continue;
                }
                let pair_hv = hv_extra[i].max(hv_extra[j]);
                // Worst overlapping courtyard piece pair (single rect unless `courtyard_extra`).
                let Some((ox, oy)) = ci.courtyard_overlap(cj, pair_hv) else {
                    continue;
                };
                // Separate along shortest escape axis (+ 0.10 mm breathing room), with
                // deterministic index tie-break for identically stacked components.
                let (mut sx, mut sy) = if ox <= oy {
                    let dir = if ci.pos.x < cj.pos.x || (ci.pos.x == cj.pos.x && i < j) {
                        -1
                    } else {
                        1
                    };
                    (dir * (ox + 100_000), 0)
                } else {
                    let dir = if ci.pos.y < cj.pos.y || (ci.pos.y == cj.pos.y && i < j) {
                        -1
                    } else {
                        1
                    };
                    (0, dir * (oy + 100_000))
                };
                max_overlap = max_overlap.max(ox.min(oy));

                let axis_locked = |idx: usize| -> bool {
                    edge_lock[idx].is_some_and(|d| match d {
                        CardinalDir::East | CardinalDir::West => sx != 0,
                        CardinalDir::North | CardinalDir::South => sy != 0,
                    })
                };
                let pi = pinned[i] || axis_locked(i);
                let pj = pinned[j] || axis_locked(j);
                if pi && pj {
                    continue;
                } else if pi {
                    sx = -sx;
                    sy = -sy;
                    deltas[j].0 += sx;
                    deltas[j].1 += sy;
                    if !has_overlap.is_empty() {
                        has_overlap[j] = true;
                    }
                } else if pj {
                    deltas[i].0 += sx;
                    deltas[i].1 += sy;
                    if !has_overlap.is_empty() {
                        has_overlap[i] = true;
                    }
                } else {
                    deltas[i].0 += sx / 2;
                    deltas[i].1 += sy / 2;
                    deltas[j].0 -= sx / 2;
                    deltas[j].1 -= sy / 2;
                    if !has_overlap.is_empty() {
                        has_overlap[i] = true;
                        has_overlap[j] = true;
                    }
                }
            }
        }

        // 2b. Keepout obstacles (screw-head keepouts, antenna zones)
        for (i, name) in names.iter().enumerate() {
            if pinned[i] {
                continue;
            }
            let ci = &comps[name];
            let bi = ci.world_courtyard_bbox();
            let elock = edge_lock[i];
            for k in keepouts.iter() {
                if !keepout_applies_to_comp(k, ci) {
                    continue;
                }
                if let Some((sx, sy, ov)) = keepout_push(k, ci.pos, bi, board_bbox, elock) {
                    max_overlap = max_overlap.max(ov);
                    deltas[i].0 += sx;
                    deltas[i].1 += sy;
                }
            }
        }

        // 2c. Apply damped displacements + edge-normal lock + board outline clamping
        let mut any_clamped = false;
        for (i, name) in names.iter().enumerate() {
            if pinned[i] {
                continue;
            }
            let (mut dx, mut dy) = deltas[i];
            // Damp by 0.6
            dx = (dx * 3) / 5;
            dy = (dy * 3) / 5;
            // Enforce edge-normal axis lock (edge() components never shove inward!)
            if let Some(edir) = edge_lock[i] {
                match edir {
                    CardinalDir::North | CardinalDir::South => dy = 0,
                    CardinalDir::East | CardinalDir::West => dx = 0,
                }
            }
            let comp = comps.get_mut(name).unwrap();
            let before_push = comp.pos;
            comp.pos.x += dx;
            comp.pos.y += dy;
            let after_push = comp.pos;
            if clamp_comp_to_board(comp, edge_lock[i], board_bbox, &outline.outer, edge_margin) {
                any_clamped = true;
            }
            if !has_overlap.is_empty() {
                let why = if has_overlap[i] {
                    MoveWhy::Legalize
                } else {
                    MoveWhy::Keepout
                };
                trace_push_and_clamp(
                    &mut trace,
                    name,
                    comp.rot_mdeg,
                    before_push,
                    after_push,
                    comp.pos,
                    why,
                );
            }
        }

        last_max_overlap = max_overlap;
        // Only break at a true fixed point (zero overlap AND no clamping displacement);
        // breaking at 0 < max_overlap <= 1_000 ignores the 60 um breathing-room push
        // that Step 2c just applied, which can push a neighbor into a fresh overlap!
        if max_overlap == 0 && !any_clamped {
            break;
        }
    }

    // 3. Gauss-Seidel sequential pairwise polish if damped Jacobi did not reach a zero-overlap fixed point
    if last_max_overlap > 0 {
        for p_iter in 0..30 {
            let mut max_ov = 0_i64;
            let swap_axis = p_iter >= 6 && p_iter % 4 == 3;
            for i in 0..n_comps {
                for j in (i + 1)..n_comps {
                    let ni = &names[i];
                    let nj = &names[j];
                    let (ci_pos, cj_pos, ox, oy) = {
                        let ci = &comps[ni];
                        let cj = &comps[nj];
                        if !layers_collide(ci, cj) {
                            continue;
                        }
                        let pair_hv = hv_extra[i].max(hv_extra[j]);
                        let Some((ox, oy)) = ci.courtyard_overlap(cj, pair_hv) else {
                            continue;
                        };
                        (ci.pos, cj.pos, ox, oy)
                    };
                    max_ov = max_ov.max(ox.min(oy));
                    let use_x = if swap_axis { ox > oy } else { ox <= oy };
                    let (sx, sy) = if use_x {
                        let dir = if ci_pos.x < cj_pos.x || (ci_pos.x == cj_pos.x && i < j) {
                            -1
                        } else {
                            1
                        };
                        (dir * (ox + 100_000), 0)
                    } else {
                        let dir = if ci_pos.y < cj_pos.y || (ci_pos.y == cj_pos.y && i < j) {
                            -1
                        } else {
                            1
                        };
                        (0, dir * (oy + 100_000))
                    };
                    let axis_locked = |idx: usize| -> bool {
                        edge_lock[idx].is_some_and(|d| match d {
                            CardinalDir::East | CardinalDir::West => sx != 0,
                            CardinalDir::North | CardinalDir::South => sy != 0,
                        })
                    };
                    let pi = pinned[i] || axis_locked(i);
                    let pj = pinned[j] || axis_locked(j);
                    if pi && pj {
                        continue;
                    } else if pi {
                        let cj = comps.get_mut(nj).unwrap();
                        let p0 = cj.pos;
                        cj.pos.x -= sx;
                        cj.pos.y -= sy;
                        let p1 = cj.pos;
                        clamp_comp_to_board(cj, edge_lock[j], board_bbox, &outline.outer, edge_margin);
                        trace_push_and_clamp(&mut trace, nj, cj.rot_mdeg, p0, p1, cj.pos, MoveWhy::Legalize);
                    } else if pj {
                        let ci = comps.get_mut(ni).unwrap();
                        let p0 = ci.pos;
                        ci.pos.x += sx;
                        ci.pos.y += sy;
                        let p1 = ci.pos;
                        clamp_comp_to_board(ci, edge_lock[i], board_bbox, &outline.outer, edge_margin);
                        trace_push_and_clamp(&mut trace, ni, ci.rot_mdeg, p0, p1, ci.pos, MoveWhy::Legalize);
                    } else {
                        let ci = comps.get_mut(ni).unwrap();
                        let p0 = ci.pos;
                        ci.pos.x += sx / 2;
                        ci.pos.y += sy / 2;
                        let p1 = ci.pos;
                        clamp_comp_to_board(ci, edge_lock[i], board_bbox, &outline.outer, edge_margin);
                        trace_push_and_clamp(&mut trace, ni, ci.rot_mdeg, p0, p1, ci.pos, MoveWhy::Legalize);
                        let cj = comps.get_mut(nj).unwrap();
                        let q0 = cj.pos;
                        cj.pos.x -= sx / 2;
                        cj.pos.y -= sy / 2;
                        let q1 = cj.pos;
                        clamp_comp_to_board(cj, edge_lock[j], board_bbox, &outline.outer, edge_margin);
                        trace_push_and_clamp(&mut trace, nj, cj.rot_mdeg, q0, q1, cj.pos, MoveWhy::Legalize);
                    }
                }
            }
            for (i, name) in names.iter().enumerate() {
                if pinned[i] {
                    continue;
                }
                let mut kdx = 0_i64;
                let mut kdy = 0_i64;
                {
                    let ci = &comps[name];
                    let bi = ci.world_courtyard_bbox();
                    let elock = edge_lock[i];
                    for k in keepouts.iter() {
                        if !keepout_applies_to_comp(k, ci) {
                            continue;
                        }
                        if let Some((sx, sy, ov)) = keepout_push(k, ci.pos, bi, board_bbox, elock) {
                            max_ov = max_ov.max(ov);
                            kdx += sx;
                            kdy += sy;
                        }
                    }
                }
                if kdx != 0 || kdy != 0 {
                    if let Some(edir) = edge_lock[i] {
                        match edir {
                            CardinalDir::North | CardinalDir::South => kdy = 0,
                            CardinalDir::East | CardinalDir::West => kdx = 0,
                        }
                    }
                    let comp = comps.get_mut(name).unwrap();
                    let p0 = comp.pos;
                    comp.pos.x += kdx;
                    comp.pos.y += kdy;
                    let p1 = comp.pos;
                    clamp_comp_to_board(comp, edge_lock[i], board_bbox, &outline.outer, edge_margin);
                    trace_push_and_clamp(&mut trace, name, comp.rot_mdeg, p0, p1, comp.pos, MoveWhy::Keepout);
                }
            }
            if max_ov == 0 {
                break;
            }
        }
    }

    // Clear dirty flags & report displacements > 10 um
    Arc::make_mut(&mut state.placement_dirty).clear();
    Ok(moved_since(state, names, initial_pos))
}

/// `(refdes, displacement_nm)` for every component moved > 10 um from `initial` (marks pours dirty).
#[inline(never)]
fn moved_since(state: &mut BoardState, names: Vec<String>, initial: Vec<Pt>) -> Vec<(String, i64)> {
    let mut moved = Vec::new();
    for (name, old_p) in names.into_iter().zip(initial) {
        let new_p = state.components[&name].pos;
        let d = (((new_p.x - old_p.x) as f64).hypot((new_p.y - old_p.y) as f64)).round() as i64;
        if d > 10_000 {
            moved.push((name, d));
        }
    }
    if !moved.is_empty() {
        state.pours_dirty = true;
    }
    moved
}

/// Weighted-HPWL weight of a signal net: x4 high-current (`current_ma >= 1500` or explicit
/// `width >= 0.8 mm`), x3 switching/clock/USB (`USB*`, `XTAL*`, `SW`, `PH`, `LX` incl. `SW1`,
/// `SW_BUCK`, `BUCK_SW`; never `SWDIO`/`SWCLK`/`PHY_*`), x1 otherwise.
#[inline(never)]
pub(crate) fn net_weight(net: &tracera_core::Net) -> i64 {
    if net.class.current_ma.is_some_and(|c| c >= 1_500)
        || net.class.width_nm.is_some_and(|w| w >= 800_000)
    {
        return 4;
    }
    let b = net.name.as_bytes();
    let pre = |t: &[u8]| b.len() >= t.len() && b[..t.len()].eq_ignore_ascii_case(t);
    if pre(b"USB") || pre(b"XTAL") {
        return 3;
    }
    for t in [b"SW", b"PH", b"LX"] {
        let head = pre(t) && b.get(2).is_none_or(|&c| c == b'_' || c.is_ascii_digit());
        let n = b.len();
        let suf = n > 3 && b[n - 2..].eq_ignore_ascii_case(t) && b[n - 3] == b'_';
        if head || suf {
            return 3;
        }
    }
    1
}

/// `cluster([...])` pseudo-net weight (tight bounding box of member centers).
const CLUSTER_W: i64 = 4;
/// Minimum courtyard-to-courtyard gap kept by annealing moves (matches legalize() breathing room).
const AP_GAP: i64 = 100_000;
/// Board-edge courtyard margin for annealing moves (matches legalize()).
const AP_EDGE: i64 = 250_000;

/// Flat CSR weighted-HPWL net model: signal nets with 2..=8 pads (poured plane nets excluded)
/// plus `cluster([...])` pseudo-nets over component centers. Pad positions are `pos[ci] + off`.
struct NetModel {
    pads: Vec<(usize, usize)>,
    off: Vec<Pt>,
    spans: Vec<(usize, usize, i64)>,
    cn_start: Vec<usize>,
    cn: Vec<usize>,
}

impl NetModel {
    #[inline(never)]
    fn build(state: &BoardState, names: &[String], clusters: &[Vec<String>]) -> NetModel {
        let idx = |r: &str| names.binary_search_by(|s| s.as_str().cmp(r)).ok();
        let mut m = NetModel {
            pads: Vec::new(),
            off: Vec::new(),
            spans: Vec::new(),
            cn_start: Vec::new(),
            cn: Vec::new(),
        };
        for n in state.nets.values() {
            if !(2..=8).contains(&n.pads.len()) {
                continue;
            }
            let start = m.pads.len();
            for pr in &n.pads {
                if let Some(ci) = idx(&pr.refdes) {
                    let c = &state.components[&names[ci]];
                    let pi = c
                        .pads
                        .iter()
                        .position(|pd| pd.id == pr.pad_id)
                        .unwrap_or(usize::MAX);
                    m.pads.push((ci, pi));
                }
            }
            m.push_span(start, net_weight(n));
        }
        for cl in clusters {
            let start = m.pads.len();
            for r in cl {
                if let Some(ci) = idx(r) {
                    m.pads.push((ci, usize::MAX));
                }
            }
            m.push_span(start, CLUSTER_W);
        }
        m.off = vec![Pt::new(0, 0); m.pads.len()];
        for k in 0..m.pads.len() {
            m.refresh_one(k, &state.components[&names[m.pads[k].0]]);
        }
        // Component -> net CSR adjacency
        let mut pairs: Vec<(usize, usize)> = Vec::new();
        for (k, &(s, l, _)) in m.spans.iter().enumerate() {
            for &(ci, _) in &m.pads[s..s + l] {
                pairs.push((ci, k));
            }
        }
        tracera_core::compact_sort(&mut pairs);
        pairs.dedup();
        m.cn_start = vec![0; names.len() + 1];
        for &(ci, _) in &pairs {
            m.cn_start[ci + 1] += 1;
        }
        for i in 0..names.len() {
            m.cn_start[i + 1] += m.cn_start[i];
        }
        m.cn = pairs.into_iter().map(|(_, k)| k).collect();
        m
    }

    fn push_span(&mut self, start: usize, w: i64) {
        let len = self.pads.len() - start;
        if len >= 2 {
            self.spans.push((start, len, w));
        } else {
            self.pads.truncate(start);
        }
    }

    fn refresh_one(&mut self, k: usize, c: &Component) {
        let pi = self.pads[k].1;
        self.off[k] = if pi < c.pads.len() {
            c.pad_world_pos(&c.pads[pi]).sub(c.pos)
        } else {
            Pt::new(0, 0)
        };
    }

    /// Re-derive pad offsets of component `ci` after a rotation change.
    fn refresh_comp(&mut self, ci: usize, c: &Component) {
        for t in self.cn_start[ci]..self.cn_start[ci + 1] {
            let (s, l, _) = self.spans[self.cn[t]];
            for k in s..s + l {
                if self.pads[k].0 == ci {
                    self.refresh_one(k, c);
                }
            }
        }
    }

    fn nets_of(&self, ci: usize) -> &[usize] {
        &self.cn[self.cn_start[ci]..self.cn_start[ci + 1]]
    }

    fn net_cost(&self, k: usize, pos: &[Pt]) -> i64 {
        let (s, l, w) = self.spans[k];
        let (mut x0, mut x1, mut y0, mut y1) = (i64::MAX, i64::MIN, i64::MAX, i64::MIN);
        for t in s..s + l {
            let p = pos[self.pads[t].0].add(self.off[t]);
            x0 = x0.min(p.x);
            x1 = x1.max(p.x);
            y0 = y0.min(p.y);
            y1 = y1.max(p.y);
        }
        // i64 is exact: <= 2 x 1e9 nm span x weight 4 per net, ~1e13 summed over all nets.
        (x1 - x0 + y1 - y0) * w
    }

    fn total(&self, pos: &[Pt]) -> i64 {
        (0..self.spans.len()).map(|k| self.net_cost(k, pos)).sum()
    }
}

/// Weighted HPWL (nm x weight) of the current placement, including `cluster` pseudo-nets.
#[cfg(test)]
pub(crate) fn weighted_hpwl(state: &BoardState, clusters: &[Vec<String>]) -> i64 {
    let names: Vec<String> = state.components.keys().cloned().collect();
    let pos: Vec<Pt> = state.components.values().map(|c| c.pos).collect();
    NetModel::build(state, &names, clusters).total(&pos)
}

/// Deterministic SplitMix64 PRNG (fixed seed mixed with an FNV-1a hash of all refdes).
struct SplitMix(u64);

impl SplitMix {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }
    /// Uniform in `[-r, r]`, snapped to a 50 um grid.
    fn step(&mut self, r: i64) -> i64 {
        let v = (self.next() % (2 * r as u64 + 1)) as i64 - r;
        (v / 50_000) * 50_000
    }
}

/// Legality context for annealing moves: board bounds (+ polygon), courtyard gaps, keepouts.
struct ApCtx<'a> {
    rel: Vec<RectNm>,
    grp: Vec<usize>,
    mask: Vec<u8>,
    hv: Vec<i64>,
    keeps: &'a [Keepout],
    bounds: RectNm,
    poly: &'a [Pt],
    /// Courtyard margin to the outline: max(0.25 mm, copper-to-edge rule).
    edge: i64,
}

/// True when closed rect `r` lies inside polygon `poly`: its center is inside and no polygon
/// edge enters the open rect (separating-axis test; catches concave notches and slots that
/// cross a courtyard whose four corners are all inside).
fn rect_in_poly(r: RectNm, poly: &[Pt]) -> bool {
    if !tracera_core::point_in_polygon(r.center(), poly) {
        return false;
    }
    let cs = [
        Pt::new(r.min_x, r.min_y),
        Pt::new(r.max_x, r.min_y),
        Pt::new(r.max_x, r.max_y),
        Pt::new(r.min_x, r.max_y),
    ];
    (0..poly.len()).all(|k| {
        let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
        if a.x.max(b.x) <= r.min_x
            || a.x.min(b.x) >= r.max_x
            || a.y.max(b.y) <= r.min_y
            || a.y.min(b.y) >= r.max_y
        {
            return true;
        }
        let (mut lo, mut hi) = (false, false);
        for p in cs {
            let c = (b.x - a.x) as i128 * (p.y - a.y) as i128
                - (b.y - a.y) as i128 * (p.x - a.x) as i128;
            lo |= c < 0;
            hi |= c > 0;
        }
        !(lo && hi)
    })
}

impl ApCtx<'_> {
    #[inline(never)]
    fn legal(&self, i: usize, pos: &[Pt], c: &Component) -> bool {
        let b = shifted(self.rel[i], pos[i]);
        let e = b.expand(self.edge);
        let bd = self.bounds;
        if e.min_x < bd.min_x || e.min_y < bd.min_y || e.max_x > bd.max_x || e.max_y > bd.max_y {
            return false;
        }
        if self.poly.len() >= 3 && !rect_in_poly(e, self.poly) {
            return false;
        }
        for (j, (&r, &p)) in self.rel.iter().zip(pos).enumerate() {
            if j == i || self.grp[j] == self.grp[i] || self.mask[i] & self.mask[j] == 0 {
                continue;
            }
            let o = shifted(r, p);
            let g = AP_GAP + self.hv[i].max(self.hv[j]);
            if b.max_x.min(o.max_x) - b.min_x.max(o.min_x) + g > 0
                && b.max_y.min(o.max_y) - b.min_y.max(o.min_y) + g > 0
            {
                return false;
            }
        }
        self.keeps.iter().all(|k| {
            !keepout_applies_to_comp(k, c) || keepout_push(k, pos[i], b, bd, None).is_none()
        })
    }
}

/// HV extra pairwise separation per component (nets with clearance >= 0.50 mm).
#[inline(never)]
fn hv_extras(state: &BoardState, names: &[String]) -> Vec<i64> {
    let mut hv = vec![0_i64; names.len()];
    for net in state.nets.values() {
        let clr = state.net_clearance(&net.name);
        if clr >= 500_000 {
            let extra = (clr - 400_000).max(0);
            for pr in &net.pads {
                if let Ok(idx) = names.binary_search(&pr.refdes) {
                    hv[idx] = hv[idx].max(extra);
                }
            }
        }
    }
    hv
}

/// Board keepouts + milled cutouts (expanded by `margin`) as all-layer component keepouts.
#[inline(never)]
fn placement_keepouts(
    state: &BoardState,
    outline: &tracera_core::BoardOutline,
    margin: i64,
) -> Vec<Keepout> {
    let mut keepouts: Vec<Keepout> = state.keepouts.as_ref().clone();
    for cut in &outline.cutouts {
        if let Some(first) = cut.first() {
            let mut bb = RectNm::new(first.x, first.y, first.x, first.y);
            for &p in cut.iter().skip(1) {
                bb = bb.union(&RectNm::new(p.x, p.y, p.x, p.y));
            }
            keepouts.push(Keepout {
                label: "cutout".into(),
                shape: KeepoutShape::Rect(bb.expand(margin)),
                layers: KeepoutLayers::Both,
                block_copper: true,
                block_vias: true,
                block_components: true,
            block_pour: true,
            owner_ref: None,
        });
        }
    }
    keepouts
}

/// Courtyard bbox of `c` relative to its own center.
#[inline(never)]
fn rel_box(c: &Component) -> RectNm {
    let b = c.world_courtyard_bbox();
    RectNm::new(
        b.min_x - c.pos.x,
        b.min_y - c.pos.y,
        b.max_x - c.pos.x,
        b.max_y - c.pos.y,
    )
}

/// Relative box `r` translated to center `p`.
fn shifted(r: RectNm, p: Pt) -> RectNm {
    RectNm::new(r.min_x + p.x, r.min_y + p.y, r.max_x + p.x, r.max_y + p.y)
}

/// Clamp a center so the relative courtyard `r` stays `m` inside `bb` (centered if oversized).
fn clamp_rel(p: &mut Pt, r: RectNm, bb: RectNm, m: i64) {
    let (lx, hx) = (bb.min_x + m - r.min_x, bb.max_x - m - r.max_x);
    let (ly, hy) = (bb.min_y + m - r.min_y, bb.max_y - m - r.max_y);
    p.x = if lx > hx {
        (lx + hx) / 2
    } else {
        p.x.clamp(lx, hx)
    };
    p.y = if ly > hy {
        (ly + hy) / 2
    } else {
        p.y.clamp(ly, hy)
    };
}

/// Mark every free group root that drags `near()`/`beside()` followers dirty so the next
/// `resolve_placement` re-attaches the followers to the root's new position/rotation.
fn mark_roots_dirty(state: &mut BoardState, names: &[String], root: &[usize]) {
    let d = Arc::make_mut(&mut state.placement_dirty);
    for (i, &r) in root.iter().enumerate() {
        if r != usize::MAX && r != i {
            d.insert(names[r].clone());
        }
    }
}

/// Weighted-HPWL placement optimizer behind `autoplace()` / `legalize(optimize=true)`:
/// damped force-directed relaxation (x4 high-current, x3 USB/XTAL/SW nets, `cluster` pulls),
/// legalization, deterministic simulated annealing (fixed-seed SplitMix64, integer acceptance
/// `T/(T+dE)`, displacement + swap moves, ~400 iterations per free part, every move legal:
/// inside outline, >= 0.1 mm courtyard gap, keepouts/cutouts), discrete 90 deg rotation
/// optimization, then final legalization. Parts with `locked`, locked routes, `at(...)`,
/// `edge(...)`, `align(...)`, single-pad parts and edge-overhang connectors never move;
/// `near()`/`beside()` followers move rigidly with a free target (else stay put).
#[inline(never)]
pub fn optimize_placement(
    state: &mut BoardState,
    clusters: &[Vec<String>],
) -> Result<Vec<(String, i64)>, CoreError> {
    optimize_placement_traced(state, clusters, None)
}

/// Traced variant of [`optimize_placement`]; strictly observational when `trace` is `Some`.
#[inline(never)]
pub fn optimize_placement_traced(
    state: &mut BoardState,
    clusters: &[Vec<String>],
    trace: Option<&mut TraceRecorder>,
) -> Result<Vec<(String, i64)>, CoreError> {
    optimize_placement_with_rot_locks_traced(state, clusters, &BTreeSet::new(), trace)
}

#[allow(dead_code)]
#[inline(never)]
pub(crate) fn optimize_placement_with_rot_locks(
    state: &mut BoardState,
    clusters: &[Vec<String>],
    explicit_rot_refs: &BTreeSet<String>,
) -> Result<Vec<(String, i64)>, CoreError> {
    optimize_placement_with_rot_locks_traced(state, clusters, explicit_rot_refs, None)
}

#[inline(never)]
pub(crate) fn optimize_placement_with_rot_locks_traced(
    state: &mut BoardState,
    clusters: &[Vec<String>],
    explicit_rot_refs: &BTreeSet<String>,
    mut trace: Option<&mut TraceRecorder>,
) -> Result<Vec<(String, i64)>, CoreError> {
    resolve_placement_with_rot_locks_traced(state, false, explicit_rot_refs, trace.as_deref_mut())?;
    let outline = state
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::new("board(...) must be declared before autoplace()"))?
        .clone();
    let board_bbox = outline.bbox();
    let names: Vec<String> = state.components.keys().cloned().collect();
    let initial_pos: Vec<Pt> = state.components.values().map(|c| c.pos).collect();
    if names.len() <= 1 {
        return legalize_traced(state, trace);
    }
    let n = names.len();
    let idx_of = |r: &str| names.binary_search_by(|s| s.as_str().cmp(r)).ok();

    // 1. Classify: kind 0 = unconstrained, 1 = near()/beside() follower, 2 = other explicit placement.
    let mut kind = vec![0_u8; n];
    let mut parent = vec![usize::MAX; n];
    let mut base_free = vec![false; n];
    for (i, name) in names.iter().enumerate() {
        let c = &state.components[name];
        base_free[i] = !c.locked
            && c.pads.len() > 1
            && !c.allow_edge_overhang
            && !state.has_locked_route(name);
        if let Some(pc) = state.placement_dag.get(name) {
            kind[i] = 2;
            if let PlacementConstraint::Near { target_ref, .. }
            | PlacementConstraint::Beside { target_ref, .. } = pc
            {
                if let Some(t) = idx_of(target_ref) {
                    kind[i] = 1;
                    parent[i] = t;
                }
            }
        }
    }
    let mut root = vec![usize::MAX; n];
    for (i, r) in root.iter_mut().enumerate() {
        let mut cur = i;
        let mut steps = 0;
        while kind[cur] == 1 && steps <= n {
            cur = parent[cur];
            steps += 1;
        }
        if kind[cur] == 0 && base_free[cur] {
            *r = cur;
        }
    }
    // Pin groups that hold an immovable follower or are referenced by a non-rigid dependent (align).
    let mut bad = vec![false; n];
    for i in 0..n {
        if root[i] != usize::MAX && !base_free[i] {
            bad[root[i]] = true;
        }
    }
    for (k, pc) in state.placement_dag.iter() {
        if idx_of(k).is_some_and(|i| kind[i] == 1) {
            continue;
        }
        for d in pc.dependencies() {
            if let Some(j) = idx_of(d) {
                if root[j] != usize::MAX {
                    bad[root[j]] = true;
                }
            }
        }
    }
    for r in root.iter_mut() {
        if *r != usize::MAX && bad[*r] {
            *r = usize::MAX;
        }
    }
    let mut pin: Vec<bool> = kind.iter().map(|&k| k != 0).collect();
    let roots: Vec<usize> = (0..n).filter(|&i| root[i] == i).collect();

    let keeps = placement_keepouts(state, &outline, AP_EDGE);
    let mut primary_ic: (usize, usize) = (0, usize::MAX);
    let mut rel: Vec<RectNm> = Vec::with_capacity(n);
    let mut mask: Vec<u8> = Vec::with_capacity(n);
    for (i, c) in state.components.values().enumerate() {
        rel.push(rel_box(c));
        mask.push(if c.occupies_both_sides() {
            3
        } else if c.is_bottom() {
            2
        } else {
            1
        });
        if c.pads.len() >= 20 && c.pads.len() > primary_ic.0 {
            primary_ic = (c.pads.len(), i);
        }
    }

    // 2. Damped force-directed relaxation over free group roots (20 deterministic iterations).
    let mut pos: Vec<Pt> = initial_pos.clone();
    let mut model = NetModel::build(state, &names, clusters);
    if roots.contains(&primary_ic.1) {
        let pi = primary_ic.1;
        let mut p = pos[pi];
        clamp_rel(&mut p, rel[pi], board_bbox, 0);
        if p != pos[pi] {
            pos[pi] = board_bbox.center();
        }
    }
    let anchored: Vec<bool> = (0..n)
        .map(|i| root[i] != i || i == primary_ic.1 || model.nets_of(i).is_empty())
        .collect();
    if anchored.iter().any(|a| !a) {
        // i64 force accumulators: <= 64 pads x 1e9 nm x weight 24 x nets/part stays < 1e15.
        let mut tx: Vec<i64> = vec![0; n];
        let mut ty: Vec<i64> = vec![0; n];
        let mut tw: Vec<i64> = vec![0; n];
        for _iter in 0..20 {
            tx.fill(0);
            ty.fill(0);
            tw.fill(0);
            for &(s, l, w) in &model.spans {
                let (mut sx, mut sy) = (0_i64, 0_i64);
                for t in s..s + l {
                    let p = pos[model.pads[t].0].add(model.off[t]);
                    sx += p.x;
                    sy += p.y;
                }
                let wt = if l == 2 { 6 } else { 3 } * w;
                let den = (l - 1) as i64;
                for t in s..s + l {
                    let ci = model.pads[t].0;
                    if anchored[ci] {
                        continue;
                    }
                    let o = model.off[t];
                    let p = pos[ci].add(o);
                    tx[ci] += wt * ((sx - p.x) / den - o.x);
                    ty[ci] += wt * ((sy - p.y) / den - o.y);
                    tw[ci] += wt;
                }
            }
            for ci in 0..n {
                if anchored[ci] || tw[ci] == 0 {
                    continue;
                }
                let (gx, gy) = ((tx[ci] / tw[ci]) as i64, (ty[ci] / tw[ci]) as i64);
                pos[ci].x += (gx - pos[ci].x) / 4;
                pos[ci].y += (gy - pos[ci].y) / 4;
                clamp_rel(&mut pos[ci], rel[ci], board_bbox, 500_000);
            }
            // Mild courtyard repulsion so connected parts fan out cleanly
            for i in 0..n {
                for j in (i + 1)..n {
                    let (ai, aj) = (anchored[i], anchored[j]);
                    if (ai && aj) || mask[i] & mask[j] == 0 {
                        continue;
                    }
                    let bi = shifted(rel[i], pos[i]).expand(250_000);
                    let bj = shifted(rel[j], pos[j]).expand(250_000);
                    let ox = bi.max_x.min(bj.max_x) - bi.min_x.max(bj.min_x);
                    let oy = bi.max_y.min(bj.max_y) - bi.min_y.max(bj.min_y);
                    if ox <= 0 || oy <= 0 {
                        continue;
                    }
                    let (sx, sy) = if ox <= oy {
                        (
                            if pos[i].x <= pos[j].x {
                                -(ox / 2)
                            } else {
                                ox / 2
                            },
                            0,
                        )
                    } else {
                        (
                            0,
                            if pos[i].y <= pos[j].y {
                                -(oy / 2)
                            } else {
                                oy / 2
                            },
                        )
                    };
                    if !ai {
                        pos[i].x += if aj { sx } else { sx / 2 };
                        pos[i].y += if aj { sy } else { sy / 2 };
                        clamp_rel(&mut pos[i], rel[i], board_bbox, 500_000);
                    }
                    if !aj {
                        pos[j].x -= if ai { sx } else { sx / 2 };
                        pos[j].y -= if ai { sy } else { sy / 2 };
                        clamp_rel(&mut pos[j], rel[j], board_bbox, 500_000);
                    }
                }
            }
        }
    }
    for (i, c) in Arc::make_mut(&mut state.components)
        .values_mut()
        .enumerate()
    {
        if root[i] == i {
            let prev_pos = c.pos;
            c.pos = pos[i];
            if let Some(tr) = trace.as_deref_mut() {
                tr.emit_move(&c.refdes, prev_pos, c.pos, c.rot_mdeg, c.rot_mdeg, MoveWhy::Optimize);
            }
        }
    }
    mark_roots_dirty(state, &names, &root);
    legalize_impl(state, &pin, explicit_rot_refs, trace.as_deref_mut())?;
    // Re-attach followers to their (possibly shoved) roots so groups start rigidly consistent.
    mark_roots_dirty(state, &names, &root);
    resolve_placement_with_rot_locks_traced(state, false, explicit_rot_refs, trace.as_deref_mut())?;

    // 3. Deterministic simulated annealing on weighted HPWL with strictly legal moves.
    for (i, c) in state.components.values().enumerate() {
        pos[i] = c.pos;
        rel[i] = rel_box(c);
    }
    model = NetModel::build(state, &names, clusters);
    // Group members CSR (free root -> members incl. rigid near()/beside() followers)
    let mut mem: Vec<(usize, usize)> = (0..n)
        .filter(|&i| root[i] != usize::MAX)
        .map(|i| (root[i], i))
        .collect();
    tracera_core::compact_sort(&mut mem);
    let mut mem_start = vec![0_usize; n + 1];
    for &(r, _) in &mem {
        mem_start[r + 1] += 1;
    }
    for i in 0..n {
        mem_start[i + 1] += mem_start[i];
    }
    let mut ctx = ApCtx {
        rel,
        grp: (0..n)
            .map(|i| {
                if root[i] == usize::MAX {
                    usize::MAX - 1 - i
                } else {
                    root[i]
                }
            })
            .collect(),
        mask,
        hv: hv_extras(state, &names),
        keeps: &keeps,
        bounds: board_bbox,
        // Full outline polygon (incl. corner_radius arcs) so concave notches are never crossed.
        poly: &outline.outer,
        edge: AP_EDGE.max(state.rules.min_copper_to_edge_nm),
    };
    // Parts left illegal by legalize() (rounded corner, notch, circular keepout): any legal move
    // of them is accepted, and the best state ranks (illegal count, cost).
    let cref: Vec<&Component> = state.components.values().collect();
    let mut bad: Vec<bool> = (0..n).map(|i| !ctx.legal(i, &pos, cref[i])).collect();
    let mut nbad = bad.iter().filter(|&&b| b).count();
    let netless = |g: usize| model.nets_of(g).is_empty();
    // Roots on >= 1 weighted net anneal; net-less roots only move while illegal (no random walk).
    let sa: Vec<usize> = roots
        .iter()
        .copied()
        .filter(|&r| !netless(r) || bad[r])
        .collect();
    if !sa.is_empty() {
        let mut seed = 0xCBF2_9CE4_8422_2325_u64;
        for b in names.iter().flat_map(|s| s.bytes()) {
            seed = (seed ^ b as u64).wrapping_mul(0x0100_0000_01B3);
        }
        let mut rng = SplitMix(seed ^ 0x7472_6163_6572_6121);
        let iters = (sa.len() * 1000).clamp(1000, 60_000);
        let span = (board_bbox.width().max(board_bbox.height()) / 2).max(1_000_000);
        let mut cost = model.total(&pos);
        let t0 = (cost / model.spans.len().max(1) as i64 / 16).max(100_000);
        let mut best = (nbad, cost);
        let mut best_pos = pos.clone();
        let mut stamp = vec![0_usize; model.spans.len()];
        let mut touched: Vec<usize> = Vec::new();
        let mut moved: Vec<(usize, Pt)> = Vec::new();
        for it in 0..iters {
            let rem = (iters - it) as i64;
            let temp = t0 * rem / iters as i64 * rem / iters as i64;
            let rad = (span * rem / iters as i64).max(500_000);
            moved.clear();
            let a = sa[rng.below(sa.len())];
            let (da, b) = if sa.len() >= 2 && rng.below(4) == 0 {
                let b = sa[rng.below(sa.len())];
                (pos[b].sub(pos[a]), b)
            } else {
                (Pt::new(rng.step(rad), rng.step(rad)), usize::MAX)
            };
            if da == Pt::new(0, 0) || a == b {
                continue;
            }
            for (g, d) in [(a, da), (b, Pt::new(-da.x, -da.y))] {
                if g != usize::MAX {
                    for &(_, m) in &mem[mem_start[g]..mem_start[g + 1]] {
                        moved.push((m, d));
                    }
                }
            }
            touched.clear();
            for &(m, _) in &moved {
                for &k in model.nets_of(m) {
                    if stamp[k] != it + 1 {
                        stamp[k] = it + 1;
                        touched.push(k);
                    }
                }
            }
            let old: i64 = touched.iter().map(|&k| model.net_cost(k, &pos)).sum();
            for &(m, d) in &moved {
                pos[m] = pos[m].add(d);
            }
            let ok = moved.iter().all(|&(m, _)| ctx.legal(m, &pos, cref[m]));
            let delta = if ok {
                touched
                    .iter()
                    .map(|&k| model.net_cost(k, &pos))
                    .sum::<i64>()
                    - old
            } else {
                0
            };
            let fix = moved.iter().any(|&(m, _)| bad[m]);
            let accept = ok
                && (fix || !(netless(a) || b != usize::MAX && netless(b)))
                && (fix
                    || delta <= 0
                    || (temp > 0 && rng.next() % ((temp + delta) as u64) < (temp as u64)));
            if accept {
                cost += delta;
                for &(m, _) in &moved {
                    nbad -= bad[m] as usize;
                    bad[m] = false;
                }
                if (nbad, cost) < best {
                    best = (nbad, cost);
                    best_pos.copy_from_slice(&pos);
                }
            } else {
                for &(m, d) in &moved {
                    pos[m] = pos[m].sub(d);
                }
            }
        }
        pos = best_pos;
    }

    // 4. Discrete 90 deg rotation optimization (strict weighted-HPWL decrease, legal only).
    let comps = Arc::make_mut(&mut state.components);
    for (i, c) in comps.values_mut().enumerate() {
        if root[i] != usize::MAX {
            let prev_pos = c.pos;
            c.pos = pos[i];
            if let Some(tr) = trace.as_deref_mut() {
                tr.emit_move(&c.refdes, prev_pos, c.pos, c.rot_mdeg, c.rot_mdeg, MoveWhy::Optimize);
            }
        }
    }
    for &r in &roots {
        if mem_start[r + 1] - mem_start[r] != 1 {
            continue;
        }
        let Some(c) = comps.get_mut(&names[r]) else {
            continue;
        };
        // A part still illegal after annealing (no room at its rotation) is re-inserted at the
        // best legal grid position over all four rotations (ties -> nearest).
        let (orig, p0) = (c.rot_mdeg, pos[r]);
        let bad0 = !ctx.legal(r, &pos, c);
        let step = (board_bbox.width().max(board_bbox.height()) / 160).max(200_000);
        let (nx, ny) = if bad0 {
            (board_bbox.width() / step, board_bbox.height() / step)
        } else {
            (0, 0)
        };
        let mut best = (i64::MAX, 0_i64, orig, p0);
        for cand in [orig, 0, 90_000, 180_000, 270_000] {
            if cand == orig && best.0 != i64::MAX {
                continue;
            }
            c.rot_mdeg = cand;
            model.refresh_comp(r, c);
            ctx.rel[r] = rel_box(c);
            for g in 0..(nx + 1) * (ny + 1) {
                pos[r] = if bad0 {
                    Pt::new(
                        board_bbox.min_x + g % (nx + 1) * step,
                        board_bbox.min_y + g / (nx + 1) * step,
                    )
                } else {
                    p0
                };
                if (cand != orig || bad0) && !ctx.legal(r, &pos, c) {
                    continue;
                }
                let h: i64 = model
                    .nets_of(r)
                    .iter()
                    .map(|&k| model.net_cost(k, &pos))
                    .sum();
                let d = (pos[r].x - p0.x).abs() + (pos[r].y - p0.y).abs();
                if (h, d) < (best.0, best.1) {
                    best = (h, d, cand, pos[r]);
                }
            }
        }
        (c.rot_mdeg, pos[r], c.pos) = (best.2, best.3, best.3);
        if let Some(tr) = trace.as_deref_mut() {
            tr.emit_move(&c.refdes, p0, c.pos, orig, c.rot_mdeg, MoveWhy::Optimize);
        }
        model.refresh_comp(r, c);
        ctx.rel[r] = rel_box(c);
    }

    // 5. Re-attach followers + final strict overlap & keepout legalization. Only follower-carrying
    // group roots stay pinned (near()/beside() offsets exact); explicit parts are unpinned so any
    // conflicts among them resolve exactly like plain legalize() (annealed parts already clear them).
    for (i, p) in pin.iter_mut().enumerate() {
        *p = roots.contains(&i) && mem_start[i + 1] - mem_start[i] > 1;
    }
    mark_roots_dirty(state, &names, &root);
    legalize_impl(state, &pin, explicit_rot_refs, trace)?;
    Ok(moved_since(state, names, initial_pos))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::eval::eval_script;
    use tracera_core::{Net, NetClass, NoopHooks};

    const SRC: &str = "board(40,30)\nU1=soic(8,unused=\"nc\")|at(20,15)\nJ1=header(1,4)|edge(\"west\",inset=2.5)\nR1=res(\"0603\",\"10k\")|at(36,27)\nR2=res(\"0603\",\"10k\")|at(4,27)\nC1=cap(\"0603\",\"100n\")|at(36,3)\nL1=ind(\"0805\",\"4u7\")|at(5,4)\nR3=res(\"0603\",\"1k\")|at(30,24)|lock()\nC2=cap(\"0603\",\"1u\")|near(U1.8,gap=1.0)\nnet(\"SIG1\",[J1.1,R1.1])\nnet(\"SIG2\",[R1.2,U1.1])\nnet(\"SW\",[U1.2,L1.1])\nnet(\"VOUT\",[L1.2,C1.1,J1.2])\nnet(\"FB\",[R2.1,U1.3])\nnet(\"FB2\",[R2.2,J1.3,R3.1])\nnet(\"V3\",[U1.8,C2.1])\nC9=cap(\"0603\",\"1u\")|at(25,4)\n";
    const FREE: [&str; 5] = ["R1", "R2", "C1", "L1", "C9"];

    /// Board where R1/R2/C1/L1 are free (DAG entry dropped, scattered start positions).
    fn board() -> BoardState {
        let mut st = BoardState::new();
        eval_script(&mut st, SRC, &mut NoopHooks).unwrap();
        for r in FREE {
            Arc::make_mut(&mut st.placement_dag).remove(r);
        }
        st
    }

    fn pos_of(st: &BoardState) -> Vec<(Pt, i32)> {
        st.components
            .values()
            .map(|c| (c.pos, c.rot_mdeg))
            .collect()
    }

    #[test]
    fn net_weight_classes() {
        let mk = |name: &str, cur: Option<i64>, w: Option<i64>| Net {
            name: name.into(),
            pads: vec![],
            class: NetClass {
                current_ma: cur,
                width_nm: w,
                ..NetClass::default()
            },
            power_source: false,
        };
        assert_eq!(net_weight(&mk("VIN", Some(2_000), None)), 4);
        assert_eq!(net_weight(&mk("VIN", None, Some(800_000))), 4);
        assert_eq!(net_weight(&mk("VIN", Some(1_000), Some(500_000))), 1);
        for n in ["USB_DP", "XTAL_IN", "SW", "sw1", "LX_BUCK", "BUCK_SW", "PH"] {
            assert_eq!(net_weight(&mk(n, None, None)), 3, "{n}");
        }
        for n in ["SWDIO", "SWCLK", "PHY_RX", "LXA", "SIG"] {
            assert_eq!(net_weight(&mk(n, None, None)), 1, "{n}");
        }
    }

    #[test]
    fn autoplace_anneal_drops_weighted_hpwl_deterministically() {
        let mut a = board();
        let before = weighted_hpwl(&a, &[]);
        let pinned: Vec<(String, Pt, i32)> = ["U1", "J1", "R3", "C2", "C9"]
            .iter()
            .map(|r| {
                (
                    r.to_string(),
                    a.components[*r].pos,
                    a.components[*r].rot_mdeg,
                )
            })
            .collect();
        optimize_placement(&mut a, &[]).unwrap();
        let after = weighted_hpwl(&a, &[]);
        assert!(
            after < before,
            "weighted HPWL must drop: {before} -> {after}"
        );
        eprintln!("weighted HPWL before={before} after={after}");
        // locked / at() / edge() / near(pinned target) parts and net-less free C9 never move
        for (r, p, rot) in &pinned {
            assert_eq!(
                (a.components[r].pos, a.components[r].rot_mdeg),
                (*p, *rot),
                "{r} moved"
            );
        }
        // Zero courtyard overlaps & every part inside the board
        let bb = a.outline.as_ref().unwrap().bbox();
        let cs: Vec<&Component> = a.components.values().collect();
        for (i, ci) in cs.iter().enumerate() {
            let bi = ci.world_courtyard_bbox();
            assert!(
                bi.min_x >= bb.min_x
                    && bi.max_x <= bb.max_x
                    && bi.min_y >= bb.min_y
                    && bi.max_y <= bb.max_y
            );
            for cj in &cs[i + 1..] {
                if layers_collide(ci, cj) {
                    assert!(
                        !bi.strictly_overlaps(&cj.world_courtyard_bbox()),
                        "{} x {}",
                        ci.refdes,
                        cj.refdes
                    );
                }
            }
        }
        // Two runs are bit-identical
        let mut b = board();
        optimize_placement(&mut b, &[]).unwrap();
        assert_eq!(pos_of(&a), pos_of(&b));
    }

    #[test]
    fn autoplace_moves_free_target_with_near_follower_rigidly() {
        let src = "board(40,30)\nJ1=header(1,2)|edge(\"west\",inset=2.5)\nU1=soic(8,unused=\"nc\")|at(34,25)\nC1=cap(\"0603\",\"1u\")|near(U1.8,gap=1.0)\nnet(\"A\",[J1.1,U1.1])\nnet(\"B\",[J1.2,U1.2])\nnet(\"V\",[U1.8,C1.1])\n";
        let mut st = BoardState::new();
        eval_script(&mut st, src, &mut NoopHooks).unwrap();
        Arc::make_mut(&mut st.placement_dag).remove("U1");
        let (u0, c0) = (st.components["U1"].pos, st.components["C1"].pos);
        let before = weighted_hpwl(&st, &[]);
        optimize_placement(&mut st, &[]).unwrap();
        let (u1, c1) = (st.components["U1"].pos, st.components["C1"].pos);
        assert!(weighted_hpwl(&st, &[]) < before);
        assert_ne!(u0, u1, "free U1 should move toward J1");
        if st.components["U1"].rot_mdeg == 0 {
            assert_eq!(
                c1.sub(u1),
                c0.sub(u0),
                "near() follower must keep its offset"
            );
        }
    }

    #[test]
    fn autoplace_crowded_followers_stay_attached_and_legal() {
        let mut src = String::from("board(30,24)\nJ1=header(1,4)|edge(\"west\",inset=2.5)\nU1=soic(8,unused=\"nc\")|at(20,12)\nC1=cap(\"0603\",\"1u\")|near(U1.8,gap=0.6)\nC2=cap(\"0603\",\"1u\")|near(U1.4,gap=0.6)\nC3=cap(\"0603\",\"1u\")|near(U1.5,gap=0.6)\nnet(\"V\",[U1.8,C1.1,J1.4])\nnet(\"G\",[U1.4,C2.1,C3.2])\n");
        for i in 1..=8 {
            src.push_str(&format!("R{i}=res(\"0603\",\"1k\")\nnet(\"S{i}\",[R{i}.1,U1.{}])\nnet(\"T{i}\",[R{i}.2,J1.{}])\n", (i % 3) + 1, (i % 3) + 1));
        }
        let mut st = BoardState::new();
        eval_script(&mut st, &src, &mut NoopHooks).unwrap();
        Arc::make_mut(&mut st.placement_dag).remove("U1");
        optimize_placement(&mut st, &[]).unwrap();
        let after = pos_of(&st);
        resolve_placement(&mut st, true).unwrap();
        assert_eq!(
            pos_of(&st),
            after,
            "near() followers must stay exactly attached"
        );
        let cs: Vec<&Component> = st.components.values().collect();
        for (i, ci) in cs.iter().enumerate() {
            for cj in &cs[i + 1..] {
                if layers_collide(ci, cj) {
                    let o = ci.world_courtyard_bbox();
                    assert!(
                        !o.strictly_overlaps(&cj.world_courtyard_bbox()),
                        "{} x {}",
                        ci.refdes,
                        cj.refdes
                    );
                }
            }
        }
    }

    #[test]
    fn cluster_tightens_member_bbox() {
        let span = |st: &BoardState| {
            let (a, b) = (st.components["R1"].pos, st.components["R2"].pos);
            (a.x - b.x).abs() + (a.y - b.y).abs()
        };
        let mut plain = board();
        optimize_placement(&mut plain, &[]).unwrap();
        let cl = vec![vec!["R1".to_string(), "R2".to_string()]];
        let mut clustered = board();
        let before = weighted_hpwl(&clustered, &cl);
        optimize_placement(&mut clustered, &cl).unwrap();
        assert!(weighted_hpwl(&clustered, &cl) < before);
        assert!(
            span(&clustered) < span(&plain),
            "cluster: {} vs plain {}",
            span(&clustered),
            span(&plain)
        );
    }

    fn run(src: &str) -> BoardState {
        let mut st = BoardState::new();
        eval_script(&mut st, src, &mut NoopHooks).unwrap();
        st
    }

    fn overlaps(st: &BoardState) -> usize {
        let cs: Vec<&Component> = st.components.values().collect();
        let mut n = 0;
        for (i, a) in cs.iter().enumerate() {
            for b in &cs[i + 1..] {
                let bb = b.world_courtyard_bbox();
                n += (layers_collide(a, b) && a.world_courtyard_bbox().strictly_overlaps(&bb))
                    as usize;
            }
        }
        n
    }

    /// Parts whose courtyard leaves the outline polygon (notches, rounded corners).
    fn outside(st: &BoardState) -> Vec<String> {
        let poly = &st.outline.as_ref().unwrap().outer;
        st.components
            .values()
            .filter(|c| !rect_in_poly(c.world_courtyard_bbox(), poly))
            .map(|c| c.refdes.clone())
            .collect()
    }

    #[test]
    fn rect_in_poly_rejects_crossing_slots_and_notches() {
        let u = [
            (0, 0),
            (30, 0),
            (30, 20),
            (18, 20),
            (18, 8),
            (12, 8),
            (12, 20),
            (0, 20),
        ]
        .map(|(x, y)| Pt::new(x * 1_000_000, y * 1_000_000));
        let r = |a: i64, b: i64, c: i64, d: i64| {
            RectNm::new(a * 1_000_000, b * 1_000_000, c * 1_000_000, d * 1_000_000)
        };
        assert!(rect_in_poly(r(2, 2, 10, 6), &u));
        assert!(
            rect_in_poly(r(0, 0, 30, 8), &u),
            "touching the boundary is inside"
        );
        // all four corners inside the two arms, but the slot crosses the courtyard
        assert!(!rect_in_poly(r(5, 10, 25, 15), &u));
        assert!(!rect_in_poly(r(13, 10, 17, 15), &u), "inside the slot");
        assert!(!rect_in_poly(r(10, 5, 20, 12), &u), "notch vertices inside");
    }

    #[test]
    fn autoplace_keeps_courtyards_inside_concave_and_rounded_outlines() {
        // Repro: base DRC 0, old autoplace dragged U1 across the notch ("U1.9 outside outline").
        let mut notch = String::from("board_poly([(0,0),(50,0),(50,40),(28,40),(28,10),(22,10),(22,40),(0,40)])\nJ1=header(4,1)|at(8,25)|lock()\nJ2=header(4,1)|at(42,25)|lock()\nU1=lqfp(32,pitch=0.8,body=7.0,unused=\"nc\")\n");
        for k in 1..=4 {
            notch.push_str(&format!(
                "net(\"A{k}\",[J1.{k},U1.{k}])\nnet(\"B{k}\",[J2.{k},U1.{}])\n",
                k + 16
            ));
        }
        // Unplaced parts start in the rounded corner; polygon-aware legalize() AND autoplace()
        // must both pull them cleanly inside the rounded/concave outline (net-less C1 included).
        let round = "board(20,15)|corner_radius(r=4)\nJ1=header(1,2)|at(10,7.5)|lock()\nR1=res(\"0603\",\"1k\")\nC1=cap(\"0805\",\"1u\")\nnet(\"A\",[J1.1,R1.1])\n";
        assert_eq!(outside(&run(&format!("{round}legalize()\n"))), Vec::<String>::new());
        for src in [notch.as_str(), round] {
            let st = run(&format!("{src}autoplace()\n"));
            assert_eq!(outside(&st), Vec::<String>::new(), "{src}");
            assert_eq!(overlaps(&st), 0, "{src}");
        }
    }

    #[test]
    fn autoplace_never_worse_than_legalize_for_conflicting_explicit_parts() {
        // Two edge() headers on the same spot, and two near() caps on the same pad: plain
        // legalize() separates them, so autoplace() (which no longer pins them) must too.
        let a = "board(30,20)\nJ1=header(1,3)|edge(\"west\",inset=2.5)\nJ2=header(1,3)|edge(\"west\",inset=2.5)\nR1=res(\"0603\",\"1k\")\nR2=res(\"0603\",\"1k\")\nnet(\"A\",[J1.1,R1.1])\nnet(\"B\",[J2.1,R2.1])\nnet(\"C\",[R1.2,R2.2])\n";
        let b = "board(30,20)\nU1=soic(8,unused=\"nc\")|at(15,10)\nC1=cap(\"0603\",\"100n\")|near(U1.8,gap=0.8)\nC2=cap(\"0603\",\"100n\")|near(U1.8,gap=0.8)\nR1=res(\"0603\",\"1k\")\nnet(\"V\",[U1.8,C1.1,C2.1])\nnet(\"G\",[U1.4,C1.2,C2.2,R1.1])\nnet(\"S\",[U1.1,R1.2])\n";
        for src in [a, b] {
            let lg = run(&format!("{src}legalize()\n"));
            let ap = run(&format!("{src}autoplace()\n"));
            assert!(overlaps(&ap) <= overlaps(&lg), "{src}");
            assert_eq!(overlaps(&ap), 0, "{src}");
        }
        let ap = run(&format!("{a}autoplace()\n"));
        assert_eq!(ap.components["J1"].pos.x, 2_500_000, "edge() axis kept");
        assert_eq!(ap.components["J2"].pos.x, 2_500_000, "edge() axis kept");
        let ap = run(&format!("{b}autoplace()\n"));
        assert_eq!(
            ap.components["U1"].pos,
            Pt::new(15_000_000, 10_000_000),
            "at() kept"
        );
    }

    #[test]
    fn b4_polygon_clamping_rounded_edge_axis_and_concave_notch_edge() {
        // 1. Triangle (3 verts) and Diamond (4 verts, non-axis-aligned) clamp components inside
        let tri = run(
            "board_poly([(0,0),(40,0),(20,30)])\nR1 = res(\"0603\", \"1k\") | at(35, 25)\nlegalize()\n",
        );
        assert_eq!(outside(&tri), Vec::<String>::new(), "triangle clamp failed");

        let dia = run(
            "board_poly([(20,0),(40,20),(20,40),(0,20)])\nR1 = res(\"0603\", \"1k\") | at(36, 36)\nlegalize()\n",
        );
        assert_eq!(outside(&dia), Vec::<String>::new(), "diamond clamp failed");

        // 2. edge("west", inset=2.5) on rounded board preserves x=2.5mm inset axis while clearing corner arc
        let rounded = run(
            "board(30, 20) | corner_radius(4.0)\nJ1 = header(1, 3, pitch=2.54) | edge(\"west\", inset=2.5, offset=5.0)\nlegalize()\n",
        );
        assert_eq!(
            rounded.components["J1"].pos.x, 2_500_000,
            "edge(west) must preserve inset axis on rounded board, got {:?}",
            rounded.components["J1"].pos
        );
        assert_eq!(outside(&rounded), Vec::<String>::new(), "J1 must clear rounded corner");

        // 3. Concave U-notch edge("north") midpoint in void errors clearly; arm offset succeeds
        let mut st_u = BoardState::new();
        let err = eval_script(
            &mut st_u,
            "board_poly([(0,0),(50,0),(50,40),(28,40),(28,10),(22,10),(22,40),(0,40)])\nJ1 = usb_c() | edge(\"north\")\n",
            &mut NoopHooks,
        )
        .unwrap_err();
        assert!(
            err.msg.contains("non-rectangular") && err.msg.contains("at(x, y)"),
            "unexpected U-notch edge err: {}",
            err.msg
        );
        let ok_arm = run(
            "board_poly([(0,0),(50,0),(50,40),(28,40),(28,10),(22,10),(22,40),(0,40)])\nJ1 = header(1, 2) | edge(\"north\", inset=2.5, offset=-14.0)\nlegalize()\n",
        );
        assert_eq!(outside(&ok_arm), Vec::<String>::new());

        // 4. Narrow concave arm does not oscillate and lands cleanly inside the polygon
        let narrow = run(
            "board_poly([(0,0),(30,0),(30,14),(5,14),(5,30),(0,30)])\nU1 = soic(8) | at(2.0, 24.0)\nlegalize()\n",
        );
        assert_eq!(outside(&narrow), Vec::<String>::new(), "narrow concave arm must converge inside");
    }

    fn make_esp32_like_module() -> Component {
        // Mirrors pkg:esp32_s3_wroom_1: body [-9..9] x [-12.75..12.75], copper pads max_y = +5.70 mm,
        // antenna overhang zone +6.25..+12.75 mm (local +Y / North), edge_datum_local = (0, 0).
        let pads = vec![
            tracera_core::Pad {
                id: "1".into(),
                pos: Pt::new(-8_750_000, 5_250_000),
                size: (1_500_000, 900_000),
                rot_mdeg: 0,
                shape: tracera_core::PadShape::Rect,
                hole_type: tracera_core::HoleType::None,
                drill_nm: 0,
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: vec![],
                pin_type: tracera_core::PinType::PwrIn,
                thermal_relief: true,
                fine_pitch: false,
            },
            tracera_core::Pad {
                id: "15".into(),
                pos: Pt::new(0, -12_500_000),
                size: (900_000, 1_500_000),
                rot_mdeg: 0,
                shape: tracera_core::PadShape::Rect,
                hole_type: tracera_core::HoleType::None,
                drill_nm: 0,
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: vec![],
                pin_type: tracera_core::PinType::Bidir,
                thermal_relief: true,
                fine_pitch: false,
            },
            tracera_core::Pad {
                id: "40".into(),
                pos: Pt::new(8_750_000, 5_250_000),
                size: (1_500_000, 900_000),
                rot_mdeg: 0,
                shape: tracera_core::PadShape::Rect,
                hole_type: tracera_core::HoleType::None,
                drill_nm: 0,
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: vec![],
                pin_type: tracera_core::PinType::PwrIn,
                thermal_relief: true,
                fine_pitch: false,
            },
        ];
        Component {
            refdes: "U3".into(),
            footprint_name: "ESP32-S3-WROOM-1".into(),
            value: "ESP32-S3-WROOM-1".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: tracera_core::MountType::Smd,
            dnp: false,
            side: tracera_core::Layer::Top,
            pos: Pt::new(0, 0),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: true,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::new(-9_750_000, -13_500_000, 9_750_000, 13_000_000),
            body: RectNm::new(-9_000_000, -12_750_000, 9_000_000, 12_750_000),
            pads,
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: vec![],
            thermal_vias: vec![],
        }
    }

    #[test]
    fn test_r4_edge_overhang_infers_north_face_datum_rot_lock_and_at_legalize() {
        let board_bb = RectNm::new(0, 0, 50_000_000, 40_000_000);
        // 1. North overhang module on edge("north", inset=0): rot stays 0°, datum shifts to y=+6.20mm
        //    so ALL copper pads stay >= 0.50 mm inside board edge while antenna overhangs +Y!
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(tracera_core::BoardOutline::rect(50_000_000, 40_000_000, 1_600_000, 1)));
        Arc::make_mut(&mut st.components).insert("U3".into(), make_esp32_like_module());
        Arc::make_mut(&mut st.placement_dag).insert(
            "U3".into(),
            PlacementConstraint::Edge {
                side: CardinalDir::North,
                inset_nm: 0,
                offset_nm: 0,
            },
        );
        Arc::make_mut(&mut st.placement_dirty).insert("U3".into());
        resolve_placement(&mut st, false).unwrap();
        let u3 = &st.components["U3"];
        assert_eq!(u3.rot_mdeg, 0, "north-overhang module on edge('north') must NOT flip 180 deg");
        assert_eq!(u3.pos, Pt::new(25_000_000, 33_800_000), "edge datum must shift to +6.20mm");
        for p in &u3.pads {
            let pb = RectNm::from_center_size(u3.pad_world_pos(p), p.size.0, p.size.1);
            assert!(pb.max_y <= board_bb.max_y - 500_000, "pad {} too close to north edge: {:?}", p.id, pb);
            assert!(pb.min_y >= board_bb.min_y, "pad {} outside south edge: {:?}", p.id, pb);
        }
        assert!(u3.world_body_oriented().bbox().max_y > board_bb.max_y, "antenna must overhang north edge");

        // 2. Check all 4 sides for North-overhang module: East->270°, South->180°, West->90°
        for (side, exp_rot) in [
            (CardinalDir::East, 270_000),
            (CardinalDir::South, 180_000),
            (CardinalDir::West, 90_000),
        ] {
            let mut s2 = BoardState::new();
            s2.outline = Some(Arc::new(tracera_core::BoardOutline::rect(50_000_000, 40_000_000, 1_600_000, 1)));
            Arc::make_mut(&mut s2.components).insert("U3".into(), make_esp32_like_module());
            Arc::make_mut(&mut s2.placement_dag).insert(
                "U3".into(),
                PlacementConstraint::Edge { side, inset_nm: 0, offset_nm: 0 },
            );
            Arc::make_mut(&mut s2.placement_dirty).insert("U3".into());
            resolve_placement(&mut s2, false).unwrap();
            assert_eq!(s2.components["U3"].rot_mdeg, exp_rot, "side={:?}", side);
        }

        // 3. Explicit rot(0) lock prevents edge("south") from overwriting rotation to 180°
        let mut s_lock = BoardState::new();
        s_lock.outline = Some(Arc::new(tracera_core::BoardOutline::rect(50_000_000, 40_000_000, 1_600_000, 1)));
        Arc::make_mut(&mut s_lock.components).insert("U3".into(), make_esp32_like_module());
        Arc::make_mut(&mut s_lock.placement_dag).insert(
            "U3".into(),
            PlacementConstraint::Edge {
                side: CardinalDir::South,
                inset_nm: 0,
                offset_nm: 0,
            },
        );
        Arc::make_mut(&mut s_lock.placement_dirty).insert("U3".into());
        let mut rot_locks = BTreeSet::new();
        rot_locks.insert("U3".to_string());
        resolve_placement_with_rot_locks(&mut s_lock, false, &rot_locks).unwrap();
        assert_eq!(s_lock.components["U3"].rot_mdeg, 0, "explicit rot(0) must not be overwritten");

        // 4. usb_c("16p_m12") keeps South overhang face and (0, 0) edge datum untouched
        let st_usb = run("board(50, 40)\nJ1 = usb_c(\"16p_m12\") | edge(\"north\", inset=0)\n");
        assert_eq!(st_usb.components["J1"].rot_mdeg, 180_000);
        assert_eq!(st_usb.components["J1"].pos, Pt::new(25_000_000, 40_000_000));

        // 5. at() + legalize() preserves intentional antenna overhang when copper pads are inside board
        let mut s_at = BoardState::new();
        s_at.outline = Some(Arc::new(tracera_core::BoardOutline::rect(50_000_000, 40_000_000, 1_600_000, 1)));
        let mut mod_at = make_esp32_like_module();
        mod_at.pos = Pt::new(25_000_000, 33_800_000);
        Arc::make_mut(&mut s_at.components).insert("U3".into(), mod_at);
        Arc::make_mut(&mut s_at.placement_dag).insert("U3".into(), PlacementConstraint::Fixed(Pt::new(25_000_000, 33_800_000)));
        legalize(&mut s_at).unwrap();
        assert_eq!(
            s_at.components["U3"].pos.y, 33_800_000,
            "legalize() must NOT drag an at()-placed antenna back inside the board"
        );
    }
}
