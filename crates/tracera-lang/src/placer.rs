//! Constraint DAG cycle detection, topological placement solver, post-net
//! passive auto-orientation, and damped layer/keepout/overhang-aware legalizer (§5.2).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use tracera_core::{
    BoardState, CardinalDir, Component, CoreError, Keepout, KeepoutLayers, KeepoutShape, Layer,
    PlacementConstraint, Pt, RectNm, MAX_LEGALIZE_ITERS,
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
        let new_pos = solve_single(&refdes, constraint, comps, bbox, &nets_snapshot)?;
        if let Some(comp) = comps.get_mut(&refdes) {
            comp.pos = new_pos;
        }
    }
    Arc::make_mut(&mut state.placement_dirty).clear();
    state.pours_dirty = true;
    Ok(())
}

fn solve_single(
    refdes: &str,
    constraint: &PlacementConstraint,
    comps: &mut BTreeMap<String, Component>,
    board_bbox: RectNm,
    nets: &BTreeMap<String, tracera_core::Net>,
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
            // Auto-orient overhanging edge connectors (mouth local -Y faces the chosen edge),
            // and align single-row THT headers / screw terminals parallel to the chosen edge,
            // without overwriting an explicit non-zero user rotation.
            if comp.rot_mdeg == 0 {
                if comp.allow_edge_overhang {
                    comp.rot_mdeg = match side {
                        CardinalDir::South => 0,
                        CardinalDir::East => 90_000,
                        CardinalDir::North => 180_000,
                        CardinalDir::West => 270_000,
                    };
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
            // Shift so local edge_datum_local maps to datum_target
            let datum_off = tracera_core::local_to_board(
                comp.edge_datum_local,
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
            auto_orient_passive(refdes, target_ref, target_pad.as_deref(), t_anchor, chosen_side, comps, nets);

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
            let mut pos = solve_single(refdes, base, comps, board_bbox, nets)?;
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
    t_anchor: Pt,
    side: CardinalDir,
    comps: &mut BTreeMap<String, Component>,
    nets: &BTreeMap<String, tracera_core::Net>,
) {
    let Some(comp) = comps.get(refdes) else {
        return;
    };
    if comp.pads.len() != 2 || comp.locked || comp.rot_mdeg != 0 {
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
    let _ = t_anchor;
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

#[inline(never)]
fn clamp_comp_to_board(
    comp: &mut Component,
    edge_lock: Option<CardinalDir>,
    board_bbox: RectNm,
    edge_margin: i64,
) -> bool {
    let old = comp.pos;
    let b = comp.world_courtyard_bbox();
    let overhang_dir = if comp.allow_edge_overhang {
        edge_lock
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
    comp.pos != old
}

#[inline(never)]
fn keepout_push(
    k: &tracera_core::Keepout,
    ci: &Component,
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
        let dir = if ci.pos.x == kcenter.x || near_edge {
            if bcenter.x >= kcenter.x { 1 } else { -1 }
        } else if ci.pos.x < kcenter.x {
            -1
        } else {
            1
        };
        (dir * (ox + 100_000), 0)
    } else {
        let near_edge = (kcenter.y - bcenter.y).abs() * 4 >= board_bbox.height();
        let dir = if ci.pos.y == kcenter.y || near_edge {
            if bcenter.y >= kcenter.y { 1 } else { -1 }
        } else if ci.pos.y < kcenter.y {
            -1
        } else {
            1
        };
        (0, dir * (oy + 100_000))
    };
    Some((sx, sy, ox.min(oy)))
}

/// Damped iterative courtyard/keepout/outline legalizer (§5.2).
/// Returns `(refdes, displacement_nm)` for every component moved > 10 um.
pub fn legalize(state: &mut BoardState) -> Result<Vec<(String, i64)>, CoreError> {
    // 1. Resolve any dirty placement DAG subtrees first
    resolve_placement(state, false)?;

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
    let mut hv_extra: Vec<i64> = vec![0; n_comps];
    for (i, (name, comp)) in state.components.iter().enumerate() {
        initial_pos.push(comp.pos);
        if comp.locked || state.has_locked_route(name) {
            pinned[i] = true;
        }
        if let Some(c) = state.placement_dag.get(name) {
            edge_lock[i] = c.locks_edge_axis();
        }
    }
    // High-voltage clearance awareness: components carrying nets with clearance >= 0.50 mm
    // (e.g. 120V/250V IPC-2221) get extra pairwise separation so legalize() honors HV spacing.
    for net in state.nets.values() {
        let clr = state.net_clearance(&net.name);
        if clr >= 500_000 {
            let extra = (clr - 400_000).max(0);
            for pr in &net.pads {
                if let Ok(idx) = names.binary_search(&pr.refdes) {
                    if extra > hv_extra[idx] {
                        hv_extra[idx] = extra;
                    }
                }
            }
        }
    }

    let mut keepouts: Vec<Keepout> = state.keepouts.as_ref().clone();
    // Treat milled board cutouts as all-layer placement keepouts so legalize() never shoves
    // components across HV isolation slots or mechanical cutouts.
    for cut in &outline.cutouts {
        if let Some(first) = cut.first() {
            let mut bb = RectNm::new(first.x, first.y, first.x, first.y);
            for &p in cut.iter().skip(1) {
                bb = bb.union(&RectNm::new(p.x, p.y, p.x, p.y));
            }
            keepouts.push(Keepout {
                label: "cutout".into(),
                shape: KeepoutShape::Rect(bb.expand(edge_margin)),
                layers: KeepoutLayers::Both,
                block_copper: true,
                block_vias: true,
                block_components: true,
            });
        }
    }
    let comps = Arc::make_mut(&mut state.components);

    // 2. Damped projection loop (damping = 0.6, max MAX_LEGALIZE_ITERS iterations)
    let mut last_max_overlap = 0_i64;
    let mut deltas: Vec<(i64, i64)> = vec![(0, 0); n_comps];
    for _iter in 0..MAX_LEGALIZE_ITERS {
        deltas.fill((0, 0));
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
                let bi = ci.world_courtyard_bbox();
                let bj = cj.world_courtyard_bbox();
                let ox = bi.max_x.min(bj.max_x) - bi.min_x.max(bj.min_x) + pair_hv;
                let oy = bi.max_y.min(bj.max_y) - bi.min_y.max(bj.min_y) + pair_hv;
                if ox <= 0 || oy <= 0 {
                    continue;
                }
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
                } else if pj {
                    deltas[i].0 += sx;
                    deltas[i].1 += sy;
                } else {
                    deltas[i].0 += sx / 2;
                    deltas[i].1 += sy / 2;
                    deltas[j].0 -= sx / 2;
                    deltas[j].1 -= sy / 2;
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
                if let Some((sx, sy, ov)) = keepout_push(k, ci, bi, board_bbox, elock) {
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
            comp.pos.x += dx;
            comp.pos.y += dy;
            if clamp_comp_to_board(comp, edge_lock[i], board_bbox, edge_margin) {
                any_clamped = true;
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
                        let bi = ci.world_courtyard_bbox();
                        let bj = cj.world_courtyard_bbox();
                        let ox = bi.max_x.min(bj.max_x) - bi.min_x.max(bj.min_x) + pair_hv;
                        let oy = bi.max_y.min(bj.max_y) - bi.min_y.max(bj.min_y) + pair_hv;
                        if ox <= 0 || oy <= 0 {
                            continue;
                        }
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
                        cj.pos.x -= sx;
                        cj.pos.y -= sy;
                        clamp_comp_to_board(cj, edge_lock[j], board_bbox, edge_margin);
                    } else if pj {
                        let ci = comps.get_mut(ni).unwrap();
                        ci.pos.x += sx;
                        ci.pos.y += sy;
                        clamp_comp_to_board(ci, edge_lock[i], board_bbox, edge_margin);
                    } else {
                        let ci = comps.get_mut(ni).unwrap();
                        ci.pos.x += sx / 2;
                        ci.pos.y += sy / 2;
                        clamp_comp_to_board(ci, edge_lock[i], board_bbox, edge_margin);
                        let cj = comps.get_mut(nj).unwrap();
                        cj.pos.x -= sx / 2;
                        cj.pos.y -= sy / 2;
                        clamp_comp_to_board(cj, edge_lock[j], board_bbox, edge_margin);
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
                        if let Some((sx, sy, ov)) = keepout_push(k, ci, bi, board_bbox, elock) {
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
                    comp.pos.x += kdx;
                    comp.pos.y += kdy;
                    clamp_comp_to_board(comp, edge_lock[i], board_bbox, edge_margin);
                }
            }
            if max_ov == 0 {
                break;
            }
        }
    }

    // Clear dirty flags & report displacements > 10 um
    Arc::make_mut(&mut state.placement_dirty).clear();
    let mut moved = Vec::new();
    for (name, old_p) in names.into_iter().zip(initial_pos) {
        let new_p = state.components[&name].pos;
        let d = (((new_p.x - old_p.x) as f64).hypot((new_p.y - old_p.y) as f64)).round() as i64;
        if d > 10_000 {
            moved.push((name, d));
        }
    }
    if !moved.is_empty() {
        state.pours_dirty = true;
    }
    Ok(moved)
}

/// Topology-aware force-directed placement + discrete 90° HPWL rotation optimization,
/// followed by full overlap/keepout legalization. Honors `locked`, `edge(...)`, `at("center")`,
/// single-pad mechanical/fiducial parts, and keepouts.
#[inline(never)]
pub fn optimize_placement(state: &mut BoardState) -> Result<Vec<(String, i64)>, CoreError> {
    resolve_placement(state, false)?;
    let outline = state
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::new("board(...) must be declared before autoplace()"))?
        .clone();
    let board_bbox = outline.bbox();
    let edge_margin = 500_000_i64; // 0.50 mm margin during force relaxation

    let names: Vec<String> = state.components.keys().cloned().collect();
    let initial_pos: Vec<Pt> = state.components.values().map(|c| c.pos).collect();
    if names.len() <= 1 {
        return legalize(state);
    }

    let n_comps = names.len();
    let find_idx = |r: &str| -> usize { names.iter().position(|s| s == r).unwrap_or(usize::MAX) };

    // Identify anchored components (edge connectors, locked parts, fiducials/holes, center MCU,
    // and the primary >=20-pad IC anchor so peripherals orbit cleanly around it).
    let mut anchored = vec![false; n_comps];
    let mut edge_lock: Vec<Option<CardinalDir>> = vec![None; n_comps];
    let mut primary_ic: (usize, usize) = (0, usize::MAX);
    for (i, name) in names.iter().enumerate() {
        let c = &state.components[name];
        if c.locked || state.has_locked_route(name) || c.pads.len() <= 1 || c.allow_edge_overhang {
            anchored[i] = true;
        }
        if let Some(pc) = state.placement_dag.get(name) {
            if let Some(dir) = pc.locks_edge_axis() {
                edge_lock[i] = Some(dir);
                anchored[i] = true;
            }
            if matches!(pc, PlacementConstraint::Center) {
                anchored[i] = true;
            }
        }
        if c.pads.len() >= 20 && c.pads.len() > primary_ic.0 {
            primary_ic = (c.pads.len(), i);
        }
    }
    if primary_ic.1 != usize::MAX {
        anchored[primary_ic.1] = true;
    }

    // Flat CSR storage for signal nets (2..=8 pads) — avoids nested Vec<Vec<...>> monomorphizations!
    let mut net_pads_flat: Vec<(usize, usize)> = Vec::new();
    let mut net_spans: Vec<(usize, usize)> = Vec::new();
    for n in state.nets.values() {
        if !(2..=8).contains(&n.pads.len()) {
            continue;
        }
        let start = net_pads_flat.len();
        for pr in &n.pads {
            let ci = find_idx(&pr.refdes);
            if ci == usize::MAX {
                continue;
            }
            let pi = state.components[&names[ci]]
                .pads
                .iter()
                .position(|pd| pd.id == pr.pad_id)
                .unwrap_or(usize::MAX);
            net_pads_flat.push((ci, pi));
        }
        let len = net_pads_flat.len() - start;
        if len >= 2 {
            net_spans.push((start, len));
        }
    }

    let mut parent_anchor: Vec<usize> = vec![usize::MAX; n_comps];
    for (k, pc) in state.placement_dag.iter() {
        let target_ref = match pc {
            PlacementConstraint::Near { target_ref, .. }
            | PlacementConstraint::Beside { target_ref, .. } => target_ref.as_str(),
            _ => continue,
        };
        let ci = find_idx(k);
        let pi = find_idx(target_ref);
        if ci != usize::MAX && pi != usize::MAX {
            parent_anchor[ci] = pi;
        }
    }

    let keepouts = state.keepouts.clone();
    let comps = Arc::make_mut(&mut state.components);

    // 1. Damped force-directed connectivity relaxation (20 deterministic iterations)
    let mut tx_buf: Vec<i128> = vec![0; n_comps];
    let mut ty_buf: Vec<i128> = vec![0; n_comps];
    let mut tw_buf: Vec<i128> = vec![0; n_comps];
    for _iter in 0..20 {
        tx_buf.fill(0);
        ty_buf.fill(0);
        tw_buf.fill(0);
        for &(start, len) in &net_spans {
            let slice = &net_pads_flat[start..start + len];
            let mut sum_x = 0_i128;
            let mut sum_y = 0_i128;
            for &(ci, pi) in slice {
                let c = &comps[&names[ci]];
                let p = if pi != usize::MAX {
                    c.pad_world_pos(&c.pads[pi])
                } else {
                    c.pos
                };
                sum_x += p.x as i128;
                sum_y += p.y as i128;
            }
            let w: i128 = if len == 2 { 6 } else { 3 };
            let denom = (len - 1) as i128;
            for &(ci, pi) in slice {
                if anchored[ci] {
                    continue;
                }
                let c = &comps[&names[ci]];
                let p = if pi != usize::MAX {
                    c.pad_world_pos(&c.pads[pi])
                } else {
                    c.pos
                };
                let other_cx = (sum_x - p.x as i128) / denom;
                let other_cy = (sum_y - p.y as i128) / denom;
                tx_buf[ci] += w * (other_cx - (p.x - c.pos.x) as i128);
                ty_buf[ci] += w * (other_cy - (p.y - c.pos.y) as i128);
                tw_buf[ci] += w;
            }
        }
        for (ci, &pi) in parent_anchor.iter().enumerate() {
            if anchored[ci] || pi == usize::MAX {
                continue;
            }
            let pc = &comps[&names[pi]];
            tx_buf[ci] += 5 * pc.pos.x as i128;
            ty_buf[ci] += 5 * pc.pos.y as i128;
            tw_buf[ci] += 5;
        }
        for (ci, name) in names.iter().enumerate() {
            if anchored[ci] || tw_buf[ci] == 0 {
                continue;
            }
            let comp = comps.get_mut(name).unwrap();
            let gx = (tx_buf[ci] / tw_buf[ci]) as i64;
            let gy = (ty_buf[ci] / tw_buf[ci]) as i64;
            comp.pos.x += (gx - comp.pos.x) / 4;
            comp.pos.y += (gy - comp.pos.y) / 4;
            clamp_comp_to_board(comp, edge_lock[ci], board_bbox, edge_margin);
        }
        // Mild courtyard repulsion each iteration so connected parts fan out cleanly
        for i in 0..n_comps {
            for j in (i + 1)..n_comps {
                let (pi, pj) = (anchored[i], anchored[j]);
                if pi && pj {
                    continue;
                }
                let (ni, nj) = (&names[i], &names[j]);
                let (ox, oy, ci_pos, cj_pos) = {
                    let (ci, cj) = (&comps[ni], &comps[nj]);
                    if !layers_collide(ci, cj) {
                        continue;
                    }
                    let bi = ci.world_courtyard_bbox().expand(250_000);
                    let bj = cj.world_courtyard_bbox().expand(250_000);
                    let ox = bi.max_x.min(bj.max_x) - bi.min_x.max(bj.min_x);
                    let oy = bi.max_y.min(bj.max_y) - bi.min_y.max(bj.min_y);
                    if ox <= 0 || oy <= 0 {
                        continue;
                    }
                    (ox, oy, ci.pos, cj.pos)
                };
                let (sx, sy) = if ox <= oy {
                    (if ci_pos.x <= cj_pos.x { -(ox / 2) } else { ox / 2 }, 0)
                } else {
                    (0, if ci_pos.y <= cj_pos.y { -(oy / 2) } else { oy / 2 })
                };
                if !pi {
                    let c = comps.get_mut(ni).unwrap();
                    c.pos.x += if pj { sx } else { sx / 2 };
                    c.pos.y += if pj { sy } else { sy / 2 };
                    clamp_comp_to_board(c, edge_lock[i], board_bbox, edge_margin);
                }
                if !pj {
                    let c = comps.get_mut(nj).unwrap();
                    c.pos.x -= if pi { sx } else { sx / 2 };
                    c.pos.y -= if pi { sy } else { sy / 2 };
                    clamp_comp_to_board(c, edge_lock[j], board_bbox, edge_margin);
                }
            }
        }
        for (i, name) in names.iter().enumerate() {
            if anchored[i] {
                continue;
            }
            let (kdx, kdy) = {
                let ci = &comps[name];
                let bi = ci.world_courtyard_bbox();
                let (mut dx, mut dy) = (0_i64, 0_i64);
                for k in keepouts.iter() {
                    if keepout_applies_to_comp(k, ci) {
                        if let Some((sx, sy, _)) = keepout_push(k, ci, bi, board_bbox, None) {
                            dx += sx / 2;
                            dy += sy / 2;
                        }
                    }
                }
                (dx, dy)
            };
            if kdx != 0 || kdy != 0 {
                let c = comps.get_mut(name).unwrap();
                c.pos.x += kdx;
                c.pos.y += kdy;
                clamp_comp_to_board(c, edge_lock[i], board_bbox, edge_margin);
            }
        }
    }

    // 2. Discrete 90° rotation optimization (strictly minimizes HPWL on signal nets)
    for (ci, name) in names.iter().enumerate() {
        if anchored[ci] {
            continue;
        }
        let orig_rot = comps[name].rot_mdeg;
        let mut best_rot = orig_rot;
        let mut best_hpwl = i128::MAX;
        for cand_rot in [orig_rot, 0, 90_000, 180_000, 270_000] {
            comps.get_mut(name).unwrap().rot_mdeg = cand_rot;
            let mut hpwl = 0_i128;
            for &(start, len) in &net_spans {
                let slice = &net_pads_flat[start..start + len];
                if !slice.iter().any(|&(r, _)| r == ci) {
                    continue;
                }
                let (mut min_x, mut max_x) = (i64::MAX, i64::MIN);
                let (mut min_y, mut max_y) = (i64::MAX, i64::MIN);
                for &(r, pi) in slice {
                    let c = &comps[&names[r]];
                    let p = if pi != usize::MAX {
                        c.pad_world_pos(&c.pads[pi])
                    } else {
                        c.pos
                    };
                    min_x = min_x.min(p.x);
                    max_x = max_x.max(p.x);
                    min_y = min_y.min(p.y);
                    max_y = max_y.max(p.y);
                }
                if min_x <= max_x {
                    hpwl += (max_x - min_x) as i128 + (max_y - min_y) as i128;
                }
            }
            if hpwl < best_hpwl {
                best_hpwl = hpwl;
                best_rot = cand_rot;
            }
        }
        comps.get_mut(name).unwrap().rot_mdeg = best_rot;
    }

    // 3. Final strict overlap & keepout legalization
    let _ = legalize(state)?;
    let mut moved = Vec::new();
    for (name, old_p) in names.into_iter().zip(initial_pos) {
        let new_p = state.components[&name].pos;
        let d = (((new_p.x - old_p.x) as f64).hypot((new_p.y - old_p.y) as f64)).round() as i64;
        if d > 10_000 {
            moved.push((name, d));
        }
    }
    if !moved.is_empty() {
        state.pours_dirty = true;
    }
    Ok(moved)
}
