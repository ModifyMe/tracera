//! Zero-dependency KiCad 6/7/8/9/10 `.kicad_pcb` S-expression reader.
//!
//! Enables Tracera to act as a sub-50 ms headless ERC/DRC/connectivity/SI/PI oracle
//! and zero-GPU PNG/SVG/Gerber/BOM/CPL engine directly on existing KiCad boards.
//!
//! Coordinate transform:
//! - KiCad uses Y-down sheet coordinates (commonly around `(100, 100)` mm).
//! - Tracera uses Y-up board-relative coordinates with `Edge.Cuts` bottom-left at `(0, 0)`.
//! - Transform: `x_nm = mm_to_nm(kx - min_kx)`, `y_nm = mm_to_nm(max_ky - ky)`.
//! - Exact inverse of `tracera-export/src/kicad.rs` (preserves visual CCW angles on both
//!   `F.Cu` and `B.Cu`, board-absolute pad rotations, plated `G85` oval slots, zones, and keepouts).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use tracera_core::json::{parse_json_with_limit, Json};
use tracera_core::{
    cross128, deg_to_mdeg, dist_sq128, fmt_nm_mm, isqrt128, mm_to_nm, norm_mdeg, point_in_polygon,
    polygon_area_2x, polygon_bbox, polygon_is_self_intersecting, rect_with_corner_radius_poly,
    rotate_pt, segment_to_segment_dist_sq, validate_model3d_path,
    BoardOutline, BoardState, Component, CopperOrigin, CopperPour, CoreError, DesignRules,
    HoleType, Keepout, KeepoutLayers, KeepoutShape, Layer, Model3dRef, MountType, Net, NetClass,
    Pad, PadRef, PadShape, PinType, PlacementConstraint, PlaneIntent, PourShape, Pt, RectNm,
    SilkLabel, SilkPrimitive, StackupKind, TrackSegment, Via, ViaKind, MAX_COMPONENTS,
    MAX_COORD_NM, MAX_PADS, MAX_PAYLOAD_BYTES,
};

const MAX_PCB_VIAS: usize = 4_000;
const MAX_PCB_TRACKS: usize = 16_000;

use crate::kicad_mod::{find_child, parse_f64, parse_mm, parse_sexpr, parse_sexprs, SExpr};
use crate::parametric::{auto_detect_fine_pitch, pad_local_bbox, CRTYD_MARGIN, SILK_W};

/// Parse a KiCad 6/7/8/9/10 (`.kicad_pcb`) S-expression file into a Tracera `BoardState`.
pub fn parse_kicad_pcb(src: &str, rules: &DesignRules) -> Result<BoardState, CoreError> {
    parse_kicad_pcb_with_notes(src, rules).map(|(state, _)| state)
}

/// Parse a KiCad 6/7/8/9/10 (`.kicad_pcb`) S-expression file into a Tracera `BoardState`,
/// also returning human-readable diagnostic notes (e.g., blind/micro via warnings).
pub fn parse_kicad_pcb_with_notes(
    src: &str,
    rules: &DesignRules,
) -> Result<(BoardState, Vec<String>), CoreError> {
    parse_kicad_pcb_with_options(src, rules, true)
}

/// Parse a KiCad 6/7/8/9/10 (`.kicad_pcb`) S-expression file into a Tracera `BoardState`,
/// optionally auto-selecting stackup-matched JLCPCB 4L/6L/8L rules when `rules` is still the
/// default `jlcpcb_2l` preset and the caller did not explicitly override `--rules`.
pub fn parse_kicad_pcb_with_options(
    src: &str,
    rules: &DesignRules,
    auto_select_rules: bool,
) -> Result<(BoardState, Vec<String>), CoreError> {
    let src = src.strip_prefix('\u{FEFF}').unwrap_or(src);
    let root = parse_sexpr(src).map_err(|e| {
        CoreError::new(e.msg.replacen("kicad_mod:", "kicad_pcb:", 1))
    })?;
    let items = root
        .as_list()
        .ok_or_else(|| CoreError::from_str("kicad_pcb: root must be an S-expression list"))?;
    let head = items
        .first()
        .and_then(|e| e.as_atom())
        .ok_or_else(|| CoreError::from_str("kicad_pcb: empty root expression"))?;
    if head != "kicad_pcb" {
        return Err(CoreError::fmt(format_args!(
            "kicad_pcb: expected (kicad_pcb ...), found ({} ...)",
            head
        )));
    }

    let mut effective_rules = rules.clone();
    let mut thickness_nm = BoardState::DEFAULT_THICKNESS_NM;
    let mut layer_count: u8 = 2;
    let mut first_prepreg_nm: Option<i64> = None;
    let mut pad_to_mask_nm: Option<i64> = None;
    if let Some(gen) = find_child(items, "general") {
        if let Some(th) = find_child(gen, "thickness").and_then(|v| v.get(1)) {
            if let Ok(nm) = parse_mm(th, "thickness") {
                if nm > 0 {
                    thickness_nm = nm;
                }
            }
        }
    }
    if let Some(layers_node) = find_child(items, "layers") {
        for entry in &layers_node[1..] {
            if let Some(sub) = entry.as_list() {
                if let Some(lname) = sub.get(1).and_then(|e| e.as_atom()) {
                    if let Some(l) = parse_copper_layer(lname) {
                        layer_count = layer_count.max(min_layers_for_layer(l));
                    }
                }
            }
        }
    }
    if let Some(setup) = find_child(items, "setup") {
        if let Some(pm) = find_child(setup, "pad_to_mask_clearance").and_then(|v| v.get(1)) {
            let nm = parse_mm(pm, "pad_to_mask_clearance")?;
            if !(0..=500_000).contains(&nm) {
                return Err(CoreError::fmt(format_args!(
                    "kicad_pcb: pad_to_mask_clearance {}mm out of valid range [0, 0.5] mm",
                    fmt_nm_mm(nm, 3)
                )));
            }
            pad_to_mask_nm = Some(nm);
        }
        if let Some(su) = find_child(setup, "stackup") {
            for entry in &su[1..] {
                let Some(sub) = entry.as_list() else {
                    continue;
                };
                if sub.first().and_then(|e| e.as_atom()) != Some("layer") {
                    continue;
                }
                let lname = sub.get(1).and_then(|e| e.as_atom()).unwrap_or("");
                if let Some(l) = parse_copper_layer(lname) {
                    layer_count = layer_count.max(min_layers_for_layer(l));
                }
                let ltype = find_child(sub, "type")
                    .and_then(|v| v.get(1))
                    .and_then(|e| e.as_atom())
                    .unwrap_or("");
                if ltype == "prepreg" {
                    if let Some(th) = find_child(sub, "thickness").and_then(|v| v.get(1)) {
                        if let Ok(nm) = parse_mm(th, "prepreg thickness") {
                            if nm > 0 {
                                if first_prepreg_nm.is_none() {
                                    first_prepreg_nm = Some(nm);
                                }
                                layer_count = layer_count.max(4);
                            }
                        }
                    }
                }
            }
        }
    }
    let can_auto_rules = auto_select_rules && *rules == DesignRules::jlcpcb_2l();
    if can_auto_rules && layer_count >= 4 {
        effective_rules = default_rules_for_layers(layer_count);
    }
    if let Some(nm) = pad_to_mask_nm {
        effective_rules.mask_expansion_nm = effective_rules.mask_expansion_nm.max(nm);
    }
    let stackup = infer_stackup_for_layers(layer_count, first_prepreg_nm);

    // 1. Collect net table: sorted Vec<(net_id, net_name)> (avoids BTreeMap<i64, String> bloat)
    let mut net_id_map: Vec<(i64, String)> = Vec::new();
    for child in &items[1..] {
        let Some(sub) = child.as_list() else {
            continue;
        };
        if sub.first().and_then(|e| e.as_atom()) == Some("net") && sub.len() >= 3 {
            if let (Some(id_s), Some(name)) = (sub[1].as_atom(), sub[2].as_atom()) {
                if let Ok(id) = id_s.parse::<i64>() {
                    if id > 0 && !name.is_empty() {
                        if let Some(slot) = net_id_map.iter_mut().find(|e| e.0 == id) {
                            slot.1 = name.to_string();
                        } else {
                            net_id_map.push((id, name.to_string()));
                        }
                    }
                }
            }
        }
    }
    tracera_core::compact_sort_by(&mut net_id_map, |a, b| a.0.cmp(&b.0));

    // 2. Collect Edge.Cuts geometry in KiCad mm coordinates first to establish board origin
    let mut edge_polys_k: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut edge_segs_k: Vec<((f64, f64), (f64, f64))> = Vec::new();

    for child in &items[1..] {
        let Some(sub) = child.as_list() else {
            continue;
        };
        let Some(tag) = sub.first().and_then(|e| e.as_atom()) else {
            continue;
        };
        if !matches!(tag, "gr_line" | "gr_rect" | "gr_arc" | "gr_circle" | "gr_poly") {
            continue;
        }
        let layer_s = find_child(sub, "layer")
            .and_then(|v| v.get(1))
            .and_then(|e| e.as_atom())
            .unwrap_or("");
        if layer_s != "Edge.Cuts" {
            continue;
        }
        match tag {
            "gr_line" => {
                if let (Some(s), Some(e)) = (
                    parse_xy_req(sub, "start")?,
                    parse_xy_req(sub, "end")?,
                ) {
                    edge_segs_k.push((s, e));
                }
            }
            "gr_arc" => {
                if let (Some(s), Some(m), Some(e)) = (
                    parse_xy_req(sub, "start")?,
                    parse_xy_req(sub, "mid")?,
                    parse_xy_req(sub, "end")?,
                ) {
                    let pts = linearize_arc_3pt(s, m, e, 8);
                    for w in pts.windows(2) {
                        edge_segs_k.push((w[0], w[1]));
                    }
                }
            }
            "gr_rect" => {
                if let (Some((x1, y1)), Some((x2, y2))) = (
                    parse_xy_req(sub, "start")?,
                    parse_xy_req(sub, "end")?,
                ) {
                    let (lx, rx) = (x1.min(x2), x1.max(x2));
                    let (ty, by) = (y1.min(y2), y1.max(y2));
                    edge_polys_k.push(vec![(lx, ty), (rx, ty), (rx, by), (lx, by)]);
                }
            }
            "gr_circle" => {
                if let (Some((cx, cy)), Some((ex, ey))) = (
                    parse_xy_req(sub, "center")?,
                    parse_xy_req(sub, "end")?,
                ) {
                    let r = (ex - cx).hypot(ey - cy);
                    if r > 0.01 {
                        let mut poly = Vec::with_capacity(24);
                        for k in 0..24 {
                            let ang = (k as f64) * std::f64::consts::TAU / 24.0;
                            poly.push((cx + r * ang.cos(), cy + r * ang.sin()));
                        }
                        edge_polys_k.push(poly);
                    }
                }
            }
            "gr_poly" => {
                if let Some(pts_node) = find_child(sub, "pts") {
                    let pts = parse_pts_mm_req(pts_node)?;
                    if pts.len() >= 3 {
                        edge_polys_k.push(pts);
                    }
                }
            }
            _ => {}
        }
    }

    // Stitch open Edge.Cuts segments into closed loops
    edge_polys_k.extend(stitch_closed_loops(&edge_segs_k));

    // Determine KiCad sheet bounding box (min_kx, min_ky, max_kx, max_ky) for normalization
    let mut min_kx = f64::INFINITY;
    let mut min_ky = f64::INFINITY;
    let mut max_kx = f64::NEG_INFINITY;
    let mut max_ky = f64::NEG_INFINITY;
    for poly in &edge_polys_k {
        for &(x, y) in poly {
            min_kx = min_kx.min(x);
            min_ky = min_ky.min(y);
            max_kx = max_kx.max(x);
            max_ky = max_ky.max(y);
        }
    }
    if !min_kx.is_finite() {
        // Fallback: compute bbox from footprints, tracks, and vias + 2 mm margin
        for child in &items[1..] {
            let Some(sub) = child.as_list() else {
                continue;
            };
            let tag = sub.first().and_then(|e| e.as_atom()).unwrap_or("");
            match tag {
                "footprint" | "module" | "via" => {
                    if let Some((x, y)) = parse_xy_child(sub, "at") {
                        min_kx = min_kx.min(x);
                        min_ky = min_ky.min(y);
                        max_kx = max_kx.max(x);
                        max_ky = max_ky.max(y);
                    }
                }
                "segment" | "arc" => {
                    for k in ["start", "end"] {
                        if let Some((x, y)) = parse_xy_child(sub, k) {
                            min_kx = min_kx.min(x);
                            min_ky = min_ky.min(y);
                            max_kx = max_kx.max(x);
                            max_ky = max_ky.max(y);
                        }
                    }
                }
                _ => {}
            }
        }
        if !min_kx.is_finite() {
            return Err(CoreError::new(
                "kicad_pcb: board contains no Edge.Cuts outline or geometry",
            ));
        }
        min_kx -= 2.0;
        min_ky -= 2.0;
        max_kx += 2.0;
        max_ky += 2.0;
    }

    let to_pt = |kx: f64, ky: f64| -> Result<Pt, CoreError> {
        Ok(Pt::new(mm_to_nm(kx - min_kx)?, mm_to_nm(max_ky - ky)?))
    };

    // Build BoardOutline (largest closed Edge.Cuts loop = outer CCW, nested loops = cutouts)
    let mut converted_loops: Vec<(i128, Vec<Pt>)> = Vec::new();
    for poly in &edge_polys_k {
        let mut pts = Vec::with_capacity(poly.len());
        for &(kx, ky) in poly {
            let p = to_pt(kx, ky)?;
            if pts.last() != Some(&p) {
                pts.push(p);
            }
        }
        if pts.len() >= 2 && pts.first() == pts.last() {
            pts.pop();
        }
        if pts.len() >= 3 {
            if polygon_is_self_intersecting(&pts) {
                return Err(CoreError::from_str(
                    "kicad_pcb: self-intersecting Edge.Cuts polygon",
                ));
            }
            let area2 = polygon_area_2x(&pts);
            if area2 == 0 {
                return Err(CoreError::from_str(
                    "kicad_pcb: zero-area Edge.Cuts polygon",
                ));
            }
            if area2 < 0 {
                pts.reverse();
            }
            converted_loops.push((area2.abs(), pts));
        }
    }
    tracera_core::compact_sort_by(&mut converted_loops, |a, b| b.0.cmp(&a.0));

    let (outer, cutouts) = if let Some((_, main_outer)) = converted_loops.first() {
        let outer = main_outer.clone();
        let mut cuts = Vec::new();
        for (_, cand) in converted_loops.iter().skip(1) {
            let strictly_inside = cand.iter().all(|&p| point_in_polygon(p, &outer))
                && (0..cand.len()).all(|i| {
                    let ca = cand[i];
                    let cb = cand[(i + 1) % cand.len()];
                    (0..outer.len()).all(|j| {
                        segment_to_segment_dist_sq(ca, cb, outer[j], outer[(j + 1) % outer.len()])
                            > 0
                    })
                });
            if strictly_inside {
                cuts.push(cand.clone());
            } else {
                return Err(CoreError::from_str(
                    "kicad_pcb: invalid multi-outline or self-touching Edge.Cuts polygon",
                ));
            }
        }
        (outer, cuts)
    } else if !edge_polys_k.is_empty() || !edge_segs_k.is_empty() {
        return Err(CoreError::from_str(
            "kicad_pcb: Edge.Cuts defines no valid non-zero-area closed outline",
        ));
    } else {
        let w = mm_to_nm((max_kx - min_kx).max(2.0))?;
        let h = mm_to_nm((max_ky - min_ky).max(2.0))?;
        (rect_with_corner_radius_poly(w, h, 0), Vec::new())
    };
    let obb = polygon_bbox(&outer);
    let outline = BoardOutline {
        width_nm: obb.width(),
        height_nm: obb.height(),
        corner_radius_nm: 0,
        outer,
        cutouts,
        thickness_nm,
        copper_oz: 1,
        layer_count,
        stackup,
        vscore_lines: Vec::new(),
    };

    // 3. Parse footprints, tracks, arcs, vias, zones, keepouts, and board labels
    let mut state = BoardState::new();
    state.rules = Arc::new(effective_rules.clone());
    state.outline = Some(Arc::new(outline));

    let mut comps_map: BTreeMap<String, Component> = BTreeMap::new();
    let mut placement_dag: BTreeMap<String, PlacementConstraint> = BTreeMap::new();
    let mut nets_map: BTreeMap<String, Net> = BTreeMap::new();
    let mut tracks: Vec<TrackSegment> = Vec::new();
    let mut vias: Vec<Via> = Vec::new();
    let mut pours: Vec<CopperPour> = Vec::new();
    let mut plane_intents: Vec<PlaneIntent> = Vec::new();
    let mut keepouts: Vec<Keepout> = Vec::new();
    let mut labels: Vec<SilkLabel> = Vec::new();
    let notes: Vec<String> = Vec::new();
    let mut auto_ref_counter = 1usize;
    let mut total_pads = 0usize;
    let mut any_unfilled_zone = false;

    for (_, name) in &net_id_map {
        nets_map.entry(name.clone()).or_insert_with(|| Net {
            name: name.clone(),
            pads: Vec::new(),
            class: NetClass::default(),
            power_source: false,
        });
    }

    for child in &items[1..] {
        let Some(sub) = child.as_list() else {
            continue;
        };
        let Some(tag) = sub.first().and_then(|e| e.as_atom()) else {
            continue;
        };
        match tag {
            "footprint" | "module" => {
                if comps_map.len() >= MAX_COMPONENTS {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_pcb: component count exceeds MAX_COMPONENTS ({})",
                        MAX_COMPONENTS
                    )));
                }
                parse_pcb_footprint(
                    sub,
                    &to_pt,
                    &net_id_map,
                    &effective_rules,
                    &mut auto_ref_counter,
                    &mut total_pads,
                    &mut comps_map,
                    &mut placement_dag,
                    &mut nets_map,
                    &mut keepouts,
                    &mut labels,
                )?;
            }
            "segment" => {
                let layer_s = find_child(sub, "layer")
                    .and_then(|v| v.get(1))
                    .and_then(|e| e.as_atom())
                    .unwrap_or("");
                let Some(layer) = parse_copper_layer(layer_s) else {
                    continue;
                };
                let (Some((x1, y1)), Some((x2, y2))) = (
                    parse_xy_req(sub, "start")?,
                    parse_xy_req(sub, "end")?,
                ) else {
                    continue;
                };
                let width_nm = parse_pos_mm_opt(
                    sub,
                    "width",
                    "segment width",
                    effective_rules.min_trace_nm,
                )?;
                let net_name = resolve_net_child(sub, &net_id_map);
                let a = to_pt(x1, y1)?;
                let b = to_pt(x2, y2)?;
                // Preserve zero-length copper segments (a == b) so copper-dot shorts stay visible to DRC.
                if tracks.len() >= MAX_PCB_TRACKS {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_pcb: track segment count exceeds MAX_PCB_TRACKS ({})",
                        MAX_PCB_TRACKS
                    )));
                }
                tracks.push(TrackSegment {
                    layer,
                    a,
                    b,
                    width_nm,
                    net: net_name,
                    origin: CopperOrigin::Manual(None),
                    locked: true,
                });
            }
            "arc" => {
                let layer_s = find_child(sub, "layer")
                    .and_then(|v| v.get(1))
                    .and_then(|e| e.as_atom())
                    .unwrap_or("");
                let Some(layer) = parse_copper_layer(layer_s) else {
                    continue;
                };
                let (Some(s), Some(m), Some(e)) = (
                    parse_xy_req(sub, "start")?,
                    parse_xy_req(sub, "mid")?,
                    parse_xy_req(sub, "end")?,
                ) else {
                    continue;
                };
                let width_nm = parse_pos_mm_opt(
                    sub,
                    "width",
                    "arc width",
                    effective_rules.min_trace_nm,
                )?;
                let net_name = resolve_net_child(sub, &net_id_map);
                let pts = linearize_arc_3pt(s, m, e, 8);
                for w in pts.windows(2) {
                    let a = to_pt(w[0].0, w[0].1)?;
                    let b = to_pt(w[1].0, w[1].1)?;
                    if a != b {
                        if tracks.len() >= MAX_PCB_TRACKS {
                            return Err(CoreError::fmt(format_args!(
                                "kicad_pcb: track segment count exceeds MAX_PCB_TRACKS ({})",
                                MAX_PCB_TRACKS
                            )));
                        }
                        tracks.push(TrackSegment {
                            layer,
                            a,
                            b,
                            width_nm,
                            net: net_name.clone(),
                            origin: CopperOrigin::Manual(None),
                            locked: true,
                        });
                    }
                }
            }
            "via" => {
                if vias.len() >= MAX_PCB_VIAS {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_pcb: via count exceeds MAX_PCB_VIAS ({})",
                        MAX_PCB_VIAS
                    )));
                }
                let Some((vx, vy)) = parse_xy_req(sub, "at")? else {
                    continue;
                };
                let pos = to_pt(vx, vy)?;
                let via_tok = sub
                    .get(1)
                    .and_then(|e| e.as_atom())
                    .filter(|&k| matches!(k, "blind" | "buried" | "micro"));
                let via_layers: Vec<Layer> = find_child(sub, "layers")
                    .map(|l| {
                        l[1..]
                            .iter()
                            .filter_map(|e| e.as_atom().and_then(parse_copper_layer))
                            .collect()
                    })
                    .unwrap_or_default();
                let (start_layer, end_layer) = if via_layers.len() >= 2 {
                    (via_layers[0], via_layers[1])
                } else if via_layers.len() == 1 {
                    (via_layers[0], via_layers[0])
                } else {
                    (Layer::Top, Layer::Bottom)
                };
                if start_layer == end_layer {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_pcb: zero-length via span {}->{}",
                        start_layer.kicad_name(),
                        end_layer.kicad_name()
                    )));
                }
                let is_full_thru = matches!(
                    (start_layer, end_layer),
                    (Layer::Top, Layer::Bottom) | (Layer::Bottom, Layer::Top)
                );
                let kind = if via_tok == Some("micro") {
                    ViaKind::Micro
                } else if is_full_thru {
                    ViaKind::Through
                } else if start_layer.is_outer() || end_layer.is_outer() {
                    ViaKind::Blind
                } else {
                    ViaKind::Buried
                };
                let od = parse_pos_mm_opt(sub, "size", "via size", effective_rules.min_via_od_nm)?;
                let drill =
                    parse_pos_mm_opt(sub, "drill", "via drill", effective_rules.min_via_drill_nm)?;
                let net_name = resolve_net_child(sub, &net_id_map);
                vias.push(Via {
                    pos,
                    drill_nm: drill,
                    outer_dia_nm: od,
                    net: net_name,
                    origin: CopperOrigin::Manual(None),
                    tented_top: true,
                    tented_bottom: true,
                    locked: true,
                    start_layer,
                    end_layer,
                    kind,
                    filled_capped: false,
                });
            }
            "zone" => {
                parse_pcb_zone(
                    sub,
                    &to_pt,
                    &net_id_map,
                    &effective_rules,
                    layer_count,
                    obb,
                    &mut keepouts,
                    &mut pours,
                    &mut plane_intents,
                    &mut any_unfilled_zone,
                )?;
            }
            "gr_text" if sub.len() >= 2 => {
                if let Some(txt) = sub[1].as_atom() {
                    let layer_s = find_child(sub, "layer")
                        .and_then(|v| v.get(1))
                        .and_then(|e| e.as_atom())
                        .unwrap_or("");
                    let layer = match layer_s {
                        "F.SilkS" | "F.Silkscreen" => Some(Layer::Top),
                        "B.SilkS" | "B.Silkscreen" => Some(Layer::Bottom),
                        _ => None,
                    };
                    if let (Some(layer), Some((tx, ty, trot))) = (layer, parse_at_xyr(sub, "at")) {
                        let (sz, stroke) = parse_text_effects(sub);
                        labels.push(SilkLabel {
                            text: txt.to_string(),
                            pos: to_pt(tx, ty)?,
                            layer,
                            size_nm: sz,
                            stroke_nm: stroke,
                            rot_mdeg: trot,
                            auto_refdes: None,
                        });
                    }
                }
            }
            _ => {}
        }
    }

    // Auto-upgrade board outline layer_count (2/4/6/8) from max copper layer across tracks,
    // zones, keepouts, and via spans (never downgrade).
    let mut max_lc = layer_count;
    for t in &tracks {
        max_lc = max_lc.max(min_layers_for_layer(t.layer));
    }
    for p in &pours {
        max_lc = max_lc.max(min_layers_for_layer(p.layer));
    }
    for p in &plane_intents {
        max_lc = max_lc.max(min_layers_for_layer(p.layer));
    }
    for v in &vias {
        max_lc = max_lc
            .max(min_layers_for_layer(v.start_layer))
            .max(min_layers_for_layer(v.end_layer));
    }
    for ko in &keepouts {
        max_lc = max_lc.max(min_layers_for_keepout(ko.layers));
    }
    if let Some(out_arc) = state.outline.as_mut() {
        let o = Arc::make_mut(out_arc);
        if max_lc > o.layer_count {
            o.layer_count = max_lc;
            o.stackup = infer_stackup_for_layers(max_lc, first_prepreg_nm);
            if can_auto_rules && max_lc >= 4 {
                let mut upgraded = default_rules_for_layers(max_lc);
                if let Some(nm) = pad_to_mask_nm {
                    upgraded.mask_expansion_nm = upgraded.mask_expansion_nm.max(nm);
                }
                state.rules = Arc::new(upgraded);
            }
        }
    }
    // Normalize KeepoutLayers::Mask(mask) ONLY AFTER `max_lc` is finalized so an F&B.Cu
    // keepout on a 4L/6L/8L board is never widened into KeepoutLayers::Both (all inner layers)!
    let all_mask = u8::MAX >> (8 - max_lc.clamp(2, 8));
    for ko in &mut keepouts {
        if let KeepoutLayers::Mask(mask) = ko.layers {
            if mask == all_mask {
                ko.layers = KeepoutLayers::Both;
            } else if mask.count_ones() == 1 {
                ko.layers = match Layer::from_idx(mask.trailing_zeros() as usize) {
                    Some(Layer::Top) => KeepoutLayers::Top,
                    Some(Layer::Bottom) => KeepoutLayers::Bottom,
                    Some(Layer::In1) => KeepoutLayers::In1,
                    Some(Layer::In2) => KeepoutLayers::In2,
                    Some(Layer::In3) => KeepoutLayers::In3,
                    Some(Layer::In4) => KeepoutLayers::In4,
                    Some(Layer::In5) => KeepoutLayers::In5,
                    Some(Layer::In6) => KeepoutLayers::In6,
                    None => KeepoutLayers::Mask(mask),
                };
            }
        }
    }

    // Register every non-empty net discovered on tracks, arcs, vias, pours, or plane intents
    // (essential for KiCad 10.0 where top-level `(net <id> "<name>")` declarations are absent),
    // and prune unused top-level KiCad 6–9 net declarations that have zero pads or copper.
    let mut used_copper_nets: Vec<String> = tracks
        .iter()
        .map(|t| t.net.clone())
        .chain(vias.iter().map(|v| v.net.clone()))
        .chain(pours.iter().map(|p| p.net.clone()))
        .chain(plane_intents.iter().map(|p| p.net.clone()))
        .filter(|n| !n.is_empty())
        .collect();
    tracera_core::compact_sort(&mut used_copper_nets);
    used_copper_nets.dedup();
    for name in &used_copper_nets {
        nets_map.entry(name.clone()).or_insert_with(|| Net {
            name: name.clone(),
            pads: Vec::new(),
            class: NetClass::default(),
            power_source: false,
        });
    }
    nets_map.retain(|k, v| !v.pads.is_empty() || used_copper_nets.binary_search(k).is_ok());

    state.components = Arc::new(comps_map);
    state.placement_dag = Arc::new(placement_dag);
    state.nets = Arc::new(nets_map);
    state.tracks = Arc::new(tracks);
    state.vias = Arc::new(vias);
    state.pours = Arc::new(pours);
    state.plane_intents = Arc::new(plane_intents);
    state.keepouts = Arc::new(keepouts);
    state.labels = Arc::new(labels);
    state.pours_dirty = any_unfilled_zone;

    Ok((state, notes))
}

/// Apply design rule limits from a companion KiCad 8/9 `.kicad_pro` JSON file.
/// Strips a leading UTF-8 BOM, parses JSON strictly (returning an error on malformed JSON),
/// and reads ONLY `root["board"]["design_settings"]["rules"]`.
/// Tighten-only: never weakens the selected fab preset below its safety floor.
pub fn try_apply_kicad_pro_rules(
    pro_src: &str,
    rules: &mut DesignRules,
) -> Result<(), CoreError> {
    let trimmed = pro_src.strip_prefix('\u{FEFF}').unwrap_or(pro_src).trim();
    if trimmed.is_empty() {
        return Ok(());
    }
    let root = parse_json_with_limit(trimmed, MAX_PAYLOAD_BYTES)
        .map_err(|e| CoreError::fmt(format_args!("kicad_pro: invalid JSON: {}", e)))?;
    let Some(r) = root
        .get("board")
        .and_then(|b| b.get("design_settings"))
        .and_then(|ds| ds.get("rules"))
    else {
        return Ok(());
    };
    let extract_mm = |key: &str| -> Option<i64> {
        let v = match r.get(key)? {
            Json::Num(n) => *n,
            Json::Int(i) => *i as f64,
            _ => return None,
        };
        if v.is_finite() && v > 0.0 {
            mm_to_nm(v).ok()
        } else {
            None
        }
    };
    if let Some(v) = extract_mm("min_track_width") {
        rules.min_trace_nm = rules.min_trace_nm.max(v);
    }
    if let Some(v) = extract_mm("min_clearance") {
        rules.min_clearance_nm = rules.min_clearance_nm.max(v);
    }
    if let Some(v) = extract_mm("min_via_diameter") {
        rules.min_via_od_nm = rules.min_via_od_nm.max(v);
    }
    if let Some(v) = extract_mm("min_through_hole_diameter") {
        rules.min_via_drill_nm = rules.min_via_drill_nm.max(v);
    }
    if let Some(v) = extract_mm("min_copper_edge_clearance") {
        rules.min_copper_to_edge_nm = rules.min_copper_to_edge_nm.max(v);
    }
    if let Some(v) = extract_mm("min_silk_clearance") {
        rules.min_silk_to_mask_nm = rules.min_silk_to_mask_nm.max(v);
    }
    rules.min_via_od_nm = rules.min_via_od_nm.max(rules.min_via_drill_nm);
    Ok(())
}

/// Optional helper: apply design rule limits from a companion KiCad 8/9 `.kicad_pro` JSON file.
/// Strips a leading UTF-8 BOM and reads ONLY `root["board"]["design_settings"]["rules"]`.
/// Tighten-only: never weakens the selected fab preset below its safety floor.
pub fn apply_kicad_pro_rules(pro_src: &str, rules: &mut DesignRules) {
    let _ = try_apply_kicad_pro_rules(pro_src, rules);
}

fn parse_bounded_margin_nm(expr: &SExpr, ctx: &str) -> Result<i64, CoreError> {
    let mm = parse_f64(expr, ctx)?;
    if !mm.is_finite() || mm.abs() > 10.0 {
        return Err(CoreError::fmt(format_args!(
            "kicad_pcb: {} {} mm out of range [-10, 10]",
            ctx, mm
        )));
    }
    mm_to_nm(mm)
}

fn parse_bounded_paste_ratio(expr: &SExpr, ctx: &str) -> Result<f64, CoreError> {
    let r = parse_f64(expr, ctx)?;
    if !r.is_finite() || r.abs() > 2.0 {
        return Err(CoreError::fmt(format_args!(
            "kicad_pcb: {} {} out of range [-2, 2]",
            ctx, r
        )));
    }
    Ok(r)
}

/// Strip `#` line comments outside double-quoted strings for KiCad `.kicad_dru` files
/// (normalizing `\r\n` and bare `\r` to `\n`, leaving `;` comments for `parse_sexprs`,
/// and preserving `#` inside quoted names).
fn strip_dru_hash_comments(src: &str) -> String {
    let normalized: std::borrow::Cow<'_, str> = if src.contains('\r') {
        std::borrow::Cow::Owned(src.replace("\r\n", "\n").replace('\r', "\n"))
    } else {
        std::borrow::Cow::Borrowed(src)
    };
    let mut out = String::with_capacity(normalized.len());
    let mut in_str = false;
    let mut esc = false;
    let mut chars = normalized.chars().peekable();
    while let Some(c) = chars.next() {
        if in_str {
            out.push(c);
            if esc {
                esc = false;
            } else if c == '\\' {
                esc = true;
            } else if c == '"' {
                in_str = false;
            }
        } else if c == '"' {
            in_str = true;
            out.push(c);
        } else if c == ';' {
            out.push(c);
            for nc in chars.by_ref() {
                out.push(nc);
                if nc == '\n' {
                    break;
                }
            }
        } else if c == '#' {
            for nc in chars.by_ref() {
                if nc == '\n' {
                    out.push('\n');
                    break;
                }
            }
        } else {
            out.push(c);
        }
    }
    out
}

/// Parse a KiCad `.kicad_dru` length value with optional unit suffix (`mm`, `mil`, `in`, `um`, `th`).
/// Accepts either a single token (`"0.2mm"`, `"8mil"`, `"0.01in"`, `"0.2"`) or a pair (`"0.2"`, `"mm"`).
/// Returns `Err` when a numeric value with a recognized length unit is non-finite or overflows
/// coordinate bounds (e.g. `1e308mm`, `NaN`, `inf`, `50000in`).
fn parse_dru_dim_nm(atom: &str, unit_atom: Option<&str>) -> Result<Option<i64>, CoreError> {
    let s = atom.trim();
    if s.is_empty() {
        return Ok(None);
    }
    let low = s.to_lowercase();
    let (num_s, unit_s): (&str, String) = if let Some(u) = unit_atom {
        (low.as_str(), u.trim().to_lowercase())
    } else if let Some(v) = low.strip_suffix("mm") {
        (v.trim(), "mm".to_string())
    } else if let Some(v) = low.strip_suffix("mil") {
        (v.trim(), "mil".to_string())
    } else if let Some(v) = low.strip_suffix("th") {
        (v.trim(), "mil".to_string())
    } else if let Some(v) = low.strip_suffix("in") {
        (v.trim(), "in".to_string())
    } else if let Some(v) = low.strip_suffix("um") {
        (v.trim(), "um".to_string())
    } else if let Some(v) = low.strip_suffix("µm") {
        (v.trim(), "um".to_string())
    } else if let Some(v) = low.strip_suffix("μm") {
        (v.trim(), "um".to_string())
    } else {
        (low.as_str(), "mm".to_string())
    };
    if !matches!(
        unit_s.as_str(),
        "mm" | "" | "mil" | "th" | "in" | "um" | "µm" | "μm"
    ) {
        return Ok(None);
    }
    let Ok(val) = num_s.parse::<f64>() else {
        return Ok(None);
    };
    if !val.is_finite() {
        return Err(CoreError::fmt(format_args!(
            "kicad_dru: non-finite dimension '{}'",
            atom
        )));
    }
    let nm = match unit_s.as_str() {
        "mm" | "" => mm_to_nm(val).map_err(|e| {
            CoreError::fmt(format_args!(
                "kicad_dru: dimension '{}' out of range ({})",
                atom, e.msg
            ))
        })?,
        "mil" | "th" => {
            let n = (val * 25_400.0).round();
            if !n.is_finite() || n.abs() > MAX_COORD_NM as f64 {
                return Err(CoreError::fmt(format_args!(
                    "kicad_dru: dimension '{}' exceeds +/-1000 mm limit",
                    atom
                )));
            }
            n as i64
        }
        "in" => {
            let n = (val * 25_400_000.0).round();
            if !n.is_finite() || n.abs() > MAX_COORD_NM as f64 {
                return Err(CoreError::fmt(format_args!(
                    "kicad_dru: dimension '{}' exceeds +/-1000 mm limit",
                    atom
                )));
            }
            n as i64
        }
        "um" | "µm" | "μm" => {
            let n = (val * 1_000.0).round();
            if !n.is_finite() || n.abs() > MAX_COORD_NM as f64 {
                return Err(CoreError::fmt(format_args!(
                    "kicad_dru: dimension '{}' exceeds +/-1000 mm limit",
                    atom
                )));
            }
            n as i64
        }
        _ => return Ok(None),
    };
    if nm > MAX_COORD_NM {
        return Err(CoreError::fmt(format_args!(
            "kicad_dru: dimension '{}' exceeds +/-1000 mm limit",
            atom
        )));
    }
    if nm < 0 {
        return Ok(None);
    }
    Ok(Some(nm))
}

fn apply_kicad_dru_rules_inner(
    dru_src: &str,
    rules: &mut DesignRules,
) -> Result<(Vec<String>, Option<CoreError>), CoreError> {
    let mut notes = Vec::new();
    let mut first_err: Option<CoreError> = None;
    let dru_src = dru_src.strip_prefix('\u{FEFF}').unwrap_or(dru_src);
    let cleaned = strip_dru_hash_comments(dru_src);
    let exprs = parse_sexprs(&cleaned).map_err(|e| {
        CoreError::fmt(format_args!(
            "kicad_dru: parse error ({})",
            e.msg.replacen("kicad_mod:", "kicad_dru:", 1)
        ))
    })?;

    // Collect rules with (priority, source_order, node_slice) so higher-priority rules apply last.
    let mut parsed_rules: Vec<(i64, usize, &[SExpr])> = Vec::new();
    for (idx, expr) in exprs.iter().enumerate() {
        let Some(list) = expr.as_list() else {
            continue;
        };
        let Some(tag) = list.first().and_then(|e| e.as_atom()) else {
            continue;
        };
        match tag {
            "version" => {
                if let Some(v) = list.get(1).and_then(|e| e.as_atom()) {
                    if v != "1" {
                        notes.push(format!("dru: unexpected version '{}' (expected 1)", v));
                    }
                }
            }
            "rule" => {
                let prio = find_child(list, "priority")
                    .and_then(|p| p.get(1))
                    .and_then(|e| e.as_atom())
                    .and_then(|s| s.parse::<i64>().ok())
                    .unwrap_or(0);
                parsed_rules.push((prio, idx, list));
            }
            _ => {}
        }
    }

    tracera_core::compact_sort_by(&mut parsed_rules, |a, b| (a.0, a.1).cmp(&(b.0, b.1)));

    for (_, _, rule_node) in parsed_rules {
        let rule_name = rule_node
            .get(1)
            .and_then(|e| e.as_atom())
            .unwrap_or("unnamed");

        if let Some(sev) = rule_node
            .get(2..)
            .unwrap_or(&[])
            .iter()
            .rev()
            .filter_map(|e| e.as_list())
            .find(|sub| sub.first().and_then(|s| s.as_atom()) == Some("severity"))
            .and_then(|s| s.get(1))
            .and_then(|e| e.as_atom())
        {
            if matches!(sev, "ignore" | "exclusion") {
                notes.push(format!(
                    "dru: skipped rule '{}' (severity '{}')",
                    rule_name, sev
                ));
                continue;
            }
        }

        if let Some(cond_node) = find_child(rule_node, "condition") {
            let is_explicit_empty = cond_node.len() == 2
                && cond_node
                    .get(1)
                    .and_then(|e| e.as_atom())
                    .is_some_and(|s| s.trim().is_empty());
            if !is_explicit_empty {
                let cond_desc = cond_node
                    .get(1)
                    .and_then(|e| e.as_atom())
                    .unwrap_or("<complex>");
                notes.push(format!(
                    "dru: unsupported conditional rule '{}' skipped (condition: \"{}\")",
                    rule_name, cond_desc
                ));
                continue;
            }
        }

        if let Some(layer_spec) = find_child(rule_node, "layer")
            .and_then(|l| l.get(1))
            .and_then(|e| e.as_atom())
        {
            if !matches!(layer_spec, "*" | "*.Cu") {
                notes.push(format!(
                    "dru: unsupported layer-scoped rule '{}' skipped (layer: \"{}\")",
                    rule_name, layer_spec
                ));
                continue;
            }
        }

        let Some(children) = rule_node.get(2..) else {
            notes.push(format!("dru: malformed rule '{}' (missing constraints)", rule_name));
            continue;
        };
        for child in children {
            let Some(cnode) = child.as_list() else {
                continue;
            };
            if cnode.first().and_then(|e| e.as_atom()) != Some("constraint") {
                continue;
            }
            let Some(ctype) = cnode.get(1).and_then(|e| e.as_atom()) else {
                continue;
            };
            let min_val = match find_child(cnode, "min") {
                Some(m) => match m.get(1).and_then(|e| e.as_atom()) {
                    Some(first) => {
                        let second = m.get(2).and_then(|e| e.as_atom());
                        match parse_dru_dim_nm(first, second) {
                            Ok(v) => v,
                            Err(e) => {
                                notes.push(format!(
                                    "dru: rule '{}' constraint '{}' invalid ({})",
                                    rule_name, ctype, e.msg
                                ));
                                if first_err.is_none() {
                                    first_err = Some(e);
                                }
                                continue;
                            }
                        }
                    }
                    None => None,
                },
                None => None,
            };
            let Some(val_nm) = min_val else {
                notes.push(format!(
                    "dru: rule '{}' constraint '{}' has no supported (min ...) value",
                    rule_name, ctype
                ));
                continue;
            };

            // Tighten-only: never loosen below the active fab preset safety floor.
            let tighten = |slot: &mut i64| -> bool {
                if val_nm > *slot {
                    *slot = val_nm;
                    true
                } else {
                    false
                }
            };
            let outcome: Option<bool> = match ctype {
                "clearance" => Some(tighten(&mut rules.min_clearance_nm)),
                "track_width" => Some(tighten(&mut rules.min_trace_nm)),
                "via_diameter" => Some(tighten(&mut rules.min_via_od_nm)),
                "via_drill" => Some(tighten(&mut rules.min_via_drill_nm)),
                "hole_clearance" => {
                    let a = tighten(&mut rules.min_pth_to_copper_nm);
                    let b = tighten(&mut rules.min_npth_to_copper_nm);
                    Some(a || b)
                }
                "edge_clearance" | "copper_edge_clearance" => {
                    Some(tighten(&mut rules.min_copper_to_edge_nm))
                }
                "annular_width" => {
                    let a = tighten(&mut rules.min_via_annular_nm);
                    let b = tighten(&mut rules.min_tht_annular_nm);
                    Some(a || b)
                }
                "silk_clearance" => Some(tighten(&mut rules.min_silk_to_mask_nm)),
                "solder_mask_bridge" => Some(tighten(&mut rules.min_mask_bridge_nm)),
                "hole_to_hole" => Some(tighten(&mut rules.min_drill_to_drill_diff_nm)),
                "solder_mask_expansion" => Some(tighten(&mut rules.mask_expansion_nm)),
                "text_thickness" => Some(tighten(&mut rules.min_silk_width_nm)),
                "text_height" => Some(tighten(&mut rules.min_silk_height_nm)),
                _ => {
                    notes.push(format!(
                        "dru: unsupported constraint '{}' in rule '{}'",
                        ctype, rule_name
                    ));
                    None
                }
            };
            match outcome {
                Some(true) => notes.push(format!(
                    "dru: rule '{}' applied {} >= {}mm",
                    rule_name,
                    ctype,
                    fmt_nm_mm(val_nm, 4)
                )),
                Some(false) => notes.push(format!(
                    "dru: rule '{}' ignored looser {} ({}mm < preset floor)",
                    rule_name,
                    ctype,
                    fmt_nm_mm(val_nm, 4)
                )),
                None => {}
            }
        }
    }

    rules.min_via_od_nm = rules.min_via_od_nm.max(rules.min_via_drill_nm);
    Ok((notes, first_err))
}

/// Apply custom DRC rules from a KiCad `.kicad_dru` S-expression file onto `DesignRules`.
///
/// Supports `(version 1)`, unconditional `(rule "name" (constraint <type> (min <val>)) ...)`
/// with `mm`, `mil`, `in`, and `um` unit suffixes for `clearance`, `track_width`, `via_diameter`,
/// `via_drill`, `hole_clearance`, `edge_clearance`, `annular_width`, `silk_clearance`,
/// `solder_mask_bridge` (plus `hole_to_hole`, `solder_mask_expansion`, `text_thickness`, `text_height`).
/// Returns human-readable notes describing applied rules and any skipped conditional/unsupported rules.
pub fn try_apply_kicad_dru_rules(
    dru_src: &str,
    rules: &mut DesignRules,
) -> Result<Vec<String>, CoreError> {
    let mut candidate = rules.clone();
    let (notes, first_err) = apply_kicad_dru_rules_inner(dru_src, &mut candidate)?;
    if let Some(err) = first_err {
        return Err(err);
    }
    *rules = candidate;
    Ok(notes)
}

/// Backwards-compatible wrapper around [`try_apply_kicad_dru_rules`] that surfaces parse errors
/// as notes instead of `Err`.
pub fn apply_kicad_dru_rules(dru_src: &str, rules: &mut DesignRules) -> Vec<String> {
    match apply_kicad_dru_rules_inner(dru_src, rules) {
        Ok((notes, _)) => notes,
        Err(e) => vec![format!("dru: {}", e.msg)],
    }
}

#[allow(clippy::too_many_arguments)]
fn parse_pcb_footprint(
    sub: &[SExpr],
    to_pt: &dyn Fn(f64, f64) -> Result<Pt, CoreError>,
    net_id_map: &[(i64, String)],
    rules: &DesignRules,
    auto_ref_counter: &mut usize,
    total_pads: &mut usize,
    comps_map: &mut BTreeMap<String, Component>,
    placement_dag: &mut BTreeMap<String, PlacementConstraint>,
    nets_map: &mut BTreeMap<String, Net>,
    keepouts: &mut Vec<Keepout>,
    labels: &mut Vec<SilkLabel>,
) -> Result<(), CoreError> {
    let Some(fp_body) = sub.get(2..) else {
        return Err(CoreError::new(
            "kicad_pcb: malformed footprint (missing library name)",
        ));
    };
    let fp_name = sub
        .get(1)
        .and_then(|e| e.as_atom())
        .unwrap_or("Unknown")
        .rsplit(':')
        .next()
        .filter(|n| !n.is_empty())
        .unwrap_or("Unknown")
        .to_string();

    let layer_s = find_child(sub, "layer")
        .and_then(|v| v.get(1))
        .and_then(|e| e.as_atom())
        .unwrap_or("F.Cu");
    let side = if layer_s == "B.Cu" {
        Layer::Bottom
    } else {
        Layer::Top
    };
    let is_bottom = side == Layer::Bottom;

    let (fx, fy, frot) = parse_at_xyr_req(sub, "at")?.unwrap_or((0.0, 0.0, 0));
    let comp_pos = to_pt(fx, fy)?;

    // Reference & Value: support KiCad 8 `(property "Reference" ...)` and KiCad 6/7 `(fp_text reference ...)`
    let mut refdes = String::new();
    let mut tracera_ref: Option<String> = None;
    let mut explicit_overhang = false;
    let mut cpl_rot_offset_mdeg: i32 = 0;
    let mut cpl_xy_offset_nm = Pt::new(0, 0);
    let mut value = String::new();
    let mut ref_label_info: Option<(f64, f64, i32, i64, i64, bool)> = None;
    let mut explicit_dnp = false;
    let mut attr_mount: Option<MountType> = None;
    let mut fp_mask_margin: Option<i64> = None;
    let mut fp_paste_margin: Option<i64> = None;
    let mut fp_paste_ratio: Option<f64> = None;

    for item in fp_body {
        let Some(node) = item.as_list() else {
            continue;
        };
        let Some(tag) = node.first().and_then(|e| e.as_atom()) else {
            continue;
        };
        match tag {
            "solder_mask_margin" if node.len() >= 2 => {
                fp_mask_margin = Some(parse_bounded_margin_nm(&node[1], "footprint solder_mask_margin")?);
            }
            "solder_paste_margin" if node.len() >= 2 => {
                fp_paste_margin = Some(parse_bounded_margin_nm(&node[1], "footprint solder_paste_margin")?);
            }
            "solder_paste_margin_ratio" if node.len() >= 2 => {
                fp_paste_ratio = Some(parse_bounded_paste_ratio(
                    &node[1],
                    "footprint solder_paste_margin_ratio",
                )?);
            }
            "property" if node.len() >= 3 => {
                let key = node[1].as_atom().unwrap_or("");
                let val = node[2].as_atom().unwrap_or("");
                if key == "Reference" {
                    refdes = val.to_string();
                    let hidden = is_text_hidden(node);
                    if let Some((rx, ry, rrot)) = parse_at_xyr(node, "at") {
                        let (sz, st) = parse_text_effects(node);
                        ref_label_info = Some((rx, ry, rrot, sz, st, hidden));
                    }
                } else if key == "Value" {
                    value = val.to_string();
                } else if key == "Tracera_Ref" && !val.is_empty() {
                    tracera_ref = Some(val.to_string());
                } else if key == "Tracera_Overhang" {
                    explicit_overhang = val.eq_ignore_ascii_case("true");
                } else if key == "Tracera_Cpl_Rot_Mdeg" {
                    if let Ok(v) = val.trim().parse::<i32>() {
                        cpl_rot_offset_mdeg = norm_mdeg(v);
                    }
                } else if key == "Tracera_Cpl_Xy_Nm" {
                    if let Some((xs, ys)) = val.trim().split_once(',') {
                        if let (Ok(x), Ok(y)) =
                            (xs.trim().parse::<i64>(), ys.trim().parse::<i64>())
                        {
                            if x.abs() <= MAX_COORD_NM && y.abs() <= MAX_COORD_NM {
                                cpl_xy_offset_nm = Pt::new(x, y);
                            }
                        }
                    }
                }
            }
            "fp_text" if node.len() >= 3 => {
                let kind = node[1].as_atom().unwrap_or("");
                let val = node[2].as_atom().unwrap_or("");
                if kind == "reference" && refdes.is_empty() {
                    refdes = val.to_string();
                    let hidden = is_text_hidden(node);
                    if let Some((rx, ry, rrot)) = parse_at_xyr(node, "at") {
                        let (sz, st) = parse_text_effects(node);
                        ref_label_info = Some((rx, ry, rrot, sz, st, hidden));
                    }
                } else if kind == "value" && value.is_empty() {
                    value = val.to_string();
                }
            }
            "attr" => {
                for a in &node[1..] {
                    match a.as_atom() {
                        Some("smd") => attr_mount = Some(MountType::Smd),
                        Some("through_hole") => attr_mount = Some(MountType::Tht),
                        Some("dnp") | Some("exclude_from_bom") | Some("board_only") => {
                            explicit_dnp = true;
                        }
                        _ => {}
                    }
                }
            }
            _ => {}
        }
    }

    if let Some(tr) = tracera_ref {
        refdes = tr;
    }
    if refdes.is_empty() || refdes == "REF**" {
        refdes = format!("G{}", *auto_ref_counter);
        *auto_ref_counter += 1;
    }
    if comps_map.contains_key(&refdes) {
        let base = refdes.clone();
        let mut n = 2usize;
        while comps_map.contains_key(&format!("{}_{}", base, n)) {
            n += 1;
        }
        refdes = format!("{}_{}", base, n);
    }

    // Parse pads, silkscreen, courtyard, and body in Tracera local coords
    let to_local_pt = |kx: f64, ky: f64| -> Result<Pt, CoreError> {
        let x = mm_to_nm(kx)?;
        let y = -mm_to_nm(ky)?;
        Ok(Pt::new(if is_bottom { -x } else { x }, y))
    };

    let mut pads: Vec<Pad> = Vec::new();
    let mut paste_helpers: Vec<(Pt, i64, i64, i32)> = Vec::new();
    let mut pad_nets: Vec<(String, String)> = Vec::new();
    let mut pin_aliases: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut nc_pads: BTreeSet<String> = BTreeSet::new();
    let mut used_pad_ids: BTreeSet<String> = BTreeSet::new();
    let mut explicit_pad_ids: BTreeSet<&str> = BTreeSet::new();
    for item in fp_body {
        if let Some(node) = item.as_list() {
            if node.first().and_then(|e| e.as_atom()) == Some("pad") && node.len() >= 4 {
                if let Some(raw) = node[1].as_atom() {
                    if !raw.is_empty() {
                        explicit_pad_ids.insert(raw);
                    }
                }
            }
        }
    }
    let mut npth_seq = 1usize;

    let mut silk: Vec<SilkPrimitive> = Vec::new();
    // Only the footprint's OWN courtyard layer counts (KiCad mirrors F.CrtYd -> B.CrtYd on flip);
    // silk, Cmts.User/Dwgs.User keep-out art and opposite-side courtyards never inflate it.
    let own_crtyd = if is_bottom { "B.CrtYd" } else { "F.CrtYd" };
    let mut crtyd_segs: Vec<(Pt, Pt)> = Vec::new();
    let mut body_pts: Vec<Pt> = Vec::new();
    let mut model3d: Option<Model3dRef> = None;

    for item in fp_body {
        let Some(node) = item.as_list() else {
            continue;
        };
        let Some(tag) = node.first().and_then(|e| e.as_atom()) else {
            continue;
        };
        match tag {
            "pad" if node.len() >= 4 => {
                let raw_id = node[1].as_atom().unwrap_or("");
                let ptype = node[2].as_atom().unwrap_or("");
                let pshape = node[3].as_atom().unwrap_or("");

                let layers: Vec<&str> = find_child(node, "layers")
                    .map(|l| l[1..].iter().filter_map(|e| e.as_atom()).collect())
                    .unwrap_or_default();
                let has_cu_layer = layers
                    .iter()
                    .any(|&l| l == "F.Cu" || l == "B.Cu" || l == "*.Cu");
                let hole_type = match ptype {
                    "smd" | "connect" => HoleType::None,
                    "thru_hole" => HoleType::Pth,
                    "np_thru_hole" => HoleType::Npth,
                    _ => continue,
                };
                let has_paste = layers
                    .iter()
                    .any(|&l| l == "F.Paste" || l == "B.Paste" || l == "*.Paste");
                let own_paste_layer = if is_bottom { "B.Paste" } else { "F.Paste" };
                // Collect paste-only helper sub-pads (e.g. segmented QFN/ESP32 ePad paste windows)
                // so they attach to their enclosing copper SMD pad's `paste_apertures`.
                if hole_type == HoleType::None && !has_cu_layer {
                    if has_paste
                        && (layers.contains(&"*.Paste") || layers.contains(&own_paste_layer))
                    {
                        if let Some(s) = find_child(node, "size") {
                            if s.len() >= 3 {
                                let w = parse_mm(&s[1], "paste helper w")?;
                                let h = parse_mm(&s[2], "paste helper h")?;
                                if w > 0 && h > 0 {
                                    let (pkx, pky, kprot) =
                                        parse_at_xyr_req(node, "at")?.unwrap_or((0.0, 0.0, 0));
                                    let hpos = to_local_pt(pkx, pky)?;
                                    let hrot = if is_bottom {
                                        norm_mdeg(frot - kprot)
                                    } else {
                                        norm_mdeg(kprot - frot)
                                    };
                                    paste_helpers.push((hpos, w, h, hrot));
                                }
                            }
                        }
                    }
                    continue;
                }
                let own_cu_layer = if is_bottom { "B.Cu" } else { "F.Cu" };
                if ptype == "connect" && !layers.contains(&"*.Cu") && !layers.contains(&own_cu_layer)
                {
                    continue;
                }
                if ptype == "smd" && !layers.contains(&"*.Cu") && !layers.contains(&own_cu_layer) {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_pcb: SMD pad '{}' on {} footprint '{}' has mismatched copper layer (expected {})",
                        raw_id,
                        if is_bottom { "B.Cu" } else { "F.Cu" },
                        refdes,
                        own_cu_layer
                    )));
                }

                let (pkx, pky, kprot) = parse_at_xyr_req(node, "at")?.unwrap_or((0.0, 0.0, 0));
                let mut pos = to_local_pt(pkx, pky)?;
                // KiCad `.kicad_pcb` stores pad rotation as BOARD-ABSOLUTE visual CCW!
                let local_rot = if is_bottom {
                    norm_mdeg(frot - kprot)
                } else {
                    norm_mdeg(kprot - frot)
                };

                let (mut sw, mut sh) = if let Some(s) = find_child(node, "size") {
                    if s.len() < 3 {
                        return Err(CoreError::from_str("kicad_pcb: pad (size) requires w and h"));
                    }
                    let w = parse_mm(&s[1], "pad w")?;
                    let h = parse_mm(&s[2], "pad h")?;
                    if w < 0 || h < 0 {
                        return Err(CoreError::from_str("kicad_pcb: negative pad size"));
                    }
                    if pshape != "custom" && hole_type != HoleType::Npth && (w == 0 || h == 0) {
                        return Err(CoreError::from_str("kicad_pcb: zero copper pad size"));
                    }
                    (w, h)
                } else {
                    (500_000, 500_000)
                };

                if pshape == "custom" {
                    if let Some((eff_w, eff_h, shift_pad)) =
                        compute_custom_pad_bbox(node, sw, sh)?
                    {
                        sw = eff_w;
                        sh = eff_h;
                        if shift_pad != Pt::new(0, 0) {
                            let rot_rel = norm_mdeg(kprot - frot);
                            let v = rotate_pt(shift_pad, rot_rel);
                            let delta_local = if is_bottom {
                                Pt::new(-v.x, v.y)
                            } else {
                                v
                            };
                            pos = pos.add(delta_local);
                        }
                    }
                } else if pshape == "trapezoid" {
                    if let Some((dx_mm, dy_mm)) = parse_xy_req(node, "rect_delta")? {
                        let dx_nm = mm_to_nm(dx_mm)?.abs();
                        let dy_nm = mm_to_nm(dy_mm)?.abs();
                        // KiCad PAD::BuildPadPolygon / specctra_export.cpp:
                        // corners are (±(size.x/2 + delta.y/2), ±(size.y/2 + delta.x/2)).
                        sw += dy_nm;
                        sh += dx_nm;
                    }
                }
                if hole_type == HoleType::None && has_cu_layer && (sw <= 0 || sh <= 0) {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_pcb: copper SMD pad '{}' on '{}' has non-positive effective size ({}x{} nm)",
                        raw_id, refdes, sw, sh
                    )));
                }

                let mut drill_nm = 0i64;
                let mut slot_nm = None;
                if let Some(dr) = find_child(node, "drill") {
                    if dr.len() < 2 {
                        return Err(CoreError::from_str("kicad_pcb: empty pad (drill)"));
                    }
                    if dr[1].as_atom() == Some("oval") {
                        let dx = parse_mm(
                            dr.get(2)
                                .ok_or_else(|| CoreError::from_str("kicad_pcb: missing oval drill x"))?,
                            "drill oval x",
                        )?;
                        let dy = if let Some(e) = dr.get(3).filter(|e| e.as_atom().is_some()) {
                            parse_mm(e, "drill oval y")?
                        } else {
                            dx
                        };
                        if dx <= 0 || dy <= 0 {
                            return Err(CoreError::from_str("kicad_pcb: non-positive oval drill size"));
                        }
                        drill_nm = dx.min(dy);
                        if dx != dy {
                            slot_nm = Some((dx, dy));
                        }
                    } else {
                        let d = parse_mm(&dr[1], "drill")?;
                        if d < 0 || (hole_type != HoleType::None && d == 0) {
                            return Err(CoreError::from_str("kicad_pcb: invalid pad drill size"));
                        }
                        drill_nm = d;
                        if let Some(e) = dr.get(2).filter(|e| e.as_atom().is_some()) {
                            let d2 = parse_mm(e, "drill y")?;
                            if d2 <= 0 {
                                return Err(CoreError::from_str("kicad_pcb: non-positive pad drill y"));
                            }
                            if d2 != drill_nm {
                                slot_nm = Some((drill_nm, d2));
                                drill_nm = drill_nm.min(d2);
                            }
                        }
                    }
                }
                if hole_type == HoleType::Pth && drill_nm <= 0 {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_pcb: thru_hole pad '{}' on '{}' missing or non-positive drill size",
                        raw_id, refdes
                    )));
                }

                let shape = match pshape {
                    "circle" => PadShape::Circle,
                    "oval" => PadShape::Obround,
                    "roundrect" => {
                        let rr = find_child(node, "roundrect_rratio")
                            .and_then(|v| v.get(1))
                            .and_then(|e| parse_f64(e, "rratio").ok())
                            .unwrap_or(0.25)
                            .clamp(0.0, 0.5);
                        PadShape::RoundedRect {
                            radius_nm: ((sw.min(sh) as f64) * rr).round() as i64,
                        }
                    }
                    _ => PadShape::Rect,
                };

                let mask_expansion_nm = if let Some(v) = find_child(node, "solder_mask_margin") {
                    let e = v.get(1).ok_or_else(|| {
                        CoreError::from_str("kicad_pcb: missing pad solder_mask_margin value")
                    })?;
                    Some(parse_bounded_margin_nm(e, "pad solder_mask_margin")?)
                } else {
                    fp_mask_margin
                };

                let thermal_relief = find_child(node, "zone_connect")
                    .and_then(|v| v.get(1))
                    .and_then(|e| e.as_atom())
                    .map(|s| s != "2")
                    .unwrap_or(hole_type != HoleType::Npth);

                let paste_margin = if let Some(v) = find_child(node, "solder_paste_margin") {
                    let e = v.get(1).ok_or_else(|| {
                        CoreError::from_str("kicad_pcb: missing pad solder_paste_margin value")
                    })?;
                    parse_bounded_margin_nm(e, "pad solder_paste_margin")?
                } else {
                    fp_paste_margin.unwrap_or(0)
                };
                let paste_ratio = if let Some(v) = find_child(node, "solder_paste_margin_ratio") {
                    let e = v.get(1).ok_or_else(|| {
                        CoreError::from_str("kicad_pcb: missing pad solder_paste_margin_ratio value")
                    })?;
                    parse_bounded_paste_ratio(e, "pad solder_paste_margin_ratio")?
                } else {
                    fp_paste_ratio.unwrap_or(0.0)
                };
                let pad_dw = (sw as f64 * paste_ratio).round() as i64;
                let pad_dh = (sh as f64 * paste_ratio).round() as i64;
                let pw = sw.saturating_add(2i64.saturating_mul(paste_margin.saturating_add(pad_dw)));
                let ph = sh.saturating_add(2i64.saturating_mul(paste_margin.saturating_add(pad_dh)));
                let paste_apertures = if hole_type == HoleType::None && has_paste && sw > 0 && sh > 0
                {
                    if pw <= 0 || ph <= 0 {
                        vec![RectNm::new(0, 0, 0, 0)]
                    } else {
                        vec![RectNm::from_center_size(Pt::new(0, 0), pw, ph)]
                    }
                } else {
                    Vec::new()
                };

                let pad_id = if raw_id.is_empty() {
                    let mut id = format!("NP{}", npth_seq);
                    npth_seq += 1;
                    while used_pad_ids.contains(&id) || explicit_pad_ids.contains(id.as_str()) {
                        id = format!("NP{}", npth_seq);
                        npth_seq += 1;
                    }
                    if hole_type == HoleType::Npth {
                        nc_pads.insert(id.clone());
                    }
                    id
                } else if used_pad_ids.contains(raw_id) {
                    let mut k = 2usize;
                    let mut cand = format!("{}_{}", raw_id, k);
                    while used_pad_ids.contains(&cand) {
                        k += 1;
                        cand = format!("{}_{}", raw_id, k);
                    }
                    let entry = pin_aliases
                        .entry(raw_id.to_string())
                        .or_insert_with(|| vec![raw_id.to_string()]);
                    entry.push(cand.clone());
                    cand
                } else {
                    raw_id.to_string()
                };
                used_pad_ids.insert(pad_id.clone());

                let pnet = resolve_net_child(node, net_id_map);
                let is_nc_pad = pnet.is_empty()
                    || pnet.starts_with("unconnected-")
                    || find_child(node, "pintype")
                        .and_then(|v| v.get(1))
                        .and_then(|e| e.as_atom())
                        .is_some_and(|pt| pt == "no_connect" || pt.ends_with("+no_connect"));
                if !is_nc_pad {
                    pad_nets.push((pad_id.clone(), pnet));
                } else {
                    // KiCad `.kicad_pcb` represents schematic No-Connect pins with no net
                    // (net 0 / omitted), synthetic `unconnected-(...)` nets, or `+no_connect` pintype.
                    nc_pads.insert(pad_id.clone());
                }

                if let Some(pf) = find_child(node, "pinfunction")
                    .and_then(|v| v.get(1))
                    .and_then(|e| e.as_atom())
                {
                    let pf = pf.trim();
                    if !pf.is_empty() && pf != "~" {
                        let entry = pin_aliases.entry(pf.to_string()).or_default();
                        if !entry.contains(&pad_id) {
                            entry.push(pad_id.clone());
                        }
                    }
                }

                let size = if hole_type == HoleType::Npth {
                    (0, 0)
                } else {
                    (sw, sh)
                };

                if *total_pads >= MAX_PADS {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_pcb: total pad count exceeds MAX_PADS ({})",
                        MAX_PADS
                    )));
                }
                *total_pads += 1;

                pads.push(Pad {
                    id: pad_id,
                    pos,
                    size,
                    rot_mdeg: local_rot,
                    shape,
                    hole_type,
                    drill_nm,
                    slot_nm,
                    mask_expansion_nm,
                    paste_apertures,
                    pin_type: PinType::Passive,
                    thermal_relief,
                    fine_pitch: false,
                });
            }
            "fp_line" => {
                let l = find_child(node, "layer")
                    .and_then(|v| v.get(1))
                    .and_then(|e| e.as_atom())
                    .unwrap_or("");
                if let (Some((x1, y1)), Some((x2, y2))) =
                    (parse_xy_child(node, "start"), parse_xy_child(node, "end"))
                {
                    let a = to_local_pt(x1, y1)?;
                    let b = to_local_pt(x2, y2)?;
                    match l {
                        "F.SilkS" | "B.SilkS" | "F.Silkscreen" | "B.Silkscreen" => {
                            let w = parse_stroke_w(node).max(SILK_W);
                            silk.push(SilkPrimitive::Line { a, b, width_nm: w });
                        }
                        _ if l == own_crtyd => crtyd_segs.push((a, b)),
                        "F.Fab" | "B.Fab" => {
                            body_pts.push(a);
                            body_pts.push(b);
                        }
                        _ => {}
                    }
                }
            }
            "fp_rect" => {
                let l = find_child(node, "layer")
                    .and_then(|v| v.get(1))
                    .and_then(|e| e.as_atom())
                    .unwrap_or("");
                if let (Some((x1, y1)), Some((x2, y2))) =
                    (parse_xy_child(node, "start"), parse_xy_child(node, "end"))
                {
                    let p1 = to_local_pt(x1, y1)?;
                    let p2 = to_local_pt(x2, y2)?;
                    let r = RectNm::new(
                        p1.x.min(p2.x),
                        p1.y.min(p2.y),
                        p1.x.max(p2.x),
                        p1.y.max(p2.y),
                    );
                    match l {
                        "F.SilkS" | "B.SilkS" | "F.Silkscreen" | "B.Silkscreen" => {
                            let w = parse_stroke_w(node).max(SILK_W);
                            let c0 = Pt::new(r.min_x, r.min_y);
                            let c1 = Pt::new(r.max_x, r.min_y);
                            let c2 = Pt::new(r.max_x, r.max_y);
                            let c3 = Pt::new(r.min_x, r.max_y);
                            for (a, b) in [(c0, c1), (c1, c2), (c2, c3), (c3, c0)] {
                                silk.push(SilkPrimitive::Line { a, b, width_nm: w });
                            }
                        }
                        _ if l == own_crtyd => push_rect_segs(&mut crtyd_segs, r),
                        "F.Fab" | "B.Fab" => {
                            body_pts.push(Pt::new(r.min_x, r.min_y));
                            body_pts.push(Pt::new(r.max_x, r.max_y));
                        }
                        _ => {}
                    }
                }
            }
            "fp_circle" => {
                let l = find_child(node, "layer")
                    .and_then(|v| v.get(1))
                    .and_then(|e| e.as_atom())
                    .unwrap_or("");
                if let (Some((cx, cy)), Some((ex, ey))) =
                    (parse_xy_child(node, "center"), parse_xy_child(node, "end"))
                {
                    let center = to_local_pt(cx, cy)?;
                    let end_p = to_local_pt(ex, ey)?;
                    let r = tracera_core::isqrt128(dist_sq128(center, end_p));
                    if l == own_crtyd && r > 0 {
                        push_rect_segs(&mut crtyd_segs, RectNm::from_center_size(center, 2 * r, 2 * r));
                    }
                    if matches!(l, "F.SilkS" | "B.SilkS" | "F.Silkscreen" | "B.Silkscreen") && r > 0
                    {
                        let filled = find_child(node, "fill")
                            .and_then(|v| v.get(1))
                            .and_then(|e| e.as_atom())
                            .map(|s| s == "solid" || s == "yes")
                            .unwrap_or(false);
                        let w = if filled {
                            0
                        } else {
                            parse_stroke_w(node).max(SILK_W)
                        };
                        silk.push(SilkPrimitive::Circle {
                            center,
                            radius_nm: r,
                            width_nm: w,
                            filled,
                        });
                    }
                }
            }
            "fp_poly" => {
                let l = find_child(node, "layer")
                    .and_then(|v| v.get(1))
                    .and_then(|e| e.as_atom())
                    .unwrap_or("");
                if l == own_crtyd {
                    if let Some(pts_node) = find_child(node, "pts") {
                        let mut poly = Vec::new();
                        for (x, y) in parse_pts_mm(pts_node) {
                            poly.push(to_local_pt(x, y)?);
                        }
                        for i in 0..poly.len() {
                            crtyd_segs.push((poly[i], poly[(i + 1) % poly.len()]));
                        }
                    }
                }
            }
            "model" if node.len() >= 2 && model3d.is_none() => {
                if let Some(path) = node[1].as_atom() {
                    if validate_model3d_path(path).is_ok() {
                        let offset_nm = if let Some((ox, oy, oz)) =
                            find_child(node, "offset").and_then(parse_xyz_child)
                        {
                            mm_to_nm(ox)
                                .ok()
                                .zip(mm_to_nm(oy).ok())
                                .zip(mm_to_nm(oz).ok())
                                .map(|((x, y), z)| (x, y, z))
                                .unwrap_or((0, 0, 0))
                        } else if let Some((ox, oy, oz)) =
                            find_child(node, "at").and_then(parse_xyz_child)
                        {
                            // Legacy KiCad 5 `(model ... (at (xyz ...)))` stores offsets in inches.
                            let in_to_nm = |v: f64| -> Option<i64> {
                                if !v.is_finite() {
                                    return None;
                                }
                                let nm = v * 25_400_000.0;
                                if nm.abs() > 1e15 {
                                    return None;
                                }
                                Some(nm.round() as i64)
                            };
                            in_to_nm(ox)
                                .zip(in_to_nm(oy))
                                .zip(in_to_nm(oz))
                                .map(|((x, y), z)| (x, y, z))
                                .unwrap_or((0, 0, 0))
                        } else {
                            (0, 0, 0)
                        };
                        let rot_mdeg = find_child(node, "rotate")
                            .and_then(parse_xyz_child)
                            .and_then(|(rx, ry, rz)| {
                                Some((
                                    norm_mdeg(deg_to_mdeg(rx).ok()?),
                                    norm_mdeg(deg_to_mdeg(ry).ok()?),
                                    norm_mdeg(deg_to_mdeg(rz).ok()?),
                                ))
                            })
                            .unwrap_or((0, 0, 0));
                        model3d = Some(Model3dRef {
                            path: path.to_string(),
                            offset_nm,
                            rot_mdeg,
                        });
                    }
                }
            }
            "zone" => {
                parse_pcb_keepout_zone(node, to_pt, Some(&refdes), keepouts)?;
            }
            _ => {}
        }
    }

    // Attach paste-only helper rectangles onto their enclosing SMD copper pad
    for (hpos, hsw, hsh, hrot) in paste_helpers {
        for p in &mut pads {
            if p.hole_type != HoleType::None || !p.has_copper() {
                continue;
            }
            let rel = rotate_pt(hpos.sub(p.pos), norm_mdeg(-p.rot_mdeg));
            if rel.x.abs() <= p.size.0 / 2 && rel.y.abs() <= p.size.1 / 2 {
                let d_rot = norm_mdeg(hrot - p.rot_mdeg);
                let (aw, ah) = if (d_rot - 90_000).abs() <= 45_000 || (d_rot - 270_000).abs() <= 45_000 {
                    (hsh, hsw)
                } else {
                    (hsw, hsh)
                };
                p.paste_apertures.push(RectNm::from_center_size(rel, aw, ah));
                break;
            }
        }
    }

    // Prune trivial 1-to-1 self-aliases (e.g. pinfunction "1" on pad "1") while preserving multi-pad aliases
    pin_aliases.retain(|k, v| !(v.len() == 1 && v[0] == *k));

    // KiCad 2-pin diode/LED footprints (D_*, LED_*) follow KiCad convention: pad 1 = K, pad 2 = A
    let fp_up = fp_name.to_ascii_uppercase();
    if (fp_up.starts_with("D_") || fp_up.starts_with("LED_"))
        && pads.len() == 2
        && pads.iter().any(|p| p.id == "1")
        && pads.iter().any(|p| p.id == "2")
        && !pin_aliases.contains_key("A")
        && !pin_aliases.contains_key("K")
    {
        pin_aliases.insert("K".into(), vec!["1".into()]);
        pin_aliases.insert("A".into(), vec!["2".into()]);
    }

    auto_detect_fine_pitch(&mut pads);

    let mut pad_bb: Option<RectNm> = None;
    for p in &pads {
        let bb = pad_local_bbox(p);
        pad_bb = Some(match pad_bb {
            Some(acc) => acc.union(&bb),
            None => bb,
        });
    }
    let body_bb = pts_bbox(&body_pts);
    let crtyd_pts: Vec<Pt> = crtyd_segs.iter().flat_map(|&(a, b)| [a, b]).collect();
    let core = match (pad_bb, body_bb) {
        (Some(p), Some(b)) => Some(p.union(&b)),
        (p, b) => p.or(b),
    };
    let core_cy = core.and_then(|c| core_courtyard(&crtyd_segs, c));
    let courtyard_extra = core_cy.as_ref().map(|(_, rest)| rest.clone()).unwrap_or_default();
    let courtyard = core_cy
        .map(|(r, _)| r)
        .or_else(|| pts_bbox(&crtyd_pts))
        .or_else(|| pad_bb.map(|b| b.expand(CRTYD_MARGIN)))
        .unwrap_or(RectNm::new(-250_000, -250_000, 250_000, 250_000));
    let body = body_bb.or(pad_bb).unwrap_or(courtyard);

    let mount_type = if pads.iter().all(|p| p.hole_type == HoleType::Npth)
        || fp_name.to_ascii_lowercase().contains("fiducial")
        || fp_name.to_ascii_lowercase().contains("mountinghole")
    {
        MountType::Mech
    } else if let Some(m) = attr_mount {
        m
    } else if pads.iter().any(|p| p.hole_type == HoleType::Pth) {
        MountType::Tht
    } else {
        MountType::Smd
    };

    // Register pad-to-net connections
    for (pad_id, net_name) in pad_nets {
        let net = nets_map.entry(net_name.clone()).or_insert_with(|| Net {
            name: net_name,
            pads: Vec::new(),
            class: NetClass::default(),
            power_source: false,
        });
        let pr = PadRef::new(refdes.clone(), pad_id);
        if !net.pads.contains(&pr) {
            net.pads.push(pr);
        }
    }

    // Preserve visible footprint Reference label in Tracera's unified labels table
    if let Some((rx, ry, rrot, sz, st, hidden)) = ref_label_info {
        if !hidden && mount_type != MountType::Mech {
            let local_off = Pt::new(mm_to_nm(rx)?, -mm_to_nm(ry)?);
            let world_pos = comp_pos.add(rotate_pt(local_off, frot));
            labels.push(SilkLabel {
                text: refdes.clone(),
                pos: world_pos,
                layer: side,
                size_nm: sz.max(rules.min_silk_height_nm),
                stroke_nm: st.max(rules.min_silk_width_nm),
                rot_mdeg: rrot,
                auto_refdes: Some(refdes.clone()),
            });
        }
    }

    let is_mech = mount_type == MountType::Mech || !pads.iter().any(|p| p.has_copper());
    let is_known_overhang_preset = matches!(
        fp_name.as_str(),
        "USB_C_Receptacle_HRO_TYPE-C-31-M-12"
            | "ESP32-S3-WROOM-1"
            | "ESP32-WROOM-32E"
            | "ESP32-C3-WROOM-02"
            | "ESP32-C3-MINI-1"
            | "ESP32-C6-WROOM-1"
            | "ESP32-S3-MINI-1"
            | "RAK3172"
    ) || fp_name.to_ascii_lowercase().contains("castellated");
    let allow_edge_overhang = !is_mech && (explicit_overhang || is_known_overhang_preset);

    let comp = Component {
        refdes: refdes.clone(),
        footprint_name: fp_name,
        value,
        lcsc: None,
        mpn: None,
        voltage_rating_mv: None,
        power_rating_mw: None,
        sch_group: None,
        mount_type,
        dnp: explicit_dnp || mount_type == MountType::Mech,
        side,
        pos: comp_pos,
        rot_mdeg: frot,
        locked: true,
        allow_edge_overhang,
        edge_datum_local: Pt::new(0, 0),
        cpl_rot_offset_mdeg,
        cpl_xy_offset_nm,
        height_nm: None,
        model3d,
        courtyard,
        body,
        pads,
        pin_aliases,
        nc_pads,
        internal_groups: Vec::new(),
        waived_checks: std::collections::BTreeSet::new(),
        silk,
        courtyard_extra,
        thermal_vias: Vec::new(),
    };

    placement_dag.insert(refdes.clone(), PlacementConstraint::Fixed(comp_pos));
    comps_map.insert(refdes, comp);
    Ok(())
}

/// Parse a KiCad `(zone ... (keepout ...))` rule area (either board-level or footprint-embedded).
/// Returns `Ok(true)` if the zone contained `(keepout ...)` and was handled.
fn parse_pcb_keepout_zone(
    sub: &[SExpr],
    to_pt: &dyn Fn(f64, f64) -> Result<Pt, CoreError>,
    owner_ref: Option<&str>,
    keepouts: &mut Vec<Keepout>,
) -> Result<bool, CoreError> {
    let Some(ko) = find_child(sub, "keepout") else {
        return Ok(false);
    };
    let not_allowed = |k: &str| {
        find_child(ko, k)
            .and_then(|v| v.get(1))
            .and_then(|e| e.as_atom())
            == Some("not_allowed")
    };
    let block_copper = not_allowed("tracks") || not_allowed("pads");
    let block_pour = not_allowed("copperpour");
    let block_vias = not_allowed("vias");
    let block_components = not_allowed("footprints");

    let layers_list: Vec<&str> = find_child(sub, "layers")
        .map(|l| l[1..].iter().filter_map(|e| e.as_atom()).collect())
        .or_else(|| {
            find_child(sub, "layer")
                .and_then(|l| l.get(1))
                .and_then(|e| e.as_atom())
                .map(|s| vec![s])
        })
        .unwrap_or_default();
    let has_wild = layers_list.contains(&"*.Cu");
    let klayers = if has_wild {
        KeepoutLayers::Both
    } else {
        let mut mask = 0u8;
        for &ls in &layers_list {
            if ls == "F&B.Cu" {
                mask |= (1u8 << Layer::Top.idx()) | (1u8 << Layer::Bottom.idx());
            } else if let Some(l) = parse_copper_layer(ls) {
                mask |= 1u8 << l.idx();
            }
        }
        if mask == 0 {
            return Ok(true);
        }
        // Keep as Mask(mask) during parsing; normalize to Both/single-layer AFTER `max_lc` is finalized.
        KeepoutLayers::Mask(mask)
    };
    if let Some(poly) = find_child(sub, "polygon").and_then(|p| find_child(p, "pts")) {
        let pts_mm = parse_pts_mm_req(poly)?;
        let mut pts = Vec::with_capacity(pts_mm.len());
        for (x, y) in pts_mm {
            pts.push(to_pt(x, y)?);
        }
        if pts.len() >= 3 {
            let bb = polygon_bbox(&pts);
            let shape = detect_circle_keepout(&pts, bb).unwrap_or(KeepoutShape::Rect(bb));
            let raw_label = find_child(sub, "name")
                .and_then(|v| v.get(1))
                .and_then(|e| e.as_atom())
                .unwrap_or("");
            let label = match (owner_ref, raw_label.is_empty()) {
                (Some(owner), true) => format!("fp:{}", owner),
                (Some(owner), false) => format!("fp:{}:{}", owner, raw_label),
                (None, true) => "kicad_keepout".to_string(),
                (None, false) => raw_label.to_string(),
            };
            keepouts.push(Keepout {
                label,
                shape,
                layers: klayers,
                block_copper,
                block_pour,
                block_vias,
                block_components,
                owner_ref: owner_ref.map(str::to_string),
            });
        }
    }
    Ok(true)
}

#[allow(clippy::too_many_arguments)]
fn parse_pcb_zone(
    sub: &[SExpr],
    to_pt: &dyn Fn(f64, f64) -> Result<Pt, CoreError>,
    net_id_map: &[(i64, String)],
    rules: &DesignRules,
    board_layer_count: u8,
    board_bb: RectNm,
    keepouts: &mut Vec<Keepout>,
    pours: &mut Vec<CopperPour>,
    plane_intents: &mut Vec<PlaneIntent>,
    any_unfilled_zone: &mut bool,
) -> Result<(), CoreError> {
    // 0. Skip KiCad teardrop copper fillet zones (`(attr (teardrop ...))` / `(teardrop ...)`):
    //    they are cosmetic pad/via-to-track fillets with 0 clearance, not board copper pours.
    let is_teardrop_zone = find_child(sub, "teardrop").is_some()
        || find_child(sub, "attr").is_some_and(|attr| find_child(attr, "teardrop").is_some());
    if is_teardrop_zone {
        return Ok(());
    }

    // 1. Keepout rule areas
    if parse_pcb_keepout_zone(sub, to_pt, None, keepouts)? {
        return Ok(());
    }

    // 2. Copper pours (single-layer `(layer ...)` or multi-layer `(layers ...)` including `"*.Cu"`)
    let net_name = find_child(sub, "net_name")
        .and_then(|v| v.get(1))
        .and_then(|e| e.as_atom())
        .map(String::from)
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| resolve_net_child(sub, net_id_map));
    if net_name.is_empty() {
        return Ok(());
    }
    let mut zone_layers: Vec<Layer> = Vec::new();
    let push_layer = |dst: &mut Vec<Layer>, l: Layer| {
        if !dst.contains(&l) {
            dst.push(l);
        }
    };
    if let Some(layers_node) = find_child(sub, "layers") {
        for e in &layers_node[1..] {
            if let Some(atom) = e.as_atom() {
                if atom == "*.Cu" {
                    for &l in Layer::all(board_layer_count) {
                        push_layer(&mut zone_layers, l);
                    }
                } else if atom == "F&B.Cu" {
                    push_layer(&mut zone_layers, Layer::Top);
                    push_layer(&mut zone_layers, Layer::Bottom);
                } else if let Some(l) = parse_copper_layer(atom) {
                    push_layer(&mut zone_layers, l);
                }
            }
        }
    }
    if zone_layers.is_empty() {
        if let Some(atom) = find_child(sub, "layer")
            .and_then(|v| v.get(1))
            .and_then(|e| e.as_atom())
        {
            if atom == "*.Cu" {
                for &l in Layer::all(board_layer_count) {
                    push_layer(&mut zone_layers, l);
                }
            } else if atom == "F&B.Cu" {
                push_layer(&mut zone_layers, Layer::Top);
                push_layer(&mut zone_layers, Layer::Bottom);
            } else if let Some(l) = parse_copper_layer(atom) {
                push_layer(&mut zone_layers, l);
            }
        }
    }
    if zone_layers.is_empty() {
        return Ok(());
    }

    let mut zone_polygon: Vec<Pt> = Vec::new();
    let mut zone_bounds: Option<RectNm> = None;
    if let Some(pts_node) = find_child(sub, "polygon").and_then(|p| find_child(p, "pts")) {
        let pts_mm = parse_pts_mm_req(pts_node)?;
        let mut pts = Vec::with_capacity(pts_mm.len());
        for (x, y) in pts_mm {
            let p = to_pt(x, y)?;
            if pts.last() != Some(&p) {
                pts.push(p);
            }
        }
        if pts.len() >= 2 && pts.first() == pts.last() {
            pts.pop();
        }
        if pts.len() >= 3 && polygon_area_2x(&pts) != 0 {
            let zbb = polygon_bbox(&pts);
            if zbb.width() > 0 && zbb.height() > 0 {
                const TOL: i64 = 10_000;
                let strictly_smaller = zbb.min_x > board_bb.min_x + TOL
                    || zbb.min_y > board_bb.min_y + TOL
                    || zbb.max_x < board_bb.max_x - TOL
                    || zbb.max_y < board_bb.max_y - TOL;
                if strictly_smaller {
                    zone_bounds = Some(zbb);
                }
                zone_polygon = pts;
            }
        }
    }

    let clearance_nm = if let Some(c) = find_child(sub, "connect_pads")
        .and_then(|cp| find_child(cp, "clearance"))
        .and_then(|c| c.get(1))
    {
        let v = parse_mm(c, "zone clearance")?;
        if v < 0 {
            return Err(CoreError::fmt(format_args!(
                "kicad_pcb: negative zone clearance ({} nm)",
                v
            )));
        }
        v
    } else {
        BoardState::DEFAULT_POUR_CLEARANCE_NM.max(rules.min_clearance_nm)
    };
    let connect_mode = find_child(sub, "connect_pads")
        .and_then(|cp| cp.get(1))
        .and_then(|e| e.as_atom());
    let thermal = !matches!(connect_mode, Some("yes") | Some("no"));
    let spoke_w = if let Some(w) = find_child(sub, "fill")
        .and_then(|f| find_child(f, "thermal_bridge_width"))
        .and_then(|w| w.get(1))
    {
        let v = parse_mm(w, "thermal_bridge_width")?;
        if v < 0 {
            return Err(CoreError::fmt(format_args!(
                "kicad_pcb: negative zone thermal_bridge_width ({} nm)",
                v
            )));
        }
        v
    } else {
        BoardState::DEFAULT_SPOKE_WIDTH_NM
    };

    // Group `(filled_polygon ...)` contours by copper layer
    let default_layer = zone_layers[0];
    let mut polys_by_layer: [Vec<Vec<Pt>>; 8] = Default::default();
    for item in &sub[1..] {
        let Some(node) = item.as_list() else {
            continue;
        };
        if node.first().and_then(|e| e.as_atom()) != Some("filled_polygon") {
            continue;
        }
        let fp_layer = find_child(node, "layer")
            .and_then(|v| v.get(1))
            .and_then(|e| e.as_atom())
            .and_then(parse_copper_layer)
            .unwrap_or(default_layer);
        if !zone_layers.contains(&fp_layer) {
            continue;
        }
        if let Some(pts_node) = find_child(node, "pts") {
            let pts_mm = parse_pts_mm_req(pts_node)?;
            let mut poly = Vec::with_capacity(pts_mm.len());
            for (x, y) in pts_mm {
                let p = to_pt(x, y)?;
                if poly.last() != Some(&p) {
                    poly.push(p);
                }
            }
            if poly.len() >= 2 && poly.first() == poly.last() {
                poly.pop();
            }
            if poly.len() >= 3 && polygon_area_2x(&poly) != 0 {
                polys_by_layer[fp_layer.idx()].push(poly);
            }
        }
    }

    for layer in zone_layers {
        if !plane_intents.iter().any(|p| {
            p.layer == layer
                && p.net == net_name
                && p.bounds == zone_bounds
                && p.polygon == zone_polygon
        }) {
            plane_intents.push(PlaneIntent {
                net: net_name.clone(),
                layer,
                clearance_nm,
                thermal,
                spoke_width_nm: spoke_w,
                bounds: zone_bounds,
                polygon: zone_polygon.clone(),
            });
        }
        let raw_polys = std::mem::take(&mut polys_by_layer[layer.idx()]);
        let shapes = reconstruct_pour_shapes(raw_polys);
        if shapes.is_empty() {
            *any_unfilled_zone = true;
        } else {
            pours.push(CopperPour {
                net: net_name.clone(),
                layer,
                clearance_nm,
                shapes,
                spokes: Vec::new(),
            });
        }
    }
    Ok(())
}

fn rect_contains_rect(outer: &RectNm, inner: &RectNm) -> bool {
    outer.min_x <= inner.min_x
        && outer.max_x >= inner.max_x
        && outer.min_y <= inner.min_y
        && outer.max_y >= inner.max_y
}

fn point_in_or_on_ccw_tri(p: Pt, a: Pt, b: Pt, c: Pt) -> bool {
    cross128(b.x - a.x, b.y - a.y, p.x - a.x, p.y - a.y) >= 0
        && cross128(c.x - b.x, c.y - b.y, p.x - b.x, p.y - b.y) >= 0
        && cross128(a.x - c.x, a.y - c.y, p.x - c.x, p.y - c.y) >= 0
}

/// Find the exact 3x-scaled barycenter `(a + b + c)` of a valid non-degenerate ear triangle
/// of `poly`, guaranteed strictly interior to `poly` with zero integer truncation.
fn ear_barycenter_3x(poly: &[Pt]) -> Option<(i128, i128)> {
    if poly.len() < 3 {
        return None;
    }
    let mut ccw: Vec<Pt> = poly.to_vec();
    if polygon_area_2x(&ccw) < 0 {
        ccw.reverse();
    }
    // Strip consecutive collinear vertices so every convex corner has strict cross > 0
    loop {
        let m = ccw.len();
        if m < 3 {
            return None;
        }
        let mut stripped = Vec::with_capacity(m);
        for i in 0..m {
            let a = ccw[(i + m - 1) % m];
            let b = ccw[i];
            let c = ccw[(i + 1) % m];
            if cross128(b.x - a.x, b.y - a.y, c.x - a.x, c.y - a.y) != 0 {
                stripped.push(b);
            }
        }
        if stripped.len() == m {
            break;
        }
        ccw = stripped;
    }
    let m = ccw.len();
    for k in 0..m {
        let prev = (k + m - 1) % m;
        let next = (k + 1) % m;
        let a = ccw[prev];
        let b = ccw[k];
        let c = ccw[next];
        if cross128(b.x - a.x, b.y - a.y, c.x - a.x, c.y - a.y) <= 0 {
            continue;
        }
        let has_inside_vertex = (0..m).any(|idx| {
            if idx == prev || idx == k || idx == next {
                return false;
            }
            let v = ccw[idx];
            v != a && v != b && v != c && point_in_or_on_ccw_tri(v, a, b, c)
        });
        if !has_inside_vertex {
            return Some((
                a.x as i128 + b.x as i128 + c.x as i128,
                a.y as i128 + b.y as i128 + c.y as i128,
            ));
        }
    }
    None
}

/// Exact strict boundary-exclusive point-in-polygon check in 3x-scaled `i128` coordinates.
fn point_strictly_in_polygon_scaled3(px3: i128, py3: i128, poly: &[Pt]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    for i in 0..n {
        let ax = (poly[i].x as i128) * 3;
        let ay = (poly[i].y as i128) * 3;
        let bx = (poly[(i + 1) % n].x as i128) * 3;
        let by = (poly[(i + 1) % n].y as i128) * 3;
        let cross = (bx - ax) * (py3 - ay) - (by - ay) * (px3 - ax);
        if cross == 0
            && px3 >= ax.min(bx)
            && px3 <= ax.max(bx)
            && py3 >= ay.min(by)
            && py3 <= ay.max(by)
        {
            return false;
        }
        if (ay > py3) != (by > py3) {
            let dy = by - ay;
            let lhs = (px3 - ax) * dy;
            let rhs = (py3 - ay) * (bx - ax);
            let crosses = if dy > 0 { lhs < rhs } else { lhs > rhs };
            if crosses {
                inside = !inside;
            }
        }
    }
    inside
}

/// Reconstruct `PourShape { outer, holes }` hierarchy from unordered KiCad `(filled_polygon ...)`
/// contours by descending-area containment nesting (even depth = CCW outer, odd depth = CW hole).
fn reconstruct_pour_shapes(raw_polys: Vec<Vec<Pt>>) -> Vec<PourShape> {
    if raw_polys.is_empty() {
        return Vec::new();
    }
    let mut entries: Vec<(i128, RectNm, Vec<Pt>)> = raw_polys
        .into_iter()
        .filter_map(|poly| {
            let area = polygon_area_2x(&poly).abs();
            if area == 0 || poly.len() < 3 {
                return None;
            }
            let bb = polygon_bbox(&poly);
            Some((area, bb, poly))
        })
        .collect();
    tracera_core::compact_sort_by(&mut entries, |a, b| {
        b.0.cmp(&a.0).then_with(|| {
            (a.1.min_x, a.1.min_y, a.1.max_x, a.1.max_y)
                .cmp(&(b.1.min_x, b.1.min_y, b.1.max_x, b.1.max_y))
        })
    });

    let n = entries.len();
    let mut parent: Vec<Option<usize>> = vec![None; n];
    let mut depth: Vec<usize> = vec![0; n];
    for i in 0..n {
        let (area_i, bb_i, ref poly_i) = entries[i];
        let probe3 = ear_barycenter_3x(poly_i);
        let mut enclosing = None;
        if let Some((px3, py3)) = probe3 {
            for (j, (area_j, bb_j, poly_j)) in entries[..i].iter().enumerate() {
                if *area_j > area_i
                    && rect_contains_rect(bb_j, &bb_i)
                    && point_strictly_in_polygon_scaled3(px3, py3, poly_j)
                    && poly_i.iter().all(|&v| point_in_polygon(v, poly_j))
                {
                    enclosing = Some(j);
                }
            }
        }
        parent[i] = enclosing;
        if let Some(p) = enclosing {
            depth[i] = depth[p] + 1;
        }
    }

    let mut shapes: Vec<PourShape> = Vec::new();
    let mut shape_idx: Vec<Option<usize>> = vec![None; n];
    for (i, (_, _, mut poly)) in entries.into_iter().enumerate() {
        if depth[i].is_multiple_of(2) {
            if polygon_area_2x(&poly) < 0 {
                poly.reverse();
            }
            let idx = shapes.len();
            shapes.push(PourShape {
                outer: poly,
                holes: Vec::new(),
            });
            shape_idx[i] = Some(idx);
        } else if let Some(p) = parent[i] {
            if let Some(sidx) = shape_idx[p] {
                if polygon_area_2x(&poly) > 0 {
                    poly.reverse();
                }
                shapes[sidx].holes.push(poly);
            }
        }
    }
    shapes
}

/// Compute exact copper bounding box (width, height, center offset in pad-local Y-up coords)
/// for a KiCad `(pad "..." smd custom ... (primitives ...))` pad across anchor + all primitives.
fn compute_custom_pad_bbox(
    pad_node: &[SExpr],
    anchor_w: i64,
    anchor_h: i64,
) -> Result<Option<(i64, i64, Pt)>, CoreError> {
    let mut acc: Option<RectNm> = if anchor_w > 0 && anchor_h > 0 {
        Some(RectNm::from_center_size(Pt::new(0, 0), anchor_w, anchor_h))
    } else {
        None
    };
    let mut union_rect = |r: RectNm| {
        acc = Some(match acc {
            Some(cur) => cur.union(&r),
            None => r,
        });
    };

    if let Some(prims) = find_child(pad_node, "primitives") {
        for item in &prims[1..] {
            let Some(pnode) = item.as_list() else {
                continue;
            };
            let Some(tag) = pnode.first().and_then(|e| e.as_atom()) else {
                continue;
            };
            let half_w = parse_prim_stroke_w(pnode) / 2;
            match tag {
                "gr_poly" => {
                    if let Some(pts_node) = find_child(pnode, "pts") {
                        let pts_mm = parse_pts_mm(pts_node);
                        let mut pts = Vec::with_capacity(pts_mm.len());
                        for (x, y) in pts_mm {
                            pts.push(Pt::new(mm_to_nm(x)?, -mm_to_nm(y)?));
                        }
                        if let Some(bb) = pts_bbox(&pts) {
                            union_rect(bb.expand(half_w));
                        }
                    }
                }
                "gr_line" => {
                    if let (Some((x1, y1)), Some((x2, y2))) = (
                        parse_xy_child(pnode, "start"),
                        parse_xy_child(pnode, "end"),
                    ) {
                        let p1 = Pt::new(mm_to_nm(x1)?, -mm_to_nm(y1)?);
                        let p2 = Pt::new(mm_to_nm(x2)?, -mm_to_nm(y2)?);
                        let bb = RectNm::new(
                            p1.x.min(p2.x),
                            p1.y.min(p2.y),
                            p1.x.max(p2.x),
                            p1.y.max(p2.y),
                        );
                        union_rect(bb.expand(half_w));
                    }
                }
                "gr_rect" => {
                    if let (Some((x1, y1)), Some((x2, y2))) = (
                        parse_xy_child(pnode, "start"),
                        parse_xy_child(pnode, "end"),
                    ) {
                        let p1 = Pt::new(mm_to_nm(x1)?, -mm_to_nm(y1)?);
                        let p2 = Pt::new(mm_to_nm(x2)?, -mm_to_nm(y2)?);
                        let bb = RectNm::new(
                            p1.x.min(p2.x),
                            p1.y.min(p2.y),
                            p1.x.max(p2.x),
                            p1.y.max(p2.y),
                        );
                        union_rect(bb.expand(half_w));
                    }
                }
                "gr_circle" => {
                    if let (Some((cx, cy)), Some((ex, ey))) = (
                        parse_xy_child(pnode, "center"),
                        parse_xy_child(pnode, "end"),
                    ) {
                        let c = Pt::new(mm_to_nm(cx)?, -mm_to_nm(cy)?);
                        let e = Pt::new(mm_to_nm(ex)?, -mm_to_nm(ey)?);
                        let r = isqrt128(dist_sq128(c, e)) + half_w;
                        union_rect(RectNm::new(c.x - r, c.y - r, c.x + r, c.y + r));
                    }
                }
                "gr_arc" => {
                    if let (Some(s), Some(m), Some(e)) = (
                        parse_xy_child(pnode, "start"),
                        parse_xy_child(pnode, "mid"),
                        parse_xy_child(pnode, "end"),
                    ) {
                        let pts_mm = linearize_arc_3pt(s, m, e, 8);
                        let mut pts = Vec::with_capacity(pts_mm.len());
                        for (x, y) in pts_mm {
                            pts.push(Pt::new(mm_to_nm(x)?, -mm_to_nm(y)?));
                        }
                        if let Some(bb) = pts_bbox(&pts) {
                            union_rect(bb.expand(half_w));
                        }
                    }
                }
                _ => {}
            }
        }
    }

    Ok(acc.and_then(|bb| {
        let w = bb.width();
        let h = bb.height();
        if w > 0 && h > 0 {
            Some((w, h, bb.center()))
        } else {
            None
        }
    }))
}

fn parse_prim_stroke_w(node: &[SExpr]) -> i64 {
    find_child(node, "stroke")
        .and_then(|st| find_child(st, "width"))
        .and_then(|w| w.get(1))
        .and_then(|e| parse_mm(e, "prim stroke width").ok())
        .or_else(|| {
            find_child(node, "width")
                .and_then(|w| w.get(1))
                .and_then(|e| parse_mm(e, "prim width").ok())
        })
        .unwrap_or(0)
        .max(0)
}

/// Detect whether a keepout polygon (e.g., an exported 16/24/32-gon screw-head keepout)
/// represents a circle, avoiding a square-bbox overestimate at the 4 corners.
fn detect_circle_keepout(pts: &[Pt], bb: RectNm) -> Option<KeepoutShape> {
    if pts.len() < 8 {
        return None;
    }
    let w = bb.width();
    let h = bb.height();
    let max_d = w.max(h);
    if max_d <= 0 || (w - h).abs() > (max_d / 20).max(50_000) {
        return None;
    }
    let cx = (bb.min_x + bb.max_x) / 2;
    let cy = (bb.min_y + bb.max_y) / 2;
    let r = (w + h) / 4;
    let tol = (r / 20).max(50_000);
    for &p in pts {
        let dx = (p.x - cx) as f64;
        let dy = (p.y - cy) as f64;
        let d = (dx * dx + dy * dy).sqrt().round() as i64;
        if (d - r).abs() > tol {
            return None;
        }
    }
    Some(KeepoutShape::Circle {
        center: Pt::new(cx, cy),
        radius_nm: r,
    })
}

fn parse_copper_layer(s: &str) -> Option<Layer> {
    match s {
        "F.Cu" => Some(Layer::Top),
        "In1.Cu" => Some(Layer::In1),
        "In2.Cu" => Some(Layer::In2),
        "In3.Cu" => Some(Layer::In3),
        "In4.Cu" => Some(Layer::In4),
        "In5.Cu" => Some(Layer::In5),
        "In6.Cu" => Some(Layer::In6),
        "B.Cu" => Some(Layer::Bottom),
        _ => None,
    }
}

fn min_layers_for_layer(l: Layer) -> u8 {
    match l {
        Layer::Top | Layer::Bottom => 2,
        Layer::In1 | Layer::In2 => 4,
        Layer::In3 | Layer::In4 => 6,
        Layer::In5 | Layer::In6 => 8,
    }
}

fn min_layers_for_keepout(kl: KeepoutLayers) -> u8 {
    match kl {
        KeepoutLayers::Top | KeepoutLayers::Bottom | KeepoutLayers::Both => 2,
        KeepoutLayers::In1 | KeepoutLayers::In2 => 4,
        KeepoutLayers::In3 | KeepoutLayers::In4 => 6,
        KeepoutLayers::In5 | KeepoutLayers::In6 => 8,
        KeepoutLayers::Mask(m) => {
            if (m & 0b1100_0000) != 0 {
                8
            } else if (m & 0b0011_0000) != 0 {
                6
            } else if (m & 0b0000_1100) != 0 {
                4
            } else {
                2
            }
        }
    }
}

fn default_rules_for_layers(layer_count: u8) -> DesignRules {
    match layer_count {
        8.. => DesignRules::jlcpcb_8l(),
        6..=7 => DesignRules::jlcpcb_6l(),
        4..=5 => DesignRules::jlcpcb_4l(),
        _ => DesignRules::jlcpcb_2l(),
    }
}

fn infer_stackup_for_layers(layer_count: u8, prepreg_nm: Option<i64>) -> StackupKind {
    match layer_count {
        8.. => StackupKind::Jlc08161h3313,
        6..=7 => {
            if prepreg_nm.is_some_and(|nm| nm >= 108_000) {
                StackupKind::Jlc06161h2116
            } else {
                StackupKind::Jlc06161h3313
            }
        }
        4..=5 => {
            if prepreg_nm.is_some_and(|nm| nm > 0 && nm < 150_000) {
                StackupKind::Jlc04161h3313
            } else {
                StackupKind::Jlc04161h7628
            }
        }
        _ => StackupKind::Standard2L,
    }
}

/// Unified KiCad 6–9 and KiCad 10.0 `(net ...)` resolver:
/// - `(net <int> "<str>")` (KiCad 6–9 pad): returns `<str>`, falling back to `net_id_to_name[<int>]`.
/// - `(net <int>)` (KiCad 6–9 segment/arc/via/zone): looks up `<int>` in `net_id_to_name`.
/// - `(net "<str>")` (KiCad 10.0 pad/segment/arc/via/zone — 1 non-integer string arg): returns `<str>`.
fn resolve_kicad_net(node: &SExpr, net_id_to_name: &[(i64, String)]) -> String {
    let lookup = |id: i64| -> Option<&str> {
        net_id_to_name
            .binary_search_by_key(&id, |e| e.0)
            .ok()
            .map(|i| net_id_to_name[i].1.as_str())
    };
    let Some(n) = node.as_list() else {
        return String::new();
    };
    if n.first().and_then(|e| e.as_atom()) != Some("net") {
        return String::new();
    }
    if let Some(name) = n.get(2).and_then(|e| e.as_atom()) {
        if !name.is_empty() {
            return name.to_string();
        }
        if let Some(id_s) = n.get(1).and_then(|e| e.as_atom()) {
            if let Ok(id) = id_s.parse::<i64>() {
                if let Some(mapped) = lookup(id) {
                    return mapped.to_string();
                }
            }
        }
        return String::new();
    }
    if let Some(arg) = n.get(1).and_then(|e| e.as_atom()) {
        if let Ok(id) = arg.parse::<i64>() {
            return lookup(id).unwrap_or("").to_string();
        }
        if !arg.is_empty() {
            return arg.to_string();
        }
    }
    String::new()
}

fn resolve_net_child(list: &[SExpr], net_id_map: &[(i64, String)]) -> String {
    for item in list.iter().skip(1) {
        if item
            .as_list()
            .and_then(|sub| sub.first())
            .and_then(|e| e.as_atom())
            == Some("net")
        {
            return resolve_kicad_net(item, net_id_map);
        }
    }
    String::new()
}

fn parse_xy_req(list: &[SExpr], tag: &str) -> Result<Option<(f64, f64)>, CoreError> {
    let Some(c) = find_child(list, tag) else {
        return Ok(None);
    };
    if c.len() < 3 {
        return Err(CoreError::fmt(format_args!("kicad_pcb: ({}) requires x and y", tag)));
    }
    Ok(Some((parse_f64(&c[1], tag)?, parse_f64(&c[2], tag)?)))
}

fn parse_at_xyr_req(list: &[SExpr], tag: &str) -> Result<Option<(f64, f64, i32)>, CoreError> {
    let Some(c) = find_child(list, tag) else {
        return Ok(None);
    };
    if c.len() < 3 {
        return Err(CoreError::fmt(format_args!("kicad_pcb: ({}) requires x and y", tag)));
    }
    let x = parse_f64(&c[1], tag)?;
    let y = parse_f64(&c[2], tag)?;
    let rot = if let Some(re) = c.get(3) {
        if let Some(atom) = re.as_atom() {
            if atom != "unlocked" && atom != "locked" {
                deg_to_mdeg(parse_f64(re, "rot")?)?
            } else {
                0
            }
        } else {
            0
        }
    } else {
        0
    };
    Ok(Some((x, y, rot)))
}

fn parse_pts_mm_req(pts_node: &[SExpr]) -> Result<Vec<(f64, f64)>, CoreError> {
    let mut out = Vec::new();
    for item in &pts_node[1..] {
        let Some(sub) = item.as_list() else {
            continue;
        };
        if sub.first().and_then(|e| e.as_atom()) == Some("xy") {
            if sub.len() < 3 {
                return Err(CoreError::from_str("kicad_pcb: (xy) requires x and y"));
            }
            out.push((parse_f64(&sub[1], "xy.x")?, parse_f64(&sub[2], "xy.y")?));
        }
    }
    Ok(out)
}

fn parse_pos_mm_opt(
    list: &[SExpr],
    tag: &str,
    ctx: &str,
    default_nm: i64,
) -> Result<i64, CoreError> {
    let Some(c) = find_child(list, tag) else {
        return Ok(default_nm);
    };
    let expr = c
        .get(1)
        .ok_or_else(|| CoreError::fmt(format_args!("kicad_pcb: missing value for {}", ctx)))?;
    let nm = parse_mm(expr, ctx)?;
    if nm <= 0 {
        return Err(CoreError::fmt(format_args!(
            "kicad_pcb: non-positive {} ({}mm)",
            ctx,
            fmt_nm_mm(nm, 3)
        )));
    }
    Ok(nm)
}

fn parse_xy_child(list: &[SExpr], tag: &str) -> Option<(f64, f64)> {
    let c = find_child(list, tag)?;
    if c.len() < 3 {
        return None;
    }
    Some((parse_f64(&c[1], tag).ok()?, parse_f64(&c[2], tag).ok()?))
}

fn parse_xyz_child(list: &[SExpr]) -> Option<(f64, f64, f64)> {
    let c = find_child(list, "xyz")?;
    if c.len() < 4 {
        return None;
    }
    Some((
        parse_f64(&c[1], "xyz.x").ok()?,
        parse_f64(&c[2], "xyz.y").ok()?,
        parse_f64(&c[3], "xyz.z").ok()?,
    ))
}

fn parse_at_xyr(list: &[SExpr], tag: &str) -> Option<(f64, f64, i32)> {
    let c = find_child(list, tag)?;
    if c.len() < 3 {
        return None;
    }
    let x = parse_f64(&c[1], tag).ok()?;
    let y = parse_f64(&c[2], tag).ok()?;
    let rot = c
        .get(3)
        .and_then(|e| parse_f64(e, "rot").ok())
        .and_then(|d| deg_to_mdeg(d).ok())
        .unwrap_or(0);
    Some((x, y, rot))
}

fn parse_pts_mm(pts_node: &[SExpr]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for item in &pts_node[1..] {
        let Some(sub) = item.as_list() else {
            continue;
        };
        if sub.first().and_then(|e| e.as_atom()) == Some("xy") && sub.len() >= 3 {
            if let (Ok(x), Ok(y)) = (parse_f64(&sub[1], "xy.x"), parse_f64(&sub[2], "xy.y")) {
                out.push((x, y));
            }
        }
    }
    out
}

fn parse_stroke_w(node: &[SExpr]) -> i64 {
    find_child(node, "stroke")
        .and_then(|st| find_child(st, "width"))
        .and_then(|w| w.get(1))
        .and_then(|e| parse_mm(e, "stroke width").ok())
        .or_else(|| {
            find_child(node, "width")
                .and_then(|w| w.get(1))
                .and_then(|e| parse_mm(e, "width").ok())
        })
        .unwrap_or(SILK_W)
}

fn parse_text_effects(node: &[SExpr]) -> (i64, i64) {
    let mut sz = 1_000_000i64;
    let mut stroke = SILK_W;
    if let Some(eff) = find_child(node, "effects") {
        if let Some(font) = find_child(eff, "font") {
            if let Some(s) = find_child(font, "size").and_then(|v| v.get(1)) {
                if let Ok(nm) = parse_mm(s, "font size") {
                    if nm > 0 {
                        sz = nm;
                    }
                }
            }
            if let Some(t) = find_child(font, "thickness").and_then(|v| v.get(1)) {
                if let Ok(nm) = parse_mm(t, "font thickness") {
                    if nm > 0 {
                        stroke = nm;
                    }
                }
            }
        }
    }
    (sz, stroke)
}

fn is_text_hidden(node: &[SExpr]) -> bool {
    if let Some(h) = find_child(node, "hide") {
        return h.get(1).and_then(|e| e.as_atom()) != Some("no");
    }
    if let Some(eff) = find_child(node, "effects") {
        if let Some(h) = find_child(eff, "hide") {
            return h.get(1).and_then(|e| e.as_atom()) != Some("no");
        }
        if eff.iter().any(|e| e.as_atom() == Some("hide")) {
            return true;
        }
    }
    node.iter().any(|e| e.as_atom() == Some("hide"))
}

fn push_rect_segs(segs: &mut Vec<(Pt, Pt)>, r: RectNm) {
    let c = [
        Pt::new(r.min_x, r.min_y),
        Pt::new(r.max_x, r.min_y),
        Pt::new(r.max_x, r.max_y),
        Pt::new(r.min_x, r.max_y),
    ];
    for i in 0..4 {
        segs.push((c[i], c[(i + 1) % 4]));
    }
}

/// Rectilinear but non-rectangular courtyard outlines (e.g. the ESP32-S3-WROOM-1 "T" whose
/// antenna keep-out wings are 48 mm wide vs a 19.5 mm module) must not collapse to their bbox,
/// which would swallow every neighbour beside the module. The segments must stitch into closed
/// loops (several overlapping rects are unioned; any open / stray line -> `None`, bbox fallback).
/// Returns the maximal inscribed rectangle around `core` (pads ∪ fab body, + half the IPC margin
/// so stepped SOT/SOIC courtyards keep their body tabs via the bbox fallback) plus the remaining
/// outline pieces (merged per band), kept as `Component::courtyard_extra` so no area is lost.
#[inline(never)]
fn core_courtyard(segs: &[(Pt, Pt)], core: RectNm) -> Option<(RectNm, Vec<RectNm>)> {
    let core = core.expand(CRTYD_MARGIN / 2);
    let segs: Vec<(Pt, Pt)> = segs.iter().copied().filter(|(a, b)| a != b).collect();
    if segs.is_empty() || segs.len() > 256 || segs.iter().any(|&(a, b)| a.x != b.x && a.y != b.y) {
        return None;
    }
    // Stitch into closed loops (walk shared endpoints); a dangling end means a stray line.
    let mut used = vec![false; segs.len()];
    let mut loops: Vec<Vec<usize>> = Vec::new();
    for s0 in 0..segs.len() {
        if used[s0] {
            continue;
        }
        used[s0] = true;
        let (start, mut end) = segs[s0];
        let mut lp = vec![s0];
        while end != start {
            let k = (0..segs.len()).find(|&k| !used[k] && (segs[k].0 == end || segs[k].1 == end))?;
            used[k] = true;
            end = if segs[k].0 == end { segs[k].1 } else { segs[k].0 };
            lp.push(k);
        }
        loops.push(lp);
    }
    let bb = pts_bbox(&segs.iter().flat_map(|&(a, b)| [a, b]).collect::<Vec<_>>())?;
    let on_bb = |&(a, b): &(Pt, Pt)| {
        (a.x == b.x && (a.x == bb.min_x || a.x == bb.max_x))
            || (a.y == b.y && (a.y == bb.min_y || a.y == bb.max_y))
    };
    if segs.iter().all(on_bb) {
        return None;
    }
    let cx = (core.min_x + core.max_x) / 2;
    let mut ys: Vec<i64> = segs.iter().flat_map(|&(a, b)| [a.y, b.y]).collect();
    tracera_core::compact_sort(&mut ys);
    ys.dedup();
    // Union over loops of each loop's even-odd x-intervals inside band `i`.
    let spans = |i: usize| -> Vec<[i64; 2]> {
        let m2 = ys[i] + ys[i + 1];
        let mut iv: Vec<[i64; 2]> = Vec::new();
        for lp in &loops {
            let mut xs: Vec<i64> = lp
                .iter()
                .map(|&k| segs[k])
                .filter(|&(a, b)| a.x == b.x && 2 * a.y.min(b.y) < m2 && m2 < 2 * a.y.max(b.y))
                .map(|(a, _)| a.x)
                .collect();
            tracera_core::compact_sort(&mut xs);
            iv.extend(xs.chunks(2).filter(|c| c.len() == 2 && c[0] < c[1]).map(|c| [c[0], c[1]]));
        }
        tracera_core::compact_sort(&mut iv);
        let mut out: Vec<[i64; 2]> = Vec::new();
        for [a, b] in iv {
            match out.last_mut() {
                Some(l) if a <= l[1] => l[1] = l[1].max(b),
                _ => out.push([a, b]),
            }
        }
        out
    };
    // The interval containing `cx`.
    let span = |i: usize| spans(i).into_iter().find(|c| c[0] <= cx && cx <= c[1]).map(|c| (c[0], c[1]));
    let nb = ys.len().checked_sub(1)?;
    let hit: Vec<usize> = (0..nb).filter(|&i| ys[i + 1] > core.min_y && ys[i] < core.max_y).collect();
    let (mut lo, mut hi) = (*hit.first()?, *hit.last()?);
    let (mut x0, mut x1) = (i64::MIN, i64::MAX);
    for i in lo..=hi {
        let (a, b) = span(i)?;
        x0 = x0.max(a);
        x1 = x1.min(b);
    }
    let fits = |i: usize| span(i).is_some_and(|(a, b)| a <= x0 && x1 <= b);
    while lo > 0 && fits(lo - 1) {
        lo -= 1;
    }
    while hi + 1 < nb && fits(hi + 1) {
        hi += 1;
    }
    let r = RectNm::new(x0, ys[lo], x1, ys[hi + 1]);
    if !(r.min_x <= core.min_x && r.max_x >= core.max_x && r.min_y <= core.min_y && r.max_y >= core.max_y) {
        return None;
    }
    let mut rest: Vec<RectNm> = Vec::new();
    for i in 0..nb {
        for [a, b] in spans(i) {
            let pieces = if (lo..=hi).contains(&i) { [[a, b.min(x0)], [a.max(x1), b]] } else { [[a, b], [0, 0]] };
            for [p, q] in pieces {
                if p >= q {
                    continue;
                }
                match rest.iter_mut().find(|k| k.min_x == p && k.max_x == q && k.max_y == ys[i]) {
                    Some(k) => k.max_y = ys[i + 1],
                    None => rest.push(RectNm::new(p, ys[i], q, ys[i + 1])),
                }
            }
        }
    }
    Some((r, rest))
}

fn pts_bbox(pts: &[Pt]) -> Option<RectNm> {
    let first = *pts.first()?;
    let mut r = RectNm::new(first.x, first.y, first.x, first.y);
    for &p in &pts[1..] {
        r.min_x = r.min_x.min(p.x);
        r.min_y = r.min_y.min(p.y);
        r.max_x = r.max_x.max(p.x);
        r.max_y = r.max_y.max(p.y);
    }
    Some(r)
}

/// Linearize a 3-point KiCad circular arc (`start`, `mid`, `end`) into adaptive chords
/// bounded by `max_sagitta <= 0.01 mm` (clamped `8..=512`), including full-circle arcs where
/// `start == end` and `mid != start`.
fn linearize_arc_3pt(
    s: (f64, f64),
    m: (f64, f64),
    e: (f64, f64),
    min_steps: usize,
) -> Vec<(f64, f64)> {
    const MAX_SAGITTA_MM: f64 = 0.01;
    const MIN_STEPS: usize = 8;
    const MAX_STEPS: usize = 512;

    let adaptive_steps = |r: f64, sweep_abs: f64| -> usize {
        let base = min_steps.max(MIN_STEPS);
        if !r.is_finite() || r <= MAX_SAGITTA_MM {
            return base.min(MAX_STEPS);
        }
        let cos_half = (1.0 - MAX_SAGITTA_MM / r).clamp(-1.0, 1.0);
        let max_theta = 2.0 * cos_half.acos();
        if !max_theta.is_finite() || max_theta <= 1e-6 {
            return MAX_STEPS;
        }
        let req = (sweep_abs / max_theta).ceil() as usize;
        req.clamp(base, MAX_STEPS)
    };

    let (x1, y1) = s;
    let (x2, y2) = m;
    let (x3, y3) = e;

    // Full-circle arc: start == end with distinct mid point (diameter = |mid - start|).
    let dist_se = (x3 - x1).hypot(y3 - y1);
    let dist_sm = (x2 - x1).hypot(y2 - y1);
    if dist_se <= 1e-6 && dist_sm > 1e-6 {
        let ux = 0.5 * (x1 + x2);
        let uy = 0.5 * (y1 + y2);
        let r = 0.5 * dist_sm;
        if !r.is_finite() || r > 10_000.0 {
            return vec![s, m, e];
        }
        let a1 = (y1 - uy).atan2(x1 - ux);
        let n = adaptive_steps(r, std::f64::consts::TAU);
        let mut out = Vec::with_capacity(n + 1);
        out.push(s);
        for k in 1..n {
            let ang = a1 + std::f64::consts::TAU * (k as f64 / n as f64);
            out.push((ux + r * ang.cos(), uy + r * ang.sin()));
        }
        out.push(s);
        return out;
    }

    let d = 2.0 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2));
    if d.abs() < 1e-9 {
        return vec![s, m, e];
    }
    let ux = ((x1 * x1 + y1 * y1) * (y2 - y3)
        + (x2 * x2 + y2 * y2) * (y3 - y1)
        + (x3 * x3 + y3 * y3) * (y1 - y2))
        / d;
    let uy = ((x1 * x1 + y1 * y1) * (x3 - x2)
        + (x2 * x2 + y2 * y2) * (x1 - x3)
        + (x3 * x3 + y3 * y3) * (x2 - x1))
        / d;
    let r = (x1 - ux).hypot(y1 - uy);
    if !r.is_finite() || r > 10_000.0 {
        return vec![s, m, e];
    }
    let a1 = (y1 - uy).atan2(x1 - ux);
    let a2 = (y2 - uy).atan2(x2 - ux);
    let a3 = (y3 - uy).atan2(x3 - ux);

    let norm_pos = |a: f64| {
        let mut t = a % std::f64::consts::TAU;
        if t < 0.0 {
            t += std::f64::consts::TAU;
        }
        t
    };
    let d_ccw_12 = norm_pos(a2 - a1);
    let d_ccw_13 = norm_pos(a3 - a1);
    let sweep = if d_ccw_12 <= d_ccw_13 {
        d_ccw_13
    } else {
        d_ccw_13 - std::f64::consts::TAU
    };

    let n = adaptive_steps(r, sweep.abs());
    let mut out = Vec::with_capacity(n + 1);
    out.push(s);
    for k in 1..n {
        let ang = a1 + sweep * (k as f64 / n as f64);
        out.push((ux + r * ang.cos(), uy + r * ang.sin()));
    }
    out.push(e);
    out
}

type PtMm = (f64, f64);

/// Stitch unordered `Edge.Cuts` line segments into closed loops (25 µm endpoint tolerance).
fn stitch_closed_loops(segs: &[(PtMm, PtMm)]) -> Vec<Vec<PtMm>> {
    const TOL: f64 = 0.025; // 25 µm
    let close = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) <= TOL;

    let mut used = vec![false; segs.len()];
    let mut loops = Vec::new();
    for start in 0..segs.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut chain = vec![segs[start].0, segs[start].1];
        loop {
            let cur = *chain.last().unwrap();
            if chain.len() >= 3 && close(cur, chain[0]) {
                chain.pop();
                loops.push(chain);
                break;
            }
            let mut best: Option<(f64, usize, bool)> = None;
            for (i, &(a, b)) in segs.iter().enumerate() {
                if used[i] {
                    continue;
                }
                let da = (a.0 - cur.0).hypot(a.1 - cur.1);
                if da <= TOL && best.is_none_or(|(bd, _, _)| da < bd) {
                    best = Some((da, i, false));
                }
                let db = (b.0 - cur.0).hypot(b.1 - cur.1);
                if db <= TOL && best.is_none_or(|(bd, _, _)| db < bd) {
                    best = Some((db, i, true));
                }
            }
            let Some((_, idx, rev)) = best else {
                break;
            };
            used[idx] = true;
            chain.push(if rev { segs[idx].0 } else { segs[idx].1 });
        }
    }
    loops
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Overlapping closed courtyard rects are unioned (a "+" stays fully covered), while an open /
    /// stray CrtYd line falls back to the plain bbox instead of silently trimming area.
    #[test]
    fn test_core_courtyard_unions_loops_and_rejects_stray_lines() {
        let mm = |v: f64| (v * 1e6) as i64;
        let rect = |x0: f64, y0: f64, x1: f64, y1: f64| RectNm::new(mm(x0), mm(y0), mm(x1), mm(y1));
        let mut segs = Vec::new();
        push_rect_segs(&mut segs, rect(-5.0, -1.0, 5.0, 1.0));
        push_rect_segs(&mut segs, rect(-1.0, -5.0, 1.0, 5.0));
        let (main, extra) = core_courtyard(&segs, rect(-0.5, -0.5, 0.5, 0.5)).unwrap();
        let covered = |x: f64, y: f64| {
            let p = Pt::new(mm(x), mm(y));
            std::iter::once(&main).chain(extra.iter()).any(|r| r.contains_pt(p))
        };
        for (x, y) in [(4.5, 0.0), (-4.5, 0.0), (0.0, 4.5), (0.0, -4.5), (0.0, 0.0), (0.9, 0.9)] {
            assert!(covered(x, y), "({x}, {y}) lost: {main:?} {extra:?}");
        }
        assert!(!covered(3.0, 3.0));

        let mut segs = Vec::new();
        push_rect_segs(&mut segs, rect(-5.0, -3.0, 5.0, 3.0));
        segs.push((Pt::new(mm(3.0), mm(-3.0)), Pt::new(mm(3.0), mm(3.0))));
        assert_eq!(core_courtyard(&segs, rect(-0.5, -0.5, 0.5, 0.5)), None);
    }

    /// Stepped KiCad SOT-23-5 courtyard (pad band ±1.5 + body tabs ±1.7): the body tabs are real
    /// courtyard, so the inscribed-rect path must not trim them (review regression).
    #[test]
    fn test_stepped_sot23_courtyard_keeps_body_tabs() {
        let mut crtyd = String::new();
        let pts = [
            (-1.13, -1.7), (1.13, -1.7), (1.13, -1.5), (2.05, -1.5), (2.05, 1.5), (1.13, 1.5),
            (1.13, 1.7), (-1.13, 1.7), (-1.13, 1.5), (-2.05, 1.5), (-2.05, -1.5), (-1.13, -1.5),
        ];
        for i in 0..pts.len() {
            let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
            crtyd.push_str(&format!(
                "(fp_line (start {} {}) (end {} {}) (stroke (width 0.05) (type solid)) (layer \"F.CrtYd\"))\n",
                a.0, a.1, b.0, b.1
            ));
        }
        let mut pads = String::new();
        for (i, (x, y)) in [(-1.1375, -0.95), (-1.1375, 0.0), (-1.1375, 0.95), (1.1375, 0.95), (1.1375, -0.95)]
            .iter()
            .enumerate()
        {
            pads.push_str(&format!(
                "(pad \"{}\" smd roundrect (at {} {}) (size 1.325 0.6) (roundrect_rratio 0.25) (layers \"F.Cu\" \"F.Paste\" \"F.Mask\"))\n",
                i + 1, x, y
            ));
        }
        let pcb = format!(
            r#"(kicad_pcb (version 20240108) (generator "pcbnew")
  (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
  (footprint "Package_TO_SOT_SMD:SOT-23-5" (layer "F.Cu") (at 110 110)
    (property "Reference" "U2" (at 0 -2.4) (layer "F.SilkS"))
    (attr smd)
    (fp_line (start -0.8 -1.45) (end 0.8 -1.45) (stroke (width 0.1) (type solid)) (layer "F.Fab"))
    (fp_line (start 0.8 -1.45) (end 0.8 1.45) (stroke (width 0.1) (type solid)) (layer "F.Fab"))
    (fp_line (start 0.8 1.45) (end -0.8 1.45) (stroke (width 0.1) (type solid)) (layer "F.Fab"))
    (fp_line (start -0.8 1.45) (end -0.8 -1.45) (stroke (width 0.1) (type solid)) (layer "F.Fab"))
{crtyd}{pads}  )
)"#
        );
        let st = parse_kicad_pcb(&pcb, &DesignRules::jlcpcb_2l()).unwrap();
        assert_eq!(st.components["U2"].courtyard, RectNm::new(-2_050_000, -1_700_000, 2_050_000, 1_700_000));
        assert!(st.keepouts.is_empty(), "no leftover keep-outs for a bbox courtyard");
    }

    #[test]
    fn test_parse_external_kicad8_board_arcs_cutout_bottom_and_zones() {
        let kicad = r#"
(kicad_pcb (version 20240108) (generator "pcbnew")
  (general (thickness 1.6))
  (setup (pad_to_mask_clearance 0.05))
  (net 0 "")
  (net 1 "SIG")
  (net 2 "GND")

  ; 20x15 mm board centered at (110, 107.5) with rounded NE corner arc + 3x3 interior cutout
  (gr_line (start 100 100) (end 118 100) (layer "Edge.Cuts"))
  (gr_arc (start 118 100) (mid 119.414 100.586) (end 120 102) (layer "Edge.Cuts"))
  (gr_line (start 120 102) (end 120 115) (layer "Edge.Cuts"))
  (gr_line (start 120 115) (end 100 115) (layer "Edge.Cuts"))
  (gr_line (start 100 115) (end 100 100) (layer "Edge.Cuts"))
  (gr_rect (start 108 106) (end 111 109) (layer "Edge.Cuts"))

  (footprint "Resistor_SMD:R_0603" (layer "F.Cu") (at 105 105 90)
    (property "Reference" "R1" (at 0 -1.5 90) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (property "Value" "10k" (at 0 1.5 90) (layer "F.SilkS") (hide yes))
    (attr smd)
    (pad "1" smd roundrect (at -0.8 0 90) (size 0.8 0.9) (roundrect_rratio 0.25) (layers "F.Cu" "F.Paste" "F.Mask") (net 1 "SIG"))
    (pad "2" smd roundrect (at 0.8 0 90) (size 0.8 0.9) (roundrect_rratio 0.25) (layers "F.Cu" "F.Paste" "F.Mask") (net 2 "GND"))
  )

  ; Bottom-side component using KiCad 6/7 fp_text reference + oval G85 slot
  (footprint "Connector:TestSlot" (layer "B.Cu") (at 115 110 0)
    (fp_text reference "J1" (at 0 -2 0) (layer "B.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (fp_text value "Conn" (at 0 2 0) (layer "B.SilkS") hide)
    (pad "1" thru_hole oval (at 0 0 0) (size 1.4 2.4) (drill oval 0.6 1.6) (layers "*.Cu" "*.Mask") (zone_connect 2) (net 2 "GND"))
    (pad "2" smd rect (at 2.0 0 0) (size 0.8 0.9) (layers "B.Cu" "B.Paste" "B.Mask") (net 1 "SIG"))
  )

  (segment (start 105 105.8) (end 113 105.8) (width 0.25) (layer "F.Cu") (net 1))
  (arc (start 113 105.8) (mid 115 107.8) (end 117 110) (width 0.25) (layer "B.Cu") (net 1))
  (via (at 113 105.8) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))

  (zone (net 2) (net_name "GND") (layer "B.Cu")
    (connect_pads (clearance 0.25))
    (polygon (pts (xy 100.5 100.5) (xy 119.5 100.5) (xy 119.5 114.5) (xy 100.5 114.5)))
    (filled_polygon (layer "B.Cu") (pts (xy 100.5 100.5) (xy 119.5 100.5) (xy 119.5 114.5) (xy 100.5 114.5)))
  )
  (zone (net 0) (net_name "") (layers "F.Cu" "B.Cu")
    (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour not_allowed) (footprints allowed))
    (polygon (pts (xy 101 112) (xy 103 112) (xy 103 114) (xy 101 114)))
  )
)
"#;
        let rules = DesignRules::jlcpcb_2l();
        let st = parse_kicad_pcb(kicad, &rules).unwrap();
        let out = st.outline.as_ref().unwrap();
        assert_eq!(out.width_nm, 20_000_000);
        assert_eq!(out.height_nm, 15_000_000);
        assert_eq!(out.cutouts.len(), 1, "should extract interior Edge.Cuts cutout");
        assert!(out.outer.len() > 8, "rounded corner gr_arc should linearize");

        assert_eq!(st.components.len(), 2);
        let r1 = &st.components["R1"];
        assert_eq!(r1.side, Layer::Top);
        assert_eq!(r1.pos, Pt::new(5_000_000, 10_000_000));
        assert_eq!(r1.rot_mdeg, 90_000);
        // R1 pad 1 is (-0.8, 0) rotated 90 deg CCW -> (0, -0.8) in Y-up => (5.0, 9.2) mm
        assert_eq!(r1.pad_world_pos(&r1.pads[0]), Pt::new(5_000_000, 9_200_000));

        let j1 = &st.components["J1"];
        assert_eq!(j1.side, Layer::Bottom);
        assert_eq!(j1.pos, Pt::new(15_000_000, 5_000_000));
        assert_eq!(j1.pads[0].slot_nm, Some((600_000, 1_600_000)));
        assert!(!j1.pads[0].thermal_relief);
        // J1 pad 2 is at (+2.0, 0) in KiCad -> world (17.0, 5.0) mm!
        assert_eq!(j1.pad_world_pos(&j1.pads[1]), Pt::new(17_000_000, 5_000_000));

        assert_eq!(st.vias.len(), 1);
        assert_eq!(st.tracks.len(), 9); // 1 segment + 8 arc chords
        assert_eq!(st.pours.len(), 1);
        assert!(!st.pours_dirty);
        assert_eq!(st.keepouts.len(), 1);
        assert!(st.keepouts[0].block_copper && st.keepouts[0].block_vias);
    }

    #[test]
    fn test_apply_kicad_pro_rules() {
        // Tighten-only from jlcpcb_4l (0.09 trace, 0.10 clearance, 0.45 via OD, 0.30 edge)
        let mut r = DesignRules::jlcpcb_4l();
        apply_kicad_pro_rules(
            r#"{ "board": { "design_settings": { "rules": { "min_track_width": 0.127, "min_clearance": 0.127, "min_via_diameter": 0.500, "min_copper_edge_clearance": 0.381 } } } }"#,
            &mut r,
        );
        assert_eq!(r.min_trace_nm, 127_000);
        assert_eq!(r.min_clearance_nm, 127_000);
        assert_eq!(r.min_via_od_nm, 500_000);
        assert_eq!(r.min_copper_to_edge_nm, 381_000);

        // Scientific notation support (e.g. 1.5e-1 = 0.15 mm) inside board.design_settings.rules
        apply_kicad_pro_rules(
            r#"{ "board": { "design_settings": { "rules": { "min_track_width": 1.5e-1, "min_clearance": 2.0E-1 } } } }"#,
            &mut r,
        );
        assert_eq!(r.min_trace_nm, 150_000);
        assert_eq!(r.min_clearance_nm, 200_000);

        // T7 regression: zero or looser .kicad_pro / .kicad_dru rules must NEVER weaken preset!
        let mut r2 = DesignRules::jlcpcb_2l();
        apply_kicad_pro_rules(
            r#"{ "board": { "design_settings": { "rules": { "min_track_width": 0.01, "min_clearance": 0.0, "min_via_diameter": 0.10, "min_copper_edge_clearance": 0.05 } } } }"#,
            &mut r2,
        );
        assert_eq!(r2.min_trace_nm, 150_000);
        assert_eq!(r2.min_clearance_nm, 150_000);
        assert_eq!(r2.min_via_od_nm, 600_000);
        assert_eq!(r2.min_copper_to_edge_nm, 300_000);

        apply_kicad_pro_rules(
            r#"{ "board": { "design_settings": { "rules": { "min_clearance": 0.0001 } } } }"#,
            &mut r2,
        );
        assert_eq!(r2.min_clearance_nm, 150_000);

        let dru_notes = apply_kicad_dru_rules(
            r#"(version 1) (rule "zero_clr" (constraint clearance (min 0mm)) (constraint track_width (min 0.02mm)))"#,
            &mut r2,
        );
        assert_eq!(r2.min_clearance_nm, 150_000);
        assert_eq!(r2.min_trace_nm, 150_000);
        assert!(dru_notes.iter().any(|n| n.contains("ignored looser")));
    }

    #[test]
    fn test_malformed_kicad_input_returns_err_without_panic() {
        // Malformed (footprint) without library name must return Err (no panic at kicad_pcb.rs:1027/1114)
        let bad_pcb = r#"(kicad_pcb (version 20240108)
          (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
          (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
          (footprint)
        )"#;
        let err = parse_kicad_pcb(bad_pcb, &DesignRules::jlcpcb_2l()).unwrap_err();
        assert!(err.msg.contains("malformed footprint"), "unexpected err: {}", err.msg);

        // Malformed (rule) without name must not panic in apply_kicad_dru_rules (line 884)
        let mut r = DesignRules::jlcpcb_2l();
        let notes = apply_kicad_dru_rules("(version 1) (rule)", &mut r);
        assert!(notes.iter().any(|n| n.contains("malformed rule")));
        assert_eq!(r.min_clearance_nm, 150_000);
    }

    #[test]
    fn test_reconstruct_pour_shapes_touching_islands_and_true_holes() {
        // Large L-shaped copper island whose bbox encloses a touching square island in its concave notch
        let l_island = vec![
            Pt::new(0, 0),
            Pt::new(10_000_000, 0),
            Pt::new(10_000_000, 4_000_000),
            Pt::new(4_000_000, 4_000_000),
            Pt::new(4_000_000, 10_000_000),
            Pt::new(0, 10_000_000),
        ];
        // Second island sits in the notch [4..9, 4..9], touching L-island along x=4 and y=4!
        let touching_island = vec![
            Pt::new(4_000_000, 4_000_000),
            Pt::new(9_000_000, 4_000_000),
            Pt::new(9_000_000, 9_000_000),
            Pt::new(4_000_000, 9_000_000),
        ];
        // Genuine hole strictly inside L-island [1..3, 1..3]
        let true_hole = vec![
            Pt::new(1_000_000, 1_000_000),
            Pt::new(3_000_000, 1_000_000),
            Pt::new(3_000_000, 3_000_000),
            Pt::new(1_000_000, 3_000_000),
        ];

        let shapes = reconstruct_pour_shapes(vec![l_island, touching_island, true_hole]);
        assert_eq!(shapes.len(), 2, "touching island must remain separate outer shape, not a hole");
        let total_holes: usize = shapes.iter().map(|s| s.holes.len()).sum();
        assert_eq!(total_holes, 1, "only true interior hole should be classified as a hole");
    }

    #[test]
    fn test_multilayer_and_regional_zones_and_arc_fallback() {
        let pcb = r#"(kicad_pcb (version 20240108)
          (layers
            (0 "F.Cu" signal)
            (1 "In1.Cu" signal)
            (2 "In2.Cu" signal)
            (31 "B.Cu" signal)
          )
          (net 0 "")
          (net 1 "GND")
          (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
          (zone (net 1) (net_name "GND") (layers "*.Cu")
            (connect_pads (clearance 0.25))
            (polygon (pts (xy 100 100) (xy 110 100) (xy 110 110) (xy 100 110)))
            (filled_polygon (layer "F.Cu") (pts (xy 101 101) (xy 109 101) (xy 109 109) (xy 101 109)))
            (filled_polygon (layer "In1.Cu") (pts (xy 101 101) (xy 109 101) (xy 109 109) (xy 101 109)))
          )
        )"#;
        let rules = DesignRules::jlcpcb_4l();
        let st = parse_kicad_pcb(pcb, &rules).unwrap();
        // "*.Cu" on 4L expands to all 4 copper layers
        assert_eq!(st.plane_intents.len(), 4);
        // Regional zone (10x10 inside 20x20 board) stores bounds
        for pi in st.plane_intents.iter() {
            assert!(pi.bounds.is_some(), "regional zone must store Some(bounds)");
        }
        // Only F.Cu and In1.Cu had filled_polygons; In2.Cu & B.Cu were unfilled -> pours_dirty
        assert_eq!(st.pours.len(), 2);
        assert!(st.pours_dirty);

        // Near-collinear arc with huge radius falls back cleanly to 3 points
        let pts = linearize_arc_3pt((0.0, 0.0), (5.0, 1e-6), (10.0, 0.0), 8);
        assert_eq!(pts.len(), 3);
    }

    #[test]
    fn test_kicad_dru_comments_bounds_conditions_and_outer_layer() {
        let dru = r#"
        (version 1)
        ; semicolon comment with "unmatched quote and # hash
        # hash comment
        (rule "global_ok"
          (constraint clearance (min 0.2mm))
        )
        (rule "cond_list"
          (condition (A.NetClass == 'HV'))
          (constraint clearance (min 0.9mm))
        )
        (rule "outer_only"
          (layer "outer")
          (constraint track_width (min 0.5mm))
        )
        (rule "huge_overflow"
          (constraint via_diameter (min 50000in))
        )
        "#;
        let mut r = DesignRules::jlcpcb_4l();
        let orig_trace = r.min_trace_nm;
        let orig_via_od = r.min_via_od_nm;
        let notes = apply_kicad_dru_rules(dru, &mut r);
        assert_eq!(r.min_clearance_nm, 200_000, "global rule must apply after ; comment with quote");
        assert_eq!(r.min_trace_nm, orig_trace, "layer 'outer' rule must be skipped");
        assert_eq!(r.min_via_od_nm, orig_via_od, "dimension > MAX_COORD_NM must be rejected");
        assert!(notes.iter().any(|n| n.contains("cond_list")));
        assert!(notes.iter().any(|n| n.contains("outer_only")));
    }

    #[test]
    fn test_6l_8l_blind_buried_microvia_and_keepout_mask() {
        let pcb = r#"(kicad_pcb (version 20240108)
          (layers
            (0 "F.Cu" signal)
            (1 "In1.Cu" signal)
            (2 "In2.Cu" signal)
            (3 "In3.Cu" signal)
            (4 "In4.Cu" signal)
            (5 "In5.Cu" signal)
            (6 "In6.Cu" signal)
            (31 "B.Cu" signal)
          )
          (setup
            (stackup
              (layer "F.Cu" (type "copper") (thickness 0.035))
              (layer "dielectric 1" (type "prepreg") (thickness 0.0994))
              (layer "In1.Cu" (type "copper") (thickness 0.0152))
            )
          )
          (net 0 "")
          (net 1 "SIG")
          (gr_rect (start 100 100) (end 130 120) (layer "Edge.Cuts"))
          (segment (start 105 105) (end 115 105) (width 0.15) (layer "In5.Cu") (net 1))
          (via micro (at 105 105) (size 0.25) (drill 0.1) (layers "F.Cu" "In1.Cu") (net 1))
          (via blind (at 110 105) (size 0.35) (drill 0.15) (layers "In6.Cu" "B.Cu") (net 1))
          (via blind (at 115 105) (size 0.35) (drill 0.15) (layers "In2.Cu" "In5.Cu") (net 1))
          (via (at 120 105) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net 1))
          (zone (net 0) (net_name "") (layers "In1.Cu" "In3.Cu" "In5.Cu")
            (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour not_allowed) (footprints allowed))
            (polygon (pts (xy 102 102) (xy 108 102) (xy 108 108) (xy 102 108)))
          )
        )"#;
        let rules = DesignRules::jlcpcb_8l();
        let st = parse_kicad_pcb(pcb, &rules).unwrap();
        let out = st.outline.as_ref().unwrap();
        assert_eq!(out.layer_count, 8, "prepreg must NEVER downgrade 8L to 4L");
        assert_eq!(out.stackup, StackupKind::Jlc08161h3313);
        assert_eq!(st.tracks.len(), 1);
        assert_eq!(st.tracks[0].layer, Layer::In5);

        assert_eq!(st.vias.len(), 4);
        assert_eq!(st.vias[0].kind, ViaKind::Micro);
        assert_eq!((st.vias[0].start_layer, st.vias[0].end_layer), (Layer::Top, Layer::In1));
        assert_eq!(st.vias[1].kind, ViaKind::Blind);
        assert_eq!((st.vias[1].start_layer, st.vias[1].end_layer), (Layer::In6, Layer::Bottom));
        assert_eq!(st.vias[2].kind, ViaKind::Buried);
        assert_eq!((st.vias[2].start_layer, st.vias[2].end_layer), (Layer::In2, Layer::In5));
        assert_eq!(st.vias[3].kind, ViaKind::Through);

        assert_eq!(st.keepouts.len(), 1);
        let expected_mask = (1u8 << Layer::In1.idx())
            | (1u8 << Layer::In3.idx())
            | (1u8 << Layer::In5.idx());
        assert_eq!(st.keepouts[0].layers, KeepoutLayers::Mask(expected_mask));
    }

    #[test]
    fn test_kicad_pcb_model3d_parse_and_decompile_roundtrip() {
        let pcb = r#"(kicad_pcb (version 20240108)
          (net 0 "")
          (net 1 "SIG")
          (gr_rect (start 100 100) (end 130 120) (layer "Edge.Cuts"))
          (footprint "Resistor_SMD:R_0603_1608Metric"
            (layer "F.Cu")
            (at 115 110)
            (property "Reference" "R1" (at 0 -1.43 0) (layer "F.SilkS"))
            (property "Value" "10k" (at 0 1.43 0) (layer "F.Fab"))
            (pad "1" smd roundrect (at -0.825 0) (size 0.8 0.95) (layers "F.Cu" "F.Paste" "F.Mask") (net 1 "SIG"))
            (pad "2" smd roundrect (at 0.825 0) (size 0.8 0.95) (layers "F.Cu" "F.Paste" "F.Mask") (net 1 "SIG"))
            (model "${KICAD8_3DMODEL_DIR}/Resistor_SMD.3dshapes/R_0603_1608Metric.step"
              (offset (xyz 0.1 -0.2 0.05))
              (scale (xyz 1 1 1))
              (rotate (xyz 0 0 90))
            )
          )
          (footprint "Resistor_SMD:R_0603_1608Metric"
            (layer "F.Cu")
            (at 120 110)
            (property "Reference" "R2" (at 0 -1.43 0) (layer "F.SilkS"))
            (property "Value" "10k" (at 0 1.43 0) (layer "F.Fab"))
            (pad "1" smd roundrect (at -0.825 0) (size 0.8 0.95) (layers "F.Cu" "F.Paste" "F.Mask") (net 1 "SIG"))
            (pad "2" smd roundrect (at 0.825 0) (size 0.8 0.95) (layers "F.Cu" "F.Paste" "F.Mask") (net 1 "SIG"))
            (model "legacy/r0603.wrl"
              (at (xyz 0.1 -0.05 0))
              (scale (xyz 1 1 1))
              (rotate (xyz 0 0 180))
            )
          )
        )"#;
        let rules = DesignRules::jlcpcb_2l();
        let st = parse_kicad_pcb(pcb, &rules).unwrap();
        let r1 = st.components.get("R1").unwrap();
        assert_eq!(
            r1.model3d,
            Some(Model3dRef {
                path: "${KICAD8_3DMODEL_DIR}/Resistor_SMD.3dshapes/R_0603_1608Metric.step".into(),
                offset_nm: (100_000, -200_000, 50_000),
                rot_mdeg: (0, 0, 90_000),
            })
        );
        // Legacy KiCad 5 `(at (xyz ...))` converts inches -> nm (* 25_400_000)
        let r2 = st.components.get("R2").unwrap();
        assert_eq!(
            r2.model3d,
            Some(Model3dRef {
                path: "legacy/r0603.wrl".into(),
                offset_nm: (2_540_000, -1_270_000, 0),
                rot_mdeg: (0, 0, 180_000),
            })
        );
        let trc = crate::decompile_board_to_trc(&st);
        assert!(
            trc.contains("| model3d(\"${KICAD8_3DMODEL_DIR}/Resistor_SMD.3dshapes/R_0603_1608Metric.step\", offset=[0.1, -0.2, 0.05], rot=[0, 0, 90])"),
            "decompiled .trc must preserve model3d: {}",
            trc
        );
    }

    #[test]
    fn test_kicad10_string_nets_6l_auto_rules_and_teardrop_zones() {
        let pcb = r#"(kicad_pcb
          (version 20260206)
          (generator "pcbnew")
          (generator_version "10.0")
          (general (thickness 1.6) (legacy_teardrops no))
          (layers
            (0 "F.Cu" signal "F1.Cu")
            (4 "In1.Cu" power "GND2.Cu")
            (6 "In2.Cu" power "PWR3.Cu")
            (8 "In3.Cu" mixed "SIG4.Cu")
            (10 "In4.Cu" power "GND5.Cu")
            (2 "B.Cu" signal "B6.Cu")
            (25 "Edge.Cuts" user)
          )
          (setup
            (pad_to_mask_clearance 0.04)
            (stackup
              (layer "F.Cu" (type "copper") (thickness 0.035))
              (layer "dielectric 1" (type "prepreg") (thickness 0.1))
              (layer "In1.Cu" (type "copper") (thickness 0.035))
              (layer "In2.Cu" (type "copper") (thickness 0.035))
              (layer "In3.Cu" (type "copper") (thickness 0.035))
              (layer "In4.Cu" (type "copper") (thickness 0.035))
              (layer "B.Cu" (type "copper") (thickness 0.035))
            )
          )

          (gr_rect (start 100 100) (end 130 120) (layer "Edge.Cuts"))

          (footprint "Resistor_SMD:R_0402"
            (layer "F.Cu")
            (at 108 110)
            (property "Reference" "R1" (at 0 -1.2 0) (layer "F.SilkS") (hide yes))
            (property "Value" "10k" (at 0 1.2 0) (layer "F.Fab") (hide yes))
            (attr smd)
            (pad "1" smd roundrect (at -0.5 0) (size 0.5 0.6) (layers "F.Cu" "F.Paste" "F.Mask") (net "/MCU/UART4.TX") (pintype "passive"))
            (pad "2" smd roundrect (at 0.5 0) (size 0.5 0.6) (layers "F.Cu" "F.Paste" "F.Mask") (net "GND") (pintype "passive"))
            (pad "3" smd rect (at 0 1.2) (size 0.3 0.3) (layers "F.Cu" "F.Mask") (net "unconnected-(R1-NC-Pad3)") (pintype "bidirectional+no_connect"))
          )

          (footprint "Resistor_SMD:R_0402"
            (layer "F.Cu")
            (at 120 110)
            (property "Reference" "R2" (at 0 -1.2 0) (layer "F.SilkS") (hide yes))
            (property "Value" "10k" (at 0 1.2 0) (layer "F.Fab") (hide yes))
            (attr smd)
            (pad "1" smd roundrect (at -0.5 0) (size 0.5 0.6) (layers "F.Cu" "F.Paste" "F.Mask") (net "/MCU/UART4.TX") (pintype "passive"))
            (pad "2" smd roundrect (at 0.5 0) (size 0.5 0.6) (layers "F.Cu" "F.Paste" "F.Mask") (net "GND") (pintype "passive"))
          )

          ; KiCad 10.0 string-only (net "<name>") on segment, arc, via, and zone
          (segment (start 107.5 110) (end 113 110) (width 0.146) (layer "F.Cu") (net "/MCU/UART4.TX"))
          (via (at 113 110) (size 0.4) (drill 0.2) (layers "F.Cu" "B.Cu") (net "/MCU/UART4.TX"))
          (arc (start 113 110) (mid 116 111) (end 119.5 110) (width 0.146) (layer "In3.Cu") (net "/MCU/UART4.TX"))
          (via (at 119.5 110) (size 0.4) (drill 0.2) (layers "F.Cu" "B.Cu") (net "/MCU/UART4.TX"))
          (segment (start 105 105) (end 110 105) (width 0.12) (layer "In2.Cu") (net "+3V3_ONLY_TRACK"))

          ; KiCad 10.0 teardrop fillet zone: must be ignored (no PlaneIntent or CopperPour!)
          (zone
            (net "/MCU/UART4.TX")
            (layer "F.Cu")
            (priority 30017)
            (attr (teardrop (type padvia)))
            (connect_pads yes (clearance 0))
            (polygon (pts (xy 112.8 109.8) (xy 113.2 109.8) (xy 113.2 110.2) (xy 112.8 110.2)))
            (filled_polygon (layer "F.Cu") (pts (xy 112.8 109.8) (xy 113.2 109.8) (xy 113.2 110.2) (xy 112.8 110.2)))
          )

          ; Real GND copper pour zone using KiCad 10.0 string-only (net "GND")
          (zone
            (net "GND")
            (layers "In1.Cu" "In4.Cu")
            (connect_pads (clearance 0.15))
            (polygon (pts (xy 100.5 100.5) (xy 129.5 100.5) (xy 129.5 119.5) (xy 100.5 119.5)))
            (filled_polygon (layer "In1.Cu") (pts (xy 100.5 100.5) (xy 129.5 100.5) (xy 129.5 119.5) (xy 100.5 119.5)))
            (filled_polygon (layer "In4.Cu") (pts (xy 100.5 100.5) (xy 129.5 100.5) (xy 129.5 119.5) (xy 100.5 119.5)))
          )
        )"#;

        // Default jlcpcb_2l must auto-upgrade to jlcpcb_6l for a 6-layer board while keeping
        // pad_to_mask_clearance strictly tighten-only (0.04 mm cannot weaken jlcpcb_6l's 0.05 mm floor)!
        let st = parse_kicad_pcb(pcb, &DesignRules::jlcpcb_2l()).unwrap();
        let out = st.outline.as_ref().unwrap();
        assert_eq!(out.layer_count, 6);
        assert_eq!(st.rules.name, "jlcpcb_6l");
        assert_eq!(st.rules.min_trace_nm, 90_000);
        assert_eq!(st.rules.mask_expansion_nm, 50_000);

        // String-only nets resolved across pads, segments, arcs, vias, and zones
        assert!(st.nets.contains_key("/MCU/UART4.TX"));
        assert!(st.nets.contains_key("GND"));
        assert!(
            st.nets.contains_key("+3V3_ONLY_TRACK"),
            "track-only KiCad 10.0 net must be registered in state.nets"
        );
        assert!(
            !st.nets.contains_key("unconnected-(R1-NC-Pad3)"),
            "unconnected-* NC pad must not create a synthetic electrical net"
        );
        assert!(st.components["R1"].nc_pads.contains("3"));
        assert_eq!(st.nets["/MCU/UART4.TX"].pads.len(), 2);
        assert_eq!(st.nets["GND"].pads.len(), 2);
        assert_eq!(st.vias.len(), 2);
        assert!(st.vias.iter().all(|v| v.net == "/MCU/UART4.TX"));
        assert_eq!(st.tracks.len(), 13); // 1 seg + 11 adaptive arc chords + 1 In2 seg
        assert_eq!(st.tracks[0].net, "/MCU/UART4.TX");
        assert_eq!(st.tracks[1].net, "/MCU/UART4.TX");
        assert_eq!(st.tracks.last().unwrap().net, "+3V3_ONLY_TRACK");

        // Teardrop zone must be skipped; only the 2 GND plane layers (In1, In4) remain!
        assert_eq!(st.plane_intents.len(), 2);
        assert!(st.plane_intents.iter().all(|p| p.net == "GND"));
        assert_eq!(st.pours.len(), 2);
        assert!(st.pours.iter().all(|p| p.net == "GND"));
        assert!(!st.pours_dirty);

        // Explicit override (auto_select_rules = false) must keep jlcpcb_2l intact!
        let (st_override, _) =
            parse_kicad_pcb_with_options(pcb, &DesignRules::jlcpcb_2l(), false).unwrap();
        assert_eq!(st_override.rules.name, "jlcpcb_2l");
        assert_eq!(st_override.rules.min_trace_nm, 150_000);
    }

    #[test]
    fn test_hardening_r1_a2_and_a6() {
        let rules = DesignRules::jlcpcb_2l();

        // 1. pad_to_mask_clearance tighten-only + range validation
        let mk_setup = |pm: &str| {
            format!(
                r#"(kicad_pcb (version 20240108)
                  (setup (pad_to_mask_clearance {}))
                  (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts")))"#,
                pm
            )
        };
        assert_eq!(parse_kicad_pcb(&mk_setup("0.08"), &rules).unwrap().rules.mask_expansion_nm, 80_000);
        assert_eq!(parse_kicad_pcb(&mk_setup("0.01"), &rules).unwrap().rules.mask_expansion_nm, rules.mask_expansion_nm);
        assert!(parse_kicad_pcb(&mk_setup("-0.05"), &rules).is_err());
        assert!(parse_kicad_pcb(&mk_setup("0.8"), &rules).is_err());

        // 2. Non-rectangular L-shaped zone preserves real PlaneIntent.polygon vertices
        let l_zone_pcb = r#"(kicad_pcb (version 20240108)
          (net 1 "GND")
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (zone (net 1) (net_name "GND") (layer "B.Cu")
            (polygon (pts (xy 1 1) (xy 10 1) (xy 10 10) (xy 19 10) (xy 19 19) (xy 1 19)))))"#;
        let st_l = parse_kicad_pcb(l_zone_pcb, &rules).unwrap();
        assert_eq!(st_l.plane_intents.len(), 1);
        assert_eq!(st_l.plane_intents[0].polygon.len(), 6);

        // 3. Reject NaN/inf/unparseable/negative widths, drills, pad sizes & SMD layer mismatch
        let bad_cases = [
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts")) (segment (start 1 1) (end 5 1) (width bad) (layer "F.Cu")))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts")) (segment (start 1 1) (end 5 1) (width -0.2) (layer "F.Cu")))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts")) (segment (start NaN 1) (end 5 1) (width 0.2) (layer "F.Cu")))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts")) (via (at 5 5) (size 0.6) (drill -0.3) (layers "F.Cu" "B.Cu")))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts")) (footprint "R:R_0603" (layer "F.Cu") (at 5 5) (pad "1" smd rect (at 0 0) (size -0.5 0.5) (layers "F.Cu" "F.Mask"))))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts")) (footprint "H:M3" (layer "F.Cu") (at 5 5) (pad "1" thru_hole circle (at 0 0) (size 1.5 1.5) (drill -0.8) (layers "*.Cu"))))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts")) (footprint "R:R_0603" (layer "B.Cu") (at 5 5) (property "Reference" "R1" (at 0 0)) (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask"))))"#,
        ];
        for (idx, src) in bad_cases.iter().enumerate() {
            assert!(
                parse_kicad_pcb(src, &rules).is_err(),
                "malformed case #{idx} must return Err"
            );
        }

        // 4. allow_edge_overhang (R2-A6): NEVER infer from J*/CN*/USB prefixes or substrings;
        //    only true for explicit Tracera_Overhang="true" or known overhanging presets!
        let ov_pcb = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts"))
          (footprint "Resistor_SMD:R_0603" (layer "F.Cu") (at 5 5) (property "Reference" "R1" (at 0 0)) (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu")))
          (footprint "MountingHole:MountingHole_3.2mm" (layer "F.Cu") (at 10 5) (property "Reference" "H1" (at 0 0)) (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu")))
          (footprint "Connector_USB:USB_C" (layer "F.Cu") (at 15 2) (property "Reference" "J1" (at 0 0)) (pad "1" smd rect (at 0 0) (size 0.5 1.0) (layers "F.Cu")))
          (footprint "Tracera:USB_C_Receptacle_HRO_TYPE-C-31-M-12" (layer "F.Cu") (at 20 2) (property "Reference" "J2" (at 0 0)) (pad "1" smd rect (at 0 0) (size 0.5 1.0) (layers "F.Cu")))
          (footprint "Custom:EdgePad" (layer "F.Cu") (at 25 2) (property "Reference" "J3" (at 0 0)) (property "Tracera_Overhang" "true") (pad "1" smd rect (at 0 0) (size 0.5 1.0) (layers "F.Cu"))))"#;
        let st_ov = parse_kicad_pcb(ov_pcb, &rules).unwrap();
        assert!(!st_ov.components["R1"].allow_edge_overhang);
        assert!(!st_ov.components["H1"].allow_edge_overhang);
        assert!(!st_ov.components["J1"].allow_edge_overhang);
        assert!(st_ov.components["J2"].allow_edge_overhang);
        assert!(st_ov.components["J3"].allow_edge_overhang);

        // 5. Keepout F&B.Cu normalized ONLY AFTER max_lc upgrade to 4L
        let ko_4l_pcb = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts"))
          (zone (layers "F.Cu" "B.Cu") (keepout (tracks not_allowed) (vias allowed) (pads allowed) (copperpour not_allowed) (footprints allowed))
            (polygon (pts (xy 5 5) (xy 15 5) (xy 15 15) (xy 5 15))))
          (segment (start 2 2) (end 10 2) (width 0.15) (layer "In1.Cu")))"#;
        let st_ko = parse_kicad_pcb(ko_4l_pcb, &rules).unwrap();
        assert_eq!(st_ko.layer_count(), 4);
        assert_eq!(st_ko.keepouts.len(), 1);
        assert!(st_ko.keepouts[0].layers.applies_to(Layer::Top));
        assert!(st_ko.keepouts[0].layers.applies_to(Layer::Bottom));
        assert!(!st_ko.keepouts[0].layers.applies_to(Layer::In1));
        assert!(!st_ko.keepouts[0].layers.applies_to(Layer::In2));
    }

    #[test]
    fn test_hardening_r2_a1_a2_a4_a5_a8() {
        let rules = DesignRules::jlcpcb_2l();

        // --- R2-A1: Enforce MAX_COMPONENTS / MAX_PCB_VIAS / MAX_PCB_TRACKS caps ---
        let mut via_flood = String::from(
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 100 100) (layer "Edge.Cuts"))"#,
        );
        for i in 0..=MAX_PCB_VIAS {
            via_flood.push_str(&format!(
                " (via (at {} {}) (size 0.6) (drill 0.3) (layers \"F.Cu\" \"B.Cu\"))",
                (i % 90) + 5,
                (i / 90) + 5
            ));
        }
        via_flood.push(')');
        let err_v = parse_kicad_pcb(&via_flood, &rules).unwrap_err();
        assert!(err_v.msg.contains("MAX_PCB_VIAS"), "{}", err_v.msg);

        let mut comp_flood = String::from(
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 100 100) (layer "Edge.Cuts"))"#,
        );
        for i in 0..=MAX_COMPONENTS {
            comp_flood.push_str(&format!(
                " (footprint \"R:R_0402\" (layer \"F.Cu\") (at 10 10) (property \"Reference\" \"R{}\" (at 0 0)))",
                i
            ));
        }
        comp_flood.push(')');
        let err_c = parse_kicad_pcb(&comp_flood, &rules).unwrap_err();
        assert!(err_c.msg.contains("MAX_COMPONENTS"), "{}", err_c.msg);

        // --- R2-A2: Real KiCad 8/9 .kicad_pro JSON parsing + hijacked description + via OD >= drill ---
        let mut r_pro = DesignRules::jlcpcb_4l(); // min_clearance = 0.10mm
        let real_pro = r#"{
            "board": {
                "design_settings": {
                    "defaults": {
                        "zones": { "min_clearance": 0.5 }
                    },
                    "rules": {
                        "min_clearance": 0.15,
                        "min_track_width": 0.127,
                        "min_through_hole_diameter": 0.7
                    }
                }
            }
        }"#;
        apply_kicad_pro_rules(real_pro, &mut r_pro);
        assert_eq!(
            r_pro.min_clearance_nm, 150_000,
            "must read rules.min_clearance (0.15mm), NOT defaults.zones.min_clearance (0.5mm)"
        );
        assert_eq!(r_pro.min_trace_nm, 127_000);
        assert!(
            r_pro.min_via_od_nm >= r_pro.min_via_drill_nm,
            "min_via_od_nm ({}) must be >= min_via_drill_nm ({})",
            r_pro.min_via_od_nm,
            r_pro.min_via_drill_nm
        );

        let mut r_hijack = DesignRules::jlcpcb_4l();
        let hijack_pro = r#"{
            "description": "\"min_track_width\": 50.0",
            "min_track_width": 50.0,
            "board": {
                "design_settings": {
                    "rules": {
                        "min_track_width": 0.12
                    }
                }
            }
        }"#;
        apply_kicad_pro_rules(hijack_pro, &mut r_hijack);
        assert_eq!(
            r_hijack.min_trace_nm, 120_000,
            "hijacked description/top-level min_track_width must be ignored"
        );

        // apply_kicad_dru_rules via OD >= drill invariant
        let mut r_dru = DesignRules::jlcpcb_2l();
        apply_kicad_dru_rules(
            r#"(version 1) (rule "big_drill" (constraint via_drill (min 0.8mm)))"#,
            &mut r_dru,
        );
        assert_eq!(r_dru.min_via_drill_nm, 800_000);
        assert!(r_dru.min_via_od_nm >= r_dru.min_via_drill_nm);

        // --- R2-A4, R2-A5, R2-A8: Footprint keepout, paste helpers, sealed paste margin, Tracera_Ref, pinfunction, diode K/A ---
        let pcb = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 100 100) (end 140 140) (layer "Edge.Cuts"))
          (footprint "RF_Module:ESP32-S3-WROOM-1" (layer "F.Cu") (at 120 120 0)
            (property "Reference" "U1" (at 0 0))
            (property "Tracera_Ref" "U_ESP" (at 0 0))
            (pad "1" smd rect (at -5 0 0) (size 1.0 0.8) (layers "F.Cu" "F.Mask" "F.Paste") (pinfunction "VIN"))
            (pad "41" smd rect (at 0 0 0) (size 4.0 4.0) (layers "F.Cu" "F.Mask"))
            (pad "" smd rect (at -1.0 -1.0 0) (size 0.9 0.9) (layers "F.Paste"))
            (pad "" smd rect (at 1.0 1.0 0) (size 0.9 0.9) (layers "F.Paste"))
            (zone (net 0) (net_name "") (layers "F.Cu" "B.Cu")
              (keepout (tracks not_allowed) (vias not_allowed) (pads not_allowed) (copperpour not_allowed) (footprints not_allowed))
              (polygon (pts (xy 112 102) (xy 128 102) (xy 128 110) (xy 112 110)))))
          (footprint "Diode_SMD:D_SOD-123" (layer "F.Cu") (at 110 130 0)
            (property "Reference" "D1" (at 0 0))
            (pad "1" smd rect (at -1 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask" "F.Paste") (solder_paste_margin -0.5))
            (pad "2" smd rect (at 1 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask" "F.Paste"))))"#;
        let st = parse_kicad_pcb(pcb, &rules).unwrap();
        // Tracera_Ref restored
        assert!(st.components.contains_key("U_ESP"));
        assert!(!st.components.contains_key("U1"));
        let u = &st.components["U_ESP"];
        // pinfunction parsed
        assert_eq!(u.pin_aliases.get("VIN"), Some(&vec!["1".to_string()]));
        // paste-only helpers attached to pad "41"
        let p41 = u.pads.iter().find(|p| p.id == "41").unwrap();
        assert_eq!(p41.paste_apertures.len(), 2);
        // footprint-embedded keepout parsed into state.keepouts with board-global coords
        assert_eq!(st.keepouts.len(), 1);
        assert!(st.keepouts[0].label.starts_with("fp:U_ESP"));
        assert!(st.keepouts[0].block_copper && st.keepouts[0].block_vias && st.keepouts[0].block_components);
        let KeepoutShape::Rect(kbb) = st.keepouts[0].shape else {
            panic!("expected rect keepout");
        };
        assert_eq!(kbb, RectNm::new(12_000_000, 30_000_000, 28_000_000, 38_000_000));
        // Diode K/A aliases (pad 1 = K, pad 2 = A) + sealed paste margin sentinel on D1.1
        let d1 = &st.components["D1"];
        assert_eq!(d1.pin_aliases.get("K"), Some(&vec!["1".to_string()]));
        assert_eq!(d1.pin_aliases.get("A"), Some(&vec!["2".to_string()]));
        let d1_p1 = d1.pads.iter().find(|p| p.id == "1").unwrap();
        assert_eq!(d1_p1.paste_apertures.len(), 1);
        assert_eq!(d1_p1.paste_apertures[0].width(), 0);
    }

    #[test]
    fn test_r3_a2_a3_fp_margins_keepout_fields_and_zero_via_span() {
        let rules = DesignRules::jlcpcb_2l();
        // 1. Footprint-level solder_mask_margin, solder_paste_margin, solder_paste_margin_ratio inherited by pads
        let pcb = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts"))
          (footprint "R_0603" (layer "F.Cu") (at 10 10 0)
            (property "Reference" "R1" (at 0 0))
            (solder_mask_margin -0.5)
            (solder_paste_margin -0.1)
            (solder_paste_margin_ratio -0.5)
            (pad "1" smd rect (at -0.8 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask" "F.Paste"))
            (pad "2" smd rect (at 0.8 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask" "F.Paste")
              (solder_mask_margin 0.05) (solder_paste_margin 0.0) (solder_paste_margin_ratio 0.0))
            (zone (net 0) (net_name "") (layers "F.Cu")
              (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour not_allowed) (footprints not_allowed))
              (polygon (pts (xy 8 8) (xy 12 8) (xy 12 12) (xy 8 12)))))
          (zone (net 0) (net_name "") (name "fp:R1:spoof") (layers "F.Cu")
            (keepout (tracks not_allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints not_allowed))
            (polygon (pts (xy 20 20) (xy 25 20) (xy 25 25) (xy 20 25)))))"#;
        let st = parse_kicad_pcb(pcb, &rules).unwrap();
        let r1 = &st.components["R1"];
        let p1 = r1.pads.iter().find(|p| p.id == "1").unwrap();
        let p2 = r1.pads.iter().find(|p| p.id == "2").unwrap();
        // Pad 1 inherits footprint-level mask (-0.5 mm) and sealed paste (-0.1 mm - 50% -> pw <= 0)
        assert_eq!(p1.mask_expansion_nm, Some(-500_000));
        assert_eq!(p1.paste_apertures.len(), 1);
        assert_eq!(p1.paste_apertures[0].width(), 0);
        // Pad 2 overrides footprint-level mask and paste cleanly
        assert_eq!(p2.mask_expansion_nm, Some(50_000));
        assert_eq!(p2.paste_apertures.len(), 1);
        assert_eq!(p2.paste_apertures[0].width(), 800_000);

        // 2. Keepout::owner_ref & block_copper vs block_pour separation
        assert_eq!(st.keepouts.len(), 2);
        let fp_ko = st.keepouts.iter().find(|k| k.owner_ref.as_deref() == Some("R1")).expect("fp keepout");
        assert!(!fp_ko.block_copper);
        assert!(fp_ko.block_pour);
        assert!(fp_ko.block_components);
        let board_ko = st.keepouts.iter().find(|k| k.label == "fp:R1:spoof").expect("board keepout");
        assert_eq!(board_ko.owner_ref, None, "board-level zone must NEVER populate owner_ref");
        assert!(board_ko.block_copper);
        assert!(!board_ko.block_pour);

        // 3. Zero-length via spans (In1->In1 and single-layer In1) must be rejected
        let bad_via_same = r#"(kicad_pcb (version 20240108)
          (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal))
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (via blind (at 10 10) (size 0.5) (drill 0.2) (layers "In1.Cu" "In1.Cu")))"#;
        assert!(parse_kicad_pcb(bad_via_same, &rules).is_err());

        let bad_via_one = r#"(kicad_pcb (version 20240108)
          (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal))
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (via blind (at 10 10) (size 0.5) (drill 0.2) (layers "In1.Cu")))"#;
        assert!(parse_kicad_pcb(bad_via_one, &rules).is_err());
    }

    #[test]
    fn r4_cpl_offsets_adaptive_arc_edge_validation_and_zero_len_seg() {
        let rules = DesignRules::jlcpcb_2l();

        // 1. CPL offset properties round-trip + zero-length copper segment preserved
        let pcb = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (footprint "R_0603" (layer "F.Cu") (at 10 10 0)
            (property "Reference" "R1" (at 0 0))
            (property "Tracera_Cpl_Rot_Mdeg" "180000" (at 0 0) hide)
            (property "Tracera_Cpl_Xy_Nm" "120000,-50000" (at 0 0) hide)
            (pad "1" smd rect (at 0 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") (net "SIG")))
          (segment (start 5 5) (end 5 5) (width 0.5) (layer "F.Cu") (net "SIG")))"#;
        let st = parse_kicad_pcb(pcb, &rules).unwrap();
        let r1 = &st.components["R1"];
        assert_eq!(r1.cpl_rot_offset_mdeg, 180_000);
        assert_eq!(r1.cpl_xy_offset_nm, Pt::new(120_000, -50_000));
        assert_eq!(st.tracks.len(), 1, "zero-length copper segment must be preserved");
        assert_eq!(st.tracks[0].a, st.tracks[0].b);

        // 2. Adaptive sagitta (<= 0.01 mm) and full-circle start == end arcs
        let semi = linearize_arc_3pt((-20.0, 0.0), (0.0, 20.0), (20.0, 0.0), 8);
        assert!(semi.len() > 20, "r=20mm semicircle needs adaptive subdivision: {}", semi.len());
        let max_sag = semi
            .windows(2)
            .map(|w| {
                let mx = 0.5 * (w[0].0 + w[1].0);
                let my = 0.5 * (w[0].1 + w[1].1);
                20.0 - mx.hypot(my)
            })
            .fold(0.0_f64, f64::max);
        assert!(max_sag <= 0.011, "max sagitta {max_sag} mm exceeded 0.01 mm");
        let full = linearize_arc_3pt((0.0, 0.0), (10.0, 0.0), (0.0, 0.0), 8);
        assert!(full.len() > 16, "full circle must produce > 16 points: {}", full.len());
        assert_eq!(full.first(), full.last());

        // 3. Reject self-intersecting outer Edge.Cuts, self-intersecting cutout, and zero-area Edge.Cuts
        let bowtie_outer = r#"(kicad_pcb (version 20240108)
          (gr_poly (pts (xy 0 0) (xy 20 20) (xy 20 0) (xy 0 20)) (layer "Edge.Cuts")))"#;
        assert!(parse_kicad_pcb(bowtie_outer, &rules).is_err());

        let bowtie_cutout = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts"))
          (gr_poly (pts (xy 10 10) (xy 20 20) (xy 20 10) (xy 10 20)) (layer "Edge.Cuts")))"#;
        assert!(parse_kicad_pcb(bowtie_cutout, &rules).is_err());

        let zero_area_rect = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 20 0) (layer "Edge.Cuts")))"#;
        assert!(parse_kicad_pcb(zero_area_rect, &rules).is_err());
    }

    #[test]
    fn r5_arc_max_steps_512_and_figure8_edge_cuts() {
        let rules = DesignRules::jlcpcb_2l();

        // 1. Full-circle R=490mm arc must achieve sagitta < 0.01 mm with MAX_STEPS=512.
        let r = 490.0_f64;
        let full = linearize_arc_3pt((0.0, 0.0), (2.0 * r, 0.0), (0.0, 0.0), 8);
        assert!(
            full.len() > 490 && full.len() <= 513,
            "R=490mm full circle must subdivide adaptively up to MAX_STEPS=512: {}",
            full.len()
        );
        let max_sag = full
            .windows(2)
            .map(|w| {
                let mx = 0.5 * (w[0].0 + w[1].0) - r;
                let my = 0.5 * (w[0].1 + w[1].1);
                r - mx.hypot(my)
            })
            .fold(0.0_f64, f64::max);
        assert!(max_sag < 0.01, "R=490mm max sagitta {max_sag} mm must be < 0.01 mm");

        // 2. Shared-vertex figure-8 made of 8 gr_line segments must be rejected.
        let fig8 = r#"(kicad_pcb (version 20240108)
          (gr_line (start 10 10) (end 0 10) (layer "Edge.Cuts"))
          (gr_line (start 0 10) (end 0 0) (layer "Edge.Cuts"))
          (gr_line (start 0 0) (end 10 0) (layer "Edge.Cuts"))
          (gr_line (start 10 0) (end 10 10) (layer "Edge.Cuts"))
          (gr_line (start 10 10) (end 20 10) (layer "Edge.Cuts"))
          (gr_line (start 20 10) (end 20 20) (layer "Edge.Cuts"))
          (gr_line (start 20 20) (end 10 20) (layer "Edge.Cuts"))
          (gr_line (start 10 20) (end 10 10) (layer "Edge.Cuts")))"#;
        let err = parse_kicad_pcb(fig8, &rules).unwrap_err();
        assert!(
            err.msg.contains("invalid multi-outline or self-touching Edge.Cuts polygon"),
            "unexpected error for figure-8 Edge.Cuts: {}",
            err.msg
        );

        // 3. Disjoint multi-outline gr_rect pair must be rejected.
        let disjoint = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (gr_rect (start 30 0) (end 40 10) (layer "Edge.Cuts")))"#;
        let err2 = parse_kicad_pcb(disjoint, &rules).unwrap_err();
        assert!(
            err2.msg.contains("invalid multi-outline or self-touching Edge.Cuts polygon"),
            "unexpected error for disjoint Edge.Cuts: {}",
            err2.msg
        );

        // 4. Outer outline with strictly nested cutout remains valid.
        let nested = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts"))
          (gr_rect (start 10 10) (end 20 20) (layer "Edge.Cuts")))"#;
        let st = parse_kicad_pcb(nested, &rules).unwrap();
        assert_eq!(st.outline.as_ref().unwrap().cutouts.len(), 1);
    }

    #[test]
    fn r6_utf8_bom_pcb_pro_dru_and_malformed_pro() {
        let rules = DesignRules::jlcpcb_2l();

        // 1. UTF-8 BOM-prefixed .kicad_pcb parses cleanly.
        let pcb = "\u{FEFF}(kicad_pcb (version 20240108)\n  (gr_rect (start 0 0) (end 20 20) (layer \"Edge.Cuts\")))";
        let st = parse_kicad_pcb(pcb, &rules).expect("BOM-prefixed .kicad_pcb must parse");
        assert!(st.outline.is_some());

        // 2. UTF-8 BOM-prefixed .kicad_pro parses cleanly and tightens rules.
        let mut pro_rules = DesignRules::jlcpcb_2l();
        let pro = "\u{FEFF}{\"board\":{\"design_settings\":{\"rules\":{\"min_clearance\":0.30}}}}";
        try_apply_kicad_pro_rules(pro, &mut pro_rules)
            .expect("BOM-prefixed .kicad_pro must parse");
        assert_eq!(pro_rules.min_clearance_nm, 300_000);

        // 3. Malformed .kicad_pro returns Err from try_apply_kicad_pro_rules.
        let mut bad_rules = DesignRules::jlcpcb_2l();
        assert!(try_apply_kicad_pro_rules("{bad json", &mut bad_rules).is_err());

        // 4. UTF-8 BOM-prefixed .kicad_dru applies cleanly.
        let mut dru_rules = DesignRules::jlcpcb_2l();
        let dru = "\u{FEFF}(version 1)\n(rule \"tight\" (constraint clearance (min 0.28mm)))";
        let notes = apply_kicad_dru_rules(dru, &mut dru_rules);
        assert!(
            !notes.iter().any(|n| n.contains("parse error")),
            "BOM-prefixed .kicad_dru must not error: {notes:?}"
        );
        assert_eq!(dru_rules.min_clearance_nm, 280_000);
    }

    #[test]
    fn r7_b_margins_custom_pad_np_collision_connect_no_pth_drill_zone_and_dru() {
        let rules = DesignRules::jlcpcb_2l();

        // 1. P0-3 & P1-2: Reject out-of-range or non-finite mask/paste margins at both fp & pad levels.
        let bad_margins = [
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
                 (footprint "R_0603" (layer "F.Cu") (at 10 10 0) (solder_mask_margin 11.0)
                   (pad "1" smd rect (at 0 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask"))))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
                 (footprint "R_0603" (layer "F.Cu") (at 10 10 0) (solder_paste_margin -10.5)
                   (pad "1" smd rect (at 0 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Paste"))))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
                 (footprint "R_0603" (layer "F.Cu") (at 10 10 0) (solder_paste_margin_ratio 2.5)
                   (pad "1" smd rect (at 0 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Paste"))))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
                 (footprint "R_0603" (layer "F.Cu") (at 10 10 0) (solder_paste_margin_ratio NaN)
                   (pad "1" smd rect (at 0 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Paste"))))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
                 (footprint "R_0603" (layer "F.Cu") (at 10 10 0)
                   (pad "1" smd rect (at 0 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") (solder_mask_margin -12.0))))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
                 (footprint "R_0603" (layer "F.Cu") (at 10 10 0)
                   (pad "1" smd rect (at 0 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Paste") (solder_paste_margin 15.0))))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
                 (footprint "R_0603" (layer "F.Cu") (at 10 10 0)
                   (pad "1" smd rect (at 0 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Paste") (solder_paste_margin_ratio inf))))"#,
            r#"(kicad_pcb (version 20240108) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
                 (footprint "R_0603" (layer "F.Cu") (at 10 10 0)
                   (pad "1" smd rect (at 0 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Paste") (solder_paste_margin_ratio -2.1))))"#,
        ];
        for (idx, pcb) in bad_margins.iter().enumerate() {
            assert!(
                parse_kicad_pcb(pcb, &rules).is_err(),
                "bad margin case #{idx} must return Err"
            );
        }

        // 2. P0-4: Zero-size custom copper SMD pad must return Err.
        let zero_custom = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (footprint "CUSTOM" (layer "F.Cu") (at 10 10 0)
            (property "Reference" "U1" (at 0 0))
            (pad "1" smd custom (at 0 0 0) (size 0 0) (layers "F.Cu" "F.Mask") (primitives))))"#;
        assert!(parse_kicad_pcb(zero_custom, &rules).is_err());

        // 3. P0-5: Unnamed pad "" skips explicit "NP1" (whether "NP1" comes before or after "").
        let np_collide = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (footprint "CONN" (layer "F.Cu") (at 10 10 0)
            (property "Reference" "J1" (at 0 0))
            (pad "" np_thru_hole circle (at 0 0) (size 1.0 1.0) (drill 1.0) (layers "*.Cu"))
            (pad "NP1" thru_hole circle (at 3 0) (size 1.8 1.8) (drill 1.0) (layers "*.Cu"))))"#;
        let st_np = parse_kicad_pcb(np_collide, &rules).unwrap();
        let ids: Vec<&str> = st_np.components["J1"].pads.iter().map(|p| p.id.as_str()).collect();
        assert_eq!(ids, vec!["NP2", "NP1"], "unnamed pad must skip explicit NP1: {ids:?}");

        // 4. P0-6: (connect_pads no ...) sets thermal = false and decompile does not emit thermal=true.
        let zone_no = r#"(kicad_pcb (version 20240108)
          (net 1 "GND")
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (zone (net 1) (net_name "GND") (layer "B.Cu")
            (connect_pads no (clearance 0.25))
            (polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19)))))"#;
        let st_no = parse_kicad_pcb(zone_no, &rules).unwrap();
        assert_eq!(st_no.plane_intents.len(), 1);
        assert!(!st_no.plane_intents[0].thermal, "connect_pads no must set thermal=false");
        let dec = crate::decompile::decompile_board_to_trc(&st_no);
        assert!(
            !dec.contains("thermal=true"),
            "decompile must not emit thermal=true for (connect_pads no): {dec}"
        );

        // 5. P0-7: thru_hole pad with missing (drill ...) or non-positive drill must return Err.
        let pth_missing = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (footprint "CONN" (layer "F.Cu") (at 10 10 0)
            (property "Reference" "J1" (at 0 0))
            (pad "1" thru_hole circle (at 0 0) (size 1.8 1.8) (layers "*.Cu"))))"#;
        assert!(parse_kicad_pcb(pth_missing, &rules).is_err());

        let pth_zero = r#"(kicad_pcb (version 20240108)
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (footprint "CONN" (layer "F.Cu") (at 10 10 0)
            (property "Reference" "J1" (at 0 0))
            (pad "1" thru_hole circle (at 0 0) (size 1.8 1.8) (drill 0) (layers "*.Cu"))))"#;
        assert!(parse_kicad_pcb(pth_zero, &rules).is_err());

        // 6. P1-3: Negative zone clearance or thermal_bridge_width must return Err.
        let neg_zclr = r#"(kicad_pcb (version 20240108)
          (net 1 "GND")
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (zone (net 1) (net_name "GND") (layer "B.Cu")
            (connect_pads (clearance -0.1))
            (polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19)))))"#;
        assert!(parse_kicad_pcb(neg_zclr, &rules).is_err());

        let neg_spoke = r#"(kicad_pcb (version 20240108)
          (net 1 "GND")
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
          (zone (net 1) (net_name "GND") (layer "B.Cu")
            (fill (thermal_bridge_width -0.2))
            (polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19)))))"#;
        assert!(parse_kicad_pcb(neg_spoke, &rules).is_err());

        // 7. P1-4: Case-insensitive .kicad_dru unit suffixes (MM, MIL, IN, UM, µM, ΜM).
        let mut dru_rules = DesignRules::jlcpcb_2l();
        let dru_units = "(version 1)\n\
            (rule \"u1\" (constraint clearance (min 0.30MM)))\n\
            (rule \"u2\" (constraint track_width (min 12MIL)))\n\
            (rule \"u3\" (constraint via_diameter (min 0.03IN)))\n\
            (rule \"u4\" (constraint via_drill (min 350UM)))\n\
            (rule \"u5\" (constraint hole_clearance (min 400µM)))\n\
            (rule \"u6\" (constraint edge_clearance (min 500\u{039C}M)))";
        try_apply_kicad_dru_rules(dru_units, &mut dru_rules).unwrap();
        assert_eq!(dru_rules.min_clearance_nm, 300_000);
        assert_eq!(dru_rules.min_trace_nm, 304_800);
        assert_eq!(dru_rules.min_via_od_nm, 762_000);
        assert_eq!(dru_rules.min_via_drill_nm, 350_000);
        assert_eq!(dru_rules.min_pth_to_copper_nm, 400_000);
        assert_eq!(dru_rules.min_copper_to_edge_nm, 500_000);

        // 8. P2-1: Honor LAST (severity ...) child in a .kicad_dru rule.
        let mut sev_rules = DesignRules::jlcpcb_2l();
        let dru_sev = "(version 1)\n\
            (rule \"re_enabled\" (severity ignore) (severity error) (constraint clearance (min 0.33mm)))\n\
            (rule \"silenced\" (severity error) (severity ignore) (constraint track_width (min 0.99mm)))";
        try_apply_kicad_dru_rules(dru_sev, &mut sev_rules).unwrap();
        assert_eq!(sev_rules.min_clearance_nm, 330_000);
        assert_eq!(sev_rules.min_trace_nm, DesignRules::jlcpcb_2l().min_trace_nm);
    }

    #[test]
    fn r8_dru_cr_only_comments_and_overflow_min() {
        // R8-A P0-3: CR-only `#` and `;` comments must not swallow subsequent `.kicad_dru` rules.
        let mut r_hash = DesignRules::jlcpcb_2l();
        let dru_hash_cr = "# header comment\r(version 1)\r\
            (rule \"c1\" (constraint clearance (min 0.32mm)))\r\
            # middle comment\r\
            (rule \"c2\" (constraint track_width (min 0.25mm)))";
        try_apply_kicad_dru_rules(dru_hash_cr, &mut r_hash).unwrap();
        assert_eq!(r_hash.min_clearance_nm, 320_000);
        assert_eq!(r_hash.min_trace_nm, 250_000);

        let mut r_semi = DesignRules::jlcpcb_2l();
        let dru_semi_cr = "; header \"comment\r(version 1)\r\
            (rule \"s1\" (constraint clearance (min 0.35mm)))\r\
            (rule \"s2\" (constraint via_diameter (min 0.75mm)))";
        try_apply_kicad_dru_rules(dru_semi_cr, &mut r_semi).unwrap();
        assert_eq!(r_semi.min_clearance_nm, 350_000);
        assert_eq!(r_semi.min_via_od_nm, 750_000);

        let mut r_crlf = DesignRules::jlcpcb_2l();
        let dru_crlf = "# crlf header\r\n(version 1)\r\n\
            (rule \"l1\" (constraint clearance (min 0.29mm)))\r\n\
            ; crlf semi\r\n\
            (rule \"l2\" (constraint edge_clearance (min 0.45mm)))";
        try_apply_kicad_dru_rules(dru_crlf, &mut r_crlf).unwrap();
        assert_eq!(r_crlf.min_clearance_nm, 290_000);
        assert_eq!(r_crlf.min_copper_to_edge_nm, 450_000);

        // R8-A P2-1: Overflowing or non-finite `(min ...)` values must return Err without
        // partially mutating `rules`.
        for bad in [
            "1e308mm",
            "1e308 mm",
            "1e308in",
            "1e308mil",
            "1e308um",
            "NaN",
            "NaNmm",
            "inf",
            "infmm",
            "-inf",
            "-1e308mm",
            "50000in",
        ] {
            let base = DesignRules::jlcpcb_2l();
            let mut r = base.clone();
            let dru = format!(
                "(version 1)\n\
                 (rule \"ok_first\" (constraint clearance (min 0.40mm)))\n\
                 (rule \"bad\" (constraint via_diameter (min {})))",
                bad
            );
            assert!(
                try_apply_kicad_dru_rules(&dru, &mut r).is_err(),
                "expected Err for overflowing/non-finite (min {bad})"
            );
            assert_eq!(
                r.min_clearance_nm, base.min_clearance_nm,
                "try_apply_kicad_dru_rules must not partially mutate rules on Err ({bad})"
            );
        }
    }
}
