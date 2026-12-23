//! Deterministic `BoardState` (including imported `.kicad_pcb`) → `Tracera-Pipe` `.trc` decompiler.
//!
//! Emits clean, valid, executable Tracera-Pipe DSL preserving board outline, cutouts, keepouts,
//! components, nets/classes, pours, locked traces/vias, and user silkscreen labels.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

use tracera_core::{
    fmt_nm_mm, norm_mdeg, polygon_bbox, BoardState, Component, DesignRules, HoleType,
    KeepoutLayers, KeepoutShape, Layer, MountType, Pad, PadShape, Pt, RectNm, StackupKind, ViaKind,
    MAX_OUTLINE_VERTS,
};

use crate::parametric::{fiducial, hole, smd_chip};

/// Decompile any `BoardState` into clean, deterministic, executable `Tracera-Pipe` (`.trc`) DSL.
pub fn decompile_board_to_trc(state: &BoardState) -> String {
    let mut out = String::with_capacity(8192);
    let _ = writeln!(out, "# Decompiled by Tracera KiCad Oracle Pro");

    // 1. Board outline + corner_radius + cutouts + teardrops
    let (ox, oy) = state
        .outline
        .as_ref()
        .map(|o| {
            let b = o.bbox();
            (b.min_x, b.min_y)
        })
        .unwrap_or((0, 0));
    let rules_name = if DesignRules::from_preset(&state.rules.name).is_ok() {
        state.rules.name.as_str()
    } else if let Some(o) = state.outline.as_ref() {
        match o.layer_count {
            8.. => "jlcpcb_8l",
            6..=7 => {
                if o.stackup == StackupKind::Jlc06161h2116 {
                    "jlcpcb_6l_2116"
                } else {
                    "jlcpcb_6l"
                }
            }
            4..=5 => {
                if o.stackup == StackupKind::Jlc04161h3313 {
                    "jlcpcb_4l_3313"
                } else {
                    "jlcpcb_4l"
                }
            }
            _ => "jlcpcb_2l",
        }
    } else {
        "jlcpcb_2l"
    };
    if let Some(outline) = &state.outline {
        let bb = outline.bbox();
        let is_simple_rect = outline.corner_radius_nm == 0
            && outline.outer.len() == 4
            && outline.outer.iter().all(|p| {
                (p.x == bb.min_x || p.x == bb.max_x) && (p.y == bb.min_y || p.y == bb.max_y)
            });
        let stackup_arg = if outline.layer_count >= 4 {
            let su = if outline.stackup == StackupKind::Standard2L {
                match outline.layer_count {
                    8.. => "8l_3313",
                    6..=7 => "6l_3313",
                    _ => "7628",
                }
            } else {
                outline.stackup.as_str()
            };
            format!(", layers={}, stackup=\"{}\"", outline.layer_count, su)
        } else {
            String::new()
        };

        if is_simple_rect || outline.corner_radius_nm > 0 || outline.outer.len() > MAX_OUTLINE_VERTS
        {
            let _ = write!(
                out,
                "board({}, {}, rules=\"{}\"{}, thickness={}, copper_oz={})",
                fmt_mm(bb.width()),
                fmt_mm(bb.height()),
                escape_str(rules_name),
                stackup_arg,
                fmt_mm(outline.thickness_nm),
                outline.copper_oz.clamp(1, 2),
            );
            if outline.corner_radius_nm > 0 {
                let _ = write!(out, " | corner_radius({})", fmt_mm(outline.corner_radius_nm));
            }
        } else {
            let verts: Vec<String> = outline
                .outer
                .iter()
                .map(|p| format!("({}, {})", fmt_mm(p.x - ox), fmt_mm(p.y - oy)))
                .collect();
            let _ = write!(
                out,
                "board_poly([{}], rules=\"{}\"{}, thickness={}, copper_oz={})",
                verts.join(", "),
                escape_str(rules_name),
                stackup_arg,
                fmt_mm(outline.thickness_nm),
                outline.copper_oz.clamp(1, 2),
            );
        }

        for cut in &outline.cutouts {
            if cut.len() < 3 {
                continue;
            }
            let cbb = polygon_bbox(cut);
            if cbb.width() >= state.rules.min_cutout_width_nm
                && cbb.height() >= state.rules.min_cutout_width_nm
                && cbb.min_x > bb.min_x
                && cbb.max_x < bb.max_x
                && cbb.min_y > bb.min_y
                && cbb.max_y < bb.max_y
            {
                let c = cbb.center();
                let _ = write!(
                    out,
                    " | cutout({}, {}, at=({}, {}))",
                    fmt_mm(cbb.width()),
                    fmt_mm(cbb.height()),
                    fmt_mm(c.x - ox),
                    fmt_mm(c.y - oy),
                );
            }
        }

        if let Some(td) = state.teardrops_cfg {
            let _ = write!(
                out,
                " | teardrops(length={}, width={}, max_len={})",
                fmt_ratio_pct(td.length_ratio_pct),
                fmt_ratio_pct(td.width_ratio_pct),
                fmt_mm(td.max_len_nm),
            );
        }
        let _ = writeln!(out);
    }

    // 2. Keepouts
    if !state.keepouts.is_empty() {
        let _ = writeln!(out);
        let lc = state.layer_count();
        for ko in state.keepouts.iter() {
            let layers_expr = match ko.layers {
                KeepoutLayers::Top => "\"top\"".to_string(),
                KeepoutLayers::In1 => "\"in1\"".to_string(),
                KeepoutLayers::In2 => "\"in2\"".to_string(),
                KeepoutLayers::In3 => "\"in3\"".to_string(),
                KeepoutLayers::In4 => "\"in4\"".to_string(),
                KeepoutLayers::In5 => "\"in5\"".to_string(),
                KeepoutLayers::In6 => "\"in6\"".to_string(),
                KeepoutLayers::Bottom => "\"bottom\"".to_string(),
                KeepoutLayers::Both => "\"both\"".to_string(),
                KeepoutLayers::Mask(mask) => {
                    let active = Layer::all(lc);
                    let mut names: Vec<&str> = Vec::new();
                    for &l in active {
                        if (mask & (1u8 << l.idx())) != 0 {
                            names.push(l.as_str());
                        }
                    }
                    if names.is_empty() || names.len() == active.len() {
                        "\"both\"".to_string()
                    } else if names.len() == 1 {
                        format!("\"{}\"", names[0])
                    } else {
                        let quoted: Vec<String> =
                            names.iter().map(|s| format!("\"{}\"", s)).collect();
                        format!("[{}]", quoted.join(", "))
                    }
                }
            };
            let mut extra = String::new();
            if !ko.label.is_empty() && ko.label != "keepout" {
                let _ = write!(extra, ", name=\"{}\"", escape_str(&ko.label));
            }
            if let Some(owner) = &ko.owner_ref {
                if !owner.is_empty() {
                    let _ = write!(extra, ", owner=\"{}\"", escape_str(owner));
                }
            }
            if !ko.block_copper {
                extra.push_str(", copper=false");
            }
            if ko.block_pour != ko.block_copper {
                let _ = write!(extra, ", pour={}", ko.block_pour);
            }
            if !ko.block_vias {
                extra.push_str(", vias=false");
            }
            if !ko.block_components {
                extra.push_str(", components=false");
            }
            match ko.shape {
                KeepoutShape::Rect(r) => {
                    let c = r.center();
                    let _ = writeln!(
                        out,
                        "keepout({}, {}, at=({}, {}), layers={}{})",
                        fmt_mm(r.width()),
                        fmt_mm(r.height()),
                        fmt_mm(c.x - ox),
                        fmt_mm(c.y - oy),
                        layers_expr,
                        extra,
                    );
                }
                KeepoutShape::Circle { center, radius_nm } => {
                    let _ = writeln!(
                        out,
                        "keepout(dia={}, at=({}, {}), layers={}{})",
                        fmt_mm(radius_nm * 2),
                        fmt_mm(center.x - ox),
                        fmt_mm(center.y - oy),
                        layers_expr,
                        extra,
                    );
                }
            }
        }
    }

    // 3. Components (build deterministic refdes -> DSL var mapping; skip 0-pad mechanical footprints)
    let mut ref_to_var: BTreeMap<String, String> = BTreeMap::new();
    let mut used_vars: BTreeSet<String> = BTreeSet::new();
    for (refdes, comp) in state.components.iter() {
        if comp.pads.is_empty() {
            continue;
        }
        let var = make_dsl_var(refdes, &mut used_vars);
        ref_to_var.insert(refdes.clone(), var);
    }

    // Collect pads that belong to any net so we don't mark wired pads as NC
    let mut wired_pads: Vec<(&str, &str)> = Vec::new();
    for net in state.nets.values() {
        for pr in &net.pads {
            wired_pads.push((pr.refdes.as_str(), pr.pad_id.as_str()));
        }
    }
    tracera_core::compact_sort(&mut wired_pads);
    wired_pads.dedup();

    let circuit_only = state.outline.is_none();

    if !ref_to_var.is_empty() {
        let _ = writeln!(out);
        for (refdes, comp) in state.components.iter() {
            if comp.pads.is_empty() {
                continue;
            }
            let var = &ref_to_var[refdes];
            let ctor = emit_component_ctor(comp, &state.rules, ox, oy);
            let _ = write!(out, "{} = {}", var, ctor.expr);
            if var != refdes {
                let _ = write!(out, " | ref(\"{}\")", escape_str(refdes));
            }
            if !ctor.already_has_val && !comp.value.is_empty() {
                let _ = write!(out, " | value(\"{}\")", escape_str(&comp.value));
            }
            if let Some(lcsc) = &comp.lcsc {
                if !lcsc.is_empty() {
                    let _ = write!(out, " | lcsc(\"{}\")", escape_str(lcsc));
                }
            }
            if let Some(mpn) = &comp.mpn {
                if !mpn.is_empty() {
                    let _ = write!(out, " | mpn(\"{}\")", escape_str(mpn));
                }
            }
            if comp.voltage_rating_mv.is_some() || comp.power_rating_mw.is_some() {
                let mut r_args = Vec::new();
                if let Some(v_mv) = comp.voltage_rating_mv {
                    r_args.push(format!("v={}", fmt_milli(v_mv)));
                }
                if let Some(p_mw) = comp.power_rating_mw {
                    r_args.push(format!("mw={}", p_mw));
                }
                let _ = write!(out, " | rating({})", r_args.join(", "));
            }
            if let Some(grp) = &comp.sch_group {
                if !grp.is_empty() {
                    let _ = write!(out, " | group(\"{}\")", escape_str(grp));
                }
            }
            emit_non_default_pin_aliases(&mut out, comp, ctor.is_default_cap);
            if comp.dnp {
                let _ = write!(out, " | dnp()");
            }
            if comp.side == Layer::Bottom {
                let _ = write!(out, " | side(\"bottom\")");
            }
            let omit_zero_at = circuit_only && comp.pos == Pt::new(0, 0);
            if !ctor.already_has_at && !omit_zero_at {
                let _ = write!(
                    out,
                    " | at({}, {})",
                    fmt_mm(comp.pos.x - ox),
                    fmt_mm(comp.pos.y - oy)
                );
            }
            let rot = norm_mdeg(comp.rot_mdeg);
            if rot != 0 {
                let _ = write!(out, " | rot({})", fmt_deg(rot));
            }
            if comp.cpl_rot_offset_mdeg != 0 {
                let _ = write!(out, " | cpl_rot({})", fmt_deg(comp.cpl_rot_offset_mdeg));
            }
            if comp.cpl_xy_offset_nm != Pt::new(0, 0) {
                let _ = write!(
                    out,
                    " | cpl_offset({}, {})",
                    fmt_mm(comp.cpl_xy_offset_nm.x),
                    fmt_mm(comp.cpl_xy_offset_nm.y),
                );
            }
            if let Some(h_nm) = comp.height_nm {
                if h_nm > 0 {
                    let _ = write!(out, " | height({})", fmt_mm(h_nm));
                }
            }
            if let Some(m3d) = &comp.model3d {
                if !m3d.path.is_empty() {
                    let _ = write!(out, " | model3d(\"{}\"", escape_str(&m3d.path));
                    if m3d.offset_nm != (0, 0, 0) {
                        let _ = write!(
                            out,
                            ", offset=[{}, {}, {}]",
                            fmt_mm(m3d.offset_nm.0),
                            fmt_mm(m3d.offset_nm.1),
                            fmt_mm(m3d.offset_nm.2),
                        );
                    }
                    if m3d.rot_mdeg != (0, 0, 0) {
                        let _ = write!(
                            out,
                            ", rot=[{}, {}, {}]",
                            fmt_deg(norm_mdeg(m3d.rot_mdeg.0)),
                            fmt_deg(norm_mdeg(m3d.rot_mdeg.1)),
                            fmt_deg(norm_mdeg(m3d.rot_mdeg.2)),
                        );
                    }
                    let _ = write!(out, ")");
                }
            }
            let nc_list: Vec<String> = comp
                .nc_pads
                .iter()
                .filter(|pid| {
                    wired_pads.binary_search(&(refdes.as_str(), pid.as_str())).is_err()
                        && !(ctor.implicit_nc_1 && pid.as_str() == "1")
                        && comp.pads.iter().any(|p| p.id == **pid)
                })
                .map(|pid| format!("\"{}\"", escape_str(pid)))
                .collect();
            if !nc_list.is_empty() {
                let _ = write!(out, " | nc([{}])", nc_list.join(", "));
            }
            if comp.locked {
                let _ = write!(out, " | lock()");
            }
            let _ = writeln!(out);
        }
    }

    // 4. Nets & NetClasses + DiffPairs
    if !state.nets.is_empty() {
        let _ = writeln!(out);
        for net in state.nets.values() {
            let mut pad_exprs = Vec::with_capacity(net.pads.len());
            for pr in &net.pads {
                let Some(var) = ref_to_var.get(&pr.refdes) else {
                    continue;
                };
                if state
                    .components
                    .get(&pr.refdes)
                    .is_none_or(|c| !c.pads.iter().any(|p| p.id == pr.pad_id))
                {
                    continue;
                }
                pad_exprs.push(format_pad_ref(var, &pr.pad_id));
            }
            let _ = write!(
                out,
                "net(\"{}\", [{}])",
                escape_str(&net.name),
                pad_exprs.join(", "),
            );
            let mut cls_args = Vec::new();
            if let Some(w) = net.class.width_nm {
                cls_args.push(format!("width={}", fmt_mm(w)));
            }
            if let Some(c) = net.class.clearance_nm {
                cls_args.push(format!("clearance={}", fmt_mm(c)));
            }
            if let Some(vd) = net.class.via_drill_nm {
                cls_args.push(format!("via_drill={}", fmt_mm(vd)));
            }
            if let Some(vo) = net.class.via_od_nm {
                cls_args.push(format!("via_dia={}", fmt_mm(vo)));
            }
            if let Some(v_mv) = net.class.voltage_mv {
                cls_args.push(format!("voltage={}", fmt_milli(v_mv)));
            }
            if let Some(c_ma) = net.class.current_ma {
                cls_args.push(format!("current={}", fmt_milli(c_ma)));
            }
            if !cls_args.is_empty() {
                let _ = write!(out, " | class({})", cls_args.join(", "));
            }
            if net.class.priority != 0 {
                let _ = write!(out, " | priority({})", net.class.priority);
            }
            if net.power_source {
                let _ = write!(out, " | power_source()");
            }
            let _ = writeln!(out);
        }
    }

    if !state.diff_pairs.is_empty() {
        for dp in state.diff_pairs.iter() {
            let mut extra = String::new();
            if let Some(g) = dp.gap_nm {
                let _ = write!(extra, ", gap={}", fmt_mm(g));
            }
            if let Some(z) = dp.impedance_ohm {
                let _ = write!(extra, ", impedance={}", z);
            }
            let _ = writeln!(
                out,
                "diff_pair(\"{}\", \"{}\", max_skew={}{})",
                escape_str(&dp.net_p),
                escape_str(&dp.net_n),
                fmt_mm(dp.max_skew_nm),
                extra,
            );
        }
    }

    // 5. Pour intents
    if !state.plane_intents.is_empty() {
        let _ = writeln!(out);
        for p in state.plane_intents.iter() {
            let rect_arg = if let Some(r) = p.bounds {
                format!(
                    ", rect=({}, {}, {}, {})",
                    fmt_mm(r.min_x - ox),
                    fmt_mm(r.min_y - oy),
                    fmt_mm(r.max_x - ox),
                    fmt_mm(r.max_y - oy),
                )
            } else {
                String::new()
            };
            let _ = writeln!(
                out,
                "pour(\"{}\", layer=\"{}\", clearance={}, thermal={}, spoke_w={}{})",
                escape_str(&p.net),
                p.layer.as_str(),
                fmt_mm(p.clearance_nm),
                p.thermal,
                fmt_mm(p.spoke_width_nm),
                rect_arg,
            );
        }
    }

    // 6. Locked explicit routes (chained polylines for tracks + explicit vias)
    let mut track_items: Vec<(&str, Layer, i64, Pt, Pt)> = Vec::new();
    for tr in state.tracks.iter() {
        if tr.a != tr.b {
            track_items.push((tr.net.as_str(), tr.layer, tr.width_nm, tr.a, tr.b));
        }
    }
    tracera_core::compact_sort_by(&mut track_items, |a, b| {
        a.0.cmp(b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2))
    });

    let mut all_vias = state.all_vias();
    tracera_core::compact_sort_by(&mut all_vias, |a, b| {
        a.net
            .cmp(&b.net)
            .then_with(|| (a.pos.x, a.pos.y).cmp(&(b.pos.x, b.pos.y)))
            .then_with(|| (a.start_layer, a.end_layer).cmp(&(b.start_layer, b.end_layer)))
            .then_with(|| (a.drill_nm, a.outer_dia_nm).cmp(&(b.drill_nm, b.outer_dia_nm)))
    });

    if !track_items.is_empty() || !all_vias.is_empty() {
        let _ = writeln!(out);
        let mut ti = 0usize;
        while ti < track_items.len() {
            let (net, layer, width_nm, _, _) = track_items[ti];
            let mut segs: Vec<(Pt, Pt)> = Vec::new();
            while ti < track_items.len()
                && track_items[ti].0 == net
                && track_items[ti].1 == layer
                && track_items[ti].2 == width_nm
            {
                segs.push((track_items[ti].3, track_items[ti].4));
                ti += 1;
            }
            let chains = chain_segments(&segs);
            for chain in chains {
                for chunk in split_chain(&chain, 200) {
                    let pts_s: Vec<String> = chunk
                        .iter()
                        .map(|p| format!("({}, {})", fmt_mm(p.x - ox), fmt_mm(p.y - oy)))
                        .collect();
                    let _ = writeln!(
                        out,
                        "route(\"{}\", layer=\"{}\", width={}, pts=[{}], lock=true)",
                        escape_str(net),
                        layer.as_str(),
                        fmt_mm(width_nm),
                        pts_s.join(", "),
                    );
                }
            }
        }
        for v in all_vias {
            let mut extra = String::new();
            let route_layer = if v.kind != ViaKind::Through {
                let _ = write!(
                    extra,
                    ", span=(\"{}\", \"{}\"), kind=\"{}\"",
                    v.start_layer.as_str(),
                    v.end_layer.as_str(),
                    v.kind.as_str(),
                );
                v.start_layer.as_str()
            } else {
                "top"
            };
            if v.filled_capped {
                extra.push_str(", filled_capped=true");
            }
            if !v.tented_top && !v.tented_bottom {
                extra.push_str(", tented=false");
            } else if !(v.tented_top && v.tented_bottom) {
                let _ = write!(
                    extra,
                    ", tented_top={}, tented_bottom={}",
                    v.tented_top, v.tented_bottom
                );
            }
            let _ = writeln!(
                out,
                "route(\"{}\", layer=\"{}\", pts=[via({}, {}, drill={}, dia={}{})], lock=true)",
                escape_str(&v.net),
                route_layer,
                fmt_mm(v.pos.x - ox),
                fmt_mm(v.pos.y - oy),
                fmt_mm(v.drill_nm),
                fmt_mm(v.outer_dia_nm),
                extra,
            );
        }
    }

    // 7. User silkscreen labels (skip auto_refdes; Tracera regenerates collision-free refdes)
    let user_labels: Vec<_> = state
        .labels
        .iter()
        .filter(|l| l.auto_refdes.is_none() && !l.text.is_empty())
        .collect();
    if !user_labels.is_empty() {
        let _ = writeln!(out);
        for lbl in user_labels {
            let rot = norm_mdeg(lbl.rot_mdeg);
            let rot_arg = if rot != 0 {
                format!(", rot={}", fmt_deg(rot))
            } else {
                String::new()
            };
            let _ = writeln!(
                out,
                "label(\"{}\", at=({}, {}), layer=\"{}\", size={}{})",
                escape_str(&lbl.text),
                fmt_mm(lbl.pos.x - ox),
                fmt_mm(lbl.pos.y - oy),
                lbl.layer.as_str(),
                fmt_mm(lbl.size_nm),
                rot_arg,
            );
        }
    }

    // 8. Panelization configuration
    if let Some(cfg) = state.panel {
        let _ = writeln!(out);
        let _ = writeln!(
            out,
            "panelize(cols={}, rows={}, rail={}, gap={}, style=\"{}\")",
            cfg.cols,
            cfg.rows,
            fmt_mm(cfg.rail_nm),
            fmt_mm(cfg.gap_nm),
            cfg.style.as_str(),
        );
    }

    out
}

struct CtorEmit {
    expr: String,
    already_has_val: bool,
    already_has_at: bool,
    implicit_nc_1: bool,
    is_default_cap: bool,
}

/// Emit `| pins(...)` for non-default `comp.pin_aliases`, strictly filtering pad keys
/// to valid `Ident` or canonical non-leading-zero `Int` tokens per `tracera-lang`'s parser.
fn emit_non_default_pin_aliases(out: &mut String, comp: &Component, is_default_cap: bool) {
    if comp.pin_aliases.is_empty() {
        return;
    }
    let mut pairs: Vec<(&str, &str)> = Vec::new();
    for (alias, pad_ids) in &comp.pin_aliases {
        if alias.is_empty() {
            continue;
        }
        for pid in pad_ids {
            if pad_ids.len() == 1 && pid == alias {
                continue;
            }
            if is_default_cap && ((alias == "P" && pid == "1") || (alias == "N" && pid == "2")) {
                continue;
            }
            if !is_valid_pin_kwarg_key(pid) {
                continue;
            }
            if !comp.pads.iter().any(|p| p.id == *pid) {
                continue;
            }
            pairs.push((pid.as_str(), alias.as_str()));
        }
    }
    tracera_core::compact_sort(&mut pairs);
    pairs.dedup();
    // Group contiguous runs by pid (same sorted order as BTreeMap<&str, Vec<&str>>)
    let mut groups: Vec<(&str, Vec<&str>)> = Vec::new();
    for (pid, alias) in pairs {
        if let Some(last) = groups.last_mut() {
            if last.0 == pid {
                last.1.push(alias);
                continue;
            }
        }
        groups.push((pid, vec![alias]));
    }
    let max_rounds = groups.iter().map(|(_, v)| v.len()).max().unwrap_or(0);
    for round in 0..max_rounds {
        let mut entries = Vec::new();
        for (pid, aliases) in &groups {
            if let Some(&alias) = aliases.get(round) {
                entries.push(format!("{}=\"{}\"", pid, escape_str(alias)));
            }
        }
        if !entries.is_empty() {
            let _ = write!(out, " | pins({})", entries.join(", "));
        }
    }
}

/// Emit either a trivial builtin (`hole`, `fiducial`, `res`, `cap`) when geometry matches
/// Tracera's exact generator, or `custom_footprint(...)` preserving exact pads & courtyard.
fn emit_component_ctor(
    comp: &Component,
    rules: &DesignRules,
    ox: i64,
    oy: i64,
) -> CtorEmit {
    // 1. Trivial single-pad fiducial
    if comp.mount_type == MountType::Mech && comp.pads.len() == 1 {
        let fid_ref = fiducial(rules);
        if pads_match_close(&comp.pads, &fid_ref.pads)
            && comp.pads[0].mask_expansion_nm == fid_ref.pads[0].mask_expansion_nm
            && !comp.allow_edge_overhang
        {
            return CtorEmit {
                expr: format!(
                    "fiducial(at=({}, {}))",
                    fmt_mm(comp.pos.x - ox),
                    fmt_mm(comp.pos.y - oy)
                ),
                already_has_val: comp.value == "FID",
                already_has_at: true,
                implicit_nc_1: true,
                is_default_cap: false,
            };
        }
    }

    // 2. Trivial single-pad round hole (NPTH or PTH)
    if comp.mount_type == MountType::Mech && comp.pads.len() == 1 {
        let p = &comp.pads[0];
        if p.id == "1"
            && p.pos == Pt::new(0, 0)
            && p.slot_nm.is_none()
            && p.drill_nm >= 300_000
            && p.drill_nm <= 50_000_000
            && matches!(p.hole_type, HoleType::Npth | HoleType::Pth)
            && !comp.allow_edge_overhang
        {
            let plated = p.hole_type == HoleType::Pth;
            if let Ok(href) = hole(p.drill_nm, plated, rules) {
                if !plated || (p.size == href.pads[0].size && p.thermal_relief == href.pads[0].thermal_relief) {
                    return CtorEmit {
                        expr: format!("hole({}, plated={})", fmt_mm(p.drill_nm), plated),
                        already_has_val: comp.value.is_empty(),
                        already_has_at: false,
                        implicit_nc_1: !plated,
                        is_default_cap: false,
                    };
                }
            }
        }
    }

    // 3. Trivial 2-pad SMD resistor or capacitor matching Tracera's exact standard package
    if comp.mount_type == MountType::Smd && comp.pads.len() == 2 && !comp.allow_edge_overhang {
        let fp_up = comp.footprint_name.to_ascii_uppercase();
        let kind = if fp_up.starts_with("RES_") || fp_up.starts_with("R_") {
            Some("res")
        } else if fp_up.starts_with("CAP_") || fp_up.starts_with("C_") {
            Some("cap")
        } else {
            None
        };
        if let Some(k) = kind {
            for pkg in ["0402", "0603", "0805", "1206", "1210", "2512"] {
                if fp_up.contains(pkg) {
                    if let Ok(ref_c) = smd_chip(k, pkg, &comp.value, rules) {
                        if pads_match_close(&comp.pads, &ref_c.pads)
                            && rects_close(comp.courtyard, ref_c.courtyard)
                        {
                            return CtorEmit {
                                expr: format!(
                                    "{}(\"{}\", \"{}\")",
                                    k,
                                    pkg,
                                    escape_str(&comp.value)
                                ),
                                already_has_val: true,
                                already_has_at: false,
                                implicit_nc_1: false,
                                is_default_cap: k == "cap",
                            };
                        }
                    }
                }
            }
        }
    }

    // 4. Exact lossless `custom_footprint(...)`
    let pad_strs: Vec<String> = comp.pads.iter().map(emit_custom_pad).collect();
    let mount_s = match comp.mount_type {
        MountType::Smd => "smd",
        MountType::Tht => "tht",
        MountType::Mech => "mech",
    };
    let mut args = vec![
        format!("\"{}\"", escape_str(&comp.footprint_name)),
        format!("pads=[{}]", pad_strs.join(", ")),
        format!(
            "body=({}, {}, {}, {})",
            fmt_mm(comp.body.min_x),
            fmt_mm(comp.body.min_y),
            fmt_mm(comp.body.max_x),
            fmt_mm(comp.body.max_y),
        ),
        {
            let r = |r: &RectNm| {
                format!("({}, {}, {}, {})", fmt_mm(r.min_x), fmt_mm(r.min_y), fmt_mm(r.max_x), fmt_mm(r.max_y))
            };
            if comp.courtyard_extra.is_empty() {
                format!("courtyard={}", r(&comp.courtyard))
            } else {
                let all: Vec<String> =
                    std::iter::once(&comp.courtyard).chain(comp.courtyard_extra.iter()).map(r).collect();
                format!("courtyard=[{}]", all.join(", "))
            }
        },
        format!("mount=\"{}\"", mount_s),
    ];
    if comp.allow_edge_overhang {
        args.push("overhang=true".to_string());
    }
    CtorEmit {
        expr: format!("custom_footprint({})", args.join(", ")),
        already_has_val: false,
        already_has_at: false,
        implicit_nc_1: false,
        is_default_cap: false,
    }
}

fn emit_custom_pad(p: &Pad) -> String {
    let mut args = vec![
        format!("\"{}\"", escape_str(&p.id)),
        format!("at=({}, {})", fmt_mm(p.pos.x), fmt_mm(p.pos.y)),
        format!("size=({}, {})", fmt_mm(p.size.0), fmt_mm(p.size.1)),
    ];
    let rot = norm_mdeg(p.rot_mdeg);
    if rot != 0 {
        args.push(format!("rot={}", fmt_deg(rot)));
    }
    match p.shape {
        PadShape::Rect => {}
        PadShape::Circle => args.push("shape=\"circle\"".to_string()),
        PadShape::Obround => args.push("shape=\"oval\"".to_string()),
        PadShape::RoundedRect { radius_nm } => {
            args.push("shape=\"roundrect\"".to_string());
            args.push(format!("r={}", fmt_mm(radius_nm)));
        }
    }
    match p.hole_type {
        HoleType::None => {}
        HoleType::Pth => {
            args.push("hole=\"pth\"".to_string());
            if p.drill_nm > 0 {
                args.push(format!("drill={}", fmt_mm(p.drill_nm)));
            }
            if let Some((sx, sy)) = p.slot_nm {
                args.push(format!("slot=({}, {})", fmt_mm(sx), fmt_mm(sy)));
            }
        }
        HoleType::Npth => {
            args.push("hole=\"npth\"".to_string());
            if p.drill_nm > 0 {
                args.push(format!("drill={}", fmt_mm(p.drill_nm)));
            }
            if let Some((sx, sy)) = p.slot_nm {
                args.push(format!("slot=({}, {})", fmt_mm(sx), fmt_mm(sy)));
            }
        }
    }
    if let Some(m) = p.mask_expansion_nm {
        args.push(format!("mask={}", fmt_mm(m)));
    }
    if !p.thermal_relief && p.hole_type != HoleType::Npth {
        args.push("thermal=false".to_string());
    }
    if p.hole_type == HoleType::None {
        if p.paste_apertures.is_empty() {
            args.push("paste=false".to_string());
        } else {
            let is_default_paste = p.paste_apertures.len() == 1
                && p.paste_apertures[0].center() == Pt::new(0, 0)
                && (p.paste_apertures[0].width() - p.size.0).abs() <= 2_000
                && (p.paste_apertures[0].height() - p.size.1).abs() <= 2_000;
            if !is_default_paste {
                let aps: Vec<String> = p
                    .paste_apertures
                    .iter()
                    .map(|r| {
                        format!(
                            "({}, {}, {}, {})",
                            fmt_mm(r.min_x),
                            fmt_mm(r.min_y),
                            fmt_mm(r.max_x),
                            fmt_mm(r.max_y),
                        )
                    })
                    .collect();
                args.push(format!("paste_apertures=[{}]", aps.join(", ")));
            }
        }
    }
    format!("pad({})", args.join(", "))
}

fn pads_match_close(a: &[Pad], b: &[Pad]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    a.iter().zip(b.iter()).all(|(pa, pb)| {
        pa.id == pb.id
            && (pa.pos.x - pb.pos.x).abs() <= 10_000
            && (pa.pos.y - pb.pos.y).abs() <= 10_000
            && (pa.size.0 - pb.size.0).abs() <= 10_000
            && (pa.size.1 - pb.size.1).abs() <= 10_000
            && norm_mdeg(pa.rot_mdeg) == norm_mdeg(pb.rot_mdeg)
            && pa.hole_type == pb.hole_type
            && pa.shape == pb.shape
            && (pa.drill_nm - pb.drill_nm).abs() <= 10_000
            && pa.slot_nm == pb.slot_nm
            && pa.thermal_relief == pb.thermal_relief
    })
}

fn rects_close(a: tracera_core::RectNm, b: tracera_core::RectNm) -> bool {
    (a.min_x - b.min_x).abs() <= 20_000
        && (a.min_y - b.min_y).abs() <= 20_000
        && (a.max_x - b.max_x).abs() <= 20_000
        && (a.max_y - b.max_y).abs() <= 20_000
}

/// Greedily chain unordered segments sharing endpoints into contiguous polylines.
fn chain_segments(segs: &[(Pt, Pt)]) -> Vec<Vec<Pt>> {
    let mut used = vec![false; segs.len()];
    let mut chains = Vec::new();
    for start in 0..segs.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut chain = vec![segs[start].0, segs[start].1];
        // Extend forward from tail
        loop {
            let tail = *chain.last().unwrap();
            let mut found = None;
            for (i, &(a, b)) in segs.iter().enumerate() {
                if used[i] {
                    continue;
                }
                if a == tail {
                    found = Some((i, b));
                    break;
                } else if b == tail {
                    found = Some((i, a));
                    break;
                }
            }
            if let Some((idx, next_pt)) = found {
                used[idx] = true;
                chain.push(next_pt);
            } else {
                break;
            }
        }
        // Extend backward from head
        loop {
            let head = chain[0];
            let mut found = None;
            for (i, &(a, b)) in segs.iter().enumerate() {
                if used[i] {
                    continue;
                }
                if b == head {
                    found = Some((i, a));
                    break;
                } else if a == head {
                    found = Some((i, b));
                    break;
                }
            }
            if let Some((idx, prev_pt)) = found {
                used[idx] = true;
                chain.insert(0, prev_pt);
            } else {
                break;
            }
        }
        chains.push(chain);
    }
    chains
}

fn split_chain(chain: &[Pt], max_pts: usize) -> Vec<&[Pt]> {
    if chain.len() <= max_pts {
        return vec![chain];
    }
    let mut out = Vec::new();
    let mut start = 0usize;
    while start + 1 < chain.len() {
        let end = (start + max_pts).min(chain.len());
        out.push(&chain[start..end]);
        if end == chain.len() {
            break;
        }
        start = end - 1; // Overlap shared endpoint so connectivity is preserved
    }
    out
}

fn is_valid_ident(s: &str) -> bool {
    if s.is_empty() || matches!(s, "def" | "true" | "false") {
        return false;
    }
    let mut chars = s.chars();
    let first = chars.next().unwrap();
    if !(first.is_ascii_alphabetic() || first == '_') {
        return false;
    }
    chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
}

fn make_dsl_var(refdes: &str, used: &mut BTreeSet<String>) -> String {
    if is_valid_ident(refdes) && !used.contains(refdes) {
        used.insert(refdes.to_string());
        return refdes.to_string();
    }
    let mut base = String::from("C_");
    for c in refdes.chars() {
        if c.is_ascii_alphanumeric() || c == '_' {
            base.push(c);
        } else {
            base.push('_');
        }
    }
    let mut cand = base.clone();
    let mut idx = 2usize;
    while used.contains(&cand) || !is_valid_ident(&cand) {
        cand = format!("{}_{}", base, idx);
        idx += 1;
    }
    used.insert(cand.clone());
    cand
}

fn is_valid_pin_kwarg_key(pad_id: &str) -> bool {
    let is_canonical_int = pad_id == "0"
        || (!pad_id.is_empty()
            && !pad_id.starts_with('0')
            && pad_id.chars().all(|c| c.is_ascii_digit())
            && pad_id.parse::<i64>().is_ok());
    is_canonical_int || is_valid_ident(pad_id)
}

fn format_pad_ref(var: &str, pad_id: &str) -> String {
    if is_valid_pin_kwarg_key(pad_id) {
        format!("{}.{}", var, pad_id)
    } else {
        format!("{}[\"{}\"]", var, escape_str(pad_id))
    }
}

fn fmt_milli(milli: i64) -> String {
    let neg = milli < 0;
    let abs = milli.unsigned_abs();
    let whole = abs / 1000;
    let frac = abs % 1000;
    let sign = if neg { "-" } else { "" };
    if frac == 0 {
        format!("{}{}", sign, whole)
    } else {
        let f = format!("{:03}", frac);
        format!("{}{}.{}", sign, whole, f.trim_end_matches('0'))
    }
}

fn fmt_mm(nm: i64) -> String {
    let s = fmt_nm_mm(nm, 6);
    if s.contains('.') {
        let trimmed = s.trim_end_matches('0').trim_end_matches('.');
        if trimmed.is_empty() || trimmed == "-" {
            "0".to_string()
        } else {
            trimmed.to_string()
        }
    } else {
        s
    }
}

fn fmt_deg(mdeg: i32) -> String {
    let m = norm_mdeg(mdeg);
    if m % 1000 == 0 {
        format!("{}", m / 1000)
    } else {
        let s = format!("{}.{:03}", m / 1000, m % 1000);
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    }
}

fn fmt_ratio_pct(pct: u16) -> String {
    let whole = pct / 100;
    let frac = pct % 100;
    if frac == 0 {
        format!("{}", whole)
    } else if frac.is_multiple_of(10) {
        format!("{}.{}", whole, frac / 10)
    } else {
        format!("{}.{:02}", whole, frac)
    }
}

fn escape_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            _ => out.push(c),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use tracera_core::{
        BoardOutline, CopperOrigin, Net, NetClass, PadRef, PanelConfig, PanelStyle, PinType,
        PlaneIntent, RectNm, Via, NM_PER_MM,
    };

    #[test]
    fn test_decompile_4l_bounded_pours_panelize_leading_zero_zero_pad_origin_and_tenting() {
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_4l_3313());
        // Non-zero origin polygon starting at (10, 20) mm
        let poly = vec![
            Pt::new(10 * NM_PER_MM, 20 * NM_PER_MM),
            Pt::new(40 * NM_PER_MM, 20 * NM_PER_MM),
            Pt::new(40 * NM_PER_MM, 40 * NM_PER_MM),
            Pt::new(20 * NM_PER_MM, 40 * NM_PER_MM),
            Pt::new(10 * NM_PER_MM, 30 * NM_PER_MM),
        ];
        st.outline = Some(Arc::new(BoardOutline {
            width_nm: 30 * NM_PER_MM,
            height_nm: 20 * NM_PER_MM,
            corner_radius_nm: 0,
            outer: poly,
            cutouts: Vec::new(),
            thickness_nm: 1_600_000,
            copper_oz: 1,
            layer_count: 4,
            stackup: StackupKind::Jlc04161h3313,
            vscore_lines: Vec::new(),
        }));
        // Component with leading-zero pad "01" and "0" placed at (15, 25) mm -> shifted to (5, 5)
        let comp = Component {
            refdes: "J1".into(),
            footprint_name: "Conn_2".into(),
            value: "HDR".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(15 * NM_PER_MM, 25 * NM_PER_MM),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 4 * NM_PER_MM, 2 * NM_PER_MM),
            body: RectNm::from_center_size(Pt::new(0, 0), 3 * NM_PER_MM, 1_500_000),
            pads: vec![
                Pad {
                    id: "01".into(),
                    pos: Pt::new(-NM_PER_MM, 0),
                    size: (800_000, 800_000),
                    rot_mdeg: 0,
                    shape: PadShape::Rect,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: vec![],
                    pin_type: PinType::Passive,
                    thermal_relief: true,
                    fine_pitch: false,
                },
                Pad {
                    id: "0".into(),
                    pos: Pt::new(NM_PER_MM, 0),
                    size: (800_000, 800_000),
                    rot_mdeg: 0,
                    shape: PadShape::Rect,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: vec![],
                    pin_type: PinType::Passive,
                    thermal_relief: true,
                    fine_pitch: false,
                },
            ],
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        };
        // 0-pad mechanical logo footprint must be skipped
        let mut logo = comp.clone();
        logo.refdes = "LOGO1".into();
        logo.mount_type = MountType::Mech;
        logo.pads.clear();
        Arc::make_mut(&mut st.components).insert("J1".into(), comp);
        Arc::make_mut(&mut st.components).insert("LOGO1".into(), logo);

        Arc::make_mut(&mut st.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("J1", "01"), PadRef::new("J1", "0")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::In1,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: Some(RectNm::new(
                11 * NM_PER_MM,
                21 * NM_PER_MM,
                25 * NM_PER_MM,
                35 * NM_PER_MM,
            )),
            polygon: Vec::new(),
        });
        Arc::make_mut(&mut st.vias).push(Via {
            pos: Pt::new(20 * NM_PER_MM, 25 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "GND".into(),
            origin: CopperOrigin::Manual(None),
            tented_top: false,
            tented_bottom: true,
            locked: true,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
        });
        st.panel = Some(PanelConfig {
            cols: 2,
            rows: 2,
            rail_nm: 5 * NM_PER_MM,
            gap_nm: 2 * NM_PER_MM,
            style: PanelStyle::MouseBite,
        });

        let trc = decompile_board_to_trc(&st);
        assert!(trc.contains("layers=4, stackup=\"3313\""), "must emit 4L stackup: {}", trc);
        assert!(!trc.contains("LOGO1"), "0-pad mechanical footprint must be skipped");
        assert!(trc.contains("J1[\"01\"]"), "leading-zero pad ID must use bracket notation");
        assert!(trc.contains("J1.0"), "canonical '0' pad ID may use dot notation");
        assert!(trc.contains("at(5, 5)"), "component pos must shift by board origin");
        assert!(trc.contains("rect=(1, 1, 15, 15)"), "bounded pour rect must shift by origin");
        assert!(
            trc.contains("via(10, 5, drill=0.3, dia=0.6, tented_top=false, tented_bottom=true)"),
            "asymmetric via tenting and origin shift must be preserved: {}",
            trc
        );
        assert!(
            trc.contains("panelize(cols=2, rows=2, rail=5, gap=2, style=\"mousebite\")"),
            "panelize config must be emitted"
        );
    }

    #[test]
    fn test_decompile_circuit_only_pins_rating_group_and_netclass_voltage_current() {
        let mut st = BoardState::new();
        assert!(st.outline.is_none());

        // Standard cap with default P/N aliases + rating + group at (0, 0)
        let mut c1 = smd_chip("cap", "0603", "10uF", &st.rules).unwrap();
        c1.refdes = "C1".into();
        c1.voltage_rating_mv = Some(50_000);
        c1.power_rating_mw = Some(250);
        c1.sch_group = Some("power".into());
        Arc::make_mut(&mut st.components).insert("C1".into(), c1);

        // Custom IC with valid & invalid pad keys in pin_aliases + fractional voltage rating
        let mut u1 = Component {
            refdes: "U1".into(),
            footprint_name: "QFN_Test".into(),
            value: "REG".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: Some(6_300),
            power_rating_mw: None,
            sch_group: Some("reg_stage".into()),
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(0, 0),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 4 * NM_PER_MM, 4 * NM_PER_MM),
            body: RectNm::from_center_size(Pt::new(0, 0), 3 * NM_PER_MM, 3 * NM_PER_MM),
            pads: vec![
                Pad {
                    id: "1".into(),
                    pos: Pt::new(-NM_PER_MM, 0),
                    size: (600_000, 600_000),
                    rot_mdeg: 0,
                    shape: PadShape::Rect,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: vec![],
                    pin_type: PinType::PwrIn,
                    thermal_relief: true,
                    fine_pitch: false,
                },
                Pad {
                    id: "epad".into(),
                    pos: Pt::new(0, 0),
                    size: (1_000_000, 1_000_000),
                    rot_mdeg: 0,
                    shape: PadShape::Rect,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: vec![],
                    pin_type: PinType::PwrIn,
                    thermal_relief: false,
                    fine_pitch: false,
                },
                Pad {
                    id: "01".into(), // leading zero: must NOT be emitted in | pins(...)
                    pos: Pt::new(NM_PER_MM, 0),
                    size: (600_000, 600_000),
                    rot_mdeg: 0,
                    shape: PadShape::Rect,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: vec![],
                    pin_type: PinType::Passive,
                    thermal_relief: true,
                    fine_pitch: false,
                },
                Pad {
                    id: "A-1".into(), // hyphenated: must NOT be emitted in | pins(...)
                    pos: Pt::new(2 * NM_PER_MM, 0),
                    size: (600_000, 600_000),
                    rot_mdeg: 0,
                    shape: PadShape::Rect,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: vec![],
                    pin_type: PinType::Passive,
                    thermal_relief: true,
                    fine_pitch: false,
                },
            ],
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        };
        u1.pin_aliases.insert("VIN".into(), vec!["1".into()]);
        u1.pin_aliases.insert("GND".into(), vec!["epad".into()]);
        u1.pin_aliases.insert("BAD_LZ".into(), vec!["01".into()]);
        u1.pin_aliases.insert("BAD_DASH".into(), vec!["A-1".into()]);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);

        Arc::make_mut(&mut st.nets).insert(
            "VMOT".into(),
            Net {
                name: "VMOT".into(),
                pads: vec![PadRef::new("C1", "1"), PadRef::new("U1", "1")],
                class: NetClass {
                    width_nm: Some(500_000),
                    voltage_mv: Some(24_000),
                    current_ma: Some(2_500),
                    ..NetClass::default()
                },
                power_source: true,
            },
        );

        let trc = decompile_board_to_trc(&st);
        assert!(!trc.contains("board("), "circuit-only mode must omit board(...): {}", trc);
        assert!(!trc.contains("| at(0, 0)"), "circuit-only mode must omit | at(0, 0): {}", trc);
        assert!(
            trc.contains("C1 = cap(\"0603\", \"10uF\") | rating(v=50, mw=250) | group(\"power\")"),
            "cap must emit rating & group and skip default P/N aliases: {}",
            trc
        );
        assert!(!trc.contains("1=\"P\""), "default cap P/N aliases must not be emitted: {}", trc);
        assert!(
            trc.contains("| rating(v=6.3) | group(\"reg_stage\") | pins(1=\"VIN\", epad=\"GND\")"),
            "U1 must emit rating, group, and valid-key pins only: {}",
            trc
        );
        assert!(!trc.contains("BAD_LZ"), "leading-zero pad key must be filtered from pins()");
        assert!(!trc.contains("BAD_DASH"), "hyphenated pad key must be filtered from pins()");
        assert!(
            trc.contains("| class(width=0.5, voltage=24, current=2.5)"),
            "NetClass voltage & current must be emitted: {}",
            trc
        );
    }

    #[test]
    fn test_decompile_6l_8l_keepout_mask_spanned_vias_and_height() {
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_6l_2116());
        st.outline = Some(Arc::new(
            BoardOutline::rect(40 * NM_PER_MM, 30 * NM_PER_MM, 1_600_000, 1)
                .with_stackup(6, StackupKind::Jlc06161h2116),
        ));
        let mut r1 = smd_chip("res", "0603", "10k", &st.rules).unwrap();
        r1.refdes = "R1".into();
        r1.pos = Pt::new(10 * NM_PER_MM, 15 * NM_PER_MM);
        r1.height_nm = Some(2_500_000);
        r1.model3d = Some(tracera_core::Model3dRef {
            path: "models/res_0603.step".into(),
            offset_nm: (0, 0, 100_000),
            rot_mdeg: (0, 0, 90_000),
        });
        Arc::make_mut(&mut st.components).insert("R1".into(), r1);
        Arc::make_mut(&mut st.diff_pairs).push(tracera_core::DiffPair {
            net_p: "USB_DP".into(),
            net_n: "USB_DN".into(),
            max_skew_nm: 500_000,
            gap_nm: Some(150_000),
            impedance_ohm: Some(90),
        });

        let ko_mask = (1u8 << Layer::In1.idx()) | (1u8 << Layer::In4.idx());
        Arc::make_mut(&mut st.keepouts).push(tracera_core::Keepout {
            label: "ko".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                2 * NM_PER_MM,
                2 * NM_PER_MM,
                6 * NM_PER_MM,
                6 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Mask(ko_mask),
            block_copper: true,
            block_vias: true,
            block_components: false,
            block_pour: true,
            owner_ref: None,
        });
        Arc::make_mut(&mut st.vias).push(Via {
            pos: Pt::new(12 * NM_PER_MM, 15 * NM_PER_MM),
            drill_nm: 100_000,
            outer_dia_nm: 250_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            tented_top: true,
            tented_bottom: true,
            locked: true,
            start_layer: Layer::Top,
            end_layer: Layer::In1,
            kind: ViaKind::Micro,
            filled_capped: true,
        });
        Arc::make_mut(&mut st.vias).push(Via {
            pos: Pt::new(14 * NM_PER_MM, 15 * NM_PER_MM),
            drill_nm: 150_000,
            outer_dia_nm: 350_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            tented_top: true,
            tented_bottom: true,
            locked: true,
            start_layer: Layer::In2,
            end_layer: Layer::In4,
            kind: ViaKind::Buried,
            filled_capped: false,
        });

        let trc = decompile_board_to_trc(&st);
        assert!(trc.contains("rules=\"jlcpcb_6l_2116\", layers=6, stackup=\"6l_2116\""), "{}", trc);
        assert!(trc.contains("layers=[\"in1\", \"in4\"]"), "{}", trc);
        assert!(trc.contains("| height(2.5)"), "{}", trc);
        assert!(
            trc.contains("| model3d(\"models/res_0603.step\", offset=[0, 0, 0.1], rot=[0, 0, 90])"),
            "{}",
            trc
        );
        assert!(
            trc.contains("diff_pair(\"USB_DP\", \"USB_DN\", max_skew=0.5, gap=0.15, impedance=90)"),
            "{}",
            trc
        );
        assert!(
            trc.contains("route(\"SIG\", layer=\"top\", pts=[via(12, 15, drill=0.1, dia=0.25, span=(\"top\", \"in1\"), kind=\"micro\", filled_capped=true)], lock=true)"),
            "{}",
            trc
        );
        assert!(
            trc.contains("route(\"SIG\", layer=\"in2\", pts=[via(14, 15, drill=0.15, dia=0.35, span=(\"in2\", \"in4\"), kind=\"buried\")], lock=true)"),
            "{}",
            trc
        );
    }

    #[test]
    fn test_r2_a3_decompile_preserves_multipad_self_alias() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            20 * NM_PER_MM,
            20 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let mk_pad = |id: &str, x: i64| Pad {
            id: id.into(),
            pos: Pt::new(x, 0),
            size: (600_000, 600_000),
            rot_mdeg: 0,
            shape: PadShape::Rect,
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![],
            pin_type: PinType::Passive,
            thermal_relief: true,
            fine_pitch: false,
        };
        let mut aliases = BTreeMap::new();
        aliases.insert(
            "S1".into(),
            vec!["S1".into(), "S1_2".into(), "S1_3".into(), "S1_4".into()],
        );
        aliases.insert("SELF".into(), vec!["SELF".into()]);
        let comp = Component {
            refdes: "J_USB".into(),
            footprint_name: "USB_CONN".into(),
            value: String::new(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            rot_mdeg: 0,
            locked: true,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::new(-2_000_000, -1_000_000, 5_000_000, 1_000_000),
            courtyard_extra: Vec::new(),
            body: RectNm::new(-2_000_000, -1_000_000, 5_000_000, 1_000_000),
            pads: vec![
                mk_pad("S1", 0),
                mk_pad("S1_2", 1_000_000),
                mk_pad("S1_3", 2_000_000),
                mk_pad("S1_4", 3_000_000),
                mk_pad("SELF", 4_000_000),
            ],
            pin_aliases: aliases,
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: Vec::new(),
            thermal_vias: Vec::new(),
        };
        Arc::make_mut(&mut st.components).insert("J_USB".into(), comp);
        let trc = decompile_board_to_trc(&st);
        assert!(
            trc.contains("S1=\"S1\""),
            "multi-pad alias S1 -> [S1, S1_2, ...] must keep S1=\"S1\" in pins():\n{}",
            trc
        );
        assert!(trc.contains("S1_2=\"S1\""), "{}", trc);
        assert!(
            !trc.contains("SELF=\"SELF\""),
            "single-pad identity alias must still be omitted:\n{}",
            trc
        );
    }

    #[test]
    fn test_r5_decompile_custom_paste_apertures_and_keepout_owner_name_pour() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            30 * NM_PER_MM,
            30 * NM_PER_MM,
            1_600_000,
            1,
        )));
        Arc::make_mut(&mut st.keepouts).push(tracera_core::Keepout {
            label: "rf_ant".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                2 * NM_PER_MM,
                2 * NM_PER_MM,
                10 * NM_PER_MM,
                10 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Both,
            block_copper: true,
            block_pour: false,
            block_vias: true,
            block_components: true,
            owner_ref: Some("U1".into()),
        });
        Arc::make_mut(&mut st.keepouts).push(tracera_core::Keepout {
            label: "keepout".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                12 * NM_PER_MM,
                2 * NM_PER_MM,
                16 * NM_PER_MM,
                6 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Top,
            block_copper: true,
            block_pour: true,
            block_vias: true,
            block_components: true,
            owner_ref: None,
        });

        let mut epad_apertures = Vec::new();
        for gx in [-1_400_000i64, 0, 1_400_000] {
            for gy in [-1_400_000i64, 0, 1_400_000] {
                epad_apertures.push(RectNm::from_center_size(Pt::new(gx, gy), 900_000, 900_000));
            }
        }
        let mk_pad = |id: &str, x: i64, w: i64, h: i64, paste_apertures: Vec<RectNm>| Pad {
            id: id.into(),
            pos: Pt::new(x, 0),
            size: (w, h),
            rot_mdeg: 0,
            shape: PadShape::Rect,
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures,
            pin_type: PinType::Passive,
            thermal_relief: true,
            fine_pitch: false,
        };
        let comp = Component {
            refdes: "U1".into(),
            footprint_name: "ESP32-S3-WROOM-1".into(),
            value: "ESP32".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM),
            rot_mdeg: 0,
            locked: true,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 10 * NM_PER_MM, 10 * NM_PER_MM),
            courtyard_extra: Vec::new(),
            body: RectNm::from_center_size(Pt::new(0, 0), 8 * NM_PER_MM, 8 * NM_PER_MM),
            pads: vec![
                mk_pad("41", 0, 3_900_000, 3_900_000, epad_apertures),
                mk_pad("1", -3_000_000, 900_000, 900_000, vec![]),
                mk_pad(
                    "2",
                    3_000_000,
                    900_000,
                    900_000,
                    vec![RectNm::from_center_size(Pt::new(0, 0), 900_000, 900_000)],
                ),
            ],
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: Vec::new(),
            thermal_vias: Vec::new(),
        };
        Arc::make_mut(&mut st.components).insert("U1".into(), comp);

        let trc = decompile_board_to_trc(&st);
        assert!(
            trc.contains("name=\"rf_ant\", owner=\"U1\""),
            "keepout must preserve label and owner_ref:\n{}",
            trc
        );
        assert!(
            trc.contains("pour=false"),
            "keepout must emit pour=false when block_pour != block_copper:\n{}",
            trc
        );
        assert!(
            trc.contains("keepout(4, 4, at=(14, 4), layers=\"top\")"),
            "default keepout must omit redundant name/owner/pour:\n{}",
            trc
        );
        assert!(
            trc.contains("paste_apertures=[(-1.85, -1.85, -0.95, -0.95)"),
            "EPAD 41 must emit all 9 custom paste apertures:\n{}",
            trc
        );
        assert!(
            trc.contains("pad(\"1\", at=(-3, 0), size=(0.9, 0.9), paste=false)"),
            "empty paste_apertures must emit paste=false:\n{}",
            trc
        );
        assert!(
            trc.contains("pad(\"2\", at=(3, 0), size=(0.9, 0.9))"),
            "default full-pad paste must omit paste and paste_apertures:\n{}",
            trc
        );
    }
}
