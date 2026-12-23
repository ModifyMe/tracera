//! Dimensioned XML-escaped SVG fab & assembly blueprint (§6).

use std::fmt::Write;
use tracera_core::{
    expand_panel, fmt_nm_mm, local_to_board, norm_mdeg, BoardState, CoreError, HoleType, Layer,
    MountType, PadShape, Pt, SilkLabel, SilkPrimitive, VerifyReport, NM_PER_MM,
};

fn resolve_labels(state: &BoardState) -> Vec<SilkLabel> {
    let has_non_mech = state
        .components
        .values()
        .any(|c| c.mount_type != MountType::Mech);
    let has_auto = state.labels.iter().any(|l| l.auto_refdes.is_some());
    if has_non_mech && !has_auto {
        let mut tmp = state.clone();
        tracera_core::refresh_auto_refdes(&mut tmp);
        tmp.labels.as_ref().clone()
    } else {
        state.labels.as_ref().clone()
    }
}

use crate::png::RenderView;

struct SvgPanelOpts<'a> {
    draw_layers: &'a [Layer],
    show_top_comps: bool,
    show_bot_comps: bool,
    show_silk: bool,
    mirror_x: bool,
    is_combined: bool,
    panel_title: Option<&'a str>,
    panel_x: f64,
    panel_y: f64,
    panel_w: f64,
    panel_h: f64,
}

#[allow(clippy::too_many_arguments)]
fn draw_svg_board_panel(
    s: &mut String,
    state: &BoardState,
    report: Option<&VerifyReport>,
    all_vias: &[tracera_core::Via],
    labels: &[SilkLabel],
    opts: &SvgPanelOpts<'_>,
) {
    let outline = state.outline.as_ref().unwrap();
    let bb = outline.bbox();
    let lc = state.layer_count();
    let w_mm = (bb.width() as f64) / (NM_PER_MM as f64);
    let h_mm = (bb.height() as f64) / (NM_PER_MM as f64);
    let scale = (opts.panel_w / (w_mm + 8.0)).min(opts.panel_h / (h_mm + 8.0));
    let ox = opts.panel_x + (opts.panel_w - w_mm * scale) * 0.5;
    let oy = opts.panel_y + (opts.panel_h - h_mm * scale) * 0.5;

    if let Some(title) = opts.panel_title {
        let _ = writeln!(
            s,
            "<text x=\"{:.1}\" y=\"{:.1}\" fill=\"#cbd5e1\" font-family=\"monospace\" font-size=\"13\" font-weight=\"bold\" text-anchor=\"middle\">{}</text>",
            opts.panel_x + opts.panel_w * 0.5,
            opts.panel_y - 10.0,
            xml_escape(title)
        );
    }

    let map = |p: Pt| -> (f64, f64) {
        let x = if opts.mirror_x {
            ox + ((bb.max_x - p.x) as f64 / NM_PER_MM as f64) * scale
        } else {
            ox + ((p.x - bb.min_x) as f64 / NM_PER_MM as f64) * scale
        };
        let y = oy + ((bb.max_y - p.y) as f64 / NM_PER_MM as f64) * scale;
        (x, y)
    };

    // Board outline
    let mut pts_str = String::new();
    for p in &outline.outer {
        let (x, y) = map(*p);
        let _ = write!(pts_str, "{:.2},{:.2} ", x, y);
    }
    let _ = writeln!(
        s,
        "<polygon points=\"{}\" fill=\"#103824\" stroke=\"#d8e848\" stroke-width=\"1.8\"/>",
        pts_str.trim()
    );
    for cut in &outline.cutouts {
        let mut cpts = String::new();
        for p in cut {
            let (x, y) = map(*p);
            let _ = write!(cpts, "{:.2},{:.2} ", x, y);
        }
        let _ = writeln!(
            s,
            "<polygon points=\"{}\" fill=\"#0f1218\" stroke=\"#d8e848\" stroke-width=\"1.4\"/>",
            cpts.trim()
        );
    }
    for &(a, b) in &outline.vscore_lines {
        let (x1, y1) = map(a);
        let (x2, y2) = map(b);
        let _ = writeln!(
            s,
            "<line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"#facc15\" stroke-width=\"1.2\" stroke-dasharray=\"6,4\"/>",
            x1, y1, x2, y2
        );
    }

    let layer_fill_col = |layer: Layer| match layer {
        Layer::Top => "#dc2626",
        Layer::In1 => "#14b8a6",
        Layer::In2 => "#f59e0b",
        Layer::In3 => "#a855f7",
        Layer::In4 => "#ec4899",
        Layer::In5 => "#84cc16",
        Layer::In6 => "#38bdf8",
        Layer::Bottom => "#2563eb",
    };
    let layer_trk_col = |layer: Layer| match layer {
        Layer::Top => "#e44c48",
        Layer::In1 => "#2dd4bf",
        Layer::In2 => "#fbbf24",
        Layer::In3 => "#c084fc",
        Layer::In4 => "#f472b6",
        Layer::In5 => "#a3e635",
        Layer::In6 => "#7dd3fc",
        Layer::Bottom => "#3b82f6",
    };

    // Copper pours
    for &layer in opts.draw_layers.iter().rev() {
        let fill_col = layer_fill_col(layer);
        let spoke_col = layer_trk_col(layer);
        for pour in state.pours.iter().filter(|p| p.layer == layer) {
            for shape in &pour.shapes {
                if shape.outer.len() < 3 {
                    continue;
                }
                let mut d = String::new();
                for (i, p) in shape.outer.iter().enumerate() {
                    let (x, y) = map(*p);
                    if i == 0 {
                        let _ = write!(d, "M{:.2},{:.2}", x, y);
                    } else {
                        let _ = write!(d, " L{:.2},{:.2}", x, y);
                    }
                }
                d.push_str(" Z");
                for hole in &shape.holes {
                    if hole.len() < 3 {
                        continue;
                    }
                    for (i, p) in hole.iter().enumerate() {
                        let (x, y) = map(*p);
                        if i == 0 {
                            let _ = write!(d, " M{:.2},{:.2}", x, y);
                        } else {
                            let _ = write!(d, " L{:.2},{:.2}", x, y);
                        }
                    }
                    d.push_str(" Z");
                }
                let _ = writeln!(
                    s,
                    "<path d=\"{}\" fill=\"{}\" fill-opacity=\"0.28\" fill-rule=\"evenodd\"/>",
                    d, fill_col
                );
            }
            for sp in &pour.spokes {
                if sp.layer != layer {
                    continue;
                }
                let (x1, y1) = map(sp.a);
                let (x2, y2) = map(sp.b);
                let sw = ((sp.width_nm as f64 / NM_PER_MM as f64) * scale).max(1.0);
                let _ = writeln!(
                    s,
                    "<line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"{}\" stroke-width=\"{:.2}\" stroke-linecap=\"round\" opacity=\"0.85\"/>",
                    x1, y1, x2, y2, spoke_col, sw
                );
            }
        }
    }

    // Drilled-junction teardrops
    for &layer in opts.draw_layers.iter().rev() {
        let col = layer_trk_col(layer);
        for td in state.teardrops.iter().filter(|t| t.layer == layer) {
            let mut tpts = String::new();
            for p in &td.poly {
                let (x, y) = map(*p);
                let _ = write!(tpts, "{:.2},{:.2} ", x, y);
            }
            let _ = writeln!(
                s,
                "<polygon points=\"{}\" fill=\"{}\" opacity=\"0.85\"/>",
                tpts.trim(),
                col
            );
        }
    }

    // Copper tracks
    for &layer in opts.draw_layers.iter().rev() {
        let col = layer_trk_col(layer);
        for trk in state.tracks.iter().filter(|t| t.layer == layer) {
            let (x1, y1) = map(trk.a);
            let (x2, y2) = map(trk.b);
            let sw = ((trk.width_nm as f64 / NM_PER_MM as f64) * scale).max(1.0);
            let _ = writeln!(
                s,
                "<line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"{}\" stroke-width=\"{:.2}\" stroke-linecap=\"round\" opacity=\"0.85\"/>",
                x1, y1, x2, y2, col, sw
            );
        }
    }

    // Vias spanning at least one visible layer
    for v in all_vias {
        if !opts.draw_layers.iter().any(|&l| v.spans_layer(l, lc)) {
            continue;
        }
        let (vx, vy) = map(v.pos);
        let r_od = ((v.outer_dia_nm as f64 / NM_PER_MM as f64) * scale * 0.5).max(1.4);
        let r_dr = ((v.drill_nm as f64 / NM_PER_MM as f64) * scale * 0.5).max(0.7);
        let _ = writeln!(
            s,
            "<circle cx=\"{:.2}\" cy=\"{:.2}\" r=\"{:.2}\" fill=\"#34d399\" stroke=\"#065f46\" stroke-width=\"0.5\"/>",
            vx, vy, r_od
        );
        let _ = writeln!(
            s,
            "<circle cx=\"{:.2}\" cy=\"{:.2}\" r=\"{:.2}\" fill=\"#0f1218\"/>",
            vx, vy, r_dr
        );
    }

    // Components: body, pads, drills/slots, footprint silkscreen
    for comp in state.components.values() {
        let comp_on_visible_side =
            (comp.side == Layer::Top && opts.show_top_comps)
                || (comp.side == Layer::Bottom && opts.show_bot_comps);
        let is_bot_comp = comp.side == Layer::Bottom;

        if comp_on_visible_side {
            let corners = comp.world_body_oriented().corners();
            let mut bpts = String::new();
            for p in corners {
                let (x, y) = map(p);
                let _ = write!(bpts, "{:.2},{:.2} ", x, y);
            }
            let (body_stroke, body_dash) = if is_bot_comp && opts.is_combined {
                ("#60a5fa", " stroke-dasharray=\"3,2\"")
            } else {
                ("#94a3b8", "")
            };
            let _ = writeln!(
                s,
                "<polygon points=\"{}\" fill=\"#1d2633\" fill-opacity=\"0.65\" stroke=\"{}\" stroke-width=\"0.9\"{}/>",
                bpts.trim(),
                body_stroke,
                body_dash
            );
        }

        for pad in &comp.pads {
            let is_tht = pad.hole_type != HoleType::None;
            if !is_tht && !comp_on_visible_side {
                continue;
            }
            let (px, py) = map(comp.pad_world_pos(pad));
            if pad.has_copper() {
                let pad_col = if !is_tht && is_bot_comp && opts.is_combined {
                    "#60a5fa"
                } else {
                    "#e2c066"
                };
                let pw = (pad.size.0 as f64 / NM_PER_MM as f64) * scale;
                let ph = (pad.size.1 as f64 / NM_PER_MM as f64) * scale;
                let rot_deg = if opts.mirror_x {
                    (comp.pad_world_rot(pad) as f64) / 1000.0
                } else {
                    -(comp.pad_world_rot(pad) as f64) / 1000.0
                };
                match pad.shape {
                    PadShape::Circle if pad.size.0 == pad.size.1 => {
                        let _ = writeln!(
                            s,
                            "<circle cx=\"{:.2}\" cy=\"{:.2}\" r=\"{:.2}\" fill=\"{}\"/>",
                            px, py, pw * 0.5, pad_col
                        );
                    }
                    _ => {
                        let rx = match pad.shape {
                            PadShape::Obround | PadShape::Circle => pw.min(ph) * 0.5,
                            PadShape::RoundedRect { radius_nm } => (radius_nm as f64 / NM_PER_MM as f64) * scale,
                            _ => 0.0,
                        };
                        let _ = writeln!(
                            s,
                            "<rect x=\"{:.2}\" y=\"{:.2}\" width=\"{:.2}\" height=\"{:.2}\" rx=\"{:.2}\" fill=\"{}\" transform=\"rotate({:.1} {:.2} {:.2})\"/>",
                            px - pw * 0.5, py - ph * 0.5, pw, ph, rx, pad_col, rot_deg, px, py
                        );
                    }
                }
            }
            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                if p0 == p1 {
                    let (hx, hy) = map(p0);
                    let dr = ((dia as f64 / NM_PER_MM as f64) * scale * 0.5).max(0.8);
                    let _ = writeln!(
                        s,
                        "<circle cx=\"{:.2}\" cy=\"{:.2}\" r=\"{:.2}\" fill=\"#0f1218\" stroke=\"#cbd5e1\" stroke-width=\"0.6\"/>",
                        hx, hy, dr
                    );
                } else {
                    let (x0, y0) = map(p0);
                    let (x1, y1) = map(p1);
                    let sw = ((dia as f64 / NM_PER_MM as f64) * scale).max(1.4);
                    let _ = writeln!(
                        s,
                        "<line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"#cbd5e1\" stroke-width=\"{:.2}\" stroke-linecap=\"round\"/>",
                        x0, y0, x1, y1, sw + 1.2
                    );
                    let _ = writeln!(
                        s,
                        "<line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"#0f1218\" stroke-width=\"{:.2}\" stroke-linecap=\"round\"/>",
                        x0, y0, x1, y1, sw
                    );
                }
            }
        }

        if opts.show_silk && comp_on_visible_side {
            let silk_col = if is_bot_comp && opts.is_combined {
                "#93c5fd"
            } else {
                "#f8fafc"
            };
            for sp in &comp.silk {
                match *sp {
                    SilkPrimitive::Line { a, b, .. } => {
                        let (x1, y1) = map(local_to_board(a, comp.pos, comp.rot_mdeg, comp.is_bottom()));
                        let (x2, y2) = map(local_to_board(b, comp.pos, comp.rot_mdeg, comp.is_bottom()));
                        let _ = writeln!(
                            s,
                            "<line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"{}\" stroke-width=\"1.0\"/>",
                            x1, y1, x2, y2, silk_col
                        );
                    }
                    SilkPrimitive::Circle {
                        center,
                        radius_nm,
                        width_nm,
                        filled,
                    } => {
                        let (cx, cy) = map(local_to_board(center, comp.pos, comp.rot_mdeg, comp.is_bottom()));
                        let r = ((radius_nm as f64 / NM_PER_MM as f64) * scale).max(1.2);
                        if filled {
                            let _ = writeln!(
                                s,
                                "<circle cx=\"{:.2}\" cy=\"{:.2}\" r=\"{:.2}\" fill=\"{}\"/>",
                                cx, cy, r, silk_col
                            );
                        } else {
                            let sw = ((width_nm as f64 / NM_PER_MM as f64) * scale).max(0.8);
                            let _ = writeln!(
                                s,
                                "<circle cx=\"{:.2}\" cy=\"{:.2}\" r=\"{:.2}\" fill=\"none\" stroke=\"{}\" stroke-width=\"{:.2}\"/>",
                                cx, cy, r, silk_col, sw
                            );
                        }
                    }
                }
            }
        }
    }

    // Hoisted auto-refdes + user silkscreen labels
    if opts.show_silk {
        for lbl in labels {
            let show = (lbl.layer == Layer::Top && opts.show_top_comps)
                || (lbl.layer == Layer::Bottom && opts.show_bot_comps);
            if !show {
                continue;
            }
            let (lx, ly) = map(lbl.pos);
            let fsz = ((lbl.size_nm as f64 / NM_PER_MM as f64) * scale).clamp(7.0, 14.0);
            let col = if lbl.layer == Layer::Top {
                "#ffffff"
            } else if opts.is_combined {
                "#93c5fd"
            } else {
                "#ffffff"
            };
            let rot = norm_mdeg(lbl.rot_mdeg);
            if rot == 0 {
                let _ = writeln!(
                    s,
                    "<text x=\"{:.2}\" y=\"{:.2}\" fill=\"{}\" font-family=\"monospace\" font-size=\"{:.1}\" text-anchor=\"middle\" dominant-baseline=\"central\">{}</text>",
                    lx, ly, col, fsz, xml_escape(&lbl.text)
                );
            } else {
                let rot_deg = if opts.mirror_x {
                    (rot as f64) / 1000.0
                } else {
                    -(rot as f64) / 1000.0
                };
                let _ = writeln!(
                    s,
                    "<text x=\"{:.2}\" y=\"{:.2}\" fill=\"{}\" font-family=\"monospace\" font-size=\"{:.1}\" text-anchor=\"middle\" dominant-baseline=\"central\" transform=\"rotate({:.1} {:.2} {:.2})\">{}</text>",
                    lx, ly, col, fsz, rot_deg, lx, ly, xml_escape(&lbl.text)
                );
            }
        }
    }

    // Ratsnest airwires & DRC markers (if report provided)
    if let Some(rep) = report {
        if opts.is_combined {
            for aw in &rep.airwires {
                let (x1, y1) = map(aw.a);
                let (x2, y2) = map(aw.b);
                let _ = writeln!(
                    s,
                    "<line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"#facc15\" stroke-width=\"0.9\" stroke-dasharray=\"3,3\"/>",
                    x1, y1, x2, y2
                );
            }
        }
        for v in rep.drc_errors.iter().chain(rep.erc_errors.iter()) {
            let layer_ok = opts.is_combined
                || v.layer.is_none_or(|l| opts.draw_layers.contains(&l));
            if !layer_ok {
                continue;
            }
            if let Some(p) = v.pos {
                let (dx, dy) = map(p);
                let _ = writeln!(
                    s,
                    "<circle cx=\"{:.2}\" cy=\"{:.2}\" r=\"6.0\" fill=\"none\" stroke=\"#ff18dc\" stroke-width=\"1.6\"/>",
                    dx, dy
                );
            }
        }
    }

    // Dimension lines (width & height)
    let (bx_a, by0) = map(Pt::new(bb.min_x, bb.min_y));
    let (bx_b, by1) = map(Pt::new(bb.max_x, bb.max_y));
    let bx0 = bx_a.min(bx_b);
    let bx1 = bx_a.max(bx_b);
    let _ = writeln!(
        s,
        "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"#64748b\" stroke-width=\"1\"/>",
        bx0, by0 + 28.0, bx1, by0 + 28.0
    );
    let _ = writeln!(
        s,
        "<text x=\"{:.1}\" y=\"{:.1}\" fill=\"#cbd5e1\" font-family=\"monospace\" font-size=\"12\" text-anchor=\"middle\">{} mm</text>",
        (bx0 + bx1) * 0.5, by0 + 44.0, fmt_nm_mm(bb.width(), 2)
    );
    let _ = writeln!(
        s,
        "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"#64748b\" stroke-width=\"1\"/>",
        bx0 - 28.0, by1, bx0 - 28.0, by0
    );
    let _ = writeln!(
        s,
        "<text x=\"{:.1}\" y=\"{:.1}\" fill=\"#cbd5e1\" font-family=\"monospace\" font-size=\"12\" text-anchor=\"middle\" transform=\"rotate(-90 {:.1} {:.1})\">{} mm</text>",
        bx0 - 38.0, (by0 + by1) * 0.5, bx0 - 38.0, (by0 + by1) * 0.5, fmt_nm_mm(bb.height(), 2)
    );
}

pub fn render_svg_view(
    state: &BoardState,
    report: Option<&VerifyReport>,
    view: RenderView,
) -> Result<String, CoreError> {
    if view == RenderView::Schematic {
        return crate::schematic_svg::render_schematic_svg(state, report);
    }
    let expanded;
    let (state, report) = if state.panel.is_some() {
        expanded = expand_panel(state)?;
        (&expanded, None)
    } else {
        (state, report)
    };
    let outline = state
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::from_str("board(...) required before SVG draw"))?;
    let bb = outline.bbox();

    // Collect deterministic drill summary: (dia_nm, is_plated, is_slot) -> count
    let lc = state.layer_count();
    let all_layers = Layer::all_for_count(lc);
    let mut drill_counts: Vec<((i64, bool, bool), usize)> = Vec::new();
    let mut add_drill = |key: (i64, bool, bool)| {
        if let Some(entry) = drill_counts.iter_mut().find(|(k, _)| *k == key) {
            entry.1 += 1;
        } else {
            drill_counts.push((key, 1));
        }
    };
    let all_vias = state.all_vias();
    for v in &all_vias {
        if v.drill_nm > 0 && all_layers.iter().any(|&l| v.spans_layer(l, lc)) {
            add_drill((v.drill_nm, true, false));
        }
    }
    for comp in state.components.values() {
        for pad in &comp.pads {
            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                let is_plated = pad.hole_type == HoleType::Pth;
                let is_slot = p0 != p1;
                add_drill((dia, is_plated, is_slot));
            }
        }
    }
    tracera_core::compact_sort_by(&mut drill_counts, |a, b| a.0.cmp(&b.0));

    // Non-mechanical parts for sidebar PARTS list
    let parts: Vec<&tracera_core::Component> = state
        .components
        .values()
        .filter(|c| c.mount_type != MountType::Mech)
        .collect();

    let sidebar_needed_h =
        160.0 + (drill_counts.len().max(1) as f64) * 14.0 + 36.0 + (parts.len() as f64) * 15.0 + 30.0;
    let is_both = view == RenderView::Both;
    let canvas_w = if is_both { 1320.0_f64 } else { 1020.0_f64 };
    let canvas_h = sidebar_needed_h.clamp(700.0, 1400.0).ceil();
    let draw_h = (canvas_h - 160.0).max(540.0);

    let view_badge = match view {
        RenderView::Top => " [TOP]",
        RenderView::Bottom => " [BOTTOM MIRRORED]",
        RenderView::Both => " [TOP + BOTTOM]",
        RenderView::Layers => "",
        RenderView::In1 => " [IN1]",
        RenderView::In2 => " [IN2]",
        RenderView::In3 => " [IN3]",
        RenderView::In4 => " [IN4]",
        RenderView::In5 => " [IN5]",
        RenderView::In6 => " [IN6]",
        RenderView::Schematic => "",
    };

    let mut s = String::with_capacity(24_576);
    let _ = writeln!(
        s,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{}\" height=\"{}\" viewBox=\"0 0 {} {}\">",
        canvas_w as u32, canvas_h as u32, canvas_w as u32, canvas_h as u32
    );
    let _ = writeln!(s, "<rect width=\"100%\" height=\"100%\" fill=\"#0f1218\"/>");
    let _ = writeln!(
        s,
        "<text x=\"32\" y=\"36\" fill=\"#e8edf5\" font-family=\"monospace\" font-size=\"18\" font-weight=\"bold\">TRACERA FAB BLUEPRINT{} — {} x {} mm ({}L {})</text>",
        view_badge,
        fmt_nm_mm(bb.width(), 1),
        fmt_nm_mm(bb.height(), 1),
        state.layer_count(),
        xml_escape(&state.rules.name)
    );

    let labels = resolve_labels(state);

    match view {
        RenderView::Top => {
            let layers = [Layer::Top];
            draw_svg_board_panel(
                &mut s,
                state,
                report,
                &all_vias,
                &labels,
                &SvgPanelOpts {
                    draw_layers: &layers,
                    show_top_comps: true,
                    show_bot_comps: false,
                    show_silk: true,
                    mirror_x: false,
                    is_combined: false,
                    panel_title: None,
                    panel_x: 90.0,
                    panel_y: 70.0,
                    panel_w: 620.0,
                    panel_h: draw_h,
                },
            );
        }
        RenderView::Bottom => {
            let layers = [Layer::Bottom];
            draw_svg_board_panel(
                &mut s,
                state,
                report,
                &all_vias,
                &labels,
                &SvgPanelOpts {
                    draw_layers: &layers,
                    show_top_comps: false,
                    show_bot_comps: true,
                    show_silk: true,
                    mirror_x: true,
                    is_combined: false,
                    panel_title: Some("BOTTOM (MIRRORED)"),
                    panel_x: 90.0,
                    panel_y: 78.0,
                    panel_w: 620.0,
                    panel_h: draw_h,
                },
            );
        }
        RenderView::Both => {
            let top_layers = [Layer::Top];
            let bot_layers = [Layer::Bottom];
            draw_svg_board_panel(
                &mut s,
                state,
                report,
                &all_vias,
                &labels,
                &SvgPanelOpts {
                    draw_layers: &top_layers,
                    show_top_comps: true,
                    show_bot_comps: false,
                    show_silk: true,
                    mirror_x: false,
                    is_combined: false,
                    panel_title: Some("TOP"),
                    panel_x: 60.0,
                    panel_y: 82.0,
                    panel_w: 440.0,
                    panel_h: draw_h - 12.0,
                },
            );
            draw_svg_board_panel(
                &mut s,
                state,
                report,
                &all_vias,
                &labels,
                &SvgPanelOpts {
                    draw_layers: &bot_layers,
                    show_top_comps: false,
                    show_bot_comps: true,
                    show_silk: true,
                    mirror_x: true,
                    is_combined: false,
                    panel_title: Some("BOTTOM (MIRRORED)"),
                    panel_x: 560.0,
                    panel_y: 82.0,
                    panel_w: 440.0,
                    panel_h: draw_h - 12.0,
                },
            );
        }
        RenderView::Layers => {
            draw_svg_board_panel(
                &mut s,
                state,
                report,
                &all_vias,
                &labels,
                &SvgPanelOpts {
                    draw_layers: all_layers,
                    show_top_comps: true,
                    show_bot_comps: true,
                    show_silk: true,
                    mirror_x: false,
                    is_combined: true,
                    panel_title: None,
                    panel_x: 90.0,
                    panel_y: 70.0,
                    panel_w: 620.0,
                    panel_h: draw_h,
                },
            );
        }
        RenderView::In1
        | RenderView::In2
        | RenderView::In3
        | RenderView::In4
        | RenderView::In5
        | RenderView::In6 => {
            let layer = match view {
                RenderView::In1 => Layer::In1,
                RenderView::In2 => Layer::In2,
                RenderView::In3 => Layer::In3,
                RenderView::In4 => Layer::In4,
                RenderView::In5 => Layer::In5,
                RenderView::In6 => Layer::In6,
                _ => unreachable!(),
            };
            let layers = [layer];
            draw_svg_board_panel(
                &mut s,
                state,
                report,
                &all_vias,
                &labels,
                &SvgPanelOpts {
                    draw_layers: &layers,
                    show_top_comps: false,
                    show_bot_comps: false,
                    show_silk: false,
                    mirror_x: false,
                    is_combined: false,
                    panel_title: Some(layer.kicad_name()),
                    panel_x: 90.0,
                    panel_y: 78.0,
                    panel_w: 620.0,
                    panel_h: draw_h,
                },
            );
        }
        RenderView::Schematic => unreachable!(),
    }

    // Right-hand Summary, Drill Table & BOM Panel
    let px = if is_both { 1045.0_f64 } else { 745.0_f64 };
    let panel_w = 250.0_f64;
    let panel_h = canvas_h - 100.0;
    let panel_bottom = 60.0 + panel_h;
    let _ = writeln!(
        s,
        "<rect x=\"{}\" y=\"60\" width=\"{}\" height=\"{:.0}\" rx=\"6\" fill=\"#161b24\" stroke=\"#2b3445\"/>",
        px, panel_w, panel_h
    );
    let _ = writeln!(
        s,
        "<text x=\"{}\" y=\"84\" fill=\"#e8edf5\" font-family=\"monospace\" font-size=\"13\" font-weight=\"bold\">SUMMARY</text>",
        px + 14.0
    );
    let mut ty = 104.0_f64;
    let lines = [
        format!("Rules: {}", state.rules.name),
        format!("Size: {}x{} mm", fmt_nm_mm(bb.width(), 1), fmt_nm_mm(bb.height(), 1)),
        format!("Stack: {}L {}mm {}oz", state.layer_count(), fmt_nm_mm(outline.thickness_nm, 1), outline.copper_oz),
        format!("Parts: {}  Nets: {}", state.components.len(), state.nets.len()),
        format!("Tracks: {} mm", fmt_nm_mm(state.total_track_length_nm(), 1)),
        format!("Vias: {}  Pours: {}", all_vias.len(), state.pours.len()),
    ];
    for l in lines {
        let _ = writeln!(
            s,
            "<text x=\"{}\" y=\"{:.0}\" fill=\"#94a3b8\" font-family=\"monospace\" font-size=\"11\">{}</text>",
            px + 14.0, ty, xml_escape(&l)
        );
        ty += 16.0;
    }

    // Compact Drill Summary Table
    ty += 10.0;
    let _ = writeln!(
        s,
        "<text x=\"{}\" y=\"{:.0}\" fill=\"#e8edf5\" font-family=\"monospace\" font-size=\"12\" font-weight=\"bold\">DRILLS</text>",
        px + 14.0, ty
    );
    ty += 16.0;
    if drill_counts.is_empty() {
        let _ = writeln!(
            s,
            "<text x=\"{}\" y=\"{:.0}\" fill=\"#64748b\" font-family=\"monospace\" font-size=\"10\">(none)</text>",
            px + 14.0, ty
        );
        ty += 14.0;
    } else {
        for ((dia, is_plated, is_slot), count) in &drill_counts {
            if ty > panel_bottom - 40.0 {
                break;
            }
            let kind = match (*is_plated, *is_slot) {
                (true, false) => "PTH",
                (true, true) => "PTH SLOT",
                (false, false) => "NPTH",
                (false, true) => "NPTH SLOT",
            };
            let row = format!("{:>5}mm {:<10} x{}", fmt_nm_mm(*dia, 2), kind, count);
            let _ = writeln!(
                s,
                "<text x=\"{}\" y=\"{:.0}\" fill=\"#cbd5e1\" font-family=\"monospace\" font-size=\"10\">{}</text>",
                px + 14.0, ty, xml_escape(&row)
            );
            ty += 14.0;
        }
    }

    // Parts list (shows all parts that fit, or "+N more" if sidebar fills)
    ty += 10.0;
    let _ = writeln!(
        s,
        "<text x=\"{}\" y=\"{:.0}\" fill=\"#e8edf5\" font-family=\"monospace\" font-size=\"12\" font-weight=\"bold\">PARTS ({})</text>",
        px + 14.0, ty, parts.len()
    );
    ty += 16.0;
    for (shown, comp) in parts.iter().enumerate() {
        let remaining_after = parts.len().saturating_sub(shown + 1);
        let reserve_for_more = if remaining_after > 0 { 16.0 } else { 0.0 };
        if ty + reserve_for_more > panel_bottom - 12.0 {
            let rem = parts.len().saturating_sub(shown);
            let _ = writeln!(
                s,
                "<text x=\"{}\" y=\"{:.0}\" fill=\"#94a3b8\" font-family=\"monospace\" font-size=\"10\">+{} more</text>",
                px + 14.0, ty, rem
            );
            break;
        }
        let lcsc = comp.lcsc.as_deref().unwrap_or("-");
        let row = format!("{:<4} {:<10} {}", comp.refdes, comp.value, lcsc);
        let _ = writeln!(
            s,
            "<text x=\"{}\" y=\"{:.0}\" fill=\"#cbd5e1\" font-family=\"monospace\" font-size=\"10\">{}</text>",
            px + 14.0, ty, xml_escape(&row)
        );
        ty += 15.0;
    }

    let _ = writeln!(s, "</svg>");
    Ok(s)
}

pub fn render_svg(state: &BoardState, report: Option<&VerifyReport>) -> Result<String, CoreError> {
    render_svg_view(state, report, RenderView::Layers)
}

fn xml_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            c if c < '\x20' && !matches!(c, '\t' | '\n' | '\r') => out.push(' '),
            _ => out.push(c),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};
    use std::sync::Arc;
    use tracera_core::{BoardOutline, Component, MountType, Pad, PinType, RectNm};

    #[test]
    fn test_r4_svg_renders_nonsquare_circle_pad_as_obround_rect() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            20 * NM_PER_MM,
            20 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let comp = Component {
            refdes: "J1".into(),
            footprint_name: "OBROUND_TEST".into(),
            value: "T".into(),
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
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::new(-2 * NM_PER_MM, -2 * NM_PER_MM, 2 * NM_PER_MM, 2 * NM_PER_MM),
            body: RectNm::new(-2 * NM_PER_MM, -2 * NM_PER_MM, 2 * NM_PER_MM, 2 * NM_PER_MM),
            pads: vec![
                Pad {
                    id: "1".into(),
                    pos: Pt::new(-2 * NM_PER_MM, 0),
                    size: (2_400_000, 1_000_000),
                    rot_mdeg: 0,
                    shape: PadShape::Circle,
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
                    id: "2".into(),
                    pos: Pt::new(2 * NM_PER_MM, 0),
                    size: (1_000_000, 1_000_000),
                    rot_mdeg: 0,
                    shape: PadShape::Circle,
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
            courtyard_extra: vec![],
            thermal_vias: vec![],
        };
        Arc::make_mut(&mut st.components).insert("J1".into(), comp);
        let svg = render_svg(&st, None).unwrap();
        assert_eq!(
            svg.matches("<circle ").count(),
            1,
            "only square Circle pad 2 should emit <circle>, got:\n{}",
            svg
        );
        assert!(
            svg.contains("transform=\"rotate("),
            "non-square Circle pad 1 must emit rounded <rect> with rotate transform:\n{}",
            svg
        );
    }
}
