#![allow(clippy::too_many_arguments, clippy::needless_range_loop)]
//! Zero-GPU 4-channel u8 coverage compositor + pure-Rust PNG encoder (§6).
//! - Analytic 1x SDF max() for pads, slots, tracks, vias, drills, and silkscreen.
//! - Single-pass 4x vertical-subsampled even-odd scanline fill for pour outers+holes.
//! - Single linear RGB composite pass -> PNG Sub filter + miniz_oxide fast deflate.

use miniz_oxide::deflate::compress_to_vec_zlib;
use tracera_core::{
    expand_panel, local_to_board, BoardState, CoreError, KeepoutShape, Layer, MountType, PadShape,
    Pt, RectNm, SilkLabel, SilkPrimitive, VerifyReport, MAX_PNG_BOARD_DIM, MIN_PNG_DIM, NM_PER_MM,
};

use crate::font::{for_each_glyph_stroke_raw, layout_text_segments};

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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RenderView {
    Top,
    Bottom,
    Both,
    Layers,
    In1,
    In2,
    In3,
    In4,
    In5,
    In6,
    Schematic,
}

impl RenderView {
    pub fn parse(s: &str) -> Result<Self, CoreError> {
        match s {
            "top" => Ok(Self::Top),
            "bottom" => Ok(Self::Bottom),
            "both" => Ok(Self::Both),
            "layers" => Ok(Self::Layers),
            "in1" | "In1.Cu" => Ok(Self::In1),
            "in2" | "In2.Cu" => Ok(Self::In2),
            "in3" | "In3.Cu" => Ok(Self::In3),
            "in4" | "In4.Cu" => Ok(Self::In4),
            "in5" | "In5.Cu" => Ok(Self::In5),
            "in6" | "In6.Cu" => Ok(Self::In6),
            "schematic" | "sch" => Ok(Self::Schematic),
            other => Err(CoreError::fmt(format_args!(
                "unknown render view '{}' (expected top|bottom|both|layers|in1|in2|in3|in4|in5|in6|schematic)",
                other
            ))),
        }
    }
}

const INNER_LABELS: [&str; 6] = ["IN1", "IN2", "IN3", "IN4", "IN5", "IN6"];
const INNER_POUR_RGB: [[f32; 3]; 6] = [
    [20.0, 184.0, 166.0],  // In1 teal
    [245.0, 158.0, 11.0],  // In2 amber
    [168.0, 85.0, 247.0],  // In3 violet (#a855f7)
    [236.0, 72.0, 153.0],  // In4 rose (#ec4899)
    [132.0, 204.0, 22.0],  // In5 lime (#84cc16)
    [56.0, 189.0, 248.0],  // In6 sky (#38bdf8)
];
const INNER_TRK_RGB: [[f32; 3]; 6] = [
    [45.0, 212.0, 191.0],  // In1 teal
    [251.0, 191.0, 36.0],  // In2 amber
    [192.0, 132.0, 252.0], // In3 violet
    [244.0, 114.0, 182.0], // In4 rose
    [163.0, 230.0, 53.0],  // In5 lime
    [125.0, 211.0, 252.0], // In6 sky
];

#[inline]
fn inner_slot(layer: Layer) -> Option<usize> {
    match layer {
        Layer::In1 => Some(0),
        Layer::In2 => Some(1),
        Layer::In3 => Some(2),
        Layer::In4 => Some(3),
        Layer::In5 => Some(4),
        Layer::In6 => Some(5),
        _ => None,
    }
}

struct ViewTransform {
    origin_x: f64,
    origin_y: f64,
    px_per_nm: f64,
    w: usize,
    h: usize,
    mirror_x: bool,
    board_max_x: f64,
}

impl ViewTransform {
    fn new(
        view_bb: RectNm,
        board_bb: RectNm,
        w: usize,
        h: usize,
        px_per_nm: f64,
        mirror_x: bool,
    ) -> Self {
        let pad_x = (((w as f64) / px_per_nm - view_bb.width() as f64) * 0.5).max(0.0);
        let pad_y = (((h as f64) / px_per_nm - view_bb.height() as f64) * 0.5).max(0.0);
        let origin_x = if mirror_x {
            (board_bb.max_x as f64 - view_bb.max_x as f64) - pad_x
        } else {
            (view_bb.min_x as f64) - pad_x
        };
        let origin_y = (view_bb.min_y as f64) - pad_y;
        Self {
            origin_x,
            origin_y,
            px_per_nm,
            w,
            h,
            mirror_x,
            board_max_x: board_bb.max_x as f64,
        }
    }

    #[inline]
    fn world_to_px(&self, p: Pt) -> (f64, f64) {
        let wx = if self.mirror_x {
            self.board_max_x - (p.x as f64)
        } else {
            p.x as f64
        };
        let px = (wx - self.origin_x) * self.px_per_nm;
        let py = (self.h as f64 - 1.0) - ((p.y as f64) - self.origin_y) * self.px_per_nm;
        (px, py)
    }

    #[inline]
    fn px_to_world(&self, px: f64, py: f64) -> (f64, f64) {
        let mut wx = px / self.px_per_nm + self.origin_x;
        if self.mirror_x {
            wx = self.board_max_x - wx;
        }
        let wy = ((self.h as f64 - 1.0) - py) / self.px_per_nm + self.origin_y;
        (wx, wy)
    }
}

/// Render the board to a PNG byte buffer.
pub fn render_png(
    state: &BoardState,
    report: Option<&VerifyReport>,
    view: RenderView,
) -> Result<Vec<u8>, CoreError> {
    if view == RenderView::Schematic {
        return crate::schematic_png::render_schematic_png(state, report);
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
        .ok_or_else(|| CoreError::from_str("board(...) required before rendering"))?;

    // Compute world view bounds (include overhanging components + margin)
    let board_bb = outline.bbox();
    let mut view_bb = board_bb;
    for comp in state.components.values() {
        view_bb = view_bb.union(&comp.world_courtyard_bbox());
    }
    let margin = (board_bb.width().max(board_bb.height()) / 12).clamp(2 * NM_PER_MM, 6 * NM_PER_MM);
    view_bb = view_bb.expand(margin);

    // Choose scale (~15 px/mm default, capped at 720 px per panel for Both / 900 px single)
    let vw_mm = (view_bb.width() as f64) / (NM_PER_MM as f64);
    let vh_mm = (view_bb.height() as f64) / (NM_PER_MM as f64);
    let panel_cap = if view == RenderView::Both { 720.0 } else { 900.0 };
    let target_px_mm = 15.0_f64;
    let max_dim_px = (vw_mm.max(vh_mm) * target_px_mm).clamp(MIN_PNG_DIM as f64, panel_cap);
    let scale_px_mm = (max_dim_px / vw_mm.max(vh_mm)).min((MAX_PNG_BOARD_DIM as f64) / vw_mm.max(vh_mm));
    let pw = ((vw_mm * scale_px_mm).round() as usize).clamp(MIN_PNG_DIM as usize, MAX_PNG_BOARD_DIM as usize);
    let ph = ((vh_mm * scale_px_mm).round() as usize).clamp(MIN_PNG_DIM as usize, MAX_PNG_BOARD_DIM as usize);
    let px_per_nm = scale_px_mm / (NM_PER_MM as f64);

    match view {
        RenderView::Top => {
            let rgb = render_realistic_side(state, Layer::Top, view_bb, board_bb, pw, ph, px_per_nm, false);
            Ok(encode_png_rgb(pw as u32, ph as u32, &rgb))
        }
        RenderView::Bottom => {
            let rgb = render_realistic_side(state, Layer::Bottom, view_bb, board_bb, pw, ph, px_per_nm, true);
            Ok(encode_png_rgb(pw as u32, ph as u32, &rgb))
        }
        RenderView::Both => {
            let top = render_realistic_side(state, Layer::Top, view_bb, board_bb, pw, ph, px_per_nm, false);
            let bot = render_realistic_side(state, Layer::Bottom, view_bb, board_bb, pw, ph, px_per_nm, true);
            let gap = 12usize;
            let header_h = 22usize;
            let total_w = pw * 2 + gap;
            let total_h = ph + header_h;
            let mut rgb = vec![24u8; total_w * total_h * 3];
            // Header bar background
            draw_px_rect(&mut rgb, total_w, total_h, 0, 0, total_w, header_h, [20, 22, 26], 1.0);
            draw_px_rect(
                &mut rgb,
                total_w,
                total_h,
                0,
                header_h - 1,
                total_w,
                header_h,
                [48, 52, 62],
                1.0,
            );
            draw_px_text_centered(
                &mut rgb,
                total_w,
                total_h,
                (pw as f64) * 0.5,
                (header_h as f64) * 0.5,
                10.0,
                "TOP",
                [234, 240, 248],
            );
            draw_px_text_centered(
                &mut rgb,
                total_w,
                total_h,
                (pw + gap) as f64 + (pw as f64) * 0.5,
                (header_h as f64) * 0.5,
                10.0,
                "BOTTOM (MIRRORED)",
                [234, 240, 248],
            );
            for y in 0..ph {
                let dst_row = (y + header_h) * total_w * 3;
                let src_row = y * pw * 3;
                rgb[dst_row..dst_row + pw * 3].copy_from_slice(&top[src_row..src_row + pw * 3]);
                let dst2 = dst_row + (pw + gap) * 3;
                rgb[dst2..dst2 + pw * 3].copy_from_slice(&bot[src_row..src_row + pw * 3]);
            }
            Ok(encode_png_rgb(total_w as u32, total_h as u32, &rgb))
        }
        RenderView::Layers => {
            let rgb = render_layers_overlay(state, report, view_bb, board_bb, pw, ph, px_per_nm);
            Ok(encode_png_rgb(pw as u32, ph as u32, &rgb))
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
            let rgb = render_inner_layer(state, layer, report, view_bb, board_bb, pw, ph, px_per_nm);
            Ok(encode_png_rgb(pw as u32, ph as u32, &rgb))
        }
        RenderView::Schematic => crate::schematic_png::render_schematic_png(state, report),
    }
}

fn render_realistic_side(
    state: &BoardState,
    layer: Layer,
    view_bb: RectNm,
    board_bb: RectNm,
    w: usize,
    h: usize,
    px_per_nm: f64,
    mirror_x: bool,
) -> Vec<u8> {
    let tf = ViewTransform::new(view_bb, board_bb, w, h, px_per_nm, mirror_x);

    let n = w * h;
    let mut board_cov = vec![0u8; n];
    let mut copper_cov = vec![0u8; n];
    let mut mask_open = vec![0u8; n];
    let mut silk_cov = vec![0u8; n];
    let mut drill_cov = vec![0u8; n];

    let outline = state.outline.as_ref().unwrap();
    // 1. Board substrate (outer + cutouts via 4x vertical-subsampled even-odd scanline fill)
    let mut board_polys: Vec<&[Pt]> = vec![&outline.outer];
    for c in &outline.cutouts {
        board_polys.push(c);
    }
    fill_polygons_even_odd(&board_polys, &tf, &mut board_cov);

    // 2. Copper pours on this layer (4x subsampled even-odd fill)
    for pour in state.pours.iter().filter(|p| p.layer == layer) {
        for shape in &pour.shapes {
            let mut polys: Vec<&[Pt]> = vec![&shape.outer];
            for hole in &shape.holes {
                polys.push(hole);
            }
            fill_polygons_even_odd(&polys, &tf, &mut copper_cov);
        }
        for spoke in &pour.spokes {
            if spoke.layer == layer {
                draw_capsule_sdf(spoke.a, spoke.b, spoke.width_nm / 2, &tf, &mut copper_cov);
            }
        }
    }

    // 2b. Drilled-junction teardrops on this layer
    for td in state.teardrops.iter().filter(|t| t.layer == layer) {
        let poly: &[Pt] = &td.poly;
        fill_polygons_even_odd(&[poly], &tf, &mut copper_cov);
    }

    // 3. Tracks on this layer
    for trk in state.tracks.iter().filter(|t| t.layer == layer) {
        draw_capsule_sdf(trk.a, trk.b, trk.width_nm / 2, &tf, &mut copper_cov);
    }

    // 4. Vias (all board + thermal vias that span this outer layer)
    let lc = state.layer_count();
    for v in state.all_vias() {
        if !v.spans_layer(layer, lc) {
            continue;
        }
        draw_circle_sdf(v.pos, v.outer_dia_nm / 2, &tf, &mut copper_cov);
        let tented = if layer == Layer::Top {
            v.tented_top
        } else {
            v.tented_bottom
        };
        if !tented {
            let mask_r = v.outer_dia_nm / 2 + state.rules.mask_expansion_nm;
            if mask_r > 0 {
                draw_circle_sdf(v.pos, mask_r, &tf, &mut mask_open);
            }
        }
        draw_circle_sdf(v.pos, v.drill_nm / 2, &tf, &mut drill_cov);
    }

    // 5. Component pads, holes & footprint silkscreen
    for comp in state.components.values() {
        for pad in &comp.pads {
            let center = comp.pad_world_pos(pad);
            let rot = comp.pad_world_rot(pad);
            if pad.occupies_layer(layer, comp.side) {
                let r = match pad.shape {
                    PadShape::Rect => 0,
                    PadShape::RoundedRect { radius_nm } => radius_nm,
                    PadShape::Circle | PadShape::Obround => pad.size.0.min(pad.size.1) / 2,
                };
                draw_oriented_roundrect_sdf(center, pad.size.0, pad.size.1, r, rot, &tf, &mut copper_cov);
                let mexp = pad.mask_expansion_nm.unwrap_or(state.rules.mask_expansion_nm);
                let mw = pad.size.0 + 2 * mexp;
                let mh = pad.size.1 + 2 * mexp;
                if mw > 0 && mh > 0 {
                    draw_oriented_roundrect_sdf(
                        center,
                        mw,
                        mh,
                        (r + mexp).max(0),
                        rot,
                        &tf,
                        &mut mask_open,
                    );
                }
            }
            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                if p0 == p1 {
                    draw_circle_sdf(p0, dia / 2, &tf, &mut drill_cov);
                } else {
                    draw_capsule_sdf(p0, p1, dia / 2, &tf, &mut drill_cov);
                }
            }
        }
        if comp.side == layer {
            for sp in &comp.silk {
                match *sp {
                    SilkPrimitive::Line { a, b, width_nm } => {
                        let wa = local_to_board(a, comp.pos, comp.rot_mdeg, comp.is_bottom());
                        let wb = local_to_board(b, comp.pos, comp.rot_mdeg, comp.is_bottom());
                        draw_capsule_sdf(wa, wb, width_nm / 2, &tf, &mut silk_cov);
                    }
                    SilkPrimitive::Circle {
                        center,
                        radius_nm,
                        width_nm,
                        filled,
                    } => {
                        let wc = local_to_board(center, comp.pos, comp.rot_mdeg, comp.is_bottom());
                        if filled {
                            draw_circle_sdf(wc, radius_nm, &tf, &mut silk_cov);
                        } else {
                            draw_ring_sdf(wc, radius_nm, width_nm / 2, &tf, &mut silk_cov);
                        }
                    }
                }
            }
        }
    }

    // 6. Hoisted auto-refdes + user silkscreen labels (zero < 3 mm clamp panic!)
    let labels = resolve_labels(state);
    for lbl in labels.iter().filter(|l| l.layer == layer) {
        for (a, b) in layout_text_segments(
            &lbl.text,
            lbl.pos,
            lbl.size_nm,
            lbl.rot_mdeg,
            layer == Layer::Bottom,
        ) {
            draw_capsule_sdf(a, b, (lbl.stroke_nm / 2).max(50_000), &tf, &mut silk_cov);
        }
    }

    // 7. Linear single-pass RGB composite (Photorealistic green FR-4 + ENIG gold + white silk)
    let mut rgb = vec![0u8; n * 3];
    for i in 0..n {
        let bg = [26.0_f32, 28.0, 32.0];
        let b_a = board_cov[i] as f32 / 255.0;
        let cu_a = copper_cov[i] as f32 / 255.0;
        let mk_a = mask_open[i] as f32 / 255.0;
        let sk_a = (silk_cov[i] as f32 / 255.0) * (1.0 - mk_a) * b_a;
        let dr_a = drill_cov[i] as f32 / 255.0;

        // Board base: dark green soldermask over bare FR-4, brighter emerald over copper
        let mask_no_cu = [14.0_f32, 74.0, 42.0];
        let mask_over_cu = [28.0_f32, 126.0, 68.0];
        let enig_gold = [226.0_f32, 192.0, 102.0];
        let bare_fr4 = [118.0_f32, 114.0, 86.0];
        let silk_white = [242.0_f32, 244.0, 240.0];
        let hole_dark = [16.0_f32, 18.0, 22.0];

        let mut col = [
            lerp(mask_no_cu[0], mask_over_cu[0], cu_a),
            lerp(mask_no_cu[1], mask_over_cu[1], cu_a),
            lerp(mask_no_cu[2], mask_over_cu[2], cu_a),
        ];
        // Exposed solder mask openings reveal ENIG gold on copper or bare FR-4
        let open_col = [
            lerp(bare_fr4[0], enig_gold[0], cu_a),
            lerp(bare_fr4[1], enig_gold[1], cu_a),
            lerp(bare_fr4[2], enig_gold[2], cu_a),
        ];
        for c in 0..3 {
            col[c] = lerp(col[c], open_col[c], mk_a);
            col[c] = lerp(col[c], silk_white[c], sk_a);
            col[c] = lerp(bg[c], col[c], b_a);
            col[c] = lerp(col[c], hole_dark[c], dr_a);
            rgb[i * 3 + c] = col[c].round().clamp(0.0, 255.0) as u8;
        }
    }
    if !outline.vscore_lines.is_empty() {
        let mut vs_cov = vec![0u8; n];
        for &(a, b) in &outline.vscore_lines {
            draw_capsule_sdf(a, b, 50_000, &tf, &mut vs_cov);
        }
        let vs_col = [235.0_f32, 224.0, 90.0];
        for i in 0..n {
            let a = (vs_cov[i] as f32) / 255.0;
            if a > 0.0 {
                for c in 0..3 {
                    let cur = rgb[i * 3 + c] as f32;
                    rgb[i * 3 + c] = lerp(cur, vs_col[c], a * 0.85).round().clamp(0.0, 255.0) as u8;
                }
            }
        }
    }
    rgb
}

#[allow(clippy::too_many_arguments)]
fn render_inner_layer(
    state: &BoardState,
    layer: Layer,
    report: Option<&VerifyReport>,
    view_bb: RectNm,
    board_bb: RectNm,
    w: usize,
    h: usize,
    px_per_nm: f64,
) -> Vec<u8> {
    let tf = ViewTransform::new(view_bb, board_bb, w, h, px_per_nm, false);
    let n = w * h;
    let mut board_cov = vec![0u8; n];
    let mut keepout_cov = vec![0u8; n];
    let mut pour_cov = vec![0u8; n];
    let mut cu_cov = vec![0u8; n];
    let mut via_cov = vec![0u8; n];
    let mut drill = vec![0u8; n];
    let mut outline_cov = vec![0u8; n];
    let mut drc_mark = vec![0u8; n];

    let outline = state.outline.as_ref().unwrap();
    let mut board_polys: Vec<&[Pt]> = vec![&outline.outer];
    for c in &outline.cutouts {
        board_polys.push(c);
    }
    fill_polygons_even_odd(&board_polys, &tf, &mut board_cov);

    for ko in state.keepouts.iter().filter(|k| k.layers.applies_to(layer)) {
        match ko.shape {
            KeepoutShape::Rect(r) => {
                let poly = [
                    Pt::new(r.min_x, r.min_y),
                    Pt::new(r.max_x, r.min_y),
                    Pt::new(r.max_x, r.max_y),
                    Pt::new(r.min_x, r.max_y),
                ];
                let slice: &[Pt] = &poly;
                fill_polygons_even_odd(&[slice], &tf, &mut keepout_cov);
            }
            KeepoutShape::Circle { center, radius_nm } => {
                draw_circle_sdf(center, radius_nm, &tf, &mut keepout_cov);
            }
        }
    }

    for pour in state.pours.iter().filter(|p| p.layer == layer) {
        for s in &pour.shapes {
            let mut polys: Vec<&[Pt]> = vec![&s.outer];
            for h in &s.holes {
                polys.push(h);
            }
            fill_polygons_even_odd(&polys, &tf, &mut pour_cov);
        }
        for sp in &pour.spokes {
            draw_capsule_sdf(sp.a, sp.b, sp.width_nm / 2, &tf, &mut cu_cov);
        }
    }
    for td in state.teardrops.iter().filter(|t| t.layer == layer) {
        let poly: &[Pt] = &td.poly;
        fill_polygons_even_odd(&[poly], &tf, &mut cu_cov);
    }
    for trk in state.tracks.iter().filter(|t| t.layer == layer) {
        draw_capsule_sdf(trk.a, trk.b, trk.width_nm / 2, &tf, &mut cu_cov);
    }
    let lc = state.layer_count();
    for v in state.all_vias() {
        if !v.spans_layer(layer, lc) {
            continue;
        }
        draw_circle_sdf(v.pos, v.outer_dia_nm / 2, &tf, &mut via_cov);
        draw_circle_sdf(v.pos, v.drill_nm / 2, &tf, &mut drill);
    }
    for comp in state.components.values() {
        for pad in &comp.pads {
            if pad.occupies_layer(layer, comp.side) {
                let c = comp.pad_world_pos(pad);
                let rot = comp.pad_world_rot(pad);
                let r = match pad.shape {
                    PadShape::Rect => 0,
                    PadShape::RoundedRect { radius_nm } => radius_nm,
                    PadShape::Circle | PadShape::Obround => pad.size.0.min(pad.size.1) / 2,
                };
                draw_oriented_roundrect_sdf(c, pad.size.0, pad.size.1, r, rot, &tf, &mut cu_cov);
            }
            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                if p0 == p1 {
                    draw_circle_sdf(p0, dia / 2, &tf, &mut drill);
                } else {
                    draw_capsule_sdf(p0, p1, dia / 2, &tf, &mut drill);
                }
            }
        }
    }

    let mut stroke_poly = |poly: &[Pt]| {
        if poly.len() < 2 {
            return;
        }
        for i in 0..poly.len() {
            draw_capsule_sdf(poly[i], poly[(i + 1) % poly.len()], 45_000, &tf, &mut outline_cov);
        }
    };
    stroke_poly(&outline.outer);
    for cut in &outline.cutouts {
        stroke_poly(cut);
    }
    for &(a, b) in &outline.vscore_lines {
        draw_capsule_sdf(a, b, 45_000, &tf, &mut outline_cov);
    }

    if let Some(rep) = report {
        for v in rep.drc_errors.iter().chain(rep.erc_errors.iter()) {
            if v.layer.is_none_or(|l| l == layer) {
                if let Some(p) = v.pos {
                    draw_ring_sdf(p, 700_000, 120_000, &tf, &mut drc_mark);
                }
            }
        }
    }

    let slot = inner_slot(layer).unwrap_or(0);
    let (pour_rgb, cu_rgb) = (INNER_POUR_RGB[slot], INNER_TRK_RGB[slot]);
    let mut rgb = vec![0u8; n * 3];
    for y in 0..h {
        let row = y * w;
        for x in 0..w {
            let i = row + x;
            let mut col = if board_cov[i] > 0 {
                [24.0_f32, 26.0, 32.0]
            } else {
                [12.0_f32, 13.0, 16.0]
            };
            let ko_a = keepout_cov[i] as f32 / 255.0;
            if ko_a > 0.0 {
                let hatch = if ((x + y) % 8) < 2 { 0.50 } else { 0.16 };
                let a = ko_a * hatch;
                col[0] = lerp(col[0], 235.0, a);
                col[1] = lerp(col[1], 145.0, a);
                col[2] = lerp(col[2], 42.0, a);
            }
            let p_a = (pour_cov[i] as f32 / 255.0) * 0.72;
            col[0] = lerp(col[0], pour_rgb[0], p_a);
            col[1] = lerp(col[1], pour_rgb[1], p_a);
            col[2] = lerp(col[2], pour_rgb[2], p_a);
            let c_a = (cu_cov[i] as f32 / 255.0) * 0.92;
            col[0] = lerp(col[0], cu_rgb[0], c_a);
            col[1] = lerp(col[1], cu_rgb[1], c_a);
            col[2] = lerp(col[2], cu_rgb[2], c_a);
            let v_a = (via_cov[i] as f32 / 255.0) * 0.85;
            col[0] = lerp(col[0], 220.0, v_a);
            col[1] = lerp(col[1], 235.0, v_a);
            col[2] = lerp(col[2], 245.0, v_a);
            let d_a = drill[i] as f32 / 255.0;
            col[0] = lerp(col[0], 14.0, d_a);
            col[1] = lerp(col[1], 14.0, d_a);
            col[2] = lerp(col[2], 18.0, d_a);
            let ol_a = (outline_cov[i] as f32 / 255.0) * 0.90;
            col[0] = lerp(col[0], 216.0, ol_a);
            col[1] = lerp(col[1], 232.0, ol_a);
            col[2] = lerp(col[2], 72.0, ol_a);
            let m_a = drc_mark[i] as f32 / 255.0;
            col[0] = lerp(col[0], 255.0, m_a);
            col[1] = lerp(col[1], 24.0, m_a);
            col[2] = lerp(col[2], 220.0, m_a);

            rgb[i * 3] = col[0].round().clamp(0.0, 255.0) as u8;
            rgb[i * 3 + 1] = col[1].round().clamp(0.0, 255.0) as u8;
            rgb[i * 3 + 2] = col[2].round().clamp(0.0, 255.0) as u8;
        }
    }
    draw_px_text_centered(
        &mut rgb,
        w,
        h,
        (w as f64) * 0.5,
        12.0,
        10.0,
        layer.kicad_name(),
        [234, 240, 248],
    );
    rgb
}

fn render_layers_overlay(
    state: &BoardState,
    report: Option<&VerifyReport>,
    view_bb: RectNm,
    board_bb: RectNm,
    w: usize,
    h: usize,
    px_per_nm: f64,
) -> Vec<u8> {
    let tf = ViewTransform::new(view_bb, board_bb, w, h, px_per_nm, false);
    let n = w * h;
    let lc = state.layer_count();
    let inner_count = (lc.saturating_sub(2) as usize).min(6);
    let mut board_cov = vec![0u8; n];
    let mut keepout_cov = vec![0u8; n];
    let mut fcu = vec![0u8; n];
    let mut bcu = vec![0u8; n];
    let mut inner_pours: Vec<Vec<u8>> = (0..inner_count).map(|_| vec![0u8; n]).collect();
    let mut inner_trks: Vec<Vec<u8>> = (0..inner_count).map(|_| vec![0u8; n]).collect();
    let mut via_cov = vec![0u8; n];
    let mut drill = vec![0u8; n];
    let mut crtyd_cov = vec![0u8; n];
    let mut outline_cov = vec![0u8; n];
    let mut refdes_cov = vec![0u8; n];
    let mut ratsnest = vec![0u8; n];
    let mut drc_mark = vec![0u8; n];

    let outline = state.outline.as_ref().unwrap();
    let mut board_polys: Vec<&[Pt]> = vec![&outline.outer];
    for c in &outline.cutouts {
        board_polys.push(c);
    }
    fill_polygons_even_odd(&board_polys, &tf, &mut board_cov);

    // Keepout regions (hatched/tinted)
    for ko in state.keepouts.iter() {
        match ko.shape {
            KeepoutShape::Rect(r) => {
                let poly = [
                    Pt::new(r.min_x, r.min_y),
                    Pt::new(r.max_x, r.min_y),
                    Pt::new(r.max_x, r.max_y),
                    Pt::new(r.min_x, r.max_y),
                ];
                let slice: &[Pt] = &poly;
                fill_polygons_even_odd(&[slice], &tf, &mut keepout_cov);
            }
            KeepoutShape::Circle { center, radius_nm } => {
                draw_circle_sdf(center, radius_nm, &tf, &mut keepout_cov);
            }
        }
    }

    for pour in state.pours.iter() {
        let dst = match pour.layer {
            Layer::Top => &mut fcu,
            Layer::Bottom => &mut bcu,
            l => match inner_slot(l) {
                Some(k) if k < inner_count => &mut inner_pours[k],
                _ => continue,
            },
        };
        for s in &pour.shapes {
            let mut polys: Vec<&[Pt]> = vec![&s.outer];
            for h in &s.holes {
                polys.push(h);
            }
            fill_polygons_even_odd(&polys, &tf, dst);
        }
        for sp in &pour.spokes {
            draw_capsule_sdf(sp.a, sp.b, sp.width_nm / 2, &tf, dst);
        }
    }

    // Drilled-junction teardrops
    for td in state.teardrops.iter() {
        let dst = match td.layer {
            Layer::Top => &mut fcu,
            Layer::Bottom => &mut bcu,
            l => match inner_slot(l) {
                Some(k) if k < inner_count => &mut inner_trks[k],
                _ => continue,
            },
        };
        let poly: &[Pt] = &td.poly;
        fill_polygons_even_odd(&[poly], &tf, dst);
    }

    for trk in state.tracks.iter() {
        let dst = match trk.layer {
            Layer::Top => &mut fcu,
            Layer::Bottom => &mut bcu,
            l => match inner_slot(l) {
                Some(k) if k < inner_count => &mut inner_trks[k],
                _ => continue,
            },
        };
        draw_capsule_sdf(trk.a, trk.b, trk.width_nm / 2, &tf, dst);
    }
    for v in state.all_vias() {
        if v.spans_layer(Layer::Top, lc) {
            draw_circle_sdf(v.pos, v.outer_dia_nm / 2, &tf, &mut fcu);
        }
        if v.spans_layer(Layer::Bottom, lc) {
            draw_circle_sdf(v.pos, v.outer_dia_nm / 2, &tf, &mut bcu);
        }
        for k in 0..inner_count {
            if let Some(layer) = Layer::from_idx(k + 2) {
                if v.spans_layer(layer, lc) {
                    draw_circle_sdf(v.pos, v.outer_dia_nm / 2, &tf, &mut inner_trks[k]);
                }
            }
        }
        draw_circle_sdf(v.pos, v.outer_dia_nm / 2, &tf, &mut via_cov);
        draw_circle_sdf(v.pos, v.drill_nm / 2, &tf, &mut drill);
    }
    for comp in state.components.values() {
        // Subtle component courtyard outline
        let corners = comp.world_courtyard_oriented().corners();
        for i in 0..4 {
            draw_capsule_sdf(corners[i], corners[(i + 1) % 4], 0, &tf, &mut crtyd_cov);
        }
        for pad in &comp.pads {
            let c = comp.pad_world_pos(pad);
            let rot = comp.pad_world_rot(pad);
            let r = match pad.shape {
                PadShape::Rect => 0,
                PadShape::RoundedRect { radius_nm } => radius_nm,
                PadShape::Circle | PadShape::Obround => pad.size.0.min(pad.size.1) / 2,
            };
            if pad.occupies_layer(Layer::Top, comp.side) {
                draw_oriented_roundrect_sdf(c, pad.size.0, pad.size.1, r, rot, &tf, &mut fcu);
            }
            if pad.occupies_layer(Layer::Bottom, comp.side) {
                draw_oriented_roundrect_sdf(c, pad.size.0, pad.size.1, r, rot, &tf, &mut bcu);
            }
            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                if p0 == p1 {
                    draw_circle_sdf(p0, dia / 2, &tf, &mut drill);
                } else {
                    draw_capsule_sdf(p0, p1, dia / 2, &tf, &mut drill);
                }
            }
        }
    }

    // Board outline + cutouts edges
    let mut stroke_poly = |poly: &[Pt]| {
        if poly.len() < 2 {
            return;
        }
        for i in 0..poly.len() {
            draw_capsule_sdf(poly[i], poly[(i + 1) % poly.len()], 45_000, &tf, &mut outline_cov);
        }
    };
    stroke_poly(&outline.outer);
    for cut in &outline.cutouts {
        stroke_poly(cut);
    }
    for &(a, b) in &outline.vscore_lines {
        draw_capsule_sdf(a, b, 45_000, &tf, &mut outline_cov);
    }

    // Component refdes & user labels (readable non-mirrored in layers overlay)
    let labels = resolve_labels(state);
    for lbl in &labels {
        for (a, b) in layout_text_segments(&lbl.text, lbl.pos, lbl.size_nm, lbl.rot_mdeg, false) {
            draw_capsule_sdf(a, b, 35_000, &tf, &mut refdes_cov);
        }
    }

    if let Some(rep) = report {
        for aw in &rep.airwires {
            draw_capsule_sdf(aw.a, aw.b, 45_000, &tf, &mut ratsnest);
        }
        for v in rep.drc_errors.iter().chain(rep.erc_errors.iter()) {
            if let Some(p) = v.pos {
                draw_ring_sdf(p, 700_000, 120_000, &tf, &mut drc_mark);
            }
        }
    }

    let mut rgb = vec![0u8; n * 3];
    for y in 0..h {
        let row = y * w;
        for x in 0..w {
            let i = row + x;
            let mut col = if board_cov[i] > 0 {
                [24.0_f32, 26.0, 32.0]
            } else {
                [12.0_f32, 13.0, 16.0]
            };
            let ko_a = keepout_cov[i] as f32 / 255.0;
            let b_a = bcu[i] as f32 / 255.0;
            let f_a = fcu[i] as f32 / 255.0;
            let v_a = via_cov[i] as f32 / 255.0;
            let d_a = drill[i] as f32 / 255.0;
            let ct_a = crtyd_cov[i] as f32 / 255.0;
            let ol_a = outline_cov[i] as f32 / 255.0;
            let rf_a = refdes_cov[i] as f32 / 255.0;
            let r_a = ratsnest[i] as f32 / 255.0;
            let m_a = drc_mark[i] as f32 / 255.0;

            // Keepout amber tint + diagonal hatch
            if ko_a > 0.0 {
                let hatch = if ((x + y) % 8) < 2 { 0.50 } else { 0.16 };
                let a = ko_a * hatch;
                col[0] = lerp(col[0], 235.0, a);
                col[1] = lerp(col[1], 145.0, a);
                col[2] = lerp(col[2], 42.0, a);
            }
            // B.Cu blue
            col[0] = lerp(col[0], 55.0, b_a * 0.75);
            col[1] = lerp(col[1], 125.0, b_a * 0.75);
            col[2] = lerp(col[2], 235.0, b_a * 0.75);
            for k in (0..inner_count).rev() {
                let ip = inner_pours[k][i] as f32 / 255.0;
                let it = inner_trks[k][i] as f32 / 255.0;
                let pc = INNER_POUR_RGB[k];
                let tc = INNER_TRK_RGB[k];
                col[0] = lerp(col[0], pc[0], ip * 0.28);
                col[1] = lerp(col[1], pc[1], ip * 0.28);
                col[2] = lerp(col[2], pc[2], ip * 0.28);
                col[0] = lerp(col[0], tc[0], it * 0.78);
                col[1] = lerp(col[1], tc[1], it * 0.78);
                col[2] = lerp(col[2], tc[2], it * 0.78);
            }
            // F.Cu red
            col[0] = lerp(col[0], 228.0, f_a * 0.80);
            col[1] = lerp(col[1], 68.0, f_a * 0.80);
            col[2] = lerp(col[2], 64.0, f_a * 0.80);
            // Via emerald-teal highlight
            col[0] = lerp(col[0], 96.0, v_a * 0.65);
            col[1] = lerp(col[1], 224.0, v_a * 0.65);
            col[2] = lerp(col[2], 160.0, v_a * 0.65);
            // Drills dark
            col[0] = lerp(col[0], 18.0, d_a);
            col[1] = lerp(col[1], 18.0, d_a);
            col[2] = lerp(col[2], 22.0, d_a);
            // Subtle cyan-gray courtyards
            col[0] = lerp(col[0], 118.0, ct_a * 0.55);
            col[1] = lerp(col[1], 172.0, ct_a * 0.55);
            col[2] = lerp(col[2], 196.0, ct_a * 0.55);
            // Crisp yellow-lime board outline + cutouts
            col[0] = lerp(col[0], 216.0, ol_a * 0.90);
            col[1] = lerp(col[1], 232.0, ol_a * 0.90);
            col[2] = lerp(col[2], 72.0, ol_a * 0.90);
            // Component refdes labels
            col[0] = lerp(col[0], 230.0, rf_a * 0.82);
            col[1] = lerp(col[1], 236.0, rf_a * 0.82);
            col[2] = lerp(col[2], 244.0, rf_a * 0.82);
            // Yellow airwires
            col[0] = lerp(col[0], 255.0, r_a);
            col[1] = lerp(col[1], 232.0, r_a);
            col[2] = lerp(col[2], 64.0, r_a);
            // Magenta DRC markers
            col[0] = lerp(col[0], 255.0, m_a);
            col[1] = lerp(col[1], 24.0, m_a);
            col[2] = lerp(col[2], 220.0, m_a);

            rgb[i * 3] = col[0].round().clamp(0.0, 255.0) as u8;
            rgb[i * 3 + 1] = col[1].round().clamp(0.0, 255.0) as u8;
            rgb[i * 3 + 2] = col[2].round().clamp(0.0, 255.0) as u8;
        }
    }

    // Simple mm ruler ticks along bottom and left board edges
    let max_mm = ((board_bb.width().max(board_bb.height())) as f64) / (NM_PER_MM as f64);
    let minor_step_mm: i64 = if max_mm > 100.0 {
        5
    } else if max_mm > 40.0 {
        2
    } else {
        1
    };
    let major_step_mm: i64 = if max_mm > 100.0 {
        20
    } else if max_mm > 40.0 {
        10
    } else {
        5
    };
    let tick_col = [150u8, 162, 178];
    let mut x_mm = 0i64;
    let width_mm_i = (board_bb.width() / NM_PER_MM).max(0);
    while x_mm <= width_mm_i {
        let p = Pt::new(board_bb.min_x + x_mm * NM_PER_MM, board_bb.min_y);
        let (px, py) = tf.world_to_px(p);
        let tick_len = if x_mm % major_step_mm == 0 { 6.0 } else { 3.0 };
        draw_px_line(&mut rgb, w, h, px, py + 2.0, px, py + 2.0 + tick_len, tick_col, 0.85);
        x_mm += minor_step_mm;
    }
    let mut y_mm = 0i64;
    let height_mm_i = (board_bb.height() / NM_PER_MM).max(0);
    while y_mm <= height_mm_i {
        let p = Pt::new(board_bb.min_x, board_bb.min_y + y_mm * NM_PER_MM);
        let (px, py) = tf.world_to_px(p);
        let tick_len = if y_mm % major_step_mm == 0 { 6.0 } else { 3.0 };
        draw_px_line(&mut rgb, w, h, px - 2.0, py, px - 2.0 - tick_len, py, tick_col, 0.85);
        y_mm += minor_step_mm;
    }

    // Compact top-left legend (F.Cu, [In1..InN,] B.Cu, VIA, AIR, DRC)
    let mut legend_items: Vec<(&str, [u8; 3])> = Vec::with_capacity(5 + inner_count);
    legend_items.push(("F.CU", [228, 68, 64]));
    for k in 0..inner_count {
        let tc = INNER_TRK_RGB[k];
        legend_items.push((INNER_LABELS[k], [tc[0] as u8, tc[1] as u8, tc[2] as u8]));
    }
    legend_items.push(("B.CU", [55, 125, 235]));
    legend_items.push(("VIA", [96, 224, 160]));
    legend_items.push(("AIR", [255, 232, 64]));
    legend_items.push(("DRC", [255, 24, 220]));
    let box_x = 6usize;
    let box_y = 6usize;
    let box_h = 18usize;
    let char_h = 7.0_f64;
    let mut cur_x = box_x + 6;
    let item_widths: Vec<usize> = legend_items
        .iter()
        .map(|(lbl, _)| 10 + ((lbl.len() as f64) * (char_h * 0.92)).ceil() as usize + 8)
        .collect();
    let box_w = (6 + item_widths.iter().sum::<usize>()).min(w.saturating_sub(box_x + 2));
    draw_px_rect(
        &mut rgb,
        w,
        h,
        box_x,
        box_y,
        box_x + box_w,
        box_y + box_h,
        [16, 19, 24],
        0.86,
    );
    for (idx, (label, swatch)) in legend_items.iter().enumerate() {
        if cur_x + item_widths[idx] > box_x + box_w + 4 {
            break;
        }
        draw_px_rect(
            &mut rgb,
            w,
            h,
            cur_x,
            box_y + 5,
            cur_x + 7,
            box_y + 13,
            *swatch,
            1.0,
        );
        draw_px_text(
            &mut rgb,
            w,
            h,
            (cur_x + 10) as f64,
            (box_y + 5) as f64,
            char_h,
            label,
            [232, 238, 246],
        );
        cur_x += item_widths[idx];
    }

    rgb
}

#[inline]
pub(crate) fn blend_px(rgb: &mut [u8], w: usize, h: usize, x: isize, y: isize, col: [u8; 3], alpha: f32) {
    if x < 0 || y < 0 || x >= w as isize || y >= h as isize || alpha <= 0.0 {
        return;
    }
    let idx = ((y as usize) * w + (x as usize)) * 3;
    let a = alpha.clamp(0.0, 1.0);
    for c in 0..3 {
        let cur = rgb[idx + c] as f32;
        rgb[idx + c] = lerp(cur, col[c] as f32, a).round().clamp(0.0, 255.0) as u8;
    }
}

pub(crate) fn draw_px_rect(
    rgb: &mut [u8],
    w: usize,
    h: usize,
    x0: usize,
    y0: usize,
    x1: usize,
    y1: usize,
    col: [u8; 3],
    alpha: f32,
) {
    let ye = y1.min(h);
    let xe = x1.min(w);
    let xs = x0.min(w);
    let ys = y0.min(h);
    if alpha >= 0.999 {
        for y in ys..ye {
            let row = y * w;
            for x in xs..xe {
                let idx = (row + x) * 3;
                rgb[idx] = col[0];
                rgb[idx + 1] = col[1];
                rgb[idx + 2] = col[2];
            }
        }
        return;
    }
    for y in ys..ye {
        for x in xs..xe {
            blend_px(rgb, w, h, x as isize, y as isize, col, alpha);
        }
    }
}

pub(crate) fn draw_px_line_radius(
    rgb: &mut [u8],
    w: usize,
    h: usize,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    radius: f64,
    col: [u8; 3],
    alpha: f32,
) {
    let pad = (radius.ceil() as isize) + 1;
    let min_x = (x0.min(x1).floor() as isize - pad).max(0);
    let max_x = (x0.max(x1).ceil() as isize + pad).min(w as isize - 1);
    let min_y = (y0.min(y1).floor() as isize - pad).max(0);
    let max_y = (y0.max(y1).ceil() as isize + pad).min(h as isize - 1);
    if max_x < min_x || max_y < min_y {
        return;
    }
    let ux = x1 - x0;
    let uy = y1 - y0;
    let len2 = ux * ux + uy * uy;
    for y in min_y..=max_y {
        let vy = (y as f64) - y0;
        for x in min_x..=max_x {
            let vx = (x as f64) - x0;
            let t = if len2 > 1e-9 {
                ((vx * ux + vy * uy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let dx = vx - t * ux;
            let dy = vy - t * uy;
            let dist = (dx * dx + dy * dy).sqrt() - radius;
            let cov = (0.5 - dist).clamp(0.0, 1.0) as f32;
            if cov > 0.0 {
                blend_px(rgb, w, h, x, y, col, cov * alpha);
            }
        }
    }
}

fn draw_px_line(
    rgb: &mut [u8],
    w: usize,
    h: usize,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    col: [u8; 3],
    alpha: f32,
) {
    draw_px_line_radius(rgb, w, h, x0, y0, x1, y1, 0.55, col, alpha);
}

fn draw_px_text(
    rgb: &mut [u8],
    w: usize,
    h: usize,
    x: f64,
    y_top: f64,
    char_h: f64,
    text: &str,
    col: [u8; 3],
) {
    let scale = char_h / 6.0;
    let step = 5.5 * scale;
    for (ci, ch) in text.chars().enumerate() {
        let gx = x + (ci as f64) * step;
        for_each_glyph_stroke_raw(ch, |pa, pb| {
            let x0 = gx + (pa.0 as f64) * scale;
            let y0 = y_top + (6.0 - pa.1 as f64) * scale;
            let x1 = gx + (pb.0 as f64) * scale;
            let y1 = y_top + (6.0 - pb.1 as f64) * scale;
            draw_px_line(rgb, w, h, x0, y0, x1, y1, col, 1.0);
        });
    }
}

fn draw_px_text_centered(
    rgb: &mut [u8],
    w: usize,
    h: usize,
    cx: f64,
    cy: f64,
    char_h: f64,
    text: &str,
    col: [u8; 3],
) {
    let n = text.chars().count();
    if n == 0 {
        return;
    }
    let scale = char_h / 6.0;
    let total_w = (n as f64) * 5.5 * scale - 1.5 * scale;
    draw_px_text(rgb, w, h, cx - total_w * 0.5, cy - char_h * 0.5, char_h, text, col);
}

#[inline]
fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

#[inline]
fn cov_from_sdf_px(dist_px: f64) -> u8 {
    let a = (0.5 - dist_px).clamp(0.0, 1.0);
    (a * 255.0).round() as u8
}

/// 4x vertical-subsampled even-odd scanline fill for arbitrary outer+hole polygons.
fn fill_polygons_even_odd(polys: &[&[Pt]], tf: &ViewTransform, dst: &mut [u8]) {
    let mut xs: Vec<f64> = Vec::with_capacity(64);
    let mut poly_px: Vec<Vec<(f64, f64)>> = Vec::with_capacity(polys.len());
    let mut min_y = tf.h as f64;
    let mut max_y = 0.0_f64;
    for poly in polys {
        if poly.len() < 3 {
            continue;
        }
        let mut pts = Vec::with_capacity(poly.len());
        for &p in *poly {
            let (px, py) = tf.world_to_px(p);
            min_y = min_y.min(py);
            max_y = max_y.max(py);
            pts.push((px, py));
        }
        poly_px.push(pts);
    }
    if poly_px.is_empty() {
        return;
    }
    let y0 = (min_y.floor() as isize).max(0) as usize;
    let y1 = (max_y.ceil() as isize).min(tf.h as isize - 1);
    if y1 < y0 as isize {
        return;
    }
    let mut row_accum = vec![0u16; tf.w];
    for y in y0..=(y1 as usize) {
        row_accum.fill(0);
        for sub in 0..4 {
            let sy = (y as f64) + (sub as f64 + 0.5) * 0.25 - 0.5;
            xs.clear();
            for pts in &poly_px {
                let m = pts.len();
                for i in 0..m {
                    let (x0, py0) = pts[i];
                    let (x1, py1) = pts[(i + 1) % m];
                    if (py0 <= sy && py1 > sy) || (py1 <= sy && py0 > sy) {
                        let t = (sy - py0) / (py1 - py0);
                        xs.push(x0 + t * (x1 - x0));
                    }
                }
            }
            if xs.len() < 2 {
                continue;
            }
            tracera_core::compact_sort_by(&mut xs, |a, b| a.total_cmp(b));
            for pair in xs.as_chunks::<2>().0 {
                let left = pair[0];
                let right = pair[1];
                let x_start = (left.floor() as isize).max(0) as usize;
                let x_end = (right.ceil() as isize).min(tf.w as isize - 1);
                if x_end < x_start as isize {
                    continue;
                }
                let x_end = x_end as usize;
                let inner_l = (left.ceil() as isize + 1).max(x_start as isize) as usize;
                let inner_r = (right.floor() as isize - 1).min(x_end as isize);
                if inner_r >= inner_l as isize {
                    let ir = inner_r as usize;
                    for x in x_start..inner_l {
                        let xf = x as f64;
                        let cov = ((xf + 0.5).min(right) - (xf - 0.5).max(left)).clamp(0.0, 1.0);
                        row_accum[x] += (cov * 64.0).round() as u16;
                    }
                    // Fast interior fill (100% coverage, zero float ops!)
                    for cell in &mut row_accum[inner_l..=ir] {
                        *cell += 64;
                    }
                    for x in (ir + 1)..=x_end {
                        let xf = x as f64;
                        let cov = ((xf + 0.5).min(right) - (xf - 0.5).max(left)).clamp(0.0, 1.0);
                        row_accum[x] += (cov * 64.0).round() as u16;
                    }
                } else {
                    for x in x_start..=x_end {
                        let xf = x as f64;
                        let cov = ((xf + 0.5).min(right) - (xf - 0.5).max(left)).clamp(0.0, 1.0);
                        row_accum[x] += (cov * 64.0).round() as u16;
                    }
                }
            }
        }
        let off = y * tf.w;
        for x in 0..tf.w {
            let v = row_accum[x].min(255) as u8;
            if v > dst[off + x] {
                dst[off + x] = v;
            }
        }
    }
}

fn draw_circle_sdf(center: Pt, radius_nm: i64, tf: &ViewTransform, dst: &mut [u8]) {
    let (cx, cy) = tf.world_to_px(center);
    let r = (radius_nm as f64) * tf.px_per_nm;
    let x0 = ((cx - r - 1.5).floor() as isize).max(0) as usize;
    let x1 = ((cx + r + 1.5).ceil() as isize).min(tf.w as isize - 1);
    let y0 = ((cy - r - 1.5).floor() as isize).max(0) as usize;
    let y1 = ((cy + r + 1.5).ceil() as isize).min(tf.h as isize - 1);
    if x1 < x0 as isize || y1 < y0 as isize {
        return;
    }
    for y in y0..=(y1 as usize) {
        let dy = (y as f64) - cy;
        let off = y * tf.w;
        for x in x0..=(x1 as usize) {
            let dx = (x as f64) - cx;
            let d = (dx * dx + dy * dy).sqrt() - r;
            let c = cov_from_sdf_px(d);
            if c > dst[off + x] {
                dst[off + x] = c;
            }
        }
    }
}

fn draw_ring_sdf(center: Pt, radius_nm: i64, half_w_nm: i64, tf: &ViewTransform, dst: &mut [u8]) {
    let (cx, cy) = tf.world_to_px(center);
    let r = (radius_nm as f64) * tf.px_per_nm;
    let hw = ((half_w_nm as f64) * tf.px_per_nm).max(0.6);
    let pad = r + hw + 1.5;
    let x0 = ((cx - pad).floor() as isize).max(0) as usize;
    let x1 = ((cx + pad).ceil() as isize).min(tf.w as isize - 1);
    let y0 = ((cy - pad).floor() as isize).max(0) as usize;
    let y1 = ((cy + pad).ceil() as isize).min(tf.h as isize - 1);
    if x1 < x0 as isize || y1 < y0 as isize {
        return;
    }
    for y in y0..=(y1 as usize) {
        let dy = (y as f64) - cy;
        let off = y * tf.w;
        for x in x0..=(x1 as usize) {
            let dx = (x as f64) - cx;
            let d = ((dx * dx + dy * dy).sqrt() - r).abs() - hw;
            let c = cov_from_sdf_px(d);
            if c > dst[off + x] {
                dst[off + x] = c;
            }
        }
    }
}

fn draw_capsule_sdf(a: Pt, b: Pt, half_w_nm: i64, tf: &ViewTransform, dst: &mut [u8]) {
    let (ax, ay) = tf.world_to_px(a);
    let (bx, by) = tf.world_to_px(b);
    let r = ((half_w_nm as f64) * tf.px_per_nm).max(0.6);
    let x0 = ((ax.min(bx) - r - 1.5).floor() as isize).max(0) as usize;
    let x1 = ((ax.max(bx) + r + 1.5).ceil() as isize).min(tf.w as isize - 1);
    let y0 = ((ay.min(by) - r - 1.5).floor() as isize).max(0) as usize;
    let y1 = ((ay.max(by) + r + 1.5).ceil() as isize).min(tf.h as isize - 1);
    if x1 < x0 as isize || y1 < y0 as isize {
        return;
    }
    let ux = bx - ax;
    let uy = by - ay;
    let len2 = ux * ux + uy * uy;
    for y in y0..=(y1 as usize) {
        let vy = (y as f64) - ay;
        let off = y * tf.w;
        for x in x0..=(x1 as usize) {
            let vx = (x as f64) - ax;
            let t = if len2 > 1e-9 {
                ((vx * ux + vy * uy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let dx = vx - t * ux;
            let dy = vy - t * uy;
            let d = (dx * dx + dy * dy).sqrt() - r;
            let c = cov_from_sdf_px(d);
            if c > dst[off + x] {
                dst[off + x] = c;
            }
        }
    }
}

fn draw_oriented_roundrect_sdf(
    center: Pt,
    w_nm: i64,
    h_nm: i64,
    r_nm: i64,
    rot_mdeg: i32,
    tf: &ViewTransform,
    dst: &mut [u8],
) {
    if w_nm <= 0 || h_nm <= 0 {
        return;
    }
    let hw = (w_nm as f64) * 0.5;
    let hh = (h_nm as f64) * 0.5;
    let cr = (r_nm as f64).clamp(0.0, hw.min(hh));
    let rad = (rot_mdeg as f64) * (core::f64::consts::PI / 180_000.0);
    let cos_a = rad.cos();
    let sin_a = rad.sin();
    let ext = hw.hypot(hh) * tf.px_per_nm + 1.5;
    let (cx, cy) = tf.world_to_px(center);
    let x0 = ((cx - ext).floor() as isize).max(0) as usize;
    let x1 = ((cx + ext).ceil() as isize).min(tf.w as isize - 1);
    let y0 = ((cy - ext).floor() as isize).max(0) as usize;
    let y1 = ((cy + ext).ceil() as isize).min(tf.h as isize - 1);
    if x1 < x0 as isize || y1 < y0 as isize {
        return;
    }
    let ihw = hw - cr;
    let ihh = hh - cr;
    for y in y0..=(y1 as usize) {
        let off = y * tf.w;
        for x in x0..=(x1 as usize) {
            let (wx, wy) = tf.px_to_world(x as f64, y as f64);
            let dx = wx - center.x as f64;
            let dy = wy - center.y as f64;
            let lx = (dx * cos_a + dy * sin_a).abs() - ihw;
            let ly = (-dx * sin_a + dy * cos_a).abs() - ihh;
            let out_d = lx.max(0.0).hypot(ly.max(0.0));
            let in_d = lx.max(ly).min(0.0);
            let sdf_px = (out_d + in_d - cr) * tf.px_per_nm;
            let c = cov_from_sdf_px(sdf_px);
            if c > dst[off + x] {
                dst[off + x] = c;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Minimal Pure-Rust PNG Encoder (Sub filter + miniz_oxide level 2 + CRC32)
// ---------------------------------------------------------------------------

pub fn encode_png_rgb(w: u32, h: u32, rgb: &[u8]) -> Vec<u8> {
    let row_bytes = (w as usize) * 3;
    let mut raw = Vec::with_capacity((row_bytes + 1) * (h as usize));
    for y in 0..(h as usize) {
        let row = &rgb[y * row_bytes..(y + 1) * row_bytes];
        raw.push(1); // PNG Sub filter
        for x in 0..row_bytes {
            let left = if x >= 3 { row[x - 3] } else { 0 };
            raw.push(row[x].wrapping_sub(left));
        }
    }
    let compressed = compress_to_vec_zlib(&raw, 1);

    let mut out = Vec::with_capacity(compressed.len() + 64);
    out.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]);

    let mut ihdr = [0u8; 13];
    ihdr[0..4].copy_from_slice(&w.to_be_bytes());
    ihdr[4..8].copy_from_slice(&h.to_be_bytes());
    ihdr[8] = 8; // 8-bit
    ihdr[9] = 2; // RGB
    write_chunk(&mut out, b"IHDR", &ihdr);
    write_chunk(&mut out, b"IDAT", &compressed);
    write_chunk(&mut out, b"IEND", &[]);
    out
}

fn write_chunk(out: &mut Vec<u8>, tag: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(tag);
    out.extend_from_slice(data);
    let mut crc = !0u32;
    for &b in tag.iter().chain(data.iter()) {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    out.extend_from_slice(&(!crc).to_be_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_fill_polygons_even_odd_right_edge_no_overcoverage() {
        let tf = ViewTransform {
            origin_x: 0.0,
            origin_y: 0.0,
            px_per_nm: 1.0 / (NM_PER_MM as f64), // 1 px = 1 mm
            w: 20,
            h: 20,
            mirror_x: false,
            board_max_x: 20.0 * NM_PER_MM as f64,
        };
        // Rectangle x in [2.0, 10.2] mm -> pixel x=10 spans [9.5, 10.5], overlap = 0.7 (not 1.0!)
        let poly = [
            Pt::new(2 * NM_PER_MM, 4 * NM_PER_MM),
            Pt::new(10_200_000, 4 * NM_PER_MM),
            Pt::new(10_200_000, 14 * NM_PER_MM),
            Pt::new(2 * NM_PER_MM, 14 * NM_PER_MM),
        ];
        let mut dst = vec![0u8; 20 * 20];
        fill_polygons_even_odd(&[&poly], &tf, &mut dst);
        let row_y = 10; // interior scanline
        assert_eq!(dst[row_y * 20 + 9], 255, "pixel x=9 should be fully covered");
        let cov10 = dst[row_y * 20 + 10];
        assert!(
            (172..=188).contains(&cov10),
            "pixel x=10 right-edge coverage should be ~0.7*255=179, got {}",
            cov10
        );
        assert_eq!(dst[row_y * 20 + 11], 0, "pixel x=11 should be uncovered");
    }

    #[test]
    fn test_view_transform_centers_clamped_minor_axis() {
        // 300mm x 2mm board where ph clamps to MIN_PNG_DIM (64)
        let board_bb = RectNm::new(0, 0, 300 * NM_PER_MM, 2 * NM_PER_MM);
        let view_bb = board_bb.expand(6 * NM_PER_MM); // 312mm x 14mm
        let scale_px_mm = 900.0 / 312.0;
        let px_per_nm = scale_px_mm / (NM_PER_MM as f64);
        let tf = ViewTransform::new(view_bb, board_bb, 900, MIN_PNG_DIM as usize, px_per_nm, false);
        let (_, cy) = tf.world_to_px(Pt::new(150 * NM_PER_MM, NM_PER_MM));
        let expected_cy = (MIN_PNG_DIM as f64 - 1.0) * 0.5;
        assert!(
            (cy - expected_cy).abs() <= 1.0,
            "extreme aspect ratio board must be vertically centered: cy={} expected={}",
            cy,
            expected_cy
        );
    }
}
