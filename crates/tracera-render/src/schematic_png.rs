//! Zero-GPU software raster PNG renderer for `tracera_core::SchematicSheet` (`v1.4`).
//!
//! Renders the exact same `SchematicSheet` IR in lock-step with `schematic_svg.rs` at
//! `8.0 px/mm` (capped by `MAX_PNG_SCHEMATIC_DIM = 3_360`), reusing `png.rs`'s
//! `encode_png_rgb`, `blend_px`, `draw_px_rect`, and `draw_px_line_radius` primitives
//! alongside the packed byte-stream vector font (`font.rs`).

#![allow(clippy::too_many_arguments)]

use tracera_core::{
    build_schematic, step_to_mm, BoardState, CoreError, LabelDir, PinSide, SchErcMarker, SchLabel,
    SchPowerPort, SchPwrFlag, SchSymbol, SchZoneFrame, SchematicSheet, Severity, SymbolStyle,
    VerifyReport, MAX_PNG_SCHEMATIC_DIM, MIN_PNG_DIM, SHEET_FRAME_MARGIN_STEPS, ZONE_COLS,
    ZONE_ROWS,
};

use crate::font::for_each_glyph_stroke;
use crate::png::{blend_px, draw_px_line_radius, draw_px_rect, encode_png_rgb};
use crate::schematic_svg::{diode_cathode_side, is_cross_sheet_ref};

// Exact RGB lock-step palette matching schematic_svg.rs
const RGB_PAPER: [u8; 3] = [253, 253, 251]; // #FDFDFB
const RGB_WHITE: [u8; 3] = [255, 255, 255]; // #FFFFFF
const RGB_BORDER: [u8; 3] = [51, 65, 85]; // #334155
const RGB_TICK: [u8; 3] = [100, 116, 139]; // #64748B
const RGB_ZONE_FILL: [u8; 3] = [248, 250, 252]; // #F8FAFC
const RGB_ZONE_STROKE: [u8; 3] = [203, 213, 225]; // #CBD5E1
const RGB_ZONE_TITLE: [u8; 3] = [71, 85, 105]; // #475569
const RGB_NAVY: [u8; 3] = [30, 41, 59]; // #1E293B
const RGB_IC_FILL: [u8; 3] = [244, 247, 251]; // #F4F7FB
const RGB_CONN_FILL: [u8; 3] = [238, 242, 246]; // #EEF2F6
const RGB_PIN: [u8; 3] = [71, 85, 105]; // #475569
const RGB_WIRE: [u8; 3] = [15, 118, 110]; // #0F766E
const RGB_PWR: [u8; 3] = [185, 28, 28]; // #B91C1C
const RGB_FLG: [u8; 3] = [148, 163, 184]; // #94A3B8
const RGB_NC: [u8; 3] = [37, 99, 235]; // #2563EB
const RGB_TEXT: [u8; 3] = [15, 23, 42]; // #0F172A
const RGB_VAL: [u8; 3] = [51, 65, 85]; // #334155
const RGB_MUTED: [u8; 3] = [100, 116, 139]; // #64748B
const RGB_RED: [u8; 3] = [220, 38, 38]; // #DC2626
const RGB_RED_FILL: [u8; 3] = [254, 242, 242]; // #FEF2F2
const RGB_AMBER: [u8; 3] = [217, 119, 6]; // #D97706
const RGB_AMBER_TEXT: [u8; 3] = [180, 83, 9]; // #B45309
const RGB_AMBER_FILL: [u8; 3] = [255, 251, 235]; // #FFFBEB
const RGB_GREEN: [u8; 3] = [5, 150, 105]; // #059669
const RGB_GREEN_TEXT: [u8; 3] = [4, 120, 87]; // #047857
const RGB_GREEN_FILL: [u8; 3] = [236, 253, 245]; // #ECFDF5
const RGB_BLUE_FILL: [u8; 3] = [239, 246, 255]; // #EFF6FF
const RGB_BLUE_STROKE: [u8; 3] = [59, 130, 246]; // #3B82F6
const RGB_BLUE_TEXT: [u8; 3] = [29, 78, 216]; // #1D4ED8

// Locked v2.1 thin AA stroke radii (px) for crisp 10.2 px text counters & drafting lines
const R_TEXT_NORMAL: f64 = 0.42;
const R_TEXT_BOLD: f64 = 0.62;
const R_LINE_WIRE: f64 = 0.85;
const R_LINE_THIN: f64 = 0.42;
const R_LINE_MED: f64 = 0.65;
const R_LINE_HEAVY: f64 = 1.05;

#[derive(Clone, Copy)]
enum TextAlign {
    Start,
    Middle,
    End,
}

struct Canvas {
    rgb: Vec<u8>,
    w: usize,
    h: usize,
    scale: f64, // px / mm
}

impl Canvas {
    fn new(w: usize, h: usize, scale: f64) -> Self {
        let mut rgb = vec![0u8; w * h * 3];
        for px in rgb.as_chunks_mut::<3>().0 {
            px[0] = RGB_PAPER[0];
            px[1] = RGB_PAPER[1];
            px[2] = RGB_PAPER[2];
        }
        Self { rgb, w, h, scale }
    }

    #[inline]
    fn px(&self, mm: f64) -> f64 {
        mm * self.scale
    }

    #[inline]
    fn step_px(&self, steps: i32) -> f64 {
        step_to_mm(steps) * self.scale
    }

    fn line_mm(&mut self, x0: f64, y0: f64, x1: f64, y1: f64, radius: f64, col: [u8; 3]) {
        let (px0, py0, px1, py1) = (self.px(x0), self.px(y0), self.px(x1), self.px(y1));
        draw_px_line_radius(&mut self.rgb, self.w, self.h, px0, py0, px1, py1, radius, col, 1.0);
    }

    fn line_steps(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, radius: f64, col: [u8; 3]) {
        let (px0, py0, px1, py1) = (
            self.step_px(x0),
            self.step_px(y0),
            self.step_px(x1),
            self.step_px(y1),
        );
        draw_px_line_radius(&mut self.rgb, self.w, self.h, px0, py0, px1, py1, radius, col, 1.0);
    }

    fn dashed_line_mm(
        &mut self,
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        dash_mm: f64,
        gap_mm: f64,
        radius: f64,
        col: [u8; 3],
    ) {
        let dx = x1 - x0;
        let dy = y1 - y0;
        let total = dx.hypot(dy);
        if total <= 1e-6 {
            return;
        }
        let ux = dx / total;
        let uy = dy / total;
        let period = (dash_mm + gap_mm).max(0.2);
        let mut t = 0.0;
        while t < total {
            let t1 = (t + dash_mm).min(total);
            self.line_mm(x0 + ux * t, y0 + uy * t, x0 + ux * t1, y0 + uy * t1, radius, col);
            t += period;
        }
    }

    fn fill_rect_mm(&mut self, x: f64, y: f64, w: f64, h: f64, col: [u8; 3], alpha: f32) {
        let x0 = (self.px(x).round() as isize).clamp(0, self.w as isize) as usize;
        let y0 = (self.px(y).round() as isize).clamp(0, self.h as isize) as usize;
        let x1 = (self.px(x + w).round() as isize).clamp(0, self.w as isize) as usize;
        let y1 = (self.px(y + h).round() as isize).clamp(0, self.h as isize) as usize;
        if x1 > x0 && y1 > y0 {
            draw_px_rect(&mut self.rgb, self.w, self.h, x0, y0, x1, y1, col, alpha);
        }
    }

    fn stroke_rect_mm(&mut self, x: f64, y: f64, w: f64, h: f64, radius: f64, col: [u8; 3]) {
        self.line_mm(x, y, x + w, y, radius, col);
        self.line_mm(x + w, y, x + w, y + h, radius, col);
        self.line_mm(x + w, y + h, x, y + h, radius, col);
        self.line_mm(x, y + h, x, y, radius, col);
    }

    fn dashed_rect_mm(
        &mut self,
        x: f64,
        y: f64,
        w: f64,
        h: f64,
        dash_mm: f64,
        gap_mm: f64,
        radius: f64,
        col: [u8; 3],
    ) {
        self.dashed_line_mm(x, y, x + w, y, dash_mm, gap_mm, radius, col);
        self.dashed_line_mm(x + w, y, x + w, y + h, dash_mm, gap_mm, radius, col);
        self.dashed_line_mm(x + w, y + h, x, y + h, dash_mm, gap_mm, radius, col);
        self.dashed_line_mm(x, y + h, x, y, dash_mm, gap_mm, radius, col);
    }

    fn fill_circle_mm(&mut self, cx_mm: f64, cy_mm: f64, r_mm: f64, col: [u8; 3]) {
        let cx = self.px(cx_mm);
        let cy = self.px(cy_mm);
        let r = (r_mm * self.scale).max(0.8);
        let x0 = ((cx - r - 1.2).floor() as isize).max(0);
        let x1 = ((cx + r + 1.2).ceil() as isize).min(self.w as isize - 1);
        let y0 = ((cy - r - 1.2).floor() as isize).max(0);
        let y1 = ((cy + r + 1.2).ceil() as isize).min(self.h as isize - 1);
        for y in y0..=y1 {
            let dy = (y as f64) - cy;
            for x in x0..=x1 {
                let dx = (x as f64) - cx;
                let dist = (dx * dx + dy * dy).sqrt() - r;
                let cov = (0.5 - dist).clamp(0.0, 1.0) as f32;
                if cov > 0.0 {
                    blend_px(&mut self.rgb, self.w, self.h, x, y, col, cov);
                }
            }
        }
    }

    fn stroke_ring_mm(&mut self, cx_mm: f64, cy_mm: f64, r_mm: f64, half_w_px: f64, col: [u8; 3]) {
        let cx = self.px(cx_mm);
        let cy = self.px(cy_mm);
        let r = (r_mm * self.scale).max(1.0);
        let pad = r + half_w_px + 1.2;
        let x0 = ((cx - pad).floor() as isize).max(0);
        let x1 = ((cx + pad).ceil() as isize).min(self.w as isize - 1);
        let y0 = ((cy - pad).floor() as isize).max(0);
        let y1 = ((cy + pad).ceil() as isize).min(self.h as isize - 1);
        for y in y0..=y1 {
            let dy = (y as f64) - cy;
            for x in x0..=x1 {
                let dx = (x as f64) - cx;
                let dist = ((dx * dx + dy * dy).sqrt() - r).abs() - half_w_px;
                let cov = (0.5 - dist).clamp(0.0, 1.0) as f32;
                if cov > 0.0 {
                    blend_px(&mut self.rgb, self.w, self.h, x, y, col, cov);
                }
            }
        }
    }

    fn fill_triangle_mm(&mut self, pts: [(f64, f64); 3], col: [u8; 3]) {
        let p0 = (self.px(pts[0].0), self.px(pts[0].1));
        let p1 = (self.px(pts[1].0), self.px(pts[1].1));
        let p2 = (self.px(pts[2].0), self.px(pts[2].1));
        let min_x = (p0.0.min(p1.0).min(p2.0).floor() as isize - 1).max(0);
        let max_x = (p0.0.max(p1.0).max(p2.0).ceil() as isize + 1).min(self.w as isize - 1);
        let min_y = (p0.1.min(p1.1).min(p2.1).floor() as isize - 1).max(0);
        let max_y = (p0.1.max(p1.1).max(p2.1).ceil() as isize + 1).min(self.h as isize - 1);
        let area = (p1.0 - p0.0) * (p2.1 - p0.1) - (p1.1 - p0.1) * (p2.0 - p0.0);
        if area.abs() < 1e-6 {
            return;
        }
        let sign = if area > 0.0 { 1.0 } else { -1.0 };
        let e01 = (p1.0 - p0.0).hypot(p1.1 - p0.1).max(1e-6);
        let e12 = (p2.0 - p1.0).hypot(p2.1 - p1.1).max(1e-6);
        let e20 = (p0.0 - p2.0).hypot(p0.1 - p2.1).max(1e-6);
        for y in min_y..=max_y {
            let yf = y as f64;
            for x in min_x..=max_x {
                let xf = x as f64;
                let d0 = sign * ((p1.0 - p0.0) * (yf - p0.1) - (p1.1 - p0.1) * (xf - p0.0)) / e01;
                let d1 = sign * ((p2.0 - p1.0) * (yf - p1.1) - (p2.1 - p1.1) * (xf - p1.0)) / e12;
                let d2 = sign * ((p0.0 - p2.0) * (yf - p2.1) - (p0.1 - p2.1) * (xf - p2.0)) / e20;
                let d_in = d0.min(d1).min(d2);
                let cov = (d_in + 0.5).clamp(0.0, 1.0) as f32;
                if cov > 0.0 {
                    blend_px(&mut self.rgb, self.w, self.h, x, y, col, cov);
                }
            }
        }
    }

    fn poly_mm(&mut self, pts: &[(f64, f64)], closed: bool, radius: f64, col: [u8; 3]) {
        if pts.len() < 2 {
            return;
        }
        for w in pts.windows(2) {
            self.line_mm(w[0].0, w[0].1, w[1].0, w[1].1, radius, col);
        }
        if closed && pts.len() >= 3 {
            let a = pts[pts.len() - 1];
            let b = pts[0];
            self.line_mm(a.0, a.1, b.0, b.1, radius, col);
        }
    }

    /// Crisp vector text rendered directly via `for_each_glyph_stroke` with thin AA strokes
    /// (`0.42 px` normal / `0.62 px` bold) and true lowercase descenders (`y = -0.333`).
    fn text_mm(
        &mut self,
        x_mm: f64,
        y_base_mm: f64,
        cap_h_mm: f64,
        col: [u8; 3],
        bold: bool,
        align: TextAlign,
        text: &str,
    ) {
        let count = text.chars().count();
        if count == 0 {
            return;
        }
        let cap_h = cap_h_mm * self.scale;
        let glyph_w = cap_h * (4.0 / 6.0);
        let step = cap_h * 0.85;
        let total_w = (count as f64) * step - (step - glyph_w);
        let x_px = self.px(x_mm);
        let start_x = match align {
            TextAlign::Start => x_px,
            TextAlign::Middle => x_px - total_w * 0.5,
            TextAlign::End => x_px - total_w,
        };
        let y_base = self.px(y_base_mm);
        let radius = if bold { R_TEXT_BOLD } else { R_TEXT_NORMAL };

        for (ci, ch) in text.chars().enumerate() {
            let gx = start_x + (ci as f64) * step;
            for_each_glyph_stroke(ch, |a, b| {
                let x0 = gx + a.0 * glyph_w;
                let y0 = y_base - a.1 * cap_h;
                let x1 = gx + b.0 * glyph_w;
                let y1 = y_base - b.1 * cap_h;
                draw_px_line_radius(&mut self.rgb, self.w, self.h, x0, y0, x1, y1, radius, col, 1.0);
            });
        }
    }
}

/// Render the board/circuit schematic to a deterministic zero-GPU PNG byte buffer.
/// Works in both Phase-1 circuit-only mode (`outline: None`) and Phase-2 PCB mode.
pub fn render_schematic_png(
    state: &BoardState,
    report: Option<&VerifyReport>,
) -> Result<Vec<u8>, CoreError> {
    let sheet = build_schematic(state, report);
    let phase_label = if state.outline.is_some() {
        format!("PHASE 2 · {}L PCB", state.layer_count())
    } else {
        sheet.title_block.phase_badge.clone()
    };
    Ok(render_sheet_png(&sheet, &phase_label))
}

/// Render all paginated schematic sheets (or the single root sheet when `sub_sheets` is empty)
/// as `(sheet_name, png_bytes)` pairs.
#[inline(never)]
pub fn render_schematic_png_sheets(sheet: &SchematicSheet) -> Vec<(String, Vec<u8>)> {
    if sheet.sub_sheets.is_empty() {
        vec![(
            format!("sheet_{}", sheet.sheet_index.max(1)),
            render_sheet_png(sheet, &sheet.title_block.phase_badge),
        )]
    } else {
        sheet
            .sub_sheets
            .iter()
            .map(|sub| {
                (
                    format!("sheet_{}", sub.sheet_index.max(1)),
                    render_sheet_png(sub, &sub.title_block.phase_badge),
                )
            })
            .collect()
    }
}

pub(crate) fn render_sheet_png(sheet: &SchematicSheet, phase_label: &str) -> Vec<u8> {
    let w_mm = step_to_mm(sheet.width_steps).max(10.0);
    let h_mm = step_to_mm(sheet.height_steps).max(10.0);
    // Locked v2.1 resolution: 8.0 px/mm capped by MAX_PNG_SCHEMATIC_DIM = 3360
    let scale = 8.0_f64.min((MAX_PNG_SCHEMATIC_DIM as f64) / w_mm.max(h_mm));
    let pw = ((w_mm * scale).round() as usize).clamp(MIN_PNG_DIM as usize, MAX_PNG_SCHEMATIC_DIM as usize);
    let ph = ((h_mm * scale).round() as usize).clamp(MIN_PNG_DIM as usize, MAX_PNG_SCHEMATIC_DIM as usize);

    let mut cv = Canvas::new(pw, ph, scale);

    // 1. Sheet frame + A..H / 1..6 ISO zone ticks
    draw_sheet_frame(&mut cv, sheet);

    // 2. Functional zone frames (dashed rectangles + uppercase titles)
    for zone in &sheet.zones {
        draw_zone_frame(&mut cv, zone);
    }

    // 3. Wires (emerald green)
    for w in &sheet.wires {
        cv.line_steps(w.a.0, w.a.1, w.b.0, w.b.1, R_LINE_WIRE, RGB_WIRE);
    }

    // 4. Junction dots
    for j in &sheet.junctions {
        cv.fill_circle_mm(step_to_mm(j.pos.0), step_to_mm(j.pos.1), 0.48, RGB_WIRE);
    }

    // 5. Symbols & annotations
    for sym in &sheet.symbols {
        draw_symbol(&mut cv, sym);
    }

    // 6. Power ports (GND 3-bar & upward Power rail T-bar/chevron)
    for pp in &sheet.power_ports {
        draw_power_port(&mut cv, pp);
    }

    // 7. Subtle #FLG power flag indicators
    for flg in &sheet.pwr_flags {
        draw_pwr_flag(&mut cv, flg);
    }

    // 8. No-connect blue X markers
    for nc in &sheet.no_connects {
        let cx = step_to_mm(nc.pos.0);
        let cy = step_to_mm(nc.pos.1);
        let d = 0.65;
        cv.line_mm(cx - d, cy - d, cx + d, cy + d, R_LINE_MED, RGB_NC);
        cv.line_mm(cx - d, cy + d, cx + d, cy - d, R_LINE_MED, RGB_NC);
    }

    // 9. Net labels + sheet-zone cross-ref [C2] + pill badges
    for lbl in &sheet.labels {
        draw_net_label(&mut cv, lbl);
    }

    // 10. Engineering title block + sign-off stamp
    draw_title_block(&mut cv, sheet, phase_label);

    // 11. ERC / Lint callout rings (topmost)
    for mk in &sheet.erc_markers {
        draw_erc_marker(&mut cv, mk);
    }

    encode_png_rgb(pw as u32, ph as u32, &cv.rgb)
}

// ---------------------------------------------------------------------------
// Sheet Border, Functional Zones & Title Block
// ---------------------------------------------------------------------------

fn draw_sheet_frame(cv: &mut Canvas, sheet: &SchematicSheet) {
    let om = step_to_mm(SHEET_FRAME_MARGIN_STEPS);
    let sw = step_to_mm(sheet.width_steps);
    let sh = step_to_mm(sheet.height_steps);
    let bx0 = step_to_mm(sheet.border_rect.min_x);
    let by0 = step_to_mm(sheet.border_rect.min_y);
    let bx1 = step_to_mm(sheet.border_rect.max_x);
    let by1 = step_to_mm(sheet.border_rect.max_y);

    cv.stroke_rect_mm(om, om, sw - 2.0 * om, sh - 2.0 * om, R_LINE_WIRE, RGB_BORDER);
    cv.stroke_rect_mm(bx0, by0, bx1 - bx0, by1 - by0, R_LINE_HEAVY, RGB_BORDER);

    // Columns A..H
    let bw = bx1 - bx0;
    let col_w = bw / (ZONE_COLS as f64);
    let top_mid_y = (om + by0) * 0.5;
    let bot_mid_y = (by1 + (sh - om)) * 0.5;
    for c in 0..ZONE_COLS {
        let x0 = bx0 + (c as f64) * col_w;
        if c > 0 {
            cv.line_mm(x0, om, x0, by0, R_LINE_THIN, RGB_TICK);
            cv.line_mm(x0, by1, x0, sh - om, R_LINE_THIN, RGB_TICK);
        }
        let ch = [(b'A' + c as u8)];
        let lbl = core::str::from_utf8(&ch).unwrap_or("A");
        let cx = x0 + col_w * 0.5;
        cv.text_mm(cx, top_mid_y + 0.85, 1.85, RGB_TICK, true, TextAlign::Middle, lbl);
        cv.text_mm(cx, bot_mid_y + 0.85, 1.85, RGB_TICK, true, TextAlign::Middle, lbl);
    }

    // Rows 1..6
    let bh = by1 - by0;
    let row_h = bh / (ZONE_ROWS as f64);
    let left_mid_x = (om + bx0) * 0.5;
    let right_mid_x = (bx1 + (sw - om)) * 0.5;
    for r in 0..ZONE_ROWS {
        let y0 = by0 + (r as f64) * row_h;
        if r > 0 {
            cv.line_mm(om, y0, bx0, y0, R_LINE_THIN, RGB_TICK);
            cv.line_mm(bx1, y0, sw - om, y0, R_LINE_THIN, RGB_TICK);
        }
        let ch = [(b'1' + r as u8)];
        let lbl = core::str::from_utf8(&ch).unwrap_or("1");
        let cy = y0 + row_h * 0.5 + 0.85;
        cv.text_mm(left_mid_x, cy, 1.85, RGB_TICK, true, TextAlign::Middle, lbl);
        cv.text_mm(right_mid_x, cy, 1.85, RGB_TICK, true, TextAlign::Middle, lbl);
    }
}

fn draw_zone_frame(cv: &mut Canvas, zone: &SchZoneFrame) {
    let x = step_to_mm(zone.rect.min_x);
    let y = step_to_mm(zone.rect.min_y);
    let w = step_to_mm(zone.rect.width());
    let h = step_to_mm(zone.rect.height());
    cv.fill_rect_mm(x, y, w, h, RGB_ZONE_FILL, 1.0);
    cv.dashed_rect_mm(x, y, w, h, 2.2, 1.4, R_LINE_MED, RGB_ZONE_STROKE);
    cv.text_mm(x + 2.0, y + 2.55, 1.45, RGB_ZONE_TITLE, true, TextAlign::Start, &zone.title);
}

fn draw_title_block(cv: &mut Canvas, sheet: &SchematicSheet, phase_label: &str) {
    let tb = &sheet.title_block;
    let r = sheet.title_block_rect;
    let x = step_to_mm(r.min_x);
    let y = step_to_mm(r.min_y);
    let w = step_to_mm(r.width());
    let h = step_to_mm(r.height());

    cv.fill_rect_mm(x, y, w, h, RGB_WHITE, 1.0);
    cv.stroke_rect_mm(x, y, w, h, R_LINE_HEAVY, RGB_NAVY);

    let y1 = y + 7.6;
    let y2 = y + 14.0;
    let y3 = y + 18.8;
    cv.line_mm(x, y1, x + w, y1, R_LINE_MED, RGB_ZONE_STROKE);
    cv.line_mm(x, y2, x + w, y2, R_LINE_MED, RGB_ZONE_STROKE);
    cv.line_mm(x, y3, x + w, y3, R_LINE_MED, RGB_ZONE_STROKE);

    // Row 0: Title + Phase/Stackup pill
    let title_str = truncate_chars(&tb.title, 30);
    cv.text_mm(x + 2.2, y + 5.0, 2.05, RGB_TEXT, true, TextAlign::Start, &title_str);

    let pill_w = ((phase_label.chars().count() as f64) * 0.98 + 3.6).clamp(18.0, 34.0);
    let pill_x = x + w - pill_w - 1.8;
    cv.fill_rect_mm(pill_x, y + 1.6, pill_w, 4.4, RGB_IC_FILL, 1.0);
    cv.stroke_rect_mm(pill_x, y + 1.6, pill_w, 4.4, R_LINE_MED, RGB_BORDER);
    cv.text_mm(
        pill_x + pill_w * 0.5,
        y + 4.35,
        1.10,
        RGB_NAVY,
        true,
        TextAlign::Middle,
        phase_label,
    );

    // Row 1: Stats + Sheet k/N + Sign-off Stamp
    let sheet_idx = sheet.sheet_index.max(1);
    let sheet_cnt = sheet.sheet_count.max(sheet_idx);
    let stats = format!(
        "Parts: {}  Nets: {}  {}  Sheet {}/{}",
        tb.part_count,
        tb.net_count,
        sheet.paper.kicad_paper_str(),
        sheet_idx,
        sheet_cnt
    );
    cv.text_mm(x + 2.2, y1 + 3.95, 1.27, RGB_VAL, false, TextAlign::Start, &stats);

    let (stamp_text, st_fill, st_stroke, st_col) = if tb.erc_errors > 0 {
        (
            format!("FAIL ERC={}", tb.erc_errors),
            RGB_RED_FILL,
            RGB_RED,
            RGB_RED,
        )
    } else if tb.lint_warnings > 0 {
        (
            format!("ERC=0 LINT={}", tb.lint_warnings),
            RGB_AMBER_FILL,
            RGB_AMBER,
            RGB_AMBER_TEXT,
        )
    } else {
        (
            "ERC=0 LINT=0".to_string(),
            RGB_GREEN_FILL,
            RGB_GREEN,
            RGB_GREEN_TEXT,
        )
    };
    let st_w = 27.5;
    let st_x = x + w - st_w - 1.8;
    cv.fill_rect_mm(st_x, y1 + 1.0, st_w, 4.5, st_fill, 1.0);
    cv.stroke_rect_mm(st_x, y1 + 1.0, st_w, 4.5, R_LINE_WIRE, st_stroke);
    cv.text_mm(
        st_x + st_w * 0.5,
        y1 + 3.85,
        1.27,
        st_col,
        true,
        TextAlign::Middle,
        &stamp_text,
    );

    // Row 2: Power-Tree Summary
    let pwr_line = truncate_chars(&format!("PWR: {}", tb.power_summary), 68);
    cv.text_mm(x + 2.2, y2 + 3.25, 1.12, RGB_NAVY, true, TextAlign::Start, &pwr_line);

    // Row 3: Top-5 Diagnostics or PASS message
    if tb.top_diagnostics.is_empty() {
        cv.text_mm(
            x + 2.2,
            y3 + 4.2,
            1.12,
            RGB_GREEN_TEXT,
            true,
            TextAlign::Start,
            "SIGN-OFF: ALL ERC & CIRCUIT LINT CHECKS PASSED",
        );
    } else {
        let mut dy = y3 + 2.15;
        for diag in tb.top_diagnostics.iter().take(5) {
            let line = truncate_chars(diag, 74);
            let col = if line.starts_with("[ERR]") {
                RGB_RED
            } else {
                RGB_AMBER_TEXT
            };
            cv.text_mm(x + 2.2, dy, 0.95, col, false, TextAlign::Start, &line);
            dy += 1.95;
        }
    }
}

// ---------------------------------------------------------------------------
// Symbols, Power Ports, Flags, Net Labels & ERC Markers
// ---------------------------------------------------------------------------

fn draw_symbol(cv: &mut Canvas, sym: &SchSymbol) {
    let cx = step_to_mm(sym.pos.0);
    let cy = step_to_mm(sym.pos.1);

    match sym.style {
        SymbolStyle::IcBox | SymbolStyle::ConnectorBox => draw_box_symbol(cv, sym),
        SymbolStyle::Resistor => draw_resistor(cv, sym, cx, cy),
        SymbolStyle::Capacitor => draw_capacitor(cv, sym, cx, cy),
        SymbolStyle::Inductor => draw_inductor(cv, sym, cx, cy),
        SymbolStyle::Diode | SymbolStyle::Led => draw_diode(cv, sym, cx, cy, sym.style == SymbolStyle::Led),
        SymbolStyle::Mosfet => draw_mosfet(cv, sym, cx, cy),
        SymbolStyle::Crystal => draw_crystal(cv, sym, cx, cy),
        SymbolStyle::Switch => draw_switch(cv, sym, cx, cy),
        SymbolStyle::TestPoint => draw_testpoint(cv, sym, cx, cy),
        SymbolStyle::PowerPort | SymbolStyle::GndPort | SymbolStyle::PwrFlag => {}
    }

    draw_symbol_labels(cv, sym);

    if sym.dnp {
        let r = sym.body_rect;
        let x0 = step_to_mm(r.min_x) - 0.4;
        let y0 = step_to_mm(r.min_y) - 0.4;
        let x1 = step_to_mm(r.max_x) + 0.4;
        let y1 = step_to_mm(r.max_y) + 0.4;
        cv.line_mm(x0, y0, x1, y1, R_LINE_HEAVY, RGB_RED);
        cv.line_mm(x0, y1, x1, y0, R_LINE_HEAVY, RGB_RED);
        let (dx, dy) = dnp_badge_pos_mm(sym);
        cv.text_mm(dx, dy, 1.05, RGB_RED, true, TextAlign::Start, "[DNP]");
    }
}

fn dnp_badge_pos_mm(sym: &SchSymbol) -> (f64, f64) {
    let r = sym.body_rect;
    let gap = 1.5 * 1.27;
    match sym.style {
        SymbolStyle::IcBox | SymbolStyle::ConnectorBox => {
            let x = step_to_mm(r.min_x) + 0.4;
            let y = step_to_mm(r.min_y) - 2.35;
            (x + est_text_w_mm(&sym.refdes, 1.40) + gap, y)
        }
        SymbolStyle::Crystal => {
            let cx = step_to_mm(sym.pos.0);
            let y = step_to_mm(r.min_y) - 2.35;
            (cx + est_text_w_mm(&sym.refdes, 1.27) * 0.5 + gap, y)
        }
        SymbolStyle::TestPoint => {
            let x = step_to_mm(r.max_x) + 0.9;
            let y = step_to_mm(sym.pos.1) - 0.1;
            (x + est_text_w_mm(&sym.refdes, 1.20) + gap, y)
        }
        _ if sym.vertical => {
            let x = step_to_mm(r.max_x) + 1.0;
            let y = step_to_mm(sym.pos.1) - 1.15;
            (x + est_text_w_mm(&sym.refdes, 1.27) + gap, y)
        }
        _ => {
            let cx = step_to_mm(sym.pos.0);
            let y = step_to_mm(r.min_y) - 0.90;
            (cx + est_text_w_mm(&sym.refdes, 1.27) * 0.5 + gap, y)
        }
    }
}

fn draw_box_symbol(cv: &mut Canvas, sym: &SchSymbol) {
    let r = sym.body_rect;
    let x = step_to_mm(r.min_x);
    let y = step_to_mm(r.min_y);
    let w = step_to_mm(r.width());
    let h = step_to_mm(r.height());
    let fill = if sym.style == SymbolStyle::ConnectorBox {
        RGB_CONN_FILL
    } else {
        RGB_IC_FILL
    };
    cv.fill_rect_mm(x, y, w, h, fill, 1.0);
    cv.stroke_rect_mm(x, y, w, h, R_LINE_WIRE, RGB_NAVY);

    if sym.style == SymbolStyle::ConnectorBox {
        cv.fill_rect_mm(x + 0.15, y + 0.15, 0.75, (h - 0.3).max(0.2), RGB_NAVY, 1.0);
    }

    for p in &sym.pins {
        let tx = step_to_mm(p.tip_pos.0);
        let ty = step_to_mm(p.tip_pos.1);
        let bx = step_to_mm(p.body_pos.0);
        let by = step_to_mm(p.body_pos.1);
        cv.line_mm(tx, ty, bx, by, R_LINE_MED, RGB_PIN);

        match p.side {
            PinSide::Left => {
                cv.text_mm((tx + bx) * 0.5, ty - 0.42, 0.88, RGB_MUTED, false, TextAlign::Middle, &p.pad_id);
                cv.text_mm(bx + 1.0, by + 0.40, 1.02, RGB_NAVY, false, TextAlign::Start, &p.display_name);
            }
            PinSide::Right => {
                cv.text_mm((tx + bx) * 0.5, ty - 0.42, 0.88, RGB_MUTED, false, TextAlign::Middle, &p.pad_id);
                cv.text_mm(bx - 1.0, by + 0.40, 1.02, RGB_NAVY, false, TextAlign::End, &p.display_name);
            }
            PinSide::Top => {
                cv.text_mm(tx + 0.45, (ty + by) * 0.5, 0.88, RGB_MUTED, false, TextAlign::Start, &p.pad_id);
                cv.text_mm(bx, by + 1.3, 1.0, RGB_NAVY, false, TextAlign::Middle, &p.display_name);
            }
            PinSide::Bottom => {
                cv.text_mm(tx + 0.45, (ty + by) * 0.5, 0.88, RGB_MUTED, false, TextAlign::Start, &p.pad_id);
                cv.text_mm(bx, by - 0.5, 1.0, RGB_NAVY, false, TextAlign::Middle, &p.display_name);
            }
        }
    }
}

fn draw_pin_leads(cv: &mut Canvas, sym: &SchSymbol) {
    for p in &sym.pins {
        cv.line_steps(p.tip_pos.0, p.tip_pos.1, p.body_pos.0, p.body_pos.1, R_LINE_MED, RGB_PIN);
    }
}

fn draw_resistor(cv: &mut Canvas, sym: &SchSymbol, cx: f64, cy: f64) {
    draw_pin_leads(cv, sym);
    let step = 1.27;
    let pts: [(f64, f64); 8] = if sym.vertical {
        [
            (cx, cy - 2.0 * step),
            (cx - 0.72 * step, cy - 1.50 * step),
            (cx + 0.72 * step, cy - 0.90 * step),
            (cx - 0.72 * step, cy - 0.30 * step),
            (cx + 0.72 * step, cy + 0.30 * step),
            (cx - 0.72 * step, cy + 0.90 * step),
            (cx + 0.72 * step, cy + 1.50 * step),
            (cx, cy + 2.0 * step),
        ]
    } else {
        [
            (cx - 2.0 * step, cy),
            (cx - 1.50 * step, cy - 0.72 * step),
            (cx - 0.90 * step, cy + 0.72 * step),
            (cx - 0.30 * step, cy - 0.72 * step),
            (cx + 0.30 * step, cy + 0.72 * step),
            (cx + 0.90 * step, cy - 0.72 * step),
            (cx + 1.50 * step, cy + 0.72 * step),
            (cx + 2.0 * step, cy),
        ]
    };
    cv.poly_mm(&pts, false, R_LINE_WIRE, RGB_NAVY);
}

fn draw_capacitor(cv: &mut Canvas, sym: &SchSymbol, cx: f64, cy: f64) {
    // Non-polarized parallel plates || with ZERO '+' polarity marks!
    let gap = 0.42 * 1.27;
    let half_plate = 1.05 * 1.27;
    if sym.vertical {
        for p in &sym.pins {
            let tx = step_to_mm(p.tip_pos.0);
            let ty = step_to_mm(p.tip_pos.1);
            let py = if p.side == PinSide::Top { cy - gap } else { cy + gap };
            cv.line_mm(tx, ty, cx, py, R_LINE_MED, RGB_PIN);
        }
        cv.line_mm(cx - half_plate, cy - gap, cx + half_plate, cy - gap, R_LINE_HEAVY, RGB_NAVY);
        cv.line_mm(cx - half_plate, cy + gap, cx + half_plate, cy + gap, R_LINE_HEAVY, RGB_NAVY);
    } else {
        for p in &sym.pins {
            let tx = step_to_mm(p.tip_pos.0);
            let ty = step_to_mm(p.tip_pos.1);
            let px = if p.side == PinSide::Left { cx - gap } else { cx + gap };
            cv.line_mm(tx, ty, px, cy, R_LINE_MED, RGB_PIN);
        }
        cv.line_mm(cx - gap, cy - half_plate, cx - gap, cy + half_plate, R_LINE_HEAVY, RGB_NAVY);
        cv.line_mm(cx + gap, cy - half_plate, cx + gap, cy + half_plate, R_LINE_HEAVY, RGB_NAVY);
    }
}

fn draw_inductor(cv: &mut Canvas, sym: &SchSymbol, cx: f64, cy: f64) {
    draw_pin_leads(cv, sym);
    let step = 1.27;
    let r = 0.5 * step;
    let segs = 8usize;
    let mut pts = Vec::with_capacity(4 * segs + 1);
    for coil in 0..4 {
        for k in 0..=segs {
            if coil > 0 && k == 0 {
                continue;
            }
            let theta = core::f64::consts::PI * (k as f64) / (segs as f64);
            if sym.vertical {
                let y_mid = cy - 1.5 * step + (coil as f64) * step;
                let px = cx + r * theta.sin();
                let py = y_mid - r * theta.cos();
                pts.push((px, py));
            } else {
                let x_mid = cx - 1.5 * step + (coil as f64) * step;
                let px = x_mid - r * theta.cos();
                let py = cy - r * theta.sin();
                pts.push((px, py));
            }
        }
    }
    cv.poly_mm(&pts, false, R_LINE_WIRE, RGB_NAVY);
}

fn draw_diode(cv: &mut Canvas, sym: &SchSymbol, cx: f64, cy: f64, is_led: bool) {
    for p in &sym.pins {
        cv.line_mm(
            step_to_mm(p.tip_pos.0),
            step_to_mm(p.tip_pos.1),
            cx,
            cy,
            R_LINE_MED,
            RGB_PIN,
        );
    }
    let k_side = diode_cathode_side(sym);
    let h = 1.0 * 1.27;
    let w = 0.95 * 1.27;
    let (tri, bar_a, bar_b) = match k_side {
        PinSide::Right => (
            [(cx - h, cy - w), (cx - h, cy + w), (cx + h, cy)],
            (cx + h, cy - w),
            (cx + h, cy + w),
        ),
        PinSide::Left => (
            [(cx + h, cy - w), (cx + h, cy + w), (cx - h, cy)],
            (cx - h, cy - w),
            (cx - h, cy + w),
        ),
        PinSide::Bottom => (
            [(cx - w, cy - h), (cx + w, cy - h), (cx, cy + h)],
            (cx - w, cy + h),
            (cx + w, cy + h),
        ),
        PinSide::Top => (
            [(cx - w, cy + h), (cx + w, cy + h), (cx, cy - h)],
            (cx - w, cy - h),
            (cx + w, cy - h),
        ),
    };
    cv.fill_triangle_mm(tri, RGB_IC_FILL);
    cv.poly_mm(&tri, true, R_LINE_WIRE, RGB_NAVY);
    cv.line_mm(bar_a.0, bar_a.1, bar_b.0, bar_b.1, R_LINE_HEAVY, RGB_NAVY);

    if is_led {
        let arrows: [((f64, f64), (f64, f64)); 2] = if sym.vertical {
            [
                ((cx - 1.35, cy - 0.1), (cx - 2.65, cy + 0.9)),
                ((cx - 1.35, cy + 0.85), (cx - 2.65, cy + 1.85)),
            ]
        } else {
            [
                ((cx - 0.4, cy - 1.35), (cx + 0.6, cy - 2.55)),
                ((cx + 0.55, cy - 1.35), (cx + 1.55, cy - 2.55)),
            ]
        };
        for ((ax, ay), (bx, by)) in arrows {
            cv.line_mm(ax, ay, bx, by, R_LINE_MED, RGB_AMBER);
            let dx = bx - ax;
            let dy = by - ay;
            let len = dx.hypot(dy).max(1e-6);
            let ux = dx / len;
            let uy = dy / len;
            let px = -uy;
            let py = ux;
            let head = [
                (bx, by),
                (bx - 0.55 * ux + 0.28 * px, by - 0.55 * uy + 0.28 * py),
                (bx - 0.55 * ux - 0.28 * px, by - 0.55 * uy - 0.28 * py),
            ];
            cv.fill_triangle_mm(head, RGB_AMBER);
        }
    }
}

#[inline(never)]
fn draw_mosfet(cv: &mut Canvas, sym: &SchSymbol, cx: f64, cy: f64) {
    draw_pin_leads(cv, sym);
    let xg = cx - 1.40;
    let xch = cx - 0.50;
    let xd = cx + 2.54;
    // Gate horizontal continuation + vertical gate plate
    cv.line_mm(cx - 2.54, cy, xg, cy, R_LINE_MED, RGB_PIN);
    cv.line_mm(xg, cy - 1.78, xg, cy + 1.78, R_LINE_HEAVY, RGB_NAVY);
    // 3-dash vertical N-channel semiconductor bar
    cv.line_mm(xch, cy - 2.03, xch, cy - 1.02, R_LINE_HEAVY, RGB_NAVY);
    cv.line_mm(xch, cy - 0.51, xch, cy + 0.51, R_LINE_HEAVY, RGB_NAVY);
    cv.line_mm(xch, cy + 1.02, xch, cy + 2.03, R_LINE_HEAVY, RGB_NAVY);
    // Drain & Source arms + internal body tie to Source
    cv.line_mm(xch, cy - 1.52, xd, cy - 1.52, R_LINE_WIRE, RGB_NAVY);
    cv.line_mm(xd, cy - 1.52, xd, cy - 2.54, R_LINE_WIRE, RGB_NAVY);
    cv.line_mm(xch, cy + 1.52, xd, cy + 1.52, R_LINE_WIRE, RGB_NAVY);
    cv.line_mm(xd, cy + 1.52, xd, cy + 2.54, R_LINE_WIRE, RGB_NAVY);
    cv.line_mm(xch, cy, xd, cy, R_LINE_MED, RGB_NAVY);
    cv.line_mm(xd, cy, xd, cy + 1.52, R_LINE_MED, RGB_NAVY);
    cv.fill_circle_mm(xd, cy + 1.52, 0.28, RGB_NAVY);
    // N-channel inward body arrow pointing left toward channel
    let arrow = [
        (xch + 0.05, cy),
        (xch + 1.25, cy - 0.55),
        (xch + 1.25, cy + 0.55),
    ];
    cv.fill_triangle_mm(arrow, RGB_NAVY);
}

fn draw_crystal(cv: &mut Canvas, sym: &SchSymbol, cx: f64, cy: f64) {
    let step = 1.27;
    for p in &sym.pins {
        let tx = step_to_mm(p.tip_pos.0);
        let ty = step_to_mm(p.tip_pos.1);
        match p.side {
            PinSide::Left => cv.line_mm(tx, ty, cx - 1.15 * step, cy, R_LINE_MED, RGB_PIN),
            PinSide::Right => cv.line_mm(tx, ty, cx + 1.15 * step, cy, R_LINE_MED, RGB_PIN),
            PinSide::Bottom => cv.line_mm(tx, ty, tx, cy + 1.9 * step, R_LINE_MED, RGB_PIN),
            PinSide::Top => cv.line_mm(tx, ty, tx, cy - 1.9 * step, R_LINE_MED, RGB_PIN),
        }
    }
    let ph = 1.25 * step;
    cv.line_mm(cx - 1.15 * step, cy - ph, cx - 1.15 * step, cy + ph, R_LINE_WIRE, RGB_NAVY);
    cv.line_mm(cx + 1.15 * step, cy - ph, cx + 1.15 * step, cy + ph, R_LINE_WIRE, RGB_NAVY);
    let bw = 1.2 * step;
    let bh = 2.9 * step;
    cv.fill_rect_mm(cx - bw * 0.5, cy - bh * 0.5, bw, bh, RGB_IC_FILL, 1.0);
    cv.stroke_rect_mm(cx - bw * 0.5, cy - bh * 0.5, bw, bh, R_LINE_WIRE, RGB_NAVY);
    if sym.pins.iter().any(|p| p.side == PinSide::Bottom) {
        cv.line_mm(
            cx - 2.0 * step,
            cy + 1.9 * step,
            cx + 2.0 * step,
            cy + 1.9 * step,
            R_LINE_MED,
            RGB_MUTED,
        );
    }
}

fn draw_switch(cv: &mut Canvas, sym: &SchSymbol, cx: f64, cy: f64) {
    let step = 1.27;
    if sym.vertical {
        let y_top = cy - 1.25 * step;
        let y_bot = cy + 1.25 * step;
        for p in &sym.pins {
            let tx = step_to_mm(p.tip_pos.0);
            let ty = step_to_mm(p.tip_pos.1);
            match p.side {
                PinSide::Top => cv.line_mm(tx, ty, cx, y_top, R_LINE_MED, RGB_PIN),
                PinSide::Bottom => cv.line_mm(tx, ty, cx, y_bot, R_LINE_MED, RGB_PIN),
                _ => cv.line_steps(p.tip_pos.0, p.tip_pos.1, p.body_pos.0, p.body_pos.1, R_LINE_MED, RGB_PIN),
            }
        }
        cv.fill_circle_mm(cx, y_top, 0.34, RGB_PAPER);
        cv.stroke_ring_mm(cx, y_top, 0.34, R_LINE_MED, RGB_NAVY);
        cv.fill_circle_mm(cx, y_bot, 0.34, RGB_PAPER);
        cv.stroke_ring_mm(cx, y_bot, 0.34, R_LINE_MED, RGB_NAVY);
        cv.line_mm(cx, y_top, cx - 1.05 * step, y_bot - 0.15 * step, R_LINE_WIRE, RGB_NAVY);
        cv.line_mm(cx - 0.55 * step, cy, cx - 1.45 * step, cy, R_LINE_MED, RGB_NAVY);
        cv.line_mm(cx - 1.45 * step, cy - 0.65 * step, cx - 1.45 * step, cy + 0.65 * step, R_LINE_WIRE, RGB_NAVY);
    } else {
        let x_l = cx - 1.25 * step;
        let x_r = cx + 1.25 * step;
        for p in &sym.pins {
            let tx = step_to_mm(p.tip_pos.0);
            let ty = step_to_mm(p.tip_pos.1);
            match p.side {
                PinSide::Left => cv.line_mm(tx, ty, x_l, cy, R_LINE_MED, RGB_PIN),
                PinSide::Right => cv.line_mm(tx, ty, x_r, cy, R_LINE_MED, RGB_PIN),
                _ => cv.line_steps(p.tip_pos.0, p.tip_pos.1, p.body_pos.0, p.body_pos.1, R_LINE_MED, RGB_PIN),
            }
        }
        cv.fill_circle_mm(x_l, cy, 0.34, RGB_PAPER);
        cv.stroke_ring_mm(x_l, cy, 0.34, R_LINE_MED, RGB_NAVY);
        cv.fill_circle_mm(x_r, cy, 0.34, RGB_PAPER);
        cv.stroke_ring_mm(x_r, cy, 0.34, R_LINE_MED, RGB_NAVY);
        cv.line_mm(x_l, cy, x_r - 0.15 * step, cy - 1.05 * step, R_LINE_WIRE, RGB_NAVY);
        cv.line_mm(cx, cy - 0.55 * step, cx, cy - 1.45 * step, R_LINE_MED, RGB_NAVY);
        cv.line_mm(cx - 0.65 * step, cy - 1.45 * step, cx + 0.65 * step, cy - 1.45 * step, R_LINE_WIRE, RGB_NAVY);
    }
}

fn draw_testpoint(cv: &mut Canvas, sym: &SchSymbol, cx: f64, cy: f64) {
    draw_pin_leads(cv, sym);
    cv.fill_circle_mm(cx, cy, 1.05, RGB_IC_FILL);
    cv.stroke_ring_mm(cx, cy, 1.05, R_LINE_WIRE, RGB_NAVY);
    cv.fill_circle_mm(cx, cy, 0.32, RGB_NAVY);
}

fn value_with_rating(sym: &SchSymbol) -> String {
    match &sym.rating_text {
        Some(r) if !r.is_empty() => format!("{} {}", sym.value, r),
        _ => sym.value.clone(),
    }
}

fn draw_symbol_labels(cv: &mut Canvas, sym: &SchSymbol) {
    let r = sym.body_rect;
    let val_str = value_with_rating(sym);

    match sym.style {
        SymbolStyle::IcBox | SymbolStyle::ConnectorBox => {
            let x = step_to_mm(r.min_x) + 0.4;
            let y_top = step_to_mm(r.min_y);
            let y_bot = step_to_mm(r.max_y);
            cv.text_mm(x, y_top - 2.35, 1.40, RGB_TEXT, true, TextAlign::Start, &sym.refdes);
            cv.text_mm(x, y_top - 0.80, 1.12, RGB_VAL, false, TextAlign::Start, &val_str);
            if !sym.pkg_lcsc_text.is_empty() {
                cv.text_mm(x, y_bot + 1.55, 0.95, RGB_MUTED, false, TextAlign::Start, &sym.pkg_lcsc_text);
            }
        }
        SymbolStyle::Crystal => {
            let cx = step_to_mm(sym.pos.0);
            let y_top = step_to_mm(r.min_y);
            cv.text_mm(cx, y_top - 2.35, 1.27, RGB_TEXT, true, TextAlign::Middle, &sym.refdes);
            cv.text_mm(cx, y_top - 0.90, 1.02, RGB_VAL, false, TextAlign::Middle, &val_str);
            if !sym.pkg_lcsc_text.is_empty() {
                cv.text_mm(cx, y_top - 3.65, 0.88, RGB_MUTED, false, TextAlign::Middle, &sym.pkg_lcsc_text);
            }
        }
        SymbolStyle::TestPoint => {
            let x = step_to_mm(r.max_x) + 0.9;
            let cy = step_to_mm(sym.pos.1);
            cv.text_mm(x, cy - 0.1, 1.20, RGB_TEXT, true, TextAlign::Start, &sym.refdes);
            cv.text_mm(x, cy + 1.2, 0.95, RGB_MUTED, false, TextAlign::Start, &sym.value);
        }
        _ if sym.vertical => {
            let x = step_to_mm(r.max_x) + 1.0;
            let cy = step_to_mm(sym.pos.1);
            cv.text_mm(x, cy - 1.15, 1.27, RGB_TEXT, true, TextAlign::Start, &sym.refdes);
            cv.text_mm(x, cy + 0.35, 1.02, RGB_VAL, false, TextAlign::Start, &val_str);
            if !sym.pkg_lcsc_text.is_empty() {
                cv.text_mm(x, cy + 1.60, 0.88, RGB_MUTED, false, TextAlign::Start, &sym.pkg_lcsc_text);
            }
        }
        _ => {
            let cx = step_to_mm(sym.pos.0);
            let y_top = step_to_mm(r.min_y);
            let y_bot = step_to_mm(r.max_y);
            cv.text_mm(cx, y_top - 0.90, 1.27, RGB_TEXT, true, TextAlign::Middle, &sym.refdes);
            cv.text_mm(cx, y_bot + 1.45, 1.02, RGB_VAL, false, TextAlign::Middle, &val_str);
            if !sym.pkg_lcsc_text.is_empty() {
                cv.text_mm(cx, y_bot + 2.65, 0.88, RGB_MUTED, false, TextAlign::Middle, &sym.pkg_lcsc_text);
            }
        }
    }
}

fn draw_power_port(cv: &mut Canvas, pp: &SchPowerPort) {
    let x = step_to_mm(pp.pos.0);
    let y = step_to_mm(pp.pos.1);
    if pp.is_gnd {
        cv.line_mm(x, y, x, y + 1.27, R_LINE_WIRE, RGB_NAVY);
        cv.line_mm(x - 1.55, y + 1.27, x + 1.55, y + 1.27, R_LINE_HEAVY, RGB_NAVY);
        cv.line_mm(x - 0.98, y + 2.02, x + 0.98, y + 2.02, R_LINE_WIRE, RGB_NAVY);
        cv.line_mm(x - 0.42, y + 2.77, x + 0.42, y + 2.77, R_LINE_MED, RGB_NAVY);
        cv.text_mm(x, y + 4.05, 0.98, RGB_NAVY, true, TextAlign::Middle, &pp.net);
    } else if pp.up {
        cv.line_mm(x, y, x, y - 1.55, R_LINE_WIRE, RGB_PWR);
        cv.line_mm(x - 1.45, y - 1.55, x + 1.45, y - 1.55, R_LINE_HEAVY, RGB_PWR);
        let chev = [(x - 0.85, y - 0.70), (x, y - 1.55), (x + 0.85, y - 0.70)];
        cv.poly_mm(&chev, false, R_LINE_WIRE, RGB_PWR);
        cv.text_mm(x, y - 2.20, 1.15, RGB_PWR, true, TextAlign::Middle, &pp.net);
    } else {
        cv.line_mm(x, y, x, y + 1.55, R_LINE_WIRE, RGB_PWR);
        cv.line_mm(x - 1.45, y + 1.55, x + 1.45, y + 1.55, R_LINE_HEAVY, RGB_PWR);
        cv.text_mm(x, y + 2.95, 1.15, RGB_PWR, true, TextAlign::Middle, &pp.net);
    }
}

fn draw_pwr_flag(cv: &mut Canvas, flg: &SchPwrFlag) {
    let x = step_to_mm(flg.pos.0);
    let y = step_to_mm(flg.pos.1);
    let d = 0.55;
    let diamond = [(x, y - d), (x + d, y), (x, y + d), (x - d, y)];
    cv.poly_mm(&diamond, true, R_LINE_MED, RGB_FLG);
    cv.text_mm(x + 0.85, y - 0.65, 0.78, RGB_FLG, false, TextAlign::Start, "#FLG");
}

#[inline]
fn est_text_w_mm(text: &str, h_mm: f64) -> f64 {
    let n = text.chars().count();
    if n == 0 {
        0.0
    } else {
        (n as f64) * h_mm * 0.85 - h_mm * (0.85 - 4.0 / 6.0)
    }
}

fn draw_net_label(cv: &mut Canvas, lbl: &SchLabel) {
    let x = step_to_mm(lbl.pos.0);
    let y = step_to_mm(lbl.pos.1);
    let net_h = 1.15;
    let cr_h = 0.95;
    let badge_h = 1.72; // <= 1.90 mm (< 2.54 mm pin pitch)
    let net_w = est_text_w_mm(&lbl.text, net_h);

    let cr_raw = lbl.cross_ref.as_deref().filter(|c| !c.is_empty());
    let cr_is_sheet = cr_raw.is_some_and(is_cross_sheet_ref);
    let cr_str = cr_raw.map(|c| format!("[{}]", c));
    let cr_w = cr_str.as_deref().map_or(0.0, |c| est_text_w_mm(c, cr_h));
    let cr_col = if cr_is_sheet { RGB_NC } else { RGB_MUTED };
    let badge_w = lbl
        .badge
        .as_deref()
        .map_or(0.0, |b| est_text_w_mm(b, 0.88) + 1.4);

    let gap = 1.27;
    let base_y = y - 0.14;

    match lbl.dir {
        LabelDir::Right => {
            let mut cx = x + 0.45;
            cv.line_mm(x, y, cx + net_w, y, R_LINE_THIN, RGB_WIRE);
            cv.text_mm(cx, base_y, net_h, RGB_TEXT, true, TextAlign::Start, &lbl.text);
            cx += net_w;
            if let Some(ref cr) = cr_str {
                cx += gap;
                cv.text_mm(cx, base_y, cr_h, cr_col, cr_is_sheet, TextAlign::Start, cr);
                cx += cr_w;
            }
            if let Some(ref badge) = lbl.badge {
                cx += gap;
                draw_badge_pill(cv, cx, y - badge_h * 0.5, badge_w, badge_h, badge);
            }
        }
        LabelDir::Left => {
            let mut cx = x - 0.45;
            cv.line_mm(cx - net_w, y, x, y, R_LINE_THIN, RGB_WIRE);
            cv.text_mm(cx, base_y, net_h, RGB_TEXT, true, TextAlign::End, &lbl.text);
            cx -= net_w;
            if let Some(ref cr) = cr_str {
                cx -= gap;
                cv.text_mm(cx, base_y, cr_h, cr_col, cr_is_sheet, TextAlign::End, cr);
                cx -= cr_w;
            }
            if let Some(ref badge) = lbl.badge {
                cx -= gap;
                draw_badge_pill(cv, cx - badge_w, y - badge_h * 0.5, badge_w, badge_h, badge);
            }
        }
    }
}

fn draw_badge_pill(cv: &mut Canvas, x: f64, y: f64, w: f64, h: f64, text: &str) {
    let is_imp = text.contains("DIFF") || text.contains('Ω');
    let (fill, stroke, col) = if is_imp {
        (RGB_BLUE_FILL, RGB_BLUE_STROKE, RGB_BLUE_TEXT)
    } else {
        (RGB_RED_FILL, RGB_RED, RGB_PWR)
    };
    cv.fill_rect_mm(x, y, w, h, fill, 1.0);
    cv.stroke_rect_mm(x, y, w, h, R_LINE_MED, stroke);
    cv.text_mm(x + w * 0.5, y + h * 0.74, 0.88, col, true, TextAlign::Middle, text);
}

fn draw_erc_marker(cv: &mut Canvas, mk: &SchErcMarker) {
    let cx = step_to_mm(mk.pos.0);
    let cy = step_to_mm(mk.pos.1);
    if mk.severity == Severity::Error {
        let r = 2.35;
        cv.stroke_ring_mm(cx, cy, r, 1.40, RGB_RED);
        let tw = 4.4;
        let tx = cx + r * 0.75;
        let ty = cy - r * 0.95 - 1.5;
        cv.fill_rect_mm(tx, ty, tw, 1.85, RGB_RED, 1.0);
        cv.text_mm(tx + tw * 0.5, ty + 1.35, 0.92, RGB_WHITE, true, TextAlign::Middle, "ERC");
    } else {
        // Subtle amber thin ring + center dot (NO bulky LINT box obscuring adjacent labels).
        cv.stroke_ring_mm(cx, cy, 1.45, 0.85, RGB_AMBER);
        cv.fill_circle_mm(cx, cy, 0.35, RGB_AMBER);
    }
}

fn truncate_chars(s: &str, max_chars: usize) -> String {
    let mut it = s.chars();
    let mut out = String::new();
    for _ in 0..max_chars {
        match it.next() {
            Some(c) => out.push(c),
            None => return out,
        }
    }
    if it.next().is_some() && max_chars >= 3 {
        let keep = max_chars - 3;
        let mut t: String = s.chars().take(keep).collect();
        t.push_str("...");
        t
    } else {
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tracera_core::SchRect;

    #[test]
    fn test_dnp_badge_never_overlaps_value_or_refdes_png() {
        let sym = SchSymbol {
            refdes: "J_AIN".into(),
            kicad_ref: "J_AIN1".into(),
            value: "JST-PH-4".into(),
            lcsc: None,
            mpn: None,
            rating_text: None,
            pkg_lcsc_text: "JST_PH_4P".into(),
            footprint_name: "JST_PH_4P".into(),
            sym_uuid: "00000000-0000-5000-8000-000000000000".into(),
            style: SymbolStyle::ConnectorBox,
            vertical: false,
            dnp: true,
            pos: (20, 20),
            body_rect: SchRect::new(16, 16, 24, 28),
            pins: Vec::new(),
        };
        let (dx, dy) = dnp_badge_pos_mm(&sym);
        let ref_x = step_to_mm(sym.body_rect.min_x) + 0.4;
        let ref_y = step_to_mm(sym.body_rect.min_y) - 2.35;
        let val_y = step_to_mm(sym.body_rect.min_y) - 0.80;
        assert!((dy - ref_y).abs() < 1e-6, "[DNP] must sit on RefDes row");
        assert!(val_y - dy >= 1.5, "[DNP] must stay clearly above Value line");
        assert!(
            dx >= ref_x + est_text_w_mm(&sym.refdes, 1.40) + 1.5 * 1.27 - 1e-6,
            "[DNP] must sit >= 1.5 steps right of RefDes"
        );
    }

    #[test]
    fn test_png_local_wires_junctions_cross_refs_and_multi_sheet_rendering() {
        use std::collections::{BTreeMap, BTreeSet};
        use std::sync::Arc;
        use tracera_core::{
            Component, HoleType, Layer, MountType, Net, NetClass, Pad, PadRef, PadShape, PinType,
            Pt, RectNm, SchJunction, SchWire,
        };

        // 1. Sheet with local Manhattan wires, junction dot, and cross-sheet [S2] label
        let base_sheet = build_schematic(&BoardState::new(), None);
        let base_png = render_sheet_png(&base_sheet, "PHASE 1 · CIRCUIT");
        assert_eq!(&base_png[..8], b"\x89PNG\r\n\x1a\n");

        let mut rich_sheet = base_sheet.clone();
        rich_sheet.sheet_index = 2;
        rich_sheet.sheet_count = 3;
        rich_sheet.wires.push(SchWire { a: (24, 24), b: (36, 24), net: "SDA".into() });
        rich_sheet.wires.push(SchWire { a: (36, 24), b: (36, 32), net: "SDA".into() });
        rich_sheet.junctions.push(SchJunction { pos: (36, 24), net: "SDA".into() });
        rich_sheet.labels.push(SchLabel {
            pos: (36, 32),
            text: "USB_DP".into(),
            dir: LabelDir::Right,
            cross_ref: Some("S1,S3".into()),
            badge: None,
        });
        let rich_png = render_sheet_png(&rich_sheet, "PHASE 1 · CIRCUIT");
        assert_eq!(&rich_png[..8], b"\x89PNG\r\n\x1a\n");
        assert_ne!(
            base_png, rich_png,
            "local wires, junction dot, [S1,S3] cross-ref, and Sheet 2/3 title block must visibly render into PNG"
        );
        // Determinism check
        assert_eq!(rich_png, render_sheet_png(&rich_sheet, "PHASE 1 · CIRCUIT"));

        // 2. Multi-sheet paginated PNG rendering on >48-part circuit
        let mk_pad = |id: &str, pt: PinType| Pad {
            id: id.to_string(),
            pos: Pt::new(0, 0),
            size: (600_000, 600_000),
            rot_mdeg: 0,
            shape: PadShape::Rect,
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![],
            pin_type: pt,
            thermal_relief: true,
            fine_pitch: false,
        };
        let mk_comp = |rd: &str, fp: &str, val: &str, grp: &str, pads: Vec<Pad>| Component {
            refdes: rd.to_string(),
            footprint_name: fp.to_string(),
            value: val.to_string(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: Some(grp.to_string()),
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
            courtyard: RectNm::new(0, 0, 0, 0),
            body: RectNm::new(0, 0, 0, 0),
            pads,
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        };

        let mut st = BoardState::new();
        let mut comps = BTreeMap::new();
        comps.insert(
            "J_USB".into(),
            mk_comp("J_USB", "USB_C_Receptacle_16P", "USB-C", "usb", vec![
                mk_pad("1", PinType::PwrOut),
                mk_pad("2", PinType::PwrIn),
                mk_pad("3", PinType::Bidir),
            ]),
        );
        comps.insert(
            "U1".into(),
            mk_comp("U1", "QFN-32", "MCU", "mcu", vec![
                mk_pad("1", PinType::PwrIn),
                mk_pad("2", PinType::PwrIn),
                mk_pad("3", PinType::Bidir),
            ]),
        );
        let mut v33 = vec![PadRef::new("J_USB", "1"), PadRef::new("U1", "1")];
        let mut gnd = vec![PadRef::new("J_USB", "2"), PadRef::new("U1", "2")];
        for i in 1..=50usize {
            let rd = format!("C{}", i);
            let grp = if i % 2 == 0 { "power" } else { "mcu" };
            comps.insert(
                rd.clone(),
                mk_comp(&rd, "CAP_0603", "100nF", grp, vec![
                    mk_pad("1", PinType::Passive),
                    mk_pad("2", PinType::Passive),
                ]),
            );
            v33.push(PadRef::new(rd.clone(), "1"));
            gnd.push(PadRef::new(rd, "2"));
        }
        st.components = Arc::new(comps);
        let mut nets = BTreeMap::new();
        nets.insert("3V3".into(), Net { name: "3V3".into(), pads: v33, class: NetClass::default(), power_source: false });
        nets.insert("GND".into(), Net { name: "GND".into(), pads: gnd, class: NetClass::default(), power_source: false });
        nets.insert("USB_DP".into(), Net { name: "USB_DP".into(), pads: vec![PadRef::new("J_USB", "3"), PadRef::new("U1", "3")], class: NetClass::default(), power_source: false });
        st.nets = Arc::new(nets);

        let multi = build_schematic(&st, None);
        assert_eq!(multi.sheet_count, 1);
        assert_eq!(multi.sub_sheets.len(), 2);
        let pages = render_schematic_png_sheets(&multi);
        assert_eq!(pages.len(), 2);
        assert_eq!(pages[0].0, "sheet_1");
        assert_eq!(pages[1].0, "sheet_2");
        assert_eq!(&pages[0].1[..8], b"\x89PNG\r\n\x1a\n");
        assert_eq!(&pages[1].1[..8], b"\x89PNG\r\n\x1a\n");
        assert_ne!(pages[0].1, pages[1].1);
    }
}

