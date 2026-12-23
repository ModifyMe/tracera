//! Vector SVG renderer for `tracera_core::SchematicSheet` (`v1.4`).
//!
//! Thin lock-step projection of the shared `SchematicSheet` IR on exact `1.27 mm`
//! (`50 mil`) Y-down coordinates using `#[inline(never)]` push helpers to minimize
//! monomorphization and binary size.

use tracera_core::{
    build_schematic, push_step_mm, step_to_mm, BoardState, CoreError, LabelDir, PinSide,
    SchErcMarker, SchLabel, SchPowerPort, SchPwrFlag, SchSymbol, SchZoneFrame, SchematicSheet,
    Severity, SymbolStyle, VerifyReport, SHEET_FRAME_MARGIN_STEPS, ZONE_COLS, ZONE_ROWS,
};

// Shared engineering drafting palette (locked with schematic_png.rs)
const COL_PAPER: &str = "#FDFDFB";
const COL_BORDER: &str = "#334155";
const COL_TICK: &str = "#64748B";
const COL_ZONE_FILL: &str = "#F8FAFC";
const COL_ZONE_STROKE: &str = "#CBD5E1";
const COL_ZONE_TITLE: &str = "#475569";
const COL_NAVY: &str = "#1E293B";
const COL_IC_FILL: &str = "#F4F7FB";
const COL_CONN_FILL: &str = "#EEF2F6";
const COL_PIN: &str = "#475569";
const COL_WIRE: &str = "#0F766E";
const COL_PWR: &str = "#B91C1C";
const COL_FLG: &str = "#94A3B8";
const COL_NC: &str = "#2563EB";
const COL_TEXT: &str = "#0F172A";
const COL_VAL: &str = "#334155";
const COL_MUTED: &str = "#64748B";
const COL_RED: &str = "#DC2626";
const COL_AMBER: &str = "#D97706";
const COL_GREEN: &str = "#059669";

/// Render the board/circuit schematic to a self-contained XML-escaped SVG string.
/// Works in both Phase-1 circuit-only mode (`outline: None`) and Phase-2 PCB mode.
pub fn render_schematic_svg(
    state: &BoardState,
    report: Option<&VerifyReport>,
) -> Result<String, CoreError> {
    let sheet = build_schematic(state, report);
    let phase_label = if state.outline.is_some() {
        format!("PHASE 2 · {}L PCB", state.layer_count())
    } else {
        sheet.title_block.phase_badge.clone()
    };
    Ok(render_sheet_svg(&sheet, &phase_label))
}

/// Render all paginated schematic sheets (or the single root sheet when `sub_sheets` is empty)
/// as `(sheet_name, svg_string)` pairs.
#[inline(never)]
pub fn render_schematic_svg_sheets(sheet: &SchematicSheet) -> Vec<(String, String)> {
    if sheet.sub_sheets.is_empty() {
        vec![(
            format!("sheet_{}", sheet.sheet_index.max(1)),
            render_sheet_svg(sheet, &sheet.title_block.phase_badge),
        )]
    } else {
        sheet
            .sub_sheets
            .iter()
            .map(|sub| {
                (
                    format!("sheet_{}", sub.sheet_index.max(1)),
                    render_sheet_svg(sub, &sub.title_block.phase_badge),
                )
            })
            .collect()
    }
}

pub(crate) fn render_sheet_svg(sheet: &SchematicSheet, phase_label: &str) -> String {
    let mut s = String::with_capacity(49_152);

    // SVG root header using exact integer 1.27 mm step dimensions
    s.push_str("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"");
    push_step_mm(&mut s, sheet.width_steps);
    s.push_str("mm\" height=\"");
    push_step_mm(&mut s, sheet.height_steps);
    s.push_str("mm\" viewBox=\"0 0 ");
    push_step_mm(&mut s, sheet.width_steps);
    s.push(' ');
    push_step_mm(&mut s, sheet.height_steps);
    s.push_str("\">\n");

    // 1. Drafting paper background
    push_rect_mm(
        &mut s,
        0.0,
        0.0,
        step_to_mm(sheet.width_steps),
        step_to_mm(sheet.height_steps),
        COL_PAPER,
        "none",
        0.0,
        0.0,
        false,
    );

    // 2. ISO sheet border & A..H / 1..6 zone ticks
    draw_sheet_frame(&mut s, sheet);

    // 3. Functional zone frames (subtle dashed rectangles + uppercase titles)
    for zone in &sheet.zones {
        draw_zone_frame(&mut s, zone);
    }

    // 4. Wires (emerald green, exact integer step endpoints)
    for w in &sheet.wires {
        push_line_steps(&mut s, w.a.0, w.a.1, w.b.0, w.b.1, COL_WIRE, 0.28);
    }

    // 5. Junction dots
    for j in &sheet.junctions {
        push_circle_mm(
            &mut s,
            step_to_mm(j.pos.0),
            step_to_mm(j.pos.1),
            0.48,
            COL_WIRE,
            "none",
            0.0,
        );
    }

    // 6. Symbols & annotations
    for sym in &sheet.symbols {
        draw_symbol(&mut s, sym);
    }

    // 7. Power ports (GND 3-bar & upward Power rail bar/chevron)
    for pp in &sheet.power_ports {
        draw_power_port(&mut s, pp);
    }

    // 8. Subtle #FLG power flag indicators
    for flg in &sheet.pwr_flags {
        draw_pwr_flag(&mut s, flg);
    }

    // 9. No-connect blue X markers
    for nc in &sheet.no_connects {
        let cx = step_to_mm(nc.pos.0);
        let cy = step_to_mm(nc.pos.1);
        let d = 0.65;
        push_line_mm(&mut s, cx - d, cy - d, cx + d, cy + d, COL_NC, 0.24, false);
        push_line_mm(&mut s, cx - d, cy + d, cx + d, cy - d, COL_NC, 0.24, false);
    }

    // 10. Net labels + sheet-zone cross-ref [C2] + net-class micro-badges
    for lbl in &sheet.labels {
        draw_net_label(&mut s, lbl);
    }

    // 11. Engineering title block + sign-off stamp
    draw_title_block(&mut s, sheet, phase_label);

    // 12. ERC / Lint callout rings (topmost layer)
    for mk in &sheet.erc_markers {
        draw_erc_marker(&mut s, mk);
    }

    s.push_str("</svg>\n");
    s
}

// ---------------------------------------------------------------------------
// Sheet Border, Functional Zones & Title Block
// ---------------------------------------------------------------------------

fn draw_sheet_frame(s: &mut String, sheet: &SchematicSheet) {
    let om = step_to_mm(SHEET_FRAME_MARGIN_STEPS);
    let sw = step_to_mm(sheet.width_steps);
    let sh = step_to_mm(sheet.height_steps);
    let bx0 = step_to_mm(sheet.border_rect.min_x);
    let by0 = step_to_mm(sheet.border_rect.min_y);
    let bx1 = step_to_mm(sheet.border_rect.max_x);
    let by1 = step_to_mm(sheet.border_rect.max_y);

    // Outer frame & inner drawing border
    push_rect_mm(s, om, om, sw - 2.0 * om, sh - 2.0 * om, "none", COL_BORDER, 0.35, 0.0, false);
    push_rect_mm(s, bx0, by0, bx1 - bx0, by1 - by0, "none", COL_BORDER, 0.45, 0.0, false);

    // Horizontal columns A..H
    let bw = bx1 - bx0;
    let col_w = bw / (ZONE_COLS as f64);
    let top_mid_y = (om + by0) * 0.5;
    let bot_mid_y = (by1 + (sh - om)) * 0.5;
    for c in 0..ZONE_COLS {
        let x0 = bx0 + (c as f64) * col_w;
        if c > 0 {
            push_line_mm(s, x0, om, x0, by0, COL_TICK, 0.20, false);
            push_line_mm(s, x0, by1, x0, sh - om, COL_TICK, 0.20, false);
        }
        let ch = [(b'A' + c as u8)];
        let lbl = core::str::from_utf8(&ch).unwrap_or("A");
        let cx = x0 + col_w * 0.5;
        push_text_mm(s, cx, top_mid_y + 0.75, 2.0, COL_TICK, true, "middle", lbl);
        push_text_mm(s, cx, bot_mid_y + 0.75, 2.0, COL_TICK, true, "middle", lbl);
    }

    // Vertical rows 1..6
    let bh = by1 - by0;
    let row_h = bh / (ZONE_ROWS as f64);
    let left_mid_x = (om + bx0) * 0.5;
    let right_mid_x = (bx1 + (sw - om)) * 0.5;
    for r in 0..ZONE_ROWS {
        let y0 = by0 + (r as f64) * row_h;
        if r > 0 {
            push_line_mm(s, om, y0, bx0, y0, COL_TICK, 0.20, false);
            push_line_mm(s, bx1, y0, sw - om, y0, COL_TICK, 0.20, false);
        }
        let ch = [(b'1' + r as u8)];
        let lbl = core::str::from_utf8(&ch).unwrap_or("1");
        let cy = y0 + row_h * 0.5 + 0.75;
        push_text_mm(s, left_mid_x, cy, 2.0, COL_TICK, true, "middle", lbl);
        push_text_mm(s, right_mid_x, cy, 2.0, COL_TICK, true, "middle", lbl);
    }
}

fn draw_zone_frame(s: &mut String, zone: &SchZoneFrame) {
    let x = step_to_mm(zone.rect.min_x);
    let y = step_to_mm(zone.rect.min_y);
    let w = step_to_mm(zone.rect.width());
    let h = step_to_mm(zone.rect.height());
    push_rect_mm(s, x, y, w, h, COL_ZONE_FILL, COL_ZONE_STROKE, 0.24, 1.2, true);
    push_text_mm(
        s,
        x + 2.0,
        y + 2.6,
        1.55,
        COL_ZONE_TITLE,
        true,
        "start",
        &zone.title,
    );
}

fn draw_title_block(s: &mut String, sheet: &SchematicSheet, phase_label: &str) {
    let tb = &sheet.title_block;
    let r = sheet.title_block_rect;
    let x = step_to_mm(r.min_x);
    let y = step_to_mm(r.min_y);
    let w = step_to_mm(r.width());
    let h = step_to_mm(r.height());

    // Outer title block container
    push_rect_mm(s, x, y, w, h, "#FFFFFF", COL_NAVY, 0.42, 0.0, false);

    // Row dividers: row0 [0..7.6], row1 [7.6..14.0], row2 [14.0..18.8], row3 [18.8..h]
    let y1 = y + 7.6;
    let y2 = y + 14.0;
    let y3 = y + 18.8;
    push_line_mm(s, x, y1, x + w, y1, COL_ZONE_STROKE, 0.22, false);
    push_line_mm(s, x, y2, x + w, y2, COL_ZONE_STROKE, 0.22, false);
    push_line_mm(s, x, y3, x + w, y3, COL_ZONE_STROKE, 0.22, false);

    // Row 0: Title + Phase/Stackup badge
    let title_str = truncate_chars(&tb.title, 34);
    push_text_mm(s, x + 2.2, y + 5.0, 2.2, COL_TEXT, true, "start", &title_str);

    let pill_w = ((phase_label.chars().count() as f64) * 0.92 + 3.6).clamp(18.0, 34.0);
    let pill_x = x + w - pill_w - 1.8;
    push_rect_mm(s, pill_x, y + 1.6, pill_w, 4.4, COL_IC_FILL, COL_BORDER, 0.22, 0.8, false);
    push_text_mm(
        s,
        pill_x + pill_w * 0.5,
        y + 4.4,
        1.15,
        COL_NAVY,
        true,
        "middle",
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
    push_text_mm(s, x + 2.2, y1 + 4.0, 1.35, COL_VAL, false, "start", &stats);

    let (stamp_text, st_fill, st_stroke, st_col) = if tb.erc_errors > 0 {
        (
            format!("FAIL ERC={}", tb.erc_errors),
            "#FEF2F2",
            COL_RED,
            COL_RED,
        )
    } else if tb.lint_warnings > 0 {
        (
            format!("ERC=0 LINT={}", tb.lint_warnings),
            "#FFFBEB",
            COL_AMBER,
            "#B45309",
        )
    } else {
        (
            "ERC=0 LINT=0".to_string(),
            "#ECFDF5",
            COL_GREEN,
            "#047857",
        )
    };
    let st_w = 27.5;
    let st_x = x + w - st_w - 1.8;
    push_rect_mm(s, st_x, y1 + 1.0, st_w, 4.5, st_fill, st_stroke, 0.32, 0.8, false);
    push_text_mm(
        s,
        st_x + st_w * 0.5,
        y1 + 3.9,
        1.35,
        st_col,
        true,
        "middle",
        &stamp_text,
    );

    // Row 2: Power-Tree summary
    let pwr_line = truncate_chars(&format!("PWR: {}", tb.power_summary), 72);
    push_text_mm(s, x + 2.2, y2 + 3.3, 1.15, COL_NAVY, true, "start", &pwr_line);

    // Row 3: Top-5 diagnostics or clean pass line
    if tb.top_diagnostics.is_empty() {
        push_text_mm(
            s,
            x + 2.2,
            y3 + 4.2,
            1.15,
            "#047857",
            true,
            "start",
            "SIGN-OFF: ALL ERC & CIRCUIT LINT CHECKS PASSED",
        );
    } else {
        let mut dy = y3 + 2.1;
        for diag in tb.top_diagnostics.iter().take(5) {
            let line = truncate_chars(diag, 78);
            let col = if line.starts_with("[ERR]") {
                COL_RED
            } else {
                "#B45309"
            };
            push_text_mm(s, x + 2.2, dy, 0.95, col, false, "start", &line);
            dy += 1.95;
        }
    }
}

// ---------------------------------------------------------------------------
// Symbols, Power Ports, Flags, Net Labels & ERC Markers
// ---------------------------------------------------------------------------

pub(crate) fn diode_cathode_side(sym: &SchSymbol) -> PinSide {
    for p in &sym.pins {
        let d = p.display_name.to_ascii_uppercase();
        if d == "K" || d == "CATHODE" || d == "C" {
            return p.side;
        }
    }
    for p in &sym.pins {
        let d = p.display_name.to_ascii_uppercase();
        if d == "A" || d == "ANODE" {
            return match p.side {
                PinSide::Left => PinSide::Right,
                PinSide::Right => PinSide::Left,
                PinSide::Top => PinSide::Bottom,
                PinSide::Bottom => PinSide::Top,
            };
        }
    }
    for p in &sym.pins {
        if p.pad_id == "2" {
            return p.side;
        }
    }
    if sym.vertical {
        PinSide::Bottom
    } else {
        PinSide::Right
    }
}

fn draw_symbol(s: &mut String, sym: &SchSymbol) {
    let cx = step_to_mm(sym.pos.0);
    let cy = step_to_mm(sym.pos.1);

    match sym.style {
        SymbolStyle::IcBox | SymbolStyle::ConnectorBox => draw_box_symbol(s, sym),
        SymbolStyle::Resistor => draw_resistor(s, sym, cx, cy),
        SymbolStyle::Capacitor => draw_capacitor(s, sym, cx, cy),
        SymbolStyle::Inductor => draw_inductor(s, sym, cx, cy),
        SymbolStyle::Diode | SymbolStyle::Led => draw_diode(s, sym, cx, cy, sym.style == SymbolStyle::Led),
        SymbolStyle::Mosfet => draw_mosfet(s, sym, cx, cy),
        SymbolStyle::Crystal => draw_crystal(s, sym, cx, cy),
        SymbolStyle::Switch => draw_switch(s, sym, cx, cy),
        SymbolStyle::TestPoint => draw_testpoint(s, sym, cx, cy),
        SymbolStyle::PowerPort | SymbolStyle::GndPort | SymbolStyle::PwrFlag => {}
    }

    // Symbol text annotations (RefDes + Value/Rating + Pkg · LCSC)
    draw_symbol_labels(s, sym);

    // DNP red cross + [DNP] badge cleanly right of RefDes (never overlapping Value)
    if sym.dnp {
        let r = sym.body_rect;
        let x0 = step_to_mm(r.min_x) - 0.4;
        let y0 = step_to_mm(r.min_y) - 0.4;
        let x1 = step_to_mm(r.max_x) + 0.4;
        let y1 = step_to_mm(r.max_y) + 0.4;
        push_line_mm(s, x0, y0, x1, y1, COL_RED, 0.36, false);
        push_line_mm(s, x0, y1, x1, y0, COL_RED, 0.36, false);
        let (dx, dy) = dnp_badge_pos_mm(sym);
        push_text_mm(s, dx, dy, 1.05, COL_RED, true, "start", "[DNP]");
    }
}

fn dnp_badge_pos_mm(sym: &SchSymbol) -> (f64, f64) {
    let r = sym.body_rect;
    let gap = 1.5 * 1.27;
    match sym.style {
        SymbolStyle::IcBox | SymbolStyle::ConnectorBox => {
            let x = step_to_mm(r.min_x) + 0.4;
            let y = step_to_mm(r.min_y) - 2.35;
            (x + est_text_w_mm(&sym.refdes, 1.45) + gap, y)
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

fn draw_box_symbol(s: &mut String, sym: &SchSymbol) {
    let r = sym.body_rect;
    let x = step_to_mm(r.min_x);
    let y = step_to_mm(r.min_y);
    let w = step_to_mm(r.width());
    let h = step_to_mm(r.height());
    let fill = if sym.style == SymbolStyle::ConnectorBox {
        COL_CONN_FILL
    } else {
        COL_IC_FILL
    };
    push_rect_mm(s, x, y, w, h, fill, COL_NAVY, 0.34, 0.6, false);

    // Subtle accent bar on left edge of ConnectorBox
    if sym.style == SymbolStyle::ConnectorBox {
        push_rect_mm(s, x + 0.15, y + 0.15, 0.75, (h - 0.3).max(0.2), COL_NAVY, "none", 0.0, 0.0, false);
    }

    for p in &sym.pins {
        let tx = step_to_mm(p.tip_pos.0);
        let ty = step_to_mm(p.tip_pos.1);
        let bx = step_to_mm(p.body_pos.0);
        let by = step_to_mm(p.body_pos.1);
        push_line_mm(s, tx, ty, bx, by, COL_PIN, 0.26, false);

        match p.side {
            PinSide::Left => {
                // Pin number above lead outside box; pin name inside box
                push_text_mm(s, (tx + bx) * 0.5, ty - 0.45, 0.85, COL_MUTED, false, "middle", &p.pad_id);
                push_text_mm(s, bx + 1.0, by + 0.38, 1.05, COL_NAVY, false, "start", &p.display_name);
            }
            PinSide::Right => {
                push_text_mm(s, (tx + bx) * 0.5, ty - 0.45, 0.85, COL_MUTED, false, "middle", &p.pad_id);
                push_text_mm(s, bx - 1.0, by + 0.38, 1.05, COL_NAVY, false, "end", &p.display_name);
            }
            PinSide::Top => {
                push_text_mm(s, tx + 0.45, (ty + by) * 0.5, 0.85, COL_MUTED, false, "start", &p.pad_id);
                push_text_mm(s, bx, by + 1.3, 1.0, COL_NAVY, false, "middle", &p.display_name);
            }
            PinSide::Bottom => {
                push_text_mm(s, tx + 0.45, (ty + by) * 0.5, 0.85, COL_MUTED, false, "start", &p.pad_id);
                push_text_mm(s, bx, by - 0.5, 1.0, COL_NAVY, false, "middle", &p.display_name);
            }
        }
    }
}

fn draw_pin_leads(s: &mut String, sym: &SchSymbol) {
    for p in &sym.pins {
        push_line_steps(s, p.tip_pos.0, p.tip_pos.1, p.body_pos.0, p.body_pos.1, COL_PIN, 0.26);
    }
}

fn draw_resistor(s: &mut String, sym: &SchSymbol, cx: f64, cy: f64) {
    draw_pin_leads(s, sym);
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
    push_poly_mm(s, &pts, false, "none", COL_NAVY, 0.32);
}

fn draw_capacitor(s: &mut String, sym: &SchSymbol, cx: f64, cy: f64) {
    // Non-polarized parallel plates || with ZERO '+' polarity marks!
    let gap = 0.42 * 1.27;
    let half_plate = 1.05 * 1.27;
    if sym.vertical {
        for p in &sym.pins {
            let tx = step_to_mm(p.tip_pos.0);
            let ty = step_to_mm(p.tip_pos.1);
            let py = if p.side == PinSide::Top { cy - gap } else { cy + gap };
            push_line_mm(s, tx, ty, cx, py, COL_PIN, 0.26, false);
        }
        push_line_mm(s, cx - half_plate, cy - gap, cx + half_plate, cy - gap, COL_NAVY, 0.40, false);
        push_line_mm(s, cx - half_plate, cy + gap, cx + half_plate, cy + gap, COL_NAVY, 0.40, false);
    } else {
        for p in &sym.pins {
            let tx = step_to_mm(p.tip_pos.0);
            let ty = step_to_mm(p.tip_pos.1);
            let px = if p.side == PinSide::Left { cx - gap } else { cx + gap };
            push_line_mm(s, tx, ty, px, cy, COL_PIN, 0.26, false);
        }
        push_line_mm(s, cx - gap, cy - half_plate, cx - gap, cy + half_plate, COL_NAVY, 0.40, false);
        push_line_mm(s, cx + gap, cy - half_plate, cx + gap, cy + half_plate, COL_NAVY, 0.40, false);
    }
}

fn draw_inductor(s: &mut String, sym: &SchSymbol, cx: f64, cy: f64) {
    draw_pin_leads(s, sym);
    let step = 1.27;
    let r = 0.5 * step;
    s.push_str("<path d=\"M");
    if sym.vertical {
        push_mm(s, cx);
        s.push(',');
        push_mm(s, cy - 2.0 * step);
        for i in 0..4 {
            let ny = cy - 2.0 * step + ((i + 1) as f64) * step;
            s.push_str(" A");
            push_mm(s, r);
            s.push(',');
            push_mm(s, r);
            s.push_str(" 0 0 1 ");
            push_mm(s, cx);
            s.push(',');
            push_mm(s, ny);
        }
    } else {
        push_mm(s, cx - 2.0 * step);
        s.push(',');
        push_mm(s, cy);
        for i in 0..4 {
            let nx = cx - 2.0 * step + ((i + 1) as f64) * step;
            s.push_str(" A");
            push_mm(s, r);
            s.push(',');
            push_mm(s, r);
            s.push_str(" 0 0 1 ");
            push_mm(s, nx);
            s.push(',');
            push_mm(s, cy);
        }
    }
    s.push_str("\" fill=\"none\" stroke=\"");
    s.push_str(COL_NAVY);
    s.push_str("\" stroke-width=\"0.32\" stroke-linecap=\"round\"/>\n");
}

fn draw_diode(s: &mut String, sym: &SchSymbol, cx: f64, cy: f64, is_led: bool) {
    // Leads straight into center so triangle+bar connect seamlessly
    for p in &sym.pins {
        push_line_mm(
            s,
            step_to_mm(p.tip_pos.0),
            step_to_mm(p.tip_pos.1),
            cx,
            cy,
            COL_PIN,
            0.26,
            false,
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
    push_poly_mm(s, &tri, true, COL_IC_FILL, COL_NAVY, 0.32);
    push_line_mm(s, bar_a.0, bar_a.1, bar_b.0, bar_b.1, COL_NAVY, 0.42, false);

    if is_led {
        // Two crisp emission arrows pointing away from body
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
            push_line_mm(s, ax, ay, bx, by, COL_AMBER, 0.24, false);
            // Tiny arrowhead at (bx, by)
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
            push_poly_mm(s, &head, true, COL_AMBER, "none", 0.0);
        }
    }
}

#[inline(never)]
fn draw_mosfet(s: &mut String, sym: &SchSymbol, cx: f64, cy: f64) {
    draw_pin_leads(s, sym);
    let xg = cx - 1.40;
    let xch = cx - 0.50;
    let xd = cx + 2.54;
    // Gate horizontal continuation + vertical gate plate
    push_line_mm(s, cx - 2.54, cy, xg, cy, COL_PIN, 0.26, false);
    push_line_mm(s, xg, cy - 1.78, xg, cy + 1.78, COL_NAVY, 0.38, false);
    // 3-dash vertical N-channel semiconductor bar
    push_line_mm(s, xch, cy - 2.03, xch, cy - 1.02, COL_NAVY, 0.36, false);
    push_line_mm(s, xch, cy - 0.51, xch, cy + 0.51, COL_NAVY, 0.36, false);
    push_line_mm(s, xch, cy + 1.02, xch, cy + 2.03, COL_NAVY, 0.36, false);
    // Drain & Source arms + internal body tie to Source
    push_line_mm(s, xch, cy - 1.52, xd, cy - 1.52, COL_NAVY, 0.28, false);
    push_line_mm(s, xd, cy - 1.52, xd, cy - 2.54, COL_NAVY, 0.28, false);
    push_line_mm(s, xch, cy + 1.52, xd, cy + 1.52, COL_NAVY, 0.28, false);
    push_line_mm(s, xd, cy + 1.52, xd, cy + 2.54, COL_NAVY, 0.28, false);
    push_line_mm(s, xch, cy, xd, cy, COL_NAVY, 0.26, false);
    push_line_mm(s, xd, cy, xd, cy + 1.52, COL_NAVY, 0.26, false);
    push_circle_mm(s, xd, cy + 1.52, 0.28, COL_NAVY, "none", 0.0);
    // N-channel inward body arrow pointing left toward channel
    let arrow = [
        (xch + 0.05, cy),
        (xch + 1.25, cy - 0.55),
        (xch + 1.25, cy + 0.55),
    ];
    push_poly_mm(s, &arrow, true, COL_NAVY, "none", 0.0);
}

fn draw_crystal(s: &mut String, sym: &SchSymbol, cx: f64, cy: f64) {
    let step = 1.27;
    // Pin leads for X1/X2 and optional bottom shield pads
    for p in &sym.pins {
        let tx = step_to_mm(p.tip_pos.0);
        let ty = step_to_mm(p.tip_pos.1);
        match p.side {
            PinSide::Left => push_line_mm(s, tx, ty, cx - 1.15 * step, cy, COL_PIN, 0.26, false),
            PinSide::Right => push_line_mm(s, tx, ty, cx + 1.15 * step, cy, COL_PIN, 0.26, false),
            PinSide::Bottom => push_line_mm(s, tx, ty, tx, cy + 1.9 * step, COL_PIN, 0.24, false),
            PinSide::Top => push_line_mm(s, tx, ty, tx, cy - 1.9 * step, COL_PIN, 0.24, false),
        }
    }
    // Outer plates
    let ph = 1.25 * step;
    push_line_mm(s, cx - 1.15 * step, cy - ph, cx - 1.15 * step, cy + ph, COL_NAVY, 0.34, false);
    push_line_mm(s, cx + 1.15 * step, cy - ph, cx + 1.15 * step, cy + ph, COL_NAVY, 0.34, false);
    // Central quartz resonator box
    let bw = 1.2 * step;
    let bh = 2.9 * step;
    push_rect_mm(s, cx - bw * 0.5, cy - bh * 0.5, bw, bh, COL_IC_FILL, COL_NAVY, 0.32, 0.2, false);
    // Optional bottom shield bar
    if sym.pins.iter().any(|p| p.side == PinSide::Bottom) {
        push_line_mm(
            s,
            cx - 2.0 * step,
            cy + 1.9 * step,
            cx + 2.0 * step,
            cy + 1.9 * step,
            COL_MUTED,
            0.26,
            false,
        );
    }
}

fn draw_switch(s: &mut String, sym: &SchSymbol, cx: f64, cy: f64) {
    let step = 1.27;
    if sym.vertical {
        let y_top = cy - 1.25 * step;
        let y_bot = cy + 1.25 * step;
        for p in &sym.pins {
            let tx = step_to_mm(p.tip_pos.0);
            let ty = step_to_mm(p.tip_pos.1);
            match p.side {
                PinSide::Top => push_line_mm(s, tx, ty, cx, y_top, COL_PIN, 0.26, false),
                PinSide::Bottom => push_line_mm(s, tx, ty, cx, y_bot, COL_PIN, 0.26, false),
                _ => push_line_steps(s, p.tip_pos.0, p.tip_pos.1, p.body_pos.0, p.body_pos.1, COL_PIN, 0.24),
            }
        }
        push_circle_mm(s, cx, y_top, 0.34, COL_PAPER, COL_NAVY, 0.28);
        push_circle_mm(s, cx, y_bot, 0.34, COL_PAPER, COL_NAVY, 0.28);
        // Open angled lever + tactile plunger bar on left
        push_line_mm(s, cx, y_top, cx - 1.05 * step, y_bot - 0.15 * step, COL_NAVY, 0.32, false);
        push_line_mm(s, cx - 0.55 * step, cy, cx - 1.45 * step, cy, COL_NAVY, 0.24, false);
        push_line_mm(
            s,
            cx - 1.45 * step,
            cy - 0.65 * step,
            cx - 1.45 * step,
            cy + 0.65 * step,
            COL_NAVY,
            0.32,
            false,
        );
    } else {
        let x_l = cx - 1.25 * step;
        let x_r = cx + 1.25 * step;
        for p in &sym.pins {
            let tx = step_to_mm(p.tip_pos.0);
            let ty = step_to_mm(p.tip_pos.1);
            match p.side {
                PinSide::Left => push_line_mm(s, tx, ty, x_l, cy, COL_PIN, 0.26, false),
                PinSide::Right => push_line_mm(s, tx, ty, x_r, cy, COL_PIN, 0.26, false),
                _ => push_line_steps(s, p.tip_pos.0, p.tip_pos.1, p.body_pos.0, p.body_pos.1, COL_PIN, 0.24),
            }
        }
        push_circle_mm(s, x_l, cy, 0.34, COL_PAPER, COL_NAVY, 0.28);
        push_circle_mm(s, x_r, cy, 0.34, COL_PAPER, COL_NAVY, 0.28);
        push_line_mm(s, x_l, cy, x_r - 0.15 * step, cy - 1.05 * step, COL_NAVY, 0.32, false);
        push_line_mm(s, cx, cy - 0.55 * step, cx, cy - 1.45 * step, COL_NAVY, 0.24, false);
        push_line_mm(
            s,
            cx - 0.65 * step,
            cy - 1.45 * step,
            cx + 0.65 * step,
            cy - 1.45 * step,
            COL_NAVY,
            0.32,
            false,
        );
    }
}

fn draw_testpoint(s: &mut String, sym: &SchSymbol, cx: f64, cy: f64) {
    draw_pin_leads(s, sym);
    push_circle_mm(s, cx, cy, 1.05, COL_IC_FILL, COL_NAVY, 0.30);
    push_circle_mm(s, cx, cy, 0.32, COL_NAVY, "none", 0.0);
}

fn value_with_rating(sym: &SchSymbol) -> String {
    match &sym.rating_text {
        Some(r) if !r.is_empty() => format!("{} {}", sym.value, r),
        _ => sym.value.clone(),
    }
}

fn draw_symbol_labels(s: &mut String, sym: &SchSymbol) {
    let r = sym.body_rect;
    let val_str = value_with_rating(sym);

    match sym.style {
        SymbolStyle::IcBox | SymbolStyle::ConnectorBox => {
            let x = step_to_mm(r.min_x) + 0.4;
            let y_top = step_to_mm(r.min_y);
            let y_bot = step_to_mm(r.max_y);
            push_text_mm(s, x, y_top - 2.35, 1.45, COL_TEXT, true, "start", &sym.refdes);
            push_text_mm(s, x, y_top - 0.80, 1.15, COL_VAL, false, "start", &val_str);
            if !sym.pkg_lcsc_text.is_empty() {
                push_text_mm(s, x, y_bot + 1.55, 0.95, COL_MUTED, false, "start", &sym.pkg_lcsc_text);
            }
        }
        SymbolStyle::Crystal => {
            // Stack cleanly ABOVE crystal so bottom shield GND wires never collide
            let cx = step_to_mm(sym.pos.0);
            let y_top = step_to_mm(r.min_y);
            push_text_mm(s, cx, y_top - 2.35, 1.27, COL_TEXT, true, "middle", &sym.refdes);
            push_text_mm(s, cx, y_top - 0.90, 1.05, COL_VAL, false, "middle", &val_str);
            if !sym.pkg_lcsc_text.is_empty() {
                push_text_mm(s, cx, y_top - 3.65, 0.85, COL_MUTED, false, "middle", &sym.pkg_lcsc_text);
            }
        }
        SymbolStyle::TestPoint => {
            let x = step_to_mm(r.max_x) + 0.9;
            let cy = step_to_mm(sym.pos.1);
            push_text_mm(s, x, cy - 0.1, 1.20, COL_TEXT, true, "start", &sym.refdes);
            push_text_mm(s, x, cy + 1.2, 0.95, COL_MUTED, false, "start", &sym.value);
        }
        _ if sym.vertical => {
            // Right-hand text stack (matches decoupling ladder & pull-bank pitch budgets)
            let x = step_to_mm(r.max_x) + 1.0;
            let cy = step_to_mm(sym.pos.1);
            push_text_mm(s, x, cy - 1.15, 1.27, COL_TEXT, true, "start", &sym.refdes);
            push_text_mm(s, x, cy + 0.35, 1.05, COL_VAL, false, "start", &val_str);
            if !sym.pkg_lcsc_text.is_empty() {
                push_text_mm(s, x, cy + 1.60, 0.85, COL_MUTED, false, "start", &sym.pkg_lcsc_text);
            }
        }
        _ => {
            // Horizontal 2-pin passive/diode/led/switch
            let cx = step_to_mm(sym.pos.0);
            let y_top = step_to_mm(r.min_y);
            let y_bot = step_to_mm(r.max_y);
            push_text_mm(s, cx, y_top - 0.90, 1.27, COL_TEXT, true, "middle", &sym.refdes);
            push_text_mm(s, cx, y_bot + 1.45, 1.05, COL_VAL, false, "middle", &val_str);
            if !sym.pkg_lcsc_text.is_empty() {
                push_text_mm(s, cx, y_bot + 2.65, 0.85, COL_MUTED, false, "middle", &sym.pkg_lcsc_text);
            }
        }
    }
}

fn draw_power_port(s: &mut String, pp: &SchPowerPort) {
    let x = step_to_mm(pp.pos.0);
    let y = step_to_mm(pp.pos.1);
    if pp.is_gnd {
        // Stem + 3-bar descending GND symbol
        push_line_mm(s, x, y, x, y + 1.27, COL_NAVY, 0.28, false);
        push_line_mm(s, x - 1.55, y + 1.27, x + 1.55, y + 1.27, COL_NAVY, 0.36, false);
        push_line_mm(s, x - 0.98, y + 2.02, x + 0.98, y + 2.02, COL_NAVY, 0.32, false);
        push_line_mm(s, x - 0.42, y + 2.77, x + 0.42, y + 2.77, COL_NAVY, 0.28, false);
        push_text_mm(s, x, y + 4.05, 0.95, COL_NAVY, true, "middle", &pp.net);
    } else if pp.up {
        // Upward power rail T-bar + chevron + rail label
        push_line_mm(s, x, y, x, y - 1.55, COL_PWR, 0.28, false);
        push_line_mm(s, x - 1.45, y - 1.55, x + 1.45, y - 1.55, COL_PWR, 0.40, false);
        let chev = [(x - 0.85, y - 0.70), (x, y - 1.55), (x + 0.85, y - 0.70)];
        push_poly_mm(s, &chev, false, "none", COL_PWR, 0.28);
        push_text_mm(s, x, y - 2.20, 1.15, COL_PWR, true, "middle", &pp.net);
    } else {
        // Downward power port
        push_line_mm(s, x, y, x, y + 1.55, COL_PWR, 0.28, false);
        push_line_mm(s, x - 1.45, y + 1.55, x + 1.45, y + 1.55, COL_PWR, 0.40, false);
        push_text_mm(s, x, y + 2.95, 1.15, COL_PWR, true, "middle", &pp.net);
    }
}

fn draw_pwr_flag(s: &mut String, flg: &SchPwrFlag) {
    let x = step_to_mm(flg.pos.0);
    let y = step_to_mm(flg.pos.1);
    let d = 0.55;
    let diamond = [(x, y - d), (x + d, y), (x, y + d), (x - d, y)];
    push_poly_mm(s, &diamond, true, COL_PAPER, COL_FLG, 0.22);
    push_text_mm(s, x + 0.85, y - 0.65, 0.72, COL_FLG, false, "start", "#FLG");
}

/// True when a label's `cross_ref` contains a cross-sheet port target token (`S1`, `S2`, ...).
pub(crate) fn is_cross_sheet_ref(cr: &str) -> bool {
    cr.split(',').any(|tok| {
        let b = tok.as_bytes();
        b.len() >= 2 && b[0] == b'S' && b[1].is_ascii_digit()
    })
}

fn draw_net_label(s: &mut String, lbl: &SchLabel) {
    let x = step_to_mm(lbl.pos.0);
    let y = step_to_mm(lbl.pos.1);
    let net_h = 1.15;
    let cr_h = 0.95;
    let badge_h = 1.72; // strictly <= 1.90 mm (< 2.54 mm pin pitch)
    let net_w = est_text_w_mm(&lbl.text, net_h);

    let cr_raw = lbl.cross_ref.as_deref().filter(|c| !c.is_empty());
    let cr_is_sheet = cr_raw.is_some_and(is_cross_sheet_ref);
    let cr_str = cr_raw.map(|c| format!("[{}]", c));
    let cr_w = cr_str.as_deref().map_or(0.0, |c| est_text_w_mm(c, cr_h));
    let cr_col = if cr_is_sheet { COL_NC } else { COL_MUTED };
    let badge_w = lbl
        .badge
        .as_deref()
        .map_or(0.0, |b| est_text_w_mm(b, 0.88) + 1.4);

    let gap = 1.27;
    let base_y = y + 0.38;

    match lbl.dir {
        LabelDir::Right => {
            let mut cx = x + 0.45;
            // Subtle wire-level anchor underline under net name
            push_line_mm(s, x, y, cx + net_w, y, COL_WIRE, 0.16, false);
            push_text_mm(s, cx, base_y - 0.52, net_h, COL_TEXT, true, "start", &lbl.text);
            cx += net_w;
            if let Some(ref cr) = cr_str {
                cx += gap;
                push_text_mm(s, cx, base_y - 0.52, cr_h, cr_col, cr_is_sheet, "start", cr);
                cx += cr_w;
            }
            if let Some(ref badge) = lbl.badge {
                cx += gap;
                draw_badge_pill(s, cx, y - badge_h * 0.5, badge_w, badge_h, badge);
            }
        }
        LabelDir::Left => {
            let mut cx = x - 0.45;
            push_line_mm(s, cx - net_w, y, x, y, COL_WIRE, 0.16, false);
            push_text_mm(s, cx, base_y - 0.52, net_h, COL_TEXT, true, "end", &lbl.text);
            cx -= net_w;
            if let Some(ref cr) = cr_str {
                cx -= gap;
                push_text_mm(s, cx, base_y - 0.52, cr_h, cr_col, cr_is_sheet, "end", cr);
                cx -= cr_w;
            }
            if let Some(ref badge) = lbl.badge {
                cx -= gap;
                draw_badge_pill(s, cx - badge_w, y - badge_h * 0.5, badge_w, badge_h, badge);
            }
        }
    }
}

fn draw_badge_pill(s: &mut String, x: f64, y: f64, w: f64, h: f64, text: &str) {
    let is_imp = text.contains("DIFF") || text.contains('Ω');
    let (fill, stroke, col) = if is_imp {
        ("#EFF6FF", "#3B82F6", "#1D4ED8")
    } else {
        ("#FEF2F2", COL_RED, COL_PWR)
    };
    push_rect_mm(s, x, y, w, h, fill, stroke, 0.20, 0.55, false);
    push_text_mm(s, x + w * 0.5, y + h * 0.72, 0.88, col, true, "middle", text);
}

fn draw_erc_marker(s: &mut String, mk: &SchErcMarker) {
    let cx = step_to_mm(mk.pos.0);
    let cy = step_to_mm(mk.pos.1);
    if mk.severity == Severity::Error {
        let r = 2.35;
        push_circle_mm(s, cx, cy, r, "none", COL_RED, 0.44);
        let tw = 4.2;
        let tx = cx + r * 0.75;
        let ty = cy - r * 0.95 - 1.5;
        push_rect_mm(s, tx, ty, tw, 1.85, COL_RED, "none", 0.0, 0.45, false);
        push_text_mm(s, tx + tw * 0.5, ty + 1.32, 0.95, "#FFFFFF", true, "middle", "ERC");
    } else {
        // Subtle amber thin ring + center dot + tiny unobtrusive tag (no bulky box obscuring labels).
        let r = 1.45;
        push_circle_mm(s, cx, cy, r, "none", COL_AMBER, 0.24);
        push_circle_mm(s, cx, cy, 0.35, COL_AMBER, "none", 0.0);
        push_text_mm(s, cx + r + 0.35, cy - r, 0.65, COL_AMBER, false, "start", "LINT");
    }
}

// ---------------------------------------------------------------------------
// #[inline(never)] Low-Bloat SVG Primitives & Escaping
// ---------------------------------------------------------------------------

#[inline]
fn est_text_w_mm(text: &str, h_mm: f64) -> f64 {
    (text.chars().count() as f64) * h_mm * 0.64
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

/// Format mm value rounded to 0.01 mm with zero `core::fmt` float machinery.
#[inline(never)]
fn push_mm(out: &mut String, mm: f64) {
    let h = (mm * 100.0).round() as i64;
    if h == 0 {
        out.push('0');
        return;
    }
    if h < 0 {
        out.push('-');
    }
    let a = h.unsigned_abs();
    let whole = a / 100;
    let frac = (a % 100) as u32;
    push_u64(out, whole);
    if frac != 0 {
        out.push('.');
        out.push((b'0' + (frac / 10) as u8) as char);
        let ones = frac % 10;
        if ones != 0 {
            out.push((b'0' + ones as u8) as char);
        }
    }
}

#[inline(never)]
fn push_u64(out: &mut String, mut v: u64) {
    if v == 0 {
        out.push('0');
        return;
    }
    let mut buf = [0u8; 20];
    let mut i = 0usize;
    while v > 0 {
        buf[i] = b'0' + (v % 10) as u8;
        v /= 10;
        i += 1;
    }
    while i > 0 {
        i -= 1;
        out.push(buf[i] as char);
    }
}

#[inline(never)]
fn push_xml_escaped(out: &mut String, s: &str) {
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
}

#[inline(never)]
fn push_line_steps(out: &mut String, x1: i32, y1: i32, x2: i32, y2: i32, stroke: &str, sw: f64) {
    out.push_str("<line x1=\"");
    push_step_mm(out, x1);
    out.push_str("\" y1=\"");
    push_step_mm(out, y1);
    out.push_str("\" x2=\"");
    push_step_mm(out, x2);
    out.push_str("\" y2=\"");
    push_step_mm(out, y2);
    out.push_str("\" stroke=\"");
    out.push_str(stroke);
    out.push_str("\" stroke-width=\"");
    push_mm(out, sw);
    out.push_str("\" stroke-linecap=\"round\"/>\n");
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn push_line_mm(
    out: &mut String,
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    stroke: &str,
    sw: f64,
    dashed: bool,
) {
    out.push_str("<line x1=\"");
    push_mm(out, x1);
    out.push_str("\" y1=\"");
    push_mm(out, y1);
    out.push_str("\" x2=\"");
    push_mm(out, x2);
    out.push_str("\" y2=\"");
    push_mm(out, y2);
    out.push_str("\" stroke=\"");
    out.push_str(stroke);
    out.push_str("\" stroke-width=\"");
    push_mm(out, sw);
    out.push_str("\" stroke-linecap=\"round\"");
    if dashed {
        out.push_str(" stroke-dasharray=\"1.8,1.2\"");
    }
    out.push_str("/>\n");
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn push_rect_mm(
    out: &mut String,
    x: f64,
    y: f64,
    w: f64,
    h: f64,
    fill: &str,
    stroke: &str,
    sw: f64,
    rx: f64,
    dashed: bool,
) {
    out.push_str("<rect x=\"");
    push_mm(out, x);
    out.push_str("\" y=\"");
    push_mm(out, y);
    out.push_str("\" width=\"");
    push_mm(out, w);
    out.push_str("\" height=\"");
    push_mm(out, h);
    if rx > 0.0 {
        out.push_str("\" rx=\"");
        push_mm(out, rx);
    }
    out.push_str("\" fill=\"");
    out.push_str(fill);
    if stroke != "none" {
        out.push_str("\" stroke=\"");
        out.push_str(stroke);
        out.push_str("\" stroke-width=\"");
        push_mm(out, sw);
        if dashed {
            out.push_str("\" stroke-dasharray=\"2.2,1.4");
        }
    }
    out.push_str("\"/>\n");
}

#[inline(never)]
fn push_circle_mm(
    out: &mut String,
    cx: f64,
    cy: f64,
    r: f64,
    fill: &str,
    stroke: &str,
    sw: f64,
) {
    out.push_str("<circle cx=\"");
    push_mm(out, cx);
    out.push_str("\" cy=\"");
    push_mm(out, cy);
    out.push_str("\" r=\"");
    push_mm(out, r);
    out.push_str("\" fill=\"");
    out.push_str(fill);
    if stroke != "none" {
        out.push_str("\" stroke=\"");
        out.push_str(stroke);
        out.push_str("\" stroke-width=\"");
        push_mm(out, sw);
    }
    out.push_str("\"/>\n");
}

#[inline(never)]
fn push_poly_mm(
    out: &mut String,
    pts: &[(f64, f64)],
    closed: bool,
    fill: &str,
    stroke: &str,
    sw: f64,
) {
    out.push_str(if closed { "<polygon points=\"" } else { "<polyline points=\"" });
    for (i, &(x, y)) in pts.iter().enumerate() {
        if i > 0 {
            out.push(' ');
        }
        push_mm(out, x);
        out.push(',');
        push_mm(out, y);
    }
    out.push_str("\" fill=\"");
    out.push_str(fill);
    if stroke != "none" {
        out.push_str("\" stroke=\"");
        out.push_str(stroke);
        out.push_str("\" stroke-width=\"");
        push_mm(out, sw);
        out.push_str("\" stroke-linejoin=\"round\" stroke-linecap=\"round");
    }
    out.push_str("\"/>\n");
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn push_text_mm(
    out: &mut String,
    x: f64,
    y: f64,
    size_mm: f64,
    fill: &str,
    bold: bool,
    anchor: &str,
    text: &str,
) {
    out.push_str("<text x=\"");
    push_mm(out, x);
    out.push_str("\" y=\"");
    push_mm(out, y);
    out.push_str("\" fill=\"");
    out.push_str(fill);
    out.push_str("\" font-family=\"monospace\" font-size=\"");
    push_mm(out, size_mm);
    if bold {
        out.push_str("\" font-weight=\"bold");
    }
    if anchor != "start" {
        out.push_str("\" text-anchor=\"");
        out.push_str(anchor);
    }
    out.push_str("\">");
    push_xml_escaped(out, text);
    out.push_str("</text>\n");
}

#[cfg(test)]
mod tests {
    use super::*;
    use tracera_core::SchRect;

    #[test]
    fn test_dnp_badge_never_overlaps_value_or_refdes() {
        let sym = SchSymbol {
            refdes: "J_PWR".into(),
            kicad_ref: "J_PWR1".into(),
            value: "TERMINAL".into(),
            lcsc: None,
            mpn: None,
            rating_text: None,
            pkg_lcsc_text: "ScrewTerminal_2P".into(),
            footprint_name: "ScrewTerminal_2P".into(),
            sym_uuid: "00000000-0000-5000-8000-000000000000".into(),
            style: SymbolStyle::ConnectorBox,
            vertical: false,
            dnp: true,
            pos: (20, 20),
            body_rect: SchRect::new(16, 16, 24, 24),
            pins: Vec::new(),
        };
        let (dx, dy) = dnp_badge_pos_mm(&sym);
        let ref_x = step_to_mm(sym.body_rect.min_x) + 0.4;
        let ref_y = step_to_mm(sym.body_rect.min_y) - 2.35;
        let val_y = step_to_mm(sym.body_rect.min_y) - 0.80;
        assert!((dy - ref_y).abs() < 1e-6, "[DNP] must sit on RefDes row");
        assert!(val_y - dy >= 1.5, "[DNP] must stay clearly above Value line");
        assert!(
            dx >= ref_x + est_text_w_mm(&sym.refdes, 1.45) + 1.5 * 1.27 - 1e-6,
            "[DNP] must sit >= 1.5 steps right of RefDes"
        );
    }

    #[test]
    fn test_svg_local_wires_junctions_cross_refs_and_multi_sheet_title_blocks() {
        use std::collections::{BTreeMap, BTreeSet};
        use std::sync::Arc;
        use tracera_core::{
            Component, HoleType, Layer, MountType, Net, NetClass, Pad, PadRef, PadShape, PinType,
            Pt, RectNm, SchJunction, SchWire,
        };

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

        // 1. Single-sheet renders "Sheet 1/1" + wires + junctions + cross-sheet label accent
        let mut sheet = build_schematic(&BoardState::new(), None);
        sheet.wires.push(SchWire { a: (20, 20), b: (30, 20), net: "SDA".into() });
        sheet.wires.push(SchWire { a: (30, 20), b: (30, 28), net: "SDA".into() });
        sheet.junctions.push(SchJunction { pos: (30, 20), net: "SDA".into() });
        sheet.labels.push(SchLabel {
            pos: (30, 28),
            text: "USB_DP".into(),
            dir: LabelDir::Right,
            cross_ref: Some("S2".into()),
            badge: None,
        });
        sheet.labels.push(SchLabel {
            pos: (20, 28),
            text: "LOCAL_SIG".into(),
            dir: LabelDir::Left,
            cross_ref: Some("C3".into()),
            badge: None,
        });

        let single_svgs = render_schematic_svg_sheets(&sheet);
        assert_eq!(single_svgs.len(), 1);
        assert_eq!(single_svgs[0].0, "sheet_1");
        let svg1 = &single_svgs[0].1;
        assert!(svg1.contains("Sheet 1/1"), "single sheet title block must display Sheet 1/1");
        assert!(svg1.contains("fill=\"#0F766E\""), "junction dot must render in emerald wire color");
        assert!(svg1.contains(">[S2]</text>"), "cross-sheet port ref [S2] must render");
        assert!(svg1.contains(">[C3]</text>"), "same-sheet zone cross-ref [C3] must render");
        assert!(
            svg1.contains("fill=\"#2563EB\" font-family=\"monospace\" font-size=\"0.95\" font-weight=\"bold\">[S2]</text>"),
            "cross-sheet port ref [S2] should render with bold blue off-page accent"
        );

        // 2. Real >48-part multi-sheet schematic produces 3 paginated SVGs with Sheet 1/3..3/3 & [S2]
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
                mk_pad("4", PinType::Out),
            ]),
        );
        comps.insert(
            "J_DBG".into(),
            mk_comp("J_DBG", "Header_1x4", "DBG", "debug", vec![
                mk_pad("1", PinType::PwrIn),
                mk_pad("2", PinType::PwrIn),
                mk_pad("3", PinType::In),
            ]),
        );
        let mut v33 = vec![PadRef::new("J_USB", "1"), PadRef::new("U1", "1"), PadRef::new("J_DBG", "1")];
        let mut gnd = vec![PadRef::new("J_USB", "2"), PadRef::new("U1", "2"), PadRef::new("J_DBG", "2")];
        for i in 1..=50usize {
            let rd = format!("C{}", i);
            let grp = match i % 3 {
                0 => "power",
                1 => "mcu",
                _ => "debug",
            };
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
        nets.insert("SPI_TX".into(), Net { name: "SPI_TX".into(), pads: vec![PadRef::new("U1", "4"), PadRef::new("J_DBG", "3")], class: NetClass::default(), power_source: false });
        st.nets = Arc::new(nets);

        let multi = build_schematic(&st, None);
        assert_eq!(multi.sheet_count, 1);
        assert_eq!(multi.sub_sheets.len(), 3);
        let pages = render_schematic_svg_sheets(&multi);
        assert_eq!(pages.len(), 3);
        for (i, (name, svg)) in pages.iter().enumerate() {
            assert_eq!(name, &format!("sheet_{}", i + 1));
            assert!(svg.starts_with("<svg ") && svg.ends_with("</svg>\n"));
            assert!(
                svg.contains(&format!("Sheet {}/3", i + 1)),
                "page {} must display Sheet {}/3",
                i + 1,
                i + 1
            );
        }
        assert!(pages[0].1.contains("S2]</text>"), "sheet 1 must render cross-sheet ref to S2");
        assert!(pages[1].1.contains("S1]</text>"), "sheet 2 must render cross-sheet ref to S1");
        assert!(pages[1].1.contains("S3]</text>"), "sheet 2 must render cross-sheet ref to S3");
        assert!(pages[2].1.contains("S2]</text>"), "sheet 3 must render cross-sheet ref to S2");

        // Backward-compatible single-call render_schematic_svg still succeeds cleanly
        let overview = render_schematic_svg(&st, None).unwrap();
        assert!(overview.contains("Sheet 1/1"));
    }
}

