//! KiCad 8.0.9 (`version 20231120`) `.kicad_sch` schematic exporter.
//!
//! Thin lock-step projection of `tracera_core::build_schematic(state, None)` using exact
//! integer `1.27 mm` (`50 mil`) coordinates (`push_step_mm`) and deterministic UUID parity
//! (`sym_uuid = det_uuid("fp:<refdes>")`) matching `kicad.rs` `(path "/<sym_uuid>")`.

use std::collections::{BTreeMap, BTreeSet};

use tracera_core::{
    build_schematic, det_uuid, push_step_mm, BoardState, CoreError, LabelDir, PinSide, PinType,
    SchSymbol, SchematicSheet, SymbolStyle,
};

// ---------------------------------------------------------------------------
// Compact #[inline(never)] push helpers (binary-size guarded)
// ---------------------------------------------------------------------------

/// Escape a string for KiCad 8.0.9 S-expression quoted literals, neutralize `${`
/// variable expansion sequences (`$ {`) to prevent `ERCE_UNRESOLVED_VARIABLE`, and
/// sanitize ASCII control bytes (`< 0x20` except `\t`, `\n`, `\r`; `\n`/`\r` also map to space).
#[inline(never)]
fn push_escaped(out: &mut String, s: &str) {
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' | '\r' => out.push(' '),
            c if c < '\x20' && !matches!(c, '\t' | '\n' | '\r') => out.push(' '),
            '$' => {
                out.push('$');
                if chars.peek() == Some(&'{') {
                    out.push(' ');
                }
            }
            _ => out.push(c),
        }
    }
}

/// Logical KiCad text after `push_escaped` lossy normalizations (`${` -> `$ {`, control/newline -> `' '`).
fn kicad_logical_text(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            '\n' | '\r' => out.push(' '),
            c if c < '\x20' && !matches!(c, '\t' | '\n' | '\r') => out.push(' '),
            '$' => {
                out.push('$');
                if chars.peek() == Some(&'{') {
                    out.push(' ');
                }
            }
            _ => out.push(c),
        }
    }
    out
}

/// Build a deterministic collision-free emitted-name map across all global/power net names
/// so distinct nets like `"A${B}"` and `"A$ {B}"` never collide after escaping and short together.
fn build_collision_free_net_map(sheet: &SchematicSheet) -> BTreeMap<String, String> {
    let mut raw_nets: BTreeSet<String> = BTreeSet::new();
    for lbl in &sheet.labels {
        raw_nets.insert(lbl.text.clone());
    }
    for pp in &sheet.power_ports {
        raw_nets.insert(pp.net.clone());
    }

    let mut used_logical: BTreeSet<String> = BTreeSet::new();
    let mut map: BTreeMap<String, String> = BTreeMap::new();

    // Pass 1: reserve unchanged net names verbatim so normal nets are never renamed.
    for raw in &raw_nets {
        let logical = kicad_logical_text(raw);
        if logical == *raw {
            used_logical.insert(logical.clone());
            map.insert(raw.clone(), logical);
        }
    }

    // Pass 2: assign normalized names to modified nets, disambiguating any collision deterministically.
    for raw in &raw_nets {
        if map.contains_key(raw) {
            continue;
        }
        let base = kicad_logical_text(raw);
        let chosen = if !used_logical.contains(&base) {
            base
        } else {
            let mut suffix = 2usize;
            loop {
                let cand = format!("{}_{}", base, suffix);
                if !used_logical.contains(&cand) {
                    break cand;
                }
                suffix += 1;
            }
        };
        used_logical.insert(chosen.clone());
        map.insert(raw.clone(), chosen);
    }

    map
}

#[inline(never)]
fn push_quoted(out: &mut String, s: &str) {
    out.push('"');
    push_escaped(out, s);
    out.push('"');
}

#[inline(never)]
fn push_step(out: &mut String, steps: i32) {
    push_step_mm(out, steps);
}

#[inline(never)]
fn push_i32(out: &mut String, v: i32) {
    if v == 0 {
        out.push('0');
        return;
    }
    if v < 0 {
        out.push('-');
    }
    let mut a = v.unsigned_abs();
    let mut buf = [0u8; 12];
    let mut i = 0usize;
    while a > 0 {
        buf[i] = b'0' + (a % 10) as u8;
        a /= 10;
        i += 1;
    }
    while i > 0 {
        i -= 1;
        out.push(buf[i] as char);
    }
}

#[inline(never)]
fn push_xy(out: &mut String, x_steps: i32, y_steps: i32) {
    out.push_str("(xy ");
    push_step(out, x_steps);
    out.push(' ');
    push_step(out, y_steps);
    out.push(')');
}

#[inline(never)]
fn push_at(out: &mut String, x_steps: i32, y_steps: i32, angle_deg: i32) {
    out.push_str("(at ");
    push_step(out, x_steps);
    out.push(' ');
    push_step(out, y_steps);
    out.push(' ');
    push_i32(out, angle_deg);
    out.push(')');
}

#[inline(never)]
fn push_at2(out: &mut String, x_steps: i32, y_steps: i32) {
    out.push_str("(at ");
    push_step(out, x_steps);
    out.push(' ');
    push_step(out, y_steps);
    out.push(')');
}

#[inline(never)]
fn push_uuid(out: &mut String, uuid: &str) {
    out.push_str("(uuid \"");
    out.push_str(uuid);
    out.push_str("\")");
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn push_prop(
    out: &mut String,
    indent: &str,
    name: &str,
    val: &str,
    x_steps: i32,
    y_steps: i32,
    hide: bool,
    justify: Option<&str>,
) {
    out.push_str(indent);
    out.push_str("(property ");
    push_quoted(out, name);
    out.push(' ');
    push_quoted(out, val);
    out.push(' ');
    push_at(out, x_steps, y_steps, 0);
    out.push_str(" (effects (font (size 1.27 1.27))");
    if let Some(j) = justify {
        out.push_str(" (justify ");
        out.push_str(j);
        out.push(')');
    }
    if hide {
        out.push_str(" (hide yes)");
    }
    out.push_str("))\n");
}

#[inline(never)]
fn push_rect_steps(out: &mut String, x1: i32, y1: i32, x2: i32, y2: i32, fill: &str) {
    out.push_str("        (rectangle (start ");
    push_step(out, x1);
    out.push(' ');
    push_step(out, y1);
    out.push_str(") (end ");
    push_step(out, x2);
    out.push(' ');
    push_step(out, y2);
    out.push_str(") (stroke (width 0.254) (type default)) (fill (type ");
    out.push_str(fill);
    out.push_str(")))\n");
}

#[inline(never)]
fn push_rect_raw(out: &mut String, x1: &str, y1: &str, x2: &str, y2: &str, fill: &str) {
    out.push_str("        (rectangle (start ");
    out.push_str(x1);
    out.push(' ');
    out.push_str(y1);
    out.push_str(") (end ");
    out.push_str(x2);
    out.push(' ');
    out.push_str(y2);
    out.push_str(") (stroke (width 0.254) (type default)) (fill (type ");
    out.push_str(fill);
    out.push_str(")))\n");
}

#[inline(never)]
fn push_poly_raw(out: &mut String, pts: &[(&str, &str)], fill: &str) {
    out.push_str("        (polyline (pts");
    for &(x, y) in pts {
        out.push_str(" (xy ");
        out.push_str(x);
        out.push(' ');
        out.push_str(y);
        out.push(')');
    }
    out.push_str(") (stroke (width 0.254) (type default)) (fill (type ");
    out.push_str(fill);
    out.push_str(")))\n");
}

#[inline(never)]
fn push_circle_raw(out: &mut String, cx: &str, cy: &str, r: &str, fill: &str) {
    out.push_str("        (circle (center ");
    out.push_str(cx);
    out.push(' ');
    out.push_str(cy);
    out.push_str(") (radius ");
    out.push_str(r);
    out.push_str(") (stroke (width 0.254) (type default)) (fill (type ");
    out.push_str(fill);
    out.push_str(")))\n");
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn push_lib_pin(
    out: &mut String,
    etype: &str,
    lx: i32,
    ly: i32,
    angle: i32,
    len: i32,
    name: &str,
    num: &str,
) {
    out.push_str("        (pin ");
    out.push_str(etype);
    out.push_str(" line ");
    push_at(out, lx, ly, angle);
    out.push_str(" (length ");
    push_step(out, len);
    out.push_str(") (name ");
    push_quoted(out, if name.is_empty() { "~" } else { name });
    out.push_str(" (effects (font (size 1.27 1.27)))) (number ");
    push_quoted(out, num);
    out.push_str(" (effects (font (size 1.27 1.27)))))\n");
}

#[inline(never)]
fn push_instances(out: &mut String, root_uuid: &str, reference: &str) {
    out.push_str("    (instances\n      (project \"\"\n        (path \"/");
    out.push_str(root_uuid);
    out.push_str("\"\n          (reference ");
    push_quoted(out, reference);
    out.push_str(")\n          (unit 1)\n        )\n      )\n    )\n");
}

// ---------------------------------------------------------------------------
// Classification & Sanitization Helpers
// ---------------------------------------------------------------------------

fn kicad_pin_etype(pt: PinType) -> &'static str {
    match pt {
        PinType::Passive => "passive",
        PinType::Nc => "no_connect",
        PinType::In => "input",
        PinType::Out => "output",
        PinType::Bidir => "bidirectional",
        PinType::PwrIn => "power_in",
        PinType::PwrOut => "power_out",
    }
}

fn ref_prefix_for_style(style: SymbolStyle) -> &'static str {
    match style {
        SymbolStyle::Resistor => "R",
        SymbolStyle::Capacitor => "C",
        SymbolStyle::Inductor => "L",
        SymbolStyle::Diode | SymbolStyle::Led => "D",
        SymbolStyle::Mosfet => "Q",
        SymbolStyle::Crystal => "Y",
        SymbolStyle::Switch => "SW",
        SymbolStyle::ConnectorBox => "J",
        SymbolStyle::TestPoint => "TP",
        SymbolStyle::IcBox => "U",
        SymbolStyle::PowerPort | SymbolStyle::GndPort => "#PWR",
        SymbolStyle::PwrFlag => "#FLG",
    }
}

fn sanitize_lib_name(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for c in raw.chars() {
        if c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '+' | '.') {
            out.push(c);
        } else {
            out.push('_');
        }
    }
    if out.is_empty() {
        out.push_str("SYM");
    }
    out
}

fn alloc_unique_lib_name(base: &str, used: &mut BTreeSet<String>) -> String {
    let clean = sanitize_lib_name(base);
    if used.insert(clean.clone()) {
        return clean;
    }
    let mut n = 2usize;
    loop {
        let cand = format!("{}_{}", clean, n);
        if used.insert(cand.clone()) {
            return cand;
        }
        n += 1;
    }
}

/// Check whether a diode/LED's cathode is on the "reverse" side (Top if vertical, Left if horizontal).
fn diode_cathode_reversed(sym: &SchSymbol) -> bool {
    let k_pin = sym
        .pins
        .iter()
        .find(|p| {
            p.display_name.eq_ignore_ascii_case("K")
                || p.display_name.eq_ignore_ascii_case("CATHODE")
        })
        .or_else(|| sym.pins.get(1));
    match k_pin {
        Some(p) if sym.vertical => p.side == PinSide::Top,
        Some(p) => p.side == PinSide::Left,
        None => false,
    }
}

/// Build a canonical deduplication key string for a component library symbol.
/// Reuses `BTreeMap<String, String>` to avoid LLVM monomorphization bloat.
fn symbol_dedup_key(sym: &SchSymbol) -> String {
    let (sx, sy) = sym.pos;
    let mut key = String::with_capacity(128);
    push_i32(&mut key, sym.style as i32);
    key.push('|');
    key.push(if sym.vertical { 'V' } else { 'H' });
    if matches!(sym.style, SymbolStyle::Diode | SymbolStyle::Led) {
        key.push(if diode_cathode_reversed(sym) { 'R' } else { 'F' });
    }
    key.push('|');
    push_i32(&mut key, sym.body_rect.min_x - sx);
    key.push(',');
    push_i32(&mut key, sym.body_rect.min_y - sy);
    key.push(',');
    push_i32(&mut key, sym.body_rect.max_x - sx);
    key.push(',');
    push_i32(&mut key, sym.body_rect.max_y - sy);
    for pin in &sym.pins {
        let lx = pin.tip_pos.0 - sx;
        let ly = sy - pin.tip_pos.1;
        let len = (pin.tip_pos.0 - pin.body_pos.0).abs() + (pin.tip_pos.1 - pin.body_pos.1).abs();
        key.push(';');
        key.push_str(&pin.pad_id);
        key.push(':');
        key.push_str(&pin.display_name);
        key.push(':');
        key.push_str(kicad_pin_etype(pin.pin_type));
        key.push(':');
        push_i32(&mut key, lx);
        key.push(',');
        push_i32(&mut key, ly);
        key.push(',');
        push_i32(&mut key, pin.side.kicad_angle_deg());
        key.push(',');
        push_i32(&mut key, len);
    }
    key
}

// ---------------------------------------------------------------------------
// Library Symbol Graphics & Emitters (Y-up lib space)
// ---------------------------------------------------------------------------

#[inline(never)]
fn push_component_graphics(out: &mut String, sym: &SchSymbol) {
    let (sx, sy) = sym.pos;
    match sym.style {
        SymbolStyle::IcBox | SymbolStyle::ConnectorBox => {
            let x1 = sym.body_rect.min_x - sx;
            let x2 = sym.body_rect.max_x - sx;
            // Lib space is Y-up: min_y in sheet Y-down is larger Y in lib Y-up.
            let y1 = sy - sym.body_rect.min_y;
            let y2 = sy - sym.body_rect.max_y;
            push_rect_steps(out, x1, y1, x2, y2, "background");
        }
        SymbolStyle::Resistor => {
            if sym.vertical {
                push_rect_raw(out, "-1.016", "2.54", "1.016", "-2.54", "none");
            } else {
                push_rect_raw(out, "-2.54", "1.016", "2.54", "-1.016", "none");
            }
        }
        SymbolStyle::Capacitor => {
            if sym.vertical {
                push_poly_raw(out, &[("0", "2.54"), ("0", "0.635")], "none");
                push_poly_raw(out, &[("-1.905", "0.635"), ("1.905", "0.635")], "none");
                push_poly_raw(out, &[("-1.905", "-0.635"), ("1.905", "-0.635")], "none");
                push_poly_raw(out, &[("0", "-0.635"), ("0", "-2.54")], "none");
            } else {
                push_poly_raw(out, &[("-2.54", "0"), ("-0.635", "0")], "none");
                push_poly_raw(out, &[("-0.635", "1.905"), ("-0.635", "-1.905")], "none");
                push_poly_raw(out, &[("0.635", "1.905"), ("0.635", "-1.905")], "none");
                push_poly_raw(out, &[("0.635", "0"), ("2.54", "0")], "none");
            }
        }
        SymbolStyle::Inductor => {
            if sym.vertical {
                push_poly_raw(
                    out,
                    &[
                        ("0", "2.54"),
                        ("0.889", "1.905"),
                        ("0", "1.27"),
                        ("0.889", "0.635"),
                        ("0", "0"),
                        ("0.889", "-0.635"),
                        ("0", "-1.27"),
                        ("0.889", "-1.905"),
                        ("0", "-2.54"),
                    ],
                    "none",
                );
            } else {
                push_poly_raw(
                    out,
                    &[
                        ("-2.54", "0"),
                        ("-1.905", "0.889"),
                        ("-1.27", "0"),
                        ("-0.635", "0.889"),
                        ("0", "0"),
                        ("0.635", "0.889"),
                        ("1.27", "0"),
                        ("1.905", "0.889"),
                        ("2.54", "0"),
                    ],
                    "none",
                );
            }
        }
        SymbolStyle::Diode | SymbolStyle::Led => {
            let rev = diode_cathode_reversed(sym);
            if sym.vertical {
                push_poly_raw(out, &[("0", "2.54"), ("0", "1.27")], "none");
                push_poly_raw(out, &[("0", "-1.27"), ("0", "-2.54")], "none");
                if rev {
                    // Anode bottom (-1.27) -> Cathode top (+1.27)
                    push_poly_raw(
                        out,
                        &[("-1.27", "-1.27"), ("1.27", "-1.27"), ("0", "1.27"), ("-1.27", "-1.27")],
                        "none",
                    );
                    push_poly_raw(out, &[("-1.27", "1.27"), ("1.27", "1.27")], "none");
                } else {
                    // Anode top (+1.27) -> Cathode bottom (-1.27)
                    push_poly_raw(
                        out,
                        &[("-1.27", "1.27"), ("1.27", "1.27"), ("0", "-1.27"), ("-1.27", "1.27")],
                        "none",
                    );
                    push_poly_raw(out, &[("-1.27", "-1.27"), ("1.27", "-1.27")], "none");
                }
                if sym.style == SymbolStyle::Led {
                    push_poly_raw(out, &[("1.6", "0.6"), ("2.6", "-0.4")], "none");
                    push_poly_raw(out, &[("1.6", "-0.4"), ("2.6", "-1.4")], "none");
                }
            } else {
                push_poly_raw(out, &[("-2.54", "0"), ("-1.27", "0")], "none");
                push_poly_raw(out, &[("1.27", "0"), ("2.54", "0")], "none");
                if rev {
                    // Anode right (+1.27) -> Cathode left (-1.27)
                    push_poly_raw(
                        out,
                        &[("1.27", "1.27"), ("1.27", "-1.27"), ("-1.27", "0"), ("1.27", "1.27")],
                        "none",
                    );
                    push_poly_raw(out, &[("-1.27", "1.27"), ("-1.27", "-1.27")], "none");
                } else {
                    // Anode left (-1.27) -> Cathode right (+1.27)
                    push_poly_raw(
                        out,
                        &[("-1.27", "1.27"), ("-1.27", "-1.27"), ("1.27", "0"), ("-1.27", "1.27")],
                        "none",
                    );
                    push_poly_raw(out, &[("1.27", "1.27"), ("1.27", "-1.27")], "none");
                }
                if sym.style == SymbolStyle::Led {
                    push_poly_raw(out, &[("0.4", "1.6"), ("1.4", "2.6")], "none");
                    push_poly_raw(out, &[("-0.6", "1.6"), ("0.4", "2.6")], "none");
                }
            }
        }
        SymbolStyle::Mosfet => {
            // N-channel MOSFET in Y-up lib space: Gate left (-2.54,0), Drain top (+2.54,+2.54), Source bot (+2.54,-2.54).
            push_poly_raw(out, &[("-2.54", "0"), ("-1.397", "0")], "none");
            push_poly_raw(out, &[("-1.397", "1.778"), ("-1.397", "-1.778")], "none");
            // 3-dash vertical channel
            push_poly_raw(out, &[("-0.508", "2.032"), ("-0.508", "1.016")], "none");
            push_poly_raw(out, &[("-0.508", "0.508"), ("-0.508", "-0.508")], "none");
            push_poly_raw(out, &[("-0.508", "-1.016"), ("-0.508", "-2.032")], "none");
            // Drain arm (+Y), Source arm (-Y), body tie to Source
            push_poly_raw(out, &[("-0.508", "1.524"), ("2.54", "1.524"), ("2.54", "2.54")], "none");
            push_poly_raw(out, &[("-0.508", "-1.524"), ("2.54", "-1.524"), ("2.54", "-2.54")], "none");
            push_poly_raw(out, &[("-0.508", "0"), ("2.54", "0"), ("2.54", "-1.524")], "none");
            // Inward body arrow pointing left toward channel
            push_poly_raw(
                out,
                &[("-0.457", "0"), ("0.762", "0.508"), ("0.762", "-0.508"), ("-0.457", "0")],
                "outline",
            );
        }
        SymbolStyle::Crystal => {
            push_poly_raw(out, &[("-2.54", "0"), ("-1.27", "0")], "none");
            push_poly_raw(out, &[("1.27", "0"), ("2.54", "0")], "none");
            push_poly_raw(out, &[("-1.27", "1.905"), ("-1.27", "-1.905")], "none");
            push_poly_raw(out, &[("1.27", "1.905"), ("1.27", "-1.905")], "none");
            push_rect_raw(out, "-0.635", "1.27", "0.635", "-1.27", "none");
            if sym.pins.iter().any(|p| p.side == PinSide::Bottom) {
                push_poly_raw(out, &[("-2.54", "-2.54"), ("2.54", "-2.54")], "none");
            }
        }
        SymbolStyle::Switch => {
            if sym.vertical {
                push_poly_raw(out, &[("0", "2.54"), ("0", "1.524")], "none");
                push_circle_raw(out, "0", "1.143", "0.381", "none");
                push_circle_raw(out, "0", "-1.143", "0.381", "none");
                push_poly_raw(out, &[("0", "-1.524"), ("0", "-2.54")], "none");
                push_poly_raw(out, &[("0.381", "-1.143"), ("1.524", "1.143")], "none");
            } else {
                push_poly_raw(out, &[("-2.54", "0"), ("-1.524", "0")], "none");
                push_circle_raw(out, "-1.143", "0", "0.381", "none");
                push_circle_raw(out, "1.143", "0", "0.381", "none");
                push_poly_raw(out, &[("1.524", "0"), ("2.54", "0")], "none");
                push_poly_raw(out, &[("-1.143", "0.381"), ("1.143", "1.524")], "none");
            }
        }
        SymbolStyle::TestPoint => {
            push_circle_raw(out, "0", "0", "1.27", "none");
        }
        SymbolStyle::PowerPort | SymbolStyle::GndPort | SymbolStyle::PwrFlag => {}
    }
}

#[inline(never)]
fn push_component_lib_symbol(out: &mut String, lib_name: &str, sym: &SchSymbol) {
    let is_box = matches!(sym.style, SymbolStyle::IcBox | SymbolStyle::ConnectorBox);
    out.push_str("    (symbol \"Tracera:");
    push_escaped(out, lib_name);
    out.push_str("\"\n");
    if is_box {
        out.push_str("      (pin_names (offset 1.016))\n");
    } else {
        // CRITICAL KiCad 8.0.9 rule: bare `hide` inside lib_symbols (NEVER `(hide yes)` here).
        out.push_str("      (pin_numbers hide)\n");
        out.push_str("      (pin_names (offset 0) hide)\n");
    }
    out.push_str("      (exclude_from_sim no)\n");
    out.push_str("      (in_bom yes)\n");
    out.push_str("      (on_board yes)\n");
    push_prop(out, "      ", "Reference", ref_prefix_for_style(sym.style), 0, 0, false, None);
    push_prop(out, "      ", "Value", lib_name, 0, 0, false, None);
    push_prop(out, "      ", "Footprint", "", 0, 0, true, None);
    push_prop(out, "      ", "Datasheet", "", 0, 0, true, None);

    // Prefix-free unit _0_1 (graphics)
    out.push_str("      (symbol \"");
    push_escaped(out, lib_name);
    out.push_str("_0_1\"\n");
    push_component_graphics(out, sym);
    out.push_str("      )\n");

    // Prefix-free unit _1_1 (pins in Y-up lib space)
    out.push_str("      (symbol \"");
    push_escaped(out, lib_name);
    out.push_str("_1_1\"\n");
    let (sx, sy) = sym.pos;
    for pin in &sym.pins {
        let lx = pin.tip_pos.0 - sx;
        let ly = sy - pin.tip_pos.1;
        let len = (pin.tip_pos.0 - pin.body_pos.0).abs() + (pin.tip_pos.1 - pin.body_pos.1).abs();
        push_lib_pin(
            out,
            kicad_pin_etype(pin.pin_type),
            lx,
            ly,
            pin.side.kicad_angle_deg(),
            len,
            &pin.display_name,
            &pin.pad_id,
        );
    }
    out.push_str("      )\n");
    out.push_str("    )\n");
}

#[inline(never)]
fn push_power_lib_symbol(out: &mut String, lib_net: &str, net: &str, is_gnd: bool) {
    out.push_str("    (symbol \"TraceraPower:");
    push_escaped(out, lib_net);
    out.push_str("\"\n");
    out.push_str("      (power)\n");
    out.push_str("      (pin_numbers hide)\n");
    out.push_str("      (pin_names (offset 0) hide)\n");
    out.push_str("      (exclude_from_sim no)\n");
    out.push_str("      (in_bom yes)\n");
    out.push_str("      (on_board yes)\n");
    push_prop(out, "      ", "Reference", "#PWR", 0, if is_gnd { -5 } else { 5 }, true, None);
    push_prop(out, "      ", "Value", net, 0, if is_gnd { -3 } else { 3 }, false, None);
    push_prop(out, "      ", "Footprint", "", 0, 0, true, None);
    push_prop(out, "      ", "Datasheet", "", 0, 0, true, None);

    out.push_str("      (symbol \"");
    push_escaped(out, lib_net);
    out.push_str("_0_1\"\n");
    if is_gnd {
        // Downward GND triangle in Y-up lib space
        push_poly_raw(
            out,
            &[
                ("0", "0"),
                ("0", "-1.27"),
                ("1.27", "-1.27"),
                ("0", "-2.54"),
                ("-1.27", "-1.27"),
                ("0", "-1.27"),
            ],
            "none",
        );
    } else {
        // Upward power rail arrow/bar in Y-up lib space
        push_poly_raw(out, &[("0", "0"), ("0", "1.27")], "none");
        push_poly_raw(out, &[("-1.27", "1.27"), ("0", "2.54"), ("1.27", "1.27")], "none");
    }
    out.push_str("      )\n");

    // Official KiCad 8.0.9 power.kicad_sym pin: NO `hide` on `(pin ...)` itself!
    out.push_str("      (symbol \"");
    push_escaped(out, lib_net);
    out.push_str("_1_1\"\n");
    push_lib_pin(out, "power_in", 0, 0, 270, 0, net, "1");
    out.push_str("      )\n");
    out.push_str("    )\n");
}

#[inline(never)]
fn push_pwr_flag_lib_symbol(out: &mut String) {
    out.push_str("    (symbol \"TraceraPower:PWR_FLAG\"\n");
    out.push_str("      (power)\n");
    out.push_str("      (pin_numbers hide)\n");
    out.push_str("      (pin_names (offset 0) hide)\n");
    out.push_str("      (exclude_from_sim no)\n");
    out.push_str("      (in_bom yes)\n");
    out.push_str("      (on_board yes)\n");
    push_prop(out, "      ", "Reference", "#FLG", 0, 4, true, None);
    push_prop(out, "      ", "Value", "PWR_FLAG", 0, 3, false, None);
    push_prop(out, "      ", "Footprint", "", 0, 0, true, None);
    push_prop(out, "      ", "Datasheet", "", 0, 0, true, None);
    out.push_str("      (symbol \"PWR_FLAG_0_1\"\n");
    push_poly_raw(
        out,
        &[
            ("0", "0"),
            ("0", "1.27"),
            ("-1.27", "2.54"),
            ("0", "3.81"),
            ("1.27", "2.54"),
            ("0", "1.27"),
        ],
        "none",
    );
    out.push_str("      )\n");
    out.push_str("      (symbol \"PWR_FLAG_1_1\"\n");
    push_lib_pin(out, "power_out", 0, 0, 90, 0, "pwr", "1");
    out.push_str("      )\n");
    out.push_str("    )\n");
}

// ---------------------------------------------------------------------------
// Public Entry Point
// ---------------------------------------------------------------------------

/// Export a self-contained KiCad 8.0.9 (`version 20231120`) `.kicad_sch` schematic.
/// Works in both Phase-1 circuit-only mode (`outline: None`) and Phase-2 PCB mode.
pub fn export_kicad_sch(state: &BoardState) -> Result<String, CoreError> {
    let sheet = build_schematic(state, None);
    export_kicad_sch_sheet(&sheet)
}

/// Export all paginated schematic sheets (or the single root sheet when `sub_sheets` is empty)
/// as `(sheet_name, kicad_sch_text)` pairs.
#[inline(never)]
pub fn export_kicad_sch_sheets(state: &BoardState) -> Result<Vec<(String, String)>, CoreError> {
    let sheet = build_schematic(state, None);
    if sheet.sub_sheets.is_empty() {
        Ok(vec![("sheet_1".to_string(), export_kicad_sch_sheet(&sheet)?)])
    } else {
        let mut out = Vec::with_capacity(sheet.sub_sheets.len());
        for sub in &sheet.sub_sheets {
            let name = format!("sheet_{}", sub.sheet_index.max(1));
            out.push((name, export_kicad_sch_sheet(sub)?));
        }
        Ok(out)
    }
}

/// Export a single `SchematicSheet` IR to KiCad 8.0.9 (`version 20231120`) `.kicad_sch` S-expr.
#[inline(never)]
pub fn export_kicad_sch_sheet(sheet: &SchematicSheet) -> Result<String, CoreError> {
    let sheet_idx = sheet.sheet_index.max(1);
    let sheet_cnt = sheet.sheet_count.max(sheet_idx);

    // 1. Deduplicate component lib symbols and allocate deterministic prefix-free LibNames.
    let mut used_comp_lib_names: BTreeSet<String> = BTreeSet::new();
    let mut sig_to_lib: BTreeMap<String, String> = BTreeMap::new();
    let mut lib_defs: Vec<(String, &SchSymbol)> = Vec::new();
    let mut sym_lib_names: Vec<String> = Vec::with_capacity(sheet.symbols.len());

    for sym in &sheet.symbols {
        let sig = symbol_dedup_key(sym);
        let lib_name = if let Some(existing) = sig_to_lib.get(&sig) {
            existing.clone()
        } else {
            let name = alloc_unique_lib_name(&sym.kicad_ref, &mut used_comp_lib_names);
            sig_to_lib.insert(sig, name.clone());
            lib_defs.push((name.clone(), sym));
            name
        };
        sym_lib_names.push(lib_name);
    }

    // 2. Build deterministic collision-free net emission map (prevents `${` -> `$ {` shorting)
    //    and collect unique power port nets for `"TraceraPower:<LibNet>"` symbols.
    let net_emit_map = build_collision_free_net_map(sheet);
    let mut power_nets: Vec<(String, bool)> = Vec::new();
    for pp in &sheet.power_ports {
        if !power_nets.iter().any(|(n, _)| n == &pp.net) {
            power_nets.push((pp.net.clone(), pp.is_gnd));
        }
    }
    tracera_core::compact_sort_by(&mut power_nets, |a, b| a.0.cmp(&b.0));
    let mut used_pwr_lib_names: BTreeSet<String> = BTreeSet::new();
    used_pwr_lib_names.insert("PWR_FLAG".to_string());
    let mut pwr_net_to_lib: BTreeMap<String, String> = BTreeMap::new();
    for (net, _) in &power_nets {
        let emit_net = net_emit_map.get(net).map(String::as_str).unwrap_or(net.as_str());
        let lname = alloc_unique_lib_name(emit_net, &mut used_pwr_lib_names);
        pwr_net_to_lib.insert(net.clone(), lname);
    }

    let mut out = String::with_capacity(16_384);
    out.push_str("(kicad_sch\n");
    out.push_str("  (version 20231120)\n");
    out.push_str("  (generator \"tracera\")\n");
    out.push_str("  (generator_version \"1.4\")\n");
    out.push_str("  ");
    push_uuid(&mut out, &sheet.root_uuid);
    out.push('\n');

    let (pw, ph) = sheet.paper.dims_steps();
    if sheet.width_steps == pw && sheet.height_steps == ph {
        out.push_str("  (paper \"");
        out.push_str(sheet.paper.kicad_paper_str());
        out.push_str("\")\n");
    } else {
        out.push_str("  (paper \"User\" ");
        push_step(&mut out, sheet.width_steps);
        out.push(' ');
        push_step(&mut out, sheet.height_steps);
        out.push_str(")\n");
    }

    out.push_str("  (title_block\n    (title ");
    push_quoted(&mut out, &sheet.title_block.title);
    out.push_str(")\n    (comment 1 \"Sheet ");
    push_i32(&mut out, sheet_idx as i32);
    out.push('/');
    push_i32(&mut out, sheet_cnt as i32);
    out.push_str("\")\n  )\n");

    // 3. Emit (lib_symbols ...)
    out.push_str("  (lib_symbols\n");
    for (lib_name, sym) in &lib_defs {
        push_component_lib_symbol(&mut out, lib_name, sym);
    }
    for (net, is_gnd) in &power_nets {
        let lib_net = &pwr_net_to_lib[net];
        let emit_net = net_emit_map.get(net).map(String::as_str).unwrap_or(net.as_str());
        push_power_lib_symbol(&mut out, lib_net, emit_net, *is_gnd);
    }
    if !sheet.pwr_flags.is_empty() {
        push_pwr_flag_lib_symbol(&mut out);
    }
    out.push_str("  )\n");

    // 4. Emit split wires (deduplicated to keep KiCad 8 ERC clean on local Manhattan channels)
    let mut emitted_wires: Vec<((i32, i32), (i32, i32))> = Vec::with_capacity(sheet.wires.len());
    for (wi, w) in sheet.wires.iter().enumerate() {
        if w.a == w.b {
            continue;
        }
        let canon = if w.a <= w.b { (w.a, w.b) } else { (w.b, w.a) };
        if emitted_wires.contains(&canon) {
            continue;
        }
        emitted_wires.push(canon);
        out.push_str("  (wire (pts ");
        push_xy(&mut out, w.a.0, w.a.1);
        out.push(' ');
        push_xy(&mut out, w.b.0, w.b.1);
        out.push_str(") (stroke (width 0) (type default)) ");
        let u = det_uuid(&format!("sch:wire:{}:{}:{}:{}:{}", wi, w.a.0, w.a.1, w.b.0, w.b.1));
        push_uuid(&mut out, &u);
        out.push_str(")\n");
    }

    // 5. Emit junctions (deduplicated by exact grid position for clean KiCad 8 ERC)
    let mut emitted_juncs: Vec<(i32, i32)> = Vec::with_capacity(sheet.junctions.len());
    for (ji, j) in sheet.junctions.iter().enumerate() {
        if emitted_juncs.contains(&j.pos) {
            continue;
        }
        emitted_juncs.push(j.pos);
        out.push_str("  (junction ");
        push_at2(&mut out, j.pos.0, j.pos.1);
        out.push_str(" (diameter 0) (color 0 0 0 0) ");
        let u = det_uuid(&format!("sch:junc:{}:{}:{}", ji, j.pos.0, j.pos.1));
        push_uuid(&mut out, &u);
        out.push_str(")\n");
    }

    // 6. Emit no_connect markers
    for (ni, nc) in sheet.no_connects.iter().enumerate() {
        out.push_str("  (no_connect ");
        push_at2(&mut out, nc.pos.0, nc.pos.1);
        out.push(' ');
        let u = det_uuid(&format!("sch:nc:{}:{}:{}", ni, nc.pos.0, nc.pos.1));
        push_uuid(&mut out, &u);
        out.push_str(")\n");
    }

    // 7. Emit global net labels with exact KiCad 8.0.9 Left/Right orientation
    //    (global_label keeps net names slash-free to match .kicad_pcb 1:1 under --schematic-parity).
    for (li, lbl) in sheet.labels.iter().enumerate() {
        let (angle, justify) = match lbl.dir {
            LabelDir::Right => (0, "left"),
            LabelDir::Left => (180, "right"),
        };
        let emit_text = net_emit_map
            .get(&lbl.text)
            .map(String::as_str)
            .unwrap_or(lbl.text.as_str());
        out.push_str("  (global_label ");
        push_quoted(&mut out, emit_text);
        out.push_str(" (shape bidirectional) ");
        push_at(&mut out, lbl.pos.0, lbl.pos.1, angle);
        out.push_str(" (effects (font (size 1.27 1.27)) (justify ");
        out.push_str(justify);
        out.push_str(")) ");
        let u = det_uuid(&format!("sch:lbl:{}:{}:{}:{}", li, lbl.pos.0, lbl.pos.1, lbl.text));
        push_uuid(&mut out, &u);
        out.push_str(")\n");
    }

    // 8. Emit placed component symbols
    for (sym, lib_name) in sheet.symbols.iter().zip(sym_lib_names.iter()) {
        let (sx, sy) = sym.pos;
        out.push_str("  (symbol\n    (lib_id \"Tracera:");
        push_escaped(&mut out, lib_name);
        out.push_str("\")\n    ");
        push_at(&mut out, sx, sy, 0);
        out.push_str("\n    (unit 1)\n    (exclude_from_sim no)\n    (in_bom yes)\n    (on_board yes)\n    (dnp ");
        out.push_str(if sym.dnp { "yes" } else { "no" });
        out.push_str(")\n    ");
        push_uuid(&mut out, &sym.sym_uuid);
        out.push('\n');

        let (rx, ry, vx, vy, just) = if sym.vertical {
            (
                sym.body_rect.max_x + 2,
                sy - 1,
                sym.body_rect.max_x + 2,
                sy + 1,
                Some("left"),
            )
        } else {
            (sx, sym.body_rect.min_y - 1, sx, sym.body_rect.max_y + 1, None)
        };
        push_prop(&mut out, "    ", "Reference", &sym.kicad_ref, rx, ry, false, just);
        push_prop(&mut out, "    ", "Value", &sym.value, vx, vy, false, just);
        let fp_full = format!("tracera:{}", sym.footprint_name);
        push_prop(&mut out, "    ", "Footprint", &fp_full, sx, sy, true, None);
        push_prop(&mut out, "    ", "Datasheet", "", sx, sy, true, None);
        if let Some(ref lcsc) = sym.lcsc {
            if !lcsc.is_empty() {
                push_prop(&mut out, "    ", "LCSC", lcsc, sx, sy, true, None);
            }
        }
        if let Some(ref mpn) = sym.mpn {
            if !mpn.is_empty() {
                push_prop(&mut out, "    ", "MPN", mpn, sx, sy, true, None);
            }
        }
        if sym.kicad_ref != sym.refdes {
            push_prop(&mut out, "    ", "Tracera_Ref", &sym.refdes, sx, sy, true, None);
        }

        for pin in &sym.pins {
            out.push_str("    (pin ");
            push_quoted(&mut out, &pin.pad_id);
            out.push(' ');
            let pu = det_uuid(&format!("sch:sym:{}:pin:{}", sym.refdes, pin.pad_id));
            push_uuid(&mut out, &pu);
            out.push_str(")\n");
        }
        push_instances(&mut out, &sheet.root_uuid, &sym.kicad_ref);
        out.push_str("  )\n");
    }

    // 9. Emit placed power ports (#PWR01, ...)
    for pp in &sheet.power_ports {
        let lib_net = &pwr_net_to_lib[&pp.net];
        let (px, py) = pp.pos;
        let rot = if pp.is_gnd || pp.up { 0 } else { 180 };
        let val_y = if pp.is_gnd || !pp.up { py + 3 } else { py - 3 };
        let ref_y = if pp.is_gnd || !pp.up { py + 5 } else { py - 5 };

        out.push_str("  (symbol\n    (lib_id \"TraceraPower:");
        push_escaped(&mut out, lib_net);
        out.push_str("\")\n    ");
        push_at(&mut out, px, py, rot);
        out.push_str("\n    (unit 1)\n    (exclude_from_sim no)\n    (in_bom yes)\n    (on_board yes)\n    (dnp no)\n    ");
        let pu = det_uuid(&format!("sch:pwr:{}", pp.refdes));
        push_uuid(&mut out, &pu);
        out.push('\n');

        let emit_net = net_emit_map
            .get(&pp.net)
            .map(String::as_str)
            .unwrap_or(pp.net.as_str());
        push_prop(&mut out, "    ", "Reference", &pp.refdes, px, ref_y, true, None);
        push_prop(&mut out, "    ", "Value", emit_net, px, val_y, false, None);
        push_prop(&mut out, "    ", "Footprint", "", px, py, true, None);
        push_prop(&mut out, "    ", "Datasheet", "", px, py, true, None);
        out.push_str("    (pin \"1\" ");
        let ppu = det_uuid(&format!("sch:pwr:{}:pin:1", pp.refdes));
        push_uuid(&mut out, &ppu);
        out.push_str(")\n");
        push_instances(&mut out, &sheet.root_uuid, &pp.refdes);
        out.push_str("  )\n");
    }

    // 10. Emit placed PWR_FLAG instances (#FLG01, ...)
    for flg in &sheet.pwr_flags {
        let (fx, fy) = flg.pos;
        out.push_str("  (symbol\n    (lib_id \"TraceraPower:PWR_FLAG\")\n    ");
        push_at(&mut out, fx, fy, 0);
        out.push_str("\n    (unit 1)\n    (exclude_from_sim no)\n    (in_bom yes)\n    (on_board yes)\n    (dnp no)\n    ");
        let fu = det_uuid(&format!("sch:flg:{}", flg.refdes));
        push_uuid(&mut out, &fu);
        out.push('\n');

        push_prop(&mut out, "    ", "Reference", &flg.refdes, fx, fy - 4, true, None);
        push_prop(&mut out, "    ", "Value", "PWR_FLAG", fx, fy - 3, true, None);
        push_prop(&mut out, "    ", "Footprint", "", fx, fy, true, None);
        push_prop(&mut out, "    ", "Datasheet", "", fx, fy, true, None);
        out.push_str("    (pin \"1\" ");
        let fpu = det_uuid(&format!("sch:flg:{}:pin:1", flg.refdes));
        push_uuid(&mut out, &fpu);
        out.push_str(")\n");
        push_instances(&mut out, &sheet.root_uuid, &flg.refdes);
        out.push_str("  )\n");
    }

    // 11. Mandatory root sheet_instances
    out.push_str("  (sheet_instances\n    (path \"/\" (page \"");
    push_i32(&mut out, sheet_idx as i32);
    out.push_str("\"))\n  )\n");
    out.push_str(")\n");
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use tracera_core::{
        fmt_step_mm, Component, HoleType, Layer, MountType, Net, NetClass, Pad, PadRef, PadShape,
        Pt, RectNm, SilkLabel,
    };

    fn mk_pad(id: &str, pin_type: PinType, hole_type: HoleType) -> Pad {
        Pad {
            id: id.to_string(),
            pos: Pt::new(0, 0),
            size: (600_000, 600_000),
            rot_mdeg: 0,
            shape: PadShape::Rect,
            hole_type,
            drill_nm: if hole_type == HoleType::None { 0 } else { 800_000 },
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![],
            pin_type,
            thermal_relief: true,
            fine_pitch: false,
        }
    }

    fn mk_comp(
        refdes: &str,
        fp: &str,
        val: &str,
        mount: MountType,
        pads: Vec<Pad>,
        aliases: &[(&str, &[&str])],
    ) -> Component {
        let mut pin_aliases = BTreeMap::new();
        for &(k, v) in aliases {
            pin_aliases.insert(k.to_string(), v.iter().map(|s| s.to_string()).collect());
        }
        Component {
            refdes: refdes.to_string(),
            footprint_name: fp.to_string(),
            value: val.to_string(),
            lcsc: Some("C12345".into()),
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: mount,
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
            pin_aliases,
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        }
    }

    /// Lightweight S-expr balance checker ensuring valid quoting and matched parentheses.
    fn assert_balanced_sexpr(src: &str) {
        let mut depth = 0i32;
        let mut in_str = false;
        let mut esc = false;
        for c in src.chars() {
            if in_str {
                if esc {
                    esc = false;
                } else if c == '\\' {
                    esc = true;
                } else if c == '"' {
                    in_str = false;
                }
            } else {
                match c {
                    '"' => in_str = true,
                    '(' => depth += 1,
                    ')' => {
                        depth -= 1;
                        assert!(depth >= 0, "unmatched ')' in .kicad_sch");
                    }
                    _ => {}
                }
            }
        }
        assert!(!in_str, "unterminated string literal in .kicad_sch");
        assert_eq!(depth, 0, "unbalanced parentheses (depth={}) in .kicad_sch", depth);
    }

    #[test]
    fn test_kicad_sch_v20231120_syntax_erc_rules_and_exact_pin_coordinates() {
        let mut st = BoardState::new(); // Phase-1 circuit (outline = None)
        st.labels = Arc::new(vec![SilkLabel {
            text: "Power ${REV} \"Board\"".into(),
            pos: Pt::new(0, 0),
            layer: Layer::Top,
            size_nm: 1_000_000,
            stroke_nm: 150_000,
            rot_mdeg: 0,
            auto_refdes: None,
        }]);

        let mut comps = BTreeMap::new();
        // Non-digit-ending refdes (J_USB -> J_USB1 + hidden Tracera_Ref "J_USB")
        comps.insert(
            "J_USB".into(),
            mk_comp(
                "J_USB",
                "USB_C_Receptacle_16P",
                "USB-C",
                MountType::Smd,
                vec![
                    mk_pad("A4B9", PinType::PwrOut, HoleType::None),
                    mk_pad("B4A9", PinType::PwrOut, HoleType::None),
                    mk_pad("A1B12", PinType::PwrIn, HoleType::None),
                    mk_pad("A6", PinType::Bidir, HoleType::None),
                    mk_pad("A7", PinType::Bidir, HoleType::None),
                    mk_pad("A8", PinType::Nc, HoleType::None),
                    mk_pad("PEG1", PinType::Nc, HoleType::Npth),
                ],
                &[("VBUS", &["A4B9", "B4A9"]), ("GND", &["A1B12"]), ("DP", &["A6"]), ("DN", &["A7"])],
            ),
        );
        // Regulator with duplicate PwrOut on VOUT
        comps.insert(
            "U_3V3".into(),
            mk_comp(
                "U_3V3",
                "SOT-223",
                "AMS1117-3.3",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrOut, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                    mk_pad("4", PinType::PwrOut, HoleType::None),
                ],
                &[("GND", &["1"]), ("VOUT", &["2", "4"]), ("VIN", &["3"])],
            ),
        );
        // MCU with ${VAR} in value, signal pins, power_in, and NC pin
        comps.insert(
            "U1".into(),
            mk_comp(
                "U1",
                "QFN-16",
                "MCU_${TAG}",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrIn, HoleType::None),
                    mk_pad("3", PinType::Bidir, HoleType::None),
                    mk_pad("4", PinType::Bidir, HoleType::None),
                    mk_pad("5", PinType::Out, HoleType::None),
                    mk_pad("6", PinType::Nc, HoleType::None),
                ],
                &[("VDD", &["1"]), ("GND", &["2"]), ("DP", &["3"]), ("DN", &["4"]), ("LED", &["5"])],
            ),
        );
        // Decoupling cap + LED + resistor + DNP resistor
        comps.insert(
            "C1".into(),
            mk_comp(
                "C1",
                "CAP_0603",
                "100nF",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        comps.insert(
            "R_LED".into(),
            mk_comp(
                "R_LED",
                "RES_0603",
                "1k",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        comps.insert(
            "D_LED".into(),
            mk_comp(
                "D_LED",
                "LED_0603",
                "GREEN",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[("A", &["1"]), ("K", &["2"])],
            ),
        );
        let mut r_dnp = mk_comp(
            "R_OPT",
            "RES_0603",
            "10k",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::Passive, HoleType::None),
                mk_pad("2", PinType::Passive, HoleType::None),
            ],
            &[],
        );
        r_dnp.dnp = true;
        comps.insert("R_OPT".into(), r_dnp);
        st.components = Arc::new(comps);

        let mut nets = BTreeMap::new();
        let add_net = |nets: &mut BTreeMap<String, Net>, name: &str, pads: &[(&str, &str)]| {
            nets.insert(
                name.to_string(),
                Net {
                    name: name.to_string(),
                    pads: pads.iter().map(|&(r, p)| PadRef::new(r, p)).collect(),
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        };
        add_net(&mut nets, "VBUS", &[("J_USB", "A4B9"), ("J_USB", "B4A9"), ("U_3V3", "3")]);
        add_net(&mut nets, "3V3", &[("U_3V3", "2"), ("U_3V3", "4"), ("U1", "1"), ("C1", "1"), ("R_OPT", "1")]);
        add_net(&mut nets, "GND", &[("J_USB", "A1B12"), ("U_3V3", "1"), ("U1", "2"), ("C1", "2"), ("D_LED", "2"), ("R_OPT", "2")]);
        add_net(&mut nets, "USB_DP", &[("J_USB", "A6"), ("U1", "3")]);
        add_net(&mut nets, "USB_DN", &[("J_USB", "A7"), ("U1", "4")]);
        add_net(&mut nets, "LED_DRV", &[("U1", "5"), ("R_LED", "1")]);
        add_net(&mut nets, "LED_A", &[("R_LED", "2"), ("D_LED", "1")]);
        st.nets = Arc::new(nets);

        let sch1 = export_kicad_sch(&st).unwrap();
        let sch2 = export_kicad_sch(&st).unwrap();
        assert_eq!(sch1, sch2, ".kicad_sch export must be deterministic");
        assert_balanced_sexpr(&sch1);

        // 1. Exact KiCad 8.0.9 header, footer, multi-sheet title_block comment & paper
        assert!(sch1.starts_with("(kicad_sch\n  (version 20231120)\n  (generator \"tracera\")\n  (generator_version \"1.4\")\n"));
        assert!(sch1.contains("    (comment 1 \"Sheet 1/1\")\n"));
        assert!(sch1.contains("  (sheet_instances\n    (path \"/\" (page \"1\"))\n  )\n)\n"));

        // 2. CRITICAL KiCad 8.0.9 bare `hide` rule inside lib_symbols vs `(hide yes)` inside effects
        assert!(sch1.contains("(pin_numbers hide)"));
        assert!(sch1.contains("(pin_names (offset 0) hide)"));
        assert!(!sch1.contains("(pin_numbers (hide yes))"), "NEVER use (hide yes) on pin_numbers!");
        assert!(!sch1.contains("(pin_names (offset 0) (hide yes))"), "NEVER use (hide yes) on pin_names!");
        assert!(sch1.contains("(effects (font (size 1.27 1.27)) (hide yes))"));
        assert!(!sch1.contains("fields_autoplaced"), "must omit fields_autoplaced");

        // 3. No `${` variable expansion hazard anywhere
        assert!(!sch1.contains("${"), "must neutralize ${{ to prevent ERCE_UNRESOLVED_VARIABLE");
        assert!(sch1.contains("Power $ {REV} \\\"Board\\\""));
        assert!(sch1.contains("MCU_$ {TAG}"));

        // 4. Isolated TraceraPower library + exact power pin syntax (no `hide` on `(pin ...)`) + PWR_FLAG
        assert!(!sch1.contains("\"power:"), "must never emit built-in power: library");
        assert!(sch1.contains("(symbol \"TraceraPower:GND\"\n      (power)"));
        assert!(sch1.contains("(pin power_in line (at 0 0 270) (length 0) (name \"GND\" (effects (font (size 1.27 1.27)))) (number \"1\" (effects (font (size 1.27 1.27)))))"));
        assert!(sch1.contains("(symbol \"TraceraPower:PWR_FLAG\"\n      (power)"));
        assert!(sch1.contains("(pin power_out line (at 0 0 90) (length 0) (name \"pwr\" (effects (font (size 1.27 1.27)))) (number \"1\" (effects (font (size 1.27 1.27)))))"));

        // 5. Prefix-free unit sub-symbols
        assert!(!sch1.contains("(symbol \"TraceraPower:GND_0_1\""));
        assert!(sch1.contains("(symbol \"GND_0_1\""));
        assert!(sch1.contains("(symbol \"GND_1_1\""));
        assert!(sch1.contains("(symbol \"PWR_FLAG_0_1\""));
        assert!(sch1.contains("(symbol \"PWR_FLAG_1_1\""));

        // 6. Exact lowercase "tracera:<footprint>" + sanitized refdes + hidden Tracera_Ref + DNP
        assert!(sch1.contains("\"tracera:USB_C_Receptacle_16P\""));
        assert!(sch1.contains("\"tracera:QFN-16\""));
        assert!(sch1.contains("(property \"Reference\" \"J_USB1\""));
        assert!(sch1.contains("(property \"Tracera_Ref\" \"J_USB\""));
        assert!(sch1.contains("(reference \"J_USB1\")"));
        assert!(sch1.contains("(dnp yes)"));
        assert!(sch1.contains("(dnp no)"));

        // 7. Zero no_connect pin electrical type; explicit (no_connect (at ...)) markers present
        assert!(!sch1.contains("(pin no_connect "), "NC pins must be emitted as passive");
        assert!(sch1.contains("  (no_connect (at "));

        // 8. Exact global_label orientations (Right -> 0 / left, Left -> 180 / right, no Intersheetrefs)
        assert!(sch1.contains("  (global_label \""));
        assert!(sch1.contains("(shape bidirectional)"));
        assert!(!sch1.contains("  (label \""), "must use global_label for slash-free KiCad parity");
        assert!(!sch1.contains("Intersheetrefs"), "must omit Intersheetrefs on global_label");
        assert!(sch1.contains("(effects (font (size 1.27 1.27)) (justify left))"));
        assert!(sch1.contains("(effects (font (size 1.27 1.27)) (justify right))"));

        // 9. Mathematical 0.00 mm pin-tip verification against build_schematic IR
        let sheet = build_schematic(&st, None);
        for sym in &sheet.symbols {
            let (sx, sy) = sym.pos;
            // Verify placed symbol header and UUID appear verbatim
            let placed_at = format!("(at {} {} 0)", fmt_step_mm(sx), fmt_step_mm(sy));
            assert!(sch1.contains(&placed_at), "missing placed symbol at {} for {}", placed_at, sym.refdes);
            assert!(sch1.contains(&format!("(uuid \"{}\")", sym.sym_uuid)));
            for pin in &sym.pins {
                let lx = pin.tip_pos.0 - sx;
                let ly = sy - pin.tip_pos.1;
                // Inverse transform check: sheet = (sx + lx, sy - ly) == tip_pos to exact 0.00 mm
                assert_eq!((sx + lx, sy - ly), pin.tip_pos);
                let pin_at = format!(
                    "(at {} {} {})",
                    fmt_step_mm(lx),
                    fmt_step_mm(ly),
                    pin.side.kicad_angle_deg()
                );
                assert!(
                    sch1.contains(&pin_at),
                    "missing lib pin transform {} for {}.{}",
                    pin_at,
                    sym.refdes,
                    pin.pad_id
                );
            }
        }
    }

    #[test]
    fn test_kicad_sch_local_manhattan_wires_junctions_and_multi_sheet_export() {
        // Build a >48 part multi-zone circuit so Wave 1 activates both:
        //  (a) local intra-zone Manhattan wires + T-junctions, AND
        //  (b) multi-sheet pagination across 3 functional sheets with cross-sheet ports.
        let mut st = BoardState::new();
        let mut comps = BTreeMap::new();
        let mut nets = BTreeMap::new();
        let add_net = |nets: &mut BTreeMap<String, Net>, name: &str, pads: &[(&str, &str)]| {
            nets.insert(
                name.to_string(),
                Net {
                    name: name.to_string(),
                    pads: pads.iter().map(|&(r, p)| PadRef::new(r, p)).collect(),
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        };

        // Zone 1 (Power/USB): USB-C + LDO + 18 passives
        let mut j_usb = mk_comp(
            "J_USB",
            "USB_C_Receptacle_16P",
            "USB-C",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::PwrOut, HoleType::None),
                mk_pad("2", PinType::PwrIn, HoleType::None),
                mk_pad("3", PinType::Bidir, HoleType::None),
            ],
            &[("VBUS", &["1"]), ("GND", &["2"]), ("DP", &["3"])],
        );
        j_usb.sch_group = Some("usb".into());
        comps.insert("J_USB".into(), j_usb);

        let mut u_reg = mk_comp(
            "U_REG",
            "SOT-223",
            "AMS1117-3.3",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::PwrIn, HoleType::None),
                mk_pad("2", PinType::PwrOut, HoleType::None),
                mk_pad("3", PinType::PwrIn, HoleType::None),
            ],
            &[("GND", &["1"]), ("VOUT", &["2"]), ("VIN", &["3"])],
        );
        u_reg.sch_group = Some("power".into());
        comps.insert("U_REG".into(), u_reg);

        // Zone 2 (MCU): MCU + Sensor + I2C pull-up resistor forming a 3-pin intra-zone SDA cluster
        let mut u_mcu = mk_comp(
            "U1",
            "QFN-32",
            "MCU",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::PwrIn, HoleType::None),
                mk_pad("2", PinType::PwrIn, HoleType::None),
                mk_pad("3", PinType::Bidir, HoleType::None),
                mk_pad("4", PinType::Bidir, HoleType::None),
                mk_pad("5", PinType::Out, HoleType::None),
            ],
            &[("VDD", &["1"]), ("GND", &["2"]), ("USB_DP", &["3"]), ("SDA", &["4"]), ("SPI_TX", &["5"])],
        );
        u_mcu.sch_group = Some("mcu".into());
        comps.insert("U1".into(), u_mcu);

        let mut u_sens = mk_comp(
            "U2",
            "SOIC-8",
            "IMU",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::PwrIn, HoleType::None),
                mk_pad("2", PinType::PwrIn, HoleType::None),
                mk_pad("3", PinType::Bidir, HoleType::None),
            ],
            &[("VDD", &["1"]), ("GND", &["2"]), ("SDA", &["3"])],
        );
        u_sens.sch_group = Some("mcu".into());
        comps.insert("U2".into(), u_sens);

        let mut r_sda = mk_comp(
            "R_SDA",
            "RES_0603",
            "4.7k",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::Passive, HoleType::None),
                mk_pad("2", PinType::Passive, HoleType::None),
            ],
            &[],
        );
        r_sda.sch_group = Some("mcu".into());
        comps.insert("R_SDA".into(), r_sda);

        // Zone 3 (Interfaces): Debug header + 48 filler passives across groups (> 48 parts total)
        let mut j_dbg = mk_comp(
            "J_DBG",
            "Header_1x4",
            "DBG",
            MountType::Tht,
            vec![
                mk_pad("1", PinType::PwrIn, HoleType::Pth),
                mk_pad("2", PinType::PwrIn, HoleType::Pth),
                mk_pad("3", PinType::In, HoleType::Pth),
            ],
            &[("3V3", &["1"]), ("GND", &["2"]), ("SPI_TX", &["3"])],
        );
        j_dbg.sch_group = Some("debug".into());
        comps.insert("J_DBG".into(), j_dbg);

        let mut gnd_pads: Vec<(String, String)> = vec![
            ("J_USB".into(), "2".into()),
            ("U_REG".into(), "1".into()),
            ("U1".into(), "2".into()),
            ("U2".into(), "2".into()),
            ("J_DBG".into(), "2".into()),
        ];
        let mut v33_pads: Vec<(String, String)> = vec![
            ("U_REG".into(), "2".into()),
            ("U1".into(), "1".into()),
            ("U2".into(), "1".into()),
            ("R_SDA".into(), "1".into()),
            ("J_DBG".into(), "1".into()),
        ];
        for i in 1..=50usize {
            let rd = format!("C{}", i);
            let mut c = mk_comp(
                &rd,
                "CAP_0603",
                "100nF",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            );
            c.sch_group = Some(match i % 3 {
                0 => "power".into(),
                1 => "mcu".into(),
                _ => "debug".into(),
            });
            comps.insert(rd.clone(), c);
            v33_pads.push((rd.clone(), "1".into()));
            gnd_pads.push((rd, "2".into()));
        }
        st.components = Arc::new(comps);

        add_net(&mut nets, "VBUS", &[("J_USB", "1"), ("U_REG", "3")]);
        add_net(&mut nets, "USB_DP", &[("J_USB", "3"), ("U1", "3")]);
        add_net(&mut nets, "SDA", &[("U1", "4"), ("U2", "3"), ("R_SDA", "2")]);
        add_net(&mut nets, "SPI_TX", &[("U1", "5"), ("J_DBG", "3")]);
        nets.insert(
            "3V3".into(),
            Net {
                name: "3V3".into(),
                pads: v33_pads.into_iter().map(|(r, p)| PadRef::new(r, p)).collect(),
                class: NetClass::default(),
                power_source: false,
            },
        );
        nets.insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: gnd_pads.into_iter().map(|(r, p)| PadRef::new(r, p)).collect(),
                class: NetClass::default(),
                power_source: false,
            },
        );
        st.nets = Arc::new(nets);

        let sheet = build_schematic(&st, None);
        assert_eq!(sheet.sheet_index, 1);
        assert_eq!(sheet.sheet_count, 1);
        assert_eq!(sheet.sub_sheets.len(), 3);

        // Root overview sheet includes Sheet 1/1 comment, wires, and junctions
        let root_sch = export_kicad_sch(&st).unwrap();
        assert_balanced_sexpr(&root_sch);
        assert!(root_sch.contains("    (comment 1 \"Sheet 1/1\")\n"));
        assert!(root_sch.contains("  (wire (pts "));
        assert!(root_sch.contains("  (junction (at "));

        // Paginated sheets export cleanly with sequential Sheet k/3 title block comments & page numbers
        let sheets = export_kicad_sch_sheets(&st).unwrap();
        assert_eq!(sheets.len(), 3);
        for (i, (name, sch)) in sheets.iter().enumerate() {
            let idx = i + 1;
            assert_eq!(name, &format!("sheet_{}", idx));
            assert_balanced_sexpr(sch);
            assert!(
                sch.contains(&format!("    (comment 1 \"Sheet {}/3\")\n", idx)),
                "sheet {} missing Sheet {}/3 title_block comment",
                idx,
                idx
            );
            assert!(
                sch.contains(&format!("    (path \"/\" (page \"{}\"))\n", idx)),
                "sheet {} missing page {} in sheet_instances",
                idx,
                idx
            );
            // Global labels must stay pure net names (never corrupted by [S2] cross-ref text)
            assert!(!sch.contains("(global_label \"USB_DP ["), "global_label must stay pure net name");
        }
    }

    #[test]
    fn test_r2_b2_degree1_power_source_and_named_net_preserved_in_kicad_sch() {
        let mut st = BoardState::new();
        let mut comps = BTreeMap::new();
        comps.insert(
            "D1".into(),
            mk_comp(
                "D1",
                "D_SOD-123",
                "SS14",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[("A", &["2"]), ("K", &["1"])],
            ),
        );
        comps.insert(
            "R1".into(),
            mk_comp(
                "R1",
                "RES_0603",
                "10k",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        let mut r2 = mk_comp(
            "R2",
            "RES_0603",
            "1k",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::Passive, HoleType::None),
                mk_pad("2", PinType::Passive, HoleType::None),
            ],
            &[],
        );
        r2.nc_pads.insert("2".into());
        comps.insert("R2".into(), r2);
        st.components = Arc::new(comps);

        let mut nets = BTreeMap::new();
        // Degree-1 power_source rail on D1.A (pad 2)
        nets.insert(
            "5V".into(),
            Net {
                name: "5V".into(),
                pads: vec![PadRef::new("D1", "2")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        nets.insert(
            "V_PROT".into(),
            Net {
                name: "V_PROT".into(),
                pads: vec![PadRef::new("D1", "1"), PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Degree-1 named signal net on R1.2
        nets.insert(
            "SIG_1PIN".into(),
            Net {
                name: "SIG_1PIN".into(),
                pads: vec![PadRef::new("R1", "2")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        st.nets = Arc::new(nets);

        let sheet = build_schematic(&st, None);
        let d1 = sheet.symbols.iter().find(|s| s.refdes == "D1").unwrap();
        let d1_a = d1.pins.iter().find(|p| p.pad_id == "2").unwrap();
        assert!(!d1_a.is_nc, "D1.A on degree-1 power_source 5V must NOT be NC");
        assert_eq!(d1_a.net.as_deref(), Some("5V"));
        assert!(
            !sheet.no_connects.iter().any(|nc| nc.pos == d1_a.tip_pos),
            "D1.A must NOT receive a bogus SchNoConnect marker"
        );
        assert!(
            sheet.power_ports.iter().any(|pp| pp.net == "5V"),
            "degree-1 power_source 5V must emit a power port"
        );
        assert!(
            sheet.labels.iter().any(|l| l.text == "SIG_1PIN"),
            "degree-1 named signal net SIG_1PIN must emit a net label stub"
        );
        // Explicit nc("2") on R2 still receives SchNoConnect
        let r2_sym = sheet.symbols.iter().find(|s| s.refdes == "R2").unwrap();
        let r2_p2 = r2_sym.pins.iter().find(|p| p.pad_id == "2").unwrap();
        assert!(sheet.no_connects.iter().any(|nc| nc.pos == r2_p2.tip_pos));

        // Verify .kicad_sch keeps "5V" power symbol and "SIG_1PIN" label with only R2.2 no_connect
        let sch = export_kicad_sch(&st).unwrap();
        assert_balanced_sexpr(&sch);
        assert!(sch.contains("(lib_id \"TraceraPower:5V\")"), "missing 5V power port in .kicad_sch:\n{}", sch);
        assert!(sch.contains("(global_label \"SIG_1PIN\""), "missing SIG_1PIN label in .kicad_sch:\n{}", sch);
        assert_eq!(sch.matches("  (no_connect ").count(), 1, "only explicit NC R2.2 should emit no_connect:\n{}", sch);
    }

    #[test]
    fn test_r3_b2_dollar_brace_collision_control_bytes_lcsc_mpn_and_erc_preservation() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);
        let mut r1 = mk_comp(
            "R1",
            "RES_0603",
            "10k\x01\x07",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::Passive, HoleType::None),
                mk_pad("2", PinType::Passive, HoleType::None),
            ],
            &[],
        );
        r1.lcsc = Some("C25804".into());
        r1.mpn = Some("RC0603FR-0710KL".into());
        comps.insert("R1".into(), r1);

        let r2 = mk_comp(
            "R2",
            "RES_0603",
            "10k",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::Passive, HoleType::None),
                mk_pad("2", PinType::Passive, HoleType::None),
            ],
            &[],
        );
        comps.insert("R2".into(), r2);

        // Two distinct nets whose naive `${` escaping would both become "A$ {B}" and short together!
        let mut nets = BTreeMap::new();
        nets.insert(
            "A${B}".into(),
            Net {
                name: "A${B}".into(),
                pads: vec![PadRef::new("R1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        nets.insert(
            "A$ {B}".into(),
            Net {
                name: "A$ {B}".into(),
                pads: vec![PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        st.nets = Arc::new(nets);

        let sch = export_kicad_sch(&st).unwrap();
        assert_balanced_sexpr(&sch);
        // 1. No raw `${` or ASCII control bytes (< 0x20 except \t, \n, \r)
        assert!(!sch.contains("${"), "raw ${{ must never appear in .kicad_sch");
        assert!(
            !sch.chars().any(|c| c < '\x20' && !matches!(c, '\t' | '\n' | '\r')),
            "ASCII control bytes must be sanitized in .kicad_sch"
        );
        // 2. Collision-free net labels: "A$ {B}" preserved verbatim, "A${B}" disambiguated to "A$ {B}_2"
        assert!(
            sch.contains("(global_label \"A$ {B}\""),
            "existing net 'A$ {{B}}' must remain verbatim:\n{}",
            sch
        );
        assert!(
            sch.contains("(global_label \"A$ {B}_2\""),
            "escaped net 'A${{B}}' must disambiguate to avoid shorting:\n{}",
            sch
        );
        // 3. Hidden LCSC & MPN properties exported
        assert!(sch.contains("(property \"LCSC\" \"C25804\""), "missing LCSC property:\n{}", sch);
        assert!(
            sch.contains("(property \"MPN\" \"RC0603FR-0710KL\""),
            "missing MPN property:\n{}",
            sch
        );
        // 4. Unconnected pins R1.2 & R2.2 (NOT in nc_pads) must NOT emit (no_connect ...)
        assert_eq!(
            sch.matches("  (no_connect ").count(),
            0,
            "genuinely unconnected pins must not emit no_connect:\n{}",
            sch
        );
    }

    #[test]
    fn test_r4_pwr_conflict_marker_exports_shorted_power_symbols() {
        let mut st = BoardState::new();
        let mut marker = mk_comp(
            "PWR_CONFLICT_1",
            "PWR_CONFLICT",
            "+12V <-> +3V3 <-> +5V",
            MountType::Mech,
            vec![
                Pad {
                    size: (0, 0),
                    ..mk_pad("1", PinType::PwrOut, HoleType::None)
                },
                Pad {
                    size: (0, 0),
                    ..mk_pad("2", PinType::PwrOut, HoleType::None)
                },
                Pad {
                    size: (0, 0),
                    ..mk_pad("3", PinType::PwrOut, HoleType::None)
                },
            ],
            &[("+12V", &["1"]), ("+3V3", &["2"]), ("+5V", &["3"])],
        );
        marker.dnp = true;
        Arc::make_mut(&mut st.components).insert("PWR_CONFLICT_1".into(), marker);
        Arc::make_mut(&mut st.nets).insert(
            "+12V".into(),
            Net {
                name: "+12V".into(),
                pads: vec![
                    PadRef::new("PWR_CONFLICT_1", "1"),
                    PadRef::new("PWR_CONFLICT_1", "2"),
                    PadRef::new("PWR_CONFLICT_1", "3"),
                ],
                class: NetClass::default(),
                power_source: false,
            },
        );

        let sch = export_kicad_sch(&st).unwrap();
        assert_balanced_sexpr(&sch);
        for rail in ["+12V", "+3V3", "+5V"] {
            assert!(
                sch.contains(&format!("(lib_id \"TraceraPower:{}\")", rail)),
                "missing shorted power symbol {} in exported .kicad_sch:\n{}",
                rail,
                sch
            );
        }
        assert_eq!(sch.matches("  (wire (pts ").count(), 2, "expected 2 wires linking 3 conflicting rails:\n{}", sch);
        assert_eq!(sch.matches("  (junction ").count(), 1, "expected 1 junction at middle rail:\n{}", sch);
    }
}

