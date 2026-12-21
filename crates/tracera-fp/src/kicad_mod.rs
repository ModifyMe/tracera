//! Zero-dependency KiCad 6/7/8 (and legacy KiCad 5) `.kicad_mod` S-expression footprint parser.
//!
//! Coordinate convention:
//! - KiCad footprints use **Y-down** local coordinates (`+X` right, `+Y` down) and define positive
//!   angles as **counter-clockwise (CCW) visually on screen** (e.g. `+30°` rotates `+X` toward
//!   `-Y_kicad` = upper-right / East-North-East).
//! - Tracera uses **Y-up** local coordinates (`+X` right, `+Y` up) and also defines positive
//!   angles as **counter-clockwise (CCW) visually on screen** (`+30°` rotates `+X` toward
//!   `+Y_tracera` = upper-right / East-North-East).
//! - Therefore converting KiCad -> Tracera flips Y (`y_nm = -mm_to_nm(y_mm)`) and preserves
//!   the CCW angle (`rot_mdeg = norm_mdeg((rot_deg * 1000.0).round() as i32)`), making
//!   `parse_kicad_mod` the exact geometric inverse of `tracera-export`'s KiCad 8 exporter.

use std::collections::{BTreeMap, BTreeSet};

use tracera_core::{
    deg_to_mdeg, mm_to_nm, Component, CoreError, DesignRules, HoleType, Layer, MountType, Pad,
    PadShape, PinType, Pt, RectNm, SilkPrimitive, MAX_SEXPR_BYTES, MAX_SEXPR_TOKENS,
};

use crate::parametric::{
    apply_adaptive_mask_clamping, auto_detect_fine_pitch, pad_local_bbox, CRTYD_MARGIN, SILK_W,
};

const MAX_SEXPR_DEPTH: usize = 64;

#[derive(Debug, Clone, PartialEq, Eq)]
enum Token {
    LParen,
    RParen,
    Atom(String),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum SExpr {
    Atom(String),
    List(Vec<SExpr>),
}

impl SExpr {
    pub(crate) fn as_atom(&self) -> Option<&str> {
        match self {
            SExpr::Atom(s) => Some(s.as_str()),
            SExpr::List(_) => None,
        }
    }

    pub(crate) fn as_list(&self) -> Option<&[SExpr]> {
        match self {
            SExpr::List(v) => Some(v.as_slice()),
            SExpr::Atom(_) => None,
        }
    }
}

#[inline]
fn push_token(tokens: &mut Vec<Token>, tok: Token) -> Result<(), CoreError> {
    if tokens.len() >= MAX_SEXPR_TOKENS {
        return Err(CoreError::fmt(format_args!(
            "kicad_mod: S-expression token count exceeds {} limit",
            MAX_SEXPR_TOKENS
        )));
    }
    tokens.push(tok);
    Ok(())
}

fn tokenize(src: &str) -> Result<Vec<Token>, CoreError> {
    if src.len() > MAX_SEXPR_BYTES {
        return Err(CoreError::fmt(format_args!(
            "kicad_mod: S-expression input size {} bytes exceeds {} byte limit",
            src.len(),
            MAX_SEXPR_BYTES
        )));
    }
    let mut tokens = Vec::new();
    let bytes = src.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;

    while i < len {
        let b = bytes[i];
        match b {
            b' ' | b'\t' | b'\r' | b'\n' => {
                i += 1;
            }
            b';' => {
                // Line comment until LF, CR, or EOF
                while i < len && bytes[i] != b'\n' && bytes[i] != b'\r' {
                    i += 1;
                }
            }
            b'(' => {
                push_token(&mut tokens, Token::LParen)?;
                i += 1;
            }
            b')' => {
                push_token(&mut tokens, Token::RParen)?;
                i += 1;
            }
            b'"' => {
                i += 1; // skip opening quote
                let mut s = String::new();
                let mut closed = false;
                while i < len {
                    let ch = src[i..].chars().next().unwrap();
                    i += ch.len_utf8();
                    if ch == '"' {
                        closed = true;
                        break;
                    } else if ch == '\\' {
                        if i >= len {
                            return Err(CoreError::new(
                                "kicad_mod: unterminated escape in quoted string",
                            ));
                        }
                        let esc = src[i..].chars().next().unwrap();
                        i += esc.len_utf8();
                        match esc {
                            '"' => s.push('"'),
                            '\\' => s.push('\\'),
                            'n' => s.push('\n'),
                            'r' => s.push('\r'),
                            't' => s.push('\t'),
                            other => s.push(other),
                        }
                    } else {
                        s.push(ch);
                    }
                }
                if !closed {
                    return Err(CoreError::from_str("kicad_mod: unterminated quoted string"));
                }
                push_token(&mut tokens, Token::Atom(s))?;
            }
            _ => {
                let start = i;
                while i < len {
                    let c = bytes[i];
                    if matches!(c, b' ' | b'\t' | b'\r' | b'\n' | b'(' | b')' | b'"' | b';') {
                        break;
                    }
                    i += 1;
                }
                push_token(&mut tokens, Token::Atom(src[start..i].to_string()))?;
            }
        }
    }
    Ok(tokens)
}

fn parse_expr(
    tokens: &mut std::iter::Peekable<std::vec::IntoIter<Token>>,
    depth: usize,
) -> Result<SExpr, CoreError> {
    if depth > MAX_SEXPR_DEPTH {
        return Err(CoreError::from_str("kicad_mod: S-expression nesting too deep"));
    }
    let tok = tokens
        .next()
        .ok_or_else(|| CoreError::from_str("kicad_mod: unexpected end of input"))?;
    match tok {
        Token::LParen => {
            let mut items = Vec::new();
            loop {
                match tokens.peek() {
                    None => return Err(CoreError::from_str("kicad_mod: unclosed '('")),
                    Some(Token::RParen) => {
                        tokens.next();
                        return Ok(SExpr::List(items));
                    }
                    Some(_) => {
                        items.push(parse_expr(tokens, depth + 1)?);
                    }
                }
            }
        }
        Token::RParen => Err(CoreError::from_str("kicad_mod: unexpected ')'")),
        Token::Atom(s) => Ok(SExpr::Atom(s)),
    }
}

pub(crate) fn parse_sexpr(src: &str) -> Result<SExpr, CoreError> {
    let tokens = tokenize(src)?;
    if tokens.is_empty() {
        return Err(CoreError::from_str("kicad_mod: empty input"));
    }
    let mut iter = tokens.into_iter().peekable();
    let expr = parse_expr(&mut iter, 0)?;
    if iter.peek().is_some() {
        return Err(CoreError::new(
            "kicad_mod: unexpected trailing tokens after root expression",
        ));
    }
    Ok(expr)
}

/// Parse zero or more top-level S-expressions (used by `.kicad_dru` custom rule files).
pub(crate) fn parse_sexprs(src: &str) -> Result<Vec<SExpr>, CoreError> {
    let tokens = tokenize(src)?;
    let mut iter = tokens.into_iter().peekable();
    let mut out = Vec::new();
    while iter.peek().is_some() {
        out.push(parse_expr(&mut iter, 0)?);
    }
    Ok(out)
}

pub(crate) fn parse_f64(expr: &SExpr, ctx: &str) -> Result<f64, CoreError> {
    let s = expr
        .as_atom()
        .ok_or_else(|| CoreError::fmt(format_args!("kicad_mod: expected number for {}", ctx)))?;
    let v = s
        .parse::<f64>()
        .map_err(|_| CoreError::fmt(format_args!("kicad_mod: invalid number '{}' for {}", s, ctx)))?;
    if !v.is_finite() {
        return Err(CoreError::fmt(format_args!(
            "kicad_mod: non-finite number for {}",
            ctx
        )));
    }
    Ok(v)
}

pub(crate) fn parse_mm(expr: &SExpr, ctx: &str) -> Result<i64, CoreError> {
    mm_to_nm(parse_f64(expr, ctx)?)
}

pub(crate) fn find_child<'a>(list: &'a [SExpr], tag: &str) -> Option<&'a [SExpr]> {
    list.iter()
        .filter_map(|e| e.as_list())
        .find(|sub| sub.first().and_then(|s| s.as_atom()) == Some(tag))
}

fn parse_kicad_pt(items: &[SExpr], ctx: &str) -> Result<Pt, CoreError> {
    if items.len() < 3 {
        return Err(CoreError::fmt(format_args!(
            "kicad_mod: expected 2 coordinates in ({})",
            ctx
        )));
    }
    let x = parse_mm(&items[1], ctx)?;
    let y = -parse_mm(&items[2], ctx)?; // KiCad Y-down -> Tracera Y-up
    Ok(Pt::new(x, y))
}

fn parse_stroke_width(items: &[SExpr], default_w: i64) -> Result<i64, CoreError> {
    // KiCad 7/8: (stroke (width 0.15) (type solid))
    if let Some(stroke) = find_child(items, "stroke") {
        if let Some(w_node) = find_child(stroke, "width") {
            if let Some(val) = w_node.get(1) {
                let w = parse_mm(val, "stroke.width")?;
                return Ok(if w > 0 { w } else { default_w });
            }
        }
    }
    // KiCad 5/6: (width 0.15)
    if let Some(w_node) = find_child(items, "width") {
        if let Some(val) = w_node.get(1) {
            let w = parse_mm(val, "width")?;
            return Ok(if w > 0 { w } else { default_w });
        }
    }
    Ok(default_w)
}

fn parse_fill_solid(items: &[SExpr]) -> bool {
    if let Some(fill) = find_child(items, "fill") {
        if let Some(v) = fill.get(1).and_then(|e| e.as_atom()) {
            return matches!(v, "solid" | "yes");
        }
    }
    false
}

fn isqrt_rounded_i128(n: i128) -> i64 {
    if n <= 0 {
        return 0;
    }
    let mut x = (n as f64).sqrt() as i128;
    while (x + 1) * (x + 1) <= n {
        x += 1;
    }
    while x * x > n {
        x -= 1;
    }
    // Round to nearest integer
    let lo_diff = n - x * x;
    let hi_diff = (x + 1) * (x + 1) - n;
    if hi_diff < lo_diff {
        (x + 1) as i64
    } else {
        x as i64
    }
}

fn union_opt(acc: &mut Option<RectNm>, r: RectNm) {
    *acc = Some(match *acc {
        None => r,
        Some(prev) => prev.union(&r),
    });
}

fn is_silk_layer(layer: &str) -> bool {
    matches!(layer, "F.SilkS" | "F.Silkscreen")
}

fn is_crtyd_layer(layer: &str) -> bool {
    matches!(layer, "F.CrtYd" | "F.Courtyard")
}

fn is_fab_layer(layer: &str) -> bool {
    layer == "F.Fab"
}

fn parse_pad(items: &[SExpr]) -> Result<(Pad, Option<i64>), CoreError> {
    // (pad <num> <smd|thru_hole|np_thru_hole|connect> <rect|roundrect|circle|oval> ...)
    if items.len() < 4 {
        return Err(CoreError::from_str("kicad_mod: malformed (pad ...) expression"));
    }
    let raw_id = items[1]
        .as_atom()
        .ok_or_else(|| CoreError::from_str("kicad_mod: pad id must be an atom/string"))?
        .to_string();
    let pad_type_s = items[2]
        .as_atom()
        .ok_or_else(|| CoreError::from_str("kicad_mod: pad type must be an atom"))?;
    let pad_shape_s = items[3]
        .as_atom()
        .ok_or_else(|| CoreError::from_str("kicad_mod: pad shape must be an atom"))?;

    let hole_type = match pad_type_s {
        "smd" | "connect" => HoleType::None,
        "thru_hole" => HoleType::Pth,
        "np_thru_hole" => HoleType::Npth,
        other => {
            return Err(CoreError::fmt(format_args!(
                "kicad_mod: unsupported pad type '{}'",
                other
            )))
        }
    };

    // (at x y [rot])
    let at_node = find_child(items, "at")
        .ok_or_else(|| CoreError::from_str("kicad_mod: pad missing (at x y [rot])"))?;
    let pos = parse_kicad_pt(at_node, "pad.at")?;
    let rot_mdeg = if let Some(rot_expr) = at_node.get(3) {
        let deg = parse_f64(rot_expr, "pad.at.rot")?;
        // Both KiCad and Tracera define positive angles as visual CCW on top view.
        deg_to_mdeg(deg)?
    } else {
        0
    };

    // (size w h)
    let size_node = find_child(items, "size")
        .ok_or_else(|| CoreError::from_str("kicad_mod: pad missing (size w h)"))?;
    if size_node.len() < 3 {
        return Err(CoreError::from_str("kicad_mod: pad (size w h) requires 2 values"));
    }
    let w_nm = parse_mm(&size_node[1], "pad.size.w")?.abs();
    let h_nm = parse_mm(&size_node[2], "pad.size.h")?.abs();

    // (roundrect_rratio r) — KiCad default is 0.25 if omitted
    let rratio = if let Some(rr_node) = find_child(items, "roundrect_rratio") {
        if let Some(v) = rr_node.get(1) {
            parse_f64(v, "pad.roundrect_rratio")?.clamp(0.0, 0.5)
        } else {
            0.25
        }
    } else {
        0.25
    };

    let shape = match pad_shape_s {
        "rect" => PadShape::Rect,
        "roundrect" => {
            let min_dim = w_nm.min(h_nm);
            let r = ((min_dim as f64) * rratio).round() as i64;
            PadShape::RoundedRect {
                radius_nm: r.clamp(0, min_dim / 2),
            }
        }
        "circle" => PadShape::Circle,
        "oval" => PadShape::Obround,
        _ => PadShape::Rect,
    };

    // (drill [oval] dx [dy] [(offset ...)])
    let mut drill_nm = 0_i64;
    let mut slot_nm: Option<(i64, i64)> = None;
    if let Some(drill_node) = find_child(items, "drill") {
        let mut idx = 1usize;
        let is_oval = drill_node.get(idx).and_then(|e| e.as_atom()) == Some("oval");
        if is_oval {
            idx += 1;
        }
        let mut nums = Vec::new();
        while idx < drill_node.len() {
            if drill_node[idx].as_atom().is_some() {
                nums.push(parse_mm(&drill_node[idx], "pad.drill")?.abs());
            }
            idx += 1;
        }
        if is_oval {
            if let Some(&dx) = nums.first() {
                let dy = nums.get(1).copied().unwrap_or(dx);
                drill_nm = dx.min(dy);
                if dx > 0 && dy > 0 && dx != dy {
                    slot_nm = Some((dx, dy));
                }
            }
        } else if let Some(&d) = nums.first() {
            drill_nm = d;
        }
    }

    // (layers ...)
    let has_paste = if hole_type != HoleType::None {
        false
    } else if let Some(layers_node) = find_child(items, "layers") {
        layers_node.iter().skip(1).any(|e| {
            e.as_atom()
                .is_some_and(|l| matches!(l, "F.Paste" | "B.Paste" | "*.Paste"))
        })
    } else {
        pad_type_s == "smd"
    };

    let paste_margin = find_child(items, "solder_paste_margin")
        .and_then(|v| v.get(1))
        .and_then(|e| parse_mm(e, "pad.solder_paste_margin").ok())
        .unwrap_or(0);
    let paste_ratio = find_child(items, "solder_paste_margin_ratio")
        .and_then(|v| v.get(1))
        .and_then(|e| parse_f64(e, "pad.solder_paste_margin_ratio").ok())
        .filter(|v| v.is_finite())
        .unwrap_or(0.0);
    let pw = w_nm + 2 * (paste_margin + (w_nm as f64 * paste_ratio).round() as i64);
    let ph = h_nm + 2 * (paste_margin + (h_nm as f64 * paste_ratio).round() as i64);
    let paste_apertures = if has_paste && w_nm > 0 && h_nm > 0 {
        if pw <= 0 || ph <= 0 {
            vec![RectNm::new(0, 0, 0, 0)]
        } else {
            vec![RectNm::from_center_size(Pt::new(0, 0), pw, ph)]
        }
    } else {
        Vec::new()
    };

    // (solder_mask_margin m)
    let explicit_mask = if let Some(sm_node) = find_child(items, "solder_mask_margin") {
        if let Some(v) = sm_node.get(1) {
            Some(parse_mm(v, "pad.solder_mask_margin")?)
        } else {
            None
        }
    } else {
        None
    };

    // (zone_connect n): 2 = solid (no thermal relief)
    let thermal_relief = if hole_type == HoleType::Npth {
        false
    } else if let Some(zc_node) = find_child(items, "zone_connect") {
        zc_node.get(1).and_then(|e| e.as_atom()) != Some("2")
    } else {
        true
    };

    let pin_type = if hole_type == HoleType::Npth {
        PinType::Nc
    } else {
        PinType::Passive
    };

    Ok((
        Pad {
            id: raw_id,
            pos,
            size: (w_nm, h_nm),
            rot_mdeg,
            shape,
            hole_type,
            drill_nm,
            slot_nm,
            mask_expansion_nm: explicit_mask,
            paste_apertures,
            pin_type,
            thermal_relief,
            fine_pitch: false,
        },
        explicit_mask,
    ))
}

/// Parse a KiCad 6/7/8 (or KiCad 5 `module`) `.kicad_mod` S-expression string into a Tracera [`Component`].
///
/// - Converts KiCad Y-down coordinates into Tracera Y-up (`y_nm = -(y_mm * 1e6)`) while preserving
///   visual CCW rotation.
/// - Extracts pads (`smd`, `thru_hole`, `np_thru_hole`, round & oval slot drills, rounded-rect
///   ratios, paste layers, and solder mask margins).
/// - Extracts `fp_line`, `fp_rect`, `fp_circle`, and `fp_poly` on `F.SilkS`/`F.Silkscreen` into
///   `comp.silk`, `F.CrtYd` into `comp.courtyard` (fallback: pad bbox + 0.25 mm), and `F.Fab`
///   into `comp.body`.
/// - Runs [`apply_adaptive_mask_clamping`] and flags `fine_pitch = true` on `< 0.8 mm` pitch SMD pads.
pub fn parse_kicad_mod(src: &str, rules: &DesignRules) -> Result<Component, CoreError> {
    let root = parse_sexpr(src)?;
    let items = root
        .as_list()
        .ok_or_else(|| CoreError::from_str("kicad_mod: root must be a parenthesized list"))?;
    let root_tag = items
        .first()
        .and_then(|e| e.as_atom())
        .ok_or_else(|| CoreError::from_str("kicad_mod: empty root list"))?;
    if !matches!(root_tag, "footprint" | "module") {
        return Err(CoreError::fmt(format_args!(
            "kicad_mod: expected '(footprint ...)' or '(module ...)', got '({} ...)'",
            root_tag
        )));
    }
    let footprint_name = items
        .get(1)
        .and_then(|e| e.as_atom())
        .ok_or_else(|| CoreError::from_str("kicad_mod: missing footprint name"))?
        .to_string();

    let mut attr_mount: Option<MountType> = None;
    let mut value = String::new();
    let mut pads: Vec<Pad> = Vec::new();
    let mut explicit_masks: Vec<Option<i64>> = Vec::new();
    let mut silk: Vec<SilkPrimitive> = Vec::new();
    let mut crtyd_bbox: Option<RectNm> = None;
    let mut fab_bbox: Option<RectNm> = None;

    for child in items.iter().skip(2) {
        let Some(sub) = child.as_list() else {
            continue;
        };
        let Some(tag) = sub.first().and_then(|e| e.as_atom()) else {
            continue;
        };
        match tag {
            "attr" => {
                for arg in sub.iter().skip(1) {
                    match arg.as_atom() {
                        Some("smd") => attr_mount = Some(MountType::Smd),
                        Some("through_hole") => attr_mount = Some(MountType::Tht),
                        _ => {}
                    }
                }
            }
            "property" => {
                // KiCad 8: (property "Value" "R_0603" ...)
                if sub.get(1).and_then(|e| e.as_atom()) == Some("Value") {
                    if let Some(v) = sub.get(2).and_then(|e| e.as_atom()) {
                        if !v.is_empty() && v != "VAL**" && v != "~" {
                            value = v.to_string();
                        }
                    }
                }
            }
            "fp_text" => {
                // KiCad 6/7: (fp_text value "R_0603" ...)
                if sub.get(1).and_then(|e| e.as_atom()) == Some("value") {
                    if let Some(v) = sub.get(2).and_then(|e| e.as_atom()) {
                        if !v.is_empty() && v != "VAL**" && v != "~" {
                            value = v.to_string();
                        }
                    }
                }
            }
            "pad" => {
                let (pad, emask) = parse_pad(sub)?;
                pads.push(pad);
                explicit_masks.push(emask);
            }
            "fp_line" => {
                let Some(layer) = find_child(sub, "layer")
                    .and_then(|l| l.get(1))
                    .and_then(|e| e.as_atom())
                else {
                    continue;
                };
                let Some(start_node) = find_child(sub, "start") else {
                    continue;
                };
                let Some(end_node) = find_child(sub, "end") else {
                    continue;
                };
                let a = parse_kicad_pt(start_node, "fp_line.start")?;
                let b = parse_kicad_pt(end_node, "fp_line.end")?;
                let bb = RectNm::new(a.x.min(b.x), a.y.min(b.y), a.x.max(b.x), a.y.max(b.y));
                if is_silk_layer(layer) {
                    let width_nm = parse_stroke_width(sub, SILK_W)?;
                    silk.push(SilkPrimitive::Line { a, b, width_nm });
                } else if is_crtyd_layer(layer) {
                    union_opt(&mut crtyd_bbox, bb);
                } else if is_fab_layer(layer) {
                    union_opt(&mut fab_bbox, bb);
                }
            }
            "fp_rect" => {
                let Some(layer) = find_child(sub, "layer")
                    .and_then(|l| l.get(1))
                    .and_then(|e| e.as_atom())
                else {
                    continue;
                };
                let Some(start_node) = find_child(sub, "start") else {
                    continue;
                };
                let Some(end_node) = find_child(sub, "end") else {
                    continue;
                };
                let a = parse_kicad_pt(start_node, "fp_rect.start")?;
                let b = parse_kicad_pt(end_node, "fp_rect.end")?;
                let r = RectNm::new(a.x.min(b.x), a.y.min(b.y), a.x.max(b.x), a.y.max(b.y));
                if is_silk_layer(layer) {
                    let width_nm = parse_stroke_width(sub, SILK_W)?;
                    let p0 = Pt::new(r.min_x, r.min_y);
                    let p1 = Pt::new(r.max_x, r.min_y);
                    let p2 = Pt::new(r.max_x, r.max_y);
                    let p3 = Pt::new(r.min_x, r.max_y);
                    silk.push(SilkPrimitive::Line { a: p0, b: p1, width_nm });
                    silk.push(SilkPrimitive::Line { a: p1, b: p2, width_nm });
                    silk.push(SilkPrimitive::Line { a: p2, b: p3, width_nm });
                    silk.push(SilkPrimitive::Line { a: p3, b: p0, width_nm });
                } else if is_crtyd_layer(layer) {
                    union_opt(&mut crtyd_bbox, r);
                } else if is_fab_layer(layer) {
                    union_opt(&mut fab_bbox, r);
                }
            }
            "fp_circle" => {
                let Some(layer) = find_child(sub, "layer")
                    .and_then(|l| l.get(1))
                    .and_then(|e| e.as_atom())
                else {
                    continue;
                };
                let Some(center_node) = find_child(sub, "center") else {
                    continue;
                };
                let Some(end_node) = find_child(sub, "end") else {
                    continue;
                };
                let center = parse_kicad_pt(center_node, "fp_circle.center")?;
                let end = parse_kicad_pt(end_node, "fp_circle.end")?;
                let dx = (end.x - center.x) as i128;
                let dy = (end.y - center.y) as i128;
                let radius_nm = isqrt_rounded_i128(dx * dx + dy * dy);
                let bb = RectNm::new(
                    center.x - radius_nm,
                    center.y - radius_nm,
                    center.x + radius_nm,
                    center.y + radius_nm,
                );
                if is_silk_layer(layer) {
                    let width_nm = parse_stroke_width(sub, SILK_W)?;
                    let filled = parse_fill_solid(sub);
                    silk.push(SilkPrimitive::Circle {
                        center,
                        radius_nm,
                        width_nm,
                        filled,
                    });
                } else if is_crtyd_layer(layer) {
                    union_opt(&mut crtyd_bbox, bb);
                } else if is_fab_layer(layer) {
                    union_opt(&mut fab_bbox, bb);
                }
            }
            "fp_poly" => {
                let Some(layer) = find_child(sub, "layer")
                    .and_then(|l| l.get(1))
                    .and_then(|e| e.as_atom())
                else {
                    continue;
                };
                let Some(pts_node) = find_child(sub, "pts") else {
                    continue;
                };
                let mut pts = Vec::new();
                for pe in pts_node.iter().skip(1) {
                    if let Some(xy) = pe.as_list() {
                        if xy.first().and_then(|e| e.as_atom()) == Some("xy") {
                            pts.push(parse_kicad_pt(xy, "fp_poly.xy")?);
                        }
                    }
                }
                if pts.len() >= 2 {
                    let mut bb = RectNm::new(pts[0].x, pts[0].y, pts[0].x, pts[0].y);
                    for &p in &pts[1..] {
                        bb = bb.union(&RectNm::new(p.x, p.y, p.x, p.y));
                    }
                    if is_silk_layer(layer) {
                        let width_nm = parse_stroke_width(sub, SILK_W)?;
                        for k in 0..pts.len() {
                            let a = pts[k];
                            let b = pts[(k + 1) % pts.len()];
                            silk.push(SilkPrimitive::Line { a, b, width_nm });
                        }
                    } else if is_crtyd_layer(layer) {
                        union_opt(&mut crtyd_bbox, bb);
                    } else if is_fab_layer(layer) {
                        union_opt(&mut fab_bbox, bb);
                    }
                }
            }
            _ => {}
        }
    }

    // Disambiguate empty & duplicate pad IDs deterministically while preserving alias resolution
    let mut nc_pads: BTreeSet<String> = BTreeSet::new();
    let mut pin_aliases: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut id_counts: Vec<(String, usize)> = Vec::new();
    let mut np_counter = 0usize;
    let mut mp_counter = 0usize;
    for p in &mut pads {
        if p.id.is_empty() {
            if p.hole_type == HoleType::Npth {
                np_counter += 1;
                p.id = format!("NP{}", np_counter);
                nc_pads.insert(p.id.clone());
            } else {
                mp_counter += 1;
                p.id = format!("MP{}", mp_counter);
            }
        } else {
            let orig = p.id.clone();
            let count = if let Some((_, c)) = id_counts.iter_mut().find(|(k, _)| *k == orig) {
                *c += 1;
                *c
            } else {
                id_counts.push((orig.clone(), 1));
                1
            };
            if count == 1 {
                if p.hole_type == HoleType::Npth {
                    nc_pads.insert(p.id.clone());
                }
            } else {
                let unique = format!("{}_{}", orig, count);
                p.id = unique.clone();
                if p.hole_type == HoleType::Npth {
                    nc_pads.insert(unique.clone());
                }
                let entry = pin_aliases
                    .entry(orig.clone())
                    .or_insert_with(|| vec![orig]);
                entry.push(unique);
            }
        }
    }

    auto_detect_fine_pitch(&mut pads);
    apply_adaptive_mask_clamping(&mut pads, rules);
    // Preserve explicit tighter (or isolated) solder_mask_margin overrides without widening clamped dams
    for (p, &emask) in pads.iter_mut().zip(explicit_masks.iter()) {
        if let Some(em) = emask {
            p.mask_expansion_nm = Some(match p.mask_expansion_nm {
                Some(clamped) => em.min(clamped),
                None => em,
            });
        }
    }

    let mount_type = attr_mount.unwrap_or_else(|| {
        if pads.iter().any(|p| p.hole_type == HoleType::Pth) {
            MountType::Tht
        } else if pads
            .iter()
            .any(|p| p.hole_type == HoleType::None && p.has_copper())
        {
            MountType::Smd
        } else {
            MountType::Mech
        }
    });

    let mut pad_bbox: Option<RectNm> = None;
    for p in &pads {
        union_opt(&mut pad_bbox, pad_local_bbox(p));
    }
    let body = fab_bbox
        .or(pad_bbox)
        .unwrap_or_else(|| RectNm::new(0, 0, 0, 0));
    let courtyard = crtyd_bbox.unwrap_or_else(|| {
        pad_bbox
            .unwrap_or(body)
            .expand(CRTYD_MARGIN)
    });

    Ok(Component {
        refdes: String::new(),
        footprint_name,
        value,
        lcsc: None,
        mpn: None,
        voltage_rating_mv: None,
        power_rating_mw: None,
        sch_group: None,
        mount_type,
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
        courtyard,
        body,
        pads,
        pin_aliases,
        nc_pads,
        silk,
        courtyard_extra: Vec::new(),
        thermal_vias: Vec::new(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parametric::tests::{min_mask_dam_nm, min_silk_to_mask_nm};

    #[test]
    fn test_parse_kicad8_realistic_footprint_y_flip_slot_and_clamping() {
        // Realistic KiCad 8 .kicad_mod with:
        // - Quoted name, comments, attr smd, Value property
        // - Fine-pitch 0.50 mm SMD roundrect pads (Y = -2.0 in KiCad -> +2.0 mm in Tracera)
        // - Rotated SMD pad at +30 deg CCW to verify visual CCW orientation in Tracera Y-up
        // - Plated oval THT slot (drill oval 0.6 1.8) + NPTH alignment peg
        // - F.SilkS line, rect, and filled Pin-1 circle
        // - F.CrtYd rect and F.Fab rect
        let src = r#"
; KiCad 8 test footprint with comments and escaped quotes
(footprint "Custom_Connector_8P"
  (version 20240108)
  (generator "pcbnew")
  (layer "F.Cu")
  (attr smd)
  (property "Reference" "J**" (at 0 -4 0) (layer "F.SilkS"))
  (property "Value" "CONN_TEST" (at 0 4 0) (layer "F.Fab"))
  (fp_rect (start -3.5 -3.0) (end 3.5 3.0) (stroke (width 0.1) (type solid)) (fill none) (layer "F.Fab"))
  (fp_rect (start -4.5 -3.5) (end 4.5 3.5) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))
  (fp_line (start -1.0 -2.9) (end 1.0 -2.9) (stroke (width 0.15) (type solid)) (layer "F.SilkS"))
  (fp_circle (center -1.2 -2.9) (end -1.05 -2.9) (stroke (width 0.15) (type solid)) (fill solid) (layer "F.Silkscreen"))
  (pad "1" smd roundrect (at -0.25 -2.0 0) (size 0.28 1.0) (layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.25))
  (pad "2" smd roundrect (at 0.25 -2.0 0) (size 0.28 1.0) (layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.25))
  (pad "3" smd rect (at 0.0 2.0 30) (size 2.0 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "SH1" thru_hole oval (at -3.5 1.0 90) (size 1.2 2.4) (drill oval 0.6 1.8) (layers "*.Cu" "*.Mask"))
  (pad "" np_thru_hole circle (at 3.5 1.0) (size 0.8 0.8) (drill 0.8) (layers "*.Cu" "*.Mask"))
)
"#;
        let rules = DesignRules::jlcpcb_2l();
        let comp = parse_kicad_mod(src, &rules).unwrap();

        assert_eq!(comp.footprint_name, "Custom_Connector_8P");
        assert_eq!(comp.value, "CONN_TEST");
        assert_eq!(comp.mount_type, MountType::Smd);
        assert_eq!(comp.pads.len(), 5);

        // Verify Y-axis flip: KiCad y = -2.0 mm -> Tracera y = +2_000_000 nm
        let p1 = comp.pads.iter().find(|p| p.id == "1").unwrap();
        let p2 = comp.pads.iter().find(|p| p.id == "2").unwrap();
        assert_eq!(p1.pos, Pt::new(-250_000, 2_000_000));
        assert_eq!(p2.pos, Pt::new(250_000, 2_000_000));
        assert_eq!(p1.shape, PadShape::RoundedRect { radius_nm: 70_000 });
        assert!(p1.fine_pitch && p2.fine_pitch);
        assert!(!p1.paste_apertures.is_empty());

        // Adaptive fine-pitch solder mask clamping: 0.50 mm pitch - 0.28 mm pad = 0.22 mm gap -> dam >= 0.125 mm
        let p1_exp = p1.mask_expansion_nm.expect("fine-pitch pad must clamp mask");
        assert_eq!(p1_exp, 47_500);
        assert!(min_mask_dam_nm(&comp, &rules) >= 120_000);

        // Verify pad 3 Y-flip (+2.0 KiCad -> -2.0 Tracera) and +30 deg CCW visual orientation:
        // In KiCad Y-down, +30 deg tilts +X end toward East-North-East (up-right).
        // In Tracera Y-up, pad_world_oriented().axis_x must point up-right (x > 0, y > 0)!
        let p3 = comp.pads.iter().find(|p| p.id == "3").unwrap();
        assert_eq!(p3.pos, Pt::new(0, -2_000_000));
        assert_eq!(p3.rot_mdeg, 30_000);
        let ori3 = comp.pad_world_oriented(p3);
        assert!(ori3.axis_x.x > 0 && ori3.axis_x.y > 0);
        assert!(!p3.fine_pitch);

        // Verify oval THT slot (SH1)
        let sh1 = comp.pads.iter().find(|p| p.id == "SH1").unwrap();
        assert_eq!(sh1.pos, Pt::new(-3_500_000, -1_000_000));
        assert_eq!(sh1.rot_mdeg, 90_000);
        assert_eq!(sh1.hole_type, HoleType::Pth);
        assert_eq!(sh1.shape, PadShape::Obround);
        assert_eq!(sh1.drill_nm, 600_000);
        assert_eq!(sh1.slot_nm, Some((600_000, 1_800_000)));
        assert!(sh1.paste_apertures.is_empty());

        // Verify empty-id NPTH peg became NP1 and is marked NC
        let np1 = comp.pads.iter().find(|p| p.id == "NP1").unwrap();
        assert_eq!(np1.pos, Pt::new(3_500_000, -1_000_000));
        assert_eq!(np1.hole_type, HoleType::Npth);
        assert!(comp.nc_pads.contains("NP1"));

        // Verify F.Fab -> body and F.CrtYd -> courtyard (Y-flipped cleanly)
        assert_eq!(
            comp.body,
            RectNm::new(-3_500_000, -3_000_000, 3_500_000, 3_000_000)
        );
        assert_eq!(
            comp.courtyard,
            RectNm::new(-4_500_000, -3_500_000, 4_500_000, 3_500_000)
        );

        // Verify F.SilkS & F.Silkscreen extracted with Y-flip (y = -2.9 KiCad -> +2.9 Tracera)
        assert_eq!(comp.silk.len(), 2);
        assert_eq!(
            comp.silk[0],
            SilkPrimitive::Line {
                a: Pt::new(-1_000_000, 2_900_000),
                b: Pt::new(1_000_000, 2_900_000),
                width_nm: 150_000,
            }
        );
        assert_eq!(
            comp.silk[1],
            SilkPrimitive::Circle {
                center: Pt::new(-1_200_000, 2_900_000),
                radius_nm: 150_000,
                width_nm: 150_000,
                filled: true,
            }
        );
        // Silk clearance >= 0.150 mm (2.900 - 0.075 - (2.000 + 0.500 + 0.0475) = 0.2775 mm)
        assert!(min_silk_to_mask_nm(&comp, &rules) >= 150_000);
    }

    #[test]
    fn test_parse_legacy_module_fallback_courtyard_and_errors() {
        let rules = DesignRules::jlcpcb_2l();
        // Legacy KiCad 5 (module ...) without F.CrtYd -> falls back to pad bbox + 0.25 mm
        let src = r#"
(module R_Legacy (layer F.Cu)
  (attr through_hole)
  (fp_text value "10k" (at 0 2))
  (pad 1 thru_hole rect (at -2.54 0) (size 1.6 1.6) (drill 0.8) (layers *.Cu *.Mask))
  (pad 2 thru_hole circle (at 2.54 0) (size 1.6 1.6) (drill 0.8) (layers *.Cu *.Mask))
  (fp_rect (start -1.0 -1.0) (end 1.0 1.0) (layer F.SilkS) (width 0.15))
)
"#;
        let c = parse_kicad_mod(src, &rules).unwrap();
        assert_eq!(c.footprint_name, "R_Legacy");
        assert_eq!(c.value, "10k");
        assert_eq!(c.mount_type, MountType::Tht);
        // Fallback courtyard = pad bbox [-3.34..+3.34, -0.80..+0.80] + 0.25 mm
        assert_eq!(
            c.courtyard,
            RectNm::new(-3_590_000, -1_050_000, 3_590_000, 1_050_000)
        );
        // fp_rect on F.SilkS expands to 4 silk lines
        assert_eq!(c.silk.len(), 4);
        assert!(min_silk_to_mask_nm(&c, &rules) >= 150_000);

        // Error handling on malformed inputs
        assert!(parse_kicad_mod("", &rules).is_err());
        assert!(parse_kicad_mod("(kicad_pcb (version 20240108))", &rules).is_err());
        assert!(parse_kicad_mod("(footprint \"unterminated", &rules).is_err());
        assert!(parse_kicad_mod("(footprint \"extra\" ))", &rules).is_err());
    }

    #[test]
    fn test_parse_escapes_duplicate_pads_and_mask_margins() {
        let rules = DesignRules::jlcpcb_2l();
        let src = r#"
(footprint "EdgeCases"
  (attr smd)
  (property "Value" "R \"10k\"" (at 0 0))
  ; Two pads sharing pad number "2" (e.g. DPAK/switch common pads) + explicit solder_mask_margin
  (pad "1" smd rect (at -0.25 0) (size 0.28 0.8) (layers "F.Cu" "F.Paste" "F.Mask") (solder_mask_margin 0.02))
  (pad "2" smd rect (at 0.25 0) (size 0.28 0.8) (layers "F.Cu" "F.Paste" "F.Mask") (solder_mask_margin 0.08))
  (pad "2" smd circle (at 3.0 0) (size 1.0 1.0) (layers "F.Cu" "F.Mask") (solder_mask_margin 0.5))
)
"#;
        let c = parse_kicad_mod(src, &rules).unwrap();
        assert_eq!(c.value, "R \"10k\"");
        // Duplicate pad "2" disambiguated to "2" and "2_2", alias "2" resolves both!
        assert_eq!(c.resolve_pad_indices("2"), vec![1, 2]);
        // Pad 1 had explicit tighter margin 0.02 mm (< clamped 0.0475 mm) -> preserved
        assert_eq!(c.pads[0].mask_expansion_nm, Some(20_000));
        // Pad 2 had explicit 0.08 mm (> clamped 0.0475 mm) -> clamped down for mask dam safety
        assert_eq!(c.pads[1].mask_expansion_nm, Some(47_500));
        // Pad 2_2 is far away (2.75 mm), no paste layer, explicit 0.5 mm fiducial-like margin -> preserved
        assert_eq!(c.pads[2].mask_expansion_nm, Some(500_000));
        assert!(c.pads[2].paste_apertures.is_empty());
        assert!(min_mask_dam_nm(&c, &rules) >= 120_000);
    }

    #[test]
    fn test_parse_sexpr_enforces_byte_and_token_caps() {
        let oversized = " ".repeat(MAX_SEXPR_BYTES + 1);
        let err = parse_sexpr(&oversized).unwrap_err();
        assert!(
            err.msg.contains("byte limit"),
            "expected byte limit error, got: {}",
            err.msg
        );

        let mut many_tokens = String::with_capacity(MAX_SEXPR_TOKENS * 2 + 8);
        many_tokens.push('(');
        for _ in 0..MAX_SEXPR_TOKENS {
            many_tokens.push_str("a ");
        }
        many_tokens.push(')');
        let err = parse_sexpr(&many_tokens).unwrap_err();
        assert!(
            err.msg.contains("token count"),
            "expected token count error, got: {}",
            err.msg
        );
    }

    #[test]
    fn test_semicolon_comment_terminates_on_cr() {
        let rules = DesignRules::jlcpcb_2l();
        let fp_src = "; header \"unterminated\r(footprint \"CRMod\"\r  (attr smd)\r  (pad \"1\" smd rect (at 0 0) (size 1 1) (layers \"F.Cu\" \"F.Mask\"))\r)";
        let comp = parse_kicad_mod(fp_src, &rules).unwrap();
        assert_eq!(comp.footprint_name, "CRMod");
        assert_eq!(comp.pads.len(), 1);

        let exprs = parse_sexprs(
            "; comment with (parens\r(version 1)\r(rule \"r1\" (constraint clearance (min 0.3mm)))",
        )
        .unwrap();
        assert_eq!(exprs.len(), 2);
    }
}
