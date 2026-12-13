//! Gerber RS-274X + Gerber X2 (%TF.FileFunction / %TA.AperFunction) exporter (§6).
//! - Exact nanometer FSLAX46Y46 format (1 unit = 1 nm, pure integer output!).
//! - %AM aperture macros for rotated rects, rounded rects, and obrounds.
//! - Descending-area %LPD / %LPC pour ordering BEFORE pads/tracks/vias/spokes.

use std::collections::BTreeMap;
use std::fmt::Write;

use tracera_core::{
    expand_panel, fmt_nm_mm, local_to_board, norm_mdeg, polygon_area_2x, polygon_bbox, rotate_pt,
    BoardState, Component, CoreError, HoleType, Layer, MountType, Pad, PadShape, PourShape, Pt,
    SilkLabel, SilkPrimitive,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum AperFunc {
    Conductor,
    ViaPad,
    ComponentPad,
    SmdPad,
    FiducialPad,
    Profile,
}

impl AperFunc {
    fn as_gerber_x2(self) -> &'static str {
        match self {
            Self::Conductor => "Conductor",
            Self::ViaPad => "ViaPad",
            Self::ComponentPad => "ComponentPad",
            Self::SmdPad => "SMDPad,CuDef",
            Self::FiducialPad => "FiducialPad,Local",
            Self::Profile => "Profile",
        }
    }
}

fn pad_aper_func(comp: &Component, pad: &Pad) -> AperFunc {
    if comp.footprint_name.to_ascii_lowercase().contains("fiducial")
        || (comp.mount_type == MountType::Mech && pad.hole_type == HoleType::None && pad.has_copper())
    {
        AperFunc::FiducialPad
    } else if pad.hole_type == HoleType::Pth {
        AperFunc::ComponentPad
    } else {
        AperFunc::SmdPad
    }
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
enum ApertureKey {
    Circle { dia_nm: i64 },
    Rect { w_nm: i64, h_nm: i64 },
    Obround { w_nm: i64, h_nm: i64 },
    RotRect { w_nm: i64, h_nm: i64, rot_mdeg: i32 },
    RotObround { w_nm: i64, h_nm: i64, rot_mdeg: i32 },
    RoundRect { w_nm: i64, h_nm: i64, r_nm: i64, rot_mdeg: i32 },
}

struct ApertureTable {
    map: BTreeMap<(Option<AperFunc>, ApertureKey), u32>,
    next_d: u32,
}

impl ApertureTable {
    fn new() -> Self {
        Self {
            map: BTreeMap::new(),
            next_d: 10,
        }
    }

    fn intern(&mut self, func: Option<AperFunc>, key: ApertureKey) -> u32 {
        let full = (func, key);
        if let Some(&d) = self.map.get(&full) {
            return d;
        }
        let d = self.next_d;
        self.next_d += 1;
        self.map.insert(full, d);
        d
    }

    fn emit_definitions(&self, out: &mut String) {
        // Emit D-codes sorted by D-code number (deterministic!)
        let mut ordered: Vec<(u32, Option<AperFunc>, &ApertureKey)> = self
            .map
            .iter()
            .map(|((f, k), &d)| (d, *f, k))
            .collect();
        ordered.sort_by_key(|(d, _, _)| *d);

        // Pass 1: Emit per-aperture literal %AM macros (zero $ variables, zero unary minus,
        // zero 5-param Prim 1 rotation, Prim 20 rot=0 on pre-rotated endpoints).
        for &(d, _, k) in &ordered {
            match *k {
                ApertureKey::RotRect {
                    w_nm,
                    h_nm,
                    rot_mdeg,
                } => {
                    let deg = fmt_mdeg_deg(rot_mdeg);
                    let _ = writeln!(out, "%AMTRT{}*", d);
                    let _ = writeln!(
                        out,
                        "21,1,{},{},0,0,{}*%",
                        fmt_nm_mm(w_nm, 6),
                        fmt_nm_mm(h_nm, 6),
                        deg
                    );
                }
                ApertureKey::RotObround {
                    w_nm,
                    h_nm,
                    rot_mdeg,
                } => {
                    let (dia, lx, ly) = if w_nm > h_nm {
                        (h_nm, (w_nm - h_nm) as f64 * 0.5, 0.0)
                    } else {
                        (w_nm, 0.0, (h_nm - w_nm) as f64 * 0.5)
                    };
                    let rad = (rot_mdeg as f64) * (core::f64::consts::PI / 180_000.0);
                    let (sin_a, cos_a) = rad.sin_cos();
                    let ex = (lx * cos_a - ly * sin_a).round() as i64;
                    let ey = (lx * sin_a + ly * cos_a).round() as i64;
                    let dia_s = fmt_nm_mm(dia, 6);
                    let x0 = fmt_nm_mm(-ex, 6);
                    let y0 = fmt_nm_mm(-ey, 6);
                    let x1 = fmt_nm_mm(ex, 6);
                    let y1 = fmt_nm_mm(ey, 6);
                    let _ = writeln!(out, "%AMTOB{}*", d);
                    let _ = writeln!(out, "20,1,{},{},{},{},{},0*", dia_s, x0, y0, x1, y1);
                    let _ = writeln!(out, "1,1,{},{},{}*", dia_s, x0, y0);
                    let _ = writeln!(out, "1,1,{},{},{}*%", dia_s, x1, y1);
                }
                ApertureKey::RoundRect {
                    w_nm,
                    h_nm,
                    r_nm,
                    rot_mdeg,
                } => {
                    let iw = w_nm - 2 * r_nm;
                    let ih = h_nm - 2 * r_nm;
                    let dia_s = fmt_nm_mm(2 * r_nm, 6);
                    let deg = fmt_mdeg_deg(rot_mdeg);
                    let (sin_a, cos_a) = if rot_mdeg == 0 {
                        (0.0_f64, 1.0_f64)
                    } else {
                        let rad = (rot_mdeg as f64) * (core::f64::consts::PI / 180_000.0);
                        rad.sin_cos()
                    };
                    let hx = (iw as f64) * 0.5;
                    let hy = (ih as f64) * 0.5;
                    let rot_corner = |sx: f64, sy: f64| -> (String, String) {
                        let cx = (sx * hx * cos_a - sy * hy * sin_a).round() as i64;
                        let cy = (sx * hx * sin_a + sy * hy * cos_a).round() as i64;
                        (fmt_nm_mm(cx, 6), fmt_nm_mm(cy, 6))
                    };
                    let (c0x, c0y) = rot_corner(1.0, 1.0);
                    let (c1x, c1y) = rot_corner(-1.0, 1.0);
                    let (c2x, c2y) = rot_corner(1.0, -1.0);
                    let (c3x, c3y) = rot_corner(-1.0, -1.0);
                    let _ = writeln!(out, "%AMTRR{}*", d);
                    let _ = writeln!(
                        out,
                        "21,1,{},{},0,0,{}*",
                        fmt_nm_mm(iw, 6),
                        fmt_nm_mm(h_nm, 6),
                        deg
                    );
                    let _ = writeln!(
                        out,
                        "21,1,{},{},0,0,{}*",
                        fmt_nm_mm(w_nm, 6),
                        fmt_nm_mm(ih, 6),
                        deg
                    );
                    let _ = writeln!(out, "1,1,{},{},{}*", dia_s, c0x, c0y);
                    let _ = writeln!(out, "1,1,{},{},{}*", dia_s, c1x, c1y);
                    let _ = writeln!(out, "1,1,{},{},{}*", dia_s, c2x, c2y);
                    let _ = writeln!(out, "1,1,{},{},{}*%", dia_s, c3x, c3y);
                }
                _ => {}
            }
        }

        // Pass 2: Emit %TA.AperFunction attributes + %ADD aperture definitions
        let mut active_func: Option<AperFunc> = None;
        for (d, func, k) in ordered {
            if func != active_func {
                match func {
                    Some(f) => {
                        let _ = writeln!(out, "%TA.AperFunction,{}*%", f.as_gerber_x2());
                    }
                    None => {
                        let _ = writeln!(out, "%TD.AperFunction*%");
                    }
                }
                active_func = func;
            }
            match *k {
                ApertureKey::Circle { dia_nm } => {
                    let _ = writeln!(out, "%ADD{}C,{}*%", d, fmt_nm_mm(dia_nm, 4));
                }
                ApertureKey::Rect { w_nm, h_nm } => {
                    let _ = writeln!(
                        out,
                        "%ADD{}R,{}X{}*%",
                        d,
                        fmt_nm_mm(w_nm, 4),
                        fmt_nm_mm(h_nm, 4)
                    );
                }
                ApertureKey::Obround { w_nm, h_nm } => {
                    let _ = writeln!(
                        out,
                        "%ADD{}O,{}X{}*%",
                        d,
                        fmt_nm_mm(w_nm, 4),
                        fmt_nm_mm(h_nm, 4)
                    );
                }
                ApertureKey::RotRect { .. } => {
                    let _ = writeln!(out, "%ADD{}TRT{}*%", d, d);
                }
                ApertureKey::RotObround { .. } => {
                    let _ = writeln!(out, "%ADD{}TOB{}*%", d, d);
                }
                ApertureKey::RoundRect { .. } => {
                    let _ = writeln!(out, "%ADD{}TRR{}*%", d, d);
                }
            }
        }
        if active_func.is_some() {
            let _ = writeln!(out, "%TD.AperFunction*%");
        }
    }
}

fn fmt_mdeg_deg(mdeg: i32) -> String {
    let m = norm_mdeg(mdeg);
    let whole = m / 1000;
    let frac = m % 1000;
    if frac == 0 {
        format!("{}", whole)
    } else {
        format!("{}.{:03}", whole, frac)
    }
}

fn sanitize_gerber_comment(s: &str) -> String {
    s.chars()
        .filter(|&c| c.is_ascii() && c != '%' && c != '*' && c != '\n' && c != '\r')
        .collect()
}

fn write_header(out: &mut String, file_function: &str, file_polarity: Option<&str>, comment: &str) {
    let _ = writeln!(out, "G04 {}*", sanitize_gerber_comment(comment));
    let _ = writeln!(out, "%TF.GenerationSoftware,Tracera,tracera,0.1.0*%");
    let _ = writeln!(out, "%TF.FileFunction,{}*%", file_function);
    if let Some(pol) = file_polarity {
        let _ = writeln!(out, "%TF.FilePolarity,{}*%", pol);
    }
    let _ = writeln!(out, "%FSLAX46Y46*%");
    let _ = writeln!(out, "%MOMM*%");
    let _ = writeln!(out, "%LPD*%");
    let _ = writeln!(out, "G01*");
}

/// Format exact nanometer coordinate for %FSLAX46Y46*% (1 unit = 10^-6 mm = 1 nm!).
#[inline]
fn fmt_xy(p: Pt) -> String {
    format!("X{}Y{}", p.x, p.y)
}

fn emit_region(out: &mut String, poly: &[Pt]) {
    if poly.len() < 3 {
        return;
    }
    let _ = writeln!(out, "G36*");
    let _ = writeln!(out, "{}D02*", fmt_xy(poly[0]));
    for &p in &poly[1..] {
        let _ = writeln!(out, "{}D01*", fmt_xy(p));
    }
    let _ = writeln!(out, "{}D01*", fmt_xy(poly[0]));
    let _ = writeln!(out, "G37*");
}

fn rect_key(w: i64, h: i64, m: i32) -> ApertureKey {
    match m {
        0 => ApertureKey::Rect { w_nm: w, h_nm: h },
        90_000 => ApertureKey::Rect { w_nm: h, h_nm: w },
        _ => ApertureKey::RotRect {
            w_nm: w,
            h_nm: h,
            rot_mdeg: m,
        },
    }
}

fn obround_key(w: i64, h: i64, m: i32) -> ApertureKey {
    if w == h {
        return ApertureKey::Circle { dia_nm: w };
    }
    match m {
        0 => ApertureKey::Obround { w_nm: w, h_nm: h },
        90_000 => ApertureKey::Obround { w_nm: h, h_nm: w },
        _ => ApertureKey::RotObround {
            w_nm: w,
            h_nm: h,
            rot_mdeg: m,
        },
    }
}

fn pad_aperture_key(w: i64, h: i64, shape: PadShape, rot_mdeg: i32) -> ApertureKey {
    let m = norm_mdeg(rot_mdeg) % 180_000;
    match shape {
        PadShape::Circle => ApertureKey::Circle { dia_nm: w.max(h) },
        PadShape::Rect => rect_key(w, h, m),
        PadShape::Obround => obround_key(w, h, m),
        PadShape::RoundedRect { radius_nm } => {
            let max_r = (w.min(h) / 2).max(0);
            let r = radius_nm.clamp(0, max_r);
            if r == 0 {
                rect_key(w, h, m)
            } else if 2 * r >= w && 2 * r >= h {
                ApertureKey::Circle { dia_nm: w.max(h) }
            } else if 2 * r >= w || 2 * r >= h {
                obround_key(w, h, m)
            } else if m == 90_000 {
                ApertureKey::RoundRect {
                    w_nm: h,
                    h_nm: w,
                    r_nm: r,
                    rot_mdeg: 0,
                }
            } else {
                ApertureKey::RoundRect {
                    w_nm: w,
                    h_nm: h,
                    r_nm: r,
                    rot_mdeg: m,
                }
            }
        }
    }
}

/// Export all standard Gerber RS-274X/X2 layers as `(filename, contents)` pairs
/// (9 files on 2L; 11 files on 4L with `.G1L` and `.G2L` inner copper layers).
pub fn export_gerber_set(state: &BoardState, base_name: &str) -> Result<Vec<(String, String)>, CoreError> {
    if state.outline.is_none() {
        return Err(CoreError::new("board(...) required before Gerber export"));
    }
    let expanded;
    let st = if state.panel.is_some() {
        expanded = expand_panel(state)?;
        &expanded
    } else {
        state
    };
    let mut files = Vec::with_capacity(if st.layer_count() >= 4 { 11 } else { 9 });
    for &layer in st.active_layers() {
        files.push((
            format!("{}.{}", base_name, layer.gerber_ext()),
            export_copper(st, layer),
        ));
    }
    files.push((format!("{}.GTS", base_name), export_mask(st, Layer::Top)));
    files.push((format!("{}.GBS", base_name), export_mask(st, Layer::Bottom)));
    files.push((format!("{}.GTP", base_name), export_paste(st, Layer::Top)));
    files.push((format!("{}.GBP", base_name), export_paste(st, Layer::Bottom)));
    files.push((format!("{}.GTO", base_name), export_silk(st, Layer::Top)));
    files.push((format!("{}.GBO", base_name), export_silk(st, Layer::Bottom)));
    files.push((format!("{}.GKO", base_name), export_outline(st)));
    Ok(files)
}

fn export_copper(state: &BoardState, layer: Layer) -> String {
    let mut ap = ApertureTable::new();
    let mut ops = String::with_capacity(8_192);

    // 1. Pours FIRST (sorted by descending |area(outer)| -> %LPD outer, %LPC holes!)
    let mut all_shapes: Vec<&PourShape> = state
        .pours
        .iter()
        .filter(|p| p.layer == layer)
        .flat_map(|p| p.shapes.iter())
        .collect();
    all_shapes.sort_by(|a, b| {
        let aa = polygon_area_2x(&a.outer).abs();
        let ab = polygon_area_2x(&b.outer).abs();
        let ba = polygon_bbox(&a.outer);
        let bb = polygon_bbox(&b.outer);
        ab.cmp(&aa)
            .then(ba.min_x.cmp(&bb.min_x))
            .then(ba.min_y.cmp(&bb.min_y))
            .then(a.outer.len().cmp(&b.outer.len()))
    });

    if !all_shapes.is_empty() {
        let _ = writeln!(ops, "G04 Copper Pours (descending area LPD/LPC)*");
        for shape in all_shapes {
            let _ = writeln!(ops, "%LPD*%");
            emit_region(&mut ops, &shape.outer);
            if !shape.holes.is_empty() {
                let _ = writeln!(ops, "%LPC*%");
                for hole in &shape.holes {
                    emit_region(&mut ops, hole);
                }
            }
        }
        let _ = writeln!(ops, "%LPD*%");
    }

    // 1b. Drilled-junction teardrops on this layer (under %LPD*%)
    let layer_tds: Vec<&tracera_core::Teardrop> = state
        .teardrops
        .iter()
        .filter(|t| t.layer == layer)
        .collect();
    if !layer_tds.is_empty() {
        let _ = writeln!(ops, "G04 Drilled-Junction Teardrops*");
        let _ = writeln!(ops, "%LPD*%");
        for td in layer_tds {
            emit_region(&mut ops, &td.poly);
        }
    }

    // 2. Thermal spokes (D01 strokes)
    let mut cur_d = 0u32;
    let select_d = |ops: &mut String, cur_d: &mut u32, d: u32| {
        if *cur_d != d {
            let _ = writeln!(ops, "D{}*", d);
            *cur_d = d;
        }
    };
    for pour in state.pours.iter().filter(|p| p.layer == layer) {
        for sp in &pour.spokes {
            if sp.layer != layer {
                continue;
            }
            let d = ap.intern(Some(AperFunc::Conductor), ApertureKey::Circle { dia_nm: sp.width_nm });
            select_d(&mut ops, &mut cur_d, d);
            let _ = writeln!(ops, "{}D02*", fmt_xy(sp.a));
            let _ = writeln!(ops, "{}D01*", fmt_xy(sp.b));
        }
    }

    // 3. Tracks
    for trk in state.tracks.iter().filter(|t| t.layer == layer) {
        let d = ap.intern(Some(AperFunc::Conductor), ApertureKey::Circle { dia_nm: trk.width_nm });
        select_d(&mut ops, &mut cur_d, d);
        let _ = writeln!(ops, "{}D02*", fmt_xy(trk.a));
        let _ = writeln!(ops, "{}D01*", fmt_xy(trk.b));
    }

    // 4. Vias
    for v in state.all_vias() {
        let d = ap.intern(Some(AperFunc::ViaPad), ApertureKey::Circle { dia_nm: v.outer_dia_nm });
        select_d(&mut ops, &mut cur_d, d);
        let _ = writeln!(ops, "{}D03*", fmt_xy(v.pos));
    }

    // 5. Component pads on this layer
    for comp in state.components.values() {
        for pad in &comp.pads {
            if !pad.occupies_layer(layer, comp.side) {
                continue;
            }
            let key = pad_aperture_key(pad.size.0, pad.size.1, pad.shape, comp.pad_world_rot(pad));
            let d = ap.intern(Some(pad_aper_func(comp, pad)), key);
            select_d(&mut ops, &mut cur_d, d);
            let _ = writeln!(ops, "{}D03*", fmt_xy(comp.pad_world_pos(pad)));
        }
    }

    let mut out = String::with_capacity(ops.len() + 1024);
    let func = layer.gerber_file_function(state.layer_count());
    write_header(
        &mut out,
        func,
        Some("Positive"),
        &format!("Tracera {} Copper", layer.kicad_name()),
    );
    ap.emit_definitions(&mut out);
    out.push_str(&ops);
    let _ = writeln!(out, "M02*");
    out
}

fn export_mask(state: &BoardState, layer: Layer) -> String {
    let mut ap = ApertureTable::new();
    let mut ops = String::new();
    let mut cur_d = 0u32;

    // Untented vias only (tented vias omitted!)
    for v in state.all_vias() {
        let tented = if layer == Layer::Top {
            v.tented_top
        } else {
            v.tented_bottom
        };
        if tented {
            continue;
        }
        let dia_nm = v.outer_dia_nm + 2 * state.rules.mask_expansion_nm;
        if dia_nm <= 0 {
            continue;
        }
        let d = ap.intern(Some(AperFunc::ViaPad), ApertureKey::Circle { dia_nm });
        if cur_d != d {
            let _ = writeln!(ops, "D{}*", d);
            cur_d = d;
        }
        let _ = writeln!(ops, "{}D03*", fmt_xy(v.pos));
    }

    // Pads
    for comp in state.components.values() {
        for pad in &comp.pads {
            if !pad.occupies_layer(layer, comp.side) {
                continue;
            }
            let exp = pad.mask_expansion_nm.unwrap_or(state.rules.mask_expansion_nm);
            let mw = pad.size.0 + 2 * exp;
            let mh = pad.size.1 + 2 * exp;
            if mw <= 0 || mh <= 0 {
                continue;
            }
            let shape = match pad.shape {
                PadShape::RoundedRect { radius_nm } => PadShape::RoundedRect {
                    radius_nm: (radius_nm + exp).max(0),
                },
                other => other,
            };
            let key = pad_aperture_key(mw, mh, shape, comp.pad_world_rot(pad));
            let d = ap.intern(Some(pad_aper_func(comp, pad)), key);
            if cur_d != d {
                let _ = writeln!(ops, "D{}*", d);
                cur_d = d;
            }
            let _ = writeln!(ops, "{}D03*", fmt_xy(comp.pad_world_pos(pad)));
        }
    }

    let mut out = String::with_capacity(ops.len() + 512);
    let func = match layer {
        Layer::Top => "Soldermask,Top",
        Layer::Bottom => "Soldermask,Bot",
        Layer::In1 | Layer::In2 => unreachable!("soldermask is outer-layer only"),
    };
    write_header(&mut out, func, Some("Negative"), "Tracera Soldermask");
    ap.emit_definitions(&mut out);
    out.push_str(&ops);
    let _ = writeln!(out, "M02*");
    out
}

fn export_paste(state: &BoardState, layer: Layer) -> String {
    let mut ap = ApertureTable::new();
    let mut ops = String::new();
    let mut cur_d = 0u32;

    for comp in state.components.values() {
        if comp.side != layer || comp.dnp {
            continue;
        }
        for pad in &comp.pads {
            if pad.hole_type != HoleType::None || pad.paste_apertures.is_empty() {
                continue;
            }
            let pad_world_rot = comp.pad_world_rot(pad);
            for pa in &pad.paste_apertures {
                let local_c = pad.pos.add(rotate_pt(pa.center(), pad.rot_mdeg));
                let world_c = local_to_board(local_c, comp.pos, comp.rot_mdeg, comp.is_bottom());
                let key = pad_aperture_key(pa.width(), pa.height(), PadShape::Rect, pad_world_rot);
                let d = ap.intern(Some(AperFunc::SmdPad), key);
                if cur_d != d {
                    let _ = writeln!(ops, "D{}*", d);
                    cur_d = d;
                }
                let _ = writeln!(ops, "{}D03*", fmt_xy(world_c));
            }
        }
    }

    let mut out = String::with_capacity(ops.len() + 512);
    let func = match layer {
        Layer::Top => "Paste,Top",
        Layer::Bottom => "Paste,Bot",
        Layer::In1 | Layer::In2 => unreachable!("solder paste is outer-layer only"),
    };
    write_header(&mut out, func, Some("Positive"), "Tracera Solder Paste");
    ap.emit_definitions(&mut out);
    out.push_str(&ops);
    let _ = writeln!(out, "M02*");
    out
}

fn export_silk(state: &BoardState, layer: Layer) -> String {
    let mut ap = ApertureTable::new();
    let mut ops = String::new();
    let mut cur_d = 0u32;

    fn stroke(ap: &mut ApertureTable, ops: &mut String, cur_d: &mut u32, a: Pt, b: Pt, w: i64) {
        let d = ap.intern(None, ApertureKey::Circle { dia_nm: w });
        if *cur_d != d {
            let _ = writeln!(ops, "D{}*", d);
            *cur_d = d;
        }
        let _ = writeln!(ops, "{}D02*", fmt_xy(a));
        let _ = writeln!(ops, "{}D01*", fmt_xy(b));
    }

    for comp in state.components.values() {
        if comp.side != layer {
            continue;
        }
        for sp in &comp.silk {
            match *sp {
                SilkPrimitive::Line { a, b, width_nm } => {
                    let wa = local_to_board(a, comp.pos, comp.rot_mdeg, comp.is_bottom());
                    let wb = local_to_board(b, comp.pos, comp.rot_mdeg, comp.is_bottom());
                    stroke(&mut ap, &mut ops, &mut cur_d, wa, wb, width_nm);
                }
                SilkPrimitive::Circle {
                    center,
                    radius_nm,
                    width_nm,
                    filled,
                } => {
                    let wc = local_to_board(center, comp.pos, comp.rot_mdeg, comp.is_bottom());
                    if filled {
                        let d = ap.intern(
                            None,
                            ApertureKey::Circle {
                                dia_nm: 2 * radius_nm,
                            },
                        );
                        if cur_d != d {
                            let _ = writeln!(ops, "D{}*", d);
                            cur_d = d;
                        }
                        let _ = writeln!(ops, "{}D03*", fmt_xy(wc));
                    } else {
                        let segs = 12usize;
                        for i in 0..segs {
                            let a0 = (i as f64) * 2.0 * core::f64::consts::PI / (segs as f64);
                            let a1 = ((i + 1) as f64) * 2.0 * core::f64::consts::PI / (segs as f64);
                            let p0 = Pt::new(
                                wc.x + (radius_nm as f64 * a0.cos()).round() as i64,
                                wc.y + (radius_nm as f64 * a0.sin()).round() as i64,
                            );
                            let p1 = Pt::new(
                                wc.x + (radius_nm as f64 * a1.cos()).round() as i64,
                                wc.y + (radius_nm as f64 * a1.sin()).round() as i64,
                            );
                            stroke(&mut ap, &mut ops, &mut cur_d, p0, p1, width_nm);
                        }
                    }
                }
            }
        }
    }

    // Draw hoisted auto-refdes + user labels; if direct exporter call lacks auto_refdes, compute locally.
    let has_non_mech = state
        .components
        .values()
        .any(|c| c.mount_type != MountType::Mech);
    let has_auto = state.labels.iter().any(|l| l.auto_refdes.is_some());
    let fallback_labels;
    let labels: &[SilkLabel] = if has_non_mech && !has_auto {
        let mut tmp = state.clone();
        tracera_core::refresh_auto_refdes(&mut tmp);
        fallback_labels = tmp.labels;
        &fallback_labels
    } else {
        &state.labels
    };

    for lbl in labels.iter().filter(|l| l.layer == layer) {
        for (a, b) in simple_text_strokes(
            &lbl.text,
            lbl.pos,
            lbl.size_nm,
            lbl.rot_mdeg,
            layer == Layer::Bottom,
        ) {
            stroke(&mut ap, &mut ops, &mut cur_d, a, b, lbl.stroke_nm);
        }
    }

    let mut out = String::with_capacity(ops.len() + 512);
    let func = match layer {
        Layer::Top => "Legend,Top",
        Layer::Bottom => "Legend,Bot",
        Layer::In1 | Layer::In2 => unreachable!("silkscreen is outer-layer only"),
    };
    write_header(&mut out, func, Some("Positive"), "Tracera Silkscreen");
    ap.emit_definitions(&mut out);
    out.push_str(&ops);
    let _ = writeln!(out, "M02*");
    out
}

fn export_outline(state: &BoardState) -> String {
    let outline = state.outline.as_ref().unwrap();
    let mut out = String::with_capacity(1024);
    write_header(
        &mut out,
        "Profile,NP",
        None,
        "Tracera Board Outline (Edge.Cuts)",
    );
    let _ = writeln!(out, "%TA.AperFunction,{}*%", AperFunc::Profile.as_gerber_x2());
    let _ = writeln!(out, "%ADD10C,0.1000*%");
    let _ = writeln!(out, "%TD.AperFunction*%");
    let _ = writeln!(out, "D10*");
    let mut emit_closed = |poly: &[Pt]| {
        if poly.len() < 3 {
            return;
        }
        let _ = writeln!(out, "{}D02*", fmt_xy(poly[0]));
        for &p in &poly[1..] {
            let _ = writeln!(out, "{}D01*", fmt_xy(p));
        }
        let _ = writeln!(out, "{}D01*", fmt_xy(poly[0]));
    };
    emit_closed(&outline.outer);
    for cut in &outline.cutouts {
        emit_closed(cut);
    }
    if !outline.vscore_lines.is_empty() {
        let _ = writeln!(out, "G04 V-Score Cut Lines*");
        for &(a, b) in &outline.vscore_lines {
            let _ = writeln!(out, "{}D02*", fmt_xy(a));
            let _ = writeln!(out, "{}D01*", fmt_xy(b));
        }
    }
    let _ = writeln!(out, "M02*");
    out
}

/// Minimal built-in ASCII stroke generator for Gerber silkscreen (self-contained in tracera-export).
fn simple_text_strokes(text: &str, pos: Pt, size_nm: i64, rot_mdeg: i32, mirror_x: bool) -> Vec<(Pt, Pt)> {
    let chars: Vec<char> = text.chars().collect();
    if chars.is_empty() {
        return Vec::new();
    }
    let scale = (size_nm as f64) / 6.0;
    let step = 5.5 * scale;
    let total_w = (chars.len() as f64) * step - 1.5 * scale;
    let x0 = -total_w / 2.0;
    let y0 = -3.0 * scale;
    let mut segs = Vec::new();
    for (ci, ch) in chars.iter().enumerate() {
        let gx = x0 + (ci as f64) * step;
        for poly in ascii_glyph(*ch) {
            for win in poly.windows(2) {
                let mut a = Pt::new(
                    (gx + (win[0].0 as f64) * scale).round() as i64,
                    (y0 + (win[0].1 as f64) * scale).round() as i64,
                );
                let mut b = Pt::new(
                    (gx + (win[1].0 as f64) * scale).round() as i64,
                    (y0 + (win[1].1 as f64) * scale).round() as i64,
                );
                if mirror_x {
                    a.x = -a.x;
                    b.x = -b.x;
                }
                segs.push((pos.add(rotate_pt(a, rot_mdeg)), pos.add(rotate_pt(b, rot_mdeg))));
            }
        }
    }
    segs
}

fn ascii_glyph(ch: char) -> &'static [&'static [(i8, i8)]] {
    let c = if ch.is_ascii() { ch.to_ascii_uppercase() } else { '?' };
    match c {
        ' ' => &[],
        '0' => &[&[(1, 0), (3, 0), (4, 1), (4, 5), (3, 6), (1, 6), (0, 5), (0, 1), (1, 0)], &[(0, 1), (4, 5)]],
        '1' => &[&[(1, 5), (2, 6), (2, 0)], &[(1, 0), (3, 0)]],
        '2' => &[&[(0, 5), (1, 6), (3, 6), (4, 5), (4, 4), (0, 0), (4, 0)]],
        '3' => &[&[(0, 5), (1, 6), (3, 6), (4, 5), (4, 4), (2, 3), (4, 2), (4, 1), (3, 0), (1, 0), (0, 1)]],
        '4' => &[&[(3, 0), (3, 6), (0, 2), (4, 2)]],
        '5' => &[&[(4, 6), (0, 6), (0, 3), (3, 3), (4, 2), (4, 1), (3, 0), (1, 0), (0, 1)]],
        '6' => &[&[(3, 6), (1, 6), (0, 4), (0, 1), (1, 0), (3, 0), (4, 1), (4, 2), (3, 3), (0, 3)]],
        '7' => &[&[(0, 6), (4, 6), (1, 0)]],
        '8' => &[&[(1, 3), (0, 4), (0, 5), (1, 6), (3, 6), (4, 5), (4, 4), (3, 3), (1, 3), (0, 2), (0, 1), (1, 0), (3, 0), (4, 1), (4, 2), (3, 3)]],
        '9' => &[&[(4, 3), (1, 3), (0, 4), (0, 5), (1, 6), (3, 6), (4, 5), (4, 2), (3, 0), (1, 0)]],
        'A' => &[&[(0, 0), (0, 4), (2, 6), (4, 4), (4, 0)], &[(0, 2), (4, 2)]],
        'B' => &[&[(0, 0), (0, 6), (3, 6), (4, 5), (4, 4), (3, 3), (0, 3)], &[(3, 3), (4, 2), (4, 1), (3, 0), (0, 0)]],
        'C' => &[&[(4, 5), (3, 6), (1, 6), (0, 5), (0, 1), (1, 0), (3, 0), (4, 1)]],
        'D' => &[&[(0, 0), (0, 6), (3, 6), (4, 5), (4, 1), (3, 0), (0, 0)]],
        'E' => &[&[(4, 6), (0, 6), (0, 0), (4, 0)], &[(0, 3), (3, 3)]],
        'F' => &[&[(4, 6), (0, 6), (0, 0)], &[(0, 3), (3, 3)]],
        'G' => &[&[(4, 5), (3, 6), (1, 6), (0, 5), (0, 1), (1, 0), (3, 0), (4, 1), (4, 3), (2, 3)]],
        'H' => &[&[(0, 0), (0, 6)], &[(4, 0), (4, 6)], &[(0, 3), (4, 3)]],
        'I' => &[&[(1, 6), (3, 6)], &[(2, 6), (2, 0)], &[(1, 0), (3, 0)]],
        'J' => &[&[(1, 6), (4, 6)], &[(3, 6), (3, 1), (2, 0), (1, 0), (0, 1)]],
        'K' => &[&[(0, 0), (0, 6)], &[(4, 6), (0, 3), (4, 0)]],
        'L' => &[&[(0, 6), (0, 0), (4, 0)]],
        'M' => &[&[(0, 0), (0, 6), (2, 3), (4, 6), (4, 0)]],
        'N' => &[&[(0, 0), (0, 6), (4, 0), (4, 6)]],
        'O' => &[&[(1, 0), (3, 0), (4, 1), (4, 5), (3, 6), (1, 6), (0, 5), (0, 1), (1, 0)]],
        'P' => &[&[(0, 0), (0, 6), (3, 6), (4, 5), (4, 4), (3, 3), (0, 3)]],
        'Q' => &[&[(1, 0), (3, 0), (4, 1), (4, 5), (3, 6), (1, 6), (0, 5), (0, 1), (1, 0)], &[(2, 2), (4, 0)]],
        'R' => &[&[(0, 0), (0, 6), (3, 6), (4, 5), (4, 4), (3, 3), (0, 3)], &[(2, 3), (4, 0)]],
        'S' => &[&[(4, 5), (3, 6), (1, 6), (0, 5), (0, 4), (1, 3), (3, 3), (4, 2), (4, 1), (3, 0), (1, 0), (0, 1)]],
        'T' => &[&[(0, 6), (4, 6)], &[(2, 6), (2, 0)]],
        'U' => &[&[(0, 6), (0, 1), (1, 0), (3, 0), (4, 1), (4, 6)]],
        'V' => &[&[(0, 6), (2, 0), (4, 6)]],
        'W' => &[&[(0, 6), (1, 0), (2, 3), (3, 0), (4, 6)]],
        'X' => &[&[(0, 6), (4, 0)], &[(4, 6), (0, 0)]],
        'Y' => &[&[(0, 6), (2, 3), (4, 6)], &[(2, 3), (2, 0)]],
        'Z' => &[&[(0, 6), (4, 6), (0, 0), (4, 0)]],
        '-' => &[&[(0, 3), (4, 3)]],
        '+' => &[&[(0, 3), (4, 3)], &[(2, 1), (2, 5)]],
        '.' => &[&[(2, 0), (2, 1)]],
        ',' => &[&[(2, 1), (1, 0)]],
        '/' => &[&[(0, 0), (4, 6)]],
        '_' => &[&[(0, 0), (4, 0)]],
        ':' => &[&[(2, 4), (2, 5)], &[(2, 1), (2, 2)]],
        '#' => &[&[(1, 0), (1, 6)], &[(3, 0), (3, 6)], &[(0, 2), (4, 2)], &[(0, 4), (4, 4)]],
        '(' => &[&[(3, 6), (1, 4), (1, 2), (3, 0)]],
        ')' => &[&[(1, 6), (3, 4), (3, 2), (1, 0)]],
        _ => &[&[(0, 5), (1, 6), (3, 6), (4, 5), (4, 4), (2, 3), (2, 2)], &[(2, 0), (2, 1)]],
    }
}
