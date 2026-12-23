//! Gerber RS-274X + Gerber X2 (%TF.FileFunction / %TA.AperFunction) exporter (§6).
//! - Exact nanometer FSLAX46Y46 format (1 unit = 1 nm, pure integer output!).
//! - %AM aperture macros for rotated rects, rounded rects, and obrounds.
//! - Descending-area %LPD / %LPC pour ordering BEFORE pads/tracks/vias/spokes.

use std::fmt::Write;

use tracera_core::{
    dist_sq128, expand_panel, fmt_nm_mm, local_to_board, norm_mdeg, point_in_polygon,
    point_to_oriented_roundrect_dist, point_to_segment_lt, polygon_area_2x, polygon_bbox,
    rotate_pt, BoardState, Component, CoreError, HoleType, Layer, MountType, OrientedRoundRect,
    Pad, PadShape, PourShape, Pt, RectNm, SilkLabel, SilkPrimitive, FP20_ONE,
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
    entries: Vec<(Option<AperFunc>, ApertureKey)>,
}

impl ApertureTable {
    fn new() -> Self {
        Self {
            entries: Vec::new(),
        }
    }

    fn intern(&mut self, func: Option<AperFunc>, key: ApertureKey) -> u32 {
        let full = (func, key);
        if let Some(idx) = self.entries.iter().position(|e| *e == full) {
            return 10 + idx as u32;
        }
        let d = 10 + self.entries.len() as u32;
        self.entries.push(full);
        d
    }

    fn emit_definitions(&self, out: &mut String) {
        // Entries are already stored in exact ascending D-code order (10, 11, ...).
        // Pass 1: Emit per-aperture literal %AM macros (zero $ variables, zero unary minus,
        // zero 5-param Prim 1 rotation, Prim 20 rot=0 on pre-rotated endpoints).
        for (idx, (_, k)) in self.entries.iter().enumerate() {
            let d = 10 + idx as u32;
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
        for (idx, (func, k)) in self.entries.iter().enumerate() {
            let func = *func;
            let d = 10 + idx as u32;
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
    let _ = writeln!(
        out,
        "%TF.GenerationSoftware,Tracera,tracera,{}*%",
        env!("CARGO_PKG_VERSION")
    );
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
        PadShape::Circle | PadShape::Obround => obround_key(w, h, m),
        PadShape::Rect => rect_key(w, h, m),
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
/// (`layer_count + 7` files: 9 on 2L, 11 on 4L, 13 on 6L, 15 on 8L).
pub fn export_gerber_set(state: &BoardState, base_name: &str) -> Result<Vec<(String, String)>, CoreError> {
    if state.outline.is_none() {
        return Err(CoreError::from_str("board(...) required before Gerber export"));
    }
    let expanded;
    let st = if state.panel.is_some() {
        expanded = expand_panel(state)?;
        &expanded
    } else {
        state
    };
    let mut files = Vec::with_capacity(st.layer_count() as usize + 7);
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
    if st
        .outline
        .as_ref()
        .is_some_and(|o| !o.vscore_lines.is_empty())
    {
        files.push((format!("{}.GVS", base_name), export_vscore(st)));
    }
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
    tracera_core::compact_sort_by(&mut all_shapes, |a, b| {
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

    // 4. Vias (span-gated so blind/buried/microvias only flash on layers they occupy)
    let lc = state.layer_count();
    for v in state.all_vias() {
        if !v.spans_layer(layer, lc) {
            continue;
        }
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

    // Untented vias only (tented or non-spanning blind/buried vias omitted!)
    let lc = state.layer_count();
    for v in state.all_vias() {
        if !v.spans_layer(layer, lc) {
            continue;
        }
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
    if !layer.is_outer() {
        unreachable!("soldermask is outer-layer only");
    }
    let func = if layer == Layer::Top {
        "Soldermask,Top"
    } else {
        "Soldermask,Bot"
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
            let is_circ_paste = pad.shape == PadShape::Circle
                && pad
                    .paste_apertures
                    .iter()
                    .filter(|pa| pa.width() > 0 && pa.height() > 0)
                    .count()
                    == 1;
            for pa in &pad.paste_apertures {
                if pa.width() <= 0 || pa.height() <= 0 {
                    continue;
                }
                let local_c = pad.pos.add(rotate_pt(pa.center(), pad.rot_mdeg));
                let world_c = local_to_board(local_c, comp.pos, comp.rot_mdeg, comp.is_bottom());
                let shape = if is_circ_paste && pa.width() == pa.height() {
                    PadShape::Circle
                } else {
                    PadShape::Rect
                };
                let key = pad_aperture_key(pa.width(), pa.height(), shape, pad_world_rot);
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
    if !layer.is_outer() {
        unreachable!("solder paste is outer-layer only");
    }
    let func = if layer == Layer::Top {
        "Paste,Top"
    } else {
        "Paste,Bot"
    };
    write_header(&mut out, func, Some("Positive"), "Tracera Solder Paste");
    ap.emit_definitions(&mut out);
    out.push_str(&ops);
    let _ = writeln!(out, "M02*");
    out
}

/// Physical-only silkscreen exclusion geometry on one outer layer (never adds `min_silk_to_mask_nm`).
struct SilkExclusions<'a> {
    round_rects: Vec<(OrientedRoundRect, RectNm)>,
    circles: Vec<(Pt, i64)>,
    outer: &'a [Pt],
    cutouts: &'a [Vec<Pt>],
}

fn clip_seg_circle_f64(
    ax: f64,
    ay: f64,
    dx: f64,
    dy: f64,
    cx: f64,
    cy: f64,
    r: f64,
) -> Option<(f64, f64)> {
    if r <= 0.0 {
        return None;
    }
    let ox = ax - cx;
    let oy = ay - cy;
    let a = dx * dx + dy * dy;
    let c = ox * ox + oy * oy - r * r;
    if a <= 1e-12 {
        return if c < 0.0 { Some((0.0, 1.0)) } else { None };
    }
    let hb = ox * dx + oy * dy;
    let disc = hb * hb - a * c;
    if disc <= 0.0 {
        return None;
    }
    let s = disc.sqrt();
    let t0 = ((-hb - s) / a).clamp(0.0, 1.0);
    let t1 = ((-hb + s) / a).clamp(0.0, 1.0);
    if t1 > t0 + 1e-12 {
        Some((t0, t1))
    } else {
        None
    }
}

fn clip_seg_aabb_f64(
    ax: f64,
    ay: f64,
    dx: f64,
    dy: f64,
    hx: f64,
    hy: f64,
) -> Option<(f64, f64)> {
    if hx <= 0.0 || hy <= 0.0 {
        return None;
    }
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    for (p, d, h) in [(ax, dx, hx), (ay, dy, hy)] {
        if d.abs() < 1e-12 {
            if p <= -h || p >= h {
                return None;
            }
        } else {
            let inv = 1.0 / d;
            let mut u0 = (-h - p) * inv;
            let mut u1 = (h - p) * inv;
            if u0 > u1 {
                core::mem::swap(&mut u0, &mut u1);
            }
            t0 = t0.max(u0);
            t1 = t1.min(u1);
            if t1 <= t0 + 1e-12 {
                return None;
            }
        }
    }
    if t1 > t0 + 1e-12 {
        Some((t0, t1))
    } else {
        None
    }
}

#[inline(never)]
fn clip_seg_roundrect_local(
    ax: f64,
    ay: f64,
    dx: f64,
    dy: f64,
    hw: f64,
    hh: f64,
    r: f64,
) -> Option<(f64, f64)> {
    let cr = r.clamp(0.0, hw.min(hh));
    let iw = (hw - cr).max(0.0);
    let ih = (hh - cr).max(0.0);
    let mut best: Option<(f64, f64)> = None;
    let mut merge = |iv: Option<(f64, f64)>| {
        if let Some((a, b)) = iv {
            best = match best {
                None => Some((a, b)),
                Some((p, q)) => Some((p.min(a), q.max(b))),
            };
        }
    };
    if iw > 0.0 {
        merge(clip_seg_aabb_f64(ax, ay, dx, dy, iw, hh));
    }
    if ih > 0.0 {
        merge(clip_seg_aabb_f64(ax, ay, dx, dy, hw, ih));
    }
    if cr > 0.0 {
        if iw == 0.0 && ih == 0.0 {
            merge(clip_seg_circle_f64(ax, ay, dx, dy, 0.0, 0.0, cr));
        } else if ih == 0.0 {
            merge(clip_seg_circle_f64(ax, ay, dx, dy, -iw, 0.0, cr));
            merge(clip_seg_circle_f64(ax, ay, dx, dy, iw, 0.0, cr));
        } else if iw == 0.0 {
            merge(clip_seg_circle_f64(ax, ay, dx, dy, 0.0, -ih, cr));
            merge(clip_seg_circle_f64(ax, ay, dx, dy, 0.0, ih, cr));
        } else {
            merge(clip_seg_circle_f64(ax, ay, dx, dy, -iw, -ih, cr));
            merge(clip_seg_circle_f64(ax, ay, dx, dy, iw, -ih, cr));
            merge(clip_seg_circle_f64(ax, ay, dx, dy, iw, ih, cr));
            merge(clip_seg_circle_f64(ax, ay, dx, dy, -iw, ih, cr));
        }
    }
    best
}

#[inline(never)]
fn exclude_polygon_region(
    poly: &[Pt],
    keep_inside: bool,
    a: Pt,
    dx: f64,
    dy: f64,
    excluded: &mut Vec<(f64, f64)>,
) {
    if poly.len() < 3 {
        return;
    }
    let mut ts = Vec::with_capacity(8);
    ts.push(0.0_f64);
    ts.push(1.0_f64);
    let n = poly.len();
    for i in 0..n {
        let e0 = poly[i];
        let e1 = poly[(i + 1) % n];
        let ex = (e1.x - e0.x) as f64;
        let ey = (e1.y - e0.y) as f64;
        let denom = dx * ey - dy * ex;
        if denom.abs() > 1e-12 {
            let rx = (e0.x - a.x) as f64;
            let ry = (e0.y - a.y) as f64;
            let t = (rx * ey - ry * ex) / denom;
            let u = (rx * dy - ry * dx) / denom;
            if t > 1e-9 && t < 1.0 - 1e-9 && (-1e-9..=1.0 + 1e-9).contains(&u) {
                ts.push(t);
            }
        }
    }
    tracera_core::compact_sort_by(&mut ts, f64::total_cmp);
    for pair in ts.windows(2) {
        let t0 = pair[0];
        let t1 = pair[1];
        if t1 - t0 <= 1e-9 {
            continue;
        }
        let tm = 0.5 * (t0 + t1);
        let pm = Pt::new(
            a.x + (dx * tm).round() as i64,
            a.y + (dy * tm).round() as i64,
        );
        if point_in_polygon(pm, poly) != keep_inside {
            excluded.push((t0, t1));
        }
    }
}

impl<'a> SilkExclusions<'a> {
    #[inline(never)]
    fn build(state: &'a BoardState, layer: Layer) -> Self {
        let outline = state.outline.as_ref().unwrap();
        let lc = state.layer_count();
        let mut round_rects = Vec::new();
        let mut circles = Vec::new();

        for comp in state.components.values() {
            for pad in &comp.pads {
                // (a) & (c) Bare pad mask openings & fiducial mask openings on this layer
                if pad.occupies_layer(layer, comp.side) {
                    let exp = pad.mask_expansion_nm.unwrap_or(state.rules.mask_expansion_nm);
                    let mw = pad.size.0 + 2 * exp;
                    let mh = pad.size.1 + 2 * exp;
                    if mw > 0 && mh > 0 {
                        let r = match pad.shape {
                            PadShape::Rect => 0,
                            PadShape::RoundedRect { radius_nm } => (radius_nm + exp).max(0),
                            PadShape::Circle | PadShape::Obround => mw.min(mh) / 2,
                        };
                        let orr = OrientedRoundRect::new(
                            comp.pad_world_pos(pad),
                            mw,
                            mh,
                            r,
                            comp.pad_world_rot(pad),
                        );
                        let bb = orr.bbox();
                        round_rects.push((orr, bb));
                    }
                }
                // (b) PTH/NPTH drill circles and routed slots
                if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                    if p0 == p1 {
                        circles.push((p0, dia / 2));
                    } else if let Some((sx, sy)) = pad.slot_nm {
                        let orr = OrientedRoundRect::new(
                            comp.pad_world_pos(pad),
                            sx,
                            sy,
                            sx.min(sy) / 2,
                            comp.pad_world_rot(pad),
                        );
                        let bb = orr.bbox();
                        round_rects.push((orr, bb));
                    }
                }
            }
        }
        // Untented via mask openings on this layer (tented vias stay covered by soldermask)
        for v in state.all_vias() {
            if !v.spans_layer(layer, lc) {
                continue;
            }
            let tented = if layer == Layer::Top {
                v.tented_top
            } else {
                v.tented_bottom
            };
            if !tented {
                let mr = (v.outer_dia_nm / 2 + state.rules.mask_expansion_nm).max(v.drill_nm / 2);
                if mr > 0 {
                    circles.push((v.pos, mr));
                }
            }
        }

        Self {
            round_rects,
            circles,
            outer: &outline.outer,
            cutouts: &outline.cutouts,
        }
    }

    /// True if a filled Pin-1 silkscreen circle strictly collides with a bare pad mask opening,
    /// drill hole, cutout, or extends outside the board outline.
    #[inline(never)]
    fn circle_collides(&self, wc: Pt, radius_nm: i64) -> bool {
        if radius_nm <= 0 {
            return true;
        }
        if !point_in_polygon(wc, self.outer) {
            return true;
        }
        for cut in self.cutouts {
            if point_in_polygon(wc, cut) {
                return true;
            }
        }
        for poly in core::iter::once(self.outer).chain(self.cutouts.iter().map(Vec::as_slice)) {
            let n = poly.len();
            for i in 0..n {
                if point_to_segment_lt(wc, poly[i], poly[(i + 1) % n], radius_nm) {
                    return true;
                }
            }
        }
        let cbb = RectNm::new(
            wc.x - radius_nm,
            wc.y - radius_nm,
            wc.x + radius_nm,
            wc.y + radius_nm,
        );
        for (orr, bb) in &self.round_rects {
            if bb.intersects(&cbb) && point_to_oriented_roundrect_dist(wc, orr) < radius_nm {
                return true;
            }
        }
        for &(c, r) in &self.circles {
            let sum = (radius_nm + r) as i128;
            if dist_sq128(wc, c) < sum * sum {
                return true;
            }
        }
        false
    }

    /// Clip a silkscreen line segment `(a, b)` of width `width_nm` against physical exclusions
    /// via exact 1D parametric interval subtraction `[0, 1] \ union`, invoking `emit(pa, pb)`
    /// for each surviving non-degenerate sub-segment with length `>= min_len.0` (or `>= min_len.1`
    /// when completely unclipped).
    #[inline(never)]
    fn clip_segment(
        &self,
        seg: (Pt, Pt),
        width_nm: i64,
        min_len: (i64, i64),
        excluded: &mut Vec<(f64, f64)>,
        emit: &mut dyn FnMut(Pt, Pt),
    ) {
        let (a, b) = seg;
        let (min_len_nm, unclipped_min_len_nm) = min_len;
        if a == b || width_nm <= 0 {
            return;
        }
        excluded.clear();
        let half_w = width_nm / 2;
        let half_w_f = half_w as f64;
        let dx = (b.x - a.x) as f64;
        let dy = (b.y - a.y) as f64;
        let seg_bb = RectNm::new(
            a.x.min(b.x) - half_w - 2,
            a.y.min(b.y) - half_w - 2,
            a.x.max(b.x) + half_w + 2,
            a.y.max(b.y) + half_w + 2,
        );

        // (d1) Board outline & cutouts interior/exterior intervals
        exclude_polygon_region(self.outer, true, a, dx, dy, excluded);
        for cut in self.cutouts {
            exclude_polygon_region(cut, false, a, dx, dy, excluded);
        }

        // (d2) Board outline & cutout edge inset by half_w
        if half_w > 0 {
            for poly in core::iter::once(self.outer).chain(self.cutouts.iter().map(Vec::as_slice)) {
                let n = poly.len();
                for i in 0..n {
                    let e0 = poly[i];
                    let e1 = poly[(i + 1) % n];
                    let ebb = RectNm::new(
                        e0.x.min(e1.x),
                        e0.y.min(e1.y),
                        e0.x.max(e1.x),
                        e0.y.max(e1.y),
                    );
                    if !seg_bb.intersects(&ebb) {
                        continue;
                    }
                    let ex = (e1.x - e0.x) as f64;
                    let ey = (e1.y - e0.y) as f64;
                    let len = ex.hypot(ey);
                    if len < 1.0 {
                        if let Some(iv) = clip_seg_circle_f64(
                            a.x as f64,
                            a.y as f64,
                            dx,
                            dy,
                            e0.x as f64,
                            e0.y as f64,
                            half_w_f,
                        ) {
                            excluded.push(iv);
                        }
                    } else {
                        let ux = ex / len;
                        let uy = ey / len;
                        let cx = 0.5 * ((e0.x + e1.x) as f64);
                        let cy = 0.5 * ((e0.y + e1.y) as f64);
                        let ox = (a.x as f64) - cx;
                        let oy = (a.y as f64) - cy;
                        let lax = ox * ux + oy * uy;
                        let lay = -ox * uy + oy * ux;
                        let ldx = dx * ux + dy * uy;
                        let ldy = -dx * uy + dy * ux;
                        if let Some(iv) = clip_seg_roundrect_local(
                            lax,
                            lay,
                            ldx,
                            ldy,
                            0.5 * len + half_w_f,
                            half_w_f,
                            half_w_f,
                        ) {
                            excluded.push(iv);
                        }
                    }
                }
            }
        }

        // (a) & (c) Exact oriented rounded-rect bare pad/fiducial mask openings & slotted drills
        const INV_FP20: f64 = 1.0 / (FP20_ONE as f64);
        for (orr, bb) in &self.round_rects {
            if !seg_bb.intersects(bb) {
                continue;
            }
            let ux_x = (orr.axis_x.x as f64) * INV_FP20;
            let ux_y = (orr.axis_x.y as f64) * INV_FP20;
            let uy_x = (orr.axis_y.x as f64) * INV_FP20;
            let uy_y = (orr.axis_y.y as f64) * INV_FP20;
            let ox = (a.x - orr.center.x) as f64;
            let oy = (a.y - orr.center.y) as f64;
            let lax = ox * ux_x + oy * ux_y;
            let lay = ox * uy_x + oy * uy_y;
            let ldx = dx * ux_x + dy * ux_y;
            let ldy = dx * uy_x + dy * uy_y;
            if let Some(iv) = clip_seg_roundrect_local(
                lax,
                lay,
                ldx,
                ldy,
                (orr.half_w as f64) + half_w_f,
                (orr.half_h as f64) + half_w_f,
                (orr.corner_r as f64) + half_w_f,
            ) {
                excluded.push(iv);
            }
        }

        // (b) Round drill circles & untented via openings
        for &(c, r) in &self.circles {
            let r_tot = r + half_w;
            let cbb = RectNm::new(c.x - r_tot, c.y - r_tot, c.x + r_tot, c.y + r_tot);
            if !seg_bb.intersects(&cbb) {
                continue;
            }
            if let Some(iv) = clip_seg_circle_f64(
                a.x as f64,
                a.y as f64,
                dx,
                dy,
                c.x as f64,
                c.y as f64,
                r_tot as f64,
            ) {
                excluded.push(iv);
            }
        }

        // Fast path: completely unclipped segment
        if excluded.is_empty() {
            let min_sq = (unclipped_min_len_nm as i128) * (unclipped_min_len_nm as i128);
            if dist_sq128(a, b) >= min_sq {
                emit(a, b);
            }
            return;
        }

        tracera_core::compact_sort_by(excluded, |x, y| x.0.total_cmp(&y.0));
        let min_sq = (min_len_nm as i128) * (min_len_nm as i128);
        let mut cur = 0.0_f64;
        for idx in 0..=excluded.len() {
            let next_start = if idx < excluded.len() {
                excluded[idx].0
            } else {
                1.0
            };
            if next_start > cur + 1e-9 {
                let pa = if cur <= 0.0 {
                    a
                } else {
                    Pt::new(
                        a.x + (dx * cur).round() as i64,
                        a.y + (dy * cur).round() as i64,
                    )
                };
                let pb = if next_start >= 1.0 {
                    b
                } else {
                    Pt::new(
                        a.x + (dx * next_start).round() as i64,
                        a.y + (dy * next_start).round() as i64,
                    )
                };
                if pa != pb && dist_sq128(pa, pb) >= min_sq {
                    emit(pa, pb);
                }
            }
            if idx < excluded.len() {
                cur = cur.max(excluded[idx].1);
            }
        }
    }
}

fn export_silk(state: &BoardState, layer: Layer) -> String {
    let mut ap = ApertureTable::new();
    let mut ops = String::new();
    let mut cur_d = 0u32;
    let excl = SilkExclusions::build(state, layer);
    let mut excluded_buf: Vec<(f64, f64)> = Vec::with_capacity(16);
    let min_line_len = state.rules.min_silk_width_nm.max(100_000);
    let min_text_len = 100_000_i64;

    fn stroke(ap: &mut ApertureTable, ops: &mut String, cur_d: &mut u32, a: Pt, b: Pt, w: i64) {
        if a == b {
            return;
        }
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
                    excl.clip_segment(
                        (wa, wb),
                        width_nm,
                        (min_line_len, min_line_len),
                        &mut excluded_buf,
                        &mut |pa, pb| stroke(&mut ap, &mut ops, &mut cur_d, pa, pb, width_nm),
                    );
                }
                SilkPrimitive::Circle {
                    center,
                    radius_nm,
                    width_nm,
                    filled,
                } => {
                    let wc = local_to_board(center, comp.pos, comp.rot_mdeg, comp.is_bottom());
                    if filled {
                        if !excl.circle_collides(wc, radius_nm) {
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
                        }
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
                            excl.clip_segment(
                                (p0, p1),
                                width_nm,
                                (min_line_len, 1),
                                &mut excluded_buf,
                                &mut |pa, pb| stroke(&mut ap, &mut ops, &mut cur_d, pa, pb, width_nm),
                            );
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
        for (a, b) in tracera_core::stroke_font::layout_text_segments(
            &lbl.text,
            lbl.pos,
            lbl.size_nm,
            lbl.rot_mdeg,
            layer == Layer::Bottom,
        ) {
            excl.clip_segment(
                (a, b),
                lbl.stroke_nm,
                (min_text_len, min_text_len),
                &mut excluded_buf,
                &mut |pa, pb| stroke(&mut ap, &mut ops, &mut cur_d, pa, pb, lbl.stroke_nm),
            );
        }
    }

    let mut out = String::with_capacity(ops.len() + 512);
    if !layer.is_outer() {
        unreachable!("silkscreen is outer-layer only");
    }
    let func = if layer == Layer::Top {
        "Legend,Top"
    } else {
        "Legend,Bot"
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
    let _ = writeln!(out, "M02*");
    out
}

fn export_vscore(state: &BoardState) -> String {
    let outline = state.outline.as_ref().unwrap();
    let mut out = String::with_capacity(512);
    write_header(
        &mut out,
        "Other,V-Score",
        None,
        "Tracera Panel V-Score Lines",
    );
    let _ = writeln!(out, "%ADD10C,0.1000*%");
    let _ = writeln!(out, "D10*");
    for &(a, b) in &outline.vscore_lines {
        let _ = writeln!(out, "{}D02*", fmt_xy(a));
        let _ = writeln!(out, "{}D01*", fmt_xy(b));
    }
    let _ = writeln!(out, "M02*");
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};
    use std::sync::Arc;
    use tracera_core::{BoardOutline, DesignRules, PinType};

    #[test]
    fn test_t15_nonsquare_circle_pad_exports_as_obround_aperture() {
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        st.outline = Some(Arc::new(BoardOutline::rect(20_000_000, 20_000_000, 1_600_000, 1)));
        let comp = Component {
            refdes: "U1".into(),
            footprint_name: "CUSTOM".into(),
            value: String::new(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(10_000_000, 10_000_000),
            rot_mdeg: 0,
            locked: true,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::new(-2_000_000, -2_000_000, 2_000_000, 2_000_000),
            body: RectNm::new(-2_000_000, -2_000_000, 2_000_000, 2_000_000),
            pads: vec![
                Pad {
                    id: "1".into(),
                    pos: Pt::new(-1_000_000, 0),
                    size: (1_600_000, 800_000),
                    rot_mdeg: 0,
                    shape: PadShape::Circle,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: Vec::new(),
                    pin_type: PinType::Passive,
                    thermal_relief: true,
                    fine_pitch: false,
                },
                Pad {
                    id: "2".into(),
                    pos: Pt::new(1_000_000, 0),
                    size: (1_000_000, 1_000_000),
                    rot_mdeg: 0,
                    shape: PadShape::Circle,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: Vec::new(),
                    pin_type: PinType::Passive,
                    thermal_relief: true,
                    fine_pitch: false,
                },
            ],
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: Vec::new(),
            courtyard_extra: Vec::new(),
            thermal_vias: Vec::new(),
        };
        Arc::make_mut(&mut st.components).insert("U1".into(), comp);
        let gtl = export_copper(&st, Layer::Top);
        assert!(
            gtl.contains("O,1.6000X0.8000*%"),
            "non-square PadShape::Circle must export as obround O aperture:\n{gtl}"
        );
        assert!(
            !gtl.contains("C,1.6000*%"),
            "non-square PadShape::Circle must NOT export as oversized C aperture:\n{gtl}"
        );
        assert!(
            gtl.contains("C,1.0000*%"),
            "square PadShape::Circle must still export as C aperture:\n{gtl}"
        );
    }

    #[test]
    fn test_r7_paste_sealed_zero_size_apertures_omitted() {
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        st.outline = Some(Arc::new(BoardOutline::rect(
            20_000_000, 20_000_000, 1_600_000, 1,
        )));

        let mk_pad = |id: &str, x: i64, shape: PadShape, paste_apertures: Vec<RectNm>| Pad {
            id: id.into(),
            pos: Pt::new(x, 0),
            size: (1_000_000, 800_000),
            rot_mdeg: 0,
            shape,
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures,
            pin_type: PinType::Passive,
            thermal_relief: true,
            fine_pitch: false,
        };

        let mk_comp = |refdes: &str, side: Layer, pos: Pt, pads: Vec<Pad>| Component {
            refdes: refdes.into(),
            footprint_name: "CUSTOM".into(),
            value: String::new(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side,
            pos,
            rot_mdeg: 0,
            locked: true,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::new(-2_000_000, -2_000_000, 2_000_000, 2_000_000),
            body: RectNm::new(-2_000_000, -2_000_000, 2_000_000, 2_000_000),
            pads,
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: Vec::new(),
            courtyard_extra: Vec::new(),
            thermal_vias: Vec::new(),
        };

        // Top component: pad 1 sealed (0x0 sentinel), pad 2 degenerate (0 width / 0 height), pad 3 normal
        let top_comp = mk_comp(
            "U1",
            Layer::Top,
            Pt::new(10_000_000, 10_000_000),
            vec![
                mk_pad("1", -2_000_000, PadShape::Rect, vec![RectNm::new(0, 0, 0, 0)]),
                mk_pad(
                    "2",
                    0,
                    PadShape::Circle,
                    vec![
                        RectNm::new(0, -100_000, 0, 100_000),
                        RectNm::new(-100_000, 0, 100_000, 0),
                    ],
                ),
                mk_pad(
                    "3",
                    2_000_000,
                    PadShape::Rect,
                    vec![RectNm::from_center_size(Pt::new(0, 0), 900_000, 700_000)],
                ),
            ],
        );
        // Bottom component: ONLY sealed pad (0x0 sentinel) -> .GBP must emit zero %ADD and zero D03*
        let bot_comp = mk_comp(
            "U2",
            Layer::Bottom,
            Pt::new(10_000_000, 10_000_000),
            vec![mk_pad(
                "1",
                -1_000_000,
                PadShape::Rect,
                vec![RectNm::new(0, 0, 0, 0)],
            )],
        );

        let comps = Arc::make_mut(&mut st.components);
        comps.insert("U1".into(), top_comp);
        comps.insert("U2".into(), bot_comp);

        let files = export_gerber_set(&st, "board").expect("export_gerber_set");
        let gtp = &files
            .iter()
            .find(|(name, _)| name == "board.GTP")
            .expect("missing .GTP")
            .1;
        let gbp = &files
            .iter()
            .find(|(name, _)| name == "board.GBP")
            .expect("missing .GBP")
            .1;

        assert!(
            !gtp.contains("0.0000"),
            "sealed/degenerate paste aperture must NOT emit 0.0000 aperture in .GTP:\n{gtp}"
        );
        assert!(
            gtp.contains("%ADD10R,0.9000X0.7000*%"),
            "normal pad must still emit its paste aperture in .GTP:\n{gtp}"
        );
        assert_eq!(
            gtp.matches("D03*").count(),
            1,
            "only the normal pad should flash in .GTP:\n{gtp}"
        );
        assert!(
            gtp.contains("X12000000Y10000000D03*"),
            "normal pad flash coordinate missing in .GTP:\n{gtp}"
        );

        assert!(
            !gbp.contains("%ADD"),
            "sealed-only bottom pads must emit zero aperture definitions in .GBP:\n{gbp}"
        );
        assert!(
            !gbp.contains("D03*"),
            "sealed-only bottom pads must emit zero flashes in .GBP:\n{gbp}"
        );
        assert!(
            !gbp.contains("0.0000"),
            "sealed-only bottom pads must NOT emit 0.0000 aperture in .GBP:\n{gbp}"
        );
    }

    #[test]
    fn test_gerber_generation_software_uses_cargo_pkg_version() {
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        st.outline = Some(Arc::new(BoardOutline::rect(
            20_000_000, 15_000_000, 1_600_000, 1,
        )));
        let gtl = export_copper(&st, Layer::Top);
        let expected = format!(
            "%TF.GenerationSoftware,Tracera,tracera,{}*%",
            env!("CARGO_PKG_VERSION")
        );
        assert!(
            gtl.contains(&expected),
            "Gerber header must embed CARGO_PKG_VERSION ({expected}):\n{gtl}"
        );
        assert!(
            !gtl.contains("%TF.GenerationSoftware,Tracera,tracera,0.1.0*%"),
            "Gerber header must not hardcode 0.1.0:\n{gtl}"
        );
    }
}
