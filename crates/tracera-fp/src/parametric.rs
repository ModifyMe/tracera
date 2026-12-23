//! Parametric IPC-7351 footprint generators with adaptive fine-pitch solder mask
//! clamping and staggered QFN thermal via paste-window protection (§5.1).

use std::collections::{BTreeMap, BTreeSet};

use tracera_core::{
    norm_mdeg, Component, CoreError, DesignRules, HoleType, Layer, LocalThermalVia, MountType,
    OrientedRoundRect, Pad, PadShape, PinType, Pt, RectNm, SilkPrimitive, MAX_PADS,
    MAX_THERMAL_VIAS_PER_PART, NM_PER_MM, NM_PER_UM,
};

pub(crate) const SILK_W: i64 = 150 * NM_PER_UM; // 0.15 mm
pub(crate) const CRTYD_MARGIN: i64 = 250 * NM_PER_UM; // 0.25 mm IPC nominal

pub(crate) fn smd_pad(id: impl Into<String>, pos: Pt, w: i64, h: i64, fine_pitch: bool) -> Pad {
    let r = (w.min(h) / 5).min(120_000);
    Pad {
        id: id.into(),
        pos,
        size: (w, h),
        rot_mdeg: 0,
        shape: PadShape::RoundedRect { radius_nm: r },
        hole_type: HoleType::None,
        drill_nm: 0,
        slot_nm: None,
        mask_expansion_nm: None,
        paste_apertures: vec![RectNm::from_center_size(Pt::new(0, 0), w, h)],
        pin_type: PinType::Passive,
        thermal_relief: true,
        fine_pitch,
    }
}

pub(crate) fn tht_pad(id: impl Into<String>, pos: Pt, od: i64, drill: i64, square: bool) -> Pad {
    Pad {
        id: id.into(),
        pos,
        size: (od, od),
        rot_mdeg: 0,
        shape: if square {
            PadShape::Rect
        } else {
            PadShape::Circle
        },
        hole_type: HoleType::Pth,
        drill_nm: drill,
        slot_nm: None,
        mask_expansion_nm: None,
        paste_apertures: Vec::new(), // THT never gets solder paste
        pin_type: PinType::Passive,
        thermal_relief: true,
        fine_pitch: false,
    }
}

/// Exact axis-aligned local bounding box of a pad (honoring pad rotation).
pub(crate) fn pad_local_bbox(p: &Pad) -> RectNm {
    let rot = norm_mdeg(p.rot_mdeg);
    if rot == 0 || rot == 180_000 {
        RectNm::from_center_size(p.pos, p.size.0, p.size.1)
    } else if rot == 90_000 || rot == 270_000 {
        RectNm::from_center_size(p.pos, p.size.1, p.size.0)
    } else {
        OrientedRoundRect::new(p.pos, p.size.0, p.size.1, 0, rot).bbox()
    }
}

/// Mark `fine_pitch = true` on any copper SMD pad whose center-to-center distance
/// to another copper pad is strictly `< 0.8 mm` (pure `i128` exact check).
pub(crate) fn auto_detect_fine_pitch(pads: &mut [Pad]) {
    const THRESH_SQ: i128 = 800_000_i128 * 800_000_i128;
    let n = pads.len();
    for i in 0..n {
        if !pads[i].has_copper() || pads[i].hole_type != HoleType::None {
            continue;
        }
        let pi = pads[i].pos;
        let mut is_fine = false;
        for (j, pj) in pads.iter().enumerate() {
            if i == j || !pj.has_copper() {
                continue;
            }
            let dx = (pi.x - pj.pos.x) as i128;
            let dy = (pi.y - pj.pos.y) as i128;
            if dx * dx + dy * dy < THRESH_SQ {
                is_fine = true;
                break;
            }
        }
        if is_fine {
            pads[i].fine_pitch = true;
        }
    }
}

/// Bounding box covering all silkscreen ink primitives (including stroke width / radius).
pub(crate) fn silk_bbox(silk: &[SilkPrimitive]) -> Option<RectNm> {
    let mut acc: Option<RectNm> = None;
    for sp in silk {
        let r = match *sp {
            SilkPrimitive::Line { a, b, width_nm } => {
                let hw = width_nm / 2;
                RectNm::new(
                    a.x.min(b.x) - hw,
                    a.y.min(b.y) - hw,
                    a.x.max(b.x) + hw,
                    a.y.max(b.y) + hw,
                )
            }
            SilkPrimitive::Circle {
                center,
                radius_nm,
                width_nm,
                filled,
            } => {
                let rad = if filled {
                    radius_nm
                } else {
                    radius_nm + width_nm / 2
                };
                RectNm::new(
                    center.x - rad,
                    center.y - rad,
                    center.x + rad,
                    center.y + rad,
                )
            }
        };
        acc = Some(match acc {
            None => r,
            Some(prev) => prev.union(&r),
        });
    }
    acc
}

/// Apply adaptive fine-pitch solder mask expansion clamping across all SMD copper pads.
pub fn apply_adaptive_mask_clamping(pads: &mut [Pad], rules: &DesignRules) {
    let n = pads.len();
    for i in 0..n {
        if !pads[i].has_copper() || pads[i].hole_type != HoleType::None {
            continue;
        }
        let mut min_gap = i64::MAX;
        let ri = pad_local_bbox(&pads[i]);
        #[allow(clippy::needless_range_loop)]
        for j in 0..n {
            if i == j || !pads[j].has_copper() {
                continue;
            }
            let rj = pad_local_bbox(&pads[j]);
            let gx = (ri.min_x - rj.max_x).max(rj.min_x - ri.max_x).max(0);
            let gy = (ri.min_y - rj.max_y).max(rj.min_y - ri.max_y).max(0);
            let gap = if gx == 0 && gy == 0 {
                0
            } else if gx == 0 {
                gy
            } else if gy == 0 {
                gx
            } else {
                ((gx as f64).hypot(gy as f64)).round() as i64
            };
            if gap < min_gap {
                min_gap = gap;
            }
        }
        if min_gap < i64::MAX {
            let clamped = rules.clamped_mask_expansion(min_gap);
            if clamped < rules.mask_expansion_nm
                && pads[i].mask_expansion_nm.is_none_or(|e| e > clamped)
            {
                pads[i].mask_expansion_nm = Some(clamped);
            }
        }
    }
}

pub(crate) fn compute_courtyard(pads: &[Pad], body: RectNm) -> RectNm {
    let mut b = body;
    for p in pads {
        let pr = pad_local_bbox(p);
        b = b.union(&pr);
    }
    b.expand(CRTYD_MARGIN)
}

pub(crate) fn rect_outline_silk(r: RectNm) -> Vec<SilkPrimitive> {
    let p0 = Pt::new(r.min_x, r.min_y);
    let p1 = Pt::new(r.max_x, r.min_y);
    let p2 = Pt::new(r.max_x, r.max_y);
    let p3 = Pt::new(r.min_x, r.max_y);
    vec![
        SilkPrimitive::Line { a: p0, b: p1, width_nm: SILK_W },
        SilkPrimitive::Line { a: p1, b: p2, width_nm: SILK_W },
        SilkPrimitive::Line { a: p2, b: p3, width_nm: SILK_W },
        SilkPrimitive::Line { a: p3, b: p0, width_nm: SILK_W },
    ]
}

pub(crate) fn base_component(
    footprint_name: impl Into<String>,
    value: impl Into<String>,
    mount_type: MountType,
    body: RectNm,
    mut pads: Vec<Pad>,
    silk: Vec<SilkPrimitive>,
    rules: &DesignRules,
) -> Component {
    apply_adaptive_mask_clamping(&mut pads, rules);
    let courtyard = compute_courtyard(&pads, body);
    Component {
        refdes: String::new(),
        footprint_name: footprint_name.into(),
        value: value.into(),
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
        pin_aliases: BTreeMap::new(),
        nc_pads: BTreeSet::new(),
        internal_groups: Vec::new(),
        waived_checks: std::collections::BTreeSet::new(),
        silk,
        courtyard_extra: Vec::new(),
        thermal_vias: Vec::new(),
    }
}

/// 2-pin SMD chip passive (res, cap, ind, led, diode).
/// Polarized kinds: `led`/`diode` expose `.A` (1) / `.K` (2) with cathode bar on +X;
/// `cap` also exposes `.P` (1) / `.N` (2).
pub fn smd_chip(
    kind: &str,
    pkg: &str,
    value: &str,
    rules: &DesignRules,
) -> Result<Component, CoreError> {
    let (pad_w, pad_h, span, body_w, body_h) = match pkg {
        "0402" => (550_000, 600_000, 1_000_000, 1_000_000, 500_000),
        "0603" => (850_000, 950_000, 1_600_000, 1_600_000, 800_000),
        "0805" => (1_000_000, 1_400_000, 1_950_000, 2_000_000, 1_250_000),
        "1206" => (1_150_000, 1_750_000, 3_050_000, 3_200_000, 1_600_000),
        "1210" => (1_150_000, 2_650_000, 3_050_000, 3_200_000, 2_500_000),
        "2512" => (1_300_000, 3_200_000, 5_900_000, 6_300_000, 3_200_000),
        "SOD-123" | "sod123" => (1_000_000, 1_200_000, 3_250_000, 2_700_000, 1_600_000),
        other => {
            return Err(CoreError::fmt(format_args!(
                "unknown 2-pin SMD package '{}' (expected 0402|0603|0805|1206|1210|2512|SOD-123)",
                other
            )))
        }
    };
    let hx = span / 2;
    let p1 = smd_pad("1", Pt::new(-hx, 0), pad_w, pad_h, false);
    let p2 = smd_pad("2", Pt::new(hx, 0), pad_w, pad_h, false);
    let body = RectNm::from_center_size(Pt::new(0, 0), body_w, body_h);

    // Top & bottom silk lines cleanly outside pad mask openings (>= 0.160 mm silk-to-mask)
    let silk_y = (pad_h / 2).max(body_h / 2) + 285_000;
    let silk_x = (span - pad_w) / 2 - 100_000;
    let mut silk = Vec::new();
    if silk_x > 100_000 {
        silk.push(SilkPrimitive::Line {
            a: Pt::new(-silk_x, silk_y),
            b: Pt::new(silk_x, silk_y),
            width_nm: SILK_W,
        });
        silk.push(SilkPrimitive::Line {
            a: Pt::new(-silk_x, -silk_y),
            b: Pt::new(silk_x, -silk_y),
            width_nm: SILK_W,
        });
    }
    // Exterior cathode bar on +X side for LEDs / diodes
    let is_diode = matches!(kind, "led" | "diode");
    let bar_x = hx + pad_w / 2 + 300_000;
    if is_diode {
        silk.push(SilkPrimitive::Line {
            a: Pt::new(bar_x, -silk_y),
            b: Pt::new(bar_x, silk_y),
            width_nm: SILK_W,
        });
    }

    let mut comp = base_component(
        format!("{}_{}", kind.to_uppercase(), pkg),
        value,
        MountType::Smd,
        body,
        vec![p1, p2],
        silk,
        rules,
    );
    // Keep top/bottom silk and diode cathode bar strictly inside courtyard
    comp.courtyard.min_y = comp.courtyard.min_y.min(-silk_y - SILK_W / 2);
    comp.courtyard.max_y = comp.courtyard.max_y.max(silk_y + SILK_W / 2);
    if is_diode {
        comp.courtyard.max_x = comp.courtyard.max_x.max(bar_x + SILK_W / 2);
    }
    if is_diode {
        comp.cpl_rot_offset_mdeg = 180_000;
        comp.pin_aliases.insert("A".into(), vec!["1".into()]);
        comp.pin_aliases.insert("K".into(), vec!["2".into()]);
    } else if kind == "cap" {
        comp.pin_aliases.insert("P".into(), vec!["1".into()]);
        comp.pin_aliases.insert("N".into(), vec!["2".into()]);
    }
    Ok(comp)
}

/// SOT-23 (3, 5, or 6 pins).
pub fn sot23(pins: usize, rules: &DesignRules) -> Result<Component, CoreError> {
    if !matches!(pins, 3 | 5 | 6) {
        return Err(CoreError::from_str("sot23 supports 3, 5, or 6 pins"));
    }
    let pitch = 950_000;
    let pad_w = 600_000;
    let pad_h = 1_100_000;
    let row_y = 1_100_000;
    let body = RectNm::from_center_size(Pt::new(0, 0), 2_900_000, 1_600_000);
    let mut pads = Vec::new();
    match pins {
        3 => {
            pads.push(smd_pad("1", Pt::new(-pitch, -row_y), pad_w, pad_h, false));
            pads.push(smd_pad("2", Pt::new(pitch, -row_y), pad_w, pad_h, false));
            pads.push(smd_pad("3", Pt::new(0, row_y), pad_w, pad_h, false));
        }
        5 => {
            pads.push(smd_pad("1", Pt::new(-pitch, -row_y), pad_w, pad_h, false));
            pads.push(smd_pad("2", Pt::new(0, -row_y), pad_w, pad_h, false));
            pads.push(smd_pad("3", Pt::new(pitch, -row_y), pad_w, pad_h, false));
            pads.push(smd_pad("4", Pt::new(pitch, row_y), pad_w, pad_h, false));
            pads.push(smd_pad("5", Pt::new(-pitch, row_y), pad_w, pad_h, false));
        }
        6 => {
            pads.push(smd_pad("1", Pt::new(-pitch, -row_y), pad_w, pad_h, false));
            pads.push(smd_pad("2", Pt::new(0, -row_y), pad_w, pad_h, false));
            pads.push(smd_pad("3", Pt::new(pitch, -row_y), pad_w, pad_h, false));
            pads.push(smd_pad("4", Pt::new(pitch, row_y), pad_w, pad_h, false));
            pads.push(smd_pad("5", Pt::new(0, row_y), pad_w, pad_h, false));
            pads.push(smd_pad("6", Pt::new(-pitch, row_y), pad_w, pad_h, false));
        }
        _ => unreachable!(),
    }
    let pin1_x = -pitch - 735_000;
    let pin1_r = 150_000;
    let mut silk = vec![SilkPrimitive::Circle {
        center: Pt::new(pin1_x, -row_y),
        radius_nm: pin1_r,
        width_nm: SILK_W,
        filled: true,
    }];
    silk.push(SilkPrimitive::Line {
        a: Pt::new(-1_540_000, -465_000),
        b: Pt::new(-1_540_000, 465_000),
        width_nm: SILK_W,
    });
    silk.push(SilkPrimitive::Line {
        a: Pt::new(1_540_000, -465_000),
        b: Pt::new(1_540_000, 465_000),
        width_nm: SILK_W,
    });
    let mut comp = base_component(
        format!("SOT-23-{}", pins),
        "",
        MountType::Smd,
        body,
        pads,
        silk,
        rules,
    );
    comp.courtyard.min_x = comp.courtyard.min_x.min(pin1_x - pin1_r);
    if pins == 3 {
        // Standard SOT-23-3 MOSFET pinout (AO3400, 2N7002, BSS138): 1=G, 2=S, 3=D
        comp.pin_aliases.insert("G".into(), vec!["1".into()]);
        comp.pin_aliases.insert("GATE".into(), vec!["1".into()]);
        comp.pin_aliases.insert("S".into(), vec!["2".into()]);
        comp.pin_aliases.insert("SOURCE".into(), vec!["2".into()]);
        comp.pin_aliases.insert("D".into(), vec!["3".into()]);
        comp.pin_aliases.insert("DRAIN".into(), vec!["3".into()]);
    }
    Ok(comp)
}

/// SOT-223 (4-pin voltage regulator package: 3 leads south, 1 wide tab north).
pub fn sot223(rules: &DesignRules) -> Component {
    let pitch = 2_300_000;
    let body = RectNm::from_center_size(Pt::new(0, 0), 6_500_000, 3_500_000);
    let pads = vec![
        smd_pad("1", Pt::new(-pitch, -3_150_000), 1_100_000, 1_600_000, false),
        smd_pad("2", Pt::new(0, -3_150_000), 1_100_000, 1_600_000, false),
        smd_pad("3", Pt::new(pitch, -3_150_000), 1_100_000, 1_600_000, false),
        smd_pad("4", Pt::new(0, 3_150_000), 3_300_000, 1_600_000, false),
    ];
    let mut silk = rect_outline_silk(RectNm::from_center_size(Pt::new(0, 0), 6_700_000, 3_700_000));
    silk.push(SilkPrimitive::Circle {
        center: Pt::new(-pitch - 1_050_000, -3_150_000),
        radius_nm: 200_000,
        width_nm: SILK_W,
        filled: true,
    });
    base_component("SOT-223", "", MountType::Smd, body, pads, silk, rules)
}

/// Dual-row gull-wing IC: SOIC (default pitch=1.27, body_w=3.9), SSOP, TSSOP.
pub fn gullwing_ic(
    family: &str,
    pins: usize,
    pitch_nm: i64,
    body_w_nm: i64,
    rules: &DesignRules,
) -> Result<Component, CoreError> {
    if pins < 4 || !pins.is_multiple_of(2) || pins > 128 {
        return Err(CoreError::fmt(format_args!(
            "{} pin count must be even in 4..=128 (got {})",
            family, pins
        )));
    }
    if pitch_nm <= 200_000 || body_w_nm <= 1_000_000 {
        return Err(CoreError::from_str("invalid pitch or body_w"));
    }
    let half = pins / 2;
    let fine = pitch_nm < 800_000;
    let pad_h = ((pitch_nm as f64 * 0.52).round() as i64).clamp(240_000, 650_000);
    let pad_w = if fine { 1_350_000 } else { 1_550_000 };
    let pad_x = body_w_nm / 2 + 750_000;
    let body_h = ((half as i64 - 1) * pitch_nm) + pitch_nm + 400_000;
    let body = RectNm::from_center_size(Pt::new(0, 0), body_w_nm, body_h);

    let y_top = ((half as i64 - 1) * pitch_nm) / 2;
    let mut pads = Vec::with_capacity(pins);
    for i in 0..half {
        let y = y_top - (i as i64) * pitch_nm;
        pads.push(smd_pad((i + 1).to_string(), Pt::new(-pad_x, y), pad_w, pad_h, fine));
    }
    for i in 0..half {
        let y = -y_top + (i as i64) * pitch_nm;
        pads.push(smd_pad(
            (half + i + 1).to_string(),
            Pt::new(pad_x, y),
            pad_w,
            pad_h,
            fine,
        ));
    }
    let mut silk = vec![
        SilkPrimitive::Line {
            a: Pt::new(-body_w_nm / 2, body_h / 2),
            b: Pt::new(body_w_nm / 2, body_h / 2),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-body_w_nm / 2, -body_h / 2),
            b: Pt::new(body_w_nm / 2, -body_h / 2),
            width_nm: SILK_W,
        },
        SilkPrimitive::Circle {
            center: Pt::new(-pad_x - pad_w / 2 - 400_000, y_top),
            radius_nm: 180_000,
            width_nm: SILK_W,
            filled: true,
        },
    ];
    let _ = &mut silk;
    Ok(base_component(
        format!("{}-{}", family.to_uppercase(), pins),
        "",
        MountType::Smd,
        body,
        pads,
        silk,
        rules,
    ))
}

/// QFN / DFN leadless IC with optional exposed thermal pad (epad) and segmented 65% paste windows.
pub fn qfn(
    pins: usize,
    pitch_nm: i64,
    body_nm: i64,
    epad_nm: i64,
    rules: &DesignRules,
) -> Result<Component, CoreError> {
    if pins < 4 || !pins.is_multiple_of(4) || pins > 128 {
        return Err(CoreError::fmt(format_args!(
            "qfn pin count must be a multiple of 4 in 4..=128 (got {})",
            pins
        )));
    }
    if pitch_nm <= 200_000 || body_nm <= 1_000_000 {
        return Err(CoreError::from_str("invalid qfn pitch or body"));
    }
    if epad_nm < 0 || (epad_nm > 0 && epad_nm > body_nm - 700_000 - 2 * rules.min_clearance_nm) {
        return Err(CoreError::new(
            "invalid qfn epad size (must leave >= min_clearance to inner pads)",
        ));
    }
    let per_side = pins / 4;
    let fine = pitch_nm < 800_000;
    let pad_w = ((pitch_nm as f64 * 0.52).round() as i64).clamp(220_000, 400_000);
    // Explicit 0.72 mm pad length on 3x3 QFN-16 so inner pad edge sits >= 0.35 mm from 1.6 mm epad (§5.1)
    let pad_len = 720_000;
    let pad_center_r = body_nm / 2 + 10_000; // inner edge at body/2 - 0.35 mm, outer at body/2 + 0.37 mm
    let span_half = ((per_side as i64 - 1) * pitch_nm) / 2;
    if span_half + pad_w / 2 >= pad_center_r - pad_len / 2 - rules.min_clearance_nm {
        return Err(CoreError::fmt(format_args!(
            "qfn {} pins at {} nm pitch cannot fit inside {} nm body without corner pad clearance violation",
            pins, pitch_nm, body_nm
        )));
    }

    let mut pads = Vec::with_capacity(pins + usize::from(epad_nm > 0));
    let mut num = 1usize;
    // West side (top to bottom)
    for i in 0..per_side {
        let y = span_half - (i as i64) * pitch_nm;
        pads.push(smd_pad(
            num.to_string(),
            Pt::new(-pad_center_r, y),
            pad_len,
            pad_w,
            fine,
        ));
        num += 1;
    }
    // South side (left to right)
    for i in 0..per_side {
        let x = -span_half + (i as i64) * pitch_nm;
        pads.push(smd_pad(
            num.to_string(),
            Pt::new(x, -pad_center_r),
            pad_w,
            pad_len,
            fine,
        ));
        num += 1;
    }
    // East side (bottom to top)
    for i in 0..per_side {
        let y = -span_half + (i as i64) * pitch_nm;
        pads.push(smd_pad(
            num.to_string(),
            Pt::new(pad_center_r, y),
            pad_len,
            pad_w,
            fine,
        ));
        num += 1;
    }
    // North side (right to left)
    for i in 0..per_side {
        let x = span_half - (i as i64) * pitch_nm;
        pads.push(smd_pad(
            num.to_string(),
            Pt::new(x, pad_center_r),
            pad_w,
            pad_len,
            fine,
        ));
        num += 1;
    }

    if epad_nm > 0 {
        let mut ep = smd_pad("epad", Pt::new(0, 0), epad_nm, epad_nm, false);
        ep.shape = PadShape::Rect;
        ep.thermal_relief = false; // Solid connection on QFN ePad
        ep.paste_apertures = segmented_epad_paste(epad_nm, &[]);
        pads.push(ep);
    }

    let body = RectNm::from_center_size(Pt::new(0, 0), body_nm, body_nm);
    let corner_r = body_nm / 2 + 120_000;
    let tick = 250_000;
    let silk = vec![
        // Pin-1 exterior dot at NW corner (>= 0.160 mm clear of Pad 1 mask)
        SilkPrimitive::Circle {
            center: Pt::new(-pad_center_r - pad_len / 2 - 350_000, span_half + 380_000),
            radius_nm: 160_000,
            width_nm: SILK_W,
            filled: true,
        },
        // Corner L-ticks clear of pads
        SilkPrimitive::Line {
            a: Pt::new(corner_r - tick, corner_r),
            b: Pt::new(corner_r, corner_r),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(corner_r, corner_r),
            b: Pt::new(corner_r, corner_r - tick),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(corner_r - tick, -corner_r),
            b: Pt::new(corner_r, -corner_r),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(corner_r, -corner_r),
            b: Pt::new(corner_r, -corner_r + tick),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-corner_r + tick, -corner_r),
            b: Pt::new(-corner_r, -corner_r),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-corner_r, -corner_r),
            b: Pt::new(-corner_r, -corner_r + tick),
            width_nm: SILK_W,
        },
    ];
    let mut comp = base_component(
        format!("QFN-{}", pins),
        "",
        MountType::Smd,
        body,
        pads,
        silk,
        rules,
    );
    if epad_nm > 0 {
        comp.pin_aliases.insert("EPAD".into(), vec!["epad".into()]);
    }
    Ok(comp)
}

/// True 2-sided DFN leadless IC (DFN-6, DFN-8, DFN-10, DFN-12, etc.) with optional exposed
/// thermal pad (epad) and segmented paste windows.
/// Standard JEDEC CCW numbering: West side 1..=pins/2 (top to bottom), East side pins/2+1..=pins (bottom to top).
pub fn dfn(
    pins: usize,
    pitch_nm: i64,
    body_w_nm: i64,
    body_h_nm: i64,
    epad_w_nm: i64,
    epad_h_nm: i64,
    rules: &DesignRules,
) -> Result<Component, CoreError> {
    if pins < 2 || !pins.is_multiple_of(2) || pins > 128 {
        return Err(CoreError::fmt(format_args!(
            "dfn pin count must be even in 2..=128 (got {})",
            pins
        )));
    }
    if pitch_nm <= 200_000 || body_w_nm <= 500_000 || body_h_nm <= 500_000 {
        return Err(CoreError::from_str("invalid dfn pitch or body dimensions"));
    }
    if epad_w_nm < 0 || epad_h_nm < 0 || (epad_w_nm == 0) != (epad_h_nm == 0) {
        return Err(CoreError::new(
            "invalid dfn epad dimensions (both must be 0 or both > 0)",
        ));
    }
    if epad_w_nm > 0 && (epad_w_nm >= body_w_nm - 400_000 || epad_h_nm > body_h_nm) {
        return Err(CoreError::new(
            "invalid dfn epad size (epad_w must be < body_w - 0.4 mm and epad_h <= body_h)",
        ));
    }
    let half = pins / 2;
    let fine = pitch_nm < 800_000;
    let pad_w = ((pitch_nm as f64 * 0.52).round() as i64).clamp(200_000, 450_000);
    let pad_len = if body_w_nm < 2_000_000 { 550_000 } else { 720_000 };
    let default_center_x = body_w_nm / 2 + 10_000;
    let pad_center_x = if epad_w_nm > 0 {
        let min_inner = epad_w_nm / 2 + 250_000;
        default_center_x.max(min_inner + pad_len / 2)
    } else {
        default_center_x
    };
    let span_half = ((half as i64 - 1) * pitch_nm) / 2;

    let mut pads = Vec::with_capacity(pins + usize::from(epad_w_nm > 0));
    // West side: 1..=half top-to-bottom
    for i in 0..half {
        let y = span_half - (i as i64) * pitch_nm;
        pads.push(smd_pad(
            (i + 1).to_string(),
            Pt::new(-pad_center_x, y),
            pad_len,
            pad_w,
            fine,
        ));
    }
    // East side: half+1..=pins bottom-to-top (JEDEC CCW)
    for i in 0..half {
        let y = -span_half + (i as i64) * pitch_nm;
        pads.push(smd_pad(
            (half + i + 1).to_string(),
            Pt::new(pad_center_x, y),
            pad_len,
            pad_w,
            fine,
        ));
    }

    if epad_w_nm > 0 && epad_h_nm > 0 {
        let mut ep = smd_pad("epad", Pt::new(0, 0), epad_w_nm, epad_h_nm, false);
        ep.shape = PadShape::Rect;
        ep.thermal_relief = false;
        ep.paste_apertures = segmented_epad_paste_rect(epad_w_nm, epad_h_nm, &[]);
        pads.push(ep);
    }

    let body = RectNm::from_center_size(Pt::new(0, 0), body_w_nm, body_h_nm);
    let silk_y = (body_h_nm / 2 + 120_000)
        .max(span_half + pad_w / 2 + 285_000)
        .max(if epad_h_nm > 0 {
            epad_h_nm / 2 + 285_000
        } else {
            0
        });
    let silk_hx = body_w_nm / 2;
    let pin1_dot = Pt::new(
        -pad_center_x - pad_len / 2 - 380_000,
        span_half + pad_w / 2 + 280_000,
    );
    let silk = vec![
        SilkPrimitive::Line {
            a: Pt::new(-silk_hx, silk_y),
            b: Pt::new(silk_hx, silk_y),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-silk_hx, -silk_y),
            b: Pt::new(silk_hx, -silk_y),
            width_nm: SILK_W,
        },
        SilkPrimitive::Circle {
            center: pin1_dot,
            radius_nm: 160_000,
            width_nm: SILK_W,
            filled: true,
        },
    ];
    let mut comp = base_component(
        format!("DFN-{}", pins),
        "",
        MountType::Smd,
        body,
        pads,
        silk,
        rules,
    );
    comp.courtyard.min_y = comp.courtyard.min_y.min(-silk_y - SILK_W / 2);
    comp.courtyard.max_y = comp.courtyard.max_y.max(silk_y + SILK_W / 2);
    if epad_w_nm > 0 && epad_h_nm > 0 {
        comp.pin_aliases.insert("EPAD".into(), vec!["epad".into()]);
    }
    Ok(comp)
}

/// Check IPC-7525 stencil area ratio >= 0.66 for a 0.12 mm (5 mil) stencil:
/// `w * h / (2 * (w + h) * 120_000) >= 0.66`  <=>  `w * h * 100 >= 15_840_000 * (w + h)`.
fn meets_stencil_area_ratio(w: i64, h: i64) -> bool {
    if w <= 0 || h <= 0 {
        return false;
    }
    let lhs = (w as i128) * (h as i128) * 100;
    let rhs = 15_840_000_i128 * ((w as i128) + (h as i128));
    lhs >= rhs
}

/// Generate segmented paste windows (~50-65% coverage) staying >= 0.15 mm clear of every
/// thermal via drill while maintaining IPC-7525 stencil area ratio >= 0.66.
pub fn segmented_epad_paste(epad_nm: i64, via_drills: &[(Pt, i64)]) -> Vec<RectNm> {
    segmented_epad_paste_rect(epad_nm, epad_nm, via_drills)
}

/// Rectangular version of `segmented_epad_paste` supporting non-square DFN/QFN exposed pads
/// and arbitrary 1x1, 2x2, or NxM thermal via grids.
pub fn segmented_epad_paste_rect(
    epad_w_nm: i64,
    epad_h_nm: i64,
    via_drills: &[(Pt, i64)],
) -> Vec<RectNm> {
    let margin = 120_000_i64;
    let hx = epad_w_nm / 2 - margin;
    let hy = epad_h_nm / 2 - margin;
    if hx <= 150_000 || hy <= 150_000 {
        if via_drills.is_empty() && epad_w_nm > 0 && epad_h_nm > 0 {
            return vec![RectNm::from_center_size(
                Pt::new(0, 0),
                epad_w_nm * 4 / 5,
                epad_h_nm * 4 / 5,
            )];
        }
        return Vec::new();
    }

    // Fast path: no thermal vias -> standard 2x2 segmented windows
    if via_drills.is_empty() {
        let inner_gap = 120_000_i64;
        if hx - inner_gap < 150_000 || hy - inner_gap < 150_000 {
            return vec![RectNm::from_center_size(
                Pt::new(0, 0),
                epad_w_nm * 4 / 5,
                epad_h_nm * 4 / 5,
            )];
        }
        let mut windows = Vec::with_capacity(4);
        for sx in [-1_i64, 1] {
            for sy in [-1_i64, 1] {
                let x0 = sx * inner_gap;
                let x1 = sx * hx;
                let y0 = sy * inner_gap;
                let y1 = sy * hy;
                windows.push(RectNm::new(x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)));
            }
        }
        return windows;
    }

    // Fast path: single centered thermal via -> exact 4-corner quadrant windows
    if via_drills.len() == 1
        && via_drills[0].0.x.abs() < 100_000
        && via_drills[0].0.y.abs() < 100_000
    {
        let inner_gap = (via_drills[0].1 / 2 + 150_000).max(120_000);
        if hx - inner_gap < 150_000 || hy - inner_gap < 150_000 {
            return Vec::new();
        }
        let mut windows = Vec::with_capacity(4);
        for sx in [-1_i64, 1] {
            for sy in [-1_i64, 1] {
                let x0 = sx * inner_gap;
                let x1 = sx * hx;
                let y0 = sy * inner_gap;
                let y1 = sy * hy;
                windows.push(RectNm::new(x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)));
            }
        }
        return windows;
    }

    // General exact 2D grid subtraction for 2x2+ or off-center thermal via arrays.
    let usable = RectNm::new(-hx, -hy, hx, hy);
    let keepouts: Vec<RectNm> = via_drills
        .iter()
        .map(|&(vp, drill)| {
            let r = drill / 2 + 150_000;
            RectNm::new(vp.x - r, vp.y - r, vp.x + r, vp.y + r)
        })
        .collect();

    let mut xs = vec![usable.min_x, usable.max_x];
    let mut ys = vec![usable.min_y, usable.max_y];
    for k in &keepouts {
        let kx0 = k.min_x.clamp(usable.min_x, usable.max_x);
        let kx1 = k.max_x.clamp(usable.min_x, usable.max_x);
        let ky0 = k.min_y.clamp(usable.min_y, usable.max_y);
        let ky1 = k.max_y.clamp(usable.min_y, usable.max_y);
        xs.push(kx0);
        xs.push(kx1);
        ys.push(ky0);
        ys.push(ky1);
    }
    tracera_core::compact_sort(&mut xs);
    xs.dedup();
    tracera_core::compact_sort(&mut ys);
    ys.dedup();

    let nx = xs.len().saturating_sub(1);
    let ny = ys.len().saturating_sub(1);
    if nx == 0 || ny == 0 {
        return Vec::new();
    }

    let mut base_free = vec![vec![true; nx]; ny];
    for iy in 0..ny {
        let cy = (ys[iy] + ys[iy + 1]) / 2;
        for ix in 0..nx {
            let cx = (xs[ix] + xs[ix + 1]) / 2;
            let blocked = keepouts
                .iter()
                .any(|k| cx > k.min_x && cx < k.max_x && cy > k.min_y && cy < k.max_y);
            if blocked {
                base_free[iy][ix] = false;
            }
        }
    }

    let extract = |min_side: i64| -> Vec<RectNm> {
        let mut free = base_free.clone();
        let mut out: Vec<RectNm> = Vec::new();
        loop {
            let mut best: Option<(i128, usize, usize, usize, usize, RectNm)> = None;
            for iy0 in 0..ny {
                for iy1 in (iy0 + 1)..=ny {
                    let h = ys[iy1] - ys[iy0];
                    if h < min_side {
                        continue;
                    }
                    // Find maximal contiguous all-free X runs spanning [iy0..iy1)
                    let mut ix0 = 0;
                    while ix0 < nx {
                        let col_ok = (iy0..iy1).all(|y| free[y][ix0]);
                        if !col_ok {
                            ix0 += 1;
                            continue;
                        }
                        let mut ix1 = ix0 + 1;
                        while ix1 < nx && (iy0..iy1).all(|y| free[y][ix1]) {
                            ix1 += 1;
                        }
                        let w = xs[ix1] - xs[ix0];
                        if w >= min_side && meets_stencil_area_ratio(w, h) {
                            let area = (w as i128) * (h as i128);
                            let rect = RectNm::new(xs[ix0], ys[iy0], xs[ix1], ys[iy1]);
                            let better = match best {
                                None => true,
                                Some((ba, _, _, _, _, br)) => {
                                    area > ba
                                        || (area == ba
                                            && (rect.min_x, rect.min_y, rect.max_x, rect.max_y)
                                                < (br.min_x, br.min_y, br.max_x, br.max_y))
                                }
                            };
                            if better {
                                best = Some((area, ix0, ix1, iy0, iy1, rect));
                            }
                        }
                        ix0 = ix1;
                    }
                }
            }
            let Some((_, ix0, ix1, iy0, iy1, rect)) = best else {
                break;
            };
            for row in free.iter_mut().take(iy1).skip(iy0) {
                for cell in row.iter_mut().take(ix1).skip(ix0) {
                    *cell = false;
                }
            }
            out.push(rect);
        }
        // Pull back shared edges between adjacent windows by 100 um for stencil web strength
        const WEB_GAP: i64 = 100_000;
        for i in 0..out.len() {
            for j in 0..i {
                let a = out[j];
                let mut b = out[i];
                let y_overlap = b.min_y < a.max_y && b.max_y > a.min_y;
                let x_overlap = b.min_x < a.max_x && b.max_x > a.min_x;
                if y_overlap && (b.max_x - a.min_x).abs() < WEB_GAP && b.min_x < a.min_x {
                    b.max_x = (a.min_x - WEB_GAP).min(b.max_x);
                } else if y_overlap && (a.max_x - b.min_x).abs() < WEB_GAP && b.max_x > a.max_x {
                    b.min_x = (a.max_x + WEB_GAP).max(b.min_x);
                } else if x_overlap && (b.max_y - a.min_y).abs() < WEB_GAP && b.min_y < a.min_y {
                    b.max_y = (a.min_y - WEB_GAP).min(b.max_y);
                } else if x_overlap && (a.max_y - b.min_y).abs() < WEB_GAP && b.max_y > a.max_y {
                    b.min_y = (a.max_y + WEB_GAP).max(b.min_y);
                }
                if b.width() >= min_side
                    && b.height() >= min_side
                    && meets_stencil_area_ratio(b.width(), b.height())
                {
                    out[i] = b;
                }
            }
        }
        out
    };

    // Prefer min side >= 0.35 mm (AR >= 0.73), fallback to >= 0.25 mm if AR >= 0.66
    let primary = extract(350_000);
    if !primary.is_empty() {
        primary
    } else {
        extract(250_000)
    }
}

/// Configure component-local QFN thermal vias with drill-to-drill validation,
/// paste-window staggering, and honest `tented_top = false, tented_bottom = true` (§5.1).
pub fn configure_thermal_vias(
    comp: &mut Component,
    rows: usize,
    cols: usize,
    drill_nm: i64,
    net: &str,
    rules: &DesignRules,
) -> Result<(), CoreError> {
    if rows == 0 || cols == 0 || rows.saturating_mul(cols) > MAX_THERMAL_VIAS_PER_PART {
        return Err(CoreError::fmt(format_args!(
            "thermal_vias grid ({}x{}) must be 1..={} total vias",
            rows, cols, MAX_THERMAL_VIAS_PER_PART
        )));
    }
    if drill_nm < rules.min_via_drill_nm {
        return Err(CoreError::fmt(format_args!(
            "thermal_vias drill {} nm < min_via_drill {} nm",
            drill_nm, rules.min_via_drill_nm
        )));
    }
    let od = rules.min_via_od_nm.max(drill_nm + 2 * rules.min_via_annular_nm);
    let ep_alias_id: Option<&str> = comp
        .pin_aliases
        .iter()
        .find(|(k, v)| k.eq_ignore_ascii_case("epad") && v.len() == 1)
        .map(|(_, v)| v[0].as_str());
    let ep_idx = comp
        .pads
        .iter()
        .position(|p| p.id == "epad" || ep_alias_id == Some(p.id.as_str()))
        .ok_or_else(|| {
            CoreError::fmt(format_args!(
                "thermal_vias requires a component with an 'epad' (only qfn/dfn with epad=... support it; remove | thermal_vias(...) on '{}')",
                comp.footprint_name
            ))
        })?;
    let ep_w = comp.pads[ep_idx].size.0;
    let ep_h = comp.pads[ep_idx].size.1;
    let min_pitch = drill_nm + rules.min_drill_to_drill_same_nm;

    let pitch_x = if cols > 1 {
        let avail = ep_w - od;
        let max_p = avail / (cols as i64 - 1);
        if max_p < min_pitch {
            return Err(CoreError::fmt(format_args!(
                "thermal_vias {}x{} cannot fit inside {} nm epad with >= {} nm pitch",
                rows, cols, ep_w, min_pitch
            )));
        }
        max_p.min(1_350_000_i64.max(min_pitch))
    } else {
        0
    };
    let pitch_y = if rows > 1 {
        let avail = ep_h - od;
        let max_p = avail / (rows as i64 - 1);
        if max_p < min_pitch {
            return Err(CoreError::fmt(format_args!(
                "thermal_vias {}x{} cannot fit inside {} nm epad with >= {} nm pitch",
                rows, cols, ep_h, min_pitch
            )));
        }
        max_p.min(1_350_000_i64.max(min_pitch))
    } else {
        0
    };
    if od > ep_w || od > ep_h {
        return Err(CoreError::from_str("thermal via outer diameter exceeds epad size"));
    }

    let ep_center = comp.pads[ep_idx].pos;
    let mut vias = Vec::with_capacity(rows * cols);
    let mut drills = Vec::with_capacity(rows * cols);
    let x0 = -((cols as i64 - 1) * pitch_x) / 2;
    let y0 = -((rows as i64 - 1) * pitch_y) / 2;
    for r in 0..rows {
        for c in 0..cols {
            let rel = Pt::new(x0 + (c as i64) * pitch_x, y0 + (r as i64) * pitch_y);
            drills.push((rel, drill_nm));
            vias.push(LocalThermalVia {
                local_pos: Pt::new(ep_center.x + rel.x, ep_center.y + rel.y),
                drill_nm,
                outer_dia_nm: od,
                net: net.to_string(),
                tented_top: false, // Honest mask state inside open ePad!
                tented_bottom: true,
            });
        }
    }
    comp.thermal_vias = vias;
    // Re-stagger paste windows clear of thermal via drills (honoring rectangular ePads)
    comp.pads[ep_idx].paste_apertures = segmented_epad_paste_rect(ep_w, ep_h, &drills);
    Ok(())
}

/// Pin header (rows x cols, default pitch=2.54 mm).
pub fn header(rows: usize, cols: usize, pitch_nm: i64, rules: &DesignRules) -> Result<Component, CoreError> {
    if rows == 0 || cols == 0 || rows.saturating_mul(cols) > 128 {
        return Err(CoreError::from_str("header rows/cols must be >= 1 and total <= 128"));
    }
    if pitch_nm < 1_000_000 {
        return Err(CoreError::from_str("header pitch must be >= 1.0 mm"));
    }
    let min_gap = rules.min_clearance_nm.max(300_000);
    let max_od = pitch_nm - min_gap;
    let min_annular = rules.min_tht_annular_nm;
    let nominal_drill = if pitch_nm >= 2_000_000 { 1_000_000 } else { 700_000 };
    let drill = if pitch_nm < 2_000_000 {
        nominal_drill.min(max_od - 2 * min_annular)
    } else {
        nominal_drill
    };
    if drill < rules.min_via_drill_nm {
        return Err(CoreError::fmt(format_args!(
            "header pitch {} nm cannot fit manufacturable drill >= {} nm with {} nm annular ring",
            pitch_nm, rules.min_via_drill_nm, min_annular
        )));
    }
    let od = (drill + 700_000).min(max_od);
    if od < drill + 2 * min_annular {
        return Err(CoreError::fmt(format_args!(
            "header pitch {} nm leaves insufficient annular ring (od={} nm, drill={} nm)",
            pitch_nm, od, drill
        )));
    }
    let x0 = -((cols as i64 - 1) * pitch_nm) / 2;
    let y0 = ((rows as i64 - 1) * pitch_nm) / 2;
    let mut pads = Vec::with_capacity(rows * cols);
    let mut n = 1usize;
    for r in 0..rows {
        for c in 0..cols {
            let pos = Pt::new(x0 + (c as i64) * pitch_nm, y0 - (r as i64) * pitch_nm);
            pads.push(tht_pad(n.to_string(), pos, od, drill, n == 1));
            n += 1;
        }
    }
    let bw = (cols as i64) * pitch_nm;
    let bh = (rows as i64) * pitch_nm;
    let body = RectNm::from_center_size(Pt::new(0, 0), bw, bh);
    let silk = rect_outline_silk(body);
    Ok(base_component(
        format!("Header_{}x{}", rows, cols),
        "",
        MountType::Tht,
        body,
        pads,
        silk,
        rules,
    ))
}

/// SMD Testpoint (no solder paste).
pub fn testpoint(dia_nm: i64, rules: &DesignRules) -> Result<Component, CoreError> {
    if !(400_000..=10 * NM_PER_MM).contains(&dia_nm) {
        return Err(CoreError::from_str("testpoint diameter must be 0.4..=10.0 mm"));
    }
    let mut p = smd_pad("1", Pt::new(0, 0), dia_nm, dia_nm, false);
    p.shape = PadShape::Circle;
    p.paste_apertures.clear();
    let body = RectNm::from_center_size(Pt::new(0, 0), dia_nm, dia_nm);
    let mask_exp = rules.mask_expansion_nm.max(0);
    let min_s2m = rules.min_silk_to_mask_nm.max(150_000);
    let silk_r = dia_nm / 2 + mask_exp + min_s2m + SILK_W / 2 + 200_000;
    let silk = vec![SilkPrimitive::Circle {
        center: Pt::new(0, 0),
        radius_nm: silk_r,
        width_nm: SILK_W,
        filled: false,
    }];
    let mut comp = base_component("TestPoint", "", MountType::Mech, body, vec![p], silk, rules);
    let cr = silk_r + SILK_W / 2;
    comp.courtyard = comp.courtyard.union(&RectNm::new(-cr, -cr, cr, cr));
    Ok(comp)
}

/// PCBA Optical Fiducial (1.0 mm bare copper, 2.0 mm solder mask opening, no paste).
pub fn fiducial(rules: &DesignRules) -> Component {
    let mut p = smd_pad("1", Pt::new(0, 0), 1_000_000, 1_000_000, false);
    p.shape = PadShape::Circle;
    p.mask_expansion_nm = Some(500_000); // 2.0 mm mask opening
    p.paste_apertures.clear();
    p.pin_type = PinType::Nc;
    let body = RectNm::from_center_size(Pt::new(0, 0), 2_000_000, 2_000_000);
    let mut c = base_component("Fiducial_1mm", "FID", MountType::Mech, body, vec![p], vec![], rules);
    c.nc_pads.insert("1".into());
    c
}

/// Standalone mounting hole (NPTH or PTH).
pub fn hole(dia_nm: i64, plated: bool, rules: &DesignRules) -> Result<Component, CoreError> {
    if !(300_000..=50 * NM_PER_MM).contains(&dia_nm) {
        return Err(CoreError::from_str("hole diameter must be 0.3..=50.0 mm"));
    }
    let (od, hole_type) = if plated {
        (dia_nm + 1_200_000, HoleType::Pth)
    } else {
        (dia_nm, HoleType::Npth)
    };
    let p = Pad {
        id: "1".into(),
        pos: Pt::new(0, 0),
        size: (od, od),
        rot_mdeg: 0,
        shape: PadShape::Circle,
        hole_type,
        drill_nm: dia_nm,
        slot_nm: None,
        mask_expansion_nm: None,
        paste_apertures: Vec::new(),
        pin_type: if plated { PinType::Passive } else { PinType::Nc },
        thermal_relief: true,
        fine_pitch: false,
    };
    let body = RectNm::from_center_size(Pt::new(0, 0), od, od);
    let mut c = base_component(
        format!("Hole_{}", if plated { "PTH" } else { "NPTH" }),
        "",
        MountType::Mech,
        body,
        vec![p],
        vec![],
        rules,
    );
    if !plated {
        c.nc_pads.insert("1".into());
    }
    Ok(c)
}

/// Specification for a single pad in [`custom_footprint`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CustomPadSpec {
    pub id: String,
    pub pos: Pt,
    pub size: (i64, i64),
    pub rot_mdeg: i32,
    pub shape: PadShape,
    pub hole_type: HoleType,
    pub drill_nm: i64,
    pub slot_nm: Option<(i64, i64)>,
}

/// Build an arbitrary custom inline footprint from pad specifications, optional body,
/// and optional silkscreen primitives.
///
/// Automatically computes `mount_type`, `body` (fallback to union of pad bboxes),
/// `courtyard` (union of body, pads, and silkscreen + 0.25 mm margin), `fine_pitch`
/// (`< 0.8 mm` pitch SMD pads), `apply_adaptive_mask_clamping`, and paste apertures
/// on SMD copper pads.
pub fn custom_footprint(
    name: &str,
    pads: Vec<CustomPadSpec>,
    body: Option<RectNm>,
    silk: Vec<SilkPrimitive>,
    rules: &DesignRules,
) -> Result<Component, CoreError> {
    if name.trim().is_empty() {
        return Err(CoreError::from_str("custom_footprint name must not be empty"));
    }
    if pads.is_empty() {
        return Err(CoreError::new(
            "custom_footprint requires at least one pad",
        ));
    }

    let mut seen_ids: BTreeSet<String> = BTreeSet::new();
    let mut built_pads: Vec<Pad> = Vec::with_capacity(pads.len());
    let mut nc_pads: BTreeSet<String> = BTreeSet::new();
    let mut has_pth = false;
    let mut has_smd_copper = false;

    for spec in pads {
        if spec.id.trim().is_empty() {
            return Err(CoreError::from_str("custom_footprint pad id must not be empty"));
        }
        if !seen_ids.insert(spec.id.clone()) {
            return Err(CoreError::fmt(format_args!(
                "custom_footprint duplicate pad id '{}'",
                spec.id
            )));
        }
        let rot = norm_mdeg(spec.rot_mdeg);
        let (w, h) = match spec.hole_type {
            HoleType::Npth => {
                let d = spec
                    .slot_nm
                    .map(|(sx, sy)| sx.max(sy))
                    .unwrap_or(spec.drill_nm);
                if d <= 0 {
                    return Err(CoreError::fmt(format_args!(
                        "NPTH pad '{}' requires drill_nm > 0 or slot_nm",
                        spec.id
                    )));
                }
                let sw = if spec.size.0 > 0 { spec.size.0 } else { d };
                let sh = if spec.size.1 > 0 { spec.size.1 } else { d };
                (sw, sh)
            }
            HoleType::Pth => {
                if spec.size.0 <= 0 || spec.size.1 <= 0 {
                    return Err(CoreError::fmt(format_args!(
                        "PTH pad '{}' requires positive copper size",
                        spec.id
                    )));
                }
                let has_hole = spec.drill_nm > 0
                    || spec.slot_nm.is_some_and(|(sx, sy)| sx > 0 && sy > 0);
                if !has_hole {
                    return Err(CoreError::fmt(format_args!(
                        "PTH pad '{}' requires drill_nm > 0 or valid slot_nm",
                        spec.id
                    )));
                }
                has_pth = true;
                spec.size
            }
            HoleType::None => {
                if spec.size.0 <= 0 || spec.size.1 <= 0 {
                    return Err(CoreError::fmt(format_args!(
                        "SMD pad '{}' requires positive copper size",
                        spec.id
                    )));
                }
                has_smd_copper = true;
                spec.size
            }
        };

        let paste_apertures = if spec.hole_type == HoleType::None {
            vec![RectNm::from_center_size(Pt::new(0, 0), w, h)]
        } else {
            Vec::new()
        };
        let pin_type = if spec.hole_type == HoleType::Npth {
            nc_pads.insert(spec.id.clone());
            PinType::Nc
        } else {
            PinType::Passive
        };
        let drill_nm = if spec.hole_type == HoleType::None {
            0
        } else if spec.drill_nm > 0 {
            spec.drill_nm
        } else if let Some((sx, sy)) = spec.slot_nm {
            sx.min(sy)
        } else {
            0
        };
        let slot_nm = if spec.hole_type == HoleType::None {
            None
        } else {
            spec.slot_nm.filter(|&(sx, sy)| sx > 0 && sy > 0)
        };

        built_pads.push(Pad {
            id: spec.id,
            pos: spec.pos,
            size: (w, h),
            rot_mdeg: rot,
            shape: spec.shape,
            hole_type: spec.hole_type,
            drill_nm,
            slot_nm,
            mask_expansion_nm: None,
            paste_apertures,
            pin_type,
            thermal_relief: spec.hole_type != HoleType::Npth,
            fine_pitch: false,
        });
    }

    auto_detect_fine_pitch(&mut built_pads);
    apply_adaptive_mask_clamping(&mut built_pads, rules);

    let mount_type = if has_smd_copper {
        MountType::Smd
    } else if has_pth {
        MountType::Tht
    } else {
        MountType::Mech
    };

    let mut pad_bb = pad_local_bbox(&built_pads[0]);
    for p in &built_pads[1..] {
        pad_bb = pad_bb.union(&pad_local_bbox(p));
    }
    let body_rect = body.unwrap_or(pad_bb);
    let mut courtyard = compute_courtyard(&built_pads, body_rect);
    if let Some(sbb) = silk_bbox(&silk) {
        courtyard = courtyard.union(&sbb);
    }

    Ok(Component {
        refdes: String::new(),
        footprint_name: name.to_string(),
        value: String::new(),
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
        body: body_rect,
        pads: built_pads,
        pin_aliases: BTreeMap::new(),
        nc_pads,
        internal_groups: Vec::new(),
        waived_checks: std::collections::BTreeSet::new(),
        silk,
        courtyard_extra: Vec::new(),
        thermal_vias: Vec::new(),
    })
}

/// 4-sided gull-wing MCU package (LQFP-32, LQFP-48, LQFP-64, LQFP-100, etc.).
/// Standard JEDEC CCW numbering starting at West-top (Pin 1):
/// West (top->bottom), South (left->right), East (bottom->top), North (right->left).
/// Pin-1 exterior dot and inset body outline clear of all pad masks by >= 0.16 mm.
pub fn lqfp(
    pins: usize,
    pitch_nm: i64,
    body_nm: i64,
    rules: &DesignRules,
) -> Result<Component, CoreError> {
    if pins < 16 || !pins.is_multiple_of(4) || pins > 256 {
        return Err(CoreError::fmt(format_args!(
            "lqfp pin count must be a multiple of 4 in 16..=256 (got {})",
            pins
        )));
    }
    if !(300_000..=1_500_000).contains(&pitch_nm) || body_nm < 3_000_000 {
        return Err(CoreError::new(
            "invalid lqfp pitch (0.3..=1.5 mm) or body (>= 3.0 mm)",
        ));
    }

    let per_side = pins / 4;
    let fine = pitch_nm < 800_000;
    let pad_w = ((pitch_nm as f64 * 0.56).round() as i64).clamp(220_000, 500_000);
    let pad_len = 1_500_000_i64; // 1.50 mm IPC-7351B nominal gull-wing pad
    let span_half = ((per_side as i64 - 1) * pitch_nm) / 2;
    if span_half + pad_w / 2 >= body_nm / 2 - 150_000 {
        return Err(CoreError::fmt(format_args!(
            "lqfp-{} pitch {} nm does not fit inside {} nm body",
            pins, pitch_nm, body_nm
        )));
    }

    // Inner pad heel sits +0.05 mm outside body edge; outer toe at body/2 + 1.55 mm.
    let pad_center_r = body_nm / 2 + 800_000;

    let mut pads = Vec::with_capacity(pins);
    let mut num = 1usize;
    // West side (top to bottom)
    for i in 0..per_side {
        let y = span_half - (i as i64) * pitch_nm;
        pads.push(smd_pad(
            num.to_string(),
            Pt::new(-pad_center_r, y),
            pad_len,
            pad_w,
            fine,
        ));
        num += 1;
    }
    // South side (left to right)
    for i in 0..per_side {
        let x = -span_half + (i as i64) * pitch_nm;
        pads.push(smd_pad(
            num.to_string(),
            Pt::new(x, -pad_center_r),
            pad_w,
            pad_len,
            fine,
        ));
        num += 1;
    }
    // East side (bottom to top)
    for i in 0..per_side {
        let y = -span_half + (i as i64) * pitch_nm;
        pads.push(smd_pad(
            num.to_string(),
            Pt::new(pad_center_r, y),
            pad_len,
            pad_w,
            fine,
        ));
        num += 1;
    }
    // North side (right to left)
    for i in 0..per_side {
        let x = span_half - (i as i64) * pitch_nm;
        pads.push(smd_pad(
            num.to_string(),
            Pt::new(x, pad_center_r),
            pad_w,
            pad_len,
            fine,
        ));
        num += 1;
    }

    let body = RectNm::from_center_size(Pt::new(0, 0), body_nm, body_nm);
    // Inset body outline stays >= 0.185 mm clear of every pad mask (pad inner mask edge >= body/2)
    let r_silk = body_nm / 2 - 260_000;
    let chamfer = 600_000_i64.min(r_silk / 2);
    // Exterior Pin-1 dot in NW corner (>= 0.250 mm clear of Pad 1 & Pad N masks)
    let pin1_dot = Pt::new(-pad_center_r, span_half + pad_w / 2 + 500_000);
    let pin1_r = 200_000_i64;
    let silk = vec![
        // Chamfered NW corner outline
        SilkPrimitive::Line {
            a: Pt::new(-r_silk, r_silk - chamfer),
            b: Pt::new(-r_silk + chamfer, r_silk),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-r_silk + chamfer, r_silk),
            b: Pt::new(r_silk, r_silk),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(r_silk, r_silk),
            b: Pt::new(r_silk, -r_silk),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(r_silk, -r_silk),
            b: Pt::new(-r_silk, -r_silk),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-r_silk, -r_silk),
            b: Pt::new(-r_silk, r_silk - chamfer),
            width_nm: SILK_W,
        },
        SilkPrimitive::Circle {
            center: pin1_dot,
            radius_nm: pin1_r,
            width_nm: SILK_W,
            filled: true,
        },
    ];

    let mut comp = base_component(
        format!("LQFP-{}", pins),
        "",
        MountType::Smd,
        body,
        pads,
        silk,
        rules,
    );
    if let Some(sbb) = silk_bbox(&comp.silk) {
        comp.courtyard = comp.courtyard.union(&sbb);
    }
    Ok(comp)
}

/// TO-252 / DPAK power package: large north thermal tab (`2` / `TAB`) + 2 south front leads (`1`, `3`).
/// Silkscreen body outline and Pin-1 dot clear of all pad masks by >= 0.16 mm.
pub fn dpak(rules: &DesignRules) -> Component {
    let body = RectNm::from_center_size(Pt::new(0, 0), 6_600_000, 6_100_000);

    // Front leads (pitch 4.572 mm = 2 * 2.286 mm)
    let p1 = smd_pad("1", Pt::new(-2_286_000, -4_000_000), 1_600_000, 3_000_000, false);
    let mut p2 = smd_pad("2", Pt::new(0, 2_400_000), 6_600_000, 6_200_000, false);
    p2.shape = PadShape::Rect;
    p2.thermal_relief = false; // Solid thermal/drain heatsink tab
    p2.paste_apertures = segmented_epad_paste_rect(6_600_000, 6_200_000, &[]);
    let p3 = smd_pad("3", Pt::new(2_286_000, -4_000_000), 1_600_000, 3_000_000, false);

    // Side silk rails at x = +/-3.62 mm (>= 0.195 mm clear of tab mask at +/-3.35 mm)
    // and bottom bar between leads 1 and 3 (>= 0.201 mm clear of lead masks at +/-1.436 mm).
    let side_x = 3_620_000_i64;
    let silk = vec![
        SilkPrimitive::Line {
            a: Pt::new(-side_x, -3_050_000),
            b: Pt::new(-side_x, 3_050_000),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(side_x, -3_050_000),
            b: Pt::new(side_x, 3_050_000),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-1_160_000, -3_050_000),
            b: Pt::new(1_160_000, -3_050_000),
            width_nm: SILK_W,
        },
        // Exterior Pin-1 dot west of Lead 1 (>= 0.314 mm clear of Lead 1 mask)
        SilkPrimitive::Circle {
            center: Pt::new(-3_650_000, -4_000_000),
            radius_nm: 200_000,
            width_nm: SILK_W,
            filled: true,
        },
    ];

    let mut comp = base_component(
        "DPAK",
        "",
        MountType::Smd,
        body,
        vec![p1, p2, p3],
        silk,
        rules,
    );
    // Standard TO-252 / DPAK MOSFET pinout: 1=G, 2=D(TAB), 3=S
    comp.pin_aliases.insert("G".into(), vec!["1".into()]);
    comp.pin_aliases.insert("GATE".into(), vec!["1".into()]);
    comp.pin_aliases.insert("D".into(), vec!["2".into()]);
    comp.pin_aliases.insert("DRAIN".into(), vec!["2".into()]);
    comp.pin_aliases.insert("TAB".into(), vec!["2".into()]);
    comp.pin_aliases.insert("S".into(), vec!["3".into()]);
    comp.pin_aliases.insert("SOURCE".into(), vec!["3".into()]);
    if let Some(sbb) = silk_bbox(&comp.silk) {
        comp.courtyard = comp.courtyard.union(&sbb);
    }
    comp
}

/// Polarized 2-pin SMD diode packages: `"SMA"` (DO-214AC), `"SMB"` (DO-214AA),
/// `"SOD-323"`, and `"SOD-123"`. Exposes `.A` (1, -X) / `.K` (2, +X) aliases and
/// an exterior cathode silk bar clear of mask (>= 0.16 mm) and inside the courtyard.
pub fn diode_pkg(pkg: &str, val: &str, rules: &DesignRules) -> Result<Component, CoreError> {
    let (canon, pad_w, pad_h, span, body_w, body_h) = match pkg {
        "SMA" | "sma" => ("SMA", 1_700_000, 1_650_000, 4_200_000, 4_300_000, 2_600_000),
        "SMB" | "smb" => ("SMB", 1_800_000, 2_200_000, 4_300_000, 4_500_000, 3_600_000),
        "SOD-323" | "sod323" | "sod-323" => {
            ("SOD-323", 700_000, 650_000, 2_200_000, 1_700_000, 1_250_000)
        }
        "SOD-123" | "sod123" | "sod-123" => {
            ("SOD-123", 1_000_000, 1_200_000, 3_250_000, 2_700_000, 1_600_000)
        }
        other => {
            return Err(CoreError::fmt(format_args!(
                "unknown diode package '{}' (expected SMA|SMB|SOD-323|SOD-123)",
                other
            )))
        }
    };

    let hx = span / 2;
    let p1 = smd_pad("1", Pt::new(-hx, 0), pad_w, pad_h, false);
    let p2 = smd_pad("2", Pt::new(hx, 0), pad_w, pad_h, false);
    let body = RectNm::from_center_size(Pt::new(0, 0), body_w, body_h);

    // Horizontal top/bottom rails and exterior +X cathode bar >= 0.160 mm clear of masks
    let silk_y = (pad_h / 2).max(body_h / 2) + 285_000;
    let silk_x = (body_w / 2).min(hx + pad_w / 2);
    let bar_x = hx + pad_w / 2 + 300_000;
    let silk = vec![
        SilkPrimitive::Line {
            a: Pt::new(-silk_x, silk_y),
            b: Pt::new(bar_x, silk_y),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-silk_x, -silk_y),
            b: Pt::new(bar_x, -silk_y),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(bar_x, -silk_y),
            b: Pt::new(bar_x, silk_y),
            width_nm: SILK_W,
        },
    ];

    let mut comp = base_component(
        format!("DIODE_{}", canon),
        val,
        MountType::Smd,
        body,
        vec![p1, p2],
        silk,
        rules,
    );
    if let Some(sbb) = silk_bbox(&comp.silk) {
        comp.courtyard = comp.courtyard.union(&sbb);
    }
    comp.cpl_rot_offset_mdeg = 180_000;
    comp.pin_aliases.insert("A".into(), vec!["1".into()]);
    comp.pin_aliases.insert("K".into(), vec!["2".into()]);
    Ok(comp)
}

/// Canonical 20-letter JEDEC JEP95 BGA row alphabet (skipping I, O, Q, S, X, Z).
const JEDEC_BGA_ROWS: &[u8; 20] = b"ABCDEFGHJKLMNPRTUVWY";

#[inline(never)]
fn jedec_row_name(idx: usize) -> String {
    if idx < 20 {
        let mut s = String::with_capacity(1);
        s.push(JEDEC_BGA_ROWS[idx] as char);
        s
    } else {
        let hi = idx / 20 - 1;
        let lo = idx % 20;
        let mut s = String::with_capacity(2);
        s.push(JEDEC_BGA_ROWS[hi] as char);
        s.push(JEDEC_BGA_ROWS[lo] as char);
        s
    }
}

#[inline(never)]
fn parse_jedec_ball_id(s: &str, rows: usize, cols: usize) -> Result<(usize, usize), CoreError> {
    let bytes = s.as_bytes();
    let split = bytes
        .iter()
        .position(|b| !b.is_ascii_alphabetic())
        .unwrap_or(bytes.len());
    let row_part = &bytes[..split];
    let col_part = &bytes[split..];
    if row_part.is_empty()
        || row_part.len() > 2
        || col_part.is_empty()
        || col_part[0] == b'0'
        || !col_part.iter().all(|b| b.is_ascii_digit())
    {
        return Err(CoreError::fmt(format_args!("invalid JEDEC BGA ball id '{}'", s)));
    }
    let letter_idx = |b: u8| -> Option<usize> {
        JEDEC_BGA_ROWS.iter().position(|&c| c == b)
    };
    let r = if row_part.len() == 1 {
        letter_idx(row_part[0])
    } else {
        match (letter_idx(row_part[0]), letter_idx(row_part[1])) {
            (Some(hi), Some(lo)) => Some((hi + 1) * 20 + lo),
            _ => None,
        }
    }
    .ok_or_else(|| {
        CoreError::fmt(format_args!(
            "invalid JEDEC BGA row in '{}' (letters I, O, Q, S, X, Z are forbidden)",
            s
        ))
    })?;
    let col_1based: usize = std::str::from_utf8(col_part)
        .ok()
        .and_then(|cs| cs.parse().ok())
        .ok_or_else(|| CoreError::fmt(format_args!("invalid BGA column in '{}'", s)))?;
    if r >= rows || col_1based == 0 || col_1based > cols {
        return Err(CoreError::fmt(format_args!(
            "BGA ball '{}' out of bounds for {}x{} array",
            s, rows, cols
        )));
    }
    Ok((r, col_1based - 1))
}

/// Parametric JEDEC JEP95 BGA footprint generator supporting NSMD/SMD solder mask,
/// Y-up orientation (`A1` top-left at `(-half_x, +half_y)`), and single-ball or
/// rectangular depopulation ranges (`"D4"`, `"C3:F6"`, `"Y1:AA4"`).
#[allow(clippy::too_many_arguments)]
#[inline(never)]
pub fn bga(
    rows: usize,
    cols: usize,
    pitch_nm: i64,
    ball_nm: i64,
    pad_nm_opt: Option<i64>,
    body_nm_opt: Option<(i64, i64)>,
    depop: &[String],
    smd_mask: bool,
    rules: &DesignRules,
) -> Result<Component, CoreError> {
    if rows == 0 || rows > 64 || cols == 0 || cols > 64 {
        return Err(CoreError::fmt(format_args!(
            "bga rows ({}) and cols ({}) must be in 1..=64",
            rows, cols
        )));
    }
    let total_sites = rows.saturating_mul(cols);
    if total_sites > MAX_PADS {
        return Err(CoreError::fmt(format_args!(
            "bga {}x{} ({}) exceeds MAX_PADS ({})",
            rows, cols, total_sites, MAX_PADS
        )));
    }
    if pitch_nm < 350_000 {
        return Err(CoreError::fmt(format_args!(
            "bga pitch {} nm must be >= 0.35 mm",
            pitch_nm
        )));
    }
    if ball_nm <= 0 || ball_nm >= pitch_nm {
        return Err(CoreError::fmt(format_args!(
            "bga ball diameter {} nm must be in (0, pitch {} nm)",
            ball_nm, pitch_nm
        )));
    }

    // Parse depopulation list (single ball "D4" or rect range "C3:F6" / "Y1:AA4")
    let mut depop_mask = vec![false; total_sites];
    for spec in depop {
        if let Some((lhs, rhs)) = spec.split_once(':') {
            if rhs.contains(':') {
                return Err(CoreError::fmt(format_args!(
                    "invalid BGA depop range '{}'",
                    spec
                )));
            }
            let (r0, c0) = parse_jedec_ball_id(lhs, rows, cols)?;
            let (r1, c1) = parse_jedec_ball_id(rhs, rows, cols)?;
            if r0 > r1 || c0 > c1 {
                return Err(CoreError::fmt(format_args!(
                    "inverted BGA depop range '{}' (start must precede end in JEDEC order)",
                    spec
                )));
            }
            for r in r0..=r1 {
                for c in c0..=c1 {
                    depop_mask[r * cols + c] = true;
                }
            }
        } else {
            let (r, c) = parse_jedec_ball_id(spec, rows, cols)?;
            depop_mask[r * cols + c] = true;
        }
    }
    let depop_count = depop_mask.iter().filter(|&&d| d).count();
    if depop_count >= total_sites {
        return Err(CoreError::from_str("bga cannot depopulate 100% of balls"));
    }

    // Pad copper diameter & solder mask expansion (NSMD vs SMD)
    let (pad_nm, mask_expansion_nm) = if smd_mask {
        let cu = pad_nm_opt.unwrap_or_else(|| {
            (ball_nm * 108 / 100).min(pitch_nm - rules.min_clearance_nm)
        });
        if cu <= 0 || cu >= pitch_nm {
            return Err(CoreError::fmt(format_args!(
                "bga SMD pad diameter {} nm must be in (0, pitch {} nm)",
                cu, pitch_nm
            )));
        }
        let exp = -((cu - (ball_nm * 80 / 100)) / 2).max(10_000);
        if cu + 2 * exp <= 0 {
            return Err(CoreError::new(
                "bga SMD pad diameter too small for solder mask opening",
            ));
        }
        (cu, Some(exp))
    } else {
        let cu = pad_nm_opt.unwrap_or_else(|| {
            ((ball_nm * 80 / 100) / 10_000 * 10_000)
                .min(pitch_nm - 150_000)
                .max(150_000)
        });
        if cu <= 0 || cu >= pitch_nm {
            return Err(CoreError::fmt(format_args!(
                "bga NSMD pad diameter {} nm must be in (0, pitch {} nm)",
                cu, pitch_nm
            )));
        }
        (cu, None)
    };

    let paste_dia = if let Some(exp) = mask_expansion_nm {
        (pad_nm + 2 * exp).max(pad_nm / 2).max(1)
    } else {
        pad_nm
    };
    let fine_pitch = pitch_nm < 800_000;
    let half_x = ((cols as i64 - 1) * pitch_nm) / 2;
    let half_y = ((rows as i64 - 1) * pitch_nm) / 2;

    let mut pads = Vec::with_capacity(total_sites - depop_count);
    for r in 0..rows {
        let row_name = jedec_row_name(r);
        let y = half_y - (r as i64) * pitch_nm;
        for c in 0..cols {
            if depop_mask[r * cols + c] {
                continue;
            }
            let x = -half_x + (c as i64) * pitch_nm;
            pads.push(Pad {
                id: format!("{}{}", row_name, c + 1),
                pos: Pt::new(x, y),
                size: (pad_nm, pad_nm),
                rot_mdeg: 0,
                shape: PadShape::Circle,
                hole_type: HoleType::None,
                drill_nm: 0,
                slot_nm: None,
                mask_expansion_nm,
                paste_apertures: vec![RectNm::from_center_size(
                    Pt::new(0, 0),
                    paste_dia,
                    paste_dia,
                )],
                pin_type: PinType::Passive,
                thermal_relief: true,
                fine_pitch,
            });
        }
    }

    let (body_w, body_h) = match body_nm_opt {
        Some((bw, bh)) => {
            if bw <= 0 || bh <= 0 {
                return Err(CoreError::from_str("bga body dimensions must be > 0"));
            }
            (bw, bh)
        }
        None => (
            (cols as i64) * pitch_nm + 1_000_000,
            (rows as i64) * pitch_nm + 1_000_000,
        ),
    };
    let body = RectNm::from_center_size(Pt::new(0, 0), body_w, body_h);

    // Silkscreen & Pin-A1 chamfer/dot strictly clear of outer ball mask edges
    let worst_exp = mask_expansion_nm.unwrap_or(rules.mask_expansion_nm).max(0);
    let outer_mask_x = half_x + pad_nm / 2 + worst_exp;
    let outer_mask_y = half_y + pad_nm / 2 + worst_exp;
    let min_clear_off = rules.min_silk_to_mask_nm + 150_000;
    let silk_hx = (body_w / 2 + 120_000).max(outer_mask_x + min_clear_off);
    let silk_hy = (body_h / 2 + 120_000).max(outer_mask_y + min_clear_off);
    let dx_clear = silk_hx - outer_mask_x;
    let dy_clear = silk_hy - outer_mask_y;
    // Chamfer diagonal clearance: (dx + dy - chamfer) / sqrt(2) >= min_silk_to_mask + SILK_W/2
    let diag_req = ((rules.min_silk_to_mask_nm + SILK_W / 2 + 50_000) * 142) / 100;
    let chamfer = 400_000_i64
        .min((dx_clear + dy_clear - diag_req).max(0))
        .min(silk_hx / 2)
        .min(silk_hy / 2);

    let mut silk = Vec::with_capacity(6);
    if chamfer >= 150_000 {
        silk.push(SilkPrimitive::Line {
            a: Pt::new(-silk_hx, silk_hy - chamfer),
            b: Pt::new(-silk_hx + chamfer, silk_hy),
            width_nm: SILK_W,
        });
        silk.push(SilkPrimitive::Line {
            a: Pt::new(-silk_hx + chamfer, silk_hy),
            b: Pt::new(silk_hx, silk_hy),
            width_nm: SILK_W,
        });
        silk.push(SilkPrimitive::Line {
            a: Pt::new(silk_hx, silk_hy),
            b: Pt::new(silk_hx, -silk_hy),
            width_nm: SILK_W,
        });
        silk.push(SilkPrimitive::Line {
            a: Pt::new(silk_hx, -silk_hy),
            b: Pt::new(-silk_hx, -silk_hy),
            width_nm: SILK_W,
        });
        silk.push(SilkPrimitive::Line {
            a: Pt::new(-silk_hx, -silk_hy),
            b: Pt::new(-silk_hx, silk_hy - chamfer),
            width_nm: SILK_W,
        });
    } else {
        silk.extend(rect_outline_silk(RectNm::new(
            -silk_hx, -silk_hy, silk_hx, silk_hy,
        )));
    }
    let pin1_r = 160_000_i64;
    silk.push(SilkPrimitive::Circle {
        center: Pt::new(-silk_hx - pin1_r - 120_000, silk_hy + pin1_r + 120_000),
        radius_nm: pin1_r,
        width_nm: SILK_W,
        filled: true,
    });

    let mut comp = base_component(
        format!("BGA-{}", pads.len()),
        "",
        MountType::Smd,
        body,
        pads,
        silk,
        rules,
    );
    if let Some(sbb) = silk_bbox(&comp.silk) {
        comp.courtyard = comp.courtyard.union(&sbb);
    }
    Ok(comp)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::presets::usb_c;

    /// Compute exact minimum Euclidean distance (nm) from a point to an axis-aligned rectangle.
    fn point_to_rect_dist(p: Pt, r: RectNm) -> f64 {
        let dx = if p.x < r.min_x {
            (r.min_x - p.x) as f64
        } else if p.x > r.max_x {
            (p.x - r.max_x) as f64
        } else {
            0.0
        };
        let dy = if p.y < r.min_y {
            (r.min_y - p.y) as f64
        } else if p.y > r.max_y {
            (p.y - r.max_y) as f64
        } else {
            0.0
        };
        dx.hypot(dy)
    }

    /// Exact minimum distance (nm) from a segment (a, b) to an axis-aligned rectangle.
    fn seg_to_rect_dist(a: Pt, b: Pt, r: RectNm) -> f64 {
        // Sample endpoints + closest points on segment to each rect edge/corner
        let corners = [
            Pt::new(r.min_x, r.min_y),
            Pt::new(r.max_x, r.min_y),
            Pt::new(r.max_x, r.max_y),
            Pt::new(r.min_x, r.max_y),
        ];
        // Check if segment intersects rect directly (axis-aligned segments in footprints)
        let sbb = RectNm::new(a.x.min(b.x), a.y.min(b.y), a.x.max(b.x), a.y.max(b.y));
        if (a.x == b.x || a.y == b.y) && sbb.intersects(&r) {
            return 0.0;
        }
        let mut best = point_to_rect_dist(a, r).min(point_to_rect_dist(b, r));
        let dx = (b.x - a.x) as f64;
        let dy = (b.y - a.y) as f64;
        let len2 = dx * dx + dy * dy;
        if len2 > 0.0 {
            for c in corners {
                let t = (((c.x - a.x) as f64 * dx + (c.y - a.y) as f64 * dy) / len2).clamp(0.0, 1.0);
                let px = a.x as f64 + t * dx;
                let py = a.y as f64 + t * dy;
                let d = (px - c.x as f64).hypot(py - c.y as f64);
                best = best.min(d);
            }
            // Project rect boundary onto horizontal/vertical segments
            if a.y == b.y && sbb.max_x >= r.min_x && sbb.min_x <= r.max_x {
                let dy_r = if a.y < r.min_y {
                    (r.min_y - a.y) as f64
                } else if a.y > r.max_y {
                    (a.y - r.max_y) as f64
                } else {
                    0.0
                };
                best = best.min(dy_r);
            }
            if a.x == b.x && sbb.max_y >= r.min_y && sbb.min_y <= r.max_y {
                let dx_r = if a.x < r.min_x {
                    (r.min_x - a.x) as f64
                } else if a.x > r.max_x {
                    (a.x - r.max_x) as f64
                } else {
                    0.0
                };
                best = best.min(dx_r);
            }
        }
        best
    }

    /// Compute minimum silk-to-mask clearance (nm) across all silkscreen primitives & copper pads.
    pub(crate) fn min_silk_to_mask_nm(comp: &Component, rules: &DesignRules) -> i64 {
        let mut min_gap = i64::MAX;
        for sp in &comp.silk {
            for pad in &comp.pads {
                if !pad.has_copper() {
                    continue;
                }
                let exp = pad.mask_expansion_nm.unwrap_or(rules.mask_expansion_nm);
                let mr = pad_local_bbox(pad).expand(exp);
                let gap = match *sp {
                    SilkPrimitive::Line { a, b, width_nm } => {
                        (seg_to_rect_dist(a, b, mr) - (width_nm as f64) / 2.0).round() as i64
                    }
                    SilkPrimitive::Circle {
                        center,
                        radius_nm,
                        width_nm,
                        filled,
                    } => {
                        if filled {
                            (point_to_rect_dist(center, mr) - radius_nm as f64).round() as i64
                        } else {
                            // Unfilled silk ring around a circular pad: measure inner edge vs circular mask
                            let pad_mask_r = (pad.size.0.max(pad.size.1) / 2 + exp) as f64;
                            let d_centers = ((center.x - pad.pos.x) as f64)
                                .hypot((center.y - pad.pos.y) as f64);
                            if d_centers + pad_mask_r < radius_nm as f64 {
                                ((radius_nm as f64 - (width_nm as f64) / 2.0)
                                    - (d_centers + pad_mask_r))
                                    .round() as i64
                            } else {
                                (point_to_rect_dist(center, mr)
                                    - (radius_nm as f64 + (width_nm as f64) / 2.0))
                                    .round() as i64
                            }
                        }
                    }
                };
                if gap < min_gap {
                    min_gap = gap;
                }
            }
        }
        min_gap
    }

    /// Compute minimum solder mask bridge (dam) width (nm) across all pairs of copper pads.
    pub(crate) fn min_mask_dam_nm(comp: &Component, rules: &DesignRules) -> i64 {
        let mut min_dam = i64::MAX;
        for (i, pi) in comp.pads.iter().enumerate() {
            if !pi.has_copper() {
                continue;
            }
            let ei = pi.mask_expansion_nm.unwrap_or(rules.mask_expansion_nm);
            let ri = pad_local_bbox(pi).expand(ei);
            for pj in &comp.pads[(i + 1)..] {
                if !pj.has_copper() {
                    continue;
                }
                let ej = pj.mask_expansion_nm.unwrap_or(rules.mask_expansion_nm);
                let rj = pad_local_bbox(pj).expand(ej);
                let gx = (ri.min_x - rj.max_x).max(rj.min_x - ri.max_x).max(0);
                let gy = (ri.min_y - rj.max_y).max(rj.min_y - ri.max_y).max(0);
                let dam = if gx == 0 && gy == 0 {
                    0
                } else if gx == 0 {
                    gy
                } else if gy == 0 {
                    gx
                } else {
                    ((gx as f64).hypot(gy as f64)).round() as i64
                };
                if dam < min_dam {
                    min_dam = dam;
                }
            }
        }
        min_dam
    }

    #[test]
    fn test_qfn16_thermal_via_staggered_paste() {
        let rules = DesignRules::jlcpcb_2l();
        let mut u1 = qfn(16, 500_000, 3_000_000, 1_600_000, &rules).unwrap();
        configure_thermal_vias(&mut u1, 1, 1, 300_000, "GND", &rules).unwrap();
        assert_eq!(u1.thermal_vias.len(), 1);
        assert!(!u1.thermal_vias[0].tented_top);
        assert!(u1.thermal_vias[0].tented_bottom);
        let ep = u1.pads.iter().find(|p| p.id == "epad").unwrap();
        assert_eq!(ep.paste_apertures.len(), 4);
        // Ensure every paste window clears the center 0.30 mm drill by >= 0.15 mm (r = 0.30 mm)
        for w in &ep.paste_apertures {
            assert!(w.min_x.abs().min(w.max_x.abs()) >= 300_000);
            assert!(w.min_y.abs().min(w.max_y.abs()) >= 300_000);
        }
    }

    #[test]
    fn test_qfn24_2x2_thermal_via_paste_clearance_and_area_ratio() {
        let rules = DesignRules::jlcpcb_2l();
        let mut u1 = qfn(24, 500_000, 4_000_000, 2_400_000, &rules).unwrap();
        configure_thermal_vias(&mut u1, 2, 2, 300_000, "GND", &rules).unwrap();
        assert_eq!(u1.thermal_vias.len(), 4);
        let ep = u1.pads.iter().find(|p| p.id == "epad").unwrap();
        assert!(
            !ep.paste_apertures.is_empty(),
            "2x2 thermal via epad must retain segmented paste windows"
        );
        for w in &ep.paste_apertures {
            assert!(
                meets_stencil_area_ratio(w.width(), w.height()),
                "window {:?} fails IPC-7525 AR >= 0.66",
                w
            );
            assert!(
                w.width().min(w.height()) >= 350_000,
                "window {:?} min side < 0.35 mm",
                w
            );
            for tv in &u1.thermal_vias {
                let d = point_to_rect_dist(tv.local_pos, *w);
                let req = (tv.drill_nm / 2 + 150_000) as f64;
                assert!(
                    d + 1.0 >= req,
                    "paste window {:?} intrudes within {:.1} um of thermal via {:?} (need >= {:.1} um)",
                    w,
                    d / 1000.0,
                    tv.local_pos,
                    req / 1000.0
                );
            }
        }
    }

    #[test]
    fn test_dfn_2_sided_6_8_10_layout() {
        let rules = DesignRules::jlcpcb_2l();
        assert!(dfn(5, 500_000, 2_000_000, 2_000_000, 0, 0, &rules).is_err());

        for (pins, bw, bh, ew, eh) in [
            (6usize, 2_000_000, 2_000_000, 1_000_000, 1_400_000),
            (8, 3_000_000, 3_000_000, 1_600_000, 2_200_000),
            (10, 3_000_000, 3_000_000, 1_500_000, 2_200_000),
        ] {
            let c = dfn(pins, 500_000, bw, bh, ew, eh, &rules).unwrap();
            assert_eq!(c.footprint_name, format!("DFN-{}", pins));
            assert_eq!(c.pads.len(), pins + 1); // pins + epad
            let half = pins / 2;
            // West side: 1..=half going top-to-bottom (all x < 0, strictly decreasing y)
            for i in 0..half {
                let p = &c.pads[i];
                assert_eq!(p.id, (i + 1).to_string());
                assert!(p.pos.x < 0, "pin {} must be on West side", p.id);
                if i > 0 {
                    assert!(p.pos.y < c.pads[i - 1].pos.y, "West pins must go top-to-bottom");
                }
            }
            // East side: half+1..=pins going bottom-to-top (all x > 0, strictly increasing y)
            for i in 0..half {
                let p = &c.pads[half + i];
                assert_eq!(p.id, (half + i + 1).to_string());
                assert!(p.pos.x > 0, "pin {} must be on East side", p.id);
                if i > 0 {
                    assert!(
                        p.pos.y > c.pads[half + i - 1].pos.y,
                        "East pins must go bottom-to-top (JEDEC CCW)"
                    );
                }
            }
            let ep = c.pads.iter().find(|p| p.id == "epad").unwrap();
            assert_eq!(ep.pos, Pt::new(0, 0));
            assert_eq!(ep.size, (ew, eh));
            assert!(!ep.paste_apertures.is_empty());
            let gap = min_silk_to_mask_nm(&c, &rules);
            assert!(
                gap >= 150_000,
                "DFN-{} silk-to-mask gap {} nm < 0.150 mm",
                pins,
                gap
            );
        }
    }

    #[test]
    fn test_all_presets_silk_to_mask_clearance() {
        use crate::presets::{jst_ph, screw_terminal, tact_switch, usblc6, xtal_3225};
        let rules = DesignRules::jlcpcb_2l();
        let cases: Vec<(&str, Component)> = vec![
            ("res_0402", smd_chip("res", "0402", "10k", &rules).unwrap()),
            ("res_0603", smd_chip("res", "0603", "10k", &rules).unwrap()),
            ("led_0603", smd_chip("led", "0603", "green", &rules).unwrap()),
            ("cap_0805", smd_chip("cap", "0805", "10uF", &rules).unwrap()),
            ("sot23_3", sot23(3, &rules).unwrap()),
            ("sot23_5", sot23(5, &rules).unwrap()),
            ("sot23_6", sot23(6, &rules).unwrap()),
            ("sot223", sot223(&rules)),
            ("qfn16", qfn(16, 500_000, 3_000_000, 1_600_000, &rules).unwrap()),
            ("qfn24", qfn(24, 500_000, 4_000_000, 2_400_000, &rules).unwrap()),
            ("lqfp32", lqfp(32, 800_000, 7_000_000, &rules).unwrap()),
            ("lqfp48", lqfp(48, 500_000, 7_000_000, &rules).unwrap()),
            ("lqfp64", lqfp(64, 500_000, 10_000_000, &rules).unwrap()),
            ("dpak", dpak(&rules)),
            ("diode_sma", diode_pkg("SMA", "SS34", &rules).unwrap()),
            ("diode_smb", diode_pkg("SMB", "SMBJ5.0A", &rules).unwrap()),
            ("diode_sod323", diode_pkg("SOD-323", "1N4148WS", &rules).unwrap()),
            ("diode_sod123", diode_pkg("SOD-123", "B5819W", &rules).unwrap()),
            ("usblc6", usblc6(&rules)),
            ("xtal_3225", xtal_3225(&rules)),
            ("tact_switch", tact_switch(&rules)),
            ("jst_ph_2", jst_ph(2, &rules).unwrap()),
            ("screw_term_3_5", screw_terminal(2, 3_500_000, &rules).unwrap()),
            ("screw_term_5_08", screw_terminal(2, 5_080_000, &rules).unwrap()),
            ("testpoint", testpoint(1_200_000, &rules).unwrap()),
            ("usb_c", usb_c("16p_m12", &rules).unwrap()),
        ];
        for (name, comp) in cases {
            let gap = min_silk_to_mask_nm(&comp, &rules);
            assert!(
                gap >= 150_000,
                "{} silk-to-mask clearance {} nm < 150_000 nm (0.150 mm)",
                name,
                gap
            );
            let dam = min_mask_dam_nm(&comp, &rules);
            assert!(
                dam >= 100_000,
                "{} solder mask dam {} nm < 100_000 nm (0.100 mm)",
                name,
                dam
            );
            for sp in &comp.silk {
                match *sp {
                    SilkPrimitive::Line { width_nm, .. } => {
                        assert!(
                            width_nm >= rules.min_silk_width_nm,
                            "{} silk line width {} < min",
                            name,
                            width_nm
                        );
                    }
                    SilkPrimitive::Circle {
                        radius_nm,
                        width_nm,
                        filled,
                        ..
                    } => {
                        let eff = if filled { radius_nm * 2 } else { width_nm };
                        assert!(
                            eff >= rules.min_silk_width_nm,
                            "{} silk circle width {} < min",
                            name,
                            eff
                        );
                    }
                }
            }
        }
        // Verify usb_c has no y=0 silk line
        let u = usb_c("16p_m12", &rules).unwrap();
        for sp in &u.silk {
            if let SilkPrimitive::Line { a, b, .. } = *sp {
                assert!(a.y > 0 && b.y > 0, "usb_c must not have silk on Edge.Cuts y=0");
            }
        }
    }

    #[test]
    fn test_custom_footprint_builder() {
        let rules = DesignRules::jlcpcb_2l();
        // Validation errors
        assert!(custom_footprint("", vec![], None, vec![], &rules).is_err());
        assert!(custom_footprint("Empty", vec![], None, vec![], &rules).is_err());

        // Fine-pitch SMD pads (0.50 mm pitch, 0.28 mm width -> 0.22 mm gap -> clamped mask dam >= 0.125 mm)
        // Rotated 90 deg with (900_000, 280_000) to also verify rotated pad bbox & adaptive clamping!
        let pads = vec![
            CustomPadSpec {
                id: "1".into(),
                pos: Pt::new(-250_000, 0),
                size: (900_000, 280_000),
                rot_mdeg: 90_000,
                shape: PadShape::RoundedRect { radius_nm: 60_000 },
                hole_type: HoleType::None,
                drill_nm: 0,
                slot_nm: None,
            },
            CustomPadSpec {
                id: "2".into(),
                pos: Pt::new(250_000, 0),
                size: (900_000, 280_000),
                rot_mdeg: 90_000,
                shape: PadShape::RoundedRect { radius_nm: 60_000 },
                hole_type: HoleType::None,
                drill_nm: 0,
                slot_nm: None,
            },
            CustomPadSpec {
                id: "PEG1".into(),
                pos: Pt::new(0, -1_500_000),
                size: (800_000, 800_000),
                rot_mdeg: 0,
                shape: PadShape::Circle,
                hole_type: HoleType::Npth,
                drill_nm: 800_000,
                slot_nm: None,
            },
        ];
        let silk = vec![SilkPrimitive::Line {
            a: Pt::new(-500_000, 800_000),
            b: Pt::new(500_000, 800_000),
            width_nm: SILK_W,
        }];
        let c = custom_footprint("CustomSensor", pads, None, silk, &rules).unwrap();
        assert_eq!(c.footprint_name, "CustomSensor");
        assert_eq!(c.mount_type, MountType::Smd);
        assert!(c.nc_pads.contains("PEG1"));
        assert!(c.pads[0].fine_pitch && c.pads[1].fine_pitch);
        assert!(!c.pads[0].paste_apertures.is_empty());
        assert!(c.pads[2].paste_apertures.is_empty());
        assert_eq!(c.pads[0].mask_expansion_nm, Some(47_500));
        assert!(min_mask_dam_nm(&c, &rules) >= 120_000);
        assert!(min_silk_to_mask_nm(&c, &rules) >= 155_000);
        // Courtyard must encompass all pads + 0.25 mm margin
        assert!(c.courtyard.min_y <= -1_500_000 - 400_000 - 250_000);

        // Mixed SMD + PTH custom footprint must keep MountType::Smd (so CPL includes it).
        let mixed_pads = vec![
            CustomPadSpec {
                id: "1".into(),
                pos: Pt::new(-500_000, 0),
                size: (600_000, 1_000_000),
                rot_mdeg: 0,
                shape: PadShape::Rect,
                hole_type: HoleType::None,
                drill_nm: 0,
                slot_nm: None,
            },
            CustomPadSpec {
                id: "SH1".into(),
                pos: Pt::new(1_500_000, 0),
                size: (1_400_000, 1_400_000),
                rot_mdeg: 0,
                shape: PadShape::Circle,
                hole_type: HoleType::Pth,
                drill_nm: 800_000,
                slot_nm: None,
            },
        ];
        let mixed = custom_footprint("MixedUsbLike", mixed_pads, None, vec![], &rules).unwrap();
        assert_eq!(mixed.mount_type, MountType::Smd);
        assert!(!mixed.pads[0].paste_apertures.is_empty());

        // Pure PTH custom footprint stays MountType::Tht.
        let pth_only_pads = vec![CustomPadSpec {
            id: "1".into(),
            pos: Pt::new(0, 0),
            size: (1_700_000, 1_700_000),
            rot_mdeg: 0,
            shape: PadShape::Circle,
            hole_type: HoleType::Pth,
            drill_nm: 1_000_000,
            slot_nm: None,
        }];
        let pth_only = custom_footprint("PurePth", pth_only_pads, None, vec![], &rules).unwrap();
        assert_eq!(pth_only.mount_type, MountType::Tht);

        // Pure NPTH custom footprint stays MountType::Mech.
        let mech_only_pads = vec![CustomPadSpec {
            id: "H1".into(),
            pos: Pt::new(0, 0),
            size: (2_000_000, 2_000_000),
            rot_mdeg: 0,
            shape: PadShape::Circle,
            hole_type: HoleType::Npth,
            drill_nm: 2_000_000,
            slot_nm: None,
        }];
        let mech_only = custom_footprint("PureMech", mech_only_pads, None, vec![], &rules).unwrap();
        assert_eq!(mech_only.mount_type, MountType::Mech);
    }

    #[test]
    fn test_lqfp_32_48_64_layout_and_dfm() {
        let rules = DesignRules::jlcpcb_2l();
        assert!(lqfp(12, 500_000, 5_000_000, &rules).is_err());
        assert!(lqfp(18, 500_000, 5_000_000, &rules).is_err());

        for (pins, pitch, body) in [
            (32usize, 800_000, 7_000_000),
            (48, 500_000, 7_000_000),
            (64, 500_000, 10_000_000),
        ] {
            let c = lqfp(pins, pitch, body, &rules).unwrap();
            assert_eq!(c.footprint_name, format!("LQFP-{}", pins));
            assert_eq!(c.mount_type, MountType::Smd);
            assert_eq!(c.pads.len(), pins);
            let per = pins / 4;
            // JEDEC CCW order: West (top->bot), South (left->right), East (bot->top), North (right->left)
            assert!(c.pads[0].pos.x < 0 && c.pads[0].pos.y > 0);
            assert!(c.pads[per - 1].pos.x < 0 && c.pads[per - 1].pos.y < 0);
            assert!(c.pads[per].pos.y < 0 && c.pads[per].pos.x < 0);
            assert!(c.pads[2 * per].pos.x > 0 && c.pads[2 * per].pos.y < 0);
            assert!(c.pads[3 * per].pos.y > 0 && c.pads[3 * per].pos.x > 0);
            assert_eq!(c.pads[0].fine_pitch, pitch < 800_000);

            let silk_gap = min_silk_to_mask_nm(&c, &rules);
            assert!(
                silk_gap >= 155_000,
                "LQFP-{} silk-to-mask {} nm < 0.155 mm",
                pins,
                silk_gap
            );
            let dam = min_mask_dam_nm(&c, &rules);
            assert!(
                dam >= 100_000,
                "LQFP-{} mask dam {} nm < 0.100 mm",
                pins,
                dam
            );
            // Silk must sit inside courtyard
            let sbb = silk_bbox(&c.silk).unwrap();
            assert!(c.courtyard.min_x <= sbb.min_x && c.courtyard.max_x >= sbb.max_x);
            assert!(c.courtyard.min_y <= sbb.min_y && c.courtyard.max_y >= sbb.max_y);
        }
    }

    #[test]
    fn test_dpak_layout_and_dfm() {
        let rules = DesignRules::jlcpcb_2l();
        let c = dpak(&rules);
        assert_eq!(c.footprint_name, "DPAK");
        assert_eq!(c.mount_type, MountType::Smd);
        assert_eq!(c.pads.len(), 3);
        assert_eq!(c.resolve_pad_indices("2"), vec![1]);
        assert_eq!(c.resolve_pad_indices("TAB"), vec![1]);
        assert_eq!(c.resolve_pad_indices("1"), vec![0]);
        assert_eq!(c.resolve_pad_indices("3"), vec![2]);
        // Tab is north (+Y), leads 1 & 3 are south (-Y)
        assert!(c.pads[1].pos.y > 0);
        assert!(c.pads[0].pos.y < 0 && c.pads[2].pos.y < 0);
        assert!(!c.pads[1].thermal_relief);
        assert!(!c.pads[1].paste_apertures.is_empty());

        let silk_gap = min_silk_to_mask_nm(&c, &rules);
        assert!(silk_gap >= 155_000, "DPAK silk-to-mask {} nm < 0.155 mm", silk_gap);
        let dam = min_mask_dam_nm(&c, &rules);
        assert!(dam >= 100_000, "DPAK mask dam {} nm < 0.100 mm", dam);
    }

    #[test]
    fn test_diode_pkg_variants_and_dfm() {
        let rules = DesignRules::jlcpcb_2l();
        assert!(diode_pkg("DO-41", "1N4007", &rules).is_err());

        for pkg in ["SMA", "SMB", "SOD-323", "SOD-123"] {
            let c = diode_pkg(pkg, "SS34", &rules).unwrap();
            assert_eq!(c.footprint_name, format!("DIODE_{}", pkg));
            assert_eq!(c.value, "SS34");
            assert_eq!(c.resolve_pad_indices("A"), vec![0]);
            assert_eq!(c.resolve_pad_indices("K"), vec![1]);
            assert!(c.pads[0].pos.x < 0 && c.pads[1].pos.x > 0);

            let silk_gap = min_silk_to_mask_nm(&c, &rules);
            assert!(
                silk_gap >= 155_000,
                "diode_pkg({}) silk-to-mask {} nm < 0.155 mm",
                pkg,
                silk_gap
            );
            let dam = min_mask_dam_nm(&c, &rules);
            assert!(
                dam >= 100_000,
                "diode_pkg({}) mask dam {} nm < 0.100 mm",
                pkg,
                dam
            );
            // Cathode bar & all silk must lie strictly inside courtyard
            let sbb = silk_bbox(&c.silk).unwrap();
            assert!(c.courtyard.min_x <= sbb.min_x && c.courtyard.max_x >= sbb.max_x);
            assert!(c.courtyard.min_y <= sbb.min_y && c.courtyard.max_y >= sbb.max_y);
        }
    }

    #[test]
    fn test_qfn_and_header_dfm_and_overflow_guards() {
        let rules = DesignRules::jlcpcb_2l();
        // QFN epad too large -> copper clearance violation rejected
        assert!(qfn(16, 500_000, 3_000_000, 2_200_000, &rules).is_err());
        // QFN corner pads colliding (too many pins for small body) rejected
        assert!(qfn(32, 500_000, 3_000_000, 0, &rules).is_err());
        // Standard QFN-16 and QFN-24 still succeed
        assert!(qfn(16, 500_000, 3_000_000, 1_600_000, &rules).is_ok());
        assert!(qfn(24, 500_000, 4_000_000, 2_400_000, &rules).is_ok());

        // Header rows * cols overflow guard
        assert!(header(usize::MAX, 2, 2_540_000, &rules).is_err());
        assert!(header(0, 2, 2_540_000, &rules).is_err());

        // Fine-pitch 1.0 mm and 1.27 mm headers scale drill down to keep annular ring >= min_tht_annular
        for pitch in [1_000_000, 1_270_000, 2_000_000, 2_540_000] {
            let h = header(1, 4, pitch, &rules).unwrap();
            let p = &h.pads[0];
            assert!(
                p.size.0 >= p.drill_nm + 2 * rules.min_tht_annular_nm,
                "pitch={} od={} drill={}",
                pitch,
                p.size.0,
                p.drill_nm
            );
            assert!(p.drill_nm >= rules.min_via_drill_nm);
        }

        // Unmanufacturable header rules (huge annular ring at 1.0 mm pitch) rejected
        let mut strict_rules = rules.clone();
        strict_rules.min_tht_annular_nm = 300_000;
        assert!(header(1, 2, 1_000_000, &strict_rules).is_err());

        // Thermal via rows * cols overflow guard + pitch clamp respecting min_pitch > 1.35 mm
        let mut big_qfn = qfn(48, 500_000, 7_000_000, 5_200_000, &rules).unwrap();
        assert!(configure_thermal_vias(&mut big_qfn, usize::MAX, 2, 300_000, "GND", &rules).is_err());
        // With large drill = 1.0 mm and min_drill_to_drill_same = 0.5 mm -> min_pitch = 1.5 mm > 1.35 mm
        let mut large_drill_rules = rules.clone();
        large_drill_rules.min_drill_to_drill_same_nm = 500_000;
        configure_thermal_vias(&mut big_qfn, 2, 2, 1_000_000, "GND", &large_drill_rules).unwrap();
        let dx = (big_qfn.thermal_vias[1].local_pos.x - big_qfn.thermal_vias[0].local_pos.x).abs();
        assert!(
            dx >= 1_500_000,
            "thermal via pitch {} nm must not be clamped below min_pitch 1.5 mm",
            dx
        );
    }

    #[test]
    fn test_bga_jedec_yup_nsmd_smd_depop_and_dfm() {
        let rules = DesignRules::jlcpcb_6l();

        // 22x4 BGA exercises rows A..Y and AA, AB (skipping I, O, Q, S, X, Z)
        let depop = vec!["D2".to_string(), "Y1:AA4".to_string()];
        let c_nsmd = bga(22, 4, 800_000, 450_000, None, None, &depop, false, &rules).unwrap();
        // Total sites = 88; D2 (1) + Y1:AA4 (2 rows * 4 cols = 8) = 9 depopulated -> 79 pads
        assert_eq!(c_nsmd.pads.len(), 79);
        assert_eq!(c_nsmd.footprint_name, "BGA-79");
        // Verify Y-up orientation: A1 is top-left (-half_x, +half_y) and AB4 is bottom-right (+half_x, -half_y)
        let a1 = c_nsmd.pads.iter().find(|p| p.id == "A1").unwrap();
        let a4 = c_nsmd.pads.iter().find(|p| p.id == "A4").unwrap();
        let ab4 = c_nsmd.pads.iter().find(|p| p.id == "AB4").unwrap();
        assert!(a1.pos.x < 0 && a1.pos.y > 0, "A1 must be top-left: {:?}", a1.pos);
        assert!(a4.pos.x > 0 && a4.pos.y == a1.pos.y);
        assert!(ab4.pos.x == a4.pos.x && ab4.pos.y < 0);
        // Row index 8 must be 'J' (skipping 'I')
        assert!(c_nsmd.pads.iter().any(|p| p.id == "J1"));
        assert!(!c_nsmd.pads.iter().any(|p| p.id.starts_with('I')));
        assert!(!c_nsmd.pads.iter().any(|p| p.id == "D2" || p.id == "Y1" || p.id == "AA4"));
        assert!(!a1.fine_pitch, "0.8 mm pitch is not fine_pitch");
        assert_eq!(a1.size, (360_000, 360_000));
        assert_eq!(a1.shape, PadShape::Circle);

        // Compact 0.4 mm fine-pitch SMD-mask BGA: explicit negative mask_expansion_nm MUST be preserved!
        let c_smd = bga(
            6,
            6,
            400_000,
            250_000,
            None,
            Some((2_400_000, 2_400_000)),
            &["C3:D4".to_string()],
            true,
            &rules,
        )
        .unwrap();
        assert_eq!(c_smd.pads.len(), 32);
        let p0 = &c_smd.pads[0];
        assert!(p0.fine_pitch, "0.4 mm pitch must set fine_pitch = true");
        assert_eq!(p0.size, (270_000, 270_000));
        assert_eq!(
            p0.mask_expansion_nm,
            Some(-35_000),
            "apply_adaptive_mask_clamping must NEVER overwrite negative SMD mask expansion"
        );
        assert!(
            min_silk_to_mask_nm(&c_smd, &rules) >= rules.min_silk_to_mask_nm,
            "compact BGA silk-to-mask {} < {}",
            min_silk_to_mask_nm(&c_smd, &rules),
            rules.min_silk_to_mask_nm
        );
        assert!(
            min_mask_dam_nm(&c_smd, &rules) >= rules.min_mask_bridge_nm,
            "compact SMD BGA mask dam {} < {}",
            min_mask_dam_nm(&c_smd, &rules),
            rules.min_mask_bridge_nm
        );
        let sbb = silk_bbox(&c_smd.silk).unwrap();
        assert!(c_smd.courtyard.min_x <= sbb.min_x && c_smd.courtyard.max_x >= sbb.max_x);
        assert!(c_smd.courtyard.min_y <= sbb.min_y && c_smd.courtyard.max_y >= sbb.max_y);

        // Validation errors
        assert!(bga(0, 4, 800_000, 450_000, None, None, &[], false, &rules).is_err());
        assert!(bga(65, 4, 800_000, 450_000, None, None, &[], false, &rules).is_err());
        assert!(bga(64, 64, 800_000, 450_000, None, None, &[], false, &rules).is_err()); // 4096 > MAX_PADS
        assert!(bga(4, 4, 300_000, 150_000, None, None, &[], false, &rules).is_err()); // pitch < 0.35mm
        assert!(bga(4, 4, 500_000, 500_000, None, None, &[], false, &rules).is_err()); // ball >= pitch
        assert!(bga(4, 4, 800_000, 450_000, None, None, &["I1".into()], false, &rules).is_err());
        assert!(bga(4, 4, 800_000, 450_000, None, None, &["O1".into()], false, &rules).is_err());
        assert!(bga(4, 4, 800_000, 450_000, None, None, &["A5".into()], false, &rules).is_err());
        assert!(bga(22, 4, 800_000, 450_000, None, None, &["AA1:Y4".into()], false, &rules).is_err());
        assert!(bga(2, 2, 800_000, 450_000, None, None, &["A1:B2".into()], false, &rules).is_err()); // 100% depop
    }

    #[test]
    fn test_thermal_vias_matches_epad_pin_alias() {
        let rules = DesignRules::jlcpcb_2l();
        let mut comp = smd_chip("R", "1206", "MOD", &rules).unwrap();
        // Add an off-center thermal pad with numeric id "41" and EPAD alias (like ESP32-S3-WROOM-1)
        comp.pads.push(smd_pad("41", Pt::new(0, -2_500_000), 3_900_000, 3_900_000, false));
        comp.pin_aliases.insert("EPAD".into(), vec!["41".into()]);
        configure_thermal_vias(&mut comp, 3, 3, 300_000, "GND", &rules).unwrap();
        assert_eq!(comp.thermal_vias.len(), 9);
        // Center thermal via (index 4 of 3x3) must sit exactly on pad 41's offset center!
        assert_eq!(comp.thermal_vias[4].local_pos, Pt::new(0, -2_500_000));
    }

    #[test]
    fn test_polarized_diode_led_cpl_rot_offset_180() {
        let rules = DesignRules::jlcpcb_2l();
        assert_eq!(smd_chip("led", "0603", "RED", &rules).unwrap().cpl_rot_offset_mdeg, 180_000);
        assert_eq!(smd_chip("diode", "SOD-123", "1N4148", &rules).unwrap().cpl_rot_offset_mdeg, 180_000);
        assert_eq!(smd_chip("res", "0603", "10k", &rules).unwrap().cpl_rot_offset_mdeg, 0);
        for pkg in ["SMA", "SMB", "SOD-123", "SOD-323"] {
            assert_eq!(
                diode_pkg(pkg, "SS34", &rules).unwrap().cpl_rot_offset_mdeg,
                180_000,
                "{pkg} must have 180 deg JLCPCB CPL offset"
            );
        }
        assert_eq!(sot23(3, &rules).unwrap().cpl_rot_offset_mdeg, 0);
        assert_eq!(sot223(&rules).cpl_rot_offset_mdeg, 0);
        assert_eq!(gullwing_ic("soic", 8, 1_270_000, 3_900_000, &rules).unwrap().cpl_rot_offset_mdeg, 0);
        let q = qfn(16, 500_000, 3_000_000, 1_600_000, &rules).unwrap();
        assert_eq!(q.cpl_rot_offset_mdeg, 0);
        assert_eq!(q.pin_aliases.get("EPAD"), Some(&vec!["epad".to_string()]));
        let d = dfn(8, 500_000, 2_000_000, 2_000_000, 1_000_000, 1_200_000, &rules).unwrap();
        assert_eq!(d.pin_aliases.get("EPAD"), Some(&vec!["epad".to_string()]));
    }

    #[test]
    fn r4_testpoint_silk_clears_mask_expansion() {
        let rules = DesignRules::jlcpcb_2l();
        let tp = testpoint(1_000_000, &rules).unwrap();
        let SilkPrimitive::Circle { radius_nm, width_nm, .. } = tp.silk[0] else {
            panic!("expected circle silkscreen on testpoint");
        };
        let inner_edge = radius_nm - width_nm / 2;
        let min_req = 500_000 + rules.mask_expansion_nm + rules.min_silk_to_mask_nm + 200_000;
        assert!(
            inner_edge >= min_req,
            "testpoint silk inner edge {inner_edge} nm must be >= {min_req} nm"
        );
    }
}
