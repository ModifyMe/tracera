//! KiCad 8 `.kicad_pcb` + `.kicad_pro` exporter (§6).
//! - (version 20240108), (100, 100) sheet offset + Y-axis inversion (100 + x, 100 + H - y).
//! - Board-absolute pad rotation: (frot + pad_local_rot) % 360.
//! - Layer 31 = "B.Cu", (net 0 "") sentinel, deterministic UUIDv5, (drill oval W H) for slots.
//! - Zone outlines emitted cleanly for `kicad-cli pcb drc --refill-zones` + synced `.kicad_pro`.

use std::fmt::Write;

use tracera_core::{
    det_uuid, dist_sq128, expand_panel, fmt_nm_mm, is_board_only_for_kicad, isqrt128,
    kicad_ref_map, norm_mdeg, rotate_pt, BoardState, Component, CoreError, HoleType, KeepoutShape,
    Layer, Model3dRef, MountType, PadShape, Pt, RectNm, SilkLabel, SilkPrimitive, StackupKind,
    TeardropConfig, ViaKind, NM_PER_MM,
};

const SHEET_OFFSET_NM: i64 = 100 * NM_PER_MM; // 100.0 mm
const KICAD8_3D_PREFIX: &str = "${KICAD8_3DMODEL_DIR}/";

fn kicad_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' | '\r' => out.push(' '),
            _ => out.push(c),
        }
    }
    out
}

fn json_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {}
            _ => out.push(c),
        }
    }
    out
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

fn fmt_nm_mm_trimmed(nm: i64, decimals: u32) -> String {
    let s = fmt_nm_mm(nm, decimals);
    if s.contains('.') {
        let t = s.trim_end_matches('0').trim_end_matches('.');
        if t.is_empty() || t == "-" {
            "0".to_string()
        } else {
            t.to_string()
        }
    } else {
        s
    }
}

/// Verified KiCad 8.0 (20240108) native `(teardrops ...)` S-expression block.
/// Uses `(curve_points 0)` — NEVER `(curved_edges ...)`!
/// Clamps `width_ratio_pct` to `55..=100` and `length_ratio_pct` to `20..=200`
/// to match `materialize_teardrops`.
fn fmt_teardrops_kicad8(cfg: TeardropConfig) -> String {
    let len_pct = cfg.length_ratio_pct.clamp(20, 200);
    let wid_pct = cfg.width_ratio_pct.clamp(55, 100);
    format!(
        " (teardrops (best_length_ratio {}) (max_length {}) (best_width_ratio {}) (max_width 2) (curve_points 0) (filter_ratio 0.9) (enabled yes) (allow_two_segments yes) (prefer_zone_connections yes))",
        fmt_ratio_pct(len_pct),
        fmt_nm_mm_trimmed(cfg.max_len_nm, 3),
        fmt_ratio_pct(wid_pct),
    )
}

/// True iff `state.teardrops` contains at least one accepted teardrop anchored at `pos` on `net`
/// (and spanning one of the via's active layers when `via_span` is provided).
fn has_accepted_teardrop(
    teardrops: &[tracera_core::Teardrop],
    pos: Pt,
    net: &str,
    via_span: Option<(&tracera_core::Via, u8)>,
) -> bool {
    const TOL_SQ: i128 = 10_000_i128 * 10_000_i128;
    teardrops.iter().any(|td| {
        if td.net != net {
            return false;
        }
        if let Some((via, lc)) = via_span {
            if !via.spans_layer(td.layer, lc) {
                return false;
            }
        }
        let dx = (td.poly[0].x - pos.x) as i128;
        let dy = (td.poly[0].y - pos.y) as i128;
        dx * dx + dy * dy <= TOL_SQ
    })
}

/// Append a scaled signed integer (`val / scale`, where `scale` is a power of 10 like 1_000 or 10_000)
/// directly into `out` with trailing fractional zeros trimmed and zero temporary `String` allocations.
#[inline(never)]
fn push_fixed_trimmed(out: &mut String, val: i64, scale: u64) {
    if val == 0 {
        out.push('0');
        return;
    }
    if val < 0 {
        out.push('-');
    }
    let abs = val.unsigned_abs();
    let whole = abs / scale;
    let frac = abs % scale;
    let _ = write!(out, "{}", whole);
    if frac > 0 {
        out.push('.');
        let mut div = scale / 10;
        let mut rem = frac;
        while rem > 0 && div > 0 {
            out.push((b'0' + (rem / div) as u8) as char);
            rem %= div;
            div /= 10;
        }
    }
}

fn fmt_deg_kicad(mdeg: i32) -> String {
    let mut s = String::with_capacity(8);
    push_fixed_trimmed(&mut s, norm_mdeg(mdeg) as i64, 1_000);
    s
}

/// Sanitize a 3D model path for KiCad 8 S-expression quoted literals (strips control chars,
/// quotes, and parentheses; normalizes backslashes to forward slashes).
#[inline(never)]
fn sanitize_model_path(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for c in raw.trim().chars() {
        let code = c as u32;
        if code < 0x20 || code == 0x7f || matches!(c, '"' | '(' | ')') {
            continue;
        }
        if c == '\\' {
            out.push('/');
        } else {
            out.push(c);
        }
    }
    out
}

fn parse_leading_uint(s: &str) -> Option<(usize, &str)> {
    let bytes = s.as_bytes();
    let mut i = 0usize;
    let mut val = 0usize;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        val = val.saturating_mul(10).saturating_add((bytes[i] - b'0') as usize);
        i += 1;
    }
    if i == 0 {
        None
    } else {
        Some((val, &s[i..]))
    }
}

/// Compact table-driven default KiCad 8 3D model lookup for Tracera's standard built-in footprints.
/// Returns a full `${KICAD8_3DMODEL_DIR}/...` path and `(rx, ry, rz)` rotation in millidegrees.
#[inline(never)]
pub(crate) fn default_kicad_3d_model(comp: &Component) -> Option<(String, (i32, i32, i32))> {
    if comp.mount_type == MountType::Mech {
        return None;
    }
    let fp = comp.footprint_name.trim().to_ascii_uppercase();
    if fp.is_empty()
        || fp.starts_with("HOLE_")
        || fp.starts_with("FIDUCIAL")
        || fp.starts_with("TESTPOINT")
        || fp.starts_with("MOUNTINGHOLE")
        || fp.starts_with("TP_")
    {
        return None;
    }

    // 1. Standard 2-pin SMD chip passives / diodes / LEDs (6-entry size table + 5-entry kind table)
    const CHIP_SIZES: &[(&str, &str)] = &[
        ("0402", "1005"),
        ("0603", "1608"),
        ("0805", "2012"),
        ("1206", "3216"),
        ("1210", "3225"),
        ("2512", "6332"),
    ];
    const CHIP_KINDS: &[(u8, &str, &str, i32, u8)] = &[
        (b'R', "Resistor_SMD", "R", 0, 0x3f),
        (b'C', "Capacitor_SMD", "C", 0, 0x3f),
        (b'L', "Inductor_SMD", "L", 0, 0x3f),
        (b'E', "LED_SMD", "LED", 180_000, 0x0f),
        (b'D', "Diode_SMD", "D", 180_000, 0x0e),
    ];
    let (fp_kind, chip_sz) = if let Some(sz) = fp.strip_prefix("RES_").or_else(|| fp.strip_prefix("R_")) {
        (Some(b'R'), sz)
    } else if let Some(sz) = fp.strip_prefix("CAP_").or_else(|| fp.strip_prefix("C_")) {
        (Some(b'C'), sz)
    } else if let Some(sz) = fp.strip_prefix("IND_").or_else(|| fp.strip_prefix("L_")) {
        (Some(b'L'), sz)
    } else if let Some(sz) = fp.strip_prefix("LED_") {
        (Some(b'E'), sz)
    } else if let Some(sz) = fp.strip_prefix("DIODE_").or_else(|| fp.strip_prefix("D_")) {
        (Some(b'D'), sz)
    } else {
        (None, fp.as_str())
    };
    if let Some((si, &(imp, met))) = CHIP_SIZES.iter().enumerate().find(|(_, &(i, _))| i == chip_sz) {
        let kind = fp_kind.unwrap_or_else(|| {
            let rd = comp.refdes.trim().to_ascii_uppercase();
            if rd.starts_with("LED") {
                b'E'
            } else if rd.starts_with('C') {
                b'C'
            } else if rd.starts_with('L') || rd.starts_with("FB") {
                b'L'
            } else if rd.starts_with('D') {
                let val = comp.value.to_ascii_uppercase();
                if val.contains("LED")
                    || matches!(
                        val.as_str(),
                        "RED" | "GREEN" | "BLUE" | "AMBER" | "YELLOW" | "WHITE"
                    )
                {
                    b'E'
                } else {
                    b'D'
                }
            } else {
                b'R'
            }
        });
        if let Some(&(_, dir, pfx, rz, mask)) = CHIP_KINDS.iter().find(|&&(k, ..)| k == kind) {
            if (mask & (1u8 << si)) != 0 {
                return Some((
                    format!(
                        "{}{}.3dshapes/{}_{}_{}Metric.step",
                        KICAD8_3D_PREFIX, dir, pfx, imp, met
                    ),
                    (0, 0, rz),
                ));
            }
        }
    }

    // 2. Molded SMD Diodes (SMA / SMB / SOD-123 / SOD-323)
    const MOLDED_DIODES: &[(&str, &str)] = &[
        ("SMA", "D_SMA"),
        ("SMB", "D_SMB"),
        ("SOD123", "D_SOD-123"),
        ("SOD323", "D_SOD-323"),
    ];
    let chip_nodash: String = chip_sz.chars().filter(|&c| c != '-').collect();
    if let Some(&(_, stem)) = MOLDED_DIODES.iter().find(|&&(k, _)| k == chip_nodash) {
        return Some((
            format!("{}Diode_SMD.3dshapes/{}.step", KICAD8_3D_PREFIX, stem),
            (0, 0, 180_000),
        ));
    }

    // 3. Standard IC / SOT / QFN / LQFP / DPAK packages (compact table-driven slice)
    const IC_MODELS: &[(&str, &str)] = &[
        ("SOT233", "Package_TO_SOT_SMD.3dshapes/SOT-23.step"),
        ("SOT235", "Package_TO_SOT_SMD.3dshapes/SOT-23-5.step"),
        ("SOT236", "Package_TO_SOT_SMD.3dshapes/SOT-23-6.step"),
        ("SOT223", "Package_TO_SOT_SMD.3dshapes/SOT-223-3_TabPin2.step"),
        ("SOT2233", "Package_TO_SOT_SMD.3dshapes/SOT-223-3_TabPin2.step"),
        ("DPAK", "Package_TO_SOT_SMD.3dshapes/TO-252-2.step"),
        ("TO252", "Package_TO_SOT_SMD.3dshapes/TO-252-2.step"),
        ("SOIC8", "Package_SO.3dshapes/SOIC-8_3.9x4.9mm_P1.27mm.step"),
        ("SOIC14", "Package_SO.3dshapes/SOIC-14_3.9x8.7mm_P1.27mm.step"),
        ("SOIC16", "Package_SO.3dshapes/SOIC-16_3.9x9.9mm_P1.27mm.step"),
        ("TSSOP14", "Package_SO.3dshapes/TSSOP-14_4.4x5mm_P0.65mm.step"),
        ("TSSOP16", "Package_SO.3dshapes/TSSOP-16_4.4x5mm_P0.65mm.step"),
        ("TSSOP20", "Package_SO.3dshapes/TSSOP-20_4.4x6.5mm_P0.65mm.step"),
        ("QFN16", "Package_DFN_QFN.3dshapes/QFN-16-1EP_3x3mm_P0.5mm_EP1.7x1.7mm.step"),
        ("QFN24", "Package_DFN_QFN.3dshapes/QFN-24-1EP_4x4mm_P0.5mm_EP2.6x2.6mm.step"),
        ("QFN32", "Package_DFN_QFN.3dshapes/QFN-32-1EP_5x5mm_P0.5mm_EP3.45x3.45mm.step"),
        ("QFN48", "Package_DFN_QFN.3dshapes/QFN-48-1EP_7x7mm_P0.5mm_EP5.6x5.6mm.step"),
        ("LQFP32", "Package_QFP.3dshapes/LQFP-32_7x7mm_P0.8mm.step"),
        ("LQFP48", "Package_QFP.3dshapes/LQFP-48_7x7mm_P0.5mm.step"),
        ("LQFP64", "Package_QFP.3dshapes/LQFP-64_10x10mm_P0.5mm.step"),
    ];
    let fp_nodash: String = fp.chars().filter(|&c| c != '-').collect();
    let static_rel = if fp_nodash == "SOT23" {
        Some(match comp.pads.len() {
            5 => "Package_TO_SOT_SMD.3dshapes/SOT-23-5.step",
            6 => "Package_TO_SOT_SMD.3dshapes/SOT-23-6.step",
            _ => "Package_TO_SOT_SMD.3dshapes/SOT-23.step",
        })
    } else if let Some(&(_, rel)) = IC_MODELS.iter().find(|&&(k, _)| k == fp_nodash) {
        Some(rel)
    } else if fp.contains("USB_C") || fp.contains("USB-C") {
        Some("Connector_USB.3dshapes/USB_C_Receptacle_HRO_TYPE-C-31-M-12.step")
    } else if fp.contains("3225") && (fp.contains("CRYSTAL") || fp.contains("XTAL")) {
        Some("Crystal.3dshapes/Crystal_SMD_3225-4Pin_3.2x2.5mm.step")
    } else if fp.starts_with("SW_PUSH")
        || fp.starts_with("SW_TACT")
        || fp.starts_with("TACT_SWITCH")
    {
        Some("Button_Switch_SMD.3dshapes/SW_SPST_TL3342.step")
    } else {
        None
    };
    if let Some(rel) = static_rel {
        let mut full = String::with_capacity(KICAD8_3D_PREFIX.len() + rel.len());
        full.push_str(KICAD8_3D_PREFIX);
        full.push_str(rel);
        return Some((full, (0, 0, 0)));
    }

    // 4. Dynamic pin-count KiCad 8 3D models (JST_SH, JST_PH, and 2.54 mm PinHeader families)
    if let Some(rest) = fp.strip_prefix("JST_SH") {
        let n = rest
            .strip_prefix("_SM")
            .and_then(parse_leading_uint)
            .or_else(|| rest.strip_prefix('_').and_then(parse_leading_uint))
            .map(|(v, _)| v)
            .unwrap_or_else(|| {
                comp.pads
                    .iter()
                    .filter(|p| p.hole_type == HoleType::None && !p.id.starts_with("SH"))
                    .count()
            });
        if (2..=15).contains(&n) {
            return Some((
                format!(
                    "{}Connector_JST.3dshapes/JST_SH_SM{:02}B-SRSS-TB_1x{:02}-1MP_P1.00mm_Horizontal.step",
                    KICAD8_3D_PREFIX, n, n
                ),
                (0, 0, 0),
            ));
        }
    } else if let Some(rest) = fp.strip_prefix("JST_PH") {
        let n = rest
            .strip_prefix("_B")
            .and_then(parse_leading_uint)
            .or_else(|| rest.strip_prefix('_').and_then(parse_leading_uint))
            .map(|(v, _)| v)
            .unwrap_or(comp.pads.len());
        if (2..=16).contains(&n) {
            return Some((
                format!(
                    "{}Connector_JST.3dshapes/JST_PH_B{}B-PH-K_1x{:02}_P2.00mm_Vertical.step",
                    KICAD8_3D_PREFIX, n, n
                ),
                (0, 0, 0),
            ));
        }
    } else if let Some((is_tracera_hdr, rest)) = fp
        .strip_prefix("HEADER_")
        .map(|r| (true, r))
        .or_else(|| fp.strip_prefix("PINHEADER_").map(|r| (false, r)))
    {
        if let Some((a, after_a)) = parse_leading_uint(rest) {
            if let Some((b, _)) = after_a.strip_prefix('X').and_then(parse_leading_uint) {
                let (r, c) = if a <= b { (a, b) } else { (b, a) };
                if (r == 1 || r == 2) && (1..=40).contains(&c) {
                    // Verify actual pad pitch is ~2.54 mm (2.40..=2.68 mm) before mapping to P2.54mm model
                    let pitch_ok = if comp.pads.len() < 2 {
                        true
                    } else {
                        let mut min_d2 = i128::MAX;
                        for i in 0..comp.pads.len() {
                            for j in (i + 1)..comp.pads.len() {
                                let d2 = dist_sq128(comp.pads[i].pos, comp.pads[j].pos);
                                if d2 > 0 && d2 < min_d2 {
                                    min_d2 = d2;
                                }
                            }
                        }
                        min_d2 < i128::MAX && (2_400_000..=2_680_000).contains(&isqrt128(min_d2))
                    };
                    if pitch_ok {
                        let rz = if is_tracera_hdr && a <= b && c > 1 { 90_000 } else { 0 };
                        return Some((
                            format!(
                                "{}Connector_PinHeader_2.54mm.3dshapes/PinHeader_{}x{:02}_P2.54mm_Vertical.step",
                                KICAD8_3D_PREFIX, r, c
                            ),
                            (0, 0, rz),
                        ));
                    }
                }
            }
        }
    }
    None
}

#[inline(never)]
fn resolve_kicad_3d_model(comp: &Component) -> Option<Model3dRef> {
    if let Some(ref m) = comp.model3d {
        let clean = sanitize_model_path(&m.path);
        if !clean.is_empty() {
            return Some(Model3dRef {
                path: clean,
                offset_nm: m.offset_nm,
                rot_mdeg: m.rot_mdeg,
            });
        }
    }
    default_kicad_3d_model(comp).map(|(path, rot_mdeg)| Model3dRef {
        path,
        offset_nm: (0, 0, 0),
        rot_mdeg,
    })
}

#[inline(never)]
fn push_kicad_model(out: &mut String, m: &Model3dRef) {
    let nm_to_mm4 = |nm: i64| -> i64 {
        if nm >= 0 {
            (nm + 50) / 100
        } else {
            (nm - 50) / 100
        }
    };
    out.push_str("    (model \"");
    out.push_str(&m.path);
    out.push_str("\" (offset (xyz ");
    push_fixed_trimmed(out, nm_to_mm4(m.offset_nm.0), 10_000);
    out.push(' ');
    push_fixed_trimmed(out, nm_to_mm4(m.offset_nm.1), 10_000);
    out.push(' ');
    push_fixed_trimmed(out, nm_to_mm4(m.offset_nm.2), 10_000);
    out.push_str(")) (scale (xyz 1 1 1)) (rotate (xyz ");
    push_fixed_trimmed(out, m.rot_mdeg.0 as i64, 1_000);
    out.push(' ');
    push_fixed_trimmed(out, m.rot_mdeg.1 as i64, 1_000);
    out.push(' ');
    push_fixed_trimmed(out, m.rot_mdeg.2 as i64, 1_000);
    out.push_str(")))\n");
}

/// One KiCad `(filled_polygon (layer ..) (pts ..))` line. Same sheet offset / Y-flip as `to_k`
/// but at full nm precision (KiCad's internal unit) so the fill round-trips bit-exactly.
fn write_filled_polygon(out: &mut String, layer: &str, ring: &[Pt], max_y: i64) {
    if ring.len() < 3 {
        return;
    }
    let mm = |nm: i64| {
        let s = fmt_nm_mm(nm, 6);
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    };
    let _ = write!(out, "    (filled_polygon (layer \"{}\") (pts", layer);
    for &p in ring {
        let _ = write!(out, " (xy {} {})", mm(SHEET_OFFSET_NM + p.x), mm(SHEET_OFFSET_NM + (max_y - p.y)));
    }
    out.push_str("))\n");
}

/// KiCad stores each filled area as ONE fractured outline: every hole is bridged into the outer
/// ring by a zero-width slit. Holes are merged right-to-left (by rightmost vertex), each via a
/// horizontal ray to +x that hits the nearest edge of the ring merged so far, so no slit crosses
/// copper or another hole. Pure integer, deterministic.
#[inline(never)]
fn fracture_pour_shape(outer: &[Pt], holes: &[Vec<Pt>]) -> Vec<Pt> {
    let mut ring: Vec<Pt> = outer.to_vec();
    if tracera_core::polygon_area_2x(&ring) < 0 {
        ring.reverse();
    }
    let rightmost = |h: &[Pt]| (0..h.len()).max_by_key(|&i| (h[i].x, h[i].y, std::cmp::Reverse(i))).unwrap_or(0);
    let mut hs: Vec<&Vec<Pt>> = holes.iter().filter(|h| h.len() >= 3).collect();
    tracera_core::compact_sort_by_key(&mut hs, |h| {
        let p = h[rightmost(h)];
        std::cmp::Reverse((p.x, p.y))
    });
    for h in hs {
        let mut h = h.clone();
        if tracera_core::polygon_area_2x(&h) > 0 {
            h.reverse();
        }
        let pi = rightmost(&h);
        let p = h[pi];
        let n = ring.len();
        let mut best: Option<(i64, usize)> = None;
        for i in 0..n {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            if a.y == b.y || p.y < a.y.min(b.y) || p.y > a.y.max(b.y) {
                continue;
            }
            let x = a.x + ((p.y - a.y) as i128 * (b.x - a.x) as i128 / (b.y - a.y) as i128) as i64;
            if x >= p.x && best.is_none_or(|(bx, _)| x < bx) {
                best = Some((x, i));
            }
        }
        let Some((x, i)) = best else {
            continue;
        };
        let xp = Pt::new(x, p.y);
        let mut ins = vec![xp];
        ins.extend(h[pi..].iter().chain(h[..pi].iter()).copied());
        ins.push(p);
        ins.push(xp);
        ring.splice(i + 1..i + 1, ins);
    }
    ring.dedup();
    while ring.len() > 1 && ring.first() == ring.last() {
        ring.pop();
    }
    ring
}

/// Pure-integer Sutherland-Hodgman polygon clip against an axis-aligned rectangle (for bounded split pours).
fn clip_poly_to_rect(poly: &[Pt], r: RectNm) -> Vec<Pt> {
    fn clip_edge<F, I>(pts: &[Pt], inside: F, intersect: I) -> Vec<Pt>
    where
        F: Fn(Pt) -> bool,
        I: Fn(Pt, Pt) -> Pt,
    {
        if pts.is_empty() {
            return Vec::new();
        }
        let mut out = Vec::with_capacity(pts.len() + 2);
        let mut prev = *pts.last().unwrap();
        let mut prev_in = inside(prev);
        for &curr in pts {
            let curr_in = inside(curr);
            if curr_in {
                if !prev_in {
                    out.push(intersect(prev, curr));
                }
                out.push(curr);
            } else if prev_in {
                out.push(intersect(prev, curr));
            }
            prev = curr;
            prev_in = curr_in;
        }
        out
    }
    let lerp_x = |a: Pt, b: Pt, x: i64| -> Pt {
        let dx = (b.x - a.x) as i128;
        if dx == 0 {
            return Pt::new(x, a.y);
        }
        let y = a.y as i128 + ((b.y - a.y) as i128) * ((x - a.x) as i128) / dx;
        Pt::new(x, y as i64)
    };
    let lerp_y = |a: Pt, b: Pt, y: i64| -> Pt {
        let dy = (b.y - a.y) as i128;
        if dy == 0 {
            return Pt::new(a.x, y);
        }
        let x = a.x as i128 + ((b.x - a.x) as i128) * ((y - a.y) as i128) / dy;
        Pt::new(x as i64, y)
    };
    let p = clip_edge(poly, |p| p.x >= r.min_x, |a, b| lerp_x(a, b, r.min_x));
    let p = clip_edge(&p, |p| p.x <= r.max_x, |a, b| lerp_x(a, b, r.max_x));
    let p = clip_edge(&p, |p| p.y >= r.min_y, |a, b| lerp_y(a, b, r.min_y));
    let p = clip_edge(&p, |p| p.y <= r.max_y, |a, b| lerp_y(a, b, r.max_y));
    let mut dedup: Vec<Pt> = Vec::with_capacity(p.len());
    for pt in p {
        if dedup.last().copied() != Some(pt) {
            dedup.push(pt);
        }
    }
    while dedup.len() >= 2 && dedup.first() == dedup.last() {
        dedup.pop();
    }
    dedup
}

pub fn export_kicad_pcb(state: &BoardState) -> Result<String, CoreError> {
    let expanded;
    let state = if state.panel.is_some() {
        expanded = expand_panel(state)?;
        &expanded
    } else {
        state
    };
    let outline = state
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::from_str("board(...) required before .kicad_pcb export"))?;
    let board_bb = outline.bbox();

    let to_k = |p: Pt| -> (String, String) {
        let kx = SHEET_OFFSET_NM + p.x;
        let ky = SHEET_OFFSET_NM + (board_bb.max_y - p.y);
        (fmt_nm_mm(kx, 4), fmt_nm_mm(ky, 4))
    };

    // Resolve hoisted auto-refdes labels (compute locally if direct export call lacks them).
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
    let auto_ref_list: Vec<(&str, &SilkLabel)> = labels
        .iter()
        .filter_map(|lbl| lbl.auto_refdes.as_deref().map(|rd| (rd, lbl)))
        .collect();

    let net_names: Vec<&str> = state.nets.keys().map(String::as_str).collect();
    let net_id_of = |name: &str| -> Option<usize> {
        net_names.binary_search(&name).ok().map(|idx| idx + 1)
    };

    let td_clause = state.teardrops_cfg.map(fmt_teardrops_kicad8);

    let mut out = String::with_capacity(16_384);
    let _ = writeln!(out, "(kicad_pcb");
    let _ = writeln!(out, "  (version 20240108)");
    let _ = writeln!(out, "  (generator \"tracera\")");
    let _ = writeln!(out, "  (generator_version \"0.1.0\")");
    let _ = writeln!(
        out,
        "  (general (thickness {}) (legacy_teardrops no))",
        fmt_nm_mm(outline.thickness_nm, 2)
    );
    let _ = writeln!(out, "  (paper \"A4\")");
    let _ = writeln!(out, "  (layers");
    for &layer in Layer::all_for_count(outline.layer_count) {
        let _ = writeln!(
            out,
            "    ({} \"{}\" signal)",
            layer.kicad_id(),
            layer.kicad_name()
        );
    }
    let _ = writeln!(out, "    (34 \"B.Paste\" user)");
    let _ = writeln!(out, "    (35 \"F.Paste\" user)");
    let _ = writeln!(out, "    (36 \"B.SilkS\" user)");
    let _ = writeln!(out, "    (37 \"F.SilkS\" user)");
    let _ = writeln!(out, "    (38 \"B.Mask\" user)");
    let _ = writeln!(out, "    (39 \"F.Mask\" user)");
    if !outline.vscore_lines.is_empty() {
        let _ = writeln!(out, "    (40 \"User.Drawings\" user)");
    }
    let any_cpl_offset = state
        .components
        .values()
        .any(|c| c.cpl_rot_offset_mdeg != 0 || c.cpl_xy_offset_nm != Pt::new(0, 0));
    let _ = writeln!(out, "    (44 \"Edge.Cuts\" user)");
    let _ = writeln!(out, "    (46 \"B.CrtYd\" user)");
    let _ = writeln!(out, "    (47 \"F.CrtYd\" user)");
    if any_cpl_offset {
        let _ = writeln!(out, "    (49 \"F.Fab\" user)");
    }
    let _ = writeln!(out, "  )");
    if outline.layer_count >= 4 {
        let stackup = if outline.stackup.layer_count() == outline.layer_count {
            outline.stackup
        } else {
            match outline.layer_count {
                8.. => StackupKind::Jlc08161h3313,
                6..=7 => StackupKind::Jlc06161h3313,
                _ => StackupKind::Jlc04161h7628,
            }
        };
        let layers = Layer::all_for_count(outline.layer_count);
        let diels = stackup.dielectrics();
        let outer_cu_nm: i64 = if outline.copper_oz >= 2 { 70_000 } else { 35_000 };
        let outer_cu = if outline.copper_oz >= 2 { "0.07" } else { "0.035" };
        let inner_cu_nm: i64 = 15_200;
        let mut prepreg_sum: i64 = 0;
        let mut nom_core_sum: i64 = 0;
        let mut core_count: i64 = 0;
        for dl in diels {
            if dl.is_core {
                nom_core_sum += dl.thickness_nm;
                core_count += 1;
            } else {
                prepreg_sum += dl.thickness_nm;
            }
        }
        let non_core_nm = 2 * outer_cu_nm
            + ((layers.len() as i64 - 2).max(0)) * inner_cu_nm
            + 20_000
            + prepreg_sum;
        let avail_core_nm = (outline.thickness_nm - non_core_nm).max(100_000 * core_count.max(1));

        let _ = writeln!(out, "  (setup");
        let _ = writeln!(out, "    (stackup");
        let _ = writeln!(out, "      (layer \"F.SilkS\" (type \"Top Silk Screen\"))");
        let _ = writeln!(out, "      (layer \"F.Paste\" (type \"Top Solder Paste\"))");
        let _ = writeln!(out, "      (layer \"F.Mask\" (type \"Top Solder Mask\") (thickness 0.01))");
        for (i, &layer) in layers.iter().enumerate() {
            let cu_t = if layer.is_outer() { outer_cu } else { "0.0152" };
            let _ = writeln!(
                out,
                "      (layer \"{}\" (type \"copper\") (thickness {}))",
                layer.kicad_name(),
                cu_t
            );
            if let Some(dl) = diels.get(i) {
                let er = (dl.er_x100 as f64) / 100.0;
                if dl.is_core {
                    let core_nm = if outline.thickness_nm == 1_600_000 {
                        dl.thickness_nm
                    } else {
                        (((dl.thickness_nm as i128) * (avail_core_nm as i128))
                            / (nom_core_sum.max(1) as i128)) as i64
                    }
                    .max(100_000);
                    let _ = writeln!(
                        out,
                        "      (layer \"dielectric {}\" (type \"core\") (thickness {}) (material \"FR4\") (epsilon_r {}) (loss_tangent 0.02))",
                        i + 1,
                        fmt_nm_mm(core_nm, 3),
                        er
                    );
                } else {
                    let _ = writeln!(
                        out,
                        "      (layer \"dielectric {}\" (type \"prepreg\") (thickness {}) (material \"FR4\") (epsilon_r {}) (loss_tangent 0.02))",
                        i + 1,
                        fmt_nm_mm(dl.thickness_nm, 4),
                        er
                    );
                }
            }
        }
        let _ = writeln!(out, "      (layer \"B.Mask\" (type \"Bottom Solder Mask\") (thickness 0.01))");
        let _ = writeln!(out, "      (layer \"B.Paste\" (type \"Bottom Solder Paste\"))");
        let _ = writeln!(out, "      (layer \"B.SilkS\" (type \"Bottom Silk Screen\"))");
        let _ = writeln!(out, "      (copper_finish \"HAL lead-free\")");
        let _ = writeln!(out, "      (dielectric_constraints no)");
        let _ = writeln!(out, "    )");
        let _ = writeln!(
            out,
            "    (pad_to_mask_clearance {})",
            fmt_nm_mm(state.rules.mask_expansion_nm, 4)
        );
        let _ = writeln!(out, "  )");
    } else {
        let _ = writeln!(
            out,
            "  (setup (pad_to_mask_clearance {}))",
            fmt_nm_mm(state.rules.mask_expansion_nm, 4)
        );
    }

    // Mandatory net-0 empty sentinel
    let _ = writeln!(out, "  (net 0 \"\")");
    for (idx, &name) in net_names.iter().enumerate() {
        let _ = writeln!(out, "  (net {} \"{}\")", idx + 1, kicad_escape(name));
    }

    // Board outline & cutouts on Edge.Cuts
    let mut emit_edge_poly = |poly: &[Pt], tag: &str| {
        for i in 0..poly.len() {
            let (x1, y1) = to_k(poly[i]);
            let (x2, y2) = to_k(poly[(i + 1) % poly.len()]);
            let _ = writeln!(
                out,
                "  (gr_line (start {} {}) (end {} {}) (stroke (width 0.1) (type default)) (layer \"Edge.Cuts\") (uuid \"{}\"))",
                x1, y1, x2, y2, det_uuid(&format!("edge:{}:{}", tag, i))
            );
        }
    };
    emit_edge_poly(&outline.outer, "outer");
    for (ci, cut) in outline.cutouts.iter().enumerate() {
        emit_edge_poly(cut, &format!("cut{}", ci));
    }
    for (vi, &(a, b)) in outline.vscore_lines.iter().enumerate() {
        let (x1, y1) = to_k(a);
        let (x2, y2) = to_k(b);
        let _ = writeln!(
            out,
            "  (gr_line (start {} {}) (end {} {}) (stroke (width 0.15) (type dash)) (layer \"User.Drawings\") (uuid \"{}\"))",
            x1, y1, x2, y2, det_uuid(&format!("vscore:{}", vi))
        );
    }

    // Footprints (Y-flipped local coords, board-absolute pad rotations, pre-mirrored B.Cu)
    let kmap = kicad_ref_map(state);
    for comp in state.components.values() {
        let (fx, fy) = to_k(comp.pos);
        let frot = norm_mdeg(comp.rot_mdeg);
        let layer_s = comp.side.kicad_name();
        let silk_s = if comp.is_bottom() { "B.SilkS" } else { "F.SilkS" };
        let crtyd_s = if comp.is_bottom() { "B.CrtYd" } else { "F.CrtYd" };
        let paste_s = if comp.is_bottom() { "B.Paste" } else { "F.Paste" };
        let fp_uuid = det_uuid(&format!("fp:{}", comp.refdes));
        let kref = kmap
            .get(&comp.refdes)
            .map(String::as_str)
            .unwrap_or(comp.refdes.as_str());
        let board_only = is_board_only_for_kicad(state, comp);
        let _ = writeln!(
            out,
            "  (footprint \"tracera:{}\" (layer \"{}\") (uuid \"{}\") (at {} {} {})",
            kicad_escape(&comp.footprint_name),
            layer_s,
            fp_uuid,
            fx,
            fy,
            fmt_deg_kicad(frot)
        );
        if !board_only {
            let _ = writeln!(out, "    (path \"/{}\")", fp_uuid);
        }
        let mirror_j = if comp.is_bottom() { " (justify mirror)" } else { "" };
        if let Some((_, lbl)) = auto_ref_list
            .iter()
            .find(|(rd, _)| *rd == comp.refdes.as_str())
        {
            let delta_world = lbl.pos.sub(comp.pos);
            let p_unrot = rotate_pt(delta_world, -frot);
            let rx = p_unrot.x;
            let ry = -p_unrot.y;
            let _ = writeln!(
                out,
                "    (property \"Reference\" \"{}\" (at {} {} {}) (layer \"{}\") (uuid \"{}\") (effects (font (size {} {}) (thickness {})){}))",
                kicad_escape(kref),
                fmt_nm_mm(rx, 4),
                fmt_nm_mm(ry, 4),
                fmt_deg_kicad(lbl.rot_mdeg),
                silk_s,
                det_uuid(&format!("fp:{}:ref", comp.refdes)),
                fmt_nm_mm(lbl.size_nm, 3),
                fmt_nm_mm(lbl.size_nm, 3),
                fmt_nm_mm(lbl.stroke_nm, 3),
                mirror_j
            );
        } else {
            let hide_s = if comp.mount_type == MountType::Mech {
                " (hide yes)"
            } else {
                ""
            };
            let _ = writeln!(
                out,
                "    (property \"Reference\" \"{}\" (at 0 -1.5 {}) (layer \"{}\"){} (uuid \"{}\") (effects (font (size 1 1) (thickness 0.15)){}))",
                kicad_escape(kref),
                fmt_deg_kicad(frot),
                silk_s,
                hide_s,
                det_uuid(&format!("fp:{}:ref", comp.refdes)),
                mirror_j
            );
        }
        let val_s = if comp.value.is_empty() {
            comp.footprint_name.as_str()
        } else {
            comp.value.as_str()
        };
        let _ = writeln!(
            out,
            "    (property \"Value\" \"{}\" (at 0 1.5 {}) (layer \"{}\") (hide yes) (uuid \"{}\") (effects (font (size 1 1) (thickness 0.15)){}))",
            kicad_escape(val_s),
            fmt_deg_kicad(frot),
            silk_s,
            det_uuid(&format!("fp:{}:val", comp.refdes)),
            mirror_j
        );
        if kref != comp.refdes {
            let _ = writeln!(
                out,
                "    (property \"Tracera_Ref\" \"{}\" (at 0 0 {}) (layer \"{}\") (hide yes) (uuid \"{}\") (effects (font (size 1 1) (thickness 0.15)){}))",
                kicad_escape(&comp.refdes),
                fmt_deg_kicad(frot),
                silk_s,
                det_uuid(&format!("fp:{}:tref", comp.refdes)),
                mirror_j
            );
        }
        if comp.cpl_rot_offset_mdeg != 0 {
            let _ = writeln!(
                out,
                "    (property \"Tracera_Cpl_Rot_Mdeg\" \"{}\" (at 0 0 0) (layer \"F.Fab\") (hide yes) (uuid \"{}\") (effects (font (size 1 1) (thickness 0.15))))",
                comp.cpl_rot_offset_mdeg,
                det_uuid(&format!("fp:{}:cpl_rot", comp.refdes))
            );
        }
        if comp.cpl_xy_offset_nm != Pt::new(0, 0) {
            let _ = writeln!(
                out,
                "    (property \"Tracera_Cpl_Xy_Nm\" \"{},{}\" (at 0 0 0) (layer \"F.Fab\") (hide yes) (uuid \"{}\") (effects (font (size 1 1) (thickness 0.15))))",
                comp.cpl_xy_offset_nm.x,
                comp.cpl_xy_offset_nm.y,
                det_uuid(&format!("fp:{}:cpl_xy", comp.refdes))
            );
        }
        let attr_s = if board_only {
            if comp.dnp { "board_only dnp" } else { "board_only" }
        } else {
            let is_tht = comp.mount_type == MountType::Tht
                || (comp.mount_type == MountType::Mech
                    && comp.pads.iter().any(|p| p.hole_type == HoleType::Pth));
            match (is_tht, comp.dnp) {
                (true, true) => "through_hole dnp",
                (true, false) => "through_hole",
                (false, true) => "smd dnp",
                (false, false) => "smd",
            }
        };
        let _ = writeln!(out, "    (attr {})", attr_s);

        // Footprint courtyard rectangle(s) (F.CrtYd / B.CrtYd): the main rect plus one closed
        // rect per `courtyard_extra` piece; KiCad unions them (re-import restitches the same outline).
        for (ci, cr) in std::iter::once(&comp.courtyard).chain(comp.courtyard_extra.iter()).enumerate() {
            if cr.width() <= 0 || cr.height() <= 0 {
                continue;
            }
            let (cx1, cx2) = if comp.is_bottom() { (-cr.max_x, -cr.min_x) } else { (cr.min_x, cr.max_x) };
            let (cy1, cy2) = (-cr.max_y, -cr.min_y);
            let key = if ci == 0 { format!("fp:{}:crtyd", comp.refdes) } else { format!("fp:{}:crtyd{}", comp.refdes, ci) };
            let _ = writeln!(
                out,
                "    (fp_rect (start {} {}) (end {} {}) (stroke (width 0.05) (type default)) (fill none) (layer \"{}\") (uuid \"{}\"))",
                fmt_nm_mm(cx1, 4),
                fmt_nm_mm(cy1, 4),
                fmt_nm_mm(cx2, 4),
                fmt_nm_mm(cy2, 4),
                crtyd_s,
                det_uuid(&key)
            );
        }

        for (si, sp) in comp.silk.iter().enumerate() {
            match *sp {
                SilkPrimitive::Line { a, b, width_nm } => {
                    let ax = if comp.is_bottom() { -a.x } else { a.x };
                    let bx = if comp.is_bottom() { -b.x } else { b.x };
                    let _ = writeln!(
                        out,
                        "    (fp_line (start {} {}) (end {} {}) (stroke (width {}) (type default)) (layer \"{}\") (uuid \"{}\"))",
                        fmt_nm_mm(ax, 4),
                        fmt_nm_mm(-a.y, 4),
                        fmt_nm_mm(bx, 4),
                        fmt_nm_mm(-b.y, 4),
                        fmt_nm_mm(width_nm, 3),
                        silk_s,
                        det_uuid(&format!("fp:{}:silk:{}", comp.refdes, si))
                    );
                }
                SilkPrimitive::Circle {
                    center,
                    radius_nm,
                    width_nm,
                    filled,
                } => {
                    let cx = if comp.is_bottom() { -center.x } else { center.x };
                    let cy = -center.y;
                    let ex = cx + radius_nm;
                    let fill_s = if filled { "solid" } else { "none" };
                    let sw_nm = if filled { 0 } else { width_nm.max(100_000) };
                    let _ = writeln!(
                        out,
                        "    (fp_circle (center {} {}) (end {} {}) (stroke (width {}) (type default)) (fill {}) (layer \"{}\") (uuid \"{}\"))",
                        fmt_nm_mm(cx, 4),
                        fmt_nm_mm(cy, 4),
                        fmt_nm_mm(ex, 4),
                        fmt_nm_mm(cy, 4),
                        fmt_nm_mm(sw_nm, 3),
                        fill_s,
                        silk_s,
                        det_uuid(&format!("fp:{}:silk:{}", comp.refdes, si))
                    );
                }
            }
        }

        for (pi, pad) in comp.pads.iter().enumerate() {
            // Board-absolute pad rotation (§6)!
            let prot = comp.pad_world_rot(pad);
            let paste_only = pad.hole_type == HoleType::None
                && !pad.has_copper()
                && !pad.paste_apertures.is_empty();
            let custom_paste = !comp.dnp
                && pad.hole_type == HoleType::None
                && !pad.paste_apertures.is_empty()
                && (paste_only
                    || !(pad.paste_apertures.len() == 1
                        && pad.paste_apertures[0].center() == Pt::new(0, 0)
                        && (pad.paste_apertures[0].width() - pad.size.0).abs() <= 2_000
                        && (pad.paste_apertures[0].height() - pad.size.1).abs() <= 2_000));
            if !paste_only {
                let px = if comp.is_bottom() { -pad.pos.x } else { pad.pos.x };
                let py = -pad.pos.y; // KiCad local Y-down!
                let ptype = match pad.hole_type {
                    HoleType::None => "smd",
                    HoleType::Pth => "thru_hole",
                    HoleType::Npth => "np_thru_hole",
                };
                let shape_s = match (pad.hole_type, pad.slot_nm.filter(|&(w, l)| w > 0 && l > 0)) {
                    (HoleType::Npth, Some((sw, sl))) => {
                        if sw == sl {
                            "circle"
                        } else {
                            "oval"
                        }
                    }
                    _ => match pad.shape {
                        PadShape::Rect => "rect",
                        PadShape::RoundedRect { .. } => "roundrect",
                        PadShape::Circle if pad.size.0 == pad.size.1 => "circle",
                        PadShape::Circle | PadShape::Obround => "oval",
                    },
                };
                let layers_s = match pad.hole_type {
                    HoleType::Pth => "\"*.Cu\" \"*.Mask\"".to_string(),
                    HoleType::Npth => "\"*.Cu\" \"*.Mask\"".to_string(),
                    HoleType::None => {
                        if comp.is_bottom() {
                            if comp.dnp || pad.paste_apertures.is_empty() || custom_paste {
                                "\"B.Cu\" \"B.Mask\"".to_string()
                            } else {
                                "\"B.Cu\" \"B.Paste\" \"B.Mask\"".to_string()
                            }
                        } else if comp.dnp || pad.paste_apertures.is_empty() || custom_paste {
                            "\"F.Cu\" \"F.Mask\"".to_string()
                        } else {
                            "\"F.Cu\" \"F.Paste\" \"F.Mask\"".to_string()
                        }
                    }
                };
                let mut extra = String::new();
                if pad.hole_type != HoleType::None {
                    if let Some((sw, sl)) = pad.slot_nm.filter(|&(w, l)| w > 0 && l > 0) {
                        // Mandatory `oval` keyword for KiCad 8 plated slots!
                        let _ = write!(
                            extra,
                            " (drill oval {} {})",
                            fmt_nm_mm(sw, 4),
                            fmt_nm_mm(sl, 4)
                        );
                    } else if pad.drill_nm > 0 {
                        let _ = write!(extra, " (drill {})", fmt_nm_mm(pad.drill_nm, 4));
                    }
                }
                if shape_s == "roundrect" {
                    if let PadShape::RoundedRect { radius_nm } = pad.shape {
                        let min_d = pad.size.0.min(pad.size.1).max(1) as f64;
                        let ratio = ((radius_nm as f64) / min_d).clamp(0.0, 0.5);
                        let _ = write!(extra, " (roundrect_rratio {:.3})", ratio);
                    }
                }
                if let Some(mexp) = pad.mask_expansion_nm {
                    let _ = write!(extra, " (solder_mask_margin {})", fmt_nm_mm(mexp, 4));
                    if mexp > state.rules.mask_expansion_nm {
                        // Preserve a copper-free contrast ring (e.g. around optical fiducials)
                        // so top/bottom pours never enter the oversized soldermask aperture.
                        let pad_clr = mexp + state.rules.min_mask_bridge_nm + 50_000;
                        let _ = write!(extra, " (clearance {})", fmt_nm_mm(pad_clr, 4));
                    }
                }
                let is_fine_or_bga_smd = pad.hole_type == HoleType::None
                    && (pad.fine_pitch
                        || (pad.shape == PadShape::Circle
                            && pad.size.0 == pad.size.1
                            && pad.size.0 <= 500_000));
                if (!pad.thermal_relief || is_fine_or_bga_smd) && pad.has_copper() {
                    let _ = write!(extra, " (zone_connect 2)");
                }
                if let Some(net_name) = state.pad_net(&comp.refdes, &pad.id) {
                    if let Some(nid) = net_id_of(net_name) {
                        let _ = write!(extra, " (net {} \"{}\")", nid, kicad_escape(net_name));
                    }
                }
                if let Some((pf, _)) = comp
                    .pin_aliases
                    .iter()
                    .find(|(alias, ids)| {
                        matches!(alias.as_str(), "A" | "K")
                            && ids.len() == 1
                            && ids[0] == pad.id
                    })
                {
                    let _ = write!(extra, " (pinfunction \"{}\")", kicad_escape(pf));
                }
                if pad.hole_type == HoleType::Pth && !pad.thermal_relief && pad.has_copper() {
                    if let (Some(ref td), Some(net_name)) =
                        (&td_clause, state.pad_net(&comp.refdes, &pad.id))
                    {
                        if has_accepted_teardrop(
                            &state.teardrops,
                            comp.pad_world_pos(pad),
                            net_name,
                            None,
                        ) {
                            extra.push_str(td);
                        }
                    }
                }
                let (size_x, size_y) =
                    if pad.hole_type == HoleType::Npth && (pad.size.0 <= 0 || pad.size.1 <= 0) {
                        pad.slot_nm
                            .filter(|&(w, l)| w > 0 && l > 0)
                            .unwrap_or((pad.drill_nm, pad.drill_nm))
                    } else {
                        pad.size
                    };
                let pad_num = if !board_only && pad.hole_type == HoleType::Npth {
                    ""
                } else {
                    pad.id.as_str()
                };
                let _ = writeln!(
                    out,
                    "    (pad \"{}\" {} {} (at {} {} {}) (size {} {}){} (layers {}) (uuid \"{}\"))",
                    kicad_escape(pad_num),
                    ptype,
                    shape_s,
                    fmt_nm_mm(px, 4),
                    fmt_nm_mm(py, 4),
                    fmt_deg_kicad(prot),
                    fmt_nm_mm(size_x, 4),
                    fmt_nm_mm(size_y, 4),
                    extra,
                    layers_s,
                    det_uuid(&format!("fp:{}:pad:{}:{}", comp.refdes, pad.id, pi))
                );
            }
            // Segmented paste-only sub-pads (e.g. QFN ePad stencil windows) and standalone paste-only pads
            if custom_paste {
                for (pai, pa) in pad.paste_apertures.iter().enumerate() {
                    if pa.width() <= 0 || pa.height() <= 0 {
                        continue;
                    }
                    let local_c = pad.pos.add(rotate_pt(pa.center(), pad.rot_mdeg));
                    let pax = if comp.is_bottom() { -local_c.x } else { local_c.x };
                    let pay = -local_c.y;
                    let _ = writeln!(
                        out,
                        "    (pad \"\" smd rect (at {} {} {}) (size {} {}) (layers \"{}\") (uuid \"{}\"))",
                        fmt_nm_mm(pax, 4),
                        fmt_nm_mm(pay, 4),
                        fmt_deg_kicad(prot),
                        fmt_nm_mm(pa.width(), 4),
                        fmt_nm_mm(pa.height(), 4),
                        paste_s,
                        det_uuid(&format!("fp:{}:pad:{}:{}:paste:{}", comp.refdes, pad.id, pi, pai))
                    );
                }
            }
        }
        if let Some(model) = resolve_kicad_3d_model(comp) {
            push_kicad_model(&mut out, &model);
        }
        let _ = writeln!(out, "  )");
    }

    // Tracks
    for (ti, trk) in state.tracks.iter().enumerate() {
        let (x1, y1) = to_k(trk.a);
        let (x2, y2) = to_k(trk.b);
        let nid = net_id_of(&trk.net).unwrap_or(0);
        let _ = writeln!(
            out,
            "  (segment (start {} {}) (end {} {}) (width {}) (layer \"{}\") (net {}) (uuid \"{}\"))",
            x1,
            y1,
            x2,
            y2,
            fmt_nm_mm(trk.width_nm, 4),
            trk.layer.kicad_name(),
            nid,
            det_uuid(&format!("seg:{}:{}:{}", trk.net, trk.layer.as_str(), ti))
        );
    }

    // Vias (+ KiCad 8.0 native teardrops ONLY for vias with an accepted teardrop in state.teardrops
    //       + valid 20240108 mask circles for untented vias)
    let lc = outline.layer_count;
    for (vi, v) in state.all_vias().into_iter().enumerate() {
        let (vx, vy) = to_k(v.pos);
        let nid = net_id_of(&v.net).unwrap_or(0);
        let td_str = match td_clause.as_deref() {
            Some(td) if has_accepted_teardrop(&state.teardrops, v.pos, &v.net, Some((&v, lc))) => {
                td
            }
            _ => "",
        };
        let (kind_tok, l_upper, l_lower) = match v.kind {
            ViaKind::Through => ("", Layer::Top, Layer::Bottom),
            ViaKind::Blind | ViaKind::Buried => {
                // KiCad 8 uses `(via blind ...)` for BOTH blind and buried vias (NEVER `buried`!).
                let (a, b) = if v.start_layer.phys_pos(lc) <= v.end_layer.phys_pos(lc) {
                    (v.start_layer, v.end_layer)
                } else {
                    (v.end_layer, v.start_layer)
                };
                (" blind", a, b)
            }
            ViaKind::Micro => {
                let (a, b) = if v.start_layer.phys_pos(lc) <= v.end_layer.phys_pos(lc) {
                    (v.start_layer, v.end_layer)
                } else {
                    (v.end_layer, v.start_layer)
                };
                (" micro", a, b)
            }
        };
        let _ = writeln!(
            out,
            "  (via{} (at {} {}) (size {}) (drill {}) (layers \"{}\" \"{}\") (net {}){} (uuid \"{}\"))",
            kind_tok,
            vx,
            vy,
            fmt_nm_mm(v.outer_dia_nm, 4),
            fmt_nm_mm(v.drill_nm, 4),
            l_upper.kicad_name(),
            l_lower.kicad_name(),
            nid,
            td_str,
            det_uuid(&format!("via:{}:{}", v.net, vi))
        );
        let mask_r = v.outer_dia_nm / 2 + state.rules.mask_expansion_nm;
        if mask_r > 0 {
            let (ex, ey) = to_k(Pt::new(v.pos.x + mask_r, v.pos.y));
            if !v.tented_top && v.spans_layer(Layer::Top, lc) {
                let _ = writeln!(
                    out,
                    "  (gr_circle (center {} {}) (end {} {}) (stroke (width 0) (type default)) (fill solid) (layer \"F.Mask\") (uuid \"{}\"))",
                    vx,
                    vy,
                    ex,
                    ey,
                    det_uuid(&format!("via:{}:{}:fmask", v.net, vi))
                );
            }
            if !v.tented_bottom && v.spans_layer(Layer::Bottom, lc) {
                let _ = writeln!(
                    out,
                    "  (gr_circle (center {} {}) (end {} {}) (stroke (width 0) (type default)) (fill solid) (layer \"B.Mask\") (uuid \"{}\"))",
                    vx,
                    vy,
                    ex,
                    ey,
                    det_uuid(&format!("via:{}:{}:bmask", v.net, vi))
                );
            }
        }
    }

    // Copper pour zones. Materialized pours are emitted as pre-filled `(filled_polygon ...)` blocks
    // (one fractured outline per region of shapes ∪ thermal spokes) so `kicad-cli pcb drc` sees the
    // same copper as Tracera without a refill; each shape goes to the first zone with the same
    // net & layer whose bounds contain it.
    let mut fills: Vec<String> = vec![String::new(); state.plane_intents.len()];
    if !state.pours_dirty {
        // `materialize_pours` builds `pours[i]` from `plane_intents[i]`: map by index when that
        // holds (overlapping same-net bounded zones stay apart); otherwise (e.g. an imported
        // board) use the first same-net & layer zone whose bounds contain the shape.
        let by_index = state.pours.len() == state.plane_intents.len()
            && state.pours.iter().zip(state.plane_intents.iter()).all(|(p, it)| p.net == it.net && p.layer == it.layer);
        for (pi, pour) in state.pours.iter().enumerate() {
            let owner = |c: Pt| {
                if by_index {
                    return Some(pi);
                }
                state.plane_intents.iter().position(|it| {
                    it.net == pour.net
                        && it.layer == pour.layer
                        && if !it.polygon.is_empty() {
                            tracera_core::point_in_polygon(c, &it.polygon)
                        } else {
                            it.bounds.is_none_or(|b| b.contains_pt(c))
                        }
                })
            };
            let ln = pour.layer.kicad_name();
            for sh in tracera_route::pour_fill_regions(pour) {
                if let Some(zi) = owner(tracera_core::polygon_bbox(&sh.outer).center()) {
                    write_filled_polygon(&mut fills[zi], ln, &fracture_pour_shape(&sh.outer, &sh.holes), board_bb.max_y);
                }
            }
        }
    }
    for (zi, intent) in state.plane_intents.iter().enumerate() {
        let nid = net_id_of(&intent.net).unwrap_or(0);
        let clr_s = fmt_nm_mm(intent.clearance_nm, 4);
        let connect = if intent.thermal {
            format!(" (connect_pads (clearance {}))", clr_s)
        } else {
            format!(" (connect_pads yes (clearance {}))", clr_s)
        };
        let zone_poly: Vec<Pt> = if !intent.polygon.is_empty() {
            intent.polygon.clone()
        } else {
            match intent.bounds {
                Some(b) => clip_poly_to_rect(&outline.outer, b),
                None => outline.outer.clone(),
            }
        };
        if zone_poly.len() < 3 || tracera_core::polygon_area_2x(&zone_poly) == 0 {
            continue;
        }
        let _ = writeln!(
            out,
            "  (zone (net {}) (net_name \"{}\") (layer \"{}\") (uuid \"{}\") (hatch edge 0.5){} (min_thickness {}){} (thermal_gap {}) (thermal_bridge_width {}) (island_removal_mode 0))",
            nid,
            kicad_escape(&intent.net),
            intent.layer.kicad_name(),
            det_uuid(&format!("zone:{}:{}", intent.net, zi)),
            connect,
            fmt_nm_mm(state.rules.min_pour_width_nm, 3),
            // KiCad >= 6 inflates fills by min_thickness/2 unless `filled_areas_thickness no`.
            if fills[zi].is_empty() { " (fill" } else { " (filled_areas_thickness no) (fill yes" },
            fmt_nm_mm(intent.clearance_nm, 3),
            fmt_nm_mm(intent.spoke_width_nm, 3)
        );
        let _ = write!(out, "    (polygon (pts");
        for &p in &zone_poly {
            let (kx, ky) = to_k(p);
            let _ = write!(out, " (xy {} {})", kx, ky);
        }
        let _ = writeln!(out, "))");
        out.push_str(&fills[zi]);
        let _ = writeln!(out, "  )");
    }

    // Keepout rule areas
    for (ki, ko) in state.keepouts.iter().enumerate() {
        let active_ko_layers: Vec<&'static str> = Layer::all_for_count(outline.layer_count)
            .iter()
            .copied()
            .filter(|&l| ko.layers.applies_to(l))
            .map(Layer::kicad_name)
            .collect();
        if active_ko_layers.is_empty() {
            continue;
        }
        let layers_clause: String = if active_ko_layers.len() == 1 {
            format!("(layer \"{}\")", active_ko_layers[0])
        } else {
            let mut s = String::from("(layers");
            for name in active_ko_layers {
                s.push_str(" \"");
                s.push_str(name);
                s.push('"');
            }
            s.push(')');
            s
        };
        let is_screw_ko = ko.label.starts_with("screw_");
        let cu = if ko.block_copper { "not_allowed" } else { "allowed" };
        let pads_ko = if ko.block_copper && !is_screw_ko {
            "not_allowed"
        } else {
            "allowed"
        };
        let vi = if ko.block_vias { "not_allowed" } else { "allowed" };
        let fp = if ko.block_components && !is_screw_ko {
            "not_allowed"
        } else {
            "allowed"
        };
        let _ = writeln!(
            out,
            "  (zone (net 0) (net_name \"\") {} (uuid \"{}\") (name \"{}\") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25) (keepout (tracks {}) (vias {}) (pads {}) (copperpour {}) (footprints {})) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))",
            layers_clause,
            det_uuid(&format!("keepout:{}:{}", ko.label, ki)),
            kicad_escape(&ko.label),
            cu,
            vi,
            pads_ko,
            cu,
            fp
        );
        let pts: Vec<Pt> = match ko.shape {
            KeepoutShape::Rect(r) => vec![
                Pt::new(r.min_x, r.min_y),
                Pt::new(r.max_x, r.min_y),
                Pt::new(r.max_x, r.max_y),
                Pt::new(r.min_x, r.max_y),
            ],
            KeepoutShape::Circle { center, radius_nm } => {
                let segs = 24usize;
                (0..segs)
                    .map(|i| {
                        let a = (i as f64) * 2.0 * core::f64::consts::PI / (segs as f64);
                        Pt::new(
                            center.x + (radius_nm as f64 * a.cos()).round() as i64,
                            center.y + (radius_nm as f64 * a.sin()).round() as i64,
                        )
                    })
                    .collect()
            }
        };
        let _ = write!(out, "    (polygon (pts");
        for p in pts {
            let (kx, ky) = to_k(p);
            let _ = write!(out, " (xy {} {})", kx, ky);
        }
        let _ = writeln!(out, "))");
        let _ = writeln!(out, "  )");
    }

    // User silkscreen labels only (auto_refdes already placed on footprint Reference property!)
    for (li, lbl) in labels.iter().enumerate() {
        if lbl.auto_refdes.is_some() {
            continue;
        }
        let (lx, ly) = to_k(lbl.pos);
        let silk_l = if lbl.layer == Layer::Top { "F.SilkS" } else { "B.SilkS" };
        let mirror = if lbl.layer == Layer::Bottom { " (justify mirror)" } else { "" };
        let _ = writeln!(
            out,
            "  (gr_text \"{}\" (at {} {} {}) (layer \"{}\") (uuid \"{}\") (effects (font (size {} {}) (thickness {})){}))",
            kicad_escape(&lbl.text),
            lx,
            ly,
            fmt_deg_kicad(lbl.rot_mdeg),
            silk_l,
            det_uuid(&format!("lbl:{}", li)),
            fmt_nm_mm(lbl.size_nm, 3),
            fmt_nm_mm(lbl.size_nm, 3),
            fmt_nm_mm(lbl.stroke_nm, 3),
            mirror
        );
    }

    let _ = writeln!(out, ")");
    Ok(out)
}

/// Matching `.kicad_pro` (KiCad 8.0 `net_settings` schema v3) syncing Tracera's exact
/// `DesignRules` clearances and custom net classes for `kicad-cli pcb drc`.
pub fn export_kicad_pro(state: &BoardState) -> String {
    let expanded;
    let state = if state.panel.is_some() {
        if let Ok(exp) = expand_panel(state) {
            expanded = exp;
            &expanded
        } else {
            state
        }
    } else {
        state
    };
    let r = &state.rules;

    let mut classes_json = String::new();
    let _ = write!(
        classes_json,
        "      {{\n        \"clearance\": {},\n        \"name\": \"Default\",\n        \"track_width\": {},\n        \"via_diameter\": {},\n        \"via_drill\": {}\n      }}",
        fmt_nm_mm(r.min_clearance_nm, 4),
        fmt_nm_mm(r.min_trace_nm, 4),
        fmt_nm_mm(r.min_via_od_nm, 4),
        fmt_nm_mm(r.min_via_drill_nm, 4),
    );

    let mut patterns_json = String::new();
    let mut pattern_count = 0usize;

    for net in state.nets.values() {
        let nc = &net.class;
        if nc.width_nm.is_none()
            && nc.clearance_nm.is_none()
            && nc.via_drill_nm.is_none()
            && nc.via_od_nm.is_none()
        {
            continue;
        }
        let cname = format!("Tracera_{}", net.name);
        let clr = nc.clearance_nm.unwrap_or(r.min_clearance_nm);
        let width = nc.width_nm.unwrap_or(r.min_trace_nm);
        let via_od = nc.via_od_nm.unwrap_or(r.min_via_od_nm);
        let via_drill = nc.via_drill_nm.unwrap_or(r.min_via_drill_nm);

        let _ = write!(
            classes_json,
            ",\n      {{\n        \"clearance\": {},\n        \"name\": \"{}\",\n        \"track_width\": {},\n        \"via_diameter\": {},\n        \"via_drill\": {}\n      }}",
            fmt_nm_mm(clr, 4),
            json_escape(&cname),
            fmt_nm_mm(width, 4),
            fmt_nm_mm(via_od, 4),
            fmt_nm_mm(via_drill, 4),
        );

        if pattern_count > 0 {
            patterns_json.push_str(",\n");
        }
        let _ = write!(
            patterns_json,
            "      {{\n        \"netclass\": \"{}\",\n        \"pattern\": \"{}\"\n      }}",
            json_escape(&cname),
            json_escape(&net.name),
        );
        pattern_count += 1;
    }

    let patterns_block = if pattern_count == 0 {
        "[]".to_string()
    } else {
        format!("[\n{}\n    ]", patterns_json)
    };

    let all_vias = state.all_vias();
    let allow_blind_buried = all_vias
        .iter()
        .any(|v| matches!(v.kind, ViaKind::Blind | ViaKind::Buried));
    let allow_microvias = all_vias.iter().any(|v| matches!(v.kind, ViaKind::Micro));
    let kicad_via_annular_nm = if allow_microvias {
        r.min_via_annular_nm.min(r.min_microvia_annular_nm)
    } else {
        r.min_via_annular_nm
    };

    format!(
        r#"{{
  "board": {{
    "design_settings": {{
      "rules": {{
        "allow_blind_buried_vias": {},
        "allow_microvias": {},
        "min_copper_edge_clearance": {},
        "min_hole_clearance": {},
        "min_hole_to_hole": {},
        "min_microvia_diameter": {},
        "min_microvia_drill": {},
        "min_silk_clearance": {},
        "min_through_hole_diameter": {},
        "min_track_width": {},
        "min_via_annular_width": {},
        "min_via_diameter": {},
        "solder_mask_min_width": {}
      }}
    }}
  }},
  "meta": {{
    "filename": "board.kicad_pro",
    "version": 1
  }},
  "net_settings": {{
    "classes": [
{}
    ],
    "meta": {{
      "version": 3
    }},
    "netclass_assignments": {{}},
    "netclass_patterns": {}
  }}
}}
"#,
        if allow_blind_buried { "true" } else { "false" },
        if allow_microvias { "true" } else { "false" },
        fmt_nm_mm(r.min_copper_to_edge_nm, 4),
        fmt_nm_mm(r.min_pth_to_copper_nm, 4),
        fmt_nm_mm(r.min_drill_to_drill_same_nm, 4),
        fmt_nm_mm(r.min_microvia_od_nm, 4),
        fmt_nm_mm(r.min_microvia_drill_nm, 4),
        fmt_nm_mm(r.min_silk_to_mask_nm, 4),
        fmt_nm_mm(r.min_via_drill_nm, 4),
        fmt_nm_mm(r.min_trace_nm, 4),
        fmt_nm_mm(kicad_via_annular_nm, 4),
        fmt_nm_mm(r.min_via_od_nm, 4),
        fmt_nm_mm(r.min_mask_bridge_nm, 4),
        classes_json,
        patterns_block,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};
    use std::sync::Arc;
    use tracera_core::{BoardOutline, Pad, PinType};

    fn mk_comp(refdes: &str, fp: &str, val: &str, mount: MountType, pad_count: usize) -> Component {
        let pads = (1..=pad_count)
            .map(|i| Pad {
                id: i.to_string(),
                pos: Pt::new((i as i64) * 500_000, 0),
                size: (400_000, 400_000),
                rot_mdeg: 0,
                shape: PadShape::Rect,
                hole_type: if mount == MountType::Tht {
                    HoleType::Pth
                } else {
                    HoleType::None
                },
                drill_nm: if mount == MountType::Tht { 800_000 } else { 0 },
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: vec![],
                pin_type: PinType::Passive,
                thermal_relief: true,
                fine_pitch: false,
            })
            .collect();
        Component {
            refdes: refdes.to_string(),
            footprint_name: fp.to_string(),
            value: val.to_string(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: mount,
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
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 2 * NM_PER_MM, 2 * NM_PER_MM),
            body: RectNm::from_center_size(Pt::new(0, 0), NM_PER_MM, NM_PER_MM),
            pads,
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        }
    }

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
                        assert!(depth >= 0, "unmatched ')' in .kicad_pcb");
                    }
                    _ => {}
                }
            }
        }
        assert!(!in_str, "unterminated string literal in .kicad_pcb");
        assert_eq!(depth, 0, "unbalanced parentheses in .kicad_pcb");
    }

    #[test]
    fn test_kicad_pcb_explicit_model3d_pass_through() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            30 * NM_PER_MM,
            20 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let mut u1 = mk_comp("U1", "SOIC-8", "CUSTOM_IC", MountType::Smd, 8);
        u1.model3d = Some(Model3dRef {
            path: "models\\custom_sensor.step".to_string(),
            offset_nm: (1_250_000, -500_000, 100_000),
            rot_mdeg: (0, -45_500, 90_000),
        });
        let mut comps = BTreeMap::new();
        comps.insert("U1".into(), u1);
        st.components = Arc::new(comps);

        let pcb = export_kicad_pcb(&st).unwrap();
        assert_balanced_sexpr(&pcb);
        assert!(
            pcb.contains(
                "    (model \"models/custom_sensor.step\" (offset (xyz 1.25 -0.5 0.1)) (scale (xyz 1 1 1)) (rotate (xyz 0 -45.5 90)))\n"
            ),
            "explicit comp.model3d must override default and emit exact KiCad 8 (model ...) block:\n{}",
            pcb
        );
        assert!(
            !pcb.contains("SOIC-8_3.9x4.9mm_P1.27mm.step"),
            "explicit comp.model3d must take priority over default SOIC-8 model"
        );
    }

    #[test]
    fn test_kicad_pcb_default_3d_models_and_mech_exclusions() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            60 * NM_PER_MM,
            40 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let mut comps = BTreeMap::new();
        comps.insert("C1".into(), mk_comp("C1", "0402", "100nF", MountType::Smd, 2));
        comps.insert("R1".into(), mk_comp("R1", "RES_0603", "10k", MountType::Smd, 2));
        comps.insert("L1".into(), mk_comp("L1", "IND_0805", "10uH", MountType::Smd, 2));
        comps.insert("D_LED".into(), mk_comp("D_LED", "LED_0603", "GREEN", MountType::Smd, 2));
        comps.insert("D1".into(), mk_comp("D1", "0805", "1N4148", MountType::Smd, 2));
        comps.insert("Q1".into(), mk_comp("Q1", "SOT-23", "2N7002", MountType::Smd, 3));
        comps.insert("U_LDO".into(), mk_comp("U_LDO", "SOT-23-5", "AP2112K", MountType::Smd, 5));
        comps.insert("U_ESD".into(), mk_comp("U_ESD", "SOT-23-6", "USBLC6", MountType::Smd, 6));
        comps.insert("U_REG".into(), mk_comp("U_REG", "SOT-223", "AMS1117", MountType::Smd, 4));
        comps.insert("U_OP".into(), mk_comp("U_OP", "SOIC-8", "LM358", MountType::Smd, 8));
        comps.insert("U_MCU".into(), mk_comp("U_MCU", "QFN-32", "RP2040", MountType::Smd, 32));
        comps.insert("U_QFP".into(), mk_comp("U_QFP", "LQFP-48", "STM32", MountType::Smd, 48));
        comps.insert(
            "J_USB".into(),
            mk_comp("J_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "USB-C", MountType::Smd, 16),
        );
        comps.insert(
            "Y1".into(),
            mk_comp("Y1", "Crystal_SMD_3225-4Pin", "16MHz", MountType::Smd, 4),
        );
        comps.insert(
            "SW1".into(),
            mk_comp("SW1", "SW_Tactile_SMD_3x4mm", "RESET", MountType::Smd, 4),
        );
        comps.insert(
            "J_SH".into(),
            mk_comp("J_SH", "JST_SH_SM04B-SRSS-TB", "QWIIC", MountType::Smd, 4),
        );
        comps.insert(
            "J_PH".into(),
            mk_comp("J_PH", "JST_PH_B4B-PH-K", "JST-PH-4", MountType::Tht, 4),
        );
        let mut j_hdr = mk_comp("J_HDR", "Header_1x4", "HDR", MountType::Tht, 4);
        for (i, p) in j_hdr.pads.iter_mut().enumerate() {
            p.pos = Pt::new((i as i64) * 2_540_000, 0);
        }
        comps.insert("J_HDR".into(), j_hdr);
        // Non-2.54mm pitch header (1.27mm SWD) must NOT get a P2.54mm 3D model!
        let mut j_hdr_fine = mk_comp("J_SWD", "Header_2x5", "SWD", MountType::Tht, 10);
        for (i, p) in j_hdr_fine.pads.iter_mut().enumerate() {
            p.pos = Pt::new(((i / 2) as i64) * 1_270_000, ((i % 2) as i64) * 1_270_000);
        }
        comps.insert("J_SWD".into(), j_hdr_fine);
        // Excluded / unmatched footprints must emit NO (model ...)
        comps.insert("FID1".into(), mk_comp("FID1", "Fiducial_1mm", "FID", MountType::Mech, 1));
        comps.insert("H1".into(), mk_comp("H1", "Hole_NPTH", "", MountType::Mech, 1));
        comps.insert("TP1".into(), mk_comp("TP1", "TestPoint", "TP", MountType::Mech, 1));
        comps.insert(
            "X1".into(),
            mk_comp("X1", "CustomPolygon_Sensor", "CUSTOM", MountType::Smd, 3),
        );
        st.components = Arc::new(comps);

        let pcb = export_kicad_pcb(&st).unwrap();
        assert_balanced_sexpr(&pcb);

        let expected_models = [
            "${KICAD8_3DMODEL_DIR}/Capacitor_SMD.3dshapes/C_0402_1005Metric.step",
            "${KICAD8_3DMODEL_DIR}/Resistor_SMD.3dshapes/R_0603_1608Metric.step",
            "${KICAD8_3DMODEL_DIR}/Inductor_SMD.3dshapes/L_0805_2012Metric.step",
            "${KICAD8_3DMODEL_DIR}/LED_SMD.3dshapes/LED_0603_1608Metric.step",
            "${KICAD8_3DMODEL_DIR}/Diode_SMD.3dshapes/D_0805_2012Metric.step",
            "${KICAD8_3DMODEL_DIR}/Package_TO_SOT_SMD.3dshapes/SOT-23.step",
            "${KICAD8_3DMODEL_DIR}/Package_TO_SOT_SMD.3dshapes/SOT-23-5.step",
            "${KICAD8_3DMODEL_DIR}/Package_TO_SOT_SMD.3dshapes/SOT-23-6.step",
            "${KICAD8_3DMODEL_DIR}/Package_TO_SOT_SMD.3dshapes/SOT-223-3_TabPin2.step",
            "${KICAD8_3DMODEL_DIR}/Package_SO.3dshapes/SOIC-8_3.9x4.9mm_P1.27mm.step",
            "${KICAD8_3DMODEL_DIR}/Package_DFN_QFN.3dshapes/QFN-32-1EP_5x5mm_P0.5mm_EP3.45x3.45mm.step",
            "${KICAD8_3DMODEL_DIR}/Package_QFP.3dshapes/LQFP-48_7x7mm_P0.5mm.step",
            "${KICAD8_3DMODEL_DIR}/Connector_USB.3dshapes/USB_C_Receptacle_HRO_TYPE-C-31-M-12.step",
            "${KICAD8_3DMODEL_DIR}/Crystal.3dshapes/Crystal_SMD_3225-4Pin_3.2x2.5mm.step",
            "${KICAD8_3DMODEL_DIR}/Button_Switch_SMD.3dshapes/SW_SPST_TL3342.step",
            "${KICAD8_3DMODEL_DIR}/Connector_JST.3dshapes/JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal.step",
            "${KICAD8_3DMODEL_DIR}/Connector_JST.3dshapes/JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical.step",
            "${KICAD8_3DMODEL_DIR}/Connector_PinHeader_2.54mm.3dshapes/PinHeader_1x04_P2.54mm_Vertical.step",
        ];
        for m in expected_models {
            assert!(
                pcb.contains(&format!("(model \"{}\"", m)),
                "missing expected KiCad 8 3D model: {}",
                m
            );
        }

        // Exact count: 18 matched footprints emit (model ...), 4 mech/custom emit none
        assert_eq!(
            pcb.matches("    (model \"").count(),
            expected_models.len(),
            "fiducials, mounting holes, testpoints, and custom footprints must emit zero (model ...) blocks"
        );
    }

    #[test]
    fn test_fracture_pour_shape_keyholes_holes_exactly() {
        let mm = |x: i64, y: i64| Pt::new(x * NM_PER_MM, y * NM_PER_MM);
        // CW outer (gets flipped to CCW), CCW holes (flipped to CW); right hole merged first.
        let outer = vec![mm(0, 0), mm(0, 10), mm(20, 10), mm(20, 0)];
        let h_left = vec![mm(2, 4), mm(4, 4), mm(4, 6), mm(2, 6)];
        let h_right = vec![mm(14, 4), mm(16, 4), mm(16, 6), mm(14, 6)];
        let ring = fracture_pour_shape(&outer, &[h_left.clone(), h_right.clone()]);
        let expect = vec![
            mm(20, 0), mm(20, 6), // slit to the right hole's rightmost vertex
            mm(16, 6), mm(16, 4), mm(14, 4), mm(14, 6),
            mm(4, 6), mm(4, 4), mm(2, 4), mm(2, 6), mm(4, 6), // left hole, slit to the right hole's wall
            mm(14, 6), mm(16, 6), mm(20, 6), mm(20, 10), mm(0, 10), mm(0, 0),
        ];
        assert_eq!(ring, expect);
        // Slits are zero-width: area == outer - holes.
        assert_eq!(
            tracera_core::polygon_area_2x(&ring),
            2 * (200 - 4 - 4) * NM_PER_MM as i128 * NM_PER_MM as i128
        );

        let mut out = String::new();
        write_filled_polygon(&mut out, "In1.Cu", &[Pt::new(1, 2), Pt::new(1_500_000, 0), Pt::new(0, 10_000_123)], 10_000_123);
        assert_eq!(
            out,
            "    (filled_polygon (layer \"In1.Cu\") (pts (xy 100.000001 110.000121) (xy 101.5 110.000123) (xy 100 100)))\n"
        );
    }

    #[test]
    fn test_v23_kicad_pro_microvia_annular_width_parity() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(30_000_000, 30_000_000, 1_600_000, 8)));
        st.rules = Arc::new(tracera_core::DesignRules::jlcpcb_8l());
        // Without microvias: min_via_annular_width stays 0.1000 mm
        let pro_no_u = export_kicad_pro(&st);
        assert!(pro_no_u.contains("\"allow_microvias\": false"));
        assert!(pro_no_u.contains("\"min_via_annular_width\": 0.1000"));
        // With a microvia: min_via_annular_width lowers to min_microvia_annular_nm (0.0500 mm)
        // so KiCad 8/9 DRC does not false-fail JLCPCB 0.10/0.20 mm laser microvias.
        let mut mv = tracera_core::Via::through(
            Pt::new(15_000_000, 15_000_000),
            100_000,
            200_000,
            "GND".into(),
            tracera_core::CopperOrigin::Manual(None),
        );
        mv.start_layer = Layer::Top;
        mv.end_layer = Layer::In1;
        mv.kind = ViaKind::Micro;
        Arc::make_mut(&mut st.vias).push(mv);
        let pro_u = export_kicad_pro(&st);
        assert!(pro_u.contains("\"allow_microvias\": true"));
        assert!(pro_u.contains("\"min_via_annular_width\": 0.0500"));

        // 0.8mm BGA circular ball pads (even when fine_pitch=false) emit solid (zone_connect 2)
        // to prevent KiCad 9 [starved_thermal] errors when an outer copper pour surrounds a 0.36mm BGA ball.
        let mut bga_pad = tracera_core::Pad {
            id: "A1".into(),
            pos: Pt::new(0, 0),
            size: (360_000, 360_000),
            shape: PadShape::Circle,
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            rot_mdeg: 0,
            pin_type: tracera_core::PinType::Passive,
            mask_expansion_nm: None,
            paste_apertures: vec![],
            fine_pitch: false,
            thermal_relief: true,
        };
        let mut comp = tracera_core::Component {
            refdes: "U1".into(),
            footprint_name: "BGA-64".into(),
            value: "SoC".into(),
            mpn: None,
            lcsc: None,
            dnp: false,
            pos: Pt::new(15_000_000, 15_000_000),
            rot_mdeg: 0,
            side: Layer::Top,
            mount_type: tracera_core::MountType::Smd,
            pads: vec![bga_pad.clone()],
            pin_aliases: std::collections::BTreeMap::new(),
            nc_pads: std::collections::BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            body: tracera_core::RectNm::new(-2_000_000, -2_000_000, 2_000_000, 2_000_000),
            courtyard: tracera_core::RectNm::new(-2_250_000, -2_250_000, 2_250_000, 2_250_000),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            sch_group: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
        };
        bga_pad.id = "A2".into();
        bga_pad.fine_pitch = false;
        bga_pad.size = (800_000, 800_000);
        comp.pads.push(bga_pad);
        Arc::make_mut(&mut st.components).insert("U1".into(), comp);
        let pcb_txt = export_kicad_pcb(&st).unwrap();
        let line_a1 = pcb_txt.lines().find(|l| l.contains("(pad \"A1\"")).unwrap();
        let line_a2 = pcb_txt.lines().find(|l| l.contains("(pad \"A2\"")).unwrap();
        assert!(line_a1.contains("(zone_connect 2)"), "BGA ball A1 must emit zone_connect 2: {}", line_a1);
        assert!(!line_a2.contains("(zone_connect 2)"), "non-fine-pitch pad A2 should keep thermal relief: {}", line_a2);
    }

    #[test]
    fn test_r4_kicad_pcb_persists_nonzero_cpl_offsets() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            30 * NM_PER_MM,
            20 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let mut c1 = mk_comp("J1", "USB_C", "USB", MountType::Smd, 2);
        c1.cpl_rot_offset_mdeg = 180_000;
        c1.cpl_xy_offset_nm = Pt::new(150_000, 2_500_000);
        let c2 = mk_comp("R1", "R_0603", "10k", MountType::Smd, 2);
        Arc::make_mut(&mut st.components).insert("J1".into(), c1);
        Arc::make_mut(&mut st.components).insert("R1".into(), c2);

        let pcb = export_kicad_pcb(&st).unwrap();
        assert!(pcb.contains("(49 \"F.Fab\" user)"), "must declare F.Fab layer when emitting CPL offsets");
        assert!(
            pcb.contains("(property \"Tracera_Cpl_Rot_Mdeg\" \"180000\" (at 0 0 0) (layer \"F.Fab\") (hide yes)"),
            "missing Tracera_Cpl_Rot_Mdeg:\n{}",
            pcb
        );
        assert!(
            pcb.contains("(property \"Tracera_Cpl_Xy_Nm\" \"150000,2500000\" (at 0 0 0) (layer \"F.Fab\") (hide yes)"),
            "missing Tracera_Cpl_Xy_Nm:\n{}",
            pcb
        );
        assert_eq!(pcb.matches("Tracera_Cpl_Rot_Mdeg").count(), 1);
        assert_eq!(pcb.matches("Tracera_Cpl_Xy_Nm").count(), 1);
    }

    #[test]
    fn test_r6_paste_only_pad_top_and_bottom_no_phantom_copper_mask() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            40 * NM_PER_MM,
            30 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let mk_paste_only = || tracera_core::Pad {
            id: "3".into(),
            pos: Pt::new(1_500_000, 500_000),
            size: (0, 0),
            shape: PadShape::Rect,
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            rot_mdeg: 0,
            pin_type: tracera_core::PinType::Passive,
            mask_expansion_nm: None,
            paste_apertures: vec![tracera_core::RectNm::from_center_size(
                Pt::new(0, 0),
                1_400_000,
                1_000_000,
            )],
            fine_pitch: false,
            thermal_relief: true,
        };

        let mut u_top = mk_comp("U1", "CUSTOM_PASTE", "TEST", MountType::Smd, 2);
        u_top.side = Layer::Top;
        u_top.pads.push(mk_paste_only());
        Arc::make_mut(&mut st.components).insert("U1".into(), u_top);

        let mut u_bot = mk_comp("U2", "CUSTOM_PASTE", "TEST", MountType::Smd, 2);
        u_bot.side = Layer::Bottom;
        u_bot.pos = Pt::new(25 * NM_PER_MM, 15 * NM_PER_MM);
        u_bot.pads.push(mk_paste_only());
        Arc::make_mut(&mut st.components).insert("U2".into(), u_bot);

        let mut u_dnp = mk_comp("U3", "CUSTOM_PASTE", "TEST", MountType::Smd, 2);
        u_dnp.side = Layer::Top;
        u_dnp.dnp = true;
        u_dnp.pos = Pt::new(30 * NM_PER_MM, 10 * NM_PER_MM);
        u_dnp.pads.push(mk_paste_only());
        Arc::make_mut(&mut st.components).insert("U3".into(), u_dnp);

        let pcb = export_kicad_pcb(&st).unwrap();
        assert!(
            !pcb.contains("(size 0.0000 0.0000)"),
            "paste-only pads must NOT emit phantom 0x0 copper+mask pads:\n{}",
            pcb
        );
        assert!(
            !pcb.contains("(pad \"3\""),
            "paste-only pad \"3\" must NOT emit a numbered copper+mask pad:\n{}",
            pcb
        );
        assert!(
            pcb.contains("(pad \"\" smd rect (at 1.5000 -0.5000 0) (size 1.4000 1.0000) (layers \"F.Paste\")"),
            "Top paste-only pad must emit exact F.Paste aperture:\n{}",
            pcb
        );
        assert!(
            pcb.contains("(pad \"\" smd rect (at -1.5000 -0.5000 0) (size 1.4000 1.0000) (layers \"B.Paste\")"),
            "Bottom paste-only pad must emit exact mirrored B.Paste aperture:\n{}",
            pcb
        );
        assert_eq!(
            pcb.matches("(pad \"\" smd rect ").count(),
            2,
            "expected exactly 2 paste-only aperture pads (Top + Bottom, none for DNP):\n{}",
            pcb
        );
    }
}
