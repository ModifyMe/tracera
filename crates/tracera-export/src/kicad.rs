//! KiCad 8 `.kicad_pcb` + `.kicad_pro` exporter (§6).
//! - (version 20240108), (100, 100) sheet offset + Y-axis inversion (100 + x, 100 + H - y).
//! - Board-absolute pad rotation: (frot + pad_local_rot) % 360.
//! - Layer 31 = "B.Cu", (net 0 "") sentinel, deterministic UUIDv5, (drill oval W H) for slots.
//! - Zone outlines emitted cleanly for `kicad-cli pcb drc --refill-zones` + synced `.kicad_pro`.

use std::collections::BTreeMap;
use std::fmt::Write;

use tracera_core::{
    det_uuid, expand_panel, fmt_nm_mm, is_board_only_for_kicad, kicad_ref_map, norm_mdeg,
    rotate_pt, BoardState, CoreError, HoleType, KeepoutShape, Layer, MountType, PadShape, Pt,
    RectNm, SilkLabel, SilkPrimitive, StackupKind, TeardropConfig, ViaKind, NM_PER_MM,
};

const SHEET_OFFSET_NM: i64 = 100 * NM_PER_MM; // 100.0 mm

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
fn fmt_teardrops_kicad8(cfg: TeardropConfig) -> String {
    format!(
        " (teardrops (best_length_ratio {}) (max_length {}) (best_width_ratio {}) (max_width 2) (curve_points 0) (filter_ratio 0.9) (enabled yes) (allow_two_segments yes) (prefer_zone_connections yes))",
        fmt_ratio_pct(cfg.length_ratio_pct),
        fmt_nm_mm_trimmed(cfg.max_len_nm, 3),
        fmt_ratio_pct(cfg.width_ratio_pct),
    )
}

fn fmt_deg_kicad(mdeg: i32) -> String {
    let m = norm_mdeg(mdeg);
    if m % 1000 == 0 {
        format!("{}", m / 1000)
    } else {
        format!("{}.{:03}", m / 1000, m % 1000)
    }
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
        .ok_or_else(|| CoreError::new("board(...) required before .kicad_pcb export"))?;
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
    let mut auto_ref_map: BTreeMap<&str, &SilkLabel> = BTreeMap::new();
    for lbl in labels {
        if let Some(ref rd) = lbl.auto_refdes {
            auto_ref_map.insert(rd.as_str(), lbl);
        }
    }

    let mut net_ids: BTreeMap<String, usize> = BTreeMap::new();
    for (idx, name) in state.nets.keys().enumerate() {
        net_ids.insert(name.clone(), idx + 1);
    }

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
    let _ = writeln!(out, "    (44 \"Edge.Cuts\" user)");
    let _ = writeln!(out, "    (46 \"B.CrtYd\" user)");
    let _ = writeln!(out, "    (47 \"F.CrtYd\" user)");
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
    for (name, &nid) in &net_ids {
        let _ = writeln!(out, "  (net {} \"{}\")", nid, kicad_escape(name));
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
        if let Some(lbl) = auto_ref_map.get(comp.refdes.as_str()) {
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

        // Footprint courtyard rectangle (F.CrtYd / B.CrtYd)
        if comp.courtyard.width() > 0 && comp.courtyard.height() > 0 {
            let (cx1, cx2) = if comp.is_bottom() {
                (-comp.courtyard.max_x, -comp.courtyard.min_x)
            } else {
                (comp.courtyard.min_x, comp.courtyard.max_x)
            };
            let (cy1, cy2) = (-comp.courtyard.max_y, -comp.courtyard.min_y);
            let _ = writeln!(
                out,
                "    (fp_rect (start {} {}) (end {} {}) (stroke (width 0.05) (type default)) (fill none) (layer \"{}\") (uuid \"{}\"))",
                fmt_nm_mm(cx1, 4),
                fmt_nm_mm(cy1, 4),
                fmt_nm_mm(cx2, 4),
                fmt_nm_mm(cy2, 4),
                crtyd_s,
                det_uuid(&format!("fp:{}:crtyd", comp.refdes))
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
            let px = if comp.is_bottom() { -pad.pos.x } else { pad.pos.x };
            let py = -pad.pos.y; // KiCad local Y-down!
            // Board-absolute pad rotation (§6)!
            let prot = comp.pad_world_rot(pad);
            let ptype = match pad.hole_type {
                HoleType::None => "smd",
                HoleType::Pth => "thru_hole",
                HoleType::Npth => "np_thru_hole",
            };
            let shape_s = match pad.shape {
                PadShape::Rect => "rect",
                PadShape::RoundedRect { .. } => "roundrect",
                PadShape::Circle => "circle",
                PadShape::Obround => "oval",
            };
            let custom_paste = !comp.dnp
                && pad.hole_type == HoleType::None
                && !pad.paste_apertures.is_empty()
                && !(pad.paste_apertures.len() == 1
                    && pad.paste_apertures[0].center() == Pt::new(0, 0)
                    && (pad.paste_apertures[0].width() - pad.size.0).abs() <= 2_000
                    && (pad.paste_apertures[0].height() - pad.size.1).abs() <= 2_000);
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
            if let PadShape::RoundedRect { radius_nm } = pad.shape {
                let min_d = pad.size.0.min(pad.size.1).max(1) as f64;
                let ratio = ((radius_nm as f64) / min_d).clamp(0.0, 0.5);
                let _ = write!(extra, " (roundrect_rratio {:.3})", ratio);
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
            if !pad.thermal_relief && pad.has_copper() {
                let _ = write!(extra, " (zone_connect 2)");
            }
            if let Some(net_name) = state.pad_net(&comp.refdes, &pad.id) {
                if let Some(&nid) = net_ids.get(net_name) {
                    let _ = write!(extra, " (net {} \"{}\")", nid, kicad_escape(net_name));
                }
            }
            if pad.hole_type == HoleType::Pth && !pad.thermal_relief && pad.has_copper() {
                if let Some(ref td) = td_clause {
                    extra.push_str(td);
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
            // Segmented paste-only sub-pads (e.g. QFN ePad stencil windows)
            if custom_paste {
                for (pai, pa) in pad.paste_apertures.iter().enumerate() {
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
        let _ = writeln!(out, "  )");
    }

    // Tracks
    for (ti, trk) in state.tracks.iter().enumerate() {
        let (x1, y1) = to_k(trk.a);
        let (x2, y2) = to_k(trk.b);
        let nid = net_ids.get(&trk.net).copied().unwrap_or(0);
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

    // Vias (+ KiCad 8.0 native teardrops when enabled + valid 20240108 mask circles for untented vias)
    let lc = outline.layer_count;
    let td_str = td_clause.as_deref().unwrap_or("");
    for (vi, v) in state.all_vias().into_iter().enumerate() {
        let (vx, vy) = to_k(v.pos);
        let nid = net_ids.get(&v.net).copied().unwrap_or(0);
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

    // Copper pour zone outlines (refilled cleanly by `kicad-cli pcb drc --refill-zones` or pressing B)
    for (zi, intent) in state.plane_intents.iter().enumerate() {
        let nid = net_ids.get(&intent.net).copied().unwrap_or(0);
        let clr_s = fmt_nm_mm(intent.clearance_nm, 4);
        let connect = if intent.thermal {
            format!(" (connect_pads (clearance {}))", clr_s)
        } else {
            format!(" (connect_pads yes (clearance {}))", clr_s)
        };
        let zone_poly: Vec<Pt> = match intent.bounds {
            Some(b) => clip_poly_to_rect(&outline.outer, b),
            None => outline.outer.clone(),
        };
        if zone_poly.len() < 3 || tracera_core::polygon_area_2x(&zone_poly) == 0 {
            continue;
        }
        let _ = writeln!(
            out,
            "  (zone (net {}) (net_name \"{}\") (layer \"{}\") (uuid \"{}\") (hatch edge 0.5){} (min_thickness {}) (fill (thermal_gap {}) (thermal_bridge_width {}) (island_removal_mode 0))",
            nid,
            kicad_escape(&intent.net),
            intent.layer.kicad_name(),
            det_uuid(&format!("zone:{}:{}", intent.net, zi)),
            connect,
            fmt_nm_mm(state.rules.min_pour_width_nm, 3),
            fmt_nm_mm(intent.clearance_nm, 3),
            fmt_nm_mm(intent.spoke_width_nm, 3)
        );
        let _ = write!(out, "    (polygon (pts");
        for &p in &zone_poly {
            let (kx, ky) = to_k(p);
            let _ = write!(out, " (xy {} {})", kx, ky);
        }
        let _ = writeln!(out, "))");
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
        fmt_nm_mm(r.min_via_annular_nm, 4),
        fmt_nm_mm(r.min_via_od_nm, 4),
        fmt_nm_mm(r.min_mask_bridge_nm, 4),
        classes_json,
        patterns_block,
    )
}
