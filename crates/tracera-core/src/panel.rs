//! Deterministic multi-board panelization expander (V-Score & Mouse-Bites).
//!
//! Tiles a verified single-board `BoardState` across `cols × rows` with optional breakaway
//! tooling rails (4× corner `3.0 mm` NPTH tooling holes + 3× asymmetric `1.0 mm` panel fiducials),
//! full-span V-score cut lines (`PanelStyle::VScore`), or routed comb slots + breakaway tabs with
//! `0.5 mm` NPTH mouse-bite drill perforation clusters (`PanelStyle::MouseBite`).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use crate::board::{
    BoardOutline, BoardState, Component, CopperPour, DiffPair, HoleType, Keepout, KeepoutShape,
    Layer, MountType, Net, Pad, PadRef, PadShape, PanelConfig, PanelStyle, PinType, PlaneIntent,
    PourShape, SilkLabel, Teardrop, ThermalSpoke, TrackSegment, Via,
};
use crate::geom_exact::{check_coord_nm, rect_with_corner_radius_poly, Pt, RectNm};
use crate::guardrails::{CoreError, NM_PER_MM};
use crate::refdes::refresh_auto_refdes;

const TOOLING_HOLE_DIA_NM: i64 = 3_000_000; // 3.0 mm NPTH
const FIDUCIAL_CU_DIA_NM: i64 = 1_000_000; // 1.0 mm Cu pad
const FIDUCIAL_MASK_EXP_NM: i64 = 500_000; // 2.0 mm mask opening
const MOUSEBITE_DRILL_NM: i64 = 500_000; // 0.5 mm NPTH
const MOUSEBITE_PITCH_NM: i64 = 800_000; // 0.8 mm center-to-center (0.3 mm web)
const MOUSEBITE_OFFSET_NM: i64 = MOUSEBITE_DRILL_NM / 2; // 0.25 mm tangent snap-off into gap
const MOUSEBITE_EDGE_INSET_NM: i64 = MOUSEBITE_DRILL_NM / 2 + 300_000; // 0.55 mm from comb cutout corners
const RAILLESS_BRIDGE_INSET_NM: i64 = 1_200_000; // 1.2 mm (>= 1.1 mm) for >= 0.35 mm drill-to-edge web
const MOUSEBITE_MIN_GAP_NM: i64 = 1_500_000; // 1.5 mm (2 x 0.5 mm drills + 0.5 mm drill-to-drill web)
const VSCORE_MIN_NONZERO_GAP_NM: i64 = 2 * NM_PER_MM; // 2.0 mm minimum non-zero V-score strip

/// Validate `cfg` against `state` before panelizing (called by both `panelize()` and `expand_panel_with()`).
pub fn validate_panel_config(state: &BoardState, cfg: PanelConfig) -> Result<(), CoreError> {
    if cfg.cols == 0 || cfg.rows == 0 {
        return Err(CoreError::from_str("panelize cols and rows must both be >= 1"));
    }
    if cfg.cols.saturating_mul(cfg.rows) > 64 {
        return Err(CoreError::from_str("panelize total board count exceeds 64"));
    }
    if cfg.rail_nm < 0 || cfg.gap_nm < 0 {
        return Err(CoreError::from_str("panelize rail and gap must be non-negative"));
    }
    if cfg.style == PanelStyle::MouseBite && cfg.gap_nm < MOUSEBITE_MIN_GAP_NM {
        return Err(CoreError::new(
            "panelize style=\"mousebite\" requires gap >= 1.5 mm (tangent 0.5 mm drills on facing edges need >= 0.5 mm drill-to-drill web)",
        ));
    }

    let outline = state
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::from_str("board(...) required before panelize(...)"))?;
    let bb = outline.bbox();
    if bb.width() <= 0 || bb.height() <= 0 {
        return Err(CoreError::from_str("invalid board outline dimensions for panelize"));
    }

    if cfg.style == PanelStyle::VScore {
        if outline.corner_radius_nm > 0 {
            return Err(CoreError::new(
                "panelize style=\"vscore\" does not support rounded board corners (corner_radius > 0); use style=\"mousebite\"",
            ));
        }
        if cfg.gap_nm > 0 && cfg.gap_nm < VSCORE_MIN_NONZERO_GAP_NM {
            return Err(CoreError::new(
                "panelize style=\"vscore\" gap must be 0 or >= 2.0 mm (tiny non-zero gaps shatter between dual V-score blades)",
            ));
        }
        // Check overhanging edge components (`allow_edge_overhang`) across internal V-score boundaries.
        let mut max_ov_w: (i64, Option<&str>) = (0, None);
        let mut max_ov_e: (i64, Option<&str>) = (0, None);
        let mut max_ov_s: (i64, Option<&str>) = (0, None);
        let mut max_ov_n: (i64, Option<&str>) = (0, None);
        for comp in state.components.values() {
            if !comp.allow_edge_overhang {
                continue;
            }
            let cb = comp.world_body_oriented().bbox();
            let ov_w = (bb.min_x - cb.min_x).max(0);
            let ov_e = (cb.max_x - bb.max_x).max(0);
            let ov_s = (bb.min_y - cb.min_y).max(0);
            let ov_n = (cb.max_y - bb.max_y).max(0);
            if ov_w > max_ov_w.0 {
                max_ov_w = (ov_w, Some(comp.refdes.as_str()));
            }
            if ov_e > max_ov_e.0 {
                max_ov_e = (ov_e, Some(comp.refdes.as_str()));
            }
            if ov_s > max_ov_s.0 {
                max_ov_s = (ov_s, Some(comp.refdes.as_str()));
            }
            if ov_n > max_ov_n.0 {
                max_ov_n = (ov_n, Some(comp.refdes.as_str()));
            }
        }
        if cfg.rail_nm > 0 {
            if let Some(r) = max_ov_w.1.or(max_ov_e.1).or(max_ov_s.1).or(max_ov_n.1) {
                return Err(CoreError::fmt(format_args!(
                    "panelize style=\"vscore\" with rails conflicts with overhanging component '{}' across rail V-score boundary; use style=\"mousebite\" or rail=0",
                    r
                )));
            }
        }
        if cfg.cols > 1 {
            let needed = max_ov_w.0 + max_ov_e.0;
            if needed > 0 && cfg.gap_nm < needed {
                let r = max_ov_w.1.or(max_ov_e.1).unwrap_or("edge component");
                return Err(CoreError::fmt(format_args!(
                    "panelize style=\"vscore\" gap ({} mm) is smaller than horizontal overhang of '{}' across internal V-score boundary; use style=\"mousebite\" or larger gap",
                    crate::fmt_nm_mm(cfg.gap_nm, 2),
                    r
                )));
            }
        }
        if cfg.rows > 1 {
            let needed = max_ov_s.0 + max_ov_n.0;
            if needed > 0 && cfg.gap_nm < needed {
                let r = max_ov_s.1.or(max_ov_n.1).unwrap_or("edge component");
                return Err(CoreError::fmt(format_args!(
                    "panelize style=\"vscore\" gap ({} mm) is smaller than vertical overhang of '{}' across internal V-score boundary; use style=\"mousebite\" or larger gap",
                    crate::fmt_nm_mm(cfg.gap_nm, 2),
                    r
                )));
            }
        }
    }
    Ok(())
}

/// Expand `state` according to `state.panel` into a fab-ready panelized `BoardState`.
/// If `state.panel` is `None`, returns `Ok(state.clone())` untouched.
pub fn expand_panel(state: &BoardState) -> Result<BoardState, CoreError> {
    let Some(cfg) = state.panel else {
        return Ok(state.clone());
    };
    expand_panel_with(state, cfg)
}

/// Expand `state` using an explicit `PanelConfig` (ignores `state.panel`).
pub fn expand_panel_with(state: &BoardState, cfg: PanelConfig) -> Result<BoardState, CoreError> {
    validate_panel_config(state, cfg)?;

    let outline = state
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::from_str("board(...) required before panelize(...)"))?;
    let bb = outline.bbox();
    let bw = bb.width();
    let bh = bb.height();

    // Ensure auto-refdes labels are materialized once on the source board before tiling.
    let has_non_mech = state
        .components
        .values()
        .any(|c| c.mount_type != MountType::Mech);
    let has_auto = state.labels.iter().any(|l| l.auto_refdes.is_some());
    let src_labels: Vec<SilkLabel> = if has_non_mech && !has_auto {
        let mut tmp = state.clone();
        refresh_auto_refdes(&mut tmp);
        tmp.labels.as_ref().clone()
    } else {
        state.labels.as_ref().clone()
    };

    let cols = cfg.cols as i64;
    let rows = cfg.rows as i64;
    let rail = cfg.rail_nm;
    let gap = cfg.gap_nm;

    // For MouseBite with rails, add a `gap` routing channel between outer rails and outer boards.
    let edge_gap = if cfg.style == PanelStyle::MouseBite && rail > 0 {
        gap
    } else {
        0
    };

    let panel_w = 2 * rail + 2 * edge_gap + cols * bw + (cols - 1) * gap;
    let panel_h = 2 * rail + 2 * edge_gap + rows * bh + (rows - 1) * gap;
    check_coord_nm(panel_w)?;
    check_coord_nm(panel_h)?;

    let tile_ox = |c: usize| -> i64 { rail + edge_gap + (c as i64) * (bw + gap) };
    let tile_oy = |r: usize| -> i64 { rail + edge_gap + (r as i64) * (bh + gap) };

    let mut out = BoardState::new();
    out.rules = Arc::clone(&state.rules);
    out.teardrops_cfg = state.teardrops_cfg;
    out.panel = None; // Idempotent: expanded panel will not double-expand.

    let mut comps: BTreeMap<String, Component> = BTreeMap::new();
    let mut nets: BTreeMap<String, Net> = BTreeMap::new();
    let mut diff_pairs: Vec<DiffPair> = Vec::new();
    let mut plane_intents: Vec<PlaneIntent> = Vec::new();
    let mut tracks: Vec<TrackSegment> = Vec::new();
    let mut vias: Vec<Via> = Vec::new();
    let mut teardrops: Vec<Teardrop> = Vec::new();
    let mut pours: Vec<CopperPour> = Vec::new();
    let mut keepouts: Vec<Keepout> = Vec::new();
    let mut labels: Vec<SilkLabel> = Vec::new();
    let mut cutouts: Vec<Vec<Pt>> = Vec::new();

    for r in 0..cfg.rows {
        for c in 0..cfg.cols {
            let ox = tile_ox(c);
            let oy = tile_oy(r);
            let delta = Pt::new(ox - bb.min_x, oy - bb.min_y);
            let prefix = format!("P{}x{}_", c + 1, r + 1);
            let prefix_net = |n: &str| -> String {
                if n.is_empty() {
                    String::new()
                } else {
                    format!("{}{}", prefix, n)
                }
            };
            let tile_rect = RectNm::new(ox, oy, ox + bw, oy + bh);

            // Tile board cutouts
            for cut in &outline.cutouts {
                cutouts.push(cut.iter().map(|p| p.add(delta)).collect());
            }

            // Tile components
            for comp in state.components.values() {
                let mut tc = comp.clone();
                let new_ref = format!("{}{}", prefix, comp.refdes);
                tc.refdes = new_ref.clone();
                tc.pos = tc.pos.add(delta);
                for tv in &mut tc.thermal_vias {
                    tv.net = prefix_net(&tv.net);
                }
                comps.insert(new_ref, tc);
            }

            // Tile nets (isolated per tile so KiCad sees each sub-board as independent)
            for net in state.nets.values() {
                let new_name = prefix_net(&net.name);
                let mut tn = net.clone();
                tn.name = new_name.clone();
                tn.pads = net
                    .pads
                    .iter()
                    .map(|pr| PadRef::new(format!("{}{}", prefix, pr.refdes), pr.pad_id.clone()))
                    .collect();
                nets.insert(new_name, tn);
            }

            // Tile differential pairs
            for dp in state.diff_pairs.iter() {
                diff_pairs.push(DiffPair {
                    net_p: prefix_net(&dp.net_p),
                    net_n: prefix_net(&dp.net_n),
                    max_skew_nm: dp.max_skew_nm,
                    gap_nm: dp.gap_nm,
                    impedance_ohm: dp.impedance_ohm,
                });
            }

            // Tile plane intents (bounded to each tile so KiCad zone refill stays inside each sub-board!)
            for intent in state.plane_intents.iter() {
                let bounds = match intent.bounds {
                    Some(b) => {
                        let tb = RectNm::new(
                            b.min_x + delta.x,
                            b.min_y + delta.y,
                            b.max_x + delta.x,
                            b.max_y + delta.y,
                        );
                        let clamped = RectNm::new(
                            tb.min_x.max(tile_rect.min_x),
                            tb.min_y.max(tile_rect.min_y),
                            tb.max_x.min(tile_rect.max_x),
                            tb.max_y.min(tile_rect.max_y),
                        );
                        if clamped.min_x >= clamped.max_x || clamped.min_y >= clamped.max_y {
                            continue;
                        }
                        clamped
                    }
                    None => tile_rect,
                };
                let mut ti = intent.clone();
                ti.net = prefix_net(&intent.net);
                ti.bounds = Some(bounds);
                plane_intents.push(ti);
            }

            // Tile tracks
            for trk in state.tracks.iter() {
                let mut tt = trk.clone();
                tt.a = tt.a.add(delta);
                tt.b = tt.b.add(delta);
                tt.net = prefix_net(&trk.net);
                tracks.push(tt);
            }

            // Tile vias
            for v in state.vias.iter() {
                let mut tv = v.clone();
                tv.pos = tv.pos.add(delta);
                tv.net = prefix_net(&v.net);
                vias.push(tv);
            }

            // Tile teardrops
            for td in state.teardrops.iter() {
                teardrops.push(Teardrop {
                    layer: td.layer,
                    net: prefix_net(&td.net),
                    poly: [
                        td.poly[0].add(delta),
                        td.poly[1].add(delta),
                        td.poly[2].add(delta),
                        td.poly[3].add(delta),
                        td.poly[4].add(delta),
                    ],
                });
            }

            // Tile materialized pours
            for pour in state.pours.iter() {
                let shapes = pour
                    .shapes
                    .iter()
                    .map(|sh| PourShape {
                        outer: sh.outer.iter().map(|p| p.add(delta)).collect(),
                        holes: sh
                            .holes
                            .iter()
                            .map(|h| h.iter().map(|p| p.add(delta)).collect())
                            .collect(),
                    })
                    .collect();
                let spokes = pour
                    .spokes
                    .iter()
                    .map(|sp| ThermalSpoke {
                        layer: sp.layer,
                        a: sp.a.add(delta),
                        b: sp.b.add(delta),
                        width_nm: sp.width_nm,
                        net: prefix_net(&sp.net),
                    })
                    .collect();
                pours.push(CopperPour {
                    net: prefix_net(&pour.net),
                    layer: pour.layer,
                    clearance_nm: pour.clearance_nm,
                    shapes,
                    spokes,
                });
            }

            // Tile keepouts
            for ko in state.keepouts.iter() {
                let shape = match ko.shape {
                    KeepoutShape::Rect(r) => KeepoutShape::Rect(RectNm::new(
                        r.min_x + delta.x,
                        r.min_y + delta.y,
                        r.max_x + delta.x,
                        r.max_y + delta.y,
                    )),
                    KeepoutShape::Circle { center, radius_nm } => KeepoutShape::Circle {
                        center: center.add(delta),
                        radius_nm,
                    },
                };
                keepouts.push(Keepout {
                    label: format!("{}{}", prefix, ko.label),
                    shape,
                    layers: ko.layers,
                    block_copper: ko.block_copper,
                    block_pour: ko.block_pour,
                    block_vias: ko.block_vias,
                    block_components: ko.block_components,
                    owner_ref: ko.owner_ref.as_ref().map(|r| format!("{}{}", prefix, r)),
                });
            }

            // Tile silkscreen labels (keep printed refdes text concise, bind auto_refdes to tiled refdes)
            for lbl in &src_labels {
                labels.push(SilkLabel {
                    text: lbl.text.clone(),
                    pos: lbl.pos.add(delta),
                    layer: lbl.layer,
                    size_nm: lbl.size_nm,
                    stroke_nm: lbl.stroke_nm,
                    rot_mdeg: lbl.rot_mdeg,
                    auto_refdes: lbl.auto_refdes.as_ref().map(|r| format!("{}{}", prefix, r)),
                });
            }
        }
    }

    // Add breakaway tooling rail features (4× corner 3.0 mm tooling holes + 3× asymmetric fiducials)
    if rail >= 3_600_000 {
        let half_r = rail / 2;
        let hole_pts = [
            Pt::new(half_r, half_r),
            Pt::new(panel_w - half_r, half_r),
            Pt::new(half_r, panel_h - half_r),
            Pt::new(panel_w - half_r, panel_h - half_r),
        ];
        for (idx, pos) in hole_pts.into_iter().enumerate() {
            let rname = format!("PANEL_TH{}", idx + 1);
            comps.insert(
                rname.clone(),
                make_npth_mech(&rname, "ToolingHole_3.0mm", pos, vec![(Pt::new(0, 0), TOOLING_HOLE_DIA_NM)]),
            );
        }

        // 3 asymmetric panel fiducials placed safely along bottom & top rails (or left & right
        // rails on narrow panels), strictly clear of corner tooling holes and each other.
        let min_fid_span = 2 * (rail + 2_500_000);
        let fid_pts: Option<[Pt; 3]> = if panel_w >= min_fid_span {
            let fid_offset = (rail + 4 * NM_PER_MM).min(panel_w / 3).max(rail + 1_500_000);
            Some([
                Pt::new(fid_offset, half_r),
                Pt::new(panel_w - fid_offset, half_r),
                Pt::new(fid_offset, panel_h - half_r),
            ])
        } else if panel_h >= min_fid_span {
            let fid_offset = (rail + 4 * NM_PER_MM).min(panel_h / 3).max(rail + 1_500_000);
            Some([
                Pt::new(half_r, fid_offset),
                Pt::new(half_r, panel_h - fid_offset),
                Pt::new(panel_w - half_r, fid_offset),
            ])
        } else {
            None
        };
        if let Some(pts) = fid_pts {
            for (idx, pos) in pts.into_iter().enumerate() {
                let rname = format!("PANEL_FID{}", idx + 1);
                comps.insert(rname.clone(), make_panel_fiducial(&rname, pos));
            }
        }
    }

    // Panel separation geometry: V-Score cut lines vs Mouse-Bite routed slots + NPTH perforation clusters
    let mut vscore_lines: Vec<(Pt, Pt)> = Vec::new();
    match cfg.style {
        PanelStyle::VScore => {
            let mut xs: Vec<i64> = Vec::new();
            let mut ys: Vec<i64> = Vec::new();
            for c in 0..cfg.cols {
                let x0 = tile_ox(c);
                let x1 = x0 + bw;
                if x0 > 0 && x0 < panel_w {
                    xs.push(x0);
                }
                if x1 > 0 && x1 < panel_w {
                    xs.push(x1);
                }
            }
            for r in 0..cfg.rows {
                let y0 = tile_oy(r);
                let y1 = y0 + bh;
                if y0 > 0 && y0 < panel_h {
                    ys.push(y0);
                }
                if y1 > 0 && y1 < panel_h {
                    ys.push(y1);
                }
            }
            crate::compact_sort(&mut xs);
            xs.dedup();
            crate::compact_sort(&mut ys);
            ys.dedup();
            for x in xs {
                vscore_lines.push((Pt::new(x, 0), Pt::new(x, panel_h)));
            }
            for y in ys {
                vscore_lines.push((Pt::new(0, y), Pt::new(panel_w, y)));
            }
        }
        PanelStyle::MouseBite => {
            // Compute breakaway tab X-span per column (strictly < bw when bw >= 3 mm
            // so horizontal comb fingers always remain open on narrow boards), shifting away
            // from overhanging edge connectors (`allow_edge_overhang`) and edge-adjacent pads.
            let tab_w = if bw >= 6 * NM_PER_MM {
                (bw / 4).clamp(3 * NM_PER_MM, 5 * NM_PER_MM)
            } else if bw >= 3 * NM_PER_MM {
                (bw / 2).clamp(1_500_000, bw - NM_PER_MM)
            } else {
                (bw / 2).max(500_000).min(bw)
            };
            let railless_inset = RAILLESS_BRIDGE_INSET_NM.min(bw / 3).min(bh / 3).max(1);
            let corner_margin = if rail == 0 {
                (railless_inset + 500_000).min((bw - tab_w) / 2).max(0)
            } else {
                NM_PER_MM.min((bw - tab_w) / 2).max(0)
            };
            let tab_local_x = choose_mousebite_tab_local_x(state, bb, tab_w, corner_margin);
            let tab_spans: Vec<(i64, i64)> = (0..cfg.cols)
                .map(|c| {
                    let bx0 = tile_ox(c);
                    let tx0 = bx0 + tab_local_x;
                    (tx0, tx0 + tab_w)
                })
                .collect();

            if rail > 0 {
                // Build `cols + 1` disjoint, strictly interior simple comb cutout polygons
                let hy0 = |rg: usize| -> i64 { rail + (rg as i64) * (bh + gap) };
                for cg in 0..=cfg.cols {
                    let vx0 = rail + (cg as i64) * (bw + gap);
                    let vx1 = vx0 + gap;
                    let has_right = cg < cfg.cols && tab_spans[cg].0 > vx1;
                    let has_left = cg > 0 && tab_spans[cg - 1].1 < vx0;

                    let mut poly: Vec<Pt> = Vec::new();
                    // Right boundary (bottom -> top)
                    if has_right {
                        let tx0 = tab_spans[cg].0;
                        for rg in 0..=cfg.rows {
                            let y0 = hy0(rg);
                            let y1 = y0 + gap;
                            poly.push(Pt::new(tx0, y0));
                            poly.push(Pt::new(tx0, y1));
                            if rg < cfg.rows {
                                poly.push(Pt::new(vx1, y1));
                                poly.push(Pt::new(vx1, hy0(rg + 1)));
                            }
                        }
                    } else {
                        poly.push(Pt::new(vx1, hy0(0)));
                        poly.push(Pt::new(vx1, hy0(cfg.rows) + gap));
                    }

                    // Left boundary (top -> bottom)
                    if has_left {
                        let tx1 = tab_spans[cg - 1].1;
                        for rg in (0..=cfg.rows).rev() {
                            let y0 = hy0(rg);
                            let y1 = y0 + gap;
                            poly.push(Pt::new(tx1, y1));
                            poly.push(Pt::new(tx1, y0));
                            if rg > 0 {
                                poly.push(Pt::new(vx0, y0));
                                poly.push(Pt::new(vx0, hy0(rg - 1) + gap));
                            }
                        }
                    } else {
                        poly.push(Pt::new(vx0, hy0(cfg.rows) + gap));
                        poly.push(Pt::new(vx0, hy0(0)));
                    }

                    cutouts.push(poly);
                }

                // Place 0.5 mm NPTH mouse-bite hole clusters tangent to top & bottom tile edges
                // (shifted 0.25 mm into the routing gap so drills never cut into tile copper/pours).
                for r in 0..cfg.rows {
                    let by0 = tile_oy(r);
                    let by1 = by0 + bh;
                    for (c, &(tx0, tx1)) in tab_spans.iter().enumerate() {
                        let cx = (tx0 + tx1) / 2;
                        let holes = mousebite_local_holes(tx1 - tx0);
                        let bot_name = format!("PANEL_MB_C{}R{}_S", c + 1, r + 1);
                        comps.insert(
                            bot_name.clone(),
                            make_npth_mech(
                                &bot_name,
                                "MouseBite_0.5mm",
                                Pt::new(cx, by0 - MOUSEBITE_OFFSET_NM),
                                holes.clone(),
                            ),
                        );
                        let top_name = format!("PANEL_MB_C{}R{}_N", c + 1, r + 1);
                        comps.insert(
                            top_name.clone(),
                            make_npth_mech(
                                &top_name,
                                "MouseBite_0.5mm",
                                Pt::new(cx, by1 + MOUSEBITE_OFFSET_NM),
                                holes,
                            ),
                        );
                    }
                }
            } else {
                // Rail-less MouseBite: strictly interior comb slots between columns + horizontal
                // slots flanking each tab between rows, plus NPTH mouse-bite perforations on all
                // breakaway tabs and outer perimeter bridges so every board separates cleanly.
                let inset = railless_inset;
                for cg in 1..cfg.cols {
                    let vx0 = tile_ox(cg) - gap;
                    let vx1 = tile_ox(cg);
                    let has_right = cfg.rows > 1 && tab_spans[cg].0 > vx1;
                    let has_left = cfg.rows > 1 && tab_spans[cg - 1].1 < vx0;

                    let mut poly: Vec<Pt> = Vec::new();
                    // Right boundary (bottom -> top)
                    poly.push(Pt::new(vx1, inset));
                    if has_right {
                        let tx0 = tab_spans[cg].0;
                        for rg in 1..cfg.rows {
                            let y0 = tile_oy(rg) - gap;
                            let y1 = tile_oy(rg);
                            poly.push(Pt::new(vx1, y0));
                            poly.push(Pt::new(tx0, y0));
                            poly.push(Pt::new(tx0, y1));
                            poly.push(Pt::new(vx1, y1));
                        }
                    }
                    poly.push(Pt::new(vx1, panel_h - inset));

                    // Left boundary (top -> bottom)
                    poly.push(Pt::new(vx0, panel_h - inset));
                    if has_left {
                        let tx1 = tab_spans[cg - 1].1;
                        for rg in (1..cfg.rows).rev() {
                            let y0 = tile_oy(rg) - gap;
                            let y1 = tile_oy(rg);
                            poly.push(Pt::new(vx0, y1));
                            poly.push(Pt::new(tx1, y1));
                            poly.push(Pt::new(tx1, y0));
                            poly.push(Pt::new(vx0, y0));
                        }
                    }
                    poly.push(Pt::new(vx0, inset));
                    cutouts.push(poly);

                    // Perforate bottom & top outer bridges closing each vertical routing channel
                    let vcx = (vx0 + vx1) / 2;
                    let bot_bridge = format!("PANEL_MB_VG{}_S", cg);
                    comps.insert(
                        bot_bridge.clone(),
                        make_npth_mech(
                            &bot_bridge,
                            "MouseBite_0.5mm",
                            Pt::new(vcx, inset / 2),
                            vec![(Pt::new(0, 0), MOUSEBITE_DRILL_NM)],
                        ),
                    );
                    let top_bridge = format!("PANEL_MB_VG{}_N", cg);
                    comps.insert(
                        top_bridge.clone(),
                        make_npth_mech(
                            &top_bridge,
                            "MouseBite_0.5mm",
                            Pt::new(vcx, panel_h - inset / 2),
                            vec![(Pt::new(0, 0), MOUSEBITE_DRILL_NM)],
                        ),
                    );
                }

                // Horizontal slots flanking outer tabs on col 0 (west) and col cols-1 (east),
                // plus mouse-bite clusters on inter-row tabs and outer horizontal bridges.
                for r in 1..cfg.rows {
                    let y0 = tile_oy(r) - gap;
                    let y1 = tile_oy(r);
                    let hyc = (y0 + y1) / 2;

                    if tab_spans[0].0 > inset {
                        cutouts.push(vec![
                            Pt::new(inset, y0),
                            Pt::new(tab_spans[0].0, y0),
                            Pt::new(tab_spans[0].0, y1),
                            Pt::new(inset, y1),
                        ]);
                        let west_bridge = format!("PANEL_MB_HG{}_W", r);
                        comps.insert(
                            west_bridge.clone(),
                            make_npth_mech(
                                &west_bridge,
                                "MouseBite_0.5mm",
                                Pt::new(inset / 2, hyc),
                                vec![(Pt::new(0, 0), MOUSEBITE_DRILL_NM)],
                            ),
                        );
                    }
                    let last_tx1 = tab_spans[cfg.cols - 1].1;
                    if panel_w - inset > last_tx1 {
                        cutouts.push(vec![
                            Pt::new(last_tx1, y0),
                            Pt::new(panel_w - inset, y0),
                            Pt::new(panel_w - inset, y1),
                            Pt::new(last_tx1, y1),
                        ]);
                        let east_bridge = format!("PANEL_MB_HG{}_E", r);
                        comps.insert(
                            east_bridge.clone(),
                            make_npth_mech(
                                &east_bridge,
                                "MouseBite_0.5mm",
                                Pt::new(panel_w - inset / 2, hyc),
                                vec![(Pt::new(0, 0), MOUSEBITE_DRILL_NM)],
                            ),
                        );
                    }

                    for (c, &(tx0, tx1)) in tab_spans.iter().enumerate() {
                        let cx = (tx0 + tx1) / 2;
                        let holes = mousebite_local_holes(tx1 - tx0);
                        let s_name = format!("PANEL_MB_C{}R{}_S", c + 1, r + 1);
                        comps.insert(
                            s_name.clone(),
                            make_npth_mech(
                                &s_name,
                                "MouseBite_0.5mm",
                                Pt::new(cx, y1 - MOUSEBITE_OFFSET_NM),
                                holes.clone(),
                            ),
                        );
                        let n_name = format!("PANEL_MB_C{}R{}_N", c + 1, r);
                        comps.insert(
                            n_name.clone(),
                            make_npth_mech(
                                &n_name,
                                "MouseBite_0.5mm",
                                Pt::new(cx, y0 + MOUSEBITE_OFFSET_NM),
                                holes,
                            ),
                        );
                    }
                }
            }
        }
    }

    out.outline = Some(Arc::new(BoardOutline {
        width_nm: panel_w,
        height_nm: panel_h,
        corner_radius_nm: 0,
        outer: rect_with_corner_radius_poly(panel_w, panel_h, 0),
        cutouts,
        thickness_nm: outline.thickness_nm,
        copper_oz: outline.copper_oz,
        layer_count: outline.layer_count,
        stackup: outline.stackup,
        vscore_lines,
    }));
    out.components = Arc::new(comps);
    out.nets = Arc::new(nets);
    out.diff_pairs = Arc::new(diff_pairs);
    out.plane_intents = Arc::new(plane_intents);
    out.tracks = Arc::new(tracks);
    out.vias = Arc::new(vias);
    out.teardrops = Arc::new(teardrops);
    out.pours = Arc::new(pours);
    out.pours_dirty = state.pours_dirty;
    out.keepouts = Arc::new(keepouts);
    out.labels = Arc::new(labels);
    Ok(out)
}

/// Choose a deterministic board-local X origin (`0..=bw - tab_w`) for a mouse-bite tab
/// that prefers the board center but shifts away from overhanging edge connectors
/// (`allow_edge_overhang`) and edge-adjacent pads along the south and north board edges.
fn choose_mousebite_tab_local_x(
    state: &BoardState,
    bb: RectNm,
    tab_w: i64,
    corner_margin: i64,
) -> i64 {
    let bw = bb.width();
    let center_tx = (bw - tab_w) / 2;
    let min_tx = corner_margin.clamp(0, center_tx);
    let max_tx = (bw - tab_w - corner_margin).clamp(center_tx, (bw - tab_w).max(0));
    if min_tx >= max_tx {
        return center_tx;
    }

    let edge_band = 1_500_000_i64; // 1.5 mm band along south & north board edges
    let keep_margin = 500_000_i64; // 0.5 mm clearance from connector/pad X span
    let mut forbidden: Vec<(i64, i64)> = Vec::new();
    for comp in state.components.values() {
        if comp.allow_edge_overhang {
            let b = comp.world_body_oriented().bbox();
            let c = comp.world_courtyard_bbox();
            let u = b.union(&c);
            if u.min_y <= bb.min_y + edge_band || u.max_y >= bb.max_y - edge_band {
                forbidden.push((u.min_x - bb.min_x - keep_margin, u.max_x - bb.min_x + keep_margin));
            }
        }
        for pad in &comp.pads {
            if !pad.has_copper() && pad.drill_nm <= 0 {
                continue;
            }
            let ppos = comp.pad_world_pos(pad);
            let half_x = (pad.size.0.max(pad.drill_nm) / 2).max(1);
            let half_y = (pad.size.1.max(pad.drill_nm) / 2).max(1);
            // Conservative axis-aligned pad bbox (handles any rotation)
            let r = half_x.max(half_y);
            if ppos.y - r <= bb.min_y + edge_band || ppos.y + r >= bb.max_y - edge_band {
                forbidden.push((
                    ppos.x - r - bb.min_x - keep_margin,
                    ppos.x + r - bb.min_x + keep_margin,
                ));
            }
        }
    }
    if forbidden.is_empty() {
        return center_tx;
    }

    let eval_tx = |tx: i64| -> (i64, i64, i64) {
        let tx1 = tx + tab_w;
        let mut overlap = 0i64;
        let mut min_clr = 2_000_000_i64;
        for &(fx0, fx1) in &forbidden {
            let ov = (tx1.min(fx1) - tx.max(fx0)).max(0);
            overlap += ov;
            if ov > 0 {
                min_clr = 0;
            } else {
                let d = if tx1 <= fx0 { fx0 - tx1 } else { tx - fx1 };
                min_clr = min_clr.min(d);
            }
        }
        // Minimize (overlap, -min_clr, |tx - center_tx|)
        (overlap, -min_clr, (tx - center_tx).abs())
    };

    // Fast path: center is completely clear with ample margin
    if eval_tx(center_tx).0 == 0 {
        return center_tx;
    }

    let mut candidates: Vec<i64> = Vec::new();
    candidates.push(center_tx);
    candidates.push(min_tx);
    candidates.push(max_tx);
    let step = 500_000_i64;
    let mut x = min_tx;
    while x <= max_tx {
        candidates.push(x);
        x += step;
    }
    for &(fx0, fx1) in &forbidden {
        for cand in [fx0 - tab_w, fx1] {
            if cand >= min_tx && cand <= max_tx {
                candidates.push(cand);
            }
        }
    }
    crate::compact_sort(&mut candidates);
    candidates.dedup();

    let mut best_tx = center_tx;
    let mut best_score = eval_tx(center_tx);
    for cand in candidates {
        let sc = eval_tx(cand);
        if sc < best_score {
            best_score = sc;
            best_tx = cand;
        }
    }
    best_tx
}

fn mousebite_local_holes(tab_w: i64) -> Vec<(Pt, i64)> {
    let avail = (tab_w - 2 * MOUSEBITE_EDGE_INSET_NM).max(0);
    let n = ((avail / MOUSEBITE_PITCH_NM) + 1).clamp(1, 7) as usize;
    let span = ((n - 1) as i64) * MOUSEBITE_PITCH_NM;
    let start_x = -span / 2;
    (0..n)
        .map(|i| (Pt::new(start_x + (i as i64) * MOUSEBITE_PITCH_NM, 0), MOUSEBITE_DRILL_NM))
        .collect()
}

fn make_npth_mech(refdes: &str, fp: &str, pos: Pt, holes: Vec<(Pt, i64)>) -> Component {
    let mut min_x = 0i64;
    let mut max_x = 0i64;
    let mut max_r = 0i64;
    let pads: Vec<Pad> = holes
        .into_iter()
        .enumerate()
        .map(|(idx, (lp, dia))| {
            let r = dia / 2;
            min_x = min_x.min(lp.x - r);
            max_x = max_x.max(lp.x + r);
            max_r = max_r.max(r);
            Pad {
                id: format!("H{}", idx + 1),
                pos: lp,
                size: (0, 0),
                rot_mdeg: 0,
                shape: PadShape::Circle,
                hole_type: HoleType::Npth,
                drill_nm: dia,
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: Vec::new(),
                pin_type: PinType::Nc,
                thermal_relief: false,
                fine_pitch: false,
            }
        })
        .collect();
    let rect = RectNm::new(min_x, -max_r, max_x, max_r);
    Component {
        refdes: refdes.to_string(),
        footprint_name: fp.to_string(),
        value: String::new(),
        lcsc: None,
        mpn: None,
        voltage_rating_mv: None,
        power_rating_mw: None,
        sch_group: None,
        mount_type: MountType::Mech,
        dnp: true,
        side: Layer::Top,
        pos,
        rot_mdeg: 0,
        locked: true,
        allow_edge_overhang: true,
        edge_datum_local: Pt::new(0, 0),
        cpl_rot_offset_mdeg: 0,
        cpl_xy_offset_nm: Pt::new(0, 0),
        height_nm: None,
        model3d: None,
        courtyard: rect,
        body: rect,
        pads,
        pin_aliases: BTreeMap::new(),
        nc_pads: BTreeSet::new(),
        internal_groups: Vec::new(),
        waived_checks: std::collections::BTreeSet::new(),
        silk: Vec::new(),
        courtyard_extra: Vec::new(),
        thermal_vias: Vec::new(),
    }
}

fn make_panel_fiducial(refdes: &str, pos: Pt) -> Component {
    let pad = Pad {
        id: "1".to_string(),
        pos: Pt::new(0, 0),
        size: (FIDUCIAL_CU_DIA_NM, FIDUCIAL_CU_DIA_NM),
        rot_mdeg: 0,
        shape: PadShape::Circle,
        hole_type: HoleType::None,
        drill_nm: 0,
        slot_nm: None,
        mask_expansion_nm: Some(FIDUCIAL_MASK_EXP_NM),
        paste_apertures: Vec::new(),
        pin_type: PinType::Nc,
        thermal_relief: false,
        fine_pitch: false,
    };
    let r = RectNm::from_center_size(Pt::new(0, 0), 2 * NM_PER_MM, 2 * NM_PER_MM);
    Component {
        refdes: refdes.to_string(),
        footprint_name: "Fiducial_1mm".to_string(),
        value: String::new(),
        lcsc: None,
        mpn: None,
        voltage_rating_mv: None,
        power_rating_mw: None,
        sch_group: None,
        mount_type: MountType::Mech,
        dnp: true,
        side: Layer::Top,
        pos,
        rot_mdeg: 0,
        locked: true,
        allow_edge_overhang: false,
        edge_datum_local: Pt::new(0, 0),
        cpl_rot_offset_mdeg: 0,
        cpl_xy_offset_nm: Pt::new(0, 0),
        height_nm: None,
        model3d: None,
        courtyard: r,
        body: RectNm::from_center_size(Pt::new(0, 0), FIDUCIAL_CU_DIA_NM, FIDUCIAL_CU_DIA_NM),
        pads: vec![pad],
        pin_aliases: BTreeMap::new(),
        nc_pads: BTreeSet::new(),
        internal_groups: Vec::new(),
        waived_checks: std::collections::BTreeSet::new(),
        silk: Vec::new(),
        courtyard_extra: Vec::new(),
        thermal_vias: Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{CopperOrigin, NetClass};
    use crate::geom_exact::{polygon_area_2x, polygon_is_self_intersecting};

    fn sample_single_board() -> BoardState {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            20 * NM_PER_MM,
            15 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let pad1 = Pad {
            id: "1".into(),
            pos: Pt::new(-750_000, 0),
            size: (800_000, 900_000),
            rot_mdeg: 0,
            shape: PadShape::Rect,
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![RectNm::from_center_size(Pt::new(0, 0), 800_000, 900_000)],
            pin_type: PinType::Passive,
            thermal_relief: true,
            fine_pitch: false,
        };
        let r1 = Component {
            refdes: "R1".into(),
            footprint_name: "0603".into(),
            value: "10k".into(),
            lcsc: Some("C25804".into()),
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(10 * NM_PER_MM, 7_500_000),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 3 * NM_PER_MM, 2 * NM_PER_MM),
            body: RectNm::from_center_size(Pt::new(0, 0), 1_600_000, 800_000),
            pads: vec![pad1],
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: Vec::new(),
            courtyard_extra: Vec::new(),
            thermal_vias: Vec::new(),
        };
        Arc::make_mut(&mut st.components).insert("R1".into(), r1);
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("R1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(5 * NM_PER_MM, 7_500_000),
            b: Pt::new(15 * NM_PER_MM, 7_500_000),
            width_nm: 250_000,
            net: "GND".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        st
    }

    #[test]
    fn test_expand_panel_none_is_identity() {
        let st = sample_single_board();
        let exp = expand_panel(&st).unwrap();
        assert_eq!(exp.components.len(), 1);
        assert_eq!(exp.outline.as_ref().unwrap().width_nm, 20 * NM_PER_MM);
    }

    #[test]
    fn test_expand_panel_vscore_2x2() {
        let mut st = sample_single_board();
        st.panel = Some(PanelConfig {
            cols: 2,
            rows: 2,
            rail_nm: 5 * NM_PER_MM,
            gap_nm: 0,
            style: PanelStyle::VScore,
        });
        let exp = expand_panel(&st).unwrap();
        assert!(exp.panel.is_none(), "expanded panel must clear panel config");
        let ol = exp.outline.as_ref().unwrap();
        // 2*5 + 2*20 = 50 mm; 2*5 + 2*15 = 40 mm
        assert_eq!(ol.width_nm, 50 * NM_PER_MM);
        assert_eq!(ol.height_nm, 40 * NM_PER_MM);
        // 3 vertical V-score lines (5, 25, 45) + 3 horizontal (5, 20, 35) = 6
        assert_eq!(ol.vscore_lines.len(), 6);
        assert!(ol.cutouts.is_empty());
        // 4 tiled R1 + 4 tooling holes + 3 fiducials = 11
        assert_eq!(exp.components.len(), 11);
        assert_eq!(exp.tracks.len(), 4);
        assert!(exp.components.contains_key("P1x1_R1"));
        assert!(exp.components.contains_key("P2x2_R1"));
        assert!(exp.components.contains_key("PANEL_TH4"));
        assert!(exp.components.contains_key("PANEL_FID3"));
    }

    #[test]
    fn test_expand_panel_mousebite_2x2_simple_cutouts_and_holes() {
        let mut st = sample_single_board();
        st.panel = Some(PanelConfig {
            cols: 2,
            rows: 2,
            rail_nm: 5 * NM_PER_MM,
            gap_nm: 2 * NM_PER_MM,
            style: PanelStyle::MouseBite,
        });
        let exp = expand_panel(&st).unwrap();
        let ol = exp.outline.as_ref().unwrap();
        // 2*5 + 3*2 + 2*20 = 56 mm; 2*5 + 3*2 + 2*15 = 46 mm
        assert_eq!(ol.width_nm, 56 * NM_PER_MM);
        assert_eq!(ol.height_nm, 46 * NM_PER_MM);
        assert!(ol.vscore_lines.is_empty());
        // cols + 1 = 3 simple non-self-intersecting CCW comb cutouts strictly inside outer box
        assert_eq!(ol.cutouts.len(), 3);
        for (ci, cut) in ol.cutouts.iter().enumerate() {
            assert!(
                !polygon_is_self_intersecting(cut),
                "mousebite cutout {} self-intersects!",
                ci
            );
            assert!(polygon_area_2x(cut) > 0, "mousebite cutout {} must be CCW", ci);
            for p in cut {
                assert!(
                    p.x >= 5 * NM_PER_MM && p.x <= ol.width_nm - 5 * NM_PER_MM,
                    "cutout point outside rail X: {:?}",
                    p
                );
                assert!(
                    p.y >= 5 * NM_PER_MM && p.y <= ol.height_nm - 5 * NM_PER_MM,
                    "cutout point outside rail Y: {:?}",
                    p
                );
            }
        }
        // Verify 0.5 mm NPTH mouse-bite drills exist (>= 8 clusters * 5 holes = 40 holes)
        let mb_holes: usize = exp
            .components
            .values()
            .filter(|c| c.footprint_name == "MouseBite_0.5mm")
            .map(|c| {
                c.pads
                    .iter()
                    .filter(|p| p.hole_type == HoleType::Npth && p.drill_nm == 500_000)
                    .count()
            })
            .sum();
        assert!(mb_holes >= 24, "expected >= 24 mousebite 0.5mm NPTH drills, got {}", mb_holes);
        // Verify 4x 3.0 mm tooling holes
        let th_holes: usize = exp
            .components
            .values()
            .filter(|c| c.footprint_name == "ToolingHole_3.0mm")
            .count();
        assert_eq!(th_holes, 4);
    }

    #[test]
    fn test_expand_panel_railless_mousebite_2x2_slots_and_bridges() {
        let mut st = sample_single_board();
        st.panel = Some(PanelConfig {
            cols: 2,
            rows: 2,
            rail_nm: 0,
            gap_nm: 2 * NM_PER_MM,
            style: PanelStyle::MouseBite,
        });
        let exp = expand_panel(&st).unwrap();
        let ol = exp.outline.as_ref().unwrap();
        // 1 interior comb + 2 outer horizontal slots (west + east for row gap 1) = 3 cutouts
        assert_eq!(ol.cutouts.len(), 3);
        for (ci, cut) in ol.cutouts.iter().enumerate() {
            assert!(!polygon_is_self_intersecting(cut), "cutout {} self-intersects", ci);
            assert!(polygon_area_2x(cut) > 0, "cutout {} must be CCW", ci);
            for p in cut {
                assert!(p.x > 0 && p.x < ol.width_nm, "cutout {} x outside interior: {:?}", ci, p);
                assert!(p.y > 0 && p.y < ol.height_nm, "cutout {} y outside interior: {:?}", ci, p);
            }
        }
        // Interior comb has > 4 vertices because horizontal arms flank the tabs
        assert!(ol.cutouts[0].len() > 4, "interior comb should have horizontal arms");
        // Outer bridge mouse-bite holes exist on vertical and horizontal channels
        assert!(exp.components.contains_key("PANEL_MB_VG1_S"));
        assert!(exp.components.contains_key("PANEL_MB_VG1_N"));
        assert!(exp.components.contains_key("PANEL_MB_HG1_W"));
        assert!(exp.components.contains_key("PANEL_MB_HG1_E"));
    }

    #[test]
    fn test_expand_panel_narrow_board_fiducials_and_mousebite_bounds() {
        let mut st = BoardState::new();
        // Narrow 4 mm x 20 mm board in 1x1 panel with 5 mm rails -> panel_w = 18 mm > 15 mm,
        // test 3 mm x 20 mm with 5 mm rails -> panel_w = 13 mm < 2*(5 + 2.5)=15 mm (VScore)
        st.outline = Some(Arc::new(BoardOutline::rect(
            3 * NM_PER_MM,
            20 * NM_PER_MM,
            1_600_000,
            1,
        )));
        st.panel = Some(PanelConfig {
            cols: 1,
            rows: 1,
            rail_nm: 5 * NM_PER_MM,
            gap_nm: 0,
            style: PanelStyle::VScore,
        });
        let exp = expand_panel(&st).unwrap();
        // Fiducials repositioned onto vertical rails since panel_w=13mm < 15mm, panel_h=30mm >= 15mm
        let f1 = &exp.components["PANEL_FID1"];
        let f2 = &exp.components["PANEL_FID2"];
        let f3 = &exp.components["PANEL_FID3"];
        assert_ne!(f1.pos, f2.pos);
        assert!((f1.pos.y - f2.pos.y).abs() >= 2 * NM_PER_MM);
        assert!((f1.pos.x - f3.pos.x).abs() >= 2 * NM_PER_MM);

        // Mousebite on narrow 3.5 mm wide board: comb fingers exist (cutout has >4 pts) and holes fit in tab
        st.outline = Some(Arc::new(BoardOutline::rect(
            3_500_000,
            10 * NM_PER_MM,
            1_600_000,
            1,
        )));
        st.panel = Some(PanelConfig {
            cols: 1,
            rows: 1,
            rail_nm: 5 * NM_PER_MM,
            gap_nm: 2 * NM_PER_MM,
            style: PanelStyle::MouseBite,
        });
        let exp_mb = expand_panel(&st).unwrap();
        let ol = exp_mb.outline.as_ref().unwrap();
        assert!(ol.cutouts[0].len() > 4, "narrow 3.5 mm board must retain comb fingers");
        let holes = mousebite_local_holes(1_750_000);
        for (lp, dia) in &holes {
            assert!(lp.x.abs() + dia / 2 <= 1_750_000 / 2, "hole extends outside tab_w");
        }
    }

    #[test]
    fn test_expand_panel_pours_dirty_empty_nets_inverted_bounds_and_diff_pairs() {
        let mut st = sample_single_board();
        st.pours_dirty = true;
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(NM_PER_MM, NM_PER_MM),
            b: Pt::new(2 * NM_PER_MM, NM_PER_MM),
            width_nm: 250_000,
            net: String::new(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
            net_p: "USB_DP".into(),
            net_n: "USB_DM".into(),
            max_skew_nm: 500_000,
            gap_nm: Some(150_000),
            impedance_ohm: Some(90),
        });
        // Bounded pour completely outside board outline should be skipped rather than inverted
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: Some(RectNm::new(100 * NM_PER_MM, 0, 110 * NM_PER_MM, 10 * NM_PER_MM)),
            polygon: Vec::new(),
        });
        st.panel = Some(PanelConfig {
            cols: 2,
            rows: 1,
            rail_nm: 0,
            gap_nm: 0,
            style: PanelStyle::VScore,
        });
        let exp = expand_panel(&st).unwrap();
        assert!(exp.pours_dirty, "pours_dirty must be preserved");
        assert!(exp.tracks.iter().any(|t| t.net.is_empty()), "empty net must remain empty");
        assert!(exp.plane_intents.is_empty(), "out-of-tile bounded pour must be skipped");
        assert_eq!(exp.diff_pairs.len(), 2);
        assert_eq!(exp.diff_pairs[0].net_p, "P1x1_USB_DP");
        assert_eq!(exp.diff_pairs[0].gap_nm, Some(150_000));
        assert_eq!(exp.diff_pairs[0].impedance_ohm, Some(90));
        assert_eq!(exp.diff_pairs[1].net_n, "P2x1_USB_DM");
        assert_eq!(exp.diff_pairs[1].gap_nm, Some(150_000));
        assert_eq!(exp.diff_pairs[1].impedance_ohm, Some(90));
    }

    #[test]
    fn test_r3_mousebite_tangent_inset_railless_and_overhang_tab_avoidance() {
        // 1. Tangent snap-off (+0.25 mm outside each tile) & >= 0.55 mm hole-to-cutout inset
        let mut st = sample_single_board(); // 20 x 15 mm
        st.panel = Some(PanelConfig {
            cols: 2,
            rows: 2,
            rail_nm: 5 * NM_PER_MM,
            gap_nm: 2 * NM_PER_MM,
            style: PanelStyle::MouseBite,
        });
        let exp = expand_panel(&st).unwrap();
        // Tile (c=0, r=0) occupies y in [7mm, 22mm]: _S must sit at 6.75mm, _N at 22.25mm
        let mb_s = &exp.components["PANEL_MB_C1R1_S"];
        let mb_n = &exp.components["PANEL_MB_C1R1_N"];
        assert_eq!(mb_s.pos.y, 7 * NM_PER_MM - 250_000);
        assert_eq!(mb_n.pos.y, 22 * NM_PER_MM + 250_000);
        // Verify outer holes are inset >= 0.55 mm from tab edges (tab_w = 5.0 mm -> half = 2.5 mm)
        for p in &mb_s.pads {
            assert!(
                2_500_000 - p.pos.x.abs() >= 550_000,
                "outer hole {:?} closer than 0.55 mm to comb cutout corner",
                p.pos
            );
        }

        // 2. Rail-less MouseBite: bridge inset >= 1.1 mm and tangent inter-row perforations
        st.panel = Some(PanelConfig {
            cols: 2,
            rows: 2,
            rail_nm: 0,
            gap_nm: 2 * NM_PER_MM,
            style: PanelStyle::MouseBite,
        });
        let exp_rl = expand_panel(&st).unwrap();
        let vg_s = &exp_rl.components["PANEL_MB_VG1_S"];
        assert!(vg_s.pos.y >= 550_000, "rail-less bridge hole center y={} < 0.55 mm (inset < 1.1 mm)", vg_s.pos.y);
        // Inter-row gap is [15mm, 17mm]: R1_N at 15.25mm, R2_S at 16.75mm
        assert_eq!(exp_rl.components["PANEL_MB_C1R1_N"].pos.y, 15 * NM_PER_MM + 250_000);
        assert_eq!(exp_rl.components["PANEL_MB_C1R2_S"].pos.y, 17 * NM_PER_MM - 250_000);

        // 3. Overhanging connector centered on south edge shifts tab away from connector X-span
        let mut st_conn = sample_single_board(); // 20 x 15 mm, center X = 10 mm
        let mut conn = st_conn.components["R1"].clone();
        conn.refdes = "J_USB".into();
        conn.allow_edge_overhang = true;
        conn.pos = Pt::new(10 * NM_PER_MM, 0);
        conn.body = RectNm::new(-4 * NM_PER_MM, -1_400_000, 4 * NM_PER_MM, 4 * NM_PER_MM);
        conn.courtyard = RectNm::new(-4_500_000, -1_600_000, 4_500_000, 4_500_000);
        Arc::make_mut(&mut st_conn.components).insert("J_USB".into(), conn);
        st_conn.panel = Some(PanelConfig {
            cols: 1,
            rows: 1,
            rail_nm: 5 * NM_PER_MM,
            gap_nm: 2 * NM_PER_MM,
            style: PanelStyle::MouseBite,
        });
        let exp_conn = expand_panel(&st_conn).unwrap();
        let mb = &exp_conn.components["PANEL_MB_C1R1_S"];
        // Tile X starts at 7mm, connector center at 17mm (span [12.5mm, 21.5mm]); tab must shift clear of center!
        assert!(
            (mb.pos.x - 17 * NM_PER_MM).abs() >= 3 * NM_PER_MM,
            "mousebite tab center x={} should shift clear of centered south overhang connector at 17mm",
            mb.pos.x
        );
    }

    #[test]
    fn test_r3_vscore_rejects_rounded_corners_shatter_gap_and_overhang() {
        // 1. Rounded board corners rejected by VScore, allowed by MouseBite
        let mut st_round = sample_single_board();
        let mut ol = (*st_round.outline.as_ref().unwrap()).as_ref().clone();
        ol.corner_radius_nm = 2 * NM_PER_MM;
        st_round.outline = Some(Arc::new(ol));
        assert!(expand_panel_with(
            &st_round,
            PanelConfig { cols: 2, rows: 2, rail_nm: 5 * NM_PER_MM, gap_nm: 0, style: PanelStyle::VScore }
        ).is_err());
        assert!(expand_panel_with(
            &st_round,
            PanelConfig { cols: 2, rows: 2, rail_nm: 5 * NM_PER_MM, gap_nm: 2 * NM_PER_MM, style: PanelStyle::MouseBite }
        ).is_ok());

        // 2. Tiny shatter-risk non-zero gap (0 < gap < 2 mm) rejected by VScore; 0 and >= 2 mm ok
        let st = sample_single_board();
        assert!(expand_panel_with(
            &st,
            PanelConfig { cols: 2, rows: 1, rail_nm: 0, gap_nm: 500_000, style: PanelStyle::VScore }
        ).is_err());
        assert!(expand_panel_with(
            &st,
            PanelConfig { cols: 2, rows: 1, rail_nm: 0, gap_nm: 1_999_999, style: PanelStyle::VScore }
        ).is_err());
        assert!(expand_panel_with(
            &st,
            PanelConfig { cols: 2, rows: 1, rail_nm: 0, gap_nm: 2 * NM_PER_MM, style: PanelStyle::VScore }
        ).is_ok());

        // 3. Overhanging component across internal V-score boundary rejected when gap < overhang or rails present
        let mut st_ov = sample_single_board();
        let mut j = st_ov.components["R1"].clone();
        j.refdes = "J_USB".into();
        j.allow_edge_overhang = true;
        j.pos = Pt::new(0, 7_500_000); // west edge
        j.body = RectNm::new(-1_400_000, -4 * NM_PER_MM, 4 * NM_PER_MM, 4 * NM_PER_MM);
        Arc::make_mut(&mut st_ov.components).insert("J_USB".into(), j);
        // 2x1 with gap=0 -> west overhang crosses internal V-score between col 0 and col 1 -> Err
        assert!(expand_panel_with(
            &st_ov,
            PanelConfig { cols: 2, rows: 1, rail_nm: 0, gap_nm: 0, style: PanelStyle::VScore }
        ).is_err());
        // 1x1 with rail=5mm -> west overhang collides with left rail V-score boundary -> Err
        assert!(expand_panel_with(
            &st_ov,
            PanelConfig { cols: 1, rows: 1, rail_nm: 5 * NM_PER_MM, gap_nm: 0, style: PanelStyle::VScore }
        ).is_err());
        // 1x2 with rail=0, gap=0 -> west edge is panel exterior (no V-score on west!) -> Ok
        assert!(expand_panel_with(
            &st_ov,
            PanelConfig { cols: 1, rows: 2, rail_nm: 0, gap_nm: 0, style: PanelStyle::VScore }
        ).is_ok());
        // 2x1 with rail=0, gap=2.0mm >= 1.4mm overhang -> Ok
        assert!(expand_panel_with(
            &st_ov,
            PanelConfig { cols: 2, rows: 1, rail_nm: 0, gap_nm: 2 * NM_PER_MM, style: PanelStyle::VScore }
        ).is_ok());
    }

    #[test]
    fn test_r4_mousebite_min_gap_enforces_1_5mm_web() {
        let st = sample_single_board();
        for bad_gap in [1_000_000, 1_490_000, 1_499_999] {
            let err = expand_panel_with(
                &st,
                PanelConfig {
                    cols: 2,
                    rows: 1,
                    rail_nm: 0,
                    gap_nm: bad_gap,
                    style: PanelStyle::MouseBite,
                },
            )
            .unwrap_err();
            assert!(
                err.to_string().contains("1.5 mm"),
                "expected actionable 1.5 mm error for gap={}, got {}",
                bad_gap,
                err
            );
        }
        assert!(expand_panel_with(
            &st,
            PanelConfig {
                cols: 2,
                rows: 1,
                rail_nm: 0,
                gap_nm: 1_500_000,
                style: PanelStyle::MouseBite,
            },
        )
        .is_ok());
    }
}
