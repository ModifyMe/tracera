//! Unified 3-tier collision-free `1.0 mm` auto-refdes generator hosted in `BoardState::labels`.
//! Single source of truth consumed by DRC, Gerber, KiCad 8, PNG, and SVG.

use std::sync::Arc;

use crate::board::{BoardState, KeepoutShape, Layer, MountType, SilkLabel};
use crate::geom_exact::{
    dist_sq128, point_in_polygon, polygon_bbox, segment_to_segment_lt, OrientedRoundRect, Pt,
    RectNm,
};
use crate::guardrails::NM_PER_UM;

/// Estimate ink bounding box of a stroke-rendered silkscreen label centered at `pos`.
pub fn label_ink_bbox(text: &str, pos: Pt, size_nm: i64, stroke_nm: i64, rot_mdeg: i32) -> RectNm {
    let n = text.chars().count().max(1) as i64;
    let char_w = (size_nm * 62) / 100;
    let gap_w = (size_nm * 30) / 100;
    let total_w = n * char_w + (n - 1).max(0) * gap_w + stroke_nm;
    let total_h = size_nm + stroke_nm;
    OrientedRoundRect::new(pos, total_w, total_h, 0, rot_mdeg).bbox()
}

/// Recompute collision-free auto-refdes labels into `state.labels`, preserving all user labels.
pub fn refresh_auto_refdes(state: &mut BoardState) {
    let Some(outline) = state.outline.clone() else {
        return;
    };
    let board_bb = outline.bbox();
    let rules = state.rules.clone();

    // Preserve user-placed labels; rebuild auto_refdes entries cleanly.
    let mut kept: Vec<SilkLabel> = state
        .labels
        .iter()
        .filter(|l| l.auto_refdes.is_none())
        .cloned()
        .collect();

    // Precompute obstacle rectangles per layer:
    // mask_obs[li]: all pad solder mask openings + fiducial mask rings + untented vias
    // mech_obs[li]: mounting hole screw-head keepouts (both layers)
    // body_obs[li]: component body bounding boxes
    let mut mask_obs: [Vec<RectNm>; 2] = [Vec::new(), Vec::new()];
    let mut mech_obs: [Vec<RectNm>; 2] = [Vec::new(), Vec::new()];
    let mut body_obs: [Vec<RectNm>; 2] = [Vec::new(), Vec::new()];

    for comp in state.components.values() {
        let li_comp = if comp.side == Layer::Top { 0 } else { 1 };
        if comp.mount_type != MountType::Mech {
            body_obs[li_comp].push(comp.world_body_oriented().bbox());
        }
        for pad in &comp.pads {
            let exp = pad.mask_expansion_nm.unwrap_or(rules.mask_expansion_nm);
            if pad.has_copper() {
                let bb = comp.pad_world_oriented(pad).bbox().expand(exp);
                if pad.occupies_layer(Layer::Top, comp.side) {
                    mask_obs[0].push(bb);
                }
                if pad.occupies_layer(Layer::Bottom, comp.side) {
                    mask_obs[1].push(bb);
                }
            } else if pad.drill_nm > 0 || pad.slot_nm.is_some() {
                // NPTH hole / slotted NPTH opening
                let bb = if let Some((p0, p1, w)) = comp.pad_slot_capsule(pad) {
                    let r = w / 2 + 150 * NM_PER_UM;
                    RectNm::new(
                        p0.x.min(p1.x) - r,
                        p0.y.min(p1.y) - r,
                        p0.x.max(p1.x) + r,
                        p0.y.max(p1.y) + r,
                    )
                } else {
                    let c = comp.pad_world_pos(pad);
                    let r = pad.drill_nm / 2 + 150 * NM_PER_UM;
                    RectNm::new(c.x - r, c.y - r, c.x + r, c.y + r)
                };
                mask_obs[0].push(bb);
                mask_obs[1].push(bb);
            }
        }
    }

    for via in state.all_vias() {
        let r = via.outer_dia_nm / 2 + rules.mask_expansion_nm;
        let bb = RectNm::new(via.pos.x - r, via.pos.y - r, via.pos.x + r, via.pos.y + r);
        if !via.tented_top {
            mask_obs[0].push(bb);
        }
        if !via.tented_bottom {
            mask_obs[1].push(bb);
        }
    }

    for k in state.keepouts.iter() {
        let bb = match k.shape {
            KeepoutShape::Rect(r) => r,
            KeepoutShape::Circle { center, radius_nm } => RectNm::new(
                center.x - radius_nm,
                center.y - radius_nm,
                center.x + radius_nm,
                center.y + radius_nm,
            ),
        };
        if k.layers.applies_to(Layer::Top) {
            mech_obs[0].push(bb);
        }
        if k.layers.applies_to(Layer::Bottom) {
            mech_obs[1].push(bb);
        }
    }

    let mut placed_boxes: [Vec<RectNm>; 2] = [Vec::new(), Vec::new()];
    for l in &kept {
        let li = if l.layer == Layer::Top { 0 } else { 1 };
        placed_boxes[li].push(label_ink_bbox(&l.text, l.pos, l.size_nm, l.stroke_nm, l.rot_mdeg));
    }

    // Collect eligible components (skip MountType::Mech: mounting holes & fiducials)
    // Sort by (courtyard_area asc, refdes asc) so cramped small passives claim slots first.
    let mut comps: Vec<&crate::board::Component> = state
        .components
        .values()
        .filter(|c| c.mount_type != MountType::Mech)
        .collect();
    crate::compact_sort_by(&mut comps, |a, b| {
        let aa = (a.courtyard.width() as i128) * (a.courtyard.height() as i128);
        let ba = (b.courtyard.width() as i128) * (b.courtyard.height() as i128);
        aa.cmp(&ba).then_with(|| a.refdes.cmp(&b.refdes))
    });

    let stroke_nm = rules.min_silk_width_nm.max(150 * NM_PER_UM);
    let std_size_nm = rules.min_silk_height_nm.max(1_000_000);
    let fallback_size_nm = 800 * NM_PER_UM;
    let mask_clr = rules.min_silk_to_mask_nm.max(150 * NM_PER_UM);
    let edge_inset = 250 * NM_PER_UM;
    let label_clr = 150 * NM_PER_UM;

    let cutout_bbs: Vec<RectNm> = outline.cutouts.iter().map(|c| polygon_bbox(c)).collect();

    let is_inside_board = |bb: RectNm| -> bool {
        let corners = [
            Pt::new(bb.min_x, bb.min_y),
            Pt::new(bb.max_x, bb.min_y),
            Pt::new(bb.max_x, bb.max_y),
            Pt::new(bb.min_x, bb.max_y),
            bb.center(),
        ];
        let bb_edges = [
            (corners[0], corners[1]),
            (corners[1], corners[2]),
            (corners[2], corners[3]),
            (corners[3], corners[0]),
        ];
        let expanded = bb.expand(edge_inset);
        for &p in &corners {
            if !point_in_polygon(p, &outline.outer) {
                return false;
            }
            for cut in &outline.cutouts {
                if point_in_polygon(p, cut) {
                    return false;
                }
            }
        }
        // Check label edges clear outer boundary by edge_inset (also catches concave corners)
        let n = outline.outer.len();
        for i in 0..n {
            let a = outline.outer[i];
            let b = outline.outer[(i + 1) % n];
            for &(e0, e1) in &bb_edges {
                if segment_to_segment_lt(a, b, e0, e1, edge_inset) {
                    return false;
                }
            }
        }
        // Check cutout vertices & edges against bb + edge_inset (catches small cutouts inside bb
        // and cutout edges crossing through bb between corners)
        for (ci, cut) in outline.cutouts.iter().enumerate() {
            if !expanded.intersects(&cutout_bbs[ci]) {
                continue;
            }
            let m = cut.len();
            for i in 0..m {
                let a = cut[i];
                if expanded.contains_pt(a) {
                    return false;
                }
                let b = cut[(i + 1) % m];
                for &(e0, e1) in &bb_edges {
                    if segment_to_segment_lt(a, b, e0, e1, edge_inset) {
                        return false;
                    }
                }
            }
        }
        true
    };

    let dirs: [(i64, i64); 8] = [
        (0, 1),
        (0, -1),
        (1, 0),
        (-1, 0),
        (1, 1),
        (-1, 1),
        (1, -1),
        (-1, -1),
    ];
    let rings: [i64; 6] = [0, 400_000, 900_000, 1_500_000, 2_200_000, 3_000_000];

    for comp in comps {
        let li = if comp.side == Layer::Top { 0 } else { 1 };
        let crtyd = comp.world_courtyard_bbox();
        // Anchor overhangs (e.g. west-edge USB-C) to crtyd ∩ board_bb
        let anchor_min_x = crtyd.min_x.max(board_bb.min_x);
        let anchor_max_x = crtyd.max_x.min(board_bb.max_x);
        let anchor_min_y = crtyd.min_y.max(board_bb.min_y);
        let anchor_max_y = crtyd.max_y.min(board_bb.max_y);
        let anchor = if anchor_min_x <= anchor_max_x && anchor_min_y <= anchor_max_y {
            RectNm::new(anchor_min_x, anchor_min_y, anchor_max_x, anchor_max_y)
        } else {
            RectNm::from_center_size(board_bb.center(), 100_000, 100_000)
        };
        let ac = anchor.center();

        let mut chosen: Option<(Pt, i64, i32)> = None;

        // Tier 1: 1.0 mm clear of mask, mech, bodies, placed labels, board edges
        // Tier 2: 1.0 mm clear of mask, mech, placed labels, board edges (allows inside pad-free body)
        // Tier 3: 0.8 mm fallback with same strict mask/edge clearances
        let tiers = [
            (std_size_nm, true),
            (std_size_nm, false),
            (fallback_size_nm, false),
        ];

        'tier: for &(sz, avoid_bodies) in &tiers {
            // In Tier 2+, also try dead-center of anchor first (clean inside large IC / USB-C bodies)
            if !avoid_bodies {
                for &rot in &[0_i32, 90_000] {
                    let bb = label_ink_bbox(&comp.refdes, ac, sz, stroke_nm, rot);
                    if is_inside_board(bb)
                        && !mask_obs[li].iter().any(|m| bb.expand(mask_clr).intersects(m))
                        && !mech_obs[li].iter().any(|m| bb.intersects(m))
                        && !placed_boxes[li]
                            .iter()
                            .any(|p| bb.expand(label_clr).intersects(p))
                    {
                        chosen = Some((ac, sz, rot));
                        break 'tier;
                    }
                }
            }

            let mut best: Option<(i128, Pt, i64, i32)> = None;
            for &ring in &rings {
                for &(dx, dy) in &dirs {
                    for &rot in &[0_i32, 90_000] {
                        let tmp = label_ink_bbox(&comp.refdes, Pt::new(0, 0), sz, stroke_nm, rot);
                        let hw = tmp.width() / 2;
                        let hh = tmp.height() / 2;
                        let gap = 250 * NM_PER_UM + ring;
                        let cx = if dx > 0 {
                            anchor.max_x + hw + gap
                        } else if dx < 0 {
                            anchor.min_x - hw - gap
                        } else {
                            ac.x
                        };
                        let cy = if dy > 0 {
                            anchor.max_y + hh + gap
                        } else if dy < 0 {
                            anchor.min_y - hh - gap
                        } else {
                            ac.y
                        };
                        let pos = Pt::new(cx, cy);
                        let bb = label_ink_bbox(&comp.refdes, pos, sz, stroke_nm, rot);
                        if !is_inside_board(bb) {
                            continue;
                        }
                        if mask_obs[li].iter().any(|m| bb.expand(mask_clr).intersects(m)) {
                            continue;
                        }
                        if mech_obs[li].iter().any(|m| bb.intersects(m)) {
                            continue;
                        }
                        if avoid_bodies && body_obs[li].iter().any(|b| bb.intersects(b)) {
                            continue;
                        }
                        if placed_boxes[li]
                            .iter()
                            .any(|p| bb.expand(label_clr).intersects(p))
                        {
                            continue;
                        }
                        let d2 = dist_sq128(pos, ac) + if rot != 0 { 100_000_000_000 } else { 0 };
                        if best.is_none_or(|(bd, _, _, _)| d2 < bd) {
                            best = Some((d2, pos, sz, rot));
                        }
                    }
                }
                if best.is_some() {
                    break;
                }
            }
            if let Some((_, pos, sz, rot)) = best {
                chosen = Some((pos, sz, rot));
                break 'tier;
            }
        }

        // Safe non-panicking fallback for extreme < 3 mm narrow boards
        let (pos, size_nm, rot_mdeg) = chosen.unwrap_or_else(|| {
            let safe_x = if board_bb.width() > 2 * edge_inset {
                ac.x.clamp(board_bb.min_x + edge_inset, board_bb.max_x - edge_inset)
            } else {
                board_bb.center().x
            };
            let safe_y = if board_bb.height() > 2 * edge_inset {
                ac.y.clamp(board_bb.min_y + edge_inset, board_bb.max_y - edge_inset)
            } else {
                board_bb.center().y
            };
            (Pt::new(safe_x, safe_y), fallback_size_nm, 0)
        });

        let bb = label_ink_bbox(&comp.refdes, pos, size_nm, stroke_nm, rot_mdeg);
        placed_boxes[li].push(bb);
        kept.push(SilkLabel {
            text: comp.refdes.clone(),
            pos,
            layer: comp.side,
            size_nm,
            stroke_nm,
            rot_mdeg,
            auto_refdes: Some(comp.refdes.clone()),
        });
    }

    state.labels = Arc::new(kept);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{BoardOutline, Component, HoleType, Pad, PadShape, PinType};
    use std::collections::{BTreeMap, BTreeSet};

    fn dummy_comp(refdes: &str, pos: Pt, side: Layer, mount: MountType) -> Component {
        Component {
            refdes: refdes.to_string(),
            footprint_name: "R_0603".to_string(),
            value: "10k".to_string(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: mount,
            dnp: false,
            side,
            pos,
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::new(-1_400_000, -700_000, 1_400_000, 700_000),
            body: RectNm::new(-800_000, -400_000, 800_000, 400_000),
            pads: vec![Pad {
                id: "1".to_string(),
                pos: Pt::new(-800_000, 0),
                size: (800_000, 900_000),
                rot_mdeg: 0,
                shape: PadShape::Rect,
                hole_type: HoleType::None,
                drill_nm: 0,
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: vec![],
                pin_type: PinType::Passive,
                thermal_relief: true,
                fine_pitch: false,
            }],
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        }
    }

    #[test]
    fn test_narrow_board_no_panic_and_skips_mech() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            2_000_000, 2_000_000, 1_600_000, 1,
        )));
        let comps = Arc::make_mut(&mut st.components);
        comps.insert(
            "R1".to_string(),
            dummy_comp("R1", Pt::new(1_000_000, 1_000_000), Layer::Top, MountType::Smd),
        );
        comps.insert(
            "F1".to_string(),
            dummy_comp("F1", Pt::new(500_000, 500_000), Layer::Top, MountType::Mech),
        );
        refresh_auto_refdes(&mut st);
        assert_eq!(st.labels.len(), 1);
        assert_eq!(st.labels[0].auto_refdes.as_deref(), Some("R1"));
    }

    #[test]
    fn test_pad_slot_capsule_rotations_and_mirror() {
        let mut comp = dummy_comp("J1", Pt::new(10_000_000, 20_000_000), Layer::Top, MountType::Tht);
        comp.rot_mdeg = 270_000;
        let pad_v = Pad {
            id: "SH1".to_string(),
            pos: Pt::new(1_000_000, 0),
            size: (1_200_000, 2_200_000),
            rot_mdeg: 0,
            shape: PadShape::Obround,
            hole_type: HoleType::Pth,
            drill_nm: 600_000,
            slot_nm: Some((600_000, 1_600_000)), // vertical in pad-local -> horizontal after 270 deg!
            mask_expansion_nm: None,
            paste_apertures: vec![],
            pin_type: PinType::Passive,
            thermal_relief: false,
            fine_pitch: false,
        };
        let (p0, p1, w) = comp.pad_slot_capsule(&pad_v).unwrap();
        assert_eq!(w, 600_000);
        // Center is (10, 19) mm; local half (0, 0.5mm) rotated 270 -> (+0.5mm, 0)
        assert_eq!(p0, Pt::new(9_500_000, 19_000_000));
        assert_eq!(p1, Pt::new(10_500_000, 19_000_000));

        // Horizontal local slot (sx > sy) on Bottom with comp rot 90 & pad rot 0
        comp.side = Layer::Bottom;
        comp.rot_mdeg = 90_000;
        let mut pad_h = pad_v.clone();
        pad_h.slot_nm = Some((1_600_000, 600_000));
        let (q0, q1, qw) = comp.pad_slot_capsule(&pad_h).unwrap();
        assert_eq!(qw, 600_000);
        // local pos (1,0) X-mirrored -> (-1,0) rotated 90 -> (0,-1) => center (10, 19)
        // local half (0.5, 0) rotated 90 -> (0, 0.5) => (10, 18.5) .. (10, 19.5)
        assert_eq!(q0, Pt::new(10_000_000, 18_500_000));
        assert_eq!(q1, Pt::new(10_000_000, 19_500_000));
    }

    #[test]
    fn test_label_ink_bbox_arbitrary_angle() {
        let bb0 = label_ink_bbox("U10", Pt::new(0, 0), 1_000_000, 150_000, 0);
        let bb45 = label_ink_bbox("U10", Pt::new(0, 0), 1_000_000, 150_000, 45_000);
        // Rotated 45° bounding box must be taller than unrotated 0° box
        assert!(bb45.height() > bb0.height());
        assert!(bb45.width() > 1_500_000);
    }

    #[test]
    fn test_auto_refdes_avoids_small_interior_cutout_and_slotted_npth() {
        let mut st = BoardState::new();
        let mut ol = BoardOutline::rect(30_000_000, 30_000_000, 1_600_000, 1);
        // Small 0.5 mm x 0.5 mm cutout directly north of R1 (at y = 16.5..17.0) where Tier-1 prefers placing refdes
        let cut = vec![
            Pt::new(14_750_000, 16_300_000),
            Pt::new(15_250_000, 16_300_000),
            Pt::new(15_250_000, 16_800_000),
            Pt::new(14_750_000, 16_800_000),
        ];
        let cut_bb = polygon_bbox(&cut);
        ol.cutouts.push(cut);
        st.outline = Some(Arc::new(ol));

        let comps = Arc::make_mut(&mut st.components);
        comps.insert(
            "R1".to_string(),
            dummy_comp("R1", Pt::new(15_000_000, 15_000_000), Layer::Top, MountType::Smd),
        );
        // Slotted NPTH directly south of R1 (spanning x = 13..17 mm, y = 13.5 mm)
        let mut slot_mech = dummy_comp("H1", Pt::new(15_000_000, 13_500_000), Layer::Top, MountType::Mech);
        slot_mech.pads = vec![Pad {
            id: "1".to_string(),
            pos: Pt::new(0, 0),
            size: (0, 0),
            rot_mdeg: 0,
            shape: PadShape::Obround,
            hole_type: HoleType::Npth,
            drill_nm: 600_000,
            slot_nm: Some((4_000_000, 600_000)),
            mask_expansion_nm: None,
            paste_apertures: vec![],
            pin_type: PinType::Nc,
            thermal_relief: false,
            fine_pitch: false,
        }];
        comps.insert("H1".to_string(), slot_mech);

        refresh_auto_refdes(&mut st);
        assert_eq!(st.labels.len(), 1);
        let lbl = &st.labels[0];
        let lbb = label_ink_bbox(&lbl.text, lbl.pos, lbl.size_nm, lbl.stroke_nm, lbl.rot_mdeg);
        assert!(!lbb.intersects(&cut_bb), "auto-refdes must not straddle small interior cutout");
        let slot_bb = RectNm::new(13_000_000, 13_200_000, 17_000_000, 13_800_000);
        assert!(!lbb.intersects(&slot_bb), "auto-refdes must not overlap slotted NPTH");
    }
}
