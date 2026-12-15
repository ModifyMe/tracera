//! Octilinear 45°-chamfered trombone length-matching meander pass for `DiffPair`s (v2.1).
//! - Measures true electrical path length + via Z-barrels via `tracera_drc::net_electrical_path_length_nm`.
//! - Prefers `Layer::Top` and avoids plane layers so reference planes are never split.
//! - Checks foreign obstacles, board outline + cutouts, AND same-net self-clearance (`>= 3w` pitch, `>= 90°` bends).
//! - Protects mid-segment T-taps (same-net pads, vias, or tracks touching a segment interior).
//! - Verifies `net_connected_components` does not increase before committing each meander bump.

use std::cmp::Reverse;
use std::sync::Arc;

use tracera_core::{
    dist_sq128, dot128, isqrt128, point_in_polygon, point_to_oriented_roundrect_dist,
    point_to_segment_dist_sq, segment_to_oriented_roundrect_dist, segment_to_segment_dist_sq,
    BoardOutline, BoardState, CopperOrigin, HoleType, KeepoutShape, Layer,
    OrientedRoundRect, Pt, RectNm, TrackSegment, Via,
};

const MEANDER_MARGIN_NM: i64 = 15_000;
const TOUCH_TOL_NM: i64 = 5_000;

/// Collect all along-segment positions `s` (distance from `seg.a`) where any same-net pad, via,
/// or other track touches the strict interior of H/V segment `seg`.
fn mid_segment_t_tap_positions(
    state: &BoardState,
    all_vias: &[Via],
    seg_idx: usize,
    seg: &TrackSegment,
) -> Vec<i64> {
    let mut taps = Vec::new();
    let is_h = seg.a.y == seg.b.y;
    let is_v = seg.a.x == seg.b.x;
    if !is_h && !is_v {
        return taps;
    }
    let dir: i64 = if is_h {
        (seg.b.x - seg.a.x).signum()
    } else {
        (seg.b.y - seg.a.y).signum()
    };
    let proj = |pt: Pt| -> i64 {
        if is_h {
            (pt.x - seg.a.x) * dir
        } else {
            (pt.y - seg.a.y) * dir
        }
    };

    let end_tol2 = (seg.width_nm / 2 + 50_000) as i128;
    let end_tol2 = end_tol2 * end_tol2;
    let tap_r = seg.width_nm / 2 + 50_000;
    let tap_r2 = (tap_r as i128) * (tap_r as i128);

    for (i, other) in state.tracks.iter().enumerate() {
        if i == seg_idx || other.layer != seg.layer || other.net != seg.net {
            continue;
        }
        let r = seg.width_nm / 2 + other.width_nm / 2 + TOUCH_TOL_NM;
        let r2 = (r as i128) * (r as i128);
        for pt in [other.a, other.b] {
            if dist_sq128(pt, seg.a) <= end_tol2 || dist_sq128(pt, seg.b) <= end_tol2 {
                continue;
            }
            if point_to_segment_dist_sq(pt, seg.a, seg.b) <= r2 {
                taps.push(proj(pt));
            }
        }
    }

    let lc = state.layer_count();
    for v in all_vias {
        if v.net != seg.net || !v.spans_layer(seg.layer, lc) {
            continue;
        }
        if dist_sq128(v.pos, seg.a) <= end_tol2 || dist_sq128(v.pos, seg.b) <= end_tol2 {
            continue;
        }
        let r = seg.width_nm / 2 + v.outer_dia_nm / 2 + TOUCH_TOL_NM;
        if point_to_segment_dist_sq(v.pos, seg.a, seg.b) <= (r as i128) * (r as i128) {
            taps.push(proj(v.pos));
        }
    }

    if let Some(net) = state.nets.get(&seg.net) {
        for pr in &net.pads {
            if let Some((comp, pad, pos)) = state.resolve_pad(pr) {
                if !pad.occupies_layer(seg.layer, comp.side) {
                    continue;
                }
                if dist_sq128(pos, seg.a) <= end_tol2 || dist_sq128(pos, seg.b) <= end_tol2 {
                    continue;
                }
                let rect = comp.pad_world_oriented(pad);
                if segment_to_oriented_roundrect_dist(seg.a, seg.b, &rect) <= tap_r
                    || point_to_segment_dist_sq(pos, seg.a, seg.b) <= tap_r2
                {
                    taps.push(proj(pos));
                }
            }
        }
    }
    taps
}

/// Build an octilinear 45°-chamfered trombone bump polyline along straight horizontal or vertical segment `(a, b)`.
/// `s0` is distance along `(a, b)` where the bump starts; `h` is perpendicular amplitude (> 0); `sign` is +1 or -1.
fn build_trombone_polyline(
    a: Pt,
    b: Pt,
    s0: i64,
    chamfer: i64,
    flat: i64,
    h: i64,
    sign: i64,
) -> Option<Vec<Pt>> {
    let is_h = a.y == b.y;
    let is_v = a.x == b.x;
    if !is_h && !is_v {
        return None;
    }
    let len = if is_h {
        (b.x - a.x).abs()
    } else {
        (b.y - a.y).abs()
    };
    let dir: i64 = if is_h {
        (b.x - a.x).signum()
    } else {
        (b.y - a.y).signum()
    };
    if dir == 0 || chamfer <= 0 || h <= 0 {
        return None;
    }

    let c = chamfer.min(h);
    let span = if h > 2 * c {
        4 * c + flat
    } else {
        // Trapezoid bump (no vertical leg): 2*c_eff + flat
        2 * h + flat
    };
    if s0 < 50_000 || s0 + span > len - 50_000 {
        return None;
    }

    let pt_at = |along: i64, perp: i64| -> Pt {
        if is_h {
            Pt::new(a.x + dir * along, a.y + sign * perp)
        } else {
            Pt::new(a.x + sign * perp, a.y + dir * along)
        }
    };

    let mut pts = Vec::with_capacity(10);
    pts.push(a);
    pts.push(pt_at(s0, 0));
    if h > 2 * c {
        pts.push(pt_at(s0 + c, c));
        pts.push(pt_at(s0 + c, h - c));
        pts.push(pt_at(s0 + 2 * c, h));
        if flat > 0 {
            pts.push(pt_at(s0 + 2 * c + flat, h));
        }
        pts.push(pt_at(s0 + 3 * c + flat, h - c));
        pts.push(pt_at(s0 + 3 * c + flat, c));
        pts.push(pt_at(s0 + 4 * c + flat, 0));
    } else {
        pts.push(pt_at(s0 + h, h));
        if flat > 0 {
            pts.push(pt_at(s0 + h + flat, h));
        }
        pts.push(pt_at(s0 + 2 * h + flat, 0));
    }
    pts.push(b);
    pts.dedup();
    if pts.len() < 4 {
        return None;
    }
    Some(pts)
}

#[allow(clippy::too_many_arguments)]
fn bump_is_drc_and_self_clear(
    state: &BoardState,
    outline: &BoardOutline,
    all_vias: &[Via],
    seg_idx: usize,
    orig: &TrackSegment,
    partner_net: &str,
    pair_gap_nm: i64,
    pts: &[Pt],
) -> bool {
    let rules = &state.rules;
    let layer = orig.layer;
    let net = &orig.net;
    let w = orig.width_nm;
    let hw = w / 2;
    let net_clr = state.net_clearance(net).max(rules.min_clearance_nm);
    let edge_req = rules.min_copper_to_edge_nm + hw + MEANDER_MARGIN_NM;
    let edge_req2 = (edge_req as i128) * (edge_req as i128);
    let self_gap = net_clr.max(2 * w) + MEANDER_MARGIN_NM; // >= 3*w pitch center-to-center!
    let self_center_req = w + self_gap;
    let self_center_req2 = (self_center_req as i128) * (self_center_req as i128);

    // 1. Check bend angles (>= 90 deg) and self-clearance between opposing / non-corner bump segments
    let segs: Vec<(Pt, Pt)> = pts.windows(2).map(|w2| (w2[0], w2[1])).collect();
    for i in 0..segs.len() {
        if i + 1 < segs.len() {
            let v1 = segs[i].0.sub(segs[i].1);
            let v2 = segs[i + 1].1.sub(segs[i + 1].0);
            if dot128(v1.x, v1.y, v2.x, v2.y) > 0 {
                return false; // acute < 90 deg bend
            }
        }
        let di = segs[i].1.sub(segs[i].0);
        for j in (i + 2)..segs.len() {
            // Skip segments separated by a single 45-deg chamfer corner (j == i + 2) unless folding back
            if j == i + 2 {
                let dj = segs[j].1.sub(segs[j].0);
                if dot128(di.x, di.y, dj.x, dj.y) >= 0 {
                    continue;
                }
            }
            if segment_to_segment_dist_sq(segs[i].0, segs[i].1, segs[j].0, segs[j].1)
                < self_center_req2
            {
                return false;
            }
        }
    }

    // 2. Check newly displaced bump segments against board outline, cutouts, keepouts, foreign & same-net copper.
    //    `segs[0]` and `segs[last]` are strict collinear sub-segments of the already DRC-clean `orig`,
    //    so skipping them avoids false rejection from `+ MEANDER_MARGIN_NM` near orig's pad endpoints!
    let displaced = if segs.len() > 2 {
        &segs[1..segs.len() - 1]
    } else {
        &segs[..]
    };
    let n_edge = outline.outer.len();
    for &(sa, sb) in displaced {
        let mid = Pt::new((sa.x + sb.x) / 2, (sa.y + sb.y) / 2);
        if !point_in_polygon(sa, &outline.outer)
            || !point_in_polygon(sb, &outline.outer)
            || !point_in_polygon(mid, &outline.outer)
        {
            return false;
        }
        for cut in &outline.cutouts {
            if point_in_polygon(sa, cut)
                || point_in_polygon(sb, cut)
                || point_in_polygon(mid, cut)
            {
                return false;
            }
            let cn = cut.len();
            if cn >= 3 {
                for ci in 0..cn {
                    if segment_to_segment_dist_sq(sa, sb, cut[ci], cut[(ci + 1) % cn]) < edge_req2 {
                        return false;
                    }
                }
            }
        }
        for ei in 0..n_edge {
            if segment_to_segment_dist_sq(sa, sb, outline.outer[ei], outline.outer[(ei + 1) % n_edge])
                < edge_req2
            {
                return false;
            }
        }

        let sbb = RectNm::new(
            sa.x.min(sb.x) - hw,
            sa.y.min(sb.y) - hw,
            sa.x.max(sb.x) + hw,
            sa.y.max(sb.y) + hw,
        );

        // Keepouts
        for k in state.keepouts.iter() {
            if !k.block_copper
                || !k.layers.applies_to(layer)
                || !k.shape.bbox().expand(hw + MEANDER_MARGIN_NM).intersects(&sbb)
            {
                continue;
            }
            match k.shape {
                KeepoutShape::Circle { center, radius_nm } => {
                    let req = radius_nm + hw + MEANDER_MARGIN_NM;
                    if point_to_segment_dist_sq(center, sa, sb) < (req as i128) * (req as i128) {
                        return false;
                    }
                }
                KeepoutShape::Rect(r) => {
                    let rr = OrientedRoundRect::new(r.center(), r.width(), r.height(), 0, 0);
                    if segment_to_oriented_roundrect_dist(sa, sb, &rr) < hw + MEANDER_MARGIN_NM {
                        return false;
                    }
                }
            }
        }

        // All tracks (foreign AND same-net!)
        for (ti, other) in state.tracks.iter().enumerate() {
            if ti == seg_idx || other.layer != layer {
                continue;
            }
            let ohw = other.width_nm / 2;
            if other.net == *net {
                // Allow touching ONLY at orig.a or orig.b if segment shares that endpoint
                let shares_orig_a = (sa == orig.a || sb == orig.a)
                    && (other.a == orig.a || other.b == orig.a);
                let shares_orig_b = (sa == orig.b || sb == orig.b)
                    && (other.a == orig.b || other.b == orig.b);
                if shares_orig_a || shares_orig_b {
                    continue;
                }
                let req = hw + ohw + net_clr.max(w) + MEANDER_MARGIN_NM;
                if segment_to_segment_dist_sq(sa, sb, other.a, other.b)
                    < (req as i128) * (req as i128)
                {
                    return false;
                }
            } else if other.net == partner_net {
                let req_drc = hw + ohw + net_clr.max(state.net_clearance(&other.net));
                let req_gap = if pair_gap_nm > 0 {
                    hw + ohw + pair_gap_nm
                } else {
                    req_drc
                };
                let d2_new = segment_to_segment_dist_sq(sa, sb, other.a, other.b);
                if d2_new < (req_drc as i128) * (req_drc as i128) {
                    return false;
                }
                let d2_orig = segment_to_segment_dist_sq(orig.a, orig.b, other.a, other.b);
                if d2_new < d2_orig {
                    let req_toward = req_drc.max(req_gap) + MEANDER_MARGIN_NM;
                    if d2_new < (req_toward as i128) * (req_toward as i128) {
                        return false;
                    }
                }
            } else {
                let req = hw + ohw + net_clr.max(state.net_clearance(&other.net)) + MEANDER_MARGIN_NM;
                if segment_to_segment_dist_sq(sa, sb, other.a, other.b)
                    < (req as i128) * (req as i128)
                {
                    return false;
                }
            }
        }

        // All vias spanning `layer` (foreign copper + drill wall; same-net vias not at orig.a / orig.b)
        let lc = state.layer_count();
        let end_tol2 = (TOUCH_TOL_NM as i128) * (TOUCH_TOL_NM as i128);
        for v in all_vias {
            if !v.spans_layer(layer, lc) {
                continue;
            }
            let vr = v.outer_dia_nm / 2;
            let dr = v.drill_nm / 2;
            if v.net == *net {
                if dist_sq128(v.pos, orig.a) <= end_tol2 || dist_sq128(v.pos, orig.b) <= end_tol2 {
                    continue;
                }
                let req = hw + vr + net_clr + MEANDER_MARGIN_NM;
                if point_to_segment_dist_sq(v.pos, sa, sb) < (req as i128) * (req as i128) {
                    return false;
                }
            } else {
                let req_cu = hw + vr + net_clr.max(state.net_clearance(&v.net)) + MEANDER_MARGIN_NM;
                let req_dr = hw + dr + rules.min_pth_to_copper_nm + MEANDER_MARGIN_NM;
                let req = req_cu.max(req_dr);
                if point_to_segment_dist_sq(v.pos, sa, sb) < (req as i128) * (req as i128) {
                    return false;
                }
            }
        }

        // All component pads & NPTH/PTH drill capsules
        for comp in state.components.values() {
            for pad in &comp.pads {
                let pnet = state.pad_net(&comp.refdes, &pad.id).unwrap_or("");
                let is_same = !pnet.is_empty() && pnet == *net;

                if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                    let is_npth = pad.hole_type == HoleType::Npth;
                    if is_npth || !is_same {
                        let req = hw
                            + dia / 2
                            + if is_npth {
                                rules.min_npth_to_copper_nm
                            } else {
                                rules.min_pth_to_copper_nm
                            }
                            + MEANDER_MARGIN_NM;
                        if segment_to_segment_dist_sq(sa, sb, p0, p1)
                            < (req as i128) * (req as i128)
                        {
                            return false;
                        }
                    }
                }

                if !pad.occupies_layer(layer, comp.side) {
                    continue;
                }
                let rect = comp.pad_world_oriented(pad);
                if is_same {
                    if point_to_oriented_roundrect_dist(orig.a, &rect) <= hw + TOUCH_TOL_NM
                        || point_to_oriented_roundrect_dist(orig.b, &rect) <= hw + TOUCH_TOL_NM
                    {
                        continue;
                    }
                    if segment_to_oriented_roundrect_dist(sa, sb, &rect)
                        < hw + net_clr + MEANDER_MARGIN_NM
                    {
                        return false;
                    }
                } else {
                    let pclr = if pnet.is_empty() {
                        rules.min_clearance_nm
                    } else {
                        state.net_clearance(pnet)
                    };
                    let req = hw + net_clr.max(pclr) + MEANDER_MARGIN_NM;
                    if rect.bbox().expand(req).intersects(&sbb)
                        && segment_to_oriented_roundrect_dist(sa, sb, &rect) < req
                    {
                        return false;
                    }
                }
            }
        }
    }
    true
}

/// Run octilinear 45°-chamfered trombone length matching on all declared `DiffPair`s.
pub fn match_diff_pair_lengths(state: &mut BoardState) {
    let Some(outline) = state.outline.clone() else {
        return;
    };
    if state.diff_pairs.is_empty() {
        return;
    }

    let mut plane_layer_mask = 0u8;
    for p in state.plane_intents.iter() {
        plane_layer_mask |= 1u8 << p.layer.idx();
    }
    let preferred_layers: Vec<Layer> = {
        let mut v = Vec::new();
        for &l in state.active_layers() {
            if l.is_outer() && (plane_layer_mask & (1u8 << l.idx())) == 0 {
                v.push(l);
            }
        }
        for &l in state.active_layers() {
            if !l.is_outer() && (plane_layer_mask & (1u8 << l.idx())) == 0 {
                v.push(l);
            }
        }
        if v.is_empty() {
            v.push(Layer::Top);
            v.push(Layer::Bottom);
        }
        v
    };

    let diff_pairs = state.diff_pairs.as_ref().clone();
    let all_vias = state.all_vias();

    for dp in &diff_pairs {
        for _bump_round in 0..16 {
            let lp = tracera_drc::net_electrical_path_length_nm(state, &dp.net_p);
            let ln = tracera_drc::net_electrical_path_length_nm(state, &dp.net_n);
            if lp == 0 || ln == 0 {
                break;
            }
            let skew = (lp - ln).abs();
            if skew <= dp.max_skew_nm {
                break;
            }
            let (shorter_net, partner_net) = if lp < ln {
                (dp.net_p.as_str(), dp.net_n.as_str())
            } else {
                (dp.net_n.as_str(), dp.net_p.as_str())
            };
            let pair_gap_nm = dp.gap_nm.unwrap_or(0);
            let needed = skew;
            let before_comps = tracera_drc::net_connected_components(state, shorter_net).0;

            // Collect eligible straight horizontal/vertical segments on preferred (non-plane) layers
            let mut candidates: Vec<(usize, i64, usize)> = Vec::new();
            for (idx, trk) in state.tracks.iter().enumerate() {
                if trk.net != shorter_net || trk.locked {
                    continue;
                }
                let Some(layer_priority) = preferred_layers.iter().position(|&l| l == trk.layer)
                else {
                    continue;
                };
                if trk.a.x != trk.b.x && trk.a.y != trk.b.y {
                    continue;
                }
                let seg_len = isqrt128(dist_sq128(trk.a, trk.b));
                let min_span = (trk.width_nm * 6).max(1_200_000);
                if seg_len < min_span {
                    continue;
                }
                candidates.push((layer_priority, seg_len, idx));
            }
            // Preferred layer first, then longest segments first, deterministic tie-break by index
            tracera_core::compact_sort_by(&mut candidates, |a, b| {
                (a.0, Reverse(a.1), a.2).cmp(&(b.0, Reverse(b.1), b.2))
            });

            let mut committed = false;
            'cand: for (_, seg_len, seg_idx) in candidates {
                let orig = state.tracks[seg_idx].clone();
                let taps = mid_segment_t_tap_positions(state, &all_vias, seg_idx, &orig);
                let w = orig.width_nm;
                let net_clr = state.net_clearance(shorter_net).max(state.rules.min_clearance_nm);
                let tap_guard = w + net_clr + 200_000;
                let chamfer = (w.max(net_clr)).clamp(200_000, 350_000);
                let self_pitch = w + net_clr.max(2 * w) + MEANDER_MARGIN_NM;
                let flat = (self_pitch - chamfer).max(2 * w).max(300_000);

                // Target amplitude H so ΔL ≈ needed (ΔL = 2*H - 4*c*(2-sqrt(2)) ≈ 2*H - 2.343*c)
                let h_ideal = ((needed + (chamfer * 235) / 100) / 2).clamp(250_000, 3_500_000);
                let mut heights: Vec<i64> = vec![
                    h_ideal,
                    (h_ideal * 3) / 4,
                    h_ideal / 2,
                    h_ideal / 3,
                    600_000,
                    400_000,
                    280_000,
                ];
                heights.retain(|&h| h >= 250_000);
                heights.dedup();

                for h in heights {
                    let span = if h > 2 * chamfer {
                        4 * chamfer + flat
                    } else {
                        2 * h + flat
                    };
                    if span + 200_000 > seg_len {
                        continue;
                    }
                    let usable = seg_len - span - 200_000;
                    let starts = [
                        100_000 + usable / 2,
                        100_000 + usable / 4,
                        100_000 + (usable * 3) / 4,
                        100_000 + usable / 8,
                        100_000 + (usable * 7) / 8,
                    ];
                    for &s0 in &starts {
                        // Protect every mid-segment T-tap interval [tap - tap_guard, tap + tap_guard]
                        if taps
                            .iter()
                            .any(|&t| s0 < t + tap_guard && s0 + span > t - tap_guard)
                        {
                            continue;
                        }
                        for sign in [1_i64, -1_i64] {
                            let Some(pts) =
                                build_trombone_polyline(orig.a, orig.b, s0, chamfer, flat, h, sign)
                            else {
                                continue;
                            };
                            if !bump_is_drc_and_self_clear(
                                state,
                                &outline,
                                &all_vias,
                                seg_idx,
                                &orig,
                                partner_net,
                                pair_gap_nm,
                                &pts,
                            ) {
                                continue;
                            }
                            let new_segs: Vec<TrackSegment> = pts
                                .windows(2)
                                .filter(|w2| w2[0] != w2[1])
                                .map(|w2| TrackSegment {
                                    layer: orig.layer,
                                    a: w2[0],
                                    b: w2[1],
                                    width_nm: orig.width_nm,
                                    net: orig.net.clone(),
                                    origin: CopperOrigin::Auto,
                                    locked: false,
                                })
                                .collect();
                            // Tentatively commit & verify connectivity + skew reduction!
                            let backup = state.tracks.clone();
                            {
                                let tracks_mut = Arc::make_mut(&mut state.tracks);
                                tracks_mut.remove(seg_idx);
                                tracks_mut.extend(new_segs);
                            }
                            let after_comps =
                                tracera_drc::net_connected_components(state, shorter_net).0;
                            let new_lp =
                                tracera_drc::net_electrical_path_length_nm(state, &dp.net_p);
                            let new_ln =
                                tracera_drc::net_electrical_path_length_nm(state, &dp.net_n);
                            let new_skew = (new_lp - new_ln).abs();
                            if after_comps <= before_comps && new_skew < skew {
                                state.pours_dirty = true;
                                committed = true;
                                break 'cand;
                            } else {
                                state.tracks = backup;
                            }
                        }
                    }
                }
            }

            if !committed {
                break;
            }
        }
    }
}
