//! Drilled-junction pad & via teardrop generator (v2.1):
//! Materializes exact circle-to-circle external bitangent convex pentagons `[C, T1-, T2-, T2+, T1+]`
//! into `BoardState::teardrops` for vias and non-thermal PTH pads ONLY (never SMD or thermal-relieved pads).
//! DRC-gated against all foreign copper, drills, keepouts, cutouts, board edges, and accepted foreign teardrops,
//! with a `0.65x` shrunk fallback (omitted if still blocked).

use std::sync::Arc;

use tracera_core::{
    dist_sq128, isqrt128, point_in_polygon, point_to_oriented_roundrect_dist,
    point_to_segment_dist_sq, polygon_bbox, segment_to_oriented_roundrect_dist,
    segment_to_segment_dist_sq, BoardOutline, BoardState, HoleType, KeepoutShape,
    Layer, OrientedRoundRect, Pt, RectNm, Teardrop,
};

const TD_MARGIN_NM: i64 = 10_000;

struct Junction {
    pos: Pt,
    r: i64,
    net: String,
    layer_mask: u8,
}

fn point_to_poly_dist(p: Pt, poly: &[Pt; 5]) -> i64 {
    if point_in_polygon(p, poly) {
        return 0;
    }
    let mut min_d2 = i128::MAX;
    for i in 0..5 {
        let d2 = point_to_segment_dist_sq(p, poly[i], poly[(i + 1) % 5]);
        if d2 < min_d2 {
            min_d2 = d2;
            if min_d2 == 0 {
                return 0;
            }
        }
    }
    isqrt128(min_d2)
}

fn seg_to_poly_dist(a: Pt, b: Pt, poly: &[Pt; 5]) -> i64 {
    if point_in_polygon(a, poly) || point_in_polygon(b, poly) {
        return 0;
    }
    let mut min_d2 = i128::MAX;
    for i in 0..5 {
        let d2 = segment_to_segment_dist_sq(a, b, poly[i], poly[(i + 1) % 5]);
        if d2 < min_d2 {
            min_d2 = d2;
            if min_d2 == 0 {
                return 0;
            }
        }
    }
    isqrt128(min_d2)
}

fn pad_to_poly_dist(rect: &OrientedRoundRect, poly: &[Pt; 5]) -> i64 {
    if point_in_polygon(rect.center, poly) {
        return 0;
    }
    for &v in poly {
        if point_to_oriented_roundrect_dist(v, rect) == 0 {
            return 0;
        }
    }
    let mut min_d = i64::MAX;
    for i in 0..5 {
        let d = segment_to_oriented_roundrect_dist(poly[i], poly[(i + 1) % 5], rect);
        if d < min_d {
            min_d = d;
            if min_d == 0 {
                return 0;
            }
        }
    }
    min_d
}

fn poly_to_poly_dist(a: &[Pt; 5], b: &[Pt; 5]) -> i64 {
    if point_in_polygon(a[0], b) || point_in_polygon(b[0], a) {
        return 0;
    }
    let mut min_d2 = i128::MAX;
    for i in 0..5 {
        let a0 = a[i];
        let a1 = a[(i + 1) % 5];
        for j in 0..5 {
            let b0 = b[j];
            let b1 = b[(j + 1) % 5];
            let d2 = segment_to_segment_dist_sq(a0, a1, b0, b1);
            if d2 < min_d2 {
                min_d2 = d2;
                if min_d2 == 0 {
                    return 0;
                }
            }
        }
    }
    isqrt128(min_d2)
}

fn build_bitangent_pentagon(c1: Pt, p_far: Pt, r1: i64, r2: i64, d: i64) -> Option<[Pt; 5]> {
    if r1 <= r2 + 10_000 || d <= (r1 - r2) + 25_000 {
        return None;
    }
    let seg_len = isqrt128(dist_sq128(c1, p_far));
    if seg_len < d {
        return None;
    }
    let ux = (p_far.x - c1.x) as f64 / (seg_len as f64);
    let uy = (p_far.y - c1.y) as f64 / (seg_len as f64);
    let nx = -uy;
    let ny = ux;
    let cos_a = ((r1 - r2) as f64 / (d as f64)).clamp(0.0, 0.995);
    let sin_a = (1.0 - cos_a * cos_a).sqrt();

    let r1f = r1 as f64;
    let r2f = r2 as f64;
    let df = d as f64;
    let c2x = c1.x as f64 + ux * df;
    let c2y = c1.y as f64 + uy * df;

    let t1_m = Pt::new(
        (c1.x as f64 + r1f * (cos_a * ux - sin_a * nx)).round() as i64,
        (c1.y as f64 + r1f * (cos_a * uy - sin_a * ny)).round() as i64,
    );
    let t1_p = Pt::new(
        (c1.x as f64 + r1f * (cos_a * ux + sin_a * nx)).round() as i64,
        (c1.y as f64 + r1f * (cos_a * uy + sin_a * ny)).round() as i64,
    );
    let t2_m = Pt::new(
        (c2x + r2f * (cos_a * ux - sin_a * nx)).round() as i64,
        (c2y + r2f * (cos_a * uy - sin_a * ny)).round() as i64,
    );
    let t2_p = Pt::new(
        (c2x + r2f * (cos_a * ux + sin_a * nx)).round() as i64,
        (c2y + r2f * (cos_a * uy + sin_a * ny)).round() as i64,
    );
    Some([c1, t1_m, t2_m, t2_p, t1_p])
}

#[allow(clippy::too_many_arguments)]
fn teardrop_is_clear(
    state: &BoardState,
    outline: &BoardOutline,
    all_vias: &[tracera_core::Via],
    accepted: &[Teardrop],
    layer: Layer,
    net: &str,
    net_clr: i64,
    poly: &[Pt; 5],
) -> bool {
    let rules = &state.rules;
    let pbb = polygon_bbox(poly);

    // 1. Board outline & cutouts edge clearance + containment
    let edge_req = rules.min_copper_to_edge_nm + TD_MARGIN_NM;
    for &v in poly {
        if !point_in_polygon(v, &outline.outer) {
            return false;
        }
        if outline.cutouts.iter().any(|c| point_in_polygon(v, c)) {
            return false;
        }
    }
    let n_edge = outline.outer.len();
    for ei in 0..n_edge {
        if seg_to_poly_dist(outline.outer[ei], outline.outer[(ei + 1) % n_edge], poly) < edge_req {
            return false;
        }
    }
    for cut in &outline.cutouts {
        let cn = cut.len();
        if cn < 3 {
            continue;
        }
        for ci in 0..cn {
            if seg_to_poly_dist(cut[ci], cut[(ci + 1) % cn], poly) < edge_req {
                return false;
            }
        }
    }

    // 2. Foreign pads + NPTH / foreign PTH drill capsules
    for comp in state.components.values() {
        for pad in &comp.pads {
            let pnet = state.pad_net(&comp.refdes, &pad.id).unwrap_or("");
            let is_same = !pnet.is_empty() && pnet == net;

            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                let is_npth = pad.hole_type == HoleType::Npth;
                if is_npth || !is_same {
                    let req = if is_npth {
                        rules.min_npth_to_copper_nm
                    } else {
                        rules.min_pth_to_copper_nm
                    } + TD_MARGIN_NM;
                    let dr = dia / 2;
                    let dbb = RectNm::new(
                        p0.x.min(p1.x) - dr,
                        p0.y.min(p1.y) - dr,
                        p0.x.max(p1.x) + dr,
                        p0.y.max(p1.y) + dr,
                    );
                    if dbb.expand(req).intersects(&pbb)
                        && (seg_to_poly_dist(p0, p1, poly) - dr).max(0) < req
                    {
                        return false;
                    }
                }
            }
            if is_same || !pad.occupies_layer(layer, comp.side) {
                continue;
            }
            let pclr = if pnet.is_empty() {
                rules.min_clearance_nm
            } else {
                state.net_clearance(pnet)
            };
            let req = net_clr.max(pclr).max(rules.min_clearance_nm) + TD_MARGIN_NM;
            let rect = comp.pad_world_oriented(pad);
            if rect.bbox().expand(req).intersects(&pbb) && pad_to_poly_dist(&rect, poly) < req {
                return false;
            }
        }
    }

    // 3. Foreign tracks on same layer
    for trk in state.tracks.iter() {
        if trk.layer != layer || trk.net == net {
            continue;
        }
        let req = net_clr
            .max(state.net_clearance(&trk.net))
            .max(rules.min_clearance_nm)
            + TD_MARGIN_NM;
        let hw = trk.width_nm / 2;
        let tbb = RectNm::new(
            trk.a.x.min(trk.b.x) - hw,
            trk.a.y.min(trk.b.y) - hw,
            trk.a.x.max(trk.b.x) + hw,
            trk.a.y.max(trk.b.y) + hw,
        );
        if tbb.expand(req).intersects(&pbb) && (seg_to_poly_dist(trk.a, trk.b, poly) - hw).max(0) < req
        {
            return false;
        }
    }

    // 4. Foreign vias spanning `layer` (copper + drill wall)
    let lc = state.layer_count();
    for v in all_vias {
        if v.net == net || !v.spans_layer(layer, lc) {
            continue;
        }
        let req_cu = net_clr
            .max(state.net_clearance(&v.net))
            .max(rules.min_clearance_nm)
            + TD_MARGIN_NM;
        let req_dr = rules.min_pth_to_copper_nm + TD_MARGIN_NM;
        let vr = v.outer_dia_nm / 2;
        let dr = v.drill_nm / 2;
        let max_r = (vr + req_cu).max(dr + req_dr);
        let vbb = RectNm::new(v.pos.x - max_r, v.pos.y - max_r, v.pos.x + max_r, v.pos.y + max_r);
        if vbb.intersects(&pbb) {
            let d = point_to_poly_dist(v.pos, poly);
            if (d - vr).max(0) < req_cu || (d - dr).max(0) < req_dr {
                return false;
            }
        }
    }

    // 5. Copper keepouts on same layer
    for k in state.keepouts.iter() {
        if !k.block_copper
            || !k.layers.applies_to(layer)
            || !k.shape.bbox().expand(TD_MARGIN_NM).intersects(&pbb)
        {
            continue;
        }
        match k.shape {
            KeepoutShape::Circle { center, radius_nm } => {
                if (point_to_poly_dist(center, poly) - radius_nm).max(0) < TD_MARGIN_NM {
                    return false;
                }
            }
            KeepoutShape::Rect(r) => {
                let rr = OrientedRoundRect::new(r.center(), r.width(), r.height(), 0, 0);
                if pad_to_poly_dist(&rr, poly) < TD_MARGIN_NM {
                    return false;
                }
            }
        }
    }

    // 6. Previously accepted foreign teardrops on same layer
    for td in accepted {
        if td.layer != layer || td.net == net {
            continue;
        }
        let req = net_clr
            .max(state.net_clearance(&td.net))
            .max(rules.min_clearance_nm)
            + TD_MARGIN_NM;
        if polygon_bbox(&td.poly).expand(req).intersects(&pbb)
            && poly_to_poly_dist(&td.poly, poly) < req
        {
            return false;
        }
    }

    true
}

/// Materialize `state.teardrops` for drilled junctions (vias + non-thermal PTH pads ONLY)
/// when `state.teardrops_cfg.is_some()`. Clears `state.teardrops` when `None`.
pub fn materialize_teardrops(state: &mut BoardState) {
    let (Some(cfg), Some(outline)) = (state.teardrops_cfg, state.outline.clone()) else {
        if !state.teardrops.is_empty() {
            Arc::make_mut(&mut state.teardrops).clear();
            state.pours_dirty = true;
        }
        return;
    };

    let lc = state.layer_count();
    let all_layer_mask: u8 = u8::MAX >> (8 - lc.clamp(2, 8));
    let all_vias = state.all_vias();
    let mut junctions: Vec<Junction> = Vec::new();

    for v in &all_vias {
        if !v.net.is_empty() && v.outer_dia_nm > 0 {
            junctions.push(Junction {
                pos: v.pos,
                r: v.outer_dia_nm / 2,
                net: v.net.clone(),
                layer_mask: v.layer_mask(lc),
            });
        }
    }
    for comp in state.components.values() {
        for pad in &comp.pads {
            // Strictly drilled non-thermal PTH pads ONLY (never SMD, never thermal-relieved, never NPTH)
            if pad.hole_type != HoleType::Pth || pad.thermal_relief || !pad.has_copper() {
                continue;
            }
            if let Some(net) = state.pad_net(&comp.refdes, &pad.id) {
                let r = pad.size.0.min(pad.size.1) / 2;
                if r > 0 {
                    junctions.push(Junction {
                        pos: comp.pad_world_pos(pad),
                        r,
                        net: net.to_string(),
                        layer_mask: all_layer_mask,
                    });
                }
            }
        }
    }

    let tol2 = 5_000_i128 * 5_000_i128;
    let mut accepted: Vec<Teardrop> = Vec::new();

    for trk in state.tracks.iter() {
        let r_trk = trk.width_nm / 2;
        let net_clr = state.net_clearance(&trk.net);
        let trk_bit = 1u8 << trk.layer.idx();
        for j in &junctions {
            if (j.layer_mask & trk_bit) == 0 || j.net != trk.net || j.r <= r_trk + 20_000 {
                continue;
            }
            let p_far = if dist_sq128(trk.a, j.pos) <= tol2 {
                trk.b
            } else if dist_sq128(trk.b, j.pos) <= tol2 {
                trk.a
            } else {
                continue;
            };
            let seg_len = isqrt128(dist_sq128(j.pos, p_far));
            if seg_len <= j.r + 30_000 {
                continue;
            }
            let r1 = ((j.r as i128 * (cfg.width_ratio_pct.clamp(55, 100) as i128)) / 100) as i64;
            if r1 <= r_trk + 10_000 {
                continue;
            }
            let base_ext =
                (((2 * j.r) as i128 * (cfg.length_ratio_pct.clamp(20, 200) as i128)) / 100) as i64;
            let ext = base_ext.min(cfg.max_len_nm);
            let d_full = (r1 + ext).min(seg_len - 10_000);
            let d_shrunk = (r1 + (ext * 65) / 100).min(seg_len - 10_000);

            for d in [d_full, d_shrunk] {
                let Some(poly) = build_bitangent_pentagon(j.pos, p_far, r1, r_trk, d) else {
                    continue;
                };
                if teardrop_is_clear(
                    state,
                    &outline,
                    &all_vias,
                    &accepted,
                    trk.layer,
                    &trk.net,
                    net_clr,
                    &poly,
                ) {
                    accepted.push(Teardrop {
                        layer: trk.layer,
                        net: trk.net.clone(),
                        poly,
                    });
                    break;
                }
            }
        }
    }

    // Deterministic sort
    tracera_core::compact_sort_by(&mut accepted, |a, b| {
        a.layer
            .cmp(&b.layer)
            .then_with(|| a.net.cmp(&b.net))
            .then_with(|| {
                (a.poly[0].x, a.poly[0].y, a.poly[2].x, a.poly[2].y).cmp(&(
                    b.poly[0].x,
                    b.poly[0].y,
                    b.poly[2].x,
                    b.poly[2].y,
                ))
            })
    });
    if accepted != *state.teardrops {
        *Arc::make_mut(&mut state.teardrops) = accepted;
        state.pours_dirty = true;
    }
}
