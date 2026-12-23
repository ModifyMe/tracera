//! Exact 4-step pure-integer i_overlay copper pour pipeline (§5.3.4):
//! 1. P_raw = (Outline - edge_clear - 1um) \ Foreign(pour_clear + 1um) \ ThermalRings
//! 2. P_clean = dilate(erode(P_raw, r + 1um), r) ∩ P_raw  (zero slivers, zero DRC overshoot)
//! 3. Unclipped constant-width penetrating thermal spokes (pad -> P_clean, >= min_pour_w/2 penetration)
//! 4. Dead-island pruning + descending-area deterministic shape sort for %LPD/%LPC Gerber emission.

use std::sync::Arc;

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::{Overlay, ShapeType};
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use i_overlay::mesh::int::outline::offset::IntOutlineOffset;
use i_overlay::mesh::int::style::{IntLineJoin, IntOutlineStyle};
use i_overlay::mesh::math::MathMode;

use tracera_core::{
    dist_sq128, isqrt128, point_in_polygon, point_to_oriented_roundrect_dist,
    point_to_segment_dist_sq, polygon_area_2x, polygon_bbox, segment_to_oriented_roundrect_dist,
    segment_to_segment_dist_sq, BoardOutline, BoardState, CopperOrigin, CopperPour, CoreError,
    HoleType, KeepoutShape, Layer, OrientedRoundRect, PlaneIntent, PourShape, Pt, RectNm,
    StitchConfig, ThermalSpoke, TraceRecorder, TrackSegment, Via, MAX_STITCH_VIAS,
    POUR_GUARD_BAND_NM,
};

/// Scale factor: 1 i_overlay unit = 10 nm (safe i32 range = +/- 10.7 m >> +/- 1 m board limit).
const POUR_UNIT_NM: i64 = 10;

#[inline]
fn to_ip(p: Pt) -> IntPoint<i32> {
    IntPoint::new((p.x / POUR_UNIT_NM) as i32, (p.y / POUR_UNIT_NM) as i32)
}

#[inline]
fn from_ip(p: IntPoint<i32>) -> Pt {
    Pt::new((p.x as i64) * POUR_UNIT_NM, (p.y as i64) * POUR_UNIT_NM)
}

#[inline]
fn nm_to_u(nm: i64) -> i32 {
    ((nm + POUR_UNIT_NM - 1) / POUR_UNIT_NM) as i32
}

#[inline]
fn ceil_div_unit(nm: i64) -> i32 {
    (nm + POUR_UNIT_NM - 1).div_euclid(POUR_UNIT_NM) as i32
}

#[inline]
fn floor_div_unit(nm: i64) -> i32 {
    nm.div_euclid(POUR_UNIT_NM) as i32
}

/// Copper of one materialized pour as disjoint filled regions: `shapes` united with every thermal
/// spoke rectangle. KiCad treats each `(filled_polygon ...)` as its own connectivity island, so a
/// spoke emitted separately would never join its pad to the plane.
#[inline(never)]
pub fn pour_fill_regions(pour: &CopperPour) -> Vec<PourShape> {
    if pour.spokes.is_empty() {
        return pour.shapes.clone();
    }
    // NonZero winding: outers / spokes counter-clockwise (+1), holes clockwise (-1).
    let oriented = |pts: &[Pt], ccw: bool| -> IntContour<i32> {
        let mut c: IntContour<i32> = pts.iter().copied().map(to_ip).collect();
        if (polygon_area_2x(pts) > 0) != ccw {
            c.reverse();
        }
        c
    };
    let mut ov: Overlay<i32> = Overlay::new(pour.shapes.len() * 8 + pour.spokes.len() * 4);
    for sh in &pour.shapes {
        ov.add_contour(&oriented(&sh.outer, true), ShapeType::Subject);
        for h in &sh.holes {
            ov.add_contour(&oriented(h, false), ShapeType::Subject);
        }
    }
    for sp in &pour.spokes {
        let (dx, dy) = ((sp.b.x - sp.a.x) as i128, (sp.b.y - sp.a.y) as i128);
        let len = isqrt128(dx * dx + dy * dy).max(1) as i128;
        let hw = (sp.width_nm / 2) as i128;
        let (ox, oy) = ((-dy * hw / len) as i64, (dx * hw / len) as i64);
        let r = [
            Pt::new(sp.a.x + ox, sp.a.y + oy),
            Pt::new(sp.b.x + ox, sp.b.y + oy),
            Pt::new(sp.b.x - ox, sp.b.y - oy),
            Pt::new(sp.a.x - ox, sp.a.y - oy),
        ];
        ov.add_contour(&oriented(&r, true), ShapeType::Clip);
    }
    ov.overlay(OverlayRule::Union, FillRule::NonZero)
        .into_iter()
        .filter(|sh| !sh.is_empty() && sh[0].len() >= 3)
        .map(|sh| PourShape {
            outer: sh[0].iter().copied().map(from_ip).collect(),
            holes: sh[1..]
                .iter()
                .filter(|h| h.len() >= 3)
                .map(|h| h.iter().copied().map(from_ip).collect())
                .collect(),
        })
        .collect()
}

/// Circumscribed 16-gon approximating a circle of radius `r_nm` (guaranteed >= r_nm everywhere!).
fn circumscribed_circle(center: Pt, r_nm: i64) -> IntContour<i32> {
    // Circumscribed radius = r / cos(pi / 16) ~= r * 1.0195912
    let r = ((r_nm as f64) * 1.020).ceil();
    let n = 16usize;
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        let ang = (i as f64) * (2.0 * core::f64::consts::PI / (n as f64));
        let x = center.x + (r * ang.cos()).round() as i64;
        let y = center.y + (r * ang.sin()).round() as i64;
        pts.push(to_ip(Pt::new(x, y)));
    }
    pts
}

/// Circumscribed octagonal/16-gon capsule around segment (a, b) with radius `r_nm`.
fn circumscribed_capsule(a: Pt, b: Pt, r_nm: i64) -> IntContour<i32> {
    let dx = (b.x - a.x) as f64;
    let dy = (b.y - a.y) as f64;
    let len = dx.hypot(dy);
    if len < 100.0 {
        return circumscribed_circle(a, r_nm);
    }
    let ux = dx / len;
    let uy = dy / len;
    let r = ((r_nm as f64) * 1.025).ceil();
    let half_segs = 8usize;
    let base_ang = uy.atan2(ux);
    let mut pts = Vec::with_capacity(2 * (half_segs + 1));
    // Semicircle around `b` from base_ang - pi/2 to base_ang + pi/2
    for i in 0..=half_segs {
        let ang = base_ang - core::f64::consts::FRAC_PI_2
            + (i as f64) * (core::f64::consts::PI / (half_segs as f64));
        let x = b.x + (r * ang.cos()).round() as i64;
        let y = b.y + (r * ang.sin()).round() as i64;
        pts.push(to_ip(Pt::new(x, y)));
    }
    // Semicircle around `a` from base_ang + pi/2 to base_ang + 3*pi/2
    for i in 0..=half_segs {
        let ang = base_ang + core::f64::consts::FRAC_PI_2
            + (i as f64) * (core::f64::consts::PI / (half_segs as f64));
        let x = a.x + (r * ang.cos()).round() as i64;
        let y = a.y + (r * ang.sin()).round() as i64;
        pts.push(to_ip(Pt::new(x, y)));
    }
    pts
}

/// Inflated oriented rectangle.
fn inflated_oriented_rect(rect: &OrientedRoundRect, margin_nm: i64) -> IntContour<i32> {
    let hw = rect.half_w + margin_nm;
    let hh = rect.half_h + margin_nm;
    let corners = [
        rect.local_to_world(Pt::new(-hw, -hh)),
        rect.local_to_world(Pt::new(hw, -hh)),
        rect.local_to_world(Pt::new(hw, hh)),
        rect.local_to_world(Pt::new(-hw, hh)),
    ];
    corners.into_iter().map(to_ip).collect()
}

fn overlay_diff(subj: &IntShapes<i32>, clip: &[IntContour<i32>]) -> IntShapes<i32> {
    if subj.is_empty() || clip.is_empty() {
        return subj.clone();
    }
    let mut ov: Overlay<i32> = Overlay::new(subj.len() * 8 + clip.len() * 8);
    for shape in subj {
        for contour in shape {
            ov.add_contour(contour, ShapeType::Subject);
        }
    }
    for c in clip {
        if c.len() >= 3 {
            ov.add_contour(c, ShapeType::Clip);
        }
    }
    ov.overlay(OverlayRule::Difference, FillRule::NonZero)
}

fn overlay_intersect(a: &IntShapes<i32>, b: &IntShapes<i32>) -> IntShapes<i32> {
    if a.is_empty() || b.is_empty() {
        return Vec::new();
    }
    let mut ov: Overlay<i32> = Overlay::new(a.len() * 8 + b.len() * 8);
    for shape in a {
        for contour in shape {
            ov.add_contour(contour, ShapeType::Subject);
        }
    }
    for shape in b {
        for contour in shape {
            ov.add_contour(contour, ShapeType::Clip);
        }
    }
    ov.overlay(OverlayRule::Intersect, FillRule::NonZero)
}

fn offset_shapes(shapes: &IntShapes<i32>, delta_units: i32) -> IntShapes<i32> {
    if shapes.is_empty() {
        return Vec::new();
    }
    let mut style = IntOutlineStyle::new(delta_units);
    style.join = IntLineJoin::Bevel;
    style.math = MathMode::Integer;
    shapes.outline(&style).unwrap_or_default()
}

#[derive(Clone)]
enum ForeignObstacle {
    Pad(OrientedRoundRect, i64),
    Seg(Pt, Pt, i64),
    Circle(Pt, i64),
    Poly([Pt; 5], i64),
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

fn segment_clears_foreign(a: Pt, b: Pt, half_w: i64, obstacles: &[ForeignObstacle]) -> bool {
    for ob in obstacles {
        match ob {
            ForeignObstacle::Pad(rect, clear) => {
                if segment_to_oriented_roundrect_dist(a, b, rect) < half_w + clear {
                    return false;
                }
            }
            ForeignObstacle::Seg(sa, sb, rad_plus_clear) => {
                let d = isqrt128(segment_to_segment_dist_sq(a, b, *sa, *sb));
                if d < half_w + rad_plus_clear {
                    return false;
                }
            }
            ForeignObstacle::Circle(c, rad_plus_clear) => {
                let d = isqrt128(point_to_segment_dist_sq(*c, a, b));
                if d < half_w + rad_plus_clear {
                    return false;
                }
            }
            ForeignObstacle::Poly(pts, clear) => {
                if seg_to_poly_dist(a, b, pts) < half_w + clear {
                    return false;
                }
            }
        }
    }
    true
}

fn segment_clears_outline_and_cutouts(
    a: Pt,
    b: Pt,
    req_nm: i64,
    outline: &BoardOutline,
) -> bool {
    let mid = Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2);
    if !point_in_polygon(a, &outline.outer)
        || !point_in_polygon(b, &outline.outer)
        || !point_in_polygon(mid, &outline.outer)
    {
        return false;
    }
    for cut in &outline.cutouts {
        if point_in_polygon(a, cut) || point_in_polygon(b, cut) || point_in_polygon(mid, cut) {
            return false;
        }
    }
    let req2 = (req_nm as i128) * (req_nm as i128);
    let n_edge = outline.outer.len();
    for ei in 0..n_edge {
        if segment_to_segment_dist_sq(a, b, outline.outer[ei], outline.outer[(ei + 1) % n_edge])
            < req2
        {
            return false;
        }
    }
    for cut in &outline.cutouts {
        let cn = cut.len();
        if cn < 3 {
            continue;
        }
        for ci in 0..cn {
            if segment_to_segment_dist_sq(a, b, cut[ci], cut[(ci + 1) % cn]) < req2 {
                return false;
            }
        }
    }
    true
}

pub(crate) fn point_in_pour_shape(p: Pt, shape: &PourShape) -> bool {
    point_in_polygon(p, &shape.outer) && !shape.holes.iter().any(|h| point_in_polygon(p, h))
}

fn point_in_pour_with_inset(p: Pt, shape: &PourShape, inset_nm: i64) -> bool {
    if !point_in_pour_shape(p, shape) {
        return false;
    }
    let r2 = (inset_nm as i128) * (inset_nm as i128);
    let n = shape.outer.len();
    for i in 0..n {
        if point_to_segment_dist_sq(p, shape.outer[i], shape.outer[(i + 1) % n]) < r2 {
            return false;
        }
    }
    for hole in &shape.holes {
        let hn = hole.len();
        if hn < 3 {
            continue;
        }
        for i in 0..hn {
            if point_to_segment_dist_sq(p, hole[i], hole[(i + 1) % hn]) < r2 {
                return false;
            }
        }
    }
    true
}

fn point_clears_pour_shape(p: Pt, shape: &PourShape, clear_nm: i64) -> bool {
    if point_in_pour_shape(p, shape) {
        return false;
    }
    let r2 = (clear_nm as i128) * (clear_nm as i128);
    let n = shape.outer.len();
    for i in 0..n {
        if point_to_segment_dist_sq(p, shape.outer[i], shape.outer[(i + 1) % n]) < r2 {
            return false;
        }
    }
    for hole in &shape.holes {
        let hn = hole.len();
        if hn < 3 {
            continue;
        }
        for i in 0..hn {
            if point_to_segment_dist_sq(p, hole[i], hole[(i + 1) % hn]) < r2 {
                return false;
            }
        }
    }
    true
}

/// Materialize all declared `PlaneIntent`s into exact `CopperPour` polygons & thermal spokes.
/// Also refreshes `state.teardrops` if `state.teardrops_cfg.is_some()` so standalone pour calls stay consistent.
pub fn materialize_pours(state: &mut BoardState) -> Result<(), CoreError> {
    materialize_pours_traced(state, None)
}

/// Traced variant of [`materialize_pours`] that emits a `pour` event for each materialized pour.
pub fn materialize_pours_traced(
    state: &mut BoardState,
    trace: Option<&mut TraceRecorder>,
) -> Result<(), CoreError> {
    if state.teardrops_cfg.is_some() || !state.teardrops.is_empty() {
        crate::teardrops::materialize_teardrops(state);
    }

    let Some(outline) = state.outline.as_ref().cloned() else {
        state.pours_dirty = false;
        return Ok(());
    };
    if state.plane_intents.is_empty() {
        Arc::make_mut(&mut state.pours).clear();
        state.pours_dirty = false;
        return Ok(());
    }

    let intents = state.plane_intents.as_ref().clone();
    let mut out_pours = Vec::with_capacity(intents.len());
    for intent in &intents {
        let pour = build_single_pour(state, &outline, intent);
        out_pours.push(pour);
    }
    *Arc::make_mut(&mut state.pours) = out_pours;
    state.pours_dirty = false;
    if let Some(tr) = trace {
        trace_pours(tr, state);
    }
    Ok(())
}

#[inline(never)]
pub(crate) fn trace_pours(tr: &mut TraceRecorder, state: &BoardState) {
    for p in state.pours.iter() {
        tr.emit_pour(p);
    }
}

#[inline(never)]
fn trace_stitch_vias(tr: &mut TraceRecorder, state: &BoardState, net: &str) {
    let tracks: Vec<TrackSegment> = state
        .tracks
        .iter()
        .filter(|t| t.net == net)
        .cloned()
        .collect();
    let vias: Vec<Via> = state
        .vias
        .iter()
        .filter(|v| v.net == net)
        .cloned()
        .collect();
    tr.emit_commit(net, &tracks, &vias);
    for p in state.pours.iter() {
        tr.emit_pour(p);
    }
}

/// Subtract panel-added NPTH drills (`PANEL_*`, e.g., MouseBite perforations & rail tooling holes)
/// from already-tiled `CopperPour` polygons on an expanded panel without altering single-board
/// outline insets, corner radii, or V-score tile boundaries.
#[inline(never)]
pub fn subtract_panel_drills_from_pours(state: &mut BoardState) {
    if state.pours.is_empty() {
        return;
    }
    let mut panel_drills: Vec<(Pt, Pt, i64, RectNm)> = Vec::new();
    for comp in state.components.values() {
        if !comp.refdes.starts_with("PANEL_") {
            continue;
        }
        for pad in &comp.pads {
            if pad.hole_type != HoleType::Npth {
                continue;
            }
            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                let r = dia / 2;
                let bb = RectNm::new(
                    p0.x.min(p1.x) - r,
                    p0.y.min(p1.y) - r,
                    p0.x.max(p1.x) + r,
                    p0.y.max(p1.y) + r,
                );
                panel_drills.push((p0, p1, dia, bb));
            }
        }
    }
    if panel_drills.is_empty() {
        return;
    }

    let rules = state.rules.clone();
    let erode_u = nm_to_u(rules.min_pour_width_nm / 2 + POUR_GUARD_BAND_NM);
    let dilate_u = nm_to_u(rules.min_pour_width_nm / 2);

    for pour in Arc::make_mut(&mut state.pours).iter_mut() {
        if pour.shapes.is_empty() {
            continue;
        }
        let clr = rules.min_npth_to_copper_nm.max(pour.clearance_nm) + POUR_GUARD_BAND_NM;
        let mut pour_bb: Option<RectNm> = None;
        for sh in &pour.shapes {
            let bb = polygon_bbox(&sh.outer);
            pour_bb = Some(pour_bb.map_or(bb, |acc| acc.union(&bb)));
        }
        let Some(pbb) = pour_bb else {
            continue;
        };

        let mut clip_contours: Vec<IntContour<i32>> = Vec::new();
        let mut hit_drills: Vec<(Pt, Pt, i64)> = Vec::new();
        for &(p0, p1, dia, dbb) in &panel_drills {
            let rad = dia / 2 + clr;
            if dbb.expand(clr).intersects(&pbb) {
                clip_contours.push(circumscribed_capsule(p0, p1, rad));
                hit_drills.push((p0, p1, rad));
            }
        }
        if clip_contours.is_empty() {
            continue;
        }

        let mut subject: IntShapes<i32> = Vec::with_capacity(pour.shapes.len());
        for sh in &pour.shapes {
            if sh.outer.len() < 3 {
                continue;
            }
            let mut outer: IntContour<i32> = sh.outer.iter().copied().map(to_ip).collect();
            if polygon_area_2x(&sh.outer) < 0 {
                outer.reverse();
            }
            let mut rings = Vec::with_capacity(1 + sh.holes.len());
            rings.push(outer);
            for h in &sh.holes {
                if h.len() < 3 {
                    continue;
                }
                let mut hr: IntContour<i32> = h.iter().copied().map(to_ip).collect();
                if polygon_area_2x(h) > 0 {
                    hr.reverse();
                }
                rings.push(hr);
            }
            subject.push(rings);
        }

        let p_raw = overlay_diff(&subject, &clip_contours);
        let eroded = offset_shapes(&p_raw, -erode_u);
        let dilated = offset_shapes(&eroded, dilate_u);
        let p_clean = overlay_intersect(&dilated, &p_raw);

        let mut new_shapes: Vec<PourShape> = Vec::with_capacity(p_clean.len());
        for shape in p_clean {
            if shape.is_empty() || shape[0].len() < 3 {
                continue;
            }
            let outer: Vec<Pt> = shape[0].iter().copied().map(from_ip).collect();
            if polygon_area_2x(&outer).abs() < 10_000_000 {
                continue;
            }
            let holes: Vec<Vec<Pt>> = shape[1..]
                .iter()
                .filter(|h| h.len() >= 3)
                .map(|h| h.iter().copied().map(from_ip).collect())
                .collect();
            new_shapes.push(PourShape { outer, holes });
        }

        tracera_core::compact_sort_by(&mut new_shapes, |a, b| {
            let aa = polygon_area_2x(&a.outer).abs();
            let ab = polygon_area_2x(&b.outer).abs();
            let ba = polygon_bbox(&a.outer);
            let bb = polygon_bbox(&b.outer);
            ab.cmp(&aa)
                .then(ba.min_x.cmp(&bb.min_x))
                .then(ba.min_y.cmp(&bb.min_y))
                .then(a.outer.len().cmp(&b.outer.len()))
        });

        pour.spokes.retain(|sp| {
            let hw = sp.width_nm / 2;
            let clear_drills = hit_drills.iter().all(|&(p0, p1, rad)| {
                let req = rad + hw;
                tracera_core::segment_to_segment_dist_sq(sp.a, sp.b, p0, p1)
                    >= (req as i128) * (req as i128)
            });
            clear_drills && new_shapes.iter().any(|s| point_in_pour_shape(sp.b, s))
        });
        pour.shapes = new_shapes;
    }
}

fn build_single_pour(
    state: &BoardState,
    outline: &BoardOutline,
    intent: &PlaneIntent,
) -> CopperPour {
    let rules = &state.rules;
    let layer = intent.layer;
    let pour_clear = intent
        .clearance_nm
        .max(rules.min_clearance_nm)
        .max(state.net_clearance(&intent.net));
    let is_hv = state
        .nets
        .get(&intent.net)
        .and_then(|n| n.class.voltage_mv)
        .is_some_and(|mv| mv >= 60_000);
    let edge_clear = if is_hv {
        rules
            .min_copper_to_edge_nm
            .max(state.net_clearance(&intent.net))
    } else {
        rules.min_copper_to_edge_nm
    };

    // 1a. Eroded board outline (exact rounded-corner capsule subtraction on outer edges + cutouts
    //     so concave/reflex vertices of L/X board_poly outlines strictly satisfy DrcEdgeClearance).
    let r = edge_clear + POUR_GUARD_BAND_NM;
    let mut outer_c: IntContour<i32> = outline.outer.iter().copied().map(to_ip).collect();
    if polygon_area_2x(&outline.outer) < 0 {
        outer_c.reverse();
    }
    let base_shapes: IntShapes<i32> = vec![vec![outer_c]];
    let on = outline.outer.len();
    let mut edge_clips: Vec<IntContour<i32>> = Vec::with_capacity(on);
    for i in 0..on {
        edge_clips.push(circumscribed_capsule(
            outline.outer[i],
            outline.outer[(i + 1) % on],
            r,
        ));
    }
    for c in &outline.cutouts {
        let cn = c.len();
        if cn >= 3 {
            let mut ring: IntContour<i32> = c.iter().copied().map(to_ip).collect();
            if polygon_area_2x(c) < 0 {
                ring.reverse();
            }
            edge_clips.push(ring);
            for i in 0..cn {
                edge_clips.push(circumscribed_capsule(c[i], c[(i + 1) % cn], r));
            }
        }
    }
    let mut subject = overlay_diff(&base_shapes, &edge_clips);

    // 1a-bis. Clip pour subject to non-rectangular zone polygon or regional split-pour bounds
    if intent.polygon.len() >= 3 {
        let mut poly_c: IntContour<i32> = intent.polygon.iter().copied().map(to_ip).collect();
        if polygon_area_2x(&intent.polygon) < 0 {
            poly_c.reverse();
        }
        subject = overlay_intersect(&subject, &vec![vec![poly_c]]);
    } else if let Some(b) = intent.bounds {
        let x0 = ceil_div_unit(b.min_x);
        let y0 = ceil_div_unit(b.min_y);
        let x1 = floor_div_unit(b.max_x);
        let y1 = floor_div_unit(b.max_y);
        if x0 < x1 && y0 < y1 {
            let rect_c: IntContour<i32> = vec![
                IntPoint::new(x0, y0),
                IntPoint::new(x1, y0),
                IntPoint::new(x1, y1),
                IntPoint::new(x0, y1),
            ];
            subject = overlay_intersect(&subject, &vec![vec![rect_c]]);
        } else {
            subject.clear();
        }
    }

    // 1b. Collect foreign obstacle subtraction polygons & exact foreign obstacle list (for spoke checks)
    let mut clip_contours: Vec<IntContour<i32>> = Vec::new();
    let mut foreign_obs: Vec<ForeignObstacle> = Vec::new();
    let mut same_net_thermal_pads: Vec<(OrientedRoundRect, Pt)> = Vec::new();
    let mut same_net_solid_pts: Vec<Pt> = Vec::new();

    for comp in state.components.values() {
        for pad in &comp.pads {
            let pos = comp.pad_world_pos(pad);
            let pad_net = state.pad_net(&comp.refdes, &pad.id).unwrap_or("");
            let is_same = !pad_net.is_empty() && pad_net == intent.net;

            // NPTH holes/slots (capsule from shared pad_slot_capsule)
            if pad.hole_type == HoleType::Npth {
                if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                    let clr = rules.min_npth_to_copper_nm.max(pour_clear) + POUR_GUARD_BAND_NM;
                    let r = dia / 2 + clr;
                    clip_contours.push(circumscribed_capsule(p0, p1, r));
                    foreign_obs.push(ForeignObstacle::Seg(p0, p1, r));
                }
                continue;
            }

            // Foreign PTH drill wall clearance (min_pth_to_copper_nm from drill capsule)
            if !is_same && pad.hole_type == HoleType::Pth {
                if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                    let clr_dr = rules.min_pth_to_copper_nm.max(pour_clear) + POUR_GUARD_BAND_NM;
                    let r_dr = dia / 2 + clr_dr;
                    clip_contours.push(circumscribed_capsule(p0, p1, r_dr));
                    foreign_obs.push(ForeignObstacle::Seg(p0, p1, r_dr));
                }
            }

            if !pad.occupies_layer(layer, comp.side) {
                continue;
            }
            let rect = comp.pad_world_oriented(pad);
            if is_same {
                if intent.thermal && pad.thermal_relief {
                    // Punch thermal gap ring BEFORE morphological opening!
                    clip_contours.push(inflated_oriented_rect(&rect, pour_clear + POUR_GUARD_BAND_NM));
                    same_net_thermal_pads.push((rect, pos));
                } else {
                    same_net_solid_pts.push(pos);
                }
            } else {
                let mask_clr = if layer.is_outer() {
                    pad.mask_expansion_nm
                        .filter(|&m| m > rules.mask_expansion_nm)
                        .map(|m| m + rules.min_mask_bridge_nm + 50_000)
                        .unwrap_or(0)
                } else {
                    0
                };
                let clr = pour_clear
                    .max(state.net_clearance(pad_net))
                    .max(mask_clr)
                    + POUR_GUARD_BAND_NM;
                clip_contours.push(inflated_oriented_rect(&rect, clr));
                foreign_obs.push(ForeignObstacle::Pad(rect, clr));
            }
        }
    }

    // Tracks on this layer
    for trk in state.tracks.iter().filter(|t| t.layer == layer) {
        if trk.net == intent.net {
            same_net_solid_pts.push(trk.a);
            same_net_solid_pts.push(trk.b);
        } else {
            let clr = pour_clear.max(state.net_clearance(&trk.net)) + POUR_GUARD_BAND_NM;
            let rad = trk.width_nm / 2 + clr;
            clip_contours.push(circumscribed_capsule(trk.a, trk.b, rad));
            foreign_obs.push(ForeignObstacle::Seg(trk.a, trk.b, rad));
        }
    }

    // Vias spanning this layer (ALL spanned vias are solid-connected to same-net pours, NEVER thermal-relieved!)
    let lc = state.layer_count();
    for v in state.all_vias() {
        if !v.spans_layer(layer, lc) {
            continue;
        }
        if v.net == intent.net {
            same_net_solid_pts.push(v.pos);
        } else {
            let clr_cu = pour_clear.max(state.net_clearance(&v.net)) + POUR_GUARD_BAND_NM;
            let rad_cu = v.outer_dia_nm / 2 + clr_cu;
            let rad_dr = v.drill_nm / 2 + rules.min_pth_to_copper_nm + POUR_GUARD_BAND_NM;
            let rad = rad_cu.max(rad_dr);
            clip_contours.push(circumscribed_circle(v.pos, rad));
            foreign_obs.push(ForeignObstacle::Circle(v.pos, rad));
        }
    }

    // Foreign teardrops on this layer (exact polygon + 5 edge capsules so no bevel corner clipping)
    for td in state.teardrops.iter().filter(|t| t.layer == layer) {
        if td.net == intent.net {
            same_net_solid_pts.push(td.poly[0]);
        } else {
            let clr = pour_clear.max(state.net_clearance(&td.net)) + POUR_GUARD_BAND_NM;
            clip_contours.push(td.poly.iter().copied().map(to_ip).collect());
            for i in 0..5 {
                clip_contours.push(circumscribed_capsule(td.poly[i], td.poly[(i + 1) % 5], clr));
            }
            foreign_obs.push(ForeignObstacle::Poly(td.poly, clr));
        }
    }

    // Pour keepouts (e.g., NPTH mounting screw heads, antenna / HV pour-only keepouts)
    for k in state.keepouts.iter() {
        if !k.block_pour || !k.layers.applies_to(layer) {
            continue;
        }
        match k.shape {
            KeepoutShape::Circle { center, radius_nm } => {
                let r = radius_nm + POUR_GUARD_BAND_NM;
                clip_contours.push(circumscribed_circle(center, r));
                foreign_obs.push(ForeignObstacle::Circle(center, r));
            }
            KeepoutShape::Rect(r) => {
                let rr = OrientedRoundRect::new(r.center(), r.width(), r.height(), 0, 0);
                clip_contours.push(inflated_oriented_rect(&rr, POUR_GUARD_BAND_NM));
                foreign_obs.push(ForeignObstacle::Pad(rr, POUR_GUARD_BAND_NM));
            }
        }
    }

    // Step 1: P_raw = subject \ clip_contours
    let p_raw = overlay_diff(&subject, &clip_contours);

    // Step 2: Morphological opening P_clean = dilate(erode(P_raw, r+1um), r) ∩ P_raw
    let erode_u = nm_to_u(rules.min_pour_width_nm / 2 + POUR_GUARD_BAND_NM);
    let dilate_u = nm_to_u(rules.min_pour_width_nm / 2);
    let eroded = offset_shapes(&p_raw, -erode_u);
    let dilated = offset_shapes(&eroded, dilate_u);
    let p_clean = overlay_intersect(&dilated, &p_raw);

    // Convert to PourShape list
    let mut all_shapes: Vec<PourShape> = Vec::with_capacity(p_clean.len());
    for shape in p_clean {
        if shape.is_empty() || shape[0].len() < 3 {
            continue;
        }
        let outer: Vec<Pt> = shape[0].iter().copied().map(from_ip).collect();
        if polygon_area_2x(&outer).abs() < 10_000_000 {
            continue;
        }
        let holes: Vec<Vec<Pt>> = shape[1..]
            .iter()
            .filter(|h| h.len() >= 3)
            .map(|h| h.iter().copied().map(from_ip).collect())
            .collect();
        all_shapes.push(PourShape { outer, holes });
    }

    // Step 3: Unclipped constant-width penetrating thermal spokes along pad-local axes
    let spoke_w = intent.spoke_width_nm.max(rules.min_pour_width_nm);
    let pen = rules.min_pour_width_nm / 2 + 50_000;
    let mut spokes: Vec<ThermalSpoke> = Vec::new();
    let mut spoke_endpoints: Vec<Pt> = Vec::new();

    for (rect, center) in &same_net_thermal_pads {
        let mut accepted_for_pad = 0usize;
        // 4 pad-local orthogonal axes first, then 4 pad-local diagonal (45 deg) axes as fallback
        let diag_ext = isqrt128(
            (rect.half_w as i128) * (rect.half_w as i128)
                + (rect.half_h as i128) * (rect.half_h as i128),
        );
        let diag_len = diag_ext + pour_clear + pen;
        let diag_comp = (diag_len * 7071) / 10_000;

        let local_tips: [Pt; 8] = [
            Pt::new(rect.half_w + pour_clear + pen, 0),
            Pt::new(0, rect.half_h + pour_clear + pen),
            Pt::new(-(rect.half_w + pour_clear + pen), 0),
            Pt::new(0, -(rect.half_h + pour_clear + pen)),
            Pt::new(diag_comp, diag_comp),
            Pt::new(-diag_comp, diag_comp),
            Pt::new(-diag_comp, -diag_comp),
            Pt::new(diag_comp, -diag_comp),
        ];

        for (idx, &local_tip) in local_tips.iter().enumerate() {
            if idx == 4 && accepted_for_pad >= 2 {
                break; // Orthogonal spokes already suffice
            }
            if accepted_for_pad >= 4 {
                break;
            }
            let tip = rect.local_to_world(local_tip);

            // Full spoke center -> tip must stay clear of outer outline & all cutouts
            if !segment_clears_outline_and_cutouts(*center, tip, edge_clear + spoke_w / 2, outline)
            {
                continue;
            }
            // Keep thermal spoke strictly inside regional split-pour polygon or bounds (including half-width)
            if intent.polygon.len() >= 3 {
                let hw = spoke_w / 2;
                let mid = Pt::new((center.x + tip.x) / 2, (center.y + tip.y) / 2);
                let pn = intent.polygon.len();
                let hw2 = (hw as i128) * (hw as i128);
                if !point_in_polygon(*center, &intent.polygon)
                    || !point_in_polygon(tip, &intent.polygon)
                    || !point_in_polygon(mid, &intent.polygon)
                    || (0..pn).any(|i| {
                        segment_to_segment_dist_sq(
                            *center,
                            tip,
                            intent.polygon[i],
                            intent.polygon[(i + 1) % pn],
                        ) < hw2
                    })
                {
                    continue;
                }
            } else if let Some(b) = intent.bounds {
                let hw = spoke_w / 2;
                let inset = tracera_core::RectNm::new(
                    b.min_x + hw,
                    b.min_y + hw,
                    b.max_x - hw,
                    b.max_y - hw,
                );
                if inset.min_x >= inset.max_x
                    || inset.min_y >= inset.max_y
                    || !inset.contains_pt(*center)
                    || !inset.contains_pt(tip)
                {
                    continue;
                }
            }
            // Tip must strictly penetrate P_clean!
            if !all_shapes.iter().any(|s| point_in_pour_shape(tip, s)) {
                continue;
            }
            // Full segment center -> tip must clear all foreign obstacles (including foreign teardrops & drills!)
            if !segment_clears_foreign(*center, tip, spoke_w / 2, &foreign_obs) {
                continue;
            }
            spokes.push(ThermalSpoke {
                layer,
                a: *center,
                b: tip,
                width_nm: spoke_w,
                net: intent.net.clone(),
            });
            spoke_endpoints.push(tip);
            accepted_for_pad += 1;
        }
    }

    // Step 4: Prune dead islands (keep shapes touching >= 1 same-net pad, via, track, or accepted spoke)
    let mut kept_shapes: Vec<PourShape> = all_shapes
        .into_iter()
        .filter(|shape| {
            same_net_solid_pts.iter().any(|&p| point_in_pour_shape(p, shape))
                || spoke_endpoints.iter().any(|&p| point_in_pour_shape(p, shape))
        })
        .collect();

    // Deterministic descending-area sort for %LPD/%LPC Gerber emission (§6)
    tracera_core::compact_sort_by(&mut kept_shapes, |a, b| {
        let aa = polygon_area_2x(&a.outer).abs();
        let ab = polygon_area_2x(&b.outer).abs();
        let ba = polygon_bbox(&a.outer);
        let bb = polygon_bbox(&b.outer);
        ab.cmp(&aa)
            .then(ba.min_x.cmp(&bb.min_x))
            .then(ba.min_y.cmp(&bb.min_y))
            .then(a.outer.len().cmp(&b.outer.len()))
    });

    // Drop any spokes whose target shape got pruned
    spokes.retain(|sp| kept_shapes.iter().any(|s| point_in_pour_shape(sp.b, s)));

    CopperPour {
        net: intent.net.clone(),
        layer,
        clearance_nm: pour_clear,
        shapes: kept_shapes,
        spokes,
    }
}

/// Collect non-empty `net` pour shapes per active layer.
fn net_layer_pours(state: &BoardState, net: &str) -> Vec<(Layer, Vec<PourShape>)> {
    let mut layer_pours: Vec<(Layer, Vec<PourShape>)> = Vec::new();
    for &layer in state.active_layers() {
        let shapes: Vec<PourShape> = state
            .pours
            .iter()
            .filter(|p| p.net == net && p.layer == layer && !p.shapes.is_empty())
            .flat_map(|p| p.shapes.iter().cloned())
            .collect();
        if !shapes.is_empty() {
            layer_pours.push((layer, shapes));
        }
    }
    layer_pours
}

/// Exact DRC gate for a candidate through-via of `net` at `pt`: outline/cutout edge clearance,
/// inside `net` pours on `>= 2` layers (full `od/2` inset), keepouts, existing vias (copper +
/// drill-to-drill), `added` self-clearance, pads + PTH/NPTH drill capsules, tracks, foreign
/// teardrops, foreign spokes, and manual foreign pours.
#[inline(never)]
fn via_site_clear(
    state: &BoardState,
    net: &str,
    pt: Pt,
    existing_vias: &[Via],
    added: &[Via],
    layer_pours: &[(Layer, Vec<PourShape>)],
    min_pour_layers: usize,
) -> bool {
    let Some(outline) = state.outline.as_ref() else {
        return false;
    };
    let rules = &state.rules;
    let (drill, od) = state.net_via_spec(net);
    let net_clr = state.net_clearance(net).max(rules.min_clearance_nm);
    let base_clr = net_clr.max(rules.min_pth_to_copper_nm) + 100_000;
    let is_hv = state
        .nets
        .get(net)
        .and_then(|n| n.class.voltage_mv)
        .is_some_and(|mv| mv >= 60_000);
    let base_edge = if is_hv {
        rules.min_copper_to_edge_nm.max(state.net_clearance(net))
    } else {
        rules.min_copper_to_edge_nm
    };
    let edge_req = base_edge + od / 2 + 50_000;
    let edge_req2 = (edge_req as i128) * (edge_req as i128);
    let n_edge = outline.outer.len();
    let self_via_req = (od + net_clr).max(drill + rules.min_drill_to_drill_same_nm) + 50_000;
    let self_via_req2 = (self_via_req as i128) * (self_via_req as i128);

    // Board outline + cutout containment and edge clearance
    let clear_outline = point_in_polygon(pt, &outline.outer)
        && !outline.cutouts.iter().any(|c| point_in_polygon(pt, c))
        && (0..n_edge).all(|ei| {
            let ea = outline.outer[ei];
            let eb = outline.outer[(ei + 1) % n_edge];
            point_to_segment_dist_sq(pt, ea, eb) >= edge_req2
        })
        && outline.cutouts.iter().all(|cut| {
            let cn = cut.len();
            cn < 3
                || (0..cn).all(|ci| {
                    point_to_segment_dist_sq(pt, cut[ci], cut[(ci + 1) % cn]) >= edge_req2
                })
        });
    if !clear_outline {
        return false;
    }

    // Must sit inside pours on >= `min_pour_layers` layers with full od/2 inset!
    if layer_pours
        .iter()
        .filter(|(_, shapes)| {
            shapes
                .iter()
                .any(|s| point_in_pour_with_inset(pt, s, od / 2))
        })
        .count()
        < min_pour_layers
    {
        return false;
    }

    // Keepouts (both block_copper and block_vias!)
    let lc = state.layer_count();
    let clear_keepouts = state.keepouts.iter().all(|k| {
        if (!k.block_copper && !k.block_vias) || k.layers.layer_mask(lc) == 0 {
            return true;
        }
        match k.shape {
            KeepoutShape::Circle { center, radius_nm } => {
                let req = radius_nm + od / 2 + 50_000;
                dist_sq128(center, pt) >= (req as i128) * (req as i128)
            }
            KeepoutShape::Rect(r) => {
                let rr = OrientedRoundRect::new(r.center(), r.width(), r.height(), 0, 0);
                point_to_oriented_roundrect_dist(pt, &rr) >= od / 2 + 50_000
            }
        }
    });
    if !clear_keepouts {
        return false;
    }

    // Existing vias (copper + drill-to-drill + PTH drill wall)
    let clear_vias = existing_vias.iter().all(|v| {
        let same = v.net == net;
        let req_cu = if same {
            v.outer_dia_nm / 2 + od / 2 + 100_000
        } else {
            v.outer_dia_nm / 2 + od / 2 + base_clr.max(state.net_clearance(&v.net))
        };
        let req_dr = v.drill_nm / 2
            + drill / 2
            + if same {
                rules.min_drill_to_drill_same_nm
            } else {
                rules.min_drill_to_drill_diff_nm
            }
            + 50_000;
        let req = req_cu.max(req_dr);
        dist_sq128(v.pos, pt) >= (req as i128).pow(2)
    });
    // Self-clearance against already-added vias
    if !clear_vias || !added.iter().all(|v| dist_sq128(v.pos, pt) >= self_via_req2) {
        return false;
    }

    // Pads + NPTH/PTH drill capsules
    let clear_pads = state.components.values().all(|c| {
        c.pads.iter().all(|p| {
            let pnet = state.pad_net(&c.refdes, &p.id).unwrap_or("");
            let same = !pnet.is_empty() && pnet == net;
            if let Some((p0, p1, dia)) = c.pad_slot_capsule(p) {
                let is_npth = p.hole_type == HoleType::Npth;
                let wall_req = if is_npth {
                    (dia / 2 + od / 2 + rules.min_npth_to_copper_nm + 50_000)
                        .max(dia / 2 + drill / 2 + rules.min_drill_to_drill_diff_nm + 50_000)
                } else if same {
                    dia / 2 + drill / 2 + rules.min_drill_to_drill_same_nm + 50_000
                } else {
                    (dia / 2 + od / 2 + rules.min_pth_to_copper_nm + 50_000)
                        .max(dia / 2 + drill / 2 + rules.min_drill_to_drill_diff_nm + 50_000)
                };
                if point_to_segment_dist_sq(pt, p0, p1) < (wall_req as i128) * (wall_req as i128) {
                    return false;
                }
            }
            if !p.has_copper() {
                return true;
            }
            let rect = c.pad_world_oriented(p);
            let mask_clr = p
                .mask_expansion_nm
                .filter(|&m| m > rules.mask_expansion_nm)
                .map(|m| m + rules.min_mask_bridge_nm + rules.mask_expansion_nm.max(0) + 100_000)
                .unwrap_or(0);
            let pad_clr = if pnet.is_empty() {
                base_clr
            } else {
                base_clr.max(state.net_clearance(pnet))
            }
            .max(mask_clr);
            point_to_oriented_roundrect_dist(pt, &rect) >= od / 2 + pad_clr
        })
    });
    if !clear_pads {
        return false;
    }

    // Tracks & foreign teardrops & foreign spokes
    let clear_tracks = state.tracks.iter().all(|t| {
        let tclr = base_clr.max(state.net_clearance(&t.net));
        let req = t.width_nm / 2 + od / 2 + tclr;
        point_to_segment_dist_sq(pt, t.a, t.b) >= (req as i128).pow(2)
    });
    let clear_teardrops = state.teardrops.iter().all(|td| {
        if td.net == net {
            return true;
        }
        let td_clr = base_clr.max(state.net_clearance(&td.net));
        seg_to_poly_dist(pt, pt, &td.poly) >= od / 2 + td_clr
    });
    let clear_spokes = state.pours.iter().all(|p| {
        if p.net == net {
            return true;
        }
        let sp_clr = base_clr.max(state.net_clearance(&p.net));
        p.spokes.iter().all(|sp| {
            let req = sp.width_nm / 2 + od / 2 + sp_clr;
            point_to_segment_dist_sq(pt, sp.a, sp.b) >= (req as i128).pow(2)
        })
    });
    // If pours are manually populated without PlaneIntents, we cannot re-punch anti-pads
    // via materialize_pours(), so protect foreign pours directly.
    let clear_manual_foreign_pours = !state.plane_intents.is_empty()
        || state.pours.iter().all(|p| {
            if p.net == net {
                return true;
            }
            let p_clr = base_clr
                .max(p.clearance_nm)
                .max(state.net_clearance(&p.net));
            let req = od / 2 + p_clr;
            p.shapes.iter().all(|s| point_clears_pour_shape(pt, s, req))
        });
    clear_tracks && clear_teardrops && clear_spokes && clear_manual_foreign_pours
}

/// Insert a deterministic grid of stitching vias connecting pours of `cfg.net` across any `>= 2` poured layers.
pub fn stitch_vias(state: &mut BoardState, cfg: StitchConfig) -> Result<usize, CoreError> {
    stitch_vias_traced(state, cfg, None)
}

/// Traced variant of [`stitch_vias`] that emits updated `commit` and `pour` events when vias are added.
pub fn stitch_vias_traced(
    state: &mut BoardState,
    cfg: StitchConfig,
    trace: Option<&mut TraceRecorder>,
) -> Result<usize, CoreError> {
    if cfg.pitch_nm <= 0 {
        return Err(CoreError::fmt(format_args!(
            "stitch_vias(\"{}\") requires positive pitch_nm (got {})",
            cfg.net, cfg.pitch_nm
        )));
    }
    let layer_pours = net_layer_pours(state, &cfg.net);
    if layer_pours.len() < 2 {
        return Err(CoreError::fmt(format_args!(
            "stitch_vias(\"{}\") requires copper pours on at least 2 layers",
            cfg.net
        )));
    }
    let outline = state
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::from_str("board() required before stitch_vias"))?;
    let bb = outline.bbox();
    let (drill, od) = state.net_via_spec(&cfg.net);
    let margin = state.rules.min_copper_to_edge_nm + od / 2 + 200_000;
    let existing_vias = state.all_vias();

    let mut added: Vec<Via> = Vec::new();
    let mut y = bb.min_y + margin;
    while y <= bb.max_y - margin && added.len() < MAX_STITCH_VIAS {
        let mut x = bb.min_x + margin;
        while x <= bb.max_x - margin && added.len() < MAX_STITCH_VIAS {
            let pt = Pt::new(x, y);
            if via_site_clear(state, &cfg.net, pt, &existing_vias, &added, &layer_pours, 2) {
                added.push(Via::through(
                    pt,
                    drill,
                    od,
                    cfg.net.clone(),
                    CopperOrigin::Stitch,
                ));
            }
            x += cfg.pitch_nm;
        }
        y += cfg.pitch_nm;
    }

    let count = added.len();
    if count > 0 {
        Arc::make_mut(&mut state.vias).extend(added);
        state.pours_dirty = true;
        if !state.plane_intents.is_empty() {
            materialize_pours(state)?;
        }
        if let Some(tr) = trace {
            trace_stitch_vias(tr, state, &cfg.net);
        }
    }
    Ok(count)
}

/// Exact DRC clearance check for an opposite-layer jumper segment `(a, b)` of width `w` on `layer`
/// bridging two islands of a single-layer poured plane (e.g. 2L bottom-only GND pour).
#[inline(never)]
fn bridge_seg_clear(
    state: &BoardState,
    net: &str,
    layer: Layer,
    a: Pt,
    b: Pt,
    w: i64,
) -> bool {
    let Some(outline) = state.outline.as_ref() else {
        return false;
    };
    let rules = &state.rules;
    let hw = w / 2;
    let net_clr = state.net_clearance(net).max(rules.min_clearance_nm);
    let ec = rules.min_copper_to_edge_nm + hw + 50_000;
    let ec2 = (ec as i128) * (ec as i128);
    let mid = Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2);
    if !point_in_polygon(a, &outline.outer)
        || !point_in_polygon(b, &outline.outer)
        || !point_in_polygon(mid, &outline.outer)
        || outline
            .cutouts
            .iter()
            .any(|c| point_in_polygon(a, c) || point_in_polygon(b, c) || point_in_polygon(mid, c))
    {
        return false;
    }
    let n_edge = outline.outer.len();
    for ei in 0..n_edge {
        if segment_to_segment_dist_sq(a, b, outline.outer[ei], outline.outer[(ei + 1) % n_edge])
            < ec2
        {
            return false;
        }
    }
    for cut in &outline.cutouts {
        let cn = cut.len();
        if cn >= 3 {
            for ci in 0..cn {
                if segment_to_segment_dist_sq(a, b, cut[ci], cut[(ci + 1) % cn]) < ec2 {
                    return false;
                }
            }
        }
    }
    let lc = state.layer_count();
    let lbit = 1u8 << layer.idx();
    for k in state.keepouts.iter() {
        if !k.block_copper || (k.layers.layer_mask(lc) & lbit) == 0 {
            continue;
        }
        match k.shape {
            KeepoutShape::Circle { center, radius_nm } => {
                let req = radius_nm + hw + 50_000;
                if point_to_segment_dist_sq(center, a, b) < (req as i128) * (req as i128) {
                    return false;
                }
            }
            KeepoutShape::Rect(r) => {
                let rr = OrientedRoundRect::new(r.center(), r.width(), r.height(), 0, 0);
                if segment_to_oriented_roundrect_dist(a, b, &rr) < hw + 50_000 {
                    return false;
                }
            }
        }
    }
    for c in state.components.values() {
        for p in c.pads.iter() {
            let pnet = state.pad_net(&c.refdes, &p.id).unwrap_or("");
            let same = !pnet.is_empty() && pnet == net;
            if let Some((p0, p1, dia)) = c.pad_slot_capsule(p) {
                let is_npth = p.hole_type == HoleType::Npth;
                if is_npth || !same {
                    let req = dia / 2
                        + hw
                        + if is_npth {
                            rules.min_npth_to_copper_nm
                        } else {
                            rules.min_pth_to_copper_nm.max(net_clr)
                        }
                        + 50_000;
                    if segment_to_segment_dist_sq(a, b, p0, p1) < (req as i128) * (req as i128) {
                        return false;
                    }
                }
            }
            if !p.has_copper() || same || !p.occupies_layer(layer, c.side) {
                continue;
            }
            let rect = c.pad_world_oriented(p);
            let mask_clr = if layer.is_outer() {
                p.mask_expansion_nm
                    .filter(|&m| m > rules.mask_expansion_nm)
                    .map(|m| m + rules.min_mask_bridge_nm + rules.mask_expansion_nm.max(0) + 100_000)
                    .unwrap_or(0)
            } else {
                0
            };
            let pclr = if pnet.is_empty() {
                net_clr
            } else {
                net_clr.max(state.net_clearance(pnet))
            }
            .max(mask_clr);
            if segment_to_oriented_roundrect_dist(a, b, &rect) < hw + pclr + 50_000 {
                return false;
            }
        }
    }
    for t in state.tracks.iter() {
        if t.layer != layer || t.net == net {
            continue;
        }
        let req = hw + t.width_nm / 2 + net_clr.max(state.net_clearance(&t.net)) + 50_000;
        if segment_to_segment_dist_sq(a, b, t.a, t.b) < (req as i128) * (req as i128) {
            return false;
        }
    }
    for v in state.all_vias() {
        if v.net == net || !v.spans_layer(layer, lc) {
            continue;
        }
        let req = hw
            + (v.outer_dia_nm / 2 + net_clr.max(state.net_clearance(&v.net)))
                .max(v.drill_nm / 2 + rules.min_pth_to_copper_nm)
            + 50_000;
        if point_to_segment_dist_sq(v.pos, a, b) < (req as i128) * (req as i128) {
            return false;
        }
    }
    for td in state.teardrops.iter() {
        if td.layer != layer || td.net == net {
            continue;
        }
        let req = hw + net_clr.max(state.net_clearance(&td.net)) + 50_000;
        if seg_to_poly_dist(a, b, &td.poly) < req {
            return false;
        }
    }
    for p in state.pours.iter() {
        if p.layer != layer || p.net == net {
            continue;
        }
        let pclr = net_clr.max(p.clearance_nm).max(state.net_clearance(&p.net));
        for sp in &p.spokes {
            let req = hw + sp.width_nm / 2 + pclr + 50_000;
            if segment_to_segment_dist_sq(a, b, sp.a, sp.b) < (req as i128) * (req as i128) {
                return false;
            }
        }
        if state.plane_intents.is_empty() {
            let req = hw + pclr + 50_000;
            if p.shapes.iter().any(|s| {
                !point_clears_pour_shape(a, s, req)
                    || !point_clears_pour_shape(b, s, req)
                    || !point_clears_pour_shape(mid, s, req)
            }) {
                return false;
            }
        }
    }
    true
}

/// Split-plane pocket heal (after pours materialize): while a poured net of `nets` is still
/// split into islands, stitch isolated islands:
/// - `>= 2` poured layers: drop ONE DRC-clear through via inside `net`'s pours on `>= 2` layers.
/// - `1` poured layer (e.g. 2L bottom-only GND): drop 0..=2 DRC-clear through vias on opposite
///   islands and bridge them with a short DRC-clear jumper track on the opposite outer layer.
///
/// Kept only if that net's island count drops AND no other poured net gets more split.
#[inline(never)]
pub(crate) fn heal_plane_pockets(state: &mut BoardState, nets: &[String]) -> Result<usize, CoreError> {
    let mut all: Vec<String> = state.plane_intents.iter().map(|p| p.net.clone()).collect();
    tracera_core::compact_sort(&mut all);
    all.dedup();
    let splits = |st: &BoardState| -> Vec<usize> {
        all.iter().map(|n| tracera_drc::net_connected_components(st, n).0).collect()
    };
    let step = 125_000i64;
    let mut added = 0;
    let mut before: Option<Vec<usize>> = None;
    for (ni, net) in all.iter().enumerate() {
        if !nets.contains(net) {
            continue;
        }
        let mut tried: Vec<Vec<(usize, usize)>> = Vec::new();
        // Every kept stitch/bridge lowers this net's island count, so this terminates.
        loop {
            let (n0, wires) = tracera_drc::net_connected_components(state, net);
            let layer_pours = net_layer_pours(state, net);
            if n0 <= 1 || layer_pours.is_empty() {
                break;
            }
            let base = before.get_or_insert_with(|| splits(state)).clone();
            let existing = state.all_vias();
            let (drill, od) = state.net_via_spec(net);
            let mut healed = false;
            if layer_pours.len() >= 2 {
                'site: for c in wires.iter().flat_map(|w| [w.a, w.b]) {
                    for r in 0..=24i64 {
                        for dy in -r..=r {
                            for dx in -r..=r {
                                if dx.abs().max(dy.abs()) != r {
                                    continue;
                                }
                                let pt = Pt::new(c.x + dx * step, c.y + dy * step);
                                if !via_site_clear(state, net, pt, &existing, &[], &layer_pours, 2)
                                {
                                    continue;
                                }
                                let pair: Vec<(usize, usize)> = layer_pours
                                    .iter()
                                    .enumerate()
                                    .filter_map(|(li, (_, sh))| {
                                        sh.iter()
                                            .position(|s| point_in_pour_shape(pt, s))
                                            .map(|si| (li, si))
                                    })
                                    .collect();
                                if tried.contains(&pair) {
                                    continue;
                                }
                                tried.push(pair);
                                Arc::make_mut(&mut state.vias).push(Via::through(
                                    pt,
                                    drill,
                                    od,
                                    net.clone(),
                                    CopperOrigin::Auto,
                                ));
                                state.pours_dirty = true;
                                materialize_pours(state)?;
                                let after = splits(state);
                                if after[ni] < base[ni]
                                    && after.iter().zip(&base).all(|(a, b)| a <= b)
                                {
                                    before = Some(after);
                                    added += 1;
                                    healed = true;
                                    break 'site;
                                }
                                Arc::make_mut(&mut state.vias).pop();
                                state.pours_dirty = true;
                                materialize_pours(state)?;
                            }
                        }
                    }
                }
            } else {
                // Single-layer pour (e.g., 2L bottom-only GND): bridge two islands on the opposite
                // outer layer using 0..=2 vias + 1..=2 DRC-clear jumper track segments.
                let pour_layer = layer_pours[0].0;
                let shapes = &layer_pours[0].1;
                let bridge_layer = if pour_layer == Layer::Bottom {
                    Layer::Top
                } else {
                    Layer::Bottom
                };
                let bridge_w = state.net_trace_width(net).max(state.rules.min_trace_nm);
                let net_clr = state
                    .net_clearance(net)
                    .max(state.rules.min_clearance_nm);
                let self_via_req = (od + net_clr)
                    .max(drill + state.rules.min_drill_to_drill_same_nm)
                    + 50_000;
                let self_via_req2 = (self_via_req as i128) * (self_via_req as i128);
                let lc = state.layer_count();
                let current_ma = state
                    .nets
                    .get(net)
                    .and_then(|n| n.class.current_ma)
                    .unwrap_or(0);
                let need_vias: usize = if current_ma >= 1_000 {
                    let r = tracera_core::via_rating_ma(drill);
                    ((current_ma + r - 1) / r).clamp(2, 8) as usize
                } else {
                    1
                };
                let bstep = 250_000i64;
                let find_anchors = |st: &BoardState, c: Pt| -> Vec<(Pt, bool, usize)> {
                    let mut out: Vec<(Pt, bool, usize)> = Vec::new();
                    let count_si = |v: &[(Pt, bool, usize)], si: usize| {
                        v.iter().filter(|x| x.2 == si).count()
                    };
                    // Prefer reusing an existing same-net via within 3 mm inside a pour shape
                    // that spans BOTH `pour_layer` and `bridge_layer`.
                    let mut near_v: Vec<(i128, Pt, usize)> = existing
                        .iter()
                        .filter(|v| {
                            v.net == *net
                                && v.spans_layer(pour_layer, lc)
                                && v.spans_layer(bridge_layer, lc)
                        })
                        .filter_map(|v| {
                            let d2 = dist_sq128(v.pos, c);
                            if d2 > (3_000_000_i128).pow(2) {
                                return None;
                            }
                            let si = shapes.iter().position(|s| point_in_pour_shape(v.pos, s))?;
                            Some((d2, v.pos, si))
                        })
                        .collect();
                    tracera_core::compact_sort_by(&mut near_v, |a, b| a.0.cmp(&b.0));
                    for (_, vp, si) in near_v {
                        if count_si(&out, si) < 2 {
                            out.push((vp, false, si));
                        }
                    }
                    for r in 0..=24i64 {
                        for dy in -r..=r {
                            for dx in -r..=r {
                                if dx.abs().max(dy.abs()) != r {
                                    continue;
                                }
                                let pt = Pt::new(c.x + dx * bstep, c.y + dy * bstep);
                                if !via_site_clear(st, net, pt, &existing, &[], &layer_pours, 1) {
                                    continue;
                                }
                                let Some(si) = shapes
                                    .iter()
                                    .position(|s| point_in_pour_with_inset(pt, s, od / 2))
                                else {
                                    continue;
                                };
                                if count_si(&out, si) >= 2 {
                                    continue;
                                }
                                out.push((pt, true, si));
                                if out.len() >= 8 {
                                    return out;
                                }
                            }
                        }
                        if out.len() >= 2 && r >= 12 {
                            break;
                        }
                    }
                    out
                };
                'bridge: for w in &wires {
                    let ca = find_anchors(state, w.a);
                    let cb = find_anchors(state, w.b);
                    for &(pa, va, sa) in &ca {
                        for &(pb, vb, sb) in &cb {
                            if pa == pb || sa == sb {
                                continue;
                            }
                            if va && vb && dist_sq128(pa, pb) < self_via_req2 {
                                continue;
                            }
                            let pair = if sa < sb {
                                vec![(0, sa), (0, sb)]
                            } else {
                                vec![(0, sb), (0, sa)]
                            };
                            if tried.contains(&pair) {
                                continue;
                            }
                            // Candidate bridge paths: straight (if octilinear), 45-deg miters, L-bends, and U-detours.
                            let dx = pb.x - pa.x;
                            let dy = pb.y - pa.y;
                            let m = dx.abs().min(dy.abs());
                            let (sx, sy) = (dx.signum(), dy.signum());
                            let (ox, oy) = if dx.abs() >= dy.abs() {
                                (0, 3_000_000)
                            } else {
                                (3_000_000, 0)
                            };
                            let cands: [Vec<Pt>; 7] = [
                                vec![pa, pb],
                                vec![pa, Pt::new(pb.x - sx * m, pb.y - sy * m), pb],
                                vec![pa, Pt::new(pa.x + sx * m, pa.y + sy * m), pb],
                                vec![pa, Pt::new(pb.x, pa.y), pb],
                                vec![pa, Pt::new(pa.x, pb.y), pb],
                                vec![
                                    pa,
                                    Pt::new(pa.x + ox, pa.y + oy),
                                    Pt::new(pb.x + ox, pb.y + oy),
                                    pb,
                                ],
                                vec![
                                    pa,
                                    Pt::new(pa.x - ox, pa.y - oy),
                                    Pt::new(pb.x - ox, pb.y - oy),
                                    pb,
                                ],
                            ];
                            for (ci, pts) in cands.iter().enumerate() {
                                if ci == 0 && dx != 0 && dy != 0 && dx.abs() != dy.abs() {
                                    continue;
                                }
                                let ok = pts.windows(2).all(|seg| {
                                    seg[0] == seg[1]
                                        || bridge_seg_clear(
                                            state,
                                            net,
                                            bridge_layer,
                                            seg[0],
                                            seg[1],
                                            bridge_w,
                                        )
                                });
                                if !ok {
                                    continue;
                                }
                                tried.push(pair.clone());
                                let v0 = state.vias.len();
                                let t0 = state.tracks.len();
                                let mut new_vias: Vec<Via> = Vec::new();
                                let mut new_tracks: Vec<TrackSegment> = Vec::new();
                                if va {
                                    new_vias.push(Via::through(
                                        pa,
                                        drill,
                                        od,
                                        net.clone(),
                                        CopperOrigin::Auto,
                                    ));
                                }
                                if vb {
                                    new_vias.push(Via::through(
                                        pb,
                                        drill,
                                        od,
                                        net.clone(),
                                        CopperOrigin::Auto,
                                    ));
                                }
                                if need_vias > 1 {
                                    for &(anchor, si) in &[(pa, sa), (pb, sb)] {
                                        let mut have = existing
                                            .iter()
                                            .filter(|v| {
                                                v.net == *net
                                                    && v.spans_layer(pour_layer, lc)
                                                    && v.spans_layer(bridge_layer, lc)
                                                    && dist_sq128(v.pos, anchor)
                                                        <= (1_500_000_i128).pow(2)
                                                    && point_in_pour_shape(v.pos, &shapes[si])
                                            })
                                            .count()
                                            + new_vias
                                                .iter()
                                                .filter(|v| {
                                                    dist_sq128(v.pos, anchor)
                                                        <= (1_500_000_i128).pow(2)
                                                        && point_in_pour_shape(v.pos, &shapes[si])
                                                })
                                                .count();
                                        'ring: for k in 1..=2i64 {
                                            for q in ring8(anchor, k * self_via_req) {
                                                if have >= need_vias {
                                                    break 'ring;
                                                }
                                                if !point_in_pour_with_inset(q, &shapes[si], od / 2)
                                                    || !via_site_clear(
                                                        state,
                                                        net,
                                                        q,
                                                        &existing,
                                                        &new_vias,
                                                        &layer_pours,
                                                        1,
                                                    )
                                                    || !bridge_seg_clear(
                                                        state,
                                                        net,
                                                        bridge_layer,
                                                        anchor,
                                                        q,
                                                        bridge_w,
                                                    )
                                                {
                                                    continue;
                                                }
                                                new_vias.push(Via::through(
                                                    q,
                                                    drill,
                                                    od,
                                                    net.clone(),
                                                    CopperOrigin::Auto,
                                                ));
                                                new_tracks.push(TrackSegment {
                                                    layer: bridge_layer,
                                                    a: anchor,
                                                    b: q,
                                                    width_nm: bridge_w,
                                                    net: net.clone(),
                                                    origin: CopperOrigin::Auto,
                                                    locked: false,
                                                });
                                                have += 1;
                                            }
                                        }
                                    }
                                }
                                for seg in pts.windows(2) {
                                    if seg[0] != seg[1] {
                                        new_tracks.push(TrackSegment {
                                            layer: bridge_layer,
                                            a: seg[0],
                                            b: seg[1],
                                            width_nm: bridge_w,
                                            net: net.clone(),
                                            origin: CopperOrigin::Auto,
                                            locked: false,
                                        });
                                    }
                                }
                                let n_added = new_vias.len() + new_tracks.len();
                                Arc::make_mut(&mut state.vias).extend(new_vias);
                                Arc::make_mut(&mut state.tracks).extend(new_tracks);
                                state.pours_dirty = true;
                                materialize_pours(state)?;
                                let after = splits(state);
                                if after[ni] < base[ni]
                                    && after.iter().zip(&base).all(|(a, b)| a <= b)
                                {
                                    before = Some(after);
                                    added += n_added;
                                    healed = true;
                                    break 'bridge;
                                }
                                Arc::make_mut(&mut state.vias).truncate(v0);
                                Arc::make_mut(&mut state.tracks).truncate(t0);
                                state.pours_dirty = true;
                                materialize_pours(state)?;
                            }
                        }
                    }
                }
            }
            if !healed {
                break;
            }
            // Shape indices change after a successful re-materialize.
            tried.clear();
        }
    }
    Ok(added)
}

/// Octilinear ring of 8 points at radius `>= r` around `c` (axis first, then diagonals).
pub(crate) fn ring8(c: Pt, r: i64) -> [Pt; 8] {
    let d = (r * 7072) / 10_000;
    [
        (r, 0),
        (0, r),
        (-r, 0),
        (0, -r),
        (d, d),
        (-d, d),
        (-d, -d),
        (d, -d),
    ]
    .map(|(dx, dy)| Pt::new(c.x + dx, c.y + dy))
}

/// GND-named poured net (pours on `>= 2` layers) for a return via beside the signal via at
/// `at`: exact `GND` first, then a pour whose outline contains `at`, then the first in order.
#[inline(never)]
pub(crate) fn gnd_return_net(state: &BoardState, at: Pt) -> Option<&str> {
    let lay = |n: &str| {
        state
            .pours
            .iter()
            .filter(|p| p.net == n && !p.shapes.is_empty())
            .fold(0u8, |m, p| m | (1u8 << p.layer.idx()))
    };
    state
        .pours
        .iter()
        .filter(|p| p.net.contains("GND") && lay(&p.net).count_ones() >= 2)
        .min_by_key(|p| {
            2 * (p.net != "GND") as u8
                + !p.shapes.iter().any(|s| point_in_polygon(at, &s.outer)) as u8
        })
        .map(|p| p.net.as_str())
}

/// Place ONE DRC-clear return via (net per `gnd_return_net`) within `1.5 mm` of each signal
/// via `(pos, outer_dia)` (it must sit inside that pour on `>= 2` layers so it truly connects).
/// Skips signal vias that already have such a via within `1.5 mm`. Re-materializes pours when
/// anything was added. Returns the number added.
#[inline(never)]
pub(crate) fn add_gnd_return_vias(
    state: &mut BoardState,
    sig_vias: &[(Pt, i64)],
) -> Result<usize, CoreError> {
    const RET_R: i64 = 1_500_000;
    let existing_vias = state.all_vias();
    let mut added: Vec<Via> = Vec::new();
    for &(sp, sig_od) in sig_vias {
        let Some(gnd) = gnd_return_net(state, sp) else {
            continue;
        };
        let near = |v: &Via| v.net == gnd && dist_sq128(v.pos, sp) <= (RET_R as i128).pow(2);
        if existing_vias.iter().any(near) || added.iter().any(near) {
            continue;
        }
        let layer_pours = net_layer_pours(state, gnd);
        let (drill, od) = state.net_via_spec(gnd);
        let mut r = (sig_od + od) / 2 + state.rules.min_clearance_nm;
        'ring: while r <= RET_R {
            for pt in ring8(sp, r) {
                if via_site_clear(state, gnd, pt, &existing_vias, &added, &layer_pours, 2) {
                    added.push(Via::through(
                        pt,
                        drill,
                        od,
                        gnd.to_string(),
                        CopperOrigin::Stitch,
                    ));
                    break 'ring;
                }
            }
            r += 100_000;
        }
    }
    let count = added.len();
    if count > 0 {
        Arc::make_mut(&mut state.vias).extend(added);
        state.pours_dirty = true;
        materialize_pours(state)?;
    }
    Ok(count)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tracera_core::{BoardOutline, Component, DesignRules, HoleType, MountType, Net, NetClass, Pad, PadShape, PinType, PlaneIntent, RectNm};

    #[test]
    fn test_stitch_vias_respects_fiducial_mask_contrast_ring() {
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_6l());
        let mut out = BoardOutline::rect(20_000_000, 20_000_000, 1_600_000, 1);
        out.layer_count = 6;
        st.outline = Some(Arc::new(out));
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![tracera_core::PadRef::new("J1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Seed both inner GND planes via a THT pad at (3, 3)
        let gnd_pad = Pad {
            id: "1".into(),
            pos: Pt::new(0, 0),
            size: (1_500_000, 1_500_000),
            rot_mdeg: 0,
            shape: PadShape::Circle,
            hole_type: HoleType::Pth,
            drill_nm: 800_000,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: Vec::new(),
            pin_type: PinType::PwrIn,
            thermal_relief: true,
            fine_pitch: false,
        };
        let j1 = Component {
            refdes: "J1".into(),
            footprint_name: "Header_1x1".into(),
            value: "GND".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Tht,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(3_000_000, 3_000_000),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 2_000_000, 2_000_000),
            body: RectNm::from_center_size(Pt::new(0, 0), 2_000_000, 2_000_000),
            pads: vec![gnd_pad],
            silk: Vec::new(),
            pin_aliases: Default::default(),
            nc_pads: Default::default(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            courtyard_extra: Vec::new(),
            thermal_vias: Vec::new(),
        };
        Arc::make_mut(&mut st.components).insert("J1".into(), j1);
        // Place optical fiducial (1.0mm pad, 0.5mm mask_expansion -> 0.65mm KiCad contrast clearance)
        let fid_pos = Pt::new(10_000_000, 10_000_000);
        let fid_pad = Pad {
            id: "1".into(),
            pos: Pt::new(0, 0),
            size: (1_000_000, 1_000_000),
            rot_mdeg: 0,
            shape: PadShape::Circle,
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: Some(500_000),
            paste_apertures: Vec::new(),
            pin_type: PinType::Nc,
            thermal_relief: false,
            fine_pitch: false,
        };
        let fid = Component {
            refdes: "FID1".into(),
            footprint_name: "Fiducial_1mm".into(),
            value: "FID".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Mech,
            dnp: false,
            side: Layer::Top,
            pos: fid_pos,
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 2_500_000, 2_500_000),
            body: RectNm::from_center_size(Pt::new(0, 0), 2_000_000, 2_000_000),
            pads: vec![fid_pad],
            silk: Vec::new(),
            pin_aliases: Default::default(),
            nc_pads: ["1".to_string()].into_iter().collect(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            courtyard_extra: Vec::new(),
            thermal_vias: Vec::new(),
        };
        Arc::make_mut(&mut st.components).insert("FID1".into(), fid);

        let intents = Arc::make_mut(&mut st.plane_intents);
        intents.push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::In1,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        intents.push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::In4,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        materialize_pours(&mut st).unwrap();

        let added = stitch_vias(
            &mut st,
            StitchConfig {
                net: "GND".into(),
                pitch_nm: 2_000_000,
            },
        )
        .unwrap();
        assert!(added > 0);
        // Every stitched via must clear FID1's 1.0mm pad + 0.65mm KiCad contrast clearance + via radius
        let fid_rect = st.components["FID1"].pad_world_oriented(&st.components["FID1"].pads[0]);
        for v in st.vias.iter() {
            let d = point_to_oriented_roundrect_dist(v.pos, &fid_rect);
            assert!(
                d >= v.outer_dia_nm / 2 + 650_000,
                "stitch via at {:?} intruded into fiducial contrast ring: dist={} < {}",
                v.pos,
                d,
                v.outer_dia_nm / 2 + 650_000
            );
        }
    }

    #[test]
    fn test_gnd_return_net_prefers_exact_gnd_then_containing_pour() {
        let sq = |x0: i64, x1: i64| PourShape {
            outer: vec![
                Pt::new(x0, 0),
                Pt::new(x1, 0),
                Pt::new(x1, 10_000_000),
                Pt::new(x0, 10_000_000),
            ],
            holes: vec![],
        };
        let pour = |net: &str, layer: Layer, x0: i64, x1: i64| CopperPour {
            net: net.into(),
            layer,
            clearance_nm: 200_000,
            shapes: vec![sq(x0, x1)],
            spokes: vec![],
        };
        let mut st = BoardState::new();
        let both = |n: &str, x0, x1| [pour(n, Layer::Top, x0, x1), pour(n, Layer::Bottom, x0, x1)];
        // AGND (left) and PGND (right) both two-layer; single-layer GND_ISO is ineligible
        let mut v: Vec<CopperPour> = both("AGND", 0, 5_000_000).into();
        v.extend(both("PGND", 5_000_000, 10_000_000));
        v.push(pour("GND_ISO", Layer::Top, 0, 10_000_000));
        st.pours = Arc::new(v.clone());
        let right = Pt::new(8_000_000, 5_000_000);
        assert_eq!(gnd_return_net(&st, right), Some("PGND"));
        let left = Pt::new(1_000_000, 5_000_000);
        assert_eq!(gnd_return_net(&st, left), Some("AGND"));
        let off = Pt::new(20_000_000, 0);
        assert_eq!(gnd_return_net(&st, off), Some("AGND"));
        v.extend(both("GND", 0, 1_000_000));
        st.pours = Arc::new(v);
        assert_eq!(gnd_return_net(&st, right), Some("GND"));
    }

    #[test]
    fn test_2l_single_bottom_pour_pocket_healed_with_top_bridge() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            20_000_000, 14_000_000, 1_600_000, 1,
        )));
        let make_pth = |refdes: &str, x_mm: i64, y_mm: i64| Component {
            refdes: refdes.into(),
            footprint_name: "TP".into(),
            value: "TP".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Tht,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(x_mm * 1_000_000, y_mm * 1_000_000),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: Some(1_500_000),
            model3d: None,
            pads: vec![Pad {
                id: "1".into(),
                pos: Pt::new(0, 0),
                size: (1_400_000, 1_400_000),
                rot_mdeg: 0,
                shape: PadShape::Circle,
                hole_type: HoleType::Pth,
                drill_nm: 700_000,
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: Vec::new(),
                pin_type: PinType::Passive,
                thermal_relief: true,
                fine_pitch: false,
            }],
            pin_aliases: std::collections::BTreeMap::new(),
            nc_pads: std::collections::BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            courtyard: RectNm::new(-800_000, -800_000, 800_000, 800_000),
            courtyard_extra: Vec::new(),
            body: RectNm::new(-700_000, -700_000, 700_000, 700_000),
            thermal_vias: Vec::new(),
            silk: Vec::new(),
        };
        let comps = Arc::make_mut(&mut st.components);
        comps.insert("J1".into(), make_pth("J1", 4, 7));
        comps.insert("J2".into(), make_pth("J2", 16, 7));
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![
                    tracera_core::PadRef::new("J1", "1"),
                    tracera_core::PadRef::new("J2", "1"),
                ],
                class: NetClass::default(),
                power_source: true,
            },
        );
        // Bottom-only GND pour (standard 2L setup) sliced top-to-bottom by a foreign bottom track.
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(10_000_000, 500_000),
            b: Pt::new(10_000_000, 13_500_000),
            width_nm: 400_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: true,
        });
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        st.pours_dirty = true;
        materialize_pours(&mut st).unwrap();
        assert_eq!(
            tracera_drc::net_connected_components(&st, "GND").0,
            2,
            "bottom GND pour must initially be split into 2 islands by the bottom trace"
        );
        let healed = heal_plane_pockets(&mut st, &["GND".into()]).unwrap();
        assert!(healed > 0, "single-layer 2L bottom pour pocket must be healed");
        assert_eq!(
            tracera_drc::net_connected_components(&st, "GND").0,
            1,
            "GND must be unified into 1 connected component after top-layer bridge heal"
        );
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(
            rep.drc_count(),
            0,
            "healed 2L single-pour bridge must have 0 DRC errors: {:?}",
            rep.drc_errors
        );
    }

    #[test]
    fn test_2l_pocket_heal_respects_fiducial_mask_clearance() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            24_000_000, 16_000_000, 1_600_000, 1,
        )));
        let make_pth = |refdes: &str, x_mm: i64, y_mm: i64| Component {
            refdes: refdes.into(),
            footprint_name: "TP".into(),
            value: "TP".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Tht,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(x_mm * 1_000_000, y_mm * 1_000_000),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: Some(1_500_000),
            model3d: None,
            pads: vec![Pad {
                id: "1".into(),
                pos: Pt::new(0, 0),
                size: (1_400_000, 1_400_000),
                rot_mdeg: 0,
                shape: PadShape::Circle,
                hole_type: HoleType::Pth,
                drill_nm: 700_000,
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: Vec::new(),
                pin_type: PinType::Passive,
                thermal_relief: true,
                fine_pitch: false,
            }],
            pin_aliases: std::collections::BTreeMap::new(),
            nc_pads: std::collections::BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            courtyard: RectNm::new(-800_000, -800_000, 800_000, 800_000),
            courtyard_extra: Vec::new(),
            body: RectNm::new(-700_000, -700_000, 700_000, 700_000),
            thermal_vias: Vec::new(),
            silk: Vec::new(),
        };
        let fiducial = Component {
            refdes: "FID1".into(),
            footprint_name: "fiducial_1mm".into(),
            value: "FID".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(12_000_000, 8_000_000),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: Some(0),
            model3d: None,
            pads: vec![Pad {
                id: "1".into(),
                pos: Pt::new(0, 0),
                size: (1_000_000, 1_000_000),
                rot_mdeg: 0,
                shape: PadShape::Circle,
                hole_type: HoleType::None,
                drill_nm: 0,
                slot_nm: None,
                mask_expansion_nm: Some(1_000_000),
                paste_apertures: Vec::new(),
                pin_type: PinType::Passive,
                thermal_relief: false,
                fine_pitch: false,
            }],
            pin_aliases: std::collections::BTreeMap::new(),
            nc_pads: std::collections::BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            courtyard: RectNm::new(-1_500_000, -1_500_000, 1_500_000, 1_500_000),
            courtyard_extra: Vec::new(),
            body: RectNm::new(-500_000, -500_000, 500_000, 500_000),
            thermal_vias: Vec::new(),
            silk: Vec::new(),
        };
        let comps = Arc::make_mut(&mut st.components);
        comps.insert("J1".into(), make_pth("J1", 5, 8));
        comps.insert("J2".into(), make_pth("J2", 19, 8));
        comps.insert("FID1".into(), fiducial);
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![
                    tracera_core::PadRef::new("J1", "1"),
                    tracera_core::PadRef::new("J2", "1"),
                ],
                class: NetClass::default(),
                power_source: true,
            },
        );
        // Bottom trace slices GND pour right underneath FID1 so direct straight top bridge hits FID1's contrast ring!
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(12_000_000, 500_000),
            b: Pt::new(12_000_000, 15_500_000),
            width_nm: 400_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: true,
        });
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        st.pours_dirty = true;
        materialize_pours(&mut st).unwrap();
        assert_eq!(tracera_drc::net_connected_components(&st, "GND").0, 2);
        let healed = heal_plane_pockets(&mut st, &["GND".into()]).unwrap();
        assert!(healed > 0, "GND pocket must heal around top fiducial");
        assert_eq!(tracera_drc::net_connected_components(&st, "GND").0, 1);
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(
            rep.drc_count(),
            0,
            "2L pocket heal must respect fiducial solder-mask contrast ring (0 DRC): {:?}",
            rep.drc_errors
        );
    }

    #[test]
    fn test_non_rectangular_plane_intent_polygon_pour_clipping() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            30_000_000, 30_000_000, 1_600_000, 1,
        )));
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            Component {
                refdes: "J1".into(),
                footprint_name: "TP".into(),
                value: "TP".into(),
                lcsc: None,
                mpn: None,
                voltage_rating_mv: None,
                power_rating_mw: None,
                sch_group: None,
                mount_type: MountType::Tht,
                dnp: false,
                side: Layer::Top,
                pos: Pt::new(8_000_000, 8_000_000),
                rot_mdeg: 0,
                locked: false,
                allow_edge_overhang: false,
                edge_datum_local: Pt::new(0, 0),
                cpl_rot_offset_mdeg: 0,
                cpl_xy_offset_nm: Pt::new(0, 0),
                height_nm: Some(1_500_000),
                model3d: None,
                pads: vec![Pad {
                    id: "1".into(),
                    pos: Pt::new(0, 0),
                    size: (1_400_000, 1_400_000),
                    rot_mdeg: 0,
                    shape: PadShape::Circle,
                    hole_type: HoleType::Pth,
                    drill_nm: 700_000,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: Vec::new(),
                    pin_type: PinType::Passive,
                    thermal_relief: false,
                    fine_pitch: false,
                }],
                pin_aliases: std::collections::BTreeMap::new(),
                nc_pads: std::collections::BTreeSet::new(),
                internal_groups: Vec::new(),
                waived_checks: std::collections::BTreeSet::new(),
                courtyard: RectNm::new(-800_000, -800_000, 800_000, 800_000),
                courtyard_extra: Vec::new(),
                body: RectNm::new(-700_000, -700_000, 700_000, 700_000),
                thermal_vias: Vec::new(),
                silk: Vec::new(),
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![tracera_core::PadRef::new("J1", "1")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        // L-shaped polygon whose bbox covers (2..28, 2..28) but excludes top-right (15..28, 15..28)
        let l_poly = vec![
            Pt::new(2_000_000, 2_000_000),
            Pt::new(28_000_000, 2_000_000),
            Pt::new(28_000_000, 15_000_000),
            Pt::new(15_000_000, 15_000_000),
            Pt::new(15_000_000, 28_000_000),
            Pt::new(2_000_000, 28_000_000),
        ];
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: false,
            spoke_width_nm: 300_000,
            bounds: Some(RectNm::new(2_000_000, 2_000_000, 28_000_000, 28_000_000)),
            polygon: l_poly,
        });
        st.pours_dirty = true;
        materialize_pours(&mut st).unwrap();
        assert_eq!(st.pours.len(), 1);
        let shapes = &st.pours[0].shapes;
        assert!(!shapes.is_empty());
        assert!(
            shapes.iter().any(|s| point_in_pour_shape(Pt::new(22_000_000, 8_000_000), s)),
            "bottom-right arm of L-polygon must be filled"
        );
        assert!(
            shapes.iter().any(|s| point_in_pour_shape(Pt::new(8_000_000, 22_000_000), s)),
            "top-left arm of L-polygon must be filled"
        );
        assert!(
            !shapes.iter().any(|s| point_in_pour_shape(Pt::new(22_000_000, 22_000_000), s)),
            "excluded concave corner (22, 22) inside bbox must NOT be filled"
        );
    }

    #[test]
    fn test_r2_c2_concave_l_shape_board_poly_pour_zero_edge_drc() {
        use tracera_core::{Component, MountType, Net, NetClass, Pad, PadShape, PinType, RectNm};
        let mut st = BoardState::new();
        let l_outer = vec![
            Pt::new(0, 0),
            Pt::new(30_000_000, 0),
            Pt::new(30_000_000, 15_000_000),
            Pt::new(15_000_000, 15_000_000),
            Pt::new(15_000_000, 30_000_000),
            Pt::new(0, 30_000_000),
        ];
        let mut o = BoardOutline::rect(30_000_000, 30_000_000, 1_600_000, 1);
        o.outer = l_outer;
        st.outline = Some(Arc::new(o));
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            Component {
                refdes: "J1".into(),
                footprint_name: "PAD_1".into(),
                value: "GND".into(),
                lcsc: None,
                mpn: None,
                voltage_rating_mv: None,
                power_rating_mw: None,
                sch_group: None,
                mount_type: MountType::Tht,
                dnp: false,
                side: Layer::Top,
                pos: Pt::new(5_000_000, 5_000_000),
                rot_mdeg: 0,
                locked: false,
                allow_edge_overhang: false,
                edge_datum_local: Pt::new(0, 0),
                cpl_rot_offset_mdeg: 0,
                cpl_xy_offset_nm: Pt::new(0, 0),
                height_nm: None,
                model3d: None,
                pads: vec![Pad {
                    id: "1".into(),
                    pos: Pt::new(0, 0),
                    size: (1_600_000, 1_600_000),
                    rot_mdeg: 0,
                    shape: PadShape::Circle,
                    hole_type: HoleType::Pth,
                    drill_nm: 800_000,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: Vec::new(),
                    pin_type: PinType::Passive,
                    thermal_relief: false,
                    fine_pitch: false,
                }],
                pin_aliases: std::collections::BTreeMap::new(),
                nc_pads: std::collections::BTreeSet::new(),
                internal_groups: Vec::new(),
                waived_checks: std::collections::BTreeSet::new(),
                courtyard: RectNm::new(-900_000, -900_000, 900_000, 900_000),
                courtyard_extra: Vec::new(),
                body: RectNm::new(-800_000, -800_000, 800_000, 800_000),
                thermal_vias: Vec::new(),
                silk: Vec::new(),
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![tracera_core::PadRef::new("J1", "1")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            thermal: false,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        st.pours_dirty = true;
        materialize_pours(&mut st).unwrap();
        assert_eq!(st.pours.len(), 1);
        assert!(!st.pours[0].shapes.is_empty());

        let rep = tracera_drc::verify_board(&st);
        let edge_errs: Vec<_> = rep
            .drc_errors
            .iter()
            .filter(|v| matches!(v.kind, tracera_core::ViolationKind::DrcEdgeClearance))
            .collect();
        assert!(
            edge_errs.is_empty(),
            "concave L-shaped board_poly pour must have 0 DrcEdgeClearance errors at (15,15): {:?}",
            edge_errs
        );
        assert_eq!(rep.drc_count(), 0, "unexpected DRC errors: {:?}", rep.drc_errors);

        // Directly verify every pour polygon edge keeps >= min_copper_to_edge_nm from reflex vertex (15, 15)
        let reflex = Pt::new(15_000_000, 15_000_000);
        let req = st.rules.min_copper_to_edge_nm;
        let req2 = (req as i128) * (req as i128);
        for sh in &st.pours[0].shapes {
            let n = sh.outer.len();
            for i in 0..n {
                let d2 = point_to_segment_dist_sq(reflex, sh.outer[i], sh.outer[(i + 1) % n]);
                assert!(
                    d2 >= req2,
                    "pour edge ({:?} -> {:?}) approaches reflex vertex (15,15) closer than {} nm (got {} nm)",
                    sh.outer[i],
                    sh.outer[(i + 1) % n],
                    req,
                    isqrt128(d2)
                );
            }
        }
    }

    #[test]
    fn test_r3_c2_hv_pour_edge_and_cutout_clearance_and_block_pour_keepout() {
        use tracera_core::{Keepout, KeepoutLayers, NM_PER_MM};
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        let mut outline = BoardOutline::rect(30 * NM_PER_MM, 20 * NM_PER_MM, 1_600_000, 1);
        // Interior 4 mm x 4 mm cutout centered at (15, 10)
        outline.cutouts.push(vec![
            Pt::new(13 * NM_PER_MM, 8 * NM_PER_MM),
            Pt::new(17 * NM_PER_MM, 8 * NM_PER_MM),
            Pt::new(17 * NM_PER_MM, 12 * NM_PER_MM),
            Pt::new(13 * NM_PER_MM, 12 * NM_PER_MM),
        ]);
        st.outline = Some(Arc::new(outline));

        // Anchor pad on HV net at (6, 10)
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            Component {
                refdes: "J1".into(),
                footprint_name: "pad1".into(),
                value: String::new(),
                lcsc: None,
                mpn: None,
                voltage_rating_mv: None,
                power_rating_mw: None,
                sch_group: None,
                mount_type: MountType::Tht,
                dnp: false,
                side: Layer::Top,
                pos: Pt::new(6 * NM_PER_MM, 10 * NM_PER_MM),
                rot_mdeg: 0,
                locked: false,
                allow_edge_overhang: false,
                edge_datum_local: Pt::new(0, 0),
                cpl_rot_offset_mdeg: 0,
                cpl_xy_offset_nm: Pt::new(0, 0),
                height_nm: None,
                model3d: None,
                pads: vec![Pad {
                    id: "1".into(),
                    pos: Pt::new(0, 0),
                    size: (1_600_000, 1_600_000),
                    rot_mdeg: 0,
                    shape: PadShape::Circle,
                    hole_type: HoleType::Pth,
                    drill_nm: 800_000,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: Vec::new(),
                    pin_type: PinType::Passive,
                    thermal_relief: false,
                    fine_pitch: false,
                }],
                pin_aliases: std::collections::BTreeMap::new(),
                nc_pads: std::collections::BTreeSet::new(),
                internal_groups: Vec::new(),
                waived_checks: std::collections::BTreeSet::new(),
                courtyard: RectNm::new(-900_000, -900_000, 900_000, 900_000),
                courtyard_extra: Vec::new(),
                body: RectNm::new(-800_000, -800_000, 800_000, 800_000),
                thermal_vias: Vec::new(),
                silk: Vec::new(),
            },
        );
        // HV net: 120 V (120_000 mV >= 60_000 mV) with 1.5 mm clearance
        Arc::make_mut(&mut st.nets).insert(
            "HV_BUS".into(),
            Net {
                name: "HV_BUS".into(),
                pads: vec![tracera_core::PadRef::new("J1", "1")],
                class: NetClass {
                    clearance_nm: Some(1_500_000),
                    voltage_mv: Some(120_000),
                    ..NetClass::default()
                },
                power_source: true,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "HV_BUS".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: false,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });

        // Pour-only keepout (block_pour=true, block_copper=false) at (22, 6) -> MUST subtract pour
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "POUR_ONLY_KO".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                20 * NM_PER_MM,
                4 * NM_PER_MM,
                24 * NM_PER_MM,
                8 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Bottom,
            block_copper: false,
            block_pour: true,
            block_vias: false,
            block_components: false,
            owner_ref: None,
        });
        // Track-only keepout (block_pour=false, block_copper=true) at (22, 14) -> must NOT subtract pour
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "TRACK_ONLY_KO".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                20 * NM_PER_MM,
                12 * NM_PER_MM,
                24 * NM_PER_MM,
                16 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Bottom,
            block_copper: true,
            block_pour: false,
            block_vias: false,
            block_components: false,
            owner_ref: None,
        });

        st.pours_dirty = true;
        materialize_pours(&mut st).unwrap();
        assert_eq!(st.pours.len(), 1);
        assert!(!st.pours[0].shapes.is_empty());

        let hv_req = 1_500_000_i64;
        let hv_req2 = (hv_req as i128) * (hv_req as i128);
        let out = st.outline.as_ref().unwrap();
        for sh in &st.pours[0].shapes {
            // 1. Every outer vertex must stay >= 1.5 mm inside board outer boundary
            for &p in &sh.outer {
                assert!(
                    p.x >= hv_req
                        && p.x <= 30 * NM_PER_MM - hv_req
                        && p.y >= hv_req
                        && p.y <= 20 * NM_PER_MM - hv_req,
                    "HV pour outer vertex {:?} violates 1.5mm board-edge clearance",
                    p
                );
            }
            // 2. Every pour boundary segment (outer & holes) must stay >= 1.5 mm from cutout edges
            for ring in std::iter::once(&sh.outer).chain(sh.holes.iter()) {
                let rn = ring.len();
                for i in 0..rn {
                    let a = ring[i];
                    let b = ring[(i + 1) % rn];
                    for cut in &out.cutouts {
                        let cn = cut.len();
                        for ci in 0..cn {
                            let d2 = tracera_core::segment_to_segment_dist_sq(
                                a,
                                b,
                                cut[ci],
                                cut[(ci + 1) % cn],
                            );
                            assert!(
                                d2 >= hv_req2,
                                "HV pour edge {:?}->{:?} violates 1.5mm cutout clearance (got {} nm)",
                                a,
                                b,
                                isqrt128(d2)
                            );
                        }
                    }
                }
            }
        }

        // 3. Pour-only keepout center (22, 6) must NOT be inside pour; track-only keepout center (22, 14) MUST be inside pour
        let pt_pour_ko = Pt::new(22 * NM_PER_MM, 6 * NM_PER_MM);
        let pt_track_ko = Pt::new(22 * NM_PER_MM, 14 * NM_PER_MM);
        assert!(
            !st.pours[0].shapes.iter().any(|s| point_in_pour_shape(pt_pour_ko, s)),
            "pour-only keepout (block_pour=true, block_copper=false) must subtract from pour"
        );
        assert!(
            st.pours[0].shapes.iter().any(|s| point_in_pour_shape(pt_track_ko, s)),
            "track-only keepout (block_pour=false, block_copper=true) must NOT subtract from pour"
        );
    }
}
