//! Read-only ERC, exact-nm DRC (SpatialHash + i128), and craftsmanship lint (§5.4).

use std::collections::BTreeSet;

use tracera_core::{
    cross128, dist_sq128, fmt_nm_mm, ipc2152_width_nm, isqrt128, label_ink_bbox, local_to_board,
    oriented_roundrect_dist, point_in_polygon, point_to_oriented_roundrect_dist,
    point_to_segment_dist_sq, polygon_area_2x, polygon_bbox, segment_to_oriented_roundrect_dist,
    segment_to_segment_dist_sq, segments_intersect, BoardState, CopperOrigin, DrcViolation,
    HoleType, KeepoutLayers, KeepoutShape, Layer, MountType, Net, OrientedRoundRect, PadShape,
    PinType, PourShape, Pt, RectNm, Severity, SilkPrimitive, SpatialHash, VerifyMode,
    VerifyReport, ViaKind, ViolationKind, DEFAULT_CELL_NM, MAX_DRC_COLLECTED,
};

use crate::circuit_lint::{promote_strict_circuit_errors, run_circuit_lint};
use crate::connectivity::{compute_airwires, net_electrical_path_length_nm};

#[derive(Clone)]
struct CopperItem {
    layer: Layer,
    net: String,
    label: String,
    bbox: RectNm,
    geom: CopperGeom,
    is_pad: bool,
    is_fine_pitch: bool,
    comp_idx: Option<usize>,
    allow_edge_overhang: bool,
    clearance_nm: i64,
    owner_drill_idx: Option<usize>,
}

#[derive(Clone)]
enum CopperGeom {
    Pad(OrientedRoundRect),
    Segment { a: Pt, b: Pt, half_w: i64 },
    Circle { center: Pt, r: i64 },
    Poly([Pt; 5]),
}

#[derive(Clone)]
struct DrillItem {
    p0: Pt,
    p1: Pt,
    dia_nm: i64,
    net: String,
    label: String,
    is_npth: bool,
    is_micro: bool,
    allow_edge_overhang: bool,
    span: (u8, u8),
    layer_mask: u8,
    comp_ref: Option<String>,
}

fn point_to_poly_dist_nm(p: Pt, poly: &[Pt]) -> i64 {
    if point_in_polygon(p, poly) {
        return 0;
    }
    let n = poly.len();
    let mut min_d2 = i128::MAX;
    for i in 0..n {
        let d2 = point_to_segment_dist_sq(p, poly[i], poly[(i + 1) % n]);
        if d2 < min_d2 {
            min_d2 = d2;
            if min_d2 == 0 {
                return 0;
            }
        }
    }
    isqrt128(min_d2)
}

fn seg_to_poly_dist_nm(a: Pt, b: Pt, poly: &[Pt]) -> i64 {
    if point_in_polygon(a, poly) || point_in_polygon(b, poly) {
        return 0;
    }
    let n = poly.len();
    let mut min_d2 = i128::MAX;
    for i in 0..n {
        let d2 = segment_to_segment_dist_sq(a, b, poly[i], poly[(i + 1) % n]);
        if d2 < min_d2 {
            min_d2 = d2;
            if min_d2 == 0 {
                return 0;
            }
        }
    }
    isqrt128(min_d2)
}

fn pad_to_poly_dist_nm(rect: &OrientedRoundRect, poly: &[Pt]) -> i64 {
    if point_in_polygon(rect.center, poly) {
        return 0;
    }
    for &v in poly {
        if point_to_oriented_roundrect_dist(v, rect) == 0 {
            return 0;
        }
    }
    let n = poly.len();
    let mut min_d = i64::MAX;
    for i in 0..n {
        let d = segment_to_oriented_roundrect_dist(poly[i], poly[(i + 1) % n], rect);
        if d < min_d {
            min_d = d;
            if min_d == 0 {
                return 0;
            }
        }
    }
    min_d
}

fn poly_to_poly_dist_nm(a: &[Pt], b: &[Pt]) -> i64 {
    if a.is_empty() || b.is_empty() {
        return i64::MAX;
    }
    if point_in_polygon(a[0], b) || point_in_polygon(b[0], a) {
        return 0;
    }
    let mut min_d2 = i128::MAX;
    for i in 0..a.len() {
        let a0 = a[i];
        let a1 = a[(i + 1) % a.len()];
        for j in 0..b.len() {
            let b0 = b[j];
            let b1 = b[(j + 1) % b.len()];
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

pub(crate) struct NmMm(pub(crate) i64, pub(crate) u32);

impl std::fmt::Display for NmMm {
    #[inline(never)]
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&fmt_nm_mm(self.0, self.1))
    }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn push_viol_target(
    out: &mut Vec<DrcViolation>,
    severity: Severity,
    kind: ViolationKind,
    layer: Option<Layer>,
    pos: Option<Pt>,
    message: std::fmt::Arguments<'_>,
    hint: Option<&str>,
    refdes: Option<&str>,
    pad_id: Option<&str>,
    net: Option<&str>,
) {
    if out.len() >= MAX_DRC_COLLECTED {
        return;
    }
    out.push(DrcViolation {
        severity,
        kind,
        layer,
        pos,
        message: std::fmt::format(message),
        hint: hint.map(str::to_string),
        refdes: refdes.map(str::to_string),
        pad_id: pad_id.map(str::to_string),
        net: net.map(str::to_string),
        plugin_code: None,
    });
}

#[inline(never)]
pub(crate) fn push_viol(
    out: &mut Vec<DrcViolation>,
    severity: Severity,
    kind: ViolationKind,
    layer: Option<Layer>,
    pos: Option<Pt>,
    message: std::fmt::Arguments<'_>,
    hint: Option<&str>,
) {
    push_viol_target(out, severity, kind, layer, pos, message, hint, None, None, None);
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn push_copper(
    items: &mut Vec<CopperItem>,
    layer: Layer,
    net: &str,
    label: std::fmt::Arguments<'_>,
    bbox: RectNm,
    geom: CopperGeom,
    is_pad: bool,
    is_fine_pitch: bool,
    comp_idx: Option<usize>,
    allow_edge_overhang: bool,
    clearance_nm: i64,
    owner_drill_idx: Option<usize>,
) {
    items.push(CopperItem {
        layer,
        net: net.to_string(),
        label: std::fmt::format(label),
        bbox,
        geom,
        is_pad,
        is_fine_pitch,
        comp_idx,
        allow_edge_overhang,
        clearance_nm,
        owner_drill_idx,
    });
}

#[inline(never)]
fn copper_dist_nm(a: &CopperGeom, b: &CopperGeom) -> i64 {
    match (a, b) {
        (CopperGeom::Pad(ra), CopperGeom::Pad(rb)) => oriented_roundrect_dist(ra, rb),
        (CopperGeom::Pad(r), CopperGeom::Segment { a, b, half_w })
        | (CopperGeom::Segment { a, b, half_w }, CopperGeom::Pad(r)) => {
            (segment_to_oriented_roundrect_dist(*a, *b, r) - half_w).max(0)
        }
        (CopperGeom::Pad(rect), CopperGeom::Circle { center, r })
        | (CopperGeom::Circle { center, r }, CopperGeom::Pad(rect)) => {
            (point_to_oriented_roundrect_dist(*center, rect) - r).max(0)
        }
        (CopperGeom::Pad(rect), CopperGeom::Poly(pts))
        | (CopperGeom::Poly(pts), CopperGeom::Pad(rect)) => pad_to_poly_dist_nm(rect, pts),
        (
            CopperGeom::Segment {
                a: a1,
                b: b1,
                half_w: hw1,
            },
            CopperGeom::Segment {
                a: a2,
                b: b2,
                half_w: hw2,
            },
        ) => {
            let d = isqrt128(segment_to_segment_dist_sq(*a1, *b1, *a2, *b2));
            (d - hw1 - hw2).max(0)
        }
        (CopperGeom::Segment { a, b, half_w }, CopperGeom::Circle { center, r })
        | (CopperGeom::Circle { center, r }, CopperGeom::Segment { a, b, half_w }) => {
            let d = isqrt128(point_to_segment_dist_sq(*center, *a, *b));
            (d - half_w - r).max(0)
        }
        (CopperGeom::Segment { a, b, half_w }, CopperGeom::Poly(pts))
        | (CopperGeom::Poly(pts), CopperGeom::Segment { a, b, half_w }) => {
            (seg_to_poly_dist_nm(*a, *b, pts) - half_w).max(0)
        }
        (
            CopperGeom::Circle { center: c1, r: r1 },
            CopperGeom::Circle { center: c2, r: r2 },
        ) => {
            let d = isqrt128(dist_sq128(*c1, *c2));
            (d - r1 - r2).max(0)
        }
        (CopperGeom::Circle { center, r }, CopperGeom::Poly(pts))
        | (CopperGeom::Poly(pts), CopperGeom::Circle { center, r }) => {
            (point_to_poly_dist_nm(*center, pts) - r).max(0)
        }
        (CopperGeom::Poly(pa), CopperGeom::Poly(pb)) => poly_to_poly_dist_nm(pa, pb),
    }
}

fn geom_center(g: &CopperGeom) -> Pt {
    match g {
        CopperGeom::Pad(r) => r.center,
        CopperGeom::Segment { a, b, .. } => Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2),
        CopperGeom::Circle { center, .. } => *center,
        CopperGeom::Poly(pts) => {
            let sx: i128 = pts.iter().map(|p| p.x as i128).sum();
            let sy: i128 = pts.iter().map(|p| p.y as i128).sum();
            Pt::new((sx / 5) as i64, (sy / 5) as i64)
        }
    }
}

fn point_in_pour(p: Pt, shape: &PourShape) -> bool {
    point_in_polygon(p, &shape.outer) && !shape.holes.iter().any(|h| point_in_polygon(p, h))
}

#[inline(never)]
fn geom_to_ring_dist_nm(geom: &CopperGeom, ring: &[Pt], min_d: &mut i64) {
    let n = ring.len();
    if n < 3 {
        return;
    }
    for i in 0..n {
        let seg = CopperGeom::Segment {
            a: ring[i],
            b: ring[(i + 1) % n],
            half_w: 0,
        };
        let d = copper_dist_nm(geom, &seg);
        if d < *min_d {
            *min_d = d;
            if *min_d == 0 {
                return;
            }
        }
    }
}

#[inline(never)]
fn geom_to_pour_dist_nm(geom: &CopperGeom, shape: &PourShape) -> i64 {
    // Check containment of sample points (center, endpoints, corners, vertices)
    match geom {
        CopperGeom::Pad(r) => {
            if point_in_pour(r.center, shape) {
                return 0;
            }
            for c in r.corners() {
                if point_in_pour(c, shape) {
                    return 0;
                }
            }
        }
        CopperGeom::Segment { a, b, .. } => {
            let mid = Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2);
            if point_in_pour(*a, shape) || point_in_pour(*b, shape) || point_in_pour(mid, shape) {
                return 0;
            }
        }
        CopperGeom::Circle { center, .. } => {
            if point_in_pour(*center, shape) {
                return 0;
            }
        }
        CopperGeom::Poly(pts) => {
            if point_in_pour(geom_center(geom), shape)
                || pts.iter().any(|&p| point_in_pour(p, shape))
            {
                return 0;
            }
        }
    }

    // Check exact distance to all outer and hole boundary edges
    let mut min_d = i64::MAX;
    geom_to_ring_dist_nm(geom, &shape.outer, &mut min_d);
    if min_d > 0 {
        for hole in &shape.holes {
            geom_to_ring_dist_nm(geom, hole, &mut min_d);
            if min_d == 0 {
                break;
            }
        }
    }
    min_d
}

#[inline(never)]
fn pour_shapes_dist_nm(a: &PourShape, b: &PourShape) -> i64 {
    if a.outer.iter().any(|&p| point_in_pour(p, b))
        || b.outer.iter().any(|&p| point_in_pour(p, a))
    {
        return 0;
    }
    let mut rings_a: Vec<&[Pt]> = Vec::with_capacity(1 + a.holes.len());
    rings_a.push(&a.outer);
    for h in &a.holes {
        rings_a.push(h);
    }
    let mut rings_b: Vec<&[Pt]> = Vec::with_capacity(1 + b.holes.len());
    rings_b.push(&b.outer);
    for h in &b.holes {
        rings_b.push(h);
    }
    let mut min_d2 = i128::MAX;
    for ra in &rings_a {
        let na = ra.len();
        if na < 3 {
            continue;
        }
        for i in 0..na {
            let a0 = ra[i];
            let a1 = ra[(i + 1) % na];
            for rb in &rings_b {
                let nb = rb.len();
                if nb < 3 {
                    continue;
                }
                for j in 0..nb {
                    let b0 = rb[j];
                    let b1 = rb[(j + 1) % nb];
                    let d2 = segment_to_segment_dist_sq(a0, a1, b0, b1);
                    if d2 < min_d2 {
                        min_d2 = d2;
                        if min_d2 == 0 {
                            return 0;
                        }
                    }
                }
            }
        }
    }
    isqrt128(min_d2)
}

#[inline(never)]
fn keepout_to_geom_dist_nm(shape: &KeepoutShape, geom: &CopperGeom) -> i64 {
    match shape {
        KeepoutShape::Circle { center, radius_nm } => copper_dist_nm(
            &CopperGeom::Circle {
                center: *center,
                r: *radius_nm,
            },
            geom,
        ),
        KeepoutShape::Rect(r) => {
            let rr = OrientedRoundRect::new(r.center(), r.width(), r.height(), 0, 0);
            copper_dist_nm(&CopperGeom::Pad(rr), geom)
        }
    }
}

fn keepout_applies_to_layer(layers: KeepoutLayers, layer: Layer) -> bool {
    layers.applies_to(layer)
}

/// Priority tier for sorting warnings so Circuit/Electrical/Power/Diff-Pair/LCSC warnings
/// ALWAYS appear ahead of cosmetic Silkscreen/Fiducial warnings (0 = highest priority).
#[inline(never)]
pub fn warning_priority(kind: ViolationKind) -> u8 {
    match kind {
        ViolationKind::CircuitPowerDomainShort
        | ViolationKind::CircuitUsbCcShort
        | ViolationKind::CircuitUsbCcPulldown
        | ViolationKind::CircuitLedCurrentLimit
        | ViolationKind::CircuitLedPolarity
        | ViolationKind::CircuitI2cPullup
        | ViolationKind::CircuitXtalLoadCaps
        | ViolationKind::CircuitVoltageDerating
        | ViolationKind::CircuitIcDecouplingPresence
        | ViolationKind::CircuitSwitchRailShort
        | ViolationKind::CircuitRegulatorBypass
        | ViolationKind::CircuitLcscConflict
        | ViolationKind::ErcShort
        | ViolationKind::ErcUnconnectedPin
        | ViolationKind::ErcSinglePinNet
        | ViolationKind::ErcPowerConflict
        | ViolationKind::ErcMissingPowerSource
        | ViolationKind::ErcDuplicateRefdes => 0,

        ViolationKind::LintDiffPairSkew
        | ViolationKind::LintPowerNeckdown
        | ViolationKind::LintViaAmpacity
        | ViolationKind::LintHighVoltageCoated
        | ViolationKind::LintPlaneSplit
        | ViolationKind::LintHotLoopArea
        | ViolationKind::LintNoiseCoupling
        | ViolationKind::LintDecouplingLoop
        | ViolationKind::LintReturnVia
        | ViolationKind::LintThermalAdequacy
        | ViolationKind::LintLcscInMpn
        | ViolationKind::Plugin => 1,

        ViolationKind::DrcSilkscreen | ViolationKind::LintMissingFiducial => 3,

        _ => 2,
    }
}

pub fn verify_board(state: &BoardState) -> VerifyReport {
    verify_board_strict(state, false)
}

pub fn verify_board_strict(state: &BoardState, strict: bool) -> VerifyReport {
    let mut rep = VerifyReport {
        mode: if state.outline.is_some() {
            VerifyMode::Board
        } else {
            VerifyMode::Circuit
        },
        ..Default::default()
    };

    run_erc(state, &mut rep);
    run_circuit_lint(state, &mut rep);
    run_outline_free_lints(state, &mut rep);

    if state.outline.is_some() {
        rep.airwires = compute_airwires(state);
        run_drc(state, &mut rep);
        run_lint(state, &mut rep);
    }

    if strict {
        promote_strict_circuit_errors(state, &mut rep);
    }

    // Deterministic sort & cap at MAX_DRC_COLLECTED
    let cmp_viol = |a: &DrcViolation, b: &DrcViolation| {
        a.severity
            .cmp(&b.severity)
            .then_with(|| a.kind.cmp(&b.kind))
            .then_with(|| a.layer.cmp(&b.layer))
            .then_with(|| a.pos.map(|p| (p.x, p.y)).cmp(&b.pos.map(|p| (p.x, p.y))))
            .then_with(|| a.message.cmp(&b.message))
    };
    let cmp_warn = |a: &DrcViolation, b: &DrcViolation| {
        warning_priority(a.kind)
            .cmp(&warning_priority(b.kind))
            .then_with(|| cmp_viol(a, b))
    };
    tracera_core::compact_sort_by(&mut rep.erc_errors, cmp_viol);
    tracera_core::compact_sort_by(&mut rep.drc_errors, cmp_viol);
    tracera_core::compact_sort_by(&mut rep.lint_warnings, cmp_warn);
    rep.drc_errors.truncate(MAX_DRC_COLLECTED);
    rep
}

fn run_erc(state: &BoardState, rep: &mut VerifyReport) {
    let has_outline = state.outline.is_some();
    // 1. Check pad belonging to multiple distinct nets (hard short!), power conflicts, Out-vs-Out, NC wired
    let mut pad_to_net: Vec<((&str, &str), &str)> = Vec::new();
    for net in state.nets.values() {
        let is_gnd = BoardState::is_ground_net_name(&net.name);
        if net.pads.len() == 1 {
            let pr = &net.pads[0];
            let pos = if has_outline {
                state.resolve_pad(pr).map(|(_, _, p)| p)
            } else {
                None
            };
            push_viol_target(
                &mut rep.erc_errors,
                Severity::Error,
                ViolationKind::ErcSinglePinNet,
                None,
                pos,
                format_args!(
                    "net '{}' has only 1 pad ({}.{}) — fix via net_remove(\"{}\", [{}.{}]) + net_add(\"<NET>\", [{}.{}])",
                    net.name, pr.refdes, pr.pad_id, net.name, pr.refdes, pr.pad_id, pr.refdes, pr.pad_id
                ),
                Some("connect a second pad or remove the dangling net"),
                Some(&pr.refdes),
                Some(&pr.pad_id),
                Some(&net.name),
            );
        }
        let mut pwr_out_comps: BTreeSet<String> = BTreeSet::new();
        let mut first_pwr_out: Option<(&str, &str)> = None;
        let mut out_pins: BTreeSet<String> = BTreeSet::new();
        let mut first_out_pin: Option<(&str, &str)> = None;
        let mut first_pwr_in: Option<(&str, &str)> = None;
        let mut first_in_pin: Option<(&str, &str)> = None;
        let mut has_in_driver = false;
        let mut has_connector = false;
        let mut conflict_marker: Option<&tracera_core::Component> = None;
        for pr in &net.pads {
            let key = (pr.refdes.as_str(), pr.pad_id.as_str());
            match pad_to_net.binary_search_by_key(&key, |e| e.0) {
                Ok(idx) => {
                    let prev_net = pad_to_net[idx].1;
                    if prev_net != net.name.as_str() {
                        let pos = if has_outline {
                            state.resolve_pad(pr).map(|(_, _, p)| p)
                        } else {
                            None
                        };
                        push_viol_target(
                            &mut rep.erc_errors,
                            Severity::Error,
                            ViolationKind::ErcShort,
                            None,
                            pos,
                            format_args!(
                                "pad {}.{} assigned to both '{}' and '{}' (fix via net_remove(\"<WRONG>\", [{}.{}]))",
                                pr.refdes, pr.pad_id, prev_net, net.name, pr.refdes, pr.pad_id
                            ),
                            Some("remove the duplicate pad from one net"),
                            Some(&pr.refdes),
                            Some(&pr.pad_id),
                            Some(&net.name),
                        );
                    }
                }
                Err(idx) => {
                    let mut i = pad_to_net.len();
                    pad_to_net.push((key, net.name.as_str()));
                    while i > idx {
                        pad_to_net.swap(i - 1, i);
                        i -= 1;
                    }
                }
            }
            if let Some((comp, pad, pos)) = state.resolve_pad(pr) {
                if comp.footprint_name == "PWR_CONFLICT" {
                    conflict_marker = Some(comp);
                }
                if comp.refdes.starts_with('J') || {
                    let low = comp.footprint_name.to_ascii_lowercase();
                    low.starts_with("header")
                        || low.starts_with("jst_")
                        || low.starts_with("terminalblock")
                        || low.starts_with("usb_")
                        || low.starts_with("conn_")
                        || low.contains("pinheader")
                        || low.contains("connector")
                } {
                    has_connector = true;
                }
                if pad.pin_type == PinType::Nc || comp.nc_pads.contains(&pad.id) {
                    push_viol_target(
                        &mut rep.erc_errors,
                        Severity::Error,
                        ViolationKind::ErcShort,
                        if has_outline { Some(comp.side) } else { None },
                        if has_outline { Some(pos) } else { None },
                        format_args!(
                            "NC pin {}.{} is wired to net '{}' (remove nc() or run {} | clear_nc())",
                            pr.refdes, pr.pad_id, net.name, pr.refdes
                        ),
                        Some("disconnect the NC pin from the net or remove it from `nc([...])`"),
                        Some(&pr.refdes),
                        Some(&pr.pad_id),
                        Some(&net.name),
                    );
                }
                match pad.pin_type {
                    PinType::PwrOut => {
                        pwr_out_comps.insert(pr.refdes.clone());
                        first_pwr_out.get_or_insert((pr.refdes.as_str(), pr.pad_id.as_str()));
                        has_in_driver = true;
                    }
                    PinType::Out => {
                        out_pins.insert(format!("{}.{}", pr.refdes, pr.pad_id));
                        first_out_pin.get_or_insert((pr.refdes.as_str(), pr.pad_id.as_str()));
                        has_in_driver = true;
                    }
                    PinType::Bidir => {
                        has_in_driver = true;
                    }
                    PinType::In => {
                        first_in_pin.get_or_insert((pr.refdes.as_str(), pr.pad_id.as_str()));
                    }
                    PinType::PwrIn => {
                        first_pwr_in.get_or_insert((pr.refdes.as_str(), pr.pad_id.as_str()));
                    }
                    _ => {}
                }
            }
        }
        if let Some(mc) = conflict_marker {
            push_viol_target(
                &mut rep.erc_errors,
                Severity::Error,
                ViolationKind::ErcPowerConflict,
                None,
                None,
                format_args!(
                    "net '{}' shorts conflicting global/power labels ({})",
                    net.name, mc.value
                ),
                Some("separate shorted global/power symbols onto distinct nets"),
                Some(&mc.refdes),
                None,
                Some(&net.name),
            );
        }
        if pwr_out_comps.len() > 1 && !is_gnd {
            let (r, p) = first_pwr_out.unzip();
            push_viol_target(
                &mut rep.erc_errors,
                Severity::Error,
                ViolationKind::ErcPowerConflict,
                None,
                None,
                format_args!(
                    "net '{}' shorts multiple power outputs: {:?}",
                    net.name, pwr_out_comps
                ),
                None,
                r,
                p,
                Some(&net.name),
            );
        }
        if out_pins.len() > 1 {
            let (r, p) = first_out_pin.unzip();
            push_viol_target(
                &mut rep.erc_errors,
                Severity::Error,
                ViolationKind::ErcPowerConflict,
                None,
                None,
                format_args!("net '{}' shorts multiple output pins: {:?}", net.name, out_pins),
                Some("avoid tying two logic Out pins onto the same net"),
                r,
                p,
                Some(&net.name),
            );
        }
        if !out_pins.is_empty() && (is_gnd || is_power_rail_net(net)) {
            let (r, p) = first_out_pin.unzip();
            push_viol_target(
                &mut rep.erc_errors,
                Severity::Error,
                ViolationKind::ErcPowerConflict,
                None,
                None,
                format_args!(
                    "net '{}' shorts output pin(s) {:?} directly to {}",
                    net.name,
                    out_pins,
                    if is_gnd { "GND" } else { "power rail" }
                ),
                Some("never tie a logic Out pin directly to GND or a power rail"),
                r,
                p,
                Some(&net.name),
            );
        }
        if first_pwr_in.is_some() && pwr_out_comps.is_empty() && !net.power_source && !is_gnd {
            let (r, p) = first_pwr_in.unzip();
            let hint = format!("add `| power_source()` on net(\"{}\", ...)", net.name);
            push_viol_target(
                &mut rep.erc_errors,
                Severity::Error,
                ViolationKind::ErcMissingPowerSource,
                None,
                None,
                format_args!("power net '{}' has pwr_in pins but no power_source()", net.name),
                Some(&hint),
                r,
                p,
                Some(&net.name),
            );
        }
        // Undriven PinType::In warning: no Out/Bidir/PwrOut driver, no connector, and no pull/series
        // resistor to power/GND or a driven net.
        if let Some((ir, ip)) = first_in_pin {
            if !has_in_driver && !has_connector && !is_gnd && !is_power_rail_net(net) {
                let has_pull_or_series = net.pads.iter().any(|pr| {
                    let Some(rc) = state.components.get(&pr.refdes) else {
                        return false;
                    };
                    let is_r = rc.footprint_name.starts_with("RES_")
                        || rc.footprint_name.starts_with("R_")
                        || (rc.refdes.starts_with('R')
                            && rc.pads.iter().filter(|p| p.has_copper()).count() == 2);
                    if !is_r {
                        return false;
                    }
                    rc.pads.iter().any(|op| {
                        op.id != pr.pad_id
                            && op.has_copper()
                            && state.pad_net(&rc.refdes, &op.id).is_some_and(|oname| {
                                oname != net.name.as_str()
                                    && (BoardState::is_ground_net_name(oname)
                                        || state.nets.get(oname).is_some_and(|onet| {
                                            is_power_rail_net(onet)
                                                || onet.pads.iter().any(|opr| {
                                                    state.resolve_pad(opr).is_some_and(
                                                        |(oc, opad, _)| {
                                                            matches!(
                                                                opad.pin_type,
                                                                PinType::Out
                                                                    | PinType::Bidir
                                                                    | PinType::PwrOut
                                                            ) || oc.refdes.starts_with('J')
                                                        },
                                                    )
                                                })
                                        }))
                            })
                    })
                });
                if !has_pull_or_series {
                    let pos = if has_outline {
                        state
                            .resolve_pad(&tracera_core::PadRef::new(ir, ip))
                            .map(|(_, _, p)| p)
                    } else {
                        None
                    };
                    push_viol_target(
                        &mut rep.lint_warnings,
                        Severity::Warning,
                        ViolationKind::ErcUnconnectedPin,
                        None,
                        pos,
                        format_args!(
                            "input pin {}.{} on net '{}' has no driver (Out/Bidir/PwrOut), connector, or pull resistor",
                            ir, ip, net.name
                        ),
                        Some("connect a driver, connector, or pull-up/pull-down resistor to power/GND"),
                        Some(ir),
                        Some(ip),
                        Some(&net.name),
                    );
                }
            }
        }
    }

    // 1b. Internal package short check: pads in the same `comp.internal_groups` entry
    //     are electrically shorted inside the package and MUST NOT be wired to different nets.
    for comp in state.components.values() {
        if comp.internal_groups.is_empty() {
            continue;
        }
        for group in &comp.internal_groups {
            let mut first: Option<(&str, &str)> = None;
            let mut reported_nets: Vec<&str> = Vec::new();
            for pad_id in group {
                let key = (comp.refdes.as_str(), pad_id.as_str());
                let Ok(idx) = pad_to_net.binary_search_by_key(&key, |e| e.0) else {
                    continue;
                };
                let net_name = pad_to_net[idx].1;
                match first {
                    None => first = Some((pad_id.as_str(), net_name)),
                    Some((first_pad, first_net)) if net_name != first_net => {
                        if reported_nets.contains(&net_name) {
                            continue;
                        }
                        reported_nets.push(net_name);
                        let pos = if has_outline {
                            comp.pads
                                .iter()
                                .find(|p| p.id == *pad_id)
                                .or_else(|| comp.pads.iter().find(|p| p.id == first_pad))
                                .map(|p| comp.pad_world_pos(p))
                        } else {
                            None
                        };
                        push_viol_target(
                            &mut rep.erc_errors,
                            Severity::Error,
                            ViolationKind::ErcShort,
                            if has_outline { Some(comp.side) } else { None },
                            pos,
                            format_args!(
                                "internal short through {} ({}): pads {} and {} are internally connected inside the package, but wired to different nets '{}' and '{}'",
                                comp.refdes, comp.footprint_name, first_pad, pad_id, first_net, net_name
                            ),
                            Some("wire internally connected pads to the same net or move the conflicting signal to a separate pin"),
                            Some(&comp.refdes),
                            Some(pad_id),
                            Some(net_name),
                        );
                    }
                    _ => {}
                }
            }
        }
    }

    // 2. Unconnected non-NC copper pads
    for comp in state.components.values() {
        for pad in &comp.pads {
            if !pad.has_copper() || pad.pin_type == PinType::Nc || comp.nc_pads.contains(&pad.id) {
                continue;
            }
            let key = (comp.refdes.as_str(), pad.id.as_str());
            if pad_to_net.binary_search_by_key(&key, |e| e.0).is_err() {
                let alias = comp
                    .pin_aliases
                    .iter()
                    .find(|(_, ids)| ids.iter().any(|id| id == &pad.id))
                    .map(|(a, _)| a.as_str());
                let is_two_pin = comp.pads.len() == 2;
                let is_pwr_or_ctrl = matches!(pad.pin_type, PinType::PwrIn | PinType::PwrOut)
                    || is_power_or_ground_pin_name(&pad.id)
                    || is_critical_control_pin_name(&pad.id)
                    || comp.pin_aliases.iter().any(|(a, ids)| {
                        ids.iter().any(|id| id == &pad.id)
                            && (is_power_or_ground_pin_name(a) || is_critical_control_pin_name(a))
                    });
                let hint = if is_two_pin {
                    format!(
                        "wire {}.{} via net_add(\"<NET>\", [{}.{}])",
                        comp.refdes, pad.id, comp.refdes, pad.id
                    )
                } else if is_pwr_or_ctrl {
                    format!(
                        "connect {}.{} to a power/ground/control net",
                        comp.refdes, pad.id
                    )
                } else {
                    format!(
                        "connect {}.{} to a net or add `| unused_nc()` or `| nc(\"{}\")`",
                        comp.refdes, pad.id, pad.id
                    )
                };
                let msg_alias = match alias {
                    Some(a) if a != pad.id => format!(" [{}]", a),
                    _ => String::new(),
                };
                if is_two_pin {
                    push_viol_target(
                        &mut rep.erc_errors,
                        Severity::Error,
                        ViolationKind::ErcUnconnectedPin,
                        if has_outline { Some(comp.side) } else { None },
                        if has_outline {
                            Some(comp.pad_world_pos(pad))
                        } else {
                            None
                        },
                        format_args!(
                            "unconnected pin {}.{}{} (wire via net_add(...) to connect)",
                            comp.refdes, pad.id, msg_alias
                        ),
                        Some(&hint),
                        Some(&comp.refdes),
                        Some(&pad.id),
                        None,
                    );
                } else if is_pwr_or_ctrl {
                    push_viol_target(
                        &mut rep.erc_errors,
                        Severity::Error,
                        ViolationKind::ErcUnconnectedPin,
                        if has_outline { Some(comp.side) } else { None },
                        if has_outline {
                            Some(comp.pad_world_pos(pad))
                        } else {
                            None
                        },
                        format_args!(
                            "unconnected pin {}.{}{} (connect {}.{} to a power/ground/control net)",
                            comp.refdes, pad.id, msg_alias, comp.refdes, pad.id
                        ),
                        Some(&hint),
                        Some(&comp.refdes),
                        Some(&pad.id),
                        None,
                    );
                } else {
                    push_viol_target(
                        &mut rep.erc_errors,
                        Severity::Error,
                        ViolationKind::ErcUnconnectedPin,
                        if has_outline { Some(comp.side) } else { None },
                        if has_outline {
                            Some(comp.pad_world_pos(pad))
                        } else {
                            None
                        },
                        format_args!(
                            "unconnected pin {}.{}{} (add | unused_nc() or | nc(\"{}\"))",
                            comp.refdes, pad.id, msg_alias, pad.id
                        ),
                        Some(&hint),
                        Some(&comp.refdes),
                        Some(&pad.id),
                        None,
                    );
                }
            }
        }
    }
}

fn run_drc(state: &BoardState, rep: &mut VerifyReport) {
    let outline = state.outline.as_ref().unwrap();
    let rules = &state.rules;
    let board_bb = outline.bbox();
    let lc = state.layer_count();
    let all_layer_mask: u8 = u8::MAX >> (8 - lc.clamp(2, 8));

    let mut items: Vec<CopperItem> = Vec::new();
    let mut drills: Vec<DrillItem> = Vec::new();

    // 1. Collect pads & drills (using shared pad_slot_capsule)
    for (ci, comp) in state.components.values().enumerate() {
        for pad in &comp.pads {
            let pos = comp.pad_world_pos(pad);
            let net = state
                .pad_net(&comp.refdes, &pad.id)
                .unwrap_or("")
                .to_string();
            let label = format!("{}.{}", comp.refdes, pad.id);
            let clr = if net.is_empty() {
                rules.min_clearance_nm
            } else {
                state.net_clearance(&net)
            };

            let mut drill_idx = None;
            if pad.hole_type == HoleType::Pth && pad.drill_nm <= 0 {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcDrillSize,
                    None,
                    Some(pos),
                    format_args!(
                        "PTH pad {} has non-positive drill {}mm",
                        label,
                        NmMm(pad.drill_nm, 3)
                    ),
                    Some("set a positive drill diameter on thru_hole pad"),
                );
            }
            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                if let Some((sx, sy)) = pad.slot_nm {
                    let minor = sx.min(sy);
                    if minor < rules.min_slot_width_nm {
                        push_viol(
                            &mut rep.drc_errors,
                            Severity::Error,
                            ViolationKind::DrcDrillSize,
                            None,
                            Some(pos),
                            format_args!(
                                "slot width {}mm on {} < min {}mm",
                                NmMm(minor, 3),
                                label,
                                NmMm(rules.min_slot_width_nm, 3)
                            ),
                            None,
                        );
                    }
                    if pad.hole_type == HoleType::Pth {
                        // Longitudinal + transverse slot annular ring
                        let ann_x = (pad.size.0 - sx) / 2;
                        let ann_y = (pad.size.1 - sy) / 2;
                        let annular = ann_x.min(ann_y);
                        if annular < rules.min_tht_annular_nm {
                            push_viol(
                                &mut rep.drc_errors,
                                Severity::Error,
                                ViolationKind::DrcAnnularRing,
                                None,
                                Some(pos),
                                format_args!(
                                    "slot annular ring {}mm on {} < min {}mm",
                                    NmMm(annular, 3),
                                    label,
                                    NmMm(rules.min_tht_annular_nm, 3)
                                ),
                                None,
                            );
                        }
                    }
                } else if pad.hole_type == HoleType::Pth {
                    let annular = (pad.size.0.min(pad.size.1) - pad.drill_nm) / 2;
                    if annular < rules.min_tht_annular_nm {
                        push_viol(
                            &mut rep.drc_errors,
                            Severity::Error,
                            ViolationKind::DrcAnnularRing,
                            None,
                            Some(pos),
                            format_args!(
                                "THT annular ring {}mm on {} < min {}mm",
                                NmMm(annular, 3),
                                label,
                                NmMm(rules.min_tht_annular_nm, 3)
                            ),
                            None,
                        );
                    }
                }
                drill_idx = Some(drills.len());
                drills.push(DrillItem {
                    p0,
                    p1,
                    dia_nm: dia,
                    net: net.clone(),
                    label: label.clone(),
                    is_npth: pad.hole_type == HoleType::Npth,
                    is_micro: false,
                    allow_edge_overhang: comp.allow_edge_overhang,
                    span: (1, lc),
                    layer_mask: all_layer_mask,
                    comp_ref: Some(comp.refdes.clone()),
                });
            }

            if pad.has_copper() {
                let rect = comp.pad_world_oriented(pad);
                let bbox = rect.bbox();
                // Match kicad.rs & router.rs optical fiducial contrast-ring clearance (pad.mask_expansion_nm)
                let mask_clr = pad
                    .mask_expansion_nm
                    .filter(|&m| m > rules.mask_expansion_nm)
                    .map(|m| m + rules.min_mask_bridge_nm + 50_000)
                    .unwrap_or(0);
                for &layer in state.active_layers() {
                    if pad.occupies_layer(layer, comp.side) {
                        let pad_clr = if layer.is_outer() {
                            clr.max(mask_clr)
                        } else {
                            clr
                        };
                        push_copper(
                            &mut items,
                            layer,
                            &net,
                            format_args!("{}", label),
                            bbox,
                            CopperGeom::Pad(rect),
                            true,
                            pad.fine_pitch,
                            Some(ci),
                            comp.allow_edge_overhang,
                            pad_clr,
                            drill_idx,
                        );
                    }
                }
            }
        }
    }

    // 2. Collect tracks & check min width (fab min_trace_nm + net class / IPC-2152 width)
    let copper_oz = outline.copper_oz;
    const NECKDOWN_RADIUS_NM: i64 = 2_500_000;
    const NECKDOWN_RADIUS_SQ: i128 = (NECKDOWN_RADIUS_NM as i128) * (NECKDOWN_RADIUS_NM as i128);
    for (ti, trk) in state.tracks.iter().enumerate() {
        if trk.width_nm < rules.min_trace_nm {
            push_viol(
                &mut rep.drc_errors,
                Severity::Error,
                ViolationKind::DrcTraceWidth,
                Some(trk.layer),
                Some(Pt::new((trk.a.x + trk.b.x) / 2, (trk.a.y + trk.b.y) / 2)),
                format_args!(
                    "track width {}mm on '{}' < min {}mm",
                    NmMm(trk.width_nm, 3),
                    trk.net,
                    NmMm(rules.min_trace_nm, 3)
                ),
                None,
            );
        } else if let Some(net) = state.nets.get(&trk.net) {
            let cur_ma = net.class.current_ma.unwrap_or(0);
            let ipc_w = if cur_ma > 0 {
                ipc2152_width_nm(cur_ma as f64 / 1000.0, copper_oz, 10.0).unwrap_or(0)
            } else {
                0
            };
            let req_w = net.class.width_nm.unwrap_or(0).max(ipc_w);
            if req_w > 0 && trk.width_nm < req_w {
                // Allow short fine-pitch pad entry/exit neck-down (<= 2.5mm segment within 2.5mm
                // of a fine-pitch pad or pad narrower than req_w on the same net).
                let seg_len_sq = dist_sq128(trk.a, trk.b);
                let is_fine_neckdown = seg_len_sq <= NECKDOWN_RADIUS_SQ
                    && net.pads.iter().any(|pr| {
                        state.resolve_pad(pr).is_some_and(|(comp, pad, ppos)| {
                            pad.has_copper()
                                && pad.occupies_layer(trk.layer, comp.side)
                                && (pad.fine_pitch || pad.size.0.min(pad.size.1) < req_w)
                                && (dist_sq128(trk.a, ppos) <= NECKDOWN_RADIUS_SQ
                                    || dist_sq128(trk.b, ppos) <= NECKDOWN_RADIUS_SQ)
                        })
                    });
                if !is_fine_neckdown {
                    push_viol_target(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcTraceWidth,
                        Some(trk.layer),
                        Some(Pt::new((trk.a.x + trk.b.x) / 2, (trk.a.y + trk.b.y) / 2)),
                        format_args!(
                            "track width {}mm on net '{}' is narrower than net class minimum {}mm (I={}mA)",
                            NmMm(trk.width_nm, 3),
                            trk.net,
                            NmMm(req_w, 3),
                            cur_ma
                        ),
                        Some("widen trace to meet net class / IPC-2152 minimum width"),
                        None,
                        None,
                        Some(&trk.net),
                    );
                }
            }
        }
        let hw = trk.width_nm / 2;
        let bbox = RectNm::new(
            trk.a.x.min(trk.b.x) - hw,
            trk.a.y.min(trk.b.y) - hw,
            trk.a.x.max(trk.b.x) + hw,
            trk.a.y.max(trk.b.y) + hw,
        );
        push_copper(
            &mut items,
            trk.layer,
            &trk.net,
            format_args!("trk#{}({})", ti, trk.net),
            bbox,
            CopperGeom::Segment {
                a: trk.a,
                b: trk.b,
                half_w: hw,
            },
            false,
            false,
            None,
            false,
            state.net_clearance(&trk.net),
            None,
        );
    }

    // 3. Collect vias & check drill/annular/microvia aspect ratio
    let all_vias = state.all_vias();
    for (vi, v) in all_vias.iter().enumerate() {
        let is_micro = v.kind == ViaKind::Micro;
        let (min_drill, min_od, min_ann) = if is_micro {
            (
                rules.min_microvia_drill_nm,
                rules.min_microvia_od_nm,
                rules.min_microvia_annular_nm,
            )
        } else {
            (
                rules.min_via_drill_nm,
                rules.min_via_od_nm,
                rules.min_via_annular_nm,
            )
        };
        if v.drill_nm < min_drill {
            push_viol(
                &mut rep.drc_errors,
                Severity::Error,
                ViolationKind::DrcDrillSize,
                None,
                Some(v.pos),
                format_args!(
                    "{}via drill {}mm < min {}mm",
                    if is_micro { "micro" } else { "" },
                    NmMm(v.drill_nm, 3),
                    NmMm(min_drill, 3)
                ),
                None,
            );
        }
        let annular = (v.outer_dia_nm - v.drill_nm) / 2;
        if annular < min_ann || v.outer_dia_nm < min_od {
            push_viol(
                &mut rep.drc_errors,
                Severity::Error,
                ViolationKind::DrcAnnularRing,
                None,
                Some(v.pos),
                format_args!(
                    "{}via OD/annular {}mm/{}mm < min {}mm/{}mm",
                    if is_micro { "micro" } else { "" },
                    NmMm(v.outer_dia_nm, 3),
                    NmMm(annular, 3),
                    NmMm(min_od, 3),
                    NmMm(min_ann, 3)
                ),
                None,
            );
        }
        // Validate layer spans for ALL via kinds (Through, Blind, Buried, Micro)
        {
            let p_start = v.start_layer.phys_pos(lc);
            let p_end = v.end_layer.phys_pos(lc);
            let (lo, hi) = if p_start <= p_end {
                (p_start, p_end)
            } else {
                (p_end, p_start)
            };
            let out_of_bounds =
                v.start_layer.idx() >= lc as usize || v.end_layer.idx() >= lc as usize;
            let span_err: Option<&str> = if out_of_bounds {
                Some("references inactive copper layer outside board stackup")
            } else if lo >= hi {
                Some("zero-length via span (start and end layer are identical)")
            } else {
                match v.kind {
                    ViaKind::Through => {
                        if lo != 1 || hi != lc {
                            Some("through via must span outer layers Top<->Bottom")
                        } else {
                            None
                        }
                    }
                    ViaKind::Blind => {
                        if !((lo == 1) ^ (hi == lc)) {
                            Some("blind via must touch exactly one outer layer")
                        } else {
                            None
                        }
                    }
                    ViaKind::Buried => {
                        if lo <= 1 || hi >= lc {
                            Some("buried via must connect inner layers only (not outer layers)")
                        } else {
                            None
                        }
                    }
                    ViaKind::Micro => {
                        if hi - lo != 1 {
                            Some("must connect adjacent active copper layers (|ΔL| == 1)")
                        } else {
                            None
                        }
                    }
                }
            };
            if let Some(reason) = span_err {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    if is_micro {
                        ViolationKind::DrcMicroviaAspect
                    } else {
                        ViolationKind::DrcDrillSize
                    },
                    None,
                    Some(v.pos),
                    format_args!(
                        "{}via#{} span {}->{} invalid: {}",
                        if is_micro { "micro" } else { "" },
                        vi,
                        v.start_layer.kicad_name(),
                        v.end_layer.kicad_name(),
                        reason
                    ),
                    None,
                );
            } else if is_micro {
                let diel_nm = outline
                    .stackup
                    .span_dielectric_nm(v.start_layer, v.end_layer, lc);
                let lhs = (diel_nm as i128) * 100;
                let rhs = (v.drill_nm.max(0) as i128) * (rules.max_microvia_aspect_pct as i128);
                if lhs > rhs {
                    let ratio_pct = if v.drill_nm > 0 {
                        (lhs / (v.drill_nm as i128)) as i64
                    } else {
                        9999
                    };
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcMicroviaAspect,
                        None,
                        Some(v.pos),
                        format_args!(
                            "microvia#{} dielectric aspect ratio {}% (dielectric {}mm / drill {}mm) > max {}%",
                            vi,
                            ratio_pct,
                            NmMm(diel_nm, 3),
                            NmMm(v.drill_nm, 3),
                            rules.max_microvia_aspect_pct
                        ),
                        Some(
                            "increase microvia drill diameter or use thinner outer prepreg stackup (e.g. 3313)",
                        ),
                    );
                }
            }
        }
        let drill_idx = drills.len();
        drills.push(DrillItem {
            p0: v.pos,
            p1: v.pos,
            dia_nm: v.drill_nm,
            net: v.net.clone(),
            label: format!("via#{}", vi),
            is_npth: false,
            is_micro,
            allow_edge_overhang: false,
            span: v.span_range(lc),
            layer_mask: v.layer_mask(lc),
            comp_ref: None,
        });
        let r = v.outer_dia_nm / 2;
        let bbox = RectNm::new(v.pos.x - r, v.pos.y - r, v.pos.x + r, v.pos.y + r);
        let clr = state.net_clearance(&v.net);
        for &layer in state.active_layers() {
            if !v.spans_layer(layer, lc) {
                continue;
            }
            push_copper(
                &mut items,
                layer,
                &v.net,
                format_args!("via#{}({})", vi, v.net),
                bbox,
                CopperGeom::Circle { center: v.pos, r },
                false,
                false,
                None,
                false,
                clr,
                Some(drill_idx),
            );
        }
    }

    // 3b. Collect pour thermal spokes & materialized teardrops into `items`
    for (pi, pour) in state.pours.iter().enumerate() {
        for (si, sp) in pour.spokes.iter().enumerate() {
            let hw = sp.width_nm / 2;
            let bbox = RectNm::new(
                sp.a.x.min(sp.b.x) - hw,
                sp.a.y.min(sp.b.y) - hw,
                sp.a.x.max(sp.b.x) + hw,
                sp.a.y.max(sp.b.y) + hw,
            );
            push_copper(
                &mut items,
                sp.layer,
                &sp.net,
                format_args!("spoke#{}.{}({})", pi, si, sp.net),
                bbox,
                CopperGeom::Segment {
                    a: sp.a,
                    b: sp.b,
                    half_w: hw,
                },
                false,
                false,
                None,
                false,
                state.net_clearance(&sp.net),
                None,
            );
        }
    }
    for (ti, td) in state.teardrops.iter().enumerate() {
        let bbox = polygon_bbox(&td.poly);
        push_copper(
            &mut items,
            td.layer,
            &td.net,
            format_args!("teardrop#{}({})", ti, td.net),
            bbox,
            CopperGeom::Poly(td.poly),
            false,
            false,
            None,
            false,
            state.net_clearance(&td.net),
            None,
        );
    }

    // 4. Pairwise foreign-net copper clearance via per-layer deterministic SpatialHashes
    let max_clr = items
        .iter()
        .map(|i| i.clearance_nm)
        .max()
        .unwrap_or(rules.min_clearance_nm)
        .max(rules.min_clearance_nm);

    let n_layers = state.layer_count() as usize;
    let mut grids: Vec<SpatialHash> = (0..n_layers)
        .map(|_| SpatialHash::new(board_bb, DEFAULT_CELL_NM))
        .collect();
    for (idx, it) in items.iter().enumerate() {
        let li = it.layer.idx();
        if li < n_layers {
            grids[li].insert(idx as u32, it.bbox);
        }
    }
    let mut candidates = Vec::new();
    let mut epochs = Vec::new();
    let mut ep = 0u32;

    for i in 0..items.len() {
        let a = &items[i];
        let li = a.layer.idx();
        if li >= n_layers {
            continue;
        }
        // Asymmetric HV clearance fix: expand by max(a.clearance_nm, max_clr) so j > i HV nets are NEVER missed!
        let search = a.bbox.expand(a.clearance_nm.max(max_clr) + 100_000);
        grids[li].query(search, &mut candidates, &mut epochs, &mut ep);
        for &j_u32 in &candidates {
            let j = j_u32 as usize;
            if j <= i {
                continue;
            }
            let b = &items[j];
            if a.layer != b.layer {
                continue;
            }
            if !a.net.is_empty() && a.net == b.net {
                continue;
            }
            let mut req = a
                .clearance_nm
                .max(b.clearance_nm)
                .max(rules.min_clearance_nm);
            // Same-footprint pad-to-pad: NEVER skip shorts or sub-fab copper gaps!
            // Fine-pitch standard packages (>= 0.10 mm gap) are permitted on coarser 2L presets,
            // while non-fine-pitch pads enforce rules.min_clearance_nm and HV net classes enforce full HV clearance.
            let mut same_fp_hv = false;
            if a.is_pad && b.is_pad && a.comp_idx.is_some() && a.comp_idx == b.comp_idx {
                if req <= rules.min_clearance_nm {
                    if a.is_fine_pitch && b.is_fine_pitch {
                        req = rules.min_clearance_nm.min(100_000);
                    }
                } else {
                    same_fp_hv = true;
                }
            }
            if !a.bbox.expand(req).intersects(&b.bbox) {
                continue;
            }
            let d = copper_dist_nm(&a.geom, &b.geom);
            if d < req {
                let p1 = geom_center(&a.geom);
                let p2 = geom_center(&b.geom);
                let mid = Pt::new((p1.x + p2.x) / 2, (p1.y + p2.y) / 2);
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcClearance,
                    Some(a.layer),
                    Some(mid),
                    format_args!(
                        "clearance {}mm < {}mm between {} and {}",
                        NmMm(d, 3),
                        NmMm(req, 3),
                        a.label,
                        b.label
                    ),
                    if same_fp_hv {
                        Some("HV net class exceeds same-footprint pad spacing; use a wider-pitch package or separate HV pins with NC pins / routed slot")
                    } else {
                        None
                    },
                );
                if rep.drc_errors.len() >= MAX_DRC_COLLECTED {
                    return;
                }
            }
        }
    }

    // 5. Copper-to-board-edge, cutouts, hole-to-edge & out-of-board checks
    let n_edge = outline.outer.len();
    let is_simple_rect = outline.cutouts.is_empty()
        && outline.corner_radius_nm == 0
        && n_edge == 4
        && outline.outer.iter().all(|p| {
            (p.x == board_bb.min_x || p.x == board_bb.max_x)
                && (p.y == board_bb.min_y || p.y == board_bb.max_y)
        });
    if n_edge >= 3 {
        // 5a. Cutout web thickness (>= 0.50 mm to board edge and between cutouts)
        const MIN_CUTOUT_WEB_NM: i64 = 500_000;
        let ring_pair_min_d = |r1: &[Pt], r2: &[Pt]| -> i64 {
            let mut best = i64::MAX;
            for i in 0..r1.len() {
                let seg = CopperGeom::Segment {
                    a: r1[i],
                    b: r1[(i + 1) % r1.len()],
                    half_w: 0,
                };
                geom_to_ring_dist_nm(&seg, r2, &mut best);
                if best == 0 {
                    return 0;
                }
            }
            best
        };
        for (ci, cut) in outline.cutouts.iter().enumerate() {
            if cut.len() < 3 {
                continue;
            }
            let out_of_board = cut.iter().any(|&p| !point_in_polygon(p, &outline.outer));
            let web_d = if out_of_board {
                0
            } else {
                ring_pair_min_d(cut, &outline.outer)
            };
            if out_of_board || web_d < MIN_CUTOUT_WEB_NM {
                let cbb = polygon_bbox(cut);
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcEdgeClearance,
                    None,
                    Some(cbb.center()),
                    format_args!(
                        "cutout#{} web thickness {}mm < {}mm to board edge",
                        ci,
                        NmMm(web_d, 3),
                        NmMm(MIN_CUTOUT_WEB_NM, 3)
                    ),
                    Some("inset cutout at least 0.50 mm inside board outline"),
                );
            }
            for (cj, cut2) in outline.cutouts.iter().enumerate().skip(ci + 1) {
                if cut2.len() < 3 {
                    continue;
                }
                let d = ring_pair_min_d(cut, cut2);
                if d < MIN_CUTOUT_WEB_NM {
                    let cbb = polygon_bbox(cut);
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcEdgeClearance,
                        None,
                        Some(cbb.center()),
                        format_args!(
                            "cutout#{} to cutout#{} web thickness {}mm < {}mm",
                            ci,
                            cj,
                            NmMm(d, 3),
                            NmMm(MIN_CUTOUT_WEB_NM, 3)
                        ),
                        Some("separate cutouts by at least 0.50 mm"),
                    );
                }
            }
        }

        for it in &items {
            let req = if let Some(net) = state.nets.get(&it.net) {
                let v_mv = net.class.voltage_mv.unwrap_or(0);
                if v_mv >= 60_000 {
                    let clr = net.class.clearance_nm.unwrap_or_else(|| {
                        tracera_core::ipc2221_clearance_nm(
                            v_mv as f64 / 1000.0,
                            net.class.voltage_coated_warn_v.is_some(),
                        )
                        .unwrap_or(0)
                    });
                    rules.min_copper_to_edge_nm.max(clr)
                } else {
                    rules.min_copper_to_edge_nm
                }
            } else {
                rules.min_copper_to_edge_nm
            };
            if it.allow_edge_overhang {
                // Overhanging edge connectors (e.g., USB-C) may overhang silk/body/courtyard past
                // the outer edge and relax copper-to-edge clearance, but copper itself must NEVER
                // hang off / cross `outline.outer`, and internal cutouts are NEVER exempted!
                let c = geom_center(&it.geom);
                let mut min_outer_d = i64::MAX;
                geom_to_ring_dist_nm(&it.geom, &outline.outer, &mut min_outer_d);
                if !point_in_polygon(c, &outline.outer) || min_outer_d == 0 {
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcEdgeClearance,
                        Some(it.layer),
                        Some(c),
                        format_args!(
                            "{} lies outside or crosses board outline (remove | rot(...) on edge() connector)",
                            it.label
                        ),
                        Some("keep copper strictly inside board outline; edge() auto-orients overhanging connectors"),
                    );
                } else if outline.cutouts.iter().any(|cut| point_in_polygon(c, cut)) {
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcEdgeClearance,
                        Some(it.layer),
                        Some(c),
                        format_args!("{} lies inside a board cutout", it.label),
                        Some("move copper clear of board cutouts"),
                    );
                } else if !outline.cutouts.is_empty() {
                    let mut min_cut_d = i64::MAX;
                    for cut in &outline.cutouts {
                        geom_to_ring_dist_nm(&it.geom, cut, &mut min_cut_d);
                    }
                    if min_cut_d < req {
                        push_viol(
                            &mut rep.drc_errors,
                            Severity::Error,
                            ViolationKind::DrcEdgeClearance,
                            Some(it.layer),
                            Some(c),
                            format_args!(
                                "cutout clearance {}mm < {}mm on {}",
                                NmMm(min_cut_d, 3),
                                NmMm(req, 3),
                                it.label
                            ),
                            Some("move copper clear of board cutouts"),
                        );
                    }
                }
                continue;
            }
            if is_simple_rect
                && it.bbox.min_x >= board_bb.min_x + req
                && it.bbox.max_x <= board_bb.max_x - req
                && it.bbox.min_y >= board_bb.min_y + req
                && it.bbox.max_y <= board_bb.max_y - req
            {
                continue;
            }
            let c = geom_center(&it.geom);
            let outside_outer = !point_in_polygon(c, &outline.outer);
            let inside_cutout = outline.cutouts.iter().any(|cut| point_in_polygon(c, cut));
            if outside_outer || inside_cutout {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcEdgeClearance,
                    Some(it.layer),
                    Some(c),
                    format_args!("{} lies outside board outline or inside a cutout", it.label),
                    Some("move copper inside board outline and clear of cutouts"),
                );
                continue;
            }
            let mut min_edge_d = i64::MAX;
            geom_to_ring_dist_nm(&it.geom, &outline.outer, &mut min_edge_d);
            for cut in &outline.cutouts {
                geom_to_ring_dist_nm(&it.geom, cut, &mut min_edge_d);
            }
            if min_edge_d < req {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcEdgeClearance,
                    Some(it.layer),
                    Some(c),
                    format_args!(
                        "edge clearance {}mm < {}mm on {}",
                        NmMm(min_edge_d, 3),
                        NmMm(req, 3),
                        it.label
                    ),
                    None,
                );
            }
        }

        // 5b. Hole / drill-to-board-edge clearance (NPTH mounting holes, PTH drills, vias)
        let req_hole_edge = rules.min_copper_to_edge_nm;
        for drill in &drills {
            let dr = drill.dia_nm / 2;
            let c = Pt::new((drill.p0.x + drill.p1.x) / 2, (drill.p0.y + drill.p1.y) / 2);
            let dbb = RectNm::new(
                drill.p0.x.min(drill.p1.x) - dr,
                drill.p0.y.min(drill.p1.y) - dr,
                drill.p0.x.max(drill.p1.x) + dr,
                drill.p0.y.max(drill.p1.y) + dr,
            );
            if is_simple_rect
                && dbb.min_x >= board_bb.min_x + req_hole_edge
                && dbb.max_x <= board_bb.max_x - req_hole_edge
                && dbb.min_y >= board_bb.min_y + req_hole_edge
                && dbb.max_y <= board_bb.max_y - req_hole_edge
            {
                continue;
            }
            let outside_outer = !point_in_polygon(drill.p0, &outline.outer)
                || !point_in_polygon(drill.p1, &outline.outer)
                || !point_in_polygon(c, &outline.outer);
            let inside_cutout = outline.cutouts.iter().any(|cut| {
                point_in_polygon(drill.p0, cut)
                    || point_in_polygon(drill.p1, cut)
                    || point_in_polygon(c, cut)
            });
            if outside_outer || inside_cutout {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcEdgeClearance,
                    None,
                    Some(c),
                    format_args!(
                        "hole {} lies outside board outline or inside a cutout",
                        drill.label
                    ),
                    Some("move hole inside board outline and clear of cutouts"),
                );
                continue;
            }
            let drill_geom = CopperGeom::Segment {
                a: drill.p0,
                b: drill.p1,
                half_w: dr,
            };
            let mut min_outer_d = i64::MAX;
            geom_to_ring_dist_nm(&drill_geom, &outline.outer, &mut min_outer_d);
            let req_outer = if drill.allow_edge_overhang && !drill.is_npth {
                1 // Allow overhanging connectors' inset PTH drills, NEVER NPTH or drill breakout (0 mm)!
            } else {
                req_hole_edge
            };
            if min_outer_d < req_outer {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcEdgeClearance,
                    None,
                    Some(c),
                    format_args!(
                        "hole-to-edge clearance {}mm < {}mm on {}",
                        NmMm(min_outer_d, 3),
                        NmMm(req_outer, 3),
                        drill.label
                    ),
                    Some("increase hole inset or reduce drill diameter so hole clears board edge"),
                );
            }
            if !outline.cutouts.is_empty() {
                let mut min_cut_d = i64::MAX;
                for cut in &outline.cutouts {
                    geom_to_ring_dist_nm(&drill_geom, cut, &mut min_cut_d);
                }
                if min_cut_d < req_hole_edge {
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcEdgeClearance,
                        None,
                        Some(c),
                        format_args!(
                            "hole-to-cutout clearance {}mm < {}mm on {}",
                            NmMm(min_cut_d, 3),
                            NmMm(req_hole_edge, 3),
                            drill.label
                        ),
                        Some("increase hole inset clear of board cutouts"),
                    );
                }
            }
        }

        // 5c. Copper pours vs board outer outline & cutouts (10 um rounding slack on generated pours)
        let req_pour_edge = (rules.min_copper_to_edge_nm - 10_000).max(0);
        for pour in state.pours.iter() {
            for shape in &pour.shapes {
                let ring = &shape.outer;
                if ring.len() < 3 {
                    continue;
                }
                let sbb = polygon_bbox(ring);
                if is_simple_rect
                    && sbb.min_x >= board_bb.min_x + req_pour_edge
                    && sbb.max_x <= board_bb.max_x - req_pour_edge
                    && sbb.min_y >= board_bb.min_y + req_pour_edge
                    && sbb.max_y <= board_bb.max_y - req_pour_edge
                {
                    continue;
                }
                let bad_v = ring.iter().copied().find(|&p| {
                    !point_in_polygon(p, &outline.outer)
                        || outline.cutouts.iter().any(|cut| point_in_polygon(p, cut))
                });
                if let Some(p) = bad_v {
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcEdgeClearance,
                        Some(pour.layer),
                        Some(p),
                        format_args!(
                            "'{}' pour extends outside board outline or into a cutout",
                            pour.net
                        ),
                        Some("clip or rebuild pours inside board outline and clear of cutouts"),
                    );
                    continue;
                }
                let outer_d = ring_pair_min_d(ring, &outline.outer);
                if outer_d < req_pour_edge {
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcEdgeClearance,
                        Some(pour.layer),
                        Some(sbb.center()),
                        format_args!(
                            "pour edge clearance {}mm < {}mm on '{}' pour",
                            NmMm(outer_d, 3),
                            NmMm(rules.min_copper_to_edge_nm, 3),
                            pour.net
                        ),
                        Some("inset pour >= min_copper_to_edge from board outline"),
                    );
                    continue;
                }
                for cut in &outline.cutouts {
                    if cut.len() < 3 {
                        continue;
                    }
                    let cbb = polygon_bbox(cut);
                    if !sbb.expand(req_pour_edge).intersects(&cbb) {
                        continue;
                    }
                    if point_in_pour(cut[0], shape) {
                        push_viol(
                            &mut rep.drc_errors,
                            Severity::Error,
                            ViolationKind::DrcEdgeClearance,
                            Some(pour.layer),
                            Some(cbb.center()),
                            format_args!("'{}' pour covers a board cutout", pour.net),
                            Some("subtract board cutouts from copper pours"),
                        );
                        break;
                    }
                    let mut cut_d = ring_pair_min_d(ring, cut);
                    for hole in &shape.holes {
                        if hole.len() >= 3 && polygon_bbox(hole).expand(req_pour_edge).intersects(&cbb)
                        {
                            cut_d = cut_d.min(ring_pair_min_d(hole, cut));
                        }
                    }
                    if cut_d < req_pour_edge {
                        push_viol(
                            &mut rep.drc_errors,
                            Severity::Error,
                            ViolationKind::DrcEdgeClearance,
                            Some(pour.layer),
                            Some(cbb.center()),
                            format_args!(
                                "pour cutout clearance {}mm < {}mm on '{}' pour",
                                NmMm(cut_d, 3),
                                NmMm(rules.min_copper_to_edge_nm, 3),
                                pour.net
                            ),
                            Some("keep copper pours >= min_copper_to_edge clear of board cutouts"),
                        );
                        break;
                    }
                }
            }
        }
    }

    // 6a. Capsule drill-to-drill wall clearance (SpatialHash-indexed, span-aware + stacked/laser microvia policy)
    let drill_bbs: Vec<RectNm> = drills
        .iter()
        .map(|d| {
            let dr = d.dia_nm / 2;
            RectNm::new(
                d.p0.x.min(d.p1.x) - dr,
                d.p0.y.min(d.p1.y) - dr,
                d.p0.x.max(d.p1.x) + dr,
                d.p0.y.max(d.p1.y) + dr,
            )
        })
        .collect();
    if drills.len() > 1 && rep.drc_errors.len() < MAX_DRC_COLLECTED {
        let mut drill_grid = SpatialHash::new(board_bb, DEFAULT_CELL_NM);
        for (idx, &bb) in drill_bbs.iter().enumerate() {
            drill_grid.insert(idx as u32, bb);
        }
        let max_drill_wall = rules
            .min_drill_to_drill_diff_nm
            .max(rules.min_drill_to_drill_same_nm)
            .max(rules.min_microvia_drill_to_drill_nm)
            .max(1);
        'drill_pairs: for i in 0..drills.len() {
            if rep.drc_errors.len() >= MAX_DRC_COLLECTED {
                break;
            }
            let d1 = &drills[i];
            let search = drill_bbs[i].expand(max_drill_wall + 100_000);
            drill_grid.query(search, &mut candidates, &mut epochs, &mut ep);
            for &j_u32 in &candidates {
                let j = j_u32 as usize;
                if j <= i {
                    continue;
                }
                let d2 = &drills[j];
                let (a0, a1) = d1.span;
                let (b0, b1) = d2.span;
                let diel_overlap = a0 < b1 && b0 < a1;
                // Same-footprint component drills: allow verified datasheet spacing,
                // but NEVER skip overlapping or zero-wall drills (wall <= 0)!
                if d1.comp_ref.is_some() && d1.comp_ref == d2.comp_ref {
                    if diel_overlap && drill_bbs[i].intersects(&drill_bbs[j]) {
                        let center_d =
                            isqrt128(segment_to_segment_dist_sq(d1.p0, d1.p1, d2.p0, d2.p1));
                        let wall_raw = center_d - d1.dia_nm / 2 - d2.dia_nm / 2;
                        if wall_raw <= 0 {
                            let c1 =
                                Pt::new((d1.p0.x + d1.p1.x) / 2, (d1.p0.y + d1.p1.y) / 2);
                            let c2 =
                                Pt::new((d2.p0.x + d2.p1.x) / 2, (d2.p0.y + d2.p1.y) / 2);
                            push_viol(
                                &mut rep.drc_errors,
                                Severity::Error,
                                ViolationKind::DrcDrillToDrill,
                                None,
                                Some(Pt::new((c1.x + c2.x) / 2, (c1.y + c2.y) / 2)),
                                format_args!(
                                    "overlapping/zero-wall drills {} and {} (wall {}mm)",
                                    d1.label,
                                    d2.label,
                                    NmMm(wall_raw.max(0), 3)
                                ),
                                Some("separate overlapping component drills or merge into a single slot"),
                            );
                            if rep.drc_errors.len() >= MAX_DRC_COLLECTED {
                                break 'drill_pairs;
                            }
                        }
                    }
                    continue;
                }
                if !diel_overlap {
                    // Stacked microvia / blind+buried via policy: adjacent-span non-overlapping vias
                    // sharing a landing layer (a1 == b0 || b1 == a0)
                    if !rules.allow_stacked_microvias && (a1 == b0 || b1 == a0) {
                        let same_net =
                            !d1.net.is_empty() && d1.net == d2.net && !d1.is_npth && !d2.is_npth;
                        let req_stagger = if d1.is_micro && d2.is_micro {
                            rules.min_microvia_drill_to_drill_nm
                        } else if same_net {
                            rules.min_drill_to_drill_same_nm
                        } else {
                            rules.min_drill_to_drill_diff_nm
                        };
                        if !drill_bbs[i].expand(req_stagger).intersects(&drill_bbs[j]) {
                            continue;
                        }
                        let center_d =
                            isqrt128(segment_to_segment_dist_sq(d1.p0, d1.p1, d2.p0, d2.p1));
                        let req_center = d1.dia_nm / 2 + d2.dia_nm / 2 + req_stagger;
                        if center_d < req_center {
                            let c1 =
                                Pt::new((d1.p0.x + d1.p1.x) / 2, (d1.p0.y + d1.p1.y) / 2);
                            let c2 =
                                Pt::new((d2.p0.x + d2.p1.x) / 2, (d2.p0.y + d2.p1.y) / 2);
                            let wall_d = (center_d - d1.dia_nm / 2 - d2.dia_nm / 2).max(0);
                            push_viol(
                                &mut rep.drc_errors,
                                Severity::Error,
                                ViolationKind::DrcDrillToDrill,
                                None,
                                Some(Pt::new((c1.x + c2.x) / 2, (c1.y + c2.y) / 2)),
                                format_args!(
                                    "stacked {} {} and {} disallowed (wall {}mm < {}mm stagger clearance)",
                                    if d1.is_micro && d2.is_micro { "microvias" } else { "blind/buried vias" },
                                    d1.label,
                                    d2.label,
                                    NmMm(wall_d, 3),
                                    NmMm(req_stagger, 3)
                                ),
                                Some("stagger adjacent-layer vias or enable allow_stacked_microvias"),
                            );
                            if rep.drc_errors.len() >= MAX_DRC_COLLECTED {
                                break 'drill_pairs;
                            }
                        }
                    }
                    continue;
                }
                let same_net =
                    !d1.net.is_empty() && d1.net == d2.net && !d1.is_npth && !d2.is_npth;
                let req_wall = if d1.is_micro && d2.is_micro {
                    rules.min_microvia_drill_to_drill_nm
                } else if same_net {
                    rules.min_drill_to_drill_same_nm
                } else {
                    rules.min_drill_to_drill_diff_nm
                };
                if !drill_bbs[i].expand(req_wall).intersects(&drill_bbs[j]) {
                    continue;
                }
                let center_d = isqrt128(segment_to_segment_dist_sq(d1.p0, d1.p1, d2.p0, d2.p1));
                let wall_d = (center_d - d1.dia_nm / 2 - d2.dia_nm / 2).max(0);
                if wall_d < req_wall {
                    let c1 = Pt::new((d1.p0.x + d1.p1.x) / 2, (d1.p0.y + d1.p1.y) / 2);
                    let c2 = Pt::new((d2.p0.x + d2.p1.x) / 2, (d2.p0.y + d2.p1.y) / 2);
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcDrillToDrill,
                        None,
                        Some(Pt::new((c1.x + c2.x) / 2, (c1.y + c2.y) / 2)),
                        format_args!(
                            "drill-to-drill wall {}mm < {}mm between {} and {}",
                            NmMm(wall_d, 3),
                            NmMm(req_wall, 3),
                            d1.label,
                            d2.label
                        ),
                        None,
                    );
                    if rep.drc_errors.len() >= MAX_DRC_COLLECTED {
                        break 'drill_pairs;
                    }
                }
            }
        }
    }

    // 6b. NPTH-to-all-copper (0.30 mm) and PTH-drill-wall-to-foreign-copper (0.25 mm) on spanned layers ONLY
    for (di, drill) in drills.iter().enumerate() {
        if rep.drc_errors.len() >= MAX_DRC_COLLECTED {
            break;
        }
        let dr = drill.dia_nm / 2;
        let drill_geom = CopperGeom::Segment {
            a: drill.p0,
            b: drill.p1,
            half_w: dr,
        };
        let drill_bb = drill_bbs[di];
        let req = if drill.is_npth {
            rules.min_npth_to_copper_nm
        } else {
            rules.min_pth_to_copper_nm
        };
        let search = drill_bb.expand(req + 100_000);
        for (li, g) in grids.iter().enumerate() {
            if (drill.layer_mask & (1u8 << li)) == 0 {
                continue;
            }
            g.query(search, &mut candidates, &mut epochs, &mut ep);
            for &idx_u32 in &candidates {
                let it = &items[idx_u32 as usize];
                if !drill.is_npth {
                    if it.owner_drill_idx == Some(di) {
                        continue;
                    }
                    if !drill.net.is_empty() && drill.net == it.net {
                        continue;
                    }
                }
                if !drill_bb.expand(req).intersects(&it.bbox) {
                    continue;
                }
                let d = copper_dist_nm(&drill_geom, &it.geom);
                if d < req {
                    let c = Pt::new((drill.p0.x + drill.p1.x) / 2, (drill.p0.y + drill.p1.y) / 2);
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcClearance,
                        Some(it.layer),
                        Some(c),
                        format_args!(
                            "{} drill wall clearance {}mm < {}mm to {}",
                            drill.label,
                            NmMm(d, 3),
                            NmMm(req, 3),
                            it.label
                        ),
                        None,
                    );
                    if rep.drc_errors.len() >= MAX_DRC_COLLECTED {
                        return;
                    }
                }
            }
        }
        // Check drill wall against pours (NPTH vs ALL pours; PTH vs FOREIGN pours on spanned layers only)
        for pour in state.pours.iter() {
            if (drill.layer_mask & (1u8 << pour.layer.idx())) == 0 {
                continue;
            }
            if !drill.is_npth && !drill.net.is_empty() && drill.net == pour.net {
                continue;
            }
            let mut hit_d = i64::MAX;
            for shape in &pour.shapes {
                if !drill_bb.expand(req).intersects(&polygon_bbox(&shape.outer)) {
                    continue;
                }
                let d = geom_to_pour_dist_nm(&drill_geom, shape);
                if d < hit_d {
                    hit_d = d;
                }
            }
            if hit_d < req {
                let c = Pt::new((drill.p0.x + drill.p1.x) / 2, (drill.p0.y + drill.p1.y) / 2);
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcClearance,
                    Some(pour.layer),
                    Some(c),
                    format_args!(
                        "{} drill wall clearance {}mm < {}mm to '{}' pour",
                        drill.label,
                        NmMm(hit_d, 3),
                        NmMm(req, 3),
                        pour.net
                    ),
                    None,
                );
            }
        }
    }

    // 6c. Copper, pour & via keepouts
    let mut seen_via_keepouts: BTreeSet<(usize, usize, u8)> = BTreeSet::new();
    for (ki, k) in state.keepouts.iter().enumerate() {
        let kbb = k.shape.bbox();
        if k.block_copper {
            for it in &items {
                if !keepout_applies_to_layer(k.layers, it.layer) {
                    continue;
                }
                if !kbb.intersects(&it.bbox) {
                    continue;
                }
                if keepout_to_geom_dist_nm(&k.shape, &it.geom) == 0 {
                    if !it.is_pad {
                        if let Some(drill_idx) = it.owner_drill_idx {
                            if !seen_via_keepouts.insert((drill_idx, ki, 0)) {
                                continue;
                            }
                        }
                    }
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcClearance,
                        Some(it.layer),
                        Some(geom_center(&it.geom)),
                        format_args!("{} intrudes into copper keepout '{}'", it.label, k.label),
                        Some("reroute or move copper clear of keepout"),
                    );
                }
            }
        }
        if k.block_pour {
            // Inset keepout geometry by 1 um so flush boundary-touching KiCad pours pass while
            // any > 1 um intrusion into the pour keepout still fails.
            let kgeom_opt = match k.shape {
                KeepoutShape::Circle { center, radius_nm } => {
                    let r = radius_nm - 1_000;
                    (r > 0).then_some(CopperGeom::Circle { center, r })
                }
                KeepoutShape::Rect(r) => {
                    let w = r.width() - 2_000;
                    let h = r.height() - 2_000;
                    (w > 0 && h > 0).then(|| {
                        CopperGeom::Pad(OrientedRoundRect::new(r.center(), w, h, 0, 0))
                    })
                }
            };
            if let Some(kgeom) = kgeom_opt {
                for pour in state.pours.iter() {
                    if !keepout_applies_to_layer(k.layers, pour.layer) {
                        continue;
                    }
                    for shape in &pour.shapes {
                        if !kbb.intersects(&polygon_bbox(&shape.outer)) {
                            continue;
                        }
                        if geom_to_pour_dist_nm(&kgeom, shape) == 0 {
                            push_viol(
                                &mut rep.drc_errors,
                                Severity::Error,
                                ViolationKind::DrcClearance,
                                Some(pour.layer),
                                Some(kbb.center()),
                                format_args!("'{}' pour intrudes into copper keepout '{}'", pour.net, k.label),
                                Some("rebuild pours so keepout is subtracted"),
                            );
                            break;
                        }
                    }
                }
            }
        }
        if k.block_vias {
            let kmask = k.layers.layer_mask(lc);
            for (vi, v) in all_vias.iter().enumerate() {
                if (v.layer_mask(lc) & kmask) == 0 {
                    continue;
                }
                let r = v.outer_dia_nm / 2;
                let vbb = RectNm::new(v.pos.x - r, v.pos.y - r, v.pos.x + r, v.pos.y + r);
                if !kbb.intersects(&vbb) {
                    continue;
                }
                let vgeom = CopperGeom::Circle { center: v.pos, r };
                if keepout_to_geom_dist_nm(&k.shape, &vgeom) == 0 {
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcClearance,
                        None,
                        Some(v.pos),
                        format_args!("via#{}({}) intrudes into via keepout '{}'", vi, v.net, k.label),
                        Some("relocate via outside via keepout"),
                    );
                }
            }
        }
    }

    // 7a. Exact copper pour clearance & containment check against foreign copper items
    for pour in state.pours.iter() {
        let mut shape_bbs: Vec<RectNm> = Vec::with_capacity(pour.shapes.len());
        for s in &pour.shapes {
            shape_bbs.push(polygon_bbox(&s.outer));
        }
        for it in &items {
            if it.layer != pour.layer || (!it.net.is_empty() && it.net == pour.net) {
                continue;
            }
            let req = pour
                .clearance_nm
                .max(state.net_clearance(&pour.net))
                .max(it.clearance_nm)
                .max(rules.min_clearance_nm);
            let mut min_d = i64::MAX;
            for (si, shape) in pour.shapes.iter().enumerate() {
                if !it.bbox.expand(req).intersects(&shape_bbs[si]) {
                    continue;
                }
                let d = geom_to_pour_dist_nm(&it.geom, shape);
                if d < min_d {
                    min_d = d;
                    if min_d == 0 {
                        break;
                    }
                }
            }
            if min_d < req {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcClearance,
                    Some(pour.layer),
                    Some(geom_center(&it.geom)),
                    format_args!(
                        "pour clearance {}mm < {}mm between foreign {} and '{}' pour",
                        NmMm(min_d, 3),
                        NmMm(req, 3),
                        it.label,
                        pour.net
                    ),
                    None,
                );
                if rep.drc_errors.len() >= MAX_DRC_COLLECTED {
                    return;
                }
            }
        }
    }

    // 7b. Pour-vs-pour overlap/clearance check on same layer
    for pi in 0..state.pours.len() {
        for pj in (pi + 1)..state.pours.len() {
            let pa = &state.pours[pi];
            let pb = &state.pours[pj];
            if pa.layer != pb.layer || (!pa.net.is_empty() && pa.net == pb.net) {
                continue;
            }
            let req = pa
                .clearance_nm
                .max(pb.clearance_nm)
                .max(state.net_clearance(&pa.net))
                .max(state.net_clearance(&pb.net))
                .max(rules.min_clearance_nm);
            let mut min_d = i64::MAX;
            'shapes: for sa in &pa.shapes {
                let bba = polygon_bbox(&sa.outer).expand(req);
                for sb in &pb.shapes {
                    if !bba.intersects(&polygon_bbox(&sb.outer)) {
                        continue;
                    }
                    let d = pour_shapes_dist_nm(sa, sb);
                    if d < min_d {
                        min_d = d;
                        if min_d == 0 {
                            break 'shapes;
                        }
                    }
                }
            }
            if min_d < req {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcClearance,
                    Some(pa.layer),
                    Some(board_bb.center()),
                    format_args!(
                        "pour clearance {}mm < {}mm between '{}' and '{}' pours",
                        NmMm(min_d, 3),
                        NmMm(req, 3),
                        pa.net,
                        pb.net
                    ),
                    Some("do not overlap different-net pours on the same layer"),
                );
            }
        }
    }

    // 7c. High-voltage (>= 100 V) Z-axis prepreg overlap check against IPC-2221B Table 6-1 Col B1
    {
        let ipc2221_internal_nm = |voltage_mv: i64| -> i64 {
            let v = voltage_mv as f64 / 1000.0;
            let mm = if v <= 30.0 {
                0.05
            } else if v <= 100.0 {
                0.10
            } else if v <= 300.0 {
                0.20
            } else if v <= 500.0 {
                0.25
            } else {
                0.25 + 0.0025 * (v - 500.0)
            };
            (mm * 1_000_000.0).ceil() as i64
        };
        let hv_nets: Vec<(&str, i64, i64)> = state
            .nets
            .values()
            .filter_map(|n| {
                let v = n.class.voltage_mv?;
                (v >= 100_000).then(|| (n.name.as_str(), v, ipc2221_internal_nm(v)))
            })
            .collect();
        if !hv_nets.is_empty() {
            let hv_req_for = |net: &str| -> Option<(i64, i64)> {
                hv_nets
                    .iter()
                    .find(|&&(n, _, _)| n == net)
                    .map(|&(_, v, req)| (v, req))
            };
            let active = state.active_layers();
            let mut reported: BTreeSet<(String, String, u8, u8)> = BTreeSet::new();
            for pair in active.windows(2) {
                let (la, lb) = (pair[0], pair[1]);
                let diel_nm = outline.stackup.span_dielectric_nm(la, lb, lc);
                if !hv_nets.iter().any(|&(_, _, req)| diel_nm < req) {
                    continue;
                }
                let mut check_dir = |l_hv: Layer, l_other: Layer| {
                    let mut other_idx: Vec<usize> = Vec::new();
                    let mut grid = SpatialHash::new(board_bb, DEFAULT_CELL_NM);
                    for (idx, it) in items.iter().enumerate() {
                        if it.layer == l_other {
                            let local = other_idx.len() as u32;
                            other_idx.push(idx);
                            grid.insert(local, it.bbox);
                        }
                    }
                    let mut cand: Vec<u32> = Vec::new();
                    let mut ep_vec: Vec<u32> = Vec::new();
                    let mut ep_cur: u32 = 0;

                    let mut emit_z = |hv_net: &str, hv_mv: i64, req_nm: i64, other_net: &str, pos: Pt| {
                        let key = (
                            hv_net.to_string(),
                            other_net.to_string(),
                            l_hv.idx() as u8,
                            l_other.idx() as u8,
                        );
                        if reported.insert(key) {
                            push_viol(
                                &mut rep.drc_errors,
                                Severity::Error,
                                ViolationKind::DrcClearance,
                                Some(l_hv),
                                Some(pos),
                                format_args!(
                                    "HV Z-axis dielectric {}mm < IPC-2221B internal {}mm between '{}' ({}V) on {} and '{}' on {}",
                                    NmMm(diel_nm, 3),
                                    NmMm(req_nm, 3),
                                    hv_net,
                                    hv_mv / 1_000,
                                    l_hv.kicad_name(),
                                    other_net,
                                    l_other.kicad_name()
                                ),
                                Some("remove overlapping copper on adjacent layer or use thicker prepreg stackup"),
                            );
                        }
                    };

                    // (a) HV item on l_hv vs foreign item / foreign pour on l_other
                    for hv_it in &items {
                        if hv_it.layer != l_hv {
                            continue;
                        }
                        let Some((hv_mv, req_nm)) = hv_req_for(&hv_it.net) else {
                            continue;
                        };
                        if diel_nm >= req_nm {
                            continue;
                        }
                        grid.query(hv_it.bbox, &mut cand, &mut ep_vec, &mut ep_cur);
                        for &lu in &cand {
                            let oth = &items[other_idx[lu as usize]];
                            if (!oth.net.is_empty() && oth.net == hv_it.net)
                                || !hv_it.bbox.intersects(&oth.bbox)
                            {
                                continue;
                            }
                            if copper_dist_nm(&hv_it.geom, &oth.geom) == 0 {
                                emit_z(&hv_it.net, hv_mv, req_nm, &oth.net, geom_center(&hv_it.geom));
                            }
                        }
                        for pour in state.pours.iter() {
                            if pour.layer != l_other || pour.net == hv_it.net {
                                continue;
                            }
                            if pour.shapes.iter().any(|sh| {
                                hv_it.bbox.intersects(&polygon_bbox(&sh.outer))
                                    && geom_to_pour_dist_nm(&hv_it.geom, sh) == 0
                            }) {
                                emit_z(&hv_it.net, hv_mv, req_nm, &pour.net, geom_center(&hv_it.geom));
                            }
                        }
                    }

                    // (b) HV pour on l_hv vs foreign item / foreign pour on l_other
                    for hv_pour in state.pours.iter() {
                        if hv_pour.layer != l_hv {
                            continue;
                        }
                        let Some((hv_mv, req_nm)) = hv_req_for(&hv_pour.net) else {
                            continue;
                        };
                        if diel_nm >= req_nm {
                            continue;
                        }
                        for sh in &hv_pour.shapes {
                            let sbb = polygon_bbox(&sh.outer);
                            grid.query(sbb, &mut cand, &mut ep_vec, &mut ep_cur);
                            for &lu in &cand {
                                let oth = &items[other_idx[lu as usize]];
                                if (!oth.net.is_empty() && oth.net == hv_pour.net)
                                    || !sbb.intersects(&oth.bbox)
                                {
                                    continue;
                                }
                                if geom_to_pour_dist_nm(&oth.geom, sh) == 0 {
                                    emit_z(&hv_pour.net, hv_mv, req_nm, &oth.net, geom_center(&oth.geom));
                                }
                            }
                            for opour in state.pours.iter() {
                                if opour.layer != l_other || opour.net == hv_pour.net {
                                    continue;
                                }
                                if opour.shapes.iter().any(|osh| {
                                    sbb.intersects(&polygon_bbox(&osh.outer))
                                        && pour_shapes_dist_nm(sh, osh) == 0
                                }) {
                                    emit_z(&hv_pour.net, hv_mv, req_nm, &opour.net, sbb.center());
                                }
                            }
                        }
                    }
                };
                check_dir(la, lb);
                check_dir(lb, la);
            }
        }
    }

    // 8. Exact oriented courtyard overlap & component keepout check
    let mut comps: Vec<&tracera_core::Component> = Vec::with_capacity(state.components.len());
    for c in state.components.values() {
        comps.push(c);
    }
    for i in 0..comps.len() {
        for j in (i + 1)..comps.len() {
            let a = comps[i];
            let b = comps[j];
            if !(a.occupies_both_sides() || b.occupies_both_sides() || a.side == b.side) {
                continue;
            }
            // Every piece pair (stepped / "T" courtyards carry `courtyard_extra` pieces), each inset
            // by 1 um to check strict interior overlap (touching edges at gap=0 do not false-fire).
            let inset = |mut r: OrientedRoundRect| {
                r.half_w = (r.half_w - 1_000).max(0);
                r.half_h = (r.half_h - 1_000).max(0);
                r
            };
            let (pa, pb) = (a.world_courtyard_pieces(), b.world_courtyard_pieces());
            let hit = pa.iter().any(|ra| {
                pb.iter().any(|rb| {
                    ra.bbox().strictly_overlaps(&rb.bbox())
                        && oriented_roundrect_dist(&inset(*ra), &inset(*rb)) == 0
                })
            });
            if hit {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcCourtyardOverlap,
                    Some(a.side),
                    Some(Pt::new((a.pos.x + b.pos.x) / 2, (a.pos.y + b.pos.y) / 2)),
                    format_args!("courtyard overlap between {} and {}", a.refdes, b.refdes),
                    Some("run `legalize()` or adjust placement"),
                );
            }
        }
        // Component keepouts (exact oriented courtyard shape, matching component-vs-component check)
        let ca = comps[i];
        let pieces = ca.world_courtyard_pieces();
        let inset = |mut r: OrientedRoundRect| {
            r.half_w = (r.half_w - 1_000).max(0);
            r.half_h = (r.half_h - 1_000).max(0);
            r
        };
        for k in state.keepouts.iter() {
            if !k.block_components || ca.mount_type == MountType::Mech {
                continue;
            }
            // Footprint-embedded keepouts (e.g. ESP32 antenna keepout) never reject their own parent footprint;
            // board-level zones have `owner_ref: None` so spoofed `"fp:..."` labels cannot self-exempt.
            if k.owner_ref.as_deref() == Some(ca.refdes.as_str()) {
                continue;
            }
            let applies = k.layers.applies_to(ca.side)
                || (ca.occupies_both_sides()
                    && (k.layers.applies_to(Layer::Top) || k.layers.applies_to(Layer::Bottom)));
            if !applies {
                continue;
            }
            let hit = pieces.iter().any(|ra| match k.shape {
                KeepoutShape::Rect(r) => {
                    if !ra.bbox().strictly_overlaps(&r) {
                        return false;
                    }
                    let kr = OrientedRoundRect::new(r.center(), r.width(), r.height(), 0, 0);
                    oriented_roundrect_dist(&inset(*ra), &inset(kr)) == 0
                }
                KeepoutShape::Circle { center, radius_nm } => {
                    point_to_oriented_roundrect_dist(center, ra) < (radius_nm - 50_000).max(0)
                }
            });
            if hit {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcCourtyardOverlap,
                    Some(ca.side),
                    Some(ca.pos),
                    format_args!("component {} intrudes into keepout '{}'", ca.refdes, k.label),
                    Some("move component clear of mounting screw head / keepout"),
                );
            }
        }
    }

    // 9. Solder mask opening & bridge check (both intra-component and cross-component via SpatialHash).
    //    - Reject any copper pad completely sealed by negative solder mask margin.
    //    - Clamp negative mask expansion to >= 0 when measuring mask dam so negative `mask=` cannot
    //      artificially inflate `dam` to hide a real solder-mask bridge.
    //    - Same-net pad pairs (USB-C A1/B12 GND, split thermal pads, `1`/`1_2`) may legally share one
    //      gang mask opening (dam = 0), so they are skipped; different-net and unassigned pairs are checked.
    struct MaskPad<'a> {
        comp_idx: usize,
        refdes: &'a str,
        pad_id: &'a str,
        net: Option<&'a str>,
        side_mask: u8,
        rect: OrientedRoundRect,
        exp: i64,
        bbox: RectNm,
    }
    let mut all_mask_pads: Vec<MaskPad<'_>> = Vec::new();
    let mut max_mask_exp = 0i64;
    for (ci, comp) in comps.iter().enumerate() {
        let pad_nets: Vec<Option<&str>> = comp
            .pads
            .iter()
            .map(|p| state.pad_net(&comp.refdes, &p.id))
            .collect();
        for i in 0..comp.pads.len() {
            let pa = &comp.pads[i];
            if !pa.has_copper() || pa.hole_type == HoleType::Npth {
                continue;
            }
            let ea_raw = pa.mask_expansion_nm.unwrap_or(rules.mask_expansion_nm);
            let min_dim = pa.size.0.min(pa.size.1);
            let min_open = (min_dim / 2).max(150_000).min(min_dim);
            if pa.size.0 + 2 * ea_raw <= 0
                || pa.size.1 + 2 * ea_raw <= 0
                || (ea_raw < 0
                    && (pa.size.0 + 2 * ea_raw < min_open || pa.size.1 + 2 * ea_raw < min_open))
            {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcMaskBridge,
                    Some(comp.side),
                    Some(comp.pad_world_pos(pa)),
                    format_args!(
                        "pad {}.{} solder mask opening too small / sealed by negative mask margin ({}mm)",
                        comp.refdes,
                        pa.id,
                        NmMm(ea_raw, 3)
                    ),
                    Some("increase solder mask margin so pad opening is >= max(0.15 mm, 50% of pad)"),
                );
            }
            if pa
                .paste_apertures
                .iter()
                .any(|r| r.width() <= 0 || r.height() <= 0)
            {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::DrcMaskBridge,
                    Some(comp.side),
                    Some(comp.pad_world_pos(pa)),
                    format_args!(
                        "pad {}.{} solder paste aperture sealed by negative paste margin",
                        comp.refdes, pa.id
                    ),
                    Some("increase solder paste margin or aperture size so paste width and height are > 0 mm"),
                );
            }
            let ra = comp.pad_world_oriented(pa);
            let ea = ea_raw.max(0);
            max_mask_exp = max_mask_exp.max(ea);
            let side_mask = if pa.is_tht() {
                0b11u8
            } else if comp.side == Layer::Top {
                0b01u8
            } else {
                0b10u8
            };
            all_mask_pads.push(MaskPad {
                comp_idx: ci,
                refdes: comp.refdes.as_str(),
                pad_id: pa.id.as_str(),
                net: pad_nets[i],
                side_mask,
                rect: ra,
                exp: ea,
                bbox: ra.bbox(),
            });
            for j in (i + 1)..comp.pads.len() {
                let pb = &comp.pads[j];
                if !pb.has_copper() || pb.hole_type == HoleType::Npth {
                    continue;
                }
                if pad_nets[i].is_some() && pad_nets[i] == pad_nets[j] {
                    continue;
                }
                let rb = comp.pad_world_oriented(pb);
                let eb = pb
                    .mask_expansion_nm
                    .unwrap_or(rules.mask_expansion_nm)
                    .max(0);
                let cu_gap = oriented_roundrect_dist(&ra, &rb);
                let dam = cu_gap - ea - eb;
                if dam < rules.min_mask_bridge_nm {
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcMaskBridge,
                        Some(comp.side),
                        Some(Pt::new(
                            (ra.center.x + rb.center.x) / 2,
                            (ra.center.y + rb.center.y) / 2,
                        )),
                        format_args!(
                            "solder mask dam {}mm < {}mm between {}.{} and {}.{}",
                            NmMm(dam, 3),
                            NmMm(rules.min_mask_bridge_nm, 3),
                            comp.refdes,
                            pa.id,
                            comp.refdes,
                            pb.id
                        ),
                        None,
                    );
                }
            }
        }
    }
    if all_mask_pads.len() > 1 && rep.drc_errors.len() < MAX_DRC_COLLECTED {
        let mut mask_grid = SpatialHash::new(board_bb, DEFAULT_CELL_NM);
        for (idx, mp) in all_mask_pads.iter().enumerate() {
            mask_grid.insert(idx as u32, mp.bbox);
        }
        let mut mcand: Vec<u32> = Vec::new();
        let mut mepochs: Vec<u32> = Vec::new();
        let mut mep: u32 = 0;
        'mask_cross: for i in 0..all_mask_pads.len() {
            let a = &all_mask_pads[i];
            let qrad = a.exp + max_mask_exp + rules.min_mask_bridge_nm;
            mask_grid.query(a.bbox.expand(qrad), &mut mcand, &mut mepochs, &mut mep);
            for &ju in &mcand {
                let j = ju as usize;
                if j <= i {
                    continue;
                }
                let b = &all_mask_pads[j];
                if a.comp_idx == b.comp_idx || (a.side_mask & b.side_mask) == 0 {
                    continue;
                }
                if a.net.is_some() && a.net == b.net {
                    continue;
                }
                let req_cu = a.exp + b.exp + rules.min_mask_bridge_nm;
                if !a.bbox.expand(req_cu).intersects(&b.bbox) {
                    continue;
                }
                let cu_gap = oriented_roundrect_dist(&a.rect, &b.rect);
                let dam = cu_gap - a.exp - b.exp;
                if dam < rules.min_mask_bridge_nm {
                    let layer = if (a.side_mask & b.side_mask & 0b01) != 0 {
                        Layer::Top
                    } else {
                        Layer::Bottom
                    };
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcMaskBridge,
                        Some(layer),
                        Some(Pt::new(
                            (a.rect.center.x + b.rect.center.x) / 2,
                            (a.rect.center.y + b.rect.center.y) / 2,
                        )),
                        format_args!(
                            "solder mask dam {}mm < {}mm between {}.{} and {}.{}",
                            NmMm(dam, 3),
                            NmMm(rules.min_mask_bridge_nm, 3),
                            a.refdes,
                            a.pad_id,
                            b.refdes,
                            b.pad_id
                        ),
                        None,
                    );
                    if rep.drc_errors.len() >= MAX_DRC_COLLECTED {
                        break 'mask_cross;
                    }
                }
            }
        }
    }
}

fn is_power_or_ground_atom(up: &str) -> bool {
    if up.is_empty() {
        return false;
    }
    let s = up.trim_start_matches('+');
    let no_sign = s.trim_start_matches('-');
    if matches!(
        s,
        "V+" | "V-"
            | "VM"
            | "VMOT"
            | "BAT"
            | "BAT+"
            | "BAT-"
            | "BATT"
            | "BATT+"
            | "BATT-"
            | "SW"
            | "VSW"
            | "VSYS"
            | "VREG"
            | "VREF"
            | "VEE"
            | "VPP"
            | "VPWR"
            | "PWR"
            | "COM"
            | "RTN"
            | "RET"
            | "EARTH"
            | "CHASSIS"
            | "PE"
            | "IOVDD"
            | "DOVDD"
            | "PVDD"
            | "AVDD"
            | "DVDD"
            | "VDDA"
            | "VDDD"
            | "VDDIO"
            | "VCORE"
            | "VDRV"
            | "AVCC"
            | "DVCC"
            | "PVCC"
            | "VCCIO"
            | "VCCA"
            | "PVIN"
            | "AVIN"
            | "SVIN"
            | "VSSA"
            | "VSSB"
            | "AVSS"
            | "DVSS"
            | "GNDA"
            | "GNDD"
            | "GNDP"
            | "GNDPWR"
            | "PGND"
            | "AGND"
            | "DGND"
            | "SGND"
            | "GND"
            | "VSS"
            | "VDD"
            | "VCC"
            | "VIN"
            | "VOUT"
            | "VBUS"
            | "VBAT"
            | "VBATT"
            | "V_BAT"
            | "V_IN"
            | "V_OUT"
            | "V_DD"
            | "V_SS"
            | "V_3V3"
            | "V_5V"
            | "EPAD"
            | "EP"
            | "3V3"
            | "3.3V"
            | "V3V3"
            | "5V"
            | "5V0"
            | "1V8"
            | "2V8"
            | "2V5"
            | "1V2"
            | "1V5"
            | "12V"
            | "24V"
    ) || matches!(
        no_sign,
        "3V3" | "3.3V" | "5V" | "5V0" | "1V8" | "2V8" | "2V5" | "1V2" | "1V5" | "12V" | "24V"
            | "VEE" | "VDD" | "VCC" | "VSS" | "VREF"
    ) {
        return true;
    }
    const BROAD_PFX: &[&str] = &[
        "GND", "VSS", "VDD", "VCC", "AVDD", "DVDD", "PVDD", "IOVDD", "DOVDD", "AVCC", "DVCC",
        "PVCC", "AVSS", "DVSS", "AGND", "DGND", "PGND", "SGND", "EPAD", "VBUS", "VBAT", "BATT",
        "VIN", "VOUT", "V_IN", "V_OUT", "V_DD", "V_SS", "V_3V3", "V_5V", "VSYS", "VMOT", "VREF",
        "VREG", "VDDA", "VDDD", "VDDIO", "VCORE", "VDRV", "VSW", "VEE", "VPP", "VPWR", "PVIN",
        "AVIN", "SVIN", "V3V3", "3V3", "5V", "1V8", "2V8", "2V5", "1V2", "1V5", "12V", "24V",
    ];
    for pfx in BROAD_PFX {
        if no_sign.starts_with(pfx) {
            return true;
        }
    }
    for pfx in ["VM", "BAT", "SW", "EP", "PWR"] {
        if let Some(rest) = s.strip_prefix(pfx) {
            if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
                return true;
            }
        }
    }
    false
}

fn is_power_or_ground_pin_name(name: &str) -> bool {
    let up = name.trim().to_ascii_uppercase();
    if is_power_or_ground_atom(&up) {
        return true;
    }
    if up
        .split(|c: char| matches!(c, '.' | ':' | '/') || c.is_ascii_whitespace())
        .filter(|tok| !tok.is_empty())
        .any(is_power_or_ground_atom)
    {
        return true;
    }
    up.split(|c: char| matches!(c, '_' | '-' | '/' | '.' | ':') || c.is_ascii_whitespace())
        .filter(|tok| !tok.is_empty())
        .any(is_power_or_ground_atom)
}

fn is_critical_control_atom(up: &str) -> bool {
    if up.is_empty() {
        return false;
    }
    let s = up.trim_start_matches(['/', '~', '!']);
    if matches!(
        s,
        "NRST"
            | "RST"
            | "RSTN"
            | "RESET"
            | "NRESET"
            | "RESETN"
            | "BOOT"
            | "BOOT0"
            | "BOOT1"
            | "VCAP"
            | "VCAP1"
            | "VCAP2"
            | "VREF"
            | "VREF+"
            | "VREF-"
            | "VREFP"
            | "VREFN"
            | "EN"
            | "ENABLE"
            | "SWDIO"
            | "SWCLK"
    ) {
        return true;
    }
    for pfx in ["BOOT", "VCAP", "VREF"] {
        if let Some(rest) = s.strip_prefix(pfx) {
            if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
                return true;
            }
        }
    }
    false
}

fn is_critical_control_pin_name(name: &str) -> bool {
    let up = name.trim().to_ascii_uppercase();
    if is_critical_control_atom(&up) {
        return true;
    }
    up.split(|c: char| matches!(c, '_' | '-' | '/' | '.' | ':') || c.is_ascii_whitespace())
        .filter(|tok| !tok.is_empty())
        .any(is_critical_control_atom)
}

pub(crate) fn is_power_rail_net(net: &Net) -> bool {
    if BoardState::is_ground_net_name(&net.name) {
        return false;
    }
    if net.power_source {
        return true;
    }
    let up = net.name.trim_start_matches('+').to_ascii_uppercase();
    const CTRL_SUFFIXES: &[&str] = &[
        "_EN", "_PG", "_RST", "_GOOD", "_FAULT", "_DET", "_OK", "_SENSE", "_SHDN", "_CTRL",
        "_INT", "_IRQ", "_FLAG", "_STAT", "_SEL", "_CS", "_PWM", "_ALERT", "_FB", "_N", "_B",
    ];
    if CTRL_SUFFIXES.iter().any(|s| up.ends_with(s)) {
        return false;
    }
    matches!(
        up.as_str(),
        "VCC"
            | "VDD"
            | "AVDD"
            | "DVDD"
            | "PVDD"
            | "VBUS"
            | "VIN"
            | "VBAT"
            | "VSYS"
            | "VMOT"
            | "VOUT"
            | "VREG"
            | "3V3"
            | "3.3V"
            | "V3"
            | "V3V3"
            | "5V"
            | "5V0"
            | "12V"
            | "15V"
            | "24V"
            | "1V8"
            | "2V5"
    ) || up.starts_with("VCC_")
        || up.starts_with("VDD_")
        || up.starts_with("3V3_")
        || up.starts_with("5V_")
        || up.starts_with("VBUS_")
        || up.starts_with("VIN_")
        || up.starts_with("VMOT_")
        || up.starts_with("V3_")
}

fn run_outline_free_lints(state: &BoardState, rep: &mut VerifyReport) {
    let has_outline = state.outline.is_some();

    // 1. LintLcscInMpn
    for comp in state.components.values() {
        if let Some(ref mpn) = comp.mpn {
            if mpn.starts_with('C')
                && mpn.len() >= 4
                && mpn[1..].bytes().all(|b| b.is_ascii_digit())
            {
                push_viol_target(
                    &mut rep.lint_warnings,
                    Severity::Warning,
                    ViolationKind::LintLcscInMpn,
                    None,
                    if has_outline { Some(comp.pos) } else { None },
                    format_args!(
                        "{}: mpn(\"{}\") looks like an LCSC code — use lcsc(\"{}\")",
                        comp.refdes, mpn, mpn
                    ),
                    None,
                    Some(&comp.refdes),
                    None,
                    None,
                );
            }
        }
    }

    // 2. LintHighVoltageCoated
    for net in state.nets.values() {
        if let Some(v) = net.class.voltage_coated_warn_v {
            push_viol_target(
                &mut rep.lint_warnings,
                Severity::Warning,
                ViolationKind::LintHighVoltageCoated,
                None,
                None,
                format_args!(
                    "net '{}' uses IPC-2221B coated clearance at {}V — standard soldermask is NOT certified conformal coating",
                    net.name, v
                ),
                Some("use bare clearance (coated=false) or specify conformal coating in fab notes"),
                None,
                None,
                Some(&net.name),
            );
        }
    }
}

fn pad_mask_rect(
    comp: &tracera_core::Component,
    pad: &tracera_core::Pad,
    rules: &tracera_core::DesignRules,
) -> OrientedRoundRect {
    let center = comp.pad_world_pos(pad);
    let rot = comp.pad_world_rot(pad);
    let exp = pad.mask_expansion_nm.unwrap_or(rules.mask_expansion_nm);
    let base_r = match pad.shape {
        PadShape::Rect => 0,
        PadShape::RoundedRect { radius_nm } => radius_nm,
        PadShape::Circle | PadShape::Obround => pad.size.0.min(pad.size.1) / 2,
    };
    OrientedRoundRect::new(
        center,
        (pad.size.0 + 2 * exp).max(0),
        (pad.size.1 + 2 * exp).max(0),
        (base_r + exp).max(0),
        rot,
    )
}

fn run_lint(state: &BoardState, rep: &mut VerifyReport) {
    let outline = state.outline.as_ref().unwrap();
    let rules = &state.rules;

    // 1. Component-level placement checks: fine-pitch, fiducials
    let mut has_fine_pitch = false;
    let mut fiducials: Vec<(String, Pt, Layer)> = Vec::new();

    for comp in state.components.values() {
        if comp.footprint_name.starts_with("Fiducial") {
            fiducials.push((comp.refdes.clone(), comp.pos, comp.side));
        }
        if comp.pads.iter().any(|p| p.fine_pitch) {
            has_fine_pitch = true;
        }
    }

    // 2. Calibrated 3-Fiducial lint (measured from fiducial CENTER >= 3.85 mm from board edge!)
    if has_fine_pitch {
        if fiducials.len() < 3 {
            push_viol(
                &mut rep.lint_warnings,
                Severity::Warning,
                ViolationKind::LintMissingFiducial,
                Some(Layer::Top),
                None,
                format_args!(
                    "fine-pitch (<=0.5mm) IC present with {} optical fiducial(s) (recommend >= 3 asymmetric fiducials)",
                    fiducials.len()
                ),
                Some("add 3 asymmetric fiducial(at=(x,y)) markers >= 3.85mm from board edges"),
            );
        } else {
            // Verify at least one triple is non-collinear (asymmetric)
            let mut non_collinear = false;
            'tri: for i in 0..fiducials.len() {
                for j in (i + 1)..fiducials.len() {
                    for k in (j + 1)..fiducials.len() {
                        let a = fiducials[i].1;
                        let b = fiducials[j].1;
                        let c = fiducials[k].1;
                        let area2 = cross128(b.x - a.x, b.y - a.y, c.x - a.x, c.y - a.y).abs();
                        // 2x area >= 2 mm^2 = 2e12 nm^2
                        if area2 >= 2_000_000_000_000 {
                            non_collinear = true;
                            break 'tri;
                        }
                    }
                }
            }
            if !non_collinear {
                push_viol(
                    &mut rep.lint_warnings,
                    Severity::Warning,
                    ViolationKind::LintMissingFiducial,
                    Some(Layer::Top),
                    Some(fiducials[0].1),
                    format_args!("optical fiducials are collinear — place >= 3 asymmetric fiducials"),
                    Some("offset one fiducial so the 3 markers form a non-degenerate triangle"),
                );
            }
        }
        let min_fid_edge = 3_850_000_i64;
        let n_edge = outline.outer.len();
        if n_edge >= 3 {
            for (refdes, pos, side) in &fiducials {
                let mut min_d2 = i128::MAX;
                for ei in 0..n_edge {
                    let d2 = point_to_segment_dist_sq(
                        *pos,
                        outline.outer[ei],
                        outline.outer[(ei + 1) % n_edge],
                    );
                    if d2 < min_d2 {
                        min_d2 = d2;
                    }
                }
                let d = isqrt128(min_d2);
                if d < min_fid_edge {
                    push_viol(
                        &mut rep.lint_warnings,
                        Severity::Warning,
                        ViolationKind::LintMissingFiducial,
                        Some(*side),
                        Some(*pos),
                        format_args!(
                            "fiducial {} center is {}mm from board edge (< 3.85mm PCBA rail clearance)",
                            refdes,
                            NmMm(d, 2)
                        ),
                        Some("move fiducial center >= 3.85mm inside board edges"),
                    );
                }
            }
        }
    }

    // 3. DrcSilkscreen (hard Error for fiducial mask intrusion or < min_silk_width; Warning for pad mask overlap or < min_silk_height)
    let mut pad_masks: [Vec<(OrientedRoundRect, RectNm, String, bool)>; 2] = [Vec::new(), Vec::new()];
    for comp in state.components.values() {
        let is_fid = comp.footprint_name.starts_with("Fiducial");
        for pad in &comp.pads {
            if !pad.has_copper() {
                continue;
            }
            let mrect = pad_mask_rect(comp, pad, rules);
            let mbb = mrect.bbox();
            let lbl = format!("{}.{}", comp.refdes, pad.id);
            if pad.occupies_layer(Layer::Top, comp.side) {
                pad_masks[0].push((mrect, mbb, lbl.clone(), is_fid));
            }
            if pad.occupies_layer(Layer::Bottom, comp.side) {
                pad_masks[1].push((mrect, mbb, lbl, is_fid));
            }
        }
    }

    let check_silk_geom = |layer: Layer,
                           geom: &CopperGeom,
                           gbb: RectNm,
                           src_label: &str,
                           rep: &mut VerifyReport| {
        let li = if layer == Layer::Top { 0 } else { 1 };
        let req = rules.min_silk_to_mask_nm;
        let expanded = gbb.expand(req);
        let mut warned_pad = false;
        for (mrect, mbb, plbl, is_fid) in &pad_masks[li] {
            if !expanded.intersects(mbb) {
                continue;
            }
            let d = copper_dist_nm(geom, &CopperGeom::Pad(*mrect));
            if d < req {
                if *is_fid {
                    push_viol(
                        &mut rep.drc_errors,
                        Severity::Error,
                        ViolationKind::DrcSilkscreen,
                        Some(layer),
                        Some(geom_center(geom)),
                        format_args!(
                            "silkscreen {} intrudes into fiducial mask opening {} ({}mm < {}mm)",
                            src_label,
                            plbl,
                            NmMm(d, 3),
                            NmMm(req, 3)
                        ),
                        Some("keep silkscreen clear of optical fiducial mask rings"),
                    );
                } else if !warned_pad {
                    warned_pad = true;
                    push_viol(
                        &mut rep.lint_warnings,
                        Severity::Warning,
                        ViolationKind::DrcSilkscreen,
                        Some(layer),
                        Some(geom_center(geom)),
                        format_args!(
                            "silkscreen {} overlaps/crowds solder mask on {} ({}mm < {}mm)",
                            src_label,
                            plbl,
                            NmMm(d, 3),
                            NmMm(req, 3)
                        ),
                        Some("move silkscreen >= 0.15mm clear of pad mask openings"),
                    );
                }
            }
        }
    };

    for comp in state.components.values() {
        for (si, sp) in comp.silk.iter().enumerate() {
            let slbl = format!("{}.silk#{}", comp.refdes, si);
            match sp {
                SilkPrimitive::Line { a, b, width_nm } => {
                    let wa = local_to_board(*a, comp.pos, comp.rot_mdeg, comp.is_bottom());
                    let wb = local_to_board(*b, comp.pos, comp.rot_mdeg, comp.is_bottom());
                    if *width_nm < rules.min_silk_width_nm {
                        push_viol(
                            &mut rep.drc_errors,
                            Severity::Error,
                            ViolationKind::DrcSilkscreen,
                            Some(comp.side),
                            Some(Pt::new((wa.x + wb.x) / 2, (wa.y + wb.y) / 2)),
                            format_args!(
                                "silkscreen width {}mm on {} < min {}mm",
                                NmMm(*width_nm, 3),
                                slbl,
                                NmMm(rules.min_silk_width_nm, 3)
                            ),
                            None,
                        );
                    }
                    let hw = width_nm / 2;
                    let gbb = RectNm::new(
                        wa.x.min(wb.x) - hw,
                        wa.y.min(wb.y) - hw,
                        wa.x.max(wb.x) + hw,
                        wa.y.max(wb.y) + hw,
                    );
                    let geom = CopperGeom::Segment {
                        a: wa,
                        b: wb,
                        half_w: hw,
                    };
                    check_silk_geom(comp.side, &geom, gbb, &slbl, rep);
                }
                SilkPrimitive::Circle {
                    center,
                    radius_nm,
                    width_nm,
                    filled,
                } => {
                    let wc = local_to_board(*center, comp.pos, comp.rot_mdeg, comp.is_bottom());
                    let eff_w = if *filled { radius_nm * 2 } else { *width_nm };
                    if eff_w < rules.min_silk_width_nm {
                        push_viol(
                            &mut rep.drc_errors,
                            Severity::Error,
                            ViolationKind::DrcSilkscreen,
                            Some(comp.side),
                            Some(wc),
                            format_args!(
                                "silkscreen stroke/dot {}mm on {} < min {}mm",
                                NmMm(eff_w, 3),
                                slbl,
                                NmMm(rules.min_silk_width_nm, 3)
                            ),
                            None,
                        );
                    }
                    let r_outer = if *filled {
                        *radius_nm
                    } else {
                        radius_nm + width_nm / 2
                    };
                    let gbb = RectNm::new(
                        wc.x - r_outer,
                        wc.y - r_outer,
                        wc.x + r_outer,
                        wc.y + r_outer,
                    );
                    if *filled {
                        let geom = CopperGeom::Circle { center: wc, r: r_outer };
                        check_silk_geom(comp.side, &geom, gbb, &slbl, rep);
                    } else {
                        // Exact hollow-ring clearance against oriented roundrect mask openings
                        // (so concentric rings around pads/testpoints do not false-fire as solid disks).
                        let r_inner = (*radius_nm - *width_nm / 2).max(0);
                        let li = if comp.side == Layer::Top { 0 } else { 1 };
                        let req = rules.min_silk_to_mask_nm;
                        let expanded = gbb.expand(req);
                        let mut warned_pad = false;
                        for (mrect, mbb, plbl, is_fid) in &pad_masks[li] {
                            if !expanded.intersects(mbb) {
                                continue;
                            }
                            let d_near = point_to_oriented_roundrect_dist(wc, mrect);
                            let lp = mrect.world_to_local(wc);
                            let ix = (mrect.half_w - mrect.corner_r).max(0);
                            let iy = (mrect.half_h - mrect.corner_r).max(0);
                            let dx = lp.x.abs() + ix;
                            let dy = lp.y.abs() + iy;
                            let d_far = isqrt128((dx as i128) * (dx as i128) + (dy as i128) * (dy as i128))
                                + mrect.corner_r;
                            let d = if d_far < r_inner {
                                r_inner - d_far
                            } else if d_near > r_outer {
                                d_near - r_outer
                            } else {
                                0
                            };
                            if d < req {
                                if *is_fid {
                                    push_viol(
                                        &mut rep.drc_errors,
                                        Severity::Error,
                                        ViolationKind::DrcSilkscreen,
                                        Some(comp.side),
                                        Some(wc),
                                        format_args!(
                                            "silkscreen {} intrudes into fiducial mask opening {} ({}mm < {}mm)",
                                            slbl,
                                            plbl,
                                            NmMm(d, 3),
                                            NmMm(req, 3)
                                        ),
                                        Some("keep silkscreen clear of optical fiducial mask rings"),
                                    );
                                } else if !warned_pad {
                                    warned_pad = true;
                                    push_viol(
                                        &mut rep.lint_warnings,
                                        Severity::Warning,
                                        ViolationKind::DrcSilkscreen,
                                        Some(comp.side),
                                        Some(wc),
                                        format_args!(
                                            "silkscreen {} overlaps/crowds solder mask on {} ({}mm < {}mm)",
                                            slbl,
                                            plbl,
                                            NmMm(d, 3),
                                            NmMm(req, 3)
                                        ),
                                        Some("move silkscreen >= 0.15mm clear of pad mask openings"),
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    for lbl in state.labels.iter() {
        let slbl = format!("label('{}')", lbl.text);
        if lbl.stroke_nm < rules.min_silk_width_nm {
            push_viol(
                &mut rep.drc_errors,
                Severity::Error,
                ViolationKind::DrcSilkscreen,
                Some(lbl.layer),
                Some(lbl.pos),
                format_args!(
                    "silkscreen stroke {}mm on {} < min {}mm",
                    NmMm(lbl.stroke_nm, 3),
                    slbl,
                    NmMm(rules.min_silk_width_nm, 3)
                ),
                None,
            );
        }
        if lbl.size_nm < rules.min_silk_height_nm {
            push_viol(
                &mut rep.lint_warnings,
                Severity::Warning,
                ViolationKind::DrcSilkscreen,
                Some(lbl.layer),
                Some(lbl.pos),
                format_args!(
                    "silkscreen text height {}mm on {} < min {}mm",
                    NmMm(lbl.size_nm, 3),
                    slbl,
                    NmMm(rules.min_silk_height_nm, 3)
                ),
                Some("use silk text height >= 1.0mm for legibility"),
            );
        }
        let ink_bb = label_ink_bbox(&lbl.text, lbl.pos, lbl.size_nm, lbl.stroke_nm, lbl.rot_mdeg);
        if outline.outer.len() >= 3 && !point_in_polygon(lbl.pos, &outline.outer) {
            push_viol(
                &mut rep.lint_warnings,
                Severity::Warning,
                ViolationKind::DrcSilkscreen,
                Some(lbl.layer),
                Some(lbl.pos),
                format_args!("silkscreen {} lies outside board outline", slbl),
                Some("move silkscreen label inside board outline"),
            );
        }
        let geom = CopperGeom::Pad(OrientedRoundRect::new(
            ink_bb.center(),
            ink_bb.width(),
            ink_bb.height(),
            0,
            0,
        ));
        check_silk_geom(lbl.layer, &geom, ink_bb, &slbl, rep);
    }

    // 5. LintViaInPad: check ALL SMD pads (!pad.is_tht() && pad.has_copper(), excluding
    //    CopperOrigin::Thermal(_)) for uncapped vias, and warn when filled_capped=true is used
    //    on 2L non-POFV presets.
    let lc = state.layer_count();
    let is_2l_non_pofv = lc <= 2 && !state.rules.name.to_ascii_lowercase().contains("pofv");
    let all_vias = state.all_vias();
    for v in &all_vias {
        if matches!(v.origin, CopperOrigin::Thermal(_)) || v.kind == ViaKind::Micro {
            continue;
        }
        if v.filled_capped {
            if is_2l_non_pofv {
                push_viol(
                    &mut rep.lint_warnings,
                    Severity::Warning,
                    ViolationKind::LintViaInPad,
                    None,
                    Some(v.pos),
                    format_args!(
                        "filled_capped=true via on 2L non-POFV preset '{}' (POFV typically requires 4L+/6L+ fab capability)",
                        state.rules.name
                    ),
                    Some("fan out via outside SMD pad or switch to a 4L+/6L+ POFV-capable preset"),
                );
            }
            continue;
        }
        for comp in state.components.values() {
            if !v.spans_layer(comp.side, lc) {
                continue;
            }
            for pad in &comp.pads {
                if pad.is_tht() || !pad.has_copper() {
                    continue;
                }
                let rect = comp.pad_world_oriented(pad);
                if point_to_oriented_roundrect_dist(v.pos, &rect) <= v.drill_nm / 2 {
                    push_viol(
                        &mut rep.lint_warnings,
                        Severity::Warning,
                        ViolationKind::LintViaInPad,
                        Some(comp.side),
                        Some(v.pos),
                        format_args!(
                            "uncapped via-in-pad on {} SMD pad {}.{} (risk of solder wicking)",
                            comp.footprint_name, comp.refdes, pad.id
                        ),
                        Some("fan out via outside SMD pad copper or use filled_capped POFV on 4L+/6L+"),
                    );
                }
            }
        }
    }

    // 6. Diff-pair skew & coupled-gap strict check (true pad-to-pad electrical path length + via Z-barrels)
    let mut diff_nets: Vec<&str> = Vec::with_capacity(state.diff_pairs.len() * 2);
    for d in state.diff_pairs.iter() {
        diff_nets.push(d.net_p.as_str());
        diff_nets.push(d.net_n.as_str());
    }
    for dp in state.diff_pairs.iter() {
        let lp = net_electrical_path_length_nm(state, &dp.net_p);
        let ln = net_electrical_path_length_nm(state, &dp.net_n);
        if lp > 0 && ln > 0 {
            let skew = (lp - ln).abs();
            if skew > dp.max_skew_nm {
                push_viol(
                    &mut rep.drc_errors,
                    Severity::Error,
                    ViolationKind::LintDiffPairSkew,
                    None,
                    None,
                    format_args!(
                        "diff_pair({}/{}) electrical skew {}mm > max {}mm",
                        dp.net_p,
                        dp.net_n,
                        NmMm(skew, 2),
                        NmMm(dp.max_skew_nm, 2)
                    ),
                    Some("match differential pair trace lengths or add meander"),
                );
            }
        }
        check_diff_pair_gap(state, dp, rep);
    }

    // 7. Calibrated LintPlaneSplit (checks dedicated reference planes: B.Cu on 2L; In1/In2/B.Cu on 4L)
    let plane_zones_on = |layer: Layer| -> Vec<(&str, Option<RectNm>)> {
        let mut zones: Vec<(&str, Option<RectNm>)> = Vec::new();
        for p in state.plane_intents.iter() {
            if p.layer == layer {
                zones.push((p.net.as_str(), p.bounds));
            }
        }
        let n_intent = zones.len();
        for p in state.pours.iter() {
            if p.layer == layer
                && !zones[..n_intent].iter().any(|&(n, _)| n == p.net.as_str())
                && !p.shapes.is_empty()
            {
                let mut bb = polygon_bbox(&p.shapes[0].outer);
                for s in &p.shapes[1..] {
                    bb = bb.union(&polygon_bbox(&s.outer));
                }
                zones.push((p.net.as_str(), Some(bb)));
            }
        }
        zones
    };
    let seg_hits_zone = |t: &tracera_core::TrackSegment, bounds: Option<RectNm>| -> bool {
        let Some(b) = bounds else {
            return true;
        };
        let rr = OrientedRoundRect::new(b.center(), b.width(), b.height(), 0, 0);
        segment_to_oriented_roundrect_dist(t.a, t.b, &rr) <= t.width_nm / 2
    };
    let all_layers = Layer::all_for_count(lc);
    let tol2 = 5_000_i128 * 5_000_i128;

    for (pos, &plane_layer) in all_layers.iter().enumerate().skip(1) {
        let zones = plane_zones_on(plane_layer);
        if zones.is_empty() {
            continue;
        }
        let mut foreign_trks: Vec<&tracera_core::TrackSegment> = Vec::new();
        for t in state.tracks.iter() {
            if t.layer == plane_layer
                && zones
                    .iter()
                    .any(|&(znet, zbounds)| znet != t.net.as_str() && seg_hits_zone(t, zbounds))
            {
                foreign_trks.push(t);
            }
        }
        // (a) & (c): Group contiguous foreign runs on plane_layer per net via connectivity
        let mut by_net: Vec<(&str, Vec<&tracera_core::TrackSegment>)> = Vec::new();
        for &t in &foreign_trks {
            push_track_group(&mut by_net, t);
        }
        for (net_name, segs) in by_net {
            let m = segs.len();
            let mut visited = vec![false; m];
            let is_diff = diff_nets.contains(&net_name);
            let limit = if is_diff { 2_500_000_i64 } else { 8_000_000_i64 };
            for start in 0..m {
                if visited[start] {
                    continue;
                }
                let mut stack = vec![start];
                visited[start] = true;
                let mut run_len: i64 = 0;
                let mut anchor = segs[start].a;
                while let Some(u) = stack.pop() {
                    let su = segs[u];
                    run_len += isqrt128(dist_sq128(su.a, su.b));
                    anchor = Pt::new((su.a.x + su.b.x) / 2, (su.a.y + su.b.y) / 2);
                    for v in 0..m {
                        if visited[v] {
                            continue;
                        }
                        let sv = segs[v];
                        if dist_sq128(su.a, sv.a) <= tol2
                            || dist_sq128(su.a, sv.b) <= tol2
                            || dist_sq128(su.b, sv.a) <= tol2
                            || dist_sq128(su.b, sv.b) <= tol2
                        {
                            visited[v] = true;
                            stack.push(v);
                        }
                    }
                }
                if run_len > limit {
                    let hint = format!(
                        "keep {} jumpers short to preserve continuous reference plane",
                        plane_layer.kicad_name()
                    );
                    push_viol(
                        &mut rep.lint_warnings,
                        Severity::Warning,
                        ViolationKind::LintPlaneSplit,
                        Some(plane_layer),
                        Some(anchor),
                        format_args!(
                            "{} foreign track run on '{}' is {}mm (> {}mm plane-split limit)",
                            plane_layer.kicad_name(),
                            net_name,
                            NmMm(run_len, 2),
                            NmMm(limit, 1)
                        ),
                        Some(&hint),
                    );
                }
            }
        }
        // (b): Foreign plane_layer track crossing directly adjacent to a diff_pair track
        //      on neighboring physical stackup layers `all_layers[pos - 1]` / `all_layers[pos + 1]`.
        let adj_layers = [
            Some(all_layers[pos - 1]),
            all_layers.get(pos + 1).copied(),
        ];
        for sig_layer in adj_layers.into_iter().flatten() {
            let mut diff_tracks: Vec<&tracera_core::TrackSegment> = Vec::new();
            for t in state.tracks.iter() {
                if t.layer == sig_layer && diff_nets.contains(&t.net.as_str()) {
                    diff_tracks.push(t);
                }
            }
            if diff_tracks.is_empty() {
                continue;
            }
            let mut reported_cross: Vec<(&str, &str)> = Vec::new();
            for &tb in &foreign_trks {
                for &tf in &diff_tracks {
                    if tb.net == tf.net {
                        continue;
                    }
                    if segments_intersect(tb.a, tb.b, tf.a, tf.b) {
                        let pair = (tb.net.as_str(), tf.net.as_str());
                        if !reported_cross.contains(&pair) {
                            reported_cross.push(pair);
                            let hint = format!(
                                "reroute {} jumper away from {} differential pair traces",
                                plane_layer.kicad_name(),
                                sig_layer.kicad_name()
                            );
                            push_viol(
                                &mut rep.lint_warnings,
                                Severity::Warning,
                                ViolationKind::LintPlaneSplit,
                                Some(plane_layer),
                                Some(Pt::new((tb.a.x + tb.b.x) / 2, (tb.a.y + tb.b.y) / 2)),
                                format_args!(
                                    "{} track '{}' splits reference plane directly adjacent to {} diff_pair '{}'",
                                    plane_layer.kicad_name(),
                                    tb.net,
                                    sig_layer.kicad_name(),
                                    tf.net
                                ),
                                Some(&hint),
                            );
                        }
                    }
                }
            }
        }
    }

    // 8. Calibrated LintDecouplingLoop (>= 4-pad SMD IC power pins -> nearest C* cap <= 9.0 mm)
    let mut cap_pts_by_net: Vec<(&str, Vec<Pt>)> = Vec::new();
    for comp in state.components.values() {
        if !comp.refdes.starts_with('C') {
            continue;
        }
        for pad in &comp.pads {
            if let Some(net_name) = state.pad_net(&comp.refdes, &pad.id) {
                if let Some(net) = state.nets.get(net_name) {
                    if is_power_rail_net(net) {
                        push_net_pt(&mut cap_pts_by_net, net_name, comp.pad_world_pos(pad));
                    }
                }
            }
        }
    }
    let decoup_limit_nm = 9_000_000_i64;
    for comp in state.components.values() {
        if comp.mount_type != MountType::Smd || comp.pads.len() < 4 {
            continue;
        }
        let fp_low = comp.footprint_name.to_ascii_lowercase();
        if fp_low.contains("usb")
            || fp_low.contains("header")
            || fp_low.contains("jst")
            || fp_low.contains("conn")
            || comp.refdes.starts_with('J')
        {
            continue;
        }
        let mut ic_pwr_nets: Vec<(&str, Vec<Pt>)> = Vec::new();
        for pad in &comp.pads {
            if let Some(net_name) = state.pad_net(&comp.refdes, &pad.id) {
                if let Some(net) = state.nets.get(net_name) {
                    if is_power_rail_net(net) {
                        push_net_pt(&mut ic_pwr_nets, net_name, comp.pad_world_pos(pad));
                    }
                }
            }
        }
        for (net_name, pin_pts) in ic_pwr_nets {
            let cap_pts = cap_pts_by_net
                .iter()
                .find(|g| g.0 == net_name)
                .map(|g| &g.1);
            let best_d = cap_pts
                .map(|cps| {
                    let mut md = i64::MAX;
                    for &pp in &pin_pts {
                        for &cp in cps {
                            let d = isqrt128(dist_sq128(pp, cp));
                            if d < md {
                                md = d;
                            }
                        }
                    }
                    md
                })
                .unwrap_or(i64::MAX);
            // Deduplicate with pre-layout CircuitIcDecouplingPresence: skip best_d == i64::MAX
            if best_d > decoup_limit_nm && best_d != i64::MAX {
                push_viol_target(
                    &mut rep.lint_warnings,
                    Severity::Warning,
                    ViolationKind::LintDecouplingLoop,
                    Some(comp.side),
                    Some(pin_pts[0]),
                    format_args!(
                        "IC {} power net '{}' nearest decoupling cap is {}mm away (> 9.0mm)",
                        comp.refdes,
                        net_name,
                        NmMm(best_d, 2)
                    ),
                    Some("place a 100nF decoupling capacitor within 5mm of IC power pin"),
                    Some(&comp.refdes),
                    None,
                    Some(net_name),
                );
            }
        }
    }

    // 9. LintStub: dead-end dangling vertices AND inter-component diff_pair T-stubs > 2.5 mm
    check_stubs(state, &all_vias, &diff_nets, rep);

    // 10. Acid-trap lint: vertex-grouped lookup (sorted Vec + compact_sort_by) flagging acute (< 60 deg)
    //     same-net track junctions in open copper, skipping coincident duplicates and deduping per vertex.
    let tracks = state.tracks.as_ref();
    let mut pads_by_net: Vec<(&str, Vec<(u8, OrientedRoundRect)>)> =
        Vec::with_capacity(state.nets.len());
    for (net_name, net) in state.nets.iter() {
        let mut v = Vec::new();
        for pr in &net.pads {
            if let Some((comp, pad, _)) = state.resolve_pad(pr) {
                if pad.has_copper() {
                    let mut mask = 0u8;
                    for &l in all_layers {
                        if pad.occupies_layer(l, comp.side) {
                            mask |= 1u8 << l.idx();
                        }
                    }
                    v.push((mask, comp.pad_world_oriented(pad)));
                }
            }
        }
        pads_by_net.push((net_name.as_str(), v));
    }
    // 10. LintAcidTrap: SpatialHash check for acute (< 60 deg) junctions at both exact/near-coincident
    //     endpoints (<= 5_000 nm) and mid-segment T-junctions.
    let mut valid_tracks: Vec<(usize, RectNm, f64)> = Vec::with_capacity(tracks.len());
    let mut max_trk_hw = 0i64;
    for (ti, t) in tracks.iter().enumerate() {
        let dv = t.b.sub(t.a);
        let len = (dv.x as f64).hypot(dv.y as f64);
        if len < 10_000.0 {
            continue;
        }
        let hw = t.width_nm / 2;
        max_trk_hw = max_trk_hw.max(hw);
        let bb = RectNm::new(
            t.a.x.min(t.b.x) - hw,
            t.a.y.min(t.b.y) - hw,
            t.a.x.max(t.b.x) + hw,
            t.a.y.max(t.b.y) + hw,
        );
        valid_tracks.push((ti, bb, len));
    }
    if valid_tracks.len() > 1 {
        let mut trk_grid = SpatialHash::new(outline.bbox(), DEFAULT_CELL_NM);
        for (vi, &(_, bb, _)) in valid_tracks.iter().enumerate() {
            trk_grid.insert(vi as u32, bb);
        }
        const ENDPT_TOL_NM: i64 = 5_000;
        let endpt_tol2: i128 = (ENDPT_TOL_NM as i128) * (ENDPT_TOL_NM as i128);
        let mut tcand: Vec<u32> = Vec::new();
        let mut tepochs: Vec<u32> = Vec::new();
        let mut tep: u32 = 0;
        let mut emitted_joints: BTreeSet<(u8, String, i64, i64)> = BTreeSet::new();

        let is_buried = |layer: Layer, net_s: &str, joint: Pt| -> bool {
            let bit = 1u8 << layer.idx();
            let in_pad = pads_by_net
                .binary_search_by_key(&net_s, |e| e.0)
                .ok()
                .is_some_and(|idx| {
                    pads_by_net[idx].1.iter().any(|(mask, rect)| {
                        (mask & bit) != 0 && point_to_oriented_roundrect_dist(joint, rect) == 0
                    })
                });
            in_pad
                || all_vias.iter().any(|v| {
                    v.net == net_s
                        && v.spans_layer(layer, lc)
                        && dist_sq128(joint, v.pos) <= ((v.outer_dia_nm / 2) as i128).pow(2)
                })
        };

        let mut maybe_emit = |layer: Layer, net_s: &str, joint: Pt, rep: &mut VerifyReport| {
            if is_buried(layer, net_s, joint) {
                return;
            }
            // Quantize to 10 um buckets so multi-way vertices emit once
            let key = (
                layer.idx() as u8,
                net_s.to_string(),
                joint.x.div_euclid(10_000),
                joint.y.div_euclid(10_000),
            );
            if emitted_joints.insert(key) {
                push_viol(
                    &mut rep.lint_warnings,
                    Severity::Warning,
                    ViolationKind::LintAcidTrap,
                    Some(layer),
                    Some(joint),
                    format_args!("acute (<60 deg) acid-trap junction on net '{}'", net_s),
                    Some("route junctions at >= 90 deg (45/90 octilinear bends)"),
                );
            }
        };

        'acid: for p in 0..valid_tracks.len() {
            if rep.lint_warnings.len() >= MAX_DRC_COLLECTED {
                break 'acid;
            }
            let (ti, bba, la) = valid_tracks[p];
            let a = &tracks[ti];
            let qbb = bba.expand(max_trk_hw + ENDPT_TOL_NM);
            trk_grid.query(qbb, &mut tcand, &mut tepochs, &mut tep);
            for &qu in &tcand {
                let q = qu as usize;
                if q <= p {
                    continue;
                }
                let (tj, bbb, lb) = valid_tracks[q];
                let b = &tracks[tj];
                if a.layer != b.layer || a.net != b.net || !qbb.intersects(&bbb) {
                    continue;
                }
                if (a.a == b.a && a.b == b.b) || (a.a == b.b && a.b == b.a) {
                    continue;
                }

                // (a) Endpoint-to-endpoint junction (exact or near-coincident <= 5_000 nm)
                let mut hit_ep = false;
                for (pa, oa) in [(a.a, a.b), (a.b, a.a)] {
                    for (pb, ob) in [(b.a, b.b), (b.b, b.a)] {
                        if dist_sq128(pa, pb) <= endpt_tol2 {
                            hit_ep = true;
                            let va = oa.sub(pa);
                            let vb = ob.sub(pb);
                            let cos_theta = ((va.x as f64 * vb.x as f64
                                + va.y as f64 * vb.y as f64)
                                / (la * lb))
                                .clamp(-1.0, 1.0);
                            if cos_theta > 0.505 {
                                let joint = Pt::new((pa.x + pb.x) / 2, (pa.y + pb.y) / 2);
                                maybe_emit(a.layer, a.net.as_str(), joint, rep);
                            }
                        }
                    }
                }
                if hit_ep {
                    continue;
                }

                // (b) Acute mid-segment T-junction: endpoint of one track touches interior of the other
                let check_t = |ep: Pt, other_ep: Pt, elen: f64, host: &tracera_core::TrackSegment, hlen: f64| -> Option<Pt> {
                    let h_hw = host.width_nm / 2;
                    let tol = (h_hw + ENDPT_TOL_NM) as i128;
                    if point_to_segment_dist_sq(ep, host.a, host.b) > tol * tol {
                        return None;
                    }
                    // Exclude segments wholly buried inside host track width
                    if point_to_segment_dist_sq(other_ep, host.a, host.b) <= (h_hw as i128) * (h_hw as i128) {
                        return None;
                    }
                    let dh = host.b.sub(host.a);
                    let proj = (ep.x - host.a.x) as i128 * dh.x as i128
                        + (ep.y - host.a.y) as i128 * dh.y as i128;
                    let hlen2 = dh.x as i128 * dh.x as i128 + dh.y as i128 * dh.y as i128;
                    if proj <= 0 || proj >= hlen2 {
                        return None;
                    }
                    let ve = other_ep.sub(ep);
                    let abs_cos = ((ve.x as f64 * dh.x as f64 + ve.y as f64 * dh.y as f64)
                        / (elen * hlen))
                        .abs()
                        .clamp(0.0, 1.0);
                    // Acute T-junction (< 60 deg) excluding collinear 0/180 deg overlap
                    if abs_cos > 0.505 && abs_cos < 0.999 {
                        Some(ep)
                    } else {
                        None
                    }
                };
                if let Some(jpt) = check_t(a.a, a.b, la, b, lb)
                    .or_else(|| check_t(a.b, a.a, la, b, lb))
                    .or_else(|| check_t(b.a, b.b, lb, a, la))
                    .or_else(|| check_t(b.b, b.a, lb, a, la))
                {
                    maybe_emit(a.layer, a.net.as_str(), jpt, rep);
                }
            }
        }
    }

    // 11. Placement & functional partitioning lints (high-current co-location, USB/XTAL proximity, buck SW hot-loop)
    check_placement_spans(state, rep);
    check_thin_ground_return(state, rep);

    // 12. Senior-EE power/SI/thermal lints and connector/MLCC DFM lints (Warning-only)
    crate::drc_ee_opt::run_ee_opt_lints(state, rep);
    crate::drc_dfm_opt::run_dfm_opt_lints(state, rep);
}

/// Thin ground-return warning: if any high-current (>= 1 A) power net requires width `w_req`,
/// and GND has no copper pour while its routed tracks have avg or max width `< w_req / 2`, warn!
#[inline(never)]
fn check_thin_ground_return(state: &BoardState, rep: &mut VerifyReport) {
    let copper_oz = state.outline.as_ref().map_or(1, |o| o.copper_oz);
    let mut max_pwr_req: Option<(i64, i64, &str)> = None;
    for net in state.nets.values() {
        if BoardState::is_ground_net_name(&net.name) {
            continue;
        }
        let Some(cur_ma) = net.class.current_ma.filter(|&ma| ma >= 1_000) else {
            continue;
        };
        let ipc_w = ipc2152_width_nm(cur_ma as f64 / 1000.0, copper_oz, 10.0).unwrap_or(0);
        let w_req = net.class.width_nm.unwrap_or(0).max(ipc_w);
        if w_req > 0 && max_pwr_req.is_none_or(|(best_w, _, _)| w_req > best_w) {
            max_pwr_req = Some((w_req, cur_ma, net.name.as_str()));
        }
    }
    let Some((w_req, cur_ma, pwr_name)) = max_pwr_req else {
        return;
    };
    let board_area_2x: i128 = state
        .outline
        .as_ref()
        .map(|o| {
            let outer = polygon_area_2x(&o.outer).abs();
            let cuts: i128 = o.cutouts.iter().map(|c| polygon_area_2x(c).abs()).sum();
            (outer - cuts).max(0)
        })
        .unwrap_or(0);
    let has_gnd_pour = if board_area_2x <= 0 {
        state
            .pours
            .iter()
            .any(|p| BoardState::is_ground_net_name(&p.net) && !p.shapes.is_empty())
            || state
                .plane_intents
                .iter()
                .any(|pi| BoardState::is_ground_net_name(&pi.net))
    } else {
        let materialized_ok = state.pours.iter().any(|p| {
            if !BoardState::is_ground_net_name(&p.net) || p.shapes.is_empty() {
                return false;
            }
            let area_2x: i128 = p
                .shapes
                .iter()
                .map(|sh| {
                    let outer = polygon_area_2x(&sh.outer).abs();
                    let holes: i128 = sh.holes.iter().map(|h| polygon_area_2x(h).abs()).sum();
                    (outer - holes).max(0)
                })
                .sum();
            area_2x * 4 >= board_area_2x
        });
        let unmaterialized_intent_ok = state.plane_intents.iter().any(|pi| {
            if !BoardState::is_ground_net_name(&pi.net) {
                return false;
            }
            if state
                .pours
                .iter()
                .any(|p| p.layer == pi.layer && p.net == pi.net)
            {
                return false;
            }
            if pi.polygon.len() >= 3 {
                polygon_area_2x(&pi.polygon).abs() * 4 >= board_area_2x
            } else if let Some(b) = pi.bounds {
                let rect_2x = (b.width().max(0) as i128) * (b.height().max(0) as i128) * 2;
                rect_2x * 4 >= board_area_2x
            } else {
                true
            }
        });
        materialized_ok || unmaterialized_intent_ok
    };
    if has_gnd_pour {
        return;
    }
    let mut sum_w_len: i128 = 0;
    let mut sum_len: i128 = 0;
    let mut max_w: i64 = 0;
    let mut gnd_net_name: Option<&str> = None;
    let mut sample_pos: Option<Pt> = None;
    let mut sample_layer: Option<Layer> = None;
    for trk in state.tracks.iter() {
        if !BoardState::is_ground_net_name(&trk.net) {
            continue;
        }
        let seg_len = isqrt128(dist_sq128(trk.a, trk.b)).max(1) as i128;
        sum_w_len += seg_len * (trk.width_nm as i128);
        sum_len += seg_len;
        if trk.width_nm > max_w {
            max_w = trk.width_nm;
        }
        if gnd_net_name.is_none() {
            gnd_net_name = Some(trk.net.as_str());
            sample_pos = Some(Pt::new((trk.a.x + trk.b.x) / 2, (trk.a.y + trk.b.y) / 2));
            sample_layer = Some(trk.layer);
        }
    }
    if sum_len > 0 {
        let avg_w = (sum_w_len / sum_len) as i64;
        if avg_w < w_req / 2 || max_w < w_req / 2 {
            let gname = gnd_net_name.unwrap_or("GND");
            let hint = format!(
                "add a GND copper pour (pour(\"{}\", layer=\"bottom\")) or widen return traces to >= {}mm",
                gname,
                NmMm(w_req, 2)
            );
            push_viol_target(
                &mut rep.lint_warnings,
                Severity::Warning,
                ViolationKind::LintPowerNeckdown,
                sample_layer,
                sample_pos,
                format_args!(
                    "undersized ground return on '{}' without copper pour: avg {}mm / max {}mm < half of '{}' required {}mm ({}mA)",
                    gname,
                    NmMm(avg_w, 3),
                    NmMm(max_w, 3),
                    pwr_name,
                    NmMm(w_req, 3),
                    cur_ma
                ),
                Some(&hint),
                None,
                None,
                Some(gname),
            );
        }
    }
}

#[inline(never)]
fn check_placement_spans(state: &BoardState, rep: &mut VerifyReport) {
    let tracks = state.tracks.as_ref();
    let poured_nets: Vec<&str> = state
        .pours
        .iter()
        .map(|p| p.net.as_str())
        .chain(state.plane_intents.iter().map(|p| p.net.as_str()))
        .collect();

    for (net_name, net) in state.nets.iter() {
        if BoardState::is_ground_net_name(net_name) || net.pads.len() < 2 {
            continue;
        }
        let upper = net_name.to_ascii_uppercase();
        let mut pts: Vec<(&str, Pt)> = Vec::with_capacity(net.pads.len());
        for pr in &net.pads {
            if let Some((comp, pad, pos)) = state.resolve_pad(pr) {
                if pad.has_copper() {
                    pts.push((comp.refdes.as_str(), pos));
                }
            }
        }
        if pts.len() < 2 {
            continue;
        }
        let mut max_span_nm = 0_i64;
        let mut far_pair = (pts[0].0, pts[1].0, pts[0].1);
        for i in 0..pts.len() {
            for j in (i + 1)..pts.len() {
                if pts[i].0 == pts[j].0 {
                    continue;
                }
                let d = isqrt128(dist_sq128(pts[i].1, pts[j].1));
                if d > max_span_nm {
                    max_span_nm = d;
                    far_pair = (pts[i].0, pts[j].0, pts[i].1);
                }
            }
        }
        let mut routed_nm = 0_i64;
        for t in tracks {
            if t.net == *net_name {
                routed_nm = routed_nm.saturating_add(isqrt128(dist_sq128(t.a, t.b)));
            }
        }

        // A. High-current / thick-trace co-location (not poured as a plane)
        let is_high_current = net.class.current_ma.is_some_and(|ma| ma >= 1_500)
            || net.class.width_nm.is_some_and(|w| w >= 800_000);
        let is_poured = poured_nets.contains(&net_name.as_str());
        if is_high_current && !is_poured && (max_span_nm > 42_000_000 || routed_nm > 60_000_000) {
            let metric = routed_nm.max(max_span_nm);
            push_viol_target(
                &mut rep.lint_warnings,
                Severity::Warning,
                ViolationKind::LintPlacementSpan,
                None,
                Some(far_pair.2),
                format_args!(
                    "high-current net '{}' spans {}mm between {} and {} (routed {}mm) — co-locate power/load parts in one zone",
                    net_name,
                    NmMm(max_span_nm, 1),
                    far_pair.0,
                    far_pair.1,
                    NmMm(metric, 1)
                ),
                Some("partition high-current power & MOSFET/connector parts together to shorten thick traces and reduce vias/EMI"),
                Some(far_pair.0),
                None,
                Some(net_name),
            );
            continue;
        }

        // B. USB data proximity (USB connector close to MCU)
        let is_usb_data = matches!(
            upper.as_str(),
            "USB_DP" | "USB_DN" | "USB_DM" | "USB_D+" | "USB_D-" | "D+" | "D-" | "USBD_P" | "USBD_N"
        );
        if is_usb_data && (max_span_nm > 32_000_000 || routed_nm > 40_000_000) {
            push_viol_target(
                &mut rep.lint_warnings,
                Severity::Warning,
                ViolationKind::LintPlacementSpan,
                None,
                Some(far_pair.2),
                format_args!(
                    "USB data net '{}' spans {}mm (routed {}mm) between {} and {} — place USB connector close to MCU",
                    net_name,
                    NmMm(max_span_nm, 1),
                    NmMm(routed_nm, 1),
                    far_pair.0,
                    far_pair.1
                ),
                Some("move the USB connector directly beside the MCU/bridge USB pins to minimize stub/via discontinuities"),
                Some(far_pair.0),
                None,
                Some(net_name),
            );
            continue;
        }

        // C. Crystal proximity (XTAL / OSC right beside MCU)
        let is_xtal = (upper.starts_with("XTAL") || upper.starts_with("OSC_"))
            && !upper.contains("GND")
            && !upper.contains("VDD");
        if is_xtal && (max_span_nm > 18_000_000 || routed_nm > 26_000_000) {
            push_viol_target(
                &mut rep.lint_warnings,
                Severity::Warning,
                ViolationKind::LintPlacementSpan,
                None,
                Some(far_pair.2),
                format_args!(
                    "crystal net '{}' spans {}mm (routed {}mm) between {} and {} — place crystal & load caps next to MCU",
                    net_name,
                    NmMm(max_span_nm, 1),
                    NmMm(routed_nm, 1),
                    far_pair.0,
                    far_pair.1
                ),
                Some("keep crystal and load capacitors within 10mm of MCU oscillator pins"),
                Some(far_pair.0),
                None,
                Some(net_name),
            );
            continue;
        }

        // D. Buck switching node (PH / SW / LX) compact EMI hot-loop
        let is_sw_node = matches!(upper.as_str(), "PH" | "SW" | "LX" | "BUCK_SW" | "SW_NODE");
        let has_ind_and_ic = pts.iter().any(|(r, _)| r.starts_with('L'))
            && pts.iter().any(|(r, _)| r.starts_with('U'));
        if is_sw_node && has_ind_and_ic && (max_span_nm > 16_000_000 || routed_nm > 24_000_000) {
            push_viol_target(
                &mut rep.lint_warnings,
                Severity::Warning,
                ViolationKind::LintPlacementSpan,
                None,
                Some(far_pair.2),
                format_args!(
                    "switching node '{}' spans {}mm (routed {}mm) between {} and {} — keep buck IC, inductor, and catch diode tightly clustered",
                    net_name,
                    NmMm(max_span_nm, 1),
                    NmMm(routed_nm, 1),
                    far_pair.0,
                    far_pair.1
                ),
                Some("shrink the switching hot-loop (U -> L -> catch diode) to < 15mm to minimize radiated EMI"),
                Some(far_pair.0),
                None,
                Some(net_name),
            );
        }
    }
}

#[inline(never)]
fn push_track_group<'a>(
    groups: &mut Vec<(&'a str, Vec<&'a tracera_core::TrackSegment>)>,
    t: &'a tracera_core::TrackSegment,
) {
    let key = t.net.as_str();
    if let Some(g) = groups.iter_mut().find(|g| g.0 == key) {
        g.1.push(t);
    } else {
        let mut i = groups.len();
        groups.push((key, vec![t]));
        while i > 0 && groups[i - 1].0 > key {
            groups.swap(i - 1, i);
            i -= 1;
        }
    }
}

#[inline(never)]
fn push_net_pt<'a>(groups: &mut Vec<(&'a str, Vec<Pt>)>, net_name: &'a str, pt: Pt) {
    if let Some(g) = groups.iter_mut().find(|g| g.0 == net_name) {
        g.1.push(pt);
    } else {
        let mut i = groups.len();
        groups.push((net_name, vec![pt]));
        while i > 0 && groups[i - 1].0 > net_name {
            groups.swap(i - 1, i);
            i -= 1;
        }
    }
}

#[inline(never)]
fn check_stubs(
    state: &BoardState,
    all_vias: &[tracera_core::Via],
    diff_nets: &[&str],
    rep: &mut VerifyReport,
) {
    const TOL: i64 = 5_000;
    let tol2 = (TOL as i128) * (TOL as i128);
    let lc = state.layer_count();
    let active_layers = state.active_layers();

    // Group tracks by net
    let mut tracks_by_net: Vec<(&str, Vec<&tracera_core::TrackSegment>)> = Vec::new();
    for t in state.tracks.iter() {
        push_track_group(&mut tracks_by_net, t);
    }

    for (net_name, segs) in tracks_by_net {
        // Collect same-net pads, vias, pours
        let mut net_pads: Vec<(u8, OrientedRoundRect)> = Vec::new();
        if let Some(net) = state.nets.get(net_name) {
            for pr in &net.pads {
                if let Some((comp, pad, _)) = state.resolve_pad(pr) {
                    if pad.has_copper() {
                        let mut mask = 0u8;
                        for &l in active_layers {
                            if pad.occupies_layer(l, comp.side) {
                                mask |= 1u8 << l.idx();
                            }
                        }
                        net_pads.push((mask, comp.pad_world_oriented(pad)));
                    }
                }
            }
        }
        let mut net_vias: Vec<&tracera_core::Via> = Vec::new();
        for v in all_vias {
            if v.net == net_name {
                net_vias.push(v);
            }
        }
        let mut net_pours: Vec<&tracera_core::CopperPour> = Vec::new();
        for p in state.pours.iter() {
            if p.net == net_name {
                net_pours.push(p);
            }
        }

        // 1. Dead-end dangling track vertices
        for (si, s) in segs.iter().enumerate() {
            let bit = 1u8 << s.layer.idx();
            let hw = s.width_nm / 2;
            for pt in [s.a, s.b] {
                // Does pt touch another same-net track on same layer (endpoint or interior)?
                let touches_other_seg = segs.iter().enumerate().any(|(sj, o)| {
                    if si == sj || o.layer != s.layer {
                        return false;
                    }
                    let r = o.width_nm / 2 + hw + TOL;
                    point_to_segment_dist_sq(pt, o.a, o.b) <= (r as i128) * (r as i128)
                });
                if touches_other_seg {
                    continue;
                }
                let touches_pad = net_pads.iter().any(|(mask, rect)| {
                    (mask & bit) != 0 && point_to_oriented_roundrect_dist(pt, rect) <= hw + TOL
                });
                if touches_pad {
                    continue;
                }
                let touches_via = net_vias.iter().any(|v| {
                    v.spans_layer(s.layer, lc) && {
                        let r = v.outer_dia_nm / 2 + hw + TOL;
                        dist_sq128(pt, v.pos) <= (r as i128) * (r as i128)
                    }
                });
                if touches_via {
                    continue;
                }
                let touches_pour = net_pours.iter().any(|p| {
                    p.layer == s.layer && p.shapes.iter().any(|sh| point_in_pour(pt, sh))
                });
                if touches_pour {
                    continue;
                }
                push_viol(
                    &mut rep.lint_warnings,
                    Severity::Warning,
                    ViolationKind::LintStub,
                    Some(s.layer),
                    Some(pt),
                    format_args!("dangling dead-end track stub on net '{}'", net_name),
                    Some("remove unattached stub segment"),
                );
            }
        }

        // 2. Inter-component diff_pair T-stubs > 2.5 mm (exempt <= 2.5 mm same-comp USB-C bridges!)
        if diff_nets.contains(&net_name) && segs.len() >= 3 {
            // Build layer-aware vertex adjacency graph
            let mut verts: Vec<(Layer, Pt)> = Vec::new();
            let mut get_v = |layer: Layer, p: Pt| -> usize {
                for (i, &(vl, vp)) in verts.iter().enumerate() {
                    if vl == layer && dist_sq128(vp, p) <= tol2 {
                        return i;
                    }
                }
                let i = verts.len();
                verts.push((layer, p));
                i
            };
            let mut edges: Vec<(usize, usize, i64)> = Vec::new();
            for s in &segs {
                let u = get_v(s.layer, s.a);
                let v = get_v(s.layer, s.b);
                if u != v {
                    edges.push((u, v, isqrt128(dist_sq128(s.a, s.b))));
                }
            }
            // Link vias across spanned copper layers ONLY
            for v in &net_vias {
                let (lo, hi) = v.span_range(lc);
                for pair in active_layers.windows(2) {
                    let p0 = pair[0].phys_pos(lc);
                    let p1 = pair[1].phys_pos(lc);
                    if p0 >= lo && p1 <= hi {
                        let va = get_v(pair[0], v.pos);
                        let vb = get_v(pair[1], v.pos);
                        edges.push((va, vb, 0));
                    }
                }
            }
            let nv = verts.len();
            let mut adj: Vec<Vec<(usize, i64)>> = vec![Vec::new(); nv];
            for &(u, v, w) in &edges {
                adj[u].push((v, w));
                adj[v].push((u, w));
            }
            // For each degree >= 3 junction, trace leaf branches ending at a degree-1 vertex
            for u in 0..nv {
                if adj[u].len() < 3 {
                    continue;
                }
                let mut leaf_branches: Vec<(i64, usize)> = Vec::new();
                for &(next, w0) in &adj[u] {
                    let mut prev = u;
                    let mut cur = next;
                    let mut len = w0;
                    let mut steps = 0usize;
                    while adj[cur].len() == 2 && steps < nv {
                        steps += 1;
                        let nxt = if adj[cur][0].0 == prev {
                            adj[cur][1]
                        } else {
                            adj[cur][0]
                        };
                        prev = cur;
                        cur = nxt.0;
                        len += nxt.1;
                    }
                    if adj[cur].len() == 1 {
                        let mut i = leaf_branches.len();
                        leaf_branches.push((len, cur));
                        while i > 0 && leaf_branches[i - 1].0 < len {
                            leaf_branches.swap(i - 1, i);
                            i -= 1;
                        }
                    }
                }
                // If >= 2 branches from this T-junction end at leaves, the longest 2 are main path ends
                // (or if 1+ branches connect to deeper subgraphs, only shorter side-leaves are stubs).
                // Specifically: any leaf branch that is NOT one of the two longest branches from this junction
                // (when all branches are leaves) or ANY leaf branch whose length > 2.5 mm when another longer
                // branch exists is a T-stub!
                let non_leaf_count = adj[u].len() - leaf_branches.len();
                let skip_main = 2usize.saturating_sub(non_leaf_count);
                for (idx, &(blen, leaf_v)) in leaf_branches.iter().enumerate() {
                    if idx < skip_main {
                        continue;
                    }
                    if blen > 2_500_000 {
                        push_viol(
                            &mut rep.lint_warnings,
                            Severity::Warning,
                            ViolationKind::LintStub,
                            Some(verts[leaf_v].0),
                            Some(verts[leaf_v].1),
                            format_args!(
                                "diff_pair '{}' has {}mm T-stub (> 2.5mm limit)",
                                net_name,
                                NmMm(blen, 2)
                            ),
                            Some("shorten or remove T-stub on high-speed differential pair"),
                        );
                    }
                }
            }
        }
    }
}

/// Coupled-gap & uncoupled-length lint for `DiffPair`s with an explicit `gap_nm`.
/// Symmetrically samples both `net_p -> net_n` and `net_n -> net_p` copper segments every 0.25 mm
/// (skipping 2.5 mm pad breakout stubs and 1.5 mm via transition zones), measures minimum
/// edge-to-edge gap to same-layer partner segments, and flags trunks longer than 4.0 mm with
/// < 70% length within `±max(gap_nm / 2, 0.10 mm)` of `gap_nm`.
#[inline(never)]
fn check_diff_pair_gap(
    state: &BoardState,
    dp: &tracera_core::DiffPair,
    rep: &mut VerifyReport,
) {
    let Some(target_gap_nm) = dp.gap_nm.filter(|&g| g > 0) else {
        return;
    };
    if dp.net_p == dp.net_n
        || rep
            .airwires
            .iter()
            .any(|a| a.net == dp.net_p || a.net == dp.net_n)
    {
        return;
    }
    let mut segs_p: Vec<&tracera_core::TrackSegment> = Vec::new();
    let mut segs_n: Vec<&tracera_core::TrackSegment> = Vec::new();
    for t in state.tracks.iter() {
        if t.net == dp.net_p {
            segs_p.push(t);
        } else if t.net == dp.net_n {
            segs_n.push(t);
        }
    }
    if segs_p.is_empty() || segs_n.is_empty() {
        return;
    }

    let collect_pad_pts = |net_name: &str| -> Vec<Pt> {
        let mut pts = Vec::new();
        if let Some(n) = state.nets.get(net_name) {
            for pr in &n.pads {
                if let Some((_, _, p)) = state.resolve_pad(pr) {
                    pts.push(p);
                }
            }
        }
        pts
    };
    let lc = state.layer_count();
    let pad_pts_p = collect_pad_pts(&dp.net_p);
    let pad_pts_n = collect_pad_pts(&dp.net_n);
    // Only include vias that genuinely connect track segments on >= 2 distinct layers
    // (defeats dead dummy vias placed along an uncoupled single-layer trace).
    let mut via_pts: Vec<Pt> = Vec::new();
    for v in state.vias.iter() {
        let segs = if v.net == dp.net_p {
            &segs_p
        } else if v.net == dp.net_n {
            &segs_n
        } else {
            continue;
        };
        let mut lmask = 0u8;
        for s in segs {
            if v.spans_layer(s.layer, lc) {
                let tol = (v.outer_dia_nm / 2 + s.width_nm / 2 + 2_000) as i128;
                if point_to_segment_dist_sq(v.pos, s.a, s.b) <= tol * tol {
                    lmask |= 1u8 << s.layer.idx();
                }
            }
        }
        if lmask.count_ones() >= 2 {
            via_pts.push(v.pos);
        }
    }

    let pair_span = |pts: &[Pt], segs: &[&tracera_core::TrackSegment]| -> i64 {
        let mut max_d2: i128 = 0;
        for i in 0..pts.len() {
            for j in (i + 1)..pts.len() {
                max_d2 = max_d2.max(dist_sq128(pts[i], pts[j]));
            }
        }
        if max_d2 > 0 {
            isqrt128(max_d2)
        } else if let Some(first) = segs.first() {
            let mut bb = RectNm::new(first.a.x, first.a.y, first.a.x, first.a.y);
            for s in segs {
                bb = bb.union(&RectNm::new(
                    s.a.x.min(s.b.x),
                    s.a.y.min(s.b.y),
                    s.a.x.max(s.b.x),
                    s.a.y.max(s.b.y),
                ));
            }
            isqrt128(dist_sq128(
                Pt::new(bb.min_x, bb.min_y),
                Pt::new(bb.max_x, bb.max_y),
            ))
        } else {
            0
        }
    };
    let span_nm = pair_span(&pad_pts_p, &segs_p).max(pair_span(&pad_pts_n, &segs_n));
    const SAMPLE_STEP_NM: i64 = 250_000;
    let breakout_skip_nm: i64 = (span_nm * 15 / 100).min(2_500_000);
    const VIA_SKIP_NM: i64 = 750_000;
    const MIN_TRUNK_NM: i64 = 4_000_000;

    let skip_r2 = (breakout_skip_nm as i128) * (breakout_skip_nm as i128);
    let via_skip_r2 = (VIA_SKIP_NM as i128) * (VIA_SKIP_NM as i128);
    let tol_nm = (target_gap_nm / 5).max(25_000);
    let min_ok_gap = (target_gap_nm - tol_nm).max(0);
    let max_ok_gap = target_gap_nm + tol_nm;

    let mut gaps: Vec<i64> = Vec::new();
    let mut worst_dev: i64 = -1;
    let mut worst_pt: Option<Pt> = None;
    let mut worst_layer: Option<Layer> = None;

    let mut sample_dir = |src_segs: &[&tracera_core::TrackSegment],
                          dst_segs: &[&tracera_core::TrackSegment],
                          own_pads: &[Pt]|
     -> (i64, i64) {
        let mut trunk_nm: i64 = 0;
        let mut coupled_nm: i64 = 0;
        for sp in src_segs {
            let seg_len = isqrt128(dist_sq128(sp.a, sp.b));
            if seg_len <= 0 {
                continue;
            }
            let n_steps = ((seg_len + SAMPLE_STEP_NM - 1) / SAMPLE_STEP_NM).max(1);
            let hw_p = sp.width_nm / 2;
            let dx = (sp.b.x - sp.a.x) as i128;
            let dy = (sp.b.y - sp.a.y) as i128;
            let den = (2 * n_steps) as i128;

            for k in 0..n_steps {
                let num = (2 * k + 1) as i128;
                let pt = Pt::new(
                    sp.a.x + ((dx * num) / den) as i64,
                    sp.a.y + ((dy * num) / den) as i64,
                );
                if own_pads.iter().any(|&pp| dist_sq128(pt, pp) <= skip_r2)
                    || via_pts.iter().any(|&vp| dist_sq128(pt, vp) <= via_skip_r2)
                {
                    continue;
                }
                let sub_len = (((k + 1) as i128 * seg_len as i128) / n_steps as i128
                    - (k as i128 * seg_len as i128) / n_steps as i128)
                    as i64;
                let mut min_gap = i64::MAX;
                for sn in dst_segs {
                    if sn.layer != sp.layer {
                        continue;
                    }
                    let c_dist = isqrt128(point_to_segment_dist_sq(pt, sn.a, sn.b));
                    let edge_gap = (c_dist - hw_p - sn.width_nm / 2).max(0);
                    if edge_gap < min_gap {
                        min_gap = edge_gap;
                    }
                }
                trunk_nm = trunk_nm.saturating_add(sub_len);
                gaps.push(min_gap);
                if min_gap >= min_ok_gap && min_gap <= max_ok_gap {
                    coupled_nm = coupled_nm.saturating_add(sub_len);
                }
                let dev = if min_gap == i64::MAX {
                    i64::MAX
                } else {
                    (min_gap - target_gap_nm).abs()
                };
                let better_worst = dev > worst_dev
                    || (dev == worst_dev
                        && worst_pt.is_none_or(|wp| (pt.x, pt.y) < (wp.x, wp.y)));
                if better_worst {
                    worst_dev = dev;
                    worst_pt = Some(pt);
                    worst_layer = Some(sp.layer);
                }
            }
        }
        (trunk_nm, coupled_nm)
    };

    let (trunk_p, coupled_p) = sample_dir(&segs_p, &segs_n, &pad_pts_p);
    let (trunk_n, coupled_n) = sample_dir(&segs_n, &segs_p, &pad_pts_n);

    let fail_p = trunk_p > MIN_TRUNK_NM
        && (coupled_p as i128) * 100 < (trunk_p as i128) * 70;
    let fail_n = trunk_n > MIN_TRUNK_NM
        && (coupled_n as i128) * 100 < (trunk_n as i128) * 70;

    if (fail_p || fail_n) && !gaps.is_empty() {
        tracera_core::compact_sort(&mut gaps);
        let median_gap = gaps[gaps.len() / 2];
        let max_gap = *gaps.last().unwrap();
        let mut coupled_pct = 100i64;
        if trunk_p > MIN_TRUNK_NM {
            coupled_pct = coupled_pct.min(((coupled_p as i128 * 100) / trunk_p as i128) as i64);
        }
        if trunk_n > MIN_TRUNK_NM {
            coupled_pct = coupled_pct.min(((coupled_n as i128 * 100) / trunk_n as i128) as i64);
        }
        let fmt_gap = |g: i64| -> String {
            if g == i64::MAX {
                "unpaired-layer".into()
            } else {
                format!("{}mm", NmMm(g, 3))
            }
        };
        rep.drc_errors.push(DrcViolation {
            severity: Severity::Error,
            kind: ViolationKind::LintDiffPairSkew,
            layer: worst_layer,
            pos: worst_pt,
            message: format!(
                "DIFF_PAIR_GAP: diff_pair({}/{}) {}% coupled (< 70%): median gap {}, max gap {} vs target {}mm",
                dp.net_p,
                dp.net_n,
                coupled_pct,
                fmt_gap(median_gap),
                fmt_gap(max_gap),
                NmMm(target_gap_nm, 3)
            ),
            hint: Some(
                "route differential pair tracks side-by-side at target gap on the same layer".into(),
            ),
            refdes: None,
            pad_id: None,
            net: Some(format!("{}/{}", dp.net_p, dp.net_n)),
            plugin_code: Some("DIFF_PAIR_GAP".into()),
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;
    use std::sync::Arc;
    use tracera_core::{
        BoardOutline, Component, CopperPour, DesignRules, DiffPair, Keepout, NetClass, Pad,
        PadRef, PlaneIntent, SilkLabel, TrackSegment, Via, NM_PER_MM,
    };

    fn make_smd_pad(id: &str, pos: Pt, w: i64, h: i64) -> Pad {
        Pad {
            id: id.into(),
            pos,
            size: (w, h),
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
        }
    }

    fn make_comp(refdes: &str, pos: Pt, pads: Vec<Pad>) -> Component {
        Component {
            refdes: refdes.into(),
            footprint_name: "TEST".into(),
            value: "1k".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos,
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::new(-1_000_000, -1_000_000, 1_000_000, 1_000_000),
            body: RectNm::new(-500_000, -500_000, 500_000, 500_000),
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

    fn base_board(w_mm: i64, h_mm: i64) -> BoardState {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            w_mm * NM_PER_MM,
            h_mm * NM_PER_MM,
            1_600_000,
            1,
        )));
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        st
    }

    #[test]
    fn test_asymmetric_hv_clearance_both_orderings() {
        for hv_first in [true, false] {
            let mut st = base_board(40, 40);
            let mut n_hv = Net {
                name: if hv_first { "A_HV".into() } else { "Z_HV".into() },
                pads: vec![],
                class: NetClass {
                    clearance_nm: Some(2_500_000),
                    ..Default::default()
                },
                power_source: false,
            };
            let mut n_lv = Net {
                name: if hv_first { "Z_LV".into() } else { "A_LV".into() },
                pads: vec![],
                class: NetClass::default(),
                power_source: false,
            };
            let c1 = make_comp(
                "R1",
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 1_000_000, 1_000_000)],
            );
            let c2 = make_comp(
                "R2",
                Pt::new(10 * NM_PER_MM, 12 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 1_000_000, 1_000_000)],
            );
            // Distance between 1mm pads at y=10 and y=12 is 1.0 mm (< 2.5 mm HV clearance!)
            if hv_first {
                n_hv.pads.push(PadRef::new("R1", "1"));
                n_lv.pads.push(PadRef::new("R2", "1"));
            } else {
                n_lv.pads.push(PadRef::new("R1", "1"));
                n_hv.pads.push(PadRef::new("R2", "1"));
            }
            Arc::make_mut(&mut st.components).insert("R1".into(), c1);
            Arc::make_mut(&mut st.components).insert("R2".into(), c2);
            Arc::make_mut(&mut st.nets).insert(n_hv.name.clone(), n_hv);
            Arc::make_mut(&mut st.nets).insert(n_lv.name.clone(), n_lv);

            let rep = verify_board(&st);
            assert!(
                rep.drc_errors
                    .iter()
                    .any(|e| e.kind == ViolationKind::DrcClearance),
                "expected DrcClearance for hv_first={}",
                hv_first
            );
        }
    }

    #[test]
    fn test_mask_bridge_skips_same_net_gang_openings() {
        // Three pads 0.2 mm apart (copper gap 0.0 mm after mask expansion -> dam < min):
        // 1/1_2 on GND (legal gang opening), 2 on VBUS vs 3 on CC1 (different nets), 4 unassigned.
        let mut st = base_board(40, 40);
        let u1 = make_comp(
            "J1",
            Pt::new(20 * NM_PER_MM, 20 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, 0), 300_000, 1_000_000),
                make_smd_pad("1_2", Pt::new(300_000, 0), 300_000, 1_000_000),
                make_smd_pad("2", Pt::new(1_300_000, 0), 300_000, 1_000_000),
                make_smd_pad("3", Pt::new(1_700_000, 0), 300_000, 1_000_000),
                make_smd_pad("4", Pt::new(2_100_000, 0), 300_000, 1_000_000),
            ],
        );
        Arc::make_mut(&mut st.components).insert("J1".into(), u1);
        for (name, pads) in [("GND", vec!["1", "1_2"]), ("VBUS", vec!["2"]), ("CC1", vec!["3"])] {
            Arc::make_mut(&mut st.nets).insert(
                name.into(),
                Net {
                    name: name.into(),
                    pads: pads.into_iter().map(|p| PadRef::new("J1", p)).collect(),
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        }
        let rep = verify_board(&st);
        let bridges: Vec<&str> = rep
            .drc_errors
            .iter()
            .filter(|e| e.kind == ViolationKind::DrcMaskBridge)
            .map(|e| e.message.as_str())
            .collect();
        assert!(
            !bridges.iter().any(|m| m.contains("J1.1 and J1.1_2")),
            "same-net gang opening must not be a mask bridge: {:?}",
            bridges
        );
        assert!(
            bridges.iter().any(|m| m.contains("J1.2 and J1.3")),
            "different-net pair below the min dam must still fail: {:?}",
            bridges
        );
        assert!(
            bridges.iter().any(|m| m.contains("J1.3 and J1.4")),
            "net vs unassigned pair below the min dam must still fail: {:?}",
            bridges
        );
        assert_eq!(bridges.len(), 2, "{:?}", bridges);
    }

    #[test]
    fn test_same_footprint_hv_pad_to_pad_error() {
        let mut st = base_board(40, 40);
        let u1 = make_comp(
            "U1",
            Pt::new(20 * NM_PER_MM, 20 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, 0), 600_000, 1_000_000),
                make_smd_pad("2", Pt::new(1_270_000, 0), 600_000, 1_000_000),
            ],
        );
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st.nets).insert(
            "MAINS_L".into(),
            Net {
                name: "MAINS_L".into(),
                pads: vec![PadRef::new("U1", "1")],
                class: NetClass {
                    clearance_nm: Some(2_500_000),
                    ..Default::default()
                },
                power_source: true,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "MAINS_N".into(),
            Net {
                name: "MAINS_N".into(),
                pads: vec![PadRef::new("U1", "2")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        let rep = verify_board(&st);
        let hit = rep
            .drc_errors
            .iter()
            .find(|e| e.kind == ViolationKind::DrcClearance);
        assert!(hit.is_some(), "expected same-footprint HV pad-to-pad DrcClearance");
        assert!(hit.unwrap().hint.is_some());
    }

    #[test]
    fn test_npth_and_pth_drill_wall_clearance_and_same_net_qfn_pass() {
        let mut st = base_board(40, 40);
        // NPTH mounting hole at (10, 10) dia 3.0mm -> wall at r=1.5mm
        let mut npth_pad = make_smd_pad("1", Pt::new(0, 0), 0, 0);
        npth_pad.hole_type = HoleType::Npth;
        npth_pad.drill_nm = 3_000_000;
        let h1 = make_comp("H_M3", Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM), vec![npth_pad]);
        Arc::make_mut(&mut st.components).insert("H_M3".into(), h1);

        // Track 0.20mm wide running at x=11.75mm -> distance from wall (11.5mm) is 0.15mm (< 0.30mm NPTH!)
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(11_750_000, 8_000_000),
            b: Pt::new(11_750_000, 12_000_000),
            width_nm: 200_000,
            net: "GND".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });

        let rep = verify_board(&st);
        assert!(
            rep.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcClearance && e.message.contains("H_M3.1")),
            "expected NPTH-to-copper violation, got {:?}",
            rep.drc_errors
        );

        // Now test PTH thermal via inside same-net QFN ePad (MUST PASS!) vs foreign track (MUST FAIL!)
        let mut st2 = base_board(40, 40);
        let mut epad = make_smd_pad("epad", Pt::new(0, 0), 3_000_000, 3_000_000);
        epad.thermal_relief = false;
        let mut u1 = make_comp("U1", Pt::new(20 * NM_PER_MM, 20 * NM_PER_MM), vec![epad]);
        u1.thermal_vias.push(tracera_core::LocalThermalVia {
            local_pos: Pt::new(0, 0),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "GND".into(),
            tented_top: true,
            tented_bottom: true,
        });
        Arc::make_mut(&mut st2.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st2.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("U1", "epad")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        let rep_ok = verify_board(&st2);
        assert!(
            rep_ok.drc_errors.is_empty(),
            "same-net QFN thermal via must NOT false-fire: {:?}",
            rep_ok.drc_errors
        );

        // Add foreign track on Bottom 0.18mm from via drill wall (center at 20.0, drill_r=0.15, via_od_r=0.30):
        // With tight via or PTH pad: place foreign track on Bottom at x = 20.45mm, width=0.20mm -> dist to drill wall = 20.45 - 0.10 - 20.15 = 0.20mm (< 0.25mm!)
        Arc::make_mut(&mut st2.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(20_450_000, 18_000_000),
            b: Pt::new(20_450_000, 22_000_000),
            width_nm: 200_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        let rep_fail = verify_board(&st2);
        assert!(
            rep_fail
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcClearance && e.message.contains("drill wall")),
            "expected PTH drill-wall-to-foreign-copper violation, got {:?}",
            rep_fail.drc_errors
        );
    }

    #[test]
    fn test_cutout_and_out_of_board_copper_error() {
        let mut st = base_board(40, 40);
        let mut outline = (*st.outline.as_ref().unwrap().as_ref()).clone();
        // Cutout box [15..25] x [15..25] mm
        outline.cutouts.push(vec![
            Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM),
            Pt::new(25 * NM_PER_MM, 15 * NM_PER_MM),
            Pt::new(25 * NM_PER_MM, 25 * NM_PER_MM),
            Pt::new(15 * NM_PER_MM, 25 * NM_PER_MM),
        ]);
        st.outline = Some(Arc::new(outline));
        // Track grazing cutout edge (0.10mm away < 0.30mm)
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(14_800_000, 18 * NM_PER_MM),
            b: Pt::new(14_800_000, 22 * NM_PER_MM),
            width_nm: 200_000,
            net: "N1".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        // Track outside board completely
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(45 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(45 * NM_PER_MM, 15 * NM_PER_MM),
            width_nm: 200_000,
            net: "N2".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        let rep = verify_board(&st);
        let edge_errs: Vec<_> = rep
            .drc_errors
            .iter()
            .filter(|e| e.kind == ViolationKind::DrcEdgeClearance)
            .collect();
        assert_eq!(edge_errs.len(), 2, "expected 2 edge errors, got {:?}", edge_errs);
    }

    #[test]
    fn test_keepout_block_copper_and_block_vias() {
        let mut st = base_board(40, 40);
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "KO_CU".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                10 * NM_PER_MM,
                10 * NM_PER_MM,
                15 * NM_PER_MM,
                15 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Top,
            block_copper: true,
            block_vias: false,
            block_components: false,
            block_pour: true,
            owner_ref: None,
        });
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "KO_VIA".into(),
            shape: KeepoutShape::Circle {
                center: Pt::new(25 * NM_PER_MM, 25 * NM_PER_MM),
                radius_nm: 2 * NM_PER_MM,
            },
            layers: KeepoutLayers::Both,
            block_copper: false,
            block_pour: false,
            block_vias: true,
            block_components: false,
            owner_ref: None,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(12 * NM_PER_MM, 9 * NM_PER_MM),
            b: Pt::new(12 * NM_PER_MM, 16 * NM_PER_MM),
            width_nm: 200_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        Arc::make_mut(&mut st.vias).push(Via {
            pos: Pt::new(25 * NM_PER_MM, 25 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            tented_top: true,
            tented_bottom: true,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
        });
        let rep = verify_board(&st);
        assert!(rep.drc_errors.iter().any(|e| e.message.contains("KO_CU")));
        assert!(rep.drc_errors.iter().any(|e| e.message.contains("KO_VIA")));
    }

    #[test]
    fn test_pour_edge_clearance_and_pour_vs_pour_overlap() {
        let mut st = base_board(40, 40);
        let sq = |x0: i64, y0: i64, x1: i64, y1: i64| PourShape {
            outer: vec![
                Pt::new(x0, y0),
                Pt::new(x1, y0),
                Pt::new(x1, y1),
                Pt::new(x0, y1),
            ],
            holes: vec![],
        };
        Arc::make_mut(&mut st.pours).push(CopperPour {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            shapes: vec![sq(5 * NM_PER_MM, 5 * NM_PER_MM, 20 * NM_PER_MM, 20 * NM_PER_MM)],
            spokes: vec![],
        });
        // Track grazing pour edge at x=20.15mm (width 0.20 -> copper at 20.05 -> 0.05mm < 0.20mm!)
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(20_150_000, 8 * NM_PER_MM),
            b: Pt::new(20_150_000, 12 * NM_PER_MM),
            width_nm: 200_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        // Second overlapping pour on same layer
        Arc::make_mut(&mut st.pours).push(CopperPour {
            net: "VCC".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            shapes: vec![sq(18 * NM_PER_MM, 18 * NM_PER_MM, 30 * NM_PER_MM, 30 * NM_PER_MM)],
            spokes: vec![],
        });
        let rep = verify_board(&st);
        assert!(rep.drc_errors.iter().any(|e| e.message.contains("foreign trk#0")));
        assert!(rep.drc_errors.iter().any(|e| e.message.contains("between 'GND' and 'VCC' pours")));
    }

    #[test]
    fn test_slot_capsule_drill_to_drill_and_longitudinal_annular_ring() {
        let mut st = base_board(40, 40);
        // Slotted PTH pad: pad size (2.0mm, 1.0mm), slot (1.9mm, 0.65mm) -> longitudinal annular = 0.05mm (< 0.15mm!)
        let mut slot_pad = make_smd_pad("1", Pt::new(0, 0), 2_000_000, 1_000_000);
        slot_pad.hole_type = HoleType::Pth;
        slot_pad.drill_nm = 650_000;
        slot_pad.slot_nm = Some((1_900_000, 650_000));
        let j1 = make_comp("J1", Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM), vec![slot_pad]);
        Arc::make_mut(&mut st.components).insert("J1".into(), j1);
        // Place a via near the tip of the horizontal slot (slot center x=15, half-len=(1.9-0.65)/2=0.625, tip at 15.625, r=0.325 -> wall at 15.95mm).
        // Via at x=16.30mm (drill_r=0.15 -> wall at 16.15mm -> gap=0.20mm < 0.50mm diff-net drill-to-drill!)
        Arc::make_mut(&mut st.vias).push(Via {
            pos: Pt::new(16_300_000, 15 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "OTHER".into(),
            origin: CopperOrigin::Manual(None),
            tented_top: true,
            tented_bottom: true,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
        });
        let rep = verify_board(&st);
        assert!(
            rep.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcAnnularRing && e.message.contains("slot")),
            "expected longitudinal slot annular ring error, got {:?}",
            rep.drc_errors
        );
        assert!(
            rep.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcDrillToDrill),
            "expected capsule drill-to-drill error, got {:?}",
            rep.drc_errors
        );
    }

    #[test]
    fn test_erc_ground_aliases_out_conflict_and_nc_wired() {
        let mut st = base_board(30, 30);
        let mut pwr1 = make_smd_pad("1", Pt::new(0, 0), 500_000, 500_000);
        pwr1.pin_type = PinType::PwrIn;
        let mut out1 = make_smd_pad("2", Pt::new(1_000_000, 0), 500_000, 500_000);
        out1.pin_type = PinType::Out;
        let mut nc1 = make_smd_pad("3", Pt::new(2_000_000, 0), 500_000, 500_000);
        nc1.pin_type = PinType::Nc;

        let mut pwr2 = make_smd_pad("1", Pt::new(0, 0), 500_000, 500_000);
        pwr2.pin_type = PinType::PwrIn;
        let mut out2 = make_smd_pad("2", Pt::new(1_000_000, 0), 500_000, 500_000);
        out2.pin_type = PinType::Out;

        Arc::make_mut(&mut st.components).insert(
            "U1".into(),
            make_comp("U1", Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM), vec![pwr1, out1, nc1]),
        );
        Arc::make_mut(&mut st.components).insert(
            "U2".into(),
            make_comp("U2", Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM), vec![pwr2, out2]),
        );
        // AGND & VSS with PwrIn must NOT trigger ErcMissingPowerSource!
        Arc::make_mut(&mut st.nets).insert(
            "AGND".into(),
            Net {
                name: "AGND".into(),
                pads: vec![PadRef::new("U1", "1"), PadRef::new("U2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Out-vs-Out + wired NC
        Arc::make_mut(&mut st.nets).insert(
            "BUS".into(),
            Net {
                name: "BUS".into(),
                pads: vec![
                    PadRef::new("U1", "2"),
                    PadRef::new("U2", "2"),
                    PadRef::new("U1", "3"),
                ],
                class: NetClass::default(),
                power_source: false,
            },
        );
        let rep = verify_board(&st);
        assert!(
            !rep.erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::ErcMissingPowerSource),
            "AGND must be recognized as ground net"
        );
        assert!(rep
            .erc_errors
            .iter()
            .any(|e| e.kind == ViolationKind::ErcPowerConflict && e.message.contains("output pins")));
        assert!(rep
            .erc_errors
            .iter()
            .any(|e| e.kind == ViolationKind::ErcShort && e.message.contains("NC pin")));
    }

    #[test]
    fn test_lint_hv_coated_via_in_pad_and_stubs() {
        let mut st = base_board(40, 40);
        let mut r1 = make_comp(
            "R1",
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(-500_000, 0), 550_000, 600_000),
                make_smd_pad("2", Pt::new(500_000, 0), 550_000, 600_000),
            ],
        );
        r1.footprint_name = "R_0402".into();
        Arc::make_mut(&mut st.components).insert("R1".into(), r1);

        Arc::make_mut(&mut st.nets).insert(
            "HV".into(),
            Net {
                name: "HV".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R1", "2")],
                class: NetClass {
                    clearance_nm: Some(800_000),
                    voltage_coated_warn_v: Some(325),
                    ..Default::default()
                },
                power_source: false,
            },
        );
        // Manual via inside 0402 pad 1
        Arc::make_mut(&mut st.vias).push(Via {
            pos: Pt::new(9_500_000, 10 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "HV".into(),
            origin: CopperOrigin::Manual(None),
            tented_top: true,
            tented_bottom: true,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
        });
        // Dangling stub track
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(9_500_000, 10 * NM_PER_MM),
            b: Pt::new(9_500_000, 14 * NM_PER_MM),
            width_nm: 200_000,
            net: "HV".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        // Silk label smaller than 1.0mm -> warning
        Arc::make_mut(&mut st.labels).push(SilkLabel {
            text: "TINY".into(),
            pos: Pt::new(25 * NM_PER_MM, 25 * NM_PER_MM),
            layer: Layer::Top,
            size_nm: 700_000,
            stroke_nm: 150_000,
            rot_mdeg: 0,
            auto_refdes: None,
        });
        let rep = verify_board(&st);
        assert!(rep
            .lint_warnings
            .iter()
            .any(|w| w.kind == ViolationKind::LintHighVoltageCoated));
        assert!(rep
            .lint_warnings
            .iter()
            .any(|w| w.kind == ViolationKind::LintViaInPad));
        assert!(rep
            .lint_warnings
            .iter()
            .any(|w| w.kind == ViolationKind::LintStub));
        assert!(rep
            .lint_warnings
            .iter()
            .any(|w| w.kind == ViolationKind::DrcSilkscreen));
    }

    #[test]
    fn test_diff_pair_electrical_path_length_ignores_twin_pad_bridge() {
        let mut st = base_board(40, 40);
        // J1 has twin pads A6 & B6 bridged by 2mm stub; U1.DP is 10mm away from A6
        let j1 = make_comp(
            "J1",
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            vec![
                make_smd_pad("A6", Pt::new(0, 0), 400_000, 800_000),
                make_smd_pad("B6", Pt::new(0, 2_000_000), 400_000, 800_000),
            ],
        );
        let u1 = make_comp(
            "U1",
            Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            vec![make_smd_pad("DP", Pt::new(0, 0), 400_000, 800_000)],
        );
        Arc::make_mut(&mut st.components).insert("J1".into(), j1);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st.nets).insert(
            "USB_DP".into(),
            Net {
                name: "USB_DP".into(),
                pads: vec![
                    PadRef::new("J1", "A6"),
                    PadRef::new("J1", "B6"),
                    PadRef::new("U1", "DP"),
                ],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(10 * NM_PER_MM, 12 * NM_PER_MM),
            width_nm: 200_000,
            net: "USB_DP".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 200_000,
            net: "USB_DP".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        // True electrical path length from J1 to U1 must be 10.0 mm, NOT 12.0 mm!
        let len = net_electrical_path_length_nm(&st, "USB_DP");
        assert_eq!(len, 10 * NM_PER_MM);

        // And also verify DiffPair + PlaneIntent types compile cleanly
        let _ = (DiffPair { net_p: "USB_DP".into(), net_n: "USB_DN".into(), max_skew_nm: 500_000, gap_nm: None, impedance_ohm: None }, PlaneIntent { net: "GND".into(), layer: Layer::Bottom, clearance_nm: 200_000, thermal: true, spoke_width_nm: 250_000, bounds: None, polygon: Vec::new() });
    }

    #[test]
    fn test_connectivity_hole_edge_and_perimeter_touch() {
        let mut st = base_board(30, 30);
        // Pour outer [2..28] x [2..28] with a small hole [9.8..10.2] x [9.8..10.2] centered right on pad/via!
        // Pad is 2.0 x 2.0 mm centered at (10,10) -> center is in hole, perimeter is IN pour!
        // Via is at (20,10) with small hole [19.9..20.1] x [19.9..20.1], via OD = 0.6mm (r=0.3mm) -> perimeter IN pour!
        let hole1 = vec![
            Pt::new(9_800_000, 9_800_000),
            Pt::new(10_200_000, 9_800_000),
            Pt::new(10_200_000, 10_200_000),
            Pt::new(9_800_000, 10_200_000),
        ];
        let hole2 = vec![
            Pt::new(19_900_000, 9_900_000),
            Pt::new(20_100_000, 9_900_000),
            Pt::new(20_100_000, 10_100_000),
            Pt::new(19_900_000, 10_100_000),
        ];
        let outer = vec![
            Pt::new(2 * NM_PER_MM, 2 * NM_PER_MM),
            Pt::new(28 * NM_PER_MM, 2 * NM_PER_MM),
            Pt::new(28 * NM_PER_MM, 28 * NM_PER_MM),
            Pt::new(2 * NM_PER_MM, 28 * NM_PER_MM),
        ];
        Arc::make_mut(&mut st.pours).push(CopperPour {
            net: "GND".into(),
            layer: Layer::Top,
            clearance_nm: 200_000,
            shapes: vec![PourShape {
                outer,
                holes: vec![hole1, hole2],
            }],
            spokes: vec![],
        });
        Arc::make_mut(&mut st.components).insert(
            "U1".into(),
            make_comp(
                "U1",
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 2_000_000, 2_000_000)],
            ),
        );
        let mut u2 = make_comp(
            "U2",
            Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 1_000_000, 1_000_000)],
        );
        u2.side = Layer::Bottom;
        Arc::make_mut(&mut st.components).insert("U2".into(), u2);
        Arc::make_mut(&mut st.vias).push(Via {
            pos: Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "GND".into(),
            origin: CopperOrigin::Auto,
            tented_top: true,
            tented_bottom: true,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
        });
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("U1", "1"), PadRef::new("U2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        let (ncomp, aws) = crate::connectivity::net_connected_components(&st, "GND");
        assert_eq!(ncomp, 1, "expected 1 connected component via perimeter touch, airwires={:?}", aws);
    }

    #[test]
    fn test_lint_plane_split_decoupling_and_3_fiducials() {
        let mut st = base_board(40, 40);
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: Vec::new(),
        });
        // 4-pad fine-pitch SMD IC with 3V3 power pin and NO nearby cap (> 9mm)
        let mut fp_pad = make_smd_pad("1", Pt::new(-1_000_000, 0), 300_000, 600_000);
        fp_pad.fine_pitch = true;
        let u1 = make_comp(
            "U1",
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            vec![
                fp_pad,
                make_smd_pad("2", Pt::new(0, 0), 300_000, 600_000),
                make_smd_pad("3", Pt::new(1_000_000, 0), 300_000, 600_000),
                make_smd_pad("4", Pt::new(2_000_000, 0), 300_000, 600_000),
            ],
        );
        // Cap placed 20mm away (> 9mm)
        let c1 = make_comp(
            "C1",
            Pt::new(30 * NM_PER_MM, 30 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
        );
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st.components).insert("C1".into(), c1);
        Arc::make_mut(&mut st.nets).insert(
            "3V3".into(),
            Net {
                name: "3V3".into(),
                pads: vec![PadRef::new("U1", "1"), PadRef::new("C1", "1")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        // 10mm foreign B.Cu track (> 8mm plane-split threshold)
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(10 * NM_PER_MM, 20 * NM_PER_MM),
            b: Pt::new(20 * NM_PER_MM, 20 * NM_PER_MM),
            width_nm: 200_000,
            net: "SIG".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        let rep = verify_board(&st);
        assert!(rep.lint_warnings.iter().any(|w| w.kind == ViolationKind::LintPlaneSplit));
        assert!(rep.lint_warnings.iter().any(|w| w.kind == ViolationKind::LintDecouplingLoop));
        assert!(rep.lint_warnings.iter().any(|w| w.kind == ViolationKind::LintMissingFiducial));
    }

    #[test]
    fn test_pour_drc_enforces_net_class_clearance() {
        let mut st = base_board(40, 30);
        let sq = |x0: i64, y0: i64, x1: i64, y1: i64| PourShape {
            outer: vec![Pt::new(x0, y0), Pt::new(x1, y0), Pt::new(x1, y1), Pt::new(x0, y1)],
            holes: vec![],
        };
        let hv_class = NetClass {
            clearance_nm: Some(1_500_000),
            ..NetClass::default()
        };
        Arc::make_mut(&mut st.nets).insert(
            "HV_POUR".into(),
            Net {
                name: "HV_POUR".into(),
                pads: vec![],
                class: hv_class,
                power_source: false,
            },
        );
        // Pour declares only 0.20mm clearance, but net class requires 1.50mm!
        Arc::make_mut(&mut st.pours).push(CopperPour {
            net: "HV_POUR".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            shapes: vec![sq(4 * NM_PER_MM, 4 * NM_PER_MM, 14 * NM_PER_MM, 14 * NM_PER_MM)],
            spokes: vec![],
        });
        // Foreign LV track 0.80mm away from pour edge (0.20 < 0.80 < 1.50 -> must fail!)
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(14_900_000, 6 * NM_PER_MM),
            b: Pt::new(14_900_000, 12 * NM_PER_MM),
            width_nm: 200_000,
            net: "LV".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        // Foreign LV pour 0.80mm away on Y (y=14.8..24.0 -> 0.80 < 1.50 -> must fail!)
        Arc::make_mut(&mut st.pours).push(CopperPour {
            net: "LV_POUR".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            shapes: vec![sq(4 * NM_PER_MM, 14_800_000, 14 * NM_PER_MM, 24 * NM_PER_MM)],
            spokes: vec![],
        });
        let rep = verify_board(&st);
        assert!(
            rep.drc_errors
                .iter()
                .any(|e| e.message.contains("foreign trk#0") && e.message.contains("1.500mm")),
            "expected HV pour-vs-track clearance error, got {:?}",
            rep.drc_errors
        );
        assert!(
            rep.drc_errors.iter().any(|e| {
                e.message.contains("between 'HV_POUR' and 'LV_POUR' pours")
                    && e.message.contains("1.500mm")
            }),
            "expected HV pour-vs-pour clearance error, got {:?}",
            rep.drc_errors
        );
    }

    #[test]
    fn test_same_net_overlapping_bounded_pours_union_in_connectivity() {
        let mut st = base_board(30, 30);
        let sq = |x0: i64, y0: i64, x1: i64, y1: i64| PourShape {
            outer: vec![Pt::new(x0, y0), Pt::new(x1, y0), Pt::new(x1, y1), Pt::new(x0, y1)],
            holes: vec![],
        };
        let mut c1 = make_comp(
            "R1",
            Pt::new(6 * NM_PER_MM, 15 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
        );
        c1.side = Layer::Bottom;
        let mut c2 = make_comp(
            "R2",
            Pt::new(15 * NM_PER_MM, 24 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
        );
        c2.side = Layer::Bottom;
        Arc::make_mut(&mut st.components).insert("R1".into(), c1);
        Arc::make_mut(&mut st.components).insert("R2".into(), c2);
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Cross-overlapping (+) same-net pours where NO vertex of either is inside the other!
        Arc::make_mut(&mut st.pours).push(CopperPour {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            shapes: vec![sq(4 * NM_PER_MM, 12 * NM_PER_MM, 26 * NM_PER_MM, 18 * NM_PER_MM)],
            spokes: vec![],
        });
        Arc::make_mut(&mut st.pours).push(CopperPour {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            shapes: vec![sq(12 * NM_PER_MM, 4 * NM_PER_MM, 18 * NM_PER_MM, 26 * NM_PER_MM)],
            spokes: vec![],
        });
        let (comps, aws) = crate::connectivity::net_connected_components(&st, "GND");
        assert_eq!(comps, 1, "overlapping same-net pours must union; aws={:?}", aws);

        // Disjoint same-net pours must stay disconnected
        Arc::make_mut(&mut st.pours)[1].shapes =
            vec![sq(12 * NM_PER_MM, 20 * NM_PER_MM, 18 * NM_PER_MM, 26 * NM_PER_MM)];
        let (comps2, _) = crate::connectivity::net_connected_components(&st, "GND");
        assert_eq!(comps2, 2, "disjoint pours must remain 2 components");
    }

    #[test]
    fn test_lint_plane_split_respects_bounded_pour_bounds() {
        let mut st = base_board(40, 40);
        // Two disjoint bounded pours on Bottom: GND on left [2..16], VCC on right [24..38]
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: Some(RectNm::new(
                2 * NM_PER_MM,
                2 * NM_PER_MM,
                16 * NM_PER_MM,
                38 * NM_PER_MM,
            )),
            polygon: Vec::new(),
        });
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "VCC".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: Some(RectNm::new(
                24 * NM_PER_MM,
                2 * NM_PER_MM,
                38 * NM_PER_MM,
                38 * NM_PER_MM,
            )),
            polygon: Vec::new(),
        });
        // 12mm SIG track in the UNPOURED gap x=20 -> must NOT trigger LintPlaneSplit
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(20 * NM_PER_MM, 22 * NM_PER_MM),
            width_nm: 200_000,
            net: "SIG".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        // 12mm VCC track inside VCC's own bounded pour -> must NOT trigger LintPlaneSplit
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(30 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(30 * NM_PER_MM, 22 * NM_PER_MM),
            width_nm: 200_000,
            net: "VCC".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        let rep = verify_board(&st);
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| w.kind == ViolationKind::LintPlaneSplit),
            "unexpected LintPlaneSplit: {:?}",
            rep.lint_warnings
        );

        // Now add a 12mm VCC track cutting through GND's bounded pour at x=10 -> MUST trigger!
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(10 * NM_PER_MM, 22 * NM_PER_MM),
            width_nm: 200_000,
            net: "VCC".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        let rep2 = verify_board(&st);
        assert!(
            rep2.lint_warnings
                .iter()
                .any(|w| w.kind == ViolationKind::LintPlaneSplit),
            "expected LintPlaneSplit when VCC track crosses GND bounded pour"
        );
    }

    #[test]
    fn test_connectivity_skips_non_copper_npth_pads() {
        let mut st = base_board(30, 20);
        let mut npth = make_smd_pad("H1", Pt::new(0, 0), 2_000_000, 2_000_000);
        npth.hole_type = HoleType::Npth;
        npth.drill_nm = 2_000_000;
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R2".into(),
            make_comp(
                "R2",
                Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "MH1".into(),
            make_comp("MH1", Pt::new(25 * NM_PER_MM, 10 * NM_PER_MM), vec![npth]),
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![
                    PadRef::new("R1", "1"),
                    PadRef::new("R2", "1"),
                    PadRef::new("MH1", "H1"),
                ],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 250_000,
            net: "GND".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        let (comps, aws) = crate::connectivity::net_connected_components(&st, "GND");
        assert_eq!(comps, 1, "NPTH non-copper pad must be ignored; aws={:?}", aws);
    }

    fn base_board_6l(w_mm: i64, h_mm: i64, stackup: tracera_core::StackupKind) -> BoardState {
        let mut st = BoardState::new();
        let out = BoardOutline::rect(w_mm * NM_PER_MM, h_mm * NM_PER_MM, 1_600_000, 1)
            .with_stackup(stackup.layer_count(), stackup);
        st.outline = Some(Arc::new(out));
        st.rules = Arc::new(if stackup.layer_count() >= 8 {
            DesignRules::jlcpcb_8l()
        } else {
            DesignRules::jlcpcb_6l()
        });
        st
    }

    fn make_via(
        pos: Pt,
        drill_nm: i64,
        outer_dia_nm: i64,
        net: &str,
        start_layer: Layer,
        end_layer: Layer,
        kind: ViaKind,
    ) -> Via {
        Via {
            pos,
            drill_nm,
            outer_dia_nm,
            net: net.into(),
            origin: CopperOrigin::Manual(None),
            tented_top: true,
            tented_bottom: true,
            locked: false,
            start_layer,
            end_layer,
            kind,
            filled_capped: false,
        }
    }

    #[test]
    fn test_blind_buried_microvia_spans_aspect_ratio_and_stacked_guard() {
        use tracera_core::StackupKind;

        // 1. 6L 3313 (99.4 um outer prepreg): 100 um microvia Top->In1 PASSES aspect ratio (99.4% <= 100%)
        //    and coexists at identical XY with In4->Bottom blind via + Bottom foreign track!
        let mut st = base_board_6l(30, 30, StackupKind::Jlc06161h3313);
        Arc::make_mut(&mut st.vias).push(make_via(
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            100_000,
            200_000,
            "NET_A",
            Layer::Top,
            Layer::In1,
            ViaKind::Micro,
        ));
        Arc::make_mut(&mut st.vias).push(make_via(
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            150_000,
            350_000,
            "NET_B",
            Layer::In4,
            Layer::Bottom,
            ViaKind::Blind,
        ));
        // Second Top->In1 microvia 360 um away (wall = 260 um >= 200 um microvia min, < 300 um mechanical min!)
        Arc::make_mut(&mut st.vias).push(make_via(
            Pt::new(10_360_000, 10 * NM_PER_MM),
            100_000,
            200_000,
            "NET_C",
            Layer::Top,
            Layer::In1,
            ViaKind::Micro,
        ));
        // Foreign track on In2 directly underneath the Top->In1 microvia (disjoint layer -> MUST PASS!)
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::In2,
            a: Pt::new(8 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(12 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 150_000,
            net: "NET_D".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        let rep = verify_board(&st);
        assert!(rep.drc_errors.is_empty(), "expected clean 6L HDI DRC, got {:?}", rep.drc_errors);

        // 2. Microvia drill-to-drill below 200 um (260 um pitch -> 160 um wall) MUST fail DrcDrillToDrill
        let mut st_close = st.clone();
        Arc::make_mut(&mut st_close.vias)[2].pos = Pt::new(10_260_000, 10 * NM_PER_MM);
        let rep_close = verify_board(&st_close);
        assert!(
            rep_close
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcDrillToDrill),
            "expected microvia DrcDrillToDrill, got {:?}",
            rep_close.drc_errors
        );

        // 3. IPC-2226 pure-dielectric aspect ratio failure on Jlc06161h2116 (116 um / 100 um = 116% > 100%)
        let mut st_ar = base_board_6l(30, 30, StackupKind::Jlc06161h2116);
        Arc::make_mut(&mut st_ar.vias).push(make_via(
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            100_000,
            200_000,
            "NET_A",
            Layer::Top,
            Layer::In1,
            ViaKind::Micro,
        ));
        let rep_ar = verify_board(&st_ar);
        assert!(
            rep_ar
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcMicroviaAspect),
            "expected DrcMicroviaAspect on 2116 100um microvia, got {:?}",
            rep_ar.drc_errors
        );

        // 4. Microvia skipping a layer (Top->In2, |ΔL| == 2) MUST fail DrcMicroviaAspect
        let mut st_skip = base_board_6l(30, 30, StackupKind::Jlc06161h3313);
        Arc::make_mut(&mut st_skip.vias).push(make_via(
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            100_000,
            200_000,
            "NET_A",
            Layer::Top,
            Layer::In2,
            ViaKind::Micro,
        ));
        let rep_skip = verify_board(&st_skip);
        assert!(
            rep_skip
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcMicroviaAspect),
            "expected DrcMicroviaAspect for |ΔL|!=1 microvia, got {:?}",
            rep_skip.drc_errors
        );

        // 5. Stacked microvia guard (Top->In1 + In1->In2 at same XY)
        //    Note: give In1->In2 drill 600um so it passes core aspect ratio, isolating the stacked check!
        let mut st_stack = base_board_6l(30, 30, StackupKind::Jlc06161h3313);
        Arc::make_mut(&mut st_stack.vias).push(make_via(
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            100_000,
            200_000,
            "NET_A",
            Layer::Top,
            Layer::In1,
            ViaKind::Micro,
        ));
        Arc::make_mut(&mut st_stack.vias).push(make_via(
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            600_000,
            700_000,
            "NET_A",
            Layer::In1,
            Layer::In2,
            ViaKind::Micro,
        ));
        let rep_stack_block = verify_board(&st_stack);
        assert!(
            rep_stack_block
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcDrillToDrill && e.message.contains("stacked")),
            "expected stacked microvia DrcDrillToDrill when allow_stacked_microvias=false, got {:?}",
            rep_stack_block.drc_errors
        );

        // Enabling allow_stacked_microvias allows the stacked pair!
        Arc::make_mut(&mut st_stack.rules).allow_stacked_microvias = true;
        let rep_stack_ok = verify_board(&st_stack);
        assert!(
            !rep_stack_ok
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcDrillToDrill),
            "stacked microvia must pass when allow_stacked_microvias=true, got {:?}",
            rep_stack_ok.drc_errors
        );
    }

    #[test]
    fn test_connectivity_via_span_mask_and_z_barrel_length() {
        use tracera_core::StackupKind;

        let mut st = base_board_6l(30, 30, StackupKind::Jlc06161h3313);
        let c1 = make_comp(
            "R1",
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
        );
        let mut c2 = make_comp(
            "R2",
            Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
        );
        c2.side = Layer::Bottom;
        Arc::make_mut(&mut st.components).insert("R1".into(), c1);
        Arc::make_mut(&mut st.components).insert("R2".into(), c2);
        Arc::make_mut(&mut st.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Top track R1 -> (15, 10), microvia Top->In1 at (15, 10), Bottom track (15, 10) -> R2:
        // Microvia does NOT span Bottom, so R1 and R2 MUST remain disconnected (2 components)!
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 150_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        Arc::make_mut(&mut st.vias).push(make_via(
            Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            100_000,
            200_000,
            "SIG",
            Layer::Top,
            Layer::In1,
            ViaKind::Micro,
        ));
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 150_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        let (comps_disc, _) = crate::connectivity::net_connected_components(&st, "SIG");
        assert_eq!(comps_disc, 2, "Top->In1 microvia must NOT connect to Bottom track");

        // Now add a buried/blind via In1->Bottom at (15, 10): connects Top -> In1 -> Bottom (1 component)!
        Arc::make_mut(&mut st.vias).push(make_via(
            Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            150_000,
            350_000,
            "SIG",
            Layer::In1,
            Layer::Bottom,
            ViaKind::Blind,
        ));
        let (comps_conn, _) = crate::connectivity::net_connected_components(&st, "SIG");
        assert_eq!(comps_conn, 1, "Top->In1 + In1->Bottom vias must union via shared In1");

        // Check Z-barrel length: 5mm + 5mm + 1.6mm (full Z) = 11.6mm
        let path_len = net_electrical_path_length_nm(&st, "SIG");
        assert_eq!(path_len, 11_600_000);
    }

    #[test]
    fn test_pofv_filled_capped_via_in_pad_suppression_and_negative_bga_mask_clamp() {
        use tracera_core::StackupKind;

        let mut st = base_board_6l(30, 30, StackupKind::Jlc06161h3313);
        let mut r1 = make_comp(
            "R1",
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(-500_000, 0), 550_000, 600_000),
                make_smd_pad("2", Pt::new(500_000, 0), 550_000, 600_000),
            ],
        );
        r1.footprint_name = "R_0402".into();
        Arc::make_mut(&mut st.components).insert("R1".into(), r1);

        // SMD BGA pad with strongly negative mask_expansion_nm (larger magnitude than half pad size!)
        let mut bga_pad = make_smd_pad("A1", Pt::new(0, 0), 250_000, 250_000);
        bga_pad.shape = PadShape::Circle;
        bga_pad.mask_expansion_nm = Some(-150_000);
        let u1 = make_comp(
            "U1",
            Pt::new(20 * NM_PER_MM, 20 * NM_PER_MM),
            vec![bga_pad],
        );
        let clamped_mask = pad_mask_rect(&u1, &u1.pads[0], &st.rules);
        assert_eq!(clamped_mask.half_w, 0);
        assert_eq!(clamped_mask.half_h, 0);
        assert_eq!(clamped_mask.corner_r, 0);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);

        // POFV filled_capped through via inside R1.1 + microvia inside R1.2 + unspanned In4->Bottom blind via under R1.1
        let mut v_pofv = make_via(
            Pt::new(9_500_000, 10 * NM_PER_MM),
            150_000,
            350_000,
            "NET1",
            Layer::Top,
            Layer::Bottom,
            ViaKind::Through,
        );
        v_pofv.filled_capped = true;
        let v_micro = make_via(
            Pt::new(10_500_000, 10 * NM_PER_MM),
            100_000,
            200_000,
            "NET2",
            Layer::Top,
            Layer::In1,
            ViaKind::Micro,
        );
        let v_bot_blind = make_via(
            Pt::new(9_500_000, 10 * NM_PER_MM),
            150_000,
            350_000,
            "NET3",
            Layer::In4,
            Layer::Bottom,
            ViaKind::Blind,
        );
        Arc::make_mut(&mut st.vias).extend([v_pofv, v_micro, v_bot_blind]);

        let rep = verify_board(&st);
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| w.kind == ViolationKind::LintViaInPad),
            "POFV filled_capped, microvia, and unspanned blind via must suppress LintViaInPad: {:?}",
            rep.lint_warnings
        );
    }

    #[test]
    fn test_lint_plane_split_6l_inner_adjacent_diff_pair() {
        use tracera_core::StackupKind;

        let mut st = base_board_6l(40, 40, StackupKind::Jlc06161h3313);
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::In3,
            clearance_nm: 150_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: Vec::new(),
        });
        Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
            net_p: "DP".into(),
            net_n: "DN".into(),
            max_skew_nm: 500_000,
            gap_nm: None,
            impedance_ohm: None,
        });
        // Diff-pair track on In4 (directly adjacent to In3 plane!)
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::In4,
            a: Pt::new(10 * NM_PER_MM, 20 * NM_PER_MM),
            b: Pt::new(30 * NM_PER_MM, 20 * NM_PER_MM),
            width_nm: 150_000,
            net: "DP".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        // Foreign track on In3 plane crossing directly over In4 diff_pair
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::In3,
            a: Pt::new(20 * NM_PER_MM, 15 * NM_PER_MM),
            b: Pt::new(20 * NM_PER_MM, 25 * NM_PER_MM),
            width_nm: 150_000,
            net: "SIG".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        let rep = verify_board(&st);
        assert!(
            rep.lint_warnings.iter().any(|w| {
                w.kind == ViolationKind::LintPlaneSplit
                    && w.layer == Some(Layer::In3)
                    && w.message.contains("In4.Cu")
            }),
            "expected 6L In3 plane split warning adjacent to In4 diff pair, got {:?}",
            rep.lint_warnings
        );
    }

    #[test]
    fn test_diff_pair_gap_drc_coupled_passes_and_split_triggers() {
        let mut st = base_board(40, 25);
        let j1 = make_comp(
            "J1",
            Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, -500_000), 600_000, 400_000),
                make_smd_pad("2", Pt::new(0, 500_000), 600_000, 400_000),
            ],
        );
        let u1 = make_comp(
            "U1",
            Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, -500_000), 600_000, 400_000),
                make_smd_pad("2", Pt::new(0, 500_000), 600_000, 400_000),
            ],
        );
        Arc::make_mut(&mut st.components).insert("J1".into(), j1);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        for (net_name, pin) in [("USB_DP", "1"), ("USB_DN", "2")] {
            Arc::make_mut(&mut st.nets).insert(
                net_name.into(),
                Net {
                    name: net_name.into(),
                    pads: vec![PadRef::new("J1", pin), PadRef::new("U1", pin)],
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        }
        Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
            net_p: "USB_DP".into(),
            net_n: "USB_DN".into(),
            max_skew_nm: 500_000,
            gap_nm: Some(150_000),
            impedance_ohm: Some(90),
        });

        // 1. Properly coupled parallel tracks at exact pitch = w(0.20) + gap(0.15) = 0.35 mm
        let y_p = 12 * NM_PER_MM - 175_000;
        let y_n = 12 * NM_PER_MM + 175_000;
        let tracks_coupled = vec![
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM - 500_000),
                b: Pt::new(5_325_000, y_p),
                width_nm: 200_000,
                net: "USB_DP".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5_325_000, y_p),
                b: Pt::new(29_675_000, y_p),
                width_nm: 200_000,
                net: "USB_DP".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(29_675_000, y_p),
                b: Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM - 500_000),
                width_nm: 200_000,
                net: "USB_DP".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM + 500_000),
                b: Pt::new(5_325_000, y_n),
                width_nm: 200_000,
                net: "USB_DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5_325_000, y_n),
                b: Pt::new(29_675_000, y_n),
                width_nm: 200_000,
                net: "USB_DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(29_675_000, y_n),
                b: Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM + 500_000),
                width_nm: 200_000,
                net: "USB_DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
        ];
        *Arc::make_mut(&mut st.tracks) = tracks_coupled.clone();
        let rep_ok = verify_board(&st);
        assert_eq!(rep_ok.drc_count(), 0, "coupled drc={:?}", rep_ok.drc_errors);
        assert!(
            !rep_ok
                .lint_warnings
                .iter()
                .any(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "coupled diff pair must pass DIFF_PAIR_GAP cleanly: {:?}",
            rep_ok.lint_warnings
        );

        // 2. Intentionally split/uncoupled tracks (DN routed 2.5 mm away) -> must trigger DIFF_PAIR_GAP!
        let y_split = 15 * NM_PER_MM;
        *Arc::make_mut(&mut st.tracks) = vec![
            tracks_coupled[0].clone(),
            tracks_coupled[1].clone(),
            tracks_coupled[2].clone(),
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM + 500_000),
                b: Pt::new(7_500_000, y_split),
                width_nm: 200_000,
                net: "USB_DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(7_500_000, y_split),
                b: Pt::new(27_500_000, y_split),
                width_nm: 200_000,
                net: "USB_DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(27_500_000, y_split),
                b: Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM + 500_000),
                width_nm: 200_000,
                net: "USB_DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
        ];
        let rep_split = verify_board(&st);
        let gap_errs: Vec<_> = rep_split
            .drc_errors
            .iter()
            .filter(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP"))
            .collect();
        assert_eq!(
            gap_errs.len(),
            1,
            "expected 1 DIFF_PAIR_GAP error for split tracks, got {:?}",
            rep_split.drc_errors
        );
        assert_eq!(gap_errs[0].severity, Severity::Error);
        assert_eq!(gap_errs[0].layer, Some(Layer::Top));
        assert!(gap_errs[0].pos.is_some());
        assert!(gap_errs[0].message.contains("0.150mm"));

        // 3. Different-layer split (DN routed on Bottom via pad vias while DP stays on Top) -> must trigger DIFF_PAIR_GAP!
        for t in Arc::make_mut(&mut st.tracks).iter_mut() {
            if t.net == "USB_DN" {
                t.layer = Layer::Bottom;
            }
        }
        *Arc::make_mut(&mut st.vias) = vec![
            Via {
                pos: Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM + 500_000),
                drill_nm: 300_000,
                outer_dia_nm: 600_000,
                net: "USB_DN".into(),
                origin: CopperOrigin::Auto,
                tented_top: true,
                tented_bottom: true,
                locked: false,
                start_layer: Layer::Top,
                end_layer: Layer::Bottom,
                kind: tracera_core::ViaKind::Through,
                filled_capped: false,
            },
            Via {
                pos: Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM + 500_000),
                drill_nm: 300_000,
                outer_dia_nm: 600_000,
                net: "USB_DN".into(),
                origin: CopperOrigin::Auto,
                tented_top: true,
                tented_bottom: true,
                locked: false,
                start_layer: Layer::Top,
                end_layer: Layer::Bottom,
                kind: tracera_core::ViaKind::Through,
                filled_capped: false,
            },
        ];
        let rep_layer = verify_board(&st);
        assert!(rep_layer.airwires.is_empty(), "different-layer split must be routed with 0 airwires");
        let layer_errs: Vec<_> = rep_layer
            .drc_errors
            .iter()
            .filter(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP"))
            .collect();
        assert_eq!(
            layer_errs.len(),
            1,
            "expected 1 DIFF_PAIR_GAP error for different-layer tracks, got {:?}",
            rep_layer.drc_errors
        );
        assert!(layer_errs[0].message.contains("unpaired-layer"));

        // 4. When gap_nm is None, DIFF_PAIR_GAP is NOT emitted (zero regression on legacy pairs)
        Arc::make_mut(&mut st.diff_pairs)[0].gap_nm = None;
        let rep_none = verify_board(&st);
        assert!(
            !rep_none
                .drc_errors
                .iter()
                .any(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "gap_nm=None must not emit DIFF_PAIR_GAP: {:?}",
            rep_none.drc_errors
        );
    }

    #[test]
    fn test_p1_4_diff_pair_gap_via_transition_symmetric_detour_and_guards() {
        let mut st = base_board(40, 25);
        let j1 = make_comp(
            "J1",
            Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, -500_000), 600_000, 400_000),
                make_smd_pad("2", Pt::new(0, 500_000), 600_000, 400_000),
            ],
        );
        let u1 = make_comp(
            "U1",
            Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, -500_000), 600_000, 400_000),
                make_smd_pad("2", Pt::new(0, 500_000), 600_000, 400_000),
            ],
        );
        Arc::make_mut(&mut st.components).insert("J1".into(), j1);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        for (net_name, pin) in [("USB_DP", "1"), ("USB_DN", "2")] {
            Arc::make_mut(&mut st.nets).insert(
                net_name.into(),
                Net {
                    name: net_name.into(),
                    pads: vec![PadRef::new("J1", pin), PadRef::new("U1", pin)],
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        }
        Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
            net_p: "USB_DP".into(),
            net_n: "USB_DN".into(),
            max_skew_nm: 500_000,
            gap_nm: Some(150_000),
            impedance_ohm: Some(90),
        });

        let seg = |layer: Layer, a: Pt, b: Pt, net: &str| TrackSegment {
            layer,
            a,
            b,
            width_nm: 200_000,
            net: net.into(),
            origin: CopperOrigin::Auto,
            locked: false,
        };
        let y_p = 12 * NM_PER_MM - 175_000;
        let y_n = 12 * NM_PER_MM + 175_000;

        // 1. Matched via transition (Top -> Bottom -> Top) with brief fanout around vias -> MUST PASS!
        let mk_via = |pos: Pt, net: &str| Via {
            pos,
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: net.into(),
            origin: CopperOrigin::Auto,
            tented_top: true,
            tented_bottom: true,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
        };
        let via_p = Pt::new(17_500_000, 12 * NM_PER_MM - 600_000);
        let via_n = Pt::new(17_500_000, 12 * NM_PER_MM + 600_000);
        let via_p2 = Pt::new(28_000_000, 12 * NM_PER_MM - 600_000);
        let via_n2 = Pt::new(28_000_000, 12 * NM_PER_MM + 600_000);
        *Arc::make_mut(&mut st.vias) = vec![
            mk_via(via_p, "USB_DP"),
            mk_via(via_n, "USB_DN"),
            mk_via(via_p2, "USB_DP"),
            mk_via(via_n2, "USB_DN"),
        ];
        *Arc::make_mut(&mut st.tracks) = vec![
            // DP
            seg(Layer::Top, Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM - 500_000), Pt::new(5_325_000, y_p), "USB_DP"),
            seg(Layer::Top, Pt::new(5_325_000, y_p), Pt::new(16_800_000, y_p), "USB_DP"),
            seg(Layer::Top, Pt::new(16_800_000, y_p), via_p, "USB_DP"),
            seg(Layer::Bottom, via_p, Pt::new(18_200_000, y_p), "USB_DP"),
            seg(Layer::Bottom, Pt::new(18_200_000, y_p), Pt::new(27_300_000, y_p), "USB_DP"),
            seg(Layer::Bottom, Pt::new(27_300_000, y_p), via_p2, "USB_DP"),
            seg(Layer::Top, via_p2, Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM - 500_000), "USB_DP"),
            // DN
            seg(Layer::Top, Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM + 500_000), Pt::new(5_325_000, y_n), "USB_DN"),
            seg(Layer::Top, Pt::new(5_325_000, y_n), Pt::new(16_800_000, y_n), "USB_DN"),
            seg(Layer::Top, Pt::new(16_800_000, y_n), via_n, "USB_DN"),
            seg(Layer::Bottom, via_n, Pt::new(18_200_000, y_n), "USB_DN"),
            seg(Layer::Bottom, Pt::new(18_200_000, y_n), Pt::new(27_300_000, y_n), "USB_DN"),
            seg(Layer::Bottom, Pt::new(27_300_000, y_n), via_n2, "USB_DN"),
            seg(Layer::Top, via_n2, Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM + 500_000), "USB_DN"),
        ];
        let rep_via = verify_board(&st);
        assert!(rep_via.airwires.is_empty(), "via test airwires={:?}", rep_via.airwires);
        assert!(
            !rep_via
                .drc_errors
                .iter()
                .any(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "matched via transition must not trigger DIFF_PAIR_GAP: {:?}",
            rep_via.drc_errors
        );

        // 2. net_n-only detour: DP stays straight & 100% coupled to main DN segment, while DN has an
        // extra 12mm uncoupled detour branch/loop -> MUST catch DIFF_PAIR_GAP in BOTH (P,N) and (N,P) orders!
        Arc::make_mut(&mut st.vias).clear();
        *Arc::make_mut(&mut st.tracks) = vec![
            // DP straight trunk (24mm coupled)
            seg(Layer::Top, Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM - 500_000), Pt::new(5_325_000, y_p), "USB_DP"),
            seg(Layer::Top, Pt::new(5_325_000, y_p), Pt::new(29_675_000, y_p), "USB_DP"),
            seg(Layer::Top, Pt::new(29_675_000, y_p), Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM - 500_000), "USB_DP"),
            // DN coupled along entire DP trunk PLUS a 14mm uncoupled detour loop down to y=18mm!
            seg(Layer::Top, Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM + 500_000), Pt::new(5_325_000, y_n), "USB_DN"),
            seg(Layer::Top, Pt::new(5_325_000, y_n), Pt::new(29_675_000, y_n), "USB_DN"),
            seg(Layer::Top, Pt::new(29_675_000, y_n), Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM + 500_000), "USB_DN"),
            seg(Layer::Top, Pt::new(12 * NM_PER_MM, y_n), Pt::new(12 * NM_PER_MM, 18 * NM_PER_MM), "USB_DN"),
            seg(Layer::Top, Pt::new(12 * NM_PER_MM, 18 * NM_PER_MM), Pt::new(20 * NM_PER_MM, 18 * NM_PER_MM), "USB_DN"),
            seg(Layer::Top, Pt::new(20 * NM_PER_MM, 18 * NM_PER_MM), Pt::new(20 * NM_PER_MM, y_n), "USB_DN"),
        ];
        let rep_detour_pn = verify_board(&st);
        let w_pn: Vec<_> = rep_detour_pn
            .drc_errors
            .iter()
            .filter(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP"))
            .collect();
        assert_eq!(w_pn.len(), 1, "net_n-only detour must trigger DIFF_PAIR_GAP: {:?}", rep_detour_pn.drc_errors);

        // Swap (net_p, net_n) -> must produce identical detection (order-independent!)
        {
            let dp = &mut Arc::make_mut(&mut st.diff_pairs)[0];
            std::mem::swap(&mut dp.net_p, &mut dp.net_n);
        }
        let rep_detour_np = verify_board(&st);
        let w_np: Vec<_> = rep_detour_np
            .drc_errors
            .iter()
            .filter(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP"))
            .collect();
        assert_eq!(w_np.len(), 1, "swapped order must also trigger DIFF_PAIR_GAP");
        assert_eq!(w_pn[0].pos, w_np[0].pos, "worst point must be order-independent");

        // 3. Unrouted net (airwire present on USB_DN) -> NO false positive DIFF_PAIR_GAP!
        Arc::make_mut(&mut st.tracks).retain(|t| !(t.net == "USB_DN" && t.b.x == 30 * NM_PER_MM));
        let rep_unrouted = verify_board(&st);
        assert!(!rep_unrouted.airwires.is_empty(), "expected airwire after dropping DN tail");
        assert!(
            !rep_unrouted
                .drc_errors
                .iter()
                .any(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "unrouted diff pair must not emit false-positive DIFF_PAIR_GAP: {:?}",
            rep_unrouted.drc_errors
        );

        // 4. Self-pair (net_p == net_n) -> NO false positive DIFF_PAIR_GAP!
        Arc::make_mut(&mut st.tracks).push(seg(
            Layer::Top,
            Pt::new(29_675_000, y_n),
            Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM + 500_000),
            "USB_DN",
        ));
        Arc::make_mut(&mut st.diff_pairs)[0].net_p = "USB_DN".into();
        Arc::make_mut(&mut st.diff_pairs)[0].net_n = "USB_DN".into();
        let rep_self = verify_board(&st);
        assert!(
            !rep_self
                .drc_errors
                .iter()
                .any(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "self-pair must not emit DIFF_PAIR_GAP: {:?}",
            rep_self.drc_errors
        );
    }

    #[test]
    fn test_v211_erc_unconnected_pin_hint_and_unused_nc_zero_erc() {
        let mut st = base_board(30, 20);
        let j1 = make_comp(
            "J1",
            Pt::new(8 * NM_PER_MM, 10 * NM_PER_MM),
            vec![
                make_smd_pad("A1", Pt::new(0, 0), 400_000, 400_000),
                make_smd_pad("A4", Pt::new(1_000_000, 0), 400_000, 400_000),
                make_smd_pad("A5", Pt::new(2_000_000, 0), 400_000, 400_000),
                make_smd_pad("A6", Pt::new(3_000_000, 0), 400_000, 400_000),
                make_smd_pad("A8", Pt::new(4_000_000, 0), 400_000, 400_000),
            ],
        );
        let r1 = make_comp(
            "R1",
            Pt::new(18 * NM_PER_MM, 10 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, 0), 400_000, 400_000),
                make_smd_pad("2", Pt::new(1_500_000, 0), 400_000, 400_000),
            ],
        );
        let r2 = make_comp(
            "R2",
            Pt::new(18 * NM_PER_MM, 14 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, 0), 400_000, 400_000),
                make_smd_pad("2", Pt::new(1_500_000, 0), 400_000, 400_000),
            ],
        );
        Arc::make_mut(&mut st.components).insert("J1".into(), j1);
        Arc::make_mut(&mut st.components).insert("R1".into(), r1);
        Arc::make_mut(&mut st.components).insert("R2".into(), r2);
        Arc::make_mut(&mut st.nets).insert(
            "VBUS".into(),
            Net {
                name: "VBUS".into(),
                pads: vec![PadRef::new("J1", "A4"), PadRef::new("R1", "1")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![
                    PadRef::new("J1", "A1"),
                    PadRef::new("R1", "2"),
                    PadRef::new("R2", "2"),
                ],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "CC1".into(),
            Net {
                name: "CC1".into(),
                pads: vec![PadRef::new("J1", "A5"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );

        // 1. Before NC marks: A6 and A8 emit ErcUnconnectedPin with actionable unused_nc()/nc() hint
        let rep1 = verify_board(&st);
        assert_eq!(rep1.erc_errors.len(), 2, "expected 2 unconnected ERC errors: {:?}", rep1.erc_errors);
        let a6_err = rep1
            .erc_errors
            .iter()
            .find(|e| e.pad_id.as_deref() == Some("A6"))
            .expect("expected A6 ERC error");
        assert_eq!(a6_err.kind, ViolationKind::ErcUnconnectedPin);
        assert_eq!(
            a6_err.message,
            "unconnected pin J1.A6 (add | unused_nc() or | nc(\"A6\"))"
        );
        assert!(
            a6_err.hint.as_deref().unwrap_or("").contains("| unused_nc()"),
            "hint should mention unused_nc(): {:?}",
            a6_err.hint
        );

        // 2. After marking unused pads A6 & A8 in nc_pads -> ERC = 0!
        let comps = Arc::make_mut(&mut st.components);
        let j1_mut = comps.get_mut("J1").unwrap();
        j1_mut.nc_pads.insert("A6".into());
        j1_mut.nc_pads.insert("A8".into());
        let rep2 = verify_board(&st);
        assert!(
            rep2.erc_errors.is_empty(),
            "expected ERC=0 after marking unused pads NC: {:?}",
            rep2.erc_errors
        );

        // 3. 2-pin passive unconnected pin suggests net_add(...) rather than nc()
        let mut r3 = st.components["R1"].clone();
        r3.refdes = "R3".into();
        r3.pos = Pt::new(15_000_000, 15_000_000);
        Arc::make_mut(&mut st.components).insert("R3".into(), r3);
        let rep3 = verify_board(&st);
        let r3_err = rep3
            .erc_errors
            .iter()
            .find(|e| e.refdes.as_deref() == Some("R3"))
            .expect("expected R3 unconnected ERC error");
        assert!(
            r3_err.message.contains("wire via net_add(...)"),
            "2-pin passive ERC should suggest net_add: {}",
            r3_err.message
        );

        // 4. Overhanging connector rotated backwards so its copper pads lie outside board outline
        // MUST emit DrcEdgeClearance with actionable hint!
        let mut j_bad = st.components["J1"].clone();
        j_bad.refdes = "J_BAD".into();
        j_bad.allow_edge_overhang = true;
        j_bad.pos = Pt::new(-5_000_000, 10_000_000);
        Arc::make_mut(&mut st.components).insert("J_BAD".into(), j_bad);
        let rep4 = verify_board(&st);
        assert!(
            rep4.drc_errors.iter().any(|e| {
                e.kind == ViolationKind::DrcEdgeClearance
                    && e.message.contains("J_BAD")
                    && e.message.contains("remove | rot(...)")
            }),
            "overhanging connector with pads outside board must emit DrcEdgeClearance: {:?}",
            rep4.drc_errors
        );

        // 5. Fiducial contrast-ring clearance parity with KiCad 8/9: a via crowding a fiducial's
        //    expanded mask ring (0.65 mm clearance) MUST emit DrcClearance in Tracera DRC!
        let mut st_fid = BoardState::new();
        st_fid.rules = Arc::new(DesignRules::jlcpcb_8l());
        let mut out_fid = BoardOutline::rect(30_000_000, 30_000_000, 1_600_000, 1);
        out_fid.layer_count = 8;
        st_fid.outline = Some(Arc::new(out_fid));
        let mut fid_pad = make_smd_pad("1", Pt::new(0, 0), 1_000_000, 1_000_000);
        fid_pad.shape = PadShape::Circle;
        fid_pad.mask_expansion_nm = Some(500_000);
        fid_pad.pin_type = PinType::Nc;
        let mut fid = make_comp("FID1", Pt::new(6_680_000, 5_000_000), vec![fid_pad]);
        fid.nc_pads.insert("1".into());
        Arc::make_mut(&mut st_fid.components).insert("FID1".into(), fid);
        let mut mv = Via::through(Pt::new(6_000_000, 6_000_000), 100_000, 200_000, "GND".into(), CopperOrigin::Manual(None));
        mv.kind = ViaKind::Micro;
        mv.start_layer = Layer::Top;
        mv.end_layer = Layer::In1;
        Arc::make_mut(&mut st_fid.vias).push(mv);
        let rep_fid = verify_board(&st_fid);
        assert!(
            rep_fid.drc_errors.iter().any(|e| {
                e.kind == ViolationKind::DrcClearance && e.message.contains("FID1.1")
            }),
            "via crowding fiducial contrast ring (0.609mm < 0.650mm) must fail Tracera DRC for KiCad parity: {:?}",
            rep_fid.drc_errors
        );

        // 6. Actionable MCP-delta net_remove() hints on ErcSinglePinNet & ErcShort
        let mut st_erc_h = st.clone();
        Arc::make_mut(&mut st_erc_h.nets).insert(
            "STRAY".into(),
            Net {
                name: "STRAY".into(),
                pads: vec![PadRef::new("R1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        let rep_eh = verify_board(&st_erc_h);
        assert!(
            rep_eh.erc_errors.iter().any(|e| e.kind == ViolationKind::ErcSinglePinNet && e.message.contains("net_remove(")),
            "ErcSinglePinNet must include net_remove hint: {:?}",
            rep_eh.erc_errors
        );
        assert!(
            rep_eh.erc_errors.iter().any(|e| e.kind == ViolationKind::ErcShort && e.message.contains("net_remove(")),
            "ErcShort must include net_remove hint: {:?}",
            rep_eh.erc_errors
        );
    }

    #[test]
    fn test_lint_placement_spans_high_current_usb_xtal_and_sw() {
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        st.outline = Some(Arc::new(BoardOutline::rect(80_000_000, 60_000_000, 1_600_000, 1)));
        let mk = |refdes: &str, x_mm: i64, y_mm: i64| {
            make_comp(
                refdes,
                Pt::new(x_mm * 1_000_000, y_mm * 1_000_000),
                vec![
                    make_smd_pad("1", Pt::new(-900_000, 0), 1_000_000, 1_400_000),
                    make_smd_pad("2", Pt::new(900_000, 0), 1_000_000, 1_400_000),
                ],
            )
        };
        for c in [
            mk("Q4", 8, 10),
            mk("J2", 70, 50),
            mk("J3", 10, 50),
            mk("U3", 65, 10),
            mk("Y1", 40, 50),
            mk("U1", 20, 30),
            mk("L1", 45, 30),
        ] {
            Arc::make_mut(&mut st.components).insert(c.refdes.clone(), c);
        }
        let hc_class = NetClass {
            current_ma: Some(4_000),
            width_nm: Some(1_000_000),
            ..Default::default()
        };
        for (name, pads, class) in [
            ("24V", vec![PadRef::new("Q4", "1"), PadRef::new("J2", "1")], hc_class),
            ("USB_DP", vec![PadRef::new("J3", "1"), PadRef::new("U3", "1")], NetClass::default()),
            ("XTAL_32K", vec![PadRef::new("Y1", "1"), PadRef::new("U3", "2")], NetClass::default()),
            ("PH", vec![PadRef::new("U1", "1"), PadRef::new("L1", "1")], NetClass::default()),
        ] {
            Arc::make_mut(&mut st.nets).insert(
                name.into(),
                Net { name: name.into(), pads, class, power_source: name == "24V" },
            );
        }
        let rep = verify_board(&st);
        let spans: Vec<&str> = rep
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::LintPlacementSpan)
            .map(|w| w.message.as_str())
            .collect();
        assert!(spans.iter().any(|m| m.contains("'24V'")), "expected high-current span lint: {spans:?}");
        assert!(spans.iter().any(|m| m.contains("'USB_DP'")), "expected USB proximity lint: {spans:?}");
        assert!(spans.iter().any(|m| m.contains("'XTAL_32K'")), "expected XTAL proximity lint: {spans:?}");
        assert!(spans.iter().any(|m| m.contains("'PH'")), "expected buck SW hot-loop lint: {spans:?}");
    }

    #[test]
    fn test_t1_4um_gap_and_tangency_are_unrouted() {
        let mut st = base_board(30, 20);
        let c1 = make_comp(
            "R1",
            Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
        );
        let c2 = make_comp(
            "R2",
            Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
        );
        Arc::make_mut(&mut st.components).insert("R1".into(), c1);
        Arc::make_mut(&mut st.components).insert("R2".into(), c2);
        Arc::make_mut(&mut st.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Two 0.20mm tracks (half_w = 100_000 nm) with a 4 um copper gap:
        // seg1 ends at x = 12_000_000 (copper right edge 12_100_000)
        // seg2 starts at x = 12_204_000 (copper left edge 12_104_000) -> 4 um gap!
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(12_000_000, 10 * NM_PER_MM),
            width_nm: 200_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(12_204_000, 10 * NM_PER_MM),
            b: Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 200_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        let rep = verify_board(&st);
        assert_eq!(
            rep.airwires.len(),
            1,
            "4 um open copper gap must be reported as UNROUTED"
        );

        // Strictly tangent (0 overlap: 12_200_000) must also fail connectivity
        Arc::make_mut(&mut st.tracks)[1].a.x = 12_200_000;
        let rep_tan = verify_board(&st);
        assert_eq!(
            rep_tan.airwires.len(),
            1,
            "zero-overlap tangent tracks must be reported as UNROUTED"
        );

        // Overlapping by 1 um (12_199_000) connects cleanly
        Arc::make_mut(&mut st.tracks)[1].a.x = 12_199_000;
        let rep_ok = verify_board(&st);
        assert!(
            rep_ok.airwires.is_empty(),
            "overlapping tracks must connect cleanly"
        );
    }

    #[test]
    fn test_t2_same_footprint_shorted_pads_fail_drc_with_negative_mask() {
        let mut st = base_board(30, 20);
        // Overlapping different-net pads on same custom footprint with negative mask=
        let mut p1 = make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000);
        let mut p2 = make_smd_pad("2", Pt::new(300_000, 0), 600_000, 600_000); // overlaps p1!
        p1.mask_expansion_nm = Some(-500_000);
        p2.mask_expansion_nm = Some(-500_000);
        // Also test sub-fab 0.04 mm gap on pads 3 & 4 with negative mask=
        let mut p3 = make_smd_pad("3", Pt::new(3_000_000, 0), 600_000, 600_000);
        let mut p4 = make_smd_pad("4", Pt::new(3_640_000, 0), 600_000, 600_000); // 40 um gap!
        p3.mask_expansion_nm = Some(-500_000);
        p4.mask_expansion_nm = Some(-500_000);
        let u1 = make_comp("U1", Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM), vec![p1, p2, p3, p4]);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        for (net_name, pid) in [("N1", "1"), ("N2", "2"), ("N3", "3"), ("N4", "4")] {
            Arc::make_mut(&mut st.nets).insert(
                net_name.into(),
                Net {
                    name: net_name.into(),
                    pads: vec![PadRef::new("U1", pid)],
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        }
        let rep = verify_board(&st);
        let clr_errs: Vec<_> = rep
            .drc_errors
            .iter()
            .filter(|e| e.kind == ViolationKind::DrcClearance)
            .collect();
        assert!(
            clr_errs.iter().any(|e| e.message.contains("U1.1") && e.message.contains("U1.2")),
            "overlapping same-footprint pads must fail DrcClearance even with negative mask: {clr_errs:?}"
        );
        assert!(
            clr_errs.iter().any(|e| e.message.contains("U1.3") && e.message.contains("U1.4")),
            "40 um same-footprint pad gap must fail DrcClearance even with negative mask: {clr_errs:?}"
        );
    }

    #[test]
    fn test_t8_hole_to_board_edge_clearance_rect_and_poly() {
        let make_npth = |refdes: &str, pos: Pt, dia_nm: i64| {
            let mut pad = make_smd_pad("1", Pt::new(0, 0), dia_nm, dia_nm);
            pad.shape = PadShape::Circle;
            pad.hole_type = HoleType::Npth;
            pad.drill_nm = dia_nm;
            pad.pin_type = PinType::Nc;
            let mut c = make_comp(refdes, pos, vec![pad]);
            c.mount_type = MountType::Mech;
            c.dnp = true;
            c
        };

        // 1. Rectangular board: mounting hole breaking out of edge vs properly inset
        let mut st = base_board(30, 20);
        // Center at (1.0, 10.0) with 3.2mm drill -> radius 1.6mm breaks out past x=0!
        Arc::make_mut(&mut st.components).insert(
            "H_OUT".into(),
            make_npth("H_OUT", Pt::new(1_000_000, 10_000_000), 3_200_000),
        );
        // Center at (1.7, 10.0) with 3.2mm drill -> 0.10mm from edge < 0.30mm!
        Arc::make_mut(&mut st.components).insert(
            "H_CLOSE".into(),
            make_npth("H_CLOSE", Pt::new(28_300_000, 10_000_000), 3_200_000),
        );
        // Properly inset hole at (15.0, 10.0)
        Arc::make_mut(&mut st.components).insert(
            "H_OK".into(),
            make_npth("H_OK", Pt::new(15_000_000, 10_000_000), 3_200_000),
        );
        let rep = verify_board(&st);
        assert!(
            rep.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcEdgeClearance && e.message.contains("H_OUT")),
            "hole breaking out of board edge must fail DRC: {:?}",
            rep.drc_errors
        );
        assert!(
            rep.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcEdgeClearance && e.message.contains("H_CLOSE")),
            "hole violating edge clearance must fail DRC: {:?}",
            rep.drc_errors
        );
        assert!(
            !rep.drc_errors.iter().any(|e| e.message.contains("H_OK")),
            "well-inset hole must pass DRC: {:?}",
            rep.drc_errors
        );

        // 2. Concave L-shaped polygon: hole in the concave notch (inside bbox, outside polygon)
        let mut st_poly = base_board(30, 30);
        let mut ol = (*st_poly.outline.as_ref().unwrap().as_ref()).clone();
        ol.outer = vec![
            Pt::new(0, 0),
            Pt::new(30 * NM_PER_MM, 0),
            Pt::new(30 * NM_PER_MM, 15 * NM_PER_MM),
            Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM),
            Pt::new(15 * NM_PER_MM, 30 * NM_PER_MM),
            Pt::new(0, 30 * NM_PER_MM),
        ];
        st_poly.outline = Some(Arc::new(ol));
        Arc::make_mut(&mut st_poly.components).insert(
            "H_NOTCH".into(),
            make_npth("H_NOTCH", Pt::new(25 * NM_PER_MM, 25 * NM_PER_MM), 3_200_000),
        );
        let rep_poly = verify_board(&st_poly);
        assert!(
            rep_poly
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcEdgeClearance && e.message.contains("H_NOTCH")),
            "hole outside concave polygon outline must fail DRC: {:?}",
            rep_poly.drc_errors
        );
    }

    #[test]
    fn test_hardening_r1_a1_a2_a3_a4_a5() {
        let make_pad = make_smd_pad;
        // --- A1: Negative mask sealing pad & negative mask clamping in DrcMaskBridge ---
        let mut st = base_board(30, 20);
        let mut p1 = make_pad("1", Pt::new(0, 0), 500_000, 500_000);
        p1.mask_expansion_nm = Some(-250_000); // 500 + 2*(-250) = 0 -> sealed!
        let mut p2 = make_pad("2", Pt::new(550_000, 0), 500_000, 500_000); // 0.05 mm cu_gap < 0.08 mm dam
        p2.mask_expansion_nm = Some(-100_000); // negative mask must NOT inflate dam!
        Arc::make_mut(&mut st.components).insert(
            "U1".into(),
            make_comp("U1", Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM), vec![p1, p2]),
        );
        let rep = verify_board(&st);
        assert!(
            rep.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcMaskBridge && e.message.contains("sealed")),
            "sealed pad must emit DrcMaskBridge error: {:?}",
            rep.drc_errors
        );
        assert!(
            rep.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcMaskBridge && e.message.contains("dam")),
            "negative mask must not hide mask bridge: {:?}",
            rep.drc_errors
        );

        // --- A2: allow_edge_overhang still enforces cutouts & NPTH outer clearance ---
        let mut st2 = base_board(30, 20);
        let mut ol = (*st2.outline.as_ref().unwrap().as_ref()).clone();
        ol.cutouts.push(vec![
            Pt::new(12 * NM_PER_MM, 8 * NM_PER_MM),
            Pt::new(18 * NM_PER_MM, 8 * NM_PER_MM),
            Pt::new(18 * NM_PER_MM, 12 * NM_PER_MM),
            Pt::new(12 * NM_PER_MM, 12 * NM_PER_MM),
        ]);
        st2.outline = Some(Arc::new(ol));
        let mut npth = make_pad("PEG", Pt::new(-14_500_000, 0), 0, 0);
        npth.hole_type = HoleType::Npth;
        npth.drill_nm = 600_000; // center at x=0.5mm, r=0.3mm -> 0.2mm < 0.3mm edge clearance!
        let pad_in_cut = make_pad("1", Pt::new(0, 0), 500_000, 500_000); // sits at (15, 10) inside cutout!
        let mut j = make_comp(
            "J1",
            Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            vec![pad_in_cut, npth],
        );
        j.allow_edge_overhang = true;
        Arc::make_mut(&mut st2.components).insert("J1".into(), j);
        let rep2 = verify_board(&st2);
        assert!(
            rep2.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcEdgeClearance && e.message.contains("J1.1")),
            "overhanging connector pad inside cutout must fail DRC: {:?}",
            rep2.drc_errors
        );
        assert!(
            rep2.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcEdgeClearance && e.message.contains("J1.PEG")),
            "overhanging connector NPTH close to edge must fail DRC: {:?}",
            rep2.drc_errors
        );

        // --- A3: Pour vs outline.outer and outline.cutouts ---
        let mut st3 = base_board(30, 20);
        let mut ol3 = (*st3.outline.as_ref().unwrap().as_ref()).clone();
        ol3.cutouts.push(vec![
            Pt::new(12 * NM_PER_MM, 8 * NM_PER_MM),
            Pt::new(18 * NM_PER_MM, 8 * NM_PER_MM),
            Pt::new(18 * NM_PER_MM, 12 * NM_PER_MM),
            Pt::new(12 * NM_PER_MM, 12 * NM_PER_MM),
        ]);
        st3.outline = Some(Arc::new(ol3));
        // Pour too close to outer edge (0.1 mm < 0.3 mm) and covering cutout
        Arc::make_mut(&mut st3.pours).push(tracera_core::CopperPour {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            shapes: vec![PourShape {
                outer: vec![
                    Pt::new(100_000, 100_000),
                    Pt::new(29_900_000, 100_000),
                    Pt::new(29_900_000, 19_900_000),
                    Pt::new(100_000, 19_900_000),
                ],
                holes: vec![],
            }],
            spokes: vec![],
        });
        let rep3 = verify_board(&st3);
        assert!(
            rep3.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcEdgeClearance && e.message.contains("pour")),
            "pour violating edge clearance must fail DRC: {:?}",
            rep3.drc_errors
        );
        // Properly inset from outer edge, but still covering the cutout
        Arc::make_mut(&mut st3.pours)[0].shapes[0].outer = vec![
            Pt::new(1_000_000, 1_000_000),
            Pt::new(29_000_000, 1_000_000),
            Pt::new(29_000_000, 19_000_000),
            Pt::new(1_000_000, 19_000_000),
        ];
        let rep3b = verify_board(&st3);
        assert!(
            rep3b
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcEdgeClearance && e.message.contains("cutout")),
            "pour covering cutout must fail DRC: {:?}",
            rep3b.drc_errors
        );

        // --- A4: Strict overlap connectivity (zero-overlap tangency rejected; narrow pour finger detected) ---
        // (1) Pad-Pad zero-overlap tangency vs 10um overlap
        let mut st4 = base_board(30, 20);
        Arc::make_mut(&mut st4.components).insert(
            "A".into(),
            make_comp(
                "A",
                Pt::new(10_000_000, 10_000_000),
                vec![make_pad("1", Pt::new(0, 0), 1_000_000, 1_000_000)],
            ),
        );
        Arc::make_mut(&mut st4.components).insert(
            "B".into(),
            make_comp(
                "B",
                Pt::new(11_000_000, 10_000_000),
                vec![make_pad("1", Pt::new(0, 0), 1_000_000, 1_000_000)],
            ),
        );
        Arc::make_mut(&mut st4.nets).insert(
            "N1".into(),
            Net {
                name: "N1".into(),
                pads: vec![PadRef::new("A", "1"), PadRef::new("B", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        assert_eq!(compute_airwires(&st4).len(), 1, "zero-overlap tangent pads must stay unrouted");
        // (2) Track kissing pour outer edge at exact half_w -> unrouted
        let mut st4t = base_board(30, 20);
        Arc::make_mut(&mut st4t.components).insert(
            "A".into(),
            make_comp(
                "A",
                Pt::new(5_000_000, 10_000_000),
                vec![make_pad("1", Pt::new(0, 0), 1_000_000, 1_000_000)],
            ),
        );
        Arc::make_mut(&mut st4t.components).insert(
            "B".into(),
            make_comp(
                "B",
                Pt::new(20_000_000, 10_000_000),
                vec![make_pad("1", Pt::new(0, 0), 1_000_000, 1_000_000)],
            ),
        );
        Arc::make_mut(&mut st4t.nets).insert(
            "N1".into(),
            Net {
                name: "N1".into(),
                pads: vec![PadRef::new("A", "1"), PadRef::new("B", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st4t.pours).push(tracera_core::CopperPour {
            net: "N1".into(),
            layer: Layer::Top,
            clearance_nm: 200_000,
            shapes: vec![PourShape {
                outer: vec![
                    Pt::new(15_000_000, 8_000_000),
                    Pt::new(22_000_000, 8_000_000),
                    Pt::new(22_000_000, 12_000_000),
                    Pt::new(15_000_000, 12_000_000),
                ],
                holes: vec![],
            }],
            spokes: vec![],
        });
        // Track width 0.2mm (half_w=0.1mm) ending at x=14.9mm -> distance to pour x=15.0mm is exact 0.1mm!
        Arc::make_mut(&mut st4t.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(5_000_000, 10_000_000),
            b: Pt::new(14_900_000, 10_000_000),
            width_nm: 200_000,
            net: "N1".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        assert_eq!(compute_airwires(&st4t).len(), 1, "track tangent to pour at dist==half_w must stay unrouted");
        // (3) Two pours touching only at a single corner vertex (checkerboard) -> unrouted
        Arc::make_mut(&mut st4t.tracks).clear();
        Arc::make_mut(&mut st4t.pours)[0].shapes = vec![
            PourShape {
                outer: vec![
                    Pt::new(4_000_000, 9_000_000),
                    Pt::new(12_000_000, 9_000_000),
                    Pt::new(12_000_000, 11_000_000),
                    Pt::new(4_000_000, 11_000_000),
                ],
                holes: vec![],
            },
            PourShape {
                outer: vec![
                    Pt::new(12_000_000, 11_000_000),
                    Pt::new(22_000_000, 11_000_000),
                    Pt::new(22_000_000, 13_000_000),
                    Pt::new(12_000_000, 13_000_000),
                ],
                holes: vec![],
            },
        ];
        Arc::make_mut(&mut st4t.components).get_mut("B").unwrap().pos = Pt::new(20_000_000, 12_000_000);
        assert_eq!(compute_airwires(&st4t).len(), 1, "corner-tangent pours must stay unrouted");
        // (4) Narrow pour finger entering pad between the 8 cardinal/corner perimeter probes -> CONNECTED!
        let mut st4n = base_board(30, 20);
        Arc::make_mut(&mut st4n.components).insert(
            "A".into(),
            make_comp(
                "A",
                Pt::new(10_000_000, 10_000_000),
                vec![make_pad("1", Pt::new(0, 0), 2_000_000, 2_000_000)],
            ),
        );
        Arc::make_mut(&mut st4n.components).insert(
            "B".into(),
            make_comp(
                "B",
                Pt::new(20_000_000, 10_000_000),
                vec![make_pad("1", Pt::new(0, 0), 1_000_000, 1_000_000)],
            ),
        );
        Arc::make_mut(&mut st4n.nets).insert(
            "N1".into(),
            Net {
                name: "N1".into(),
                pads: vec![PadRef::new("A", "1"), PadRef::new("B", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Pad A spans [9..11] x [9..11]; narrow finger enters at y=[10.35..10.45] (between y=10 and y=11!)
        Arc::make_mut(&mut st4n.pours).push(tracera_core::CopperPour {
            net: "N1".into(),
            layer: Layer::Top,
            clearance_nm: 200_000,
            shapes: vec![PourShape {
                outer: vec![
                    Pt::new(10_800_000, 10_350_000),
                    Pt::new(21_000_000, 10_350_000),
                    Pt::new(21_000_000, 10_450_000),
                    Pt::new(10_800_000, 10_450_000),
                ],
                holes: vec![],
            }],
            spokes: vec![],
        });
        assert!(compute_airwires(&st4n).is_empty(), "narrow pour finger overlapping pad must connect");

        // --- A5: Same-fp drill overlap, dot-in-refdes, non-fine-pitch 0.11mm, H_ keepout, stacked blind+buried, THT mask bridge, off-board label ---
        let mut st5 = base_board(30, 20);
        // Overlapping drills in same footprint + adjacent THT mask bridge
        let mut th1 = make_pad("1", Pt::new(0, 0), 1_400_000, 1_400_000);
        th1.hole_type = HoleType::Pth;
        th1.drill_nm = 1_000_000;
        let mut th2 = make_pad("2", Pt::new(800_000, 0), 1_400_000, 1_400_000);
        th2.hole_type = HoleType::Pth;
        th2.drill_nm = 1_000_000; // center dist 0.8mm < r1+r2=1.0mm -> overlapping!
        Arc::make_mut(&mut st5.components).insert(
            "J_OV".into(),
            make_comp("J_OV", Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM), vec![th1, th2]),
        );
        // Dot-in-refdes U1.A vs U1.B and non-fine-pitch 0.11mm clearance
        let pa = make_pad("1", Pt::new(0, 0), 500_000, 500_000);
        let pb = make_pad("1", Pt::new(0, 0), 500_000, 500_000);
        Arc::make_mut(&mut st5.components).insert(
            "U1.A".into(),
            make_comp("U1.A", Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM), vec![pa]),
        );
        Arc::make_mut(&mut st5.components).insert(
            "U1.B".into(),
            make_comp("U1.B", Pt::new(20_610_000, 10 * NM_PER_MM), vec![pb]),
        ); // gap = 0.11mm < 0.127mm!
        // H_U1 SMD part inside component keepout
        let hu = make_comp(
            "H_U1",
            Pt::new(25 * NM_PER_MM, 15 * NM_PER_MM),
            vec![make_pad("1", Pt::new(0, 0), 500_000, 500_000)],
        );
        Arc::make_mut(&mut st5.components).insert("H_U1".into(), hu);
        Arc::make_mut(&mut st5.keepouts).push(tracera_core::Keepout {
            label: "KO1".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                23 * NM_PER_MM,
                13 * NM_PER_MM,
                27 * NM_PER_MM,
                17 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Both,
            block_copper: false,
            block_vias: false,
            block_components: true,
            block_pour: false,
            owner_ref: None,
        });
        // Off-board silk label
        Arc::make_mut(&mut st5.labels).push(tracera_core::SilkLabel {
            text: "OFFBOARD".into(),
            pos: Pt::new(35 * NM_PER_MM, 10 * NM_PER_MM),
            layer: Layer::Top,
            size_nm: 1_000_000,
            stroke_nm: 150_000,
            rot_mdeg: 0,
            auto_refdes: None,
        });
        let rep5 = verify_board(&st5);
        assert!(
            rep5.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcDrillToDrill && e.message.contains("J_OV")),
            "overlapping same-fp drills must fail DRC: {:?}",
            rep5.drc_errors
        );
        assert!(
            rep5.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcMaskBridge && e.message.contains("J_OV")),
            "THT zero mask dam must fail DRC: {:?}",
            rep5.drc_errors
        );
        assert!(
            rep5.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcClearance && e.message.contains("U1.A")),
            "dot-in-refdes / non-fine-pitch 0.11mm gap must fail DRC: {:?}",
            rep5.drc_errors
        );
        assert!(
            rep5.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcCourtyardOverlap && e.message.contains("H_U1")),
            "SMD component named H_U1 must not bypass component keepout: {:?}",
            rep5.drc_errors
        );
        assert!(
            rep5.lint_warnings
                .iter()
                .any(|w| w.kind == ViolationKind::DrcSilkscreen && w.message.contains("OFFBOARD")),
            "off-board silk label must be flagged: {:?}",
            rep5.lint_warnings
        );

        // Stacked mechanical blind (Top->In1) + buried (In1->In2) vias at same XY
        let mut st_bb = base_board_6l(30, 30, tracera_core::StackupKind::Jlc06161h3313);
        Arc::make_mut(&mut st_bb.vias).push(make_via(
            Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM),
            300_000,
            600_000,
            "NET_A",
            Layer::Top,
            Layer::In1,
            ViaKind::Blind,
        ));
        Arc::make_mut(&mut st_bb.vias).push(make_via(
            Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM),
            300_000,
            600_000,
            "NET_A",
            Layer::In1,
            Layer::In2,
            ViaKind::Buried,
        ));
        let rep_bb = verify_board(&st_bb);
        assert!(
            rep_bb
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcDrillToDrill && e.message.contains("stacked")),
            "stacked mechanical blind+buried vias must fail DRC when !allow_stacked_microvias: {:?}",
            rep_bb.drc_errors
        );
    }

    #[test]
    fn test_hardening_r2_a1_a4_a5_a6() {
        // --- R2-A1: push_viol_target cap + SpatialHash drill-to-drill + vertex-grouped AcidTrap ---
        let mut v_out = Vec::new();
        for i in 0..(MAX_DRC_COLLECTED + 250) {
            push_viol(
                &mut v_out,
                Severity::Error,
                ViolationKind::DrcClearance,
                None,
                None,
                format_args!("v{}", i),
                None,
            );
        }
        assert_eq!(v_out.len(), MAX_DRC_COLLECTED);

        // Coincident duplicate segments must NOT trigger LintAcidTrap; multi-way acute junction dedups to 1
        let mut st_at = base_board(30, 20);
        let a = Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM);
        let b = Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM);
        let dup1 = tracera_core::TrackSegment {
            layer: Layer::Top,
            a,
            b,
            width_nm: 200_000,
            net: "N1".into(),
            origin: tracera_core::CopperOrigin::Manual(None),
            locked: true,
        };
        Arc::make_mut(&mut st_at.tracks).push(dup1.clone());
        Arc::make_mut(&mut st_at.tracks).push(dup1);
        let rep_dup = verify_board(&st_at);
        assert!(
            !rep_dup
                .lint_warnings
                .iter()
                .any(|w| w.kind == ViolationKind::LintAcidTrap),
            "coincident duplicate segments must not trigger LintAcidTrap: {:?}",
            rep_dup.lint_warnings
        );
        // Add two acute rays at `a` (15 deg and 30 deg) -> must deduplicate to exactly 1 LintAcidTrap at `a`
        for (dx, dy) in [(5_000_000, 1_300_000), (5_000_000, 2_500_000)] {
            Arc::make_mut(&mut st_at.tracks).push(tracera_core::TrackSegment {
                layer: Layer::Top,
                a,
                b: Pt::new(a.x + dx, a.y + dy),
                width_nm: 200_000,
                net: "N1".into(),
                origin: tracera_core::CopperOrigin::Manual(None),
                locked: true,
            });
        }
        let rep_at = verify_board(&st_at);
        let at_cnt = rep_at
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::LintAcidTrap)
            .count();
        assert_eq!(at_cnt, 1, "acute vertex must deduplicate to 1 warning: {:?}", rep_at.lint_warnings);

        // Flood of overlapping drills must stay capped at MAX_DRC_COLLECTED via SpatialHash
        let mut st_dr = base_board(50, 50);
        for k in 0..80 {
            let x = (10 + (k % 20)) * NM_PER_MM;
            let y = (10 + (k / 20)) * NM_PER_MM;
            Arc::make_mut(&mut st_dr.vias).push(make_via(
                Pt::new(x, y),
                300_000,
                600_000,
                "GND",
                Layer::Top,
                Layer::Bottom,
                ViaKind::Through,
            ));
            Arc::make_mut(&mut st_dr.vias).push(make_via(
                Pt::new(x + 350_000, y),
                300_000,
                600_000,
                "GND",
                Layer::Top,
                Layer::Bottom,
                ViaKind::Through,
            ));
        }
        let rep_dr = verify_board(&st_dr);
        assert!(rep_dr.drc_errors.len() <= MAX_DRC_COLLECTED);
        assert!(
            rep_dr
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcDrillToDrill),
            "SpatialHash drill check must still detect close drills"
        );

        // --- R2-A4: Footprint-embedded keepout blocks tracks, vias, pads & other components (not owner) ---
        let mut st_ko = base_board(40, 40);
        let mut u1 = make_comp(
            "U1",
            Pt::new(20 * NM_PER_MM, 15 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
        );
        // U1's own courtyard extends into its antenna keepout (like ESP32-S3-WROOM-1)
        u1.courtyard.max_y = 14 * NM_PER_MM;
        let r_intr = make_comp(
            "R1",
            Pt::new(20 * NM_PER_MM, 30 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
        );
        Arc::make_mut(&mut st_ko.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st_ko.components).insert("R1".into(), r_intr);
        Arc::make_mut(&mut st_ko.keepouts).push(tracera_core::Keepout {
            label: "fp:U1:ant".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                12 * NM_PER_MM,
                25 * NM_PER_MM,
                28 * NM_PER_MM,
                35 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Both,
            block_copper: true,
            block_vias: true,
            block_components: true,
            block_pour: true,
            owner_ref: Some("U1".into()),
        });
        Arc::make_mut(&mut st_ko.tracks).push(tracera_core::TrackSegment {
            layer: Layer::Top,
            a: Pt::new(15 * NM_PER_MM, 28 * NM_PER_MM),
            b: Pt::new(25 * NM_PER_MM, 28 * NM_PER_MM),
            width_nm: 200_000,
            net: "SIG".into(),
            origin: tracera_core::CopperOrigin::Manual(None),
            locked: true,
        });
        Arc::make_mut(&mut st_ko.vias).push(make_via(
            Pt::new(16 * NM_PER_MM, 30 * NM_PER_MM),
            300_000,
            600_000,
            "SIG",
            Layer::Top,
            Layer::Bottom,
            ViaKind::Through,
        ));
        let rep_ko = verify_board(&st_ko);
        assert!(
            rep_ko.drc_errors.iter().any(|e| e.message.contains("trk#0") && e.message.contains("fp:U1:ant")),
            "track inside footprint keepout must fail DRC: {:?}",
            rep_ko.drc_errors
        );
        assert!(
            rep_ko.drc_errors.iter().any(|e| e.message.contains("via#0") && e.message.contains("fp:U1:ant")),
            "via inside footprint keepout must fail DRC: {:?}",
            rep_ko.drc_errors
        );
        assert!(
            rep_ko.drc_errors.iter().any(|e| e.message.contains("R1.1") && e.message.contains("fp:U1:ant")),
            "pad inside footprint keepout must fail DRC: {:?}",
            rep_ko.drc_errors
        );
        assert!(
            rep_ko.drc_errors.iter().any(|e| e.kind == ViolationKind::DrcCourtyardOverlap && e.message.contains("R1")),
            "other component inside footprint keepout must fail DRC: {:?}",
            rep_ko.drc_errors
        );
        assert!(
            !rep_ko.drc_errors.iter().any(|e| {
                e.kind == ViolationKind::DrcCourtyardOverlap && e.message.contains("component U1")
            }),
            "owning footprint must not be flagged against its own embedded keepout: {:?}",
            rep_ko.drc_errors
        );

        // --- R2-A5: Microscopic negative mask opening & sealed paste aperture ---
        let mut st_m = base_board(30, 20);
        let mut p_micro = make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000);
        p_micro.mask_expansion_nm = Some(-295_000); // 10 um opening < min_open (300 um)!
        let mut p_bga_ok = make_smd_pad("2", Pt::new(2_000_000, 0), 270_000, 270_000);
        p_bga_ok.mask_expansion_nm = Some(-35_000); // 200 um opening >= min_open (150 um) -> OK!
        let mut p_sealed_paste = make_smd_pad("3", Pt::new(4_000_000, 0), 600_000, 600_000);
        p_sealed_paste.paste_apertures = vec![RectNm::new(0, 0, 0, 0)];
        Arc::make_mut(&mut st_m.components).insert(
            "U1".into(),
            make_comp(
                "U1",
                Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
                vec![p_micro, p_bga_ok, p_sealed_paste],
            ),
        );
        let rep_m = verify_board(&st_m);
        assert!(
            rep_m.drc_errors.iter().any(|e| {
                e.kind == ViolationKind::DrcMaskBridge
                    && e.message.contains("U1.1")
                    && e.message.contains("too small / sealed")
            }),
            "10 um negative mask opening must fail DRC: {:?}",
            rep_m.drc_errors
        );
        assert!(
            !rep_m.drc_errors.iter().any(|e| e.message.contains("U1.2")),
            "valid SMD-mask BGA 200 um opening must pass DRC: {:?}",
            rep_m.drc_errors
        );
        assert!(
            rep_m.drc_errors.iter().any(|e| {
                e.kind == ViolationKind::DrcMaskBridge
                    && e.message.contains("U1.3")
                    && e.message.contains("paste aperture sealed")
            }),
            "sealed paste aperture must fail DRC: {:?}",
            rep_m.drc_errors
        );

        // --- R2-A6: allow_edge_overhang still rejects copper protruding across outline.outer ---
        let mut st_ov = base_board(30, 20);
        // Center at x = 0.2 mm (inside!), pad width = 1.0 mm -> copper protrudes to x = -0.3 mm (outside!)
        let mut j = make_comp(
            "J1",
            Pt::new(200_000, 10 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 1_000_000, 600_000)],
        );
        j.allow_edge_overhang = true;
        Arc::make_mut(&mut st_ov.components).insert("J1".into(), j);
        let rep_ov = verify_board(&st_ov);
        assert!(
            rep_ov.drc_errors.iter().any(|e| {
                e.kind == ViolationKind::DrcEdgeClearance && e.message.contains("J1.1")
            }),
            "copper pad protruding outside board edge must fail DRC even with allow_edge_overhang: {:?}",
            rep_ov.drc_errors
        );
    }

    #[test]
    fn test_r3_a2_keepout_pour_inset_owner_ref_cross_mask_and_acid_trap() {
        // 1. Flush-boundary KiCad pour against block_pour keepout passes, >1um intrusion fails;
        //    block_copper vs block_pour gated independently; spoofed "fp:U1:..." with owner_ref=None fails!
        let mut st = base_board(40, 40);
        let u1 = make_comp(
            "U1",
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
        );
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "fp:U1:spoof".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                8 * NM_PER_MM,
                8 * NM_PER_MM,
                12 * NM_PER_MM,
                12 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Top,
            block_copper: false,
            block_pour: true,
            block_vias: false,
            block_components: true,
            owner_ref: None,
        });
        // Pour flush at x = 12.000 mm (touches keepout boundary at dist = 0, no interior overlap)
        Arc::make_mut(&mut st.pours).push(CopperPour {
            net: "GND".into(),
            layer: Layer::Top,
            clearance_nm: 200_000,
            shapes: vec![PourShape {
                outer: vec![
                    Pt::new(12 * NM_PER_MM, 8 * NM_PER_MM),
                    Pt::new(25 * NM_PER_MM, 8 * NM_PER_MM),
                    Pt::new(25 * NM_PER_MM, 12 * NM_PER_MM),
                    Pt::new(12 * NM_PER_MM, 12 * NM_PER_MM),
                ],
                holes: vec![],
            }],
            spokes: vec![],
        });
        let rep = verify_board(&st);
        // Flush pour passes (1 um inset)
        assert!(
            !rep.drc_errors.iter().any(|e| e.message.contains("pour intrudes")),
            "flush boundary-touching pour must pass keepout check: {:?}",
            rep.drc_errors
        );
        // block_copper=false allows U1.1 copper pad
        assert!(
            !rep.drc_errors.iter().any(|e| e.message.contains("U1.1 intrudes")),
            "block_copper=false must not reject copper pad: {:?}",
            rep.drc_errors
        );
        // Spoofed label "fp:U1:spoof" with owner_ref=None MUST still reject U1 component!
        assert!(
            rep.drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcCourtyardOverlap && e.message.contains("component U1")),
            "spoofed fp:U1 label with owner_ref=None must NOT exempt U1: {:?}",
            rep.drc_errors
        );
        // Now intrude pour by 2 um into keepout -> MUST fail!
        Arc::make_mut(&mut st.pours)[0].shapes[0].outer[0].x = 12 * NM_PER_MM - 2_000;
        Arc::make_mut(&mut st.pours)[0].shapes[0].outer[3].x = 12 * NM_PER_MM - 2_000;
        let rep2 = verify_board(&st);
        assert!(
            rep2.drc_errors.iter().any(|e| e.message.contains("pour intrudes")),
            "2um pour intrusion into block_pour keepout must fail DRC: {:?}",
            rep2.drc_errors
        );

        // 2. Cross-component DrcMaskBridge via SpatialHash (different-net fails, same-net passes)
        let mut st_mb = base_board(30, 20);
        let r1 = make_comp(
            "R1",
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
        );
        // Pad centers 0.78 mm apart -> copper gap 0.18 mm, mask_exp = 0.05 each -> dam = 0.08 mm < 0.10 mm!
        let r2 = make_comp(
            "R2",
            Pt::new(10_780_000, 10 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
        );
        Arc::make_mut(&mut st_mb.components).insert("R1".into(), r1);
        Arc::make_mut(&mut st_mb.components).insert("R2".into(), r2);
        Arc::make_mut(&mut st_mb.nets).insert(
            "N1".into(),
            Net {
                name: "N1".into(),
                pads: vec![PadRef::new("R1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st_mb.nets).insert(
            "N2".into(),
            Net {
                name: "N2".into(),
                pads: vec![PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        let rep_mb = verify_board(&st_mb);
        assert!(
            rep_mb
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcMaskBridge && e.message.contains("R1.1") && e.message.contains("R2.1")),
            "adjacent different-net pads across neighboring components must fail DrcMaskBridge: {:?}",
            rep_mb.drc_errors
        );
        // Same-net pair across components is exempt
        Arc::make_mut(&mut st_mb.nets).remove("N2");
        Arc::make_mut(&mut st_mb.nets)
            .get_mut("N1")
            .unwrap()
            .pads
            .push(PadRef::new("R2", "1"));
        let rep_mb_same = verify_board(&st_mb);
        assert!(
            !rep_mb_same
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcMaskBridge),
            "same-net pads across components must be exempt from DrcMaskBridge: {:?}",
            rep_mb_same.drc_errors
        );

        // 3. LintAcidTrap: near-coincident endpoints (3 um) + acute mid-segment T-junction (45 deg),
        //    while 90 deg T-junction stays clean!
        let mut st_at = base_board(40, 30);
        Arc::make_mut(&mut st_at.tracks).extend([
            // Near-coincident 45 deg acute bend (3 um gap at vertex!)
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
                b: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
                width_nm: 250_000,
                net: "A1".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(15 * NM_PER_MM + 3_000, 10 * NM_PER_MM),
                b: Pt::new(12 * NM_PER_MM, 13 * NM_PER_MM),
                width_nm: 250_000,
                net: "A1".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            // Acute 45 deg mid-segment T-junction
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 20 * NM_PER_MM),
                b: Pt::new(25 * NM_PER_MM, 20 * NM_PER_MM),
                width_nm: 250_000,
                net: "A2".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(15 * NM_PER_MM, 20 * NM_PER_MM),
                b: Pt::new(18 * NM_PER_MM, 23 * NM_PER_MM),
                width_nm: 250_000,
                net: "A2".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            // Clean 90 deg mid-segment T-junction
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 26 * NM_PER_MM),
                b: Pt::new(25 * NM_PER_MM, 26 * NM_PER_MM),
                width_nm: 250_000,
                net: "OK90".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(15 * NM_PER_MM, 26 * NM_PER_MM),
                b: Pt::new(15 * NM_PER_MM, 28 * NM_PER_MM),
                width_nm: 250_000,
                net: "OK90".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
        ]);
        let rep_at = verify_board(&st_at);
        let acid_msgs: Vec<_> = rep_at
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::LintAcidTrap)
            .map(|w| w.message.as_str())
            .collect();
        assert!(acid_msgs.iter().any(|m| m.contains("'A1'")), "near-coincident 3um acute junction must fire: {:?}", acid_msgs);
        assert!(acid_msgs.iter().any(|m| m.contains("'A2'")), "acute mid-segment T-junction must fire: {:?}", acid_msgs);
        assert!(!acid_msgs.iter().any(|m| m.contains("'OK90'")), "90 deg T-junction must not fire: {:?}", acid_msgs);
    }

    #[test]
    fn test_r3_a3_via_spans_stagger_diff_pair_hv_and_via_in_pad() {
        use tracera_core::StackupKind;

        // 1. All via kinds span validation (zero-length In1->In1, out-of-bounds In5 on 4L,
        //    Through not Top<->Bottom, Blind touching both/no outer layers, Buried touching outer layer)
        let mut st_v = base_board(30, 30);
        st_v.outline = Some(Arc::new(
            BoardOutline::rect(30 * NM_PER_MM, 30 * NM_PER_MM, 1_600_000, 1)
                .with_stackup(4, StackupKind::Jlc04161h3313),
        ));
        st_v.rules = Arc::new(DesignRules::jlcpcb_4l_3313());
        Arc::make_mut(&mut st_v.vias).extend([
            make_via(Pt::new(5 * NM_PER_MM, 5 * NM_PER_MM), 200_000, 450_000, "N", Layer::In1, Layer::In1, ViaKind::Buried),
            make_via(Pt::new(10 * NM_PER_MM, 5 * NM_PER_MM), 200_000, 450_000, "N", Layer::In4, Layer::Bottom, ViaKind::Blind),
            make_via(Pt::new(15 * NM_PER_MM, 5 * NM_PER_MM), 200_000, 450_000, "N", Layer::Top, Layer::In1, ViaKind::Through),
            make_via(Pt::new(20 * NM_PER_MM, 5 * NM_PER_MM), 200_000, 450_000, "N", Layer::Top, Layer::Bottom, ViaKind::Blind),
            make_via(Pt::new(25 * NM_PER_MM, 5 * NM_PER_MM), 200_000, 450_000, "N", Layer::Top, Layer::In2, ViaKind::Buried),
        ]);
        let rep_v = verify_board(&st_v);
        let span_errs: Vec<_> = rep_v
            .drc_errors
            .iter()
            .filter(|e| e.message.contains("invalid:"))
            .collect();
        assert_eq!(span_errs.len(), 5, "all 5 invalid via spans must be rejected: {:?}", rep_v.drc_errors);

        // 2. Stacked mechanical blind+buried stagger uses min_drill_to_drill_same_nm (not 1 nm!)
        let mut st_st = base_board_6l(30, 30, StackupKind::Jlc06161h3313);
        // Drill = 0.30 mm each; centers 0.40 mm apart -> wall = 0.10 mm < min_drill_to_drill_same_nm (0.20/0.25 mm)!
        Arc::make_mut(&mut st_st.vias).extend([
            make_via(Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM), 300_000, 600_000, "S", Layer::Top, Layer::In1, ViaKind::Blind),
            make_via(Pt::new(15_400_000, 15 * NM_PER_MM), 300_000, 600_000, "S", Layer::In1, Layer::In2, ViaKind::Buried),
        ]);
        let rep_st = verify_board(&st_st);
        let st_err = rep_st
            .drc_errors
            .iter()
            .find(|e| e.kind == ViolationKind::DrcDrillToDrill && e.message.contains("stacked"))
            .expect("0.10mm staggered blind+buried mechanical vias must fail DrcDrillToDrill");
        assert!(
            !st_err.message.contains("0.000mm"),
            "stagger error must report real req_stagger: {}",
            st_err.message
        );

        // 3. Diff-pair strict gating (skew -> Error) + dummy single-layer vias cannot bypass DIFF_PAIR_GAP
        let mut st_dp = base_board(40, 25);
        let j1 = make_comp(
            "J1",
            Pt::new(5 * NM_PER_MM, 12 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, -500_000), 400_000, 400_000),
                make_smd_pad("2", Pt::new(0, 500_000), 400_000, 400_000),
            ],
        );
        let u1 = make_comp(
            "U1",
            Pt::new(25 * NM_PER_MM, 12 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, -500_000), 400_000, 400_000),
                make_smd_pad("2", Pt::new(0, 500_000), 400_000, 400_000),
            ],
        );
        Arc::make_mut(&mut st_dp.components).insert("J1".into(), j1);
        Arc::make_mut(&mut st_dp.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st_dp.nets).insert(
            "DP".into(),
            Net {
                name: "DP".into(),
                pads: vec![PadRef::new("J1", "1"), PadRef::new("U1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st_dp.nets).insert(
            "DN".into(),
            Net {
                name: "DN".into(),
                pads: vec![PadRef::new("J1", "2"), PadRef::new("U1", "2")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st_dp.diff_pairs).push(DiffPair {
            net_p: "DP".into(),
            net_n: "DN".into(),
            max_skew_nm: 500_000,
            gap_nm: Some(150_000),
            impedance_ohm: Some(90),
        });
        // Uncoupled + skewed DN routed 4 mm away, peppered with dead dummy single-layer vias!
        Arc::make_mut(&mut st_dp.tracks).extend([
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 11_500_000),
                b: Pt::new(25 * NM_PER_MM, 11_500_000),
                width_nm: 200_000,
                net: "DP".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 12_500_000),
                b: Pt::new(5 * NM_PER_MM, 16_500_000),
                width_nm: 200_000,
                net: "DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 16_500_000),
                b: Pt::new(25 * NM_PER_MM, 16_500_000),
                width_nm: 200_000,
                net: "DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(25 * NM_PER_MM, 16_500_000),
                b: Pt::new(25 * NM_PER_MM, 12_500_000),
                width_nm: 200_000,
                net: "DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
        ]);
        for x_mm in (7..=23).step_by(2) {
            Arc::make_mut(&mut st_dp.vias).push(make_via(
                Pt::new(x_mm * NM_PER_MM, 16_500_000),
                300_000,
                600_000,
                "DN",
                Layer::Top,
                Layer::Bottom,
                ViaKind::Through,
            ));
        }
        let rep_dp = verify_board(&st_dp);
        assert!(
            rep_dp
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::LintDiffPairSkew && e.message.contains("electrical skew")),
            "diff_pair skew must be Severity::Error in drc_errors: {:?}",
            rep_dp.drc_errors
        );
        assert!(
            rep_dp
                .drc_errors
                .iter()
                .any(|e| e.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "dead dummy single-layer vias must not suppress DIFF_PAIR_GAP Error: {:?}",
            rep_dp.drc_errors
        );

        // 4. HV edge clearance (240 V -> 1.25 mm) & HV Z-axis prepreg overlap (Top 240V over In1 GND on 3313)
        let mut st_hv = base_board(40, 30);
        st_hv.outline = Some(Arc::new(
            BoardOutline::rect(40 * NM_PER_MM, 30 * NM_PER_MM, 1_600_000, 1)
                .with_stackup(4, StackupKind::Jlc04161h3313),
        ));
        st_hv.rules = Arc::new(DesignRules::jlcpcb_4l_3313());
        Arc::make_mut(&mut st_hv.nets).insert(
            "HV_240V".into(),
            Net {
                name: "HV_240V".into(),
                pads: vec![],
                class: NetClass {
                    voltage_mv: Some(240_000),
                    clearance_nm: Some(1_250_000),
                    ..Default::default()
                },
                power_source: true,
            },
        );
        // Track at y = 0.6 mm from bottom edge (< 1.25 mm HV edge clearance!) and overlapping In1 GND pour
        Arc::make_mut(&mut st_hv.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(10 * NM_PER_MM, 600_000),
            b: Pt::new(20 * NM_PER_MM, 600_000),
            width_nm: 300_000,
            net: "HV_240V".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        Arc::make_mut(&mut st_hv.pours).push(CopperPour {
            net: "GND".into(),
            layer: Layer::In1,
            clearance_nm: 200_000,
            shapes: vec![PourShape {
                outer: vec![
                    Pt::new(5 * NM_PER_MM, 0),
                    Pt::new(35 * NM_PER_MM, 0),
                    Pt::new(35 * NM_PER_MM, 25 * NM_PER_MM),
                    Pt::new(5 * NM_PER_MM, 25 * NM_PER_MM),
                ],
                holes: vec![],
            }],
            spokes: vec![],
        });
        let rep_hv = verify_board(&st_hv);
        assert!(
            rep_hv
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcEdgeClearance && e.message.contains("1.250mm")),
            "240V track 0.6mm from edge must fail HV edge clearance: {:?}",
            rep_hv.drc_errors
        );
        assert!(
            rep_hv
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcClearance && e.message.contains("HV Z-axis")),
            "240V Top track over In1 GND on 3313 (0.099mm < 0.200mm) must fail Z-axis dielectric check: {:?}",
            rep_hv.drc_errors
        );

        // 5. LintViaInPad: ALL SMD pads (not just 0402/0603) + filled_capped=true on 2L non-POFV warns!
        let mut st_vip = base_board(30, 20);
        let mut pad_ic = make_smd_pad("1", Pt::new(0, 0), 1_200_000, 1_200_000);
        pad_ic.thermal_relief = false;
        let mut u_ic = make_comp("U1", Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM), vec![pad_ic]);
        u_ic.footprint_name = "SOIC-8".into();
        Arc::make_mut(&mut st_vip.components).insert("U1".into(), u_ic);
        let v_uncapped = make_via(
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            300_000,
            600_000,
            "NET1",
            Layer::Top,
            Layer::Bottom,
            ViaKind::Through,
        );
        let mut v_2l_pofv = make_via(
            Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            300_000,
            600_000,
            "NET2",
            Layer::Top,
            Layer::Bottom,
            ViaKind::Through,
        );
        v_2l_pofv.filled_capped = true;
        Arc::make_mut(&mut st_vip.vias).extend([v_uncapped, v_2l_pofv]);
        let rep_vip = verify_board(&st_vip);
        let vip_warns: Vec<_> = rep_vip
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::LintViaInPad)
            .collect();
        assert_eq!(
            vip_warns.len(),
            2,
            "expected LintViaInPad for both SOIC-8 uncapped via-in-pad and 2L filled_capped=true: {:?}",
            vip_warns
        );
    }

    #[test]
    fn test_r3_a4_erc_ctrl_suffix_out_on_gnd_rail_and_undriven_in() {
        // 1. Control suffixes (_EN, _PG, _FB, _SENSE, _N) must NOT be treated as power rails
        for name in ["3V3_EN", "5V_PG", "VCC_FB", "VDD_SENSE", "5V_FAULT", "3V3_RST_N"] {
            let n = Net {
                name: name.into(),
                pads: vec![],
                class: NetClass::default(),
                power_source: false,
            };
            assert!(!is_power_rail_net(&n), "{name} must not be classified as power rail");
        }

        // 2. Out-vs-Out on GND, Out shorted to GND/3V3, and undriven PinType::In warning
        let mut st = BoardState::new();
        let mut p_out1 = make_smd_pad("1", Pt::new(0, 0), 500_000, 500_000);
        p_out1.pin_type = PinType::Out;
        let mut p_out2 = make_smd_pad("2", Pt::new(0, 0), 500_000, 500_000);
        p_out2.pin_type = PinType::Out;
        let mut p_in1 = make_smd_pad("3", Pt::new(0, 0), 500_000, 500_000);
        p_in1.pin_type = PinType::In;
        let mut p_in2 = make_smd_pad("4", Pt::new(0, 0), 500_000, 500_000);
        p_in2.pin_type = PinType::In;
        let u1 = make_comp("U1", Pt::new(0, 0), vec![p_out1, p_out2, p_in1, p_in2]);
        let r_pu = Component {
            footprint_name: "RES_0603".into(),
            ..make_comp(
                "R1",
                Pt::new(0, 0),
                vec![
                    make_smd_pad("1", Pt::new(0, 0), 500_000, 500_000),
                    make_smd_pad("2", Pt::new(0, 0), 500_000, 500_000),
                ],
            )
        };
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st.components).insert("R1".into(), r_pu);
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("U1", "1"), PadRef::new("U1", "2")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "FLOAT_IN".into(),
            Net {
                name: "FLOAT_IN".into(),
                pads: vec![PadRef::new("U1", "3"), PadRef::new("R1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "PULLED_IN".into(),
            Net {
                name: "PULLED_IN".into(),
                pads: vec![PadRef::new("U1", "4"), PadRef::new("R1", "2")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        let rep = verify_board(&st);
        // Both Out-vs-Out on GND AND Out shorted to GND fire ErcPowerConflict!
        assert!(
            rep.erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::ErcPowerConflict && e.message.contains("multiple output pins")),
            "Out-vs-Out on GND must fire ErcPowerConflict: {:?}",
            rep.erc_errors
        );
        assert!(
            rep.erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::ErcPowerConflict && e.message.contains("directly to GND")),
            "Out shorted to GND must fire ErcPowerConflict: {:?}",
            rep.erc_errors
        );
        // FLOAT_IN has no driver, no connector, and R1 goes to another undriven net -> warns!
        assert!(
            rep.lint_warnings
                .iter()
                .any(|w| w.message.contains("FLOAT_IN") && w.message.contains("no driver")),
            "undriven PinType::In net must emit lint warning: {:?}",
            rep.lint_warnings
        );
    }

    #[test]
    fn r4_rotated_courtyard_keepout_and_diff_pair_gap_message() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            40 * NM_PER_MM,
            40 * NM_PER_MM,
            1_600_000,
            1,
        )));
        // Long thin component rotated 45 deg at (20, 20): half_w=5, half_h=1 mm.
        // Its world AABB spans [15.76, 24.24] x [15.76, 24.24], overlapping corner rect [22,26]x[15,19],
        // while the true rotated courtyard is far from [22,26]x[15,19].
        let mut u1 = make_comp(
            "U1",
            Pt::new(20 * NM_PER_MM, 20 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 500_000, 500_000)],
        );
        u1.rot_mdeg = 45_000;
        u1.courtyard = RectNm::new(-5 * NM_PER_MM, -NM_PER_MM, 5 * NM_PER_MM, NM_PER_MM);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "corner_ko".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                22 * NM_PER_MM,
                15 * NM_PER_MM,
                26 * NM_PER_MM,
                19 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Top,
            block_copper: false,
            block_pour: false,
            block_vias: false,
            block_components: true,
            owner_ref: None,
        });
        let rep_clear = verify_board(&st);
        assert!(
            !rep_clear.drc_errors.iter().any(|e| e.kind == ViolationKind::DrcCourtyardOverlap),
            "45-deg rotated component clear of corner keepout must not false-fire: {:?}",
            rep_clear.drc_errors
        );

        // Now move keepout onto the rotated diagonal body -> MUST fire DrcCourtyardOverlap
        Arc::make_mut(&mut st.keepouts)[0].shape = KeepoutShape::Rect(RectNm::new(
            22 * NM_PER_MM,
            22 * NM_PER_MM,
            24 * NM_PER_MM,
            24 * NM_PER_MM,
        ));
        let rep_hit = verify_board(&st);
        assert!(
            rep_hit.drc_errors.iter().any(|e| e.kind == ViolationKind::DrcCourtyardOverlap),
            "overlapping rotated courtyard must fire DrcCourtyardOverlap"
        );

        // DIFF_PAIR_GAP message must not embed a duplicate `@ (x,y)` suffix (pos is carried separately)
        let mut st_dp = BoardState::new();
        st_dp.outline = Some(Arc::new(BoardOutline::rect(
            40 * NM_PER_MM,
            20 * NM_PER_MM,
            1_600_000,
            1,
        )));
        Arc::make_mut(&mut st_dp.diff_pairs).push(DiffPair {
            net_p: "DP".into(),
            net_n: "DN".into(),
            max_skew_nm: 500_000,
            gap_nm: Some(200_000),
            impedance_ohm: None,
        });
        Arc::make_mut(&mut st_dp.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(25 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 200_000,
            net: "DP".into(),
            origin: tracera_core::CopperOrigin::Manual(None),
            locked: true,
        });
        Arc::make_mut(&mut st_dp.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(5 * NM_PER_MM, 15 * NM_PER_MM),
            b: Pt::new(25 * NM_PER_MM, 15 * NM_PER_MM),
            width_nm: 200_000,
            net: "DN".into(),
            origin: tracera_core::CopperOrigin::Manual(None),
            locked: true,
        });
        let rep_dp = verify_board(&st_dp);
        let dp_err = rep_dp
            .drc_errors
            .iter()
            .find(|e| e.plugin_code.as_deref() == Some("DIFF_PAIR_GAP"))
            .expect("split diff pair must emit DIFF_PAIR_GAP");
        assert!(
            !dp_err.message.contains(" @ ("),
            "DIFF_PAIR_GAP message must not duplicate @ (x,y): {}",
            dp_err.message
        );

        // Hollow concentric silkscreen ring around a circular pad must NOT false-fire as a solid disk
        let mut st_tp = BoardState::new();
        st_tp.outline = Some(Arc::new(BoardOutline::rect(
            20 * NM_PER_MM,
            20 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let mut tp_pad = make_smd_pad("1", Pt::new(0, 0), NM_PER_MM, NM_PER_MM);
        tp_pad.shape = PadShape::Circle;
        let mut tp = make_comp("TP1", Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM), vec![tp_pad]);
        tp.silk.push(SilkPrimitive::Circle {
            center: Pt::new(0, 0),
            radius_nm: 975_000,
            width_nm: 150_000,
            filled: false,
        });
        Arc::make_mut(&mut st_tp.components).insert("TP1".into(), tp);
        let rep_tp = verify_board(&st_tp);
        assert!(
            !rep_tp.lint_warnings.iter().any(|w| w.kind == ViolationKind::DrcSilkscreen),
            "concentric hollow silkscreen ring clear of mask must not warn: {:?}",
            rep_tp.lint_warnings
        );
    }

    #[test]
    fn r7_pth_zero_drill_vref_hint_and_dedup_via_keepout() {
        // 1. P0-7: HoleType::Pth pad with drill_nm <= 0 emits DrcDrillSize Error.
        let mut st_pth = base_board(30, 20);
        let mut bad_pad = make_smd_pad("1", Pt::new(0, 0), 1_600_000, 1_600_000);
        bad_pad.hole_type = HoleType::Pth;
        bad_pad.drill_nm = 0;
        let j1 = make_comp("J1", Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM), vec![bad_pad]);
        Arc::make_mut(&mut st_pth.components).insert("J1".into(), j1);
        let rep_pth = verify_board(&st_pth);
        assert!(
            rep_pth.drc_errors.iter().any(|e| e.kind == ViolationKind::DrcDrillSize),
            "PTH pad with drill_nm=0 must emit DrcDrillSize: {:?}",
            rep_pth.drc_errors
        );

        // 2. P1-3: Unconnected VREF/power/GND pins omit `| unused_nc() or`; signal pins keep it.
        let mut st_nc = base_board(30, 20);
        let mut u1 = make_comp(
            "U1",
            Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, 0), 400_000, 400_000),
                make_smd_pad("5", Pt::new(1_000_000, 0), 400_000, 400_000),
                make_smd_pad("6", Pt::new(2_000_000, 0), 400_000, 400_000),
                make_smd_pad("7", Pt::new(3_000_000, 0), 400_000, 400_000),
                make_smd_pad("8", Pt::new(4_000_000, 0), 400_000, 400_000),
            ],
        );
        u1.pin_aliases.insert("GPIO1".into(), vec!["1".into()]);
        u1.pin_aliases.insert("VREF".into(), vec!["5".into()]);
        u1.pin_aliases.insert("GND".into(), vec!["6".into()]);
        u1.pin_aliases.insert("AVDD".into(), vec!["7".into()]);
        u1.pin_aliases.insert("EPAD".into(), vec!["8".into()]);
        Arc::make_mut(&mut st_nc.components).insert("U1".into(), u1);
        let rep_nc = verify_board(&st_nc);
        for pid in ["5", "6", "7", "8"] {
            let e = rep_nc
                .erc_errors
                .iter()
                .find(|v| v.pad_id.as_deref() == Some(pid))
                .expect("expected ERC error");
            assert!(
                !e.message.contains("unused_nc()"),
                "power/VREF pin {pid} must not suggest unused_nc(): {}",
                e.message
            );
            assert!(
                !e.message.contains("| nc("),
                "power/VREF pin {pid} must NEVER suggest | nc(): {}",
                e.message
            );
            assert!(
                e.message.contains("power/ground/control net"),
                "power/VREF pin {pid} should instruct connecting to a power/ground/control net: {}",
                e.message
            );
            assert!(
                !e.hint.as_deref().unwrap_or("").contains("nc("),
                "hint for {pid} must omit nc(): {:?}",
                e.hint
            );
        }
        let gpio_e = rep_nc
            .erc_errors
            .iter()
            .find(|v| v.pad_id.as_deref() == Some("1"))
            .expect("expected GPIO1 ERC error");
        assert!(gpio_e.message.contains("unused_nc()"));

        // 3. P2-3: Single through-via inside a KeepoutLayers::Both copper keepout emits 1 error (not 2).
        let mut st_ko = base_board(30, 20);
        Arc::make_mut(&mut st_ko.keepouts).push(Keepout {
            label: "KO_CU_BOTH".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                10 * NM_PER_MM,
                5 * NM_PER_MM,
                20 * NM_PER_MM,
                15 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Both,
            block_copper: true,
            block_pour: false,
            block_vias: false,
            block_components: false,
            owner_ref: None,
        });
        Arc::make_mut(&mut st_ko.vias).push(Via {
            pos: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            tented_top: true,
            tented_bottom: true,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: ViaKind::Through,
            filled_capped: false,
        });
        let rep_ko = verify_board(&st_ko);
        let hits: Vec<_> = rep_ko
            .drc_errors
            .iter()
            .filter(|e| e.message.contains("intrudes into copper keepout 'KO_CU_BOTH'"))
            .collect();
        assert_eq!(
            hits.len(),
            1,
            "single via must emit exactly 1 copper keepout violation, got: {:?}",
            hits
        );
    }

    #[test]
    fn test_finding4_erc_internal_groups_short_check() {
        let mut st = base_board(30, 20);
        let mut u1 = make_comp(
            "U1",
            Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(-1_000_000, -1_000_000), 400_000, 400_000),
                make_smd_pad("2", Pt::new(-1_000_000, 0), 400_000, 400_000),
                make_smd_pad("3", Pt::new(-1_000_000, 1_000_000), 400_000, 400_000),
                make_smd_pad("4", Pt::new(1_000_000, 1_000_000), 400_000, 400_000),
                make_smd_pad("5", Pt::new(1_000_000, 0), 400_000, 400_000),
                make_smd_pad("6", Pt::new(1_000_000, -1_000_000), 400_000, 400_000),
            ],
        );
        u1.footprint_name = "SOT-23-6_USBLC6".into();
        u1.internal_groups = vec![
            vec!["1".into(), "6".into()],
            vec!["3".into(), "4".into()],
        ];
        let mut r_aux = make_comp(
            "R1",
            Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, 0), 500_000, 500_000),
                make_smd_pad("2", Pt::new(1_000_000, 0), 500_000, 500_000),
            ],
        );
        r_aux.footprint_name = "RES_0603".into();
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st.components).insert("R1".into(), r_aux);

        let nets = Arc::make_mut(&mut st.nets);
        nets.insert(
            "DP".into(),
            Net {
                name: "DP".into(),
                pads: vec![PadRef::new("U1", "1"), PadRef::new("R1", "1")],
                class: Default::default(),
                power_source: false,
            },
        );
        nets.insert(
            "DM".into(),
            Net {
                name: "DM".into(),
                pads: vec![PadRef::new("U1", "6"), PadRef::new("R1", "2")],
                class: Default::default(),
                power_source: false,
            },
        );
        nets.insert(
            "5V".into(),
            Net {
                name: "5V".into(),
                pads: vec![PadRef::new("U1", "3"), PadRef::new("U1", "5")],
                class: Default::default(),
                power_source: true,
            },
        );
        nets.insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("U1", "4"), PadRef::new("U1", "2")],
                class: Default::default(),
                power_source: false,
            },
        );

        let rep = verify_board(&st);
        let shorts: Vec<_> = rep
            .erc_errors
            .iter()
            .filter(|e| e.kind == ViolationKind::ErcShort && e.message.contains("internal short"))
            .collect();
        assert_eq!(shorts.len(), 2, "expected 2 internal shorts, got: {:?}", shorts);
        assert!(shorts.iter().any(|e| {
            e.message.contains("U1 (SOT-23-6_USBLC6)")
                && e.message.contains("pads 1 and 6")
                && e.message.contains("'DP'")
                && e.message.contains("'DM'")
                && e.pos.is_some()
        }));
        assert!(shorts.iter().any(|e| {
            e.message.contains("pads 3 and 4")
                && e.message.contains("'5V'")
                && e.message.contains("'GND'")
        }));

        // Wiring internally connected pads to the SAME net clears all internal shorts.
        let mut st_ok = st.clone();
        let nets_ok = Arc::make_mut(&mut st_ok.nets);
        nets_ok.get_mut("DP").unwrap().pads = vec![PadRef::new("U1", "1"), PadRef::new("U1", "6")];
        nets_ok.get_mut("DM").unwrap().pads = vec![PadRef::new("U1", "3"), PadRef::new("U1", "4")];
        nets_ok.get_mut("5V").unwrap().pads = vec![PadRef::new("U1", "5"), PadRef::new("R1", "1")];
        nets_ok.get_mut("GND").unwrap().pads = vec![PadRef::new("U1", "2"), PadRef::new("R1", "2")];
        let rep_ok = verify_board(&st_ok);
        assert!(
            !rep_ok
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::ErcShort),
            "same-net internal_groups must have 0 ErcShort: {:?}",
            rep_ok.erc_errors
        );
    }

    #[test]
    fn test_finding3_critical_control_and_power_pin_erc_hints_never_suggest_nc() {
        let mut st = base_board(30, 20);
        let mut u1 = make_comp(
            "U1",
            Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, 0), 400_000, 400_000),
                make_smd_pad("2", Pt::new(1_000_000, 0), 400_000, 400_000),
                make_smd_pad("3", Pt::new(2_000_000, 0), 400_000, 400_000),
                make_smd_pad("4", Pt::new(3_000_000, 0), 400_000, 400_000),
                make_smd_pad("5", Pt::new(4_000_000, 0), 400_000, 400_000),
                make_smd_pad("6", Pt::new(5_000_000, 0), 400_000, 400_000),
                make_smd_pad("7", Pt::new(6_000_000, 0), 400_000, 400_000),
                make_smd_pad("8", Pt::new(7_000_000, 0), 400_000, 400_000),
            ],
        );
        u1.pin_aliases.insert("NRST".into(), vec!["1".into()]);
        u1.pin_aliases.insert("BOOT0".into(), vec!["2".into()]);
        u1.pin_aliases.insert("VCAP1".into(), vec!["3".into()]);
        u1.pin_aliases.insert("VREF+".into(), vec!["4".into()]);
        u1.pin_aliases.insert("EN".into(), vec!["5".into()]);
        u1.pin_aliases.insert("SWDIO".into(), vec!["6".into()]);
        u1.pin_aliases.insert("SWCLK".into(), vec!["7".into()]);
        u1.pin_aliases.insert("GPIO0".into(), vec!["8".into()]);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        let rep = verify_board(&st);
        for pid in ["1", "2", "3", "4", "5", "6", "7"] {
            let e = rep
                .erc_errors
                .iter()
                .find(|v| v.pad_id.as_deref() == Some(pid))
                .expect("expected ERC error for critical control pin");
            assert!(
                !e.message.contains("nc(") && !e.message.contains("unused_nc()"),
                "critical pin {pid} message must NEVER suggest nc/unused_nc: {}",
                e.message
            );
            assert!(
                e.message.contains("power/ground/control net"),
                "critical pin {pid} message must say power/ground/control net: {}",
                e.message
            );
            let h = e.hint.as_deref().unwrap_or("");
            assert!(
                !h.contains("nc(") && !h.contains("unused_nc()") && h.contains("power/ground/control net"),
                "critical pin {pid} hint must say power/ground/control net and never nc: {}",
                h
            );
        }
        let gpio = rep
            .erc_errors
            .iter()
            .find(|v| v.pad_id.as_deref() == Some("8"))
            .unwrap();
        assert!(gpio.message.contains("unused_nc()"));
    }

    #[test]
    fn test_finding9_net_class_trace_width_drc_neckdown_and_thin_gnd_return() {
        let mut st = base_board(40, 30);
        // Fine-pitch pad (0.30 mm) and large terminal pad (1.50 mm) on 2A power net (IPC-2152 = 0.65 mm)
        let mut fp_pad = make_smd_pad("1", Pt::new(0, 0), 300_000, 800_000);
        fp_pad.fine_pitch = true;
        let u1 = make_comp(
            "U1",
            Pt::new(10 * NM_PER_MM, 15 * NM_PER_MM),
            vec![fp_pad, make_smd_pad("2", Pt::new(0, 2_000_000), 500_000, 500_000)],
        );
        let j1 = make_comp(
            "J1",
            Pt::new(30 * NM_PER_MM, 15 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, 0), 1_500_000, 1_500_000),
                make_smd_pad("2", Pt::new(0, 2_000_000), 1_500_000, 1_500_000),
            ],
        );
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        Arc::make_mut(&mut st.components).insert("J1".into(), j1);
        Arc::make_mut(&mut st.nets).insert(
            "5V".into(),
            Net {
                name: "5V".into(),
                pads: vec![PadRef::new("U1", "1"), PadRef::new("J1", "1")],
                class: tracera_core::NetClass {
                    current_ma: Some(2_000),
                    ..Default::default()
                },
                power_source: true,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("U1", "2"), PadRef::new("J1", "2")],
                class: Default::default(),
                power_source: false,
            },
        );

        // Case 1: Short fine-pitch neck-down (1.5 mm @ 0.25 mm) -> wide trunk (0.70 mm) passes DrcTraceWidth!
        // Meanwhile thin GND return (0.20 mm, no pour) triggers LintPowerNeckdown Warning!
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(10 * NM_PER_MM, 15 * NM_PER_MM),
            b: Pt::new(11_500_000, 15 * NM_PER_MM),
            width_nm: 250_000,
            net: "5V".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(11_500_000, 15 * NM_PER_MM),
            b: Pt::new(30 * NM_PER_MM, 15 * NM_PER_MM),
            width_nm: 700_000,
            net: "5V".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(10 * NM_PER_MM, 17 * NM_PER_MM),
            b: Pt::new(30 * NM_PER_MM, 17 * NM_PER_MM),
            width_nm: 200_000,
            net: "GND".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });

        let rep1 = verify_board(&st);
        assert!(
            !rep1
                .drc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::DrcTraceWidth),
            "short fine-pitch neck-down + wide trunk must pass DrcTraceWidth: {:?}",
            rep1.drc_errors
        );
        assert!(
            rep1.lint_warnings.iter().any(|w| {
                w.kind == ViolationKind::LintPowerNeckdown
                    && w.message.contains("undersized ground return")
            }),
            "thin 0.20mm GND return without pour under 2A rail must warn: {:?}",
            rep1.lint_warnings
        );

        // Case 2: Narrowing the long 5V trunk to 0.25 mm (< 0.65 mm IPC-2152) triggers DrcTraceWidth Error!
        let mut st_thin = st.clone();
        Arc::make_mut(&mut st_thin.tracks)[1].width_nm = 250_000;
        let rep2 = verify_board(&st_thin);
        assert!(
            rep2.drc_errors.iter().any(|e| {
                e.kind == ViolationKind::DrcTraceWidth
                    && e.message.contains("narrower than net class minimum")
                    && e.message.contains("I=2000mA")
            }),
            "0.25mm trunk on 2A net must fail DrcTraceWidth: {:?}",
            rep2.drc_errors
        );

        // Case 3: Adding a GND plane intent clears the thin ground-return warning!
        let mut st_pour = st.clone();
        Arc::make_mut(&mut st_pour.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: vec![],
        });
        let rep3 = verify_board(&st_pour);
        assert!(
            !rep3
                .lint_warnings
                .iter()
                .any(|w| w.message.contains("undersized ground return")),
            "GND plane intent must clear thin ground-return warning: {:?}",
            rep3.lint_warnings
        );

        // Case 4 (B-P1 #13): Tiny 3x3mm GND corner pour (< 25% of 30x20mm board) MUST NOT silence thin GND return!
        let mut st_tiny_pour = st.clone();
        Arc::make_mut(&mut st_tiny_pour.pours).push(tracera_core::CopperPour {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            shapes: vec![PourShape {
                outer: vec![
                    Pt::new(1_000_000, 1_000_000),
                    Pt::new(4_000_000, 1_000_000),
                    Pt::new(4_000_000, 4_000_000),
                    Pt::new(1_000_000, 4_000_000),
                ],
                holes: vec![],
            }],
            spokes: vec![],
        });
        let rep4 = verify_board(&st_tiny_pour);
        assert!(
            rep4.lint_warnings.iter().any(|w| {
                w.kind == ViolationKind::LintPowerNeckdown
                    && w.message.contains("undersized ground return")
            }),
            "tiny 3x3mm corner GND pour (<25% board area) must NOT silence thin ground return: {:?}",
            rep4.lint_warnings
        );
    }
}
