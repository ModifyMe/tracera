//! Connector-access and MLCC flex-crack DFM lints (all Severity::Warning).
//!
//! * `LintConnectorAccess`: side-entry connectors (USB-C, JST-SH right-angle, screw-terminal
//!   wire entry) must face a board edge, sit near it, and have a clear mating corridor.
//! * `LintMlccEdgeStress`: 0805/1206/1210 MLCC pads within 2.0 mm of the board outline,
//!   a cutout, or a V-score line (depaneling / board-flex crack risk).

use crate::drc::{push_viol_target, NmMm};
use tracera_core::{
    local_to_board, oriented_roundrect_dist, point_in_polygon, segment_to_oriented_roundrect_dist,
    BoardState, Component, MountType, OrientedRoundRect, Pt, Severity, VerifyReport, ViolationKind,
    NM_PER_MM,
};

/// Max shell-face recess of an edge-overhang plug receptacle (USB-C) behind the board edge:
/// the plug overmold reaches below the PCB top surface, so the shell must sit ~flush.
const PLUG_FACE_TOL_NM: i64 = 500_000;
/// Max mating-face recess of a right-angle cable receptacle (JST-SH; plug rides above the PCB).
const CABLE_FACE_TOL_NM: i64 = 3_000_000;
/// A screw-terminal wire-entry side is usable if its edge lies within this distance.
const WIRE_FACE_TOL_NM: i64 = 10_000_000;
/// Courtyards merely touching the corridor boundary do not block it.
const CORRIDOR_EPS_NM: i64 = 50_000;
const MLCC_EDGE_NM: i64 = 2 * NM_PER_MM;

/// Connector access class: 1 = edge-overhang plug receptacle, 2 = right-angle cable
/// receptacle, 3 = screw terminal (symmetric footprint, wire entry along local +/-Y).
#[inline(never)]
fn conn_class(c: &Component) -> u8 {
    let n = c.footprint_name.as_str();
    // Built-in preset signatures only (imported KiCad footprints use other local frames).
    if n == "USB_C_Receptacle_HRO_TYPE-C-31-M-12"
        && c.pads.iter().any(|p| p.id == "A1B12" && p.pos.y > 0)
    {
        1
    } else if n.starts_with("JST_SH_SM0")
        && n.ends_with("B-SRSS-TB")
        && !c.allow_edge_overhang
        && c.pads.iter().any(|p| p.id == "1" && p.pos.y > 0)
    {
        2
    } else if n.starts_with("TerminalBlock_1x")
        && !c.allow_edge_overhang
        && !c.pads.is_empty()
        && c.pads.iter().all(|p| p.pos.y == 0)
    {
        3
    } else {
        0
    }
}

/// Component-local mating direction: every built-in side-entry connector mates toward -Y
/// (vertical `jst_ph`/`header` and unrecognized footprints have none).
fn mating_dir_local(c: &Component) -> Option<(i8, i8)> {
    (conn_class(c) != 0).then_some((0, -1))
}

/// Board-frame axis-aligned direction (1 mm long) of a local direction, honoring rotation and
/// bottom-side mirror; `None` for non-orthogonal rotations.
fn world_dir(c: &Component, d: (i8, i8)) -> Option<Pt> {
    let v = local_to_board(
        Pt::new(d.0 as i64 * NM_PER_MM, d.1 as i64 * NM_PER_MM),
        Pt::new(0, 0),
        c.rot_mdeg,
        c.is_bottom(),
    );
    (v.x == 0 || v.y == 0).then_some(v)
}

/// Distance from `p` along axis direction `u` to the first board-outline/cutout edge
/// (0 if `p` is not on the board).
#[inline(never)]
fn ray_to_edge(p: Pt, u: Pt, outer: &[Pt], cuts: &[Vec<Pt>]) -> i64 {
    if !point_in_polygon(p, outer) || cuts.iter().any(|c| point_in_polygon(p, c)) {
        return 0;
    }
    let (ux, uy) = (u.x.signum() as i128, u.y.signum() as i128);
    let along = |q: Pt| (q.x - p.x) as i128 * ux + (q.y - p.y) as i128 * uy;
    let across = |q: Pt| (q.y - p.y) as i128 * ux - (q.x - p.x) as i128 * uy;
    let mut best = i64::MAX;
    for poly in std::iter::once(outer).chain(cuts.iter().map(Vec::as_slice)) {
        let n = poly.len();
        for i in 0..n {
            let (a, b) = (poly[i], poly[(i + 1) % n]);
            let (la, lb, ca, cb) = (along(a), along(b), across(a), across(b));
            let t = if ca == cb {
                if ca != 0 || (la < 0 && lb < 0) {
                    continue;
                }
                la.min(lb).max(0)
            } else if ca.signum() * cb.signum() <= 0 {
                la + (lb - la) * (-ca) / (cb - ca)
            } else {
                continue;
            };
            if t >= 0 {
                best = best.min(t as i64);
            }
        }
    }
    best
}

/// First same-side assembled courtyard intruding the mating corridor swept `len` from the
/// local face line `y = face_y` along world direction `u`.
#[inline(never)]
fn corridor_blocker<'a>(
    state: &'a BoardState,
    c: &Component,
    face_y: i64,
    u: Pt,
    len: i64,
) -> Option<&'a str> {
    if len <= CORRIDOR_EPS_NM {
        return None;
    }
    let f0 = local_to_board(
        Pt::new(c.body.min_x, face_y),
        c.pos,
        c.rot_mdeg,
        c.is_bottom(),
    );
    let f1 = local_to_board(
        Pt::new(c.body.max_x, face_y),
        c.pos,
        c.rot_mdeg,
        c.is_bottom(),
    );
    let lo = Pt::new(f0.x.min(f1.x), f0.y.min(f1.y));
    let hi = Pt::new(f0.x.max(f1.x), f0.y.max(f1.y));
    let (dx, dy) = (u.x.signum() * len, u.y.signum() * len);
    let lo = Pt::new(lo.x + dx.min(0), lo.y + dy.min(0));
    let hi = Pt::new(hi.x + dx.max(0), hi.y + dy.max(0));
    let (w, h) = (
        hi.x - lo.x - 2 * CORRIDOR_EPS_NM,
        hi.y - lo.y - 2 * CORRIDOR_EPS_NM,
    );
    if w <= 0 || h <= 0 {
        return None;
    }
    let mid = Pt::new((lo.x + hi.x) / 2, (lo.y + hi.y) / 2);
    let corr = OrientedRoundRect::new(mid, w, h, 0, 0);
    state
        .components
        .values()
        .find(|o| {
            o.refdes != c.refdes
                && !o.dnp
                && o.side == c.side
                && o.mount_type != MountType::Mech
                && oriented_roundrect_dist(&corr, &o.world_courtyard_oriented()) == 0
        })
        .map(|o| o.refdes.as_str())
}

#[inline(never)]
fn warn_conn(rep: &mut VerifyReport, c: &Component, m: std::fmt::Arguments<'_>, hint: &str) {
    push_viol_target(
        &mut rep.lint_warnings,
        Severity::Warning,
        ViolationKind::LintConnectorAccess,
        Some(c.side),
        Some(c.pos),
        m,
        Some(hint),
        Some(&c.refdes),
        None,
        None,
    );
}

#[inline(never)]
fn check_connectors(state: &BoardState, rep: &mut VerifyReport) {
    let Some(ol) = state.outline.as_deref() else {
        return;
    };
    let (outer, cuts) = (ol.outer.as_slice(), ol.cutouts.as_slice());
    for c in state.components.values() {
        let class = conn_class(c);
        let Some(u) = mating_dir_local(c).and_then(|d| world_dir(c, d)) else {
            continue;
        };
        let at = |y: i64| {
            local_to_board(
                Pt::new(c.body.center().x, y),
                c.pos,
                c.rot_mdeg,
                c.is_bottom(),
            )
        };
        let back = Pt::new(-u.x, -u.y);
        if class == 3 {
            // Symmetric terminal footprint: either +/-Y side may carry the wire entry.
            let mut worst: Option<(i64, Option<&str>)> = None;
            for (fy, d) in [(c.body.min_y, u), (c.body.max_y, back)] {
                let dist = ray_to_edge(at(fy), d, outer, cuts);
                let blk = corridor_blocker(state, c, fy, d, dist.min(WIRE_FACE_TOL_NM));
                if dist <= WIRE_FACE_TOL_NM && blk.is_none() {
                    worst = None;
                    break;
                }
                if worst.is_none_or(|w| dist < w.0) {
                    worst = Some((dist, blk));
                }
            }
            if let Some((dist, blk)) = worst {
                warn_conn(
                    rep,
                    c,
                    format_args!(
                        "terminal {} has no wire-entry side with clear edge access (nearest edge {}mm, blocked by {})",
                        c.refdes,
                        NmMm(dist, 2),
                        blk.unwrap_or("-")
                    ),
                    "put a wire-entry side within 10mm of a board edge with no parts in front",
                );
            }
            continue;
        }
        let tol = if class == 1 {
            PLUG_FACE_TOL_NM
        } else {
            CABLE_FACE_TOL_NM
        };
        let mut fwd = ray_to_edge(at(c.body.min_y), u, outer, cuts);
        let rear = ray_to_edge(at(c.body.max_y), back, outer, cuts);
        // A mouth on/outside the outline (ray 0) is flush only if the board lies behind it
        // (rear ray longer); otherwise the body hangs off the board and the mouth looks inward.
        if fwd == 0 && rear == 0 {
            fwd = tol + 1;
        }
        if fwd > tol {
            let hint = "face the mouth to the nearest edge and set it flush (edge(side, inset=0))";
            if rear < fwd {
                warn_conn(
                    rep,
                    c,
                    format_args!(
                        "connector {} mating face points inward, away from its nearest board edge",
                        c.refdes
                    ),
                    hint,
                );
            } else {
                warn_conn(
                    rep,
                    c,
                    format_args!(
                        "connector {} mating face recessed {}mm from the board edge it faces (> {}mm)",
                        c.refdes,
                        NmMm(fwd, 2),
                        NmMm(tol, 1)
                    ),
                    hint,
                );
            }
        } else if let Some(b) = corridor_blocker(state, c, c.body.min_y, u, fwd) {
            warn_conn(
                rep,
                c,
                format_args!(
                    "connector {} mating corridor to the board edge is blocked by {}",
                    c.refdes, b
                ),
                "keep the plug/cable path between connector mouth and edge free of parts",
            );
        }
    }
}

#[inline(never)]
fn check_mlcc_edge(state: &BoardState, rep: &mut VerifyReport) {
    let Some(ol) = state.outline.as_deref() else {
        return;
    };
    let mut edges: Vec<(Pt, Pt)> = ol.vscore_lines.clone();
    for poly in std::iter::once(&ol.outer).chain(ol.cutouts.iter()) {
        let n = poly.len();
        edges.extend((0..n).map(|i| (poly[i], poly[(i + 1) % n])));
    }
    for c in state.components.values() {
        if c.dnp
            || !matches!(
                c.footprint_name.as_str(),
                "CAP_0805" | "CAP_1206" | "CAP_1210"
            )
        {
            continue;
        }
        let mut best = i64::MAX;
        for p in &c.pads {
            let r = c.pad_world_oriented(p);
            if !point_in_polygon(r.center, &ol.outer) {
                best = 0;
            }
            for &(a, b) in &edges {
                best = best.min(segment_to_oriented_roundrect_dist(a, b, &r));
            }
        }
        if best < MLCC_EDGE_NM {
            push_viol_target(
                &mut rep.lint_warnings,
                Severity::Warning,
                ViolationKind::LintMlccEdgeStress,
                Some(c.side),
                Some(c.pos),
                format_args!(
                    "MLCC {} ({}) pad {}mm from board edge/V-score (< 2.0mm): flex-crack risk",
                    c.refdes,
                    &c.footprint_name[4..],
                    NmMm(best, 2)
                ),
                Some("move >= 2mm inward and orient the pads parallel to the edge"),
                Some(&c.refdes),
                None,
                None,
            );
        }
    }
}

#[inline(never)]
pub(crate) fn run_dfm_opt_lints(state: &BoardState, rep: &mut VerifyReport) {
    check_connectors(state, rep);
    check_mlcc_edge(state, rep);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};
    use std::sync::Arc;
    use tracera_core::{
        BoardOutline, DesignRules, HoleType, Layer, Pad, PadShape, PinType, RectNm,
    };

    const MM: i64 = NM_PER_MM;

    fn pad(id: &str, x: i64, y: i64, w: i64, h: i64) -> Pad {
        Pad {
            id: id.into(),
            pos: Pt::new(x, y),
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

    fn comp(fp: &str, pads: Vec<Pad>, body: RectNm, courtyard: RectNm) -> Component {
        Component {
            refdes: String::new(),
            footprint_name: fp.into(),
            value: String::new(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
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
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        }
    }

    /// Mirrors `tracera_fp::presets::usb_c("16p_m12")` (mouth -Y, edge datum y = 0).
    fn usb_c() -> Component {
        let mut c = comp(
            "USB_C_Receptacle_HRO_TYPE-C-31-M-12",
            vec![pad("A1B12", -3_200_000, 5_600_000, 600_000, 1_150_000)],
            RectNm::new(-4_470_000, -1_400_000, 4_470_000, 5_950_000),
            RectNm::new(-5_150_000, -1_600_000, 5_150_000, 6_450_000),
        );
        c.allow_edge_overhang = true;
        c
    }

    /// Mirrors `tracera_fp::presets::jst_sh(4)` (mouth -Y, body face y = -2.15 mm).
    fn jst_sh() -> Component {
        let mut c = comp(
            "JST_SH_SM04B-SRSS-TB",
            vec![pad("1", -1_500_000, 2_000_000, 600_000, 1_550_000)],
            RectNm::new(-3_000_000, -2_150_000, 3_000_000, 2_150_000),
            RectNm::new(-3_650_000, -2_400_000, 3_650_000, 3_050_000),
        );
        c.edge_datum_local = Pt::new(0, -2_150_000);
        c
    }

    /// Mirrors `tracera_fp::presets::screw_terminal(2, 5.08)` (symmetric 11.16 x 7.6 mm body).
    fn terminal() -> Component {
        let body = RectNm::from_center_size(Pt::new(0, 0), 11_160_000, 7_600_000);
        let mut c = comp(
            "TerminalBlock_1x02_P5.08mm",
            vec![
                pad("1", -2_540_000, 0, 2_400_000, 2_400_000),
                pad("2", 2_540_000, 0, 2_400_000, 2_400_000),
            ],
            body,
            body.expand(250_000),
        );
        c.mount_type = MountType::Tht;
        c
    }

    fn mlcc(pkg: &str) -> Component {
        comp(
            &format!("CAP_{}", pkg),
            vec![
                pad("1", -975_000, 0, 1_000_000, 1_400_000),
                pad("2", 975_000, 0, 1_000_000, 1_400_000),
            ],
            RectNm::from_center_size(Pt::new(0, 0), 2_000_000, 1_250_000),
            RectNm::from_center_size(Pt::new(0, 0), 3_400_000, 2_000_000),
        )
    }

    fn place(mut c: Component, r: &str, x: i64, y: i64, rot_deg: i32, bottom: bool) -> Component {
        c.refdes = r.into();
        c.pos = Pt::new(x, y);
        c.rot_mdeg = rot_deg * 1000;
        if bottom {
            c.side = Layer::Bottom;
        }
        c
    }

    fn lint(parts: Vec<Component>) -> Vec<(ViolationKind, String)> {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(40 * MM, 30 * MM, 1_600_000, 1)));
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        st.components = Arc::new(parts.into_iter().map(|c| (c.refdes.clone(), c)).collect());
        let mut rep = VerifyReport::default();
        run_dfm_opt_lints(&st, &mut rep);
        rep.lint_warnings
            .iter()
            .map(|v| (v.kind, v.refdes.clone().unwrap_or_default()))
            .collect()
    }

    fn conn_hits(parts: Vec<Component>) -> usize {
        lint(parts)
            .iter()
            .filter(|(k, _)| *k == ViolationKind::LintConnectorAccess)
            .count()
    }

    #[test]
    fn test_mating_dir_rotation_and_bottom_mirror() {
        let dir = |rot: i32, bottom: bool| {
            let c = place(usb_c(), "J1", 0, 0, rot, bottom);
            world_dir(&c, mating_dir_local(&c).unwrap()).unwrap()
        };
        assert_eq!(dir(0, false), Pt::new(0, -MM));
        assert_eq!(dir(90, false), Pt::new(MM, 0));
        assert_eq!(dir(180, false), Pt::new(0, MM));
        assert_eq!(dir(270, false), Pt::new(-MM, 0)); // edge("west") USB-C
        assert_eq!(dir(90, true), Pt::new(MM, 0));
        assert_eq!(dir(270, true), Pt::new(-MM, 0));
        // Non-orthogonal rotations are skipped
        let c = place(usb_c(), "J1", 0, 0, 45, false);
        assert!(world_dir(&c, (0, -1)).is_none());
        // Vertical / unknown / imported-KiCad-like footprints have no mating direction
        let mut ph = jst_sh();
        ph.footprint_name = "JST_PH_B4B-PH-K".into();
        assert!(mating_dir_local(&ph).is_none());
        let mut kicad_usb = usb_c();
        kicad_usb.pads[0].id = "A1".into();
        assert!(mating_dir_local(&kicad_usb).is_none());
        let mut kicad_sh = jst_sh();
        kicad_sh.allow_edge_overhang = true;
        assert!(mating_dir_local(&kicad_sh).is_none());
    }

    #[test]
    fn test_usb_c_flush_edges_all_rotations_clean() {
        // Datum exactly on each edge, mouth outward: 0=south, 90=east, 180=north, 270=west.
        for (x, y, rot) in [(20, 0, 0), (40, 15, 90), (20, 30, 180), (0, 15, 270)] {
            assert_eq!(
                conn_hits(vec![place(usb_c(), "J1", x * MM, y * MM, rot, false)]),
                0
            );
        }
        assert_eq!(
            conn_hits(vec![place(usb_c(), "J1", 40 * MM, 15 * MM, 90, true)]),
            0
        );
        assert_eq!(
            conn_hits(vec![place(usb_c(), "J1", 0, 15 * MM, 270, true)]),
            0
        );
        // Shell flush with the edge (datum inset 1.4 mm) and 0.4 mm behind it are within tolerance
        for inset in [1_400_000, 1_800_000] {
            assert_eq!(
                conn_hits(vec![place(usb_c(), "J1", inset, 15 * MM, 270, false)]),
                0
            );
        }
        assert_eq!(
            conn_hits(vec![place(usb_c(), "J1", 800_000, 15 * MM, 270, false)]),
            0
        );
    }

    #[test]
    fn test_usb_c_recessed_or_inward_warns() {
        // edge("south", inset=2.5): shell face 1.1 mm behind the edge
        let w = lint(vec![place(usb_c(), "J3", 20 * MM, 2_500_000, 0, false)]);
        assert_eq!(
            w,
            vec![(ViolationKind::LintConnectorAccess, "J3".to_string())]
        );
        // Mouth pointing east into the board, rear shell 0.55 mm from the west edge
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(40 * MM, 30 * MM, 1_600_000, 1)));
        let j = place(usb_c(), "J1", 6_500_000, 15 * MM, 90, false);
        st.components = Arc::new([("J1".to_string(), j)].into_iter().collect());
        let mut rep = VerifyReport::default();
        run_dfm_opt_lints(&st, &mut rep);
        assert_eq!(rep.lint_warnings.len(), 1);
        assert!(rep.lint_warnings[0].message.contains("points inward"));
        // Bottom-side mirror: rot 270 on bottom faces west, so near the east edge it points inward
        assert_eq!(
            conn_hits(vec![place(usb_c(), "J1", 33_500_000, 15 * MM, 270, true)]),
            1
        );
        // Datum exactly on the outline but mouth turned inward (shell face 1.4 mm inside)
        assert_eq!(
            conn_hits(vec![place(usb_c(), "J1", 0, 15 * MM, 90, false)]),
            1
        );
        assert_eq!(
            conn_hits(vec![place(usb_c(), "J1", 40 * MM, 15 * MM, 270, true)]),
            1
        );
        // inset=0 inward JST-SH: face exactly on the west outline, body off the board (the
        // face ray was 0 and passed silently); same for one straddling the edge (c_usb J2)
        let w = lint(vec![place(jst_sh(), "J2", -2_150_000, 15 * MM, 90, false)]);
        assert_eq!(
            w,
            vec![(ViolationKind::LintConnectorAccess, "J2".to_string())]
        );
        assert_eq!(
            conn_hits(vec![place(jst_sh(), "J2", 0, 29_150_000, 0, true)]),
            1
        );
        // overhanging flush USB-C (face outside, board behind it) stays clean
        assert_eq!(
            conn_hits(vec![place(usb_c(), "J1", 0, 15 * MM, 270, true)]),
            0
        );
    }

    #[test]
    fn test_jst_sh_recess_tolerance_and_corridor() {
        // Qwiic-style placement: body face 2.05 mm from the east edge -> clean
        let j = || place(jst_sh(), "J2", 40 * MM - 4_200_000, 15 * MM, 90, false);
        assert_eq!(conn_hits(vec![j()]), 0);
        // Recessed 5 mm -> warns
        assert_eq!(
            conn_hits(vec![place(
                jst_sh(),
                "J2",
                40 * MM - 7_150_000,
                15 * MM,
                90,
                false
            )]),
            1
        );
        // Facing inward from the west edge -> warns
        assert_eq!(
            conn_hits(vec![place(jst_sh(), "J2", 2_500_000, 15 * MM, 90, false)]),
            1
        );
        // A 0805 cap sitting in front of the mouth blocks the corridor
        let mut blocker = place(mlcc("0805"), "R9", 39 * MM, 15 * MM, 90, false);
        blocker.footprint_name = "RES_0805".into();
        let w = lint(vec![j(), blocker.clone()]);
        assert_eq!(
            w,
            vec![(ViolationKind::LintConnectorAccess, "J2".to_string())]
        );
        // ...unless DNP, a mechanical part, or on the other side
        let mut dnp = blocker.clone();
        dnp.dnp = true;
        assert_eq!(conn_hits(vec![j(), dnp]), 0);
        let mut mech = blocker.clone();
        mech.mount_type = MountType::Mech;
        assert_eq!(conn_hits(vec![j(), mech]), 0);
        let mut bot = blocker;
        bot.side = Layer::Bottom;
        assert_eq!(conn_hits(vec![j(), bot]), 0);
        // Part beside (not in front of) the connector does not block
        let beside = place(mlcc("0805"), "C8", 39 * MM, 20 * MM, 90, false);
        assert_eq!(conn_hits(vec![j(), beside]), 0);
    }

    #[test]
    fn test_screw_terminal_either_side_wire_entry() {
        // Rear (+Y) side faces the west edge 1.7 mm away: fine even though -Y points inward
        let t = place(terminal(), "J1", 5_500_000, 15 * MM, 90, false);
        let front = place(mlcc("0805"), "C1", 11 * MM, 15 * MM, 0, false);
        assert_eq!(conn_hits(vec![t.clone(), front.clone()]), 0);
        assert_eq!(
            conn_hits(vec![place(
                terminal(),
                "J1",
                5_500_000,
                15 * MM,
                270,
                false
            )]),
            0
        );
        assert_eq!(
            conn_hits(vec![place(terminal(), "J1", 5_500_000, 15 * MM, 90, true)]),
            0
        );
        // Mid-board terminal (both sides >= 10 mm from an edge) warns
        assert_eq!(
            conn_hits(vec![place(terminal(), "J1", 20 * MM, 15 * MM, 90, false)]),
            1
        );
        // Near-edge side blocked by a part and the other side far away -> warns
        let blk = place(mlcc("0805"), "C2", 600_000, 15 * MM, 90, false);
        let t2 = place(terminal(), "J1", 6 * MM, 15 * MM, 90, false);
        assert_eq!(conn_hits(vec![t2, blk, front]), 1);
    }

    #[test]
    fn test_mlcc_edge_stress() {
        let hit = |pkg: &str, x: i64, y: i64, rot: i32| {
            lint(vec![place(mlcc(pkg), "C1", x, y, rot, false)])
                .iter()
                .any(|(k, r)| *k == ViolationKind::LintMlccEdgeStress && r == "C1")
        };
        // Pad outer edge at x = 2.5 - 1.475 = 1.025 mm from the west edge
        assert!(hit("0805", 2_500_000, 15 * MM, 0));
        assert!(hit("1206", 2_500_000, 15 * MM, 0));
        assert!(hit("1210", 20 * MM, 29 * MM, 90));
        // >= 2 mm away is clean; 0603 / non-capacitor footprints are out of scope
        assert!(!hit("0805", 3_500_000, 15 * MM, 0));
        assert!(!hit("0603", 2_500_000, 15 * MM, 0));
        let mut r = place(mlcc("0805"), "C1", 2_500_000, 15 * MM, 0, false);
        r.footprint_name = "RES_1206".into();
        assert!(lint(vec![r]).is_empty());
        let mut d = place(mlcc("0805"), "C1", 2_500_000, 15 * MM, 0, false);
        d.dnp = true;
        assert!(lint(vec![d]).is_empty());
        // V-score line through the board interior counts as an edge
        let mut st = BoardState::new();
        let mut ol = BoardOutline::rect(40 * MM, 30 * MM, 1_600_000, 1);
        ol.vscore_lines
            .push((Pt::new(20 * MM, 0), Pt::new(20 * MM, 30 * MM)));
        st.outline = Some(Arc::new(ol));
        let c = place(mlcc("1206"), "C5", 22 * MM, 15 * MM, 0, false);
        st.components = Arc::new([("C5".to_string(), c)].into_iter().collect());
        let mut rep = VerifyReport::default();
        run_dfm_opt_lints(&st, &mut rep);
        assert_eq!(rep.lint_warnings.len(), 1);
        assert_eq!(rep.lint_warnings[0].kind, ViolationKind::LintMlccEdgeStress);
    }
}
