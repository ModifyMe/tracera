//! Senior-EE power-integrity / SI / thermal craftsmanship lints (all Severity::Warning).
//!
//! Every check is deliberately conservative: it only fires when the topology identifies
//! the current path, hot loop, or reference transition unambiguously, and it dedups
//! against the pre-existing placement-span / decoupling / circuit lints.

use std::ptr;

use tracera_core::{
    cross128, dist_sq128, ipc2152_width_nm, isqrt128, oriented_roundrect_dist, point_in_polygon,
    point_to_oriented_roundrect_dist, point_to_segment_dist_sq, segment_to_oriented_roundrect_dist,
    segment_to_segment_dist_sq, via_rating_ma, BoardState, Component, Layer, MountType,
    OrientedRoundRect, Pad, PinType, PourShape, Pt, Severity, VerifyReport, ViolationKind,
};

use crate::drc::{is_power_rail_net, push_viol_target, NmMm};

const MM: i64 = 1_000_000;

/// One copper pad that belongs to a net (flat table shared by every lint).
struct P<'a> {
    c: &'a Component,
    p: &'a Pad,
    net: &'a str,
    r: OrientedRoundRect,
    m: u8,
}

#[inline(never)]
pub(crate) fn run_ee_opt_lints(state: &BoardState, rep: &mut VerifyReport) {
    let mut t: Vec<P<'_>> = Vec::new();
    for net in state.nets.values() {
        for pr in &net.pads {
            if let Some((c, p, _)) = state.resolve_pad(pr) {
                if p.has_copper() {
                    let m = if p.is_tht() { 0xff } else { bit(c.side) };
                    t.push(P {
                        c,
                        p,
                        net: &net.name,
                        r: c.pad_world_oriented(p),
                        m,
                    });
                }
            }
        }
    }
    check_current_paths(state, &t, rep);
    check_hot_loops(state, &t, rep);
    check_pin_decoupling(state, &t, rep);
    check_noise_coupling(state, &t, rep);
    check_thermal(state, &t, rep);
    check_return_vias(state, &t, rep);
}

// ---------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn warn(
    rep: &mut VerifyReport,
    kind: ViolationKind,
    layer: Option<Layer>,
    pos: Pt,
    msg: std::fmt::Arguments<'_>,
    hint: &str,
    refdes: Option<&str>,
    net: &str,
) {
    push_viol_target(
        &mut rep.lint_warnings,
        Severity::Warning,
        kind,
        layer,
        Some(pos),
        msg,
        Some(hint),
        refdes,
        None,
        Some(net),
    );
}

#[inline(always)]
fn bit(l: Layer) -> u8 {
    1u8 << l.idx()
}

#[inline]
fn sq(v: i64) -> i128 {
    (v as i128) * (v as i128)
}

/// True if a materialized same-net pour on any layer in `mask` contains `p` (outer ring).
#[inline(never)]
fn pour_covers(state: &BoardState, net: &str, mask: u8, p: Pt) -> bool {
    state.pours.iter().any(|c| {
        c.net == net
            && mask & bit(c.layer) != 0
            && c.shapes.iter().any(|s| point_in_polygon(p, &s.outer))
    })
}

/// Case-insensitive "contains (or, if `pre`, starts with) any `|`-separated upper-case key".
#[inline(never)]
fn has_any(hay: &str, keys: &str, pre: bool) -> bool {
    let up = hay.to_ascii_uppercase();
    keys.split('|').any(|k| {
        if pre {
            up.starts_with(k)
        } else {
            up.contains(k)
        }
    })
}

#[inline(never)]
fn is_cap(c: &Component) -> bool {
    c.refdes.starts_with('C') && has_any(&c.footprint_name, "CAP_|C_|CP_", true)
}

#[inline(never)]
fn is_ic(c: &Component) -> bool {
    c.refdes.starts_with('U') && c.mount_type == MountType::Smd && c.pads.len() >= 4
}

fn is_gnd(n: &str) -> bool {
    BoardState::is_ground_net_name(n)
}

/// Case-insensitive exact match against any `|`-separated upper-case key.
#[inline(never)]
fn eq_any(name: &str, keys: &str) -> bool {
    let up = name.to_ascii_uppercase();
    keys.split('|').any(|k| k == up)
}

fn is_sw_net(name: &str) -> bool {
    eq_any(name, "PH|SW|LX|BUCK_SW|SW_NODE|SW1|SW2|LX1|LX2")
}

/// True if one of the pin aliases `keys` of `c` names `pad`.
#[inline(never)]
fn alias_is(c: &Component, pad: &Pad, keys: &[&str]) -> bool {
    keys.iter().any(|k| {
        c.pin_aliases
            .get(*k)
            .is_some_and(|ids| ids.contains(&pad.id))
    })
}

#[inline(never)]
fn class_ma(state: &BoardState, net: &str) -> i64 {
    state
        .nets
        .get(net)
        .and_then(|n| n.class.current_ma)
        .unwrap_or(0)
}

/// Sibling pad (same component, different pad) on a GND net (`gnd`), or on a non-GND net
/// not listed in `not`.
#[inline(never)]
fn sib<'t, 'a>(t: &'t [P<'a>], e: &P<'a>, gnd: bool, not: &[&str]) -> Option<&'t P<'a>> {
    t.iter().find(|x| {
        ptr::eq(x.c, e.c) && x.p.id != e.p.id && is_gnd(x.net) == gnd && !not.contains(&x.net)
    })
}

/// Loop area (mm^2) of 4 unordered loop points: exact convex-hull area (the 4 triangle areas
/// sum to twice the hull, convex or not; a fixed-order shoelace over pin centres can
/// self-intersect and cancel) plus a 1 mm conductor / return-spread band (~2 x diameter
/// x 1 mm) so a long thin VIN-CIN-GND run to a remote CIN still counts. Heuristic estimate in
/// um: i64 products stay exact for any board.
#[inline(never)]
fn loop_mm2(a: Pt, b: Pt, c: Pt, d: Pt) -> i64 {
    let p = [a, b, c, d].map(|q| (q.x / 1000, q.y / 1000));
    let (mut a4, mut d2) = (0_i64, 0_i64);
    for i in 0..4 {
        let (o, q, r) = (p[i], p[(i + 1) & 3], p[(i + 2) & 3]);
        let (qx, qy, rx, ry) = (q.0 - o.0, q.1 - o.1, r.0 - o.0, r.1 - o.1);
        a4 += (qx * ry - qy * rx).abs();
        d2 = d2.max(qx * qx + qy * qy).max(rx * rx + ry * ry);
    }
    (a4 / 4 + 2_000 * isqrt128(d2 as i128)) / 1_000_000
}

// ---------------------------------------------------------------------------
// (#1) Series-path copper graph: LintViaAmpacity + LintPowerNeckdown
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
enum G<'a> {
    Pad(OrientedRoundRect),
    Seg(Pt, Pt, i64),
    Circ(Pt, i64),
    Pour(&'a PourShape),
}

struct Node<'a> {
    mask: u8,
    g: G<'a>,
    /// 1 / 2 = pad of heavy terminal component X / Y, 0 otherwise.
    hc: u8,
    /// Track width / via drill (0 otherwise).
    w: i64,
}

fn in_pour(p: Pt, s: &PourShape) -> bool {
    point_in_polygon(p, &s.outer) && !s.holes.iter().any(|h| point_in_polygon(p, h))
}

#[inline(never)]
fn touch(a: &G<'_>, b: &G<'_>) -> bool {
    const T: i64 = 2_000;
    let ring_seg = |ring: &[Pt], p: Pt, q: Pt, tol2: i128| -> bool {
        let n = ring.len();
        n >= 3 && (0..n).any(|i| segment_to_segment_dist_sq(p, q, ring[i], ring[(i + 1) % n]) <= tol2)
    };
    let ring_pt = |ring: &[Pt], c: Pt, tol2: i128| -> bool {
        let n = ring.len();
        n >= 3 && (0..n).any(|i| point_to_segment_dist_sq(c, ring[i], ring[(i + 1) % n]) <= tol2)
    };
    let ring_pad = |ring: &[Pt], r: &OrientedRoundRect| -> bool {
        let n = ring.len();
        n >= 3 && (0..n).any(|i| segment_to_oriented_roundrect_dist(ring[i], ring[(i + 1) % n], r) <= T)
    };
    match (a, b) {
        (G::Pad(r1), G::Pad(r2)) => oriented_roundrect_dist(r1, r2) <= T,
        (G::Pad(r), G::Seg(p, q, h)) | (G::Seg(p, q, h), G::Pad(r)) => {
            segment_to_oriented_roundrect_dist(*p, *q, r) <= h + T
        }
        (G::Pad(r), G::Circ(c, rr)) | (G::Circ(c, rr), G::Pad(r)) => {
            point_to_oriented_roundrect_dist(*c, r) <= rr + T
        }
        (G::Seg(p, q, h), G::Seg(s, t, k)) => {
            segment_to_segment_dist_sq(*p, *q, *s, *t) <= sq(h + k + T)
        }
        (G::Seg(p, q, h), G::Circ(c, r)) | (G::Circ(c, r), G::Seg(p, q, h)) => {
            point_to_segment_dist_sq(*c, *p, *q) <= sq(h + r + T)
        }
        (G::Circ(c, r), G::Circ(d, s)) => dist_sq128(*c, *d) <= sq(r + s + T),
        (G::Pour(s), G::Pad(r)) | (G::Pad(r), G::Pour(s)) => {
            in_pour(r.center, s) || ring_pad(&s.outer, r) || s.holes.iter().any(|h| ring_pad(h, r))
        }
        (G::Pour(s), G::Seg(p, q, hw)) | (G::Seg(p, q, hw), G::Pour(s)) => {
            let t2 = sq(hw + T);
            in_pour(*p, s)
                || in_pour(*q, s)
                || ring_seg(&s.outer, *p, *q, t2)
                || s.holes.iter().any(|h| ring_seg(h, *p, *q, t2))
        }
        (G::Pour(s), G::Circ(c, r)) | (G::Circ(c, r), G::Pour(s)) => {
            let t2 = sq(r + T);
            in_pour(*c, s) || ring_pt(&s.outer, *c, t2) || s.holes.iter().any(|h| ring_pt(h, *c, t2))
        }
        (G::Pour(s1), G::Pour(s2)) => {
            s1.outer.iter().any(|&p| in_pour(p, s2)) || s2.outer.iter().any(|&p| in_pour(p, s1))
        }
    }
}

/// Pads of components that terminate a real power path (connectors, inductors, fuses, relays,
/// FET drain/source, series diodes, IC power tabs >= 2 mm^2). Caps, resistors, LEDs, TVS/zener
/// clamps (named, or shunting to GND), FET/BJT control pins and small IC pins are NOT
/// terminals: copper feeding only them carries a fraction of the net current.
#[inline(never)]
fn is_heavy(t: &[P<'_>], e: &P<'_>) -> bool {
    let (c, pad) = (e.c, e.p);
    match c.refdes.as_bytes().first() {
        Some(b'J' | b'L' | b'F' | b'K') => true,
        // gate / base: pad 1 of a <= 4-pad SOT-23/DPAK/TO-220/SOT-223 package (gate nets of
        // larger packages carry no class current and are skipped before this matters)
        Some(b'Q') => !(pad.id == "1" && c.pads.len() <= 4),
        Some(b'D') => {
            !has_any(&c.footprint_name, "LED", false)
                && !has_any(&c.value, "LED|TVS|ESD|SMBJ|SMAJ|ZENER|BZT", false)
                && sib(t, e, true, &[]).is_none()
        }
        Some(b'U') => (pad.size.0 as i128) * (pad.size.1 as i128) >= 2 * sq(MM),
        _ => false,
    }
}

/// Parts that hang off a power path without sinking its current: caps, resistors, testpoints,
/// and non-LED, non-series diodes (TVS / zener / ESD clamps).
fn is_shunt(c: &Component) -> bool {
    if has_any(&c.refdes, "TP", true) || has_any(&c.footprint_name, "TESTPOINT|TP_", true) {
        return true;
    }
    match c.refdes.as_bytes().first() {
        Some(b'C' | b'R') => true,
        Some(b'D') => !has_any(&c.footprint_name, "LED", false),
        _ => false,
    }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn emit_power(
    rep: &mut VerifyReport,
    is_err: bool,
    kind: ViolationKind,
    pos: Pt,
    msg: std::fmt::Arguments<'_>,
    hint: &str,
    refdes: Option<&str>,
    net: &str,
) {
    let (out, sev) = if is_err {
        (&mut rep.drc_errors, Severity::Error)
    } else {
        (&mut rep.lint_warnings, Severity::Warning)
    };
    push_viol_target(out, sev, kind, None, Some(pos), msg, Some(hint), refdes, None, Some(net));
}

#[inline(never)]
fn uf_find(p: &mut [usize], mut x: usize) -> usize {
    while p[x] != x {
        p[x] = p[p[x]];
        x = p[x];
    }
    x
}

/// True if terminal X is still copper-connected to terminal Y with `dead` nodes removed.
#[inline(never)]
fn xy_connected(nodes: &[Node<'_>], edges: &[(usize, usize)], dead: &[bool]) -> bool {
    let mut p: Vec<usize> = (0..nodes.len()).collect();
    for &(a, b) in edges {
        if !dead[a] && !dead[b] {
            let ra = uf_find(&mut p, a);
            let rb = uf_find(&mut p, b);
            p[ra.max(rb)] = ra.min(rb);
        }
    }
    let mut rx: Vec<usize> = Vec::new();
    for (i, n) in nodes.iter().enumerate() {
        if n.hc == 1 {
            rx.push(uf_find(&mut p, i));
        }
    }
    (0..nodes.len()).any(|i| nodes[i].hc == 2 && rx.contains(&uf_find(&mut p, i)))
}

#[inline(never)]
fn check_current_paths(state: &BoardState, t: &[P<'_>], rep: &mut VerifyReport) {
    let lc = state.layer_count();
    let oz = state.outline.as_ref().map_or(1, |o| o.copper_oz);
    let vias = state.all_vias();
    for (net_name, net) in state.nets.iter() {
        let cur_ma = net.class.current_ma.unwrap_or(0);
        if cur_ma <= 0 || is_gnd(net_name) {
            continue;
        }
        // Exactly two heavy terminal components (including J <-> J power pass-through!) and
        // every other part a shunt (C/R/clamp/TP*/high-Z sense Input) => a genuine series path
        // carrying the full net current X <-> Y.
        let mut xy: Vec<&Component> = Vec::new();
        for e in t {
            if e.net == net_name && is_heavy(t, e) && !xy.iter().any(|c| ptr::eq(*c, e.c)) {
                xy.push(e.c);
            }
        }
        if xy.len() != 2
            || t.iter().any(|e| {
                e.net == net_name
                    && !xy.iter().any(|c| ptr::eq(*c, e.c))
                    && !is_shunt(e.c)
                    && e.p.pin_type != PinType::In
            })
        {
            continue;
        }
        let mut nodes: Vec<Node<'_>> = Vec::new();
        for e in t {
            if e.net == net_name {
                let h = is_heavy(t, e) as u8;
                let hc = if ptr::eq(e.c, xy[0]) { h } else { 2 * h };
                nodes.push(Node {
                    mask: e.m,
                    g: G::Pad(e.r),
                    hc,
                    w: 0,
                });
            }
        }
        let n_trk0 = nodes.len();
        for s in state.tracks.iter() {
            if s.net == *net_name {
                nodes.push(Node {
                    mask: bit(s.layer),
                    g: G::Seg(s.a, s.b, s.width_nm / 2),
                    hc: 0,
                    w: s.width_nm,
                });
            }
        }
        let n_via0 = nodes.len();
        for v in vias.iter() {
            if v.net == *net_name {
                nodes.push(Node {
                    mask: v.layer_mask(lc),
                    g: G::Circ(v.pos, v.outer_dia_nm / 2),
                    hc: 0,
                    w: v.drill_nm,
                });
            }
        }
        let n_via_end = nodes.len();
        // Model same-net pours & thermal spokes directly in the connectivity graph:
        // a pour that genuinely bridges X <-> Y in parallel protects the path, while a
        // disconnected island or unused-layer pour NEVER suppresses bottleneck checks!
        for pour in state.pours.iter() {
            if pour.net == *net_name {
                let pm = bit(pour.layer);
                for sh in &pour.shapes {
                    nodes.push(Node {
                        mask: pm,
                        g: G::Pour(sh),
                        hc: 0,
                        w: i64::MAX,
                    });
                }
                for sp in &pour.spokes {
                    nodes.push(Node {
                        mask: bit(sp.layer),
                        g: G::Seg(sp.a, sp.b, sp.width_nm / 2),
                        hc: 0,
                        w: i64::MAX,
                    });
                }
            }
        }
        let mut edges: Vec<(usize, usize)> = Vec::new();
        for i in 0..nodes.len() {
            for j in (i + 1)..nodes.len() {
                if nodes[i].mask & nodes[j].mask != 0 && touch(&nodes[i].g, &nodes[j].g) {
                    edges.push((i, j));
                }
            }
        }
        let mut dead = vec![false; nodes.len()];
        if !xy_connected(&nodes, &edges, &dead) {
            continue;
        }

        // (1a) LintViaAmpacity: vias within 1.5 mm of a via whose removal splits X from Y.
        for i in n_via0..n_via_end {
            let G::Circ(pi, _) = nodes[i].g else { continue };
            let mut cap_ma = 0_i64;
            let mut n = 0;
            for j in n_via0..n_via_end {
                if let G::Circ(pj, _) = nodes[j].g {
                    dead[j] = dist_sq128(pi, pj) <= sq(3 * MM / 2);
                    if dead[j] {
                        cap_ma += via_rating_ma(nodes[j].w);
                        n += 1;
                    }
                }
            }
            if cap_ma < cur_ma && !xy_connected(&nodes, &edges, &dead) {
                let is_err = n == 1 && cap_ma * 2 < cur_ma;
                emit_power(
                    rep,
                    is_err,
                    ViolationKind::LintViaAmpacity,
                    pi,
                    format_args!(
                        "net '{}' ({}mA) changes layer through {} via(s) rated ~{}mA",
                        net_name, cur_ma, n, cap_ma
                    ),
                    "add parallel vias (0.7A per 0.3mm drill)",
                    Some(&xy[0].refdes),
                    net_name,
                );
                break;
            }
        }
        dead.fill(false);

        // (1b) LintPowerNeckdown: under-width X-Y bridge tracks away from pad escapes, total > 1 mm.
        let ipc = ipc2152_width_nm(cur_ma as f64 / 1000.0, oz, 10.0).unwrap_or(0);
        let req = net.class.width_nm.map_or(ipc, |w| w.min(ipc));
        let mut len = 0_i64;
        let mut minw = i64::MAX;
        let mut at = Pt::new(0, 0);
        for i in n_trk0..n_via0 {
            let G::Seg(a, b, _) = nodes[i].g else {
                continue;
            };
            let m = Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2);
            // Exempt ONLY short pad-escape stubs where BOTH endpoints sit within 1.5 mm of a pad.
            if nodes[i].w >= req
                || nodes[..n_trk0].iter().any(|n| {
                    matches!(
                        n.g,
                        G::Pad(r)
                            if point_to_oriented_roundrect_dist(a, &r) <= 3 * MM / 2
                                && point_to_oriented_roundrect_dist(b, &r) <= 3 * MM / 2
                    )
                })
            {
                continue;
            }
            dead[i] = true;
            if !xy_connected(&nodes, &edges, &dead) {
                len += isqrt128(dist_sq128(a, b));
                minw = minw.min(nodes[i].w);
                at = m;
            }
            dead[i] = false;
        }
        if len > MM {
            let is_err = cur_ma >= 1_500 && minw * 5 < req * 2;
            emit_power(
                rep,
                is_err,
                ViolationKind::LintPowerNeckdown,
                at,
                format_args!(
                    "net '{}' ({}mA) necks to {}mm for {}mm in series (IPC-2152: {}mm)",
                    net_name,
                    cur_ma,
                    NmMm(minw, 2),
                    NmMm(len, 1),
                    NmMm(req, 2)
                ),
                "widen to the net-class width or pour it",
                Some(&xy[0].refdes),
                net_name,
            );
        }
    }
}

// ---------------------------------------------------------------------------
// (#3) LintHotLoopArea: buck input-cap / catch-diode / gate-drive loops
// ---------------------------------------------------------------------------

#[inline(never)]
fn check_hot_loops(state: &BoardState, t: &[P<'_>], rep: &mut VerifyReport) {
    let mut done: Vec<&str> = Vec::new();
    for e in t {
        let ic = e.c;
        if !is_ic(ic) || !is_sw_net(e.net) || done.contains(&ic.refdes.as_str()) {
            continue;
        }
        done.push(&ic.refdes);
        let sw = e.net;
        let p_sw = e.r.center;
        let mut vout = "";
        let mut has_l = false;
        let mut diode: Option<(Pt, Pt)> = None;
        let mut fets: Vec<&P<'_>> = Vec::new();
        let mut gnd_pins: Vec<Pt> = Vec::new();
        for x in t {
            if ptr::eq(x.c, ic) && is_gnd(x.net) {
                gnd_pins.push(x.r.center);
            }
            if x.net != sw {
                continue;
            }
            match x.c.refdes.as_bytes().first() {
                Some(b'L') => {
                    has_l = true;
                    if let Some(o) = sib(t, x, false, &[sw]) {
                        vout = o.net;
                    }
                }
                Some(b'D') => {
                    if let Some(a) = sib(t, x, true, &[]) {
                        diode = Some((x.r.center, a.r.center));
                    }
                }
                Some(b'Q') => fets.push(x),
                _ => {}
            }
        }
        if !has_l || (diode.is_none() && fets.is_empty()) || gnd_pins.is_empty() {
            continue;
        }
        // VIN pins = IC power-rail pins other than SW / VOUT; CIN = caps VIN <-> GND.
        let mut best_a = i64::MAX;
        let mut best_b = i64::MAX;
        let mut vin = "";
        for x in t {
            if !ptr::eq(x.c, ic)
                || x.net == sw
                || x.net == vout
                || is_gnd(x.net)
                || !state.nets.get(x.net).is_some_and(is_power_rail_net)
            {
                continue;
            }
            for y in t {
                if y.net != x.net || !is_cap(y.c) {
                    continue;
                }
                let Some(g) = sib(t, y, true, &[]) else {
                    continue;
                };
                vin = x.net;
                let (pv, pcv, pcg) = (x.r.center, y.r.center, g.r.center);
                for &gp in &gnd_pins {
                    best_a = best_a.min(loop_mm2(pv, pcv, pcg, gp));
                }
                if let Some((dk, da)) = diode {
                    best_b = best_b.min(loop_mm2(pv, p_sw, dk, da) + loop_mm2(pv, da, pcg, pcv));
                }
            }
        }
        // (c) gate-drive loop: IC drive pin -> FET gate -> FET source (GND or SW) -> IC return pin.
        for f in fets {
            let (fs, ir) = match sib(t, f, true, &[]) {
                Some(g) => (g.r.center, gnd_pins[0]),
                None => (f.r.center, p_sw),
            };
            let Some(fg) = sib(t, f, false, &[sw, vin, vout]) else {
                continue;
            };
            if let Some(ig) = t.iter().find(|x| ptr::eq(x.c, ic) && x.net == fg.net) {
                let a = loop_mm2(ig.r.center, fg.r.center, fs, ir);
                hot(rep, ic, sw, "gate-drive", a, 60, fg.r.center);
            }
        }
        // The SW-node span lint already reports the U<->D catch-diode pair: never double-report it.
        if rep
            .lint_warnings
            .iter()
            .any(|w| w.kind == ViolationKind::LintPlacementSpan && w.net.as_deref() == Some(sw))
        {
            best_b = i64::MAX;
        }
        hot(rep, ic, sw, "input-cap VIN-CIN-GND", best_a, 60, p_sw);
        hot(rep, ic, sw, "catch-diode SW-D-CIN", best_b, 150, p_sw);
    }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn hot(rep: &mut VerifyReport, ic: &Component, sw: &str, what: &str, area: i64, lim: i64, pos: Pt) {
    if area != i64::MAX && area > lim {
        warn(
            rep,
            ViolationKind::LintHotLoopArea,
            Some(ic.side),
            pos,
            format_args!(
                "{} {} hot-loop area ~{}mm^2 (> {}mm^2)",
                ic.refdes, what, area, lim
            ),
            "cluster CIN, diode/FET and IC pins tightly",
            Some(&ic.refdes),
            sw,
        );
    }
}

// ---------------------------------------------------------------------------
// (#4) Per-pin decoupling (ViolationKind::LintDecouplingLoop)
// ---------------------------------------------------------------------------

#[inline(never)]
fn check_pin_decoupling(state: &BoardState, t: &[P<'_>], rep: &mut VerifyReport) {
    let lc = state.layer_count();
    let vias = state.all_vias();
    let lim = 5 * MM / 2;
    for ic in state.components.values() {
        // Loads only: skip regulators (>= 2 power rails) and ESD/TVS protection arrays.
        if !is_ic(ic)
            || has_any(&ic.value, "ESD|TVS|USBLC|PRTR|TPD", false)
            || ic.refdes.contains("ESD")
        {
            continue;
        }
        let mut rails: Vec<&str> = Vec::new();
        for x in t {
            if ptr::eq(x.c, ic)
                && !rails.contains(&x.net)
                && state.nets.get(x.net).is_some_and(is_power_rail_net)
            {
                rails.push(x.net);
            }
        }
        if rails.len() != 1
            || rep.lint_warnings.iter().any(|w| {
                w.refdes.as_deref() == Some(ic.refdes.as_str())
                    && (w.kind == ViolationKind::CircuitIcDecouplingPresence
                        || (w.kind == ViolationKind::LintDecouplingLoop
                            && w.net.as_deref() == Some(rails[0])))
            })
        {
            continue;
        }
        let net = rails[0];
        // Per rail pin: (pin, nearest cap distance, cap, tied cap within 5 mm). A pin without
        // its own is excused by a served same-rail pin within 6 mm (CH340C VCC + V3 across
        // the SOIC-16 body, ~5.05 mm, share one cap).
        let mut pins: Vec<(&P<'_>, i64, &P<'_>, bool)> = Vec::new();
        for x in t {
            if !ptr::eq(x.c, ic) || x.net != net || x.p.pin_type == PinType::PwrOut {
                continue;
            }
            let mut b: Option<(i64, &P<'_>)> = None;
            let mut served = false;
            for y in t {
                if y.net != net || !is_cap(y.c) {
                    continue;
                }
                let Some(g) = sib(t, y, true, &[]) else {
                    continue;
                };
                let d = oriented_roundrect_dist(&x.r, &y.r);
                if b.is_none_or(|b| d < b.0) {
                    b = Some((d, y));
                }
                // GND pad tie: THT, same-net pour on its layer, IC GND pin or GND via within 2.5 mm.
                served |= d <= 5 * MM
                    && (g.p.is_tht()
                        || pour_covers(state, g.net, g.m, g.r.center)
                        || t.iter().any(|z| {
                            ptr::eq(z.c, ic)
                                && z.net == g.net
                                && oriented_roundrect_dist(&z.r, &g.r) <= lim
                        })
                        || vias.iter().any(|v| {
                            v.net == g.net
                                && v.spans_layer(g.c.side, lc)
                                && point_to_oriented_roundrect_dist(v.pos, &g.r) <= lim
                        }));
            }
            if let Some((d, y)) = b {
                pins.push((x, d, y, served));
            }
        }
        if let Some(&(x, d, y, _)) = pins.iter().find(|a| {
            !a.3 && !pins
                .iter()
                .any(|b| b.3 && oriented_roundrect_dist(&a.0.r, &b.0.r) <= 6 * MM)
        }) {
            warn(
                rep,
                ViolationKind::LintDecouplingLoop,
                Some(ic.side),
                x.r.center,
                format_args!(
                    "IC {} pin {} ('{}'): nearest cap {} is {}mm away{}",
                    ic.refdes,
                    x.p.id,
                    net,
                    y.c.refdes,
                    NmMm(d, 2),
                    if d > 5 * MM {
                        " (> 5.0mm)"
                    } else {
                        ", GND pad lacks a via/pour tie within 2.5mm"
                    }
                ),
                "100nF within 5mm, GND via within 2.5mm",
                Some(&ic.refdes),
                net,
            );
        }
    }
}

// ---------------------------------------------------------------------------
// (#5) LintNoiseCoupling: sensitive vs noisy parallel runs at < 3W edge spacing
// ---------------------------------------------------------------------------

/// PWM* / GATE* nets, or SW/LX/PH-named or >= 1.5 A nets that actually touch a switching
/// element (inductor, FET, or an IC pin named SW/PH/LX): a button net 'SW1' is not noisy.
#[inline(never)]
fn is_noisy(state: &BoardState, t: &[P<'_>], name: &str) -> bool {
    !is_gnd(name)
        && (has_any(name, "PWM|GATE", true)
            || ((is_sw_net(name) || class_ma(state, name) >= 1_500)
                && t.iter().any(|e| {
                    e.net == name
                        && (matches!(e.c.refdes.as_bytes().first(), Some(b'L' | b'Q'))
                            || (is_ic(e.c) && alias_is(e.c, e.p, &["SW", "PH", "LX"])))
                })))
}

#[inline(never)]
fn check_noise_coupling(state: &BoardState, t: &[P<'_>], rep: &mut VerifyReport) {
    const STEP: i64 = 100_000;
    let tracks = state.tracks.as_ref();
    // (victim net, aggressor net, layer, exposed parallel length, anchor)
    let mut acc: Vec<(&str, &str, Layer, i64, Pt)> = Vec::new();
    for v in tracks {
        let lv = isqrt128(dist_sq128(v.a, v.b));
        // analog victims only: digital bus lines (SPI/I2C/clocks other than XTAL) are not
        if lv < STEP
            || !has_any(&v.net, "FB|VREF|ADC|XTAL|ISENSE", true)
            || (has_any(&v.net, "SCK|CLK|_CS|MOSI|MISO|SDA|SCL", false) && !v.net.contains("XTAL"))
            || is_noisy(state, t, &v.net)
        {
            continue;
        }
        let (dx, dy) = (v.b.x - v.a.x, v.b.y - v.a.y);
        for g in tracks {
            let reach = sq(3 * v.width_nm + v.width_nm / 2 + g.width_nm / 2);
            // same layer, foreign noisy net, within reach, parallel within ~17 deg (|sin| < 0.3)
            if g.layer != v.layer
                || g.net == v.net
                || segment_to_segment_dist_sq(v.a, v.b, g.a, g.b) >= reach
                || cross128(dx, dy, g.b.x - g.a.x, g.b.y - g.a.y).abs() * 10
                    > 3 * (lv as i128) * (isqrt128(dist_sq128(g.a, g.b)) as i128)
                || !is_noisy(state, t, &g.net)
            {
                continue;
            }
            // sample the victim centerline every 0.1 mm; count samples within 3W edge gap of `g`
            let mut len = 0;
            let mut k = STEP / 2;
            while k < lv {
                let m = Pt::new(
                    v.a.x + (dx as i128 * k as i128 / lv as i128) as i64,
                    v.a.y + (dy as i128 * k as i128 / lv as i128) as i64,
                );
                if point_to_segment_dist_sq(m, g.a, g.b) < reach {
                    len += STEP;
                }
                k += STEP;
            }
            match acc.iter_mut().find(|e| e.0 == v.net && e.1 == g.net) {
                Some(e) => e.3 += len,
                None => acc.push((&v.net, &g.net, v.layer, len, v.a)),
            }
        }
    }
    for (vn, gn, l, len, pos) in acc {
        if len > 3 * MM {
            warn(
                rep,
                ViolationKind::LintNoiseCoupling,
                Some(l),
                pos,
                format_args!(
                    "sensitive net '{}' runs {}mm parallel to noisy net '{}' within 3W edge spacing",
                    vn,
                    NmMm(len, 1),
                    gn
                ),
                "space >= 3W or run GND between them",
                None,
                vn,
            );
        }
    }
}

// ---------------------------------------------------------------------------
// (#6) LintThermalAdequacy: grounded EPAD without vias; DPAK/SOT-223 tab on thin traces
// ---------------------------------------------------------------------------

#[inline(never)]
fn check_thermal(state: &BoardState, t: &[P<'_>], rep: &mut VerifyReport) {
    let area = |p: &Pad| (p.size.0 as i128) * (p.size.1 as i128);
    for comp in state.components.values() {
        let mut big: Option<&P<'_>> = None;
        for x in t {
            if ptr::eq(x.c, comp) && !x.p.is_tht() && big.is_none_or(|b| area(x.p) > area(b.p)) {
                big = Some(x);
            }
        }
        let Some(e) = big.filter(|_| comp.mount_type == MountType::Smd) else {
            continue;
        };
        let (pad, net, rect) = (e.p, e.net, &e.r);
        let kind = if comp.pads.len() >= 5
            && pad.pos.x.abs() <= MM / 2
            && pad.pos.y.abs() <= MM / 2
            && area(pad) >= sq(MM)
            && is_gnd(net)
        {
            // (i) grounded center EPAD: no thermal vias and no same-net pour on another layer
            if !comp.thermal_vias.is_empty()
                || state
                    .vias
                    .iter()
                    .any(|v| v.net == net && point_to_oriented_roundrect_dist(v.pos, rect) == 0)
                || pour_covers(state, net, !e.m, rect.center)
            {
                continue;
            }
            "exposed"
        } else {
            // (ii) DPAK / SOT-223 regulator tab carrying >= 300 mA fed only by < 0.5 mm traces
            if !comp.refdes.starts_with('U')
                || !has_any(
                    &comp.footprint_name,
                    "DPAK|TO-252|SOT-223|SOT223|TO-263",
                    false,
                )
                || comp
                    .pads
                    .iter()
                    .any(|p| !ptr::eq(p, pad) && area(p) * 2 > area(pad))
                || class_ma(state, net) < 300
                || pour_covers(state, net, 0xff, rect.center)
            {
                continue;
            }
            // VIN (the other non-GND pin) and VOUT net-class voltages known: require an LDO
            // drop dissipation (Vin - Vout) * I >= 0.5 W; unknown voltages keep the old rule.
            let volt = |n: &str| state.nets.get(n).and_then(|n| n.class.voltage_mv);
            if let (Some(vi), Some(vo)) = (
                sib(t, e, false, &[net]).and_then(|x| volt(x.net)),
                volt(net),
            ) {
                if (vi - vo) * class_ma(state, net) < 500_000 {
                    continue;
                }
            }
            let mut maxw = -1_i64;
            for s in state.tracks.iter() {
                if s.net == net
                    && e.m & bit(s.layer) != 0
                    && segment_to_oriented_roundrect_dist(s.a, s.b, rect) <= s.width_nm / 2
                {
                    maxw = maxw.max(s.width_nm);
                }
            }
            if !(0..MM / 2).contains(&maxw) {
                continue;
            }
            "tab"
        };
        warn(
            rep,
            ViolationKind::LintThermalAdequacy,
            Some(comp.side),
            rect.center,
            format_args!(
                "{} {} pad ('{}') has no thermal vias/pour heat-sinking",
                comp.refdes, kind, net
            ),
            "add thermal vias into a same-net pour",
            Some(&comp.refdes),
            net,
        );
    }
}

// ---------------------------------------------------------------------------
// (#7) LintReturnVia: fast-signal vias changing reference plane without a GND via
// ---------------------------------------------------------------------------

#[inline(never)]
fn check_return_vias(state: &BoardState, t: &[P<'_>], rep: &mut VerifyReport) {
    let lc = state.layer_count();
    let vias = state.all_vias();
    for v in state.vias.iter() {
        if !(state
            .diff_pairs
            .iter()
            .any(|d| d.net_p == v.net || d.net_n == v.net)
            || has_any(&v.net, "CLK|XTAL|USB_D", true))
        {
            continue;
        }
        // bit (1 << phys_pos) per layer whose pour (`pl`) / GND pour (`gp`) actually lies under
        // the via: a small pour elsewhere on the layer is no reference plane here.
        let mut pl = 0u16;
        let mut gp = 0u16;
        for c in state.pours.iter() {
            if c.shapes.iter().any(|s| point_in_polygon(v.pos, &s.outer)) {
                let b = 1u16 << c.layer.phys_pos(lc);
                pl |= b;
                if is_gnd(&c.net) {
                    gp |= b;
                }
            }
        }
        if gp == 0 {
            continue;
        }
        // Reference of a signal layer: its adjacent plane layers, else itself if a GND pour layer.
        let refm = |l: Layer| -> u16 {
            let b = 1u16 << l.phys_pos(lc);
            match pl & ((b << 1) | (b >> 1)) {
                0 => gp & b,
                m => m,
            }
        };
        let mut r0 = None;
        let mut changes = false;
        for s in state.tracks.iter() {
            if s.net == v.net
                && point_to_segment_dist_sq(v.pos, s.a, s.b)
                    <= sq(v.outer_dia_nm / 2 + s.width_nm / 2 + 2_000)
            {
                let r = refm(s.layer);
                changes |= r0.is_some_and(|q| q != r);
                r0 = Some(r);
            }
        }
        let near = |p: Pt| dist_sq128(p, v.pos) <= sq(2 * MM);
        if !changes
            || vias.iter().any(|g| is_gnd(&g.net) && near(g.pos))
            || t.iter()
                .any(|x| x.p.is_tht() && is_gnd(x.net) && near(x.r.center))
        {
            continue;
        }
        warn(
            rep,
            ViolationKind::LintReturnVia,
            None,
            v.pos,
            format_args!(
                "'{}' via changes reference plane with no GND return via within 2.0mm",
                v.net
            ),
            "add a GND via within 2mm",
            None,
            &v.net,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};
    use std::sync::Arc;
    use tracera_core::{
        polygon_area_2x, BoardOutline, CopperOrigin, CopperPour, DesignRules, DiffPair, HoleType,
        LocalThermalVia, Net, NetClass, PadRef, PadShape, PourShape, RectNm, TrackSegment, Via,
    };

    const M: i64 = 1_000_000;

    fn p(x: f64, y: f64) -> Pt {
        Pt::new((x * 1e6) as i64, (y * 1e6) as i64)
    }

    fn pad(id: &str, x: f64, y: f64, w: f64, h: f64) -> Pad {
        Pad {
            id: id.into(),
            pos: p(x, y),
            size: ((w * 1e6) as i64, (h * 1e6) as i64),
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

    /// Two-pad 1x1 mm part (pads at +-1 mm) or explicit pads.
    fn comp(refdes: &str, fp: &str, x: f64, y: f64, pads: Vec<Pad>) -> Component {
        Component {
            refdes: refdes.into(),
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
            pos: p(x, y),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::new(-M, -M, M, M),
            body: RectNm::new(-M / 2, -M / 2, M / 2, M / 2),
            pads,
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        }
    }

    fn two(refdes: &str, fp: &str, x: f64, y: f64) -> Component {
        comp(
            refdes,
            fp,
            x,
            y,
            vec![pad("1", -1.0, 0.0, 1.0, 1.0), pad("2", 1.0, 0.0, 1.0, 1.0)],
        )
    }

    /// 4-pin IC: pads "1".."4" at x = -3,-1,1,3 mm (y = 0), 0.6 x 1.0 mm.
    fn ic4(refdes: &str, x: f64, y: f64) -> Component {
        let pads = (1..=4)
            .map(|i| pad(&i.to_string(), -5.0 + 2.0 * i as f64, 0.0, 0.6, 1.0))
            .collect();
        comp(refdes, "SOIC-8", x, y, pads)
    }

    fn board(comps: Vec<Component>) -> BoardState {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(80 * M, 60 * M, 1_600_000, 1)));
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        for c in comps {
            Arc::make_mut(&mut st.components).insert(c.refdes.clone(), c);
        }
        st
    }

    fn net(st: &mut BoardState, name: &str, pads: &[(&str, &str)], current_ma: Option<i64>) {
        let n = Net {
            name: name.into(),
            pads: pads.iter().map(|(r, q)| PadRef::new(*r, *q)).collect(),
            class: NetClass {
                current_ma,
                ..Default::default()
            },
            power_source: false,
        };
        Arc::make_mut(&mut st.nets).insert(name.into(), n);
    }

    fn trk(st: &mut BoardState, net: &str, l: Layer, a: Pt, b: Pt, w: f64) {
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: l,
            a,
            b,
            width_nm: (w * 1e6) as i64,
            net: net.into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
    }

    fn via(st: &mut BoardState, net: &str, at: Pt, drill: f64) {
        let mut v = Via::through(
            at,
            (drill * 1e6) as i64,
            (drill * 1e6) as i64 + 300_000,
            net.into(),
            CopperOrigin::Auto,
        );
        v.tented_top = false;
        Arc::make_mut(&mut st.vias).push(v);
    }

    fn pour(st: &mut BoardState, net: &str, l: Layer) {
        let outer = vec![p(0.0, 0.0), p(80.0, 0.0), p(80.0, 60.0), p(0.0, 60.0)];
        Arc::make_mut(&mut st.pours).push(CopperPour {
            net: net.into(),
            layer: l,
            clearance_nm: 250_000,
            shapes: vec![PourShape {
                outer,
                holes: vec![],
            }],
            spokes: vec![],
        });
    }

    fn lint(st: &BoardState, kind: ViolationKind) -> Vec<String> {
        let mut rep = VerifyReport::default();
        run_ee_opt_lints(st, &mut rep);
        assert!(rep.erc_errors.is_empty());
        assert!(rep
            .lint_warnings
            .iter()
            .all(|w| w.severity == Severity::Warning));
        assert!(rep
            .drc_errors
            .iter()
            .all(|e| e.severity == Severity::Error));
        rep.drc_errors
            .into_iter()
            .chain(rep.lint_warnings)
            .filter(|w| w.kind == kind)
            .map(|w| w.message)
            .collect()
    }

    fn drc_errs(st: &BoardState, kind: ViolationKind) -> Vec<String> {
        let mut rep = VerifyReport::default();
        run_ee_opt_lints(st, &mut rep);
        rep.drc_errors
            .into_iter()
            .filter(|e| e.kind == kind)
            .map(|e| e.message)
            .collect()
    }

    /// J1.1 --top--> via --bottom--> Q1.1 on a 2 A net.
    fn series_board(drill: f64, current: i64, w: f64) -> BoardState {
        let mut st = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
        ]);
        net(&mut st, "VPWR", &[("J1", "1"), ("L1", "1")], Some(current));
        trk(&mut st, "VPWR", Layer::Top, p(9.0, 10.0), p(20.0, 10.0), w);
        via(&mut st, "VPWR", p(20.0, 10.0), drill);
        trk(
            &mut st,
            "VPWR",
            Layer::Bottom,
            p(20.0, 10.0),
            p(29.0, 10.0),
            w,
        );
        // L1.1 sits on the top layer: tie the bottom run back up with a big drill near the pad
        via(&mut st, "VPWR", p(29.0, 10.0), 1.0);
        st
    }

    #[test]
    fn via_ampacity_series_transition() {
        let hits = lint(
            &series_board(0.3, 2_000, 1.0),
            ViolationKind::LintViaAmpacity,
        );
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert!(
            hits[0].contains("'VPWR' (2000mA)") && hits[0].contains("~700mA"),
            "{hits:?}"
        );
        // enough capacity (0.5 A on a 0.3 mm via) -> clean
        assert!(lint(&series_board(0.3, 500, 1.0), ViolationKind::LintViaAmpacity).is_empty());
        // a via that only feeds a decoupling cap (not a heavy terminal) -> clean
        let mut st = series_board(0.3, 2_000, 1.0);
        Arc::make_mut(&mut st.tracks).retain(|t| t.layer == Layer::Top);
        Arc::make_mut(&mut st.vias).truncate(1);
        trk(
            &mut st,
            "VPWR",
            Layer::Top,
            p(20.0, 10.0),
            p(29.0, 10.0),
            1.0,
        );
        assert!(lint(&st, ViolationKind::LintViaAmpacity).is_empty());
    }

    /// Adds part `c` with pad `pad` on net `n` (pad 2 of a two-pad part on `other`).
    fn add(st: &mut BoardState, c: Component, pads: &[(&str, &str)]) {
        let r = c.refdes.clone();
        Arc::make_mut(&mut st.components).insert(r.clone(), c);
        for (q, n) in pads {
            let nets = Arc::make_mut(&mut st.nets);
            if !nets.contains_key(*n) {
                nets.insert(
                    n.to_string(),
                    Net {
                        name: n.to_string(),
                        pads: vec![],
                        class: NetClass::default(),
                        power_source: false,
                    },
                );
            }
            nets.get_mut(*n).unwrap().pads.push(PadRef::new(&r, *q));
        }
    }

    #[test]
    fn series_path_requires_genuine_two_terminal_path() {
        let fires = |st: &BoardState| {
            let a = lint(st, ViolationKind::LintViaAmpacity).len();
            let b = lint(st, ViolationKind::LintPowerNeckdown).len();
            (a, b)
        };
        let thin = || series_board(0.3, 2_000, 0.3);
        assert_eq!(fires(&thin()), (1, 1));
        // shunt caps / resistors / an unnamed SMB clamp diode to GND keep it a series path
        let mut st = thin();
        add(
            &mut st,
            two("C5", "CAP_0805", 40.0, 40.0),
            &[("1", "VPWR"), ("2", "GND")],
        );
        add(&mut st, two("R5", "RES_0603", 40.0, 45.0), &[("1", "VPWR")]);
        add(
            &mut st,
            two("D5", "SMB", 40.0, 50.0),
            &[("1", "VPWR"), ("2", "GND")],
        );
        assert_eq!(fires(&st), (1, 1));
        // a_branch: an IC load (or LED) also on the net takes part of the current -> silent
        let mut st = thin();
        add(&mut st, ic4("U2", 50.0, 30.0), &[("1", "VPWR")]);
        assert_eq!(fires(&st), (0, 0));
        let mut st = thin();
        add(&mut st, two("D6", "LED_0603", 40.0, 50.0), &[("1", "VPWR")]);
        assert_eq!(fires(&st), (0, 0));
        // J <-> J power pass-through IS checked (must NOT be skipped!)
        let mut st = thin();
        let l = Arc::make_mut(&mut st.components).remove("L1").unwrap();
        add(
            &mut st,
            Component {
                refdes: "J2".into(),
                ..l
            },
            &[],
        );
        Arc::make_mut(&mut st.nets).get_mut("VPWR").unwrap().pads[1] = PadRef::new("J2", "1");
        assert_eq!(fires(&st), (1, 1));
        // TP* testpoint on power net must NOT abort via ampacity / neckdown checks!
        let mut st_tp = thin();
        add(
            &mut st_tp,
            comp("TP1", "TP_1MM", 40.0, 40.0, vec![pad("1", 0.0, 0.0, 1.0, 1.0)]),
            &[("1", "VPWR")],
        );
        assert_eq!(fires(&st_tp), (1, 1));
        // FET gate (pad 1 of a 3-pad SOT-23) is no terminal; the drain is
        let fet = |id: &str, n: usize| {
            let mut st = thin();
            Arc::make_mut(&mut st.components).remove("L1");
            let mut q = comp(
                "Q1",
                "SOT-23",
                30.0,
                10.0,
                vec![pad(id, -1.0, 0.0, 1.0, 1.0), pad("2", 1.0, 0.0, 1.0, 1.0)],
            );
            q.pads.truncate(n);
            q.pads.push(pad("9", 0.0, 2.0, 1.0, 1.0));
            add(&mut st, q, &[]);
            Arc::make_mut(&mut st.nets).get_mut("VPWR").unwrap().pads[1] = PadRef::new("Q1", id);
            fires(&st)
        };
        assert_eq!(fet("1", 2), (0, 0));
        assert_eq!(fet("3", 2), (1, 1));
        // empty-value diode: shunting to GND = clamp (silent), in series = terminal (fires)
        let diode = |other: &str| {
            let mut st = thin();
            Arc::make_mut(&mut st.components).remove("L1");
            add(&mut st, two("D1", "SMB", 30.0, 10.0), &[("2", other)]);
            Arc::make_mut(&mut st.nets).get_mut("VPWR").unwrap().pads[1] = PadRef::new("D1", "1");
            fires(&st)
        };
        assert_eq!(diode("GND"), (0, 0));
        assert_eq!(diode("VOUT"), (1, 1));
    }

    #[test]
    fn power_neckdown_series_run() {
        let mut st = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
        ]);
        net(&mut st, "VPWR", &[("J1", "2"), ("L1", "1")], Some(2_000));
        trk(
            &mut st,
            "VPWR",
            Layer::Top,
            p(11.0, 10.0),
            p(15.0, 10.0),
            1.0,
        );
        trk(
            &mut st,
            "VPWR",
            Layer::Top,
            p(15.0, 10.0),
            p(25.0, 10.0),
            0.2,
        );
        trk(
            &mut st,
            "VPWR",
            Layer::Top,
            p(25.0, 10.0),
            p(29.0, 10.0),
            1.0,
        );
        let hits = lint(&st, ViolationKind::LintPowerNeckdown);
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert!(hits[0].contains("necks to 0.20mm for 10.0mm"), "{hits:?}");
        // short pad-escape neck (< 1.5 mm from the pad) is fine
        let mut esc = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
        ]);
        net(&mut esc, "VPWR", &[("J1", "2"), ("L1", "1")], Some(2_000));
        trk(
            &mut esc,
            "VPWR",
            Layer::Top,
            p(11.0, 10.0),
            p(12.0, 10.0),
            0.2,
        );
        trk(
            &mut esc,
            "VPWR",
            Layer::Top,
            p(12.0, 10.0),
            p(29.0, 10.0),
            1.0,
        );
        assert!(lint(&esc, ViolationKind::LintPowerNeckdown).is_empty());
        // Extreme neckdown (>= 1.5 A, < 0.4 * req, > 1 mm) promotes to hard Severity::Error!
        assert_eq!(drc_errs(&st, ViolationKind::LintPowerNeckdown).len(), 1);
        // Disconnected pour on Bottom (no vias!) must NOT suppress Top neckdown!
        pour(&mut st, "VPWR", Layer::Bottom);
        assert_eq!(lint(&st, ViolationKind::LintPowerNeckdown).len(), 1);
        // Connected pour on Top carrying current in parallel -> clean!
        pour(&mut st, "VPWR", Layer::Top);
        assert!(lint(&st, ViolationKind::LintPowerNeckdown).is_empty());
        assert!(lint(
            &series_board(0.3, 2_000, 1.0),
            ViolationKind::LintPowerNeckdown
        )
        .is_empty());
        // Extreme single-via ampacity (700mA * 2 < 2000mA) promotes to hard Severity::Error!
        assert_eq!(
            drc_errs(&series_board(0.3, 2_000, 1.0), ViolationKind::LintViaAmpacity).len(),
            1
        );
        // Long neck whose midpoint passes near a shunt pad must NOT be exempted as a pad escape!
        let mut mid_bypass = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
            two("C9", "CAP_0805", 21.0, 10.5),
        ]);
        net(
            &mut mid_bypass,
            "VPWR",
            &[("J1", "2"), ("L1", "1"), ("C9", "1")],
            Some(2_000),
        );
        trk(&mut mid_bypass, "VPWR", Layer::Top, p(11.0, 10.0), p(29.0, 10.0), 0.2);
        assert_eq!(drc_errs(&mid_bypass, ViolationKind::LintPowerNeckdown).len(), 1);
        // 1.5 mm series neck (> 1.0 mm threshold, previously ignored under 3.0 mm) MUST fire!
        let mut short_neck = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
        ]);
        net(&mut short_neck, "VPWR", &[("J1", "2"), ("L1", "1")], Some(2_000));
        trk(&mut short_neck, "VPWR", Layer::Top, p(11.0, 10.0), p(18.0, 10.0), 1.0);
        trk(&mut short_neck, "VPWR", Layer::Top, p(18.0, 10.0), p(19.5, 10.0), 0.2);
        trk(&mut short_neck, "VPWR", Layer::Top, p(19.5, 10.0), p(29.0, 10.0), 1.0);
        assert_eq!(drc_errs(&short_neck, ViolationKind::LintPowerNeckdown).len(), 1);
    }

    /// Buck: U1 (1=VIN, 2=SW, 3=GND, 4=HG), L1 SW->VOUT, D1 SW->GND, C1 VIN->GND at (cx, cy).
    fn buck(cx: f64, cy: f64, fet_x: f64) -> BoardState {
        let mut st = board(vec![
            ic4("U1", 20.0, 20.0),
            two("L1", "IND_1210", 20.0, 25.0),
            two("D1", "SMA", 23.0, 17.0),
            two("C1", "CAP_1206", cx, cy),
            two("Q1", "DPAK", fet_x, fet_x - 6.0),
        ]);
        net(
            &mut st,
            "VIN",
            &[("U1", "1"), ("C1", "1"), ("Q1", "2")],
            None,
        );
        net(
            &mut st,
            "SW",
            &[("U1", "2"), ("L1", "1"), ("D1", "2")],
            None,
        );
        net(
            &mut st,
            "GND",
            &[("U1", "3"), ("C1", "2"), ("D1", "1")],
            None,
        );
        net(&mut st, "5V", &[("L1", "2")], None);
        net(&mut st, "HG", &[("U1", "4"), ("Q1", "1")], None);
        Arc::make_mut(&mut st.nets)
            .get_mut("VIN")
            .unwrap()
            .power_source = true;
        // Q1 pad "2" on VIN, its source on SW via an extra pad id
        let q = Arc::make_mut(&mut st.components).get_mut("Q1").unwrap();
        q.pads.push(pad("3", 0.0, 2.0, 1.0, 1.0));
        Arc::make_mut(&mut st.nets)
            .get_mut("SW")
            .unwrap()
            .pads
            .push(PadRef::new("Q1", "3"));
        st
    }

    #[test]
    fn hot_loop_area_input_cap_catch_diode_and_gate() {
        let tight = lint(&buck(17.0, 18.0, 24.0), ViolationKind::LintHotLoopArea);
        assert!(tight.is_empty(), "{tight:?}");
        let far = lint(&buck(60.0, 55.0, 60.0), ViolationKind::LintHotLoopArea);
        assert!(far.iter().any(|m| m.contains("U1 input-cap")), "{far:?}");
        assert!(far.iter().any(|m| m.contains("U1 catch-diode")), "{far:?}");
        assert!(far.iter().any(|m| m.contains("U1 gate-drive")), "{far:?}");
        // remote CIN on a long thin run: the old pin-centre shoelace saw only ~30mm^2
        let thin = lint(&buck(36.0, 30.0, 24.0), ViolationKind::LintHotLoopArea);
        assert!(thin.iter().any(|m| m.contains("U1 input-cap")), "{thin:?}");
        // unordered (bow-tie) points no longer cancel: 10x10 mm hull + 2 x 14.1 mm x 1 mm band
        let bow = [p(0.0, 0.0), p(10.0, 10.0), p(10.0, 0.0), p(0.0, 10.0)];
        assert_eq!(polygon_area_2x(&bow), 0);
        assert_eq!(loop_mm2(bow[0], bow[1], bow[2], bow[3]), 128);
        // existing SW-span finding on the same node suppresses the catch-diode duplicate
        let st = buck(60.0, 55.0, 60.0);
        let mut rep = VerifyReport::default();
        rep.lint_warnings.push(tracera_core::DrcViolation {
            severity: Severity::Warning,
            kind: ViolationKind::LintPlacementSpan,
            layer: None,
            pos: None,
            message: String::new(),
            hint: None,
            refdes: None,
            pad_id: None,
            net: Some("SW".into()),
            plugin_code: None,
        });
        run_ee_opt_lints(&st, &mut rep);
        assert!(!rep
            .lint_warnings
            .iter()
            .any(|w| w.message.contains("catch-diode")));
        assert!(rep
            .lint_warnings
            .iter()
            .any(|w| w.message.contains("input-cap")));
    }

    fn decap(cx: f64, gnd_via: bool) -> BoardState {
        let mut st = board(vec![ic4("U1", 20.0, 20.0), two("C1", "CAP_0402", cx, 23.0)]);
        net(&mut st, "3V3", &[("U1", "1"), ("C1", "1")], None);
        net(&mut st, "GND", &[("U1", "4"), ("C1", "2")], None);
        Arc::make_mut(&mut st.nets)
            .get_mut("3V3")
            .unwrap()
            .power_source = true;
        if gnd_via {
            via(&mut st, "GND", p(cx + 1.0, 24.5), 0.3);
        }
        st
    }

    #[test]
    fn per_pin_decoupling_distance_tie_and_dedup() {
        let far = lint(&decap(5.0, true), ViolationKind::LintDecouplingLoop);
        assert_eq!(far.len(), 1, "{far:?}");
        assert!(
            far[0].contains("IC U1 pin 1 ('3V3')") && far[0].contains("(> 5.0mm)"),
            "{far:?}"
        );
        assert!(lint(&decap(16.0, true), ViolationKind::LintDecouplingLoop).is_empty());
        let untied = lint(&decap(16.0, false), ViolationKind::LintDecouplingLoop);
        assert!(
            untied.len() == 1 && untied[0].contains("GND pad lacks"),
            "{untied:?}"
        );
        // GND pour on the cap layer is a valid tie
        let mut poured = decap(16.0, false);
        pour(&mut poured, "GND", Layer::Top);
        assert!(lint(&poured, ViolationKind::LintDecouplingLoop).is_empty());
        // pre-existing LintDecouplingLoop for U1/3V3 -> no duplicate
        let st = decap(5.0, true);
        let mut rep = VerifyReport::default();
        rep.lint_warnings.push(tracera_core::DrcViolation {
            severity: Severity::Warning,
            kind: ViolationKind::LintDecouplingLoop,
            layer: None,
            pos: None,
            message: String::new(),
            hint: None,
            refdes: Some("U1".into()),
            pad_id: None,
            net: Some("3V3".into()),
            plugin_code: None,
        });
        run_ee_opt_lints(&st, &mut rep);
        assert_eq!(rep.lint_warnings.len(), 1);
    }

    #[test]
    fn per_pin_decoupling_groups_rail_pins() {
        // 3V3 pins 1 / 2: either 5.05 mm apart (CH340C VCC + V3: one group) or 16 mm apart
        let mk = |x2: f64| {
            let pads = vec![
                pad("1", -8.0, 0.0, 0.6, 1.0),
                pad("2", x2, 4.45, 0.6, 1.0),
                pad("3", -6.0, 0.0, 0.6, 1.0),
                pad("4", -4.0, 0.0, 0.6, 1.0),
            ];
            let mut st = board(vec![
                comp("U1", "SOIC-16", 30.0, 20.0, pads),
                two("C1", "CAP_0402", 22.0, 23.0),
            ]);
            net(
                &mut st,
                "3V3",
                &[("U1", "1"), ("U1", "2"), ("C1", "1")],
                None,
            );
            net(&mut st, "GND", &[("U1", "3"), ("C1", "2")], None);
            Arc::make_mut(&mut st.nets)
                .get_mut("3V3")
                .unwrap()
                .power_source = true;
            via(&mut st, "GND", p(23.0, 24.5), 0.3);
            lint(&st, ViolationKind::LintDecouplingLoop)
        };
        assert!(mk(-4.0).is_empty(), "{:?}", mk(-4.0));
        let far = mk(8.0);
        assert!(
            far.len() == 1 && far[0].contains("IC U1 pin 2 ('3V3')"),
            "{far:?}"
        );
    }

    #[test]
    fn noise_coupling_fb_next_to_sw() {
        let mk = |gap_y: f64| {
            let mut st = board(vec![two("L1", "IND_1210", 50.0, 50.0)]);
            net(&mut st, "FB", &[], None);
            net(&mut st, "SW", &[("L1", "1")], None);
            trk(&mut st, "FB", Layer::Top, p(10.0, 10.0), p(16.0, 10.0), 0.2);
            trk(
                &mut st,
                "SW",
                Layer::Top,
                p(9.0, 10.0 + gap_y),
                p(17.0, 10.0 + gap_y),
                0.6,
            );
            st
        };
        let hits = lint(&mk(0.6), ViolationKind::LintNoiseCoupling);
        assert!(
            hits.len() == 1 && hits[0].contains("'FB' runs 6.0mm parallel to noisy net 'SW'"),
            "{hits:?}"
        );
        // 3 mm away (> 3W edge gap) -> clean; other layer -> clean
        assert!(lint(&mk(3.0), ViolationKind::LintNoiseCoupling).is_empty());
        let mut st = mk(0.6);
        Arc::make_mut(&mut st.tracks)[1].layer = Layer::Bottom;
        assert!(lint(&st, ViolationKind::LintNoiseCoupling).is_empty());
        // 'SW' (or a 2 A rail) touching no inductor / FET / SW-PH-LX IC pin is a button / plain
        // rail; an IC pin aliased 'LX' makes it a switch node again
        let mut st = mk(0.6);
        Arc::make_mut(&mut st.nets)
            .get_mut("SW")
            .unwrap()
            .pads
            .clear();
        assert!(lint(&st, ViolationKind::LintNoiseCoupling).is_empty());
        Arc::make_mut(&mut st.nets)
            .get_mut("SW")
            .unwrap()
            .class
            .current_ma = Some(2_000);
        assert!(lint(&st, ViolationKind::LintNoiseCoupling).is_empty());
        let mut u = ic4("U1", 40.0, 40.0);
        u.pin_aliases.insert("LX".into(), vec!["2".into()]);
        add(&mut st, u, &[("2", "SW")]);
        assert_eq!(lint(&st, ViolationKind::LintNoiseCoupling).len(), 1);
        // digital bus victims (ADC_SCK, ADC_CS, ...) are skipped; XTAL clocks are not
        for (victim, n) in [
            ("ADC_SCK", 0),
            ("ADC_CS", 0),
            ("FB_SDA", 0),
            ("XTAL_CLK", 1),
        ] {
            let mut st = mk(0.6);
            Arc::make_mut(&mut st.tracks)[0].net = victim.into();
            assert_eq!(
                lint(&st, ViolationKind::LintNoiseCoupling).len(),
                n,
                "{victim}"
            );
        }
    }

    #[test]
    fn thermal_epad_and_regulator_tab() {
        let qfn = |vias: bool| {
            let mut pads: Vec<Pad> = (1..=4)
                .map(|i| pad(&i.to_string(), -2.5 + i as f64, -2.5, 0.3, 0.6))
                .collect();
            pads.push(pad("EP", 0.0, 0.0, 2.5, 2.5));
            let mut c = comp("U1", "QFN-16", 20.0, 20.0, pads);
            if vias {
                c.thermal_vias.push(LocalThermalVia {
                    local_pos: Pt::new(0, 0),
                    drill_nm: 300_000,
                    outer_dia_nm: 600_000,
                    net: "GND".into(),
                    tented_top: false,
                    tented_bottom: false,
                });
            }
            let mut st = board(vec![c]);
            net(&mut st, "GND", &[("U1", "EP"), ("U1", "1")], None);
            st
        };
        let hits = lint(&qfn(false), ViolationKind::LintThermalAdequacy);
        assert!(
            hits.len() == 1 && hits[0].contains("U1 exposed pad ('GND')"),
            "{hits:?}"
        );
        assert!(lint(&qfn(true), ViolationKind::LintThermalAdequacy).is_empty());

        let tab = |w: f64, ma: Option<i64>| {
            let c = comp(
                "U2",
                "SOT-223",
                40.0,
                20.0,
                vec![
                    pad("1", -2.3, 3.0, 0.9, 1.5),
                    pad("2", 0.0, 3.0, 0.9, 1.5),
                    pad("3", 2.3, 3.0, 0.9, 1.5),
                    pad("4", 0.0, -3.0, 3.3, 1.5),
                ],
            );
            let mut st = board(vec![c, two("C1", "CAP_0805", 40.0, 10.0)]);
            net(&mut st, "3V3", &[("U2", "4"), ("C1", "1")], ma);
            trk(&mut st, "3V3", Layer::Top, p(40.0, 17.0), p(39.0, 10.0), w);
            st
        };
        let hits = lint(&tab(0.3, Some(1_000)), ViolationKind::LintThermalAdequacy);
        assert!(
            hits.len() == 1 && hits[0].contains("U2 tab pad ('3V3')"),
            "{hits:?}"
        );
        assert!(lint(&tab(1.0, Some(1_000)), ViolationKind::LintThermalAdequacy).is_empty());
        assert!(lint(&tab(0.3, None), ViolationKind::LintThermalAdequacy).is_empty());
        let mut poured = tab(0.3, Some(1_000));
        pour(&mut poured, "3V3", Layer::Bottom);
        assert!(lint(&poured, ViolationKind::LintThermalAdequacy).is_empty());
        // known VIN / VOUT class voltages: (Vin - Vout) x 1 A must reach 0.5 W
        let ldo = |vin: Option<i64>, vout: Option<i64>| {
            let mut st = tab(0.3, Some(1_000));
            net(&mut st, "VIN", &[("U2", "3")], None);
            let nets = Arc::make_mut(&mut st.nets);
            nets.get_mut("VIN").unwrap().class.voltage_mv = vin;
            nets.get_mut("3V3").unwrap().class.voltage_mv = vout;
            lint(&st, ViolationKind::LintThermalAdequacy).len()
        };
        assert_eq!(ldo(Some(3_600), Some(3_300)), 0); // 0.3 W
        assert_eq!(ldo(Some(5_000), Some(3_300)), 1); // 1.7 W
        assert_eq!(ldo(Some(24_000), Some(5_000)), 1);
        // either voltage unknown: keep the current-only rule
        assert_eq!(ldo(Some(3_600), None), 1);
        assert_eq!(ldo(None, Some(3_300)), 1);
    }

    #[test]
    fn return_via_for_layer_changing_usb_via() {
        let mk = |pours: bool, stitch: bool| {
            let mut st = board(vec![]);
            net(&mut st, "USB_DP", &[], None);
            net(&mut st, "USB_DN", &[], None);
            Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
                net_p: "USB_DP".into(),
                net_n: "USB_DN".into(),
                max_skew_nm: 100_000,
                gap_nm: None,
                impedance_ohm: None,
            });
            trk(
                &mut st,
                "USB_DP",
                Layer::Top,
                p(10.0, 10.0),
                p(20.0, 10.0),
                0.2,
            );
            via(&mut st, "USB_DP", p(20.0, 10.0), 0.3);
            trk(
                &mut st,
                "USB_DP",
                Layer::Bottom,
                p(20.0, 10.0),
                p(30.0, 10.0),
                0.2,
            );
            if pours {
                pour(&mut st, "GND", Layer::Top);
                pour(&mut st, "GND", Layer::Bottom);
            }
            if stitch {
                via(&mut st, "GND", p(21.0, 11.0), 0.3);
            }
            st
        };
        let hits = lint(&mk(true, false), ViolationKind::LintReturnVia);
        assert!(
            hits.len() == 1 && hits[0].contains("'USB_DP' via changes reference plane"),
            "{hits:?}"
        );
        assert!(lint(&mk(true, true), ViolationKind::LintReturnVia).is_empty());
        // 2L without any GND pour -> skipped
        assert!(lint(&mk(false, false), ViolationKind::LintReturnVia).is_empty());
        // 2L with only a bottom GND plane: the bottom run is coplanar with its own reference
        let mut st = mk(false, false);
        pour(&mut st, "GND", Layer::Bottom);
        assert!(lint(&st, ViolationKind::LintReturnVia).is_empty());
        // ...plus a small top VMOT pour in a far corner: no plane under the via -> still clean
        Arc::make_mut(&mut st.pours).push(CopperPour {
            net: "VMOT".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            shapes: vec![PourShape {
                outer: vec![p(70.0, 1.0), p(77.0, 1.0), p(77.0, 7.0), p(70.0, 7.0)],
                holes: vec![],
            }],
            spokes: vec![],
        });
        assert!(lint(&st, ViolationKind::LintReturnVia).is_empty());
        // the same pour under the via does change the reference
        Arc::make_mut(&mut st.pours)[1].shapes[0].outer =
            vec![p(15.0, 5.0), p(25.0, 5.0), p(25.0, 15.0), p(15.0, 15.0)];
        assert_eq!(lint(&st, ViolationKind::LintReturnVia).len(), 1);
    }
}
