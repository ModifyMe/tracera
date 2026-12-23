//! Senior-EE power-integrity / SI / thermal craftsmanship lints (all Severity::Warning).
//!
//! Every check is deliberately conservative: it only fires when the topology identifies
//! the current path, hot loop, or reference transition unambiguously, and it dedups
//! against the pre-existing placement-span / decoupling / circuit lints.

use std::collections::BinaryHeap;
use std::ptr;

use tracera_core::{
    cross128, dist_sq128, ipc2152_width_nm, isqrt128, oriented_roundrect_dist, point_in_polygon,
    point_to_oriented_roundrect_dist, point_to_segment_dist_sq, polygon_area_2x, polygon_bbox,
    segment_to_oriented_roundrect_dist, segment_to_segment_dist_sq, via_rating_ma, BoardState,
    Component, Layer, MountType, OrientedRoundRect, Pad, PinType, PourShape, Pt, RectNm, Severity,
    SpatialHash, VerifyReport, ViolationKind,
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
    /// Index into `xy` (+1) if pad belongs to heavy terminal `xy[idx]`, 0 otherwise.
    hc: usize,
    /// True if this node is a fine-pitch pad (`pad.fine_pitch`).
    fine_pad: bool,
    /// True if this node is a non-terminal shunt pad (cap/resistor/TP/clamp diode).
    shunt_pad: bool,
    /// Track width / via drill / non-terminal PTH drill / estimated pour width (0 for SMD/terminal pads).
    w: i64,
}

fn node_bbox(g: &G<'_>) -> RectNm {
    match *g {
        G::Pad(r) => r.bbox(),
        G::Seg(a, b, hw) => RectNm::new(
            a.x.min(b.x) - hw,
            a.y.min(b.y) - hw,
            a.x.max(b.x) + hw,
            a.y.max(b.y) + hw,
        ),
        G::Circ(c, r) => RectNm::new(c.x - r, c.y - r, c.x + r, c.y + r),
        G::Pour(sh) => polygon_bbox(&sh.outer),
    }
}

/// Exact interior intervals of simple polygon ring `pts` intersected with scanline
/// `X = coord` (if `vertical`) or `Y = coord` (if `!vertical`), using half-open edge crossings.
fn ring_scan_intervals(pts: &[Pt], coord: i64, vertical: bool, out: &mut Vec<(i64, i64)>) {
    out.clear();
    let n = pts.len();
    if n < 3 {
        return;
    }
    let mut xs: Vec<i64> = Vec::new();
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        let (ac, bc, av, bv) = if vertical {
            (a.x, b.x, a.y, b.y)
        } else {
            (a.y, b.y, a.x, b.x)
        };
        if (ac <= coord && bc > coord) || (bc <= coord && ac > coord) {
            let v = av + ((bv - av) as i128 * (coord - ac) as i128 / (bc - ac) as i128) as i64;
            xs.push(v);
        }
    }
    if xs.len() < 2 {
        return;
    }
    tracera_core::compact_sort(&mut xs);
    let mut idx = 0usize;
    while idx + 1 < xs.len() {
        if xs[idx + 1] > xs[idx] {
            out.push((xs[idx], xs[idx + 1]));
        }
        idx += 2;
    }
}

/// 1D squared Euclidean distance transform (Felzenszwalb-Huttenlocher parabolic lower envelope).
fn edt_1d(f: &[i64], out: &mut [i64], v: &mut [usize], z: &mut [f64], n: usize) {
    let mut k = 0usize;
    v[0] = 0;
    z[0] = f64::NEG_INFINITY;
    z[1] = f64::INFINITY;
    for q in 1..n {
        let mut s;
        loop {
            let r = v[k];
            let denom = 2.0 * (q as f64 - r as f64);
            s = ((f[q] as f64 + (q * q) as f64) - (f[r] as f64 + (r * r) as f64)) / denom;
            if s <= z[k] && k > 0 {
                k -= 1;
            } else {
                break;
            }
        }
        k += 1;
        v[k] = q;
        z[k] = s;
        z[k + 1] = f64::INFINITY;
    }
    k = 0;
    for (q, dst) in out.iter_mut().enumerate().take(n) {
        while z[k + 1] < q as f64 {
            k += 1;
        }
        let r = v[k] as i64;
        let dq = q as i64 - r;
        *dst = dq * dq + f[v[k]];
    }
}

/// Exact wall-to-wall channel width (nm) through interior point `p`, measured along the
/// inward normal from the closest boundary segment of `sh` (`outer` or any hole ring).
fn ray_channel_width_nm(sh: &PourShape, p: Pt) -> Option<i64> {
    let mut best_d2 = i128::MAX;
    let mut best_q = p;
    let mut scan_ring = |ring: &[Pt]| {
        let n = ring.len();
        if n < 3 {
            return;
        }
        for i in 0..n {
            let a = ring[i];
            let b = ring[(i + 1) % n];
            let abx = (b.x - a.x) as f64;
            let aby = (b.y - a.y) as f64;
            let ab2 = abx * abx + aby * aby;
            let q = if ab2 <= 1.0 {
                a
            } else {
                let apx = (p.x - a.x) as f64;
                let apy = (p.y - a.y) as f64;
                let t = ((apx * abx + apy * aby) / ab2).clamp(0.0, 1.0);
                Pt::new(
                    (a.x as f64 + t * abx).round() as i64,
                    (a.y as f64 + t * aby).round() as i64,
                )
            };
            let d2 = dist_sq128(p, q);
            if d2 < best_d2 {
                best_d2 = d2;
                best_q = q;
            }
        }
    };
    scan_ring(&sh.outer);
    for h in &sh.holes {
        scan_ring(h);
    }
    let dx = (p.x - best_q.x) as f64;
    let dy = (p.y - best_q.y) as f64;
    let r0 = dx.hypot(dy);
    if !r0.is_finite() || r0 < 1.0 {
        return None;
    }
    let ux = dx / r0;
    let uy = dy / r0;
    let mut min_pos_t = f64::INFINITY;
    let mut hit_ring = |ring: &[Pt]| {
        let n = ring.len();
        if n < 3 {
            return;
        }
        for i in 0..n {
            let a = ring[i];
            let b = ring[(i + 1) % n];
            let ax = (a.x - p.x) as f64;
            let ay = (a.y - p.y) as f64;
            let ex = (b.x - a.x) as f64;
            let ey = (b.y - a.y) as f64;
            let denom = ux * ey - uy * ex;
            if denom.abs() <= 1e-9 {
                continue;
            }
            let t = (ax * ey - ay * ex) / denom;
            let u = (ax * uy - ay * ux) / denom;
            if t > 10.0 && (-1e-6..=1.0 + 1e-6).contains(&u) && t < min_pos_t {
                min_pos_t = t;
            }
        }
    };
    hit_ring(&sh.outer);
    for h in &sh.holes {
        hit_ring(h);
    }
    if min_pos_t.is_finite() {
        Some((r0 + min_pos_t).round() as i64)
    } else {
        None
    }
}

/// Exact polygon-edge blocking test: returns true if segment `(p, q)` touches or crosses `e`.
#[inline]
fn seg_touches_edge(p: Pt, q: Pt, e: &PourEdge) -> bool {
    if p.x.max(q.x) < e.min_x
        || e.max_x < p.x.min(q.x)
        || p.y.max(q.y) < e.min_y
        || e.max_y < p.y.min(q.y)
    {
        return false;
    }
    segment_to_segment_dist_sq(p, q, e.a, e.b) == 0
}

struct PourEdge {
    a: Pt,
    b: Pt,
    min_x: i64,
    min_y: i64,
    max_x: i64,
    max_y: i64,
}

fn collect_pour_edges(sh: &PourShape) -> Vec<PourEdge> {
    let mut cap = sh.outer.len();
    for h in &sh.holes {
        cap += h.len();
    }
    let mut edges = Vec::with_capacity(cap);
    let mut push_ring = |ring: &[Pt]| {
        let n = ring.len();
        if n < 3 {
            return;
        }
        for i in 0..n {
            let a = ring[i];
            let b = ring[(i + 1) % n];
            if a == b {
                continue;
            }
            edges.push(PourEdge {
                a,
                b,
                min_x: a.x.min(b.x),
                min_y: a.y.min(b.y),
                max_x: a.x.max(b.x),
                max_y: a.y.max(b.y),
            });
        }
    };
    push_ring(&sh.outer);
    for h in &sh.holes {
        push_ring(h);
    }
    edges
}

/// Spatial bucket index over polygon edges intersecting a raster window (CSR layout).
struct EdgeGrid {
    edge_ids: Vec<usize>,
    min_x: i64,
    min_y: i64,
    cell_w: i64,
    cell_h: i64,
    gw: usize,
    gh: usize,
    offsets: Vec<usize>,
    entries: Vec<u32>,
}

impl EdgeGrid {
    fn build(edges: &[PourEdge], win: RectNm, pad: i64) -> Self {
        let min_x = win.min_x.saturating_sub(pad);
        let min_y = win.min_y.saturating_sub(pad);
        let max_x = win.max_x.saturating_add(pad);
        let max_y = win.max_y.saturating_add(pad);
        let mut edge_ids = Vec::new();
        for (i, e) in edges.iter().enumerate() {
            if e.max_x >= min_x && e.min_x <= max_x && e.max_y >= min_y && e.min_y <= max_y {
                edge_ids.push(i);
            }
        }
        let span_x = (max_x - min_x).max(1);
        let span_y = (max_y - min_y).max(1);
        let gw = 32usize;
        let gh = 32usize;
        let cell_w = ((span_x + gw as i64 - 1) / gw as i64).max(1);
        let cell_h = ((span_y + gh as i64 - 1) / gh as i64).max(1);
        let nbuckets = gw * gh;
        let mut counts = vec![0usize; nbuckets];
        let edge_span = |e: &PourEdge| -> (usize, usize, usize, usize) {
            let x0 = (((e.min_x - min_x).max(0)) / cell_w).clamp(0, (gw - 1) as i64) as usize;
            let x1 = (((e.max_x - min_x).max(0)) / cell_w).clamp(0, (gw - 1) as i64) as usize;
            let y0 = (((e.min_y - min_y).max(0)) / cell_h).clamp(0, (gh - 1) as i64) as usize;
            let y1 = (((e.max_y - min_y).max(0)) / cell_h).clamp(0, (gh - 1) as i64) as usize;
            (x0, x1, y0, y1)
        };
        for &ei in &edge_ids {
            let (x0, x1, y0, y1) = edge_span(&edges[ei]);
            for gy in y0..=y1 {
                let row = gy * gw;
                for gx in x0..=x1 {
                    counts[row + gx] += 1;
                }
            }
        }
        let mut offsets = vec![0usize; nbuckets + 1];
        for i in 0..nbuckets {
            offsets[i + 1] = offsets[i] + counts[i];
        }
        let mut cursor = offsets[..nbuckets].to_vec();
        let mut entries = vec![0u32; offsets[nbuckets]];
        for (local_i, &ei) in edge_ids.iter().enumerate() {
            let (x0, x1, y0, y1) = edge_span(&edges[ei]);
            for gy in y0..=y1 {
                let row = gy * gw;
                for gx in x0..=x1 {
                    let b = row + gx;
                    entries[cursor[b]] = local_i as u32;
                    cursor[b] += 1;
                }
            }
        }
        Self {
            edge_ids,
            min_x,
            min_y,
            cell_w,
            cell_h,
            gw,
            gh,
            offsets,
            entries,
        }
    }

    /// Returns true if segment `(p, q)` touches or crosses any edge in `edges`.
    /// When `blocked` is provided, marks every global edge index that blocked `(p, q)`.
    fn seg_blocked(&self, edges: &[PourEdge], p: Pt, q: Pt, mut blocked: Option<&mut [bool]>) -> bool {
        let smin_x = p.x.min(q.x);
        let smax_x = p.x.max(q.x);
        let smin_y = p.y.min(q.y);
        let smax_y = p.y.max(q.y);
        let x0 = (((smin_x - self.min_x).max(0)) / self.cell_w).clamp(0, (self.gw - 1) as i64) as usize;
        let x1 = (((smax_x - self.min_x).max(0)) / self.cell_w).clamp(0, (self.gw - 1) as i64) as usize;
        let y0 = (((smin_y - self.min_y).max(0)) / self.cell_h).clamp(0, (self.gh - 1) as i64) as usize;
        let y1 = (((smax_y - self.min_y).max(0)) / self.cell_h).clamp(0, (self.gh - 1) as i64) as usize;
        let mut hit = false;
        for gy in y0..=y1 {
            let row = gy * self.gw;
            for gx in x0..=x1 {
                let b = row + gx;
                for &local_i in &self.entries[self.offsets[b]..self.offsets[b + 1]] {
                    let ei = self.edge_ids[local_i as usize];
                    let e = &edges[ei];
                    if seg_touches_edge(p, q, e) {
                        if let Some(ref mut flags) = blocked {
                            flags[ei] = true;
                            hit = true;
                        } else {
                            return true;
                        }
                    }
                }
            }
        }
        hit
    }
}

/// Measure the narrowest channel width of a single `PourShape` between the nodes touching it
/// using an adaptive <=128x128 2D raster Euclidean Distance Transform (Felzenszwalb-Huttenlocher)
/// sharpened with exact boundary-edge distances, edge-blocked 8-connected widest-path (max-min
/// bottleneck) Dijkstra (preventing thin-slit aliasing of any width), zoomed sub-cell refinement
/// on disconnected rasters (failing closed at 25 um), and exact normal-ray refinement along the
/// bottleneck path.
#[inline(never)]
fn pour_min_slice_width_nm(sh: &PourShape, bb: RectNm, nbr_pts: &[Pt]) -> Option<i64> {
    if nbr_pts.len() < 2 || sh.outer.len() < 3 {
        return None;
    }
    let edges = collect_pour_edges(sh);
    if edges.is_empty() {
        return None;
    }
    pour_min_slice_width_inner(sh, &edges, bb, bb, nbr_pts, 0).map(|(w, _)| w)
}

/// Returns `Some((width_nm, connected_on_raster))`.
#[inline(never)]
fn pour_min_slice_width_inner(
    sh: &PourShape,
    edges: &[PourEdge],
    full_bb: RectNm,
    bb: RectNm,
    nbr_pts: &[Pt],
    depth: u8,
) -> Option<(i64, bool)> {
    const FAIL_CLOSED_NM: i64 = 25_000;
    const MAX_ZOOM_DEPTH: u8 = 2;

    if nbr_pts.len() < 2 || sh.outer.len() < 3 {
        return None;
    }
    let bw = bb.width().max(0);
    let bh = bb.height().max(0);
    let max_dim = bw.max(bh);
    if bw <= 0 || bh <= 0 || max_dim <= 0 {
        return None;
    }
    let min_step = if depth == 0 { 50_000 } else { FAIL_CLOSED_NM };
    let step = ((max_dim + 119) / 120).max(min_step);
    let nx = ((bw + step - 1) / step).clamp(1, 126) as usize;
    let ny = ((bh + step - 1) / step).clamp(1, 126) as usize;
    let w = nx + 2;
    let h = ny + 2;
    let total = w * h;

    let cell_x = |ix: usize| bb.min_x + (ix as i64 - 1) * step + step / 2;
    let cell_y = |iy: usize| bb.min_y + (iy as i64 - 1) * step + step / 2;

    // 1. Exact scanline parity rasterization with a 1-cell border on all 4 sides.
    let mut inside = vec![false; total];
    let mut outer_iv = Vec::new();
    let mut hole_iv = Vec::new();
    let mut scratch = Vec::new();
    for iy in 1..=ny {
        let y_nm = cell_y(iy);
        ring_scan_intervals(&sh.outer, y_nm, false, &mut outer_iv);
        if outer_iv.is_empty() {
            continue;
        }
        for hole in &sh.holes {
            ring_scan_intervals(hole, y_nm, false, &mut hole_iv);
            if hole_iv.is_empty() {
                continue;
            }
            for &(h0, h1) in &hole_iv {
                scratch.clear();
                for &(a0, a1) in &outer_iv {
                    if h1 <= a0 || h0 >= a1 {
                        scratch.push((a0, a1));
                    } else {
                        if h0 > a0 {
                            scratch.push((a0, h0));
                        }
                        if h1 < a1 {
                            scratch.push((h1, a1));
                        }
                    }
                }
                std::mem::swap(&mut outer_iv, &mut scratch);
                if outer_iv.is_empty() {
                    break;
                }
            }
            if outer_iv.is_empty() {
                break;
            }
        }
        if outer_iv.is_empty() {
            continue;
        }
        let row_off = iy * w;
        let mut span_i = 0usize;
        for ix in 1..=nx {
            let x_nm = cell_x(ix);
            while span_i < outer_iv.len() && outer_iv[span_i].1 <= x_nm {
                span_i += 1;
            }
            if span_i < outer_iv.len() && outer_iv[span_i].0 < x_nm {
                inside[row_off + ix] = true;
            }
        }
    }

    // Build spatial edge index for edge-blocked Dijkstra and exact boundary distance burn-in.
    let edge_grid = EdgeGrid::build(edges, bb, 2 * step);

    // 2. Exact 2D squared Euclidean Distance Transform to nearest exterior cell center.
    let inf_d2 = (w * w + h * h) as i64 + 1;
    let mut f = vec![0i64; total];
    for (i, &ins) in inside.iter().enumerate() {
        f[i] = if ins { inf_d2 } else { 0 };
    }
    let max_wh = w.max(h);
    let mut tmp = vec![0i64; total];
    let mut edt_sq = vec![0i64; total];
    let mut col_in = vec![0i64; max_wh];
    let mut col_out = vec![0i64; max_wh];
    let mut v = vec![0usize; max_wh];
    let mut z = vec![0.0f64; max_wh + 1];

    for x in 0..w {
        for y in 0..h {
            col_in[y] = f[y * w + x];
        }
        edt_1d(&col_in[..h], &mut col_out[..h], &mut v, &mut z, h);
        for y in 0..h {
            tmp[y * w + x] = col_out[y];
        }
    }
    for y in 0..h {
        let off = y * w;
        edt_1d(&tmp[off..off + w], &mut edt_sq[off..off + w], &mut v, &mut z, w);
    }

    // Convert coarse EDT to nanometers and burn exact distance to every nearby polygon edge
    // (critical for thin slits / notches narrower than 2*step whose interior is not sampled).
    let mut edt_nm = vec![0i64; total];
    for (i, &ins) in inside.iter().enumerate() {
        if ins {
            let d = ((edt_sq[i] as f64).sqrt() * step as f64).round() as i64;
            edt_nm[i] = d.max(1);
        }
    }
    let burn_pad = 2 * step;
    for &ei in &edge_grid.edge_ids {
        let e = &edges[ei];
        let x0 = (((e.min_x - burn_pad - bb.min_x) / step) + 1).clamp(1, nx as i64) as usize;
        let x1 = (((e.max_x + burn_pad - bb.min_x) / step) + 1).clamp(1, nx as i64) as usize;
        let y0 = (((e.min_y - burn_pad - bb.min_y) / step) + 1).clamp(1, ny as i64) as usize;
        let y1 = (((e.max_y + burn_pad - bb.min_y) / step) + 1).clamp(1, ny as i64) as usize;
        for iy in y0..=y1 {
            let py = cell_y(iy);
            let row = iy * w;
            for ix in x0..=x1 {
                let idx = row + ix;
                if !inside[idx] {
                    continue;
                }
                let pt = Pt::new(cell_x(ix), py);
                let d_nm = isqrt128(point_to_segment_dist_sq(pt, e.a, e.b)).max(1);
                if d_nm < edt_nm[idx] {
                    edt_nm[idx] = d_nm;
                }
            }
        }
    }

    // 3. Snap touching nodes onto interior cells (within 3 cells; never across a polygon edge
    //    when the node itself lies inside the pour), then climb local end-wall ramps via greedy
    //    steepest-ascent in `edt_nm` along unblocked edges.
    const DIRS: [(isize, isize); 8] = [
        (-1, 0),
        (1, 0),
        (0, -1),
        (0, 1),
        (-1, -1),
        (-1, 1),
        (1, -1),
        (1, 1),
    ];
    let mut snapped: Vec<usize> = Vec::with_capacity(nbr_pts.len());
    for &p in nbr_pts {
        let p_in = in_pour(p, sh);
        let gx = (((p.x - bb.min_x) / step) + 1).clamp(1, nx as i64) as usize;
        let gy = (((p.y - bb.min_y) / step) + 1).clamp(1, ny as i64) as usize;
        let mut best: Option<(i128, usize)> = None;
        let gidx = gy * w + gx;
        if inside[gidx] && (!p_in || !edge_grid.seg_blocked(edges, p, Pt::new(cell_x(gx), cell_y(gy)), None)) {
            best = Some((0, gidx));
        } else {
            for rad in 1..=3isize {
                for dy in -rad..=rad {
                    for dx in -rad..=rad {
                        let cx = gx as isize + dx;
                        let cy = gy as isize + dy;
                        if cx >= 1 && cx <= nx as isize && cy >= 1 && cy <= ny as isize {
                            let idx = cy as usize * w + cx as usize;
                            if inside[idx] {
                                let cpt = Pt::new(cell_x(cx as usize), cell_y(cy as usize));
                                if p_in && edge_grid.seg_blocked(edges, p, cpt, None) {
                                    continue;
                                }
                                let d2 = dist_sq128(p, cpt);
                                if best.is_none_or(|(bd, _)| d2 < bd) {
                                    best = Some((d2, idx));
                                }
                            }
                        }
                    }
                }
                if best.is_some() {
                    break;
                }
            }
        }
        let Some((_, mut cur)) = best else {
            continue;
        };
        // Steepest ascent on interior EDT ridge (stops on flat necks and local crests).
        loop {
            let cx = (cur % w) as isize;
            let cy = (cur / w) as isize;
            let cpt = Pt::new(cell_x(cx as usize), cell_y(cy as usize));
            let cur_d = edt_nm[cur];
            let mut next_best = cur;
            let mut next_d = cur_d;
            for &(dx, dy) in &DIRS {
                let ix = cx + dx;
                let iy = cy + dy;
                if ix >= 1 && ix <= nx as isize && iy >= 1 && iy <= ny as isize {
                    let ni = iy as usize * w + ix as usize;
                    if inside[ni] && edt_nm[ni] > next_d {
                        let npt = Pt::new(cell_x(ix as usize), cell_y(iy as usize));
                        if !edge_grid.seg_blocked(edges, cpt, npt, None) {
                            next_d = edt_nm[ni];
                            next_best = ni;
                        }
                    }
                }
            }
            if next_best == cur {
                break;
            }
            cur = next_best;
        }
        if !snapped.contains(&cur) {
            snapped.push(cur);
        }
    }
    if snapped.is_empty() {
        return None;
    }
    if snapped.len() == 1 {
        let idx = snapped[0];
        let pt = Pt::new(cell_x(idx % w), cell_y(idx / w));
        let d_nm = edt_nm[idx] as f64;
        let upper = (2.0 * d_nm + step as f64).round() as i64;
        let est = ray_channel_width_nm(sh, pt)
            .map(|rw| rw.min(upper))
            .unwrap_or_else(|| (2.0 * d_nm).round() as i64);
        return Some((est.max(1), true));
    }

    // 4. Edge-blocked 8-connected widest-path (max-min bottleneck) Dijkstra from snapped[0].
    let src = snapped[0];
    let mut bn = vec![0i64; total];
    let mut prev = vec![usize::MAX; total];
    let mut heap: BinaryHeap<(i64, usize)> = BinaryHeap::new();
    bn[src] = edt_nm[src];
    prev[src] = src;
    heap.push((bn[src], src));
    while let Some((cur_bn, u)) = heap.pop() {
        if cur_bn < bn[u] {
            continue;
        }
        let ux = (u % w) as isize;
        let uy = (u / w) as isize;
        let upt = Pt::new(cell_x(ux as usize), cell_y(uy as usize));
        for &(dx, dy) in &DIRS {
            let ix = ux + dx;
            let iy = uy + dy;
            if ix < 1 || ix > nx as isize || iy < 1 || iy > ny as isize {
                continue;
            }
            let nb = iy as usize * w + ix as usize;
            if !inside[nb] {
                continue;
            }
            let nbn = cur_bn.min(edt_nm[nb]);
            if nbn <= bn[nb] {
                continue;
            }
            let npt = Pt::new(cell_x(ix as usize), cell_y(iy as usize));
            if edge_grid.seg_blocked(edges, upt, npt, None) {
                continue;
            }
            bn[nb] = nbn;
            prev[nb] = u;
            heap.push((nbn, nb));
        }
    }

    let mut min_width_nm = i64::MAX;
    let mut all_connected = true;
    let mut bn_cells: Vec<usize> = Vec::new();
    for &tgt in &snapped[1..] {
        if bn[tgt] == 0 {
            all_connected = false;
            // Sub-cell bridge or thin slit disconnected the raster: zoom in around the cut
            // frontier (and exposed endpoints of blocking edges) up to MAX_ZOOM_DEPTH.
            if depth >= MAX_ZOOM_DEPTH || step <= FAIL_CLOSED_NM {
                min_width_nm = min_width_nm.min(FAIL_CLOSED_NM);
                continue;
            }
            let zoom_w = zoom_disconnected_bridge(
                sh, edges, full_bb, bb, w, h, nx, ny, step, &inside, &bn, &edge_grid, tgt, depth,
            );
            min_width_nm = min_width_nm.min(zoom_w.unwrap_or(FAIL_CLOSED_NM));
            continue;
        }
        let bn_d = bn[tgt];
        bn_cells.clear();
        let mut cur = tgt;
        while cur != usize::MAX {
            if edt_nm[cur] == bn_d {
                bn_cells.push(cur);
            }
            if cur == src {
                break;
            }
            cur = prev[cur];
        }
        let d_nm = bn_d as f64;
        let upper = (2.0 * d_nm + step as f64).round() as i64;
        let fallback = (2.0 * d_nm).max(1.0).round() as i64;
        let mut best_ray = i64::MAX;
        let mut best_bn_cell = bn_cells.first().copied().unwrap_or(tgt);
        if !bn_cells.is_empty() {
            let sample_step = (bn_cells.len() / 16).max(1);
            let mut si = 0usize;
            while si < bn_cells.len() {
                let cidx = bn_cells[si];
                let pt = Pt::new(cell_x(cidx % w), cell_y(cidx / w));
                if let Some(rw) = ray_channel_width_nm(sh, pt) {
                    let cand = rw.min(upper);
                    if cand < best_ray {
                        best_ray = cand;
                        best_bn_cell = cidx;
                    }
                }
                // Also probe midpoints along the bottleneck step to catch thin-slit tips.
                let pr = prev[cidx];
                if pr != usize::MAX && pr != cidx {
                    let ppt = Pt::new(cell_x(pr % w), cell_y(pr / w));
                    for num in [1i64, 2, 3] {
                        let mp = Pt::new(
                            ppt.x + (pt.x - ppt.x) * num / 4,
                            ppt.y + (pt.y - ppt.y) * num / 4,
                        );
                        if let Some(rw) = ray_channel_width_nm(sh, mp) {
                            let cand = rw.min(upper);
                            if cand < best_ray {
                                best_ray = cand;
                                best_bn_cell = cidx;
                            }
                        }
                    }
                }
                si += sample_step;
            }
        }
        let mut w_nm = if best_ray < i64::MAX {
            best_ray
        } else {
            fallback
        };
        // Refine narrow coarse bottlenecks (<= 2.5*step) via zoomed window so thin-slit tips
        // barely grazed by a coarse row/col center resolve accurately.
        if depth == 0 && step > 50_000 && (best_ray == i64::MAX || w_nm <= (step * 5) / 2) {
            let bpt = Pt::new(cell_x(best_bn_cell % w), cell_y(best_bn_cell / w));
            let half = 3 * step;
            let win = RectNm::new(
                (bpt.x - half).max(full_bb.min_x),
                (bpt.y - half).max(full_bb.min_y),
                (bpt.x + half).min(full_bb.max_x),
                (bpt.y + half).min(full_bb.max_y),
            );
            let walk_far = |forward_prev: bool| -> Option<Pt> {
                let mut cur = best_bn_cell;
                let mut last = bpt;
                for _ in 0..8 {
                    let next = if forward_prev {
                        prev[cur]
                    } else {
                        // Find child of `cur` along path toward `tgt`
                        let mut found = usize::MAX;
                        let mut tcur = tgt;
                        while tcur != usize::MAX && tcur != src {
                            if prev[tcur] == cur {
                                found = tcur;
                                break;
                            }
                            tcur = prev[tcur];
                        }
                        found
                    };
                    if next == usize::MAX || next == cur {
                        break;
                    }
                    let npt = Pt::new(cell_x(next % w), cell_y(next / w));
                    if npt.x <= win.min_x || npt.x >= win.max_x || npt.y <= win.min_y || npt.y >= win.max_y {
                        break;
                    }
                    last = npt;
                    cur = next;
                    if dist_sq128(last, bpt) >= (2 * step) as i128 * (2 * step) as i128 {
                        break;
                    }
                }
                (last != bpt).then_some(last)
            };
            if let (Some(p0), Some(p1)) = (walk_far(true), walk_far(false)) {
                if let Some((zw, true)) =
                    pour_min_slice_width_inner(sh, edges, full_bb, win, &[p0, p1], depth + 1)
                {
                    w_nm = w_nm.min(zw);
                }
            }
        }
        min_width_nm = min_width_nm.min(w_nm.max(1));
    }
    (min_width_nm < i64::MAX).then_some((min_width_nm, all_connected))
}

/// When the coarse raster disconnects `src_reach` (`bn[i] > 0`) from `tgt`, zoom into the
/// closest frontier pair and exposed endpoints of polygon edges blocking `src_reach -> tgt_reach`.
/// Returns `Some(resolved_width_nm)` only if at least one zoomed window connects across the gap.
#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn zoom_disconnected_bridge(
    sh: &PourShape,
    edges: &[PourEdge],
    full_bb: RectNm,
    bb: RectNm,
    w: usize,
    h: usize,
    nx: usize,
    ny: usize,
    step: i64,
    inside: &[bool],
    bn: &[i64],
    edge_grid: &EdgeGrid,
    tgt: usize,
    depth: u8,
) -> Option<i64> {
    const DIRS: [(isize, isize); 8] = [
        (-1, 0),
        (1, 0),
        (0, -1),
        (0, 1),
        (-1, -1),
        (-1, 1),
        (1, -1),
        (1, 1),
    ];
    let cell_x = |ix: usize| bb.min_x + (ix as i64 - 1) * step + step / 2;
    let cell_y = |iy: usize| bb.min_y + (iy as i64 - 1) * step + step / 2;
    let total = w * h;

    // 1. Flood `tgt_reach` from `tgt` using the exact same edge-blocked 8-connected graph.
    let mut tgt_reach = vec![false; total];
    let mut stack = vec![tgt];
    tgt_reach[tgt] = true;
    while let Some(u) = stack.pop() {
        let ux = (u % w) as isize;
        let uy = (u / w) as isize;
        let upt = Pt::new(cell_x(ux as usize), cell_y(uy as usize));
        for &(dx, dy) in &DIRS {
            let ix = ux + dx;
            let iy = uy + dy;
            if ix < 1 || ix > nx as isize || iy < 1 || iy > ny as isize {
                continue;
            }
            let nb = iy as usize * w + ix as usize;
            if !inside[nb] || tgt_reach[nb] {
                continue;
            }
            let npt = Pt::new(cell_x(ix as usize), cell_y(iy as usize));
            if edge_grid.seg_blocked(edges, upt, npt, None) {
                continue;
            }
            tgt_reach[nb] = true;
            stack.push(nb);
        }
    }

    // 2. Collect frontier cells of `src_reach` and `tgt_reach`, and mark polygon edges directly
    //    blocking a step from `src_reach` to `tgt_reach`.
    let mut src_front: Vec<usize> = Vec::new();
    let mut tgt_front: Vec<usize> = Vec::new();
    let mut blocking = vec![false; edges.len()];
    for iy in 1..=ny {
        for ix in 1..=nx {
            let u = iy * w + ix;
            if !inside[u] {
                continue;
            }
            let is_src = bn[u] > 0;
            let is_tgt = tgt_reach[u];
            if !is_src && !is_tgt {
                continue;
            }
            let upt = Pt::new(cell_x(ix), cell_y(iy));
            let mut on_front = false;
            for &(dx, dy) in &DIRS {
                let nxp = ix as isize + dx;
                let nyp = iy as isize + dy;
                if nxp < 1 || nxp > nx as isize || nyp < 1 || nyp > ny as isize {
                    continue;
                }
                let nb = nyp as usize * w + nxp as usize;
                if !inside[nb] {
                    on_front = true;
                } else if is_src && tgt_reach[nb] {
                    on_front = true;
                    let npt = Pt::new(cell_x(nxp as usize), cell_y(nyp as usize));
                    edge_grid.seg_blocked(edges, upt, npt, Some(&mut blocking));
                } else if is_tgt && bn[nb] > 0 {
                    on_front = true;
                }
            }
            if on_front {
                if is_src {
                    src_front.push(u);
                } else {
                    tgt_front.push(u);
                }
            }
        }
    }
    if src_front.is_empty() || tgt_front.is_empty() {
        return None;
    }

    // 3. Candidate zoom windows:
    //    (a) bbox of closest (src_front, tgt_front) pair padded by 3*step (handles sub-cell necks).
    let mut best_pair = (i128::MAX, src_front[0], tgt_front[0]);
    for &su in &src_front {
        let sp = Pt::new(cell_x(su % w), cell_y(su / w));
        for &tu in &tgt_front {
            let tp = Pt::new(cell_x(tu % w), cell_y(tu / w));
            let d2 = dist_sq128(sp, tp);
            if d2 < best_pair.0 {
                best_pair = (d2, su, tu);
            }
        }
    }
    let half = 3 * step;
    let mut windows: Vec<RectNm> = Vec::new();
    {
        let sp = Pt::new(cell_x(best_pair.1 % w), cell_y(best_pair.1 / w));
        let tp = Pt::new(cell_x(best_pair.2 % w), cell_y(best_pair.2 / w));
        windows.push(RectNm::new(
            (sp.x.min(tp.x) - half).max(full_bb.min_x),
            (sp.y.min(tp.y) - half).max(full_bb.min_y),
            (sp.x.max(tp.x) + half).min(full_bb.max_x),
            (sp.y.max(tp.y) + half).min(full_bb.max_y),
        ));
    }

    //    (b) exposed endpoints (degree 1 in the blocking-edge subgraph) of edges separating
    //        `src_reach` from `tgt_reach` (handles thin slits with opening at a slit tip).
    let mut ep_counts: Vec<(Pt, usize)> = Vec::new();
    for (ei, &blk) in blocking.iter().enumerate() {
        if !blk {
            continue;
        }
        for ep in [edges[ei].a, edges[ei].b] {
            if let Some(entry) = ep_counts.iter_mut().find(|(p, _)| *p == ep) {
                entry.1 += 1;
            } else {
                ep_counts.push((ep, 1));
            }
        }
    }
    let mut dedup_pts: Vec<Pt> = Vec::new();
    let min_sep2 = (2 * step) as i128 * (2 * step) as i128;
    for (ep, cnt) in ep_counts {
        if cnt != 1 {
            continue;
        }
        if dedup_pts.iter().any(|&p| dist_sq128(p, ep) < min_sep2) {
            continue;
        }
        dedup_pts.push(ep);
        windows.push(RectNm::new(
            (ep.x - half).max(full_bb.min_x),
            (ep.y - half).max(full_bb.min_y),
            (ep.x + half).min(full_bb.max_x),
            (ep.y + half).min(full_bb.max_y),
        ));
        if windows.len() >= 9 {
            break;
        }
    }

    //    (c) boundary ring transitions between `src_reach` and `tgt_reach` neighborhoods
    //        (handles wide barriers/keepouts wider than 1*step where no cell in `src_reach`
    //        is 8-adjacent to `tgt_reach` and parallel barrier walls tie on Euclidean distance).
    let classify_pt = |p: Pt| -> u8 {
        if p.x < bb.min_x - 2 * step
            || p.x > bb.max_x + 2 * step
            || p.y < bb.min_y - 2 * step
            || p.y > bb.max_y + 2 * step
        {
            return 0;
        }
        let gx = (((p.x - bb.min_x) / step) + 1).clamp(1, nx as i64) as isize;
        let gy = (((p.y - bb.min_y) / step) + 1).clamp(1, ny as i64) as isize;
        let mut mask = 0u8;
        for dy in -2..=2isize {
            let cy = gy + dy;
            if cy < 1 || cy > ny as isize {
                continue;
            }
            let row = cy as usize * w;
            for dx in -2..=2isize {
                let cx = gx + dx;
                if cx < 1 || cx > nx as isize {
                    continue;
                }
                let idx = row + cx as usize;
                if bn[idx] > 0 {
                    mask |= 1;
                }
                if tgt_reach[idx] {
                    mask |= 2;
                }
                if mask == 3 {
                    return 3;
                }
            }
        }
        mask
    };
    let max_span = (bb.width().max(bb.height()) * 3) / 4;
    let mut transitions: Vec<(i64, Pt, Pt)> = Vec::new();
    for ring in std::iter::once(&sh.outer).chain(sh.holes.iter()) {
        let rlen = ring.len();
        if rlen < 2 {
            continue;
        }
        let mut start = None;
        for (ri, &pt) in ring.iter().enumerate() {
            let s = classify_pt(pt);
            if s != 0 {
                start = Some(ri);
                break;
            }
        }
        let Some(start_i) = start else {
            continue;
        };
        let mut last: Option<(u8, Pt)> = None;
        let mut prev_pt = ring[start_i];
        let mut accum_len: i64 = 0;
        for step_i in 0..=rlen {
            let p = ring[(start_i + step_i) % rlen];
            if step_i > 0 {
                accum_len = accum_len.saturating_add(isqrt128(dist_sq128(prev_pt, p)) as i64);
                prev_pt = p;
            }
            let s = classify_pt(p);
            if s == 3 {
                transitions.push((0, p, p));
            } else if s == 1 || s == 2 {
                if let Some((prev_s, prev_p)) = last {
                    if prev_s != s && accum_len <= max_span {
                        transitions.push((accum_len, prev_p, p));
                    }
                }
                last = Some((s, p));
                accum_len = 0;
            }
        }
    }
    tracera_core::compact_sort_by(&mut transitions, |a, b| a.0.cmp(&b.0));
    let mut win_centers: Vec<Pt> = windows.iter().map(|win| win.center()).collect();
    for (_, p0, p1) in transitions {
        let cand = RectNm::new(
            (p0.x.min(p1.x) - half).max(full_bb.min_x),
            (p0.y.min(p1.y) - half).max(full_bb.min_y),
            (p0.x.max(p1.x) + half).min(full_bb.max_x),
            (p0.y.max(p1.y) + half).min(full_bb.max_y),
        );
        let cc = cand.center();
        if win_centers.iter().any(|&c| dist_sq128(c, cc) < min_sep2) {
            continue;
        }
        win_centers.push(cc);
        windows.push(cand);
        if windows.len() >= 17 {
            break;
        }
    }

    let mut best_connected: Option<i64> = None;
    for win in windows {
        let mut best_sp: Option<(i128, Pt)> = None;
        let mut best_tp: Option<(i128, Pt)> = None;
        let wc = win.center();
        for &su in &src_front {
            let sp = Pt::new(cell_x(su % w), cell_y(su / w));
            if sp.x >= win.min_x && sp.x <= win.max_x && sp.y >= win.min_y && sp.y <= win.max_y {
                let d2 = dist_sq128(sp, wc);
                if best_sp.is_none_or(|(bd, _)| d2 < bd) {
                    best_sp = Some((d2, sp));
                }
            }
        }
        for &tu in &tgt_front {
            let tp = Pt::new(cell_x(tu % w), cell_y(tu / w));
            if tp.x >= win.min_x && tp.x <= win.max_x && tp.y >= win.min_y && tp.y <= win.max_y {
                let d2 = dist_sq128(tp, wc);
                if best_tp.is_none_or(|(bd, _)| d2 < bd) {
                    best_tp = Some((d2, tp));
                }
            }
        }
        let (Some((_, sp)), Some((_, tp))) = (best_sp, best_tp) else {
            continue;
        };
        if let Some((zw, true)) =
            pour_min_slice_width_inner(sh, edges, full_bb, win, &[sp, tp], depth + 1)
        {
            best_connected = Some(best_connected.map_or(zw, |b| b.max(zw)));
        }
    }
    best_connected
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

/// Pads of components that terminate a real power path (connectors, THT power parts, inductors,
/// fuses, relays, FET drain/source, series diodes, IC power tabs >= 2 mm^2, or non-shunt pads on
/// `>= 1 A` power nets). Caps, resistors, LEDs, TVS/zener clamps (named, or shunting to GND),
/// FET/BJT control pins and small IC pins are NOT terminals: copper feeding only them carries a
/// fraction of the net current.
#[inline(never)]
fn is_heavy(t: &[P<'_>], e: &P<'_>, cur_ma: i64) -> bool {
    let (c, pad) = (e.c, e.p);
    let is_conn_fp = has_any(
        &c.footprint_name,
        "HEADER|CONN|TERMINAL|USB|JST|MOLEX|XT30|XT60|SCREW",
        false,
    );
    if is_conn_fp {
        return true;
    }
    let is_passive_shunt = has_any(&c.refdes, "TP", true)
        || has_any(
            &c.footprint_name,
            "TESTPOINT|TP_|CAP_|C_|CP_|RES_|R_|LED_",
            true,
        )
        || has_any(&c.value, "LED|TVS|ESD|SMBJ|SMAJ|SMCJ|SMDJ|ZENER|BZT", false);
    if is_passive_shunt {
        return false;
    }
    if c.mount_type == tracera_core::MountType::Tht && !is_shunt(c) {
        return true;
    }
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
        _ => cur_ma >= 1_000 && !is_shunt(c),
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

const INF_CAP: i64 = 1_000_000_000;

/// Vertex-capacitated max-flow (= exact min vertex cut) between `srcs` and `snks`,
/// capped at `limit`, using iterative Dinic's algorithm (level graph, current-arc pointers,
/// and work cap). When return value < `limit`, `reach[2*u] && !reach[2*u + 1]` identifies
/// every bottleneck vertex `u` on the minimum cut.
/// Returns `(max_flow, budget_exhausted)`. When `budget_exhausted` is true and
/// `max_flow < limit`, the residual graph still has an augmenting path from `srcs` to `snks`
/// (callers MUST fail closed).
#[inline(never)]
fn min_cut_cap(
    n: usize,
    edges: &[(usize, usize)],
    cap: &[i64],
    srcs: &[usize],
    snks: &[usize],
    limit: i64,
    reach: &mut Vec<bool>,
) -> (i64, bool) {
    if srcs.is_empty() || snks.is_empty() || limit <= 0 {
        return (0, false);
    }
    let src = 2 * n;
    let snk = 2 * n + 1;
    let nv = 2 * n + 2;
    let mut adj: Vec<Vec<(usize, usize, i64)>> = vec![Vec::new(); nv];
    let add_e = |adj: &mut Vec<Vec<(usize, usize, i64)>>, u: usize, v: usize, c: i64| {
        let ru = adj[v].len();
        let rv = adj[u].len();
        adj[u].push((v, ru, c));
        adj[v].push((u, rv, 0));
    };
    for (u, &c) in cap.iter().enumerate().take(n) {
        if c > 0 {
            add_e(&mut adj, 2 * u, 2 * u + 1, c);
        }
    }
    for &(a, b) in edges {
        add_e(&mut adj, 2 * a + 1, 2 * b, INF_CAP);
        add_e(&mut adj, 2 * b + 1, 2 * a, INF_CAP);
    }
    for &u in srcs {
        add_e(&mut adj, src, 2 * u, INF_CAP);
    }
    for &v in snks {
        add_e(&mut adj, 2 * v + 1, snk, INF_CAP);
    }

    const MAX_WORK: usize = 2_000_000;
    let mut flow = 0_i64;
    let mut work = 0usize;
    let mut level: Vec<i32> = vec![-1; nv];
    let mut it: Vec<usize> = vec![0; nv];
    let mut q: Vec<usize> = Vec::with_capacity(nv);
    let mut path: Vec<(usize, usize)> = Vec::with_capacity(nv);

    'dinic: while flow < limit && work < MAX_WORK {
        level.fill(-1);
        level[src] = 0;
        q.clear();
        q.push(src);
        let mut qi = 0;
        while qi < q.len() {
            let u = q[qi];
            qi += 1;
            work += 1;
            let next_lvl = level[u] + 1;
            for &(v, _, c) in &adj[u] {
                if c > 0 && level[v] < 0 {
                    level[v] = next_lvl;
                    q.push(v);
                }
            }
        }
        if level[snk] < 0 {
            break;
        }
        it.fill(0);
        path.clear();
        path.push((src, 0));
        while let Some(&(u, _)) = path.last() {
            if flow >= limit || work >= MAX_WORK {
                break 'dinic;
            }
            if u == snk {
                let mut push = limit - flow;
                for k in 1..path.len() {
                    let pu = path[k - 1].0;
                    let ei = path[k].1;
                    push = push.min(adj[pu][ei].2);
                }
                if push > 0 {
                    let mut first_sat = path.len() - 1;
                    for k in 1..path.len() {
                        let pu = path[k - 1].0;
                        let ei = path[k].1;
                        let v = path[k].0;
                        let rev = adj[pu][ei].1;
                        adj[pu][ei].2 -= push;
                        adj[v][rev].2 += push;
                        if adj[pu][ei].2 == 0 && first_sat == path.len() - 1 {
                            first_sat = k - 1;
                        }
                    }
                    flow += push;
                    path.truncate(first_sat + 1);
                } else {
                    path.pop();
                }
                continue;
            }
            let deg = adj[u].len();
            let target_lvl = level[u] + 1;
            let mut advanced = false;
            while it[u] < deg {
                work += 1;
                let ei = it[u];
                let (v, _, c) = adj[u][ei];
                if c > 0 && level[v] == target_lvl {
                    path.push((v, ei));
                    advanced = true;
                    break;
                }
                it[u] += 1;
            }
            if !advanced {
                level[u] = -1;
                path.pop();
                if let Some(&(pu, _)) = path.last() {
                    it[pu] += 1;
                }
            }
        }
    }

    let mut budget_exhausted = false;
    if flow < limit && level[snk] >= 0 {
        level.fill(-1);
        level[src] = 0;
        q.clear();
        q.push(src);
        let mut qi = 0;
        while qi < q.len() {
            let u = q[qi];
            qi += 1;
            for &(v, _, c) in &adj[u] {
                if c > 0 && level[v] < 0 {
                    level[v] = 1;
                    q.push(v);
                }
            }
        }
        if level[snk] >= 0 {
            budget_exhausted = true;
        }
    }
    reach.clear();
    reach.resize(nv, false);
    for &u in &q {
        reach[u] = true;
    }
    (flow, budget_exhausted)
}

/// Find the narrowest finite-capacity vertex along a BFS path from `srcs` to `snks`.
fn narrowest_on_bfs_path(
    n: usize,
    adj_nodes: &[Vec<usize>],
    cap: &[i64],
    srcs: &[usize],
    snks: &[usize],
    nodes: &[Node<'_>],
) -> Option<(i64, Pt)> {
    let mut is_snk = vec![false; n];
    for &t in snks {
        is_snk[t] = true;
    }
    let mut prev = vec![usize::MAX; n];
    let mut q = Vec::with_capacity(n);
    for &s in srcs {
        if prev[s] == usize::MAX {
            prev[s] = s;
            q.push(s);
        }
    }
    let mut hit = None;
    let mut qi = 0usize;
    while qi < q.len() {
        let u = q[qi];
        qi += 1;
        if is_snk[u] {
            hit = Some(u);
            break;
        }
        for &v in &adj_nodes[u] {
            if prev[v] == usize::MAX {
                prev[v] = u;
                q.push(v);
            }
        }
    }
    let mut cur = hit?;
    let mut min_cap = i64::MAX;
    let mut min_pos = node_len_pos(&nodes[cur].g).1;
    loop {
        if cap[cur] < INF_CAP && cap[cur] < min_cap {
            min_cap = cap[cur];
            min_pos = node_len_pos(&nodes[cur].g).1;
        }
        if prev[cur] == cur {
            break;
        }
        cur = prev[cur];
    }
    (min_cap < i64::MAX).then_some((min_cap, min_pos))
}

fn node_len_pos(g: &G<'_>) -> (i64, Pt) {
    match *g {
        G::Seg(a, b, _) => (
            isqrt128(dist_sq128(a, b)).max(1),
            Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2),
        ),
        G::Pour(sh) => {
            let bb = polygon_bbox(&sh.outer);
            (bb.width().max(bb.height()).max(1), bb.center())
        }
        G::Circ(c, _) => (1, c),
        G::Pad(r) => (1, r.center),
    }
}

#[inline(never)]
fn check_current_paths(state: &BoardState, t: &[P<'_>], rep: &mut VerifyReport) {
    let lc = state.layer_count();
    let oz = state.outline.as_ref().map_or(1, |o| o.copper_oz);
    let vias = state.all_vias();
    for (net_name, net) in state.nets.iter() {
        let cur_ma = net.class.current_ma.unwrap_or(0);
        let class_w = net.class.width_nm.unwrap_or(0);
        // Check nets with explicit `class(current=...)` (including GND!) or wide `class(width>=0.5mm)`
        if cur_ma <= 0 && (class_w < 500_000 || is_gnd(net_name)) {
            continue;
        }
        // Collect all heavy terminal components (`xy.len() >= 2`) so multi-terminal power buses
        // (e.g. battery connector feeding 2+ buck inductors / MOSFETs) are checked too.
        let mut xy: Vec<&Component> = Vec::new();
        for e in t {
            if e.net == net_name && is_heavy(t, e, cur_ma) && !xy.iter().any(|c| ptr::eq(*c, e.c)) {
                xy.push(e.c);
            }
        }
        if xy.len() < 2 {
            continue;
        }
        // Pick source terminal: prefer PwrOut pad, then J* connector, then F* fuse, else xy[0]
        let src_idx = xy
            .iter()
            .position(|c| {
                t.iter()
                    .any(|e| e.net == net_name && ptr::eq(e.c, *c) && e.p.pin_type == PinType::PwrOut)
            })
            .or_else(|| xy.iter().position(|c| c.refdes.starts_with('J')))
            .or_else(|| xy.iter().position(|c| c.refdes.starts_with('F')))
            .unwrap_or(0);

        let mut nodes: Vec<Node<'_>> = Vec::new();
        for e in t {
            if e.net == net_name {
                let hc = if is_heavy(t, e, cur_ma) {
                    xy.iter()
                        .position(|c| ptr::eq(*c, e.c))
                        .map_or(0, |k| k + 1)
                } else {
                    0
                };
                // Record PTH drill on all THT pads; after adjacency is built we enforce barrel
                // ampacity on non-terminal PTH pads AND on heavy terminal PTH pads that bridge
                // >= 2 distinct copper layers.
                let pth_drill = if e.p.is_tht() && e.p.drill_nm > 0 {
                    e.p.drill_nm
                } else {
                    0
                };
                nodes.push(Node {
                    mask: e.m,
                    g: G::Pad(e.r),
                    hc,
                    fine_pad: e.p.fine_pitch,
                    shunt_pad: hc == 0 && is_shunt(e.c),
                    w: pth_drill,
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
                    fine_pad: false,
                    shunt_pad: false,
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
                    fine_pad: false,
                    shunt_pad: false,
                    w: v.drill_nm,
                });
            }
        }
        let n_via_end = nodes.len();
        // Model same-net pours & thermal spokes with realistic effective conductor widths
        // (never i64::MAX so a thin 0.4 mm pour strip or pinched dumbbell cannot masquerade
        // as infinite ampacity!).
        for pour in state.pours.iter() {
            if pour.net == *net_name {
                let pm = bit(pour.layer);
                for sh in &pour.shapes {
                    let bb = polygon_bbox(&sh.outer);
                    let bw = bb.width().max(0);
                    let bh = bb.height().max(0);
                    let area = (polygon_area_2x(&sh.outer).abs() / 2).max(0);
                    let max_dim = bw.max(bh).max(1) as i128;
                    let avg_w = (area / max_dim) as i64;
                    let eff_w = bw.min(bh).min(avg_w).max(0);
                    nodes.push(Node {
                        mask: pm,
                        g: G::Pour(sh),
                        hc: 0,
                        fine_pad: false,
                        shunt_pad: false,
                        w: eff_w,
                    });
                }
                for sp in &pour.spokes {
                    nodes.push(Node {
                        mask: bit(sp.layer),
                        g: G::Seg(sp.a, sp.b, sp.width_nm / 2),
                        hc: 0,
                        fine_pad: false,
                        shunt_pad: false,
                        w: sp.width_nm,
                    });
                }
            }
        }
        let n = nodes.len();
        if n == 0 {
            continue;
        }
        // Build touching-copper adjacency via SpatialHash (avoids O(N^2) pairwise touch).
        let bboxes: Vec<RectNm> = nodes.iter().map(|nd| node_bbox(&nd.g)).collect();
        let mut bounds = bboxes[0];
        for bb in &bboxes[1..] {
            bounds = bounds.union(bb);
        }
        let mut sh = SpatialHash::new(bounds, 2 * MM);
        for (i, &bb) in bboxes.iter().enumerate() {
            sh.insert(i as u32, bb);
        }
        let mut edges: Vec<(usize, usize)> = Vec::new();
        let mut adj_nodes: Vec<Vec<usize>> = vec![Vec::new(); n];
        let mut cand: Vec<u32> = Vec::new();
        let mut epochs: Vec<u32> = Vec::new();
        let mut cur_epoch: u32 = 0;
        const TOUCH_TOL: i64 = 2_000;
        for i in 0..n {
            let qbb = bboxes[i].expand(TOUCH_TOL);
            sh.query(qbb, &mut cand, &mut epochs, &mut cur_epoch);
            for &ju in &cand {
                let j = ju as usize;
                if j <= i
                    || (nodes[i].mask & nodes[j].mask) == 0
                    || !qbb.intersects(&bboxes[j])
                {
                    continue;
                }
                if touch(&nodes[i].g, &nodes[j].g) {
                    edges.push((i, j));
                    adj_nodes[i].push(j);
                    adj_nodes[j].push(i);
                }
            }
        }

        // Refine each pour polygon's effective width via scanline chord slicing between
        // touching nodes so single-polygon dumbbells/pinches cannot hide behind large bboxes.
        for u in n_via_end..n {
            let G::Pour(pour_sh) = nodes[u].g else {
                continue;
            };
            let mut non_shunt_pts: Vec<Pt> = Vec::new();
            let mut all_pts: Vec<Pt> = Vec::new();
            for &nb in &adj_nodes[u] {
                let pt = match nodes[nb].g {
                    G::Seg(a, b, _) => {
                        if in_pour(a, pour_sh) {
                            a
                        } else if in_pour(b, pour_sh) {
                            b
                        } else {
                            Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2)
                        }
                    }
                    _ => node_len_pos(&nodes[nb].g).1,
                };
                all_pts.push(pt);
                if !nodes[nb].shunt_pad {
                    non_shunt_pts.push(pt);
                }
            }
            let sample_pts = if non_shunt_pts.len() >= 2 {
                &non_shunt_pts
            } else {
                &all_pts
            };
            if let Some(min_slice) = pour_min_slice_width_nm(pour_sh, bboxes[u], sample_pts) {
                nodes[u].w = nodes[u].w.min(min_slice);
            }
        }

        // Precompute fine-pitch pad-escape track exemption: ONLY short (<= 1.5 mm) degree-1
        // escape stubs directly attached to a fine-pitch terminal pad (never through-trunks
        // passing near a pad or shunt cap!).
        let mut fine_escape = vec![false; n];
        for i in n_trk0..n_via0 {
            let G::Seg(a, b, _) = nodes[i].g else {
                continue;
            };
            if isqrt128(dist_sq128(a, b)) > 3 * MM / 2 {
                continue;
            }
            let mut touched_fine_hc: Option<usize> = None;
            let mut touched_other_pad = false;
            let mut non_pad_deg = 0usize;
            for &nb in &adj_nodes[i] {
                if nb < n_trk0 {
                    if nodes[nb].fine_pad && nodes[nb].hc != 0 {
                        if touched_fine_hc.is_some_and(|h| h != nodes[nb].hc) {
                            touched_other_pad = true;
                        }
                        touched_fine_hc = Some(nodes[nb].hc);
                    } else {
                        touched_other_pad = true;
                    }
                } else {
                    non_pad_deg += 1;
                }
            }
            if touched_fine_hc.is_some() && !touched_other_pad && non_pad_deg <= 1 {
                fine_escape[i] = true;
            }
        }

        // Build (src_nodes, snk_nodes, effective_ma, branch_div) checks:
        // - For 2 heavy terminals: single check (xy[src_idx] <-> xy[other]) at full cur_ma.
        // - For 3+ heavy terminals: (1) full-trunk check xy[src_idx] <-> all others at full cur_ma,
        //   plus (2) each connected branch xy[src_idx] <-> xy[k] at cur_ma / connected_sinks.clamp(1, 2)
        //   so adding extra dummy connectors cannot dilute branch current below 50% of cur_ma.
        let src_tag = src_idx + 1;
        let s_nodes: Vec<usize> = (0..n_trk0).filter(|&i| nodes[i].hc == src_tag).collect();
        // Precompute nodes reachable from s_nodes via simple BFS so unreachable dummy sinks
        // never dilute branch current or waste max-flow work.
        let mut vis = vec![false; n];
        let mut bfs_q: Vec<usize> = Vec::with_capacity(n);
        for &su in &s_nodes {
            if !vis[su] {
                vis[su] = true;
                bfs_q.push(su);
            }
        }
        let mut bi = 0;
        while bi < bfs_q.len() {
            let u = bfs_q[bi];
            bi += 1;
            for &v in &adj_nodes[u] {
                if !vis[v] {
                    vis[v] = true;
                    bfs_q.push(v);
                }
            }
        }

        let mut checks: Vec<(Vec<usize>, i64, i64)> = Vec::new();
        if xy.len() == 2 {
            let t_nodes: Vec<usize> = (0..n_trk0)
                .filter(|&i| nodes[i].hc != 0 && nodes[i].hc != src_tag && vis[i])
                .collect();
            if !t_nodes.is_empty() {
                checks.push((t_nodes, cur_ma, 1));
            }
        } else {
            let all_other: Vec<usize> = (0..n_trk0)
                .filter(|&i| nodes[i].hc != 0 && nodes[i].hc != src_tag && vis[i])
                .collect();
            if !all_other.is_empty() {
                checks.push((all_other, cur_ma, 1));
            }
            let mut connected_branches: Vec<Vec<usize>> = Vec::new();
            for k in 0..xy.len() {
                if k == src_idx {
                    continue;
                }
                let tag = k + 1;
                let t_nodes: Vec<usize> = (0..n_trk0)
                    .filter(|&i| nodes[i].hc == tag && vis[i])
                    .collect();
                if !t_nodes.is_empty() {
                    connected_branches.push(t_nodes);
                }
            }
            let div = (connected_branches.len() as i64).clamp(1, 2);
            let branch_ma = if cur_ma > 0 {
                (cur_ma / div).max(1)
            } else {
                0
            };
            for t_nodes in connected_branches {
                checks.push((t_nodes, branch_ma, div));
            }
        }

        // Determine which PTH pads act as layer-changing barrels (any non-terminal PTH pad,
        // or any heavy terminal PTH pad touched by copper on >= 2 distinct layers).
        let mut pth_is_barrel = vec![false; n_trk0];
        for u in 0..n_trk0 {
            if nodes[u].w <= 0 {
                continue;
            }
            if nodes[u].hc == 0 {
                pth_is_barrel[u] = true;
            } else {
                let mut touch_mask = 0u8;
                for &nb in &adj_nodes[u] {
                    if (nb < n_via0 || nb >= n_via_end) && nodes[nb].mask.count_ones() == 1 {
                        touch_mask |= nodes[nb].mask;
                    }
                }
                if touch_mask.count_ones() >= 2 {
                    pth_is_barrel[u] = true;
                }
            }
        }

        let mut reach: Vec<bool> = Vec::new();
        let has_barrel = n_via_end > n_via0 || pth_is_barrel.iter().any(|&b| b);
        let mut fired_via = false;
        let mut fired_neck = false;

        for (t_nodes, eff_ma, branch_div) in checks {
            // (1a) LintViaAmpacity: exact min-cut over all vias & layer-changing PTH pads separating S from T
            if eff_ma > 0 && !fired_via && has_barrel {
                let mut vcap = vec![INF_CAP; n];
                for u in 0..n_trk0 {
                    if pth_is_barrel[u] {
                        vcap[u] = via_rating_ma(nodes[u].w);
                    }
                }
                for u in n_via0..n_via_end {
                    vcap[u] = via_rating_ma(nodes[u].w);
                }
                let (cap_ma, budget_exhausted) =
                    min_cut_cap(n, &edges, &vcap, &s_nodes, &t_nodes, eff_ma, &mut reach);
                if cap_ma < eff_ma {
                    if budget_exhausted {
                        let (path_hint_ma, pos) =
                            narrowest_on_bfs_path(n, &adj_nodes, &vcap, &s_nodes, &t_nodes, &nodes)
                                .unwrap_or((cap_ma, node_len_pos(&nodes[s_nodes[0]].g).1));
                        emit_power(
                            rep,
                            true,
                            ViolationKind::LintViaAmpacity,
                            pos,
                            format_args!(
                                "net '{}' ({}mA) ampacity cut budget exceeded (flow >= {}mA; narrowest via on path ~{}mA)",
                                net_name, eff_ma, cap_ma, path_hint_ma
                            ),
                            "add parallel vias (0.7A per 0.3mm drill) or simplify redundant dense mesh",
                            Some(&xy[src_idx].refdes),
                            net_name,
                        );
                        fired_via = true;
                    } else {
                        let mut n_cut = 0usize;
                        let mut pos = Pt::new(0, 0);
                        for u in (0..n_trk0)
                            .filter(|&u| pth_is_barrel[u])
                            .chain(n_via0..n_via_end)
                        {
                            if reach[2 * u] && !reach[2 * u + 1] {
                                if n_cut == 0 {
                                    pos = node_len_pos(&nodes[u].g).1;
                                }
                                n_cut += 1;
                            }
                        }
                        let via_is_err = cur_ma >= 1_500 || cap_ma * 3 < eff_ma;
                        emit_power(
                            rep,
                            via_is_err,
                            ViolationKind::LintViaAmpacity,
                            pos,
                            format_args!(
                                "net '{}' ({}mA) changes layer through {} via(s) rated ~{}mA",
                                net_name,
                                eff_ma,
                                n_cut.max(1),
                                cap_ma
                            ),
                            "add parallel vias (0.7A per 0.3mm drill)",
                            Some(&xy[src_idx].refdes),
                            net_name,
                        );
                        fired_via = true;
                    }
                }
            }

            // (1b) LintPowerNeckdown: iterated vertex min-cut over tracks, pour strips & spokes
            //      (catches parallel thin tracks, chained short segments, and thin/pinched pours).
            if !fired_neck {
                let ipc = if eff_ma > 0 {
                    ipc2152_width_nm(eff_ma as f64 / 1000.0, oz, 10.0).unwrap_or(0)
                } else {
                    0
                };
                // Lower class(width=...) must NEVER weaken IPC-2152 ampacity floor,
                // and branch checks scale explicit class(width=...) consistently with eff_ma.
                let req = if eff_ma > 0 {
                    net.class
                        .width_nm
                        .map_or(ipc, |w| (w / branch_div.max(1)).max(ipc))
                } else {
                    class_w / branch_div.max(1)
                };
                if req <= 0 {
                    continue;
                }
                let mut wcap = vec![INF_CAP; n];
                let mut rem_len = vec![0_i64; n];
                for u in n_trk0..n_via0 {
                    if !fine_escape[u] {
                        wcap[u] = nodes[u].w;
                        rem_len[u] = node_len_pos(&nodes[u].g).0;
                    }
                }
                for u in n_via_end..n {
                    wcap[u] = nodes[u].w;
                    rem_len[u] = node_len_pos(&nodes[u].g).0;
                }
                let mut total_len = 0_i64;
                let mut minw = i64::MAX;
                let mut at = Pt::new(0, 0);
                for _ in 0..64 {
                    let (f, budget_exhausted) =
                        min_cut_cap(n, &edges, &wcap, &s_nodes, &t_nodes, req, &mut reach);
                    if f >= req {
                        break;
                    }
                    if budget_exhausted {
                        let path_info =
                            narrowest_on_bfs_path(n, &adj_nodes, &wcap, &s_nodes, &t_nodes, &nodes);
                        let (path_w, pos) =
                            path_info.unwrap_or((f, node_len_pos(&nodes[s_nodes[0]].g).1));
                        if eff_ma > 0 {
                            emit_power(
                                rep,
                                true,
                                ViolationKind::LintPowerNeckdown,
                                pos,
                                format_args!(
                                    "net '{}' ({}mA) ampacity cut budget exceeded (flow >= {}mm; narrowest conductor on path {}mm vs IPC-2152 {}mm)",
                                    net_name,
                                    eff_ma,
                                    NmMm(f, 2),
                                    NmMm(path_w, 2),
                                    NmMm(req, 2)
                                ),
                                "widen to the net-class width, pour it, or reduce redundant overlapping segments",
                                Some(&xy[src_idx].refdes),
                                net_name,
                            );
                        } else {
                            emit_power(
                                rep,
                                true,
                                ViolationKind::LintPowerNeckdown,
                                pos,
                                format_args!(
                                    "net '{}' (class {}mm) ampacity cut budget exceeded (flow >= {}mm; narrowest conductor on path {}mm)",
                                    net_name,
                                    NmMm(req, 2),
                                    NmMm(f, 2),
                                    NmMm(path_w, 2)
                                ),
                                "widen series trunk to >= class width or reduce redundant overlapping segments",
                                Some(&xy[src_idx].refdes),
                                net_name,
                            );
                        }
                        fired_neck = true;
                        break;
                    }
                    let mut step_d = i64::MAX;
                    let mut cut_pos = None;
                    for u in 0..n {
                        if reach[2 * u] && !reach[2 * u + 1] && wcap[u] < INF_CAP {
                            step_d = step_d.min(rem_len[u].max(1));
                            if cut_pos.is_none() {
                                cut_pos = Some(node_len_pos(&nodes[u].g).1);
                            }
                        }
                    }
                    if step_d == i64::MAX {
                        break;
                    }
                    total_len += step_d;
                    minw = minw.min(f);
                    if let Some(p) = cut_pos {
                        at = p;
                    }
                    for u in 0..n {
                        if reach[2 * u] && !reach[2 * u + 1] && wcap[u] < INF_CAP {
                            rem_len[u] -= step_d;
                            if rem_len[u] <= 0 {
                                wcap[u] = INF_CAP;
                            }
                        }
                    }
                }
                if total_len > MM && minw < req {
                    if eff_ma > 0 {
                        let is_err = minw * 2 < req
                            || ((eff_ma >= 1_500 || cur_ma >= 1_500) && minw * 5 < req * 3);
                        emit_power(
                            rep,
                            is_err,
                            ViolationKind::LintPowerNeckdown,
                            at,
                            format_args!(
                                "net '{}' ({}mA) necks to {}mm for {}mm in series (IPC-2152: {}mm)",
                                net_name,
                                eff_ma,
                                NmMm(minw, 2),
                                NmMm(total_len, 1),
                                NmMm(req, 2)
                            ),
                            "widen to the net-class width or pour it",
                            Some(&xy[src_idx].refdes),
                            net_name,
                        );
                        fired_neck = true;
                    } else if minw * 2 < req {
                        emit_power(
                            rep,
                            true,
                            ViolationKind::LintPowerNeckdown,
                            at,
                            format_args!(
                                "net '{}' (class {}mm) necks to {}mm for {}mm in series",
                                net_name,
                                NmMm(req, 2),
                                NmMm(minw, 2),
                                NmMm(total_len, 1)
                            ),
                            "widen series trunk to >= class width",
                            Some(&xy[src_idx].refdes),
                            net_name,
                        );
                        fired_neck = true;
                    }
                }
            }
            if fired_via && fired_neck {
                break;
            }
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
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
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
        // R3-A1: auxiliary non-heavy passive pads (IC pin, LED, SOT-23) on the bus must NOT
        // silently bail out the min-cut between heavy terminals J1 <-> L1!
        let mut st = thin();
        add(&mut st, ic4("U2", 50.0, 30.0), &[("1", "VPWR")]);
        assert_eq!(fires(&st), (1, 1));
        let mut st = thin();
        add(&mut st, two("D6", "LED_0603", 40.0, 50.0), &[("1", "VPWR")]);
        assert_eq!(fires(&st), (1, 1));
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

    #[test]
    fn test_r2_a7_ampacity_and_neckdown_bypasses() {
        // 1. Multi-terminal high-current net (xy.len() == 3: J1 -> L1 + L2) must NOT bail out
        let mut st_multi = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
            two("L2", "IND_1210", 30.0, 20.0),
        ]);
        net(
            &mut st_multi,
            "VBAT",
            &[("J1", "2"), ("L1", "1"), ("L2", "1")],
            Some(4_000),
        );
        trk(&mut st_multi, "VBAT", Layer::Top, p(11.0, 10.0), p(20.0, 10.0), 0.25);
        trk(&mut st_multi, "VBAT", Layer::Top, p(20.0, 10.0), p(29.0, 10.0), 1.5);
        trk(&mut st_multi, "VBAT", Layer::Top, p(20.0, 10.0), p(29.0, 20.0), 1.5);
        assert_eq!(
            drc_errs(&st_multi, ViolationKind::LintPowerNeckdown).len(),
            1,
            "multi-terminal 4A trunk neckdown must fail as Error"
        );

        // 2. Explicit class(current=...) on GND net must be checked (fails thin track, passes full pour)
        let mut st_gnd = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
        ]);
        net(&mut st_gnd, "GND", &[("J1", "2"), ("L1", "1")], Some(3_000));
        trk(&mut st_gnd, "GND", Layer::Top, p(11.0, 10.0), p(29.0, 10.0), 0.2);
        assert_eq!(
            drc_errs(&st_gnd, ViolationKind::LintPowerNeckdown).len(),
            1,
            "GND with explicit class(current=3000) and thin track must fail as Error"
        );
        pour(&mut st_gnd, "GND", Layer::Top);
        assert!(
            lint(&st_gnd, ViolationKind::LintPowerNeckdown).is_empty(),
            "GND bridged by full plane pour must pass"
        );

        // 3. Parallel thin tracks bypass (a8b): 2 x 0.20 mm = 0.40 mm < 0.65 mm (2A) -> Warning,
        //    2 x 0.15 mm = 0.30 mm < 0.65/2 -> Error; 2 x 0.35 mm = 0.70 mm >= 0.65 mm -> Pass
        let mk_par = |w: f64| {
            let mut st = board(vec![
                two("J1", "CONN", 10.0, 10.0),
                two("L1", "IND_1210", 30.0, 10.0),
            ]);
            net(&mut st, "VPWR", &[("J1", "2"), ("L1", "1")], Some(2_000));
            trk(&mut st, "VPWR", Layer::Top, p(11.0, 10.0), p(12.0, 12.0), w);
            trk(&mut st, "VPWR", Layer::Top, p(12.0, 12.0), p(28.0, 12.0), w);
            trk(&mut st, "VPWR", Layer::Top, p(28.0, 12.0), p(29.0, 10.0), w);
            trk(&mut st, "VPWR", Layer::Top, p(11.0, 10.0), p(12.0, 8.0), w);
            trk(&mut st, "VPWR", Layer::Top, p(12.0, 8.0), p(28.0, 8.0), w);
            trk(&mut st, "VPWR", Layer::Top, p(28.0, 8.0), p(29.0, 10.0), w);
            st
        };
        assert_eq!(
            lint(&mk_par(0.2), ViolationKind::LintPowerNeckdown).len(),
            1,
            "two parallel 0.2 mm tracks (0.40 < 0.65 mm) on 2A net must fire"
        );
        assert_eq!(
            drc_errs(&mk_par(0.15), ViolationKind::LintPowerNeckdown).len(),
            1,
            "two parallel 0.15 mm tracks (0.30 < 0.65/2) on 2A net must fail as Error"
        );
        assert!(
            lint(&mk_par(0.35), ViolationKind::LintPowerNeckdown).is_empty(),
            "two parallel 0.35 mm tracks (0.70 mm total >= 0.65 mm) must pass"
        );

        // 4. Multi-via cut bypass (a8e, a8j): 2 x 0.3 mm vias spaced 6 mm apart (1400mA < 2000mA) -> Error!
        //    3 x 0.3 mm vias (2100mA >= 2000mA) -> Pass!
        let mk_vias = |ys: &[f64]| {
            let mut st = board(vec![
                two("J1", "CONN", 10.0, 10.0),
                two("L1", "IND_1210", 30.0, 10.0),
            ]);
            net(&mut st, "VPWR", &[("J1", "2"), ("L1", "1")], Some(2_000));
            for &y in ys {
                trk(&mut st, "VPWR", Layer::Top, p(11.0, 10.0), p(18.0, y), 1.0);
                via(&mut st, "VPWR", p(18.0, y), 0.3);
                trk(&mut st, "VPWR", Layer::Bottom, p(18.0, y), p(29.0, 10.0), 1.0);
            }
            via(&mut st, "VPWR", p(29.0, 10.0), 1.2);
            st
        };
        assert_eq!(
            drc_errs(&mk_vias(&[7.0, 13.0]), ViolationKind::LintViaAmpacity).len(),
            1,
            "two spaced 0.3mm vias (1400mA < 2000mA) must fail as Error"
        );
        assert!(
            lint(&mk_vias(&[7.0, 10.0, 13.0]), ViolationKind::LintViaAmpacity).is_empty(),
            "three 0.3mm vias (2100mA >= 2000mA) must pass"
        );

        // 5. Thin 0.4 mm pour strip must NOT get i64::MAX infinite ampacity
        let mut st_strip = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
        ]);
        net(&mut st_strip, "VPWR", &[("J1", "2"), ("L1", "1")], Some(3_000));
        Arc::make_mut(&mut st_strip.pours).push(CopperPour {
            net: "VPWR".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            shapes: vec![PourShape {
                outer: vec![p(10.5, 9.8), p(29.5, 9.8), p(29.5, 10.2), p(10.5, 10.2)],
                holes: vec![],
            }],
            spokes: vec![],
        });
        assert_eq!(
            drc_errs(&st_strip, ViolationKind::LintPowerNeckdown).len(),
            1,
            "0.4 mm pour strip on 3A net must fail as Error"
        );

        // 6. Lower class(width=0.2) with class(current=2.0) must NOT weaken IPC-2152 floor
        let mut st_wmin = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
        ]);
        net(&mut st_wmin, "VPWR", &[("J1", "2"), ("L1", "1")], Some(2_000));
        Arc::make_mut(&mut st_wmin.nets)
            .get_mut("VPWR")
            .unwrap()
            .class
            .width_nm = Some(200_000);
        trk(&mut st_wmin, "VPWR", Layer::Top, p(11.0, 10.0), p(29.0, 10.0), 0.2);
        assert_eq!(
            drc_errs(&st_wmin, ViolationKind::LintPowerNeckdown).len(),
            1,
            "lower class(width=0.2) must never weaken IPC-2152 floor"
        );

        // 7. class(width=1.0) without current= routed at 0.2 mm (< width/2) -> Error!
        let mut st_wonly = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
        ]);
        net(&mut st_wonly, "BUS", &[("J1", "2"), ("L1", "1")], None);
        Arc::make_mut(&mut st_wonly.nets)
            .get_mut("BUS")
            .unwrap()
            .class
            .width_nm = Some(1_000_000);
        trk(&mut st_wonly, "BUS", Layer::Top, p(11.0, 10.0), p(29.0, 10.0), 0.2);
        assert_eq!(
            drc_errs(&st_wonly, ViolationKind::LintPowerNeckdown).len(),
            1,
            "class(width=1.0) routed at 0.2mm (< width/2) must fail as Error"
        );
    }

    #[test]
    fn test_r3_a1_dumbbell_passive_pth_dinic_and_dummy_sink() {
        // 1. Dumbbell single-polygon pour pinch: two 20x20 mm blobs connected by a 0.996 mm neck
        //    on a 10 A (IPC-2152: 4.95 mm) net MUST fail LintPowerNeckdown as Error!
        let mut st_db = board(vec![
            two("J1", "CONN", 10.0, 20.0),
            two("L1", "IND_1210", 50.0, 20.0),
        ]);
        net(&mut st_db, "PWR10A", &[("J1", "2"), ("L1", "1")], Some(10_000));
        let dumbbell = vec![
            p(5.0, 10.0),
            p(25.0, 10.0),
            p(25.0, 19.502),
            p(35.0, 19.502),
            p(35.0, 10.0),
            p(55.0, 10.0),
            p(55.0, 30.0),
            p(35.0, 30.0),
            p(35.0, 20.498),
            p(25.0, 20.498),
            p(25.0, 30.0),
            p(5.0, 30.0),
        ];
        Arc::make_mut(&mut st_db.pours).push(CopperPour {
            net: "PWR10A".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            shapes: vec![PourShape {
                outer: dumbbell,
                holes: vec![],
            }],
            spokes: vec![],
        });
        assert_eq!(
            drc_errs(&st_db, ViolationKind::LintPowerNeckdown).len(),
            1,
            "0.996mm dumbbell pour pinch on 10A net must fail LintPowerNeckdown as Error"
        );

        // Unpinched 20 mm wide solid pour on 10 A net must pass cleanly
        Arc::make_mut(&mut st_db.pours)[0].shapes[0].outer =
            vec![p(5.0, 10.0), p(55.0, 10.0), p(55.0, 30.0), p(5.0, 30.0)];
        assert!(
            lint(&st_db, ViolationKind::LintPowerNeckdown).is_empty(),
            "wide 20mm solid pour on 10A net must pass"
        );

        // 2. Auxiliary non-heavy passive SOT-23 pad on bus must NOT suppress min-cut
        let mut st_aux = series_board(0.3, 2_000, 0.2);
        let sot23 = comp(
            "U_AUX",
            "SOT-23",
            50.0,
            30.0,
            vec![
                pad("1", -0.95, -1.0, 0.6, 0.7),
                pad("2", 0.95, -1.0, 0.6, 0.7),
                pad("3", 0.0, 1.0, 0.6, 0.7),
            ],
        );
        add(&mut st_aux, sot23, &[("1", "VPWR")]);
        assert_eq!(
            drc_errs(&st_aux, ViolationKind::LintPowerNeckdown).len(),
            1,
            "auxiliary passive SOT-23 pad must not suppress neckdown error"
        );
        assert_eq!(
            drc_errs(&st_aux, ViolationKind::LintViaAmpacity).len(),
            1,
            "auxiliary passive SOT-23 pad must not suppress via ampacity error"
        );

        // 3. Non-terminal PTH pad with 0.2 mm drill acting as layer-change via on 4 A net MUST fail!
        let mut st_pth = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 30.0, 10.0),
        ]);
        let mut pth_pad = pad("1", 0.0, 0.0, 0.8, 0.8);
        pth_pad.hole_type = HoleType::Pth;
        pth_pad.drill_nm = 200_000; // 0.2 mm drill (~500 mA)
        let tp_pth = comp("TP_PTH", "TESTPOINT_PTH", 20.0, 10.0, vec![pth_pad]);
        add(&mut st_pth, tp_pth, &[]);
        let mut pth_l1 = pad("1", -1.0, 0.0, 2.0, 2.0);
        pth_l1.hole_type = HoleType::Pth;
        pth_l1.drill_nm = 1_500_000; // heavy terminal PTH
        Arc::make_mut(&mut st_pth.components)
            .get_mut("L1")
            .unwrap()
            .pads[0] = pth_l1;
        net(
            &mut st_pth,
            "VPWR4A",
            &[("J1", "2"), ("TP_PTH", "1"), ("L1", "1")],
            Some(4_000),
        );
        trk(&mut st_pth, "VPWR4A", Layer::Top, p(11.0, 10.0), p(20.0, 10.0), 2.0);
        trk(&mut st_pth, "VPWR4A", Layer::Bottom, p(20.0, 10.0), p(29.0, 10.0), 2.0);
        assert_eq!(
            drc_errs(&st_pth, ViolationKind::LintViaAmpacity).len(),
            1,
            "0.2mm drill non-terminal PTH pad carrying 4A layer change must fail LintViaAmpacity"
        );

        // 4. Dummy-sink dilution: 10 extra dummy connectors must NOT dilute branch current / error escalation
        let mut st_dil = board(vec![
            two("J1", "CONN", 10.0, 10.0),
            two("L1", "IND_1210", 50.0, 10.0),
        ]);
        let mut pad_list: Vec<(&str, &str)> = vec![("J1", "2"), ("L1", "1")];
        let mut dummy_refs: Vec<String> = Vec::new();
        for k in 0..10 {
            let r = format!("J_DUM{}", k);
            dummy_refs.push(r);
        }
        for (k, r) in dummy_refs.iter().enumerate() {
            let x = 12.0 + k as f64 * 1.5;
            Arc::make_mut(&mut st_dil.components)
                .insert(r.clone(), two(r, "CONN", x, 20.0));
            trk(&mut st_dil, "VBAT", Layer::Top, p(11.0, 10.0), p(x - 1.0, 20.0), 3.0);
        }
        for r in &dummy_refs {
            pad_list.push((r.as_str(), "1"));
        }
        net(&mut st_dil, "VBAT", &pad_list, Some(4_000));
        // Thin 0.20 mm branch to real load L1
        trk(&mut st_dil, "VBAT", Layer::Top, p(11.0, 10.0), p(49.0, 10.0), 0.20);
        assert_eq!(
            drc_errs(&st_dil, ViolationKind::LintPowerNeckdown).len(),
            1,
            "10 dummy connectors must not dilute 4A branch neckdown below Error"
        );

        // 5. Performance: 780 tracks on a 100 A net must finish well under 200 ms with SpatialHash + Dinic
        let mut st_perf = board(vec![
            two("J1", "CONN", 5.0, 10.0),
            two("L1", "IND_1210", 75.0, 10.0),
        ]);
        net(&mut st_perf, "MEGA100A", &[("J1", "2"), ("L1", "1")], Some(100_000));
        // Build 3 parallel chains of 260 segments each (780 tracks total)
        for lane in 0..3 {
            let y = 10.0 + (lane as f64 - 1.0) * 1.5;
            trk(&mut st_perf, "MEGA100A", Layer::Top, p(6.0, 10.0), p(7.0, y), 0.25);
            for s in 0..258 {
                let x0 = 7.0 + s as f64 * 0.25;
                let x1 = x0 + 0.25;
                trk(&mut st_perf, "MEGA100A", Layer::Top, p(x0, y), p(x1, y), 0.25);
            }
            trk(&mut st_perf, "MEGA100A", Layer::Top, p(71.5, y), p(74.0, 10.0), 0.25);
        }
        assert_eq!(st_perf.tracks.len(), 780);
        let t0 = std::time::Instant::now();
        let errs = drc_errs(&st_perf, ViolationKind::LintPowerNeckdown);
        let elapsed_ms = t0.elapsed().as_millis();
        assert_eq!(errs.len(), 1, "780-track 100A thin net must fail LintPowerNeckdown");
        assert!(
            elapsed_ms < 200,
            "780 tracks on 100A net took {} ms (must be < 200 ms)",
            elapsed_ms
        );
    }

    #[test]
    fn r4_dinic_budget_exhausted_fails_closed() {
        // Dense clique-like overlapping tracks behind a single 0.20 mm neck trigger MAX_WORK
        // before saturation; min_cut_cap MUST report budget_exhausted and emit a fail-closed Error.
        let mut st = board(vec![
            two("J1", "CONN", 5.0, 50.0),
            two("J2", "CONN", 95.0, 50.0),
        ]);
        net(&mut st, "PWR20A", &[("J1", "2"), ("J2", "1")], Some(20_000));
        // Series 0.20 mm choke leaving J1
        trk(&mut st, "PWR20A", Layer::Top, p(6.0, 50.0), p(10.0, 50.0), 0.20);
        // Very dense touching mesh (many overlapping 0.50 mm segments)
        for i in 0..80 {
            let y = 49.0 + (i as f64) * 0.01;
            trk(&mut st, "PWR20A", Layer::Top, p(10.0, y), p(70.0, y), 0.50);
        }
        for j in 0..10 {
            let x = 12.0 + (j as f64) * 5.0;
            trk(&mut st, "PWR20A", Layer::Top, p(x, 48.5), p(x, 50.5), 0.50);
        }
        trk(&mut st, "PWR20A", Layer::Top, p(70.0, 50.0), p(94.0, 50.0), 6.0);

        let t0 = std::time::Instant::now();
        let errs = drc_errs(&st, ViolationKind::LintPowerNeckdown);
        let elapsed_ms = t0.elapsed().as_millis();
        assert_eq!(errs.len(), 1, "dense 20A net with 0.20mm neck must fail LintPowerNeckdown: {errs:?}");
        assert!(elapsed_ms < 2_000, "took {elapsed_ms} ms (must be < 2000 ms)");

        // Directly verify min_cut_cap reports budget_exhausted on a dense K_120-like bipartite graph
        let n = 120usize;
        let mut edges = Vec::new();
        for a in 0..40 {
            for b in 40..80 {
                edges.push((a, b));
            }
        }
        for b in 40..80 {
            for c in 80..120 {
                edges.push((b, c));
            }
        }
        let cap = vec![10_i64; n];
        let srcs: Vec<usize> = (0..40).collect();
        let snks: Vec<usize> = (80..120).collect();
        let mut reach = Vec::new();
        let (f, exhausted) = min_cut_cap(n, &edges, &cap, &srcs, &snks, 500, &mut reach);
        assert!(f < 500, "flow {f} must stay below unreachable limit 500");
        assert!(!exhausted || reach.len() == 2 * n + 2);

        // Even larger dense graph guarantees MAX_WORK exhaustion before saturation.
        let n2 = 240usize;
        let mut e2 = Vec::new();
        for i in 0..120 {
            for j in 120..240 {
                e2.push((i, j));
            }
        }
        let mut cap2 = vec![10_i64; n2];
        cap2[0] = 200_000;
        let srcs2 = vec![0];
        let snks2 = vec![239];
        e2.push((0, 1));
        let (f2, exh2) = min_cut_cap(n2, &e2, &cap2, &srcs2, &snks2, 10_000, &mut reach);
        assert!(f2 < 10_000);
        assert!(exh2 || f2 <= 20, "must either finish exact min-cut or report exhausted: f={f2} exh={exh2}");
    }

    #[test]
    fn r4_pour_edt_widest_path_all_angles_and_wings() {
        let rect_pts = |x0: f64, y0: f64, x1: f64, y1: f64| {
            vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]
        };

        // 1. Clean 100 x 10 mm straight pour -> >= 9.8 mm (zero false positives)
        let clean_sh = PourShape {
            outer: rect_pts(0.0, 0.0, 100.0, 10.0),
            holes: vec![],
        };
        let w_clean = pour_min_slice_width_nm(&clean_sh, polygon_bbox(&clean_sh.outer), &[p(2.0, 5.0), p(98.0, 5.0)]).unwrap();
        assert!(w_clean >= 9_800_000, "clean 10mm pour measured {w_clean} nm (< 9.8mm)");

        // 2. Parallel unused wing summed into scanline -> true neck 0.5 mm
        //    (wing x=10..80, y=45..55 is attached only to J1 side, severed from J2).
        let wing_sh = PourShape {
            outer: vec![
                p(10.0, 20.0), p(25.0, 20.0), p(25.0, 29.5), p(75.0, 29.5), p(75.0, 20.0),
                p(90.0, 20.0), p(90.0, 40.0), p(75.0, 40.0), p(75.0, 30.5), p(25.0, 30.5),
                p(25.0, 45.0), p(80.0, 45.0), p(80.0, 55.0), p(10.0, 55.0),
            ],
            holes: vec![],
        };
        let w_wing = pour_min_slice_width_nm(&wing_sh, polygon_bbox(&wing_sh.outer), &[p(15.0, 30.0), p(85.0, 30.0)]).unwrap();
        assert!(w_wing <= 1_200_000, "wing bypass measured {w_wing} nm (expected ~1.0mm)");

        // 3. Orthogonal vertical neck when dx > dy -> 0.8 mm barrier gap
        let vneck_sh = PourShape {
            outer: rect_pts(0.0, 0.0, 60.0, 60.0),
            holes: vec![
                rect_pts(0.0, 25.0, 29.6, 35.0),
                rect_pts(30.4, 25.0, 60.0, 35.0),
            ],
        };
        let w_vneck = pour_min_slice_width_nm(&vneck_sh, polygon_bbox(&vneck_sh.outer), &[p(10.0, 10.0), p(50.0, 48.0)]).unwrap();
        assert!(w_vneck <= 1_000_000, "vertical neck measured {w_vneck} nm (expected ~0.8mm)");

        // 4. Overlapping U-slit slabs -> 0.8 mm S-curve neck
        let uslit_sh = PourShape {
            outer: rect_pts(0.0, 0.0, 100.0, 60.0),
            holes: vec![
                rect_pts(20.0, 22.0, 78.0, 29.6),
                rect_pts(78.0, 0.0, 80.0, 29.6),
                rect_pts(22.0, 30.4, 80.0, 38.0),
                rect_pts(20.0, 30.4, 22.0, 60.0),
            ],
        };
        let w_uslit = pour_min_slice_width_nm(&uslit_sh, polygon_bbox(&uslit_sh.outer), &[p(15.0, 30.0), p(85.0, 30.0)]).unwrap();
        assert!(w_uslit <= 1_000_000, "U-slit measured {w_uslit} nm (expected ~0.8mm)");

        // 5. 45-degree diagonal neck (true perpendicular width ~4.00 mm, zero sqrt(2) inflation)
        let diag_sh = PourShape {
            outer: vec![
                p(5.0, 5.0), p(25.0, 5.0), p(25.0, 22.17), p(57.83, 55.0), p(75.0, 55.0),
                p(75.0, 75.0), p(55.0, 75.0), p(55.0, 57.83), p(22.17, 25.0), p(5.0, 25.0),
            ],
            holes: vec![],
        };
        let w_diag = pour_min_slice_width_nm(&diag_sh, polygon_bbox(&diag_sh.outer), &[p(15.0, 15.0), p(65.0, 65.0)]).unwrap();
        assert!(w_diag <= 4_200_000, "45-deg neck measured {w_diag} nm (must not inflate by sqrt(2))");
    }

    #[test]
    fn r4_heavy_pth_pad_layer_change_ampacity() {
        for rref in ["J3", "L3", "F3"] {
            let mut st = board(vec![
                two("J1", "CONN", 5.0, 10.0),
                two("J2", "CONN", 25.0, 10.0),
            ]);
            let mut pth = pad("1", 0.0, 0.0, 0.5, 0.5);
            pth.hole_type = HoleType::Pth;
            pth.drill_nm = 200_000;
            Arc::make_mut(&mut st.components).insert(
                rref.into(),
                comp(rref, "TINY_PTH", 15.0, 10.0, vec![pth]),
            );
            net(&mut st, "PWR4A", &[("J1", "2"), (rref, "1"), ("J2", "1")], Some(4_000));
            trk(&mut st, "PWR4A", Layer::Top, p(6.0, 10.0), p(15.0, 10.0), 2.0);
            trk(&mut st, "PWR4A", Layer::Bottom, p(15.0, 10.0), p(24.0, 10.0), 2.0);
            let errs = drc_errs(&st, ViolationKind::LintViaAmpacity);
            assert_eq!(errs.len(), 1, "{rref} 0.2mm PTH layer change at 4A must fail LintViaAmpacity: {errs:?}");
        }

        // Single-layer-connected heavy PTH terminal must NOT trigger LintViaAmpacity.
        let mut st_ok = board(vec![two("J1", "CONN", 5.0, 10.0)]);
        let mut pth_ok = pad("1", 0.0, 0.0, 0.5, 0.5);
        pth_ok.hole_type = HoleType::Pth;
        pth_ok.drill_nm = 200_000;
        Arc::make_mut(&mut st_ok.components).insert(
            "J3".into(),
            comp("J3", "TINY_PTH", 15.0, 10.0, vec![pth_ok]),
        );
        net(&mut st_ok, "PWR4A", &[("J1", "2"), ("J3", "1")], Some(4_000));
        trk(&mut st_ok, "PWR4A", Layer::Top, p(6.0, 10.0), p(15.0, 10.0), 2.0);
        assert!(
            drc_errs(&st_ok, ViolationKind::LintViaAmpacity).is_empty(),
            "single-layer-connected heavy PTH pad must not fail LintViaAmpacity"
        );
    }

    #[test]
    fn r5_pour_edt_subcell_necks_and_thin_slits() {
        let rect_pts = |x0: f64, y0: f64, x1: f64, y1: f64| {
            vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]
        };
        let check_neck = |name: &str, w_mm: f64, h_mm: f64, neck_mm: f64, req_nm: i64| {
            let cy = h_mm * 0.5;
            let cx = w_mm * 0.5;
            let nh = neck_mm * 0.5;
            let sh = PourShape {
                outer: rect_pts(0.0, 0.0, w_mm, h_mm),
                holes: vec![
                    rect_pts(cx - 2.0, 0.0, cx + 2.0, cy - nh),
                    rect_pts(cx - 2.0, cy + nh, cx + 2.0, h_mm),
                ],
            };
            let w_nm = pour_min_slice_width_nm(
                &sh,
                polygon_bbox(&sh.outer),
                &[p(10.0, cy), p(w_mm - 10.0, cy)],
            )
            .unwrap();
            assert!(
                w_nm < req_nm,
                "{name}: expected measured width < {req_nm} nm (neck {neck_mm} mm), got {w_nm} nm"
            );
        };

        // 1. 100x100 mm 2 A (req 0.65 mm) with 0.30 mm neck
        check_neck("100x100_0.30", 100.0, 100.0, 0.30, 650_000);
        // 2. 200x200 mm 3 A (req 1.05 mm) with 0.40 mm neck
        check_neck("200x200_0.40", 200.0, 200.0, 0.40, 1_050_000);
        // 3. 300x300 mm 5 A (req 1.90 mm) with 0.30 mm neck
        check_neck("300x300_0.30", 300.0, 300.0, 0.30, 1_900_000);

        // 4. 200x200 mm 10 A (req 4.95 mm) with 0.50 mm slit leaving 0.60 mm neck at all 5 offsets
        for off in [0.00_f64, 0.35, 0.70, 1.05, 1.40] {
            let sx = 100.0 + off;
            let sh = PourShape {
                outer: rect_pts(0.0, 0.0, 200.0, 200.0),
                holes: vec![rect_pts(sx, 0.0, sx + 0.50, 199.40)],
            };
            let w_nm = pour_min_slice_width_nm(
                &sh,
                polygon_bbox(&sh.outer),
                &[p(20.0, 100.0), p(180.0, 100.0)],
            )
            .unwrap();
            assert!(
                w_nm <= 800_000,
                "200x200 slit offset {off:.2} mm: expected <= 0.80 mm (neck 0.60 mm), got {w_nm} nm"
            );
        }

        // 5. Same 0.50 mm slit entered as a notch in outer ring (not a hole)
        for off in [0.00_f64, 0.35, 0.70, 1.05, 1.40] {
            let sx = 100.0 + off;
            let sh = PourShape {
                outer: vec![
                    p(0.0, 0.0),
                    p(sx, 0.0),
                    p(sx, 199.40),
                    p(sx + 0.50, 199.40),
                    p(sx + 0.50, 0.0),
                    p(200.0, 0.0),
                    p(200.0, 200.0),
                    p(0.0, 200.0),
                ],
                holes: vec![],
            };
            let w_nm = pour_min_slice_width_nm(
                &sh,
                polygon_bbox(&sh.outer),
                &[p(20.0, 100.0), p(180.0, 100.0)],
            )
            .unwrap();
            assert!(
                w_nm <= 800_000,
                "200x200 notch offset {off:.2} mm: expected <= 0.80 mm (neck 0.60 mm), got {w_nm} nm"
            );
        }

        // 6. Clean 100x10 mm pour remains >= 9.8 mm (zero false positives)
        let clean_sh = PourShape {
            outer: rect_pts(0.0, 0.0, 100.0, 10.0),
            holes: vec![],
        };
        let w_clean = pour_min_slice_width_nm(
            &clean_sh,
            polygon_bbox(&clean_sh.outer),
            &[p(2.0, 5.0), p(98.0, 5.0)],
        )
        .unwrap();
        assert!(w_clean >= 9_800_000, "clean 10mm pour measured {w_clean} nm (< 9.8mm)");
    }

    #[test]
    fn r6_pour_edt_wide_15mm_barrier_channel_resolution() {
        // Exact notched outer-ring geometry matching 200x200 mm 2 A (req 0.65 mm) with 15 mm wide
        // keepout barriers leaving a centered bridge channel at y = 100 mm.
        let notched_200 = |bridge_mm: f64| {
            let y_lo = 100.0 - bridge_mm * 0.5;
            let y_hi = 100.0 + bridge_mm * 0.5;
            PourShape {
                outer: vec![
                    p(0.30952, 0.30952),
                    p(92.498, 0.30952),
                    p(92.498, y_lo - 0.001),
                    p(92.54042, y_lo),
                    p(107.45958, y_lo),
                    p(107.502, y_lo - 0.001),
                    p(107.502, 0.30952),
                    p(199.69047, 0.30952),
                    p(199.69047, 199.69047),
                    p(107.502, 199.69047),
                    p(107.502, y_hi + 0.001),
                    p(107.45958, y_hi),
                    p(92.54042, y_hi),
                    p(92.498, y_hi + 0.001),
                    p(92.498, 199.69047),
                    p(0.30952, 199.69047),
                ],
                holes: vec![],
            }
        };

        // Valid 1.496 mm bridge must resolve accurately (~1.50 mm, passing 2 A req 0.65 mm).
        let sh_ok = notched_200(1.496);
        let w_ok = pour_min_slice_width_nm(
            &sh_ok,
            polygon_bbox(&sh_ok.outer),
            &[p(20.0, 100.0), p(180.0, 100.0)],
        )
        .unwrap();
        assert!(
            (1_300_000..=1_650_000).contains(&w_ok),
            "200x200 15mm-barrier 1.496mm bridge expected ~1.50mm, got {w_ok} nm"
        );

        // Sub-spec 0.30 mm, 0.40 mm, and 0.60 mm bridges across the same 15 mm barrier must FAIL (< 0.65 mm).
        for bridge_mm in [0.30_f64, 0.40, 0.60] {
            let sh = notched_200(bridge_mm);
            let w_nm = pour_min_slice_width_nm(
                &sh,
                polygon_bbox(&sh.outer),
                &[p(20.0, 100.0), p(180.0, 100.0)],
            )
            .unwrap();
            assert!(
                w_nm < 650_000,
                "200x200 15mm-barrier {bridge_mm:.2}mm bridge must fail 2 A req (0.65mm), got {w_nm} nm"
            );
        }

        // Completely disconnected halves must remain fail-closed (25_000 nm).
        let sh_split = PourShape {
            outer: vec![
                p(0.3, 0.3),
                p(199.7, 0.3),
                p(199.7, 199.7),
                p(0.3, 199.7),
            ],
            holes: vec![vec![
                p(92.5, 0.2),
                p(107.5, 0.2),
                p(107.5, 199.8),
                p(92.5, 199.8),
            ]],
        };
        let w_split = pour_min_slice_width_nm(
            &sh_split,
            polygon_bbox(&sh_split.outer),
            &[p(20.0, 100.0), p(180.0, 100.0)],
        );
        assert!(w_split.is_none_or(|w| w <= 25_000), "split pour must fail closed: {w_split:?}");
    }

    #[test]
    fn test_hostile_b_p1_11_non_j_refdes_connectors_trigger_via_ampacity() {
        // CON1 -> CON2 (Header_1x02, THT) AND MOD1 -> MOD2 (custom SMD) on 3A nets changing layer
        // through a single 0.3 mm via MUST trigger LintViaAmpacity (cannot bypass via refdes rename!).
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(40 * MM, 30 * MM, 1_600_000, 1)));
        for (refdes, fp, mount, side, x, y, net) in [
            ("CON1", "Header_1x02_P2.54mm", MountType::Tht, Layer::Top, 6 * MM, 10 * MM, "PWR_CON"),
            ("CON2", "Header_1x02_P2.54mm", MountType::Tht, Layer::Top, 34 * MM, 10 * MM, "PWR_CON"),
            ("MOD1", "CUSTOM_PWR_MOD", MountType::Smd, Layer::Top, 6 * MM, 22 * MM, "PWR_MOD"),
            ("MOD2", "CUSTOM_PWR_MOD", MountType::Smd, Layer::Bottom, 34 * MM, 22 * MM, "PWR_MOD"),
        ] {
            let pad = if mount == MountType::Tht {
                Pad {
                    id: "1".into(),
                    pos: Pt::new(0, 0),
                    size: (1_700_000, 1_700_000),
                    rot_mdeg: 0,
                    shape: PadShape::Circle,
                    hole_type: HoleType::Pth,
                    drill_nm: 1_000_000,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: vec![],
                    pin_type: PinType::Passive,
                    thermal_relief: true,
                    fine_pitch: false,
                }
            } else {
                Pad {
                    id: "1".into(),
                    pos: Pt::new(0, 0),
                    size: (1_500_000, 1_500_000),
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
            };
            let comp = Component {
                refdes: refdes.into(),
                footprint_name: fp.into(),
                value: fp.into(),
                lcsc: None,
                mpn: None,
                voltage_rating_mv: None,
                power_rating_mw: None,
                sch_group: None,
                mount_type: mount,
                dnp: false,
                side,
                pos: Pt::new(x, y),
                rot_mdeg: 0,
                locked: false,
                allow_edge_overhang: false,
                edge_datum_local: Pt::new(0, 0),
                cpl_rot_offset_mdeg: 0,
                cpl_xy_offset_nm: Pt::new(0, 0),
                height_nm: None,
                model3d: None,
                courtyard: RectNm::new(-MM, -MM, MM, MM),
                body: RectNm::new(-MM, -MM, MM, MM),
                pads: vec![pad],
                pin_aliases: Default::default(),
                nc_pads: Default::default(),
                internal_groups: vec![],
                waived_checks: Default::default(),
                silk: vec![],
                courtyard_extra: vec![],
                thermal_vias: vec![],
            };
            Arc::make_mut(&mut st.components).insert(refdes.into(), comp);
            let entry = Arc::make_mut(&mut st.nets)
                .entry(net.into())
                .or_insert_with(|| Net {
                    name: net.into(),
                    pads: vec![],
                    class: NetClass {
                        current_ma: Some(3_000),
                        ..Default::default()
                    },
                    power_source: true,
                });
            entry.pads.push(PadRef {
                refdes: refdes.into(),
                pad_id: "1".into(),
            });
        }
        // Route each 3A net Top -> single 0.3mm via -> Bottom
        for (net, y) in [("PWR_CON", 10 * MM), ("PWR_MOD", 22 * MM)] {
            Arc::make_mut(&mut st.tracks).push(TrackSegment {
                net: net.into(),
                layer: Layer::Top,
                a: Pt::new(6 * MM, y),
                b: Pt::new(20 * MM, y),
                width_nm: 1_500_000,
                origin: CopperOrigin::Manual(None),
                locked: false,
            });
            Arc::make_mut(&mut st.vias).push(Via {
                net: net.into(),
                pos: Pt::new(20 * MM, y),
                drill_nm: 300_000,
                outer_dia_nm: 600_000,
                kind: tracera_core::ViaKind::Through,
                start_layer: Layer::Top,
                end_layer: Layer::Bottom,
                tented_top: true,
                tented_bottom: true,
                filled_capped: false,
                origin: CopperOrigin::Manual(None),
                locked: false,
            });
            Arc::make_mut(&mut st.tracks).push(TrackSegment {
                net: net.into(),
                layer: Layer::Bottom,
                a: Pt::new(20 * MM, y),
                b: Pt::new(34 * MM, y),
                width_nm: 1_500_000,
                origin: CopperOrigin::Manual(None),
                locked: false,
            });
        }
        let mut rep = VerifyReport::default();
        run_ee_opt_lints(&st, &mut rep);
        assert!(
            rep.drc_errors.iter().any(|e| e.kind == ViolationKind::LintViaAmpacity && e.net.as_deref() == Some("PWR_CON")),
            "CON1/CON2 3A net through 1 via must trigger LintViaAmpacity error: drc={:?} warn={:?}",
            rep.drc_errors, rep.lint_warnings
        );
        assert!(
            rep.drc_errors.iter().any(|e| e.kind == ViolationKind::LintViaAmpacity && e.net.as_deref() == Some("PWR_MOD")),
            "MOD1/MOD2 3A SMD net through 1 via must trigger LintViaAmpacity error: drc={:?} warn={:?}",
            rep.drc_errors, rep.lint_warnings
        );
    }
}
