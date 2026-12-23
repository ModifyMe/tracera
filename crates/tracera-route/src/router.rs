#![allow(
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::type_complexity,
    clippy::field_reassign_with_default
)]
//! 2-Layer Plane-Preserving Hybrid-EDF Weighted A* PathFinder Router (§5.3, v2.1).
//! - Pure-integer `i32` Felzenszwalb-Huttenlocher Euclidean Distance Transform (`div_euclid`,
//!   `DT_INF = 100_000_000`, `0.71s` obstacle capture / `-0.71s` lower bound, bit-identical native & wasm32).
//! - Exact Euclidean `ceil(L2/2) + snap_nm` EDF fast path + `u16` interned net IDs (`0` = no-net sentinel)
//!   + `SpatialHash::query_unsorted` fallback + spatially indexed `static_drills`.
//! - Asymmetric HV net-class clearance, `pad_slot_capsule`, cutouts & concave outlines, `Keepout.block_vias`.
//! - Symmetric Top & Bottom plane via-drop & split-plane heal.
//! - Octilinear 2-segment pad escape + octilinear `>= 90°` DRC-gated path smoother.
//! - Pipeline: route/commit -> `meander::match_diff_pair_lengths` -> `teardrops::materialize_teardrops` -> `pours::materialize_pours`.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};
use std::sync::Arc;

use tracera_core::{
    cross128, dist_sq128, dot128, isqrt128, point_in_polygon, point_to_oriented_roundrect_dist,
    point_to_segment_dist_sq, segment_to_oriented_roundrect_dist, segment_to_segment_dist_sq,
    BoardOutline, BoardState, CopperOrigin, CoreError, HoleType, Keepout, KeepoutShape, Layer,
    OrientedRoundRect, Pt, RectNm, RipWhy, RouteConfig, SpatialHash, TraceRecorder, TrackSegment,
    Via, ViaKind, DEFAULT_CELL_NM, MAX_ASTAR_POPS_GLOBAL, MAX_ASTAR_POPS_PER_PAIR,
    MAX_SPLIT_PLANE_HEAL_ROUNDS, POUR_GUARD_BAND_NM, ROUTER_WATCHDOG_MS,
};

use crate::meander::match_diff_pair_lengths;
use crate::pours::materialize_pours;
use crate::teardrops::materialize_teardrops;

/// Sentinel infinity for pure-integer `i32` squared-cell Felzenszwalb-Huttenlocher DT.
pub(crate) const DT_INF: i32 = 100_000_000;

/// Emergency-only wall-clock safety guard (native builds only; no-op on `wasm32`).
///
/// All normal routing limits (`pair_pop_cap`, `global_pop_limit`, `max_iters`, plane-via drop cap)
/// are strictly deterministic integer work budgets so routing produces identical geometry and
/// trace output across fast, slow, paused, and `wasm32` hosts.
///
/// This guard NEVER causes silent degradation into a partial route: if the generous emergency
/// wall-clock ceiling is ever exceeded on a native build, routing hard-aborts with `Err(CoreError)`.
struct EmergencyWatchdog {
    #[cfg(not(target_arch = "wasm32"))]
    start: std::time::Instant,
    emergency_ms: u64,
}

impl EmergencyWatchdog {
    fn start(requested_timeout_ms: Option<u64>, eff_timeout_ms: u64) -> Self {
        let emergency_ms = emergency_timeout_ms(requested_timeout_ms, eff_timeout_ms);
        Self {
            #[cfg(not(target_arch = "wasm32"))]
            start: std::time::Instant::now(),
            emergency_ms,
        }
    }

    #[inline]
    fn check(&self, stage: &str, total_iters: usize, global_pops: usize) -> Result<(), CoreError> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let elapsed_ms = self.start.elapsed().as_millis() as u64;
            if elapsed_ms >= self.emergency_ms {
                return Err(CoreError::new(format!(
                    "autorouter emergency wall-clock timeout exceeded ({}ms >= {}ms during {}; {} iters, {} pops)",
                    elapsed_ms, self.emergency_ms, stage, total_iters, global_pops
                )));
            }
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = (stage, total_iters, global_pops, self.emergency_ms);
        }
        Ok(())
    }
}

/// Compute the emergency wall-clock hard-abort threshold (ms).
///
/// Normal DSL callers pass `timeout_ms` in `1_000..=600_000` (or `None`), receiving a generous
/// ceiling `max(eff_timeout_ms * 4, 60_000)` ms so busy, slow, or paused machines complete
/// deterministically via pop budgets rather than aborting. Explicit sub-second values (`< 1_000` ms,
/// reachable only from Rust API / unit tests) are honored directly to exercise emergency aborts.
#[inline]
fn emergency_timeout_ms(requested_timeout_ms: Option<u64>, eff_timeout_ms: u64) -> u64 {
    match requested_timeout_ms {
        Some(ms) if ms < 1_000 => ms,
        _ => eff_timeout_ms.saturating_mul(4).max(60_000),
    }
}

/// Deterministic hard pop limit for poured-plane nets (prio 100, routed last): always at least
/// `2 * signal_limit` and at least `signal_limit + 100_000` so exhausted signal budgets never
/// starve locally bounded plane-via drops.
#[inline]
fn plane_hard_pop_limit(signal_limit: usize) -> usize {
    signal_limit
        .saturating_mul(2)
        .max(signal_limit.saturating_add(100_000))
}

/// Deterministic integer pop budgets controlling all normal routing termination.
#[derive(Clone, Copy)]
struct PopBudgets {
    pair_pop_cap: usize,
    global_pop_limit: usize,
    pf_pop_limit: Option<usize>,
    p3_pop_limit: Option<usize>,
    budget_scale_pct: usize,
}

/// Deterministic `u16` net ID interner (`0` = no-net sentinel, NEVER skipped in clearance checks!).
struct NetInterner {
    entries: Vec<(String, u16)>,
    next_id: u16,
}

impl NetInterner {
    fn new() -> Self {
        Self {
            entries: Vec::new(),
            next_id: 1,
        }
    }

    fn intern(&mut self, name: &str) -> u16 {
        if name.is_empty() {
            return 0;
        }
        match self.entries.binary_search_by(|(k, _)| k.as_str().cmp(name)) {
            Ok(i) => self.entries[i].1,
            Err(i) => {
                let id = self.next_id;
                self.next_id = self.next_id.saturating_add(1);
                self.entries.insert(i, (name.to_string(), id));
                id
            }
        }
    }

    fn get(&self, name: &str) -> u16 {
        if name.is_empty() {
            0
        } else {
            self.entries
                .binary_search_by(|(k, _)| k.as_str().cmp(name))
                .map(|i| self.entries[i].1)
                .unwrap_or(0)
        }
    }
}

struct NetSpec {
    net_id: u16,
    full_w: i64,
    neck_w: i64,
    layer_widths: [i64; 8],
    clr: i64,
    edge_clear: i64,
    v_drill: i64,
    v_od: i64,
    is_high_current: bool,
    fine_pads: Vec<(u8, Pt, i64, i64)>,
}

type NetSpecEntry = (String, NetSpec);

fn lookup_net_spec<'a>(specs: &'a [NetSpecEntry], name: &str) -> &'a NetSpec {
    let idx = specs
        .binary_search_by(|(k, _)| k.as_str().cmp(name))
        .expect("net_spec must exist for net");
    &specs[idx].1
}

/// Compute strictly deterministic A* pop budgets scaled by board size AND user-requested
/// `timeout_ms` / `ripup`. Pure integer arithmetic — identical on fast, slow, paused, and `wasm32` hosts.
fn compute_pop_budgets(
    n_components: usize,
    total_pairs: usize,
    max_iters: usize,
    timeout_ms: Option<u64>,
) -> (u64, usize, usize, usize) {
    let scale_pct: usize = if n_components > 40 || total_pairs > 60 {
        (total_pairs * 100 / 60).clamp(125, 200)
    } else {
        100
    };
    let default_timeout_ms = ROUTER_WATCHDOG_MS * scale_pct as u64 / 100;
    let eff_timeout_ms = timeout_ms.unwrap_or(default_timeout_ms);
    let time_scale_pct: usize = if eff_timeout_ms > default_timeout_ms {
        ((eff_timeout_ms * 100) / default_timeout_ms.max(1)).clamp(100, 600) as usize
    } else {
        100
    };
    let ripup_scale_pct: usize = if max_iters > 25 {
        (max_iters * 100 / 25).clamp(100, 200)
    } else {
        100
    };
    let budget_scale_pct = time_scale_pct.max(ripup_scale_pct);
    let base_pair = if total_pairs <= 25 {
        MAX_ASTAR_POPS_PER_PAIR
    } else {
        (MAX_ASTAR_POPS_GLOBAL / total_pairs.min(60)).clamp(20_000, MAX_ASTAR_POPS_PER_PAIR)
    };
    let pair_pop_cap = base_pair * budget_scale_pct / 100;
    let global_pop_limit = MAX_ASTAR_POPS_GLOBAL
        .max(total_pairs * 25_000)
        .min(1_800_000 * scale_pct / 100)
        * budget_scale_pct
        / 100;
    (eff_timeout_ms, pair_pop_cap, global_pop_limit, budget_scale_pct)
}

#[derive(Clone)]
struct StaticObs {
    layer_mask: u8,
    net_id: u16, // 0 = anonymous/no-net sentinel (NEVER skipped!)
    bbox: RectNm,
    kind: StaticObsKind,
    clearance_nm: i64,
}

#[derive(Clone)]
enum StaticObsKind {
    Pad(OrientedRoundRect),
    Circle { center: Pt, r: i64 },
    FixedSeg { a: Pt, b: Pt, half_w: i64 },
}

#[inline]
const fn spans_diel_overlap(a: (u8, u8), b: (u8, u8)) -> bool {
    a.0 < b.1 && b.0 < a.1
}

#[derive(Clone)]
struct StaticDrill {
    p0: Pt,
    p1: Pt,
    dia_nm: i64,
    net_id: u16,
    is_npth: bool,
    is_micro: bool,
    span: (u8, u8),
    layer_mask: u8,
}

#[derive(Clone)]
struct DynSeg {
    layer: Layer,
    net_id: u16,
    a: Pt,
    b: Pt,
    bbox: RectNm,
    half_w: i64,
    clearance_nm: i64,
}

#[derive(Clone)]
struct DynVia {
    net_id: u16,
    via_id: Option<(usize, usize)>,
    pos: Pt,
    r: i64,
    drill_r: i64,
    clearance_nm: i64,
    layer_mask: u8,
    span: (u8, u8),
    is_micro: bool,
}

/// Fast per-layer dense spatial grid indexing `DynSeg` indices for O(1) clearance checks!
struct DynSegGrid {
    ox: i64,
    oy: i64,
    cell: i64,
    cols: usize,
    rows: usize,
    cells: Vec<Vec<Vec<u32>>>,
    segs: Vec<DynSeg>,
}

impl DynSegGrid {
    fn new(bb: RectNm, n_layers: usize) -> Self {
        let cell = 1_500_000_i64; // 1.5 mm cells
        let ox = bb.min_x - cell;
        let oy = bb.min_y - cell;
        let cols = (((bb.width() + 2 * cell) / cell) + 2).clamp(2, 512) as usize;
        let rows = (((bb.height() + 2 * cell) / cell) + 2).clamp(2, 512) as usize;
        let n = cols * rows;
        Self {
            ox,
            oy,
            cell,
            cols,
            rows,
            cells: (0..n_layers).map(|_| vec![Vec::new(); n]).collect(),
            segs: Vec::with_capacity(256),
        }
    }

    fn clear(&mut self) {
        self.segs.clear();
        for layer_cells in &mut self.cells {
            for bucket in layer_cells.iter_mut() {
                bucket.clear();
            }
        }
    }

    fn push(&mut self, seg: DynSeg) {
        let id = self.segs.len() as u32;
        let li = seg.layer.idx();
        let b = seg.bbox.expand(seg.half_w + seg.clearance_nm + 400_000);
        let c0 = ((b.min_x - self.ox).div_euclid(self.cell)).clamp(0, self.cols as i64 - 1) as usize;
        let c1 = ((b.max_x - self.ox).div_euclid(self.cell)).clamp(0, self.cols as i64 - 1) as usize;
        let r0 = ((b.min_y - self.oy).div_euclid(self.cell)).clamp(0, self.rows as i64 - 1) as usize;
        let r1 = ((b.max_y - self.oy).div_euclid(self.cell)).clamp(0, self.rows as i64 - 1) as usize;
        for r in r0..=r1 {
            let off = r * self.cols;
            for c in c0..=c1 {
                self.cells[li][off + c].push(id);
            }
        }
        self.segs.push(seg);
    }

    fn truncate(&mut self, len: usize) {
        if len >= self.segs.len() {
            return;
        }
        for i in len..self.segs.len() {
            let seg = &self.segs[i];
            let li = seg.layer.idx();
            let b = seg.bbox.expand(seg.half_w + seg.clearance_nm + 400_000);
            let c0 = ((b.min_x - self.ox).div_euclid(self.cell)).clamp(0, self.cols as i64 - 1) as usize;
            let c1 = ((b.max_x - self.ox).div_euclid(self.cell)).clamp(0, self.cols as i64 - 1) as usize;
            let r0 = ((b.min_y - self.oy).div_euclid(self.cell)).clamp(0, self.rows as i64 - 1) as usize;
            let r1 = ((b.max_y - self.oy).div_euclid(self.cell)).clamp(0, self.rows as i64 - 1) as usize;
            for r in r0..=r1 {
                let off = r * self.cols;
                for c in c0..=c1 {
                    let bucket = &mut self.cells[li][off + c];
                    while bucket.last().copied().is_some_and(|id| id as usize >= len) {
                        bucket.pop();
                    }
                }
            }
        }
        self.segs.truncate(len);
    }

    /// Exact clearance check against all foreign dynamic segments on `layer`.
    /// Expands query bbox by `half_w + clr + 100_000` so asymmetric HV/wide traces are NEVER missed!
    #[inline]
    fn is_clear(&self, layer: Layer, net_id: u16, a: Pt, b: Pt, half_w: i64, clr: i64) -> bool {
        if self.segs.is_empty() {
            return true;
        }
        let li = layer.idx();
        let min_x = a.x.min(b.x);
        let max_x = a.x.max(b.x);
        let min_y = a.y.min(b.y);
        let max_y = a.y.max(b.y);
        let q_exp = half_w + clr + 100_000;
        let c0 = ((min_x - q_exp - self.ox).div_euclid(self.cell))
            .clamp(0, self.cols as i64 - 1) as usize;
        let c1 = ((max_x + q_exp - self.ox).div_euclid(self.cell))
            .clamp(0, self.cols as i64 - 1) as usize;
        let r0 = ((min_y - q_exp - self.oy).div_euclid(self.cell))
            .clamp(0, self.rows as i64 - 1) as usize;
        let r1 = ((max_y + q_exp - self.oy).div_euclid(self.cell))
            .clamp(0, self.rows as i64 - 1) as usize;
        for r in r0..=r1 {
            let off = r * self.cols;
            for c in c0..=c1 {
                for &id in &self.cells[li][off + c] {
                    let ds = &self.segs[id as usize];
                    if ds.net_id != 0 && ds.net_id == net_id {
                        continue;
                    }
                    let req = half_w + ds.half_w + clr.max(ds.clearance_nm);
                    if ds.bbox.max_x + req < min_x
                        || ds.bbox.min_x - req > max_x
                        || ds.bbox.max_y + req < min_y
                        || ds.bbox.min_y - req > max_y
                    {
                        continue;
                    }
                    if segment_to_segment_dist_sq(a, b, ds.a, ds.b) < (req as i128) * (req as i128)
                    {
                        return false;
                    }
                }
            }
        }
        true
    }
}

#[derive(Clone, Copy)]
struct PadTerminal {
    pos: Pt,
    rect: OrientedRoundRect,
    layer_mask: u8,
    fine_pitch: bool,
    thermal_relief: bool,
    pad_w: i64,
    pad_h: i64,
    /// Fine-pitch fanout axis: unit H/V step pointing away from the component centre along the
    /// pad's long axis (`(0,0)` = no necked off-grid escape), and the pad half-length on it.
    out_dir: Pt,
    out_half: i64,
    /// Deterministic component index (`u32::MAX` for synthetic via/escaped terminals).
    comp_id: u32,
}

/// Fine-pitch flags per pad: `pad.fine_pitch` or nearest same-component copper SMD sibling at
/// `<= 0.70 mm` centre pitch (decompiled / custom footprints often lack the explicit flag).
#[inline(never)]
fn comp_fine_flags(comp: &tracera_core::Component) -> Vec<bool> {
    let lim2 = 700_000_i128 * 700_000_i128;
    let smd = |p: &tracera_core::Pad| p.has_copper() && p.hole_type == HoleType::None;
    comp.pads
        .iter()
        .enumerate()
        .map(|(i, a)| {
            a.fine_pitch
                || (smd(a)
                    && comp.pads.iter().enumerate().any(|(j, b)| {
                        j != i && smd(b) && dist_sq128(a.pos, b.pos) <= lim2
                    }))
        })
        .collect()
}

/// Dense single-row connector (FPC / FFC / board-to-board): >= 8 identical SMD pads on one local
/// axis at a uniform pitch <= 0.65 mm plus at most 4 other (mounting) pads. Returns each row
/// pad's routing rank along the connector axis, starting at the row end FARTHEST from the
/// centroid of the bus's far-end pads, so the bus is routed monotonically pin by pin (best of
/// outer-first / nearest-end-first / farthest-end-first on reversed, 90-degree-turn and 24-pin
/// DVP test buses); empty for every other part (QFN / SSOP / USB-C rows do not qualify).
fn dense_row_ranks(state: &BoardState, comp: &tracera_core::Component) -> Vec<Option<u32>> {
    let pads = &comp.pads;
    let smd = |p: &tracera_core::Pad| p.has_copper() && p.hole_type == HoleType::None;
    for axis in 0..2 {
        let key = |p: &tracera_core::Pad| (if axis == 0 { p.pos.y } else { p.pos.x }, p.size);
        let along = |p: &tracera_core::Pad| if axis == 0 { p.pos.x } else { p.pos.y };
        let Some(best) = pads
            .iter()
            .filter(|p| smd(p))
            .max_by_key(|p| pads.iter().filter(|q| smd(q) && key(q) == key(p)).count())
        else {
            return Vec::new();
        };
        let k = key(best);
        let mut row: Vec<(i64, usize)> =
            (0..pads.len()).filter(|&i| smd(&pads[i]) && key(&pads[i]) == k).map(|i| (along(&pads[i]), i)).collect();
        if row.len() < 8 || pads.len() - row.len() > 4 {
            continue;
        }
        tracera_core::compact_sort(&mut row);
        let n = row.len();
        let pitch = row[1].0 - row[0].0;
        if !(1..=650_000).contains(&pitch) || row.windows(2).any(|w| (w[1].0 - w[0].0 - pitch).abs() > 1_000) {
            continue;
        }
        // Centroid of the bus nets' pads on other parts.
        let (mut sx, mut sy, mut cnt) = (0i128, 0i128, 0i128);
        for &(_, i) in &row {
            let Some(net) = state.pad_net(&comp.refdes, &pads[i].id).and_then(|n| state.nets.get(n)) else {
                continue;
            };
            for pr in net.pads.iter().filter(|pr| pr.refdes != comp.refdes) {
                if let Some((_, _, q)) = state.resolve_pad(pr) {
                    (sx, sy, cnt) = (sx + q.x as i128, sy + q.y as i128, cnt + 1);
                }
            }
        }
        let c = Pt::new((sx / cnt.max(1)) as i64, (sy / cnt.max(1)) as i64);
        let end = |r: usize| dist_sq128(comp.pad_world_pos(&pads[row[r].1]), c);
        let flip = cnt > 0 && end(n - 1) > end(0);
        let mut out = vec![None; pads.len()];
        for (r, &(_, i)) in row.iter().enumerate() {
            out[i] = Some(if flip { n - 1 - r } else { r } as u32);
        }
        return out;
    }
    Vec::new()
}

/// Outward H/V fanout axis of a fine-pitch pad (see `PadTerminal::out_dir`), pointing away
/// from the component's pad-bbox centre `comp_pos`.
fn pad_out_dir(comp_pos: Pt, rect: &OrientedRoundRect, fine: bool) -> (Pt, i64) {
    if !fine {
        return (Pt::new(0, 0), 0);
    }
    let (ax, half) = if rect.half_w >= rect.half_h {
        (rect.axis_x, rect.half_w)
    } else {
        (rect.axis_y, rect.half_h)
    };
    let tol = 1_i64 << 10;
    let dir = if ax.y.abs() < tol {
        Pt::new(ax.x.signum(), 0)
    } else if ax.x.abs() < tol {
        Pt::new(0, ax.y.signum())
    } else {
        return (Pt::new(0, 0), 0);
    };
    let dot = (rect.center.x - comp_pos.x) * dir.x + (rect.center.y - comp_pos.y) * dir.y;
    match dot.signum() {
        1 => (dir, half),
        -1 => (Pt::new(-dir.x, -dir.y), half),
        _ => (Pt::new(0, 0), 0),
    }
}

struct Scratch {
    cand: Vec<u32>,
    ep_buf: Vec<u32>,
    ep: u32,
    drill_cand: Vec<u32>,
    drill_ep_buf: Vec<u32>,
    drill_ep: u32,
}

impl Scratch {
    fn new() -> Self {
        Self {
            cand: Vec::with_capacity(32),
            ep_buf: Vec::new(),
            ep: 0,
            drill_cand: Vec::with_capacity(16),
            drill_ep_buf: Vec::new(),
            drill_ep: 0,
        }
    }
}

/// Exact even-odd scanline equivalent of `point_in_polygon` for one grid row (`px = ox + x*step`):
/// edge crossing `px < x_int` <=> `px < ceil(x_int)` for integer `px`, so each active edge yields one
/// integer threshold. Points exactly on an edge may differ from `point_in_polygon`'s boundary rule;
/// callers block the edge-clearance band around every edge anyway.
#[inline(never)]
fn row_inside_mask(poly: &[Pt], py: i64, ox: i64, step: i64, row: &mut [bool], ts: &mut Vec<i64>) {
    ts.clear();
    let n = poly.len();
    if n >= 3 {
        for i in 0..n {
            let (a, b) = (poly[i], poly[(i + 1) % n]);
            if (a.y > py) != (b.y > py) {
                let mut num = ((py - a.y) as i128) * ((b.x - a.x) as i128);
                let mut den = (b.y - a.y) as i128;
                if den < 0 {
                    num = -num;
                    den = -den;
                }
                let c = a.x as i128 - (-num).div_euclid(den);
                ts.push(c.clamp(i64::MIN as i128, i64::MAX as i128) as i64);
            }
        }
    }
    tracera_core::compact_sort(ts);
    let mut k = 0usize;
    for (x, cell) in row.iter_mut().enumerate() {
        let px = ox + (x as i64) * step;
        while k < ts.len() && ts[k] <= px {
            k += 1;
        }
        *cell = (ts.len() - k) % 2 == 1;
    }
}

struct RouteGrid {
    ox: i64,
    oy: i64,
    step: i64,
    cols: usize,
    rows: usize,
    n_layers: usize,
    edf: Vec<Vec<i32>>,
    history: Vec<Vec<u32>>,
    /// Lazily allocated PathFinder occupancy counters (empty in Phase 1 — zero 2L overhead!).
    occ: Vec<Vec<u16>>,
    epoch: Vec<Vec<u32>>,
    g_cost: Vec<Vec<u32>>,
    parent: Vec<Vec<u32>>,
    /// O(1) target hit lookup (replaces BTreeSet in A* inner loop!).
    target_epoch: Vec<Vec<u32>>,
    cur_epoch: u32,
    cur_target_epoch: u32,
}

impl RouteGrid {
    fn new(board_bb: RectNm, step: i64, n_layers: usize) -> Self {
        let ox = board_bb.min_x;
        let oy = board_bb.min_y;
        let cols = ((board_bb.width() / step) + 1).clamp(4, 2001) as usize;
        let rows = ((board_bb.height() / step) + 1).clamp(4, 2001) as usize;
        let n = cols * rows;
        Self {
            ox,
            oy,
            step,
            cols,
            rows,
            n_layers,
            edf: (0..n_layers).map(|_| vec![i32::MAX / 2; n]).collect(),
            history: (0..n_layers).map(|_| vec![0u32; n]).collect(),
            occ: Vec::new(),
            epoch: (0..n_layers).map(|_| vec![0u32; n]).collect(),
            g_cost: (0..n_layers).map(|_| vec![u32::MAX; n]).collect(),
            parent: (0..n_layers).map(|_| vec![u32::MAX; n]).collect(),
            target_epoch: (0..n_layers).map(|_| vec![0u32; n]).collect(),
            cur_epoch: 0,
            cur_target_epoch: 0,
        }
    }

    fn ensure_occ(&mut self) {
        if self.occ.is_empty() {
            let n = self.cols * self.rows;
            self.occ = (0..self.n_layers).map(|_| vec![0u16; n]).collect();
        } else {
            for layer_occ in &mut self.occ {
                layer_occ.fill(0);
            }
        }
    }

    #[inline]
    fn idx(&self, x: usize, y: usize) -> usize {
        y * self.cols + x
    }

    #[inline]
    fn cell_pt(&self, x: usize, y: usize) -> Pt {
        Pt::new(self.ox + (x as i64) * self.step, self.oy + (y as i64) * self.step)
    }

    /// Pure-integer nearest grid cell via `div_euclid` (zero float rounding drift across platforms).
    #[inline]
    fn pt_to_cell(&self, p: Pt) -> (isize, isize) {
        let half = self.step / 2;
        let cx = (p.x - self.ox + half).div_euclid(self.step) as isize;
        let cy = (p.y - self.oy + half).div_euclid(self.step) as isize;
        (cx, cy)
    }

    fn next_epoch(&mut self) -> u32 {
        self.cur_epoch = self.cur_epoch.wrapping_add(1);
        if self.cur_epoch == 0 {
            for layer_ep in &mut self.epoch {
                layer_ep.fill(0);
            }
            self.cur_epoch = 1;
        }
        self.cur_epoch
    }

    fn next_target_epoch(&mut self) -> u32 {
        self.cur_target_epoch = self.cur_target_epoch.wrapping_add(1);
        if self.cur_target_epoch == 0 {
            for layer_te in &mut self.target_epoch {
                layer_te.fill(0);
            }
            self.cur_target_epoch = 1;
        }
        self.cur_target_epoch
    }

    /// Pure-integer `i32` Felzenszwalb-Huttenlocher O(N) exact squared Euclidean distance transform per layer.
    /// Bakes concave `outline.outer`, `outline.cutouts`, `edge_clear + pad_nm` along all outer/cutout edges,
    /// and all static obstacles inflated by `extra_clear_nm + pad_nm` (`pad_nm = ceil(0.71 * step)`).
    fn build_static_edf(
        &mut self,
        static_obs: &[StaticObs],
        outline: &BoardOutline,
        edge_clear_nm: i64,
        min_clearance_nm: i64,
        is_simple_rect: bool,
    ) {
        let cols = self.cols;
        let rows = self.rows;
        let step = self.step;
        let pad_nm = (step * 71 + 99) / 100; // > 0.7071 * step

        // Precompute outline/cutout base blocked mask shared by both layers
        let mut base_blocked = vec![false; cols * rows];
        if is_simple_rect {
            let edge_band = edge_clear_nm + pad_nm;
            let edge_cells = ((edge_band + step - 1) / step).max(1) as usize;
            for y in 0..rows {
                for x in 0..cols {
                    if x < edge_cells
                        || y < edge_cells
                        || x + edge_cells >= cols
                        || y + edge_cells >= rows
                    {
                        base_blocked[y * cols + x] = true;
                    }
                }
            }
        } else if outline.cutouts.is_empty() && outline.corner_radius_nm > 0 {
            // Fast exact rounded-rectangle mask: only the 4 corner squares need point_in_polygon!
            let board_bb = outline.bbox();
            let band = edge_clear_nm + pad_nm;
            let edge_cells = ((band + step - 1) / step).max(1) as usize;
            let cr = outline.corner_radius_nm + band;
            for y in 0..rows {
                let off = y * cols;
                let py = self.oy + (y as i64) * step;
                let y_in_corner = py < board_bb.min_y + cr || py > board_bb.max_y - cr;
                if y < edge_cells || y + edge_cells >= rows {
                    for x in 0..cols {
                        base_blocked[off + x] = true;
                    }
                    continue;
                }
                for x in 0..edge_cells.min(cols) {
                    base_blocked[off + x] = true;
                }
                for x in cols.saturating_sub(edge_cells)..cols {
                    base_blocked[off + x] = true;
                }
                if y_in_corner {
                    for x in edge_cells..cols.saturating_sub(edge_cells) {
                        let px = self.ox + (x as i64) * step;
                        if (px < board_bb.min_x + cr || px > board_bb.max_x - cr)
                            && !point_in_polygon(Pt::new(px, py), &outline.outer)
                        {
                            base_blocked[off + x] = true;
                        }
                    }
                }
            }
            let band2 = (band as i128) * (band as i128);
            let n = outline.outer.len();
            for i in 0..n {
                let ea = outline.outer[i];
                let eb = outline.outer[(i + 1) % n];
                let b = RectNm::new(
                    ea.x.min(eb.x) - band,
                    ea.y.min(eb.y) - band,
                    ea.x.max(eb.x) + band,
                    ea.y.max(eb.y) + band,
                );
                let x0 = ((b.min_x - self.ox).div_euclid(step)).max(0) as usize;
                let x1 = ((b.max_x - self.ox).div_euclid(step)).min(cols as i64 - 1);
                let y0 = ((b.min_y - self.oy).div_euclid(step)).max(0) as usize;
                let y1 = ((b.max_y - self.oy).div_euclid(step)).min(rows as i64 - 1);
                if x1 < x0 as i64 || y1 < y0 as i64 {
                    continue;
                }
                for y in y0..=(y1 as usize) {
                    let off = y * cols;
                    for x in x0..=(x1 as usize) {
                        if !base_blocked[off + x]
                            && point_to_segment_dist_sq(self.cell_pt(x, y), ea, eb) <= band2
                        {
                            base_blocked[off + x] = true;
                        }
                    }
                }
            }
        } else {
            // Concave outer polygon + cutouts containment: exact per-row even-odd scanline
            // (O(rows x edges + cells) instead of an O(edges) point_in_polygon per cell, which made
            // X-frame / irregular outlines at grid 0.125 scan mostly-empty bounding boxes slowly).
            let mut ts: Vec<i64> = Vec::new();
            let mut row_in = vec![false; cols];
            let mut row_cut = vec![false; cols];
            for y in 0..rows {
                let off = y * cols;
                let py = self.oy + (y as i64) * step;
                row_inside_mask(&outline.outer, py, self.ox, step, &mut row_in, &mut ts);
                for x in 0..cols {
                    if !row_in[x] {
                        base_blocked[off + x] = true;
                    }
                }
                for c in &outline.cutouts {
                    row_inside_mask(c, py, self.ox, step, &mut row_cut, &mut ts);
                    for x in 0..cols {
                        if row_cut[x] {
                            base_blocked[off + x] = true;
                        }
                    }
                }
            }
            // Bake edge_clear + pad_nm along all outer & cutout edges
            let band = edge_clear_nm + pad_nm;
            let band2 = (band as i128) * (band as i128);
            let mut mark_ring = |ring: &[Pt]| {
                let n = ring.len();
                if n < 3 {
                    return;
                }
                for i in 0..n {
                    let ea = ring[i];
                    let eb = ring[(i + 1) % n];
                    let b = RectNm::new(
                        ea.x.min(eb.x) - band,
                        ea.y.min(eb.y) - band,
                        ea.x.max(eb.x) + band,
                        ea.y.max(eb.y) + band,
                    );
                    let x0 = ((b.min_x - self.ox).div_euclid(step)).max(0) as usize;
                    let x1 = ((b.max_x - self.ox).div_euclid(step)).min(cols as i64 - 1);
                    let y0 = ((b.min_y - self.oy).div_euclid(step)).max(0) as usize;
                    let y1 = ((b.max_y - self.oy).div_euclid(step)).min(rows as i64 - 1);
                    if x1 < x0 as i64 || y1 < y0 as i64 {
                        continue;
                    }
                    for y in y0..=(y1 as usize) {
                        let off = y * cols;
                        for x in x0..=(x1 as usize) {
                            if !base_blocked[off + x]
                                && point_to_segment_dist_sq(self.cell_pt(x, y), ea, eb) <= band2
                            {
                                base_blocked[off + x] = true;
                            }
                        }
                    }
                }
            };
            mark_ring(&outline.outer);
            for cut in &outline.cutouts {
                mark_ring(cut);
            }
        }

        let max_dim = cols.max(rows);
        let mut v = vec![0usize; max_dim];
        let mut z = vec![0i32; max_dim + 1];
        let mut tmp = vec![0i32; max_dim];
        let mut out = vec![0i32; max_dim];
        let mut f = vec![0i32; cols * rows];

        for li in 0..self.n_layers {
            let bit = 1u8 << li;
            let mut blocked = base_blocked.clone();

            for ob in static_obs {
                if ob.layer_mask & bit == 0 {
                    continue;
                }
                let extra = (ob.clearance_nm - min_clearance_nm).max(0);
                let inflate = extra + pad_nm;
                let b = ob.bbox.expand(inflate);
                let x0 = ((b.min_x - self.ox).div_euclid(step)).max(0) as usize;
                let x1 = ((b.max_x - self.ox).div_euclid(step)).min(cols as i64 - 1);
                let y0 = ((b.min_y - self.oy).div_euclid(step)).max(0) as usize;
                let y1 = ((b.max_y - self.oy).div_euclid(step)).min(rows as i64 - 1);
                if x1 < x0 as i64 || y1 < y0 as i64 {
                    continue;
                }
                for y in y0..=(y1 as usize) {
                    let off = y * cols;
                    for x in x0..=(x1 as usize) {
                        if !blocked[off + x]
                            && static_obs_point_dist(self.cell_pt(x, y), ob) <= inflate
                        {
                            blocked[off + x] = true;
                        }
                    }
                }
            }

            for i in 0..(cols * rows) {
                f[i] = if blocked[i] { 0 } else { DT_INF };
            }

            for y in 0..rows {
                let off = y * cols;
                tmp[..cols].copy_from_slice(&f[off..off + cols]);
                dt_1d_i32(&tmp[..cols], &mut out[..cols], &mut v, &mut z);
                f[off..off + cols].copy_from_slice(&out[..cols]);
            }
            let step_sq = (step as i128) * (step as i128);
            for x in 0..cols {
                for y in 0..rows {
                    tmp[y] = f[y * cols + x];
                }
                dt_1d_i32(&tmp[..rows], &mut out[..rows], &mut v, &mut z);
                for y in 0..rows {
                    let raw_nm = if out[y] >= DT_INF {
                        i32::MAX as i64
                    } else {
                        isqrt128((out[y] as i128) * step_sq)
                    };
                    self.edf[li][y * cols + x] =
                        (raw_nm - pad_nm).max(0).min(i32::MAX as i64) as i32;
                }
            }
        }
    }
}

/// Pure-integer `i32` 1D Felzenszwalb-Huttenlocher exact squared Euclidean distance transform.
/// Uses `num.div_euclid(den)` (mandatory for negative numerators!), `DT_INF = 100_000_000`,
/// all-`DT_INF` guard, `s <= z[k]` pop, and `z[k_idx + 1] < q` scan.
pub(crate) fn dt_1d_i32(f: &[i32], d: &mut [i32], v: &mut [usize], z: &mut [i32]) {
    let n = f.len();
    if n == 0 {
        return;
    }
    let Some(first) = f.iter().position(|&val| val < DT_INF) else {
        d.fill(DT_INF);
        return;
    };
    let mut k = 0usize;
    v[0] = first;
    z[0] = i32::MIN;
    z[1] = i32::MAX;
    for q in (first + 1)..n {
        if f[q] >= DT_INF {
            continue;
        }
        loop {
            let vk = v[k];
            let fq = f[q] as i64;
            let fvk = f[vk] as i64;
            let q64 = q as i64;
            let vk64 = vk as i64;
            let num = (fq + q64 * q64) - (fvk + vk64 * vk64);
            let den = 2 * (q64 - vk64);
            let s = num
                .div_euclid(den)
                .clamp(i32::MIN as i64 + 1, i32::MAX as i64 - 1) as i32;
            if s <= z[k] {
                if k == 0 {
                    v[0] = q;
                    z[0] = i32::MIN;
                    z[1] = i32::MAX;
                    break;
                }
                k -= 1;
            } else {
                k += 1;
                v[k] = q;
                z[k] = s;
                z[k + 1] = i32::MAX;
                break;
            }
        }
    }
    let mut k_idx = 0usize;
    for q in 0..n {
        while z[k_idx + 1] < q as i32 {
            k_idx += 1;
        }
        let vk = v[k_idx];
        let diff = (q as i64) - (vk as i64);
        let val = diff * diff + (f[vk] as i64);
        d[q] = val.min(DT_INF as i64) as i32;
    }
}

#[inline]
fn static_obs_point_dist(p: Pt, ob: &StaticObs) -> i64 {
    match &ob.kind {
        StaticObsKind::Pad(rect) => point_to_oriented_roundrect_dist(p, rect),
        StaticObsKind::Circle { center, r } => (isqrt128(dist_sq128(p, *center)) - r).max(0),
        StaticObsKind::FixedSeg { a, b, half_w } => {
            (isqrt128(point_to_segment_dist_sq(p, *a, *b)) - half_w).max(0)
        }
    }
}

#[inline]
fn static_obs_seg_dist(a: Pt, b: Pt, ob: &StaticObs) -> i64 {
    match &ob.kind {
        StaticObsKind::Pad(rect) => segment_to_oriented_roundrect_dist(a, b, rect),
        StaticObsKind::Circle { center, r } => {
            (isqrt128(point_to_segment_dist_sq(*center, a, b)) - r).max(0)
        }
        StaticObsKind::FixedSeg {
            a: sa,
            b: sb,
            half_w,
        } => (isqrt128(segment_to_segment_dist_sq(a, b, *sa, *sb)) - half_w).max(0),
    }
}

#[inline]
fn is_octilinear(a: Pt, b: Pt) -> bool {
    let dx = (b.x - a.x).abs();
    let dy = (b.y - a.y).abs();
    dx == 0 || dy == 0 || dx == dy
}

/// Emit a clean 1- or 2-segment octilinear escape (H/V + 45° miter) from `a` to `b`,
/// falling back to a straight segment ONLY if both miters are blocked.
#[allow(clippy::too_many_arguments)]
fn emit_octilinear_escape(
    grid: &RouteGrid,
    ctx: &RouteCtx<'_>,
    layer: Layer,
    a: Pt,
    b: Pt,
    width: i64,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
    negotiate: bool,
    out: &mut Vec<TrackSegment>,
) {
    if a == b {
        return;
    }
    let make_seg = |p0: Pt, p1: Pt| TrackSegment {
        layer,
        a: p0,
        b: p1,
        width_nm: width,
        net: ctx.net.to_string(),
        origin: CopperOrigin::Auto,
        locked: false,
    };
    if is_octilinear(a, b) {
        out.push(make_seg(a, b));
        return;
    }
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let m = dx.abs().min(dy.abs());
    let sx = dx.signum();
    let sy = dy.signum();
    // Try H/V first then 45° (mid2), then 45° first then H/V (mid1)
    let mid2 = Pt::new(b.x - sx * m, b.y - sy * m);
    let mid1 = Pt::new(a.x + sx * m, a.y + sy * m);
    for mid in [mid2, mid1] {
        if mid != a
            && mid != b
            && ctx.seg_is_clear_mode(grid, layer, a, mid, width, dyn_grid, dyn_vias, scratch, negotiate)
            && ctx.seg_is_clear_mode(grid, layer, mid, b, width, dyn_grid, dyn_vias, scratch, negotiate)
        {
            out.push(make_seg(a, mid));
            out.push(make_seg(mid, b));
            return;
        }
    }
    // Straight fallback only if both octilinear miters are blocked
    out.push(make_seg(a, b));
}

struct NetRoute {
    tracks: Vec<TrackSegment>,
    vias: Vec<Via>,
    occ_cells: Vec<(usize, usize)>,
    ok: bool,
}

impl NetRoute {
    fn empty() -> Self {
        Self {
            tracks: Vec::new(),
            vias: Vec::new(),
            occ_cells: Vec::new(),
            ok: false,
        }
    }
}

struct ExistingNetSeed {
    term_comp: Vec<usize>,
    term_on_plane: Vec<bool>,
    track_comps: Vec<(usize, usize)>,
    via_comps: Vec<(usize, usize)>,
}

/// Seed pad/track/via/pour connectivity from surviving copper on `net` so already-connected
/// subsets are never re-routed or duplicated (incremental / locked / manual copper).
#[inline(never)]
fn seed_existing_connectivity(
    net: &str,
    terms: &[PadTerminal],
    plane_mask: u8,
    n_layers: usize,
    existing_tracks: &[TrackSegment],
    existing_vias: &[Via],
    existing_pours: &[tracera_core::CopperPour],
) -> Option<ExistingNetSeed> {
    let t_idxs: Vec<usize> = existing_tracks
        .iter()
        .enumerate()
        .filter(|(_, t)| t.net == net)
        .map(|(i, _)| i)
        .collect();
    let v_idxs: Vec<usize> = existing_vias
        .iter()
        .enumerate()
        .filter(|(_, v)| v.net == net)
        .map(|(i, _)| i)
        .collect();
    let p_idxs: Vec<(Layer, usize, usize)> = existing_pours
        .iter()
        .enumerate()
        .filter(|(_, p)| p.net == net)
        .flat_map(|(pi, p)| (0..p.shapes.len()).map(move |si| (p.layer, pi, si)))
        .collect();
    if t_idxs.is_empty() && v_idxs.is_empty() && p_idxs.is_empty() {
        return None;
    }
    let nt = terms.len();
    let ns = t_idxs.len();
    let nv = v_idxs.len();
    let np = p_idxs.len();
    let total = nt + ns + nv + np;
    let mut par: Vec<usize> = (0..total).collect();
    fn find(par: &mut [usize], mut x: usize) -> usize {
        while par[x] != x {
            par[x] = par[par[x]];
            x = par[x];
        }
        x
    }
    fn unite(par: &mut [usize], a: usize, b: usize) {
        let ra = find(par, a);
        let rb = find(par, b);
        if ra != rb {
            if ra < rb {
                par[rb] = ra;
            } else {
                par[ra] = rb;
            }
        }
    }
    let lc = n_layers as u8;
    let off_s = nt;
    let off_v = nt + ns;
    let off_p = nt + ns + nv;

    for (si, &ti_trk) in t_idxs.iter().enumerate() {
        let s = &existing_tracks[ti_trk];
        let sbit = 1u8 << s.layer.idx();
        let shw = s.width_nm / 2;
        for (pi, term) in terms.iter().enumerate() {
            if (term.layer_mask & sbit) != 0
                && segment_to_oriented_roundrect_dist(s.a, s.b, &term.rect) < shw
            {
                unite(&mut par, pi, off_s + si);
            }
        }
        for (sj, &tj_trk) in t_idxs[(si + 1)..].iter().enumerate() {
            let s2 = &existing_tracks[tj_trk];
            if s.layer == s2.layer {
                let r = shw + s2.width_nm / 2;
                if segment_to_segment_dist_sq(s.a, s.b, s2.a, s2.b) < (r as i128) * (r as i128) {
                    unite(&mut par, off_s + si, off_s + si + 1 + sj);
                }
            }
        }
    }
    for (vi, &v_idx) in v_idxs.iter().enumerate() {
        let v = &existing_vias[v_idx];
        let vm = v.layer_mask(lc);
        let vr = v.outer_dia_nm / 2;
        for (pi, term) in terms.iter().enumerate() {
            if (term.layer_mask & vm) != 0
                && point_to_oriented_roundrect_dist(v.pos, &term.rect) < vr
            {
                unite(&mut par, pi, off_v + vi);
            }
        }
        for (si, &ti_trk) in t_idxs.iter().enumerate() {
            let s = &existing_tracks[ti_trk];
            if v.spans_layer(s.layer, lc) {
                let r = vr + s.width_nm / 2;
                if point_to_segment_dist_sq(v.pos, s.a, s.b) < (r as i128) * (r as i128) {
                    unite(&mut par, off_s + si, off_v + vi);
                }
            }
        }
        for (vj, &v2_idx) in v_idxs[(vi + 1)..].iter().enumerate() {
            let v2 = &existing_vias[v2_idx];
            if (vm & v2.layer_mask(lc)) != 0 {
                let r = vr + v2.outer_dia_nm / 2;
                if dist_sq128(v.pos, v2.pos) < (r as i128) * (r as i128) {
                    unite(&mut par, off_v + vi, off_v + vi + 1 + vj);
                }
            }
        }
    }
    for (pk, &(pl, pi, si)) in p_idxs.iter().enumerate() {
        let shape = &existing_pours[pi].shapes[si];
        let pbit = 1u8 << pl.idx();
        for (ti, term) in terms.iter().enumerate() {
            if (term.layer_mask & pbit) != 0 && crate::pours::point_in_pour_shape(term.pos, shape) {
                unite(&mut par, ti, off_p + pk);
            }
        }
        for sp in &existing_pours[pi].spokes {
            if sp.layer != pl
                || !(crate::pours::point_in_pour_shape(sp.a, shape)
                    || crate::pours::point_in_pour_shape(sp.b, shape))
            {
                continue;
            }
            let sphw = sp.width_nm / 2;
            for (ti, term) in terms.iter().enumerate() {
                if (term.layer_mask & pbit) != 0
                    && segment_to_oriented_roundrect_dist(sp.a, sp.b, &term.rect) < sphw
                {
                    unite(&mut par, ti, off_p + pk);
                }
            }
        }
        for (sk, &t_idx) in t_idxs.iter().enumerate() {
            let s = &existing_tracks[t_idx];
            if s.layer == pl
                && (crate::pours::point_in_pour_shape(s.a, shape)
                    || crate::pours::point_in_pour_shape(s.b, shape))
            {
                unite(&mut par, off_s + sk, off_p + pk);
            }
        }
        for (vk, &v_idx) in v_idxs.iter().enumerate() {
            let v = &existing_vias[v_idx];
            if v.spans_layer(pl, lc) && crate::pours::point_in_pour_shape(v.pos, shape) {
                unite(&mut par, off_v + vk, off_p + pk);
            }
        }
    }

    let mut comp_on_plane = vec![false; total];
    if plane_mask != 0 {
        for (ti, term) in terms.iter().enumerate() {
            if (term.layer_mask & plane_mask) != 0 {
                let r = find(&mut par, ti);
                comp_on_plane[r] = true;
            }
        }
        for (vi, &v_idx) in v_idxs.iter().enumerate() {
            if (existing_vias[v_idx].layer_mask(lc) & plane_mask) != 0 {
                let r = find(&mut par, off_v + vi);
                comp_on_plane[r] = true;
            }
        }
        for (pk, &(pl, _, _)) in p_idxs.iter().enumerate() {
            if ((1u8 << pl.idx()) & plane_mask) != 0 {
                let r = find(&mut par, off_p + pk);
                comp_on_plane[r] = true;
            }
        }
    }

    let term_comp: Vec<usize> = (0..nt).map(|i| find(&mut par, i)).collect();
    let term_on_plane: Vec<bool> = term_comp.iter().map(|&r| comp_on_plane[r]).collect();
    let track_comps: Vec<(usize, usize)> = t_idxs
        .iter()
        .enumerate()
        .map(|(si, &idx)| (idx, find(&mut par, off_s + si)))
        .collect();
    let via_comps: Vec<(usize, usize)> = v_idxs
        .iter()
        .enumerate()
        .map(|(vi, &idx)| (idx, find(&mut par, off_v + vi)))
        .collect();
    Some(ExistingNetSeed {
        term_comp,
        term_on_plane,
        track_comps,
        via_comps,
    })
}

fn rasterize_copper_nodes(
    grid: &RouteGrid,
    segs: &[TrackSegment],
    out: &mut Vec<(usize, usize, usize)>,
) {
    for s in segs {
        let li = s.layer.idx();
        let hw = s.width_nm / 2;
        let (x0, y0) = grid.pt_to_cell(s.a);
        let (x1, y1) = grid.pt_to_cell(s.b);
        let steps = (x1 - x0).abs().max((y1 - y0).abs()).max(1);
        for k in 0..=steps {
            let cx = x0 + (x1 - x0) * k / steps;
            let cy = y0 + (y1 - y0) * k / steps;
            if cx >= 1
                && cy >= 1
                && (cx as usize) < grid.cols - 1
                && (cy as usize) < grid.rows - 1
            {
                let gp = grid.cell_pt(cx as usize, cy as usize);
                if point_to_segment_dist_sq(gp, s.a, s.b) <= (hw as i128) * (hw as i128) {
                    out.push((li, cx as usize, cy as usize));
                }
            }
        }
    }
}

/// Route a single net (either plane via-drop or multi-terminal A*) in strict (`negotiate=false`)
/// or PathFinder congestion-negotiation (`negotiate=true`) mode.
#[allow(clippy::too_many_arguments)]
fn route_single_net(
    grid: &mut RouteGrid,
    ctx: &RouteCtx<'_>,
    terms: &[PadTerminal],
    plane_mask: u8,
    plane_bounds: Option<RectNm>,
    existing_tracks: &[TrackSegment],
    existing_vias: &[Via],
    existing_pours: &[tracera_core::CopperPour],
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
    global_pops: &mut usize,
    pair_pop_cap: usize,
    global_pop_limit: usize,
    negotiate: bool,
    p_fac: u32,
    couple: &[(u16, u8)],
) -> (Vec<TrackSegment>, Vec<Via>, usize, Option<String>, Vec<RectNm>) {
    let mut out_tracks = Vec::new();
    let mut out_vias = Vec::new();
    let mut unrouted = 0usize;
    let mut bottleneck = None;
    let mut failed_corridors = Vec::new();
    let n_layers = grid.n_layers;
    let seed = seed_existing_connectivity(
        ctx.net,
        terms,
        plane_mask,
        n_layers,
        existing_tracks,
        existing_vias,
        existing_pours,
    );

    if plane_mask != 0 {
        let lc = n_layers as u8;
        let all_mask: u8 = u8::MAX >> (8 - lc.clamp(2, 8));
        let mut plane_vias_here: Vec<(Pt, u8)> = existing_vias
            .iter()
            .filter(|v| v.net == ctx.net)
            .map(|v| (v.pos, v.layer_mask(lc)))
            .collect();
        let has_tht = terms.iter().any(|t| (t.layer_mask & 0b11) == 0b11);
        let multi_plane = plane_mask.count_ones() >= 2;
        let has_link_via = plane_vias_here
            .iter()
            .any(|&(_, vm)| (vm & plane_mask) == plane_mask)
            || has_tht;
        let poured_layers_with_terms = (0..n_layers)
            .filter(|&li| {
                let bit = 1u8 << li;
                (plane_mask & bit) != 0 && terms.iter().any(|t| (t.layer_mask & bit) != 0)
            })
            .count();
        let mut need_link_via = multi_plane
            && !has_link_via
            && ((plane_mask & !0b0011) != 0 || poured_layers_with_terms >= 2);

        // Track connected SMD plane pads separately so adjacent BGA power/GND balls can bridge
        // directly to a sibling ball (0.8mm octilinear) and share one dogbone via across up to 4 hops!
        let mut connected_smd_pts: Vec<(Pt, u8)> = Vec::new();
        let mut routed_flag = vec![false; terms.len()];
        if !need_link_via {
            if let Some(ref sd) = seed {
                for (ti, term) in terms.iter().enumerate() {
                    if sd.term_on_plane[ti] {
                        routed_flag[ti] = true;
                        let esc_bit = if (term.layer_mask & (1 << 0)) != 0 {
                            1u8 << 0
                        } else if (term.layer_mask & (1 << 1)) != 0 {
                            1u8 << 1
                        } else {
                            0
                        };
                        if esc_bit != 0 {
                            connected_smd_pts.push((term.pos, esc_bit));
                        }
                    }
                }
            }
        }
        for pass in 0..4 {
            let mut any_deferred = false;
            let mut any_progress = false;
            let is_last_pass = pass == 3;
            for (ti, term) in terms.iter().enumerate() {
                if routed_flag[ti] {
                    continue;
                }
                let touches_plane = (term.layer_mask & plane_mask) != 0;
                let escape_layer = if touches_plane {
                    if (term.layer_mask & 0b11) == 0b11 {
                        plane_vias_here.push((term.pos, term.layer_mask));
                    }
                    if need_link_via {
                        if (term.layer_mask & (1 << 0)) != 0 {
                            Layer::Top
                        } else if (term.layer_mask & (1 << 1)) != 0 {
                            Layer::Bottom
                        } else {
                            routed_flag[ti] = true;
                            any_progress = true;
                            continue;
                        }
                    } else {
                        routed_flag[ti] = true;
                        any_progress = true;
                        continue;
                    }
                } else if (term.layer_mask & (1 << 0)) != 0 {
                    Layer::Top
                } else if (term.layer_mask & (1 << 1)) != 0 {
                    Layer::Bottom
                } else {
                    routed_flag[ti] = true;
                    any_progress = true;
                    continue;
                };

                let esc_bit = 1u8 << escape_layer.idx();
                let mut reachable_plane_pts: Vec<Pt> = plane_vias_here
                    .iter()
                    .filter(|&&(_, vm)| (vm & esc_bit) != 0 && (vm & plane_mask) != 0)
                    .map(|&(p, _)| p)
                    .collect();
                if !need_link_via
                    && reachable_plane_pts
                        .iter()
                        .any(|&vp| point_to_oriented_roundrect_dist(vp, &term.rect) <= ctx.v_od / 2)
                {
                    connected_smd_pts.push((term.pos, esc_bit));
                    routed_flag[ti] = true;
                    any_progress = true;
                    continue;
                }
                if !need_link_via {
                    for &(sp, sbit) in &connected_smd_pts {
                        if sbit == esc_bit && sp != term.pos {
                            reachable_plane_pts.push(sp);
                        }
                    }
                }
                match route_plane_via_drop(
                    grid,
                    ctx,
                    escape_layer,
                    term,
                    plane_bounds,
                    &reachable_plane_pts,
                    dyn_grid,
                    dyn_vias,
                    &out_vias,
                    scratch,
                    global_pops,
                    negotiate,
                    p_fac,
                    pass >= 2,
                ) {
                    Some((segs, maybe_via)) => {
                        out_tracks.extend(merge_collinear_segments(segs));
                        connected_smd_pts.push((term.pos, esc_bit));
                        routed_flag[ti] = true;
                        any_progress = true;
                        if let Some(v) = maybe_via {
                            plane_vias_here.push((v.pos, all_mask));
                            need_link_via = false;
                            out_vias.push(v);
                        }
                    }
                    None if !is_last_pass => {
                        any_deferred = true;
                    }
                    None => {
                        unrouted += 1;
                        bottleneck = Some(format!(
                            "plane-via({}) @ ({:.1},{:.1})",
                            ctx.net,
                            term.pos.x as f64 / 1e6,
                            term.pos.y as f64 / 1e6
                        ));
                    }
                }
            }
            if !any_deferred {
                break;
            }
            if !any_progress && pass >= 2 && !is_last_pass {
                // Remaining deferred pads cannot make further progress via sibling sharing; count once.
                for (ti, term) in terms.iter().enumerate() {
                    if !routed_flag[ti] {
                        unrouted += 1;
                        bottleneck = Some(format!(
                            "plane-via({}) @ ({:.1},{:.1})",
                            ctx.net,
                            term.pos.x as f64 / 1e6,
                            term.pos.y as f64 / 1e6
                        ));
                    }
                }
                break;
            }
        }
        return (out_tracks, out_vias, unrouted, bottleneck, failed_corridors);
    }

    let mut pen_cells: Vec<u32> = Vec::new();
    if !couple.is_empty() {
        stamp_coupling_penalty(grid, ctx, dyn_grid, couple, &mut pen_cells);
    }
    let mut net_copper_nodes: Vec<(usize, usize, usize)> = Vec::new();
    let mut net_pads_done: Vec<PadTerminal> = Vec::new();
    let target_indices: Vec<usize>;
    let lc = n_layers as u8;
    let seed_comp_copper = |g: &RouteGrid,
                            comp: usize,
                            sd: &ExistingNetSeed,
                            nodes: &mut Vec<(usize, usize, usize)>| {
        let segs: Vec<TrackSegment> = sd
            .track_comps
            .iter()
            .filter(|&&(_, c)| c == comp)
            .map(|&(idx, _)| existing_tracks[idx].clone())
            .collect();
        rasterize_copper_nodes(g, &segs, nodes);
        for &(v_idx, c) in &sd.via_comps {
            if c != comp {
                continue;
            }
            let v = &existing_vias[v_idx];
            let (vx, vy) = g.pt_to_cell(v.pos);
            let r2 = ((v.outer_dia_nm / 2) as i128).pow(2);
            let rad = ((v.outer_dia_nm / 2 + g.step - 1) / g.step).max(1) as isize;
            for li in 0..n_layers {
                if !v.spans_layer(Layer::from_idx(li).unwrap(), lc) {
                    continue;
                }
                for dy in -rad..=rad {
                    for dx in -rad..=rad {
                        let (cx, cy) = (vx + dx, vy + dy);
                        if cx >= 1
                            && cy >= 1
                            && (cx as usize) < g.cols - 1
                            && (cy as usize) < g.rows - 1
                        {
                            let gp = g.cell_pt(cx as usize, cy as usize);
                            if dist_sq128(gp, v.pos) <= r2 {
                                nodes.push((li, cx as usize, cy as usize));
                            }
                        }
                    }
                }
            }
        }
    };

    if let Some(ref sd) = seed {
        // Group terminals by existing-copper component; start from the largest component.
        let mut comp_counts: Vec<(usize, usize)> = Vec::new();
        for &c in &sd.term_comp {
            if let Some(e) = comp_counts.iter_mut().find(|(k, _)| *k == c) {
                e.1 += 1;
            } else {
                comp_counts.push((c, 1));
            }
        }
        if comp_counts.len() <= 1 {
            apply_couple_pen(grid, &pen_cells, false);
            return (out_tracks, out_vias, 0, None, failed_corridors);
        }
        let start_comp = comp_counts
            .iter()
            .copied()
            .max_by(|a, b| {
                let a_heavy = ctx.is_high_current
                    && sd
                        .term_comp
                        .iter()
                        .enumerate()
                        .any(|(ti, &tc)| tc == a.0 && !terms[ti].fine_pitch);
                let b_heavy = ctx.is_high_current
                    && sd
                        .term_comp
                        .iter()
                        .enumerate()
                        .any(|(ti, &tc)| tc == b.0 && !terms[ti].fine_pitch);
                a_heavy.cmp(&b_heavy).then(a.1.cmp(&b.1)).then(b.0.cmp(&a.0))
            })
            .map(|(c, _)| c)
            .unwrap_or(sd.term_comp[0]);
        let mut done_comps: Vec<usize> = vec![start_comp];
        for (ti, &c) in sd.term_comp.iter().enumerate() {
            if c == start_comp {
                net_pads_done.push(terms[ti]);
            }
        }
        seed_comp_copper(grid, start_comp, sd, &mut net_copper_nodes);

        // Component-level Prim's MST: one representative target per remaining component.
        let mut rem_comps: Vec<usize> = comp_counts
            .iter()
            .map(|&(c, _)| c)
            .filter(|&c| c != start_comp)
            .collect();
        let mut order: Vec<usize> = Vec::with_capacity(rem_comps.len());
        let mut planned_pts: Vec<Pt> = net_pads_done.iter().map(|t| t.pos).collect();
        while !rem_comps.is_empty() {
            let spine_rem = ctx.is_high_current
                && rem_comps.iter().any(|&rc| {
                    sd.term_comp
                        .iter()
                        .enumerate()
                        .any(|(ti, &tc)| tc == rc && !terms[ti].fine_pitch)
                });
            let mut best_d2 = i128::MAX;
            let mut best_ri = 0usize;
            let mut best_ti = 0usize;
            for (ri, &rc) in rem_comps.iter().enumerate() {
                for (ti, &tc) in sd.term_comp.iter().enumerate() {
                    if tc != rc || (spine_rem && terms[ti].fine_pitch) {
                        continue;
                    }
                    let d2 = planned_pts
                        .iter()
                        .map(|&p| dist_sq128(p, terms[ti].pos))
                        .min()
                        .unwrap_or(i128::MAX);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_ri = ri;
                        best_ti = ti;
                    }
                }
            }
            let rc = rem_comps.remove(best_ri);
            done_comps.push(rc);
            for (ti, &tc) in sd.term_comp.iter().enumerate() {
                if tc == rc {
                    planned_pts.push(terms[ti].pos);
                }
            }
            order.push(best_ti);
        }
        let _ = done_comps;
        target_indices = order;
    } else {
        let ordered_pairs = mst_terminal_order(terms, ctx.is_high_current);
        net_pads_done.push(terms[ordered_pairs[0].0]);
        target_indices = ordered_pairs.into_iter().map(|(_, dst)| dst).collect();
    }

    for dst_idx in target_indices {
        let target = terms[dst_idx];
        let has_heavy_done = net_pads_done.iter().any(|t| !t.fine_pitch);
        let target_fine: Vec<(u8, Pt, i64, i64)> = ctx
            .fine_pads
            .iter()
            .copied()
            .filter(|&(_, fp, _, _)| {
                fp == target.pos || net_pads_done.iter().any(|p| p.fine_pitch && p.pos == fp)
            })
            .collect();
        let pair_ctx = if ctx.is_high_current && !target.fine_pitch && has_heavy_done {
            // High-current spine between heavy terminals: NEVER allow neckdown anywhere.
            RouteCtx {
                neck_w: ctx.full_w,
                fine_pads: &[],
                ..*ctx
            }
        } else if ctx.is_high_current && target.fine_pitch && has_heavy_done {
            // High-current leaf branch to a fine/pinched pad: allow neckdown ONLY at this pad
            // (and any already-connected fine/pinched source pads on the same net).
            let target_nw = target_fine
                .iter()
                .map(|&(_, _, _, nw)| nw)
                .min()
                .unwrap_or(ctx.neck_w);
            RouteCtx {
                neck_w: target_nw,
                fine_pads: &target_fine,
                ..*ctx
            }
        } else {
            *ctx
        };
        let mut route_res = route_reversed_multi_terminal(
            grid,
            &pair_ctx,
            &net_pads_done,
            &net_copper_nodes,
            &out_tracks,
            &target,
            dyn_grid,
            dyn_vias,
            &out_vias,
            scratch,
            global_pops,
            pair_pop_cap,
            global_pop_limit,
            negotiate,
            p_fac,
        );
        if route_res.is_err()
            && grid.n_layers >= 4
            && (is_bga_or_fine(&target)
                || (net_pads_done.len() == 1 && is_bga_or_fine(&net_pads_done[0])))
        {
            if let Some(res) = try_dogbone_signal_escape(
                grid,
                &pair_ctx,
                &net_pads_done,
                &net_copper_nodes,
                &target,
                dyn_grid,
                dyn_vias,
                &out_vias,
                scratch,
                global_pops,
                pair_pop_cap,
                global_pop_limit,
                negotiate,
                p_fac,
            ) {
                route_res = Ok(res);
            }
        }
        match route_res {
            Ok((segs, vias, _visited_cells)) => {
                if let Some(ref sd) = seed {
                    let rc = sd.term_comp[dst_idx];
                    for (ti, &tc) in sd.term_comp.iter().enumerate() {
                        if tc == rc {
                            net_pads_done.push(terms[ti]);
                        }
                    }
                    seed_comp_copper(grid, rc, sd, &mut net_copper_nodes);
                } else {
                    net_pads_done.push(target);
                }
                let polished = if negotiate {
                    merge_collinear_segments(segs)
                } else {
                    let mut pinned: Vec<Pt> = terms.iter().map(|t| t.pos).collect();
                    pinned.extend(
                        existing_vias
                            .iter()
                            .filter(|v| v.net == ctx.net)
                            .map(|v| v.pos),
                    );
                    pinned.extend(out_vias.iter().map(|v| v.pos));
                    pinned.extend(vias.iter().map(|v| v.pos));
                    smooth_path_drc_gated(grid, &pair_ctx, segs, &pinned, dyn_grid, dyn_vias, scratch)
                };
                rasterize_copper_nodes(grid, &polished, &mut net_copper_nodes);
                out_tracks.extend(polished);
                out_vias.extend(vias);
            }
            Err(bneck) => {
                unrouted += 1;
                bottleneck = Some(bneck);
                // Exact: un-stamp the coupling overlay so the clamped bump sees true history
                apply_couple_pen(grid, &pen_cells, false);
                bump_corridor_history(grid, net_pads_done[0].pos, target.pos, 18);
                apply_couple_pen(grid, &pen_cells, true);
                let cbb = RectNm::new(
                    net_pads_done[0].pos.x.min(target.pos.x),
                    net_pads_done[0].pos.y.min(target.pos.y),
                    net_pads_done[0].pos.x.max(target.pos.x),
                    net_pads_done[0].pos.y.max(target.pos.y),
                )
                .expand(2_000_000);
                failed_corridors.push(cbb);
            }
        }
    }
    apply_couple_pen(grid, &pen_cells, false);

    (out_tracks, out_vias, unrouted, bottleneck, failed_corridors)
}

#[inline(never)]
fn dyn_seg_of(s: &TrackSegment, net_id: u16, clr: i64) -> DynSeg {
    DynSeg {
        layer: s.layer,
        net_id,
        a: s.a,
        b: s.b,
        bbox: RectNm::new(
            s.a.x.min(s.b.x),
            s.a.y.min(s.b.y),
            s.a.x.max(s.b.x),
            s.a.y.max(s.b.y),
        ),
        half_w: s.width_nm / 2,
        clearance_nm: clr,
    }
}

#[inline(never)]
fn dyn_via_of(v: &Via, net_id: u16, clr: i64, lc: u8) -> DynVia {
    DynVia {
        net_id,
        via_id: None,
        pos: v.pos,
        r: v.outer_dia_nm / 2,
        drill_r: v.drill_nm / 2,
        clearance_nm: clr,
        layer_mask: v.layer_mask(lc),
        span: v.span_range(lc),
        is_micro: v.kind == ViaKind::Micro,
    }
}

/// Same-net tracks incident (exact endpoint) at `vias[i]`, or `None` if the via also touches
/// a same-net pad, another same-net via, or a same-net track mid-segment (unsafe to remove).
#[inline(never)]
fn via_incident_tracks(
    tracks: &[TrackSegment],
    vias: &[Via],
    i: usize,
    terms: &[PadTerminal],
) -> Option<Vec<usize>> {
    let p = vias[i].pos;
    let r = vias[i].outer_dia_nm / 2;
    if terms
        .iter()
        .any(|t| point_to_oriented_roundrect_dist(p, &t.rect) <= r)
    {
        return None;
    }
    if vias
        .iter()
        .enumerate()
        .any(|(j, v)| j != i && dist_sq128(p, v.pos) <= ((r + v.outer_dia_nm / 2) as i128).pow(2))
    {
        return None;
    }
    let mut inc = Vec::new();
    for (k, t) in tracks.iter().enumerate() {
        if t.a == p || t.b == p {
            inc.push(k);
        } else if point_to_segment_dist_sq(p, t.a, t.b) <= ((r + t.width_nm / 2) as i128).pow(2) {
            return None;
        }
    }
    Some(inc)
}

/// `true` if every `layer` track incident at `p` meets direction `p -> q` at `>= 90°`.
#[inline(never)]
fn bend_ok_at(tracks: &[TrackSegment], layer: Layer, p: Pt, q: Pt) -> bool {
    tracks.iter().all(|t| {
        if t.layer != layer || (t.a != p && t.b != p) {
            return true;
        }
        let o = if t.a == p { t.b } else { t.a };
        ((o.x - p.x) as i128) * ((q.x - p.x) as i128)
            + ((o.y - p.y) as i128) * ((q.y - p.y) as i128)
            <= 0
    })
}

/// Post-route pass on ONE net: remove `A -> B -> A` ping-pong via pairs whose branch-free
/// layer-B chain can be replaced by a DRC-clear octilinear layer-A path (straight, or the B
/// chain copied onto A) that is no dearer under the router cost model (`layer_mult`, 2 vias)
/// and meets adjacent A tracks at `>= 90°`. Returns the number of vias removed.
#[inline(never)]
fn prune_ping_pong_vias(
    grid: &RouteGrid,
    ctx: &RouteCtx<'_>,
    tracks: &mut Vec<TrackSegment>,
    vias: &mut Vec<Via>,
    terms: &[PadTerminal],
    dyn_grid: &mut DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
) -> usize {
    let mut removed = 0usize;
    let mut guard = 0usize;
    'outer: while guard < 64 {
        guard += 1;
        for i in 0..vias.len() {
            let Some(inc) = via_incident_tracks(tracks, vias, i, terms) else {
                continue;
            };
            let p1 = vias[i].pos;
            let lmask = inc
                .iter()
                .fold(0u8, |m, &k| m | (1u8 << tracks[k].layer.idx()));
            if lmask.count_ones() != 2 {
                continue;
            }
            let l0 = Layer::from_idx(lmask.trailing_zeros() as usize).unwrap();
            let l1 = Layer::from_idx(7 - lmask.leading_zeros() as usize).unwrap();
            for (la, lb) in [(l1, l0), (l0, l1)] {
                let mut b_it = inc.iter().filter(|&&k| tracks[k].layer == lb);
                let (Some(&b0), None) = (b_it.next(), b_it.next()) else {
                    continue;
                };
                // Walk the branch-free layer-B chain to the partner via
                let mut chain = vec![b0];
                let mut pts = vec![p1];
                let mut at = p1;
                let mut j_hit = None;
                for _ in 0..64 {
                    let t = &tracks[*chain.last().unwrap()];
                    at = if t.a == at { t.b } else { t.a };
                    pts.push(at);
                    if let Some(j) = vias.iter().position(|v| v.pos == at) {
                        j_hit = Some(j);
                        break;
                    }
                    let cur = *chain.last().unwrap();
                    let mut nb = (0..tracks.len()).filter(|&k| {
                        k != cur
                            && tracks[k].layer == lb
                            && (tracks[k].a == at || tracks[k].b == at)
                    });
                    let (Some(nx), None) = (nb.next(), nb.next()) else {
                        break;
                    };
                    if chain.contains(&nx) {
                        break;
                    }
                    chain.push(nx);
                }
                let Some(j) = j_hit else {
                    continue;
                };
                if j == i {
                    continue;
                }
                let Some(inc_j) = via_incident_tracks(tracks, vias, j, terms) else {
                    continue;
                };
                let p2 = vias[j].pos;
                let last = *chain.last().unwrap();
                if inc_j.len() < 2
                    || !inc_j.contains(&last)
                    || !inc_j.iter().all(|&k| tracks[k].layer == la || k == last)
                {
                    continue;
                }
                // Chain must not touch any other same-net copper (tracks, pads, vias) on B
                let touches = chain.iter().any(|&c| {
                    let cs = &tracks[c];
                    let chw = cs.width_nm / 2;
                    tracks.iter().enumerate().any(|(k, o)| {
                        o.layer == lb
                            && !chain.contains(&k)
                            && segment_to_segment_dist_sq(cs.a, cs.b, o.a, o.b)
                                <= ((chw + o.width_nm / 2) as i128).pow(2)
                    }) || terms.iter().any(|t| {
                        (t.layer_mask >> lb.idx()) & 1 != 0
                            && segment_to_oriented_roundrect_dist(cs.a, cs.b, &t.rect) <= chw
                    }) || vias.iter().enumerate().any(|(k, v)| {
                        k != i
                            && k != j
                            && point_to_segment_dist_sq(v.pos, cs.a, cs.b)
                                <= ((chw + v.outer_dia_nm / 2) as i128).pow(2)
                    })
                });
                if touches {
                    continue;
                }
                // Candidate layer-A replacement paths: straight (octilinear) or B chain copied to A
                let straight = [p1, p2];
                // Router cost model: keep the hop unless the A path is no dearer (layer_mult!)
                let path_cost = |p: &[Pt], l: Layer| -> i64 {
                    p.windows(2)
                        .map(|w| isqrt128(dist_sq128(w[0], w[1])))
                        .sum::<i64>()
                        * 10
                        * ctx.layer_mult[l.idx()] as i64
                        / grid.step
                };
                let old_cost = path_cost(&pts, lb) + 2 * ctx.via_cost as i64;
                for cand in [&straight[..], &pts[..]] {
                    let n = cand.len();
                    if path_cost(cand, la) > old_cost
                        || cand
                            .windows(2)
                            .any(|w| w[0] == w[1] || !is_octilinear(w[0], w[1]))
                        || !bend_ok_at(tracks, la, p1, cand[1])
                        || !bend_ok_at(tracks, la, p2, cand[n - 2])
                    {
                        continue;
                    }
                    let chain_min_w = chain
                        .iter()
                        .map(|&c| tracks[c].width_nm)
                        .min()
                        .unwrap_or(ctx.full_w);
                    let segs: Vec<TrackSegment> = cand
                        .windows(2)
                        .map(|w| {
                            let seg_w = ctx.seg_width_pts(la, w[0], w[1]);
                            TrackSegment {
                                layer: la,
                                a: w[0],
                                b: w[1],
                                width_nm: if ctx.is_high_current {
                                    seg_w.max(chain_min_w)
                                } else {
                                    seg_w
                                },
                                net: ctx.net.to_string(),
                                origin: CopperOrigin::Auto,
                                locked: false,
                            }
                        })
                        .collect();
                    if !segs.iter().all(|s| {
                        ctx.seg_is_clear(
                            grid, la, s.a, s.b, s.width_nm, dyn_grid, dyn_vias, scratch,
                        )
                    }) {
                        continue;
                    }
                    let mut k = 0usize;
                    tracks.retain(|_| {
                        k += 1;
                        !chain.contains(&(k - 1))
                    });
                    vias.remove(i.max(j));
                    vias.remove(i.min(j));
                    for s in segs {
                        dyn_grid.push(dyn_seg_of(&s, ctx.net_id, ctx.clr));
                        tracks.push(s);
                    }
                    removed += 2;
                    continue 'outer;
                }
            }
        }
        break;
    }
    removed
}

/// Post-route pass on ONE high-current net: around every layer-transition via (same-net tracks
/// on `>= 2` layers) add up to `n_total - 1` parallel vias at drill-safe pitch, first ON/alongside
/// the incident tracks then on tight octilinear rings and a wider integer lattice up to `5 * pitch`,
/// each `via_is_clear` + DRC-clear stubs to `vp` (or a full-width cluster anchor) on every
/// transition layer the candidate is not already on. Returns vias added.
#[inline(never)]
fn add_via_cluster(
    grid: &RouteGrid,
    ctx: &RouteCtx<'_>,
    tracks: &mut Vec<TrackSegment>,
    vias: &mut Vec<Via>,
    terms: &[PadTerminal],
    n_total: usize,
    dyn_grid: &mut DynSegGrid,
    dyn_vias: &mut Vec<DynVia>,
    scratch: &mut Scratch,
) -> usize {
    let lc = grid.n_layers as u8;
    let pitch = (ctx.v_od + 100_000).max(((ctx.v_drill + ctx.min_drill_same + 50_000) * 131) / 100);
    // Precompute sorted integer lattice offsets `(dx, dy)` for `-5..=5` (excluding origin)
    // so dense clusters pack tightly inside 1.5 mm and widen smoothly up to ~4 mm when congested.
    let mut lattice: Vec<(i64, i64, i64)> = Vec::with_capacity(120);
    for dy in -5i64..=5 {
        for dx in -5i64..=5 {
            if dx == 0 && dy == 0 {
                continue;
            }
            lattice.push((dx * dx + dy * dy, dx, dy));
        }
    }
    tracera_core::compact_sort_by(&mut lattice, |a, b| a.cmp(b));

    let push_uniq = |vec: &mut Vec<Pt>, p: Pt| {
        if !vec.contains(&p) {
            vec.push(p);
        }
    };
    let mut added = 0usize;
    for vi in 0..vias.len() {
        let vp = vias[vi].pos;
        let mut lmask = 0u8;
        let mut cands: Vec<Pt> = Vec::new();
        let mut far_cands: Vec<Pt> = Vec::new();
        for t in tracks.iter() {
            if t.a != vp && t.b != vp {
                continue;
            }
            lmask |= 1u8 << t.layer.idx();
            let o = if t.a == vp { t.b } else { t.a };
            let dx = o.x - vp.x;
            let dy = o.y - vp.y;
            let len = isqrt128(dist_sq128(vp, o));
            if len == 0 {
                continue;
            }
            for k in 1..n_total as i64 {
                if len >= k * pitch {
                    let pt = Pt::new(vp.x + dx * k * pitch / len, vp.y + dy * k * pitch / len);
                    if k <= 2 {
                        push_uniq(&mut cands, pt);
                    } else {
                        push_uniq(&mut far_cands, pt);
                    }
                    if k <= 3 {
                        for m in 1i64..=3 {
                            for side in [-1i64, 1i64] {
                                let flank = Pt::new(
                                    pt.x + side * (-dy) * m * pitch / len,
                                    pt.y + side * dx * m * pitch / len,
                                );
                                push_uniq(&mut far_cands, flank);
                            }
                        }
                    }
                }
            }
        }
        for t in terms {
            if point_to_oriented_roundrect_dist(vp, &t.rect) <= ctx.v_od / 2 {
                lmask |= t.layer_mask & 0b11;
            }
        }
        if lmask.count_ones() < 2 {
            continue;
        }
        // Pack tight cluster rings 1..=2 inside the 1.5 mm ampacity window first, then widen
        // along incident tracks/flanks and the sorted `-5..=5` pitch lattice.
        for k in 1..=2 {
            for p in crate::pours::ring8(vp, k * pitch) {
                push_uniq(&mut cands, p);
            }
        }
        for p in far_cands {
            push_uniq(&mut cands, p);
        }
        for p in crate::pours::ring8(vp, 3 * pitch) {
            push_uniq(&mut cands, p);
        }
        for &(_, dx, dy) in &lattice {
            push_uniq(&mut cands, Pt::new(vp.x + dx * pitch, vp.y + dy * pitch));
        }
        let mut got = 1usize;
        let mut all_anchors: Vec<Pt> = vec![vp];
        // Pass 0: full-width stubs only (preserves full trunk ampacity everywhere it fits).
        // Pass 1 (only if Pass 0 left a lone 1-via bottleneck, `got == 1`): allow short `v_od`-wide
        // parallel branch stubs (<= 2 * pitch) so congested high-current transitions aren't stuck
        // at a single via.
        for pass in 0..2 {
            if pass == 1 && got > 1 {
                break;
            }
            let allow_v_od = pass == 1;
            for &p in &cands {
                if got >= n_total {
                    break;
                }
                if terms
                    .iter()
                    .any(|t| point_to_oriented_roundrect_dist(p, &t.rect) < ctx.v_od / 2 + ctx.clr)
                    || !ctx.via_is_clear(grid, p, dyn_grid, dyn_vias, scratch)
                {
                    continue;
                }
                let need_layers: Vec<Layer> = (0..grid.n_layers)
                    .filter(|&li| (lmask >> li) & 1 != 0)
                    .map(|li| Layer::from_idx(li).unwrap())
                    .filter(|&layer| {
                        !tracks.iter().any(|t| {
                            t.layer == layer
                                && point_to_segment_dist_sq(p, t.a, t.b)
                                    <= ((t.width_nm / 4) as i128).pow(2)
                        })
                    })
                    .collect();

                let try_connect = |anchors: &[Pt], scratch: &mut Scratch| -> Option<Vec<TrackSegment>> {
                    let mut sorted_anc: Vec<Pt> = anchors.to_vec();
                    tracera_core::compact_sort_by(&mut sorted_anc, |&a, &b| {
                        dist_sq128(a, p).cmp(&dist_sq128(b, p))
                    });
                    let mut stubs: Vec<TrackSegment> = Vec::with_capacity(need_layers.len());
                    for &layer in &need_layers {
                        let layer_w = ctx.full_w_on(layer);
                        // Preserve combined parallel ampacity (2 * (layer_w / 2) >= layer_w) and via OD.
                        let fallback_w = ctx.v_od.max((layer_w + 1) / 2).min(layer_w);
                        let widths: &[i64] = if allow_v_od && fallback_w < layer_w {
                            &[layer_w, fallback_w]
                        } else {
                            &[layer_w]
                        };
                        let mut chosen = None;
                        'pick: for &w_try in widths {
                            let is_fallback = w_try < layer_w;
                            for &anc in &sorted_anc {
                                if !is_octilinear(anc, p) {
                                    continue;
                                }
                                if is_fallback
                                    && dist_sq128(anc, p) > ((2 * pitch) as i128) * ((2 * pitch) as i128)
                                {
                                    continue;
                                }
                                // Avoid creating acute (< 90°) acid-trap junctions with existing tracks at `anc`
                                let nv = p.sub(anc);
                                let acute = tracks.iter().any(|t| {
                                    if t.layer != layer {
                                        return false;
                                    }
                                    let tv = if t.a == anc {
                                        t.b.sub(t.a)
                                    } else if t.b == anc {
                                        t.a.sub(t.b)
                                    } else {
                                        return false;
                                    };
                                    dot128(nv.x, nv.y, tv.x, tv.y) > 0
                                });
                                if acute {
                                    continue;
                                }
                                if ctx.seg_is_clear(grid, layer, anc, p, w_try, dyn_grid, dyn_vias, scratch)
                                {
                                    chosen = Some((anc, w_try));
                                    break 'pick;
                                }
                            }
                        }
                        let (anc, w_use) = chosen?;
                        stubs.push(TrackSegment {
                            layer,
                            a: anc,
                            b: p,
                            width_nm: w_use,
                            net: ctx.net.to_string(),
                            origin: CopperOrigin::Auto,
                            locked: false,
                        });
                    }
                    Some(stubs)
                };

                let Some(stubs) = try_connect(&[vp], scratch)
                    .or_else(|| try_connect(&all_anchors, scratch))
                else {
                    continue;
                };

                let v = Via::through(
                    p,
                    ctx.v_drill,
                    ctx.v_od,
                    ctx.net.to_string(),
                    CopperOrigin::Auto,
                );
                dyn_vias.push(dyn_via_of(&v, ctx.net_id, ctx.clr, lc));
                vias.push(v);
                for s in stubs {
                    dyn_grid.push(dyn_seg_of(&s, ctx.net_id, ctx.clr));
                    tracks.push(s);
                }
                all_anchors.push(p);
                got += 1;
                added += 1;
            }
        }
    }
    added
}

/// High-current via cluster size: `ceil(ma / via_rating_ma(drill))` clamped to `2..=16`
/// (same per-via rating as `LintViaAmpacity`).
fn cluster_vias(ma: i64, drill_nm: i64) -> usize {
    let r = tracera_core::via_rating_ma(drill_nm);
    ((ma + r - 1) / r).clamp(2, 16) as usize
}

/// Case-insensitive match of `name` against non-empty `|`-separated `keys`: `m` = `0` exact,
/// `1` prefix, `2` substring.
#[inline(never)]
fn key_hit(name: &str, keys: &str, m: u8) -> bool {
    let n = name.as_bytes();
    keys.split('|').any(|k| {
        let k = k.as_bytes();
        let ci = |w: &[u8]| w.eq_ignore_ascii_case(k);
        match m {
            0 => ci(n),
            1 => n.len() >= k.len() && ci(&n[..k.len()]),
            _ => n.windows(k.len()).any(ci),
        }
    })
}

/// `true` for nets that get a nearby GND return via at layer transitions.
#[inline(never)]
fn wants_return_via(state: &BoardState, name: &str) -> bool {
    key_hit(name, "CLK|XTAL|USB_D", 1)
        || state
            .diff_pairs
            .iter()
            .any(|d| d.net_p == name || d.net_n == name)
}

/// Total excess connected components across poured plane nets (`0` = no split planes).
#[inline(never)]
fn plane_split_excess(state: &BoardState, plane_nets: &[(String, u8)]) -> usize {
    plane_nets
        .iter()
        .map(|(n, _)| {
            tracera_drc::net_connected_components(state, n)
                .0
                .saturating_sub(1)
        })
        .sum()
}

/// Commit routed `tracks`/`vias` while PRESERVING unselected, locked, and non-auto copper.
#[inline(never)]
fn commit_routed(
    state: &mut BoardState,
    is_selected: &dyn Fn(&str) -> bool,
    tracks: Vec<TrackSegment>,
    vias: Vec<Via>,
) {
    let mut tracks_all: Vec<TrackSegment> = state
        .tracks
        .iter()
        .filter(|t| !is_selected(&t.net) || t.locked || !matches!(t.origin, CopperOrigin::Auto))
        .cloned()
        .collect();
    tracks_all.extend(merge_collinear_segments(tracks));
    *Arc::make_mut(&mut state.tracks) = tracks_all;
    let mut vias_all: Vec<Via> = state
        .vias
        .iter()
        .filter(|v| {
            !is_selected(&v.net)
                || v.locked
                || !matches!(v.origin, CopperOrigin::Auto | CopperOrigin::Stitch)
        })
        .cloned()
        .collect();
    vias_all.extend(vias);
    *Arc::make_mut(&mut state.vias) = vias_all;
}

/// Soft per-cell A* cost added near aggressor/victim copper (`< 3x` track width edge gap).
const COUPLE_PEN: u32 = 8;

/// Coupling class (mirrors `LintNoiseCoupling`): `2` = noisy (PWM*, GATE*, or SW/LX/PH-named or
/// `>= 1.5 A` nets touching an inductor `L*`, FET `Q*`, or IC pin aliased SW/PH/LX), `1` =
/// sensitive (FB*, VREF*, ADC*, XTAL*, ISENSE*, but not SPI/I2C/CLK buses), `0` = neutral.
#[inline(never)]
fn net_couple_class(state: &BoardState, net: &tracera_core::Net) -> u8 {
    let n = net.name.as_str();
    if BoardState::is_ground_net_name(n) {
        0
    } else if key_hit(n, "PWM|GATE", 1)
        || ((key_hit(n, "PH|SW|LX|BUCK_SW|SW_NODE|SW1|SW2|LX1|LX2", 0)
            || net.class.current_ma.is_some_and(|ma| ma >= 1_500))
            && net.pads.iter().any(|r| {
                matches!(r.refdes.as_bytes().first(), Some(b'L' | b'Q'))
                    || (r.refdes.starts_with('U')
                        && state.components.get(&r.refdes).is_some_and(|c| {
                            c.pin_aliases.iter().any(|(k, ids)| {
                                ids.contains(&r.pad_id) && key_hit(k, "SW|PH|LX", 0)
                            })
                        }))
            }))
    {
        2
    } else if key_hit(n, "FB|VREF|ADC|XTAL|ISENSE", 1)
        && (key_hit(n, "XTAL", 2) || !key_hit(n, "SCK|CLK|_CS|MOSI|MISO|SDA|SCL", 2))
    {
        1
    } else {
        0
    }
}

/// Temporarily raise `grid.history` by `COUPLE_PEN` (once per cell; caller removes it via
/// `out`) within `3x` track width of opposite-class copper so sensitive and noisy nets avoid hugging.
#[inline(never)]
fn stamp_coupling_penalty(
    grid: &mut RouteGrid,
    ctx: &RouteCtx<'_>,
    dyn_grid: &DynSegGrid,
    couple: &[(u16, u8)],
    out: &mut Vec<u32>,
) {
    let cls_of = |id: u16| couple.iter().find(|e| e.0 == id).map_or(0, |e| e.1);
    let mine = cls_of(ctx.net_id);
    if mine == 0 {
        return;
    }
    let sens = mine == 1;
    let n_dyn = dyn_grid.segs.len();
    let n_all = n_dyn + if sens { ctx.static_obs.len() } else { 0 };
    for i in 0..n_all {
        let tmp;
        let (ob, w_ref) = if i < n_dyn {
            let ds = &dyn_grid.segs[i];
            if ds.net_id == ctx.net_id || cls_of(ds.net_id) != 3 - mine {
                continue;
            }
            tmp = StaticObs {
                layer_mask: 1u8 << ds.layer.idx(),
                net_id: ds.net_id,
                bbox: ds.bbox.expand(ds.half_w),
                kind: StaticObsKind::FixedSeg {
                    a: ds.a,
                    b: ds.b,
                    half_w: ds.half_w,
                },
                clearance_nm: 0,
            };
            let w = if sens {
                ctx.full_w
            } else {
                ctx.full_w.min(2 * ds.half_w)
            };
            (&tmp, w)
        } else {
            let ob = &ctx.static_obs[i - n_dyn];
            if ob.net_id == 0 || ob.net_id == ctx.net_id || cls_of(ob.net_id) != 2 {
                continue;
            }
            (ob, ctx.full_w)
        };
        let band = (ctx.full_w / 2 + 3 * w_ref).min(2_000_000);
        let bb = ob.bbox.expand(band);
        let cx0 = ((bb.min_x - grid.ox).div_euclid(grid.step)).max(0) as usize;
        let cy0 = ((bb.min_y - grid.oy).div_euclid(grid.step)).max(0) as usize;
        let cx1 = ((bb.max_x - grid.ox).div_euclid(grid.step)).min(grid.cols as i64 - 1);
        let cy1 = ((bb.max_y - grid.oy).div_euclid(grid.step)).min(grid.rows as i64 - 1);
        if cx1 < 0 || cy1 < 0 {
            continue;
        }
        for cy in cy0..=cy1 as usize {
            for cx in cx0..=cx1 as usize {
                if static_obs_point_dist(grid.cell_pt(cx, cy), ob) >= band {
                    continue;
                }
                let ci = grid.idx(cx, cy);
                for li in 0..grid.n_layers {
                    // Set semantics: bit 31 marks a cell already collected (near k aggressors
                    // it still gets COUPLE_PEN once); history itself never exceeds 1500 + PEN
                    let h = &mut grid.history[li][ci];
                    if (ob.layer_mask >> li) & 1 != 0 && *h >> 31 == 0 {
                        *h = (*h + COUPLE_PEN) | 1 << 31;
                        out.push(((li as u32) << 28) | ci as u32);
                    }
                }
            }
        }
    }
    for &pc in out.iter() {
        grid.history[(pc >> 28) as usize][(pc & 0x0FFF_FFFF) as usize] &= !(1 << 31);
    }
}

/// Add (`add`) or remove the coupling overlay on deduped `cells` (`li << 28 | ci`). History
/// stays `<= 1500 + COUPLE_PEN`, so add/remove are exact inverses.
fn apply_couple_pen(grid: &mut RouteGrid, cells: &[u32], add: bool) {
    for &pc in cells {
        let h = &mut grid.history[(pc >> 28) as usize][(pc & 0x0FFF_FFFF) as usize];
        *h = if add {
            *h + COUPLE_PEN
        } else {
            *h - COUPLE_PEN
        };
    }
}

/// Pure-integer unit octilinear direction `(ux, uy)` and exact perpendicular offset vector
/// of distance `half_pitch` on `side` (`+1` = left, `-1` = right).
#[inline(never)]
fn octilinear_dir_offset(a: Pt, b: Pt, half_pitch: i64, side: i64) -> Option<((i64, i64), Pt)> {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let ax = dx.abs();
    let ay = dy.abs();
    if (ax == 0 && ay == 0) || (ax != 0 && ay != 0 && ax != ay) {
        return None;
    }
    let ux = dx.signum();
    let uy = dy.signum();
    let off = if ux != 0 && uy != 0 {
        let r_diag = ((half_pitch as i128 * 1_000_000_000 + 1_414_213_561) / 1_414_213_562) as i64;
        Pt::new(-uy * side * r_diag, ux * side * r_diag)
    } else {
        Pt::new(-uy * side * half_pitch, ux * side * half_pitch)
    };
    Some(((ux, uy), off))
}

#[inline(never)]
fn merge_collinear_pts(pts: &[Pt]) -> Vec<Pt> {
    let mut out: Vec<Pt> = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last().copied() == Some(p) {
            continue;
        }
        while out.len() >= 2 {
            let a = out[out.len() - 2];
            let b = out[out.len() - 1];
            let dx1 = b.x - a.x;
            let dy1 = b.y - a.y;
            let dx2 = p.x - b.x;
            let dy2 = p.y - b.y;
            if cross128(dx1, dy1, dx2, dy2) == 0 && dot128(dx1, dy1, dx2, dy2) > 0 {
                out.pop();
            } else {
                break;
            }
        }
        out.push(p);
    }
    out
}

/// Exact-integer mitered offset of an octilinear polyline by `half_pitch` on `side` (`+1`/`-1`).
/// Rejects acute bends and any miter fold/reversal so emitted tracks stay strictly octilinear.
#[inline(never)]
fn offset_octilinear_polyline(pts: &[Pt], half_pitch: i64, side: i64) -> Option<Vec<Pt>> {
    if pts.len() < 2 {
        return None;
    }
    let n_seg = pts.len() - 1;
    let mut dirs = Vec::with_capacity(n_seg);
    let mut offs = Vec::with_capacity(n_seg);
    for i in 0..n_seg {
        let (d, o) = octilinear_dir_offset(pts[i], pts[i + 1], half_pitch, side)?;
        dirs.push(d);
        offs.push(o);
    }
    let mut out = Vec::with_capacity(pts.len());
    out.push(Pt::new(pts[0].x + offs[0].x, pts[0].y + offs[0].y));
    for i in 1..n_seg {
        let d0 = dirs[i - 1];
        let d1 = dirs[i];
        if d0.0 * d1.0 + d0.1 * d1.1 < 0 {
            return None; // acute < 90° bend
        }
        let o0 = offs[i - 1];
        let o1 = offs[i];
        let denom = d0.0 * d1.1 - d0.1 * d1.0;
        if denom == 0 {
            out.push(Pt::new(pts[i].x + o0.x, pts[i].y + o0.y));
        } else {
            let num = (o1.x - o0.x) as i128 * d1.1 as i128 - (o1.y - o0.y) as i128 * d1.0 as i128;
            let t = (num / denom as i128) as i64;
            out.push(Pt::new(
                pts[i].x + o0.x + d0.0 * t,
                pts[i].y + o0.y + d0.1 * t,
            ));
        }
    }
    let last = n_seg;
    out.push(Pt::new(
        pts[last].x + offs[n_seg - 1].x,
        pts[last].y + offs[n_seg - 1].y,
    ));
    // Verify zero miter folds/reversals and exact octilinear alignment on every segment
    for i in 0..n_seg {
        let sdx = out[i + 1].x - out[i].x;
        let sdy = out[i + 1].y - out[i].y;
        let (ux, uy) = dirs[i];
        if dot128(sdx, sdy, ux, uy) <= 0 || cross128(sdx, sdy, ux, uy) != 0 {
            return None;
        }
    }
    Some(out)
}

#[inline(never)]
fn smooth_and_chamfer_centerline(
    grid: &RouteGrid,
    center_ctx: &RouteCtx<'_>,
    layer: Layer,
    raw_pts: Vec<Pt>,
    corridor_w: i64,
    half_pitch: i64,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
) -> Vec<Pt> {
    let mut cur = merge_collinear_pts(&raw_pts);
    // Pass A: octilinear shortcut smoothing (pins endpoints cur[0] and cur[last])
    for _ in 0..2 {
        if cur.len() < 3 {
            break;
        }
        let mut next = Vec::with_capacity(cur.len());
        next.push(cur[0]);
        let mut i = 1usize;
        let mut changed = false;
        while i + 1 < cur.len() {
            let a = *next.last().unwrap();
            let c = cur[i + 1];
            let prev_ok = next.len() < 2 || {
                let p = next[next.len() - 2];
                dot128(p.x - a.x, p.y - a.y, c.x - a.x, c.y - a.y) <= 0
            };
            let next_ok = i + 2 >= cur.len() || {
                let q = cur[i + 2];
                dot128(a.x - c.x, a.y - c.y, q.x - c.x, q.y - c.y) <= 0
            };
            if a != c
                && is_octilinear(a, c)
                && prev_ok
                && next_ok
                && dist_sq128(a, c) <= (4_000_000_i128).pow(2)
                && center_ctx.seg_is_clear(grid, layer, a, c, corridor_w, dyn_grid, dyn_vias, scratch)
            {
                changed = true;
                i += 1;
                continue;
            }
            next.push(cur[i]);
            i += 1;
        }
        next.push(*cur.last().unwrap());
        cur = merge_collinear_pts(&next);
        if !changed {
            break;
        }
    }
    // Pass B: chamfer 90° centerline bends into smooth 45° bends when corridor-clear
    // and both mitered offsets survive without inverting the chamfer segment.
    if cur.len() >= 3 {
        let pre_chamfer = cur.clone();
        let mut out = Vec::with_capacity(cur.len() + 4);
        out.push(cur[0]);
        let base_c = half_pitch.max(grid.step);
        for i in 1..(cur.len() - 1) {
            let prev = *out.last().unwrap();
            let v = cur[i];
            let nxt = cur[i + 1];
            let d0x = (v.x - prev.x).signum();
            let d0y = (v.y - prev.y).signum();
            let d1x = (nxt.x - v.x).signum();
            let d1y = (nxt.y - v.y).signum();
            if d0x * d1x + d0y * d1y == 0 && (d0x != 0 || d0y != 0) && (d1x != 0 || d1y != 0) {
                let ax0 = (v.x - prev.x).abs().max((v.y - prev.y).abs());
                let ax1 = (nxt.x - v.x).abs().max((nxt.y - v.y).abs());
                let is_diag = d0x != 0 && d0y != 0;
                // Inner miter offset trims a 90°->45°->90° diagonal by (2 - sqrt(2)) * half_pitch
                // per leg, and a 45°->H/V->45° segment (len 2c) by 2 * (sqrt(2) - 1) * half_pitch.
                let min_c = if is_diag {
                    (half_pitch * 415) / 1000 + 10_000
                } else {
                    (half_pitch * 586) / 1000 + 10_000
                };
                let target_c = if is_diag {
                    (base_c * 707) / 1000
                } else {
                    base_c
                };
                let c = target_c.min(ax0 / 3).min(ax1 / 3);
                if c >= min_c {
                    let p_before = Pt::new(v.x - d0x * c, v.y - d0y * c);
                    let p_after = Pt::new(v.x + d1x * c, v.y + d1y * c);
                    if is_octilinear(p_before, p_after)
                        && center_ctx.seg_is_clear(
                            grid, layer, p_before, p_after, corridor_w, dyn_grid, dyn_vias, scratch,
                        )
                    {
                        out.push(p_before);
                        out.push(p_after);
                        continue;
                    }
                }
            }
            out.push(v);
        }
        out.push(*cur.last().unwrap());
        let cand = merge_collinear_pts(&out);
        if offset_octilinear_polyline(&cand, half_pitch, 1).is_some()
            && offset_octilinear_polyline(&cand, half_pitch, -1).is_some()
        {
            cur = cand;
        } else {
            cur = pre_chamfer;
        }
    }
    cur
}

/// Build a clean 1- or 2-segment octilinear fan-out / fan-in stub between `pad_pos` and `trunk_pt`
/// meeting the adjacent trunk vertex `trunk_adj` at `>= 90°` (preferring collinear/135° alignment).
#[inline(never)]
fn build_diff_fan_stub(
    grid: &RouteGrid,
    ctx: &RouteCtx<'_>,
    layer: Layer,
    pad_pos: Pt,
    trunk_pt: Pt,
    trunk_adj: Pt,
    w_trunk: i64,
    is_end: bool,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
) -> Option<Vec<TrackSegment>> {
    if pad_pos == trunk_pt {
        return Some(Vec::new());
    }
    let dx = trunk_pt.x - pad_pos.x;
    let dy = trunk_pt.y - pad_pos.y;
    let mut cands: Vec<(u8, Vec<Pt>)> = Vec::with_capacity(5);
    if is_octilinear(pad_pos, trunk_pt) {
        cands.push((0, vec![pad_pos, trunk_pt]));
    } else {
        let m = dx.abs().min(dy.abs());
        let sx = dx.signum();
        let sy = dy.signum();
        let mid1 = Pt::new(pad_pos.x + sx * m, pad_pos.y + sy * m);
        let mid2 = Pt::new(trunk_pt.x - sx * m, trunk_pt.y - sy * m);
        cands.push((0, vec![pad_pos, mid1, trunk_pt]));
        // Collinear-entry 3-segment dogleg (straight off pad past sibling pads, 45° jog,
        // straight into trunk_pt) so bends right after trunk_pt never create tight pockets.
        if trunk_adj.x == trunk_pt.x && dy.abs() > dx.abs() {
            let e = (dy.abs() - dx.abs()) / 2;
            let p1 = Pt::new(pad_pos.x, pad_pos.y + sy * e);
            let p2 = Pt::new(trunk_pt.x, pad_pos.y + sy * (e + m));
            cands.push((0, vec![pad_pos, p1, p2, trunk_pt]));
        } else if trunk_adj.y == trunk_pt.y && dx.abs() > dy.abs() {
            let e = (dx.abs() - dy.abs()) / 2;
            let p1 = Pt::new(pad_pos.x + sx * e, pad_pos.y);
            let p2 = Pt::new(pad_pos.x + sx * (e + m), trunk_pt.y);
            cands.push((0, vec![pad_pos, p1, p2, trunk_pt]));
        }
        cands.push((0, vec![pad_pos, mid2, trunk_pt]));
        // Orthogonal L-bend fallbacks (prefer 45° candidates first via rank 1) for tight
        // side-entry channels (e.g. between SOT-23-6 / USBLC6 pad rows).
        cands.push((1, vec![pad_pos, Pt::new(trunk_pt.x, pad_pos.y), trunk_pt]));
        cands.push((1, vec![pad_pos, Pt::new(pad_pos.x, trunk_pt.y), trunk_pt]));
    }

    // Score each candidate by smoothness at trunk_pt (reject < 90° acute junctions!)
    let tx = trunk_adj.x - trunk_pt.x;
    let ty = trunk_adj.y - trunk_pt.y;
    let mut scored: Vec<(u8, u8, usize)> = Vec::new();
    for (idx, (kind_rank, poly)) in cands.iter().enumerate() {
        let prev = poly[poly.len() - 2];
        let vx = prev.x - trunk_pt.x;
        let vy = prev.y - trunk_pt.y;
        let dp = dot128(vx, vy, tx, ty);
        if dp > 0 {
            continue; // acute < 90° bend at trunk junction
        }
        let score = if cross128(vx, vy, tx, ty) == 0 && dp < 0 {
            0 // collinear continuation into trunk (ideal!)
        } else if dp < 0 {
            1 // smooth 135° bend
        } else {
            2 // 90° bend
        };
        scored.push((*kind_rank, score, idx));
    }
    for i in 1..scored.len() {
        let mut j = i;
        while j > 0 && scored[j] < scored[j - 1] {
            scored.swap(j, j - 1);
            j -= 1;
        }
    }

    let w_neck = ctx.seg_width_pts(layer, pad_pos, trunk_pt).min(w_trunk);
    let widths: &[i64] = if w_neck < w_trunk {
        &[w_trunk, w_neck]
    } else {
        &[w_trunk]
    };

    for &(_, _, idx) in &scored {
        let poly = &cands[idx].1;
        for &w_use in widths {
            let all_ok = poly.windows(2).all(|w2| {
                ctx.seg_is_clear(grid, layer, w2[0], w2[1], w_use, dyn_grid, dyn_vias, scratch)
            });
            if all_ok {
                let mut segs: Vec<TrackSegment> = poly
                    .windows(2)
                    .map(|w2| TrackSegment {
                        layer,
                        a: w2[0],
                        b: w2[1],
                        width_nm: w_use,
                        net: ctx.net.to_string(),
                        origin: CopperOrigin::Auto,
                        locked: false,
                    })
                    .collect();
                if is_end {
                    segs.reverse();
                    for s in &mut segs {
                        std::mem::swap(&mut s.a, &mut s.b);
                    }
                }
                return Some(segs);
            }
        }
    }
    None
}

#[inline(never)]
fn collect_breakout_candidates(
    grid: &RouteGrid,
    center_ctx: &RouteCtx<'_>,
    layer: Layer,
    tp: &PadTerminal,
    tn: &PadTerminal,
    other_mid: Pt,
    corridor_w: i64,
    clr: i64,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
) -> Vec<(usize, usize, (isize, isize), i64)> {
    let m = Pt::new((tp.pos.x + tn.pos.x) / 2, (tp.pos.y + tn.pos.y) / 2);
    let pad_sep = isqrt128(dist_sq128(tp.pos, tn.pos));
    let max_pad_r = tp.pad_w.max(tp.pad_h).max(tn.pad_w.max(tn.pad_h)) / 2;
    let d_min = (max_pad_r + corridor_w / 2 + clr + 125_000).max(pad_sep / 2 + 250_000);

    let px = tp.pos.x - tn.pos.x;
    let py = tp.pos.y - tn.pos.y;
    let tx = other_mid.x - m.x;
    let ty = other_mid.y - m.y;

    let mut dirs: [(u8, i128, usize, (isize, isize)); 4] = [
        (1isize, 0isize),
        (-1, 0),
        (0, 1),
        (0, -1),
    ]
    .map(|d| {
        let dot_p = dot128(d.0 as i64, d.1 as i64, px, py).abs();
        let cross_p = cross128(d.0 as i64, d.1 as i64, px, py).abs();
        let is_perp = if dot_p <= cross_p { 0u8 } else { 1u8 };
        let toward = dot128(d.0 as i64, d.1 as i64, tx, ty);
        (is_perp, toward, 0usize, d)
    });
    for (idx, item) in dirs.iter_mut().enumerate() {
        item.2 = idx;
    }
    for i in 1..dirs.len() {
        let mut j = i;
        while j > 0 {
            let a = &dirs[j];
            let b = &dirs[j - 1];
            let lt = a.0 < b.0 || (a.0 == b.0 && (a.1 > b.1 || (a.1 == b.1 && a.2 < b.2)));
            if !lt {
                break;
            }
            dirs.swap(j, j - 1);
            j -= 1;
        }
    }

    let dists = [
        d_min,
        d_min + 500_000,
        d_min + 1_250_000,
        (d_min - 250_000).max(350_000),
    ];
    let mut out: Vec<(usize, usize, (isize, isize), i64)> = Vec::new();
    let enforce_exit = tp.out_dir == tn.out_dir && tp.out_dir != Pt::new(0, 0) && tp.out_half == 0;
    for &(_, _, _, dir) in &dirs {
        if enforce_exit
            && dot128(dir.0 as i64, dir.1 as i64, tp.out_dir.x, tp.out_dir.y) <= 0
        {
            continue;
        }
        let along_pen = if dot128(dir.0 as i64, dir.1 as i64, px, py).abs()
            > cross128(dir.0 as i64, dir.1 as i64, px, py).abs()
        {
            4_000_000
        } else {
            0
        };
        let mut found_for_dir = 0usize;
        for &dist in &dists {
            let raw = Pt::new(m.x + dir.0 as i64 * dist, m.y + dir.1 as i64 * dist);
            let (cx, cy) = grid.pt_to_cell(raw);
            let nx = cx + dir.0;
            let ny = cy + dir.1;
            if cx < 1
                || cy < 1
                || (cx as usize) >= grid.cols - 1
                || (cy as usize) >= grid.rows - 1
                || nx < 1
                || ny < 1
                || (nx as usize) >= grid.cols - 1
                || (ny as usize) >= grid.rows - 1
            {
                continue;
            }
            let (ux, uy) = (cx as usize, cy as usize);
            if out.iter().any(|&(x, y, d, _)| x == ux && y == uy && d == dir) {
                continue;
            }
            let b_pt = grid.cell_pt(ux, uy);
            let b_next = grid.cell_pt(nx as usize, ny as usize);
            if center_ctx.seg_is_clear(grid, layer, b_pt, b_next, corridor_w, dyn_grid, dyn_vias, scratch)
            {
                out.push((ux, uy, dir, dist + along_pen));
                found_for_dir += 1;
                if found_for_dir >= 2 || out.len() >= 10 {
                    break;
                }
            }
        }
        if out.len() >= 10 {
            break;
        }
    }
    // Side-channel fallback breakouts (e.g. entering between SOT-23-6 / USBLC6 pad rows when
    // a center pin like GND sits between the differential pins).
    if pad_sep >= 1_200_000 {
        let (perp_axis, along_axis): ((isize, isize), (isize, isize)) = if px.abs() >= py.abs() {
            ((0, 1), (1, 0))
        } else {
            ((1, 0), (0, 1))
        };
        let side_off = max_pad_r + corridor_w / 2 + clr + 100_000;
        let along_dist = pad_sep / 2 + 550_000;
        let perp_order: [isize; 2] =
            if dot128(perp_axis.0 as i64, perp_axis.1 as i64, tx, ty) >= 0 {
                [1, -1]
            } else {
                [-1, 1]
            };
        for s_perp in perp_order {
            for s_along in [1isize, -1isize] {
                let dir = (along_axis.0 * s_along, along_axis.1 * s_along);
                let raw = Pt::new(
                    m.x + perp_axis.0 as i64 * s_perp as i64 * side_off
                        + dir.0 as i64 * along_dist,
                    m.y + perp_axis.1 as i64 * s_perp as i64 * side_off
                        + dir.1 as i64 * along_dist,
                );
                let (cx, cy) = grid.pt_to_cell(raw);
                let nx = cx + dir.0;
                let ny = cy + dir.1;
                if cx < 1
                    || cy < 1
                    || (cx as usize) >= grid.cols - 1
                    || (cy as usize) >= grid.rows - 1
                    || nx < 1
                    || ny < 1
                    || (nx as usize) >= grid.cols - 1
                    || (ny as usize) >= grid.rows - 1
                {
                    continue;
                }
                let (ux, uy) = (cx as usize, cy as usize);
                if out.iter().any(|&(x, y, d, _)| x == ux && y == uy && d == dir) {
                    continue;
                }
                let b_pt = grid.cell_pt(ux, uy);
                let b_next = grid.cell_pt(nx as usize, ny as usize);
                if center_ctx.seg_is_clear(
                    grid, layer, b_pt, b_next, corridor_w, dyn_grid, dyn_vias, scratch,
                ) {
                    // Penalize side-channel breakouts behind all direct perpendicular breakouts
                    // so clean straight-out breakouts (e.g. 2.54mm headers) are always preferred!
                    out.push((ux, uy, dir, side_off + along_dist + 10_000_000));
                    if out.len() >= 12 {
                        break;
                    }
                }
            }
            if out.len() >= 12 {
                break;
            }
        }
    }
    out
}

/// Strictly validate emitted coupled differential-pair traces:
/// continuous endpoints, obstacle clearance, pair-to-pair clearance (`>= clr`, zero crossing),
/// and per-trace `>= 90°` bends + self-clearance.
#[inline(never)]
fn validate_coupled_pair(
    grid: &RouteGrid,
    ctx_p: &RouteCtx<'_>,
    ctx_n: &RouteCtx<'_>,
    tp0: Pt,
    tp1: Pt,
    tn0: Pt,
    tn1: Pt,
    segs_p: &[TrackSegment],
    segs_n: &[TrackSegment],
    clr: i64,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
) -> bool {
    let mut check_chain = |segs: &[TrackSegment], start: Pt, end: Pt, ctx: &RouteCtx<'_>| -> bool {
        if segs.is_empty() || segs[0].a != start || segs[segs.len() - 1].b != end {
            return false;
        }
        for i in 0..segs.len() {
            let s = &segs[i];
            if s.a == s.b {
                return false;
            }
            if !ctx.seg_is_clear(grid, s.layer, s.a, s.b, s.width_nm, dyn_grid, dyn_vias, scratch) {
                return false;
            }
            if i + 1 < segs.len() {
                if s.b != segs[i + 1].a {
                    return false;
                }
                let v1 = s.a.sub(s.b);
                let v2 = segs[i + 1].b.sub(segs[i + 1].a);
                if dot128(v1.x, v1.y, v2.x, v2.y) > 0 {
                    return false; // acute < 90° bend
                }
            }
            let di = s.b.sub(s.a);
            for j in (i + 2)..segs.len() {
                if s.layer != segs[j].layer {
                    continue;
                }
                if j == i + 2 && segs[i + 1].layer == s.layer {
                    let dj = segs[j].b.sub(segs[j].a);
                    if dot128(di.x, di.y, dj.x, dj.y) >= 0 {
                        continue;
                    }
                }
                let req = if j == i + 2 && segs[i + 1].layer == s.layer {
                    // Same-net 135°->90° chamfer corners (e.g. 500 um cap) only need clean
                    // non-overlapping fab spacing (>= 100 um) rather than foreign-net clearance.
                    s.width_nm / 2 + segs[j].width_nm / 2 + clr.min(100_000)
                } else {
                    s.width_nm / 2 + segs[j].width_nm / 2 + clr
                };
                if segment_to_segment_dist_sq(s.a, s.b, segs[j].a, segs[j].b)
                    < (req as i128) * (req as i128)
                {
                    return false;
                }
            }
        }
        true
    };
    if !check_chain(segs_p, tp0, tp1, ctx_p) || !check_chain(segs_n, tn0, tn1, ctx_n) {
        return false;
    }
    // Pair-to-pair clearance & zero crossing check
    for sp in segs_p {
        for sn in segs_n {
            if sp.layer != sn.layer {
                continue;
            }
            let req = sp.width_nm / 2 + sn.width_nm / 2 + clr;
            if segment_to_segment_dist_sq(sp.a, sp.b, sn.a, sn.b) < (req as i128) * (req as i128) {
                return false;
            }
        }
    }
    true
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
#[inline(never)]
fn build_polarity_crossover(
    grid: &RouteGrid,
    ctx_p: &RouteCtx<'_>,
    ctx_n: &RouteCtx<'_>,
    layer: Layer,
    center_pts: &[Pt],
    left_pts: &[Pt],
    right_pts: &[Pt],
    half_pitch: i64,
    p_is_left_start: bool,
    w_trunk: i64,
    clr: i64,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
) -> Option<(Vec<TrackSegment>, Vec<TrackSegment>, Vec<Via>)> {
    if grid.n_layers < 2 || center_pts.len() < 2 {
        return None;
    }
    let mut hv_segs: Vec<(i64, usize)> = Vec::new();
    for k in 0..(center_pts.len() - 1) {
        let a = center_pts[k];
        let b = center_pts[k + 1];
        if a.x == b.x || a.y == b.y {
            hv_segs.push(((b.x - a.x).abs() + (b.y - a.y).abs(), k));
        }
    }
    if hv_segs.is_empty() {
        return None;
    }
    hv_segs.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1)));

    let mut swap_layers: Vec<(u32, usize)> = (0..grid.n_layers)
        .filter(|&li| li != layer.idx())
        .map(|li| (ctx_p.layer_mult[li], li))
        .collect();
    swap_layers.sort();

    let (p_pre_src, n_pre_src, p_post_src, n_post_src) = if p_is_left_start {
        (left_pts, right_pts, right_pts, left_pts)
    } else {
        (right_pts, left_pts, left_pts, right_pts)
    };
    let sp: i64 = if p_is_left_start { 1 } else { -1 };
    let sn: i64 = -sp;
    let v_od = ctx_p.v_od.max(ctx_n.v_od);
    let v_drill = ctx_p.v_drill.max(ctx_n.v_drill);
    let min_dd = ctx_p.min_drill_diff.max(ctx_n.min_drill_diff);
    let make_seg = |l: Layer, a: Pt, b: Pt, w: i64, net: &str| TrackSegment {
        layer: l,
        a,
        b,
        width_nm: w,
        net: net.to_string(),
        origin: CopperOrigin::Auto,
        locked: false,
    };

    for &(_, sli) in &swap_layers {
        let swap_layer = Layer::from_idx(sli).unwrap();
        let w_swap = ctx_p.full_w_on(swap_layer).max(ctx_n.full_w_on(swap_layer));
        let req_via_to_diag = v_od / 2 + w_trunk.max(w_swap) / 2 + clr + 50_000;
        let d_out_diag = ((req_via_to_diag as i128 * 1000 + 1413) / 1414) as i64;
        let d_out_flat = (req_via_to_diag + 1) / 2;
        let min_v12 = v_drill + min_dd + 50_000;
        let d_out_v = ((min_v12 as i128 * 1000 + 2827) / 2828) as i64;
        let d_out_raw = d_out_diag
            .max(d_out_flat)
            .max(d_out_v)
            .max(half_pitch + 100_000);
        let d_out = ((d_out_raw + 999) / 1000) * 1000;
        let m = d_out - half_pitch;
        // Ensure same-net entry corner p0/n0 stays >= w_trunk + clr from the crossing diagonal p2->p3 / n2->n3.
        let req_p0_diag = (((w_trunk + clr) as i128 * 1415) / 1000) as i64 + 10_000;
        let d_flat = ((req_p0_diag - 2 * m).max(0) + 999) / 1000 * 1000;
        let half_span = m + d_flat + d_out;

        for &(seg_len, k) in &hv_segs {
            if seg_len < 2 * half_span + 200_000 {
                continue;
            }
            let a = center_pts[k];
            let b = center_pts[k + 1];
            let u = Pt::new((b.x - a.x).signum(), (b.y - a.y).signum());
            let v = Pt::new(-u.y, u.x); // +90° CCW = left of u
            let dot_u = |p: Pt, q: Pt| (q.x - p.x) * u.x + (q.y - p.y) * u.y;
            let at_uv = |mid: Pt, du: i64, dv: i64| {
                Pt::new(mid.x + du * u.x + dv * v.x, mid.y + du * u.y + dv * v.y)
            };

            let mid0 = seg_len / 2;
            let lo = half_span + 100_000;
            let hi = seg_len - half_span - 100_000;
            let shifts: [i64; 5] = [0, -1_000_000, 1_000_000, -2_000_000, 2_000_000];
            for shift in shifts {
                let s_pos = (mid0 + shift).clamp(lo, hi);
                let mid = Pt::new(a.x + u.x * s_pos, a.y + u.y * s_pos);
                let p0 = at_uv(mid, -half_span, sp * half_pitch);
                let p5 = at_uv(mid, half_span, sn * half_pitch);
                let n0 = at_uv(mid, -half_span, sn * half_pitch);
                let n5 = at_uv(mid, half_span, sp * half_pitch);
                // Ensure splice lies strictly inside both offset segments (after miter trims)
                if dot_u(p_pre_src[k], p0) < 0
                    || dot_u(p0, p_pre_src[k + 1]) < 0
                    || dot_u(n_pre_src[k], n0) < 0
                    || dot_u(n0, n_pre_src[k + 1]) < 0
                    || dot_u(p_post_src[k], p5) < 0
                    || dot_u(p5, p_post_src[k + 1]) < 0
                    || dot_u(n_post_src[k], n5) < 0
                    || dot_u(n5, n_post_src[k + 1]) < 0
                {
                    continue;
                }
                let p1 = at_uv(mid, -(d_flat + d_out), sp * d_out);
                let p2 = at_uv(mid, -d_out, sp * d_out);
                let p3 = at_uv(mid, d_out, sn * d_out);
                let p4 = at_uv(mid, d_flat + d_out, sn * d_out);

                let n1 = at_uv(mid, -(d_flat + d_out), sn * d_out);
                let n2 = at_uv(mid, -d_out, sn * d_out);
                let n3 = at_uv(mid, d_out, sp * d_out);
                let n4 = at_uv(mid, d_flat + d_out, sp * d_out);

                if !ctx_p.via_is_clear(grid, p2, dyn_grid, dyn_vias, scratch)
                    || !ctx_p.via_is_clear(grid, p3, dyn_grid, dyn_vias, scratch)
                {
                    continue;
                }
                let cross_p = [
                    make_seg(layer, p0, p1, w_trunk, ctx_p.net),
                    make_seg(layer, p1, p2, w_trunk, ctx_p.net),
                    make_seg(swap_layer, p2, p3, w_swap, ctx_p.net),
                    make_seg(layer, p3, p4, w_trunk, ctx_p.net),
                    make_seg(layer, p4, p5, w_trunk, ctx_p.net),
                ];
                let cross_n = [
                    make_seg(layer, n0, n1, w_trunk, ctx_n.net),
                    make_seg(layer, n1, n2, w_trunk, ctx_n.net),
                    make_seg(layer, n2, n3, w_trunk, ctx_n.net),
                    make_seg(layer, n3, n4, w_trunk, ctx_n.net),
                    make_seg(layer, n4, n5, w_trunk, ctx_n.net),
                ];
                if !cross_p.iter().all(|s| {
                    ctx_p.seg_is_clear(grid, s.layer, s.a, s.b, s.width_nm, dyn_grid, dyn_vias, scratch)
                }) || !cross_n.iter().all(|s| {
                    ctx_n.seg_is_clear(grid, s.layer, s.a, s.b, s.width_nm, dyn_grid, dyn_vias, scratch)
                }) {
                    continue;
                }

                let mut segs_p = Vec::new();
                for i in 0..k {
                    segs_p.push(make_seg(layer, p_pre_src[i], p_pre_src[i + 1], w_trunk, ctx_p.net));
                }
                if p_pre_src[k] != p0 {
                    segs_p.push(make_seg(layer, p_pre_src[k], p0, w_trunk, ctx_p.net));
                }
                segs_p.extend(cross_p.into_iter().filter(|s| s.a != s.b));
                if p5 != p_post_src[k + 1] {
                    segs_p.push(make_seg(layer, p5, p_post_src[k + 1], w_trunk, ctx_p.net));
                }
                for i in (k + 1)..(p_post_src.len() - 1) {
                    segs_p.push(make_seg(layer, p_post_src[i], p_post_src[i + 1], w_trunk, ctx_p.net));
                }

                let mut segs_n = Vec::new();
                for i in 0..k {
                    segs_n.push(make_seg(layer, n_pre_src[i], n_pre_src[i + 1], w_trunk, ctx_n.net));
                }
                if n_pre_src[k] != n0 {
                    segs_n.push(make_seg(layer, n_pre_src[k], n0, w_trunk, ctx_n.net));
                }
                segs_n.extend(cross_n.into_iter().filter(|s| s.a != s.b));
                if n5 != n_post_src[k + 1] {
                    segs_n.push(make_seg(layer, n5, n_post_src[k + 1], w_trunk, ctx_n.net));
                }
                for i in (k + 1)..(n_post_src.len() - 1) {
                    segs_n.push(make_seg(layer, n_post_src[i], n_post_src[i + 1], w_trunk, ctx_n.net));
                }

                let vias_p = vec![
                    Via::through(p2, ctx_p.v_drill, ctx_p.v_od, ctx_p.net.to_string(), CopperOrigin::Auto),
                    Via::through(p3, ctx_p.v_drill, ctx_p.v_od, ctx_p.net.to_string(), CopperOrigin::Auto),
                ];
                return Some((segs_p, segs_n, vias_p));
            }
        }
    }
    None
}

/// Deterministic coupled dual-track routing pass for point-to-point (2-pad) differential pairs.
/// Routes a centerline with an expanded coupled corridor clearance on the best available layer,
/// offsets left/right by `±pitch/2` with exact 45° mitered bends and clean fan-out/fan-in stubs,
/// inserts a symmetric 2-via polarity crossover when P/N parity swaps across `>= 2L`,
/// and validates zero DRC/crossing violations before returning (falling back cleanly to single-ended
/// A* on congested boards).
#[allow(clippy::type_complexity)]
#[inline(never)]
fn route_coupled_diff_pair(
    grid: &mut RouteGrid,
    ctx_p: &RouteCtx<'_>,
    ctx_n: &RouteCtx<'_>,
    terms_p: &[PadTerminal],
    terms_n: &[PadTerminal],
    target_gap_nm: i64,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
    global_pops: &mut usize,
    pair_pop_cap: usize,
    global_pop_limit: usize,
) -> Option<(Vec<TrackSegment>, Vec<TrackSegment>, Vec<Via>, Vec<Via>)> {
    route_coupled_diff_pair_ex(
        grid,
        ctx_p,
        ctx_n,
        terms_p,
        terms_n,
        target_gap_nm,
        false,
        dyn_grid,
        dyn_vias,
        scratch,
        global_pops,
        pair_pop_cap,
        global_pop_limit,
    )
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
#[inline(never)]
fn route_coupled_diff_pair_ex(
    grid: &mut RouteGrid,
    ctx_p: &RouteCtx<'_>,
    ctx_n: &RouteCtx<'_>,
    terms_p: &[PadTerminal],
    terms_n: &[PadTerminal],
    target_gap_nm: i64,
    swap_via_on_n: bool,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
    global_pops: &mut usize,
    pair_pop_cap: usize,
    global_pop_limit: usize,
) -> Option<(Vec<TrackSegment>, Vec<TrackSegment>, Vec<Via>, Vec<Via>)> {
    if terms_p.len() != 2 || terms_n.len() != 2 {
        return None;
    }
    // 1. Pair start (p0, n0) and end (p1, n1) terminals by closest geometric pairing
    let d_same = isqrt128(dist_sq128(terms_p[0].pos, terms_n[0].pos))
        + isqrt128(dist_sq128(terms_p[1].pos, terms_n[1].pos));
    let d_swap = isqrt128(dist_sq128(terms_p[0].pos, terms_n[1].pos))
        + isqrt128(dist_sq128(terms_p[1].pos, terms_n[0].pos));
    let (tp0, tp1) = (terms_p[0], terms_p[1]);
    let (tn0, tn1) = if d_same <= d_swap {
        (terms_n[0], terms_n[1])
    } else {
        (terms_n[1], terms_n[0])
    };

    let clr = ctx_p.clr.max(ctx_n.clr);
    let gap_nm = target_gap_nm.max(clr);

    let m0 = Pt::new((tp0.pos.x + tn0.pos.x) / 2, (tp0.pos.y + tn0.pos.y) / 2);
    let m1 = Pt::new((tp1.pos.x + tn1.pos.x) / 2, (tp1.pos.y + tn1.pos.y) / 2);

    // Order candidate layers by lowest layer_mult (unpoured signal layers before planes!)
    let mut layer_order: Vec<(u32, usize)> = (0..grid.n_layers)
        .filter(|&li| {
            let bit = 1u8 << li;
            (tp0.layer_mask & bit) != 0
                && (tn0.layer_mask & bit) != 0
                && (tp1.layer_mask & bit) != 0
                && (tn1.layer_mask & bit) != 0
        })
        .map(|li| (ctx_p.layer_mult[li], li))
        .collect();
    for i in 1..layer_order.len() {
        let mut j = i;
        while j > 0 && layer_order[j] < layer_order[j - 1] {
            layer_order.swap(j, j - 1);
            j -= 1;
        }
    }

    const DIRS: [(isize, isize, u32); 8] = [
        (1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10),
        (1, 1, 14), (-1, 1, 14), (1, -1, 14), (-1, -1, 14),
    ];
    let c_pop_cap = pair_pop_cap.min(18_000);

    for (_, li) in layer_order {
        let layer = Layer::from_idx(li).unwrap();
        let w = ctx_p.full_w_on(layer).max(ctx_n.full_w_on(layer));
        let pitch = w + gap_nm;
        let half_pitch = (pitch + 1) / 2;
        let miter_margin = (half_pitch / 8).max(20_000);
        let corridor_w = 2 * (half_pitch + miter_margin) + w;

        // Centerline RouteCtx with net_id = 0 (never skips ANY pad/obstacle!)
        let center_ctx = RouteCtx {
            net_id: 0,
            full_w: corridor_w,
            neck_w: corridor_w,
            layer_widths: [corridor_w; 8],
            clr,
            ..*ctx_p
        };
        let starts = collect_breakout_candidates(
            grid, &center_ctx, layer, &tp0, &tn0, m1, corridor_w, clr, dyn_grid, dyn_vias, scratch,
        );
        let ends = collect_breakout_candidates(
            grid, &center_ctx, layer, &tp1, &tn1, m0, corridor_w, clr, dyn_grid, dyn_vias, scratch,
        );
        if starts.is_empty() || ends.is_empty() {
            continue;
        }

        // Pair start & end breakouts: rank 0 preserves planar P/N parity (0 vias preferred),
        // rank 1 permits polarity-swapped pairs via a compact symmetric 2-via crossover on >= 2L.
        let mut pairs: Vec<(u8, i64, usize, usize, bool)> = Vec::new();
        for (si, &(sx, sy, sdir, sdist)) in starts.iter().enumerate() {
            let s0 = cross128(
                sdir.0 as i64,
                sdir.1 as i64,
                tp0.pos.x - tn0.pos.x,
                tp0.pos.y - tn0.pos.y,
            )
            .signum();
            let sp = grid.cell_pt(sx, sy);
            for (ei, &(ex, ey, edir, edist)) in ends.iter().enumerate() {
                let entry_dir = (-edir.0, -edir.1);
                let s1 = cross128(
                    entry_dir.0 as i64,
                    entry_dir.1 as i64,
                    tp1.pos.x - tn1.pos.x,
                    tp1.pos.y - tn1.pos.y,
                )
                .signum();
                let need_swap = s0 != 0 && s1 != 0 && s0 != s1;
                if need_swap && grid.n_layers < 2 {
                    continue;
                }
                let rank = if need_swap { 1u8 } else { 0u8 };
                let ep = grid.cell_pt(ex, ey);
                let score = isqrt128(dist_sq128(sp, ep)) + sdist + edist;
                pairs.push((rank, score, si, ei, need_swap));
            }
        }
        for i in 1..pairs.len() {
            let mut j = i;
            while j > 0 && pairs[j] < pairs[j - 1] {
                pairs.swap(j, j - 1);
                j -= 1;
            }
        }

        let mut tried_noswap = 0usize;
        let mut tried_swap = 0usize;
        for &(_, _, si, ei, need_swap) in &pairs {
            if need_swap {
                if tried_swap >= 16 {
                    continue;
                }
                tried_swap += 1;
            } else {
                if tried_noswap >= 16 {
                    continue;
                }
                tried_noswap += 1;
            }
            if *global_pops >= global_pop_limit {
                return None;
            }
            let (sx, sy, sdir, _) = starts[si];
            let (ex, ey, edir, _) = ends[ei];
            let entry_dir = (-edir.0, -edir.1);
            // Extend launch/landing stubs to at least `half_pitch + grid.step` when clear so a
            // 90° bend right at the stub junction never folds the inner miter offset.
            let target_run = ((half_pitch + grid.step) / grid.step).clamp(1, 3) as isize;
            let advance_clear = |bx: usize, by: usize, dir: (isize, isize), scratch: &mut Scratch| -> (usize, usize) {
                let mut cur_x = (bx as isize + dir.0) as usize;
                let mut cur_y = (by as isize + dir.1) as usize;
                for _ in 1..target_run {
                    let nx = cur_x as isize + dir.0;
                    let ny = cur_y as isize + dir.1;
                    if nx < 1
                        || ny < 1
                        || (nx as usize) >= grid.cols - 1
                        || (ny as usize) >= grid.rows - 1
                    {
                        break;
                    }
                    let a = grid.cell_pt(cur_x, cur_y);
                    let b = grid.cell_pt(nx as usize, ny as usize);
                    if !center_ctx.seg_is_clear(grid, layer, a, b, corridor_w, dyn_grid, dyn_vias, scratch) {
                        break;
                    }
                    cur_x = nx as usize;
                    cur_y = ny as usize;
                }
                (cur_x, cur_y)
            };
            let (s1x, s1y) = advance_clear(sx, sy, sdir, scratch);
            let (e1x, e1y) = advance_clear(ex, ey, edir, scratch);

            // Single-layer centerline A* from (s1x, s1y) to (e1x, e1y)
            let search_ep = grid.next_epoch();
            let sci0 = grid.idx(sx, sy);
            let sci1 = grid.idx(s1x, s1y);
            grid.epoch[li][sci0] = search_ep;
            grid.g_cost[li][sci0] = 0;
            grid.parent[li][sci0] = u32::MAX;

            // Reuse exact BinaryHeap tuple type from route_reversed_multi_terminal for zero extra codegen!
            let mut heap: BinaryHeap<Reverse<(u32, Reverse<u32>, usize, usize, usize)>> =
                BinaryHeap::new();
            grid.epoch[li][sci1] = search_ep;
            grid.g_cost[li][sci1] = 10;
            grid.parent[li][sci1] = ((li as u32) << 28) | (sci0 as u32);
            let h0 = octile_h(s1x, s1y, e1x as isize, e1y as isize);
            heap.push(Reverse((10 + h0 * 5 / 4, Reverse(10), li, s1y, s1x)));

            let mut pops = 0usize;
            let mut hit = false;
            while let Some(Reverse((_, Reverse(g), _, cy, cx))) = heap.pop() {
                let ci = grid.idx(cx, cy);
                if g > grid.g_cost[li][ci] {
                    continue;
                }
                pops += 1;
                *global_pops += 1;
                if pops > c_pop_cap || *global_pops > global_pop_limit {
                    break;
                }
                let par = grid.parent[li][ci];
                let prev_dir: Option<(isize, isize)> = if par != u32::MAX {
                    let pci = (par & 0x0FFF_FFFF) as usize;
                    let px = (pci % grid.cols) as isize;
                    let py = (pci / grid.cols) as isize;
                    Some(((cx as isize - px).signum(), (cy as isize - py).signum()))
                } else {
                    None
                };
                if cx == e1x && cy == e1y {
                    let ok_entry = prev_dir
                        .is_none_or(|(pdx, pdy)| pdx * entry_dir.0 + pdy * entry_dir.1 >= 0);
                    if ok_entry {
                        hit = true;
                        break;
                    }
                }
                let cur_pt = grid.cell_pt(cx, cy);
                for &(dx, dy, base_step) in &DIRS {
                    let nx = cx as isize + dx;
                    let ny = cy as isize + dy;
                    if nx < 1
                        || nx >= grid.cols as isize - 1
                        || ny < 1
                        || ny >= grid.rows as isize - 1
                    {
                        continue;
                    }
                    let bend_pen = match prev_dir {
                        Some((pdx, pdy)) if pdx * dx + pdy * dy < 0 => continue, // no acute turns!
                        Some((pdx, pdy)) if pdx == dx && pdy == dy => 0,
                        Some((pdx, pdy)) if pdx * dx + pdy * dy > 0 => 16, // prefer 45° bends
                        Some(_) => 36,                                     // discourage 90° bends
                        None => 0,
                    };
                    let (ux, uy) = (nx as usize, ny as usize);
                    if ux == e1x && uy == e1y && dx * entry_dir.0 + dy * entry_dir.1 < 0 {
                        continue; // never poison goal cell g_cost with an acute entry direction
                    }
                    let nci = grid.idx(ux, uy);
                    let ng = g.saturating_add(base_step + bend_pen + grid.history[li][nci]);
                    if grid.epoch[li][nci] == search_ep && ng >= grid.g_cost[li][nci] {
                        continue;
                    }
                    let next_pt = grid.cell_pt(ux, uy);
                    if !center_ctx.seg_is_clear(
                        grid, layer, cur_pt, next_pt, corridor_w, dyn_grid, dyn_vias, scratch,
                    ) {
                        continue;
                    }
                    grid.epoch[li][nci] = search_ep;
                    grid.g_cost[li][nci] = ng;
                    grid.parent[li][nci] = ((li as u32) << 28) | (ci as u32);
                    let h = octile_h(ux, uy, e1x as isize, e1y as isize);
                    heap.push(Reverse((ng.saturating_add(h * 5 / 4), Reverse(ng), li, uy, ux)));
                }
            }
            if !hit {
                continue;
            }

            // Reconstruct centerline polyline: b0 -> b0_next -> ... -> b1_prev -> b1
            let mut raw_pts = Vec::new();
            raw_pts.push(grid.cell_pt(ex, ey));
            let mut cur_ci = grid.idx(e1x, e1y);
            loop {
                let cx = cur_ci % grid.cols;
                let cy = cur_ci / grid.cols;
                raw_pts.push(grid.cell_pt(cx, cy));
                let p = grid.parent[li][cur_ci];
                if p == u32::MAX {
                    break;
                }
                cur_ci = (p & 0x0FFF_FFFF) as usize;
            }
            raw_pts.reverse();

            let center_pts = smooth_and_chamfer_centerline(
                grid,
                &center_ctx,
                layer,
                raw_pts,
                corridor_w,
                half_pitch,
                dyn_grid,
                dyn_vias,
                scratch,
            );
            if center_pts.len() < 2 {
                continue;
            }

            let Some(left_pts) = offset_octilinear_polyline(&center_pts, half_pitch, 1) else {
                continue;
            };
            let Some(right_pts) = offset_octilinear_polyline(&center_pts, half_pitch, -1) else {
                continue;
            };

            // Determine P/N side assignment from start (or end) pad orientation
            let s_start = cross128(
                center_pts[1].x - center_pts[0].x,
                center_pts[1].y - center_pts[0].y,
                tp0.pos.x - tn0.pos.x,
                tp0.pos.y - tn0.pos.y,
            );
            let s_end = cross128(
                center_pts[center_pts.len() - 1].x - center_pts[center_pts.len() - 2].x,
                center_pts[center_pts.len() - 1].y - center_pts[center_pts.len() - 2].y,
                tp1.pos.x - tn1.pos.x,
                tp1.pos.y - tn1.pos.y,
            );
            let p_is_left = if s_start != 0 {
                s_start > 0
            } else {
                s_end >= 0
            };
            let (p_trunk_segs, n_trunk_segs, vias_p, vias_n) = if need_swap {
                let res = if swap_via_on_n {
                    build_polarity_crossover(
                        grid,
                        ctx_n,
                        ctx_p,
                        layer,
                        &center_pts,
                        &left_pts,
                        &right_pts,
                        half_pitch,
                        !p_is_left,
                        w,
                        clr,
                        dyn_grid,
                        dyn_vias,
                        scratch,
                    )
                    .map(|(pts_n, pts_p, vn)| (pts_p, pts_n, Vec::new(), vn))
                } else {
                    build_polarity_crossover(
                        grid,
                        ctx_p,
                        ctx_n,
                        layer,
                        &center_pts,
                        &left_pts,
                        &right_pts,
                        half_pitch,
                        p_is_left,
                        w,
                        clr,
                        dyn_grid,
                        dyn_vias,
                        scratch,
                    )
                    .map(|(pts_p, pts_n, vp)| (pts_p, pts_n, vp, Vec::new()))
                };
                let Some(xover) = res else {
                    continue;
                };
                xover
            } else {
                let (pt, nt) = if p_is_left {
                    (&left_pts, &right_pts)
                } else {
                    (&right_pts, &left_pts)
                };
                let to_segs = |trunk: &[Pt], net_name: &str| -> Vec<TrackSegment> {
                    trunk
                        .windows(2)
                        .map(|w2| TrackSegment {
                            layer,
                            a: w2[0],
                            b: w2[1],
                            width_nm: w,
                            net: net_name.to_string(),
                            origin: CopperOrigin::Auto,
                            locked: false,
                        })
                        .collect()
                };
                (to_segs(pt, ctx_p.net), to_segs(nt, ctx_n.net), Vec::new(), Vec::new())
            };
            if p_trunk_segs.is_empty() || n_trunk_segs.is_empty() {
                continue;
            }
            let p_t0 = p_trunk_segs[0].a;
            let p_t1 = p_trunk_segs[0].b;
            let p_tn = p_trunk_segs[p_trunk_segs.len() - 1].b;
            let p_tp = p_trunk_segs[p_trunk_segs.len() - 1].a;
            let n_t0 = n_trunk_segs[0].a;
            let n_t1 = n_trunk_segs[0].b;
            let n_tn = n_trunk_segs[n_trunk_segs.len() - 1].b;
            let n_tp = n_trunk_segs[n_trunk_segs.len() - 1].a;

            let Some(p_start_stub) = build_diff_fan_stub(
                grid, ctx_p, layer, tp0.pos, p_t0, p_t1, w, false, dyn_grid, dyn_vias, scratch,
            ) else {
                continue;
            };
            let Some(n_start_stub) = build_diff_fan_stub(
                grid, ctx_n, layer, tn0.pos, n_t0, n_t1, w, false, dyn_grid, dyn_vias, scratch,
            ) else {
                continue;
            };
            let Some(p_end_stub) = build_diff_fan_stub(
                grid, ctx_p, layer, tp1.pos, p_tn, p_tp, w, true, dyn_grid, dyn_vias, scratch,
            ) else {
                continue;
            };
            let Some(n_end_stub) = build_diff_fan_stub(
                grid, ctx_n, layer, tn1.pos, n_tn, n_tp, w, true, dyn_grid, dyn_vias, scratch,
            ) else {
                continue;
            };

            let assemble = |mut segs: Vec<TrackSegment>,
                            trunk: Vec<TrackSegment>,
                            stub1: Vec<TrackSegment>|
             -> Vec<TrackSegment> {
                segs.extend(trunk);
                segs.extend(stub1);
                merge_collinear_segments(segs)
            };
            let segs_p = assemble(p_start_stub, p_trunk_segs, p_end_stub);
            let segs_n = assemble(n_start_stub, n_trunk_segs, n_end_stub);

            if validate_coupled_pair(
                grid, ctx_p, ctx_n, tp0.pos, tp1.pos, tn0.pos, tn1.pos, &segs_p, &segs_n, clr,
                dyn_grid, dyn_vias, scratch,
            ) {
                return Some((segs_p, segs_n, vias_p, vias_n));
            }
        }
    }
    None
}

/// Multi-layer coupled differential-pair fallback (e.g. 6L/8L inner stripline when Top/Bottom
/// are blocked by keepouts or congestion): drops symmetric coupled via pairs on the shared pad
/// layer and routes the impedance-controlled coupled trunk on the best unpoured inner layer.
#[inline(never)]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn route_coupled_diff_pair_inner(
    grid: &mut RouteGrid,
    ctx_p: &RouteCtx<'_>,
    ctx_n: &RouteCtx<'_>,
    terms_p: &[PadTerminal],
    terms_n: &[PadTerminal],
    target_gap_nm: i64,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
    global_pops: &mut usize,
    pair_pop_cap: usize,
    global_pop_limit: usize,
) -> Option<(Vec<TrackSegment>, Vec<TrackSegment>, Vec<Via>, Vec<Via>)> {
    if terms_p.len() != 2 || terms_n.len() != 2 || grid.n_layers < 4 {
        return None;
    }
    let d_same = isqrt128(dist_sq128(terms_p[0].pos, terms_n[0].pos))
        + isqrt128(dist_sq128(terms_p[1].pos, terms_n[1].pos));
    let d_swap = isqrt128(dist_sq128(terms_p[0].pos, terms_n[1].pos))
        + isqrt128(dist_sq128(terms_p[1].pos, terms_n[0].pos));
    let (tp0, tp1) = (terms_p[0], terms_p[1]);
    let (tn0, tn1) = if d_same <= d_swap {
        (terms_n[0], terms_n[1])
    } else {
        (terms_n[1], terms_n[0])
    };
    let clr = ctx_p.clr.max(ctx_n.clr);
    let gap_nm = target_gap_nm.max(clr);
    let v_drill_p = ctx_p.v_drill;
    let v_od_p = ctx_p.v_od;
    let v_drill_n = ctx_n.v_drill;
    let v_od_n = ctx_n.v_od;
    let via_pitch = (v_drill_p.max(v_drill_n) + ctx_p.min_drill_diff)
        .max(v_od_p.max(v_od_n) + clr)
        .max(gap_nm + 1);
    let half_via_pitch = (via_pitch + 1) / 2;
    let vp_req2 = (via_pitch as i128) * (via_pitch as i128);

    let m0 = Pt::new((tp0.pos.x + tn0.pos.x) / 2, (tp0.pos.y + tn0.pos.y) / 2);
    let m1 = Pt::new((tp1.pos.x + tn1.pos.x) / 2, (tp1.pos.y + tn1.pos.y) / 2);
    let dx_tot = m1.x - m0.x;
    let dy_tot = m1.y - m0.y;
    let dir0 = if dx_tot.abs() >= dy_tot.abs() {
        (if dx_tot >= 0 { 1isize } else { -1isize }, 0isize)
    } else {
        (0isize, if dy_tot >= 0 { 1isize } else { -1isize })
    };
    let dir1 = (-dir0.0, -dir0.1);
    let perp0 = (-dir0.1 as i64, dir0.0 as i64);
    let s0 = cross128(
        dir0.0 as i64,
        dir0.1 as i64,
        tp0.pos.x - tn0.pos.x,
        tp0.pos.y - tn0.pos.y,
    );
    let s1 = cross128(
        dir0.0 as i64,
        dir0.1 as i64,
        tp1.pos.x - tn1.pos.x,
        tp1.pos.y - tn1.pos.y,
    );
    if s0 != 0 && s1 != 0 && s0.signum() != s1.signum() {
        return None;
    }
    let p_is_left = if s0 != 0 { s0 > 0 } else { s1 >= 0 };

    let pad_layers: Vec<usize> = (0..grid.n_layers)
        .filter(|&li| {
            let bit = 1u8 << li;
            (tp0.layer_mask & bit) != 0
                && (tn0.layer_mask & bit) != 0
                && (tp1.layer_mask & bit) != 0
                && (tn1.layer_mask & bit) != 0
        })
        .collect();
    if pad_layers.is_empty() {
        return None;
    }

    const DIRS: [(isize, isize, u32); 8] = [
        (1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10),
        (1, 1, 14), (-1, 1, 14), (1, -1, 14), (-1, -1, 14),
    ];
    const VIA_DISTS: [i64; 8] = [
        1_000_000, 1_500_000, 2_000_000, 2_500_000, 3_000_000, 4_000_000, 500_000, 5_000_000,
    ];
    let c_pop_cap = pair_pop_cap.min(18_000);

    for pad_li in pad_layers {
        let pad_layer = Layer::from_idx(pad_li).unwrap();
        let w_pad = ctx_p.full_w_on(pad_layer).max(ctx_n.full_w_on(pad_layer));
        // Prefer unpoured inner stripline layers (never alter 2L outer-layer fallback behavior).
        let mut alt_layers: Vec<(u32, usize)> = (0..grid.n_layers)
            .filter(|&ali| ali != pad_li && !Layer::from_idx(ali).unwrap().is_outer())
            .map(|ali| (ctx_p.layer_mult[ali], ali))
            .collect();
        tracera_core::compact_sort_by(&mut alt_layers, |a, b| a.cmp(b));

        // Find closest valid outer via pair at start and end.
        let find_via_pair = |m: Pt, dir: (isize, isize), tp: Pt, tn: Pt, is_end: bool, scratch: &mut Scratch| -> Option<(Pt, Pt, Pt, Vec<TrackSegment>, Vec<TrackSegment>)> {
            for &dist in &VIA_DISTS {
                let raw_mid = Pt::new(m.x + dir.0 as i64 * dist, m.y + dir.1 as i64 * dist);
                let (cx, cy) = grid.pt_to_cell(raw_mid);
                if cx < 1 || cy < 1 || (cx as usize) >= grid.cols - 1 || (cy as usize) >= grid.rows - 1 {
                    continue;
                }
                let mid = grid.cell_pt(cx as usize, cy as usize);
                let vl = Pt::new(mid.x + perp0.0 * half_via_pitch, mid.y + perp0.1 * half_via_pitch);
                let vr = Pt::new(mid.x - perp0.0 * half_via_pitch, mid.y - perp0.1 * half_via_pitch);
                let (vp, vn) = if p_is_left { (vl, vr) } else { (vr, vl) };
                if dist_sq128(vp, vn) < vp_req2
                    || !ctx_p.via_is_clear(grid, vp, dyn_grid, dyn_vias, scratch)
                    || !ctx_n.via_is_clear(grid, vn, dyn_grid, dyn_vias, scratch)
                {
                    continue;
                }
                let next_p = Pt::new(vp.x + dir.0 as i64 * grid.step, vp.y + dir.1 as i64 * grid.step);
                let next_n = Pt::new(vn.x + dir.0 as i64 * grid.step, vn.y + dir.1 as i64 * grid.step);
                let Some(sp) = build_diff_fan_stub(
                    grid, ctx_p, pad_layer, tp, vp, next_p, w_pad, is_end, dyn_grid, dyn_vias, scratch,
                ) else {
                    continue;
                };
                let Some(sn) = build_diff_fan_stub(
                    grid, ctx_n, pad_layer, tn, vn, next_n, w_pad, is_end, dyn_grid, dyn_vias, scratch,
                ) else {
                    continue;
                };
                if !validate_coupled_pair(
                    grid, ctx_p, ctx_n,
                    if is_end { vp } else { tp },
                    if is_end { tp } else { vp },
                    if is_end { vn } else { tn },
                    if is_end { tn } else { vn },
                    &sp, &sn, clr, dyn_grid, dyn_vias, scratch,
                ) {
                    continue;
                }
                return Some((mid, vp, vn, sp, sn));
            }
            None
        };

        let Some((mid0, vp0, vn0, p_start_out, n_start_out)) =
            find_via_pair(m0, dir0, tp0.pos, tn0.pos, false, scratch)
        else {
            continue;
        };
        let Some((mid1, vp1, vn1, p_end_out, n_end_out)) =
            find_via_pair(m1, dir1, tp1.pos, tn1.pos, true, scratch)
        else {
            continue;
        };
        if dist_sq128(vp0, vp1) < vp_req2
            || dist_sq128(vp0, vn1) < vp_req2
            || dist_sq128(vn0, vp1) < vp_req2
            || dist_sq128(vn0, vn1) < vp_req2
        {
            continue;
        }

        for (_, ali) in alt_layers {
            if *global_pops >= global_pop_limit {
                return None;
            }
            let alt_layer = Layer::from_idx(ali).unwrap();
            let w_alt = ctx_p.full_w_on(alt_layer).max(ctx_n.full_w_on(alt_layer));
            let pitch_alt = w_alt + gap_nm;
            let half_pitch_alt = (pitch_alt + 1) / 2;
            let miter_margin = (half_pitch_alt / 8).max(20_000);
            let corridor_w = 2 * (half_pitch_alt + miter_margin) + w_alt;
            let center_ctx = RouteCtx {
                net_id: 0,
                full_w: corridor_w,
                neck_w: corridor_w,
                layer_widths: [corridor_w; 8],
                clr,
                ..*ctx_p
            };

            let step_cells = ((half_via_pitch + half_pitch_alt + grid.step) / grid.step).clamp(2, 6);
            let s_raw = Pt::new(
                mid0.x + dir0.0 as i64 * step_cells * grid.step,
                mid0.y + dir0.1 as i64 * step_cells * grid.step,
            );
            let e_raw = Pt::new(
                mid1.x + dir1.0 as i64 * step_cells * grid.step,
                mid1.y + dir1.1 as i64 * step_cells * grid.step,
            );
            let (scx, scy) = grid.pt_to_cell(s_raw);
            let (ecx, ecy) = grid.pt_to_cell(e_raw);
            if scx < 1
                || scy < 1
                || ecx < 1
                || ecy < 1
                || (scx as usize) >= grid.cols - 1
                || (scy as usize) >= grid.rows - 1
                || (ecx as usize) >= grid.cols - 1
                || (ecy as usize) >= grid.rows - 1
            {
                continue;
            }
            let (sx, sy) = (scx as usize, scy as usize);
            let (ex, ey) = (ecx as usize, ecy as usize);
            if (sx == ex && sy == ey)
                || !center_ctx.seg_is_clear(
                    grid, alt_layer, grid.cell_pt(sx, sy), grid.cell_pt(sx, sy),
                    corridor_w, dyn_grid, dyn_vias, scratch,
                )
                || !center_ctx.seg_is_clear(
                    grid, alt_layer, grid.cell_pt(ex, ey), grid.cell_pt(ex, ey),
                    corridor_w, dyn_grid, dyn_vias, scratch,
                )
            {
                continue;
            }

            let search_ep = grid.next_epoch();
            let sci = grid.idx(sx, sy);
            grid.epoch[ali][sci] = search_ep;
            grid.g_cost[ali][sci] = 0;
            grid.parent[ali][sci] = u32::MAX;
            let mut heap: BinaryHeap<Reverse<(u32, Reverse<u32>, usize, usize, usize)>> =
                BinaryHeap::new();
            let h0 = octile_h(sx, sy, ex as isize, ey as isize);
            heap.push(Reverse((h0 * 5 / 4, Reverse(0), ali, sy, sx)));

            let mut pops = 0usize;
            let mut hit = false;
            while let Some(Reverse((_, Reverse(g), _, cy, cx))) = heap.pop() {
                let ci = grid.idx(cx, cy);
                if g > grid.g_cost[ali][ci] {
                    continue;
                }
                pops += 1;
                *global_pops += 1;
                if pops > c_pop_cap || *global_pops > global_pop_limit {
                    break;
                }
                let par = grid.parent[ali][ci];
                let prev_dir: Option<(isize, isize)> = if par != u32::MAX {
                    let pci = (par & 0x0FFF_FFFF) as usize;
                    let px = (pci % grid.cols) as isize;
                    let py = (pci / grid.cols) as isize;
                    Some(((cx as isize - px).signum(), (cy as isize - py).signum()))
                } else {
                    Some(dir0)
                };
                if cx == ex && cy == ey {
                    let ok_entry = prev_dir.is_none_or(|(pdx, pdy)| pdx * dir0.0 + pdy * dir0.1 >= 0);
                    if ok_entry {
                        hit = true;
                        break;
                    }
                }
                let cur_pt = grid.cell_pt(cx, cy);
                for &(dx, dy, base_step) in &DIRS {
                    let nx = cx as isize + dx;
                    let ny = cy as isize + dy;
                    if nx < 1
                        || nx >= grid.cols as isize - 1
                        || ny < 1
                        || ny >= grid.rows as isize - 1
                    {
                        continue;
                    }
                    let bend_pen = match prev_dir {
                        Some((pdx, pdy)) if pdx * dx + pdy * dy < 0 => continue,
                        Some((pdx, pdy)) if pdx == dx && pdy == dy => 0,
                        Some((pdx, pdy)) if pdx * dx + pdy * dy > 0 => 16,
                        Some(_) => 36,
                        None => 0,
                    };
                    let (ux, uy) = (nx as usize, ny as usize);
                    if ux == ex && uy == ey && dx * dir0.0 + dy * dir0.1 < 0 {
                        continue;
                    }
                    let nci = grid.idx(ux, uy);
                    let ng = g.saturating_add(base_step + bend_pen + grid.history[ali][nci]);
                    if grid.epoch[ali][nci] == search_ep && ng >= grid.g_cost[ali][nci] {
                        continue;
                    }
                    let next_pt = grid.cell_pt(ux, uy);
                    if !center_ctx.seg_is_clear(
                        grid, alt_layer, cur_pt, next_pt, corridor_w, dyn_grid, dyn_vias, scratch,
                    ) {
                        continue;
                    }
                    grid.epoch[ali][nci] = search_ep;
                    grid.g_cost[ali][nci] = ng;
                    grid.parent[ali][nci] = ((ali as u32) << 28) | (ci as u32);
                    let h = octile_h(ux, uy, ex as isize, ey as isize);
                    heap.push(Reverse((ng.saturating_add(h * 5 / 4), Reverse(ng), ali, uy, ux)));
                }
            }
            if !hit {
                continue;
            }
            let mut raw_pts = Vec::new();
            let mut cur_ci = grid.idx(ex, ey);
            loop {
                let cx = cur_ci % grid.cols;
                let cy = cur_ci / grid.cols;
                raw_pts.push(grid.cell_pt(cx, cy));
                let p = grid.parent[ali][cur_ci];
                if p == u32::MAX {
                    break;
                }
                cur_ci = (p & 0x0FFF_FFFF) as usize;
            }
            raw_pts.reverse();
            let center_pts = smooth_and_chamfer_centerline(
                grid, &center_ctx, alt_layer, raw_pts, corridor_w, half_pitch_alt,
                dyn_grid, dyn_vias, scratch,
            );
            if center_pts.len() < 2 {
                continue;
            }
            let Some(left_pts) = offset_octilinear_polyline(&center_pts, half_pitch_alt, 1) else {
                continue;
            };
            let Some(right_pts) = offset_octilinear_polyline(&center_pts, half_pitch_alt, -1) else {
                continue;
            };
            let (p_trunk, n_trunk) = if p_is_left {
                (&left_pts, &right_pts)
            } else {
                (&right_pts, &left_pts)
            };
            let pl = p_trunk.len() - 1;
            let nl = n_trunk.len() - 1;
            let Some(p_start_in) = build_diff_fan_stub(
                grid, ctx_p, alt_layer, vp0, p_trunk[0], p_trunk[1], w_alt, false,
                dyn_grid, dyn_vias, scratch,
            ) else {
                continue;
            };
            let Some(n_start_in) = build_diff_fan_stub(
                grid, ctx_n, alt_layer, vn0, n_trunk[0], n_trunk[1], w_alt, false,
                dyn_grid, dyn_vias, scratch,
            ) else {
                continue;
            };
            let Some(p_end_in) = build_diff_fan_stub(
                grid, ctx_p, alt_layer, vp1, p_trunk[pl], p_trunk[pl - 1], w_alt, true,
                dyn_grid, dyn_vias, scratch,
            ) else {
                continue;
            };
            let Some(n_end_in) = build_diff_fan_stub(
                grid, ctx_n, alt_layer, vn1, n_trunk[nl], n_trunk[nl - 1], w_alt, true,
                dyn_grid, dyn_vias, scratch,
            ) else {
                continue;
            };

            let assemble_ml = |out0: &[TrackSegment],
                               in0: Vec<TrackSegment>,
                               trunk: &[Pt],
                               in1: Vec<TrackSegment>,
                               out1: &[TrackSegment],
                               net_name: &str|
             -> Vec<TrackSegment> {
                let mut segs = Vec::with_capacity(out0.len() + in0.len() + trunk.len() + in1.len() + out1.len());
                segs.extend_from_slice(out0);
                segs.extend(in0);
                for w2 in trunk.windows(2) {
                    segs.push(TrackSegment {
                        layer: alt_layer,
                        a: w2[0],
                        b: w2[1],
                        width_nm: w_alt,
                        net: net_name.to_string(),
                        origin: CopperOrigin::Auto,
                        locked: false,
                    });
                }
                segs.extend(in1);
                segs.extend_from_slice(out1);
                merge_collinear_segments(segs)
            };
            let segs_p = assemble_ml(&p_start_out, p_start_in, p_trunk, p_end_in, &p_end_out, ctx_p.net);
            let segs_n = assemble_ml(&n_start_out, n_start_in, n_trunk, n_end_in, &n_end_out, ctx_n.net);
            if validate_coupled_pair(
                grid, ctx_p, ctx_n, tp0.pos, tp1.pos, tn0.pos, tn1.pos, &segs_p, &segs_n, clr,
                dyn_grid, dyn_vias, scratch,
            ) {
                let vias_p = vec![
                    Via::through(vp0, v_drill_p, v_od_p, ctx_p.net.to_string(), CopperOrigin::Auto),
                    Via::through(vp1, v_drill_p, v_od_p, ctx_p.net.to_string(), CopperOrigin::Auto),
                ];
                let vias_n = vec![
                    Via::through(vn0, v_drill_n, v_od_n, ctx_n.net.to_string(), CopperOrigin::Auto),
                    Via::through(vn1, v_drill_n, v_od_n, ctx_n.net.to_string(), CopperOrigin::Auto),
                ];
                return Some((segs_p, segs_n, vias_p, vias_n));
            }
        }
    }
    None
}

/// Off-grid 45-deg BGA dogbone signal escape fallback for inner-ring `0.8 mm` BGA signal balls
/// on 4L+ boards when `0.125 mm` grid has zero legal via pockets inside the ball array.
#[inline]
fn is_bga_ball_term(t: &PadTerminal) -> bool {
    t.layer_mask.count_ones() == 1
        && t.pad_w == t.pad_h
        && (220_000..=500_000).contains(&t.pad_w)
}

#[inline]
fn is_bga_or_fine(t: &PadTerminal) -> bool {
    t.fine_pitch || is_bga_ball_term(t)
}

#[inline(never)]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn try_dogbone_signal_escape(
    grid: &mut RouteGrid,
    ctx: &RouteCtx<'_>,
    source_pads: &[PadTerminal],
    net_copper_nodes: &[(usize, usize, usize)],
    target: &PadTerminal,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    same_net_vias: &[Via],
    scratch: &mut Scratch,
    global_pops: &mut usize,
    pair_pop_cap: usize,
    global_pop_limit: usize,
    negotiate: bool,
    p_fac: u32,
) -> Option<(Vec<TrackSegment>, Vec<Via>, Vec<(usize, usize, usize)>)> {
    const DIAG_OFFSETS: [i64; 5] = [400_000, 500_000, 325_000, 350_000, 450_000];
    const DIAG_DIRS: [(i64, i64); 4] = [(1, 1), (-1, 1), (1, -1), (-1, -1)];
    let lc = (grid.n_layers as u8).clamp(2, 8);
    let all_mask: u8 = u8::MAX >> (8 - lc);
    let dogbone_w = ctx.neck_w.min(ctx.full_w);

    let mut extra_segs: Vec<TrackSegment> = Vec::new();
    let mut extra_vias: Vec<Via> = same_net_vias.to_vec();
    let mut added_vias: Vec<Via> = Vec::new();
    let mut eff_sources: Vec<PadTerminal> = source_pads.to_vec();
    let mut eff_target = *target;

    for pass in 0..2 {
        let term = if pass == 0 {
            if !is_bga_or_fine(target) {
                continue;
            }
            *target
        } else {
            if eff_sources.len() != 1 || !is_bga_or_fine(&eff_sources[0]) {
                continue;
            }
            eff_sources[0]
        };
        if term.layer_mask.count_ones() != 1 {
            continue;
        }
        let esc_layer = if (term.layer_mask & 1) != 0 {
            Layer::Top
        } else if (term.layer_mask & 2) != 0 {
            Layer::Bottom
        } else {
            continue;
        };
        let esc_bit = 1u8 << esc_layer.idx();
        let mut placed = false;
        'search: for &d in &DIAG_OFFSETS {
            for &(sx, sy) in &DIAG_DIRS {
                let vp = Pt::new(term.pos.x + sx * d, term.pos.y + sy * d);
                if !ctx.via_is_clear_mode(
                    grid, vp, dyn_grid, dyn_vias, &extra_vias, scratch, negotiate,
                ) || !ctx.seg_is_clear_mode(
                    grid, esc_layer, term.pos, vp, dogbone_w, dyn_grid, dyn_vias, scratch, negotiate,
                ) {
                    continue;
                }
                let seg = TrackSegment {
                    layer: esc_layer,
                    a: term.pos,
                    b: vp,
                    width_nm: dogbone_w,
                    net: ctx.net.to_string(),
                    origin: CopperOrigin::Auto,
                    locked: false,
                };
                let via = Via::through(vp, ctx.v_drill, ctx.v_od, ctx.net.to_string(), CopperOrigin::Auto);
                let vterm = PadTerminal {
                    pos: vp,
                    rect: OrientedRoundRect::new(vp, ctx.v_od, ctx.v_od, ctx.v_od / 2, 0),
                    layer_mask: all_mask & !esc_bit,
                    fine_pitch: true,
                    thermal_relief: false,
                    pad_w: ctx.v_od,
                    pad_h: ctx.v_od,
                    out_dir: Pt::new(0, 0),
                    out_half: 0,
                    comp_id: u32::MAX,
                };
                extra_segs.push(seg);
                extra_vias.push(via.clone());
                added_vias.push(via);
                if pass == 0 {
                    eff_target = vterm;
                } else {
                    eff_sources[0] = vterm;
                }
                placed = true;
                break 'search;
            }
        }
        // 6L/8L HDI BGA fallback: IPC-4761 Type VII POFV via-in-pad (filled & capped) when all
        // 4 diagonal dogbone pockets are occupied (unlocks 3rd/4th/5th-ring 100-ball BGA escapes!).
        if !placed
            && grid.n_layers >= 6
            && term.pad_w == term.pad_h
            && term.pad_w >= 300_000
            && ctx.via_is_clear_mode(
                grid, term.pos, dyn_grid, dyn_vias, &extra_vias, scratch, negotiate,
            )
        {
            let mut via =
                Via::through(term.pos, ctx.v_drill, ctx.v_od, ctx.net.to_string(), CopperOrigin::Auto);
            via.filled_capped = true;
            via.tented_top = true;
            via.tented_bottom = true;
            let vterm = PadTerminal {
                pos: term.pos,
                rect: OrientedRoundRect::new(term.pos, ctx.v_od, ctx.v_od, ctx.v_od / 2, 0),
                layer_mask: all_mask & !esc_bit,
                fine_pitch: true,
                thermal_relief: false,
                pad_w: ctx.v_od,
                pad_h: ctx.v_od,
                out_dir: Pt::new(0, 0),
                out_half: 0,
                comp_id: u32::MAX,
            };
            extra_vias.push(via.clone());
            added_vias.push(via);
            if pass == 0 {
                eff_target = vterm;
            } else {
                eff_sources[0] = vterm;
            }
        }
    }
    if added_vias.is_empty() {
        return None;
    }
    let Ok((mut segs, mut vias, cells)) = route_reversed_multi_terminal(
        grid,
        ctx,
        &eff_sources,
        net_copper_nodes,
        &[],
        &eff_target,
        dyn_grid,
        dyn_vias,
        &extra_vias,
        scratch,
        global_pops,
        pair_pop_cap,
        global_pop_limit,
        negotiate,
        p_fac,
    ) else {
        return None;
    };
    segs.extend(extra_segs);
    vias.extend(added_vias);
    Some((segs, vias, cells))
}

/// Coupled 3-pad daisy-chain differential-pair router (e.g. USB-C -> ESD -> MCU/BGA).
#[inline(never)]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn route_coupled_diff_pair_chain3(
    grid: &mut RouteGrid,
    ctx_p: &RouteCtx<'_>,
    ctx_n: &RouteCtx<'_>,
    p_terms: &[PadTerminal],
    n_terms: &[PadTerminal],
    target_gap_nm: i64,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
    global_pops: &mut usize,
    pair_pop_cap: usize,
    global_pop_limit: usize,
) -> Option<(Vec<TrackSegment>, Vec<TrackSegment>, Vec<Via>, Vec<Via>)> {
    if p_terms.len() != 3 || n_terms.len() != 3 {
        return None;
    }
    // Find minimum-distance 1-to-1 matching between P and N terminals (6 permutations)
    const PERMS: [[usize; 3]; 6] = [
        [0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0],
    ];
    let mut best_perm = PERMS[0];
    let mut best_sum = i128::MAX;
    for perm in PERMS {
        let s = dist_sq128(p_terms[0].pos, n_terms[perm[0]].pos)
            + dist_sq128(p_terms[1].pos, n_terms[perm[1]].pos)
            + dist_sq128(p_terms[2].pos, n_terms[perm[2]].pos);
        if s < best_sum {
            best_sum = s;
            best_perm = perm;
        }
    }
    let pairs: [(PadTerminal, PadTerminal); 3] = [
        (p_terms[0], n_terms[best_perm[0]]),
        (p_terms[1], n_terms[best_perm[1]]),
        (p_terms[2], n_terms[best_perm[2]]),
    ];
    // Reject if any P/N endpoint pair is > 6mm apart (not a paired connector/ESD/IC)
    let max_pair_d2 = (6_000_000_i128).pow(2);
    if pairs.iter().any(|(a, b)| dist_sq128(a.pos, b.pos) > max_pair_d2) {
        return None;
    }
    let mid = |i: usize| {
        Pt::new(
            (pairs[i].0.pos.x + pairs[i].1.pos.x) / 2,
            (pairs[i].0.pos.y + pairs[i].1.pos.y) / 2,
        )
    };
    let (m0, m1, m2) = (mid(0), mid(1), mid(2));
    // Order chain (a -> b -> c) minimizing dist(a,b) + dist(b,c) so ESD sits in the middle
    let cands: [(usize, usize, usize); 3] = [(0, 1, 2), (0, 2, 1), (1, 0, 2)];
    let mut chain = cands[0];
    let mut best_len = f64::MAX;
    let ms = [m0, m1, m2];
    for (a, b, c) in cands {
        let len = (dist_sq128(ms[a], ms[b]) as f64).sqrt()
            + (dist_sq128(ms[b], ms[c]) as f64).sqrt();
        if len < best_len {
            best_len = len;
            chain = (a, b, c);
        }
    }
    let (a, b, c) = chain;
    let (mut sp1, mut sn1, mut vp1, mut vn1) = route_coupled_diff_pair(
        grid,
        ctx_p,
        ctx_n,
        &[pairs[a].0, pairs[b].0],
        &[pairs[a].1, pairs[b].1],
        target_gap_nm,
        dyn_grid,
        dyn_vias,
        scratch,
        global_pops,
        pair_pop_cap,
        global_pop_limit,
    )?;
    // Temporarily clone dyn_grid? Avoid extra allocation: pass dyn_grid directly because
    // route_coupled_diff_pair runs with net_id = 0 and hop 2 should stay clear of hop 1 anyway
    // except at the shared midpoint pad (which is exempt via pad-exit clearance).
    let (sp2, sn2, vp2, vn2) = route_coupled_diff_pair(
        grid,
        ctx_p,
        ctx_n,
        &[pairs[b].0, pairs[c].0],
        &[pairs[b].1, pairs[c].1],
        target_gap_nm,
        dyn_grid,
        dyn_vias,
        scratch,
        global_pops,
        pair_pop_cap,
        global_pop_limit,
    )?;
    // Verify hop 1 and hop 2 do not short each other across P/N
    let clr = ctx_p.clr.max(ctx_n.clr);
    if !segs_mutually_clear(&sp1, &sn2, clr)
        || !segs_mutually_clear(&sn1, &sp2, clr)
        || !vias_clear_segs(&vp1, &sn2, clr)
        || !vias_clear_segs(&vp2, &sn1, clr)
        || !vias_clear_segs(&vn1, &sp2, clr)
        || !vias_clear_segs(&vn2, &sp1, clr)
    {
        return None;
    }
    sp1.extend(sp2);
    sn1.extend(sn2);
    vp1.extend(vp2);
    vn1.extend(vn2);
    Some((sp1, sn1, vp1, vn1))
}

/// Check whether `p_terms` and `n_terms` share 2 or 3 distinct components where each component
/// has 1 or 2 pads per net (e.g. USB-C `16p_m12` twin `A6/B6` & `A7/B7` -> USBLC6 -> MCU).
fn can_collapse_coupled_terms(p_terms: &[PadTerminal], n_terms: &[PadTerminal]) -> bool {
    if p_terms.is_empty() || n_terms.is_empty() || p_terms.len() > 6 || n_terms.len() > 6 {
        return false;
    }
    if p_terms.iter().any(|t| t.comp_id == u32::MAX) || n_terms.iter().any(|t| t.comp_id == u32::MAX)
    {
        return false;
    }
    let mut p_groups: Vec<(u32, usize)> = Vec::new();
    for t in p_terms {
        if let Some(g) = p_groups.iter_mut().find(|(cid, _)| *cid == t.comp_id) {
            g.1 += 1;
        } else {
            p_groups.push((t.comp_id, 1));
        }
    }
    let mut n_groups: Vec<(u32, usize)> = Vec::new();
    for t in n_terms {
        if let Some(g) = n_groups.iter_mut().find(|(cid, _)| *cid == t.comp_id) {
            g.1 += 1;
        } else {
            n_groups.push((t.comp_id, 1));
        }
    }
    if p_groups.len() != n_groups.len() || !(p_groups.len() == 2 || p_groups.len() == 3) {
        return false;
    }
    let mut has_twin = false;
    for &(cid, pc) in &p_groups {
        let Some(&(_, nc)) = n_groups.iter().find(|(id, _)| *id == cid) else {
            return false;
        };
        if pc != nc || !(pc == 1 || pc == 2) {
            return false;
        }
        if pc == 2 {
            has_twin = true;
        }
    }
    has_twin
}

struct TwinBridgeCand {
    in_p: PadTerminal,
    in_n: PadTerminal,
    out_p: PadTerminal,
    out_n: PadTerminal,
    bridge_p: Vec<TrackSegment>,
    bridge_n: Vec<TrackSegment>,
    /// Required forward direction at synthetic exit (`(0,0)` = unrestricted).
    exit_dir: Pt,
}

fn segs_mutually_clear(sa: &[TrackSegment], sb: &[TrackSegment], clr: i64) -> bool {
    for x in sa {
        for y in sb {
            if x.layer != y.layer {
                continue;
            }
            let req = x.width_nm / 2 + y.width_nm / 2 + clr;
            if segment_to_segment_dist_sq(x.a, x.b, y.a, y.b) < (req as i128) * (req as i128) {
                return false;
            }
        }
    }
    true
}

fn vias_clear_segs(vias: &[Via], segs: &[TrackSegment], clr: i64) -> bool {
    for v in vias {
        for s in segs {
            let req = v.outer_dia_nm / 2 + s.width_nm / 2 + clr;
            if point_to_segment_dist_sq(v.pos, s.a, s.b) < (req as i128) * (req as i128) {
                return false;
            }
        }
    }
    true
}

fn vias_clear_vias(va: &[Via], vb: &[Via], min_drill_same: i64) -> bool {
    for a in va {
        for b in vb {
            let req = (a.outer_dia_nm / 2 + b.outer_dia_nm / 2)
                .max(a.drill_nm / 2 + b.drill_nm / 2 + min_drill_same);
            if dist_sq128(a.pos, b.pos) < (req as i128) * (req as i128) {
                return false;
            }
        }
    }
    true
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn build_twin_pad_bridge_candidates(
    grid: &RouteGrid,
    ctx_p: &RouteCtx<'_>,
    ctx_n: &RouteCtx<'_>,
    p_pads: &[PadTerminal],
    n_pads: &[PadTerminal],
    in_toward: Pt,
    out_toward: Pt,
    is_middle: bool,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
) -> Vec<TwinBridgeCand> {
    if p_pads.len() == 1 && n_pads.len() == 1 {
        return vec![TwinBridgeCand {
            in_p: p_pads[0],
            in_n: n_pads[0],
            out_p: p_pads[0],
            out_n: n_pads[0],
            bridge_p: Vec::new(),
            bridge_n: Vec::new(),
            exit_dir: Pt::new(0, 0),
        }];
    }
    if p_pads.len() != 2 || n_pads.len() != 2 {
        return Vec::new();
    }
    let clr = ctx_p.clr.max(ctx_n.clr);
    let common_mask =
        p_pads[0].layer_mask & p_pads[1].layer_mask & n_pads[0].layer_mask & n_pads[1].layer_mask;
    let mut layer_order: Vec<(u32, usize)> = (0..grid.n_layers)
        .filter(|&li| (common_mask & (1u8 << li)) != 0)
        .map(|li| (ctx_p.layer_mult[li], li))
        .collect();
    for i in 1..layer_order.len() {
        let mut j = i;
        while j > 0 && layer_order[j] < layer_order[j - 1] {
            layer_order.swap(j, j - 1);
            j -= 1;
        }
    }

    let make_seg = |layer: Layer, a: Pt, b: Pt, w: i64, net: &str| TrackSegment {
        layer,
        a,
        b,
        width_nm: w,
        net: net.to_string(),
        origin: CopperOrigin::Auto,
        locked: false,
    };

    let mut out = Vec::new();
    for (_, li) in layer_order {
        let layer = Layer::from_idx(li).unwrap();
        let w_full = ctx_p.full_w_on(layer).max(ctx_n.full_w_on(layer));
        let w_neck = ctx_p.neck_w.min(ctx_n.neck_w).min(w_full);
        let widths: Vec<i64> = if w_neck < w_full {
            vec![w_full, w_neck]
        } else {
            vec![w_full]
        };

        // Case 1: Direct non-interleaved straight bridge (e.g. USBLC6 flow-through IO1<->IO4 & IO2<->IO3)
        let mut direct_found = false;
        for &w_use in &widths {
            let p_ok = ctx_p.seg_is_clear(
                grid, layer, p_pads[0].pos, p_pads[1].pos, w_use, dyn_grid, dyn_vias, scratch,
            );
            let n_ok = ctx_n.seg_is_clear(
                grid, layer, n_pads[0].pos, n_pads[1].pos, w_use, dyn_grid, dyn_vias, scratch,
            );
            let req = w_use + clr;
            let clear_pn = segment_to_segment_dist_sq(
                p_pads[0].pos,
                p_pads[1].pos,
                n_pads[0].pos,
                n_pads[1].pos,
            ) >= (req as i128) * (req as i128);
            if p_ok && n_ok && clear_pn {
                let pick_nearest = |target: Pt| -> (PadTerminal, PadTerminal) {
                    let p_sel = if dist_sq128(p_pads[0].pos, target)
                        <= dist_sq128(p_pads[1].pos, target)
                    {
                        p_pads[0]
                    } else {
                        p_pads[1]
                    };
                    let n_sel = if dist_sq128(n_pads[0].pos, p_sel.pos)
                        <= dist_sq128(n_pads[1].pos, p_sel.pos)
                    {
                        n_pads[0]
                    } else {
                        n_pads[1]
                    };
                    (p_sel, n_sel)
                };
                let (in_p, in_n) = pick_nearest(in_toward);
                let (out_p, out_n) = if is_middle {
                    // For a flow-through middle component, exit from the opposite side of entry
                    let op = if in_p.pos == p_pads[0].pos {
                        p_pads[1]
                    } else {
                        p_pads[0]
                    };
                    let on = if in_n.pos == n_pads[0].pos {
                        n_pads[1]
                    } else {
                        n_pads[0]
                    };
                    (op, on)
                } else {
                    pick_nearest(out_toward)
                };
                out.push(TwinBridgeCand {
                    in_p,
                    in_n,
                    out_p,
                    out_n,
                    bridge_p: vec![make_seg(layer, p_pads[0].pos, p_pads[1].pos, w_use, ctx_p.net)],
                    bridge_n: vec![make_seg(layer, n_pads[0].pos, n_pads[1].pos, w_use, ctx_n.net)],
                    exit_dir: Pt::new(0, 0),
                });
                direct_found = true;
                break;
            }
        }
        if direct_found {
            continue;
        }

        // Case 2: Interleaved single-row pads (e.g. USB-C 16p_m12: B7(N), A6(P), A7(N), B6(P))
        // Planar U-bridge: one net bridges on the exit side, the other bridges on the back/body side,
        // yielding an adjacent clean exit pair facing the next component!
        let dx = p_pads[1].pos.x - p_pads[0].pos.x;
        let dy = p_pads[1].pos.y - p_pads[0].pos.y;
        let (u, v) = if dx.abs() >= dy.abs() {
            (Pt::new(1, 0), Pt::new(0, 1))
        } else {
            (Pt::new(0, 1), Pt::new(1, 0))
        };
        let mut sorted: [(PadTerminal, bool); 4] = [
            (p_pads[0], true),
            (p_pads[1], true),
            (n_pads[0], false),
            (n_pads[1], false),
        ];
        sorted.sort_by_key(|(t, _)| t.pos.x * u.x + t.pos.y * u.y);
        if !(sorted[0].1 == sorted[2].1
            && sorted[1].1 == sorted[3].1
            && sorted[0].1 != sorted[1].1)
        {
            continue;
        }
        let row_mid = Pt::new(
            (sorted[0].0.pos.x + sorted[1].0.pos.x + sorted[2].0.pos.x + sorted[3].0.pos.x) / 4,
            (sorted[0].0.pos.y + sorted[1].0.pos.y + sorted[2].0.pos.y + sorted[3].0.pos.y) / 4,
        );
        let pad_half_v = sorted
            .iter()
            .map(|(t, _)| {
                let bb = t.rect.bbox();
                if v.y != 0 {
                    bb.height() / 2
                } else {
                    bb.width() / 2
                }
            })
            .max()
            .unwrap_or(500_000);
        let toward_dot = dot128(
            v.x,
            v.y,
            out_toward.x - row_mid.x,
            out_toward.y - row_mid.y,
        );
        let s_exit: i64 = if toward_dot >= 0 { 1 } else { -1 };
        let s_back: i64 = -s_exit;
        let exit_vec = Pt::new(s_exit * v.x, s_exit * v.y);
        let back_vec = Pt::new(s_back * v.x, s_back * v.y);

        let mut row_cands: Vec<(i128, TwinBridgeCand)> = Vec::new();
        for &w_use in &widths {
            let d_base = pad_half_v + w_use / 2 + clr + 50_000;
            let d_step = (w_use + clr).max(200_000);
            for d_off in [d_base, d_base + 150_000] {
                let step_v = |p: Pt, dir: Pt, dist: i64| Pt::new(p.x + dir.x * dist, p.y + dir.y * dist);
                let make_vterm = |pos: Pt, cid: u32| PadTerminal {
                    pos,
                    rect: OrientedRoundRect::new(pos, w_use, w_use, w_use / 2, 0),
                    layer_mask: 1u8 << li,
                    fine_pitch: false,
                    thermal_relief: false,
                    pad_w: w_use,
                    pad_h: w_use,
                    out_dir: exit_vec,
                    out_half: 0,
                    comp_id: cid,
                };

                // Config 0: bridge (s0, s2) on exit side, (s1, s3) on back side -> exit (s2, s3)
                // Config 1: bridge (s1, s3) on exit side, (s0, s2) on back side -> exit (s0, s1)
                for cfg_idx in 0..2 {
                    let (a_far, a_exit, b_far, b_exit, a_is_p) = if cfg_idx == 0 {
                        (sorted[0].0, sorted[2].0, sorted[1].0, sorted[3].0, sorted[0].1)
                    } else {
                        (sorted[3].0, sorted[1].0, sorted[2].0, sorted[0].0, sorted[1].1)
                    };
                    let qa0 = step_v(a_far.pos, exit_vec, d_off);
                    let qa1 = step_v(a_exit.pos, exit_vec, d_off);
                    let qa_exit = step_v(a_exit.pos, exit_vec, d_off + d_step);

                    let qb0 = step_v(b_far.pos, back_vec, d_off);
                    let qb1 = step_v(b_exit.pos, back_vec, d_off);
                    let qb_exit = step_v(b_exit.pos, exit_vec, d_off + d_step);

                    let (net_a, ctx_a, net_b, ctx_b) = if a_is_p {
                        (ctx_p.net, ctx_p, ctx_n.net, ctx_n)
                    } else {
                        (ctx_n.net, ctx_n, ctx_p.net, ctx_p)
                    };

                    let segs_a = vec![
                        make_seg(layer, a_far.pos, qa0, w_use, net_a),
                        make_seg(layer, qa0, qa1, w_use, net_a),
                        make_seg(layer, a_exit.pos, qa1, w_use, net_a),
                        make_seg(layer, qa1, qa_exit, w_use, net_a),
                    ];
                    let segs_b = vec![
                        make_seg(layer, b_far.pos, qb0, w_use, net_b),
                        make_seg(layer, qb0, qb1, w_use, net_b),
                        make_seg(layer, qb1, b_exit.pos, w_use, net_b),
                        make_seg(layer, b_exit.pos, qb_exit, w_use, net_b),
                    ];
                    let a_ok = segs_a.iter().all(|s| {
                        ctx_a.seg_is_clear(
                            grid, s.layer, s.a, s.b, s.width_nm, dyn_grid, dyn_vias, scratch,
                        )
                    });
                    let b_ok = segs_b.iter().all(|s| {
                        ctx_b.seg_is_clear(
                            grid, s.layer, s.a, s.b, s.width_nm, dyn_grid, dyn_vias, scratch,
                        )
                    });
                    if !a_ok || !b_ok || !segs_mutually_clear(&segs_a, &segs_b, clr) {
                        continue;
                    }
                    let ta_exit = make_vterm(qa_exit, a_exit.comp_id);
                    let tb_exit = make_vterm(qb_exit, b_exit.comp_id);
                    let (ep, en, bp, bn) = if a_is_p {
                        (ta_exit, tb_exit, segs_a, segs_b)
                    } else {
                        (tb_exit, ta_exit, segs_b, segs_a)
                    };
                    let emid = Pt::new((ep.pos.x + en.pos.x) / 2, (ep.pos.y + en.pos.y) / 2);
                    let score = dist_sq128(emid, out_toward);
                    row_cands.push((
                        score,
                        TwinBridgeCand {
                            in_p: ep,
                            in_n: en,
                            out_p: ep,
                            out_n: en,
                            bridge_p: bp,
                            bridge_n: bn,
                            exit_dir: exit_vec,
                        },
                    ));
                }
                if !row_cands.is_empty() {
                    break;
                }
            }
            if !row_cands.is_empty() {
                break;
            }
        }
        row_cands.sort_by_key(|(sc, _)| *sc);
        for (_, c) in row_cands {
            out.push(c);
        }
    }
    out
}

/// Validate coupled tracks against all local twin-pad bridge segments (mutual P/N clearance and
/// non-acute exit angle at every synthetic bridge exit point).
fn coupled_clears_bridges(
    segs_p: &[TrackSegment],
    segs_n: &[TrackSegment],
    bridges_p: &[TrackSegment],
    bridges_n: &[TrackSegment],
    exit_checks: &[(Pt, Pt, Pt)], // (p_exit, n_exit, exit_dir)
    clr: i64,
) -> bool {
    if !segs_mutually_clear(segs_p, bridges_n, clr) || !segs_mutually_clear(segs_n, bridges_p, clr)
    {
        return false;
    }
    for &(pe, ne, dir) in exit_checks {
        if dir == Pt::new(0, 0) {
            continue;
        }
        let check_dir = |segs: &[TrackSegment], pt: Pt| -> bool {
            for s in segs {
                if s.a == pt {
                    let v = s.b.sub(s.a);
                    if dot128(v.x, v.y, dir.x, dir.y) < 0 {
                        return false;
                    }
                } else if s.b == pt {
                    let v = s.a.sub(s.b);
                    if dot128(v.x, v.y, dir.x, dir.y) < 0 {
                        return false;
                    }
                }
            }
            true
        };
        if !check_dir(segs_p, pe) || !check_dir(segs_n, ne) {
            return false;
        }
    }
    true
}

/// Coupled 2-component or 3-component differential-pair router with automatic local twin-pad
/// collapsing (e.g. `usb_c("16p_m12")` A6/B6 + A7/B7 -> `usblc6()` -> MCU).
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
#[inline(never)]
fn route_coupled_diff_pair_collapsed(
    grid: &mut RouteGrid,
    ctx_p: &RouteCtx<'_>,
    ctx_n: &RouteCtx<'_>,
    p_terms: &[PadTerminal],
    n_terms: &[PadTerminal],
    target_gap_nm: i64,
    dyn_grid: &mut DynSegGrid,
    dyn_vias: &mut Vec<DynVia>,
    scratch: &mut Scratch,
    global_pops: &mut usize,
    pair_pop_cap: usize,
    global_pop_limit: usize,
) -> Option<(Vec<TrackSegment>, Vec<TrackSegment>, Vec<Via>, Vec<Via>)> {
    if !can_collapse_coupled_terms(p_terms, n_terms) {
        return None;
    }
    let mut comp_ids: Vec<u32> = Vec::new();
    for t in p_terms {
        if !comp_ids.contains(&t.comp_id) {
            comp_ids.push(t.comp_id);
        }
    }
    let k = comp_ids.len();
    let mut groups: Vec<(Vec<PadTerminal>, Vec<PadTerminal>, Pt)> = Vec::with_capacity(k);
    for &cid in &comp_ids {
        let gp: Vec<PadTerminal> = p_terms.iter().copied().filter(|t| t.comp_id == cid).collect();
        let gn: Vec<PadTerminal> = n_terms.iter().copied().filter(|t| t.comp_id == cid).collect();
        let cnt = (gp.len() + gn.len()) as i64;
        let sx: i64 = gp.iter().chain(gn.iter()).map(|t| t.pos.x).sum();
        let sy: i64 = gp.iter().chain(gn.iter()).map(|t| t.pos.y).sum();
        groups.push((gp, gn, Pt::new(sx / cnt, sy / cnt)));
    }

    let order: Vec<usize> = if k == 2 {
        vec![0, 1]
    } else {
        let cands: [(usize, usize, usize); 3] = [(0, 1, 2), (0, 2, 1), (1, 0, 2)];
        let mut best = cands[0];
        let mut best_len = f64::MAX;
        for (a, b, c) in cands {
            let len = (dist_sq128(groups[a].2, groups[b].2) as f64).sqrt()
                + (dist_sq128(groups[b].2, groups[c].2) as f64).sqrt();
            if len < best_len {
                best_len = len;
                best = (a, b, c);
            }
        }
        vec![best.0, best.1, best.2]
    };

    let push_segs = |dg: &mut DynSegGrid, segs: &[TrackSegment], net_id: u16, seg_clr: i64| {
        for s in segs {
            dg.push(DynSeg {
                layer: s.layer,
                a: s.a,
                b: s.b,
                half_w: s.width_nm / 2,
                clearance_nm: seg_clr,
                net_id,
                bbox: RectNm {
                    min_x: s.a.x.min(s.b.x),
                    min_y: s.a.y.min(s.b.y),
                    max_x: s.a.x.max(s.b.x),
                    max_y: s.a.y.max(s.b.y),
                },
            });
        }
    };
    let lc = grid.n_layers as u8;
    let push_vias = |dv: &mut Vec<DynVia>, vias: &[Via], net_id: u16, v_clr: i64| {
        for v in vias {
            dv.push(dyn_via_of(v, net_id, v_clr, lc));
        }
    };
    let clr = ctx_p.clr.max(ctx_n.clr);
    if k == 2 {
        let (ia, ib) = (order[0], order[1]);
        let ca = build_twin_pad_bridge_candidates(
            grid, ctx_p, ctx_n, &groups[ia].0, &groups[ia].1, groups[ib].2, groups[ib].2, false,
            dyn_grid, dyn_vias, scratch,
        );
        let cb = build_twin_pad_bridge_candidates(
            grid, ctx_p, ctx_n, &groups[ib].0, &groups[ib].1, groups[ia].2, groups[ia].2, false,
            dyn_grid, dyn_vias, scratch,
        );
        for ba in ca.iter().take(2) {
            for bb in cb.iter().take(2) {
                let mut all_bp = ba.bridge_p.clone();
                all_bp.extend(bb.bridge_p.iter().cloned());
                let mut all_bn = ba.bridge_n.clone();
                all_bn.extend(bb.bridge_n.iter().cloned());
                if !segs_mutually_clear(&all_bp, &all_bn, clr) {
                    continue;
                }
                let base_dg = dyn_grid.segs.len();
                push_segs(dyn_grid, &all_bp, ctx_p.net_id, ctx_p.clr);
                push_segs(dyn_grid, &all_bn, ctx_n.net_id, ctx_n.clr);
                let hop_res = route_coupled_diff_pair(
                    grid,
                    ctx_p,
                    ctx_n,
                    &[ba.out_p, bb.in_p],
                    &[ba.out_n, bb.in_n],
                    target_gap_nm,
                    dyn_grid,
                    dyn_vias,
                    scratch,
                    global_pops,
                    pair_pop_cap,
                    global_pop_limit,
                );
                dyn_grid.truncate(base_dg);
                let Some((mut sp, mut sn, vp, vn)) = hop_res else {
                    continue;
                };
                let checks = [
                    (ba.out_p.pos, ba.out_n.pos, ba.exit_dir),
                    (bb.in_p.pos, bb.in_n.pos, bb.exit_dir),
                ];
                if !coupled_clears_bridges(&sp, &sn, &all_bp, &all_bn, &checks, clr)
                    || !vias_clear_segs(&vp, &all_bn, clr)
                    || !vias_clear_segs(&vn, &all_bp, clr)
                {
                    continue;
                }
                sp.extend(all_bp);
                sn.extend(all_bn);
                return Some((sp, sn, vp, vn));
            }
        }
        None
    } else {
        let (ia, ib, ic) = (order[0], order[1], order[2]);
        let ca = build_twin_pad_bridge_candidates(
            grid, ctx_p, ctx_n, &groups[ia].0, &groups[ia].1, groups[ib].2, groups[ib].2, false,
            dyn_grid, dyn_vias, scratch,
        );
        let cb = build_twin_pad_bridge_candidates(
            grid, ctx_p, ctx_n, &groups[ib].0, &groups[ib].1, groups[ia].2, groups[ic].2, true,
            dyn_grid, dyn_vias, scratch,
        );
        let cc = build_twin_pad_bridge_candidates(
            grid, ctx_p, ctx_n, &groups[ic].0, &groups[ic].1, groups[ib].2, groups[ib].2, false,
            dyn_grid, dyn_vias, scratch,
        );
        for ba in ca.iter().take(2) {
            for bb in cb.iter().take(2) {
                for bc in cc.iter().take(2) {
                    let mut all_bp = ba.bridge_p.clone();
                    all_bp.extend(bb.bridge_p.iter().cloned());
                    all_bp.extend(bc.bridge_p.iter().cloned());
                    let mut all_bn = ba.bridge_n.clone();
                    all_bn.extend(bb.bridge_n.iter().cloned());
                    all_bn.extend(bc.bridge_n.iter().cloned());
                    if !segs_mutually_clear(&all_bp, &all_bn, clr) {
                        continue;
                    }
                    let base_dg = dyn_grid.segs.len();
                    let base_dv = dyn_vias.len();
                    push_segs(dyn_grid, &all_bp, ctx_p.net_id, ctx_p.clr);
                    push_segs(dyn_grid, &all_bn, ctx_n.net_id, ctx_n.clr);
                    let hop1 = route_coupled_diff_pair(
                        grid,
                        ctx_p,
                        ctx_n,
                        &[ba.out_p, bb.in_p],
                        &[ba.out_n, bb.in_n],
                        target_gap_nm,
                        dyn_grid,
                        dyn_vias,
                        scratch,
                        global_pops,
                        pair_pop_cap,
                        global_pop_limit,
                    );
                    let Some((mut sp1, mut sn1, mut vp1, mut vn1)) = hop1 else {
                        dyn_grid.truncate(base_dg);
                        continue;
                    };
                    push_segs(dyn_grid, &sp1, ctx_p.net_id, ctx_p.clr);
                    push_segs(dyn_grid, &sn1, ctx_n.net_id, ctx_n.clr);
                    push_vias(dyn_vias, &vp1, ctx_p.net_id, ctx_p.clr);
                    push_vias(dyn_vias, &vn1, ctx_n.net_id, ctx_n.clr);
                    let hop2_swap_n = !vp1.is_empty() && vn1.is_empty();
                    let hop2 = route_coupled_diff_pair_ex(
                        grid,
                        ctx_p,
                        ctx_n,
                        &[bb.out_p, bc.in_p],
                        &[bb.out_n, bc.in_n],
                        target_gap_nm,
                        hop2_swap_n,
                        dyn_grid,
                        dyn_vias,
                        scratch,
                        global_pops,
                        pair_pop_cap,
                        global_pop_limit,
                    );
                    dyn_grid.truncate(base_dg);
                    dyn_vias.truncate(base_dv);
                    let Some((sp2, sn2, vp2, vn2)) = hop2 else {
                        continue;
                    };
                    if !segs_mutually_clear(&sp1, &sn2, clr)
                        || !segs_mutually_clear(&sn1, &sp2, clr)
                        || !vias_clear_segs(&vp1, &sn2, clr)
                        || !vias_clear_segs(&vp2, &sn1, clr)
                        || !vias_clear_segs(&vn1, &sp2, clr)
                        || !vias_clear_segs(&vn2, &sp1, clr)
                        || !vias_clear_vias(&vp1, &vp2, ctx_p.min_drill_same)
                    {
                        continue;
                    }
                    sp1.extend(sp2);
                    sn1.extend(sn2);
                    vp1.extend(vp2);
                    vn1.extend(vn2);
                    let checks = [
                        (ba.out_p.pos, ba.out_n.pos, ba.exit_dir),
                        (bb.in_p.pos, bb.in_n.pos, bb.exit_dir),
                        (bb.out_p.pos, bb.out_n.pos, bb.exit_dir),
                        (bc.in_p.pos, bc.in_n.pos, bc.exit_dir),
                    ];
                    if !coupled_clears_bridges(&sp1, &sn1, &all_bp, &all_bn, &checks, clr)
                        || !vias_clear_segs(&vp1, &all_bn, clr)
                        || !vias_clear_segs(&vn1, &all_bp, clr)
                    {
                        continue;
                    }
                    sp1.extend(all_bp);
                    sn1.extend(all_bn);
                    return Some((sp1, sn1, vp1, vn1));
                }
            }
        }
        None
    }
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
#[inline(never)]
fn route_coupled_pairs_pass<'a>(
    coupled_pairs: &[(String, String, i64)],
    net_list: &'a [(i32, usize, String, Vec<PadTerminal>)],
    net_specs: &'a [NetSpecEntry],
    base_ctx: &RouteCtx<'a>,
    grid: &mut RouteGrid,
    dyn_grid: &mut DynSegGrid,
    dyn_vias: &mut Vec<DynVia>,
    scratch: &mut Scratch,
    global_pops: &mut usize,
    pair_pop_cap: usize,
    global_pop_limit: usize,
    total_iters: usize,
    watchdog: &EmergencyWatchdog,
) -> Result<Vec<(usize, Vec<TrackSegment>, Vec<Via>, i64)>, CoreError> {
    let lc = grid.n_layers as u8;
    let mut routed = Vec::new();
    for (net_p, net_n, gap_nm) in coupled_pairs {
        watchdog.check("coupled-pair", total_iters, *global_pops)?;
        if *global_pops >= global_pop_limit {
            break;
        }
        let Some(ni_p) = net_list.iter().position(|(_, _, n, _)| n == net_p) else {
            continue;
        };
        let Some(ni_n) = net_list.iter().position(|(_, _, n, _)| n == net_n) else {
            continue;
        };
        let make_ctx = |name: &'a str| -> RouteCtx<'a> {
            let sp = lookup_net_spec(net_specs, name);
            RouteCtx {
                net: name,
                net_id: sp.net_id,
                full_w: sp.full_w,
                neck_w: sp.neck_w,
                layer_widths: sp.layer_widths,
                clr: sp.clr,
                edge_clear: sp.edge_clear,
                v_drill: sp.v_drill,
                v_od: sp.v_od,
                is_high_current: sp.is_high_current,
                fine_pads: &sp.fine_pads,
                ..*base_ctx
            }
        };
        let ctx_p = make_ctx(net_list[ni_p].2.as_str());
        let ctx_n = make_ctx(net_list[ni_n].2.as_str());
        let p_terms = &net_list[ni_p].3;
        let n_terms = &net_list[ni_n].3;
        let coupled_res = if can_collapse_coupled_terms(p_terms, n_terms) {
            route_coupled_diff_pair_collapsed(
                grid,
                &ctx_p,
                &ctx_n,
                p_terms,
                n_terms,
                *gap_nm,
                dyn_grid,
                dyn_vias,
                scratch,
                global_pops,
                pair_pop_cap,
                global_pop_limit,
            )
        } else if p_terms.len() == 2 && n_terms.len() == 2 {
            route_coupled_diff_pair(
                grid,
                &ctx_p,
                &ctx_n,
                p_terms,
                n_terms,
                *gap_nm,
                dyn_grid,
                dyn_vias,
                scratch,
                global_pops,
                pair_pop_cap,
                global_pop_limit,
            )
            .or_else(|| {
                route_coupled_diff_pair_inner(
                    grid,
                    &ctx_p,
                    &ctx_n,
                    p_terms,
                    n_terms,
                    *gap_nm,
                    dyn_grid,
                    dyn_vias,
                    scratch,
                    global_pops,
                    pair_pop_cap,
                    global_pop_limit,
                )
            })
        } else if p_terms.len() == 3 && n_terms.len() == 3 {
            route_coupled_diff_pair_chain3(
                grid,
                &ctx_p,
                &ctx_n,
                p_terms,
                n_terms,
                *gap_nm,
                dyn_grid,
                dyn_vias,
                scratch,
                global_pops,
                pair_pop_cap,
                global_pop_limit,
            )
        } else {
            None
        };
        if let Some((segs_p, segs_n, vias_p, vias_n)) = coupled_res {
            for (ni, segs, vias, nid, clr) in [
                (ni_p, segs_p, vias_p, ctx_p.net_id, ctx_p.clr),
                (ni_n, segs_n, vias_n, ctx_n.net_id, ctx_n.clr),
            ] {
                for s in &segs {
                    dyn_grid.push(dyn_seg_of(s, nid, clr));
                }
                for v in &vias {
                    dyn_vias.push(dyn_via_of(v, nid, clr, lc));
                }
                routed.push((ni, segs, vias, clr));
            }
        }
    }
    Ok(routed)
}

#[inline(never)]
fn trace_phase1_start(
    tr: &mut TraceRecorder,
    iter: u32,
    net_list: &[(i32, usize, String, Vec<PadTerminal>)],
    prev_failed: &[String],
    prev_routed: &[String],
) {
    if iter > 1 {
        for (_, _, net_name, _) in net_list {
            if prev_failed.iter().any(|f| f == net_name) {
                tr.emit_rip(net_name, iter, RipWhy::Failed);
            } else if prev_routed.iter().any(|r| r == net_name) {
                tr.emit_rip(net_name, iter, RipWhy::Replaced);
            }
        }
    }
    let names: Vec<&str> = net_list.iter().map(|(_, _, n, _)| n.as_str()).collect();
    tr.emit_pass(1, iter, &names);
}

#[inline(never)]
fn trace_phase2_start(
    tr: &mut TraceRecorder,
    iter: u32,
    pf_iter: u32,
    ripup_set: &[usize],
    net_list: &[(i32, usize, String, Vec<PadTerminal>)],
    net_routes: &[NetRoute],
    prev_failed: &[String],
    prev_routed: &[String],
) {
    for &ni in ripup_set {
        let name = &net_list[ni].2;
        if pf_iter > 1 {
            let why = if !net_routes[ni].ok {
                RipWhy::Failed
            } else {
                RipWhy::Conflict
            };
            tr.emit_rip(name, iter, why);
        } else if prev_failed.iter().any(|f| f == name) {
            tr.emit_rip(name, iter, RipWhy::Failed);
        } else if prev_routed.iter().any(|r| r == name) {
            tr.emit_rip(name, iter, RipWhy::Replaced);
        }
    }
    let names: Vec<&str> = ripup_set
        .iter()
        .map(|&ni| net_list[ni].2.as_str())
        .collect();
    tr.emit_pass(2, iter, &names);
}

#[inline(never)]
fn trace_phase3_start(
    tr: &mut TraceRecorder,
    iter: u32,
    dirty_nets: &[usize],
    net_list: &[(i32, usize, String, Vec<PadTerminal>)],
    net_routes: &[NetRoute],
) {
    let names: Vec<&str> = dirty_nets
        .iter()
        .map(|&ni| net_list[ni].2.as_str())
        .collect();
    tr.emit_pass(3, iter, &names);
    for &ni in dirty_nets {
        if !net_routes[ni].tracks.is_empty() || !net_routes[ni].vias.is_empty() {
            tr.emit_rip(&net_list[ni].2, iter, RipWhy::Conflict);
        }
    }
}

#[inline(never)]
pub(crate) fn trace_final_route_state(
    tr: &mut TraceRecorder,
    state: &BoardState,
    selected_nets: Option<&[String]>,
    has_unrouted: bool,
) {
    if has_unrouted {
        for net_name in state.nets.keys() {
            if selected_nets.is_some_and(|ns| !ns.iter().any(|n| n == net_name)) {
                continue;
            }
            let (ncomp, airwires) = tracera_drc::net_connected_components(state, net_name);
            if ncomp > 1 {
                for aw in airwires {
                    tr.emit_unrouted(net_name, aw.a, aw.b);
                }
            }
        }
    }

    let mut by_net: BTreeMap<&str, (Vec<TrackSegment>, Vec<Via>)> = BTreeMap::new();
    for net_name in state.nets.keys() {
        if selected_nets.is_none_or(|ns| ns.iter().any(|n| n == net_name)) {
            by_net.entry(net_name.as_str()).or_default();
        }
    }
    for t in state.tracks.iter() {
        by_net.entry(t.net.as_str()).or_default().0.push(t.clone());
    }
    for v in state.vias.iter() {
        by_net.entry(v.net.as_str()).or_default().1.push(v.clone());
    }
    for (net_name, (tracks, vias)) in by_net {
        tr.emit_commit(net_name, &tracks, &vias);
    }

    for p in state.pours.iter() {
        tr.emit_pour(p);
    }
}

/// Main 2L/4L plane-preserving 3-phase PathFinder router entry point (§5.3, v1.2b).
pub fn autoroute_board(state: &mut BoardState, cfg: RouteConfig) -> Result<String, CoreError> {
    autoroute_board_traced(state, cfg, None)
}

/// Traced variant of [`autoroute_board`] emitting deterministic `pass`, `rip`, `route`,
/// `unrouted`, `commit`, and `pour` events into `trace` when `Some`.
pub fn autoroute_board_traced(
    state: &mut BoardState,
    cfg: RouteConfig,
    trace: Option<&mut TraceRecorder>,
) -> Result<String, CoreError> {
    if cfg.incremental {
        return crate::incremental::autoroute_incremental_traced(state, &cfg, trace);
    }
    autoroute_board_inner(state, cfg, trace, true)
}

pub(crate) fn autoroute_board_inner(
    state: &mut BoardState,
    cfg: RouteConfig,
    trace: Option<&mut TraceRecorder>,
    emit_final: bool,
) -> Result<String, CoreError> {
    autoroute_board_with_budgets(state, cfg, trace, emit_final, None)
}

fn autoroute_board_with_budgets(
    state: &mut BoardState,
    cfg: RouteConfig,
    mut trace: Option<&mut TraceRecorder>,
    emit_final: bool,
    budget_override: Option<PopBudgets>,
) -> Result<String, CoreError> {
    let outline = state
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::from_str("board(...) required before autoroute()"))?
        .clone();
    // Save O(1) Arc snapshots before mutating so an emergency wall-clock abort restores cleanly.
    let pre_tracks = Arc::clone(&state.tracks);
    let pre_vias = Arc::clone(&state.vias);
    let pre_pours = Arc::clone(&state.pours);
    let pre_pours_dirty = state.pours_dirty;
    let board_bb = outline.bbox();
    let rules = state.rules.clone();
    let layer_count = outline.layer_count;
    let n_layers = layer_count as usize;
    let all_layer_mask: u8 = u8::MAX >> (8 - layer_count.clamp(2, 8));
    let active_layers = Layer::all(layer_count);

    let is_selected = |net: &str| cfg.nets.as_ref().is_none_or(|ns| ns.iter().any(|n| n == net));

    // Remove ONLY unlocked auto tracks/vias belonging to selected nets (preserving unselected nets!)
    Arc::make_mut(&mut state.tracks)
        .retain(|t| !(is_selected(&t.net) && !t.locked && matches!(t.origin, CopperOrigin::Auto)));
    Arc::make_mut(&mut state.vias).retain(|v| {
        !(is_selected(&v.net)
            && !v.locked
            && matches!(v.origin, CopperOrigin::Auto | CopperOrigin::Stitch))
    });

    let net_covered_by_intent = |intent: &tracera_core::PlaneIntent| -> bool {
        let Some(b) = intent.bounds else {
            return true;
        };
        let Some(net) = state.nets.get(&intent.net) else {
            return false;
        };
        !net.pads.is_empty()
            && net
                .pads
                .iter()
                .all(|pr| state.resolve_pad(pr).is_some_and(|(_, _, pos)| b.contains_pt(pos)))
    };

    let mut plane_nets: Vec<(String, u8)> = Vec::new();
    let mut plane_bounds: Vec<(String, RectNm)> = Vec::new();
    let mut poured_layer_mask: u8 = 0;
    for p in state.plane_intents.iter() {
        let bit = 1u8 << p.layer.idx();
        if (bit & all_layer_mask) != 0 {
            poured_layer_mask |= bit;
            if net_covered_by_intent(p) {
                if let Some(entry) = plane_nets.iter_mut().find(|(k, _)| k == &p.net) {
                    entry.1 |= bit;
                } else {
                    plane_nets.push((p.net.clone(), bit));
                }
                if let Some(b) = p.bounds {
                    if let Some((_, acc)) = plane_bounds.iter_mut().find(|(k, _)| k == &p.net) {
                        let ix0 = acc.min_x.max(b.min_x);
                        let iy0 = acc.min_y.max(b.min_y);
                        let ix1 = acc.max_x.min(b.max_x);
                        let iy1 = acc.max_y.min(b.max_y);
                        if ix0 < ix1 && iy0 < iy1 {
                            *acc = RectNm::new(ix0, iy0, ix1, iy1);
                        }
                    } else {
                        plane_bounds.push((p.net.clone(), b));
                    }
                }
            }
        }
    }
    tracera_core::compact_sort_by(&mut plane_nets, |a, b| a.0.cmp(&b.0));
    let plane_mask_of = |name: &str| -> u8 {
        plane_nets
            .iter()
            .find(|(k, _)| k == name)
            .map(|(_, m)| *m)
            .unwrap_or(0)
    };
    let plane_bounds_of = |name: &str| -> Option<RectNm> {
        plane_bounds
            .iter()
            .find(|(k, _)| k == name)
            .map(|(_, b)| *b)
    };

    // Layer step multipliers indexed by Layer::idx() (`Top=0, Bottom=1, In1=2..In6=7`)
    let mut layer_mult = [1u32; 8];
    if n_layers == 2 {
        let has_top = (poured_layer_mask & 0b01) != 0;
        let has_bot = (poured_layer_mask & 0b10) != 0;
        if has_bot && !has_top {
            layer_mult[1] = 6;
        } else if has_top && !has_bot {
            layer_mult[0] = 6;
        }
    } else {
        let has_unpoured = (poured_layer_mask & all_layer_mask) != all_layer_mask;
        if has_unpoured {
            for li in 0..n_layers {
                if (poured_layer_mask & (1u8 << li)) != 0 {
                    let layer = Layer::from_idx(li).unwrap();
                    if layer.is_outer() {
                        // On 4L+ boards, if every net poured on this outer layer already has
                        // a dedicated inner plane (e.g. In1=GND + Bottom=GND), keep Bottom
                        // as a full-speed 1x secondary signal layer instead of starving 4L routing.
                        let backed_by_inner = state
                            .plane_intents
                            .iter()
                            .filter(|p| p.layer == layer)
                            .all(|p| (plane_mask_of(&p.net) & !0b11) != 0);
                        layer_mult[li] = if backed_by_inner { 1 } else { 3 };
                    } else {
                        layer_mult[li] = 8;
                    }
                }
            }
        }
    }

    let is_simple_rect = outline.cutouts.is_empty()
        && outline.corner_radius_nm == 0
        && outline.outer.len() == 4
        && outline.outer.iter().all(|p| {
            (p.x == board_bb.min_x || p.x == board_bb.max_x)
                && (p.y == board_bb.min_y || p.y == board_bb.max_y)
        });

    // Intern all net names deterministically into u16 IDs (0 = no-net sentinel)
    let mut interner = NetInterner::new();
    for name in state.nets.keys() {
        interner.intern(name);
    }
    for trk in state.tracks.iter() {
        interner.intern(&trk.net);
    }
    for v in state.all_vias() {
        interner.intern(&v.net);
    }
    for p in state.plane_intents.iter() {
        interner.intern(&p.net);
    }

    // 1. Build static obstacle index, static drills spatial index, EDF, and O(1) fine-pitch mask
    let mut static_obs: Vec<StaticObs> = Vec::new();
    let mut static_drills: Vec<StaticDrill> = Vec::new();
    let mut via_keepouts: Vec<Keepout> = Vec::new();
    // Per-component fine-pitch flags (O(P^2) once) + world pad-bbox centre (fanout axis origin;
    // footprints with a pin-1 origin must not get inward necks).
    let mut comp_fan: Vec<(&str, Vec<bool>, Pt)> = Vec::with_capacity(state.components.len());

    for comp in state.components.values() {
        let fine_flags = comp_fine_flags(comp);
        let mut pbb: Option<RectNm> = None;
        for pad in comp.pads.iter() {
            let q = comp.pad_world_pos(pad);
            let r = RectNm::new(q.x, q.y, q.x, q.y);
            pbb = Some(pbb.map_or(r, |b| b.union(&r)));
        }
        let centre = pbb.map_or(comp.pos, |b| b.center());
        comp_fan.push((comp.refdes.as_str(), fine_flags.clone(), centre));
        for pad in comp.pads.iter() {
            let net = state.pad_net(&comp.refdes, &pad.id).unwrap_or("");
            let net_id = interner.get(net);
            let mask_clr = pad
                .mask_expansion_nm
                .filter(|&m| m > rules.mask_expansion_nm)
                .map(|m| {
                    m + rules.min_mask_bridge_nm + rules.mask_expansion_nm.max(0) + 50_000
                })
                .unwrap_or(0);
            let net_clr = if net.is_empty() {
                rules.min_clearance_nm
            } else {
                state.net_clearance(net).max(rules.min_clearance_nm)
            }
            .max(mask_clr);

            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                let is_npth = pad.hole_type == HoleType::Npth;
                static_drills.push(StaticDrill {
                    p0,
                    p1,
                    dia_nm: dia,
                    net_id: if is_npth { 0 } else { net_id },
                    is_npth,
                    is_micro: false,
                    span: (1, layer_count),
                    layer_mask: all_layer_mask,
                });
                let dr = dia / 2;
                let dbb = RectNm::new(
                    p0.x.min(p1.x) - dr,
                    p0.y.min(p1.y) - dr,
                    p0.x.max(p1.x) + dr,
                    p0.y.max(p1.y) + dr,
                );
                if is_npth {
                    static_obs.push(StaticObs {
                        layer_mask: all_layer_mask,
                        net_id: 0,
                        bbox: dbb,
                        kind: StaticObsKind::FixedSeg {
                            a: p0,
                            b: p1,
                            half_w: dr,
                        },
                        clearance_nm: rules.min_npth_to_copper_nm,
                    });
                    continue;
                } else {
                    static_obs.push(StaticObs {
                        layer_mask: all_layer_mask,
                        net_id,
                        bbox: dbb,
                        kind: StaticObsKind::FixedSeg {
                            a: p0,
                            b: p1,
                            half_w: dr,
                        },
                        clearance_nm: rules.min_pth_to_copper_nm.max(rules.min_clearance_nm),
                    });
                }
            }

            if !pad.has_copper() {
                continue;
            }
            let rect = comp.pad_world_oriented(pad);
            // Prevent solder-wicking via-in-pad on 0402/0603 SMD passive pads (matches LintViaInPad).
            if layer_count <= 4
                && !pad.is_tht()
                && pad.thermal_relief
                && (comp.footprint_name.contains("0402") || comp.footprint_name.contains("0603"))
            {
                via_keepouts.push(Keepout {
                    label: String::new(),
                    shape: KeepoutShape::Rect(rect.bbox()),
                    layers: tracera_core::KeepoutLayers::Both,
                    block_copper: false,
                    block_vias: true,
                    block_components: false,
            block_pour: false,
            owner_ref: None,
        });
            }
            let mut outer_mask = 0u8;
            let mut inner_mask = 0u8;
            for &l in active_layers {
                if pad.occupies_layer(l, comp.side) {
                    if l.is_outer() {
                        outer_mask |= 1u8 << l.idx();
                    } else {
                        inner_mask |= 1u8 << l.idx();
                    }
                }
            }
            let mask_clr = pad
                .mask_expansion_nm
                .filter(|&m| m > rules.mask_expansion_nm)
                .map(|m| m + rules.min_mask_bridge_nm + 50_000)
                .unwrap_or(0);
            let outer_clr = net_clr.max(mask_clr);
            if outer_clr == net_clr {
                let mask = outer_mask | inner_mask;
                if mask != 0 {
                    static_obs.push(StaticObs {
                        layer_mask: mask,
                        net_id,
                        bbox: rect.bbox(),
                        kind: StaticObsKind::Pad(rect),
                        clearance_nm: net_clr,
                    });
                }
            } else {
                if outer_mask != 0 {
                    static_obs.push(StaticObs {
                        layer_mask: outer_mask,
                        net_id,
                        bbox: rect.bbox(),
                        kind: StaticObsKind::Pad(rect),
                        clearance_nm: outer_clr,
                    });
                }
                if inner_mask != 0 {
                    static_obs.push(StaticObs {
                        layer_mask: inner_mask,
                        net_id,
                        bbox: rect.bbox(),
                        kind: StaticObsKind::Pad(rect),
                        clearance_nm: net_clr,
                    });
                }
            }
        }
    }
    for trk in state.tracks.iter() {
        let hw = trk.width_nm / 2;
        let net_id = interner.get(&trk.net);
        let net_clr = state.net_clearance(&trk.net).max(rules.min_clearance_nm);
        static_obs.push(StaticObs {
            layer_mask: 1u8 << trk.layer.idx(),
            net_id,
            bbox: RectNm::new(
                trk.a.x.min(trk.b.x) - hw,
                trk.a.y.min(trk.b.y) - hw,
                trk.a.x.max(trk.b.x) + hw,
                trk.a.y.max(trk.b.y) + hw,
            ),
            kind: StaticObsKind::FixedSeg {
                a: trk.a,
                b: trk.b,
                half_w: hw,
            },
            clearance_nm: net_clr,
        });
    }
    for v in state.all_vias() {
        let r = v.outer_dia_nm / 2;
        let dr = v.drill_nm / 2;
        let net_id = interner.get(&v.net);
        let net_clr = state.net_clearance(&v.net).max(rules.min_clearance_nm);
        let v_mask = v.layer_mask(layer_count);
        let v_span = v.span_range(layer_count);
        static_drills.push(StaticDrill {
            p0: v.pos,
            p1: v.pos,
            dia_nm: v.drill_nm,
            net_id,
            is_npth: false,
            is_micro: v.kind == ViaKind::Micro,
            span: v_span,
            layer_mask: v_mask,
        });
        if v_mask != 0 {
            static_obs.push(StaticObs {
                layer_mask: v_mask,
                net_id,
                bbox: RectNm::new(v.pos.x - r, v.pos.y - r, v.pos.x + r, v.pos.y + r),
                kind: StaticObsKind::Circle { center: v.pos, r },
                clearance_nm: net_clr,
            });
            static_obs.push(StaticObs {
                layer_mask: v_mask,
                net_id,
                bbox: RectNm::new(v.pos.x - dr, v.pos.y - dr, v.pos.x + dr, v.pos.y + dr),
                kind: StaticObsKind::Circle {
                    center: v.pos,
                    r: dr,
                },
                clearance_nm: rules.min_pth_to_copper_nm.max(rules.min_clearance_nm),
            });
        }
    }
    for k in state.keepouts.iter() {
        if k.block_vias {
            via_keepouts.push(k.clone());
        }
        if !k.block_copper {
            continue;
        }
        let mask = k.layers.layer_mask(layer_count);
        if mask == 0 {
            continue;
        }
        match k.shape {
            KeepoutShape::Circle { center, radius_nm } => {
                static_obs.push(StaticObs {
                    layer_mask: mask,
                    net_id: 0,
                    bbox: k.shape.bbox(),
                    kind: StaticObsKind::Circle {
                        center,
                        r: radius_nm,
                    },
                    clearance_nm: rules.min_clearance_nm,
                });
            }
            KeepoutShape::Rect(r) => {
                let rr = OrientedRoundRect::new(r.center(), r.width(), r.height(), 0, 0);
                static_obs.push(StaticObs {
                    layer_mask: mask,
                    net_id: 0,
                    bbox: r,
                    kind: StaticObsKind::Pad(rr),
                    clearance_nm: rules.min_clearance_nm,
                });
            }
        }
    }

    let max_static_clr = static_obs
        .iter()
        .map(|o| o.clearance_nm)
        .max()
        .unwrap_or(rules.min_clearance_nm)
        .max(rules.min_clearance_nm);
    let max_static_extra_clear = (max_static_clr - rules.min_clearance_nm).max(0);

    let mut static_hash = SpatialHash::new(board_bb, DEFAULT_CELL_NM);
    for (i, ob) in static_obs.iter().enumerate() {
        static_hash.insert(i as u32, ob.bbox);
    }

    let mut drill_hash = SpatialHash::new(board_bb, DEFAULT_CELL_NM);
    let mut max_static_drill_r = 0i64;
    for (i, d) in static_drills.iter().enumerate() {
        let r = d.dia_nm / 2;
        max_static_drill_r = max_static_drill_r.max(r);
        let dbb = RectNm::new(
            d.p0.x.min(d.p1.x) - r,
            d.p0.y.min(d.p1.y) - r,
            d.p0.x.max(d.p1.x) + r,
            d.p0.y.max(d.p1.y) + r,
        );
        drill_hash.insert(i as u32, dbb);
    }

    // Bump grid step if board exceeds 2000 cells so large/fine-grid boards are NEVER truncated!
    let mut step = cfg.grid_nm.max(10_000);
    let max_dim = board_bb.width().max(board_bb.height());
    if max_dim > 250_000_000 {
        step = step.max(250_000);
    }
    if max_dim > 2000 * step {
        step = (max_dim + 1999) / 2000;
    }
    let mut grid = RouteGrid::new(board_bb, step, n_layers);
    grid.build_static_edf(
        &static_obs,
        &outline,
        rules.min_copper_to_edge_nm,
        rules.min_clearance_nm,
        is_simple_rect,
    );

    let mut net_list: Vec<(i32, usize, String, Vec<PadTerminal>)> = Vec::new();
    // Monotonic fine-pitch connector bus order: (net, outer-to-inner rank) for signal nets on a
    // dense single-row connector; every other net keeps the legacy order.
    let mut bus_rank: Vec<(String, u32)> = Vec::new();
    let mut row_ranks: Vec<(&tracera_core::Component, Vec<Option<u32>>)> = Vec::new();
    for c in state.components.values() {
        let r = dense_row_ranks(state, c);
        if !r.is_empty() {
            row_ranks.push((c, r));
        }
    }
    for (name, net) in state.nets.iter() {
        if !is_selected(name) {
            continue;
        }
        if plane_mask_of(name) == 0 {
            let r = net
                .pads
                .iter()
                .filter_map(|pr| {
                    let (comp, ranks) = row_ranks.iter().find(|(c, _)| c.refdes == pr.refdes)?;
                    ranks[comp.pads.iter().position(|p| p.id == pr.pad_id)?]
                })
                .min();
            if let Some(r) = r {
                bus_rank.push((name.clone(), r));
            }
        }
        let mut terms = Vec::new();
        for pr in &net.pads {
            if let Some((comp, pad, pos)) = state.resolve_pad(pr) {
                if !pad.has_copper() {
                    continue;
                }
                let mut layer_mask = 0u8;
                for &l in active_layers {
                    if pad.occupies_layer(l, comp.side) {
                        layer_mask |= 1u8 << l.idx();
                    }
                }
                let pi = comp.pads.iter().position(|p| std::ptr::eq(p, pad)).unwrap_or(0);
                // `fine_pitch` (stub width, fine mask) stays the footprint flag; sibling pitch only
                // makes the pad eligible for neck fanout, so already-routable boards are untouched.
                let fine = pad.fine_pitch;
                let (comp_id, sib, centre) = comp_fan
                    .binary_search_by_key(&comp.refdes.as_str(), |e| e.0)
                    .ok()
                    .map_or((u32::MAX, fine, comp.pos), |idx| {
                        let (_, f, c) = &comp_fan[idx];
                        (idx as u32, f.get(pi).copied().unwrap_or(fine), *c)
                    });
                let rect = comp.pad_world_oriented(pad);
                let (out_dir, out_half) = pad_out_dir(centre, &rect, sib);
                terms.push(PadTerminal {
                    pos,
                    rect,
                    layer_mask,
                    fine_pitch: fine,
                    thermal_relief: pad.thermal_relief,
                    pad_w: pad.size.0,
                    pad_h: pad.size.1,
                    out_dir,
                    out_half,
                    comp_id,
                });
            }
        }
        if terms.len() < 2 {
            continue;
        }
        let is_plane = plane_mask_of(name) != 0;
        let is_diff = state.diff_pairs.iter().any(|d| d.net_p == *name || d.net_n == *name);
        let prio = if is_plane {
            100
        } else if is_diff {
            -100 - net.class.priority
        } else {
            -net.class.priority
        };
        net_list.push((prio, terms.len(), name.clone(), terms));
    }
    let rank_of = |n: &str| bus_rank.iter().find(|(k, _)| k == n).map(|(_, r)| *r);
    tracera_core::compact_sort_by(&mut net_list, |a, b| {
        a.0.cmp(&b.0)
            .then_with(|| rank_of(&a.2).cmp(&rank_of(&b.2)))
            .then(a.1.cmp(&b.1))
            .then(a.2.cmp(&b.2))
    });

    let existing_tracks = Arc::clone(&state.tracks);
    let existing_vias = state.all_vias();
    let existing_pours = Arc::clone(&state.pours);
    let total_pairs: usize = net_list
        .iter()
        .map(|n| n.1.saturating_sub(1))
        .sum::<usize>()
        .max(1);
    let max_iters = cfg.ripup.clamp(1, 50);
    let (eff_timeout_ms, def_pair_pop_cap, def_global_pop_limit, def_budget_scale_pct) =
        compute_pop_budgets(state.components.len(), total_pairs, max_iters, cfg.timeout_ms);
    let budgets = budget_override.unwrap_or(PopBudgets {
        pair_pop_cap: def_pair_pop_cap,
        global_pop_limit: def_global_pop_limit,
        pf_pop_limit: None,
        p3_pop_limit: None,
        budget_scale_pct: def_budget_scale_pct,
    });
    let pair_pop_cap = budgets.pair_pop_cap;
    let global_pop_limit = budgets.global_pop_limit;
    let budget_scale_pct = budgets.budget_scale_pct;
    let watchdog = EmergencyWatchdog::start(cfg.timeout_ms, eff_timeout_ms);
    let mut global_pops = 0usize;
    let mut hit_budget = false;
    let mut scratch = Scratch::new();
    let mut dyn_grid = DynSegGrid::new(board_bb, n_layers);

    let mut best_tracks: Vec<TrackSegment> = Vec::new();
    let mut best_vias: Vec<Via> = Vec::new();
    let mut best_unrouted = usize::MAX;
    let mut best_split_excess = usize::MAX;
    let mut last_bottleneck: Option<String> = None;

    let mut total_iters = 0usize;
    let mut net_specs: Vec<NetSpecEntry> = Vec::with_capacity(net_list.len());
    for (_, _, net_name, terms) in &mut net_list {
        let net_id = interner.get(net_name);
        let full_w = state.net_trace_width(net_name);
        let clr = state.net_clearance(net_name).max(rules.min_clearance_nm);
        let current_ma = state
            .nets
            .get(net_name)
            .and_then(|n| n.class.current_ma)
            .unwrap_or(0);
        let is_high_current = full_w >= 500_000 || current_ma >= 1_000;
        let same_net_pos: Vec<Pt> = terms.iter().map(|t| t.pos).collect();
        // High-current power nets NEVER silently neck down outside their own fine-pitch pads
        // (or medium-pitch SMD pads whose clearance envelope to a foreign same-component sibling
        // cannot fit `full_w >= 1.0 mm`, such as 1.27 mm SOIC-8 pads on a 4 A / 1.8 mm rail).
        let mut fine_pads: Vec<(u8, Pt, i64, i64)> = Vec::new();
        for t in terms.iter_mut() {
            if t.fine_pitch {
                let pad_nw = if is_high_current {
                    t.pad_w.min(t.pad_h).clamp(rules.min_trace_nm.min(full_w), full_w)
                } else {
                    full_w.min(rules.min_trace_nm)
                };
                let pad_max_half = t.out_half.max(t.pad_w.max(t.pad_h) / 2);
                let pad_r = if is_high_current {
                    if full_w >= 1_500_000 {
                        (pad_max_half + full_w / 2 + clr + 200_000).clamp(1_500_000, 2_000_000)
                    } else {
                        800_000
                    }
                } else {
                    1_200_000
                };
                fine_pads.push((t.layer_mask, t.pos, pad_r, pad_nw));
            } else if is_high_current && full_w >= 1_000_000 && t.comp_id != u32::MAX {
                let refdes = comp_fan[t.comp_id as usize].0;
                if let Some(comp) = state.components.get(refdes) {
                    let is_smd = comp.pads.iter().any(|p| {
                        p.hole_type == HoleType::None && comp.pad_world_pos(p) == t.pos
                    });
                    if is_smd {
                        let mut min_sib_d = i64::MAX;
                        for sib in &comp.pads {
                            if !sib.has_copper() {
                                continue;
                            }
                            let mut sib_mask = 0u8;
                            for &l in active_layers {
                                if sib.occupies_layer(l, comp.side) {
                                    sib_mask |= 1u8 << l.idx();
                                }
                            }
                            if (sib_mask & t.layer_mask) == 0 {
                                continue;
                            }
                            let sp = comp.pad_world_pos(sib);
                            if sp == t.pos || same_net_pos.contains(&sp) {
                                continue;
                            }
                            let d = point_to_oriented_roundrect_dist(t.pos, &comp.pad_world_oriented(sib));
                            if d > 0 && d < min_sib_d {
                                min_sib_d = d;
                            }
                        }
                        if min_sib_d < i64::MAX && min_sib_d - clr < full_w / 2 + 100_000 {
                            t.fine_pitch = true;
                            let max_fit_w = (2 * (min_sib_d - clr)).max(rules.min_trace_nm);
                            let pad_nw = t
                                .pad_w
                                .min(t.pad_h)
                                .min(max_fit_w)
                                .clamp(rules.min_trace_nm.min(full_w), full_w);
                            let pad_max_half = t.out_half.max(t.pad_w.max(t.pad_h) / 2);
                            let pad_r = (pad_max_half + full_w / 2 + clr + 200_000)
                                .clamp(1_500_000, 2_000_000);
                            fine_pads.push((t.layer_mask, t.pos, pad_r, pad_nw));
                        }
                    }
                }
            }
        }
        let neck_w = if is_high_current {
            fine_pads
                .iter()
                .map(|&(_, _, _, nw)| nw)
                .min()
                .unwrap_or(full_w)
        } else {
            full_w.min(rules.min_trace_nm)
        };
        let is_hv = state
            .nets
            .get(net_name)
            .and_then(|n| n.class.voltage_mv)
            .is_some_and(|mv| mv >= 60_000);
        let edge_clear = if is_hv {
            rules.min_copper_to_edge_nm.max(clr)
        } else {
            rules.min_copper_to_edge_nm
        };
        let mut layer_widths = [full_w; 8];
        if let Some(dp) = state
            .diff_pairs
            .iter()
            .find(|d| d.impedance_ohm.is_some() && (d.net_p == *net_name || d.net_n == *net_name))
        {
            if let Some(z) = dp.impedance_ohm {
                let eff_gap = dp.gap_nm.unwrap_or_else(|| {
                    rules
                        .min_clearance_nm
                        .max(if layer_count >= 4 { 150_000 } else { 200_000 })
                });
                let has_explicit_w = state
                    .nets
                    .get(net_name)
                    .and_then(|n| n.class.width_nm)
                    .is_some();
                for &layer in active_layers {
                    // Always compute exact stripline width on inner layers (In1..In6) instead of
                    // reusing Top microstrip width; also fill outer layers when width wasn't set.
                    if !layer.is_outer() || (!has_explicit_w && layer_count >= 4) {
                        if let Ok(w_nm) = tracera_core::imp_width_on_layer_nm(
                            outline.stackup,
                            layer,
                            z as f64,
                            true,
                            eff_gap,
                        ) {
                            layer_widths[layer.idx()] = w_nm.max(rules.min_trace_nm);
                        }
                    }
                }
            }
        }
        let (mut v_drill, mut v_od) = state.net_via_spec(net_name);
        let nc_opt = state.nets.get(net_name).map(|n| &n.class);
        if nc_opt.and_then(|c| c.via_drill_nm).is_none() {
            let min_10_1 = (outline.thickness_nm + 9) / 10;
            let min_drill_50 = ((min_10_1 + 49_999) / 50_000) * 50_000;
            v_drill = v_drill.max(min_drill_50);
        }
        if nc_opt.and_then(|c| c.via_od_nm).is_none() {
            v_od = v_od
                .max(rules.min_via_od_nm)
                .max(v_drill + 2 * rules.min_via_annular_nm);
        }
        net_specs.push((
            net_name.clone(),
            NetSpec {
                net_id,
                full_w,
                neck_w,
                layer_widths,
                clr,
                edge_clear,
                v_drill,
                v_od,
                is_high_current,
                fine_pads,
            },
        ));
    }
    tracera_core::compact_sort_by(&mut net_specs, |a, b| a.0.cmp(&b.0));
    // Sensitive/noisy coupling classes (soft A* penalty ONLY when both classes exist)
    let mut couple: Vec<(u16, u8)> = Vec::new();
    for (name, net) in state.nets.iter() {
        if plane_mask_of(name) != 0 {
            continue;
        }
        let cls = net_couple_class(state, net);
        if cls != 0 {
            couple.push((interner.get(name), cls));
        }
    }
    if !(couple.iter().any(|c| c.1 == 1) && couple.iter().any(|c| c.1 == 2)) {
        couple.clear();
    }
    let via_cost_u32 = (cfg.via_cost * 10.0).round() as u32;
    let base_ctx = RouteCtx {
        net: "",
        net_id: 0,
        full_w: 0,
        neck_w: 0,
        layer_widths: [0; 8],
        clr: 0,
        v_drill: 0,
        v_od: 0,
        is_high_current: false,
        fine_pads: &[],
        via_cost: via_cost_u32,
        layer_mult,
        edge_clear: rules.min_copper_to_edge_nm,
        min_pth_to_copper: rules.min_pth_to_copper_nm,
        min_drill_diff: rules.min_drill_to_drill_diff_nm,
        min_drill_same: rules.min_drill_to_drill_same_nm,
        min_microvia_drill_to_drill: rules.min_microvia_drill_to_drill_nm,
        allow_stacked_microvias: rules.allow_stacked_microvias,
        max_static_extra_clear,
        max_static_drill_r,
        board_bb,
        is_simple_rect,
        outline: &outline,
        static_obs: &static_obs,
        static_hash: &static_hash,
        static_drills: &static_drills,
        drill_hash: &drill_hash,
        via_keepouts: &via_keepouts,
    };
    macro_rules! build_ctx {
        ($net_name:expr) => {{
            let name_s: &str = $net_name;
            let sp = lookup_net_spec(&net_specs, name_s);
            RouteCtx {
                net: name_s,
                net_id: sp.net_id,
                full_w: sp.full_w,
                neck_w: sp.neck_w,
                layer_widths: sp.layer_widths,
                clr: sp.clr,
                edge_clear: sp.edge_clear,
                v_drill: sp.v_drill,
                v_od: sp.v_od,
                is_high_current: sp.is_high_current,
                fine_pads: &sp.fine_pads,
                ..base_ctx
            }
        }};
    }

    let mut coupled_pairs: Vec<(String, String, i64)> = Vec::new();
    {
        let mut claimed: Vec<&str> = Vec::new();
        for dp in state.diff_pairs.iter() {
            if dp.net_p == dp.net_n
                || claimed.contains(&dp.net_p.as_str())
                || claimed.contains(&dp.net_n.as_str())
                || plane_mask_of(&dp.net_p) != 0
                || plane_mask_of(&dp.net_n) != 0
            {
                continue;
            }
            let p_terms_opt = net_list
                .iter()
                .find(|(_, _, n, _)| n == &dp.net_p)
                .map(|x| x.3.as_slice());
            let n_terms_opt = net_list
                .iter()
                .find(|(_, _, n, _)| n == &dp.net_n)
                .map(|x| x.3.as_slice());
            let (Some(pt), Some(nt)) = (p_terms_opt, n_terms_opt) else {
                continue;
            };
            let direct_ok = pt.len() == nt.len() && (pt.len() == 2 || pt.len() == 3);
            let collapsible_ok = can_collapse_coupled_terms(pt, nt);
            if direct_ok || collapsible_ok {
                let gap_nm = dp
                    .gap_nm
                    .unwrap_or_else(|| rules.min_clearance_nm.max(150_000));
                coupled_pairs.push((dp.net_p.clone(), dp.net_n.clone(), gap_nm));
                claimed.push(dp.net_p.as_str());
                claimed.push(dp.net_n.as_str());
            }
        }
    }

    // Trace bookkeeping (remains empty / zero allocations when `trace.is_none()`).
    let mut prev_failed: Vec<String> = Vec::new();
    let mut prev_routed: Vec<String> = Vec::new();

    macro_rules! check_emergency {
        ($stage:expr) => {
            if let Err(e) = watchdog.check($stage, total_iters, global_pops) {
                state.tracks = pre_tracks;
                state.vias = pre_vias;
                state.pours = pre_pours;
                state.pours_dirty = pre_pours_dirty;
                return Err(e);
            }
        };
    }

    check_emergency!("init");

    for _heal_round in 0..MAX_SPLIT_PLANE_HEAL_ROUNDS {
        check_emergency!("heal-round");
        let mut cur_tracks: Vec<TrackSegment> = Vec::new();
        let mut cur_vias: Vec<Via> = Vec::new();
        let mut dyn_vias: Vec<DynVia> = Vec::new();
        let mut unrouted: usize = usize::MAX;
        let mut round_best_tracks: Vec<TrackSegment> = Vec::new();
        let mut round_best_vias: Vec<Via> = Vec::new();
        let mut round_best_unrouted: usize = usize::MAX;

        // =========================================================================
        // PHASE 1: Fast strict-legal pass (`negotiate = false`, ZERO `occ` allocation)
        // Dense boards (>25 pairs) transition to PathFinder earlier so negotiated
        // congestion gets the bulk of the iteration & pop budget.
        // =========================================================================
        let phase1_iters = if n_layers >= 4 && total_pairs > 25 { 3 } else { 6 };
        let phase1_cap = (total_iters + phase1_iters).min(max_iters);
        while total_iters < phase1_cap {
            check_emergency!("phase1");
            total_iters += 1;
            cur_tracks.clear();
            cur_vias.clear();
            dyn_grid.clear();
            dyn_vias.clear();
            unrouted = 0;

            if let Some(tr) = trace.as_deref_mut() {
                trace_phase1_start(
                    tr,
                    total_iters as u32,
                    &net_list,
                    &prev_failed,
                    &prev_routed,
                );
                prev_failed.clear();
                prev_routed.clear();
            }

            let mut failed_nets: Vec<String> = Vec::new();
            let mut failed_corridors: Vec<RectNm> = Vec::new();

            // Coupled dual-track differential-pair pass BEFORE general single-ended net routing
            let mut coupled_done = vec![false; net_list.len()];
            if !coupled_pairs.is_empty() {
                let coupled_routed = match route_coupled_pairs_pass(
                    &coupled_pairs,
                    &net_list,
                    &net_specs,
                    &base_ctx,
                    &mut grid,
                    &mut dyn_grid,
                    &mut dyn_vias,
                    &mut scratch,
                    &mut global_pops,
                    pair_pop_cap,
                    global_pop_limit,
                    total_iters,
                    &watchdog,
                ) {
                    Ok(v) => v,
                    Err(e) => {
                        state.tracks = pre_tracks;
                        state.vias = pre_vias;
                        state.pours = pre_pours;
                        state.pours_dirty = pre_pours_dirty;
                        return Err(e);
                    }
                };
                for (ni, segs, vias, _) in coupled_routed {
                    if let Some(tr) = trace.as_deref_mut() {
                        tr.emit_route(&net_list[ni].2, total_iters as u32, &segs, &vias, true);
                        if !segs.is_empty() || !vias.is_empty() {
                            prev_routed.push(net_list[ni].2.clone());
                        }
                    }
                    cur_tracks.extend(segs);
                    cur_vias.extend(vias);
                    coupled_done[ni] = true;
                }
            }

            for (ni, (_, _, net_name, terms)) in net_list.iter().enumerate() {
                if coupled_done[ni] {
                    continue;
                }
                check_emergency!("phase1");
                let pmask = plane_mask_of(net_name);
                // Poured-plane nets (prio 100, routed last) are not starved by the signal-net budget
                // (each via drop is locally bounded); only the deterministic plane hard cap stops them.
                let hard = global_pops >= plane_hard_pop_limit(global_pop_limit);
                if hard || (pmask == 0 && global_pops >= global_pop_limit) {
                    hit_budget = true;
                    unrouted += terms.len().saturating_sub(1).max(1);
                    continue;
                }
                let ctx = build_ctx!(net_name);
                let pbounds = plane_bounds_of(net_name);
                let (ntrks, nvias, nunr, nbneck, ncorrs) = route_single_net(
                    &mut grid,
                    &ctx,
                    terms,
                    pmask,
                    pbounds,
                    &existing_tracks,
                    &existing_vias,
                    &existing_pours,
                    &dyn_grid,
                    &dyn_vias,
                    &mut scratch,
                    &mut global_pops,
                    pair_pop_cap,
                    global_pop_limit,
                    false,
                    0,
                    &couple,
                );
                if let Some(tr) = trace.as_deref_mut() {
                    tr.emit_route(net_name, total_iters as u32, &ntrks, &nvias, nunr == 0);
                    if nunr > 0 {
                        prev_failed.push(net_name.clone());
                    } else if !ntrks.is_empty() || !nvias.is_empty() {
                        prev_routed.push(net_name.clone());
                    }
                }
                for s in ntrks {
                    dyn_grid.push(dyn_seg_of(&s, ctx.net_id, ctx.clr));
                    cur_tracks.push(s);
                }
                for v in nvias {
                    dyn_vias.push(dyn_via_of(&v, ctx.net_id, ctx.clr, layer_count));
                    cur_vias.push(v);
                }
                if nunr > 0 {
                    unrouted += nunr;
                    failed_nets.push(net_name.clone());
                    if nbneck.is_some() {
                        last_bottleneck = nbneck;
                    }
                    failed_corridors.extend(ncorrs);
                }
            }

            if unrouted < round_best_unrouted {
                round_best_unrouted = unrouted;
                round_best_tracks = cur_tracks.clone();
                round_best_vias = cur_vias.clone();
            }
            if unrouted == 0 {
                break;
            }
            let mut fset = failed_nets;
            tracera_core::compact_sort(&mut fset);
            fset.dedup();
            tracera_core::compact_sort_by(&mut net_list, |a, b| {
                let fa = fset.binary_search(&a.2).is_err();
                let fb = fset.binary_search(&b.2).is_err();
                fa.cmp(&fb).then(a.0.cmp(&b.0)).then(a.2.cmp(&b.2))
            });
            for seg in &cur_tracks {
                let li = seg.layer.idx();
                let sbb = RectNm::new(
                    seg.a.x.min(seg.b.x),
                    seg.a.y.min(seg.b.y),
                    seg.a.x.max(seg.b.x),
                    seg.a.y.max(seg.b.y),
                );
                let in_bottleneck = failed_corridors.iter().any(|c| c.intersects(&sbb));
                bump_seg_history(&mut grid, li, seg.a, seg.b, if in_bottleneck { 14 } else { 4 });
            }
        }

        // =========================================================================
        // PHASE 2 + PHASE 3: PathFinder Negotiated-Congestion + Strict-Legal Finalization
        // Lazily allocates `grid.occ` ONLY when Phase 1 exits with `unrouted > 0`!
        // Guarantee Phase 2+3 has a dedicated pop budget even if Phase 1 saturated `global_pop_limit`.
        // =========================================================================
        check_emergency!("phase2");
        let pf_pop_limit = budgets.pf_pop_limit.unwrap_or_else(|| {
            global_pop_limit
                .max(global_pops + 1_600_000 * budget_scale_pct / 100)
                .min(4_800_000 * budget_scale_pct / 100)
        });
        if unrouted > 0 && global_pops >= pf_pop_limit {
            hit_budget = true;
        }
        if unrouted > 0 && total_iters < max_iters && global_pops < pf_pop_limit {
            grid.ensure_occ();
            let num_nets = net_list.len();
            let mut net_routes: Vec<NetRoute> = (0..num_nets).map(|_| NetRoute::empty()).collect();
            let mut coupled_seeded = vec![false; num_nets];
            if !coupled_pairs.is_empty() {
                dyn_grid.clear();
                dyn_vias.clear();
                let coupled_routed = match route_coupled_pairs_pass(
                    &coupled_pairs,
                    &net_list,
                    &net_specs,
                    &base_ctx,
                    &mut grid,
                    &mut dyn_grid,
                    &mut dyn_vias,
                    &mut scratch,
                    &mut global_pops,
                    pair_pop_cap,
                    pf_pop_limit,
                    total_iters,
                    &watchdog,
                ) {
                    Ok(v) => v,
                    Err(e) => {
                        state.tracks = pre_tracks;
                        state.vias = pre_vias;
                        state.pours = pre_pours;
                        state.pours_dirty = pre_pours_dirty;
                        return Err(e);
                    }
                };
                for (ni, segs, vias, clr) in coupled_routed {
                    if let Some(tr) = trace.as_deref_mut() {
                        let name = &net_list[ni].2;
                        let p2_iter = (total_iters + 1) as u32;
                        if prev_failed.iter().any(|f| f == name) {
                            tr.emit_rip(name, p2_iter, RipWhy::Failed);
                        } else if prev_routed.iter().any(|r| r == name) {
                            tr.emit_rip(name, p2_iter, RipWhy::Replaced);
                        }
                        tr.emit_route(name, p2_iter, &segs, &vias, true);
                    }
                    let occ_cells = rasterize_net_occ(&mut grid, &segs, &vias, clr);
                    net_routes[ni] = NetRoute {
                        tracks: segs,
                        vias,
                        occ_cells,
                        ok: true,
                    };
                    coupled_seeded[ni] = true;
                }
            }
            let mut ripup_set: Vec<usize> = (0..num_nets)
                .filter(|&ni| !coupled_seeded[ni])
                .collect();
            let mut pf_iter = 0u32;

            while total_iters < max_iters
                && !ripup_set.is_empty()
                && global_pops < pf_pop_limit
            {
                check_emergency!("phase2");
                total_iters += 1;
                pf_iter += 1;
                let p_fac: u32 = (8 + pf_iter * 6).min(128);
                let h_inc: u32 = (6 + pf_iter * 2).min(24);

                if let Some(tr) = trace.as_deref_mut() {
                    trace_phase2_start(
                        tr,
                        total_iters as u32,
                        pf_iter,
                        &ripup_set,
                        &net_list,
                        &net_routes,
                        &prev_failed,
                        &prev_routed,
                    );
                }

                // Rip up ONLY nets scheduled for reroute
                for &ni in &ripup_set {
                    coupled_seeded[ni] = false;
                    unrasterize_net_occ(&mut grid, &net_routes[ni].occ_cells);
                    net_routes[ni].tracks.clear();
                    net_routes[ni].vias.clear();
                    net_routes[ni].occ_cells.clear();
                    net_routes[ni].ok = false;
                }

                // Route ripped-up nets with PathFinder soft congestion pricing (`negotiate = true`)
                let mut conflicts = vec![false; num_nets];
                for &ni in &ripup_set {
                    check_emergency!("phase2");
                    let (_, _, ref net_name, ref terms) = net_list[ni];
                    let pmask = plane_mask_of(net_name);
                    let hard = global_pops >= plane_hard_pop_limit(pf_pop_limit);
                    if hard || (pmask == 0 && global_pops >= pf_pop_limit) {
                        hit_budget = true;
                        conflicts[ni] = true;
                        continue;
                    }
                    let ctx = build_ctx!(net_name);
                    let pbounds = plane_bounds_of(net_name);
                    let (ntrks, nvias, nunr, nbneck, _) = route_single_net(
                        &mut grid,
                        &ctx,
                        terms,
                        pmask,
                        pbounds,
                        &existing_tracks,
                        &existing_vias,
                        &existing_pours,
                        &dyn_grid,
                        &dyn_vias,
                        &mut scratch,
                        &mut global_pops,
                        pair_pop_cap,
                        pf_pop_limit,
                        true,
                        p_fac,
                        &couple,
                    );
                    let occ_cells = rasterize_net_occ(&mut grid, &ntrks, &nvias, ctx.clr);
                    net_routes[ni] = NetRoute {
                        tracks: ntrks,
                        vias: nvias,
                        occ_cells,
                        ok: nunr == 0,
                    };
                    if let Some(tr) = trace.as_deref_mut() {
                        tr.emit_route(
                            net_name,
                            total_iters as u32,
                            &net_routes[ni].tracks,
                            &net_routes[ni].vias,
                            net_routes[ni].ok,
                        );
                    }
                    if nunr > 0 {
                        conflicts[ni] = true;
                        if nbneck.is_some() {
                            last_bottleneck = nbneck;
                        }
                    }
                }

                // Rebuild exact DynSegGrid / DynVia snapshot for exact DRC conflict detection
                dyn_grid.clear();
                dyn_vias.clear();
                for ni in 0..num_nets {
                    let net_name = &net_list[ni].2;
                    let sp = lookup_net_spec(&net_specs, net_name);
                    let (nid, clr) = (sp.net_id, sp.clr);
                    for s in &net_routes[ni].tracks {
                        dyn_grid.push(dyn_seg_of(s, nid, clr));
                    }
                    for (vi, v) in net_routes[ni].vias.iter().enumerate() {
                        dyn_vias.push(DynVia {
                            via_id: Some((ni, vi)),
                            ..dyn_via_of(v, nid, clr, layer_count)
                        });
                    }
                }

                // Identify nets with exact DRC collisions or failed pairs (exact DRC prevents false
                // fine-pitch QFN halo loops; occ > 1 still prices congestion & bumps history!).
                let mut bumped_cells: Vec<(usize, usize)> = Vec::new();
                for ni in 0..num_nets {
                    let net_name = &net_list[ni].2;
                    let ctx = build_ctx!(net_name);
                    let mut has_conflict = false;
                    for s in &net_routes[ni].tracks {
                        if !ctx.dyn_seg_is_clear(
                            s.layer,
                            s.a,
                            s.b,
                            s.width_nm,
                            &dyn_grid,
                            &dyn_vias,
                        ) {
                            has_conflict = true;
                            bump_seg_history(&mut grid, s.layer.idx(), s.a, s.b, h_inc);
                        }
                    }
                    for (vi, v) in net_routes[ni].vias.iter().enumerate() {
                        if !ctx.dyn_via_is_clear(
                            &grid,
                            v.pos,
                            &dyn_grid,
                            &dyn_vias,
                            Some((ni, vi)),
                        ) {
                            has_conflict = true;
                            bump_via_history(&mut grid, v.pos, h_inc);
                        }
                    }
                    if has_conflict {
                        for &(li, ci) in &net_routes[ni].occ_cells {
                            if grid.occ[li][ci] > 1 {
                                bumped_cells.push((li, ci));
                            }
                        }
                        conflicts[ni] = true;
                    }
                }
                tracera_core::compact_sort(&mut bumped_cells);
                bumped_cells.dedup();
                for (li, ci) in bumped_cells {
                    let occ = grid.occ[li][ci];
                    let delta = (h_inc / 2).max(2).saturating_mul((occ - 1) as u32);
                    grid.history[li][ci] =
                        grid.history[li][ci].saturating_add(delta).min(1500);
                }

                ripup_set = (0..num_nets).filter(|&i| conflicts[i]).collect();
                if ripup_set.is_empty() {
                    break;
                }
                // Deterministic priority order: highest priority nets first
                tracera_core::compact_sort_by(&mut ripup_set, |&a, &b| {
                    net_list[a]
                        .0
                        .cmp(&net_list[b].0)
                        .then(net_list[a].2.cmp(&net_list[b].2))
                });
            }

            // =====================================================================
            // PHASE 3: Strict-Legal DRC-Clean Finalization (ZERO overlaps committed!)
            // =====================================================================
            dyn_grid.clear();
            dyn_vias.clear();
            let mut final_tracks: Vec<TrackSegment> = Vec::new();
            let mut final_vias: Vec<Via> = Vec::new();
            let mut dirty_nets: Vec<usize> = Vec::new();

            for ni in 0..num_nets {
                let net_name = &net_list[ni].2;
                let ctx = build_ctx!(net_name);
                let nr = &net_routes[ni];
                let all_legal = nr.ok
                    && nr.tracks.iter().all(|s| {
                        ctx.seg_is_clear(
                            &grid,
                            s.layer,
                            s.a,
                            s.b,
                            s.width_nm,
                            &dyn_grid,
                            &dyn_vias,
                            &mut scratch,
                        )
                    })
                    && nr.vias.iter().enumerate().all(|(vi, v)| {
                        ctx.via_is_clear(&grid, v.pos, &dyn_grid, &dyn_vias, &mut scratch)
                            && nr.vias[(vi + 1)..].iter().all(|vj| {
                                let req = ctx.v_drill + ctx.min_drill_same;
                                dist_sq128(v.pos, vj.pos) >= (req as i128) * (req as i128)
                            })
                    });
                if all_legal {
                    let mut pinned: Vec<Pt> = net_list[ni].3.iter().map(|t| t.pos).collect();
                    pinned.extend(
                        existing_vias
                            .iter()
                            .filter(|v| v.net == *net_name)
                            .map(|v| v.pos),
                    );
                    pinned.extend(nr.vias.iter().map(|v| v.pos));
                    let polished = if coupled_seeded[ni] {
                        nr.tracks.clone()
                    } else {
                        smooth_path_drc_gated(
                            &grid,
                            &ctx,
                            nr.tracks.clone(),
                            &pinned,
                            &dyn_grid,
                            &dyn_vias,
                            &mut scratch,
                        )
                    };
                    for s in polished {
                        dyn_grid.push(dyn_seg_of(&s, ctx.net_id, ctx.clr));
                        final_tracks.push(s);
                    }
                    for v in &nr.vias {
                        dyn_vias.push(dyn_via_of(v, ctx.net_id, ctx.clr, layer_count));
                        final_vias.push(v.clone());
                    }
                } else {
                    dirty_nets.push(ni);
                }
            }

            let p3_pop_limit = budgets.p3_pop_limit.unwrap_or_else(|| {
                pf_pop_limit
                    .max(global_pops + 500_000 * budget_scale_pct / 100)
                    .min(5_400_000 * budget_scale_pct / 100)
            });
            let p3_iter = (total_iters + 1) as u32;
            if !dirty_nets.is_empty() {
                if let Some(tr) = trace.as_deref_mut() {
                    trace_phase3_start(tr, p3_iter, &dirty_nets, &net_list, &net_routes);
                }
            }
            let mut final_unrouted = 0usize;
            for ni in dirty_nets {
                check_emergency!("phase3");
                let (_, _, ref net_name, ref terms) = net_list[ni];
                let pmask = plane_mask_of(net_name);
                let hard = global_pops >= plane_hard_pop_limit(p3_pop_limit);
                if hard || (pmask == 0 && global_pops >= p3_pop_limit) {
                    hit_budget = true;
                    final_unrouted += terms.len().saturating_sub(1).max(1);
                    continue;
                }
                let ctx = build_ctx!(net_name);
                let pbounds = plane_bounds_of(net_name);
                let (ntrks, nvias, nunr, nbneck, _) = route_single_net(
                    &mut grid,
                    &ctx,
                    terms,
                    pmask,
                    pbounds,
                    &existing_tracks,
                    &existing_vias,
                    &existing_pours,
                    &dyn_grid,
                    &dyn_vias,
                    &mut scratch,
                    &mut global_pops,
                    pair_pop_cap,
                    p3_pop_limit,
                    false,
                    0,
                    &couple,
                );
                if let Some(tr) = trace.as_deref_mut() {
                    tr.emit_route(net_name, p3_iter, &ntrks, &nvias, nunr == 0);
                }
                for s in ntrks {
                    dyn_grid.push(dyn_seg_of(&s, ctx.net_id, ctx.clr));
                    final_tracks.push(s);
                }
                for v in nvias {
                    dyn_vias.push(dyn_via_of(&v, ctx.net_id, ctx.clr, layer_count));
                    final_vias.push(v);
                }
                if nunr > 0 {
                    final_unrouted += nunr;
                    if nbneck.is_some() {
                        last_bottleneck = nbneck;
                    }
                }
            }

            if trace.is_some() {
                prev_failed.clear();
                prev_routed.clear();
                for (_, _, name, _) in &net_list {
                    if final_tracks.iter().any(|t| &t.net == name)
                        || final_vias.iter().any(|v| &v.net == name)
                    {
                        prev_routed.push(name.clone());
                    }
                }
            }

            if final_unrouted <= round_best_unrouted {
                round_best_unrouted = final_unrouted;
                round_best_tracks = final_tracks;
                round_best_vias = final_vias;
            }
        }

        if round_best_unrouted == usize::MAX {
            break;
        }

        check_emergency!("commit");

        // Commit round tracks & vias while PRESERVING unselected auto-routed nets!
        commit_routed(
            state,
            &is_selected,
            round_best_tracks.clone(),
            round_best_vias.clone(),
        );

        state.pours_dirty = true;
        materialize_pours(state)?;

        // Generalized 2L/4L split-plane heal across all poured plane nets!
        let mut split_excess = 0usize;
        for (pname, pmask) in &plane_nets {
            let pmask = *pmask;
            let (ncomp, _) = tracera_drc::net_connected_components(state, pname);
            if ncomp > 1 {
                split_excess += ncomp - 1;
                for seg in &round_best_tracks {
                    let li = seg.layer.idx();
                    if (pmask & (1u8 << li)) != 0 {
                        bump_seg_history(&mut grid, li, seg.a, seg.b, 35);
                    }
                }
            }
        }
        if (round_best_unrouted, split_excess) < (best_unrouted, best_split_excess) {
            best_unrouted = round_best_unrouted;
            best_split_excess = split_excess;
            best_tracks = round_best_tracks;
            best_vias = round_best_vias;
        }
        if split_excess == 0 || total_iters >= max_iters {
            break;
        }
    }

    // Post-route via passes on the global best: ping-pong via pruning (gated by plane split)
    // followed by high-current parallel via clusters (never silently rolled back for a soft split).
    let mut post_tracks = best_tracks.clone();
    let mut post_vias = best_vias.clone();
    let mut prune_changed = 0usize;
    if !best_vias.is_empty() {
        let spec_of = |n: &str| {
            net_specs
                .binary_search_by(|(k, _)| k.as_str().cmp(n))
                .ok()
                .map(|i| &net_specs[i].1)
        };
        let rebuild_dyn = |tracks: &[TrackSegment], vias: &[Via], dg: &mut DynSegGrid, dvs: &mut Vec<DynVia>| {
            dg.clear();
            dvs.clear();
            for s in tracks {
                if let Some(sp) = spec_of(&s.net) {
                    dg.push(dyn_seg_of(s, sp.net_id, sp.clr));
                }
            }
            for v in vias {
                if let Some(sp) = spec_of(&v.net) {
                    dvs.push(dyn_via_of(v, sp.net_id, sp.clr, layer_count));
                }
            }
        };
        let mut dvs: Vec<DynVia> = Vec::new();
        rebuild_dyn(&post_tracks, &post_vias, &mut dyn_grid, &mut dvs);
        for (_, _, name, terms) in net_list.iter() {
            if !post_vias.iter().any(|v| &v.net == name)
                || plane_mask_of(name) != 0
                || spec_of(name).is_none()
                || state
                    .diff_pairs
                    .iter()
                    .any(|d| &d.net_p == name || &d.net_n == name)
            {
                continue;
            }
            let ctx = build_ctx!(name);
            let mut nt: Vec<TrackSegment> = post_tracks
                .iter()
                .filter(|t| &t.net == name)
                .cloned()
                .collect();
            let mut nv: Vec<Via> = post_vias
                .iter()
                .filter(|v| &v.net == name)
                .cloned()
                .collect();
            let n_chg = prune_ping_pong_vias(
                &grid,
                &ctx,
                &mut nt,
                &mut nv,
                terms,
                &mut dyn_grid,
                &dvs,
                &mut scratch,
            );
            if n_chg > 0 {
                prune_changed += n_chg;
                post_tracks.retain(|t| &t.net != name);
                post_tracks.extend(nt);
                post_vias.retain(|v| &v.net != name);
                post_vias.extend(nv);
            }
        }
        // Commit pruning only if it does not split any poured plane further.
        let mut base_tracks = best_tracks;
        let mut base_vias = best_vias;
        if prune_changed > 0 {
            commit_routed(state, &is_selected, post_tracks.clone(), post_vias.clone());
            let keep_pruned = if plane_nets.is_empty() {
                true
            } else {
                state.pours_dirty = true;
                materialize_pours(state)?;
                plane_split_excess(state, &plane_nets) <= best_split_excess
            };
            if keep_pruned {
                base_tracks = post_tracks;
                base_vias = post_vias;
            }
        }
        // Apply high-current parallel via clusters on top of the kept base solution.
        let mut cl_tracks = base_tracks;
        let mut cl_vias = base_vias;
        rebuild_dyn(&cl_tracks, &cl_vias, &mut dyn_grid, &mut dvs);
        for (_, _, name, terms) in net_list.iter() {
            if !cl_vias.iter().any(|v| &v.net == name)
                || plane_mask_of(name) != 0
                || spec_of(name).is_none()
                || state
                    .diff_pairs
                    .iter()
                    .any(|d| &d.net_p == name || &d.net_n == name)
            {
                continue;
            }
            let ma = state
                .nets
                .get(name)
                .and_then(|n| n.class.current_ma)
                .unwrap_or(0);
            if ma < 1_500 {
                continue;
            }
            let ctx = build_ctx!(name);
            let mut nt: Vec<TrackSegment> = cl_tracks
                .iter()
                .filter(|t| &t.net == name)
                .cloned()
                .collect();
            let mut nv: Vec<Via> = cl_vias
                .iter()
                .filter(|v| &v.net == name)
                .cloned()
                .collect();
            let n_chg = add_via_cluster(
                &grid,
                &ctx,
                &mut nt,
                &mut nv,
                terms,
                cluster_vias(ma, ctx.v_drill),
                &mut dyn_grid,
                &mut dvs,
                &mut scratch,
            );
            if n_chg > 0 {
                cl_tracks.retain(|t| &t.net != name);
                cl_tracks.extend(nt);
                cl_vias.retain(|v| &v.net != name);
                cl_vias.extend(nv);
            }
        }
        commit_routed(state, &is_selected, cl_tracks, cl_vias);
    } else {
        commit_routed(state, &is_selected, best_tracks, best_vias);
    }

    // Locked post-route pipeline order:
    // 1. Diff-pair octilinear meandering (before teardrops & pours!)
    // 2. Drilled-junction teardrops (before pours!)
    // 3. Copper pours (subtracts meandered tracks & foreign teardrops!)
    match_diff_pair_lengths(state);
    materialize_teardrops(state);
    state.pours_dirty = true;
    materialize_pours(state)?;

    // 4. GND return vias beside CLK*/XTAL*/USB_D*/diff-pair layer transitions (must land inside
    //    GND pour on >= 2 layers; rolled back if any poured plane splits further).
    let sig_vias: Vec<(Pt, i64)> = state
        .vias
        .iter()
        .filter(|v| {
            matches!(v.origin, CopperOrigin::Auto)
                && is_selected(&v.net)
                && wants_return_via(state, &v.net)
        })
        .map(|v| (v.pos, v.outer_dia_nm))
        .collect();
    if !sig_vias.is_empty() {
        let n0 = state.vias.len();
        let before = plane_split_excess(state, &plane_nets);
        if crate::pours::add_gnd_return_vias(state, &sig_vias)? > 0
            && plane_split_excess(state, &plane_nets) > before
        {
            Arc::make_mut(&mut state.vias).truncate(n0);
            state.pours_dirty = true;
            materialize_pours(state)?;
        }
    }

    // 5. Split-plane pocket heal: stitch still-isolated pour islands to the opposite layer
    //    (plane islands are not part of `best_unrouted`, so the summary is unaffected).
    if !plane_nets.is_empty() {
        let heal: Vec<String> =
            plane_nets.iter().map(|(n, _)| n.clone()).filter(|n| is_selected(n)).collect();
        crate::pours::heal_plane_pockets(state, &heal)?;
    }

    if emit_final {
        if let Some(tr) = trace {
            trace_final_route_state(tr, state, cfg.nets.as_deref(), best_unrouted > 0);
        }
    }

    if best_unrouted == 0 {
        Ok(format!(
            "routed in {} iter(s), {} pops",
            total_iters, global_pops
        ))
    } else {
        let budget_exhausted = hit_budget || global_pops >= global_pop_limit;
        let bneck_is_budget = last_bottleneck
            .as_deref()
            .is_some_and(|s| s.contains("budget exhausted"));
        if budget_exhausted && (last_bottleneck.is_none() || bneck_is_budget) {
            Ok(format!(
                "partial route: {} unrouted ({} iters, {} pops; work budget exhausted: limit={} pops — try increasing timeout_ms/ripup or grid=0.25)",
                best_unrouted, total_iters, global_pops, global_pop_limit
            ))
        } else {
            let mut bneck = last_bottleneck.unwrap_or_else(|| "congested".into());
            append_bottleneck_components(state, &mut bneck);
            Ok(format!(
                "partial route: {} unrouted ({} iters; bottleneck: {})",
                best_unrouted, total_iters, bneck
            ))
        }
    }
}

/// Append nearest crowding component refdeses around `@ (X,Y)` so LLMs know WHICH parts to space apart.
#[inline(never)]
fn append_bottleneck_components(state: &BoardState, bneck: &mut String) {
    let Some(at_idx) = bneck.rfind("@ (") else {
        return;
    };
    let rest = &bneck[at_idx + 3..];
    let Some(end_idx) = rest.find(')') else {
        return;
    };
    let mut parts = rest[..end_idx].split(',');
    let (Some(xs), Some(ys)) = (parts.next(), parts.next()) else {
        return;
    };
    let (Ok(x_mm), Ok(y_mm)) = (xs.trim().parse::<f64>(), ys.trim().parse::<f64>()) else {
        return;
    };
    let pt = Pt::new((x_mm * 1e6).round() as i64, (y_mm * 1e6).round() as i64);
    let mut near: Vec<(i128, &str)> = Vec::new();
    for (refdes, comp) in state.components.iter() {
        let bb = comp.world_courtyard_bbox().expand(2_500_000);
        if bb.contains_pt(pt) {
            let d2 = dist_sq128(pt, comp.pos);
            near.push((d2, refdes.as_str()));
        }
    }
    if near.is_empty() {
        return;
    }
    // Simple deterministic insertion sort (tiny N <= ~10, zero extra sort monomorphization)
    for i in 1..near.len() {
        let mut j = i;
        while j > 0 && near[j] < near[j - 1] {
            near.swap(j, j - 1);
            j -= 1;
        }
    }
    bneck.push_str(" near ");
    for (k, &(_, r)) in near.iter().take(3).enumerate() {
        if k > 0 {
            bneck.push_str(", ");
        }
        bneck.push_str(r);
    }
    // Suggest a concrete 2.0 mm shift away from the bottleneck ONLY if it fits safely inside
    // the board outline and does NOT overlap any other component's courtyard/pads!
    if let Some(outline) = state.outline.as_ref() {
        let bb = outline.bbox();
        let shift_cand = near.iter().find_map(|&(_, r)| {
            let c = state.components.get(r)?;
            if c.locked
                || state
                    .placement_dag
                    .get(r)
                    .and_then(|pc| pc.locks_edge_axis())
                    .is_some()
            {
                return None;
            }
            Some((r, c))
        });
        if let Some((r, c)) = shift_cand {
            let mut dx = c.pos.x - pt.x;
            let mut dy = c.pos.y - pt.y;
            if dx == 0 && dy == 0 {
                let ctr = bb.center();
                dx = ctr.x - pt.x;
                dy = ctr.y - pt.y;
            }
            let pref = if dx.abs() >= dy.abs() {
                let sx = if dx >= 0 { 2_000_000 } else { -2_000_000 };
                let sy = if dy >= 0 { 2_000_000 } else { -2_000_000 };
                [(sx, 0), (0, sy), (0, -sy), (-sx, 0)]
            } else {
                let sx = if dx >= 0 { 2_000_000 } else { -2_000_000 };
                let sy = if dy >= 0 { 2_000_000 } else { -2_000_000 };
                [(0, sy), (sx, 0), (-sx, 0), (0, -sy)]
            };
            // Safe clamp margins that never panic even on tiny (< 4 mm) boards!
            let mx = (bb.width() / 4).min(2_000_000);
            let my = (bb.height() / 4).min(2_000_000);
            let (lo_x, hi_x) = (bb.min_x + mx, bb.max_x - mx);
            let (lo_y, hi_y) = (bb.min_y + my, bb.max_y - my);
            let orig_bb = c.world_courtyard_bbox();
            let c_tht = c.pads.iter().any(|p| p.hole_type != HoleType::None);
            for (sx, sy) in pref {
                let nx = if lo_x <= hi_x {
                    (c.pos.x + sx).clamp(lo_x, hi_x)
                } else {
                    c.pos.x
                };
                let ny = if lo_y <= hi_y {
                    (c.pos.y + sy).clamp(lo_y, hi_y)
                } else {
                    c.pos.y
                };
                if nx == c.pos.x && ny == c.pos.y {
                    continue;
                }
                let ddx = nx - c.pos.x;
                let ddy = ny - c.pos.y;
                let cand_bb = RectNm::new(
                    orig_bb.min_x + ddx,
                    orig_bb.min_y + ddy,
                    orig_bb.max_x + ddx,
                    orig_bb.max_y + ddy,
                );
                let inside = point_in_polygon(Pt::new(nx, ny), &outline.outer)
                    && point_in_polygon(Pt::new(cand_bb.min_x, cand_bb.min_y), &outline.outer)
                    && point_in_polygon(Pt::new(cand_bb.max_x, cand_bb.max_y), &outline.outer)
                    && point_in_polygon(Pt::new(cand_bb.min_x, cand_bb.max_y), &outline.outer)
                    && point_in_polygon(Pt::new(cand_bb.max_x, cand_bb.min_y), &outline.outer)
                    && !outline.cutouts.iter().any(|cut| {
                        point_in_polygon(Pt::new(nx, ny), cut)
                    });
                if !inside {
                    continue;
                }
                let overlaps = state.components.iter().any(|(other_ref, other)| {
                    if other_ref == r {
                        return false;
                    }
                    let same_side_or_tht = other.side == c.side
                        || c_tht
                        || other.pads.iter().any(|p| p.hole_type != HoleType::None);
                    same_side_or_tht && cand_bb.intersects(&other.world_courtyard_bbox())
                });
                if !overlaps {
                    let _ = std::fmt::Write::write_fmt(
                        bneck,
                        format_args!(
                            " — try {} | at({:.1}, {:.1})",
                            r,
                            nx as f64 / 1e6,
                            ny as f64 / 1e6
                        ),
                    );
                    return;
                }
            }
        }
    }
    bneck.push_str(" — increase spacing/gap");
}

#[derive(Clone, Copy)]
struct RouteCtx<'a> {
    net: &'a str,
    net_id: u16,
    full_w: i64,
    neck_w: i64,
    layer_widths: [i64; 8],
    clr: i64,
    v_drill: i64,
    v_od: i64,
    is_high_current: bool,
    fine_pads: &'a [(u8, Pt, i64, i64)],
    via_cost: u32,
    layer_mult: [u32; 8],
    edge_clear: i64,
    min_pth_to_copper: i64,
    min_drill_diff: i64,
    min_drill_same: i64,
    min_microvia_drill_to_drill: i64,
    allow_stacked_microvias: bool,
    max_static_extra_clear: i64,
    max_static_drill_r: i64,
    board_bb: RectNm,
    is_simple_rect: bool,
    outline: &'a BoardOutline,
    static_obs: &'a [StaticObs],
    static_hash: &'a SpatialHash,
    static_drills: &'a [StaticDrill],
    drill_hash: &'a SpatialHash,
    via_keepouts: &'a [Keepout],
}

impl<'a> RouteCtx<'a> {
    /// Layer-specific full trace width (respects inner stripline impedance widths when configured).
    #[inline]
    fn full_w_on(&self, layer: Layer) -> i64 {
        self.layer_widths[layer.idx()]
    }

    /// True iff `p` on `layer` lies within a fine/pinched pad zone belonging to THIS net.
    #[inline]
    fn own_fine_zone_width(&self, layer: Layer, p: Pt) -> Option<i64> {
        if self.fine_pads.is_empty() {
            return None;
        }
        let lbit = 1u8 << layer.idx();
        let mut best: Option<i64> = None;
        for &(lmask, fp, rad, nw) in self.fine_pads {
            if (lmask & lbit) != 0 && dist_sq128(p, fp) <= (rad as i128) * (rad as i128) {
                best = Some(best.map_or(nw, |cur| cur.min(nw)));
            }
        }
        best
    }

    /// Per-net, per-layer neckdown width lookup: ONLY necks down around THIS net's own fine-pitch pads!
    #[inline]
    fn seg_width_cells(&self, grid: &RouteGrid, layer: Layer, ci1: usize, ci2: usize) -> i64 {
        let fw = self.full_w_on(layer);
        if self.neck_w < fw && !self.fine_pads.is_empty() {
            let p1 = grid.cell_pt(ci1 % grid.cols, ci1 / grid.cols);
            let p2 = grid.cell_pt(ci2 % grid.cols, ci2 / grid.cols);
            return self.seg_width_pts(layer, p1, p2);
        }
        fw
    }

    #[inline]
    fn seg_width_pts(&self, layer: Layer, a: Pt, b: Pt) -> i64 {
        let fw = self.full_w_on(layer);
        if self.neck_w < fw && !self.fine_pads.is_empty() {
            if self.is_high_current {
                let lbit = 1u8 << layer.idx();
                let seg_len2 = dist_sq128(a, b);
                let mut best: Option<i64> = None;
                for &(lmask, fp, rad, nw) in self.fine_pads {
                    let r2 = (rad as i128) * (rad as i128);
                    if (lmask & lbit) != 0
                        && seg_len2 <= r2
                        && dist_sq128(a, fp) <= r2
                        && dist_sq128(b, fp) <= r2
                    {
                        best = Some(best.map_or(nw, |cur| cur.min(nw)));
                    }
                }
                if let Some(nw) = best {
                    return nw.min(fw);
                }
            } else if let Some(nw) = self
                .own_fine_zone_width(layer, a)
                .or_else(|| self.own_fine_zone_width(layer, b))
            {
                return nw.min(fw);
            }
        }
        fw
    }

    /// Exact board outline & cutout clearance check for segment `(a, b)` with clearance `ec = edge_clear + half_w`.
    fn seg_clears_outline(&self, a: Pt, b: Pt, ec: i64) -> bool {
        // O(1) exact fast pass for rounded-rectangle boards (no cutouts):
        // Outside the 4 corner squares of size (corner_radius + ec), the rounded-rect boundary
        // coincides identically with board_bb (already verified against `ec` by caller!).
        if self.outline.cutouts.is_empty() && self.outline.corner_radius_nm > 0 {
            let cr = self.outline.corner_radius_nm + ec;
            let sx0 = a.x.min(b.x);
            let sx1 = a.x.max(b.x);
            let sy0 = a.y.min(b.y);
            let sy1 = a.y.max(b.y);
            let x_clear_of_corners =
                sx0 >= self.board_bb.min_x + cr && sx1 <= self.board_bb.max_x - cr;
            let y_clear_of_corners =
                sy0 >= self.board_bb.min_y + cr && sy1 <= self.board_bb.max_y - cr;
            if x_clear_of_corners || y_clear_of_corners {
                return true;
            }
        }
        let mid = Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2);
        if !point_in_polygon(a, &self.outline.outer)
            || !point_in_polygon(b, &self.outline.outer)
            || !point_in_polygon(mid, &self.outline.outer)
        {
            return false;
        }
        for cut in &self.outline.cutouts {
            if point_in_polygon(a, cut) || point_in_polygon(b, cut) || point_in_polygon(mid, cut) {
                return false;
            }
        }
        let ec2 = (ec as i128) * (ec as i128);
        let n_edge = self.outline.outer.len();
        for ei in 0..n_edge {
            if segment_to_segment_dist_sq(
                a,
                b,
                self.outline.outer[ei],
                self.outline.outer[(ei + 1) % n_edge],
            ) < ec2
            {
                return false;
            }
        }
        for cut in &self.outline.cutouts {
            let cn = cut.len();
            if cn < 3 {
                continue;
            }
            for ci in 0..cn {
                if segment_to_segment_dist_sq(a, b, cut[ci], cut[(ci + 1) % cn]) < ec2 {
                    return false;
                }
            }
        }
        true
    }

    /// Dynamic inter-net copper check (DynSegGrid + DynVia copper/PTH drill wall on `layer`).
    #[inline]
    fn dyn_seg_is_clear(
        &self,
        layer: Layer,
        a: Pt,
        b: Pt,
        width: i64,
        dyn_grid: &DynSegGrid,
        dyn_vias: &[DynVia],
    ) -> bool {
        let half_w = width / 2;
        if !dyn_grid.is_clear(layer, self.net_id, a, b, half_w, self.clr) {
            return false;
        }
        let bit = 1u8 << layer.idx();
        let min_x = a.x.min(b.x);
        let max_x = a.x.max(b.x);
        let min_y = a.y.min(b.y);
        let max_y = a.y.max(b.y);
        for dv in dyn_vias {
            if (dv.layer_mask & bit) == 0 {
                continue;
            }
            if dv.net_id != 0 && dv.net_id == self.net_id {
                continue;
            }
            let req_cu = half_w + dv.r + self.clr.max(dv.clearance_nm);
            let req_dr = half_w + dv.drill_r + self.min_pth_to_copper;
            let req = req_cu.max(req_dr);
            if dv.pos.x + req < min_x
                || dv.pos.x - req > max_x
                || dv.pos.y + req < min_y
                || dv.pos.y - req > max_y
            {
                continue;
            }
            if point_to_segment_dist_sq(dv.pos, a, b) < (req as i128) * (req as i128) {
                return false;
            }
        }
        true
    }

    /// Static hard-obstacle check: outline, cutouts, O(1) lower-bound EDF fast path, exact i128 SpatialHash.
    #[inline]
    fn static_seg_is_clear(
        &self,
        grid: &RouteGrid,
        layer: Layer,
        a: Pt,
        b: Pt,
        width: i64,
        scratch: &mut Scratch,
    ) -> bool {
        let half_w = width / 2;
        let ec = self.edge_clear + half_w;
        if a.x < self.board_bb.min_x + ec
            || a.x > self.board_bb.max_x - ec
            || a.y < self.board_bb.min_y + ec
            || a.y > self.board_bb.max_y - ec
            || b.x < self.board_bb.min_x + ec
            || b.x > self.board_bb.max_x - ec
            || b.y < self.board_bb.min_y + ec
            || b.y > self.board_bb.max_y - ec
        {
            return false;
        }

        let li = layer.idx();
        let bit = 1u8 << li;
        let req_static = half_w + self.clr;

        // O(1) sound lower-bound static EDF fast path (~95% of grid steps):
        // Uses exact Euclidean ceil(L2/2) + midpoint-to-grid snap_nm!
        let mid = Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2);
        let (mcx, mcy) = grid.pt_to_cell(mid);
        let seg_half_len = if a == b {
            0
        } else {
            (isqrt128(dist_sq128(a, b)) + 2) / 2
        };
        if mcx >= 0
            && mcy >= 0
            && (mcx as usize) < grid.cols
            && (mcy as usize) < grid.rows
        {
            let gmid = grid.cell_pt(mcx as usize, mcy as usize);
            let snap_nm = if mid == gmid {
                0
            } else {
                isqrt128(dist_sq128(mid, gmid)) + 2
            };
            let d_edf = grid.edf[li][grid.idx(mcx as usize, mcy as usize)] as i64;
            if d_edf > 0 && d_edf >= req_static + seg_half_len + snap_nm {
                return true;
            }
        }

        // Exact outline & cutout edge check (when board is non-rect / has cutouts / rounded corners)
        if !self.is_simple_rect && !self.seg_clears_outline(a, b, ec) {
            return false;
        }

        // Exact i128 SpatialHash fallback (~5% near pads/edges, skips same-net pads, NEVER skips net_id == 0!)
        let min_x = a.x.min(b.x);
        let max_x = a.x.max(b.x);
        let min_y = a.y.min(b.y);
        let max_y = a.y.max(b.y);
        let seg_bb = RectNm::new(min_x, min_y, max_x, max_y);
        let sbb = seg_bb.expand(req_static + self.max_static_extra_clear + 100_000);
        self.static_hash
            .query_unsorted(sbb, &mut scratch.cand, &mut scratch.ep_buf, &mut scratch.ep);
        for &id in &scratch.cand {
            let ob = &self.static_obs[id as usize];
            if ob.layer_mask & bit == 0 {
                continue;
            }
            if ob.net_id != 0 && ob.net_id == self.net_id {
                continue;
            }
            let req = half_w + self.clr.max(ob.clearance_nm);
            if !ob.bbox.expand(req).intersects(&seg_bb) {
                continue;
            }
            if static_obs_seg_dist(a, b, ob) < req {
                return false;
            }
        }
        true
    }

    /// Hybrid O(1) lower-bound Euclidean EDF + exact i128 SpatialHash fallback + O(1) DynSegGrid!
    #[inline]
    fn seg_is_clear(
        &self,
        grid: &RouteGrid,
        layer: Layer,
        a: Pt,
        b: Pt,
        width: i64,
        dyn_grid: &DynSegGrid,
        dyn_vias: &[DynVia],
        scratch: &mut Scratch,
    ) -> bool {
        self.dyn_seg_is_clear(layer, a, b, width, dyn_grid, dyn_vias)
            && self.static_seg_is_clear(grid, layer, a, b, width, scratch)
    }

    #[inline]
    fn seg_is_clear_mode(
        &self,
        grid: &RouteGrid,
        layer: Layer,
        a: Pt,
        b: Pt,
        width: i64,
        dyn_grid: &DynSegGrid,
        dyn_vias: &[DynVia],
        scratch: &mut Scratch,
        negotiate: bool,
    ) -> bool {
        if negotiate {
            self.static_seg_is_clear(grid, layer, a, b, width, scratch)
        } else {
            self.seg_is_clear(grid, layer, a, b, width, dyn_grid, dyn_vias, scratch)
        }
    }

    /// Span-aware drill-to-drill wall requirement (returns `0` when dielectric spans do not overlap
    /// and stacked-microvia policy is satisfied).
    #[inline]
    fn drill_pair_req(
        &self,
        a_span: (u8, u8),
        a_is_micro: bool,
        b_span: (u8, u8),
        b_is_micro: bool,
        same_net: bool,
        a_r: i64,
        b_r: i64,
    ) -> i64 {
        if !spans_diel_overlap(a_span, b_span) {
            if a_is_micro
                && b_is_micro
                && !self.allow_stacked_microvias
                && (a_span.1 == b_span.0 || b_span.1 == a_span.0)
            {
                return a_r + b_r + self.min_microvia_drill_to_drill;
            }
            return 0;
        }
        let wall = if a_is_micro && b_is_micro {
            self.min_microvia_drill_to_drill
        } else if same_net {
            self.min_drill_same
        } else {
            self.min_drill_diff
        };
        a_r + b_r + wall
    }

    /// Static hard-obstacle check for through-vias across ALL `0..grid.n_layers`.
    fn static_via_is_clear(&self, grid: &RouteGrid, pos: Pt, scratch: &mut Scratch) -> bool {
        let r = self.v_od / 2;
        let ec = self.edge_clear + r;
        if pos.x < self.board_bb.min_x + ec
            || pos.x > self.board_bb.max_x - ec
            || pos.y < self.board_bb.min_y + ec
            || pos.y > self.board_bb.max_y - ec
        {
            return false;
        }
        if !self.is_simple_rect && !self.seg_clears_outline(pos, pos, ec) {
            return false;
        }

        let lc = grid.n_layers as u8;
        let cand_span = (1u8, lc);
        let cand_mask = u8::MAX >> (8 - lc.clamp(2, 8));

        // Enforce Keepout.block_vias on spanned layers
        for k in self.via_keepouts {
            if (k.layers.layer_mask(lc) & cand_mask) == 0 {
                continue;
            }
            let kbb = k.shape.bbox();
            if pos.x + r < kbb.min_x
                || pos.x - r > kbb.max_x
                || pos.y + r < kbb.min_y
                || pos.y - r > kbb.max_y
            {
                continue;
            }
            match k.shape {
                KeepoutShape::Circle { center, radius_nm } => {
                    let req = radius_nm + r + 1;
                    if dist_sq128(pos, center) < (req as i128) * (req as i128) {
                        return false;
                    }
                }
                KeepoutShape::Rect(rect) => {
                    let rr = OrientedRoundRect::new(rect.center(), rect.width(), rect.height(), 0, 0);
                    if point_to_oriented_roundrect_dist(pos, &rr) <= r {
                        return false;
                    }
                }
            }
        }

        // Spatially indexed static_drills (span-aware capsule drill-to-drill wall clearance!)
        let d_search = self.v_drill / 2 + self.max_static_drill_r + self.min_drill_diff + 100_000;
        let dbb = RectNm::new(
            pos.x - d_search,
            pos.y - d_search,
            pos.x + d_search,
            pos.y + d_search,
        );
        self.drill_hash.query_unsorted(
            dbb,
            &mut scratch.drill_cand,
            &mut scratch.drill_ep_buf,
            &mut scratch.drill_ep,
        );
        for &did in &scratch.drill_cand {
            let d = &self.static_drills[did as usize];
            if (cand_mask & d.layer_mask) == 0 && !spans_diel_overlap(cand_span, d.span) {
                continue;
            }
            let same = d.net_id != 0 && d.net_id == self.net_id && !d.is_npth;
            let req = self.drill_pair_req(
                cand_span,
                false,
                d.span,
                d.is_micro,
                same,
                self.v_drill / 2,
                d.dia_nm / 2,
            );
            if req > 0 && point_to_segment_dist_sq(pos, d.p0, d.p1) < (req as i128) * (req as i128) {
                return false;
            }
        }

        // Ensure via land + via drill wall clear all static foreign copper across ALL 0..n_layers
        let eff_via_w = self
            .v_od
            .max(self.v_drill + 2 * (self.min_pth_to_copper - self.clr).max(0));
        for li in 0..grid.n_layers {
            let layer = Layer::from_idx(li).unwrap();
            if !self.static_seg_is_clear(grid, layer, pos, pos, eff_via_w, scratch) {
                return false;
            }
        }
        true
    }

    /// Dynamic inter-net clearance check for through-vias across ALL `0..grid.n_layers`.
    fn dyn_via_is_clear(
        &self,
        grid: &RouteGrid,
        pos: Pt,
        dyn_grid: &DynSegGrid,
        dyn_vias: &[DynVia],
        skip_via: Option<(usize, usize)>,
    ) -> bool {
        let r = self.v_od / 2;
        let lc = grid.n_layers as u8;
        let cand_span = (1u8, lc);
        let cand_mask = u8::MAX >> (8 - lc.clamp(2, 8));
        for dv in dyn_vias {
            if skip_via.is_some() && dv.via_id == skip_via {
                continue;
            }
            let copper_ov = (cand_mask & dv.layer_mask) != 0;
            let same = dv.net_id != 0 && dv.net_id == self.net_id;
            let req_drill = self.drill_pair_req(
                cand_span,
                false,
                dv.span,
                dv.is_micro,
                same,
                self.v_drill / 2,
                dv.drill_r,
            );
            let req_cu = if same || !copper_ov {
                0
            } else {
                let c1 = r + dv.r + self.clr.max(dv.clearance_nm);
                let c2 = r + dv.drill_r + self.min_pth_to_copper;
                let c3 = self.v_drill / 2 + dv.r + self.min_pth_to_copper;
                c1.max(c2).max(c3)
            };
            let req = req_drill.max(req_cu);
            if req > 0 && dist_sq128(pos, dv.pos) < (req as i128) * (req as i128) {
                return false;
            }
        }
        let eff_via_w = self
            .v_od
            .max(self.v_drill + 2 * (self.min_pth_to_copper - self.clr).max(0));
        for li in 0..grid.n_layers {
            let layer = Layer::from_idx(li).unwrap();
            if !self.dyn_seg_is_clear(layer, pos, pos, eff_via_w, dyn_grid, dyn_vias) {
                return false;
            }
        }
        true
    }

    fn via_is_clear(
        &self,
        grid: &RouteGrid,
        pos: Pt,
        dyn_grid: &DynSegGrid,
        dyn_vias: &[DynVia],
        scratch: &mut Scratch,
    ) -> bool {
        self.dyn_via_is_clear(grid, pos, dyn_grid, dyn_vias, None)
            && self.static_via_is_clear(grid, pos, scratch)
    }

    /// True iff a through-via centered at `pos` would drill inside a same-net non-fine-pitch SMD pad
    /// (causing uncapped via-in-pad solder wicking / `LintViaInPad`).
    fn via_in_own_smd_pad(&self, pos: Pt, scratch: &mut Scratch) -> bool {
        if self.net_id == 0 {
            return false;
        }
        if self.own_fine_zone_width(Layer::Top, pos).is_some()
            || self.own_fine_zone_width(Layer::Bottom, pos).is_some()
        {
            return false;
        }
        let dr = self.v_drill / 2;
        let qbb = RectNm::new(pos.x - dr, pos.y - dr, pos.x + dr, pos.y + dr);
        self.static_hash.query_unsorted(
            qbb,
            &mut scratch.cand,
            &mut scratch.ep_buf,
            &mut scratch.ep,
        );
        let top_bit = 1u8 << Layer::Top.idx();
        let bot_bit = 1u8 << Layer::Bottom.idx();
        for &oi in &scratch.cand {
            let o = &self.static_obs[oi as usize];
            if o.net_id != self.net_id {
                continue;
            }
            if o.layer_mask != top_bit && o.layer_mask != bot_bit {
                continue;
            }
            if let StaticObsKind::Pad(ref orr) = o.kind {
                if orr.half_w.min(orr.half_h) >= 250_000 && point_to_oriented_roundrect_dist(pos, orr) < dr {
                    return true;
                }
            }
        }
        false
    }

    #[inline]
    fn via_is_clear_mode(
        &self,
        grid: &RouteGrid,
        pos: Pt,
        dyn_grid: &DynSegGrid,
        dyn_vias: &[DynVia],
        same_net_vias: &[Via],
        scratch: &mut Scratch,
        negotiate: bool,
    ) -> bool {
        let lc = grid.n_layers as u8;
        let cand_span = (1u8, lc);
        for sv in same_net_vias {
            let req = self.drill_pair_req(
                cand_span,
                false,
                sv.span_range(lc),
                sv.kind == ViaKind::Micro,
                true,
                self.v_drill / 2,
                sv.drill_nm / 2,
            );
            if req > 0 && dist_sq128(pos, sv.pos) < (req as i128) * (req as i128) {
                return false;
            }
        }
        if negotiate {
            self.static_via_is_clear(grid, pos, scratch)
        } else {
            self.via_is_clear(grid, pos, dyn_grid, dyn_vias, scratch)
        }
    }
}

/// Pad -> grid-cell escape polyline, first DRC-clear candidate in a fixed deterministic order:
/// `0` direct octilinear, `1` H/V+45 miter, `2` straight, and only when all legacy stubs fail
/// `3` fine-pitch neck (straight out along `out_dir` to 0.25 / 0.50 / 0.75 mm past the pad edge,
/// then an octilinear or mitred hop onto `gp` that never doubles back toward the pad).
/// Seed validation and path emission share this order, so the emitted stub is the validated one.
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn pad_escape_path(
    grid: &RouteGrid,
    ctx: &RouteCtx<'_>,
    layer: Layer,
    term: &PadTerminal,
    gp: Pt,
    w: i64,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
    negotiate: bool,
    allow_neck: bool,
) -> Option<(u8, Vec<Pt>)> {
    let a = term.pos;
    // Neck segments are always drawn at the neck width (pads may qualify by sibling pitch only).
    let nw = ctx.neck_w.min(w);
    let mut clear = |p: Pt, q: Pt, w: i64| {
        p == q || ctx.seg_is_clear_mode(grid, layer, p, q, w, dyn_grid, dyn_vias, scratch, negotiate)
    };
    let miters = |p: Pt, q: Pt| -> [Pt; 2] {
        let (dx, dy) = (q.x - p.x, q.y - p.y);
        let m = dx.abs().min(dy.abs());
        let (sx, sy) = (dx.signum(), dy.signum());
        [Pt::new(q.x - sx * m, q.y - sy * m), Pt::new(p.x + sx * m, p.y + sy * m)]
    };
    if is_octilinear(a, gp) {
        if clear(a, gp, w) {
            return Some((0, vec![a, gp]));
        }
    } else {
        for mid in miters(a, gp) {
            if clear(a, mid, w) && clear(mid, gp, w) {
                return Some((1, vec![a, mid, gp]));
            }
        }
    }
    if !is_octilinear(a, gp) && clear(a, gp, w) {
        return Some((2, vec![a, gp]));
    }
    if allow_neck && term.out_dir != Pt::new(0, 0) {
        let exts: &[i64] = if ctx.is_high_current && ctx.full_w >= 1_000_000 {
            &[250_000, 500_000, 750_000, 1_000_000, 1_250_000]
        } else {
            &[250_000, 500_000, 750_000]
        };
        for &ext in exts {
            let l = term.out_half + ext;
            let p1 = Pt::new(a.x + term.out_dir.x * l, a.y + term.out_dir.y * l);
            let fwd = (gp.x - p1.x) * term.out_dir.x + (gp.y - p1.y) * term.out_dir.y;
            if p1 == gp || fwd < 0 || !clear(a, p1, nw) {
                continue;
            }
            if is_octilinear(p1, gp) {
                if clear(p1, gp, nw) {
                    return Some((3, vec![a, p1, gp]));
                }
            } else {
                for mid in miters(p1, gp) {
                    if clear(p1, mid, nw) && clear(mid, gp, nw) {
                        return Some((3, vec![a, p1, mid, gp]));
                    }
                }
            }
        }
    }
    None
}

/// Emit the escape between `term` and the grid point `gp` (validated order of `pad_escape_path`).
/// Non-neck stubs keep the legacy `emit_octilinear_escape` geometry and width exactly.
#[allow(clippy::too_many_arguments)]
fn emit_pad_escape(
    grid: &RouteGrid,
    ctx: &RouteCtx<'_>,
    layer: Layer,
    term: &PadTerminal,
    gp: Pt,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
    negotiate: bool,
    to_pad: bool,
    out: &mut Vec<TrackSegment>,
) {
    let fw = ctx.full_w_on(layer);
    let stub_w = if term.fine_pitch { ctx.neck_w.min(fw) } else { fw };
    let allow_neck_escape = term.out_dir != Pt::new(0, 0) && (!ctx.is_high_current || term.fine_pitch);
    if allow_neck_escape {
        if let Some((3, mut pts)) =
            pad_escape_path(grid, ctx, layer, term, gp, stub_w, dyn_grid, dyn_vias, scratch, negotiate, true)
        {
            if to_pad {
                pts.reverse();
            }
            for win in pts.windows(2) {
                out.push(TrackSegment {
                    layer,
                    a: win[0],
                    b: win[1],
                    width_nm: ctx.neck_w.min(stub_w),
                    net: ctx.net.to_string(),
                    origin: CopperOrigin::Auto,
                    locked: false,
                });
            }
            return;
        }
    }
    // Legacy stub, drawn in the caller's direction (pad -> grid, or grid -> pad for targets) so
    // miter choice and collinear merging match the pre-neck router exactly.
    let (a, b) = if to_pad { (gp, term.pos) } else { (term.pos, gp) };
    let w = if term.fine_pitch {
        stub_w
    } else {
        ctx.seg_width_pts(layer, a, b)
    };
    emit_octilinear_escape(grid, ctx, layer, a, b, w, dyn_grid, dyn_vias, scratch, negotiate, out);
}

fn live_pad_entry_cells(
    grid: &RouteGrid,
    ctx: &RouteCtx<'_>,
    term: &PadTerminal,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
    negotiate: bool,
    necks: bool,
) -> Vec<(usize, usize, usize, i64)> {
    let mut seeds: Vec<(u8, i128, usize, usize, usize, i64)> = Vec::new();
    let mut neck_seeds: Vec<(u8, i128, usize, usize, usize, i64)> = Vec::new();
    let necks = necks && (!ctx.is_high_current || term.fine_pitch);
    let search_r = (term.pad_w.max(term.pad_h) / 2 + grid.step * 2).min(1_200_000);
    let cells_r = (((search_r + grid.step - 1) / grid.step).clamp(1, 8)) as isize;
    let (bcx, bcy) = grid.pt_to_cell(term.pos);
    // Candidate cells: the pad's 2-step neighbourhood, plus (fine-pitch fanout) the 3x3 cells around
    // each neck end 0.25 / 0.50 / 0.75 mm past the pad edge (beyond pinching neighbours).
    let mut cells: Vec<(isize, isize, bool)> = Vec::new();
    for dy in -cells_r..=cells_r {
        for dx in -cells_r..=cells_r {
            cells.push((bcx + dx, bcy + dy, false));
        }
    }
    if necks && term.out_dir != Pt::new(0, 0) {
        let exts: &[i64] = if ctx.is_high_current && ctx.full_w >= 1_000_000 {
            &[250_000, 500_000, 750_000, 1_000_000, 1_250_000]
        } else {
            &[250_000, 500_000, 750_000]
        };
        for &ext in exts {
            let l = term.out_half + ext;
            let p1 = Pt::new(term.pos.x + term.out_dir.x * l, term.pos.y + term.out_dir.y * l);
            let (ncx, ncy) = grid.pt_to_cell(p1);
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let c = (ncx + dx, ncy + dy);
                    if !cells.iter().any(|&(x, y, _)| (x, y) == c) {
                        cells.push((c.0, c.1, true));
                    }
                }
            }
        }
    }

    for li in 0..grid.n_layers {
        if (term.layer_mask & (1u8 << li)) == 0 {
            continue;
        }
        let layer = Layer::from_idx(li).unwrap();
        let fw = ctx.full_w_on(layer);
        let stub_w = if term.fine_pitch { ctx.neck_w.min(fw) } else { fw };
        for &(cx, cy, is_neck_cell) in &cells {
            if cy < 1 || cy >= grid.rows as isize - 1 || cx < 1 || cx >= grid.cols as isize - 1 {
                continue;
            }
            let gp = grid.cell_pt(cx as usize, cy as usize);
            if !is_neck_cell && point_to_oriented_roundrect_dist(gp, &term.rect) > grid.step * 2 {
                continue;
            }
            if let Some((rank, _)) = pad_escape_path(
                grid, ctx, layer, term, gp, stub_w, dyn_grid, dyn_vias, scratch, negotiate, necks,
            ) {
                let sd = (rank, dist_sq128(gp, term.pos), li, cx as usize, cy as usize, stub_w);
                if is_neck_cell { neck_seeds.push(sd) } else { seeds.push(sd) }
            }
        }
    }
    let key = |a: &(u8, i128, usize, usize, usize, i64), b: &(u8, i128, usize, usize, usize, i64)| {
        (a.0, a.1, a.2, a.4, a.3).cmp(&(b.0, b.1, b.2, b.4, b.3))
    };
    // The 20 best window seeds (unchanged legacy set & order), then up to 12 fanout-cell seeds past
    // pinching neighbours, which must not displace or be crowded out by near-but-dead-end pockets.
    tracera_core::compact_sort_by(&mut seeds, key);
    tracera_core::compact_sort_by(&mut neck_seeds, key);
    seeds.truncate(20);
    neck_seeds.truncate(12);
    seeds.extend(neck_seeds);
    seeds
        .into_iter()
        .map(|(_, _, li, cx, cy, w)| (li, cx, cy, w))
        .collect()
}

/// Plane via-drop fanout from an SMD pad on `escape_layer` to a through-via reaching any poured plane layer.
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn try_dogbone_plane_via(
    grid: &RouteGrid,
    ctx: &RouteCtx<'_>,
    escape_layer: Layer,
    term: &PadTerminal,
    plane_bounds: Option<RectNm>,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    same_net_vias: &[Via],
    scratch: &mut Scratch,
    negotiate: bool,
    allow_pofv: bool,
) -> Option<(Vec<TrackSegment>, Option<Via>)> {
    let via_in_bounds = |p: Pt| -> bool {
        let Some(b) = plane_bounds else {
            return true;
        };
        let inset = ctx.v_od / 2 + POUR_GUARD_BAND_NM;
        p.x >= b.min_x + inset
            && p.x <= b.max_x - inset
            && p.y >= b.min_y + inset
            && p.y <= b.max_y - inset
    };
    let dogbone_w = ctx.neck_w.min(ctx.full_w);
    // Exact off-grid 45-deg BGA quadrant dogbone pockets (0.8mm/1.0mm/0.65mm pitches)
    // followed by short cardinal escapes for dense QFN/SOIC pads when the routing grid
    // cannot align with the narrow inter-ball pocket.
    const DIAG_OFFSETS: [i64; 5] = [400_000, 500_000, 325_000, 350_000, 450_000];
    const DIAG_DIRS: [(i64, i64); 4] = [(1, 1), (-1, 1), (1, -1), (-1, -1)];
    const CARD_OFFSETS: [i64; 2] = [500_000, 600_000];
    const CARD_DIRS: [(i64, i64); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];

    let mut try_candidate = |vp: Pt| -> Option<(Vec<TrackSegment>, Option<Via>)> {
        let via_pad_ok = !term.thermal_relief
            || point_to_oriented_roundrect_dist(vp, &term.rect) >= ctx.v_od / 2 + 120_000;
        if !via_pad_ok || !via_in_bounds(vp) {
            return None;
        }
        if !ctx.via_is_clear_mode(
            grid,
            vp,
            dyn_grid,
            dyn_vias,
            same_net_vias,
            scratch,
            negotiate,
        ) {
            return None;
        }
        if !ctx.seg_is_clear_mode(
            grid,
            escape_layer,
            term.pos,
            vp,
            dogbone_w,
            dyn_grid,
            dyn_vias,
            scratch,
            negotiate,
        ) {
            return None;
        }
        Some((
            vec![TrackSegment {
                layer: escape_layer,
                a: term.pos,
                b: vp,
                width_nm: dogbone_w,
                net: ctx.net.to_string(),
                origin: CopperOrigin::Auto,
                locked: false,
            }],
            Some(Via::through(
                vp,
                ctx.v_drill,
                ctx.v_od,
                ctx.net.to_string(),
                CopperOrigin::Auto,
            )),
        ))
    };

    for &d in &DIAG_OFFSETS {
        for &(sx, sy) in &DIAG_DIRS {
            let vp = Pt::new(term.pos.x + sx * d, term.pos.y + sy * d);
            if let Some(res) = try_candidate(vp) {
                return Some(res);
            }
        }
    }
    for &d in &CARD_OFFSETS {
        for &(sx, sy) in &CARD_DIRS {
            let vp = Pt::new(term.pos.x + sx * d, term.pos.y + sy * d);
            if let Some(res) = try_candidate(vp) {
                return Some(res);
            }
        }
    }
    // 6L/8L HDI BGA fallback (only after sibling-ball bridging passes fail): IPC-4761 Type VII
    // POFV via-in-pad (filled & capped) when all surrounding dogbone pockets are occupied.
    if allow_pofv
        && is_bga_ball_term(term)
        && grid.n_layers >= 6
        && term.pad_w >= 300_000
        && via_in_bounds(term.pos)
        && ctx.via_is_clear_mode(
            grid,
            term.pos,
            dyn_grid,
            dyn_vias,
            same_net_vias,
            scratch,
            negotiate,
        )
    {
        let mut via =
            Via::through(term.pos, ctx.v_drill, ctx.v_od, ctx.net.to_string(), CopperOrigin::Auto);
        via.filled_capped = true;
        via.tented_top = true;
        via.tented_bottom = true;
        return Some((Vec::new(), Some(via)));
    }
    None
}

/// Fine-pitch necks (`PadTerminal::out_dir`) are a fallback: Phase 1 tries the legacy pad escapes
/// first and retries with necks only when that fails, so boards that route cleanly keep identical
/// copper; the PathFinder / finalization phases (`grid.occ` allocated) offer necks from the start.
#[allow(clippy::too_many_arguments)]
fn route_plane_via_drop(
    grid: &mut RouteGrid,
    ctx: &RouteCtx<'_>,
    escape_layer: Layer,
    term: &PadTerminal,
    plane_bounds: Option<RectNm>,
    existing_plane_pts: &[Pt],
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    same_net_vias: &[Via],
    scratch: &mut Scratch,
    global_pops: &mut usize,
    negotiate: bool,
    p_fac: u32,
    allow_pofv: bool,
) -> Option<(Vec<TrackSegment>, Option<Via>)> {
    for necks in [!grid.occ.is_empty(), true] {
        let r = route_plane_via_drop_pass(
            grid, ctx, escape_layer, term, plane_bounds, existing_plane_pts, dyn_grid, dyn_vias,
            same_net_vias, scratch, global_pops, negotiate, p_fac, allow_pofv, necks,
        );
        if r.is_some() || necks || term.out_dir == Pt::new(0, 0) {
            return r;
        }
    }
    None
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn route_plane_via_drop_pass(
    grid: &mut RouteGrid,
    ctx: &RouteCtx<'_>,
    escape_layer: Layer,
    term: &PadTerminal,
    plane_bounds: Option<RectNm>,
    existing_plane_pts: &[Pt],
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    same_net_vias: &[Via],
    scratch: &mut Scratch,
    global_pops: &mut usize,
    negotiate: bool,
    p_fac: u32,
    allow_pofv: bool,
    necks: bool,
) -> Option<(Vec<TrackSegment>, Option<Via>)> {
    let li_esc = escape_layer.idx();
    let term_fine_entry = ctx
        .fine_pads
        .iter()
        .copied()
        .find(|&(_, fp, _, _)| fp == term.pos);
    let term_fine = term_fine_entry.into_iter().collect::<Vec<_>>();
    let drop_ctx = if ctx.is_high_current && !term.fine_pitch {
        RouteCtx {
            neck_w: ctx.full_w,
            fine_pads: &[],
            ..*ctx
        }
    } else if ctx.is_high_current && term.fine_pitch {
        let term_nw = term_fine_entry.map_or(ctx.neck_w, |(_, _, _, nw)| nw);
        RouteCtx {
            neck_w: term_nw,
            fine_pads: &term_fine,
            ..*ctx
        }
    } else {
        *ctx
    };
    let ctx = &drop_ctx;
    let fw = ctx.full_w_on(escape_layer);
    let stub_w = if term.fine_pitch { ctx.neck_w.min(fw) } else { fw };
    let via_in_bounds = |p: Pt| -> bool {
        let Some(b) = plane_bounds else {
            return true;
        };
        let inset = ctx.v_od / 2 + POUR_GUARD_BAND_NM;
        p.x >= b.min_x + inset
            && p.x <= b.max_x - inset
            && p.y >= b.min_y + inset
            && p.y <= b.max_y - inset
    };

    // 1. Try short octilinear tie to an existing nearby plane via/pad within 2.5 mm
    let mut near_pts: Vec<Pt> = existing_plane_pts
        .iter()
        .copied()
        .filter(|&p| dist_sq128(p, term.pos) <= (2_500_000_i128).pow(2))
        .collect();
    tracera_core::compact_sort_by(&mut near_pts, |&a, &b| {
        dist_sq128(a, term.pos).cmp(&dist_sq128(b, term.pos))
    });
    for np in near_pts {
        if is_octilinear(term.pos, np) {
            if ctx.seg_is_clear_mode(
                grid, escape_layer, term.pos, np, stub_w, dyn_grid, dyn_vias, scratch, negotiate,
            ) {
                return Some((
                    vec![TrackSegment {
                        layer: escape_layer,
                        a: term.pos,
                        b: np,
                        width_nm: stub_w,
                        net: ctx.net.to_string(),
                        origin: CopperOrigin::Auto,
                        locked: false,
                    }],
                    None,
                ));
            }
        } else {
            let mut segs = Vec::new();
            let dx = np.x - term.pos.x;
            let dy = np.y - term.pos.y;
            let m = dx.abs().min(dy.abs());
            let sx = dx.signum();
            let sy = dy.signum();
            let mid2 = Pt::new(np.x - sx * m, np.y - sy * m);
            let mid1 = Pt::new(term.pos.x + sx * m, term.pos.y + sy * m);
            for mid in [mid2, mid1] {
                if ctx.seg_is_clear_mode(
                    grid, escape_layer, term.pos, mid, stub_w, dyn_grid, dyn_vias, scratch, negotiate,
                ) && ctx.seg_is_clear_mode(
                    grid, escape_layer, mid, np, stub_w, dyn_grid, dyn_vias, scratch, negotiate,
                ) {
                    segs.push(TrackSegment {
                        layer: escape_layer,
                        a: term.pos,
                        b: mid,
                        width_nm: stub_w,
                        net: ctx.net.to_string(),
                        origin: CopperOrigin::Auto,
                        locked: false,
                    });
                    segs.push(TrackSegment {
                        layer: escape_layer,
                        a: mid,
                        b: np,
                        width_nm: stub_w,
                        net: ctx.net.to_string(),
                        origin: CopperOrigin::Auto,
                        locked: false,
                    });
                    return Some((segs, None));
                }
            }
            if ctx.seg_is_clear_mode(
                grid, escape_layer, term.pos, np, stub_w, dyn_grid, dyn_vias, scratch, negotiate,
            ) {
                return Some((
                    vec![TrackSegment {
                        layer: escape_layer,
                        a: term.pos,
                        b: np,
                        width_nm: stub_w,
                        net: ctx.net.to_string(),
                        origin: CopperOrigin::Auto,
                        locked: false,
                    }],
                    None,
                ));
            }
        }
    }

    // 2. For solid non-thermal pads (e.g. QFN ePad with !thermal_relief), allow via directly inside pad if clear!
    if !term.thermal_relief
        && via_in_bounds(term.pos)
        && ctx.via_is_clear_mode(
            grid,
            term.pos,
            dyn_grid,
            dyn_vias,
            same_net_vias,
            scratch,
            negotiate,
        )
    {
        return Some((
            Vec::new(),
            Some(Via::through(
                term.pos,
                ctx.v_drill,
                ctx.v_od,
                ctx.net.to_string(),
                CopperOrigin::Auto,
            )),
        ));
    }

    let seeds = live_pad_entry_cells(grid, ctx, term, dyn_grid, dyn_vias, scratch, negotiate, necks);
    if seeds.is_empty() {
        return try_dogbone_plane_via(
            grid,
            ctx,
            escape_layer,
            term,
            plane_bounds,
            dyn_grid,
            dyn_vias,
            same_net_vias,
            scratch,
            negotiate,
            allow_pofv,
        );
    }

    let search_ep = grid.next_epoch();
    let mut heap: BinaryHeap<Reverse<(u32, usize, usize)>> = BinaryHeap::new();
    for &(li, cx, cy, _) in &seeds {
        if li != li_esc {
            continue;
        }
        let ci = grid.idx(cx, cy);
        let d = (isqrt128(dist_sq128(term.pos, grid.cell_pt(cx, cy))) / 10_000) as u32;
        if grid.epoch[li_esc][ci] != search_ep || d < grid.g_cost[li_esc][ci] {
            grid.epoch[li_esc][ci] = search_ep;
            grid.g_cost[li_esc][ci] = d;
            grid.parent[li_esc][ci] = u32::MAX;
            heap.push(Reverse((d, cy, cx)));
        }
    }

    const DIRS: [(isize, isize, u32); 8] = [
        (1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10),
        (1, 1, 14), (-1, 1, 14), (1, -1, 14), (-1, -1, 14),
    ];

    let mut local_pops = 0usize;
    let mut found_cell: Option<(usize, usize)> = None;

    while let Some(Reverse((g, cy, cx))) = heap.pop() {
        let ci = grid.idx(cx, cy);
        if g > grid.g_cost[li_esc][ci] {
            continue;
        }
        local_pops += 1;
        *global_pops += 1;
        if local_pops > 2_500 {
            break;
        }
        let p = grid.cell_pt(cx, cy);
        // Never drop an auto via directly inside a thermal-relieved SMD pad (prevents solder wicking!);
        // solid ePads (!term.thermal_relief) are permitted thermal vias inside the pad.
        let via_pad_ok = !term.thermal_relief
            || point_to_oriented_roundrect_dist(p, &term.rect) >= ctx.v_od / 2 + 120_000;
        if via_pad_ok
            && via_in_bounds(p)
            && ctx.via_is_clear_mode(
                grid,
                p,
                dyn_grid,
                dyn_vias,
                same_net_vias,
                scratch,
                negotiate,
            )
            && (!negotiate || (0..grid.n_layers).all(|l| grid.occ[l][ci] == 0) || local_pops > 400)
        {
            found_cell = Some((cx, cy));
            break;
        }
        for &(dx, dy, sc) in &DIRS {
            let nx = cx as isize + dx;
            let ny = cy as isize + dy;
            if nx < 1 || ny < 1 || nx >= grid.cols as isize - 1 || ny >= grid.rows as isize - 1 {
                continue;
            }
            let (ux, uy) = (nx as usize, ny as usize);
            let nci = grid.idx(ux, uy);
            let step_c = if negotiate {
                let occ_other = grid.occ[li_esc][nci] as u32;
                let bh = sc + grid.history[li_esc][nci];
                (((bh as u64) * (16 + (p_fac as u64) * (occ_other as u64))) >> 4).min(100_000)
                    as u32
            } else {
                sc + grid.history[li_esc][nci]
            };
            let ng = g.saturating_add(step_c);
            if grid.epoch[li_esc][nci] == search_ep && ng >= grid.g_cost[li_esc][nci] {
                continue;
            }
            let np = grid.cell_pt(ux, uy);
            let w = ctx.seg_width_cells(grid, escape_layer, ci, nci);
            if !ctx.seg_is_clear_mode(
                grid, escape_layer, p, np, w, dyn_grid, dyn_vias, scratch, negotiate,
            ) {
                continue;
            }
            grid.epoch[li_esc][nci] = search_ep;
            grid.g_cost[li_esc][nci] = ng;
            grid.parent[li_esc][nci] = ci as u32;
            heap.push(Reverse((ng, uy, ux)));
        }
    }

    let Some((vx, vy)) = found_cell else {
        return try_dogbone_plane_via(
            grid,
            ctx,
            escape_layer,
            term,
            plane_bounds,
            dyn_grid,
            dyn_vias,
            same_net_vias,
            scratch,
            negotiate,
            allow_pofv,
        );
    };
    let mut grid_pts = Vec::new();
    let mut cur = grid.idx(vx, vy) as u32;
    while cur != u32::MAX {
        let c = cur as usize;
        grid_pts.push(grid.cell_pt(c % grid.cols, c / grid.cols));
        cur = grid.parent[li_esc][c];
    }
    grid_pts.reverse();

    let mut segs = Vec::new();
    if let Some(&first_gp) = grid_pts.first() {
        emit_pad_escape(
            grid, ctx, escape_layer, term, first_gp, dyn_grid, dyn_vias, scratch, negotiate, false, &mut segs,
        );
    }
    for win in grid_pts.windows(2) {
        if win[0] != win[1] {
            segs.push(TrackSegment {
                layer: escape_layer,
                a: win[0],
                b: win[1],
                width_nm: ctx.seg_width_pts(escape_layer, win[0], win[1]),
                net: ctx.net.to_string(),
                origin: CopperOrigin::Auto,
                locked: false,
            });
        }
    }
    let via = Via::through(
        grid.cell_pt(vx, vy),
        ctx.v_drill,
        ctx.v_od,
        ctx.net.to_string(),
        CopperOrigin::Auto,
    );
    Some((segs, Some(via)))
}

fn is_acute_copper_tap(segs: &[TrackSegment], layer: Layer, pt: Pt, out_dir: (isize, isize)) -> bool {
    let (vx, vy) = (out_dir.0 as i64, out_dir.1 as i64);
    for s in segs {
        if s.layer != layer || s.a == s.b {
            continue;
        }
        let tol = (s.width_nm / 2).max(5_000) as i128;
        if point_to_segment_dist_sq(pt, s.a, s.b) > tol * tol {
            continue;
        }
        let dx = (s.b.x - s.a.x).signum();
        let dy = (s.b.y - s.a.y).signum();
        if dist_sq128(pt, s.a) > 25_000_000 {
            let dp = dot128(vx, vy, -dx, -dy);
            if dp > 0 && cross128(vx, vy, -dx, -dy) != 0 {
                return true;
            }
        }
        if dist_sq128(pt, s.b) > 25_000_000 {
            let dp = dot128(vx, vy, dx, dy);
            if dp > 0 && cross128(vx, vy, dx, dy) != 0 {
                return true;
            }
        }
    }
    false
}

/// Neck fallback policy as in `route_plane_via_drop` (neck seeds start at g = 0, so offering them
/// up front would out-bid working legacy seeds on boards that already route).
#[allow(clippy::too_many_arguments)]
fn route_reversed_multi_terminal(
    grid: &mut RouteGrid,
    ctx: &RouteCtx<'_>,
    source_pads: &[PadTerminal],
    source_copper: &[(usize, usize, usize)],
    source_segs: &[TrackSegment],
    target: &PadTerminal,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    same_net_vias: &[Via],
    scratch: &mut Scratch,
    global_pops: &mut usize,
    pair_pop_cap: usize,
    global_pop_limit: usize,
    negotiate: bool,
    p_fac: u32,
) -> Result<(Vec<TrackSegment>, Vec<Via>, Vec<(usize, usize, usize)>), String> {
    let z = Pt::new(0, 0);
    let fanout = target.out_dir != z || source_pads.iter().any(|t| t.out_dir != z);
    let first = !grid.occ.is_empty();
    let pops0 = *global_pops;
    let r = route_reversed_multi_terminal_pass(
        grid, ctx, source_pads, source_copper, source_segs, target, dyn_grid, dyn_vias,
        same_net_vias, scratch, global_pops, pair_pop_cap, global_pop_limit, negotiate, p_fac, first,
    );
    // The neck retry shares the pair's pop cap (it must not eat budget of later nets).
    let left = pair_pop_cap.saturating_sub(*global_pops - pops0);
    if r.is_ok() || first || !fanout || left < 4_000 {
        return r;
    }
    route_reversed_multi_terminal_pass(
        grid, ctx, source_pads, source_copper, source_segs, target, dyn_grid, dyn_vias,
        same_net_vias, scratch, global_pops, left, global_pop_limit, negotiate, p_fac, true,
    )
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn route_reversed_multi_terminal_pass(
    grid: &mut RouteGrid,
    ctx: &RouteCtx<'_>,
    source_pads: &[PadTerminal],
    source_copper: &[(usize, usize, usize)],
    source_segs: &[TrackSegment],
    target: &PadTerminal,
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    same_net_vias: &[Via],
    scratch: &mut Scratch,
    global_pops: &mut usize,
    pair_pop_cap: usize,
    global_pop_limit: usize,
    negotiate: bool,
    p_fac: u32,
    necks: bool,
) -> Result<(Vec<TrackSegment>, Vec<Via>, Vec<(usize, usize, usize)>), String> {
    let target_seeds =
        live_pad_entry_cells(grid, ctx, target, dyn_grid, dyn_vias, scratch, negotiate, necks);
    if target_seeds.is_empty() {
        return Err(format!(
            "trapped pad on '{}' @ ({:.1},{:.1})",
            ctx.net,
            target.pos.x as f64 / 1e6,
            target.pos.y as f64 / 1e6
        ));
    }

    let mut src_seeds: Vec<(usize, usize, usize, Option<usize>)> = Vec::new();
    for &(li, cx, cy) in source_copper {
        src_seeds.push((li, cx, cy, None));
    }
    for (si, sp) in source_pads.iter().enumerate() {
        for (li, cx, cy, _) in
            live_pad_entry_cells(grid, ctx, sp, dyn_grid, dyn_vias, scratch, negotiate, necks)
        {
            src_seeds.push((li, cx, cy, Some(si)));
        }
    }
    if src_seeds.is_empty() {
        return Err(format!(
            "trapped source on '{}' @ ({:.1},{:.1})",
            ctx.net,
            source_pads[0].pos.x as f64 / 1e6,
            source_pads[0].pos.y as f64 / 1e6
        ));
    }

    let (tcx, tcy) = grid.pt_to_cell(target.pos);

    let mut src_bb = RectNm::new(target.pos.x, target.pos.y, target.pos.x, target.pos.y);
    for sp in source_pads {
        src_bb = src_bb.union(&RectNm::new(sp.pos.x, sp.pos.y, sp.pos.x, sp.pos.y));
    }
    let half_cap = (pair_pop_cap / 2).max(4_000);
    // Start from the smaller seed side (typically a single trapped fine-pitch pad escaping to a
    // larger routed net tree), with full-board fallback in both directions!
    let passes: [(RectNm, bool, usize); 3] = if src_seeds.len() > target_seeds.len() {
        [
            (src_bb.expand(5_000_000), true, half_cap),
            (ctx.board_bb, true, pair_pop_cap),
            (ctx.board_bb, false, pair_pop_cap),
        ]
    } else {
        [
            (src_bb.expand(5_000_000), false, half_cap),
            (ctx.board_bb, true, pair_pop_cap),
            (ctx.board_bb, false, pair_pop_cap),
        ]
    };

    const DIRS: [(isize, isize, u32); 8] = [
        (1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10),
        (1, 1, 14), (-1, 1, 14), (1, -1, 14), (-1, -1, 14),
    ];

    let mut best_frontier_pt = source_pads[0].pos;
    let mut best_frontier_h = u32::MAX;
    let mut hit_pop_cap = false;
    // Focus PathFinder negotiation (1.5x) so high congestion history does not degrade A* into Dijkstra
    let (h_num, h_den): (u32, u32) = if negotiate { (3, 2) } else { (5, 4) };
    let mut prev_exhaustive: Option<(usize, usize, usize, usize, bool)> = None;

    for (corridor, reverse, pass_cap) in passes {
        if *global_pops >= global_pop_limit {
            hit_pop_cap = true;
            break;
        }
        let min_cx = ((corridor.min_x - grid.ox).div_euclid(grid.step)).max(1) as usize;
        let max_cx = ((corridor.max_x - grid.ox).div_euclid(grid.step))
            .min(grid.cols as i64 - 2)
            .max(1) as usize;
        let min_cy = ((corridor.min_y - grid.oy).div_euclid(grid.step)).max(1) as usize;
        let max_cy = ((corridor.max_y - grid.oy).div_euclid(grid.step))
            .min(grid.rows as i64 - 2)
            .max(1) as usize;
        if prev_exhaustive == Some((min_cx, max_cx, min_cy, max_cy, reverse)) {
            continue;
        }

        let tep = grid.next_target_epoch();
        let search_ep = grid.next_epoch();
        // Heap key: (f, Reverse(g), layer, cy, cx) — 100% deterministic!
        let mut heap: BinaryHeap<Reverse<(u32, Reverse<u32>, usize, usize, usize)>> =
            BinaryHeap::new();

        let (gx0, gx1, gy0, gy1): (isize, isize, isize, isize);
        if reverse {
            let mut sx0 = isize::MAX;
            let mut sx1 = isize::MIN;
            let mut sy0 = isize::MAX;
            let mut sy1 = isize::MIN;
            for &(li, cx, cy, _) in &src_seeds {
                if cx < min_cx || cx > max_cx || cy < min_cy || cy > max_cy {
                    continue;
                }
                let ci = grid.idx(cx, cy);
                grid.target_epoch[li][ci] = tep;
                sx0 = sx0.min(cx as isize);
                sx1 = sx1.max(cx as isize);
                sy0 = sy0.min(cy as isize);
                sy1 = sy1.max(cy as isize);
            }
            if sx0 > sx1 {
                continue;
            }
            gx0 = sx0;
            gx1 = sx1;
            gy0 = sy0;
            gy1 = sy1;
            for &(li, cx, cy, _) in &target_seeds {
                if cx < min_cx || cx > max_cx || cy < min_cy || cy > max_cy {
                    continue;
                }
                let ci = grid.idx(cx, cy);
                if grid.epoch[li][ci] != search_ep {
                    grid.epoch[li][ci] = search_ep;
                    grid.g_cost[li][ci] = 0;
                    grid.parent[li][ci] = u32::MAX;
                    let qx = (cx as isize).clamp(gx0, gx1);
                    let qy = (cy as isize).clamp(gy0, gy1);
                    let h = octile_h(cx, cy, qx, qy);
                    heap.push(Reverse((h * h_num / h_den, Reverse(0), li, cy, cx)));
                }
            }
        } else {
            for &(li, cx, cy, _) in &target_seeds {
                let ci = grid.idx(cx, cy);
                grid.target_epoch[li][ci] = tep;
            }
            gx0 = tcx;
            gx1 = tcx;
            gy0 = tcy;
            gy1 = tcy;
            for &(li, cx, cy, _) in &src_seeds {
                if cx < min_cx || cx > max_cx || cy < min_cy || cy > max_cy {
                    continue;
                }
                let ci = grid.idx(cx, cy);
                if grid.epoch[li][ci] != search_ep {
                    grid.epoch[li][ci] = search_ep;
                    grid.g_cost[li][ci] = 0;
                    grid.parent[li][ci] = u32::MAX;
                    let h = octile_h(cx, cy, gx0, gy0);
                    heap.push(Reverse((h * h_num / h_den, Reverse(0), li, cy, cx)));
                }
            }
        }

        let mut pops = 0usize;
        let mut hit: Option<(usize, usize, usize)> = None;

        while let Some(Reverse((_, Reverse(g), li, cy, cx))) = heap.pop() {
            let ci = grid.idx(cx, cy);
            if g > grid.g_cost[li][ci] {
                continue;
            }
            pops += 1;
            *global_pops += 1;
            if pops > pass_cap || *global_pops > global_pop_limit {
                hit_pop_cap = true;
                break;
            }
            let cur_pt = grid.cell_pt(cx, cy);
            let cur_layer = Layer::from_idx(li).unwrap();
            let par = grid.parent[li][ci];
            let prev_dir: Option<(isize, isize)> = if par != u32::MAX && (par >> 28) as usize == li
            {
                let pci = (par & 0x0FFF_FFFF) as usize;
                let px = (pci % grid.cols) as isize;
                let py = (pci / grid.cols) as isize;
                Some((cx as isize - px, cy as isize - py))
            } else {
                None
            };
            if grid.target_epoch[li][ci] == tep {
                let acute_hit = reverse
                    && !source_segs.is_empty()
                    && prev_dir.is_some_and(|pd| {
                        let on_pad = source_pads.iter().any(|sp| {
                            (sp.layer_mask & (1u8 << li)) != 0
                                && point_to_oriented_roundrect_dist(cur_pt, &sp.rect) == 0
                        });
                        !on_pad && is_acute_copper_tap(source_segs, cur_layer, cur_pt, (-pd.0, -pd.1))
                    });
                if !acute_hit {
                    hit = Some((li, cx, cy));
                    break;
                }
            }
            let cur_h = octile_h(
                cx,
                cy,
                (cx as isize).clamp(gx0, gx1),
                (cy as isize).clamp(gy0, gy1),
            );
            if cur_h < best_frontier_h {
                best_frontier_h = cur_h;
                best_frontier_pt = cur_pt;
            }
            // During PathFinder negotiation, relax poured outer-layer penalty so A* can jump under
            // top-layer walls cleanly without exhausting pops on 2L/4L boards (inner planes stay 8x).
            let layer_mult = if negotiate && cur_layer.is_outer() {
                ctx.layer_mult[li].min(2)
            } else {
                ctx.layer_mult[li]
            };

            let check_src_acute = !reverse && par == u32::MAX && !source_segs.is_empty() && {
                let on_pad = source_pads.iter().any(|sp| {
                    (sp.layer_mask & (1u8 << li)) != 0
                        && point_to_oriented_roundrect_dist(cur_pt, &sp.rect) == 0
                });
                !on_pad
            };
            for &(dx, dy, base_step) in &DIRS {
                if check_src_acute && is_acute_copper_tap(source_segs, cur_layer, cur_pt, (dx, dy)) {
                    continue;
                }
                let nx = cx as isize + dx;
                let ny = cy as isize + dy;
                if nx < min_cx as isize
                    || nx > max_cx as isize
                    || ny < min_cy as isize
                    || ny > max_cy as isize
                {
                    continue;
                }
                let (ux, uy) = (nx as usize, ny as usize);
                let nci = grid.idx(ux, uy);
                let bend_pen = match prev_dir {
                    Some((pdx, pdy)) if pdx == dx && pdy == dy => 0,
                    Some((pdx, pdy)) if pdx * dx + pdy * dy < 0 => 14, // discourage acute >90 deg turn
                    Some(_) => 2,                                      // gentle 45/90 bend preference (Pass B chamfers 90->45)
                    None => 0,
                };
                let b_cost = base_step * layer_mult + bend_pen;
                let h_cost = grid.history[li][nci];
                let step_cost = if negotiate {
                    let occ_other = grid.occ[li][nci] as u32;
                    (((b_cost + h_cost) as u64 * (16 + (p_fac as u64) * (occ_other as u64))) >> 4)
                        .min(100_000) as u32
                } else {
                    b_cost + h_cost
                };
                let ng = g.saturating_add(step_cost);
                if grid.epoch[li][nci] == search_ep && ng >= grid.g_cost[li][nci] {
                    continue;
                }
                let next_pt = grid.cell_pt(ux, uy);
                let w = ctx.seg_width_cells(grid, cur_layer, ci, nci);
                if !ctx.seg_is_clear_mode(
                    grid, cur_layer, cur_pt, next_pt, w, dyn_grid, dyn_vias, scratch, negotiate,
                ) {
                    continue;
                }
                grid.epoch[li][nci] = search_ep;
                grid.g_cost[li][nci] = ng;
                grid.parent[li][nci] = ((li as u32) << 28) | (ci as u32);
                let h = octile_h(
                    ux,
                    uy,
                    (ux as isize).clamp(gx0, gx1),
                    (uy as isize).clamp(gy0, gy1),
                );
                heap.push(Reverse((ng.saturating_add(h * h_num / h_den), Reverse(ng), li, uy, ux)));
            }

            // Through-via transitions to all other active layers `oli != li`, caching `via_is_clear` once per pop!
            let mut via_ok: Option<bool> = None;
            let mut via_vip_pen: Option<u32> = None;
            let via_occ: u32 = if negotiate {
                (0..grid.n_layers).map(|l| grid.occ[l][ci] as u32).sum()
            } else {
                0
            };
            for oli in 0..grid.n_layers {
                if oli == li {
                    continue;
                }
                let ok = *via_ok.get_or_insert_with(|| {
                    if !ctx.via_is_clear_mode(
                        grid,
                        cur_pt,
                        dyn_grid,
                        dyn_vias,
                        same_net_vias,
                        scratch,
                        negotiate,
                    ) {
                        return false;
                    }
                    // Also prevent two vias within the same A* path from violating min_drill_same
                    let req_same_via2 = ((ctx.v_drill + ctx.min_drill_same) as i128).pow(2);
                    let mut walk_li = li;
                    let mut walk_ci = ci;
                    for _ in 0..12 {
                        let p = grid.parent[walk_li][walk_ci];
                        if p == u32::MAX {
                            break;
                        }
                        let pli = (p >> 28) as usize;
                        let pci = (p & 0x0FFF_FFFF) as usize;
                        if pli != walk_li {
                            let vpt = grid.cell_pt(pci % grid.cols, pci / grid.cols);
                            if dist_sq128(cur_pt, vpt) < req_same_via2 {
                                return false;
                            }
                        }
                        walk_li = pli;
                        walk_ci = pci;
                    }
                    true
                });
                if !ok {
                    break;
                }
                let vip_pen = *via_vip_pen.get_or_insert_with(|| {
                    if ctx.via_in_own_smd_pad(cur_pt, scratch) {
                        300
                    } else {
                        0
                    }
                });
                let via_step = if negotiate {
                    let bh = ctx.via_cost + grid.history[oli][ci] + vip_pen;
                    (((bh as u64) * (16 + (p_fac as u64) * (via_occ as u64))) >> 4).min(100_000)
                        as u32
                } else {
                    ctx.via_cost + grid.history[oli][ci] + vip_pen
                };
                let ng_via = g.saturating_add(via_step);
                if grid.epoch[oli][ci] == search_ep && ng_via >= grid.g_cost[oli][ci] {
                    continue;
                }
                grid.epoch[oli][ci] = search_ep;
                grid.g_cost[oli][ci] = ng_via;
                grid.parent[oli][ci] = ((li as u32) << 28) | (ci as u32);
                let h = octile_h(
                    cx,
                    cy,
                    (cx as isize).clamp(gx0, gx1),
                    (cy as isize).clamp(gy0, gy1),
                );
                heap.push(Reverse((
                    ng_via.saturating_add(h * h_num / h_den),
                    Reverse(ng_via),
                    oli,
                    cy,
                    cx,
                )));
            }
        }

        if hit.is_none() && pops <= pass_cap && *global_pops < global_pop_limit {
            prev_exhaustive = Some((min_cx, max_cx, min_cy, max_cy, reverse));
        }

        if let Some((hli, hcx, hcy)) = hit {
            let mut chain: Vec<(usize, usize, usize)> = Vec::new();
            let mut cur_li = hli;
            let mut cur_ci = grid.idx(hcx, hcy);
            loop {
                let cx = cur_ci % grid.cols;
                let cy = cur_ci / grid.cols;
                chain.push((cur_li, cx, cy));
                let p = grid.parent[cur_li][cur_ci];
                if p == u32::MAX {
                    break;
                }
                cur_li = (p >> 28) as usize;
                cur_ci = (p & 0x0FFF_FFFF) as usize;
            }
            if !reverse {
                chain.reverse();
            }

            let mut segs = Vec::new();
            let mut vias = Vec::new();
            let first = chain[0];
            if let Some(si) = src_seeds
                .iter()
                .find(|&&(li, cx, cy, _)| (li, cx, cy) == first)
                .and_then(|x| x.3)
            {
                let fp = grid.cell_pt(first.1, first.2);
                let layer0 = Layer::from_idx(first.0).unwrap();
                emit_pad_escape(
                    grid,
                    ctx,
                    layer0,
                    &source_pads[si],
                    fp,
                    dyn_grid,
                    dyn_vias,
                    scratch,
                    negotiate,
                    false,
                    &mut segs,
                );
            }
            for win in chain.windows(2) {
                let (l0, x0, y0) = win[0];
                let (l1, x1, y1) = win[1];
                let p0 = grid.cell_pt(x0, y0);
                let p1 = grid.cell_pt(x1, y1);
                if l0 != l1 {
                    vias.push(Via::through(
                        p0,
                        ctx.v_drill,
                        ctx.v_od,
                        ctx.net.to_string(),
                        CopperOrigin::Auto,
                    ));
                } else if p0 != p1 {
                    let seg_layer = Layer::from_idx(l0).unwrap();
                    segs.push(TrackSegment {
                        layer: seg_layer,
                        a: p0,
                        b: p1,
                        width_nm: ctx.seg_width_pts(seg_layer, p0, p1),
                        net: ctx.net.to_string(),
                        origin: CopperOrigin::Auto,
                        locked: false,
                    });
                }
            }
            let last = *chain.last().unwrap();
            let lp = grid.cell_pt(last.1, last.2);
            let layer_last = Layer::from_idx(last.0).unwrap();
            emit_pad_escape(
                grid, ctx, layer_last, target, lp, dyn_grid, dyn_vias, scratch, negotiate, true, &mut segs,
            );
            return Ok((merge_collinear_segments(segs), vias, chain));
        }
    }

    if hit_pop_cap {
        Err(format!(
            "net '{}' search budget exhausted @ ({:.1},{:.1})",
            ctx.net,
            best_frontier_pt.x as f64 / 1e6,
            best_frontier_pt.y as f64 / 1e6
        ))
    } else {
        Err(format!(
            "net '{}' blocked @ ({:.1},{:.1})",
            ctx.net,
            best_frontier_pt.x as f64 / 1e6,
            best_frontier_pt.y as f64 / 1e6
        ))
    }
}

/// Strictly octilinear (`0°/45°/90°`) DRC-gated path shortcut smoother with `>= 90°` bend angle
/// verification against neighboring segments (zero arbitrary-angle jogs, zero `< 60°` acid traps!).
/// Preserves all pinned vertices (pads, vias, T-junctions >= 3 incident endpoints, and mid-segment T-taps).
fn smooth_path_drc_gated(
    grid: &RouteGrid,
    ctx: &RouteCtx<'_>,
    segs: Vec<TrackSegment>,
    pinned_pts: &[Pt],
    dyn_grid: &DynSegGrid,
    dyn_vias: &[DynVia],
    scratch: &mut Scratch,
) -> Vec<TrackSegment> {
    fn push_deg3_pts(segs: &[TrackSegment], out: &mut Vec<Pt>) {
        let mut pts: Vec<(i64, i64)> = Vec::with_capacity(segs.len() * 2);
        for s in segs {
            pts.push((s.a.x, s.a.y));
            pts.push((s.b.x, s.b.y));
        }
        tracera_core::compact_sort(&mut pts);
        let mut i = 0;
        while i < pts.len() {
            let mut j = i + 1;
            while j < pts.len() && pts[j] == pts[i] {
                j += 1;
            }
            if j - i >= 3 {
                out.push(Pt::new(pts[i].0, pts[i].1));
            }
            i = j;
        }
    }

    let mut base_pinned: Vec<Pt> = pinned_pts.to_vec();
    push_deg3_pts(&segs, &mut base_pinned);

    let mut cur = merge_collinear_segments(segs);
    if cur.len() < 2 {
        return cur;
    }
    let pin_tol2 = 5_000_i128 * 5_000_i128;
    let mut changed = true;
    let mut passes = 0;
    while changed && passes < 3 {
        changed = false;
        passes += 1;
        let mut pinned_all: Vec<Pt> = base_pinned.clone();
        push_deg3_pts(&cur, &mut pinned_all);

        let mut out: Vec<TrackSegment> = Vec::with_capacity(cur.len());
        let mut i = 0;
        while i < cur.len() {
            if i + 1 < cur.len()
                && cur[i].layer == cur[i + 1].layer
                && cur[i].width_nm == cur[i + 1].width_nm
                && cur[i].b == cur[i + 1].a
            {
                let a = cur[i].a;
                let b = cur[i].b;
                let c = cur[i + 1].b;
                let layer = cur[i].layer;
                let tap_tol = cur[i].width_nm / 2 + 5_000;
                let tap_tol2 = (tap_tol as i128) * (tap_tol as i128);
                let b_is_pinned = pinned_all.iter().any(|&p| dist_sq128(b, p) <= pin_tol2);
                let preserves_taps = !b_is_pinned
                    && pinned_all.iter().all(|&p| {
                        let touched_old = point_to_segment_dist_sq(p, a, b) <= tap_tol2
                            || point_to_segment_dist_sq(p, b, c) <= tap_tol2;
                        !touched_old || point_to_segment_dist_sq(p, a, c) <= tap_tol2
                    })
                    && cur.iter().enumerate().all(|(j, other)| {
                        if j == i || j == i + 1 || other.layer != layer {
                            return true;
                        }
                        [other.a, other.b].into_iter().all(|p| {
                            let touched_old = point_to_segment_dist_sq(p, a, b) <= tap_tol2
                                || point_to_segment_dist_sq(p, b, c) <= tap_tol2;
                            !touched_old || point_to_segment_dist_sq(p, a, c) <= tap_tol2
                        })
                    });
                let d2 = dist_sq128(a, c);
                // Strictly octilinear + <= 4 mm + >= 90 deg bend angle against prev/next segments!
                let prev_angle_ok = out.last().is_none_or(|prev| {
                    if prev.layer != cur[i].layer || prev.b != a {
                        return true;
                    }
                    let v1 = prev.a.sub(a);
                    let v2 = c.sub(a);
                    dot128(v1.x, v1.y, v2.x, v2.y) <= 0
                });
                let next_angle_ok = if i + 2 < cur.len()
                    && cur[i + 2].layer == cur[i].layer
                    && cur[i + 2].a == c
                {
                    let v1 = a.sub(c);
                    let v2 = cur[i + 2].b.sub(c);
                    dot128(v1.x, v1.y, v2.x, v2.y) <= 0
                } else {
                    true
                };
                if a != c
                    && preserves_taps
                    && is_octilinear(a, c)
                    && prev_angle_ok
                    && next_angle_ok
                    && d2 <= (4_000_000_i128).pow(2)
                    && ctx.seg_is_clear(
                        grid,
                        cur[i].layer,
                        a,
                        c,
                        cur[i].width_nm,
                        dyn_grid,
                        dyn_vias,
                        scratch,
                    )
                {
                    let mut merged = cur[i].clone();
                    merged.b = c;
                    out.push(merged);
                    i += 2;
                    changed = true;
                    continue;
                }
            }
            out.push(cur[i].clone());
            i += 1;
        }
        cur = merge_collinear_segments(out);
    }
    // Pass A2: eliminate any acute (< 90°) hairline foldback a -> b -> c (e.g. pad-escape + A* first step)
    // by replacing with a clean 2-segment octilinear obtuse (135°) elbow a -> m -> c when DRC-clear.
    if cur.len() >= 2 {
        let mut pinned_a2: Vec<Pt> = base_pinned.clone();
        push_deg3_pts(&cur, &mut pinned_a2);
        let mut out: Vec<TrackSegment> = Vec::with_capacity(cur.len());
        let mut i = 0;
        while i < cur.len() {
            if i + 1 < cur.len()
                && cur[i].layer == cur[i + 1].layer
                && cur[i].width_nm == cur[i + 1].width_nm
                && cur[i].b == cur[i + 1].a
            {
                let a = cur[i].a;
                let b = cur[i].b;
                let c = cur[i + 1].b;
                let layer = cur[i].layer;
                let w = cur[i].width_nm;
                let b_is_pinned = pinned_a2.iter().any(|&p| dist_sq128(b, p) <= pin_tol2);
                // Acute interior angle at b iff dot(a - b, c - b) > 0
                if !b_is_pinned && a != c && dot128(a.x - b.x, a.y - b.y, c.x - b.x, c.y - b.y) > 0 {
                    let dx = c.x - a.x;
                    let dy = c.y - a.y;
                    let adx = dx.abs();
                    let ady = dy.abs();
                    let diag = adx.min(ady);
                    let m1 = if adx >= ady {
                        Pt::new(a.x + dx.signum() * (adx - diag), a.y)
                    } else {
                        Pt::new(a.x, a.y + dy.signum() * (ady - diag))
                    };
                    let m2 = Pt::new(a.x + dx.signum() * diag, a.y + dy.signum() * diag);
                    let mut fixed = false;
                    for mid in [m1, m2] {
                        if mid == a || mid == c {
                            continue;
                        }
                        if dot128(a.x - mid.x, a.y - mid.y, c.x - mid.x, c.y - mid.y) > 0 {
                            continue;
                        }
                        let prev_ok = out.last().is_none_or(|prev| {
                            prev.layer != layer
                                || prev.b != a
                                || dot128(prev.a.x - a.x, prev.a.y - a.y, mid.x - a.x, mid.y - a.y) <= 0
                        });
                        let next_ok = if i + 2 < cur.len() && cur[i + 2].layer == layer && cur[i + 2].a == c {
                            dot128(mid.x - c.x, mid.y - c.y, cur[i + 2].b.x - c.x, cur[i + 2].b.y - c.y) <= 0
                        } else {
                            true
                        };
                        if prev_ok
                            && next_ok
                            && is_octilinear(a, mid)
                            && is_octilinear(mid, c)
                            && ctx.seg_is_clear(grid, layer, a, mid, w, dyn_grid, dyn_vias, scratch)
                            && ctx.seg_is_clear(grid, layer, mid, c, w, dyn_grid, dyn_vias, scratch)
                        {
                            let mut s0 = cur[i].clone();
                            s0.b = mid;
                            let mut s1 = cur[i + 1].clone();
                            s1.a = mid;
                            out.push(s0);
                            out.push(s1);
                            i += 2;
                            fixed = true;
                            break;
                        }
                    }
                    if fixed {
                        continue;
                    }
                }
            }
            out.push(cur[i].clone());
            i += 1;
        }
        cur = merge_collinear_segments(out);
    }
    // Pass B: DRC-gated 90° -> 45° corner chamfering on unpinned bends
    if cur.len() >= 2 {
        let mut pinned_all: Vec<Pt> = base_pinned;
        push_deg3_pts(&cur, &mut pinned_all);
        let mut out: Vec<TrackSegment> = Vec::with_capacity(cur.len() + 8);
        let mut i = 0;
        while i < cur.len() {
            if i + 1 < cur.len()
                && cur[i].layer == cur[i + 1].layer
                && cur[i].width_nm == cur[i + 1].width_nm
                && cur[i].b == cur[i + 1].a
            {
                let a = cur[i].a;
                let b = cur[i].b;
                let c = cur[i + 1].b;
                let layer = cur[i].layer;
                let w = cur[i].width_nm;
                let v0 = b.sub(a);
                let v1 = c.sub(b);
                let b_is_pinned = pinned_all.iter().any(|&p| dist_sq128(b, p) <= pin_tol2);
                if !b_is_pinned
                    && is_octilinear(a, b)
                    && is_octilinear(b, c)
                    && dot128(v0.x, v0.y, v1.x, v1.y) == 0
                    && (v0.x != 0 || v0.y != 0)
                    && (v1.x != 0 || v1.y != 0)
                {
                    let d0x = v0.x.signum();
                    let d0y = v0.y.signum();
                    let d1x = v1.x.signum();
                    let d1y = v1.y.signum();
                    let ax0 = v0.x.abs().max(v0.y.abs());
                    let ax1 = v1.x.abs().max(v1.y.abs());
                    let base_c = (w * 2).max(grid.step).clamp(250_000, 1_500_000);
                    let target_c = if d0x != 0 && d0y != 0 {
                        (base_c * 707) / 1000
                    } else {
                        base_c
                    };
                    let cham = target_c.min(ax0 / 3).min(ax1 / 3);
                    if cham >= 100_000 {
                        let p_before = Pt::new(b.x - d0x * cham, b.y - d0y * cham);
                        let p_after = Pt::new(b.x + d1x * cham, b.y + d1y * cham);
                        let tap_tol = w / 2 + 5_000;
                        let tap_tol2 = (tap_tol as i128) * (tap_tol as i128);
                        let corner_has_tap = pinned_all.iter().any(|&p| {
                            point_to_segment_dist_sq(p, p_before, b) <= tap_tol2
                                || point_to_segment_dist_sq(p, b, p_after) <= tap_tol2
                        }) || cur.iter().enumerate().any(|(j, other)| {
                            if j == i || j == i + 1 || other.layer != layer {
                                return false;
                            }
                            [other.a, other.b].into_iter().any(|p| {
                                point_to_segment_dist_sq(p, p_before, b) <= tap_tol2
                                    || point_to_segment_dist_sq(p, b, p_after) <= tap_tol2
                            })
                        });
                        if !corner_has_tap
                            && p_before != p_after
                            && is_octilinear(p_before, p_after)
                            && ctx.seg_is_clear(
                                grid, layer, p_before, p_after, w, dyn_grid, dyn_vias, scratch,
                            )
                        {
                            let mut s0 = cur[i].clone();
                            s0.b = p_before;
                            out.push(s0);
                            let mut miter = cur[i].clone();
                            miter.a = p_before;
                            miter.b = p_after;
                            out.push(miter);
                            cur[i + 1].a = p_after;
                            i += 1;
                            continue;
                        }
                    }
                }
            }
            out.push(cur[i].clone());
            i += 1;
        }
        cur = merge_collinear_segments(out);
    }
    cur
}

#[inline]
fn octile_h(cx: usize, cy: usize, tx: isize, ty: isize) -> u32 {
    let dx = (cx as isize - tx).unsigned_abs() as u32;
    let dy = (cy as isize - ty).unsigned_abs() as u32;
    let mn = dx.min(dy);
    let mx = dx.max(dy);
    10 * (mx - mn) + 14 * mn
}

fn mst_terminal_order(terms: &[PadTerminal], spine_first: bool) -> Vec<(usize, usize)> {
    let n = terms.len();
    if n < 2 {
        return Vec::new();
    }
    let root = if spine_first {
        terms.iter().position(|t| !t.fine_pitch).unwrap_or(0)
    } else {
        0
    };
    let mut in_tree = vec![false; n];
    in_tree[root] = true;
    let mut edges = Vec::with_capacity(n - 1);
    for _ in 1..n {
        let spine_rem = spine_first
            && terms
                .iter()
                .enumerate()
                .any(|(j, t)| !in_tree[j] && !t.fine_pitch);
        let mut best: Option<(i128, usize, usize)> = None;
        for i in 0..n {
            if !in_tree[i] {
                continue;
            }
            for j in 0..n {
                if in_tree[j] || (spine_rem && terms[j].fine_pitch) {
                    continue;
                }
                let d2 = dist_sq128(terms[i].pos, terms[j].pos);
                if best.is_none_or(|(bd, _, _)| d2 < bd) {
                    best = Some((d2, i, j));
                }
            }
        }
        if let Some((_, i, j)) = best {
            in_tree[j] = true;
            edges.push((i, j));
        }
    }
    edges
}

fn bump_seg_history(grid: &mut RouteGrid, li: usize, a: Pt, b: Pt, delta: u32) {
    let (x0, y0) = grid.pt_to_cell(a);
    let (x1, y1) = grid.pt_to_cell(b);
    let steps = (x1 - x0).abs().max((y1 - y0).abs()).max(1);
    for s in 0..=steps {
        let x = x0 + (x1 - x0) * s / steps;
        let y = y0 + (y1 - y0) * s / steps;
        if x >= 0 && y >= 0 && (x as usize) < grid.cols && (y as usize) < grid.rows {
            let ci = grid.idx(x as usize, y as usize);
            grid.history[li][ci] = grid.history[li][ci].saturating_add(delta).min(1500);
        }
    }
}

fn bump_via_history(grid: &mut RouteGrid, pos: Pt, delta: u32) {
    let (cx, cy) = grid.pt_to_cell(pos);
    if cx >= 0 && cy >= 0 && (cx as usize) < grid.cols && (cy as usize) < grid.rows {
        let ci = grid.idx(cx as usize, cy as usize);
        for li in 0..grid.n_layers {
            grid.history[li][ci] = grid.history[li][ci].saturating_add(delta).min(1500);
        }
    }
}

fn bump_corridor_history(grid: &mut RouteGrid, a: Pt, b: Pt, delta: u32) {
    for li in 0..grid.n_layers {
        let d = if li == 0 { delta } else { (delta / 2).max(1) };
        bump_seg_history(grid, li, a, b, d);
    }
}

/// Rasterize deduped clearance halo for one net's tracks & through-vias into `grid.occ`.
fn rasterize_net_occ(
    grid: &mut RouteGrid,
    tracks: &[TrackSegment],
    vias: &[Via],
    clr: i64,
) -> Vec<(usize, usize)> {
    let mut cells: Vec<(usize, usize)> = Vec::new();
    let cols_i = grid.cols as isize;
    let rows_i = grid.rows as isize;

    for seg in tracks {
        let li = seg.layer.idx();
        let halo_r = ((seg.width_nm / 2 + clr / 2) / grid.step).clamp(0, 3) as isize;
        let (x0, y0) = grid.pt_to_cell(seg.a);
        let (x1, y1) = grid.pt_to_cell(seg.b);
        let steps = (x1 - x0).abs().max((y1 - y0).abs()).max(1);
        for s in 0..=steps {
            let cx = x0 + (x1 - x0) * s / steps;
            let cy = y0 + (y1 - y0) * s / steps;
            let nx0 = (cx - halo_r).max(0);
            let nx1 = (cx + halo_r).min(cols_i - 1);
            let ny0 = (cy - halo_r).max(0);
            let ny1 = (cy + halo_r).min(rows_i - 1);
            for ny in ny0..=ny1 {
                for nx in nx0..=nx1 {
                    cells.push((li, grid.idx(nx as usize, ny as usize)));
                }
            }
        }
    }

    let lc = grid.n_layers as u8;
    for v in vias {
        let v_mask = v.layer_mask(lc);
        let halo_r = ((v.outer_dia_nm / 2 + clr / 2) / grid.step).clamp(1, 3) as isize;
        let (cx, cy) = grid.pt_to_cell(v.pos);
        let nx0 = (cx - halo_r).max(0);
        let nx1 = (cx + halo_r).min(cols_i - 1);
        let ny0 = (cy - halo_r).max(0);
        let ny1 = (cy + halo_r).min(rows_i - 1);
        for li in 0..grid.n_layers {
            if (v_mask & (1u8 << li)) == 0 {
                continue;
            }
            for ny in ny0..=ny1 {
                for nx in nx0..=nx1 {
                    cells.push((li, grid.idx(nx as usize, ny as usize)));
                }
            }
        }
    }

    tracera_core::compact_sort(&mut cells);
    cells.dedup();
    for &(li, ci) in &cells {
        grid.occ[li][ci] = grid.occ[li][ci].saturating_add(1);
    }
    cells
}

fn unrasterize_net_occ(grid: &mut RouteGrid, cells: &[(usize, usize)]) {
    for &(li, ci) in cells {
        grid.occ[li][ci] = grid.occ[li][ci].saturating_sub(1);
    }
}

fn merge_collinear_segments(segs: Vec<TrackSegment>) -> Vec<TrackSegment> {
    let mut out: Vec<TrackSegment> = Vec::with_capacity(segs.len());
    for s in segs {
        if let Some(prev) = out.last_mut() {
            if prev.layer == s.layer
                && prev.net == s.net
                && prev.width_nm == s.width_nm
                && prev.origin == s.origin
                && prev.locked == s.locked
                && prev.b == s.a
            {
                let dx1 = (prev.b.x - prev.a.x) as i128;
                let dy1 = (prev.b.y - prev.a.y) as i128;
                let dx2 = (s.b.x - s.a.x) as i128;
                let dy2 = (s.b.y - s.a.y) as i128;
                let cross = dx1 * dy2 - dy1 * dx2;
                let dot = dx1 * dx2 + dy1 * dy2;
                if cross == 0 && dot > 0 {
                    prev.b = s.b;
                    continue;
                }
            }
        }
        out.push(s);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};
    use tracera_core::{
        Component, DesignRules, DiffPair, KeepoutLayers, MountType, Net, NetClass, Pad, PadRef,
        PadShape, PinType, PlaneIntent, TeardropConfig, NM_PER_MM,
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

    fn make_pth_pad(id: &str, pos: Pt, dia: i64, drill: i64, thermal_relief: bool) -> Pad {
        Pad {
            id: id.into(),
            pos,
            size: (dia, dia),
            rot_mdeg: 0,
            shape: PadShape::Circle,
            hole_type: HoleType::Pth,
            drill_nm: drill,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![],
            pin_type: PinType::Passive,
            thermal_relief,
            fine_pitch: false,
        }
    }

    fn make_comp(refdes: &str, side: Layer, pos: Pt, pads: Vec<Pad>) -> Component {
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
            courtyard: RectNm::new(-800_000, -800_000, 800_000, 800_000),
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
    fn test_pure_int_fh_dt_exactness_and_negative_numerator() {
        // Explicit Round-3 proof trap: f = [5, DT_INF, 0] -> D(0) MUST be 4 (NOT 5!)
        let f = [5, DT_INF, 0];
        let mut d = [0; 3];
        let mut v = [0; 3];
        let mut z = [0; 4];
        dt_1d_i32(&f, &mut d, &mut v, &mut z);
        assert_eq!(d, [4, 1, 0]);

        // All-DT_INF guard
        let infs = [DT_INF; 5];
        let mut d_inf = [0; 5];
        let mut v5 = [0; 5];
        let mut z6 = [0; 6];
        dt_1d_i32(&infs, &mut d_inf, &mut v5, &mut z6);
        assert_eq!(d_inf, [DT_INF; 5]);

        // Deterministic LCG fuzzing against O(n^2) exact brute-force across 200 trials
        let mut seed: u64 = 0xDEAD_BEEF_1234_5678;
        let mut next_u32 = || -> u32 {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 32) as u32
        };
        for _ in 0..200 {
            let n = (next_u32() % 40 + 1) as usize;
            let mut fv = vec![DT_INF; n];
            for val in &mut fv {
                if next_u32() % 3 == 0 {
                    *val = (next_u32() % 50) as i32;
                }
            }
            let mut got = vec![0i32; n];
            let mut vb = vec![0usize; n];
            let mut zb = vec![0i32; n + 1];
            dt_1d_i32(&fv, &mut got, &mut vb, &mut zb);
            for q in 0..n {
                let mut best = DT_INF as i64;
                for p in 0..n {
                    if fv[p] < DT_INF {
                        let diff = (q as i64) - (p as i64);
                        best = best.min(diff * diff + fv[p] as i64);
                    }
                }
                assert_eq!(got[q], best.min(DT_INF as i64) as i32, "mismatch at q={} for {:?}", q, fv);
            }
        }
    }

    #[test]
    fn test_cutout_detour_routing_drc_clean() {
        let mut st = base_board(30, 20);
        let mut outline = (*st.outline.as_ref().unwrap().as_ref()).clone();
        // Central cutout [12..18] x [6..14] blocking direct straight line from (5,10) to (25,10)
        outline.cutouts.push(vec![
            Pt::new(12 * NM_PER_MM, 6 * NM_PER_MM),
            Pt::new(18 * NM_PER_MM, 6 * NM_PER_MM),
            Pt::new(18 * NM_PER_MM, 14 * NM_PER_MM),
            Pt::new(12 * NM_PER_MM, 14 * NM_PER_MM),
        ]);
        st.outline = Some(Arc::new(outline));

        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Top,
                Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R2".into(),
            make_comp(
                "R2",
                Layer::Top,
                Pt::new(25 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );

        let res = autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "unrouted ({}): {:?}", res, rep.airwires);
        assert_eq!(rep.drc_count(), 0, "drc errors: {:?}", rep.drc_errors);
    }

    #[test]
    fn test_autoroute_nets_preserves_unselected_nets() {
        let mut st = base_board(30, 20);
        for (refdes, x, y) in [("R1", 5, 6), ("R2", 25, 6), ("R3", 5, 14), ("R4", 25, 14)] {
            Arc::make_mut(&mut st.components).insert(
                refdes.into(),
                make_comp(
                    refdes,
                    Layer::Top,
                    Pt::new(x * NM_PER_MM, y * NM_PER_MM),
                    vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
                ),
            );
        }
        Arc::make_mut(&mut st.nets).insert(
            "N1".into(),
            Net {
                name: "N1".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "N2".into(),
            Net {
                name: "N2".into(),
                pads: vec![PadRef::new("R3", "1"), PadRef::new("R4", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );

        // Route N1 first, then route ONLY N2 — N1's auto tracks MUST be preserved!
        let mut cfg1 = RouteConfig::default();
        cfg1.nets = Some(vec!["N1".into()]);
        autoroute_board(&mut st, cfg1).unwrap();
        assert!(st.tracks.iter().any(|t| t.net == "N1"));

        let mut cfg2 = RouteConfig::default();
        cfg2.nets = Some(vec!["N2".into()]);
        autoroute_board(&mut st, cfg2).unwrap();

        assert!(st.tracks.iter().any(|t| t.net == "N1"), "N1 was wiped!");
        assert!(st.tracks.iter().any(|t| t.net == "N2"), "N2 was not routed!");
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0);
        assert_eq!(rep.drc_count(), 0, "{:?}", rep.drc_errors);
    }

    #[test]
    fn test_top_layer_gnd_pour_via_drop_symmetric() {
        let mut st = base_board(25, 20);
        // Bottom-side SMD pads on GND with a TOP-layer GND pour!
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Bottom,
                Pt::new(8 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 900_000, 900_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R2".into(),
            make_comp(
                "R2",
                Layer::Bottom,
                Pt::new(17 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 900_000, 900_000)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });

        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        assert!(!st.vias.is_empty(), "expected via-drop to Top GND pour");
        assert!(st.tracks.iter().all(|t| t.layer == Layer::Bottom));
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "{:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "{:?}", rep.drc_errors);
    }

    #[test]
    fn test_asymmetric_hv_routing_both_orders_drc_clean() {
        for hv_first in [true, false] {
            let mut st = base_board(35, 25);
            for (refdes, x, y) in [("R1", 6, 10), ("R2", 29, 10), ("R3", 6, 14), ("R4", 29, 14)] {
                Arc::make_mut(&mut st.components).insert(
                    refdes.into(),
                    make_comp(
                        refdes,
                        Layer::Top,
                        Pt::new(x * NM_PER_MM, y * NM_PER_MM),
                        vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
                    ),
                );
            }
            let hv_name = if hv_first { "A_HV" } else { "Z_HV" };
            let lv_name = if hv_first { "Z_LV" } else { "A_LV" };
            Arc::make_mut(&mut st.nets).insert(
                hv_name.into(),
                Net {
                    name: hv_name.into(),
                    pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                    class: NetClass {
                        clearance_nm: Some(2_500_000),
                        priority: if hv_first { 10 } else { 0 },
                        ..Default::default()
                    },
                    power_source: false,
                },
            );
            Arc::make_mut(&mut st.nets).insert(
                lv_name.into(),
                Net {
                    name: lv_name.into(),
                    pads: vec![PadRef::new("R3", "1"), PadRef::new("R4", "1")],
                    class: NetClass {
                        priority: if hv_first { 0 } else { 10 },
                        ..Default::default()
                    },
                    power_source: false,
                },
            );
            autoroute_board(&mut st, RouteConfig::default()).unwrap();
            let rep = tracera_drc::verify_board(&st);
            assert_eq!(rep.unrouted_count(), 0, "hv_first={} unrouted", hv_first);
            assert_eq!(rep.drc_count(), 0, "hv_first={} drc={:?}", hv_first, rep.drc_errors);
        }
    }

    #[test]
    fn test_diff_pair_meandering_reduces_skew_drc_clean() {
        let mut st = base_board(40, 30);
        // Net P is straight 16 mm, Net N is 22 mm (via longer offset path) -> 6 mm skew!
        for (refdes, x, y) in [("J1", 6, 15), ("U1", 22, 15), ("J2", 6, 20), ("U2", 28, 20)] {
            Arc::make_mut(&mut st.components).insert(
                refdes.into(),
                make_comp(
                    refdes,
                    Layer::Top,
                    Pt::new(x * NM_PER_MM, y * NM_PER_MM),
                    vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
                ),
            );
        }
        Arc::make_mut(&mut st.nets).insert(
            "DP".into(),
            Net {
                name: "DP".into(),
                pads: vec![PadRef::new("J1", "1"), PadRef::new("U1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "DN".into(),
            Net {
                name: "DN".into(),
                pads: vec![PadRef::new("J2", "1"), PadRef::new("U2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
            net_p: "DP".into(),
            net_n: "DN".into(),
            max_skew_nm: 500_000,
            gap_nm: None,
            impedance_ohm: None,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(6 * NM_PER_MM, 15 * NM_PER_MM),
            b: Pt::new(22 * NM_PER_MM, 15 * NM_PER_MM),
            width_nm: 200_000,
            net: "DP".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(6 * NM_PER_MM, 20 * NM_PER_MM),
            b: Pt::new(28 * NM_PER_MM, 20 * NM_PER_MM),
            width_nm: 200_000,
            net: "DN".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });

        let skew_before = (tracera_drc::net_electrical_path_length_nm(&st, "DP")
            - tracera_drc::net_electrical_path_length_nm(&st, "DN"))
        .abs();
        assert_eq!(skew_before, 6 * NM_PER_MM);

        match_diff_pair_lengths(&mut st);

        let skew_after = (tracera_drc::net_electrical_path_length_nm(&st, "DP")
            - tracera_drc::net_electrical_path_length_nm(&st, "DN"))
        .abs();
        assert!(
            skew_after < skew_before && skew_after <= 500_000,
            "skew did not converge: before={} after={}",
            skew_before,
            skew_after
        );
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "{:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "{:?}", rep.drc_errors);
    }

    #[test]
    fn test_drilled_only_teardrops_and_pours_drc_clean() {
        let mut st = base_board(30, 20);
        st.teardrops_cfg = Some(TeardropConfig::default());

        // J1: non-thermal PTH pad (SHOULD get teardrop!)
        // J2: thermal-relieved PTH pad (MUST NOT get teardrop!)
        // R1: SMD pad (MUST NOT get teardrop!)
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            make_comp(
                "J1",
                Layer::Top,
                Pt::new(6 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_600_000, 900_000, false)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "J2".into(),
            make_comp(
                "J2",
                Layer::Top,
                Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_600_000, 900_000, true)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Top,
                Pt::new(24 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 1_200_000, 1_200_000)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![
                    PadRef::new("J1", "1"),
                    PadRef::new("J2", "1"),
                    PadRef::new("R1", "1"),
                ],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![],
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Tracks connecting J1 -> J2 -> R1 plus a via on Bottom/Top
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(6 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 250_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(24 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 250_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });

        materialize_pours(&mut st).unwrap();

        // Exactly ONE teardrop: on J1 (non-thermal PTH)! Zero on J2 (thermal PTH) and R1 (SMD)!
        assert_eq!(st.teardrops.len(), 1, "teardrops={:?}", st.teardrops);
        assert_eq!(st.teardrops[0].poly[0], Pt::new(6 * NM_PER_MM, 10 * NM_PER_MM));

        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
    }

    #[test]
    fn test_rotated_spokes_and_stitch_vias_with_cutout_and_keepout() {
        let mut st = base_board(30, 30);
        let mut outline = (*st.outline.as_ref().unwrap().as_ref()).clone();
        outline.cutouts.push(vec![
            Pt::new(12 * NM_PER_MM, 12 * NM_PER_MM),
            Pt::new(18 * NM_PER_MM, 12 * NM_PER_MM),
            Pt::new(18 * NM_PER_MM, 18 * NM_PER_MM),
            Pt::new(12 * NM_PER_MM, 18 * NM_PER_MM),
        ]);
        st.outline = Some(Arc::new(outline));

        // 45-degree rotated thermal-relieved GND pad at (7, 7)
        let mut r1 = make_comp(
            "R1",
            Layer::Top,
            Pt::new(7 * NM_PER_MM, 7 * NM_PER_MM),
            vec![make_smd_pad("1", Pt::new(0, 0), 1_200_000, 600_000)],
        );
        r1.rot_mdeg = 45_000;
        Arc::make_mut(&mut st.components).insert("R1".into(), r1);

        // PTH GND anchor at (23, 23) so both Top and Bottom pours survive pruning
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            make_comp(
                "J1",
                Layer::Top,
                Pt::new(23 * NM_PER_MM, 23 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_600_000, 900_000, true)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("J1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Via-blocking keepout at (23, 7)
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "NO_VIA".into(),
            shape: KeepoutShape::Circle {
                center: Pt::new(23 * NM_PER_MM, 7 * NM_PER_MM),
                radius_nm: 3 * NM_PER_MM,
            },
            layers: KeepoutLayers::Both,
            block_copper: false,
            block_pour: false,
            block_vias: true,
            block_components: false,
            owner_ref: None,
        });
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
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

        materialize_pours(&mut st).unwrap();
        let added = crate::pours::stitch_vias(
            &mut st,
            tracera_core::StitchConfig {
                net: "GND".into(),
                pitch_nm: 4 * NM_PER_MM,
            },
        )
        .unwrap();
        assert!(added > 0, "expected stitch vias");
        materialize_pours(&mut st).unwrap();

        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "airwires={:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
    }

    #[test]
    fn test_via_keepout_enforced_by_router() {
        let mut st = base_board(30, 20);
        // Route net from Top pad at (5,10) to Bottom pad at (25,10), with a block_vias keepout covering x in [10..20]
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Top,
                Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R2".into(),
            make_comp(
                "R2",
                Layer::Bottom,
                Pt::new(25 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "VIA_BAN".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                10 * NM_PER_MM,
                2 * NM_PER_MM,
                20 * NM_PER_MM,
                18 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Both,
            block_copper: false,
            block_vias: true,
            block_components: false,
            block_pour: false,
            owner_ref: None,
        });
        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "{:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "{:?}", rep.drc_errors);
    }

    #[test]
    fn test_split_same_layer_bounded_pours_drc_clean() {
        let mut st = base_board(30, 20);
        // Left zone [1..14] x [1..19]: 3V3 pads at (5,10) and (11,10)
        // Right zone [15..29] x [1..19]: GND pads at (19,10) and (25,10)
        // Separation = 1.0 mm >= 0.25 mm clearance!
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Top,
                Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R2".into(),
            make_comp(
                "R2",
                Layer::Top,
                Pt::new(11 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R3".into(),
            make_comp(
                "R3",
                Layer::Top,
                Pt::new(19 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R4".into(),
            make_comp(
                "R4",
                Layer::Top,
                Pt::new(25 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "3V3".into(),
            Net {
                name: "3V3".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("R3", "1"), PadRef::new("R4", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        let b_left = RectNm::new(NM_PER_MM, NM_PER_MM, 14 * NM_PER_MM, 19 * NM_PER_MM);
        let b_right = RectNm::new(15 * NM_PER_MM, NM_PER_MM, 29 * NM_PER_MM, 19 * NM_PER_MM);
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "3V3".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: Some(b_left),
            polygon: Vec::new(),
        });
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: Some(b_right),
            polygon: Vec::new(),
        });

        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        assert_eq!(st.pours.len(), 2);
        assert!(!st.pours[0].shapes.is_empty());
        assert!(!st.pours[1].shapes.is_empty());
        // Verify every vertex of each pour respects its regional bounds!
        for sh in &st.pours[0].shapes {
            for &pt in &sh.outer {
                assert!(b_left.contains_pt(pt), "3V3 pour vertex {:?} outside {:?}", pt, b_left);
            }
        }
        for sh in &st.pours[1].shapes {
            for &pt in &sh.outer {
                assert!(b_right.contains_pt(pt), "GND pour vertex {:?} outside {:?}", pt, b_right);
            }
        }
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.erc_count(), 0, "{:?}", rep.erc_errors);
        assert_eq!(rep.drc_count(), 0, "{:?}", rep.drc_errors);
        assert_eq!(rep.unrouted_count(), 0, "{:?}", rep.airwires);
    }

    fn base_board_4l(w_mm: i64, h_mm: i64) -> BoardState {
        let mut st = BoardState::new();
        let mut out = BoardOutline::rect(w_mm * NM_PER_MM, h_mm * NM_PER_MM, 1_600_000, 1);
        out.layer_count = 4;
        st.outline = Some(Arc::new(out));
        st.rules = Arc::new(DesignRules::jlcpcb_4l());
        st
    }

    #[test]
    fn test_phase2_dyn_via_skip_self_preserves_same_net_collision() {
        let st = base_board(20, 20);
        let outline = st.outline.as_ref().unwrap();
        let bb = outline.bbox();
        let grid = RouteGrid::new(bb, 250_000, 2);
        let dyn_grid = DynSegGrid::new(bb, 2);
        let static_obs = Vec::new();
        let static_hash = SpatialHash::new(bb, 2_000_000);
        let static_drills = Vec::new();
        let drill_hash = SpatialHash::new(bb, 2_000_000);
        let via_keepouts = Vec::new();
        let ctx = RouteCtx {
            net: "NET1",
            net_id: 1,
            full_w: 200_000,
            neck_w: 150_000,
            layer_widths: [200_000; 8],
            clr: 200_000,
            v_drill: 300_000,
            v_od: 600_000,
            is_high_current: false,
            fine_pads: &[],
            via_cost: 80,
            layer_mult: [1; 8],
            edge_clear: 300_000,
            min_pth_to_copper: 250_000,
            min_drill_diff: 500_000,
            min_drill_same: 250_000,
            min_microvia_drill_to_drill: 200_000,
            allow_stacked_microvias: false,
            max_static_extra_clear: 0,
            max_static_drill_r: 0,
            board_bb: bb,
            is_simple_rect: true,
            outline,
            static_obs: &static_obs,
            static_hash: &static_hash,
            static_drills: &static_drills,
            drill_hash: &drill_hash,
            via_keepouts: &via_keepouts,
        };
        let p0 = Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM);
        let v0 = DynVia {
            net_id: 1,
            via_id: Some((0, 0)),
            pos: p0,
            r: 300_000,
            drill_r: 150_000,
            clearance_nm: 200_000,
            layer_mask: 0b11,
            span: (1, 2),
            is_micro: false,
        };
        // Skipping self (0,0) must NOT self-collide
        assert!(ctx.dyn_via_is_clear(&grid, p0, &dyn_grid, std::slice::from_ref(&v0), Some((0, 0))));
        // Without skip_via (new placement), colliding with same-net via MUST return false
        assert!(!ctx.dyn_via_is_clear(&grid, p0, &dyn_grid, std::slice::from_ref(&v0), None));

        // Second same-net via (0,1) only 0.25mm away (< 0.30 + 0.25 = 0.55mm) MUST still collide!
        let v1 = DynVia {
            net_id: 1,
            via_id: Some((0, 1)),
            pos: Pt::new(p0.x + 250_000, p0.y),
            r: 300_000,
            drill_r: 150_000,
            clearance_nm: 200_000,
            layer_mask: 0b11,
            span: (1, 2),
            is_micro: false,
        };
        assert!(!ctx.dyn_via_is_clear(&grid, p0, &dyn_grid, &[v0, v1], Some((0, 0))));
    }

    #[test]
    fn test_smooth_path_drc_gated_preserves_pinned_and_t_junctions() {
        let st = base_board(20, 20);
        let outline = st.outline.as_ref().unwrap();
        let bb = outline.bbox();
        let grid = RouteGrid::new(bb, 250_000, 2);
        let dyn_grid = DynSegGrid::new(bb, 2);
        let static_obs = Vec::new();
        let static_hash = SpatialHash::new(bb, 2_000_000);
        let static_drills = Vec::new();
        let drill_hash = SpatialHash::new(bb, 2_000_000);
        let via_keepouts = Vec::new();
        let mut scratch = Scratch::new();
        let ctx = RouteCtx {
            net: "SIG",
            net_id: 1,
            full_w: 200_000,
            neck_w: 150_000,
            layer_widths: [200_000; 8],
            clr: 200_000,
            v_drill: 300_000,
            v_od: 600_000,
            is_high_current: false,
            fine_pads: &[],
            via_cost: 80,
            layer_mult: [1; 8],
            edge_clear: 300_000,
            min_pth_to_copper: 250_000,
            min_drill_diff: 500_000,
            min_drill_same: 250_000,
            min_microvia_drill_to_drill: 200_000,
            allow_stacked_microvias: false,
            max_static_extra_clear: 0,
            max_static_drill_r: 0,
            board_bb: bb,
            is_simple_rect: true,
            outline,
            static_obs: &static_obs,
            static_hash: &static_hash,
            static_drills: &static_drills,
            drill_hash: &drill_hash,
            via_keepouts: &via_keepouts,
        };
        let a = Pt::new(4 * NM_PER_MM, 4 * NM_PER_MM);
        let b = Pt::new(6 * NM_PER_MM, 4 * NM_PER_MM);
        let c = Pt::new(6 * NM_PER_MM, 6 * NM_PER_MM);
        let d = Pt::new(8 * NM_PER_MM, 4 * NM_PER_MM);
        let seg = |p0: Pt, p1: Pt| TrackSegment {
            layer: Layer::Top,
            a: p0,
            b: p1,
            width_nm: 200_000,
            net: "SIG".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        };

        // 1. Unpinned L-bend shortcuts cleanly to 45° A->C
        let res_free = smooth_path_drc_gated(
            &grid,
            &ctx,
            vec![seg(a, b), seg(b, c)],
            &[a, c],
            &dyn_grid,
            &[],
            &mut scratch,
        );
        assert_eq!(res_free.len(), 1);
        assert_eq!((res_free[0].a, res_free[0].b), (a, c));

        // 2. Pinned vertex at B (pad/via center) forbids shortcutting past B!
        let res_pin = smooth_path_drc_gated(
            &grid,
            &ctx,
            vec![seg(a, b), seg(b, c)],
            &[a, b, c],
            &dyn_grid,
            &[],
            &mut scratch,
        );
        assert_eq!(res_pin.len(), 2, "must not shortcut past pinned pad/via B");

        // 3. Degree-3 T-junction at B (without B in pinned_pts) forbids shortcutting past B!
        let res_t = smooth_path_drc_gated(
            &grid,
            &ctx,
            vec![seg(a, b), seg(b, c), seg(b, d)],
            &[a, c, d],
            &dyn_grid,
            &[],
            &mut scratch,
        );
        assert_eq!(res_t.len(), 3, "must not shortcut past degree-3 T-junction B");
    }

    #[test]
    fn test_pour_materialization_uses_net_class_clearance_and_outer_only_mask() {
        let mut st = base_board_4l(30, 20);
        let hv_class = NetClass {
            clearance_nm: Some(1_200_000),
            ..NetClass::default()
        };
        // Foreign PTH pad at (15, 10) with huge 1.0mm mask expansion
        let mut pth = make_pth_pad("1", Pt::new(0, 0), 1_200_000, 600_000, false);
        pth.mask_expansion_nm = Some(1_000_000);
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            make_comp("J1", Layer::Top, Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM), vec![pth]),
        );
        // HV_GND PTH anchor at (6, 10)
        Arc::make_mut(&mut st.components).insert(
            "J2".into(),
            make_comp(
                "J2",
                Layer::Top,
                Pt::new(6 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_400_000, 700_000, false)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("J1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "HV_GND".into(),
            Net {
                name: "HV_GND".into(),
                pads: vec![PadRef::new("J2", "1")],
                class: hv_class,
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "HV_GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000, // smaller than HV class 1.2mm
            thermal: false,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        materialize_pours(&mut st).unwrap();
        assert_eq!(st.pours[0].clearance_nm, 1_200_000);
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);

        // Now test mask_expansion_nm is outer-only on a normal-clearance 4L board
        let mut st2 = base_board_4l(30, 20);
        let mut pth2 = make_pth_pad("1", Pt::new(0, 0), 1_200_000, 600_000, false);
        pth2.mask_expansion_nm = Some(1_000_000);
        Arc::make_mut(&mut st2.components).insert(
            "J1".into(),
            make_comp("J1", Layer::Top, Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM), vec![pth2]),
        );
        Arc::make_mut(&mut st2.components).insert(
            "J2".into(),
            make_comp(
                "J2",
                Layer::Top,
                Pt::new(6 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_400_000, 700_000, false)],
            ),
        );
        Arc::make_mut(&mut st2.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("J1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st2.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("J2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st2.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Top,
            clearance_nm: 200_000,
            thermal: false,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        Arc::make_mut(&mut st2.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::In1,
            clearance_nm: 200_000,
            thermal: false,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        materialize_pours(&mut st2).unwrap();
        // Probe point at (15.0 + 1.15, 10.0) = 0.55mm from pad copper edge (pad radius 0.6mm):
        // On In1 (no solder mask), 0.55mm > 0.20mm -> MUST be inside In1 pour!
        // On Top (solder mask expansion 1.0mm + bridge), 0.55mm < 1.15mm -> MUST be outside Top pour!
        let probe = Pt::new(16_150_000, 10 * NM_PER_MM);
        let in_pour = |layer: Layer| {
            st2.pours
                .iter()
                .filter(|p| p.layer == layer)
                .flat_map(|p| p.shapes.iter())
                .any(|s| {
                    point_in_polygon(probe, &s.outer)
                        && !s.holes.iter().any(|h| point_in_polygon(probe, h))
                })
        };
        assert!(in_pour(Layer::In1), "In1 must not apply outer-layer mask_expansion_nm");
        assert!(!in_pour(Layer::Top), "Top must apply mask_expansion_nm");
    }

    #[test]
    fn test_stitch_vias_rejects_non_positive_pitch_and_protects_foreign_pours_and_spokes() {
        let mut st = base_board_4l(30, 30);
        // GND PTH anchors on (5,5) and (25,25)
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            make_comp(
                "J1",
                Layer::Top,
                Pt::new(5 * NM_PER_MM, 5 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_600_000, 800_000, true)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "J2".into(),
            make_comp(
                "J2",
                Layer::Top,
                Pt::new(25 * NM_PER_MM, 25 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_600_000, 800_000, true)],
            ),
        );
        // Foreign 3V3 thermal-relieved PTH pad at (15, 15) connected to In1 3V3 pour via spokes!
        Arc::make_mut(&mut st.components).insert(
            "J3".into(),
            make_comp(
                "J3",
                Layer::Top,
                Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_600_000, 800_000, true)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("J1", "1"), PadRef::new("J2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "3V3".into(),
            Net {
                name: "3V3".into(),
                pads: vec![PadRef::new("J3", "1")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        for layer in [Layer::Top, Layer::Bottom] {
            Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
                net: "GND".into(),
                layer,
                clearance_nm: 250_000,
                thermal: true,
                spoke_width_nm: 300_000,
                bounds: None,
            polygon: Vec::new(),
        });
        }
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "3V3".into(),
            layer: Layer::In1,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        materialize_pours(&mut st).unwrap();

        // pitch_nm <= 0 must error immediately (no infinite loop!)
        assert!(crate::pours::stitch_vias(
            &mut st,
            tracera_core::StitchConfig {
                net: "GND".into(),
                pitch_nm: 0,
            }
        )
        .is_err());
        assert!(crate::pours::stitch_vias(
            &mut st,
            tracera_core::StitchConfig {
                net: "GND".into(),
                pitch_nm: -500_000,
            }
        )
        .is_err());

        // Valid stitch_vias MUST re-materialize foreign In1 pour with clean anti-pads & protect 3V3 spokes!
        let added = crate::pours::stitch_vias(
            &mut st,
            tracera_core::StitchConfig {
                net: "GND".into(),
                pitch_nm: 3 * NM_PER_MM,
            },
        )
        .unwrap();
        assert!(added > 0);
        // Verify WITHOUT calling materialize_pours again!
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
        assert_eq!(rep.unrouted_count(), 0, "airwires={:?}", rep.airwires);
    }

    #[test]
    fn test_4l_top_plus_in1_outer_only_smd_drops_link_via() {
        let mut st = base_board_4l(25, 20);
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Top,
                Pt::new(6 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R2".into(),
            make_comp(
                "R2",
                Layer::Top,
                Pt::new(19 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        for layer in [Layer::Top, Layer::In1] {
            Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
                net: "GND".into(),
                layer,
                clearance_nm: 200_000,
                thermal: true,
                spoke_width_nm: 250_000,
                bounds: None,
            polygon: Vec::new(),
        });
        }
        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        assert!(
            st.vias.iter().any(|v| v.net == "GND"),
            "4L Top+In1 outer-only SMD net must drop a link via to tie In1 plane"
        );
        assert!(
            st.pours
                .iter()
                .any(|p| p.layer == Layer::In1 && p.net == "GND" && !p.shapes.is_empty()),
            "In1 GND pour must survive dead-island pruning via link via"
        );
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
        assert_eq!(rep.unrouted_count(), 0, "airwires={:?}", rep.airwires);
    }

    #[test]
    fn test_bounded_plane_via_drop_stays_inside_pour_bounds() {
        let mut st = base_board(30, 20);
        // Bounded Bottom GND pour [4..12] x [4..16]
        let bounds = RectNm::new(4 * NM_PER_MM, 4 * NM_PER_MM, 12 * NM_PER_MM, 16 * NM_PER_MM);
        // Two Top SMD GND pads near right edge of bounded pour (at x=11.0 and x=6.0)
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Top,
                Pt::new(11 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R2".into(),
            make_comp(
                "R2",
                Layer::Top,
                Pt::new(6 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        // Foreign Top track just to the left of R1 to tempt via-drop rightwards outside `bounds`!
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(10_200_000, 8 * NM_PER_MM),
            b: Pt::new(10_200_000, 12 * NM_PER_MM),
            width_nm: 300_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: true,
        });
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: Some(bounds),
            polygon: Vec::new(),
        });
        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let (_, v_od) = st.net_via_spec("GND");
        let inset = v_od / 2 + POUR_GUARD_BAND_NM;
        assert!(!st.vias.is_empty(), "expected plane-drop vias");
        for v in st.vias.iter().filter(|v| v.net == "GND") {
            assert!(
                v.pos.x >= bounds.min_x + inset
                    && v.pos.x <= bounds.max_x - inset
                    && v.pos.y >= bounds.min_y + inset
                    && v.pos.y <= bounds.max_y - inset,
                "via {:?} landed outside bounded pour {:?} (inset {})",
                v.pos,
                bounds,
                inset
            );
        }
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
        assert_eq!(rep.unrouted_count(), 0, "airwires={:?}", rep.airwires);
    }

    /// 0.5 mm-pitch LGA-14 (BMI270-class, 2.5 x 3.0 mm) placed OFF the 0.25 mm routing grid, with a
    /// 0.5 mm-pitch bottom-side FPC connector right next to it (its pads pinch the via escape field).
    fn fine_pitch_lga_board() -> BoardState {
        let mut st = base_board(24, 18);
        let mut lga = Vec::new();
        // pads: left 1-4, bottom 5-7, right 8-11, top 12-14 (0.25 x 0.5 mm, long axis outward)
        for i in 0..4_i64 {
            lga.push(make_smd_pad(&(i + 1).to_string(), Pt::new(-1_000_000, -750_000 + i * 500_000), 500_000, 250_000));
        }
        for i in 0..3_i64 {
            lga.push(make_smd_pad(&(i + 5).to_string(), Pt::new(-500_000 + i * 500_000, 1_350_000), 250_000, 500_000));
        }
        for i in 0..4_i64 {
            lga.push(make_smd_pad(&(i + 8).to_string(), Pt::new(1_000_000, 750_000 - i * 500_000), 500_000, 250_000));
        }
        for i in 0..3_i64 {
            lga.push(make_smd_pad(&(i + 12).to_string(), Pt::new(500_000 - i * 500_000, -1_350_000), 250_000, 500_000));
        }
        // off-grid placement (0.06 / 0.07 mm off the 0.25 lattice)
        let u_pos = Pt::new(10_060_000, 9_070_000);
        let mut u1 = make_comp("U1", Layer::Top, u_pos, lga);
        u1.courtyard = RectNm::new(-1_300_000, -1_650_000, 1_300_000, 1_650_000);
        u1.body = RectNm::new(-1_250_000, -1_500_000, 1_250_000, 1_500_000);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        // Bottom-side 1x8 0.5 mm FPC connector 2.4 mm to the right of U1 (pads 0.3 x 1.2 mm)
        let mut fpc = Vec::new();
        for i in 0..8_i64 {
            fpc.push(make_smd_pad(&(i + 1).to_string(), Pt::new(0, -1_750_000 + i * 500_000), 1_200_000, 300_000));
        }
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            make_comp("J1", Layer::Bottom, Pt::new(13_500_000, 9_000_000), fpc),
        );
        // 0201 decoupling caps (no nets assigned: pure obstacles) straddling the escape axes of U1.2
        // (left) and U1.10 (right, above the bottom FPC): the only legal exit is a straight 0.15 mm
        // neck between the cap pads (0.25 mm each side), every 0.25 grid cell in reach is blocked.
        for (r, pid_y, side) in [("C1", -250_000_i64, -1_i64), ("C2", -250_000_i64, 1_i64)] {
            let cx = u_pos.x + side * (1_250_000 + 350_000);
            let cy = u_pos.y + pid_y;
            let mut cap = make_comp(
                r,
                Layer::Top,
                Pt::new(cx, cy),
                vec![
                    make_smd_pad("1", Pt::new(0, -400_000), 300_000, 300_000),
                    make_smd_pad("2", Pt::new(0, 400_000), 300_000, 300_000),
                ],
            );
            cap.courtyard = RectNm::new(-200_000, -600_000, 200_000, 600_000);
            cap.body = RectNm::new(-150_000, -300_000, 150_000, 300_000);
            Arc::make_mut(&mut st.components).insert(r.into(), cap);
        }
        // Top-side 0402-ish test pads around the board edge for the remaining 6 LGA pins
        let tps = [(3_000_000, 4_000_000), (3_000_000, 9_000_000), (3_000_000, 14_000_000), (10_000_000, 15_000_000), (10_000_000, 3_000_000), (20_000_000, 15_000_000)];
        for (k, &(x, y)) in tps.iter().enumerate() {
            let r = format!("TP{}", k + 1);
            Arc::make_mut(&mut st.components).insert(
                r.clone(),
                make_comp(&r, Layer::Top, Pt::new(x, y), vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)]),
            );
        }
        // nets: right + top LGA pins (8..14) + pin 5 -> J1.1..8 ; the rest -> TPs
        let to_j1 = ["8", "9", "10", "11", "12", "13", "14", "7"];
        for (k, pid) in to_j1.iter().enumerate() {
            let name = format!("S{}", pid);
            Arc::make_mut(&mut st.nets).insert(
                name.clone(),
                Net {
                    name,
                    pads: vec![PadRef::new("U1", *pid), PadRef::new("J1", (k + 1).to_string())],
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        }
        for (k, pid) in ["1", "2", "3", "4", "5", "6"].iter().enumerate() {
            let name = format!("S{}", pid);
            Arc::make_mut(&mut st.nets).insert(
                name.clone(),
                Net {
                    name,
                    pads: vec![PadRef::new("U1", *pid), PadRef::new(format!("TP{}", k + 1), "1")],
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        }
        st
    }

    #[test]
    fn test_fine_pitch_lga_off_grid_escape_on_coarse_grid() {
        let mut st = fine_pitch_lga_board();
        let res = autoroute_board(&mut st, RouteConfig { grid_nm: 250_000, ripup: 15, ..Default::default() }).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "fine-pitch LGA escape on grid 0.25 ({res}): {:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
    }

    #[test]
    fn test_plane_net_never_starved_by_exhausted_budget() {
        // 12 two-pad parts: pad 1 -> GND (poured Bottom plane), pad 2 -> 6 two-terminal signal nets.
        // Exhausting the deterministic signal pop budget (`global_pop_limit = 0`) skips signal nets
        // without starving the prio-100 GND plane net, which keeps its deterministic plane reserve.
        let mut st = base_board(40, 30);
        let mut gnd = Vec::new();
        for i in 0..12_i64 {
            let r = format!("R{}", i + 1);
            let pos = Pt::new((5 + (i % 6) * 6) * NM_PER_MM, (8 + (i / 6) * 14) * NM_PER_MM);
            Arc::make_mut(&mut st.components).insert(
                r.clone(),
                make_comp(
                    &r,
                    Layer::Top,
                    pos,
                    vec![
                        make_smd_pad("1", Pt::new(-800_000, 0), 800_000, 900_000),
                        make_smd_pad("2", Pt::new(800_000, 0), 800_000, 900_000),
                    ],
                ),
            );
            gnd.push(PadRef::new(&r, "1"));
        }
        for k in 0..6_i64 {
            let name = format!("SIG{}", k);
            Arc::make_mut(&mut st.nets).insert(
                name.clone(),
                Net {
                    name,
                    pads: vec![
                        PadRef::new(format!("R{}", k + 1), "2"),
                        PadRef::new(format!("R{}", k + 7), "2"),
                    ],
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        }
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net { name: "GND".into(), pads: gnd, class: NetClass::default(), power_source: false },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: Vec::new(),
        });
        let zero_sig_budget = PopBudgets {
            pair_pop_cap: 1,
            global_pop_limit: 0,
            pf_pop_limit: Some(0),
            p3_pop_limit: Some(0),
            budget_scale_pct: 100,
        };
        let summary = autoroute_board_with_budgets(
            &mut st,
            RouteConfig::default(),
            None,
            true,
            Some(zero_sig_budget),
        )
        .unwrap();
        assert!(
            summary.contains("work budget exhausted"),
            "expected deterministic work budget exhaustion message, got: {summary}"
        );
        let rep = tracera_drc::verify_board(&st);
        let gnd_air = rep.airwires.iter().filter(|a| a.net == "GND").count();
        assert_eq!(gnd_air, 0, "GND starved under an exhausted budget: {:?}", rep.airwires);
        assert!(st.vias.iter().filter(|v| v.net == "GND").count() >= 6, "expected GND plane-drop vias");
        // Signal nets really were skipped (proves the budget was exhausted, not merely generous).
        assert!(rep.airwires.iter().any(|a| a.net.starts_with("SIG")), "signal nets should be starved");
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
    }

    #[test]
    fn test_scanline_containment_matches_point_in_polygon_on_concave_x_frame() {
        // X-frame drone outline (concave, 70 % empty bbox) + a central cutout.
        let mm = NM_PER_MM;
        let c = 49 * mm;
        let (arm, hub) = (6 * mm, 14 * mm);
        let mut outer = Vec::new();
        for (sx, sy) in [(1, -1), (1, 1), (-1, 1), (-1, -1)] {
            let tip = Pt::new(c + sx * 46 * mm, c + sy * 46 * mm);
            outer.push(Pt::new(c + sx * hub, c + sy * (hub - arm)));
            outer.push(Pt::new(tip.x, tip.y - sy * arm));
            outer.push(Pt::new(tip.x - sx * arm, tip.y));
            outer.push(Pt::new(c + sx * (hub - arm), c + sy * hub));
        }
        let cut = vec![
            Pt::new(c - 3 * mm, c - 3 * mm),
            Pt::new(c + 3 * mm, c - 3 * mm),
            Pt::new(c + 3_500_000, c + 3 * mm),
            Pt::new(c - 3 * mm, c + 2_500_000),
        ];
        let step = 125_000;
        let cols = 98 * mm / step + 1;
        let mut ts = Vec::new();
        let mut row = vec![false; cols as usize];
        let on_edge = |p: Pt, poly: &[Pt]| {
            (0..poly.len()).any(|i| {
                point_to_segment_dist_sq(p, poly[i], poly[(i + 1) % poly.len()]) == 0
            })
        };
        let mut checked = 0usize;
        for poly in [&outer, &cut] {
            for y in (0..cols).step_by(3) {
                let py = y * step + 17;
                row_inside_mask(poly, py, 0, step, &mut row, &mut ts);
                for x in 0..cols as usize {
                    let p = Pt::new(x as i64 * step, py);
                    if on_edge(p, poly) {
                        continue;
                    }
                    assert_eq!(row[x], point_in_polygon(p, poly), "mismatch at {:?}", p);
                    checked += 1;
                }
            }
        }
        assert!(checked > 100_000);
        assert!(row_inside_mask_sanity(&outer, c, step));
    }

    fn row_inside_mask_sanity(outer: &[Pt], c: i64, step: i64) -> bool {
        // hub centre inside, bbox corner (empty air between arms) outside
        let mut ts = Vec::new();
        let mut row = vec![false; 1];
        row_inside_mask(outer, c, c, step, &mut row, &mut ts);
        let hub_in = row[0];
        row_inside_mask(outer, c, 0, step, &mut row, &mut ts);
        hub_in && !row[0]
    }

    #[test]
    fn test_plane_via_touch_tolerance_matches_connectivity() {
        let mut st = base_board(25, 20);
        // Top SMD pad at (10, 10), size 0.8x0.8 -> right edge at x=10.4mm
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            make_comp(
                "J1",
                Layer::Top,
                Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_400_000, 800_000, true)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("J1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Manual GND via with od=0.6mm (r=0.3mm) placed at x = 10.4 + 0.3 + 0.008 = 10.708mm:
        // distance to pad rect = 0.308mm > r + 5um (connectivity air gap!) yet < r + 10um (old bug!).
        Arc::make_mut(&mut st.vias).push(Via {
            pos: Pt::new(10_708_000, 10 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "GND".into(),
            origin: CopperOrigin::Manual(None),
            tented_top: true,
            tented_bottom: true,
            locked: true,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
        });
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: Vec::new(),
        });
        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(
            rep.unrouted_count(),
            0,
            "router must connect R1 to via/plane despite 8um gap; airwires={:?}",
            rep.airwires
        );
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
    }

    #[test]
    fn test_meander_4l_all_poured_layers_fallback_and_pours_dirty() {
        let mut st = base_board_4l(40, 25);
        // Pour ALL 4 layers so preferred_layers must fall back to [Top, Bottom]!
        for layer in [Layer::Top, Layer::Bottom, Layer::In1, Layer::In2] {
            Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
                net: "GND".into(),
                layer,
                clearance_nm: 200_000,
                thermal: true,
                spoke_width_nm: 250_000,
                bounds: None,
            polygon: Vec::new(),
        });
        }
        Arc::make_mut(&mut st.components).insert(
            "U1".into(),
            make_comp(
                "U1",
                Layer::Bottom,
                Pt::new(6 * NM_PER_MM, 12 * NM_PER_MM),
                vec![
                    make_smd_pad("1", Pt::new(0, -2_000_000), 600_000, 600_000),
                    make_smd_pad("2", Pt::new(0, 2_000_000), 600_000, 600_000),
                ],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "U2".into(),
            make_comp(
                "U2",
                Layer::Bottom,
                Pt::new(34 * NM_PER_MM, 12 * NM_PER_MM),
                vec![
                    make_smd_pad("1", Pt::new(0, -2_000_000), 600_000, 600_000),
                    make_smd_pad("2", Pt::new(0, 2_000_000), 600_000, 600_000),
                ],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "DP".into(),
            Net {
                name: "DP".into(),
                pads: vec![PadRef::new("U1", "1"), PadRef::new("U2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "DN".into(),
            Net {
                name: "DN".into(),
                pads: vec![PadRef::new("U1", "2"), PadRef::new("U2", "2")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
            net_p: "DP".into(),
            net_n: "DN".into(),
            max_skew_nm: 200_000,
            gap_nm: None,
            impedance_ohm: None,
        });
        // Shorter straight Bottom track for DP (28mm) vs longer detoured Bottom track for DN (32mm)
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(6 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(34 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 200_000,
            net: "DP".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(6 * NM_PER_MM, 14 * NM_PER_MM),
            b: Pt::new(6 * NM_PER_MM, 16 * NM_PER_MM),
            width_nm: 200_000,
            net: "DN".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(6 * NM_PER_MM, 16 * NM_PER_MM),
            b: Pt::new(34 * NM_PER_MM, 16 * NM_PER_MM),
            width_nm: 200_000,
            net: "DN".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(34 * NM_PER_MM, 16 * NM_PER_MM),
            b: Pt::new(34 * NM_PER_MM, 14 * NM_PER_MM),
            width_nm: 200_000,
            net: "DN".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });

        let skew_before = (tracera_drc::net_electrical_path_length_nm(&st, "DP")
            - tracera_drc::net_electrical_path_length_nm(&st, "DN"))
        .abs();
        st.pours_dirty = false;
        match_diff_pair_lengths(&mut st);
        let skew_after = (tracera_drc::net_electrical_path_length_nm(&st, "DP")
            - tracera_drc::net_electrical_path_length_nm(&st, "DN"))
        .abs();
        assert!(
            skew_after < skew_before,
            "meander must fall back to Bottom when all 4L layers are poured: {} -> {}",
            skew_before,
            skew_after
        );
        assert!(st.pours_dirty, "committed meander bump must mark pours_dirty = true");
    }

    #[test]
    fn test_teardrops_sets_pours_dirty_only_when_changed() {
        let mut st = base_board(25, 20);
        st.teardrops_cfg = Some(TeardropConfig::default());
        Arc::make_mut(&mut st.vias).push(Via::through(
            Pt::new(8 * NM_PER_MM, 10 * NM_PER_MM),
            300_000,
            650_000,
            "SIG".into(),
            CopperOrigin::Manual(None),
        ));
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(8 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(18 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 200_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: false,
        });

        st.pours_dirty = false;
        materialize_teardrops(&mut st);
        assert!(!st.teardrops.is_empty());
        assert!(st.pours_dirty, "new teardrops must mark pours_dirty = true");

        // Second call with identical state must NOT dirty pours
        st.pours_dirty = false;
        materialize_teardrops(&mut st);
        assert!(!st.pours_dirty, "unchanged teardrops must keep pours_dirty = false");

        // Disabling teardrops clears them and marks pours_dirty = true
        st.teardrops_cfg = None;
        st.pours_dirty = false;
        materialize_teardrops(&mut st);
        assert!(st.teardrops.is_empty());
        assert!(st.pours_dirty, "clearing teardrops must mark pours_dirty = true");
    }

    #[test]
    fn test_same_net_plane_vias_respect_min_drill_same() {
        let mut st = base_board(25, 20);
        // Two very close Top SMD GND pads with a Top foreign track between them forcing two separate via drops
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R2".into(),
            make_comp(
                "R2",
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 12_200_000),
                vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
            ),
        );
        // Manual Top barrier track separating R1 and R2 on Top
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(4 * NM_PER_MM, 11_100_000),
            b: Pt::new(20 * NM_PER_MM, 11_100_000),
            width_nm: 400_000,
            net: "BARRIER".into(),
            origin: CopperOrigin::Manual(None),
            locked: true,
        });
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: Vec::new(),
        });
        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
        assert_eq!(rep.unrouted_count(), 0, "airwires={:?}", rep.airwires);
    }

    #[test]
    fn test_split_plane_heal_commits_healed_route() {
        let mut st = base_board(20, 20);
        // Bottom GND plane with two GND PTH anchors at top (10, 4) and bottom (10, 16)
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            make_comp(
                "J1",
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 4 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_400_000, 800_000, true)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "J2".into(),
            make_comp(
                "J2",
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 16 * NM_PER_MM),
                vec![make_pth_pad("1", Pt::new(0, 0), 1_400_000, 800_000, true)],
            ),
        );
        // SIG pads on Bottom near left/right edges (2,10) -> (18,10), with a Top bridge corridor open!
        // Routing straight across Bottom splits the Bottom GND plane horizontally; healing lifts it to Top!
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Bottom,
                Pt::new(2 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 1_600_000, 1_600_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R2".into(),
            make_comp(
                "R2",
                Layer::Bottom,
                Pt::new(18 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 1_600_000, 1_600_000)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("J1", "1"), PadRef::new("J2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let (gnd_comps, gnd_aws) = tracera_drc::net_connected_components(&st, "GND");
        assert_eq!(gnd_comps, 1, "split-plane heal must keep GND connected: {:?}", gnd_aws);
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
        assert_eq!(rep.unrouted_count(), 0, "airwires={:?}", rep.airwires);
    }

    fn base_board_stackup(w_mm: i64, h_mm: i64, stackup: tracera_core::StackupKind) -> BoardState {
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

    #[test]
    fn test_6l_and_8l_routing_and_drc_clean() {
        use tracera_core::StackupKind;

        for stackup in [StackupKind::Jlc06161h3313, StackupKind::Jlc08161h3313] {
            let mut st = base_board_stackup(30, 25, stackup);
            let lc = stackup.layer_count();
            // Place crossing signals + SMD GND pads with inner GND planes (In1 + deepest inner layer)
            let specs = [
                ("U1", Layer::Top, 6, 8),
                ("U2", Layer::Top, 24, 17),
                ("U3", Layer::Top, 6, 17),
                ("U4", Layer::Top, 24, 8),
                ("U5", Layer::Bottom, 15, 6),
                ("U6", Layer::Bottom, 15, 19),
            ];
            for (refdes, side, x, y) in specs {
                Arc::make_mut(&mut st.components).insert(
                    refdes.into(),
                    make_comp(
                        refdes,
                        side,
                        Pt::new(x * NM_PER_MM, y * NM_PER_MM),
                        vec![
                            make_smd_pad("1", Pt::new(-500_000, 0), 500_000, 600_000),
                            make_smd_pad("2", Pt::new(500_000, 0), 500_000, 600_000),
                        ],
                    ),
                );
            }
            for (name, pads) in [
                ("SIG_A", vec![PadRef::new("U1", "1"), PadRef::new("U2", "1")]),
                ("SIG_B", vec![PadRef::new("U3", "1"), PadRef::new("U4", "1")]),
                ("SIG_C", vec![PadRef::new("U5", "1"), PadRef::new("U6", "1")]),
                (
                    "GND",
                    vec![
                        PadRef::new("U1", "2"),
                        PadRef::new("U2", "2"),
                        PadRef::new("U3", "2"),
                        PadRef::new("U4", "2"),
                        PadRef::new("U5", "2"),
                        PadRef::new("U6", "2"),
                    ],
                ),
            ] {
                Arc::make_mut(&mut st.nets).insert(
                    name.into(),
                    Net {
                        name: name.into(),
                        pads,
                        class: NetClass::default(),
                        power_source: false,
                    },
                );
            }
            let deep_plane = if lc >= 8 { Layer::In6 } else { Layer::In4 };
            for layer in [Layer::In1, deep_plane] {
                Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
                    net: "GND".into(),
                    layer,
                    clearance_nm: 150_000,
                    thermal: true,
                    spoke_width_nm: 250_000,
                    bounds: None,
            polygon: Vec::new(),
        });
            }

            let res = autoroute_board(&mut st, RouteConfig::default()).unwrap();
            let rep = tracera_drc::verify_board(&st);
            assert_eq!(
                rep.unrouted_count(),
                0,
                "{:?} unrouted ({}): {:?}",
                stackup,
                res,
                rep.airwires
            );
            assert_eq!(
                rep.erc_count(),
                0,
                "{:?} erc: {:?}",
                stackup,
                rep.erc_errors
            );
            assert_eq!(
                rep.drc_count(),
                0,
                "{:?} drc: {:?}",
                stackup,
                rep.drc_errors
            );
            assert!(
                st.pours
                    .iter()
                    .any(|p| p.layer == deep_plane && !p.shapes.is_empty()),
                "{:?} deep inner plane {:?} should be poured and alive",
                stackup,
                deep_plane
            );
        }
    }

    #[test]
    fn test_router_routes_under_microvia_and_pours_teardrops_filter_by_span() {
        use tracera_core::StackupKind;

        let mut st = base_board_stackup(30, 20, StackupKind::Jlc06161h3313);
        st.teardrops_cfg = Some(TeardropConfig::default());

        // Wall of Top->In1 foreign microvias across x=15mm from y=2mm to y=18mm (spacing 1mm)
        for y_mm in 2..=18 {
            Arc::make_mut(&mut st.vias).push(Via {
                pos: Pt::new(15 * NM_PER_MM, y_mm * NM_PER_MM),
                drill_nm: 100_000,
                outer_dia_nm: 200_000,
                net: "BGA_TOP".into(),
                origin: CopperOrigin::Manual(None),
                tented_top: true,
                tented_bottom: true,
                locked: true,
                start_layer: Layer::Top,
                end_layer: Layer::In1,
                kind: ViaKind::Micro,
                filled_capped: false,
            });
        }
        // Bottom-side pads on opposite sides of the Top->In1 microvia wall at (8,10) and (22,10):
        // Router must route straight underneath the Top->In1 microvias on Bottom with ZERO vias!
        Arc::make_mut(&mut st.components).insert(
            "R1".into(),
            make_comp(
                "R1",
                Layer::Bottom,
                Pt::new(8 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "R2".into(),
            make_comp(
                "R2",
                Layer::Bottom,
                Pt::new(22 * NM_PER_MM, 10 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 600_000, 600_000)],
            ),
        );
        // Same-net GND Top->In1 microvia at (10, 5) — must NOT keep unspanned In4 GND pour alive
        // nor create a phantom teardrop on Bottom!
        Arc::make_mut(&mut st.vias).push(Via {
            pos: Pt::new(10 * NM_PER_MM, 5 * NM_PER_MM),
            drill_nm: 100_000,
            outer_dia_nm: 200_000,
            net: "GND".into(),
            origin: CopperOrigin::Manual(None),
            tented_top: true,
            tented_bottom: true,
            locked: true,
            start_layer: Layer::Top,
            end_layer: Layer::In1,
            kind: ViaKind::Micro,
            filled_capped: false,
        });
        // Add a locked GND Bottom track starting right at (10, 5): must NOT get a phantom teardrop!
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(10 * NM_PER_MM, 5 * NM_PER_MM),
            b: Pt::new(14 * NM_PER_MM, 5 * NM_PER_MM),
            width_nm: 120_000,
            net: "GND".into(),
            origin: CopperOrigin::Manual(None),
            locked: true,
        });
        Arc::make_mut(&mut st.nets).insert(
            "UNDER".into(),
            Net {
                name: "UNDER".into(),
                pads: vec![PadRef::new("R1", "1"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::In4,
            clearance_nm: 150_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: Vec::new(),
        });

        let res = autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "unrouted ({}): {:?}", res, rep.airwires);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
        // Bottom track UNDER must have routed cleanly on Bottom underneath the Top->In1 microvia wall!
        assert!(
            st.tracks
                .iter()
                .any(|t| t.net == "UNDER" && t.layer == Layer::Bottom),
            "expected UNDER track routed cleanly on Bottom under Top->In1 microvia wall"
        );
        // Unspanned Top->In1 GND microvia must NOT create a phantom teardrop on Bottom GND track!
        assert!(
            !st.teardrops
                .iter()
                .any(|td| td.layer == Layer::Bottom && td.net == "GND"),
            "Top->In1 microvia must not emit phantom teardrop on Bottom: {:?}",
            st.teardrops
        );
        // Unspanned Top->In1 GND microvia must NOT keep an isolated In4 GND plane alive!
        assert!(
            st.pours
                .iter()
                .find(|p| p.layer == Layer::In4 && p.net == "GND")
                .is_none_or(|p| p.shapes.is_empty()),
            "Top->In1 microvia must not keep unspanned In4 GND island alive"
        );
    }

    #[test]
    fn test_coupled_diff_pair_usb_90ohm_routes_at_target_pitch_drc_clean() {
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        st.outline = Some(Arc::new(BoardOutline::rect(
            40 * NM_PER_MM,
            25 * NM_PER_MM,
            1_600_000,
            1,
        )));

        // 2-pin USB connector (vertical 1.0 mm pitch) -> 2-pin MCU (vertical 0.8 mm pitch)
        let j1 = make_comp(
            "J1",
            Layer::Top,
            Pt::new(6 * NM_PER_MM, 12 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, -500_000), 600_000, 350_000),
                make_smd_pad("2", Pt::new(0, 500_000), 600_000, 350_000),
            ],
        );
        let u1 = make_comp(
            "U1",
            Layer::Top,
            Pt::new(34 * NM_PER_MM, 12 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, -400_000), 600_000, 350_000),
                make_smd_pad("2", Pt::new(0, 400_000), 600_000, 350_000),
            ],
        );
        Arc::make_mut(&mut st.components).insert("J1".into(), j1);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);

        // Place a Top-layer keepout directly between J1 and U1 so the coupled pair MUST detour
        // around it with 45° mitered bends while maintaining target pitch = w + gap!
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: String::new(),
            shape: KeepoutShape::Rect(RectNm::new(
                18 * NM_PER_MM,
                10 * NM_PER_MM,
                22 * NM_PER_MM,
                14 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Top,
            block_copper: true,
            block_vias: false,
            block_components: false,
            block_pour: true,
            owner_ref: None,
        });

        let usb_class = NetClass {
            width_nm: Some(200_000),
            clearance_nm: Some(150_000),
            priority: 10,
            ..NetClass::default()
        };
        for (net_name, pin) in [("USB_DP", "1"), ("USB_DN", "2")] {
            Arc::make_mut(&mut st.nets).insert(
                net_name.into(),
                Net {
                    name: net_name.into(),
                    pads: vec![PadRef::new("J1", pin), PadRef::new("U1", pin)],
                    class: usb_class.clone(),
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

        let res = autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "unrouted ({}): {:?}", res, rep.airwires);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "coupled USB 90 ohm pair must have 0 DIFF_PAIR_GAP violations: {:?}",
            rep.lint_warnings
        );
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| w.kind == tracera_core::ViolationKind::LintDiffPairSkew),
            "coupled USB 90 ohm pair must have 0 skew violations: {:?}",
            rep.lint_warnings
        );
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| w.kind == tracera_core::ViolationKind::LintAcidTrap),
            "coupled USB 90 ohm pair must have 0 acid traps: {:?}",
            rep.lint_warnings
        );
        // Must have stayed on Top with 0 vias
        assert!(
            st.vias.is_empty(),
            "coupled single-layer pair should use 0 vias, got {:?}",
            st.vias
        );
        // Verify coupled trunk segments actually run at target pitch = 200_000 + 150_000 = 350_000 nm
        let p_segs: Vec<&TrackSegment> = st.tracks.iter().filter(|t| t.net == "USB_DP").collect();
        let n_segs: Vec<&TrackSegment> = st.tracks.iter().filter(|t| t.net == "USB_DN").collect();
        assert!(!p_segs.is_empty() && !n_segs.is_empty());
        let mut coupled_trunk_samples = 0usize;
        for sp in &p_segs {
            let mid = Pt::new((sp.a.x + sp.b.x) / 2, (sp.a.y + sp.b.y) / 2);
            if mid.x < 9 * NM_PER_MM || mid.x > 31 * NM_PER_MM {
                continue;
            }
            let min_edge_gap = n_segs
                .iter()
                .map(|sn| {
                    let cd = isqrt128(point_to_segment_dist_sq(mid, sn.a, sn.b));
                    (cd - sp.width_nm / 2 - sn.width_nm / 2).max(0)
                })
                .min()
                .unwrap();
            assert!(
                (min_edge_gap - 150_000).abs() <= 20_000,
                "expected trunk edge gap ~150um, got {}nm on seg {:?}",
                min_edge_gap,
                sp
            );
            coupled_trunk_samples += 1;
        }
        assert!(
            coupled_trunk_samples >= 2,
            "expected coupled trunk segments around obstacle, got {}",
            coupled_trunk_samples
        );
    }

    #[test]
    fn test_coupled_diff_pair_meander_preserves_gap_and_congested_fallback_clean() {
        // Part A: Meander on a tightly coupled diff pair at gap = min_clearance (150 um)
        // must bump AWAY from the partner net (preserving >= 150 um clearance & 0 DRC errors).
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        st.outline = Some(Arc::new(BoardOutline::rect(
            40 * NM_PER_MM,
            25 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let j1 = make_comp(
            "J1",
            Layer::Top,
            Pt::new(6 * NM_PER_MM, 12 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, -300_000), 400_000, 200_000),
                make_smd_pad("2", Pt::new(0, 300_000), 400_000, 200_000),
            ],
        );
        let u1 = make_comp(
            "U1",
            Layer::Top,
            Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM),
            vec![
                make_smd_pad("1", Pt::new(0, -300_000), 400_000, 200_000),
                make_smd_pad("2", Pt::new(0, 300_000), 400_000, 200_000),
            ],
        );
        Arc::make_mut(&mut st.components).insert("J1".into(), j1);
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        for (net_name, pin) in [("DP", "1"), ("DN", "2")] {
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
            net_p: "DP".into(),
            net_n: "DN".into(),
            max_skew_nm: 300_000,
            gap_nm: Some(150_000),
            impedance_ohm: Some(100),
        });
        // Parallel tightly coupled tracks at exact gap=150um, with DN artificially 1.2 mm longer
        let y_p = 12 * NM_PER_MM - 175_000;
        let y_n = 12 * NM_PER_MM + 175_000;
        *Arc::make_mut(&mut st.tracks) = vec![
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(6 * NM_PER_MM, 12 * NM_PER_MM - 300_000),
                b: Pt::new(6_125_000, y_p),
                width_nm: 200_000,
                net: "DP".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(6_125_000, y_p),
                b: Pt::new(29_875_000, y_p),
                width_nm: 200_000,
                net: "DP".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(29_875_000, y_p),
                b: Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM - 300_000),
                width_nm: 200_000,
                net: "DP".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(6 * NM_PER_MM, 12 * NM_PER_MM + 300_000),
                b: Pt::new(6_125_000, y_n),
                width_nm: 200_000,
                net: "DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(6_125_000, y_n),
                b: Pt::new(26 * NM_PER_MM, y_n),
                width_nm: 200_000,
                net: "DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(26 * NM_PER_MM, y_n),
                b: Pt::new(27 * NM_PER_MM, y_n + 1_000_000),
                width_nm: 200_000,
                net: "DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(27 * NM_PER_MM, y_n + 1_000_000),
                b: Pt::new(29 * NM_PER_MM, y_n + 1_000_000),
                width_nm: 200_000,
                net: "DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(29 * NM_PER_MM, y_n + 1_000_000),
                b: Pt::new(30 * NM_PER_MM, 12 * NM_PER_MM + 300_000),
                width_nm: 200_000,
                net: "DN".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
        ];
        match_diff_pair_lengths(&mut st);
        let rep_m = tracera_drc::verify_board(&st);
        assert_eq!(rep_m.drc_count(), 0, "meander drc={:?}", rep_m.drc_errors);
        assert!(
            !rep_m
                .lint_warnings
                .iter()
                .any(|w| w.kind == tracera_core::ViolationKind::LintDiffPairSkew),
            "expected skew & gap clean after coupled meander: {:?}",
            rep_m.lint_warnings
        );

        // Part B: Congested fallback — Top-layer keepout wall cuts entire board in half,
        // so strict single-layer coupled corridor fails and router cleanly falls back to
        // single-ended A* via Bottom layer with 0 unrouted and 0 DRC errors!
        let mut st_fb = BoardState::new();
        st_fb.rules = Arc::new(DesignRules::jlcpcb_2l());
        st_fb.outline = Some(Arc::new(BoardOutline::rect(
            30 * NM_PER_MM,
            20 * NM_PER_MM,
            1_600_000,
            1,
        )));
        Arc::make_mut(&mut st_fb.components).insert(
            "J1".into(),
            make_comp(
                "J1",
                Layer::Top,
                Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
                vec![
                    make_smd_pad("1", Pt::new(0, -1_000_000), 600_000, 400_000),
                    make_smd_pad("2", Pt::new(0, 1_000_000), 600_000, 400_000),
                ],
            ),
        );
        Arc::make_mut(&mut st_fb.components).insert(
            "U1".into(),
            make_comp(
                "U1",
                Layer::Top,
                Pt::new(25 * NM_PER_MM, 10 * NM_PER_MM),
                vec![
                    make_smd_pad("1", Pt::new(0, -1_000_000), 600_000, 400_000),
                    make_smd_pad("2", Pt::new(0, 1_000_000), 600_000, 400_000),
                ],
            ),
        );
        Arc::make_mut(&mut st_fb.keepouts).push(Keepout {
            label: String::new(),
            shape: KeepoutShape::Rect(RectNm::new(
                14 * NM_PER_MM,
                0,
                16 * NM_PER_MM,
                20 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Top,
            block_copper: true,
            block_vias: true,
            block_components: false,
            block_pour: true,
            owner_ref: None,
        });
        for (net_name, pin) in [("CAN_H", "1"), ("CAN_L", "2")] {
            Arc::make_mut(&mut st_fb.nets).insert(
                net_name.into(),
                Net {
                    name: net_name.into(),
                    pads: vec![PadRef::new("J1", pin), PadRef::new("U1", pin)],
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        }
        Arc::make_mut(&mut st_fb.diff_pairs).push(DiffPair {
            net_p: "CAN_H".into(),
            net_n: "CAN_L".into(),
            max_skew_nm: 2_000_000,
            gap_nm: Some(150_000),
            impedance_ohm: Some(120),
        });
        let res_fb = autoroute_board(&mut st_fb, RouteConfig::default()).unwrap();
        let rep_fb = tracera_drc::verify_board(&st_fb);
        assert_eq!(
            rep_fb.unrouted_count(),
            0,
            "congested fallback must still route 100% ({}): {:?}",
            res_fb,
            rep_fb.airwires
        );
        let non_gap_drc: Vec<_> = rep_fb
            .drc_errors
            .iter()
            .filter(|v| v.plugin_code.as_deref() != Some("DIFF_PAIR_GAP"))
            .collect();
        assert!(
            non_gap_drc.is_empty(),
            "congested fallback must have 0 physical DRC errors: {:?}",
            non_gap_drc
        );
        assert!(
            rep_fb
                .drc_errors
                .iter()
                .any(|v| v.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "uncoupled fallback on explicit diff_pair must flag DIFF_PAIR_GAP error: {:?}",
            rep_fb.drc_errors
        );
    }

    #[test]
    fn test_bga_08mm_inner_ball_dogbone_plane_via_escape() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            30 * NM_PER_MM,
            30 * NM_PER_MM,
            0,
            6,
        )));
        st.rules = Arc::new(DesignRules::jlcpcb_6l());
        // 6x6 0.8mm pitch BGA centered at (15mm, 15mm); 0.40mm pads -> 0.125mm grid cannot hit
        // the exact 45-deg dogbone pocket (+/-0.4mm, +/-0.4mm) with 0.40mm via + 0.10mm clearance.
        let mut pads = Vec::new();
        for r in 0..6_i64 {
            for c in 0..6_i64 {
                let id = format!("{}{}", (b'A' + r as u8) as char, c + 1);
                let px = (c * 2 - 5) * 400_000;
                let py = (5 - r * 2) * 400_000;
                let mut p = make_smd_pad(&id, Pt::new(px, py), 400_000, 400_000);
                p.shape = PadShape::Circle;
                p.fine_pitch = true;
                pads.push(p);
            }
        }
        Arc::make_mut(&mut st.components).insert(
            "U1".into(),
            make_comp(
                "U1",
                Layer::Top,
                Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM),
                pads,
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "C1".into(),
            make_comp(
                "C1",
                Layer::Top,
                Pt::new(6 * NM_PER_MM, 15 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![
                    PadRef::new("U1", "C3"),
                    PadRef::new("U1", "D4"),
                    PadRef::new("C1", "1"),
                ],
                class: NetClass {
                    width_nm: Some(400_000),
                    ..Default::default()
                },
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::In1,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: Vec::new(),
        });
        let res = autoroute_board(
            &mut st,
            RouteConfig {
                grid_nm: 125_000,
                ripup: 10,
                via_cost: 8.0,
                ..Default::default()
            },
        )
        .unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "BGA inner ball plane-via must escape ({res}): {:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "BGA dogbone drc={:?}", rep.drc_errors);
    }

    #[test]
    fn test_v23_4l_dual_gnd_pour_uses_bottom_signal_layer_cleanly() {
        // 4L board with In1=GND, In2=3V3 AND Bottom=GND must route crossing nets on Bottom
        // cleanly without exhausting pops (Bottom is backed by In1=GND -> 1x secondary signal layer).
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            30 * NM_PER_MM,
            24 * NM_PER_MM,
            0,
            4,
        )));
        st.rules = Arc::new(DesignRules::jlcpcb_4l());
        let mk_pads = || -> Vec<Pad> {
            let mut ps = Vec::new();
            for i in 0..4_i64 {
                let mut p = make_smd_pad(
                    &(i + 1).to_string(),
                    Pt::new(-1_500_000, (i * 2 - 3) * 250_000),
                    600_000,
                    250_000,
                );
                p.fine_pitch = true;
                ps.push(p);
            }
            ps.push(make_smd_pad("5", Pt::new(1_500_000, 0), 600_000, 400_000));
            ps.push(make_smd_pad("epad", Pt::new(0, 0), 1_400_000, 1_400_000));
            ps
        };
        Arc::make_mut(&mut st.components).insert(
            "U1".into(),
            make_comp("U1", Layer::Top, Pt::new(10 * NM_PER_MM, 12 * NM_PER_MM), mk_pads()),
        );
        Arc::make_mut(&mut st.components).insert(
            "U2".into(),
            make_comp("U2", Layer::Top, Pt::new(20 * NM_PER_MM, 12 * NM_PER_MM), mk_pads()),
        );
        for (i, name) in ["S1", "S2", "S3", "S4"].iter().enumerate() {
            let p1 = (i + 1).to_string();
            let p2 = (4 - i).to_string();
            Arc::make_mut(&mut st.nets).insert(
                (*name).into(),
                Net {
                    name: (*name).into(),
                    pads: vec![PadRef::new("U1", &p1), PadRef::new("U2", &p2)],
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        }
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("U1", "epad"), PadRef::new("U2", "epad")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "3V3".into(),
            Net {
                name: "3V3".into(),
                pads: vec![PadRef::new("U1", "5"), PadRef::new("U2", "5")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        for (net, layer) in [("GND", Layer::In1), ("3V3", Layer::In2), ("GND", Layer::Bottom)] {
            Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
                net: net.into(),
                layer,
                clearance_nm: 250_000,
                thermal: true,
                spoke_width_nm: 250_000,
                bounds: None,
            polygon: Vec::new(),
        });
        }
        let res = autoroute_board(
            &mut st,
            RouteConfig {
                grid_nm: 125_000,
                ripup: 15,
                via_cost: 8.0,
                ..Default::default()
            },
        )
        .unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "4L dual-GND must route cleanly ({res}): {:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "DRC={:?}", rep.drc_errors);
    }

    #[test]
    fn test_v23_bga_64ball_inner_signal_dogbone_and_power_via_sharing() {
        // 8x8 64-ball 0.8mm BGA on 8L board:
        // - 2x2 inner power/GND ball cluster (D4/D5/E4/E5) shares dogbone plane vias
        // - inner-ring signal balls (C3, F6) escape via off-grid 45-deg dogbone signal vias
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            36 * NM_PER_MM,
            36 * NM_PER_MM,
            0,
            8,
        )));
        st.rules = Arc::new(DesignRules::jlcpcb_8l());
        let rows = ['A', 'B', 'C', 'D', 'E', 'F', 'G', 'H'];
        let mut pads = Vec::new();
        for (r, &ch) in rows.iter().enumerate() {
            for c in 0..8_i64 {
                let id = format!("{}{}", ch, c + 1);
                let px = (c * 2 - 7) * 400_000;
                let py = (7 - (r as i64) * 2) * 400_000;
                let mut p = make_smd_pad(&id, Pt::new(px, py), 400_000, 400_000);
                p.shape = PadShape::Circle;
                p.fine_pitch = true;
                pads.push(p);
            }
        }
        Arc::make_mut(&mut st.components).insert(
            "U1".into(),
            make_comp("U1", Layer::Top, Pt::new(18 * NM_PER_MM, 18 * NM_PER_MM), pads),
        );
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            make_comp(
                "J1",
                Layer::Top,
                Pt::new(6 * NM_PER_MM, 18 * NM_PER_MM),
                vec![
                    make_smd_pad("1", Pt::new(0, 1_500_000), 800_000, 800_000),
                    make_smd_pad("2", Pt::new(0, 0), 800_000, 800_000),
                    make_smd_pad("3", Pt::new(0, -1_500_000), 800_000, 800_000),
                ],
            ),
        );
        Arc::make_mut(&mut st.components).insert(
            "J2".into(),
            make_comp(
                "J2",
                Layer::Top,
                Pt::new(30 * NM_PER_MM, 18 * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), 800_000, 800_000)],
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![
                    PadRef::new("U1", "D4"),
                    PadRef::new("U1", "D5"),
                    PadRef::new("U1", "E4"),
                    PadRef::new("U1", "E5"),
                    PadRef::new("J1", "2"),
                ],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "3V3".into(),
            Net {
                name: "3V3".into(),
                pads: vec![
                    PadRef::new("U1", "C4"),
                    PadRef::new("U1", "C5"),
                    PadRef::new("U1", "F4"),
                    PadRef::new("J1", "1"),
                ],
                class: NetClass::default(),
                power_source: true,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "SIG_INNER_1".into(),
            Net {
                name: "SIG_INNER_1".into(),
                pads: vec![PadRef::new("U1", "C3"), PadRef::new("J1", "3")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "SIG_INNER_2".into(),
            Net {
                name: "SIG_INNER_2".into(),
                pads: vec![PadRef::new("U1", "F6"), PadRef::new("J2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        for (net, layer) in [("GND", Layer::In1), ("3V3", Layer::In2), ("GND", Layer::In5)] {
            Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
                net: net.into(),
                layer,
                clearance_nm: 250_000,
                thermal: true,
                spoke_width_nm: 250_000,
                bounds: None,
            polygon: Vec::new(),
        });
        }
        let res = autoroute_board(
            &mut st,
            RouteConfig {
                grid_nm: 125_000,
                ripup: 15,
                via_cost: 8.0,
                ..Default::default()
            },
        )
        .unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "64-ball BGA inner signals+power must route ({res}): {:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "DRC={:?}", rep.drc_errors);
    }

    #[test]
    fn test_v24_bga_100ball_pofv_inner_ring_and_boxed_gnd_escape() {
        // 10x10 100-ball 0.8mm BGA on 8L with 3rd/4th/5th-ring signals + boxed-in GND ball surrounded
        // by 4 foreign diagonal vias: POFV via-in-pad fallback must escape with 0 unrouted & 0 DRC!
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_8l());
        let mut out = BoardOutline::rect(52_000_000, 38_000_000, 1_600_000, 1);
        out.layer_count = 8;
        st.outline = Some(Arc::new(out));
        const ROWS: [&str; 10] = ["A", "B", "C", "D", "E", "F", "G", "H", "J", "K"];
        let mut bga_pads = Vec::with_capacity(100);
        for (r, rname) in ROWS.iter().enumerate() {
            for c in 0..10usize {
                let x = (c as i64 * 800_000) - 3_600_000;
                let y = 3_600_000 - (r as i64 * 800_000);
                let p = make_smd_pad(&format!("{}{}", rname, c + 1), Pt::new(x, y), 360_000, 360_000);
                // Real 0.8mm BGA pads have fine_pitch=false (parametric.rs); POFV & dogbone MUST still activate!
                bga_pads.push(p);
            }
        }
        let u1 = make_comp("U1", Layer::Top, Pt::new(26_000_000, 19_000_000), bga_pads);
        let j1 = make_comp(
            "J1",
            Layer::Top,
            Pt::new(6_000_000, 19_000_000),
            (1..=6)
                .map(|i| make_smd_pad(&i.to_string(), Pt::new(0, (i as i64 - 3) * 2_000_000), 1_000_000, 1_000_000))
                .collect(),
        );
        let j2 = make_comp(
            "J2",
            Layer::Top,
            Pt::new(46_000_000, 19_000_000),
            (1..=6)
                .map(|i| make_smd_pad(&i.to_string(), Pt::new(0, (i as i64 - 3) * 2_000_000), 1_000_000, 1_000_000))
                .collect(),
        );
        for c in [u1, j1, j2] {
            Arc::make_mut(&mut st.components).insert(c.refdes.clone(), c);
        }
        // Box in U1.E5 (center ball at 25.6, 19.4) on all 4 diagonals with locked foreign 3V3 vias!
        for &(dx, dy) in &[(400_000, 400_000), (-400_000, 400_000), (400_000, -400_000), (-400_000, -400_000)] {
            let mut v = Via::through(
                Pt::new(25_600_000 + dx, 19_400_000 + dy),
                200_000,
                400_000,
                "3V3".into(),
                CopperOrigin::Manual(None),
            );
            v.locked = true;
            Arc::make_mut(&mut st.vias).push(v);
        }
        for (net, pads, pwr) in [
            ("GND", vec![PadRef::new("U1", "E5"), PadRef::new("U1", "F6"), PadRef::new("J1", "1"), PadRef::new("J2", "1")], false),
            ("3V3", vec![PadRef::new("U1", "D5"), PadRef::new("U1", "E6"), PadRef::new("J1", "2"), PadRef::new("J2", "2")], true),
            ("QSPI_CLK", vec![PadRef::new("U1", "D4"), PadRef::new("J1", "3")], false),
            ("QSPI_IO0", vec![PadRef::new("U1", "E4"), PadRef::new("J1", "4")], false),
            ("QSPI_IO1", vec![PadRef::new("U1", "F4"), PadRef::new("J1", "5")], false),
            ("QSPI_IO2", vec![PadRef::new("U1", "F5"), PadRef::new("J2", "3")], false),
            ("QSPI_IO3", vec![PadRef::new("U1", "D6"), PadRef::new("J2", "4")], false),
            ("SIG_DEEP", vec![PadRef::new("U1", "E7"), PadRef::new("J2", "5")], false),
        ] {
            Arc::make_mut(&mut st.nets).insert(
                net.into(),
                Net { name: net.into(), pads, class: NetClass::default(), power_source: pwr },
            );
        }
        for (net, layer) in [("GND", Layer::In1), ("3V3", Layer::In2), ("GND", Layer::In5), ("GND", Layer::In6)] {
            Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
                net: net.into(),
                layer,
                clearance_nm: 120_000,
                thermal: true,
                spoke_width_nm: 200_000,
                bounds: None,
            polygon: Vec::new(),
        });
        }
        let res = autoroute_board(
            &mut st,
            RouteConfig { grid_nm: 125_000, ripup: 20, via_cost: 8.0, ..Default::default() },
        )
        .unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "100-ball BGA POFV + inner-ring signals must route ({res}): {:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "DRC={:?}", rep.drc_errors);
        assert!(st.vias.iter().any(|v| v.filled_capped && v.net == "GND"), "boxed-in GND ball should drop a POFV via-in-pad");
    }

    #[test]
    fn test_single_ended_90deg_corner_chamfered_to_45deg() {
        let mut st = BoardState::new();
        st.rules = Arc::new(DesignRules::jlcpcb_2l());
        st.outline = Some(Arc::new(BoardOutline::rect(40_000_000, 30_000_000, 1_600_000, 1)));
        let r1 = make_comp(
            "R1",
            Layer::Top,
            Pt::new(8_000_000, 8_000_000),
            vec![
                make_smd_pad("1", Pt::new(-950_000, 0), 1_000_000, 1_400_000),
                make_smd_pad("2", Pt::new(950_000, 0), 1_000_000, 1_400_000),
            ],
        );
        let r2 = make_comp(
            "R2",
            Layer::Top,
            Pt::new(32_000_000, 22_000_000),
            vec![
                make_smd_pad("1", Pt::new(-950_000, 0), 1_000_000, 1_400_000),
                make_smd_pad("2", Pt::new(950_000, 0), 1_000_000, 1_400_000),
            ],
        );
        let blk = make_comp(
            "R3",
            Layer::Top,
            Pt::new(20_000_000, 15_000_000),
            vec![
                make_smd_pad("1", Pt::new(-1_500_000, 0), 1_200_000, 1_800_000),
                make_smd_pad("2", Pt::new(1_500_000, 0), 1_200_000, 1_800_000),
            ],
        );
        for c in [r1, r2, blk] {
            Arc::make_mut(&mut st.components).insert(c.refdes.clone(), c);
        }
        Arc::make_mut(&mut st.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("R1", "2"), PadRef::new("R2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        autoroute_board(&mut st, RouteConfig { grid_nm: 250_000, ripup: 10, ..Default::default() })
            .unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0);
        assert_eq!(rep.drc_count(), 0);
        // Verify zero 90° bends remain between consecutive same-layer segments on SIG
        let sig_segs: Vec<&TrackSegment> = st.tracks.iter().filter(|t| t.net == "SIG").collect();
        for i in 0..sig_segs.len() {
            for j in (i + 1)..sig_segs.len() {
                let (a, b) = (sig_segs[i], sig_segs[j]);
                if a.layer != b.layer {
                    continue;
                }
                let (va, vb) = if a.b == b.a {
                    (a.a.sub(a.b), b.b.sub(b.a))
                } else if a.a == b.b {
                    (a.b.sub(a.a), b.a.sub(b.b))
                } else if a.a == b.a {
                    (a.b.sub(a.a), b.b.sub(b.a))
                } else if a.b == b.b {
                    (a.a.sub(a.b), b.a.sub(b.b))
                } else {
                    continue;
                };
                assert_ne!(
                    dot128(va.x, va.y, vb.x, vb.y),
                    0,
                    "90 deg bend found on SIG between {:?}->{:?} and {:?}->{:?}",
                    a.a,
                    a.b,
                    b.a,
                    b.b
                );
            }
        }
    }

    fn s1_net(st: &mut BoardState, name: &str, pads: &[(&str, &str)], current_ma: Option<i64>) {
        Arc::make_mut(&mut st.nets).insert(
            name.into(),
            Net {
                name: name.into(),
                pads: pads.iter().map(|(r, p)| PadRef::new(*r, *p)).collect(),
                class: NetClass {
                    current_ma,
                    ..NetClass::default()
                },
                power_source: false,
            },
        );
    }

    fn s1_comp(st: &mut BoardState, r: &str, side: Layer, x_mm: i64, y_mm: i64, w: i64) {
        Arc::make_mut(&mut st.components).insert(
            r.into(),
            make_comp(
                r,
                side,
                Pt::new(x_mm * NM_PER_MM, y_mm * NM_PER_MM),
                vec![make_smd_pad("1", Pt::new(0, 0), w, w)],
            ),
        );
    }

    #[test]
    fn test_high_current_layer_hop_gets_drc_clean_via_cluster() {
        // (current, via drill, want): N = ceil(I / via_rating_ma(drill)).clamp(2, 6)
        for (ma, drill, want) in [
            (4_000i64, 300_000i64, 6usize),
            (1_000, 300_000, 1),
            (2_000, 200_000, 5),
        ] {
            let mut st = base_board(30, 20);
            if drill != 300_000 {
                let r = Arc::make_mut(&mut st.rules);
                (r.min_via_drill_nm, r.min_via_od_nm) = (drill, drill + 250_000);
                r.min_via_annular_nm = 100_000;
            }
            s1_comp(&mut st, "R1", Layer::Top, 6, 10, 2_000_000);
            s1_comp(&mut st, "R2", Layer::Bottom, 24, 10, 2_000_000);
            s1_net(&mut st, "PWR", &[("R1", "1"), ("R2", "1")], Some(ma));
            // Via ban around R2 forces a mid-route Top -> Bottom hop (no via-in-pad)
            Arc::make_mut(&mut st.keepouts).push(Keepout {
                label: "VIA_BAN".into(),
                shape: KeepoutShape::Rect(RectNm::new(
                    20 * NM_PER_MM,
                    5 * NM_PER_MM,
                    28 * NM_PER_MM,
                    15 * NM_PER_MM,
                )),
                layers: KeepoutLayers::Both,
                block_copper: false,
                block_vias: true,
                block_components: false,
            block_pour: false,
            owner_ref: None,
        });
            autoroute_board(&mut st, RouteConfig::default()).unwrap();
            let n = st.vias.iter().filter(|v| v.net == "PWR").count();
            assert_eq!(
                n, want,
                "{} mA @ {} nm drill: vias in open space",
                ma, drill
            );
            assert!(st.vias.iter().all(|v| v.drill_nm == drill));
            let rep = tracera_drc::verify_board(&st);
            assert_eq!(rep.unrouted_count(), 0, "{:?}", rep.airwires);
            assert_eq!(rep.drc_count(), 0, "{:?}", rep.drc_errors);
            // Every cluster via is wired to copper on BOTH layers
            for v in st.vias.iter() {
                for l in [Layer::Top, Layer::Bottom] {
                    assert!(st.tracks.iter().any(|t| t.layer == l
                        && point_to_segment_dist_sq(v.pos, t.a, t.b)
                            <= ((t.width_nm / 2) as i128).pow(2)));
                }
            }
        }
    }

    fn s1_ctx<'a>(
        outline: &'a BoardOutline,
        empty_obs: &'a [StaticObs],
        hash: &'a SpatialHash,
        drills: &'a [StaticDrill],
        kos: &'a [Keepout],
    ) -> RouteCtx<'a> {
        RouteCtx {
            net: "SIG",
            net_id: 1,
            full_w: 250_000,
            neck_w: 250_000,
            layer_widths: [250_000; 8],
            clr: 200_000,
            v_drill: 300_000,
            v_od: 600_000,
            is_high_current: false,
            fine_pads: &[],
            via_cost: 80,
            layer_mult: [1; 8],
            edge_clear: 300_000,
            min_pth_to_copper: 250_000,
            min_drill_diff: 500_000,
            min_drill_same: 250_000,
            min_microvia_drill_to_drill: 200_000,
            allow_stacked_microvias: false,
            max_static_extra_clear: 0,
            max_static_drill_r: 0,
            board_bb: outline.bbox(),
            is_simple_rect: true,
            outline,
            static_obs: empty_obs,
            static_hash: hash,
            static_drills: drills,
            drill_hash: hash,
            via_keepouts: kos,
        }
    }

    #[test]
    fn test_ping_pong_via_pair_pruned_on_2l_drc_clean() {
        let mut st = base_board(30, 20);
        s1_comp(&mut st, "R1", Layer::Top, 5, 10, 800_000);
        s1_comp(&mut st, "R2", Layer::Top, 25, 10, 800_000);
        s1_net(&mut st, "SIG", &[("R1", "1"), ("R2", "1")], None);
        let terms: Vec<PadTerminal> = ["R1", "R2"]
            .iter()
            .map(|r| {
                let c = &st.components[*r];
                PadTerminal {
                    pos: c.pos,
                    rect: c.pad_world_oriented(&c.pads[0]),
                    layer_mask: 0b01,
                    fine_pitch: false,
                    thermal_relief: true,
                    pad_w: 800_000,
                    pad_h: 800_000,
                    out_dir: Pt::new(0, 0),
                    out_half: 0,
                    comp_id: u32::MAX,
                }
            })
            .collect();
        let outline = st.outline.clone().unwrap();
        let bb = outline.bbox();
        let grid = RouteGrid::new(bb, 250_000, 2);
        let (obs, drills, kos) = (Vec::new(), Vec::new(), Vec::new());
        let hash = SpatialHash::new(bb, 2_000_000);
        let ctx = s1_ctx(&outline, &obs, &hash, &drills, &kos);
        let mm = |x: i64, y: i64| Pt::new(x * NM_PER_MM, y * NM_PER_MM);
        let seg = |l: Layer, a: Pt, b: Pt| TrackSegment {
            layer: l,
            a,
            b,
            width_nm: 250_000,
            net: "SIG".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        };
        let mk = || {
            (
                vec![
                    seg(Layer::Top, mm(5, 10), mm(10, 10)),
                    seg(Layer::Bottom, mm(10, 10), mm(15, 10)),
                    seg(Layer::Bottom, mm(15, 10), mm(20, 10)),
                    seg(Layer::Top, mm(20, 10), mm(25, 10)),
                ],
                vec![
                    Via::through(
                        mm(10, 10),
                        300_000,
                        600_000,
                        "SIG".into(),
                        CopperOrigin::Auto,
                    ),
                    Via::through(
                        mm(20, 10),
                        300_000,
                        600_000,
                        "SIG".into(),
                        CopperOrigin::Auto,
                    ),
                ],
            )
        };
        let mut scratch = Scratch::new();

        // Blocked: a foreign Top track crossing x = 15 mm keeps the hop
        let mut dg = DynSegGrid::new(bb, 2);
        let blk = seg(Layer::Top, mm(15, 6), mm(15, 14));
        dg.push(dyn_seg_of(&blk, 2, 200_000));
        let (mut t0, mut v0) = mk();
        let n = prune_ping_pong_vias(
            &grid,
            &ctx,
            &mut t0,
            &mut v0,
            &terms,
            &mut dg,
            &[],
            &mut scratch,
        );
        assert_eq!((n, v0.len()), (0, 2));

        // Free: both vias removed, all copper on Top, connected & DRC clean
        let mut dg = DynSegGrid::new(bb, 2);
        let (mut t1, mut v1) = mk();
        let n = prune_ping_pong_vias(
            &grid,
            &ctx,
            &mut t1,
            &mut v1,
            &terms,
            &mut dg,
            &[],
            &mut scratch,
        );
        assert_eq!((n, v1.len()), (2, 0));
        assert!(t1.iter().all(|t| t.layer == Layer::Top));
        *Arc::make_mut(&mut st.tracks) = merge_collinear_segments(t1);
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "{:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "{:?}", rep.drc_errors);
    }

    #[test]
    fn test_clk_layer_hop_gets_connected_gnd_return_via() {
        let mut st = base_board(30, 20);
        s1_comp(&mut st, "R1", Layer::Top, 6, 10, 800_000);
        s1_comp(&mut st, "R2", Layer::Bottom, 24, 10, 800_000);
        s1_comp(&mut st, "R3", Layer::Top, 4, 4, 1_000_000);
        s1_comp(&mut st, "R4", Layer::Bottom, 26, 16, 1_000_000);
        s1_net(&mut st, "CLK_MAIN", &[("R1", "1"), ("R2", "1")], None);
        s1_net(&mut st, "GND", &[("R3", "1"), ("R4", "1")], None);
        for layer in [Layer::Top, Layer::Bottom] {
            Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
                net: "GND".into(),
                layer,
                clearance_nm: 250_000,
                thermal: true,
                spoke_width_nm: 300_000,
                bounds: None,
            polygon: Vec::new(),
        });
        }
        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let sig: Vec<Pt> = st
            .vias
            .iter()
            .filter(|v| v.net == "CLK_MAIN")
            .map(|v| v.pos)
            .collect();
        assert!(!sig.is_empty(), "CLK must change layers");
        for sp in &sig {
            let rv = st
                .vias
                .iter()
                .find(|v| v.net == "GND" && dist_sq128(v.pos, *sp) <= 1_500_000_i128.pow(2))
                .expect("GND return via within 1.5 mm");
            for l in [Layer::Top, Layer::Bottom] {
                assert!(st.pours.iter().any(|p| p.net == "GND"
                    && p.layer == l
                    && p.shapes.iter().any(|s| point_in_polygon(rv.pos, &s.outer))));
            }
        }
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "{:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "{:?}", rep.drc_errors);
    }

    #[test]
    fn test_sensitive_fb_route_avoids_hugging_noisy_sw_track() {
        let hug_len = |victim: &str| -> i64 {
            let mut st = base_board(30, 20);
            s1_comp(&mut st, "R1", Layer::Top, 5, 10, 800_000);
            s1_comp(&mut st, "R2", Layer::Top, 25, 10, 800_000);
            s1_comp(&mut st, "L1", Layer::Top, 8, 12, 800_000);
            s1_comp(&mut st, "Q1", Layer::Top, 22, 12, 800_000);
            s1_net(&mut st, victim, &[("R1", "1"), ("R2", "1")], None);
            s1_net(&mut st, "SW", &[("L1", "1"), ("Q1", "1")], None);
            let sw = |a: Pt, b: Pt| TrackSegment {
                layer: Layer::Top,
                a,
                b,
                width_nm: 250_000,
                net: "SW".into(),
                origin: CopperOrigin::Manual(None),
                locked: true,
            };
            let (p3, p4) = (
                Pt::new(8_000_000, 12_000_000),
                Pt::new(22_000_000, 12_000_000),
            );
            let (q3, q4) = (
                Pt::new(9_300_000, 10_700_000),
                Pt::new(20_700_000, 10_700_000),
            );
            Arc::make_mut(&mut st.tracks).extend([sw(p3, q3), sw(q3, q4), sw(q4, p4)]);
            let mut cfg = RouteConfig::default();
            cfg.nets = Some(vec![victim.into()]);
            autoroute_board(&mut st, cfg).unwrap();
            let rep = tracera_drc::verify_board(&st);
            assert_eq!(rep.unrouted_count(), 0, "{:?}", rep.airwires);
            assert_eq!(rep.drc_count(), 0, "{:?}", rep.drc_errors);
            // Victim length running within 3x width edge gap of the SW trunk
            let mut hug = 0i64;
            for t in st
                .tracks
                .iter()
                .filter(|t| t.net == victim && t.layer == Layer::Top)
            {
                let lim = (t.width_nm / 2 + 125_000 + 3 * t.width_nm) as i128;
                let n = (isqrt128(dist_sq128(t.a, t.b)) / 50_000).max(1);
                for k in 0..n {
                    let p = Pt::new(
                        t.a.x + (t.b.x - t.a.x) * k / n,
                        t.a.y + (t.b.y - t.a.y) * k / n,
                    );
                    if point_to_segment_dist_sq(p, q3, q4) < lim * lim {
                        hug += isqrt128(dist_sq128(t.a, t.b)) / n;
                    }
                }
            }
            hug
        };
        let neutral = hug_len("SIG");
        let sensitive = hug_len("FB");
        assert!(
            neutral > 5_000_000,
            "baseline must hug the SW trunk ({} nm)",
            neutral
        );
        assert!(
            sensitive * 2 < neutral,
            "FB hug {} nm vs neutral {} nm",
            sensitive,
            neutral
        );
    }

    #[test]
    fn test_cluster_vias_matches_via_ampacity_rating() {
        assert_eq!(cluster_vias(1_500, 300_000), 3);
        assert_eq!(cluster_vias(4_000, 300_000), 6);
        assert_eq!(cluster_vias(2_000, 200_000), 5); // ex07 VIN_24V on 0.2 mm drill
        assert_eq!(cluster_vias(3_000, 200_000), 7); // 3A on 0.2 mm drill (> old cap 6)
        assert_eq!(cluster_vias(1_500, 600_000), 2);
        assert_eq!(cluster_vias(20_000, 200_000), 16);
    }

    #[test]
    fn test_net_couple_class_needs_switching_element() {
        let mut st = base_board(30, 20);
        for r in ["R1", "L1", "Q1", "U1"] {
            s1_comp(&mut st, r, Layer::Top, 5, 5, 500_000);
        }
        Arc::make_mut(&mut st.components)
            .get_mut("U1")
            .unwrap()
            .pin_aliases
            .insert("sw".into(), vec!["1".into()]);
        let mut cls = |name: &str, pad: &str, ma: Option<i64>| {
            s1_net(&mut st, name, &[(pad, "1")], ma);
            net_couple_class(&st, &st.nets[name])
        };
        assert_eq!(cls("SW1", "R1", None), 0, "button net is not noisy");
        assert_eq!(cls("SW", "L1", None), 2);
        assert_eq!(cls("LX", "U1", None), 2, "IC pin aliased SW");
        assert_eq!(cls("VIN", "Q1", Some(2_000)), 2);
        assert_eq!(
            cls("VIN", "R1", Some(2_000)),
            0,
            "high current alone is not noisy"
        );
        assert_eq!(cls("PWM_A", "R1", None), 2);
        assert_eq!(cls("GATE_H", "R1", None), 2);
        assert_eq!(cls("FB", "R1", None), 1);
        assert_eq!(
            cls("ADC_SCK", "R1", None),
            0,
            "digital bus is not sensitive"
        );
        assert_eq!(cls("ADC_CS", "R1", None), 0);
        assert_eq!(cls("ADC_IN", "R1", None), 1);
        assert_eq!(cls("XTAL_CLK", "R1", None), 1);
        assert_eq!(cls("ISENSE_P", "R1", None), 1);
        assert_eq!(cls("ISENSE_P", "Q1", Some(3_000)), 2);
    }

    #[test]
    fn test_coupling_penalty_once_per_cell_and_exact_restore() {
        let st = base_board(30, 20);
        let outline = st.outline.clone().unwrap();
        let bb = outline.bbox();
        let (obs, drills, kos) = (Vec::new(), Vec::new(), Vec::new());
        let hash = SpatialHash::new(bb, 2_000_000);
        let ctx = s1_ctx(&outline, &obs, &hash, &drills, &kos);
        let mm = |x: i64, y: i64| Pt::new(x * NM_PER_MM, y * NM_PER_MM);
        let mut dyn_grid = DynSegGrid::new(bb, 2);
        // Three overlapping noisy (net 2) segments along the failing net's corridor
        for dy in 0..3 {
            let s = TrackSegment {
                layer: Layer::Top,
                a: mm(8, 10),
                b: Pt::new(22 * NM_PER_MM, 10 * NM_PER_MM + dy * 100_000),
                width_nm: 250_000,
                net: "SW".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            };
            dyn_grid.push(dyn_seg_of(&s, 2, 200_000));
        }
        let couple = [(1u16, 1u8), (2, 2)];
        let mut grid = RouteGrid::new(bb, 250_000, 2);
        let mut cells = Vec::new();
        stamp_coupling_penalty(&mut grid, &ctx, &dyn_grid, &couple, &mut cells);
        assert!(!cells.is_empty());
        assert_eq!(grid.history.iter().flatten().max(), Some(&COUPLE_PEN));

        // A failing net bumps clamped corridor history mid-route: result must equal penalty-off
        let terms: Vec<PadTerminal> = [mm(5, 10), mm(25, 10)]
            .iter()
            .map(|&pos| PadTerminal {
                pos,
                rect: OrientedRoundRect::new(pos, 800_000, 800_000, 0, 0),
                layer_mask: 0b01,
                fine_pitch: false,
                thermal_relief: true,
                pad_w: 800_000,
                pad_h: 800_000,
                out_dir: Pt::new(0, 0),
                out_half: 0,
                comp_id: u32::MAX,
            })
            .collect();
        let run = |cp: &[(u16, u8)]| {
            let mut g = RouteGrid::new(bb, 250_000, 2);
            for h in g.history.iter_mut() {
                h.fill(1_495);
            }
            let mut pops = 0usize;
            let r = route_single_net(
                &mut g,
                &ctx,
                &terms,
                0,
                None,
                &[],
                &[],
                &[],
                &dyn_grid,
                &[],
                &mut Scratch::new(),
                &mut pops,
                1,
                0,
                false,
                0,
                cp,
            );
            assert_eq!(r.2, 1, "pop limit 0 must fail the net");
            g.history
        };
        assert_eq!(run(&couple), run(&[]));
    }

    #[test]
    fn test_high_current_power_net_never_necks_to_min_trace_near_fine_pitch() {
        let mut st = base_board(30, 20);
        // Place a fine-pitch component (0.5 mm pitch SMD pads) right in the middle of the board
        let mut qfn_pads = Vec::new();
        for i in 0..8 {
            qfn_pads.push(Pad {
                id: format!("{}", i + 1),
                pos: Pt::new((i as i64 - 4) * 500_000, 0),
                size: (250_000, 700_000),
                rot_mdeg: 0,
                shape: PadShape::Rect,
                hole_type: HoleType::None,
                drill_nm: 0,
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: Vec::new(),
                pin_type: PinType::Passive,
                thermal_relief: false,
                fine_pitch: true,
            });
        }
        let u1 = Component {
            refdes: "U1".into(),
            footprint_name: "QFN_FINE".into(),
            value: "IC".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            rot_mdeg: 0,
            locked: true,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: Some(900_000),
            model3d: None,
            pads: qfn_pads,
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            courtyard: RectNm::new(-2_500_000, -1_000_000, 2_500_000, 1_000_000),
            courtyard_extra: Vec::new(),
            body: RectNm::new(-2_000_000, -800_000, 2_000_000, 800_000),
            thermal_vias: Vec::new(),
            silk: Vec::new(),
        };
        Arc::make_mut(&mut st.components).insert("U1".into(), u1);
        // High-current 3 A (width = 1.05 mm) power pads bracketing U1 closely (within 1.2 mm!)
        s1_comp(&mut st, "P1", Layer::Top, 11, 10, 1_200_000);
        s1_comp(&mut st, "P2", Layer::Top, 19, 10, 1_200_000);
        let pwr = Net {
            name: "VBAT".into(),
            pads: vec![
                tracera_core::PadRef::new("P1", "1"),
                tracera_core::PadRef::new("P2", "1"),
            ],
            class: NetClass {
                width_nm: Some(1_050_000),
                clearance_nm: None,
                via_drill_nm: None,
                via_od_nm: None,
                priority: 10,
                current_ma: Some(3_000),
                voltage_mv: Some(4_200),
                voltage_coated_warn_v: None,
            },
            power_source: true,
        };
        Arc::make_mut(&mut st.nets).insert("VBAT".into(), pwr);
        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let vbat_segs: Vec<&TrackSegment> =
            st.tracks.iter().filter(|t| t.net == "VBAT").collect();
        assert!(!vbat_segs.is_empty(), "VBAT must route around U1");
        for s in &vbat_segs {
            assert!(
                s.width_nm >= 1_050_000,
                "3A VBAT segment must NEVER neck down to 0.15mm near unrelated fine-pitch pads (got {} nm)",
                s.width_nm
            );
        }
    }

    #[test]
    fn test_pop_budgets_scale_with_timeout_ms_and_ripup() {
        let (t_def, pair_def, glob_def, sc_def) = compute_pop_budgets(80, 100, 25, None);
        let (t_hi, pair_hi, glob_hi, sc_hi) = compute_pop_budgets(80, 100, 25, Some(t_def * 3));
        assert_eq!(t_hi, t_def * 3);
        assert!(sc_hi > sc_def);
        assert!(pair_hi > pair_def, "larger timeout_ms must scale pair_pop_cap");
        assert!(glob_hi > glob_def, "larger timeout_ms must scale global_pop_limit");
        let (_, pair_rip, glob_rip, _) = compute_pop_budgets(80, 100, 50, None);
        assert!(pair_rip > pair_def, "larger ripup must scale pair_pop_cap");
        assert!(glob_rip > glob_def, "larger ripup must scale global_pop_limit");
    }

    #[test]
    fn test_tiny_3x3_board_does_not_panic() {
        let mut st = base_board(3, 3);
        s1_comp(&mut st, "R1", Layer::Top, 1, 1, 600_000);
        s1_comp(&mut st, "R2", Layer::Top, 2, 2, 600_000);
        // Add an impassable wall keepout across the 3x3mm board so routing fails & invokes
        // append_bottleneck_components on a < 4 mm board (previously panicked in .clamp!).
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "WALL".into(),
            layers: KeepoutLayers::Both,
            shape: KeepoutShape::Rect(RectNm::new(
                1_300_000, 0, 1_700_000, 3_000_000,
            )),
            block_copper: true,
            block_vias: true,
            block_components: false,
            block_pour: true,
            owner_ref: None,
        });
        s1_net(&mut st, "SIG", &[("R1", "1"), ("R2", "1")], None);
        let summary = autoroute_board(&mut st, RouteConfig { ripup: 2, ..RouteConfig::default() })
            .expect("3x3mm board must not panic");
        assert!(summary.contains("partial route") || summary.contains("routed"));
    }

    #[test]
    fn test_bottleneck_suggestion_avoids_overlapping_other_component() {
        let mut st = base_board(20, 20);
        // Put R1 at (10, 10) and surround all 4 cardinal 2mm shifts with other components
        s1_comp(&mut st, "R1", Layer::Top, 10, 10, 1_400_000);
        s1_comp(&mut st, "E1", Layer::Top, 12, 10, 1_400_000);
        s1_comp(&mut st, "W1", Layer::Top, 8, 10, 1_400_000);
        s1_comp(&mut st, "N1", Layer::Top, 10, 12, 1_400_000);
        s1_comp(&mut st, "S1", Layer::Top, 10, 8, 1_400_000);
        let mut msg = "net 'SIG' blocked @ (10.0,10.0)".to_string();
        append_bottleneck_components(&st, &mut msg);
        assert!(
            !msg.contains("try R1 | at("),
            "must not suggest moving R1 onto an occupied neighbor courtyard: {}",
            msg
        );
        assert!(msg.contains("increase spacing/gap"));
    }

    #[test]
    fn test_incremental_seeds_existing_copper_without_rerouting_connected_pair() {
        let mut st = base_board(30, 20);
        s1_comp(&mut st, "R1", Layer::Top, 5, 10, 800_000);
        s1_comp(&mut st, "R2", Layer::Top, 15, 10, 800_000);
        s1_comp(&mut st, "R3", Layer::Top, 25, 10, 800_000);
        s1_net(&mut st, "SIG", &[("R1", "1"), ("R2", "1"), ("R3", "1")], None);
        // Pre-route R1 <-> R2 as an unlocked Auto track with a distinct detour (y=14) so we can
        // prove incremental=true preserves it verbatim instead of ripping and re-routing R1<->R2!
        let pre = vec![
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
                b: Pt::new(5 * NM_PER_MM, 14 * NM_PER_MM),
                width_nm: 250_000,
                net: "SIG".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(5 * NM_PER_MM, 14 * NM_PER_MM),
                b: Pt::new(15 * NM_PER_MM, 14 * NM_PER_MM),
                width_nm: 250_000,
                net: "SIG".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(15 * NM_PER_MM, 14 * NM_PER_MM),
                b: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
                width_nm: 250_000,
                net: "SIG".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
        ];
        Arc::make_mut(&mut st.tracks).extend(pre.clone());
        let msg = autoroute_board(
            &mut st,
            RouteConfig {
                incremental: true,
                ..RouteConfig::default()
            },
        )
        .unwrap();
        assert!(msg.contains("unrouted 1 -> 0"), "unexpected msg: {}", msg);
        // Every pre-existing segment of the already-connected R1<->R2 pair must still exist intact!
        for s in &pre {
            assert!(
                st.tracks.iter().any(|t| t.layer == s.layer && t.a == s.a && t.b == s.b && !t.locked),
                "incremental=true must preserve existing connected pair segment {:?}->{:?} (and restore unlocked flag)",
                s.a,
                s.b
            );
        }
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0);
        assert_eq!(rep.drc_count(), 0);
    }

    #[test]
    fn test_high_current_3a_qfn_spine_no_trunk_neckdown_and_via_ampacity() {
        let mut st = base_board(36, 24);
        Arc::make_mut(st.outline.as_mut().unwrap()).layer_count = 4;
        {
            let r = Arc::make_mut(&mut st.rules);
            r.min_trace_nm = 90_000;
            r.min_clearance_nm = 90_000;
            r.min_via_drill_nm = 200_000;
            r.min_via_od_nm = 400_000;
            r.min_via_annular_nm = 100_000;
            r.min_drill_to_drill_same_nm = 250_000;
        }
        // J1 (heavy power input on Top) -> U1 (QFN-16 fine-pitch in the middle) -> R1 (heavy load on Bottom)
        s1_comp(&mut st, "J1", Layer::Top, 6, 12, 2_000_000);
        s1_comp(&mut st, "R1", Layer::Bottom, 30, 12, 2_000_000);
        // QFN-16 style 0.50 mm pitch pads (0.25 x 0.70 mm) placed directly between J1 and R1
        let mut qfn_pads = Vec::new();
        for i in 0..4 {
            let off = (-750_000 + i * 500_000) as i64;
            let mut p = make_smd_pad(&format!("{}", i + 1), Pt::new(-1_600_000, off), 700_000, 250_000);
            p.fine_pitch = true;
            qfn_pads.push(p);
        }
        Arc::make_mut(&mut st.components).insert(
            "U1".into(),
            make_comp("U1", Layer::Top, Pt::new(18 * NM_PER_MM, 12 * NM_PER_MM), qfn_pads),
        );
        // Via ban around R1 forces a mid-route Top->Bottom cluster transition
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "VIA_BAN".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                27 * NM_PER_MM,
                7 * NM_PER_MM,
                34 * NM_PER_MM,
                17 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Both,
            block_copper: false,
            block_vias: true,
            block_components: false,
            block_pour: false,
            owner_ref: None,
        });
        Arc::make_mut(&mut st.nets).insert(
            "PWR_3A".into(),
            Net {
                name: "PWR_3A".into(),
                pads: vec![
                    PadRef::new("J1", "1"),
                    PadRef::new("U1", "2"),
                    PadRef::new("R1", "1"),
                ],
                class: NetClass {
                    width_nm: Some(1_200_000),
                    current_ma: Some(3_000),
                    ..Default::default()
                },
                power_source: true,
            },
        );
        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "unrouted: {:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "drc: {:?}", rep.drc_errors);
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| matches!(w.kind, tracera_core::ViolationKind::LintViaAmpacity)),
            "3A layer hop must not trip LintViaAmpacity: {:?}",
            rep.lint_warnings
        );
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| matches!(w.kind, tracera_core::ViolationKind::LintPowerNeckdown)),
            "3A trunk must not trip LintPowerNeckdown: {:?}",
            rep.lint_warnings
        );
        let u1_pad = st.components["U1"].pad_world_pos(&st.components["U1"].pads[1]);
        let pwr_tracks: Vec<&TrackSegment> =
            st.tracks.iter().filter(|t| t.net == "PWR_3A").collect();
        assert!(!pwr_tracks.is_empty());
        for t in &pwr_tracks {
            // Even inside U1's fine-pitch zone, neckdown must be capped to pad_min_dim (250 um), not 90 um!
            assert!(
                t.width_nm >= 250_000,
                "3A track necked below fine-pitch pad width (250 um): {:?}",
                t
            );
            // Outside 1.5 mm of U1's fine-pitch pad, every segment must stay full 1.2 mm width!
            let da = isqrt128(dist_sq128(t.a, u1_pad));
            let db = isqrt128(dist_sq128(t.b, u1_pad));
            if da > 1_500_000 || db > 1_500_000 {
                assert!(
                    t.width_nm >= 1_200_000,
                    "3A trunk segment outside fine-pitch zone necked to {} nm: {:?}",
                    t.width_nm,
                    t
                );
            }
        }
        let via_cap_ma: i64 = st
            .vias
            .iter()
            .filter(|v| v.net == "PWR_3A")
            .map(|v| tracera_core::via_rating_ma(v.drill_nm))
            .sum();
        assert!(
            via_cap_ma >= 3_000,
            "3A net parallel vias must carry >= 3000 mA (got {} mA across {} vias)",
            via_cap_ma,
            st.vias.iter().filter(|v| v.net == "PWR_3A").count()
        );
    }

    #[test]
    fn test_r2_c1_3a_qfn_j1_j2_trunk_no_elbow_neckdown() {
        let mut st = base_board(30, 20);
        // J1 (left) <-> J2 (right) 3 A trunk with a QFN-16 (U1) directly between them,
        // and U1.1 tapped onto the same 3 A net.
        s1_comp(&mut st, "J1", Layer::Top, 5, 10, 2_000_000);
        s1_comp(&mut st, "J2", Layer::Top, 25, 10, 2_000_000);
        let mut qfn_pads = Vec::new();
        for side in 0..4 {
            for k in 0..4 {
                let off = (-750_000 + k * 500_000) as i64;
                let (pos, w, h) = match side {
                    0 => (Pt::new(-1_600_000, off), 700_000, 250_000),
                    1 => (Pt::new(off, 1_600_000), 250_000, 700_000),
                    2 => (Pt::new(1_600_000, -off), 700_000, 250_000),
                    _ => (Pt::new(-off, -1_600_000), 250_000, 700_000),
                };
                let mut p = make_smd_pad(&format!("{}", side * 4 + k + 1), pos, w, h);
                p.fine_pitch = true;
                qfn_pads.push(p);
            }
        }
        Arc::make_mut(&mut st.components).insert(
            "U1".into(),
            make_comp(
                "U1",
                Layer::Top,
                Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
                qfn_pads,
            ),
        );
        Arc::make_mut(&mut st.nets).insert(
            "PWR_3A".into(),
            Net {
                name: "PWR_3A".into(),
                pads: vec![
                    PadRef::new("J1", "1"),
                    PadRef::new("U1", "1"),
                    PadRef::new("J2", "1"),
                ],
                class: NetClass {
                    width_nm: Some(1_050_000),
                    current_ma: Some(3_000),
                    ..Default::default()
                },
                power_source: true,
            },
        );

        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "unrouted: {:?}", rep.airwires);
        assert_eq!(rep.drc_count(), 0, "drc: {:?}", rep.drc_errors);
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| matches!(w.kind, tracera_core::ViolationKind::LintPowerNeckdown)),
            "3A trunk must not trip LintPowerNeckdown: {:?}",
            rep.lint_warnings
        );

        let j1_pos = st.components["J1"].pad_world_pos(&st.components["J1"].pads[0]);
        let j2_pos = st.components["J2"].pad_world_pos(&st.components["J2"].pads[0]);
        let u1_pos = st.components["U1"].pad_world_pos(&st.components["U1"].pads[0]);

        // Every necked segment must stay tightly around U1.1 and >= 250 um
        for t in st.tracks.iter().filter(|t| t.net == "PWR_3A") {
            if t.width_nm < 1_050_000 {
                assert!(
                    t.width_nm >= 250_000,
                    "3A leaf necked below fine-pitch pad width: {:?}",
                    t
                );
                let da = isqrt128(dist_sq128(t.a, u1_pos));
                let db = isqrt128(dist_sq128(t.b, u1_pos));
                assert!(
                    da <= 1_100_000 && db <= 1_100_000,
                    "necked 3A segment extends too far from U1.1 (da={}, db={}): {:?}",
                    da,
                    db,
                    t
                );
            }
        }

        // Removing ALL necked segments (< 1.05 mm) must STILL leave J1 <-> J2 connected:
        // proving ZERO trunk segments between J1 and J2 are necked below full_w!
        let mut full_only = st.clone();
        Arc::make_mut(&mut full_only.tracks)
            .retain(|t| t.net != "PWR_3A" || t.width_nm >= 1_050_000);
        // Check connectivity between J1.1 and J2.1 using only full-width tracks + vias
        let full_segs: Vec<&TrackSegment> = full_only
            .tracks
            .iter()
            .filter(|t| t.net == "PWR_3A")
            .collect();
        let full_vias: Vec<&Via> = full_only
            .vias
            .iter()
            .filter(|v| v.net == "PWR_3A")
            .collect();
        let n_seg = full_segs.len();
        let n_via = full_vias.len();
        let mut visited = vec![false; n_seg + n_via];
        let mut queue = std::collections::VecDeque::new();
        let pad_r = 1_000_000_i64;
        for (i, s) in full_segs.iter().enumerate() {
            if s.layer == Layer::Top
                && point_to_segment_dist_sq(j1_pos, s.a, s.b)
                    <= ((pad_r + s.width_nm / 2) as i128).pow(2)
            {
                visited[i] = true;
                queue.push_back(i);
            }
        }
        let mut reached_j2 = false;
        while let Some(u) = queue.pop_front() {
            if u < n_seg {
                let s = full_segs[u];
                if s.layer == Layer::Top
                    && point_to_segment_dist_sq(j2_pos, s.a, s.b)
                        <= ((pad_r + s.width_nm / 2) as i128).pow(2)
                {
                    reached_j2 = true;
                    break;
                }
                for (j, o) in full_segs.iter().enumerate() {
                    if !visited[j]
                        && o.layer == s.layer
                        && segment_to_segment_dist_sq(s.a, s.b, o.a, o.b)
                            <= ((s.width_nm / 2 + o.width_nm / 2) as i128).pow(2)
                    {
                        visited[j] = true;
                        queue.push_back(j);
                    }
                }
                for (vi, v) in full_vias.iter().enumerate() {
                    let idx = n_seg + vi;
                    if !visited[idx]
                        && point_to_segment_dist_sq(v.pos, s.a, s.b)
                            <= ((s.width_nm / 2 + v.outer_dia_nm / 2) as i128).pow(2)
                    {
                        visited[idx] = true;
                        queue.push_back(idx);
                    }
                }
            } else {
                let v = full_vias[u - n_seg];
                for (j, o) in full_segs.iter().enumerate() {
                    if !visited[j]
                        && point_to_segment_dist_sq(v.pos, o.a, o.b)
                            <= ((o.width_nm / 2 + v.outer_dia_nm / 2) as i128).pow(2)
                    {
                        visited[j] = true;
                        queue.push_back(j);
                    }
                }
            }
        }
        assert!(
            reached_j2,
            "J1 <-> J2 3A spine MUST connect at full 1.05 mm width with zero necked trunk segments!"
        );
    }

    #[test]
    fn test_r3_c1_usbc_twin_pad_usblc6_mcu_coupled_diff_pair_drc_clean() {
        // Exact HRO TYPE-C-31-M-12 (`usb_c("16p_m12")`) twin-pad DP (A6/B6) & DN (A7/B7)
        // routed through USBLC6 ESD (SOT-23-6) to an MCU with >= 70% coupled diff-pair tracks and 0 DRC.
        let make_usbc_16p = |pos: Pt, rot_mdeg: i32| -> Component {
            let mut pads = Vec::new();
            let pad_y = 5_600_000;
            let pad_h = 1_150_000;
            for (id, x, w, fine) in [
                ("A1B12", -3_200_000, 600_000, false),
                ("A4B9", -2_400_000, 550_000, false),
                ("B8", -1_750_000, 280_000, true),
                ("A5", -1_250_000, 280_000, true),
                ("B7", -750_000, 280_000, true),
                ("A6", -250_000, 280_000, true),
                ("A7", 250_000, 280_000, true),
                ("B6", 750_000, 280_000, true),
                ("B5", 1_250_000, 280_000, true),
                ("A8", 1_750_000, 280_000, true),
                ("B4A9", 2_400_000, 550_000, false),
                ("B1A12", 3_200_000, 600_000, false),
            ] {
                let mut p = make_smd_pad(id, Pt::new(x, pad_y), w, pad_h);
                p.fine_pitch = fine;
                pads.push(p);
            }
            let mut c = make_comp("J1", Layer::Top, pos, pads);
            c.rot_mdeg = rot_mdeg;
            c.allow_edge_overhang = true;
            c
        };
        let make_usblc6 = |pos: Pt, rot_mdeg: i32| -> Component {
            let pitch = 950_000;
            let row_y = 1_100_000;
            let pads = vec![
                make_smd_pad("1", Pt::new(-pitch, -row_y), 600_000, 1_100_000),
                make_smd_pad("2", Pt::new(0, -row_y), 600_000, 1_100_000),
                make_smd_pad("3", Pt::new(pitch, -row_y), 600_000, 1_100_000),
                make_smd_pad("4", Pt::new(pitch, row_y), 600_000, 1_100_000),
                make_smd_pad("5", Pt::new(0, row_y), 600_000, 1_100_000),
                make_smd_pad("6", Pt::new(-pitch, row_y), 600_000, 1_100_000),
            ];
            let mut c = make_comp("U_ESD", Layer::Top, pos, pads);
            c.rot_mdeg = rot_mdeg;
            c
        };

        // Test BOTH 5-pad/net datasheet flow-through ESD wiring AND 4-pad/net single-side ESD wiring!
        for flow_through in [true, false] {
            let mut st = base_board_stackup(45, 24, tracera_core::StackupKind::Jlc04161h3313);
            let j1 = make_usbc_16p(Pt::new(0, 12 * NM_PER_MM), 270_000);
            let esd = make_usblc6(Pt::new(16 * NM_PER_MM, 12 * NM_PER_MM), 90_000);
            let u1 = make_comp(
                "U1",
                Layer::Top,
                Pt::new(36 * NM_PER_MM, 12 * NM_PER_MM),
                vec![
                    make_smd_pad("DP", Pt::new(0, -400_000), 600_000, 350_000),
                    make_smd_pad("DN", Pt::new(0, 400_000), 600_000, 350_000),
                ],
            );
            Arc::make_mut(&mut st.components).insert("J1".into(), j1);
            Arc::make_mut(&mut st.components).insert("U_ESD".into(), esd);
            Arc::make_mut(&mut st.components).insert("U1".into(), u1);

            let mut dp_pads = vec![
                PadRef::new("J1", "A6"),
                PadRef::new("J1", "B6"),
                PadRef::new("U_ESD", "1"),
                PadRef::new("U1", "DP"),
            ];
            let mut dn_pads = vec![
                PadRef::new("J1", "A7"),
                PadRef::new("J1", "B7"),
                PadRef::new("U_ESD", "3"),
                PadRef::new("U1", "DN"),
            ];
            if flow_through {
                dp_pads.push(PadRef::new("U_ESD", "6"));
                dn_pads.push(PadRef::new("U_ESD", "4"));
            }
            let usb_class = NetClass {
                width_nm: Some(130_000),
                clearance_nm: Some(150_000),
                priority: 10,
                ..NetClass::default()
            };
            Arc::make_mut(&mut st.nets).insert(
                "USB_DP".into(),
                Net {
                    name: "USB_DP".into(),
                    pads: dp_pads,
                    class: usb_class.clone(),
                    power_source: false,
                },
            );
            Arc::make_mut(&mut st.nets).insert(
                "USB_DN".into(),
                Net {
                    name: "USB_DN".into(),
                    pads: dn_pads,
                    class: usb_class,
                    power_source: false,
                },
            );
            Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
                net_p: "USB_DP".into(),
                net_n: "USB_DN".into(),
                max_skew_nm: 500_000,
                gap_nm: Some(150_000),
                impedance_ohm: Some(90),
            });

            let res = autoroute_board(&mut st, RouteConfig::default()).unwrap();
            let rep = tracera_drc::verify_board(&st);
            assert_eq!(
                rep.unrouted_count(),
                0,
                "flow_through={} unrouted ({}): {:?}",
                flow_through,
                res,
                rep.airwires
            );
            assert_eq!(
                rep.drc_count(),
                0,
                "flow_through={} DRC errors: {:?}",
                flow_through,
                rep.drc_errors
            );
            assert!(
                !rep.lint_warnings
                    .iter()
                    .any(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
                "flow_through={} USB-C -> USBLC6 -> MCU must achieve >= 70% coupled diff-pair routing (0 DIFF_PAIR_GAP): {:?}",
                flow_through,
                rep.lint_warnings
            );
            assert!(
                !rep.lint_warnings
                    .iter()
                    .any(|w| w.kind == tracera_core::ViolationKind::LintAcidTrap),
                "flow_through={} must have 0 acid traps: {:?}",
                flow_through,
                rep.lint_warnings
            );
            assert!(
                st.vias.is_empty(),
                "flow_through={} coupled USB-C chain should stay on Top with 0 vias, got {:?}",
                flow_through,
                st.vias
            );
        }
    }

    #[test]
    fn test_r3_c1_6l_inner_stripline_in2_impedance_diff_pair_width() {
        let stackup = tracera_core::StackupKind::Jlc06161h3313;
        let gap_nm = 150_000_i64;
        let z_ohm = 90.0_f64;
        let w_top = tracera_core::imp_width_on_layer_nm(stackup, Layer::Top, z_ohm, true, gap_nm)
            .unwrap();
        let w_in2 = tracera_core::imp_width_on_layer_nm(stackup, Layer::In2, z_ohm, true, gap_nm)
            .unwrap();
        assert_ne!(
            w_in2, w_top,
            "6L Jlc06161h3313 90-ohm diff stripline width on In2 ({}) must differ from Top microstrip width ({})",
            w_in2, w_top
        );

        let mut st = base_board_stackup(40, 24, stackup);
        let eff_w_in2 = w_in2.max(st.rules.min_trace_nm);
        let eff_w_top = w_top.max(st.rules.min_trace_nm);
        assert_ne!(eff_w_in2, eff_w_top);

        // Two THT differential connectors (span all 6 layers)
        let make_tht_pair = |refdes: &str, x_mm: i64| -> Component {
            let mut p1 = make_smd_pad("1", Pt::new(0, -1_270_000), 1_200_000, 1_200_000);
            p1.hole_type = HoleType::Pth;
            p1.drill_nm = 600_000;
            let mut p2 = make_smd_pad("2", Pt::new(0, 1_270_000), 1_200_000, 1_200_000);
            p2.hole_type = HoleType::Pth;
            p2.drill_nm = 600_000;
            make_comp(refdes, Layer::Top, Pt::new(x_mm * NM_PER_MM, 12 * NM_PER_MM), vec![p1, p2])
        };
        Arc::make_mut(&mut st.components).insert("J1".into(), make_tht_pair("J1", 6));
        Arc::make_mut(&mut st.components).insert("J2".into(), make_tht_pair("J2", 34));

        // Block Top, Bottom, In1, In3, In4 across the full height so the coupled diff-pair MUST route on In2!
        for kl in [
            KeepoutLayers::Top,
            KeepoutLayers::Bottom,
            KeepoutLayers::In1,
            KeepoutLayers::In3,
            KeepoutLayers::In4,
        ] {
            Arc::make_mut(&mut st.keepouts).push(Keepout {
                label: "FORCE_IN2".into(),
                shape: KeepoutShape::Rect(RectNm::new(
                    18 * NM_PER_MM,
                    0,
                    22 * NM_PER_MM,
                    24 * NM_PER_MM,
                )),
                layers: kl,
                block_copper: true,
                block_pour: true,
                block_vias: false,
                block_components: false,
                owner_ref: None,
            });
        }

        // Emulate eval.rs setting Top microstrip width on the net class while diff_pair specifies impedance=90
        let usb_class = NetClass {
            width_nm: Some(eff_w_top),
            clearance_nm: Some(150_000),
            priority: 10,
            ..NetClass::default()
        };
        for (net_name, pin) in [("HS_P", "1"), ("HS_N", "2")] {
            Arc::make_mut(&mut st.nets).insert(
                net_name.into(),
                Net {
                    name: net_name.into(),
                    pads: vec![PadRef::new("J1", pin), PadRef::new("J2", pin)],
                    class: usb_class.clone(),
                    power_source: false,
                },
            );
        }
        Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
            net_p: "HS_P".into(),
            net_n: "HS_N".into(),
            max_skew_nm: 500_000,
            gap_nm: Some(gap_nm),
            impedance_ohm: Some(90),
        });

        let res = autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "unrouted ({}): {:?}", res, rep.airwires);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "In2 coupled pair must have 0 DIFF_PAIR_GAP: {:?}",
            rep.lint_warnings
        );

        let in2_segs: Vec<&TrackSegment> = st
            .tracks
            .iter()
            .filter(|t| (t.net == "HS_P" || t.net == "HS_N") && t.layer == Layer::In2)
            .collect();
        assert!(
            !in2_segs.is_empty(),
            "expected diff pair to route on Layer::In2, got layers: {:?}",
            st.tracks.iter().map(|t| t.layer).collect::<Vec<_>>()
        );
        for seg in &in2_segs {
            assert_eq!(
                seg.width_nm, eff_w_in2,
                "In2 stripline diff-pair segment {:?} must use stripline width {} nm (NOT Top microstrip {} nm)",
                seg, eff_w_in2, eff_w_top
            );
        }
    }

    #[test]
    fn test_r4_2l_2oz_4a_long_bottom_run_drops_full_via_cluster() {
        let mut st = base_board(40, 25);
        let mut ol = (*st.outline.as_ref().unwrap().as_ref()).clone();
        ol.copper_oz = 2;
        st.outline = Some(Arc::new(ol));
        s1_comp(&mut st, "J1", Layer::Top, 6, 12, 2_000_000);
        s1_comp(&mut st, "J2", Layer::Top, 34, 12, 2_000_000);
        s1_net(&mut st, "CH_G", &[("J1", "1"), ("J2", "1")], Some(4_000));
        s1_net(&mut st, "GND", &[("J1", "2"), ("J2", "2")], None);
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: Vec::new(),
        });
        for x in [12, 28] {
            Arc::make_mut(&mut st.tracks).push(TrackSegment {
                layer: Layer::Top,
                a: Pt::new(x * NM_PER_MM, 2 * NM_PER_MM),
                b: Pt::new(x * NM_PER_MM, 23 * NM_PER_MM),
                width_nm: 500_000,
                net: format!("BLK{}", x),
                origin: CopperOrigin::Manual(None),
                locked: true,
            });
        }
        autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let chg_vias = st.vias.iter().filter(|v| v.net == "CH_G").count();
        assert!(
            chg_vias >= 6,
            "2L 2oz 4A CH_G with >6mm Bottom run must drop >=6 parallel vias, got {}",
            chg_vias
        );
        let rep = tracera_drc::verify_board(&st);
        assert!(
            !rep.drc_errors
                .iter()
                .any(|e| matches!(e.kind, tracera_core::ViolationKind::LintViaAmpacity)),
            "2L 2oz 4A CH_G must have 0 LintViaAmpacity errors: {:?}",
            rep.drc_errors
        );
    }

    #[test]
    fn test_r4_4l_1oz_4a_cluster_and_6l_10_to_1_drill_aspect() {
        // 4L 1oz 4A with 0.20 mm drills (466 mA/via -> ceil(4000/466) = 9 vias!)
        let mut st4 = BoardState::new();
        st4.rules = Arc::new(DesignRules::from_preset("jlcpcb_4l").unwrap());
        st4.outline = Some(Arc::new(
            BoardOutline::rect(40 * NM_PER_MM, 25 * NM_PER_MM, 1_600_000, 1)
                .with_stackup(4, tracera_core::StackupKind::Jlc04161h7628),
        ));
        s1_comp(&mut st4, "J1", Layer::Top, 6, 12, 2_000_000);
        s1_comp(&mut st4, "J2", Layer::Top, 34, 12, 2_000_000);
        s1_net(&mut st4, "PWR4", &[("J1", "1"), ("J2", "1")], Some(4_000));
        s1_net(&mut st4, "GND", &[("J1", "2"), ("J2", "2")], None);
        Arc::make_mut(&mut st4.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::In1,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: Vec::new(),
        });
        for x in [12, 28] {
            Arc::make_mut(&mut st4.tracks).push(TrackSegment {
                layer: Layer::Top,
                a: Pt::new(x * NM_PER_MM, 2 * NM_PER_MM),
                b: Pt::new(x * NM_PER_MM, 23 * NM_PER_MM),
                width_nm: 500_000,
                net: format!("BLK{}", x),
                origin: CopperOrigin::Manual(None),
                locked: true,
            });
        }
        autoroute_board(&mut st4, RouteConfig::default()).unwrap();
        let pwr_vias = st4.vias.iter().filter(|v| v.net == "PWR4").count();
        assert!(
            pwr_vias >= 9,
            "4L 1oz 4A net must drop >=9 parallel vias (ceil(4000/466)=9), got {}",
            pwr_vias
        );
        let rep4 = tracera_drc::verify_board(&st4);
        assert!(
            !rep4.drc_errors
                .iter()
                .any(|e| matches!(e.kind, tracera_core::ViolationKind::LintViaAmpacity)),
            "4L 1oz 4A net must have 0 LintViaAmpacity errors: {:?}",
            rep4.drc_errors
        );

        // 6L 1.6 mm board: default through-via drill MUST respect 10:1 aspect ratio (>= 0.20 mm)
        let mut st6 = BoardState::new();
        st6.rules = Arc::new(DesignRules::from_preset("jlcpcb_6l").unwrap());
        st6.outline = Some(Arc::new(
            BoardOutline::rect(30 * NM_PER_MM, 20 * NM_PER_MM, 1_600_000, 1)
                .with_stackup(6, tracera_core::StackupKind::Jlc06161h3313),
        ));
        let mk_hdr = |refdes: &str, x: i64| Component {
            refdes: refdes.into(),
            footprint_name: "HDR2".into(),
            value: "HDR2".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(x * NM_PER_MM, 10 * NM_PER_MM),
            rot_mdeg: 0,
            locked: true,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::new(-850_000, -1_250_000, 850_000, 1_250_000),
            courtyard_extra: Vec::new(),
            body: RectNm::new(-600_000, -1_000_000, 600_000, 1_000_000),
            pads: vec![
                Pad {
                    id: "1".into(),
                    pos: Pt::new(0, -350_000),
                    size: (400_000, 300_000),
                    rot_mdeg: 0,
                    shape: PadShape::Rect,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: Vec::new(),
                    pin_type: PinType::Passive,
                    thermal_relief: true,
                    fine_pitch: false,
                },
                Pad {
                    id: "2".into(),
                    pos: Pt::new(0, 350_000),
                    size: (400_000, 300_000),
                    rot_mdeg: 0,
                    shape: PadShape::Rect,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: Vec::new(),
                    pin_type: PinType::Passive,
                    thermal_relief: true,
                    fine_pitch: false,
                },
            ],
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: Vec::new(),
            thermal_vias: Vec::new(),
        };
        Arc::make_mut(&mut st6.components).insert("J1".into(), mk_hdr("J1", 5));
        Arc::make_mut(&mut st6.components).insert("U1".into(), mk_hdr("U1", 25));
        s1_net(&mut st6, "DP", &[("J1", "1"), ("U1", "1")], None);
        s1_net(&mut st6, "DN", &[("J1", "2"), ("U1", "2")], None);
        Arc::make_mut(&mut st6.diff_pairs).push(DiffPair {
            net_p: "DP".into(),
            net_n: "DN".into(),
            max_skew_nm: 500_000,
            gap_nm: None,
            impedance_ohm: Some(90),
        });
        for layer in [KeepoutLayers::Top, KeepoutLayers::Bottom] {
            Arc::make_mut(&mut st6.keepouts).push(Keepout {
                label: "BLK".into(),
                shape: KeepoutShape::Rect(RectNm::new(
                    10 * NM_PER_MM,
                    0,
                    20 * NM_PER_MM,
                    20 * NM_PER_MM,
                )),
                layers: layer,
                block_copper: true,
                block_vias: false,
                block_components: false,
                block_pour: true,
                owner_ref: None,
            });
        }
        for pl in [Layer::In1, Layer::In3, Layer::In4] {
            Arc::make_mut(&mut st6.plane_intents).push(PlaneIntent {
                net: "GND".into(),
                layer: pl,
                clearance_nm: 250_000,
                thermal: true,
                spoke_width_nm: 250_000,
                bounds: None,
                polygon: Vec::new(),
            });
        }
        autoroute_board(&mut st6, RouteConfig::default()).unwrap();
        assert!(!st6.vias.is_empty(), "expected layer-transition vias onto In2");
        for v in st6.vias.iter() {
            assert!(
                v.drill_nm >= 200_000,
                "6L 1.6mm through-via drill {} nm violates 10:1 aspect ratio",
                v.drill_nm
            );
            assert!(
                v.outer_dia_nm >= v.drill_nm + 2 * st6.rules.min_via_annular_nm,
                "via OD {} nm fails annular ring for drill {} nm",
                v.outer_dia_nm,
                v.drill_nm
            );
        }
        let in2_dp: Vec<_> = st6
            .tracks
            .iter()
            .filter(|t| (t.net == "DP" || t.net == "DN") && t.layer == Layer::In2)
            .collect();
        assert!(!in2_dp.is_empty(), "expected coupled diff-pair trunk on Layer::In2");
        let rep6 = tracera_drc::verify_board(&st6);
        assert_eq!(rep6.unrouted_count(), 0, "{:?}", rep6.airwires);
        assert_eq!(rep6.drc_count(), 0, "{:?}", rep6.drc_errors);
        assert!(
            !rep6.lint_warnings
                .iter()
                .chain(rep6.drc_errors.iter())
                .any(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "6L inner stripline diff pair must be coupled with zero DIFF_PAIR_GAP: {:?}",
            rep6.lint_warnings
        );
    }

    #[test]
    fn test_r5_4l_4a_via_cluster_places_nine_vias_no_ampacity_err() {
        let mut st = base_board_stackup(40, 24, tracera_core::StackupKind::Jlc04161h3313);
        {
            let r = Arc::make_mut(&mut st.rules);
            r.min_trace_nm = 90_000;
            r.min_clearance_nm = 90_000;
            r.min_via_drill_nm = 200_000;
            r.min_via_od_nm = 450_000;
            r.min_via_annular_nm = 100_000;
            r.min_drill_to_drill_same_nm = 250_000;
        }
        // Heavy power terminal on Top -> heavy load on Bottom with via-ban around load so
        // the 4000 mA net MUST transition layers through a >= 9-via parallel cluster (0.2 mm drill = 466 mA/via).
        s1_comp(&mut st, "J1", Layer::Top, 6, 12, 2_200_000);
        s1_comp(&mut st, "R1", Layer::Bottom, 34, 12, 2_200_000);
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "VIA_BAN".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                30 * NM_PER_MM,
                6 * NM_PER_MM,
                38 * NM_PER_MM,
                18 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Both,
            block_copper: false,
            block_vias: true,
            block_components: false,
            block_pour: false,
            owner_ref: None,
        });
        Arc::make_mut(&mut st.nets).insert(
            "PWR_4A".into(),
            Net {
                name: "PWR_4A".into(),
                pads: vec![PadRef::new("J1", "1"), PadRef::new("R1", "1")],
                class: NetClass {
                    width_nm: Some(1_800_000),
                    current_ma: Some(4_000),
                    via_drill_nm: Some(200_000),
                    via_od_nm: Some(450_000),
                    ..Default::default()
                },
                power_source: true,
            },
        );

        let res = autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "res={} airwires={:?}", res, rep.airwires);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);
        let via_count = st.vias.iter().filter(|v| v.net == "PWR_4A").count();
        assert!(
            via_count >= 9,
            "4L 1oz 4000mA net (0.2mm drill) must place >= 9 parallel vias, got {}",
            via_count
        );
        assert!(
            !rep.drc_errors
                .iter()
                .chain(rep.lint_warnings.iter())
                .any(|v| v.kind == tracera_core::ViolationKind::LintViaAmpacity),
            "4A cluster must have 0 LintViaAmpacity errors/warnings: drc={:?} lint={:?}",
            rep.drc_errors,
            rep.lint_warnings
        );
    }

    #[test]
    fn test_r5_usbc_usblc6_qfn_coupled_diff_pair_all_orientations_2l_4l() {
        let make_usbc_16p = |pos: Pt, rot_mdeg: i32| -> Component {
            let mut pads = Vec::new();
            let pad_y = 5_600_000;
            let pad_h = 1_150_000;
            for (id, x, w, fine) in [
                ("A1B12", -3_200_000, 600_000, false),
                ("A4B9", -2_400_000, 550_000, false),
                ("B8", -1_750_000, 280_000, true),
                ("A5", -1_250_000, 280_000, true),
                ("B7", -750_000, 280_000, true),
                ("A6", -250_000, 280_000, true),
                ("A7", 250_000, 280_000, true),
                ("B6", 750_000, 280_000, true),
                ("B5", 1_250_000, 280_000, true),
                ("A8", 1_750_000, 280_000, true),
                ("B4A9", 2_400_000, 550_000, false),
                ("B1A12", 3_200_000, 600_000, false),
            ] {
                let mut p = make_smd_pad(id, Pt::new(x, pad_y), w, pad_h);
                p.fine_pitch = fine;
                pads.push(p);
            }
            let mut c = make_comp("J1", Layer::Top, pos, pads);
            c.rot_mdeg = rot_mdeg;
            c.allow_edge_overhang = true;
            c
        };
        let make_usblc6 = |pos: Pt, rot_mdeg: i32| -> Component {
            let pitch = 950_000;
            let row_y = 1_100_000;
            let pads = vec![
                make_smd_pad("1", Pt::new(-pitch, -row_y), 600_000, 1_100_000),
                make_smd_pad("2", Pt::new(0, -row_y), 600_000, 1_100_000),
                make_smd_pad("3", Pt::new(pitch, -row_y), 600_000, 1_100_000),
                make_smd_pad("4", Pt::new(pitch, row_y), 600_000, 1_100_000),
                make_smd_pad("5", Pt::new(0, row_y), 600_000, 1_100_000),
                make_smd_pad("6", Pt::new(-pitch, row_y), 600_000, 1_100_000),
            ];
            let mut c = make_comp("U_ESD", Layer::Top, pos, pads);
            c.rot_mdeg = rot_mdeg;
            c
        };
        let make_qfn_mcu = |pos: Pt| -> Component {
            let mut pads = Vec::new();
            for i in 0..12 {
                let y = 2_750_000 - (i as i64) * 500_000;
                let mut p = make_smd_pad(&format!("{}", i + 1), Pt::new(-3_500_000, y), 800_000, 250_000);
                p.fine_pitch = true;
                pads.push(p);
            }
            make_comp("U_MCU", Layer::Top, pos, pads)
        };

        for (layers, stackup) in [
            (2u8, tracera_core::StackupKind::Standard2L),
            (4u8, tracera_core::StackupKind::Jlc04161h3313),
            (6u8, tracera_core::StackupKind::Jlc06161h3313),
        ] {
            for esd_rot in [0, 90_000, 180_000, 270_000] {
                for (mcu_p, mcu_n) in [("1", "2"), ("2", "1")] {
                    let mut st = base_board_stackup(50, 30, stackup);
                    Arc::make_mut(st.outline.as_mut().unwrap()).layer_count = layers;
                    Arc::make_mut(&mut st.components)
                        .insert("J1".into(), make_usbc_16p(Pt::new(0, 15 * NM_PER_MM), 270_000));
                    Arc::make_mut(&mut st.components)
                        .insert("U_ESD".into(), make_usblc6(Pt::new(16 * NM_PER_MM, 15 * NM_PER_MM), esd_rot));
                    Arc::make_mut(&mut st.components)
                        .insert("U_MCU".into(), make_qfn_mcu(Pt::new(34 * NM_PER_MM, 15 * NM_PER_MM)));

                    let usb_class = NetClass {
                        width_nm: if layers == 2 { Some(200_000) } else { None },
                        clearance_nm: Some(150_000),
                        priority: 10,
                        ..NetClass::default()
                    };
                    Arc::make_mut(&mut st.nets).insert(
                        "USB_DP".into(),
                        Net {
                            name: "USB_DP".into(),
                            pads: vec![
                                PadRef::new("J1", "A6"),
                                PadRef::new("J1", "B6"),
                                PadRef::new("U_ESD", "1"),
                                PadRef::new("U_ESD", "6"),
                                PadRef::new("U_MCU", mcu_p),
                            ],
                            class: usb_class.clone(),
                            power_source: false,
                        },
                    );
                    Arc::make_mut(&mut st.nets).insert(
                        "USB_DN".into(),
                        Net {
                            name: "USB_DN".into(),
                            pads: vec![
                                PadRef::new("J1", "A7"),
                                PadRef::new("J1", "B7"),
                                PadRef::new("U_ESD", "3"),
                                PadRef::new("U_ESD", "4"),
                                PadRef::new("U_MCU", mcu_n),
                            ],
                            class: usb_class,
                            power_source: false,
                        },
                    );
                    Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
                        net_p: "USB_DP".into(),
                        net_n: "USB_DN".into(),
                        max_skew_nm: 1_000_000,
                        gap_nm: Some(150_000),
                        impedance_ohm: Some(90),
                    });

                    let res = autoroute_board(&mut st, RouteConfig::default()).unwrap();
                    let rep = tracera_drc::verify_board(&st);
                    assert_eq!(
                        rep.unrouted_count(),
                        0,
                        "{}L esd_rot={} mcu=({},{}) unrouted ({}): {:?}",
                        layers,
                        esd_rot / 1000,
                        mcu_p,
                        mcu_n,
                        res,
                        rep.airwires
                    );
                    assert_eq!(
                        rep.drc_count(),
                        0,
                        "{}L esd_rot={} mcu=({},{}) drc={:?}",
                        layers,
                        esd_rot / 1000,
                        mcu_p,
                        mcu_n,
                        rep.drc_errors
                    );
                    assert!(
                        !rep.drc_errors
                            .iter()
                            .chain(rep.lint_warnings.iter())
                            .any(|w| w.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
                        "{}L esd_rot={} mcu=({},{}) must have >= 70% coupling (0 DIFF_PAIR_GAP): drc={:?} lint={:?}",
                        layers,
                        esd_rot / 1000,
                        mcu_p,
                        mcu_n,
                        rep.drc_errors,
                        rep.lint_warnings
                    );
                }
            }
        }
    }

    #[test]
    fn test_r5_4a_1p8mm_neckdown_into_soic8_pad() {
        let mut st = base_board_stackup(40, 24, tracera_core::StackupKind::Jlc04161h3313);
        s1_comp(&mut st, "J1", Layer::Top, 5, 12, 2_000_000);
        // SOIC-8 (1.27 mm pitch, pad_h = 0.65 mm, pad_w = 1.55 mm, fine_pitch = false)
        let pitch = 1_270_000_i64;
        let pad_w = 1_550_000_i64;
        let pad_h = 650_000_i64;
        let pad_x = 3_900_000_i64 / 2 + 750_000;
        let y_top = (3 * pitch) / 2;
        let mut soic_pads = Vec::with_capacity(8);
        for i in 0..4 {
            soic_pads.push(make_smd_pad(
                &format!("{}", i + 1),
                Pt::new(-pad_x, y_top - (i as i64) * pitch),
                pad_w,
                pad_h,
            ));
        }
        for i in 0..4 {
            soic_pads.push(make_smd_pad(
                &format!("{}", 5 + i),
                Pt::new(pad_x, -y_top + (i as i64) * pitch),
                pad_w,
                pad_h,
            ));
        }
        Arc::make_mut(&mut st.components).insert(
            "U_BUCK".into(),
            make_comp("U_BUCK", Layer::Top, Pt::new(25 * NM_PER_MM, 12 * NM_PER_MM), soic_pads),
        );
        s1_comp(&mut st, "R1", Layer::Top, 35, 18, 800_000);
        s1_comp(&mut st, "G1", Layer::Top, 35, 12, 1_000_000);
        Arc::make_mut(&mut st.nets).insert(
            "24V".into(),
            Net {
                name: "24V".into(),
                pads: vec![PadRef::new("J1", "1"), PadRef::new("U_BUCK", "7")],
                class: NetClass {
                    width_nm: Some(1_800_000),
                    current_ma: Some(4_000),
                    ..Default::default()
                },
                power_source: true,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "FB".into(),
            Net {
                name: "FB".into(),
                pads: vec![PadRef::new("U_BUCK", "6"), PadRef::new("R1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("U_BUCK", "8"), PadRef::new("G1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );

        let res = autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "res={} airwires={:?}", res, rep.airwires);
        assert_eq!(rep.drc_count(), 0, "drc={:?}", rep.drc_errors);

        let u_pad7 = st.components["U_BUCK"].pad_world_pos(&st.components["U_BUCK"].pads[6]);
        let pwr_tracks: Vec<&TrackSegment> =
            st.tracks.iter().filter(|t| t.net == "24V").collect();
        assert!(!pwr_tracks.is_empty());
        for t in &pwr_tracks {
            assert!(
                t.width_nm >= 650_000,
                "4A neckdown into SOIC-8 must stay >= pad_h (650 um): {:?}",
                t
            );
            let da = isqrt128(dist_sq128(t.a, u_pad7));
            let db = isqrt128(dist_sq128(t.b, u_pad7));
            if da > 2_000_000 || db > 2_000_000 {
                assert!(
                    t.width_nm >= 1_800_000,
                    "4A trunk segment outside SOIC-8 entry zone must stay 1.8 mm: {:?}",
                    t
                );
            }
        }
    }

    #[test]
    fn test_r6_8l_5a_usbc_vbus_no_clearance_short() {
        let mut st = BoardState::new();
        let mut out = BoardOutline::rect(40 * NM_PER_MM, 30 * NM_PER_MM, 1_600_000, 1);
        out.layer_count = 8;
        st.outline = Some(Arc::new(out));
        st.rules = Arc::new(DesignRules::jlcpcb_8l());

        // Exact HRO TYPE-C-31-M-12 (`usb_c("16p_m12")`) SMD row at (20, 5.6) mm
        let mut pads = Vec::new();
        for (id, x, w, fine) in [
            ("A1B12", -3_200_000_i64, 600_000_i64, false),
            ("A4B9", -2_400_000, 550_000, false),
            ("B8", -1_750_000, 280_000, true),
            ("A5", -1_250_000, 280_000, true),
            ("B7", -750_000, 280_000, true),
            ("A6", -250_000, 280_000, true),
            ("A7", 250_000, 280_000, true),
            ("B6", 750_000, 280_000, true),
            ("B5", 1_250_000, 280_000, true),
            ("A8", 1_750_000, 280_000, true),
            ("B4A9", 2_400_000, 550_000, false),
            ("B1A12", 3_200_000, 600_000, false),
        ] {
            let mut p = make_smd_pad(id, Pt::new(x, 5_600_000), w, 1_150_000);
            p.fine_pitch = fine;
            p.shape = PadShape::RoundedRect { radius_nm: 60_000 };
            pads.push(p);
        }
        Arc::make_mut(&mut st.components).insert(
            "J1".into(),
            make_comp("J1", Layer::Top, Pt::new(20 * NM_PER_MM, 0), pads),
        );
        s1_comp(&mut st, "J2", Layer::Top, 20, 24, 2_400_000);
        s1_comp(&mut st, "R_CC1", Layer::Top, 13, 10, 800_000);
        s1_comp(&mut st, "R_CC2", Layer::Top, 27, 10, 800_000);
        s1_comp(&mut st, "R_G", Layer::Top, 20, 14, 800_000);

        Arc::make_mut(&mut st.nets).insert(
            "PWR_5A".into(),
            Net {
                name: "PWR_5A".into(),
                pads: vec![
                    PadRef::new("J1", "A4B9"),
                    PadRef::new("J1", "B4A9"),
                    PadRef::new("J2", "1"),
                ],
                class: NetClass {
                    width_nm: Some(1_900_000),
                    current_ma: Some(5_000),
                    voltage_mv: Some(5_000),
                    ..Default::default()
                },
                power_source: true,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "CC1".into(),
            Net {
                name: "CC1".into(),
                pads: vec![PadRef::new("J1", "A5"), PadRef::new("R_CC1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "CC2".into(),
            Net {
                name: "CC2".into(),
                pads: vec![PadRef::new("J1", "B5"), PadRef::new("R_CC2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![
                    PadRef::new("J1", "A1B12"),
                    PadRef::new("J1", "B1A12"),
                    PadRef::new("R_G", "1"),
                ],
                class: NetClass::default(),
                power_source: false,
            },
        );

        let res = autoroute_board(&mut st, RouteConfig::default()).unwrap();
        let rep = tracera_drc::verify_board(&st);
        assert_eq!(rep.unrouted_count(), 0, "res={} airwires={:?}", res, rep.airwires);
        let clearance_errs: Vec<_> = rep
            .drc_errors
            .iter()
            .filter(|v| {
                !matches!(
                    v.kind,
                    tracera_core::ViolationKind::LintViaAmpacity
                        | tracera_core::ViolationKind::LintPowerNeckdown
                )
            })
            .collect();
        assert!(
            clearance_errs.is_empty(),
            "8L 5A usb_c VBUS must have 0 DRC clearance/short errors, got: {:?}",
            clearance_errs
        );
        // Every PWR_5A track on Top within 1.4 mm of A4B9/B4A9 must stay necked (never 1.90 mm in pad row)
        let a4b9 = st.components["J1"].pad_world_pos(&st.components["J1"].pads[1]);
        let b4a9 = st.components["J1"].pad_world_pos(&st.components["J1"].pads[10]);
        for t in st.tracks.iter().filter(|t| t.net == "PWR_5A" && t.layer == Layer::Top) {
            let da = point_to_segment_dist_sq(a4b9, t.a, t.b);
            let db = point_to_segment_dist_sq(b4a9, t.a, t.b);
            if da < (1_400_000_i128).pow(2) || db < (1_400_000_i128).pow(2) {
                assert!(
                    t.width_nm <= 700_000,
                    "PWR_5A widened to {} nm inside USB-C pad row: {:?}",
                    t.width_nm,
                    t
                );
            }
        }
    }

    #[test]
    fn test_r6_add_via_cluster_fallback_stub_near_foreign_copper() {
        let mut st = base_board_4l(30, 20);
        // Foreign SMD pad directly north of transition via (15.0, 10.0) so a 1.48 mm stub
        // cannot fit north, while a 0.45 mm parallel-via stub fits cleanly.
        let mut foreign = make_smd_pad("1", Pt::new(0, 0), 1_150_000, 1_750_000);
        foreign.pos = Pt::new(0, 0);
        Arc::make_mut(&mut st.components).insert(
            "L1".into(),
            make_comp("L1", Layer::Top, Pt::new(15_000_000, 12_300_000), vec![foreign]),
        );
        // Foreign diagonal track on Bottom southeast of (15.0, 10.0)
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(13_500_000, 7_000_000),
            b: Pt::new(18_500_000, 12_000_000),
            width_nm: 600_000,
            net: "OTHER".into(),
            origin: CopperOrigin::Manual(None),
            locked: true,
        });
        // Foreign vertical track on Top west of (15.0, 10.0)
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(14_000_000, 5_000_000),
            b: Pt::new(14_000_000, 15_000_000),
            width_nm: 260_000,
            net: "SIG".into(),
            origin: CopperOrigin::Manual(None),
            locked: true,
        });
        let board_bb = st.outline.as_ref().unwrap().bbox();
        let active_layers = [Layer::Top, Layer::In1, Layer::In2, Layer::Bottom];
        let interner = NetInterner::new();
        let id_24v = interner.get("24V");
        let id_other = interner.get("OTHER");
        let id_sig = interner.get("SIG");
        let mut static_obs = Vec::new();
        let l1_rect = st.components["L1"].pad_world_oriented(&st.components["L1"].pads[0]);
        static_obs.push(StaticObs {
            layer_mask: 1u8 << Layer::Top.idx(),
            net_id: id_other,
            bbox: l1_rect.bbox(),
            kind: StaticObsKind::Pad(l1_rect),
            clearance_nm: 100_000,
        });
        for trk in st.tracks.iter() {
            let hw = trk.width_nm / 2;
            static_obs.push(StaticObs {
                layer_mask: 1u8 << trk.layer.idx(),
                net_id: if trk.net == "SIG" { id_sig } else { id_other },
                bbox: RectNm::new(
                    trk.a.x.min(trk.b.x) - hw,
                    trk.a.y.min(trk.b.y) - hw,
                    trk.a.x.max(trk.b.x) + hw,
                    trk.a.y.max(trk.b.y) + hw,
                ),
                kind: StaticObsKind::FixedSeg {
                    a: trk.a,
                    b: trk.b,
                    half_w: hw,
                },
                clearance_nm: 100_000,
            });
        }
        let mut static_hash = SpatialHash::new(board_bb, DEFAULT_CELL_NM);
        for (i, ob) in static_obs.iter().enumerate() {
            static_hash.insert(i as u32, ob.bbox);
        }
        let drill_hash = SpatialHash::new(board_bb, DEFAULT_CELL_NM);
        let grid = RouteGrid::new(board_bb, 250_000, active_layers.len());
        let mut dyn_grid = DynSegGrid::new(board_bb, active_layers.len());
        let mut dyn_vias = Vec::new();
        let mut scratch = Scratch::new();
        let ctx = RouteCtx {
            net: "24V",
            net_id: id_24v,
            full_w: 1_480_000,
            neck_w: 1_480_000,
            layer_widths: [1_480_000; 8],
            clr: 100_000,
            v_drill: 200_000,
            v_od: 450_000,
            is_high_current: true,
            fine_pads: &[],
            via_cost: 8,
            layer_mult: [10; 8],
            edge_clear: 300_000,
            min_pth_to_copper: 250_000,
            min_drill_diff: 250_000,
            min_drill_same: 250_000,
            min_microvia_drill_to_drill: 250_000,
            allow_stacked_microvias: false,
            max_static_extra_clear: 0,
            max_static_drill_r: 0,
            board_bb,
            is_simple_rect: true,
            outline: st.outline.as_ref().unwrap(),
            static_obs: &static_obs,
            static_hash: &static_hash,
            static_drills: &[],
            drill_hash: &drill_hash,
            via_keepouts: &[],
        };
        let mut tracks = vec![
            TrackSegment {
                layer: Layer::Bottom,
                a: Pt::new(11_000_000, 10_000_000),
                b: Pt::new(15_000_000, 10_000_000),
                width_nm: 1_480_000,
                net: "24V".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::Top,
                a: Pt::new(15_000_000, 10_000_000),
                b: Pt::new(22_000_000, 10_000_000),
                width_nm: 1_480_000,
                net: "24V".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
        ];
        let mut vias = vec![Via::through(
            Pt::new(15_000_000, 10_000_000),
            200_000,
            450_000,
            "24V".into(),
            CopperOrigin::Auto,
        )];
        let added = add_via_cluster(
            &grid,
            &ctx,
            &mut tracks,
            &mut vias,
            &[],
            cluster_vias(4_000, 200_000),
            &mut dyn_grid,
            &mut dyn_vias,
            &mut scratch,
        );
        assert!(added >= 1, "expected fallback v_od stub to place parallel via(s)");
        assert!(vias.len() >= 2);
        // Verify added stubs are strictly clear of static foreign copper
        for s in &tracks[2..] {
            assert!(
                ctx.static_seg_is_clear(&grid, s.layer, s.a, s.b, s.width_nm, &mut scratch),
                "cluster stub violates static clearance: {:?}",
                s
            );
        }
    }

    #[test]
    fn test_autoroute_board_traced_parity_and_ripup_events() {
        // Congested 2L board with a tight bottleneck channel that forces rip-up & reroute,
        // plus a bottom GND pour so `pass`, `rip`, `route`, `commit`, and `pour` are all emitted.
        let mut st = base_board(22, 16);
        let mk_hdr = |refdes: &str, x_mm: i64| {
            let pads = (0..6)
                .map(|i| make_smd_pad(&(i + 1).to_string(), Pt::new(0, (i as i64 - 2) * 1_200_000), 900_000, 600_000))
                .collect();
            make_comp(refdes, Layer::Top, Pt::new(x_mm * NM_PER_MM, 8 * NM_PER_MM), pads)
        };
        let comps = Arc::make_mut(&mut st.components);
        comps.insert("J1".into(), mk_hdr("J1", 4));
        comps.insert("J2".into(), mk_hdr("J2", 18));
        comps.insert(
            "G1".into(),
            make_comp("G1", Layer::Top, Pt::new(4 * NM_PER_MM, 2_500_000), vec![
                make_pth_pad("1", Pt::new(0, 0), 1_400_000, 700_000, true),
            ]),
        );
        comps.insert(
            "G2".into(),
            make_comp("G2", Layer::Top, Pt::new(18 * NM_PER_MM, 2_500_000), vec![
                make_pth_pad("1", Pt::new(0, 0), 1_400_000, 700_000, true),
            ]),
        );

        // Two keepout walls spanning full board height except a tight 1.6 mm central slit,
        // forcing crossing nets to contend and trigger rip-up & reroute iterations.
        let keepouts = Arc::make_mut(&mut st.keepouts);
        keepouts.push(Keepout {
            label: "WALL_TOP".into(),
            shape: KeepoutShape::Rect(RectNm::new(10_200_000, 8_800_000, 11_800_000, 16_000_000)),
            layers: KeepoutLayers::Both,
            block_copper: true,
            block_vias: true,
            block_components: false,
            block_pour: false,
            owner_ref: None,
        });
        keepouts.push(Keepout {
            label: "WALL_BOT".into(),
            shape: KeepoutShape::Rect(RectNm::new(10_200_000, 0, 11_800_000, 7_200_000)),
            layers: KeepoutLayers::Both,
            block_copper: true,
            block_vias: true,
            block_components: false,
            block_pour: false,
            owner_ref: None,
        });

        let nets = Arc::make_mut(&mut st.nets);
        // Reversed pin order across the narrow channel forces contention & rip-up iterations
        for i in 1..=6usize {
            let name = format!("SIG{}", i);
            let dst = (7 - i).to_string();
            nets.insert(
                name.clone(),
                Net {
                    name,
                    pads: vec![PadRef::new("J1", i.to_string()), PadRef::new("J2", dst)],
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        }
        nets.insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("G1", "1"), PadRef::new("G2", "1")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });

        let cfg = RouteConfig {
            ripup: 12,
            via_cost: 6.0,
            grid_nm: 250_000,
            nets: None,
            timeout_ms: Some(15_000),
            incremental: false,
        };

        let mut st_untraced = st.clone();
        let mut st_traced = st;
        let res_untraced = autoroute_board(&mut st_untraced, cfg.clone()).unwrap();

        let mut tr = TraceRecorder::new();
        tr.emit_begin("test_trace");
        let res_traced = autoroute_board_traced(&mut st_traced, cfg, Some(&mut tr)).unwrap();

        assert_eq!(res_traced, res_untraced, "traced summary must match untraced");
        assert_eq!(st_traced.tracks, st_untraced.tracks, "traced tracks must match untraced");
        assert_eq!(st_traced.vias, st_untraced.vias, "traced vias must match untraced");
        assert_eq!(st_traced.pours, st_untraced.pours, "traced pours must match untraced");
        assert_eq!(st_traced.teardrops, st_untraced.teardrops, "traced teardrops must match untraced");
        assert_eq!(
            tracera_core::board_to_ir_json_string(&st_traced, false),
            tracera_core::board_to_ir_json_string(&st_untraced, false),
            "serialized board IR must be byte-identical"
        );

        let jsonl = tr.to_jsonl();
        let mut counts: BTreeMap<String, usize> = BTreeMap::new();
        let mut phases: BTreeSet<i64> = BTreeSet::new();
        let mut rip_whys: BTreeSet<String> = BTreeSet::new();
        for (idx, line) in jsonl.lines().enumerate() {
            let j = tracera_core::json::parse_json(line).expect("valid trace JSON line");
            assert_eq!(j.get("n").unwrap().as_i64().unwrap(), idx as i64);
            let t = j.get("t").unwrap().as_str().unwrap().to_string();
            if t == "pass" {
                phases.insert(j.get("phase").unwrap().as_i64().unwrap());
            } else if t == "rip" {
                let why = j.get("why").unwrap().as_str().unwrap().to_string();
                assert!(
                    matches!(why.as_str(), "conflict" | "failed" | "replaced"),
                    "unexpected rip why: {}",
                    why
                );
                rip_whys.insert(why);
            }
            *counts.entry(t).or_default() += 1;
        }
        assert!(counts.get("pass").copied().unwrap_or(0) >= 2, "expected multiple passes (rip-up & reroute), got {:?}", counts);
        assert!(counts.get("rip").copied().unwrap_or(0) >= 1, "expected rip events on congested board, got {:?}", counts);
        assert!(counts.get("route").copied().unwrap_or(0) >= 6, "expected route attempt events, got {:?}", counts);
        assert!(counts.get("commit").copied().unwrap_or(0) >= 1, "expected final commit events, got {:?}", counts);
        assert!(counts.get("pour").copied().unwrap_or(0) >= 1, "expected final pour event, got {:?}", counts);
        assert!(phases.contains(&1), "expected Phase 1 pass, got {:?}", phases);
        assert!(!rip_whys.is_empty(), "expected non-empty rip reasons");

        // Verify incremental path parity & tracing
        let inc_cfg = RouteConfig {
            ripup: 6,
            via_cost: 6.0,
            grid_nm: 250_000,
            nets: None,
            timeout_ms: Some(10_000),
            incremental: true,
        };
        let mut st_inc_a = st_untraced.clone();
        // Strip one net's tracks to create an airwire for incremental routing
        Arc::make_mut(&mut st_inc_a.tracks).retain(|t| t.net != "SIG1");
        Arc::make_mut(&mut st_inc_a.vias).retain(|v| v.net != "SIG1");
        let mut st_inc_b = st_inc_a.clone();
        let res_inc_a = autoroute_board(&mut st_inc_a, inc_cfg.clone()).unwrap();
        let mut tr_inc = TraceRecorder::new();
        tr_inc.emit_begin("inc_trace");
        let res_inc_b = autoroute_board_traced(&mut st_inc_b, inc_cfg, Some(&mut tr_inc)).unwrap();
        assert_eq!(res_inc_a, res_inc_b, "incremental traced summary must match untraced");
        assert_eq!(
            tracera_core::board_to_ir_json_string(&st_inc_a, false),
            tracera_core::board_to_ir_json_string(&st_inc_b, false),
            "incremental traced BoardState must be byte-identical"
        );
        let inc_types: Vec<String> = tr_inc
            .to_jsonl()
            .lines()
            .map(|l| tracera_core::json::parse_json(l).unwrap().get("t").unwrap().as_str().unwrap().to_string())
            .collect();
        assert!(inc_types.iter().any(|t| t == "pass"), "expected incremental pass event: {:?}", inc_types);
        assert!(inc_types.iter().any(|t| t == "route"), "expected incremental route event: {:?}", inc_types);
        assert!(inc_types.iter().any(|t| t == "commit"), "expected incremental commit event: {:?}", inc_types);

        // Verify materialize_pours_traced & stitch_vias_traced emit pour/commit and stay parity-identical
        let mut st_pour_a = st_untraced.clone();
        Arc::make_mut(&mut st_pour_a.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: None,
            polygon: Vec::new(),
        });
        let mut st_pour_b = st_pour_a.clone();
        materialize_pours(&mut st_pour_a).unwrap();
        let mut tr_pour = TraceRecorder::new();
        tr_pour.emit_begin("pours_and_stitch");
        crate::pours::materialize_pours_traced(&mut st_pour_b, Some(&mut tr_pour)).unwrap();
        assert_eq!(st_pour_a.pours, st_pour_b.pours);

        let scfg = tracera_core::StitchConfig {
            net: "GND".into(),
            pitch_nm: 3_000_000,
        };
        let n_a = crate::pours::stitch_vias(&mut st_pour_a, scfg.clone()).unwrap();
        let n_b = crate::pours::stitch_vias_traced(&mut st_pour_b, scfg, Some(&mut tr_pour)).unwrap();
        assert_eq!(n_a, n_b);
        assert!(n_a > 0, "expected stitching vias between Top & Bottom GND pours");
        assert_eq!(st_pour_a.vias, st_pour_b.vias);
        assert_eq!(st_pour_a.pours, st_pour_b.pours);
        let pour_types: Vec<String> = tr_pour
            .to_jsonl()
            .lines()
            .map(|l| tracera_core::json::parse_json(l).unwrap().get("t").unwrap().as_str().unwrap().to_string())
            .collect();
        assert!(pour_types.iter().any(|t| t == "pour"), "expected pour events: {:?}", pour_types);
        assert!(pour_types.iter().any(|t| t == "commit"), "expected commit event after stitch_vias_traced: {:?}", pour_types);
    }

    #[test]
    fn test_deterministic_work_budget_independent_of_wall_clock() {
        // Build a congested 6-crossing board whose routing exercises multiple iterations.
        let mut base = base_board(30, 20);
        for i in 0..6_i64 {
            let l_ref = format!("L{}", i + 1);
            let r_ref = format!("R{}", i + 1);
            let y = (4 + i * 2) * NM_PER_MM;
            s1_comp(&mut base, &l_ref, Layer::Top, 5, y / NM_PER_MM, 700_000);
            s1_comp(&mut base, &r_ref, Layer::Top, 25, y / NM_PER_MM, 700_000);
            // Reverse order on the right side to force crossings & rip-up iterations.
            let target = format!("R{}", 6 - i);
            s1_net(&mut base, &format!("N{}", i + 1), &[(&l_ref, "1"), (&target, "1")], None);
        }

        // Varying valid DSL timeout_ms values that do not scale the pop budget (None, 1s, 15s)
        // must produce byte-identical routing output and identical pop/iteration counts.
        let mut st_none = base.clone();
        let mut st_1s = base.clone();
        let mut st_15s = base.clone();
        let res_none = autoroute_board(
            &mut st_none,
            RouteConfig { ripup: 10, grid_nm: 250_000, timeout_ms: None, ..Default::default() },
        )
        .unwrap();
        let res_1s = autoroute_board(
            &mut st_1s,
            RouteConfig { ripup: 10, grid_nm: 250_000, timeout_ms: Some(1_000), ..Default::default() },
        )
        .unwrap();
        let res_15s = autoroute_board(
            &mut st_15s,
            RouteConfig { ripup: 10, grid_nm: 250_000, timeout_ms: Some(15_000), ..Default::default() },
        )
        .unwrap();

        assert_eq!(res_none, res_1s, "1s timeout_ms must not alter deterministic pop-budget routing");
        assert_eq!(res_none, res_15s, "15s timeout_ms must match default pop-budget routing");
        let ir_none = tracera_core::board_to_ir_json_string(&st_none, false);
        assert_eq!(ir_none, tracera_core::board_to_ir_json_string(&st_1s, false));
        assert_eq!(ir_none, tracera_core::board_to_ir_json_string(&st_15s, false));

        // Strict deterministic pop-budget cap must bound search reproducibly by integer counters.
        let tight = PopBudgets {
            pair_pop_cap: 20,
            global_pop_limit: 40,
            pf_pop_limit: Some(40),
            p3_pop_limit: Some(40),
            budget_scale_pct: 100,
        };
        let mut st_tight_a = base.clone();
        let mut st_tight_b = base;
        let res_a = autoroute_board_with_budgets(
            &mut st_tight_a,
            RouteConfig { ripup: 5, grid_nm: 250_000, ..Default::default() },
            None,
            true,
            Some(tight),
        )
        .unwrap();
        let res_b = autoroute_board_with_budgets(
            &mut st_tight_b,
            RouteConfig { ripup: 5, grid_nm: 250_000, ..Default::default() },
            None,
            true,
            Some(tight),
        )
        .unwrap();
        assert_eq!(res_a, res_b, "tight pop budget must terminate identically on repeated runs");
        assert!(
            res_a.contains("work budget exhausted"),
            "tight pop cap must report deterministic work budget exhaustion, got: {res_a}"
        );
        assert_eq!(
            tracera_core::board_to_ir_json_string(&st_tight_a, false),
            tracera_core::board_to_ir_json_string(&st_tight_b, false)
        );
    }

    #[test]
    fn test_emergency_wall_clock_abort_returns_err_not_partial() {
        // Normal / default timeouts get a generous emergency ceiling >= 60 s.
        assert_eq!(emergency_timeout_ms(None, 15_000), 60_000);
        assert_eq!(emergency_timeout_ms(Some(1_000), 1_000), 60_000);
        assert_eq!(emergency_timeout_ms(Some(15_000), 15_000), 60_000);
        assert_eq!(emergency_timeout_ms(Some(30_000), 30_000), 120_000);
        // Sub-second test overrides are honored directly for deterministic abort testing.
        assert_eq!(emergency_timeout_ms(Some(0), 0), 0);
        assert_eq!(emergency_timeout_ms(Some(1), 1), 1);

        #[cfg(not(target_arch = "wasm32"))]
        {
            let mut st = base_board(30, 20);
            s1_comp(&mut st, "R1", Layer::Top, 5, 10, 800_000);
            s1_comp(&mut st, "R2", Layer::Top, 25, 10, 800_000);
            s1_net(&mut st, "SIG", &[("R1", "1"), ("R2", "1")], None);
            let before_ir = tracera_core::board_to_ir_json_string(&st, false);

            // Hitting the emergency wall-clock guard must return Err, NEVER a silently degraded Ok(partial).
            let err = autoroute_board(
                &mut st,
                RouteConfig { timeout_ms: Some(0), ..Default::default() },
            )
            .expect_err("emergency wall-clock guard must return Err, not Ok(partial)");
            assert!(
                err.msg.contains("emergency wall-clock timeout exceeded"),
                "unexpected error message: {}",
                err.msg
            );
            assert_eq!(
                tracera_core::board_to_ir_json_string(&st, false),
                before_ir,
                "emergency abort must leave board state cleanly restored"
            );

            // Incremental mode must also propagate emergency timeout Err (never swallow into partial Ok).
            let inc_err = autoroute_board(
                &mut st,
                RouteConfig { timeout_ms: Some(0), incremental: true, ..Default::default() },
            )
            .expect_err("incremental autoroute must propagate emergency wall-clock Err");
            assert!(
                inc_err.msg.contains("emergency wall-clock timeout exceeded"),
                "unexpected incremental error message: {}",
                inc_err.msg
            );
            assert_eq!(
                tracera_core::board_to_ir_json_string(&st, false),
                before_ir,
                "incremental emergency abort must leave board state cleanly restored"
            );
        }
    }
}
