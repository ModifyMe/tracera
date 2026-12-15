//! Incremental rip-up & reroute (`autoroute(incremental=true)`).
//!
//! Already-routed nets stay exactly as they are (their copper is a static obstacle of the main
//! router via `RouteConfig::nets`); only nets with unrouted airwires — including GND pour pockets
//! that ended up disconnected — are routed. If a net is still blocked after two attempts, a
//! minimum-crossing search between its airwire endpoints names the 1..=3 foreign nets whose
//! movable copper walls it off; those nets are ripped up and negotiated together with the
//! unrouted ones. Every candidate is verified and the board only changes if the result is
//! strictly better with no DRC / ERC regression and no previously routed net left unrouted;
//! otherwise the original board is restored (transactional rollback).

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::Arc;

use tracera_core::{
    point_in_polygon, point_to_oriented_roundrect_dist, point_to_segment_dist_sq, BoardState,
    CopperOrigin, CoreError, Pt, RouteConfig, VerifyReport, MAX_RIPUP,
};

use crate::pours::materialize_pours;
use crate::router::autoroute_board;

/// At most this many foreign nets are ripped up for one incremental pass.
const MAX_BLOCKERS: usize = 3;
/// Crossing penalty (in grid steps) of entering a foreign net's movable copper.
const CROSS_COST: u32 = 400;
const VIA_COST: u32 = 4;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Key {
    unrouted: usize,
    drc: usize,
    erc: usize,
}

fn key_of(rep: &VerifyReport) -> Key {
    Key {
        unrouted: rep.unrouted_count(),
        drc: rep.drc_count(),
        erc: rep.erc_count(),
    }
}

/// Sorted, de-duplicated names of nets with airwires.
fn unrouted_nets(rep: &VerifyReport) -> Vec<String> {
    let mut v: Vec<String> = rep.airwires.iter().map(|a| a.net.clone()).collect();
    tracera_core::compact_sort(&mut v);
    v.dedup();
    v
}

/// Copper that incremental rip-up may move: unlocked router / manual tracks & vias.
fn movable(origin: &CopperOrigin, locked: bool) -> bool {
    !locked && matches!(origin, CopperOrigin::Auto | CopperOrigin::Manual(_))
}

#[inline(never)]
pub(crate) fn autoroute_incremental(
    state: &mut BoardState,
    cfg: &RouteConfig,
) -> Result<String, CoreError> {
    if state.pours_dirty {
        materialize_pours(state)?;
    }
    let base = tracera_drc::verify_board(state);
    let base_key = key_of(&base);
    let selected = |n: &str| cfg.nets.as_ref().is_none_or(|ns| ns.iter().any(|x| x == n));
    let base_unrouted = unrouted_nets(&base);
    let targets: Vec<String> = base_unrouted.iter().filter(|n| selected(n)).cloned().collect();
    if targets.is_empty() {
        return Ok(format!("incremental: nothing to route ({} unrouted)", base_key.unrouted));
    }
    let snapshot = state.clone();
    let mut best: Option<(Key, BoardState, String)> = None;
    let mut last_rep = base.clone();

    // A candidate is admissible iff nothing regresses: DRC / ERC not worse and every net still
    // unrouted was already unrouted before (ripped-up blockers must come back fully routed).
    let consider = |st: BoardState, rep: &VerifyReport, note: String, best: &mut Option<(Key, BoardState, String)>| {
        let k = key_of(rep);
        let ok = k.drc <= base_key.drc
            && k.erc <= base_key.erc
            && rep.airwires.iter().all(|a| base_unrouted.contains(&a.net))
            && k < base_key;
        if ok && best.as_ref().is_none_or(|(bk, _, _)| k < *bk) {
            *best = Some((k, st, note));
        }
    };

    let run = |nets: &[String], ripup: usize, via_cost: f64, rip: &[String]| -> Result<(BoardState, VerifyReport), CoreError> {
        let mut st = snapshot.clone();
        if !rip.is_empty() {
            let hit = |n: &str| rip.iter().any(|r| r == n);
            Arc::make_mut(&mut st.tracks).retain(|t| !(hit(&t.net) && movable(&t.origin, t.locked)));
            Arc::make_mut(&mut st.vias).retain(|v| !(hit(&v.net) && movable(&v.origin, v.locked)));
        }
        let sub = RouteConfig {
            ripup,
            via_cost,
            grid_nm: cfg.grid_nm,
            nets: Some(nets.to_vec()),
            timeout_ms: cfg.timeout_ms,
            incremental: false,
        };
        autoroute_board(&mut st, sub)?;
        let rep = tracera_drc::verify_board(&st);
        Ok((st, rep))
    };

    // Attempts 1 & 2: unrouted nets only (2nd: more negotiation, cheaper vias).
    let attempts = [
        (cfg.ripup, cfg.via_cost),
        ((cfg.ripup * 2).min(MAX_RIPUP), (cfg.via_cost * 0.5).max(1.0)),
    ];
    for (i, &(ripup, via_cost)) in attempts.iter().enumerate() {
        let (st, rep) = run(&targets, ripup, via_cost, &[])?;
        let done = rep.airwires.is_empty();
        consider(st, &rep, format!("attempt {}", i + 1), &mut best);
        last_rep = rep;
        if done && best.is_some() {
            break;
        }
    }

    // Attempt 3: targeted rip-up of the foreign nets walling off what is still unrouted.
    let mut ripped: Vec<String> = Vec::new();
    if best.as_ref().is_none_or(|(k, _, _)| k.unrouted > 0) {
        let still = unrouted_nets(&last_rep);
        let wires: Vec<(String, Pt, Pt)> = base
            .airwires
            .iter()
            .filter(|a| still.contains(&a.net) && targets.contains(&a.net))
            .map(|a| (a.net.clone(), a.a, a.b))
            .collect();
        ripped = find_blockers(&snapshot, &wires, &targets);
        if !ripped.is_empty() {
            let mut nets = targets.clone();
            nets.extend(ripped.iter().cloned());
            tracera_core::compact_sort(&mut nets);
            let (st, rep) = run(&nets, (cfg.ripup * 2).min(MAX_RIPUP), cfg.via_cost, &ripped)?;
            consider(st, &rep, format!("ripped up {}", ripped.join(", ")), &mut best);
        }
    }

    match best {
        Some((k, st, note)) => {
            *state = st;
            Ok(format!(
                "incremental: {} net(s) [{}], {}; unrouted {} -> {}, DRC {} -> {}",
                targets.len(),
                targets.join(", "),
                note,
                base_key.unrouted,
                k.unrouted,
                base_key.drc,
                k.drc
            ))
        }
        None => {
            *state = snapshot;
            Ok(format!(
                "incremental: no improvement on [{}]{} (rolled back; {} unrouted)",
                targets.join(", "),
                if ripped.is_empty() { String::new() } else { format!(", tried ripping up {}", ripped.join(", ")) },
                base_key.unrouted
            ))
        }
    }
}

/// Coarse multi-layer grid search for each blocked airwire: fixed copper (pads, locked / thermal
/// / stitch copper, board edge) is impassable, movable foreign copper costs `CROSS_COST` per
/// crossing. Returns up to `MAX_BLOCKERS` foreign nets crossed most often (ties by name).
#[inline(never)]
fn find_blockers(state: &BoardState, wires: &[(String, Pt, Pt)], targets: &[String]) -> Vec<String> {
    let Some(outline) = state.outline.as_ref() else {
        return Vec::new();
    };
    if wires.is_empty() {
        return Vec::new();
    }
    let bb = outline.bbox();
    let area = (bb.width() as i128 * bb.height() as i128).max(1);
    let mut cell: i64 = 100_000;
    while area / (cell as i128 * cell as i128) > 250_000 {
        cell += 25_000;
    }
    let nx = (bb.width() / cell + 1) as usize;
    let ny = (bb.height() / cell + 1) as usize;
    let layers = state.active_layers();
    let nl = layers.len();
    let n = nx * ny;
    let centre = |i: usize| Pt::new(bb.min_x + (i % nx) as i64 * cell + cell / 2, bb.min_y + (i / nx) as i64 * cell + cell / 2);

    // Net ids: 1-based index into `names`; fixed[] uses u16::MAX for "no net / edge".
    let names: Vec<&str> = state.nets.keys().map(|s| s.as_str()).collect();
    let id_of = |s: &str| names.binary_search(&s).map(|i| i as u16 + 1).unwrap_or(u16::MAX);
    let mut fixed = vec![0u16; n * nl];
    let mut ripp = vec![0u16; n * nl];

    let tw = targets.iter().map(|t| state.net_trace_width(t)).max().unwrap_or(200_000);
    let clr = state.rules.min_clearance_nm;
    // Mark cells whose centre lies within `r` of the shape (distance fn) on the given layer mask.
    let paint = |grid: &mut [u16], lmask: u8, id: u16, x0: i64, y0: i64, x1: i64, y1: i64, dist: &dyn Fn(Pt) -> i64| {
        let cx0 = ((x0 - bb.min_x) / cell).max(0) as usize;
        let cy0 = ((y0 - bb.min_y) / cell).max(0) as usize;
        let cx1 = (((x1 - bb.min_x) / cell).max(0) as usize).min(nx - 1);
        let cy1 = (((y1 - bb.min_y) / cell).max(0) as usize).min(ny - 1);
        for cy in cy0..=cy1 {
            for cx in cx0..=cx1 {
                let i = cy * nx + cx;
                if dist(centre(i)) <= 0 {
                    for (li, l) in layers.iter().enumerate() {
                        if lmask & (1 << l.idx()) != 0 {
                            grid[li * n + i] = id;
                        }
                    }
                }
            }
        }
    };

    // Board edge.
    for i in 0..n {
        if !point_in_polygon(centre(i), &outline.outer) {
            for li in 0..nl {
                fixed[li * n + i] = u16::MAX;
            }
        }
    }
    // Pads (raw copper: the search must stay permissive around fine-pitch pins).
    for comp in state.components.values() {
        for pad in comp.pads.iter().filter(|p| p.has_copper()) {
            let id = state.pad_net(&comp.refdes, &pad.id).map_or(u16::MAX, id_of);
            let mut lmask = 0u8;
            for l in layers {
                if pad.occupies_layer(*l, comp.side) {
                    lmask |= 1 << l.idx();
                }
            }
            let rect = comp.pad_world_oriented(pad);
            let b = rect.bbox();
            paint(&mut fixed, lmask, id, b.min_x, b.min_y, b.max_x, b.max_y, &|p| point_to_oriented_roundrect_dist(p, &rect));
        }
    }
    // Tracks & vias: movable foreign copper is inflated by clearance + half the new track width.
    let lc = state.layer_count();
    for t in state.tracks.iter() {
        let id = id_of(&t.net);
        let mv = movable(&t.origin, t.locked);
        let r = t.width_nm / 2 + if mv { clr + tw / 2 } else { 0 };
        let (a, b) = (t.a, t.b);
        let grid = if mv { &mut ripp } else { &mut fixed };
        let r2 = r as i128 * r as i128;
        paint(grid, 1 << t.layer.idx(), id, a.x.min(b.x) - r, a.y.min(b.y) - r, a.x.max(b.x) + r, a.y.max(b.y) + r, &|p| {
            if point_to_segment_dist_sq(p, a, b) <= r2 { 0 } else { 1 }
        });
    }
    let n_board_vias = state.vias.len();
    for (vi, v) in state.all_vias().iter().enumerate() {
        let id = id_of(&v.net);
        let mv = vi < n_board_vias && movable(&v.origin, v.locked);
        let r = v.outer_dia_nm / 2 + if mv { clr + tw / 2 } else { 0 };
        let mut lmask = 0u8;
        for l in layers {
            if v.spans_layer(*l, lc) {
                lmask |= 1 << l.idx();
            }
        }
        let c = v.pos;
        let r2 = r as i128 * r as i128;
        let grid = if mv { &mut ripp } else { &mut fixed };
        paint(grid, lmask, id, c.x - r, c.y - r, c.x + r, c.y + r, &|p| {
            if tracera_core::dist_sq128(p, c) <= r2 { 0 } else { 1 }
        });
    }

    let cell_of = |p: Pt| -> usize {
        let cx = (((p.x - bb.min_x) / cell).max(0) as usize).min(nx - 1);
        let cy = (((p.y - bb.min_y) / cell).max(0) as usize).min(ny - 1);
        cy * nx + cx
    };
    let mut crossings = vec![0u32; names.len() + 1];
    let mut dist = vec![u32::MAX; n * nl];
    let mut parent = vec![u32::MAX; n * nl];
    for (net, a, b) in wires.iter().take(8) {
        let me = id_of(net);
        let (sa, sb) = (cell_of(*a), cell_of(*b));
        dist.fill(u32::MAX);
        parent.fill(u32::MAX);
        let mut heap = BinaryHeap::new();
        for li in 0..nl {
            dist[li * n + sa] = 0;
            heap.push(Reverse((0u32, (li * n + sa) as u32)));
        }
        let passable = |s: usize| s % n == sb || s % n == sa || fixed[s] == 0 || fixed[s] == me;
        let mut goal = None;
        while let Some(Reverse((d, s))) = heap.pop() {
            let s = s as usize;
            if d > dist[s] {
                continue;
            }
            let (li, i) = (s / n, s % n);
            if i == sb {
                goal = Some(s);
                break;
            }
            let (cx, cy) = (i % nx, i / nx);
            let own = |t: usize| if ripp[t] == me { 0 } else { ripp[t] };
            let mut relax = |t: usize, step: u32, heap: &mut BinaryHeap<Reverse<(u32, u32)>>| {
                if !passable(t) {
                    return;
                }
                let o = own(t);
                let nd = d + step + if o != 0 && o != own(s) { CROSS_COST } else { 0 };
                if nd < dist[t] {
                    dist[t] = nd;
                    parent[t] = s as u32;
                    heap.push(Reverse((nd, t as u32)));
                }
            };
            let base = li * n;
            if cx > 0 { relax(base + i - 1, 1, &mut heap); }
            if cx + 1 < nx { relax(base + i + 1, 1, &mut heap); }
            if cy > 0 { relax(base + i - nx, 1, &mut heap); }
            if cy + 1 < ny { relax(base + i + nx, 1, &mut heap); }
            for lj in 0..nl {
                if lj != li && passable(lj * n + i) && passable(s) {
                    relax(lj * n + i, VIA_COST, &mut heap);
                }
            }
        }
        // Walk back, counting entries into each foreign net's movable copper.
        let mut s = match goal { Some(g) => g, None => continue };
        let mut prev_owner = 0u16;
        loop {
            let o = if ripp[s] == me { 0 } else { ripp[s] };
            if o != 0 && o != prev_owner {
                if let Some(c) = crossings.get_mut(o as usize) {
                    *c += 1;
                }
            }
            prev_owner = o;
            let p = parent[s];
            if p == u32::MAX {
                break;
            }
            s = p as usize;
        }
    }
    // Most crossings first; `names` is sorted, so ties resolve by net name.
    let mut ranked: Vec<(Reverse<u32>, usize)> = (1..crossings.len())
        .filter(|&i| crossings[i] > 0 && !targets.iter().any(|t| t == names[i - 1]))
        .map(|i| (Reverse(crossings[i]), i))
        .collect();
    tracera_core::compact_sort(&mut ranked);
    ranked.iter().take(MAX_BLOCKERS).map(|&(_, i)| names[i - 1].to_string()).collect()
}
