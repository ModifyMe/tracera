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
    CopperOrigin, CoreError, OrientedRoundRect, Pt, RectNm, RipWhy, RouteConfig, TraceRecorder,
    VerifyReport, MAX_RIPUP,
};

use crate::pours::{materialize_pours, trace_pours};
use crate::router::{autoroute_board_inner, trace_final_route_state};

/// At most this many foreign nets are ripped up for one incremental pass.
const MAX_BLOCKERS: usize = 3;
/// Crossing penalty (in grid steps) of entering a foreign net's movable copper.
const CROSS_COST: u32 = 400;
const VIA_COST: u32 = 4;

/// `(unrouted, drc, erc)`, compared lexicographically.
type Key = (usize, usize, usize);

fn key_of(rep: &VerifyReport) -> Key {
    (rep.unrouted_count(), rep.drc_count(), rep.erc_count())
}

/// Sorted, de-duplicated names of nets with airwires.
fn unrouted_nets(rep: &VerifyReport) -> Vec<String> {
    let mut v: Vec<String> = rep.airwires.iter().map(|a| a.net.clone()).collect();
    tracera_core::compact_sort(&mut v);
    v.dedup();
    v
}

/// Add the other half of every diff pair with a member in `v` (a pair is only coupled when both
/// halves are routed together); sorted, de-duplicated.
fn with_pair_partners(state: &BoardState, v: &mut Vec<String>) {
    for dp in state.diff_pairs.iter() {
        for (a, b) in [(&dp.net_p, &dp.net_n), (&dp.net_n, &dp.net_p)] {
            if v.contains(a) && !v.contains(b) {
                v.push(b.clone());
            }
        }
    }
    tracera_core::compact_sort(v);
    v.dedup();
}

/// Copper that incremental rip-up may move: unlocked router / manual tracks & vias.
fn movable(origin: &CopperOrigin, locked: bool) -> bool {
    !locked && matches!(origin, CopperOrigin::Auto | CopperOrigin::Manual(_))
}

#[inline(never)]
fn trace_incremental_rips(tr: &mut TraceRecorder, ripped: &[String], iter: u32) {
    for net in ripped {
        tr.emit_rip(net, iter, RipWhy::Conflict);
    }
}

#[inline(never)]
pub(crate) fn autoroute_incremental_traced(
    state: &mut BoardState,
    cfg: &RouteConfig,
    mut trace: Option<&mut TraceRecorder>,
) -> Result<String, CoreError> {
    let pours_refreshed = if state.pours_dirty {
        materialize_pours(state)?;
        true
    } else {
        false
    };
    let base = tracera_drc::verify_board(state);
    let base_key = key_of(&base);
    let base_unrouted = unrouted_nets(&base);
    let targets: Vec<String> = base_unrouted
        .iter()
        .filter(|n| cfg.nets.as_ref().is_none_or(|ns| ns.contains(n)))
        .cloned()
        .collect();
    if targets.is_empty() {
        if pours_refreshed {
            if let Some(tr) = trace {
                trace_pours(tr, state);
            }
        }
        return Ok(format!("incremental: nothing to route ({} unrouted)", base_key.0));
    }
    let snapshot = state.clone();
    let mut best: Option<(Key, BoardState, bool)> = None;
    let mut still = targets.clone();
    let mut ripped: Vec<String> = Vec::new();
    // Attempts 1 & 2: unrouted nets only (2nd: more negotiation, cheaper vias); attempt 3:
    // targeted rip-up of the foreign nets walling off what is still unrouted.
    for attempt in 0..3 {
        if attempt == 2 {
            let wires: Vec<(String, Pt, Pt)> = base
                .airwires
                .iter()
                .filter(|a| still.contains(&a.net) && targets.contains(&a.net))
                .map(|a| (a.net.clone(), a.a, a.b))
                .collect();
            ripped = find_blockers(&snapshot, &wires, &targets);
            if ripped.is_empty() {
                break;
            }
            with_pair_partners(&snapshot, &mut ripped);
            if let Some(tr) = trace.as_deref_mut() {
                trace_incremental_rips(tr, &ripped, (attempt + 1) as u32);
            }
        }
        let mut st = snapshot.clone();
        let hit = |n: &String| ripped.contains(n);
        Arc::make_mut(&mut st.tracks).retain(|t| !(hit(&t.net) && movable(&t.origin, t.locked)));
        Arc::make_mut(&mut st.vias).retain(|v| !(hit(&v.net) && movable(&v.origin, v.locked)));
        // The router strips unlocked Auto/Stitch copper of selected nets:
        // - Always pin user Stitch vias so "untouched" really means untouched.
        // - On attempt 0, also pin existing Auto tracks/vias of `targets` so already-connected
        //   pairs on partially routed nets are preserved & seeded rather than ripped up!
        let preserve_targets = attempt == 0;
        let pinned_vias: Vec<(String, Pt, CopperOrigin)> = st
            .vias
            .iter()
            .filter(|v| {
                !v.locked
                    && (v.origin == CopperOrigin::Stitch
                        || (preserve_targets
                            && v.origin == CopperOrigin::Auto
                            && targets.contains(&v.net)))
            })
            .map(|v| (v.net.clone(), v.pos, v.origin.clone()))
            .collect();
        let pinned_tracks: Vec<(String, tracera_core::Layer, Pt, Pt)> = if preserve_targets {
            st.tracks
                .iter()
                .filter(|t| !t.locked && t.origin == CopperOrigin::Auto && targets.contains(&t.net))
                .map(|t| (t.net.clone(), t.layer, t.a, t.b))
                .collect()
        } else {
            Vec::new()
        };
        let pin = |st: &mut BoardState, lock: bool| {
            for v in Arc::make_mut(&mut st.vias).iter_mut() {
                if v.locked != lock
                    && pinned_vias
                        .iter()
                        .any(|(n, p, o)| *n == v.net && *p == v.pos && *o == v.origin)
                {
                    v.locked = lock;
                }
            }
            if !pinned_tracks.is_empty() {
                for t in Arc::make_mut(&mut st.tracks).iter_mut() {
                    if t.origin == CopperOrigin::Auto
                        && t.locked != lock
                        && pinned_tracks
                            .iter()
                            .any(|(n, l, a, b)| *n == t.net && *l == t.layer && *a == t.a && *b == t.b)
                    {
                        t.locked = lock;
                    }
                }
            }
        };
        pin(&mut st, true);
        let mut nets = targets.clone();
        nets.extend(ripped.iter().cloned());
        with_pair_partners(&snapshot, &mut nets);
        let routed = autoroute_board_inner(
            &mut st,
            RouteConfig {
                ripup: if attempt == 0 { cfg.ripup } else { (cfg.ripup * 2).min(MAX_RIPUP) },
                via_cost: if attempt == 1 { (cfg.via_cost * 0.5).max(1.0) } else { cfg.via_cost },
                grid_nm: cfg.grid_nm,
                nets: Some(nets),
                timeout_ms: cfg.timeout_ms,
                incremental: false,
            },
            trace.as_deref_mut(),
            false,
        );
        if let Err(e) = routed {
            // Never silently degrade to an earlier attempt on an emergency wall-clock abort —
            // propagate the error so slow/paused machines never produce nondeterministic results.
            if e.msg.contains("emergency wall-clock timeout") {
                *state = snapshot;
                return Err(e);
            }
            // Keep an admissible earlier attempt rather than losing it to a later failure.
            if best.is_some() {
                break;
            }
            return Err(e);
        }
        pin(&mut st, false);
        let rep = tracera_drc::verify_board(&st);
        let k = key_of(&rep);
        // Admissible iff nothing regresses: DRC / ERC not worse and every net still unrouted
        // was already unrouted before (ripped-up blockers must come back fully routed).
        if k < base_key
            && k.1 <= base_key.1
            && k.2 <= base_key.2
            && rep.airwires.iter().all(|a| base_unrouted.contains(&a.net))
            && best.as_ref().is_none_or(|b| k < b.0)
        {
            best = Some((k, st, attempt == 2));
        }
        if best.as_ref().is_some_and(|b| b.0 .0 == 0) {
            break;
        }
        still = unrouted_nets(&rep);
    }
    let nets_s = targets.join(", ");
    let (final_unrouted, msg) = match best {
        Some((k, st, rip)) => {
            *state = st;
            let note = if rip { format!(", ripped up {}", ripped.join(", ")) } else { String::new() };
            (
                k.0,
                format!(
                    "incremental: [{nets_s}]{note}; unrouted {} -> {}, DRC {} -> {}",
                    base_key.0, k.0, base_key.1, k.1
                ),
            )
        }
        None => {
            *state = snapshot;
            (
                base_key.0,
                format!("incremental: no improvement on [{nets_s}] (rolled back; {} unrouted)", base_key.0),
            )
        }
    };
    if let Some(tr) = trace {
        trace_final_route_state(tr, state, None, final_unrouted > 0);
    }
    Ok(msg)
}

/// Coarse multi-layer grid search for each blocked airwire: fixed copper (pads, locked / thermal
/// / stitch copper, board edge) is impassable, movable foreign copper costs `CROSS_COST` per
/// crossing. Returns up to `MAX_BLOCKERS` foreign nets crossed most often (ties by name).
#[inline(never)]
fn find_blockers(state: &BoardState, wires: &[(String, Pt, Pt)], targets: &[String]) -> Vec<String> {
    let Some(outline) = state.outline.as_ref() else {
        return Vec::new();
    };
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
    let cell_of = |p: Pt| -> usize {
        let cx = (((p.x - bb.min_x) / cell).max(0) as usize).min(nx - 1);
        let cy = (((p.y - bb.min_y) / cell).max(0) as usize).min(ny - 1);
        cy * nx + cx
    };

    // Net ids: 1-based index into the sorted `names`; u16::MAX = no net / board edge.
    let names: Vec<&str> = state.nets.keys().map(|s| s.as_str()).collect();
    let id_of = |s: &str| names.binary_search(&s).map(|i| i as u16 + 1).unwrap_or(u16::MAX);
    let lmask_of = |f: &dyn Fn(tracera_core::Layer) -> bool| layers.iter().fold(0u8, |m, l| if f(*l) { m | 1 << l.idx() } else { m });

    // Obstacles: (layer mask, net id, movable, segment a-b of radius r | pad rect). Pads are raw
    // copper (keeps the search permissive around fine-pitch pins); movable copper is inflated
    // by clearance + half the new track width.
    let tw = targets.iter().map(|t| state.net_trace_width(t)).max().unwrap_or(200_000);
    let grow = state.rules.min_clearance_nm + tw / 2;
    type Ob = (u8, u16, bool, Pt, Pt, i64, Option<OrientedRoundRect>);
    let mut obs: Vec<Ob> = Vec::new();
    for comp in state.components.values() {
        for pad in comp.pads.iter().filter(|p| p.has_copper()) {
            let id = state.pad_net(&comp.refdes, &pad.id).map_or(u16::MAX, id_of);
            let rr = comp.pad_world_oriented(pad);
            obs.push((lmask_of(&|l| pad.occupies_layer(l, comp.side)), id, false, rr.center, rr.center, 0, Some(rr)));
        }
    }
    for t in state.tracks.iter() {
        let mv = movable(&t.origin, t.locked);
        let r = t.width_nm / 2 + if mv { grow } else { 0 };
        obs.push((1 << t.layer.idx(), id_of(&t.net), mv, t.a, t.b, r, None));
    }
    let (lc, n_board_vias) = (state.layer_count(), state.vias.len());
    for (vi, v) in state.all_vias().iter().enumerate() {
        let mv = vi < n_board_vias && movable(&v.origin, v.locked);
        let r = v.outer_dia_nm / 2 + if mv { grow } else { 0 };
        obs.push((lmask_of(&|l| v.spans_layer(l, lc)), id_of(&v.net), mv, v.pos, v.pos, r, None));
    }

    let mut fixed = vec![0u16; n * nl];
    let mut ripp = vec![0u16; n * nl];
    for i in 0..n {
        if !point_in_polygon(centre(i), &outline.outer) {
            for li in 0..nl {
                fixed[li * n + i] = u16::MAX;
            }
        }
    }
    for (lmask, id, mv, a, b, r, rr) in &obs {
        let bx = rr.map_or_else(
            || RectNm::new(a.x.min(b.x) - r, a.y.min(b.y) - r, a.x.max(b.x) + r, a.y.max(b.y) + r),
            |q| q.bbox(),
        );
        let (c0, c1) = (cell_of(Pt::new(bx.min_x, bx.min_y)), cell_of(Pt::new(bx.max_x, bx.max_y)));
        let grid = if *mv { &mut ripp } else { &mut fixed };
        for cy in c0 / nx..=c1 / nx {
            for cx in c0 % nx..=c1 % nx {
                let i = cy * nx + cx;
                let p = centre(i);
                let hit = match rr {
                    Some(q) => point_to_oriented_roundrect_dist(p, q) <= 0,
                    None => point_to_segment_dist_sq(p, *a, *b) <= *r as i128 * *r as i128,
                };
                if hit {
                    for (li, l) in layers.iter().enumerate() {
                        if lmask & (1 << l.idx()) != 0 {
                            grid[li * n + i] = *id;
                        }
                    }
                }
            }
        }
    }

    let mut crossings = vec![0u32; names.len() + 1];
    let mut dist = vec![u32::MAX; n * nl];
    let mut parent = vec![u32::MAX; n * nl];
    for (net, a, b) in wires.iter().take(8) {
        let me = id_of(net);
        let (sa, sb) = (cell_of(*a), cell_of(*b));
        let own = |t: usize| if ripp[t] == me { 0 } else { ripp[t] };
        let passable = |s: usize| s % n == sb || s % n == sa || fixed[s] == 0 || fixed[s] == me;
        dist.fill(u32::MAX);
        parent.fill(u32::MAX);
        let mut heap = BinaryHeap::new();
        for li in 0..nl {
            dist[li * n + sa] = 0;
            heap.push(Reverse((0u32, (li * n + sa) as u32)));
        }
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
            let planar = [(cx > 0, i.wrapping_sub(1)), (cx + 1 < nx, i + 1), (cy > 0, i.wrapping_sub(nx)), (cy + 1 < ny, i + nx)];
            let steps = planar
                .into_iter()
                .filter(|p| p.0)
                .map(|(_, j)| (li * n + j, 1))
                .chain((0..nl).filter(|&lj| lj != li && passable(s)).map(|lj| (lj * n + i, VIA_COST)));
            for (t, step) in steps {
                if !passable(t) {
                    continue;
                }
                let o = own(t);
                let nd = d + step + if o != 0 && o != own(s) { CROSS_COST } else { 0 };
                if nd < dist[t] {
                    dist[t] = nd;
                    parent[t] = s as u32;
                    heap.push(Reverse((nd, t as u32)));
                }
            }
        }
        // Walk back, counting entries into each foreign net's movable copper.
        let (mut s, mut prev) = (goal.map_or(u32::MAX, |g| g as u32), 0u16);
        while s != u32::MAX {
            let o = own(s as usize);
            if o != 0 && o != prev {
                if let Some(c) = crossings.get_mut(o as usize) {
                    *c += 1;
                }
            }
            prev = o;
            s = parent[s as usize];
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
