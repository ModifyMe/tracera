//! Union-Find physical copper connectivity verifier over final pads, tracks,
//! vias, materialized i_overlay pour polygons, and accepted penetrating thermal spokes (§5.4).

use tracera_core::{
    cross128, dist_sq128, dot128, isqrt128, point_in_polygon, point_to_oriented_roundrect_dist,
    point_to_segment_dist_sq, segment_to_oriented_roundrect_dist, segment_to_segment_dist_sq,
    Airwire, BoardState, Layer, OrientedRoundRect, PourShape, Pt,
};

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}

#[derive(Clone)]
enum CopperNode {
    Pad {
        layer_mask: u8,
        rect: OrientedRoundRect,
        pos: Pt,
    },
    Track {
        layer: Layer,
        a: Pt,
        b: Pt,
        half_w: i64,
    },
    Via {
        pos: Pt,
        r: i64,
        layer_mask: u8,
    },
    Pour {
        layer: Layer,
        shape: PourShape,
        bbox: tracera_core::RectNm,
    },
}

#[inline]
fn layer_idx(l: Layer) -> usize {
    l.idx()
}

fn point_on_ring(p: Pt, ring: &[Pt]) -> bool {
    let n = ring.len();
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        if cross128(b.x - a.x, b.y - a.y, p.x - a.x, p.y - a.y) == 0
            && p.x >= a.x.min(b.x)
            && p.x <= a.x.max(b.x)
            && p.y >= a.y.min(b.y)
            && p.y <= a.y.max(b.y)
        {
            return true;
        }
    }
    false
}

/// Strictly interior to `shape.outer` and strictly outside every hole (boundary-exclusive).
fn point_in_pour(p: Pt, shape: &PourShape) -> bool {
    if !point_in_polygon(p, &shape.outer) || point_on_ring(p, &shape.outer) {
        return false;
    }
    for hole in &shape.holes {
        if point_in_polygon(p, hole) {
            return false;
        }
    }
    true
}

fn segment_touches_pour(a: Pt, b: Pt, half_w: i64, shape: &PourShape) -> bool {
    if half_w <= 0 {
        return false;
    }
    let mid = Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2);
    if point_in_pour(a, shape) || point_in_pour(b, shape) || point_in_pour(mid, shape) {
        return true;
    }
    // Check if segment strictly overlaps outer polygon boundary or any hole boundary (< half_w)
    let n = shape.outer.len();
    if n < 3 {
        return false;
    }
    let hw2 = (half_w as i128) * (half_w as i128);
    for i in 0..n {
        let p0 = shape.outer[i];
        let p1 = shape.outer[(i + 1) % n];
        if segment_to_segment_dist_sq(a, b, p0, p1) < hw2 {
            return true;
        }
    }
    for hole in &shape.holes {
        let hn = hole.len();
        if hn < 3 {
            continue;
        }
        for i in 0..hn {
            let p0 = hole[i];
            let p1 = hole[(i + 1) % hn];
            if segment_to_segment_dist_sq(a, b, p0, p1) < hw2 {
                return true;
            }
        }
    }
    false
}

fn pad_touches_pour(pos: Pt, rect: &OrientedRoundRect, shape: &PourShape) -> bool {
    if rect.half_w <= 0 || rect.half_h <= 0 {
        return false;
    }
    if point_in_pour(pos, shape) {
        return true;
    }
    // Inset pad by 1 nm so zero-overlap tangency is rejected, while any pour boundary (outer or
    // hole) penetrating >= 1 nm into the pad interior (including narrow fingers between cardinal
    // probes) is detected reliably.
    let mut inset = *rect;
    inset.half_w = (inset.half_w - 1).max(0);
    inset.half_h = (inset.half_h - 1).max(0);
    inset.corner_r = (inset.corner_r - 1).max(0);
    let ring_hits = |ring: &[Pt]| -> bool {
        let n = ring.len();
        if n < 3 {
            return false;
        }
        for i in 0..n {
            if segment_to_oriented_roundrect_dist(ring[i], ring[(i + 1) % n], &inset) == 0 {
                return true;
            }
        }
        false
    };
    ring_hits(&shape.outer) || shape.holes.iter().any(|h| ring_hits(h))
}

fn via_touches_pour(pos: Pt, r: i64, shape: &PourShape) -> bool {
    if r <= 0 {
        return false;
    }
    if point_in_pour(pos, shape) {
        return true;
    }
    let r2 = (r as i128) * (r as i128);
    let ring_hits = |ring: &[Pt]| -> bool {
        let n = ring.len();
        if n < 3 {
            return false;
        }
        for i in 0..n {
            if point_to_segment_dist_sq(pos, ring[i], ring[(i + 1) % n]) < r2 {
                return true;
            }
        }
        false
    };
    ring_hits(&shape.outer) || shape.holes.iter().any(|h| ring_hits(h))
}

/// Touch tolerance (0 nm — require physical copper contact/overlap; never bridge open gaps).
const TOUCH_TOL_NM: i64 = 0;

/// True iff segments strictly cross OR share positive-length collinear overlap (never 0-length vertex tangency).
fn segs_strict_cross_or_overlap(a1: Pt, b1: Pt, a2: Pt, b2: Pt) -> bool {
    let d1 = cross128(b1.x - a1.x, b1.y - a1.y, a2.x - a1.x, a2.y - a1.y);
    let d2 = cross128(b1.x - a1.x, b1.y - a1.y, b2.x - a1.x, b2.y - a1.y);
    let d3 = cross128(b2.x - a2.x, b2.y - a2.y, a1.x - a2.x, a1.y - a2.y);
    let d4 = cross128(b2.x - a2.x, b2.y - a2.y, b1.x - a2.x, b1.y - a2.y);
    if ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0))
        && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))
    {
        return true;
    }
    if d1 == 0 && d2 == 0 {
        let ox = a1.x.max(b1.x).min(a2.x.max(b2.x)) - a1.x.min(b1.x).max(a2.x.min(b2.x));
        let oy = a1.y.max(b1.y).min(a2.y.max(b2.y)) - a1.y.min(b1.y).max(a2.y.min(b2.y));
        if ox > 0 || oy > 0 {
            return true;
        }
    }
    false
}

fn rings_touch(r1: &[Pt], r2: &[Pt]) -> bool {
    let n1 = r1.len();
    let n2 = r2.len();
    if n1 < 3 || n2 < 3 {
        return false;
    }
    for i in 0..n1 {
        let a1 = r1[i];
        let b1 = r1[(i + 1) % n1];
        for j in 0..n2 {
            if segs_strict_cross_or_overlap(a1, b1, r2[j], r2[(j + 1) % n2]) {
                return true;
            }
        }
    }
    false
}

#[inline(never)]
fn pours_touch(s1: &PourShape, s2: &PourShape) -> bool {
    let ring_in = |ring: &[Pt], dst: &PourShape| -> bool {
        let n = ring.len();
        for i in 0..n {
            let a = ring[i];
            let b = ring[(i + 1) % n];
            let m = Pt::new((a.x + b.x) / 2, (a.y + b.y) / 2);
            if point_in_pour(a, dst) || point_in_pour(m, dst) {
                return true;
            }
        }
        false
    };
    let any_in = |src: &PourShape, dst: &PourShape| -> bool {
        ring_in(&src.outer, dst) || src.holes.iter().any(|h| ring_in(h, dst))
    };
    if any_in(s1, s2) || any_in(s2, s1) {
        return true;
    }
    if rings_touch(&s1.outer, &s2.outer) {
        return true;
    }
    for h2 in &s2.holes {
        if rings_touch(&s1.outer, h2) {
            return true;
        }
    }
    for h1 in &s1.holes {
        if rings_touch(h1, &s2.outer) {
            return true;
        }
        for h2 in &s2.holes {
            if rings_touch(h1, h2) {
                return true;
            }
        }
    }
    false
}

#[inline(never)]
fn nodes_touch(a: &CopperNode, b: &CopperNode) -> bool {
    match (a, b) {
        (
            CopperNode::Pad {
                layer_mask: ma,
                rect: ra,
                ..
            },
            CopperNode::Pad {
                layer_mask: mb,
                rect: rb,
                ..
            },
        ) => {
            if (ma & mb) == 0 || ra.half_w <= 0 || ra.half_h <= 0 || rb.half_w <= 0 || rb.half_h <= 0
            {
                return false;
            }
            let mut ia = *ra;
            ia.half_w = (ia.half_w - 1).max(0);
            ia.half_h = (ia.half_h - 1).max(0);
            ia.corner_r = (ia.corner_r - 1).max(0);
            tracera_core::oriented_roundrect_dist(&ia, rb) == 0
        }
        (
            CopperNode::Pad {
                layer_mask, rect, ..
            },
            CopperNode::Track {
                layer,
                a: sa,
                b: sb,
                half_w,
            },
        )
        | (
            CopperNode::Track {
                layer,
                a: sa,
                b: sb,
                half_w,
            },
            CopperNode::Pad {
                layer_mask, rect, ..
            },
        ) => {
            if (layer_mask & (1u8 << layer.idx())) == 0 {
                return false;
            }
            segment_to_oriented_roundrect_dist(*sa, *sb, rect) < *half_w
        }
        (
            CopperNode::Pad {
                layer_mask: mp,
                rect,
                ..
            },
            CopperNode::Via {
                pos,
                r,
                layer_mask: mv,
            },
        )
        | (
            CopperNode::Via {
                pos,
                r,
                layer_mask: mv,
            },
            CopperNode::Pad {
                layer_mask: mp,
                rect,
                ..
            },
        ) => {
            if (mp & mv) == 0 {
                return false;
            }
            point_to_oriented_roundrect_dist(*pos, rect) < *r
        }
        (
            CopperNode::Pad {
                layer_mask,
                rect,
                pos,
                ..
            },
            CopperNode::Pour { layer, shape, bbox },
        )
        | (
            CopperNode::Pour { layer, shape, bbox },
            CopperNode::Pad {
                layer_mask,
                rect,
                pos,
                ..
            },
        ) => {
            if (layer_mask & (1u8 << layer.idx())) == 0 || !rect.bbox().intersects(bbox) {
                return false;
            }
            // Direct containment or perimeter touch (solid pads/ePads) — thermal-relieved pads connect via accepted spokes!
            pad_touches_pour(*pos, rect, shape)
        }
        (
            CopperNode::Track {
                layer: l1,
                a: a1,
                b: b1,
                half_w: hw1,
            },
            CopperNode::Track {
                layer: l2,
                a: a2,
                b: b2,
                half_w: hw2,
            },
        ) => {
            if l1 != l2 {
                return false;
            }
            let r = hw1 + hw2;
            segment_to_segment_dist_sq(*a1, *b1, *a2, *b2) < (r as i128) * (r as i128)
        }
        (
            CopperNode::Track {
                layer,
                a: sa,
                b: sb,
                half_w,
            },
            CopperNode::Via {
                pos,
                r,
                layer_mask,
            },
        )
        | (
            CopperNode::Via {
                pos,
                r,
                layer_mask,
            },
            CopperNode::Track {
                layer,
                a: sa,
                b: sb,
                half_w,
            },
        ) => {
            if (layer_mask & (1u8 << layer.idx())) == 0 {
                return false;
            }
            let tol = half_w + r;
            point_to_segment_dist_sq(*pos, *sa, *sb) < (tol as i128) * (tol as i128)
        }
        (
            CopperNode::Track {
                layer: tl,
                a: sa,
                b: sb,
                half_w,
            },
            CopperNode::Pour {
                layer: pl,
                shape,
                bbox,
            },
        )
        | (
            CopperNode::Pour {
                layer: pl,
                shape,
                bbox,
            },
            CopperNode::Track {
                layer: tl,
                a: sa,
                b: sb,
                half_w,
            },
        ) => {
            if tl != pl {
                return false;
            }
            let sbb = tracera_core::RectNm::new(
                sa.x.min(sb.x) - half_w,
                sa.y.min(sb.y) - half_w,
                sa.x.max(sb.x) + half_w,
                sa.y.max(sb.y) + half_w,
            );
            if !sbb.intersects(bbox) {
                return false;
            }
            segment_touches_pour(*sa, *sb, *half_w, shape)
        }
        (
            CopperNode::Via {
                pos: p1,
                r: r1,
                layer_mask: m1,
            },
            CopperNode::Via {
                pos: p2,
                r: r2,
                layer_mask: m2,
            },
        ) => {
            if (m1 & m2) == 0 {
                return false;
            }
            let d = r1 + r2;
            dist_sq128(*p1, *p2) < (d as i128) * (d as i128)
        }
        (
            CopperNode::Via {
                pos,
                r,
                layer_mask,
            },
            CopperNode::Pour { layer, shape, bbox },
        )
        | (
            CopperNode::Pour { layer, shape, bbox },
            CopperNode::Via {
                pos,
                r,
                layer_mask,
            },
        ) => {
            (layer_mask & (1u8 << layer.idx())) != 0
                && bbox.expand(*r).contains_pt(*pos)
                && via_touches_pour(*pos, *r, shape)
        }
        (
            CopperNode::Pour {
                layer: l1,
                shape: s1,
                bbox: b1,
            },
            CopperNode::Pour {
                layer: l2,
                shape: s2,
                bbox: b2,
            },
        ) => l1 == l2 && b1.expand(TOUCH_TOL_NM).intersects(b2) && pours_touch(s1, s2),
    }
}

/// Returns `(num_pad_components, airwires)` for a single net via physical Union-Find.
pub fn net_connected_components(state: &BoardState, net_name: &str) -> (usize, Vec<Airwire>) {
    let Some(net) = state.nets.get(net_name) else {
        return (0, Vec::new());
    };
    let lc = state.layer_count();
    let active_layers = state.active_layers();
    let mut nodes: Vec<CopperNode> = Vec::new();
    let mut pad_node_indices: Vec<(usize, Pt)> = Vec::new();

    for pr in &net.pads {
        if let Some((comp, pad, pos)) = state.resolve_pad(pr) {
            if !pad.has_copper() {
                continue;
            }
            let rect = comp.pad_world_oriented(pad);
            let mut layer_mask = 0u8;
            for &l in active_layers {
                if pad.occupies_layer(l, comp.side) {
                    layer_mask |= 1u8 << l.idx();
                }
            }
            let ni = nodes.len();
            nodes.push(CopperNode::Pad {
                layer_mask,
                rect,
                pos,
            });
            pad_node_indices.push((ni, pos));
        }
    }
    if pad_node_indices.len() < 2 {
        return (pad_node_indices.len(), Vec::new());
    }

    for trk in state.tracks.iter().filter(|t| t.net == net_name) {
        nodes.push(CopperNode::Track {
            layer: trk.layer,
            a: trk.a,
            b: trk.b,
            half_w: trk.width_nm / 2,
        });
    }
    for v in state.all_vias().into_iter().filter(|v| v.net == net_name) {
        nodes.push(CopperNode::Via {
            pos: v.pos,
            r: v.outer_dia_nm / 2,
            layer_mask: v.layer_mask(lc),
        });
    }
    for pour in state.pours.iter().filter(|p| p.net == net_name) {
        for shape in &pour.shapes {
            let bbox = tracera_core::polygon_bbox(&shape.outer);
            nodes.push(CopperNode::Pour {
                layer: pour.layer,
                shape: shape.clone(),
                bbox,
            });
        }
        for sp in &pour.spokes {
            nodes.push(CopperNode::Track {
                layer: sp.layer,
                a: sp.a,
                b: sp.b,
                half_w: sp.width_nm / 2,
            });
        }
    }

    let n = nodes.len();
    let mut uf = UnionFind::new(n);
    for i in 0..n {
        for j in (i + 1)..n {
            if uf.find(i) != uf.find(j) && nodes_touch(&nodes[i], &nodes[j]) {
                uf.union(i, j);
            }
        }
    }

    // Group pads by connected component (sorted by root for deterministic ordering)
    let mut comp_groups: Vec<(usize, Vec<Pt>)> = Vec::new();
    for &(ni, pos) in &pad_node_indices {
        let root = uf.find(ni);
        if let Some(g) = comp_groups.iter_mut().find(|g| g.0 == root) {
            g.1.push(pos);
        } else {
            let mut i = comp_groups.len();
            comp_groups.push((root, vec![pos]));
            while i > 0 && comp_groups[i - 1].0 > root {
                comp_groups.swap(i - 1, i);
                i -= 1;
            }
        }
    }
    let mut groups: Vec<Vec<Pt>> = Vec::with_capacity(comp_groups.len());
    for (_, pts) in comp_groups {
        groups.push(pts);
    }
    let num_comps = groups.len();
    if num_comps <= 1 {
        return (1, Vec::new());
    }

    // Build minimum-distance MST airwires connecting disconnected components
    let mut in_tree = vec![false; num_comps];
    in_tree[0] = true;
    let mut airwires = Vec::with_capacity(num_comps - 1);
    for _ in 1..num_comps {
        let mut best: Option<(i128, usize, Pt, Pt)> = None;
        for i in 0..num_comps {
            if !in_tree[i] {
                continue;
            }
            for j in 0..num_comps {
                if in_tree[j] {
                    continue;
                }
                for &pa in &groups[i] {
                    for &pb in &groups[j] {
                        let d2 = dist_sq128(pa, pb);
                        if best.is_none_or(|(bd, _, _, _)| d2 < bd) {
                            best = Some((d2, j, pa, pb));
                        }
                    }
                }
            }
        }
        if let Some((_, j, pa, pb)) = best {
            in_tree[j] = true;
            airwires.push(Airwire {
                net: net_name.to_string(),
                a: pa,
                b: pb,
            });
        }
    }
    let _ = isqrt128(0);
    (num_comps, airwires)
}

pub fn compute_airwires(state: &BoardState) -> Vec<Airwire> {
    let mut all = Vec::new();
    for net_name in state.nets.keys() {
        let (_, aws) = net_connected_components(state, net_name);
        all.extend(aws);
    }
    all
}

/// Compute true pad-to-pad electrical path length (nm) for a net:
/// longest shortest-path between distinct component terminals through the
/// physical track/via copper graph (including via Z-barrel = `outline.thickness_nm`),
/// falling back to raw total segment length if terminals are disconnected or < 2 components.
/// Avoids double-counting same-component twin-pad bridges (e.g. USB-C A6/B6, A7/B7).
pub fn net_electrical_path_length_nm(state: &BoardState, net_name: &str) -> i64 {
    let mut tracks: Vec<&tracera_core::TrackSegment> = Vec::new();
    for t in state.tracks.iter() {
        if t.net == net_name {
            tracks.push(t);
        }
    }
    if tracks.is_empty() {
        return 0;
    }
    let mut raw_sum: i64 = 0;
    for t in &tracks {
        raw_sum += isqrt128(dist_sq128(t.a, t.b));
    }
    let Some(net) = state.nets.get(net_name) else {
        return raw_sum;
    };

    let thickness_nm = state
        .outline
        .as_ref()
        .map(|o| o.thickness_nm)
        .unwrap_or(1_600_000);
    let lc = state.layer_count();
    let stackup = state.stackup();
    let active_layers = state.active_layers();
    let mut vias: Vec<tracera_core::Via> = Vec::new();
    for v in state.all_vias() {
        if v.net == net_name {
            vias.push(v);
        }
    }

    // Vertices: (layer_idx, Pt) merged within TOUCH_TOL_NM on same layer.
    let mut verts: Vec<(usize, Pt)> = Vec::new();
    let tol2 = (TOUCH_TOL_NM as i128) * (TOUCH_TOL_NM as i128);
    let mut add_vert = |li: usize, p: Pt| -> usize {
        for (idx, &(vli, vp)) in verts.iter().enumerate() {
            if vli == li && dist_sq128(vp, p) <= tol2 {
                return idx;
            }
        }
        let idx = verts.len();
        verts.push((li, p));
        idx
    };

    // Register track endpoints
    let mut trk_ends: Vec<(usize, usize, usize)> = Vec::with_capacity(tracks.len());
    for t in &tracks {
        let li = layer_idx(t.layer);
        let u = add_vert(li, t.a);
        let v = add_vert(li, t.b);
        trk_ends.push((li, u, v));
    }

    struct ViaNode {
        v_idx: [usize; 8],
        pos: Pt,
        r: i64,
        span: (u8, u8),
    }

    // Register vias ONLY across their spanned active layers (indexed by Layer::idx())
    let mut via_nodes: Vec<ViaNode> = Vec::with_capacity(vias.len());
    for v in &vias {
        let mut v_idx = [usize::MAX; 8];
        for &l in active_layers {
            if v.spans_layer(l, lc) {
                v_idx[l.idx()] = add_vert(l.idx(), v.pos);
            }
        }
        via_nodes.push(ViaNode {
            v_idx,
            pos: v.pos,
            r: v.outer_dia_nm / 2,
            span: v.span_range(lc),
        });
    }

    // Register pads grouped by component refdes (sorted by refdes for deterministic ordering)
    let mut comp_pad_nodes: Vec<(&str, Vec<usize>)> = Vec::new();
    let mut pad_meta: Vec<(usize, usize, Pt, OrientedRoundRect)> = Vec::new();
    for pr in &net.pads {
        if let Some((comp, pad, pos)) = state.resolve_pad(pr) {
            if !pad.has_copper() {
                continue;
            }
            let rect = comp.pad_world_oriented(pad);
            for &layer in active_layers {
                if pad.occupies_layer(layer, comp.side) {
                    let li = layer.idx();
                    let vn = add_vert(li, pos);
                    let key = comp.refdes.as_str();
                    if let Some(g) = comp_pad_nodes.iter_mut().find(|g| g.0 == key) {
                        g.1.push(vn);
                    } else {
                        let mut i = comp_pad_nodes.len();
                        comp_pad_nodes.push((key, vec![vn]));
                        while i > 0 && comp_pad_nodes[i - 1].0 > key {
                            comp_pad_nodes.swap(i - 1, i);
                            i -= 1;
                        }
                    }
                    pad_meta.push((vn, li, pos, rect));
                }
            }
        }
    }

    if comp_pad_nodes.len() < 2 {
        return raw_sum;
    }

    let n = verts.len();
    let mut adj: Vec<Vec<(usize, i64)>> = vec![Vec::new(); n];
    let mut add_edge = |u: usize, v: usize, w: i64| {
        if u != v {
            adj[u].push((v, w));
            adj[v].push((u, w));
        }
    };

    // Add track edges, splitting at any vertices touching the interior (T-junctions / vias / pads)
    for (ti, t) in tracks.iter().enumerate() {
        let (li, u0, u1) = trk_ends[ti];
        let seg_len = isqrt128(dist_sq128(t.a, t.b));
        if seg_len == 0 {
            continue;
        }
        let ux = t.b.x - t.a.x;
        let uy = t.b.y - t.a.y;
        let len2 = dot128(ux, uy, ux, uy);
        let touch_r = t.width_nm / 2 + TOUCH_TOL_NM;
        let touch_r2 = (touch_r as i128) * (touch_r as i128);

        let mut on_seg: Vec<(i128, usize)> = vec![(0, u0), (len2, u1)];
        for (vi, &(vli, vp)) in verts.iter().enumerate() {
            if vli != li || vi == u0 || vi == u1 {
                continue;
            }
            if point_to_segment_dist_sq(vp, t.a, t.b) <= touch_r2 {
                let proj = dot128(vp.x - t.a.x, vp.y - t.a.y, ux, uy).clamp(0, len2);
                let item = (proj, vi);
                let mut i = on_seg.len();
                on_seg.push(item);
                while i > 0 && on_seg[i - 1] > item {
                    on_seg.swap(i - 1, i);
                    i -= 1;
                }
            }
        }
        for win in on_seg.windows(2) {
            let a_idx = win[0].1;
            let b_idx = win[1].1;
            if a_idx != b_idx {
                let w = isqrt128(dist_sq128(verts[a_idx].1, verts[b_idx].1));
                add_edge(a_idx, b_idx, w);
            }
        }
    }

    // Add via Z-barrel edges (exact stackup |z_depth(a) - z_depth(b)| across spanned layers only) and pad-touch edges
    for vn_item in &via_nodes {
        let v_idx = vn_item.v_idx;
        let vpos = vn_item.pos;
        let vr = vn_item.r;
        let (lo, hi) = vn_item.span;
        for pair in active_layers.windows(2) {
            let p0 = pair[0].phys_pos(lc);
            let p1 = pair[1].phys_pos(lc);
            if p0 >= lo && p1 <= hi {
                let u = v_idx[pair[0].idx()];
                let w = v_idx[pair[1].idx()];
                if u != usize::MAX && w != usize::MAX {
                    let za = pair[0].z_depth_nm(stackup, thickness_nm);
                    let zb = pair[1].z_depth_nm(stackup, thickness_nm);
                    add_edge(u, w, (zb - za).abs());
                }
            }
        }
        let vr2 = ((vr + TOUCH_TOL_NM) as i128).pow(2);
        for (vi, &(vli, vp)) in verts.iter().enumerate() {
            let vn = v_idx[vli];
            if vn != usize::MAX && vi != vn && dist_sq128(vp, vpos) <= vr2 {
                let w = isqrt128(dist_sq128(vp, vpos));
                add_edge(vn, vi, w);
            }
        }
    }

    for &(pn, pli, ppos, ref prect) in &pad_meta {
        for (vi, &(vli, vp)) in verts.iter().enumerate() {
            if vli == pli && vi != pn && point_to_oriented_roundrect_dist(vp, prect) <= TOUCH_TOL_NM {
                let w = isqrt128(dist_sq128(ppos, vp));
                add_edge(pn, vi, w);
            }
        }
        // Also connect THT pads between top and bottom (zero Z-distance across component pin)
        for &(pn2, pli2, ppos2, _) in &pad_meta {
            if pli != pli2 && pn != pn2 && dist_sq128(ppos, ppos2) <= tol2 {
                add_edge(pn, pn2, 0);
            }
        }
    }

    // Dijkstra from each component's pads to all other components' pads
    let mut max_shortest: i64 = 0;
    let mut found_any = false;

    for i in 0..comp_pad_nodes.len() {
        let mut dist = vec![i64::MAX; n];
        let mut visited = vec![false; n];
        for &src in &comp_pad_nodes[i].1 {
            dist[src] = 0;
        }
        for _ in 0..n {
            let mut u = usize::MAX;
            let mut best_d = i64::MAX;
            for v in 0..n {
                if !visited[v] && dist[v] < best_d {
                    best_d = dist[v];
                    u = v;
                }
            }
            if u == usize::MAX {
                break;
            }
            visited[u] = true;
            for &(v, w) in &adj[u] {
                let nd = best_d.saturating_add(w);
                if nd < dist[v] {
                    dist[v] = nd;
                }
            }
        }
        for (_, dst_nodes) in comp_pad_nodes.iter().skip(i + 1) {
            let best_pair = dst_nodes
                .iter()
                .map(|&dst| dist[dst])
                .min()
                .unwrap_or(i64::MAX);
            if best_pair < i64::MAX {
                found_any = true;
                if best_pair > max_shortest {
                    max_shortest = best_pair;
                }
            }
        }
    }

    if found_any && max_shortest > 0 {
        max_shortest
    } else {
        raw_sum
    }
}
