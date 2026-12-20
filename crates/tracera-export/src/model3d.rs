//! Zero-dependency deterministic 3D PCB exporters:
//! - `export_gltf(state)`: self-contained glTF 2.0 JSON with embedded RFC 4648 base64 binary buffer.
//! - `export_step(state)`: ISO-10303-21 STEP AP214 (`AUTOMOTIVE_DESIGN`) watertight B-Rep mechanical model.

use std::fmt::Write;

use tracera_core::{
    expand_panel, polygon_area_2x, BoardState, Component, CoreError, Layer, MountType, PadShape,
    Pt, NM_PER_MM,
};

const COPPER_Z_OFFSET_NM: i64 = 35_000; // 0.035 mm (1 oz copper height above substrate)

// Material indices for glTF 2.0 PBR materials
const MAT_FR4: usize = 0;
const MAT_COPPER: usize = 1;
const MAT_IC_DARK: usize = 2;
const MAT_CAP_TAN: usize = 3;
const MAT_CONN_SILVER: usize = 4;
const MAT_CONN_IVORY: usize = 5;
const NUM_MATERIALS: usize = 6;

#[inline]
fn clean_f32(v: f32) -> f32 {
    if v == 0.0 || !v.is_finite() {
        0.0
    } else {
        v
    }
}

#[inline]
fn nm_to_m(nm: i64) -> f32 {
    clean_f32(((nm as f64) * 1e-9) as f32)
}

#[inline]
fn nm_to_mm_f64(nm: i64) -> f64 {
    let v = (nm as f64) / (NM_PER_MM as f64);
    if v == 0.0 { 0.0 } else { v }
}

#[inline(never)]
fn push_step_num(out: &mut String, v: f64) {
    let c = if !v.is_finite() || v.abs() < 1e-9 {
        0.0
    } else {
        v
    };
    let start = out.len();
    let _ = write!(out, "{:.6}", c);
    while out.len() > start && out.as_bytes()[out.len() - 1] == b'0' {
        out.pop();
    }
    if out.len() > start && out.as_bytes()[out.len() - 1] == b'.' {
        out.push('0');
    }
}

/// Skip non-physical / zero-height mechanical features (holes, fiducials, testpoints, mouse-bites) and DNP parts.
fn is_physical_component(comp: &Component) -> bool {
    if comp.dnp || comp.mount_type == MountType::Mech {
        return false;
    }
    let fp = comp.footprint_name.to_ascii_lowercase();
    !(fp.contains("fiducial")
        || fp.contains("mountinghole")
        || fp.contains("toolinghole")
        || fp.contains("mousebite")
        || fp.starts_with("hole")
        || fp.starts_with("testpoint"))
}

/// Package-type 3D height heuristic (nm) and glTF PBR material index.
fn component_height_and_material(comp: &Component) -> (i64, usize) {
    let fp = comp.footprint_name.to_ascii_lowercase();
    let ref_up = comp.refdes.to_ascii_uppercase();
    // Strip panel prefix `P1x1_` if present to inspect base refdes prefix
    let base_ref = ref_up
        .rsplit_once('_')
        .map(|(_, tail)| tail)
        .unwrap_or(ref_up.as_str());

    let (default_h, mat) = if fp.contains("usb") {
        (3_200_000, MAT_CONN_SILVER)
    } else if fp.contains("jst") {
        (4_500_000, MAT_CONN_IVORY)
    } else if fp.contains("header") || fp.contains("pinheader") || fp.contains("screw") || fp.contains("terminal") {
        (8_500_000, MAT_CONN_SILVER)
    } else if fp.contains("tact") || fp.contains("switch") || base_ref.starts_with("SW") {
        (2_500_000, MAT_CONN_SILVER)
    } else if fp.contains("xtal") || fp.contains("crystal") || fp.contains("3225") || base_ref.starts_with('Y') {
        (800_000, MAT_CONN_SILVER)
    } else if fp.contains("qfn") || fp.contains("dfn") {
        (900_000, MAT_IC_DARK)
    } else if fp.contains("soic")
        || fp.contains("ssop")
        || fp.contains("tssop")
        || fp.contains("lqfp")
        || fp.contains("qfp")
        || fp.contains("sot-223")
        || fp.contains("sot223")
        || fp.contains("dpak")
    {
        (1_600_000, MAT_IC_DARK)
    } else if fp.contains("sot-23") || fp.contains("sot23") {
        (1_100_000, MAT_IC_DARK)
    } else if fp.contains("0402") {
        let mat = if base_ref.starts_with('C') || base_ref.starts_with('L') {
            MAT_CAP_TAN
        } else {
            MAT_IC_DARK
        };
        (600_000, mat)
    } else if fp.contains("0603") {
        let mat = if base_ref.starts_with('C') || base_ref.starts_with('L') {
            MAT_CAP_TAN
        } else {
            MAT_IC_DARK
        };
        (800_000, mat)
    } else if fp.contains("0805") {
        let mat = if base_ref.starts_with('C') || base_ref.starts_with('L') {
            MAT_CAP_TAN
        } else {
            MAT_IC_DARK
        };
        (1_000_000, mat)
    } else if fp.contains("1206") || fp.contains("1210") || fp.contains("2512") {
        let mat = if base_ref.starts_with('C') || base_ref.starts_with('L') {
            MAT_CAP_TAN
        } else {
            MAT_IC_DARK
        };
        (1_200_000, mat)
    } else if fp.contains("sod") || fp.contains("diode") || fp.contains("sma") || fp.contains("smb") {
        (1_100_000, MAT_IC_DARK)
    } else if base_ref.starts_with('C') || base_ref.starts_with('L') {
        (900_000, MAT_CAP_TAN)
    } else if base_ref.starts_with('J') || base_ref.starts_with('P') {
        (4_500_000, MAT_CONN_SILVER)
    } else {
        (1_200_000, MAT_IC_DARK)
    };
    let h = match comp.height_nm {
        Some(h) if h > 0 => h,
        _ => default_h,
    };
    (h, mat)
}

/// Ensure a polygon has CCW winding (positive signed area) and no consecutive duplicate vertices.
fn normalize_ccw(poly: &[Pt]) -> Vec<Pt> {
    let mut pts: Vec<Pt> = Vec::with_capacity(poly.len());
    for &p in poly {
        if pts.last().copied() != Some(p) {
            pts.push(p);
        }
    }
    if pts.len() >= 2 && pts.first() == pts.last() {
        pts.pop();
    }
    if pts.len() >= 3 && polygon_area_2x(&pts) < 0 {
        pts.reverse();
    }
    pts
}

#[inline]
fn cross2_i128(a: Pt, b: Pt, c: Pt) -> i128 {
    (b.x as i128 - a.x as i128) * (c.y as i128 - a.y as i128)
        - (b.y as i128 - a.y as i128) * (c.x as i128 - a.x as i128)
}

#[inline]
fn segs_properly_intersect(a: Pt, b: Pt, c: Pt, d: Pt) -> bool {
    let d1 = cross2_i128(a, b, c);
    let d2 = cross2_i128(a, b, d);
    if (d1 >= 0 && d2 >= 0) || (d1 <= 0 && d2 <= 0) {
        return false;
    }
    let d3 = cross2_i128(c, d, a);
    let d4 = cross2_i128(c, d, b);
    (d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)
}

fn in_interior_cone(poly: &[Pt], idx: usize, q: Pt) -> bool {
    let n = poly.len();
    let prev = poly[(idx + n - 1) % n];
    let curr = poly[idx];
    let next = poly[(idx + 1) % n];
    if cross2_i128(prev, curr, next) >= 0 {
        cross2_i128(prev, curr, q) > 0 && cross2_i128(curr, next, q) > 0
    } else {
        cross2_i128(prev, curr, q) > 0 || cross2_i128(curr, next, q) > 0
    }
}

fn in_interior_cone_inclusive(poly: &[Pt], idx: usize, q: Pt) -> bool {
    let n = poly.len();
    let prev = poly[(idx + n - 1) % n];
    let curr = poly[idx];
    let next = poly[(idx + 1) % n];
    if cross2_i128(prev, curr, next) >= 0 {
        cross2_i128(prev, curr, q) >= 0 && cross2_i128(curr, next, q) >= 0
    } else {
        cross2_i128(prev, curr, q) >= 0 || cross2_i128(curr, next, q) >= 0
    }
}

/// Find a vertex on `outer` (CCW) mutually visible from rightmost hole vertex `m` via exact `+X` ray cast.
fn find_visible_bridge_vertex(outer: &[Pt], m: Pt) -> Option<usize> {
    let n = outer.len();
    if n < 3 {
        return None;
    }
    let mx = m.x as i128;
    let my = m.y as i128;

    let mut best: Option<(i128, i128, usize, bool)> = None;
    for i in 0..n {
        let a = outer[i];
        let b = outer[(i + 1) % n];
        if a.y == m.y && b.y == m.y {
            if a.x.max(b.x) < m.x {
                continue;
            }
            let hx = a.x.min(b.x).max(m.x) as i128;
            let hit_vertex = hx == a.x as i128 || hx == b.x as i128;
            let replace = match best {
                None => true,
                Some((bn, bd, _, bv)) => {
                    let cmp = (hx * bd).cmp(&bn);
                    cmp.is_lt() || (cmp.is_eq() && hit_vertex && !bv)
                }
            };
            if replace {
                best = Some((hx, 1, i, hit_vertex));
            }
            continue;
        }
        let ay = a.y as i128;
        let by = b.y as i128;
        if (ay <= my && by >= my) || (by <= my && ay >= my) {
            let dy = by - ay;
            let (num, den) = if dy > 0 {
                (a.x as i128 * dy + (my - ay) * (b.x as i128 - a.x as i128), dy)
            } else {
                let ady = -dy;
                (a.x as i128 * ady - (my - ay) * (b.x as i128 - a.x as i128), ady)
            };
            if num < mx * den {
                continue;
            }
            let hit_vertex = a.y == m.y || b.y == m.y;
            let replace = match best {
                None => true,
                Some((bn, bd, _, bv)) => {
                    let cmp = (num * bd).cmp(&(bn * den));
                    cmp.is_lt() || (cmp.is_eq() && hit_vertex && !bv)
                }
            };
            if replace {
                best = Some((num, den, i, hit_vertex));
            }
        }
    }

    let (best_num, best_den, edge_idx, hit_vertex) = best?;

    let pick_occurrence = |target: Pt| -> Option<usize> {
        let mut inclusive = None;
        let mut fallback = None;
        for (idx, &pt) in outer.iter().enumerate() {
            if pt != target {
                continue;
            }
            if in_interior_cone(outer, idx, m) {
                return Some(idx);
            }
            if inclusive.is_none() && in_interior_cone_inclusive(outer, idx, m) {
                inclusive = Some(idx);
            }
            if fallback.is_none() {
                fallback = Some(idx);
            }
        }
        inclusive.or(fallback)
    };

    if hit_vertex && best_num % best_den == 0 {
        let target = Pt::new((best_num / best_den) as i64, m.y);
        if let Some(v_idx) = pick_occurrence(target) {
            return Some(v_idx);
        }
    }

    let a = outer[edge_idx];
    let b = outer[(edge_idx + 1) % n];
    let p_idx = if a.x >= b.x { edge_idx } else { (edge_idx + 1) % n };
    let p = outer[p_idx];

    let ix_num = best_num - mx * best_den;
    let px = (p.x - m.x) as i128;
    let py = (p.y - m.y) as i128;

    let mut best_cand: Option<(Pt, i128, i128, i128)> = None;
    for &r in outer {
        if r == p || r == m {
            continue;
        }
        let rx = (r.x - m.x) as i128;
        let ry = (r.y - m.y) as i128;
        if rx < 0 {
            continue;
        }
        let in_tri = if py > 0 {
            if ry < 0 || ry > py {
                false
            } else {
                let c_op = px * ry - py * rx;
                let c_ip = (px * best_den - ix_num) * ry - py * (rx * best_den - ix_num);
                c_op <= 0 && c_ip >= 0
            }
        } else if py < 0 {
            if ry > 0 || ry < py {
                false
            } else {
                let c_op = px * ry - py * rx;
                let c_ip = (px * best_den - ix_num) * ry - py * (rx * best_den - ix_num);
                c_op >= 0 && c_ip <= 0
            }
        } else {
            false
        };
        if !in_tri {
            continue;
        }
        let abs_ry = ry.abs();
        let dist2 = rx * rx + ry * ry;
        let better = match best_cand {
            None => true,
            Some((_, bdx, bdy, bd2)) => {
                let lhs = abs_ry * bdx;
                let rhs = bdy * rx;
                lhs < rhs || (lhs == rhs && dist2 < bd2)
            }
        };
        if better {
            best_cand = Some((r, rx, abs_ry, dist2));
        }
    }

    let target = best_cand.map(|(pt, _, _, _)| pt).unwrap_or(p);
    pick_occurrence(target)
}

/// Merge all non-degenerate cutouts into `outer_ccw` via keyhole bridge edges
/// (descending max-X order) before ear-clipping triangulation.
fn join_holes_into_outer(outer_ccw: &[Pt], cutouts: &[Vec<Pt>]) -> Vec<Pt> {
    let mut holes: Vec<(i64, i64, usize, Vec<Pt>)> = Vec::new();
    for cut in cutouts {
        let mut h = normalize_ccw(cut);
        if h.len() < 3 || polygon_area_2x(&h) == 0 {
            continue;
        }
        h.reverse();
        let (m_idx, m_pt) = h
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.x.cmp(&b.x).then(a.y.cmp(&b.y)))
            .map(|(i, &p)| (i, p))
            .unwrap();
        holes.push((m_pt.x, m_pt.y, m_idx, h));
    }
    tracera_core::compact_sort_by(&mut holes, |a, b| b.0.cmp(&a.0).then(b.1.cmp(&a.1)));

    let mut poly = outer_ccw.to_vec();
    for (_, _, m_idx, h) in holes {
        let m = h[m_idx];
        let Some(v_idx) = find_visible_bridge_vertex(&poly, m) else {
            continue;
        };
        let mut merged = Vec::with_capacity(poly.len() + h.len() + 2);
        merged.extend_from_slice(&poly[..=v_idx]);
        for step in 0..=h.len() {
            merged.push(h[(m_idx + step) % h.len()]);
        }
        merged.push(poly[v_idx]);
        merged.extend_from_slice(&poly[v_idx + 1..]);
        poly = merged;
    }
    poly
}

/// Deterministic ear-clipping triangulator for arbitrary simple or bridge-joined CCW 2D polygons (i128 exact predicates).
fn triangulate_ccw(poly: &[Pt]) -> Vec<[usize; 3]> {
    let n = poly.len();
    if n < 3 {
        return Vec::new();
    }
    if n == 3 {
        return if cross2_i128(poly[0], poly[1], poly[2]) > 0 {
            vec![[0, 1, 2]]
        } else {
            Vec::new()
        };
    }
    let mut idx: Vec<usize> = (0..n).collect();
    let mut tris: Vec<[usize; 3]> = Vec::with_capacity(n - 2);

    let pt_in_tri = |p: Pt, a: Pt, b: Pt, c: Pt| -> bool {
        let c1 = cross2_i128(a, b, p);
        let c2 = cross2_i128(b, c, p);
        let c3 = cross2_i128(c, a, p);
        c1 >= 0 && c2 >= 0 && c3 >= 0
    };

    let mut guard = n * n + 8;
    while idx.len() > 3 && guard > 0 {
        guard -= 1;
        let m = idx.len();

        let mut pruned = false;
        for i in 0..m {
            let a = poly[idx[(i + m - 1) % m]];
            let b = poly[idx[i]];
            let c = poly[idx[(i + 1) % m]];
            if b == c || a == c {
                idx.remove(i);
                pruned = true;
                break;
            }
        }
        if pruned {
            continue;
        }

        let mut clipped = false;
        for i in 0..m {
            let i_prev = idx[(i + m - 1) % m];
            let i_curr = idx[i];
            let i_next = idx[(i + 1) % m];
            let a = poly[i_prev];
            let b = poly[i_curr];
            let c = poly[i_next];
            if cross2_i128(a, b, c) <= 0 {
                continue;
            }
            let mut blocked = false;
            for &k in &idx {
                if k == i_prev || k == i_curr || k == i_next {
                    continue;
                }
                let p = poly[k];
                if p == a || p == b || p == c {
                    continue;
                }
                if pt_in_tri(p, a, b, c) {
                    blocked = true;
                    break;
                }
            }
            if !blocked {
                for j in 0..m {
                    let u = poly[idx[j]];
                    let v = poly[idx[(j + 1) % m]];
                    if segs_properly_intersect(a, c, u, v) {
                        blocked = true;
                        break;
                    }
                }
            }
            if !blocked {
                tris.push([i_prev, i_curr, i_next]);
                idx.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            // Degenerate/collinear fallback: clip first non-negative corner
            let mut removed = false;
            for i in 0..m {
                let i_prev = idx[(i + m - 1) % m];
                let i_curr = idx[i];
                let i_next = idx[(i + 1) % m];
                let cr = cross2_i128(poly[i_prev], poly[i_curr], poly[i_next]);
                if cr >= 0 {
                    if cr > 0 {
                        tris.push([i_prev, i_curr, i_next]);
                    }
                    idx.remove(i);
                    removed = true;
                    break;
                }
            }
            if !removed {
                break;
            }
        }
    }
    if idx.len() == 3 && cross2_i128(poly[idx[0]], poly[idx[1]], poly[idx[2]]) > 0 {
        tris.push([idx[0], idx[1], idx[2]]);
    }
    tris
}

#[derive(Default)]
struct PrimMesh {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    indices: Vec<u32>,
}

impl PrimMesh {
    fn push_tri(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3], n: [f32; 3]) {
        let base = self.positions.len() as u32;
        let nn = [clean_f32(n[0]), clean_f32(n[1]), clean_f32(n[2])];
        self.positions.push([clean_f32(a[0]), clean_f32(a[1]), clean_f32(a[2])]);
        self.positions.push([clean_f32(b[0]), clean_f32(b[1]), clean_f32(b[2])]);
        self.positions.push([clean_f32(c[0]), clean_f32(c[1]), clean_f32(c[2])]);
        self.normals.push(nn);
        self.normals.push(nn);
        self.normals.push(nn);
        self.indices.push(base);
        self.indices.push(base + 1);
        self.indices.push(base + 2);
    }

    fn push_quad(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3], n: [f32; 3]) {
        let base = self.positions.len() as u32;
        let nn = [clean_f32(n[0]), clean_f32(n[1]), clean_f32(n[2])];
        for p in [a, b, c, d] {
            self.positions.push([clean_f32(p[0]), clean_f32(p[1]), clean_f32(p[2])]);
            self.normals.push(nn);
        }
        self.indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    /// Add an extruded oriented box from 4 CCW XY corners and Z range `[z0, z1]`.
    fn push_oriented_box(&mut self, corners: [Pt; 4], z0_nm: i64, z1_nm: i64) {
        let z0 = nm_to_m(z0_nm);
        let z1 = nm_to_m(z1_nm);
        let bot: [[f32; 3]; 4] = [
            [nm_to_m(corners[0].x), nm_to_m(corners[0].y), z0],
            [nm_to_m(corners[1].x), nm_to_m(corners[1].y), z0],
            [nm_to_m(corners[2].x), nm_to_m(corners[2].y), z0],
            [nm_to_m(corners[3].x), nm_to_m(corners[3].y), z0],
        ];
        let top: [[f32; 3]; 4] = [
            [nm_to_m(corners[0].x), nm_to_m(corners[0].y), z1],
            [nm_to_m(corners[1].x), nm_to_m(corners[1].y), z1],
            [nm_to_m(corners[2].x), nm_to_m(corners[2].y), z1],
            [nm_to_m(corners[3].x), nm_to_m(corners[3].y), z1],
        ];
        // Top (+Z) and Bottom (-Z)
        self.push_quad(top[0], top[1], top[2], top[3], [0.0, 0.0, 1.0]);
        self.push_quad(bot[3], bot[2], bot[1], bot[0], [0.0, 0.0, -1.0]);
        // 4 side walls (outward normals)
        for i in 0..4 {
            let j = (i + 1) % 4;
            let dx = (corners[j].x - corners[i].x) as f64;
            let dy = (corners[j].y - corners[i].y) as f64;
            let len = dx.hypot(dy);
            if len < 1.0 {
                continue;
            }
            let nx = (dy / len) as f32;
            let ny = (-dx / len) as f32;
            self.push_quad(bot[i], bot[j], top[j], top[i], [nx, ny, 0.0]);
        }
    }

    /// Add a thin flat CCW polygon quad/n-gon on `z_nm` facing `+Z` (top) or `-Z` (bottom).
    fn push_flat_poly(&mut self, pts: &[Pt], z_nm: i64, facing_top: bool) {
        if pts.len() < 3 {
            return;
        }
        let z = nm_to_m(z_nm);
        let n = if facing_top { [0.0, 0.0, 1.0] } else { [0.0, 0.0, -1.0] };
        let base = self.positions.len() as u32;
        for &p in pts {
            self.positions.push([nm_to_m(p.x), nm_to_m(p.y), z]);
            self.normals.push(n);
        }
        for i in 1..(pts.len() - 1) {
            let i1 = base + (i as u32);
            let i2 = base + ((i + 1) as u32);
            if facing_top {
                self.indices.extend_from_slice(&[base, i1, i2]);
            } else {
                self.indices.extend_from_slice(&[base, i2, i1]);
            }
        }
    }

    fn push_copper_segment(&mut self, a: Pt, b: Pt, width_nm: i64, z_nm: i64, facing_top: bool) {
        let hw = (width_nm / 2).max(10_000);
        let dx = (b.x - a.x) as f64;
        let dy = (b.y - a.y) as f64;
        let len = dx.hypot(dy);
        if len < 100.0 {
            self.push_copper_octagon(a, hw, z_nm, facing_top);
            return;
        }
        let ux = dx / len;
        let uy = dy / len;
        let px = (-uy * hw as f64).round() as i64;
        let py = (ux * hw as f64).round() as i64;
        // Extend ends slightly by hw/2 for clean miter appearance
        let ex = (ux * (hw as f64) * 0.5).round() as i64;
        let ey = (uy * (hw as f64) * 0.5).round() as i64;
        let a_ext = Pt::new(a.x - ex, a.y - ey);
        let b_ext = Pt::new(b.x + ex, b.y + ey);
        let pts = [
            Pt::new(a_ext.x - px, a_ext.y - py),
            Pt::new(b_ext.x - px, b_ext.y - py),
            Pt::new(b_ext.x + px, b_ext.y + py),
            Pt::new(a_ext.x + px, a_ext.y + py),
        ];
        self.push_flat_poly(&pts, z_nm, facing_top);
    }

    fn push_copper_octagon(&mut self, c: Pt, r_nm: i64, z_nm: i64, facing_top: bool) {
        let r = r_nm.max(10_000) as f64;
        let mut pts = [Pt::default(); 8];
        for (i, slot) in pts.iter_mut().enumerate() {
            let ang = (i as f64) * (core::f64::consts::FRAC_PI_4);
            *slot = Pt::new(
                c.x + (r * ang.cos()).round() as i64,
                c.y + (r * ang.sin()).round() as i64,
            );
        }
        self.push_flat_poly(&pts, z_nm, facing_top);
    }

    fn push_copper_obround(
        &mut self,
        rect: &tracera_core::OrientedRoundRect,
        z_nm: i64,
        facing_top: bool,
    ) {
        if rect.half_w == rect.half_h {
            self.push_copper_octagon(rect.center, rect.half_w, z_nm, facing_top);
            return;
        }
        let r = rect.half_w.min(rect.half_h).max(10_000) as f64;
        let straight = (rect.half_w - rect.half_h).abs();
        let major_x = rect.half_w > rect.half_h;
        let mut pts = [Pt::default(); 10];
        for i in 0..5 {
            let a0 = if major_x {
                ((i as f64) - 2.0) * core::f64::consts::FRAC_PI_4
            } else {
                (i as f64) * core::f64::consts::FRAC_PI_4
            };
            let a1 = a0 + core::f64::consts::PI;
            let (p0, p1) = if major_x {
                (
                    Pt::new(straight + (r * a0.cos()).round() as i64, (r * a0.sin()).round() as i64),
                    Pt::new(-straight + (r * a1.cos()).round() as i64, (r * a1.sin()).round() as i64),
                )
            } else {
                (
                    Pt::new((r * a0.cos()).round() as i64, straight + (r * a0.sin()).round() as i64),
                    Pt::new((r * a1.cos()).round() as i64, -straight + (r * a1.sin()).round() as i64),
                )
            };
            pts[i] = rect.local_to_world(p0);
            pts[i + 5] = rect.local_to_world(p1);
        }
        self.push_flat_poly(&pts, z_nm, facing_top);
    }
}

/// RFC 4648 base64 encoder (zero external dependencies).
fn base64_encode(bytes: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = if chunk.len() > 1 { chunk[1] as u32 } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] as u32 } else { 0 };
        let n = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((n >> 18) & 0x3f) as usize] as char);
        out.push(TABLE[((n >> 12) & 0x3f) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[((n >> 6) & 0x3f) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(TABLE[(n & 0x3f) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

/// Export a self-contained, deterministic glTF 2.0 JSON (`.gltf`) with embedded base64 buffer.
pub fn export_gltf(state: &BoardState) -> Result<String, CoreError> {
    let expanded;
    let st = if state.panel.is_some() {
        expanded = expand_panel(state)?;
        &expanded
    } else {
        state
    };
    let outline = st
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::from_str("board(...) required before glTF 3D export"))?;

    let mut meshes: [PrimMesh; NUM_MATERIALS] = Default::default();
    let half_t = outline.thickness_nm / 2;
    let z_top_cu = half_t + COPPER_Z_OFFSET_NM;
    let z_bot_cu = -half_t - COPPER_Z_OFFSET_NM;

    // 1. FR-4 PCB Substrate prism (triangulated board outline with hole-joined cutouts of thickness_nm)
    let outer = normalize_ccw(&outline.outer);
    if outer.len() >= 3 && polygon_area_2x(&outer) != 0 {
        let merged = join_holes_into_outer(&outer, &outline.cutouts);
        let tris = triangulate_ccw(&merged);
        let z_top = nm_to_m(half_t);
        let z_bot = nm_to_m(-half_t);
        for [i0, i1, i2] in tris {
            let p0 = merged[i0];
            let p1 = merged[i1];
            let p2 = merged[i2];
            let a_t = [nm_to_m(p0.x), nm_to_m(p0.y), z_top];
            let b_t = [nm_to_m(p1.x), nm_to_m(p1.y), z_top];
            let c_t = [nm_to_m(p2.x), nm_to_m(p2.y), z_top];
            meshes[MAT_FR4].push_tri(a_t, b_t, c_t, [0.0, 0.0, 1.0]);

            let a_b = [nm_to_m(p0.x), nm_to_m(p0.y), z_bot];
            let b_b = [nm_to_m(p1.x), nm_to_m(p1.y), z_bot];
            let c_b = [nm_to_m(p2.x), nm_to_m(p2.y), z_bot];
            meshes[MAT_FR4].push_tri(a_b, c_b, b_b, [0.0, 0.0, -1.0]);
        }
        // Outer perimeter side walls
        let n = outer.len();
        for i in 0..n {
            let p0 = outer[i];
            let p1 = outer[(i + 1) % n];
            let dx = (p1.x - p0.x) as f64;
            let dy = (p1.y - p0.y) as f64;
            let len = dx.hypot(dy);
            if len < 1.0 {
                continue;
            }
            let nx = (dy / len) as f32;
            let ny = (-dx / len) as f32;
            meshes[MAT_FR4].push_quad(
                [nm_to_m(p0.x), nm_to_m(p0.y), z_bot],
                [nm_to_m(p1.x), nm_to_m(p1.y), z_bot],
                [nm_to_m(p1.x), nm_to_m(p1.y), z_top],
                [nm_to_m(p0.x), nm_to_m(p0.y), z_top],
                [nx, ny, 0.0],
            );
        }
        // Inner cutout walls
        for cut in &outline.cutouts {
            let cpts = normalize_ccw(cut);
            let cn = cpts.len();
            if cn < 3 || polygon_area_2x(&cpts) == 0 {
                continue;
            }
            for i in 0..cn {
                let p0 = cpts[i];
                let p1 = cpts[(i + 1) % cn];
                let dx = (p1.x - p0.x) as f64;
                let dy = (p1.y - p0.y) as f64;
                let len = dx.hypot(dy);
                if len < 1.0 {
                    continue;
                }
                // Inward normal pointing into the cutout void
                let nx = (-dy / len) as f32;
                let ny = (dx / len) as f32;
                meshes[MAT_FR4].push_quad(
                    [nm_to_m(p1.x), nm_to_m(p1.y), z_bot],
                    [nm_to_m(p0.x), nm_to_m(p0.y), z_bot],
                    [nm_to_m(p0.x), nm_to_m(p0.y), z_top],
                    [nm_to_m(p1.x), nm_to_m(p1.y), z_top],
                    [nx, ny, 0.0],
                );
            }
        }
    }

    // 2. Top & bottom copper pads, tracks, vias, and thermal spokes
    for comp in st.components.values() {
        for pad in &comp.pads {
            if !pad.has_copper() {
                continue;
            }
            let rect = comp.pad_world_oriented(pad);
            for (layer, z_nm, top) in [
                (Layer::Top, z_top_cu, true),
                (Layer::Bottom, z_bot_cu, false),
            ] {
                if !pad.occupies_layer(layer, comp.side) {
                    continue;
                }
                if matches!(pad.shape, PadShape::Circle) && pad.size.0 == pad.size.1 {
                    let r = pad.size.0 / 2;
                    meshes[MAT_COPPER].push_copper_octagon(rect.center, r, z_nm, top);
                } else if matches!(pad.shape, PadShape::Obround)
                    || (matches!(pad.shape, PadShape::Circle) && pad.size.0 != pad.size.1)
                {
                    meshes[MAT_COPPER].push_copper_obround(&rect, z_nm, top);
                } else {
                    let corners = rect.corners();
                    meshes[MAT_COPPER].push_flat_poly(&corners, z_nm, top);
                }
            }
        }
    }
    let lc = st.layer_count();
    for trk in st.tracks.iter() {
        let (z_nm, top) = match trk.layer {
            Layer::Top => (z_top_cu, true),
            Layer::Bottom => (z_bot_cu, false),
            Layer::In1
            | Layer::In2
            | Layer::In3
            | Layer::In4
            | Layer::In5
            | Layer::In6 => continue, // Interior copper hidden inside FR-4 substrate
        };
        meshes[MAT_COPPER].push_copper_segment(trk.a, trk.b, trk.width_nm, z_nm, top);
    }
    for v in st.all_vias() {
        let r = v.outer_dia_nm / 2;
        if v.spans_layer(Layer::Top, lc) {
            meshes[MAT_COPPER].push_copper_octagon(v.pos, r, z_top_cu, true);
        }
        if v.spans_layer(Layer::Bottom, lc) {
            meshes[MAT_COPPER].push_copper_octagon(v.pos, r, z_bot_cu, false);
        }
    }
    for pour in st.pours.iter() {
        let (z_nm, top) = match pour.layer {
            Layer::Top => (z_top_cu, true),
            Layer::Bottom => (z_bot_cu, false),
            Layer::In1
            | Layer::In2
            | Layer::In3
            | Layer::In4
            | Layer::In5
            | Layer::In6 => continue,
        };
        for sp in &pour.spokes {
            meshes[MAT_COPPER].push_copper_segment(sp.a, sp.b, sp.width_nm, z_nm, top);
        }
    }

    // 3. Extruded 3D component body boxes on Top & Bottom
    for comp in st.components.values() {
        if !is_physical_component(comp) {
            continue;
        }
        let body = comp.world_body_oriented();
        if body.half_w <= 0 || body.half_h <= 0 {
            continue;
        }
        let (h_nm, mat_idx) = component_height_and_material(comp);
        let corners = body.corners();
        let (z0, z1) = match comp.side {
            Layer::Bottom => (z_bot_cu - h_nm, z_bot_cu),
            _ => (z_top_cu, z_top_cu + h_nm),
        };
        meshes[mat_idx].push_oriented_box(corners, z0, z1);
    }

    // 4. Pack non-empty primitives into a single 4-byte-aligned binary buffer
    let mut bin: Vec<u8> = Vec::new();
    struct BufferViewMeta {
        offset: usize,
        length: usize,
        target: u32,
    }
    struct AccessorMeta {
        view: usize,
        comp_type: u32,
        count: usize,
        acc_type: &'static str,
        min_max: Option<([f32; 3], [f32; 3])>,
    }
    struct PrimMeta {
        pos_acc: usize,
        norm_acc: usize,
        idx_acc: usize,
        mat: usize,
    }

    let mut views: Vec<BufferViewMeta> = Vec::new();
    let mut accessors: Vec<AccessorMeta> = Vec::new();
    let mut prims: Vec<PrimMeta> = Vec::new();

    for (mat_idx, mesh) in meshes.iter().enumerate() {
        if mesh.indices.is_empty() || mesh.positions.is_empty() {
            continue;
        }

        // Positions (ARRAY_BUFFER = 34962, FLOAT = 5126)
        while !bin.len().is_multiple_of(4) {
            bin.push(0);
        }
        let pos_off = bin.len();
        let mut pmin = [f32::INFINITY; 3];
        let mut pmax = [f32::NEG_INFINITY; 3];
        for p in &mesh.positions {
            for k in 0..3 {
                if p[k] < pmin[k] {
                    pmin[k] = p[k];
                }
                if p[k] > pmax[k] {
                    pmax[k] = p[k];
                }
                bin.extend_from_slice(&p[k].to_le_bytes());
            }
        }
        let pos_view = views.len();
        views.push(BufferViewMeta {
            offset: pos_off,
            length: bin.len() - pos_off,
            target: 34962,
        });
        let pos_acc = accessors.len();
        accessors.push(AccessorMeta {
            view: pos_view,
            comp_type: 5126,
            count: mesh.positions.len(),
            acc_type: "VEC3",
            min_max: Some((pmin, pmax)),
        });

        // Normals (ARRAY_BUFFER = 34962, FLOAT = 5126)
        let norm_off = bin.len();
        for n in &mesh.normals {
            for &c in n {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
        let norm_view = views.len();
        views.push(BufferViewMeta {
            offset: norm_off,
            length: bin.len() - norm_off,
            target: 34962,
        });
        let norm_acc = accessors.len();
        accessors.push(AccessorMeta {
            view: norm_view,
            comp_type: 5126,
            count: mesh.normals.len(),
            acc_type: "VEC3",
            min_max: None,
        });

        // Indices (ELEMENT_ARRAY_BUFFER = 34963, UNSIGNED_INT = 5125)
        let idx_off = bin.len();
        for &ix in &mesh.indices {
            bin.extend_from_slice(&ix.to_le_bytes());
        }
        let idx_view = views.len();
        views.push(BufferViewMeta {
            offset: idx_off,
            length: bin.len() - idx_off,
            target: 34963,
        });
        let idx_acc = accessors.len();
        accessors.push(AccessorMeta {
            view: idx_view,
            comp_type: 5125,
            count: mesh.indices.len(),
            acc_type: "SCALAR",
            min_max: None,
        });

        prims.push(PrimMeta {
            pos_acc,
            norm_acc,
            idx_acc,
            mat: mat_idx,
        });
    }

    if prims.is_empty() || bin.is_empty() {
        return Err(CoreError::from_str("cannot export empty 3D mesh to glTF"));
    }

    let b64 = base64_encode(&bin);

    // 5. Emit deterministic glTF 2.0 JSON
    let mut out = String::with_capacity(b64.len() + 4096);
    out.push_str(
        "{\n  \"asset\": {\"version\": \"2.0\", \"generator\": \"Tracera 0.1.0\"},\n  \"scene\": 0,\n  \"scenes\": [{\"name\": \"PCB\", \"nodes\": [0]}],\n  \"nodes\": [{\"name\": \"Board\", \"mesh\": 0}],\n  \"materials\": [\n",
    );
    let mat_defs: [(&str, [f32; 4], f32, f32); NUM_MATERIALS] = [
        ("FR4_Green", [0.06, 0.34, 0.16, 1.0], 0.05, 0.45),
        ("Copper_ENIG", [0.85, 0.68, 0.28, 1.0], 0.90, 0.25),
        ("IC_Charcoal", [0.12, 0.13, 0.15, 1.0], 0.05, 0.55),
        ("Cap_Ceramic_Tan", [0.72, 0.56, 0.34, 1.0], 0.05, 0.45),
        ("Connector_Silver", [0.78, 0.80, 0.83, 1.0], 0.82, 0.28),
        ("Connector_Ivory", [0.88, 0.86, 0.78, 1.0], 0.05, 0.50),
    ];
    for (mi, (name, rgba, met, rough)) in mat_defs.iter().enumerate() {
        let comma = if mi + 1 < mat_defs.len() { "," } else { "" };
        let _ = writeln!(
            out,
            "    {{\"name\": \"{}\", \"pbrMetallicRoughness\": {{\"baseColorFactor\": [{:.2}, {:.2}, {:.2}, {:.2}], \"metallicFactor\": {:.2}, \"roughnessFactor\": {:.2}}}}}{}",
            name, rgba[0], rgba[1], rgba[2], rgba[3], met, rough, comma
        );
    }
    out.push_str("  ],\n  \"meshes\": [{\n    \"name\": \"PCB_Assembly\",\n    \"primitives\": [\n");
    for (pi, p) in prims.iter().enumerate() {
        let comma = if pi + 1 < prims.len() { "," } else { "" };
        let _ = writeln!(
            out,
            "      {{\"attributes\": {{\"POSITION\": {}, \"NORMAL\": {}}}, \"indices\": {}, \"material\": {}, \"mode\": 4}}{}",
            p.pos_acc, p.norm_acc, p.idx_acc, p.mat, comma
        );
    }
    out.push_str("    ]\n  }],\n  \"accessors\": [\n");
    for (ai, a) in accessors.iter().enumerate() {
        let comma = if ai + 1 < accessors.len() { "," } else { "" };
        let _ = write!(
            out,
            "    {{\"bufferView\": {}, \"componentType\": {}, \"count\": {}, \"type\": \"{}\"",
            a.view, a.comp_type, a.count, a.acc_type
        );
        if let Some((mn, mx)) = a.min_max {
            let _ = write!(
                out,
                ", \"min\": [{}, {}, {}], \"max\": [{}, {}, {}]",
                clean_f32(mn[0]),
                clean_f32(mn[1]),
                clean_f32(mn[2]),
                clean_f32(mx[0]),
                clean_f32(mx[1]),
                clean_f32(mx[2])
            );
        }
        out.push('}');
        out.push_str(comma);
        out.push('\n');
    }
    out.push_str("  ],\n  \"bufferViews\": [\n");
    for (vi, v) in views.iter().enumerate() {
        let comma = if vi + 1 < views.len() { "," } else { "" };
        let _ = writeln!(
            out,
            "    {{\"buffer\": 0, \"byteOffset\": {}, \"byteLength\": {}, \"target\": {}}}{}",
            v.offset, v.length, v.target, comma
        );
    }
    let _ = write!(
        out,
        "  ],\n  \"buffers\": [{{\"byteLength\": {}, \"uri\": \"data:application/octet-stream;base64,{}\"}}]\n}}\n",
        bin.len(),
        b64
    );
    Ok(out)
}

struct StepWriter {
    next_id: usize,
    body: String,
}

#[inline(never)]
fn push_id_list(out: &mut String, ids: &[usize]) {
    for (i, &id) in ids.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(out, "#{}", id);
    }
}

impl StepWriter {
    fn new() -> Self {
        Self {
            next_id: 1,
            body: String::with_capacity(16_384),
        }
    }

    #[inline(never)]
    fn emit(&mut self, entity: &str) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        let _ = writeln!(self.body, "#{} = {};", id, entity);
        id
    }

    #[inline(never)]
    fn emit_fmt(&mut self, args: std::fmt::Arguments<'_>) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        let _ = write!(self.body, "#{} = ", id);
        let _ = std::fmt::write(&mut self.body, args);
        self.body.push_str(";\n");
        id
    }

    #[inline(never)]
    fn vec3_entity(&mut self, kind: &str, x: f64, y: f64, z: f64) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        let _ = write!(self.body, "#{} = {}('',(", id, kind);
        push_step_num(&mut self.body, x);
        self.body.push(',');
        push_step_num(&mut self.body, y);
        self.body.push(',');
        push_step_num(&mut self.body, z);
        self.body.push_str("));\n");
        id
    }

    fn pt3(&mut self, x: f64, y: f64, z: f64) -> usize {
        self.vec3_entity("CARTESIAN_POINT", x, y, z)
    }

    fn dir3(&mut self, x: f64, y: f64, z: f64) -> usize {
        self.vec3_entity("DIRECTION", x, y, z)
    }

    #[inline(never)]
    fn oriented_edge(&mut self, e: usize, fwd: bool) -> usize {
        let s = if fwd { ".T." } else { ".F." };
        self.emit_fmt(format_args!("ORIENTED_EDGE('',*,*,#{},{})", e, s))
    }

    #[inline(never)]
    fn edge_loop_from_ids(&mut self, oes: &[usize]) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        let _ = write!(self.body, "#{} = EDGE_LOOP('',(", id);
        push_id_list(&mut self.body, oes);
        self.body.push_str("));\n");
        id
    }

    #[inline(never)]
    fn face_bound(&mut self, outer: bool, loop_id: usize) -> usize {
        let kind = if outer { "FACE_OUTER_BOUND" } else { "FACE_BOUND" };
        self.emit_fmt(format_args!("{}('',#{},.T.)", kind, loop_id))
    }

    #[inline(never)]
    fn advanced_face(&mut self, bounds: &[usize], plane_id: usize) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        let _ = write!(self.body, "#{} = ADVANCED_FACE('',(", id);
        push_id_list(&mut self.body, bounds);
        let _ = writeln!(self.body, "),#{},.T.);", plane_id);
        id
    }

    #[inline(never)]
    fn emit_loop_bound(&mut self, edges: &[usize], rev: bool, fwd: bool, outer: bool) -> usize {
        let mut oes = Vec::with_capacity(edges.len());
        if rev {
            for &e in edges.iter().rev() {
                oes.push(self.oriented_edge(e, fwd));
            }
        } else {
            for &e in edges {
                oes.push(self.oriented_edge(e, fwd));
            }
        }
        let lp = self.edge_loop_from_ids(&oes);
        self.face_bound(outer, lp)
    }

    #[inline(never)]
    fn edge_curve(&mut self, v0: usize, v1: usize, p0: [f64; 3], p1: [f64; 3]) -> usize {
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let dz = p1[2] - p0[2];
        let len = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-9);
        let origin = self.pt3(p0[0], p0[1], p0[2]);
        let dir = self.dir3(dx / len, dy / len, dz / len);
        let vec = self.emit_fmt(format_args!("VECTOR('',#{},1.0)", dir));
        let line = self.emit_fmt(format_args!("LINE('',#{},#{})", origin, vec));
        self.emit_fmt(format_args!("EDGE_CURVE('',#{},#{},#{},.T.)", v0, v1, line))
    }

    #[inline(never)]
    fn plane(&mut self, origin: [f64; 3], normal: [f64; 3], ref_dir: [f64; 3]) -> usize {
        let o = self.pt3(origin[0], origin[1], origin[2]);
        let n = self.dir3(normal[0], normal[1], normal[2]);
        let r = self.dir3(ref_dir[0], ref_dir[1], ref_dir[2]);
        let ax = self.emit_fmt(format_args!("AXIS2_PLACEMENT_3D('',#{},#{},#{})", o, n, r));
        self.emit_fmt(format_args!("PLANE('',#{})", ax))
    }

    /// Emit bottom/top vertices, bottom/top/vertical edges, and side wall faces for an outer or hole ring.
    #[inline(never)]
    #[allow(clippy::type_complexity)]
    fn emit_ring_and_walls(
        &mut self,
        poly: &[Pt],
        z0_mm: f64,
        z1_mm: f64,
        is_hole: bool,
        faces: &mut Vec<usize>,
    ) -> (Vec<[f64; 3]>, Vec<[f64; 3]>, Vec<usize>, Vec<usize>) {
        let n = poly.len();
        let mut pb: Vec<[f64; 3]> = Vec::with_capacity(n);
        let mut pt_top: Vec<[f64; 3]> = Vec::with_capacity(n);
        let mut vb: Vec<usize> = Vec::with_capacity(n);
        let mut vt: Vec<usize> = Vec::with_capacity(n);
        for &p in poly {
            let x = nm_to_mm_f64(p.x);
            let y = nm_to_mm_f64(p.y);
            pb.push([x, y, z0_mm]);
            pt_top.push([x, y, z1_mm]);
            let cb = self.pt3(x, y, z0_mm);
            vb.push(self.emit_fmt(format_args!("VERTEX_POINT('',#{})", cb)));
            let ct = self.pt3(x, y, z1_mm);
            vt.push(self.emit_fmt(format_args!("VERTEX_POINT('',#{})", ct)));
        }
        let mut eb: Vec<usize> = Vec::with_capacity(n);
        let mut et: Vec<usize> = Vec::with_capacity(n);
        let mut ev: Vec<usize> = Vec::with_capacity(n);
        for i in 0..n {
            let j = (i + 1) % n;
            eb.push(self.edge_curve(vb[i], vb[j], pb[i], pb[j]));
            et.push(self.edge_curve(vt[i], vt[j], pt_top[i], pt_top[j]));
            ev.push(self.edge_curve(vb[i], vt[i], pb[i], pt_top[i]));
        }
        for i in 0..n {
            let j = (i + 1) % n;
            let dx = pb[j][0] - pb[i][0];
            let dy = pb[j][1] - pb[i][1];
            let len = dx.hypot(dy).max(1e-9);
            let sign = if is_hole { -1.0 } else { 1.0 };
            let nx = sign * dy / len;
            let ny = -sign * dx / len;
            let rx = sign * dx / len;
            let ry = sign * dy / len;
            let oes = if is_hole {
                [
                    self.oriented_edge(eb[i], false),
                    self.oriented_edge(ev[i], true),
                    self.oriented_edge(et[i], true),
                    self.oriented_edge(ev[j], false),
                ]
            } else {
                [
                    self.oriented_edge(eb[i], true),
                    self.oriented_edge(ev[j], true),
                    self.oriented_edge(et[i], false),
                    self.oriented_edge(ev[i], false),
                ]
            };
            let el = self.edge_loop_from_ids(&oes);
            let fb = self.face_bound(true, el);
            let origin = if is_hole { pb[j] } else { pb[i] };
            let pl = self.plane(origin, [nx, ny, 0.0], [rx, ry, 0.0]);
            faces.push(self.advanced_face(&[fb], pl));
        }
        (pb, pt_top, eb, et)
    }

    /// Emit a watertight `MANIFOLD_SOLID_BREP` prism extruded from CCW `outer` polygon
    /// (plus optional CCW `holes`) over `[z0_mm, z1_mm]`.
    #[inline(never)]
    fn emit_prism_solid(
        &mut self,
        name: &str,
        outer: &[Pt],
        holes: &[Vec<Pt>],
        z0_mm: f64,
        z1_mm: f64,
    ) -> Option<usize> {
        let poly = normalize_ccw(outer);
        let n = poly.len();
        if n < 3 || z1_mm <= z0_mm || polygon_area_2x(&poly) == 0 {
            return None;
        }

        let mut faces: Vec<usize> = Vec::with_capacity(n + 2);
        let (pb, pt_top, eb, et) = self.emit_ring_and_walls(&poly, z0_mm, z1_mm, false, &mut faces);

        // Top & bottom outer bounds
        let mut top_bounds: Vec<usize> = vec![self.emit_loop_bound(&et, false, true, true)];
        let mut bot_bounds: Vec<usize> = vec![self.emit_loop_bound(&eb, true, false, true)];

        // Optional interior cutout holes (inner FACE_BOUNDs + inward wall faces)
        for hole in holes {
            let hpoly = normalize_ccw(hole);
            if hpoly.len() < 3 || polygon_area_2x(&hpoly) == 0 {
                continue;
            }
            let (_, _, heb, het) =
                self.emit_ring_and_walls(&hpoly, z0_mm, z1_mm, true, &mut faces);
            top_bounds.push(self.emit_loop_bound(&het, true, false, false));
            bot_bounds.push(self.emit_loop_bound(&heb, false, true, false));
        }

        // Top face (+Z) & Bottom face (-Z)
        let top_plane = self.plane(pt_top[0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        faces.push(self.advanced_face(&top_bounds, top_plane));

        let bot_plane = self.plane(pb[0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]);
        faces.push(self.advanced_face(&bot_bounds, bot_plane));

        let shell = self.next_id;
        self.next_id += 1;
        let _ = write!(self.body, "#{} = CLOSED_SHELL('',(", shell);
        push_id_list(&mut self.body, &faces);
        self.body.push_str("));\n");
        let safe_name = step_escape(name);
        Some(self.emit_fmt(format_args!("MANIFOLD_SOLID_BREP('{}',#{})", safe_name, shell)))
    }
}

fn step_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '\'' => out.push_str("''"),
            '\n' | '\r' => out.push(' '),
            c if c.is_ascii() => out.push(c),
            _ => out.push('_'),
        }
    }
    out
}

/// Export a deterministic ISO-10303-21 STEP AP214 (`.step`) mechanical enclosure model
/// containing the exact extruded PCB substrate solid plus oriented 3D component bounding boxes.
#[inline(never)]
pub fn export_step(state: &BoardState) -> Result<String, CoreError> {
    let expanded;
    let st = if state.panel.is_some() {
        expanded = expand_panel(state)?;
        &expanded
    } else {
        state
    };
    let outline = st
        .outline
        .as_ref()
        .ok_or_else(|| CoreError::from_str("board(...) required before STEP 3D export"))?;

    let mut w = StepWriter::new();

    // AP214 Product Definition & Geometric Representation Context (mm, rad, sr)
    let app_ctx = w.emit("APPLICATION_CONTEXT('automotive design')");
    w.emit_fmt(format_args!(
        "APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{})",
        app_ctx
    ));
    let prod_ctx = w.emit_fmt(format_args!("PRODUCT_CONTEXT('',#{},'mechanical')", app_ctx));
    let prod = w.emit_fmt(format_args!("PRODUCT('PCB','Tracera PCB','',(#{}))", prod_ctx));
    let pdf = w.emit_fmt(format_args!("PRODUCT_DEFINITION_FORMATION('',$,#{})", prod));
    let pd_ctx = w.emit_fmt(format_args!(
        "PRODUCT_DEFINITION_CONTEXT('part definition',#{},'design')",
        app_ctx
    ));
    let pd = w.emit_fmt(format_args!("PRODUCT_DEFINITION('design','',#{},#{})", pdf, pd_ctx));
    let pds = w.emit_fmt(format_args!("PRODUCT_DEFINITION_SHAPE('','',#{})", pd));

    let len_unit = w.emit("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )");
    let ang_unit = w.emit("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )");
    let sr_unit = w.emit("( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )");
    let unc = w.emit_fmt(format_args!(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-04),#{},'distance_accuracy_value','confusion accuracy')",
        len_unit
    ));
    let geom_ctx = w.emit_fmt(format_args!(
        "( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{},#{},#{})) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY') )",
        unc, len_unit, ang_unit, sr_unit
    ));

    let origin = w.pt3(0.0, 0.0, 0.0);
    let z_dir = w.dir3(0.0, 0.0, 1.0);
    let x_dir = w.dir3(1.0, 0.0, 0.0);
    let root_axis = w.emit_fmt(format_args!(
        "AXIS2_PLACEMENT_3D('Origin',#{},#{},#{})",
        origin, z_dir, x_dir
    ));

    let mut items: Vec<usize> = vec![root_axis];

    // 1. PCB Substrate solid (exact Edge.Cuts polygon + cutouts, thickness_nm)
    let half_t_mm = nm_to_mm_f64(outline.thickness_nm) * 0.5;
    if let Some(sub_id) =
        w.emit_prism_solid("PCB_Substrate", &outline.outer, &outline.cutouts, -half_t_mm, half_t_mm)
    {
        items.push(sub_id);
    }

    // 2. Exact 3D oriented component bounding-box solids
    for comp in st.components.values() {
        if !is_physical_component(comp) {
            continue;
        }
        let body = comp.world_body_oriented();
        if body.half_w <= 0 || body.half_h <= 0 {
            continue;
        }
        let (h_nm, _) = component_height_and_material(comp);
        let h_mm = nm_to_mm_f64(h_nm);
        let (z0, z1) = match comp.side {
            Layer::Bottom => (-half_t_mm - h_mm, -half_t_mm),
            _ => (half_t_mm, half_t_mm + h_mm),
        };
        let corners = body.corners();
        let solid_name = format!("{}_{}", comp.refdes, comp.footprint_name);
        if let Some(cid) = w.emit_prism_solid(&solid_name, &corners, &[], z0, z1) {
            items.push(cid);
        }
    }

    if items.len() <= 1 {
        return Err(CoreError::from_str("cannot export empty 3D B-Rep to STEP"));
    }

    let rep = w.next_id;
    w.next_id += 1;
    let _ = write!(w.body, "#{} = ADVANCED_BREP_SHAPE_REPRESENTATION('PCB',(", rep);
    push_id_list(&mut w.body, &items);
    let _ = writeln!(w.body, "),#{});", geom_ctx);
    w.emit_fmt(format_args!("SHAPE_DEFINITION_REPRESENTATION(#{},#{})", pds, rep));

    let mut out = String::with_capacity(w.body.len() + 512);
    out.push_str(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('Tracera 3D PCB Mechanical Model'),'2;1');\nFILE_NAME('board.step','1980-01-01T00:00:00',('Tracera'),('Tracera'),'Tracera 0.1.0','Tracera','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;\n",
    );
    out.push_str(&w.body);
    out.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tracera_core::point_in_polygon;

    fn fmt_step_num(v: f64) -> String {
        let mut s = String::new();
        push_step_num(&mut s, v);
        s
    }

    fn fmt_f32_json(v: f32) -> String {
        format!("{}", clean_f32(v))
    }

    fn assert_triangulation_matches_area(outer: &[Pt], cutouts: &[Vec<Pt>]) {
        let outer_ccw = normalize_ccw(outer);
        let merged = join_holes_into_outer(&outer_ccw, cutouts);
        let tris = triangulate_ccw(&merged);
        assert!(!tris.is_empty(), "expected non-empty triangulation");

        let mut total_area_2x: i128 = 0;
        for &[i0, i1, i2] in &tris {
            let p0 = merged[i0];
            let p1 = merged[i1];
            let p2 = merged[i2];
            let area = cross2_i128(p0, p1, p2);
            assert!(area > 0, "triangle must be strictly CCW: {:?} {:?} {:?}", p0, p1, p2);
            total_area_2x += area;

            let centroid = Pt::new((p0.x + p1.x + p2.x) / 3, (p0.y + p1.y + p2.y) / 3);
            for cut in cutouts {
                let c_norm = normalize_ccw(cut);
                if c_norm.len() >= 3 && polygon_area_2x(&c_norm) != 0 {
                    assert!(
                        !point_in_polygon(centroid, &c_norm),
                        "triangle centroid {:?} fell inside cutout!",
                        centroid
                    );
                }
            }
        }

        let expected_area_2x: i128 = polygon_area_2x(&outer_ccw)
            - cutouts
                .iter()
                .map(|c| {
                    let cn = normalize_ccw(c);
                    if cn.len() >= 3 {
                        polygon_area_2x(&cn).abs()
                    } else {
                        0
                    }
                })
                .sum::<i128>();
        assert_eq!(
            total_area_2x, expected_area_2x,
            "triangulated area must exactly equal outer - cutouts"
        );
    }

    #[test]
    fn test_hole_joining_single_and_multiple_cutouts() {
        let outer = vec![
            Pt::new(0, 0),
            Pt::new(40 * NM_PER_MM, 0),
            Pt::new(40 * NM_PER_MM, 30 * NM_PER_MM),
            Pt::new(0, 30 * NM_PER_MM),
        ];
        // Single central rectangular cutout (classic failure case for old centroid filter)
        let cut1 = vec![
            Pt::new(10 * NM_PER_MM, 8 * NM_PER_MM),
            Pt::new(30 * NM_PER_MM, 8 * NM_PER_MM),
            Pt::new(30 * NM_PER_MM, 22 * NM_PER_MM),
            Pt::new(10 * NM_PER_MM, 22 * NM_PER_MM),
        ];
        assert_triangulation_matches_area(&outer, &[cut1]);

        // Multiple cutouts including collinear Y and concave L-shape
        let c_left = vec![
            Pt::new(4 * NM_PER_MM, 5 * NM_PER_MM),
            Pt::new(12 * NM_PER_MM, 5 * NM_PER_MM),
            Pt::new(12 * NM_PER_MM, 15 * NM_PER_MM),
            Pt::new(4 * NM_PER_MM, 15 * NM_PER_MM),
        ];
        let c_mid_l = vec![
            Pt::new(16 * NM_PER_MM, 5 * NM_PER_MM),
            Pt::new(26 * NM_PER_MM, 5 * NM_PER_MM),
            Pt::new(26 * NM_PER_MM, 10 * NM_PER_MM),
            Pt::new(21 * NM_PER_MM, 10 * NM_PER_MM),
            Pt::new(21 * NM_PER_MM, 22 * NM_PER_MM),
            Pt::new(16 * NM_PER_MM, 22 * NM_PER_MM),
        ];
        let c_right = vec![
            Pt::new(30 * NM_PER_MM, 5 * NM_PER_MM),
            Pt::new(36 * NM_PER_MM, 5 * NM_PER_MM),
            Pt::new(36 * NM_PER_MM, 15 * NM_PER_MM),
            Pt::new(30 * NM_PER_MM, 15 * NM_PER_MM),
        ];
        assert_triangulation_matches_area(&outer, &[c_left, c_mid_l, c_right]);
    }

    #[test]
    fn test_hole_joining_mousebite_panel_cutouts() {
        let mut st = BoardState::new();
        st.outline = Some(std::sync::Arc::new(tracera_core::BoardOutline::rect(
            20 * NM_PER_MM,
            15 * NM_PER_MM,
            1_600_000,
            1,
        )));
        st.panel = Some(tracera_core::PanelConfig {
            cols: 2,
            rows: 2,
            rail_nm: 5 * NM_PER_MM,
            gap_nm: 2 * NM_PER_MM,
            style: tracera_core::PanelStyle::MouseBite,
        });
        let expanded = expand_panel(&st).unwrap();
        let outline = expanded.outline.as_ref().unwrap();
        assert_eq!(outline.cutouts.len(), 3, "expected 3 comb cutouts on 2x2 mousebite panel");
        assert_triangulation_matches_area(&outline.outer, &outline.cutouts);
        let gltf = export_gltf(&st).unwrap();
        assert!(gltf.contains("\"version\": \"2.0\""));
        let step = export_step(&st).unwrap();
        assert!(step.contains("MANIFOLD_SOLID_BREP('PCB_Substrate'"));
    }

    #[test]
    fn test_fmt_step_num_and_f32_json_guards() {
        assert_eq!(fmt_step_num(f64::NAN), "0.0");
        assert_eq!(fmt_step_num(f64::INFINITY), "0.0");
        assert_eq!(fmt_step_num(f64::NEG_INFINITY), "0.0");
        assert_eq!(fmt_step_num(-0.0), "0.0");

        assert_eq!(fmt_f32_json(-0.0), "0");
        assert_eq!(fmt_f32_json(f32::NAN), "0");
        let v = nm_to_m(1_234_567);
        let parsed: f32 = fmt_f32_json(v).parse().unwrap();
        assert_eq!(parsed.to_bits(), v.to_bits(), "f32 JSON must round-trip bit-exactly");
    }

    #[test]
    fn test_r4_gltf_nonsquare_circle_pad_emits_obround_polygon() {
        let rect = tracera_core::OrientedRoundRect::new(
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            3_000_000,
            1_000_000,
            0,
            0,
        );
        let mut mesh = PrimMesh::default();
        mesh.push_copper_obround(&rect, 0, true);
        // 10-vertex stadium polygon -> 8 fan triangles (24 indices), spanning X=[8.5..11.5] mm
        assert_eq!(mesh.positions.len(), 10);
        assert_eq!(mesh.indices.len(), 24);
        let min_x = mesh.positions.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min);
        let max_x = mesh.positions.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max);
        let min_y = mesh.positions.iter().map(|p| p[1]).fold(f32::INFINITY, f32::min);
        let max_y = mesh.positions.iter().map(|p| p[1]).fold(f32::NEG_INFINITY, f32::max);
        assert!((max_x - min_x - 0.003).abs() < 1e-5, "obround X span must be 3.0mm, got {}", max_x - min_x);
        assert!((max_y - min_y - 0.001).abs() < 1e-5, "obround Y span must be 1.0mm, got {}", max_y - min_y);
    }
}
