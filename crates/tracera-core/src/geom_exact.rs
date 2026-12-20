//! Exact integer geometry kernel: i64 nanometers for storage, i128 for all
//! dot/cross/squared-distance/intersection predicates. Zero float drift.

use crate::guardrails::{CoreError, MAX_COORD_NM, NM_PER_MM};

/// Fixed-point scale for unit axis vectors (2^20 = 1_048_576).
pub const FP20_SHIFT: u32 = 20;
pub const FP20_ONE: i64 = 1 << FP20_SHIFT;

/// 2D point in integer nanometers (1 mm = 1_000_000 nm).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Pt {
    pub x: i64,
    pub y: i64,
}

impl Pt {
    #[inline]
    pub const fn new(x: i64, y: i64) -> Self {
        Self { x, y }
    }

    #[inline]
    pub const fn add(self, o: Pt) -> Pt {
        Pt::new(self.x + o.x, self.y + o.y)
    }

    #[inline]
    pub const fn sub(self, o: Pt) -> Pt {
        Pt::new(self.x - o.x, self.y - o.y)
    }
}

/// Axis-aligned bounding box in integer nanometers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RectNm {
    pub min_x: i64,
    pub min_y: i64,
    pub max_x: i64,
    pub max_y: i64,
}

impl RectNm {
    pub const fn new(min_x: i64, min_y: i64, max_x: i64, max_y: i64) -> Self {
        Self {
            min_x,
            min_y,
            max_x,
            max_y,
        }
    }

    pub const fn from_center_size(c: Pt, w: i64, h: i64) -> Self {
        let hw = w / 2;
        let hh = h / 2;
        Self {
            min_x: c.x - hw,
            min_y: c.y - hh,
            max_x: c.x + (w - hw),
            max_y: c.y + (h - hh),
        }
    }

    #[inline]
    pub const fn width(&self) -> i64 {
        self.max_x - self.min_x
    }

    #[inline]
    pub const fn height(&self) -> i64 {
        self.max_y - self.min_y
    }

    #[inline]
    pub const fn center(&self) -> Pt {
        Pt::new((self.min_x + self.max_x) / 2, (self.min_y + self.max_y) / 2)
    }

    #[inline]
    pub const fn expand(&self, margin: i64) -> Self {
        Self {
            min_x: self.min_x - margin,
            min_y: self.min_y - margin,
            max_x: self.max_x + margin,
            max_y: self.max_y + margin,
        }
    }

    #[inline]
    pub const fn intersects(&self, other: &RectNm) -> bool {
        self.min_x <= other.max_x
            && self.max_x >= other.min_x
            && self.min_y <= other.max_y
            && self.max_y >= other.min_y
    }

    #[inline]
    pub const fn strictly_overlaps(&self, other: &RectNm) -> bool {
        self.min_x < other.max_x
            && self.max_x > other.min_x
            && self.min_y < other.max_y
            && self.max_y > other.min_y
    }

    #[inline]
    pub const fn contains_pt(&self, p: Pt) -> bool {
        p.x >= self.min_x && p.x <= self.max_x && p.y >= self.min_y && p.y <= self.max_y
    }

    #[inline]
    pub fn union(&self, other: &RectNm) -> Self {
        Self {
            min_x: self.min_x.min(other.min_x),
            min_y: self.min_y.min(other.min_y),
            max_x: self.max_x.max(other.max_x),
            max_y: self.max_y.max(other.max_y),
        }
    }
}

/// Oriented rounded rectangle (used for exact DRC on rotated pads and courtyards).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OrientedRoundRect {
    pub center: Pt,
    pub half_w: i64,
    pub half_h: i64,
    pub corner_r: i64,
    /// Fixed-point (<< 20) local X unit axis (cos, sin).
    pub axis_x: Pt,
    /// Fixed-point (<< 20) local Y unit axis (-sin, cos).
    pub axis_y: Pt,
}

impl OrientedRoundRect {
    pub fn new(center: Pt, w: i64, h: i64, corner_r: i64, rot_mdeg: i32) -> Self {
        let (c, s) = cos_sin_fp20(rot_mdeg);
        let half_w = w.max(0) / 2;
        let half_h = h.max(0) / 2;
        let r = corner_r.max(0).min(half_w).min(half_h);
        Self {
            center,
            half_w,
            half_h,
            corner_r: r,
            axis_x: Pt::new(c, s),
            axis_y: Pt::new(-s, c),
        }
    }

    /// Project a world point into this shape's local coordinate frame (nm) via i128.
    #[inline]
    pub fn world_to_local(&self, p: Pt) -> Pt {
        let dx = (p.x - self.center.x) as i128;
        let dy = (p.y - self.center.y) as i128;
        let lx = ((dx * self.axis_x.x as i128 + dy * self.axis_x.y as i128) >> FP20_SHIFT) as i64;
        let ly = ((dx * self.axis_y.x as i128 + dy * self.axis_y.y as i128) >> FP20_SHIFT) as i64;
        Pt::new(lx, ly)
    }

    /// Transform a local point back to world coordinates (nm) via i128.
    #[inline]
    pub fn local_to_world(&self, lp: Pt) -> Pt {
        let lx = lp.x as i128;
        let ly = lp.y as i128;
        let wx = self.center.x
            + (((lx * self.axis_x.x as i128 + ly * self.axis_y.x as i128) >> FP20_SHIFT) as i64);
        let wy = self.center.y
            + (((lx * self.axis_x.y as i128 + ly * self.axis_y.y as i128) >> FP20_SHIFT) as i64);
        Pt::new(wx, wy)
    }

    /// Four outer corners (ignoring corner_r) in CCW order.
    pub fn corners(&self) -> [Pt; 4] {
        [
            self.local_to_world(Pt::new(-self.half_w, -self.half_h)),
            self.local_to_world(Pt::new(self.half_w, -self.half_h)),
            self.local_to_world(Pt::new(self.half_w, self.half_h)),
            self.local_to_world(Pt::new(-self.half_w, self.half_h)),
        ]
    }

    /// Conservative axis-aligned bounding box in world coordinates.
    pub fn bbox(&self) -> RectNm {
        let ex = (((self.half_w as i128 * self.axis_x.x.abs() as i128
            + self.half_h as i128 * self.axis_y.x.abs() as i128)
            >> FP20_SHIFT) as i64)
            + 2;
        let ey = (((self.half_w as i128 * self.axis_x.y.abs() as i128
            + self.half_h as i128 * self.axis_y.y.abs() as i128)
            >> FP20_SHIFT) as i64)
            + 2;
        RectNm::new(
            self.center.x - ex,
            self.center.y - ey,
            self.center.x + ex,
            self.center.y + ey,
        )
    }
}

/// Convert millimeters (f64) to exact i64 nanometers with finiteness & +/-1000 mm bounds check.
pub fn mm_to_nm(mm: f64) -> Result<i64, CoreError> {
    if !mm.is_finite() {
        return Err(CoreError::from_str("non-finite coordinate/dimension"));
    }
    let scaled = (mm * (NM_PER_MM as f64)).round();
    if scaled.abs() > MAX_COORD_NM as f64 {
        return Err(CoreError::fmt(format_args!(
            "coordinate/dimension {:.3} mm exceeds +/-1000 mm limit",
            mm
        )));
    }
    Ok(scaled as i64)
}

/// Validate a nanometer coordinate stays within +/-1000 mm.
pub fn check_coord_nm(nm: i64) -> Result<i64, CoreError> {
    if nm.abs() > MAX_COORD_NM {
        return Err(CoreError::fmt(format_args!(
            "coordinate {} nm exceeds +/-1000 mm limit",
            nm
        )));
    }
    Ok(nm)
}

/// Normalize millidegrees into [0, 360_000).
#[inline]
pub fn norm_mdeg(mdeg: i32) -> i32 {
    mdeg.rem_euclid(360_000)
}

/// Convert degrees (f64) to normalized millidegrees.
pub fn deg_to_mdeg(deg: f64) -> Result<i32, CoreError> {
    if !deg.is_finite() || deg.abs() > 1e7 {
        return Err(CoreError::from_str("invalid rotation angle"));
    }
    let m = (deg * 1000.0).round() as i64;
    Ok(m.rem_euclid(360_000) as i32)
}

/// Deterministic fixed-point (<< 20) (cos, sin) for millidegrees.
/// Exact for multiples of 90 deg; high-precision deterministic rounding otherwise.
pub fn cos_sin_fp20(mdeg: i32) -> (i64, i64) {
    match norm_mdeg(mdeg) {
        0 => (FP20_ONE, 0),
        90_000 => (0, FP20_ONE),
        180_000 => (-FP20_ONE, 0),
        270_000 => (0, -FP20_ONE),
        m => {
            let rad = (m as f64) * (core::f64::consts::PI / 180_000.0);
            let c = (rad.cos() * (FP20_ONE as f64)).round() as i64;
            let s = (rad.sin() * (FP20_ONE as f64)).round() as i64;
            (c, s)
        }
    }
}

/// Rotate a local offset around (0,0) by rot_mdeg CCW using fixed-point i128.
#[inline]
pub fn rotate_pt(p: Pt, rot_mdeg: i32) -> Pt {
    let m = norm_mdeg(rot_mdeg);
    match m {
        0 => p,
        90_000 => Pt::new(-p.y, p.x),
        180_000 => Pt::new(-p.x, -p.y),
        270_000 => Pt::new(p.y, -p.x),
        _ => {
            let (c, s) = cos_sin_fp20(m);
            let x = ((p.x as i128 * c as i128 - p.y as i128 * s as i128) >> FP20_SHIFT) as i64;
            let y = ((p.x as i128 * s as i128 + p.y as i128 * c as i128) >> FP20_SHIFT) as i64;
            Pt::new(x, y)
        }
    }
}

/// Transform a component-local point into board world coordinates (handling bottom-side X mirror).
#[inline]
pub fn local_to_board(local: Pt, comp_pos: Pt, comp_rot_mdeg: i32, mirrored_bottom: bool) -> Pt {
    let p = if mirrored_bottom {
        Pt::new(-local.x, local.y)
    } else {
        local
    };
    comp_pos.add(rotate_pt(p, comp_rot_mdeg))
}

/// Pure integer formatting of nanometers as decimal millimeters with `decimals` (0..=6).
/// Guarantees zero "-0.000" and zero float-formatting drift.
pub fn fmt_nm_mm(nm: i64, decimals: u32) -> String {
    let dec = decimals.min(6);
    let divisor = 10_i64.pow(6 - dec);
    let rounded = if nm >= 0 {
        (nm + divisor / 2) / divisor
    } else {
        (nm - divisor / 2) / divisor
    };
    if rounded == 0 {
        return if dec == 0 {
            "0".to_string()
        } else {
            format!("0.{:0width$}", 0, width = dec as usize)
        };
    }
    let sign = if rounded < 0 { "-" } else { "" };
    let abs = rounded.unsigned_abs();
    if dec == 0 {
        format!("{}{}", sign, abs)
    } else {
        let scale = 10_u64.pow(dec);
        let int_part = abs / scale;
        let frac_part = abs % scale;
        format!("{}{}.{:0width$}", sign, int_part, frac_part, width = dec as usize)
    }
}

// ---------------------------------------------------------------------------
// Exact i128 predicates
// ---------------------------------------------------------------------------

#[inline]
pub fn dot128(ax: i64, ay: i64, bx: i64, by: i64) -> i128 {
    (ax as i128) * (bx as i128) + (ay as i128) * (by as i128)
}

#[inline]
pub fn cross128(ax: i64, ay: i64, bx: i64, by: i64) -> i128 {
    (ax as i128) * (by as i128) - (ay as i128) * (bx as i128)
}

#[inline]
pub fn dist_sq128(a: Pt, b: Pt) -> i128 {
    let dx = (a.x - b.x) as i128;
    let dy = (a.y - b.y) as i128;
    dx * dx + dy * dy
}

/// Integer square root of a non-negative i128 (floor).
pub fn isqrt128(n: i128) -> i64 {
    if n <= 0 {
        return 0;
    }
    let u = n as u128;
    let mut x = (u as f64).sqrt() as u128;
    if x == 0 {
        x = 1;
    }
    loop {
        let next = (x + u / x) >> 1;
        if next >= x {
            break;
        }
        x = next;
    }
    while (x + 1) * (x + 1) <= u {
        x += 1;
    }
    while x * x > u {
        x -= 1;
    }
    x as i64
}

/// Exact test: is squared distance from point `p` to segment `(a, b)` strictly less than `r^2`?
/// Uses pure i128 arithmetic with zero division.
pub fn point_to_segment_lt(p: Pt, a: Pt, b: Pt, r: i64) -> bool {
    if r <= 0 {
        return false;
    }
    let r2 = (r as i128) * (r as i128);
    let ux = b.x - a.x;
    let uy = b.y - a.y;
    let vx = p.x - a.x;
    let vy = p.y - a.y;
    let len2 = dot128(ux, uy, ux, uy);
    if len2 == 0 {
        return dot128(vx, vy, vx, vy) < r2;
    }
    let proj = dot128(vx, vy, ux, uy);
    if proj <= 0 {
        return dot128(vx, vy, vx, vy) < r2;
    }
    if proj >= len2 {
        let wx = p.x - b.x;
        let wy = p.y - b.y;
        return dot128(wx, wy, wx, wy) < r2;
    }
    let c = cross128(vx, vy, ux, uy);
    // |cross| <= 2 * (10^9)^2 = 2e18 -> c^2 <= 4e36 < i128::MAX (1.7e38)
    // r2 <= 4e18, len2 <= 4e18 -> r2 * len2 <= 1.6e37 < i128::MAX
    c * c < r2 * len2
}

/// Point-to-segment squared distance in i128 (rounded to nearest nm^2).
pub fn point_to_segment_dist_sq(p: Pt, a: Pt, b: Pt) -> i128 {
    let ux = b.x - a.x;
    let uy = b.y - a.y;
    let vx = p.x - a.x;
    let vy = p.y - a.y;
    let len2 = dot128(ux, uy, ux, uy);
    if len2 == 0 {
        return dot128(vx, vy, vx, vy);
    }
    let proj = dot128(vx, vy, ux, uy);
    if proj <= 0 {
        return dot128(vx, vy, vx, vy);
    }
    if proj >= len2 {
        let wx = p.x - b.x;
        let wy = p.y - b.y;
        return dot128(wx, wy, wx, wy);
    }
    let c = cross128(vx, vy, ux, uy);
    (c * c) / len2
}

/// Exact segment-segment intersection test (inclusive of touching endpoints).
pub fn segments_intersect(a1: Pt, a2: Pt, b1: Pt, b2: Pt) -> bool {
    let d1 = cross128(b2.x - b1.x, b2.y - b1.y, a1.x - b1.x, a1.y - b1.y);
    let d2 = cross128(b2.x - b1.x, b2.y - b1.y, a2.x - b1.x, a2.y - b1.y);
    let d3 = cross128(a2.x - a1.x, a2.y - a1.y, b1.x - a1.x, b1.y - a1.y);
    let d4 = cross128(a2.x - a1.x, a2.y - a1.y, b2.x - a1.x, b2.y - a1.y);

    if ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)) {
        return true;
    }
    let on_seg = |p: Pt, q: Pt, r: Pt| -> bool {
        r.x >= p.x.min(q.x) && r.x <= p.x.max(q.x) && r.y >= p.y.min(q.y) && r.y <= p.y.max(q.y)
    };
    (d1 == 0 && on_seg(b1, b2, a1))
        || (d2 == 0 && on_seg(b1, b2, a2))
        || (d3 == 0 && on_seg(a1, a2, b1))
        || (d4 == 0 && on_seg(a1, a2, b2))
}

/// Exact segment-segment distance < r test (pure i128, zero division).
pub fn segment_to_segment_lt(a1: Pt, a2: Pt, b1: Pt, b2: Pt, r: i64) -> bool {
    if r <= 0 {
        return false;
    }
    if segments_intersect(a1, a2, b1, b2) {
        return true;
    }
    point_to_segment_lt(a1, b1, b2, r)
        || point_to_segment_lt(a2, b1, b2, r)
        || point_to_segment_lt(b1, a1, a2, r)
        || point_to_segment_lt(b2, a1, a2, r)
}

/// Segment-to-segment squared distance (i128).
pub fn segment_to_segment_dist_sq(a1: Pt, a2: Pt, b1: Pt, b2: Pt) -> i128 {
    if segments_intersect(a1, a2, b1, b2) {
        return 0;
    }
    point_to_segment_dist_sq(a1, b1, b2)
        .min(point_to_segment_dist_sq(a2, b1, b2))
        .min(point_to_segment_dist_sq(b1, a1, a2))
        .min(point_to_segment_dist_sq(b2, a1, a2))
}

/// Distance from point `p` (in world coords) to an `OrientedRoundRect` (nm, 0 if inside).
pub fn point_to_oriented_roundrect_dist(p: Pt, rect: &OrientedRoundRect) -> i64 {
    let lp = rect.world_to_local(p);
    let inner_hw = (rect.half_w - rect.corner_r).max(0);
    let inner_hh = (rect.half_h - rect.corner_r).max(0);
    let dx = (lp.x.abs() - inner_hw).max(0) as i128;
    let dy = (lp.y.abs() - inner_hh).max(0) as i128;
    let d_inner = isqrt128(dx * dx + dy * dy);
    (d_inner - rect.corner_r).max(0)
}

/// Distance from segment `(a, b)` (world coords) to an `OrientedRoundRect` (nm, 0 if intersecting).
pub fn segment_to_oriented_roundrect_dist(a: Pt, b: Pt, rect: &OrientedRoundRect) -> i64 {
    let la = rect.world_to_local(a);
    let lb = rect.world_to_local(b);
    let inner_hw = (rect.half_w - rect.corner_r).max(0);
    let inner_hh = (rect.half_h - rect.corner_r).max(0);

    // Quick inside test against inner box
    let inner_box = RectNm::new(-inner_hw, -inner_hh, inner_hw, inner_hh);
    if inner_box.contains_pt(la) || inner_box.contains_pt(lb) {
        return 0;
    }

    let c0 = Pt::new(-inner_hw, -inner_hh);
    let c1 = Pt::new(inner_hw, -inner_hh);
    let c2 = Pt::new(inner_hw, inner_hh);
    let c3 = Pt::new(-inner_hw, inner_hh);
    let edges = [(c0, c1), (c1, c2), (c2, c3), (c3, c0)];

    let mut min_d2 = i128::MAX;
    for (e0, e1) in edges {
        let d2 = segment_to_segment_dist_sq(la, lb, e0, e1);
        if d2 < min_d2 {
            min_d2 = d2;
            if min_d2 == 0 {
                break;
            }
        }
    }
    let d_inner = isqrt128(min_d2);
    (d_inner - rect.corner_r).max(0)
}

/// Distance between two oriented rounded rectangles (nm, 0 if overlapping).
pub fn oriented_roundrect_dist(a: &OrientedRoundRect, b: &OrientedRoundRect) -> i64 {
    if !a.bbox().expand(0).intersects(&b.bbox()) {
        // Still compute exact distance via inner edges below
    }
    let inner_corners = |r: &OrientedRoundRect| -> [Pt; 4] {
        let hw = (r.half_w - r.corner_r).max(0);
        let hh = (r.half_h - r.corner_r).max(0);
        [
            r.local_to_world(Pt::new(-hw, -hh)),
            r.local_to_world(Pt::new(hw, -hh)),
            r.local_to_world(Pt::new(hw, hh)),
            r.local_to_world(Pt::new(-hw, hh)),
        ]
    };
    let ca = inner_corners(a);
    let cb = inner_corners(b);

    // Check center containment (catches one box completely inside the other)
    if point_to_oriented_roundrect_dist(a.center, b) == 0
        || point_to_oriented_roundrect_dist(b.center, a) == 0
    {
        return 0;
    }

    let mut min_d2 = i128::MAX;
    for i in 0..4 {
        let a0 = ca[i];
        let a1 = ca[(i + 1) % 4];
        for j in 0..4 {
            let b0 = cb[j];
            let b1 = cb[(j + 1) % 4];
            let d2 = segment_to_segment_dist_sq(a0, a1, b0, b1);
            if d2 < min_d2 {
                min_d2 = d2;
                if min_d2 == 0 {
                    return 0;
                }
            }
        }
    }
    let d = isqrt128(min_d2);
    (d - a.corner_r - b.corner_r).max(0)
}

/// Signed 2x area of a polygon in i128 (positive = CCW, negative = CW).
pub fn polygon_area_2x(poly: &[Pt]) -> i128 {
    if poly.len() < 3 {
        return 0;
    }
    let mut sum: i128 = 0;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        sum += (a.x as i128) * (b.y as i128) - (b.x as i128) * (a.y as i128);
    }
    sum
}

/// Ray-casting point-in-polygon (inclusive of boundary edges).
pub fn point_in_polygon(p: Pt, poly: &[Pt]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        // Boundary check
        if cross128(b.x - a.x, b.y - a.y, p.x - a.x, p.y - a.y) == 0
            && p.x >= a.x.min(b.x)
            && p.x <= a.x.max(b.x)
            && p.y >= a.y.min(b.y)
            && p.y <= a.y.max(b.y)
        {
            return true;
        }
        let cond = (a.y > p.y) != (b.y > p.y);
        if cond {
            // x_intersect > p.x  <=>  (p.y - a.y)*(b.x - a.x)/(b.y - a.y) + a.x > p.x
            let dy = (b.y - a.y) as i128;
            let lhs = ((p.x - a.x) as i128) * dy;
            let rhs = ((p.y - a.y) as i128) * ((b.x - a.x) as i128);
            let crosses = if dy > 0 { lhs < rhs } else { lhs > rhs };
            if crosses {
                inside = !inside;
            }
        }
    }
    inside
}

/// Check if a simple polygon has any non-adjacent self-intersecting edges.
pub fn polygon_is_self_intersecting(poly: &[Pt]) -> bool {
    let n = poly.len();
    if n < 4 {
        return false;
    }
    for i in 0..n {
        let a1 = poly[i];
        let a2 = poly[(i + 1) % n];
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let b1 = poly[j];
            let b2 = poly[(j + 1) % n];
            if segments_intersect(a1, a2, b1, b2) {
                return true;
            }
        }
    }
    false
}

/// Bounding box of a non-empty polygon.
pub fn polygon_bbox(poly: &[Pt]) -> RectNm {
    if poly.is_empty() {
        return RectNm::default();
    }
    let mut r = RectNm::new(poly[0].x, poly[0].y, poly[0].x, poly[0].y);
    for &p in &poly[1..] {
        r.min_x = r.min_x.min(p.x);
        r.min_y = r.min_y.min(p.y);
        r.max_x = r.max_x.max(p.x);
        r.max_y = r.max_y.max(p.y);
    }
    r
}

/// Generate a CCW rounded-rectangle polygon for a board [0..w] x [0..h].
/// Arcs are discretized with inscribed chords (<= 0.01 mm sagitta, clamped 4..=32 segs/corner).
pub fn rect_with_corner_radius_poly(w: i64, h: i64, r: i64) -> Vec<Pt> {
    if r <= 0 {
        return vec![Pt::new(0, 0), Pt::new(w, 0), Pt::new(w, h), Pt::new(0, h)];
    }
    // Choose segment count per 90 deg arc so chord sagitta <= 10_000 nm (0.01 mm)
    let r_f = r as f64;
    let max_sag = 10_000.0_f64;
    let segs = if r_f <= max_sag {
        4
    } else {
        let cos_half = (1.0 - max_sag / r_f).clamp(-1.0, 1.0);
        let dtheta = 2.0 * cos_half.acos();
        ((core::f64::consts::FRAC_PI_2 / dtheta).ceil() as usize).clamp(4, 32)
    };
    let mut pts = Vec::with_capacity(4 * (segs + 1));
    // Corners in CCW order: SE, NE, NW, SW
    let corners = [
        (Pt::new(w - r, r), -core::f64::consts::FRAC_PI_2, 0.0),
        (Pt::new(w - r, h - r), 0.0, core::f64::consts::FRAC_PI_2),
        (
            Pt::new(r, h - r),
            core::f64::consts::FRAC_PI_2,
            core::f64::consts::PI,
        ),
        (
            Pt::new(r, r),
            core::f64::consts::PI,
            3.0 * core::f64::consts::FRAC_PI_2,
        ),
    ];
    for (center, a0, a1) in corners {
        for i in 0..=segs {
            let t = (i as f64) / (segs as f64);
            let ang = a0 + (a1 - a0) * t;
            let px = center.x + (r_f * ang.cos()).round() as i64;
            let py = center.y + (r_f * ang.sin()).round() as i64;
            let pt = Pt::new(px, py);
            if pts.last().copied() != Some(pt) {
                pts.push(pt);
            }
        }
    }
    if pts.len() > 1 && pts.first() == pts.last() {
        pts.pop();
    }
    pts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_fmt_nm_mm() {
        assert_eq!(fmt_nm_mm(0, 3), "0.000");
        assert_eq!(fmt_nm_mm(-1, 3), "0.000"); // no "-0.000"!
        assert_eq!(fmt_nm_mm(12_345_678, 3), "12.346");
        assert_eq!(fmt_nm_mm(-1_500_000, 2), "-1.50");
        assert_eq!(fmt_nm_mm(150_000, 6), "0.150000");
    }

    #[test]
    fn test_i128_large_board_no_overflow() {
        // 500 mm diagonal segment, point 0.15 mm away
        let a = Pt::new(0, 0);
        let b = Pt::new(500 * NM_PER_MM, 500 * NM_PER_MM);
        let p = Pt::new(250 * NM_PER_MM - 106_066, 250 * NM_PER_MM + 106_066); // ~150_000 nm
        assert!(!point_to_segment_lt(p, a, b, 149_000));
        assert!(point_to_segment_lt(p, a, b, 151_000));
    }

    #[test]
    fn test_oriented_roundrect_dist() {
        let r = OrientedRoundRect::new(Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM), 2 * NM_PER_MM, NM_PER_MM, 200_000, 90_000);
        // Rotated 90 deg -> half_x = 0.5 mm, half_y = 1.0 mm
        assert_eq!(point_to_oriented_roundrect_dist(Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM), &r), 0);
        let d = point_to_oriented_roundrect_dist(Pt::new(11 * NM_PER_MM, 10 * NM_PER_MM), &r);
        assert!((d - 500_000).abs() <= 5);
    }

    #[test]
    fn test_coord_bounds() {
        assert!(mm_to_nm(1000.0).is_ok());
        assert!(mm_to_nm(1000.1).is_err());
        assert!(mm_to_nm(f64::NAN).is_err());
        assert!(mm_to_nm(f64::INFINITY).is_err());
    }
}
