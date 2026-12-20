//! Deterministic Vec-backed uniform spatial hash grid (2.0 mm cells) with
//! generational epoch deduplication — zero HashMap/HashSet nondeterminism.

use crate::geom_exact::RectNm;
use crate::guardrails::NM_PER_MM;

pub const DEFAULT_CELL_NM: i64 = 2 * NM_PER_MM;

#[derive(Debug, Clone)]
pub struct SpatialHash {
    origin_x: i64,
    origin_y: i64,
    cell_nm: i64,
    cols: usize,
    rows: usize,
    cells: Vec<Vec<u32>>,
    overflow: Vec<u32>,
    item_count: usize,
}

impl SpatialHash {
    pub fn new(bounds: RectNm, cell_nm: i64) -> Self {
        let bw = bounds.width().max(0) as i128;
        let bh = bounds.height().max(0) as i128;
        let max_span = bw.max(bh);
        // Ensure (span + 2 * pad) = (span + 4 * cell) fits within 512 cells:
        // span + 4 * cell <= 512 * cell  <=>  cell >= ceil(span / 508).
        let min_cell_for_grid = ((max_span + 507) / 508) as i64;
        let cell = cell_nm.max(500_000).max(min_cell_for_grid); // >= 0.5 mm
        let pad = cell * 2;
        let origin_x = bounds.min_x.saturating_sub(pad);
        let origin_y = bounds.min_y.saturating_sub(pad);
        let w = (bw + 2 * (pad as i128)).max(cell as i128);
        let h = (bh + 2 * (pad as i128)).max(cell as i128);
        let cols = ((w + cell as i128 - 1) / cell as i128).clamp(1, 512) as usize;
        let rows = ((h + cell as i128 - 1) / cell as i128).clamp(1, 512) as usize;
        Self {
            origin_x,
            origin_y,
            cell_nm: cell,
            cols,
            rows,
            cells: vec![Vec::new(); cols * rows],
            overflow: Vec::new(),
            item_count: 0,
        }
    }

    pub fn insert(&mut self, id: u32, bbox: RectNm) {
        self.item_count = self.item_count.max(id as usize + 1);
        let c0 = self.col_of(bbox.min_x);
        let c1 = self.col_of(bbox.max_x);
        let r0 = self.row_of(bbox.min_y);
        let r1 = self.row_of(bbox.max_y);

        if c1 < 0 || r1 < 0 || c0 >= self.cols as isize || r0 >= self.rows as isize {
            self.overflow.push(id);
            return;
        }
        let clipped = c0 < 0 || r0 < 0 || c1 >= self.cols as isize || r1 >= self.rows as isize;
        let cx0 = c0.max(0) as usize;
        let cx1 = c1.min(self.cols as isize - 1) as usize;
        let cy0 = r0.max(0) as usize;
        let cy1 = r1.min(self.rows as isize - 1) as usize;
        let span_cells = (cx1 - cx0 + 1).saturating_mul(cy1 - cy0 + 1);
        if span_cells > 64 {
            self.overflow.push(id);
            return;
        }
        if clipped {
            self.overflow.push(id);
        }
        for r in cy0..=cy1 {
            let row_off = r * self.cols;
            for c in cx0..=cx1 {
                self.cells[row_off + c].push(id);
            }
        }
    }

    /// Deterministic query returning unique sorted object IDs whose bboxes intersect `query`.
    pub fn query(&self, query: RectNm, out: &mut Vec<u32>, epochs: &mut Vec<u32>, cur_epoch: &mut u32) {
        self.query_unsorted(query, out, epochs, cur_epoch);
        crate::compact_sort(out);
    }

    /// Deterministic query returning unique object IDs in cell-traversal order (no sort).
    /// Safe for order-independent predicates (e.g., boolean clearance checks in A*).
    pub fn query_unsorted(
        &self,
        query: RectNm,
        out: &mut Vec<u32>,
        epochs: &mut Vec<u32>,
        cur_epoch: &mut u32,
    ) {
        out.clear();
        if epochs.len() < self.item_count {
            epochs.resize(self.item_count, 0);
        }
        *cur_epoch = cur_epoch.wrapping_add(1);
        if *cur_epoch == 0 {
            epochs.fill(0);
            *cur_epoch = 1;
        }
        let ep = *cur_epoch;

        let c0 = self.col_of(query.min_x).max(0) as usize;
        let c1 = self.col_of(query.max_x).min(self.cols as isize - 1);
        let r0 = self.row_of(query.min_y).max(0) as usize;
        let r1 = self.row_of(query.max_y).min(self.rows as isize - 1);

        if c1 >= 0 && r1 >= 0 {
            let cx1 = c1 as usize;
            let cy1 = r1 as usize;
            if c0 <= cx1 && r0 <= cy1 {
                for r in r0..=cy1 {
                    let row_off = r * self.cols;
                    for c in c0..=cx1 {
                        for &id in &self.cells[row_off + c] {
                            let idx = id as usize;
                            if epochs[idx] != ep {
                                epochs[idx] = ep;
                                out.push(id);
                            }
                        }
                    }
                }
            }
        }
        for &id in &self.overflow {
            let idx = id as usize;
            if epochs[idx] != ep {
                epochs[idx] = ep;
                out.push(id);
            }
        }
    }

    #[inline]
    fn col_of(&self, x: i64) -> isize {
        let q = (x as i128 - self.origin_x as i128).div_euclid(self.cell_nm as i128);
        q.clamp(isize::MIN as i128, isize::MAX as i128) as isize
    }

    #[inline]
    fn row_of(&self, y: i64) -> isize {
        let q = (y as i128 - self.origin_y as i128).div_euclid(self.cell_nm as i128);
        q.clamp(isize::MIN as i128, isize::MAX as i128) as isize
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_spatial_hash_boundary_straddling_no_false_negative() {
        let bounds = RectNm::new(0, 0, 20 * NM_PER_MM, 20 * NM_PER_MM);
        let mut sh = SpatialHash::new(bounds, 2 * NM_PER_MM);
        // Item straddling the negative X grid boundary (origin_x = -4mm)
        sh.insert(0, RectNm::new(-10 * NM_PER_MM, 0, 2 * NM_PER_MM, 5 * NM_PER_MM));
        // Item straddling the positive X grid boundary (> 24mm)
        sh.insert(1, RectNm::new(20 * NM_PER_MM, 0, 35 * NM_PER_MM, 5 * NM_PER_MM));

        let mut out = Vec::new();
        let mut epochs = Vec::new();
        let mut ep = 0u32;

        // Query wholly outside negative X boundary, overlapping item 0
        sh.query(
            RectNm::new(-9 * NM_PER_MM, NM_PER_MM, -6 * NM_PER_MM, 3 * NM_PER_MM),
            &mut out,
            &mut epochs,
            &mut ep,
        );
        assert!(out.contains(&0), "straddling item 0 must not be missed");

        // Query wholly outside positive X boundary, overlapping item 1
        sh.query(
            RectNm::new(30 * NM_PER_MM, NM_PER_MM, 34 * NM_PER_MM, 3 * NM_PER_MM),
            &mut out,
            &mut epochs,
            &mut ep,
        );
        assert!(out.contains(&1), "straddling item 1 must not be missed");

        // Query inside grid overlapping item 0 must deduplicate
        sh.query(
            RectNm::new(0, 0, 2 * NM_PER_MM, 2 * NM_PER_MM),
            &mut out,
            &mut epochs,
            &mut ep,
        );
        assert_eq!(out.iter().filter(|&&id| id == 0).count(), 1);
    }

    #[test]
    fn test_spatial_hash_enlarges_cell_for_large_bounds() {
        // 1500 mm wide board with 1 mm requested cell would otherwise overflow 512 cells
        let bounds = RectNm::new(0, 0, 1500 * NM_PER_MM, 100 * NM_PER_MM);
        let mut sh = SpatialHash::new(bounds, NM_PER_MM);
        assert!(sh.cols <= 512 && sh.rows <= 512);
        // Item near far right edge (1490 mm) must sit inside grid (not overflow)
        sh.insert(7, RectNm::new(1485 * NM_PER_MM, 10 * NM_PER_MM, 1495 * NM_PER_MM, 20 * NM_PER_MM));
        assert!(sh.overflow.is_empty(), "item within bounds must fit in 512-cell grid");

        let mut out = Vec::new();
        let mut epochs = Vec::new();
        let mut ep = 0u32;
        sh.query(
            RectNm::new(1488 * NM_PER_MM, 12 * NM_PER_MM, 1492 * NM_PER_MM, 18 * NM_PER_MM),
            &mut out,
            &mut epochs,
            &mut ep,
        );
        assert_eq!(out, vec![7]);
    }
}
