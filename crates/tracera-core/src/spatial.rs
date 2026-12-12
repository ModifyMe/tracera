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
        let cell = cell_nm.max(500_000); // >= 0.5 mm
        let pad = cell * 2;
        let origin_x = bounds.min_x - pad;
        let origin_y = bounds.min_y - pad;
        let w = (bounds.width() + 2 * pad).max(cell);
        let h = (bounds.height() + 2 * pad).max(cell);
        let cols = ((w + cell - 1) / cell).clamp(1, 512) as usize;
        let rows = ((h + cell - 1) / cell).clamp(1, 512) as usize;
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
        let cx0 = c0.max(0) as usize;
        let cx1 = c1.min(self.cols as isize - 1) as usize;
        let cy0 = r0.max(0) as usize;
        let cy1 = r1.min(self.rows as isize - 1) as usize;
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
        out.sort_unstable();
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
        (x - self.origin_x).div_euclid(self.cell_nm) as isize
    }

    #[inline]
    fn row_of(&self, y: i64) -> isize {
        (y - self.origin_y).div_euclid(self.cell_nm) as isize
    }
}
