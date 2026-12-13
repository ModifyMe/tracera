//! Excellon 2 NC Drill exporter (board-PTH.drl & board-NPTH.drl) (§6).
//! Uses explicit decimal coordinates (`;FILE_FORMAT=3:3`, `METRIC`, `FMAT,2`) — zero TZ/LZ ambiguity!
//! Supports plated & non-plated oblong slots via Excellon `G85`.

use std::collections::BTreeMap;
use std::fmt::Write;

use tracera_core::{expand_panel, fmt_nm_mm, BoardState, HoleType, Pt};

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
enum DrillHit {
    Round(Pt),
    Slot(Pt, Pt),
}

fn export_drl(
    hits_by_dia: BTreeMap<i64, Vec<DrillHit>>,
    plated: bool,
    span_lo: u8,
    span_hi: u8,
    layer_count: u8,
) -> String {
    let mut out = String::with_capacity(2048);
    let _ = writeln!(out, "M48");
    let (plating, kind) = if !plated {
        ("NonPlated", "NPTH")
    } else if span_lo == 1 && span_hi == layer_count {
        ("Plated", "PTH")
    } else if span_lo == 1 || span_hi == layer_count {
        ("Plated", "Blind")
    } else {
        ("Plated", "Buried")
    };
    let _ = writeln!(out, "; DRILL file {{Tracera 0.1.0}} ({})", kind);
    let _ = writeln!(out, "; FORMAT={{-:-/ absolute / metric / decimal}}");
    let _ = writeln!(
        out,
        ";#@! TF.FileFunction,{},{},{},{}",
        plating, span_lo, span_hi, kind
    );
    let _ = writeln!(out, "FMAT,2");
    let _ = writeln!(out, ";FILE_FORMAT=3:3");
    let _ = writeln!(out, "METRIC");

    let mut tool_ids: Vec<(u32, i64, Vec<DrillHit>)> = Vec::new();
    for (idx, (dia, mut hits)) in hits_by_dia.into_iter().enumerate() {
        let tid = (idx + 1) as u32;
        tracera_core::compact_sort(&mut hits);
        let _ = writeln!(out, "T{:02}C{}", tid, fmt_nm_mm(dia, 3));
        tool_ids.push((tid, dia, hits));
    }
    let _ = writeln!(out, "%");
    let _ = writeln!(out, "G90");
    let _ = writeln!(out, "G05");

    for (tid, _, hits) in tool_ids {
        let _ = writeln!(out, "T{:02}", tid);
        for hit in hits {
            match hit {
                DrillHit::Round(p) => {
                    let _ = writeln!(out, "X{}Y{}", fmt_nm_mm(p.x, 3), fmt_nm_mm(p.y, 3));
                }
                DrillHit::Slot(a, b) => {
                    let _ = writeln!(
                        out,
                        "X{}Y{}G85X{}Y{}",
                        fmt_nm_mm(a.x, 3),
                        fmt_nm_mm(a.y, 3),
                        fmt_nm_mm(b.x, 3),
                        fmt_nm_mm(b.y, 3)
                    );
                    // Re-assert drill mode immediately after G85 slot before any subsequent hit or tool switch.
                    let _ = writeln!(out, "G05");
                }
            }
        }
    }
    let _ = writeln!(out, "T00");
    let _ = writeln!(out, "M30");
    out
}

fn collect_plated_by_span(st: &BoardState) -> BTreeMap<(u8, u8), BTreeMap<i64, Vec<DrillHit>>> {
    let lc = st.layer_count();
    let mut by_span: BTreeMap<(u8, u8), BTreeMap<i64, Vec<DrillHit>>> = BTreeMap::new();
    // Vias (including component-owned thermal vias!) grouped by physical drill span
    for v in st.all_vias() {
        let span = v.span_range(lc);
        by_span
            .entry(span)
            .or_default()
            .entry(v.drill_nm)
            .or_default()
            .push(DrillHit::Round(v.pos));
    }
    // Plated THT pads & plated slots always span through-board (1..=lc)
    for comp in st.components.values() {
        for pad in &comp.pads {
            if pad.hole_type != HoleType::Pth {
                continue;
            }
            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                let hit = if p0 == p1 {
                    DrillHit::Round(p0)
                } else {
                    DrillHit::Slot(p0, p1)
                };
                by_span
                    .entry((1, lc))
                    .or_default()
                    .entry(dia)
                    .or_default()
                    .push(hit);
            }
        }
    }
    by_span
}

pub fn export_excellon_pth(state: &BoardState) -> String {
    let expanded;
    let st = if state.panel.is_some() {
        if let Ok(exp) = expand_panel(state) {
            expanded = exp;
            &expanded
        } else {
            state
        }
    } else {
        state
    };
    let lc = st.layer_count();
    let mut by_span = collect_plated_by_span(st);
    let map = by_span.remove(&(1, lc)).unwrap_or_default();
    export_drl(map, true, 1, lc, lc)
}

/// Export all plated Excellon drill files grouped by physical `(p_min, p_max)` drill span:
/// - `{base_name}-PTH.drl` for `(1, lc)` (`TF.FileFunction,Plated,1,{lc},PTH`)
/// - `{base_name}-L{lo}_L{hi}.drl` for each non-empty blind (`Blind`) or buried (`Buried`) span.
///
/// Omits an empty `-PTH.drl` ONLY if at least one non-through span `.drl` exists.
#[inline(never)]
pub fn export_excellon_span_files(state: &BoardState, base_name: &str) -> Vec<(String, String)> {
    let expanded;
    let st = if state.panel.is_some() {
        if let Ok(exp) = expand_panel(state) {
            expanded = exp;
            &expanded
        } else {
            state
        }
    } else {
        state
    };
    let lc = st.layer_count();
    let mut by_span = collect_plated_by_span(st);
    let thru = by_span.remove(&(1, lc));
    let has_non_thru = !by_span.is_empty();
    let mut files = Vec::with_capacity(by_span.len() + 1);
    if let Some(map) = thru {
        files.push((format!("{}-PTH.drl", base_name), export_drl(map, true, 1, lc, lc)));
    } else if !has_non_thru {
        files.push((
            format!("{}-PTH.drl", base_name),
            export_drl(BTreeMap::new(), true, 1, lc, lc),
        ));
    }
    for ((lo, hi), map) in by_span {
        files.push((
            format!("{}-L{}_L{}.drl", base_name, lo, hi),
            export_drl(map, true, lo, hi, lc),
        ));
    }
    files
}

pub fn has_npth_drills(state: &BoardState) -> bool {
    let expanded;
    let st = if state.panel.is_some() {
        if let Ok(exp) = expand_panel(state) {
            expanded = exp;
            &expanded
        } else {
            state
        }
    } else {
        state
    };
    for comp in st.components.values() {
        for pad in &comp.pads {
            if pad.hole_type == HoleType::Npth && comp.pad_slot_capsule(pad).is_some() {
                return true;
            }
        }
    }
    false
}

pub fn export_excellon_npth(state: &BoardState) -> String {
    let expanded;
    let st = if state.panel.is_some() {
        if let Ok(exp) = expand_panel(state) {
            expanded = exp;
            &expanded
        } else {
            state
        }
    } else {
        state
    };
    let mut map: BTreeMap<i64, Vec<DrillHit>> = BTreeMap::new();
    for comp in st.components.values() {
        for pad in &comp.pads {
            if pad.hole_type != HoleType::Npth {
                continue;
            }
            if let Some((p0, p1, dia)) = comp.pad_slot_capsule(pad) {
                let hit = if p0 == p1 {
                    DrillHit::Round(p0)
                } else {
                    DrillHit::Slot(p0, p1)
                };
                map.entry(dia).or_default().push(hit);
            }
        }
    }
    let lc = st.layer_count();
    export_drl(map, false, 1, lc, lc)
}
