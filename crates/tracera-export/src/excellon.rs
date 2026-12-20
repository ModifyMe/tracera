//! Excellon 2 NC Drill exporter (board-PTH.drl & board-NPTH.drl) (§6).
//! Uses explicit decimal coordinates (`;FILE_FORMAT=3:3`, `METRIC`, `FMAT,2`) — zero TZ/LZ ambiguity!
//! Supports plated & non-plated oblong slots via Excellon `G85`.

use std::fmt::Write;

use tracera_core::{expand_panel, fmt_nm_mm, BoardState, CoreError, HoleType, Pt};

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
enum DrillHit {
    Round(Pt),
    Slot(Pt, Pt),
}

type DiaHits = Vec<(i64, Vec<DrillHit>)>;
type SpanHits = Vec<((u8, u8), DiaHits)>;

fn push_dia_hit(hits_by_dia: &mut DiaHits, dia: i64, hit: DrillHit) {
    let hits = if let Some(pos) = hits_by_dia.iter().position(|e| e.0 == dia) {
        &mut hits_by_dia[pos].1
    } else {
        let mut i = hits_by_dia.len();
        hits_by_dia.push((dia, Vec::new()));
        while i > 0 && hits_by_dia[i - 1].0 > dia {
            hits_by_dia.swap(i - 1, i);
            i -= 1;
        }
        &mut hits_by_dia[i].1
    };
    let mut j = hits.len();
    hits.push(hit);
    while j > 0 && hits[j - 1] > hits[j] {
        hits.swap(j - 1, j);
        j -= 1;
    }
}

fn push_span_hit(by_span: &mut SpanHits, span: (u8, u8), dia: i64, hit: DrillHit) {
    let dia_hits = if let Some(pos) = by_span.iter().position(|e| e.0 == span) {
        &mut by_span[pos].1
    } else {
        let mut i = by_span.len();
        by_span.push((span, Vec::new()));
        while i > 0 && by_span[i - 1].0 > span {
            by_span.swap(i - 1, i);
            i -= 1;
        }
        &mut by_span[i].1
    };
    push_dia_hit(dia_hits, dia, hit);
}

#[inline(never)]
fn push_xy(out: &mut String, p: Pt) {
    out.push('X');
    out.push_str(&fmt_nm_mm(p.x, 3));
    out.push('Y');
    out.push_str(&fmt_nm_mm(p.y, 3));
}

fn export_drl(
    hits_by_dia: DiaHits,
    plated: bool,
    span_lo: u8,
    span_hi: u8,
    layer_count: u8,
) -> String {
    let mut out = String::with_capacity(2048);
    let (plating, kind) = if !plated {
        ("NonPlated", "NPTH")
    } else if span_lo == 1 && span_hi == layer_count {
        ("Plated", "PTH")
    } else if span_lo == 1 || span_hi == layer_count {
        ("Plated", "Blind")
    } else {
        ("Plated", "Buried")
    };
    let _ = write!(
        out,
        "M48\n; DRILL file {{Tracera 0.1.0}} ({kind})\n; FORMAT={{-:-/ absolute / metric / decimal}}\n;#@! TF.FileFunction,{plating},{span_lo},{span_hi},{kind}\nFMAT,2\n;FILE_FORMAT=3:3\nMETRIC\n"
    );

    let mut tool_ids: Vec<(u32, Vec<DrillHit>)> = Vec::with_capacity(hits_by_dia.len());
    for (idx, (dia, hits)) in hits_by_dia.into_iter().enumerate() {
        let tid = (idx + 1) as u32;
        let _ = writeln!(out, "T{:02}C{}", tid, fmt_nm_mm(dia, 3));
        tool_ids.push((tid, hits));
    }
    out.push_str("%\nG90\nG05\n");

    for (tid, hits) in tool_ids {
        let _ = writeln!(out, "T{:02}", tid);
        for hit in hits {
            match hit {
                DrillHit::Round(p) => {
                    push_xy(&mut out, p);
                    out.push('\n');
                }
                DrillHit::Slot(a, b) => {
                    push_xy(&mut out, a);
                    out.push_str("G85");
                    push_xy(&mut out, b);
                    // Re-assert drill mode immediately after G85 slot before any subsequent hit or tool switch.
                    out.push_str("\nG05\n");
                }
            }
        }
    }
    out.push_str("T00\nM30\n");
    out
}

fn collect_plated_by_span(st: &BoardState) -> SpanHits {
    let lc = st.layer_count();
    let mut by_span: SpanHits = Vec::new();
    // Vias (including component-owned thermal vias!) grouped by physical drill span
    for v in st.all_vias() {
        let span = v.span_range(lc);
        push_span_hit(&mut by_span, span, v.drill_nm, DrillHit::Round(v.pos));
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
                push_span_hit(&mut by_span, (1, lc), dia, hit);
            }
        }
    }
    by_span
}

#[inline(never)]
fn maybe_expand_panel(state: &BoardState) -> Result<Option<BoardState>, CoreError> {
    if state.panel.is_some() {
        Ok(Some(expand_panel(state)?))
    } else {
        Ok(None)
    }
}

pub fn export_excellon_pth(state: &BoardState) -> Result<String, CoreError> {
    let expanded = maybe_expand_panel(state)?;
    let st = expanded.as_ref().unwrap_or(state);
    let lc = st.layer_count();
    let mut hits = Vec::new();
    for (span, h) in collect_plated_by_span(st) {
        if span == (1, lc) {
            hits = h;
            break;
        }
    }
    Ok(export_drl(hits, true, 1, lc, lc))
}

/// Export all plated Excellon drill files grouped by physical `(p_min, p_max)` drill span:
/// - `{base_name}-PTH.drl` for `(1, lc)` (`TF.FileFunction,Plated,1,{lc},PTH`)
/// - `{base_name}-L{lo}_L{hi}.drl` for each non-empty blind (`Blind`) or buried (`Buried`) span.
///
/// Omits an empty `-PTH.drl` ONLY if at least one non-through span `.drl` exists.
#[inline(never)]
pub fn export_excellon_span_files(
    state: &BoardState,
    base_name: &str,
) -> Result<Vec<(String, String)>, CoreError> {
    let expanded = maybe_expand_panel(state)?;
    let st = expanded.as_ref().unwrap_or(state);
    let lc = st.layer_count();
    let mut thru = None;
    let mut non_thru = Vec::new();
    for (span, hits) in collect_plated_by_span(st) {
        if span == (1, lc) {
            thru = Some(hits);
        } else {
            non_thru.push((span, hits));
        }
    }
    let has_non_thru = !non_thru.is_empty();
    let mut files = Vec::with_capacity(non_thru.len() + 1);
    if let Some(hits) = thru {
        files.push((format!("{}-PTH.drl", base_name), export_drl(hits, true, 1, lc, lc)));
    } else if !has_non_thru {
        files.push((
            format!("{}-PTH.drl", base_name),
            export_drl(Vec::new(), true, 1, lc, lc),
        ));
    }
    for ((lo, hi), hits) in non_thru {
        files.push((
            format!("{}-L{}_L{}.drl", base_name, lo, hi),
            export_drl(hits, true, lo, hi, lc),
        ));
    }
    Ok(files)
}

pub fn has_npth_drills(state: &BoardState) -> Result<bool, CoreError> {
    let expanded = maybe_expand_panel(state)?;
    let st = expanded.as_ref().unwrap_or(state);
    for comp in st.components.values() {
        for pad in &comp.pads {
            if pad.hole_type == HoleType::Npth && comp.pad_slot_capsule(pad).is_some() {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

pub fn export_excellon_npth(state: &BoardState) -> Result<String, CoreError> {
    let expanded = maybe_expand_panel(state)?;
    let st = expanded.as_ref().unwrap_or(state);
    let mut hits_by_dia: DiaHits = Vec::new();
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
                push_dia_hit(&mut hits_by_dia, dia, hit);
            }
        }
    }
    let lc = st.layer_count();
    Ok(export_drl(hits_by_dia, false, 1, lc, lc))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sorted_vec_drill_grouping_matches_ascending_order() {
        let mut by_span: SpanHits = Vec::new();
        push_span_hit(&mut by_span, (2, 3), 500_000, DrillHit::Round(Pt::new(3_000_000, 1_000_000)));
        push_span_hit(&mut by_span, (1, 4), 800_000, DrillHit::Round(Pt::new(2_000_000, 0)));
        push_span_hit(&mut by_span, (1, 2), 300_000, DrillHit::Round(Pt::new(1_000_000, 0)));
        push_span_hit(&mut by_span, (1, 4), 300_000, DrillHit::Slot(Pt::new(0, 0), Pt::new(1_000_000, 0)));
        push_span_hit(&mut by_span, (1, 4), 300_000, DrillHit::Round(Pt::new(5_000_000, 0)));
        push_span_hit(&mut by_span, (1, 4), 300_000, DrillHit::Round(Pt::new(1_000_000, 0)));

        let spans: Vec<(u8, u8)> = by_span.iter().map(|e| e.0).collect();
        assert_eq!(spans, vec![(1, 2), (1, 4), (2, 3)]);

        let thru = &by_span[1].1;
        let dias: Vec<i64> = thru.iter().map(|e| e.0).collect();
        assert_eq!(dias, vec![300_000, 800_000]);
        assert_eq!(
            thru[0].1,
            vec![
                DrillHit::Round(Pt::new(1_000_000, 0)),
                DrillHit::Round(Pt::new(5_000_000, 0)),
                DrillHit::Slot(Pt::new(0, 0), Pt::new(1_000_000, 0)),
            ]
        );
    }
}
