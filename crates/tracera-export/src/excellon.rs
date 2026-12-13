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

fn export_drl(hits_by_dia: BTreeMap<i64, Vec<DrillHit>>, plated: bool, layer_count: u8) -> String {
    let mut out = String::with_capacity(2048);
    let _ = writeln!(out, "M48");
    let (plating, kind) = if plated {
        ("Plated", "PTH")
    } else {
        ("NonPlated", "NPTH")
    };
    let _ = writeln!(out, "; DRILL file {{Tracera 0.1.0}} ({})", kind);
    let _ = writeln!(out, "; FORMAT={{-:-/ absolute / metric / decimal}}");
    let _ = writeln!(
        out,
        ";#@! TF.FileFunction,{},1,{},{}",
        plating, layer_count, kind
    );
    let _ = writeln!(out, "FMAT,2");
    let _ = writeln!(out, ";FILE_FORMAT=3:3");
    let _ = writeln!(out, "METRIC");

    let mut tool_ids: Vec<(u32, i64, Vec<DrillHit>)> = Vec::new();
    for (idx, (dia, mut hits)) in hits_by_dia.into_iter().enumerate() {
        let tid = (idx + 1) as u32;
        hits.sort();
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
    let mut map: BTreeMap<i64, Vec<DrillHit>> = BTreeMap::new();
    // Vias (including component-owned thermal vias!)
    for v in st.all_vias() {
        map.entry(v.drill_nm).or_default().push(DrillHit::Round(v.pos));
    }
    // Plated THT pads & plated slots (via canonical Component::pad_slot_capsule!)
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
                map.entry(dia).or_default().push(hit);
            }
        }
    }
    export_drl(map, true, st.layer_count())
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
    export_drl(map, false, st.layer_count())
}
