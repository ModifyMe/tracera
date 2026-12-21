//! JLCPCB-compatible grouped BOM CSV & populated SMD CPL CSV (§6).

use std::fmt::Write;

use tracera_core::{
    expand_panel, fmt_nm_mm, local_to_board, norm_mdeg, BoardState, CoreError, Layer, MountType,
};

fn needs_csv_formula_prefix(s: &str) -> bool {
    let mut chars = s.chars();
    match chars.next() {
        Some('=' | '+' | '@' | '\t' | '\r') => true,
        Some('-') => !matches!(chars.next(), Some(c) if c.is_ascii_digit()),
        _ => false,
    }
}

fn csv_escape(s: &str) -> String {
    let prefixed;
    let val = if needs_csv_formula_prefix(s) {
        prefixed = format!("'{}", s);
        prefixed.as_str()
    } else {
        s
    };
    let needs_quote =
        val.contains(',') || val.contains('"') || val.contains('\n') || val.contains('\r');
    if !needs_quote {
        return val.to_string();
    }
    let mut out = String::with_capacity(val.len() + 2);
    out.push('"');
    for c in val.chars() {
        if c == '"' {
            out.push('"');
        }
        if c != '\r' && c != '\n' {
            out.push(c);
        }
    }
    out.push('"');
    out
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
enum NatChunk {
    Text(String),
    Num(u128),
}

/// Natural refdes sort key (R1 < R2 < R10, P1x1_R2 < P1x1_R10).
fn natural_ref_key(s: &str) -> (Vec<NatChunk>, String) {
    let mut chunks = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        let start = i;
        if bytes[i].is_ascii_digit() {
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                i += 1;
            }
            let n = s[start..i].parse::<u128>().unwrap_or(u128::MAX);
            chunks.push(NatChunk::Num(n));
        } else {
            while i < bytes.len() && !bytes[i].is_ascii_digit() {
                i += 1;
            }
            chunks.push(NatChunk::Text(s[start..i].to_string()));
        }
    }
    (chunks, s.to_string())
}

/// Export JLCPCB-compatible grouped BOM CSV (excludes Mech & DNP parts).
pub fn export_bom_csv(state: &BoardState) -> Result<String, CoreError> {
    let expanded;
    let st = if state.panel.is_some() {
        expanded = expand_panel(state)?;
        &expanded
    } else {
        state
    };
    // Group by (Comment, Footprint, LCSC Part #)
    let mut rows: Vec<(&str, &str, &str, String)> = Vec::new();
    for comp in st.components.values() {
        if comp.dnp || comp.mount_type == MountType::Mech {
            continue;
        }
        let comment = if comp.value.is_empty() {
            comp.footprint_name.as_str()
        } else {
            comp.value.as_str()
        };
        let lcsc = comp.lcsc.as_deref().unwrap_or("");
        rows.push((comment, comp.footprint_name.as_str(), lcsc, comp.refdes.clone()));
    }
    tracera_core::compact_sort_by(&mut rows, |a, b| {
        a.0.cmp(b.0).then(a.1.cmp(b.1)).then(a.2.cmp(b.2))
    });

    let mut out = String::from("Comment,Designator,Footprint,LCSC Part #,Quantity\n");
    let mut i = 0;
    while i < rows.len() {
        let (comment, fp, lcsc) = (rows[i].0, rows[i].1, rows[i].2);
        let mut refs: Vec<String> = Vec::new();
        while i < rows.len() && rows[i].0 == comment && rows[i].1 == fp && rows[i].2 == lcsc {
            refs.push(std::mem::take(&mut rows[i].3));
            i += 1;
        }
        tracera_core::compact_sort_by_key(&mut refs, |r| natural_ref_key(r));
        let qty = refs.len();
        let des = refs.join(",");
        let _ = writeln!(
            out,
            "{},{},{},{},{}",
            csv_escape(comment),
            csv_escape(&des),
            csv_escape(fp),
            csv_escape(lcsc),
            qty
        );
    }
    Ok(out)
}

/// Export JLCPCB-compatible Pick-and-Place CPL CSV (populated SMD parts only, Edge.Cuts (0,0) origin).
pub fn export_cpl_csv(state: &BoardState) -> Result<String, CoreError> {
    if state.outline.is_none() {
        return Err(CoreError::from_str("board(...) required for CPL export"));
    }
    let expanded;
    let st = if state.panel.is_some() {
        expanded = expand_panel(state)?;
        &expanded
    } else {
        state
    };
    let mut rows: Vec<&tracera_core::Component> = st
        .components
        .values()
        .filter(|c| !c.dnp && c.mount_type == MountType::Smd)
        .collect();
    tracera_core::compact_sort_by_key(&mut rows, |c| natural_ref_key(&c.refdes));

    let mut out = String::from("Designator,Mid X,Mid Y,Layer,Rotation\n");
    for comp in rows {
        let centroid = local_to_board(
            comp.cpl_xy_offset_nm,
            comp.pos,
            comp.rot_mdeg,
            comp.is_bottom(),
        );
        let layer_str = match comp.side {
            Layer::Bottom => "Bottom",
            _ => "Top",
        };
        // Bottom-side JLCPCB rotation mirroring convention:
        // local_to_board applies X-mirror M_x then R(theta); flipping the PCB L/R (M_x)
        // for bottom PnP camera yields M_x R(theta) M_x = R(-theta).
        let raw_rot = if comp.is_bottom() {
            norm_mdeg(-comp.rot_mdeg + comp.cpl_rot_offset_mdeg)
        } else {
            norm_mdeg(comp.rot_mdeg + comp.cpl_rot_offset_mdeg)
        };
        let tenths = ((raw_rot + 50) / 100).rem_euclid(3600);
        let rot_str = if tenths % 10 == 0 {
            format!("{}", tenths / 10)
        } else {
            format!("{}.{}", tenths / 10, tenths % 10)
        };
        let _ = writeln!(
            out,
            "{},{}mm,{}mm,{},{}",
            csv_escape(&comp.refdes),
            fmt_nm_mm(centroid.x, 3),
            fmt_nm_mm(centroid.y, 3),
            layer_str,
            rot_str
        );
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_r5_csv_escape_neutralizes_formula_injection() {
        assert_eq!(csv_escape("=CMD|'/C calc'!A0"), "'=CMD|'/C calc'!A0");
        assert_eq!(csv_escape("+1+1"), "'+1+1");
        assert_eq!(csv_escape("@SUM(A1)"), "'@SUM(A1)");
        assert_eq!(csv_escape("\t=1"), "'\t=1");
        assert_eq!(csv_escape("\r=1"), "\"'=1\"");
        assert_eq!(csv_escape("-foo"), "'-foo");
        assert_eq!(csv_escape("-=1"), "'-=1");
        assert_eq!(csv_escape("-"), "'-");
        // Negative numbers and normal BOM text stay untouched.
        assert_eq!(csv_escape("-5V"), "-5V");
        assert_eq!(csv_escape("-3.3"), "-3.3");
        assert_eq!(csv_escape("10k"), "10k");
        assert_eq!(csv_escape("R1,R2"), "\"R1,R2\"");
    }
}
