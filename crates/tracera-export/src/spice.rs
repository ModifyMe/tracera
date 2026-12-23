//! Hardened SPICE3 / ngspice (`.cir`) netlist exporter.
//!
//! Works in both Phase-1 circuit-only mode (`outline: None`) and Phase-2 PCB mode.
//! Guarantees valid SPICE3f5 / ngspice syntax with:
//! - Exact value normalization (rating suffix stripping, RKM notation, uppercase `M` -> `MEG`,
//!   bare `1F` -> `1` before case-folding, `0 ohm` jumper -> `1m`, safe fallbacks).
//! - Strict device prefixes (`R`/`C`/`L`/`D` with case-insensitive dedup; `X_` for all ICs,
//!   connectors, crystals, switches, testpoints).
//! - Deduplicated `.model` cards (`D_LED`, `D_DIODE`) and runnable uncommented `.subckt` stubs
//!   with synthetic `p1..pN` ports and `1G` convergence resistors.
//! - Single primary ground net mapped to `0` with both `"0"` and `"gnd"` reserved in the
//!   injective node sanitizer, and unique `NC_<ref>_<pad>` nodes for every unconnected pin.

use std::collections::{BTreeMap, BTreeSet};

use tracera_core::{BoardState, Component, CoreError, MountType, Pad, PinType};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PassiveKind {
    Resistor,
    Capacitor,
    Inductor,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SpiceKind {
    Resistor,
    Capacitor,
    Inductor,
    Diode,
    Led,
    Subckt,
}

// ---------------------------------------------------------------------------
// Compact #[inline(never)] push helpers
// ---------------------------------------------------------------------------

#[inline(never)]
fn push_usize(out: &mut String, mut v: usize) {
    if v == 0 {
        out.push('0');
        return;
    }
    let mut buf = [0u8; 24];
    let mut i = 0usize;
    while v > 0 {
        buf[i] = b'0' + (v % 10) as u8;
        v /= 10;
        i += 1;
    }
    while i > 0 {
        i -= 1;
        out.push(buf[i] as char);
    }
}

#[inline(never)]
fn push_two_pin_card(
    out: &mut String,
    inst: &str,
    n1: &str,
    n2: &str,
    val_or_model: &str,
    comment: Option<&str>,
) {
    out.push_str(inst);
    out.push(' ');
    out.push_str(n1);
    out.push(' ');
    out.push_str(n2);
    out.push(' ');
    out.push_str(val_or_model);
    if let Some(c) = comment {
        out.push_str(" $ ");
        out.push_str(c);
    }
    out.push('\n');
}

#[inline(never)]
fn push_subckt_stub(out: &mut String, name: &str, port_count: usize) {
    out.push_str(".subckt ");
    out.push_str(name);
    for i in 1..=port_count {
        out.push_str(" p");
        push_usize(out, i);
    }
    out.push('\n');
    if port_count <= 1 {
        out.push_str("R_z1 p1 0 1G\n");
    } else {
        for i in 1..port_count {
            out.push_str("R_z");
            push_usize(out, i);
            out.push_str(" p");
            push_usize(out, i);
            out.push_str(" p");
            push_usize(out, i + 1);
            out.push_str(" 1G\n");
        }
        out.push_str("R_gnd p1 0 10G\n");
    }
    out.push_str(".ends ");
    out.push_str(name);
    out.push('\n');
}

// ---------------------------------------------------------------------------
// Sanitization & Deduplication Helpers
// ---------------------------------------------------------------------------

fn sanitize_ident(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for c in raw.chars() {
        if c.is_ascii_alphanumeric() || c == '_' {
            out.push(c);
        } else {
            out.push('_');
        }
    }
    if out.is_empty() {
        out.push('X');
    }
    out
}

fn sanitize_subckt_stem(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    let mut prev_us = false;
    for c in raw.chars() {
        if c.is_ascii_alphanumeric() {
            out.push(c.to_ascii_uppercase());
            prev_us = false;
        } else if !prev_us && !out.is_empty() {
            out.push('_');
            prev_us = true;
        }
    }
    while out.ends_with('_') {
        out.pop();
    }
    if out.is_empty() {
        out.push_str("PART");
    }
    out
}

fn sanitize_node_raw(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len() + 2);
    for c in raw.chars() {
        match c {
            '+' => out.push_str("_P"),
            '-' => out.push_str("_N"),
            '#' => out.push_str("_B"),
            c if c.is_ascii_alphanumeric() || c == '_' => out.push(c),
            _ => out.push('_'),
        }
    }
    if out.is_empty() {
        out.push_str("NET");
    }
    out
}

fn alloc_unique_ci(base: &str, used_lower: &mut BTreeSet<String>) -> String {
    let low = base.to_ascii_lowercase();
    if used_lower.insert(low) {
        return base.to_string();
    }
    let mut n = 2usize;
    loop {
        let cand = format!("{}_{}", base, n);
        if used_lower.insert(cand.to_ascii_lowercase()) {
            return cand;
        }
        n += 1;
    }
}

fn alloc_node_name(raw_net: &str, used_nodes_lower: &mut BTreeSet<String>) -> String {
    let mut base = sanitize_node_raw(raw_net);
    let low = base.to_ascii_lowercase();
    if low == "0" || low == "gnd" {
        base = format!("N_{}", base);
    }
    alloc_unique_ci(&base, used_nodes_lower)
}

fn alloc_nc_node(refdes: &str, pad_id: &str, used_nodes_lower: &mut BTreeSet<String>) -> String {
    let base = format!("NC_{}_{}", sanitize_ident(refdes), sanitize_ident(pad_id));
    alloc_unique_ci(&base, used_nodes_lower)
}

fn alloc_inst_name(prefix: char, force_underscore: bool, refdes: &str, used_lower: &mut BTreeSet<String>) -> String {
    let clean = sanitize_ident(refdes);
    let base = if force_underscore {
        format!("{}_{}", prefix, clean)
    } else if clean
        .chars()
        .next()
        .is_some_and(|c| c.eq_ignore_ascii_case(&prefix))
    {
        clean
    } else {
        format!("{}_{}", prefix, clean)
    };
    alloc_unique_ci(&base, used_lower)
}

// ---------------------------------------------------------------------------
// Component Classification & Diode Orientation
// ---------------------------------------------------------------------------

fn classify_spice_kind(comp: &Component, cu_pad_count: usize) -> SpiceKind {
    if cu_pad_count != 2 {
        return SpiceKind::Subckt;
    }
    let fp = comp.footprint_name.to_ascii_uppercase();
    let rf = comp.refdes.to_ascii_uppercase();

    // Always force X_ on switches, crystals, connectors, testpoints, ICs even if 2-pin!
    if fp.contains("SWITCH")
        || fp.contains("TACT")
        || fp.starts_with("SW_")
        || fp.contains("XTAL")
        || fp.contains("CRYSTAL")
        || fp.contains("USB")
        || fp.contains("JST")
        || fp.contains("HEADER")
        || fp.contains("PINHEADER")
        || fp.contains("SCREW")
        || fp.contains("TERMINAL")
        || fp.contains("CONN")
        || fp.contains("BARREL")
        || fp.contains("TESTPOINT")
        || fp.starts_with("TP_")
        || fp.contains("QFN")
        || fp.contains("DFN")
        || fp.contains("LQFP")
        || fp.contains("SOIC")
        || fp.contains("SSOP")
        || fp.contains("TSSOP")
        || fp.contains("SOT")
        || fp.contains("DPAK")
    {
        return SpiceKind::Subckt;
    }

    if fp.starts_with("LED_") {
        return SpiceKind::Led;
    }
    if fp.starts_with("DIODE_") || fp.starts_with("D_") {
        return SpiceKind::Diode;
    }
    if fp.starts_with("RES_") || fp.starts_with("R_") {
        return SpiceKind::Resistor;
    }
    if fp.starts_with("CAP_") || fp.starts_with("C_") {
        return SpiceKind::Capacitor;
    }
    if fp.starts_with("IND_") || fp.starts_with("L_") {
        return SpiceKind::Inductor;
    }

    if rf.starts_with("SW") || rf.starts_with('Y') || rf.starts_with('J') || rf.starts_with('U') || rf.starts_with("TP") {
        return SpiceKind::Subckt;
    }
    if rf.starts_with('R') {
        SpiceKind::Resistor
    } else if rf.starts_with('C') {
        SpiceKind::Capacitor
    } else if rf.starts_with('L') {
        SpiceKind::Inductor
    } else if rf.starts_with('D') {
        SpiceKind::Diode
    } else {
        SpiceKind::Subckt
    }
}

fn find_alias_pad<'a>(comp: &'a Component, cu_pads: &[&'a Pad], names: &[&str]) -> Option<&'a str> {
    for (alias, pad_ids) in &comp.pin_aliases {
        if names.iter().any(|n| alias.eq_ignore_ascii_case(n)) {
            for pid in pad_ids {
                if cu_pads.iter().any(|p| p.id == *pid) {
                    return Some(pid.as_str());
                }
            }
        }
    }
    None
}

fn resolve_diode_ak<'a>(comp: &'a Component, cu_pads: &[&'a Pad]) -> (&'a str, &'a str) {
    let a = find_alias_pad(comp, cu_pads, &["A", "ANODE"]);
    let k = find_alias_pad(comp, cu_pads, &["K", "CATHODE"]);
    let p0 = cu_pads[0].id.as_str();
    let p1 = cu_pads[1].id.as_str();
    match (a, k) {
        (Some(ap), Some(kp)) if ap != kp => (ap, kp),
        (Some(ap), _) => (ap, if ap == p0 { p1 } else { p0 }),
        (_, Some(kp)) => (if kp == p0 { p1 } else { p0 }, kp),
        _ => {
            let fp = comp
                .footprint_name
                .rsplit_once(':')
                .map_or(comp.footprint_name.as_str(), |(_, n)| n);
            let is_kicad_diode = fp.get(..2).is_some_and(|s| s.eq_ignore_ascii_case("D_"))
                || fp.get(..4).is_some_and(|s| s.eq_ignore_ascii_case("LED_"));
            if is_kicad_diode && ((p0 == "1" && p1 == "2") || (p0 == "2" && p1 == "1")) {
                if p0 == "2" { (p0, p1) } else { (p1, p0) }
            } else {
                (p0, p1)
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Primary Ground Net Selection
// ---------------------------------------------------------------------------

fn select_primary_ground(
    state: &BoardState,
    copper_nets: &BTreeSet<String>,
) -> Option<String> {
    const PRIORITY: [&str; 6] = ["GND", "VSS", "DGND", "AGND", "PGND", "0"];
    for target in PRIORITY {
        for net_name in state.nets.keys() {
            if copper_nets.contains(net_name) && net_name.eq_ignore_ascii_case(target) {
                return Some(net_name.clone());
            }
        }
    }
    None
}

// ---------------------------------------------------------------------------
// Exact SPICE3 Value Normalization
// ---------------------------------------------------------------------------

fn is_pure_unit_token(tok: &str) -> bool {
    let low = tok.to_ascii_lowercase();
    matches!(
        low.as_str(),
        "ohm"
            | "ohms"
            | "kohm"
            | "kohms"
            | "mohm"
            | "mohms"
            | "gohm"
            | "gohms"
            | "ω"
            | "Ω"
            | "kω"
            | "mω"
            | "f"
            | "pf"
            | "nf"
            | "uf"
            | "mf"
            | "ff"
            | "h"
            | "nh"
            | "uh"
            | "mh"
    )
}

fn fallback_for_kind(kind: PassiveKind, raw: &str) -> (String, Option<String>) {
    let def = match kind {
        PassiveKind::Resistor => "1k",
        PassiveKind::Capacitor => "100n",
        PassiveKind::Inductor => "1u",
    };
    let clean_raw: String = raw
        .chars()
        .map(|c| if c == '\n' || c == '\r' { ' ' } else { c })
        .collect();
    let msg = if clean_raw.trim().is_empty() {
        format!("fallback {} (empty value)", def)
    } else {
        format!("fallback {} from '{}'", def, clean_raw.trim())
    };
    (def.to_string(), Some(msg))
}

fn map_si_letter(ch: char) -> Option<&'static str> {
    match ch {
        'f' => Some("f"),
        'p' | 'P' => Some("p"),
        'n' | 'N' => Some("n"),
        'u' | 'U' => Some("u"),
        'm' => Some("m"),
        'k' | 'K' => Some("k"),
        'M' => Some("MEG"),
        'g' | 'G' => Some("G"),
        't' | 'T' => Some("T"),
        _ => None,
    }
}

fn strip_ci_suffix<'a>(s: &'a str, suffix: &str) -> Option<&'a str> {
    if s.len() >= suffix.len() {
        let split = s.len() - suffix.len();
        if s.is_char_boundary(split) && s[split..].eq_ignore_ascii_case(suffix) {
            return Some(&s[..split]);
        }
    }
    None
}

/// Normalize a passive component value string into legal SPICE3f5 / ngspice syntax.
fn normalize_spice_value(raw: &str, kind: PassiveKind) -> (String, Option<String>) {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return fallback_for_kind(kind, raw);
    }

    // 1. Strip rating/tolerance suffixes (`_50V`, `/16V`, ` 50V`, ` 1%`, `, 1%`, `; 25V`, `_X7R`) first.
    let before_slash = trimmed.split('/').next().unwrap_or("").trim();
    let mut parts = before_slash
        .split(|c: char| c.is_ascii_whitespace() || matches!(c, '_' | ',' | ';'))
        .filter(|s| !s.is_empty());
    let first = parts.next().unwrap_or("").trim_end_matches([',', ';']);
    if first.is_empty() {
        return fallback_for_kind(kind, raw);
    }
    let mut tok = first.replace(['µ', 'μ'], "u");
    if let Some(second) = parts.next() {
        let s2 = second.trim_end_matches([',', ';']).replace(['µ', 'μ'], "u");
        if is_pure_unit_token(&s2) {
            tok.push_str(&s2);
        }
    }

    // 2. Strip trailing unit words (`ohms`, `ohm`, `Ω`, `Ω`) before case-folding.
    if let Some(s) = strip_ci_suffix(&tok, "ohms") {
        tok = s.to_string();
    } else if let Some(s) = strip_ci_suffix(&tok, "ohm") {
        tok = s.to_string();
    } else if let Some(s) = tok.strip_suffix('Ω').or_else(|| tok.strip_suffix('Ω')) {
        tok = s.to_string();
    }

    // Strip trailing unit letter `F`/`f` (Capacitor) or `H`/`h` (Inductor) BEFORE case-folding,
    // preserving bare `1F` -> `1` and distinguishing lowercase `f` (femto) from `F` (Farad)!
    if kind == PassiveKind::Capacitor {
        if let Some(prefix) = tok.strip_suffix('F') {
            if !prefix.is_empty() {
                tok = prefix.to_string();
            }
        } else if let Some(prefix) = tok.strip_suffix('f') {
            // Strip lowercase `f` only when preceded by an SI prefix (e.g. `100nf`, `10uf`, `18pf`, `1ff`).
            if prefix
                .chars()
                .last()
                .is_some_and(|c| matches!(c, 'f' | 'p' | 'P' | 'n' | 'N' | 'u' | 'U' | 'm' | 'k' | 'K' | 'M'))
            {
                tok = prefix.to_string();
            }
        }
    } else if kind == PassiveKind::Inductor {
        if let Some(prefix) = tok.strip_suffix('H').or_else(|| tok.strip_suffix('h')) {
            if !prefix.is_empty() {
                tok = prefix.to_string();
            }
        }
    }

    // Strip trailing `R`/`r` when preceded by an SI prefix (e.g. `10mR` -> `10m`, `4.7kR` -> `4.7k`, `1MR` -> `1M`).
    if kind == PassiveKind::Resistor {
        if let Some(prefix) = tok.strip_suffix('R').or_else(|| tok.strip_suffix('r')) {
            if prefix
                .chars()
                .last()
                .is_some_and(|c| matches!(c, 'm' | 'k' | 'K' | 'M' | 'g' | 'G'))
            {
                tok = prefix.to_string();
            }
        }
    }

    // Handle leading `R` shorthand like `R05` -> `0.05`
    if kind == PassiveKind::Resistor && tok.len() >= 2 {
        let mut chs = tok.chars();
        if matches!(chs.next(), Some('R' | 'r')) && chs.all(|c| c.is_ascii_digit()) {
            tok = format!("0.{}", &tok[1..]);
        }
    }

    // 3. Parse either RKM notation (`100R`, `4k7`, `4R7`, `2M2`, `0R05`) or decimal + SI suffix (`1M`, `4.7k`, `100n`, `1e-6`).
    let bytes = tok.as_bytes();
    let mut num_str = String::new();
    let mut si_suffix: &'static str = "";
    let mut parsed_ok = false;

    // Try RKM first: <digits1><single_letter><digits2> with NO '.' in tok
    if !tok.contains('.') {
        let mut i = 0usize;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            i += 1;
        }
        if i > 0 && i < bytes.len() && bytes[i].is_ascii_alphabetic() {
            let letter = bytes[i] as char;
            let rest = &tok[i + 1..];
            if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
                // True RKM with fractional digits after letter (`4k7`, `4R7`, `2M2`, `0R05`, `4u7`, `2p2`)
                if matches!(letter, 'R' | 'r' | 'E') && kind == PassiveKind::Resistor {
                    num_str = format!("{}.{}", &tok[..i], rest);
                    si_suffix = "";
                    parsed_ok = true;
                } else if let Some(si) = map_si_letter(letter) {
                    num_str = format!("{}.{}", &tok[..i], rest);
                    si_suffix = si;
                    parsed_ok = true;
                }
            } else if rest.is_empty() && matches!(letter, 'R' | 'r') && kind == PassiveKind::Resistor
            {
                // Trailing R without fraction (`100R`, `0R`)
                num_str = tok[..i].to_string();
                si_suffix = "";
                parsed_ok = true;
            }
        }
    }

    // Otherwise parse standard number `[digits][.digits][e|E[+|-]digits]` + optional SI suffix
    if !parsed_ok {
        let mut i = 0usize;
        let mut has_digit = false;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            has_digit = true;
            i += 1;
        }
        if i < bytes.len() && bytes[i] == b'.' {
            i += 1;
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                has_digit = true;
                i += 1;
            }
        }
        if has_digit && i < bytes.len() && matches!(bytes[i], b'e' | b'E') {
            let save = i;
            i += 1;
            if i < bytes.len() && matches!(bytes[i], b'+' | b'-') {
                i += 1;
            }
            let exp_start = i;
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                i += 1;
            }
            if i == exp_start {
                i = save;
            }
        }
        if has_digit {
            let num_part = &tok[..i];
            let suf_part = &tok[i..];
            let mapped = if suf_part.is_empty() {
                Some("")
            } else if suf_part.eq_ignore_ascii_case("meg") {
                Some("MEG")
            } else if suf_part.len() == 1 {
                let c = suf_part.as_bytes()[0] as char;
                if matches!(c, 'R' | 'r') && kind == PassiveKind::Resistor {
                    Some("")
                } else {
                    map_si_letter(c)
                }
            } else {
                None
            };
            if let Some(si) = mapped {
                num_str = num_part.to_string();
                si_suffix = si;
                parsed_ok = true;
            }
        }
    }

    if !parsed_ok {
        return fallback_for_kind(kind, raw);
    }

    let Ok(val_num) = num_str.parse::<f64>() else {
        return fallback_for_kind(kind, raw);
    };
    if !val_num.is_finite() || val_num < 0.0 {
        return fallback_for_kind(kind, raw);
    }

    if val_num == 0.0 {
        return match kind {
            PassiveKind::Resistor => ("1m".to_string(), Some("0 ohm jumper".to_string())),
            PassiveKind::Capacitor | PassiveKind::Inductor => fallback_for_kind(kind, raw),
        };
    }

    let mut formatted = num_str;
    formatted.push_str(si_suffix);
    (formatted, None)
}

// ---------------------------------------------------------------------------
// Public Entry Point
// ---------------------------------------------------------------------------

/// Export a runnable SPICE3 / ngspice (`.cir`) netlist.
/// Works in both Phase-1 circuit-only mode (`outline: None`) and Phase-2 PCB mode.
pub fn export_spice(state: &BoardState) -> Result<String, CoreError> {
    // 1. Collect copper pad -> net map across all nets.
    let mut pad_to_net: Vec<((&str, &str), &str)> = Vec::new();
    let mut copper_nets: BTreeSet<String> = BTreeSet::new();
    for net in state.nets.values() {
        for pr in &net.pads {
            if let Some((comp, pad, _)) = state.resolve_pad(pr) {
                if pad.has_copper() && !comp.nc_pads.contains(&pad.id) && pad.pin_type != PinType::Nc
                {
                    pad_to_net.push(((comp.refdes.as_str(), pad.id.as_str()), net.name.as_str()));
                    copper_nets.insert(net.name.clone());
                }
            }
        }
    }
    tracera_core::compact_sort_by(&mut pad_to_net, |a, b| a.0.cmp(&b.0));
    pad_to_net.dedup_by(|a, b| a.0 == b.0);
    let lookup_pad_net = |r: &str, p: &str| -> Option<&str> {
        pad_to_net
            .binary_search_by(|(k, _)| k.cmp(&(r, p)))
            .ok()
            .map(|i| pad_to_net[i].1)
    };

    // 2. Determine single primary ground net -> `"0"`, and reserve BOTH `"0"` and `"gnd"` (CI).
    let primary_gnd = select_primary_ground(state, &copper_nets);
    let mut used_nodes_lower: BTreeSet<String> = BTreeSet::new();
    used_nodes_lower.insert("0".to_string());
    used_nodes_lower.insert("gnd".to_string());

    let mut net_to_node: BTreeMap<String, String> = BTreeMap::new();
    if let Some(ref g) = primary_gnd {
        net_to_node.insert(g.clone(), "0".to_string());
    }
    for net_name in state.nets.keys() {
        if net_to_node.contains_key(net_name) {
            continue;
        }
        let node = alloc_node_name(net_name, &mut used_nodes_lower);
        net_to_node.insert(net_name.clone(), node);
    }

    // 3. Emit title header.
    let title = state
        .labels
        .iter()
        .find(|l| l.auto_refdes.is_none() && !l.text.trim().is_empty())
        .map(|l| l.text.as_str())
        .unwrap_or("Tracera Circuit");
    let clean_title: String = title
        .chars()
        .map(|c| if c == '\n' || c == '\r' { ' ' } else { c })
        .collect();

    let mut out = String::with_capacity(8_192);
    out.push_str("* Tracera SPICE3 Netlist: ");
    out.push_str(&clean_title);
    out.push('\n');
    if let Some(ref g) = primary_gnd {
        out.push_str("* Primary reference ground (node 0): ");
        out.push_str(g);
        out.push('\n');
    }

    // 4. Emit circuit elements deterministically (BTreeMap order).
    let mut used_inst_lower: BTreeSet<String> = BTreeSet::new();
    let mut need_model_diode = false;
    let mut need_model_led = false;
    let mut subckts: Vec<(String, usize)> = Vec::new();

    for (refdes, comp) in state.components.iter() {
        let cu_pads: Vec<&Pad> = comp.pads.iter().filter(|p| p.has_copper()).collect();
        if cu_pads.is_empty() {
            // Skip pure HoleType::Npth / zero-copper components completely.
            continue;
        }
        if comp.mount_type == MountType::Mech {
            let any_wired = cu_pads
                .iter()
                .any(|p| lookup_pad_net(refdes, &p.id).is_some());
            if !any_wired {
                continue;
            }
        }
        if comp.dnp {
            out.push_str("* DNP omitted: ");
            out.push_str(refdes);
            out.push_str(" (");
            out.push_str(&comp.footprint_name);
            if !comp.value.is_empty() {
                out.push(' ');
                out.push_str(&comp.value);
            }
            out.push_str(")\n");
            continue;
        }

        let mut resolve_pad_node = |pad_id: &str| -> String {
            if let Some(net_name) = lookup_pad_net(refdes, pad_id) {
                if let Some(node) = net_to_node.get(net_name) {
                    return node.clone();
                }
            }
            alloc_nc_node(refdes, pad_id, &mut used_nodes_lower)
        };

        let kind = classify_spice_kind(comp, cu_pads.len());
        match kind {
            SpiceKind::Resistor => {
                let inst = alloc_inst_name('R', false, refdes, &mut used_inst_lower);
                let n1 = resolve_pad_node(&cu_pads[0].id);
                let n2 = resolve_pad_node(&cu_pads[1].id);
                let (val, cmt) = normalize_spice_value(&comp.value, PassiveKind::Resistor);
                push_two_pin_card(&mut out, &inst, &n1, &n2, &val, cmt.as_deref());
            }
            SpiceKind::Capacitor => {
                let inst = alloc_inst_name('C', false, refdes, &mut used_inst_lower);
                let n1 = resolve_pad_node(&cu_pads[0].id);
                let n2 = resolve_pad_node(&cu_pads[1].id);
                let (val, cmt) = normalize_spice_value(&comp.value, PassiveKind::Capacitor);
                push_two_pin_card(&mut out, &inst, &n1, &n2, &val, cmt.as_deref());
            }
            SpiceKind::Inductor => {
                let inst = alloc_inst_name('L', false, refdes, &mut used_inst_lower);
                let n1 = resolve_pad_node(&cu_pads[0].id);
                let n2 = resolve_pad_node(&cu_pads[1].id);
                let (val, cmt) = normalize_spice_value(&comp.value, PassiveKind::Inductor);
                push_two_pin_card(&mut out, &inst, &n1, &n2, &val, cmt.as_deref());
            }
            SpiceKind::Diode | SpiceKind::Led => {
                let inst = alloc_inst_name('D', false, refdes, &mut used_inst_lower);
                let (a_pad, k_pad) = resolve_diode_ak(comp, &cu_pads);
                let na = resolve_pad_node(a_pad);
                let nk = resolve_pad_node(k_pad);
                let model = if kind == SpiceKind::Led {
                    need_model_led = true;
                    "D_LED"
                } else {
                    need_model_diode = true;
                    "D_DIODE"
                };
                push_two_pin_card(&mut out, &inst, &na, &nk, model, None);
            }
            SpiceKind::Subckt => {
                let inst = alloc_inst_name('X', true, refdes, &mut used_inst_lower);
                let stem_src = if comp.value.trim().is_empty() {
                    comp.footprint_name.as_str()
                } else {
                    comp.value.as_str()
                };
                let stem = sanitize_subckt_stem(stem_src);
                let port_count = cu_pads.len();
                let mut sub_name = String::with_capacity(stem.len() + 12);
                sub_name.push_str("SUB_");
                sub_name.push_str(&stem);
                sub_name.push('_');
                push_usize(&mut sub_name, port_count);
                sub_name.push('P');

                if !subckts.iter().any(|(n, _)| n == &sub_name) {
                    subckts.push((sub_name.clone(), port_count));
                }

                // Emit readable pin-order comment followed by runnable X_ card.
                out.push_str("* ");
                out.push_str(&inst);
                out.push_str(" pins:");
                for (pi, pad) in cu_pads.iter().enumerate() {
                    out.push_str(" p");
                    push_usize(&mut out, pi + 1);
                    out.push('=');
                    out.push_str(&pad.id);
                }
                out.push('\n');

                out.push_str(&inst);
                for pad in &cu_pads {
                    let node = resolve_pad_node(&pad.id);
                    out.push(' ');
                    out.push_str(&node);
                }
                out.push(' ');
                out.push_str(&sub_name);
                out.push('\n');
            }
        }
    }

    // 5. Deduplicated .model cards
    if need_model_diode || need_model_led {
        out.push('\n');
        if need_model_diode {
            out.push_str(".model D_DIODE D(IS=1e-14 N=1.0)\n");
        }
        if need_model_led {
            out.push_str(".model D_LED D(IS=1e-18 N=2.0)\n");
        }
    }

    // 6. Deduplicated runnable .subckt stubs
    if !subckts.is_empty() {
        tracera_core::compact_sort_by(&mut subckts, |a, b| a.0.cmp(&b.0));
        out.push('\n');
        for (sub_name, port_count) in subckts {
            push_subckt_stub(&mut out, &sub_name, port_count);
        }
    }

    out.push_str("\n.end\n");
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use tracera_core::{HoleType, Layer, Net, NetClass, PadRef, PadShape, Pt, RectNm, SilkLabel};

    fn mk_pad(id: &str, pin_type: PinType, hole_type: HoleType) -> Pad {
        Pad {
            id: id.to_string(),
            pos: Pt::new(0, 0),
            size: (600_000, 600_000),
            rot_mdeg: 0,
            shape: PadShape::Rect,
            hole_type,
            drill_nm: if hole_type == HoleType::None { 0 } else { 800_000 },
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![],
            pin_type,
            thermal_relief: true,
            fine_pitch: false,
        }
    }

    fn mk_comp(
        refdes: &str,
        fp: &str,
        val: &str,
        mount: MountType,
        pads: Vec<Pad>,
        aliases: &[(&str, &[&str])],
    ) -> Component {
        let mut pin_aliases = BTreeMap::new();
        for &(k, v) in aliases {
            pin_aliases.insert(k.to_string(), v.iter().map(|s| s.to_string()).collect());
        }
        Component {
            refdes: refdes.to_string(),
            footprint_name: fp.to_string(),
            value: val.to_string(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: mount,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(0, 0),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::new(0, 0, 0, 0),
            body: RectNm::new(0, 0, 0, 0),
            pads,
            pin_aliases,
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        }
    }

    #[test]
    fn test_spice_value_normalization_all_rules() {
        // Rating suffix stripping
        assert_eq!(normalize_spice_value("100nF_50V", PassiveKind::Capacitor), ("100n".into(), None));
        assert_eq!(normalize_spice_value("10uF/16V", PassiveKind::Capacitor), ("10u".into(), None));
        assert_eq!(normalize_spice_value("10uF 50V", PassiveKind::Capacitor), ("10u".into(), None));
        assert_eq!(normalize_spice_value("100nF_X7R_50V", PassiveKind::Capacitor), ("100n".into(), None));
        assert_eq!(normalize_spice_value("4.7uH 2A", PassiveKind::Inductor), ("4.7u".into(), None));
        assert_eq!(normalize_spice_value("10k 1%", PassiveKind::Resistor), ("10k".into(), None));

        // RKM notation
        assert_eq!(normalize_spice_value("100R", PassiveKind::Resistor), ("100".into(), None));
        assert_eq!(normalize_spice_value("4k7", PassiveKind::Resistor), ("4.7k".into(), None));
        assert_eq!(normalize_spice_value("4R7", PassiveKind::Resistor), ("4.7".into(), None));
        assert_eq!(normalize_spice_value("2M2", PassiveKind::Resistor), ("2.2MEG".into(), None));
        assert_eq!(normalize_spice_value("0R05", PassiveKind::Resistor), ("0.05".into(), None));
        assert_eq!(normalize_spice_value("R05", PassiveKind::Resistor), ("0.05".into(), None));

        // Uppercase M vs lowercase m, bare 1F vs 1f vs 100fF, Greek micro
        assert_eq!(normalize_spice_value("1M", PassiveKind::Resistor), ("1MEG".into(), None));
        assert_eq!(normalize_spice_value("1MOhm", PassiveKind::Resistor), ("1MEG".into(), None));
        assert_eq!(normalize_spice_value("1m", PassiveKind::Resistor), ("1m".into(), None));
        assert_eq!(normalize_spice_value("10mR", PassiveKind::Resistor), ("10m".into(), None));
        assert_eq!(normalize_spice_value("10mOhm", PassiveKind::Resistor), ("10m".into(), None));
        assert_eq!(normalize_spice_value("1F", PassiveKind::Capacitor), ("1".into(), None));
        assert_eq!(normalize_spice_value("1f", PassiveKind::Capacitor), ("1f".into(), None));
        assert_eq!(normalize_spice_value("100fF", PassiveKind::Capacitor), ("100f".into(), None));
        assert_eq!(normalize_spice_value("18pF", PassiveKind::Capacitor), ("18p".into(), None));
        assert_eq!(normalize_spice_value("10µF", PassiveKind::Capacitor), ("10u".into(), None));
        assert_eq!(normalize_spice_value("10μF", PassiveKind::Capacitor), ("10u".into(), None));

        // Zero-ohm jumper -> 1m ; 0 ohm jumper
        for z in ["0", "0R", "0Ω", "0 ohm", "0.0"] {
            let (v, c) = normalize_spice_value(z, PassiveKind::Resistor);
            assert_eq!(v, "1m", "zero-ohm input: {}", z);
            assert_eq!(c.as_deref(), Some("0 ohm jumper"));
        }

        // Empty / unparseable fallbacks
        let (vr, cr) = normalize_spice_value("", PassiveKind::Resistor);
        assert_eq!(vr, "1k");
        assert!(cr.is_some());
        let (vc, cc) = normalize_spice_value("TBD", PassiveKind::Capacitor);
        assert_eq!(vc, "100n");
        assert!(cc.is_some());
        let (vl, cl) = normalize_spice_value("???", PassiveKind::Inductor);
        assert_eq!(vl, "1u");
        assert!(cl.is_some());
    }

    #[test]
    fn test_spice_full_netlist_prefixes_subckts_models_ground_and_nc() {
        let mut st = BoardState::new(); // Phase-1: outline is None!
        st.labels = Arc::new(vec![SilkLabel {
            text: "Sensor Board Rev1".into(),
            pos: Pt::new(0, 0),
            layer: Layer::Top,
            size_nm: 1_000_000,
            stroke_nm: 150_000,
            rot_mdeg: 0,
            auto_refdes: None,
        }]);

        let mut comps = BTreeMap::new();
        // Resistor with 0 ohm jumper
        comps.insert(
            "R_JMP".into(),
            mk_comp(
                "R_JMP",
                "RES_0603",
                "0Ω",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        // Case-insensitive duplicate refdes collision test
        comps.insert(
            "r1".into(),
            mk_comp(
                "r1",
                "RES_0603",
                "4k7",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        comps.insert(
            "R1".into(),
            mk_comp(
                "R1",
                "RES_0603",
                "2M2",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        // Capacitor with rating suffix
        comps.insert(
            "C1".into(),
            mk_comp(
                "C1",
                "CAP_0603",
                "100nF_50V",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        // LED with reversed physical pads (pad 1 = K, pad 2 = A) AND non-D refdes prefix
        comps.insert(
            "LED1".into(),
            mk_comp(
                "LED1",
                "LED_0603",
                "Green",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[("A", &["2"]), ("K", &["1"])],
            ),
        );
        // Diode
        comps.insert(
            "D_TVS".into(),
            mk_comp(
                "D_TVS",
                "DIODE_SOD323",
                "SMBJ5.0A",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[("A", &["1"]), ("K", &["2"])],
            ),
        );
        // 4-pin crystal
        comps.insert(
            "Y1".into(),
            mk_comp(
                "Y1",
                "Crystal_SMD_3225",
                "16MHz",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                    mk_pad("3", PinType::Passive, HoleType::None),
                    mk_pad("4", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        // 4-pin regulator
        comps.insert(
            "U_5V".into(),
            mk_comp(
                "U_5V",
                "SOT-223",
                "AMS1117-3.3",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrOut, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                    mk_pad("4", PinType::PwrOut, HoleType::None),
                ],
                &[],
            ),
        );
        // 2-pin switch (must be X_SW_RST!)
        comps.insert(
            "SW_RST".into(),
            mk_comp(
                "SW_RST",
                "TactSwitch_2P",
                "RESET",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        // Connector with 2 copper pads + 2 NPTH pegs (NPTH must be skipped!)
        comps.insert(
            "J_USB".into(),
            mk_comp(
                "J_USB",
                "USB_C_Receptacle",
                "USB-C",
                MountType::Smd,
                vec![
                    mk_pad("A4", PinType::PwrOut, HoleType::None),
                    mk_pad("A1", PinType::PwrIn, HoleType::None),
                    mk_pad("PEG1", PinType::Nc, HoleType::Npth),
                    mk_pad("PEG2", PinType::Nc, HoleType::Npth),
                ],
                &[],
            ),
        );
        // 1-pin wired testpoint -> 1P subckt with R_z1 p1 0 1G
        comps.insert(
            "TP1".into(),
            mk_comp(
                "TP1",
                "TestPoint_1mm",
                "TP",
                MountType::Mech,
                vec![mk_pad("1", PinType::Passive, HoleType::None)],
                &[],
            ),
        );
        // Pure NPTH mounting hole + unwired fiducial -> both must be skipped!
        comps.insert(
            "H1".into(),
            mk_comp(
                "H1",
                "MountingHole_M3",
                "",
                MountType::Mech,
                vec![mk_pad("1", PinType::Nc, HoleType::Npth)],
                &[],
            ),
        );
        comps.insert(
            "FID1".into(),
            mk_comp(
                "FID1",
                "Fiducial_1mm",
                "",
                MountType::Mech,
                vec![mk_pad("1", PinType::Nc, HoleType::None)],
                &[],
            ),
        );
        st.components = Arc::new(comps);

        let mut nets = BTreeMap::new();
        let add_net = |nets: &mut BTreeMap<String, Net>, name: &str, pads: &[(&str, &str)]| {
            nets.insert(
                name.to_string(),
                Net {
                    name: name.to_string(),
                    pads: pads.iter().map(|&(r, p)| PadRef::new(r, p)).collect(),
                    class: NetClass::default(),
                    power_source: false,
                },
            );
        };
        add_net(
            &mut nets,
            "GND",
            &[
                ("C1", "2"),
                ("LED1", "1"),
                ("D_TVS", "1"),
                ("Y1", "2"),
                ("Y1", "4"),
                ("U_5V", "1"),
                ("SW_RST", "2"),
                ("J_USB", "A1"),
            ],
        );
        add_net(&mut nets, "AGND", &[("R_JMP", "2")]);
        add_net(&mut nets, "+3V3", &[("U_5V", "2"), ("U_5V", "4"), ("C1", "1"), ("R1", "1")]);
        add_net(&mut nets, "VBUS", &[("J_USB", "A4"), ("U_5V", "3"), ("D_TVS", "2")]);
        add_net(&mut nets, "CS#", &[("r1", "1"), ("SW_RST", "1"), ("TP1", "1")]);
        add_net(&mut nets, "SPI+1", &[("R1", "2"), ("LED1", "2")]);
        add_net(&mut nets, "SPI_P1", &[("r1", "2")]);
        // Adversarial net named "0" alongside primary "GND" must NOT alias to ground node 0!
        add_net(&mut nets, "0", &[("R_JMP", "1")]);
        st.nets = Arc::new(nets);

        let cir1 = export_spice(&st).unwrap();
        let cir2 = export_spice(&st).unwrap();
        assert_eq!(cir1, cir2, "SPICE export must be deterministic");

        // Header & footer
        assert!(cir1.starts_with("* Tracera SPICE3 Netlist: Sensor Board Rev1\n"));
        assert!(cir1.ends_with("\n.end\n"));

        // Primary GND -> 0; AGND stays AGND; net "0" becomes N_0 (never aliased to 0!)
        assert!(cir1.contains("R_JMP N_0 AGND 1m $ 0 ohm jumper\n"), "cir:\n{}", cir1);
        assert!(!cir1.contains(" ; "), "ngspice forbids ';' inline comments:\n{}", cir1);
        assert!(cir1.contains("C1 _P3V3 0 100n\n"), "cir:\n{}", cir1);

        // Collision-safe injective node sanitization (+ -> _P, # -> _B, SPI+1 vs SPI_P1)
        assert!(cir1.contains("CS_B"), "cir:\n{}", cir1);
        assert!(cir1.contains("SPI_P1 "), "cir:\n{}", cir1);
        assert!(cir1.contains("SPI_P1_2 "), "cir:\n{}", cir1);

        // Case-insensitive instance dedup (R1 and r1)
        assert!(cir1.contains("R1 _P3V3 SPI_P1 2.2MEG\n"), "cir:\n{}", cir1);
        assert!(cir1.contains("r1_2 CS_B SPI_P1_2 4.7k\n"), "cir:\n{}", cir1);

        // Diode A->K resolution: LED1 pad 2 (SPI_P1) = Anode, pad 1 (GND=0) = Cathode; forced D_ prefix!
        assert!(cir1.contains("D_LED1 SPI_P1 0 D_LED\n"), "cir:\n{}", cir1);
        assert!(cir1.contains("D_TVS 0 VBUS D_DIODE\n"), "cir:\n{}", cir1);

        // Deduplicated .model cards
        assert_eq!(cir1.matches(".model D_DIODE D(IS=1e-14 N=1.0)\n").count(), 1);
        assert_eq!(cir1.matches(".model D_LED D(IS=1e-18 N=2.0)\n").count(), 1);

        // Forced X_ prefixes on SW, Y, J, U, TP; NPTH skipped; fiducial skipped
        assert!(cir1.contains("X_SW_RST CS_B 0 SUB_RESET_2P\n"), "cir:\n{}", cir1);
        assert!(cir1.contains("X_Y1 NC_Y1_1 0 NC_Y1_3 0 SUB_16MHZ_4P\n"), "cir:\n{}", cir1);
        assert!(cir1.contains("X_U_5V 0 _P3V3 VBUS _P3V3 SUB_AMS1117_3_3_4P\n"), "cir:\n{}", cir1);
        assert!(cir1.contains("X_J_USB VBUS 0 SUB_USB_C_2P\n"), "cir:\n{}", cir1);
        assert!(cir1.contains("X_TP1 CS_B SUB_TP_1P\n"), "cir:\n{}", cir1);
        assert!(!cir1.contains("H1"), "NPTH mounting hole must be skipped");
        assert!(!cir1.contains("FID1"), "unwired fiducial must be skipped");
        assert!(!cir1.contains("PEG1"), "NPTH connector pegs must be skipped");

        // Runnable uncommented .subckt stubs with synthetic p1..pN ports + 10G ground tie
        assert!(cir1.contains(".subckt SUB_16MHZ_4P p1 p2 p3 p4\nR_z1 p1 p2 1G\nR_z2 p2 p3 1G\nR_z3 p3 p4 1G\nR_gnd p1 0 10G\n.ends SUB_16MHZ_4P\n"), "cir:\n{}", cir1);
        assert!(cir1.contains(".subckt SUB_TP_1P p1\nR_z1 p1 0 1G\n.ends SUB_TP_1P\n"), "cir:\n{}", cir1);
    }

    #[test]
    fn test_r2_b1_comma_semicolon_values_and_kicad_diode_polarity() {
        // Comma/semicolon-delimited passive values must parse cleanly without fallback
        assert_eq!(normalize_spice_value("10k, 1%", PassiveKind::Resistor), ("10k".into(), None));
        assert_eq!(normalize_spice_value("100R, 0.1%", PassiveKind::Resistor), ("100".into(), None));
        assert_eq!(normalize_spice_value("10uF, 25V", PassiveKind::Capacitor), ("10u".into(), None));
        assert_eq!(normalize_spice_value("4.7k; 0.1W", PassiveKind::Resistor), ("4.7k".into(), None));
        assert_eq!(normalize_spice_value("10 uF, 25V", PassiveKind::Capacitor), ("10u".into(), None));
        assert_eq!(normalize_spice_value("100 ohm; 1%", PassiveKind::Resistor), ("100".into(), None));

        // KiCad IPC-7351 D_* and LED_* footprints without A/K aliases: pad 1 = K, pad 2 = A!
        let mut st = BoardState::new();
        let mut comps = BTreeMap::new();
        comps.insert(
            "D1".into(),
            mk_comp(
                "D1",
                "D_SOD-123",
                "1N4148W",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        comps.insert(
            "D2".into(),
            mk_comp(
                "D2",
                "LED_0603",
                "Red",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        st.components = Arc::new(comps);

        let mut nets = BTreeMap::new();
        nets.insert(
            "VIN".into(),
            Net {
                name: "VIN".into(),
                pads: vec![PadRef::new("D1", "2"), PadRef::new("D2", "2")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        nets.insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("D1", "1"), PadRef::new("D2", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        st.nets = Arc::new(nets);

        let cir = export_spice(&st).unwrap();
        // SPICE diode syntax is `Dname <anode> <cathode> <model>` -> VIN (pad 2) then 0 (pad 1)
        assert!(cir.contains("D1 VIN 0 D_DIODE\n"), "D_SOD-123 polarity wrong:\n{}", cir);
        assert!(cir.contains("D2 VIN 0 D_LED\n"), "LED_0603 polarity wrong:\n{}", cir);
    }
}

