//! Pre-layout circuit lint rules (§3) — runs in both Phase-1 (circuit-only, `outline: None`)
//! and Phase-2 (full PCB, `outline: Some(...)`) with deterministic ordering and structured
//! target metadata (`refdes`, `pad_id`, `net`) for schematic callout rings.


use tracera_core::{
    BoardState, Component, DrcViolation, Layer, MountType, Net, Pt, VerifyReport, ViolationKind,
};

use crate::drc::is_power_rail_net;

type PadNetMap<'a> = [((&'a str, &'a str), &'a str)];

#[inline(never)]
fn build_pad_to_net(state: &BoardState) -> Vec<((&str, &str), &str)> {
    let mut entries: Vec<((&str, &str), &str)> = Vec::new();
    for net in state.nets.values() {
        for pr in &net.pads {
            entries.push(((pr.refdes.as_str(), pr.pad_id.as_str()), net.name.as_str()));
        }
    }
    // Deterministic Ciura shellsort (zero core::slice::sort monomorphization)
    const GAPS: &[usize] = &[701, 301, 132, 57, 23, 10, 4, 1];
    let n = entries.len();
    for &gap in GAPS {
        if gap >= n {
            continue;
        }
        for i in gap..n {
            let tmp = entries[i];
            let mut j = i;
            while j >= gap && entries[j - gap] > tmp {
                entries[j] = entries[j - gap];
                j -= gap;
            }
            entries[j] = tmp;
        }
    }
    // Deduplicate by (refdes, pad_id), keeping first (lexicographically smallest net_name)
    let mut w = 0;
    for r in 0..n {
        if w == 0 || entries[r].0 != entries[w - 1].0 {
            entries[w] = entries[r];
            w += 1;
        }
    }
    entries.truncate(w);
    entries
}

#[inline(never)]
fn pad_net<'a>(pad_to_net: &PadNetMap<'a>, refdes: &str, pad_id: &str) -> Option<&'a str> {
    let key = (refdes, pad_id);
    let mut lo = 0;
    let mut hi = pad_to_net.len();
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        match pad_to_net[mid].0.cmp(&key) {
            std::cmp::Ordering::Less => lo = mid + 1,
            std::cmp::Ordering::Greater => hi = mid,
            std::cmp::Ordering::Equal => return Some(pad_to_net[mid].1),
        }
    }
    None
}

/// Run all 10 pre-layout circuit lint rules and push Errors to `rep.erc_errors`
/// and Warnings to `rep.lint_warnings`.
#[inline(never)]
pub fn run_circuit_lint(state: &BoardState, rep: &mut VerifyReport) {
    // Build fast deterministic pad -> net lookup once (sorted Vec, zero extra BTreeMap monomorphizations).
    let pad_to_net = build_pad_to_net(state);
    let zero_ohm = ZeroOhmGroups::build(state, &pad_to_net);

    check_power_domain_shorts(state, &zero_ohm, rep);
    check_usb_c_rules(state, &pad_to_net, rep);
    check_led_rules(state, &pad_to_net, &zero_ohm, rep);
    check_i2c_pullups(state, &pad_to_net, rep);
    check_xtal_load_caps(state, &pad_to_net, rep);
    check_voltage_derating(state, &pad_to_net, rep);
    check_connector_current(state, &pad_to_net, rep);
    check_ic_decoupling_presence(state, &pad_to_net, rep);
    check_switch_rail_short(state, &pad_to_net, rep);
    check_diode_and_mosfet_rail_shorts(state, &pad_to_net, rep);
    check_regulator_bypass(state, &pad_to_net, &zero_ohm, rep);
    check_lcsc_consistency(state, &pad_to_net, rep);
}

// ---------------------------------------------------------------------------
// Shared classifiers, coordinate helpers, and engineering value parsers
// ---------------------------------------------------------------------------

#[inline(never)]
fn opt_target_pos(
    state: &BoardState,
    comp: &Component,
    pad_id: Option<&str>,
) -> (Option<Pt>, Option<Layer>) {
    if state.outline.is_none() {
        return (None, None);
    }
    let pos = pad_id
        .and_then(|pid| comp.pads.iter().find(|p| p.id == pid))
        .map(|p| comp.pad_world_pos(p))
        .unwrap_or(comp.pos);
    (Some(pos), Some(comp.side))
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn push_circuit_viol(
    state: &BoardState,
    rep: &mut VerifyReport,
    is_err: bool,
    kind: ViolationKind,
    msg: String,
    hint: &str,
    refdes: Option<&str>,
    pad_id: Option<&str>,
    net: Option<&str>,
) {
    let (pos, layer) = refdes
        .and_then(|r| state.components.get(r))
        .map(|c| opt_target_pos(state, c, pad_id))
        .unwrap_or((None, None));
    let mut v = if is_err {
        let mut e = DrcViolation::erc(kind, msg, pos);
        e.layer = layer;
        e
    } else {
        DrcViolation::lint(kind, msg, pos, layer)
    };
    v = v.with_hint(hint).with_target(
        refdes.map(str::to_string),
        pad_id.map(str::to_string),
        net.map(str::to_string),
    );
    if is_err {
        rep.erc_errors.push(v);
    } else {
        rep.lint_warnings.push(v);
    }
}

fn is_resistor(c: &Component) -> bool {
    c.footprint_name.starts_with("RES_") || c.footprint_name.starts_with("R_")
}

fn is_capacitor(c: &Component) -> bool {
    c.footprint_name.starts_with("CAP_")
        || c.footprint_name.starts_with("C_")
        || c.footprint_name.starts_with("CP_")
}

fn is_inductor(c: &Component) -> bool {
    c.footprint_name.starts_with("IND_") || c.footprint_name.starts_with("L_")
}

fn is_passive(c: &Component) -> bool {
    is_resistor(c) || is_capacitor(c) || is_inductor(c)
}

fn is_led(c: &Component) -> bool {
    c.footprint_name.starts_with("LED_")
}

fn is_diode(c: &Component) -> bool {
    let fp = c.footprint_name.as_str();
    let low = fp.to_ascii_lowercase();
    fp.starts_with("DIODE_")
        || fp.starts_with("D_")
        || matches!(fp, "SMA" | "SMB" | "SMC")
        || fp.starts_with("SOD-")
        || low.contains("sod123")
        || low.contains("sod-123")
        || low.contains("sod323")
        || low.contains("sod-323")
        || low.contains("do-214")
        || low.contains("do214")
        || ((low.contains("sot-23") || low.contains("sot23"))
            && !low.contains("sot-23-5")
            && !low.contains("sot-23-6")
            && (find_alias_ci(c, "A").is_some() || find_alias_ci(c, "ANODE").is_some())
            && (find_alias_ci(c, "K").is_some() || find_alias_ci(c, "CATHODE").is_some()))
}

fn is_usb_c(c: &Component) -> bool {
    if c.footprint_name.starts_with("USB_C_Receptacle_") {
        return true;
    }
    let low = c.footprint_name.to_ascii_lowercase();
    low.contains("usb_c") || low.contains("usb-c")
}

fn is_crystal(c: &Component) -> bool {
    let low = c.footprint_name.to_ascii_lowercase();
    low.contains("crystal") || low.contains("xtal")
}

fn is_tact_switch(c: &Component) -> bool {
    let low = c.footprint_name.to_ascii_lowercase();
    low.starts_with("sw_tact") || low.contains("tact_switch") || low.contains("tactile")
}

#[inline(never)]
fn is_connector(c: &Component) -> bool {
    let low = c.footprint_name.to_ascii_lowercase();
    low.starts_with("header")
        || low.starts_with("jst_")
        || low.starts_with("terminalblock")
        || low.starts_with("usb_")
        || low.starts_with("conn_")
        || low.contains("pinheader")
        || low.contains("connector")
}

#[inline(never)]
fn is_i2c_external_connector(c: &Component) -> bool {
    let low = c.footprint_name.to_ascii_lowercase();
    low.starts_with("header")
        || low.starts_with("jst_sh")
        || low.starts_with("jst_ph")
        || low.starts_with("pinheader")
        || low.starts_with("conn_")
}

#[inline(never)]
fn is_active_ic(c: &Component) -> bool {
    if c.mount_type == MountType::Mech
        || is_passive(c)
        || is_led(c)
        || is_diode(c)
        || is_crystal(c)
        || is_tact_switch(c)
        || is_connector(c)
    {
        return false;
    }
    let up = c.footprint_name.to_ascii_uppercase();
    if up.starts_with("FIDUCIAL") || up.starts_with("TESTPOINT") || up.starts_with("HOLE") {
        return false;
    }
    // Passive ESD TVS clamp diode arrays (e.g. USBLC6-2SC6, SRV05, TPD2E/4E, PRTR5V)
    // are diode bridges, not active switching/clocked ICs.
    let val_up = c.value.to_ascii_uppercase();
    let mpn_up = c.mpn.as_deref().unwrap_or("").to_ascii_uppercase();
    const ESD_ARRAYS: &[&str] = &["USBLC6", "SRV05", "TPD2E", "TPD4E", "PRTR5V", "PESD"];
    if ESD_ARRAYS
        .iter()
        .any(|k| up.contains(k) || val_up.contains(k) || mpn_up.contains(k))
    {
        return false;
    }
    [
        "QFN", "DFN", "LQFP", "TQFP", "SOIC", "SSOP", "TSSOP", "MSOP", "SOT-223", "SOT223",
        "SOT-23-5", "SOT-23-6", "DPAK", "TO-252", "BGA",
    ]
    .iter()
    .any(|tok| up.contains(tok))
}

/// For a 2-terminal component with one pad on `known_net`, return the net on its other copper pad.
#[inline(never)]
fn other_two_pin_net<'a>(
    comp: &Component,
    known_net: &str,
    pad_to_net: &PadNetMap<'a>,
) -> Option<&'a str> {
    let mut nets: [&str; 2] = [""; 2];
    let mut count = 0usize;
    for pad in &comp.pads {
        if pad.has_copper() {
            if let Some(n) = pad_net(pad_to_net, &comp.refdes, &pad.id) {
                if count >= 2 {
                    return None;
                }
                nets[count] = n;
                count += 1;
            }
        }
    }
    if count != 2 {
        return None;
    }
    if nets[0] == known_net && nets[1] != known_net {
        Some(nets[1])
    } else if nets[1] == known_net && nets[0] != known_net {
        Some(nets[0])
    } else {
        None
    }
}

/// Parse resistance value string into Ohms (supports `5.1k`, `4k7`, `49.9`, `100R`, `4R7`, `R0`,
/// `1mR`, `0.05`, `1M`, `10kΩ`, `0Ω`, case-insensitive `ohm`/`ohms`).
#[inline(never)]
pub(crate) fn parse_resistance_ohms(raw: &str) -> Option<f64> {
    let tok = raw
        .split([' ', '_', '/', ','])
        .next()
        .unwrap_or("")
        .trim();
    if tok.is_empty() {
        return None;
    }
    let mut s = tok.trim_end_matches(['Ω', 'ω', 'Ω']);
    for suf in ["ohms", "ohm"] {
        if s.len() >= suf.len() && s[s.len() - suf.len()..].eq_ignore_ascii_case(suf) {
            s = &s[..s.len() - suf.len()];
            break;
        }
    }
    if s.is_empty() {
        return None;
    }
    // Check RKM or trailing multiplier letter
    let mult_for = |c: char| -> Option<f64> {
        match c {
            'u' | 'µ' | 'μ' => Some(1e-6),
            'm' => Some(1e-3),
            'R' | 'r' => Some(1.0),
            'k' | 'K' => Some(1e3),
            'M' => Some(1e6),
            'G' | 'g' => Some(1e9),
            _ => None,
        }
    };
    if let Some(pos) = s.find(|c: char| mult_for(c).is_some()) {
        let ch = s[pos..].chars().next()?;
        let mult = mult_for(ch)?;
        let before = &s[..pos];
        let mut after = &s[pos + ch.len_utf8()..];
        // Allow trailing 'R'/'r' after a metric prefix (e.g. "1mR", "10mR", "10kR").
        if ch != 'R' && ch != 'r' && matches!(after, "R" | "r") {
            after = "";
        }
        if before.is_empty() {
            // Allow leading-R RKM forms such as "R0", "r0", "R05", "R001".
            if matches!(ch, 'R' | 'r')
                && !after.is_empty()
                && after.bytes().all(|b| b.is_ascii_digit())
            {
                let v: f64 = format!("0.{}", after).parse().ok()?;
                return if v >= 0.0 { Some(v * mult) } else { None };
            }
            return None;
        }
        if !after.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        let num_str = if after.is_empty() {
            before.to_string()
        } else if before.contains('.') {
            return None;
        } else {
            format!("{}.{}", before, after)
        };
        let v: f64 = num_str.parse().ok()?;
        return if v >= 0.0 { Some(v * mult) } else { None };
    }
    let v: f64 = s.parse().ok()?;
    if v >= 0.0 { Some(v) } else { None }
}

/// Parse capacitance value string into picofarads (`18pF == 18p == 18.0`, `100nF == 100_000.0`, `10uF_50V == 10_000_000.0`).
#[inline(never)]
pub(crate) fn parse_capacitance_pf(raw: &str) -> Option<f64> {
    let tok = raw
        .split([' ', '_', '/', ','])
        .next()
        .unwrap_or("")
        .trim();
    if tok.is_empty() {
        return None;
    }
    let norm = tok.replace(['µ', 'μ'], "u");
    let s = norm.trim_end_matches(['F', 'f']);
    if s.is_empty() {
        return None;
    }
    let mult_for = |c: char| -> Option<f64> {
        match c {
            'p' | 'P' => Some(1.0),
            'n' | 'N' => Some(1_000.0),
            'u' | 'U' => Some(1_000_000.0),
            'm' => Some(1_000_000_000.0),
            _ => None,
        }
    };
    if let Some(pos) = s.find(|c: char| mult_for(c).is_some()) {
        let ch = s[pos..].chars().next()?;
        let mult = mult_for(ch)?;
        let before = &s[..pos];
        let after = &s[pos + ch.len_utf8()..];
        if before.is_empty() || !after.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        let num_str = if after.is_empty() {
            before.to_string()
        } else if before.contains('.') {
            return None;
        } else {
            format!("{}.{}", before, after)
        };
        let v: f64 = num_str.parse().ok()?;
        return if v > 0.0 { Some(v * mult) } else { None };
    }
    None
}

/// Parse `<N>V` / `<N>.<D>V` / `<N>V<D>` voltage rating token on passive values
/// (e.g. `10uF_50V`, `16V_10uF`, `10uF-16V`, `100nF/6.3V`).
/// Must ONLY be called on passives (`CAP_*`/`RES_*`/`IND_*`).
#[inline(never)]
pub(crate) fn parse_passive_voltage_rating_mv(value: &str) -> Option<i64> {
    for tok in value.split(['_', '/', ' ', ',', '-']) {
        if let Some(mv) = parse_voltage_token_mv(tok) {
            return Some(mv);
        }
    }
    None
}

fn parse_voltage_token_mv(tok: &str) -> Option<i64> {
    let t = tok.trim();
    if t.len() < 2 {
        return None;
    }
    // Case 1: `<digits>[.<digits>][Vv]` e.g. "50V", "6.3V", "16v"
    if t.ends_with('V') || t.ends_with('v') {
        let num = &t[..t.len() - 1];
        if !num.is_empty() && num.bytes().all(|b| b.is_ascii_digit() || b == b'.') {
            let v: f64 = num.parse().ok()?;
            if v > 0.0 && v <= 10_000.0 {
                return Some((v * 1000.0).round() as i64);
            }
        }
        return None;
    }
    // Case 2: `<digits>[Vv]<digits>` e.g. "6V3", "3V3"
    if let Some(vpos) = t.find(['V', 'v']) {
        let lhs = &t[..vpos];
        let rhs = &t[vpos + 1..];
        if !lhs.is_empty()
            && !rhs.is_empty()
            && lhs.bytes().all(|b| b.is_ascii_digit())
            && rhs.bytes().all(|b| b.is_ascii_digit())
        {
            let v: f64 = format!("{}.{}", lhs, rhs).parse().ok()?;
            if v > 0.0 && v <= 10_000.0 {
                return Some((v * 1000.0).round() as i64);
            }
        }
    }
    None
}

/// Canonical nominal voltage in mV for a rail/pin name (signed for negative rails like `-5V`,
/// multi-underscore tokens, and returns `net_class_voltage_mv` for USB-PD VBUS > 6V).
#[inline(never)]
fn canonical_rail_voltage_mv(name: &str, net_class_voltage_mv: Option<i64>) -> Option<i64> {
    let trimmed = name.trim();
    let (mut is_neg, body) = if let Some(rest) = trimmed.strip_prefix('-') {
        (true, rest)
    } else if let Some(rest) = trimmed.strip_prefix('+') {
        (false, rest)
    } else {
        (false, trimmed)
    };
    let up = body.to_ascii_uppercase();
    if is_ground_alias_name(&up) {
        return Some(0);
    }
    const CTRL_TOKENS: &[&str] = &[
        "EN", "PG", "RST", "GOOD", "FAULT", "DET", "OK", "SENSE", "SHDN", "CTRL", "INT", "IRQ",
        "FLAG", "STAT", "SEL", "CS", "PWM", "ALERT", "FB", "N", "B",
    ];
    let pd_vbus = net_class_voltage_mv.is_some_and(|v| v > 6_000);
    if !is_neg && (up == "VBUS" || up == "VBUS_IN" || up == "VBUS_5V") {
        return if pd_vbus {
            net_class_voltage_mv
        } else {
            Some(5_000)
        };
    }
    if let Some(mv) = exact_rail_mv(&up) {
        return Some(if is_neg { -mv } else { mv });
    }
    // Split across ALL `_` tokens to support multi-underscore rails like `VDD_3V3_ANA`,
    // `PWR_MAIN_12V`, `NEG_5V_ANA`, `-12V_RAIL` while rejecting control signals (`3V3_EN`, `5V_PG_N`).
    const RAIL_QUALS: &[&str] = &[
        "VIN", "VOUT", "VDD", "VCC", "PWR", "V", "RAIL", "BUS", "IN", "OUT", "A", "D", "IO", "SW",
        "USB", "AUX", "ANA", "DIG", "ANALOG", "DIGITAL", "NEG", "VNEG", "POS", "MAIN", "SYS",
        "REG", "ISO", "EXT", "BAT", "MOT", "MOTOR", "LED", "MCU", "CPU", "CORE", "LOGIC", "PROT",
        "FILT", "CLEAN", "RAW", "SRC", "LOAD", "BUCK", "LDO", "BOOST",
    ];
    if up.contains('_') {
        let mut found_mv: Option<i64> = None;
        let mut has_qual = false;
        for tok in up.split('_') {
            if tok.is_empty() {
                continue;
            }
            if CTRL_TOKENS.contains(&tok) {
                return None;
            }
            if tok == "NEG" || tok == "VNEG" {
                is_neg = true;
                has_qual = true;
                continue;
            }
            if tok == "VBUS" {
                if found_mv.is_none() {
                    found_mv = if pd_vbus {
                        net_class_voltage_mv
                    } else {
                        Some(5_000)
                    };
                }
                has_qual = true;
                continue;
            }
            if let Some(mv) = exact_rail_mv(tok) {
                found_mv = Some(mv);
                continue;
            }
            if RAIL_QUALS.contains(&tok) || tok.bytes().all(|b| b.is_ascii_digit()) {
                has_qual = true;
                continue;
            }
            // Unknown non-rail token -> do not guess voltage
            return None;
        }
        if let Some(mv) = found_mv {
            if has_qual || is_neg {
                return Some(if is_neg { -mv } else { mv });
            }
        }
    }
    None
}

fn exact_rail_mv(up: &str) -> Option<i64> {
    match up {
        "1V2" | "1.2V" | "V1V2" => Some(1_200),
        "1V8" | "1.8V" | "V1V8" => Some(1_800),
        "2V5" | "2.5V" | "V2V5" => Some(2_500),
        "3V0" | "3.0V" | "V3V0" => Some(3_000),
        "3V3" | "3.3V" | "V3V3" => Some(3_300),
        "5V" | "5V0" | "5.0V" | "V5" | "V5V0" => Some(5_000),
        "9V" | "9V0" | "9.0V" => Some(9_000),
        "12V" | "12V0" | "12.0V" | "V12" => Some(12_000),
        "15V" | "15V0" | "15.0V" => Some(15_000),
        "20V" | "20V0" | "20.0V" => Some(20_000),
        "24V" | "24V0" | "24.0V" | "V24" => Some(24_000),
        "36V" | "36V0" | "36.0V" => Some(36_000),
        "48V" | "48V0" | "48.0V" => Some(48_000),
        _ => None,
    }
}

fn is_ground_alias_name(up: &str) -> bool {
    if BoardState::is_ground_net_name(up) {
        return true;
    }
    // Also match numbered ground pins like GND1, GND2, VSS1, VSS2
    if let Some(rest) = up.strip_prefix("GND") {
        return !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit());
    }
    if let Some(rest) = up.strip_prefix("VSS") {
        return !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit());
    }
    false
}

fn is_generic_power_alias(up: &str) -> bool {
    if matches!(
        up,
        "VCC"
            | "VDD"
            | "AVDD"
            | "DVDD"
            | "PVDD"
            | "VDDIO"
            | "VDDA"
            | "VDDD"
            | "VIN"
            | "VOUT"
            | "VBAT"
            | "VSYS"
            | "VMOT"
            | "VREG"
            | "VBUS"
            | "V3"
    ) {
        return true;
    }
    for pfx in ["VDD", "VCC"] {
        if let Some(rest) = up.strip_prefix(pfx) {
            if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
                return true;
            }
        }
    }
    up.starts_with("VDD_")
        || up.starts_with("VCC_")
        || up.starts_with("VIN_")
        || up.starts_with("VOUT_")
        || up.starts_with("VBUS_")
}

fn is_negative_rail_name(name: &str) -> bool {
    let up = name.to_ascii_uppercase();
    up.starts_with('-')
        || up.starts_with("NEG_")
        || up.starts_with("VNEG")
        || up == "VEE"
        || up.starts_with("VEE_")
        || up.contains("_NEG")
}

// ---------------------------------------------------------------------------
// Zero-ohm resistor bridge collapsing (for power_domain_shorts & regulator_bypass)
// ---------------------------------------------------------------------------

struct ZeroOhmGroups<'a> {
    names: Vec<&'a str>,
    parent: Vec<usize>,
    has_merges: bool,
}

fn token_has_ohm_unit(tok: &str) -> bool {
    let t = tok.trim();
    if t.ends_with(['Ω', 'ω', 'Ω']) {
        return true;
    }
    for suf in ["ohms", "ohm"] {
        if t.len() >= suf.len() && t[t.len() - suf.len()..].eq_ignore_ascii_case(suf) {
            return true;
        }
    }
    t.contains(['R', 'r'])
}

fn is_ohm_unit_only(tok: &str) -> bool {
    let mut s = tok.trim();
    if s.is_empty() {
        return false;
    }
    let mut has_base = false;
    if let Some(rest) = s.strip_suffix(['Ω', 'ω', 'Ω', 'R', 'r']) {
        s = rest;
        has_base = true;
    } else {
        for suf in ["ohms", "ohm"] {
            if s.len() >= suf.len() && s[s.len() - suf.len()..].eq_ignore_ascii_case(suf) {
                s = &s[..s.len() - suf.len()];
                has_base = true;
                break;
            }
        }
    }
    has_base && matches!(s, "" | "u" | "µ" | "μ" | "m" | "k" | "K" | "M" | "G" | "g")
}

fn is_plain_unsigned_number(tok: &str) -> bool {
    let s = tok.trim();
    if s.is_empty() {
        return false;
    }
    let mut seen_digit = false;
    let mut seen_dot = false;
    for b in s.bytes() {
        if b.is_ascii_digit() {
            seen_digit = true;
        } else if b == b'.' && !seen_dot {
            seen_dot = true;
        } else {
            return false;
        }
    }
    seen_digit
}

const VALUE_DELIMS: &[char] = &[
    ' ', '\t', '\u{00a0}', '_', ',', '/', ';', '=', '(', ')', '[', ']',
];

fn split_and_coalesce_value_tokens(raw: &str) -> Vec<String> {
    let parts: Vec<&str> = raw
        .split(VALUE_DELIMS)
        .map(str::trim)
        .filter(|t| !t.is_empty())
        .collect();
    let mut out: Vec<String> = Vec::with_capacity(parts.len());
    let mut i = 0usize;
    while i < parts.len() {
        if i + 1 < parts.len()
            && is_plain_unsigned_number(parts[i])
            && is_ohm_unit_only(parts[i + 1])
        {
            let mut merged = String::with_capacity(parts[i].len() + parts[i + 1].len());
            merged.push_str(parts[i]);
            merged.push_str(parts[i + 1]);
            out.push(merged);
            i += 2;
        } else {
            out.push(parts[i].to_string());
            i += 1;
        }
    }
    out
}

fn bridge_resistance_ohms(comp: &Component) -> Option<f64> {
    let is_jp = comp.refdes.starts_with("JP") || comp.refdes.starts_with("SJ");
    if is_jp {
        let up = comp.value.trim().to_ascii_uppercase();
        if matches!(
            up.as_str(),
            "JUMPER" | "SHUNT" | "SHORT" | "SOLDER_JUMPER" | "0R_BRIDGE"
        ) || up
            .split([' ', '\t', '\u{00a0}', ',', '/', ';', '=', '(', ')', '[', ']'])
            .any(|tok| {
                matches!(
                    tok.trim(),
                    "JUMPER" | "SHUNT" | "SHORT" | "SOLDER_JUMPER" | "0R_BRIDGE"
                )
            })
        {
            return Some(0.0);
        }
    }
    let tokens = split_and_coalesce_value_tokens(&comp.value);
    if tokens.len() <= 1 {
        return tokens
            .first()
            .and_then(|t| parse_resistance_ohms(t))
            .or_else(|| parse_resistance_ohms(&comp.value));
    }
    // Multi-token values: require an explicit ohm unit so package codes like "0603" in
    // "0603_0R" are never misparsed as 603 Ohms.
    let mut best: Option<f64> = None;
    for tok in &tokens {
        if !token_has_ohm_unit(tok) {
            continue;
        }
        if let Some(ohms) = parse_resistance_ohms(tok) {
            best = Some(best.map_or(ohms, |b| b.min(ohms)));
        }
    }
    best
}

/// Solve exact effective resistance `R_eq(src, gnd)` in Ohms for a connected resistive network
/// (`n_nodes <= 128`) using Gaussian elimination with partial pivoting on the grounded nodal
/// Invert the grounded nodal admittance matrix (fixing reference node `n_nodes - 1` at 0 V)
/// in a single `O(N^3)` Gauss-Jordan pass so exact effective resistance between any pair
/// `(a, b)` in the connected component is `O(1)`: `R_eq(a, b) = Z[a][a] + Z[b][b] - 2*Z[a][b]`
/// (with `Z[gnd][*] = Z[*][gnd] = 0`).
#[inline(never)]
fn invert_grounded_laplacian(
    n_nodes: usize,
    edges: &[(usize, usize, f64)],
) -> Option<Vec<f64>> {
    if n_nodes < 2 {
        return None;
    }
    let dim = n_nodes - 1;
    let gnd = n_nodes - 1;
    let mut mat = vec![0.0f64; dim * dim];
    for &(u, v, cond) in edges {
        if u == v || !cond.is_finite() || cond <= 0.0 || u >= n_nodes || v >= n_nodes {
            continue;
        }
        if u < gnd {
            mat[u * dim + u] += cond;
        }
        if v < gnd {
            mat[v * dim + v] += cond;
        }
        if u < gnd && v < gnd {
            mat[u * dim + v] -= cond;
            mat[v * dim + u] -= cond;
        }
    }
    let mut inv = vec![0.0f64; dim * dim];
    for i in 0..dim {
        inv[i * dim + i] = 1.0;
    }
    // Gauss-Jordan elimination with partial pivoting.
    for col in 0..dim {
        let mut piv_row = col;
        let mut piv_abs = mat[col * dim + col].abs();
        for row in (col + 1)..dim {
            let v = mat[row * dim + col].abs();
            if v > piv_abs {
                piv_abs = v;
                piv_row = row;
            }
        }
        if !piv_abs.is_finite() || piv_abs < 1e-18 {
            return None;
        }
        if piv_row != col {
            for k in col..dim {
                mat.swap(col * dim + k, piv_row * dim + k);
            }
            for k in 0..dim {
                inv.swap(col * dim + k, piv_row * dim + k);
            }
        }
        let inv_diag = 1.0 / mat[col * dim + col];
        if !inv_diag.is_finite() {
            return None;
        }
        for k in col..dim {
            mat[col * dim + k] *= inv_diag;
        }
        for k in 0..dim {
            inv[col * dim + k] *= inv_diag;
        }
        for row in 0..dim {
            if row == col {
                continue;
            }
            let factor = mat[row * dim + col];
            if factor == 0.0 {
                continue;
            }
            mat[row * dim + col] = 0.0;
            for k in (col + 1)..dim {
                mat[row * dim + k] -= factor * mat[col * dim + k];
            }
            for k in 0..dim {
                inv[row * dim + k] -= factor * inv[col * dim + k];
            }
        }
    }
    Some(inv)
}

#[cfg(test)]
fn solve_effective_resistance_ohms(
    n_nodes: usize,
    edges: &[(usize, usize, f64)],
    src: usize,
    gnd: usize,
) -> Option<f64> {
    if n_nodes < 2 || src == gnd || src >= n_nodes || gnd >= n_nodes {
        return None;
    }
    let inv = invert_grounded_laplacian(n_nodes, edges)?;
    let dim = n_nodes - 1;
    let z = |i: usize, j: usize| if i >= dim || j >= dim { 0.0 } else { inv[i * dim + j] };
    let r = z(src, src) + z(gnd, gnd) - 2.0 * z(src, gnd);
    if r.is_finite() { Some(r) } else { None }
}

impl<'a> ZeroOhmGroups<'a> {
    fn build(state: &'a BoardState, pad_to_net: &PadNetMap<'a>) -> Self {
        let names: Vec<&'a str> = state.nets.keys().map(String::as_str).collect();
        let n = names.len();
        let mut g = Self {
            names,
            parent: (0..n).collect(),
            has_merges: false,
        };
        let is_rail_or_gnd: Vec<bool> = g
            .names
            .iter()
            .map(|&name| {
                state.nets.get(name).is_some_and(|net| {
                    canonical_rail_voltage_mv(&net.name, net.class.voltage_mv).is_some()
                        || is_power_rail_net(net)
                })
            })
            .collect();
        const MAX_BRIDGE_PADS: usize = 32;
        const STEP_C_LOW_R_OHMS: f64 = 2.0;
        const STEP_C_MID_R_OHMS: f64 = 10.0;
        const STEP_C_MAX_NODES: usize = 256;
        let mut edges: Vec<(usize, usize, f64)> = Vec::new();
        for comp in state.components.values() {
            let cu_pads = comp.pads.iter().filter(|p| p.has_copper()).count();
            let is_bridge = (2..=MAX_BRIDGE_PADS).contains(&cu_pads)
                && (is_resistor(comp)
                    || is_inductor(comp)
                    || comp.refdes.starts_with('R')
                    || comp.refdes.starts_with("FB")
                    || comp.refdes.starts_with("JP")
                    || comp.refdes.starts_with("SJ")
                    || comp.refdes.starts_with('F')
                    || comp.refdes.starts_with("NT"));
            if !is_bridge {
                continue;
            }
            let Some(ohms) = bridge_resistance_ohms(comp) else {
                continue;
            };
            let mut nets: Vec<&str> = Vec::new();
            for pad in &comp.pads {
                if pad.has_copper() {
                    if let Some(nn) = pad_net(pad_to_net, &comp.refdes, &pad.id) {
                        if !nets.contains(&nn) && nets.len() < MAX_BRIDGE_PADS {
                            nets.push(nn);
                        }
                    }
                }
            }
            if nets.len() < 2 {
                continue;
            }
            let mut idxs: Vec<usize> = Vec::with_capacity(nets.len());
            for &nn in &nets {
                if let Ok(idx) = g.names.binary_search(&nn) {
                    idxs.push(idx);
                }
            }
            let icount = idxs.len();
            if icount < 2 {
                continue;
            }
            if ohms <= 0.1 {
                let a = idxs[0];
                for &b in &idxs[1..icount] {
                    let ra = g.find(a);
                    let rb = g.find(b);
                    if ra != rb {
                        if ra < rb {
                            g.parent[rb] = ra;
                        } else {
                            g.parent[ra] = rb;
                        }
                        g.has_merges = true;
                    }
                }
            } else if ohms.is_finite() && ohms <= 100.0 {
                for i in 0..icount {
                    for j in (i + 1)..icount {
                        let a = idxs[i].min(idxs[j]);
                        let b = idxs[i].max(idxs[j]);
                        edges.push((a, b, ohms));
                    }
                }
            }
        }
        // Fixed-point reduction: (A) parallel conductance on union-find roots, then
        // (B) series reduction across non-rail/GND degree-2 intermediate roots.
        let mut root_is_rail = vec![false; n];
        for _iter in 0..32 {
            if edges.is_empty() {
                break;
            }
            // Step A: remap endpoints to current union-find roots and collapse parallel edges.
            let mut remapped: Vec<((usize, usize), f64)> = Vec::with_capacity(edges.len());
            for &(u, v, r) in &edges {
                let ru = g.find(u);
                let rv = g.find(v);
                if ru == rv || !r.is_finite() || r <= 0.0 {
                    continue;
                }
                let key = (ru.min(rv), ru.max(rv));
                remapped.push((key, 1.0 / r));
            }
            tracera_core::compact_sort_by(&mut remapped, |x, y| x.0.cmp(&y.0));
            let mut merged = false;
            let mut collapsed: Vec<Option<(usize, usize, f64)>> = Vec::with_capacity(remapped.len());
            let mut i = 0usize;
            while i < remapped.len() {
                let pair = remapped[i].0;
                let mut g_sum = 0.0f64;
                while i < remapped.len() && remapped[i].0 == pair {
                    g_sum += remapped[i].1;
                    i += 1;
                }
                if g_sum > 0.0 && g_sum.is_finite() {
                    let r_eq = 1.0 / g_sum;
                    if r_eq <= 0.1 + 1e-9 {
                        let ra = g.find(pair.0);
                        let rb = g.find(pair.1);
                        if ra != rb {
                            if ra < rb {
                                g.parent[rb] = ra;
                            } else {
                                g.parent[ra] = rb;
                            }
                            g.has_merges = true;
                            merged = true;
                        }
                    } else {
                        collapsed.push(Some((pair.0, pair.1, r_eq)));
                    }
                }
            }
            if merged {
                edges = collapsed.into_iter().flatten().collect();
                continue;
            }
            // Step B: series reduction across non-rail/GND intermediate degree-2 roots.
            root_is_rail.fill(false);
            for (idx, &is_r) in is_rail_or_gnd.iter().enumerate() {
                if is_r {
                    let r = g.find(idx);
                    root_is_rail[r] = true;
                }
            }
            let mut incident: Vec<Vec<usize>> = vec![Vec::new(); n];
            for (ei, entry) in collapsed.iter().enumerate() {
                if let Some((a, b, _)) = *entry {
                    incident[a].push(ei);
                    incident[b].push(ei);
                }
            }
            let mut reduced = false;
            for m in 0..n {
                if root_is_rail[m] || incident[m].is_empty() {
                    continue;
                }
                incident[m].retain(|&ei| collapsed[ei].is_some());
                if incident[m].len() != 2 {
                    continue;
                }
                let e1 = incident[m][0];
                let e2 = incident[m][1];
                if e1 == e2 {
                    continue;
                }
                let (Some((u1, v1, r1)), Some((u2, v2, r2))) = (collapsed[e1], collapsed[e2])
                else {
                    continue;
                };
                let a = if u1 == m { v1 } else { u1 };
                let b = if u2 == m { v2 } else { u2 };
                if a == b || a == m || b == m {
                    continue;
                }
                let r_sum = r1 + r2;
                if !r_sum.is_finite() || r_sum <= 0.0 {
                    continue;
                }
                collapsed[e1] = None;
                collapsed[e2] = None;
                incident[m].clear();
                let new_ei = collapsed.len();
                collapsed.push(Some((a.min(b), a.max(b), r_sum)));
                incident[a].push(new_ei);
                incident[b].push(new_ei);
                reduced = true;
            }
            edges = collapsed.into_iter().flatten().collect();
            if !reduced {
                break;
            }
        }
        // Step C (exact nodal admittance): run FIRST on the low-resistance subgraph
        // (r <= 2.0 Ohm, node cap 128) so unrelated 100 Ohm networks cannot push a low-R
        // shorting mesh past the component cap, then on the full <= 100 Ohm graph (node cap 128).
        if !edges.is_empty() {
            let mut visited = vec![false; n];
            let mut local_idx = vec![usize::MAX; n];
            let mut adj: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
            for _round in 0..32 {
                if edges.is_empty() {
                    break;
                }
                let mut remapped: Vec<((usize, usize), f64)> = Vec::with_capacity(edges.len());
                for &(u, v, r) in &edges {
                    let ru = g.find(u);
                    let rv = g.find(v);
                    if ru == rv || !r.is_finite() || r <= 0.0 {
                        continue;
                    }
                    remapped.push(((ru.min(rv), ru.max(rv)), 1.0 / r));
                }
                tracera_core::compact_sort_by(&mut remapped, |x, y| x.0.cmp(&y.0));
                for list in &mut adj {
                    list.clear();
                }
                let mut collapsed: Vec<(usize, usize, f64)> = Vec::with_capacity(remapped.len());
                let mut direct_merged = false;
                let mut i = 0usize;
                while i < remapped.len() {
                    let pair = remapped[i].0;
                    let mut g_sum = 0.0f64;
                    while i < remapped.len() && remapped[i].0 == pair {
                        g_sum += remapped[i].1;
                        i += 1;
                    }
                    if g_sum > 0.0 && g_sum.is_finite() {
                        let r_eq = 1.0 / g_sum;
                        if r_eq <= 0.1 + 1e-6 {
                            let ra = g.find(pair.0);
                            let rb = g.find(pair.1);
                            if ra != rb {
                                if ra < rb {
                                    g.parent[rb] = ra;
                                } else {
                                    g.parent[ra] = rb;
                                }
                                g.has_merges = true;
                                direct_merged = true;
                            }
                        } else {
                            collapsed.push((pair.0, pair.1, r_eq));
                            adj[pair.0].push((pair.1, g_sum));
                            adj[pair.1].push((pair.0, g_sum));
                        }
                    }
                }
                edges = collapsed;
                if direct_merged {
                    continue;
                }
                root_is_rail.fill(false);
                for (idx, &is_r) in is_rail_or_gnd.iter().enumerate() {
                    if is_r {
                        let r = g.find(idx);
                        root_is_rail[r] = true;
                    }
                }
                let mut to_union: Vec<(usize, usize)> = Vec::new();
                let mut stack: Vec<usize> = Vec::new();
                let mut comp_nodes: Vec<usize> = Vec::new();
                let mut rail_nodes: Vec<usize> = Vec::new();
                let mut comp_edges: Vec<(usize, usize, f64)> = Vec::new();
                for max_edge_r in [Some(STEP_C_LOW_R_OHMS), Some(STEP_C_MID_R_OHMS), None] {
                    visited.fill(false);
                    for start in 0..n {
                        if visited[start] || adj[start].is_empty() {
                            continue;
                        }
                        comp_nodes.clear();
                        rail_nodes.clear();
                        stack.clear();
                        visited[start] = true;
                        stack.push(start);
                        while let Some(u) = stack.pop() {
                            comp_nodes.push(u);
                            if root_is_rail[u] {
                                rail_nodes.push(u);
                            }
                            for &(v, cond) in &adj[u] {
                                if max_edge_r.is_some_and(|mr| 1.0 / cond > mr + 1e-9) {
                                    continue;
                                }
                                if !visited[v] {
                                    visited[v] = true;
                                    stack.push(v);
                                }
                            }
                        }
                        if rail_nodes.len() < 2 || comp_nodes.len() > STEP_C_MAX_NODES {
                            continue;
                        }
                        for (li, &node) in comp_nodes.iter().enumerate() {
                            local_idx[node] = li;
                        }
                        comp_edges.clear();
                        for &u in &comp_nodes {
                            let lu = local_idx[u];
                            for &(v, cond) in &adj[u] {
                                if max_edge_r.is_some_and(|mr| 1.0 / cond > mr + 1e-9) {
                                    continue;
                                }
                                if u < v {
                                    comp_edges.push((lu, local_idx[v], cond));
                                }
                            }
                        }
                        if let Some(z_inv) = invert_grounded_laplacian(comp_nodes.len(), &comp_edges)
                        {
                            let dim = comp_nodes.len() - 1;
                            let z_at = |i: usize, j: usize| -> f64 {
                                if i >= dim || j >= dim {
                                    0.0
                                } else {
                                    z_inv[i * dim + j]
                                }
                            };
                            for ia in 0..rail_nodes.len() {
                                let ra = rail_nodes[ia];
                                let la = local_idx[ra];
                                let z_aa = z_at(la, la);
                                for &rb in &rail_nodes[(ia + 1)..] {
                                    let lb = local_idx[rb];
                                    let r_eq = z_aa + z_at(lb, lb) - 2.0 * z_at(la, lb);
                                    if r_eq.is_finite() && (0.0..=0.1 + 1e-6).contains(&r_eq) {
                                        to_union.push((ra, rb));
                                    }
                                }
                            }
                        }
                        for &node in &comp_nodes {
                            local_idx[node] = usize::MAX;
                        }
                    }
                    if !to_union.is_empty() {
                        break;
                    }
                }
                let mut any_merged = false;
                for (a, b) in to_union {
                    let ra = g.find(a);
                    let rb = g.find(b);
                    if ra != rb {
                        if ra < rb {
                            g.parent[rb] = ra;
                        } else {
                            g.parent[ra] = rb;
                        }
                        g.has_merges = true;
                        any_merged = true;
                    }
                }
                if !any_merged {
                    break;
                }
            }
        }
        g
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            let p = self.parent[x];
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }

    fn root_of(&self, name: &str) -> Option<usize> {
        let mut x = self.names.binary_search(&name).ok()?;
        while self.parent[x] != x {
            x = self.parent[x];
        }
        Some(x)
    }

    fn same(&self, a: &str, b: &str) -> bool {
        if a == b {
            return true;
        }
        if !self.has_merges {
            return false;
        }
        matches!((self.root_of(a), self.root_of(b)), (Some(ra), Some(rb)) if ra == rb)
    }
}

// ---------------------------------------------------------------------------
// Rule 1: CircuitPowerDomainShort (Error)
// ---------------------------------------------------------------------------

#[inline(never)]
fn check_power_domain_shorts(
    state: &BoardState,
    zero_ohm: &ZeroOhmGroups<'_>,
    rep: &mut VerifyReport,
) {
    // Group nets connected through 0-ohm resistor bridges (singleton groups when no 0R bridges exist).
    let n_nets = zero_ohm.names.len();
    let mut group_members: Vec<Vec<&Net>> = vec![Vec::new(); n_nets];
    for (idx, &net_name) in zero_ohm.names.iter().enumerate() {
        let mut root = idx;
        while zero_ohm.parent[root] != root {
            root = zero_ohm.parent[root];
        }
        if let Some(net) = state.nets.get(net_name) {
            group_members[root].push(net);
        }
    }

    for members in group_members {
        if members.is_empty() {
            continue;
        }
        let primary_net = members[0];
        let mut gnd_net: Option<&str> = None;
        let mut rail_nets: Vec<(i64, &str)> = Vec::new();
        let mut gnd_pin: Option<(&str, &str, &str)> = None;
        let mut pwr_pin: Option<(&str, &str, &str)> = None;
        let mut voltage_pins: Vec<(i64, (&str, &str, &str))> = Vec::new();

        for net in &members {
            let net_class_mv = net.class.voltage_mv;
            let net_mv = canonical_rail_voltage_mv(&net.name, net_class_mv);
            if net_mv == Some(0) {
                gnd_net.get_or_insert(net.name.as_str());
            } else if let Some(mv) = net_mv {
                if !rail_nets.iter().any(|&(k, _)| k == mv) {
                    rail_nets.push((mv, net.name.as_str()));
                }
            } else if is_power_rail_net(net) {
                // Generic power rail net (e.g. VCC/VDD bridged via 0R to GND)
                if let Some(first) = net.pads.first() {
                    pwr_pin.get_or_insert((
                        first.refdes.as_str(),
                        first.pad_id.as_str(),
                        net.name.as_str(),
                    ));
                }
            }

            for pr in &net.pads {
                let Some(comp) = state.components.get(&pr.refdes) else {
                    continue;
                };
                for (alias, pad_ids) in &comp.pin_aliases {
                    if !pad_ids.iter().any(|id| id == &pr.pad_id) {
                        continue;
                    }
                    let up = alias.to_ascii_uppercase();
                    if is_ground_alias_name(&up) {
                        gnd_pin.get_or_insert((
                            pr.refdes.as_str(),
                            pr.pad_id.as_str(),
                            alias.as_str(),
                        ));
                    } else if let Some(mv) = canonical_rail_voltage_mv(alias, net_class_mv) {
                        if mv != 0 {
                            let mut found = false;
                            let mut ins = voltage_pins.len();
                            for (i, &(k, _)) in voltage_pins.iter().enumerate() {
                                if k == mv {
                                    found = true;
                                    break;
                                }
                                if k > mv {
                                    ins = i;
                                    break;
                                }
                            }
                            if !found {
                                voltage_pins.insert(
                                    ins,
                                    (mv, (pr.refdes.as_str(), pr.pad_id.as_str(), alias.as_str())),
                                );
                            }
                            pwr_pin.get_or_insert((
                                pr.refdes.as_str(),
                                pr.pad_id.as_str(),
                                alias.as_str(),
                            ));
                        }
                    } else if is_generic_power_alias(&up) {
                        pwr_pin.get_or_insert((
                            pr.refdes.as_str(),
                            pr.pad_id.as_str(),
                            alias.as_str(),
                        ));
                    }
                }
            }
        }

        // (a0) Bridged conflicting rail nets (e.g. 3V3 <-> 5V or 5V <-> GND through 0R resistor)
        if let (Some(gn), Some(&(rmv, rn))) = (gnd_net, rail_nets.first()) {
            push_circuit_viol(
                state,
                rep,
                true,
                ViolationKind::CircuitPowerDomainShort,
                format!(
                    "power net '{}' ({}mV) is shorted to ground net '{}' via 0-ohm bridge",
                    rn, rmv, gn
                ),
                "remove the 0-ohm resistor shorting the power rail to GND",
                None,
                None,
                Some(rn),
            );
            continue;
        }
        if rail_nets.len() >= 2 {
            let (mv1, n1) = rail_nets[0];
            let (mv2, n2) = rail_nets[1];
            push_circuit_viol(
                state,
                rep,
                true,
                ViolationKind::CircuitPowerDomainShort,
                format!(
                    "conflicting power rails '{}' ({}mV) and '{}' ({}mV) are shorted via 0-ohm bridge",
                    n1, mv1, n2, mv2
                ),
                "separate incompatible voltage domains (do not bridge with a 0-ohm resistor)",
                None,
                None,
                Some(n1),
            );
            continue;
        }

        // (a) Ground <-> Power pin alias short (or power pin on ground-named net / ground pin on power-named net)
        let net_is_gnd = gnd_net.is_some();
        let net_rail_mv = rail_nets.first().map(|&(mv, _)| mv);
        if let (Some((gr, gp, ga)), Some((pr, pp, pa))) = (gnd_pin, pwr_pin) {
            let (off_r, off_p) = if net_is_gnd { (pr, pp) } else { (gr, gp) };
            push_circuit_viol(
                state,
                rep,
                true,
                ViolationKind::CircuitPowerDomainShort,
                format!(
                    "net '{}' shorts ground pin {}.{} ({}) with power pin {}.{} ({})",
                    primary_net.name, gr, gp, ga, pr, pp, pa
                ),
                "separate ground and positive power rail connections onto distinct nets",
                Some(off_r),
                Some(off_p),
                Some(primary_net.name.as_str()),
            );
            continue;
        }
        if net_is_gnd {
            if let Some((pr, pp, pa)) = pwr_pin {
                let gn = gnd_net.unwrap_or(primary_net.name.as_str());
                push_circuit_viol(
                    state,
                    rep,
                    true,
                    ViolationKind::CircuitPowerDomainShort,
                    format!(
                        "ground net '{}' is shorted to power pin {}.{} ({})",
                        gn, pr, pp, pa
                    ),
                    "move the power pin to its supply rail",
                    Some(pr),
                    Some(pp),
                    Some(gn),
                );
                continue;
            }
        }
        if let Some(nmv) = net_rail_mv {
            if let Some((gr, gp, ga)) = gnd_pin {
                let rn = rail_nets[0].1;
                push_circuit_viol(
                    state,
                    rep,
                    true,
                    ViolationKind::CircuitPowerDomainShort,
                    format!(
                        "power net '{}' ({}mV) is shorted to ground pin {}.{} ({})",
                        rn, nmv, gr, gp, ga
                    ),
                    "connect the ground pin to GND instead of a power rail",
                    Some(gr),
                    Some(gp),
                    Some(rn),
                );
                continue;
            }
        }

        // (b) Conflicting voltage domains on same net/0R-group (e.g. 3V3 <-> 5V, -5V <-> +5V)
        if voltage_pins.len() >= 2 {
            let (mv1, (r1, p1, a1)) = voltage_pins[0];
            let (mv2, (r2, p2, a2)) = voltage_pins[1];
            push_circuit_viol(
                state,
                rep,
                true,
                ViolationKind::CircuitPowerDomainShort,
                format!(
                    "net '{}' shorts conflicting power domains: {}.{} ({} = {}mV) and {}.{} ({} = {}mV)",
                    primary_net.name, r1, p1, a1, mv1, r2, p2, a2, mv2
                ),
                "separate incompatible voltage domains onto distinct rails",
                Some(r2),
                Some(p2),
                Some(primary_net.name.as_str()),
            );
            continue;
        }
        if let (Some(nmv), Some(&(pmv, (r1, p1, a1)))) = (net_rail_mv, voltage_pins.first()) {
            if nmv != pmv {
                let rn = rail_nets[0].1;
                push_circuit_viol(
                    state,
                    rep,
                    true,
                    ViolationKind::CircuitPowerDomainShort,
                    format!(
                        "net '{}' ({}mV) conflicts with pin {}.{} ({} = {}mV)",
                        rn, nmv, r1, p1, a1, pmv
                    ),
                    "verify rail voltage assignment and move pin to matching supply net",
                    Some(r1),
                    Some(p1),
                    Some(rn),
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Rules 2 & 3: CircuitUsbCcShort (Error) & CircuitUsbCcPulldown (Warning)
// ---------------------------------------------------------------------------

#[inline(never)]
fn resolve_single_alias<'a>(comp: &'a Component, alias: &str, fallback_pad: &str) -> Option<&'a str> {
    if let Some(ids) = comp.pin_aliases.get(alias) {
        if let Some(first) = ids.first() {
            if comp.pads.iter().any(|p| p.id == *first) {
                return Some(first.as_str());
            }
        }
    }
    comp.pads
        .iter()
        .find(|p| p.id == fallback_pad)
        .map(|p| p.id.as_str())
}

#[inline(never)]
fn check_usb_c_rules(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    rep: &mut VerifyReport,
) {
    for comp in state.components.values() {
        if !is_usb_c(comp) {
            continue;
        }
        let cc1_pad = resolve_single_alias(comp, "CC1", "A5");
        let cc2_pad = resolve_single_alias(comp, "CC2", "B5");
        let net_cc1 = cc1_pad.and_then(|p| pad_net(pad_to_net, &comp.refdes, p));
        let net_cc2 = cc2_pad.and_then(|p| pad_net(pad_to_net, &comp.refdes, p));

        // Rule 2: CircuitUsbCcShort
        let mut cc_shorted = false;
        if let (Some(n1), Some(n2)) = (net_cc1, net_cc2) {
            if n1 == n2 {
                cc_shorted = true;
                push_circuit_viol(
                    state,
                    rep,
                    true,
                    ViolationKind::CircuitUsbCcShort,
                    format!(
                        "USB-C {} shorts CC1 and CC2 together on net '{}' (breaks e-marked USB-C cables)",
                        comp.refdes, n1
                    ),
                    "give CC1 and CC2 separate nets, each with its own 5.1k resistor to GND",
                    Some(comp.refdes.as_str()),
                    cc1_pad,
                    Some(n1),
                );
            } else if let Some(shared_r) = find_resistor_between(state, pad_to_net, n1, n2) {
                cc_shorted = true;
                push_circuit_viol(
                    state,
                    rep,
                    true,
                    ViolationKind::CircuitUsbCcShort,
                    format!(
                        "USB-C {} couples CC1 ('{}') and CC2 ('{}') through shared resistor {}",
                        comp.refdes, n1, n2, shared_r.refdes
                    ),
                    "replace the shared resistor with two independent 5.1k pulldown resistors to GND",
                    Some(shared_r.refdes.as_str()),
                    None,
                    Some(n1),
                );
            }
        }

        // Rule 3: CircuitUsbCcPulldown (only when VBUS is wired and CC1/CC2 aren't already shorted)
        if cc_shorted {
            continue;
        }
        let vbus_wired = if let Some(ids) = comp.pin_aliases.get("VBUS") {
            ids.iter()
                .any(|id| pad_net(pad_to_net, &comp.refdes, id).is_some())
        } else {
            ["A4B9", "B4A9", "A4", "B9", "B4", "A9"]
                .iter()
                .any(|id| pad_net(pad_to_net, &comp.refdes, id).is_some())
        };
        if !vbus_wired {
            continue;
        }

        #[derive(Clone, Copy, PartialEq, Eq)]
        enum CcRole {
            None,
            PdIc,
            UfpRd,
            DfpRp,
        }
        let mut cc_roles = [CcRole::None; 2];

        for (cc_idx, (cc_name, cc_pad_opt, cc_net_opt)) in [
            ("CC1", cc1_pad, net_cc1),
            ("CC2", cc2_pad, net_cc2),
        ]
        .into_iter()
        .enumerate()
        {
            let Some(cc_pad) = cc_pad_opt else {
                continue;
            };
            if comp.nc_pads.contains(cc_pad) || cc_net_opt.is_none() {
                push_circuit_viol(
                    state,
                    rep,
                    false,
                    ViolationKind::CircuitUsbCcPulldown,
                    format!(
                        "USB-C {} has VBUS wired but {} (pad {}) is unconnected/NC (missing 5.1k Rd pulldown)",
                        comp.refdes, cc_name, cc_pad
                    ),
                    "connect a dedicated 5.1k resistor from this CC pin to GND",
                    Some(comp.refdes.as_str()),
                    Some(cc_pad),
                    None,
                );
                continue;
            }
            let cc_net_name = cc_net_opt.unwrap();
            let Some(cc_net) = state.nets.get(cc_net_name) else {
                continue;
            };
            // Exempt ONLY if wired to a real USB-PD controller IC with >= 6 copper pads
            // (never a 2-pin resistor/passive named "TCPC"!)
            const PD_ICS: &[&str] = &[
                "FUSB302", "STUSB4500", "TPS6598", "HUSB238", "CH224", "IP2721", "CYPD", "TCPC",
                "TUSB320", "HD3SS3220",
            ];
            let has_pd_ic = cc_net.pads.iter().any(|pr| {
                pr.refdes != comp.refdes
                    && state.components.get(&pr.refdes).is_some_and(|c| {
                        let copper_pads = c.pads.iter().filter(|p| p.has_copper()).count();
                        if copper_pads < 6
                            || is_passive(c)
                            || is_connector(c)
                            || is_diode(c)
                            || is_led(c)
                        {
                            return false;
                        }
                        let vup = c.value.to_ascii_uppercase();
                        let mup = c.mpn.as_deref().unwrap_or("").to_ascii_uppercase();
                        PD_ICS.iter().any(|k| vup.contains(k) || mup.contains(k))
                    })
            });
            if has_pd_ic {
                cc_roles[cc_idx] = CcRole::PdIc;
                continue;
            }
            let mut has_valid_rd = false;
            let mut has_valid_rp = false;
            let mut wrong_rd: Option<(&Component, &str)> = None;
            for pr in &cc_net.pads {
                let Some(rc) = state.components.get(&pr.refdes) else {
                    continue;
                };
                if !is_resistor(rc) {
                    continue;
                }
                if let Some(other_net) = other_two_pin_net(rc, cc_net_name, pad_to_net) {
                    if BoardState::is_ground_net_name(other_net) {
                        if parse_resistance_ohms(&rc.value)
                            .is_some_and(|ohms| (4_700.0..=5_600.0).contains(&ohms))
                        {
                            has_valid_rd = true;
                        } else {
                            wrong_rd = Some((rc, rc.value.as_str()));
                        }
                    } else if state.nets.get(other_net).is_some_and(is_power_rail_net) {
                        // Valid USB-C DFP Rp pull-up to positive rail (56k, 22k, or 10k ±5%)
                        if parse_resistance_ohms(&rc.value).is_some_and(|ohms| {
                            (53_200.0..=58_800.0).contains(&ohms)
                                || (20_900.0..=23_100.0).contains(&ohms)
                                || (9_500.0..=10_500.0).contains(&ohms)
                        }) {
                            has_valid_rp = true;
                        }
                    }
                }
            }
            if has_valid_rd && has_valid_rp {
                push_circuit_viol(
                    state,
                    rep,
                    false,
                    ViolationKind::CircuitUsbCcPulldown,
                    format!(
                        "USB-C {} {} (net '{}') has conflicting UFP Rd pulldown and DFP Rp pull-up resistors",
                        comp.refdes, cc_name, cc_net_name
                    ),
                    "use only a 5.1k Rd pulldown to GND (UFP) or Rp pull-up to power (DFP), not both",
                    Some(comp.refdes.as_str()),
                    Some(cc_pad),
                    Some(cc_net_name),
                );
            } else if has_valid_rd {
                cc_roles[cc_idx] = CcRole::UfpRd;
            } else if has_valid_rp {
                cc_roles[cc_idx] = CcRole::DfpRp;
            } else {
                let msg = if let Some((rc, val)) = wrong_rd {
                    format!(
                        "USB-C {} {} (net '{}') pulldown {} has value '{}' (expected 4.7k–5.6k, nominal 5.1k)",
                        comp.refdes, cc_name, cc_net_name, rc.refdes, val
                    )
                } else {
                    format!(
                        "USB-C {} {} (net '{}') lacks a 5.1k (4.7k–5.6k) pulldown resistor to GND",
                        comp.refdes, cc_name, cc_net_name
                    )
                };
                push_circuit_viol(
                    state,
                    rep,
                    false,
                    ViolationKind::CircuitUsbCcPulldown,
                    msg,
                    "add a dedicated 5.1k resistor from this CC pin to GND",
                    Some(comp.refdes.as_str()),
                    Some(cc_pad),
                    Some(cc_net_name),
                );
            }
        }
        if matches!(
            (cc_roles[0], cc_roles[1]),
            (CcRole::UfpRd, CcRole::DfpRp) | (CcRole::DfpRp, CcRole::UfpRd)
        ) {
            push_circuit_viol(
                state,
                rep,
                false,
                ViolationKind::CircuitUsbCcPulldown,
                format!(
                    "USB-C {} has mixed UFP/DFP CC termination (one CC pin pulled down to GND, the other pulled up to power)",
                    comp.refdes
                ),
                "terminate both CC1 and CC2 with matching 5.1k Rd pulldowns to GND (UFP) or matching Rp pull-ups (DFP)",
                Some(comp.refdes.as_str()),
                cc1_pad,
                net_cc1,
            );
        }
    }
}

fn find_resistor_between<'a>(
    state: &'a BoardState,
    pad_to_net: &PadNetMap<'_>,
    n1: &str,
    n2: &str,
) -> Option<&'a Component> {
    let net1 = state.nets.get(n1)?;
    for pr in &net1.pads {
        if let Some(rc) = state.components.get(&pr.refdes) {
            if is_resistor(rc) && other_two_pin_net(rc, n1, pad_to_net) == Some(n2) {
                return Some(rc);
            }
        }
    }
    None
}

// ---------------------------------------------------------------------------
// Rule 4: CircuitLedCurrentLimit & CircuitLedPolarity (Warning)
// ---------------------------------------------------------------------------

fn is_discrete_fet(c: &Component) -> bool {
    find_alias_ci(c, "VIN").is_none()
        && find_alias_ci(c, "VOUT").is_none()
        && find_alias_ci(c, "D").is_some()
        && find_alias_ci(c, "S").is_some()
}

fn net_directly_driven(state: &BoardState, net: &Net) -> bool {
    net.pads.iter().any(|pr| {
        state.resolve_pad(pr).is_some_and(|(c, pad, _)| {
            // Discrete MOSFETs (including DPAK/TO-252 packages) switch current passively across
            // D <-> S; do not treat their channel pads as active IC drivers blocking LED sink resistors.
            let is_fet_channel_pad = is_discrete_fet(c)
                && (find_alias_ci(c, "D").is_some_and(|ids| ids.iter().any(|id| id == &pad.id))
                    || find_alias_ci(c, "S").is_some_and(|ids| ids.iter().any(|id| id == &pad.id)));
            !is_fet_channel_pad
                && (is_active_ic(c)
                    || is_connector(c)
                    || matches!(
                        pad.pin_type,
                        tracera_core::PinType::Out
                            | tracera_core::PinType::Bidir
                            | tracera_core::PinType::PwrOut
                    ))
        })
    })
}

fn net_is_low_r_shorted_to_source(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    zero_ohm: &ZeroOhmGroups<'_>,
    net_name: &str,
    forbidden_other_net: &str,
) -> bool {
    let is_source_or_gnd = |other: &str| {
        BoardState::is_ground_net_name(other)
            || state
                .nets
                .get(other)
                .is_some_and(|on| is_power_rail_net(on) || net_directly_driven(state, on))
    };
    if let Some(root) = zero_ohm.root_of(net_name) {
        for &other_name in &zero_ohm.names {
            if other_name != net_name
                && other_name != forbidden_other_net
                && zero_ohm.root_of(other_name) == Some(root)
                && is_source_or_gnd(other_name)
            {
                return true;
            }
        }
    }
    if let Some(net) = state.nets.get(net_name) {
        for pr in &net.pads {
            let Some(rc) = state.components.get(&pr.refdes) else {
                continue;
            };
            if !is_resistor(rc) {
                continue;
            }
            if parse_resistance_ohms(&rc.value).is_some_and(|v| v < 10.0) {
                if let Some(other_r_net) = other_two_pin_net(rc, net_name, pad_to_net) {
                    if other_r_net != forbidden_other_net && is_source_or_gnd(other_r_net) {
                        return true;
                    }
                }
            }
        }
    }
    false
}

fn net_has_direct_series_resistor(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    zero_ohm: &ZeroOhmGroups<'_>,
    net_name: &str,
    forbidden_other_net: &str,
) -> bool {
    let Some(net) = state.nets.get(net_name) else {
        return false;
    };
    if BoardState::is_ground_net_name(net_name)
        || is_power_rail_net(net)
        || net_directly_driven(state, net)
        || net_is_low_r_shorted_to_source(state, pad_to_net, zero_ohm, net_name, forbidden_other_net)
    {
        return false;
    }
    for pr in &net.pads {
        let Some(rc) = state.components.get(&pr.refdes) else {
            continue;
        };
        if !is_resistor(rc) {
            continue;
        }
        // Require resistance >= 10 ohm (catches 0R, 1m = 1 mOhm, 1R shunt tricks)
        if parse_resistance_ohms(&rc.value).is_some_and(|v| v < 10.0) {
            continue;
        }
        if let Some(other_r_net) = other_two_pin_net(rc, net_name, pad_to_net) {
            if other_r_net != forbidden_other_net {
                return true;
            }
        }
    }
    false
}

fn net_has_series_resistor(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    zero_ohm: &ZeroOhmGroups<'_>,
    start_led_ref: &str,
    led_net_name: &str,
    other_led_net_name: &str,
) -> bool {
    // BFS through series LED strings (up to 8 hops) and single-hop low-side MOSFET sink resistors.
    let mut visited: Vec<&str> = Vec::new();
    let mut queue: Vec<(&str, u8)> = vec![(led_net_name, 0)];
    visited.push(led_net_name);
    let mut qi = 0usize;
    while qi < queue.len() {
        let (cur_net_name, depth) = queue[qi];
        qi += 1;
        let Some(net) = state.nets.get(cur_net_name) else {
            continue;
        };
        if BoardState::is_ground_net_name(cur_net_name)
            || is_power_rail_net(net)
            || net_directly_driven(state, net)
        {
            continue;
        }
        if net_has_direct_series_resistor(
            state,
            pad_to_net,
            zero_ohm,
            cur_net_name,
            other_led_net_name,
        ) {
            return true;
        }
        if depth >= 8 {
            continue;
        }
        for pr in &net.pads {
            if pr.refdes == start_led_ref {
                continue;
            }
            let Some(c) = state.components.get(&pr.refdes) else {
                continue;
            };
            // Traverse series LED strings (e.g. 12V -> LED1 -> LED2 -> R -> GND)
            if is_led(c) {
                if let Some(next_net) = other_two_pin_net(c, cur_net_name, pad_to_net) {
                    if next_net != other_led_net_name && !visited.contains(&next_net) {
                        visited.push(next_net);
                        queue.push((next_net, depth + 1));
                    }
                }
                continue;
            }
            // Single-hop low-side MOSFET sink resistor (D -> S or S -> D -> R_sink -> GND)
            if find_alias_ci(c, "VIN").is_none() && find_alias_ci(c, "VOUT").is_none() {
                let d_pads = find_alias_ci(c, "D");
                let s_pads = find_alias_ci(c, "S");
                if let (Some(dp), Some(sp)) = (d_pads, s_pads) {
                    let other_pads = if dp.iter().any(|id| id == &pr.pad_id) {
                        Some(sp)
                    } else if sp.iter().any(|id| id == &pr.pad_id) {
                        Some(dp)
                    } else {
                        None
                    };
                    if let Some(opads) = other_pads {
                        for opid in opads {
                            if let Some(fet_other_net) = pad_net(pad_to_net, &c.refdes, opid) {
                                if fet_other_net != cur_net_name
                                    && fet_other_net != other_led_net_name
                                    && net_has_direct_series_resistor(
                                        state,
                                        pad_to_net,
                                        zero_ohm,
                                        fet_other_net,
                                        cur_net_name,
                                    )
                                {
                                    return true;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    false
}

/// Resolve effective Thevenin `(voltage_mv, opt_series_ohms)` for one LED terminal (either direct
/// rail/GND or passive node fed solely through resistors to rails/GND). Returns `None` if driven
/// by an active IC/connector without known rail voltage or connected to another LED in series.
fn led_terminal_thevenin(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    led_ref: &str,
    net_name: &str,
    forbidden_other_net: &str,
) -> Option<(i64, Option<f64>)> {
    if BoardState::is_ground_net_name(net_name) {
        return Some((0, Some(0.0)));
    }
    let net = state.nets.get(net_name)?;
    if is_power_rail_net(net) || net_directly_driven(state, net) {
        return infer_net_voltage_mv(net).map(|mv| (mv, Some(0.0)));
    }
    // Skip series multi-LED strings for single-LED Thevenin voltage/current estimation
    for pr in &net.pads {
        if pr.refdes != led_ref {
            if let Some(c) = state.components.get(&pr.refdes) {
                if is_led(c) || is_discrete_fet(c) {
                    return None;
                }
            }
        }
    }
    let mut g_sum = 0.0f64;
    let mut vg_sum = 0.0f64;
    let mut uniform_mv: Option<i64> = None;
    let mut all_same_mv = true;
    let mut has_unparsed_r = false;
    let mut zero_r_mv: Option<i64> = None;
    let mut res_count = 0usize;
    for pr in &net.pads {
        let Some(rc) = state.components.get(&pr.refdes) else {
            continue;
        };
        if !is_resistor(rc) {
            continue;
        }
        let Some(other_net) = other_two_pin_net(rc, net_name, pad_to_net) else {
            continue;
        };
        if other_net == forbidden_other_net {
            continue;
        }
        let other_mv = if BoardState::is_ground_net_name(other_net) {
            Some(0)
        } else {
            state.nets.get(other_net).and_then(infer_net_voltage_mv)
        };
        let Some(omv) = other_mv else {
            // Connected to a non-rail/GPIO net of unknown voltage -> do not guess!
            return None;
        };
        res_count += 1;
        match uniform_mv {
            None => uniform_mv = Some(omv),
            Some(prev) if prev != omv => all_same_mv = false,
            _ => {}
        }
        if let Some(ohms) = parse_resistance_ohms(&rc.value) {
            if ohms <= 1e-6 {
                zero_r_mv = Some(omv);
            } else {
                let g = 1.0 / ohms;
                g_sum += g;
                vg_sum += (omv as f64) * g;
            }
        } else {
            has_unparsed_r = true;
        }
    }
    if res_count == 0 {
        return None;
    }
    if let Some(zmv) = zero_r_mv {
        return Some((zmv, Some(0.0)));
    }
    if !has_unparsed_r && g_sum > 0.0 {
        let v_th = (vg_sum / g_sum).round() as i64;
        let r_th = 1.0 / g_sum;
        return Some((v_th, Some(r_th)));
    }
    if all_same_mv {
        return uniform_mv.map(|mv| (mv, None));
    }
    None
}

fn net_connects_via_resistor_to_gnd(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    net_name: &str,
) -> bool {
    let Some(net) = state.nets.get(net_name) else {
        return false;
    };
    if BoardState::is_ground_net_name(net_name)
        || is_power_rail_net(net)
        || net_directly_driven(state, net)
    {
        return false;
    }
    let mut to_gnd = false;
    for pr in &net.pads {
        if let Some(rc) = state.components.get(&pr.refdes) {
            if is_resistor(rc) {
                if let Some(other) = other_two_pin_net(rc, net_name, pad_to_net) {
                    if BoardState::is_ground_net_name(other) {
                        to_gnd = true;
                    } else if state.nets.get(other).is_some_and(is_power_rail_net) {
                        return false;
                    }
                }
            }
        }
    }
    to_gnd
}

fn net_connects_via_resistor_to_pos_pwr(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    net_name: &str,
) -> bool {
    let Some(net) = state.nets.get(net_name) else {
        return false;
    };
    if BoardState::is_ground_net_name(net_name)
        || is_power_rail_net(net)
        || net_directly_driven(state, net)
    {
        return false;
    }
    let mut to_pwr = false;
    for pr in &net.pads {
        if let Some(rc) = state.components.get(&pr.refdes) {
            if is_resistor(rc) {
                if let Some(other) = other_two_pin_net(rc, net_name, pad_to_net) {
                    if BoardState::is_ground_net_name(other) || is_negative_rail_name(other) {
                        return false;
                    }
                    if state.nets.get(other).is_some_and(is_power_rail_net) {
                        to_pwr = true;
                    }
                }
            }
        }
    }
    to_pwr
}

#[inline(never)]
fn check_led_rules(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    zero_ohm: &ZeroOhmGroups<'_>,
    rep: &mut VerifyReport,
) {
    for comp in state.components.values() {
        if !is_led(comp) {
            continue;
        }
        let explicit_a = comp
            .pin_aliases
            .get("A")
            .and_then(|v| v.first())
            .map(String::as_str);
        let explicit_k = comp
            .pin_aliases
            .get("K")
            .and_then(|v| v.first())
            .map(String::as_str);

        let pad_a = explicit_a.or_else(|| comp.pads.first().map(|p| p.id.as_str()));
        let pad_k = explicit_k.or_else(|| comp.pads.get(1).map(|p| p.id.as_str()));
        let (Some(pa), Some(pk)) = (pad_a, pad_k) else {
            continue;
        };
        let (Some(na), Some(nk)) = (
            pad_net(pad_to_net, &comp.refdes, pa),
            pad_net(pad_to_net, &comp.refdes, pk),
        ) else {
            continue;
        };

        // 4a. CircuitLedCurrentLimit
        let has_r_a = net_has_series_resistor(state, pad_to_net, zero_ohm, &comp.refdes, na, nk);
        let has_r_k = net_has_series_resistor(state, pad_to_net, zero_ohm, &comp.refdes, nk, na);
        let th_a = led_terminal_thevenin(state, pad_to_net, &comp.refdes, na, nk);
        let th_k = led_terminal_thevenin(state, pad_to_net, &comp.refdes, nk, na);

        if !has_r_a && !has_r_k {
            push_circuit_viol(
                state,
                rep,
                false,
                ViolationKind::CircuitLedCurrentLimit,
                format!(
                    "LED {} ('{}' -> '{}') has no series current-limiting resistor",
                    comp.refdes, na, nk
                ),
                "insert a series current-limiting resistor (e.g. 330R–1k) on the anode or cathode",
                Some(comp.refdes.as_str()),
                Some(pa),
                Some(na),
            );
        } else if let (Some((va_mv, Some(ra))), Some((vk_mv, Some(rk)))) = (th_a, th_k) {
            // Check excessive forward current (> 60 mA, e.g. 24V -> 10R -> LED -> GND)
            let r_total = ra + rk;
            if va_mv > vk_mv && r_total > 0.0 {
                let v_diff_v = (va_mv - vk_mv) as f64 / 1000.0;
                let i_ma = ((v_diff_v - 1.8).max(0.0) / r_total) * 1000.0;
                if i_ma > 60.0 {
                    push_circuit_viol(
                        state,
                        rep,
                        false,
                        ViolationKind::CircuitLedCurrentLimit,
                        format!(
                            "LED {} forward current ~{:.0}mA ({:.1}V across {:.1} ohm) exceeds 60mA limit",
                            comp.refdes, i_ma, v_diff_v, r_total
                        ),
                        "increase the series current-limiting resistor to keep LED current <= 20mA",
                        Some(comp.refdes.as_str()),
                        Some(pa),
                        Some(na),
                    );
                }
            }
        }

        // 4b. CircuitLedPolarity — ONLY when explicit "A" and "K" pin_aliases exist!
        if explicit_a.is_some() && explicit_k.is_some() && na != nk {
            let a_is_gnd = BoardState::is_ground_net_name(na);
            let k_is_gnd = BoardState::is_ground_net_name(nk);
            let k_is_pwr = state.nets.get(nk).is_some_and(is_power_rail_net);
            let a_to_gnd = a_is_gnd || net_connects_via_resistor_to_gnd(state, pad_to_net, na);
            let k_to_pos_pwr = (k_is_pwr && !is_negative_rail_name(nk))
                || net_connects_via_resistor_to_pos_pwr(state, pad_to_net, nk);

            let va = th_a.map(|(mv, _)| mv);
            let vk = th_k.map(|(mv, _)| mv);

            let reversed = (a_is_gnd && !k_is_gnd && !is_negative_rail_name(nk))
                || (k_to_pos_pwr && a_to_gnd)
                || matches!((va, vk), (Some(a_mv), Some(k_mv)) if a_mv < k_mv);

            if reversed {
                push_circuit_viol(
                    state,
                    rep,
                    false,
                    ViolationKind::CircuitLedPolarity,
                    format!(
                        "LED {} appears reverse-biased (A on '{}', K on '{}')",
                        comp.refdes, na, nk
                    ),
                    "swap LED anode (A) and cathode (K) connections so current flows A -> K",
                    Some(comp.refdes.as_str()),
                    Some(pa),
                    Some(na),
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Rule 5: CircuitI2cPullup (Warning)
// ---------------------------------------------------------------------------

fn is_i2c_net_name(name: &str) -> bool {
    let up = name.to_ascii_uppercase();
    matches!(up.as_str(), "SDA" | "SCL")
        || up.ends_with("_SDA")
        || up.ends_with("_SCL")
        || up.starts_with("SDA_")
        || up.starts_with("SCL_")
        || up.contains("_SDA_")
        || up.contains("_SCL_")
}

#[inline(never)]
fn check_i2c_pullups(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    rep: &mut VerifyReport,
) {
    // Collect I2C nets by name plus jst_sh(4) pins that still carry explicit SDA/SCL aliases
    let mut i2c_nets: Vec<&str> = Vec::new();
    for net in state.nets.values() {
        if net.pads.len() >= 2 && is_i2c_net_name(&net.name) {
            i2c_nets.push(net.name.as_str());
        }
    }
    for comp in state.components.values() {
        if !comp
            .footprint_name
            .to_ascii_lowercase()
            .starts_with("jst_sh")
        {
            continue;
        }
        for alias in ["SDA", "SCL"] {
            if let Some(pad_ids) = comp.pin_aliases.get(alias) {
                for pid in pad_ids {
                    let overridden = comp
                        .pin_aliases
                        .iter()
                        .any(|(k, v)| k != "SDA" && k != "SCL" && v.contains(pid));
                    if overridden {
                        continue;
                    }
                    if let Some(net_name) = pad_net(pad_to_net, &comp.refdes, pid) {
                        if state
                            .nets
                            .get(net_name)
                            .is_some_and(|n| n.pads.len() >= 2)
                        {
                            i2c_nets.push(net_name);
                        }
                    }
                }
            }
        }
    }
    tracera_core::compact_sort(&mut i2c_nets);
    i2c_nets.dedup();

    for net_name in i2c_nets {
        let Some(net) = state.nets.get(net_name) else {
            continue;
        };
        let mut has_pullup = false;
        let mut pulldown_to_gnd: Option<(&str, &str)> = None;
        let mut active_ics: Vec<&str> = Vec::new();
        let mut has_ext_conn = false;
        let mut target_pr: Option<(&str, &str)> = None;

        for pr in &net.pads {
            let Some(comp) = state.components.get(&pr.refdes) else {
                continue;
            };
            if is_active_ic(comp) {
                if !active_ics.contains(&comp.refdes.as_str()) {
                    active_ics.push(comp.refdes.as_str());
                }
                target_pr.get_or_insert((pr.refdes.as_str(), pr.pad_id.as_str()));
            }
            if is_i2c_external_connector(comp) {
                has_ext_conn = true;
            }
            if is_resistor(comp) {
                if let Some(other_net_name) = other_two_pin_net(comp, net_name, pad_to_net) {
                    if state.nets.get(other_net_name).is_some_and(is_power_rail_net)
                        && parse_resistance_ohms(&comp.value)
                            .is_some_and(|ohms| (1_000.0..=20_000.0).contains(&ohms))
                    {
                        has_pullup = true;
                    }
                    if BoardState::is_ground_net_name(other_net_name)
                        && parse_resistance_ohms(&comp.value)
                            .is_none_or(|ohms| ohms <= 100_000.0)
                    {
                        pulldown_to_gnd.get_or_insert((comp.refdes.as_str(), other_net_name));
                    }
                }
            }
        }
        if let Some((r_ref, gnd_name)) = pulldown_to_gnd {
            push_circuit_viol(
                state,
                rep,
                false,
                ViolationKind::CircuitI2cPullup,
                format!(
                    "I2C net '{}' has resistor {} tied to GND ('{}') instead of a power rail (pulls I2C bus low)",
                    net_name, r_ref, gnd_name
                ),
                "reconnect the I2C pull-up resistor to the logic supply rail (e.g. 3V3), not GND",
                Some(r_ref),
                None,
                Some(net_name),
            );
            continue;
        }
        if has_pullup {
            continue;
        }
        // Per-net breakout exemption: <= 1 active IC on THIS net AND external connector on THIS net
        if active_ics.len() <= 1 && has_ext_conn {
            continue;
        }
        let (tr, tp) = target_pr.unwrap_or_else(|| {
            let first = &net.pads[0];
            (first.refdes.as_str(), first.pad_id.as_str())
        });
        push_circuit_viol(
            state,
            rep,
            false,
            ViolationKind::CircuitI2cPullup,
            format!(
                "I2C net '{}' is missing a pull-up resistor (1k–20k, typical 4.7k) to a power rail",
                net_name
            ),
            "add a 4.7k pull-up resistor from this I2C line to the logic supply rail (e.g. 3V3)",
            Some(tr),
            Some(tp),
            Some(net_name),
        );
    }
}

// ---------------------------------------------------------------------------
// Rule 6: CircuitXtalLoadCaps (Warning)
// ---------------------------------------------------------------------------

fn find_xtal_load_caps<'a>(
    state: &'a BoardState,
    pad_to_net: &PadNetMap<'_>,
    net_name: &str,
) -> Vec<(&'a Component, Option<f64>)> {
    let mut caps: Vec<(&'a Component, Option<f64>)> = Vec::new();
    let Some(net) = state.nets.get(net_name) else {
        return caps;
    };
    for pr in &net.pads {
        let Some(c) = state.components.get(&pr.refdes) else {
            continue;
        };
        if !is_capacitor(c) {
            continue;
        }
        if caps.iter().any(|(prev, _)| prev.refdes == c.refdes) {
            continue;
        }
        if let Some(other_net) = other_two_pin_net(c, net_name, pad_to_net) {
            if BoardState::is_ground_net_name(other_net) {
                let pf = parse_capacitance_pf(&c.value);
                caps.push((c, pf));
            }
        }
    }
    caps
}

#[inline(never)]
fn check_xtal_load_caps(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    rep: &mut VerifyReport,
) {
    const MIN_XTAL_PF: f64 = 2.0;
    const MAX_XTAL_PF: f64 = 68.0;
    for comp in state.components.values() {
        if !is_crystal(comp) {
            continue;
        }
        let copper_pads = comp.pads.iter().filter(|p| p.has_copper()).count();
        let x1_pad = resolve_single_alias(comp, "X1", "1");
        let x2_fallback = if copper_pads >= 4 { "3" } else { "2" };
        let x2_pad = resolve_single_alias(comp, "X2", x2_fallback);

        let mut cap_vals: [Option<(&str, f64, &str)>; 2] = [None, None];
        for (idx, (pin_lbl, pad_opt)) in [("X1", x1_pad), ("X2", x2_pad)].into_iter().enumerate() {
            let Some(pid) = pad_opt else {
                continue;
            };
            let Some(net_name) = pad_net(pad_to_net, &comp.refdes, pid) else {
                continue;
            };
            // Flag any capacitor tying X1/X2 to a power rail instead of GND
            if let Some(xnet) = state.nets.get(net_name) {
                let mut seen_pwr_caps: Vec<&str> = Vec::new();
                for pr in &xnet.pads {
                    let Some(c) = state.components.get(&pr.refdes) else {
                        continue;
                    };
                    if !is_capacitor(c) || seen_pwr_caps.contains(&c.refdes.as_str()) {
                        continue;
                    }
                    if let Some(other_net) = other_two_pin_net(c, net_name, pad_to_net) {
                        if !BoardState::is_ground_net_name(other_net)
                            && state.nets.get(other_net).is_some_and(is_power_rail_net)
                        {
                            seen_pwr_caps.push(c.refdes.as_str());
                            push_circuit_viol(
                                state,
                                rep,
                                false,
                                ViolationKind::CircuitXtalLoadCaps,
                                format!(
                                    "crystal {} {} capacitor {} is tied to power rail '{}' instead of GND",
                                    comp.refdes, pin_lbl, c.refdes, other_net
                                ),
                                "connect crystal load capacitors directly to GND, not a power rail",
                                Some(c.refdes.as_str()),
                                None,
                                Some(net_name),
                            );
                        }
                    }
                }
            }
            let caps = find_xtal_load_caps(state, pad_to_net, net_name);
            if caps.is_empty() {
                push_circuit_viol(
                    state,
                    rep,
                    false,
                    ViolationKind::CircuitXtalLoadCaps,
                    format!(
                        "crystal {} {} (net '{}') is missing a load capacitor (2–68 pF) to GND",
                        comp.refdes, pin_lbl, net_name
                    ),
                    "add a matched NP0/C0G load capacitor (typically 12pF–22pF) to GND",
                    Some(comp.refdes.as_str()),
                    Some(pid),
                    Some(net_name),
                );
                continue;
            }
            let mut total_pf = 0.0f64;
            let mut parsed_count = 0usize;
            let mut any_individual_bad = false;
            let mut first_ref: Option<&str> = None;
            for (cap, pf_opt) in &caps {
                if let Some(pf) = *pf_opt {
                    parsed_count += 1;
                    total_pf += pf;
                    first_ref.get_or_insert(cap.refdes.as_str());
                    if !(MIN_XTAL_PF..=MAX_XTAL_PF).contains(&pf) {
                        any_individual_bad = true;
                        push_circuit_viol(
                            state,
                            rep,
                            false,
                            ViolationKind::CircuitXtalLoadCaps,
                            format!(
                                "crystal {} {} load capacitor {} ('{}') is outside valid 2–68 pF range",
                                comp.refdes, pin_lbl, cap.refdes, cap.value
                            ),
                            "use a 2–68 pF C0G/NP0 crystal load capacitor matching the crystal CL spec",
                            Some(cap.refdes.as_str()),
                            None,
                            Some(net_name),
                        );
                    }
                } else {
                    any_individual_bad = true;
                    push_circuit_viol(
                        state,
                        rep,
                        false,
                        ViolationKind::CircuitXtalLoadCaps,
                        format!(
                            "crystal {} {} load capacitor {} has unparseable capacitance value '{}' (expected 2–68 pF)",
                            comp.refdes, pin_lbl, cap.refdes, cap.value
                        ),
                        "specify an explicit 2–68 pF C0G/NP0 capacitance value (e.g. \"18pF\" or \"22pF\")",
                        Some(cap.refdes.as_str()),
                        None,
                        Some(net_name),
                    );
                }
            }
            if parsed_count > 1 && !any_individual_bad && !(MIN_XTAL_PF..=MAX_XTAL_PF).contains(&total_pf) {
                push_circuit_viol(
                    state,
                    rep,
                    false,
                    ViolationKind::CircuitXtalLoadCaps,
                    format!(
                        "crystal {} {} total parallel load capacitance {:.2}pF across {} capacitors is outside valid 2–68 pF range",
                        comp.refdes, pin_lbl, total_pf, parsed_count
                    ),
                    "keep total load capacitance on each crystal pin within 2–68 pF",
                    Some(comp.refdes.as_str()),
                    Some(pid),
                    Some(net_name),
                );
            } else if parsed_count > 0 && !any_individual_bad {
                if let Some(r) = first_ref {
                    cap_vals[idx] = Some((r, total_pf, net_name));
                }
            }
        }

        if let (Some((r1, pf1, n1)), Some((r2, pf2, _))) = (cap_vals[0], cap_vals[1]) {
            let tol = (pf1.max(pf2) * 0.01).max(0.05);
            if (pf1 - pf2).abs() > tol {
                push_circuit_viol(
                    state,
                    rep,
                    false,
                    ViolationKind::CircuitXtalLoadCaps,
                    format!(
                        "crystal {} has mismatched load capacitors: {} ({:.2}pF) vs {} ({:.2}pF)",
                        comp.refdes, r1, pf1, r2, pf2
                    ),
                    "use equal-value NP0/C0G load capacitors on X1 and X2",
                    Some(comp.refdes.as_str()),
                    x1_pad,
                    Some(n1),
                );
            }
        }

        // Verify 4-pad crystal shield/case pads ("2", "4") are grounded
        if copper_pads >= 4 {
            for sp in ["2", "4"] {
                if Some(sp) == x1_pad || Some(sp) == x2_pad {
                    continue;
                }
                if !comp.pads.iter().any(|p| p.id == sp && p.has_copper()) {
                    continue;
                }
                let sp_net = pad_net(pad_to_net, &comp.refdes, sp);
                if !sp_net.is_some_and(BoardState::is_ground_net_name) {
                    push_circuit_viol(
                        state,
                        rep,
                        false,
                        ViolationKind::CircuitXtalLoadCaps,
                        format!(
                            "4-pad crystal {} shield pad {} is not connected to GND",
                            comp.refdes, sp
                        ),
                        "connect crystal case/shield pads 2 and 4 directly to GND",
                        Some(comp.refdes.as_str()),
                        Some(sp),
                        sp_net,
                    );
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Rule 7: CircuitVoltageDerating (Warning)
// ---------------------------------------------------------------------------

fn infer_net_voltage_mv(net: &Net) -> Option<i64> {
    if let Some(mv) = net.class.voltage_mv {
        if mv > 0 {
            return Some(mv);
        }
    }
    canonical_rail_voltage_mv(&net.name, net.class.voltage_mv)
}

fn infer_component_abs_max_mv(val_up: &str, mpn_up: &str) -> Option<(i64, bool)> {
    let has = |k: &str| val_up.contains(k) || mpn_up.contains(k);
    // Low-voltage & linear LDO regulators -> (abs_max_mv, is_regulator)
    if has("AMS1117") || has("LM1117") {
        return Some((15_000, true));
    }
    if has("AP2112") || has("RT9013") {
        return Some((6_000, true));
    }
    if has("ME6211") || has("XC6206") || has("MCP1700") {
        return Some((6_500, true));
    }
    // Common 3.3V MCUs -> (abs_max_mv, is_regulator=false)
    if has("ESP32") || has("RP2040") {
        return Some((3_600, false));
    }
    if has("ATSAM") {
        return Some((3_800, false));
    }
    if has("NRF52") {
        return Some((3_900, false));
    }
    if has("STM32") {
        return Some((4_000, false));
    }
    None
}

#[inline(never)]
fn check_voltage_derating(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    rep: &mut VerifyReport,
) {
    for comp in state.components.values() {
        // Honor explicit comp.voltage_rating_mv on ANY component; apply conservative abs-max
        // inference on known 3.3V MCUs & LDOs; parse voltage tokens ONLY on passives!
        let val_up = comp.value.to_ascii_uppercase();
        let mpn_up = comp
            .mpn
            .as_deref()
            .unwrap_or("")
            .to_ascii_uppercase();
        let inferred = infer_component_abs_max_mv(&val_up, &mpn_up);
        let is_inferred_reg = inferred.is_some_and(|(_, is_reg)| is_reg);
        let is_inferred_mcu = inferred.is_some_and(|(_, is_reg)| !is_reg);
        let is_regulator = is_inferred_reg
            || ((find_alias_ci(comp, "VIN").is_some() || find_alias_ci(comp, "IN").is_some())
                && (find_alias_ci(comp, "VOUT").is_some() || find_alias_ci(comp, "OUT").is_some()));

        let rating_mv = comp
            .voltage_rating_mv
            .or_else(|| inferred.map(|(mv, _)| mv))
            .or_else(|| {
                if is_passive(comp) {
                    parse_passive_voltage_rating_mv(&comp.value)
                } else {
                    None
                }
            });
        let Some(rating_mv) = rating_mv.filter(|&v| v > 0) else {
            continue;
        };

        // Find applied voltage across component (for 2-pin passives with both terminals known, use |V1-V2|).
        let mut known_pads: Vec<(i64, &str, &str)> = Vec::new();
        for pad in &comp.pads {
            if !pad.has_copper() {
                continue;
            }
            if let Some(net_name) = pad_net(pad_to_net, &comp.refdes, &pad.id) {
                if let Some(net) = state.nets.get(net_name) {
                    if let Some(mv) = infer_net_voltage_mv(net) {
                        // Exempt dedicated 5V USB VBUS sense pins on 3.3V MCUs
                        if is_inferred_mcu
                            && mv == 5_000
                            && find_alias_ci(comp, "VBUS")
                                .is_some_and(|ids| ids.iter().any(|id| id == &pad.id))
                        {
                            continue;
                        }
                        known_pads.push((mv, pad.id.as_str(), net_name));
                    }
                }
            }
        }
        if known_pads.is_empty() {
            continue;
        }
        let copper_count = comp.pads.iter().filter(|p| p.has_copper()).count();
        let (applied_mv, off_pad, off_net) = if is_passive(comp)
            && copper_count == 2
            && known_pads.len() == 2
        {
            let diff = (known_pads[0].0 - known_pads[1].0).abs();
            let hi = if known_pads[0].0.abs() >= known_pads[1].0.abs() {
                known_pads[0]
            } else {
                known_pads[1]
            };
            (diff, hi.1, hi.2)
        } else {
            let hi = known_pads
                .iter()
                .copied()
                .max_by_key(|&(mv, _, _)| mv.abs())
                .unwrap();
            (hi.0.abs(), hi.1, hi.2)
        };
        if applied_mv <= 0 {
            continue;
        }

        // Apply 1.5x derating on CAP_*, 1.0x on diodes/TVS/ICs/other passives (pure integer math)
        let is_cap = is_capacitor(comp);
        let violated = if is_cap {
            (rating_mv as i128) * 2 < (applied_mv as i128) * 3
        } else {
            rating_mv < applied_mv
        };
        if violated {
            let req_mv = if is_cap {
                (applied_mv * 3 + 1) / 2
            } else {
                applied_mv
            };
            let msg = if is_cap {
                format!(
                    "capacitor {} rated {:.1}V on '{}' ({:.1}V) fails 1.5x voltage derating (recommend >= {:.1}V)",
                    comp.refdes,
                    rating_mv as f64 / 1000.0,
                    off_net,
                    applied_mv as f64 / 1000.0,
                    req_mv as f64 / 1000.0,
                )
            } else {
                format!(
                    "{} rated {:.1}V is exceeded by net '{}' ({:.1}V)",
                    comp.refdes,
                    rating_mv as f64 / 1000.0,
                    off_net,
                    applied_mv as f64 / 1000.0,
                )
            };
            let hard_err = is_regulator || is_inferred_mcu || is_active_ic(comp);
            let hint = if is_regulator {
                "regulator abs-max VIN exceeded — step high-voltage rails (e.g. 24V) down to 5V with a buck converter first"
            } else if hard_err {
                "IC abs-max voltage exceeded — supply from a regulated rail within component voltage rating"
            } else {
                "select a higher voltage-rated component (1.5x margin for ceramic capacitors)"
            };
            push_circuit_viol(
                state,
                rep,
                hard_err,
                ViolationKind::CircuitVoltageDerating,
                msg,
                hint,
                Some(comp.refdes.as_str()),
                Some(off_pad),
                Some(off_net),
            );
        }
    }
}

#[inline(never)]
fn check_connector_current(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    rep: &mut VerifyReport,
) {
    for comp in state.components.values() {
        let fp_low = comp.footprint_name.to_ascii_lowercase();
        let max_ma: i64 = if fp_low.starts_with("jst_sh") || fp_low.contains("jst-sh") {
            1_000
        } else if fp_low.starts_with("jst_ph") || fp_low.contains("jst-ph") {
            2_000
        } else {
            continue;
        };
        for pad in &comp.pads {
            if !pad.has_copper() {
                continue;
            }
            let Some(net_name) = pad_net(pad_to_net, &comp.refdes, &pad.id) else {
                continue;
            };
            let Some(net) = state.nets.get(net_name) else {
                continue;
            };
            if let Some(cur_ma) = net.class.current_ma {
                if cur_ma > max_ma {
                    push_circuit_viol(
                        state,
                        rep,
                        true,
                        ViolationKind::CircuitVoltageDerating,
                        format!(
                            "connector {} ({}) rated {:.1}A max is exceeded by net '{}' ({:.1}A)",
                            comp.refdes,
                            comp.footprint_name,
                            max_ma as f64 / 1000.0,
                            net_name,
                            cur_ma as f64 / 1000.0,
                        ),
                        "replace fine-pitch JST connector with screw_terminal() for high-current (>1A/2A) power or LED loads",
                        Some(comp.refdes.as_str()),
                        Some(pad.id.as_str()),
                        Some(net_name),
                    );
                    break;
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Rule 8: CircuitIcDecouplingPresence (Warning)
// ---------------------------------------------------------------------------

#[inline(never)]
fn check_ic_decoupling_presence(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    rep: &mut VerifyReport,
) {
    // Precompute every power rail that has at least one CAP_* bridging rail <-> GND
    let mut decoupled_rails: Vec<&str> = Vec::new();
    for comp in state.components.values() {
        if !is_capacitor(comp) {
            continue;
        }
        let mut pwr_net: Option<&str> = None;
        let mut has_gnd = false;
        for pad in &comp.pads {
            if !pad.has_copper() {
                continue;
            }
            if let Some(net_name) = pad_net(pad_to_net, &comp.refdes, &pad.id) {
                if BoardState::is_ground_net_name(net_name) {
                    has_gnd = true;
                } else if state.nets.get(net_name).is_some_and(is_power_rail_net) {
                    pwr_net = Some(net_name);
                }
            }
        }
        if has_gnd {
            if let Some(rail) = pwr_net {
                decoupled_rails.push(rail);
            }
        }
    }
    tracera_core::compact_sort(&mut decoupled_rails);
    decoupled_rails.dedup();

    for comp in state.components.values() {
        if !is_active_ic(comp) {
            continue;
        }
        let mut ic_rails: Vec<(&str, &str)> = Vec::new();
        for pad in &comp.pads {
            if !pad.has_copper() {
                continue;
            }
            if let Some(net_name) = pad_net(pad_to_net, &comp.refdes, &pad.id) {
                if state.nets.get(net_name).is_some_and(is_power_rail_net) {
                    let mut found = false;
                    let mut ins = ic_rails.len();
                    for (i, &(k, _)) in ic_rails.iter().enumerate() {
                        if k == net_name {
                            found = true;
                            break;
                        }
                        if k > net_name {
                            ins = i;
                            break;
                        }
                    }
                    if !found {
                        ic_rails.insert(ins, (net_name, pad.id.as_str()));
                    }
                }
            }
        }
        for (rail, pad_id) in ic_rails {
            if decoupled_rails.binary_search(&rail).is_err() {
                push_circuit_viol(
                    state,
                    rep,
                    false,
                    ViolationKind::CircuitIcDecouplingPresence,
                    format!(
                        "IC {} power rail '{}' has no decoupling capacitor to GND",
                        comp.refdes, rail
                    ),
                    "add a decoupling capacitor (e.g. 100nF) bridging this power rail to GND",
                    Some(comp.refdes.as_str()),
                    Some(pad_id),
                    Some(rail),
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Rule 9: CircuitSwitchRailShort (Warning)
// ---------------------------------------------------------------------------

#[inline(never)]
fn check_switch_rail_short(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    rep: &mut VerifyReport,
) {
    for comp in state.components.values() {
        if !is_tact_switch(comp) {
            continue;
        }
        let mut pwr_hit: Option<(&str, &str)> = None;
        let mut gnd_hit: Option<&str> = None;
        for pad in &comp.pads {
            if !pad.has_copper() {
                continue;
            }
            if let Some(net_name) = pad_net(pad_to_net, &comp.refdes, &pad.id) {
                if BoardState::is_ground_net_name(net_name) {
                    gnd_hit.get_or_insert(net_name);
                } else if state.nets.get(net_name).is_some_and(is_power_rail_net) {
                    pwr_hit.get_or_insert((pad.id.as_str(), net_name));
                }
            }
        }
        if let (Some((pwr_pad, pwr_net)), Some(gnd_net)) = (pwr_hit, gnd_hit) {
            push_circuit_viol(
                state,
                rep,
                false,
                ViolationKind::CircuitSwitchRailShort,
                format!(
                    "tactile switch {} directly bridges power rail '{}' to '{}' with no series resistor",
                    comp.refdes, pwr_net, gnd_net
                ),
                "add a pull-up/pull-down resistor so pressing the switch does not short power to GND",
                Some(comp.refdes.as_str()),
                Some(pwr_pad),
                Some(pwr_net),
            );
        }
    }
}

#[inline(never)]
fn check_diode_and_mosfet_rail_shorts(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    rep: &mut VerifyReport,
) {
    const TVS_PREFIXES: &[&str] = &[
        "SMAJ", "SMBJ", "SMCJ", "SMDJ", "SMF", "P4SMA", "P6SMB", "PESD", "PRTR", "TPD", "USBLC",
        "TVS", "ESD",
    ];
    for comp in state.components.values() {
        // 1. Unidirectional diode forward-biased across power rail -> GND OR V(A) > V(K) + 1V across two positive rails
        if is_diode(comp) && !is_led(comp) {
            let val_up = comp.value.to_ascii_uppercase();
            let mpn_up = comp.mpn.as_deref().unwrap_or("").to_ascii_uppercase();
            let is_bidir_tvs = |s: &str| {
                TVS_PREFIXES.iter().any(|p| s.contains(p))
                    && (s.ends_with("CA")
                        || s.contains("CA ")
                        || s.contains("CA_")
                        || s.contains("CA-")
                        || s.contains("BIDIR"))
            };
            let is_bidir = is_bidir_tvs(&val_up) || is_bidir_tvs(&mpn_up);
            if !is_bidir {
                let pa = find_alias_ci(comp, "A")
                    .or_else(|| find_alias_ci(comp, "ANODE"))
                    .and_then(|v| v.first())
                    .map(String::as_str);
                let pk = find_alias_ci(comp, "K")
                    .or_else(|| find_alias_ci(comp, "CATHODE"))
                    .and_then(|v| v.first())
                    .map(String::as_str);
                if let (Some(pa), Some(pk)) = (pa, pk) {
                    if let (Some(na), Some(nk)) = (
                        pad_net(pad_to_net, &comp.refdes, pa),
                        pad_net(pad_to_net, &comp.refdes, pk),
                    ) {
                        let a_is_pos_pwr = !BoardState::is_ground_net_name(na)
                            && !is_negative_rail_name(na)
                            && state.nets.get(na).is_some_and(is_power_rail_net);
                        let k_is_gnd = BoardState::is_ground_net_name(nk);
                        let va = state.nets.get(na).and_then(infer_net_voltage_mv);
                        let vk = state.nets.get(nk).and_then(infer_net_voltage_mv);
                        let pos_to_pos_short = matches!(
                            (va, vk),
                            (Some(a_mv), Some(k_mv)) if a_mv > 0 && k_mv > 0 && a_mv > k_mv + 1_000
                        );
                        if (a_is_pos_pwr && k_is_gnd) || pos_to_pos_short {
                            push_circuit_viol(
                                state,
                                rep,
                                true,
                                ViolationKind::CircuitPowerDomainShort,
                                format!(
                                    "diode {} is forward-biased directly across power rail '{}' (A) to '{}' (K) — dead short",
                                    comp.refdes, na, nk
                                ),
                                "flip diode polarity or separate incompatible power rails",
                                Some(comp.refdes.as_str()),
                                Some(pa),
                                Some(na),
                            );
                        }
                    }
                }
            }
            continue;
        }

        // 2. Any single-FET part with D+S aliases (SOT-23, SOT-223, DPAK, SOIC-8, DFN5x6, etc.)
        //    bridging distinct power rails (|V_D - V_S| > 0) or power rail <-> GND across D <-> S
        //    (exclude voltage regulators carrying VIN/VOUT aliases!)
        if find_alias_ci(comp, "VIN").is_none() && find_alias_ci(comp, "VOUT").is_none() {
            if let (Some(d_pads), Some(s_pads)) =
                (find_alias_ci(comp, "D"), find_alias_ci(comp, "S"))
            {
                'fet_pair: for pd in d_pads {
                    let Some(nd) = pad_net(pad_to_net, &comp.refdes, pd) else {
                        continue;
                    };
                    for ps in s_pads {
                        let Some(ns) = pad_net(pad_to_net, &comp.refdes, ps) else {
                            continue;
                        };
                        if nd == ns {
                            continue;
                        }
                        let is_supply_rail = |net_name: &str| -> bool {
                            if BoardState::is_ground_net_name(net_name) {
                                return false;
                            }
                            let Some(net) = state.nets.get(net_name) else {
                                return false;
                            };
                            if is_power_rail_net(net) {
                                return true;
                            }
                            // Also treat a net driven by a regulator VOUT/OUT or PwrOut pin as a supply rail.
                            net.pads.iter().any(|pr| {
                                state.resolve_pad(pr).is_some_and(|(c, pad, _)| {
                                    if pad.pin_type == tracera_core::PinType::PwrOut {
                                        return true;
                                    }
                                    if c.mount_type == MountType::Mech
                                        || is_passive(c)
                                        || is_connector(c)
                                    {
                                        return false;
                                    }
                                    let has_in = find_alias_ci(c, "VIN").is_some()
                                        || find_alias_ci(c, "IN").is_some();
                                    if !has_in {
                                        return false;
                                    }
                                    let is_out_pad = find_alias_ci(c, "VOUT")
                                        .is_some_and(|ids| ids.iter().any(|id| id == &pad.id))
                                        || find_alias_ci(c, "OUT")
                                            .is_some_and(|ids| ids.iter().any(|id| id == &pad.id));
                                    is_out_pad
                                })
                            })
                        };
                        let d_pwr = is_supply_rail(nd);
                        let s_pwr = is_supply_rail(ns);
                        let d_gnd = BoardState::is_ground_net_name(nd);
                        let s_gnd = BoardState::is_ground_net_name(ns);
                        let vd = if d_pwr || d_gnd {
                            state.nets.get(nd).and_then(infer_net_voltage_mv)
                        } else {
                            None
                        };
                        let vs = if s_pwr || s_gnd {
                            state.nets.get(ns).and_then(infer_net_voltage_mv)
                        } else {
                            None
                        };
                        let rail_diff = d_pwr
                            && s_pwr
                            && matches!(
                                (vd, vs),
                                (Some(a), Some(b)) if (a - b).abs() > 0
                            );
                        if (d_pwr && s_gnd) || (s_pwr && d_gnd) || rail_diff {
                            let (pwr_pad, pwr_net, other_net) = if d_pwr || vd.unwrap_or(0).abs() >= vs.unwrap_or(0).abs() {
                                (pd.as_str(), nd, ns)
                            } else {
                                (ps.as_str(), ns, nd)
                            };
                            push_circuit_viol(
                                state,
                                rep,
                                true,
                                ViolationKind::CircuitPowerDomainShort,
                                format!(
                                    "MOSFET {} directly shorts power rail '{}' to '{}' across D-S",
                                    comp.refdes, pwr_net, other_net
                                ),
                                "wire reverse-polarity P-FET in series (fuse -> D, S -> protected rail) or connect a load between the supply rail and D",
                                Some(comp.refdes.as_str()),
                                Some(pwr_pad),
                                Some(pwr_net),
                            );
                            break 'fet_pair;
                        }
                    }
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Rule 10: CircuitRegulatorBypass (Error)
// ---------------------------------------------------------------------------

fn find_alias_ci<'a>(comp: &'a Component, target_upper: &str) -> Option<&'a [String]> {
    comp.pin_aliases
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case(target_upper))
        .map(|(_, v)| v.as_slice())
}

#[inline(never)]
fn check_regulator_bypass(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    zero_ohm: &ZeroOhmGroups<'_>,
    rep: &mut VerifyReport,
) {
    for comp in state.components.values() {
        if comp.mount_type == MountType::Mech || is_passive(comp) || is_connector(comp) {
            continue;
        }
        let vin_pads = find_alias_ci(comp, "VIN").or_else(|| find_alias_ci(comp, "IN"));
        let vout_pads = find_alias_ci(comp, "VOUT").or_else(|| find_alias_ci(comp, "OUT"));
        let (Some(vin_pads), Some(vout_pads)) = (vin_pads, vout_pads) else {
            continue;
        };
        'pair: for vp in vin_pads {
            let Some(n_in) = pad_net(pad_to_net, &comp.refdes, vp) else {
                continue;
            };
            for op in vout_pads {
                let Some(n_out) = pad_net(pad_to_net, &comp.refdes, op) else {
                    continue;
                };
                if zero_ohm.same(n_in, n_out) {
                    push_circuit_viol(
                        state,
                        rep,
                        true,
                        ViolationKind::CircuitRegulatorBypass,
                        format!(
                            "regulator {} shorts VIN (pad {}, '{}') and VOUT (pad {}, '{}')",
                            comp.refdes, vp, n_in, op, n_out
                        ),
                        "connect regulator VIN and VOUT to separate input and output supply nets",
                        Some(comp.refdes.as_str()),
                        Some(vp.as_str()),
                        Some(n_in),
                    );
                    break 'pair;
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Rule 11: CircuitLcscConflict (Rule A: duplicate-code mismatch Error;
//          Rule B: compact known JLCPCB basic part sanity check)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
enum KnownLcscKind {
    Res(f64),      // nominal Ohms
    Cap(f64, i64), // nominal pF, rated voltage mV
    Diode(i64),    // rated voltage mV
    Led,
    Conn,
    Ic,
}

#[derive(Clone, Copy)]
struct KnownLcscEntry {
    code: &'static str,
    pkg: &'static str,
    kind: KnownLcscKind,
    desc: &'static str,
}

#[inline(never)]
fn lookup_known_lcsc(code: &str) -> Option<&'static KnownLcscEntry> {
    use KnownLcscKind::*;
    const TABLE: &[KnownLcscEntry] = &[
        // 0402 Resistors (JLCPCB Basic)
        KnownLcscEntry { code: "C17168", pkg: "0402", kind: Res(0.0), desc: "0R 0402" },
        KnownLcscEntry { code: "C25077", pkg: "0402", kind: Res(10.0), desc: "10R 0402" },
        KnownLcscEntry { code: "C25092", pkg: "0402", kind: Res(22.0), desc: "22R 0402" },
        KnownLcscEntry { code: "C25105", pkg: "0402", kind: Res(33.0), desc: "33R 0402" },
        KnownLcscEntry { code: "C25118", pkg: "0402", kind: Res(47.0), desc: "47R 0402" },
        KnownLcscEntry { code: "C25076", pkg: "0402", kind: Res(100.0), desc: "100R 0402" },
        KnownLcscEntry { code: "C25091", pkg: "0402", kind: Res(220.0), desc: "220R 0402" },
        KnownLcscEntry { code: "C25104", pkg: "0402", kind: Res(330.0), desc: "330R 0402" },
        KnownLcscEntry { code: "C25117", pkg: "0402", kind: Res(470.0), desc: "470R 0402" },
        KnownLcscEntry { code: "C11702", pkg: "0402", kind: Res(1_000.0), desc: "1k 0402" },
        KnownLcscEntry { code: "C25879", pkg: "0402", kind: Res(2_200.0), desc: "2.2k 0402" },
        KnownLcscEntry { code: "C25890", pkg: "0402", kind: Res(3_300.0), desc: "3.3k 0402" },
        KnownLcscEntry { code: "C25900", pkg: "0402", kind: Res(4_700.0), desc: "4.7k 0402" },
        KnownLcscEntry { code: "C25905", pkg: "0402", kind: Res(5_100.0), desc: "5.1k 0402" },
        KnownLcscEntry { code: "C25744", pkg: "0402", kind: Res(10_000.0), desc: "10k 0402" },
        KnownLcscEntry { code: "C25792", pkg: "0402", kind: Res(47_000.0), desc: "47k 0402" },
        KnownLcscEntry { code: "C25741", pkg: "0402", kind: Res(100_000.0), desc: "100k 0402" },
        KnownLcscEntry { code: "C26083", pkg: "0402", kind: Res(1_000_000.0), desc: "1M 0402" },
        // 0603 Resistors (JLCPCB Basic)
        KnownLcscEntry { code: "C21189", pkg: "0603", kind: Res(0.0), desc: "0R 0603" },
        KnownLcscEntry { code: "C22859", pkg: "0603", kind: Res(10.0), desc: "10R 0603" },
        KnownLcscEntry { code: "C23345", pkg: "0603", kind: Res(22.0), desc: "22R 0603" },
        KnownLcscEntry { code: "C22966", pkg: "0603", kind: Res(27.0), desc: "27R 0603" },
        KnownLcscEntry { code: "C23140", pkg: "0603", kind: Res(33.0), desc: "33R 0603" },
        KnownLcscEntry { code: "C23182", pkg: "0603", kind: Res(47.0), desc: "47R 0603" },
        KnownLcscEntry { code: "C23193", pkg: "0603", kind: Res(51.0), desc: "51R 0603" },
        KnownLcscEntry { code: "C22775", pkg: "0603", kind: Res(100.0), desc: "100R 0603" },
        KnownLcscEntry { code: "C22808", pkg: "0603", kind: Res(150.0), desc: "150R 0603" },
        KnownLcscEntry { code: "C22962", pkg: "0603", kind: Res(220.0), desc: "220R 0603" },
        KnownLcscEntry { code: "C23138", pkg: "0603", kind: Res(330.0), desc: "330R 0603" },
        KnownLcscEntry { code: "C23179", pkg: "0603", kind: Res(470.0), desc: "470R 0603" },
        KnownLcscEntry { code: "C23231", pkg: "0603", kind: Res(680.0), desc: "680R 0603" },
        KnownLcscEntry { code: "C21190", pkg: "0603", kind: Res(1_000.0), desc: "1k 0603" },
        KnownLcscEntry { code: "C22843", pkg: "0603", kind: Res(1_500.0), desc: "1.5k 0603" },
        KnownLcscEntry { code: "C22975", pkg: "0603", kind: Res(2_000.0), desc: "2k 0603" },
        KnownLcscEntry { code: "C4190", pkg: "0603", kind: Res(2_200.0), desc: "2.2k 0603" },
        KnownLcscEntry { code: "C22978", pkg: "0603", kind: Res(3_300.0), desc: "3.3k 0603" },
        KnownLcscEntry { code: "C23162", pkg: "0603", kind: Res(4_700.0), desc: "4.7k 0603" },
        KnownLcscEntry { code: "C23186", pkg: "0603", kind: Res(5_100.0), desc: "5.1k 0603" },
        KnownLcscEntry { code: "C25804", pkg: "0603", kind: Res(10_000.0), desc: "10k 0603" },
        KnownLcscEntry { code: "C22809", pkg: "0603", kind: Res(15_000.0), desc: "15k 0603" },
        KnownLcscEntry { code: "C4184", pkg: "0603", kind: Res(20_000.0), desc: "20k 0603" },
        KnownLcscEntry { code: "C31850", pkg: "0603", kind: Res(22_000.0), desc: "22k 0603" },
        KnownLcscEntry { code: "C4216", pkg: "0603", kind: Res(33_000.0), desc: "33k 0603" },
        KnownLcscEntry { code: "C25819", pkg: "0603", kind: Res(47_000.0), desc: "47k 0603" },
        KnownLcscEntry { code: "C25803", pkg: "0603", kind: Res(100_000.0), desc: "100k 0603" },
        KnownLcscEntry { code: "C22961", pkg: "0603", kind: Res(220_000.0), desc: "220k 0603" },
        KnownLcscEntry { code: "C23178", pkg: "0603", kind: Res(470_000.0), desc: "470k 0603" },
        KnownLcscEntry { code: "C22935", pkg: "0603", kind: Res(1_000_000.0), desc: "1M 0603" },
        // 0805 Resistors (JLCPCB Basic)
        KnownLcscEntry { code: "C17477", pkg: "0805", kind: Res(0.0), desc: "0R 0805" },
        KnownLcscEntry { code: "C17415", pkg: "0805", kind: Res(10.0), desc: "10R 0805" },
        KnownLcscEntry { code: "C17408", pkg: "0805", kind: Res(100.0), desc: "100R 0805" },
        KnownLcscEntry { code: "C17557", pkg: "0805", kind: Res(220.0), desc: "220R 0805" },
        KnownLcscEntry { code: "C17630", pkg: "0805", kind: Res(330.0), desc: "330R 0805" },
        KnownLcscEntry { code: "C17710", pkg: "0805", kind: Res(470.0), desc: "470R 0805" },
        KnownLcscEntry { code: "C17513", pkg: "0805", kind: Res(1_000.0), desc: "1k 0805" },
        KnownLcscEntry { code: "C17520", pkg: "0805", kind: Res(2_200.0), desc: "2.2k 0805" },
        KnownLcscEntry { code: "C17673", pkg: "0805", kind: Res(4_700.0), desc: "4.7k 0805" },
        KnownLcscEntry { code: "C27834", pkg: "0805", kind: Res(5_100.0), desc: "5.1k 0805" },
        KnownLcscEntry { code: "C17414", pkg: "0805", kind: Res(10_000.0), desc: "10k 0805" },
        KnownLcscEntry { code: "C17713", pkg: "0805", kind: Res(47_000.0), desc: "47k 0805" },
        KnownLcscEntry { code: "C149504", pkg: "0805", kind: Res(100_000.0), desc: "100k 0805" },
        KnownLcscEntry { code: "C17514", pkg: "0805", kind: Res(1_000_000.0), desc: "1M 0805" },
        // 0402 Capacitors
        KnownLcscEntry { code: "C32949", pkg: "0402", kind: Cap(10.0, 50_000), desc: "10pF 50V 0402" },
        KnownLcscEntry { code: "C1552", pkg: "0402", kind: Cap(18.0, 50_000), desc: "18pF 50V 0402" },
        KnownLcscEntry { code: "C1555", pkg: "0402", kind: Cap(22.0, 50_000), desc: "22pF 50V 0402" },
        KnownLcscEntry { code: "C1546", pkg: "0402", kind: Cap(100.0, 50_000), desc: "100pF 50V 0402" },
        KnownLcscEntry { code: "C1523", pkg: "0402", kind: Cap(1_000.0, 50_000), desc: "1nF 50V 0402" },
        KnownLcscEntry { code: "C15195", pkg: "0402", kind: Cap(10_000.0, 50_000), desc: "10nF 50V 0402" },
        KnownLcscEntry { code: "C1525", pkg: "0402", kind: Cap(100_000.0, 16_000), desc: "100nF 16V 0402" },
        KnownLcscEntry { code: "C52923", pkg: "0402", kind: Cap(1_000_000.0, 25_000), desc: "1uF 25V 0402" },
        KnownLcscEntry { code: "C12530", pkg: "0402", kind: Cap(2_200_000.0, 10_000), desc: "2.2uF 10V 0402" },
        KnownLcscEntry { code: "C23733", pkg: "0402", kind: Cap(4_700_000.0, 10_000), desc: "4.7uF 10V 0402" },
        KnownLcscEntry { code: "C15525", pkg: "0402", kind: Cap(10_000_000.0, 6_300), desc: "10uF 6.3V 0402" },
        // 0603 Capacitors
        KnownLcscEntry { code: "C1644", pkg: "0603", kind: Cap(10.0, 50_000), desc: "10pF 50V 0603" },
        KnownLcscEntry { code: "C1647", pkg: "0603", kind: Cap(18.0, 50_000), desc: "18pF 50V 0603" },
        KnownLcscEntry { code: "C1648", pkg: "0603", kind: Cap(20.0, 50_000), desc: "20pF 50V 0603" },
        KnownLcscEntry { code: "C1653", pkg: "0603", kind: Cap(22.0, 50_000), desc: "22pF 50V 0603" },
        KnownLcscEntry { code: "C14858", pkg: "0603", kind: Cap(100.0, 50_000), desc: "100pF 50V 0603" },
        KnownLcscEntry { code: "C1588", pkg: "0603", kind: Cap(1_000.0, 50_000), desc: "1nF 50V 0603" },
        KnownLcscEntry { code: "C57112", pkg: "0603", kind: Cap(10_000.0, 50_000), desc: "10nF 50V 0603" },
        KnownLcscEntry { code: "C14663", pkg: "0603", kind: Cap(100_000.0, 50_000), desc: "100nF 50V 0603" },
        KnownLcscEntry { code: "C21120", pkg: "0603", kind: Cap(220_000.0, 25_000), desc: "220nF 25V 0603" },
        KnownLcscEntry { code: "C1623", pkg: "0603", kind: Cap(470_000.0, 25_000), desc: "470nF 25V 0603" },
        KnownLcscEntry { code: "C15849", pkg: "0603", kind: Cap(1_000_000.0, 50_000), desc: "1uF 50V 0603" },
        KnownLcscEntry { code: "C23630", pkg: "0603", kind: Cap(2_200_000.0, 16_000), desc: "2.2uF 16V 0603" },
        KnownLcscEntry { code: "C19666", pkg: "0603", kind: Cap(4_700_000.0, 16_000), desc: "4.7uF 16V 0603" },
        KnownLcscEntry { code: "C19702", pkg: "0603", kind: Cap(10_000_000.0, 10_000), desc: "10uF 10V 0603" },
        // 0805 Capacitors
        KnownLcscEntry { code: "C49678", pkg: "0805", kind: Cap(100_000.0, 50_000), desc: "100nF 50V 0805" },
        KnownLcscEntry { code: "C28323", pkg: "0805", kind: Cap(1_000_000.0, 50_000), desc: "1uF 50V 0805" },
        KnownLcscEntry { code: "C49257", pkg: "0805", kind: Cap(2_200_000.0, 25_000), desc: "2.2uF 25V 0805" },
        KnownLcscEntry { code: "C1779", pkg: "0805", kind: Cap(4_700_000.0, 25_000), desc: "4.7uF 25V 0805" },
        KnownLcscEntry { code: "C15850", pkg: "0805", kind: Cap(10_000_000.0, 25_000), desc: "10uF 25V 0805" },
        KnownLcscEntry { code: "C45783", pkg: "0805", kind: Cap(22_000_000.0, 25_000), desc: "22uF 25V 0805" },
        KnownLcscEntry { code: "C16780", pkg: "0805", kind: Cap(47_000_000.0, 10_000), desc: "47uF 10V 0805" },
        // 1206 Capacitors
        KnownLcscEntry { code: "C13585", pkg: "1206", kind: Cap(10_000_000.0, 25_000), desc: "10uF 25V 1206" },
        // LEDs
        KnownLcscEntry { code: "C2286", pkg: "0603", kind: Led, desc: "Red LED 0603" },
        KnownLcscEntry { code: "C72043", pkg: "0603", kind: Led, desc: "Green LED 0603" },
        KnownLcscEntry { code: "C72041", pkg: "0603", kind: Led, desc: "Blue LED 0603" },
        KnownLcscEntry { code: "C72038", pkg: "0603", kind: Led, desc: "Yellow LED 0603" },
        KnownLcscEntry { code: "C2290", pkg: "0603", kind: Led, desc: "White LED 0603" },
        KnownLcscEntry { code: "C2297", pkg: "0805", kind: Led, desc: "Green LED 0805" },
        // Diodes
        KnownLcscEntry { code: "C2128", pkg: "SOD-323", kind: Diode(75_000), desc: "1N4148WS SOD-323 75V" },
        KnownLcscEntry { code: "C191023", pkg: "SOD-323", kind: Diode(40_000), desc: "1N5819WS SOD-323 40V" },
        KnownLcscEntry { code: "C8598", pkg: "SOD-123", kind: Diode(40_000), desc: "B5819W SOD-123 40V" },
        KnownLcscEntry { code: "C2480", pkg: "SMA", kind: Diode(40_000), desc: "SS14 SMA 40V" },
        KnownLcscEntry { code: "C8678", pkg: "SMA", kind: Diode(40_000), desc: "SS34 SMA 40V" },
        // Staple ICs / Connectors
        KnownLcscEntry { code: "C6186", pkg: "SOT-223", kind: Ic, desc: "AMS1117-3.3 SOT-223" },
        KnownLcscEntry { code: "C6187", pkg: "SOT-223", kind: Ic, desc: "AMS1117-5.0 SOT-223" },
        KnownLcscEntry { code: "C5446", pkg: "SOT-23", kind: Ic, desc: "XC6206-3.3 SOT-23" },
        KnownLcscEntry { code: "C82942", pkg: "SOT-23-5", kind: Ic, desc: "ME6211-3.3 SOT-23-5" },
        KnownLcscEntry { code: "C7519", pkg: "SOT-23-6", kind: Ic, desc: "USBLC6-2SC6 SOT-23-6" },
        KnownLcscEntry { code: "C165948", pkg: "USBC", kind: Ic, desc: "USB-C 16P receptacle" },
        KnownLcscEntry { code: "C113344", pkg: "HEADER", kind: Conn, desc: "14-pin THT pin header" },
    ];
    TABLE.iter().find(|e| e.code == code)
}

#[inline(never)]
fn footprint_matches_pkg(comp: &Component, expected_pkg: &str) -> bool {
    let fp_up = comp.footprint_name.to_ascii_uppercase();
    match expected_pkg {
        "0402" | "0603" | "0805" | "1206" => fp_up.contains(expected_pkg),
        "SMA" => {
            fp_up == "SMA"
                || fp_up.contains("_SMA")
                || fp_up.contains("-SMA")
                || fp_up.contains("DO-214AC")
                || fp_up.contains("DO214AC")
        }
        "SOD-123" => {
            fp_up.contains("SOD123") || fp_up.contains("SOD-123") || fp_up.contains("SOD_123")
        }
        "SOD-323" => {
            fp_up.contains("SOD323") || fp_up.contains("SOD-323") || fp_up.contains("SOD_323")
        }
        "SOT-223" => {
            fp_up.contains("SOT223") || fp_up.contains("SOT-223") || fp_up.contains("SOT_223")
        }
        "SOT-23-5" => {
            fp_up.contains("SOT-23-5") || fp_up.contains("SOT23-5") || fp_up.contains("SOT235")
        }
        "SOT-23-6" => {
            fp_up.contains("SOT-23-6") || fp_up.contains("SOT23-6") || fp_up.contains("SOT236")
        }
        "SOT-23" => {
            (fp_up.contains("SOT-23") || fp_up.contains("SOT23"))
                && !fp_up.contains("23-5")
                && !fp_up.contains("23-6")
                && !fp_up.contains("235")
                && !fp_up.contains("236")
        }
        "USBC" => is_usb_c(comp),
        "HEADER" => {
            fp_up.contains("HEADER") || fp_up.contains("PINHEADER") || fp_up.contains("CONN")
        }
        _ => true,
    }
}

#[inline(never)]
fn normalize_lcsc_value_key(comp: &Component) -> Option<String> {
    let raw = comp.value.trim();
    if raw.is_empty() {
        return None;
    }
    if is_resistor(comp) {
        if let Some(ohms) = parse_resistance_ohms(raw) {
            return Some(format!("R:{:.3e}", ohms));
        }
    } else if is_capacitor(comp) {
        if let Some(pf) = parse_capacitance_pf(raw) {
            return Some(format!("C:{:.3e}", pf));
        }
    }
    let norm: String = raw
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || *c == '.')
        .map(|c| c.to_ascii_uppercase())
        .collect();
    if norm.is_empty() {
        None
    } else {
        Some(format!("V:{}", norm))
    }
}

#[inline(never)]
fn applied_component_voltage_mv<'a>(
    state: &'a BoardState,
    pad_to_net: &PadNetMap<'a>,
    comp: &Component,
) -> Option<(i64, &'a str)> {
    let mut known_pads: Vec<(i64, &'a str)> = Vec::new();
    for pad in &comp.pads {
        if !pad.has_copper() {
            continue;
        }
        if let Some(net_name) = pad_net(pad_to_net, &comp.refdes, &pad.id) {
            if let Some(net) = state.nets.get(net_name) {
                if let Some(mv) = infer_net_voltage_mv(net) {
                    known_pads.push((mv, net_name));
                }
            }
        }
    }
    if known_pads.is_empty() {
        return None;
    }
    let copper_count = comp.pads.iter().filter(|p| p.has_copper()).count();
    let (applied_mv, off_net) = if is_passive(comp) && copper_count == 2 && known_pads.len() == 2 {
        let diff = (known_pads[0].0 - known_pads[1].0).abs();
        let hi = if known_pads[0].0.abs() >= known_pads[1].0.abs() {
            known_pads[0]
        } else {
            known_pads[1]
        };
        (diff, hi.1)
    } else {
        let hi = known_pads
            .iter()
            .copied()
            .max_by_key(|&(mv, _)| mv.abs())
            .unwrap();
        (hi.0.abs(), hi.1)
    };
    if applied_mv > 0 {
        Some((applied_mv, off_net))
    } else {
        None
    }
}

#[inline(never)]
fn check_lcsc_consistency(
    state: &BoardState,
    pad_to_net: &PadNetMap<'_>,
    rep: &mut VerifyReport,
) {
    // Rule A (Zero-table, 100% certain hard Error): same LCSC assigned to two different values.
    type LcscGroup<'a> = (String, Vec<(&'a Component, Option<String>)>);
    let mut by_lcsc: Vec<LcscGroup<'_>> = Vec::new();
    for comp in state.components.values() {
        if comp.dnp {
            continue;
        }
        let Some(ref raw_lcsc) = comp.lcsc else {
            continue;
        };
        let code = raw_lcsc.trim().to_ascii_uppercase();
        if code.is_empty() {
            continue;
        }
        let val_key = normalize_lcsc_value_key(comp);
        if let Some((_, list)) = by_lcsc.iter_mut().find(|(k, _)| *k == code) {
            list.push((comp, val_key));
        } else {
            by_lcsc.push((code, vec![(comp, val_key)]));
        }
    }

    for (code, entries) in &by_lcsc {
        let mut first: Option<(&Component, &str)> = None;
        for (comp, vk_opt) in entries {
            let Some(vk) = vk_opt.as_deref() else {
                continue;
            };
            match first {
                None => first = Some((comp, vk)),
                Some((first_comp, first_vk)) if first_vk != vk => {
                    push_circuit_viol(
                        state,
                        rep,
                        true,
                        ViolationKind::CircuitLcscConflict,
                        format!(
                            "LCSC {} assigned to conflicting values: {} ('{}') vs {} ('{}')",
                            code, first_comp.refdes, first_comp.value, comp.refdes, comp.value
                        ),
                        "assign distinct LCSC part numbers for different component values",
                        Some(comp.refdes.as_str()),
                        None,
                        None,
                    );
                }
                _ => {}
            }
        }
    }

    // Rule B (Compact known-JLCPCB basic part sanity check: Warning, promoted to Error under strict).
    for (code, entries) in &by_lcsc {
        let Some(known) = lookup_known_lcsc(code) else {
            continue;
        };
        for &(comp, _) in entries {
            // 1. Package mismatch
            if !footprint_matches_pkg(comp, known.pkg) {
                push_circuit_viol(
                    state,
                    rep,
                    false,
                    ViolationKind::CircuitLcscConflict,
                    format!(
                        "{}: LCSC {} ({}) conflicts with footprint '{}'",
                        comp.refdes, code, known.desc, comp.footprint_name
                    ),
                    "match the component footprint package to the LCSC part or choose an LCSC part in the right package",
                    Some(comp.refdes.as_str()),
                    None,
                    None,
                );
            }

            // 2. Kind, value & voltage rating mismatch
            match known.kind {
                KnownLcscKind::Res(exp_ohms) => {
                    if !is_resistor(comp) {
                        push_circuit_viol(
                            state,
                            rep,
                            false,
                            ViolationKind::CircuitLcscConflict,
                            format!(
                                "{}: LCSC {} ({}) is a resistor, not '{}'",
                                comp.refdes, code, known.desc, comp.footprint_name
                            ),
                            "use an LCSC code matching the component type",
                            Some(comp.refdes.as_str()),
                            None,
                            None,
                        );
                    } else if let Some(actual) = parse_resistance_ohms(&comp.value) {
                        let mismatch = if exp_ohms == 0.0 {
                            actual > 0.1
                        } else {
                            (actual - exp_ohms).abs() > exp_ohms * 0.03 + 1e-6
                        };
                        if mismatch {
                            push_circuit_viol(
                                state,
                                rep,
                                false,
                                ViolationKind::CircuitLcscConflict,
                                format!(
                                    "{}: LCSC {} ({}) conflicts with resistor value '{}'",
                                    comp.refdes, code, known.desc, comp.value
                                ),
                                "fix the LCSC code or resistor value so BOM and schematic agree",
                                Some(comp.refdes.as_str()),
                                None,
                                None,
                            );
                        }
                    }
                }
                KnownLcscKind::Cap(exp_pf, rated_mv) => {
                    if !is_capacitor(comp) {
                        push_circuit_viol(
                            state,
                            rep,
                            false,
                            ViolationKind::CircuitLcscConflict,
                            format!(
                                "{}: LCSC {} ({}) is a capacitor, not '{}'",
                                comp.refdes, code, known.desc, comp.footprint_name
                            ),
                            "use an LCSC code matching the component type",
                            Some(comp.refdes.as_str()),
                            None,
                            None,
                        );
                    } else {
                        if let Some(actual_pf) = parse_capacitance_pf(&comp.value) {
                            if (actual_pf - exp_pf).abs() > exp_pf * 0.05 + 1e-6 {
                                push_circuit_viol(
                                    state,
                                    rep,
                                    false,
                                    ViolationKind::CircuitLcscConflict,
                                    format!(
                                        "{}: LCSC {} ({}) conflicts with capacitor value '{}'",
                                        comp.refdes, code, known.desc, comp.value
                                    ),
                                    "fix the LCSC code or capacitor value so BOM and schematic agree",
                                    Some(comp.refdes.as_str()),
                                    None,
                                    None,
                                );
                            }
                        }
                        // Claimed voltage rating higher than actual LCSC part rating
                        let claimed_mv = comp
                            .voltage_rating_mv
                            .or_else(|| parse_passive_voltage_rating_mv(&comp.value));
                        if let Some(cmv) = claimed_mv {
                            if cmv > rated_mv {
                                push_circuit_viol(
                                    state,
                                    rep,
                                    false,
                                    ViolationKind::CircuitLcscConflict,
                                    format!(
                                        "{}: LCSC {} ({}) is rated {:.1}V, below claimed {:.1}V rating",
                                        comp.refdes,
                                        code,
                                        known.desc,
                                        rated_mv as f64 / 1000.0,
                                        cmv as f64 / 1000.0
                                    ),
                                    "select a higher voltage-rated LCSC capacitor",
                                    Some(comp.refdes.as_str()),
                                    None,
                                    None,
                                );
                            }
                        }
                        // Applied rail voltage vs actual LCSC capacitor rating (1.5x MLCC derating)
                        if let Some((applied_mv, off_net)) =
                            applied_component_voltage_mv(state, pad_to_net, comp)
                        {
                            if (rated_mv as i128) * 2 < (applied_mv as i128) * 3 {
                                let req_mv = (applied_mv * 3 + 1) / 2;
                                push_circuit_viol(
                                    state,
                                    rep,
                                    false,
                                    ViolationKind::CircuitLcscConflict,
                                    format!(
                                        "{}: LCSC {} ({}) rated {:.1}V on '{}' ({:.1}V) fails 1.5x MLCC voltage derating (recommend >= {:.1}V)",
                                        comp.refdes,
                                        code,
                                        known.desc,
                                        rated_mv as f64 / 1000.0,
                                        off_net,
                                        applied_mv as f64 / 1000.0,
                                        req_mv as f64 / 1000.0,
                                    ),
                                    "select a higher voltage-rated LCSC capacitor (e.g. 50V 1206 for 24V rails)",
                                    Some(comp.refdes.as_str()),
                                    None,
                                    Some(off_net),
                                );
                            }
                        }
                    }
                }
                KnownLcscKind::Diode(rated_mv) => {
                    if !is_diode(comp) {
                        push_circuit_viol(
                            state,
                            rep,
                            false,
                            ViolationKind::CircuitLcscConflict,
                            format!(
                                "{}: LCSC {} ({}) is a diode, not '{}'",
                                comp.refdes, code, known.desc, comp.footprint_name
                            ),
                            "use an LCSC code matching the component type",
                            Some(comp.refdes.as_str()),
                            None,
                            None,
                        );
                    } else if rated_mv > 0 {
                        if let Some((applied_mv, off_net)) =
                            applied_component_voltage_mv(state, pad_to_net, comp)
                        {
                            if rated_mv < applied_mv {
                                push_circuit_viol(
                                    state,
                                    rep,
                                    false,
                                    ViolationKind::CircuitLcscConflict,
                                    format!(
                                        "{}: LCSC {} ({}) rated {:.1}V is exceeded by net '{}' ({:.1}V)",
                                        comp.refdes,
                                        code,
                                        known.desc,
                                        rated_mv as f64 / 1000.0,
                                        off_net,
                                        applied_mv as f64 / 1000.0,
                                    ),
                                    "select a diode with reverse voltage rating above the rail voltage",
                                    Some(comp.refdes.as_str()),
                                    None,
                                    Some(off_net),
                                );
                            }
                        }
                    }
                }
                KnownLcscKind::Led => {
                    if !is_led(comp) {
                        push_circuit_viol(
                            state,
                            rep,
                            false,
                            ViolationKind::CircuitLcscConflict,
                            format!(
                                "{}: LCSC {} ({}) is an LED, not '{}'",
                                comp.refdes, code, known.desc, comp.footprint_name
                            ),
                            "use an LCSC code matching the component type",
                            Some(comp.refdes.as_str()),
                            None,
                            None,
                        );
                    }
                }
                KnownLcscKind::Conn => {
                    if !is_connector(comp) {
                        push_circuit_viol(
                            state,
                            rep,
                            false,
                            ViolationKind::CircuitLcscConflict,
                            format!(
                                "{}: LCSC {} ({}) is a connector, not '{}'",
                                comp.refdes, code, known.desc, comp.footprint_name
                            ),
                            "use an LCSC code matching the component type",
                            Some(comp.refdes.as_str()),
                            None,
                            None,
                        );
                    }
                }
                KnownLcscKind::Ic => {}
            }
        }
    }
}

/// Waiver code for critical circuit/electrical checks promoted in `--strict` mode.
#[inline(never)]
pub(crate) fn strict_waiver_code(kind: ViolationKind) -> Option<&'static str> {
    match kind {
        ViolationKind::CircuitUsbCcPulldown => Some("usb_cc"),
        ViolationKind::CircuitLedCurrentLimit => Some("led_resistor"),
        ViolationKind::CircuitLedPolarity => Some("led_polarity"),
        ViolationKind::CircuitI2cPullup => Some("i2c_pullup"),
        ViolationKind::CircuitXtalLoadCaps => Some("xtal_caps"),
        ViolationKind::CircuitVoltageDerating => Some("voltage_derating"),
        ViolationKind::CircuitIcDecouplingPresence => Some("ic_decoupling"),
        ViolationKind::CircuitSwitchRailShort => Some("switch_short"),
        ViolationKind::CircuitLcscConflict => Some("lcsc"),
        ViolationKind::LintDiffPairSkew => Some("diff_pair"),
        _ => None,
    }
}

fn is_check_waived(state: &BoardState, v: &DrcViolation, code: &str) -> bool {
    if let Some(ref r) = v.refdes {
        return state
            .components
            .get(r)
            .is_some_and(|c| c.waived_checks.contains(code) || c.waived_checks.contains("all"));
    }
    if let Some(ref net_name) = v.net {
        if let Some(net) = state.nets.get(net_name) {
            return net.pads.iter().any(|pr| {
                state
                    .components
                    .get(&pr.refdes)
                    .is_some_and(|c| c.waived_checks.contains(code))
            });
        }
    }
    false
}

/// Promote critical electrical/circuit warnings in `rep.lint_warnings` to `rep.erc_errors`
/// (with `Severity::Error`) when `strict == true`, unless explicitly waived via `| waive("<code>")`.
#[inline(never)]
pub fn promote_strict_circuit_errors(state: &BoardState, rep: &mut VerifyReport) {
    let mut kept = Vec::with_capacity(rep.lint_warnings.len());
    let mut promoted_any = false;
    for mut v in rep.lint_warnings.drain(..) {
        if let Some(code) = strict_waiver_code(v.kind) {
            if !is_check_waived(state, &v, code) {
                v.severity = tracera_core::Severity::Error;
                rep.erc_errors.push(v);
                promoted_any = true;
                continue;
            }
        }
        kept.push(v);
    }
    rep.lint_warnings = kept;
    if promoted_any {
        tracera_core::compact_sort_by(&mut rep.erc_errors, |a, b| {
            a.severity
                .cmp(&b.severity)
                .then_with(|| a.kind.cmp(&b.kind))
                .then_with(|| a.layer.cmp(&b.layer))
                .then_with(|| a.pos.map(|p| (p.x, p.y)).cmp(&b.pos.map(|p| (p.x, p.y))))
                .then_with(|| a.message.cmp(&b.message))
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};
    use std::sync::Arc;
    use tracera_core::{
        HoleType, NetClass, Pad, PadRef, PadShape, PinType, RectNm, VerifyMode,
    };

    fn smd_pad(id: &str) -> Pad {
        Pad {
            id: id.into(),
            pos: Pt::new(0, 0),
            size: (600_000, 600_000),
            rot_mdeg: 0,
            shape: PadShape::Rect,
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![],
            pin_type: PinType::Passive,
            thermal_relief: true,
            fine_pitch: false,
        }
    }

    fn comp(refdes: &str, fp: &str, val: &str, pad_ids: &[&str]) -> Component {
        Component {
            refdes: refdes.into(),
            footprint_name: fp.into(),
            value: val.into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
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
            courtyard: RectNm::new(-500_000, -500_000, 500_000, 500_000),
            body: RectNm::new(-400_000, -400_000, 400_000, 400_000),
            pads: pad_ids.iter().map(|id| smd_pad(id)).collect(),
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        }
    }

    fn add_comp(st: &mut BoardState, c: Component) {
        Arc::make_mut(&mut st.components).insert(c.refdes.clone(), c);
    }

    fn add_net(st: &mut BoardState, name: &str, pads: &[(&str, &str)], pwr: bool, v_mv: Option<i64>) {
        Arc::make_mut(&mut st.nets).insert(
            name.into(),
            Net {
                name: name.into(),
                pads: pads.iter().map(|&(r, p)| PadRef::new(r, p)).collect(),
                class: NetClass {
                    voltage_mv: v_mv,
                    ..Default::default()
                },
                power_source: pwr,
            },
        );
    }

    #[test]
    fn test_value_parsers() {
        assert_eq!(parse_resistance_ohms("5.1k"), Some(5_100.0));
        assert_eq!(parse_resistance_ohms("5k1"), Some(5_100.0));
        assert_eq!(parse_resistance_ohms("4.7k"), Some(4_700.0));
        assert_eq!(parse_resistance_ohms("4k7"), Some(4_700.0));
        assert_eq!(parse_resistance_ohms("49.9"), Some(49.9));
        assert_eq!(parse_resistance_ohms("100R"), Some(100.0));
        assert_eq!(parse_resistance_ohms("4R7"), Some(4.7));
        assert_eq!(parse_resistance_ohms("0.05"), Some(0.05));
        assert_eq!(parse_resistance_ohms("1M"), Some(1_000_000.0));
        assert_eq!(parse_resistance_ohms("10kΩ"), Some(10_000.0));

        assert_eq!(parse_capacitance_pf("18pF"), Some(18.0));
        assert_eq!(parse_capacitance_pf("18p"), Some(18.0));
        assert_eq!(parse_capacitance_pf("4p7"), Some(4.7));
        assert_eq!(parse_capacitance_pf("100nF"), Some(100_000.0));
        assert_eq!(parse_capacitance_pf("10uF_50V"), Some(10_000_000.0));
        assert_eq!(parse_capacitance_pf("1µF"), Some(1_000_000.0));

        assert_eq!(parse_passive_voltage_rating_mv("10uF_50V"), Some(50_000));
        assert_eq!(parse_passive_voltage_rating_mv("100nF/6.3V"), Some(6_300));
        assert_eq!(parse_passive_voltage_rating_mv("10uF_6V3"), Some(6_300));
        assert_eq!(parse_passive_voltage_rating_mv("10uF"), None);
    }

    #[test]
    fn test_power_domain_short_and_ex02_vbus_5v_pass() {
        // 1. ex02 pattern: VBUS + 5V on same net -> MUST PASS!
        let mut st = BoardState::new();
        let mut j1 = comp("J1", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "USB-C", &["A4B9", "A1B12"]);
        j1.pin_aliases.insert("VBUS".into(), vec!["A4B9".into()]);
        j1.pin_aliases.insert("GND".into(), vec!["A1B12".into()]);
        let mut j2 = comp("J2", "Header_1x2", "HDR", &["1", "2"]);
        j2.pin_aliases.insert("5V".into(), vec!["1".into()]);
        j2.pin_aliases.insert("GND".into(), vec!["2".into()]);
        add_comp(&mut st, j1);
        add_comp(&mut st, j2);
        add_net(&mut st, "VBUS", &[("J1", "A4B9"), ("J2", "1")], true, None);
        add_net(&mut st, "GND", &[("J1", "A1B12"), ("J2", "2")], false, None);

        let rep = crate::verify_board(&st);
        assert_eq!(rep.mode, VerifyMode::Circuit);
        assert!(
            !rep.erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "ex02 VBUS+5V must pass cleanly: {:?}",
            rep.erc_errors
        );

        // 2. 3V3 + 5V conflict -> ERROR with target metadata and pos=None in Phase 1
        let mut st2 = BoardState::new();
        let mut j3 = comp("J3", "Header_1x2", "HDR", &["1", "2"]);
        j3.pin_aliases.insert("3V3".into(), vec!["1".into()]);
        j3.pin_aliases.insert("5V".into(), vec!["2".into()]);
        add_comp(&mut st2, j3);
        add_net(&mut st2, "PWR", &[("J3", "1"), ("J3", "2")], true, None);
        let rep2 = crate::verify_board(&st2);
        let hit = rep2
            .erc_errors
            .iter()
            .find(|e| e.kind == ViolationKind::CircuitPowerDomainShort)
            .expect("expected CircuitPowerDomainShort for 3V3+5V");
        assert_eq!(hit.pos, None);
        assert_eq!(hit.layer, None);
        assert_eq!(hit.refdes.as_deref(), Some("J3"));
        assert_eq!(hit.net.as_deref(), Some("PWR"));

        // 3. GND <-> VDD short -> ERROR
        let mut st3 = BoardState::new();
        let mut u1 = comp("U1", "QFN-16", "MCU", &["1", "2"]);
        u1.pin_aliases.insert("GND".into(), vec!["1".into()]);
        u1.pin_aliases.insert("VDD".into(), vec!["2".into()]);
        add_comp(&mut st3, u1);
        add_net(&mut st3, "GND", &[("U1", "1"), ("U1", "2")], false, None);
        let rep3 = crate::verify_board(&st3);
        assert!(rep3
            .erc_errors
            .iter()
            .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort));
    }

    #[test]
    fn test_usb_c_cc_short_pulldown_and_pd_ic_exemption() {
        // 1. Shorted CC1 & CC2 on same net -> CircuitUsbCcShort Error
        let mut st = BoardState::new();
        let j1 = comp(
            "J1",
            "USB_C_Receptacle_HRO_TYPE-C-31-M-12",
            "USB-C",
            &["A4B9", "A1B12", "A5", "B5"],
        );
        // No aliases -> tests A5/B5 fallback!
        let r1 = comp("R1", "RES_0603", "5.1k", &["1", "2"]);
        add_comp(&mut st, j1);
        add_comp(&mut st, r1);
        add_net(&mut st, "VBUS", &[("J1", "A4B9")], true, None);
        add_net(&mut st, "CC", &[("J1", "A5"), ("J1", "B5"), ("R1", "1")], false, None);
        add_net(&mut st, "GND", &[("J1", "A1B12"), ("R1", "2")], false, None);

        let rep = crate::verify_board(&st);
        let hit = rep
            .erc_errors
            .iter()
            .find(|e| e.kind == ViolationKind::CircuitUsbCcShort)
            .expect("expected CircuitUsbCcShort");
        assert_eq!(hit.refdes.as_deref(), Some("J1"));
        assert_eq!(hit.pad_id.as_deref(), Some("A5"));
        assert_eq!(hit.net.as_deref(), Some("CC"));

        // 2. CC1 NC + CC2 wrong resistor (10k) -> 2x CircuitUsbCcPulldown warnings
        let mut st2 = BoardState::new();
        let mut j2 = comp(
            "J2",
            "USB_C_Receptacle_HRO_TYPE-C-31-M-12",
            "USB-C",
            &["A4B9", "A1B12", "A5", "B5"],
        );
        j2.nc_pads.insert("A5".into());
        let r2 = comp("R2", "RES_0603", "10k", &["1", "2"]);
        add_comp(&mut st2, j2);
        add_comp(&mut st2, r2);
        add_net(&mut st2, "VBUS", &[("J2", "A4B9")], true, None);
        add_net(&mut st2, "CC2", &[("J2", "B5"), ("R2", "1")], false, None);
        add_net(&mut st2, "GND", &[("J2", "A1B12"), ("R2", "2")], false, None);
        let rep2 = crate::verify_board(&st2);
        let cc_warns: Vec<_> = rep2
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::CircuitUsbCcPulldown)
            .collect();
        assert_eq!(cc_warns.len(), 2, "got {:?}", cc_warns);

        // 3. PD controller IC (>= 6-pin active IC) exempts missing 5.1k pulldown
        let mut st3 = BoardState::new();
        let j3 = comp(
            "J3",
            "USB_C_Receptacle_HRO_TYPE-C-31-M-12",
            "USB-C",
            &["A4B9", "A1B12", "A5", "B5"],
        );
        let u_pd = comp("U_PD", "QFN-16", "FUSB302", &["1", "2", "3", "4", "5", "6"]);
        let c1 = comp("C1", "CAP_0603", "100nF", &["1", "2"]);
        add_comp(&mut st3, j3);
        add_comp(&mut st3, u_pd);
        add_comp(&mut st3, c1);
        add_net(&mut st3, "VBUS", &[("J3", "A4B9"), ("U_PD", "3"), ("C1", "1")], true, None);
        add_net(&mut st3, "CC1", &[("J3", "A5"), ("U_PD", "1")], false, None);
        add_net(&mut st3, "CC2", &[("J3", "B5"), ("U_PD", "2")], false, None);
        add_net(&mut st3, "GND", &[("J3", "A1B12"), ("U_PD", "4"), ("C1", "2")], false, None);
        let rep3 = crate::verify_board(&st3);
        assert!(
            !rep3
                .lint_warnings
                .iter()
                .any(|w| w.kind == ViolationKind::CircuitUsbCcPulldown),
            "PD IC should exempt CC pulldown warning: {:?}",
            rep3.lint_warnings
        );
    }

    #[test]
    fn test_led_rules_and_diode_and_kicad_led_exemptions() {
        let mut st = BoardState::new();
        // 1. Resistorless reversed LED with explicit A/K -> BOTH current limit & polarity warnings
        let mut d_bad = comp("D_BAD", "LED_0603", "red", &["1", "2"]);
        d_bad.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_bad.pin_aliases.insert("K".into(), vec!["2".into()]);
        // 2. Imported KiCad LED without explicit A/K aliases (1=K, 2=A) with series R -> 0 polarity warnings!
        let d_kicad = comp("D_KC", "LED_0603", "green", &["1", "2"]);
        let r_kc = comp("R_KC", "RES_0603", "1k", &["1", "2"]);
        // 3. TVS DIODE_SMB with A=GND, K=VMOT -> NEVER triggers LED rules!
        let mut d_tvs = comp("D_TVS", "DIODE_SMB", "SMBJ24A", &["1", "2"]);
        d_tvs.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_tvs.pin_aliases.insert("K".into(), vec!["2".into()]);

        add_comp(&mut st, d_bad);
        add_comp(&mut st, d_kicad);
        add_comp(&mut st, r_kc);
        add_comp(&mut st, d_tvs);
        add_net(&mut st, "3V3", &[("D_BAD", "2"), ("R_KC", "1")], true, None);
        add_net(&mut st, "LED_KC", &[("R_KC", "2"), ("D_KC", "2")], false, None);
        add_net(&mut st, "VMOT", &[("D_TVS", "2")], true, Some(24_000));
        add_net(
            &mut st,
            "GND",
            &[("D_BAD", "1"), ("D_KC", "1"), ("D_TVS", "1")],
            false,
            None,
        );

        let rep = crate::verify_board(&st);
        let cur_warns: Vec<_> = rep
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::CircuitLedCurrentLimit)
            .collect();
        let pol_warns: Vec<_> = rep
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::CircuitLedPolarity)
            .collect();
        assert_eq!(cur_warns.len(), 1);
        assert_eq!(cur_warns[0].refdes.as_deref(), Some("D_BAD"));
        assert_eq!(pol_warns.len(), 1);
        assert_eq!(pol_warns[0].refdes.as_deref(), Some("D_BAD"));
    }

    #[test]
    fn test_i2c_pullup_and_per_net_breakout_exemption() {
        // 1. ex04 pattern: 1 MCU on SDA/SCL + Header + unrelated LDO on board -> EXEMPT!
        let mut st = BoardState::new();
        let u1 = comp("U1", "QFN-24", "MCU", &["1", "2", "3", "4"]);
        let u2 = comp("U2", "SOT-223", "AMS1117-3.3", &["1", "2", "3"]);
        let j2 = comp("J2", "Header_1x4", "HDR", &["1", "2", "3", "4"]);
        let c1 = comp("C1", "CAP_0603", "100nF", &["1", "2"]);
        add_comp(&mut st, u1);
        add_comp(&mut st, u2);
        add_comp(&mut st, j2);
        add_comp(&mut st, c1);
        add_net(&mut st, "3V3", &[("U1", "1"), ("U2", "2"), ("J2", "1"), ("C1", "1")], true, None);
        add_net(&mut st, "GND", &[("U1", "2"), ("U2", "1"), ("J2", "2"), ("C1", "2")], false, None);
        add_net(&mut st, "SDA", &[("U1", "3"), ("J2", "3")], false, None);
        add_net(&mut st, "SCL", &[("U1", "4"), ("J2", "4")], false, None);
        let rep = crate::verify_board(&st);
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| w.kind == ViolationKind::CircuitI2cPullup),
            "ex04 per-net breakout exemption failed: {:?}",
            rep.lint_warnings
        );

        // 2. Two active ICs on SDA/SCL without pullups -> MUST WARN even with header!
        let u3 = comp("U3", "SOIC-8", "EEPROM", &["1", "2", "3", "4"]);
        add_comp(&mut st, u3);
        Arc::make_mut(&mut st.nets)
            .get_mut("SDA")
            .unwrap()
            .pads
            .push(PadRef::new("U3", "3"));
        Arc::make_mut(&mut st.nets)
            .get_mut("SCL")
            .unwrap()
            .pads
            .push(PadRef::new("U3", "4"));
        let rep2 = crate::verify_board(&st);
        let i2c_warns: Vec<_> = rep2
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::CircuitI2cPullup)
            .collect();
        assert_eq!(i2c_warns.len(), 2);
    }

    #[test]
    fn test_xtal_load_caps_numeric_match_and_shield_check() {
        // 1. 18pF == 18p and shields grounded -> 0 warnings
        let mut st = BoardState::new();
        let y1 = comp("Y1", "Crystal_SMD_3225-4Pin", "16MHz", &["1", "2", "3", "4"]);
        let c1 = comp("C1", "CAP_0603", "18pF", &["1", "2"]);
        let c2 = comp("C2", "CAP_0603", "18p", &["1", "2"]);
        add_comp(&mut st, y1);
        add_comp(&mut st, c1);
        add_comp(&mut st, c2);
        add_net(&mut st, "OSC_IN", &[("Y1", "1"), ("C1", "1")], false, None);
        add_net(&mut st, "OSC_OUT", &[("Y1", "3"), ("C2", "1")], false, None);
        add_net(
            &mut st,
            "GND",
            &[("Y1", "2"), ("Y1", "4"), ("C1", "2"), ("C2", "2")],
            false,
            None,
        );
        let rep = crate::verify_board(&st);
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| w.kind == ViolationKind::CircuitXtalLoadCaps),
            "18pF == 18p with grounded shields must pass: {:?}",
            rep.lint_warnings
        );

        // 2. Mismatched caps (18pF vs 22pF) + ungrounded shield pad 4 -> 2 warnings
        Arc::make_mut(&mut st.components)
            .get_mut("C2")
            .unwrap()
            .value = "22pF".into();
        Arc::make_mut(&mut st.nets)
            .get_mut("GND")
            .unwrap()
            .pads
            .retain(|p| !(p.refdes == "Y1" && p.pad_id == "4"));
        let rep2 = crate::verify_board(&st);
        let xtal_warns: Vec<_> = rep2
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::CircuitXtalLoadCaps)
            .collect();
        assert_eq!(xtal_warns.len(), 2, "got {:?}", xtal_warns);
    }

    #[test]
    fn test_voltage_derating_ex08_no_fp_and_explicit_rating() {
        let mut st = BoardState::new();
        // ex08 pattern: REG_5V_DPAK & SMBJ24A & 10uF_50V on 24V VMOT -> 0 warnings!
        let u5v = comp("U_5V", "DPAK", "REG_5V_DPAK", &["1", "2", "3"]);
        let dtvs = comp("D_TVS", "DIODE_SMB", "SMBJ24A", &["1", "2"]);
        let c_ok = comp("C_OK", "CAP_1206", "10uF_50V", &["1", "2"]);
        // Under-derated 25V cap on 24V (needs 36V) -> MUST WARN!
        let c_bad = comp("C_BAD", "CAP_0805", "10uF_25V", &["1", "2"]);
        // Explicit rating on diode < net voltage (1.0x) -> MUST WARN!
        let mut d_low = comp("D_LOW", "DIODE_SMA", "SS12", &["1", "2"]);
        d_low.voltage_rating_mv = Some(20_000);

        add_comp(&mut st, u5v);
        add_comp(&mut st, dtvs);
        add_comp(&mut st, c_ok);
        add_comp(&mut st, c_bad);
        add_comp(&mut st, d_low);
        add_net(
            &mut st,
            "VMOT",
            &[
                ("U_5V", "1"),
                ("D_TVS", "2"),
                ("C_OK", "1"),
                ("C_BAD", "1"),
                ("D_LOW", "2"),
            ],
            true,
            Some(24_000),
        );
        add_net(
            &mut st,
            "GND",
            &[
                ("U_5V", "3"),
                ("D_TVS", "1"),
                ("C_OK", "2"),
                ("C_BAD", "2"),
                ("D_LOW", "1"),
            ],
            false,
            None,
        );

        let rep = crate::verify_board(&st);
        let warns: Vec<_> = rep
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::CircuitVoltageDerating)
            .collect();
        assert_eq!(warns.len(), 2, "got {:?}", warns);
        let refs: BTreeSet<_> = warns.iter().filter_map(|w| w.refdes.as_deref()).collect();
        assert!(refs.contains("C_BAD"));
        assert!(refs.contains("D_LOW"));
        assert!(!refs.contains("U_5V"));
        assert!(!refs.contains("D_TVS"));
        assert!(!refs.contains("C_OK"));
    }

    #[test]
    fn test_ic_decoupling_switch_short_and_regulator_bypass() {
        let mut st = BoardState::new();
        // Undecoupled IC on 3V3 -> CircuitIcDecouplingPresence
        let u1 = comp("U1", "QFN-24", "MCU", &["1", "2"]);
        // Tact switch bridging 3V3 <-> GND -> CircuitSwitchRailShort
        let sw = comp("SW1", "SW_Tactile_SMD_3x4mm", "BTN", &["1", "2"]);
        // Regulator shorting VIN & VOUT on same net -> CircuitRegulatorBypass
        let mut reg = comp("U_REG", "SOT-223", "AMS1117-3.3", &["1", "2", "3"]);
        reg.pin_aliases.insert("GND".into(), vec!["1".into()]);
        reg.pin_aliases.insert("VOUT".into(), vec!["2".into()]);
        reg.pin_aliases.insert("VIN".into(), vec!["3".into()]);

        add_comp(&mut st, u1);
        add_comp(&mut st, sw);
        add_comp(&mut st, reg);
        add_net(
            &mut st,
            "3V3",
            &[("U1", "1"), ("SW1", "1"), ("U_REG", "2"), ("U_REG", "3")],
            true,
            None,
        );
        add_net(
            &mut st,
            "GND",
            &[("U1", "2"), ("SW1", "2"), ("U_REG", "1")],
            false,
            None,
        );

        let rep = crate::verify_board(&st);
        assert!(rep
            .lint_warnings
            .iter()
            .any(|w| w.kind == ViolationKind::CircuitIcDecouplingPresence && w.refdes.as_deref() == Some("U1")));
        assert!(rep
            .lint_warnings
            .iter()
            .any(|w| w.kind == ViolationKind::CircuitSwitchRailShort && w.refdes.as_deref() == Some("SW1")));
        assert!(rep
            .erc_errors
            .iter()
            .any(|e| e.kind == ViolationKind::CircuitRegulatorBypass && e.refdes.as_deref() == Some("U_REG")));
    }

    #[test]
    fn test_phase1_circuit_mode_erc_targets_and_outline_free_lints() {
        let mut st = BoardState::new();
        assert!(st.outline.is_none());

        let mut p1 = smd_pad("1");
        p1.pin_type = PinType::PwrIn;
        let mut p2 = smd_pad("2");
        p2.pin_type = PinType::Out;
        let mut p3 = smd_pad("3");
        p3.pin_type = PinType::Nc;
        let p4 = smd_pad("4"); // will stay unconnected

        let mut u1 = comp("U1", "QFN-16", "IC1", &[]);
        u1.pads = vec![p1, p2, p3, p4];
        u1.mpn = Some("C14663".into()); // looks like LCSC -> LintLcscInMpn
        u1.pos = Pt::new(10_000_000, 10_000_000);

        let mut q2 = smd_pad("2");
        q2.pin_type = PinType::Out;
        let mut u2 = comp("U2", "QFN-16", "IC2", &[]);
        u2.pads = vec![q2];

        add_comp(&mut st, u1);
        add_comp(&mut st, u2);
        // Single-pin net + missing power_source on VDD + Out-vs-Out + wired NC + coated HV warning
        add_net(&mut st, "VDD", &[("U1", "1")], false, None);
        Arc::make_mut(&mut st.nets).insert(
            "BUS".into(),
            Net {
                name: "BUS".into(),
                pads: vec![
                    PadRef::new("U1", "2"),
                    PadRef::new("U2", "2"),
                    PadRef::new("U1", "3"),
                ],
                class: NetClass {
                    voltage_coated_warn_v: Some(250),
                    ..Default::default()
                },
                power_source: false,
            },
        );

        let rep = crate::verify_board(&st);
        assert_eq!(rep.mode, VerifyMode::Circuit);
        assert!(rep.airwires.is_empty(), "Phase-1 must skip airwires");
        assert!(rep.drc_errors.is_empty(), "Phase-1 must skip physical DRC");

        // Every ERC violation in Phase-1 must have pos=None, layer=None, and structured target metadata
        assert!(!rep.erc_errors.is_empty());
        for e in &rep.erc_errors {
            assert_eq!(e.pos, None, "Phase-1 ERC must not emit fake PCB coords: {:?}", e);
            assert_eq!(e.layer, None, "Phase-1 ERC must not emit PCB layer: {:?}", e);
            assert!(
                e.refdes.is_some() || e.net.is_some(),
                "ERC violation missing structured target metadata: {:?}",
                e
            );
        }
        assert!(rep
            .erc_errors
            .iter()
            .any(|e| e.kind == ViolationKind::ErcSinglePinNet && e.refdes.as_deref() == Some("U1") && e.net.as_deref() == Some("VDD")));
        assert!(rep
            .erc_errors
            .iter()
            .any(|e| e.kind == ViolationKind::ErcMissingPowerSource && e.net.as_deref() == Some("VDD")));
        assert!(rep
            .erc_errors
            .iter()
            .any(|e| e.kind == ViolationKind::ErcPowerConflict && e.net.as_deref() == Some("BUS")));
        assert!(rep
            .erc_errors
            .iter()
            .any(|e| e.kind == ViolationKind::ErcShort && e.pad_id.as_deref() == Some("3")));
        assert!(rep
            .erc_errors
            .iter()
            .any(|e| e.kind == ViolationKind::ErcUnconnectedPin && e.pad_id.as_deref() == Some("4")));

        // Outline-free lints run in Phase-1 with pos=None
        let lcsc_w = rep
            .lint_warnings
            .iter()
            .find(|w| w.kind == ViolationKind::LintLcscInMpn)
            .expect("expected LintLcscInMpn in Phase-1");
        assert_eq!(lcsc_w.pos, None);
        assert_eq!(lcsc_w.refdes.as_deref(), Some("U1"));

        let hv_w = rep
            .lint_warnings
            .iter()
            .find(|w| w.kind == ViolationKind::LintHighVoltageCoated)
            .expect("expected LintHighVoltageCoated in Phase-1");
        assert_eq!(hv_w.net.as_deref(), Some("BUS"));
    }

    #[test]
    fn test_phase2_decoupling_dedup_between_presence_and_loop() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(tracera_core::BoardOutline::rect(
            40_000_000,
            40_000_000,
            1_600_000,
            1,
        )));
        let mut u1 = comp("U1", "QFN-16", "MCU", &["1", "2", "3", "4"]);
        u1.pos = Pt::new(10_000_000, 10_000_000);
        add_comp(&mut st, u1);
        add_net(&mut st, "3V3", &[("U1", "1"), ("U1", "3")], true, None);
        add_net(&mut st, "GND", &[("U1", "2"), ("U1", "4")], false, None);

        // Missing cap in Phase-2: CircuitIcDecouplingPresence fires, LintDecouplingLoop does NOT!
        let rep = crate::verify_board(&st);
        assert_eq!(rep.mode, VerifyMode::Board);
        assert!(rep
            .lint_warnings
            .iter()
            .any(|w| w.kind == ViolationKind::CircuitIcDecouplingPresence));
        assert!(
            !rep.lint_warnings
                .iter()
                .any(|w| w.kind == ViolationKind::LintDecouplingLoop),
            "LintDecouplingLoop must not duplicate CircuitIcDecouplingPresence when no cap exists"
        );

        // Add a distant cap (> 9mm away): LintDecouplingLoop fires, CircuitIcDecouplingPresence does NOT!
        let mut c1 = comp("C1", "CAP_0603", "100nF", &["1", "2"]);
        c1.pos = Pt::new(30_000_000, 30_000_000);
        add_comp(&mut st, c1);
        Arc::make_mut(&mut st.nets)
            .get_mut("3V3")
            .unwrap()
            .pads
            .push(PadRef::new("C1", "1"));
        Arc::make_mut(&mut st.nets)
            .get_mut("GND")
            .unwrap()
            .pads
            .push(PadRef::new("C1", "2"));

        let rep2 = crate::verify_board(&st);
        assert!(!rep2
            .lint_warnings
            .iter()
            .any(|w| w.kind == ViolationKind::CircuitIcDecouplingPresence));
        assert!(rep2
            .lint_warnings
            .iter()
            .any(|w| w.kind == ViolationKind::LintDecouplingLoop));
    }

    #[test]
    fn test_usb_c_shared_resistor_and_24v_pd_vbus_and_gpio_led() {
        // 1. USB-C CC1 & CC2 coupled through one shared resistor + 24V USB-PD VBUS (no false power short!)
        let mut st = BoardState::new();
        let mut j1 = comp(
            "J1",
            "USB_C_Receptacle_HRO_TYPE-C-31-M-12",
            "USB-C",
            &["A4B9", "A1B12", "A5", "B5"],
        );
        j1.pin_aliases.insert("VBUS".into(), vec!["A4B9".into()]);
        j1.pin_aliases.insert("GND".into(), vec!["A1B12".into()]);
        j1.pin_aliases.insert("CC1".into(), vec!["A5".into()]);
        j1.pin_aliases.insert("CC2".into(), vec!["B5".into()]);
        let r_shared = comp("R_SH", "RES_0603", "5.1k", &["1", "2"]);
        let mut u_reg = comp("U_REG", "DPAK", "REG_5V_DPAK", &["1", "2", "3"]);
        u_reg.pin_aliases.insert("VIN".into(), vec!["1".into()]);
        u_reg.pin_aliases.insert("VOUT".into(), vec!["2".into()]);
        u_reg.pin_aliases.insert("GND".into(), vec!["3".into()]);
        // GPIO-driven resistorless LED AND rail-to-GND resistorless LED with unrelated pullup on 3V3
        let u_mcu = comp("U_MCU", "QFN-16", "MCU", &["1", "2", "3"]);
        let mut d_gpio = comp("D_GPIO", "LED_0603", "red", &["1", "2"]);
        d_gpio.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_gpio.pin_aliases.insert("K".into(), vec!["2".into()]);
        let mut d_rail = comp("D_RAIL", "LED_0603", "green", &["1", "2"]);
        d_rail.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_rail.pin_aliases.insert("K".into(), vec!["2".into()]);
        let r_unrelated = comp("R_PU", "RES_0603", "10k", &["1", "2"]);
        let c_dec = comp("C_DEC", "CAP_0603", "100nF", &["1", "2"]);

        add_comp(&mut st, j1);
        add_comp(&mut st, r_shared);
        add_comp(&mut st, u_reg);
        add_comp(&mut st, u_mcu);
        add_comp(&mut st, d_gpio);
        add_comp(&mut st, d_rail);
        add_comp(&mut st, r_unrelated);
        add_comp(&mut st, c_dec);

        add_net(&mut st, "VBUS", &[("J1", "A4B9"), ("U_REG", "1")], true, Some(24_000));
        add_net(
            &mut st,
            "3V3",
            &[("U_REG", "2"), ("U_MCU", "1"), ("D_RAIL", "1"), ("R_PU", "1"), ("C_DEC", "1")],
            true,
            None,
        );
        add_net(&mut st, "CC1", &[("J1", "A5"), ("R_SH", "1")], false, None);
        add_net(&mut st, "CC2", &[("J1", "B5"), ("R_SH", "2")], false, None);
        add_net(&mut st, "GPIO_LED", &[("U_MCU", "3"), ("D_GPIO", "1")], false, None);
        add_net(&mut st, "SIG_PU", &[("R_PU", "2")], false, None);
        add_net(
            &mut st,
            "GND",
            &[("J1", "A1B12"), ("U_REG", "3"), ("U_MCU", "2"), ("D_GPIO", "2"), ("D_RAIL", "2"), ("C_DEC", "2")],
            false,
            None,
        );

        let rep = crate::verify_board(&st);
        assert!(
            !rep.erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "24V USB-PD VBUS must not false-fire CircuitPowerDomainShort: {:?}",
            rep.erc_errors
        );
        assert!(rep
            .erc_errors
            .iter()
            .any(|e| e.kind == ViolationKind::CircuitUsbCcShort && e.refdes.as_deref() == Some("R_SH")));
        let led_cur_refs: BTreeSet<_> = rep
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::CircuitLedCurrentLimit)
            .filter_map(|w| w.refdes.as_deref())
            .collect();
        assert!(led_cur_refs.contains("D_GPIO"));
        assert!(led_cur_refs.contains("D_RAIL"));
    }

    #[test]
    fn test_kicad_plus_prefixed_power_rails_and_negative_preserved() {
        for (name, expected_mv) in [
            ("+3V3", 3_300),
            ("+3.3V", 3_300),
            ("+5V", 5_000),
            ("+12V", 12_000),
            ("+24V", 24_000),
            ("+1V8", 1_800),
        ] {
            assert_eq!(canonical_rail_voltage_mv(name, None), Some(expected_mv));
            let net = Net {
                name: name.into(),
                pads: Vec::new(),
                class: Default::default(),
                power_source: false,
            };
            assert!(is_power_rail_net(&net), "expected power rail for {name}");
        }
        // Negative rail must return signed -5000 mV (NOT +5000 mV!) and NOT be classified as a positive rail
        assert_eq!(canonical_rail_voltage_mv("-5V", None), Some(-5_000));
        let neg = Net {
            name: "-5V".into(),
            pads: Vec::new(),
            class: Default::default(),
            power_source: false,
        };
        assert!(!is_power_rail_net(&neg));

        // End-to-end circuit lint: +3V3 pin shorted to +5V net fires CircuitPowerDomainShort
        let mut st = BoardState::new();
        let mut u1 = comp("U1", "QFN-16", "MCU", &["1", "2"]);
        u1.pin_aliases.insert("+3V3".into(), vec!["1".into()]);
        u1.pin_aliases.insert("GND".into(), vec!["2".into()]);
        add_comp(&mut st, u1);
        add_net(&mut st, "+5V", &[("U1", "1")], false, None);
        add_net(&mut st, "GND", &[("U1", "2")], false, None);
        let rep = crate::verify_board(&st);
        assert!(
            rep.erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "expected CircuitPowerDomainShort for +3V3 pin on +5V net: {:?}",
            rep.erc_errors
        );
        assert!(
            rep.lint_warnings
                .iter()
                .any(|w| w.kind == ViolationKind::CircuitIcDecouplingPresence),
            "expected CircuitIcDecouplingPresence on +5V net: {:?}",
            rep.lint_warnings
        );
    }

    #[test]
    fn test_regulator_overvoltage_and_connector_overcurrent_are_hard_erc_errors() {
        let mut st = BoardState::new();
        // AMS1117-3.3 wired directly to 24V rail (exceeds 15V abs-max VIN!)
        let mut reg = comp("U_REG", "SOT-223", "AMS1117-3.3", &["1", "2", "3", "4"]);
        reg.pin_aliases.insert("GND".into(), vec!["1".into()]);
        reg.pin_aliases.insert("VOUT".into(), vec!["2".into(), "4".into()]);
        reg.pin_aliases.insert("VIN".into(), vec!["3".into()]);
        add_comp(&mut st, reg);

        // JST-SH 4-pin connector wired to a 4A 24V net (exceeds 1.0A rating!)
        let j_led = comp("J_LED", "JST_SH_SM04B-SRSS-TB", "JST-SH-4", &["1", "2", "3", "4"]);
        add_comp(&mut st, j_led);

        add_net(&mut st, "24V", &[("U_REG", "3"), ("J_LED", "1")], true, Some(24_000));
        Arc::make_mut(&mut st.nets)
            .get_mut("24V")
            .unwrap()
            .class
            .current_ma = Some(4_000);
        add_net(&mut st, "3V3", &[("U_REG", "2"), ("U_REG", "4")], false, Some(3_300));
        add_net(&mut st, "GND", &[("U_REG", "1"), ("J_LED", "2")], false, None);

        let rep = crate::verify_board(&st);
        let reg_err = rep.erc_errors.iter().any(|e| {
            e.kind == ViolationKind::CircuitVoltageDerating
                && e.refdes.as_deref() == Some("U_REG")
        });
        let conn_err = rep.erc_errors.iter().any(|e| {
            e.kind == ViolationKind::CircuitVoltageDerating
                && e.refdes.as_deref() == Some("J_LED")
        });
        assert!(reg_err, "expected hard ERC error for AMS1117 on 24V: {:?}", rep.erc_errors);
        assert!(conn_err, "expected hard ERC error for JST-SH on 4A net: {:?}", rep.erc_errors);
    }

    #[test]
    fn test_diode_forward_and_mosfet_ds_rail_shorts_are_hard_erc_errors() {
        let mut st = BoardState::new();
        // Forward-biased unidirectional TVS across 24V -> GND
        let mut d_bad = comp("D1", "SMB", "SMBJ33A", &["1", "2"]);
        d_bad.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_bad.pin_aliases.insert("K".into(), vec!["2".into()]);
        add_comp(&mut st, d_bad);

        // Properly reverse-biased TVS across 24V -> GND (must NOT fire)
        let mut d_ok = comp("D2", "SMB", "SMBJ33A", &["1", "2"]);
        d_ok.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_ok.pin_aliases.insert("K".into(), vec!["2".into()]);
        add_comp(&mut st, d_ok);

        // MOSFET D-S shorted directly across 24V <-> GND
        let mut q_bad = comp("Q4", "DPAK", "IRF4905", &["1", "2", "3"]);
        q_bad.pin_aliases.insert("G".into(), vec!["1".into()]);
        q_bad.pin_aliases.insert("D".into(), vec!["2".into()]);
        q_bad.pin_aliases.insert("S".into(), vec!["3".into()]);
        add_comp(&mut st, q_bad);

        // Properly wired low-side MOSFET (D -> LED_R load, S -> GND; must NOT fire)
        let mut q_ok = comp("Q1", "DPAK", "IRL540N", &["1", "2", "3"]);
        q_ok.pin_aliases.insert("G".into(), vec!["1".into()]);
        q_ok.pin_aliases.insert("D".into(), vec!["2".into()]);
        q_ok.pin_aliases.insert("S".into(), vec!["3".into()]);
        add_comp(&mut st, q_ok);

        add_net(&mut st, "24V", &[("D1", "1"), ("D2", "2"), ("Q4", "2")], true, Some(24_000));
        add_net(&mut st, "GND", &[("D1", "2"), ("D2", "1"), ("Q4", "3"), ("Q1", "3")], false, None);
        add_net(&mut st, "LED_R", &[("Q1", "2")], false, None);

        let rep = crate::verify_board(&st);
        let refs: BTreeSet<_> = rep
            .erc_errors
            .iter()
            .filter(|e| e.kind == ViolationKind::CircuitPowerDomainShort)
            .filter_map(|e| e.refdes.as_deref())
            .collect();
        assert!(refs.contains("D1"), "expected forward-biased D1 error: {:?}", rep.erc_errors);
        assert!(refs.contains("Q4"), "expected D-S shorted Q4 error: {:?}", rep.erc_errors);
        assert!(!refs.contains("D2"), "reverse-biased D2 must not fire: {:?}", rep.erc_errors);
        assert!(!refs.contains("Q1"), "low-side Q1 must not fire: {:?}", rep.erc_errors);
    }

    #[test]
    fn test_r3_a4_circuit_lint_hardening() {
        // 1. parse_passive_voltage_rating_mv scans ALL tokens including '-' delimiter
        assert_eq!(parse_passive_voltage_rating_mv("16V_10uF"), Some(16_000));
        assert_eq!(parse_passive_voltage_rating_mv("10uF-16V"), Some(16_000));

        // 2. Multi-underscore & signed negative rails + USB-PD VBUS returns net_class_voltage_mv
        assert_eq!(canonical_rail_voltage_mv("VDD_3V3_ANA", None), Some(3_300));
        assert_eq!(canonical_rail_voltage_mv("PWR_MAIN_12V", None), Some(12_000));
        assert_eq!(canonical_rail_voltage_mv("-5V", None), Some(-5_000));
        assert_eq!(canonical_rail_voltage_mv("NEG_12V_ANA", None), Some(-12_000));
        assert_eq!(canonical_rail_voltage_mv("3V3_EN", None), None);
        assert_eq!(canonical_rail_voltage_mv("5V_PG", None), None);
        assert_eq!(canonical_rail_voltage_mv("VBUS", Some(20_000)), Some(20_000));

        // 3. 0R resistor bridge collapses power_domain_shorts (3V3 <-> 5V) and SOT-23 regulator_bypass (IN/OUT)
        let mut st_0r = BoardState::new();
        let r0 = comp("R0", "RES_0603", "0R", &["1", "2"]);
        let mut u_ldo = comp("U_LDO", "SOT-23", "AP2112K-3.3", &["1", "2", "3"]);
        u_ldo.pin_aliases.insert("IN".into(), vec!["1".into()]);
        u_ldo.pin_aliases.insert("GND".into(), vec!["2".into()]);
        u_ldo.pin_aliases.insert("OUT".into(), vec!["3".into()]);
        add_comp(&mut st_0r, r0);
        add_comp(&mut st_0r, u_ldo);
        add_net(&mut st_0r, "5V", &[("U_LDO", "1"), ("R0", "1")], true, None);
        add_net(&mut st_0r, "3V3", &[("U_LDO", "3"), ("R0", "2")], false, None);
        add_net(&mut st_0r, "GND", &[("U_LDO", "2")], false, None);
        let rep_0r = crate::verify_board(&st_0r);
        assert!(
            rep_0r.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "0R bridge between 5V and 3V3 must fail CircuitPowerDomainShort: {:?}",
            rep_0r.erc_errors
        );
        assert!(
            rep_0r.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitRegulatorBypass && e.refdes.as_deref() == Some("U_LDO")),
            "0R bridge across SOT-23 LDO IN/OUT must fail CircuitRegulatorBypass: {:?}",
            rep_0r.erc_errors
        );

        // 4. Diode forward-short: SOD123 lowercase anode/cathode, non-TVS CA NOT exempt,
        //    TVS SMBJ24CA exempt, and positive-to-positive V(A)=12V > V(K)=3V3 + 1V flagged!
        let mut st_dm = BoardState::new();
        let mut d_ca = comp("D_NONTVS", "SOD123", "BAV99CA", &["1", "2"]);
        d_ca.pin_aliases.insert("anode".into(), vec!["1".into()]);
        d_ca.pin_aliases.insert("cathode".into(), vec!["2".into()]);
        let mut d_tvs_bi = comp("D_TVSBI", "DO-214AA", "SMBJ24CA", &["1", "2"]);
        d_tvs_bi.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_tvs_bi.pin_aliases.insert("K".into(), vec!["2".into()]);
        let mut d_pos = comp("D_POS", "SOT-23", "BAT54", &["1", "2", "3"]);
        d_pos.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_pos.pin_aliases.insert("K".into(), vec!["2".into()]);
        // 8-pin SOIC-8 MOSFET shorting 12V <-> 3V3 across D-S
        let mut q_soic = comp("Q_BIG", "SOIC-8", "AO4407", &["1", "2", "3", "4", "5", "6", "7", "8"]);
        q_soic.pin_aliases.insert("S".into(), vec!["1".into(), "2".into(), "3".into()]);
        q_soic.pin_aliases.insert("G".into(), vec!["4".into()]);
        q_soic.pin_aliases.insert("D".into(), vec!["5".into(), "6".into(), "7".into(), "8".into()]);
        add_comp(&mut st_dm, d_ca);
        add_comp(&mut st_dm, d_tvs_bi);
        add_comp(&mut st_dm, d_pos);
        add_comp(&mut st_dm, q_soic);
        add_net(&mut st_dm, "12V", &[("D_NONTVS", "1"), ("D_TVSBI", "1"), ("D_POS", "1"), ("Q_BIG", "5")], true, None);
        add_net(&mut st_dm, "3V3", &[("D_POS", "2"), ("Q_BIG", "1")], true, None);
        add_net(&mut st_dm, "GND", &[("D_NONTVS", "2"), ("D_TVSBI", "2")], false, None);
        let rep_dm = crate::verify_board(&st_dm);
        let dm_refs: BTreeSet<_> = rep_dm
            .erc_errors
            .iter()
            .filter(|e| e.kind == ViolationKind::CircuitPowerDomainShort)
            .filter_map(|e| e.refdes.as_deref())
            .collect();
        assert!(dm_refs.contains("D_NONTVS"), "non-TVS BAV99CA must NOT be exempted: {:?}", rep_dm.erc_errors);
        assert!(!dm_refs.contains("D_TVSBI"), "bidirectional TVS SMBJ24CA must be exempted: {:?}", rep_dm.erc_errors);
        assert!(dm_refs.contains("D_POS"), "SOT-23 diode 12V(A) -> 3V3(K) must fire: {:?}", rep_dm.erc_errors);
        assert!(dm_refs.contains("Q_BIG"), "SOIC-8 MOSFET D(12V) <-> S(3V3) must fire: {:?}", rep_dm.erc_errors);

        // 5. Conservative abs-max inference: STM32 on 5V & AP2112 on 12V -> hard ERC errors!
        let mut st_abs = BoardState::new();
        let u_mcu = comp("U_STM", "LQFP-32", "STM32G030", &["1", "2"]);
        let u_reg = comp("U_AP", "SOT-23-5", "AP2112K-3.3", &["1", "2", "3", "4", "5"]);
        add_comp(&mut st_abs, u_mcu);
        add_comp(&mut st_abs, u_reg);
        add_net(&mut st_abs, "5V", &[("U_STM", "1")], true, None);
        add_net(&mut st_abs, "12V", &[("U_AP", "1")], true, None);
        add_net(&mut st_abs, "GND", &[("U_STM", "2"), ("U_AP", "2")], false, None);
        let rep_abs = crate::verify_board(&st_abs);
        let abs_refs: BTreeSet<_> = rep_abs
            .erc_errors
            .iter()
            .filter(|e| e.kind == ViolationKind::CircuitVoltageDerating)
            .filter_map(|e| e.refdes.as_deref())
            .collect();
        assert!(abs_refs.contains("U_STM"), "STM32 on 5V must fail abs-max as Error: {:?}", rep_abs.erc_errors);
        assert!(abs_refs.contains("U_AP"), "AP2112 on 12V must fail abs-max as Error: {:?}", rep_abs.erc_errors);

        // 6. CircuitUsbCcPulldown: random MCU on CC1 does NOT exempt; valid DFP 56k Rp pull-up to 5V DOES exempt!
        let mut st_cc = BoardState::new();
        let j_usb = comp("J_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "USB-C", &["A4B9", "A1B12", "A5", "B5"]);
        let u_not_pd = comp("U_MCU", "QFN-24", "STM32F103", &["1", "2", "3", "4"]);
        let r_rp = comp("R_RP", "RES_0603", "56k", &["1", "2"]);
        add_comp(&mut st_cc, j_usb);
        add_comp(&mut st_cc, u_not_pd);
        add_comp(&mut st_cc, r_rp);
        add_net(&mut st_cc, "5V", &[("J_USB", "A4B9"), ("R_RP", "1")], true, None);
        add_net(&mut st_cc, "CC1", &[("J_USB", "A5"), ("U_MCU", "1")], false, None);
        add_net(&mut st_cc, "CC2", &[("J_USB", "B5"), ("R_RP", "2")], false, None);
        add_net(&mut st_cc, "GND", &[("J_USB", "A1B12"), ("U_MCU", "2")], false, None);
        let rep_cc = crate::verify_board(&st_cc);
        let cc_warns: Vec<_> = rep_cc
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::CircuitUsbCcPulldown)
            .collect();
        assert_eq!(cc_warns.len(), 1, "STM32 on CC1 must warn while 56k DFP Rp on CC2 passes: {:?}", cc_warns);
        assert_eq!(cc_warns[0].pad_id.as_deref(), Some("A5"));

        // 7. CircuitLedCurrentLimit: 1m resistor fails, unrelated pullup on GPIO-driven LED fails,
        //    series LED string passes, low-side MOSFET sink resistor passes!
        let mut st_led = BoardState::new();
        let d_1m = comp("D_1M", "LED_0603", "red", &["1", "2"]);
        let r_1m = comp("R_1M", "RES_0603", "1m", &["1", "2"]);
        let u_g = comp("U_G", "QFN-16", "MCU", &["1", "2", "3"]);
        let d_gpu = comp("D_GPU", "LED_0603", "red", &["1", "2"]);
        let r_gpu = comp("R_GPU", "RES_0603", "10k", &["1", "2"]);
        let d_s1 = comp("D_S1", "LED_0603", "green", &["1", "2"]);
        let d_s2 = comp("D_S2", "LED_0603", "green", &["1", "2"]);
        let r_ser = comp("R_SER", "RES_0603", "330R", &["1", "2"]);
        let d_fet = comp("D_FET", "LED_0603", "blue", &["1", "2"]);
        let mut q_low = comp("Q_LOW", "SOT-23", "2N7002", &["1", "2", "3"]);
        q_low.pin_aliases.insert("G".into(), vec!["1".into()]);
        q_low.pin_aliases.insert("S".into(), vec!["2".into()]);
        q_low.pin_aliases.insert("D".into(), vec!["3".into()]);
        let r_sink = comp("R_SINK", "RES_0603", "330R", &["1", "2"]);
        add_comp(&mut st_led, d_1m);
        add_comp(&mut st_led, r_1m);
        add_comp(&mut st_led, u_g);
        add_comp(&mut st_led, d_gpu);
        add_comp(&mut st_led, r_gpu);
        add_comp(&mut st_led, d_s1);
        add_comp(&mut st_led, d_s2);
        add_comp(&mut st_led, r_ser);
        add_comp(&mut st_led, d_fet);
        add_comp(&mut st_led, q_low);
        add_comp(&mut st_led, r_sink);
        add_net(&mut st_led, "5V", &[("R_1M", "1"), ("R_GPU", "1"), ("D_S1", "1"), ("D_FET", "1")], true, None);
        add_net(&mut st_led, "N_1M", &[("R_1M", "2"), ("D_1M", "1")], false, None);
        add_net(&mut st_led, "N_GPU", &[("U_G", "3"), ("D_GPU", "1"), ("R_GPU", "2")], false, None);
        add_net(&mut st_led, "N_MID", &[("D_S1", "2"), ("D_S2", "1")], false, None);
        add_net(&mut st_led, "N_SR", &[("D_S2", "2"), ("R_SER", "1")], false, None);
        add_net(&mut st_led, "N_FD", &[("D_FET", "2"), ("Q_LOW", "3")], false, None);
        add_net(&mut st_led, "N_FS", &[("Q_LOW", "2"), ("R_SINK", "1")], false, None);
        add_net(&mut st_led, "GND", &[("D_1M", "2"), ("U_G", "2"), ("D_GPU", "2"), ("R_SER", "2"), ("R_SINK", "2")], false, None);
        let rep_led = crate::verify_board(&st_led);
        let led_refs: BTreeSet<_> = rep_led
            .lint_warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::CircuitLedCurrentLimit)
            .filter_map(|w| w.refdes.as_deref())
            .collect();
        assert!(led_refs.contains("D_1M"), "1mOhm resistor must fail CircuitLedCurrentLimit: {:?}", led_refs);
        assert!(led_refs.contains("D_GPU"), "unrelated pullup on GPIO-driven LED must fail: {:?}", led_refs);
        assert!(!led_refs.contains("D_S1"), "series LED string D_S1 must pass: {:?}", led_refs);
        assert!(!led_refs.contains("D_S2"), "series LED string D_S2 must pass: {:?}", led_refs);
        assert!(!led_refs.contains("D_FET"), "low-side MOSFET sink resistor LED must pass: {:?}", led_refs);
    }

    #[test]
    fn r4_mosfet_low_side_load_vs_real_rail_short() {
        // Low-side N-MOSFET switching LED_R (class voltage=24V, NOT power_source) to GND must NOT false-fire.
        let mut st = BoardState::new();
        let mut q_r = comp("Q_R", "SOT-23", "AO3400", &["1", "2", "3"]);
        q_r.pin_aliases.insert("G".into(), vec!["1".into()]);
        q_r.pin_aliases.insert("S".into(), vec!["2".into()]);
        q_r.pin_aliases.insert("D".into(), vec!["3".into()]);
        let mut q_bad = comp("Q_BAD", "SOT-23", "AO3400", &["1", "2", "3"]);
        q_bad.pin_aliases.insert("G".into(), vec!["1".into()]);
        q_bad.pin_aliases.insert("S".into(), vec!["2".into()]);
        q_bad.pin_aliases.insert("D".into(), vec!["3".into()]);
        let mut q_r2r = comp("Q_R2R", "SOT-23", "AO3400", &["1", "2", "3"]);
        q_r2r.pin_aliases.insert("G".into(), vec!["1".into()]);
        q_r2r.pin_aliases.insert("S".into(), vec!["2".into()]);
        q_r2r.pin_aliases.insert("D".into(), vec!["3".into()]);
        add_comp(&mut st, q_r);
        add_comp(&mut st, q_bad);
        add_comp(&mut st, q_r2r);
        add_net(&mut st, "LED_R", &[("Q_R", "3")], false, Some(24_000));
        add_net(&mut st, "24V", &[("Q_BAD", "3")], false, None);
        add_net(&mut st, "12V", &[("Q_R2R", "3")], true, None);
        add_net(&mut st, "3V3", &[("Q_R2R", "2")], true, None);
        add_net(&mut st, "GND", &[("Q_R", "2"), ("Q_BAD", "2")], false, None);
        let rep = crate::verify_board(&st);
        let short_refs: BTreeSet<_> = rep
            .erc_errors
            .iter()
            .filter(|e| e.kind == ViolationKind::CircuitPowerDomainShort)
            .filter_map(|e| e.refdes.as_deref())
            .collect();
        assert!(!short_refs.contains("Q_R"), "low-side LED_R MOSFET must not false-fire: {:?}", rep.erc_errors);
        assert!(short_refs.contains("Q_BAD"), "MOSFET D=24V S=GND must fail CircuitPowerDomainShort");
        assert!(short_refs.contains("Q_R2R"), "MOSFET D=12V S=3V3 must fail CircuitPowerDomainShort");
    }

    #[test]
    fn r4_zero_ohm_bridges_and_dpak_led_sink() {
        for (refd, fp, val) in [
            ("R1", "RES_0603", "0Ohm"),
            ("R1", "RES_0603", "0\u{2126}"),
            ("R1", "RES_0603", "0\u{03A9}"),
            ("R1", "RES_0603", "R0"),
            ("R1", "RES_0603", "0.001R"),
            ("R1", "RES_0603", "0R001"),
            ("R1", "RES_0603", "1mR"),
            ("FB1", "IND_0603", "0R"),
            ("JP1", "JP", "0R"),
        ] {
            let mut st = BoardState::new();
            add_comp(&mut st, comp(refd, fp, val, &["1", "2"]));
            add_net(&mut st, "3V3", &[(refd, "1")], true, None);
            add_net(&mut st, "5V", &[(refd, "2")], true, None);
            let rep = crate::verify_board(&st);
            assert!(
                rep.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
                "{refd} ({fp}, {val:?}) must collapse and fail CircuitPowerDomainShort: {:?}",
                rep.erc_errors
            );
        }

        // 3-pad 0R jumper bridging 3V3, 5V, GND
        let mut st3 = BoardState::new();
        add_comp(&mut st3, comp("R1", "R3P", "0R", &["1", "2", "3"]));
        add_net(&mut st3, "3V3", &[("R1", "1")], true, None);
        add_net(&mut st3, "5V", &[("R1", "2")], true, None);
        add_net(&mut st3, "GND", &[("R1", "3")], false, None);
        let rep3 = crate::verify_board(&st3);
        assert!(
            rep3.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "3-pad 0R bridge must fail CircuitPowerDomainShort: {:?}",
            rep3.erc_errors
        );

        // DPAK low-side MOSFET with 330R source sink resistor to GND -> zero CircuitLedCurrentLimit warning
        let mut st_dpak = BoardState::new();
        let d1 = comp("D1", "LED_0603", "green", &["1", "2"]);
        let mut q1 = comp("Q1", "DPAK", "IRL540N", &["1", "2", "3"]);
        q1.pin_aliases.insert("G".into(), vec!["1".into()]);
        q1.pin_aliases.insert("D".into(), vec!["2".into()]);
        q1.pin_aliases.insert("S".into(), vec!["3".into()]);
        let r1 = comp("R1", "RES_0603", "330R", &["1", "2"]);
        add_comp(&mut st_dpak, d1);
        add_comp(&mut st_dpak, q1);
        add_comp(&mut st_dpak, r1);
        add_net(&mut st_dpak, "5V", &[("D1", "1")], true, None);
        add_net(&mut st_dpak, "LED_K", &[("D1", "2"), ("Q1", "2")], false, None);
        add_net(&mut st_dpak, "SRC", &[("Q1", "3"), ("R1", "1")], false, None);
        add_net(&mut st_dpak, "GND", &[("R1", "2")], false, None);
        let rep_dpak = crate::verify_board(&st_dpak);
        assert!(
            !rep_dpak.lint_warnings.iter().any(|w| w.kind == ViolationKind::CircuitLedCurrentLimit),
            "DPAK low-side MOSFET with 330R sink resistor must not warn: {:?}",
            rep_dpak.lint_warnings
        );
    }

    #[test]
    fn r5_zero_ohm_micro_kelvin_parallel_jumpers_and_fb_tokens() {
        // 1. Micro-ohm parsing (ASCII u, U+00B5 micro sign, U+03BC Greek mu) and non-resistance rejection.
        assert!((parse_resistance_ohms("100uR").unwrap() - 1e-4).abs() < 1e-12);
        assert!((parse_resistance_ohms("100\u{00B5}R").unwrap() - 1e-4).abs() < 1e-12);
        assert!((parse_resistance_ohms("100\u{03BC}R").unwrap() - 1e-4).abs() < 1e-12);
        assert!((parse_resistance_ohms("500uOhm").unwrap() - 5e-4).abs() < 1e-12);
        assert_eq!(parse_resistance_ohms("100uF"), None);
        assert_eq!(parse_resistance_ohms("10uH"), None);

        // 2. Micro-ohm resistors, JP*/SJ* semantic jumpers, and multi-token FB*/L* DCRs.
        for (refd, fp, val) in [
            ("R1", "RES_0603", "100uR"),
            ("R1", "RES_0603", "100\u{00B5}R"),
            ("R1", "RES_0603", "100\u{03BC}R"),
            ("R1", "RES_0603", "500uOhm"),
            ("JP1", "JP_2P", "JUMPER"),
            ("JP2", "JP_2P", "shunt"),
            ("SJ1", "SJ_2P", "SHORT"),
            ("SJ2", "SJ_2P", "Solder_Jumper"),
            ("JP3", "JP_2P", "0R_BRIDGE"),
            ("FB1", "IND_0603", "600R 0.05R"),
            ("FB2", "IND_0603", "600R, 50m\u{03A9}"),
            ("L1", "IND_0603", "10uH / 0.05Ohm"),
        ] {
            let mut st = BoardState::new();
            add_comp(&mut st, comp(refd, fp, val, &["1", "2"]));
            add_net(&mut st, "3V3", &[(refd, "1")], true, None);
            add_net(&mut st, "5V", &[(refd, "2")], true, None);
            let rep = crate::verify_board(&st);
            assert!(
                rep.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
                "{refd} ({fp}, {val:?}) must collapse and fail CircuitPowerDomainShort: {:?}",
                rep.erc_errors
            );
        }

        // Normal inductors / caps must NOT collapse rails.
        for (refd, fp, val) in [
            ("L1", "IND_0603", "10uH"),
            ("FB1", "IND_0603", "600R 2A"),
            ("C1", "CAP_0603", "100uF"),
        ] {
            let mut st = BoardState::new();
            add_comp(&mut st, comp(refd, fp, val, &["1", "2"]));
            add_net(&mut st, "3V3", &[(refd, "1")], true, None);
            add_net(&mut st, "5V", &[(refd, "2")], true, None);
            let rep = crate::verify_board(&st);
            assert!(
                !rep.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
                "{refd} ({fp}, {val:?}) must NOT false-fire CircuitPowerDomainShort: {:?}",
                rep.erc_errors
            );
        }

        // 3. 4-pad Kelvin 1mR current-sense shunt bridging 3V3 and 5V.
        let mut st_k = BoardState::new();
        add_comp(&mut st_k, comp("R1", "RES_2512_KELVIN", "1mR", &["1", "2", "3", "4"]));
        add_net(&mut st_k, "3V3", &[("R1", "1"), ("R1", "3")], true, None);
        add_net(&mut st_k, "5V", &[("R1", "2"), ("R1", "4")], true, None);
        let rep_k = crate::verify_board(&st_k);
        assert!(
            rep_k.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "4-pad Kelvin 1mR shunt must fail CircuitPowerDomainShort: {:?}",
            rep_k.erc_errors
        );

        // 4. Parallel equivalent resistance: 0.2R || 0.2R = 0.1R -> MUST collapse; 0.25R || 0.25R = 0.125R -> MUST NOT.
        let mut st_par = BoardState::new();
        add_comp(&mut st_par, comp("R1", "RES_0603", "0.2R", &["1", "2"]));
        add_comp(&mut st_par, comp("R2", "RES_0603", "0.2R", &["1", "2"]));
        add_net(&mut st_par, "3V3", &[("R1", "1"), ("R2", "1")], true, None);
        add_net(&mut st_par, "5V", &[("R1", "2"), ("R2", "2")], true, None);
        let rep_par = crate::verify_board(&st_par);
        assert!(
            rep_par.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "0.2R || 0.2R = 0.1R must collapse and fail CircuitPowerDomainShort: {:?}",
            rep_par.erc_errors
        );

        let mut st_par_ok = BoardState::new();
        add_comp(&mut st_par_ok, comp("R1", "RES_0603", "0.25R", &["1", "2"]));
        add_comp(&mut st_par_ok, comp("R2", "RES_0603", "0.25R", &["1", "2"]));
        add_net(&mut st_par_ok, "3V3", &[("R1", "1"), ("R2", "1")], true, None);
        add_net(&mut st_par_ok, "5V", &[("R1", "2"), ("R2", "2")], true, None);
        let rep_par_ok = crate::verify_board(&st_par_ok);
        assert!(
            !rep_par_ok.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "0.25R || 0.25R = 0.125R must NOT collapse: {:?}",
            rep_par_ok.erc_errors
        );
    }

    #[test]
    fn r6_zero_ohm_groups_bypasses_and_value_token_parsing() {
        // 1. byp1_0R_plus_par_0p2: 0R (3V3-M) + 0.2R (3V3-5V) + 0.2R (M-5V) -> 0.10R
        let mut st1 = BoardState::new();
        add_comp(&mut st1, comp("JP1", "RES_0603", "0R", &["1", "2"]));
        add_comp(&mut st1, comp("R1", "RES_0603", "0.2R", &["1", "2"]));
        add_comp(&mut st1, comp("R2", "RES_0603", "0.2R", &["1", "2"]));
        add_net(&mut st1, "3V3", &[("JP1", "1"), ("R1", "1")], true, None);
        add_net(&mut st1, "M", &[("JP1", "2"), ("R2", "1")], false, None);
        add_net(&mut st1, "5V", &[("R1", "2"), ("R2", "2")], true, None);
        let rep1 = crate::verify_board(&st1);
        assert!(
            rep1.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "byp1_0R_plus_par_0p2 must fail CircuitPowerDomainShort: {:?}",
            rep1.erc_errors
        );

        // 2. byp10_0R_plus_3x_0p3R: 0R (3V3-M1) + 0R (3V3-M2) + 3x0.3R -> 0.10R
        let mut st10 = BoardState::new();
        add_comp(&mut st10, comp("JP1", "RES_0603", "0R", &["1", "2"]));
        add_comp(&mut st10, comp("JP2", "RES_0603", "0R", &["1", "2"]));
        add_comp(&mut st10, comp("R1", "RES_0603", "0.3R", &["1", "2"]));
        add_comp(&mut st10, comp("R2", "RES_0603", "0.3R", &["1", "2"]));
        add_comp(&mut st10, comp("R3", "RES_0603", "0.3R", &["1", "2"]));
        add_net(&mut st10, "3V3", &[("JP1", "1"), ("JP2", "1"), ("R2", "1")], true, None);
        add_net(&mut st10, "M1", &[("JP1", "2"), ("R1", "1")], false, None);
        add_net(&mut st10, "M2", &[("JP2", "2"), ("R3", "1")], false, None);
        add_net(&mut st10, "5V", &[("R1", "2"), ("R2", "2"), ("R3", "2")], true, None);
        let rep10 = crate::verify_board(&st10);
        assert!(
            rep10.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "byp10_0R_plus_3x_0p3R must fail CircuitPowerDomainShort: {:?}",
            rep10.erc_errors
        );

        // 3. byp2_3x_series_0p15_par: 3 x (0.15R + 0.15R) in parallel -> 0.10R
        let mut st2 = BoardState::new();
        add_comp(&mut st2, comp("R1a", "RES_0603", "0.15R", &["1", "2"]));
        add_comp(&mut st2, comp("R1b", "RES_0603", "0.15R", &["1", "2"]));
        add_comp(&mut st2, comp("R2a", "RES_0603", "0.15R", &["1", "2"]));
        add_comp(&mut st2, comp("R2b", "RES_0603", "0.15R", &["1", "2"]));
        add_comp(&mut st2, comp("R3a", "RES_0603", "0.15R", &["1", "2"]));
        add_comp(&mut st2, comp("R3b", "RES_0603", "0.15R", &["1", "2"]));
        add_net(&mut st2, "3V3", &[("R1a", "1"), ("R2a", "1"), ("R3a", "1")], true, None);
        add_net(&mut st2, "M1", &[("R1a", "2"), ("R1b", "1")], false, None);
        add_net(&mut st2, "M2", &[("R2a", "2"), ("R2b", "1")], false, None);
        add_net(&mut st2, "M3", &[("R3a", "2"), ("R3b", "1")], false, None);
        add_net(&mut st2, "5V", &[("R1b", "2"), ("R2b", "2"), ("R3b", "2")], true, None);
        let rep2 = crate::verify_board(&st2);
        assert!(
            rep2.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "byp2_3x_series_0p15_par must fail CircuitPowerDomainShort: {:?}",
            rep2.erc_errors
        );

        // 4. Token delimiters and space-before-unit coalescing:
        //    byp4_FB_DCR_eq, byp5_FB_parens, byp7_100_space_uR, byp13_FB_space_omega.
        for (name, refd, fp, val) in [
            ("byp4_FB_DCR_eq", "FB1", "RES_0603", "600R DCR=0.05R"),
            ("byp5_FB_parens", "FB1", "RES_0603", "600R (0.05R)"),
            ("byp7_100_space_uR", "R1", "RES_0603", "100 uR"),
            ("byp13_FB_space_omega", "FB1", "RES_0603", "600R 0.05 \u{03A9}"),
            ("fb_space_momega", "FB1", "IND_0603", "600R [50 m\u{03A9}]"),
        ] {
            let mut st = BoardState::new();
            add_comp(&mut st, comp(refd, fp, val, &["1", "2"]));
            add_net(&mut st, "3V3", &[(refd, "1")], true, None);
            add_net(&mut st, "5V", &[(refd, "2")], true, None);
            let rep = crate::verify_board(&st);
            assert!(
                rep.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
                "{name} ({refd}, {val:?}) must fail CircuitPowerDomainShort: {:?}",
                rep.erc_errors
            );
        }

        // 5. Negative controls (zero false positives):
        //    2 x (0.15R + 0.15R) = 0.15R > 0.1R; 0R + (0.25R || 0.25R) = 0.125R > 0.1R;
        //    FB1 with DCR=0.5R; R1 = "200 mR".
        let mut st_2leg = BoardState::new();
        add_comp(&mut st_2leg, comp("R1a", "RES_0603", "0.15R", &["1", "2"]));
        add_comp(&mut st_2leg, comp("R1b", "RES_0603", "0.15R", &["1", "2"]));
        add_comp(&mut st_2leg, comp("R2a", "RES_0603", "0.15R", &["1", "2"]));
        add_comp(&mut st_2leg, comp("R2b", "RES_0603", "0.15R", &["1", "2"]));
        add_net(&mut st_2leg, "3V3", &[("R1a", "1"), ("R2a", "1")], true, None);
        add_net(&mut st_2leg, "M1", &[("R1a", "2"), ("R1b", "1")], false, None);
        add_net(&mut st_2leg, "M2", &[("R2a", "2"), ("R2b", "1")], false, None);
        add_net(&mut st_2leg, "5V", &[("R1b", "2"), ("R2b", "2")], true, None);
        assert!(
            !crate::verify_board(&st_2leg)
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "2 x (0.15R + 0.15R) = 0.15R must NOT collapse"
        );

        let mut st_par_ok = BoardState::new();
        add_comp(&mut st_par_ok, comp("JP1", "RES_0603", "0R", &["1", "2"]));
        add_comp(&mut st_par_ok, comp("R1", "RES_0603", "0.25R", &["1", "2"]));
        add_comp(&mut st_par_ok, comp("R2", "RES_0603", "0.25R", &["1", "2"]));
        add_net(&mut st_par_ok, "3V3", &[("JP1", "1"), ("R1", "1")], true, None);
        add_net(&mut st_par_ok, "M", &[("JP1", "2"), ("R2", "1")], false, None);
        add_net(&mut st_par_ok, "5V", &[("R1", "2"), ("R2", "2")], true, None);
        assert!(
            !crate::verify_board(&st_par_ok)
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "0R + (0.25R || 0.25R) = 0.125R must NOT collapse"
        );

        for (refd, fp, val) in [
            ("FB1", "IND_0603", "600R (DCR=0.5R)"),
            ("FB1", "IND_0603", "600R 2 A"),
            ("R1", "RES_0603", "200 mR"),
        ] {
            let mut st = BoardState::new();
            add_comp(&mut st, comp(refd, fp, val, &["1", "2"]));
            add_net(&mut st, "3V3", &[(refd, "1")], true, None);
            add_net(&mut st, "5V", &[(refd, "2")], true, None);
            assert!(
                !crate::verify_board(&st)
                    .erc_errors
                    .iter()
                    .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
                "{refd} ({val:?}) must NOT false-fire CircuitPowerDomainShort"
            );
        }
    }

    #[test]
    fn r7_a_exact_laplacian_mesh_and_token_component_blind_spots() {
        // 1. mesh_3node_0p14: triangle of 0.14R -> R_eq = 0.14 || 0.28 = 0.0933R <= 0.1R
        let mut st_tri = BoardState::new();
        add_comp(&mut st_tri, comp("R1", "RES_0603", "0.14R", &["1", "2"]));
        add_comp(&mut st_tri, comp("R2", "RES_0603", "0.14R", &["1", "2"]));
        add_comp(&mut st_tri, comp("R3", "RES_0603", "0.14R", &["1", "2"]));
        add_net(&mut st_tri, "3V3", &[("R1", "1"), ("R2", "1")], true, None);
        add_net(&mut st_tri, "M", &[("R2", "2"), ("R3", "1")], false, None);
        add_net(&mut st_tri, "5V", &[("R1", "2"), ("R3", "2")], true, None);
        let req_tri = solve_effective_resistance_ohms(
            3,
            &[(0, 1, 1.0 / 0.14), (0, 2, 1.0 / 0.14), (1, 2, 1.0 / 0.14)],
            0,
            1,
        )
        .unwrap();
        assert!((req_tri - 0.14 * 2.0 / 3.0).abs() < 1e-9, "got {req_tri}");
        assert!(
            crate::verify_board(&st_tri)
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "mesh_3node_0p14 must fail CircuitPowerDomainShort"
        );

        // 2. wheatstone_2x_par_0p15: non-series-parallel 4-node Wheatstone bridge where each outer
        //    arm has 2x parallel 0.15R (= 0.075R) and a cross-bridge resistor 0.15R -> R_eq = 0.075R.
        let mut st_ws = BoardState::new();
        for refd in ["R1a", "R1b", "R2a", "R2b", "R3a", "R3b", "R4a", "R4b", "Rb"] {
            add_comp(&mut st_ws, comp(refd, "RES_0603", "0.15R", &["1", "2"]));
        }
        add_net(
            &mut st_ws,
            "3V3",
            &[("R1a", "1"), ("R1b", "1"), ("R2a", "1"), ("R2b", "1")],
            true,
            None,
        );
        add_net(
            &mut st_ws,
            "M1",
            &[("R1a", "2"), ("R1b", "2"), ("R3a", "1"), ("R3b", "1"), ("Rb", "1")],
            false,
            None,
        );
        add_net(
            &mut st_ws,
            "M2",
            &[("R2a", "2"), ("R2b", "2"), ("R4a", "1"), ("R4b", "1"), ("Rb", "2")],
            false,
            None,
        );
        add_net(
            &mut st_ws,
            "5V",
            &[("R3a", "2"), ("R3b", "2"), ("R4a", "2"), ("R4b", "2")],
            true,
            None,
        );
        assert!(
            crate::verify_board(&st_ws)
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "wheatstone_2x_par_0p15 (R_eq=0.075R) must fail CircuitPowerDomainShort"
        );

        // 3. deg3_tie_0p14: intermediate nodes M1 & M2 both have degree 3 so series reduction stops,
        //    leaving an irreducible mesh with R_eq(3V3, 5V) = 0.0933R <= 0.1R.
        let mut st_d3 = BoardState::new();
        for refd in ["R1", "R2", "R3", "R4", "R5", "R6"] {
            add_comp(&mut st_d3, comp(refd, "RES_0603", "0.14R", &["1", "2"]));
        }
        add_net(&mut st_d3, "3V3", &[("R1", "1"), ("R2", "1"), ("R6", "1")], true, None);
        add_net(&mut st_d3, "M1", &[("R1", "2"), ("R3", "1"), ("R5", "1")], false, None);
        add_net(&mut st_d3, "M2", &[("R2", "2"), ("R4", "1"), ("R5", "2")], false, None);
        add_net(&mut st_d3, "5V", &[("R3", "2"), ("R4", "2"), ("R6", "2")], true, None);
        // R_eq(3V3, 5V) = 0.14 || 0.14 = 0.07R (since M1-M2 bridge cancels by symmetry)
        assert!(
            crate::verify_board(&st_d3)
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "deg3_tie_0p14 irreducible mesh must fail CircuitPowerDomainShort"
        );

        // Also test exact asymmetric irreducible deg-3 mesh with R_eq = 0.0933R (0.14R in || with two 0.14R legs + high-R cross tie 10R).
        let mut st_d3_exact = BoardState::new();
        for (refd, val) in [
            ("R1", "0.14R"),
            ("R2", "0.14R"),
            ("R3", "0.14R"),
            ("R4", "10R"),
            ("R5", "10R"),
            ("R6", "10R"),
        ] {
            add_comp(&mut st_d3_exact, comp(refd, "RES_0603", val, &["1", "2"]));
        }
        add_net(&mut st_d3_exact, "3V3", &[("R1", "1"), ("R2", "1"), ("R4", "1")], true, None);
        add_net(&mut st_d3_exact, "M1", &[("R1", "2"), ("R3", "1"), ("R6", "1")], false, None);
        add_net(&mut st_d3_exact, "M2", &[("R4", "2"), ("R5", "1"), ("R6", "2")], false, None);
        add_net(&mut st_d3_exact, "5V", &[("R2", "2"), ("R3", "2"), ("R5", "2")], true, None);
        assert!(
            crate::verify_board(&st_d3_exact)
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "deg3_tie_0p14 (R_eq~0.093R) must fail CircuitPowerDomainShort"
        );

        // 4. Negative controls: higher-resistance meshes (R_eq > 0.15R) must stay clean.
        let mut st_hi = BoardState::new();
        for refd in ["R1", "R2", "R3", "R4", "R5"] {
            add_comp(&mut st_hi, comp(refd, "RES_0603", "0.2R", &["1", "2"]));
        }
        add_net(&mut st_hi, "3V3", &[("R1", "1"), ("R2", "1")], true, None);
        add_net(&mut st_hi, "M1", &[("R1", "2"), ("R3", "1"), ("R5", "1")], false, None);
        add_net(&mut st_hi, "M2", &[("R2", "2"), ("R4", "1"), ("R5", "2")], false, None);
        add_net(&mut st_hi, "5V", &[("R3", "2"), ("R4", "2")], true, None);
        assert!(
            !crate::verify_board(&st_hi)
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "0.2R Wheatstone bridge (R_eq=0.2R) must NOT trigger CircuitPowerDomainShort"
        );

        // 5. P1-1 token blind spots and F*/NT*/5-pad Kelvin bridge components.
        for (refd, fp, val) in [
            ("R1", "RES_0603", "DCR=0R"),
            ("R1", "RES_0603", "0603_0R"),
            ("R1", "RES_0603", "SHUNT 0R"),
            ("R1", "RES_0603", "1% 0R"),
            ("R1", "RES_0603", "0\u{00a0}Ω"),
            ("F1", "FUSE_1206", "0.01R"),
            ("NT1", "NetTie_2", "0R"),
        ] {
            let mut st = BoardState::new();
            add_comp(&mut st, comp(refd, fp, val, &["1", "2"]));
            add_net(&mut st, "3V3", &[(refd, "1")], true, None);
            add_net(&mut st, "5V", &[(refd, "2")], true, None);
            let rep = crate::verify_board(&st);
            assert!(
                rep.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
                "{refd} ({fp}, {val:?}) must trigger CircuitPowerDomainShort: {:?}",
                rep.erc_errors
            );
        }

        // Package code "0603" in multi-token value must not be misparsed as 603R (or block/trigger wrongly).
        for val in ["0603 0.05", "0603 0.2R"] {
            let mut st = BoardState::new();
            add_comp(&mut st, comp("R1", "RES_0603", val, &["1", "2"]));
            add_net(&mut st, "3V3", &[("R1", "1")], true, None);
            add_net(&mut st, "5V", &[("R1", "2")], true, None);
            assert!(
                !crate::verify_board(&st)
                    .erc_errors
                    .iter()
                    .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
                "R1 ({val:?}) must NOT trigger CircuitPowerDomainShort"
            );
        }
        assert_eq!(bridge_resistance_ohms(&comp("R1", "RES_0603", "0603 0.05", &["1", "2"])), None);

        // 5-pad Kelvin shunt RES_KELVIN_5 0.001R
        let mut st_k5 = BoardState::new();
        add_comp(&mut st_k5, comp("R1", "RES_KELVIN_5", "0.001R", &["1", "2", "3", "4", "5"]));
        add_net(&mut st_k5, "3V3", &[("R1", "1"), ("R1", "3"), ("R1", "5")], true, None);
        add_net(&mut st_k5, "5V", &[("R1", "2"), ("R1", "4")], true, None);
        assert!(
            crate::verify_board(&st_k5)
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "5-pad Kelvin 0.001R shunt must fail CircuitPowerDomainShort"
        );
    }

    #[test]
    fn r8_p0_2_low_r_subgraph_first_pass_and_p1_1_kelvin_9pad() {
        // R8-A P0-2: Reproduce mesh_65nodes_100R.trc — a 0.0933 Ohm 5V-3V3 mesh attached via
        // 100R edges to a 62-node 100R graph (67 nodes total).
        let mut st = BoardState::new();
        for i in 1..=9 {
            add_comp(&mut st, comp(&format!("R{i}"), "RES_0603", "0.14R", &["1", "2"]));
        }
        for i in 1..=124 {
            add_comp(&mut st, comp(&format!("RD{i}"), "RES_0603", "100R", &["1", "2"]));
        }
        add_comp(&mut st, comp("RT1", "RES_0603", "100R", &["1", "2"]));
        add_comp(&mut st, comp("RT2", "RES_0603", "100R", &["1", "2"]));

        add_net(&mut st, "5V", &[("R1", "1"), ("R2", "1"), ("R3", "1")], true, None);
        add_net(&mut st, "3V3", &[("R4", "2"), ("R5", "2"), ("R6", "2")], true, None);
        add_net(
            &mut st,
            "N1",
            &[("R1", "2"), ("R4", "1"), ("R7", "1"), ("R9", "2"), ("RT1", "1")],
            false,
            None,
        );
        add_net(
            &mut st,
            "N2",
            &[("R2", "2"), ("R5", "1"), ("R7", "2"), ("R8", "1"), ("RT2", "1")],
            false,
            None,
        );
        add_net(
            &mut st,
            "N3",
            &[("R3", "2"), ("R6", "1"), ("R8", "2"), ("R9", "1")],
            false,
            None,
        );

        let mut d_pads: Vec<Vec<(String, String)>> = vec![Vec::new(); 62];
        d_pads[0].push(("RT1".to_string(), "2".to_string()));
        d_pads[1].push(("RT2".to_string(), "2".to_string()));
        for k in 0..62usize {
            let rd1 = format!("RD{}", 2 * k + 1);
            let rd2 = format!("RD{}", 2 * k + 2);
            d_pads[k].push((rd1.clone(), "1".to_string()));
            d_pads[(k + 1) % 62].push((rd1, "2".to_string()));
            d_pads[k].push((rd2.clone(), "1".to_string()));
            d_pads[(k + 2) % 62].push((rd2, "2".to_string()));
        }
        for (idx, pads) in d_pads.iter().enumerate() {
            let refs: Vec<(&str, &str)> =
                pads.iter().map(|(r, p)| (r.as_str(), p.as_str())).collect();
            add_net(&mut st, &format!("D{idx}"), &refs, false, None);
        }

        let t0 = std::time::Instant::now();
        let rep = crate::verify_board(&st);
        let elapsed = t0.elapsed();
        assert!(
            rep.erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "mesh_65nodes_100R (0.0933R mesh + 62-node 100R graph) must fire CircuitPowerDomainShort"
        );
        assert!(
            elapsed < std::time::Duration::from_millis(50),
            "mesh_65nodes_100R verification took {elapsed:?}, expected < 50ms"
        );

        // R8-A P1-1: 9-pad Kelvin shunt RES_KELVIN_9 0.001R
        let mut st_k9 = BoardState::new();
        add_comp(
            &mut st_k9,
            comp(
                "R1",
                "RES_KELVIN_9",
                "0.001R",
                &["1", "2", "3", "4", "5", "6", "7", "8", "9"],
            ),
        );
        add_net(&mut st_k9, "5V", &[("R1", "1")], true, None);
        add_net(&mut st_k9, "3V3", &[("R1", "2")], true, None);
        add_net(
            &mut st_k9,
            "S1",
            &[
                ("R1", "3"),
                ("R1", "4"),
                ("R1", "5"),
                ("R1", "6"),
                ("R1", "7"),
                ("R1", "8"),
                ("R1", "9"),
            ],
            false,
            None,
        );
        assert!(
            crate::verify_board(&st_k9)
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "9-pad Kelvin 0.001R shunt must fail CircuitPowerDomainShort"
        );
    }

    #[test]
    fn r9_single_inversion_laplacian_speed_and_mid_r_tier() {
        // 1. 128-rail-net 384-resistor graph must finish fast (< 1s) via single O(N^3) inversion.
        let mut st = BoardState::new();
        let mut nets: Vec<Vec<(String, String)>> = vec![Vec::new(); 128];
        let mut r_idx = 0usize;
        for i in 0..128usize {
            for step in [1usize, 3, 7] {
                let j = (i + step) % 128;
                let rn = format!("R{}", r_idx);
                r_idx += 1;
                add_comp(&mut st, comp(&rn, "RES_0603", "10R", &["1", "2"]));
                nets[i].push((rn.clone(), "1".into()));
                nets[j].push((rn, "2".into()));
            }
        }
        for (i, pads) in nets.iter().enumerate() {
            let name = if i == 0 {
                "5V".to_string()
            } else if i == 1 {
                "3V3".to_string()
            } else {
                format!("V{}_RAIL", i)
            };
            let refs: Vec<(&str, &str)> =
                pads.iter().map(|(r, p)| (r.as_str(), p.as_str())).collect();
            add_net(&mut st, &name, &refs, true, Some(3300 + (i as i64) * 100));
        }
        let t0 = std::time::Instant::now();
        let _rep = crate::verify_board(&st);
        assert!(
            t0.elapsed().as_millis() < 2_000,
            "128-rail single-inversion Laplacian took {:?}",
            t0.elapsed()
        );

        // 2. 2.1R 50-branch mesh (R_eq = 0.084R <= 0.1R) attached to an 80-node 100R graph
        //    (132 total nets) must still be caught by the <= 10R mid-tier / 256-node cap!
        let mut st2 = BoardState::new();
        let mut n5v: Vec<(String, String)> = Vec::new();
        let mut n3v3: Vec<(String, String)> = Vec::new();
        for b in 0..50usize {
            let ra = format!("RA{}", b);
            let rb = format!("RB{}", b);
            let m = format!("M{}", b);
            add_comp(&mut st2, comp(&ra, "RES_0603", "2.1R", &["1", "2"]));
            add_comp(&mut st2, comp(&rb, "RES_0603", "2.1R", &["1", "2"]));
            n5v.push((ra.clone(), "1".into()));
            n3v3.push((rb.clone(), "2".into()));
            let mut mpads = vec![(ra, "2".to_string()), (rb, "1".to_string())];
            if b > 0 {
                let rt = format!("RT{}", b);
                add_comp(&mut st2, comp(&rt, "RES_0603", "100R", &["1", "2"]));
                mpads.push((rt, "1".into()));
            }
            let refs: Vec<(&str, &str)> =
                mpads.iter().map(|(r, p)| (r.as_str(), p.as_str())).collect();
            add_net(&mut st2, &m, &refs, false, None);
        }
        // Attach 80-node 100R network to 5V
        let mut extra: Vec<Vec<(String, String)>> = vec![Vec::new(); 80];
        for i in 0..80usize {
            let rd = format!("RD{}", i);
            add_comp(&mut st2, comp(&rd, "RES_0603", "100R", &["1", "2"]));
            if i == 0 {
                n5v.push((rd.clone(), "1".into()));
            } else {
                extra[i - 1].push((rd.clone(), "1".into()));
            }
            extra[i].push((rd, "2".into()));
        }
        for (i, pads) in extra.iter().enumerate() {
            let refs: Vec<(&str, &str)> =
                pads.iter().map(|(r, p)| (r.as_str(), p.as_str())).collect();
            add_net(&mut st2, &format!("X{}", i), &refs, false, None);
        }
        let r5: Vec<(&str, &str)> = n5v.iter().map(|(r, p)| (r.as_str(), p.as_str())).collect();
        let r3: Vec<(&str, &str)> = n3v3.iter().map(|(r, p)| (r.as_str(), p.as_str())).collect();
        add_net(&mut st2, "5V", &r5, true, None);
        add_net(&mut st2, "3V3", &r3, true, None);
        assert!(
            crate::verify_board(&st2)
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitPowerDomainShort),
            "2.1R 50-branch mesh (0.084R) attached to 80-node 100R graph must fail CircuitPowerDomainShort"
        );
    }

    #[test]
    fn test_finding2_xtal_scans_all_caps_and_i2c_gnd_pulldown() {
        // 1. 18pF next to 100nF on the SAME crystal pin must NOT hide the 100nF cap!
        let mut st = BoardState::new();
        let y1 = comp("Y1", "Crystal_3225", "16MHz", &["1", "2", "3", "4"]);
        let c1 = comp("C1", "CAP_0603", "18pF", &["1", "2"]);
        let c_bad = comp("C_BAD", "CAP_0603", "100nF", &["1", "2"]);
        let c2 = comp("C2", "CAP_0603", "18pF", &["1", "2"]);
        add_comp(&mut st, y1);
        add_comp(&mut st, c1);
        add_comp(&mut st, c_bad);
        add_comp(&mut st, c2);
        add_net(&mut st, "X1", &[("Y1", "1"), ("C1", "1"), ("C_BAD", "1")], false, None);
        add_net(&mut st, "X2", &[("Y1", "3"), ("C2", "1")], false, None);
        add_net(
            &mut st,
            "GND",
            &[("Y1", "2"), ("Y1", "4"), ("C1", "2"), ("C_BAD", "2"), ("C2", "2")],
            false,
            None,
        );
        let rep = crate::verify_board(&st);
        assert!(
            rep.lint_warnings.iter().any(|w| {
                w.kind == ViolationKind::CircuitXtalLoadCaps
                    && w.refdes.as_deref() == Some("C_BAD")
                    && w.message.contains("100nF")
            }),
            "18pF must NOT hide 100nF on same crystal pin: {:?}",
            rep.lint_warnings
        );
        // Under strict mode, CircuitXtalLoadCaps promotes to Error unless waived!
        let rep_strict = crate::verify_board_strict(&st, true);
        assert!(
            rep_strict
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitXtalLoadCaps),
            "strict mode must promote bad xtal cap to Error"
        );
        // Two parallel 47pF caps (94pF > 68pF) must also trigger CircuitXtalLoadCaps!
        let mut st_par = st.clone();
        Arc::make_mut(&mut st_par.components).get_mut("C1").unwrap().value = "47pF".into();
        Arc::make_mut(&mut st_par.components).get_mut("C_BAD").unwrap().value = "47pF".into();
        let rep_par = crate::verify_board(&st_par);
        assert!(
            rep_par.lint_warnings.iter().any(|w| {
                w.kind == ViolationKind::CircuitXtalLoadCaps && w.message.contains("total parallel")
            }),
            "parallel 47pF + 47pF = 94pF > 68pF must warn: {:?}",
            rep_par.lint_warnings
        );

        // 2. Breakout board with I2C resistor tied to GND (pull-DOWN!) must NOT get breakout exemption!
        let mut st_i2c = BoardState::new();
        add_comp(&mut st_i2c, comp("U1", "QFN-16", "SENSOR", &["1", "2", "3", "4"]));
        add_comp(&mut st_i2c, comp("J1", "JST_SH_4P", "QWIIC", &["1", "2", "3", "4"]));
        add_comp(&mut st_i2c, comp("R_BAD", "RES_0603", "4.7k", &["1", "2"]));
        add_comp(&mut st_i2c, comp("C1", "CAP_0603", "100nF", &["1", "2"]));
        add_net(&mut st_i2c, "3V3", &[("U1", "1"), ("J1", "1"), ("C1", "1")], true, None);
        add_net(
            &mut st_i2c,
            "GND",
            &[("U1", "2"), ("J1", "2"), ("C1", "2"), ("R_BAD", "2")],
            false,
            None,
        );
        add_net(&mut st_i2c, "SDA", &[("U1", "3"), ("J1", "3"), ("R_BAD", "1")], false, None);
        add_net(&mut st_i2c, "SCL", &[("U1", "4"), ("J1", "4")], false, None);
        let rep_i2c = crate::verify_board_strict(&st_i2c, true);
        assert!(
            rep_i2c.erc_errors.iter().any(|e| {
                e.kind == ViolationKind::CircuitI2cPullup && e.message.contains("tied to GND")
            }),
            "I2C resistor tied to GND on breakout must fail strict verify: {:?}",
            rep_i2c.erc_errors
        );
    }

    #[test]
    fn test_finding10_lcsc_rule_a_and_rule_b_and_strict_waivers() {
        // Rule A: duplicate unknown LCSC code "C2113" assigned to two conflicting values ("18pF" vs "5.1k")
        // -> hard Error EVEN WITHOUT strict mode!
        let mut st_a = BoardState::new();
        let mut c1 = comp("C1", "CAP_0603", "18pF", &["1", "2"]);
        c1.lcsc = Some("C2113".into());
        let mut r1 = comp("R1", "RES_0603", "5.1k", &["1", "2"]);
        r1.lcsc = Some("c2113".into()); // case-insensitive match!
        let mut r2 = comp("R2", "RES_0603", "4.7k", &["1", "2"]);
        r2.lcsc = Some("C23162".into());
        let mut r3 = comp("R3", "RES_0603", "4k7", &["1", "2"]);
        r3.lcsc = Some("C23162".into());
        add_comp(&mut st_a, c1);
        add_comp(&mut st_a, r1);
        add_comp(&mut st_a, r2);
        add_comp(&mut st_a, r3);
        add_net(&mut st_a, "A", &[("C1", "1"), ("R1", "1"), ("R2", "1"), ("R3", "1")], false, None);
        add_net(&mut st_a, "GND", &[("C1", "2"), ("R1", "2"), ("R2", "2"), ("R3", "2")], false, None);

        let rep_a = crate::verify_board(&st_a);
        let lcsc_errs: Vec<_> = rep_a
            .erc_errors
            .iter()
            .filter(|e| e.kind == ViolationKind::CircuitLcscConflict)
            .collect();
        assert_eq!(lcsc_errs.len(), 1, "expected exactly 1 Rule A conflict: {:?}", lcsc_errs);
        assert!(lcsc_errs[0].message.contains("C2113"));
        // 4.7k and 4k7 on C23162 must NOT conflict!
        assert!(!lcsc_errs[0].message.contains("C23162"));

        // Rule B: known JLCPCB part conflicts (package mismatch C2480 SMA on 0805, value mismatch C23182 47R on 4.7k,
        // voltage derating C15850 25V on 24V rail)
        let mut st_b = BoardState::new();
        let mut d1 = comp("D1", "DIODE_0805", "SS14", &["1", "2"]);
        d1.lcsc = Some("C2480".into()); // SS14 is SMA, NOT 0805!
        let mut r_bad = comp("R_BAD", "RES_0603", "4.7k", &["1", "2"]);
        r_bad.lcsc = Some("C23182".into()); // C23182 is 47R, NOT 4.7k!
        let mut c_24v = comp("C_24V", "CAP_0805", "10uF", &["1", "2"]);
        c_24v.lcsc = Some("C15850".into()); // 10uF 25V 0805 on 24V rail fails 1.5x derating!
        let mut c_5v = comp("C_5V", "CAP_0805", "10uF", &["1", "2"]);
        c_5v.lcsc = Some("C15850".into()); // 10uF 25V 0805 on 5V rail is totally fine!
        add_comp(&mut st_b, d1);
        add_comp(&mut st_b, r_bad);
        add_comp(&mut st_b, c_24v);
        add_comp(&mut st_b, c_5v);
        add_net(&mut st_b, "24V", &[("D1", "1"), ("C_24V", "1")], true, Some(24_000));
        add_net(&mut st_b, "5V", &[("R_BAD", "1"), ("C_5V", "1")], true, Some(5_000));
        add_net(
            &mut st_b,
            "GND",
            &[("D1", "2"), ("R_BAD", "2"), ("C_24V", "2"), ("C_5V", "2")],
            false,
            None,
        );

        let rep_b_strict = crate::verify_board_strict(&st_b, true);
        let b_errs: Vec<_> = rep_b_strict
            .erc_errors
            .iter()
            .filter(|e| e.kind == ViolationKind::CircuitLcscConflict)
            .collect();
        assert!(b_errs.iter().any(|e| e.refdes.as_deref() == Some("D1") && e.message.contains("C2480")));
        assert!(b_errs.iter().any(|e| e.refdes.as_deref() == Some("R_BAD") && e.message.contains("C23182")));
        assert!(b_errs.iter().any(|e| e.refdes.as_deref() == Some("C_24V") && e.message.contains("C15850")));
        assert!(!b_errs.iter().any(|e| e.refdes.as_deref() == Some("C_5V")));

        // Waiving "lcsc" on D1, R_BAD, C_24V prevents strict promotion!
        let mut st_waived = st_b.clone();
        for r in ["D1", "R_BAD", "C_24V"] {
            Arc::make_mut(&mut st_waived.components)
                .get_mut(r)
                .unwrap()
                .waived_checks
                .insert("lcsc".into());
        }
        let rep_w = crate::verify_board_strict(&st_waived, true);
        assert!(
            !rep_w
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitLcscConflict),
            "waive(\"lcsc\") must suppress strict promotion: {:?}",
            rep_w.erc_errors
        );
    }

    #[test]
    fn test_hostile_b_p0_and_p1_circuit_security_and_bypasses() {
        // 1. C13585 (10uF 25V 1206) on 24V rail & C113344 (14-pin header) on diode caught as CircuitLcscConflict
        let mut st_lcsc = BoardState::new();
        let mut c_24v = comp("C_BULK", "CAP_1206", "10uF_50V", &["1", "2"]);
        c_24v.lcsc = Some("C13585".into());
        let mut d_tvs = comp("D_TVS", "DIODE_SMB", "SMBJ24A", &["1", "2"]);
        d_tvs.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_tvs.pin_aliases.insert("K".into(), vec!["2".into()]);
        d_tvs.lcsc = Some("C113344".into());
        add_comp(&mut st_lcsc, c_24v);
        add_comp(&mut st_lcsc, d_tvs);
        add_net(&mut st_lcsc, "VMOT", &[("C_BULK", "1"), ("D_TVS", "2")], true, Some(24_000));
        add_net(&mut st_lcsc, "GND", &[("C_BULK", "2"), ("D_TVS", "1")], false, None);
        let rep_lcsc = crate::verify_board_strict(&st_lcsc, true);
        assert!(
            rep_lcsc.erc_errors.iter().any(|e| {
                e.kind == ViolationKind::CircuitLcscConflict
                    && e.refdes.as_deref() == Some("C_BULK")
                    && e.message.contains("C13585")
            }),
            "C13585 on 24V rail must fail CircuitLcscConflict: {:?}",
            rep_lcsc.erc_errors
        );
        assert!(
            rep_lcsc.erc_errors.iter().any(|e| {
                e.kind == ViolationKind::CircuitLcscConflict
                    && e.refdes.as_deref() == Some("D_TVS")
                    && e.message.contains("C113344")
            }),
            "C113344 (14-pin header) on SMB diode must fail CircuitLcscConflict: {:?}",
            rep_lcsc.erc_errors
        );

        // 2. B-P0 #5: No net-wide waive(...) contagion!
        //    R_DUMMY sharing 3V3/GND with D1 and carrying waive("all") MUST NOT waive D1's LED check,
        //    AND R_DUMMY carrying waive("all") on a diff pair net MUST NOT waive LintDiffPairSkew!
        let mut st_waive = BoardState::new();
        let mut r_dummy = comp("R_DUMMY", "RES_0603", "10k", &["1", "2"]);
        r_dummy.waived_checks.insert("all".into());
        r_dummy.waived_checks.insert("led_resistor".into());
        let mut d1 = comp("D1", "LED_0603", "red", &["1", "2"]);
        d1.pin_aliases.insert("A".into(), vec!["1".into()]);
        d1.pin_aliases.insert("K".into(), vec!["2".into()]);
        add_comp(&mut st_waive, r_dummy);
        add_comp(&mut st_waive, d1);
        add_net(&mut st_waive, "3V3", &[("R_DUMMY", "1"), ("D1", "1")], true, Some(3_300));
        add_net(&mut st_waive, "GND", &[("R_DUMMY", "2"), ("D1", "2")], false, None);
        let rep_contagion = crate::verify_board_strict(&st_waive, true);
        assert!(
            rep_contagion
                .erc_errors
                .iter()
                .any(|e| e.kind == ViolationKind::CircuitLedCurrentLimit && e.refdes.as_deref() == Some("D1")),
            "waive(\"all\") on unrelated R_DUMMY must NOT waive D1: {:?}",
            rep_contagion.erc_errors
        );
        // Net-level violation (refdes: None): waive("all") on endpoint must NOT waive LintDiffPairSkew,
        // whereas explicit waive("diff_pair") DOES!
        let mut rep_dp = VerifyReport::default();
        rep_dp.lint_warnings.push(
            DrcViolation::lint(ViolationKind::LintDiffPairSkew, "skew too high", None, None)
                .with_target(None, None, Some("3V3".into())),
        );
        promote_strict_circuit_errors(&st_waive, &mut rep_dp);
        assert!(
            rep_dp.erc_errors.iter().any(|e| e.kind == ViolationKind::LintDiffPairSkew),
            "waive(\"all\") on unrelated resistor must NOT waive net-level LintDiffPairSkew"
        );
        Arc::make_mut(&mut st_waive.components)
            .get_mut("R_DUMMY")
            .unwrap()
            .waived_checks
            .insert("diff_pair".into());
        let mut rep_dp2 = VerifyReport::default();
        rep_dp2.lint_warnings.push(
            DrcViolation::lint(ViolationKind::LintDiffPairSkew, "skew too high", None, None)
                .with_target(None, None, Some("3V3".into())),
        );
        promote_strict_circuit_errors(&st_waive, &mut rep_dp2);
        assert!(
            rep_dp2.erc_errors.is_empty(),
            "explicit waive(\"diff_pair\") on net endpoint should waive LintDiffPairSkew"
        );

        // 3. B-P0 #6: CircuitSwitchRailShort promoted to Error under --strict (waivable via switch_short)
        let mut st_sw = BoardState::new();
        let sw1 = comp("SW1", "SW_Tactile_SMD_TS-1187A", "SW", &["1", "2", "3", "4"]);
        add_comp(&mut st_sw, sw1);
        add_net(&mut st_sw, "3V3", &[("SW1", "1"), ("SW1", "2")], true, Some(3_300));
        add_net(&mut st_sw, "GND", &[("SW1", "3"), ("SW1", "4")], false, None);
        let rep_sw = crate::verify_board_strict(&st_sw, true);
        assert!(
            rep_sw.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitSwitchRailShort),
            "tactile switch shorting 3V3 to GND must fail strict eval: {:?}",
            rep_sw.erc_errors
        );
        Arc::make_mut(&mut st_sw.components)
            .get_mut("SW1")
            .unwrap()
            .waived_checks
            .insert("switch_short".into());
        let rep_sw_ok = crate::verify_board_strict(&st_sw, true);
        assert!(
            !rep_sw_ok.erc_errors.iter().any(|e| e.kind == ViolationKind::CircuitSwitchRailShort),
            "waive(\"switch_short\") must waive CircuitSwitchRailShort"
        );

        // 4. B-P0 #8: Arbitrary "SS34_BIDIR" must NOT bypass diode rail-short check, while TVS_24V_BIDIR does
        let mut st_bi = BoardState::new();
        let mut d_fake = comp("D_FAKE", "DIODE_SMA", "SS34_BIDIR", &["1", "2"]);
        d_fake.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_fake.pin_aliases.insert("K".into(), vec!["2".into()]);
        let mut d_tvs_bi = comp("D_TVS", "DIODE_SMB", "TVS_24V_BIDIR", &["1", "2"]);
        d_tvs_bi.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_tvs_bi.pin_aliases.insert("K".into(), vec!["2".into()]);
        add_comp(&mut st_bi, d_fake);
        add_comp(&mut st_bi, d_tvs_bi);
        add_net(&mut st_bi, "5V", &[("D_FAKE", "1"), ("D_TVS", "1")], true, Some(5_000));
        add_net(&mut st_bi, "GND", &[("D_FAKE", "2"), ("D_TVS", "2")], false, None);
        let rep_bi = crate::verify_board(&st_bi);
        assert!(
            rep_bi.erc_errors.iter().any(|e| e.refdes.as_deref() == Some("D_FAKE")),
            "SS34_BIDIR must NOT bypass diode short error: {:?}",
            rep_bi.erc_errors
        );
        assert!(
            !rep_bi.erc_errors.iter().any(|e| e.refdes.as_deref() == Some("D_TVS")),
            "genuine TVS_24V_BIDIR should be exempted: {:?}",
            rep_bi.erc_errors
        );

        // 5. B-P1 #14 LED bypasses:
        //    (a) 5V -> 0R -> LED_A -> D1 -> GND + 1k shunt LED_A -> 3V3 MUST fail!
        let mut st_led1 = BoardState::new();
        let r0 = comp("R0", "RES_0603", "0R", &["1", "2"]);
        let r_shunt = comp("R_SHUNT", "RES_0603", "1k", &["1", "2"]);
        let mut d_s = comp("D1", "LED_0603", "red", &["1", "2"]);
        d_s.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_s.pin_aliases.insert("K".into(), vec!["2".into()]);
        add_comp(&mut st_led1, r0);
        add_comp(&mut st_led1, r_shunt);
        add_comp(&mut st_led1, d_s);
        add_net(&mut st_led1, "5V", &[("R0", "1")], true, Some(5_000));
        add_net(&mut st_led1, "3V3", &[("R_SHUNT", "1")], true, Some(3_300));
        add_net(&mut st_led1, "LED_A", &[("R0", "2"), ("R_SHUNT", "2"), ("D1", "1")], false, None);
        add_net(&mut st_led1, "GND", &[("D1", "2")], false, None);
        let rep_led1 = crate::verify_board(&st_led1);
        assert!(
            rep_led1.lint_warnings.iter().any(|w| w.kind == ViolationKind::CircuitLedCurrentLimit),
            "0R + shunt resistor to 3V3 must fail CircuitLedCurrentLimit: {:?}",
            rep_led1.lint_warnings
        );

        //    (b) Reversed LED with resistors on both sides (5V -> R1 -> D1.K, D1.A -> R2 -> GND)
        //        AND 5V -> D2.K, D2.A -> R3 -> 3V3
        //        AND 24V -> 10R -> D3.A, D3.K -> GND (> 60mA overcurrent)
        let mut st_led2 = BoardState::new();
        let r1 = comp("R1", "RES_0603", "1k", &["1", "2"]);
        let r2 = comp("R2", "RES_0603", "1k", &["1", "2"]);
        let mut d_rev1 = comp("D_REV1", "LED_0603", "red", &["1", "2"]);
        d_rev1.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_rev1.pin_aliases.insert("K".into(), vec!["2".into()]);
        let r3 = comp("R3", "RES_0603", "1k", &["1", "2"]);
        let mut d_rev2 = comp("D_REV2", "LED_0603", "red", &["1", "2"]);
        d_rev2.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_rev2.pin_aliases.insert("K".into(), vec!["2".into()]);
        let r_ov = comp("R_OV", "RES_0603", "10R", &["1", "2"]);
        let mut d_ov = comp("D_OV", "LED_0603", "green", &["1", "2"]);
        d_ov.pin_aliases.insert("A".into(), vec!["1".into()]);
        d_ov.pin_aliases.insert("K".into(), vec!["2".into()]);
        for c in [r1, r2, d_rev1, r3, d_rev2, r_ov, d_ov] {
            add_comp(&mut st_led2, c);
        }
        add_net(&mut st_led2, "5V", &[("R1", "1"), ("D_REV2", "2")], true, Some(5_000));
        add_net(&mut st_led2, "3V3", &[("R3", "1")], true, Some(3_300));
        add_net(&mut st_led2, "24V", &[("R_OV", "1")], true, Some(24_000));
        add_net(&mut st_led2, "K1", &[("R1", "2"), ("D_REV1", "2")], false, None);
        add_net(&mut st_led2, "A1", &[("R2", "1"), ("D_REV1", "1")], false, None);
        add_net(&mut st_led2, "A2", &[("R3", "2"), ("D_REV2", "1")], false, None);
        add_net(&mut st_led2, "A3", &[("R_OV", "2"), ("D_OV", "1")], false, None);
        add_net(&mut st_led2, "GND", &[("R2", "2"), ("D_OV", "2")], false, None);
        let rep_led2 = crate::verify_board(&st_led2);
        assert!(
            rep_led2.lint_warnings.iter().any(|w| w.kind == ViolationKind::CircuitLedPolarity && w.refdes.as_deref() == Some("D_REV1")),
            "reversed LED with resistors on both sides must fail polarity: {:?}",
            rep_led2.lint_warnings
        );
        assert!(
            rep_led2.lint_warnings.iter().any(|w| w.kind == ViolationKind::CircuitLedPolarity && w.refdes.as_deref() == Some("D_REV2")),
            "5V -> D.K, D.A -> R -> 3V3 must fail polarity: {:?}",
            rep_led2.lint_warnings
        );
        assert!(
            rep_led2.lint_warnings.iter().any(|w| w.kind == ViolationKind::CircuitLedCurrentLimit && w.refdes.as_deref() == Some("D_OV")),
            "24V -> 10R -> LED -> GND (>60mA) must fail CircuitLedCurrentLimit: {:?}",
            rep_led2.lint_warnings
        );

        // 6. B-P1 #14 USB-C CC: 2-pin resistor named "TCPC" must NOT exempt; mixed UFP/DFP caught!
        let mut st_cc = BoardState::new();
        let j_tcpc = comp("J_TCPC", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "USB-C", &["A4B9", "A1B12", "A5", "B5"]);
        let r_fake_pd = comp("R_FAKE", "RES_0603", "TCPC", &["1", "2"]);
        let r_cc2_ok = comp("R_CC2", "RES_0603", "5.1k", &["1", "2"]);
        let j_mix = comp("J_MIX", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "USB-C", &["A4B9", "A1B12", "A5", "B5"]);
        let r_m1 = comp("R_M1", "RES_0603", "5.1k", &["1", "2"]);
        let r_m2 = comp("R_M2", "RES_0603", "56k", &["1", "2"]);
        for c in [j_tcpc, r_fake_pd, r_cc2_ok, j_mix, r_m1, r_m2] {
            add_comp(&mut st_cc, c);
        }
        add_net(&mut st_cc, "VBUS", &[("J_TCPC", "A4B9"), ("J_MIX", "A4B9"), ("R_M2", "1")], true, Some(5_000));
        add_net(&mut st_cc, "GND", &[("J_TCPC", "A1B12"), ("J_MIX", "A1B12"), ("R_FAKE", "2"), ("R_CC2", "2"), ("R_M1", "2")], false, None);
        add_net(&mut st_cc, "CC1_A", &[("J_TCPC", "A5"), ("R_FAKE", "1")], false, None);
        add_net(&mut st_cc, "CC2_A", &[("J_TCPC", "B5"), ("R_CC2", "1")], false, None);
        add_net(&mut st_cc, "CC1_M", &[("J_MIX", "A5"), ("R_M1", "1")], false, None);
        add_net(&mut st_cc, "CC2_M", &[("J_MIX", "B5"), ("R_M2", "2")], false, None);
        let rep_cc = crate::verify_board(&st_cc);
        assert!(
            rep_cc.lint_warnings.iter().any(|w| w.kind == ViolationKind::CircuitUsbCcPulldown && w.refdes.as_deref() == Some("J_TCPC")),
            "2-pin resistor named TCPC must NOT bypass USB-C CC check: {:?}",
            rep_cc.lint_warnings
        );
        assert!(
            rep_cc.lint_warnings.iter().any(|w| w.kind == ViolationKind::CircuitUsbCcPulldown && w.refdes.as_deref() == Some("J_MIX") && w.message.contains("mixed")),
            "mixed UFP/DFP CC termination must be caught: {:?}",
            rep_cc.lint_warnings
        );

        // 7. B-P1 #14 I2C: simultaneous 4.7k pull-up to 3V3 AND 10k pull-down to GND MUST be caught!
        let mut st_i2c = BoardState::new();
        let u1 = comp("U1", "QFN-16", "MCU", &["1", "2", "3"]);
        let r_pu = comp("R_A_PU", "RES_0603", "4.7k", &["1", "2"]);
        let r_pd = comp("R_Z_PD", "RES_0603", "10k", &["1", "2"]);
        for c in [u1, r_pu, r_pd] {
            add_comp(&mut st_i2c, c);
        }
        add_net(&mut st_i2c, "3V3", &[("U1", "1"), ("R_A_PU", "1")], true, Some(3_300));
        add_net(&mut st_i2c, "GND", &[("U1", "2"), ("R_Z_PD", "2")], false, None);
        add_net(&mut st_i2c, "SDA", &[("U1", "3"), ("R_A_PU", "2"), ("R_Z_PD", "1")], false, None);
        let rep_i2c = crate::verify_board(&st_i2c);
        assert!(
            rep_i2c.lint_warnings.iter().any(|w| w.kind == ViolationKind::CircuitI2cPullup && w.refdes.as_deref() == Some("R_Z_PD")),
            "I2C pulldown to GND alongside valid pull-up must be caught: {:?}",
            rep_i2c.lint_warnings
        );

        // 8. B-P1 #14 XTAL: cap tied to 3V3 power rail AND unparseable cap value ("C100N") MUST be caught!
        let mut st_xt = BoardState::new();
        let y1 = comp("Y1", "Crystal_SMD_3225-4Pin", "16MHz", &["1", "2", "3", "4"]);
        let c_pwr = comp("C_PWR", "CAP_0603", "18pF", &["1", "2"]);
        let c_g1 = comp("C_G1", "CAP_0603", "18pF", &["1", "2"]);
        let c_bad = comp("C_BAD", "CAP_0603", "C100N", &["1", "2"]);
        for c in [y1, c_pwr, c_g1, c_bad] {
            add_comp(&mut st_xt, c);
        }
        add_net(&mut st_xt, "3V3", &[("C_PWR", "2")], true, Some(3_300));
        add_net(&mut st_xt, "GND", &[("Y1", "2"), ("Y1", "4"), ("C_G1", "2"), ("C_BAD", "2")], false, None);
        add_net(&mut st_xt, "X1", &[("Y1", "1"), ("C_PWR", "1"), ("C_G1", "1")], false, None);
        add_net(&mut st_xt, "X2", &[("Y1", "3"), ("C_BAD", "1")], false, None);
        let rep_xt = crate::verify_board(&st_xt);
        assert!(
            rep_xt.lint_warnings.iter().any(|w| w.kind == ViolationKind::CircuitXtalLoadCaps && w.refdes.as_deref() == Some("C_PWR")),
            "XTAL cap tied to 3V3 power rail must be caught: {:?}",
            rep_xt.lint_warnings
        );
        assert!(
            rep_xt.lint_warnings.iter().any(|w| w.kind == ViolationKind::CircuitXtalLoadCaps && w.refdes.as_deref() == Some("C_BAD")),
            "XTAL unparseable cap value 'C100N' must be caught: {:?}",
            rep_xt.lint_warnings
        );
    }
}
