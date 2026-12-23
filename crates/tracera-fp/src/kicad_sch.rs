//! Zero-dependency KiCad 6/7/8/9 single-sheet `.kicad_sch` S-expression reader.
//!
//! Imports KiCad 6 (`20211123`), 7 (`20230121`), 8 (`20231120`), and 9 (`20250114`)
//! schematics into a Tracera [`BoardState`] (Phase-1 Circuit-Only state when
//! `state.outline` is `None`, or augmenting an existing board without altering
//! `state.outline`).
//!
//! Implements exact KiCad Eeschema geometry & connectivity semantics:
//! - Pure `i64` snapping to `10_000 nm` (`0.01 mm`) grid keys with `±10_000 mm` range (A0 sheets).
//! - Proven 8-case pin transform `M = T_mirror * M_srot` (rotation first, mirror second).
//! - Recursive `(extends "Parent")` resolution with `{slash}` unescaping, cycle guard, and depth cap.
//! - Multi-unit symbol merging via inline `(instances ...)` (KiCad 7/8/9) or root `(symbol_instances ...)` (KiCad 6).
//! - Exact wire connectivity (shared endpoints & explicit `(junction ...)` only — never uncut crossings/Ts).
//! - Separate `Local(name)` vs `Global(name)` label namespaces, power-symbol `Value` net resolution,
//!   legacy hidden global `power_in` pins, and non-merging local-only `PWR_FLAG` (`power_out`).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use tracera_core::{
    BoardState, Component, CoreError, DesignRules, HoleType, Layer, MountType, Net, NetClass, Pad,
    PadRef, PadShape, PinType, Pt, RectNm, MAX_COMPONENTS, MAX_EXTENDS_DEPTH, MAX_NETS, MAX_PADS,
    MAX_SCH_JUNCTIONS, MAX_SCH_LABELS, MAX_SCH_LIB_SYMBOLS, MAX_SCH_WIRES, NM_PER_MM,
};

use crate::kicad_mod::{find_child, parse_f64, parse_sexpr, SExpr};

/// Maximum schematic coordinate magnitude (`±10_000 mm`, supporting A0 `1189 mm` sheets).
const MAX_SCH_COORD_MM: f64 = 10_000.0;
/// Deterministic grid snap pitch: `0.01 mm` (`10_000 nm`).
const SCH_SNAP_NM: i64 = 10_000;
/// Global cap on total resolved library pins materialized across referenced `lib_symbols`.
const MAX_TOTAL_RESOLVED_LIB_PINS: usize = 32_768;
/// Maximum placed `(symbol ...)` instances on a single schematic sheet.
const MAX_SCH_PLACED_SYMBOLS: usize = 4_096;
/// Maximum total expanded pin instances across placed symbols before DSU/pt_nodes insertion.
const MAX_SCH_PIN_INSTANCES: usize = 65_536;

type GridPt = (i64, i64);
type WireSeg = (GridPt, GridPt);

/// Summary and non-fatal diagnostics returned by [`import_kicad_sch`].
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct KicadSchImportSummary {
    pub version: String,
    pub components: usize,
    pub nets: usize,
    pub power_ports: usize,
    pub wires: usize,
    pub labels: usize,
    pub junctions: usize,
    pub no_connects: usize,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum KicadPinElec {
    Input,
    Output,
    Bidir,
    TriState,
    Passive,
    Free,
    Unspecified,
    PowerIn,
    PowerOut,
    OpenCollector,
    OpenEmitter,
    NoConnect,
}

impl KicadPinElec {
    fn parse(s: &str) -> Self {
        match s {
            "input" => Self::Input,
            "output" => Self::Output,
            "bidirectional" => Self::Bidir,
            "tri_state" => Self::TriState,
            "passive" => Self::Passive,
            "free" => Self::Free,
            "unspecified" => Self::Unspecified,
            "power_in" => Self::PowerIn,
            "power_out" => Self::PowerOut,
            "open_collector" => Self::OpenCollector,
            "open_emitter" => Self::OpenEmitter,
            "no_connect" => Self::NoConnect,
            _ => Self::Passive,
        }
    }

    fn to_pin_type(self) -> PinType {
        match self {
            Self::Input => PinType::In,
            Self::Output => PinType::Out,
            Self::Bidir | Self::TriState | Self::OpenCollector | Self::OpenEmitter => {
                PinType::Bidir
            }
            Self::PowerIn => PinType::PwrIn,
            Self::PowerOut => PinType::PwrOut,
            Self::NoConnect => PinType::Nc,
            Self::Passive | Self::Free | Self::Unspecified => PinType::Passive,
        }
    }
}

#[derive(Debug, Clone)]
struct LibPin {
    unit: u32,
    convert: u32,
    x_nm: i64,
    y_nm: i64,
    elec: KicadPinElec,
    is_hidden: bool,
    name: String,
    number: String,
}

#[derive(Debug, Clone)]
struct RawLibSymbol {
    key: String,
    extends: Option<String>,
    is_power: bool,
    pins: Vec<LibPin>,
}

#[derive(Debug, Clone)]
struct ResolvedLibSymbol {
    is_power: bool,
    pins: Vec<LibPin>,
    chain_depth: usize,
}

#[derive(Debug, Clone)]
struct Kicad6Instance {
    reference: String,
    unit: Option<u32>,
    value: String,
    footprint: String,
}

#[derive(Debug, Clone)]
struct PlacedSymbol {
    lib_id: String,
    lib_name: Option<String>,
    x_nm: i64,
    y_nm: i64,
    rot_deg: i64,
    mirrors: Vec<u8>,
    unit: u32,
    convert: u32,
    refdes: String,
    value: String,
    footprint: String,
    lcsc: Option<String>,
    mpn: Option<String>,
    dnp: bool,
    tracera_ref: Option<String>,
    non_ortho_rot: Option<f64>,
}

#[derive(Debug, Clone)]
struct SchLabel {
    name: String,
    pos: (i64, i64),
    is_global: bool,
}

struct ResolvedLibs {
    unescaped_idx: BTreeMap<String, usize>,
    syms: Vec<Option<ResolvedLibSymbol>>,
}

struct ParsedSheet {
    raw_lib_syms: Vec<RawLibSymbol>,
    raw_lib_idx: BTreeMap<String, usize>,
    placed_symbols: Vec<PlacedSymbol>,
    wires: Vec<WireSeg>,
    junctions: Vec<GridPt>,
    no_connects: Vec<GridPt>,
    labels: Vec<SchLabel>,
}

#[derive(Default)]
struct AccComponent {
    value: String,
    footprint_name: String,
    lib_fallback_name: String,
    lcsc: Option<String>,
    mpn: Option<String>,
    dnp: bool,
    pin_idx: BTreeMap<String, usize>,
    pin_types: Vec<PinType>,
    pin_dsu_nodes: Vec<usize>,
    pin_aliases: BTreeMap<String, Vec<String>>,
    nc_pads: BTreeSet<String>,
}

#[derive(Default)]
struct NetAcc {
    pads: Vec<PadRef>,
    global_names: BTreeSet<String>,
    local_names: BTreeSet<String>,
    power_source: bool,
}

struct Dsu {
    parent: Vec<usize>,
}

impl Dsu {
    fn new() -> Self {
        Self { parent: Vec::new() }
    }

    fn make_set(&mut self) -> usize {
        let id = self.parent.len();
        self.parent.push(id);
        id
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            let p = self.parent[x];
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            if ra < rb {
                self.parent[rb] = ra;
            } else {
                self.parent[ra] = rb;
            }
        }
    }
}

/// Convenience helper parsing a standalone `.kicad_sch` into a fresh Phase-1 `BoardState`.
pub fn parse_kicad_sch(
    src: &str,
    rules: &DesignRules,
) -> Result<(BoardState, KicadSchImportSummary), CoreError> {
    let mut state = BoardState::new();
    state.rules = Arc::new(rules.clone());
    let summary = import_kicad_sch(src, &mut state)?;
    Ok((state, summary))
}

/// Parse a KiCad 6/7/8/9 single-sheet `.kicad_sch` S-expression into `state`.
///
/// Leaves `state.outline` untouched (`None` remains `None` for Phase-1 Circuit-Only Mode).
#[inline(never)]
pub fn import_kicad_sch(
    src: &str,
    state: &mut BoardState,
) -> Result<KicadSchImportSummary, CoreError> {
    let src = src.strip_prefix('\u{FEFF}').unwrap_or(src);
    let root = parse_sexpr(src)
        .map_err(|e| CoreError::new(e.msg.replacen("kicad_mod:", "kicad_sch:", 1)))?;
    let items = root
        .as_list()
        .ok_or_else(|| CoreError::from_str("kicad_sch: root must be an S-expression list"))?;
    let head = items
        .first()
        .and_then(|e| e.as_atom())
        .ok_or_else(|| CoreError::from_str("kicad_sch: empty root expression"))?;
    if head != "kicad_sch" {
        return Err(CoreError::fmt(format_args!(
            "kicad_sch: expected (kicad_sch ...), found ({} ...)",
            head
        )));
    }

    let mut summary = KicadSchImportSummary::default();
    let sheet = parse_sheet_elements(items, &mut summary)?;
    let resolved_libs = resolve_all_lib_symbols(
        &sheet.raw_lib_syms,
        &sheet.raw_lib_idx,
        &sheet.placed_symbols,
        &mut summary,
    )?;
    resolve_connectivity_and_populate(sheet, &resolved_libs, state, &mut summary)?;

    Ok(summary)
}

#[inline(never)]
fn parse_sheet_elements(
    items: &[SExpr],
    summary: &mut KicadSchImportSummary,
) -> Result<ParsedSheet, CoreError> {
    let mut root_uuid = String::new();
    let mut raw_lib_syms: Vec<RawLibSymbol> = Vec::new();
    let mut raw_lib_idx: BTreeMap<String, usize> = BTreeMap::new();
    let mut kicad6_instances: Vec<Kicad6Instance> = Vec::new();
    let mut kicad6_idx: BTreeMap<String, usize> = BTreeMap::new();
    let mut raw_placed_nodes: Vec<&[SExpr]> = Vec::new();
    let mut wires: Vec<WireSeg> = Vec::new();
    let mut junctions: Vec<GridPt> = Vec::new();
    let mut no_connects: Vec<GridPt> = Vec::new();
    let mut labels: Vec<SchLabel> = Vec::new();
    let mut sheet_count = 0usize;
    let mut bus_entry_count = 0usize;

    // Pass 1: Scan top-level forms
    for child in items.iter().skip(1) {
        let Some(sub) = child.as_list() else {
            continue;
        };
        let Some(tag) = sub.first().and_then(|e| e.as_atom()) else {
            continue;
        };
        match tag {
            "version" => {
                if let Some(v) = sub.get(1).and_then(|e| e.as_atom()) {
                    summary.version = v.to_string();
                }
            }
            "uuid" => {
                if let Some(u) = sub.get(1).and_then(|e| e.as_atom()) {
                    root_uuid = u.to_string();
                }
            }
            "lib_symbols" => {
                parse_lib_symbols(sub, &mut raw_lib_syms, &mut raw_lib_idx)?;
            }
            "symbol_instances" => {
                parse_kicad6_symbol_instances(sub, &mut kicad6_instances, &mut kicad6_idx);
            }
            "symbol" => {
                if raw_placed_nodes.len() >= MAX_SCH_PLACED_SYMBOLS {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_sch: placed symbol count exceeds MAX_SCH_PLACED_SYMBOLS ({})",
                        MAX_SCH_PLACED_SYMBOLS
                    )));
                }
                raw_placed_nodes.push(sub);
            }
            "wire" => {
                parse_wire(sub, &mut wires)?;
            }
            "junction" => {
                if junctions.len() >= MAX_SCH_JUNCTIONS {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_sch: junction count exceeds MAX_SCH_JUNCTIONS ({})",
                        MAX_SCH_JUNCTIONS
                    )));
                }
                if let Some(at) = find_child(sub, "at") {
                    junctions.push(parse_snapped_xy(at, "junction.at")?);
                }
            }
            "no_connect" => {
                if no_connects.len() >= MAX_SCH_JUNCTIONS {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_sch: no_connect count exceeds limit ({})",
                        MAX_SCH_JUNCTIONS
                    )));
                }
                if let Some(at) = find_child(sub, "at") {
                    no_connects.push(parse_snapped_xy(at, "no_connect.at")?);
                }
            }
            "label" | "global_label" | "hierarchical_label" => {
                if labels.len() >= MAX_SCH_LABELS {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_sch: label count exceeds MAX_SCH_LABELS ({})",
                        MAX_SCH_LABELS
                    )));
                }
                if let Some(name) = sub.get(1).and_then(|e| e.as_atom()) {
                    if !name.is_empty() {
                        if let Some(at) = find_child(sub, "at") {
                            let pos = parse_snapped_xy(at, "label.at")?;
                            labels.push(SchLabel {
                                name: name.to_string(),
                                pos,
                                is_global: tag == "global_label",
                            });
                        }
                    }
                }
            }
            "sheet" => {
                sheet_count += 1;
            }
            "bus_entry" | "bus" => {
                bus_entry_count += 1;
            }
            // Known benign top-level KiCad 6/7/8/9 forms and future unknown tokens: ignore
            _ => {}
        }
    }

    if sheet_count > 0 {
        summary.notes.push(format!(
            "hierarchical (sheet ...) ignored: single-sheet import only ({} sheet(s))",
            sheet_count
        ));
    }
    if bus_entry_count > 0 {
        summary.notes.push(format!(
            "bus / (bus_entry ...) ignored: single-wire connectivity only ({} item(s))",
            bus_entry_count
        ));
    }

    tracera_core::compact_sort(&mut no_connects);
    no_connects.dedup();
    summary.wires = wires.len();
    summary.junctions = junctions.len();
    summary.labels = labels.len();
    summary.no_connects = no_connects.len();

    // Parse placed symbols now that root_uuid & kicad6_instances are known
    let mut placed_symbols: Vec<PlacedSymbol> = Vec::with_capacity(raw_placed_nodes.len());
    for sub in raw_placed_nodes {
        if let Some(ps) = parse_placed_symbol(sub, &root_uuid, &kicad6_instances, &kicad6_idx)? {
            placed_symbols.push(ps);
        }
    }

    Ok(ParsedSheet {
        raw_lib_syms,
        raw_lib_idx,
        placed_symbols,
        wires,
        junctions,
        no_connects,
        labels,
    })
}

#[inline(never)]
fn resolve_all_lib_symbols(
    raw_lib_syms: &[RawLibSymbol],
    raw_lib_idx: &BTreeMap<String, usize>,
    placed_symbols: &[PlacedSymbol],
    summary: &mut KicadSchImportSummary,
) -> Result<ResolvedLibs, CoreError> {
    // Build secondary {slash}-unescaped index for lib_symbols lookup
    let mut unescaped_lib_idx: BTreeMap<String, usize> = BTreeMap::new();
    for (k, &idx) in raw_lib_idx {
        let u = unescape_kicad_sym_name(k);
        unescaped_lib_idx.entry(u).or_insert(idx);
    }

    // 1. Validate (extends "Parent") cycles & depth across ALL lib_symbols in O(V) without cloning pins
    let mut depth_cache: Vec<Option<usize>> = vec![None; raw_lib_syms.len()];
    let mut visited = vec![false; raw_lib_syms.len()];
    let mut missing_extends_notes: BTreeSet<String> = BTreeSet::new();
    for &idx in raw_lib_idx.values() {
        validate_extends_chain(
            idx,
            raw_lib_syms,
            raw_lib_idx,
            &unescaped_lib_idx,
            &mut depth_cache,
            &mut visited,
            0,
            &mut missing_extends_notes,
        )?;
    }

    // 2. Lazily materialize resolved pins ONLY for lib_ids actually referenced by placed symbols,
    // enforcing global MAX_TOTAL_RESOLVED_LIB_PINS cap against (extends) OOM amplification.
    let mut resolved_lib_syms: Vec<Option<ResolvedLibSymbol>> = vec![None; raw_lib_syms.len()];
    let mut total_resolved_pins: usize = 0;
    for ps in placed_symbols {
        if let Some(idx) = lookup_lib_sym_idx(ps, raw_lib_idx, &unescaped_lib_idx) {
            resolve_lib_symbol(
                idx,
                raw_lib_syms,
                raw_lib_idx,
                &unescaped_lib_idx,
                &mut resolved_lib_syms,
                &mut visited,
                0,
                &mut total_resolved_pins,
                &mut missing_extends_notes,
            )?;
        }
    }
    for note in missing_extends_notes {
        summary.notes.push(note);
    }

    Ok(ResolvedLibs {
        unescaped_idx: unescaped_lib_idx,
        syms: resolved_lib_syms,
    })
}

#[inline(never)]
fn resolve_connectivity_and_populate(
    sheet: ParsedSheet,
    resolved_libs: &ResolvedLibs,
    state: &mut BoardState,
    summary: &mut KicadSchImportSummary,
) -> Result<(), CoreError> {
    let unescaped_lib_idx = &resolved_libs.unescaped_idx;
    let resolved_lib_syms = &resolved_libs.syms;
    let ParsedSheet {
        raw_lib_idx,
        mut placed_symbols,
        wires,
        junctions,
        no_connects,
        labels,
        ..
    } = sheet;

    // Build connectivity DSU
    let mut dsu = Dsu::new();
    let mut pt_nodes: BTreeMap<(i64, i64), usize> = BTreeMap::new();
    let mut local_label_nodes: BTreeMap<String, usize> = BTreeMap::new();
    let mut global_label_nodes: BTreeMap<String, usize> = BTreeMap::new();
    let mut power_source_nodes: Vec<usize> = Vec::new();

    // 1. Register wire endpoints & spatial index for fast interior queries
    let mut horiz_wires: Vec<(i64, usize)> = Vec::new();
    let mut vert_wires: Vec<(i64, usize)> = Vec::new();
    let mut diag_wires: Vec<usize> = Vec::new();
    let mut wire_end_nodes: Vec<usize> = Vec::with_capacity(wires.len());

    for (idx, &(a, b)) in wires.iter().enumerate() {
        let na = get_or_insert_pt(&mut dsu, &mut pt_nodes, a);
        let nb = get_or_insert_pt(&mut dsu, &mut pt_nodes, b);
        dsu.union(na, nb);
        wire_end_nodes.push(na);
        if a != b {
            if a.1 == b.1 {
                horiz_wires.push((a.1, idx));
            } else if a.0 == b.0 {
                vert_wires.push((a.0, idx));
            } else {
                diag_wires.push(idx);
            }
        }
    }
    sort_coord_idx(&mut horiz_wires);
    sort_coord_idx(&mut vert_wires);

    // 2. Junctions connect to all wires containing the junction point (endpoints or interiors)
    for &jpt in &junctions {
        let nj = get_or_insert_pt(&mut dsu, &mut pt_nodes, jpt);
        union_point_with_wires(
            jpt,
            nj,
            &wires,
            &wire_end_nodes,
            &horiz_wires,
            &vert_wires,
            &diag_wires,
            &mut dsu,
        );
    }

    // 3. Labels connect at wire endpoints OR wire interiors, and join their Local/Global namespace
    for lbl in &labels {
        let np = get_or_insert_pt(&mut dsu, &mut pt_nodes, lbl.pos);
        union_point_with_wires(
            lbl.pos,
            np,
            &wires,
            &wire_end_nodes,
            &horiz_wires,
            &vert_wires,
            &diag_wires,
            &mut dsu,
        );
        let ns_map = if lbl.is_global {
            &mut global_label_nodes
        } else {
            &mut local_label_nodes
        };
        let nn = *ns_map
            .entry(lbl.name.clone())
            .or_insert_with(|| dsu.make_set());
        dsu.union(np, nn);
    }

    // Restore `(property "Tracera_Ref" ...)` when present, non-empty, and unique across distinct components.
    {
        let mut target_owner: BTreeMap<String, Option<String>> = BTreeMap::new();
        for ps in &placed_symbols {
            let is_pwr = ps.refdes.starts_with("#PWR") || ps.refdes.starts_with("#FLG");
            if is_pwr || ps.refdes.is_empty() {
                continue;
            }
            let eff = ps.tracera_ref.as_deref().unwrap_or(ps.refdes.as_str());
            match target_owner.get_mut(eff) {
                None => {
                    target_owner.insert(eff.to_string(), Some(ps.refdes.clone()));
                }
                Some(slot) => {
                    if slot.as_deref() != Some(ps.refdes.as_str()) {
                        *slot = None;
                    }
                }
            }
        }
        for ps in &mut placed_symbols {
            let is_pwr = ps.refdes.starts_with("#PWR") || ps.refdes.starts_with("#FLG");
            if is_pwr || ps.refdes.is_empty() {
                continue;
            }
            if let Some(ref tr) = ps.tracera_ref {
                if target_owner
                    .get(tr.as_str())
                    .is_some_and(|o| o.as_deref() == Some(ps.refdes.as_str()))
                {
                    ps.refdes = tr.clone();
                }
            }
        }
    }

    // 4. Process placed symbols: merge multi-unit instances & connect pins
    let mut acc_comps: Vec<AccComponent> = Vec::new();
    let mut acc_comp_idx: BTreeMap<String, usize> = BTreeMap::new();
    let mut expanded_pin_instances: usize = 0;

    for ps in &placed_symbols {
        if let Some(deg) = ps.non_ortho_rot {
            summary.notes.push(format!(
                "symbol '{}' ({}) has non-90° rotation {:.1}° (snapped to {}°)",
                ps.refdes, ps.lib_id, deg, ps.rot_deg
            ));
        }
        let lib_sym = lookup_resolved_lib_sym(
            ps,
            &raw_lib_idx,
            unescaped_lib_idx,
            resolved_lib_syms,
        );
        let is_power_sym = lib_sym.is_some_and(|ls| ls.is_power)
            || ps.refdes.starts_with("#PWR")
            || ps.refdes.starts_with("#FLG");

        let Some(ls) = lib_sym else {
            if !is_power_sym {
                summary.notes.push(format!(
                    "symbol '{}' references missing lib_symbol '{}'",
                    ps.refdes,
                    ps.lib_name.as_deref().unwrap_or(&ps.lib_id)
                ));
            }
            continue;
        };

        // Filter active pins by unit (0 = common or matching unit) and convert (0 = common or matching convert)
        let active_pins = ls.pins.iter().filter(|p| {
            (p.unit == 0 || p.unit == ps.unit) && (p.convert == 0 || p.convert == ps.convert)
        });

        if is_power_sym {
            summary.power_ports += 1;
            for pin in active_pins {
                expanded_pin_instances += 1;
                if expanded_pin_instances > MAX_SCH_PIN_INSTANCES {
                    return Err(CoreError::fmt(format_args!(
                        "kicad_sch: expanded pin instances exceed MAX_SCH_PIN_INSTANCES ({})",
                        MAX_SCH_PIN_INSTANCES
                    )));
                }
                let tip = transform_pin_tip(
                    ps.x_nm,
                    ps.y_nm,
                    ps.rot_deg,
                    &ps.mirrors,
                    pin.x_nm,
                    pin.y_nm,
                );
                let np = get_or_insert_pt(&mut dsu, &mut pt_nodes, tip);
                match pin.elec {
                    KicadPinElec::PowerIn => {
                        // CRITICAL KiCad 8 power.kicad_sym rule:
                        // Use symbol instance's Value property; fallback to pin name ONLY if empty or "~"
                        let net_name = if !ps.value.is_empty() && ps.value != "~" {
                            ps.value.as_str()
                        } else if !pin.name.is_empty() && pin.name != "~" {
                            pin.name.as_str()
                        } else {
                            ""
                        };
                        if !net_name.is_empty() {
                            let gn = *global_label_nodes
                                .entry(net_name.to_string())
                                .or_insert_with(|| dsu.make_set());
                            dsu.union(np, gn);
                        }
                    }
                    KicadPinElec::PowerOut => {
                        // PWR_FLAG: NEVER merge globally across instances — mark local net power-driven only
                        power_source_nodes.push(np);
                    }
                    _ => {}
                }
            }
            continue;
        }

        if ps.refdes.is_empty() {
            summary.notes.push(format!(
                "skipped unreferenced symbol '{}' at ({}, {})",
                ps.lib_id,
                ps.x_nm / NM_PER_MM,
                ps.y_nm / NM_PER_MM
            ));
            continue;
        }

        let fp_stripped = strip_lib_prefix(&ps.footprint);
        let lib_fallback = strip_lib_prefix(&ps.lib_id);

        let cidx = if let Some(&existing_idx) = acc_comp_idx.get(&ps.refdes) {
            existing_idx
        } else {
            let new_idx = acc_comps.len();
            acc_comps.push(AccComponent {
                lib_fallback_name: lib_fallback.to_string(),
                ..AccComponent::default()
            });
            acc_comp_idx.insert(ps.refdes.clone(), new_idx);
            new_idx
        };
        let entry = &mut acc_comps[cidx];

        if entry.value.is_empty() && !ps.value.is_empty() && ps.value != "~" {
            entry.value = ps.value.clone();
        }
        if entry.footprint_name.is_empty() && !fp_stripped.is_empty() {
            entry.footprint_name = fp_stripped.to_string();
        }
        if entry.lcsc.is_none() {
            entry.lcsc = ps.lcsc.clone();
        }
        if entry.mpn.is_none() {
            entry.mpn = ps.mpn.clone();
        }
        entry.dnp |= ps.dnp;

        for pin in active_pins {
            expanded_pin_instances += 1;
            if expanded_pin_instances > MAX_SCH_PIN_INSTANCES {
                return Err(CoreError::fmt(format_args!(
                    "kicad_sch: expanded pin instances exceed MAX_SCH_PIN_INSTANCES ({})",
                    MAX_SCH_PIN_INSTANCES
                )));
            }
            let pin_num = if !pin.number.is_empty() {
                pin.number.clone()
            } else if !pin.name.is_empty() && pin.name != "~" {
                pin.name.clone()
            } else {
                continue;
            };
            let tip = transform_pin_tip(
                ps.x_nm,
                ps.y_nm,
                ps.rot_deg,
                &ps.mirrors,
                pin.x_nm,
                pin.y_nm,
            );
            let np = get_or_insert_pt(&mut dsu, &mut pt_nodes, tip);

            // Legacy hidden global power pin on a non-power component (skip if marked no-connect)
            if !ls.is_power
                && pin.elec == KicadPinElec::PowerIn
                && pin.is_hidden
                && !pin.name.is_empty()
                && pin.name != "~"
                && no_connects.binary_search(&tip).is_err()
            {
                let gn = *global_label_nodes
                    .entry(pin.name.clone())
                    .or_insert_with(|| dsu.make_set());
                dsu.union(np, gn);
            }

            // Same physical pin across multi-unit instances / stacked pins shares one electrical node
            let pt = pin.elec.to_pin_type();
            if let Some(&pidx) = entry.pin_idx.get(&pin_num) {
                dsu.union(entry.pin_dsu_nodes[pidx], np);
            } else {
                let pidx = entry.pin_types.len();
                entry.pin_types.push(pt);
                entry.pin_dsu_nodes.push(np);
                entry.pin_idx.insert(pin_num.clone(), pidx);
            }

            if !pin.name.is_empty() && pin.name != "~" && pin.name != pin_num {
                let alias_vec = entry.pin_aliases.entry(pin.name.clone()).or_default();
                if !alias_vec.contains(&pin_num) {
                    alias_vec.push(pin_num.clone());
                }
            }

            if no_connects.binary_search(&tip).is_ok() || pin.elec == KicadPinElec::NoConnect {
                entry.nc_pads.insert(pin_num);
            }
        }
    }

    // 5. Materialize components into state.components with DoS caps
    materialize_components(&acc_comp_idx, &mut acc_comps, state, summary)?;

    // 6. Group pins, global/local labels, and power_source flags by DSU root and materialize nets
    materialize_nets(
        &acc_comp_idx,
        &acc_comps,
        &mut dsu,
        global_label_nodes,
        local_label_nodes,
        power_source_nodes,
        state,
        summary,
    )
}

#[inline(never)]
fn materialize_components(
    acc_comp_idx: &BTreeMap<String, usize>,
    acc_comps: &mut [AccComponent],
    state: &mut BoardState,
    summary: &mut KicadSchImportSummary,
) -> Result<(), CoreError> {
    let comps_map = Arc::make_mut(&mut state.components);
    let mut total_pads: usize = comps_map.values().map(|c| c.pads.len()).sum();

    for (refdes, &cidx) in acc_comp_idx {
        let acc = &mut acc_comps[cidx];
        let mut pin_ids: Vec<String> = acc.pin_idx.keys().cloned().collect();
        sort_pin_ids(&mut pin_ids);

        let value = std::mem::take(&mut acc.value);
        let footprint_name_acc = std::mem::take(&mut acc.footprint_name);
        let lib_fallback_name = std::mem::take(&mut acc.lib_fallback_name);
        let lcsc = acc.lcsc.take();
        let mpn = acc.mpn.take();
        let dnp = acc.dnp;
        let pin_aliases_acc = std::mem::take(&mut acc.pin_aliases);
        let nc_pads_acc = std::mem::take(&mut acc.nc_pads);

        if let Some(existing) = comps_map.get_mut(refdes) {
            if existing.value.is_empty() && !value.is_empty() {
                existing.value = value;
            }
            if existing.lcsc.is_none() {
                existing.lcsc = lcsc;
            }
            if existing.mpn.is_none() {
                existing.mpn = mpn;
            }
            existing.dnp |= dnp;
            for (alias, pids) in pin_aliases_acc {
                let target = existing.pin_aliases.entry(alias).or_default();
                for pid in pids {
                    if !target.contains(&pid) {
                        target.push(pid);
                    }
                }
            }
            for nc in nc_pads_acc {
                existing.nc_pads.insert(nc);
            }
            for pad in &mut existing.pads {
                if let Some(&pidx) = acc.pin_idx.get(&pad.id) {
                    pad.pin_type = acc.pin_types[pidx];
                }
            }
            continue;
        }

        if comps_map.len() >= MAX_COMPONENTS {
            return Err(CoreError::fmt(format_args!(
                "kicad_sch: component count exceeds MAX_COMPONENTS ({})",
                MAX_COMPONENTS
            )));
        }
        if total_pads + pin_ids.len() > MAX_PADS {
            return Err(CoreError::fmt(format_args!(
                "kicad_sch: total pad count exceeds MAX_PADS ({})",
                MAX_PADS
            )));
        }
        total_pads += pin_ids.len();

        let footprint_name = if !footprint_name_acc.is_empty() {
            footprint_name_acc
        } else if !lib_fallback_name.is_empty() {
            lib_fallback_name
        } else {
            "UNKNOWN".to_string()
        };

        let mut pads = Vec::with_capacity(pin_ids.len());
        let pitch_nm = 1_270_000_i64;
        for (i, pid) in pin_ids.iter().enumerate() {
            let pin_type = acc.pin_types[acc.pin_idx[pid]];
            pads.push(Pad {
                id: pid.clone(),
                pos: Pt::new((i as i64) * pitch_nm, 0),
                size: (800_000, 800_000),
                rot_mdeg: 0,
                shape: PadShape::Rect,
                hole_type: HoleType::None,
                drill_nm: 0,
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: Vec::new(),
                pin_type,
                thermal_relief: true,
                fine_pitch: false,
            });
        }

        let max_x = if pads.is_empty() {
            1_000_000
        } else {
            ((pads.len() - 1) as i64) * pitch_nm + 500_000
        };
        let body = RectNm::new(-500_000, -500_000, max_x, 500_000);
        let courtyard = body.expand(250_000);

        let mut pin_aliases = pin_aliases_acc;
        for pids in pin_aliases.values_mut() {
            sort_pin_ids(pids);
        }

        comps_map.insert(
            refdes.clone(),
            Component {
                refdes: refdes.clone(),
                footprint_name,
                value,
                lcsc,
                mpn,
                voltage_rating_mv: None,
                power_rating_mw: None,
                sch_group: None,
                mount_type: MountType::Smd,
                dnp,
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
                courtyard,
                body,
                pads,
                pin_aliases,
                nc_pads: nc_pads_acc,
                internal_groups: Vec::new(),
                waived_checks: std::collections::BTreeSet::new(),
                silk: Vec::new(),
                courtyard_extra: Vec::new(),
                thermal_vias: Vec::new(),
            },
        );
    }
    summary.components = comps_map.len();
    Ok(())
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn materialize_nets(
    acc_comp_idx: &BTreeMap<String, usize>,
    acc_comps: &[AccComponent],
    dsu: &mut Dsu,
    global_label_nodes: BTreeMap<String, usize>,
    local_label_nodes: BTreeMap<String, usize>,
    power_source_nodes: Vec<usize>,
    state: &mut BoardState,
    summary: &mut KicadSchImportSummary,
) -> Result<(), CoreError> {
    let mut root_to_group = vec![usize::MAX; dsu.parent.len()];
    let mut groups: Vec<NetAcc> = Vec::new();
    for (refdes, &cidx) in acc_comp_idx {
        let acc = &acc_comps[cidx];
        for (pin_num, &pidx) in &acc.pin_idx {
            let root_id = dsu.find(acc.pin_dsu_nodes[pidx]);
            let gidx = if root_to_group[root_id] == usize::MAX {
                let idx = groups.len();
                groups.push(NetAcc::default());
                root_to_group[root_id] = idx;
                idx
            } else {
                root_to_group[root_id]
            };
            groups[gidx].pads.push(PadRef::new(refdes.clone(), pin_num.clone()));
        }
    }
    for (name, node_id) in global_label_nodes {
        let root_id = dsu.find(node_id);
        let gidx = if root_to_group[root_id] == usize::MAX {
            let idx = groups.len();
            groups.push(NetAcc::default());
            root_to_group[root_id] = idx;
            idx
        } else {
            root_to_group[root_id]
        };
        groups[gidx].global_names.insert(name);
    }
    for (name, node_id) in local_label_nodes {
        let root_id = dsu.find(node_id);
        let gidx = root_to_group[root_id];
        if gidx != usize::MAX {
            groups[gidx].local_names.insert(name);
        }
    }
    for node_id in power_source_nodes {
        let root_id = dsu.find(node_id);
        let gidx = root_to_group[root_id];
        if gidx != usize::MAX {
            groups[gidx].power_source = true;
        }
    }

    // Order candidates: global-named first (so Global wins canonical name on collision with disconnected Local),
    // then local-named, then auto-named unnamed nets.
    let mut net_candidates: Vec<(u8, String, Vec<PadRef>, bool)> = Vec::new();
    let mut conflict_seq = 1usize;
    for mut g in groups {
        if g.global_names.len() > 1 {
            let names: Vec<String> = g.global_names.iter().cloned().collect();
            let joined = names.join(" <-> ");
            summary.notes.push(format!(
                "conflicting global/power labels shorted on same net: {}",
                joined
            ));
            // Attach a synthetic DNP mechanical conflict marker with zero-size PwrOut pads and
            // rail aliases so verify_board() ALWAYS raises a hard ERC error (never clean=true, erc=0).
            let comps_map = Arc::make_mut(&mut state.components);
            let mut mref = format!("PWR_CONFLICT_{}", conflict_seq);
            while comps_map.contains_key(&mref) {
                conflict_seq += 1;
                mref = format!("PWR_CONFLICT_{}", conflict_seq);
            }
            conflict_seq += 1;
            let mut marker_pads: Vec<Pad> = Vec::with_capacity(names.len());
            let mut marker_aliases: BTreeMap<String, Vec<String>> = BTreeMap::new();
            for (idx, gname) in names.iter().enumerate() {
                let pid = (idx + 1).to_string();
                marker_pads.push(Pad {
                    id: pid.clone(),
                    pos: Pt::new(0, 0),
                    size: (0, 0),
                    rot_mdeg: 0,
                    shape: PadShape::Rect,
                    hole_type: HoleType::None,
                    drill_nm: 0,
                    slot_nm: None,
                    mask_expansion_nm: None,
                    paste_apertures: Vec::new(),
                    pin_type: PinType::PwrOut,
                    thermal_relief: false,
                    fine_pitch: false,
                });
                marker_aliases.insert(gname.clone(), vec![pid.clone()]);
                g.pads.push(PadRef::new(mref.clone(), pid));
            }
            comps_map.insert(
                mref.clone(),
                Component {
                    refdes: mref,
                    footprint_name: "PWR_CONFLICT".to_string(),
                    value: joined,
                    lcsc: None,
                    mpn: None,
                    voltage_rating_mv: None,
                    power_rating_mw: None,
                    sch_group: None,
                    mount_type: MountType::Mech,
                    dnp: true,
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
                    pads: marker_pads,
                    pin_aliases: marker_aliases,
                    nc_pads: BTreeSet::new(),
                    internal_groups: Vec::new(),
                    waived_checks: std::collections::BTreeSet::new(),
                    silk: Vec::new(),
                    courtyard_extra: Vec::new(),
                    thermal_vias: Vec::new(),
                },
            );
        }
        if g.pads.is_empty() {
            continue;
        }
        tracera_core::compact_sort(&mut g.pads);
        g.pads.dedup();
        let has_label = !g.global_names.is_empty() || !g.local_names.is_empty();
        if g.pads.len() < 2 && !has_label {
            continue;
        }
        let pads_vec = g.pads;
        let (tier, base_name) = if let Some(gn) = g.global_names.iter().next() {
            (0u8, gn.clone())
        } else if let Some(ln) = g.local_names.iter().next() {
            (1u8, ln.clone())
        } else {
            let first = &pads_vec[0];
            (2u8, format!("Net-({}-Pad{})", first.refdes, first.pad_id))
        };
        net_candidates.push((tier, base_name, pads_vec, g.power_source));
    }
    sort_net_candidates(&mut net_candidates);

    let nets_map = Arc::make_mut(&mut state.nets);
    let mut used_names_in_import: BTreeSet<String> = BTreeSet::new();
    for (_tier, base_name, pads, power_source) in net_candidates {
        let mut final_name = base_name.clone();
        if used_names_in_import.contains(&final_name) {
            let mut suffix = 2usize;
            loop {
                let cand = format!("{}_{}", base_name, suffix);
                if !used_names_in_import.contains(&cand) {
                    final_name = cand;
                    break;
                }
                suffix += 1;
            }
        }
        used_names_in_import.insert(final_name.clone());

        if !nets_map.contains_key(&final_name) && nets_map.len() >= MAX_NETS {
            return Err(CoreError::fmt(format_args!(
                "kicad_sch: net count exceeds MAX_NETS ({})",
                MAX_NETS
            )));
        }

        if let Some(existing) = nets_map.get_mut(&final_name) {
            existing.pads.extend(pads);
            tracera_core::compact_sort(&mut existing.pads);
            existing.pads.dedup();
            existing.power_source |= power_source;
        } else {
            nets_map.insert(
                final_name.clone(),
                Net {
                    name: final_name,
                    pads,
                    class: NetClass::default(),
                    power_source,
                },
            );
        }
    }
    summary.nets = nets_map.len();
    Ok(())
}

/// Parse a KiCad schematic coordinate in mm into exact `i64` nm (`±10_000 mm` bound for A0 sheets).
fn parse_sch_mm_nm(expr: &SExpr, ctx: &str) -> Result<i64, CoreError> {
    let v = parse_f64(expr, ctx)
        .map_err(|e| CoreError::new(e.msg.replacen("kicad_mod:", "kicad_sch:", 1)))?;
    if !v.is_finite() || v.abs() > MAX_SCH_COORD_MM {
        return Err(CoreError::fmt(format_args!(
            "kicad_sch: coordinate {} mm out of +/-{} mm bounds for {}",
            v, MAX_SCH_COORD_MM, ctx
        )));
    }
    Ok((v * (NM_PER_MM as f64)).round() as i64)
}

#[inline]
fn snap_nm(v: i64) -> i64 {
    if v >= 0 {
        ((v + SCH_SNAP_NM / 2) / SCH_SNAP_NM) * SCH_SNAP_NM
    } else {
        ((v - SCH_SNAP_NM / 2) / SCH_SNAP_NM) * SCH_SNAP_NM
    }
}

#[inline]
fn snap_pt(x_nm: i64, y_nm: i64) -> (i64, i64) {
    (snap_nm(x_nm), snap_nm(y_nm))
}

fn parse_snapped_xy(list: &[SExpr], ctx: &str) -> Result<(i64, i64), CoreError> {
    if list.len() < 3 {
        return Err(CoreError::fmt(format_args!(
            "kicad_sch: expected 2 coordinates in ({})",
            ctx
        )));
    }
    let x = parse_sch_mm_nm(&list[1], ctx)?;
    let y = parse_sch_mm_nm(&list[2], ctx)?;
    Ok(snap_pt(x, y))
}

/// Accepts BOTH bare `hide` (KiCad 6/7/8) AND `(hide yes|no)` (KiCad 9).
fn is_hidden_flag(items: &[SExpr]) -> bool {
    for child in items.iter().skip(1) {
        if child.as_atom() == Some("hide") {
            return true;
        }
        if let Some(sub) = child.as_list() {
            if sub.first().and_then(|e| e.as_atom()) == Some("hide") {
                return !matches!(
                    sub.get(1).and_then(|e| e.as_atom()),
                    Some("no") | Some("false")
                );
            }
        }
    }
    false
}

/// Unescape KiCad `{slash}` -> `/` in symbol names / `(extends ...)`.
fn unescape_kicad_sym_name(s: &str) -> String {
    s.replace("{slash}", "/")
}

fn strip_lib_prefix(s: &str) -> &str {
    let trimmed = s.trim();
    if let Some((_, after)) = trimmed.split_once(':') {
        after.trim()
    } else {
        trimmed
    }
}

/// Extract `(unit, convert)` from a KiCad sub-symbol name such as `"TL072_1_1"` or `"My_Part_0_1"`.
fn parse_sub_symbol_unit_convert(name: &str) -> (u32, u32) {
    let mut parts = name.rsplitn(3, '_');
    let conv_s = parts.next();
    let unit_s = parts.next();
    match (
        unit_s.and_then(|u| u.parse::<u32>().ok()),
        conv_s.and_then(|c| c.parse::<u32>().ok()),
    ) {
        (Some(u), Some(c)) => (u, c),
        _ => (0, 0),
    }
}

fn parse_pin(pin_sub: &[SExpr], unit: u32, convert: u32) -> Result<Option<LibPin>, CoreError> {
    if pin_sub.len() < 3 {
        return Ok(None);
    }
    let elec = pin_sub
        .get(1)
        .and_then(|e| e.as_atom())
        .map(KicadPinElec::parse)
        .unwrap_or(KicadPinElec::Passive);
    let Some(at) = find_child(pin_sub, "at") else {
        return Ok(None);
    };
    if at.len() < 3 {
        return Err(CoreError::from_str("kicad_sch: malformed pin (at x y ...)"));
    }
    let x_nm = parse_sch_mm_nm(&at[1], "pin.at.x")?;
    let y_nm = parse_sch_mm_nm(&at[2], "pin.at.y")?;
    let is_hidden = is_hidden_flag(pin_sub);
    let name = find_child(pin_sub, "name")
        .and_then(|n| n.get(1))
        .and_then(|e| e.as_atom())
        .unwrap_or("")
        .to_string();
    let number = find_child(pin_sub, "number")
        .and_then(|n| n.get(1))
        .and_then(|e| e.as_atom())
        .unwrap_or("")
        .to_string();
    Ok(Some(LibPin {
        unit,
        convert,
        x_nm,
        y_nm,
        elec,
        is_hidden,
        name,
        number,
    }))
}

#[inline(never)]
fn parse_lib_symbols(
    lib_syms_node: &[SExpr],
    out_syms: &mut Vec<RawLibSymbol>,
    out_idx: &mut BTreeMap<String, usize>,
) -> Result<(), CoreError> {
    for child in lib_syms_node.iter().skip(1) {
        let Some(sub) = child.as_list() else {
            continue;
        };
        if sub.first().and_then(|e| e.as_atom()) != Some("symbol") {
            continue;
        }
        let Some(lib_id) = sub.get(1).and_then(|e| e.as_atom()) else {
            continue;
        };
        let existing_idx = out_idx.get(lib_id).copied();
        if existing_idx.is_none() && out_idx.len() >= MAX_SCH_LIB_SYMBOLS {
            return Err(CoreError::fmt(format_args!(
                "kicad_sch: lib_symbol count exceeds MAX_SCH_LIB_SYMBOLS ({})",
                MAX_SCH_LIB_SYMBOLS
            )));
        }

        let mut extends: Option<String> = None;
        let mut is_power = false;
        let mut pins: Vec<LibPin> = Vec::new();

        for item in sub.iter().skip(2) {
            let Some(inner) = item.as_list() else {
                continue;
            };
            let Some(tag) = inner.first().and_then(|e| e.as_atom()) else {
                continue;
            };
            match tag {
                "extends" => {
                    if let Some(p) = inner.get(1).and_then(|e| e.as_atom()) {
                        extends = Some(p.to_string());
                    }
                }
                "power" => {
                    is_power = true;
                }
                "pin" => {
                    if let Some(p) = parse_pin(inner, 0, 0)? {
                        pins.push(p);
                    }
                }
                "symbol" => {
                    let sub_name = inner.get(1).and_then(|e| e.as_atom()).unwrap_or("");
                    let (unit, convert) = parse_sub_symbol_unit_convert(sub_name);
                    for sub_item in inner.iter().skip(2) {
                        if let Some(psub) = sub_item.as_list() {
                            if psub.first().and_then(|e| e.as_atom()) == Some("pin") {
                                if let Some(p) = parse_pin(psub, unit, convert)? {
                                    pins.push(p);
                                }
                            }
                        }
                    }
                }
                // Accept both bare hide and (hide yes|no) on pin_numbers/pin_names without failing
                "pin_numbers" | "pin_names" => {
                    let _ = is_hidden_flag(inner);
                }
                _ => {}
            }
        }

        let sym = RawLibSymbol {
            key: lib_id.to_string(),
            extends,
            is_power,
            pins,
        };
        if let Some(idx) = existing_idx {
            out_syms[idx] = sym;
        } else {
            let idx = out_syms.len();
            out_syms.push(sym);
            out_idx.insert(lib_id.to_string(), idx);
        }
    }
    Ok(())
}

#[inline(never)]
fn find_extends_parent_idx(
    child_key: &str,
    parent_raw: &str,
    raw_idx: &BTreeMap<String, usize>,
    unescaped_idx: &BTreeMap<String, usize>,
) -> Option<usize> {
    let parent_unesc = unescape_kicad_sym_name(parent_raw);
    let child_lib = child_key.split_once(':').map(|(lib, _)| lib);

    // 1. Direct lookup of unescaped parent name
    if let Some(&idx) = raw_idx.get(&parent_unesc) {
        return Some(idx);
    }
    if let Some(&idx) = unescaped_idx.get(&parent_unesc) {
        return Some(idx);
    }
    // 2. Same-library qualified lookup "<child_lib>:Parent"
    if let Some(lib) = child_lib {
        if !parent_unesc.contains(':') {
            let qualified = format!("{}:{}", lib, parent_unesc);
            if let Some(&idx) = raw_idx.get(&qualified) {
                return Some(idx);
            }
            if let Some(&idx) = unescaped_idx.get(&qualified) {
                return Some(idx);
            }
        }
    }
    // 3. Raw (un-unescaped) fallback
    if parent_raw != parent_unesc {
        if let Some(&idx) = raw_idx.get(parent_raw) {
            return Some(idx);
        }
        if let Some(lib) = child_lib {
            if !parent_raw.contains(':') {
                let qualified = format!("{}:{}", lib, parent_raw);
                if let Some(&idx) = raw_idx.get(&qualified) {
                    return Some(idx);
                }
            }
        }
    }
    None
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn validate_extends_chain(
    idx: usize,
    raw_syms: &[RawLibSymbol],
    raw_idx: &BTreeMap<String, usize>,
    unescaped_idx: &BTreeMap<String, usize>,
    depth_cache: &mut [Option<usize>],
    visited: &mut [bool],
    depth: usize,
    missing_notes: &mut BTreeSet<String>,
) -> Result<usize, CoreError> {
    if let Some(d) = depth_cache[idx] {
        return Ok(d);
    }
    let raw = &raw_syms[idx];
    let key = raw.key.as_str();
    if depth > MAX_EXTENDS_DEPTH {
        return Err(CoreError::fmt(format_args!(
            "kicad_sch: symbol '{}' exceeds MAX_EXTENDS_DEPTH ({})",
            key, MAX_EXTENDS_DEPTH
        )));
    }
    if visited[idx] {
        return Err(CoreError::fmt(format_args!(
            "kicad_sch: cyclic (extends ...) detected at symbol '{}'",
            key
        )));
    }
    visited[idx] = true;
    let chain_depth = if let Some(parent_raw) = &raw.extends {
        if let Some(parent_idx) =
            find_extends_parent_idx(key, parent_raw, raw_idx, unescaped_idx)
        {
            let pd = validate_extends_chain(
                parent_idx,
                raw_syms,
                raw_idx,
                unescaped_idx,
                depth_cache,
                visited,
                depth + 1,
                missing_notes,
            )?;
            let cd = pd + 1;
            if cd > MAX_EXTENDS_DEPTH {
                return Err(CoreError::fmt(format_args!(
                    "kicad_sch: symbol '{}' exceeds MAX_EXTENDS_DEPTH ({})",
                    key, MAX_EXTENDS_DEPTH
                )));
            }
            cd
        } else {
            missing_notes.insert(format!(
                "lib_symbol '{}' extends unresolved parent '{}'",
                key, parent_raw
            ));
            0
        }
    } else {
        0
    };
    visited[idx] = false;
    depth_cache[idx] = Some(chain_depth);
    Ok(chain_depth)
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn resolve_lib_symbol(
    idx: usize,
    raw_syms: &[RawLibSymbol],
    raw_idx: &BTreeMap<String, usize>,
    unescaped_idx: &BTreeMap<String, usize>,
    resolved_cache: &mut [Option<ResolvedLibSymbol>],
    visited: &mut [bool],
    depth: usize,
    total_resolved_pins: &mut usize,
    missing_notes: &mut BTreeSet<String>,
) -> Result<(), CoreError> {
    if resolved_cache[idx].is_some() {
        return Ok(());
    }
    let raw = &raw_syms[idx];
    let key = raw.key.as_str();
    if depth > MAX_EXTENDS_DEPTH {
        return Err(CoreError::fmt(format_args!(
            "kicad_sch: symbol '{}' exceeds MAX_EXTENDS_DEPTH ({})",
            key, MAX_EXTENDS_DEPTH
        )));
    }
    if visited[idx] {
        return Err(CoreError::fmt(format_args!(
            "kicad_sch: cyclic (extends ...) detected at symbol '{}'",
            key
        )));
    }
    visited[idx] = true;

    let mut resolved = if let Some(parent_raw) = &raw.extends {
        if let Some(parent_idx) =
            find_extends_parent_idx(key, parent_raw, raw_idx, unescaped_idx)
        {
            resolve_lib_symbol(
                parent_idx,
                raw_syms,
                raw_idx,
                unescaped_idx,
                resolved_cache,
                visited,
                depth + 1,
                total_resolved_pins,
                missing_notes,
            )?;
            let parent = resolved_cache[parent_idx].as_ref().unwrap();
            let chain_depth = parent.chain_depth + 1;
            if chain_depth > MAX_EXTENDS_DEPTH {
                return Err(CoreError::fmt(format_args!(
                    "kicad_sch: symbol '{}' exceeds MAX_EXTENDS_DEPTH ({})",
                    key, MAX_EXTENDS_DEPTH
                )));
            }
            if *total_resolved_pins + parent.pins.len() > MAX_TOTAL_RESOLVED_LIB_PINS {
                return Err(CoreError::fmt(format_args!(
                    "kicad_sch: total resolved library pins exceeds MAX_TOTAL_RESOLVED_LIB_PINS ({})",
                    MAX_TOTAL_RESOLVED_LIB_PINS
                )));
            }
            let mut pins = parent.pins.clone();
            for cp in &raw.pins {
                if let Some(slot) = pins.iter_mut().find(|pp| {
                    pp.unit == cp.unit && pp.convert == cp.convert && pp.number == cp.number
                }) {
                    *slot = cp.clone();
                } else {
                    if *total_resolved_pins + pins.len() + 1 > MAX_TOTAL_RESOLVED_LIB_PINS {
                        return Err(CoreError::fmt(format_args!(
                            "kicad_sch: total resolved library pins exceeds MAX_TOTAL_RESOLVED_LIB_PINS ({})",
                            MAX_TOTAL_RESOLVED_LIB_PINS
                        )));
                    }
                    pins.push(cp.clone());
                }
            }
            ResolvedLibSymbol {
                is_power: parent.is_power || raw.is_power,
                pins,
                chain_depth,
            }
        } else {
            missing_notes.insert(format!(
                "lib_symbol '{}' extends unresolved parent '{}'",
                key, parent_raw
            ));
            if *total_resolved_pins + raw.pins.len() > MAX_TOTAL_RESOLVED_LIB_PINS {
                return Err(CoreError::fmt(format_args!(
                    "kicad_sch: total resolved library pins exceeds MAX_TOTAL_RESOLVED_LIB_PINS ({})",
                    MAX_TOTAL_RESOLVED_LIB_PINS
                )));
            }
            ResolvedLibSymbol {
                is_power: raw.is_power,
                pins: raw.pins.clone(),
                chain_depth: 0,
            }
        }
    } else {
        if *total_resolved_pins + raw.pins.len() > MAX_TOTAL_RESOLVED_LIB_PINS {
            return Err(CoreError::fmt(format_args!(
                "kicad_sch: total resolved library pins exceeds MAX_TOTAL_RESOLVED_LIB_PINS ({})",
                MAX_TOTAL_RESOLVED_LIB_PINS
            )));
        }
        ResolvedLibSymbol {
            is_power: raw.is_power,
            pins: raw.pins.clone(),
            chain_depth: 0,
        }
    };

    // Keep child's own is_power flag authoritative if set
    resolved.is_power |= raw.is_power;
    *total_resolved_pins += resolved.pins.len();
    visited[idx] = false;
    resolved_cache[idx] = Some(resolved);
    Ok(())
}

#[inline(never)]
fn lookup_lib_sym_idx(
    ps: &PlacedSymbol,
    raw_idx: &BTreeMap<String, usize>,
    unescaped_idx: &BTreeMap<String, usize>,
) -> Option<usize> {
    if let Some(ln) = &ps.lib_name {
        if let Some(&idx) = raw_idx.get(ln) {
            return Some(idx);
        }
        let u = unescape_kicad_sym_name(ln);
        if let Some(&idx) = unescaped_idx.get(&u) {
            return Some(idx);
        }
    }
    if let Some(&idx) = raw_idx.get(&ps.lib_id) {
        return Some(idx);
    }
    let u = unescape_kicad_sym_name(&ps.lib_id);
    unescaped_idx.get(&u).copied()
}

#[inline(never)]
fn lookup_resolved_lib_sym<'a>(
    ps: &PlacedSymbol,
    raw_idx: &BTreeMap<String, usize>,
    unescaped_idx: &BTreeMap<String, usize>,
    resolved: &'a [Option<ResolvedLibSymbol>],
) -> Option<&'a ResolvedLibSymbol> {
    let idx = lookup_lib_sym_idx(ps, raw_idx, unescaped_idx)?;
    resolved[idx].as_ref()
}

#[inline(never)]
fn parse_kicad6_symbol_instances(
    inst_node: &[SExpr],
    out_vec: &mut Vec<Kicad6Instance>,
    out_idx: &mut BTreeMap<String, usize>,
) {
    for child in inst_node.iter().skip(1) {
        let Some(sub) = child.as_list() else {
            continue;
        };
        if sub.first().and_then(|e| e.as_atom()) != Some("path") {
            continue;
        }
        let Some(path_str) = sub.get(1).and_then(|e| e.as_atom()) else {
            continue;
        };
        let sym_uuid = path_str.rsplit('/').next().unwrap_or("").trim();
        if sym_uuid.is_empty() {
            continue;
        }
        let reference = find_child(sub, "reference")
            .and_then(|n| n.get(1))
            .and_then(|e| e.as_atom())
            .unwrap_or("")
            .to_string();
        let unit = find_child(sub, "unit")
            .and_then(|n| n.get(1))
            .and_then(|e| e.as_atom())
            .and_then(|s| s.parse::<u32>().ok());
        let value = find_child(sub, "value")
            .and_then(|n| n.get(1))
            .and_then(|e| e.as_atom())
            .unwrap_or("")
            .to_string();
        let footprint = find_child(sub, "footprint")
            .and_then(|n| n.get(1))
            .and_then(|e| e.as_atom())
            .unwrap_or("")
            .to_string();

        let inst = Kicad6Instance {
            reference,
            unit,
            value,
            footprint,
        };
        if let Some(&idx) = out_idx.get(sym_uuid) {
            out_vec[idx] = inst;
        } else {
            let idx = out_vec.len();
            out_vec.push(inst);
            out_idx.insert(sym_uuid.to_string(), idx);
        }
    }
}

#[inline(never)]
fn parse_placed_symbol(
    sub: &[SExpr],
    root_uuid: &str,
    kicad6_instances: &[Kicad6Instance],
    kicad6_idx: &BTreeMap<String, usize>,
) -> Result<Option<PlacedSymbol>, CoreError> {
    let Some(lib_id) = find_child(sub, "lib_id")
        .and_then(|n| n.get(1))
        .and_then(|e| e.as_atom())
    else {
        return Ok(None);
    };
    let lib_name = find_child(sub, "lib_name")
        .and_then(|n| n.get(1))
        .and_then(|e| e.as_atom())
        .map(String::from);

    let Some(at) = find_child(sub, "at") else {
        return Ok(None);
    };
    if at.len() < 3 {
        return Err(CoreError::from_str("kicad_sch: malformed symbol (at x y [rot])"));
    }
    let x_nm = parse_sch_mm_nm(&at[1], "symbol.at.x")?;
    let y_nm = parse_sch_mm_nm(&at[2], "symbol.at.y")?;
    let mut non_ortho_rot: Option<f64> = None;
    let rot_deg = if let Some(rot_expr) = at.get(3) {
        let deg = parse_f64(rot_expr, "symbol.at.rot")
            .map_err(|e| CoreError::new(e.msg.replacen("kicad_mod:", "kicad_sch:", 1)))?;
        let snapped = (deg / 90.0).round() * 90.0;
        if (deg - snapped).abs() > 1e-3 {
            non_ortho_rot = Some(deg);
        }
        ((deg / 90.0).round() as i64).rem_euclid(4) * 90
    } else {
        0
    };

    let mut mirrors: Vec<u8> = Vec::new();
    let mut unit: u32 = 1;
    let mut convert: u32 = 1;
    let mut refdes = String::new();
    let mut tracera_ref: Option<String> = None;
    let mut value = String::new();
    let mut footprint = String::new();
    let mut lcsc: Option<String> = None;
    let mut mpn: Option<String> = None;
    let mut dnp = false;
    let mut sym_uuid = String::new();
    let mut inline_inst: Option<(Option<String>, Option<u32>)> = None;

    for child in sub.iter().skip(1) {
        let Some(c) = child.as_list() else {
            continue;
        };
        let Some(tag) = c.first().and_then(|e| e.as_atom()) else {
            continue;
        };
        match tag {
            "mirror" => {
                for arg in c.iter().skip(1) {
                    match arg.as_atom() {
                        Some("x") | Some("X") => mirrors.push(b'x'),
                        Some("y") | Some("Y") => mirrors.push(b'y'),
                        _ => {}
                    }
                }
            }
            "unit" => {
                if let Some(u) = c
                    .get(1)
                    .and_then(|e| e.as_atom())
                    .and_then(|s| s.parse::<u32>().ok())
                {
                    unit = u;
                }
            }
            "convert" | "body_style" => {
                if let Some(cv) = c
                    .get(1)
                    .and_then(|e| e.as_atom())
                    .and_then(|s| s.parse::<u32>().ok())
                {
                    convert = cv;
                }
            }
            "uuid" => {
                if let Some(u) = c.get(1).and_then(|e| e.as_atom()) {
                    sym_uuid = u.to_string();
                }
            }
            "dnp" => {
                let is_yes = c.get(1).and_then(|e| e.as_atom()).is_none_or(|a| {
                    !matches!(a.to_ascii_lowercase().as_str(), "no" | "false" | "0")
                });
                if is_yes {
                    dnp = true;
                }
            }
            "property" => {
                let Some(pname) = c.get(1).and_then(|e| e.as_atom()) else {
                    continue;
                };
                let pval = c.get(2).and_then(|e| e.as_atom()).unwrap_or("");
                // Validate effects hide syntax tolerantly (bare hide or (hide yes|no))
                if let Some(eff) = find_child(c, "effects") {
                    let _ = is_hidden_flag(eff);
                }
                match pname {
                    "Reference" => refdes = pval.to_string(),
                    "Tracera_Ref" => {
                        let t = pval.trim();
                        if !t.is_empty() {
                            tracera_ref = Some(t.to_string());
                        }
                    }
                    "Value" => value = pval.to_string(),
                    "Footprint" => footprint = pval.to_string(),
                    _ => assign_symbol_property(pname, pval, &mut lcsc, &mut mpn, &mut dnp),
                }
            }
            "instances" => {
                inline_inst = parse_inline_instances(c, root_uuid);
            }
            _ => {}
        }
    }

    // Apply instance overrides: inline (instances ...) in KiCad 7/8/9, else root (symbol_instances ...) in KiCad 6
    if let Some((inst_ref, inst_unit)) = inline_inst {
        if let Some(r) = inst_ref {
            if !r.is_empty() {
                refdes = r;
            }
        }
        if let Some(u) = inst_unit {
            if u > 0 {
                unit = u;
            }
        }
    } else if !sym_uuid.is_empty() {
        if let Some(&idx) = kicad6_idx.get(&sym_uuid) {
            let k6 = &kicad6_instances[idx];
            if !k6.reference.is_empty() {
                refdes = k6.reference.clone();
            }
            if let Some(u) = k6.unit {
                if u > 0 {
                    unit = u;
                }
            }
            if !k6.value.is_empty() {
                value = k6.value.clone();
            }
            if !k6.footprint.is_empty() {
                footprint = k6.footprint.clone();
            }
        }
    }

    Ok(Some(PlacedSymbol {
        lib_id: lib_id.to_string(),
        lib_name,
        x_nm,
        y_nm,
        rot_deg,
        mirrors,
        unit,
        convert,
        refdes,
        value,
        footprint,
        lcsc,
        mpn,
        dnp,
        tracera_ref,
        non_ortho_rot,
    }))
}

fn parse_inline_instances(
    inst_node: &[SExpr],
    root_uuid: &str,
) -> Option<(Option<String>, Option<u32>)> {
    let want_path = if root_uuid.is_empty() {
        String::new()
    } else {
        format!("/{}", root_uuid)
    };
    let mut fallback: Option<(Option<String>, Option<u32>)> = None;

    for proj in inst_node.iter().skip(1) {
        let Some(psub) = proj.as_list() else {
            continue;
        };
        if psub.first().and_then(|e| e.as_atom()) != Some("project") {
            continue;
        }
        for path_item in psub.iter().skip(2) {
            let Some(path_sub) = path_item.as_list() else {
                continue;
            };
            if path_sub.first().and_then(|e| e.as_atom()) != Some("path") {
                continue;
            }
            let pstr = path_sub.get(1).and_then(|e| e.as_atom()).unwrap_or("");
            let r = find_child(path_sub, "reference")
                .and_then(|n| n.get(1))
                .and_then(|e| e.as_atom())
                .map(String::from);
            let u = find_child(path_sub, "unit")
                .and_then(|n| n.get(1))
                .and_then(|e| e.as_atom())
                .and_then(|s| s.parse::<u32>().ok());
            if !want_path.is_empty() && pstr == want_path {
                return Some((r, u));
            }
            if fallback.is_none() || pstr == "/" {
                fallback = Some((r, u));
            }
        }
    }
    fallback
}

fn assign_symbol_property(
    name: &str,
    val: &str,
    lcsc: &mut Option<String>,
    mpn: &mut Option<String>,
    dnp: &mut bool,
) {
    let lower = name.to_ascii_lowercase();
    if lower == "lcsc" || lower == "lcsc#" || lower == "lcsc part" || lower == "lcsc_part" {
        if !val.is_empty() && val != "~" && lcsc.is_none() {
            *lcsc = Some(val.to_string());
        }
    } else if lower == "mpn" || lower == "mfr_part" || lower == "manufacturer part number" {
        if !val.is_empty() && val != "~" && mpn.is_none() {
            *mpn = Some(val.to_string());
        }
    } else if lower == "dnp" || lower == "do not populate" {
        let v = val.trim().to_ascii_lowercase();
        if matches!(v.as_str(), "1" | "true" | "yes" | "dnp") {
            *dnp = true;
        }
    }
}

#[inline(never)]
fn parse_wire(wire_sub: &[SExpr], out: &mut Vec<WireSeg>) -> Result<(), CoreError> {
    let Some(pts_node) = find_child(wire_sub, "pts") else {
        return Ok(());
    };
    let mut pts = Vec::new();
    for item in pts_node.iter().skip(1) {
        if let Some(xy) = item.as_list() {
            if xy.first().and_then(|e| e.as_atom()) == Some("xy") {
                pts.push(parse_snapped_xy(xy, "wire.pts.xy")?);
            }
        }
    }
    for pair in pts.windows(2) {
        if out.len() >= MAX_SCH_WIRES {
            return Err(CoreError::fmt(format_args!(
                "kicad_sch: wire segment count exceeds MAX_SCH_WIRES ({})",
                MAX_SCH_WIRES
            )));
        }
        out.push((pair[0], pair[1]));
    }
    Ok(())
}

/// Proven 8-case KiCad pin transform `M = T_mirror * M_srot`:
/// 1. Rotation applied FIRST (converting lib Y-up `(px, py)` to sheet Y-down `(dx, dy)`):
///    - `0°   -> ( px, -py)`
///    - `90°  -> (-py, -px)`
///    - `180° -> (-px,  py)`
///    - `270° -> ( py,  px)`
/// 2. Mirror applied SECOND (`x` negates `dy`, `y` negates `dx`, sequentially if both present).
/// 3. Added to `(sx, sy)` and snapped to `10_000 nm` (`0.01 mm`) pure `i64` grid.
fn transform_pin_tip(
    sx: i64,
    sy: i64,
    rot_deg: i64,
    mirrors: &[u8],
    px: i64,
    py: i64,
) -> (i64, i64) {
    let (mut dx, mut dy) = match rot_deg.rem_euclid(360) {
        0 => (px, -py),
        90 => (-py, -px),
        180 => (-px, py),
        270 => (py, px),
        _ => (px, -py),
    };
    for &m in mirrors {
        match m {
            b'x' => dy = -dy,
            b'y' => dx = -dx,
            _ => {}
        }
    }
    snap_pt(sx + dx, sy + dy)
}

#[inline]
fn get_or_insert_pt(
    dsu: &mut Dsu,
    pt_nodes: &mut BTreeMap<(i64, i64), usize>,
    pt: (i64, i64),
) -> usize {
    *pt_nodes.entry(pt).or_insert_with(|| dsu.make_set())
}

fn point_on_segment(p: (i64, i64), a: (i64, i64), b: (i64, i64)) -> bool {
    let min_x = a.0.min(b.0);
    let max_x = a.0.max(b.0);
    let min_y = a.1.min(b.1);
    let max_y = a.1.max(b.1);
    if p.0 < min_x || p.0 > max_x || p.1 < min_y || p.1 > max_y {
        return false;
    }
    if p == a || p == b {
        return true;
    }
    let dx1 = (b.0 - a.0) as i128;
    let dy1 = (b.1 - a.1) as i128;
    let dx2 = (p.0 - a.0) as i128;
    let dy2 = (p.1 - a.1) as i128;
    let cross = dx1 * dy2 - dy1 * dx2;
    if cross == 0 {
        return true;
    }
    if dx1 != 0 && dy1 != 0 {
        // Coordinates are snapped multiples of SCH_SNAP_NM; scale down so scross^2 never overflows i128.
        let s = SCH_SNAP_NM as i128;
        let sdx1 = dx1 / s;
        let sdy1 = dy1 / s;
        let sdx2 = dx2 / s;
        let sdy2 = dy2 / s;
        let scross = sdx1 * sdy2 - sdy1 * sdx2;
        let slen_sq = sdx1 * sdx1 + sdy1 * sdy1;
        return scross * scross <= slen_sq;
    }
    false
}

#[inline(never)]
fn sort_coord_idx(items: &mut [(i64, usize)]) {
    const GAPS: &[usize] = &[701, 301, 132, 57, 23, 10, 4, 1];
    let n = items.len();
    for &gap in GAPS {
        if gap >= n {
            continue;
        }
        for i in gap..n {
            let tmp = items[i];
            let mut j = i;
            while j >= gap && items[j - gap] > tmp {
                items[j] = items[j - gap];
                j -= gap;
            }
            items[j] = tmp;
        }
    }
}

#[inline(never)]
fn lower_bound_coord(items: &[(i64, usize)], coord: i64) -> usize {
    let mut lo = 0;
    let mut hi = items.len();
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if items[mid].0 < coord {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    lo
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn union_point_with_wires(
    pt: GridPt,
    pt_node: usize,
    wires: &[WireSeg],
    wire_end_nodes: &[usize],
    horiz_wires: &[(i64, usize)],
    vert_wires: &[(i64, usize)],
    diag_wires: &[usize],
    dsu: &mut Dsu,
) {
    let mut hi = lower_bound_coord(horiz_wires, pt.1);
    while hi < horiz_wires.len() && horiz_wires[hi].0 == pt.1 {
        let widx = horiz_wires[hi].1;
        let (a, b) = wires[widx];
        if pt.0 >= a.0.min(b.0) && pt.0 <= a.0.max(b.0) {
            dsu.union(pt_node, wire_end_nodes[widx]);
        }
        hi += 1;
    }
    let mut vi = lower_bound_coord(vert_wires, pt.0);
    while vi < vert_wires.len() && vert_wires[vi].0 == pt.0 {
        let widx = vert_wires[vi].1;
        let (a, b) = wires[widx];
        if pt.1 >= a.1.min(b.1) && pt.1 <= a.1.max(b.1) {
            dsu.union(pt_node, wire_end_nodes[widx]);
        }
        vi += 1;
    }
    for &widx in diag_wires {
        let (a, b) = wires[widx];
        if point_on_segment(pt, a, b) {
            dsu.union(pt_node, wire_end_nodes[widx]);
        }
    }
}

fn cmp_pin_id(a: &str, b: &str) -> std::cmp::Ordering {
    match (a.parse::<u64>(), b.parse::<u64>()) {
        (Ok(na), Ok(nb)) => na.cmp(&nb).then_with(|| a.cmp(b)),
        (Ok(_), Err(_)) => std::cmp::Ordering::Less,
        (Err(_), Ok(_)) => std::cmp::Ordering::Greater,
        (Err(_), Err(_)) => a.cmp(b),
    }
}

#[inline(never)]
fn sort_pin_ids(ids: &mut [String]) {
    const GAPS: &[usize] = &[701, 301, 132, 57, 23, 10, 4, 1];
    let n = ids.len();
    for &gap in GAPS {
        if gap >= n {
            continue;
        }
        for i in gap..n {
            let mut j = i;
            while j >= gap && cmp_pin_id(&ids[j - gap], &ids[j]) == std::cmp::Ordering::Greater {
                ids.swap(j - gap, j);
                j -= gap;
            }
        }
    }
}

#[inline(never)]
fn sort_net_candidates(cands: &mut [(u8, String, Vec<PadRef>, bool)]) {
    const GAPS: &[usize] = &[701, 301, 132, 57, 23, 10, 4, 1];
    let n = cands.len();
    for &gap in GAPS {
        if gap >= n {
            continue;
        }
        for i in gap..n {
            let mut j = i;
            while j >= gap {
                let a = &cands[j - gap];
                let b = &cands[j];
                let ord = a
                    .0
                    .cmp(&b.0)
                    .then_with(|| a.1.cmp(&b.1))
                    .then_with(|| a.2.cmp(&b.2));
                if ord == std::cmp::Ordering::Greater {
                    cands.swap(j - gap, j);
                    j -= gap;
                } else {
                    break;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_8_case_pin_transform_matrix_and_sequential_mirror() {
        let sx = 100 * NM_PER_MM;
        let sy = 50 * NM_PER_MM;
        let px = 2_540_000_i64; // 2.54 mm
        let py = 5_080_000_i64; // 5.08 mm

        // No mirror (4 rotations)
        assert_eq!(transform_pin_tip(sx, sy, 0, &[], px, py), (102_540_000, 44_920_000));
        assert_eq!(transform_pin_tip(sx, sy, 90, &[], px, py), (94_920_000, 47_460_000));
        assert_eq!(transform_pin_tip(sx, sy, 180, &[], px, py), (97_460_000, 55_080_000));
        assert_eq!(transform_pin_tip(sx, sy, 270, &[], px, py), (105_080_000, 52_540_000));

        // Mirror X (negates dy after rotation)
        assert_eq!(transform_pin_tip(sx, sy, 0, b"x", px, py), (102_540_000, 55_080_000));
        assert_eq!(transform_pin_tip(sx, sy, 90, b"x", px, py), (94_920_000, 52_540_000));
        assert_eq!(transform_pin_tip(sx, sy, 180, b"x", px, py), (97_460_000, 44_920_000));
        assert_eq!(transform_pin_tip(sx, sy, 270, b"x", px, py), (105_080_000, 47_460_000));

        // Mirror Y (negates dx after rotation)
        assert_eq!(transform_pin_tip(sx, sy, 0, b"y", px, py), (97_460_000, 44_920_000));
        assert_eq!(transform_pin_tip(sx, sy, 90, b"y", px, py), (105_080_000, 47_460_000));
        assert_eq!(transform_pin_tip(sx, sy, 180, b"y", px, py), (102_540_000, 55_080_000));
        assert_eq!(transform_pin_tip(sx, sy, 270, b"y", px, py), (94_920_000, 52_540_000));

        // Both X + Y sequential mirror
        assert_eq!(transform_pin_tip(sx, sy, 0, b"xy", px, py), (97_460_000, 55_080_000));
        assert_eq!(transform_pin_tip(sx, sy, 90, b"xy", px, py), (105_080_000, 52_540_000));
    }

    #[test]
    fn test_kicad8_power_value_rule_pwr_flag_no_merge_and_wire_crossing_vs_junction() {
        let src = r##"(kicad_sch (version 20231120) (generator "eeschema") (generator_version "8.0")
          (uuid "11111111-2222-3333-4444-555555555555")
          (paper "A0")
          (lib_symbols
            (symbol "Device:R"
              (pin_numbers hide)
              (pin_names (offset 0) hide)
              (symbol "R_1_1"
                (pin passive line (at 0 3.81 270) (length 1.27)
                  (name "~" (effects (font (size 1.27 1.27))))
                  (number "1" (effects (font (size 1.27 1.27))))
                )
                (pin passive line (at 0 -3.81 90) (length 1.27)
                  (name "~" (effects (font (size 1.27 1.27))))
                  (number "2" (effects (font (size 1.27 1.27))))
                )
              )
            )
            (symbol "power:+3V3" (power)
              (symbol "+3V3_1_1"
                (pin power_in line (at 0 0 90) (length 0) hide
                  (name "~" (effects (font (size 1.27 1.27))))
                  (number "1" (effects (font (size 1.27 1.27))))
                )
              )
            )
            (symbol "power:+5V" (power)
              (symbol "+5V_1_1"
                (pin power_in line (at 0 0 90) (length 0) hide
                  (name "~" (effects (font (size 1.27 1.27))))
                  (number "1" (effects (font (size 1.27 1.27))))
                )
              )
            )
            (symbol "power:PWR_FLAG" (power)
              (symbol "PWR_FLAG_1_1"
                (pin power_out line (at 0 0 90) (length 0)
                  (name "pwr" (effects (font (size 1.27 1.27))))
                  (number "1" (effects (font (size 1.27 1.27))))
                )
              )
            )
          )

          ; R1 at A0 right margin (1150.0 mm > MAX_COORD_NM = 1000 mm!)
          ; pin1=(1150, 46.19), pin2=(1150, 53.81)
          (symbol (lib_id "Device:R") (at 1150 50 0) (unit 1)
            (dnp yes)
            (uuid "aaaa")
            (property "Reference" "R1" (at 0 0 0) (effects (font (size 1.27 1.27))))
            (property "Value" "10k" (at 0 0 0) (effects (font (size 1.27 1.27))))
            (property "Footprint" "Resistor_SMD:R_0603_1608Metric" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
            (property "LCSC" "C25804" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
            (instances (project "p" (path "/11111111-2222-3333-4444-555555555555" (reference "R1") (unit 1))))
          )
          ; R2 at (1170, 50): pin1=(1170, 46.19), pin2=(1170, 53.81)
          (symbol (lib_id "Device:R") (at 1170 50 0) (unit 1)
            (uuid "bbbb")
            (property "Reference" "R2" (at 0 0 0) (effects (font (size 1.27 1.27))))
            (property "Value" "4k7" (at 0 0 0) (effects (font (size 1.27 1.27))))
            (property "Footprint" "Resistor_SMD:R_0603_1608Metric" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
            (instances (project "p" (path "/11111111-2222-3333-4444-555555555555" (reference "R2") (unit 1))))
          )
          ; R3 at (1160, 70): pin1=(1160, 66.19), pin2=(1160, 73.81)
          (symbol (lib_id "Device:R") (at 1160 70 0) (unit 1)
            (uuid "cccc")
            (property "Reference" "R3" (at 0 0 0) (effects (font (size 1.27 1.27))))
            (property "Value" "1k" (at 0 0 0) (effects (font (size 1.27 1.27))))
            (property "Footprint" "Resistor_SMD:R_0603_1608Metric" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
            (instances (project "p" (path "/11111111-2222-3333-4444-555555555555" (reference "R3") (unit 1))))
          )

          ; +3V3 on R1.1 and PWR_FLAG #FLG01 on R1.1
          (symbol (lib_id "power:+3V3") (at 1150 46.19 0) (unit 1)
            (property "Reference" "#PWR01" (at 0 0 0))
            (property "Value" "+3V3" (at 0 0 0))
          )
          (symbol (lib_id "power:PWR_FLAG") (at 1150 46.19 0) (unit 1)
            (property "Reference" "#FLG01" (at 0 0 0))
            (property "Value" "PWR_FLAG" (at 0 0 0))
          )

          ; +5V on R2.1 and a SECOND PWR_FLAG #FLG02 on R2.1 (MUST NOT merge +3V3 and +5V!)
          (symbol (lib_id "power:+5V") (at 1170 46.19 0) (unit 1)
            (property "Reference" "#PWR02" (at 0 0 0))
            (property "Value" "+5V" (at 0 0 0))
          )
          (symbol (lib_id "power:PWR_FLAG") (at 1170 46.19 0) (unit 1)
            (property "Reference" "#FLG02" (at 0 0 0))
            (property "Value" "PWR_FLAG" (at 0 0 0))
          )

          ; Wire A: horizontal from R1.2 (1150, 53.81) to R2.2 (1170, 53.81) — named via interior label "BUS_A"
          (wire (pts (xy 1150 53.81) (xy 1170 53.81)))
          (label "BUS_A" (at 1160 53.81 0) (effects (font (size 1.27 1.27))))

          ; Wire B: vertical from R3.1 (1160, 66.19) crossing Wire A at (1160, 53.81) -> wait: put label away from crossing!
          ; Move crossing to (1155, 53.81) with NO junction!
          (wire (pts (xy 1160 66.19) (xy 1155 66.19) (xy 1155 48.0)))
          (label "CROSS_ONLY" (at 1155 60.0 0) (effects (font (size 1.27 1.27))))

          ; No-connect on R3.2
          (no_connect (at 1160 73.81))

          ; Unknown/hierarchical forms to verify tolerance + diagnostic notes
          (sheet (at 10 10) (size 20 20))
          (bus_entry (at 30 30) (size 2.54 2.54))
          (sheet_instances (path "/" (page "1")))
          (bus_alias "I2C" (members "SDA" "SCL"))
        )"##;

        let mut st = BoardState::new();
        let summary = import_kicad_sch(src, &mut st).unwrap();

        assert_eq!(summary.version, "20231120");
        assert!(st.outline.is_none(), "Phase-1 outline must remain None");
        // Only R1, R2, R3 — #PWR* and #FLG* skipped
        assert_eq!(st.components.len(), 3);
        assert!(st.components.contains_key("R1"));
        assert!(st.components.contains_key("R2"));
        assert!(st.components.contains_key("R3"));
        assert_eq!(st.components["R1"].footprint_name, "R_0603_1608Metric");
        assert_eq!(st.components["R1"].lcsc.as_deref(), Some("C25804"));
        assert!(st.components["R1"].dnp);
        assert!(st.components["R3"].nc_pads.contains("2"));

        // +3V3 and +5V must stay SEPARATE despite both having PWR_FLAG, and both must be power_source
        let n3v3 = st.nets.get("+3V3").expect("+3V3 net from Value property");
        assert_eq!(n3v3.pads, vec![PadRef::new("R1", "1")]);
        assert!(n3v3.power_source);

        let n5v = st.nets.get("+5V").expect("+5V net from Value property");
        assert_eq!(n5v.pads, vec![PadRef::new("R2", "1")]);
        assert!(n5v.power_source);
        assert!(!st.nets.contains_key("~"), "must NOT name power net '~'");

        // Wire A (BUS_A) connects R1.2 & R2.2 via interior label, NOT R3.1 (uncut crossing at 1155, 53.81)
        let bus_a = st.nets.get("BUS_A").expect("BUS_A net");
        assert_eq!(bus_a.pads, vec![PadRef::new("R1", "2"), PadRef::new("R2", "2")]);

        let cross = st.nets.get("CROSS_ONLY").expect("CROSS_ONLY net");
        assert_eq!(cross.pads, vec![PadRef::new("R3", "1")]);

        // Diagnostic notes for (sheet ...) and (bus_entry ...)
        assert!(summary.notes.iter().any(|n| n.contains("(sheet ...)")));
        assert!(summary.notes.iter().any(|n| n.contains("(bus_entry ...)")));
    }

    #[test]
    fn test_kicad6_symbol_instances_multi_unit_extends_slash_and_kicad9_hide_no() {
        // Exercises:
        // - KiCad 6 root (symbol_instances ...) merging 2 units of U1
        // - (extends "Base{slash}Dual") with {slash} unescaping + same-lib lookup
        // - KiCad 9 (hide yes) / (hide no) + (embedded_fonts no)
        // - Legacy hidden global power pin on a non-power IC (!is_power && power_in && hidden)
        // - Explicit T-junction WITH (junction ...) vs WITHOUT (junction ...)
        // - Local (label "SIG") vs Global (global_label "SIG") staying separate when disconnected
        let src = r#"(kicad_sch (version 20250114) (generator "eeschema")
          (embedded_fonts no)
          (lib_symbols
            (symbol "MyLib:Base/Dual"
              (pin_numbers (hide no))
              (pin_names (offset 0.5) (hide yes))
              (symbol "Base/Dual_0_1"
                (pin power_in line (at 0 10.16 270) (length 2.54) (hide yes)
                  (name "VDD" (effects (font (size 1.27 1.27))))
                  (number "8" (effects (font (size 1.27 1.27))))
                )
                (pin power_in line (at 0 -10.16 90) (length 2.54) (hide no)
                  (name "VSS" (effects (font (size 1.27 1.27))))
                  (number "4" (effects (font (size 1.27 1.27))))
                )
              )
              (symbol "Base/Dual_1_1"
                (pin input line (at -5.08 0 0) (length 2.54)
                  (name "IN1" (effects (font (size 1.27 1.27))))
                  (number "2" (effects (font (size 1.27 1.27))))
                )
                (pin output line (at 5.08 0 180) (length 2.54)
                  (name "OUT1" (effects (font (size 1.27 1.27))))
                  (number "1" (effects (font (size 1.27 1.27))))
                )
              )
              (symbol "Base/Dual_2_1"
                (pin input line (at -5.08 0 0) (length 2.54)
                  (name "IN2" (effects (font (size 1.27 1.27))))
                  (number "6" (effects (font (size 1.27 1.27))))
                )
                (pin output line (at 5.08 0 180) (length 2.54)
                  (name "OUT2" (effects (font (size 1.27 1.27))))
                  (number "7" (effects (font (size 1.27 1.27))))
                )
              )
            )
            (symbol "MyLib:DerivedDual"
              (extends "Base{slash}Dual")
            )
            (symbol "Device:R"
              (symbol "R_1_1"
                (pin passive line (at 0 2.54 270) (length 1.27) (name "~") (number "1"))
                (pin passive line (at 0 -2.54 90) (length 1.27) (name "~") (number "2"))
              )
            )
          )

          ; Unit 1 of U1 at (50, 50): IN1=(44.92, 50), OUT1=(55.08, 50), VSS=(50, 60.16), hidden VDD=(50, 39.84)
          (symbol (lib_id "MyLib:DerivedDual") (at 50 50 0) (unit 1)
            (uuid "u1-unit-a")
            (property "Reference" "U?" (at 0 0 0))
            (property "Value" "TL072" (at 0 0 0))
            (property "Footprint" "Package_SO:SOIC-8" (at 0 0 0))
          )
          ; Unit 2 of U1 at (100, 50): IN2=(94.92, 50), OUT2=(105.08, 50)
          (symbol (lib_id "MyLib:DerivedDual") (at 100 50 0) (unit 2)
            (uuid "u1-unit-b")
            (property "Reference" "U?" (at 0 0 0))
            (property "Value" "TL072" (at 0 0 0))
            (property "Footprint" "" (at 0 0 0))
          )

          ; R1 at (20, 50): pin1=(20, 47.46), pin2=(20, 52.54)
          (symbol (lib_id "Device:R") (at 20 50 0) (unit 1)
            (uuid "r1-uuid")
            (property "Reference" "R1" (at 0 0 0))
            (property "Value" "10k" (at 0 0 0))
            (property "Footprint" "R_0603" (at 0 0 0))
          )

          ; Global VDD connects to R1.1 and auto-connects to U1's hidden power_in pin 8 ("VDD")!
          (global_label "VDD" (at 20 47.46 0))

          ; Local label "SIG" on U1.OUT1 vs Global label "SIG" on U1.IN2 -> MUST STAY SEPARATE!
          (label "SIG" (at 55.08 50 0))
          (global_label "SIG" (at 94.92 50 0))

          ; T-junction WITH explicit (junction ...) connecting U1.IN1 (44.92, 50) to horizontal wire (20, 52.54)-(44.92, 52.54)
          (wire (pts (xy 20 52.54) (xy 44.92 52.54)))
          (wire (pts (xy 30 52.54) (xy 30 50) (xy 44.92 50)))
          (junction (at 30 52.54))

          ; KiCad 6 symbol_instances resolving U? -> U1 across both units
          (symbol_instances
            (path "/u1-unit-a" (reference "U1") (unit 1) (value "TL072") (footprint "Package_SO:SOIC-8"))
            (path "/u1-unit-b" (reference "U1") (unit 2) (value "TL072") (footprint "Package_SO:SOIC-8"))
          )
        )"#;

        let mut st = BoardState::new();
        let summary = import_kicad_sch(src, &mut st).unwrap();
        assert_eq!(summary.version, "20250114");
        assert_eq!(st.components.len(), 2);

        let u1 = &st.components["U1"];
        assert_eq!(u1.footprint_name, "SOIC-8");
        assert_eq!(u1.pads.len(), 6, "merged unit 0 + 1 + 2 pins: {:?}", u1.pads);
        assert_eq!(u1.pin_aliases.get("IN1"), Some(&vec!["2".to_string()]));
        assert_eq!(u1.pin_aliases.get("OUT2"), Some(&vec!["7".to_string()]));
        assert_eq!(u1.pin_aliases.get("VDD"), Some(&vec!["8".to_string()]));

        // Hidden global power_in pin 8 ("VDD") auto-connects to R1.1 via global_label "VDD"
        let vdd = st.nets.get("VDD").expect("VDD net");
        assert_eq!(vdd.pads, vec![PadRef::new("R1", "1"), PadRef::new("U1", "8")]);

        // Visible power_in pin 4 ("VSS", (hide no)) must NOT auto-connect globally
        assert!(!st.nets.contains_key("VSS"));

        // T-junction WITH junction connects R1.2 and U1.2 (IN1)
        let t_net = st
            .nets
            .values()
            .find(|n| n.pads.contains(&PadRef::new("R1", "2")))
            .expect("R1.2 connected via junction");
        assert_eq!(t_net.pads, vec![PadRef::new("R1", "2"), PadRef::new("U1", "2")]);

        // Local "SIG" (U1.1) and Global "SIG" (U1.6) must NOT merge
        let sig_global = st.nets.get("SIG").expect("Global SIG net");
        assert_eq!(sig_global.pads, vec![PadRef::new("U1", "6")]);
        let sig_local = st.nets.get("SIG_2").expect("Local SIG disambiguated net");
        assert_eq!(sig_local.pads, vec![PadRef::new("U1", "1")]);
    }

    #[test]
    fn test_extends_cycle_and_depth_guard_and_lib_name_override() {
        // 1. Cycle detection
        let cyclic = r#"(kicad_sch (version 20231120)
          (lib_symbols
            (symbol "Lib:A" (extends "B"))
            (symbol "Lib:B" (extends "A"))
          )
        )"#;
        let err = import_kicad_sch(cyclic, &mut BoardState::new()).unwrap_err();
        assert!(err.msg.contains("cyclic"), "got: {}", err.msg);

        // 2. Depth cap > MAX_EXTENDS_DEPTH
        let mut deep = String::from("(kicad_sch (version 20231120) (lib_symbols\n");
        deep.push_str("  (symbol \"Lib:S0\")\n");
        for i in 1..=(MAX_EXTENDS_DEPTH + 2) {
            deep.push_str(&format!(
                "  (symbol \"Lib:S{}\" (extends \"S{}\"))\n",
                i,
                i - 1
            ));
        }
        deep.push_str("))");
        let err = import_kicad_sch(&deep, &mut BoardState::new()).unwrap_err();
        assert!(err.msg.contains("MAX_EXTENDS_DEPTH"), "got: {}", err.msg);

        // 3. (lib_name ...) override on placed symbol
        let lib_name_src = r#"(kicad_sch (version 20231120)
          (lib_symbols
            (symbol "Device:R"
              (symbol "R_1_1"
                (pin passive line (at 0 2.54 270) (length 1.27) (name "~") (number "1"))
              )
            )
            (symbol "R_Custom"
              (symbol "R_Custom_1_1"
                (pin passive line (at 0 2.54 270) (length 1.27) (name "A") (number "1"))
                (pin passive line (at 0 -2.54 90) (length 1.27) (name "B") (number "2"))
              )
            )
          )
          (symbol (lib_id "Device:R") (lib_name "R_Custom") (at 10 10 0) (unit 1)
            (property "Reference" "R1" (at 0 0 0))
            (property "Value" "100R" (at 0 0 0))
          )
        )"#;
        let mut st = BoardState::new();
        import_kicad_sch(lib_name_src, &mut st).unwrap();
        assert_eq!(st.components["R1"].pads.len(), 2);
        assert_eq!(st.components["R1"].pin_aliases.get("A"), Some(&vec!["1".to_string()]));
        assert_eq!(st.components["R1"].pin_aliases.get("B"), Some(&vec!["2".to_string()]));
    }

    #[test]
    fn test_convert_body_style_uncut_t_power_fallback_and_decompile_roundtrip() {
        let src = r##"(kicad_sch (version 20230121) (generator "eeschema")
          (lib_symbols
            (symbol "Logic:Gate"
              (symbol "Gate_1_1"
                (pin input line (at -5.08 0 0) (length 2.54) (name "A_STD") (number "1"))
                (pin output line (at 5.08 0 180) (length 2.54) (name "Y_STD") (number "2"))
              )
              (symbol "Gate_1_2"
                (pin input line (at -5.08 0 0) (length 2.54) (name "A_ALT") (number "1"))
                (pin output line (at 5.08 0 180) (length 2.54) (name "Y_ALT") (number "2"))
              )
            )
            (symbol "power:GND_FALLBACK" (power)
              (symbol "GND_FALLBACK_1_1"
                (pin power_in line (at 0 0 90) (length 0) (name "GND") (number "1"))
              )
            )
          )
          ; U1 uses convert 2 (DeMorgan alternate body style)
          (symbol (lib_id "Logic:Gate") (at 50 50 0) (unit 1) (convert 2)
            (property "Reference" "U1" (at 0 0 0))
            (property "Value" "74HC00" (at 0 0 0))
            (property "Footprint" "Package_SO:SOIC-14" (at 0 0 0))
            (property "DNP" "true" (at 0 0 0))
          )
          ; U2 uses body_style 1 (KiCad 9 synonym for convert 1)
          (symbol (lib_id "Logic:Gate") (at 100 50 0) (unit 1) (body_style 1)
            (property "Reference" "U2" (at 0 0 0))
            (property "Value" "74HC00" (at 0 0 0))
            (property "Footprint" "Package_SO:SOIC-14" (at 0 0 0))
          )
          ; Power symbol with Value "~" -> must fall back to pin name "GND"
          (symbol (lib_id "power:GND_FALLBACK") (at 44.92 50 0) (unit 1)
            (property "Reference" "#PWR01" (at 0 0 0))
            (property "Value" "~" (at 0 0 0))
          )
          ; Uncut T-junction: wire 1 runs (55.08, 50) -> (94.92, 50); wire 2 terminates at midpoint (70, 50) -> (70, 60) with NO junction!
          (wire (pts (xy 55.08 50) (xy 94.92 50)))
          (wire (pts (xy 70 50) (xy 70 60)))
          ; Local label on wire 2 (70, 60) MUST NOT connect to wire 1!
          (label "BRANCH" (at 70 60 0))
          ; Local + Global labels graphically connected on U2.2 (105.08, 50) -> merge into ONE net "OUT_BUS"
          (label "OUT_BUS" (at 105.08 50 0))
          (global_label "OUT_BUS" (at 105.08 50 0))
        )"##;

        let (st, summary) = parse_kicad_sch(src, &DesignRules::jlcpcb_2l()).unwrap();
        assert_eq!(summary.version, "20230121");
        assert!(st.outline.is_none());

        let u1 = &st.components["U1"];
        assert!(u1.dnp);
        assert!(u1.pin_aliases.contains_key("A_ALT"));
        assert!(!u1.pin_aliases.contains_key("A_STD"));

        let u2 = &st.components["U2"];
        assert!(u2.pin_aliases.contains_key("A_STD"));
        assert!(!u2.pin_aliases.contains_key("A_ALT"));

        // Power fallback to pin name "GND"
        assert_eq!(st.nets["GND"].pads, vec![PadRef::new("U1", "1")]);

        // Uncut T-junction must NOT connect BRANCH label to U1.2-U2.1 net!
        assert!(!st.nets.contains_key("BRANCH"));
        let u1_u2_net = st
            .nets
            .values()
            .find(|n| n.pads == vec![PadRef::new("U1", "2"), PadRef::new("U2", "1")])
            .expect("U1.2 and U2.1 connected on uncut wire");
        assert!(u1_u2_net.name.starts_with("Net-("));

        // Graphically connected Local + Global "OUT_BUS" merged into single net
        assert_eq!(st.nets["OUT_BUS"].pads, vec![PadRef::new("U2", "2")]);
        assert!(!st.nets.contains_key("OUT_BUS_2"));

        // Phase-1 circuit-only decompilation works cleanly without board(...) or | at(0, 0)
        let trc = crate::decompile_board_to_trc(&st);
        assert!(!trc.contains("board("));
        assert!(!trc.contains("| at(0, 0)"));
        assert!(trc.contains("| pins(1=\"A_ALT\", 2=\"Y_ALT\")"));
        assert!(trc.contains("| dnp()"));
    }

    #[test]
    fn test_dos_caps_extends_lib_pins_placed_symbols_and_pin_instances() {
        // Build a 300-pin base library symbol
        let mut base_sym = String::from("  (symbol \"Lib:Big\" (symbol \"Big_0_1\"\n");
        for i in 1..=300 {
            base_sym.push_str(&format!(
                "    (pin passive line (at 0 {:.2} 0) (length 1.27) (name \"P{}\") (number \"{}\"))\n",
                (i as f64) * 2.54,
                i,
                i
            ));
        }
        base_sym.push_str("  ))\n");

        // 1. Lazy resolution: 150 UNREFERENCED children extending Big (45,000 potential pins) -> succeeds!
        let mut unref = String::from("(kicad_sch (version 20231120) (lib_symbols\n");
        unref.push_str(&base_sym);
        for i in 0..150 {
            unref.push_str(&format!("  (symbol \"Lib:C{}\" (extends \"Big\"))\n", i));
        }
        unref.push_str("))");
        assert!(import_kicad_sch(&unref, &mut BoardState::new()).is_ok());

        // 2. Referenced (extends) DoS: 115 referenced children * 300 pins > MAX_TOTAL_RESOLVED_LIB_PINS (32,768)
        let mut ref_bomb = String::from("(kicad_sch (version 20231120) (lib_symbols\n");
        ref_bomb.push_str(&base_sym);
        for i in 0..115 {
            ref_bomb.push_str(&format!("  (symbol \"Lib:C{}\" (extends \"Big\"))\n", i));
        }
        ref_bomb.push_str(")\n");
        for i in 0..115 {
            ref_bomb.push_str(&format!(
                "  (symbol (lib_id \"Lib:C{}\") (at {} 0 0) (unit 1) (property \"Reference\" \"U{}\" (at 0 0 0)) (property \"Value\" \"V\" (at 0 0 0)))\n",
                i, i * 10, i + 1
            ));
        }
        ref_bomb.push(')');
        let err = import_kicad_sch(&ref_bomb, &mut BoardState::new()).unwrap_err();
        assert!(
            err.msg.contains("MAX_TOTAL_RESOLVED_LIB_PINS"),
            "got: {}",
            err.msg
        );

        // 3. Expanded pin instance DoS: 230 placed instances of 300-pin Big = 69,000 > MAX_SCH_PIN_INSTANCES (65,536)
        let mut pin_bomb = String::from("(kicad_sch (version 20231120) (lib_symbols\n");
        pin_bomb.push_str(&base_sym);
        pin_bomb.push_str(")\n");
        for i in 0..230 {
            pin_bomb.push_str(&format!(
                "  (symbol (lib_id \"Lib:Big\") (at {} 0 0) (unit 1) (property \"Reference\" \"U1\" (at 0 0 0)) (property \"Value\" \"V\" (at 0 0 0)))\n",
                i * 10
            ));
        }
        pin_bomb.push(')');
        let err = import_kicad_sch(&pin_bomb, &mut BoardState::new()).unwrap_err();
        assert!(
            err.msg.contains("MAX_SCH_PIN_INSTANCES"),
            "got: {}",
            err.msg
        );

        // 4. Placed symbol cap: > MAX_SCH_PLACED_SYMBOLS (4,096)
        let mut sym_bomb = String::from("(kicad_sch (version 20231120) (lib_symbols)\n");
        for _ in 0..=MAX_SCH_PLACED_SYMBOLS {
            sym_bomb.push_str("  (symbol)\n");
        }
        sym_bomb.push(')');
        let err = import_kicad_sch(&sym_bomb, &mut BoardState::new()).unwrap_err();
        assert!(
            err.msg.contains("MAX_SCH_PLACED_SYMBOLS"),
            "got: {}",
            err.msg
        );
    }

    #[test]
    fn test_r3_a4_power_conflict_hidden_nc_rot_note_and_tracera_ref() {
        let sch = r##"(kicad_sch (version 20231120)
          (lib_symbols
            (symbol "power:+3V3" (power)
              (symbol "+3V3_0_1"
                (pin power_in line (at 0 0 90) (length 0) (name "+3V3") (number "1"))))
            (symbol "power:+5V" (power)
              (symbol "+5V_0_1"
                (pin power_in line (at 0 0 90) (length 0) (name "+5V") (number "1"))))
            (symbol "Device:R"
              (symbol "R_1_1"
                (pin passive line (at 0 3.81 270) (length 1.27) (name "~") (number "1"))
                (pin passive line (at 0 -3.81 90) (length 1.27) (name "~") (number "2"))))
            (symbol "Lib:HiddenPwr"
              (symbol "HiddenPwr_1_1"
                (pin passive line (at 0 0 0) (length 2.54) (name "SIG") (number "1"))
                (pin power_in line (at 0 -5.08 90) (length 0) hide (name "VDD_AUX") (number "2")))))
          (symbol (lib_id "power:+3V3") (at 10 10 0) (unit 1)
            (property "Reference" "#PWR01" (at 0 0 0))
            (property "Value" "+3V3" (at 0 0 0)))
          (symbol (lib_id "power:+5V") (at 20 10 0) (unit 1)
            (property "Reference" "#PWR02" (at 0 0 0))
            (property "Value" "+5V" (at 0 0 0)))
          (wire (pts (xy 10 10) (xy 20 10)))
          (symbol (lib_id "Device:R") (at 40 20 45) (unit 1)
            (property "Reference" "R1" (at 0 0 0))
            (property "Tracera_Ref" "R_LOAD" (at 0 0 0))
            (property "Value" "10k" (at 0 0 0)))
          (symbol (lib_id "Device:R") (at 60 20 0) (unit 1)
            (property "Reference" "R2" (at 0 0 0))
            (property "Tracera_Ref" "DUP_REF" (at 0 0 0))
            (property "Value" "1k" (at 0 0 0)))
          (symbol (lib_id "Device:R") (at 70 20 0) (unit 1)
            (property "Reference" "R3" (at 0 0 0))
            (property "Tracera_Ref" "DUP_REF" (at 0 0 0))
            (property "Value" "1k" (at 0 0 0)))
          (symbol (lib_id "Lib:HiddenPwr") (at 90 20 0) (unit 1)
            (property "Reference" "U1" (at 0 0 0))
            (property "Value" "IC" (at 0 0 0)))
          (no_connect (at 90 25.08)))"##;

        let mut st = BoardState::new();
        let sum = import_kicad_sch(sch, &mut st).unwrap();

        // 1. Shorted power symbols (+3V3 <-> +5V) emit conflict note + PWR_CONFLICT marker
        assert!(
            sum.notes.iter().any(|n| n.contains("conflicting global/power") && n.contains("+3V3") && n.contains("+5V")),
            "expected power conflict note, got {:?}",
            sum.notes
        );
        let marker = st
            .components
            .values()
            .find(|c| c.footprint_name == "PWR_CONFLICT")
            .expect("expected PWR_CONFLICT synthetic marker component");
        assert!(marker.pin_aliases.contains_key("+3V3"));
        assert!(marker.pin_aliases.contains_key("+5V"));

        // 2. Non-90° rotation (45°) emits diagnostic note
        assert!(
            sum.notes.iter().any(|n| n.contains("non-90") && n.contains("45.0")),
            "expected non-90 deg rotation note, got {:?}",
            sum.notes
        );

        // 3. Unique Tracera_Ref ("R_LOAD") restored; colliding ("DUP_REF") kept as R2/R3
        assert!(st.components.contains_key("R_LOAD"));
        assert!(!st.components.contains_key("R1"));
        assert!(st.components.contains_key("R2"));
        assert!(st.components.contains_key("R3"));
        assert!(!st.components.contains_key("DUP_REF"));

        // 4. Hidden power_in pin with no_connect marker at tip must NOT auto-connect to VDD_AUX
        assert!(
            !st.nets.contains_key("VDD_AUX"),
            "hidden power_in pin with no_connect must not auto-connect: {:?}",
            st.nets.keys().collect::<Vec<_>>()
        );
        assert!(st.components["U1"].nc_pads.contains("2"));
    }

    #[test]
    fn r6_utf8_bom_kicad_sch_parses_cleanly() {
        let sch = "\u{FEFF}(kicad_sch (version 20231120) (generator \"eeschema\")
          (lib_symbols
            (symbol \"Device:R\"
              (symbol \"Device:R_1_1\"
                (pin passive line (at 0 2.54 270) (length 1.27) (name \"~\" (effects (font (size 1.27 1.27)))) (number \"1\" (effects (font (size 1.27 1.27)))))
                (pin passive line (at 0 -2.54 90) (length 1.27) (name \"~\" (effects (font (size 1.27 1.27)))) (number \"2\" (effects (font (size 1.27 1.27))))))))
          (symbol (lib_id \"Device:R\") (at 50 50 0) (unit 1)
            (property \"Reference\" \"R1\" (at 0 0 0))
            (property \"Value\" \"10k\" (at 0 0 0))))";
        let rules = DesignRules::jlcpcb_2l();
        let (st, _sum) = parse_kicad_sch(sch, &rules).expect("BOM-prefixed .kicad_sch must parse");
        assert!(st.components.contains_key("R1"));
    }
}
