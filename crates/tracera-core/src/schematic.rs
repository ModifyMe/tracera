//! Deterministic auto-schematic IR and layout engine (`v1.4`).
//!
//! Shared zero-cycle single source of truth consumed in lock-step by:
//! - `tracera-render/src/schematic_svg.rs` (vector SVG)
//! - `tracera-render/src/schematic_png.rs` (zero-GPU 8.0 px/mm raster PNG)
//! - `tracera-export/src/kicad_sch.rs` (KiCad 8.0.9 `.kicad_sch`)
//!
//! All coordinates use exact integer `50 mil` (`1.27 mm`) Y-down grid steps
//! (`step * 127` hundredths of mm) with zero IEEE-754 coordinate drift.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use crate::board::{det_uuid, BoardState, Component, MountType, Pad, PinType};
use crate::verify::{Severity, VerifyReport, ViolationKind};

/// Tiny stable insertion sort for small slices (`<= 64` items) to avoid instantiating
/// multiple `2.3 KB` `core::slice::sort::stable::drift::sort` monomorphizations.
#[inline(never)]
fn insertion_sort_by<T>(slice: &mut [T], cmp: fn(&T, &T) -> Ordering) {
    let mut i = 1;
    while i < slice.len() {
        let mut j = i;
        while j > 0 && cmp(&slice[j], &slice[j - 1]) == Ordering::Less {
            slice.swap(j, j - 1);
            j -= 1;
        }
        i += 1;
    }
}

/// Compact O(N log N) in-place heapsort for arbitrary-size point/segment arrays
/// with zero `core::slice::sort::unstable::ipnsort` / `smallsort` bloat.
#[inline(never)]
fn heapsort_by<T>(a: &mut [T], cmp: fn(&T, &T) -> Ordering) {
    let n = a.len();
    if n < 2 {
        return;
    }
    let sift_down = |a: &mut [T], mut root: usize, end: usize| {
        loop {
            let left = root * 2 + 1;
            if left >= end {
                break;
            }
            let right = left + 1;
            let mut swap_idx = root;
            if cmp(&a[swap_idx], &a[left]) == Ordering::Less {
                swap_idx = left;
            }
            if right < end && cmp(&a[swap_idx], &a[right]) == Ordering::Less {
                swap_idx = right;
            }
            if swap_idx == root {
                break;
            }
            a.swap(root, swap_idx);
            root = swap_idx;
        }
    };
    let mut start = n / 2;
    while start > 0 {
        start -= 1;
        sift_down(a, start, n);
    }
    let mut end = n;
    while end > 1 {
        end -= 1;
        a.swap(0, end);
        sift_down(a, 0, end);
    }
}

/// 1 grid step = 1.27 mm = 50 mil = 127 hundredths of a millimeter.
pub const STEP_HUNDREDTHS_MM: i32 = 127;

/// Sheet outer frame margin in 50-mil steps (8 steps = 10.16 mm).
pub const SHEET_FRAME_MARGIN_STEPS: i32 = 8;

/// Inner drawing border inset in 50-mil steps (12 steps = 15.24 mm; 4-step band holds A..H / 1..6).
pub const SHEET_BORDER_INSET_STEPS: i32 = 12;

/// Number of horizontal zone columns (`A..=H`) and vertical zone rows (`1..=6`).
pub const ZONE_COLS: i32 = 8;
pub const ZONE_ROWS: i32 = 6;

/// Snap a 50-mil step count up to an even multiple (100-mil = 2.54 mm grid).
#[inline]
pub const fn ceil_100mil(steps: i32) -> i32 {
    if steps >= 0 {
        ((steps + 1) / 2) * 2
    } else {
        (steps / 2) * 2
    }
}

/// Convert exact 50-mil grid steps to millimeters (`f64`, for pixel projection only).
#[inline]
pub fn step_to_mm(steps: i32) -> f64 {
    (steps as f64) * 1.27
}

/// Append exact millimeter decimal string for `steps * 1.27 mm` using integer arithmetic only.
/// Marked `#[inline(never)]` to avoid monomorphization bloat across export backends.
#[inline(never)]
pub fn push_step_mm(out: &mut String, steps: i32) {
    let h: i64 = (steps as i64) * (STEP_HUNDREDTHS_MM as i64);
    if h == 0 {
        out.push('0');
        return;
    }
    if h < 0 {
        out.push('-');
    }
    let a = h.unsigned_abs();
    let whole = a / 100;
    let frac = (a % 100) as u32;
    push_u64(out, whole);
    if frac != 0 {
        out.push('.');
        out.push((b'0' + (frac / 10) as u8) as char);
        let ones = frac % 10;
        if ones != 0 {
            out.push((b'0' + ones as u8) as char);
        }
    }
}

fn push_u64(out: &mut String, mut v: u64) {
    if v == 0 {
        out.push('0');
        return;
    }
    let mut buf = [0u8; 20];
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

/// Format exact `steps * 1.27 mm` string with zero float drift (`0`, `1.27`, `2.54`, `12.7`, `127`).
pub fn fmt_step_mm(steps: i32) -> String {
    let mut s = String::with_capacity(10);
    push_step_mm(&mut s, steps);
    s
}

/// Exact integer text width metric: `ceil(1.05 * chars * h_mm)` snapped up to `2.54 mm` (2-step) multiples.
/// `h_hundredths_mm` is text height in 0.01 mm (e.g. `127` for `1.27 mm`).
pub fn text_width_steps(chars: usize, h_hundredths_mm: i32) -> i32 {
    if chars == 0 || h_hundredths_mm <= 0 {
        return 0;
    }
    let w_hundredths = ((chars as i64) * 105 * (h_hundredths_mm as i64) + 99) / 100;
    let steps_50 = ((w_hundredths + 126) / 127) as i32;
    ceil_100mil(steps_50)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SchRect {
    pub min_x: i32,
    pub min_y: i32,
    pub max_x: i32,
    pub max_y: i32,
}

impl SchRect {
    pub const fn new(min_x: i32, min_y: i32, max_x: i32, max_y: i32) -> Self {
        Self {
            min_x,
            min_y,
            max_x,
            max_y,
        }
    }

    pub const fn width(&self) -> i32 {
        self.max_x - self.min_x
    }

    pub const fn height(&self) -> i32 {
        self.max_y - self.min_y
    }

    pub const fn center(&self) -> (i32, i32) {
        ((self.min_x + self.max_x) / 2, (self.min_y + self.max_y) / 2)
    }

    pub const fn translated(&self, dx: i32, dy: i32) -> Self {
        Self {
            min_x: self.min_x + dx,
            min_y: self.min_y + dy,
            max_x: self.max_x + dx,
            max_y: self.max_y + dy,
        }
    }

    pub const fn intersects(&self, other: &Self) -> bool {
        self.min_x < other.max_x
            && self.max_x > other.min_x
            && self.min_y < other.max_y
            && self.max_y > other.min_y
    }

    pub const fn contains_pt(&self, x: i32, y: i32) -> bool {
        x >= self.min_x && x <= self.max_x && y >= self.min_y && y <= self.max_y
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SheetPaper {
    A4,
    A3,
    A2,
}

impl SheetPaper {
    /// Exact sheet dimensions in 50-mil steps (`1.27 mm` per step).
    pub const fn dims_steps(self) -> (i32, i32) {
        match self {
            Self::A4 => (234, 165), // 297.18 x 209.55 mm
            Self::A3 => (330, 234), // 419.10 x 297.18 mm
            Self::A2 => (468, 330), // 594.36 x 419.10 mm
        }
    }

    /// Standard ISO paper dimensions in mm.
    pub const fn dims_mm(self) -> (u32, u32) {
        match self {
            Self::A4 => (297, 210),
            Self::A3 => (420, 297),
            Self::A2 => (594, 420),
        }
    }

    pub const fn kicad_paper_str(self) -> &'static str {
        match self {
            Self::A4 => "A4",
            Self::A3 => "A3",
            Self::A2 => "A2",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SymbolStyle {
    Resistor,
    Capacitor,
    Inductor,
    Diode,
    Led,
    Mosfet,
    Crystal,
    Switch,
    IcBox,
    ConnectorBox,
    TestPoint,
    PowerPort,
    GndPort,
    PwrFlag,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PinSide {
    Left,
    Right,
    Top,
    Bottom,
}

impl PinSide {
    /// KiCad 8 lib-symbol pin orientation angle in degrees (points INTO body in Y-up lib space).
    pub const fn kicad_angle_deg(self) -> i32 {
        match self {
            Self::Left => 0,
            Self::Right => 180,
            Self::Top => 270,
            Self::Bottom => 90,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchPin {
    pub pad_id: String,
    pub display_name: String,
    pub pin_type: PinType,
    pub side: PinSide,
    pub tip_pos: (i32, i32),
    pub body_pos: (i32, i32),
    pub net: Option<String>,
    pub is_nc: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchSymbol {
    pub refdes: String,
    pub kicad_ref: String,
    pub value: String,
    pub rating_text: Option<String>,
    pub pkg_lcsc_text: String,
    pub footprint_name: String,
    pub sym_uuid: String,
    pub style: SymbolStyle,
    pub vertical: bool,
    pub dnp: bool,
    pub pos: (i32, i32),
    pub body_rect: SchRect,
    pub pins: Vec<SchPin>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchWire {
    pub a: (i32, i32),
    pub b: (i32, i32),
    pub net: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchJunction {
    pub pos: (i32, i32),
    pub net: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LabelDir {
    Left,
    Right,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchLabel {
    pub pos: (i32, i32),
    pub text: String,
    pub dir: LabelDir,
    pub cross_ref: Option<String>,
    pub badge: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchNoConnect {
    pub pos: (i32, i32),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchPowerPort {
    pub refdes: String,
    pub net: String,
    pub pos: (i32, i32),
    pub is_gnd: bool,
    pub up: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchPwrFlag {
    pub refdes: String,
    pub net: String,
    pub pos: (i32, i32),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchZoneFrame {
    pub title: String,
    pub rect: SchRect,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchErcMarker {
    pub pos: (i32, i32),
    pub severity: Severity,
    pub kind: ViolationKind,
    pub code: String,
    pub message: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchTitleBlock {
    pub title: String,
    pub phase_badge: String,
    pub part_count: usize,
    pub net_count: usize,
    pub erc_errors: usize,
    pub lint_warnings: usize,
    pub power_summary: String,
    pub top_diagnostics: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchematicSheet {
    pub paper: SheetPaper,
    pub width_steps: i32,
    pub height_steps: i32,
    pub border_rect: SchRect,
    pub title_block_rect: SchRect,
    pub root_uuid: String,
    pub title_block: SchTitleBlock,
    pub zones: Vec<SchZoneFrame>,
    pub symbols: Vec<SchSymbol>,
    pub wires: Vec<SchWire>,
    pub junctions: Vec<SchJunction>,
    pub labels: Vec<SchLabel>,
    pub no_connects: Vec<SchNoConnect>,
    pub power_ports: Vec<SchPowerPort>,
    pub pwr_flags: Vec<SchPwrFlag>,
    pub erc_markers: Vec<SchErcMarker>,
    /// 1-based sheet index (`1` for single-sheet schematics).
    pub sheet_index: u16,
    /// Total sheet count (`1` for single-sheet schematics).
    pub sheet_count: u16,
    /// Optional paginated per-zone sub-sheets for large boards (`> 48` non-mechanical parts
    /// across `>= 2` distinct functional zones); empty when unpaginated.
    pub sub_sheets: Vec<SchematicSheet>,
}

impl SchematicSheet {
    /// Map a sheet coordinate in 50-mil steps to its ISO border zone string (e.g. `"C2"`).
    /// Columns `A..=H` (8 cols) left-to-right; rows `1..=6` (6 rows) top-to-bottom.
    pub fn zone_of(&self, x_steps: i32, y_steps: i32) -> String {
        let bw = self.border_rect.width().max(1);
        let bh = self.border_rect.height().max(1);
        let cx = (x_steps - self.border_rect.min_x).clamp(0, bw - 1);
        let cy = (y_steps - self.border_rect.min_y).clamp(0, bh - 1);
        let col = ((cx * ZONE_COLS) / bw).clamp(0, ZONE_COLS - 1) as u8;
        let row = ((cy * ZONE_ROWS) / bh).clamp(0, ZONE_ROWS - 1) as u8;
        let mut s = String::with_capacity(2);
        s.push((b'A' + col) as char);
        s.push((b'1' + row) as char);
        s
    }
}

/// Deterministic KiCad 8 annotated reference designator map (`refdes -> kicad_ref`).
///
/// KiCad 8 requires every symbol/footprint reference to end with an ASCII digit (`U1`, `J_USB1`,
/// etc.). Reused by `build_schematic`, `.kicad_sch`, and `.kicad_pcb` exporters so
/// `kicad-cli pcb drc --schematic-parity` sees 100% identical references across both files.
#[inline(never)]
pub fn kicad_ref_map(state: &BoardState) -> BTreeMap<String, String> {
    let mut used_krefs: Vec<String> = Vec::with_capacity(state.components.len());
    for refdes in state.components.keys() {
        if refdes.as_bytes().last().is_some_and(|b| b.is_ascii_digit()) {
            used_krefs.push(refdes.clone());
        }
    }
    let mut map = BTreeMap::new();
    for refdes in state.components.keys() {
        if refdes.as_bytes().last().is_some_and(|b| b.is_ascii_digit()) {
            map.insert(refdes.clone(), refdes.clone());
        } else {
            let mut n = 1usize;
            let cand = loop {
                let s = format!("{}{}", refdes, n);
                if !used_krefs.iter().any(|u| u == &s) {
                    used_krefs.push(s.clone());
                    break s;
                }
                n += 1;
            };
            map.insert(refdes.clone(), cand);
        }
    }
    map
}

/// True if `comp` is a board-only mechanical/NPTH footprint excluded from the schematic
/// (and therefore marked `(attr board_only)` in `.kicad_pcb` for KiCad 8 `--schematic-parity`).
///
/// Exact single-source-of-truth rule shared by `SchCtx::new` and `.kicad_pcb` export:
/// - Pure-NPTH / zero-copper components (no pad with `pad.has_copper()`), OR
/// - `MountType::Mech` components with zero wired copper pads in `state.nets`.
#[inline(never)]
pub fn is_board_only_for_kicad(state: &BoardState, comp: &Component) -> bool {
    if !comp.pads.iter().any(|p| p.has_copper()) {
        return true;
    }
    if comp.mount_type == MountType::Mech {
        let has_any_wired_copper_pad = state.nets.values().any(|net| {
            net.pads.iter().any(|pr| {
                pr.refdes == comp.refdes
                    && comp
                        .pads
                        .iter()
                        .find(|p| p.id == pr.pad_id)
                        .is_some_and(|p| p.has_copper())
            })
        });
        if !has_any_wired_copper_pad {
            return true;
        }
    }
    false
}

// ---------------------------------------------------------------------------
// Internal Layout Builder
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum ZoneKind {
    PowerSupply,
    UsbEsd,
    McuCore,
    AnalogSensors,
    InterfacesDebug,
}

impl ZoneKind {
    const fn title(self) -> &'static str {
        match self {
            Self::PowerSupply => "POWER SUPPLY",
            Self::UsbEsd => "USB-C & ESD",
            Self::McuCore => "MCU CORE",
            Self::AnalogSensors => "ANALOG / SENSORS",
            Self::InterfacesDebug => "INTERFACES / DEBUG",
        }
    }

    #[inline(never)]
    fn from_group_hint(s: &str) -> Option<Self> {
        let low = s.to_ascii_lowercase();
        if low.contains("pow") || low.contains("psu") || low.contains("reg") || low.contains("ldo")
        {
            Some(Self::PowerSupply)
        } else if low.contains("usb") || low.contains("esd") {
            Some(Self::UsbEsd)
        } else if low.contains("mcu") || low.contains("core") || low.contains("cpu") {
            Some(Self::McuCore)
        } else if low.contains("ana") || low.contains("sens") || low.contains("adc")
            || low.contains("imu")
        {
            Some(Self::AnalogSensors)
        } else if low.contains("int") || low.contains("dbg") || low.contains("debug")
            || low.contains("conn")
            || low.contains("io")
        {
            Some(Self::InterfacesDebug)
        } else {
            None
        }
    }
}

struct SchCtx<'a> {
    state: &'a BoardState,
    /// Sorted list of included component refdes (parallel to `styles`, `kicad_refs`, `comp_pad_nets`).
    included: Vec<String>,
    styles: Vec<SymbolStyle>,
    kicad_refs: Vec<String>,
    /// Per-component `(pad_id, net_name)` pairs for non-NC copper pads.
    comp_pad_nets: Vec<Vec<(String, String)>>,
    /// Sorted `(net_name, copper_pad_count)` table.
    net_counts: Vec<(String, usize)>,
    /// Compact list of `(net_name, badge_text)` pairs.
    net_badges: Vec<(String, String)>,
    pwr_out_claimed: Vec<String>,
    pwr_port_seq: usize,
}

impl<'a> SchCtx<'a> {
    #[inline(never)]
    fn new(state: &'a BoardState) -> Self {
        // 1. Index all components in deterministic BTreeMap order and collect raw copper pad-to-net.
        let all_comp_refs: Vec<&str> = state.components.keys().map(String::as_str).collect();
        let mut raw_comp_pads: Vec<Vec<(String, String)>> = vec![Vec::new(); all_comp_refs.len()];
        for net in state.nets.values() {
            for pr in &net.pads {
                if let Some((comp, pad, _)) = state.resolve_pad(pr) {
                    if pad.has_copper() {
                        if let Ok(ci) = all_comp_refs.binary_search(&comp.refdes.as_str()) {
                            let list = &mut raw_comp_pads[ci];
                            if !list.iter().any(|(pid, _)| pid == &pad.id) {
                                list.push((pad.id.clone(), net.name.clone()));
                            }
                        }
                    }
                }
            }
        }

        // 2. Filter included components:
        //    - Skip pure-NPTH / zero-copper components (e.g. NPTH pegs/mounting holes).
        //    - Skip MountType::Mech ONLY if none of its copper pads appear in state.nets.
        let mut included = Vec::new();
        let mut styles = Vec::new();
        let mut comp_pad_nets = Vec::new();
        let mut net_names: Vec<&str> = state.nets.keys().map(String::as_str).collect();
        net_names.dedup();
        let mut net_counts: Vec<(String, usize)> =
            net_names.iter().map(|&n| (n.to_string(), 0usize)).collect();

        for (ci, (refdes, comp)) in state.components.iter().enumerate() {
            if is_board_only_for_kicad(state, comp) {
                continue;
            }
            let mut filtered_pads = Vec::new();
            for (pid, net_name) in std::mem::take(&mut raw_comp_pads[ci]) {
                let is_nc = comp.nc_pads.contains(&pid)
                    || comp
                        .pads
                        .iter()
                        .find(|pd| pd.id == pid)
                        .is_some_and(|pd| pd.pin_type == PinType::Nc);
                if !is_nc {
                    if let Ok(ni) = net_counts.binary_search_by(|(k, _)| k.as_str().cmp(net_name.as_str())) {
                        net_counts[ni].1 += 1;
                    }
                    filtered_pads.push((pid, net_name));
                }
            }
            included.push(refdes.clone());
            styles.push(classify_style(comp));
            comp_pad_nets.push(filtered_pads);
        }

        // 3. Sanitize KiCad 8 digit-ending refdes using the shared single-source-of-truth map.
        let kmap = kicad_ref_map(state);
        let kicad_refs: Vec<String> = included
            .iter()
            .map(|r| kmap.get(r).cloned().unwrap_or_else(|| r.clone()))
            .collect();

        // 4. Compute optional net badges (diff pairs, HV/high-current, 50-ohm).
        let mut net_badges: Vec<(String, String)> = Vec::new();
        for dp in state.diff_pairs.iter() {
            let z_badge = format!("{}Ω DIFF", dp.impedance_ohm.unwrap_or(90));
            for nm in [&dp.net_p, &dp.net_n] {
                if !net_badges.iter().any(|(k, _)| k == nm) {
                    net_badges.push((nm.clone(), z_badge.clone()));
                }
            }
        }
        for (name, net) in state.nets.iter() {
            if net_badges.iter().any(|(k, _)| k == name) {
                continue;
            }
            let v_mv = net.class.voltage_mv;
            let i_ma = net.class.current_ma;
            if v_mv.is_some_and(|v| v >= 12_000) || i_ma.is_some_and(|i| i >= 1_000) {
                let mut parts = Vec::new();
                if let Some(v) = v_mv {
                    if v >= 1_000 {
                        parts.push(format_mv_short(v));
                    }
                }
                if let Some(i) = i_ma {
                    if i >= 500 {
                        parts.push(format_ma_short(i));
                    }
                }
                if !parts.is_empty() {
                    net_badges.push((name.clone(), parts.join(" ")));
                }
            } else if name.to_ascii_uppercase().ends_with("_50R") {
                net_badges.push((name.clone(), "50Ω".into()));
            }
        }

        Self {
            state,
            included,
            styles,
            kicad_refs,
            comp_pad_nets,
            net_counts,
            net_badges,
            pwr_out_claimed: Vec::new(),
            pwr_port_seq: 0,
        }
    }

    #[inline]
    fn comp(&self, refdes: &str) -> &'a Component {
        &self.state.components[refdes]
    }

    #[inline]
    fn comp_idx(&self, refdes: &str) -> Option<usize> {
        self.included
            .binary_search_by(|s| s.as_str().cmp(refdes))
            .ok()
    }

    fn style(&self, refdes: &str) -> SymbolStyle {
        self.comp_idx(refdes)
            .map(|i| self.styles[i])
            .unwrap_or(SymbolStyle::IcBox)
    }

    fn net_badge(&self, net: &str) -> Option<String> {
        self.net_badges
            .iter()
            .find(|(k, _)| k == net)
            .map(|(_, v)| v.clone())
    }

    fn next_pwr_ref(&mut self) -> String {
        self.pwr_port_seq += 1;
        format!("#PWR{:02}", self.pwr_port_seq)
    }

    /// Resolve effective net for a copper pad: returns `None` if NC, unconnected, or 1-pin net.
    fn pad_net(&self, refdes: &str, pad_id: &str) -> Option<&str> {
        let ci = self.comp_idx(refdes)?;
        let net = self.comp_pad_nets[ci]
            .iter()
            .find(|(p, _)| p == pad_id)
            .map(|(_, n)| n.as_str())?;
        if self.net_degree(net) < 2 {
            return None;
        }
        Some(net)
    }

    /// Resolve KiCad-ERC-safe PinType for a pad (downgrades NC -> Passive, GND PwrOut -> Passive,
    /// and duplicate PwrOut on the same net -> Passive).
    fn effective_pin_type(&mut self, comp: &Component, pad: &Pad, net: Option<&str>) -> (PinType, bool) {
        let explicit_nc = comp.nc_pads.contains(&pad.id) || pad.pin_type == PinType::Nc;
        let is_nc = explicit_nc || net.is_none();
        if is_nc {
            return (PinType::Passive, true);
        }
        let n = net.unwrap();
        if pad.pin_type == PinType::PwrOut {
            if BoardState::is_ground_net_name(n) {
                return (PinType::Passive, false);
            }
            if !self.pwr_out_claimed.iter().any(|s| s == n) {
                self.pwr_out_claimed.push(n.to_string());
                return (PinType::PwrOut, false);
            }
            return (PinType::Passive, false);
        }
        (pad.pin_type, false)
    }

    /// True ONLY for genuine power supply rails (explicit `power_source` or recognized rail name),
    /// NOT high-voltage/high-current motor or signal outputs such as `OUTA`/`OUTB`!
    fn is_power_rail(&self, net: &str) -> bool {
        if BoardState::is_ground_net_name(net) {
            return false;
        }
        if self.state.nets.get(net).is_some_and(|n| n.power_source) {
            return true;
        }
        infer_rail_mv_from_name(net).is_some()
    }

    fn rail_mv(&self, net: &str) -> i64 {
        if BoardState::is_ground_net_name(net) {
            return 0;
        }
        if let Some(mv) = self.state.nets.get(net).and_then(|n| n.class.voltage_mv) {
            return mv;
        }
        infer_rail_mv_from_name(net).unwrap_or(0)
    }

    fn net_degree(&self, net: &str) -> usize {
        self.net_counts
            .binary_search_by(|(k, _)| k.as_str().cmp(net))
            .map(|i| self.net_counts[i].1)
            .unwrap_or(0)
    }

    /// Build a `SchSymbol` shell with common metadata populated.
    #[inline(never)]
    fn make_symbol(
        &self,
        comp: &Component,
        style: SymbolStyle,
        vertical: bool,
        pos: (i32, i32),
        body_rect: SchRect,
        pins: Vec<SchPin>,
    ) -> SchSymbol {
        let rating_text = format_rating_text(comp);
        let pkg = compact_pkg_name(&comp.footprint_name);
        let pkg_lcsc_text = match &comp.lcsc {
            Some(l) if !l.is_empty() => format!("{} · {}", pkg, l),
            _ => pkg,
        };
        let kicad_ref = self
            .comp_idx(&comp.refdes)
            .map(|i| self.kicad_refs[i].clone())
            .unwrap_or_else(|| comp.refdes.clone());
        SchSymbol {
            refdes: comp.refdes.clone(),
            kicad_ref,
            value: if comp.value.is_empty() {
                comp.footprint_name.clone()
            } else {
                comp.value.clone()
            },
            rating_text,
            pkg_lcsc_text,
            footprint_name: comp.footprint_name.clone(),
            sym_uuid: det_uuid(&format!("fp:{}", comp.refdes)),
            style,
            vertical,
            dnp: comp.dnp,
            pos,
            body_rect,
            pins,
        }
    }
}

// ---------------------------------------------------------------------------
// Classification & Naming Helpers
// ---------------------------------------------------------------------------

fn strip_kicad_lib_prefix(fp: &str) -> &str {
    fp.rsplit_once(':').map_or(fp, |(_, name)| name)
}

#[inline(never)]
fn classify_style(comp: &Component) -> SymbolStyle {
    let fp = strip_kicad_lib_prefix(&comp.footprint_name).to_ascii_uppercase();
    let rf = comp.refdes.to_ascii_uppercase();
    let cu_count = comp.pads.iter().filter(|p| p.has_copper()).count();

    if fp.starts_with("RES_") || fp.starts_with("R_") {
        return SymbolStyle::Resistor;
    }
    if fp.starts_with("CAP_") || fp.starts_with("C_") {
        return SymbolStyle::Capacitor;
    }
    if fp.starts_with("IND_") || fp.starts_with("L_") {
        return SymbolStyle::Inductor;
    }
    if fp.starts_with("LED_") || (cu_count == 2 && rf.starts_with("LED")) {
        return SymbolStyle::Led;
    }
    if fp.starts_with("DIODE_") || fp.starts_with("D_") {
        return SymbolStyle::Diode;
    }
    if cu_count == 3
        && (rf.starts_with('Q')
            || fp.starts_with("Q_")
            || (fp.contains("SOT-23")
                && !fp.contains("SOT-23-5")
                && !fp.contains("SOT-23-6")
                && !rf.starts_with('U')
                && !rf.starts_with('D')
                && !rf.starts_with('J')))
    {
        return SymbolStyle::Mosfet;
    }
    if fp.contains("XTAL") || fp.contains("CRYSTAL") {
        return SymbolStyle::Crystal;
    }
    if fp.contains("SWITCH") || fp.contains("TACT") || fp.starts_with("SW_") {
        return SymbolStyle::Switch;
    }
    if fp.contains("TESTPOINT")
        || fp.starts_with("TP_")
        || (cu_count == 1 && (rf.starts_with("TP") || comp.mount_type == MountType::Mech))
    {
        return SymbolStyle::TestPoint;
    }
    if (fp.contains("USB") && !fp.contains("USBLC"))
        || fp.contains("JST")
        || fp.contains("HEADER")
        || fp.contains("PINHEADER")
        || fp.contains("SCREW")
        || fp.contains("TERMINAL")
        || fp.contains("CONN")
        || fp.contains("BARREL")
    {
        return SymbolStyle::ConnectorBox;
    }
    if cu_count >= 3
        || fp.contains("QFN")
        || fp.contains("DFN")
        || fp.contains("LQFP")
        || fp.contains("SOIC")
        || fp.contains("SSOP")
        || fp.contains("TSSOP")
        || fp.contains("SOT")
        || fp.contains("DPAK")
        || fp.contains("USBLC")
        || fp.contains("AMS1117")
        || fp.contains("CH340")
    {
        return SymbolStyle::IcBox;
    }
    if rf.starts_with('R') && cu_count == 2 {
        SymbolStyle::Resistor
    } else if rf.starts_with('C') && cu_count == 2 {
        SymbolStyle::Capacitor
    } else if rf.starts_with('L') && cu_count == 2 {
        SymbolStyle::Inductor
    } else if rf.starts_with('D') && cu_count == 2 {
        SymbolStyle::Diode
    } else if rf.starts_with("SW") {
        SymbolStyle::Switch
    } else if rf.starts_with('Y') {
        SymbolStyle::Crystal
    } else if cu_count == 1 {
        SymbolStyle::TestPoint
    } else {
        SymbolStyle::ConnectorBox
    }
}

/// Recognize genuine power supply rail names and estimate nominal voltage in mV.
/// Explicitly rejects signal/phase outputs (`OUTA`, `OUTB`, `LED_*`, `*_EN`, `*_FLT`, etc.).
#[inline(never)]
fn infer_rail_mv_from_name(name: &str) -> Option<i64> {
    if BoardState::is_ground_net_name(name) {
        return None;
    }
    let up = name.trim_start_matches('+').to_ascii_uppercase();
    // Reject signal/motor-phase outputs that may carry high voltage/current classes.
    if up.starts_with("LED_")
        || up.starts_with("OUT")
        || up.starts_with("PHASE")
        || up.starts_with("MOT_")
        || up.ends_with("_EN")
        || up.ends_with("_FLT")
        || up.ends_with("_PG")
        || up.ends_with("_GOOD")
        || up.ends_with("_SENSE")
        || up.ends_with("SENSE")
    {
        return None;
    }
    if up.contains("48V") {
        return Some(48_000);
    }
    if up.contains("24V") || up == "VMOT" || up.starts_with("VMOT_") {
        return Some(24_000);
    }
    if up.contains("15V") {
        return Some(15_000);
    }
    if up.contains("12V") {
        return Some(12_000);
    }
    if up.contains("9V") {
        return Some(9_000);
    }
    if up == "VBUS"
        || up.starts_with("VBUS_")
        || up == "5V"
        || up == "5V0"
        || up == "5.0V"
        || up.ends_with("_5V")
        || up.starts_with("5V_")
    {
        return Some(5_000);
    }
    if up == "VBAT" || up.starts_with("VBAT_") {
        return Some(3_700);
    }
    if up == "3V3"
        || up == "3.3V"
        || up.ends_with("_3V3")
        || up.starts_with("3V3_")
        || up == "VDD_3V3"
    {
        return Some(3_300);
    }
    if up == "2V5" || up == "2.5V" || up.ends_with("_2V5") || up.starts_with("2V5_") {
        return Some(2_500);
    }
    if up == "1V8" || up == "1.8V" || up.ends_with("_1V8") || up.starts_with("1V8_") {
        return Some(1_800);
    }
    if up == "1V2" || up.ends_with("_1V2") || up.starts_with("1V2_") {
        return Some(1_200);
    }
    if matches!(
        up.as_str(),
        "VIN"
            | "VOUT"
            | "V_PROT"
            | "VSYS"
            | "VPWR"
            | "VCC"
            | "VDD"
            | "AVCC"
            | "AVDD"
            | "DVDD"
            | "PVDD"
            | "VREG"
    ) || up.starts_with("VIN_")
        || up.starts_with("VOUT_")
        || up.starts_with("VCC_")
        || up.starts_with("VDD_")
        || up.starts_with("VPWR_")
        || up.starts_with("AVDD_")
        || up.starts_with("DVDD_")
    {
        return Some(5_000);
    }
    None
}

fn format_mv_short(mv: i64) -> String {
    if mv % 1000 == 0 {
        format!("{}V", mv / 1000)
    } else if mv % 100 == 0 {
        format!("{}.{}V", mv / 1000, (mv % 1000) / 100)
    } else {
        format!("{}mV", mv)
    }
}

fn format_ma_short(ma: i64) -> String {
    if ma % 1000 == 0 {
        format!("{}A", ma / 1000)
    } else if ma >= 1000 && ma % 100 == 0 {
        format!("{}.{}A", ma / 1000, (ma % 1000) / 100)
    } else {
        format!("{}mA", ma)
    }
}

fn format_rating_text(comp: &Component) -> Option<String> {
    let mut parts = Vec::new();
    if let Some(mv) = comp.voltage_rating_mv {
        if mv > 0 {
            parts.push(format_mv_short(mv));
        }
    }
    if let Some(mw) = comp.power_rating_mw {
        if mw > 0 {
            if mw >= 1000 && mw % 1000 == 0 {
                parts.push(format!("{}W", mw / 1000));
            } else {
                parts.push(format!("{}mW", mw));
            }
        }
    }
    if parts.is_empty() {
        None
    } else {
        Some(parts.join(" "))
    }
}

fn compact_pkg_name(fp: &str) -> String {
    let fp = strip_kicad_lib_prefix(fp);
    for prefix in ["RES_", "CAP_", "IND_", "LED_", "DIODE_"] {
        if let Some(rest) = fp.strip_prefix(prefix) {
            return rest.split('_').next().unwrap_or(rest).to_string();
        }
    }
    for prefix in ["R_", "C_", "L_", "D_"] {
        if let Some(rest) = fp.strip_prefix(prefix) {
            return rest.split('_').next().unwrap_or(rest).to_string();
        }
    }
    if fp.starts_with("USB_C_Receptacle_") {
        return "USB-C 16P".to_string();
    }
    if let Some(rest) = fp.strip_prefix("JST_SH_") {
        return format!("JST-SH {}", rest.split('-').next().unwrap_or(rest));
    }
    if fp.len() > 16 {
        fp.chars().take(16).collect()
    } else {
        fp.to_string()
    }
}

fn pad_display_name(comp: &Component, pad_id: &str) -> String {
    // Prefer semantic alias over raw pad number (deterministic first shortest meaningful alias).
    let mut best: Option<&String> = None;
    for (alias, ids) in &comp.pin_aliases {
        if ids.iter().any(|id| id == pad_id)
            && best.is_none_or(|b| alias.len() < b.len() || (alias.len() == b.len() && alias < b))
        {
            best = Some(alias);
        }
    }
    best.cloned().unwrap_or_else(|| pad_id.to_string())
}

fn comp_alias_pads(comp: &Component, target_upper: &str) -> Vec<String> {
    for (alias, ids) in &comp.pin_aliases {
        if alias.to_ascii_uppercase() == target_upper {
            return ids.clone();
        }
    }
    Vec::new()
}

fn contains_any_kw(s: &str, kws: &[&str]) -> bool {
    kws.iter().any(|k| s.contains(k))
}

const SENSOR_KWS: &[&str] = &[
    "IMU", "ICM", "BMI", "MPU", "SPA06", "BMP", "BME", "IST8310", "QMC", "HMC", "VL53", "TOF",
    "FLOW", "PMW", "MAG", "BARO", "ADC", "AMP", "INA", "ADS", "SENS",
];

const MCU_KWS: &[&str] = &[
    "ESP32", "STM32", "RP2040", "NRF5", "ATMEGA", "ATTINY", "SAMD", "MCU", "WROOM",
];

#[inline(never)]
fn is_sensor_ic(ctx: &SchCtx<'_>, refdes: &str) -> bool {
    let comp = ctx.comp(refdes);
    let rf = refdes.to_ascii_uppercase();
    let val = comp.value.to_ascii_uppercase();
    let fp = comp.footprint_name.to_ascii_uppercase();
    if contains_any_kw(&rf, SENSOR_KWS)
        || contains_any_kw(&val, SENSOR_KWS)
        || contains_any_kw(&fp, SENSOR_KWS)
    {
        return true;
    }
    // For compact non-MCU breakout/sensor ICs (<= 16 copper pads), also check connected nets.
    let cu_count = comp.pads.iter().filter(|p| p.has_copper()).count();
    if cu_count <= 16 && !contains_any_kw(&val, MCU_KWS) && !contains_any_kw(&fp, MCU_KWS) {
        if let Some(ci) = ctx.comp_idx(refdes) {
            for (_, net) in &ctx.comp_pad_nets[ci] {
                let nu = net.to_ascii_uppercase();
                if contains_any_kw(&nu, &["IMU", "MAG", "FLOW", "BARO", "TOF", "SENS", "AIN"]) {
                    return true;
                }
            }
        }
    }
    false
}

/// Detect regulator/power-stage rails `(vin, vout, gnd)` via explicit `VIN`/`VOUT` aliases
/// OR general topology (3..=8 pin non-sensor/non-MCU/non-driver IC with >=2 distinct power rails + GND).
#[inline(never)]
fn regulator_rails(ctx: &SchCtx<'_>, refdes: &str) -> Option<(String, String, Option<String>)> {
    if ctx.style(refdes) != SymbolStyle::IcBox {
        return None;
    }
    let comp = ctx.comp(refdes);
    let gnd = comp
        .pads
        .iter()
        .filter(|p| p.has_copper())
        .find_map(|p| ctx.pad_net(refdes, &p.id).filter(|n| BoardState::is_ground_net_name(n)))
        .map(|s| s.to_string());

    // Path 1: Explicit VIN & VOUT pin aliases (preserves 100% of native Tracera boards).
    let vin_alias = comp_alias_pads(comp, "VIN")
        .iter()
        .find_map(|p| ctx.pad_net(refdes, p))
        .map(|s| s.to_string());
    let vout_alias = comp_alias_pads(comp, "VOUT")
        .iter()
        .find_map(|p| ctx.pad_net(refdes, p))
        .map(|s| s.to_string());
    if let (Some(vi), Some(vo)) = (vin_alias, vout_alias) {
        return Some((vi, vo, gnd));
    }

    // Path 2: Topology-based detection for imported KiCad LDOs / chargers / DC-DC converters.
    let cu_count = comp.pads.iter().filter(|p| p.has_copper()).count();
    if !(3..=8).contains(&cu_count) || gnd.is_none() {
        return None;
    }
    let fp = strip_kicad_lib_prefix(&comp.footprint_name).to_ascii_uppercase();
    let val = comp.value.to_ascii_uppercase();
    let rf = refdes.to_ascii_uppercase();
    if fp.contains("USBLC")
        || rf.contains("ESD")
        || val.contains("ESD")
        || rf.contains("DRV")
        || val.contains("DRV")
        || contains_any_kw(&val, MCU_KWS)
        || contains_any_kw(&fp, MCU_KWS)
        || is_sensor_ic(ctx, refdes)
    {
        return None;
    }
    let reg_pkg = rf.starts_with('U')
        || fp.contains("SOT-23")
        || fp.contains("SOT23")
        || fp.contains("SOT-223")
        || fp.contains("SOT223")
        || fp.contains("DPAK")
        || fp.contains("DFN")
        || fp.contains("SOIC")
        || fp.contains("TO-252")
        || fp.contains("TO-263")
        || fp.contains("TSOT");
    if !reg_pkg {
        return None;
    }

    let mut rails: Vec<(i64, String)> = Vec::new();
    for p in comp.pads.iter().filter(|p| p.has_copper()) {
        if let Some(n) = ctx.pad_net(refdes, &p.id) {
            if ctx.is_power_rail(n) && !rails.iter().any(|(_, k)| k == n) {
                rails.push((ctx.rail_mv(n), n.to_string()));
            }
        }
    }
    if rails.len() < 2 {
        return None;
    }
    // Highest rail_mv = input (Left), lowest rail_mv = output (Right).
    insertion_sort_by(&mut rails, cmp_rail_summary);
    let vi = rails.first().unwrap().1.clone();
    let vo = rails.last().unwrap().1.clone();
    if vi == vo {
        return None;
    }
    Some((vi, vo, gnd))
}

fn is_regulator(ctx: &SchCtx<'_>, refdes: &str) -> bool {
    if ctx.style(refdes) != SymbolStyle::IcBox {
        return false;
    }
    let comp = ctx.comp(refdes);
    let fp_low = comp.footprint_name.to_ascii_lowercase();
    if fp_low.contains("ams1117") {
        return true;
    }
    if !comp_alias_pads(comp, "VIN").is_empty() && !comp_alias_pads(comp, "VOUT").is_empty() {
        return true;
    }
    regulator_rails(ctx, refdes).is_some()
}

fn comp_two_pin_nets<'a>(ctx: &'a SchCtx<'a>, refdes: &str) -> Option<(String, Option<&'a str>, String, Option<&'a str>)> {
    let comp = ctx.comp(refdes);
    let cu_pads: Vec<&Pad> = comp.pads.iter().filter(|p| p.has_copper()).collect();
    if cu_pads.len() < 2 {
        return None;
    }
    let p0 = &cu_pads[0].id;
    let p1 = &cu_pads[1].id;
    Some((
        p0.clone(),
        ctx.pad_net(refdes, p0),
        p1.clone(),
        ctx.pad_net(refdes, p1),
    ))
}

fn diode_anode_cathode(comp: &Component) -> (String, String) {
    let a_alias = comp_alias_pads(comp, "A").into_iter().next();
    let k_alias = comp_alias_pads(comp, "K").into_iter().next();
    if a_alias.is_some() || k_alias.is_some() {
        let a = a_alias.unwrap_or_else(|| {
            comp.pads
                .iter()
                .find(|p| p.has_copper() && k_alias.as_deref() != Some(p.id.as_str()))
                .map(|p| p.id.clone())
                .unwrap_or_else(|| "1".into())
        });
        let k = k_alias.unwrap_or_else(|| {
            comp.pads
                .iter()
                .find(|p| p.has_copper() && p.id != a)
                .map(|p| p.id.clone())
                .unwrap_or_else(|| "2".into())
        });
        return (a, k);
    }
    // KiCad standard Diode_SMD/Diode_THT footprints (D_SOD-123, D_SMA, etc.) use pad 1 = K, pad 2 = A!
    let fp = strip_kicad_lib_prefix(&comp.footprint_name).to_ascii_uppercase();
    if fp.starts_with("D_")
        && comp.pads.iter().any(|p| p.has_copper() && p.id == "1")
        && comp.pads.iter().any(|p| p.has_copper() && p.id == "2")
    {
        return ("2".into(), "1".into());
    }
    let a = comp
        .pads
        .iter()
        .find(|p| p.has_copper())
        .map(|p| p.id.clone())
        .unwrap_or_else(|| "1".into());
    let k = comp
        .pads
        .iter()
        .find(|p| p.has_copper() && p.id != a)
        .map(|p| p.id.clone())
        .unwrap_or_else(|| "2".into());
    (a, k)
}

/// Rough bulk capacitance check in picofarads (`>= 1_000_000 pF` = `1 uF`).
fn parse_cap_pf(val: &str) -> Option<u64> {
    let base = val.split(['_', '/', ' ']).next().unwrap_or(val).trim();
    let low = base.to_ascii_lowercase();
    let (num_s, mult): (&str, f64) = if let Some(s) = low.strip_suffix("uf").or_else(|| low.strip_suffix('u')) {
        (s, 1_000_000.0)
    } else if let Some(s) = low.strip_suffix("nf").or_else(|| low.strip_suffix('n')) {
        (s, 1_000.0)
    } else {
        let s = low.strip_suffix("pf").or_else(|| low.strip_suffix('p'))?;
        (s, 1.0)
    };
    let v: f64 = num_s.parse().ok()?;
    if v <= 0.0 || !v.is_finite() {
        return None;
    }
    Some((v * mult).round() as u64)
}

fn refdes_suffix(refdes: &str) -> Option<String> {
    let (_, suf) = refdes.split_once('_')?;
    let up = suf.trim_end_matches(|c: char| c.is_ascii_digit()).to_ascii_uppercase();
    if up.is_empty() {
        None
    } else {
        Some(up)
    }
}

// ---------------------------------------------------------------------------
// Local Cell Representation (built in local 50-mil coordinates, then placed)
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct LocalCell {
    zone: ZoneKind,
    sort_key: String,
    parent_ic: Option<String>,
    bbox: SchRect,
    symbols: Vec<SchSymbol>,
    wires: Vec<SchWire>,
    labels: Vec<SchLabel>,
    no_connects: Vec<SchNoConnect>,
    power_ports: Vec<SchPowerPort>,
}

impl LocalCell {
    fn new(zone: ZoneKind, sort_key: impl Into<String>, parent_ic: Option<String>) -> Self {
        Self {
            zone,
            sort_key: sort_key.into(),
            parent_ic,
            bbox: SchRect::new(0, 0, 0, 0),
            symbols: Vec::new(),
            wires: Vec::new(),
            labels: Vec::new(),
            no_connects: Vec::new(),
            power_ports: Vec::new(),
        }
    }

    /// Recompute exact tight local bounding box (including all symbol text, stubs, labels, badges,
    /// power ports, and NC markers), then normalize so `bbox.min_x == 0, bbox.min_y == 0`
    /// using an even (100-mil) translation shift!
    #[inline(never)]
    fn finalize_and_normalize(&mut self) {
        let mut min_x = i32::MAX;
        let mut min_y = i32::MAX;
        let mut max_x = i32::MIN;
        let mut max_y = i32::MIN;

        let mut include_rect = |r: SchRect| {
            min_x = min_x.min(r.min_x);
            min_y = min_y.min(r.min_y);
            max_x = max_x.max(r.max_x);
            max_y = max_y.max(r.max_y);
        };

        for sym in &self.symbols {
            let mut r = sym.body_rect;
            // Account for RefDes (+ optional [DNP] badge) / Value / Pkg text around symbol body
            let ref_chars = sym.refdes.len() + if sym.dnp { 7 } else { 0 };
            let max_txt = ref_chars
                .max(sym.value.len() + sym.rating_text.as_ref().map_or(0, |s| s.len() + 1))
                .max(sym.pkg_lcsc_text.len());
            let txt_w = text_width_steps(max_txt, 100);
            if matches!(sym.style, SymbolStyle::IcBox | SymbolStyle::ConnectorBox) {
                r.min_y -= 4;
                r.max_y += 4;
                let extra = (txt_w - r.width()).max(0);
                r.max_x += extra;
            } else if sym.vertical {
                // Text placed to the right of vertical 2-pin / MOSFET body
                r.max_x = r.max_x.max(r.max_x.max(sym.pos.0) + 2 + txt_w);
                r.min_x -= 2;
                r.min_y -= 2;
                r.max_y += 2;
            } else {
                // Text placed above/below horizontal 2-pin body
                let half = (txt_w / 2).max(4);
                r.min_x = r.min_x.min(sym.pos.0 - half);
                r.max_x = r.max_x.max(sym.pos.0 + half);
                r.min_y -= 4;
                r.max_y += 4;
            }
            include_rect(r);
            for p in &sym.pins {
                include_rect(SchRect::new(
                    p.tip_pos.0 - 1,
                    p.tip_pos.1 - 1,
                    p.tip_pos.0 + 1,
                    p.tip_pos.1 + 1,
                ));
            }
        }
        for w in &self.wires {
            include_rect(SchRect::new(
                w.a.0.min(w.b.0),
                w.a.1.min(w.b.1),
                w.a.0.max(w.b.0),
                w.a.1.max(w.b.1),
            ));
        }
        for lbl in &self.labels {
            // Reserve room for label + optional [Z#] cross-ref (4 chars) + optional badge
            let badge_chars = lbl.badge.as_ref().map_or(0, |b| b.len() + 3);
            let total_chars = lbl.text.len() + 4 + badge_chars;
            let lw = text_width_steps(total_chars, 105) + 2;
            let r = match lbl.dir {
                LabelDir::Left => SchRect::new(lbl.pos.0 - lw, lbl.pos.1 - 2, lbl.pos.0, lbl.pos.1 + 2),
                LabelDir::Right => SchRect::new(lbl.pos.0, lbl.pos.1 - 2, lbl.pos.0 + lw, lbl.pos.1 + 2),
            };
            include_rect(r);
        }
        for nc in &self.no_connects {
            include_rect(SchRect::new(nc.pos.0 - 1, nc.pos.1 - 1, nc.pos.0 + 1, nc.pos.1 + 1));
        }
        for pp in &self.power_ports {
            let pw = (text_width_steps(pp.net.len().max(3), 115) / 2).max(2);
            let r = if pp.up {
                SchRect::new(pp.pos.0 - pw, pp.pos.1 - 4, pp.pos.0 + pw, pp.pos.1 + 1)
            } else {
                SchRect::new(pp.pos.0 - pw, pp.pos.1 - 1, pp.pos.0 + pw, pp.pos.1 + 4)
            };
            include_rect(r);
        }

        if min_x == i32::MAX {
            self.bbox = SchRect::new(0, 0, 8, 8);
            return;
        }
        // Snap shift to even 100-mil coordinates so every pin stays on the 100-mil grid.
        let shift_x = -floor_100mil(min_x);
        let shift_y = -floor_100mil(min_y);
        self.translate(shift_x, shift_y);
        self.bbox = SchRect::new(
            0,
            0,
            ceil_100mil(max_x + shift_x).max(4),
            ceil_100mil(max_y + shift_y).max(4),
        );
    }

    #[inline(never)]
    fn translate(&mut self, dx: i32, dy: i32) {
        if dx == 0 && dy == 0 {
            return;
        }
        self.bbox = self.bbox.translated(dx, dy);
        for s in &mut self.symbols {
            s.pos.0 += dx;
            s.pos.1 += dy;
            s.body_rect = s.body_rect.translated(dx, dy);
            for p in &mut s.pins {
                p.tip_pos.0 += dx;
                p.tip_pos.1 += dy;
                p.body_pos.0 += dx;
                p.body_pos.1 += dy;
            }
        }
        for w in &mut self.wires {
            w.a.0 += dx;
            w.a.1 += dy;
            w.b.0 += dx;
            w.b.1 += dy;
        }
        for l in &mut self.labels {
            l.pos.0 += dx;
            l.pos.1 += dy;
        }
        for nc in &mut self.no_connects {
            nc.pos.0 += dx;
            nc.pos.1 += dy;
        }
        for pp in &mut self.power_ports {
            pp.pos.0 += dx;
            pp.pos.1 += dy;
        }
    }
}

#[inline]
const fn floor_100mil(steps: i32) -> i32 {
    if steps >= 0 {
        (steps / 2) * 2
    } else {
        ((steps - 1) / 2) * 2
    }
}

// ---------------------------------------------------------------------------
// Symbol Placement Primitives (2-pin, Crystal, Switch, IcBox/ConnectorBox)
// ---------------------------------------------------------------------------

#[inline(never)]
fn place_2pin_vertical(
    ctx: &mut SchCtx<'_>,
    refdes: &str,
    cx: i32,
    cy: i32,
    top_pad_id: &str,
    bot_pad_id: &str,
) -> SchSymbol {
    let comp = ctx.comp(refdes);
    let style = ctx.style(refdes);
    let mut pins = Vec::new();
    for (pad_id, side, tip, body) in [
        (top_pad_id, PinSide::Top, (cx, cy - 4), (cx, cy - 2)),
        (bot_pad_id, PinSide::Bottom, (cx, cy + 4), (cx, cy + 2)),
    ] {
        if let Some(pad) = comp.pads.iter().find(|p| p.id == pad_id) {
            let net = ctx.pad_net(refdes, pad_id).map(|s| s.to_string());
            let (pin_type, is_nc) = ctx.effective_pin_type(comp, pad, net.as_deref());
            pins.push(SchPin {
                pad_id: pad.id.clone(),
                display_name: pad_display_name(comp, &pad.id),
                pin_type,
                side,
                tip_pos: tip,
                body_pos: body,
                net: if is_nc { None } else { net },
                is_nc,
            });
        }
    }
    // Include any extra copper pads (e.g. switch pins 3 & 4) on the right side
    let mut extra_y = cy - 2;
    for pad in comp.pads.iter().filter(|p| p.has_copper() && p.id != top_pad_id && p.id != bot_pad_id) {
        let net = ctx.pad_net(refdes, &pad.id).map(|s| s.to_string());
        let (pin_type, is_nc) = ctx.effective_pin_type(comp, pad, net.as_deref());
        pins.push(SchPin {
            pad_id: pad.id.clone(),
            display_name: pad_display_name(comp, &pad.id),
            pin_type,
            side: PinSide::Right,
            tip_pos: (cx + 4, extra_y),
            body_pos: (cx + 2, extra_y),
            net: if is_nc { None } else { net },
            is_nc,
        });
        extra_y += 4;
    }
    let body_rect = SchRect::new(cx - 1, cy - 2, cx + 1, cy + 2);
    ctx.make_symbol(comp, style, true, (cx, cy), body_rect, pins)
}

#[inline(never)]
fn place_2pin_horizontal(
    ctx: &mut SchCtx<'_>,
    refdes: &str,
    cx: i32,
    cy: i32,
    left_pad_id: &str,
    right_pad_id: &str,
) -> SchSymbol {
    let comp = ctx.comp(refdes);
    let style = ctx.style(refdes);
    let mut pins = Vec::new();
    for (pad_id, side, tip, body) in [
        (left_pad_id, PinSide::Left, (cx - 4, cy), (cx - 2, cy)),
        (right_pad_id, PinSide::Right, (cx + 4, cy), (cx + 2, cy)),
    ] {
        if let Some(pad) = comp.pads.iter().find(|p| p.id == pad_id) {
            let net = ctx.pad_net(refdes, pad_id).map(|s| s.to_string());
            let (pin_type, is_nc) = ctx.effective_pin_type(comp, pad, net.as_deref());
            pins.push(SchPin {
                pad_id: pad.id.clone(),
                display_name: pad_display_name(comp, &pad.id),
                pin_type,
                side,
                tip_pos: tip,
                body_pos: body,
                net: if is_nc { None } else { net },
                is_nc,
            });
        }
    }
    let body_rect = SchRect::new(cx - 2, cy - 1, cx + 2, cy + 1);
    ctx.make_symbol(comp, style, false, (cx, cy), body_rect, pins)
}

#[inline(never)]
fn place_mosfet(
    ctx: &mut SchCtx<'_>,
    refdes: &str,
    cx: i32,
    cy: i32,
    gate_pad_id: &str,
    drain_pad_id: &str,
    source_pad_id: &str,
) -> SchSymbol {
    let comp = ctx.comp(refdes);
    let mut pins = Vec::with_capacity(3);
    for (pad_id, default_disp, side, tip, body) in [
        (gate_pad_id, "G", PinSide::Left, (cx - 4, cy), (cx - 2, cy)),
        (drain_pad_id, "D", PinSide::Top, (cx + 2, cy - 4), (cx + 2, cy - 2)),
        (source_pad_id, "S", PinSide::Bottom, (cx + 2, cy + 4), (cx + 2, cy + 2)),
    ] {
        if let Some(pad) = comp.pads.iter().find(|p| p.id == pad_id) {
            let net = ctx.pad_net(refdes, pad_id).map(|s| s.to_string());
            let (pin_type, is_nc) = ctx.effective_pin_type(comp, pad, net.as_deref());
            let mut disp = pad_display_name(comp, &pad.id);
            if disp == pad.id {
                disp = default_disp.to_string();
            }
            pins.push(SchPin {
                pad_id: pad.id.clone(),
                display_name: disp,
                pin_type,
                side,
                tip_pos: tip,
                body_pos: body,
                net: if is_nc { None } else { net },
                is_nc,
            });
        }
    }
    let body_rect = SchRect::new(cx - 2, cy - 2, cx + 2, cy + 2);
    ctx.make_symbol(comp, SymbolStyle::Mosfet, true, (cx, cy), body_rect, pins)
}

struct RawPin {
    pad_id: String,
    display: String,
    pin_type: PinType,
    net: Option<String>,
    is_nc: bool,
    rail_mv: i64,
}

fn cmp_raw_pwr(a: &RawPin, b: &RawPin) -> Ordering {
    b.rail_mv
        .cmp(&a.rail_mv)
        .then_with(|| a.net.cmp(&b.net))
        .then_with(|| a.pad_id.cmp(&b.pad_id))
}

fn cmp_raw_net_pad(a: &RawPin, b: &RawPin) -> Ordering {
    a.net.cmp(&b.net).then_with(|| a.pad_id.cmp(&b.pad_id))
}

fn cmp_raw_bus(a: &RawPin, b: &RawPin) -> Ordering {
    bus_prefix(&a.display)
        .cmp(&bus_prefix(&b.display))
        .then_with(|| a.display.cmp(&b.display))
        .then_with(|| a.pad_id.cmp(&b.pad_id))
}

fn cmp_raw_disp_pad(a: &RawPin, b: &RawPin) -> Ordering {
    a.display
        .cmp(&b.display)
        .then_with(|| a.pad_id.cmp(&b.pad_id))
}

fn cmp_raw_pad(a: &RawPin, b: &RawPin) -> Ordering {
    a.pad_id.cmp(&b.pad_id)
}

/// Build an `IcBox` or `ConnectorBox` with strictly Left/Right pins ONLY, contiguous collector
/// buses, bottom-left GND drop bus, bottom-right NC markers, and Staggered-Lane Power Invariant.
#[inline(never)]
fn emit_box_symbol(
    ctx: &mut SchCtx<'_>,
    cell: &mut LocalCell,
    refdes: &str,
    origin_x: i32,
    origin_y: i32,
    is_input_conn: bool,
    suppress_power_port_nets: &[&str],
) -> SchSymbol {
    let comp = ctx.comp(refdes);
    let style = ctx.style(refdes);
    let fp_up = comp.footprint_name.to_ascii_uppercase();

    // Gather copper pads with display name, net, nc flag, and effective pin type.
    let mut raw_pins = Vec::new();
    for pad in comp.pads.iter().filter(|p| p.has_copper()) {
        let net = ctx.pad_net(refdes, &pad.id).map(|s| s.to_string());
        let (pin_type, is_nc) = ctx.effective_pin_type(comp, pad, net.as_deref());
        let eff_net = if is_nc { None } else { net };
        let rail_mv = eff_net.as_deref().map_or(0, |n| ctx.rail_mv(n));
        raw_pins.push(RawPin {
            pad_id: pad.id.clone(),
            display: pad_display_name(comp, &pad.id),
            pin_type,
            net: eff_net,
            is_nc,
            rail_mv,
        });
    }

    // Partition into Left groups and Right groups (strictly Left & Right ONLY).
    // Each group is separated by a 1-grid (2-step) blank gap.
    let mut left_groups: Vec<Vec<RawPin>> = Vec::new();
    let mut right_groups: Vec<Vec<RawPin>> = Vec::new();

    if fp_up.contains("USB_C") && raw_pins.len() >= 12 {
        // Balance 16-pin USB-C cleanly 8 Left (VBUS + GND + SH1..4) / 8 Right (DP/DN/CC/SBU)
        let mut l_vbus = Vec::new();
        let mut l_gnd = Vec::new();
        let mut r_dp = Vec::new();
        let mut r_dn = Vec::new();
        let mut r_cc = Vec::new();
        let mut r_sbu = Vec::new();
        for p in raw_pins {
            let d = p.display.to_ascii_uppercase();
            if d == "VBUS" || p.net.as_deref().is_some_and(|n| ctx.is_power_rail(n)) {
                l_vbus.push(p);
            } else if d == "GND"
                || d.starts_with("SH")
                || p.net.as_deref().is_some_and(BoardState::is_ground_net_name)
            {
                l_gnd.push(p);
            } else if d == "DP" || d.contains("D+") || p.net.as_deref().is_some_and(|n| n.ends_with("DP")) {
                r_dp.push(p);
            } else if d == "DN" || d.contains("D-") || p.net.as_deref().is_some_and(|n| n.ends_with("DN")) {
                r_dn.push(p);
            } else if d.starts_with("CC") {
                r_cc.push(p);
            } else {
                r_sbu.push(p);
            }
        }
        let mut left_all = Vec::new();
        left_all.extend(l_vbus);
        left_all.extend(l_gnd);
        let mut right_all = Vec::new();
        right_all.extend(r_dp);
        right_all.extend(r_dn);
        right_all.extend(r_cc);
        right_all.extend(r_sbu);
        if !left_all.is_empty() {
            left_groups.push(left_all);
        }
        if !right_all.is_empty() {
            right_groups.push(right_all);
        }
    } else if style == SymbolStyle::ConnectorBox {
        let mut wired_pwr = Vec::new();
        let mut wired_sig = Vec::new();
        let mut wired_gnd = Vec::new();
        let mut nc_list = Vec::new();
        for p in raw_pins {
            if p.is_nc {
                nc_list.push(p);
            } else if p.net.as_deref().is_some_and(BoardState::is_ground_net_name) {
                wired_gnd.push(p);
            } else if p.net.as_deref().is_some_and(|n| ctx.is_power_rail(n)) {
                wired_pwr.push(p);
            } else {
                wired_sig.push(p);
            }
        }
        let mut wired = Vec::new();
        wired.extend(wired_pwr);
        wired.extend(wired_sig);
        wired.extend(wired_gnd);
        if is_input_conn {
            if !wired.is_empty() {
                right_groups.push(wired);
            }
            if !nc_list.is_empty() {
                left_groups.push(nc_list);
            }
        } else {
            if !wired.is_empty() {
                left_groups.push(wired);
            }
            if !nc_list.is_empty() {
                right_groups.push(nc_list);
            }
        }
    } else {
        // IcBox:
        // Left: Power-In (sorted voltage desc, grouped by net) -> Ctrl/Clk -> Input bus -> GND
        // Right: Power-Out (including DPAK/regulator TAB & VOUT!) -> Output/Comms bus -> Misc -> NC
        let is_reg = is_regulator(ctx, refdes);
        let reg_rails = regulator_rails(ctx, refdes);
        let vout_pads = comp_alias_pads(comp, "VOUT");
        let mut l_pwr = Vec::new();
        let mut l_ctrl = Vec::new();
        let mut l_in = Vec::new();
        let mut l_gnd = Vec::new();
        let mut r_pout = Vec::new();
        let mut r_bus = Vec::new();
        let mut r_misc = Vec::new();
        let mut r_nc = Vec::new();

        for p in raw_pins {
            if p.is_nc {
                r_nc.push(p);
                continue;
            }
            let d = p.display.to_ascii_uppercase();
            let net_s = p.net.as_deref().unwrap_or("");
            let is_topo_vout = reg_rails
                .as_ref()
                .is_some_and(|(vi, vo, _)| vi != vo && vo == net_s);
            if BoardState::is_ground_net_name(net_s)
                || d.starts_with("GND")
                || d.starts_with("VSS")
                || (d == "EPAD" && p.net.is_none())
                || d.starts_with("SH")
            {
                l_gnd.push(p);
            } else if d == "VOUT"
                || d.starts_with("VOUT")
                || d == "VREG"
                || vout_pads.iter().any(|id| id == &p.pad_id)
                || (is_reg && (d == "TAB" || p.pin_type == PinType::PwrOut))
                || is_topo_vout
            {
                r_pout.push(p);
            } else if ctx.is_power_rail(net_s)
                || d == "VIN"
                || d.starts_with("VDD")
                || d.starts_with("VCC")
                || d == "VBUS"
                || d == "VMOT"
                || d == "V3"
            {
                l_pwr.push(p);
            } else if d.contains("RST")
                || d.starts_with("BOOT")
                || d.starts_with("OSC")
                || d.starts_with("XTAL")
                || d.ends_with("_IN")
                || d == "INP"
                || d == "INN"
                || d == "EN"
            {
                l_ctrl.push(p);
            } else if d.starts_with("USB")
                || d.starts_with("UD")
                || d.starts_with("SWD")
                || d == "RXD"
                || d == "IO1"
                || d == "IO2"
            {
                l_in.push(p);
            } else if d.starts_with("SPI")
                || d == "SDA"
                || d == "SCL"
                || d.starts_with("I2C")
                || d.starts_with("AIN")
                || d.starts_with("OUT")
                || d.starts_with("ISENSE")
                || d == "TXD"
                || d.contains("CS")
                || d.contains("INT")
                || d.starts_with("LED")
                || d == "NFAULT"
                || d == "IO3"
                || d == "IO4"
            {
                r_bus.push(p);
            } else {
                r_misc.push(p);
            }
        }

        // Sort groups deterministically using shared tiny insertion_sort_by (zero driftsort bloat)
        insertion_sort_by(&mut l_pwr, cmp_raw_pwr);
        insertion_sort_by(&mut l_gnd, cmp_raw_net_pad);
        insertion_sort_by(&mut r_pout, cmp_raw_net_pad);
        insertion_sort_by(&mut r_bus, cmp_raw_bus);
        insertion_sort_by(&mut r_misc, cmp_raw_disp_pad);
        insertion_sort_by(&mut r_nc, cmp_raw_pad);

        for g in [l_pwr, l_ctrl, l_in, l_gnd] {
            if !g.is_empty() {
                left_groups.push(g);
            }
        }
        for g in [r_pout, r_bus, r_misc, r_nc] {
            if !g.is_empty() {
                right_groups.push(g);
            }
        }
    }

    // Compute exact vertical rows (2 steps per pin, 2-step blank gap between groups).
    let rows_for = |groups: &[Vec<RawPin>]| -> i32 {
        if groups.is_empty() {
            return 0;
        }
        let pins: i32 = groups.iter().map(|g| g.len() as i32).sum();
        let gaps: i32 = (groups.len() as i32) - 1;
        pins + gaps
    };
    let left_rows = rows_for(&left_groups);
    let right_rows = rows_for(&right_groups);
    let max_rows = left_rows.max(right_rows).max(2);
    // Body height: top margin 2 + (max_rows - 1)*2 + bottom margin 2 = max_rows*2 + 2
    // Special case: 8 rows (USB-C 8L/8R) -> 8*2 + 4 = 20 steps = 25.4 mm exact!
    let body_h = if fp_up.contains("USB_C") && max_rows == 8 {
        20
    } else {
        (max_rows * 2 + 2).max(6)
    };

    let max_l_chars = left_groups
        .iter()
        .flatten()
        .map(|p| p.display.len())
        .max()
        .unwrap_or(0);
    let max_r_chars = right_groups
        .iter()
        .flatten()
        .map(|p| p.display.len())
        .max()
        .unwrap_or(0);
    let label_sum_w = text_width_steps(max_l_chars, 115) + text_width_steps(max_r_chars, 115) + 4;
    let min_w = if style == SymbolStyle::ConnectorBox { 8 } else { 12 };
    let body_w = ceil_100mil(label_sum_w.max(min_w));

    let x0 = ceil_100mil(origin_x);
    let y0 = ceil_100mil(origin_y);
    let x1 = x0 + body_w;
    let y1 = y0 + body_h;
    let body_rect = SchRect::new(x0, y0, x1, y1);
    let pos = (ceil_100mil((x0 + x1) / 2), ceil_100mil((y0 + y1) / 2));

    let mut pins = Vec::new();
    let mut left_placed = Vec::new();
    let mut right_placed = Vec::new();

    // Place left pins top-to-bottom (pin 0 at y0 + 2).
    let mut py = y0 + 2;
    for (gi, g) in left_groups.into_iter().enumerate() {
        if gi > 0 {
            py += 2;
        }
        for rp in g {
            let pin = SchPin {
                pad_id: rp.pad_id,
                display_name: rp.display,
                pin_type: rp.pin_type,
                side: PinSide::Left,
                tip_pos: (x0 - 4, py),
                body_pos: (x0, py),
                net: rp.net,
                is_nc: rp.is_nc,
            };
            left_placed.push(pin.clone());
            pins.push(pin);
            py += 2;
        }
    }

    // Place right pins top-to-bottom (pin 0 at y0 + 2).
    let mut py = y0 + 2;
    for (gi, g) in right_groups.into_iter().enumerate() {
        if gi > 0 {
            py += 2;
        }
        for rp in g {
            let pin = SchPin {
                pad_id: rp.pad_id,
                display_name: rp.display,
                pin_type: rp.pin_type,
                side: PinSide::Right,
                tip_pos: (x1 + 4, py),
                body_pos: (x1, py),
                net: rp.net,
                is_nc: rp.is_nc,
            };
            right_placed.push(pin.clone());
            pins.push(pin);
            py += 2;
        }
    }

    // Wire Left & Right sides using Contiguous Collector Bus + Staggered-Lane Power Invariant!
    wire_box_side(
        ctx,
        cell,
        &left_placed,
        PinSide::Left,
        body_rect,
        suppress_power_port_nets,
    );
    wire_box_side(
        ctx,
        cell,
        &right_placed,
        PinSide::Right,
        body_rect,
        suppress_power_port_nets,
    );

    let box_style = if style == SymbolStyle::ConnectorBox {
        SymbolStyle::ConnectorBox
    } else {
        SymbolStyle::IcBox
    };
    let sym = ctx.make_symbol(comp, box_style, false, pos, body_rect, pins);
    cell.symbols.push(sym.clone());
    sym
}

#[inline(never)]
fn wire_box_side(
    ctx: &mut SchCtx<'_>,
    cell: &mut LocalCell,
    side_pins: &[SchPin],
    side: PinSide,
    body_rect: SchRect,
    suppress_nets: &[&str],
) {
    let dir_sign: i32 = match side {
        PinSide::Left => -1,
        PinSide::Right => 1,
        _ => return,
    };
    let lbl_dir = match side {
        PinSide::Left => LabelDir::Left,
        _ => LabelDir::Right,
    };

    // Pre-assign staggered X lanes for unsuppressed ground runs (bottom-to-top: inner -> outer)
    // so distinct ground nets (e.g. AGND & GND) never cross or short on downward drops!
    let mut gnd_runs: Vec<(usize, i32)> = Vec::new();
    {
        let mut scan = 0usize;
        let mut has_suppressed_gnd = false;
        while scan < side_pins.len() {
            let p = &side_pins[scan];
            if p.is_nc {
                scan += 1;
                continue;
            }
            let Some(net) = p.net.as_deref() else {
                scan += 1;
                continue;
            };
            let start = scan;
            while scan + 1 < side_pins.len()
                && !side_pins[scan + 1].is_nc
                && side_pins[scan + 1].net.as_deref() == Some(net)
            {
                scan += 1;
            }
            scan += 1;
            if BoardState::is_ground_net_name(net) {
                if suppress_nets.contains(&net) {
                    has_suppressed_gnd = true;
                } else {
                    gnd_runs.push((start, text_width_steps(net.len().max(3), 115)));
                }
            }
        }
        let mut gnd_lane_x: Option<i32> = if has_suppressed_gnd && !side_pins.is_empty() {
            Some(side_pins[0].tip_pos.0 + dir_sign * 2)
        } else {
            None
        };
        let mut prev_gnd_w: i32 = if has_suppressed_gnd { 4 } else { 0 };
        for entry in gnd_runs.iter_mut().rev() {
            let tip_x = side_pins[entry.0].tip_pos.0;
            let curr_w = entry.1;
            let lane_x = match gnd_lane_x {
                None => tip_x + dir_sign * 2,
                Some(prev_x) => {
                    let delta = ceil_100mil((prev_gnd_w + curr_w) / 2 + 2).max(4);
                    prev_x + dir_sign * delta
                }
            };
            gnd_lane_x = Some(lane_x);
            prev_gnd_w = curr_w;
            entry.1 = lane_x;
        }
    }
    let mut gnd_run_cursor = 0usize;

    // Group contiguous runs of identical non-NC nets on this side.
    let mut i = 0usize;
    let mut pwr_lane_x: Option<i32> = None;
    let mut prev_pwr_w: i32 = 0;

    while i < side_pins.len() {
        let p = &side_pins[i];
        if p.is_nc {
            cell.no_connects.push(SchNoConnect { pos: p.tip_pos });
            i += 1;
            continue;
        }
        let Some(net) = p.net.as_deref() else {
            cell.no_connects.push(SchNoConnect { pos: p.tip_pos });
            i += 1;
            continue;
        };

        let start = i;
        while i + 1 < side_pins.len()
            && !side_pins[i + 1].is_nc
            && side_pins[i + 1].net.as_deref() == Some(net)
        {
            i += 1;
        }
        let run = &side_pins[start..=i];
        i += 1;

        if suppress_nets.contains(&net) {
            // Directly wired by macro-cell (e.g. PowerStageChain); still tie multi-pin run together!
            if run.len() >= 2 {
                let bx = run[0].tip_pos.0 + dir_sign * 2;
                for rp in run {
                    cell.wires.push(SchWire {
                        a: rp.tip_pos,
                        b: (bx, rp.tip_pos.1),
                        net: net.to_string(),
                    });
                }
                cell.wires.push(SchWire {
                    a: (bx, run.first().unwrap().tip_pos.1),
                    b: (bx, run.last().unwrap().tip_pos.1),
                    net: net.to_string(),
                });
            }
            continue;
        }

        let tip_x = run[0].tip_pos.0;
        let top_y = run.first().unwrap().tip_pos.1;
        let bot_y = run.last().unwrap().tip_pos.1;

        if BoardState::is_ground_net_name(net) {
            // Bottom-left (or right) GND pins -> staggered vertical GND collector bus -> GND triangle.
            let bx = if gnd_run_cursor < gnd_runs.len() && gnd_runs[gnd_run_cursor].0 == start {
                let x = gnd_runs[gnd_run_cursor].1;
                gnd_run_cursor += 1;
                x
            } else {
                tip_x + dir_sign * 2
            };
            for rp in run {
                cell.wires.push(SchWire {
                    a: rp.tip_pos,
                    b: (bx, rp.tip_pos.1),
                    net: net.to_string(),
                });
            }
            let drop_y = (bot_y + 2).max(body_rect.max_y + 2);
            cell.wires.push(SchWire {
                a: (bx, top_y),
                b: (bx, drop_y),
                net: net.to_string(),
            });
            let pref = ctx.next_pwr_ref();
            cell.power_ports.push(SchPowerPort {
                refdes: pref,
                net: net.to_string(),
                pos: (bx, drop_y),
                is_gnd: true,
                up: false,
            });
        } else if ctx.is_power_rail(net) {
            // Staggered-Lane Power Invariant:
            // Distinct power rails step outward on distinct X lanes so vertical risers NEVER collide!
            let curr_w = text_width_steps(net.len().max(3), 115);
            let lane_x = match pwr_lane_x {
                None => tip_x + dir_sign * 2,
                Some(prev_x) => {
                    let delta = ceil_100mil((prev_pwr_w + curr_w) / 2 + 2).max(4);
                    prev_x + dir_sign * delta
                }
            };
            pwr_lane_x = Some(lane_x);
            prev_pwr_w = curr_w;

            for rp in run {
                cell.wires.push(SchWire {
                    a: rp.tip_pos,
                    b: (lane_x, rp.tip_pos.1),
                    net: net.to_string(),
                });
            }
            let rise_y = (body_rect.min_y - 2).min(top_y - 2);
            cell.wires.push(SchWire {
                a: (lane_x, rise_y),
                b: (lane_x, bot_y),
                net: net.to_string(),
            });
            let pref = ctx.next_pwr_ref();
            cell.power_ports.push(SchPowerPort {
                refdes: pref,
                net: net.to_string(),
                pos: (lane_x, rise_y),
                is_gnd: false,
                up: true,
            });
        } else {
            // Signal net: single stub or contiguous collector bus into ONE outgoing label.
            let stub_x = tip_x + dir_sign * 2;
            if run.len() == 1 {
                cell.wires.push(SchWire {
                    a: run[0].tip_pos,
                    b: (stub_x, top_y),
                    net: net.to_string(),
                });
                cell.labels.push(SchLabel {
                    pos: (stub_x, top_y),
                    text: net.to_string(),
                    dir: lbl_dir,
                    cross_ref: None,
                    badge: ctx.net_badge(net),
                });
            } else {
                for rp in run {
                    cell.wires.push(SchWire {
                        a: rp.tip_pos,
                        b: (stub_x, rp.tip_pos.1),
                        net: net.to_string(),
                    });
                }
                cell.wires.push(SchWire {
                    a: (stub_x, top_y),
                    b: (stub_x, bot_y),
                    net: net.to_string(),
                });
                let out_x = stub_x + dir_sign * 2;
                cell.wires.push(SchWire {
                    a: (stub_x, top_y),
                    b: (out_x, top_y),
                    net: net.to_string(),
                });
                cell.labels.push(SchLabel {
                    pos: (out_x, top_y),
                    text: net.to_string(),
                    dir: lbl_dir,
                    cross_ref: None,
                    badge: ctx.net_badge(net),
                });
            }
        }
    }
}

fn bus_prefix(name: &str) -> String {
    let up = name.to_ascii_uppercase();
    if let Some((pre, _)) = up.split_once('_') {
        pre.to_string()
    } else if up == "SDA" || up == "SCL" {
        "I2C".to_string()
    } else if up.starts_with("AIN") {
        "AIN".to_string()
    } else if up.starts_with("OUT") {
        "OUT".to_string()
    } else {
        up
    }
}

// ---------------------------------------------------------------------------
// 8-Pass Disjoint Macro-Cell Recognizer
// ---------------------------------------------------------------------------

#[inline(never)]
fn build_macro_cells(ctx: &mut SchCtx<'_>) -> Vec<LocalCell> {
    let all_refs: Vec<String> = ctx.included.clone();
    let mut claimed: Vec<bool> = vec![false; all_refs.len()];
    let mut cells: Vec<LocalCell> = Vec::new();

    // ---- PASS 1: PowerStageChain ----
    build_power_stage_chains(ctx, &all_refs, &mut claimed, &mut cells);

    // ---- PASS 2: MosfetDriverCell ----
    build_mosfet_driver_cells(ctx, &all_refs, &mut claimed, &mut cells);

    // ---- PASS 3: CrystalCell ----
    build_crystal_cells(ctx, &all_refs, &mut claimed, &mut cells);

    // ---- PASS 4: ButtonPullCell ----
    build_button_pull_cells(ctx, &all_refs, &mut claimed, &mut cells);

    // ---- PASS 5: LedChainCell ----
    build_led_chain_cells(ctx, &all_refs, &mut claimed, &mut cells);

    // ---- PASS 6: SeriesBridgeCell (BEFORE Divider/RC & PullBankCell!) ----
    build_series_bridge_cells(ctx, &all_refs, &mut claimed, &mut cells);

    // ---- PASS 7: VoltageDividerCell & RcFilterCell ----
    build_divider_and_rc_cells(ctx, &all_refs, &mut claimed, &mut cells);

    // ---- PASS 8: DecouplingLadderCell (6-tier Parent IC Resolver) ----
    build_decoupling_ladder_cells(ctx, &all_refs, &mut claimed, &mut cells);

    // ---- PASS 9: PullBankCell (k >= 1) ----
    build_pull_bank_cells(ctx, &all_refs, &mut claimed, &mut cells);

    // ---- PASS 10: StandaloneCell ----
    build_standalone_cells(ctx, &all_refs, &mut claimed, &mut cells);

    for cell in &mut cells {
        cell.finalize_and_normalize();
    }
    cells
}

#[inline(never)]
fn emit_rail_port_at(
    ctx: &mut SchCtx<'_>,
    cell: &mut LocalCell,
    emitted_ports: &mut Vec<String>,
    rail: &str,
    px: i32,
    y_rail: i32,
    dir: LabelDir,
) {
    if !emitted_ports.iter().any(|r| r == rail) {
        emitted_ports.push(rail.to_string());
    }
    if ctx.is_power_rail(rail) {
        cell.wires.push(SchWire {
            a: (px, y_rail),
            b: (px, y_rail - 4),
            net: rail.to_string(),
        });
        let pref = ctx.next_pwr_ref();
        cell.power_ports.push(SchPowerPort {
            refdes: pref,
            net: rail.to_string(),
            pos: (px, y_rail - 4),
            is_gnd: false,
            up: true,
        });
    } else if BoardState::is_ground_net_name(rail) {
        cell.wires.push(SchWire {
            a: (px, y_rail),
            b: (px, y_rail + 2),
            net: rail.to_string(),
        });
        let pref = ctx.next_pwr_ref();
        cell.power_ports.push(SchPowerPort {
            refdes: pref,
            net: rail.to_string(),
            pos: (px, y_rail + 2),
            is_gnd: true,
            up: false,
        });
    } else {
        cell.labels.push(SchLabel {
            pos: (px, y_rail),
            text: rail.to_string(),
            dir,
            cross_ref: None,
            badge: ctx.net_badge(rail),
        });
    }
}

#[inline(never)]
fn build_power_stage_chains(
    ctx: &mut SchCtx<'_>,
    all_refs: &[String],
    claimed: &mut [bool],
    cells: &mut Vec<LocalCell>,
) {
    #[derive(Clone)]
    struct RegStage {
        ri: usize,
        refdes: String,
        vin: String,
        vout: String,
        gnd: Option<String>,
    }

    // Seed from regulators with explicit VIN/VOUT aliases OR topology-detected power stages.
    let mut regs: Vec<RegStage> = Vec::new();
    for (ri, r) in all_refs.iter().enumerate() {
        if claimed[ri] {
            continue;
        }
        if let Some((vi, vo, gnd)) = regulator_rails(ctx, r) {
            regs.push(RegStage {
                ri,
                refdes: r.clone(),
                vin: vi,
                vout: vo,
                gnd,
            });
        }
    }
    if regs.is_empty() {
        return;
    }

    // Build upstream-to-downstream regulator chains (regA.VOUT == regB.VIN).
    let mut used_reg: Vec<bool> = vec![false; regs.len()];
    let mut chains: Vec<Vec<RegStage>> = Vec::new();
    for pass in 0..2 {
        for idx in 0..regs.len() {
            if used_reg[idx] {
                continue;
            }
            if pass == 0 && regs.iter().any(|reg| reg.vout == regs[idx].vin) {
                continue;
            }
            let mut chain = vec![regs[idx].clone()];
            used_reg[idx] = true;
            loop {
                let last_vo = chain.last().unwrap().vout.clone();
                if let Some((ni, next)) = regs
                    .iter()
                    .enumerate()
                    .find(|(j, x)| !used_reg[*j] && x.vin == last_vo)
                {
                    used_reg[ni] = true;
                    chain.push(next.clone());
                } else {
                    break;
                }
            }
            chains.push(chain);
        }
    }

    // Precompute active IC suffixes so we don't steal IC-specific decoupling caps (e.g. C_ADC, C_VMOT).
    let ic_suffixes: Vec<String> = all_refs
        .iter()
        .filter(|r| ctx.style(r) == SymbolStyle::IcBox && !is_regulator(ctx, r))
        .filter_map(|r| refdes_suffix(r))
        .collect();

    for chain in chains {
        for stage in &chain {
            claimed[stage.ri] = true;
        }
        let first_vin = chain[0].vin.clone();
        let mut upstream_rail = first_vin.clone();

        // Check for a SeriesDiode directly upstream of first_vin (A -> upstream, K -> first_vin).
        let mut series_diode: Option<(String, String, String)> = None;
        for (ri, r) in all_refs.iter().enumerate() {
            if claimed[ri] || ctx.style(r) != SymbolStyle::Diode {
                continue;
            }
            let (a_pad, k_pad) = diode_anode_cathode(ctx.comp(r));
            let a_net = ctx.pad_net(r, &a_pad).map(|s| s.to_string());
            let k_net = ctx.pad_net(r, &k_pad).map(|s| s.to_string());
            if let (Some(an), Some(kn)) = (a_net, k_net) {
                if kn == first_vin
                    && ctx.is_power_rail(&an)
                    && !BoardState::is_ground_net_name(&an)
                    && an != first_vin
                {
                    claimed[ri] = true;
                    upstream_rail = an.clone();
                    series_diode = Some((r.clone(), an, kn));
                    break;
                }
            }
        }

        // Check for a ShuntDiode (e.g. D_TVS) bridging upstream_rail or first_vin <-> ground.
        let mut shunt_diode: Option<(String, String, String)> = None;
        for (ri, r) in all_refs.iter().enumerate() {
            if claimed[ri] || ctx.style(r) != SymbolStyle::Diode {
                continue;
            }
            let (a_pad, k_pad) = diode_anode_cathode(ctx.comp(r));
            let a_net = ctx.pad_net(r, &a_pad);
            let k_net = ctx.pad_net(r, &k_pad);
            if let (Some(an), Some(kn)) = (a_net, k_net) {
                if BoardState::is_ground_net_name(an) && (kn == upstream_rail || kn == first_vin) {
                    claimed[ri] = true;
                    shunt_diode = Some((r.clone(), kn.to_string(), an.to_string()));
                    break;
                }
            }
        }

        // Absorb upstream power connector ONLY if <= 3 copper pins & pure power/GND.
        let mut input_conn: Option<(String, Option<String>)> = None;
        for (ri, r) in all_refs.iter().enumerate() {
            if claimed[ri] || ctx.style(r) != SymbolStyle::ConnectorBox {
                continue;
            }
            let comp = ctx.comp(r);
            let cu_pads: Vec<&Pad> = comp.pads.iter().filter(|p| p.has_copper()).collect();
            if cu_pads.is_empty() || cu_pads.len() > 3 {
                continue;
            }
            let mut touches_upstream = false;
            let mut all_pwr_or_gnd = true;
            let mut conn_gnd: Option<String> = None;
            for p in &cu_pads {
                if let Some(n) = ctx.pad_net(r, &p.id) {
                    if n == upstream_rail {
                        touches_upstream = true;
                    }
                    if BoardState::is_ground_net_name(n) {
                        if conn_gnd.is_none() {
                            conn_gnd = Some(n.to_string());
                        }
                    } else if !ctx.is_power_rail(n) {
                        all_pwr_or_gnd = false;
                    }
                }
            }
            if touches_upstream && all_pwr_or_gnd {
                claimed[ri] = true;
                input_conn = Some((r.clone(), conn_gnd));
                break;
            }
        }

        // Helper to pick at most one bulk cap (>= 1 uF) on a rail for the power stage,
        // returning (cap_ref, actual_gnd_net_name).
        let pick_bulk_cap = |rail: &str, claimed: &mut [bool]| -> Option<(String, String)> {
            let mut best: Option<(i32, u64, usize, String)> = None;
            for (ri, r) in all_refs.iter().enumerate() {
                if claimed[ri] || ctx.style(r) != SymbolStyle::Capacitor {
                    continue;
                }
                let Some((_, n0, _, n1)) = comp_two_pin_nets(ctx, r) else {
                    continue;
                };
                let gnd_net = if n0 == Some(rail) && n1.is_some_and(BoardState::is_ground_net_name) {
                    n1.unwrap()
                } else if n1 == Some(rail) && n0.is_some_and(BoardState::is_ground_net_name) {
                    n0.unwrap()
                } else {
                    continue;
                };
                let pf = parse_cap_pf(&ctx.comp(r).value).unwrap_or(0);
                if pf < 1_000_000 {
                    // Leave 100nF/pF decoupling caps for DecouplingLadderCell.
                    continue;
                }
                if let Some(suf) = refdes_suffix(r) {
                    if ic_suffixes.iter().any(|s| s == &suf) {
                        continue;
                    }
                }
                // Prefer caps named BULK / IN / OUT / rail name over generic/motor names
                let up = r.to_ascii_uppercase();
                let rail_up = rail.to_ascii_uppercase();
                let prio = if up.contains("BULK")
                    || up.contains("_IN")
                    || up.contains("_OUT")
                    || up.ends_with(&format!("_{}", rail_up))
                    || (up.contains("24V") && rail_up.contains("PROT"))
                {
                    2
                } else if up == "C1" || up == "C2" {
                    1
                } else {
                    0
                };
                if best
                    .as_ref()
                    .is_none_or(|(bp, bpf, bi, _)| (prio, pf, ReverseStr(r)) > (*bp, *bpf, ReverseStr(&all_refs[*bi])))
                {
                    best = Some((prio, pf, ri, gnd_net.to_string()));
                }
            }
            if let Some((_, _, ri, gnd_net)) = best {
                claimed[ri] = true;
                Some((all_refs[ri].clone(), gnd_net))
            } else {
                None
            }
        };

        // Pick bulk caps per rail along the chain.
        let mut stage_in_cap: Option<(String, String)> = pick_bulk_cap(&first_vin, claimed);
        if stage_in_cap.is_none() && upstream_rail != first_vin {
            stage_in_cap = pick_bulk_cap(&upstream_rail, claimed);
        }
        let mut stage_out_caps: Vec<Option<(String, String)>> = Vec::new();
        for stage in &chain {
            stage_out_caps.push(pick_bulk_cap(&stage.vout, claimed));
        }

        // Resolve the chain's shared bottom bus ground net name from actual components (never hardcode "GND").
        let chain_gnd: Option<String> = chain
            .iter()
            .find_map(|s| s.gnd.clone())
            .or_else(|| shunt_diode.as_ref().map(|(_, _, g)| g.clone()))
            .or_else(|| input_conn.as_ref().and_then(|(_, g)| g.clone()))
            .or_else(|| stage_in_cap.as_ref().map(|(_, g)| g.clone()))
            .or_else(|| stage_out_caps.iter().flatten().next().map(|(_, g)| g.clone()));

        // ---- Materialize PowerStageChain left-to-right along y_rail = 8, y_gnd = 22 ----
        let mut cell = LocalCell::new(ZoneKind::PowerSupply, format!("00_pwr_{}", chain[0].refdes), None);
        let y_rail = 8;
        let y_gnd = 22;
        let mut x = 0;
        let mut gnd_x_min = i32::MAX;
        let mut gnd_x_max = i32::MIN;
        let mut emitted_ports: Vec<String> = Vec::new();
        let mut current_rail_x: Option<(i32, String)> = None;
        let connect_rail = |cell: &mut LocalCell,
                            cur: &mut Option<(i32, String)>,
                            next_x: i32,
                            rail: &str| {
            if let Some((prev_x, ref prev_r)) = *cur {
                if prev_r == rail && next_x > prev_x {
                    cell.wires.push(SchWire {
                        a: (prev_x, y_rail),
                        b: (next_x, y_rail),
                        net: rail.to_string(),
                    });
                }
            }
            *cur = Some((next_x, rail.to_string()));
        };

        // 1. Optional upstream connector (e.g. J_PWR / J_IN)
        if let Some((conn_ref, conn_gnd)) = input_conn {
            let conn_chain_gnd = conn_gnd
                .as_deref()
                .filter(|&g| chain_gnd.as_deref() == Some(g));
            let mut suppress: Vec<&str> = vec![upstream_rail.as_str()];
            if let Some(cg) = conn_chain_gnd {
                suppress.push(cg);
            }
            let sym = emit_box_symbol(ctx, &mut cell, &conn_ref, x, y_rail - 2, true, &suppress);
            for p in &sym.pins {
                if p.net.as_deref() == Some(upstream_rail.as_str()) {
                    if p.tip_pos.1 != y_rail {
                        cell.wires.push(SchWire {
                            a: p.tip_pos,
                            b: (p.tip_pos.0, y_rail),
                            net: upstream_rail.clone(),
                        });
                    }
                    connect_rail(&mut cell, &mut current_rail_x, p.tip_pos.0, &upstream_rail);
                    if !emitted_ports.iter().any(|r| r == &upstream_rail) {
                        emit_rail_port_at(
                            ctx,
                            &mut cell,
                            &mut emitted_ports,
                            &upstream_rail,
                            p.tip_pos.0 + 2,
                            y_rail,
                            LabelDir::Right,
                        );
                    }
                    connect_rail(&mut cell, &mut current_rail_x, p.tip_pos.0 + 2, &upstream_rail);
                } else if let Some(gn) = conn_chain_gnd.filter(|&g| p.net.as_deref() == Some(g)) {
                    let gx = p.tip_pos.0 + 2;
                    cell.wires.push(SchWire {
                        a: p.tip_pos,
                        b: (gx, p.tip_pos.1),
                        net: gn.to_string(),
                    });
                    cell.wires.push(SchWire {
                        a: (gx, p.tip_pos.1),
                        b: (gx, y_gnd),
                        net: gn.to_string(),
                    });
                    gnd_x_min = gnd_x_min.min(gx);
                    gnd_x_max = gnd_x_max.max(gx);
                }
            }
            x = sym.body_rect.max_x + 10;
        }

        // 2. Optional SeriesDiode (horizontal inline: A -> K)
        if let Some((d_ref, an, kn)) = series_diode {
            let (a_pad, k_pad) = diode_anode_cathode(ctx.comp(&d_ref));
            let cx = x + 4;
            let sym = place_2pin_horizontal(ctx, &d_ref, cx, y_rail, &a_pad, &k_pad);
            if current_rail_x.is_none() {
                cell.wires.push(SchWire {
                    a: (cx - 6, y_rail),
                    b: (cx - 4, y_rail),
                    net: an.clone(),
                });
                emit_rail_port_at(ctx, &mut cell, &mut emitted_ports, &an, cx - 6, y_rail, LabelDir::Left);
            }
            connect_rail(&mut cell, &mut current_rail_x, cx - 4, &an);
            current_rail_x = Some((cx + 4, kn.clone()));
            if !emitted_ports.iter().any(|r| r == &kn) {
                emit_rail_port_at(ctx, &mut cell, &mut emitted_ports, &kn, cx + 6, y_rail, LabelDir::Right);
            }
            connect_rail(&mut cell, &mut current_rail_x, cx + 6, &kn);
            cell.symbols.push(sym);
            x = cx + 10;
        }

        // 3. Optional ShuntDiode (vertical TVS: K on rail top, A on ground bottom)
        if let Some((d_ref, d_rail, d_gnd)) = shunt_diode {
            let (a_pad, k_pad) = diode_anode_cathode(ctx.comp(&d_ref));
            let cx = x + 4;
            let shared = chain_gnd.as_deref() == Some(d_gnd.as_str());
            let cy = if shared { (y_rail + y_gnd) / 2 } else { 14 };
            let sym = place_2pin_vertical(ctx, &d_ref, cx, cy, &k_pad, &a_pad);
            connect_rail(&mut cell, &mut current_rail_x, cx, &d_rail);
            cell.wires.push(SchWire {
                a: (cx, y_rail),
                b: (cx, cy - 4),
                net: d_rail.clone(),
            });
            if shared {
                cell.wires.push(SchWire {
                    a: (cx, cy + 4),
                    b: (cx, y_gnd),
                    net: d_gnd,
                });
                gnd_x_min = gnd_x_min.min(cx);
                gnd_x_max = gnd_x_max.max(cx);
            } else {
                cell.wires.push(SchWire {
                    a: (cx, cy + 4),
                    b: (cx, cy + 6),
                    net: d_gnd.clone(),
                });
                let pref = ctx.next_pwr_ref();
                cell.power_ports.push(SchPowerPort {
                    refdes: pref,
                    net: d_gnd,
                    pos: (cx, cy + 6),
                    is_gnd: true,
                    up: false,
                });
            }
            cell.symbols.push(sym);
            x = cx + 12;
        }

        // 4. Optional input bulk cap
        if let Some((cap_ref, cap_gnd)) = stage_in_cap {
            let (p0, n0, p1, _) = comp_two_pin_nets(ctx, &cap_ref).unwrap();
            let (top_p, bot_p, cap_rail) = if n0.is_some_and(BoardState::is_ground_net_name) {
                (p1, p0, first_vin.clone())
            } else {
                (p0, p1, n0.unwrap_or(&first_vin).to_string())
            };
            let cx = x + 4;
            let shared = chain_gnd.as_deref() == Some(cap_gnd.as_str());
            let cy = if shared { (y_rail + y_gnd) / 2 } else { 14 };
            let sym = place_2pin_vertical(ctx, &cap_ref, cx, cy, &top_p, &bot_p);
            connect_rail(&mut cell, &mut current_rail_x, cx, &cap_rail);
            if !emitted_ports.iter().any(|r| r == &cap_rail) {
                emit_rail_port_at(ctx, &mut cell, &mut emitted_ports, &cap_rail, cx, y_rail, LabelDir::Right);
            }
            cell.wires.push(SchWire {
                a: (cx, y_rail),
                b: (cx, cy - 4),
                net: cap_rail,
            });
            if shared {
                cell.wires.push(SchWire {
                    a: (cx, cy + 4),
                    b: (cx, y_gnd),
                    net: cap_gnd,
                });
                gnd_x_min = gnd_x_min.min(cx);
                gnd_x_max = gnd_x_max.max(cx);
            } else {
                cell.wires.push(SchWire {
                    a: (cx, cy + 4),
                    b: (cx, cy + 6),
                    net: cap_gnd.clone(),
                });
                let pref = ctx.next_pwr_ref();
                cell.power_ports.push(SchPowerPort {
                    refdes: pref,
                    net: cap_gnd,
                    pos: (cx, cy + 6),
                    is_gnd: true,
                    up: false,
                });
            }
            cell.symbols.push(sym);
            x = cx + 12;
        }

        // 5. Regulator stages + optional bias resistor + output bulk caps + battery pads
        for (idx, stage) in chain.iter().enumerate() {
            let reg_ref = &stage.refdes;
            let vi = &stage.vin;
            let vo = &stage.vout;
            let stage_chain_gnd = stage
                .gnd
                .as_deref()
                .filter(|&g| chain_gnd.as_deref() == Some(g));

            // Optional degree-2 bias/programming resistor attached to this regulator (e.g. PROG -> R1 -> GND).
            let mut bias_res: Option<(String, String, String, String, String)> = None;
            {
                let reg_comp = ctx.comp(reg_ref);
                let mut sig_nets: Vec<String> = Vec::new();
                for p in reg_comp.pads.iter().filter(|p| p.has_copper()) {
                    if let Some(n) = ctx.pad_net(reg_ref, &p.id) {
                        if !BoardState::is_ground_net_name(n)
                            && !ctx.is_power_rail(n)
                            && ctx.net_degree(n) == 2
                            && !sig_nets.iter().any(|s| s == n)
                        {
                            sig_nets.push(n.to_string());
                        }
                    }
                }
                'find_bias: for bn in &sig_nets {
                    for (ri, r) in all_refs.iter().enumerate() {
                        if claimed[ri] || ctx.style(r) != SymbolStyle::Resistor {
                            continue;
                        }
                        if let Some((p0, n0, p1, n1)) = comp_two_pin_nets(ctx, r) {
                            if n0 == Some(bn.as_str()) && n1.is_some_and(BoardState::is_ground_net_name) {
                                claimed[ri] = true;
                                bias_res = Some((r.clone(), bn.clone(), p0, p1, n1.unwrap().to_string()));
                                break 'find_bias;
                            } else if n1 == Some(bn.as_str())
                                && n0.is_some_and(BoardState::is_ground_net_name)
                            {
                                claimed[ri] = true;
                                bias_res = Some((r.clone(), bn.clone(), p1, p0, n0.unwrap().to_string()));
                                break 'find_bias;
                            }
                        }
                    }
                }
            }

            let mut suppress: Vec<&str> = vec![vi.as_str(), vo.as_str()];
            if let Some(sg) = stage_chain_gnd {
                suppress.push(sg);
            }
            if let Some((_, ref bn, _, _, _)) = bias_res {
                suppress.push(bn.as_str());
            }
            let sym = emit_box_symbol(ctx, &mut cell, reg_ref, x + 4, y_rail - 2, false, &suppress);

            // Connect VIN (left), VOUT (right), and chain-matching ground net onto the shared bus
            // (any distinct ground net is wired via wire_box_side's staggered outer lanes).
            // Check p.side explicitly so a shorted regulator (vi == vo) NEVER wires through the body!
            let mut vin_tip_x = sym.body_rect.min_x - 4;
            let mut vin_first_y = y_rail;
            let mut vin_count = 0usize;
            let mut vout_tip_x = sym.body_rect.max_x + 4;
            let mut vout_count = 0usize;
            let mut bias_tip: Option<(i32, i32)> = None;
            for p in &sym.pins {
                if p.side == PinSide::Left && p.net.as_deref() == Some(vi.as_str()) {
                    if vin_count == 0 {
                        vin_tip_x = p.tip_pos.0;
                        vin_first_y = p.tip_pos.1;
                    }
                    vin_count += 1;
                } else if p.side == PinSide::Right && p.net.as_deref() == Some(vo.as_str()) {
                    vout_tip_x = p.tip_pos.0;
                    vout_count += 1;
                    if vout_count == 1 && p.tip_pos.1 != y_rail {
                        cell.wires.push(SchWire {
                            a: p.tip_pos,
                            b: (p.tip_pos.0, y_rail),
                            net: vo.clone(),
                        });
                    }
                } else if let Some((_, ref bn, _, _, _)) = bias_res {
                    if p.net.as_deref() == Some(bn.as_str()) {
                        bias_tip = Some(p.tip_pos);
                    }
                }
                if let Some(gn) = stage_chain_gnd.filter(|&g| p.net.as_deref() == Some(g)) {
                    let gx = if p.side == PinSide::Left {
                        p.tip_pos.0 - 2
                    } else {
                        p.tip_pos.0 + 2
                    };
                    cell.wires.push(SchWire {
                        a: p.tip_pos,
                        b: (gx, p.tip_pos.1),
                        net: gn.to_string(),
                    });
                    cell.wires.push(SchWire {
                        a: (gx, p.tip_pos.1),
                        b: (gx, y_gnd),
                        net: gn.to_string(),
                    });
                    gnd_x_min = gnd_x_min.min(gx);
                    gnd_x_max = gnd_x_max.max(gx);
                }
            }
            if vin_count > 0 {
                let in_bus_x = if vin_count >= 2 {
                    vin_tip_x - 2
                } else {
                    vin_tip_x
                };
                if vin_first_y != y_rail {
                    cell.wires.push(SchWire {
                        a: (in_bus_x, vin_first_y),
                        b: (in_bus_x, y_rail),
                        net: vi.clone(),
                    });
                }
                let had_upstream = current_rail_x
                    .as_ref()
                    .is_some_and(|(px, pr)| pr == vi && in_bus_x > *px);
                connect_rail(&mut cell, &mut current_rail_x, in_bus_x, vi);
                if !emitted_ports.iter().any(|r| r == vi) {
                    if !had_upstream {
                        cell.wires.push(SchWire {
                            a: (in_bus_x - 2, y_rail),
                            b: (in_bus_x, y_rail),
                            net: vi.clone(),
                        });
                    }
                    emit_rail_port_at(
                        ctx,
                        &mut cell,
                        &mut emitted_ports,
                        vi,
                        in_bus_x - 2,
                        y_rail,
                        LabelDir::Left,
                    );
                }
            }
            // If regulator has multiple VOUT pins (ams1117 2 & 4), wire_box_side tied them at tip_x + 2.
            let out_bus_x = if vout_count >= 2 {
                vout_tip_x + 2
            } else {
                vout_tip_x
            };
            let port_x = out_bus_x + 4;
            cell.wires.push(SchWire {
                a: (out_bus_x, y_rail),
                b: (port_x, y_rail),
                net: vo.clone(),
            });
            let has_downstream = stage_out_caps[idx].is_some()
                || chain.get(idx + 1).is_some_and(|next| next.vin == *vo);
            // Always attach a SchPowerPort / outgoing label on VOUT if not yet emitted,
            // if shorted to VIN (vi == vo), or if there is no downstream inline wire!
            if !emitted_ports.iter().any(|r| r == vo) || vi == vo || !has_downstream {
                emit_rail_port_at(ctx, &mut cell, &mut emitted_ports, vo, port_x, y_rail, LabelDir::Right);
            }
            current_rail_x = Some((port_x, vo.clone()));
            x = sym.body_rect.max_x + 10;

            // Optional directly wired regulator bias resistor (e.g. PROG -> R1 -> GND)
            if let (Some((r_ref, bnet, top_p, bot_p, bgnd)), Some(btip)) = (bias_res, bias_tip) {
                let rx = port_x + 4;
                let rcy = (btip.1 + 4).max(16);
                let rsym = place_2pin_vertical(ctx, &r_ref, rx, rcy, &top_p, &bot_p);
                cell.wires.push(SchWire {
                    a: btip,
                    b: (rx, btip.1),
                    net: bnet.clone(),
                });
                if btip.1 != rcy - 4 {
                    cell.wires.push(SchWire {
                        a: (rx, btip.1),
                        b: (rx, rcy - 4),
                        net: bnet.clone(),
                    });
                }
                // Explicit label on bias net for KiCad --schematic-parity!
                cell.wires.push(SchWire {
                    a: (rx, btip.1),
                    b: (rx + 2, btip.1),
                    net: bnet.clone(),
                });
                cell.labels.push(SchLabel {
                    pos: (rx + 2, btip.1),
                    text: bnet.clone(),
                    dir: LabelDir::Right,
                    cross_ref: None,
                    badge: ctx.net_badge(&bnet),
                });
                let shared = chain_gnd.as_deref() == Some(bgnd.as_str()) && rcy + 4 <= y_gnd;
                if shared {
                    cell.wires.push(SchWire {
                        a: (rx, rcy + 4),
                        b: (rx, y_gnd),
                        net: bgnd,
                    });
                    gnd_x_min = gnd_x_min.min(rx);
                    gnd_x_max = gnd_x_max.max(rx);
                } else {
                    cell.wires.push(SchWire {
                        a: (rx, rcy + 4),
                        b: (rx, rcy + 6),
                        net: bgnd.clone(),
                    });
                    let pref = ctx.next_pwr_ref();
                    cell.power_ports.push(SchPowerPort {
                        refdes: pref,
                        net: bgnd,
                        pos: (rx, rcy + 6),
                        is_gnd: true,
                        up: false,
                    });
                }
                cell.symbols.push(rsym);
                x = x.max(rx + 12);
            }

            // Output bulk cap
            if let Some((cap_ref, cap_gnd)) = &stage_out_caps[idx] {
                let (p0, n0, p1, _) = comp_two_pin_nets(ctx, cap_ref).unwrap();
                let (top_p, bot_p) = if n0.is_some_and(BoardState::is_ground_net_name) {
                    (p1, p0)
                } else {
                    (p0, p1)
                };
                let cx = x + 4;
                let shared = chain_gnd.as_deref() == Some(cap_gnd.as_str());
                let cy = if shared { (y_rail + y_gnd) / 2 } else { 14 };
                let sym = place_2pin_vertical(ctx, cap_ref, cx, cy, &top_p, &bot_p);
                connect_rail(&mut cell, &mut current_rail_x, cx, vo);
                cell.wires.push(SchWire {
                    a: (cx, y_rail),
                    b: (cx, cy - 4),
                    net: vo.clone(),
                });
                if shared {
                    cell.wires.push(SchWire {
                        a: (cx, cy + 4),
                        b: (cx, y_gnd),
                        net: cap_gnd.clone(),
                    });
                    gnd_x_min = gnd_x_min.min(cx);
                    gnd_x_max = gnd_x_max.max(cx);
                } else {
                    cell.wires.push(SchWire {
                        a: (cx, cy + 4),
                        b: (cx, cy + 6),
                        net: cap_gnd.clone(),
                    });
                    let pref = ctx.next_pwr_ref();
                    cell.power_ports.push(SchPowerPort {
                        refdes: pref,
                        net: cap_gnd.clone(),
                        pos: (cx, cy + 6),
                        is_gnd: true,
                        up: false,
                    });
                }
                cell.symbols.push(sym);
                x = cx + 12;
            }

            // Optional 1-pin battery pads on stage.vout (e.g. PBp on VBAT + PBn on GND)
            let is_batt_pad = |r: &str| -> bool {
                if ctx.style(r) != SymbolStyle::TestPoint {
                    return false;
                }
                let c = ctx.comp(r);
                let rf = r.to_ascii_uppercase();
                let val = c.value.to_ascii_uppercase();
                val.contains("BATT") || rf.starts_with("PB") || rf.contains("BAT")
            };
            let mut batt_pos_pad: Option<(usize, String)> = None;
            for (ri, r) in all_refs.iter().enumerate() {
                if claimed[ri] || !is_batt_pad(r) {
                    continue;
                }
                if let Some(pad) = ctx.comp(r).pads.iter().find(|p| p.has_copper()) {
                    if ctx.pad_net(r, &pad.id) == Some(vo.as_str()) {
                        batt_pos_pad = Some((ri, r.clone()));
                        break;
                    }
                }
            }
            if let Some((pri, pref_bat)) = batt_pos_pad {
                claimed[pri] = true;
                let mut batt_neg_pad: Option<(String, String)> = None;
                if let Some(ref cg) = chain_gnd {
                    for (ri, r) in all_refs.iter().enumerate() {
                        if claimed[ri] || !is_batt_pad(r) {
                            continue;
                        }
                        if let Some(pad) = ctx.comp(r).pads.iter().find(|p| p.has_copper()) {
                            if ctx.pad_net(r, &pad.id) == Some(cg.as_str()) {
                                claimed[ri] = true;
                                batt_neg_pad = Some((r.clone(), cg.clone()));
                                break;
                            }
                        }
                    }
                }
                let bx = x + 4;
                let tap_x = bx - 2;
                // Place PBp tapped downward from y_rail
                {
                    let comp = ctx.comp(&pref_bat);
                    let pad = comp.pads.iter().find(|p| p.has_copper()).unwrap();
                    let (pt, is_nc) = ctx.effective_pin_type(comp, pad, Some(vo.as_str()));
                    let tip = (tap_x, y_rail + 4);
                    let psym = ctx.make_symbol(
                        comp,
                        SymbolStyle::TestPoint,
                        false,
                        (bx, y_rail + 4),
                        SchRect::new(bx - 1, y_rail + 3, bx + 1, y_rail + 5),
                        vec![SchPin {
                            pad_id: pad.id.clone(),
                            display_name: pad_display_name(comp, &pad.id),
                            pin_type: pt,
                            side: PinSide::Left,
                            tip_pos: tip,
                            body_pos: (bx - 1, y_rail + 4),
                            net: if is_nc { None } else { Some(vo.clone()) },
                            is_nc,
                        }],
                    );
                    connect_rail(&mut cell, &mut current_rail_x, tap_x, vo);
                    cell.wires.push(SchWire {
                        a: (tap_x, y_rail),
                        b: tip,
                        net: vo.clone(),
                    });
                    cell.symbols.push(psym);
                }
                // Place companion PBn tapped upward from y_gnd
                if let Some((nref_bat, ngnd)) = batt_neg_pad {
                    let comp = ctx.comp(&nref_bat);
                    let pad = comp.pads.iter().find(|p| p.has_copper()).unwrap();
                    let (pt, is_nc) = ctx.effective_pin_type(comp, pad, Some(ngnd.as_str()));
                    let tip = (tap_x, y_gnd - 4);
                    let nsym = ctx.make_symbol(
                        comp,
                        SymbolStyle::TestPoint,
                        false,
                        (bx, y_gnd - 4),
                        SchRect::new(bx - 1, y_gnd - 5, bx + 1, y_gnd - 3),
                        vec![SchPin {
                            pad_id: pad.id.clone(),
                            display_name: pad_display_name(comp, &pad.id),
                            pin_type: pt,
                            side: PinSide::Left,
                            tip_pos: tip,
                            body_pos: (bx - 1, y_gnd - 4),
                            net: if is_nc { None } else { Some(ngnd.clone()) },
                            is_nc,
                        }],
                    );
                    cell.wires.push(SchWire {
                        a: tip,
                        b: (tap_x, y_gnd),
                        net: ngnd,
                    });
                    gnd_x_min = gnd_x_min.min(tap_x);
                    gnd_x_max = gnd_x_max.max(tap_x);
                    cell.symbols.push(nsym);
                }
                x = bx + 14;
            }
        }

        // Shared ground bus under power chain into ONE clean ground triangle matching chain_gnd!
        if gnd_x_min <= gnd_x_max {
            if let Some(bus_gnd) = chain_gnd {
                if gnd_x_min < gnd_x_max {
                    cell.wires.push(SchWire {
                        a: (gnd_x_min, y_gnd),
                        b: (gnd_x_max, y_gnd),
                        net: bus_gnd.clone(),
                    });
                }
                let gx = if gnd_x_min == gnd_x_max {
                    gnd_x_min
                } else {
                    ceil_100mil((gnd_x_min + gnd_x_max) / 2).clamp(gnd_x_min, gnd_x_max)
                };
                cell.wires.push(SchWire {
                    a: (gx, y_gnd),
                    b: (gx, y_gnd + 2),
                    net: bus_gnd.clone(),
                });
                let pref = ctx.next_pwr_ref();
                cell.power_ports.push(SchPowerPort {
                    refdes: pref,
                    net: bus_gnd,
                    pos: (gx, y_gnd + 2),
                    is_gnd: true,
                    up: false,
                });
            }
        }

        cells.push(cell);
    }
}

/// Direct-wired low-side MOSFET / transistor driver channel macro-cell:
/// `[PWM] -> (R_ser?) -+- Q(G/D/S) -[DRAIN]-+- D_flyback(cathode-up) -+- [VBAT]`
/// `                   +- R_pd -> [GND]      +- M/J load             -+`
#[inline(never)]
fn build_mosfet_driver_cells(
    ctx: &mut SchCtx<'_>,
    all_refs: &[String],
    claimed: &mut [bool],
    cells: &mut Vec<LocalCell>,
) {
    let mut built: Vec<(LocalCell, bool)> = Vec::new();

    for (qi, q_ref) in all_refs.iter().enumerate() {
        if claimed[qi] {
            continue;
        }
        let comp = ctx.comp(q_ref);
        let cu_pads: Vec<&Pad> = comp.pads.iter().filter(|p| p.has_copper()).collect();
        if cu_pads.len() != 3 {
            continue;
        }
        let rf = q_ref.to_ascii_uppercase();
        let fp = strip_kicad_lib_prefix(&comp.footprint_name).to_ascii_uppercase();
        let is_q = ctx.style(q_ref) == SymbolStyle::Mosfet
            || rf.starts_with('Q')
            || (fp.contains("SOT-23") && !rf.starts_with('U') && !rf.starts_with('D'));
        if !is_q {
            continue;
        }

        // Require 1 ground pin (Source) and 2 distinct non-power, non-ground pins (Gate, Drain).
        let mut src_pad: Option<(String, String)> = None;
        let mut sig_pads: Vec<(String, String)> = Vec::new();
        for p in &cu_pads {
            let Some(n) = ctx.pad_net(q_ref, &p.id) else {
                continue;
            };
            if BoardState::is_ground_net_name(n) {
                if src_pad.is_none() {
                    src_pad = Some((p.id.clone(), n.to_string()));
                }
            } else if !ctx.is_power_rail(n) {
                sig_pads.push((p.id.clone(), n.to_string()));
            }
        }
        let Some((s_pad, gnd_net)) = src_pad else {
            continue;
        };
        if sig_pads.len() != 2 || sig_pads[0].1 == sig_pads[1].1 {
            continue;
        }

        // Helper: check if net has an unclaimed flyback diode or 2-pin load to a power rail.
        let has_drain_load = |net: &str, claimed: &[bool]| -> bool {
            for (ri, r) in all_refs.iter().enumerate() {
                if claimed[ri] {
                    continue;
                }
                let st = ctx.style(r);
                let is_cand = st == SymbolStyle::Diode
                    || ((st == SymbolStyle::ConnectorBox || st == SymbolStyle::Inductor)
                        && ctx.comp(r).pads.iter().filter(|p| p.has_copper()).count() == 2);
                if !is_cand {
                    continue;
                }
                if let Some((_, n0, _, n1)) = comp_two_pin_nets(ctx, r) {
                    if (n0 == Some(net) && n1.is_some_and(|x| ctx.is_power_rail(x)))
                        || (n1 == Some(net) && n0.is_some_and(|x| ctx.is_power_rail(x)))
                    {
                        return true;
                    }
                }
            }
            false
        };

        // Determine which of sig_pads[0]/sig_pads[1] is Gate vs Drain.
        let g_aliases = comp_alias_pads(comp, "G");
        let d_aliases = comp_alias_pads(comp, "D");
        let (g_idx, d_idx) = if g_aliases.iter().any(|id| id == &sig_pads[0].0)
            || d_aliases.iter().any(|id| id == &sig_pads[1].0)
        {
            (0, 1)
        } else if g_aliases.iter().any(|id| id == &sig_pads[1].0)
            || d_aliases.iter().any(|id| id == &sig_pads[0].0)
        {
            (1, 0)
        } else if has_drain_load(&sig_pads[1].1, claimed) && !has_drain_load(&sig_pads[0].1, claimed)
        {
            (0, 1)
        } else if has_drain_load(&sig_pads[0].1, claimed) && !has_drain_load(&sig_pads[1].1, claimed)
        {
            (1, 0)
        } else if sig_pads[0].0 == "1" {
            (0, 1)
        } else if sig_pads[1].0 == "1" {
            (1, 0)
        } else {
            (0, 1)
        };

        let (g_pad, gate_net) = sig_pads[g_idx].clone();
        let (d_pad, drain_net) = sig_pads[d_idx].clone();
        claimed[qi] = true;

        // 1. Optional gate pulldown resistor (gate_net <-> ground)
        let mut gate_pd: Option<(String, String, String, String)> = None;
        for (ri, r) in all_refs.iter().enumerate() {
            if claimed[ri] || ctx.style(r) != SymbolStyle::Resistor {
                continue;
            }
            if let Some((p0, n0, p1, n1)) = comp_two_pin_nets(ctx, r) {
                if n0 == Some(gate_net.as_str()) && n1.is_some_and(BoardState::is_ground_net_name) {
                    claimed[ri] = true;
                    gate_pd = Some((r.clone(), p0, p1, n1.unwrap().to_string()));
                    break;
                } else if n1 == Some(gate_net.as_str())
                    && n0.is_some_and(BoardState::is_ground_net_name)
                {
                    claimed[ri] = true;
                    gate_pd = Some((r.clone(), p1, p0, n0.unwrap().to_string()));
                    break;
                }
            }
        }

        // 2. Optional series gate resistor (driver_net <-> gate_net when gate_net is local degree <= 3)
        let mut gate_ser: Option<(String, String, String, String)> = None;
        if ctx.net_degree(&gate_net) <= 3 {
            for (ri, r) in all_refs.iter().enumerate() {
                if claimed[ri] || ctx.style(r) != SymbolStyle::Resistor {
                    continue;
                }
                if let Some((p0, n0, p1, n1)) = comp_two_pin_nets(ctx, r) {
                    let is_sig = |n: &str| !BoardState::is_ground_net_name(n) && !ctx.is_power_rail(n);
                    if n0 == Some(gate_net.as_str())
                        && n1.is_some_and(|n| is_sig(n) && n != gate_net.as_str())
                    {
                        claimed[ri] = true;
                        gate_ser = Some((r.clone(), p1, p0, n1.unwrap().to_string()));
                        break;
                    } else if n1 == Some(gate_net.as_str())
                        && n0.is_some_and(|n| is_sig(n) && n != gate_net.as_str())
                    {
                        claimed[ri] = true;
                        gate_ser = Some((r.clone(), p0, p1, n0.unwrap().to_string()));
                        break;
                    }
                }
            }
        }

        // 3. Optional flyback diode (drain_net <-> supply_rail, cathode on supply_rail)
        let mut flyback_d: Option<(String, String, String, String)> = None;
        for (ri, r) in all_refs.iter().enumerate() {
            if claimed[ri] || ctx.style(r) != SymbolStyle::Diode {
                continue;
            }
            if let Some((p0, n0, p1, n1)) = comp_two_pin_nets(ctx, r) {
                if n0 == Some(drain_net.as_str()) && n1.is_some_and(|n| ctx.is_power_rail(n)) {
                    claimed[ri] = true;
                    flyback_d = Some((r.clone(), p1, p0, n1.unwrap().to_string()));
                    break;
                } else if n1 == Some(drain_net.as_str()) && n0.is_some_and(|n| ctx.is_power_rail(n))
                {
                    claimed[ri] = true;
                    flyback_d = Some((r.clone(), p0, p1, n0.unwrap().to_string()));
                    break;
                }
            }
        }

        // 4. Optional 2-pin load / motor connector (M*/J*/L*/K* bridging drain_net <-> supply_rail)
        let mut load_conn: Option<(String, String, String, String)> = None;
        for (ri, r) in all_refs.iter().enumerate() {
            if claimed[ri] {
                continue;
            }
            let st = ctx.style(r);
            let r_up = r.to_ascii_uppercase();
            let cu_len = ctx.comp(r).pads.iter().filter(|p| p.has_copper()).count();
            let is_load_kind = cu_len == 2
                && (st == SymbolStyle::ConnectorBox
                    || st == SymbolStyle::Inductor
                    || r_up.starts_with('M')
                    || r_up.starts_with('J')
                    || r_up.starts_with('K'));
            if !is_load_kind {
                continue;
            }
            if let Some((p0, n0, p1, n1)) = comp_two_pin_nets(ctx, r) {
                let want_rail = flyback_d.as_ref().map(|(_, _, _, rail)| rail.as_str());
                let rail_ok = |cand: &str| {
                    ctx.is_power_rail(cand) && want_rail.is_none_or(|w| w == cand)
                };
                if n0 == Some(drain_net.as_str()) && n1.is_some_and(rail_ok) {
                    claimed[ri] = true;
                    load_conn = Some((r.clone(), p1, p0, n1.unwrap().to_string()));
                    break;
                } else if n1 == Some(drain_net.as_str()) && n0.is_some_and(rail_ok) {
                    claimed[ri] = true;
                    load_conn = Some((r.clone(), p0, p1, n0.unwrap().to_string()));
                    break;
                }
            }
        }

        let explicit_zone = comp
            .sch_group
            .as_deref()
            .and_then(ZoneKind::from_group_hint);
        let mut cell = LocalCell::new(
            explicit_zone.unwrap_or(ZoneKind::InterfacesDebug),
            format!("15_mosfet_{}", q_ref),
            None,
        );

        let y_rail = 6;
        let load_cy = 12;
        let y_drain = 20;
        let q_cy = 24;
        let y_gnd = if gate_pd.is_some() { 36 } else { 30 };

        let mut x_cursor = 4;
        // Optional series gate resistor (horizontal on y = q_cy)
        if let Some((r_ref, left_p, right_p, drv_net)) = gate_ser {
            let r_cx = x_cursor + 6;
            let rsym = place_2pin_horizontal(ctx, &r_ref, r_cx, q_cy, &left_p, &right_p);
            cell.symbols.push(rsym);
            cell.wires.push(SchWire {
                a: (x_cursor, q_cy),
                b: (r_cx - 4, q_cy),
                net: drv_net.clone(),
            });
            cell.labels.push(SchLabel {
                pos: (x_cursor, q_cy),
                text: drv_net.clone(),
                dir: LabelDir::Left,
                cross_ref: None,
                badge: ctx.net_badge(&drv_net),
            });
            x_cursor = r_cx + 4;
            // Tap gate_net label on wire between R_ser and Q gate
            let lbl_x = x_cursor + 2;
            cell.wires.push(SchWire {
                a: (x_cursor, q_cy),
                b: (lbl_x, q_cy),
                net: gate_net.clone(),
            });
            cell.wires.push(SchWire {
                a: (lbl_x, q_cy),
                b: (lbl_x, q_cy - 2),
                net: gate_net.clone(),
            });
            cell.labels.push(SchLabel {
                pos: (lbl_x, q_cy - 2),
                text: gate_net.clone(),
                dir: LabelDir::Left,
                cross_ref: None,
                badge: ctx.net_badge(&gate_net),
            });
            x_cursor = lbl_x;
        } else {
            // Direct gate net label entering from the left
            cell.labels.push(SchLabel {
                pos: (x_cursor, q_cy),
                text: gate_net.clone(),
                dir: LabelDir::Left,
                cross_ref: None,
                badge: ctx.net_badge(&gate_net),
            });
        }

        let mut gnd_x_min = i32::MAX;
        let mut gnd_x_max = i32::MIN;

        // Optional vertical gate pulldown resistor hanging off gate wire
        if let Some((r_ref, top_p, bot_p, pd_gnd)) = gate_pd {
            let x_pd = x_cursor + 4;
            let pd_cy = q_cy + 6; // top tip = 26, bot tip = 34, y_gnd = 36
            let rsym = place_2pin_vertical(ctx, &r_ref, x_pd, pd_cy, &top_p, &bot_p);
            cell.symbols.push(rsym);
            cell.wires.push(SchWire {
                a: (x_cursor, q_cy),
                b: (x_pd, q_cy),
                net: gate_net.clone(),
            });
            cell.wires.push(SchWire {
                a: (x_pd, q_cy),
                b: (x_pd, pd_cy - 4),
                net: gate_net.clone(),
            });
            if pd_gnd == gnd_net {
                cell.wires.push(SchWire {
                    a: (x_pd, pd_cy + 4),
                    b: (x_pd, y_gnd),
                    net: pd_gnd,
                });
                gnd_x_min = gnd_x_min.min(x_pd);
                gnd_x_max = gnd_x_max.max(x_pd);
            } else {
                cell.wires.push(SchWire {
                    a: (x_pd, pd_cy + 4),
                    b: (x_pd, pd_cy + 6),
                    net: pd_gnd.clone(),
                });
                let pref = ctx.next_pwr_ref();
                cell.power_ports.push(SchPowerPort {
                    refdes: pref,
                    net: pd_gnd,
                    pos: (x_pd, pd_cy + 6),
                    is_gnd: true,
                    up: false,
                });
            }
            x_cursor = x_pd;
        }

        // Place N-channel MOSFET symbol Q
        let q_cx = x_cursor + 10;
        let q_sym = place_mosfet(ctx, q_ref, q_cx, q_cy, &g_pad, &d_pad, &s_pad);
        cell.symbols.push(q_sym);
        // Gate wire into Q.G at (q_cx - 4, q_cy)
        cell.wires.push(SchWire {
            a: (x_cursor, q_cy),
            b: (q_cx - 4, q_cy),
            net: gate_net.clone(),
        });
        // Source wire from Q.S at (q_cx + 2, q_cy + 4) down to y_gnd
        let x_d = q_cx + 2;
        cell.wires.push(SchWire {
            a: (x_d, q_cy + 4),
            b: (x_d, y_gnd),
            net: gnd_net.clone(),
        });
        gnd_x_min = gnd_x_min.min(x_d);
        gnd_x_max = gnd_x_max.max(x_d);

        // Drain node at (x_d, y_drain): ALWAYS emit SchLabel(drain_net) for KiCad --schematic-parity!
        cell.wires.push(SchWire {
            a: (x_d, y_drain),
            b: (x_d - 2, y_drain),
            net: drain_net.clone(),
        });
        cell.labels.push(SchLabel {
            pos: (x_d - 2, y_drain),
            text: drain_net.clone(),
            dir: LabelDir::Left,
            cross_ref: None,
            badge: ctx.net_badge(&drain_net),
        });

        let supply_rail = flyback_d
            .as_ref()
            .map(|(_, _, _, r)| r.clone())
            .or_else(|| load_conn.as_ref().map(|(_, _, _, r)| r.clone()));

        // Flyback diode (vertical, cathode UP to supply_rail, anode DOWN to drain_net)
        let mut has_flyback = false;
        if let Some((d_ref, k_pad, a_pad, d_rail)) = flyback_d {
            has_flyback = true;
            let mut dsym = place_2pin_vertical(ctx, &d_ref, x_d, load_cy, &k_pad, &a_pad);
            // Guarantee cathode-up rendering across SVG/PNG/KiCad even on alias-less KiCad D_* footprints.
            for p in &mut dsym.pins {
                if p.side == PinSide::Top && p.display_name == p.pad_id {
                    p.display_name = "K".into();
                } else if p.side == PinSide::Bottom && p.display_name == p.pad_id {
                    p.display_name = "A".into();
                }
            }
            cell.symbols.push(dsym);
            cell.wires.push(SchWire {
                a: (x_d, y_rail),
                b: (x_d, load_cy - 4),
                net: d_rail,
            });
            cell.wires.push(SchWire {
                a: (x_d, load_cy + 4),
                b: (x_d, y_drain),
                net: drain_net.clone(),
            });
        }

        // Optional 2-pin load / motor connector in parallel with flyback diode
        let mut rail_max_x = x_d;
        if let Some((l_ref, p_pad, n_pad, l_rail)) = load_conn {
            let l_wire_x = if has_flyback { x_d + 14 } else { x_d + 4 };
            rail_max_x = l_wire_x;
            if ctx.style(&l_ref) == SymbolStyle::Inductor {
                let lsym = place_2pin_vertical(ctx, &l_ref, l_wire_x, load_cy, &p_pad, &n_pad);
                cell.symbols.push(lsym);
                cell.wires.push(SchWire {
                    a: (l_wire_x, y_rail),
                    b: (l_wire_x, load_cy - 4),
                    net: l_rail.clone(),
                });
                cell.wires.push(SchWire {
                    a: (l_wire_x, load_cy + 4),
                    b: (l_wire_x, y_drain),
                    net: drain_net.clone(),
                });
            } else {
                // Compact 2-pin ConnectorBox (Left pins: top = supply rail, bottom = drain net)
                let box_x = l_wire_x + 6;
                let box_y = load_cy - 2;
                let comp = ctx.comp(&l_ref);
                let mut lpins = Vec::with_capacity(2);
                for (idx, (pid, net_s)) in [(&p_pad, &l_rail), (&n_pad, &drain_net)]
                    .into_iter()
                    .enumerate()
                {
                    if let Some(pad) = comp.pads.iter().find(|p| p.id == *pid) {
                        let (pt, is_nc) = ctx.effective_pin_type(comp, pad, Some(net_s.as_str()));
                        let py = box_y + 2 + (idx as i32) * 2;
                        lpins.push(SchPin {
                            pad_id: pad.id.clone(),
                            display_name: pad_display_name(comp, &pad.id),
                            pin_type: pt,
                            side: PinSide::Left,
                            tip_pos: (box_x - 4, py),
                            body_pos: (box_x, py),
                            net: if is_nc { None } else { Some(net_s.clone()) },
                            is_nc,
                        });
                    }
                }
                let max_d = lpins.iter().map(|p| p.display_name.len()).max().unwrap_or(1);
                let bw = ceil_100mil((text_width_steps(max_d, 115) + 4).max(8));
                let body_rect = SchRect::new(box_x, box_y, box_x + bw, box_y + 6);
                let pos = (ceil_100mil(box_x + bw / 2), box_y + 3);
                let lsym = ctx.make_symbol(comp, SymbolStyle::ConnectorBox, false, pos, body_rect, lpins);
                cell.symbols.push(lsym);
                // Wire P pin up to y_rail, N pin down to y_drain
                let py_top = box_y + 2;
                let py_bot = box_y + 4;
                cell.wires.push(SchWire {
                    a: (l_wire_x, py_top),
                    b: (box_x - 4, py_top),
                    net: l_rail.clone(),
                });
                cell.wires.push(SchWire {
                    a: (l_wire_x, y_rail),
                    b: (l_wire_x, py_top),
                    net: l_rail.clone(),
                });
                cell.wires.push(SchWire {
                    a: (l_wire_x, py_bot),
                    b: (box_x - 4, py_bot),
                    net: drain_net.clone(),
                });
                cell.wires.push(SchWire {
                    a: (l_wire_x, py_bot),
                    b: (l_wire_x, y_drain),
                    net: drain_net.clone(),
                });
            }
            // Horizontal drain node tie (x_d, y_drain) -> (l_wire_x, y_drain)
            cell.wires.push(SchWire {
                a: (x_d, y_drain),
                b: (l_wire_x, y_drain),
                net: drain_net.clone(),
            });
            // Horizontal top supply rail bus (x_d, y_rail) -> (l_wire_x, y_rail)
            if has_flyback {
                cell.wires.push(SchWire {
                    a: (x_d, y_rail),
                    b: (l_wire_x, y_rail),
                    net: l_rail,
                });
            }
        }

        // Single upward supply rail power port at top of channel
        if let Some(srail) = supply_rail {
            let port_x = if has_flyback { x_d } else { rail_max_x };
            cell.wires.push(SchWire {
                a: (port_x, y_rail),
                b: (port_x, y_rail - 2),
                net: srail.clone(),
            });
            let pref = ctx.next_pwr_ref();
            cell.power_ports.push(SchPowerPort {
                refdes: pref,
                net: srail,
                pos: (port_x, y_rail - 2),
                is_gnd: false,
                up: true,
            });
        }

        // Shared bottom ground bus into ONE clean GND symbol
        if gnd_x_min < gnd_x_max {
            cell.wires.push(SchWire {
                a: (gnd_x_min, y_gnd),
                b: (gnd_x_max, y_gnd),
                net: gnd_net.clone(),
            });
        }
        let gx = if gnd_x_min == gnd_x_max {
            gnd_x_min
        } else {
            ceil_100mil((gnd_x_min + gnd_x_max) / 2).clamp(gnd_x_min, gnd_x_max)
        };
        cell.wires.push(SchWire {
            a: (gx, y_gnd),
            b: (gx, y_gnd + 2),
            net: gnd_net.clone(),
        });
        let pref = ctx.next_pwr_ref();
        cell.power_ports.push(SchPowerPort {
            refdes: pref,
            net: gnd_net,
            pos: (gx, y_gnd + 2),
            is_gnd: true,
            up: false,
        });

        built.push((cell, explicit_zone.is_some()));
    }

    // Place <= 2 MOSFET channels in PowerSupply, or > 2 (e.g. 4-channel motor drivers) in InterfacesDebug.
    let default_zone = if built.len() <= 2 {
        ZoneKind::PowerSupply
    } else {
        ZoneKind::InterfacesDebug
    };
    for (mut cell, has_explicit) in built {
        if !has_explicit {
            cell.zone = default_zone;
        }
        cells.push(cell);
    }
}

#[derive(Eq, PartialEq)]
struct ReverseStr<'a>(&'a str);
impl Ord for ReverseStr<'_> {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        other.0.cmp(self.0)
    }
}
impl PartialOrd for ReverseStr<'_> {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

#[inline(never)]
fn build_crystal_cells(
    ctx: &mut SchCtx<'_>,
    all_refs: &[String],
    claimed: &mut [bool],
    cells: &mut Vec<LocalCell>,
) {
    for (ri, r) in all_refs.iter().enumerate() {
        if claimed[ri] || ctx.style(r) != SymbolStyle::Crystal {
            continue;
        }
        let comp = ctx.comp(r);
        let copper_pads = comp.pads.iter().filter(|p| p.has_copper()).count();
        let x1_pad = comp_alias_pads(comp, "X1")
            .into_iter()
            .next()
            .unwrap_or_else(|| {
                comp.pads
                    .iter()
                    .find(|p| p.has_copper())
                    .map(|p| p.id.clone())
                    .unwrap_or_else(|| "1".into())
            });
        let x2_pad = comp_alias_pads(comp, "X2")
            .into_iter()
            .next()
            .unwrap_or_else(|| {
                if copper_pads >= 4
                    && comp
                        .pads
                        .iter()
                        .any(|p| p.has_copper() && p.id == "3" && p.id != x1_pad)
                {
                    "3".into()
                } else if comp
                    .pads
                    .iter()
                    .any(|p| p.has_copper() && p.id == "2" && p.id != x1_pad)
                {
                    "2".into()
                } else {
                    comp.pads
                        .iter()
                        .find(|p| p.has_copper() && p.id != x1_pad)
                        .map(|p| p.id.clone())
                        .unwrap_or_else(|| "2".into())
                }
            });
        let x1_explicit_nc = comp
            .pads
            .iter()
            .find(|p| p.id == x1_pad)
            .is_some_and(|p| comp.nc_pads.contains(&p.id) || p.pin_type == PinType::Nc);
        let x2_explicit_nc = comp
            .pads
            .iter()
            .find(|p| p.id == x2_pad)
            .is_some_and(|p| comp.nc_pads.contains(&p.id) || p.pin_type == PinType::Nc);
        let n1 = if x1_explicit_nc {
            None
        } else {
            ctx.pad_net(r, &x1_pad).map(|s| s.to_string())
        };
        let n2 = if x2_explicit_nc {
            None
        } else {
            ctx.pad_net(r, &x2_pad).map(|s| s.to_string())
        };
        if n1.is_none() && n2.is_none() {
            continue;
        }
        claimed[ri] = true;

        let find_load_cap =
            |osc_net: &Option<String>, claimed: &mut [bool]| -> Option<(String, String)> {
                let target = osc_net.as_deref()?;
                for (ci, c) in all_refs.iter().enumerate() {
                    if claimed[ci] || ctx.style(c) != SymbolStyle::Capacitor {
                        continue;
                    }
                    if let Some((_, cn0, _, cn1)) = comp_two_pin_nets(ctx, c) {
                        if cn0 == Some(target) && cn1.is_some_and(BoardState::is_ground_net_name) {
                            claimed[ci] = true;
                            return Some((c.clone(), cn1.unwrap().to_string()));
                        }
                        if cn1 == Some(target) && cn0.is_some_and(BoardState::is_ground_net_name) {
                            claimed[ci] = true;
                            return Some((c.clone(), cn0.unwrap().to_string()));
                        }
                    }
                }
                None
            };
        let c1 = find_load_cap(&n1, claimed);
        let c2 = find_load_cap(&n2, claimed);

        let zone = comp
            .sch_group
            .as_deref()
            .and_then(ZoneKind::from_group_hint)
            .unwrap_or(ZoneKind::McuCore);
        let mut cell = LocalCell::new(zone, format!("20_xtal_{}", r), None);
        let cx = 14;
        let cy = 6;
        let y_gnd = 20;

        // Place crystal symbol (X1 Left, X2 Right, extra pads Bottom)
        let mut xtal_pins = Vec::new();
        let mut has_x1_pad = false;
        let mut has_x2_pad = false;
        for (pid, side, tip, body) in [
            (x1_pad.as_str(), PinSide::Left, (cx - 4, cy), (cx - 2, cy)),
            (x2_pad.as_str(), PinSide::Right, (cx + 4, cy), (cx + 2, cy)),
        ] {
            if let Some(pad) = comp.pads.iter().find(|p| p.id == pid) {
                if side == PinSide::Left {
                    has_x1_pad = true;
                } else {
                    has_x2_pad = true;
                }
                let net = ctx.pad_net(r, pid).map(|s| s.to_string());
                let (pt, is_nc) = ctx.effective_pin_type(comp, pad, net.as_deref());
                xtal_pins.push(SchPin {
                    pad_id: pad.id.clone(),
                    display_name: pad_display_name(comp, &pad.id),
                    pin_type: pt,
                    side,
                    tip_pos: tip,
                    body_pos: body,
                    net: if is_nc { None } else { net },
                    is_nc,
                });
            }
        }
        let extra_pads: Vec<&Pad> = comp
            .pads
            .iter()
            .filter(|p| p.has_copper() && p.id != x1_pad && p.id != x2_pad)
            .collect();

        // Resolve crystal cell's actual shared ground net name (never hardcode "GND").
        let xtal_gnd_net: Option<String> = extra_pads
            .iter()
            .find_map(|gp| {
                let explicit_nc = comp.nc_pads.contains(&gp.id) || gp.pin_type == PinType::Nc;
                if explicit_nc {
                    return None;
                }
                ctx.pad_net(r, &gp.id)
                    .filter(|n| BoardState::is_ground_net_name(n))
                    .map(|s| s.to_string())
            })
            .or_else(|| c1.as_ref().map(|(_, g)| g.clone()))
            .or_else(|| c2.as_ref().map(|(_, g)| g.clone()));

        let mut gnd_x_min = i32::MAX;
        let mut gnd_x_max = i32::MIN;
        let mut extra_sig_idx = 0i32;
        for (idx, gp) in extra_pads.iter().enumerate() {
            let gx = if extra_pads.len() == 1 {
                cx
            } else if extra_pads.len() == 2 {
                if idx == 0 { cx - 2 } else { cx + 2 }
            } else {
                cx - 2 + (idx as i32) * 2
            };
            let net = ctx.pad_net(r, &gp.id).map(|s| s.to_string());
            let (pt, is_nc) = ctx.effective_pin_type(comp, gp, net.as_deref());
            let tip = (gx, cy + 4);
            let eff_net = if is_nc { None } else { net };
            xtal_pins.push(SchPin {
                pad_id: gp.id.clone(),
                display_name: pad_display_name(comp, &gp.id),
                pin_type: pt,
                side: PinSide::Bottom,
                tip_pos: tip,
                body_pos: (gx, cy + 2),
                net: eff_net.clone(),
                is_nc,
            });
            if is_nc || eff_net.is_none() {
                cell.no_connects.push(SchNoConnect { pos: tip });
            } else if let Some(gn) = eff_net {
                if BoardState::is_ground_net_name(&gn)
                    && xtal_gnd_net.as_deref() == Some(gn.as_str())
                {
                    cell.wires.push(SchWire {
                        a: tip,
                        b: (gx, y_gnd),
                        net: gn,
                    });
                    gnd_x_min = gnd_x_min.min(gx);
                    gnd_x_max = gnd_x_max.max(gx);
                } else if BoardState::is_ground_net_name(&gn) {
                    let ep = (gx, tip.1 + 2);
                    cell.wires.push(SchWire {
                        a: tip,
                        b: ep,
                        net: gn.clone(),
                    });
                    let pref = ctx.next_pwr_ref();
                    cell.power_ports.push(SchPowerPort {
                        refdes: pref,
                        net: gn,
                        pos: ep,
                        is_gnd: true,
                        up: false,
                    });
                } else if ctx.is_power_rail(&gn) {
                    let ep = (gx, tip.1 + 2);
                    cell.wires.push(SchWire {
                        a: tip,
                        b: ep,
                        net: gn.clone(),
                    });
                    let pref = ctx.next_pwr_ref();
                    cell.power_ports.push(SchPowerPort {
                        refdes: pref,
                        net: gn,
                        pos: ep,
                        is_gnd: false,
                        up: true,
                    });
                } else {
                    let ey = tip.1 + 2 + extra_sig_idx * 2;
                    extra_sig_idx += 1;
                    let (dir, dx) = if gx > cx {
                        (LabelDir::Right, 2)
                    } else {
                        (LabelDir::Left, -2)
                    };
                    let ep = (gx + dx, ey);
                    cell.wires.push(SchWire {
                        a: tip,
                        b: (gx, ey),
                        net: gn.clone(),
                    });
                    cell.wires.push(SchWire {
                        a: (gx, ey),
                        b: ep,
                        net: gn.clone(),
                    });
                    cell.labels.push(SchLabel {
                        pos: ep,
                        text: gn.clone(),
                        dir,
                        cross_ref: None,
                        badge: ctx.net_badge(&gn),
                    });
                }
            }
        }
        let body = SchRect::new(cx - 2, cy - 2, cx + 2, cy + 2);
        cell.symbols
            .push(ctx.make_symbol(comp, SymbolStyle::Crystal, false, (cx, cy), body, xtal_pins));

        // Left load cap & OSC_IN label (or SchNoConnect if X1 is NC/unconnected/degree-1)
        if let Some(ref on1) = n1 {
            let cap_x = cx - 8;
            cell.wires.push(SchWire {
                a: (cx - 4, cy),
                b: (cap_x - 2, cy),
                net: on1.clone(),
            });
            cell.labels.push(SchLabel {
                pos: (cap_x - 2, cy),
                text: on1.clone(),
                dir: LabelDir::Left,
                cross_ref: None,
                badge: ctx.net_badge(on1),
            });
            if let Some((cref, cap_gnd)) = c1 {
                let (p0, cn0, p1, _) = comp_two_pin_nets(ctx, &cref).unwrap();
                let (tp, bp) = if cn0.is_some_and(BoardState::is_ground_net_name) {
                    (p1, p0)
                } else {
                    (p0, p1)
                };
                let ccy = (cy + y_gnd) / 2;
                let csym = place_2pin_vertical(ctx, &cref, cap_x, ccy, &tp, &bp);
                cell.wires.push(SchWire {
                    a: (cap_x, cy),
                    b: (cap_x, ccy - 4),
                    net: on1.clone(),
                });
                if xtal_gnd_net.as_deref() == Some(cap_gnd.as_str()) {
                    cell.wires.push(SchWire {
                        a: (cap_x, ccy + 4),
                        b: (cap_x, y_gnd),
                        net: cap_gnd,
                    });
                    gnd_x_min = gnd_x_min.min(cap_x);
                    gnd_x_max = gnd_x_max.max(cap_x);
                } else {
                    cell.wires.push(SchWire {
                        a: (cap_x, ccy + 4),
                        b: (cap_x, ccy + 6),
                        net: cap_gnd.clone(),
                    });
                    let pref = ctx.next_pwr_ref();
                    cell.power_ports.push(SchPowerPort {
                        refdes: pref,
                        net: cap_gnd,
                        pos: (cap_x, ccy + 6),
                        is_gnd: true,
                        up: false,
                    });
                }
                cell.symbols.push(csym);
            }
        } else if has_x1_pad {
            cell.no_connects.push(SchNoConnect { pos: (cx - 4, cy) });
        }

        // Right load cap & OSC_OUT label (or SchNoConnect if X2 is NC/unconnected/degree-1)
        if let Some(ref on2) = n2 {
            let cap_x = cx + 8;
            cell.wires.push(SchWire {
                a: (cx + 4, cy),
                b: (cap_x + 2, cy),
                net: on2.clone(),
            });
            cell.labels.push(SchLabel {
                pos: (cap_x + 2, cy),
                text: on2.clone(),
                dir: LabelDir::Right,
                cross_ref: None,
                badge: ctx.net_badge(on2),
            });
            if let Some((cref, cap_gnd)) = c2 {
                let (p0, cn0, p1, _) = comp_two_pin_nets(ctx, &cref).unwrap();
                let (tp, bp) = if cn0.is_some_and(BoardState::is_ground_net_name) {
                    (p1, p0)
                } else {
                    (p0, p1)
                };
                let ccy = (cy + y_gnd) / 2;
                let csym = place_2pin_vertical(ctx, &cref, cap_x, ccy, &tp, &bp);
                cell.wires.push(SchWire {
                    a: (cap_x, cy),
                    b: (cap_x, ccy - 4),
                    net: on2.clone(),
                });
                if xtal_gnd_net.as_deref() == Some(cap_gnd.as_str()) {
                    cell.wires.push(SchWire {
                        a: (cap_x, ccy + 4),
                        b: (cap_x, y_gnd),
                        net: cap_gnd,
                    });
                    gnd_x_min = gnd_x_min.min(cap_x);
                    gnd_x_max = gnd_x_max.max(cap_x);
                } else {
                    cell.wires.push(SchWire {
                        a: (cap_x, ccy + 4),
                        b: (cap_x, ccy + 6),
                        net: cap_gnd.clone(),
                    });
                    let pref = ctx.next_pwr_ref();
                    cell.power_ports.push(SchPowerPort {
                        refdes: pref,
                        net: cap_gnd,
                        pos: (cap_x, ccy + 6),
                        is_gnd: true,
                        up: false,
                    });
                }
                cell.symbols.push(csym);
            }
        } else if has_x2_pad {
            cell.no_connects.push(SchNoConnect { pos: (cx + 4, cy) });
        }

        // Shared ground rail into ONE ground triangle ONLY if at least one ground wire landed on y_gnd!
        if gnd_x_min <= gnd_x_max {
            if let Some(gnet) = xtal_gnd_net {
                if gnd_x_min < gnd_x_max {
                    cell.wires.push(SchWire {
                        a: (gnd_x_min, y_gnd),
                        b: (gnd_x_max, y_gnd),
                        net: gnet.clone(),
                    });
                }
                let gx = if gnd_x_min == gnd_x_max {
                    gnd_x_min
                } else {
                    ceil_100mil((gnd_x_min + gnd_x_max) / 2).clamp(gnd_x_min, gnd_x_max)
                };
                cell.wires.push(SchWire {
                    a: (gx, y_gnd),
                    b: (gx, y_gnd + 2),
                    net: gnet.clone(),
                });
                let pref = ctx.next_pwr_ref();
                cell.power_ports.push(SchPowerPort {
                    refdes: pref,
                    net: gnet,
                    pos: (gx, y_gnd + 2),
                    is_gnd: true,
                    up: false,
                });
            }
        }

        cells.push(cell);
    }
}

#[inline(never)]
fn build_button_pull_cells(
    ctx: &mut SchCtx<'_>,
    all_refs: &[String],
    claimed: &mut [bool],
    cells: &mut Vec<LocalCell>,
) {
    for (swi, sw) in all_refs.iter().enumerate() {
        if claimed[swi] || ctx.style(sw) != SymbolStyle::Switch {
            continue;
        }
        let comp = ctx.comp(sw);
        // Find signal pad & ground pad among wired copper pads
        let mut sig_pad: Option<(String, String)> = None;
        let mut gnd_pad: Option<(String, String)> = None;
        for pad in comp.pads.iter().filter(|p| p.has_copper()) {
            if let Some(n) = ctx.pad_net(sw, &pad.id) {
                if BoardState::is_ground_net_name(n) {
                    if gnd_pad.is_none() {
                        gnd_pad = Some((pad.id.clone(), n.to_string()));
                    }
                } else if sig_pad.is_none() {
                    sig_pad = Some((pad.id.clone(), n.to_string()));
                }
            }
        }
        let (Some((sp_id, sig_net)), Some((gp_id, gnd_net))) = (sig_pad, gnd_pad) else {
            continue;
        };
        claimed[swi] = true;

        // Look for an unclaimed pull-up resistor bridging power_rail <-> sig_net
        let mut pull_r: Option<(String, String, String, String)> = None;
        for (ri, r) in all_refs.iter().enumerate() {
            if claimed[ri] || ctx.style(r) != SymbolStyle::Resistor {
                continue;
            }
            if let Some((p0, n0, p1, n1)) = comp_two_pin_nets(ctx, r) {
                if n0 == Some(sig_net.as_str()) && n1.is_some_and(|n| ctx.is_power_rail(n)) {
                    claimed[ri] = true;
                    pull_r = Some((r.clone(), p1, p0, n1.unwrap().to_string()));
                    break;
                } else if n1 == Some(sig_net.as_str()) && n0.is_some_and(|n| ctx.is_power_rail(n)) {
                    claimed[ri] = true;
                    pull_r = Some((r.clone(), p0, p1, n0.unwrap().to_string()));
                    break;
                }
            }
        }

        let zone = comp
            .sch_group
            .as_deref()
            .and_then(ZoneKind::from_group_hint)
            .unwrap_or(ZoneKind::McuCore);
        let mut cell = LocalCell::new(zone, format!("25_btn_{}", sw), None);
        let cx = 6;

        let sw_cy = if let Some((r_ref, top_p, bot_p, rail)) = pull_r {
            let r_cy = 10;
            let rsym = place_2pin_vertical(ctx, &r_ref, cx, r_cy, &top_p, &bot_p);
            cell.wires.push(SchWire {
                a: (cx, r_cy - 4),
                b: (cx, r_cy - 6),
                net: rail.clone(),
            });
            let pref = ctx.next_pwr_ref();
            cell.power_ports.push(SchPowerPort {
                refdes: pref,
                net: rail,
                pos: (cx, r_cy - 6),
                is_gnd: false,
                up: true,
            });
            cell.symbols.push(rsym);
            let node_y = r_cy + 6;
            cell.wires.push(SchWire {
                a: (cx, r_cy + 4),
                b: (cx, node_y + 2),
                net: sig_net.clone(),
            });
            cell.wires.push(SchWire {
                a: (cx, node_y),
                b: (cx - 4, node_y),
                net: sig_net.clone(),
            });
            cell.labels.push(SchLabel {
                pos: (cx - 4, node_y),
                text: sig_net.clone(),
                dir: LabelDir::Left,
                cross_ref: None,
                badge: ctx.net_badge(&sig_net),
            });
            node_y + 6
        } else {
            let node_y = 6;
            cell.wires.push(SchWire {
                a: (cx, node_y),
                b: (cx - 4, node_y),
                net: sig_net.clone(),
            });
            cell.labels.push(SchLabel {
                pos: (cx - 4, node_y),
                text: sig_net.clone(),
                dir: LabelDir::Left,
                cross_ref: None,
                badge: ctx.net_badge(&sig_net),
            });
            node_y + 4
        };

        let sw_sym = place_2pin_vertical(ctx, sw, cx, sw_cy, &sp_id, &gp_id);
        let mut extra_port_idx = 0i32;
        for p in &sw_sym.pins {
            if p.side != PinSide::Right {
                if p.is_nc {
                    cell.no_connects.push(SchNoConnect { pos: p.tip_pos });
                }
                continue;
            }
            if p.is_nc || p.net.is_none() {
                cell.no_connects.push(SchNoConnect { pos: p.tip_pos });
            } else if let Some(ref n) = p.net {
                if BoardState::is_ground_net_name(n) {
                    let ex = p.tip_pos.0 + 2 + extra_port_idx * 4;
                    extra_port_idx += 1;
                    let gp = (ex, p.tip_pos.1 + 2);
                    cell.wires.push(SchWire {
                        a: p.tip_pos,
                        b: (ex, p.tip_pos.1),
                        net: n.clone(),
                    });
                    cell.wires.push(SchWire {
                        a: (ex, p.tip_pos.1),
                        b: gp,
                        net: n.clone(),
                    });
                    let pref = ctx.next_pwr_ref();
                    cell.power_ports.push(SchPowerPort {
                        refdes: pref,
                        net: n.clone(),
                        pos: gp,
                        is_gnd: true,
                        up: false,
                    });
                } else if ctx.is_power_rail(n) {
                    let ex = p.tip_pos.0 + 2 + extra_port_idx * 4;
                    extra_port_idx += 1;
                    let pp = (ex, p.tip_pos.1 - 2);
                    cell.wires.push(SchWire {
                        a: p.tip_pos,
                        b: (ex, p.tip_pos.1),
                        net: n.clone(),
                    });
                    cell.wires.push(SchWire {
                        a: (ex, p.tip_pos.1),
                        b: pp,
                        net: n.clone(),
                    });
                    let pref = ctx.next_pwr_ref();
                    cell.power_ports.push(SchPowerPort {
                        refdes: pref,
                        net: n.clone(),
                        pos: pp,
                        is_gnd: false,
                        up: true,
                    });
                } else {
                    let ep = (p.tip_pos.0 + 2, p.tip_pos.1);
                    cell.wires.push(SchWire {
                        a: p.tip_pos,
                        b: ep,
                        net: n.clone(),
                    });
                    cell.labels.push(SchLabel {
                        pos: ep,
                        text: n.clone(),
                        dir: LabelDir::Right,
                        cross_ref: None,
                        badge: ctx.net_badge(n),
                    });
                }
            }
        }
        cell.symbols.push(sw_sym);
        cell.wires.push(SchWire {
            a: (cx, sw_cy + 4),
            b: (cx, sw_cy + 6),
            net: gnd_net.clone(),
        });
        let pref = ctx.next_pwr_ref();
        cell.power_ports.push(SchPowerPort {
            refdes: pref,
            net: gnd_net,
            pos: (cx, sw_cy + 6),
            is_gnd: true,
            up: false,
        });

        cells.push(cell);
    }
}

#[inline(never)]
fn build_led_chain_cells(
    ctx: &mut SchCtx<'_>,
    all_refs: &[String],
    claimed: &mut [bool],
    cells: &mut Vec<LocalCell>,
) {
    for (di, d) in all_refs.iter().enumerate() {
        if claimed[di] || ctx.style(d) != SymbolStyle::Led {
            continue;
        }
        let (a_pad, k_pad) = diode_anode_cathode(ctx.comp(d));
        let a_net = ctx.pad_net(d, &a_pad).map(|s| s.to_string());
        let k_net = ctx.pad_net(d, &k_pad).map(|s| s.to_string());

        // Match ONLY degree-2 intermediate net connecting to an unclaimed Resistor!
        let mut matched_r: Option<(usize, String, bool, String, String, Option<String>)> = None;
        for (mid_is_anode, mid_net) in [(true, a_net.as_deref()), (false, k_net.as_deref())] {
            let Some(mn) = mid_net else { continue };
            if ctx.net_degree(mn) != 2 {
                continue;
            }
            for (ri, r) in all_refs.iter().enumerate() {
                if claimed[ri] || ctx.style(r) != SymbolStyle::Resistor {
                    continue;
                }
                if let Some((p0, n0, p1, n1)) = comp_two_pin_nets(ctx, r) {
                    if n0 == Some(mn) {
                        matched_r = Some((ri, r.clone(), mid_is_anode, p1, p0, n1.map(|s| s.to_string())));
                        break;
                    } else if n1 == Some(mn) {
                        matched_r = Some((ri, r.clone(), mid_is_anode, p0, p1, n0.map(|s| s.to_string())));
                        break;
                    }
                }
            }
            if matched_r.is_some() {
                break;
            }
        }

        let Some((ri, r_ref, mid_is_anode, r_outer_pad, r_mid_pad, r_outer_net)) = matched_r else {
            continue;
        };
        claimed[di] = true;
        claimed[ri] = true;

        let zone = ctx
            .comp(d)
            .sch_group
            .as_deref()
            .and_then(ZoneKind::from_group_hint)
            .unwrap_or(ZoneKind::InterfacesDebug);
        let mut cell = LocalCell::new(zone, format!("60_led_{}", d), None);
        let cx = 6;

        if mid_is_anode {
            // Vertical stack: r_outer_net -> R -> mid_net -> LED(A->K) -> k_net
            let r_cy = 10;
            let d_cy = 22;
            let mid_y = 16;
            let mid_net = a_net.unwrap();
            let rsym = place_2pin_vertical(ctx, &r_ref, cx, r_cy, &r_outer_pad, &r_mid_pad);
            let dsym = place_2pin_vertical(ctx, d, cx, d_cy, &a_pad, &k_pad);
            cell.symbols.push(rsym);
            cell.symbols.push(dsym);
            cell.wires.push(SchWire {
                a: (cx, r_cy + 4),
                b: (cx, d_cy - 4),
                net: mid_net.clone(),
            });
            cell.wires.push(SchWire {
                a: (cx, mid_y),
                b: (cx + 2, mid_y),
                net: mid_net.clone(),
            });
            cell.labels.push(SchLabel {
                pos: (cx + 2, mid_y),
                text: mid_net.clone(),
                dir: LabelDir::Right,
                cross_ref: None,
                badge: ctx.net_badge(&mid_net),
            });
            attach_vertical_terminal(ctx, &mut cell, (cx, r_cy - 4), true, r_outer_net.as_deref());
            attach_vertical_terminal(ctx, &mut cell, (cx, d_cy + 4), false, k_net.as_deref());
        } else {
            // Vertical stack: a_net -> LED(A->K) -> mid_net -> R -> r_outer_net
            let d_cy = 10;
            let r_cy = 22;
            let mid_y = 16;
            let mid_net = k_net.unwrap();
            let dsym = place_2pin_vertical(ctx, d, cx, d_cy, &a_pad, &k_pad);
            let rsym = place_2pin_vertical(ctx, &r_ref, cx, r_cy, &r_mid_pad, &r_outer_pad);
            cell.symbols.push(dsym);
            cell.symbols.push(rsym);
            cell.wires.push(SchWire {
                a: (cx, d_cy + 4),
                b: (cx, r_cy - 4),
                net: mid_net.clone(),
            });
            cell.wires.push(SchWire {
                a: (cx, mid_y),
                b: (cx + 2, mid_y),
                net: mid_net.clone(),
            });
            cell.labels.push(SchLabel {
                pos: (cx + 2, mid_y),
                text: mid_net.clone(),
                dir: LabelDir::Right,
                cross_ref: None,
                badge: ctx.net_badge(&mid_net),
            });
            attach_vertical_terminal(ctx, &mut cell, (cx, d_cy - 4), true, a_net.as_deref());
            attach_vertical_terminal(ctx, &mut cell, (cx, r_cy + 4), false, r_outer_net.as_deref());
        }

        cells.push(cell);
    }
}

#[inline(never)]
fn attach_vertical_terminal(
    ctx: &mut SchCtx<'_>,
    cell: &mut LocalCell,
    tip: (i32, i32),
    is_top: bool,
    net: Option<&str>,
) {
    let Some(n) = net else {
        cell.no_connects.push(SchNoConnect { pos: tip });
        return;
    };
    let dy = if is_top { -2 } else { 2 };
    if BoardState::is_ground_net_name(n) {
        let ep = (tip.0, tip.1 + dy);
        cell.wires.push(SchWire {
            a: tip,
            b: ep,
            net: n.to_string(),
        });
        let pref = ctx.next_pwr_ref();
        cell.power_ports.push(SchPowerPort {
            refdes: pref,
            net: n.to_string(),
            pos: ep,
            is_gnd: true,
            up: false,
        });
    } else if ctx.is_power_rail(n) {
        let ep = (tip.0, tip.1 + dy);
        cell.wires.push(SchWire {
            a: tip,
            b: ep,
            net: n.to_string(),
        });
        let pref = ctx.next_pwr_ref();
        cell.power_ports.push(SchPowerPort {
            refdes: pref,
            net: n.to_string(),
            pos: ep,
            is_gnd: false,
            up: true,
        });
    } else {
        let elbow = (tip.0, tip.1 + dy);
        let ep = (tip.0 - 2, elbow.1);
        cell.wires.push(SchWire {
            a: tip,
            b: elbow,
            net: n.to_string(),
        });
        cell.wires.push(SchWire {
            a: elbow,
            b: ep,
            net: n.to_string(),
        });
        cell.labels.push(SchLabel {
            pos: ep,
            text: n.to_string(),
            dir: LabelDir::Left,
            cross_ref: None,
            badge: ctx.net_badge(n),
        });
    }
}

#[inline(never)]
fn build_series_bridge_cells(
    ctx: &mut SchCtx<'_>,
    all_refs: &[String],
    claimed: &mut [bool],
    cells: &mut Vec<LocalCell>,
) {
    // Runs BEFORE PullBankCell!
    // Matches pairs like R_SHNT (ISENSE <-> GND) + R_GAIN (ISENSE <-> ISENSE_FILT).
    for (si, r_ser) in all_refs.iter().enumerate() {
        if claimed[si] || ctx.style(r_ser) != SymbolStyle::Resistor {
            continue;
        }
        let Some((sp0, sn0, sp1, sn1)) = comp_two_pin_nets(ctx, r_ser) else {
            continue;
        };
        let (Some(n0), Some(n1)) = (sn0, sn1) else {
            continue;
        };
        let is_sig = |n: &str| !BoardState::is_ground_net_name(n) && !ctx.is_power_rail(n);
        if !is_sig(n0) || !is_sig(n1) || n0 == n1 {
            continue;
        }

        // Find an unclaimed shunt resistor sharing n0 or n1 and going to GND.
        struct BridgeMatch {
            sh_idx: usize,
            r_sh: String,
            shared: String,
            out_net: String,
            ser_l_pad: String,
            ser_r_pad: String,
            sh_top: String,
            sh_bot: String,
            gnd_net: String,
        }
        let mut shunt: Option<BridgeMatch> = None;
        for (hi, r_sh) in all_refs.iter().enumerate() {
            if hi == si || claimed[hi] || ctx.style(r_sh) != SymbolStyle::Resistor {
                continue;
            }
            let Some((hp0, hn0, hp1, hn1)) = comp_two_pin_nets(ctx, r_sh) else {
                continue;
            };
            let touches_n0 = (hn0 == Some(n0) && hn1.is_some_and(BoardState::is_ground_net_name))
                || (hn1 == Some(n0) && hn0.is_some_and(BoardState::is_ground_net_name));
            let touches_n1 = (hn0 == Some(n1) && hn1.is_some_and(BoardState::is_ground_net_name))
                || (hn1 == Some(n1) && hn0.is_some_and(BoardState::is_ground_net_name));
            let (shared, other, ser_l_pad, ser_r_pad) = if touches_n0 {
                (n0.to_string(), n1.to_string(), sp0.clone(), sp1.clone())
            } else if touches_n1 {
                (n1.to_string(), n0.to_string(), sp1.clone(), sp0.clone())
            } else {
                continue;
            };
            let (sh_top, sh_bot, gnd_name) = if hn0.is_some_and(BoardState::is_ground_net_name) {
                (hp1, hp0, hn0.unwrap().to_string())
            } else {
                (hp0, hp1, hn1.unwrap().to_string())
            };
            shunt = Some(BridgeMatch {
                sh_idx: hi,
                r_sh: r_sh.clone(),
                shared,
                out_net: other,
                ser_l_pad,
                ser_r_pad,
                sh_top,
                sh_bot,
                gnd_net: gnd_name,
            });
            break;
        }

        let Some(BridgeMatch {
            sh_idx,
            r_sh,
            shared: shared_net,
            out_net,
            ser_l_pad,
            ser_r_pad,
            sh_top,
            sh_bot,
            gnd_net,
        }) = shunt
        else {
            continue;
        };
        claimed[si] = true;
        claimed[sh_idx] = true;

        let zone = ctx
            .comp(r_ser)
            .sch_group
            .as_deref()
            .and_then(ZoneKind::from_group_hint)
            .unwrap_or(ZoneKind::AnalogSensors);
        let mut cell = LocalCell::new(zone, format!("30_bridge_{}", r_sh), None);

        let jx = 8;
        let jy = 6;
        // Left label -> junction (jx, jy) -> horizontal R_GAIN -> Right label
        cell.wires.push(SchWire {
            a: (jx - 4, jy),
            b: (jx + 4, jy),
            net: shared_net.clone(),
        });
        cell.labels.push(SchLabel {
            pos: (jx - 4, jy),
            text: shared_net.clone(),
            dir: LabelDir::Left,
            cross_ref: None,
            badge: ctx.net_badge(&shared_net),
        });
        let ser_sym = place_2pin_horizontal(ctx, r_ser, jx + 8, jy, &ser_l_pad, &ser_r_pad);
        cell.symbols.push(ser_sym);
        cell.wires.push(SchWire {
            a: (jx + 12, jy),
            b: (jx + 16, jy),
            net: out_net.clone(),
        });
        cell.labels.push(SchLabel {
            pos: (jx + 16, jy),
            text: out_net.clone(),
            dir: LabelDir::Right,
            cross_ref: None,
            badge: ctx.net_badge(&out_net),
        });

        // Vertical R_SHNT hanging from (jx, jy) -> GND
        let sh_cy = jy + 8;
        let sh_sym = place_2pin_vertical(ctx, &r_sh, jx, sh_cy, &sh_top, &sh_bot);
        cell.symbols.push(sh_sym);
        cell.wires.push(SchWire {
            a: (jx, jy),
            b: (jx, sh_cy - 4),
            net: shared_net,
        });
        cell.wires.push(SchWire {
            a: (jx, sh_cy + 4),
            b: (jx, sh_cy + 6),
            net: gnd_net.clone(),
        });
        let pref = ctx.next_pwr_ref();
        cell.power_ports.push(SchPowerPort {
            refdes: pref,
            net: gnd_net,
            pos: (jx, sh_cy + 6),
            is_gnd: true,
            up: false,
        });

        cells.push(cell);
    }
}

fn is_signal_net(ctx: &SchCtx<'_>, n: &str) -> bool {
    !BoardState::is_ground_net_name(n) && !ctx.is_power_rail(n)
}

/// Direct-wired `VoltageDividerCell` (`R_top + R_bot + optional C_filt`) and
/// `RcFilterCell` (`R_pull + C_filt` on a low-degree signal net such as `EN` reset).
#[inline(never)]
fn build_divider_and_rc_cells(
    ctx: &mut SchCtx<'_>,
    all_refs: &[String],
    claimed: &mut [bool],
    cells: &mut Vec<LocalCell>,
) {
    // ---- Part A: VoltageDividerCell (R_top: supply/input <-> mid, R_bot: mid <-> GND, optional C_filt: mid <-> GND) ----
    for (ti, r_top) in all_refs.iter().enumerate() {
        if claimed[ti] || ctx.style(r_top) != SymbolStyle::Resistor {
            continue;
        }
        let Some((tp0, tn0, tp1, tn1)) = comp_two_pin_nets(ctx, r_top) else {
            continue;
        };
        let (Some(na), Some(nb)) = (tn0, tn1) else {
            continue;
        };
        if na == nb || BoardState::is_ground_net_name(na) || BoardState::is_ground_net_name(nb) {
            continue;
        }
        // Prefer power rail as top_net and signal as mid_net; if both are signals, try both orientations.
        let mut cands: Vec<(&str, &str, String, String)> = Vec::new();
        if ctx.is_power_rail(na) && is_signal_net(ctx, nb) {
            cands.push((na, nb, tp0, tp1));
        } else if ctx.is_power_rail(nb) && is_signal_net(ctx, na) {
            cands.push((nb, na, tp1, tp0));
        } else if is_signal_net(ctx, na) && is_signal_net(ctx, nb) {
            cands.push((na, nb, tp0.clone(), tp1.clone()));
            cands.push((nb, na, tp1, tp0));
        } else {
            continue;
        }

        struct DivMatch {
            top_net: String,
            mid_net: String,
            top_p: String,
            mid_p: String,
            bi: usize,
            r_bot: String,
            bot_top_p: String,
            bot_gnd_p: String,
            gnd_net: String,
        }
        let mut matched_div: Option<DivMatch> = None;
        'cand_loop: for (top_n, mid_n, top_p, mid_p) in cands {
            for (bi, r_bot) in all_refs.iter().enumerate() {
                if bi == ti || claimed[bi] || ctx.style(r_bot) != SymbolStyle::Resistor {
                    continue;
                }
                if let Some((bp0, bn0, bp1, bn1)) = comp_two_pin_nets(ctx, r_bot) {
                    if bn0 == Some(mid_n) && bn1.is_some_and(BoardState::is_ground_net_name) {
                        matched_div = Some(DivMatch {
                            top_net: top_n.to_string(),
                            mid_net: mid_n.to_string(),
                            top_p,
                            mid_p,
                            bi,
                            r_bot: r_bot.clone(),
                            bot_top_p: bp0,
                            bot_gnd_p: bp1,
                            gnd_net: bn1.unwrap().to_string(),
                        });
                        break 'cand_loop;
                    } else if bn1 == Some(mid_n) && bn0.is_some_and(BoardState::is_ground_net_name) {
                        matched_div = Some(DivMatch {
                            top_net: top_n.to_string(),
                            mid_net: mid_n.to_string(),
                            top_p,
                            mid_p,
                            bi,
                            r_bot: r_bot.clone(),
                            bot_top_p: bp1,
                            bot_gnd_p: bp0,
                            gnd_net: bn0.unwrap().to_string(),
                        });
                        break 'cand_loop;
                    }
                }
            }
        }

        let Some(DivMatch {
            top_net,
            mid_net,
            top_p,
            mid_p,
            bi,
            r_bot,
            bot_top_p,
            bot_gnd_p,
            gnd_net,
        }) = matched_div
        else {
            continue;
        };
        claimed[ti] = true;
        claimed[bi] = true;

        // Optional filter cap bridging mid_net <-> ground
        let mut c_filt: Option<(String, String, String, String)> = None;
        for (ci, c_ref) in all_refs.iter().enumerate() {
            if claimed[ci] || ctx.style(c_ref) != SymbolStyle::Capacitor {
                continue;
            }
            if let Some((cp0, cn0, cp1, cn1)) = comp_two_pin_nets(ctx, c_ref) {
                if cn0 == Some(mid_net.as_str()) && cn1.is_some_and(BoardState::is_ground_net_name) {
                    claimed[ci] = true;
                    c_filt = Some((c_ref.clone(), cp0, cp1, cn1.unwrap().to_string()));
                    break;
                } else if cn1 == Some(mid_net.as_str())
                    && cn0.is_some_and(BoardState::is_ground_net_name)
                {
                    claimed[ci] = true;
                    c_filt = Some((c_ref.clone(), cp1, cp0, cn0.unwrap().to_string()));
                    break;
                }
            }
        }

        let mid_up = mid_net.to_ascii_uppercase();
        let zone = ctx
            .comp(r_top)
            .sch_group
            .as_deref()
            .and_then(ZoneKind::from_group_hint)
            .or_else(|| {
                if mid_up.contains("SENSE") || mid_up.contains("ADC") || mid_up.contains("AIN") {
                    Some(ZoneKind::AnalogSensors)
                } else {
                    attached_ic_zone(ctx, &mid_net)
                }
            })
            .unwrap_or(ZoneKind::PowerSupply);

        let mut cell = LocalCell::new(zone, format!("32_div_{}", r_top), None);
        let x_r = 6;
        let top_cy = 10;
        let y_mid = 16;
        let bot_cy = 22;
        let y_gnd = 28;

        let tsym = place_2pin_vertical(ctx, r_top, x_r, top_cy, &top_p, &mid_p);
        let bsym = place_2pin_vertical(ctx, &r_bot, x_r, bot_cy, &bot_top_p, &bot_gnd_p);
        cell.symbols.push(tsym);
        cell.symbols.push(bsym);
        attach_vertical_terminal(ctx, &mut cell, (x_r, top_cy - 4), true, Some(&top_net));
        cell.wires.push(SchWire {
            a: (x_r, top_cy + 4),
            b: (x_r, bot_cy - 4),
            net: mid_net.clone(),
        });

        if let Some((c_ref, ct_p, cb_p, cap_gnd)) = c_filt {
            let x_c = x_r + 12;
            let csym = place_2pin_vertical(ctx, &c_ref, x_c, bot_cy, &ct_p, &cb_p);
            cell.symbols.push(csym);
            cell.wires.push(SchWire {
                a: (x_r, y_mid),
                b: (x_c + 2, y_mid),
                net: mid_net.clone(),
            });
            cell.wires.push(SchWire {
                a: (x_c, y_mid),
                b: (x_c, bot_cy - 4),
                net: mid_net.clone(),
            });
            cell.labels.push(SchLabel {
                pos: (x_c + 2, y_mid),
                text: mid_net.clone(),
                dir: LabelDir::Right,
                cross_ref: None,
                badge: ctx.net_badge(&mid_net),
            });
            if cap_gnd == gnd_net {
                cell.wires.push(SchWire {
                    a: (x_r, bot_cy + 4),
                    b: (x_r, y_gnd),
                    net: gnd_net.clone(),
                });
                cell.wires.push(SchWire {
                    a: (x_c, bot_cy + 4),
                    b: (x_c, y_gnd),
                    net: gnd_net.clone(),
                });
                cell.wires.push(SchWire {
                    a: (x_r, y_gnd),
                    b: (x_c, y_gnd),
                    net: gnd_net.clone(),
                });
                let gx = ceil_100mil((x_r + x_c) / 2);
                cell.wires.push(SchWire {
                    a: (gx, y_gnd),
                    b: (gx, y_gnd + 2),
                    net: gnd_net.clone(),
                });
                let pref = ctx.next_pwr_ref();
                cell.power_ports.push(SchPowerPort {
                    refdes: pref,
                    net: gnd_net,
                    pos: (gx, y_gnd + 2),
                    is_gnd: true,
                    up: false,
                });
            } else {
                attach_vertical_terminal(ctx, &mut cell, (x_r, bot_cy + 4), false, Some(&gnd_net));
                attach_vertical_terminal(ctx, &mut cell, (x_c, bot_cy + 4), false, Some(&cap_gnd));
            }
        } else {
            cell.wires.push(SchWire {
                a: (x_r, y_mid),
                b: (x_r + 4, y_mid),
                net: mid_net.clone(),
            });
            cell.labels.push(SchLabel {
                pos: (x_r + 4, y_mid),
                text: mid_net.clone(),
                dir: LabelDir::Right,
                cross_ref: None,
                badge: ctx.net_badge(&mid_net),
            });
            attach_vertical_terminal(ctx, &mut cell, (x_r, bot_cy + 4), false, Some(&gnd_net));
        }

        cells.push(cell);
    }

    // ---- Part B: RcFilterCell (R_pull: power_rail <-> mid, C_filt: mid <-> GND, degree(mid) <= 4) ----
    for (ri, r_pull) in all_refs.iter().enumerate() {
        if claimed[ri] || ctx.style(r_pull) != SymbolStyle::Resistor {
            continue;
        }
        let Some((rp0, rn0, rp1, rn1)) = comp_two_pin_nets(ctx, r_pull) else {
            continue;
        };
        let (rail, mid_net, rail_p, mid_p) = if rn0.is_some_and(|n| ctx.is_power_rail(n))
            && rn1.is_some_and(|n| is_signal_net(ctx, n))
        {
            (rn0.unwrap().to_string(), rn1.unwrap().to_string(), rp0, rp1)
        } else if rn1.is_some_and(|n| ctx.is_power_rail(n))
            && rn0.is_some_and(|n| is_signal_net(ctx, n))
        {
            (rn1.unwrap().to_string(), rn0.unwrap().to_string(), rp1, rp0)
        } else {
            continue;
        };
        if ctx.net_degree(&mid_net) > 4 {
            continue;
        }

        let mut matched_c: Option<(usize, String, String, String, String)> = None;
        for (ci, c_ref) in all_refs.iter().enumerate() {
            if claimed[ci] || ctx.style(c_ref) != SymbolStyle::Capacitor {
                continue;
            }
            if let Some((cp0, cn0, cp1, cn1)) = comp_two_pin_nets(ctx, c_ref) {
                if cn0 == Some(mid_net.as_str()) && cn1.is_some_and(BoardState::is_ground_net_name) {
                    matched_c = Some((ci, c_ref.clone(), cp0, cp1, cn1.unwrap().to_string()));
                    break;
                } else if cn1 == Some(mid_net.as_str())
                    && cn0.is_some_and(BoardState::is_ground_net_name)
                {
                    matched_c = Some((ci, c_ref.clone(), cp1, cp0, cn0.unwrap().to_string()));
                    break;
                }
            }
        }
        let Some((ci, c_ref, ct_p, cb_p, gnd_net)) = matched_c else {
            continue;
        };
        claimed[ri] = true;
        claimed[ci] = true;

        let zone = ctx
            .comp(r_pull)
            .sch_group
            .as_deref()
            .and_then(ZoneKind::from_group_hint)
            .or_else(|| attached_ic_zone(ctx, &mid_net))
            .unwrap_or(ZoneKind::McuCore);
        let mut cell = LocalCell::new(zone, format!("35_rc_{}", r_pull), None);
        let cx = 6;
        let r_cy = 10;
        let y_mid = 16;
        let c_cy = 22;

        let rsym = place_2pin_vertical(ctx, r_pull, cx, r_cy, &rail_p, &mid_p);
        let csym = place_2pin_vertical(ctx, &c_ref, cx, c_cy, &ct_p, &cb_p);
        cell.symbols.push(rsym);
        cell.symbols.push(csym);
        attach_vertical_terminal(ctx, &mut cell, (cx, r_cy - 4), true, Some(&rail));
        cell.wires.push(SchWire {
            a: (cx, r_cy + 4),
            b: (cx, c_cy - 4),
            net: mid_net.clone(),
        });
        cell.wires.push(SchWire {
            a: (cx, y_mid),
            b: (cx + 4, y_mid),
            net: mid_net.clone(),
        });
        cell.labels.push(SchLabel {
            pos: (cx + 4, y_mid),
            text: mid_net.clone(),
            dir: LabelDir::Right,
            cross_ref: None,
            badge: ctx.net_badge(&mid_net),
        });
        attach_vertical_terminal(ctx, &mut cell, (cx, c_cy + 4), false, Some(&gnd_net));

        cells.push(cell);
    }
}

struct DecCapItem {
    cap_ref: String,
    top_pad: String,
    bot_pad: String,
}

struct DecGroup {
    parent_key: String,
    rail: String,
    gnd_net: String,
    caps: Vec<DecCapItem>,
}

fn cmp_dec_group(a: &DecGroup, b: &DecGroup) -> Ordering {
    a.parent_key
        .cmp(&b.parent_key)
        .then_with(|| a.rail.cmp(&b.rail))
        .then_with(|| a.gnd_net.cmp(&b.gnd_net))
}

#[inline(never)]
fn build_decoupling_ladder_cells(
    ctx: &mut SchCtx<'_>,
    all_refs: &[String],
    claimed: &mut [bool],
    cells: &mut Vec<LocalCell>,
) {
    // Collect active non-regulator ICs and their power-pin counts per rail (zero BTreeMaps).
    struct IcDecInfo {
        refdes: String,
        rail_pins: Vec<(String, usize)>,
        aliases: Vec<String>,
    }
    let mut ic_infos: Vec<IcDecInfo> = Vec::new();
    let mut reg_vout_map: Vec<(String, String)> = Vec::new();

    for r in all_refs {
        if ctx.style(r) != SymbolStyle::IcBox {
            continue;
        }
        let comp = ctx.comp(r);
        if is_regulator(ctx, r) {
            if let Some((_, vo, _)) = regulator_rails(ctx, r) {
                if !reg_vout_map.iter().any(|(k, _)| k == &vo) {
                    reg_vout_map.push((vo, r.clone()));
                }
            }
            for pid in comp_alias_pads(comp, "VOUT") {
                if let Some(n) = ctx.pad_net(r, &pid) {
                    if !reg_vout_map.iter().any(|(k, _)| k == n) {
                        reg_vout_map.push((n.to_string(), r.clone()));
                    }
                }
            }
            continue;
        }
        let mut rcounts: Vec<(String, usize)> = Vec::new();
        for p in comp.pads.iter().filter(|p| p.has_copper()) {
            if let Some(n) = ctx.pad_net(r, &p.id) {
                if ctx.is_power_rail(n) {
                    if let Some((_, cnt)) = rcounts.iter_mut().find(|(k, _)| k == n) {
                        *cnt += 1;
                    } else {
                        rcounts.push((n.to_string(), 1));
                    }
                }
            }
        }
        if !rcounts.is_empty() {
            let aliases: Vec<String> = comp
                .pin_aliases
                .keys()
                .map(|k| k.to_ascii_uppercase())
                .collect();
            ic_infos.push(IcDecInfo {
                refdes: r.clone(),
                rail_pins: rcounts,
                aliases,
            });
        }
    }

    // Collect unclaimed decoupling caps bridging power_rail <-> ground (preserving actual ground net name).
    let mut dec_caps: Vec<(usize, String, String, String, String, String)> = Vec::new();
    for (ri, r) in all_refs.iter().enumerate() {
        if claimed[ri] || ctx.style(r) != SymbolStyle::Capacitor {
            continue;
        }
        let Some((p0, n0, p1, n1)) = comp_two_pin_nets(ctx, r) else {
            continue;
        };
        if let (Some(na), Some(nb)) = (n0, n1) {
            if ctx.is_power_rail(na) && BoardState::is_ground_net_name(nb) {
                dec_caps.push((ri, r.clone(), na.to_string(), nb.to_string(), p0, p1));
            } else if ctx.is_power_rail(nb) && BoardState::is_ground_net_name(na) {
                dec_caps.push((ri, r.clone(), nb.to_string(), na.to_string(), p1, p0));
            }
        }
    }

    // 6-Tier Parent IC Resolver:
    // 1. sch_group match
    // 2. Exact RefDes suffix affinity (C_ADC -> U_ADC, C_VMOT -> U_DRV.VMOT)
    // 3. Deficit-Fill Priority (under-decoupled ICs on same rail)
    // 4. Phase-2 Euclidean proximity (when outline is present)
    // 5. Regulator output bank
    // 6. Rail decoupling bank
    let mut grouped: Vec<DecGroup> = Vec::new();

    for (ri, cap_ref, rail, gnd_net, top_pad, bot_pad) in dec_caps {
        claimed[ri] = true;
        let cap_comp = ctx.comp(&cap_ref);
        let cap_grp = cap_comp.sch_group.as_deref();
        let cap_suf = refdes_suffix(&cap_ref);

        let ics_on_rail: Vec<usize> = ic_infos
            .iter()
            .enumerate()
            .filter(|(_, info)| info.rail_pins.iter().any(|(k, _)| k == &rail))
            .map(|(i, _)| i)
            .collect();

        let mut resolved_parent: Option<String> = None;

        // Tier 1: sch_group match
        if let Some(cg) = cap_grp {
            if let Some(&ii) = ics_on_rail
                .iter()
                .find(|&&i| ctx.comp(&ic_infos[i].refdes).sch_group.as_deref() == Some(cg))
            {
                resolved_parent = Some(ic_infos[ii].refdes.clone());
            }
        }

        // Tier 2: RefDes suffix affinity (matches IC suffix OR IC pin alias!)
        if resolved_parent.is_none() {
            if let Some(ref suf) = cap_suf {
                if let Some(&ii) = ics_on_rail
                    .iter()
                    .find(|&&i| refdes_suffix(&ic_infos[i].refdes).as_deref() == Some(suf.as_str()))
                {
                    resolved_parent = Some(ic_infos[ii].refdes.clone());
                } else if let Some(&ii) = ics_on_rail
                    .iter()
                    .find(|&&i| ic_infos[i].aliases.iter().any(|a| a == suf))
                {
                    resolved_parent = Some(ic_infos[ii].refdes.clone());
                }
            }
        }

        // Tier 3 & 4: Deficit-Fill Priority & Phase-2 Euclidean proximity
        if resolved_parent.is_none() && !ics_on_rail.is_empty() {
            let has_layout = ctx.state.outline.is_some();
            if has_layout {
                // Phase-2: nearest IC on this rail
                let mut best: Option<(i128, usize)> = None;
                for &ii in &ics_on_rail {
                    let ic = &ic_infos[ii].refdes;
                    let d2 = min_ic_rail_dist_sq(ctx, cap_comp, ic, &rail);
                    if best
                        .as_ref()
                        .is_none_or(|(bd, bi)| (d2, ic.as_str()) < (*bd, ic_infos[*bi].refdes.as_str()))
                    {
                        best = Some((d2, ii));
                    }
                }
                if let Some((_, ii)) = best {
                    resolved_parent = Some(ic_infos[ii].refdes.clone());
                }
            } else {
                // Phase-1: Deficit-Fill Priority (largest deficit = power_pins - assigned_caps)
                let mut best: Option<(i32, usize)> = None;
                for &ii in &ics_on_rail {
                    let ic = &ic_infos[ii].refdes;
                    let need = ic_infos[ii]
                        .rail_pins
                        .iter()
                        .find(|(k, _)| k == &rail)
                        .map_or(0, |(_, c)| *c) as i32;
                    let have = grouped
                        .iter()
                        .filter(|g| g.parent_key == *ic && g.rail == rail)
                        .map(|g| g.caps.len())
                        .sum::<usize>() as i32;
                    let deficit = need - have;
                    if best.as_ref().is_none_or(|(bd, bi)| {
                        (deficit, ReverseStr(ic)) > (*bd, ReverseStr(&ic_infos[*bi].refdes))
                    }) {
                        best = Some((deficit, ii));
                    }
                }
                if let Some((_, ii)) = best {
                    resolved_parent = Some(ic_infos[ii].refdes.clone());
                }
            }
        }

        // Tier 5: Regulator output bank
        if resolved_parent.is_none() {
            if let Some((_, reg)) = reg_vout_map.iter().find(|(k, _)| k == &rail) {
                resolved_parent = Some(format!("@reg:{}", reg));
            }
        }

        // Tier 6: Rail decoupling bank
        let parent_key = resolved_parent.unwrap_or_else(|| format!("@rail:{}", rail));
        let item = DecCapItem {
            cap_ref,
            top_pad,
            bot_pad,
        };
        if let Some(g) = grouped
            .iter_mut()
            .find(|g| g.parent_key == parent_key && g.rail == rail && g.gnd_net == gnd_net)
        {
            g.caps.push(item);
        } else {
            grouped.push(DecGroup {
                parent_key,
                rail,
                gnd_net,
                caps: vec![item],
            });
        }
    }

    insertion_sort_by(&mut grouped, cmp_dec_group);

    // Materialize each DecouplingLadderCell with exact pitch ceil_100mil(6 + label_w) (>= 7.62 mm + label_w).
    for DecGroup {
        parent_key,
        rail,
        gnd_net,
        caps,
    } in grouped
    {
        let (zone, parent_ic) = if parent_key.starts_with('@') {
            (ZoneKind::PowerSupply, None)
        } else {
            (classify_ic_zone(ctx, &parent_key), Some(parent_key.clone()))
        };

        let mut max_lbl_w = 0;
        for item in &caps {
            let comp = ctx.comp(&item.cap_ref);
            let chars = item
                .cap_ref
                .len()
                .max(comp.value.len() + format_rating_text(comp).map_or(0, |s| s.len() + 1));
            max_lbl_w = max_lbl_w.max(text_width_steps(chars, 100));
        }
        // Exact pitch = ceil_grid(7.62 mm + label_w) -> 7.62 mm = 6 steps!
        let pitch = ceil_100mil(6 + max_lbl_w).max(8);

        let mut cell = LocalCell::new(
            zone,
            format!("40_dec_{}_{}_{}", parent_key, rail, gnd_net),
            parent_ic,
        );
        let y_top = 6;
        let cy = 12;
        let y_bot = 18;

        let mut xs = Vec::new();
        for (idx, item) in caps.iter().enumerate() {
            let cx = 4 + (idx as i32) * pitch;
            xs.push(cx);
            let sym = place_2pin_vertical(ctx, &item.cap_ref, cx, cy, &item.top_pad, &item.bot_pad);
            cell.symbols.push(sym);
            cell.wires.push(SchWire {
                a: (cx, y_top),
                b: (cx, cy - 4),
                net: rail.clone(),
            });
            cell.wires.push(SchWire {
                a: (cx, cy + 4),
                b: (cx, y_bot),
                net: gnd_net.clone(),
            });
        }
        let x_first = *xs.first().unwrap();
        let x_last = *xs.last().unwrap();
        if x_first < x_last {
            cell.wires.push(SchWire {
                a: (x_first, y_top),
                b: (x_last, y_top),
                net: rail.clone(),
            });
            cell.wires.push(SchWire {
                a: (x_first, y_bot),
                b: (x_last, y_bot),
                net: gnd_net.clone(),
            });
        }
        let x_mid = ceil_100mil((x_first + x_last) / 2);
        cell.wires.push(SchWire {
            a: (x_mid, y_top),
            b: (x_mid, y_top - 2),
            net: rail.clone(),
        });
        let pref_top = ctx.next_pwr_ref();
        cell.power_ports.push(SchPowerPort {
            refdes: pref_top,
            net: rail,
            pos: (x_mid, y_top - 2),
            is_gnd: false,
            up: true,
        });
        cell.wires.push(SchWire {
            a: (x_mid, y_bot),
            b: (x_mid, y_bot + 2),
            net: gnd_net.clone(),
        });
        let pref_bot = ctx.next_pwr_ref();
        cell.power_ports.push(SchPowerPort {
            refdes: pref_bot,
            net: gnd_net,
            pos: (x_mid, y_bot + 2),
            is_gnd: true,
            up: false,
        });

        cells.push(cell);
    }
}

fn min_ic_rail_dist_sq(ctx: &SchCtx<'_>, cap: &Component, ic_ref: &str, rail: &str) -> i128 {
    let ic = ctx.comp(ic_ref);
    let mut best = i128::MAX;
    for p in ic.pads.iter().filter(|p| p.has_copper()) {
        if ctx.pad_net(ic_ref, &p.id) == Some(rail) {
            let wp = ic.pad_world_pos(p);
            let dx = (wp.x - cap.pos.x) as i128;
            let dy = (wp.y - cap.pos.y) as i128;
            best = best.min(dx * dx + dy * dy);
        }
    }
    if best == i128::MAX {
        let dx = (ic.pos.x - cap.pos.x) as i128;
        let dy = (ic.pos.y - cap.pos.y) as i128;
        dx * dx + dy * dy
    } else {
        best
    }
}

struct PullBank {
    zone: ZoneKind,
    is_pullup: bool,
    rail: String,
    tag: String,
    items: Vec<(String, String, String, String)>,
}

fn cmp_pull_bank(a: &PullBank, b: &PullBank) -> Ordering {
    (a.zone as u8)
        .cmp(&(b.zone as u8))
        .then_with(|| (a.is_pullup as u8).cmp(&(b.is_pullup as u8)))
        .then_with(|| a.rail.cmp(&b.rail))
        .then_with(|| a.tag.cmp(&b.tag))
}

#[inline(never)]
fn build_pull_bank_cells(
    ctx: &mut SchCtx<'_>,
    all_refs: &[String],
    claimed: &mut [bool],
    cells: &mut Vec<LocalCell>,
) {
    let mut banks: Vec<PullBank> = Vec::new();

    for (ri, r) in all_refs.iter().enumerate() {
        if claimed[ri] || ctx.style(r) != SymbolStyle::Resistor {
            continue;
        }
        let Some((p0, n0, p1, n1)) = comp_two_pin_nets(ctx, r) else {
            continue;
        };
        let (Some(na), Some(nb)) = (n0, n1) else {
            continue;
        };
        let (is_pullup, rail, sig, rail_pad, sig_pad) =
            if ctx.is_power_rail(na) && !BoardState::is_ground_net_name(nb) && !ctx.is_power_rail(nb) {
                (true, na.to_string(), nb.to_string(), p0, p1)
            } else if ctx.is_power_rail(nb)
                && !BoardState::is_ground_net_name(na)
                && !ctx.is_power_rail(na)
            {
                (true, nb.to_string(), na.to_string(), p1, p0)
            } else if BoardState::is_ground_net_name(na)
                && !BoardState::is_ground_net_name(nb)
                && !ctx.is_power_rail(nb)
            {
                (false, na.to_string(), nb.to_string(), p0, p1)
            } else if BoardState::is_ground_net_name(nb)
                && !BoardState::is_ground_net_name(na)
                && !ctx.is_power_rail(na)
            {
                (false, nb.to_string(), na.to_string(), p1, p0)
            } else {
                continue;
            };

        claimed[ri] = true;
        let sig_up = sig.to_ascii_uppercase();
        let (zone, tag) = if let Some(g) = ctx.comp(r).sch_group.as_deref().and_then(ZoneKind::from_group_hint) {
            (g, "grp".to_string())
        } else if sig_up.starts_with("CC") {
            (ZoneKind::UsbEsd, "cc".to_string())
        } else if sig_up == "SDA" || sig_up == "SCL" || sig_up.ends_with("_SDA") || sig_up.ends_with("_SCL") {
            (ZoneKind::InterfacesDebug, "i2c".to_string())
        } else if sig_up.contains("50R") || sig_up.contains("CLK") || sig_up.contains("FLT") {
            (ZoneKind::McuCore, sig_up)
        } else if let Some(ic_z) = attached_ic_zone(ctx, &sig) {
            (ic_z, sig_up)
        } else {
            (ZoneKind::InterfacesDebug, sig_up)
        };
        if let Some(b) = banks
            .iter_mut()
            .find(|b| b.zone == zone && b.is_pullup == is_pullup && b.rail == rail && b.tag == tag)
        {
            b.items.push((r.clone(), sig, rail_pad, sig_pad));
        } else {
            banks.push(PullBank {
                zone,
                is_pullup,
                rail,
                tag,
                items: vec![(r.clone(), sig, rail_pad, sig_pad)],
            });
        }
    }

    insertion_sort_by(&mut banks, cmp_pull_bank);

    for bank in banks {
        let PullBank {
            zone,
            is_pullup,
            rail,
            tag,
            items,
        } = bank;
        let mut cell = LocalCell::new(zone, format!("50_pull_{}_{}", tag, items[0].0), None);
        // Compute pitch large enough for both resistor value/refdes AND signal label without overlap!
        let mut max_w = 8;
        for (r, sig, _, _) in &items {
            let comp = ctx.comp(r);
            let rw = text_width_steps(r.len().max(comp.value.len()), 100) + 4;
            let sw = text_width_steps(sig.len() + 4, 105) + 4;
            max_w = max_w.max(rw).max(sw);
        }
        let pitch = ceil_100mil(max_w + 4).max(12);

        let y_rail = if is_pullup { 6 } else { 20 };
        let cy = 12;
        let mut xs = Vec::new();
        for (idx, (r_ref, sig, rail_pad, sig_pad)) in items.iter().enumerate() {
            let cx = 4 + (idx as i32) * pitch;
            xs.push(cx);
            let (top_p, bot_p) = if is_pullup {
                (rail_pad.as_str(), sig_pad.as_str())
            } else {
                (sig_pad.as_str(), rail_pad.as_str())
            };
            let sym = place_2pin_vertical(ctx, r_ref, cx, cy, top_p, bot_p);
            cell.symbols.push(sym);

            if is_pullup {
                cell.wires.push(SchWire {
                    a: (cx, y_rail),
                    b: (cx, cy - 4),
                    net: rail.clone(),
                });
                let sig_y = cy + 6;
                cell.wires.push(SchWire {
                    a: (cx, cy + 4),
                    b: (cx, sig_y),
                    net: sig.clone(),
                });
                cell.wires.push(SchWire {
                    a: (cx, sig_y),
                    b: (cx + 2, sig_y),
                    net: sig.clone(),
                });
                cell.labels.push(SchLabel {
                    pos: (cx + 2, sig_y),
                    text: sig.clone(),
                    dir: LabelDir::Right,
                    cross_ref: None,
                    badge: ctx.net_badge(sig),
                });
            } else {
                let sig_y = cy - 6;
                cell.wires.push(SchWire {
                    a: (cx, cy - 4),
                    b: (cx, sig_y),
                    net: sig.clone(),
                });
                cell.wires.push(SchWire {
                    a: (cx, sig_y),
                    b: (cx + 2, sig_y),
                    net: sig.clone(),
                });
                cell.labels.push(SchLabel {
                    pos: (cx + 2, sig_y),
                    text: sig.clone(),
                    dir: LabelDir::Right,
                    cross_ref: None,
                    badge: ctx.net_badge(sig),
                });
                cell.wires.push(SchWire {
                    a: (cx, cy + 4),
                    b: (cx, y_rail),
                    net: rail.clone(),
                });
            }
        }
        let x_first = *xs.first().unwrap();
        let x_last = *xs.last().unwrap();
        if x_first < x_last {
            cell.wires.push(SchWire {
                a: (x_first, y_rail),
                b: (x_last, y_rail),
                net: rail.clone(),
            });
        }
        let x_mid = ceil_100mil((x_first + x_last) / 2);
        let p_dy = if is_pullup { -2 } else { 2 };
        cell.wires.push(SchWire {
            a: (x_mid, y_rail),
            b: (x_mid, y_rail + p_dy),
            net: rail.clone(),
        });
        let pref = ctx.next_pwr_ref();
        cell.power_ports.push(SchPowerPort {
            refdes: pref,
            net: rail.clone(),
            pos: (x_mid, y_rail + p_dy),
            is_gnd: !is_pullup,
            up: is_pullup,
        });

        cells.push(cell);
    }
}

#[inline(never)]
fn build_standalone_cells(
    ctx: &mut SchCtx<'_>,
    all_refs: &[String],
    claimed: &mut [bool],
    cells: &mut Vec<LocalCell>,
) {
    for (ri, r) in all_refs.iter().enumerate() {
        if claimed[ri] {
            continue;
        }
        claimed[ri] = true;
        let style = ctx.style(r);
        let zone = classify_standalone_zone(ctx, r, style);
        let mut cell = LocalCell::new(zone, format!("10_part_{}", r), None);

        match style {
            SymbolStyle::IcBox | SymbolStyle::ConnectorBox => {
                let fp_up = ctx.comp(r).footprint_name.to_ascii_uppercase();
                let is_input = fp_up.contains("USB_C");
                emit_box_symbol(ctx, &mut cell, r, 0, 0, is_input, &[]);
            }
            SymbolStyle::TestPoint => {
                let comp = ctx.comp(r);
                let pad = comp.pads.iter().find(|p| p.has_copper()).unwrap();
                let net = ctx.pad_net(r, &pad.id).map(|s| s.to_string());
                let (pt, is_nc) = ctx.effective_pin_type(comp, pad, net.as_deref());
                let tip = (6, 4);
                let sym = ctx.make_symbol(
                    comp,
                    SymbolStyle::TestPoint,
                    false,
                    (8, 4),
                    SchRect::new(7, 3, 9, 5),
                    vec![SchPin {
                        pad_id: pad.id.clone(),
                        display_name: pad_display_name(comp, &pad.id),
                        pin_type: pt,
                        side: PinSide::Left,
                        tip_pos: tip,
                        body_pos: (7, 4),
                        net: if is_nc { None } else { net.clone() },
                        is_nc,
                    }],
                );
                cell.symbols.push(sym);
                if is_nc {
                    cell.no_connects.push(SchNoConnect { pos: tip });
                } else if let Some(n) = net {
                    cell.wires.push(SchWire {
                        a: tip,
                        b: (tip.0 - 2, tip.1),
                        net: n.clone(),
                    });
                    cell.labels.push(SchLabel {
                        pos: (tip.0 - 2, tip.1),
                        text: n.clone(),
                        dir: LabelDir::Left,
                        cross_ref: None,
                        badge: ctx.net_badge(&n),
                    });
                }
            }
            SymbolStyle::Mosfet => {
                let comp = ctx.comp(r);
                let cu: Vec<String> = comp
                    .pads
                    .iter()
                    .filter(|p| p.has_copper())
                    .map(|p| p.id.clone())
                    .collect();
                if cu.len() == 3 {
                    let g_pad = comp_alias_pads(comp, "G")
                        .into_iter()
                        .next()
                        .unwrap_or_else(|| cu[0].clone());
                    let s_pad = comp_alias_pads(comp, "S")
                        .into_iter()
                        .next()
                        .unwrap_or_else(|| {
                            cu.iter()
                                .find(|p| *p != &g_pad && ctx.pad_net(r, p).is_some_and(BoardState::is_ground_net_name))
                                .or_else(|| cu.iter().find(|p| *p != &g_pad))
                                .cloned()
                                .unwrap_or_else(|| cu[1].clone())
                        });
                    let d_pad = comp_alias_pads(comp, "D")
                        .into_iter()
                        .next()
                        .unwrap_or_else(|| {
                            cu.iter()
                                .find(|p| *p != &g_pad && *p != &s_pad)
                                .cloned()
                                .unwrap_or_else(|| cu[2].clone())
                        });
                    let q_sym = place_mosfet(ctx, r, 10, 10, &g_pad, &d_pad, &s_pad);
                    for p in &q_sym.pins {
                        if p.is_nc || p.net.is_none() {
                            cell.no_connects.push(SchNoConnect { pos: p.tip_pos });
                            continue;
                        }
                        let n = p.net.as_deref().unwrap();
                        match p.side {
                            PinSide::Top => attach_vertical_terminal(ctx, &mut cell, p.tip_pos, true, Some(n)),
                            PinSide::Bottom => attach_vertical_terminal(ctx, &mut cell, p.tip_pos, false, Some(n)),
                            _ => {
                                let ep = (p.tip_pos.0 - 2, p.tip_pos.1);
                                cell.wires.push(SchWire {
                                    a: p.tip_pos,
                                    b: ep,
                                    net: n.to_string(),
                                });
                                cell.labels.push(SchLabel {
                                    pos: ep,
                                    text: n.to_string(),
                                    dir: LabelDir::Left,
                                    cross_ref: None,
                                    badge: ctx.net_badge(n),
                                });
                            }
                        }
                    }
                    cell.symbols.push(q_sym);
                } else {
                    emit_box_symbol(ctx, &mut cell, r, 0, 0, false, &[]);
                }
            }
            _ if ctx.comp(r).pads.iter().filter(|p| p.has_copper()).count() > 2 => {
                emit_box_symbol(ctx, &mut cell, r, 0, 0, false, &[]);
            }
            _ => {
                // Standalone 2-pin passive/diode/led/switch/crystal
                let comp = ctx.comp(r);
                let (p0, p1) = if matches!(style, SymbolStyle::Diode | SymbolStyle::Led) {
                    diode_anode_cathode(comp)
                } else {
                    let cu: Vec<String> = comp
                        .pads
                        .iter()
                        .filter(|p| p.has_copper())
                        .map(|p| p.id.clone())
                        .collect();
                    (
                        cu.first().cloned().unwrap_or_else(|| "1".into()),
                        cu.get(1).cloned().unwrap_or_else(|| "2".into()),
                    )
                };
                let n0 = ctx.pad_net(r, &p0).map(|s| s.to_string());
                let n1 = ctx.pad_net(r, &p1).map(|s| s.to_string());
                let cx = 10;
                let cy = 6;
                let sym = place_2pin_horizontal(ctx, r, cx, cy, &p0, &p1);
                cell.symbols.push(sym);

                for (tip, dir, net) in [
                    ((cx - 4, cy), LabelDir::Left, n0),
                    ((cx + 4, cy), LabelDir::Right, n1),
                ] {
                    let sign = if dir == LabelDir::Left { -1 } else { 1 };
                    let Some(n) = net else {
                        cell.no_connects.push(SchNoConnect { pos: tip });
                        continue;
                    };
                    let ep = (tip.0 + sign * 2, tip.1);
                    cell.wires.push(SchWire {
                        a: tip,
                        b: ep,
                        net: n.clone(),
                    });
                    if BoardState::is_ground_net_name(&n) {
                        let gp = (ep.0, ep.1 + 2);
                        cell.wires.push(SchWire { a: ep, b: gp, net: n.clone() });
                        let pref = ctx.next_pwr_ref();
                        cell.power_ports.push(SchPowerPort {
                            refdes: pref,
                            net: n,
                            pos: gp,
                            is_gnd: true,
                            up: false,
                        });
                    } else if ctx.is_power_rail(&n) {
                        let pp = (ep.0, ep.1 - 2);
                        cell.wires.push(SchWire { a: ep, b: pp, net: n.clone() });
                        let pref = ctx.next_pwr_ref();
                        cell.power_ports.push(SchPowerPort {
                            refdes: pref,
                            net: n,
                            pos: pp,
                            is_gnd: false,
                            up: true,
                        });
                    } else {
                        cell.labels.push(SchLabel {
                            pos: ep,
                            text: n.clone(),
                            dir,
                            cross_ref: None,
                            badge: ctx.net_badge(&n),
                        });
                    }
                }
            }
        }

        cells.push(cell);
    }
}

#[inline(never)]
fn classify_ic_zone(ctx: &SchCtx<'_>, refdes: &str) -> ZoneKind {
    let comp = ctx.comp(refdes);
    if let Some(z) = comp.sch_group.as_deref().and_then(ZoneKind::from_group_hint) {
        return z;
    }
    let fp = comp.footprint_name.to_ascii_uppercase();
    let val = comp.value.to_ascii_uppercase();
    let rf = refdes.to_ascii_uppercase();
    if is_regulator(ctx, refdes) {
        return ZoneKind::PowerSupply;
    }
    if fp.contains("USBLC") || rf.contains("ESD") || val.contains("ESD") {
        return ZoneKind::UsbEsd;
    }
    if is_sensor_ic(ctx, refdes) {
        return ZoneKind::AnalogSensors;
    }
    ZoneKind::McuCore
}

/// Resolve the zone of an IC attached to `net`, preferring specialized peripheral zones
/// (`PowerSupply`, `UsbEsd`, `AnalogSensors`) over `McuCore` when a signal bridges MCU <-> peripheral.
#[inline(never)]
fn attached_ic_zone(ctx: &SchCtx<'_>, net: &str) -> Option<ZoneKind> {
    let mut fallback_mcu = false;
    for (ci, r) in ctx.included.iter().enumerate() {
        if ctx.styles[ci] != SymbolStyle::IcBox {
            continue;
        }
        if !ctx.comp_pad_nets[ci].iter().any(|(_, n)| n == net) {
            continue;
        }
        let z = classify_ic_zone(ctx, r);
        if z != ZoneKind::McuCore {
            return Some(z);
        }
        fallback_mcu = true;
    }
    if fallback_mcu {
        Some(ZoneKind::McuCore)
    } else {
        None
    }
}

#[inline(never)]
fn classify_standalone_zone(ctx: &SchCtx<'_>, refdes: &str, style: SymbolStyle) -> ZoneKind {
    let comp = ctx.comp(refdes);
    if let Some(z) = comp.sch_group.as_deref().and_then(ZoneKind::from_group_hint) {
        return z;
    }
    let fp = comp.footprint_name.to_ascii_uppercase();
    match style {
        SymbolStyle::IcBox => classify_ic_zone(ctx, refdes),
        SymbolStyle::ConnectorBox => {
            if fp.contains("USB_C") {
                ZoneKind::UsbEsd
            } else {
                ZoneKind::InterfacesDebug
            }
        }
        SymbolStyle::Crystal | SymbolStyle::Switch => ZoneKind::McuCore,
        _ => {
            // Assign passive / testpoint support parts to the same zone as their attached IC.
            if let Some(ci) = ctx.comp_idx(refdes) {
                for (_, n) in &ctx.comp_pad_nets[ci] {
                    if !BoardState::is_ground_net_name(n) && !ctx.is_power_rail(n) {
                        if let Some(z) = attached_ic_zone(ctx, n) {
                            return z;
                        }
                    }
                }
            }
            ZoneKind::InterfacesDebug
        }
    }
}

// ---------------------------------------------------------------------------
// Zone Packing & Paper Auto-Selection
// ---------------------------------------------------------------------------

struct PackedZone {
    kind: ZoneKind,
    rect: SchRect, // local (0,0)..(w,h)
    cells: Vec<LocalCell>,
}

const ALL_ZONE_KINDS: [ZoneKind; 5] = [
    ZoneKind::PowerSupply,
    ZoneKind::UsbEsd,
    ZoneKind::McuCore,
    ZoneKind::AnalogSensors,
    ZoneKind::InterfacesDebug,
];

fn cmp_local_cell(a: &LocalCell, b: &LocalCell) -> Ordering {
    let ka = a.parent_ic.as_deref().unwrap_or(&a.sort_key);
    let kb = b.parent_ic.as_deref().unwrap_or(&b.sort_key);
    ka.cmp(kb)
        .then_with(|| a.parent_ic.is_some().cmp(&b.parent_ic.is_some()))
        .then_with(|| a.sort_key.cmp(&b.sort_key))
}

/// Shared deterministic 2D top-left candidate bin-packer for axis-aligned rectangles.
/// Used by BOTH `pack_zone` (eliminating vertical voids beside tall MCUs) and `try_pack_2d`.
#[inline(never)]
fn pack_rects_2d(
    sizes: &[(i32, i32)],
    order: &[usize],
    usable: SchRect,
    gap: i32,
    forbidden: Option<SchRect>,
) -> Option<Vec<(i32, i32)>> {
    let mut placed_rects: Vec<SchRect> = Vec::with_capacity(sizes.len());
    let mut chosen: Vec<(i32, i32)> = vec![(0, 0); sizes.len()];
    let mut cands: Vec<(i32, i32)> = vec![(usable.min_x, usable.min_y)];

    for &idx in order {
        let (zw, zh) = sizes[idx];
        let mut best: Option<(i32, i32)> = None;

        for &(cx, cy) in &cands {
            let r = SchRect::new(cx, cy, cx + zw, cy + zh);
            if r.max_x > usable.max_x || r.max_y > usable.max_y {
                continue;
            }
            if forbidden.is_some_and(|fb| r.intersects(&fb)) {
                continue;
            }
            let mut ok = true;
            for pr in &placed_rects {
                let padded = SchRect::new(
                    pr.min_x - gap,
                    pr.min_y - gap,
                    pr.max_x + gap,
                    pr.max_y + gap,
                );
                if r.intersects(&padded) {
                    ok = false;
                    break;
                }
            }
            if !ok {
                continue;
            }
            if best.is_none_or(|(bx, by)| (cy, cx) < (by, bx)) {
                best = Some((cx, cy));
            }
        }

        let (bx, by) = best?;
        chosen[idx] = (bx, by);
        let placed = SchRect::new(bx, by, bx + zw, by + zh);
        let right_x = ceil_100mil(placed.max_x + gap);
        let below_y = ceil_100mil(placed.max_y + gap);
        let mut push_cand = |pt: (i32, i32)| {
            if pt.0 >= usable.min_x
                && pt.0 < usable.max_x
                && pt.1 >= usable.min_y
                && pt.1 < usable.max_y
                && !cands.contains(&pt)
            {
                cands.push(pt);
            }
        };
        push_cand((right_x, placed.min_y));
        push_cand((placed.min_x, below_y));
        push_cand((usable.min_x, below_y));
        for pr in &placed_rects {
            push_cand((ceil_100mil(pr.max_x + gap), below_y));
            push_cand((right_x, ceil_100mil(pr.max_y + gap)));
        }
        placed_rects.push(placed);
    }

    Some(chosen)
}

#[inline(never)]
fn pack_zone(kind: ZoneKind, mut cells: Vec<LocalCell>, max_row_w: i32) -> PackedZone {
    // Keep decoupling ladders sorted right after their parent IC.
    insertion_sort_by(&mut cells, cmp_local_cell);

    let pad_x = 2;
    let header_h = 4;
    let pad_b = 2;
    let gap = 4;

    let sizes: Vec<(i32, i32)> = cells
        .iter()
        .map(|c| (c.bbox.width(), c.bbox.height()))
        .collect();
    let max_cell_w = sizes.iter().map(|(w, _)| *w).max().unwrap_or(0);
    let eff_max_x = ceil_100mil(max_row_w.max(pad_x + max_cell_w));
    let usable = SchRect::new(pad_x, header_h, eff_max_x, 1_000_000);
    let order: Vec<usize> = (0..cells.len()).collect();

    let mut max_x = pad_x;
    let mut max_y = header_h;
    if let Some(chosen) = pack_rects_2d(&sizes, &order, usable, gap, None) {
        for (cell, (dx, dy)) in cells.iter_mut().zip(chosen) {
            cell.translate(dx, dy);
            max_x = max_x.max(cell.bbox.max_x);
            max_y = max_y.max(cell.bbox.max_y);
        }
    }

    let title_min_w = text_width_steps(kind.title().len() + 2, 130) + pad_x * 2;
    let total_w = ceil_100mil((max_x + pad_x).max(title_min_w));
    let total_h = ceil_100mil(max_y + pad_b);
    PackedZone {
        kind,
        rect: SchRect::new(0, 0, total_w, total_h),
        cells,
    }
}

/// Deterministic 2D top-left candidate packer for `<= 5` functional zones.
/// Guarantees zero zone-zone overlap (with `zone_gap`) and zero title-block overlap.
#[inline(never)]
fn try_pack_2d(
    packed: &mut [PackedZone],
    order: &[usize],
    usable: SchRect,
    zone_gap: i32,
    title_block: SchRect,
) -> bool {
    let tb_padded = SchRect::new(
        title_block.min_x - 2,
        title_block.min_y - 2,
        title_block.max_x,
        title_block.max_y,
    );
    let sizes: Vec<(i32, i32)> = packed
        .iter()
        .map(|pz| (pz.rect.width(), pz.rect.height()))
        .collect();
    let Some(chosen) = pack_rects_2d(&sizes, order, usable, zone_gap, Some(tb_padded)) else {
        return false;
    };

    for (idx, pz) in packed.iter_mut().enumerate() {
        let (dx, dy) = chosen[idx];
        pz.rect = pz.rect.translated(dx, dy);
        for c in &mut pz.cells {
            c.translate(dx, dy);
        }
    }
    true
}

#[inline(never)]
fn place_zones_on_paper(
    zone_groups: &[Vec<LocalCell>; 5],
    paper: SheetPaper,
) -> Option<(SchRect, SchRect, Vec<PackedZone>)> {
    let (sw, sh) = paper.dims_steps();
    let border = SchRect::new(
        SHEET_BORDER_INSET_STEPS,
        SHEET_BORDER_INSET_STEPS,
        floor_100mil(sw - SHEET_BORDER_INSET_STEPS),
        floor_100mil(sh - SHEET_BORDER_INSET_STEPS),
    );
    let tb_w = 76;
    let tb_h = 24;
    let title_block = SchRect::new(
        border.max_x - tb_w,
        border.max_y - tb_h,
        border.max_x,
        border.max_y,
    );

    let margin = 2;
    let usable = SchRect::new(
        border.min_x + margin,
        border.min_y + margin,
        border.max_x - margin,
        border.max_y - margin,
    );
    let usable_w = usable.width();
    let zone_gap = 4;

    // Try 3 deterministic aspect-ratio presets (balanced -> single-row wide -> compact half-width)
    // x 2 deterministic placement orderings (canonical ZoneKind order, then height-descending).
    for preset in 0..3 {
        let mut packed: Vec<PackedZone> = Vec::new();
        for (zi, kind) in ALL_ZONE_KINDS.iter().copied().enumerate() {
            let cells = &zone_groups[zi];
            if cells.is_empty() {
                continue;
            }
            let target_w = match preset {
                0 => match kind {
                    ZoneKind::PowerSupply => usable_w.min(180),
                    ZoneKind::UsbEsd => (usable_w * 55 / 100).max(120),
                    ZoneKind::McuCore => (usable_w * 58 / 100).max(120),
                    ZoneKind::AnalogSensors => (usable_w / 2).max(100),
                    ZoneKind::InterfacesDebug => (usable_w * 65 / 100).max(120),
                },
                1 => usable_w,
                _ => match kind {
                    ZoneKind::PowerSupply => usable_w.min(160),
                    _ => ((usable_w - zone_gap) / 2).max(88),
                },
            };
            packed.push(pack_zone(kind, cells.clone(), target_w));
        }

        let n = packed.len();
        let canonical: Vec<usize> = (0..n).collect();
        if try_pack_2d(&mut packed, &canonical, usable, zone_gap, title_block) {
            return Some((border, title_block, packed));
        }

        // Ordering B: sort indices by (height desc, width desc, canonical idx asc)
        let mut by_h: Vec<usize> = (0..n).collect();
        for i in 1..n {
            let mut j = i;
            while j > 0 {
                let a = &packed[by_h[j]];
                let b = &packed[by_h[j - 1]];
                let ka = (a.rect.height(), a.rect.width());
                let kb = (b.rect.height(), b.rect.width());
                if ka > kb {
                    by_h.swap(j, j - 1);
                    j -= 1;
                } else {
                    break;
                }
            }
        }
        if by_h != canonical && try_pack_2d(&mut packed, &by_h, usable, zone_gap, title_block) {
            return Some((border, title_block, packed));
        }
    }

    None
}

// ---------------------------------------------------------------------------
// Wire Splitting, Junction Emission & PWR_FLAG Post-Passes
// ---------------------------------------------------------------------------

type GridSeg = ((i32, i32), (i32, i32));

fn cmp_i32(a: &i32, b: &i32) -> Ordering {
    a.cmp(b)
}

fn cmp_pt(a: &(i32, i32), b: &(i32, i32)) -> Ordering {
    a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1))
}

fn cmp_seg(a: &GridSeg, b: &GridSeg) -> Ordering {
    cmp_pt(&a.0, &b.0).then_with(|| cmp_pt(&a.1, &b.1))
}

fn cmp_net_seg(a: &(String, GridSeg), b: &(String, GridSeg)) -> Ordering {
    a.0.cmp(&b.0).then_with(|| cmp_seg(&a.1, &b.1))
}

/// Split every orthogonal wire segment at any interior split point on the SAME net,
/// deduplicate segments, and emit `SchJunction` wherever `>= 3` wire endpoints meet.
#[inline(never)]
fn split_wires_and_emit_junctions(
    wires: &mut Vec<SchWire>,
    junctions: &mut Vec<SchJunction>,
    extra_points: &[(String, (i32, i32))],
) {
    let mut net_segs: Vec<(String, GridSeg)> = Vec::with_capacity(wires.len());
    for w in wires.drain(..) {
        if w.a == w.b {
            continue;
        }
        let (a, b) = if w.a <= w.b { (w.a, w.b) } else { (w.b, w.a) };
        net_segs.push((w.net, (a, b)));
    }
    heapsort_by(&mut net_segs, cmp_net_seg);

    junctions.clear();
    let mut final_wires = Vec::new();
    let mut idx = 0usize;

    while idx < net_segs.len() {
        let net = net_segs[idx].0.clone();
        let start = idx;
        while idx < net_segs.len() && net_segs[idx].0 == net {
            idx += 1;
        }
        let segs = &net_segs[start..idx];

        let mut pts: Vec<(i32, i32)> = Vec::with_capacity(segs.len() * 2);
        for (_, (a, b)) in segs {
            pts.push(*a);
            pts.push(*b);
        }
        for (en, pt) in extra_points {
            if en == &net {
                pts.push(*pt);
            }
        }
        heapsort_by(&mut pts, cmp_pt);
        pts.dedup();

        let mut split_segs: Vec<GridSeg> = Vec::with_capacity(segs.len());
        for &(_, (a, b)) in segs {
            if a.1 == b.1 {
                let y = a.1;
                let mut xs: Vec<i32> = vec![a.0, b.0];
                for &(px, py) in &pts {
                    if py == y && px > a.0 && px < b.0 {
                        xs.push(px);
                    }
                }
                insertion_sort_by(&mut xs, cmp_i32);
                xs.dedup();
                for pair in xs.windows(2) {
                    split_segs.push(((pair[0], y), (pair[1], y)));
                }
            } else if a.0 == b.0 {
                let x = a.0;
                let mut ys: Vec<i32> = vec![a.1, b.1];
                for &(px, py) in &pts {
                    if px == x && py > a.1 && py < b.1 {
                        ys.push(py);
                    }
                }
                insertion_sort_by(&mut ys, cmp_i32);
                ys.dedup();
                for pair in ys.windows(2) {
                    split_segs.push(((x, pair[0]), (x, pair[1])));
                }
            } else {
                split_segs.push((a, b));
            }
        }

        heapsort_by(&mut split_segs, cmp_seg);
        split_segs.dedup();

        let mut endpoints: Vec<(i32, i32)> = Vec::with_capacity(split_segs.len() * 2);
        for &(a, b) in &split_segs {
            endpoints.push(a);
            endpoints.push(b);
            final_wires.push(SchWire {
                a,
                b,
                net: net.clone(),
            });
        }
        heapsort_by(&mut endpoints, cmp_pt);
        let mut ei = 0usize;
        while ei < endpoints.len() {
            let pos = endpoints[ei];
            let s = ei;
            while ei < endpoints.len() && endpoints[ei] == pos {
                ei += 1;
            }
            if ei - s >= 3 {
                junctions.push(SchJunction {
                    pos,
                    net: net.clone(),
                });
            }
        }
    }

    *wires = final_wires;
}

struct NetPwrStats {
    net: String,
    pwr_in: usize,
    pwr_out: usize,
    ports: usize,
    fallback_pin: Option<(i32, i32)>,
}

fn cmp_net_pwr(a: &NetPwrStats, b: &NetPwrStats) -> Ordering {
    a.net.cmp(&b.net)
}

/// Emit `PWR_FLAG` (`#FLG01`, ...) on every net where
/// `(emitted_power_in + attached_pwr_ports) > 0 && emitted_power_out == 0`,
/// attached directly onto a real wire stub / pin on that net (never floating!).
#[inline(never)]
fn emit_pwr_flags(sheet: &mut SchematicSheet) {
    let mut stats: Vec<NetPwrStats> = Vec::new();
    let mut occupied_pins: Vec<(i32, i32)> = Vec::new();

    let find_or_add = |stats: &mut Vec<NetPwrStats>, net: &str| -> usize {
        if let Some(pos) = stats.iter().position(|s| s.net == net) {
            pos
        } else {
            stats.push(NetPwrStats {
                net: net.to_string(),
                pwr_in: 0,
                pwr_out: 0,
                ports: 0,
                fallback_pin: None,
            });
            stats.len() - 1
        }
    };

    for sym in &sheet.symbols {
        for pin in &sym.pins {
            occupied_pins.push(pin.tip_pos);
            if pin.is_nc {
                continue;
            }
            let Some(ref n) = pin.net else { continue };
            let i = find_or_add(&mut stats, n);
            if stats[i].fallback_pin.is_none() {
                stats[i].fallback_pin = Some(pin.tip_pos);
            }
            match pin.pin_type {
                PinType::PwrIn => stats[i].pwr_in += 1,
                PinType::PwrOut => stats[i].pwr_out += 1,
                _ => {}
            }
        }
    }
    for pp in &sheet.power_ports {
        occupied_pins.push(pp.pos);
        let i = find_or_add(&mut stats, &pp.net);
        stats[i].ports += 1;
    }

    insertion_sort_by(&mut stats, cmp_net_pwr);

    let mut flg_seq = 0usize;
    let mut extra_split: Vec<(String, (i32, i32))> = Vec::new();

    let hits_other_wire = |wires: &[SchWire], net: &str, pt: (i32, i32)| -> bool {
        wires
            .iter()
            .any(|ow| ow.net != net && orth_seg_contains_pt(ow.a, ow.b, pt))
    };

    for st in stats {
        if (st.pwr_in + st.ports) == 0 || st.pwr_out > 0 {
            continue;
        }
        let mut chosen: Option<(i32, i32)> = None;
        for w in &sheet.wires {
            if w.net != st.net {
                continue;
            }
            let mid = ((w.a.0 + w.b.0) / 2, (w.a.1 + w.b.1) / 2);
            if mid != w.a
                && mid != w.b
                && !occupied_pins.contains(&mid)
                && !hits_other_wire(&sheet.wires, &st.net, mid)
            {
                chosen = Some(mid);
                break;
            }
        }
        if chosen.is_none() {
            for w in &sheet.wires {
                if w.net == st.net {
                    if !hits_other_wire(&sheet.wires, &st.net, w.a) {
                        chosen = Some(w.a);
                        break;
                    }
                    if !hits_other_wire(&sheet.wires, &st.net, w.b) {
                        chosen = Some(w.b);
                        break;
                    }
                }
            }
        }
        if chosen.is_none() {
            if let Some(fp) = st.fallback_pin {
                if !hits_other_wire(&sheet.wires, &st.net, fp) {
                    chosen = Some(fp);
                }
            }
        }
        if let Some(pos) = chosen {
            flg_seq += 1;
            sheet.pwr_flags.push(SchPwrFlag {
                refdes: format!("#FLG{:02}", flg_seq),
                net: st.net.clone(),
                pos,
            });
            occupied_pins.push(pos);
            extra_split.push((st.net, pos));
        }
    }

    if !extra_split.is_empty() {
        split_wires_and_emit_junctions(&mut sheet.wires, &mut sheet.junctions, &extra_split);
    }
}

fn zone_of_rect_bytes(border_rect: SchRect, x_steps: i32, y_steps: i32) -> [u8; 2] {
    let bw = border_rect.width().max(1);
    let bh = border_rect.height().max(1);
    let cx = (x_steps - border_rect.min_x).clamp(0, bw - 1);
    let cy = (y_steps - border_rect.min_y).clamp(0, bh - 1);
    let col = ((cx * ZONE_COLS) / bw).clamp(0, ZONE_COLS - 1) as u8;
    let row = ((cy * ZONE_ROWS) / bh).clamp(0, ZONE_ROWS - 1) as u8;
    [b'A' + col, b'1' + row]
}

fn cmp_zone_code(a: &[u8; 2], b: &[u8; 2]) -> Ordering {
    a.cmp(b)
}

#[inline(never)]
fn populate_cross_refs(sheet: &mut SchematicSheet) {
    let border = sheet.border_rect;
    let mut net_zones: Vec<(String, Vec<[u8; 2]>)> = Vec::new();
    for lbl in &sheet.labels {
        let z = zone_of_rect_bytes(border, lbl.pos.0, lbl.pos.1);
        if let Some((_, zs)) = net_zones.iter_mut().find(|(n, _)| n == &lbl.text) {
            if !zs.contains(&z) {
                zs.push(z);
            }
        } else {
            net_zones.push((lbl.text.clone(), vec![z]));
        }
    }
    for (_, zs) in &mut net_zones {
        insertion_sort_by(zs, cmp_zone_code);
    }
    for lbl in &mut sheet.labels {
        let my_z = zone_of_rect_bytes(border, lbl.pos.0, lbl.pos.1);
        if let Some((_, zs)) = net_zones.iter().find(|(n, _)| n == &lbl.text) {
            let mut out = String::new();
            for &z in zs {
                if z != my_z {
                    if !out.is_empty() {
                        out.push(',');
                    }
                    out.push(z[0] as char);
                    out.push(z[1] as char);
                }
            }
            if !out.is_empty() {
                lbl.cross_ref = Some(out);
            }
        }
    }
}

fn find_pin_pos(sheet: &SchematicSheet, refdes: &str, pad_id: &str) -> Option<(i32, i32)> {
    sheet
        .symbols
        .iter()
        .find(|s| s.refdes == refdes)
        .and_then(|s| s.pins.iter().find(|p| p.pad_id == pad_id))
        .map(|p| p.tip_pos)
}

fn find_sym_pos(sheet: &SchematicSheet, refdes: &str) -> Option<(i32, i32)> {
    sheet.symbols.iter().find(|s| s.refdes == refdes).map(|s| s.pos)
}

fn find_net_pos(sheet: &SchematicSheet, net: &str) -> Option<(i32, i32)> {
    for sym in &sheet.symbols {
        for p in &sym.pins {
            if p.net.as_deref() == Some(net) {
                return Some(p.tip_pos);
            }
        }
    }
    if let Some(l) = sheet.labels.iter().find(|l| l.text == net) {
        return Some(l.pos);
    }
    sheet.power_ports.iter().find(|pp| pp.net == net).map(|pp| pp.pos)
}

/// True ONLY for schematic-relevant electrical/circuit/BOM violations;
/// filters out pure physical PCB layout violations (`Drc*`, `LintViaInPad`, `LintAcidTrap`,
/// `LintStub`, `LintPlaneSplit`, `LintMissingFiducial`, `LintDiffPairSkew`, `LintDecouplingLoop`).
fn is_schematic_relevant_violation(kind: ViolationKind) -> bool {
    matches!(
        kind,
        ViolationKind::ErcShort
            | ViolationKind::ErcUnconnectedPin
            | ViolationKind::ErcSinglePinNet
            | ViolationKind::ErcPowerConflict
            | ViolationKind::ErcMissingPowerSource
            | ViolationKind::ErcDuplicateRefdes
            | ViolationKind::LintLcscInMpn
            | ViolationKind::LintHighVoltageCoated
            | ViolationKind::CircuitPowerDomainShort
            | ViolationKind::CircuitUsbCcShort
            | ViolationKind::CircuitUsbCcPulldown
            | ViolationKind::CircuitLedCurrentLimit
            | ViolationKind::CircuitLedPolarity
            | ViolationKind::CircuitI2cPullup
            | ViolationKind::CircuitXtalLoadCaps
            | ViolationKind::CircuitVoltageDerating
            | ViolationKind::CircuitIcDecouplingPresence
            | ViolationKind::CircuitSwitchRailShort
            | ViolationKind::CircuitRegulatorBypass
    )
}

#[inline(never)]
fn resolve_erc_markers(sheet: &mut SchematicSheet, report: &VerifyReport) {
    let mut markers = Vec::new();
    let resolve_one = |v: &crate::verify::DrcViolation, code: &str, markers: &mut Vec<SchErcMarker>| {
        if !is_schematic_relevant_violation(v.kind) {
            return;
        }
        let mut pos = None;
        if let (Some(r), Some(p)) = (&v.refdes, &v.pad_id) {
            pos = find_pin_pos(sheet, r, p);
        }
        if pos.is_none() {
            if let Some(r) = &v.refdes {
                pos = find_sym_pos(sheet, r);
            }
        }
        if pos.is_none() {
            if let Some(n) = &v.net {
                pos = find_net_pos(sheet, n);
            }
        }
        // Fallback: scan message tokens for a known refdes.pad or refdes or net
        if pos.is_none() {
            for tok in v.message.split(|c: char| !(c.is_ascii_alphanumeric() || c == '_' || c == '.')) {
                if tok.is_empty() {
                    continue;
                }
                if let Some((r, p)) = tok.split_once('.') {
                    if let Some(pt) = find_pin_pos(sheet, r, p) {
                        pos = Some(pt);
                        break;
                    }
                }
                if let Some(pt) = find_sym_pos(sheet, tok) {
                    pos = Some(pt);
                    break;
                }
                if let Some(pt) = find_net_pos(sheet, tok) {
                    pos = Some(pt);
                    break;
                }
            }
        }
        if let Some(p) = pos {
            markers.push(SchErcMarker {
                pos: p,
                severity: v.severity,
                kind: v.kind,
                code: code.to_string(),
                message: v.message.clone(),
            });
        }
    };

    for v in &report.erc_errors {
        resolve_one(v, "ERC", &mut markers);
    }
    for v in &report.lint_warnings {
        resolve_one(v, "LINT", &mut markers);
    }
    sheet.erc_markers.extend(markers);
}

fn cmp_rail_summary(a: &(i64, String), b: &(i64, String)) -> Ordering {
    b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1))
}

#[inline(never)]
fn build_power_summary(ctx: &SchCtx<'_>) -> String {
    let mut rails: Vec<(i64, String)> = Vec::new();
    let mut has_gnd = false;
    for net in ctx.state.nets.keys() {
        if ctx.net_degree(net) < 2 {
            continue;
        }
        if BoardState::is_ground_net_name(net) {
            has_gnd = true;
        } else if ctx.is_power_rail(net) {
            rails.push((ctx.rail_mv(net), net.clone()));
        }
    }
    insertion_sort_by(&mut rails, cmp_rail_summary);
    let mut left = String::new();
    for (i, (_, n)) in rails.iter().enumerate() {
        if i > 0 {
            left.push_str(" -> ");
        }
        left.push_str(n);
    }
    if has_gnd {
        if left.is_empty() {
            "GND".to_string()
        } else {
            format!("{} | GND", left)
        }
    } else if left.is_empty() {
        "SIGNAL ONLY".to_string()
    } else {
        left
    }
}

// ---------------------------------------------------------------------------
// Upgrade #5A: Local Direct Orthogonal Manhattan Wiring (Short Signal Clusters)
// ---------------------------------------------------------------------------

#[inline]
fn orth_seg_hits_rect(a: (i32, i32), b: (i32, i32), r: SchRect) -> bool {
    if a.1 == b.1 {
        let y = a.1;
        let x0 = a.0.min(b.0);
        let x1 = a.0.max(b.0);
        y >= r.min_y && y <= r.max_y && x0 <= r.max_x && x1 >= r.min_x
    } else if a.0 == b.0 {
        let x = a.0;
        let y0 = a.1.min(b.1);
        let y1 = a.1.max(b.1);
        x >= r.min_x && x <= r.max_x && y0 <= r.max_y && y1 >= r.min_y
    } else {
        true
    }
}

#[inline]
fn orth_seg_contains_pt(a: (i32, i32), b: (i32, i32), p: (i32, i32)) -> bool {
    if a.1 == b.1 {
        p.1 == a.1 && p.0 >= a.0.min(b.0) && p.0 <= a.0.max(b.0)
    } else if a.0 == b.0 {
        p.0 == a.0 && p.1 >= a.1.min(b.1) && p.1 <= a.1.max(b.1)
    } else {
        false
    }
}

/// Evaluate an orthogonal segment `(a, b)` against an existing different-net wire `(wa, wb)`.
/// Returns `None` on illegal collision (collinear overlap or endpoint touch), or `Some(crossings)`
/// where `crossings` is `1` for a legal strictly-interior perpendicular crossing and `0` otherwise.
#[inline]
fn orth_seg_vs_other_wire(
    a: (i32, i32),
    b: (i32, i32),
    wa: (i32, i32),
    wb: (i32, i32),
) -> Option<i32> {
    let h1 = a.1 == b.1;
    let h2 = wa.1 == wb.1;
    if h1 && h2 {
        if a.1 == wa.1 && a.0.min(b.0) <= wa.0.max(wb.0) && wa.0.min(wb.0) <= a.0.max(b.0) {
            return None;
        }
        return Some(0);
    }
    if !h1 && !h2 {
        if a.0 == wa.0 && a.1.min(b.1) <= wa.1.max(wb.1) && wa.1.min(wb.1) <= a.1.max(b.1) {
            return None;
        }
        return Some(0);
    }
    let ((hx0, hx1, hy), (vx, vy0, vy1)) = if h1 {
        ((a.0.min(b.0), a.0.max(b.0), a.1), (wa.0, wa.1.min(wb.1), wa.1.max(wb.1)))
    } else {
        ((wa.0.min(wb.0), wa.0.max(wb.0), wa.1), (a.0, a.1.min(b.1), a.1.max(b.1)))
    };
    if vx >= hx0 && vx <= hx1 && hy >= vy0 && hy <= vy1 {
        let hit = (vx, hy);
        // Reject any endpoint collision (only strictly-interior perpendicular crossings are legal).
        if hit == a || hit == b || hit == wa || hit == wb {
            return None;
        }
        return Some(1);
    }
    Some(0)
}

#[inline(never)]
fn eval_orth_path_cost(
    pts: &[(i32, i32)],
    bounds: SchRect,
    body_obs: &[SchRect],
    other_pts: &[(i32, i32)],
    other_wires: &[GridSeg],
) -> Option<i32> {
    let mut len = 0i32;
    let mut segs = 0i32;
    let mut crossings = 0i32;
    let mut prev_dir: Option<(i32, i32)> = None;
    let mut last_nz_idx: Option<usize> = None;
    for (i, pair) in pts.windows(2).enumerate() {
        let a = pair[0];
        let b = pair[1];
        if a == b {
            continue;
        }
        if a.0 != b.0 && a.1 != b.1 {
            return None;
        }
        // Reject collinear or 180°-reversing consecutive segments (prevents KiCad wire_dangling stubs).
        let dir = ((b.0 - a.0).signum(), (b.1 - a.1).signum());
        if let Some((pdx, pdy)) = prev_dir {
            if pdx * dir.1 == pdy * dir.0 {
                return None;
            }
        }
        prev_dir = Some(dir);
        // Reject any overlap or self-intersection between non-adjacent segments of this candidate path.
        if let Some(adj_idx) = last_nz_idx {
            let ax0 = a.0.min(b.0);
            let ax1 = a.0.max(b.0);
            let ay0 = a.1.min(b.1);
            let ay1 = a.1.max(b.1);
            for j in 0..adj_idx {
                let c = pts[j];
                let d = pts[j + 1];
                if c == d {
                    continue;
                }
                if ax0 <= c.0.max(d.0)
                    && c.0.min(d.0) <= ax1
                    && ay0 <= c.1.max(d.1)
                    && c.1.min(d.1) <= ay1
                {
                    return None;
                }
            }
        }
        last_nz_idx = Some(i);
        if !bounds.contains_pt(a.0, a.1) || !bounds.contains_pt(b.0, b.1) {
            return None;
        }
        for &r in body_obs {
            if orth_seg_hits_rect(a, b, r) {
                return None;
            }
        }
        for &op in other_pts {
            if orth_seg_contains_pt(a, b, op) {
                return None;
            }
        }
        for &(wa, wb) in other_wires {
            crossings += orth_seg_vs_other_wire(a, b, wa, wb)?;
        }
        len += (a.0 - b.0).abs() + (a.1 - b.1).abs();
        segs += 1;
    }
    if segs == 0 {
        return None;
    }
    Some(len + (segs - 1) * 4 + crossings * 20)
}

#[inline(never)]
fn route_manhattan_pair(
    p: (i32, i32),
    q: (i32, i32),
    bounds: SchRect,
    body_obs: &[SchRect],
    other_pts: &[(i32, i32)],
    other_wires: &[GridSeg],
) -> Option<Vec<(i32, i32)>> {
    let mut best_cost = i32::MAX;
    let mut best_pts: Option<Vec<(i32, i32)>> = None;

    let try_path = |cand: &[(i32, i32)], best_cost: &mut i32, best_pts: &mut Option<Vec<(i32, i32)>>| {
        if let Some(cost) = eval_orth_path_cost(cand, bounds, body_obs, other_pts, other_wires) {
            if cost < *best_cost {
                *best_cost = cost;
                *best_pts = Some(cand.to_vec());
            }
        }
    };

    // 1. Direct straight segment (0 bends)
    if p.0 == q.0 || p.1 == q.1 {
        try_path(&[p, q], &mut best_cost, &mut best_pts);
    }
    // 2. Single-bend L-shapes
    if p.0 != q.0 && p.1 != q.1 {
        try_path(&[p, (q.0, p.1), q], &mut best_cost, &mut best_pts);
        try_path(&[p, (p.0, q.1), q], &mut best_cost, &mut best_pts);
    }
    // 3. 2-bend Z/U-shapes via clear vertical channel cx
    let cx_lo = ceil_100mil((p.0.min(q.0) - 24).max(bounds.min_x));
    let cx_hi = floor_100mil((p.0.max(q.0) + 24).min(bounds.max_x));
    let mut cx = cx_lo;
    while cx <= cx_hi {
        try_path(&[p, (cx, p.1), (cx, q.1), q], &mut best_cost, &mut best_pts);
        cx += 2;
    }
    // 4. 2-bend Z/U-shapes via clear horizontal channel cy
    let cy_lo = ceil_100mil((p.1.min(q.1) - 24).max(bounds.min_y));
    let cy_hi = floor_100mil((p.1.max(q.1) + 24).min(bounds.max_y));
    let mut cy = cy_lo;
    while cy <= cy_hi {
        try_path(&[p, (p.0, cy), (q.0, cy), q], &mut best_cost, &mut best_pts);
        cy += 2;
    }
    // 5. 3-bend escape detour around dense symbol clusters (only if 0..=2-bend all blocked)
    if best_pts.is_none() {
        let dx_offs = [-4, 4, -8, 8, -2, 2, -12, 12];
        let mut trunk_ys: Vec<i32> = Vec::new();
        let mut ty = cy_lo;
        while ty <= cy_hi {
            trunk_ys.push(ty);
            ty += 4;
        }
        if !trunk_ys.contains(&bounds.min_y) {
            trunk_ys.push(bounds.min_y);
        }
        if !trunk_ys.contains(&bounds.max_y) {
            trunk_ys.push(bounds.max_y);
        }
        for &d1 in &dx_offs {
            let x1 = p.0 + d1;
            if x1 < bounds.min_x || x1 > bounds.max_x {
                continue;
            }
            for &d2 in &dx_offs {
                let x2 = q.0 + d2;
                if x2 < bounds.min_x || x2 > bounds.max_x {
                    continue;
                }
                for &y_mid in &trunk_ys {
                    try_path(
                        &[p, (x1, p.1), (x1, y_mid), (x2, y_mid), (x2, q.1), q],
                        &mut best_cost,
                        &mut best_pts,
                    );
                }
            }
        }
    }

    best_pts
}

fn push_path_segs(pts: &[(i32, i32)], net: &str, out: &mut Vec<SchWire>) {
    for pair in pts.windows(2) {
        if pair[0] != pair[1] {
            out.push(SchWire {
                a: pair[0],
                b: pair[1],
                net: net.to_string(),
            });
        }
    }
}

/// Directly wire short local 2-pin and 3-pin signal clusters whose pins all lie inside the SAME
/// functional zone using clean obstacle-avoiding orthogonal Manhattan channels on the 100-mil grid.
#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn wire_local_zone_signals(
    ctx: &SchCtx<'_>,
    zones: &[SchZoneFrame],
    symbols: &[SchSymbol],
    sym_zone: &[usize],
    power_ports: &[SchPowerPort],
    no_connects: &[SchNoConnect],
    wires: &mut Vec<SchWire>,
    labels: &mut Vec<SchLabel>,
    label_zone: &[usize],
) {
    if zones.is_empty() || symbols.is_empty() || labels.len() < 2 {
        return;
    }

    // Expanded body obstacles (1-step margin around all bodies, plus pin-stem corridors up to
    // 1 step inside tip_pos for IC/Connector boxes so local wires never cross 4-step pin stems
    // or pin numbers at x0-2 / x1+2 while keeping active-net tip_pos reachable).
    let all_body_obs: Vec<SchRect> = symbols
        .iter()
        .map(|s| {
            let mut min_x = s.body_rect.min_x - 1;
            let mut max_x = s.body_rect.max_x + 1;
            if matches!(s.style, SymbolStyle::IcBox | SymbolStyle::ConnectorBox) {
                for p in &s.pins {
                    if p.tip_pos.0 < s.body_rect.min_x {
                        min_x = min_x.min(p.tip_pos.0 + 1);
                    }
                    if p.tip_pos.0 > s.body_rect.max_x {
                        max_x = max_x.max(p.tip_pos.0 - 1);
                    }
                }
            }
            SchRect::new(min_x, s.body_rect.min_y - 1, max_x, s.body_rect.max_y + 1)
        })
        .collect();

    let mut drop_labels: Vec<bool> = vec![false; labels.len()];

    for net in ctx.state.nets.keys() {
        if BoardState::is_ground_net_name(net) || ctx.is_power_rail(net) {
            continue;
        }
        let deg = ctx.net_degree(net);
        if !(2..=3).contains(&deg) {
            continue;
        }

        // Verify ALL board pins of this net exist on this sheet AND belong to the SAME zone.
        let mut target_zone: Option<usize> = None;
        let mut same_zone = true;
        let mut sheet_pins = 0usize;
        for (si, sym) in symbols.iter().enumerate() {
            for pin in &sym.pins {
                if !pin.is_nc && pin.net.as_deref() == Some(net.as_str()) {
                    sheet_pins += 1;
                    let z = sym_zone[si];
                    match target_zone {
                        None => target_zone = Some(z),
                        Some(prev) if prev != z => {
                            same_zone = false;
                            break;
                        }
                        _ => {}
                    }
                }
            }
            if !same_zone {
                break;
            }
        }
        let Some(zi) = target_zone else { continue };
        if !same_zone || sheet_pins != deg || zi >= zones.len() {
            continue;
        }

        // Gather distinct disconnected stub label endpoints on this net inside `zi`.
        let mut stub_pts: Vec<(usize, (i32, i32))> = Vec::new();
        let mut all_lbl_idxs: Vec<usize> = Vec::new();
        for (li, lbl) in labels.iter().enumerate() {
            if !drop_labels[li] && label_zone[li] == zi && lbl.text == *net {
                all_lbl_idxs.push(li);
                if !stub_pts.iter().any(|(_, p)| *p == lbl.pos) {
                    stub_pts.push((li, lbl.pos));
                }
            }
        }
        if stub_pts.len() < 2 || stub_pts.len() > 3 {
            continue;
        }

        let mut min_x = i32::MAX;
        let mut min_y = i32::MAX;
        let mut max_x = i32::MIN;
        let mut max_y = i32::MIN;
        for &(_, (x, y)) in &stub_pts {
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
        if (max_x - min_x) > 140 || (max_y - min_y) > 90 {
            continue;
        }

        let zr = zones[zi].rect;
        let bounds = SchRect::new(
            ceil_100mil(zr.min_x + 2).min(min_x),
            ceil_100mil(zr.min_y + 4).min(min_y),
            floor_100mil(zr.max_x - 2).max(max_x),
            floor_100mil(zr.max_y - 2).max(max_y),
        );

        let mut body_obs: Vec<SchRect> = all_body_obs
            .iter()
            .copied()
            .filter(|r| r.intersects(&bounds))
            .collect();

        let mut other_pts: Vec<(i32, i32)> = Vec::new();
        for sym in symbols {
            for p in &sym.pins {
                if p.net.as_deref() != Some(net.as_str()) {
                    if bounds.contains_pt(p.tip_pos.0, p.tip_pos.1) {
                        other_pts.push(p.tip_pos);
                    }
                    if p.body_pos != p.tip_pos {
                        let stem = SchRect::new(
                            p.body_pos.0.min(p.tip_pos.0),
                            p.body_pos.1.min(p.tip_pos.1),
                            p.body_pos.0.max(p.tip_pos.0),
                            p.body_pos.1.max(p.tip_pos.1),
                        );
                        if stem.intersects(&bounds) {
                            body_obs.push(stem);
                        }
                    }
                }
            }
        }
        for pp in power_ports {
            if pp.net != *net && bounds.contains_pt(pp.pos.0, pp.pos.1) {
                other_pts.push(pp.pos);
            }
        }
        for nc in no_connects {
            if bounds.contains_pt(nc.pos.0, nc.pos.1) {
                other_pts.push(nc.pos);
            }
        }
        for (li, lbl) in labels.iter().enumerate() {
            if !drop_labels[li] && lbl.text != *net && bounds.contains_pt(lbl.pos.0, lbl.pos.1) {
                other_pts.push(lbl.pos);
            }
        }

        let other_wires: Vec<GridSeg> = wires
            .iter()
            .filter(|w| w.net != *net && w.a != w.b)
            .filter(|w| {
                let wr = SchRect::new(
                    w.a.0.min(w.b.0),
                    w.a.1.min(w.b.1),
                    w.a.0.max(w.b.0),
                    w.a.1.max(w.b.1),
                );
                wr.max_x >= bounds.min_x
                    && wr.min_x <= bounds.max_x
                    && wr.max_y >= bounds.min_y
                    && wr.min_y <= bounds.max_y
            })
            .map(|w| (w.a, w.b))
            .collect();

        let mut routed_paths: Vec<Vec<(i32, i32)>> = Vec::new();
        let routed_ok = if stub_pts.len() == 2 {
            if let Some(path) = route_manhattan_pair(
                stub_pts[0].1,
                stub_pts[1].1,
                bounds,
                &body_obs,
                &other_pts,
                &other_wires,
            ) {
                routed_paths.push(path);
                true
            } else {
                false
            }
        } else {
            // 3-stub cluster: route closest pair first, then tap 3rd stub onto routed trunk/endpoints.
            let pts = [stub_pts[0].1, stub_pts[1].1, stub_pts[2].1];
            let mdist = |a: (i32, i32), b: (i32, i32)| (a.0 - b.0).abs() + (a.1 - b.1).abs();
            let (i0, i1, i2) = {
                let d01 = mdist(pts[0], pts[1]);
                let d02 = mdist(pts[0], pts[2]);
                let d12 = mdist(pts[1], pts[2]);
                if d01 <= d02 && d01 <= d12 {
                    (0, 1, 2)
                } else if d02 <= d12 {
                    (0, 2, 1)
                } else {
                    (1, 2, 0)
                }
            };
            if let Some(p1) = route_manhattan_pair(
                pts[i0],
                pts[i1],
                bounds,
                &body_obs,
                &other_pts,
                &other_wires,
            ) {
                // Candidate tap targets along p1 (endpoints, bends, and even-grid midpoints).
                let mut targets: Vec<(i32, i32)> = Vec::new();
                for &pt in &p1 {
                    if !targets.contains(&pt) {
                        targets.push(pt);
                    }
                }
                for pair in p1.windows(2) {
                    let mid = (
                        floor_100mil((pair[0].0 + pair[1].0) / 2),
                        floor_100mil((pair[0].1 + pair[1].1) / 2),
                    );
                    if orth_seg_contains_pt(pair[0], pair[1], mid) && !targets.contains(&mid) {
                        targets.push(mid);
                    }
                }
                let mut best_p2: Option<(i32, Vec<(i32, i32)>)> = None;
                for &tgt in &targets {
                    if let Some(cand) = route_manhattan_pair(
                        pts[i2],
                        tgt,
                        bounds,
                        &body_obs,
                        &other_pts,
                        &other_wires,
                    ) {
                        if let Some(c) =
                            eval_orth_path_cost(&cand, bounds, &body_obs, &other_pts, &other_wires)
                        {
                            if best_p2.as_ref().is_none_or(|(bc, _)| c < *bc) {
                                best_p2 = Some((c, cand));
                            }
                        }
                    }
                }
                if let Some((_, p2)) = best_p2 {
                    routed_paths.push(p1);
                    routed_paths.push(p2);
                    true
                } else {
                    false
                }
            } else {
                false
            }
        };

        if routed_ok {
            for path in &routed_paths {
                push_path_segs(path, net, wires);
            }
            // Keep one canonical net label (preferring any badged label, else first) so the net
            // name stays visible on the wire and KiCad parity remains 100% intact.
            let keep_li = all_lbl_idxs
                .iter()
                .copied()
                .find(|&li| labels[li].badge.is_some())
                .unwrap_or(all_lbl_idxs[0]);
            for &li in &all_lbl_idxs {
                if li != keep_li {
                    drop_labels[li] = true;
                }
            }
        }
    }

    if drop_labels.iter().any(|&d| d) {
        let mut idx = 0usize;
        labels.retain(|_| {
            let keep = !drop_labels[idx];
            idx += 1;
            keep
        });
    }
}

// ---------------------------------------------------------------------------
// Upgrade #5B: Sheet Assembly & Multi-Sheet Pagination
// ---------------------------------------------------------------------------

#[inline(never)]
fn assemble_sheet(
    ctx: &SchCtx<'_>,
    state: &BoardState,
    report: Option<&VerifyReport>,
    zone_groups: [Vec<LocalCell>; 5],
    sheet_index: u16,
    sheet_count: u16,
    subtitle: Option<&str>,
) -> SchematicSheet {
    // Auto-select smallest ISO paper (A4 -> A3 -> A2) that cleanly fits all zones without overlap.
    let mut chosen_paper = SheetPaper::A2;
    let mut chosen_layout: Option<(SchRect, SchRect, Vec<PackedZone>)> = None;
    for paper in [SheetPaper::A4, SheetPaper::A3, SheetPaper::A2] {
        if let Some(layout) = place_zones_on_paper(&zone_groups, paper) {
            chosen_paper = paper;
            chosen_layout = Some(layout);
            break;
        }
    }

    // Fallback for extreme >A2 density: expand sheet dynamically on 100-mil grid with zero overlap.
    let (width_steps, height_steps, border_rect, title_block_rect, packed_zones) =
        if let Some((border, tb, zones)) = chosen_layout {
            let (sw, sh) = chosen_paper.dims_steps();
            (sw, sh, border, tb, zones)
        } else {
            let mut packed = Vec::new();
            let mut y = SHEET_BORDER_INSET_STEPS + 4;
            let mut max_w = 468 - 2 * SHEET_BORDER_INSET_STEPS;
            for (zi, zcells) in zone_groups.into_iter().enumerate() {
                if zcells.is_empty() {
                    continue;
                }
                let mut pz = pack_zone(ALL_ZONE_KINDS[zi], zcells, 420);
                let x = SHEET_BORDER_INSET_STEPS + 4;
                pz.rect = pz.rect.translated(x, y);
                for c in &mut pz.cells {
                    c.translate(x, y);
                }
                max_w = max_w.max(pz.rect.max_x + 4 - SHEET_BORDER_INSET_STEPS);
                y = ceil_100mil(pz.rect.max_y + 4);
                packed.push(pz);
            }
            let sw = ceil_100mil(max_w + 2 * SHEET_BORDER_INSET_STEPS).max(468);
            let sh = ceil_100mil(y + 30 + SHEET_BORDER_INSET_STEPS).max(330);
            let border = SchRect::new(
                SHEET_BORDER_INSET_STEPS,
                SHEET_BORDER_INSET_STEPS,
                floor_100mil(sw - SHEET_BORDER_INSET_STEPS),
                floor_100mil(sh - SHEET_BORDER_INSET_STEPS),
            );
            let tb = SchRect::new(border.max_x - 76, border.max_y - 24, border.max_x, border.max_y);
            (sw, sh, border, tb, packed)
        };

    // Flatten placed zones into final SchematicSheet vectors while tracking per-symbol/label zone.
    let mut zones = Vec::new();
    let mut symbols = Vec::new();
    let mut sym_zone = Vec::new();
    let mut wires = Vec::new();
    let mut labels = Vec::new();
    let mut label_zone = Vec::new();
    let mut no_connects = Vec::new();
    let mut power_ports = Vec::new();

    for (zi, pz) in packed_zones.into_iter().enumerate() {
        zones.push(SchZoneFrame {
            title: pz.kind.title().to_string(),
            rect: pz.rect,
        });
        for c in pz.cells {
            for s in c.symbols {
                symbols.push(s);
                sym_zone.push(zi);
            }
            wires.extend(c.wires);
            for l in c.labels {
                labels.push(l);
                label_zone.push(zi);
            }
            no_connects.extend(c.no_connects);
            power_ports.extend(c.power_ports);
        }
    }

    // Upgrade #5A: route short intra-zone 2/3-pin signal clusters via obstacle-free Manhattan channels.
    wire_local_zone_signals(
        ctx,
        &zones,
        &symbols,
        &sym_zone,
        &power_ports,
        &no_connects,
        &mut wires,
        &mut labels,
        &label_zone,
    );

    // Collect pin tips, power ports, and labels as wire split points per net.
    let mut extra_pts: Vec<(String, (i32, i32))> = Vec::new();
    for s in &symbols {
        for p in &s.pins {
            if let Some(ref n) = p.net {
                extra_pts.push((n.clone(), p.tip_pos));
            }
        }
    }
    for pp in &power_ports {
        extra_pts.push((pp.net.clone(), pp.pos));
    }
    for l in &labels {
        extra_pts.push((l.text.clone(), l.pos));
    }

    let mut junctions = Vec::new();
    split_wires_and_emit_junctions(&mut wires, &mut junctions, &extra_pts);

    // Title block metadata
    let base_title = state
        .labels
        .iter()
        .find(|l| l.auto_refdes.is_none() && !l.text.trim().is_empty())
        .map(|l| l.text.clone())
        .unwrap_or_else(|| "TRACERA SCHEMATIC".to_string());
    let title = match subtitle {
        Some(sub) => format!("{} · {} ({}/{})", base_title, sub, sheet_index, sheet_count),
        None => base_title,
    };
    let phase_badge = if state.outline.is_some() {
        "PHASE 2 · PCB".to_string()
    } else {
        "PHASE 1 · CIRCUIT".to_string()
    };
    let net_count = ctx.net_counts.iter().filter(|(_, c)| *c >= 2).count();
    let erc_errors = report.map_or(0, |r| r.erc_errors.len());
    let lint_warnings = report.map_or(0, |r| r.lint_warnings.len());
    let mut top_diagnostics = Vec::new();
    if let Some(rep) = report {
        for v in rep
            .erc_errors
            .iter()
            .chain(rep.lint_warnings.iter().filter(|v| is_schematic_relevant_violation(v.kind)))
            .take(5)
        {
            let tag = if v.severity == Severity::Error {
                "ERR"
            } else {
                "WRN"
            };
            top_diagnostics.push(format!("[{}] {}", tag, v.message));
        }
    }
    let power_summary = build_power_summary(ctx);
    let root_uuid = if subtitle.is_some() {
        det_uuid(&format!("sch:sheet:{}", sheet_index))
    } else {
        det_uuid("sch:root")
    };

    let mut sheet = SchematicSheet {
        paper: chosen_paper,
        width_steps,
        height_steps,
        border_rect,
        title_block_rect,
        root_uuid,
        title_block: SchTitleBlock {
            title,
            phase_badge,
            part_count: symbols.len(),
            net_count,
            erc_errors,
            lint_warnings,
            power_summary,
            top_diagnostics,
        },
        zones,
        symbols,
        wires,
        junctions,
        labels,
        no_connects,
        power_ports,
        pwr_flags: Vec::new(),
        erc_markers: Vec::new(),
        sheet_index,
        sheet_count,
        sub_sheets: Vec::new(),
    };

    populate_cross_refs(&mut sheet);
    emit_pwr_flags(&mut sheet);
    if let Some(rep) = report {
        resolve_erc_markers(&mut sheet, rep);
    }

    sheet
}

/// Annotate labels on nets shared across multiple paginated sub-sheets with cross-sheet port
/// markers (`S1`, `S2`, ...) so inter-sheet connectivity is immediately clear in SVG/PNG/KiCad.
#[inline(never)]
fn annotate_cross_sheet_ports(ctx: &SchCtx<'_>, sub_sheets: &mut [SchematicSheet]) {
    let mut net_sheets: Vec<(String, Vec<u16>)> = Vec::new();
    for sh in sub_sheets.iter() {
        for sym in &sh.symbols {
            for pin in &sym.pins {
                if pin.is_nc {
                    continue;
                }
                let Some(ref n) = pin.net else { continue };
                if BoardState::is_ground_net_name(n) || ctx.is_power_rail(n) {
                    continue;
                }
                if let Some((_, list)) = net_sheets.iter_mut().find(|(k, _)| k == n) {
                    if !list.contains(&sh.sheet_index) {
                        list.push(sh.sheet_index);
                    }
                } else {
                    net_sheets.push((n.clone(), vec![sh.sheet_index]));
                }
            }
        }
    }
    for sh in sub_sheets.iter_mut() {
        for lbl in &mut sh.labels {
            let Some((_, sheets)) = net_sheets.iter().find(|(k, _)| k == &lbl.text) else {
                continue;
            };
            if sheets.len() < 2 {
                continue;
            }
            let mut sref = String::new();
            for &si in sheets {
                if si != sh.sheet_index {
                    if !sref.is_empty() {
                        sref.push(',');
                    }
                    sref.push('S');
                    push_u64(&mut sref, si as u64);
                }
            }
            if !sref.is_empty() {
                lbl.cross_ref = match lbl.cross_ref.take() {
                    Some(prev) if !prev.is_empty() => Some(format!("{},{}", prev, sref)),
                    _ => Some(sref),
                };
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Public Entry Point
// ---------------------------------------------------------------------------

/// Build the complete deterministic `SchematicSheet` IR on exact `1.27 mm` (`50 mil`) Y-down steps.
pub fn build_schematic(state: &BoardState, report: Option<&VerifyReport>) -> SchematicSheet {
    let mut ctx = SchCtx::new(state);
    let cells = build_macro_cells(&mut ctx);

    // Group cells into functional zones (preserving deterministic ZoneKind order, zero BTreeMap).
    let mut zone_groups: [Vec<LocalCell>; 5] = std::array::from_fn(|_| Vec::new());
    for c in cells {
        zone_groups[c.zone as usize].push(c);
    }

    let non_mech_count = ctx
        .included
        .iter()
        .filter(|r| ctx.comp(r).mount_type != MountType::Mech)
        .count();
    let non_empty_zones = zone_groups.iter().filter(|g| !g.is_empty()).count();
    let paginate = non_mech_count > 48 && non_empty_zones >= 2;

    let saved_groups = if paginate {
        Some(zone_groups.clone())
    } else {
        None
    };

    let mut sheet = assemble_sheet(&ctx, state, report, zone_groups, 1, 1, None);

    if let Some(all_groups) = saved_groups {
        // Default 3 functional sheet buckets:
        //   1: Power & USB/Protection, 2: MCU Core & Sensors, 3: Interfaces & Drivers
        const DEFAULT_BUCKETS: [(&str, &[ZoneKind]); 3] = [
            ("POWER & USB", &[ZoneKind::PowerSupply, ZoneKind::UsbEsd]),
            ("MCU CORE & SENSORS", &[ZoneKind::McuCore, ZoneKind::AnalogSensors]),
            ("INTERFACES & DRIVERS", &[ZoneKind::InterfacesDebug]),
        ];
        let mut buckets: Vec<(&str, Vec<ZoneKind>)> = Vec::new();
        for &(title, kinds) in &DEFAULT_BUCKETS {
            let active: Vec<ZoneKind> = kinds
                .iter()
                .copied()
                .filter(|k| !all_groups[*k as usize].is_empty())
                .collect();
            if !active.is_empty() {
                buckets.push((title, active));
            }
        }
        // Fallback: if >= 2 non-empty zones fell into a single default bucket, split per zone.
        if buckets.len() < 2 {
            buckets.clear();
            for kind in ALL_ZONE_KINDS {
                if !all_groups[kind as usize].is_empty() {
                    buckets.push((kind.title(), vec![kind]));
                }
            }
        }
        if buckets.len() >= 2 {
            let total = buckets.len() as u16;
            let mut sub_sheets = Vec::with_capacity(buckets.len());
            for (bi, (subtitle, kinds)) in buckets.into_iter().enumerate() {
                let mut sub_groups: [Vec<LocalCell>; 5] = std::array::from_fn(|_| Vec::new());
                for k in kinds {
                    sub_groups[k as usize] = all_groups[k as usize].clone();
                }
                sub_sheets.push(assemble_sheet(
                    &ctx,
                    state,
                    report,
                    sub_groups,
                    (bi + 1) as u16,
                    total,
                    Some(subtitle),
                ));
            }
            annotate_cross_sheet_ports(&ctx, &mut sub_sheets);
            sheet.sheet_index = 1;
            sheet.sheet_count = 1;
            sheet.sub_sheets = sub_sheets;
        }
    }

    sheet
}

// ---------------------------------------------------------------------------
// Crate-Local Unit Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};
    use crate::board::{HoleType, Layer, Net, NetClass, PadRef, PadShape};
    use crate::geom_exact::{Pt, RectNm};
    use crate::verify::DrcViolation;
    use std::sync::Arc;

    fn mk_pad(id: &str, pin_type: PinType, hole_type: HoleType) -> Pad {
        Pad {
            id: id.into(),
            pos: Pt::new(0, 0),
            size: (600_000, 600_000),
            rot_mdeg: 0,
            shape: PadShape::Rect,
            hole_type,
            drill_nm: if hole_type == HoleType::None { 0 } else { 800_000 },
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: Vec::new(),
            pin_type,
            thermal_relief: true,
            fine_pitch: false,
        }
    }

    fn mk_comp(
        refdes: &str,
        fp: &str,
        value: &str,
        mount: MountType,
        pads: Vec<Pad>,
        aliases: &[(&str, &[&str])],
    ) -> Component {
        let mut pin_aliases = BTreeMap::new();
        for &(k, vs) in aliases {
            pin_aliases.insert(k.into(), vs.iter().map(|s| s.to_string()).collect());
        }
        Component {
            refdes: refdes.into(),
            footprint_name: fp.into(),
            value: value.into(),
            lcsc: Some("C12345".into()),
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
            courtyard: RectNm::new(-1_000_000, -1_000_000, 1_000_000, 1_000_000),
            body: RectNm::new(-500_000, -500_000, 500_000, 500_000),
            pads,
            pin_aliases,
            nc_pads: BTreeSet::new(),
            silk: Vec::new(),
            courtyard_extra: Vec::new(),
            thermal_vias: Vec::new(),
        }
    }

    fn add_net(st: &mut BoardState, name: &str, pads: &[(&str, &str)], pwr: bool, v_mv: Option<i64>) {
        let cls = NetClass {
            voltage_mv: v_mv,
            ..Default::default()
        };
        Arc::make_mut(&mut st.nets).insert(
            name.into(),
            Net {
                name: name.into(),
                pads: pads.iter().map(|(r, p)| PadRef::new(*r, *p)).collect(),
                class: cls,
                power_source: pwr,
            },
        );
    }

    #[test]
    fn test_fmt_step_mm_and_det_uuid_determinism() {
        assert_eq!(fmt_step_mm(0), "0");
        assert_eq!(fmt_step_mm(1), "1.27");
        assert_eq!(fmt_step_mm(2), "2.54");
        assert_eq!(fmt_step_mm(10), "12.7");
        assert_eq!(fmt_step_mm(100), "127");
        assert_eq!(fmt_step_mm(-2), "-2.54");

        let u1 = det_uuid("fp:U1");
        let u2 = det_uuid("fp:U1");
        assert_eq!(u1, u2);
        assert_eq!(u1.len(), 36);
        assert_eq!(&u1[14..15], "5");
        assert!(matches!(&u1[19..20], "8" | "9" | "a" | "b"));
        assert_ne!(u1, det_uuid("fp:U2"));
    }

    #[test]
    fn test_representative_mixed_voltage_board_invariants() {
        // Exercises all 8 macro-cell passes + staggered 24V/3V3 power lanes + USB-C 8L/8R
        // + NPTH peg & Mech fiducial skip + NC passive downgrade + PWR_FLAG + ERC markers.
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);

        // Fiducial (Mech, unconnected -> MUST skip)
        comps.insert(
            "F1".into(),
            mk_comp("F1", "Fiducial_1mm", "", MountType::Mech, vec![mk_pad("1", PinType::Nc, HoleType::None)], &[]),
        );
        // Testpoint (Mech, connected -> MUST keep)
        comps.insert(
            "TP1".into(),
            mk_comp("TP1", "TestPoint_1mm", "TP", MountType::Mech, vec![mk_pad("1", PinType::Passive, HoleType::None)], &[]),
        );
        // 24V screw terminal (<=3 pins, pure power/GND -> absorbed into PowerStageChain)
        comps.insert(
            "J_IN".into(),
            mk_comp(
                "J_IN",
                "ScrewTerminal_2P",
                "24V",
                MountType::Tht,
                vec![mk_pad("1", PinType::Passive, HoleType::Pth), mk_pad("2", PinType::Passive, HoleType::Pth)],
                &[("VMOT", &["1"]), ("GND", &["2"])],
            ),
        );
        // TVS shunt diode
        comps.insert(
            "D_TVS".into(),
            mk_comp(
                "D_TVS",
                "DIODE_SMB",
                "SMBJ24A",
                MountType::Smd,
                vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)],
                &[("A", &["1"]), ("K", &["2"])],
            ),
        );
        // Bulk 24V cap
        comps.insert(
            "C_BULK".into(),
            mk_comp(
                "C_BULK",
                "CAP_1206",
                "10uF_50V",
                MountType::Smd,
                vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)],
                &[],
            ),
        );
        // 24V -> 5V DPAK regulator
        comps.insert(
            "U_5V".into(),
            mk_comp(
                "U_5V",
                "DPAK",
                "LM7805",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                    mk_pad("3", PinType::Passive, HoleType::None),
                ],
                &[("VIN", &["1"]), ("VOUT", &["2"]), ("GND", &["3"])],
            ),
        );
        // 5V -> 3V3 AMS1117 with duplicate PwrOut pins (2 & 4)
        comps.insert(
            "U_3V3".into(),
            mk_comp(
                "U_3V3",
                "AMS1117_SOT223",
                "AMS1117-3.3",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrOut, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                    mk_pad("4", PinType::PwrOut, HoleType::None),
                ],
                &[("GND", &["1"]), ("VOUT", &["2", "4"]), ("VIN", &["3"])],
            ),
        );
        // Dual-rail IC (24V VMOT + 3V3 VDD) -> tests Staggered-Lane Power Invariant!
        comps.insert(
            "U_DRV".into(),
            mk_comp(
                "U_DRV",
                "QFN-16",
                "DRV8871",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrIn, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                    mk_pad("4", PinType::PwrIn, HoleType::None),
                    mk_pad("5", PinType::Out, HoleType::None),
                    mk_pad("6", PinType::In, HoleType::None),
                    mk_pad("7", PinType::Nc, HoleType::None),
                ],
                &[
                    ("VMOT", &["1"]),
                    ("VDD", &["2"]),
                    ("GND1", &["3"]),
                    ("GND2", &["4"]),
                    ("ISENSE", &["5"]),
                    ("PWM_IN", &["6"]),
                    ("NC7", &["7"]),
                ],
            ),
        );
        // Series bridge: R_SHNT + R_GAIN
        comps.insert(
            "R_SHNT".into(),
            mk_comp("R_SHNT", "RES_1206", "0.05", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );
        comps.insert(
            "R_GAIN".into(),
            mk_comp("R_GAIN", "RES_0603", "10k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );
        // Decoupling cap for U_DRV
        comps.insert(
            "C_DVDD".into(),
            mk_comp("C_DVDD", "CAP_0603", "100nF", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );
        // Pull-up resistor
        comps.insert(
            "R_FLT".into(),
            mk_comp("R_FLT", "RES_0603", "10k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );
        // LED chain
        comps.insert(
            "R_LED".into(),
            mk_comp("R_LED", "RES_0603", "1k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );
        comps.insert(
            "D_LED".into(),
            mk_comp("D_LED", "LED_0603", "green", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[("A", &["1"]), ("K", &["2"])]),
        );
        // 16-pin USB-C + 2 NPTH pegs (NPTH pegs MUST be skipped, 16 copper pads balanced 8L/8R!)
        let mut usbc_pads = vec![
            mk_pad("A1B12", PinType::PwrOut, HoleType::None),
            mk_pad("B1A12", PinType::PwrOut, HoleType::None),
            mk_pad("A4B9", PinType::PwrOut, HoleType::None),
            mk_pad("B4A9", PinType::PwrOut, HoleType::None),
            mk_pad("A5", PinType::Bidir, HoleType::None),
            mk_pad("B5", PinType::Bidir, HoleType::None),
            mk_pad("A6", PinType::Bidir, HoleType::None),
            mk_pad("B6", PinType::Bidir, HoleType::None),
            mk_pad("A7", PinType::Bidir, HoleType::None),
            mk_pad("B7", PinType::Bidir, HoleType::None),
            mk_pad("A8", PinType::Bidir, HoleType::None),
            mk_pad("B8", PinType::Bidir, HoleType::None),
            mk_pad("SH1", PinType::Passive, HoleType::Pth),
            mk_pad("SH2", PinType::Passive, HoleType::Pth),
            mk_pad("SH3", PinType::Passive, HoleType::Pth),
            mk_pad("SH4", PinType::Passive, HoleType::Pth),
            mk_pad("PEG1", PinType::Nc, HoleType::Npth),
            mk_pad("PEG2", PinType::Nc, HoleType::Npth),
        ];
        // Mark SBU1/SBU2 as NC
        let mut usbc = mk_comp(
            "J_USB",
            "USB_C_Receptacle_HRO_TYPE-C-31-M-12",
            "USB-C-16P",
            MountType::Smd,
            std::mem::take(&mut usbc_pads),
            &[
                ("GND", &["A1B12", "B1A12"]),
                ("VBUS", &["A4B9", "B4A9"]),
                ("CC1", &["A5"]),
                ("CC2", &["B5"]),
                ("DP", &["A6", "B6"]),
                ("DN", &["A7", "B7"]),
                ("SBU1", &["A8"]),
                ("SBU2", &["B8"]),
                ("SHIELD", &["SH1", "SH2", "SH3", "SH4"]),
            ],
        );
        usbc.nc_pads.insert("A8".into());
        usbc.nc_pads.insert("B8".into());
        comps.insert("J_USB".into(), usbc);

        // Nets
        add_net(&mut st, "VMOT", &[("J_IN", "1"), ("D_TVS", "2"), ("C_BULK", "1"), ("U_5V", "1"), ("U_DRV", "1")], true, Some(24_000));
        add_net(&mut st, "5V", &[("U_5V", "2"), ("U_3V3", "3")], true, Some(5_000));
        add_net(&mut st, "3V3", &[("U_3V3", "2"), ("U_3V3", "4"), ("U_DRV", "2"), ("C_DVDD", "1"), ("R_FLT", "1"), ("R_LED", "1")], true, Some(3_300));
        add_net(&mut st, "VBUS", &[("J_USB", "A4B9"), ("J_USB", "B4A9")], true, Some(5_000));
        add_net(
            &mut st,
            "GND",
            &[
                ("J_IN", "2"), ("D_TVS", "1"), ("C_BULK", "2"), ("U_5V", "3"), ("U_3V3", "1"),
                ("U_DRV", "3"), ("U_DRV", "4"), ("R_SHNT", "2"), ("C_DVDD", "2"), ("D_LED", "2"),
                ("J_USB", "A1B12"), ("J_USB", "B1A12"), ("J_USB", "SH1"), ("J_USB", "SH2"), ("J_USB", "SH3"), ("J_USB", "SH4"),
            ],
            false,
            Some(0),
        );
        add_net(&mut st, "ISENSE", &[("U_DRV", "5"), ("R_SHNT", "1"), ("R_GAIN", "1")], false, None);
        add_net(&mut st, "ISENSE_FILT", &[("R_GAIN", "2"), ("TP1", "1")], false, None);
        add_net(&mut st, "PWM_IN", &[("U_DRV", "6"), ("R_FLT", "2")], false, None);
        add_net(&mut st, "LED_A", &[("R_LED", "2"), ("D_LED", "1")], false, None);
        // 1-pin dangling net -> must NOT emit label!
        add_net(&mut st, "DANGLING_1PIN", &[("J_USB", "A5")], false, None);

        let mut rep = VerifyReport::default();
        rep.erc_errors.push(
            DrcViolation::erc(ViolationKind::ErcSinglePinNet, "dangling net DANGLING_1PIN", None)
                .with_target(Some("J_USB".into()), Some("A5".into()), Some("DANGLING_1PIN".into())),
        );

        let sheet = build_schematic(&st, Some(&rep));

        // 1. Fiducial skipped, TP1 kept, every included component appears once
        assert!(!sheet.symbols.iter().any(|s| s.refdes == "F1"));
        assert!(sheet.symbols.iter().any(|s| s.refdes == "TP1"));

        // 2. USB-C has 16 copper pins (NPTH PEG1/PEG2 skipped) balanced 8L / 8R and sanitized kicad_ref
        let j_usb = sheet.symbols.iter().find(|s| s.refdes == "J_USB").unwrap();
        assert_eq!(j_usb.kicad_ref, "J_USB1");
        assert_eq!(j_usb.pins.len(), 16);
        assert_eq!(j_usb.pins.iter().filter(|p| p.side == PinSide::Left).count(), 8);
        assert_eq!(j_usb.pins.iter().filter(|p| p.side == PinSide::Right).count(), 8);
        assert_eq!(j_usb.body_rect.height(), 20); // 25.4 mm!

        // 3. No 1-pin net label ever emitted
        assert!(!sheet.labels.iter().any(|l| l.text == "DANGLING_1PIN"));

        // 4. Hard ERC PinType invariants:
        //    - Zero PinType::Nc emitted (all NC downgraded to Passive + SchNoConnect)
        //    - Zero PinType::PwrOut on GND
        //    - At most one PinType::PwrOut per net (3V3, VBUS)
        let mut pwr_out_counts: BTreeMap<&str, usize> = BTreeMap::new();
        for s in &sheet.symbols {
            for p in &s.pins {
                assert_ne!(p.pin_type, PinType::Nc);
                if p.pin_type == PinType::PwrOut {
                    let n = p.net.as_deref().unwrap();
                    assert!(!BoardState::is_ground_net_name(n));
                    *pwr_out_counts.entry(n).or_insert(0) += 1;
                }
            }
        }
        for (net, cnt) in pwr_out_counts {
            assert!(cnt <= 1, "net {} has {} PwrOut pins", net, cnt);
        }

        // 5. Staggered-Lane Power Invariant on U_DRV: VMOT and 3V3 power ports have distinct X!
        let u_drv = sheet.symbols.iter().find(|s| s.refdes == "U_DRV").unwrap();
        let vmot_pin = u_drv.pins.iter().find(|p| p.display_name == "VMOT").unwrap();
        let vdd_pin = u_drv.pins.iter().find(|p| p.display_name == "VDD").unwrap();
        assert!(vmot_pin.tip_pos.1 < vdd_pin.tip_pos.1, "24V VMOT must sit above 3V3 VDD");
        let u_drv_vmot_x = sheet
            .wires
            .iter()
            .find(|w| w.net == "VMOT" && (w.a == vmot_pin.tip_pos || w.b == vmot_pin.tip_pos))
            .map(|w| if w.a == vmot_pin.tip_pos { w.b.0 } else { w.a.0 })
            .unwrap();
        let u_drv_vdd_x = sheet
            .wires
            .iter()
            .find(|w| w.net == "3V3" && (w.a == vdd_pin.tip_pos || w.b == vdd_pin.tip_pos))
            .map(|w| if w.a == vdd_pin.tip_pos { w.b.0 } else { w.a.0 })
            .unwrap();
        assert_ne!(u_drv_vmot_x, u_drv_vdd_x, "24V VMOT and 3V3 VDD must use distinct staggered X lanes");

        // 6. Zero overlapping zone frames and zero title-block overlap
        for i in 0..sheet.zones.len() {
            assert!(
                !sheet.zones[i].rect.intersects(&sheet.title_block_rect),
                "zone {} overlaps title block",
                sheet.zones[i].title
            );
            for j in (i + 1)..sheet.zones.len() {
                assert!(
                    !sheet.zones[i].rect.intersects(&sheet.zones[j].rect),
                    "zone {} overlaps zone {}",
                    sheet.zones[i].title,
                    sheet.zones[j].title
                );
            }
        }

        // 7. Zero different-net wire endpoint collisions!
        let mut pt_net: BTreeMap<(i32, i32), &str> = BTreeMap::new();
        for w in &sheet.wires {
            for pt in [w.a, w.b] {
                if let Some(&prev) = pt_net.get(&pt) {
                    assert_eq!(prev, w.net.as_str(), "different-net wire short at {:?}", pt);
                } else {
                    pt_net.insert(pt, w.net.as_str());
                }
            }
        }

        // 8. PWR_FLAG emitted on GND and VMOT/5V (passive reg), NOT on 3V3/VBUS (already have PwrOut!)
        assert!(sheet.pwr_flags.iter().any(|f| f.net == "GND"));
        assert!(sheet.pwr_flags.iter().any(|f| f.net == "VMOT"));
        assert!(!sheet.pwr_flags.iter().any(|f| f.net == "3V3"));

        // 9. ERC marker resolved onto J_USB.A5!
        assert_eq!(sheet.erc_markers.len(), 1);
        let a5_pin = j_usb.pins.iter().find(|p| p.pad_id == "A5").unwrap();
        assert_eq!(sheet.erc_markers[0].pos, a5_pin.tip_pos);

        // 10. Zone lookup returns valid [A-H][1-6]
        let z = sheet.zone_of(j_usb.pos.0, j_usb.pos.1);
        assert_eq!(z.len(), 2);
        assert!(('A'..='H').contains(&z.chars().next().unwrap()));
        assert!(('1'..='6').contains(&z.chars().nth(1).unwrap()));

        // 11. Byte-for-byte determinism across repeated builds
        let sheet2 = build_schematic(&st, Some(&rep));
        assert_eq!(sheet, sheet2);
    }

    #[test]
    fn test_crystal_button_decoupling_ladder_pullbank_and_verify_helpers() {
        use crate::verify::VerifyMode;
        assert_eq!(VerifyMode::Circuit.as_str(), "circuit");
        assert_eq!(VerifyMode::Board.as_str(), "pcb");
        assert_eq!(VerifyReport::default().mode, VerifyMode::Board);

        let v = DrcViolation::lint(
            ViolationKind::CircuitI2cPullup,
            "missing pullup",
            None,
            None,
        )
        .with_target(Some("U1".into()), None, Some("SDA".into()));
        assert_eq!(v.severity, Severity::Warning);
        assert_eq!(v.refdes.as_deref(), Some("U1"));
        assert_eq!(v.net.as_deref(), Some("SDA"));

        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);
        comps.insert(
            "U1".into(),
            mk_comp(
                "U1",
                "LQFP-32",
                "STM32",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrIn, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                    mk_pad("4", PinType::Bidir, HoleType::None),
                    mk_pad("5", PinType::Bidir, HoleType::None),
                    mk_pad("6", PinType::In, HoleType::None),
                    mk_pad("7", PinType::Bidir, HoleType::None),
                    mk_pad("8", PinType::Bidir, HoleType::None),
                ],
                &[
                    ("VDD1", &["1"]),
                    ("VDD2", &["2"]),
                    ("GND", &["3"]),
                    ("OSC_IN", &["4"]),
                    ("OSC_OUT", &["5"]),
                    ("NRST", &["6"]),
                    ("SDA", &["7"]),
                    ("SCL", &["8"]),
                ],
            ),
        );
        // Crystal + 2 load caps
        comps.insert(
            "Y1".into(),
            mk_comp(
                "Y1",
                "XTAL_3225",
                "16MHz",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                    mk_pad("3", PinType::Passive, HoleType::None),
                    mk_pad("4", PinType::Passive, HoleType::None),
                ],
                &[("X1", &["1"]), ("X2", &["3"]), ("GND", &["2", "4"])],
            ),
        );
        for c in ["C_X1", "C_X2"] {
            comps.insert(
                c.into(),
                mk_comp(c, "CAP_0603", "18pF", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
            );
        }
        // Reset button + pullup
        let mut sw = mk_comp(
            "SW_RST",
            "TACT_SWITCH",
            "RESET",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::Passive, HoleType::None),
                mk_pad("2", PinType::Passive, HoleType::None),
                mk_pad("3", PinType::Passive, HoleType::None),
                mk_pad("4", PinType::Passive, HoleType::None),
            ],
            &[],
        );
        sw.nc_pads.insert("3".into());
        sw.nc_pads.insert("4".into());
        comps.insert("SW_RST".into(), sw);
        comps.insert(
            "R_RST".into(),
            mk_comp("R_RST", "RES_0603", "10k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );
        // 3-cap decoupling ladder for U1
        for c in ["C_DEC1", "C_DEC2", "C_DEC3"] {
            comps.insert(
                c.into(),
                mk_comp(c, "CAP_0603", "100nF", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
            );
        }
        // I2C pull-up bank
        for r in ["R_SDA", "R_SCL"] {
            comps.insert(
                r.into(),
                mk_comp(r, "RES_0603", "4.7k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
            );
        }

        add_net(
            &mut st,
            "3V3",
            &[("U1", "1"), ("U1", "2"), ("R_RST", "1"), ("C_DEC1", "1"), ("C_DEC2", "1"), ("C_DEC3", "1"), ("R_SDA", "1"), ("R_SCL", "1")],
            true,
            Some(3_300),
        );
        add_net(
            &mut st,
            "GND",
            &[("U1", "3"), ("Y1", "2"), ("Y1", "4"), ("C_X1", "2"), ("C_X2", "2"), ("SW_RST", "2"), ("C_DEC1", "2"), ("C_DEC2", "2"), ("C_DEC3", "2")],
            false,
            Some(0),
        );
        add_net(&mut st, "OSC_IN", &[("U1", "4"), ("Y1", "1"), ("C_X1", "1")], false, None);
        add_net(&mut st, "OSC_OUT", &[("U1", "5"), ("Y1", "3"), ("C_X2", "1")], false, None);
        add_net(&mut st, "NRST", &[("U1", "6"), ("R_RST", "2"), ("SW_RST", "1")], false, None);
        add_net(&mut st, "SDA", &[("U1", "7"), ("R_SDA", "2")], false, None);
        add_net(&mut st, "SCL", &[("U1", "8"), ("R_SCL", "2")], false, None);

        let sheet = build_schematic(&st, None);
        assert_eq!(sheet.title_block.phase_badge, "PHASE 1 · CIRCUIT");
        assert_eq!(sheet.symbols.len(), 11);
        // Must emit explicit T-junctions on the 3-cap decoupling ladder & collector bus!
        assert!(!sheet.junctions.is_empty(), "expected T-junctions on decoupling ladder & crystal/collector buses");
        // Verify decoupling ladder caps share exact same Y and spacing >= 8 steps (10.16 mm >= 7.62 mm + label)
        let mut dec_xs: Vec<i32> = ["C_DEC1", "C_DEC2", "C_DEC3"]
            .iter()
            .map(|r| sheet.symbols.iter().find(|s| s.refdes == *r).unwrap().pos.0)
            .collect();
        dec_xs.sort_unstable();
        assert!(dec_xs[1] - dec_xs[0] >= 8);
        assert_eq!(dec_xs[1] - dec_xs[0], dec_xs[2] - dec_xs[1]);
        // SW_RST NC pins 3 and 4 must have SchNoConnect markers directly on their tips!
        let sw_sym = sheet.symbols.iter().find(|s| s.refdes == "SW_RST").unwrap();
        for pid in ["3", "4"] {
            let p = sw_sym.pins.iter().find(|p| p.pad_id == pid).unwrap();
            assert!(p.is_nc);
            assert!(sheet.no_connects.iter().any(|nc| nc.pos == p.tip_pos));
        }
    }

    #[test]
    fn test_dpak_tab_right_and_motor_outputs_not_power_rails() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);

        // DPAK regulator with BOTH built-in "TAB" and user "VOUT" alias on pad 2!
        comps.insert(
            "U_5V".into(),
            mk_comp(
                "U_5V",
                "DPAK",
                "LM7805_DPAK",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                    mk_pad("3", PinType::Passive, HoleType::None),
                ],
                &[("VIN", &["1"]), ("TAB", &["2"]), ("VOUT", &["2"]), ("GND", &["3"])],
            ),
        );
        comps.insert(
            "U_3V3".into(),
            mk_comp(
                "U_3V3",
                "AMS1117_SOT223",
                "AMS1117-3.3",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrOut, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                    mk_pad("4", PinType::PwrOut, HoleType::None),
                ],
                &[("GND", &["1"]), ("VOUT", &["2", "4"]), ("VIN", &["3"])],
            ),
        );
        comps.insert(
            "U_DRV".into(),
            mk_comp(
                "U_DRV",
                "QFN-16",
                "DRV8871",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::Out, HoleType::None),
                    mk_pad("4", PinType::Out, HoleType::None),
                    mk_pad("6", PinType::PwrIn, HoleType::None),
                    mk_pad("14", PinType::PwrIn, HoleType::None),
                ],
                &[
                    ("VMOT", &["1"]),
                    ("OUTA", &["2"]),
                    ("OUTB", &["4"]),
                    ("GND", &["6"]),
                    ("VDD", &["14"]),
                ],
            ),
        );
        comps.insert(
            "J_MOT".into(),
            mk_comp(
                "J_MOT",
                "ScrewTerminal_2P",
                "MOTOR",
                MountType::Tht,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::Pth),
                    mk_pad("2", PinType::Passive, HoleType::Pth),
                ],
                &[("OUTA", &["1"]), ("OUTB", &["2"])],
            ),
        );

        add_net(&mut st, "VMOT", &[("U_5V", "1"), ("U_DRV", "1")], true, Some(24_000));
        add_net(&mut st, "5V", &[("U_5V", "2"), ("U_3V3", "3")], true, Some(5_000));
        add_net(&mut st, "3V3", &[("U_3V3", "2"), ("U_3V3", "4"), ("U_DRV", "14")], true, Some(3_300));
        add_net(&mut st, "GND", &[("U_5V", "3"), ("U_3V3", "1"), ("U_DRV", "6")], false, Some(0));

        // High-voltage/high-current motor phase outputs (NOT power_source!)
        for (nm, drv_pad, mot_pad) in [("OUTA", "2", "1"), ("OUTB", "4", "2")] {
            Arc::make_mut(&mut st.nets).insert(
                nm.into(),
                Net {
                    name: nm.into(),
                    pads: vec![PadRef::new("U_DRV", drv_pad), PadRef::new("J_MOT", mot_pad)],
                    class: NetClass {
                        voltage_mv: Some(24_000),
                        current_ma: Some(3_000),
                        ..Default::default()
                    },
                    power_source: false,
                },
            );
        }

        let sheet = build_schematic(&st, None);

        // 1. DPAK pin 2 (TAB/VOUT) must sit on PinSide::Right so 5V flows left-to-right!
        let u_5v = sheet.symbols.iter().find(|s| s.refdes == "U_5V").unwrap();
        let tab_pin = u_5v.pins.iter().find(|p| p.pad_id == "2").unwrap();
        assert_eq!(tab_pin.side, PinSide::Right, "DPAK TAB/VOUT pin 2 must be on RIGHT side");
        assert!(tab_pin.tip_pos.0 > u_5v.body_rect.max_x);
        // No 5V wire may run horizontally through U_5V's body!
        for w in &sheet.wires {
            if w.net == "5V" && w.a.1 == w.b.1 {
                let wx0 = w.a.0.min(w.b.0);
                let wx1 = w.a.0.max(w.b.0);
                assert!(
                    !(wx0 < u_5v.body_rect.max_x && wx1 > u_5v.body_rect.min_x),
                    "5V wire {:?} crossed through U_5V body {:?}",
                    w,
                    u_5v.body_rect
                );
            }
        }

        // 2. OUTA/OUTB must NOT be promoted to SchPowerPort or PWR: summary!
        assert!(!sheet.power_ports.iter().any(|p| p.net == "OUTA" || p.net == "OUTB"));
        assert!(
            !sheet.title_block.power_summary.contains("OUTA")
                && !sheet.title_block.power_summary.contains("OUTB"),
            "PWR summary leaked motor outputs: {}",
            sheet.title_block.power_summary
        );
        assert_eq!(sheet.title_block.power_summary, "VMOT -> 5V -> 3V3 | GND");

        // 3. OUTA/OUTB must render as crisp net labels with their 24V 3A badge on RIGHT side of U_DRV!
        for nm in ["OUTA", "OUTB"] {
            let lbl = sheet.labels.iter().find(|l| l.text == nm).unwrap();
            assert_eq!(lbl.badge.as_deref(), Some("24V 3A"));
            let u_drv = sheet.symbols.iter().find(|s| s.refdes == "U_DRV").unwrap();
            let p = u_drv.pins.iter().find(|p| p.net.as_deref() == Some(nm)).unwrap();
            assert_eq!(p.side, PinSide::Right);
        }
    }

    #[test]
    fn test_shorted_regulator_vout_still_gets_right_power_port() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);
        comps.insert(
            "U_REG".into(),
            mk_comp(
                "U_REG",
                "AMS1117_SOT223",
                "AMS1117-3.3",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrOut, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                    mk_pad("4", PinType::PwrOut, HoleType::None),
                ],
                &[("GND", &["1"]), ("VOUT", &["2", "4"]), ("VIN", &["3"])],
            ),
        );
        comps.insert(
            "R1".into(),
            mk_comp(
                "R1",
                "RES_0603",
                "10k",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        // Short VIN and VOUT onto the exact same 5V rail with NO output bulk cap!
        add_net(
            &mut st,
            "5V",
            &[("U_REG", "3"), ("U_REG", "2"), ("U_REG", "4"), ("R1", "1")],
            true,
            Some(5_000),
        );
        add_net(&mut st, "GND", &[("U_REG", "1"), ("R1", "2")], false, Some(0));

        let sheet = build_schematic(&st, None);
        let reg = sheet.symbols.iter().find(|s| s.refdes == "U_REG").unwrap();
        let left_port = sheet
            .power_ports
            .iter()
            .any(|p| p.net == "5V" && p.pos.0 < reg.body_rect.min_x);
        let right_port = sheet
            .power_ports
            .iter()
            .any(|p| p.net == "5V" && p.pos.0 > reg.body_rect.max_x && p.pos.0 <= reg.body_rect.max_x + 12);
        assert!(left_port, "shorted regulator VIN must keep left 5V power port");
        assert!(
            right_port,
            "shorted regulator VOUT must still get right-side 5V power port (never dangling!)"
        );
        // Zero 5V wire may cross horizontally through U_REG's body!
        for w in &sheet.wires {
            if w.net == "5V" && w.a.1 == w.b.1 {
                let wx0 = w.a.0.min(w.b.0);
                let wx1 = w.a.0.max(w.b.0);
                assert!(
                    !(wx0 < reg.body_rect.max_x && wx1 > reg.body_rect.min_x),
                    "5V wire {:?} crossed through shorted U_REG body {:?}",
                    w,
                    reg.body_rect
                );
            }
        }
    }

    #[test]
    fn test_five_zone_30_part_board_packs_cleanly_on_a3() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);

        // Zone 1: PowerSupply (J_PWR + U_5V + C_5V + U_3V3 + C_3V3)
        comps.insert(
            "J_PWR".into(),
            mk_comp("J_PWR", "ScrewTerminal_2P", "24V", MountType::Tht, vec![mk_pad("1", PinType::Passive, HoleType::Pth), mk_pad("2", PinType::Passive, HoleType::Pth)], &[("VIN_24V", &["1"]), ("GND", &["2"])]),
        );
        comps.insert(
            "U_5V".into(),
            mk_comp("U_5V", "DPAK", "LM7805", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None), mk_pad("3", PinType::Passive, HoleType::None)], &[("VIN", &["1"]), ("TAB", &["2"]), ("VOUT", &["2"]), ("GND", &["3"])]),
        );
        comps.insert(
            "C_5V".into(),
            mk_comp("C_5V", "CAP_0805", "10uF", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );
        comps.insert(
            "U_3V3".into(),
            mk_comp("U_3V3", "AMS1117_SOT223", "AMS1117-3.3", MountType::Smd, vec![mk_pad("1", PinType::PwrIn, HoleType::None), mk_pad("2", PinType::PwrOut, HoleType::None), mk_pad("3", PinType::PwrIn, HoleType::None), mk_pad("4", PinType::PwrOut, HoleType::None)], &[("GND", &["1"]), ("VOUT", &["2", "4"]), ("VIN", &["3"])]),
        );
        comps.insert(
            "C_3V3".into(),
            mk_comp("C_3V3", "CAP_0805", "10uF", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );

        // Zone 2: UsbEsd (J_USB + U_ESD + R_CC1 + R_CC2)
        comps.insert(
            "J_USB".into(),
            mk_comp(
                "J_USB",
                "USB_C_Receptacle_HRO_TYPE-C-31-M-12",
                "USB-C-16P",
                MountType::Smd,
                vec![
                    mk_pad("A1B12", PinType::PwrOut, HoleType::None),
                    mk_pad("B1A12", PinType::PwrOut, HoleType::None),
                    mk_pad("A4B9", PinType::PwrOut, HoleType::None),
                    mk_pad("B4A9", PinType::PwrOut, HoleType::None),
                    mk_pad("A5", PinType::Bidir, HoleType::None),
                    mk_pad("B5", PinType::Bidir, HoleType::None),
                    mk_pad("A6", PinType::Bidir, HoleType::None),
                    mk_pad("B6", PinType::Bidir, HoleType::None),
                    mk_pad("A7", PinType::Bidir, HoleType::None),
                    mk_pad("B7", PinType::Bidir, HoleType::None),
                    mk_pad("SH1", PinType::Passive, HoleType::Pth),
                    mk_pad("SH2", PinType::Passive, HoleType::Pth),
                ],
                &[("GND", &["A1B12", "B1A12"]), ("VBUS", &["A4B9", "B4A9"]), ("CC1", &["A5"]), ("CC2", &["B5"]), ("DP", &["A6", "B6"]), ("DN", &["A7", "B7"]), ("SHIELD", &["SH1", "SH2"])],
            ),
        );
        comps.insert(
            "U_ESD".into(),
            mk_comp("U_ESD", "USBLC6-2SC6", "USBLC6", MountType::Smd, vec![mk_pad("1", PinType::Bidir, HoleType::None), mk_pad("2", PinType::PwrIn, HoleType::None), mk_pad("3", PinType::Bidir, HoleType::None), mk_pad("5", PinType::PwrIn, HoleType::None)], &[("IO1", &["1"]), ("GND", &["2"]), ("IO2", &["3"]), ("VBUS", &["5"])]),
        );
        for r in ["R_CC1", "R_CC2"] {
            comps.insert(r.into(), mk_comp(r, "RES_0603", "5.1k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        }

        // Zone 3: McuCore (32-pin LQFP + 3 dec caps + crystal + 2 load caps + reset button & pullup)
        let mut mcu_pads = Vec::new();
        for i in 1..=32 {
            mcu_pads.push(mk_pad(&i.to_string(), PinType::Bidir, HoleType::None));
        }
        comps.insert(
            "U1".into(),
            mk_comp(
                "U1",
                "LQFP-32",
                "STM32_DAQ",
                MountType::Smd,
                mcu_pads,
                &[
                    ("VDD1", &["1"]), ("USB_DN", &["3"]), ("USB_DP", &["4"]), ("NRST", &["6"]),
                    ("GND1", &["8"]), ("OSC_IN", &["9"]), ("OSC_OUT", &["10"]), ("SWDIO", &["13"]),
                    ("SWCLK", &["14"]), ("GND2", &["16"]), ("VDD2", &["17"]), ("SPI_CS", &["19"]),
                    ("SPI_CLK", &["20"]), ("SPI_MOSI", &["21"]), ("SPI_MISO", &["22"]),
                    ("SDA", &["25"]), ("SCL", &["26"]), ("LED_RUN", &["28"]), ("VDD3", &["32"]),
                ],
            ),
        );
        for c in ["C_DEC1", "C_DEC2", "C_DEC3"] {
            comps.insert(c.into(), mk_comp(c, "CAP_0603", "100nF", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        }
        comps.insert("Y1".into(), mk_comp("Y1", "XTAL_3225", "16MHz", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None), mk_pad("3", PinType::Passive, HoleType::None), mk_pad("4", PinType::Passive, HoleType::None)], &[("X1", &["1"]), ("X2", &["3"]), ("GND", &["2", "4"])]));
        for c in ["C_X1", "C_X2"] {
            comps.insert(c.into(), mk_comp(c, "CAP_0603", "18pF", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        }
        comps.insert("SW_RST".into(), mk_comp("SW_RST", "TACT_SWITCH", "RESET", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        comps.insert("R_RST".into(), mk_comp("R_RST", "RES_0603", "10k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));

        // Zone 4: AnalogSensors (U_ADC + C_ADC)
        comps.insert(
            "U_ADC".into(),
            mk_comp("U_ADC", "DFN-10", "ADS_SPI", MountType::Smd, vec![mk_pad("1", PinType::In, HoleType::None), mk_pad("2", PinType::In, HoleType::None), mk_pad("3", PinType::In, HoleType::None), mk_pad("4", PinType::Out, HoleType::None), mk_pad("5", PinType::PwrIn, HoleType::None), mk_pad("6", PinType::In, HoleType::None), mk_pad("10", PinType::PwrIn, HoleType::None)], &[("SPI_CS", &["1"]), ("SPI_CLK", &["2"]), ("SPI_MOSI", &["3"]), ("SPI_MISO", &["4"]), ("GND", &["5"]), ("AIN0", &["6"]), ("VDD", &["10"])]),
        );
        comps.insert("C_ADC".into(), mk_comp("C_ADC", "CAP_0603", "100nF", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));

        // Zone 5: InterfacesDebug (J_AIN + J_I2C + J_SWD + R_SDA + R_SCL + R_LED + D_LED)
        comps.insert("J_AIN".into(), mk_comp("J_AIN", "JST_PH_4P", "JST-PH-4", MountType::Tht, vec![mk_pad("1", PinType::Passive, HoleType::Pth), mk_pad("2", PinType::Passive, HoleType::Pth), mk_pad("4", PinType::Passive, HoleType::Pth)], &[("3V3", &["1"]), ("AIN0", &["2"]), ("GND", &["4"])]));
        comps.insert("J_I2C".into(), mk_comp("J_I2C", "JST_SH_4P", "QWIIC", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None), mk_pad("3", PinType::Passive, HoleType::None), mk_pad("4", PinType::Passive, HoleType::None)], &[("GND", &["1"]), ("3V3", &["2"]), ("SDA", &["3"]), ("SCL", &["4"])]));
        comps.insert("J_SWD".into(), mk_comp("J_SWD", "Header_1x4", "SWD", MountType::Tht, vec![mk_pad("1", PinType::Passive, HoleType::Pth), mk_pad("2", PinType::Passive, HoleType::Pth), mk_pad("3", PinType::Passive, HoleType::Pth), mk_pad("4", PinType::Passive, HoleType::Pth)], &[("SWDIO", &["1"]), ("SWCLK", &["2"]), ("GND", &["3"]), ("3V3", &["4"])]));
        for r in ["R_SDA", "R_SCL"] {
            comps.insert(r.into(), mk_comp(r, "RES_0603", "4.7k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        }
        comps.insert("R_LED".into(), mk_comp("R_LED", "RES_0603", "1k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        comps.insert("D_LED".into(), mk_comp("D_LED", "LED_0603", "green", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[("A", &["1"]), ("K", &["2"])]));

        add_net(&mut st, "VIN_24V", &[("J_PWR", "1"), ("U_5V", "1")], true, Some(24_000));
        add_net(&mut st, "5V", &[("U_5V", "2"), ("C_5V", "1"), ("U_3V3", "3")], true, Some(5_000));
        add_net(&mut st, "VBUS", &[("J_USB", "A4B9"), ("J_USB", "B4A9"), ("U_ESD", "5")], true, Some(5_000));
        add_net(&mut st, "3V3", &[("U_3V3", "2"), ("U_3V3", "4"), ("C_3V3", "1"), ("U1", "1"), ("U1", "17"), ("U1", "32"), ("C_DEC1", "1"), ("C_DEC2", "1"), ("C_DEC3", "1"), ("R_RST", "1"), ("U_ADC", "10"), ("C_ADC", "1"), ("J_AIN", "1"), ("J_I2C", "2"), ("J_SWD", "4"), ("R_SDA", "1"), ("R_SCL", "1")], true, Some(3_300));
        add_net(&mut st, "GND", &[("J_PWR", "2"), ("U_5V", "3"), ("C_5V", "2"), ("U_3V3", "1"), ("C_3V3", "2"), ("J_USB", "A1B12"), ("J_USB", "B1A12"), ("J_USB", "SH1"), ("J_USB", "SH2"), ("U_ESD", "2"), ("R_CC1", "2"), ("R_CC2", "2"), ("U1", "8"), ("U1", "16"), ("C_DEC1", "2"), ("C_DEC2", "2"), ("C_DEC3", "2"), ("Y1", "2"), ("Y1", "4"), ("C_X1", "2"), ("C_X2", "2"), ("SW_RST", "2"), ("U_ADC", "5"), ("C_ADC", "2"), ("J_AIN", "4"), ("J_I2C", "1"), ("J_SWD", "3"), ("D_LED", "2")], false, Some(0));
        add_net(&mut st, "CC1", &[("J_USB", "A5"), ("R_CC1", "1")], false, None);
        add_net(&mut st, "CC2", &[("J_USB", "B5"), ("R_CC2", "1")], false, None);
        add_net(&mut st, "USB_DP", &[("J_USB", "A6"), ("J_USB", "B6"), ("U_ESD", "1"), ("U1", "4")], false, None);
        add_net(&mut st, "USB_DN", &[("J_USB", "A7"), ("J_USB", "B7"), ("U_ESD", "3"), ("U1", "3")], false, None);
        add_net(&mut st, "NRST", &[("U1", "6"), ("R_RST", "2"), ("SW_RST", "1")], false, None);
        add_net(&mut st, "OSC_IN", &[("U1", "9"), ("Y1", "1"), ("C_X1", "1")], false, None);
        add_net(&mut st, "OSC_OUT", &[("U1", "10"), ("Y1", "3"), ("C_X2", "1")], false, None);
        add_net(&mut st, "SWDIO", &[("U1", "13"), ("J_SWD", "1")], false, None);
        add_net(&mut st, "SWCLK", &[("U1", "14"), ("J_SWD", "2")], false, None);
        add_net(&mut st, "SPI_CS", &[("U1", "19"), ("U_ADC", "1")], false, None);
        add_net(&mut st, "SPI_CLK", &[("U1", "20"), ("U_ADC", "2")], false, None);
        add_net(&mut st, "SPI_MOSI", &[("U1", "21"), ("U_ADC", "3")], false, None);
        add_net(&mut st, "SPI_MISO", &[("U1", "22"), ("U_ADC", "4")], false, None);
        add_net(&mut st, "AIN0", &[("U_ADC", "6"), ("J_AIN", "2")], false, None);
        add_net(&mut st, "SDA", &[("U1", "25"), ("J_I2C", "3"), ("R_SDA", "2")], false, None);
        add_net(&mut st, "SCL", &[("U1", "26"), ("J_I2C", "4"), ("R_SCL", "2")], false, None);
        add_net(&mut st, "LED_RUN", &[("U1", "28"), ("R_LED", "1")], false, None);
        add_net(&mut st, "LED_A", &[("R_LED", "2"), ("D_LED", "1")], false, None);

        let sheet = build_schematic(&st, None);
        assert_eq!(sheet.zones.len(), 5, "expected all 5 functional zones");
        assert_eq!(sheet.paper, SheetPaper::A3, "5-zone 26-part board must pack cleanly on A3");
        for i in 0..sheet.zones.len() {
            assert!(!sheet.zones[i].rect.intersects(&sheet.title_block_rect));
            for j in (i + 1)..sheet.zones.len() {
                assert!(!sheet.zones[i].rect.intersects(&sheet.zones[j].rect));
            }
        }
        assert_eq!(sheet, build_schematic(&st, None));
    }

    #[test]
    fn test_2pin_crystal_no_orphan_gnd_nc_x2_and_non_gnd_extra_pad() {
        // 1. 2-pin crystal without load caps: x2 falls back to pad "2", X2 unconnected -> SchNoConnect,
        //    and ZERO floating orphan GND power ports!
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);
        comps.insert(
            "U1".into(),
            mk_comp(
                "U1",
                "QFN-16",
                "MCU",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::In, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[("OSC_IN", &["1"]), ("SIG_AUX", &["2"])],
            ),
        );
        comps.insert(
            "Y1".into(),
            mk_comp(
                "Y1",
                "XTAL_HC49_2P",
                "32.768kHz",
                MountType::Tht,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::Pth),
                    mk_pad("2", PinType::Passive, HoleType::Pth),
                ],
                &[],
            ),
        );
        // 4-pin crystal with non-GND extra pad 4 wired to SIG_AUX and pad 2 on AGND
        comps.insert(
            "Y2".into(),
            mk_comp(
                "Y2",
                "XTAL_3225",
                "16MHz",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                    mk_pad("3", PinType::Passive, HoleType::None),
                    mk_pad("4", PinType::Passive, HoleType::None),
                ],
                &[("X1", &["1"]), ("X2", &["3"])],
            ),
        );
        comps.insert(
            "C_X".into(),
            mk_comp(
                "C_X",
                "CAP_0603",
                "18pF",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        add_net(&mut st, "OSC_IN", &[("U1", "1"), ("Y1", "1"), ("Y2", "1")], false, None);
        add_net(&mut st, "OSC_OUT", &[("Y2", "3"), ("C_X", "1")], false, None);
        add_net(&mut st, "AGND", &[("Y2", "2"), ("C_X", "2")], false, Some(0));
        add_net(&mut st, "SIG_AUX", &[("U1", "2"), ("Y2", "4")], false, None);

        let sheet = build_schematic(&st, None);
        let y1 = sheet.symbols.iter().find(|s| s.refdes == "Y1").expect("Y1 present");
        let y1_p2 = y1.pins.iter().find(|p| p.pad_id == "2").expect("Y1 pad 2 emitted");
        assert!(y1_p2.is_nc);
        assert!(
            sheet.no_connects.iter().any(|nc| nc.pos == y1_p2.tip_pos),
            "unconnected X2 on 2-pin crystal must get SchNoConnect"
        );
        // Zero hardcoded "GND" ports anywhere (only AGND!)
        assert!(!sheet.power_ports.iter().any(|pp| pp.net == "GND"));
        assert!(sheet.power_ports.iter().any(|pp| pp.net == "AGND" && pp.is_gnd));
        // Y2 extra pad 4 on SIG_AUX must NOT be wired to AGND; must get SIG_AUX label!
        let y2 = sheet.symbols.iter().find(|s| s.refdes == "Y2").expect("Y2 present");
        let y2_p4 = y2.pins.iter().find(|p| p.pad_id == "4").expect("Y2 pad 4");
        assert!(sheet.wires.iter().any(|w| w.net == "SIG_AUX" && (w.a == y2_p4.tip_pos || w.b == y2_p4.tip_pos)));
        assert!(!sheet.wires.iter().any(|w| w.net == "AGND" && (w.a == y2_p4.tip_pos || w.b == y2_p4.tip_pos)));
    }

    #[test]
    fn test_preserve_agnd_dgnd_pgnd_and_plus_rails() {
        // Verify leading '+' rail names are recognized
        assert_eq!(infer_rail_mv_from_name("+3V3"), Some(3_300));
        assert_eq!(infer_rail_mv_from_name("+5V"), Some(5_000));
        assert_eq!(infer_rail_mv_from_name("+12V"), Some(12_000));
        assert_eq!(infer_rail_mv_from_name("+24V"), Some(24_000));
        assert_eq!(infer_rail_mv_from_name("+1V8"), Some(1_800));

        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);
        comps.insert(
            "U_REG1".into(),
            mk_comp(
                "U_REG1",
                "AMS1117_SOT223",
                "LDO-5V",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrOut, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                ],
                &[("GND", &["1"]), ("VOUT", &["2"]), ("VIN", &["3"])],
            ),
        );
        comps.insert(
            "U_REG2".into(),
            mk_comp(
                "U_REG2",
                "AMS1117_SOT223",
                "LDO-3V3",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrOut, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                ],
                &[("GND", &["1"]), ("VOUT", &["2"]), ("VIN", &["3"])],
            ),
        );
        comps.insert(
            "C_BULK".into(),
            mk_comp(
                "C_BULK",
                "CAP_0805",
                "10uF",
                MountType::Smd,
                vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)],
                &[],
            ),
        );
        comps.insert(
            "U_MCU".into(),
            mk_comp(
                "U_MCU",
                "QFN-16",
                "MCU",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrIn, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                ],
                &[("VDD", &["1"]), ("DGND", &["2"]), ("AGND", &["3"])],
            ),
        );
        comps.insert(
            "C_A".into(),
            mk_comp(
                "C_A",
                "CAP_0603",
                "100nF",
                MountType::Smd,
                vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)],
                &[],
            ),
        );
        comps.insert(
            "C_D".into(),
            mk_comp(
                "C_D",
                "CAP_0603",
                "100nF",
                MountType::Smd,
                vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)],
                &[],
            ),
        );
        add_net(&mut st, "+12V", &[("U_REG1", "3"), ("C_BULK", "1")], true, Some(12_000));
        add_net(&mut st, "+5V", &[("U_REG1", "2"), ("U_REG2", "3")], true, Some(5_000));
        add_net(&mut st, "+3V3", &[("U_REG2", "2"), ("U_MCU", "1"), ("C_A", "1"), ("C_D", "1")], true, Some(3_300));
        add_net(&mut st, "PGND", &[("U_REG1", "1"), ("C_BULK", "2")], false, Some(0));
        add_net(&mut st, "DGND", &[("U_REG2", "1"), ("U_MCU", "2"), ("C_D", "2")], false, Some(0));
        add_net(&mut st, "AGND", &[("U_MCU", "3"), ("C_A", "2")], false, Some(0));

        let sheet = build_schematic(&st, None);
        // Zero hardcoded "GND" wires or power ports!
        assert!(!sheet.wires.iter().any(|w| w.net == "GND"));
        assert!(!sheet.power_ports.iter().any(|pp| pp.net == "GND"));
        // All three ground nets have dedicated SchPowerPorts
        assert!(sheet.power_ports.iter().any(|pp| pp.net == "PGND" && pp.is_gnd));
        assert!(sheet.power_ports.iter().any(|pp| pp.net == "DGND" && pp.is_gnd));
        assert!(sheet.power_ports.iter().any(|pp| pp.net == "AGND" && pp.is_gnd));
        // Separate AGND and DGND decoupling cells -> distinct power ports
        let agnd_ports: Vec<_> = sheet.power_ports.iter().filter(|pp| pp.net == "AGND").collect();
        let dgnd_ports: Vec<_> = sheet.power_ports.iter().filter(|pp| pp.net == "DGND").collect();
        assert!(agnd_ports.len() >= 2);
        assert!(dgnd_ports.len() >= 2);
        for ap in &agnd_ports {
            for dp in &dgnd_ports {
                assert_ne!(ap.pos, dp.pos, "AGND and DGND ports must never overlap");
            }
        }
    }

    #[test]
    fn test_staggered_box_gnd_lanes_and_power_epad_classification() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);
        comps.insert(
            "U_DRV".into(),
            mk_comp(
                "U_DRV",
                "QFN-16",
                "DRV",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::In, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                    mk_pad("4", PinType::PwrIn, HoleType::None),
                    mk_pad("EP", PinType::PwrIn, HoleType::None),
                ],
                &[
                    ("VDD", &["1"]),
                    ("EN", &["2"]),
                    ("AGND", &["3"]),
                    ("GND", &["4"]),
                    ("EPAD", &["EP"]),
                ],
            ),
        );
        comps.insert(
            "J1".into(),
            mk_comp(
                "J1",
                "Header_1x5",
                "HDR",
                MountType::Tht,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::Pth),
                    mk_pad("2", PinType::Passive, HoleType::Pth),
                    mk_pad("3", PinType::Passive, HoleType::Pth),
                    mk_pad("4", PinType::Passive, HoleType::Pth),
                    mk_pad("5", PinType::Passive, HoleType::Pth),
                ],
                &[],
            ),
        );
        add_net(&mut st, "3V3", &[("U_DRV", "1"), ("J1", "1")], true, Some(3_300));
        add_net(&mut st, "DRV_EN", &[("U_DRV", "2"), ("J1", "2")], false, None);
        add_net(&mut st, "AGND", &[("U_DRV", "3"), ("J1", "3")], false, Some(0));
        add_net(&mut st, "GND", &[("U_DRV", "4"), ("J1", "4")], false, Some(0));
        add_net(&mut st, "VMOT", &[("U_DRV", "EP"), ("J1", "5")], true, Some(24_000));

        let sheet = build_schematic(&st, None);
        let u = sheet.symbols.iter().find(|s| s.refdes == "U_DRV").unwrap();
        let ep_pin = u.pins.iter().find(|p| p.pad_id == "EP").unwrap();
        let en_pin = u.pins.iter().find(|p| p.pad_id == "2").unwrap();
        let agnd_pin = u.pins.iter().find(|p| p.pad_id == "3").unwrap();
        let gnd_pin = u.pins.iter().find(|p| p.pad_id == "4").unwrap();
        // EPAD wired to VMOT must be classified in l_pwr (ABOVE EN and AGND/GND)!
        assert!(ep_pin.tip_pos.1 < en_pin.tip_pos.1, "VMOT EPAD must sit in l_pwr above signal pins");
        assert!(en_pin.tip_pos.1 < agnd_pin.tip_pos.1);

        // AGND and GND drops on U_DRV left side must use distinct staggered X lanes!
        let agnd_drop_x = sheet
            .wires
            .iter()
            .find(|w| w.net == "AGND" && w.a.0 == w.b.0 && w.a.1 == agnd_pin.tip_pos.1)
            .map(|w| w.a.0)
            .expect("AGND vertical drop wire");
        let gnd_drop_x = sheet
            .wires
            .iter()
            .find(|w| w.net == "GND" && w.a.0 == w.b.0 && w.a.1 == gnd_pin.tip_pos.1)
            .map(|w| w.a.0)
            .expect("GND vertical drop wire");
        assert_ne!(agnd_drop_x, gnd_drop_x, "AGND and GND must use staggered drop X lanes");
        // Upper run (AGND) must sit further outward (smaller X on left side) than lower run (GND) -> zero crossing!
        assert!(agnd_drop_x < gnd_drop_x);
    }

    #[test]
    fn test_4pin_wired_tact_switch_button_pull_and_standalone_high_side() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);
        // 4-pin tact switch SW_BTN (low-side -> ButtonPullCell) with ALL 4 pins wired!
        comps.insert(
            "SW_BTN".into(),
            mk_comp(
                "SW_BTN",
                "SW_Tact_4P",
                "RESET",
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
        // 4-pin tact switch SW_HI (high-side 3V3 <-> WAKE, no GND -> StandaloneCell routed via emit_box_symbol!)
        comps.insert(
            "SW_HI".into(),
            mk_comp(
                "SW_HI",
                "SW_Tact_4P",
                "WAKE",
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
        comps.insert(
            "U1".into(),
            mk_comp(
                "U1",
                "QFN-16",
                "MCU",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::In, HoleType::None),
                    mk_pad("2", PinType::In, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                    mk_pad("4", PinType::PwrIn, HoleType::None),
                ],
                &[("NRST", &["1"]), ("WAKE", &["2"]), ("VDD", &["3"]), ("GND", &["4"])],
            ),
        );
        add_net(&mut st, "NRST", &[("U1", "1"), ("SW_BTN", "1"), ("SW_BTN", "2")], false, None);
        add_net(&mut st, "GND", &[("U1", "4"), ("SW_BTN", "3"), ("SW_BTN", "4")], false, Some(0));
        add_net(&mut st, "3V3", &[("U1", "3"), ("SW_HI", "1"), ("SW_HI", "2")], true, Some(3_300));
        add_net(&mut st, "WAKE", &[("U1", "2"), ("SW_HI", "3"), ("SW_HI", "4")], false, None);

        let sheet = build_schematic(&st, None);
        // SW_BTN: all 4 pins emitted and every wired pin touches a wire!
        let sw_btn = sheet.symbols.iter().find(|s| s.refdes == "SW_BTN").unwrap();
        assert_eq!(sw_btn.pins.len(), 4);
        for p in &sw_btn.pins {
            assert!(
                sheet.wires.iter().any(|w| w.a == p.tip_pos || w.b == p.tip_pos),
                "SW_BTN pad {} at {:?} must not be floating",
                p.pad_id,
                p.tip_pos
            );
        }
        // SW_HI: >2 copper pads standalone -> emitted via emit_box_symbol (IcBox) with all 4 pads wired!
        let sw_hi = sheet.symbols.iter().find(|s| s.refdes == "SW_HI").unwrap();
        assert_eq!(sw_hi.style, SymbolStyle::IcBox);
        assert_eq!(sw_hi.pins.len(), 4);
        for p in &sw_hi.pins {
            assert!(
                sheet.wires.iter().any(|w| w.a == p.tip_pos || w.b == p.tip_pos),
                "SW_HI pad {} at {:?} must not be floating",
                p.pad_id,
                p.tip_pos
            );
        }
    }

    #[test]
    fn test_is_board_only_for_kicad_and_led_mid_net_label() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);
        // Pure NPTH mounting hole -> board_only
        comps.insert(
            "H1".into(),
            mk_comp(
                "H1",
                "MountingHole_M3",
                "",
                MountType::Mech,
                vec![mk_pad("1", PinType::Passive, HoleType::Npth)],
                &[],
            ),
        );
        // Unwired fiducial (copper pad, MountType::Mech) -> board_only
        comps.insert(
            "F1".into(),
            mk_comp(
                "F1",
                "Fiducial_1mm",
                "",
                MountType::Mech,
                vec![mk_pad("1", PinType::Passive, HoleType::None)],
                &[],
            ),
        );
        // Grounded mounting hole (copper pad, MountType::Mech, wired to GND) -> NOT board_only
        comps.insert(
            "H_GND".into(),
            mk_comp(
                "H_GND",
                "MountingHole_M3_Pad",
                "",
                MountType::Mech,
                vec![mk_pad("1", PinType::Passive, HoleType::Pth)],
                &[],
            ),
        );
        // LED + current-limiting resistor chain (mid_net = LED_A)
        comps.insert(
            "R_LED".into(),
            mk_comp(
                "R_LED",
                "RES_0603",
                "1k",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            ),
        );
        comps.insert(
            "D_LED".into(),
            mk_comp(
                "D_LED",
                "LED_0603",
                "GRN",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[("A", &["1"]), ("K", &["2"])],
            ),
        );
        add_net(&mut st, "3V3", &[("R_LED", "1")], true, Some(3_300));
        add_net(&mut st, "LED_A", &[("R_LED", "2"), ("D_LED", "1")], false, None);
        add_net(&mut st, "GND", &[("D_LED", "2"), ("H_GND", "1")], false, Some(0));

        assert!(is_board_only_for_kicad(&st, &st.components["H1"]));
        assert!(is_board_only_for_kicad(&st, &st.components["F1"]));
        assert!(!is_board_only_for_kicad(&st, &st.components["H_GND"]));
        assert!(!is_board_only_for_kicad(&st, &st.components["R_LED"]));
        assert!(!is_board_only_for_kicad(&st, &st.components["D_LED"]));

        let sheet = build_schematic(&st, None);
        assert!(!sheet.symbols.iter().any(|s| s.refdes == "H1" || s.refdes == "F1"));
        assert!(sheet.symbols.iter().any(|s| s.refdes == "H_GND"));
        // LED_A mid_net MUST be explicitly labeled on the right tap for KiCad 8 --schematic-parity!
        let led_lbl = sheet
            .labels
            .iter()
            .find(|l| l.text == "LED_A")
            .expect("build_led_chain_cells must attach explicit SchLabel for mid_net");
        assert_eq!(led_lbl.dir, LabelDir::Right);
        assert!(
            sheet
                .wires
                .iter()
                .any(|w| w.net == "LED_A" && (w.a == led_lbl.pos || w.b == led_lbl.pos)),
            "LED_A label must sit on a wire endpoint"
        );
    }

    #[test]
    fn test_kicad_footprints_topo_psu_mosfet_divider_rc_sensors_and_marker_filter() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);

        // 1. Topology-detected 2-stage power chain (NO VIN/VOUT aliases!): U3 (VBUS->VBAT) -> U2 (VBAT->3V3)
        //    plus PROG bias resistor R1, bulk caps C1/C2, and 1-pin battery pads PBp/PBn!
        comps.insert(
            "U3".into(),
            mk_comp(
                "U3",
                "SOT-23-5",
                "TP4054",
                MountType::Smd,
                (1..=5).map(|i| mk_pad(&i.to_string(), PinType::Passive, HoleType::None)).collect(),
                &[],
            ),
        );
        comps.insert(
            "U2".into(),
            mk_comp(
                "U2",
                "SOT-23-5",
                "TLV75733",
                MountType::Smd,
                (1..=5).map(|i| mk_pad(&i.to_string(), PinType::Passive, HoleType::None)).collect(),
                &[],
            ),
        );
        comps.insert(
            "R1".into(),
            mk_comp("R1", "R_0402_1005Metric", "3.3k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );
        comps.insert(
            "C1".into(),
            mk_comp("C1", "C_0603_1608Metric", "10u", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );
        comps.insert(
            "C2".into(),
            mk_comp("C2", "C_0603_1608Metric", "22u", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]),
        );
        comps.insert(
            "PBp".into(),
            mk_comp("PBp", "", "PAD_BATT", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None)], &[]),
        );
        comps.insert(
            "PBn".into(),
            mk_comp("PBn", "", "PAD_BATT", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None)], &[]),
        );

        // 2. MCU (U1) + RC reset filter (R4 + C6 on EN) + Voltage divider (R8 + R9 + C7 on VBATSENSE)
        comps.insert(
            "U1".into(),
            mk_comp(
                "U1",
                "ESP32-S3-WROOM-1",
                "ESP32-S3",
                MountType::Smd,
                (1..=12).map(|i| mk_pad(&i.to_string(), PinType::Passive, HoleType::None)).collect(),
                &[],
            ),
        );
        comps.insert("R4".into(), mk_comp("R4", "R_0402_1005Metric", "10k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        comps.insert("C6".into(), mk_comp("C6", "C_0402_1005Metric", "1u", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        comps.insert("R8".into(), mk_comp("R8", "R_0402_1005Metric", "100k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        comps.insert("R9".into(), mk_comp("R9", "R_0402_1005Metric", "100k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        comps.insert("C7".into(), mk_comp("C7", "C_0402_1005Metric", "100n", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));

        // 3. MOSFET driver channel: Q1 (SOT-23) + R10 (gate pulldown) + D1 (D_SOD-123 flyback) + M1 (MOTOR_8520)
        comps.insert(
            "Q1".into(),
            mk_comp("Q1", "SOT-23", "AO3400A", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None), mk_pad("3", PinType::Passive, HoleType::None)], &[]),
        );
        comps.insert("R10".into(), mk_comp("R10", "R_0402_1005Metric", "100k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        comps.insert("D1".into(), mk_comp("D1", "D_SOD-123", "B5819W", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        comps.insert(
            "M1".into(),
            mk_comp(
                "M1",
                "",
                "MOTOR_8520",
                MountType::Smd,
                vec![
                    mk_pad("P", PinType::Passive, HoleType::None),
                    mk_pad("N", PinType::Passive, HoleType::None),
                    mk_pad("H", PinType::Nc, HoleType::Npth),
                ],
                &[],
            ),
        );

        // 4. Sensor IC (U6 IST8310) + degree-2 support cap (C12 on MAGC1) + pull-up (R14 on FLOWINT)
        comps.insert(
            "U6".into(),
            mk_comp("U6", "LGA-16", "IST8310", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None), mk_pad("3", PinType::Passive, HoleType::None), mk_pad("4", PinType::Passive, HoleType::None)], &[]),
        );
        comps.insert("C12".into(), mk_comp("C12", "C_0603_1608Metric", "10u", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        comps.insert("R14".into(), mk_comp("R14", "R_0402_1005Metric", "10k", MountType::Smd, vec![mk_pad("1", PinType::Passive, HoleType::None), mk_pad("2", PinType::Passive, HoleType::None)], &[]));
        comps.insert(
            "J1".into(),
            mk_comp("J1", "USB_C_Receptacle_HRO", "USB-C", MountType::Smd, vec![mk_pad("A4", PinType::Passive, HoleType::None), mk_pad("A1", PinType::Passive, HoleType::None)], &[]),
        );

        add_net(&mut st, "VBUS", &[("J1", "A4"), ("U3", "4")], true, None);
        add_net(&mut st, "VBAT", &[("U3", "3"), ("U2", "1"), ("U2", "3"), ("C1", "1"), ("PBp", "1"), ("R8", "2"), ("D1", "1"), ("M1", "P")], true, None);
        add_net(&mut st, "3V3", &[("U2", "5"), ("C2", "1"), ("U1", "2"), ("R4", "2"), ("U6", "1"), ("R14", "1")], true, None);
        add_net(
            &mut st,
            "GND",
            &[
                ("J1", "A1"), ("U3", "2"), ("U2", "2"), ("R1", "2"), ("C1", "2"), ("C2", "2"), ("PBn", "1"),
                ("U1", "1"), ("C6", "2"), ("R9", "2"), ("C7", "2"), ("Q1", "2"), ("R10", "2"), ("U6", "2"), ("C12", "2"),
            ],
            false,
            None,
        );
        add_net(&mut st, "PROG", &[("U3", "5"), ("R1", "1")], false, None);
        add_net(&mut st, "EN", &[("U1", "3"), ("R4", "1"), ("C6", "1")], false, None);
        add_net(&mut st, "VBATSENSE", &[("U1", "4"), ("R8", "1"), ("R9", "1"), ("C7", "1")], false, None);
        add_net(&mut st, "PWM1", &[("U1", "5"), ("Q1", "1"), ("R10", "1")], false, None);
        add_net(&mut st, "M1N", &[("Q1", "3"), ("D1", "2"), ("M1", "N")], false, None);
        add_net(&mut st, "MAGC1", &[("U6", "3"), ("C12", "1")], false, None);
        add_net(&mut st, "FLOWINT", &[("U6", "4"), ("R14", "2"), ("U1", "6")], false, None);

        // Verify marker filtering: include physical PCB lint/DRC + genuine schematic ERC/lint
        let mut rep = VerifyReport::default();
        rep.erc_errors.push(
            DrcViolation::erc(ViolationKind::ErcSinglePinNet, "net FLOWMOT has 1 pad", None)
                .with_target(Some("U6".into()), Some("4".into()), Some("FLOWINT".into())),
        );
        rep.lint_warnings.push(
            DrcViolation::lint(ViolationKind::LintViaInPad, "via in pad U1.1", None, None)
                .with_target(Some("U1".into()), Some("1".into()), None),
        );
        rep.lint_warnings.push(
            DrcViolation::lint(ViolationKind::DrcClearance, "clearance U1.2", None, None)
                .with_target(Some("U1".into()), Some("2".into()), None),
        );
        rep.lint_warnings.push(
            DrcViolation::lint(ViolationKind::CircuitI2cPullup, "check I2C pullup on U6", None, None)
                .with_target(Some("U6".into()), None, None),
        );

        let sheet = build_schematic(&st, Some(&rep));

        // 1. KiCad footprint compaction & styles
        let r1 = sheet.symbols.iter().find(|s| s.refdes == "R1").unwrap();
        assert_eq!(r1.style, SymbolStyle::Resistor);
        assert!(r1.pkg_lcsc_text.starts_with("0402"), "got {}", r1.pkg_lcsc_text);
        let q1 = sheet.symbols.iter().find(|s| s.refdes == "Q1").unwrap();
        assert_eq!(q1.style, SymbolStyle::Mosfet);
        assert_eq!(q1.pins.len(), 3);
        let d1 = sheet.symbols.iter().find(|s| s.refdes == "D1").unwrap();
        assert_eq!(d1.style, SymbolStyle::Diode);
        assert_eq!(
            d1.pins.iter().find(|p| p.side == PinSide::Top).unwrap().display_name,
            "K",
            "flyback diode D1 must be cathode-up"
        );

        // 2. Topology power chain: U3 -> U2 left-to-right, PROG labeled, PBp/PBn wired in POWER SUPPLY
        let u3 = sheet.symbols.iter().find(|s| s.refdes == "U3").unwrap();
        let u2 = sheet.symbols.iter().find(|s| s.refdes == "U2").unwrap();
        assert!(u3.pos.0 < u2.pos.0, "U3 (VBUS->VBAT) must be left of U2 (VBAT->3V3)");
        let pwr_zone = sheet.zones.iter().find(|z| z.title == "POWER SUPPLY").unwrap();
        assert!(pwr_zone.rect.contains_pt(u3.pos.0, u3.pos.1));
        assert!(pwr_zone.rect.contains_pt(u2.pos.0, u2.pos.1));
        assert!(pwr_zone.rect.contains_pt(r1.pos.0, r1.pos.1));
        let pbp = sheet.symbols.iter().find(|s| s.refdes == "PBp").unwrap();
        assert!(pwr_zone.rect.contains_pt(pbp.pos.0, pbp.pos.1));
        assert!(sheet.labels.iter().any(|l| l.text == "PROG"));

        // 3. MOSFET driver direct wiring + parity labels PWM1 & M1N
        assert!(sheet.labels.iter().any(|l| l.text == "PWM1"));
        assert!(sheet.labels.iter().any(|l| l.text == "M1N"));
        let m1 = sheet.symbols.iter().find(|s| s.refdes == "M1").unwrap();
        assert_eq!(m1.pins.len(), 2, "NPTH pad on M1 must be skipped");

        // 4. Voltage divider (R8+R9+C7) & RC filter (R4+C6) directly wired with labels
        assert!(sheet.labels.iter().any(|l| l.text == "VBATSENSE"));
        assert!(sheet.labels.iter().any(|l| l.text == "EN"));
        let r8 = sheet.symbols.iter().find(|s| s.refdes == "R8").unwrap();
        let r9 = sheet.symbols.iter().find(|s| s.refdes == "R9").unwrap();
        assert_eq!(r8.pos.0, r9.pos.0, "Voltage divider R8 & R9 must stack vertically");
        assert!(r8.pos.1 < r9.pos.1);

        // 5. Sensor IC (U6) and its support parts (C12, R14) placed in ANALOG / SENSORS
        let sens_zone = sheet.zones.iter().find(|z| z.title == "ANALOG / SENSORS").unwrap();
        for r in ["U6", "C12", "R14"] {
            let sym = sheet.symbols.iter().find(|s| s.refdes == r).unwrap();
            assert!(
                sens_zone.rect.contains_pt(sym.pos.0, sym.pos.1),
                "{} should be in ANALOG / SENSORS",
                r
            );
        }

        // 6. Marker filtering: physical LintViaInPad & DrcClearance dropped; ERC & CircuitI2cPullup kept!
        assert_eq!(sheet.title_block.erc_errors, 1);
        assert_eq!(sheet.erc_markers.len(), 2);
        assert!(sheet.erc_markers.iter().any(|m| m.kind == ViolationKind::ErcSinglePinNet));
        assert!(sheet.erc_markers.iter().any(|m| m.kind == ViolationKind::CircuitI2cPullup));
        assert!(!sheet.erc_markers.iter().any(|m| matches!(m.kind, ViolationKind::LintViaInPad | ViolationKind::DrcClearance)));

        // 7. Zero different-net wire shorts and zero zone overlaps!
        let mut pt_net: BTreeMap<(i32, i32), &str> = BTreeMap::new();
        for w in &sheet.wires {
            for pt in [w.a, w.b] {
                if let Some(&prev) = pt_net.get(&pt) {
                    assert_eq!(prev, w.net.as_str(), "different-net wire short at {:?}", pt);
                } else {
                    pt_net.insert(pt, w.net.as_str());
                }
            }
        }
        for i in 0..sheet.zones.len() {
            assert!(!sheet.zones[i].rect.intersects(&sheet.title_block_rect));
            for j in (i + 1)..sheet.zones.len() {
                assert!(!sheet.zones[i].rect.intersects(&sheet.zones[j].rect));
            }
        }
    }

    /// Helper: verify all pins of `net` are in ONE connected component over `sheet.wires`
    /// (direct Manhattan wiring, not disconnected floating net-label stubs).
    fn assert_net_directly_wired(sheet: &SchematicSheet, net: &str) {
        let mut pin_pts: Vec<(i32, i32)> = Vec::new();
        for s in &sheet.symbols {
            for p in &s.pins {
                if !p.is_nc && p.net.as_deref() == Some(net) {
                    pin_pts.push(p.tip_pos);
                }
            }
        }
        assert!(pin_pts.len() >= 2, "net {} must have >= 2 pins", net);
        let net_wires: Vec<&SchWire> = sheet.wires.iter().filter(|w| w.net == net).collect();
        assert!(!net_wires.is_empty(), "net {} must have wires", net);

        // BFS from pin_pts[0] across net_wires endpoints.
        let mut visited: Vec<(i32, i32)> = vec![pin_pts[0]];
        let mut head = 0usize;
        while head < visited.len() {
            let cur = visited[head];
            head += 1;
            for w in &net_wires {
                let next = if w.a == cur {
                    Some(w.b)
                } else if w.b == cur {
                    Some(w.a)
                } else {
                    None
                };
                if let Some(np) = next {
                    if !visited.contains(&np) {
                        visited.push(np);
                    }
                }
            }
        }
        for &pt in &pin_pts {
            assert!(
                visited.contains(&pt),
                "net '{}' pin at {:?} is NOT directly wired to pin {:?} (still a floating stub!)",
                net,
                pt,
                pin_pts[0]
            );
        }
        // Every directly wired segment must be strictly orthogonal and avoid ALL symbol bodies.
        for w in &net_wires {
            assert!(w.a.0 == w.b.0 || w.a.1 == w.b.1, "non-orthogonal wire {:?}", w);
            for s in &sheet.symbols {
                assert!(
                    !orth_seg_hits_rect(w.a, w.b, s.body_rect),
                    "wire {:?} on net '{}' crossed symbol '{}' body {:?}",
                    w,
                    net,
                    s.refdes,
                    s.body_rect
                );
            }
        }
    }

    #[test]
    fn test_upgrade5a_local_direct_manhattan_wiring_crystal_pullup_and_3pin_series() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);

        comps.insert(
            "U1".into(),
            mk_comp(
                "U1",
                "LQFP-32",
                "STM32",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrIn, HoleType::None),
                    mk_pad("3", PinType::Bidir, HoleType::None),
                    mk_pad("4", PinType::Bidir, HoleType::None),
                    mk_pad("5", PinType::Bidir, HoleType::None),
                    mk_pad("6", PinType::Bidir, HoleType::None),
                    mk_pad("7", PinType::Out, HoleType::None),
                ],
                &[
                    ("VDD", &["1"]),
                    ("GND", &["2"]),
                    ("OSC_IN", &["3"]),
                    ("OSC_OUT", &["4"]),
                    ("SDA", &["5"]),
                    ("SCL", &["6"]),
                    ("LED_DRV", &["7"]),
                ],
            ),
        );
        comps.insert(
            "Y1".into(),
            mk_comp(
                "Y1",
                "XTAL_3225",
                "16MHz",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                    mk_pad("3", PinType::Passive, HoleType::None),
                    mk_pad("4", PinType::Passive, HoleType::None),
                ],
                &[("X1", &["1"]), ("X2", &["3"]), ("GND", &["2", "4"])],
            ),
        );
        for c in ["C_X1", "C_X2"] {
            comps.insert(
                c.into(),
                mk_comp(
                    c,
                    "CAP_0603",
                    "18pF",
                    MountType::Smd,
                    vec![
                        mk_pad("1", PinType::Passive, HoleType::None),
                        mk_pad("2", PinType::Passive, HoleType::None),
                    ],
                    &[],
                ),
            );
        }
        // Pull-ups on SDA/SCL (grouped with MCU) + NRST pull-up + 3-stub local testpoint on SDA
        for r in ["R_SDA", "R_SCL", "R_LED"] {
            let mut rc = mk_comp(
                r,
                "RES_0603",
                "4.7k",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            );
            rc.sch_group = Some("mcu".into());
            comps.insert(r.into(), rc);
        }
        let mut tp_sda = mk_comp(
            "TP_SDA",
            "TestPoint_1mm",
            "TP",
            MountType::Mech,
            vec![mk_pad("1", PinType::Passive, HoleType::None)],
            &[],
        );
        tp_sda.sch_group = Some("mcu".into());
        comps.insert("TP_SDA".into(), tp_sda);
        let mut d_led = mk_comp(
            "D_LED",
            "LED_0603",
            "GREEN",
            MountType::Smd,
            vec![
                mk_pad("1", PinType::Passive, HoleType::None),
                mk_pad("2", PinType::Passive, HoleType::None),
            ],
            &[("A", &["1"]), ("K", &["2"])],
        );
        d_led.sch_group = Some("mcu".into());
        comps.insert("D_LED".into(), d_led);
        comps.get_mut("R_LED").unwrap().sch_group = Some("mcu".into());

        add_net(&mut st, "3V3", &[("U1", "1"), ("R_SDA", "1"), ("R_SCL", "1")], true, Some(3_300));
        add_net(
            &mut st,
            "GND",
            &[("U1", "2"), ("Y1", "2"), ("Y1", "4"), ("C_X1", "2"), ("C_X2", "2"), ("D_LED", "2")],
            false,
            Some(0),
        );
        add_net(&mut st, "OSC_IN", &[("U1", "3"), ("Y1", "1"), ("C_X1", "1")], false, None);
        add_net(&mut st, "OSC_OUT", &[("U1", "4"), ("Y1", "3"), ("C_X2", "1")], false, None);
        add_net(&mut st, "SDA", &[("U1", "5"), ("R_SDA", "2"), ("TP_SDA", "1")], false, None);
        add_net(&mut st, "SCL", &[("U1", "6"), ("R_SCL", "2")], false, None);
        add_net(&mut st, "LED_DRV", &[("U1", "7"), ("R_LED", "1")], false, None);
        add_net(&mut st, "LED_A", &[("R_LED", "2"), ("D_LED", "1")], false, None);

        let sheet = build_schematic(&st, None);
        assert_eq!(sheet.sheet_index, 1);
        assert_eq!(sheet.sheet_count, 1);
        assert!(sheet.sub_sheets.is_empty());

        // Crystal OSC_IN/OSC_OUT, pull-ups SDA/SCL, and LED_DRV must all be directly wired!
        for net in ["OSC_IN", "OSC_OUT", "SDA", "SCL", "LED_DRV"] {
            assert_net_directly_wired(&sheet, net);
            // Exactly 1 canonical net label remains on each directly-wired local net.
            let lbl_cnt = sheet.labels.iter().filter(|l| l.text == net).count();
            assert_eq!(lbl_cnt, 1, "net {} should keep 1 canonical label after direct wiring", net);
        }
        // 3-stub local net SDA must produce a SchJunction dot where the 3rd branch meets the trunk!
        assert!(
            sheet.junctions.iter().any(|j| j.net == "SDA"),
            "3-stub local net SDA must emit a SchJunction dot"
        );
        // Power rails remain clean power symbols (not floating net labels).
        assert!(sheet.power_ports.iter().any(|pp| pp.net == "3V3"));
        assert!(sheet.power_ports.iter().any(|pp| pp.net == "GND" && pp.is_gnd));
        assert!(!sheet.labels.iter().any(|l| l.text == "3V3" || l.text == "GND"));

        // Zero different-net wire endpoint collisions anywhere on the sheet!
        let mut pt_net: BTreeMap<(i32, i32), &str> = BTreeMap::new();
        for w in &sheet.wires {
            for pt in [w.a, w.b] {
                if let Some(&prev) = pt_net.get(&pt) {
                    assert_eq!(prev, w.net.as_str(), "different-net wire short at {:?}", pt);
                } else {
                    pt_net.insert(pt, w.net.as_str());
                }
            }
        }
    }

    #[test]
    fn test_upgrade5b_multi_sheet_pagination_over_48_parts_and_cross_sheet_ports() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);

        // PowerSupply (10 parts): U_REG + 9 caps
        comps.insert(
            "U_REG".into(),
            mk_comp(
                "U_REG",
                "AMS1117_SOT223",
                "AMS1117-3.3",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrOut, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                ],
                &[("GND", &["1"]), ("VOUT", &["2"]), ("VIN", &["3"])],
            ),
        );
        let mut vbus_pads = vec![("U_REG".to_string(), "3".to_string())];
        let mut v33_pads = vec![("U_REG".to_string(), "2".to_string())];
        let mut gnd_pads = vec![("U_REG".to_string(), "1".to_string())];

        for i in 1..=9 {
            let r = format!("C_PWR{}", i);
            let mut c = mk_comp(
                &r,
                "CAP_0603",
                "10uF",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            );
            c.sch_group = Some("power".into());
            comps.insert(r.clone(), c);
            v33_pads.push((r.clone(), "1".into()));
            gnd_pads.push((r, "2".into()));
        }

        // UsbEsd (5 parts): J_USB + U_ESD + R_CC1/R_CC2 + R_USB
        comps.insert(
            "J_USB".into(),
            mk_comp(
                "J_USB",
                "USB_C_Receptacle_HRO",
                "USB-C",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrOut, HoleType::None),
                    mk_pad("2", PinType::PwrIn, HoleType::None),
                    mk_pad("3", PinType::Bidir, HoleType::None),
                    mk_pad("4", PinType::Bidir, HoleType::None),
                ],
                &[("VBUS", &["1"]), ("GND", &["2"]), ("DP", &["3"]), ("DN", &["4"])],
            ),
        );
        vbus_pads.push(("J_USB".into(), "1".into()));
        gnd_pads.push(("J_USB".into(), "2".into()));
        for i in 1..=4 {
            let r = format!("R_USB{}", i);
            let mut c = mk_comp(
                &r,
                "RES_0603",
                "22",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            );
            c.sch_group = Some("usb".into());
            comps.insert(r.clone(), c);
            v33_pads.push((r.clone(), "1".into()));
            gnd_pads.push((r, "2".into()));
        }

        // McuCore (20 parts): U1 + 19 passives
        comps.insert(
            "U1".into(),
            mk_comp(
                "U1",
                "LQFP-32",
                "STM32",
                MountType::Smd,
                (1..=8).map(|i| mk_pad(&i.to_string(), PinType::Bidir, HoleType::None)).collect(),
                &[
                    ("VDD", &["1"]),
                    ("GND", &["2"]),
                    ("USB_DP", &["3"]),
                    ("USB_DN", &["4"]),
                    ("SPI_CS", &["5"]),
                    ("SPI_CLK", &["6"]),
                    ("SDA", &["7"]),
                    ("SCL", &["8"]),
                ],
            ),
        );
        v33_pads.push(("U1".into(), "1".into()));
        gnd_pads.push(("U1".into(), "2".into()));
        for i in 1..=19 {
            let r = format!("C_MCU{}", i);
            let mut c = mk_comp(
                &r,
                "CAP_0402",
                "100nF",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            );
            c.sch_group = Some("mcu".into());
            comps.insert(r.clone(), c);
            v33_pads.push((r.clone(), "1".into()));
            gnd_pads.push((r, "2".into()));
        }

        // InterfacesDebug (18 parts): J_IO + 17 passives (total = 10 + 5 + 20 + 18 = 53 > 48!)
        comps.insert(
            "J_IO".into(),
            mk_comp(
                "J_IO",
                "Header_1x6",
                "IO",
                MountType::Tht,
                (1..=6).map(|i| mk_pad(&i.to_string(), PinType::Passive, HoleType::Pth)).collect(),
                &[
                    ("3V3", &["1"]),
                    ("GND", &["2"]),
                    ("SPI_CS", &["3"]),
                    ("SPI_CLK", &["4"]),
                    ("SDA", &["5"]),
                    ("SCL", &["6"]),
                ],
            ),
        );
        v33_pads.push(("J_IO".into(), "1".into()));
        gnd_pads.push(("J_IO".into(), "2".into()));
        for i in 1..=17 {
            let r = format!("R_IO{}", i);
            let mut c = mk_comp(
                &r,
                "RES_0603",
                "10k",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            );
            c.sch_group = Some("interfaces".into());
            comps.insert(r.clone(), c);
            v33_pads.push((r.clone(), "1".into()));
            gnd_pads.push((r, "2".into()));
        }

        fn to_refs(v: &[(String, String)]) -> Vec<(&str, &str)> {
            v.iter().map(|(a, b)| (a.as_str(), b.as_str())).collect()
        }
        add_net(&mut st, "VBUS", &to_refs(&vbus_pads), true, Some(5_000));
        add_net(&mut st, "3V3", &to_refs(&v33_pads), true, Some(3_300));
        add_net(&mut st, "GND", &to_refs(&gnd_pads), false, Some(0));
        // Cross-sheet nets: USB_DP/USB_DN span Sheet 1 (USB) <-> Sheet 2 (MCU)
        add_net(&mut st, "USB_DP", &[("J_USB", "3"), ("U1", "3")], false, None);
        add_net(&mut st, "USB_DN", &[("J_USB", "4"), ("U1", "4")], false, None);
        // Cross-sheet nets: SPI/I2C span Sheet 2 (MCU) <-> Sheet 3 (Interfaces)
        add_net(&mut st, "SPI_CS", &[("U1", "5"), ("J_IO", "3")], false, None);
        add_net(&mut st, "SPI_CLK", &[("U1", "6"), ("J_IO", "4")], false, None);
        add_net(&mut st, "SDA", &[("U1", "7"), ("J_IO", "5")], false, None);
        add_net(&mut st, "SCL", &[("U1", "8"), ("J_IO", "6")], false, None);

        let sheet = build_schematic(&st, None);
        // Primary single-sheet overview remains intact with all 53 parts and sheet_count == 1!
        assert_eq!(sheet.symbols.len(), 53);
        assert_eq!(sheet.sheet_index, 1);
        assert_eq!(sheet.sheet_count, 1);
        assert_eq!(sheet.sub_sheets.len(), 3);

        // Verify sub-sheet numbering, partition completeness, unique UUIDs, and zero overlaps.
        let mut total_sub_syms = 0usize;
        let mut uuids: BTreeSet<String> = BTreeSet::new();
        for (i, sub) in sheet.sub_sheets.iter().enumerate() {
            assert_eq!(sub.sheet_index, (i + 1) as u16);
            assert_eq!(sub.sheet_count, 3);
            assert!(sub.sub_sheets.is_empty());
            assert_eq!(sub.title_block.part_count, sub.symbols.len());
            assert!(uuids.insert(sub.root_uuid.clone()));
            total_sub_syms += sub.symbols.len();
            for zi in 0..sub.zones.len() {
                assert!(!sub.zones[zi].rect.intersects(&sub.title_block_rect));
                for zj in (zi + 1)..sub.zones.len() {
                    assert!(!sub.zones[zi].rect.intersects(&sub.zones[zj].rect));
                }
            }
        }
        assert_eq!(total_sub_syms, sheet.symbols.len());

        // Cross-sheet port markers: USB_DP on Sheet 1 references S2, and on Sheet 2 references S1!
        let s1_usb = sheet.sub_sheets[0]
            .labels
            .iter()
            .find(|l| l.text == "USB_DP")
            .expect("USB_DP label on Sheet 1");
        assert!(
            s1_usb.cross_ref.as_deref().is_some_and(|cr| cr.contains("S2")),
            "expected S2 cross-sheet ref on Sheet 1 USB_DP, got {:?}",
            s1_usb.cross_ref
        );
        let s2_usb = sheet.sub_sheets[1]
            .labels
            .iter()
            .find(|l| l.text == "USB_DP")
            .expect("USB_DP label on Sheet 2");
        assert!(
            s2_usb.cross_ref.as_deref().is_some_and(|cr| cr.contains("S1")),
            "expected S1 cross-sheet ref on Sheet 2 USB_DP, got {:?}",
            s2_usb.cross_ref
        );
        let s2_spi = sheet.sub_sheets[1]
            .labels
            .iter()
            .find(|l| l.text == "SPI_CS")
            .expect("SPI_CS label on Sheet 2");
        assert!(
            s2_spi.cross_ref.as_deref().is_some_and(|cr| cr.contains("S3")),
            "expected S3 cross-sheet ref on Sheet 2 SPI_CS, got {:?}",
            s2_spi.cross_ref
        );
        let s3_spi = sheet.sub_sheets[2]
            .labels
            .iter()
            .find(|l| l.text == "SPI_CS")
            .expect("SPI_CS label on Sheet 3");
        assert!(
            s3_spi.cross_ref.as_deref().is_some_and(|cr| cr.contains("S2")),
            "expected S2 cross-sheet ref on Sheet 3 SPI_CS, got {:?}",
            s3_spi.cross_ref
        );

        // Byte-for-byte determinism across repeated builds
        assert_eq!(sheet, build_schematic(&st, None));
    }

    #[test]
    fn test_p0_1_emit_pwr_flags_never_lands_on_crossing_signal_wire() {
        let mut sheet = SchematicSheet {
            paper: SheetPaper::A4,
            width_steps: 234,
            height_steps: 165,
            border_rect: SchRect::new(4, 4, 230, 160),
            title_block_rect: SchRect::new(154, 136, 230, 160),
            root_uuid: det_uuid("test:pwr_flag_crossing"),
            title_block: SchTitleBlock {
                title: "TEST".into(),
                phase_badge: "PHASE 1".into(),
                part_count: 0,
                net_count: 2,
                erc_errors: 0,
                lint_warnings: 0,
                power_summary: "3V3".into(),
                top_diagnostics: Vec::new(),
            },
            zones: Vec::new(),
            symbols: Vec::new(),
            wires: vec![
                // Horizontal power wire from (10, 20) to (22, 20); midpoint is (16, 20).
                SchWire { a: (10, 20), b: (22, 20), net: "3V3".into() },
                // Crossing vertical local Manhattan signal wire through (16, 20) AND (10, 20)!
                SchWire { a: (16, 10), b: (16, 30), net: "SIG_A".into() },
                SchWire { a: (10, 10), b: (10, 30), net: "SIG_B".into() },
            ],
            junctions: Vec::new(),
            labels: Vec::new(),
            no_connects: Vec::new(),
            power_ports: vec![SchPowerPort {
                refdes: "#PWR01".into(),
                net: "3V3".into(),
                pos: (22, 20),
                is_gnd: false,
                up: true,
            }],
            pwr_flags: Vec::new(),
            erc_markers: Vec::new(),
            sheet_index: 1,
            sheet_count: 1,
            sub_sheets: Vec::new(),
        };

        emit_pwr_flags(&mut sheet);
        assert_eq!(sheet.pwr_flags.len(), 1);
        let flg = &sheet.pwr_flags[0];
        assert_eq!(flg.net, "3V3");
        // Must reject midpoint (16, 20) (crossed by SIG_A) AND w.a (10, 20) (crossed by SIG_B),
        // landing safely on w.b (22, 20) with zero short onto any other net's wire!
        assert_eq!(flg.pos, (22, 20));
        assert!(
            !sheet
                .wires
                .iter()
                .any(|ow| ow.net != flg.net && orth_seg_contains_pt(ow.a, ow.b, flg.pos)),
            "PWR_FLAG at {:?} must never lie on another net's wire",
            flg.pos
        );
    }

    #[test]
    fn test_p1_2_eval_orth_path_rejects_collinear_backtrack_and_self_overlap() {
        let bounds = SchRect::new(0, 0, 100, 100);
        // 1. Valid clean 0-bend, 1-bend L, and 2-bend Z paths pass
        assert!(eval_orth_path_cost(&[(10, 10), (30, 10)], bounds, &[], &[], &[]).is_some());
        assert!(eval_orth_path_cost(&[(10, 10), (30, 10), (30, 20)], bounds, &[], &[], &[]).is_some());
        assert!(
            eval_orth_path_cost(&[(10, 10), (20, 10), (20, 20), (30, 20)], bounds, &[], &[], &[])
                .is_some()
        );
        // 2. Collinear consecutive segments (same direction) -> rejected
        assert!(eval_orth_path_cost(&[(10, 10), (20, 10), (30, 10)], bounds, &[], &[], &[]).is_none());
        // 3. 180°-reversing backtrack stub (including via a zero-length degenerate segment!) -> rejected
        assert!(eval_orth_path_cost(&[(10, 10), (30, 10), (20, 10)], bounds, &[], &[], &[]).is_none());
        assert!(
            eval_orth_path_cost(&[(10, 10), (4, 10), (4, 10), (20, 10)], bounds, &[], &[], &[])
                .is_none()
        );
        // 4. Non-adjacent self-crossing / self-overlap loop -> rejected
        assert!(
            eval_orth_path_cost(
                &[(10, 20), (30, 20), (30, 10), (20, 10), (20, 30)],
                bounds,
                &[],
                &[],
                &[],
            )
            .is_none()
        );
    }

    #[test]
    fn test_p1_3_local_manhattan_wires_never_cross_ic_pin_stems() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);
        comps.insert(
            "U1".into(),
            mk_comp(
                "U1",
                "QFN-16",
                "MCU",
                MountType::Smd,
                (1..=8)
                    .map(|i| mk_pad(&i.to_string(), PinType::Bidir, HoleType::None))
                    .collect(),
                &[
                    ("VDD", &["1"]),
                    ("GND", &["2"]),
                    ("PA0", &["3"]),
                    ("PA1", &["4"]),
                    ("PA2", &["5"]),
                    ("PA3", &["6"]),
                    ("PA4", &["7"]),
                    ("PA5", &["8"]),
                ],
            ),
        );
        for (r, val) in [("R1", "10k"), ("R2", "10k"), ("R3", "10k")] {
            let mut c = mk_comp(
                r,
                "RES_0603",
                val,
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[],
            );
            c.sch_group = Some("mcu".into());
            comps.insert(r.into(), c);
        }
        add_net(&mut st, "3V3", &[("U1", "1"), ("R1", "1"), ("R2", "1"), ("R3", "1")], true, Some(3_300));
        add_net(&mut st, "GND", &[("U1", "2")], false, Some(0));
        add_net(&mut st, "SIG0", &[("U1", "3"), ("R1", "2")], false, None);
        add_net(&mut st, "SIG1", &[("U1", "4"), ("R2", "2")], false, None);
        add_net(&mut st, "SIG2", &[("U1", "5"), ("R3", "2")], false, None);

        let sheet = build_schematic(&st, None);
        let u1 = sheet.symbols.iter().find(|s| s.refdes == "U1").unwrap();
        assert_eq!(u1.style, SymbolStyle::IcBox);
        for p in &u1.pins {
            // Midpoint of each 4-step IC pin stem (x0 - 2 or x1 + 2) where pin numbers live
            let stem_mid = ((p.body_pos.0 + p.tip_pos.0) / 2, (p.body_pos.1 + p.tip_pos.1) / 2);
            for w in &sheet.wires {
                assert!(
                    !orth_seg_contains_pt(w.a, w.b, stem_mid),
                    "wire {:?} ({}) must not cross IC pin {} stem midpoint {:?}",
                    (w.a, w.b),
                    w.net,
                    p.pad_id,
                    stem_mid
                );
            }
        }
    }

    #[test]
    fn test_flyback_diode_not_stolen_as_power_stage_series_diode() {
        let mut st = BoardState::new();
        let comps = Arc::make_mut(&mut st.components);
        comps.insert(
            "U_LDO".into(),
            mk_comp(
                "U_LDO",
                "SOT-223",
                "AMS1117-3.3",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::PwrIn, HoleType::None),
                    mk_pad("2", PinType::PwrOut, HoleType::None),
                    mk_pad("3", PinType::PwrIn, HoleType::None),
                ],
                &[("GND", &["1"]), ("VOUT", &["2"]), ("VIN", &["3"])],
            ),
        );
        comps.insert(
            "D_FLY1".into(),
            mk_comp(
                "D_FLY1",
                "DIODE_0805",
                "SS34",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                ],
                &[("A", &["1"]), ("K", &["2"])],
            ),
        );
        comps.insert(
            "Q1".into(),
            mk_comp(
                "Q1",
                "SOT-23-3",
                "NMOS",
                MountType::Smd,
                vec![
                    mk_pad("1", PinType::Passive, HoleType::None),
                    mk_pad("2", PinType::Passive, HoleType::None),
                    mk_pad("3", PinType::Passive, HoleType::None),
                ],
                &[("G", &["1"]), ("S", &["2"]), ("D", &["3"])],
            ),
        );
        add_net(&mut st, "VBAT", &[("U_LDO", "3"), ("D_FLY1", "2")], true, Some(12_000));
        add_net(&mut st, "3V3", &[("U_LDO", "2")], true, Some(3_300));
        add_net(&mut st, "GND", &[("U_LDO", "1"), ("Q1", "2")], false, Some(0));
        add_net(&mut st, "M1_OUT", &[("D_FLY1", "1"), ("Q1", "3")], false, None);
        add_net(&mut st, "PWM1", &[("Q1", "1")], false, None);

        let sheet = build_schematic(&st, None);
        let dfly = sheet.symbols.iter().find(|s| s.refdes == "D_FLY1").expect("D_FLY1 symbol");
        for p in &dfly.pins {
            let connected = sheet.wires.iter().any(|w| w.a == p.tip_pos || w.b == p.tip_pos)
                || sheet.labels.iter().any(|l| l.pos == p.tip_pos)
                || sheet.power_ports.iter().any(|pp| pp.pos == p.tip_pos);
            assert!(
                connected,
                "D_FLY1 pin {} ({:?}) at {:?} must be wired/labeled in schematic",
                p.pad_id, p.net, p.tip_pos
            );
        }
    }
}

