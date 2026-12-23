//! Arc-CoW Provenance-Tagged BoardState and core PCB data structures (§3).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use crate::geom_exact::{
    local_to_board, norm_mdeg, polygon_bbox, rect_with_corner_radius_poly, rotate_pt,
    OrientedRoundRect, Pt, RectNm,
};
use crate::guardrails::{CoreError, NM_PER_MM};
use crate::rules::DesignRules;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Layer {
    Top,    // F.Cu   — idx = 0, KiCad ID = 0
    In1,    // In1.Cu — idx = 2, KiCad ID = 1  (4L+)
    In2,    // In2.Cu — idx = 3, KiCad ID = 2  (4L+)
    In3,    // In3.Cu — idx = 4, KiCad ID = 3  (6L+)
    In4,    // In4.Cu — idx = 5, KiCad ID = 4  (6L+)
    In5,    // In5.Cu — idx = 6, KiCad ID = 5  (8L)
    In6,    // In6.Cu — idx = 7, KiCad ID = 6  (8L)
    Bottom, // B.Cu   — idx = 1, KiCad ID = 31
}

/// Single dielectric layer (prepreg or core) between adjacent copper layers in a PCB stackup.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DielectricLayer {
    pub thickness_nm: i64,
    /// Relative permittivity scaled by 100 (e.g. `405` = `4.05`, `460` = `4.60`).
    pub er_x100: u16,
    pub is_core: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StackupKind {
    #[default]
    Standard2L,
    Jlc04161h7628,
    Jlc04161h3313,
    Jlc06161h3313,
    Jlc06161h2116,
    Jlc08161h3313,
}

/// Single const dielectric table driving `dielectrics()`, `layer_count()`, and `z_depth_nm()`.
const STACKUP_DIELECTRICS: [&[DielectricLayer]; 6] = [
    // 0: Standard2L (1.6 mm nominal)
    &[DielectricLayer {
        thickness_nm: 1_530_000,
        er_x100: 450,
        is_core: true,
    }],
    // 1: JLC04161H-7628 (4L, 1.6 mm)
    &[
        DielectricLayer {
            thickness_nm: 210_400,
            er_x100: 460,
            is_core: false,
        },
        DielectricLayer {
            thickness_nm: 1_065_000,
            er_x100: 460,
            is_core: true,
        },
        DielectricLayer {
            thickness_nm: 210_400,
            er_x100: 460,
            is_core: false,
        },
    ],
    // 2: JLC04161H-3313 (4L, 1.6 mm)
    &[
        DielectricLayer {
            thickness_nm: 99_400,
            er_x100: 405,
            is_core: false,
        },
        DielectricLayer {
            thickness_nm: 1_265_000,
            er_x100: 460,
            is_core: true,
        },
        DielectricLayer {
            thickness_nm: 99_400,
            er_x100: 405,
            is_core: false,
        },
    ],
    // 3: JLC06161H-3313 (6L, 1.6 mm)
    &[
        DielectricLayer {
            thickness_nm: 99_400,
            er_x100: 405,
            is_core: false,
        },
        DielectricLayer {
            thickness_nm: 550_000,
            er_x100: 460,
            is_core: true,
        },
        DielectricLayer {
            thickness_nm: 165_000,
            er_x100: 405,
            is_core: false,
        },
        DielectricLayer {
            thickness_nm: 550_000,
            er_x100: 460,
            is_core: true,
        },
        DielectricLayer {
            thickness_nm: 99_400,
            er_x100: 405,
            is_core: false,
        },
    ],
    // 4: JLC06161H-2116 (6L, 1.6 mm)
    &[
        DielectricLayer {
            thickness_nm: 116_000,
            er_x100: 416,
            is_core: false,
        },
        DielectricLayer {
            thickness_nm: 500_000,
            er_x100: 460,
            is_core: true,
        },
        DielectricLayer {
            thickness_nm: 232_000,
            er_x100: 416,
            is_core: false,
        },
        DielectricLayer {
            thickness_nm: 500_000,
            er_x100: 460,
            is_core: true,
        },
        DielectricLayer {
            thickness_nm: 116_000,
            er_x100: 416,
            is_core: false,
        },
    ],
    // 5: JLC08161H-3313 (8L, 1.6 mm)
    &[
        DielectricLayer {
            thickness_nm: 99_400,
            er_x100: 405,
            is_core: false,
        },
        DielectricLayer {
            thickness_nm: 250_000,
            er_x100: 460,
            is_core: true,
        },
        DielectricLayer {
            thickness_nm: 198_800,
            er_x100: 405,
            is_core: false,
        },
        DielectricLayer {
            thickness_nm: 350_000,
            er_x100: 460,
            is_core: true,
        },
        DielectricLayer {
            thickness_nm: 198_800,
            er_x100: 405,
            is_core: false,
        },
        DielectricLayer {
            thickness_nm: 250_000,
            er_x100: 460,
            is_core: true,
        },
        DielectricLayer {
            thickness_nm: 99_400,
            er_x100: 405,
            is_core: false,
        },
    ],
];

impl StackupKind {
    #[inline]
    const fn table_idx(self) -> usize {
        match self {
            Self::Standard2L => 0,
            Self::Jlc04161h7628 => 1,
            Self::Jlc04161h3313 => 2,
            Self::Jlc06161h3313 => 3,
            Self::Jlc06161h2116 => 4,
            Self::Jlc08161h3313 => 5,
        }
    }

    #[inline]
    pub const fn dielectrics(self) -> &'static [DielectricLayer] {
        STACKUP_DIELECTRICS[self.table_idx()]
    }

    #[inline]
    pub const fn layer_count(self) -> u8 {
        (self.dielectrics().len() + 1) as u8
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Standard2L => "2l",
            Self::Jlc04161h7628 => "7628",
            Self::Jlc04161h3313 => "3313",
            Self::Jlc06161h3313 => "6l_3313",
            Self::Jlc06161h2116 => "6l_2116",
            Self::Jlc08161h3313 => "8l_3313",
        }
    }

    /// Outer prepreg dielectric thickness in nm (`F.Cu <-> In1.Cu` and `InN.Cu <-> B.Cu`).
    pub const fn prepreg_nm(self) -> i64 {
        match self {
            Self::Standard2L => 0,
            _ => self.dielectrics()[0].thickness_nm,
        }
    }

    /// Outer prepreg relative permittivity (`epsilon_r`).
    pub const fn prepreg_er(self) -> f64 {
        (self.dielectrics()[0].er_x100 as f64) / 100.0
    }

    /// Primary core dielectric thickness in nm for nominal 1.6 mm board.
    pub const fn core_nm(self) -> i64 {
        let d = self.dielectrics();
        let mid = d[d.len() / 2];
        if mid.is_core {
            mid.thickness_nm
        } else {
            d[1].thickness_nm
        }
    }

    /// Pure dielectric thickness sum (nm) between copper layers `a` and `b`
    /// (`sum(d[lo..hi].thickness_nm)`, excluding outer/inner copper foil)
    /// for IPC-2226 microvia aspect-ratio calculations.
    pub fn span_dielectric_nm(self, a: Layer, b: Layer, layer_count: u8) -> i64 {
        let d = self.dielectrics();
        let lc = layer_count.max(2).min((d.len() + 1) as u8);
        let pa = a.phys_pos(lc).clamp(1, lc) as usize;
        let pb = b.phys_pos(lc).clamp(1, lc) as usize;
        let lo = (pa.min(pb) - 1).min(d.len());
        let hi = (pa.max(pb) - 1).min(d.len());
        let mut sum = 0i64;
        for dl in &d[lo..hi] {
            sum += dl.thickness_nm;
        }
        sum
    }

    /// Z-depth from top copper surface (`F.Cu = 0`) to `layer` in nm for exact via Z-barrel
    /// and microvia aspect-ratio calculations.
    pub fn z_depth_nm(self, layer: Layer, thickness_nm: i64, copper_oz: u8) -> i64 {
        let thick = thickness_nm.max(200_000);
        let lc = self.layer_count();
        if layer == Layer::Top {
            return 0;
        }
        if layer == Layer::Bottom {
            return thick;
        }
        let pos = layer.phys_pos(lc);
        let d = self.dielectrics();
        if pos <= 1 {
            return 0;
        }
        if pos >= lc || d.len() < 2 {
            return (thick * ((pos as i64 - 1).max(1))) / (lc.max(3) as i64);
        }
        let outer_cu_nm = (copper_oz.max(1) as i64) * 35_000;
        let inner_cu_nm = if copper_oz >= 2 { 35_000 } else { 15_200 };
        let mut nom_total: i64 = 2 * outer_cu_nm + ((lc as i64 - 2).max(0)) * inner_cu_nm;
        for dl in d {
            nom_total += dl.thickness_nm;
        }
        let idx = (pos - 1) as usize; // 1..=d.len()-1
        let mut z_nom: i64 = outer_cu_nm + ((idx as i64 - 1).max(0)) * inner_cu_nm;
        for dl in &d[..idx] {
            z_nom += dl.thickness_nm;
        }
        let scaled = ((z_nom as i128 * thick as i128) / (nom_total.max(1) as i128)) as i64;
        scaled.clamp(1, thick - 1)
    }
}

impl Layer {
    /// Compact dense layer index (`Top=0, Bottom=1, In1=2, In2=3, In3=4, In4=5, In5=6, In6=7`)
    /// so `0..layer_count` is contiguous on 2L/4L/6L/8L with zero 2L memory/CPU overhead.
    #[inline]
    pub const fn idx(self) -> usize {
        match self {
            Layer::Top => 0,
            Layer::Bottom => 1,
            Layer::In1 => 2,
            Layer::In2 => 3,
            Layer::In3 => 4,
            Layer::In4 => 5,
            Layer::In5 => 6,
            Layer::In6 => 7,
        }
    }

    #[inline]
    pub const fn from_idx(idx: usize) -> Option<Self> {
        match idx {
            0 => Some(Layer::Top),
            1 => Some(Layer::Bottom),
            2 => Some(Layer::In1),
            3 => Some(Layer::In2),
            4 => Some(Layer::In3),
            5 => Some(Layer::In4),
            6 => Some(Layer::In5),
            7 => Some(Layer::In6),
            _ => None,
        }
    }

    /// Physical 1-based stackup position (`Top=1, In1..In6=2..7, Bottom=layer_count`).
    #[inline]
    pub const fn phys_pos(self, layer_count: u8) -> u8 {
        match self {
            Layer::Top => 1,
            Layer::In1 => 2,
            Layer::In2 => 3,
            Layer::In3 => 4,
            Layer::In4 => 5,
            Layer::In5 => 6,
            Layer::In6 => 7,
            Layer::Bottom => layer_count,
        }
    }

    /// Active copper layers in physical top-to-bottom stackup order for 2L/4L/6L/8L.
    pub const fn all_for_count(layer_count: u8) -> &'static [Layer] {
        match layer_count {
            8.. => &[
                Layer::Top,
                Layer::In1,
                Layer::In2,
                Layer::In3,
                Layer::In4,
                Layer::In5,
                Layer::In6,
                Layer::Bottom,
            ],
            6..=7 => &[
                Layer::Top,
                Layer::In1,
                Layer::In2,
                Layer::In3,
                Layer::In4,
                Layer::Bottom,
            ],
            4..=5 => &[Layer::Top, Layer::In1, Layer::In2, Layer::Bottom],
            _ => &[Layer::Top, Layer::Bottom],
        }
    }

    /// Active copper layers in physical top-to-bottom stackup order.
    pub const fn all(layer_count: u8) -> &'static [Layer] {
        Self::all_for_count(layer_count)
    }

    #[inline]
    pub const fn is_outer(self) -> bool {
        matches!(self, Layer::Top | Layer::Bottom)
    }

    pub fn opposite(self) -> Self {
        match self {
            Layer::Top => Layer::Bottom,
            Layer::Bottom => Layer::Top,
            Layer::In1 => Layer::In2,
            Layer::In2 => Layer::In1,
            Layer::In3 => Layer::In4,
            Layer::In4 => Layer::In3,
            Layer::In5 => Layer::In6,
            Layer::In6 => Layer::In5,
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Layer::Top => "top",
            Layer::In1 => "in1",
            Layer::In2 => "in2",
            Layer::In3 => "in3",
            Layer::In4 => "in4",
            Layer::In5 => "in5",
            Layer::In6 => "in6",
            Layer::Bottom => "bottom",
        }
    }

    pub fn from_str_name(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "top" | "f.cu" => Some(Layer::Top),
            "bottom" | "b.cu" => Some(Layer::Bottom),
            "in1" | "in1.cu" => Some(Layer::In1),
            "in2" | "in2.cu" => Some(Layer::In2),
            "in3" | "in3.cu" => Some(Layer::In3),
            "in4" | "in4.cu" => Some(Layer::In4),
            "in5" | "in5.cu" => Some(Layer::In5),
            "in6" | "in6.cu" => Some(Layer::In6),
            _ => None,
        }
    }

    pub const fn kicad_name(self) -> &'static str {
        match self {
            Layer::Top => "F.Cu",
            Layer::In1 => "In1.Cu",
            Layer::In2 => "In2.Cu",
            Layer::In3 => "In3.Cu",
            Layer::In4 => "In4.Cu",
            Layer::In5 => "In5.Cu",
            Layer::In6 => "In6.Cu",
            Layer::Bottom => "B.Cu",
        }
    }

    /// Official KiCad 8.0 copper layer numeric ID (`F.Cu=0, In1..In6=1..6, B.Cu=31`).
    #[inline]
    pub const fn kicad_id(self) -> u8 {
        match self {
            Layer::Top => 0,
            Layer::In1 => 1,
            Layer::In2 => 2,
            Layer::In3 => 3,
            Layer::In4 => 4,
            Layer::In5 => 5,
            Layer::In6 => 6,
            Layer::Bottom => 31,
        }
    }

    /// Standard JLCPCB / Protel Gerber extension without leading dot.
    #[inline]
    pub const fn gerber_ext(self) -> &'static str {
        match self {
            Layer::Top => "GTL",
            Layer::In1 => "G1L",
            Layer::In2 => "G2L",
            Layer::In3 => "G3L",
            Layer::In4 => "G4L",
            Layer::In5 => "G5L",
            Layer::In6 => "G6L",
            Layer::Bottom => "GBL",
        }
    }

    /// Gerber X2 `%TF.FileFunction,...*%` value.
    /// Bottom copper emits `Copper,L{2|4|6|8},Bot` so it never collides with inner layers.
    #[inline]
    pub const fn gerber_file_function(self, layer_count: u8) -> &'static str {
        match self {
            Layer::Top => "Copper,L1,Top",
            Layer::In1 => "Copper,L2,Inr",
            Layer::In2 => "Copper,L3,Inr",
            Layer::In3 => "Copper,L4,Inr",
            Layer::In4 => "Copper,L5,Inr",
            Layer::In5 => "Copper,L6,Inr",
            Layer::In6 => "Copper,L7,Inr",
            Layer::Bottom => match layer_count {
                8.. => "Copper,L8,Bot",
                6..=7 => "Copper,L6,Bot",
                4..=5 => "Copper,L4,Bot",
                _ => "Copper,L2,Bot",
            },
        }
    }

    /// Z-depth from top copper surface (`F.Cu = 0`) in nm for exact via Z-barrel length calculation.
    pub fn z_depth_nm(self, stackup: StackupKind, thickness_nm: i64) -> i64 {
        stackup.z_depth_nm(self, thickness_nm, 1)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum MountType {
    Smd,
    Tht,
    Mech,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PadShape {
    Rect,
    RoundedRect { radius_nm: i64 },
    Circle,
    Obround,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HoleType {
    None,
    Pth,
    Npth,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PinType {
    Passive,
    In,
    Out,
    Bidir,
    PwrIn,
    PwrOut,
    Nc,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Pad {
    /// Physical pad number or canonical identifier ("1", "2", "epad", "SH1", etc.).
    pub id: String,
    /// Local position in component frame (nm).
    pub pos: Pt,
    /// Local size (width, height) in nm.
    pub size: (i64, i64),
    /// Local rotation in millidegrees.
    pub rot_mdeg: i32,
    pub shape: PadShape,
    pub hole_type: HoleType,
    /// Round drill diameter in nm (0 if SMD).
    pub drill_nm: i64,
    /// Optional routed slot dimensions (width, length) in pad local frame (for Excellon G85).
    pub slot_nm: Option<(i64, i64)>,
    /// Override solder mask expansion (None = use DesignRules default).
    pub mask_expansion_nm: Option<i64>,
    /// Paste apertures in pad-local coords (empty for THT/testpoints/NPTH).
    pub paste_apertures: Vec<RectNm>,
    /// Electrical pin type for ERC.
    pub pin_type: PinType,
    /// Whether thermal relief spokes should be used on copper pours (false for solid ePads/vias).
    pub thermal_relief: bool,
    /// True for fine-pitch pads (pitch < 0.8 mm) enabling router neckdown.
    pub fine_pitch: bool,
}

impl Pad {
    pub fn is_tht(&self) -> bool {
        self.hole_type != HoleType::None
    }

    pub fn has_copper(&self) -> bool {
        self.hole_type != HoleType::Npth && self.size.0 > 0 && self.size.1 > 0
    }

    pub fn occupies_layer(&self, layer: Layer, comp_side: Layer) -> bool {
        if !self.has_copper() {
            return false;
        }
        match self.hole_type {
            HoleType::Pth => true,
            HoleType::None => layer == comp_side,
            HoleType::Npth => false,
        }
    }
}

/// Thermal via owned by a component, stored in component-local coordinates so
/// Turn-2 moves, rotations, and bottom-side flips transform it atomically.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LocalThermalVia {
    pub local_pos: Pt,
    pub drill_nm: i64,
    pub outer_dia_nm: i64,
    pub net: String,
    pub tented_top: bool,
    pub tented_bottom: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SilkPrimitive {
    Line { a: Pt, b: Pt, width_nm: i64 },
    Circle { center: Pt, radius_nm: i64, width_nm: i64, filled: bool },
}

/// External 3D STEP/WRL model reference attached to a component footprint.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Model3dRef {
    pub path: String,
    pub offset_nm: (i64, i64, i64),
    pub rot_mdeg: (i32, i32, i32),
}

/// Validate a 3D model path string (non-empty, `<= 256` chars, no NUL/control chars,
/// no quotes or parentheses that would break KiCad S-expression emission).
#[inline(never)]
pub fn validate_model3d_path(path: &str) -> Result<(), CoreError> {
    if path.trim().is_empty() {
        return Err(CoreError::from_str("model3d path must be non-empty"));
    }
    if path.chars().count() > 256 {
        return Err(CoreError::from_str("model3d path exceeds 256 characters"));
    }
    for c in path.chars() {
        let code = c as u32;
        if code < 0x20 || code == 0x7f || matches!(c, '"' | '(' | ')') {
            return Err(CoreError::new(
                "model3d path contains forbidden control, quote, or parenthesis character",
            ));
        }
    }
    Ok(())
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Component {
    pub refdes: String,
    pub footprint_name: String,
    pub value: String,
    pub lcsc: Option<String>,
    pub mpn: Option<String>,
    pub voltage_rating_mv: Option<i64>,
    pub power_rating_mw: Option<i64>,
    pub sch_group: Option<String>,
    pub mount_type: MountType,
    pub dnp: bool,
    pub side: Layer,
    pub pos: Pt,
    pub rot_mdeg: i32,
    pub locked: bool,
    pub allow_edge_overhang: bool,
    /// Which local direction overhangs the board edge (if allow_edge_overhang), e.g. -Y in local frame.
    pub edge_datum_local: Pt,
    /// JLCPCB CPL zero-orientation & centroid overrides.
    pub cpl_rot_offset_mdeg: i32,
    pub cpl_xy_offset_nm: Pt,
    /// Optional 3D component body height in nm (None = renderer procedural heuristic).
    pub height_nm: Option<i64>,
    /// Optional external 3D STEP/WRL model reference.
    pub model3d: Option<Model3dRef>,
    /// Local courtyard rectangle (IPC nominal +0.25 mm).
    pub courtyard: RectNm,
    /// Extra local courtyard pieces of a stepped / "T" outline (e.g. the ESP32 antenna keep-out
    /// wings); they move & rotate with the part. Empty for ordinary single-rect courtyards.
    pub courtyard_extra: Vec<RectNm>,
    /// Local body rectangle (for silkscreen/SVG rendering).
    pub body: RectNm,
    pub pads: Vec<Pad>,
    /// Semantic pin alias map: alias -> list of physical pad IDs (supports multi-pad expansion like GND/VBUS).
    pub pin_aliases: BTreeMap<String, Vec<String>>,
    /// Explicitly marked NC pad IDs.
    pub nc_pads: BTreeSet<String>,
    /// Groups of pad IDs internally shorted/connected inside the component package
    /// (e.g., USBLC6 flow-through pins `[1, 6]` and `[3, 4]`, or tactile switch sides `[1, 2]` / `[3, 4]`).
    /// Wiring two pads in the same group to different nets is an ERC short.
    pub internal_groups: Vec<Vec<String>>,
    /// Per-component waived strict circuit/lint check codes (e.g. via `| waive("led_resistor")`).
    pub waived_checks: BTreeSet<String>,
    /// Silkscreen primitives in component-local coords.
    pub silk: Vec<SilkPrimitive>,
    /// Component-local thermal vias (e.g. QFN ePad).
    pub thermal_vias: Vec<LocalThermalVia>,
}

impl Component {
    /// Resolve a pad or semantic pin alias to one or more physical pad indices.
    pub fn resolve_pad_indices(&self, key: &str) -> Vec<usize> {
        if let Some(ids) = self.pin_aliases.get(key) {
            let mut out = Vec::new();
            for id in ids {
                if let Some(idx) = self.pads.iter().position(|p| p.id == *id) {
                    if !out.contains(&idx) {
                        out.push(idx);
                    }
                }
            }
            if !out.is_empty() {
                return out;
            }
        }
        if let Some(idx) = self.pads.iter().position(|p| p.id == key) {
            return vec![idx];
        }
        Vec::new()
    }

    #[inline]
    pub fn is_bottom(&self) -> bool {
        self.side == Layer::Bottom
    }

    pub fn pad_world_pos(&self, pad: &Pad) -> Pt {
        local_to_board(pad.pos, self.pos, self.rot_mdeg, self.is_bottom())
    }

    pub fn pad_world_rot(&self, pad: &Pad) -> i32 {
        let r = if self.is_bottom() {
            self.rot_mdeg - pad.rot_mdeg
        } else {
            self.rot_mdeg + pad.rot_mdeg
        };
        norm_mdeg(r)
    }

    pub fn pad_world_oriented(&self, pad: &Pad) -> OrientedRoundRect {
        let center = self.pad_world_pos(pad);
        let rot = self.pad_world_rot(pad);
        let corner_r = match pad.shape {
            PadShape::Rect => 0,
            PadShape::RoundedRect { radius_nm } => radius_nm,
            PadShape::Circle | PadShape::Obround => pad.size.0.min(pad.size.1) / 2,
        };
        OrientedRoundRect::new(center, pad.size.0, pad.size.1, corner_r, rot)
    }

    /// Canonical world-space drill capsule `(p0, p1, tool_dia_nm)` for a PTH/NPTH pad.
    /// Returns `Some((center, center, drill_nm))` for round drills and `Some((p0, p1, slot_w))`
    /// for routed `G85` slots (honoring bottom X-mirror, `comp.rot_mdeg`, `pad.rot_mdeg`,
    /// and horizontal `sx > sy` or vertical `sy > sx` slots). Shared across Excellon, DRC,
    /// router, pours, PNG, and KiCad.
    pub fn pad_slot_capsule(&self, pad: &Pad) -> Option<(Pt, Pt, i64)> {
        if pad.hole_type == HoleType::None {
            return None;
        }
        let center = self.pad_world_pos(pad);
        if let Some((sx, sy)) = pad.slot_nm {
            if sx > 0 && sy > 0 {
                if sx == sy {
                    return Some((center, center, sx));
                }
                let (slot_width, local_half) = if sx > sy {
                    (sy, Pt::new((sx - sy) / 2, 0))
                } else {
                    (sx, Pt::new(0, (sy - sx) / 2))
                };
                let offset = rotate_pt(local_half, self.pad_world_rot(pad));
                let a = center.sub(offset);
                let b = center.add(offset);
                let (p0, p1) = if (a.x, a.y) <= (b.x, b.y) {
                    (a, b)
                } else {
                    (b, a)
                };
                return Some((p0, p1, slot_width));
            }
        }
        if pad.drill_nm > 0 {
            Some((center, center, pad.drill_nm))
        } else {
            None
        }
    }

    fn world_courtyard_piece(&self, r: RectNm) -> OrientedRoundRect {
        let center = local_to_board(r.center(), self.pos, self.rot_mdeg, self.is_bottom());
        OrientedRoundRect::new(center, r.width(), r.height(), 0, self.rot_mdeg)
    }

    pub fn world_courtyard_oriented(&self) -> OrientedRoundRect {
        self.world_courtyard_piece(self.courtyard)
    }

    /// Every courtyard piece (main rect first, then `courtyard_extra`) as oriented world rects.
    pub fn world_courtyard_pieces(&self) -> Vec<OrientedRoundRect> {
        std::iter::once(self.courtyard)
            .chain(self.courtyard_extra.iter().copied())
            .map(|r| self.world_courtyard_piece(r))
            .collect()
    }

    /// Largest world-AABB overlap `(ox, oy)` (each `+ pad`) over all courtyard piece pairs, or
    /// `None` if no pair overlaps. Identical to the single-bbox test for single-rect courtyards.
    pub fn courtyard_overlap(&self, other: &Component, pad: i64) -> Option<(i64, i64)> {
        let mut best: Option<(i64, i64)> = None;
        for a in self.world_courtyard_pieces() {
            let a = a.bbox();
            for b in other.world_courtyard_pieces() {
                let b = b.bbox();
                let ox = a.max_x.min(b.max_x) - a.min_x.max(b.min_x) + pad;
                let oy = a.max_y.min(b.max_y) - a.min_y.max(b.min_y) + pad;
                if ox > 0 && oy > 0 && best.is_none_or(|(bx, by)| ox.min(oy) > bx.min(by)) {
                    best = Some((ox, oy));
                }
            }
        }
        best
    }

    pub fn world_courtyard_bbox(&self) -> RectNm {
        self.world_courtyard_oriented().bbox()
    }

    pub fn world_body_oriented(&self) -> OrientedRoundRect {
        let c_local = self.body.center();
        let center = local_to_board(c_local, self.pos, self.rot_mdeg, self.is_bottom());
        OrientedRoundRect::new(
            center,
            self.body.width(),
            self.body.height(),
            0,
            self.rot_mdeg,
        )
    }

    pub fn world_thermal_vias(&self) -> Vec<Via> {
        self.thermal_vias
            .iter()
            .map(|tv| {
                let (start_layer, end_layer) = if self.is_bottom() {
                    (Layer::Bottom, Layer::Top)
                } else {
                    (Layer::Top, Layer::Bottom)
                };
                Via {
                    pos: local_to_board(tv.local_pos, self.pos, self.rot_mdeg, self.is_bottom()),
                    drill_nm: tv.drill_nm,
                    outer_dia_nm: tv.outer_dia_nm,
                    net: tv.net.clone(),
                    origin: CopperOrigin::Thermal(self.refdes.clone()),
                    tented_top: if self.is_bottom() {
                        tv.tented_bottom
                    } else {
                        tv.tented_top
                    },
                    tented_bottom: if self.is_bottom() {
                        tv.tented_top
                    } else {
                        tv.tented_bottom
                    },
                    locked: true,
                    start_layer,
                    end_layer,
                    kind: ViaKind::Through,
                    filled_capped: false,
                }
            })
            .collect()
    }

    /// True if any pad is THT (occupies both top & bottom courtyards). On an SMD part, via-sized
    /// round plated holes (0 < drill ≤ 0.4 mm: thermal / stitching vias in a module's EPAD) never
    /// protrude through the board, so they do not claim the opposite side.
    pub fn occupies_both_sides(&self) -> bool {
        self.mount_type == MountType::Tht
            || self.pads.iter().any(|p| {
                p.is_tht()
                    && !(self.mount_type == MountType::Smd
                        && p.hole_type == HoleType::Pth
                        && p.slot_nm.is_none()
                        && p.drill_nm > 0
                        && p.drill_nm <= 400_000)
            })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CardinalDir {
    North,
    South,
    East,
    West,
}

impl CardinalDir {
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "north" | "n" => Some(Self::North),
            "south" | "s" => Some(Self::South),
            "east" | "e" => Some(Self::East),
            "west" | "w" => Some(Self::West),
            _ => None,
        }
    }

    pub fn unit(self) -> (i64, i64) {
        match self {
            Self::North => (0, 1),
            Self::South => (0, -1),
            Self::East => (1, 0),
            Self::West => (-1, 0),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PlacementConstraint {
    Fixed(Pt),
    Center,
    Edge {
        side: CardinalDir,
        inset_nm: i64,
        offset_nm: i64,
    },
    Near {
        target_ref: String,
        target_pad: Option<String>,
        gap_nm: i64,
        side: Option<CardinalDir>,
    },
    Beside {
        target_ref: String,
        gap_nm: i64,
        dir: CardinalDir,
    },
    Align {
        axis_x: bool,
        target_ref: String,
        base: Box<PlacementConstraint>,
    },
}

impl PlacementConstraint {
    pub fn dependencies(&self) -> Vec<&str> {
        match self {
            Self::Fixed(_) | Self::Center | Self::Edge { .. } => vec![],
            Self::Near { target_ref, .. } | Self::Beside { target_ref, .. } => {
                vec![target_ref.as_str()]
            }
            Self::Align {
                target_ref, base, ..
            } => {
                let mut v = base.dependencies();
                v.push(target_ref.as_str());
                v
            }
        }
    }

    pub fn locks_edge_axis(&self) -> Option<CardinalDir> {
        match self {
            Self::Edge { side, .. } => Some(*side),
            Self::Align { base, .. } => base.locks_edge_axis(),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Keepout {
    pub label: String,
    pub shape: KeepoutShape,
    pub layers: KeepoutLayers,
    pub block_copper: bool,
    pub block_pour: bool,
    pub block_vias: bool,
    pub block_components: bool,
    pub owner_ref: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum KeepoutShape {
    Rect(RectNm),
    Circle { center: Pt, radius_nm: i64 },
}

impl KeepoutShape {
    pub fn bbox(&self) -> RectNm {
        match *self {
            Self::Rect(r) => r,
            Self::Circle { center, radius_nm } => RectNm::new(
                center.x - radius_nm,
                center.y - radius_nm,
                center.x + radius_nm,
                center.y + radius_nm,
            ),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KeepoutLayers {
    Top,
    In1,
    In2,
    In3,
    In4,
    In5,
    In6,
    Bottom,
    Both,
    /// Explicit bitmask indexed by `Layer::idx()` (`Top=0, Bottom=1, In1=2..In6=7`).
    Mask(u8),
}

impl KeepoutLayers {
    #[inline]
    pub const fn applies_to(self, layer: Layer) -> bool {
        match self {
            Self::Both => true,
            Self::Top => matches!(layer, Layer::Top),
            Self::In1 => matches!(layer, Layer::In1),
            Self::In2 => matches!(layer, Layer::In2),
            Self::In3 => matches!(layer, Layer::In3),
            Self::In4 => matches!(layer, Layer::In4),
            Self::In5 => matches!(layer, Layer::In5),
            Self::In6 => matches!(layer, Layer::In6),
            Self::Bottom => matches!(layer, Layer::Bottom),
            Self::Mask(m) => (m & (1u8 << layer.idx())) != 0,
        }
    }

    /// Bitmask indexed by `Layer::idx()` (`Top=0, Bottom=1, In1=2..In6=7`).
    #[inline]
    pub const fn layer_mask(self, layer_count: u8) -> u8 {
        let clamped = if layer_count < 2 {
            2
        } else if layer_count > 8 {
            8
        } else {
            layer_count
        };
        let all_mask = u8::MAX >> (8 - clamped);
        match self {
            Self::Top => 1 << 0,
            Self::Bottom => 1 << 1,
            Self::In1 => (1 << 2) & all_mask,
            Self::In2 => (1 << 3) & all_mask,
            Self::In3 => (1 << 4) & all_mask,
            Self::In4 => (1 << 5) & all_mask,
            Self::In5 => (1 << 6) & all_mask,
            Self::In6 => (1 << 7) & all_mask,
            Self::Both => all_mask,
            Self::Mask(m) => m & all_mask,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PadRef {
    pub refdes: String,
    pub pad_id: String,
}

impl PadRef {
    pub fn new(refdes: impl Into<String>, pad_id: impl Into<String>) -> Self {
        Self {
            refdes: refdes.into(),
            pad_id: pad_id.into(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct NetClass {
    pub width_nm: Option<i64>,
    pub clearance_nm: Option<i64>,
    pub via_drill_nm: Option<i64>,
    pub via_od_nm: Option<i64>,
    pub priority: i32,
    /// Set when `voltage > 30 V` and `coated = true` was explicitly requested (emits `LintHighVoltageCoated`).
    pub voltage_coated_warn_v: Option<i32>,
    /// Optional nominal rail voltage in millivolts (e.g. `24_000` for 24 V).
    pub voltage_mv: Option<i64>,
    /// Optional nominal net current in milliamps (e.g. `2_000` for 2 A).
    pub current_ma: Option<i64>,
}


#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Net {
    pub name: String,
    pub pads: Vec<PadRef>,
    pub class: NetClass,
    pub power_source: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiffPair {
    pub net_p: String,
    pub net_n: String,
    pub max_skew_nm: i64,
    /// Target edge-to-edge coupling gap in nm (e.g. `150_000` = 0.15 mm).
    pub gap_nm: Option<i64>,
    /// Target differential impedance in Ohms (e.g. `90` or `100`).
    pub impedance_ohm: Option<u16>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PlaneIntent {
    pub net: String,
    pub layer: Layer,
    pub clearance_nm: i64,
    pub thermal: bool,
    pub spoke_width_nm: i64,
    /// Optional bounding rectangle (nm) for regional split copper pours (`None` = full board).
    pub bounds: Option<RectNm>,
    /// Optional non-rectangular clip polygon (nm) for imported/custom zones (empty = use bounds or full board).
    pub polygon: Vec<Pt>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CopperOrigin {
    Manual(Option<String>),
    Auto,
    Thermal(String),
    Stitch,
    Plugin,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ViaKind {
    #[default]
    Through,
    Blind,
    Buried,
    Micro,
}

impl ViaKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Through => "through",
            Self::Blind => "blind",
            Self::Buried => "buried",
            Self::Micro => "micro",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "through" | "thru" => Some(Self::Through),
            "blind" => Some(Self::Blind),
            "buried" => Some(Self::Buried),
            "micro" | "microvia" | "uvia" => Some(Self::Micro),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TrackSegment {
    pub layer: Layer,
    pub a: Pt,
    pub b: Pt,
    pub width_nm: i64,
    pub net: String,
    pub origin: CopperOrigin,
    pub locked: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Via {
    pub pos: Pt,
    pub drill_nm: i64,
    pub outer_dia_nm: i64,
    pub net: String,
    pub origin: CopperOrigin,
    pub tented_top: bool,
    pub tented_bottom: bool,
    pub locked: bool,
    pub start_layer: Layer,
    pub end_layer: Layer,
    pub kind: ViaKind,
    pub filled_capped: bool,
}

impl Via {
    /// Construct a standard through-hole via spanning `Top..=Bottom`.
    pub fn through(
        pos: Pt,
        drill_nm: i64,
        outer_dia_nm: i64,
        net: String,
        origin: CopperOrigin,
    ) -> Self {
        Self {
            pos,
            drill_nm,
            outer_dia_nm,
            net,
            origin,
            tented_top: true,
            tented_bottom: true,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: ViaKind::Through,
            filled_capped: false,
        }
    }

    /// Physical 1-based stackup span `(lo, hi)` (`1 <= lo <= hi <= layer_count`).
    #[inline]
    pub const fn span_range(&self, layer_count: u8) -> (u8, u8) {
        if matches!(self.kind, ViaKind::Through) {
            return (1, layer_count);
        }
        let a = self.start_layer.phys_pos(layer_count);
        let b = self.end_layer.phys_pos(layer_count);
        if a <= b {
            (a, b)
        } else {
            (b, a)
        }
    }

    /// True if this via's barrel/pads exist on `layer`.
    #[inline]
    pub const fn spans_layer(&self, layer: Layer, layer_count: u8) -> bool {
        if layer.idx() >= layer_count as usize {
            return false;
        }
        let (lo, hi) = self.span_range(layer_count);
        let p = layer.phys_pos(layer_count);
        p >= lo && p <= hi
    }

    /// Bitmask indexed by `Layer::idx()` (`Top=0, Bottom=1, In1=2..In6=7`) of layers spanned by this via.
    #[inline]
    pub const fn layer_mask(&self, layer_count: u8) -> u8 {
        let (lo, hi) = self.span_range(layer_count);
        let layers = Layer::all_for_count(layer_count);
        let mut mask = 0u8;
        let mut i = 0usize;
        while i < layers.len() {
            let l = layers[i];
            let p = l.phys_pos(layer_count);
            if p >= lo && p <= hi {
                mask |= 1u8 << l.idx();
            }
            i += 1;
        }
        mask
    }

    /// True if two vias overlap in physical Z span (share at least one copper layer).
    #[inline]
    pub const fn spans_overlap(&self, other: &Via, layer_count: u8) -> bool {
        let (a0, a1) = self.span_range(layer_count);
        let (b0, b1) = other.span_range(layer_count);
        a0 <= b1 && b0 <= a1
    }

    /// True if two vias pass through at least one common dielectric layer (half-open interval
    /// overlap `a0 < b1 && b0 < a1`), so stacked microvias sharing only a landing copper layer
    /// (`L1-L2` + `L2-L3`) do not false-collide in drill-to-drill DRC.
    #[inline]
    pub const fn dielectric_spans_overlap(&self, other: &Via, layer_count: u8) -> bool {
        let (a0, a1) = self.span_range(layer_count);
        let (b0, b1) = other.span_range(layer_count);
        a0 < b1 && b0 < a1
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PourShape {
    pub outer: Vec<Pt>,
    pub holes: Vec<Vec<Pt>>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ThermalSpoke {
    pub layer: Layer,
    pub a: Pt,
    pub b: Pt,
    pub width_nm: i64,
    pub net: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CopperPour {
    pub net: String,
    pub layer: Layer,
    pub clearance_nm: i64,
    pub shapes: Vec<PourShape>,
    pub spokes: Vec<ThermalSpoke>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SilkLabel {
    pub text: String,
    pub pos: Pt,
    pub layer: Layer,
    pub size_nm: i64,
    pub stroke_nm: i64,
    pub rot_mdeg: i32,
    pub auto_refdes: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PanelStyle {
    VScore,
    MouseBite,
}

impl PanelStyle {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::VScore => "vscore",
            Self::MouseBite => "mousebite",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PanelConfig {
    pub cols: usize,
    pub rows: usize,
    /// Breakaway tooling rail width in nm (default 5.0 mm).
    pub rail_nm: i64,
    /// Inter-board routing gap in nm (default 0.0 mm for V-score, 2.0 mm for mouse-bite).
    pub gap_nm: i64,
    pub style: PanelStyle,
}

impl PanelConfig {
    pub fn rail_mm(&self) -> f64 {
        (self.rail_nm as f64) / (NM_PER_MM as f64)
    }

    pub fn gap_mm(&self) -> f64 {
        (self.gap_nm as f64) / (NM_PER_MM as f64)
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BoardOutline {
    pub width_nm: i64,
    pub height_nm: i64,
    pub corner_radius_nm: i64,
    pub outer: Vec<Pt>,
    pub cutouts: Vec<Vec<Pt>>,
    pub thickness_nm: i64,
    pub copper_oz: u8,
    pub layer_count: u8,
    pub stackup: StackupKind,
    /// Optional open V-score cut lines spanning the panelized board (empty for single boards).
    pub vscore_lines: Vec<(Pt, Pt)>,
}

impl BoardOutline {
    pub fn rect(width_nm: i64, height_nm: i64, thickness_nm: i64, copper_oz: u8) -> Self {
        let outer = rect_with_corner_radius_poly(width_nm, height_nm, 0);
        Self {
            width_nm,
            height_nm,
            corner_radius_nm: 0,
            outer,
            cutouts: Vec::new(),
            thickness_nm,
            copper_oz,
            layer_count: 2,
            stackup: StackupKind::Standard2L,
            vscore_lines: Vec::new(),
        }
    }

    pub fn with_stackup(mut self, layer_count: u8, stackup: StackupKind) -> Self {
        self.layer_count = layer_count;
        self.stackup = stackup;
        self
    }

    pub fn bbox(&self) -> RectNm {
        if self.outer.is_empty() {
            RectNm::new(0, 0, self.width_nm, self.height_nm)
        } else {
            polygon_bbox(&self.outer)
        }
    }

    pub fn center(&self) -> Pt {
        self.bbox().center()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TeardropConfig {
    /// Target fillet length as percentage of land diameter (default 50).
    pub length_ratio_pct: u16,
    /// Target fillet base width as percentage of land radius (default 90).
    pub width_ratio_pct: u16,
    /// Maximum fillet length in nm (default 1.0 mm).
    pub max_len_nm: i64,
}

impl Default for TeardropConfig {
    fn default() -> Self {
        Self {
            length_ratio_pct: 50,
            width_ratio_pct: 90,
            max_len_nm: NM_PER_MM,
        }
    }
}

/// Materialized drilled-junction teardrop (vias and non-thermal PTH pads only).
/// Single source of truth consumed by pours, DRC, Gerber, PNG, and SVG.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Teardrop {
    pub layer: Layer,
    pub net: String,
    pub poly: [Pt; 5],
}

#[derive(Debug, Clone, PartialEq)]
pub enum ScalarValue {
    Num(f64),
    Bool(bool),
    Str(String),
    CompRef(String),
    PadRefs(Vec<PadRef>),
    Tuple(Vec<ScalarValue>),
    List(Vec<ScalarValue>),
}

/// Complete PCB state with Arc-CoW structural sharing for instant tx snapshots.
#[derive(Debug, Clone)]
pub struct BoardState {
    pub rules: Arc<DesignRules>,
    pub outline: Option<Arc<BoardOutline>>,
    pub components: Arc<BTreeMap<String, Component>>,
    pub placement_dag: Arc<BTreeMap<String, PlacementConstraint>>,
    pub placement_dirty: Arc<BTreeSet<String>>,
    pub keepouts: Arc<Vec<Keepout>>,
    pub nets: Arc<BTreeMap<String, Net>>,
    pub diff_pairs: Arc<Vec<DiffPair>>,
    pub plane_intents: Arc<Vec<PlaneIntent>>,
    pub tracks: Arc<Vec<TrackSegment>>,
    pub vias: Arc<Vec<Via>>,
    pub teardrops_cfg: Option<TeardropConfig>,
    pub teardrops: Arc<Vec<Teardrop>>,
    pub pours: Arc<Vec<CopperPour>>,
    pub pours_dirty: bool,
    pub labels: Arc<Vec<SilkLabel>>,
    pub scalars: Arc<BTreeMap<String, ScalarValue>>,
    /// Persisted verbatim source strings for `def name(...) = ...` across Turn-2 evals (zero crate cycle).
    pub def_sources: Arc<BTreeMap<String, String>>,
    /// Components with an explicit `| rot(...)` pipe (including `rot(0)`), persisted across turns & tx snapshots.
    pub explicit_rot_refs: BTreeSet<String>,
    /// Optional multi-board panelization specification (`None` = single board, 100% unchanged).
    pub panel: Option<PanelConfig>,
}

impl Default for BoardState {
    fn default() -> Self {
        Self::new()
    }
}

impl BoardState {
    pub fn new() -> Self {
        Self {
            rules: Arc::new(DesignRules::default()),
            outline: None,
            components: Arc::new(BTreeMap::new()),
            placement_dag: Arc::new(BTreeMap::new()),
            placement_dirty: Arc::new(BTreeSet::new()),
            keepouts: Arc::new(Vec::new()),
            nets: Arc::new(BTreeMap::new()),
            diff_pairs: Arc::new(Vec::new()),
            plane_intents: Arc::new(Vec::new()),
            tracks: Arc::new(Vec::new()),
            vias: Arc::new(Vec::new()),
            teardrops_cfg: None,
            teardrops: Arc::new(Vec::new()),
            pours: Arc::new(Vec::new()),
            pours_dirty: false,
            labels: Arc::new(Vec::new()),
            scalars: Arc::new(BTreeMap::new()),
            def_sources: Arc::new(BTreeMap::new()),
            explicit_rot_refs: BTreeSet::new(),
            panel: None,
        }
    }

    /// True if `name` is a ground/return net (GND, AGND, PGND, DGND, VSS, GND_*, *_GND).
    pub fn is_ground_net_name(name: &str) -> bool {
        let up = name.to_ascii_uppercase();
        matches!(
            up.as_str(),
            "GND" | "AGND" | "PGND" | "DGND" | "GNDA" | "GNDD" | "VSS" | "AVSS" | "DVSS" | "0V"
        ) || up.starts_with("GND_")
            || up.ends_with("_GND")
            || up.starts_with("VSS_")
            || up.ends_with("_VSS")
    }

    /// Resolve a PadRef to its world position and pad metadata.
    pub fn resolve_pad(&self, pr: &PadRef) -> Option<(&Component, &Pad, Pt)> {
        let comp = self.components.get(&pr.refdes)?;
        let pad = comp.pads.iter().find(|p| p.id == pr.pad_id)?;
        let pos = comp.pad_world_pos(pad);
        Some((comp, pad, pos))
    }

    /// Collect all vias on the board (board-level vias + component-owned thermal vias).
    pub fn all_vias(&self) -> Vec<Via> {
        let mut out: Vec<Via> = self.vias.as_ref().clone();
        for comp in self.components.values() {
            out.extend(comp.world_thermal_vias());
        }
        out
    }

    /// Lookup which net a pad belongs to (deterministic first match).
    pub fn pad_net(&self, refdes: &str, pad_id: &str) -> Option<&str> {
        for net in self.nets.values() {
            if net
                .pads
                .iter()
                .any(|p| p.refdes == refdes && p.pad_id == pad_id)
            {
                return Some(net.name.as_str());
            }
        }
        None
    }

    /// Active copper layer count (`2` or `4`).
    pub fn layer_count(&self) -> u8 {
        self.outline.as_ref().map(|o| o.layer_count).unwrap_or(2)
    }

    /// Configured dielectric stackup kind.
    pub fn stackup(&self) -> StackupKind {
        self.outline
            .as_ref()
            .map(|o| o.stackup)
            .unwrap_or(StackupKind::Standard2L)
    }

    /// Active copper layers in physical top-to-bottom stackup order.
    pub fn active_layers(&self) -> &'static [Layer] {
        Layer::all(self.layer_count())
    }

    /// Effective trace width for a net (net class override or default rules).
    pub fn net_trace_width(&self, net_name: &str) -> i64 {
        let default_floor = if self.layer_count() >= 4 {
            150_000
        } else {
            200_000
        };
        let base_min = self.rules.min_trace_nm.max(default_floor);
        let Some(net) = self.nets.get(net_name) else {
            return base_min;
        };
        let mut w = net.class.width_nm.unwrap_or(base_min);
        if let Some(ma) = net.class.current_ma {
            if ma > 0 {
                let oz = self
                    .outline
                    .as_ref()
                    .map(|o| o.copper_oz)
                    .unwrap_or(1)
                    .max(1);
                if let Ok(ipc_w) = crate::rules::ipc2152_width_nm((ma as f64) / 1000.0, oz, 10.0) {
                    w = w.max(ipc_w);
                }
            }
        }
        w
    }

    /// Effective clearance for a net.
    pub fn net_clearance(&self, net_name: &str) -> i64 {
        self.nets
            .get(net_name)
            .and_then(|n| n.class.clearance_nm)
            .unwrap_or(self.rules.min_clearance_nm)
    }

    /// Effective via (drill_nm, outer_dia_nm) for a net.
    /// Defaults respect the standard 10:1 PTH drill aspect ratio (e.g. 1.60 mm 6L/8L -> 0.20/0.40 mm)
    /// unless overridden explicitly via `class(via_drill=...)`.
    pub fn net_via_spec(&self, net_name: &str) -> (i64, i64) {
        let nc = self.nets.get(net_name).map(|n| &n.class);
        let thick_nm = self.outline.as_ref().map(|o| o.thickness_nm).unwrap_or(1_600_000);
        let default_drill = if thick_nm > self.rules.min_via_drill_nm * 10 {
            let min_10_1 = (thick_nm + 9) / 10;
            ((min_10_1 + 49_999) / 50_000) * 50_000
        } else {
            self.rules.min_via_drill_nm
        };
        let drill = nc
            .and_then(|c| c.via_drill_nm)
            .unwrap_or(default_drill);
        let min_od = self
            .rules
            .min_via_od_nm
            .max(drill + 2 * self.rules.min_via_annular_nm);
        let od = nc
            .and_then(|c| c.via_od_nm)
            .unwrap_or(min_od);
        (drill, od)
    }

    /// Total pad count across all components (for guardrail check).
    pub fn total_pad_count(&self) -> usize {
        self.components.values().map(|c| c.pads.len()).sum()
    }

    /// Total track length in nm.
    pub fn total_track_length_nm(&self) -> i64 {
        let mut total = 0i64;
        for t in self.tracks.iter() {
            let dx = (t.b.x - t.a.x) as f64;
            let dy = (t.b.y - t.a.y) as f64;
            total += (dx * dx + dy * dy).sqrt().round() as i64;
        }
        total
    }

    /// Check whether a component is attached to any Manual or locked track.
    pub fn has_locked_route(&self, refdes: &str) -> bool {
        let Some(comp) = self.components.get(refdes) else {
            return false;
        };
        let pad_positions: Vec<Pt> = comp.pads.iter().map(|p| comp.pad_world_pos(p)).collect();
        for t in self.tracks.iter() {
            if t.locked || matches!(t.origin, CopperOrigin::Manual(_)) {
                for &pp in &pad_positions {
                    if (t.a.x - pp.x).abs() <= 5_000 && (t.a.y - pp.y).abs() <= 5_000 {
                        return true;
                    }
                    if (t.b.x - pp.x).abs() <= 5_000 && (t.b.y - pp.y).abs() <= 5_000 {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Default board outline thickness (1.6 mm).
    pub const DEFAULT_THICKNESS_NM: i64 = 1_600_000;
    pub const DEFAULT_SPOKE_WIDTH_NM: i64 = 250_000;
    pub const DEFAULT_POUR_CLEARANCE_NM: i64 = 250_000;
    pub const DEFAULT_LABEL_SIZE_NM: i64 = NM_PER_MM;
}

/// Deterministic RFC-4122 UUID generator (FNV-1a 128-bit over fixed Tracera namespace + seed).
/// Shared between `.kicad_sch` and `.kicad_pcb` so `det_uuid(&format!("fp:{}", comp.refdes))`
/// stays byte-for-byte identical for KiCad 8 schematic-to-PCB cross-probing & update sync.
pub fn det_uuid(seed: &str) -> String {
    let mut h1: u64 = 0xcbf2_9ce4_8422_2325;
    let mut h2: u64 = 0xaf63_bd4c_8601_b7df;
    for &b in b"tracera-kicad-v1:".iter().chain(seed.as_bytes()) {
        h1 ^= b as u64;
        h1 = h1.wrapping_mul(0x0000_0100_0000_01b3);
        h2 ^= (b as u64).rotate_left(3);
        h2 = h2.wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }
    let mut bytes = [0u8; 16];
    bytes[0..8].copy_from_slice(&h1.to_be_bytes());
    bytes[8..16].copy_from_slice(&h2.to_be_bytes());
    bytes[6] = (bytes[6] & 0x0f) | 0x50; // version 5
    bytes[8] = (bytes[8] & 0x3f) | 0x80; // RFC 4122 variant (8/9/a/b)
    format!(
        "{:02x}{:02x}{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
        bytes[0],
        bytes[1],
        bytes[2],
        bytes[3],
        bytes[4],
        bytes[5],
        bytes[6],
        bytes[7],
        bytes[8],
        bytes[9],
        bytes[10],
        bytes[11],
        bytes[12],
        bytes[13],
        bytes[14],
        bytes[15]
    )
}
