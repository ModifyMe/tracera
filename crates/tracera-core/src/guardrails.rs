//! Hard safety bounds and guardrails (§7.5) preventing OOM, i128 overflow,
//! infinite loops, or degenerate geometry from hallucinating LLMs.

use core::fmt;

pub const NM_PER_UM: i64 = 1_000;
pub const NM_PER_MM: i64 = 1_000_000;
pub const NM_PER_MIL: i64 = 25_400;

/// Hard global coordinate bound: +/- 1000 mm (+/- 10^9 nm).
/// Guarantees degree-4 i128 predicates never overflow and i_overlay 10 nm i32 stays < 5% of i32::MAX.
pub const MAX_COORD_NM: i64 = 1_000 * NM_PER_MM;

/// Board outline width/height bounds: [2.0, 500.0] mm.
pub const MIN_BOARD_DIM_NM: i64 = 2 * NM_PER_MM;
pub const MAX_BOARD_DIM_NM: i64 = 500 * NM_PER_MM;

pub const MAX_OUTLINE_VERTS: usize = 256;
pub const MAX_CUTOUTS: usize = 64;
pub const MIN_ARC_SEGS: usize = 4;
pub const MAX_ARC_SEGS: usize = 256;

/// DSL / Eval / JSON-RPC guardrails.
pub const MAX_PAYLOAD_BYTES: usize = 1024 * 1024; // 1 MiB
pub const MAX_AST_DEPTH: usize = 64;
pub const MAX_JSON_DEPTH: usize = 64;
pub const MAX_DEF_RECURSION: usize = 32;
pub const MAX_EVAL_STEPS: usize = 100_000;
pub const MAX_LIST_LEN: usize = 4_096;
pub const MAX_LABEL_CHARS: usize = 256;

/// Board entity count caps.
pub const MAX_COMPONENTS: usize = 500;
pub const MAX_PADS: usize = 4_000;
pub const MAX_NETS: usize = 500;
pub const MAX_LABELS: usize = 1_000;
pub const MAX_THERMAL_VIAS_PER_PART: usize = 64;
pub const MAX_STITCH_VIAS: usize = 2_000;
pub const MAX_LEGALIZE_ITERS: usize = 80;

/// Router guardrails.
pub const MIN_RIPUP: usize = 1;
pub const MAX_RIPUP: usize = 50;
pub const MIN_VIA_COST: f64 = 0.1;
pub const MAX_VIA_COST: f64 = 1_000.0;
pub const MAX_SPLIT_PLANE_HEAL_ROUNDS: usize = 3;
pub const MAX_ASTAR_POPS_PER_PAIR: usize = 30_000;
pub const MAX_ASTAR_POPS_GLOBAL: usize = 400_000;
pub const ROUTER_WATCHDOG_MS: u64 = 15_000;

/// Renderer / DRC / MCP guardrails.
pub const MIN_PNG_DIM: u32 = 256;
pub const MAX_PNG_BOARD_DIM: u32 = 2_048;
pub const MAX_PNG_SCHEMATIC_DIM: u32 = 3_360;
pub const MAX_SEXPR_BYTES: usize = 32 * 1024 * 1024;
pub const MAX_SEXPR_TOKENS: usize = 2_500_000;
pub const MAX_SCH_LIB_SYMBOLS: usize = 2_048;
pub const MAX_SCH_WIRES: usize = 65_536;
pub const MAX_SCH_LABELS: usize = 16_384;
pub const MAX_SCH_JUNCTIONS: usize = 32_768;
pub const MAX_EXTENDS_DEPTH: usize = 16;
pub const MAX_DRC_COLLECTED: usize = 1_000;
pub const MAX_DRC_MCP_RETURNED: usize = 50;
pub const MAX_EXPORT_PATHS_PER_CALL: usize = 16;
pub const MAX_UNDO_STACK: usize = 32;
pub const MAX_CHECKPOINTS: usize = 32;

/// +1 um conservative guard band for 10 nm i_overlay pour generation.
pub const POUR_GUARD_BAND_NM: i64 = 1_000;

/// Target mask bridge safety margin above min_mask_bridge (+0.025 mm).
pub const MASK_BRIDGE_MARGIN_NM: i64 = 25_000;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CoreError {
    pub msg: String,
}

impl CoreError {
    pub fn new(msg: impl Into<String>) -> Self {
        Self { msg: msg.into() }
    }

    #[inline(never)]
    #[allow(clippy::should_implement_trait)]
    pub fn from_str(msg: &str) -> Self {
        Self { msg: msg.to_owned() }
    }

    #[inline]
    pub fn fmt(args: fmt::Arguments<'_>) -> Self {
        Self { msg: std::fmt::format(args) }
    }
}

impl fmt::Display for CoreError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.msg)
    }
}

impl std::error::Error for CoreError {}
