//! Shared verification types (VerifyReport, DrcViolation, Airwire) and
//! EvalHooks trait enabling a strict zero-cycle crate DAG (§2).

use crate::board::{BoardState, Component, Layer};
use crate::geom_exact::Pt;
use crate::guardrails::CoreError;
use crate::json::Json;
use crate::plugin::TransformOutput;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VerifyMode {
    Circuit,
    #[default]
    Board,
}

impl VerifyMode {
    pub const fn as_str(&self) -> &'static str {
        match self {
            Self::Circuit => "circuit",
            Self::Board => "pcb",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    Error,
    Warning,
}

impl Severity {
    #[inline(never)]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Error => "Error",
            Self::Warning => "Warning",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum ViolationKind {
    ErcShort,
    ErcUnconnectedPin,
    ErcSinglePinNet,
    ErcPowerConflict,
    ErcMissingPowerSource,
    ErcDuplicateRefdes,
    DrcClearance,
    DrcTraceWidth,
    DrcDrillSize,
    DrcAnnularRing,
    DrcDrillToDrill,
    DrcEdgeClearance,
    DrcMaskBridge,
    DrcCourtyardOverlap,
    DrcSilkscreen,
    DrcUnrouted,
    DrcMicroviaAspect,
    Plugin,
    LintAcidTrap,
    LintStub,
    LintDecouplingLoop,
    LintDiffPairSkew,
    LintLcscInMpn,
    LintMissingFiducial,
    LintPlaneSplit,
    LintHighVoltageCoated,
    LintViaInPad,
    LintPlacementSpan,
    LintViaAmpacity,
    LintPowerNeckdown,
    LintHotLoopArea,
    LintNoiseCoupling,
    LintThermalAdequacy,
    LintReturnVia,
    LintConnectorAccess,
    LintMlccEdgeStress,
    CircuitPowerDomainShort,
    CircuitUsbCcShort,
    CircuitUsbCcPulldown,
    CircuitLedCurrentLimit,
    CircuitLedPolarity,
    CircuitI2cPullup,
    CircuitXtalLoadCaps,
    CircuitVoltageDerating,
    CircuitIcDecouplingPresence,
    CircuitSwitchRailShort,
    CircuitRegulatorBypass,
    CircuitLcscConflict,
}

impl ViolationKind {
    #[inline(never)]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ErcShort => "ErcShort",
            Self::ErcUnconnectedPin => "ErcUnconnectedPin",
            Self::ErcSinglePinNet => "ErcSinglePinNet",
            Self::ErcPowerConflict => "ErcPowerConflict",
            Self::ErcMissingPowerSource => "ErcMissingPowerSource",
            Self::ErcDuplicateRefdes => "ErcDuplicateRefdes",
            Self::DrcClearance => "DrcClearance",
            Self::DrcTraceWidth => "DrcTraceWidth",
            Self::DrcDrillSize => "DrcDrillSize",
            Self::DrcAnnularRing => "DrcAnnularRing",
            Self::DrcDrillToDrill => "DrcDrillToDrill",
            Self::DrcEdgeClearance => "DrcEdgeClearance",
            Self::DrcMaskBridge => "DrcMaskBridge",
            Self::DrcCourtyardOverlap => "DrcCourtyardOverlap",
            Self::DrcSilkscreen => "DrcSilkscreen",
            Self::DrcUnrouted => "DrcUnrouted",
            Self::DrcMicroviaAspect => "DrcMicroviaAspect",
            Self::Plugin => "Plugin",
            Self::LintAcidTrap => "LintAcidTrap",
            Self::LintStub => "LintStub",
            Self::LintDecouplingLoop => "LintDecouplingLoop",
            Self::LintDiffPairSkew => "LintDiffPairSkew",
            Self::LintLcscInMpn => "LintLcscInMpn",
            Self::LintMissingFiducial => "LintMissingFiducial",
            Self::LintPlaneSplit => "LintPlaneSplit",
            Self::LintHighVoltageCoated => "LintHighVoltageCoated",
            Self::LintViaInPad => "LintViaInPad",
            Self::LintPlacementSpan => "LintPlacementSpan",
            Self::LintViaAmpacity => "LintViaAmpacity",
            Self::LintPowerNeckdown => "LintPowerNeckdown",
            Self::LintHotLoopArea => "LintHotLoopArea",
            Self::LintNoiseCoupling => "LintNoiseCoupling",
            Self::LintThermalAdequacy => "LintThermalAdequacy",
            Self::LintReturnVia => "LintReturnVia",
            Self::LintConnectorAccess => "LintConnectorAccess",
            Self::LintMlccEdgeStress => "LintMlccEdgeStress",
            Self::CircuitPowerDomainShort => "CircuitPowerDomainShort",
            Self::CircuitUsbCcShort => "CircuitUsbCcShort",
            Self::CircuitUsbCcPulldown => "CircuitUsbCcPulldown",
            Self::CircuitLedCurrentLimit => "CircuitLedCurrentLimit",
            Self::CircuitLedPolarity => "CircuitLedPolarity",
            Self::CircuitI2cPullup => "CircuitI2cPullup",
            Self::CircuitXtalLoadCaps => "CircuitXtalLoadCaps",
            Self::CircuitVoltageDerating => "CircuitVoltageDerating",
            Self::CircuitIcDecouplingPresence => "CircuitIcDecouplingPresence",
            Self::CircuitSwitchRailShort => "CircuitSwitchRailShort",
            Self::CircuitRegulatorBypass => "CircuitRegulatorBypass",
            Self::CircuitLcscConflict => "CircuitLcscConflict",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DrcViolation {
    pub severity: Severity,
    pub kind: ViolationKind,
    pub layer: Option<Layer>,
    pub pos: Option<Pt>,
    pub message: String,
    pub hint: Option<String>,
    pub refdes: Option<String>,
    pub pad_id: Option<String>,
    pub net: Option<String>,
    pub plugin_code: Option<String>,
}

impl DrcViolation {
    pub fn erc(kind: ViolationKind, message: impl Into<String>, pos: Option<Pt>) -> Self {
        Self {
            severity: Severity::Error,
            kind,
            layer: None,
            pos,
            message: message.into(),
            hint: None,
            refdes: None,
            pad_id: None,
            net: None,
            plugin_code: None,
        }
    }

    pub fn drc(
        kind: ViolationKind,
        message: impl Into<String>,
        pos: Option<Pt>,
        layer: Option<Layer>,
    ) -> Self {
        Self {
            severity: Severity::Error,
            kind,
            layer,
            pos,
            message: message.into(),
            hint: None,
            refdes: None,
            pad_id: None,
            net: None,
            plugin_code: None,
        }
    }

    pub fn lint(
        kind: ViolationKind,
        message: impl Into<String>,
        pos: Option<Pt>,
        layer: Option<Layer>,
    ) -> Self {
        Self {
            severity: Severity::Warning,
            kind,
            layer,
            pos,
            message: message.into(),
            hint: None,
            refdes: None,
            pad_id: None,
            net: None,
            plugin_code: None,
        }
    }

    pub fn with_hint(mut self, hint: impl Into<String>) -> Self {
        self.hint = Some(hint.into());
        self
    }

    pub fn with_target(
        mut self,
        refdes: Option<String>,
        pad_id: Option<String>,
        net: Option<String>,
    ) -> Self {
        self.refdes = refdes;
        self.pad_id = pad_id;
        self.net = net;
        self
    }

    pub fn with_plugin_code(mut self, code: impl Into<String>) -> Self {
        self.plugin_code = Some(code.into());
        self
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Airwire {
    pub net: String,
    pub a: Pt,
    pub b: Pt,
}

#[derive(Debug, Clone, Default)]
pub struct VerifyReport {
    pub mode: VerifyMode,
    pub erc_errors: Vec<DrcViolation>,
    pub drc_errors: Vec<DrcViolation>,
    pub lint_warnings: Vec<DrcViolation>,
    pub airwires: Vec<Airwire>,
}

impl VerifyReport {
    pub fn is_clean(&self) -> bool {
        self.erc_errors.is_empty() && self.drc_errors.is_empty() && self.airwires.is_empty()
    }

    pub fn erc_count(&self) -> usize {
        self.erc_errors.len()
    }

    pub fn drc_count(&self) -> usize {
        self.drc_errors.len()
    }

    pub fn unrouted_count(&self) -> usize {
        self.airwires.len()
    }
}

#[derive(Debug, Clone)]
pub struct RouteConfig {
    pub ripup: usize,
    pub via_cost: f64,
    pub grid_nm: i64,
    pub nets: Option<Vec<String>>,
    /// Router wall-clock limit override (ms); `None` = `ROUTER_WATCHDOG_MS` scaled by board size.
    pub timeout_ms: Option<u64>,
    /// Keep routed nets, route only unrouted ones (+ targeted rip-up of 1..=3 blocking nets),
    /// roll back unless strictly better with no DRC regression.
    pub incremental: bool,
}

impl Default for RouteConfig {
    fn default() -> Self {
        Self {
            ripup: 25,
            via_cost: 8.0,
            grid_nm: 125_000, // 0.125 mm
            nets: None,
            timeout_ms: None,
            incremental: false,
        }
    }
}

#[derive(Debug, Clone)]
pub struct StitchConfig {
    pub net: String,
    pub pitch_nm: i64,
}

/// Hook interface injected into `tracera-lang` by `tracera-mcp` / `tracera-cli`
/// so `tracera-lang` never depends on `tracera-route` or `tracera-drc`.
pub trait EvalHooks {
    fn autoroute(&mut self, state: &mut BoardState, cfg: RouteConfig) -> Result<String, CoreError>;
    fn materialize_pours(&mut self, state: &mut BoardState) -> Result<(), CoreError>;
    fn stitch_vias(&mut self, state: &mut BoardState, cfg: StitchConfig) -> Result<usize, CoreError>;
    fn verify(&mut self, state: &mut BoardState) -> Result<VerifyReport, CoreError>;

    /// Load a Tier 1 `.trc` library module source by specifier (`use(...)` / `import(...)`).
    fn load_module(&mut self, _spec: &str) -> Result<String, CoreError> {
        Err(CoreError::from_str("module loader not enabled"))
    }

    /// Read a sandboxed `.kicad_mod` footprint file from disk (`kicad_mod_file("...")`).
    fn read_kicad_mod(&mut self, _path: &str) -> Result<String, CoreError> {
        Err(CoreError::from_str("kicad_mod_file loader not enabled"))
    }

    /// Optional active step-by-step trace recorder (always `None` when recording is off).
    fn trace(&mut self) -> Option<&mut crate::trace::TraceRecorder> {
        None
    }

    /// Resolve a component footprint via a registered `FootprintProvider` plugin (`part(...)`).
    fn resolve_part(&mut self, _uri: &str, _params: &Json) -> Result<Component, CoreError> {
        Err(CoreError::from_str("no part plugin registered"))
    }

    /// Run a registered `TransformPlugin` returning a `.trc` delta to evaluate in the active transaction.
    fn apply_plugin_transform(
        &mut self,
        _state: &BoardState,
        _op: &str,
        _params: &Json,
    ) -> Result<TransformOutput, CoreError> {
        Err(CoreError::from_str("no transform plugin registered"))
    }
}

/// No-op hooks for standalone language unit tests or Milestone 1 placement-only runs.
pub struct NoopHooks;

impl EvalHooks for NoopHooks {
    fn autoroute(&mut self, _state: &mut BoardState, _cfg: RouteConfig) -> Result<String, CoreError> {
        Ok("autoroute skipped (noop)".to_string())
    }
    fn materialize_pours(&mut self, state: &mut BoardState) -> Result<(), CoreError> {
        state.pours_dirty = false;
        Ok(())
    }
    fn stitch_vias(&mut self, _state: &mut BoardState, _cfg: StitchConfig) -> Result<usize, CoreError> {
        Ok(0)
    }
    fn verify(&mut self, state: &mut BoardState) -> Result<VerifyReport, CoreError> {
        // Compute simple MST ratsnest airwires so M1 visual renders show connectivity
        let mut airwires = Vec::new();
        for net in state.nets.values() {
            let pts: Vec<Pt> = net
                .pads
                .iter()
                .filter_map(|pr| state.resolve_pad(pr).map(|(_, _, p)| p))
                .collect();
            if pts.len() < 2 {
                continue;
            }
            // Prim's MST
            let n = pts.len();
            let mut in_tree = vec![false; n];
            in_tree[0] = true;
            for _ in 1..n {
                let mut best = None;
                for i in 0..n {
                    if !in_tree[i] {
                        continue;
                    }
                    for j in 0..n {
                        if in_tree[j] {
                            continue;
                        }
                        let d2 = crate::geom_exact::dist_sq128(pts[i], pts[j]);
                        if best.is_none_or(|(bd, _, _)| d2 < bd) {
                            best = Some((d2, i, j));
                        }
                    }
                }
                if let Some((_, i, j)) = best {
                    in_tree[j] = true;
                    airwires.push(Airwire {
                        net: net.name.clone(),
                        a: pts[i],
                        b: pts[j],
                    });
                }
            }
        }
        Ok(VerifyReport {
            airwires,
            ..Default::default()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_severity_and_violation_kind_as_str_matches_debug() {
        for s in [Severity::Error, Severity::Warning] {
            assert_eq!(s.as_str(), format!("{:?}", s));
        }
        let all_kinds = [
            ViolationKind::ErcShort,
            ViolationKind::ErcUnconnectedPin,
            ViolationKind::ErcSinglePinNet,
            ViolationKind::ErcPowerConflict,
            ViolationKind::ErcMissingPowerSource,
            ViolationKind::ErcDuplicateRefdes,
            ViolationKind::DrcClearance,
            ViolationKind::DrcTraceWidth,
            ViolationKind::DrcDrillSize,
            ViolationKind::DrcAnnularRing,
            ViolationKind::DrcDrillToDrill,
            ViolationKind::DrcEdgeClearance,
            ViolationKind::DrcMaskBridge,
            ViolationKind::DrcCourtyardOverlap,
            ViolationKind::DrcSilkscreen,
            ViolationKind::DrcUnrouted,
            ViolationKind::DrcMicroviaAspect,
            ViolationKind::Plugin,
            ViolationKind::LintAcidTrap,
            ViolationKind::LintStub,
            ViolationKind::LintDecouplingLoop,
            ViolationKind::LintDiffPairSkew,
            ViolationKind::LintLcscInMpn,
            ViolationKind::LintMissingFiducial,
            ViolationKind::LintPlaneSplit,
            ViolationKind::LintHighVoltageCoated,
            ViolationKind::LintViaInPad,
            ViolationKind::LintPlacementSpan,
            ViolationKind::LintViaAmpacity,
            ViolationKind::LintPowerNeckdown,
            ViolationKind::LintHotLoopArea,
            ViolationKind::LintNoiseCoupling,
            ViolationKind::LintThermalAdequacy,
            ViolationKind::LintReturnVia,
            ViolationKind::LintConnectorAccess,
            ViolationKind::LintMlccEdgeStress,
            ViolationKind::CircuitPowerDomainShort,
            ViolationKind::CircuitUsbCcShort,
            ViolationKind::CircuitUsbCcPulldown,
            ViolationKind::CircuitLedCurrentLimit,
            ViolationKind::CircuitLedPolarity,
            ViolationKind::CircuitI2cPullup,
            ViolationKind::CircuitXtalLoadCaps,
            ViolationKind::CircuitVoltageDerating,
            ViolationKind::CircuitIcDecouplingPresence,
            ViolationKind::CircuitSwitchRailShort,
            ViolationKind::CircuitRegulatorBypass,
            ViolationKind::CircuitLcscConflict,
        ];
        for k in all_kinds {
            assert_eq!(k.as_str(), format!("{:?}", k));
        }
    }
}
