//! Shared verification types (VerifyReport, DrcViolation, Airwire) and
//! EvalHooks trait enabling a strict zero-cycle crate DAG (§2).

use crate::board::{BoardState, Layer};
use crate::geom_exact::Pt;
use crate::guardrails::CoreError;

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
    LintAcidTrap,
    LintStub,
    LintDecouplingLoop,
    LintDiffPairSkew,
    LintLcscInMpn,
    LintMissingFiducial,
    LintPlaneSplit,
    LintHighVoltageCoated,
    LintViaInPad,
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
}

impl Default for RouteConfig {
    fn default() -> Self {
        Self {
            ripup: 25,
            via_cost: 8.0,
            grid_nm: 125_000, // 0.125 mm
            nets: None,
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
