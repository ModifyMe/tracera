//! Stateful Session owning BoardState, Arc-CoW tx checkpoints/undo, EvalHooks,
//! two-tier strict export gating, Turn-2 delta summaries, export staleness tracking,
//! and progressive-disclosure spec topics (§7).

use std::collections::{BTreeMap, VecDeque};
#[cfg(feature = "native")]
use std::path::Path;
use std::path::PathBuf;
use std::sync::Arc;

#[cfg(feature = "native")]
use tracera_core::MAX_EXPORT_PATHS_PER_CALL;
use tracera_core::{
    fmt_nm_mm, BoardState, CoreError, EvalHooks, RouteConfig, StitchConfig, VerifyReport,
    MAX_CHECKPOINTS, MAX_DRC_MCP_RETURNED, MAX_UNDO_STACK,
};
#[cfg(feature = "native")]
use tracera_export::{
    export_bom_csv, export_cpl_csv, export_excellon_npth, export_excellon_pth, export_gerber_set,
    export_gerber_zip, export_gltf, export_kicad_pcb, export_kicad_pro, export_step,
};
use tracera_lang::{eval_script, EvalOutcome};
#[cfg(feature = "native")]
use tracera_render::{render_png, render_svg};
use tracera_render::RenderView;

use crate::json::Json;
#[cfg(feature = "native")]
use crate::sandbox::{
    normalize_export_key, read_bounded_utf8_file, resolve_safe_input_file,
    resolve_safe_output_path, write_atomic, MAX_KICAD_INPUT_BYTES,
};

pub struct EngineHooks;

impl EvalHooks for EngineHooks {
    fn autoroute(&mut self, state: &mut BoardState, cfg: RouteConfig) -> Result<String, CoreError> {
        tracera_route::autoroute_board(state, cfg)
    }

    fn materialize_pours(&mut self, state: &mut BoardState) -> Result<(), CoreError> {
        tracera_route::materialize_pours(state)
    }

    fn stitch_vias(&mut self, state: &mut BoardState, cfg: StitchConfig) -> Result<usize, CoreError> {
        tracera_route::stitch_vias(state, cfg)
    }

    fn verify(&mut self, state: &mut BoardState) -> Result<VerifyReport, CoreError> {
        if state.pours_dirty {
            self.materialize_pours(state)?;
        }
        Ok(tracera_drc::verify_board(state))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EvalStatus {
    Ok,
    FailVerify,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportKind {
    /// Dispatch by file extension (and CSV/DRL filename hints).
    Auto,
    /// Explicitly write JLCPCB BOM CSV regardless of filename.
    Bom,
    /// Explicitly write JLCPCB CPL CSV regardless of filename.
    Cpl,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExportTarget {
    pub path: String,
    pub kind: ExportKind,
}

impl ExportTarget {
    pub fn auto(path: impl Into<String>) -> Self {
        Self {
            path: path.into(),
            kind: ExportKind::Auto,
        }
    }

    pub fn bom(path: impl Into<String>) -> Self {
        Self {
            path: path.into(),
            kind: ExportKind::Bom,
        }
    }

    pub fn cpl(path: impl Into<String>) -> Self {
        Self {
            path: path.into(),
            kind: ExportKind::Cpl,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct ExportBatchResult {
    pub wrote: Vec<String>,
    pub refused: Vec<String>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct EvalDelta {
    pub is_turn2: bool,
    pub d_parts: isize,
    pub d_nets: isize,
    pub d_erc: isize,
    pub d_drc: isize,
    pub d_unrouted: isize,
    pub d_tracks_nm: i64,
    pub d_vias: isize,
}

#[derive(Debug, Clone)]
pub struct SessionEvalResult {
    pub status: EvalStatus,
    pub undo_tag: String,
    pub outcome: EvalOutcome,
    pub report: VerifyReport,
    pub exports: ExportBatchResult,
    pub delta: EvalDelta,
}

#[derive(Debug, Clone, Copy, Default)]
struct LastMetrics {
    parts: usize,
    nets: usize,
    erc: usize,
    drc: usize,
    unrouted: usize,
    tracks_nm: i64,
    vias: usize,
}

#[derive(Clone)]
pub struct Session {
    pub state: BoardState,
    pub sandbox_root: Option<PathBuf>,
    undo_stack: VecDeque<(String, BoardState, Option<LastMetrics>)>,
    checkpoints: BTreeMap<String, (BoardState, Option<LastMetrics>)>,
    auto_seq: u64,
    cp_seq: u64,
    state_rev: u64,
    eval_turns: u64,
    last_metrics: Option<LastMetrics>,
    exported_revs: BTreeMap<String, u64>,
}

impl Default for Session {
    fn default() -> Self {
        Self::new(None)
    }
}

impl Session {
    pub fn new(sandbox_root: Option<PathBuf>) -> Self {
        Self {
            state: BoardState::new(),
            sandbox_root,
            undo_stack: VecDeque::new(),
            checkpoints: BTreeMap::new(),
            auto_seq: 0,
            cp_seq: 0,
            state_rev: 0,
            eval_turns: 0,
            last_metrics: None,
            exported_revs: BTreeMap::new(),
        }
    }

    fn push_undo(&mut self, prev: BoardState, prev_metrics: Option<LastMetrics>) -> String {
        self.auto_seq += 1;
        let tag = format!("auto_{}", self.auto_seq);
        if self.undo_stack.len() >= MAX_UNDO_STACK {
            self.undo_stack.pop_front();
        }
        self.undo_stack.push_back((tag.clone(), prev, prev_metrics));
        tag
    }

    pub fn stale_exports(&self) -> Vec<String> {
        self.exported_revs
            .iter()
            .filter(|(_, &rev)| rev < self.state_rev)
            .map(|(p, _)| p.clone())
            .collect()
    }

    /// Two-tier strict transactional eval (§7):
    /// - Parse/runtime/export-path error -> true auto-rollback (self.state is untouched!).
    /// - ERC/DRC/unrouted failure -> commits state (pushing auto-undo snapshot),
    ///   still writes inspect/handoff outputs (.png/.svg/.kicad_pcb), refuses fab outputs when strict=true!
    pub fn eval(
        &mut self,
        src: &str,
        strict: bool,
        out_paths: &[String],
        view: RenderView,
    ) -> Result<SessionEvalResult, CoreError> {
        let targets: Vec<ExportTarget> = out_paths.iter().map(ExportTarget::auto).collect();
        self.eval_targets(src, strict, &targets, view)
    }

    pub fn eval_targets(
        &mut self,
        src: &str,
        strict: bool,
        targets: &[ExportTarget],
        view: RenderView,
    ) -> Result<SessionEvalResult, CoreError> {
        let trimmed = src.trim();
        if trimmed.starts_with("(kicad_pcb") {
            return self.eval_kicad_with_dru(trimmed, None, None, None, strict, targets, view);
        }
        #[cfg(feature = "native")]
        if let Some(path_str) = parse_import_kicad_file_call(trimmed) {
            let safe = resolve_safe_input_file(
                &path_str,
                self.sandbox_root.as_deref(),
                &["kicad_pcb"],
            )?;
            let ksrc = read_bounded_utf8_file(&safe, MAX_KICAD_INPUT_BYTES)
                .map_err(|e| CoreError::new(format!("failed to read {}: {}", path_str, e.msg)))?;
            let read_optional_sibling =
                |sibling: PathBuf, ext: &str| -> Result<Option<String>, CoreError> {
                    if std::fs::symlink_metadata(&sibling).is_err() {
                        return Ok(None);
                    }
                    let sib_str = sibling
                        .to_str()
                        .ok_or_else(|| CoreError::new("non-UTF-8 sibling file path"))?;
                    let safe_sib =
                        resolve_safe_input_file(sib_str, self.sandbox_root.as_deref(), &[ext])?;
                    let content = read_bounded_utf8_file(&safe_sib, MAX_KICAD_INPUT_BYTES)?;
                    Ok(Some(content))
                };
            let pro_src = read_optional_sibling(safe.with_extension("kicad_pro"), "kicad_pro")?;
            let dru_src = read_optional_sibling(safe.with_extension("kicad_dru"), "kicad_dru")?;
            return self.eval_kicad_with_dru(
                &ksrc,
                pro_src.as_deref(),
                dru_src.as_deref(),
                None,
                strict,
                targets,
                view,
            );
        }

        let prev = self.state.clone();
        let mut candidate = self.state.clone();
        let mut hooks = EngineHooks;

        let outcome = eval_script(&mut candidate, src, &mut hooks)?;
        let report = hooks.verify(&mut candidate)?;
        self.commit_and_export(prev, candidate, outcome, report, strict, targets, view)
    }

    /// Load a KiCad 6/7/8/9 `.kicad_pcb` S-expression directly into `Session` as a
    /// DRC / ERC / connectivity / render / export oracle!
    pub fn eval_kicad_with_rules(
        &mut self,
        kicad_src: &str,
        pro_src: Option<&str>,
        rules_preset: Option<&str>,
        strict: bool,
        targets: &[ExportTarget],
        view: RenderView,
    ) -> Result<SessionEvalResult, CoreError> {
        self.eval_kicad_with_dru(
            kicad_src,
            pro_src,
            None,
            rules_preset,
            strict,
            targets,
            view,
        )
    }

    /// Load a KiCad 6/7/8/9 `.kicad_pcb` with optional sibling `.kicad_pro` and `.kicad_dru` custom rules.
    #[allow(clippy::too_many_arguments)]
    pub fn eval_kicad_with_dru(
        &mut self,
        kicad_src: &str,
        pro_src: Option<&str>,
        dru_src: Option<&str>,
        rules_preset: Option<&str>,
        strict: bool,
        targets: &[ExportTarget],
        view: RenderView,
    ) -> Result<SessionEvalResult, CoreError> {
        let prev = self.state.clone();
        let mut rules = match rules_preset {
            Some(name) => tracera_core::DesignRules::from_preset(name)?,
            None => self.state.rules.as_ref().clone(),
        };
        let mut notes = vec!["imported KiCad .kicad_pcb".to_string()];
        if rules_preset.is_none() {
            if let Some(pro) = pro_src {
                tracera_fp::apply_kicad_pro_rules(pro, &mut rules);
            }
            if let Some(dru) = dru_src {
                notes.extend(tracera_fp::apply_kicad_dru_rules(dru, &mut rules));
            }
        }
        let (mut candidate, parse_notes) = tracera_fp::parse_kicad_pcb_with_notes(kicad_src, &rules)?;
        notes.extend(parse_notes);
        let mut hooks = EngineHooks;
        let report = hooks.verify(&mut candidate)?;
        let outcome = EvalOutcome {
            moved: Vec::new(),
            notes,
            route_summary: None,
        };
        self.commit_and_export(prev, candidate, outcome, report, strict, targets, view)
    }

    /// Decompile the current `BoardState` into clean, executable `Tracera-Pipe` `.trc` DSL.
    pub fn decompile_trc(&self) -> String {
        tracera_fp::decompile_board_to_trc(&self.state)
    }

    #[allow(clippy::too_many_arguments)]
    fn commit_and_export(
        &mut self,
        prev: BoardState,
        candidate: BoardState,
        outcome: EvalOutcome,
        report: VerifyReport,
        strict: bool,
        targets: &[ExportTarget],
        view: RenderView,
    ) -> Result<SessionEvalResult, CoreError> {
        let status = if report.is_clean() {
            EvalStatus::Ok
        } else {
            EvalStatus::FailVerify
        };

        // Run exports against `candidate` BEFORE committing `self.state` so any
        // path/sandbox/export failure genuinely rolls back `self.state`!
        let (exports, norm_keys) = if targets.is_empty() {
            (ExportBatchResult::default(), Vec::new())
        } else {
            #[cfg(feature = "native")]
            {
                Self::export_targets_for_state(
                    &candidate,
                    self.sandbox_root.as_deref(),
                    targets,
                    view,
                    strict,
                    &report,
                )?
            }
            #[cfg(not(feature = "native"))]
            {
                let _ = (strict, view);
                return Err(CoreError::new("file exports disabled without 'native' feature"));
            }
        };

        let cur_metrics = LastMetrics {
            parts: candidate.components.len(),
            nets: candidate.nets.len(),
            erc: report.erc_count(),
            drc: report.drc_count(),
            unrouted: report.unrouted_count(),
            tracks_nm: candidate.total_track_length_nm(),
            vias: candidate.all_vias().len(),
        };
        let delta = if let Some(lm) = self.last_metrics {
            EvalDelta {
                is_turn2: true,
                d_parts: cur_metrics.parts as isize - lm.parts as isize,
                d_nets: cur_metrics.nets as isize - lm.nets as isize,
                d_erc: cur_metrics.erc as isize - lm.erc as isize,
                d_drc: cur_metrics.drc as isize - lm.drc as isize,
                d_unrouted: cur_metrics.unrouted as isize - lm.unrouted as isize,
                d_tracks_nm: cur_metrics.tracks_nm - lm.tracks_nm,
                d_vias: cur_metrics.vias as isize - lm.vias as isize,
            }
        } else {
            EvalDelta::default()
        };

        let changed = !board_state_unchanged(&prev, &candidate);
        let prev_metrics = self.last_metrics;
        let undo_tag = self.push_undo(prev, prev_metrics);
        self.state = candidate;
        if changed {
            self.state_rev += 1;
        }
        self.eval_turns += 1;
        self.last_metrics = Some(cur_metrics);
        for k in norm_keys {
            self.exported_revs.insert(k, self.state_rev);
        }

        Ok(SessionEvalResult {
            status,
            undo_tag,
            outcome,
            report,
            exports,
            delta,
        })
    }

    /// Ensure cached pours are materialized in place (without pushing an undo snapshot).
    pub fn ensure_materialized(&mut self) -> Result<(), CoreError> {
        if self.state.pours_dirty {
            tracera_route::materialize_pours(&mut self.state)?;
        }
        Ok(())
    }

    pub fn verify(&mut self) -> Result<VerifyReport, CoreError> {
        self.ensure_materialized()?;
        Ok(tracera_drc::verify_board(&self.state))
    }

    #[cfg(feature = "native")]
    pub fn export_paths(
        &mut self,
        paths: &[String],
        view: RenderView,
        strict: bool,
        precomputed_report: Option<&VerifyReport>,
    ) -> Result<ExportBatchResult, CoreError> {
        let targets: Vec<ExportTarget> = paths.iter().map(ExportTarget::auto).collect();
        self.export_targets(&targets, view, strict, precomputed_report)
    }

    #[cfg(feature = "native")]
    pub fn export_targets(
        &mut self,
        targets: &[ExportTarget],
        view: RenderView,
        strict: bool,
        precomputed_report: Option<&VerifyReport>,
    ) -> Result<ExportBatchResult, CoreError> {
        self.ensure_materialized()?;
        let owned_rep;
        let report = match precomputed_report {
            Some(r) => r,
            None => {
                owned_rep = tracera_drc::verify_board(&self.state);
                &owned_rep
            }
        };
        let (res, norm_keys) = Self::export_targets_for_state(
            &self.state,
            self.sandbox_root.as_deref(),
            targets,
            view,
            strict,
            report,
        )?;
        for k in norm_keys {
            self.exported_revs.insert(k, self.state_rev);
        }
        Ok(res)
    }

    #[cfg(feature = "native")]
    fn export_targets_for_state(
        state: &BoardState,
        root_ref: Option<&Path>,
        targets: &[ExportTarget],
        view: RenderView,
        strict: bool,
        report: &VerifyReport,
    ) -> Result<(ExportBatchResult, Vec<String>), CoreError> {
        if targets.len() > MAX_EXPORT_PATHS_PER_CALL {
            return Err(CoreError::new(format!(
                "export path count {} exceeds limit ({})",
                targets.len(),
                MAX_EXPORT_PATHS_PER_CALL
            )));
        }

        // Pre-validate every output path & extension before writing any file.
        let mut resolved: Vec<(&ExportTarget, PathBuf, String)> = Vec::with_capacity(targets.len());
        for t in targets {
            let safe = resolve_safe_output_path(&t.path, root_ref)?;
            let ext = safe
                .extension()
                .and_then(|e| e.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            if !matches!(
                ext.as_str(),
                "png"
                    | "svg"
                    | "gltf"
                    | "step"
                    | "stp"
                    | "kicad_pcb"
                    | "kicad_pro"
                    | "zip"
                    | "csv"
                    | "drl"
                    | "gtl"
                    | "gbl"
                    | "g1l"
                    | "g2l"
                    | "gts"
                    | "gbs"
                    | "gtp"
                    | "gbp"
                    | "gto"
                    | "gbo"
                    | "gko"
            ) {
                return Err(CoreError::new(format!(
                    "unsupported export target '{}'",
                    t.path
                )));
            }
            resolved.push((t, safe, ext));
        }

        let mut res = ExportBatchResult::default();
        let mut norm_keys = Vec::new();
        for (target, safe, ext) in resolved {
            let raw = &target.path;
            let is_fab = matches!(
                ext.as_str(),
                "zip"
                    | "gtl"
                    | "gbl"
                    | "g1l"
                    | "g2l"
                    | "gts"
                    | "gbs"
                    | "gto"
                    | "gbo"
                    | "gtp"
                    | "gbp"
                    | "gko"
                    | "drl"
                    | "csv"
            );
            if strict && is_fab && !report.is_clean() {
                res.refused.push(raw.clone());
                continue;
            }
            let stem = safe
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("board");
            let fname_lower = safe
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();

            match ext.as_str() {
                "png" => {
                    let bytes = render_png(state, Some(report), view)?;
                    write_atomic(&safe, &bytes)?;
                }
                "svg" => {
                    let svg = render_svg(state, Some(report))?;
                    write_atomic(&safe, svg.as_bytes())?;
                }
                "gltf" => {
                    let gltf = export_gltf(state)?;
                    write_atomic(&safe, gltf.as_bytes())?;
                }
                "step" | "stp" => {
                    let step = export_step(state)?;
                    write_atomic(&safe, step.as_bytes())?;
                }
                "kicad_pcb" => {
                    let pcb = export_kicad_pcb(state)?;
                    write_atomic(&safe, pcb.as_bytes())?;
                    // Sandbox-checked matching .kicad_pro beside it
                    let pro_raw = Path::new(raw).with_extension("kicad_pro");
                    if let Some(pro_str) = pro_raw.to_str() {
                        if let Ok(pro_safe) = resolve_safe_output_path(pro_str, root_ref) {
                            let pro = export_kicad_pro(state);
                            let _ = write_atomic(&pro_safe, pro.as_bytes());
                        }
                    }
                }
                "kicad_pro" => {
                    let pro = export_kicad_pro(state);
                    write_atomic(&safe, pro.as_bytes())?;
                }
                "zip" => {
                    let zip_bytes = export_gerber_zip(state, stem)?;
                    write_atomic(&safe, &zip_bytes)?;
                }
                "csv" => {
                    let csv = match target.kind {
                        ExportKind::Bom => export_bom_csv(state)?,
                        ExportKind::Cpl => export_cpl_csv(state)?,
                        ExportKind::Auto => {
                            if fname_lower.contains("cpl")
                                || fname_lower.contains("pos")
                                || fname_lower.contains("pnp")
                                || fname_lower.contains("pick")
                                || fname_lower.contains("place")
                            {
                                export_cpl_csv(state)?
                            } else {
                                export_bom_csv(state)?
                            }
                        }
                    };
                    write_atomic(&safe, csv.as_bytes())?;
                }
                "drl" => {
                    let drl = if fname_lower.contains("npth") {
                        export_excellon_npth(state)
                    } else {
                        export_excellon_pth(state)
                    };
                    write_atomic(&safe, drl.as_bytes())?;
                }
                "gtl" | "gbl" | "g1l" | "g2l" | "gts" | "gbs" | "gtp" | "gbp" | "gto" | "gbo"
                | "gko" => {
                    let set = export_gerber_set(state, stem)?;
                    let want_suffix = format!(".{}", ext.to_ascii_uppercase());
                    let (_, content) = set
                        .into_iter()
                        .find(|(name, _)| name.to_ascii_uppercase().ends_with(&want_suffix))
                        .ok_or_else(|| {
                            CoreError::new(format!(
                                "Gerber layer '.{}' is not available on this {}L board",
                                ext,
                                state.layer_count()
                            ))
                        })?;
                    write_atomic(&safe, content.as_bytes())?;
                }
                _ => unreachable!(),
            }
            norm_keys.push(normalize_export_key(raw, &safe, root_ref));
            res.wrote.push(raw.clone());
        }
        Ok((res, norm_keys))
    }

    pub fn tx(&mut self, action: &str, tag: Option<&str>) -> Result<String, CoreError> {
        match action {
            "checkpoint" => {
                let name = match tag {
                    Some(t) => t.to_string(),
                    None => loop {
                        self.cp_seq += 1;
                        let candidate = format!("cp_{}", self.cp_seq);
                        if !self.checkpoints.contains_key(&candidate) {
                            break candidate;
                        }
                    },
                };
                if !self.checkpoints.contains_key(&name) && self.checkpoints.len() >= MAX_CHECKPOINTS
                {
                    return Err(CoreError::new(format!(
                        "checkpoint limit ({}) reached",
                        MAX_CHECKPOINTS
                    )));
                }
                self.checkpoints
                    .insert(name.clone(), (self.state.clone(), self.last_metrics));
                Ok(format!("checkpoint saved: {}", name))
            }
            "rollback" => {
                let name = tag.ok_or_else(|| CoreError::new("rollback requires tag"))?;
                let (snap_state, snap_metrics) = self
                    .checkpoints
                    .get(name)
                    .cloned()
                    .ok_or_else(|| CoreError::new(format!("unknown checkpoint '{}'", name)))?;
                let prev_state = self.state.clone();
                let prev_metrics = self.last_metrics;
                self.push_undo(prev_state, prev_metrics);
                self.state = snap_state;
                self.last_metrics = snap_metrics;
                self.state_rev += 1;
                Ok(format!("rolled back to checkpoint: {}", name))
            }
            "undo" => {
                let (utag, prev, prev_metrics) = self
                    .undo_stack
                    .pop_back()
                    .ok_or_else(|| CoreError::new("undo stack is empty"))?;
                self.state = prev;
                self.last_metrics = prev_metrics;
                self.state_rev += 1;
                Ok(format!("undid to {}", utag))
            }
            "reset" => {
                self.state = BoardState::new();
                self.undo_stack.clear();
                self.checkpoints.clear();
                self.cp_seq = 0;
                self.state_rev += 1;
                self.eval_turns = 0;
                self.last_metrics = None;
                self.exported_revs.clear();
                Ok("board state reset".to_string())
            }
            other => Err(CoreError::new(format!(
                "unknown tx action '{}' (expected checkpoint|rollback|undo|reset)",
                other
            ))),
        }
    }

    pub fn format_eval_summary(&self, res: &SessionEvalResult, critique: bool) -> String {
        let bb = self
            .state
            .outline
            .as_ref()
            .map(|o| o.bbox())
            .unwrap_or_default();
        let status_head = match res.status {
            EvalStatus::Ok => "OK".to_string(),
            EvalStatus::FailVerify => format!("FAIL_VERIFY (tx_undo={})", res.undo_tag),
        };
        let mut s = format!(
            "{} | {}x{}mm ({}L {}) | parts={} nets={} | ERC={} DRC={} UNROUTED={} | tracks={}mm vias={}",
            status_head,
            fmt_nm_mm(bb.width(), 1),
            fmt_nm_mm(bb.height(), 1),
            self.state.layer_count(),
            self.state.rules.name,
            self.state.components.len(),
            self.state.nets.len(),
            res.report.erc_count(),
            res.report.drc_count(),
            res.report.unrouted_count(),
            fmt_nm_mm(self.state.total_track_length_nm(), 1),
            self.state.all_vias().len(),
        );
        if res.delta.is_turn2 {
            let mut ds = Vec::new();
            let d = res.delta;
            if d.d_parts != 0 {
                ds.push(format!("parts{:+}", d.d_parts));
            }
            if d.d_nets != 0 {
                ds.push(format!("nets{:+}", d.d_nets));
            }
            if d.d_erc != 0 {
                ds.push(format!("ERC{:+}", d.d_erc));
            }
            if d.d_drc != 0 {
                ds.push(format!("DRC{:+}", d.d_drc));
            }
            if d.d_unrouted != 0 {
                ds.push(format!("UNROUTED{:+}", d.d_unrouted));
            }
            if d.d_vias != 0 {
                ds.push(format!("vias{:+}", d.d_vias));
            }
            if d.d_tracks_nm.abs() >= 100_000 {
                let sign = if d.d_tracks_nm >= 0 { "+" } else { "-" };
                ds.push(format!(
                    "tracks{}{}mm",
                    sign,
                    fmt_nm_mm(d.d_tracks_nm.abs(), 1)
                ));
            }
            if !ds.is_empty() {
                s.push_str(&format!(" | delta: {}", ds.join(" ")));
            }
        }
        if !res.outcome.moved.is_empty() {
            let mv: Vec<String> = res
                .outcome
                .moved
                .iter()
                .map(|(r, d)| format!("{}({}mm)", r, fmt_nm_mm(*d, 2)))
                .collect();
            s.push_str(&format!(" | moved: {}", mv.join(", ")));
        }
        if let Some(rs) = &res.outcome.route_summary {
            if !rs.is_empty() {
                s.push_str(&format!(" | route: {}", rs));
            }
        }
        if !res.outcome.notes.is_empty() {
            let notes: Vec<&str> = res.outcome.notes.iter().take(3).map(|x| x.as_str()).collect();
            s.push_str(&format!(" | notes: {}", notes.join("; ")));
        }
        if !res.exports.wrote.is_empty() {
            s.push_str(&format!(" | wrote: {}", res.exports.wrote.join(", ")));
        }
        if !res.exports.refused.is_empty() {
            s.push_str(&format!(
                " | refused(strict): {}",
                res.exports.refused.join(", ")
            ));
        }
        let stale = self.stale_exports();
        if !stale.is_empty() {
            s.push_str(&format!(" | sync: stale({})", stale.join(", ")));
        }
        if res.status == EvalStatus::FailVerify {
            let mut top = Vec::new();
            for v in res
                .report
                .erc_errors
                .iter()
                .chain(res.report.drc_errors.iter())
                .take(3)
            {
                let loc = v
                    .pos
                    .map(|p| format!(" @ {},{}", fmt_nm_mm(p.x, 1), fmt_nm_mm(p.y, 1)))
                    .unwrap_or_default();
                top.push(format!("{}{}", v.message, loc));
            }
            for aw in res.report.airwires.iter().take(2) {
                top.push(format!(
                    "UNROUTED({}) ({},{})->({},{})",
                    aw.net,
                    fmt_nm_mm(aw.a.x, 1),
                    fmt_nm_mm(aw.a.y, 1),
                    fmt_nm_mm(aw.b.x, 1),
                    fmt_nm_mm(aw.b.y, 1)
                ));
            }
            if !top.is_empty() {
                s.push_str(&format!(" | top: {}", top.join("; ")));
            }
        }
        if critique && !res.report.lint_warnings.is_empty() {
            let warns: Vec<String> = res
                .report
                .lint_warnings
                .iter()
                .take(3)
                .map(|w| w.message.clone())
                .collect();
            s.push_str(&format!(" | lint: {}", warns.join("; ")));
        }
        s
    }

    pub fn inspect_json(&mut self) -> Result<String, CoreError> {
        let rep = self.verify()?;
        let bb = self
            .state
            .outline
            .as_ref()
            .map(|o| o.bbox())
            .unwrap_or_default();
        let viol_to_json = |v: &tracera_core::DrcViolation| -> Json {
            let mut m = BTreeMap::new();
            m.insert("severity".into(), Json::Str(format!("{:?}", v.severity)));
            m.insert("kind".into(), Json::Str(format!("{:?}", v.kind)));
            m.insert("message".into(), Json::Str(v.message.clone()));
            if let Some(layer) = v.layer {
                m.insert("layer".into(), Json::Str(layer.as_str().into()));
            }
            if let Some(p) = v.pos {
                let mut pm = BTreeMap::new();
                pm.insert("x_mm".into(), Json::Str(fmt_nm_mm(p.x, 3)));
                pm.insert("y_mm".into(), Json::Str(fmt_nm_mm(p.y, 3)));
                m.insert("pos".into(), Json::Obj(pm));
            }
            if let Some(h) = &v.hint {
                m.insert("hint".into(), Json::Str(h.clone()));
            }
            Json::Obj(m)
        };
        let mut root = BTreeMap::new();
        root.insert("clean".into(), Json::Bool(rep.is_clean()));
        root.insert("width_mm".into(), Json::Str(fmt_nm_mm(bb.width(), 2)));
        root.insert("height_mm".into(), Json::Str(fmt_nm_mm(bb.height(), 2)));
        root.insert("layers".into(), Json::Int(self.state.layer_count() as i64));
        root.insert("stackup".into(), Json::Str(self.state.stackup().as_str().into()));
        root.insert("rules".into(), Json::Str(self.state.rules.name.clone()));
        root.insert("parts".into(), Json::Int(self.state.components.len() as i64));
        root.insert("nets".into(), Json::Int(self.state.nets.len() as i64));
        root.insert("vias".into(), Json::Int(self.state.all_vias().len() as i64));
        root.insert(
            "tracks_mm".into(),
            Json::Str(fmt_nm_mm(self.state.total_track_length_nm(), 2)),
        );
        root.insert("erc_count".into(), Json::Int(rep.erc_count() as i64));
        root.insert("drc_count".into(), Json::Int(rep.drc_count() as i64));
        root.insert(
            "unrouted_count".into(),
            Json::Int(rep.unrouted_count() as i64),
        );
        root.insert(
            "lint_count".into(),
            Json::Int(rep.lint_warnings.len() as i64),
        );
        root.insert(
            "erc".into(),
            Json::Arr(rep.erc_errors.iter().map(viol_to_json).collect()),
        );
        root.insert(
            "drc".into(),
            Json::Arr(rep.drc_errors.iter().map(viol_to_json).collect()),
        );
        root.insert(
            "lint".into(),
            Json::Arr(rep.lint_warnings.iter().map(viol_to_json).collect()),
        );
        root.insert(
            "airwires".into(),
            Json::Arr(
                rep.airwires
                    .iter()
                    .map(|aw| {
                        let mut m = BTreeMap::new();
                        m.insert("net".into(), Json::Str(aw.net.clone()));
                        m.insert("ax_mm".into(), Json::Str(fmt_nm_mm(aw.a.x, 3)));
                        m.insert("ay_mm".into(), Json::Str(fmt_nm_mm(aw.a.y, 3)));
                        m.insert("bx_mm".into(), Json::Str(fmt_nm_mm(aw.b.x, 3)));
                        m.insert("by_mm".into(), Json::Str(fmt_nm_mm(aw.b.y, 3)));
                        Json::Obj(m)
                    })
                    .collect(),
            ),
        );
        let stale = self.stale_exports();
        if !stale.is_empty() {
            root.insert(
                "stale_exports".into(),
                Json::Arr(stale.into_iter().map(Json::Str).collect()),
            );
        }
        Ok(Json::Obj(root).to_json_line())
    }

    pub fn inspect(
        &mut self,
        view: Option<&str>,
        part: Option<&str>,
        net: Option<&str>,
        lint: bool,
        topic: Option<&str>,
    ) -> Result<String, CoreError> {
        if let Some(t) = topic {
            return Ok(try_topic_spec_text(t)?.to_string());
        }
        self.ensure_materialized()?;

        if let Some(p_name) = part {
            let comp = self
                .state
                .components
                .get(p_name)
                .ok_or_else(|| CoreError::new(format!("unknown component '{}'", p_name)))?;
            let mut out = format!(
                "{} ({}) val=\"{}\" pos=({},{}) rot={}deg side={} dnp={}\n",
                comp.refdes,
                comp.footprint_name,
                comp.value,
                fmt_nm_mm(comp.pos.x, 2),
                fmt_nm_mm(comp.pos.y, 2),
                comp.rot_mdeg / 1000,
                comp.side.as_str(),
                comp.dnp
            );
            for pad in &comp.pads {
                let wp = comp.pad_world_pos(pad);
                let pnet = self.state.pad_net(&comp.refdes, &pad.id).unwrap_or("-");
                out.push_str(&format!(
                    "  pad {} @ ({},{}) net={}\n",
                    pad.id,
                    fmt_nm_mm(wp.x, 2),
                    fmt_nm_mm(wp.y, 2),
                    pnet
                ));
            }
            return Ok(out);
        }

        if let Some(n_name) = net {
            let n = self
                .state
                .nets
                .get(n_name)
                .ok_or_else(|| CoreError::new(format!("unknown net '{}'", n_name)))?;
            let len: i64 = self
                .state
                .tracks
                .iter()
                .filter(|t| t.net == n_name)
                .map(|t| tracera_core::isqrt128(tracera_core::dist_sq128(t.a, t.b)))
                .sum();
            let vias = self
                .state
                .all_vias()
                .into_iter()
                .filter(|v| v.net == n_name)
                .count();
            let (comps, aws) = tracera_drc::net_connected_components(&self.state, n_name);
            return Ok(format!(
                "net {} | pads={} | length={}mm | vias={} | components={} unrouted={}",
                n.name,
                n.pads.len(),
                fmt_nm_mm(len, 2),
                vias,
                comps,
                aws.len()
            ));
        }

        if let Some(v) = view {
            match v {
                "parts" => {
                    let mut out = String::from("ref x(mm) y(mm) rot side lcsc\n");
                    for c in self.state.components.values() {
                        out.push_str(&format!(
                            "{} {} {} {} {} {}\n",
                            c.refdes,
                            fmt_nm_mm(c.pos.x, 2),
                            fmt_nm_mm(c.pos.y, 2),
                            c.rot_mdeg / 1000,
                            c.side.as_str(),
                            c.lcsc.as_deref().unwrap_or("-")
                        ));
                    }
                    return Ok(out);
                }
                "nets" => {
                    let mut out = String::from("net pads len(mm) unrouted\n");
                    for n in self.state.nets.values() {
                        let len: i64 = self
                            .state
                            .tracks
                            .iter()
                            .filter(|t| t.net == n.name)
                            .map(|t| tracera_core::isqrt128(tracera_core::dist_sq128(t.a, t.b)))
                            .sum();
                        let (_, aws) = tracera_drc::net_connected_components(&self.state, &n.name);
                        out.push_str(&format!(
                            "{} {} {} {}\n",
                            n.name,
                            n.pads.len(),
                            fmt_nm_mm(len, 2),
                            aws.len()
                        ));
                    }
                    return Ok(out);
                }
                other => {
                    return Err(CoreError::new(format!(
                        "unknown inspect view '{}' (expected parts|nets)",
                        other
                    )))
                }
            }
        }

        let rep = self.verify()?;
        if lint {
            let mut out = format!(
                "ERC={} DRC={} UNROUTED={} LINT={}\n",
                rep.erc_count(),
                rep.drc_count(),
                rep.unrouted_count(),
                rep.lint_warnings.len()
            );
            let all_v: Vec<_> = rep
                .erc_errors
                .iter()
                .chain(rep.drc_errors.iter())
                .chain(rep.lint_warnings.iter())
                .collect();
            for v in all_v.iter().take(MAX_DRC_MCP_RETURNED) {
                let loc = v
                    .pos
                    .map(|p| format!(" @ ({},{})", fmt_nm_mm(p.x, 2), fmt_nm_mm(p.y, 2)))
                    .unwrap_or_default();
                out.push_str(&format!("[{:?}] {}{}\n", v.severity, v.message, loc));
            }
            if all_v.len() > MAX_DRC_MCP_RETURNED {
                out.push_str(&format!(
                    "... truncated ({} more)\n",
                    all_v.len() - MAX_DRC_MCP_RETURNED
                ));
            }
            for aw in rep.airwires.iter().take(20) {
                out.push_str(&format!(
                    "[UNROUTED] {} ({},{}) -> ({},{})\n",
                    aw.net,
                    fmt_nm_mm(aw.a.x, 2),
                    fmt_nm_mm(aw.a.y, 2),
                    fmt_nm_mm(aw.b.x, 2),
                    fmt_nm_mm(aw.b.y, 2)
                ));
            }
            return Ok(out);
        }

        let bb = self
            .state
            .outline
            .as_ref()
            .map(|o| o.bbox())
            .unwrap_or_default();
        let mut out = format!(
            "board={}x{}mm layers={} rules={} parts={} nets={} tracks={}mm vias={} pours={} | ERC={} DRC={} UNROUTED={}",
            fmt_nm_mm(bb.width(), 1),
            fmt_nm_mm(bb.height(), 1),
            self.state.layer_count(),
            self.state.rules.name,
            self.state.components.len(),
            self.state.nets.len(),
            fmt_nm_mm(self.state.total_track_length_nm(), 1),
            self.state.all_vias().len(),
            self.state.pours.len(),
            rep.erc_count(),
            rep.drc_count(),
            rep.unrouted_count()
        );
        let stale = self.stale_exports();
        if !stale.is_empty() {
            out.push_str(&format!(" | sync: stale({})", stale.join(", ")));
        }
        Ok(out)
    }
}

fn arc_eq<T: std::fmt::Debug>(a: &Arc<T>, b: &Arc<T>) -> bool {
    Arc::ptr_eq(a, b) || format!("{:?}", a.as_ref()) == format!("{:?}", b.as_ref())
}

fn board_state_unchanged(a: &BoardState, b: &BoardState) -> bool {
    let opt_arc_eq = |x: &Option<Arc<_>>, y: &Option<Arc<_>>| match (x, y) {
        (None, None) => true,
        (Some(ax), Some(ay)) => arc_eq(ax, ay),
        _ => false,
    };
    a.pours_dirty == b.pours_dirty
        && a.teardrops_cfg == b.teardrops_cfg
        && a.panel == b.panel
        && arc_eq(&a.rules, &b.rules)
        && opt_arc_eq(&a.outline, &b.outline)
        && arc_eq(&a.components, &b.components)
        && arc_eq(&a.placement_dag, &b.placement_dag)
        && arc_eq(&a.placement_dirty, &b.placement_dirty)
        && arc_eq(&a.keepouts, &b.keepouts)
        && arc_eq(&a.nets, &b.nets)
        && arc_eq(&a.diff_pairs, &b.diff_pairs)
        && arc_eq(&a.plane_intents, &b.plane_intents)
        && arc_eq(&a.tracks, &b.tracks)
        && arc_eq(&a.vias, &b.vias)
        && arc_eq(&a.teardrops, &b.teardrops)
        && arc_eq(&a.pours, &b.pours)
        && arc_eq(&a.labels, &b.labels)
        && arc_eq(&a.scalars, &b.scalars)
        && arc_eq(&a.def_sources, &b.def_sources)
}

/// Recognize `import_kicad_file("path/to/board.kicad_pcb")` (with optional trailing `;` and `#` comment)
/// in MCP `eval` calls, decoding standard `\\` and `\"` escapes and rejecting control characters.
#[cfg(feature = "native")]
fn parse_import_kicad_file_call(trimmed: &str) -> Option<String> {
    let rest = trimmed.strip_prefix("import_kicad_file")?.trim_start();
    let rest = rest.strip_prefix('(')?.trim_start();
    let mut chars = rest.chars();
    if chars.next()? != '"' {
        return None;
    }
    let mut out = String::new();
    let mut closed = false;
    while let Some(ch) = chars.next() {
        match ch {
            '"' => {
                closed = true;
                break;
            }
            '\\' => {
                let esc = chars.next()?;
                match esc {
                    '\\' => out.push('\\'),
                    '"' => out.push('"'),
                    _ => return None,
                }
            }
            c if (c as u32) < 0x20 => return None,
            c => out.push(c),
        }
    }
    if !closed || out.is_empty() {
        return None;
    }
    let tail = chars.as_str().trim_start();
    let tail = tail.strip_prefix(')')?.trim_start();
    let tail = tail.strip_prefix(';').unwrap_or(tail).trim_start();
    if tail.is_empty() || tail.starts_with('#') {
        // Reject multi-line trailing statements after a comment
        if let Some(after_nl) = tail.split_once('\n').map(|(_, r)| r.trim()) {
            if !after_nl.is_empty() && !after_nl.starts_with('#') {
                return None;
            }
        }
        Some(out)
    } else {
        None
    }
}

pub fn core_spec_text() -> &'static str {
    r#"# Tracera-Pipe Core (<750 tok, 2L/4L PCB DSL, mm, origin=bottom-left)
board(w, h, rules="jlcpcb_2l"|"jlcpcb_4l", layers=2|4, stackup="7628"|"3313", thickness=1.6, copper_oz=1)
  | corner_radius(r) | mount_holes(dia=2.2, head_dia=4.5, inset=2.8, corners=["nw","ne"]) | cutout(w,h,at=(x,y)) | teardrops()
Parts: res|cap|ind|led|diode("0402".."1206", val) # led:.A/.K cap:.P/.N
  sot23(3|5|6), sot223(), soic|ssop|tssop(n,pitch,body_w), lqfp(n), dpak(), header(r,c,pitch=2.54)
  qfn|dfn(n, pitch=0.5, body=3.0, epad=1.6, unused="nc"), testpoint(dia), fiducial(at=(x,y)), hole(dia), custom_footprint(...)
Presets: usb_c("16p_m12"), jst_sh(4), jst_ph(n), ch340c(), ams1117(), usblc6(), xtal_3225()
Ops: | value(s) | lcsc(s) | mpn(s) | dnp() | lock() | side("top"|"bottom") | flip() | ref(name)
  | pins(1="3V3", epad="GND") | nc([...]) | thermal_vias(grid=(1,1), drill=0.3, net="GND")
  | at(x,y)|at("center") | rot(deg) | edge("north"|"south"|"east"|"west", inset=0, offset=0)
  | near(U1.VDD, gap=0.8, side="west") | beside(R1, gap=0.8, dir="north") | align("x"|"y", to=U1) | cpl_rot(deg) | cpl_offset(x,y)
Nets: net("3V3",[J1["3V3"],U1.VDD]) | class(width=0.35,current=1.0,voltage=24) | power_source()
  net_add(n,[...]), net_remove(n,[...]), diff_pair(p,n,max_skew=2.0), import_netlist(src)
Pours/Route (pour BEFORE autoroute!; layers=top|in1|in2|bottom):
  pour("GND", layer="bottom", clearance=0.25, thermal=true, rect=(x1,y1,x2,y2)?), unpour(net, layer)
  panelize(cols=2, rows=2, rail=5.0, gap=2.0, style="vscore"|"mousebite")
  legalize(), autoroute(ripup=25, via_cost=8, grid=0.125), stitch_vias("GND", pitch=5.0)
  route(net, layer="top", width=0.35, pts=[U1.VDD, via(x,y,to="in2"), C1.1], lock=true)
  unroute(net?), remove(R1), keepout(w, h, at=(x,y)), label(text, at=(x,y), size=1.0)
Helpers: def f(x)=..., range(n), str(x), mil(x), ipc_width(a), ipc_clearance(v), imp_width(z, diff=false)
Ex: board(25,20)|corner_radius(1.5); J1=header(1,4)|pins(1="3V3",2="GND")|dnp()|edge("south",inset=2.5)
  C1=cap("0603","100nF")|near(J1["3V3"],gap=0.8); net("3V3",[J1["3V3"],C1.1])|power_source(); net("GND",[J1.GND,C1.2]); pour("GND",layer="bottom"); legalize(); autoroute()
"#
}

pub fn try_topic_spec_text(topic: &str) -> Result<&'static str, CoreError> {
    match topic {
        "core" => Ok(core_spec_text()),
        "footprints" => Ok(
            "Footprints: res/cap/ind/led/diode (0402|0603|0805|1206|1210|2512|SOD-123), sot23(3|5|6), sot223, soic/ssop/tssop, qfn (4-sided), dfn (2-sided, even pins), header, testpoint, fiducial, hole.\nPresets: usb_c(\"16p_m12\") [C165948, 4x G85 slots, 2x NPTH pegs, VBUS/GND/DP/DN/CC1/CC2/SBU1/SBU2/SHIELD], jst_sh(4) [C160404], ch340c() [C84681], ams1117() [C6186].",
        ),
        "routing" => Ok(
            "2L/4L Plane-Preserving & PathFinder Routing: Declare pours BEFORE autoroute() (2L: pour(\"GND\", layer=\"bottom\"); 4L: pour(\"GND\", layer=\"in1\") + pour(\"3V3\", layer=\"in2\")) so dedicated planes stay unbroken (only 1 full-board pour per layer). Through-vias tie solid to inner planes; THT keeps 4-spoke thermals; SMD pads never cut In1/In2. 3-phase router: Phase 1 fast strict-legal pass; Phase 2 PathFinder negotiated congestion if unrouted > 0; Phase 3 strict-legal DRC-clean finalization. Auto fine-pitch neckdown, octilinear smoothing, diff_pair meandering, teardrops (board(...) | teardrops()), stitch_vias across any >=2 poured layers. Manual 4L layer jump: via(x, y, to=\"in1\"|\"in2\"|\"bottom\").",
        ),
        "assembly" => Ok(
            "JLCPCB PCBA: Use lcsc(\"C14663\") for LCSC codes (distinct from mpn()). Mark THT headers/debug parts dnp() to omit from bom.csv/cpl.csv. Override pick-and-place orientation/centroid with cpl_rot(deg) and cpl_offset(x, y). Place >=3 asymmetric fiducials >=3.85mm from board edges on fine-pitch PCBA.",
        ),
        "rules" => Ok(
            "Fab Presets: jlcpcb_2l (0.15mm trace/space, 0.30/0.60mm via, 0.30mm edge), jlcpcb_2l_tight (0.127mm, 0.30/0.50mm via), pcbway_2l, oshpark_2l (0.152mm, 0.254/0.508mm via, 0.381mm edge). 4L Presets: jlcpcb_4l (JLC04161H-7628: 0.09/0.10mm trace/space, 0.20/0.45mm via, 50ohm=0.31mm, 90ohm diff=0.23/0.15mm) and jlcpcb_4l_3313 / stackup=\"3313\" (JLC04161H-3313: 50ohm=0.16mm, 90ohm diff=0.13/0.15mm). copper_oz=2 bumps min trace/space to 0.20mm.\nIPC & Impedance Helpers: | class(current=2.0, temp_rise=10, voltage=48, coated=false) computes IPC-2152 width (oz^-0.65) and IPC-2221 clearance (Bare B2 default). Standalone: ipc_width(a, temp_rise=10, oz=1), ipc_clearance(v, coated=false), imp_width(z_ohm, diff=false).",
        ),
        other => Err(CoreError::new(format!(
            "unknown spec topic '{}' (expected core|footprints|routing|assembly|rules)",
            other
        ))),
    }
}

pub fn topic_spec_text(topic: &str) -> &'static str {
    try_topic_spec_text(topic).unwrap_or_else(|_| core_spec_text())
}

#[cfg(test)]
mod tests {
    use super::*;

    const MINI_2L: &str = r#"
board(20, 15)
R1 = res("0603", "10k") | lcsc("C25804") | at(6, 7.5)
R2 = res("0603", "10k") | lcsc("C25804") | at(14, 7.5)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
pour("GND", layer="bottom")
autoroute()
"#;

    const MINI_4L: &str = r#"
board(20, 15, rules="jlcpcb_4l", layers=4)
R1 = res("0603", "10k") | lcsc("C25804") | at(6, 7.5)
R2 = res("0603", "10k") | lcsc("C25804") | at(14, 7.5)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
pour("GND", layer="in1")
autoroute()
"#;

    #[test]
    fn test_tx_checkpoint_rollback_undo_reset_consistency() {
        let mut s = Session::new(None);
        s.eval(MINI_2L, false, &[], RenderView::Both).unwrap();

        // Explicit cp_2 then untagged checkpoint must NOT overwrite cp_2!
        s.tx("checkpoint", Some("cp_2")).unwrap();
        let m1 = s.tx("checkpoint", None).unwrap();
        assert_eq!(m1, "checkpoint saved: cp_1");
        let m2 = s.tx("checkpoint", None).unwrap();
        assert_eq!(m2, "checkpoint saved: cp_3");

        // Edit board -> 3 parts, then rollback to cp_2 -> 2 parts
        s.eval(
            r#"R3 = res("0603", "1k") | at(10, 11); net_add("SIG", [R3.1]); net_add("GND", [R3.2]); autoroute()"#,
            false,
            &[],
            RenderView::Both,
        )
        .unwrap();
        assert_eq!(s.state.components.len(), 3);
        s.tx("rollback", Some("cp_2")).unwrap();
        assert_eq!(s.state.components.len(), 2);

        // Next eval delta must be computed against post-rollback metrics (2 -> 3 => +1, not 3 -> 3 => 0!)
        let r = s
            .eval(
                r#"R4 = res("0603", "1k") | at(10, 11)"#,
                false,
                &[],
                RenderView::Both,
            )
            .unwrap();
        assert_eq!(r.delta.d_parts, 1);

        // Rollback pushed undo snapshot, so undo twice restores R3 state!
        s.tx("undo", None).unwrap(); // undoes R4 -> back to 2 parts
        assert_eq!(s.state.components.len(), 2);
        s.tx("undo", None).unwrap(); // undoes rollback -> back to 3 parts (R3)
        assert_eq!(s.state.components.len(), 3);

        // Reset clears checkpoints too
        s.tx("reset", None).unwrap();
        assert!(s.tx("rollback", Some("cp_2")).is_err());
    }

    #[test]
    fn test_try_topic_spec_text_rejects_unknown() {
        assert!(try_topic_spec_text("core").is_ok());
        assert!(try_topic_spec_text("rules").is_ok());
        assert!(try_topic_spec_text("nonexistent").is_err());
        let mut s = Session::new(None);
        assert!(s.inspect(None, None, None, false, Some("bogus")).is_err());
    }

    #[cfg(feature = "native")]
    #[test]
    fn test_parse_import_kicad_file_call_escapes_and_semicolon() {
        assert_eq!(
            parse_import_kicad_file_call(r#"import_kicad_file("board.kicad_pcb"); # comment"#),
            Some("board.kicad_pcb".to_string())
        );
        assert_eq!(
            parse_import_kicad_file_call(r#"import_kicad_file("C:\\boards\\a.kicad_pcb")"#),
            Some(r"C:\boards\a.kicad_pcb".to_string())
        );
        assert_eq!(
            parse_import_kicad_file_call("import_kicad_file(\"bad\npath.kicad_pcb\")"),
            None
        );
        assert_eq!(
            parse_import_kicad_file_call(r#"import_kicad_file("a.kicad_pcb"); autoroute()"#),
            None
        );
    }

    #[cfg(feature = "native")]
    #[test]
    fn test_sync_stale_canonical_keys_noop_rev_filename_dispatch_and_4l_gerbers() {
        let dir = std::env::temp_dir().join(format!("tracera_sess_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        let mut s = Session::new(Some(dir.clone()));
        s.eval(MINI_2L, true, &["out.zip".into()], RenderView::Both)
            .unwrap();
        assert!(s.stale_exports().is_empty());

        // No-op eval (comment only) exporting preview.png must NOT mark out.zip stale!
        s.eval("# render only", true, &["preview.png".into()], RenderView::Top)
            .unwrap();
        assert!(
            s.stale_exports().is_empty(),
            "no-op eval falsely marked stale: {:?}",
            s.stale_exports()
        );

        // Mutating edit marks out.zip & preview.png stale; re-exporting "./out.zip" clears "out.zip"!
        s.eval(
            r#"R3 = res("0603", "1k") | at(10, 12); net_add("SIG", [R3.1]); net_add("GND", [R3.2]); autoroute()"#,
            true,
            &[],
            RenderView::Both,
        )
        .unwrap();
        assert!(s.stale_exports().contains(&"out.zip".to_string()));
        s.export_paths(&["./out.zip".into()], RenderView::Both, true, None)
            .unwrap();
        assert!(
            !s.stale_exports().contains(&"out.zip".to_string()),
            "re-exporting ./out.zip should clear out.zip staleness: {:?}",
            s.stale_exports()
        );

        // Filename-only BOM/CPL & PTH/NPTH dispatch: parent dir "repos/" must NOT turn bom.csv into CPL!
        s.export_paths(
            &["repos/bom.csv".into(), "npth_test/board-PTH.drl".into()],
            RenderView::Both,
            true,
            None,
        )
        .unwrap();
        let bom_txt = std::fs::read_to_string(dir.join("repos/bom.csv")).unwrap();
        assert!(bom_txt.contains("Designator"), "expected BOM, got: {}", bom_txt);
        let pth_txt = std::fs::read_to_string(dir.join("npth_test/board-PTH.drl")).unwrap();
        assert!(pth_txt.contains("T01C"), "expected PTH drill hits, got: {}", pth_txt);

        // Exporting .g1l on a 2L board must fail cleanly (not silently claim wrote)
        assert!(s
            .export_paths(&["inner.g1l".into()], RenderView::Both, false, None)
            .is_err());

        // 4L board exports .g1l and .g2l cleanly!
        let mut s4 = Session::new(Some(dir.clone()));
        s4.eval(MINI_4L, true, &["b.g1l".into(), "b.g2l".into()], RenderView::In1)
            .unwrap();
        assert!(dir.join("b.g1l").exists());
        assert!(dir.join("b.g2l").exists());

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[cfg(all(feature = "native", unix))]
    #[test]
    fn test_import_kicad_file_rejects_sibling_symlink_escape() {
        use std::os::unix::fs::symlink;
        let dir = std::env::temp_dir().join(format!("tracera_ksym_{}", std::process::id()));
        let outside = std::env::temp_dir().join(format!("tracera_kout_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::remove_dir_all(&outside);
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::create_dir_all(&outside).unwrap();

        let mut s0 = Session::new(None);
        s0.eval(MINI_2L, true, &[], RenderView::Both).unwrap();
        let kpcb = tracera_export::export_kicad_pcb(&s0.state).unwrap();
        std::fs::write(dir.join("board.kicad_pcb"), kpcb).unwrap();
        std::fs::write(outside.join("secret.txt"), "TOP_SECRET").unwrap();
        symlink(outside.join("secret.txt"), dir.join("board.kicad_dru")).unwrap();

        let mut s = Session::new(Some(dir.clone()));
        let err = s.eval(r#"import_kicad_file("board.kicad_pcb")"#, false, &[], RenderView::Both);
        assert!(err.is_err(), "sibling .kicad_dru symlink escape must be rejected");

        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::remove_dir_all(&outside);
    }
}
