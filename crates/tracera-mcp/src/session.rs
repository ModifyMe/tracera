//! Stateful Session owning BoardState, Arc-CoW tx checkpoints/undo, EvalHooks,
//! two-tier strict export gating, Turn-2 delta summaries, export staleness tracking,
//! and progressive-disclosure spec topics (§7).

use std::collections::{BTreeMap, VecDeque};
#[cfg(feature = "native")]
use std::path::Path;
use std::path::PathBuf;
use std::sync::Arc;

#[cfg(feature = "native")]
use tracera_core::{
    Component, DesignRules, ModuleLoader, Severity, TransformOutput, MAX_EXPORT_PATHS_PER_CALL,
};
use tracera_core::{
    fmt_nm_mm, BoardState, CoreError, EvalHooks, RouteConfig, StitchConfig, TraceRecorder,
    VerifyMode, VerifyReport, MAX_CHECKPOINTS, MAX_DRC_MCP_RETURNED, MAX_UNDO_STACK,
};
#[cfg(feature = "native")]
use tracera_export::{
    export_bom_csv, export_cpl_csv, export_excellon_npth, export_excellon_pth,
    export_excellon_span_files, export_gerber_set, export_gerber_zip, export_gltf,
    export_gltf_parts, export_kicad_pcb, export_kicad_pro, export_kicad_sch, export_spice,
    export_step,
};
use tracera_lang::{eval_script_with_forced_rules, EvalOutcome};
#[cfg(feature = "native")]
use tracera_render::{
    render_png, render_schematic_png, render_schematic_svg, render_svg_view,
};
use tracera_render::RenderView;

use crate::json::Json;
#[cfg(feature = "native")]
use crate::plugins::{PluginHostConfig, SandboxModuleLoader, StdioPluginHost};
#[cfg(feature = "native")]
use crate::sandbox::{
    normalize_export_key, read_bounded_utf8_file, resolve_safe_input_file,
    resolve_safe_output_path, write_atomic, MAX_KICAD_INPUT_BYTES,
};

pub struct EngineHooks<'a> {
    #[cfg(feature = "native")]
    loader: Option<SandboxModuleLoader>,
    #[cfg(feature = "native")]
    host: Option<&'a StdioPluginHost>,
    #[cfg(feature = "native")]
    rules: Arc<DesignRules>,
    #[cfg(feature = "native")]
    sandbox_root: Option<&'a Path>,
    #[cfg(feature = "native")]
    base_dir: Option<&'a Path>,
    trace: Option<&'a mut TraceRecorder>,
}

impl<'a> EngineHooks<'a> {
    #[cfg(feature = "native")]
    fn new(
        loader: Option<SandboxModuleLoader>,
        host: Option<&'a StdioPluginHost>,
        rules: Arc<DesignRules>,
        sandbox_root: Option<&'a Path>,
        base_dir: Option<&'a Path>,
        trace: Option<&'a mut TraceRecorder>,
    ) -> Self {
        Self {
            loader,
            host,
            rules,
            sandbox_root,
            base_dir,
            trace,
        }
    }

    #[cfg(not(feature = "native"))]
    fn new_wasm(trace: Option<&'a mut TraceRecorder>) -> Self {
        Self { trace }
    }
}

#[cfg(feature = "native")]
#[inline(never)]
fn merge_plugin_drc(
    state: &BoardState,
    host: Option<&StdioPluginHost>,
    report: &mut VerifyReport,
) -> Result<(), CoreError> {
    let Some(h) = host else {
        return Ok(());
    };
    h.validate_allowed_plugins()?;
    if !h.has_enabled_drc_plugins() {
        return Ok(());
    }
    for v in h.run_drc_plugins(state)? {
        match v.severity {
            Severity::Error => report.drc_errors.push(v),
            Severity::Warning => report.lint_warnings.push(v),
        }
    }
    Ok(())
}

fn strip_panel_tile_prefixes(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = String::with_capacity(s.len());
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i] == b'P' && (i == 0 || !bytes[i - 1].is_ascii_alphanumeric()) {
            let mut j = i + 1;
            let c_start = j;
            while j < bytes.len() && bytes[j].is_ascii_digit() {
                j += 1;
            }
            if j > c_start && j < bytes.len() && bytes[j] == b'x' {
                j += 1;
                let r_start = j;
                while j < bytes.len() && bytes[j].is_ascii_digit() {
                    j += 1;
                }
                if j > r_start && j < bytes.len() && bytes[j] == b'_' {
                    i = j + 1;
                    continue;
                }
            }
        }
        let ch = s[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

/// Expand a panelized `BoardState` into its fab-ready panel representation, subtracting any
/// panel-added MouseBite/tooling NPTH drills from tiled pours so exported Gerbers and panel DRC
/// agree exactly.
fn expand_panel_for_fab(state: &BoardState) -> Result<BoardState, CoreError> {
    let mut expanded = tracera_core::expand_panel(state)?;
    if !expanded.pours.is_empty()
        && state
            .panel
            .is_some_and(|p| p.style == tracera_core::PanelStyle::MouseBite)
    {
        tracera_route::subtract_panel_drills_from_pours(&mut expanded);
    }
    Ok(expanded)
}

/// Run single-board DRC/ERC/connectivity verification AND, whenever `state.panel.is_some()`,
/// expand the panel and verify panel-level DRC (mousebite drill-to-pour/pad/edge/cutout clearance,
/// cross-tile courtyard overlaps, overhanging connector V-score collisions), merging any new
/// panel errors into `rep.drc_errors` prefixed with `"panel: "`.
fn verify_board_with_panel(state: &BoardState) -> VerifyReport {
    let mut rep = tracera_drc::verify_board(state);
    if state.panel.is_none() || state.outline.is_none() {
        return rep;
    }
    let expanded = match expand_panel_for_fab(state) {
        Ok(exp) => exp,
        Err(err) => {
            rep.drc_errors.push(tracera_core::DrcViolation {
                severity: tracera_core::Severity::Error,
                kind: tracera_core::ViolationKind::DrcCourtyardOverlap,
                layer: None,
                pos: None,
                message: format!("panel: {}", err),
                hint: Some(
                    "fix panelization geometry, gap, or overhanging connectors before export"
                        .into(),
                ),
                refdes: None,
                pad_id: None,
                net: None,
                plugin_code: Some("PANEL_EXPAND".into()),
            });
            return rep;
        }
    };
    let panel_rep = tracera_drc::verify_board(&expanded);
    if panel_rep.drc_errors.is_empty() {
        return rep;
    }
    let existing_msgs: Vec<String> = rep.drc_errors.iter().map(|e| e.message.clone()).collect();
    let mut seen_panel: Vec<String> = Vec::new();
    for mut err in panel_rep.drc_errors {
        let stripped = strip_panel_tile_prefixes(&err.message);
        if existing_msgs.iter().any(|m| m == &stripped) {
            continue;
        }
        if seen_panel.iter().any(|m| m == &err.message) {
            continue;
        }
        seen_panel.push(err.message.clone());
        err.message = format!("panel: {}", err.message);
        rep.drc_errors.push(err);
    }
    rep
}

fn needs_pour_materialize(state: &BoardState) -> bool {
    state.outline.is_some()
        && (state.pours_dirty
            || (!state.plane_intents.is_empty() && state.pours.len() != state.plane_intents.len()))
}

impl EvalHooks for EngineHooks<'_> {
    fn autoroute(&mut self, state: &mut BoardState, cfg: RouteConfig) -> Result<String, CoreError> {
        tracera_route::autoroute_board_traced(state, cfg, self.trace.as_deref_mut())
    }

    fn materialize_pours(&mut self, state: &mut BoardState) -> Result<(), CoreError> {
        tracera_route::materialize_pours_traced(state, self.trace.as_deref_mut())
    }

    fn stitch_vias(&mut self, state: &mut BoardState, cfg: StitchConfig) -> Result<usize, CoreError> {
        tracera_route::stitch_vias_traced(state, cfg, self.trace.as_deref_mut())
    }

    fn trace(&mut self) -> Option<&mut TraceRecorder> {
        self.trace.as_deref_mut()
    }

    fn verify(&mut self, state: &mut BoardState) -> Result<VerifyReport, CoreError> {
        if needs_pour_materialize(state) {
            self.materialize_pours(state)?;
        }
        #[cfg(feature = "native")]
        let mut rep = verify_board_with_panel(state);
        #[cfg(not(feature = "native"))]
        let rep = verify_board_with_panel(state);
        #[cfg(feature = "native")]
        merge_plugin_drc(state, self.host, &mut rep)?;
        Ok(rep)
    }

    #[cfg(feature = "native")]
    fn load_module(&mut self, spec: &str) -> Result<String, CoreError> {
        let Some(loader) = self.loader.as_mut() else {
            return Err(CoreError::from_str("module loader not enabled"));
        };
        loader.load_module(spec)
    }

    #[cfg(feature = "native")]
    fn read_kicad_mod(&mut self, path_str: &str) -> Result<String, CoreError> {
        let resolved_owned: String;
        let query_path = if self.sandbox_root.is_none() && Path::new(path_str).is_relative() {
            if let Some(base) = self.base_dir {
                let candidate = base.join(path_str);
                if candidate.exists() {
                    resolved_owned = candidate
                        .to_str()
                        .ok_or_else(|| CoreError::from_str("non-UTF-8 kicad_mod path"))?
                        .to_string();
                    resolved_owned.as_str()
                } else {
                    path_str
                }
            } else {
                path_str
            }
        } else {
            path_str
        };
        let safe = resolve_safe_input_file(query_path, self.sandbox_root, &["kicad_mod"])?;
        read_bounded_utf8_file(&safe, tracera_core::MAX_SEXPR_BYTES)
            .map_err(|e| CoreError::fmt(format_args!("failed to read {}: {}", path_str, e.msg)))
    }

    #[cfg(feature = "native")]
    fn resolve_part(&mut self, uri: &str, params: &Json) -> Result<Component, CoreError> {
        let Some(host) = self.host else {
            return Err(CoreError::fmt(format_args!(
                "no part plugin enabled for '{}' (pass --plugin-dir & --allow-plugins)",
                uri
            )));
        };
        host.resolve_part(uri, params, &self.rules)
    }

    #[cfg(feature = "native")]
    fn apply_plugin_transform(
        &mut self,
        state: &BoardState,
        op: &str,
        params: &Json,
    ) -> Result<TransformOutput, CoreError> {
        let Some(host) = self.host else {
            return Err(CoreError::fmt(format_args!(
                "no transform plugin enabled for '{}' (pass --plugin-dir & --allow-plugins)",
                op
            )));
        };
        host.apply_transform(state, op, params)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EvalStatus {
    Ok,
    FailVerify,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportKind {
    /// Dispatch by file extension (and CSV/DRL/.sch.* filename hints).
    Auto,
    /// Explicitly write JLCPCB BOM CSV regardless of filename.
    Bom,
    /// Explicitly write JLCPCB CPL CSV regardless of filename.
    Cpl,
    /// Explicitly write schematic SVG regardless of filename/view.
    SchematicSvg,
    /// Explicitly write schematic PNG regardless of filename/view.
    SchematicPng,
    /// Explicitly write KiCad 8.0 `.kicad_sch`.
    KicadSch,
    /// Explicitly write SPICE3 `.cir` netlist.
    Spice,
    /// Explicitly write multi-node glTF 2.0 with separate per-part & per-layer nodes (`--gltf-parts`).
    GltfParts,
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

    pub fn schematic_svg(path: impl Into<String>) -> Self {
        Self {
            path: path.into(),
            kind: ExportKind::SchematicSvg,
        }
    }

    pub fn schematic_png(path: impl Into<String>) -> Self {
        Self {
            path: path.into(),
            kind: ExportKind::SchematicPng,
        }
    }

    pub fn kicad_sch(path: impl Into<String>) -> Self {
        Self {
            path: path.into(),
            kind: ExportKind::KicadSch,
        }
    }

    pub fn spice(path: impl Into<String>) -> Self {
        Self {
            path: path.into(),
            kind: ExportKind::Spice,
        }
    }

    pub fn gltf_parts(path: impl Into<String>) -> Self {
        Self {
            path: path.into(),
            kind: ExportKind::GltfParts,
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
    pub base_dir: Option<PathBuf>,
    #[cfg(feature = "native")]
    pub plugin_config: PluginHostConfig,
    #[cfg(feature = "native")]
    plugin_host: Option<(Option<PathBuf>, Arc<StdioPluginHost>)>,
    undo_stack: VecDeque<(String, BoardState, Option<LastMetrics>)>,
    checkpoints: Vec<(String, (BoardState, Option<LastMetrics>))>,
    auto_seq: u64,
    cp_seq: u64,
    state_rev: u64,
    eval_turns: u64,
    last_metrics: Option<LastMetrics>,
    exported_revs: Vec<(String, u64)>,
    /// Optional step-by-step design trace recorder (lives outside `BoardState`).
    pub trace: Option<TraceRecorder>,
}

impl Default for Session {
    fn default() -> Self {
        Self::new(None)
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn trace_now() -> std::time::Instant {
    std::time::Instant::now()
}

#[cfg(not(target_arch = "wasm32"))]
fn trace_elapsed_ms(t0: std::time::Instant) -> u64 {
    t0.elapsed().as_millis() as u64
}

#[cfg(target_arch = "wasm32")]
fn trace_now() -> () {}

#[cfg(target_arch = "wasm32")]
fn trace_elapsed_ms(_t0: ()) -> u64 {
    0
}

impl Session {
    pub fn new(sandbox_root: Option<PathBuf>) -> Self {
        let base_dir = sandbox_root.clone();
        Self {
            state: BoardState::new(),
            sandbox_root,
            base_dir,
            #[cfg(feature = "native")]
            plugin_config: PluginHostConfig::default(),
            #[cfg(feature = "native")]
            plugin_host: None,
            undo_stack: VecDeque::new(),
            checkpoints: Vec::new(),
            auto_seq: 0,
            cp_seq: 0,
            state_rev: 0,
            eval_turns: 0,
            last_metrics: None,
            exported_revs: Vec::new(),
            trace: None,
        }
    }

    #[cfg(feature = "native")]
    pub fn with_plugins(
        sandbox_root: Option<PathBuf>,
        base_dir: Option<PathBuf>,
        plugin_config: PluginHostConfig,
    ) -> Self {
        let eff_base = base_dir.or_else(|| sandbox_root.clone());
        Self {
            state: BoardState::new(),
            sandbox_root,
            base_dir: eff_base,
            plugin_config,
            plugin_host: None,
            undo_stack: VecDeque::new(),
            checkpoints: Vec::new(),
            auto_seq: 0,
            cp_seq: 0,
            state_rev: 0,
            eval_turns: 0,
            last_metrics: None,
            exported_revs: Vec::new(),
            trace: None,
        }
    }

    pub fn enable_trace(&mut self) {
        if self.trace.is_none() {
            self.trace = Some(TraceRecorder::new());
        }
    }

    pub fn enable_trace_with_limits(&mut self, max_events: usize, max_bytes: usize) {
        self.trace = Some(TraceRecorder::with_limits(max_events, max_bytes));
    }

    pub fn drain_trace_jsonl(&mut self) -> Option<String> {
        self.trace.as_mut().map(TraceRecorder::drain_jsonl)
    }

    pub fn trace_jsonl(&self) -> Option<String> {
        self.trace.as_ref().map(TraceRecorder::to_jsonl)
    }

    pub fn trace_json_array(&self) -> Option<String> {
        self.trace
            .as_ref()
            .map(TraceRecorder::to_json_array_string)
    }

    #[cfg(feature = "native")]
    #[inline(never)]
    fn ensure_plugin_host(&mut self) -> Result<Option<Arc<StdioPluginHost>>, CoreError> {
        if self.plugin_config.allow_plugins.is_empty() {
            self.plugin_host = None;
            return Ok(None);
        }
        let ws = self
            .sandbox_root
            .clone()
            .or_else(|| self.base_dir.clone());
        if let Some((cached_ws, host)) = &self.plugin_host {
            if cached_ws == &ws && host.config() == &self.plugin_config {
                host.validate_allowed_plugins()?;
                return Ok(Some(Arc::clone(host)));
            }
        }
        let host = Arc::new(StdioPluginHost::new(
            self.plugin_config.clone(),
            ws.as_deref(),
        ));
        host.validate_allowed_plugins()?;
        self.plugin_host = Some((ws, Arc::clone(&host)));
        Ok(Some(host))
    }

    #[cfg(feature = "native")]
    fn make_module_loader(&self) -> SandboxModuleLoader {
        let base = self.base_dir.clone().or_else(|| self.sandbox_root.clone());
        SandboxModuleLoader::new(base, self.plugin_config.module_dirs.clone())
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

    fn record_export_rev(&mut self, key: String, rev: u64) {
        match self.exported_revs.binary_search_by(|(k, _)| k.cmp(&key)) {
            Ok(i) => self.exported_revs[i].1 = rev,
            Err(i) => self.exported_revs.insert(i, (key, rev)),
        }
    }

    pub fn stale_exports(&self) -> Vec<String> {
        self.exported_revs
            .iter()
            .filter(|(_, rev)| *rev < self.state_rev)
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
        self.eval_targets_with_rules(src, None, strict, targets, view)
    }

    fn finish_eval_trace(
        trace_opt: &mut Option<TraceRecorder>,
        t0_ms: u64,
        state: &BoardState,
        res: &Result<SessionEvalResult, CoreError>,
    ) {
        if let Some(ref mut tr) = trace_opt {
            match res {
                Ok(eval_res) => {
                    tr.sync_final_state(state);
                    tr.emit_check(&eval_res.report);
                    tr.emit_end(eval_res.status == EvalStatus::Ok, None, t0_ms, state);
                }
                Err(err) => {
                    tr.sync_final_state(state);
                    tr.emit_end(false, Some(&err.msg), t0_ms, state);
                }
            }
        }
    }

    pub fn eval_targets_with_rules(
        &mut self,
        src: &str,
        rules_preset: Option<&str>,
        strict: bool,
        targets: &[ExportTarget],
        view: RenderView,
    ) -> Result<SessionEvalResult, CoreError> {
        let mut trace_opt = self.trace.take();
        let t0 = trace_now();
        if let Some(ref mut tr) = trace_opt {
            tr.emit_begin(src);
        }
        let res = self.eval_targets_with_rules_inner(
            src,
            rules_preset,
            strict,
            targets,
            view,
            trace_opt.as_mut(),
        );
        Self::finish_eval_trace(&mut trace_opt, trace_elapsed_ms(t0), &self.state, &res);
        self.trace = trace_opt;
        res
    }

    fn eval_targets_with_rules_inner(
        &mut self,
        src: &str,
        rules_preset: Option<&str>,
        strict: bool,
        targets: &[ExportTarget],
        view: RenderView,
        trace: Option<&mut TraceRecorder>,
    ) -> Result<SessionEvalResult, CoreError> {
        let forced_rules = match rules_preset {
            Some(preset) => Some(Arc::new(tracera_core::DesignRules::from_preset(preset)?)),
            None => None,
        };
        let trimmed = src.strip_prefix('\u{FEFF}').unwrap_or(src).trim();
        if trimmed.starts_with("(kicad_pcb") {
            return self.eval_kicad_with_dru_inner(
                trimmed,
                None,
                None,
                rules_preset,
                strict,
                targets,
                view,
                trace,
            );
        }
        if trimmed.starts_with("(kicad_sch") {
            return self.eval_kicad_sch_inner(trimmed, strict, targets, view, trace);
        }
        #[cfg(feature = "native")]
        if let Some(path_str) = parse_import_kicad_sch_file_call(trimmed) {
            let safe = resolve_safe_input_file(
                &path_str,
                self.sandbox_root.as_deref(),
                &["kicad_sch"],
            )?;
            let ksrc = read_bounded_utf8_file(&safe, MAX_KICAD_INPUT_BYTES)
                .map_err(|e| CoreError::fmt(format_args!("failed to read {}: {}", path_str, e.msg)))?;
            return self.eval_kicad_sch_inner(&ksrc, strict, targets, view, trace);
        }
        #[cfg(feature = "native")]
        if let Some(path_str) = parse_import_kicad_file_call(trimmed) {
            let safe = resolve_safe_input_file(
                &path_str,
                self.sandbox_root.as_deref(),
                &["kicad_pcb"],
            )?;
            let ksrc = read_bounded_utf8_file(&safe, MAX_KICAD_INPUT_BYTES)
                .map_err(|e| CoreError::fmt(format_args!("failed to read {}: {}", path_str, e.msg)))?;
            let read_optional_sibling =
                |sibling: PathBuf, ext: &str| -> Result<Option<String>, CoreError> {
                    if std::fs::symlink_metadata(&sibling).is_err() {
                        return Ok(None);
                    }
                    let sib_str = sibling
                        .to_str()
                        .ok_or_else(|| CoreError::from_str("non-UTF-8 sibling file path"))?;
                    let safe_sib =
                        resolve_safe_input_file(sib_str, self.sandbox_root.as_deref(), &[ext])?;
                    let content = read_bounded_utf8_file(&safe_sib, MAX_KICAD_INPUT_BYTES)?;
                    Ok(Some(content))
                };
            let pro_src = read_optional_sibling(safe.with_extension("kicad_pro"), "kicad_pro")?;
            let dru_src = read_optional_sibling(safe.with_extension("kicad_dru"), "kicad_dru")?;
            return self.eval_kicad_with_dru_inner(
                &ksrc,
                pro_src.as_deref(),
                dru_src.as_deref(),
                rules_preset,
                strict,
                targets,
                view,
                trace,
            );
        }

        let prev = self.state.clone();
        let mut candidate = self.state.clone();
        #[cfg(feature = "native")]
        let host = self.ensure_plugin_host()?;
        #[cfg(feature = "native")]
        let mut hooks = EngineHooks::new(
            Some(self.make_module_loader()),
            host.as_deref(),
            forced_rules.clone().unwrap_or_else(|| candidate.rules.clone()),
            self.sandbox_root.as_deref(),
            self.base_dir.as_deref(),
            trace,
        );
        #[cfg(not(feature = "native"))]
        let mut hooks = EngineHooks::new_wasm(trace);

        let mut outcome =
            eval_script_with_forced_rules(&mut candidate, src, &mut hooks, forced_rules.clone())?;
        if let Some(fr) = forced_rules {
            if candidate.rules.name != fr.name {
                outcome.notes.push(format!(
                    "--rules override: verifying with '{}' (script specified '{}')",
                    fr.name, candidate.rules.name
                ));
            }
            candidate.rules = fr;
        }
        let mut report = hooks.verify(&mut candidate)?;
        if strict {
            tracera_drc::promote_strict_circuit_errors(&candidate, &mut report);
        }
        self.commit_and_export(prev, candidate, outcome, report, strict, targets, view)
    }

    /// Load a KiCad 6/7/8/9/10 `.kicad_pcb` S-expression directly into `Session` as a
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

    /// Load a KiCad 6/7/8/9/10 `.kicad_pcb` with optional sibling `.kicad_pro` and `.kicad_dru` custom rules.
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
        let mut trace_opt = self.trace.take();
        let t0 = trace_now();
        if let Some(ref mut tr) = trace_opt {
            tr.emit_begin(kicad_src);
        }
        let res = self.eval_kicad_with_dru_inner(
            kicad_src,
            pro_src,
            dru_src,
            rules_preset,
            strict,
            targets,
            view,
            trace_opt.as_mut(),
        );
        Self::finish_eval_trace(&mut trace_opt, trace_elapsed_ms(t0), &self.state, &res);
        self.trace = trace_opt;
        res
    }

    #[allow(clippy::too_many_arguments)]
    fn eval_kicad_with_dru_inner(
        &mut self,
        kicad_src: &str,
        pro_src: Option<&str>,
        dru_src: Option<&str>,
        rules_preset: Option<&str>,
        strict: bool,
        targets: &[ExportTarget],
        view: RenderView,
        trace: Option<&mut TraceRecorder>,
    ) -> Result<SessionEvalResult, CoreError> {
        let prev = self.state.clone();
        let explicit_rules = rules_preset.is_some();
        let base_rules = match rules_preset {
            Some(name) => tracera_core::DesignRules::from_preset(name)?,
            None => tracera_core::DesignRules::from_preset("jlcpcb_2l").unwrap(),
        };
        let kicad_src = kicad_src.strip_prefix('\u{FEFF}').unwrap_or(kicad_src).trim();
        let (mut candidate, parse_notes) =
            tracera_fp::parse_kicad_pcb_with_options(kicad_src, &base_rules, !explicit_rules)?;
        let mut notes = vec!["imported KiCad .kicad_pcb".to_string()];
        if pro_src.is_some() || dru_src.is_some() {
            let mut eff = candidate.rules.as_ref().clone();
            if let Some(pro) = pro_src {
                tracera_fp::try_apply_kicad_pro_rules(pro, &mut eff)?;
            }
            if let Some(dru) = dru_src {
                notes.extend(tracera_fp::try_apply_kicad_dru_rules(dru, &mut eff)?);
            }
            candidate.rules = Arc::new(eff);
        }
        notes.extend(parse_notes);
        #[cfg(feature = "native")]
        let host = self.ensure_plugin_host()?;
        #[cfg(feature = "native")]
        let mut hooks = EngineHooks::new(
            None,
            host.as_deref(),
            candidate.rules.clone(),
            self.sandbox_root.as_deref(),
            self.base_dir.as_deref(),
            trace,
        );
        #[cfg(not(feature = "native"))]
        let mut hooks = EngineHooks::new_wasm(trace);
        let mut report = hooks.verify(&mut candidate)?;
        if strict {
            tracera_drc::promote_strict_circuit_errors(&candidate, &mut report);
        }
        let outcome = EvalOutcome {
            moved: Vec::new(),
            notes,
            route_summary: None,
        };
        self.commit_and_export(prev, candidate, outcome, report, strict, targets, view)
    }

    /// Load a KiCad 6/7/8/9 `.kicad_sch` S-expression into `Session` (Phase-1 Circuit-Only
    /// when `state.outline` is `None`, or augmenting the existing board without altering `outline`).
    pub fn eval_kicad_sch(
        &mut self,
        sch_src: &str,
        strict: bool,
        targets: &[ExportTarget],
        view: RenderView,
    ) -> Result<SessionEvalResult, CoreError> {
        let mut trace_opt = self.trace.take();
        let t0 = trace_now();
        if let Some(ref mut tr) = trace_opt {
            tr.emit_begin(sch_src);
        }
        let res = self.eval_kicad_sch_inner(sch_src, strict, targets, view, trace_opt.as_mut());
        Self::finish_eval_trace(&mut trace_opt, trace_elapsed_ms(t0), &self.state, &res);
        self.trace = trace_opt;
        res
    }

    fn eval_kicad_sch_inner(
        &mut self,
        sch_src: &str,
        strict: bool,
        targets: &[ExportTarget],
        view: RenderView,
        trace: Option<&mut TraceRecorder>,
    ) -> Result<SessionEvalResult, CoreError> {
        let prev = self.state.clone();
        let mut candidate = self.state.clone();
        let sch_src = sch_src.strip_prefix('\u{FEFF}').unwrap_or(sch_src).trim();
        let summary = tracera_fp::import_kicad_sch(sch_src, &mut candidate)?;
        let mut notes = vec![format!(
            "imported KiCad .kicad_sch: {} part(s), {} net(s)",
            summary.components, summary.nets
        )];
        notes.extend(summary.notes);
        if candidate.outline.is_some() && (summary.components > 0 || summary.nets > 0) {
            candidate.pours_dirty = true;
        }
        #[cfg(feature = "native")]
        let host = self.ensure_plugin_host()?;
        #[cfg(feature = "native")]
        let mut hooks = EngineHooks::new(
            None,
            host.as_deref(),
            candidate.rules.clone(),
            self.sandbox_root.as_deref(),
            self.base_dir.as_deref(),
            trace,
        );
        #[cfg(not(feature = "native"))]
        let mut hooks = EngineHooks::new_wasm(trace);
        let mut report = hooks.verify(&mut candidate)?;
        if strict {
            tracera_drc::promote_strict_circuit_errors(&candidate, &mut report);
        }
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
                return Err(CoreError::from_str("file exports disabled without 'native' feature"));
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
        let undo_tag = if changed {
            self.push_undo(prev, prev_metrics)
        } else {
            self.undo_stack
                .back()
                .map(|(t, _, _)| t.clone())
                .unwrap_or_else(|| "none".to_string())
        };
        self.state = candidate;
        if changed {
            self.state_rev += 1;
        }
        self.eval_turns += 1;
        self.last_metrics = Some(cur_metrics);
        for k in norm_keys {
            self.record_export_rev(k, self.state_rev);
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
        if needs_pour_materialize(&self.state) {
            tracera_route::materialize_pours(&mut self.state)?;
        }
        Ok(())
    }

    pub fn verify(&mut self) -> Result<VerifyReport, CoreError> {
        self.ensure_materialized()?;
        #[cfg(feature = "native")]
        let mut rep = verify_board_with_panel(&self.state);
        #[cfg(not(feature = "native"))]
        let rep = verify_board_with_panel(&self.state);
        #[cfg(feature = "native")]
        {
            let host = self.ensure_plugin_host()?;
            merge_plugin_drc(&self.state, host.as_deref(), &mut rep)?;
        }
        Ok(rep)
    }

    /// Invoke an enabled `export` plugin for `format`, writing validated artifacts into `out_dir`.
    /// Fab-class formats (`ipc356`, `fab-drawing`, `assembly-drawing`) are gated when `strict && !report.is_clean()`.
    #[cfg(feature = "native")]
    #[inline(never)]
    pub fn export_plugin_format(
        &mut self,
        format: &str,
        out_dir: &Path,
        strict: bool,
    ) -> Result<ExportBatchResult, CoreError> {
        self.export_plugin_format_with_options(format, out_dir, strict, None)
    }

    #[cfg(feature = "native")]
    #[inline(never)]
    pub fn export_plugin_format_with_options(
        &mut self,
        format: &str,
        out_dir: &Path,
        strict: bool,
        options_json: Option<&str>,
    ) -> Result<ExportBatchResult, CoreError> {
        if self.state.outline.is_none() {
            return Err(CoreError::from_str("board(...) required for plugin export"));
        }
        let mut report = self.verify()?;
        if strict {
            tracera_drc::promote_strict_circuit_errors(&self.state, &mut report);
        }
        let is_fab_fmt = format.eq_ignore_ascii_case("ipc356")
            || format.eq_ignore_ascii_case("fab-drawing")
            || format.eq_ignore_ascii_case("assembly-drawing");
        if strict && is_fab_fmt && !report.is_clean() {
            return Ok(ExportBatchResult {
                wrote: Vec::new(),
                refused: vec![format!("{}:{}", format, out_dir.display())],
            });
        }
        let host = self.ensure_plugin_host()?.ok_or_else(|| {
            CoreError::fmt(format_args!(
                "no plugins enabled for export format '{}' (pass --plugin-dir & --allow-plugins)",
                format
            ))
        })?;
        let paths = host.run_export_plugin_with_options(
            &self.state,
            format,
            out_dir,
            self.sandbox_root.as_deref(),
            options_json,
        )?;
        let mut res = ExportBatchResult::default();
        for p in paths {
            let s = p.to_string_lossy().into_owned();
            let k = normalize_export_key(&s, &p, self.sandbox_root.as_deref());
            self.record_export_rev(k, self.state_rev);
            res.wrote.push(s);
        }
        Ok(res)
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
        let owned_rep;
        let report = match precomputed_report {
            Some(r) => {
                self.ensure_materialized()?;
                r
            }
            None => {
                let mut rep = self.verify()?;
                if strict {
                    tracera_drc::promote_strict_circuit_errors(&self.state, &mut rep);
                }
                owned_rep = rep;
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
            self.record_export_rev(k, self.state_rev);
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
            return Err(CoreError::fmt(format_args!(
                "export path count {} exceeds limit ({})",
                targets.len(),
                MAX_EXPORT_PATHS_PER_CALL
            )));
        }

        #[derive(Clone, Copy)]
        enum ResolvedExport {
            SchematicSvg,
            SchematicPng,
            KicadSch,
            Spice,
            BomCsv,
            CplCsv,
            BoardPng,
            BoardSvg,
            Gltf,
            GltfParts,
            Step,
            KicadPcb,
            KicadPro,
            GerberZip,
            Drill,
            GerberLayer,
        }

        // Pre-validate every output path, extension, and Phase-1 outline requirement before writing any file.
        let mut resolved: Vec<(&ExportTarget, PathBuf, String, String, ResolvedExport)> =
            Vec::with_capacity(targets.len());
        for t in targets {
            let safe = resolve_safe_output_path(&t.path, root_ref)?;
            let ext = safe
                .extension()
                .and_then(|e| e.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            let fname_lower = safe
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            let action = match t.kind {
                ExportKind::SchematicSvg => ResolvedExport::SchematicSvg,
                ExportKind::SchematicPng => ResolvedExport::SchematicPng,
                ExportKind::KicadSch => ResolvedExport::KicadSch,
                ExportKind::Spice => ResolvedExport::Spice,
                ExportKind::GltfParts => ResolvedExport::GltfParts,
                ExportKind::Bom => ResolvedExport::BomCsv,
                ExportKind::Cpl => ResolvedExport::CplCsv,
                ExportKind::Auto => {
                    // Check `.sch.svg` and `.sch.png` BEFORE generic `.svg` and `.png`!
                    if fname_lower.ends_with(".sch.svg") {
                        ResolvedExport::SchematicSvg
                    } else if fname_lower.ends_with(".sch.png") {
                        ResolvedExport::SchematicPng
                    } else {
                        match ext.as_str() {
                            "svg" => {
                                if view == RenderView::Schematic {
                                    ResolvedExport::SchematicSvg
                                } else {
                                    ResolvedExport::BoardSvg
                                }
                            }
                            "png" => {
                                if view == RenderView::Schematic {
                                    ResolvedExport::SchematicPng
                                } else {
                                    ResolvedExport::BoardPng
                                }
                            }
                            "kicad_sch" => ResolvedExport::KicadSch,
                            "cir" => ResolvedExport::Spice,
                            "gltf" => ResolvedExport::Gltf,
                            "step" | "stp" => ResolvedExport::Step,
                            "kicad_pcb" => ResolvedExport::KicadPcb,
                            "kicad_pro" => ResolvedExport::KicadPro,
                            "zip" => ResolvedExport::GerberZip,
                            "csv" => {
                                if fname_lower.contains("cpl")
                                    || fname_lower.contains("pos")
                                    || fname_lower.contains("pnp")
                                    || fname_lower.contains("pick")
                                    || fname_lower.contains("place")
                                {
                                    ResolvedExport::CplCsv
                                } else {
                                    ResolvedExport::BomCsv
                                }
                            }
                            "cpl" => ResolvedExport::CplCsv,
                            "drl" => ResolvedExport::Drill,
                            "gtl" | "gbl" | "g1l" | "g2l" | "g3l" | "g4l" | "g5l" | "g6l"
                            | "gts" | "gbs" | "gtp" | "gbp" | "gto" | "gbo" | "gko" => {
                                ResolvedExport::GerberLayer
                            }
                            _ => {
                                return Err(CoreError::fmt(format_args!(
                                    "unsupported export target '{}'",
                                    t.path
                                )));
                            }
                        }
                    }
                }
            };
            let requires_board = !matches!(
                action,
                ResolvedExport::SchematicSvg
                    | ResolvedExport::SchematicPng
                    | ResolvedExport::KicadSch
                    | ResolvedExport::Spice
                    | ResolvedExport::BomCsv
            );
            if state.outline.is_none() && requires_board {
                return Err(CoreError::from_str("board(...) required for PCB export"));
            }
            resolved.push((t, safe, ext, fname_lower, action));
        }

        let mut res = ExportBatchResult::default();
        let mut norm_keys = Vec::new();
        let mut expanded_panel_cache: Option<BoardState> = None;
        for (target, safe, ext, fname_lower, action) in resolved {
            let raw = &target.path;
            // Schematic exports (.sch.png, .sch.svg, .kicad_sch, .cir, view="schematic")
            // are NEVER gated by strict=true. bom.csv works in Phase-1 (outline.is_none()),
            // and retains existing Phase-2 strict gating when outline.is_some().
            let is_fab = match action {
                ResolvedExport::SchematicSvg
                | ResolvedExport::SchematicPng
                | ResolvedExport::KicadSch
                | ResolvedExport::Spice
                | ResolvedExport::BoardPng
                | ResolvedExport::BoardSvg
                | ResolvedExport::Gltf
                | ResolvedExport::GltfParts
                | ResolvedExport::Step
                | ResolvedExport::KicadPcb
                | ResolvedExport::KicadPro => false,
                ResolvedExport::BomCsv => state.outline.is_some(),
                ResolvedExport::CplCsv
                | ResolvedExport::GerberZip
                | ResolvedExport::Drill
                | ResolvedExport::GerberLayer => true,
            };
            if strict && is_fab && !report.is_clean() {
                res.refused.push(raw.clone());
                continue;
            }
            let stem = safe
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("board");

            let uses_panel = state.panel.is_some()
                && !matches!(
                    action,
                    ResolvedExport::SchematicSvg
                        | ResolvedExport::SchematicPng
                        | ResolvedExport::KicadSch
                        | ResolvedExport::Spice
                )
                && !(matches!(action, ResolvedExport::BomCsv) && state.outline.is_none());
            let export_state: &BoardState = if uses_panel {
                if expanded_panel_cache.is_none() {
                    expanded_panel_cache = Some(expand_panel_for_fab(state)?);
                }
                expanded_panel_cache.as_ref().unwrap()
            } else {
                state
            };

            match action {
                ResolvedExport::SchematicSvg => {
                    let svg = render_schematic_svg(state, Some(report))?;
                    write_atomic(&safe, svg.as_bytes())?;
                }
                ResolvedExport::SchematicPng => {
                    let bytes = render_schematic_png(state, Some(report))?;
                    write_atomic(&safe, &bytes)?;
                }
                ResolvedExport::KicadSch => {
                    let sch = export_kicad_sch(state)?;
                    write_atomic(&safe, sch.as_bytes())?;
                }
                ResolvedExport::Spice => {
                    let cir = export_spice(state)?;
                    write_atomic(&safe, cir.as_bytes())?;
                }
                ResolvedExport::BoardPng => {
                    let bytes = render_png(export_state, Some(report), view)?;
                    write_atomic(&safe, &bytes)?;
                }
                ResolvedExport::BoardSvg => {
                    let svg = render_svg_view(export_state, Some(report), view)?;
                    write_atomic(&safe, svg.as_bytes())?;
                }
                ResolvedExport::Gltf => {
                    let gltf = export_gltf(export_state)?;
                    write_atomic(&safe, gltf.as_bytes())?;
                }
                ResolvedExport::GltfParts => {
                    let gltf = export_gltf_parts(export_state)?;
                    write_atomic(&safe, gltf.as_bytes())?;
                }
                ResolvedExport::Step => {
                    let step = export_step(export_state)?;
                    write_atomic(&safe, step.as_bytes())?;
                }
                ResolvedExport::KicadPcb => {
                    let pcb = export_kicad_pcb(export_state)?;
                    write_atomic(&safe, pcb.as_bytes())?;
                    // Sandbox-checked matching .kicad_pro beside it
                    let pro_raw = Path::new(raw).with_extension("kicad_pro");
                    if let Some(pro_str) = pro_raw.to_str() {
                        if let Ok(pro_safe) = resolve_safe_output_path(pro_str, root_ref) {
                            let pro = export_kicad_pro(export_state);
                            if write_atomic(&pro_safe, pro.as_bytes()).is_ok() {
                                norm_keys.push(normalize_export_key(pro_str, &pro_safe, root_ref));
                            }
                        }
                    }
                }
                ResolvedExport::KicadPro => {
                    let pro = export_kicad_pro(export_state);
                    write_atomic(&safe, pro.as_bytes())?;
                }
                ResolvedExport::GerberZip => {
                    let zip_bytes = export_gerber_zip(export_state, stem)?;
                    write_atomic(&safe, &zip_bytes)?;
                }
                ResolvedExport::BomCsv => {
                    let csv = export_bom_csv(export_state)?;
                    write_atomic(&safe, csv.as_bytes())?;
                }
                ResolvedExport::CplCsv => {
                    let csv = export_cpl_csv(export_state)?;
                    write_atomic(&safe, csv.as_bytes())?;
                }
                ResolvedExport::Drill => {
                    let drl = if fname_lower.contains("npth") {
                        export_excellon_npth(export_state)?
                    } else if let Some(span_suffix) = extract_span_drl_suffix(&fname_lower) {
                        let spans = export_excellon_span_files(export_state, stem)?;
                        spans
                            .into_iter()
                            .find(|(n, _)| n.to_ascii_lowercase().ends_with(&span_suffix))
                            .map(|(_, c)| c)
                            .ok_or_else(|| {
                                CoreError::fmt(format_args!(
                                    "Drill span '{}' is not present on this {}L board",
                                    raw,
                                    export_state.layer_count()
                                ))
                            })?
                    } else {
                        export_excellon_pth(export_state)?
                    };
                    write_atomic(&safe, drl.as_bytes())?;
                }
                ResolvedExport::GerberLayer => {
                    let set = export_gerber_set(export_state, stem)?;
                    let want_suffix = format!(".{}", ext.to_ascii_uppercase());
                    let (_, content) = set
                        .into_iter()
                        .find(|(name, _)| name.to_ascii_uppercase().ends_with(&want_suffix))
                        .ok_or_else(|| {
                            CoreError::fmt(format_args!(
                                "Gerber layer '.{}' is not available on this {}L board",
                                ext,
                                export_state.layer_count()
                            ))
                        })?;
                    write_atomic(&safe, content.as_bytes())?;
                }
            }
            norm_keys.push(normalize_export_key(raw, &safe, root_ref));
            res.wrote.push(raw.clone());
        }
        Ok((res, norm_keys))
    }

    pub fn tx(&mut self, action: &str, tag: Option<&str>) -> Result<String, CoreError> {
        let mut trace_opt = self.trace.take();
        let t0 = trace_now();
        if let Some(ref mut tr) = trace_opt {
            let label = match tag {
                Some(t) => format!("tx:{}:{}", action, t),
                None => format!("tx:{}", action),
            };
            tr.emit_begin(&label);
        }
        let res = self.tx_inner(action, tag);
        if let Some(ref mut tr) = trace_opt {
            let ms = trace_elapsed_ms(t0);
            match &res {
                Ok(_) => {
                    tr.sync_final_state(&self.state);
                    tr.emit_end(true, None, ms, &self.state);
                }
                Err(err) => {
                    tr.emit_end(false, Some(&err.msg), ms, &self.state);
                }
            }
        }
        self.trace = trace_opt;
        res
    }

    fn tx_inner(&mut self, action: &str, tag: Option<&str>) -> Result<String, CoreError> {
        match action {
            "checkpoint" => {
                let name = match tag {
                    Some(t) => t.to_string(),
                    None => loop {
                        self.cp_seq += 1;
                        let candidate = format!("cp_{}", self.cp_seq);
                        if !self.checkpoints.iter().any(|(k, _)| k == &candidate) {
                            break candidate;
                        }
                    },
                };
                if let Some(entry) = self.checkpoints.iter_mut().find(|(k, _)| k == &name) {
                    entry.1 = (self.state.clone(), self.last_metrics);
                } else {
                    if self.checkpoints.len() >= MAX_CHECKPOINTS {
                        return Err(CoreError::fmt(format_args!(
                            "checkpoint limit ({}) reached",
                            MAX_CHECKPOINTS
                        )));
                    }
                    self.checkpoints
                        .push((name.clone(), (self.state.clone(), self.last_metrics)));
                }
                Ok(format!("checkpoint saved: {}", name))
            }
            "rollback" => {
                let name = tag.ok_or_else(|| CoreError::from_str("rollback requires tag"))?;
                let (snap_state, snap_metrics) = self
                    .checkpoints
                    .iter()
                    .find(|(k, _)| k == name)
                    .map(|(_, v)| v.clone())
                    .ok_or_else(|| CoreError::fmt(format_args!("unknown checkpoint '{}'", name)))?;
                let changed = !board_state_unchanged(&self.state, &snap_state);
                if changed {
                    let prev_state = self.state.clone();
                    let prev_metrics = self.last_metrics;
                    self.push_undo(prev_state, prev_metrics);
                    self.state = snap_state;
                    self.last_metrics = snap_metrics;
                    self.state_rev += 1;
                } else {
                    self.last_metrics = snap_metrics;
                }
                Ok(format!("rolled back to checkpoint: {}", name))
            }
            "undo" => {
                let (utag, prev, prev_metrics) = self
                    .undo_stack
                    .pop_back()
                    .ok_or_else(|| CoreError::from_str("undo stack is empty"))?;
                let changed = !board_state_unchanged(&prev, &self.state);
                self.state = prev;
                self.last_metrics = prev_metrics;
                if changed {
                    self.state_rev += 1;
                }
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
            other => Err(CoreError::fmt(format_args!(
                "unknown tx action '{}' (expected checkpoint|rollback|undo|reset)",
                other
            ))),
        }
    }

    pub fn format_eval_summary(&self, res: &SessionEvalResult, critique: bool) -> String {
        let mut s = if res.report.mode == VerifyMode::Circuit {
            let status_head = match res.status {
                EvalStatus::Ok => "CIRCUIT_OK".to_string(),
                EvalStatus::FailVerify => format!("FAIL_VERIFY (tx_undo={})", res.undo_tag),
            };
            format!(
                "{} | parts={} nets={} | ERC={} LINT={}",
                status_head,
                self.state.components.len(),
                self.state.nets.len(),
                res.report.erc_count(),
                res.report.lint_warnings.len(),
            )
        } else {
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
            let warn_tag = if res.report.lint_warnings.is_empty() {
                String::new()
            } else {
                format!(" WARN={}", res.report.lint_warnings.len())
            };
            format!(
                "{} | {}x{}mm ({}L {}) | parts={} nets={} | ERC={} DRC={} UNROUTED={}{} | tracks={}mm vias={}",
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
                warn_tag,
                fmt_nm_mm(self.state.total_track_length_nm(), 1),
                self.state.all_vias().len(),
            )
        };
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
            const MAX_NOTES: usize = 5;
            let notes: Vec<&str> = res
                .outcome
                .notes
                .iter()
                .take(MAX_NOTES)
                .map(|x| x.as_str())
                .collect();
            let extra = if res.outcome.notes.len() > MAX_NOTES {
                format!(" (+{} more)", res.outcome.notes.len() - MAX_NOTES)
            } else {
                String::new()
            };
            s.push_str(&format!(" | notes: {}{}", notes.join("; "), extra));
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
            const MAX_TOP_ERRS: usize = 5;
            let total_errs = res.report.erc_errors.len() + res.report.drc_errors.len();
            let mut top = Vec::new();
            for v in res
                .report
                .erc_errors
                .iter()
                .chain(res.report.drc_errors.iter())
                .take(MAX_TOP_ERRS)
            {
                let loc = v
                    .pos
                    .map(|p| format!(" @ {},{}", fmt_nm_mm(p.x, 1), fmt_nm_mm(p.y, 1)))
                    .unwrap_or_default();
                top.push(format!("{}{}", v.message, loc));
            }
            if total_errs > MAX_TOP_ERRS {
                top.push(format!("(+{} more errors)", total_errs - MAX_TOP_ERRS));
            }
            for aw in res.report.airwires.iter().take(2) {
                let la = nearest_pad_tag(&self.state, &aw.net, aw.a);
                let lb = nearest_pad_tag(&self.state, &aw.net, aw.b);
                top.push(format!(
                    "UNROUTED({}) {}->{} ({},{})->({},{})",
                    aw.net,
                    la,
                    lb,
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
        if !res.report.lint_warnings.is_empty() {
            let mut sorted: Vec<&tracera_core::DrcViolation> =
                res.report.lint_warnings.iter().collect();
            sorted.sort_by(|a, b| {
                tracera_drc::warning_priority(a.kind)
                    .cmp(&tracera_drc::warning_priority(b.kind))
                    .then_with(|| a.kind.cmp(&b.kind))
                    .then_with(|| a.message.cmp(&b.message))
            });
            if critique {
                const MAX_WARN_SHOW: usize = 5;
                let total = sorted.len();
                let warns: Vec<&str> = sorted
                    .iter()
                    .take(MAX_WARN_SHOW)
                    .map(|w| w.message.as_str())
                    .collect();
                let extra = if total > MAX_WARN_SHOW {
                    format!(" (+{} more)", total - MAX_WARN_SHOW)
                } else {
                    String::new()
                };
                s.push_str(&format!(
                    " | warnings({}): {}{}",
                    total,
                    warns.join("; "),
                    extra
                ));
            } else {
                let high_prio: Vec<&tracera_core::DrcViolation> = sorted
                    .into_iter()
                    .filter(|w| tracera_drc::warning_priority(w.kind) <= 1)
                    .collect();
                if !high_prio.is_empty() {
                    const MAX_INLINE_WARN: usize = 2;
                    let total_hi = high_prio.len();
                    let warns: Vec<&str> = high_prio
                        .iter()
                        .take(MAX_INLINE_WARN)
                        .map(|w| w.message.as_str())
                        .collect();
                    let extra = if total_hi > MAX_INLINE_WARN {
                        format!(" (+{} more)", total_hi - MAX_INLINE_WARN)
                    } else {
                        String::new()
                    };
                    s.push_str(&format!(" | warn: {}{}", warns.join("; "), extra));
                }
            }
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
            m.insert("severity".into(), Json::Str(v.severity.as_str().into()));
            m.insert("kind".into(), Json::Str(v.kind.as_str().into()));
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
            if let Some(r) = &v.refdes {
                m.insert("refdes".into(), Json::Str(r.clone()));
            }
            if let Some(pid) = &v.pad_id {
                m.insert("pad_id".into(), Json::Str(pid.clone()));
            }
            if let Some(n) = &v.net {
                m.insert("net".into(), Json::Str(n.clone()));
            }
            if let Some(pc) = &v.plugin_code {
                m.insert("plugin_code".into(), Json::Str(pc.clone()));
            }
            Json::Obj(m)
        };
        let (layers, stackup_str) = if self.state.outline.is_some() {
            (
                self.state.layer_count() as i64,
                self.state.stackup().as_str(),
            )
        } else {
            (0, "none")
        };
        let mut root = BTreeMap::new();
        root.insert("mode".into(), Json::Str(rep.mode.as_str().into()));
        root.insert("clean".into(), Json::Bool(rep.is_clean()));
        root.insert("width_mm".into(), Json::Str(fmt_nm_mm(bb.width(), 2)));
        root.insert("height_mm".into(), Json::Str(fmt_nm_mm(bb.height(), 2)));
        root.insert("layers".into(), Json::Int(layers));
        root.insert("stackup".into(), Json::Str(stackup_str.into()));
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
                .ok_or_else(|| CoreError::fmt(format_args!("unknown component '{}'", p_name)))?;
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
                .ok_or_else(|| CoreError::fmt(format_args!("unknown net '{}'", n_name)))?;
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
            let (comps, unrouted) = if self.state.outline.is_some() {
                let (c, aws) = tracera_drc::net_connected_components(&self.state, n_name);
                (c, aws.len())
            } else {
                (0, 0)
            };
            return Ok(format!(
                "net {} | pads={} | length={}mm | vias={} | components={} unrouted={}",
                n.name,
                n.pads.len(),
                fmt_nm_mm(len, 2),
                vias,
                comps,
                unrouted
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
                        let unrouted = if self.state.outline.is_some() {
                            let (_, aws) =
                                tracera_drc::net_connected_components(&self.state, &n.name);
                            aws.len()
                        } else {
                            0
                        };
                        out.push_str(&format!(
                            "{} {} {} {}\n",
                            n.name,
                            n.pads.len(),
                            fmt_nm_mm(len, 2),
                            unrouted
                        ));
                    }
                    return Ok(out);
                }
                other => {
                    return Err(CoreError::fmt(format_args!(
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
                out.push_str(&format!("[{}] {}{}\n", v.severity.as_str(), v.message, loc));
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

        let mut out = if self.state.outline.is_none() {
            format!(
                "mode=circuit layers=0 stackup=none parts={} nets={} | ERC={} LINT={}",
                self.state.components.len(),
                self.state.nets.len(),
                rep.erc_count(),
                rep.lint_warnings.len()
            )
        } else {
            let bb = self
                .state
                .outline
                .as_ref()
                .map(|o| o.bbox())
                .unwrap_or_default();
            format!(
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
            )
        };
        let stale = self.stale_exports();
        if !stale.is_empty() {
            out.push_str(&format!(" | sync: stale({})", stale.join(", ")));
        }
        Ok(out)
    }
}

fn arc_eq<T: PartialEq>(a: &Arc<T>, b: &Arc<T>) -> bool {
    Arc::ptr_eq(a, b) || a.as_ref() == b.as_ref()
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

/// Recognize `<fn_name>("path")` (with optional trailing `;` and `#` comment)
/// in MCP `eval` calls, decoding standard `\\` and `\"` escapes and rejecting control characters.
#[cfg(feature = "native")]
fn parse_single_str_file_call(trimmed: &str, fn_name: &str) -> Option<String> {
    let rest = trimmed.strip_prefix(fn_name)?.trim_start();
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

/// Recognize `import_kicad_file("path/to/board.kicad_pcb")` in MCP `eval` calls.
#[cfg(feature = "native")]
fn parse_import_kicad_file_call(trimmed: &str) -> Option<String> {
    parse_single_str_file_call(trimmed, "import_kicad_file")
}

/// Recognize per-span drill suffixes like `-l1_l2.drl` (lowercase filename).
#[cfg(feature = "native")]
fn extract_span_drl_suffix(fname_lower: &str) -> Option<String> {
    let stem = fname_lower.strip_suffix(".drl")?;
    let idx = stem.rfind("-l")?;
    let tail = &stem[idx + 2..];
    let (a, b) = tail.split_once("_l")?;
    if !a.is_empty()
        && !b.is_empty()
        && a.bytes().all(|c| c.is_ascii_digit())
        && b.bytes().all(|c| c.is_ascii_digit())
    {
        Some(format!("-l{}_l{}.drl", a, b))
    } else {
        None
    }
}

/// Recognize `import_kicad_sch_file("path/to/sheet.kicad_sch")` in MCP `eval` calls.
#[cfg(feature = "native")]
fn parse_import_kicad_sch_file_call(trimmed: &str) -> Option<String> {
    parse_single_str_file_call(trimmed, "import_kicad_sch_file")
}

#[inline(never)]
fn nearest_pad_tag(state: &BoardState, net_name: &str, pt: tracera_core::Pt) -> String {
    let Some(net) = state.nets.get(net_name) else {
        return "?".into();
    };
    let mut best_d2: i128 = i128::MAX;
    let mut best = String::new();
    for pr in &net.pads {
        if let Some((_, _, p)) = state.resolve_pad(pr) {
            let dx = (p.x - pt.x) as i128;
            let dy = (p.y - pt.y) as i128;
            let d2 = dx * dx + dy * dy;
            if d2 < best_d2 {
                best_d2 = d2;
                best.clear();
                best.push_str(&pr.refdes);
                best.push('.');
                best.push_str(&pr.pad_id);
            }
        }
    }
    if best.is_empty() {
        "?".into()
    } else {
        best
    }
}

pub fn core_spec_text() -> &'static str {
    r#"# Tracera-Pipe Core (<750 tok, 2L-8L PCB+Sch, mm, origin=bottom-left)
# Topics: --topic workflow|footprints|routing|plugins|schematic|rules|assembly
board(w,h,rules="jlcpcb_2l".."jlcpcb_8l",layers=2|4|6|8,stackup="7628"|"3313",thickness=1.6,copper_oz=1)
board_poly([(x,y),...],rules=,layers=) # polygon/X-frame outline
  |corner_radius(r)|mount_holes(dia=2.2,head_dia=4.5,inset=2.8,corners=[])|cutout(w,h,at=(x,y))|teardrops()
Parts: res|cap|ind|led|diode("0402".."2512"|"SOD-123"|"SMA"|"SMB",val) # led/diode:.A/.K cap:.P/.N
  sot23(3|5|6),sot223(),soic|ssop|tssop(n,pitch,body_w),lqfp(n),dpak(),bga(r,c,pitch),header(r,c,pitch=2.54),screw_terminal(n,pitch=5.08)
  qfn|dfn(n,pitch=0.5,body=3.0,epad=0),testpoint(dia),fiducial(at=(x,y)),hole(dia),part("pkg:..."|"lcsc:C...")
  custom_footprint(name,pads=[pad(id,at=(x,y),size=(w,h),shape="rect"|"roundrect"|"circle"|"oval",drill=0,hole="pth"|"npth")],body=(w,h))
Presets(no|pins): usb_c("16p_m12"),jst_sh(n),jst_ph(n),ch340c(),ams1117(),usblc6(),xtal_3225(),tact_switch()
Ops:|value(s)|lcsc(s)|mpn(s)|dnp()|lock()|side("top"|"bottom")|flip()|ref(n)|unused_nc()|model3d(p) # non-pwr NC
  |pins(1="3V3",epad="GND")|nc([...])|thermal_vias(grid=(3,3),drill=0.3,net="GND")
  |at(x,y)|at("center")|rot(deg)|edge("north"|"south"|"east"|"west",inset=0,offset=0) # offset=edge center
  |near(U1.VDD,gap=0.8,side="west")|beside(R1,gap=0.8,dir="north")|align("x"|"y",to=U1)
Nets: net("3V3",[J1["3V3"],U1.VDD])|class(width=0.35,current=1.0,voltage=24)|power_source()
  net_add(n,[...]),net_remove(n,[...]),diff_pair(p,n,max_skew=2.0),cluster([U1,C1,L1])
Pours/Route(pour BEFORE autoroute; top|in1..in6|bottom; eval --strict):
  pour("GND",layer="bottom",clearance=0.25,thermal=true,rect=?),unpour(n,l)
  autoplace(),legalize(),autoroute(ripup=25,via_cost=8,grid=0.125,incremental=false,timeout_ms=15000),stitch_vias("GND",pitch=5.0)
  route(net,layer="top",width=0.35,pts=[U1.VDD,via(x,y,to="in2"),C1.1],lock=true)
  keepout(w,h,at=(x,y),components=false),unroute(n?),remove(R1),label(t,at=(x,y)),panelize(cols=2,rows=2)
Helpers: def f(x)=...,range(n),str(x),mil(x),ipc_width(a),ipc_clearance(v),imp_width(z,diff=false)
"#
}

pub fn try_topic_spec_text(topic: &str) -> Result<&'static str, CoreError> {
    match topic {
        "core" => Ok(core_spec_text()),
        "workflow" | "playbook" => Ok(
            "Senior-EE AI PCB Workflow Playbook:\n\
            1. NEVER guess IC pinouts: check built-in `pkg:` 80/20 catalog (`--topic footprints`) OR query `tracera-mcp-datasheets` (`resolve_part` -> `query_datasheet` -> `cache_for_tracera`) for verified pins, NC pins, and abs-max ratings before writing `pins(...)`.\n\
            2. Board outline & layers: use `board(w,h, ...)` for rectangles or `board_poly([(x,y),...], ...)` for non-rectangular / X-frame outlines (do NOT pipe `| corner_radius` onto `board_poly`). Default to compact 2L (`layers=2`, `copper_oz=2` for >=2A) for <60-part boards without BGA/impedance; use 4L/6L/8L for dense buses, BGA, or controlled impedance.\n\
            3. Functional 2-zone floorplan: co-locate high-current power + MOSFETs + power connectors in one zone (short thick traces) and MCU + USB-C + crystal + UART in a separate quiet zone. Put PCB antennas on a board edge with `keepout(w,h,at=(x,y), components=false)` (copper-only!).\n\
            4. Placement & pin gotchas: `edge(..., offset=0)` is measured from the EDGE CENTER (not x=0!). Place `100nF` decoupling <=5mm from every IC power pin, `Y1`+load caps <=10mm from MCU XTAL pins, `>=3` asymmetric fiducials >=3.85mm from edges, and `>=0805` MLCCs >=2mm from board edges. ALWAYS wire all power/GND pins explicitly (`unused_nc()` marks ONLY non-power signal pins as NC, never power/GND!).\n\
            5. Grounding & pours: declare `pour(\"GND\", layer=\"bottom\")` BEFORE `autoroute()` on 2L (solid bottom GND plane; 2L single-pour split pockets are auto-bridged on top). Add `| thermal_vias(grid=(3,3), drill=0.3, net=\"GND\")` on grounded EPADs.\n\
            6. Routing defaults & budget: defaults are `autoroute(ripup=25, via_cost=8, grid=0.125, timeout_ms=15000)`. Increasing `timeout_ms` or `ripup` proportionally scales A* search pop budgets. Use `grid=0.25` when large boards need speed; use `autoroute(incremental=true)` to finish partially routed boards while preserving already-connected pairs.\n\
            7. Verify physics & DFM: run `tracera lint --plugin-dir ./plugins --allow-plugins parts,spice` (unknown plugin names fail loudly). Fab outputs (.zip/.drl/Gerbers/.cpl/ipc356) are gated by default unless `--force-export` is passed; pass `--strict` to also exit non-zero on ERC/DRC/UNROUTED. Use `--rules <preset>` to enforce fab rules on `.kicad_pcb` or `.trc`.\n\
            8. Human-reviewable outputs: export `--schematic sch.png`, `--render preview.png`, `--export 3d-html:<dir>`, `--export ibom:<dir>`, `--export spice-report:<dir>`, and `--kicad board.kicad_pcb` (zones are emitted pre-filled for direct `kicad-cli pcb drc`).",
        ),
        "footprints" => Ok(
            "Footprints: res/cap/ind/led/diode (0402|0603|0805|1206|1210|2512|SOD-123|SMA|SMB; pads 1,2), sot23(3|5|6), sot223 (pads 1..4), dpak(), soic/ssop/tssop, lqfp(n, pitch=, body=), qfn(n, pitch=0.5, body=3.0, epad=0), dfn(n, pitch=0.5, body=3.0, epad=0) [epad omitted unless >0], bga(rows, cols, pitch=), header(rows, cols, pitch=2.54), screw_terminal(n, pitch=5.08), jst_ph(n) [max 2A], jst_sh(n) [max 1A — use screw_terminal() for >1A!], testpoint(dia), fiducial(), hole(dia).\n\
            Custom Footprints (LGA, FPC, sensors, non-standard packages): `custom_footprint(name, pads=[pad(id, at=(x,y), size=(w,h), shape=\"rect\"|\"roundrect\"|\"circle\"|\"oval\", rot=0, drill=0, hole=\"none\"|\"pth\"|\"npth\", slot=(w,h)?, mask=0?, thermal=true?, paste=true?)], body=(w,h)?)`.\n\
            - Example LGA-14 (0.5mm pitch): `U = custom_footprint(\"LGA-14\", pads=[pad(i+1, at=(-1.2, -1.5+i*0.5), size=(0.55,0.28)) for ...] + [...], body=(2.5,3.0))` (or list all pads explicitly) `| pins(1=\"SDO\", ...)`.\n\
            - Example FPC-24 (0.5mm pitch): `J = custom_footprint(\"FPC-24\", pads=[pad(1, at=(-5.75, 0), size=(0.3, 1.2)), ..., pad(\"M1\", at=(-6.8, -1.5), size=(1.2, 1.8))], body=(14.5, 4.5))`.\n\
            - Custom polygon outline: `board_poly([(0,0), (20,0), (20,8), (12,8), (12,20), (0,20)], rules=\"jlcpcb_2l\", layers=2)`.\n\
            Pre-aliased presets (DO NOT override with | pins(...)): usb_c(\"16p_m12\") [VBUS/GND/DP/DN/DM/CC1/CC2/SBU1/SBU2/SHIELD], ams1117() [GND=1, VOUT=2/4, VIN=3; MAX VIN=15V], dpak() [1=G/GATE, 2=D/DRAIN/TAB, 3=S/SOURCE], sot23(3) [1=G/GATE, 2=S/SOURCE, 3=D/DRAIN], usblc6() [IO1=1/6, GND=2, IO2=3/4, VBUS=5], xtal_3225() [X1=1, GND=2/4, X2=3], tact_switch() [SW1.A (1/2) & SW1.B (3/4) — tie B to GND!], ch340c() [C84681].\n\
            Plugin 80/20 verified IC catalog (--plugin-dir ./plugins --allow-plugins parts; ZERO pin guessing, pre-aliased + real voltage_rating_mv + EPAD):\n\
            - Wireless (castellated, allow_edge_overhang, 3.6V, silver 3D RF shield): pkg:esp32_s3_wroom_1, pkg:esp32_wroom_32e, pkg:esp32_c3_wroom_02, pkg:esp32_c3_mini_1, pkg:esp32_c6_wroom_1, pkg:esp32_s3_mini_1, pkg:rak3172\n\
            - Bare MCUs: pkg:rp2040 (QFN-56+EPAD), pkg:stm32f103c8t6 (LQFP-48), pkg:stm32f405rgt6 (LQFP-64), pkg:atmega328p (TQFP-32)\n\
            - Power / USB / Comms / LED / Motor: pkg:tps5430ddar (36V/3A buck), pkg:mp1584en (28V/3A buck), pkg:tp4056 (LiPo 1A), pkg:ap2112k_3v3 (600mA LDO), pkg:ch340n (SOIC-8 USB-UART), pkg:cp2102n (QFN-24), pkg:usblc6_2sc6, pkg:sn65hvd230 (3.3V CAN), pkg:ws2812b_5050, pkg:drv8833 (dual H-bridge), pkg:ina219 (I2C current)\n\
            - Extended packages: pkg:0201, pkg:smc, pkg:sod523, pkg:sot89, pkg:sot323, pkg:d2pak, pkg:to220, pkg:to92, pkg:dip:N, pkg:xtal_2pin, pkg:inductor_shielded, pkg:electrolytic_smd, pkg:electrolytic_radial, pkg:microsd, pkg:rj45, pkg:barrel_jack. Also part(\"lcsc:Cxxxx\") & part(\"basic:res:0603:10k\").\n\
            - Universal External MCU/Footprint Import (ANY KiCad/vendor chip — ESP32/STM32/RP2040/nRF52/sensors/connectors): `part(\"kicad:<Lib>:<Symbol>\")` (pairs `.kicad_sym` pin names/types/NC with real `.kicad_mod` geometry), `part(\"kicad_mod:<Lib>:<Footprint>\")`, or core DSL `kicad_mod_file(\"path/to/part.kicad_mod\")` (sandboxed, no plugin needed). Pre-fetch any of 14k+ official KiCad parts via `bun run plugins/tracera-plugin-parts/scripts/fetch-kicad.ts <Lib>:<Symbol>` or `tracera-mcp-datasheets` `cache_for_tracera(part_id=\"kicad:<Lib>:<Symbol>\")` (or point `$KICAD8_FOOTPRINT_DIR` / `$TRACERA_KICAD_FP_DIR` at local KiCad libraries).\n\
            IC pin sides (CCW from pin 1): QFN/LQFP 1..N/4=west, N/4+1..N/2=south, N/2+1..3N/4=east, 3N/4+1..N=north. BGA pads use JEDEC row letters + col numbers (A1..K10, skips I/O/Q/S/X/Z).\n\
            Rules: | thermal_vias(grid=(r,c), drill=0.3, net=\"GND\") works on ANY component with an 'epad' pad or \"EPAD\" pin alias. `| unused_nc()` marks ONLY non-power signal pins as NC (NEVER power/GND — wire all power/GND pins explicitly!). Attach external 3D models via | model3d(\"path.wrl|.stl|.obj|.step\").",
        ),
        "routing" => Ok(
            "2L/4L/6L/8L Plane-Preserving, Incremental & PathFinder Routing:\n\
            - Pours: Declare pours BEFORE autoroute() (2L: pour(\"GND\", layer=\"bottom\"); 4L: pour(\"GND\", layer=\"in1\") + pour(\"3V3\", layer=\"in2\")) so dedicated planes stay unbroken (1 full-board pour per layer; use disjoint rect=(x1,y1,x2,y2) split pours for HV/isolated domains). Single-layer 2L split-GND pockets are automatically healed with opposite-layer bridges. Exported KiCad `.kicad_pcb` zones include pre-filled `(filled_polygon ...)` copper for direct `kicad-cli pcb drc`.\n\
            - Defaults & Budget Scaling: Defaults are `autoroute(ripup=25, via_cost=8, grid=0.125, incremental=false, timeout_ms=15000)`. Passing larger `timeout_ms` or `ripup` proportionally scales per-pair and global A* pop budgets. Fine-pitch neckdown is strictly scoped to each net's OWN fine-pitch pads on the pad's layer (high-current power nets never silently neck down across the board!). Use `grid=0.25` when large boards need faster convergence.\n\
            - Incremental Rip-Up & Reroute: `autoroute(incremental=true)` seeds connectivity from existing copper (tracks/vias/pours) so already-connected pairs are preserved without redundant rerouting, selectively rips up blocking foreign nets only if needed, and rolls back unless strictly better with no DRC regression.\n\
            - Router Polish (automatic): single-ended `90° -> 45°` corner chamfering + acute-foldback elimination, multi-via parallel ampacity clusters on `current >= 1.5A` layer hops, via-pair ping-pong pruning, high-speed return-via stitching, BGA 45° dogbone + 6L/8L POFV escape, 2/3-pad coupled diff_pair + meandering, teardrops, and `stitch_vias(\"GND\", pitch=5.0)` across >=2 poured layers.\n\
            - Placement & Keepouts: `autoplace()` or `cluster([...])` + `legalize(optimize=true)` runs weighted-HPWL force/SA clustering + 90° rotation optimization while honoring `edge()`/`lock()`/`keepout()`. Use `keepout(w, h, at=(x,y), components=false)` for copper-only RF antenna keepouts so `legalize()` never pushes the wireless module off its own antenna. Manual HDI via (requires `stackup=\"3313\"` on 4L/6L/8L for 0.10 mm microvia aspect ratio): `board(..., stackup=\"3313\"); via(x, y, net=\"GND\", span=(\"top\",\"in1\"), kind=\"micro\"|\"blind\")`.",
        ),
        "assembly" => Ok(
            "JLCPCB PCBA: Use lcsc(\"C14663\") for LCSC codes (distinct from mpn()). Mark THT headers/debug parts dnp() to omit from bom.csv/cpl.csv. Override pick-and-place orientation/centroid with cpl_rot(deg) and cpl_offset(x, y). Place >=3 asymmetric fiducials >=3.85mm from board edges on fine-pitch PCBA. Keep >=0805 MLCCs >=2.0mm from board edges (flex-crack lint) and outward-mating connectors flush with board edges (`LintConnectorAccess`).",
        ),
        "rules" => Ok(
            "Fab Presets: jlcpcb_2l (0.15mm trace/space, 0.30/0.60mm via, 0.30mm edge), jlcpcb_2l_tight (0.127mm, 0.30/0.50mm via), pcbway_2l, oshpark_2l (0.152mm, 0.254/0.508mm via, 0.381mm edge). 4L Presets: jlcpcb_4l (JLC04161H-7628: 0.09/0.10mm trace/space, 0.20/0.45mm via, 50ohm=0.31mm, 90ohm diff=0.23/0.15mm) and jlcpcb_4l_3313 / stackup=\"3313\" (JLC04161H-3313: 50ohm=0.16mm, 90ohm diff=0.13/0.15mm). 6L/8L Presets: jlcpcb_6l (layers=6, pours/routes on top|in1|in2|in3|in4|bottom), jlcpcb_6l_2116, jlcpcb_8l (layers=8, in1..in6). copper_oz=2 bumps min trace/space to 0.20mm.\nIPC & Impedance Helpers: | class(current=2.0, temp_rise=10, voltage=48, coated=false) computes IPC-2152 width (oz^-0.65) and IPC-2221 clearance (Bare B2 default). Standalone: ipc_width(a, temp_rise=10, oz=1), ipc_clearance(v, coated=false), imp_width(z_ohm, diff=false).\nSenior-EE Lints (automatic in `tracera lint`): hard ERC for regulator/IC abs-max overvoltage, JST overcurrent, forward-biased shunt diodes & MOSFET D-S rail shorts; layout lints for `LintPlacementSpan` (high-current/USB/XTAL/SW span), `LintViaAmpacity`, `LintPowerNeckdown`, `LintHotLoopArea`, `LintNoiseCoupling` (3W noisy-vs-sensitive), `LintThermalAdequacy`, `LintReturnVia`, `LintConnectorAccess`, `LintMlccEdgeStress`.",
        ),
        "schematic" | "sch" => Ok(
            "Schematics & Optional Phase-1 Circuit-Only Mode (on-demand; direct 1-shot PCB stays default):\n\
            - Phase-1 Circuit-Only: Omit board(...) and placement ops (at/edge/near/beside) to design & verify a circuit before PCB layout. eval runs ERC + pre-layout circuit lints (returns CIRCUIT_OK | parts=N nets=M | ERC=0 LINT=K or FAIL_VERIFY). Add board(...) + placement + pour + autoroute() later when ready for PCB.\n\
            - DSL Ops: | rating(v=50, mw=250) (voltage/power derating), | group(\"power\") (schematic functional zone), | class(voltage=24, current=2.0) (persists rail voltage/current for derating & IPC-2152/2221).\n\
            - On-Demand Exports (never blocked by strict=true; work in Phase-1 & Phase-2 even when ERC>0): .sch.png (zero-GPU crisp PNG), .sch.svg (vector SVG), .kicad_sch (self-contained KiCad 8.0 schematic with PCB UUID parity), .cir (runnable SPICE3/ngspice netlist), bom.csv (works in Phase-1), or .png/.svg with view=\"schematic\"|\"sch\".\n\
            - Import: Pass raw (kicad_sch ...) directly to eval, call import_kicad_sch(src) in DSL, or import_kicad_sch_file(\"path.kicad_sch\") in MCP eval (sandboxed, 32 MiB cap).\n\
            - Pre-Layout Circuit Lints: power domain shorts, regulator VIN/VOUT bypass & abs-max overvoltage, forward-biased shunt diodes, MOSFET D-S rail shorts, JST overcurrent, USB-C CC short/5.1k pulldown, LED current-limit/polarity, I2C pull-ups, crystal load caps & shield GND, passive/explicit voltage derating, IC decoupling presence, and switch rail shorts.",
        ),
        "plugins" | "plugin" | "modules" => Ok(
            "Tracera 6 Official Plugins & MCPs (default-deny; opt-in via `--plugin-dir ./plugins --allow-plugins <csv>`):\n\
            1. `tracera-mcp-datasheets` (Standalone Context7-style Datasheet MCP: `bun run plugins/tracera-mcp-datasheets/src/index.ts`): zero-API-key LCSC/EasyEDA/KiCad symbol lookup + on-demand PDF BM25 RAG (`resolve_part`, `query_datasheet`, `cache_for_tracera` -> populates `$TRACERA_CACHE_DIR` for `part(\"lcsc:Cxxxx\")`, `part(\"kicad:<Lib>:<Symbol>\")`, and `part(\"kicad_mod:<Lib>:<Fp>\")`).\n\
            2. `parts` (`--allow-plugins parts`): 38 `pkg:` footprints incl. 21-part datasheet-verified 80/20 IC catalog (ESP32/RAK3172, RP2040/STM32/ATmega, TPS5430/MP1584/TP4056/AP2112K/CH340N/CP2102N/USBLC6/SN65HVD230/WS2812B/DRV8833/INA219), ~130 `basic:` JLCPCB parts, `lcsc:Cxxxx`, universal `kicad:<Lib>:<Symbol>` + `kicad_mod:<Lib>:<Fp>` + `kicad_sym:`.\n\
            3. `spice` (`--allow-plugins spice`, `--export spice-report:<dir>`): behavioral SPICE physics verifier (`ngspice -b` + built-in pure-TS MNA fallback) checking resistor/LED power stress, buck/LDO FB-divider regulation, reverse-polarity/`Vgs(max)`, and `.tran` RC/gate rise time; writes `spice_report.md`/`.json`/`.cir`.\n\
            4. `3d` (`--allow-plugins 3d`, `--export 3d-html|gltf-detailed|step-detailed:<dir>`): interactive WebGL2 3D viewer with Solo/Peel/Stack/Ghost Layer Inspector, exact Earcut pours, and real `.wrl`/`.stl`/`.obj`/`.step` vendor model import (`| model3d(...)` + `TRACERA_3D_MODEL_DIRS` / `KICAD8_3DMODEL_DIR`).\n\
            5. `manufacturing` (`--allow-plugins manufacturing`, `--export ibom|ipc356|fab-drawing|assembly-drawing:<dir>`): interactive HTML BOM (`board_ibom.html`), IPC-D-356A netlist, Fab/Assembly SVG drawings, industrial DFM checks.\n\
            6. `advanced` (`--allow-plugins advanced`, `--export specctra-dsn:<dir>`): `plugin(\"bga_fanout\", ref=\"U1\")`, `plugin(\"bus_match\", nets=[...], tol_mm=2.0)` (call AFTER `autoroute()`), `plugin(\"rf_via_fence\", net=\"RF\", gnd=\"GND\")`.\n\
            Tier 1 (.trc Modules, pass `--module-dir ./modules`): `use(\"std/usbc_5v\"|\"std/ldo_3v3\"|\"std/xtal_3225\"|\"std/i2c_pullups\"|\"std/can_bus\"|\"std/mosfet_lowside\")`, `import(\"rel.trc\")`.\n\
            CLI: `tracera plugin list|info|init|run|check`.",
        ),
        other => Err(CoreError::fmt(format_args!(
            "unknown spec topic '{}' (expected core|workflow|footprints|routing|assembly|rules|schematic|plugins)",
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

    #[cfg(feature = "native")]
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

    #[test]
    fn test_v14_core_spec_budget_and_schematic_topic() {
        assert!(
            core_spec_text().len() < 2200,
            "core_spec_text() exceeded 2200 B budget: {} B",
            core_spec_text().len()
        );
        let sch = try_topic_spec_text("schematic").unwrap();
        assert_eq!(sch, try_topic_spec_text("sch").unwrap());
        assert_eq!(sch, topic_spec_text("schematic"));
        assert!(sch.contains("rating("));
        assert!(sch.contains("group("));
        assert!(sch.contains(".sch.png"));
        assert!(sch.contains(".sch.svg"));
        assert!(sch.contains(".kicad_sch"));
        assert!(sch.contains(".cir"));
        assert!(sch.contains("import_kicad_sch_file"));
    }

    #[cfg(feature = "native")]
    #[test]
    fn test_v14_phase1_circuit_eval_inspect_exports_and_strict_semantics() {
        let dir = std::env::temp_dir().join(format!("tracera_v14_p1_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        let circuit = r#"
R1 = res("0603", "10k") | lcsc("C25804") | rating(v=50, mw=100) | group("power")
C1 = cap("0603", "100nF") | lcsc("C14663") | rating(v=25) | group("power")
net("3V3", [R1.1, C1.1]) | class(voltage=3.3, current=0.2) | power_source()
net("GND", [R1.2, C1.2])
"#;
        let mut s = Session::new(Some(dir.clone()));
        let res = s
            .eval(
                circuit,
                true,
                &[
                    "sheet.sch.svg".into(),
                    "sheet.sch.png".into(),
                    "sheet.kicad_sch".into(),
                    "sim.cir".into(),
                    "bom.csv".into(),
                ],
                RenderView::Both,
            )
            .unwrap();
        assert_eq!(res.status, EvalStatus::Ok);
        assert_eq!(res.report.mode, VerifyMode::Circuit);
        assert!(res.exports.refused.is_empty());
        assert_eq!(res.exports.wrote.len(), 5);

        let summary = s.format_eval_summary(&res, true);
        assert!(
            summary.starts_with("CIRCUIT_OK | parts=2 nets=2 | ERC=0 LINT="),
            "unexpected summary: {}",
            summary
        );

        // Verify exported file contents
        assert!(std::fs::read_to_string(dir.join("sheet.sch.svg"))
            .unwrap()
            .starts_with("<svg"));
        assert!(std::fs::read(dir.join("sheet.sch.png"))
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n"));
        assert!(std::fs::read_to_string(dir.join("sheet.kicad_sch"))
            .unwrap()
            .starts_with("(kicad_sch"));
        assert!(std::fs::read_to_string(dir.join("sim.cir"))
            .unwrap()
            .contains(".end"));
        assert!(std::fs::read_to_string(dir.join("bom.csv"))
            .unwrap()
            .contains("Designator"));

        // .svg / .png with RenderView::Schematic also dispatch to schematic renderers in Phase-1
        s.export_paths(
            &["alt.svg".into(), "alt.png".into()],
            RenderView::Schematic,
            true,
            None,
        )
        .unwrap();
        assert!(std::fs::read_to_string(dir.join("alt.svg"))
            .unwrap()
            .starts_with("<svg"));
        assert!(std::fs::read(dir.join("alt.png"))
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n"));

        // inspect_json & inspect text handle outline.is_none() gracefully
        let ij = s.inspect_json().unwrap();
        assert!(ij.contains("\"mode\":\"circuit\""), "ij={}", ij);
        assert!(ij.contains("\"layers\":0"), "ij={}", ij);
        assert!(ij.contains("\"stackup\":\"none\""), "ij={}", ij);
        assert!(ij.contains("\"unrouted_count\":0"), "ij={}", ij);
        let itext = s.inspect(None, None, None, false, None).unwrap();
        assert!(itext.contains("mode=circuit") && itext.contains("layers=0"), "itext={}", itext);
        let inets = s.inspect(Some("nets"), None, None, false, None).unwrap();
        assert!(inets.contains("3V3 2 0.00 0"), "inets={}", inets);
        let inet = s.inspect(None, None, Some("3V3"), false, None).unwrap();
        assert!(inet.contains("unrouted=0"), "inet={}", inet);

        // Physical PCB exports in Phase-1 MUST fail cleanly with "board(...) required for PCB export"
        for pcb_out in [
            "out.zip",
            "board.kicad_pcb",
            "board.kicad_pro",
            "cpl.csv",
            "board.drl",
            "board.gtl",
            "board.gltf",
            "board.step",
            "board.stp",
            "board.png",
            "board.svg",
        ] {
            let err = s
                .export_paths(&[pcb_out.to_string()], RenderView::Both, true, None)
                .unwrap_err();
            assert_eq!(
                err.msg, "board(...) required for PCB export",
                "expected Phase-1 PCB refusal for {}",
                pcb_out
            );
        }

        // Phase-1 circuit WITH ERC error: FAIL_VERIFY, yet schematic exports & bom.csv STILL succeed with strict=true!
        let bad_circuit = r#"
R1 = res("0603", "10k")
net("SINGLE", [R1.1])
"#;
        let mut s_err = Session::new(Some(dir.clone()));
        let r_err = s_err
            .eval(
                bad_circuit,
                true,
                &[
                    "err.sch.png".into(),
                    "err.sch.svg".into(),
                    "err.kicad_sch".into(),
                    "err.cir".into(),
                    "err_bom.csv".into(),
                ],
                RenderView::Both,
            )
            .unwrap();
        assert_eq!(r_err.status, EvalStatus::FailVerify);
        assert!(r_err.report.erc_count() > 0);
        assert!(r_err.exports.refused.is_empty());
        assert_eq!(r_err.exports.wrote.len(), 5);
        let err_summary = s_err.format_eval_summary(&r_err, true);
        assert!(
            err_summary.starts_with("FAIL_VERIFY (tx_undo="),
            "unexpected err summary: {}",
            err_summary
        );

        // Phase-2 unrouted board with strict=true: schematic exports succeed while bom.csv & out.zip are refused!
        let unrouted_p2 = r#"
board(20, 15)
R1 = res("0603", "10k") | at(6, 7.5)
R2 = res("0603", "10k") | at(14, 7.5)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
"#;
        let mut s_p2 = Session::new(Some(dir.clone()));
        let r_p2 = s_p2
            .eval(
                unrouted_p2,
                true,
                &[
                    "p2.sch.png".into(),
                    "p2.sch.svg".into(),
                    "p2.kicad_sch".into(),
                    "p2.cir".into(),
                    "p2_bom.csv".into(),
                    "p2.zip".into(),
                ],
                RenderView::Both,
            )
            .unwrap();
        assert_eq!(r_p2.status, EvalStatus::FailVerify);
        assert_eq!(
            r_p2.exports.wrote,
            vec![
                "p2.sch.png".to_string(),
                "p2.sch.svg".to_string(),
                "p2.kicad_sch".to_string(),
                "p2.cir".to_string(),
            ]
        );
        assert_eq!(
            r_p2.exports.refused,
            vec!["p2_bom.csv".to_string(), "p2.zip".to_string()]
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[cfg(feature = "native")]
    #[test]
    fn test_v14_raw_kicad_sch_and_sandboxed_import_kicad_sch_file() {
        assert_eq!(
            parse_import_kicad_sch_file_call(r#"import_kicad_sch_file("a.kicad_sch"); # note"#),
            Some("a.kicad_sch".to_string())
        );
        assert_eq!(
            parse_import_kicad_sch_file_call(r#"import_kicad_sch_file("dir\\a.kicad_sch")"#),
            Some(r"dir\a.kicad_sch".to_string())
        );
        assert_eq!(
            parse_import_kicad_sch_file_call("import_kicad_sch_file(\"bad\n.kicad_sch\")"),
            None
        );
        assert_eq!(
            parse_import_kicad_sch_file_call(r#"import_kicad_sch_file("a.kicad_sch"); board(10,10)"#),
            None
        );

        // Export a real .kicad_sch from MINI_2L and round-trip via raw eval AND import_kicad_sch_file!
        let mut s_src = Session::new(None);
        s_src.eval(MINI_2L, true, &[], RenderView::Both).unwrap();
        let sch_txt = tracera_export::export_kicad_sch(&s_src.state).unwrap();
        assert!(sch_txt.starts_with("(kicad_sch"));

        // 1. Raw (kicad_sch ...) auto-detection in Session::eval
        let mut s_raw = Session::new(None);
        let r_raw = s_raw.eval(&sch_txt, true, &[], RenderView::Both).unwrap();
        assert!(s_raw.state.outline.is_none());
        assert_eq!(r_raw.report.mode, VerifyMode::Circuit);
        assert!(s_raw.state.components.len() >= 2);
        assert!(s_raw.state.nets.len() >= 2);

        // 2. Sandboxed import_kicad_sch_file("sheet.kicad_sch")
        let dir = std::env::temp_dir().join(format!("tracera_v14_sch_{}", std::process::id()));
        let outside =
            std::env::temp_dir().join(format!("tracera_v14_sch_out_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::remove_dir_all(&outside);
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::create_dir_all(&outside).unwrap();
        std::fs::write(dir.join("sheet.kicad_sch"), &sch_txt).unwrap();
        std::fs::write(outside.join("secret.kicad_sch"), &sch_txt).unwrap();

        let mut s_file = Session::new(Some(dir.clone()));
        let r_file = s_file
            .eval(
                r#"import_kicad_sch_file("sheet.kicad_sch"); # load"#,
                true,
                &[],
                RenderView::Both,
            )
            .unwrap();
        assert!(s_file.state.outline.is_none());
        assert_eq!(r_file.report.mode, VerifyMode::Circuit);
        assert!(s_file.state.components.len() >= 2);

        // Reject traversal & .git
        assert!(s_file
            .eval(
                r#"import_kicad_sch_file("../secret.kicad_sch")"#,
                false,
                &[],
                RenderView::Both
            )
            .is_err());
        assert!(s_file
            .eval(
                r#"import_kicad_sch_file(".git/sheet.kicad_sch")"#,
                false,
                &[],
                RenderView::Both
            )
            .is_err());

        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            symlink(outside.join("secret.kicad_sch"), dir.join("escape.kicad_sch")).unwrap();
            assert!(s_file
                .eval(
                    r#"import_kicad_sch_file("escape.kicad_sch")"#,
                    false,
                    &[],
                    RenderView::Both
                )
                .is_err());
        }

        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::remove_dir_all(&outside);
    }

    #[test]
    fn test_v2_plugins_topic_and_core_spec_budget() {
        assert!(core_spec_text().len() < 2200);
        let p = try_topic_spec_text("plugins").unwrap();
        assert_eq!(p, try_topic_spec_text("plugin").unwrap());
        assert_eq!(p, try_topic_spec_text("modules").unwrap());
        assert!(p.contains("use(") && p.contains("--allow-plugins"));
        let w = try_topic_spec_text("workflow").unwrap();
        assert_eq!(w, try_topic_spec_text("playbook").unwrap());
        assert!(w.contains("grid=0.25") && w.contains("incremental=true"));
    }

    #[cfg(feature = "native")]
    #[test]
    fn test_v2_8l_gerber_and_blind_span_drl_export() {
        let dir = std::env::temp_dir().join(format!("tracera_v2_8l_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        let src8 = r#"
board(24, 18, rules="jlcpcb_8l", layers=8)
R1 = res("0603", "10k") | at(6, 9)
R2 = res("0603", "10k") | at(18, 9)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
via(12, 9, net="GND", span=("top","in1"), kind="micro")
pour("GND", layer="in1")
autoroute()
"#;
        let mut s = Session::new(Some(dir.clone()));
        let r = s
            .eval(
                src8,
                true,
                &[
                    "b.g3l".into(),
                    "b.g4l".into(),
                    "b.g5l".into(),
                    "b.g6l".into(),
                    "b-L1_L2.drl".into(),
                ],
                RenderView::In6,
            )
            .unwrap();
        assert_eq!(r.status, EvalStatus::Ok, "report={:?}", r.report);
        assert_eq!(r.exports.wrote.len(), 5);
        assert!(std::fs::read_to_string(dir.join("b.g6l"))
            .unwrap()
            .contains("Copper,L7,Inr"));
        let drl = std::fs::read_to_string(dir.join("b-L1_L2.drl")).unwrap();
        assert!(drl.contains("Plated,1,2,Blind"), "drl={}", drl);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[cfg(all(feature = "native", unix))]
    #[test]
    fn test_v2_session_tier1_modules_and_tier2_plugins_and_strict_gate() {
        let dir = std::env::temp_dir().join(format!("tracera_v2_plug_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join(".tracera/modules")).unwrap();
        std::fs::create_dir_all(dir.join("plugs/mock")).unwrap();
        std::fs::write(dir.join(".tracera/modules/defs.trc"), "def x_pos() = 6.0\n").unwrap();
        std::fs::write(dir.join("helper.trc"), "def y_pos() = 7.5\n").unwrap();

        std::fs::write(
            dir.join("plugs/mock/run.py"),
            r#"import sys, json, base64
req = json.loads(sys.stdin.readline())
m = req["method"]
p = req.get("params", {})
if m == "part/resolve":
    res = {
        "footprint_name": "MOCK_0603",
        "value": "10k",
        "pads": [
            {"id": "1", "pos": [-800000, 0], "size": [800000, 900000], "shape": "rect"},
            {"id": "2", "pos": [800000, 0], "size": [800000, 900000], "shape": "rect"}
        ]
    }
elif m == "drc/check":
    res = {"violations": [{"severity": "warning", "code": "mock_warn", "message": "mock dfm note"}]}
elif m == "export/generate":
    res = {"files": [{"rel_path": "board.ipc", "content_b64": base64.b64encode(b"P  UNITS CUST 1\n999\n").decode()}]}
elif m == "transform/apply":
    res = {"trc_delta": "label(\"OK\", at=(10, 12), size=1.0)\n", "notes": ["added label"]}
else:
    res = {"ok": True}
print(json.dumps({"jsonrpc": "2.0", "id": req["id"], "result": res}))
"#,
        )
        .unwrap();
        std::fs::write(
            dir.join("plugs/mock/tracera-plugin.json"),
            r#"{
  "schema_version": 1,
  "name": "mock",
  "command": ["python3", "run.py"],
  "capabilities": ["part", "drc", "export", "transform"],
  "part_prefixes": ["mock:"],
  "export_formats": ["ipc356"],
  "transform_ops": ["add_lbl"]
}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["mock".into()],
            plugin_dirs: vec![dir.join("plugs")],
            ..Default::default()
        };
        let mut s = Session::with_plugins(Some(dir.clone()), Some(dir.clone()), cfg);
        let script = r#"
use("defs")
import("helper.trc")
board(20, 15)
R1 = part("mock:r10k") | at(x_pos(), y_pos())
R2 = res("0603", "10k") | at(14, y_pos())
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
pour("GND", layer="bottom")
plugin("add_lbl")
autoroute()
"#;
        let r = s.eval(script, true, &[], RenderView::Both).unwrap();
        assert_eq!(r.status, EvalStatus::Ok, "report={:?}", r.report);
        assert!(r
            .report
            .lint_warnings
            .iter()
            .any(|v| v.plugin_code.as_deref() == Some("mock:mock_warn")));
        assert!(s.state.labels.iter().any(|l| l.text == "OK"));

        // Clean board allows strict ipc356 plugin export
        let exp = s
            .export_plugin_format("ipc356", Path::new("out_ipc"), true)
            .unwrap();
        assert_eq!(exp.wrote.len(), 1);
        assert!(std::fs::read_to_string(dir.join("out_ipc/board.ipc"))
            .unwrap()
            .contains("UNITS CUST 1"));

        // Dirty board (unrouted) MUST refuse strict ipc356 fab plugin export!
        let _ = s
            .eval(r#"R3 = res("0603", "1k") | at(10, 3); net_add("SIG", [R3.1])"#, false, &[], RenderView::Both)
            .unwrap();
        let refused = s
            .export_plugin_format("ipc356", Path::new("out_ipc_refused"), true)
            .unwrap();
        assert!(refused.wrote.is_empty());
        assert_eq!(refused.refused.len(), 1);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[cfg(all(feature = "native", unix))]
    #[test]
    fn test_session_persists_plugin_host_across_turns() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_sess_persist_host_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("plugs/pid_drc")).unwrap();
        std::fs::write(
            dir.join("plugs/pid_drc/run.py"),
            r#"import os, sys, json
for line in sys.stdin:
    line = line.strip()
    if not line:
        continue
    req = json.loads(line)
    rid = req["id"]
    m = req["method"]
    if m == "drc/check":
        res = {"violations": [{"severity": "warning", "code": "pid_note", "message": f"PID={os.getpid()}"}]}
    else:
        res = {"ok": True}
    print(json.dumps({"jsonrpc": "2.0", "id": rid, "result": res}), flush=True)
"#,
        )
        .unwrap();
        std::fs::write(
            dir.join("plugs/pid_drc/tracera-plugin.json"),
            r#"{
  "schema_version": 1,
  "name": "pid_drc",
  "command": ["python3", "run.py"],
  "persistent": true,
  "capabilities": ["drc"]
}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["pid_drc".into()],
            plugin_dirs: vec![dir.join("plugs")],
            ..Default::default()
        };
        let mut s = Session::with_plugins(Some(dir.clone()), Some(dir.clone()), cfg);

        let r1 = s
            .eval(r#"board(20, 15); R1 = res("0603", "10k") | at(8, 8)"#, false, &[], RenderView::Both)
            .unwrap();
        let pid_msg_1 = r1
            .report
            .lint_warnings
            .iter()
            .find(|v| v.plugin_code.as_deref() == Some("pid_drc:pid_note"))
            .expect("turn 1 warning")
            .message
            .clone();

        // Turn 2 must reuse the EXACT same warm persistent worker PID (not respawn!)
        let r2 = s
            .eval(r#"R2 = res("0603", "10k") | at(14, 8)"#, false, &[], RenderView::Both)
            .unwrap();
        let pid_msg_2 = r2
            .report
            .lint_warnings
            .iter()
            .find(|v| v.plugin_code.as_deref() == Some("pid_drc:pid_note"))
            .expect("turn 2 warning")
            .message
            .clone();

        assert_eq!(
            pid_msg_1, pid_msg_2,
            "Session must persist StdioPluginHost across turns"
        );
        let worker_pid: u32 = pid_msg_1
            .strip_prefix("PID=")
            .expect("PID= prefix")
            .parse()
            .expect("numeric pid");

        // Dropping Session must drop the persisted host and cleanly reap the worker!
        drop(s);
        let proc_dir = PathBuf::from(format!("/proc/{}", worker_pid));
        if Path::new("/proc").is_dir() {
            let dead = (0..30).any(|_| {
                if !proc_dir.exists() {
                    return true;
                }
                std::thread::sleep(std::time::Duration::from_millis(10));
                false
            });
            assert!(
                dead,
                "worker pid {} must be reaped when Session drops",
                worker_pid
            );
        }

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_eval_kicad_10_multilayer_auto_rules_and_explicit_override() {
        let pcb_6l = r#"(kicad_pcb (version 20260206)
          (layers
            (0 "F.Cu" signal)
            (4 "In1.Cu" power)
            (6 "In2.Cu" power)
            (8 "In3.Cu" mixed)
            (10 "In4.Cu" power)
            (2 "B.Cu" signal)
            (25 "Edge.Cuts" user)
          )
          (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
          (segment (start 105 110) (end 115 110) (width 0.12) (layer "F.Cu") (net "SIG"))
        )"#;

        // Default (no --rules preset) must auto-select jlcpcb_6l for 6L board
        let mut s_auto = Session::new(None);
        let res_auto = s_auto
            .eval_kicad_with_dru(pcb_6l, None, None, None, false, &[], RenderView::Both)
            .unwrap();
        assert_eq!(s_auto.state.rules.name, "jlcpcb_6l");
        assert_eq!(res_auto.report.drc_errors.len(), 0);

        // Explicit --rules jlcpcb_2l must be respected and flag 0.12mm < 0.15mm!
        let mut s_explicit = Session::new(None);
        let res_explicit = s_explicit
            .eval_kicad_with_dru(
                pcb_6l,
                None,
                None,
                Some("jlcpcb_2l"),
                false,
                &[],
                RenderView::Both,
            )
            .unwrap();
        assert_eq!(s_explicit.state.rules.name, "jlcpcb_2l");
        assert!(
            !res_explicit.report.drc_errors.is_empty(),
            "explicit --rules jlcpcb_2l must flag 0.12mm trace < 0.15mm"
        );
    }

    #[cfg(feature = "native")]
    #[test]
    fn test_unknown_allow_plugins_returns_hard_error() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_t6_unknown_plugin_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let cfg = PluginHostConfig {
            allow_plugins: vec!["spcie_typo".into()],
            plugin_dirs: vec![dir.clone()],
            ..PluginHostConfig::default()
        };
        let mut s = Session::with_plugins(None, None, cfg);
        let err = s
            .eval(MINI_2L, true, &[], RenderView::Both)
            .expect_err("misspelt --allow-plugins name must fail with hard error instead of OK");
        assert!(
            err.msg.contains("spcie_typo")
                && err.msg.contains("available:")
                && err.msg.contains("searched dirs:"),
            "error must list missing plugin, available plugins, and searched dirs: {}",
            err.msg
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_trc_rules_preset_override_enforces_strict_fab_rules() {
        let trc_4l = r#"
board(20, 15, rules="jlcpcb_4l", layers=4)
R1 = res("0603", "10k") | at(6, 7.5)
R2 = res("0603", "10k") | at(14, 7.5)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
route("SIG", layer="top", width=0.10, pts=[R1.1, R2.1])
route("GND", layer="top", width=0.15, pts=[R1.2, R2.2])
"#;
        let mut s = Session::new(None);
        let res = s
            .eval_targets_with_rules(trc_4l, Some("jlcpcb_2l"), false, &[], RenderView::Both)
            .unwrap();
        assert_eq!(s.state.rules.name, "jlcpcb_2l");
        assert!(
            !res.report.drc_errors.is_empty(),
            "--rules jlcpcb_2l on a jlcpcb_4l .trc must catch 0.10mm trace < 0.15mm"
        );
    }

    #[test]
    fn test_explicit_rules_preset_still_applies_kicad_dru_tightening() {
        let pcb = r#"(kicad_pcb (version 20240108)
          (layers
            (0 "F.Cu" signal)
            (31 "B.Cu" signal)
            (44 "Edge.Cuts" user)
          )
          (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
          (segment (start 105 110) (end 115 110) (width 0.20) (layer "F.Cu") (net "SIG"))
        )"#;
        let dru = r#"(version 1)
(rule "wide_trace"
  (constraint track_width (min 0.25mm))
)"#;
        let mut s = Session::new(None);
        let res = s
            .eval_kicad_with_dru(
                pcb,
                None,
                Some(dru),
                Some("jlcpcb_2l"),
                false,
                &[],
                RenderView::Both,
            )
            .unwrap();
        assert!(
            s.state.rules.min_trace_nm >= 250_000,
            "explicit --rules must still apply tighten-only .kicad_dru (got {} nm)",
            s.state.rules.min_trace_nm
        );
        assert!(
            !res.report.drc_errors.is_empty(),
            "0.20 mm track must fail tightened 0.25 mm .kicad_dru rule"
        );
    }

    #[test]
    fn test_core_spec_under_2200_bytes_and_accurate() {
        let spec = core_spec_text();
        assert!(
            spec.len() < 2200,
            "core_spec_text() must stay strictly < 2200 bytes (got {})",
            spec.len()
        );
        for tok in [
            "board_poly(",
            "custom_footprint(",
            "pad(",
            "ripup=25",
            "grid=0.125",
            "timeout_ms=15000",
            "epad=0",
            "eval --strict",
        ] {
            assert!(
                spec.contains(tok),
                "core_spec_text() missing required token '{}'",
                tok
            );
        }
    }

    #[test]
    fn test_r2_c3_cross_board_kicad_dru_non_leakage() {
        let pcb_a = r#"(kicad_pcb (version 20240108)
          (layers
            (0 "F.Cu" signal)
            (31 "B.Cu" signal)
            (44 "Edge.Cuts" user)
          )
          (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
          (segment (start 105 110) (end 115 110) (width 0.30) (layer "F.Cu") (net "SIG"))
        )"#;
        let tight_dru = r#"(version 1)
(rule "strict_300um"
  (constraint track_width (min 0.30mm))
)"#;
        let pcb_b = r#"(kicad_pcb (version 20240108)
          (layers
            (0 "F.Cu" signal)
            (31 "B.Cu" signal)
            (44 "Edge.Cuts" user)
          )
          (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
          (segment (start 105 110) (end 115 110) (width 0.18) (layer "F.Cu") (net "SIG"))
        )"#;

        let mut s = Session::new(None);
        s.eval_kicad_with_dru(pcb_a, None, Some(tight_dru), None, false, &[], RenderView::Both)
            .unwrap();
        assert_eq!(s.state.rules.min_trace_nm, 300_000);

        // Importing a clean second board without rules_preset must NOT inherit pcb_a's 0.30 mm DRU!
        let res_b = s
            .eval_kicad_with_dru(pcb_b, None, None, None, false, &[], RenderView::Both)
            .unwrap();
        assert_eq!(s.state.rules.name, "jlcpcb_2l");
        assert_eq!(
            s.state.rules.min_trace_nm, 150_000,
            "previous board .kicad_dru leaked into subsequent clean .kicad_pcb!"
        );
        assert_eq!(
            res_b.report.drc_errors.len(),
            0,
            "0.18 mm trace on clean board must pass jlcpcb_2l without leaked DRU: {:?}",
            res_b.report.drc_errors
        );
    }

    #[cfg(feature = "native")]
    #[test]
    fn test_r2_c3_noop_undo_rollback_and_sidecar_kicad_pro_staleness() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_r2_c3_staleness_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        let mut s = Session::new(Some(dir.clone()));
        let res1 = s
            .eval(
                MINI_2L,
                true,
                &["board.kicad_pcb".into(), "preview.png".into()],
                RenderView::Both,
            )
            .unwrap();
        assert_eq!(res1.status, EvalStatus::Ok);
        assert!(s.stale_exports().is_empty());
        let undo_depth_after_first = s.undo_stack.len();

        // Comment-only eval must NOT push a phantom undo step and must NOT mark exports stale
        s.eval("# just a comment", true, &[], RenderView::Both)
            .unwrap();
        assert_eq!(
            s.undo_stack.len(),
            undo_depth_after_first,
            "comment-only eval must not push a phantom undo step"
        );
        assert!(
            s.stale_exports().is_empty(),
            "comment-only eval must not mark clean exports stale"
        );

        // No-op rollback to a checkpoint of the current state must NOT mark exports stale
        s.tx("checkpoint", Some("clean")).unwrap();
        s.tx("rollback", Some("clean")).unwrap();
        assert!(
            s.stale_exports().is_empty(),
            "no-op rollback must not mark clean exports stale"
        );
        assert_eq!(s.undo_stack.len(), undo_depth_after_first);

        // No-op undo (where top undo snapshot equals current state) must NOT bump state_rev
        let cur_snap = s.state.clone();
        s.push_undo(cur_snap, s.last_metrics);
        s.tx("undo", None).unwrap();
        assert!(
            s.stale_exports().is_empty(),
            "no-op undo must not mark clean exports stale"
        );

        // Now mutate the board -> BOTH board.kicad_pcb AND its sidecar board.kicad_pro must be stale!
        s.eval("R9 = res(\"0603\", \"1k\") | at(15, 10)", false, &[], RenderView::Both)
            .unwrap();
        let stale = s.stale_exports();
        assert!(
            stale.iter().any(|p| p.ends_with("board.kicad_pcb")),
            "board.kicad_pcb must be stale: {:?}",
            stale
        );
        assert!(
            stale.iter().any(|p| p.ends_with("board.kicad_pro")),
            "sidecar board.kicad_pro must also be tracked as stale: {:?}",
            stale
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_r3_c3_panel_drc_verification_gate_clean_mousebite_and_colliding_usb_c() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_r3_c3_panel_gate_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        // (a) Clean poured board with panelize(style="mousebite") MUST pass ERC=0 DRC=0 and write .zip
        let clean_src = r#"
board(15, 16, rules="jlcpcb_2l")
R1 = res("0603", "1k") | at(5, 8)
R2 = res("0603", "1k") | at(10, 8)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2]) | power_source()
pour("GND", layer="bottom", clearance=0.25, thermal=true)
autoroute()
panelize(cols=2, rows=2, style="mousebite", rail=5.0, gap=2.0)
"#;
        let mut s_ok = Session::new(Some(dir.clone()));
        let res_ok = s_ok
            .eval(clean_src, true, &["clean_panel.zip".into()], RenderView::Both)
            .unwrap();
        assert_eq!(
            res_ok.status,
            EvalStatus::Ok,
            "clean poured mousebite panel must pass strict verify: erc={:?} drc={:?}",
            res_ok.report.erc_errors,
            res_ok.report.drc_errors
        );
        assert_eq!(res_ok.report.erc_count(), 0);
        assert_eq!(res_ok.report.drc_count(), 0);
        assert_eq!(res_ok.report.unrouted_count(), 0);
        assert!(
            res_ok.exports.wrote.iter().any(|p| p == "clean_panel.zip"),
            "clean panel must write clean_panel.zip: {:?}",
            res_ok.exports
        );
        assert!(dir.join("clean_panel.zip").exists());

        // (b1) Broken MouseBite panel: USB-C centered on south edge directly collides with the
        //      south breakaway tab / mousebite perforations — single-board is clean, expanded panel FAILS!
        let bad_mb_src = r#"
board(20, 20, rules="jlcpcb_2l")
J1 = usb_c("16p_m12") | edge("south") | unused_nc()
R1 = res("0603", "5.1k") | at(6, 14)
R2 = res("0603", "5.1k") | at(14, 14)
net("VBUS", [J1.VBUS]) | power_source()
net("GND", [J1.GND, J1.SHIELD, R1.2, R2.2])
net("CC1", [J1.CC1, R1.1])
net("CC2", [J1.CC2, R2.1])
pour("GND", layer="bottom", clearance=0.25, thermal=true)
autoroute()
panelize(cols=2, rows=2, style="mousebite", rail=5.0, gap=2.0)
"#;
        let mut s_mb = Session::new(Some(dir.clone()));
        let res_mb = s_mb
            .eval(bad_mb_src, true, &["bad_mb.zip".into()], RenderView::Both)
            .unwrap();
        assert_eq!(
            res_mb.status,
            EvalStatus::FailVerify,
            "mousebite panel with south-edge USB-C colliding with tab/mousebites must fail strict verify"
        );
        assert!(
            res_mb.report.drc_count() > 0,
            "broken mousebite panel must report DRC > 0"
        );
        assert!(
            res_mb
                .report
                .drc_errors
                .iter()
                .any(|e| e.message.starts_with("panel: ")),
            "panel DRC error must be surfaced with 'panel: ' prefix: {:?}",
            res_mb.report.drc_errors
        );
        assert!(
            res_mb.exports.refused.iter().any(|p| p == "bad_mb.zip"),
            "broken mousebite panel must refuse bad_mb.zip under strict mode: {:?}",
            res_mb.exports
        );
        assert!(
            !dir.join("bad_mb.zip").exists(),
            "bad_mb.zip must NOT be written to disk when panel DRC fails"
        );

        // (b2) Broken V-score panel: overhanging USB-C on west edge collides with adjacent V-score tile!
        let bad_vs_src = r#"
board(20, 20, rules="jlcpcb_2l")
J1 = usb_c("16p_m12") | edge("west") | unused_nc()
R1 = res("0603", "5.1k") | at(13, 12)
R2 = res("0603", "5.1k") | at(13, 8)
net("VBUS", [J1.VBUS]) | power_source()
net("GND", [J1.GND, J1.SHIELD, R1.2, R2.2])
net("CC1", [J1.CC1, R1.1])
net("CC2", [J1.CC2, R2.1])
pour("GND", layer="bottom", clearance=0.25, thermal=true)
autoroute()
panelize(cols=2, rows=1, style="vscore", rail=0.0)
"#;
        let mut s_vs = Session::new(Some(dir.clone()));
        match s_vs.eval(bad_vs_src, true, &["bad_vscore.zip".into()], RenderView::Both) {
            Ok(res_vs) => {
                assert_eq!(
                    res_vs.status,
                    EvalStatus::FailVerify,
                    "V-score panel with overhanging west-edge USB-C colliding with adjacent tile must fail strict verify"
                );
                assert!(
                    res_vs
                        .report
                        .drc_errors
                        .iter()
                        .any(|e| e.message.starts_with("panel: ")),
                    "V-score panel collision must emit 'panel: ' DRC error: {:?}",
                    res_vs.report.drc_errors
                );
                assert!(
                    res_vs.exports.refused.iter().any(|p| p == "bad_vscore.zip"),
                    "broken V-score panel must refuse bad_vscore.zip under strict mode: {:?}",
                    res_vs.exports
                );
            }
            Err(_) => {
                // Upfront eval rejection of overhanging V-score collision is also safe
            }
        }
        assert!(!dir.join("bad_vscore.zip").exists());

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_r3_c1_e2e_dsl_usbc_16p_m12_usblc6_mcu_diff_pair_strict() {
        let src = r#"
board(36, 24, layers=4, rules="jlcpcb_4l")
J1 = usb_c("16p_m12") | edge("west") | unused_nc()
U_ESD = usblc6() | at(16, 12) | rot(90)
U1 = header(2, 1, pitch=1.27) | at(28, 12) | rot(180)
R1 = res("0603", "5.1k") | at(12, 5)
R2 = res("0603", "5.1k") | at(12, 19)
net("VBUS", [J1.VBUS, U_ESD.VBUS]) | power_source()
net("GND", [J1.GND, J1.SHIELD, U_ESD.GND, R1.2, R2.2])
net("CC1", [J1.CC1, R1.1])
net("CC2", [J1.CC2, R2.1])
net("USB_DP", [J1.DP, U_ESD.IO1, U1.1])
net("USB_DN", [J1.DN, U_ESD.IO2, U1.2])
diff_pair("USB_DP", "USB_DN", impedance=90, gap=0.15, max_skew=1.0)
pour("GND", layer="in1", clearance=0.2, thermal=true)
pour("GND", layer="bottom", clearance=0.2, thermal=true)
autoroute()
"#;
        let mut s = Session::new(None);
        let res = s.eval(src, true, &[], RenderView::Both).unwrap();
        assert_eq!(
            res.status,
            EvalStatus::Ok,
            "E2E USB-C 16p_m12 -> USBLC6 -> MCU diff_pair must pass strict verify: erc={:?} drc={:?} airwires={:?}",
            res.report.erc_errors,
            res.report.drc_errors,
            res.report.airwires
        );
        assert_eq!(res.report.erc_count(), 0);
        assert_eq!(res.report.drc_count(), 0);
        assert_eq!(res.report.unrouted_count(), 0);
        assert!(
            !res.report
                .drc_errors
                .iter()
                .chain(res.report.lint_warnings.iter())
                .any(|v| v.plugin_code.as_deref() == Some("DIFF_PAIR_GAP")),
            "must have zero DIFF_PAIR_GAP violations"
        );
    }

    #[test]
    fn test_r4_manual_route_pour_materializes_for_drc_and_hv_z_axis() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_r4_manual_pour_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        // Manual route + pour("GND", layer="in1") with via connecting GND to In1 on 4L 3313 (no autoroute())
        let src = r#"
board(30, 20, rules="jlcpcb_4l_3313", layers=4, stackup="3313")
R1 = res("2512", "100k") | at(8, 10) | lock()
R2 = res("2512", "100k") | at(22, 10) | lock()
net("HV", [R1.1, R2.1]) | class(voltage=250)
net("GND", [R1.2, R2.2])
pour("GND", layer="in1", clearance=0.25)
route("HV", layer="top", width=0.3, pts=[R1.1, (5.0, 15.0), (19.0, 15.0), R2.1])
route("GND", layer="top", width=0.3, pts=[R1.2, (11.0, 5.0), via(11.0, 5.0, to="in1"), (25.0, 5.0), via(25.0, 5.0, to="top"), R2.2])
"#;
        let mut s = Session::new(Some(dir.clone()));
        let res = s.eval(src, true, &["hv_prepreg.zip".into()], RenderView::Both).unwrap();
        assert_eq!(res.status, EvalStatus::FailVerify);
        assert!(
            !s.state.pours.is_empty(),
            "manual route + pour() must materialize pours before DRC"
        );
        assert!(
            res.report
                .drc_errors
                .iter()
                .any(|e| e.message.contains("HV Z-axis")),
            "expected HV Z-axis prepreg DRC error, got: {:?}",
            res.report.drc_errors
        );
        assert!(res.exports.refused.iter().any(|p| p == "hv_prepreg.zip"));
        assert!(!dir.join("hv_prepreg.zip").exists());

        // Even if pours are cleared with pours_dirty=false, verify() and ensure_materialized() must rebuild them!
        Arc::make_mut(&mut s.state.pours).clear();
        s.state.pours_dirty = false;
        let rep2 = s.verify().unwrap();
        assert_eq!(s.state.pours.len(), s.state.plane_intents.len());
        assert!(rep2.drc_errors.iter().any(|e| e.message.contains("HV Z-axis")));

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_r7_corrupt_kicad_dru_returns_err() {
        let pcb = r#"(kicad_pcb (version 20240108)
          (layers
            (0 "F.Cu" signal)
            (31 "B.Cu" signal)
            (44 "Edge.Cuts" user)
          )
          (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
        )"#;
        let corrupt_dru = "(version 1)\n(rule \"broken\"\n  (constraint track_width (min 0.30mm))";
        let mut s = Session::new(None);
        let err = s
            .eval_kicad_with_dru(pcb, None, Some(corrupt_dru), None, false, &[], RenderView::Both)
            .expect_err("corrupt .kicad_dru must return Err instead of silently dropping rules");
        assert!(
            err.msg.contains("kicad_dru"),
            "expected kicad_dru parse error, got: {}",
            err.msg
        );
        assert!(
            s.state.outline.is_none(),
            "failed corrupt .kicad_dru eval must not commit board state"
        );
    }

    #[cfg(feature = "native")]
    #[test]
    fn test_kicad_mod_file_sandboxed_import_and_traversal_blocking() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_kicad_mod_file_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let outside = std::env::temp_dir().join(format!(
            "tracera_kicad_mod_outside_{}",
            std::process::id()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::create_dir_all(&outside).unwrap();

        let mod_src = r#"(footprint "MyMCU_4P"
  (version 20240108)
  (attr smd)
  (property "Value" "MY_MCU" (at 0 2 0))
  (pad "1" smd rect (at -2.0 -1.0) (size 1.0 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "2" smd rect (at -2.0 1.0) (size 1.0 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "3" smd rect (at 2.0 1.0) (size 1.0 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "4" smd rect (at 2.0 -1.0) (size 1.0 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
)"#;
        std::fs::write(dir.join("MyMCU.kicad_mod"), mod_src).unwrap();
        std::fs::write(dir.join("not_a_mod.txt"), mod_src).unwrap();
        std::fs::write(outside.join("secret.kicad_mod"), mod_src).unwrap();

        let mut s = Session::new(Some(dir.clone()));
        let trc = r#"
board(25, 20)
U1 = kicad_mod_file("MyMCU.kicad_mod") | pins(1="3V3", 2="GND", 3="TX", 4="RX") | nc("TX", "RX") | at(12.5, 10)
R1 = res("0603", "10k") | at(5, 10)
net("3V3", [U1["3V3"], R1.1])
net("GND", [U1.GND, R1.2])
pour("GND", layer="bottom")
autoroute()
"#;
        let res = s.eval(trc, false, &[], RenderView::Both).unwrap();
        assert_eq!(res.status, EvalStatus::Ok, "report: {:?}", res.report);
        assert_eq!(s.state.components.len(), 2);
        let u1 = s.state.components.get("U1").unwrap();
        assert_eq!(u1.footprint_name, "MyMCU_4P");
        assert_eq!(u1.pads.len(), 4);

        // Traversal, wrong extension, and symlink escape must all fail closed!
        assert!(s
            .eval(r#"U2 = kicad_mod_file("../secret.kicad_mod")"#, false, &[], RenderView::Both)
            .is_err());
        assert!(s
            .eval(r#"U2 = kicad_mod_file("not_a_mod.txt")"#, false, &[], RenderView::Both)
            .is_err());
        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(outside.join("secret.kicad_mod"), dir.join("escape.kicad_mod")).unwrap();
            assert!(s
                .eval(r#"U2 = kicad_mod_file("escape.kicad_mod")"#, false, &[], RenderView::Both)
                .is_err());
        }

        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::remove_dir_all(&outside);
    }

    #[test]
    fn test_finding2_strict_circuit_gate_waivers_and_warning_priority_summary() {
        // 1. Missing USB-C CC pulldown + resistorless reversed LED MUST fail strict eval!
        let bad_src = r#"
J1 = usb_c("16p_m12") | unused_nc()
D1 = led("0603", "red")
net("VBUS", [J1.VBUS, D1.K]) | power_source()
net("GND", [J1.GND, J1.SHIELD, D1.A])
"#;
        let mut s = Session::new(None);
        let r_bad = s.eval(bad_src, true, &[], RenderView::Both).unwrap();
        assert_eq!(r_bad.status, EvalStatus::FailVerify);
        assert!(
            r_bad
                .report
                .erc_errors
                .iter()
                .any(|e| e.kind == tracera_core::ViolationKind::CircuitUsbCcPulldown),
            "missing CC pulldown must fail strict eval: {:?}",
            r_bad.report.erc_errors
        );
        assert!(
            r_bad
                .report
                .erc_errors
                .iter()
                .any(|e| e.kind == tracera_core::ViolationKind::CircuitLedCurrentLimit),
            "resistorless LED must fail strict eval: {:?}",
            r_bad.report.erc_errors
        );
        assert!(
            r_bad
                .report
                .erc_errors
                .iter()
                .any(|e| e.kind == tracera_core::ViolationKind::CircuitLedPolarity),
            "reversed LED must fail strict eval: {:?}",
            r_bad.report.erc_errors
        );

        // 2. Explicit | waive(...) lets the author intentionally waive those checks in strict mode
        let waived_src = r#"
J1 = usb_c("16p_m12") | unused_nc() | waive("usb_cc")
D1 = led("0603", "red") | waive("led_resistor", "led_polarity")
net("VBUS", [J1.VBUS, D1.K]) | power_source()
net("GND", [J1.GND, J1.SHIELD, D1.A])
"#;
        let mut sw = Session::new(None);
        let r_ok = sw.eval(waived_src, true, &[], RenderView::Both).unwrap();
        assert_eq!(
            r_ok.status,
            EvalStatus::Ok,
            "explicit waivers must allow strict eval: {:?}",
            r_ok.report.erc_errors
        );

        // 3. Warning priority & total count display: 22 warnings (18 silk/fiducial + 4 electrical/circuit)
        //    must show WARN=22, warnings(22):, put ALL 4 electrical warnings BEFORE silkscreen, and show (+17 more)!
        let mut s_sum = Session::new(None);
        let mut res = s_sum
            .eval(
                "board(30, 20)\nR1 = res(\"0603\", \"1k\") | at(10, 10)\nR2 = res(\"0603\", \"1k\") | at(20, 10)\nnet(\"A\", [R1.1, R2.1])\nnet(\"GND\", [R1.2, R2.2])\nautoroute()\n",
                false,
                &[],
                RenderView::Both,
            )
            .unwrap();
        res.report.lint_warnings.clear();
        for i in 0..15 {
            res.report.lint_warnings.push(tracera_core::DrcViolation::lint(
                tracera_core::ViolationKind::DrcSilkscreen,
                format!("silkscreen note #{i}"),
                None,
                None,
            ));
        }
        for i in 0..3 {
            res.report.lint_warnings.push(tracera_core::DrcViolation::lint(
                tracera_core::ViolationKind::LintMissingFiducial,
                format!("fiducial note #{i}"),
                None,
                None,
            ));
        }
        res.report.lint_warnings.push(tracera_core::DrcViolation::lint(
            tracera_core::ViolationKind::CircuitUsbCcPulldown,
            "CIRCUIT_USB_CC_ISSUE",
            None,
            None,
        ));
        res.report.lint_warnings.push(tracera_core::DrcViolation::lint(
            tracera_core::ViolationKind::CircuitLcscConflict,
            "CIRCUIT_LCSC_ISSUE",
            None,
            None,
        ));
        res.report.lint_warnings.push(tracera_core::DrcViolation::lint(
            tracera_core::ViolationKind::LintPowerNeckdown,
            "POWER_NECKDOWN_ISSUE",
            None,
            None,
        ));
        res.report.lint_warnings.push(tracera_core::DrcViolation::lint(
            tracera_core::ViolationKind::LintDiffPairSkew,
            "DIFF_PAIR_ISSUE",
            None,
            None,
        ));
        let summary = s_sum.format_eval_summary(&res, true);
        assert!(summary.contains("WARN=22"), "missing WARN=22: {summary}");
        assert!(summary.contains("warnings(22):"), "missing warnings(22): {summary}");
        assert!(summary.contains("(+17 more)"), "missing (+17 more): {summary}");
        let p_cc = summary.find("CIRCUIT_USB_CC_ISSUE").expect("circuit warning must be shown");
        let p_lcsc = summary.find("CIRCUIT_LCSC_ISSUE").expect("lcsc warning must be shown");
        let p_pwr = summary.find("POWER_NECKDOWN_ISSUE").expect("power warning must be shown");
        let p_dp = summary.find("DIFF_PAIR_ISSUE").expect("diff pair warning must be shown");
        let p_silk = summary.find("silkscreen note").expect("5th slot should show 1st silkscreen");
        assert!(p_cc < p_silk && p_lcsc < p_silk && p_pwr < p_silk && p_dp < p_silk, "electrical warnings must precede silkscreen: {summary}");

        // 4. B-P1 #15: Even with critique == false, top 2 priority <= 1 warnings MUST appear inline!
        let compact = s_sum.format_eval_summary(&res, false);
        assert!(compact.contains(" | warn: "), "high-priority warnings must appear inline when critique=false: {compact}");
        assert!(compact.contains("CIRCUIT_USB_CC_ISSUE"), "priority-0 warning must appear inline: {compact}");
        assert!(compact.contains("(+2 more)"), "expected (+2 more) for 4 high-prio warnings: {compact}");
        assert!(!compact.contains("silkscreen note"), "low-priority silkscreen must not bloat compact summary: {compact}");

        // Low-priority-only warnings stay quiet when critique == false
        res.report.lint_warnings.retain(|w| tracera_drc::warning_priority(w.kind) > 1);
        let quiet = s_sum.format_eval_summary(&res, false);
        assert!(!quiet.contains(" | warn: "), "low-priority-only warnings must not emit inline warn: {quiet}");
    }
}
