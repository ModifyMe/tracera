//! Zero-proc-macro WebAssembly linear-memory ABI + Rust library facade for Tracera.
//!
//! Designed to compile cleanly for `wasm32-unknown-unknown` with ZERO extra crates
//! (no `wasm-bindgen`, no `serde`, no `js-sys`, no WASI/OS imports).
//!
//! ## Linear-Memory ABI Convention
//! - Callers allocate input buffers via [`tracera_alloc`] and free them via [`tracera_free`].
//! - Output-producing entry points return a packed `u64` of `((ptr as u64) << 32) | (len as u64)`.
//!   - On `wasm32` (`target_pointer_width = "32"`), `ptr` is the exact linear-memory byte offset
//!     and `len` is the byte length. Callers copy out `[ptr .. ptr + len]` before calling
//!     [`tracera_free`]`(ptr, len)`.
//!   - JSON entry points ([`tracera_eval_json`], [`tracera_lint_kicad_json`],
//!     [`tracera_lint_kicad_sch_json`], [`tracera_trace_json`]) always return a UTF-8 JSON payload
//!     (with `"status": "error"` on parse/runtime/UTF-8 failures, or a `begin`/`end` error trace).
//!   - Binary/artifact entry points ([`tracera_render_png`], [`tracera_render_svg`],
//!     [`tracera_export_gerber_zip`], [`tracera_export_kicad_pcb`]) return `0` on failure and
//!     record a diagnostic message retrievable via [`tracera_last_error`].

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;
use std::slice;
use std::str;

use tracera_core::{
    dist_sq128, fmt_nm_mm, isqrt128, BoardState, CoreError, DrcViolation, TraceRecorder,
};
use tracera_export::{export_gerber_zip, export_kicad_pcb, export_kicad_sch, export_spice};
use tracera_mcp::json::Json;
use tracera_mcp::{EvalStatus, RenderView, Session, SessionEvalResult};
use tracera_render::{render_png, render_svg_view};

thread_local! {
    static LAST_ERROR: RefCell<String> = const { RefCell::new(String::new()) };
}

fn clear_last_error() {
    LAST_ERROR.with(|e| e.borrow_mut().clear());
}

fn set_last_error(msg: impl Into<String>) {
    let msg = msg.into();
    LAST_ERROR.with(|e| *e.borrow_mut() = msg);
}

fn get_last_error() -> String {
    LAST_ERROR.with(|e| e.borrow().clone())
}

// On 64-bit native hosts, real heap pointers do not fit into the upper 32 bits of a packed `u64`.
// We keep a tiny handle table ONLY on non-32-bit targets so native tests can exercise the exact
// `extern "C"` packed-u64 ABI losslessly without truncating 64-bit pointers.
// On `wasm32` (`target_pointer_width = "32"`), `pack_bytes` returns the direct linear-memory
// pointer in the high 32 bits with zero table overhead.
#[cfg(not(target_pointer_width = "32"))]
mod host64_handles {
    use std::collections::BTreeMap;
    use std::sync::{Mutex, OnceLock};

    struct Table {
        next_id: u32,
        entries: BTreeMap<u32, Box<[u8]>>,
    }

    fn table() -> &'static Mutex<Table> {
        static TABLE: OnceLock<Mutex<Table>> = OnceLock::new();
        TABLE.get_or_init(|| {
            Mutex::new(Table {
                next_id: 1,
                entries: BTreeMap::new(),
            })
        })
    }

    pub(crate) fn insert(buf: Box<[u8]>) -> u32 {
        let mut guard = table().lock().unwrap_or_else(|p| p.into_inner());
        let id = guard.next_id;
        guard.next_id = guard.next_id.wrapping_add(1).max(1);
        guard.entries.insert(id, buf);
        id
    }

    pub(crate) fn take(id: u32) -> Option<Box<[u8]>> {
        let mut guard = table().lock().unwrap_or_else(|p| p.into_inner());
        guard.entries.remove(&id)
    }
}

fn pack_bytes(bytes: Vec<u8>) -> u64 {
    if bytes.is_empty() {
        return 0;
    }
    let boxed: Box<[u8]> = bytes.into_boxed_slice();
    let len = match u32::try_from(boxed.len()) {
        Ok(n) => n,
        Err(_) => {
            set_last_error("output exceeds 4 GiB linear-memory limit");
            return 0;
        }
    };
    #[cfg(target_pointer_width = "32")]
    {
        let ptr = Box::into_raw(boxed) as *mut u8 as usize as u32;
        ((ptr as u64) << 32) | (len as u64)
    }
    #[cfg(not(target_pointer_width = "32"))]
    {
        let id = host64_handles::insert(boxed);
        ((id as u64) << 32) | (len as u64)
    }
}

unsafe fn read_utf8_arg<'a>(ptr: *const u8, len: usize) -> Result<&'a str, CoreError> {
    if len == 0 {
        return Ok("");
    }
    if ptr.is_null() {
        return Err(CoreError::from_str("null input pointer with non-zero length"));
    }
    if len > isize::MAX as usize || (ptr as usize).checked_add(len).is_none() {
        return Err(CoreError::from_str("invalid input buffer length"));
    }
    let bytes = slice::from_raw_parts(ptr, len);
    str::from_utf8(bytes).map_err(|e| CoreError::fmt(format_args!("invalid UTF-8 input: {}", e)))
}

unsafe fn read_opt_utf8_arg<'a>(ptr: *const u8, len: usize) -> Result<Option<&'a str>, CoreError> {
    if ptr.is_null() || len == 0 {
        return Ok(None);
    }
    let s = read_utf8_arg(ptr, len)?;
    if s.strip_prefix('\u{FEFF}').unwrap_or(s).trim().is_empty() {
        Ok(None)
    } else {
        Ok(Some(s))
    }
}

/// Convert integer ABI view code into [`RenderView`]:
/// `0 = both`, `1 = layers`, `2 = top`, `3 = bottom`, `4 = in1`, `5 = in2`, `6 = schematic`,
/// `7 = in3`, `8 = in4`, `9 = in5`, `10 = in6`.
pub fn view_from_code(view_code: u32) -> Result<RenderView, CoreError> {
    match view_code {
        0 => Ok(RenderView::Both),
        1 => Ok(RenderView::Layers),
        2 => Ok(RenderView::Top),
        3 => Ok(RenderView::Bottom),
        4 => Ok(RenderView::In1),
        5 => Ok(RenderView::In2),
        6 => Ok(RenderView::Schematic),
        7 => Ok(RenderView::In3),
        8 => Ok(RenderView::In4),
        9 => Ok(RenderView::In5),
        10 => Ok(RenderView::In6),
        other => Err(CoreError::fmt(format_args!(
            "invalid view_code {} (expected 0=both, 1=layers, 2=top, 3=bottom, 4=in1, 5=in2, 6=schematic, 7=in3, 8=in4, 9=in5, 10=in6)",
            other
        ))),
    }
}

fn eval_any_source(src: &str) -> Result<(Session, SessionEvalResult), CoreError> {
    let mut session = Session::new(None);
    let res = session.eval(src, false, &[], RenderView::Both)?;
    Ok((session, res))
}

fn viol_to_json(v: &DrcViolation) -> Json {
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
    Json::Obj(m)
}

fn build_eval_json(session: &Session, res: &SessionEvalResult) -> String {
    let has_outline = session.state.outline.is_some();
    let bb = session
        .state
        .outline
        .as_ref()
        .map(|o| o.bbox())
        .unwrap_or_default();

    let (layers, stackup_str) = if has_outline {
        (
            session.state.layer_count() as i64,
            session.state.stackup().as_str(),
        )
    } else {
        (0, "none")
    };

    let status_str = match res.status {
        EvalStatus::Ok => "ok",
        EvalStatus::FailVerify => "fail_verify",
    };

    let parts_arr: Vec<Json> = session
        .state
        .components
        .values()
        .map(|c| {
            let mut m = BTreeMap::new();
            m.insert("refdes".into(), Json::Str(c.refdes.clone()));
            m.insert("footprint".into(), Json::Str(c.footprint_name.clone()));
            m.insert("value".into(), Json::Str(c.value.clone()));
            m.insert("x_mm".into(), Json::Str(fmt_nm_mm(c.pos.x, 3)));
            m.insert("y_mm".into(), Json::Str(fmt_nm_mm(c.pos.y, 3)));
            m.insert("rot_deg".into(), Json::Num((c.rot_mdeg as f64) / 1000.0));
            m.insert("side".into(), Json::Str(c.side.as_str().into()));
            m.insert("dnp".into(), Json::Bool(c.dnp));
            m.insert("pad_count".into(), Json::Int(c.pads.len() as i64));
            if let Some(lcsc) = &c.lcsc {
                m.insert("lcsc".into(), Json::Str(lcsc.clone()));
            }
            Json::Obj(m)
        })
        .collect();

    let all_vias = session.state.all_vias();
    let nets_arr: Vec<Json> = session
        .state
        .nets
        .values()
        .map(|n| {
            let len_nm: i64 = session
                .state
                .tracks
                .iter()
                .filter(|t| t.net == n.name)
                .map(|t| isqrt128(dist_sq128(t.a, t.b)))
                .sum();
            let via_count = all_vias.iter().filter(|v| v.net == n.name).count();
            let unrouted = if has_outline {
                let (_, aws) = tracera_drc::net_connected_components(&session.state, &n.name);
                aws.len() as i64
            } else {
                0
            };
            let mut m = BTreeMap::new();
            m.insert("name".into(), Json::Str(n.name.clone()));
            m.insert("pad_count".into(), Json::Int(n.pads.len() as i64));
            m.insert("length_mm".into(), Json::Str(fmt_nm_mm(len_nm, 2)));
            m.insert("vias".into(), Json::Int(via_count as i64));
            m.insert("unrouted".into(), Json::Int(unrouted));
            Json::Obj(m)
        })
        .collect();

    let airwires_arr: Vec<Json> = res
        .report
        .airwires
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
        .collect();

    let mut root = BTreeMap::new();
    root.insert("status".into(), Json::Str(status_str.into()));
    root.insert("mode".into(), Json::Str(res.report.mode.as_str().into()));
    root.insert("clean".into(), Json::Bool(res.report.is_clean()));
    root.insert(
        "summary".into(),
        Json::Str(session.format_eval_summary(res, true)),
    );
    root.insert("width_mm".into(), Json::Str(fmt_nm_mm(bb.width(), 2)));
    root.insert("height_mm".into(), Json::Str(fmt_nm_mm(bb.height(), 2)));
    root.insert("layers".into(), Json::Int(layers));
    root.insert("stackup".into(), Json::Str(stackup_str.into()));
    root.insert("rules".into(), Json::Str(session.state.rules.name.clone()));
    root.insert("part_count".into(), Json::Int(parts_arr.len() as i64));
    root.insert("net_count".into(), Json::Int(nets_arr.len() as i64));
    root.insert("vias".into(), Json::Int(all_vias.len() as i64));
    root.insert(
        "tracks_mm".into(),
        Json::Str(fmt_nm_mm(session.state.total_track_length_nm(), 2)),
    );
    root.insert(
        "erc_count".into(),
        Json::Int(res.report.erc_count() as i64),
    );
    root.insert(
        "drc_count".into(),
        Json::Int(res.report.drc_count() as i64),
    );
    root.insert(
        "unrouted_count".into(),
        Json::Int(res.report.unrouted_count() as i64),
    );
    root.insert(
        "lint_count".into(),
        Json::Int(res.report.lint_warnings.len() as i64),
    );
    root.insert(
        "erc".into(),
        Json::Arr(res.report.erc_errors.iter().map(viol_to_json).collect()),
    );
    root.insert(
        "drc".into(),
        Json::Arr(res.report.drc_errors.iter().map(viol_to_json).collect()),
    );
    root.insert(
        "lint".into(),
        Json::Arr(res.report.lint_warnings.iter().map(viol_to_json).collect()),
    );
    root.insert("airwires".into(), Json::Arr(airwires_arr));
    root.insert("parts".into(), Json::Arr(parts_arr));
    root.insert("nets".into(), Json::Arr(nets_arr));
    Json::Obj(root).to_json_line()
}

fn build_error_json(msg: &str) -> String {
    let mut root = BTreeMap::new();
    root.insert("status".into(), Json::Str("error".into()));
    root.insert("clean".into(), Json::Bool(false));
    root.insert("summary".into(), Json::Str(format!("ERR_EVAL | {}", msg)));
    root.insert("error".into(), Json::Str(msg.into()));
    root.insert("part_count".into(), Json::Int(0));
    root.insert("net_count".into(), Json::Int(0));
    root.insert("vias".into(), Json::Int(0));
    root.insert("erc_count".into(), Json::Int(0));
    root.insert("drc_count".into(), Json::Int(0));
    root.insert("unrouted_count".into(), Json::Int(0));
    root.insert("lint_count".into(), Json::Int(0));
    root.insert("erc".into(), Json::Arr(Vec::new()));
    root.insert("drc".into(), Json::Arr(Vec::new()));
    root.insert("lint".into(), Json::Arr(Vec::new()));
    root.insert("airwires".into(), Json::Arr(Vec::new()));
    root.insert("parts".into(), Json::Arr(Vec::new()));
    root.insert("nets".into(), Json::Arr(Vec::new()));
    Json::Obj(root).to_json_line()
}

/// Evaluate a `.trc`, `.kicad_pcb`, or `.kicad_sch` source and return a deterministic UTF-8 JSON report.
pub fn eval_json(src: &str) -> String {
    match eval_any_source(src) {
        Ok((session, res)) => build_eval_json(&session, &res),
        Err(e) => build_error_json(&e.msg),
    }
}

#[inline(never)]
fn build_trace_error_json(msg: &str) -> String {
    let mut tr = TraceRecorder::new();
    let empty = BoardState::new();
    tr.emit_begin("");
    tr.emit_end(false, Some(msg), 0, &empty);
    tr.to_json_array_string()
}

/// Evaluate a `.trc`, `.kicad_pcb`, or `.kicad_sch` source with design-trace recording enabled
/// and return the deterministic step-by-step trace as a single UTF-8 JSON array (`[{...}, ...]`).
#[inline(never)]
pub fn trace_json_string(src: &str) -> String {
    let mut session = Session::new(None);
    session.enable_trace();
    let _ = session.eval(src, false, &[], RenderView::Both);
    session.trace_json_array().unwrap_or_else(|| "[]".into())
}

/// Lint a KiCad 6/7/8/9 `.kicad_pcb` source with optional `.kicad_pro` rules JSON.
pub fn lint_kicad_json(pcb_src: &str, pro_src: Option<&str>) -> String {
    let mut session = Session::new(None);
    match session.eval_kicad_with_rules(pcb_src, pro_src, None, false, &[], RenderView::Both) {
        Ok(res) => build_eval_json(&session, &res),
        Err(e) => build_error_json(&e.msg),
    }
}

/// Lint a KiCad 6/7/8/9 `.kicad_sch` schematic source and return a deterministic UTF-8 JSON report.
pub fn lint_kicad_sch_json(sch_src: &str) -> String {
    let mut session = Session::new(None);
    match session.eval_kicad_sch(sch_src, false, &[], RenderView::Schematic) {
        Ok(res) => build_eval_json(&session, &res),
        Err(e) => build_error_json(&e.msg),
    }
}

/// Render a `.trc`, `.kicad_pcb`, or `.kicad_sch` source to PNG bytes.
pub fn render_png_bytes(src: &str, view: RenderView) -> Result<Vec<u8>, CoreError> {
    let (session, res) = eval_any_source(src)?;
    render_png(&session.state, Some(&res.report), view)
}

/// Render a `.trc`, `.kicad_pcb`, or `.kicad_sch` source to an SVG string for the given view.
pub fn render_svg_view_string(src: &str, view: RenderView) -> Result<String, CoreError> {
    let (session, res) = eval_any_source(src)?;
    render_svg_view(&session.state, Some(&res.report), view)
}

/// Render a `.trc` or `.kicad_pcb` source to an SVG blueprint string.
pub fn render_svg_string(src: &str) -> Result<String, CoreError> {
    render_svg_view_string(src, RenderView::Both)
}

/// Render a `.trc`, `.kicad_pcb`, or `.kicad_sch` source to a schematic SVG string.
pub fn render_schematic_svg_string(src: &str) -> Result<String, CoreError> {
    render_svg_view_string(src, RenderView::Schematic)
}

/// Render a `.trc`, `.kicad_pcb`, or `.kicad_sch` source to a schematic PNG byte buffer.
pub fn render_schematic_png_bytes(src: &str) -> Result<Vec<u8>, CoreError> {
    render_png_bytes(src, RenderView::Schematic)
}

fn expand_panel_for_fab(
    state: &tracera_core::BoardState,
) -> Result<tracera_core::BoardState, CoreError> {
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

/// Export a `.trc` or `.kicad_pcb` source to a deterministic Gerber X2 + Excellon ZIP bundle.
/// Refuses unclean boards (`ERC/DRC/unrouted > 0`) unless `force == true`.
pub fn export_gerber_zip_bytes_with_force(src: &str, force: bool) -> Result<Vec<u8>, CoreError> {
    let (session, res) = eval_any_source(src)?;
    if !force && !res.report.is_clean() {
        return Err(CoreError::fmt(format_args!(
            "fab export refused (ERC={} DRC={} UNROUTED={}); fix errors or pass force=true",
            res.report.erc_count(),
            res.report.drc_count(),
            res.report.unrouted_count()
        )));
    }
    if session.state.panel.is_some() {
        let expanded = expand_panel_for_fab(&session.state)?;
        export_gerber_zip(&expanded, "board")
    } else {
        export_gerber_zip(&session.state, "board")
    }
}

/// Export a `.trc` or `.kicad_pcb` source to a deterministic Gerber X2 + Excellon ZIP bundle.
/// Strictly gated on clean verification (`ERC=0 DRC=0 UNROUTED=0`).
pub fn export_gerber_zip_bytes(src: &str) -> Result<Vec<u8>, CoreError> {
    export_gerber_zip_bytes_with_force(src, false)
}

/// Export a `.trc` or `.kicad_pcb` source to a KiCad 8 `.kicad_pcb` S-expression.
pub fn export_kicad_pcb_string(src: &str) -> Result<String, CoreError> {
    let (session, _res) = eval_any_source(src)?;
    if session.state.panel.is_some() {
        let expanded = expand_panel_for_fab(&session.state)?;
        export_kicad_pcb(&expanded)
    } else {
        export_kicad_pcb(&session.state)
    }
}

/// Export a `.trc`, `.kicad_pcb`, or `.kicad_sch` source to a KiCad 8.0.9 `.kicad_sch` S-expression.
pub fn export_kicad_sch_string(src: &str) -> Result<String, CoreError> {
    let (session, _res) = eval_any_source(src)?;
    export_kicad_sch(&session.state)
}

/// Export a `.trc`, `.kicad_pcb`, or `.kicad_sch` source to a SPICE3 / ngspice `.cir` netlist.
pub fn export_spice_string(src: &str) -> Result<String, CoreError> {
    let (session, _res) = eval_any_source(src)?;
    export_spice(&session.state)
}

// ============================================================================
// Pure `extern "C"` Linear-Memory WASM ABI
// ============================================================================

/// Allocate `len` zero-initialized bytes in linear memory (`align = 1`).
/// Returns `null` when `len == 0`, `len > isize::MAX`, or allocation fails.
#[no_mangle]
pub extern "C" fn tracera_alloc(len: usize) -> *mut u8 {
    catch_unwind(AssertUnwindSafe(|| {
        if len == 0 || len > isize::MAX as usize {
            return ptr::null_mut();
        }
        let mut v: Vec<u8> = Vec::new();
        if v.try_reserve_exact(len).is_err() {
            return ptr::null_mut();
        }
        v.resize(len, 0);
        let boxed: Box<[u8]> = v.into_boxed_slice();
        Box::into_raw(boxed) as *mut u8
    }))
    .unwrap_or(ptr::null_mut())
}

/// Free a buffer previously allocated by [`tracera_alloc`] or returned by a `tracera_*` entry point.
///
/// # Safety
/// `ptr` must either be null (or `len == 0`), or have been returned by [`tracera_alloc`] with the
/// exact same `len`, or unpacked from a `tracera_*` return value and freed at most once.
#[no_mangle]
pub unsafe extern "C" fn tracera_free(ptr: *mut u8, len: usize) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || len == 0 || len > isize::MAX as usize {
            return;
        }
        #[cfg(not(target_pointer_width = "32"))]
        {
            let addr = ptr as usize;
            if addr <= u32::MAX as usize {
                let _ = host64_handles::take(addr as u32);
                return;
            }
        }
        let slice = ptr::slice_from_raw_parts_mut(ptr, len);
        drop(Box::from_raw(slice));
    }));
}

/// Return the last error message from a binary/artifact entry point as packed `(ptr << 32) | len`,
/// or `0` if no error is recorded. Caller must free the returned buffer with [`tracera_free`].
#[no_mangle]
pub extern "C" fn tracera_last_error() -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        let msg = get_last_error();
        if msg.is_empty() {
            0
        } else {
            pack_bytes(msg.into_bytes())
        }
    }))
    .unwrap_or(0)
}

/// Evaluate `.trc` or `.kicad_pcb` UTF-8 input and return packed `(ptr << 32) | len` UTF-8 JSON.
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_eval_json(src_ptr: *const u8, src_len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let json = match catch_unwind(AssertUnwindSafe(|| match read_utf8_arg(src_ptr, src_len) {
            Ok(src) => eval_json(src),
            Err(e) => build_error_json(&e.msg),
        })) {
            Ok(s) => s,
            Err(_) => build_error_json("internal panic during tracera_eval_json"),
        };
        pack_bytes(json.into_bytes())
    }))
    .unwrap_or(0)
}

/// Lint a KiCad `.kicad_pcb` UTF-8 input with optional `.kicad_pro` UTF-8 input (`pro_ptr=0, pro_len=0`
/// to omit) and return packed `(ptr << 32) | len` UTF-8 JSON.
///
/// # Safety
/// `[pcb_ptr .. pcb_ptr + pcb_len]` and `[pro_ptr .. pro_ptr + pro_len]` must be valid readable
/// memory when their respective lengths are non-zero.
#[no_mangle]
pub unsafe extern "C" fn tracera_lint_kicad_json(
    pcb_ptr: *const u8,
    pcb_len: usize,
    pro_ptr: *const u8,
    pro_len: usize,
) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let json = match catch_unwind(AssertUnwindSafe(|| {
            let pcb = match read_utf8_arg(pcb_ptr, pcb_len) {
                Ok(s) => s,
                Err(e) => return build_error_json(&e.msg),
            };
            let pro = match read_opt_utf8_arg(pro_ptr, pro_len) {
                Ok(p) => p,
                Err(e) => return build_error_json(&e.msg),
            };
            lint_kicad_json(pcb, pro)
        })) {
            Ok(s) => s,
            Err(_) => build_error_json("internal panic during tracera_lint_kicad_json"),
        };
        pack_bytes(json.into_bytes())
    }))
    .unwrap_or(0)
}

/// Render `.trc` or `.kicad_pcb` UTF-8 input to PNG bytes (`0=both, 1=layers, 2=top, 3=bottom, 4=in1, 5=in2`).
/// Returns packed `(ptr << 32) | len`, or `0` on error (see [`tracera_last_error`]).
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_render_png(
    src_ptr: *const u8,
    src_len: usize,
    view_code: u32,
) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let res = catch_unwind(AssertUnwindSafe(|| {
            let src = read_utf8_arg(src_ptr, src_len)?;
            let view = view_from_code(view_code)?;
            render_png_bytes(src, view)
        }));
        match res {
            Ok(Ok(bytes)) => pack_bytes(bytes),
            Ok(Err(e)) => {
                set_last_error(e.msg);
                0
            }
            Err(_) => {
                set_last_error("internal panic during tracera_render_png");
                0
            }
        }
    }))
    .unwrap_or(0)
}

/// Render `.trc` or `.kicad_pcb` UTF-8 input to an SVG string.
/// Returns packed `(ptr << 32) | len`, or `0` on error (see [`tracera_last_error`]).
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_render_svg(src_ptr: *const u8, src_len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let res = catch_unwind(AssertUnwindSafe(|| {
            let src = read_utf8_arg(src_ptr, src_len)?;
            render_svg_string(src)
        }));
        match res {
            Ok(Ok(svg)) => pack_bytes(svg.into_bytes()),
            Ok(Err(e)) => {
                set_last_error(e.msg);
                0
            }
            Err(_) => {
                set_last_error("internal panic during tracera_render_svg");
                0
            }
        }
    }))
    .unwrap_or(0)
}

/// Export `.trc` or `.kicad_pcb` UTF-8 input to a deterministic Gerber X2 + Excellon ZIP bundle.
/// Returns packed `(ptr << 32) | len`, or `0` on error (see [`tracera_last_error`]).
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_export_gerber_zip(src_ptr: *const u8, src_len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let res = catch_unwind(AssertUnwindSafe(|| {
            let src = read_utf8_arg(src_ptr, src_len)?;
            export_gerber_zip_bytes(src)
        }));
        match res {
            Ok(Ok(bytes)) => pack_bytes(bytes),
            Ok(Err(e)) => {
                set_last_error(e.msg);
                0
            }
            Err(_) => {
                set_last_error("internal panic during tracera_export_gerber_zip");
                0
            }
        }
    }))
    .unwrap_or(0)
}

/// Export `.trc` or `.kicad_pcb` UTF-8 input to a deterministic Gerber X2 + Excellon ZIP bundle
/// with explicit `force` override (`force == 0` gates unclean boards; non-zero overrides).
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_export_gerber_zip_force(
    src_ptr: *const u8,
    src_len: usize,
    force: u32,
) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let res = catch_unwind(AssertUnwindSafe(|| {
            let src = read_utf8_arg(src_ptr, src_len)?;
            export_gerber_zip_bytes_with_force(src, force != 0)
        }));
        match res {
            Ok(Ok(bytes)) => pack_bytes(bytes),
            Ok(Err(e)) => {
                set_last_error(e.msg);
                0
            }
            Err(_) => {
                set_last_error("internal panic during tracera_export_gerber_zip_force");
                0
            }
        }
    }))
    .unwrap_or(0)
}

/// Export `.trc` or `.kicad_pcb` UTF-8 input to a KiCad 8 `.kicad_pcb` S-expression.
/// Returns packed `(ptr << 32) | len`, or `0` on error (see [`tracera_last_error`]).
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_export_kicad_pcb(src_ptr: *const u8, src_len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let res = catch_unwind(AssertUnwindSafe(|| {
            let src = read_utf8_arg(src_ptr, src_len)?;
            export_kicad_pcb_string(src)
        }));
        match res {
            Ok(Ok(pcb)) => pack_bytes(pcb.into_bytes()),
            Ok(Err(e)) => {
                set_last_error(e.msg);
                0
            }
            Err(_) => {
                set_last_error("internal panic during tracera_export_kicad_pcb");
                0
            }
        }
    }))
    .unwrap_or(0)
}

/// Render `.trc`, `.kicad_pcb`, or `.kicad_sch` UTF-8 input to a schematic SVG string.
/// Works in both Phase-1 circuit-only mode (no `board(...)`) and Phase-2 PCB mode.
/// Returns packed `(ptr << 32) | len`, or `0` on error (see [`tracera_last_error`]).
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_render_schematic_svg(src_ptr: *const u8, src_len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let res = catch_unwind(AssertUnwindSafe(|| {
            let src = read_utf8_arg(src_ptr, src_len)?;
            render_schematic_svg_string(src)
        }));
        match res {
            Ok(Ok(svg)) => pack_bytes(svg.into_bytes()),
            Ok(Err(e)) => {
                set_last_error(e.msg);
                0
            }
            Err(_) => {
                set_last_error("internal panic during tracera_render_schematic_svg");
                0
            }
        }
    }))
    .unwrap_or(0)
}

/// Render `.trc`, `.kicad_pcb`, or `.kicad_sch` UTF-8 input to a schematic PNG byte buffer.
/// Works in both Phase-1 circuit-only mode (no `board(...)`) and Phase-2 PCB mode.
/// Returns packed `(ptr << 32) | len`, or `0` on error (see [`tracera_last_error`]).
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_render_schematic_png(src_ptr: *const u8, src_len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let res = catch_unwind(AssertUnwindSafe(|| {
            let src = read_utf8_arg(src_ptr, src_len)?;
            render_schematic_png_bytes(src)
        }));
        match res {
            Ok(Ok(bytes)) => pack_bytes(bytes),
            Ok(Err(e)) => {
                set_last_error(e.msg);
                0
            }
            Err(_) => {
                set_last_error("internal panic during tracera_render_schematic_png");
                0
            }
        }
    }))
    .unwrap_or(0)
}

/// Export `.trc`, `.kicad_pcb`, or `.kicad_sch` UTF-8 input to a KiCad 8.0.9 `.kicad_sch` S-expression.
/// Returns packed `(ptr << 32) | len`, or `0` on error (see [`tracera_last_error`]).
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_export_kicad_sch(src_ptr: *const u8, src_len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let res = catch_unwind(AssertUnwindSafe(|| {
            let src = read_utf8_arg(src_ptr, src_len)?;
            export_kicad_sch_string(src)
        }));
        match res {
            Ok(Ok(sch)) => pack_bytes(sch.into_bytes()),
            Ok(Err(e)) => {
                set_last_error(e.msg);
                0
            }
            Err(_) => {
                set_last_error("internal panic during tracera_export_kicad_sch");
                0
            }
        }
    }))
    .unwrap_or(0)
}

/// Export `.trc`, `.kicad_pcb`, or `.kicad_sch` UTF-8 input to a SPICE3 / ngspice `.cir` netlist.
/// Returns packed `(ptr << 32) | len`, or `0` on error (see [`tracera_last_error`]).
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_export_spice(src_ptr: *const u8, src_len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let res = catch_unwind(AssertUnwindSafe(|| {
            let src = read_utf8_arg(src_ptr, src_len)?;
            export_spice_string(src)
        }));
        match res {
            Ok(Ok(cir)) => pack_bytes(cir.into_bytes()),
            Ok(Err(e)) => {
                set_last_error(e.msg);
                0
            }
            Err(_) => {
                set_last_error("internal panic during tracera_export_spice");
                0
            }
        }
    }))
    .unwrap_or(0)
}

/// Lint a KiCad 6/7/8/9 `.kicad_sch` UTF-8 input and return packed `(ptr << 32) | len` UTF-8 JSON.
///
/// # Safety
/// `[sch_ptr .. sch_ptr + sch_len]` must be valid readable memory (or `sch_len == 0`).
#[no_mangle]
pub unsafe extern "C" fn tracera_lint_kicad_sch_json(sch_ptr: *const u8, sch_len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let json = match catch_unwind(AssertUnwindSafe(|| match read_utf8_arg(sch_ptr, sch_len) {
            Ok(sch) => lint_kicad_sch_json(sch),
            Err(e) => build_error_json(&e.msg),
        })) {
            Ok(s) => s,
            Err(_) => build_error_json("internal panic during tracera_lint_kicad_sch_json"),
        };
        pack_bytes(json.into_bytes())
    }))
    .unwrap_or(0)
}

/// Evaluate `.trc`, `.kicad_pcb`, or `.kicad_sch` UTF-8 input with design-trace recording enabled
/// and return packed `(ptr << 32) | len` UTF-8 JSON array (`[{...}, ...]`).
///
/// # Safety
/// `[src_ptr .. src_ptr + src_len]` must be valid readable memory (or `src_len == 0`).
#[inline(never)]
#[no_mangle]
pub unsafe extern "C" fn tracera_trace_json(src_ptr: *const u8, src_len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        clear_last_error();
        let json = match catch_unwind(AssertUnwindSafe(|| match read_utf8_arg(src_ptr, src_len) {
            Ok(src) => trace_json_string(src),
            Err(e) => build_trace_error_json(&e.msg),
        })) {
            Ok(s) => s,
            Err(_) => build_trace_error_json("internal panic during tracera_trace_json"),
        };
        pack_bytes(json.into_bytes())
    }))
    .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tracera_mcp::json::parse_json;

    const SIMPLE_TRC: &str = r#"
board(25, 20) | corner_radius(1.5) | teardrops()
J1 = header(1, 3) | pins(1="3V3", 2="GND", 3="SIG") | dnp() | edge("west", inset=3.0)
R1 = res("0603", "10k") | lcsc("C25804") | near(J1.SIG, gap=1.5, side="east")
C1 = cap("0603", "100nF") | lcsc("C14663") | near(J1["3V3"], gap=1.5, side="east")
net("3V3", [J1["3V3"], C1.1]) | class(current=1.0) | power_source()
net("SIG", [J1.SIG, R1.1])
net("GND", [J1.GND, C1.2, R1.2])
pour("GND", layer="bottom")
legalize()
autoroute()
"#;

    const PNG_MAGIC: &[u8; 8] = b"\x89PNG\r\n\x1a\n";
    const ZIP_MAGIC: &[u8; 4] = b"PK\x03\x04";

    /// Helper mirroring the JS/TS linear-memory unpack + free sequence.
    fn take_packed(packed: u64) -> Vec<u8> {
        if packed == 0 {
            return Vec::new();
        }
        let hi = (packed >> 32) as u32;
        let len = (packed & 0xFFFF_FFFF) as usize;
        #[cfg(target_pointer_width = "32")]
        {
            let ptr = hi as usize as *mut u8;
            let bytes = unsafe { slice::from_raw_parts(ptr, len) }.to_vec();
            unsafe { tracera_free(ptr, len) };
            bytes
        }
        #[cfg(not(target_pointer_width = "32"))]
        {
            let buf = host64_handles::take(hi).expect("valid packed handle");
            assert_eq!(buf.len(), len);
            buf.into_vec()
        }
    }

    fn alloc_copy(bytes: &[u8]) -> (*mut u8, usize) {
        let len = bytes.len();
        let ptr = tracera_alloc(len);
        if len > 0 {
            assert!(!ptr.is_null());
            unsafe {
                ptr::copy_nonoverlapping(bytes.as_ptr(), ptr, len);
            }
        }
        (ptr, len)
    }

    #[test]
    fn test_alloc_free_lifecycle_and_zero_len() {
        assert!(tracera_alloc(0).is_null());
        unsafe { tracera_free(ptr::null_mut(), 0) };
        unsafe { tracera_free(ptr::null_mut(), 16) };

        let (p, n) = alloc_copy(b"tracera-wasm");
        let read_back = unsafe { slice::from_raw_parts(p, n) };
        assert_eq!(read_back, b"tracera-wasm");
        unsafe { tracera_free(p, n) };
    }

    #[test]
    fn test_ffi_eval_json_trc_clean_board() {
        let (ptr, len) = alloc_copy(SIMPLE_TRC.as_bytes());
        let packed = unsafe { tracera_eval_json(ptr, len) };
        unsafe { tracera_free(ptr, len) };

        let raw = take_packed(packed);
        let text = String::from_utf8(raw).expect("valid UTF-8 JSON");
        let val = parse_json(&text).expect("valid JSON");

        assert_eq!(val.get("status").and_then(Json::as_str), Some("ok"));
        assert_eq!(val.get("clean").and_then(Json::as_bool), Some(true));
        assert!(
            val.get("summary")
                .and_then(Json::as_str)
                .unwrap_or("")
                .contains("ERC=0 DRC=0 UNROUTED=0"),
            "unexpected summary: {}",
            text
        );
        assert_eq!(val.get("erc").and_then(Json::as_arr).map(<[_]>::len), Some(0));
        assert_eq!(val.get("drc").and_then(Json::as_arr).map(<[_]>::len), Some(0));
        assert!(val.get("lint").and_then(Json::as_arr).is_some());
        assert_eq!(
            val.get("airwires").and_then(Json::as_arr).map(<[_]>::len),
            Some(0)
        );
        assert_eq!(
            val.get("parts").and_then(Json::as_arr).map(<[_]>::len),
            Some(3)
        );
        assert_eq!(
            val.get("nets").and_then(Json::as_arr).map(<[_]>::len),
            Some(3)
        );
    }

    #[test]
    fn test_ffi_export_kicad_and_lint_kicad_json_with_pro() {
        // Export .kicad_pcb from SIMPLE_TRC via FFI
        let (trc_ptr, trc_len) = alloc_copy(SIMPLE_TRC.as_bytes());
        let kpcb_packed = unsafe { tracera_export_kicad_pcb(trc_ptr, trc_len) };
        unsafe { tracera_free(trc_ptr, trc_len) };
        assert_ne!(kpcb_packed, 0, "kicad export failed");

        let kpcb_bytes = take_packed(kpcb_packed);
        let kpcb_str = String::from_utf8(kpcb_bytes.clone()).expect("valid UTF-8 kicad_pcb");
        assert!(kpcb_str.starts_with("(kicad_pcb"));
        assert!(kpcb_str.contains("(version 20240108)"));

        // Lint exported .kicad_pcb WITHOUT .kicad_pro
        let (pcb_ptr, pcb_len) = alloc_copy(&kpcb_bytes);
        let lint_packed = unsafe { tracera_lint_kicad_json(pcb_ptr, pcb_len, ptr::null(), 0) };
        let lint_text = String::from_utf8(take_packed(lint_packed)).unwrap();
        let lint_val = parse_json(&lint_text).expect("valid lint JSON");
        assert_eq!(lint_val.get("status").and_then(Json::as_str), Some("ok"));
        assert_eq!(lint_val.get("clean").and_then(Json::as_bool), Some(true));
        assert_eq!(
            lint_val.get("parts").and_then(Json::as_arr).map(<[_]>::len),
            Some(3)
        );

        // Lint exported .kicad_pcb WITH .kicad_pro rules override
        let pro_json = r#"{"board":{"design_settings":{"rules":{"min_track_width":0.15,"min_clearance":0.15}}}}"#;
        let (pro_ptr, pro_len) = alloc_copy(pro_json.as_bytes());
        let lint_pro_packed =
            unsafe { tracera_lint_kicad_json(pcb_ptr, pcb_len, pro_ptr, pro_len) };
        unsafe {
            tracera_free(pro_ptr, pro_len);
            tracera_free(pcb_ptr, pcb_len);
        }
        let lint_pro_text = String::from_utf8(take_packed(lint_pro_packed)).unwrap();
        let lint_pro_val = parse_json(&lint_pro_text).expect("valid lint+pro JSON");
        assert_eq!(lint_pro_val.get("status").and_then(Json::as_str), Some("ok"));
        assert_eq!(lint_pro_val.get("clean").and_then(Json::as_bool), Some(true));
    }

    #[test]
    fn test_ffi_render_png_all_views_for_trc_and_kicad_pcb() {
        let kpcb = export_kicad_pcb_string(SIMPLE_TRC).expect("export kicad_pcb");

        for src in [SIMPLE_TRC, kpcb.as_str()] {
            let (ptr, len) = alloc_copy(src.as_bytes());
            for view_code in 0u32..=3 {
                let packed = unsafe { tracera_render_png(ptr, len, view_code) };
                assert_ne!(
                    packed,
                    0,
                    "render_png failed for view_code={}: {}",
                    view_code,
                    String::from_utf8_lossy(&take_packed(tracera_last_error()))
                );
                let png = take_packed(packed);
                assert!(png.len() > 64, "PNG too small");
                assert_eq!(&png[..8], PNG_MAGIC, "invalid PNG magic header");
            }
            unsafe { tracera_free(ptr, len) };
        }
    }

    #[test]
    fn test_ffi_render_svg_for_trc_and_kicad_pcb() {
        let kpcb = export_kicad_pcb_string(SIMPLE_TRC).expect("export kicad_pcb");

        for src in [SIMPLE_TRC, kpcb.as_str()] {
            let (ptr, len) = alloc_copy(src.as_bytes());
            let packed = unsafe { tracera_render_svg(ptr, len) };
            unsafe { tracera_free(ptr, len) };
            assert_ne!(packed, 0, "render_svg failed");
            let svg = String::from_utf8(take_packed(packed)).expect("valid UTF-8 SVG");
            assert!(svg.starts_with("<svg "), "SVG must start with <svg");
            assert!(svg.contains("</svg>"));
        }
    }

    #[test]
    fn test_ffi_export_gerber_zip_deterministic_for_trc_and_kicad_pcb() {
        let (ptr, len) = alloc_copy(SIMPLE_TRC.as_bytes());
        let p1 = unsafe { tracera_export_gerber_zip(ptr, len) };
        let p2 = unsafe { tracera_export_gerber_zip(ptr, len) };
        unsafe { tracera_free(ptr, len) };

        let zip1 = take_packed(p1);
        let zip2 = take_packed(p2);
        assert!(zip1.len() > 100);
        assert_eq!(&zip1[..4], ZIP_MAGIC, "invalid ZIP magic header");
        assert_eq!(zip1, zip2, "WASM Gerber ZIP export must be byte-deterministic");
        let zip_lossy = String::from_utf8_lossy(&zip1);
        assert!(zip_lossy.contains("board.GTL"));
        assert!(zip_lossy.contains("board-PTH.drl"));

        // Also works on .kicad_pcb input
        let kpcb = export_kicad_pcb_string(SIMPLE_TRC).unwrap();
        let (kptr, klen) = alloc_copy(kpcb.as_bytes());
        let kp = unsafe { tracera_export_gerber_zip(kptr, klen) };
        unsafe { tracera_free(kptr, klen) };
        let kzip = take_packed(kp);
        assert_eq!(&kzip[..4], ZIP_MAGIC);
    }

    #[test]
    fn test_ffi_error_handling_invalid_inputs() {
        // 1. Invalid .trc syntax in tracera_eval_json -> JSON status="error"
        let bad_trc = b"board(25, 20) | nonexistent_fn(123)";
        let (p, n) = alloc_copy(bad_trc);
        let packed = unsafe { tracera_eval_json(p, n) };
        unsafe { tracera_free(p, n) };
        let txt = String::from_utf8(take_packed(packed)).unwrap();
        let val = parse_json(&txt).expect("error response must be valid JSON");
        assert_eq!(val.get("status").and_then(Json::as_str), Some("error"));
        assert_eq!(val.get("clean").and_then(Json::as_bool), Some(false));
        assert!(val.get("error").and_then(Json::as_str).is_some());

        // 2. Invalid UTF-8 bytes in tracera_eval_json -> JSON status="error"
        let bad_utf8: &[u8] = &[0xFF, 0xFE, 0xFD];
        let (p, n) = alloc_copy(bad_utf8);
        let packed = unsafe { tracera_eval_json(p, n) };
        unsafe { tracera_free(p, n) };
        let txt = String::from_utf8(take_packed(packed)).unwrap();
        let val = parse_json(&txt).unwrap();
        assert_eq!(val.get("status").and_then(Json::as_str), Some("error"));
        assert!(val
            .get("error")
            .and_then(Json::as_str)
            .unwrap_or("")
            .contains("UTF-8"));

        // 3. Invalid .kicad_pcb in tracera_lint_kicad_json -> JSON status="error"
        let bad_kicad = b"(kicad_pcb (broken";
        let (p, n) = alloc_copy(bad_kicad);
        let packed = unsafe { tracera_lint_kicad_json(p, n, ptr::null(), 0) };
        unsafe { tracera_free(p, n) };
        let txt = String::from_utf8(take_packed(packed)).unwrap();
        let val = parse_json(&txt).unwrap();
        assert_eq!(val.get("status").and_then(Json::as_str), Some("error"));

        // 4. Invalid view_code in tracera_render_png -> returns 0 + sets tracera_last_error
        let (p, n) = alloc_copy(SIMPLE_TRC.as_bytes());
        let packed = unsafe { tracera_render_png(p, n, 99) };
        unsafe { tracera_free(p, n) };
        assert_eq!(packed, 0);
        let err = String::from_utf8(take_packed(tracera_last_error())).unwrap();
        assert!(err.contains("invalid view_code"), "err={}", err);

        // 5. Empty board (no outline) in render_svg / export_gerber_zip / export_kicad_pcb -> 0 + last_error
        let packed = unsafe { tracera_render_svg(ptr::null(), 0) };
        assert_eq!(packed, 0);
        assert!(!take_packed(tracera_last_error()).is_empty());

        let packed = unsafe { tracera_export_gerber_zip(ptr::null(), 0) };
        assert_eq!(packed, 0);
        assert!(!take_packed(tracera_last_error()).is_empty());

        let packed = unsafe { tracera_export_kicad_pcb(ptr::null(), 0) };
        assert_eq!(packed, 0);
        assert!(!take_packed(tracera_last_error()).is_empty());

        // 6. Null pointer with non-zero length -> graceful error, zero crash
        let packed = unsafe { tracera_eval_json(ptr::null(), 10) };
        let txt = String::from_utf8(take_packed(packed)).unwrap();
        let val = parse_json(&txt).unwrap();
        assert_eq!(val.get("status").and_then(Json::as_str), Some("error"));
    }

    #[test]
    fn test_ffi_eval_json_fail_verify_reports_airwires_and_violations() {
        let unrouted_trc = r#"
board(20, 15)
R1 = res("0603", "10k") | at(5, 7.5)
R2 = res("0603", "10k") | at(15, 7.5)
net("SIG", [R1.1, R2.1])
"#;
        let (p, n) = alloc_copy(unrouted_trc.as_bytes());
        let packed = unsafe { tracera_eval_json(p, n) };
        unsafe { tracera_free(p, n) };
        let txt = String::from_utf8(take_packed(packed)).unwrap();
        let val = parse_json(&txt).unwrap();
        assert_eq!(val.get("status").and_then(Json::as_str), Some("fail_verify"));
        assert_eq!(val.get("clean").and_then(Json::as_bool), Some(false));
        assert!(
            val.get("airwires")
                .and_then(Json::as_arr)
                .map(<[_]>::len)
                .unwrap_or(0)
                >= 1,
            "expected at least 1 unrouted airwire: {}",
            txt
        );
    }

    #[test]
    fn test_ffi_eval_json_accepts_kicad_pcb_directly_and_free_packed_handle() {
        let kpcb = export_kicad_pcb_string(SIMPLE_TRC).unwrap();
        let (p, n) = alloc_copy(kpcb.as_bytes());
        let packed = unsafe { tracera_eval_json(p, n) };
        unsafe { tracera_free(p, n) };
        let txt = String::from_utf8(take_packed(packed)).unwrap();
        let val = parse_json(&txt).unwrap();
        assert_eq!(val.get("status").and_then(Json::as_str), Some("ok"));
        assert_eq!(val.get("clean").and_then(Json::as_bool), Some(true));

        // Verify direct tracera_free on a packed output buffer works cleanly AND double-free is safe
        let (p2, n2) = alloc_copy(SIMPLE_TRC.as_bytes());
        let packed2 = unsafe { tracera_eval_json(p2, n2) };
        unsafe { tracera_free(p2, n2) };
        let ptr2 = ((packed2 >> 32) as usize) as *mut u8;
        let len2 = (packed2 & 0xFFFF_FFFF) as usize;
        unsafe { tracera_free(ptr2, len2) };
        // Double-free & invalid handle on 64-bit host must NOT segfault/UB
        unsafe { tracera_free(ptr2, len2) };
        unsafe { tracera_free(ptr::dangling_mut::<u8>(), 16) };
        unsafe { tracera_free(ptr::dangling_mut::<u8>(), (isize::MAX as usize) + 1) };
    }

    #[test]
    fn test_ffi_bounds_guards_and_4l_views_and_json_fields() {
        // 1. Oversized allocation (> isize::MAX) returns null without panicking across extern "C"
        assert!(tracera_alloc((isize::MAX as usize) + 1).is_null());

        // 2. read_utf8_arg rejects len > isize::MAX and address wraparound cleanly
        let dummy = b"board(20, 20)";
        let p_big = unsafe { tracera_eval_json(dummy.as_ptr(), (isize::MAX as usize) + 1) };
        let txt_big = String::from_utf8(take_packed(p_big)).unwrap();
        let val_big = parse_json(&txt_big).unwrap();
        assert_eq!(val_big.get("status").and_then(Json::as_str), Some("error"));

        let p_wrap = unsafe { tracera_eval_json(usize::MAX as *const u8, 16) };
        let txt_wrap = String::from_utf8(take_packed(p_wrap)).unwrap();
        let val_wrap = parse_json(&txt_wrap).unwrap();
        assert_eq!(val_wrap.get("status").and_then(Json::as_str), Some("error"));

        // 3. 4L board emits layers=4, stackup, and supports view_code 4 (in1) and 5 (in2)
        let trc_4l = r#"
board(20, 15, rules="jlcpcb_4l", layers=4)
R1 = res("0603", "10k") | at(6, 7.5)
R2 = res("0603", "10k") | at(14, 7.5)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
pour("GND", layer="in1")
autoroute()
"#;
        let (ptr, len) = alloc_copy(trc_4l.as_bytes());
        let packed = unsafe { tracera_eval_json(ptr, len) };
        let txt = String::from_utf8(take_packed(packed)).unwrap();
        let val = parse_json(&txt).unwrap();
        assert_eq!(val.get("layers"), Some(&Json::Int(4)));
        assert!(val.get("stackup").and_then(Json::as_str).is_some());

        for view_code in [4u32, 5u32, 6u32] {
            let p_png = unsafe { tracera_render_png(ptr, len, view_code) };
            assert_ne!(p_png, 0, "4L view_code={} failed", view_code);
            let png = take_packed(p_png);
            assert_eq!(&png[..8], PNG_MAGIC);
        }
        unsafe { tracera_free(ptr, len) };
    }

    #[test]
    fn test_ffi_phase1_circuit_mode_and_five_schematic_exports() {
        let phase1_trc = r#"
J1 = header(1, 3) | pins(1="3V3", 2="GND", 3="SIG")
R1 = res("0603", "10k") | lcsc("C25804")
C1 = cap("0603", "100nF") | lcsc("C14663")
net("3V3", [J1["3V3"], C1.1]) | power_source()
net("SIG", [J1.SIG, R1.1])
net("GND", [J1.GND, C1.2, R1.2])
"#;
        let (ptr, len) = alloc_copy(phase1_trc.as_bytes());

        // 1. eval_json in Phase-1 circuit mode (outline is None)
        let eval_packed = unsafe { tracera_eval_json(ptr, len) };
        let eval_txt = String::from_utf8(take_packed(eval_packed)).unwrap();
        let eval_val = parse_json(&eval_txt).expect("valid Phase-1 JSON");
        assert_eq!(eval_val.get("status").and_then(Json::as_str), Some("ok"));
        assert_eq!(eval_val.get("mode").and_then(Json::as_str), Some("circuit"));
        assert_eq!(eval_val.get("clean").and_then(Json::as_bool), Some(true));
        assert_eq!(eval_val.get("layers"), Some(&Json::Int(0)));
        assert_eq!(eval_val.get("stackup").and_then(Json::as_str), Some("none"));
        assert_eq!(eval_val.get("part_count"), Some(&Json::Int(3)));
        assert_eq!(eval_val.get("net_count"), Some(&Json::Int(3)));
        for net_obj in eval_val.get("nets").and_then(Json::as_arr).unwrap() {
            assert_eq!(net_obj.get("unrouted"), Some(&Json::Int(0)));
        }

        // 2. view_code = 6 on tracera_render_png works in Phase-1 (without board(...))
        let png_v6_packed = unsafe { tracera_render_png(ptr, len, 6) };
        assert_ne!(png_v6_packed, 0, "view_code=6 failed on Phase-1");
        let png_v6 = take_packed(png_v6_packed);
        assert_eq!(&png_v6[..8], PNG_MAGIC);

        // 3. tracera_render_schematic_svg
        let sch_svg_packed = unsafe { tracera_render_schematic_svg(ptr, len) };
        assert_ne!(sch_svg_packed, 0, "tracera_render_schematic_svg failed");
        let sch_svg = String::from_utf8(take_packed(sch_svg_packed)).unwrap();
        assert!(sch_svg.starts_with("<svg "));
        assert!(sch_svg.contains("</svg>"));

        // 4. tracera_render_schematic_png matches view_code=6 PNG bytes
        let sch_png_packed = unsafe { tracera_render_schematic_png(ptr, len) };
        assert_ne!(sch_png_packed, 0, "tracera_render_schematic_png failed");
        let sch_png = take_packed(sch_png_packed);
        assert_eq!(&sch_png[..8], PNG_MAGIC);
        assert_eq!(sch_png, png_v6);

        // 5. tracera_export_kicad_sch
        let ksch_packed = unsafe { tracera_export_kicad_sch(ptr, len) };
        assert_ne!(ksch_packed, 0, "tracera_export_kicad_sch failed");
        let ksch_bytes = take_packed(ksch_packed);
        let ksch_str = String::from_utf8(ksch_bytes.clone()).unwrap();
        assert!(ksch_str.starts_with("(kicad_sch"));
        assert!(ksch_str.contains("(version 20231120)"));

        // 6. tracera_export_spice
        let spice_packed = unsafe { tracera_export_spice(ptr, len) };
        assert_ne!(spice_packed, 0, "tracera_export_spice failed");
        let spice_str = String::from_utf8(take_packed(spice_packed)).unwrap();
        assert!(spice_str.starts_with("* Tracera SPICE3 Netlist:"));
        assert!(spice_str.trim_end().ends_with(".end"));

        unsafe { tracera_free(ptr, len) };

        // 7. tracera_lint_kicad_sch_json on exported .kicad_sch
        let (sptr, slen) = alloc_copy(&ksch_bytes);
        let lint_packed = unsafe { tracera_lint_kicad_sch_json(sptr, slen) };
        let lint_txt = String::from_utf8(take_packed(lint_packed)).unwrap();
        let lint_val = parse_json(&lint_txt).expect("valid kicad_sch lint JSON");
        assert_eq!(lint_val.get("status").and_then(Json::as_str), Some("ok"));
        assert_eq!(lint_val.get("mode").and_then(Json::as_str), Some("circuit"));
        assert_eq!(lint_val.get("layers"), Some(&Json::Int(0)));
        assert_eq!(lint_val.get("part_count"), Some(&Json::Int(3)));

        // Also render_svg_view_string works directly on .kicad_sch with RenderView::Schematic
        let from_ksch_svg = render_svg_view_string(&ksch_str, RenderView::Schematic).unwrap();
        assert!(from_ksch_svg.starts_with("<svg "));

        unsafe { tracera_free(sptr, slen) };

        // 8. Error handling on new FFI entry points (malformed .kicad_sch & null ptr)
        let bad_sch = b"(kicad_sch (broken";
        let (bptr, blen) = alloc_copy(bad_sch);
        let bad_lint_packed = unsafe { tracera_lint_kicad_sch_json(bptr, blen) };
        unsafe { tracera_free(bptr, blen) };
        let bad_lint_txt = String::from_utf8(take_packed(bad_lint_packed)).unwrap();
        let bad_lint_val = parse_json(&bad_lint_txt).unwrap();
        assert_eq!(bad_lint_val.get("status").and_then(Json::as_str), Some("error"));

        assert_eq!(unsafe { tracera_render_schematic_svg(ptr::null(), 8) }, 0);
        assert!(!take_packed(tracera_last_error()).is_empty());
        assert_eq!(unsafe { tracera_render_schematic_png(ptr::null(), 8) }, 0);
        assert!(!take_packed(tracera_last_error()).is_empty());
        assert_eq!(unsafe { tracera_export_kicad_sch(ptr::null(), 8) }, 0);
        assert!(!take_packed(tracera_last_error()).is_empty());
        assert_eq!(unsafe { tracera_export_spice(ptr::null(), 8) }, 0);
        assert!(!take_packed(tracera_last_error()).is_empty());

        // 9. Phase-1 violation target metadata (refdes/pad_id/net) emitted in JSON
        let bad_circuit = r#"
R1 = res("0603", "10k")
D1 = led("0603", "red")
net("5V", [D1.A]) | power_source()
net("GND", [D1.K, R1.1, R1.2])
"#;
        let bad_eval = eval_json(bad_circuit);
        let bad_val = parse_json(&bad_eval).unwrap();
        let lint_arr = bad_val.get("lint").and_then(Json::as_arr).unwrap();
        assert!(
            lint_arr
                .iter()
                .any(|v| v.get("refdes").and_then(Json::as_str) == Some("D1")),
            "expected LED lint violation with refdes='D1', got: {}",
            bad_eval
        );
    }

    #[test]
    fn test_v2_view_codes_in3_through_in6() {
        assert_eq!(view_from_code(0).unwrap(), RenderView::Both);
        assert_eq!(view_from_code(1).unwrap(), RenderView::Layers);
        assert_eq!(view_from_code(2).unwrap(), RenderView::Top);
        assert_eq!(view_from_code(3).unwrap(), RenderView::Bottom);
        assert_eq!(view_from_code(4).unwrap(), RenderView::In1);
        assert_eq!(view_from_code(5).unwrap(), RenderView::In2);
        assert_eq!(view_from_code(6).unwrap(), RenderView::Schematic);
        assert_eq!(view_from_code(7).unwrap(), RenderView::In3);
        assert_eq!(view_from_code(8).unwrap(), RenderView::In4);
        assert_eq!(view_from_code(9).unwrap(), RenderView::In5);
        assert_eq!(view_from_code(10).unwrap(), RenderView::In6);
        assert!(view_from_code(11).is_err());
    }

    #[test]
    fn test_r4_wasm_fab_gate_panel_expand_and_fractional_rot_deg() {
        // 1. Unclean board refused by default strict Gerber ZIP export, allowed with force=1
        let dirty = "board(20, 15)\nR1 = res(\"0603\", \"10k\") | at(5, 7.5) | rot(45.5)\nR2 = res(\"0603\", \"10k\") | at(15, 7.5)\nnet(\"SIG\", [R1.1, R2.1])\n";
        let (p, n) = alloc_copy(dirty.as_bytes());
        assert_eq!(unsafe { tracera_export_gerber_zip(p, n) }, 0);
        let err = String::from_utf8(take_packed(tracera_last_error())).unwrap();
        assert!(err.contains("refused"), "err={}", err);
        let forced = unsafe { tracera_export_gerber_zip_force(p, n, 1) };
        assert_ne!(forced, 0, "force=1 must override Gerber ZIP gate");
        assert_eq!(&take_packed(forced)[..4], ZIP_MAGIC);

        // 2. Exact fractional rot_deg (45.5, NOT truncated to 45)
        let ej = String::from_utf8(take_packed(unsafe { tracera_eval_json(p, n) })).unwrap();
        unsafe { tracera_free(p, n) };
        assert!(
            ej.contains("\"rot_deg\":45.5"),
            "expected exact fractional rot_deg 45.5, got: {}",
            ej
        );

        // 3. Panelized clean board expands panel in both Gerber ZIP and KiCad PCB exports
        let panel_src = r#"
board(15, 16, rules="jlcpcb_2l")
R1 = res("0603", "1k") | at(5, 8)
R2 = res("0603", "1k") | at(10, 8)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2]) | power_source()
pour("GND", layer="bottom", clearance=0.25, thermal=true)
autoroute()
panelize(cols=2, rows=2, style="mousebite", rail=5.0, gap=2.0)
"#;
        let zip = export_gerber_zip_bytes(panel_src).expect("clean mousebite panel exports ZIP");
        let zip_lossy = String::from_utf8_lossy(&zip);
        assert!(zip_lossy.contains("board-NPTH.drl"), "expected mousebite NPTH drills in panel ZIP");
        let kpcb = export_kicad_pcb_string(panel_src).expect("panel exports kicad_pcb");
        assert!(
            kpcb.contains("P1x1_R1") && kpcb.contains("P2x2_R1"),
            "expected expanded panel refdeses in KiCad PCB"
        );
    }

    #[test]
    fn test_r6_bom_and_strict_kicad_pro_json() {
        let kpcb = export_kicad_pcb_string(SIMPLE_TRC).expect("export kicad_pcb");
        let ksch = export_kicad_sch_string(SIMPLE_TRC).expect("export kicad_sch");

        // 1. UTF-8 BOM-prefixed .kicad_pcb and .kicad_sch parse cleanly via eval_json / lint_kicad_sch_json
        let bom_pcb = format!("\u{FEFF}{}", kpcb);
        let ej_pcb = eval_json(&bom_pcb);
        let vj_pcb = parse_json(&ej_pcb).expect("valid JSON for BOM kicad_pcb");
        assert_eq!(vj_pcb.get("status").and_then(Json::as_str), Some("ok"), "{}", ej_pcb);
        assert_eq!(vj_pcb.get("clean").and_then(Json::as_bool), Some(true), "{}", ej_pcb);

        let bom_sch = format!("\u{FEFF}{}", ksch);
        let ej_sch = eval_json(&bom_sch);
        let vj_sch = parse_json(&ej_sch).expect("valid JSON for BOM kicad_sch");
        assert_eq!(vj_sch.get("status").and_then(Json::as_str), Some("ok"), "{}", ej_sch);
        let lj_sch = lint_kicad_sch_json(&bom_sch);
        let vl_sch = parse_json(&lj_sch).expect("valid lint JSON for BOM kicad_sch");
        assert_eq!(vl_sch.get("status").and_then(Json::as_str), Some("ok"), "{}", lj_sch);

        // 2. BOM + tight .kicad_pro enforces tighter rules (trips DRC on SIMPLE_TRC board)
        let tight_pro = "\u{FEFF}{\"board\":{\"design_settings\":{\"rules\":{\"min_track_width\":1.0,\"min_clearance\":1.0}}}}";
        let lj_tight = lint_kicad_json(&bom_pcb, Some(tight_pro));
        let vl_tight = parse_json(&lj_tight).expect("valid lint JSON for BOM+tight pro");
        assert_eq!(vl_tight.get("status").and_then(Json::as_str), Some("fail_verify"), "{}", lj_tight);
        assert_eq!(vl_tight.get("clean").and_then(Json::as_bool), Some(false), "{}", lj_tight);
        assert!(
            vl_tight.get("drc_count").and_then(Json::as_i64).unwrap_or(0) > 0,
            "expected tight .kicad_pro to trigger DRC errors: {}",
            lj_tight
        );

        // 3. Malformed .kicad_pro JSON (with and without BOM) returns status="error", clean=false
        for bad_pro in ["{not valid json", "\u{FEFF}{not valid json"] {
            let lj_bad = lint_kicad_json(&kpcb, Some(bad_pro));
            let vl_bad = parse_json(&lj_bad).expect("valid error JSON for bad pro");
            assert_eq!(vl_bad.get("status").and_then(Json::as_str), Some("error"), "{}", lj_bad);
            assert_eq!(vl_bad.get("clean").and_then(Json::as_bool), Some(false), "{}", lj_bad);
            assert!(
                vl_bad
                    .get("error")
                    .and_then(Json::as_str)
                    .unwrap_or("")
                    .contains("kicad_pro"),
                "expected kicad_pro error message: {}",
                lj_bad
            );
        }
    }

    #[test]
    fn test_ffi_trace_json_valid_board() {
        let (ptr, len) = alloc_copy(SIMPLE_TRC.as_bytes());
        let packed = unsafe { tracera_trace_json(ptr, len) };
        unsafe { tracera_free(ptr, len) };
        assert_ne!(packed, 0, "tracera_trace_json returned 0");

        let raw = take_packed(packed);
        let text = String::from_utf8(raw).expect("valid UTF-8 JSON");
        let val = parse_json(&text).expect("valid JSON array");
        let arr = val.as_arr().expect("trace must be a JSON array");
        assert!(arr.len() >= 6, "expected trace events, got len={}", arr.len());

        // Strict sequential event numbering 0..len
        for (idx, ev) in arr.iter().enumerate() {
            assert_eq!(
                ev.get("n"),
                Some(&Json::Int(idx as i64)),
                "event {} has wrong n: {:?}",
                idx,
                ev
            );
        }

        // First event: begin (v=1, rev=1)
        let first = &arr[0];
        assert_eq!(first.get("t").and_then(Json::as_str), Some("begin"));
        assert_eq!(first.get("v"), Some(&Json::Int(1)));
        assert_eq!(first.get("rev"), Some(&Json::Int(1)));
        assert_eq!(first.get("source").and_then(Json::as_str), Some(SIMPLE_TRC));

        // Contains core design lifecycle events
        let has_kind = |k: &str| arr.iter().any(|e| e.get("t").and_then(Json::as_str) == Some(k));
        assert!(has_kind("board"), "missing board event in trace");
        assert!(has_kind("part"), "missing part event in trace");
        assert!(has_kind("net"), "missing net event in trace");
        assert!(has_kind("commit"), "missing commit event in trace");
        assert!(has_kind("check"), "missing check event in trace");

        // Last event: end (ok=true, board present)
        let last = arr.last().unwrap();
        assert_eq!(last.get("t").and_then(Json::as_str), Some("end"));
        assert_eq!(last.get("ok").and_then(Json::as_bool), Some(true));
        assert_eq!(last.get("error"), Some(&Json::Null));
        let board = last.get("board").expect("end event must include board");
        assert_eq!(board.get("ir_version"), Some(&Json::Int(1)));
    }

    #[test]
    fn test_ffi_trace_json_invalid_script_and_invalid_utf8() {
        // 1. Invalid .trc script -> begin + end(ok=false, error!=null, board present)
        let bad_trc = b"board(25, 20) | nonexistent_fn(123)";
        let (p, n) = alloc_copy(bad_trc);
        let packed = unsafe { tracera_trace_json(p, n) };
        unsafe { tracera_free(p, n) };
        assert_ne!(packed, 0);

        let txt = String::from_utf8(take_packed(packed)).expect("valid UTF-8");
        let val = parse_json(&txt).expect("valid JSON");
        let arr = val.as_arr().expect("trace must be JSON array");
        assert!(arr.len() >= 2, "expected at least begin+end, got {}", txt);
        for (idx, ev) in arr.iter().enumerate() {
            assert_eq!(ev.get("n"), Some(&Json::Int(idx as i64)));
        }
        assert_eq!(arr[0].get("t").and_then(Json::as_str), Some("begin"));
        assert_eq!(arr[0].get("v"), Some(&Json::Int(1)));
        assert_eq!(arr[0].get("rev"), Some(&Json::Int(1)));

        let last = arr.last().unwrap();
        assert_eq!(last.get("t").and_then(Json::as_str), Some("end"));
        assert_eq!(last.get("ok").and_then(Json::as_bool), Some(false));
        assert!(
            last.get("error")
                .and_then(Json::as_str)
                .is_some_and(|s| !s.is_empty()),
            "expected non-empty error string, got: {}",
            txt
        );
        assert_eq!(
            last.get("board").and_then(|b| b.get("ir_version")),
            Some(&Json::Int(1))
        );

        // 2. Invalid UTF-8 bytes -> exact 2-event JSON array (begin + end with ok=false, ms=0, empty board_ir_v1)
        let bad_utf8: &[u8] = &[0xFF, 0xFE, 0xFD];
        let (p, n) = alloc_copy(bad_utf8);
        let packed = unsafe { tracera_trace_json(p, n) };
        unsafe { tracera_free(p, n) };
        assert_ne!(packed, 0);

        let txt = String::from_utf8(take_packed(packed)).expect("valid UTF-8");
        let val = parse_json(&txt).expect("valid JSON");
        let arr = val.as_arr().expect("trace must be JSON array");
        assert_eq!(arr.len(), 2, "expected 2-event error trace: {}", txt);
        assert_eq!(arr[0].get("n"), Some(&Json::Int(0)));
        assert_eq!(arr[0].get("t").and_then(Json::as_str), Some("begin"));
        assert_eq!(arr[0].get("v"), Some(&Json::Int(1)));
        assert_eq!(arr[0].get("rev"), Some(&Json::Int(1)));
        assert_eq!(arr[0].get("source").and_then(Json::as_str), Some(""));

        assert_eq!(arr[1].get("n"), Some(&Json::Int(1)));
        assert_eq!(arr[1].get("t").and_then(Json::as_str), Some("end"));
        assert_eq!(arr[1].get("ok").and_then(Json::as_bool), Some(false));
        assert_eq!(arr[1].get("ms"), Some(&Json::Int(0)));
        assert!(
            arr[1]
                .get("error")
                .and_then(Json::as_str)
                .unwrap_or("")
                .contains("UTF-8"),
            "expected UTF-8 error message, got: {}",
            txt
        );
        assert_eq!(
            arr[1].get("board").and_then(|b| b.get("ir_version")),
            Some(&Json::Int(1))
        );
    }
}
