//! Newline-delimited JSON-RPC 2.0 stdio MCP server (< 950 o200k tokens for 4 tools) (§7).
//! - Zero non-JSON output on stdout (diagnostics to stderr only).
//! - Panic isolation via `catch_unwind` against full `Session` snapshot (Arc-CoW `BoardState`).

use std::collections::BTreeMap;
use std::fs::{self, File, OpenOptions};
use std::io::{self, BufRead, Read, Write};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};

use tracera_core::{MAX_EXPORT_PATHS_PER_CALL, MAX_PAYLOAD_BYTES};
use tracera_render::RenderView;

use crate::json::{parse_json, Json};
use crate::plugins::PluginHostConfig;
use crate::sandbox::{resolve_safe_output_path, validate_plugin_export_dir};
use crate::session::Session;

const PLUGIN_EXPORT_FORMATS: &[&str] = &[
    "3d-html",
    "ibom",
    "spice-report",
    "ipc356",
    "fab-drawing",
    "assembly-drawing",
    "gltf-detailed",
    "gltf-detailed-parts",
    "step-detailed",
    "specctra-dsn",
];

fn dispatch_plugin_export(
    session: &mut Session,
    fmt: &str,
    out_dir: &Path,
    gate_fab: bool,
) -> Result<crate::session::ExportBatchResult, tracera_core::CoreError> {
    if fmt.eq_ignore_ascii_case("gltf-detailed-parts") {
        session.export_plugin_format_with_options(
            "gltf-detailed",
            out_dir,
            gate_fab,
            Some("{\"gltf_parts\":true}"),
        )
    } else {
        session.export_plugin_format(fmt, out_dir, gate_fab)
    }
}

type SplitExports = (Vec<String>, Vec<(String, PathBuf)>);

fn split_export_entries(
    raw: &[String],
    sandbox_root: Option<&Path>,
) -> Result<SplitExports, String> {
    if raw.len() > MAX_EXPORT_PATHS_PER_CALL {
        return Err(format!(
            "export path count {} exceeds limit ({})",
            raw.len(),
            MAX_EXPORT_PATHS_PER_CALL
        ));
    }
    let mut files = Vec::new();
    let mut plugins = Vec::new();
    for entry in raw {
        if let Some((fmt, dir)) = entry.split_once(':') {
            let fmt_trim = fmt.trim();
            if PLUGIN_EXPORT_FORMATS
                .iter()
                .any(|known| known.eq_ignore_ascii_case(fmt_trim))
            {
                let dir_trim = dir.trim();
                let dir_path = PathBuf::from(dir_trim);
                validate_plugin_export_dir(&dir_path, sandbox_root).map_err(|e| e.msg)?;
                plugins.push((fmt_trim.to_ascii_lowercase(), dir_path));
                continue;
            }
        }
        files.push(entry.clone());
    }
    if files.len() + plugins.len() > MAX_EXPORT_PATHS_PER_CALL {
        return Err(format!(
            "export path count {} exceeds limit ({})",
            files.len() + plugins.len(),
            MAX_EXPORT_PATHS_PER_CALL
        ));
    }
    Ok((files, plugins))
}

fn collect_existing_files_rec(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(rd) = fs::read_dir(dir) else {
        return;
    };
    for entry in rd.flatten() {
        let p = entry.path();
        if let Ok(meta) = fs::symlink_metadata(&p) {
            if meta.is_dir() {
                collect_existing_files_rec(&p, out);
            } else {
                out.push(fs::canonicalize(&p).unwrap_or(p));
            }
        }
    }
}

fn snapshot_plugin_dir_state(out_dir: &Path, sandbox_root: Option<&Path>) -> (bool, Vec<PathBuf>) {
    let target = match sandbox_root {
        Some(root) if !out_dir.is_absolute() => root.join(out_dir),
        _ => out_dir.to_path_buf(),
    };
    let existed = fs::symlink_metadata(&target).is_ok();
    let mut files = Vec::new();
    if existed {
        collect_existing_files_rec(&target, &mut files);
    }
    (existed, files)
}

fn cleanup_new_plugin_files(written: &[PathBuf], pre_existing: &[PathBuf], created_dirs: &[PathBuf]) {
    for p in written {
        let canon = fs::canonicalize(p).unwrap_or_else(|_| p.clone());
        if !pre_existing.iter().any(|old| old == &canon || old == p) {
            let _ = fs::remove_file(p);
        }
    }
    for d in created_dirs {
        let _ = fs::remove_dir(d);
    }
}

pub fn run_mcp_stdio(root: Option<PathBuf>) -> io::Result<()> {
    run_mcp_stdio_with_config(root, None, PluginHostConfig::default())
}

pub fn run_mcp_stdio_with_log(root: Option<PathBuf>, log_path: Option<PathBuf>) -> io::Result<()> {
    run_mcp_stdio_with_config(root, log_path, PluginHostConfig::default())
}

fn open_safe_log_file(p: &Path) -> io::Result<File> {
    if crate::sandbox::has_git_component(p) {
        return Err(io::Error::new(
            io::ErrorKind::PermissionDenied,
            "refusing to write --log inside .git/",
        ));
    }
    if let Ok(meta) = fs::symlink_metadata(p) {
        if meta.file_type().is_symlink() {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                "refusing symlink for --log",
            ));
        }
    }
    let mut cur = p;
    while !cur.as_os_str().is_empty() {
        if let Ok(meta) = fs::symlink_metadata(cur) {
            match fs::canonicalize(cur) {
                Ok(canon) => {
                    if crate::sandbox::has_git_component(&canon) {
                        return Err(io::Error::new(
                            io::ErrorKind::PermissionDenied,
                            "refusing to write --log inside .git/",
                        ));
                    }
                }
                Err(_) if meta.file_type().is_symlink() => {
                    return Err(io::Error::new(
                        io::ErrorKind::PermissionDenied,
                        "refusing dangling symlink in --log path",
                    ));
                }
                Err(_) => {}
            }
            break;
        }
        match cur.parent() {
            Some(parent) => cur = parent,
            None => break,
        }
    }
    OpenOptions::new().create(true).append(true).open(p)
}

#[inline(never)]
fn open_safe_trace_dir_file(dir: &Path) -> io::Result<(PathBuf, File)> {
    if dir.as_os_str().is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "--trace-dir path cannot be empty",
        ));
    }
    if crate::sandbox::has_git_component(dir) {
        return Err(io::Error::new(
            io::ErrorKind::PermissionDenied,
            "refusing to write --trace-dir inside .git/",
        ));
    }
    let mut prefix = PathBuf::new();
    for comp in dir.components() {
        prefix.push(comp);
        if let Ok(meta) = fs::symlink_metadata(&prefix) {
            if meta.file_type().is_symlink() {
                return Err(io::Error::new(
                    io::ErrorKind::PermissionDenied,
                    format!(
                        "refusing symlink component '{}' in --trace-dir path",
                        prefix.display()
                    ),
                ));
            }
            if let Ok(canon) = fs::canonicalize(&prefix) {
                if crate::sandbox::has_git_component(&canon) {
                    return Err(io::Error::new(
                        io::ErrorKind::PermissionDenied,
                        "refusing to write --trace-dir inside .git/",
                    ));
                }
            }
        }
    }
    if let Ok(meta) = fs::symlink_metadata(dir) {
        if meta.file_type().is_symlink() {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                "refusing symlink for --trace-dir",
            ));
        }
        if !meta.is_dir() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "--trace-dir must be a directory",
            ));
        }
    }
    fs::create_dir_all(dir)?;
    let meta = fs::symlink_metadata(dir)?;
    if meta.file_type().is_symlink() || !meta.is_dir() {
        return Err(io::Error::new(
            io::ErrorKind::PermissionDenied,
            "--trace-dir must be a real directory (not a symlink)",
        ));
    }
    let canon = fs::canonicalize(dir)?;
    if crate::sandbox::has_git_component(&canon) {
        return Err(io::Error::new(
            io::ErrorKind::PermissionDenied,
            "refusing to write --trace-dir inside .git/",
        ));
    }
    let unix_ms = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_millis())
        .unwrap_or(0);
    let pid = std::process::id();
    for n in 0u32..=1024 {
        let fname = if n == 0 {
            format!("session_{}_{}.jsonl", unix_ms, pid)
        } else {
            format!("session_{}_{}_{}.jsonl", unix_ms, pid, n)
        };
        let path = dir.join(fname);
        match OpenOptions::new().write(true).create_new(true).open(&path) {
            Ok(f) => return Ok((path, f)),
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e),
        }
    }
    Err(io::Error::new(
        io::ErrorKind::AlreadyExists,
        "failed to allocate unique session trace file",
    ))
}

pub fn run_mcp_stdio_with_config(
    root: Option<PathBuf>,
    log_path: Option<PathBuf>,
    plugin_config: PluginHostConfig,
) -> io::Result<()> {
    run_mcp_stdio_with_trace(root, log_path, None, plugin_config)
}

pub fn run_mcp_stdio_with_trace(
    root: Option<PathBuf>,
    log_path: Option<PathBuf>,
    trace_dir: Option<PathBuf>,
    plugin_config: PluginHostConfig,
) -> io::Result<()> {
    let sandbox = root.or_else(|| std::env::current_dir().ok());
    let mut session = Session::with_plugins(sandbox.clone(), sandbox, plugin_config);
    let mut log_file = match log_path {
        Some(p) => Some(open_safe_log_file(&p)?),
        None => None,
    };
    let mut trace_file = match trace_dir {
        Some(d) => {
            let (_path, f) = open_safe_trace_dir_file(&d)?;
            session.enable_trace();
            Some(f)
        }
        None => None,
    };
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = stdout.lock();
    let mut reader = io::BufReader::new(stdin.lock());
    run_mcp_loop(
        &mut reader,
        &mut out,
        &mut session,
        log_file.as_mut(),
        trace_file.as_mut(),
    )
}

fn drain_to_newline<R: BufRead>(reader: &mut R) -> io::Result<()> {
    loop {
        let buf = reader.fill_buf()?;
        if buf.is_empty() {
            break;
        }
        if let Some(pos) = buf.iter().position(|&b| b == b'\n') {
            reader.consume(pos + 1);
            break;
        }
        let len = buf.len();
        reader.consume(len);
    }
    Ok(())
}

fn run_mcp_loop<R: BufRead, W: Write>(
    reader: &mut R,
    out: &mut W,
    session: &mut Session,
    mut log_file: Option<&mut File>,
    mut trace_file: Option<&mut File>,
) -> io::Result<()> {
    let mut raw = Vec::new();

    loop {
        raw.clear();
        let n = {
            let mut limited = (&mut *reader).take((MAX_PAYLOAD_BYTES + 1) as u64);
            limited.read_until(b'\n', &mut raw)?
        };
        if n == 0 {
            break;
        }
        if raw.len() > MAX_PAYLOAD_BYTES {
            // Drain remainder of oversized line in place (zero allocation) until '\n' or EOF.
            if !raw.ends_with(b"\n") {
                drain_to_newline(reader)?;
            }
            let err = jsonrpc_error(Json::Null, -32700, "message exceeds 1 MiB limit");
            writeln!(out, "{}", err.to_json_line())?;
            out.flush()?;
            continue;
        }
        let line = match std::str::from_utf8(&raw) {
            Ok(s) => s,
            Err(e) => {
                let err = jsonrpc_error(Json::Null, -32700, &format!("invalid UTF-8: {}", e));
                writeln!(out, "{}", err.to_json_line())?;
                out.flush()?;
                continue;
            }
        };
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let req = match parse_json(trimmed) {
            Ok(v) => v,
            Err(e) => {
                let err = jsonrpc_error(Json::Null, -32700, &format!("parse error: {}", e.msg));
                writeln!(out, "{}", err.to_json_line())?;
                out.flush()?;
                continue;
            }
        };
        if req.as_obj().is_none() {
            let err = jsonrpc_error(Json::Null, -32600, "Invalid Request: expected JSON object");
            writeln!(out, "{}", err.to_json_line())?;
            out.flush()?;
            continue;
        }
        let id = req.get("id").cloned();
        let method = match req.get("method").and_then(|v| v.as_str()) {
            Some(m) if !m.is_empty() => m,
            _ => {
                let err = jsonrpc_error(
                    id.unwrap_or(Json::Null),
                    -32600,
                    "Invalid Request: missing or non-string 'method'",
                );
                writeln!(out, "{}", err.to_json_line())?;
                out.flush()?;
                continue;
            }
        };
        let params = req.get("params");

        // True notifications (absent id) receive NO reply per JSON-RPC 2.0 / MCP.
        // Requests carrying an id ALWAYS receive a reply (even for notifications/* methods).
        let Some(id_val) = id else {
            continue;
        };

        let resp = match method {
            "initialize" => {
                let mut caps = BTreeMap::new();
                caps.insert("tools".into(), Json::Obj(BTreeMap::new()));
                let mut info = BTreeMap::new();
                info.insert("name".into(), Json::Str("tracera".into()));
                info.insert("version".into(), Json::Str(env!("CARGO_PKG_VERSION").into()));
                let mut res = BTreeMap::new();
                res.insert("protocolVersion".into(), Json::Str("2024-11-05".into()));
                res.insert("capabilities".into(), Json::Obj(caps));
                res.insert("serverInfo".into(), Json::Obj(info));
                res.insert(
                    "instructions".into(),
                    Json::Str(
                        "Tracera 2L/4L PCB engine with on-demand schematics (4 tools: eval, inspect, tx, export). Call inspect(topic=\"core\") once for DSL syntax (or topic=\"schematic\" for circuit-only/schematic docs). Declare pour(\"GND\", layer=\"bottom\") BEFORE autoroute(). Check ERC=0 DRC=0 UNROUTED=0 and inspect rendered PNGs before fab export."
                            .into(),
                    ),
                );
                jsonrpc_ok(id_val, Json::Obj(res))
            }
            "ping" => jsonrpc_ok(id_val, Json::Obj(BTreeMap::new())),
            "tools/list" => {
                let mut res = BTreeMap::new();
                res.insert("tools".into(), tool_schemas());
                jsonrpc_ok(id_val, Json::Obj(res))
            }
            "tools/call" => {
                let Some(p_obj) = params.and_then(|p| p.as_obj()) else {
                    let err = jsonrpc_error(id_val, -32602, "Invalid params: expected object");
                    writeln!(out, "{}", err.to_json_line())?;
                    out.flush()?;
                    continue;
                };
                let Some(tool_name) = p_obj.get("name").and_then(|v| v.as_str()) else {
                    let err = jsonrpc_error(
                        id_val,
                        -32602,
                        "Invalid params: missing or non-string 'name'",
                    );
                    writeln!(out, "{}", err.to_json_line())?;
                    out.flush()?;
                    continue;
                };
                let args = p_obj.get("arguments");
                let (tool_resp, panicked) =
                    execute_tool_call_isolated(session, id_val, tool_name, |s| {
                        handle_tool_call(s, tool_name, args)
                    });
                if matches!(tool_name, "eval" | "tx") || panicked {
                    if let Some(ref mut tf) = trace_file {
                        if let Some(jsonl) = session.drain_trace_jsonl() {
                            if !jsonl.is_empty() {
                                let _ = tf.write_all(jsonl.as_bytes());
                                let _ = tf.flush();
                            }
                        }
                    }
                }
                tool_resp
            }
            other => jsonrpc_error(id_val, -32601, &format!("method not found: {}", other)),
        };

        let resp_line = resp.to_json_line();
        if let Some(ref mut lf) = log_file {
            let mut entry = BTreeMap::new();
            entry.insert("method".into(), Json::Str(method.to_string()));
            entry.insert("req".into(), req);
            entry.insert("resp".into(), resp);
            let _ = writeln!(lf, "{}", Json::Obj(entry).to_json_line());
            let _ = lf.flush();
        }
        writeln!(out, "{}", resp_line)?;
        out.flush()?;
    }
    Ok(())
}

fn execute_tool_call_isolated<F>(
    session: &mut Session,
    id_val: Json,
    tool_name: &str,
    f: F,
) -> (Json, bool)
where
    F: FnOnce(&mut Session) -> (String, bool),
{
    let backup = session.clone();
    let call_res = catch_unwind(AssertUnwindSafe(|| f(session)));
    match call_res {
        Ok((text, is_err)) => (jsonrpc_ok(id_val, mcp_text_result(&text, is_err)), false),
        Err(_) => {
            let preserved_trace = session.trace.take().or(backup.trace.clone());
            *session = backup;
            session.trace = preserved_trace;
            if let Some(ref mut tr) = session.trace {
                if !tr.in_revision() {
                    tr.emit_begin(&format!("panic:{}", tool_name));
                }
                tr.sync_final_state(&session.state);
                tr.emit_end(false, Some("internal panic isolated"), 0, &session.state);
            }
            (
                jsonrpc_ok(
                    id_val,
                    mcp_text_result("ERR_EVAL (rolled back) | internal panic isolated", true),
                ),
                true,
            )
        }
    }
}

fn opt_bool(args: Option<&BTreeMap<String, Json>>, key: &str, default: bool) -> Result<bool, String> {
    match args.and_then(|a| a.get(key)) {
        None | Some(Json::Null) => Ok(default),
        Some(Json::Bool(b)) => Ok(*b),
        Some(_) => Err(format!("'{}' must be a boolean", key)),
    }
}

fn opt_str<'a>(
    args: Option<&'a BTreeMap<String, Json>>,
    key: &str,
) -> Result<Option<&'a str>, String> {
    match args.and_then(|a| a.get(key)) {
        None | Some(Json::Null) => Ok(None),
        Some(Json::Str(s)) => Ok(Some(s.as_str())),
        Some(_) => Err(format!("'{}' must be a string", key)),
    }
}

fn opt_str_arr(
    args: Option<&BTreeMap<String, Json>>,
    key: &str,
) -> Result<Vec<String>, String> {
    match args.and_then(|a| a.get(key)) {
        None | Some(Json::Null) => Ok(Vec::new()),
        Some(Json::Arr(arr)) => {
            let mut out = Vec::with_capacity(arr.len());
            for item in arr {
                match item.as_str() {
                    Some(s) => out.push(s.to_string()),
                    None => return Err(format!("'{}' must be an array of strings", key)),
                }
            }
            Ok(out)
        }
        Some(_) => Err(format!("'{}' must be an array of strings", key)),
    }
}

fn handle_tool_call(session: &mut Session, name: &str, args: Option<&Json>) -> (String, bool) {
    let args_map = match args {
        None | Some(Json::Null) => None,
        Some(Json::Obj(m)) => Some(m),
        Some(_) => return ("ERR | 'arguments' must be a JSON object".into(), true),
    };
    match name {
        "eval" => {
            let code = match opt_str(args_map, "code") {
                Ok(Some(s)) => s,
                Ok(None) => return ("ERR_EVAL | missing required 'code' string".into(), true),
                Err(e) => return (format!("ERR_EVAL | {}", e), true),
            };
            let strict = match opt_bool(args_map, "strict", true) {
                Ok(b) => b,
                Err(e) => return (format!("ERR_EVAL | {}", e), true),
            };
            let force_export = match opt_bool(args_map, "force_export", false) {
                Ok(b) => b,
                Err(e) => return (format!("ERR_EVAL | {}", e), true),
            };
            let view_s = match opt_str(args_map, "view") {
                Ok(Some(s)) => s,
                Ok(None) => "both",
                Err(e) => return (format!("ERR_EVAL | {}", e), true),
            };
            let view = match RenderView::parse(view_s) {
                Ok(v) => v,
                Err(e) => return (format!("ERR_EVAL | {}", e.msg), true),
            };
            let out_paths = match opt_str_arr(args_map, "out") {
                Ok(v) => v,
                Err(e) => return (format!("ERR_EVAL | {}", e), true),
            };
            let (file_outs, plugin_outs) =
                match split_export_entries(&out_paths, session.sandbox_root.as_deref()) {
                    Ok(v) => v,
                    Err(e) => return (format!("ERR_EVAL (rolled back) | {}", e), true),
                };
            let gate_fab = strict && !force_export;
            if plugin_outs.is_empty() {
                match session.eval(code, gate_fab, &file_outs, view) {
                    Ok(res) => (session.format_eval_summary(&res, true), false),
                    Err(e) => (format!("ERR_EVAL (rolled back) | {}", e.msg), true),
                }
            } else {
                for fp in &file_outs {
                    if let Err(e) = resolve_safe_output_path(fp, session.sandbox_root.as_deref()) {
                        return (format!("ERR_EVAL (rolled back) | {}", e.msg), true);
                    }
                }
                let backup = session.clone();
                let mut res = match session.eval(code, gate_fab, &[], view) {
                    Ok(r) => r,
                    Err(e) => return (format!("ERR_EVAL (rolled back) | {}", e.msg), true),
                };
                let mut pre_existing = Vec::new();
                let mut created_dirs = Vec::new();
                for (_, out_dir) in &plugin_outs {
                    let (existed, files) =
                        snapshot_plugin_dir_state(out_dir, session.sandbox_root.as_deref());
                    if !existed {
                        let target = match session.sandbox_root.as_deref() {
                            Some(root) if !out_dir.is_absolute() => root.join(out_dir),
                            _ => out_dir.clone(),
                        };
                        created_dirs.push(target);
                    }
                    pre_existing.extend(files);
                }
                let mut new_plugin_paths = Vec::new();
                for (fmt, out_dir) in plugin_outs {
                    match dispatch_plugin_export(session, &fmt, &out_dir, gate_fab) {
                        Ok(pe) => {
                            for w in &pe.wrote {
                                new_plugin_paths.push(PathBuf::from(w));
                            }
                            res.exports.wrote.extend(pe.wrote);
                            res.exports.refused.extend(pe.refused);
                        }
                        Err(e) => {
                            cleanup_new_plugin_files(
                                &new_plugin_paths,
                                &pre_existing,
                                &created_dirs,
                            );
                            let mut trace = session.trace.take();
                            *session = backup;
                            if let Some(ref mut tr) = trace {
                                tr.emit_begin("rollback:export_failed");
                                tr.sync_final_state(&session.state);
                                tr.emit_end(false, Some(&e.msg), 0, &session.state);
                            }
                            session.trace = trace;
                            return (format!("ERR_EVAL (rolled back) | {}", e.msg), true);
                        }
                    }
                }
                if !file_outs.is_empty() {
                    match session.export_paths(&file_outs, view, gate_fab, Some(&res.report)) {
                        Ok(fe) => {
                            let mut wrote = fe.wrote;
                            wrote.extend(res.exports.wrote);
                            res.exports.wrote = wrote;
                            let mut refused = fe.refused;
                            refused.extend(res.exports.refused);
                            res.exports.refused = refused;
                        }
                        Err(e) => {
                            cleanup_new_plugin_files(
                                &new_plugin_paths,
                                &pre_existing,
                                &created_dirs,
                            );
                            let mut trace = session.trace.take();
                            *session = backup;
                            if let Some(ref mut tr) = trace {
                                tr.emit_begin("rollback:export_failed");
                                tr.sync_final_state(&session.state);
                                tr.emit_end(false, Some(&e.msg), 0, &session.state);
                            }
                            session.trace = trace;
                            return (format!("ERR_EVAL (rolled back) | {}", e.msg), true);
                        }
                    }
                }
                (session.format_eval_summary(&res, true), false)
            }
        }
        "inspect" => {
            let view = match opt_str(args_map, "view") {
                Ok(v) => v,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            let part = match opt_str(args_map, "part") {
                Ok(v) => v,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            let net = match opt_str(args_map, "net") {
                Ok(v) => v,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            let lint = match opt_bool(args_map, "lint", false) {
                Ok(b) => b,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            let topic = match opt_str(args_map, "topic") {
                Ok(v) => v,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            match session.inspect(view, part, net, lint, topic) {
                Ok(text) => (text, false),
                Err(e) => (format!("ERR | {}", e.msg), true),
            }
        }
        "tx" => {
            let action = match opt_str(args_map, "action") {
                Ok(Some(s)) => s,
                Ok(None) => {
                    return ("ERR | missing 'action' (checkpoint|rollback|undo|reset)".into(), true)
                }
                Err(e) => return (format!("ERR | {}", e), true),
            };
            let tag = match opt_str(args_map, "tag") {
                Ok(v) => v,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            match session.tx(action, tag) {
                Ok(msg) => (msg, false),
                Err(e) => (format!("ERR | {}", e.msg), true),
            }
        }
        "export" => {
            let paths = match opt_str_arr(args_map, "paths") {
                Ok(v) => v,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            if paths.is_empty() {
                return ("ERR | export requires non-empty 'paths' array".into(), true);
            }
            let view_s = match opt_str(args_map, "view") {
                Ok(Some(s)) => s,
                Ok(None) => "both",
                Err(e) => return (format!("ERR | {}", e), true),
            };
            let view = match RenderView::parse(view_s) {
                Ok(v) => v,
                Err(e) => return (format!("ERR | {}", e.msg), true),
            };
            let strict = match opt_bool(args_map, "strict", true) {
                Ok(b) => b,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            let force_export = match opt_bool(args_map, "force_export", false) {
                Ok(b) => b,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            let (file_paths, plugin_exports) =
                match split_export_entries(&paths, session.sandbox_root.as_deref()) {
                    Ok(v) => v,
                    Err(e) => return (format!("ERR | {}", e), true),
                };
            let gate_fab = strict && !force_export;
            let mut wrote = Vec::new();
            let mut refused = Vec::new();
            if !file_paths.is_empty() {
                match session.export_paths(&file_paths, view, gate_fab, None) {
                    Ok(r) => {
                        wrote.extend(r.wrote);
                        refused.extend(r.refused);
                    }
                    Err(e) => return (format!("ERR | {}", e.msg), true),
                }
            }
            for (fmt, out_dir) in plugin_exports {
                match dispatch_plugin_export(session, &fmt, &out_dir, gate_fab) {
                    Ok(pe) => {
                        wrote.extend(pe.wrote);
                        refused.extend(pe.refused);
                    }
                    Err(e) => return (format!("ERR | {}", e.msg), true),
                }
            }
            let mut parts = Vec::new();
            if !wrote.is_empty() {
                parts.push(format!("wrote: {}", wrote.join(", ")));
            }
            if !refused.is_empty() {
                parts.push(format!("refused(strict): {}", refused.join(", ")));
            }
            let all_refused = wrote.is_empty() && !refused.is_empty();
            (parts.join(" | "), all_refused)
        }
        other => (format!("ERR | unknown tool '{}'", other), true),
    }
}

fn mcp_text_result(text: &str, is_error: bool) -> Json {
    let mut item = BTreeMap::new();
    item.insert("type".into(), Json::Str("text".into()));
    item.insert("text".into(), Json::Str(text.to_string()));
    let mut obj = BTreeMap::new();
    obj.insert("content".into(), Json::Arr(vec![Json::Obj(item)]));
    obj.insert("isError".into(), Json::Bool(is_error));
    Json::Obj(obj)
}

fn jsonrpc_ok(id: Json, result: Json) -> Json {
    let mut obj = BTreeMap::new();
    obj.insert("jsonrpc".into(), Json::Str("2.0".into()));
    obj.insert("id".into(), id);
    obj.insert("result".into(), result);
    Json::Obj(obj)
}

fn jsonrpc_error(id: Json, code: i64, msg: &str) -> Json {
    let mut err = BTreeMap::new();
    err.insert("code".into(), Json::Int(code));
    err.insert("message".into(), Json::Str(msg.to_string()));
    let mut obj = BTreeMap::new();
    obj.insert("jsonrpc".into(), Json::Str("2.0".into()));
    obj.insert("id".into(), id);
    obj.insert("error".into(), Json::Obj(err));
    Json::Obj(obj)
}

/// Compact 4-tool MCP schema (< 950 o200k tokens total).
fn tool_schemas() -> Json {
    let prop = |ty: &str, desc: &str| -> Json {
        let mut m = BTreeMap::new();
        m.insert("type".into(), Json::Str(ty.into()));
        m.insert("description".into(), Json::Str(desc.into()));
        Json::Obj(m)
    };
    let str_arr = |desc: &str| -> Json {
        let mut items = BTreeMap::new();
        items.insert("type".into(), Json::Str("string".into()));
        let mut m = BTreeMap::new();
        m.insert("type".into(), Json::Str("array".into()));
        m.insert("items".into(), Json::Obj(items));
        m.insert("description".into(), Json::Str(desc.into()));
        Json::Obj(m)
    };
    let make_tool = |name: &str, desc: &str, props: Vec<(&str, Json)>, req: &[&str]| -> Json {
        let mut pm = BTreeMap::new();
        for (k, v) in props {
            pm.insert(k.to_string(), v);
        }
        let mut schema = BTreeMap::new();
        schema.insert("type".into(), Json::Str("object".into()));
        schema.insert("properties".into(), Json::Obj(pm));
        if !req.is_empty() {
            schema.insert(
                "required".into(),
                Json::Arr(req.iter().map(|s| Json::Str((*s).into())).collect()),
            );
        }
        let mut t = BTreeMap::new();
        t.insert("name".into(), Json::Str(name.into()));
        t.insert("description".into(), Json::Str(desc.into()));
        t.insert("inputSchema".into(), Json::Obj(schema));
        Json::Obj(t)
    };

    Json::Arr(vec![
        make_tool(
            "eval",
            "Evaluate Tracera-Pipe 2L-8L PCB/circuit code (or raw KiCad .kicad_pcb/.kicad_sch) transactionally, verify ERC/DRC/lints, and optionally write outputs. Call inspect(topic=\"workflow\") + inspect(topic=\"core\") first.",
            vec![
                ("code", prop("string", "Tracera-Pipe script (or raw KiCad S-expression)")),
                ("strict", prop("boolean", "Gate fab exports (.zip/.drl/.csv) on clean ERC/DRC (default true)")),
                ("force_export", prop("boolean", "Override fab gate on unclean boards (default false)")),
                ("out", str_arr("Output paths (.zip, .kicad_pcb, .kicad_sch, .cir, bom.csv, cpl.csv, .png, .sch.png, .svg, .sch.svg, .gltf, .step)")),
                ("view", prop("string", "View: both|layers|top|bottom|in1..in6|schematic")),
            ],
            &["code"],
        ),
        make_tool(
            "inspect",
            "Read-only PCB/circuit inspection: bulk parts/nets tables, part/net drill-down, ERC/DRC/SPICE lints, or progressive DSL/plugin/workflow docs.",
            vec![
                ("view", prop("string", "Bulk table: parts|nets")),
                ("part", prop("string", "Component refdes (e.g. U1)")),
                ("net", prop("string", "Net name (e.g. 3V3)")),
                ("lint", prop("boolean", "Return ERC/DRC/lint diagnostics with coordinates")),
                ("topic", prop("string", "Docs topic: core|workflow|footprints|routing|assembly|rules|schematic|plugins")),
            ],
            &[],
        ),
        make_tool(
            "tx",
            "Instant copy-on-write state control.",
            vec![
                ("action", prop("string", "checkpoint|rollback|undo|reset")),
                ("tag", prop("string", "Checkpoint tag name")),
            ],
            &["action"],
        ),
        make_tool(
            "export",
            "Batch export Gerbers (.zip), KiCad 8 (.kicad_pcb/.kicad_sch), SPICE (.cir), BOM/CPL (.csv), PNG/SVG (board or schematic), glTF, or STEP.",
            vec![
                ("paths", str_arr("Output file paths")),
                ("view", prop("string", "View: both|layers|top|bottom|in1..in6|schematic")),
                ("strict", prop("boolean", "Refuse fab exports if ERC/DRC/unrouted > 0 (default true)")),
                ("force_export", prop("boolean", "Override fab gate on unclean boards (default false)")),
            ],
            &["paths"],
        ),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run_wire(input: &[u8]) -> Vec<Json> {
        let mut reader = io::Cursor::new(input);
        let mut out = Vec::new();
        let mut session = Session::new(None);
        run_mcp_loop(&mut reader, &mut out, &mut session, None, None).unwrap();
        let s = String::from_utf8(out).unwrap();
        s.lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| parse_json(l).unwrap())
            .collect()
    }

    #[test]
    fn test_utf8_split_oversized_line_and_invalid_utf8_recovery() {
        // Construct oversized line where byte MAX_PAYLOAD_BYTES splits a 2-byte UTF-8 char 'µ' (0xC2 0xB5)
        let mut wire = Vec::new();
        wire.extend_from_slice(&vec![b'a'; MAX_PAYLOAD_BYTES]);
        wire.extend_from_slice("µ".as_bytes());
        wire.extend_from_slice(&[b'b'; 128]);
        wire.push(b'\n');
        // Followed by invalid UTF-8 short line
        wire.extend_from_slice(&[0xFF, 0xFE, b'\n']);
        // Followed by valid ping request -> server MUST still be alive!
        wire.extend_from_slice(br#"{"jsonrpc":"2.0","id":7,"method":"ping"}"#);
        wire.push(b'\n');

        let resps = run_wire(&wire);
        assert_eq!(resps.len(), 3);
        assert_eq!(resps[0].get("error").unwrap().get("code"), Some(&Json::Int(-32700)));
        assert_eq!(resps[1].get("error").unwrap().get("code"), Some(&Json::Int(-32700)));
        assert_eq!(resps[2].get("id"), Some(&Json::Int(7)));
        assert!(resps[2].get("result").is_some());
    }

    #[test]
    fn test_jsonrpc_validation_and_notifications_with_id() {
        let wire = concat!(
            "123\n",
            "[]\n",
            "{\"jsonrpc\":\"2.0\",\"id\":1}\n",
            "{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"notifications/initialized\"}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"initialize\",\"params\":{}}\n",
        );
        let resps = run_wire(wire.as_bytes());
        // 5 responses: 123 (-32600), [] (-32600), id=1 missing method (-32600),
        // notification without id -> NO response,
        // id=2 notifications/* -> -32601 (never hung!),
        // id=3 initialize -> ok with 2L/4L text.
        assert_eq!(resps.len(), 5);
        assert_eq!(resps[0].get("error").unwrap().get("code"), Some(&Json::Int(-32600)));
        assert_eq!(resps[1].get("error").unwrap().get("code"), Some(&Json::Int(-32600)));
        assert_eq!(resps[2].get("id"), Some(&Json::Int(1)));
        assert_eq!(resps[2].get("error").unwrap().get("code"), Some(&Json::Int(-32600)));
        assert_eq!(resps[3].get("id"), Some(&Json::Int(2)));
        assert_eq!(resps[3].get("error").unwrap().get("code"), Some(&Json::Int(-32601)));
        let instr = resps[4]
            .get("result")
            .unwrap()
            .get("instructions")
            .unwrap()
            .as_str()
            .unwrap();
        assert!(instr.contains("Tracera 2L/4L PCB engine"), "instr={}", instr);
        assert!(instr.contains("schematic"), "instr={}", instr);
    }

    #[test]
    fn test_v14_mcp_four_tools_schematic_topic_and_view() {
        let wire = concat!(
            "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/list\",\"params\":{}}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":{\"name\":\"inspect\",\"arguments\":{\"topic\":\"schematic\"}}}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"inspect\",\"arguments\":{\"topic\":\"sch\"}}}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":4,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"R1 = res(\\\"0603\\\", \\\"10k\\\") | rating(v=50) | group(\\\"bias\\\")\\nC1 = cap(\\\"0603\\\", \\\"100nF\\\")\\nnet(\\\"3V3\\\", [R1.1, C1.1]) | power_source()\\nnet(\\\"GND\\\", [R1.2, C1.2])\",\"view\":\"sch\"}}}\n",
        );
        let resps = run_wire(wire.as_bytes());
        assert_eq!(resps.len(), 4);

        // Strictly 4 MCP tools
        let tools = resps[0]
            .get("result")
            .unwrap()
            .get("tools")
            .unwrap()
            .as_arr()
            .unwrap();
        assert_eq!(tools.len(), 4);
        let tools_json = resps[0].to_json_line();
        assert!(tools_json.contains("schematic"));

        // Both topic="schematic" and topic="sch" succeed with identical text
        let t_sch = resps[1]
            .get("result")
            .unwrap()
            .get("content")
            .unwrap()
            .as_arr()
            .unwrap()[0]
            .get("text")
            .unwrap()
            .as_str()
            .unwrap();
        let t_alias = resps[2]
            .get("result")
            .unwrap()
            .get("content")
            .unwrap()
            .as_arr()
            .unwrap()[0]
            .get("text")
            .unwrap()
            .as_str()
            .unwrap();
        assert_eq!(t_sch, t_alias);
        assert!(t_sch.contains("import_kicad_sch_file"));

        // Phase-1 circuit eval with view="sch" returns CIRCUIT_OK
        let eval_res = resps[3].get("result").unwrap();
        assert_eq!(eval_res.get("isError"), Some(&Json::Bool(false)));
        let eval_text = eval_res
            .get("content")
            .unwrap()
            .as_arr()
            .unwrap()[0]
            .get("text")
            .unwrap()
            .as_str()
            .unwrap();
        assert!(
            eval_text.starts_with("CIRCUIT_OK | parts=2 nets=2 | ERC=0 LINT="),
            "unexpected eval summary: {}",
            eval_text
        );
    }

    #[test]
    fn test_strict_tool_argument_type_checking() {
        let wire = concat!(
            "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(20,20)\",\"strict\":\"false\"}}}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(20,20)\",\"out\":\"a.png\"}}}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(20,20)\",\"out\":[123]}}}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":4,\"method\":\"tools/call\",\"params\":{\"name\":\"export\",\"arguments\":{\"paths\":[\"a.png\",123]}}}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":5,\"method\":\"tools/call\",\"params\":{\"name\":\"export\",\"arguments\":{\"paths\":[\"a.png\"],\"strict\":\"no\"}}}\n",
        );
        let resps = run_wire(wire.as_bytes());
        assert_eq!(resps.len(), 5);
        for (idx, r) in resps.iter().enumerate() {
            assert_eq!(
                r.get("result").unwrap().get("isError"),
                Some(&Json::Bool(true)),
                "case {} must reject wrong-typed arg: {:?}",
                idx + 1,
                r
            );
        }
    }

    #[test]
    fn test_r2_c3_log_rejects_symlink_and_git_path() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_r2_c3_log_sec_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        // 1. Reject .git path
        let git_log = dir.join(".git").join("session.jsonl");
        assert!(
            open_safe_log_file(&git_log).is_err(),
            "--log inside .git/ must be rejected"
        );

        // 2. Reject live and dangling symlinks (Unix)
        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            let real_target = dir.join("real.jsonl");
            fs::write(&real_target, b"").unwrap();
            let live_link = dir.join("live_link.jsonl");
            symlink(&real_target, &live_link).unwrap();
            assert!(
                open_safe_log_file(&live_link).is_err(),
                "live symlink --log must be rejected"
            );

            let dangling_link = dir.join("dangling_link.jsonl");
            symlink(dir.join("nonexistent.jsonl"), &dangling_link).unwrap();
            assert!(
                open_safe_log_file(&dangling_link).is_err(),
                "dangling symlink --log must be rejected"
            );
        }

        // 3. Normal log file succeeds
        let ok_log = dir.join("session.jsonl");
        assert!(open_safe_log_file(&ok_log).is_ok());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_r2_c3_mcp_unclean_fab_gating_requires_force_export() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_r2_c3_mcp_fab_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        // Unrouted dirty board:
        // 1. eval with strict=true (default), out=[preview.png, board.kicad_pcb, board.zip] -> debug files written, zip refused
        // 2. export with strict=true, paths=[board.zip, board.drl, board.gtl, cpl.csv] -> all refused (isError=true)
        // 3. export with strict=false, paths=[board_nonstrict.zip] -> written (isError=false)
        // 4. export with strict=true, force_export=true, paths=[board_forced.zip] -> written (isError=false)
        let dirty_code = "board(20,15)\\nR1 = res(\\\"0603\\\", \\\"10k\\\") | at(5,7.5)\\nR2 = res(\\\"0603\\\", \\\"10k\\\") | at(15,7.5)\\nnet(\\\"SIG\\\", [R1.1, R2.1])\\nnet(\\\"GND\\\", [R1.2, R2.2])";
        let wire12 = format!(
            concat!(
                "{{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{{\"name\":\"eval\",\"arguments\":{{\"code\":\"{}\",\"strict\":true,\"out\":[\"preview.png\",\"board.kicad_pcb\",\"board.zip\"]}}}}}}\n",
                "{{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":{{\"name\":\"export\",\"arguments\":{{\"paths\":[\"board.zip\",\"board.drl\",\"board.gtl\",\"cpl.csv\"],\"strict\":true}}}}}}\n",
            ),
            dirty_code
        );

        let mut session = Session::new(Some(dir.clone()));
        let mut out12 = Vec::new();
        run_mcp_loop(&mut io::Cursor::new(wire12.as_bytes()), &mut out12, &mut session, None, None)
            .unwrap();
        let resps12: Vec<Json> = String::from_utf8(out12)
            .unwrap()
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| parse_json(l).unwrap())
            .collect();
        assert_eq!(resps12.len(), 2);

        // 1. Debug outputs written, fab zip refused when strict=true
        assert!(dir.join("preview.png").exists());
        assert!(dir.join("board.kicad_pcb").exists());
        assert!(!dir.join("board.zip").exists());

        // 2. export(strict=true) without force_export refuses all fab formats
        assert_eq!(resps12[1].get("result").unwrap().get("isError"), Some(&Json::Bool(true)));
        assert!(!dir.join("board.zip").exists());
        assert!(!dir.join("board.drl").exists());
        assert!(!dir.join("board.gtl").exists());
        assert!(!dir.join("cpl.csv").exists());

        // 3. export(strict=false) honors strict=false and writes fab output
        let wire3 = "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"export\",\"arguments\":{\"paths\":[\"board_nonstrict.zip\"],\"strict\":false}}}\n";
        let mut out3 = Vec::new();
        run_mcp_loop(&mut io::Cursor::new(wire3.as_bytes()), &mut out3, &mut session, None, None)
            .unwrap();
        let resp3 = parse_json(String::from_utf8(out3).unwrap().trim()).unwrap();
        assert_eq!(resp3.get("result").unwrap().get("isError"), Some(&Json::Bool(false)));
        assert!(dir.join("board_nonstrict.zip").exists());

        // 4. export(strict=true, force_export=true) overrides strict gate
        let wire4 = "{\"jsonrpc\":\"2.0\",\"id\":4,\"method\":\"tools/call\",\"params\":{\"name\":\"export\",\"arguments\":{\"paths\":[\"board_forced.zip\"],\"strict\":true,\"force_export\":true}}}\n";
        let mut out4 = Vec::new();
        run_mcp_loop(&mut io::Cursor::new(wire4.as_bytes()), &mut out4, &mut session, None, None)
            .unwrap();
        let resp4 = parse_json(String::from_utf8(out4).unwrap().trim()).unwrap();
        assert_eq!(resp4.get("result").unwrap().get("isError"), Some(&Json::Bool(false)));
        assert!(dir.join("board_forced.zip").exists());

        // 5. eval(strict=false) on a fresh session also allows fab output on unclean board
        let mut session2 = Session::new(Some(dir.clone()));
        let wire5 = format!(
            "{{\"jsonrpc\":\"2.0\",\"id\":5,\"method\":\"tools/call\",\"params\":{{\"name\":\"eval\",\"arguments\":{{\"code\":\"{}\",\"strict\":false,\"out\":[\"eval_nonstrict.zip\"]}}}}}}\n",
            dirty_code
        );
        let mut out5 = Vec::new();
        run_mcp_loop(&mut io::Cursor::new(wire5.as_bytes()), &mut out5, &mut session2, None, None)
            .unwrap();
        let resp5 = parse_json(String::from_utf8(out5).unwrap().trim()).unwrap();
        assert_eq!(resp5.get("result").unwrap().get("isError"), Some(&Json::Bool(false)));
        assert!(dir.join("eval_nonstrict.zip").exists());

        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn test_r4_mcp_plugin_export_dispatch_and_sandbox() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_r4_mcp_plug_exp_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("plugs/mockexp")).unwrap();
        fs::write(
            dir.join("plugs/mockexp/run.py"),
            r#"import sys, json, base64
req = json.loads(sys.stdin.readline())
m = req["method"]
if m == "export/generate":
    res = {"files": [{"rel_path": "board_ibom.html", "content_b64": base64.b64encode(b"<html>ibom</html>").decode()}]}
else:
    res = {"ok": True}
print(json.dumps({"jsonrpc": "2.0", "id": req["id"], "result": res}))
"#,
        )
        .unwrap();
        fs::write(
            dir.join("plugs/mockexp/tracera-plugin.json"),
            r#"{"schema_version":1,"name":"mockexp","command":["python3","run.py"],"capabilities":["export"],"export_formats":["ibom","ipc356"]}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["mockexp".into()],
            plugin_dirs: vec![dir.join("plugs")],
            ..Default::default()
        };
        let mut session = Session::with_plugins(Some(dir.clone()), Some(dir.clone()), cfg);

        // Traversal plugin export in eval must fail and roll back
        let wire_bad = "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(20,15)\",\"out\":[\"ibom:../escape\"]}}}\n";
        let mut out_bad = Vec::new();
        run_mcp_loop(&mut io::Cursor::new(wire_bad.as_bytes()), &mut out_bad, &mut session, None, None)
            .unwrap();
        let r_bad = parse_json(String::from_utf8(out_bad).unwrap().trim()).unwrap();
        assert_eq!(r_bad.get("result").unwrap().get("isError"), Some(&Json::Bool(true)));
        assert!(session.state.outline.is_none());

        // Valid ibom:<dir> in eval and export writes cleanly inside sandbox
        let wire_ok = concat!(
            "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(20,15)\",\"out\":[\"ibom:out_eval\"]}}}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"export\",\"arguments\":{\"paths\":[\"ibom:out_exp\"]}}}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":4,\"method\":\"tools/call\",\"params\":{\"name\":\"export\",\"arguments\":{\"paths\":[\"ibom:../escape\"]}}}\n",
        );
        let mut out_ok = Vec::new();
        run_mcp_loop(&mut io::Cursor::new(wire_ok.as_bytes()), &mut out_ok, &mut session, None, None)
            .unwrap();
        let resps: Vec<Json> = String::from_utf8(out_ok)
            .unwrap()
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| parse_json(l).unwrap())
            .collect();
        assert_eq!(resps.len(), 3);
        assert_eq!(resps[0].get("result").unwrap().get("isError"), Some(&Json::Bool(false)));
        assert_eq!(resps[1].get("result").unwrap().get("isError"), Some(&Json::Bool(false)));
        assert_eq!(resps[2].get("result").unwrap().get("isError"), Some(&Json::Bool(true)));
        assert_eq!(
            fs::read_to_string(dir.join("out_eval/board_ibom.html")).unwrap(),
            "<html>ibom</html>"
        );
        assert_eq!(
            fs::read_to_string(dir.join("out_exp/board_ibom.html")).unwrap(),
            "<html>ibom</html>"
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_r5_mcp_export_cap_dotdir_and_atomic_rollback() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_r5_mcp_sec_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("regfile"), b"x").unwrap();

        let mut session = Session::new(Some(dir.clone()));

        // P0-3: combined file_outs + plugin_outs > MAX_EXPORT_PATHS_PER_CALL (16) rejected
        let mut too_many = Vec::new();
        for i in 0..10 {
            too_many.push(format!("f{}.png", i));
        }
        for i in 0..7 {
            too_many.push(format!("ibom:d{}", i));
        }
        assert!(split_export_entries(&too_many, Some(&dir)).is_err());

        // P0-1: dot-dir, ':', '.', and regular-file ancestor rejected in split_export_entries
        for bad in [
            "ibom:.tracera/plugins/planted",
            "ibom:.vscode",
            "3d-html:a:b",
            "ibom:.",
            "ibom:regfile/sub",
        ] {
            let err = split_export_entries(&[bad.to_string()], Some(&dir));
            assert!(err.is_err(), "expected split_export_entries rejection for '{}'", bad);
        }

        // P1-4: eval with valid file_out + failing plugin_out must NOT write file_out or create out_dir
        let wire = "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(20,15)\",\"out\":[\"partial.kicad_pcb\",\"ibom:no_plugin_dir\"]}}}\n";
        let mut out = Vec::new();
        run_mcp_loop(&mut io::Cursor::new(wire.as_bytes()), &mut out, &mut session, None, None).unwrap();
        let resp = parse_json(String::from_utf8(out).unwrap().trim()).unwrap();
        assert_eq!(resp.get("result").unwrap().get("isError"), Some(&Json::Bool(true)));
        assert!(session.state.outline.is_none(), "session must be rolled back");
        assert!(!dir.join("partial.kicad_pcb").exists(), "file_out must not be written on plugin failure");
        assert!(!dir.join("no_plugin_dir").exists(), "plugin out_dir must not be created on failure");

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_trace_dir_safety_and_collision_allocation() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_trace_dir_sec_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        // 1. Reject .git path and regular file
        assert!(open_safe_trace_dir_file(&dir.join(".git/traces")).is_err());
        let reg = dir.join("not_a_dir");
        fs::write(&reg, b"hi").unwrap();
        assert!(open_safe_trace_dir_file(&reg).is_err());

        // 2. Reject live and dangling symlinks (Unix)
        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            let real_dir = dir.join("real_traces");
            fs::create_dir_all(&real_dir).unwrap();
            let live_link = dir.join("link_traces");
            symlink(&real_dir, &live_link).unwrap();
            assert!(
                open_safe_trace_dir_file(&live_link).is_err(),
                "symlink --trace-dir must be rejected"
            );
            let dangling = dir.join("dangling_traces");
            symlink(dir.join("missing_target"), &dangling).unwrap();
            assert!(
                open_safe_trace_dir_file(&dangling).is_err(),
                "dangling symlink --trace-dir must be rejected"
            );
            // Symlink ancestor component (<symlink_dir>/td and <symlink_dir>/sub/td) must be rejected
            let nested_under_link = live_link.join("td");
            assert!(
                open_safe_trace_dir_file(&nested_under_link).is_err(),
                "<symlink_dir>/td must be rejected"
            );
            let existing_sub = real_dir.join("existing_sub");
            fs::create_dir_all(&existing_sub).unwrap();
            assert!(
                open_safe_trace_dir_file(&live_link.join("existing_sub")).is_err(),
                "<symlink_dir>/existing_sub must be rejected"
            );
        }

        // 3. Creates missing nested dir & unique session files on repeated calls
        let nested = dir.join("nested/traces");
        let (p1, f1) = open_safe_trace_dir_file(&nested).unwrap();
        let (p2, f2) = open_safe_trace_dir_file(&nested).unwrap();
        drop((f1, f2));
        assert_ne!(p1, p2);
        assert!(p1.file_name().unwrap().to_string_lossy().starts_with("session_"));
        assert!(p2.file_name().unwrap().to_string_lossy().starts_with("session_"));
        assert!(p1.is_file() && p2.is_file());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_mcp_trace_dir_live_flush_eval_tx_error_and_plugin_rollback() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_mcp_trace_loop_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let trace_dir = dir.join("traces");

        let (trace_path, mut trace_file) = open_safe_trace_dir_file(&trace_dir).unwrap();
        let mut session = Session::new(Some(dir.clone()));
        session.enable_trace();

        let wire = concat!(
            // 1. Valid eval
            "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(20, 15)\\nR1 = res(\\\"0603\\\", \\\"10k\\\") | at(6, 7.5)\\nR2 = res(\\\"0603\\\", \\\"10k\\\") | at(14, 7.5)\\nnet(\\\"S\\\", [R1.1, R2.1])\\nautoroute()\"}}}\n",
            // 2. tx checkpoint + reset + undo
            "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":{\"name\":\"tx\",\"arguments\":{\"action\":\"checkpoint\",\"tag\":\"cp1\"}}}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"tx\",\"arguments\":{\"action\":\"reset\"}}}\n",
            // 3. tx error (undo on empty stack after reset)
            "{\"jsonrpc\":\"2.0\",\"id\":4,\"method\":\"tools/call\",\"params\":{\"name\":\"tx\",\"arguments\":{\"action\":\"undo\"}}}\n",
            // 4. Failing eval (parse/runtime error)
            "{\"jsonrpc\":\"2.0\",\"id\":5,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"definitely_not_valid((\"}}}\n",
            // 5. Eval that succeeds then fails plugin export -> triggers *session = backup rollback
            "{\"jsonrpc\":\"2.0\",\"id\":6,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(25, 15)\",\"out\":[\"partial.kicad_pcb\",\"ibom:no_plugin\"]}}}\n",
            // 6. Follow-up valid eval after rollback -> trace MUST still be active!
            "{\"jsonrpc\":\"2.0\",\"id\":7,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(30, 20)\"}}}\n",
        );

        let mut out = Vec::new();
        run_mcp_loop(
            &mut io::Cursor::new(wire.as_bytes()),
            &mut out,
            &mut session,
            None,
            Some(&mut trace_file),
        )
        .unwrap();
        drop(trace_file);

        let raw = fs::read_to_string(&trace_path).unwrap();
        let events: Vec<Json> = raw
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| parse_json(l).expect("every trace line must be valid JSON"))
            .collect();
        assert!(events.len() >= 10, "expected >= 10 trace events, got {}", events.len());

        // Monotonic sequence numbers n = 0, 1, 2, ...
        for (idx, ev) in events.iter().enumerate() {
            assert_eq!(ev.get("n"), Some(&Json::Int(idx as i64)));
        }

        let types: Vec<&str> = events
            .iter()
            .filter_map(|e| e.get("t").and_then(|v| v.as_str()))
            .collect();
        assert!(types.contains(&"begin"));
        assert!(types.contains(&"board"));
        assert!(types.contains(&"part"));
        assert!(types.contains(&"net"));
        assert!(types.contains(&"check"));
        assert!(types.contains(&"end"));

        // Verify tx, parse error, rollback, and post-rollback eval all landed in the trace
        assert!(raw.contains("\"tx:checkpoint:cp1\""), "missing checkpoint trace: {}", raw);
        assert!(raw.contains("\"tx:reset\""), "missing reset trace");
        assert!(raw.contains("\"tx:undo\""), "missing failed undo trace");
        assert!(raw.contains("\"rollback:export_failed\""), "missing rollback trace");
        assert!(raw.contains("board(30, 20)"), "missing post-rollback eval trace");

        // Confirm at least one error end event with ok=false and error string
        let has_err_end = events.iter().any(|e| {
            e.get("t").and_then(|v| v.as_str()) == Some("end")
                && e.get("ok") == Some(&Json::Bool(false))
                && e.get("error").and_then(|v| v.as_str()).is_some()
        });
        assert!(has_err_end, "expected error end event in trace");

        // Confirm session state reflects the final post-rollback eval (30x20), not rolled-back 25x15
        let bb = session.state.outline.as_ref().unwrap().bbox();
        assert_eq!(bb.width(), 30_000_000);
        assert_eq!(bb.height(), 20_000_000);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_catch_unwind_isolates_panic_and_preserves_session_in_release() {
        let mut session = Session::new(None);
        session.enable_trace();

        // 1. Seed a valid 25x18 board via normal MCP eval
        let seed_wire = "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(25, 18)\\nR1 = res(\\\"0603\\\", \\\"10k\\\") | at(12.5, 9)\"}}}\n";
        let mut seed_out = Vec::new();
        run_mcp_loop(
            &mut io::Cursor::new(seed_wire.as_bytes()),
            &mut seed_out,
            &mut session,
            None,
            None,
        )
        .unwrap();
        let seed_resp = parse_json(String::from_utf8(seed_out).unwrap().trim()).unwrap();
        assert_eq!(
            seed_resp.get("result").unwrap().get("isError"),
            Some(&Json::Bool(false))
        );
        assert_eq!(session.state.outline.as_ref().unwrap().bbox().width(), 25_000_000);
        assert!(session.state.components.contains_key("R1"));
        let _ = session.drain_trace_jsonl();

        // 2. Trigger a real panic inside the isolated tool-call boundary (proves panic = "unwind"
        //    actually unwinds and rolls back under both debug and --release profiles!),
        //    including when session.trace was lost inside the panicking call!
        let rev_before = session.trace.as_ref().unwrap().rev();
        let (resp, panicked) =
            execute_tool_call_isolated(&mut session, Json::Int(42), "inspect", |s| {
                s.state = Default::default();
                s.trace = None;
                panic!("synthetic internal panic for catch_unwind release verification");
            });
        assert!(panicked);
        assert_eq!(resp.get("id"), Some(&Json::Int(42)));
        let res_obj = resp.get("result").expect("panic must return JSON-RPC result");
        assert_eq!(res_obj.get("isError"), Some(&Json::Bool(true)));
        let msg = res_obj
            .get("content")
            .unwrap()
            .as_arr()
            .unwrap()[0]
            .get("text")
            .unwrap()
            .as_str()
            .unwrap();
        assert!(
            msg.contains("ERR_EVAL (rolled back) | internal panic isolated"),
            "unexpected panic response: {}",
            msg
        );

        // 3. Session state must be fully rolled back and trace must emit matching begin + end
        let bb = session
            .state
            .outline
            .as_ref()
            .expect("board outline must be preserved after rollback")
            .bbox();
        assert_eq!(bb.width(), 25_000_000);
        assert_eq!(bb.height(), 18_000_000);
        assert!(session.state.components.contains_key("R1"));
        assert_eq!(session.trace.as_ref().unwrap().rev(), rev_before + 1);
        let trace_after = session.drain_trace_jsonl().unwrap_or_default();
        let panic_evs: Vec<Json> = trace_after
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| parse_json(l).unwrap())
            .collect();
        assert!(
            panic_evs.len() >= 2,
            "expected begin + end in panic trace: {}",
            trace_after
        );
        assert_eq!(
            panic_evs.first().unwrap().get("t").and_then(|v| v.as_str()),
            Some("begin"),
            "begin must precede end in panic trace: {}",
            trace_after
        );
        assert_eq!(
            panic_evs.first().unwrap().get("source").and_then(|v| v.as_str()),
            Some("panic:inspect")
        );
        assert_eq!(
            panic_evs.first().unwrap().get("rev"),
            Some(&Json::Int((rev_before + 1) as i64))
        );
        let panic_end = panic_evs.last().unwrap();
        assert_eq!(panic_end.get("t").and_then(|v| v.as_str()), Some("end"));
        assert_eq!(panic_end.get("ok"), Some(&Json::Bool(false)));
        assert_eq!(
            panic_end.get("error").and_then(|v| v.as_str()),
            Some("internal panic isolated")
        );

        // 4. Server loop must remain healthy and serve follow-up requests on the same session
        let follow_wire = concat!(
            "{\"jsonrpc\":\"2.0\",\"id\":43,\"method\":\"ping\"}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":44,\"method\":\"tools/call\",\"params\":{\"name\":\"inspect\",\"arguments\":{\"view\":\"parts\"}}}\n",
        );
        let mut follow_out = Vec::new();
        run_mcp_loop(
            &mut io::Cursor::new(follow_wire.as_bytes()),
            &mut follow_out,
            &mut session,
            None,
            None,
        )
        .unwrap();
        let follow_resps: Vec<Json> = String::from_utf8(follow_out)
            .unwrap()
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| parse_json(l).unwrap())
            .collect();
        assert_eq!(follow_resps.len(), 2);
        assert_eq!(follow_resps[0].get("id"), Some(&Json::Int(43)));
        assert!(follow_resps[0].get("result").is_some());
        assert_eq!(follow_resps[1].get("id"), Some(&Json::Int(44)));
        assert_eq!(
            follow_resps[1].get("result").unwrap().get("isError"),
            Some(&Json::Bool(false))
        );
        let parts_txt = follow_resps[1]
            .get("result")
            .unwrap()
            .get("content")
            .unwrap()
            .as_arr()
            .unwrap()[0]
            .get("text")
            .unwrap()
            .as_str()
            .unwrap();
        assert!(parts_txt.contains("R1"), "post-panic inspect must see R1: {}", parts_txt);
    }

    #[test]
    fn test_mcp_gltf_detailed_parts_format_parsing_and_dispatch() {
        let dir = std::env::temp_dir().join(format!(
            "tracera_mcp_gltf_parts_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let (files, plugins) = split_export_entries(
            &[
                "preview.png".into(),
                "gltf-detailed-parts:out_3d".into(),
                "GLTF-DETAILED-PARTS:out_3d_upper".into(),
            ],
            Some(&dir),
        )
        .expect("gltf-detailed-parts must be accepted by MCP format parsing");
        assert_eq!(files, vec!["preview.png".to_string()]);
        assert_eq!(
            plugins,
            vec![
                ("gltf-detailed-parts".to_string(), PathBuf::from("out_3d")),
                (
                    "gltf-detailed-parts".to_string(),
                    PathBuf::from("out_3d_upper")
                ),
            ]
        );

        #[cfg(unix)]
        {
            fs::create_dir_all(dir.join("plugs/mock3d")).unwrap();
            fs::write(
                dir.join("plugs/mock3d/run.py"),
                r#"import sys, json, base64
req = json.loads(sys.stdin.readline())
m = req["method"]
if m == "export/generate":
    payload = json.dumps({"format": req["params"]["format"], "options": req["params"].get("options", {})}).encode()
    res = {"files": [{"rel_path": "opts.json", "content_b64": base64.b64encode(payload).decode()}]}
else:
    res = {"ok": True}
print(json.dumps({"jsonrpc": "2.0", "id": req["id"], "result": res}))
"#,
            )
            .unwrap();
            fs::write(
                dir.join("plugs/mock3d/tracera-plugin.json"),
                r#"{"schema_version":1,"name":"mock3d","command":["python3","run.py"],"capabilities":["export"],"export_formats":["gltf-detailed","gltf-detailed-parts"]}"#,
            )
            .unwrap();

            let cfg = PluginHostConfig {
                allow_plugins: vec!["mock3d".into()],
                plugin_dirs: vec![dir.join("plugs")],
                ..Default::default()
            };
            let mut session = Session::with_plugins(Some(dir.clone()), Some(dir.clone()), cfg);
            let wire = concat!(
                "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{\"name\":\"eval\",\"arguments\":{\"code\":\"board(20,15)\",\"out\":[\"gltf-detailed-parts:out_eval\"]}}}\n",
                "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":{\"name\":\"export\",\"arguments\":{\"paths\":[\"gltf-detailed-parts:out_exp\"]}}}\n",
            );
            let mut out = Vec::new();
            run_mcp_loop(
                &mut io::Cursor::new(wire.as_bytes()),
                &mut out,
                &mut session,
                None,
                None,
            )
            .unwrap();
            let resps: Vec<Json> = String::from_utf8(out)
                .unwrap()
                .lines()
                .filter(|l| !l.trim().is_empty())
                .map(|l| parse_json(l).unwrap())
                .collect();
            assert_eq!(resps.len(), 2);
            assert_eq!(resps[0].get("result").unwrap().get("isError"), Some(&Json::Bool(false)));
            assert_eq!(resps[1].get("result").unwrap().get("isError"), Some(&Json::Bool(false)));

            for sub in ["out_eval", "out_exp"] {
                let j = parse_json(&fs::read_to_string(dir.join(sub).join("opts.json")).unwrap())
                    .unwrap();
                assert_eq!(j.get("format").and_then(|v| v.as_str()), Some("gltf-detailed"));
                assert_eq!(
                    j.get("options").and_then(|o| o.get("gltf_parts")),
                    Some(&Json::Bool(true))
                );
            }
        }

        let _ = fs::remove_dir_all(&dir);
    }
}
