//! Newline-delimited JSON-RPC 2.0 stdio MCP server (< 950 o200k tokens for 4 tools) (§7).
//! - Zero non-JSON output on stdout (diagnostics to stderr only).
//! - Panic isolation via `catch_unwind` against full `Session` snapshot (Arc-CoW `BoardState`).

use std::collections::BTreeMap;
use std::fs::{self, File, OpenOptions};
use std::io::{self, BufRead, Read, Write};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};

use tracera_core::MAX_PAYLOAD_BYTES;
use tracera_render::RenderView;

use crate::json::{parse_json, Json};
use crate::plugins::PluginHostConfig;
use crate::session::Session;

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

pub fn run_mcp_stdio_with_config(
    root: Option<PathBuf>,
    log_path: Option<PathBuf>,
    plugin_config: PluginHostConfig,
) -> io::Result<()> {
    let sandbox = root.or_else(|| std::env::current_dir().ok());
    let mut session = Session::with_plugins(sandbox.clone(), sandbox, plugin_config);
    let mut log_file = match log_path {
        Some(p) => Some(open_safe_log_file(&p)?),
        None => None,
    };
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = stdout.lock();
    let mut reader = io::BufReader::new(stdin.lock());
    run_mcp_loop(&mut reader, &mut out, &mut session, log_file.as_mut())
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
                let backup = session.clone();
                let call_res = catch_unwind(AssertUnwindSafe(|| {
                    handle_tool_call(session, tool_name, args)
                }));
                match call_res {
                    Ok((text, is_err)) => jsonrpc_ok(id_val, mcp_text_result(&text, is_err)),
                    Err(_) => {
                        *session = backup;
                        jsonrpc_ok(
                            id_val,
                            mcp_text_result("ERR_EVAL (rolled back) | internal panic isolated", true),
                        )
                    }
                }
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
            let _strict = match opt_bool(args_map, "strict", true) {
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
            // Gate unclean fabrication outputs unless force_export=true (debug .png/.svg/.kicad_pcb/.gltf/.step remain writable).
            let gate_fab = !force_export;
            match session.eval(code, gate_fab, &out_paths, view) {
                Ok(res) => (session.format_eval_summary(&res, true), false),
                Err(e) => (format!("ERR_EVAL (rolled back) | {}", e.msg), true),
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
            let _strict = match opt_bool(args_map, "strict", true) {
                Ok(b) => b,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            let force_export = match opt_bool(args_map, "force_export", false) {
                Ok(b) => b,
                Err(e) => return (format!("ERR | {}", e), true),
            };
            // Gate unclean fabrication outputs unless force_export=true (debug .png/.svg/.kicad_pcb/.gltf/.step remain writable).
            let gate_fab = !force_export;
            match session.export_paths(&paths, view, gate_fab, None) {
                Ok(r) => {
                    let mut parts = Vec::new();
                    if !r.wrote.is_empty() {
                        parts.push(format!("wrote: {}", r.wrote.join(", ")));
                    }
                    if !r.refused.is_empty() {
                        parts.push(format!("refused(strict): {}", r.refused.join(", ")));
                    }
                    let all_refused = r.wrote.is_empty() && !r.refused.is_empty();
                    (parts.join(" | "), all_refused)
                }
                Err(e) => (format!("ERR | {}", e.msg), true),
            }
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
        run_mcp_loop(&mut reader, &mut out, &mut session, None).unwrap();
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
        // 1. eval with strict=false, out=[preview.png, board.kicad_pcb, board.zip] -> debug files written, zip refused
        // 2. export with strict=false, paths=[board.zip, board.drl, board.gtl, cpl.csv] -> all refused (isError=true)
        // 3. export with force_export=true, paths=[board.zip] -> written (isError=false)
        let dirty_code = "board(20,15)\\nR1 = res(\\\"0603\\\", \\\"10k\\\") | at(5,7.5)\\nR2 = res(\\\"0603\\\", \\\"10k\\\") | at(15,7.5)\\nnet(\\\"SIG\\\", [R1.1, R2.1])\\nnet(\\\"GND\\\", [R1.2, R2.2])";
        let wire12 = format!(
            concat!(
                "{{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{{\"name\":\"eval\",\"arguments\":{{\"code\":\"{}\",\"strict\":false,\"out\":[\"preview.png\",\"board.kicad_pcb\",\"board.zip\"]}}}}}}\n",
                "{{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",\"params\":{{\"name\":\"export\",\"arguments\":{{\"paths\":[\"board.zip\",\"board.drl\",\"board.gtl\",\"cpl.csv\"],\"strict\":false}}}}}}\n",
            ),
            dirty_code
        );

        let mut session = Session::new(Some(dir.clone()));
        let mut out12 = Vec::new();
        run_mcp_loop(&mut io::Cursor::new(wire12.as_bytes()), &mut out12, &mut session, None)
            .unwrap();
        let resps12: Vec<Json> = String::from_utf8(out12)
            .unwrap()
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| parse_json(l).unwrap())
            .collect();
        assert_eq!(resps12.len(), 2);

        // 1. Debug outputs written, fab zip refused even with strict=false
        assert!(dir.join("preview.png").exists());
        assert!(dir.join("board.kicad_pcb").exists());
        assert!(!dir.join("board.zip").exists());

        // 2. export(strict=false) without force_export refuses all fab formats
        assert_eq!(resps12[1].get("result").unwrap().get("isError"), Some(&Json::Bool(true)));
        assert!(!dir.join("board.zip").exists());
        assert!(!dir.join("board.drl").exists());
        assert!(!dir.join("board.gtl").exists());
        assert!(!dir.join("cpl.csv").exists());

        // 3. export(force_export=true) succeeds
        let wire3 = "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"export\",\"arguments\":{\"paths\":[\"board.zip\"],\"force_export\":true}}}\n";
        let mut out3 = Vec::new();
        run_mcp_loop(&mut io::Cursor::new(wire3.as_bytes()), &mut out3, &mut session, None)
            .unwrap();
        let resp3 = parse_json(String::from_utf8(out3).unwrap().trim()).unwrap();
        assert_eq!(resp3.get("result").unwrap().get("isError"), Some(&Json::Bool(false)));
        assert!(dir.join("board.zip").exists());

        let _ = fs::remove_dir_all(&dir);
    }
}
