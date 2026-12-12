//! Newline-delimited JSON-RPC 2.0 stdio MCP server (< 950 o200k tokens for 4 tools) (§7).
//! - Zero non-JSON output on stdout (diagnostics to stderr only).
//! - Panic isolation via `catch_unwind` against Arc-CoW cloned state.

use std::collections::BTreeMap;
use std::fs::OpenOptions;
use std::io::{self, BufRead, Read, Write};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::PathBuf;

use tracera_core::MAX_PAYLOAD_BYTES;
use tracera_render::RenderView;

use crate::json::{parse_json, Json};
use crate::session::Session;

pub fn run_mcp_stdio(root: Option<PathBuf>) -> io::Result<()> {
    run_mcp_stdio_with_log(root, None)
}

pub fn run_mcp_stdio_with_log(root: Option<PathBuf>, log_path: Option<PathBuf>) -> io::Result<()> {
    let sandbox = root.or_else(|| std::env::current_dir().ok());
    let mut session = Session::new(sandbox);
    let mut log_file = match log_path {
        Some(p) => Some(OpenOptions::new().create(true).append(true).open(p)?),
        None => None,
    };
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = stdout.lock();
    let mut reader = io::BufReader::new(stdin.lock());
    let mut line = String::new();

    loop {
        line.clear();
        let n = {
            let mut limited = (&mut reader).take((MAX_PAYLOAD_BYTES + 1) as u64);
            limited.read_line(&mut line)?
        };
        if n == 0 {
            break;
        }
        if line.len() > MAX_PAYLOAD_BYTES {
            // Drain remainder of oversized line until '\n' or EOF so the stream never desyncs!
            if !line.ends_with('\n') {
                let mut discard = Vec::new();
                let _ = reader.read_until(b'\n', &mut discard);
            }
            let err = jsonrpc_error(Json::Null, -32700, "message exceeds 1 MiB limit");
            writeln!(out, "{}", err.to_json_line())?;
            out.flush()?;
            continue;
        }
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
        let id = req.get("id").cloned();
        let method = req.get("method").and_then(|v| v.as_str()).unwrap_or("");
        let params = req.get("params");

        // Notifications (no id or notifications/*) receive NO reply per JSON-RPC 2.0 / MCP!
        if id.is_none() || method.starts_with("notifications/") {
            continue;
        }
        let id_val = id.unwrap();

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
                        "Tracera 2L PCB engine (4 tools: eval, inspect, tx, export). Call inspect(topic=\"core\") once for DSL syntax. Declare pour(\"GND\", layer=\"bottom\") BEFORE autoroute(). Check ERC=0 DRC=0 UNROUTED=0 and inspect rendered PNGs before fab export."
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
                let tool_name = params
                    .and_then(|p| p.get("name"))
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let args = params.and_then(|p| p.get("arguments"));
                let backup = session.state.clone();
                let call_res = catch_unwind(AssertUnwindSafe(|| {
                    handle_tool_call(&mut session, tool_name, args)
                }));
                match call_res {
                    Ok((text, is_err)) => jsonrpc_ok(id_val, mcp_text_result(&text, is_err)),
                    Err(_) => {
                        session.state = backup;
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

fn handle_tool_call(session: &mut Session, name: &str, args: Option<&Json>) -> (String, bool) {
    match name {
        "eval" => {
            let code = match args.and_then(|a| a.get("code")).and_then(|v| v.as_str()) {
                Some(s) => s,
                None => return ("ERR_EVAL | missing required 'code' string".into(), true),
            };
            let strict = args
                .and_then(|a| a.get("strict"))
                .and_then(|v| v.as_bool())
                .unwrap_or(true);
            let view_s = args
                .and_then(|a| a.get("view"))
                .and_then(|v| v.as_str())
                .unwrap_or("both");
            let view = match RenderView::parse(view_s) {
                Ok(v) => v,
                Err(e) => return (format!("ERR_EVAL | {}", e.msg), true),
            };
            let out_paths: Vec<String> = args
                .and_then(|a| a.get("out"))
                .and_then(|v| v.as_arr())
                .map(|arr| {
                    arr.iter()
                        .filter_map(|x| x.as_str().map(String::from))
                        .collect()
                })
                .unwrap_or_default();
            match session.eval(code, strict, &out_paths, view) {
                Ok(res) => (session.format_eval_summary(&res, true), false),
                Err(e) => (format!("ERR_EVAL (rolled back) | {}", e.msg), true),
            }
        }
        "inspect" => {
            let view = args.and_then(|a| a.get("view")).and_then(|v| v.as_str());
            let part = args.and_then(|a| a.get("part")).and_then(|v| v.as_str());
            let net = args.and_then(|a| a.get("net")).and_then(|v| v.as_str());
            let lint = args
                .and_then(|a| a.get("lint"))
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            let topic = args.and_then(|a| a.get("topic")).and_then(|v| v.as_str());
            match session.inspect(view, part, net, lint, topic) {
                Ok(text) => (text, false),
                Err(e) => (format!("ERR | {}", e.msg), true),
            }
        }
        "tx" => {
            let action = match args.and_then(|a| a.get("action")).and_then(|v| v.as_str()) {
                Some(s) => s,
                None => return ("ERR | missing 'action' (checkpoint|rollback|undo|reset)".into(), true),
            };
            let tag = args.and_then(|a| a.get("tag")).and_then(|v| v.as_str());
            match session.tx(action, tag) {
                Ok(msg) => (msg, false),
                Err(e) => (format!("ERR | {}", e.msg), true),
            }
        }
        "export" => {
            let paths: Vec<String> = args
                .and_then(|a| a.get("paths"))
                .and_then(|v| v.as_arr())
                .map(|arr| {
                    arr.iter()
                        .filter_map(|x| x.as_str().map(String::from))
                        .collect()
                })
                .unwrap_or_default();
            if paths.is_empty() {
                return ("ERR | export requires non-empty 'paths' array".into(), true);
            }
            let view_s = args
                .and_then(|a| a.get("view"))
                .and_then(|v| v.as_str())
                .unwrap_or("both");
            let view = match RenderView::parse(view_s) {
                Ok(v) => v,
                Err(e) => return (format!("ERR | {}", e.msg), true),
            };
            let strict = args
                .and_then(|a| a.get("strict"))
                .and_then(|v| v.as_bool())
                .unwrap_or(true);
            match session.export_paths(&paths, view, strict, None) {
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
            "Evaluate Tracera-Pipe PCB code transactionally, verify ERC/DRC/connectivity, and optionally write outputs.",
            vec![
                ("code", prop("string", "Tracera-Pipe script")),
                ("strict", prop("boolean", "Gate fab exports (.zip/.drl/.csv) on clean ERC/DRC (default true)")),
                ("out", str_arr("Output paths (.zip, .kicad_pcb, bom.csv, cpl.csv, .png, .svg, .gltf, .step)")),
                ("view", prop("string", "PNG view: both|layers|top|bottom|in1|in2")),
            ],
            &["code"],
        ),
        make_tool(
            "inspect",
            "Read-only PCB inspection: bulk parts/nets tables, part/net drill-down, ERC/DRC lint, or DSL docs.",
            vec![
                ("view", prop("string", "Bulk table: parts|nets")),
                ("part", prop("string", "Component refdes (e.g. U1)")),
                ("net", prop("string", "Net name (e.g. 3V3)")),
                ("lint", prop("boolean", "Return ERC/DRC/lint diagnostics with coordinates")),
                ("topic", prop("string", "Docs topic: core|footprints|routing|assembly|rules")),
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
            "Batch export Gerbers (.zip), KiCad 8 (.kicad_pcb), BOM/CPL (.csv), PNG, SVG, glTF, or STEP.",
            vec![
                ("paths", str_arr("Output file paths")),
                ("view", prop("string", "PNG view: both|layers|top|bottom|in1|in2")),
                ("strict", prop("boolean", "Refuse fab exports if ERC/DRC/unrouted > 0 (default true)")),
            ],
            &["paths"],
        ),
    ])
}
