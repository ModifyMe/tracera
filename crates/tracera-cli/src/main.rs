//! Single `tracera` binary — CLI + embedded 4-tool `tracera mcp` server (§7).

use std::collections::VecDeque;
use std::ffi::OsString;
use std::fs;
use std::io::{self, Read};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use tracera_mcp::{
    core_spec_text, discover_plugins, is_valid_plugin_name, run_mcp_stdio_with_trace,
    try_topic_spec_text, EvalStatus, ExportTarget, PluginHostConfig, RenderView, Session,
    StdioPluginHost,
};

const GBNF_GRAMMAR: &str = include_str!("../../../grammar/tracera_pipe.gbnf");

fn main() -> ExitCode {
    let args: Vec<OsString> = std::env::args_os().skip(1).collect();
    match run_with_args(args) {
        Ok(code) => code,
        Err(e) => {
            eprintln!("ERR_EVAL | {}", e);
            ExitCode::from(1)
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum InputKind {
    Trc,
    KicadPcb,
    KicadSch,
}

struct InputSource {
    src: String,
    kind: InputKind,
    pro_src: Option<String>,
    dru_src: Option<String>,
    base_dir: Option<PathBuf>,
}

fn detect_input_kind(path: Option<&str>, src: &str) -> InputKind {
    if let Some(p) = path {
        let lower = p.to_ascii_lowercase();
        if lower.ends_with(".kicad_sch") {
            return InputKind::KicadSch;
        }
        if lower.ends_with(".kicad_pcb") {
            return InputKind::KicadPcb;
        }
    }
    let trimmed = src.trim_start();
    if trimmed.starts_with("(kicad_sch") {
        InputKind::KicadSch
    } else if trimmed.starts_with("(kicad_pcb") {
        InputKind::KicadPcb
    } else {
        InputKind::Trc
    }
}

fn strip_bom(mut s: String) -> String {
    if s.starts_with('\u{FEFF}') {
        s.drain(..'\u{FEFF}'.len_utf8());
    }
    s
}

fn read_optional_companion(path: &Path) -> Result<Option<String>, String> {
    match fs::read_to_string(path) {
        Ok(s) => Ok(Some(strip_bom(s))),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(format!("failed to read companion {}: {}", path.display(), e)),
    }
}

#[inline(never)]
fn read_input_source(path: Option<String>) -> Result<InputSource, String> {
    if let Some(p) = path.filter(|s| s != "-") {
        let src = strip_bom(
            fs::read_to_string(&p).map_err(|e| format!("failed to read {}: {}", p, e))?,
        );
        let kind = detect_input_kind(Some(&p), &src);
        let base_dir = fs::canonicalize(&p)
            .ok()
            .and_then(|c| c.parent().map(PathBuf::from));
        let (pro_src, dru_src) = if kind == InputKind::KicadPcb {
            let pb = PathBuf::from(&p);
            (
                read_optional_companion(&pb.with_extension("kicad_pro"))?,
                read_optional_companion(&pb.with_extension("kicad_dru"))?,
            )
        } else {
            (None, None)
        };
        Ok(InputSource {
            src,
            kind,
            pro_src,
            dru_src,
            base_dir,
        })
    } else {
        let mut buf = String::new();
        io::stdin()
            .read_to_string(&mut buf)
            .map_err(|e| format!("stdin read failed: {}", e))?;
        let buf = strip_bom(buf);
        let kind = detect_input_kind(None, &buf);
        Ok(InputSource {
            src: buf,
            kind,
            pro_src: None,
            dru_src: None,
            base_dir: None,
        })
    }
}

#[inline(never)]
fn parse_plugin_flags(pargs: &mut pico_args::Arguments) -> Result<PluginHostConfig, String> {
    let mut cfg = PluginHostConfig::default();
    while let Some(csv) = pargs
        .opt_value_from_str::<_, String>("--allow-plugins")
        .map_err(|e| e.to_string())?
    {
        let mut added_any = false;
        for part in csv.split(',') {
            let t = part.trim();
            if !t.is_empty() {
                added_any = true;
                if !cfg.allow_plugins.iter().any(|x| x == t) {
                    cfg.allow_plugins.push(t.to_string());
                }
            }
        }
        if !added_any {
            return Err("--allow-plugins requires at least one non-empty plugin name".to_string());
        }
    }
    while let Some(d) = pargs
        .opt_value_from_str::<_, PathBuf>("--plugin-dir")
        .map_err(|e| e.to_string())?
    {
        cfg.plugin_dirs.push(d);
    }
    while let Some(d) = pargs
        .opt_value_from_str::<_, PathBuf>("--module-dir")
        .map_err(|e| e.to_string())?
    {
        cfg.module_dirs.push(d);
    }
    cfg.trust_workspace_plugins = pargs.contains("--trust-workspace-plugins");
    cfg.allow_plugin_net = pargs.contains("--allow-plugin-net");
    cfg.offline = pargs.contains("--offline");
    Ok(cfg)
}

fn split_dashdash(args: Vec<OsString>) -> Result<(Vec<OsString>, VecDeque<String>), String> {
    if let Some(idx) = args.iter().position(|a| a == "--") {
        let before = args[..idx].to_vec();
        let mut after = VecDeque::with_capacity(args.len() - idx - 1);
        for a in &args[idx + 1..] {
            let s = a
                .to_str()
                .ok_or_else(|| "non-UTF-8 positional argument after '--'".to_string())?;
            after.push_back(s.to_string());
        }
        Ok((before, after))
    } else {
        Ok((args, VecDeque::new()))
    }
}

fn take_opt_pos(
    pargs: &mut pico_args::Arguments,
    dd: &mut VecDeque<String>,
) -> Result<Option<String>, String> {
    if let Some(s) = pargs.opt_free_from_str::<String>().map_err(|e| e.to_string())? {
        if s.starts_with('-') && s != "-" {
            return Err(format!("unknown option '{}' (use '--' before filenames starting with '-')", s));
        }
        return Ok(Some(s));
    }
    Ok(dd.pop_front())
}

fn take_req_pos(
    pargs: &mut pico_args::Arguments,
    dd: &mut VecDeque<String>,
    err_msg: &str,
) -> Result<String, String> {
    take_opt_pos(pargs, dd)?.ok_or_else(|| err_msg.to_string())
}

fn validate_export_ext(path: &str, allowed: &[&str], context: &str) -> Result<(), String> {
    let lower = path.to_ascii_lowercase();
    if allowed
        .iter()
        .any(|ext| lower.ends_with(&format!(".{}", ext)))
    {
        Ok(())
    } else {
        let list: Vec<String> = allowed.iter().map(|e| format!(".{}", e)).collect();
        Err(format!("{} '{}' must end with {}", context, path, list.join(" or ")))
    }
}

#[inline(never)]
fn run_plugin_subcommand(
    mut pargs: pico_args::Arguments,
    mut dd: VecDeque<String>,
) -> Result<ExitCode, String> {
    if pargs.contains(["-h", "--help"]) {
        print_usage();
        return Ok(ExitCode::SUCCESS);
    }
    let Some(action) = pargs.subcommand().map_err(|e| e.to_string())? else {
        return Err("`tracera plugin` requires <list|info|init|run|check>".to_string());
    };
    if pargs.contains(["-h", "--help"]) {
        print_usage();
        return Ok(ExitCode::SUCCESS);
    }
    match action.as_str() {
        "list" => {
            let cfg = parse_plugin_flags(&mut pargs)?;
            reject_remaining_args(pargs, dd)?;
            let list = discover_plugins(&cfg, None);
            if list.is_empty() {
                println!("(no plugins discovered)");
            } else {
                println!("name\tversion\tcaps\tdir");
                for m in list {
                    println!(
                        "{}\t{}\t{}\t{}",
                        m.name,
                        m.version,
                        m.capabilities.join(","),
                        m.manifest_dir.display()
                    );
                }
            }
            Ok(ExitCode::SUCCESS)
        }
        "info" => {
            let cfg = parse_plugin_flags(&mut pargs)?;
            let name = take_req_pos(&mut pargs, &mut dd, "`tracera plugin info` requires <name>")?;
            reject_remaining_args(pargs, dd)?;
            let list = discover_plugins(&cfg, None);
            let m = list
                .into_iter()
                .find(|p| p.name == name)
                .ok_or_else(|| format!("plugin '{}' not found", name))?;
            println!("name: {}", m.name);
            println!("version: {}", m.version);
            if !m.description.is_empty() {
                println!("description: {}", m.description);
            }
            println!("capabilities: {}", m.capabilities.join(", "));
            if !m.part_prefixes.is_empty() {
                println!("part_prefixes: {}", m.part_prefixes.join(", "));
            }
            if !m.export_formats.is_empty() {
                println!("export_formats: {}", m.export_formats.join(", "));
            }
            if !m.transform_ops.is_empty() {
                println!("transform_ops: {}", m.transform_ops.join(", "));
            }
            if !m.drc_rules.is_empty() {
                println!("drc_rules: {}", m.drc_rules.join(", "));
            }
            println!("network: {} (offline_cache={})", m.net_permission, m.offline_cache);
            println!("manifest: {}", m.manifest_path.display());
            Ok(ExitCode::SUCCESS)
        }
        "init" => {
            let out_dir: Option<PathBuf> = pargs
                .opt_value_from_str("--dir")
                .map_err(|e| e.to_string())?;
            let name = take_req_pos(&mut pargs, &mut dd, "`tracera plugin init` requires <name>")?;
            reject_remaining_args(pargs, dd)?;
            if !is_valid_plugin_name(&name) {
                return Err(format!("invalid plugin name '{}'", name));
            }
            let dir = out_dir.unwrap_or_else(|| PathBuf::from(format!("tracera-plugin-{}", name)));
            fs::create_dir_all(&dir).map_err(|e| format!("mkdir failed: {}", e))?;
            let manifest = format!(
                "{{\"schema_version\":1,\"name\":\"{}\",\"version\":\"0.1.0\",\"protocol\":\"jsonrpc-2.0-stdio\",\"command\":[\"node\",\"index.mjs\"],\"capabilities\":[\"drc\"],\"timeout_ms\":5000,\"permissions\":{{\"network\":false,\"offline_cache\":true}}}}\n",
                name
            );
            let script = format!(
                "import{{readFileSync}}from\"node:fs\";const r=JSON.parse(readFileSync(0,\"utf8\").trim());const res=r.method===\"plugin/info\"?{{name:\"{}\",version:\"0.1.0\"}}:{{violations:[]}};console.log(JSON.stringify({{jsonrpc:\"2.0\",id:r.id,result:res}}));\n",
                name
            );
            fs::write(dir.join("tracera-plugin.json"), manifest)
                .map_err(|e| format!("write manifest failed: {}", e))?;
            fs::write(dir.join("index.mjs"), script)
                .map_err(|e| format!("write script failed: {}", e))?;
            println!("OK | initialized plugin '{}' in {}", name, dir.display());
            Ok(ExitCode::SUCCESS)
        }
        "run" => {
            let mut cfg = parse_plugin_flags(&mut pargs)?;
            let params_json: String = pargs
                .opt_value_from_str("--params")
                .map_err(|e| e.to_string())?
                .unwrap_or_else(|| "{}".to_string());
            let name = take_req_pos(
                &mut pargs,
                &mut dd,
                "`tracera plugin run` requires <name> <method>",
            )?;
            let method = take_req_pos(
                &mut pargs,
                &mut dd,
                "`tracera plugin run` requires <name> <method>",
            )?;
            reject_remaining_args(pargs, dd)?;
            if cfg.allow_plugins.is_empty() {
                cfg.allow_plugins.push(name.clone());
            }
            let host = StdioPluginHost::new(cfg, None);
            let res = host
                .call_raw(&name, &method, &params_json)
                .map_err(|e| e.msg)?;
            println!("{}", res.to_json_line());
            Ok(ExitCode::SUCCESS)
        }
        "check" => {
            let cfg = parse_plugin_flags(&mut pargs)?;
            let dir_s = take_req_pos(
                &mut pargs,
                &mut dd,
                "`tracera plugin check` requires <manifest_dir>",
            )?;
            let dir = PathBuf::from(dir_s);
            reject_remaining_args(pargs, dd)?;
            let host = StdioPluginHost::new(cfg, None);
            let msg = host.check_plugin(&dir).map_err(|e| e.msg)?;
            println!("{}", msg);
            Ok(ExitCode::SUCCESS)
        }
        other => Err(format!(
            "unknown plugin subcommand '{}' (expected list|info|init|run|check)",
            other
        )),
    }
}

fn reject_remaining_args(
    pargs: pico_args::Arguments,
    dd: VecDeque<String>,
) -> Result<(), String> {
    let rem = pargs.finish();
    let mut strs: Vec<String> = rem
        .into_iter()
        .map(|os| os.to_string_lossy().into_owned())
        .collect();
    strs.extend(dd);
    if !strs.is_empty() {
        return Err(format!("unrecognized argument(s): {}", strs.join(" ")));
    }
    Ok(())
}

fn reject_non_pcb_rules_flag(rules_preset: Option<&str>, kind: InputKind) -> Result<(), String> {
    if let Some(preset) = rules_preset {
        if matches!(kind, InputKind::KicadSch) {
            return Err(format!(
                "--rules '{}' is only supported for PCB inputs (.trc / .kicad_pcb), not .kicad_sch schematics",
                preset
            ));
        }
    }
    Ok(())
}

fn schematic_target(path: String, context: &str) -> Result<ExportTarget, String> {
    let lower = path.to_ascii_lowercase();
    if lower.ends_with(".svg") {
        Ok(ExportTarget::schematic_svg(path))
    } else if lower.ends_with(".png") {
        Ok(ExportTarget::schematic_png(path))
    } else {
        Err(format!("{} '{}' must end with .svg or .png", context, path))
    }
}

fn eval_input(
    session: &mut Session,
    input: &InputSource,
    rules_preset: Option<&str>,
    strict: bool,
    targets: &[ExportTarget],
    view: RenderView,
) -> Result<tracera_mcp::SessionEvalResult, String> {
    match input.kind {
        InputKind::KicadPcb => session
            .eval_kicad_with_dru(
                &input.src,
                input.pro_src.as_deref(),
                input.dru_src.as_deref(),
                rules_preset,
                strict,
                targets,
                view,
            )
            .map_err(|e| e.msg),
        InputKind::KicadSch => {
            reject_non_pcb_rules_flag(rules_preset, InputKind::KicadSch)?;
            session
                .eval_kicad_sch(&input.src, strict, targets, view)
                .map_err(|e| e.msg)
        }
        InputKind::Trc => session
            .eval_targets_with_rules(&input.src, rules_preset, strict, targets, view)
            .map_err(|e| e.msg),
    }
}

#[inline(never)]
fn has_git_component(p: &Path) -> bool {
    p.components().any(|comp| {
        matches!(
            comp,
            std::path::Component::Normal(os) if os.to_string_lossy().eq_ignore_ascii_case(".git")
        )
    })
}

#[inline(never)]
fn validate_safe_trace_path(p: &Path) -> Result<(), String> {
    let raw = p.to_string_lossy();
    if p.as_os_str().is_empty() || raw.contains('\0') {
        return Err("--trace path cannot be empty or contain NUL".to_string());
    }
    if has_git_component(p) {
        return Err("refusing to write --trace inside .git/".to_string());
    }
    let mut prefix = PathBuf::new();
    for comp in p.components() {
        prefix.push(comp);
        if let Ok(meta) = fs::symlink_metadata(&prefix) {
            if meta.file_type().is_symlink() {
                return Err(format!(
                    "refusing symlink component '{}' in --trace path",
                    prefix.display()
                ));
            }
            if let Ok(canon) = fs::canonicalize(&prefix) {
                if has_git_component(&canon) {
                    return Err("refusing to write --trace inside .git/".to_string());
                }
            }
        }
    }
    if let Ok(meta) = fs::symlink_metadata(p) {
        if meta.file_type().is_symlink() {
            return Err("refusing symlink target for --trace".to_string());
        }
        if meta.is_dir() {
            return Err("--trace target is an existing directory".to_string());
        }
    }
    Ok(())
}

#[inline(never)]
fn flush_trace_file(path: &Path, session: &mut Session) -> Result<(), String> {
    validate_safe_trace_path(path)?;
    let jsonl = session.drain_trace_jsonl().unwrap_or_default();
    tracera_mcp::sandbox::write_atomic(path, jsonl.as_bytes())
        .map_err(|e| format!("failed to write --trace {}: {}", path.display(), e.msg))
}

fn version_string() -> String {
    format!("tracera {}", env!("CARGO_PKG_VERSION"))
}

fn print_usage() {
    println!(
        "tracera v{} — pure-Rust AI-native 2L-8L PCB & schematic engine, modular plugins, SPICE & KiCad oracle",
        env!("CARGO_PKG_VERSION")
    );
    println!("Usage:");
    println!("  tracera --version | -V | version");
    println!("  tracera spec [--topic core|workflow|footprints|routing|assembly|rules|schematic|plugins] [--gbnf]");
    println!("  tracera eval [--strict] [--force-export] [--critique] [--rules <preset>] [--out board_gerbers.zip] [--kicad board.kicad_pcb]");
    println!("               # NOTE: fab outputs (.zip/.drl/Gerbers/.cpl/ipc356) are refused on failing boards unless --force-export is passed; --strict also exits non-zero on ERC/DRC/UNROUTED");
    println!("               [--kicad-sch circuit.kicad_sch] [--spice circuit.cir] [--schematic out.svg|out.png]");
    println!("               [--bom bom.csv] [--cpl cpl.csv] [--render preview.png] [--view both|layers|top|bottom|in1..in6|schematic]");
    println!("               [--draw blueprint.svg] [--gltf board.gltf [--gltf-parts]] [--step board.step] [--export <fmt>:<dir>] [--trace trace.jsonl]");
    println!("               [--allow-plugins <csv>] [--plugin-dir <dir>] [--module-dir <dir>] [--trust-workspace-plugins] [--allow-plugin-net] [--offline]");
    println!("               [in.trc|board.kicad_pcb|circuit.kicad_sch|-]");
    println!("  tracera schematic [--rules <preset>] [in.trc|in.kicad_sch|-] <out.svg|out.png>");
    println!("  tracera render [--rules <preset>] <in.trc|board.kicad_pcb|circuit.kicad_sch|-> <out.png> [--view both|layers|top|bottom|in1..in6|schematic]");
    println!("  tracera draw [--rules <preset>] <in.trc|board.kicad_pcb|circuit.kicad_sch|-> <out.svg> [--view ...|schematic]");
    println!("  tracera decompile [--rules <preset>] [-o out.trc] [board.kicad_pcb|circuit.kicad_sch|-]");
    println!("  tracera inspect [--json] [--rules <preset>] [--view parts|nets] [--part U1] [--net 3V3] [--topic <t>] [in.trc|board.kicad_pcb|circuit.kicad_sch|-]");
    println!("  tracera lint [--json] [--rules <preset>] [--allow-plugins <csv>] [--plugin-dir <dir>] [in.trc|board.kicad_pcb|circuit.kicad_sch|-]");
    println!("  tracera plugin <list|info|init|run|check> [args...]");
    println!("  tracera mcp [--root <workspace_dir>] [--log <session.jsonl>] [--trace-dir <dir>] [--allow-plugins <csv>] [--plugin-dir <dir>] [--module-dir <dir>]");
}

fn run_with_args(args: Vec<OsString>) -> Result<ExitCode, String> {
    let (before_dd, mut dd) = split_dashdash(args)?;
    let mut pargs = pico_args::Arguments::from_vec(before_dd);
    let Some(sub) = pargs.subcommand().map_err(|e| e.to_string())? else {
        if pargs.contains(["-V", "--version"]) {
            reject_remaining_args(pargs, dd)?;
            println!("{}", version_string());
            return Ok(ExitCode::SUCCESS);
        }
        if pargs.contains(["-h", "--help"]) {
            reject_remaining_args(pargs, dd)?;
            print_usage();
            return Ok(ExitCode::SUCCESS);
        }
        let rem = pargs.finish();
        if rem.is_empty() && dd.is_empty() {
            print_usage();
            return Ok(ExitCode::SUCCESS);
        }
        let mut strs: Vec<String> = rem
            .into_iter()
            .map(|os| os.to_string_lossy().into_owned())
            .collect();
        strs.extend(dd);
        return Err(format!("unrecognized argument(s): {}", strs.join(" ")));
    };

    if sub != "plugin" && pargs.contains(["-h", "--help"]) {
        print_usage();
        return Ok(ExitCode::SUCCESS);
    }

    match sub.as_str() {
        "spec" => {
            let gbnf = pargs.contains("--gbnf");
            let topic: Option<String> = pargs
                .opt_value_from_str("--topic")
                .map_err(|e| e.to_string())?;
            reject_remaining_args(pargs, dd)?;
            if gbnf {
                if topic.is_some() {
                    return Err("--gbnf cannot be combined with --topic".to_string());
                }
                print!("{}", GBNF_GRAMMAR);
            } else if let Some(topic) = topic {
                println!("{}", try_topic_spec_text(&topic).map_err(|e| e.msg)?);
            } else {
                print!("{}", core_spec_text());
            }
            Ok(ExitCode::SUCCESS)
        }
        "plugin" => run_plugin_subcommand(pargs, dd),
        "mcp" => {
            let root: Option<PathBuf> = pargs
                .opt_value_from_str("--root")
                .map_err(|e| e.to_string())?;
            let log_path: Option<PathBuf> = pargs
                .opt_value_from_str("--log")
                .map_err(|e| e.to_string())?;
            let trace_dir: Option<PathBuf> = pargs
                .opt_value_from_str("--trace-dir")
                .map_err(|e| e.to_string())?;
            let pcfg = parse_plugin_flags(&mut pargs)?;
            reject_remaining_args(pargs, dd)?;
            run_mcp_stdio_with_trace(root, log_path, trace_dir, pcfg).map_err(|e| e.to_string())?;
            Ok(ExitCode::SUCCESS)
        }
        "lint" => {
            let as_json = pargs.contains("--json");
            let rules_preset: Option<String> = pargs
                .opt_value_from_str("--rules")
                .map_err(|e| e.to_string())?;
            let pcfg = parse_plugin_flags(&mut pargs)?;
            let script_path = take_opt_pos(&mut pargs, &mut dd)?;
            reject_remaining_args(pargs, dd)?;

            let input = read_input_source(script_path)?;
            let mut session = Session::with_plugins(None, input.base_dir.clone(), pcfg);
            let res = eval_input(
                &mut session,
                &input,
                rules_preset.as_deref(),
                false,
                &[],
                RenderView::Both,
            )?;
            let txt = if as_json {
                session.inspect_json().map_err(|e| e.msg)?
            } else {
                session
                    .inspect(None, None, None, true, None)
                    .map_err(|e| e.msg)?
            };
            print!("{}", txt);
            if !txt.ends_with('\n') {
                println!();
            }
            if res.status != EvalStatus::Ok {
                Ok(ExitCode::from(2))
            } else {
                Ok(ExitCode::SUCCESS)
            }
        }
        "inspect" => {
            let as_json = pargs.contains("--json");
            let rules_preset: Option<String> = pargs
                .opt_value_from_str("--rules")
                .map_err(|e| e.to_string())?;
            let view: Option<String> = pargs
                .opt_value_from_str("--view")
                .map_err(|e| e.to_string())?;
            let part: Option<String> = pargs
                .opt_value_from_str("--part")
                .map_err(|e| e.to_string())?;
            let net: Option<String> = pargs
                .opt_value_from_str("--net")
                .map_err(|e| e.to_string())?;
            let topic: Option<String> = pargs
                .opt_value_from_str("--topic")
                .map_err(|e| e.to_string())?;
            let pcfg = parse_plugin_flags(&mut pargs)?;
            let script_path = take_opt_pos(&mut pargs, &mut dd)?;
            reject_remaining_args(pargs, dd)?;

            if as_json && (view.is_some() || part.is_some() || net.is_some() || topic.is_some()) {
                return Err(
                    "--json cannot be combined with --view, --part, --net, or --topic".to_string(),
                );
            }

            if let Some(t) = topic.as_deref() {
                if script_path.is_some() {
                    return Err("--topic cannot be combined with an input file".to_string());
                }
                println!("{}", try_topic_spec_text(t).map_err(|e| e.msg)?);
                return Ok(ExitCode::SUCCESS);
            }

            let input = read_input_source(script_path)?;
            let mut session = Session::with_plugins(None, input.base_dir.clone(), pcfg);
            eval_input(
                &mut session,
                &input,
                rules_preset.as_deref(),
                false,
                &[],
                RenderView::Both,
            )?;
            let txt = if as_json {
                session.inspect_json().map_err(|e| e.msg)?
            } else {
                session
                    .inspect(
                        view.as_deref(),
                        part.as_deref(),
                        net.as_deref(),
                        false,
                        None,
                    )
                    .map_err(|e| e.msg)?
            };
            print!("{}", txt);
            if !txt.ends_with('\n') {
                println!();
            }
            Ok(ExitCode::SUCCESS)
        }
        "schematic" => {
            let rules_preset: Option<String> = pargs
                .opt_value_from_str("--rules")
                .map_err(|e| e.to_string())?;
            let pcfg = parse_plugin_flags(&mut pargs)?;
            let arg1 = take_opt_pos(&mut pargs, &mut dd)?;
            let arg2 = take_opt_pos(&mut pargs, &mut dd)?;
            reject_remaining_args(pargs, dd)?;

            let (script_path, out_path) = match (arg1, arg2) {
                (Some(in_p), Some(out_p)) => (Some(in_p), out_p),
                (Some(only), None) => {
                    let lower = only.to_ascii_lowercase();
                    if lower.ends_with(".svg") || lower.ends_with(".png") {
                        (None, only)
                    } else {
                        return Err(
                            "`tracera schematic` requires an output path (.svg or .png), e.g. `tracera schematic circuit.trc out.svg`"
                                .to_string(),
                        );
                    }
                }
                (None, _) => {
                    return Err(
                        "`tracera schematic` requires an output path (.svg or .png), e.g. `tracera schematic circuit.trc out.svg`"
                            .to_string(),
                    );
                }
            };
            let target = schematic_target(out_path, "`tracera schematic` output")?;
            let input = read_input_source(script_path)?;
            let mut session = Session::with_plugins(None, input.base_dir.clone(), pcfg);
            let res = eval_input(
                &mut session,
                &input,
                rules_preset.as_deref(),
                false,
                &[target],
                RenderView::Schematic,
            )?;
            println!("{}", session.format_eval_summary(&res, false));
            Ok(ExitCode::SUCCESS)
        }
        "eval" | "render" | "draw" => {
            let strict = pargs.contains("--strict");
            let force_export = pargs.contains("--force-export");
            let critique = pargs.contains("--critique");
            let gltf_parts = pargs.contains("--gltf-parts");
            let trace_path: Option<PathBuf> = pargs
                .opt_value_from_str("--trace")
                .map_err(|e| e.to_string())?;
            let rules_preset: Option<String> = pargs
                .opt_value_from_str("--rules")
                .map_err(|e| e.to_string())?;
            let pcfg = parse_plugin_flags(&mut pargs)?;
            let mut targets: Vec<ExportTarget> = Vec::new();
            for flag in ["--out", "--kicad", "--render", "--draw", "--gltf", "--step"] {
                while let Some(p) = pargs
                    .opt_value_from_str::<_, String>(flag)
                    .map_err(|e| e.to_string())?
                {
                    match flag {
                        "--kicad" => validate_export_ext(&p, &["kicad_pcb"], flag)?,
                        "--render" => validate_export_ext(&p, &["png", "svg"], flag)?,
                        "--draw" => validate_export_ext(&p, &["svg", "png"], flag)?,
                        "--gltf" => {
                            if Path::new(&p)
                                .extension()
                                .and_then(|e| e.to_str())
                                .is_some_and(|e| e.eq_ignore_ascii_case("glb"))
                            {
                                return Err(
                                    "--gltf writes glTF 2.0 JSON (.gltf); binary .glb is not supported"
                                        .to_string(),
                                );
                            }
                            validate_export_ext(&p, &["gltf"], flag)?;
                        }
                        "--step" => validate_export_ext(&p, &["step", "stp"], flag)?,
                        _ => {}
                    }
                    if flag == "--gltf" && gltf_parts {
                        targets.push(ExportTarget::gltf_parts(p));
                    } else {
                        targets.push(ExportTarget::auto(p));
                    }
                }
            }
            while let Some(p) = pargs
                .opt_value_from_str::<_, String>("--schematic")
                .map_err(|e| e.to_string())?
            {
                targets.push(schematic_target(p, "--schematic")?);
            }
            while let Some(p) = pargs
                .opt_value_from_str::<_, String>("--kicad-sch")
                .map_err(|e| e.to_string())?
            {
                validate_export_ext(&p, &["kicad_sch"], "--kicad-sch")?;
                targets.push(ExportTarget::kicad_sch(p));
            }
            while let Some(p) = pargs
                .opt_value_from_str::<_, String>("--spice")
                .map_err(|e| e.to_string())?
            {
                targets.push(ExportTarget::spice(p));
            }
            while let Some(p) = pargs
                .opt_value_from_str::<_, String>("--bom")
                .map_err(|e| e.to_string())?
            {
                targets.push(ExportTarget::bom(p));
            }
            while let Some(p) = pargs
                .opt_value_from_str::<_, String>("--cpl")
                .map_err(|e| e.to_string())?
            {
                targets.push(ExportTarget::cpl(p));
            }
            let mut plugin_exports: Vec<(String, PathBuf)> = Vec::new();
            while let Some(spec) = pargs
                .opt_value_from_str::<_, String>("--export")
                .map_err(|e| e.to_string())?
            {
                let Some((fmt, dir)) = spec.split_once(':') else {
                    return Err(format!(
                        "--export '{}' must be '<format>:<out_dir>'",
                        spec
                    ));
                };
                if fmt.trim().is_empty() || dir.trim().is_empty() {
                    return Err(format!(
                        "--export '{}' must have non-empty format and out_dir",
                        spec
                    ));
                }
                plugin_exports.push((fmt.trim().to_string(), PathBuf::from(dir.trim())));
            }
            let view_str: String = pargs
                .opt_value_from_str("--view")
                .map_err(|e| e.to_string())?
                .unwrap_or_else(|| "both".to_string());
            let view = RenderView::parse(&view_str).map_err(|e| e.msg)?;
            let script_path = take_opt_pos(&mut pargs, &mut dd)?;
            // For `tracera render board.trc|board.kicad_pcb|- out.png` / `tracera draw ... out.svg`
            if sub == "render" || sub == "draw" {
                if let Some(extra_out) = take_opt_pos(&mut pargs, &mut dd)? {
                    let allowed: &[&str] = if sub == "render" {
                        &["png", "svg"]
                    } else {
                        &["svg", "png"]
                    };
                    validate_export_ext(&extra_out, allowed, &format!("`tracera {}` output", sub))?;
                    targets.push(ExportTarget::auto(extra_out));
                }
            }
            reject_remaining_args(pargs, dd)?;
            if (sub == "render" || sub == "draw") && targets.is_empty() {
                let ext = if sub == "render" { "png" } else { "svg" };
                return Err(format!(
                    "`tracera {}` requires an output path (e.g. `tracera {} board.trc out.{}`)",
                    sub, sub, ext
                ));
            }
            if let Some(ref tp) = trace_path {
                validate_safe_trace_path(tp)?;
            }
            let input = read_input_source(script_path)?;

            let gate_fab = !force_export;
            let mut session = Session::with_plugins(None, input.base_dir.clone(), pcfg);
            if trace_path.is_some() {
                session.enable_trace();
            }
            let eval_res = eval_input(
                &mut session,
                &input,
                rules_preset.as_deref(),
                gate_fab,
                &targets,
                view,
            );
            if let Some(ref tp) = trace_path {
                if let Err(te) = flush_trace_file(tp, &mut session) {
                    return match eval_res {
                        Err(ee) => Err(format!("{} ({})", ee, te)),
                        Ok(_) => Err(te),
                    };
                }
            }
            let mut res = eval_res?;
            for (fmt, out_dir) in plugin_exports {
                let pe = if fmt.eq_ignore_ascii_case("gltf-detailed-parts") {
                    session.export_plugin_format_with_options(
                        "gltf-detailed",
                        Path::new(&out_dir),
                        gate_fab,
                        Some("{\"gltf_parts\":true}"),
                    )
                } else if gltf_parts && fmt.eq_ignore_ascii_case("gltf-detailed") {
                    session.export_plugin_format_with_options(
                        &fmt,
                        Path::new(&out_dir),
                        gate_fab,
                        Some("{\"gltf_parts\":true}"),
                    )
                } else {
                    session.export_plugin_format(&fmt, Path::new(&out_dir), gate_fab)
                }
                .map_err(|e| e.msg)?;
                res.exports.wrote.extend(pe.wrote);
                res.exports.refused.extend(pe.refused);
            }
            println!("{}", session.format_eval_summary(&res, critique));
            if (strict && res.status != EvalStatus::Ok) || !res.exports.refused.is_empty() {
                Ok(ExitCode::from(2))
            } else {
                Ok(ExitCode::SUCCESS)
            }
        }
        "decompile" => {
            let out_path: Option<String> = pargs
                .opt_value_from_str(["-o", "--out"])
                .map_err(|e| e.to_string())?;
            let rules_preset: Option<String> = pargs
                .opt_value_from_str("--rules")
                .map_err(|e| e.to_string())?;
            let pcfg = parse_plugin_flags(&mut pargs)?;
            let script_path = take_opt_pos(&mut pargs, &mut dd)?;
            reject_remaining_args(pargs, dd)?;

            let input = read_input_source(script_path)?;
            let mut session = Session::with_plugins(None, input.base_dir.clone(), pcfg);
            eval_input(
                &mut session,
                &input,
                rules_preset.as_deref(),
                false,
                &[],
                RenderView::Both,
            )?;
            let trc = session.decompile_trc();
            if let Some(p) = out_path {
                fs::write(&p, trc.as_bytes())
                    .map_err(|e| format!("failed to write {}: {}", p, e))?;
                println!(
                    "OK | decompiled {} ({} bytes, parts={} nets={})",
                    p,
                    trc.len(),
                    session.state.components.len(),
                    session.state.nets.len(),
                );
            } else {
                print!("{}", trc);
            }
            Ok(ExitCode::SUCCESS)
        }
        "version" | "-V" | "--version" => {
            reject_remaining_args(pargs, dd)?;
            println!("{}", version_string());
            Ok(ExitCode::SUCCESS)
        }
        "help" | "-h" | "--help" => {
            reject_remaining_args(pargs, dd)?;
            print_usage();
            Ok(ExitCode::SUCCESS)
        }
        other => Err(format!("unknown subcommand '{}' (run `tracera help`)", other)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn os_args(xs: &[&str]) -> Vec<OsString> {
        xs.iter().map(OsString::from).collect()
    }

    #[test]
    fn test_core_spec_within_token_budget() {
        let s = core_spec_text();
        assert!(
            s.len() < 2200,
            "core_spec_text {} bytes exceeds 2200B (~750 tok) budget",
            s.len()
        );
    }

    #[test]
    fn test_typed_export_targets() {
        let b = ExportTarget::bom("pos_sensor_list.csv");
        let c = ExportTarget::cpl("pick_and_place.csv");
        assert_eq!(b.kind, tracera_mcp::ExportKind::Bom);
        assert_eq!(c.kind, tracera_mcp::ExportKind::Cpl);
    }

    #[test]
    fn test_unknown_top_level_flags_and_help_extras_rejected() {
        assert!(run_with_args(os_args(&["--bogus-flag"])).is_err());
        assert!(run_with_args(os_args(&["-z"])).is_err());
        assert!(run_with_args(os_args(&["help", "--bogus"])).is_err());
        assert_eq!(run_with_args(os_args(&["--help"])).unwrap(), ExitCode::SUCCESS);
        assert_eq!(run_with_args(os_args(&[])).unwrap(), ExitCode::SUCCESS);
    }

    #[test]
    fn test_spec_topic_and_lint_inspect_validation() {
        assert!(run_with_args(os_args(&["spec", "--topic", "nonexistent"])).is_err());
        assert_eq!(
            run_with_args(os_args(&["spec", "--topic", "rules"])).unwrap(),
            ExitCode::SUCCESS
        );
        assert_eq!(
            run_with_args(os_args(&["spec", "--topic", "schematic"])).unwrap(),
            ExitCode::SUCCESS
        );
        assert!(run_with_args(os_args(&["lint", "--part", "U1"])).is_err());
        assert!(run_with_args(os_args(&["inspect", "--json", "--part", "U1"])).is_err());
        assert!(run_with_args(os_args(&["inspect", "--topic", "bogus"])).is_err());
    }

    #[test]
    fn test_render_draw_require_output_path_and_trc_rules_override() {
        let tmp = std::env::temp_dir().join(format!("tracera_cli_test_{}.trc", std::process::id()));
        fs::write(&tmp, "board(20, 20)\n").unwrap();
        let p = tmp.to_str().unwrap();

        assert!(run_with_args(os_args(&["render", p])).is_err());
        assert!(run_with_args(os_args(&["draw", p])).is_err());
        assert!(run_with_args(os_args(&["schematic", p])).is_err());
        assert!(run_with_args(os_args(&["schematic"])).is_err());
        assert!(run_with_args(os_args(&["schematic", p, "out.txt"])).is_err());
        assert!(run_with_args(os_args(&["eval", "--schematic", "out.txt", p])).is_err());
        assert!(run_with_args(os_args(&["eval", "--rules", "nonexistent", p])).is_err());
        assert_eq!(
            run_with_args(os_args(&["lint", "--rules", "jlcpcb_2l", p])).unwrap(),
            ExitCode::SUCCESS
        );

        let _ = fs::remove_file(&tmp);
    }

    #[test]
    fn test_input_kind_detection_three_way() {
        assert_eq!(detect_input_kind(Some("board.trc"), "board(20, 20)"), InputKind::Trc);
        assert_eq!(
            detect_input_kind(Some("board.kicad_pcb"), "(kicad_pcb (version 20240108))"),
            InputKind::KicadPcb
        );
        assert_eq!(
            detect_input_kind(Some("circuit.kicad_sch"), "(kicad_sch (version 20231120))"),
            InputKind::KicadSch
        );
        assert_eq!(
            detect_input_kind(Some("CIRCUIT.KICAD_SCH"), "invalid"),
            InputKind::KicadSch
        );
        assert_eq!(
            detect_input_kind(None, "  \n(kicad_sch (version 20231120))"),
            InputKind::KicadSch
        );
        assert_eq!(
            detect_input_kind(None, "\t(kicad_pcb (version 20240108))"),
            InputKind::KicadPcb
        );
        assert_eq!(detect_input_kind(None, "R1 = res(\"0603\", \"10k\")"), InputKind::Trc);
    }

    #[test]
    fn test_schematic_subcommand_eval_flags_and_kicad_sch_roundtrip() {
        let dir = std::env::temp_dir().join(format!("tracera_cli_sch_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        // Phase-1 circuit-only .trc (no board(...))
        let trc_path = dir.join("circuit.trc");
        let phase1_trc = r#"
J1 = header(1, 3) | pins(1="3V3", 2="GND", 3="SIG")
R1 = res("0603", "10k") | lcsc("C25804")
C1 = cap("0603", "100nF") | lcsc("C14663")
net("3V3", [J1["3V3"], C1.1]) | power_source()
net("SIG", [J1.SIG, R1.1])
net("GND", [J1.GND, C1.2, R1.2])
"#;
        fs::write(&trc_path, phase1_trc).unwrap();

        let svg1 = dir.join("sub.svg");
        let png1 = dir.join("sub.png");
        let svg2 = dir.join("eval_sch.svg");
        let png2 = dir.join("eval_view.png");
        let ksch = dir.join("circuit.kicad_sch");
        let spice = dir.join("circuit.cir");
        let decomp = dir.join("decompiled.trc");
        let ksch_svg = dir.join("from_ksch.svg");

        // 1. `tracera schematic` subcommand (SVG & PNG) on Phase-1 .trc
        assert_eq!(
            run_with_args(os_args(&[
                "schematic",
                trc_path.to_str().unwrap(),
                svg1.to_str().unwrap()
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );
        assert_eq!(
            run_with_args(os_args(&[
                "schematic",
                trc_path.to_str().unwrap(),
                png1.to_str().unwrap()
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );
        let svg1_txt = fs::read_to_string(&svg1).unwrap();
        assert!(svg1_txt.starts_with("<svg ") && svg1_txt.contains("</svg>"));
        let png1_bytes = fs::read(&png1).unwrap();
        assert_eq!(&png1_bytes[..8], b"\x89PNG\r\n\x1a\n");

        // 2. `tracera eval` with --schematic, --kicad-sch, --spice, and --view schematic
        assert_eq!(
            run_with_args(os_args(&[
                "eval",
                "--strict",
                "--schematic",
                svg2.to_str().unwrap(),
                "--kicad-sch",
                ksch.to_str().unwrap(),
                "--spice",
                spice.to_str().unwrap(),
                "--render",
                png2.to_str().unwrap(),
                "--view",
                "schematic",
                trc_path.to_str().unwrap(),
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );
        let ksch_txt = fs::read_to_string(&ksch).unwrap();
        assert!(ksch_txt.starts_with("(kicad_sch"));
        assert!(ksch_txt.contains("(version 20231120)"));
        let spice_txt = fs::read_to_string(&spice).unwrap();
        assert!(spice_txt.starts_with("* Tracera SPICE3 Netlist:"));
        assert!(spice_txt.trim_end().ends_with(".end"));
        assert!(fs::read_to_string(&svg2).unwrap().starts_with("<svg "));
        assert_eq!(&fs::read(&png2).unwrap()[..8], b"\x89PNG\r\n\x1a\n");

        // 3. InputKind::KicadSch across lint, inspect, decompile, schematic, and --rules rejection
        let ksch_s = ksch.to_str().unwrap();
        assert_eq!(
            run_with_args(os_args(&["lint", "--json", ksch_s])).unwrap(),
            ExitCode::SUCCESS
        );
        assert_eq!(
            run_with_args(os_args(&["inspect", "--view", "parts", ksch_s])).unwrap(),
            ExitCode::SUCCESS
        );
        assert_eq!(
            run_with_args(os_args(&[
                "decompile",
                "-o",
                decomp.to_str().unwrap(),
                ksch_s
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );
        assert!(fs::read_to_string(&decomp).unwrap().contains("R1"));
        assert_eq!(
            run_with_args(os_args(&["schematic", ksch_s, ksch_svg.to_str().unwrap()])).unwrap(),
            ExitCode::SUCCESS
        );
        assert!(fs::read_to_string(&ksch_svg).unwrap().starts_with("<svg "));

        // Reject --rules on .kicad_sch across lint, inspect, decompile, eval, schematic
        assert!(run_with_args(os_args(&["lint", "--rules", "jlcpcb_2l", ksch_s])).is_err());
        assert!(run_with_args(os_args(&["inspect", "--rules", "jlcpcb_2l", ksch_s])).is_err());
        assert!(run_with_args(os_args(&["decompile", "--rules", "jlcpcb_2l", ksch_s])).is_err());
        assert!(run_with_args(os_args(&["eval", "--rules", "jlcpcb_2l", ksch_s])).is_err());
        assert!(run_with_args(os_args(&[
            "schematic",
            "--rules",
            "jlcpcb_2l",
            ksch_s,
            ksch_svg.to_str().unwrap()
        ]))
        .is_err());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_v2_cli_plugin_subcommands_import_base_dir_and_in6_view() {
        let dir = std::env::temp_dir().join(format!("tracera_cli_v2_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        // 1. spec --topic plugins
        assert_eq!(
            run_with_args(os_args(&["spec", "--topic", "plugins"])).unwrap(),
            ExitCode::SUCCESS
        );

        // 2. plugin init + list + info (zero subprocess execution)
        let pdir = dir.join("my_plug");
        assert_eq!(
            run_with_args(os_args(&["plugin", "init", "demo", "--dir", pdir.to_str().unwrap()]))
                .unwrap(),
            ExitCode::SUCCESS
        );
        assert!(pdir.join("tracera-plugin.json").is_file());
        assert!(pdir.join("index.mjs").is_file());
        assert_eq!(
            run_with_args(os_args(&["plugin", "list", "--plugin-dir", dir.to_str().unwrap()]))
                .unwrap(),
            ExitCode::SUCCESS
        );
        assert_eq!(
            run_with_args(os_args(&[
                "plugin",
                "info",
                "demo",
                "--plugin-dir",
                dir.to_str().unwrap()
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );
        assert!(run_with_args(os_args(&["plugin", "init", "../bad"])).is_err());

        // 3. CLI default base_dir for Tier-1 import("helper.trc") + --view in6 + bad --export rejection
        fs::write(dir.join("helper.trc"), "def r_val() = \"10k\"\n").unwrap();
        let main_trc = dir.join("board.trc");
        fs::write(
            &main_trc,
            "import(\"helper.trc\")\nboard(20, 15, rules=\"jlcpcb_8l\", layers=8)\nR1 = res(\"0603\", r_val()) | at(6, 7.5)\nR2 = res(\"0603\", r_val()) | at(14, 7.5)\nnet(\"S\", [R1.1, R2.1])\nnet(\"GND\", [R1.2, R2.2])\npour(\"GND\", layer=\"in1\")\nautoroute()\n",
        )
        .unwrap();
        let in6_png = dir.join("in6.png");
        assert_eq!(
            run_with_args(os_args(&[
                "eval",
                "--strict",
                "--view",
                "in6",
                "--render",
                in6_png.to_str().unwrap(),
                main_trc.to_str().unwrap()
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );
        assert_eq!(&fs::read(&in6_png).unwrap()[..8], b"\x89PNG\r\n\x1a\n");
        assert!(run_with_args(os_args(&["eval", "--export", "nocolon", main_trc.to_str().unwrap()])).is_err());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_allow_plugins_empty_and_unclean_fab_export_gating() {
        let dir = std::env::temp_dir().join(format!("tracera_cli_c3_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let shorted_trc = dir.join("shorted.trc");
        fs::write(
            &shorted_trc,
            r#"
board(20, 15)
R1 = res("0603", "10k") | at(6, 7.5)
R2 = res("0603", "10k") | at(14, 7.5)
net("A", [R1.1, R2.1])
net("B", [R1.2, R2.2])
route("A", layer="top", width=0.25, pts=[R1.1, (10, 7.5), R2.1])
route("B", layer="top", width=0.25, pts=[R1.2, (10, 7.5), R2.2])
"#,
        )
        .unwrap();
        let trc_s = shorted_trc.to_str().unwrap();

        // 1. Empty --allow-plugins must fail loudly instead of silently skipping plugins
        assert!(run_with_args(os_args(&["eval", "--allow-plugins", "", trc_s])).is_err());
        assert!(run_with_args(os_args(&["lint", "--allow-plugins", " , ", trc_s])).is_err());

        // 2. Without --strict AND without --force-export: fab ZIP on shorted board MUST be refused!
        let bad_zip = dir.join("bad.zip");
        assert_eq!(
            run_with_args(os_args(&["eval", "--out", bad_zip.to_str().unwrap(), trc_s])).unwrap(),
            ExitCode::from(2)
        );
        assert!(
            !bad_zip.exists(),
            "shorted board must NOT write Gerber ZIP without --force-export"
        );

        // 3. Visual/KiCad debug outputs remain writable on failing boards without --strict
        let dbg_png = dir.join("debug.png");
        let dbg_pcb = dir.join("debug.kicad_pcb");
        assert_eq!(
            run_with_args(os_args(&[
                "eval",
                "--render",
                dbg_png.to_str().unwrap(),
                "--kicad",
                dbg_pcb.to_str().unwrap(),
                trc_s,
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );
        assert!(dbg_png.is_file());
        assert!(dbg_pcb.is_file());

        // 4. Explicit --force-export allows writing fab ZIP on failing board (without --strict)
        let forced_zip = dir.join("forced.zip");
        assert_eq!(
            run_with_args(os_args(&[
                "eval",
                "--force-export",
                "--out",
                forced_zip.to_str().unwrap(),
                trc_s,
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );
        assert!(forced_zip.is_file());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_r4_cli_hygiene_bom_help_dashdash_strict_force_and_exts() {
        let dir = std::env::temp_dir().join(format!("tracera_cli_r4_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        // 1. Subcommand -h/--help exits 0 (never "failed to read --help")
        for sub in ["spec", "eval", "lint", "inspect", "render", "draw", "schematic", "decompile", "mcp", "plugin"] {
            assert_eq!(
                run_with_args(os_args(&[sub, "--help"])).unwrap(),
                ExitCode::SUCCESS,
                "expected --help exit 0 on {}",
                sub
            );
            assert_eq!(
                run_with_args(os_args(&[sub, "-h"])).unwrap(),
                ExitCode::SUCCESS,
                "expected -h exit 0 on {}",
                sub
            );
        }
        assert_eq!(run_with_args(os_args(&["plugin", "list", "--help"])).unwrap(), ExitCode::SUCCESS);

        // 2. Leading UTF-8 BOM stripped + filename starting with '-' works after '--'
        let dash_trc = dir.join("-bom_board.trc");
        fs::write(
            &dash_trc,
            "\u{FEFF}board(20, 15)\nR1 = res(\"0603\", \"10k\") | at(5, 7.5)\nR2 = res(\"0603\", \"10k\") | at(15, 7.5)\nnet(\"S\", [R1.1, R2.1])\n",
        )
        .unwrap();
        let orig_cwd = std::env::current_dir().unwrap();
        let _ = std::env::set_current_dir(&dir);
        let dash_res = run_with_args(os_args(&["inspect", "--", "-bom_board.trc"]));
        let _ = std::env::set_current_dir(&orig_cwd);
        assert_eq!(dash_res.unwrap(), ExitCode::SUCCESS);

        // 3. Unknown --* flags rejected instead of treated as filenames
        assert!(run_with_args(os_args(&["eval", "--nonexistent-flag"])).is_err());
        assert!(run_with_args(os_args(&["lint", "--bogus"])).is_err());
        assert!(run_with_args(os_args(&["inspect", "--bogus"])).is_err());

        // 4. --strict --force-export writes ZIP AND exits 2 on failing board
        let forced_zip = dir.join("strict_forced.zip");
        assert_eq!(
            run_with_args(os_args(&[
                "eval",
                "--strict",
                "--force-export",
                "--out",
                forced_zip.to_str().unwrap(),
                dash_trc.to_str().unwrap(),
            ]))
            .unwrap(),
            ExitCode::from(2)
        );
        assert!(forced_zip.is_file(), "--strict --force-export must write fab ZIP");

        // 5. Typed export extension validation
        let trc_s = dash_trc.to_str().unwrap();
        assert!(run_with_args(os_args(&["eval", "--kicad", "bad.txt", trc_s])).is_err());
        assert!(run_with_args(os_args(&["eval", "--gltf", "bad.txt", trc_s])).is_err());
        assert!(run_with_args(os_args(&["eval", "--step", "bad.txt", trc_s])).is_err());
        assert!(run_with_args(os_args(&["render", trc_s, "bad.txt"])).is_err());
        assert!(run_with_args(os_args(&["draw", trc_s, "bad.txt"])).is_err());

        // 6. Conflicting positional file with inspect --topic rejected
        assert!(run_with_args(os_args(&["inspect", "--topic", "rules", trc_s])).is_err());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_r7_invalid_utf8_companion_kicad_pro_and_dru_returns_err() {
        let dir = std::env::temp_dir().join(format!("tracera_cli_r7_utf8_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let pcb = dir.join("board.kicad_pcb");
        let pro = dir.join("board.kicad_pro");
        let dru = dir.join("board.kicad_dru");
        fs::write(
            &pcb,
            r#"(kicad_pcb (version 20240108)
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
)"#,
        )
        .unwrap();
        let pcb_s = pcb.to_str().unwrap();

        // Missing companion files remain valid
        assert_eq!(
            run_with_args(os_args(&["lint", pcb_s])).unwrap(),
            ExitCode::SUCCESS
        );

        // Invalid UTF-8 in companion .kicad_pro must fail hard
        fs::write(&pro, [0xffu8, 0xfe, 0xfd]).unwrap();
        let err_pro = run_with_args(os_args(&["lint", pcb_s]))
            .expect_err("invalid UTF-8 .kicad_pro must return Err");
        assert!(
            err_pro.contains("failed to read companion") && err_pro.contains("kicad_pro"),
            "unexpected error for .kicad_pro: {}",
            err_pro
        );
        let _ = fs::remove_file(&pro);

        // Invalid UTF-8 in companion .kicad_dru must fail hard
        fs::write(&dru, [0xffu8, 0xfe, 0xfd]).unwrap();
        let err_dru = run_with_args(os_args(&["lint", pcb_s]))
            .expect_err("invalid UTF-8 .kicad_dru must return Err");
        assert!(
            err_dru.contains("failed to read companion") && err_dru.contains("kicad_dru"),
            "unexpected error for .kicad_dru: {}",
            err_dru
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_cli_eval_trace_success_error_kicad_and_safety() {
        let dir = std::env::temp_dir().join(format!("tracera_cli_trace_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        // 1. Valid .trc with nested --trace path (creates parent dir)
        let ok_trc = dir.join("ok.trc");
        fs::write(
            &ok_trc,
            "board(20, 15)\nR1 = res(\"0603\", \"10k\") | at(6, 7.5)\nR2 = res(\"0603\", \"10k\") | at(14, 7.5)\nnet(\"S\", [R1.1, R2.1])\nnet(\"GND\", [R1.2, R2.2])\nautoroute()\n",
        )
        .unwrap();
        let ok_trace = dir.join("nested/ok.jsonl");
        assert_eq!(
            run_with_args(os_args(&[
                "eval",
                "--strict",
                "--trace",
                ok_trace.to_str().unwrap(),
                ok_trc.to_str().unwrap(),
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );
        let ok_txt = fs::read_to_string(&ok_trace).unwrap();
        let ok_lines: Vec<tracera_mcp::json::Json> = ok_txt
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| tracera_mcp::json::parse_json(l).unwrap())
            .collect();
        assert!(ok_lines.len() >= 4);
        assert_eq!(ok_lines.first().unwrap().get("t").and_then(|v| v.as_str()), Some("begin"));
        assert_eq!(ok_lines.last().unwrap().get("t").and_then(|v| v.as_str()), Some("end"));
        assert_eq!(ok_lines.last().unwrap().get("ok"), Some(&tracera_mcp::json::Json::Bool(true)));

        // 2. Failing .trc (parse error) STILL writes trace with begin + end(ok=false, error)
        let bad_trc = dir.join("bad.trc");
        fs::write(&bad_trc, "board(20, 15)\nthis_is_a_syntax_error((\n").unwrap();
        let bad_trace = dir.join("err_trace.jsonl");
        assert!(run_with_args(os_args(&[
            "eval",
            "--trace",
            bad_trace.to_str().unwrap(),
            bad_trc.to_str().unwrap(),
        ]))
        .is_err());
        let bad_txt = fs::read_to_string(&bad_trace).expect("trace must be written even on eval error");
        let bad_lines: Vec<tracera_mcp::json::Json> = bad_txt
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| tracera_mcp::json::parse_json(l).unwrap())
            .collect();
        assert!(bad_lines.len() >= 2);
        assert_eq!(bad_lines.first().unwrap().get("t").and_then(|v| v.as_str()), Some("begin"));
        let bad_end = bad_lines.last().unwrap();
        assert_eq!(bad_end.get("t").and_then(|v| v.as_str()), Some("end"));
        assert_eq!(bad_end.get("ok"), Some(&tracera_mcp::json::Json::Bool(false)));
        assert!(bad_end.get("error").and_then(|v| v.as_str()).is_some());

        // 3. .kicad_pcb input also emits begin + check + end trace
        let pcb = dir.join("board.kicad_pcb");
        fs::write(
            &pcb,
            "(kicad_pcb (version 20240108)\n  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal) (44 \"Edge.Cuts\" user))\n  (gr_rect (start 100 100) (end 120 120) (layer \"Edge.Cuts\"))\n)\n",
        )
        .unwrap();
        let kicad_trace = dir.join("kicad.jsonl");
        assert_eq!(
            run_with_args(os_args(&[
                "eval",
                "--trace",
                kicad_trace.to_str().unwrap(),
                pcb.to_str().unwrap(),
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );
        let kt = fs::read_to_string(&kicad_trace).unwrap();
        assert!(kt.contains("\"t\":\"begin\""));
        assert!(kt.contains("\"t\":\"check\""));
        assert!(kt.contains("\"t\":\"end\""));

        // 4. Reject .git path and symlink target for --trace
        assert!(run_with_args(os_args(&[
            "eval",
            "--trace",
            dir.join(".git/trace.jsonl").to_str().unwrap(),
            ok_trc.to_str().unwrap(),
        ]))
        .is_err());

        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            let real_t = dir.join("real_target.jsonl");
            fs::write(&real_t, b"").unwrap();
            let link_t = dir.join("link_trace.jsonl");
            symlink(&real_t, &link_t).unwrap();
            assert!(run_with_args(os_args(&[
                "eval",
                "--trace",
                link_t.to_str().unwrap(),
                ok_trc.to_str().unwrap(),
            ]))
            .is_err());

            // Symlink parent directory component (<symlink_dir>/sub/t.jsonl and existing subdir)
            let real_dir = dir.join("real_dir");
            fs::create_dir_all(real_dir.join("existing_sub")).unwrap();
            let link_dir = dir.join("link_dir");
            symlink(&real_dir, &link_dir).unwrap();
            assert!(
                validate_safe_trace_path(&link_dir.join("sub/t.jsonl")).is_err(),
                "<symlink_dir>/sub/t.jsonl must be rejected"
            );
            assert!(
                validate_safe_trace_path(&link_dir.join("existing_sub/t.jsonl")).is_err(),
                "<symlink_dir>/existing_sub/t.jsonl must be rejected"
            );
            assert!(run_with_args(os_args(&[
                "eval",
                "--trace",
                link_dir.join("sub/t.jsonl").to_str().unwrap(),
                ok_trc.to_str().unwrap(),
            ]))
            .is_err());
        }

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_cli_gltf_parts_and_plugin_options() {
        let dir = std::env::temp_dir().join(format!("tracera_cli_gltf_parts_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let trc = dir.join("board.trc");
        fs::write(
            &trc,
            "board(25, 18)\nR1 = res(\"0603\", \"10k\") | at(8, 9)\nR2 = res(\"0603\", \"10k\") | at(17, 9)\nnet(\"S\", [R1.1, R2.1])\nnet(\"GND\", [R1.2, R2.2])\nautoroute()\n",
        )
        .unwrap();
        let trc_s = trc.to_str().unwrap();

        let gltf_single = dir.join("single.gltf");
        let gltf_parts = dir.join("parts.gltf");

        assert_eq!(
            run_with_args(os_args(&["eval", "--gltf", gltf_single.to_str().unwrap(), trc_s])).unwrap(),
            ExitCode::SUCCESS
        );
        assert_eq!(
            run_with_args(os_args(&[
                "eval",
                "--gltf",
                gltf_parts.to_str().unwrap(),
                "--gltf-parts",
                trc_s,
            ]))
            .unwrap(),
            ExitCode::SUCCESS
        );

        let j_single = tracera_mcp::json::parse_json(&fs::read_to_string(&gltf_single).unwrap()).unwrap();
        let j_parts = tracera_mcp::json::parse_json(&fs::read_to_string(&gltf_parts).unwrap()).unwrap();
        let single_nodes = j_single.get("nodes").and_then(|v| v.as_arr()).unwrap();
        let parts_nodes = j_parts.get("nodes").and_then(|v| v.as_arr()).unwrap();
        assert_eq!(single_nodes.len(), 1, "legacy --gltf must keep single-node format");
        assert!(
            parts_nodes.len() > 2,
            "--gltf --gltf-parts must emit separate per-part/per-layer nodes, got {}",
            parts_nodes.len()
        );
        let parts_txt = fs::read_to_string(&gltf_parts).unwrap();
        assert!(parts_txt.contains("\"R1\"") && parts_txt.contains("\"R2\""));

        // Reject binary .glb extension on --gltf (with or without --gltf-parts)
        let bad_glb = dir.join("out.glb");
        let err_glb = run_with_args(os_args(&[
            "eval",
            "--gltf",
            bad_glb.to_str().unwrap(),
            "--gltf-parts",
            trc_s,
        ]))
        .expect_err("--gltf out.glb --gltf-parts must be rejected");
        assert!(
            err_glb.contains("--gltf writes glTF 2.0 JSON (.gltf); binary .glb is not supported"),
            "unexpected .glb error: {}",
            err_glb
        );
        assert!(!bad_glb.exists(), "out.glb must never be created");
        let bad_glb_upper = dir.join("OUT.GLB");
        assert!(run_with_args(os_args(&[
            "eval",
            "--gltf",
            bad_glb_upper.to_str().unwrap(),
            trc_s,
        ]))
        .is_err());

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
                r#"{"schema_version":1,"name":"mock3d","command":["python3","run.py"],"capabilities":["export"],"export_formats":["gltf-detailed"]}"#,
            )
            .unwrap();
            let pdir = dir.join("plugs");
            let pdir_s = pdir.to_str().unwrap();

            let out_def = dir.join("exp_default");
            let out_pts = dir.join("exp_parts");
            let out_alias = dir.join("exp_alias");

            assert_eq!(
                run_with_args(os_args(&[
                    "eval",
                    "--plugin-dir",
                    pdir_s,
                    "--allow-plugins",
                    "mock3d",
                    "--export",
                    &format!("gltf-detailed:{}", out_def.display()),
                    trc_s,
                ]))
                .unwrap(),
                ExitCode::SUCCESS
            );
            assert_eq!(
                run_with_args(os_args(&[
                    "eval",
                    "--plugin-dir",
                    pdir_s,
                    "--allow-plugins",
                    "mock3d",
                    "--export",
                    &format!("gltf-detailed:{}", out_pts.display()),
                    "--gltf-parts",
                    trc_s,
                ]))
                .unwrap(),
                ExitCode::SUCCESS
            );
            assert_eq!(
                run_with_args(os_args(&[
                    "eval",
                    "--plugin-dir",
                    pdir_s,
                    "--allow-plugins",
                    "mock3d",
                    "--export",
                    &format!("gltf-detailed-parts:{}", out_alias.display()),
                    trc_s,
                ]))
                .unwrap(),
                ExitCode::SUCCESS
            );

            let j_def = tracera_mcp::json::parse_json(
                &fs::read_to_string(out_def.join("opts.json")).unwrap(),
            )
            .unwrap();
            assert_eq!(
                j_def.get("options").and_then(|o| o.get("gltf_parts")),
                None,
                "default gltf-detailed must not set gltf_parts"
            );

            let j_pts = tracera_mcp::json::parse_json(
                &fs::read_to_string(out_pts.join("opts.json")).unwrap(),
            )
            .unwrap();
            assert_eq!(
                j_pts.get("options").and_then(|o| o.get("gltf_parts")),
                Some(&tracera_mcp::json::Json::Bool(true))
            );

            let j_alias = tracera_mcp::json::parse_json(
                &fs::read_to_string(out_alias.join("opts.json")).unwrap(),
            )
            .unwrap();
            assert_eq!(
                j_alias.get("options").and_then(|o| o.get("gltf_parts")),
                Some(&tracera_mcp::json::Json::Bool(true))
            );
        }

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_version_flags_and_subcommand() {
        assert_eq!(version_string(), format!("tracera {}", env!("CARGO_PKG_VERSION")));
        assert!(!version_string().contains("0.1.0"));
        assert_eq!(run_with_args(os_args(&["--version"])).unwrap(), ExitCode::SUCCESS);
        assert_eq!(run_with_args(os_args(&["-V"])).unwrap(), ExitCode::SUCCESS);
        assert_eq!(run_with_args(os_args(&["version"])).unwrap(), ExitCode::SUCCESS);
        assert!(run_with_args(os_args(&["--version", "--bogus"])).is_err());
        assert!(run_with_args(os_args(&["-V", "--bogus"])).is_err());
        assert!(run_with_args(os_args(&["version", "--bogus"])).is_err());
    }
}
