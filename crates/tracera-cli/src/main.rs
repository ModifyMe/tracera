//! Single `tracera` binary — CLI + embedded 4-tool `tracera mcp` server (§7).

use std::fs;
use std::io::{self, Read};
use std::path::PathBuf;
use std::process::ExitCode;

use tracera_mcp::{
    core_spec_text, run_mcp_stdio_with_log, topic_spec_text, EvalStatus, ExportTarget, RenderView,
    Session,
};

const GBNF_GRAMMAR: &str = include_str!("../../../grammar/tracera_pipe.gbnf");

fn main() -> ExitCode {
    match run() {
        Ok(code) => code,
        Err(e) => {
            eprintln!("ERR_EVAL | {}", e);
            ExitCode::from(1)
        }
    }
}

fn read_input_source(path: Option<String>) -> Result<(String, bool, Option<String>), String> {
    if let Some(p) = path {
        let src = fs::read_to_string(&p).map_err(|e| format!("failed to read {}: {}", p, e))?;
        let is_kicad = p.to_ascii_lowercase().ends_with(".kicad_pcb")
            || src.trim_start().starts_with("(kicad_pcb");
        let pro_src = if is_kicad {
            let pro_path = PathBuf::from(&p).with_extension("kicad_pro");
            fs::read_to_string(&pro_path).ok()
        } else {
            None
        };
        Ok((src, is_kicad, pro_src))
    } else {
        let mut buf = String::new();
        io::stdin()
            .read_to_string(&mut buf)
            .map_err(|e| format!("stdin read failed: {}", e))?;
        let is_kicad = buf.trim_start().starts_with("(kicad_pcb");
        Ok((buf, is_kicad, None))
    }
}

fn reject_remaining_args(pargs: pico_args::Arguments) -> Result<(), String> {
    let rem = pargs.finish();
    if !rem.is_empty() {
        let strs: Vec<String> = rem
            .into_iter()
            .map(|os| os.to_string_lossy().into_owned())
            .collect();
        return Err(format!("unrecognized argument(s): {}", strs.join(" ")));
    }
    Ok(())
}

fn run() -> Result<ExitCode, String> {
    let mut pargs = pico_args::Arguments::from_env();
    let sub = pargs
        .subcommand()
        .map_err(|e| e.to_string())?
        .unwrap_or_else(|| "help".to_string());

    match sub.as_str() {
        "spec" => {
            let gbnf = pargs.contains("--gbnf");
            let topic: Option<String> = pargs
                .opt_value_from_str("--topic")
                .map_err(|e| e.to_string())?;
            reject_remaining_args(pargs)?;
            if gbnf {
                print!("{}", GBNF_GRAMMAR);
            } else if let Some(topic) = topic {
                println!("{}", topic_spec_text(&topic));
            } else {
                print!("{}", core_spec_text());
            }
            Ok(ExitCode::SUCCESS)
        }
        "mcp" => {
            let root: Option<PathBuf> = pargs
                .opt_value_from_str("--root")
                .map_err(|e| e.to_string())?;
            let log_path: Option<PathBuf> = pargs
                .opt_value_from_str("--log")
                .map_err(|e| e.to_string())?;
            reject_remaining_args(pargs)?;
            run_mcp_stdio_with_log(root, log_path).map_err(|e| e.to_string())?;
            Ok(ExitCode::SUCCESS)
        }
        "lint" | "inspect" => {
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
            let script_path: Option<String> =
                pargs.opt_free_from_str().map_err(|e| e.to_string())?;
            reject_remaining_args(pargs)?;

            if let Some(t) = topic.as_deref() {
                println!("{}", topic_spec_text(t));
                return Ok(ExitCode::SUCCESS);
            }

            let (src, is_kicad, pro_src) = read_input_source(script_path)?;
            let mut session = Session::new(None);
            let res = if is_kicad {
                session
                    .eval_kicad_with_rules(
                        &src,
                        pro_src.as_deref(),
                        rules_preset.as_deref(),
                        false,
                        &[],
                        RenderView::Both,
                    )
                    .map_err(|e| e.msg)?
            } else {
                session
                    .eval(&src, false, &[], RenderView::Both)
                    .map_err(|e| e.msg)?
            };
            let is_lint = sub == "lint";
            let txt = if as_json {
                session.inspect_json().map_err(|e| e.msg)?
            } else {
                session
                    .inspect(
                        view.as_deref(),
                        part.as_deref(),
                        net.as_deref(),
                        is_lint,
                        None,
                    )
                    .map_err(|e| e.msg)?
            };
            print!("{}", txt);
            if !txt.ends_with('\n') {
                println!();
            }
            if is_lint && res.status != EvalStatus::Ok {
                Ok(ExitCode::from(2))
            } else {
                Ok(ExitCode::SUCCESS)
            }
        }
        "eval" | "render" | "draw" => {
            let strict = pargs.contains("--strict");
            let critique = pargs.contains("--critique");
            let rules_preset: Option<String> = pargs
                .opt_value_from_str("--rules")
                .map_err(|e| e.to_string())?;
            let mut targets: Vec<ExportTarget> = Vec::new();
            for flag in ["--out", "--kicad", "--render", "--draw", "--gltf", "--step"] {
                while let Some(p) = pargs
                    .opt_value_from_str::<_, String>(flag)
                    .map_err(|e| e.to_string())?
                {
                    targets.push(ExportTarget::auto(p));
                }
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
            let view_str: String = pargs
                .opt_value_from_str("--view")
                .map_err(|e| e.to_string())?
                .unwrap_or_else(|| "both".to_string());
            let view = RenderView::parse(&view_str).map_err(|e| e.msg)?;
            let script_path: Option<String> =
                pargs.opt_free_from_str().map_err(|e| e.to_string())?;
            // For `tracera render board.trc|board.kicad_pcb out.png` / `tracera draw ... out.svg`
            if sub == "render" || sub == "draw" {
                if let Some(extra_out) = pargs
                    .opt_free_from_str::<String>()
                    .map_err(|e| e.to_string())?
                {
                    targets.push(ExportTarget::auto(extra_out));
                }
            }
            reject_remaining_args(pargs)?;
            let (src, is_kicad, pro_src) = read_input_source(script_path)?;

            let mut session = Session::new(None);
            let res = if is_kicad {
                session
                    .eval_kicad_with_rules(
                        &src,
                        pro_src.as_deref(),
                        rules_preset.as_deref(),
                        strict,
                        &targets,
                        view,
                    )
                    .map_err(|e| e.msg)?
            } else {
                session
                    .eval_targets(&src, strict, &targets, view)
                    .map_err(|e| e.msg)?
            };
            println!("{}", session.format_eval_summary(&res, critique));
            if strict && res.status != EvalStatus::Ok {
                Ok(ExitCode::from(2))
            } else {
                Ok(ExitCode::SUCCESS)
            }
        }
        "help" | "-h" | "--help" => {
            println!("tracera v0.1.0 — pure-Rust AI-native 2-layer PCB engine & KiCad DRC/render oracle");
            println!("Usage:");
            println!("  tracera spec [--topic footprints|routing|assembly|rules] [--gbnf]");
            println!("  tracera eval [--strict] [--critique] [--rules <preset>] [--out board_gerbers.zip] [--kicad board.kicad_pcb]");
            println!("               [--bom bom.csv] [--cpl cpl.csv] [--render preview.png] [--view both|layers|top|bottom]");
            println!("               [--draw blueprint.svg] [--gltf board.gltf] [--step board.step] [board.trc|board.kicad_pcb]");
            println!("  tracera render [--rules <preset>] [board.trc|board.kicad_pcb] [out.png] [--view both|layers|top|bottom]");
            println!("  tracera draw [--rules <preset>] [board.trc|board.kicad_pcb] [out.svg]");
            println!("  tracera inspect [--json] [--rules <preset>] [--view parts|nets] [--part U1] [--net 3V3] [--topic <t>] [board.trc|board.kicad_pcb]");
            println!("  tracera lint [--json] [--rules <preset>] [board.trc|board.kicad_pcb]");
            println!("  tracera mcp [--root <workspace_dir>] [--log <session.jsonl>]");
            Ok(ExitCode::SUCCESS)
        }
        other => Err(format!("unknown subcommand '{}' (run `tracera help`)", other)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
