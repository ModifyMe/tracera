//! Single `tracera` binary — CLI + embedded 4-tool `tracera mcp` server (§7).

use std::ffi::OsString;
use std::fs;
use std::io::{self, Read};
use std::path::PathBuf;
use std::process::ExitCode;

use tracera_mcp::{
    core_spec_text, run_mcp_stdio_with_log, try_topic_spec_text, EvalStatus, ExportTarget,
    RenderView, Session,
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

fn read_input_source(path: Option<String>) -> Result<InputSource, String> {
    if let Some(p) = path.filter(|s| s != "-") {
        let src = fs::read_to_string(&p).map_err(|e| format!("failed to read {}: {}", p, e))?;
        let kind = detect_input_kind(Some(&p), &src);
        let (pro_src, dru_src) = if kind == InputKind::KicadPcb {
            let pb = PathBuf::from(&p);
            (
                fs::read_to_string(pb.with_extension("kicad_pro")).ok(),
                fs::read_to_string(pb.with_extension("kicad_dru")).ok(),
            )
        } else {
            (None, None)
        };
        Ok(InputSource {
            src,
            kind,
            pro_src,
            dru_src,
        })
    } else {
        let mut buf = String::new();
        io::stdin()
            .read_to_string(&mut buf)
            .map_err(|e| format!("stdin read failed: {}", e))?;
        let kind = detect_input_kind(None, &buf);
        Ok(InputSource {
            src: buf,
            kind,
            pro_src: None,
            dru_src: None,
        })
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

fn reject_non_pcb_rules_flag(rules_preset: Option<&str>, kind: InputKind) -> Result<(), String> {
    if let Some(preset) = rules_preset {
        return match kind {
            InputKind::KicadSch => Err(format!(
                "--rules '{}' is only supported for .kicad_pcb inputs, not .kicad_sch schematics",
                preset
            )),
            _ => Err(format!(
                "--rules '{}' is only supported for .kicad_pcb inputs; set board(..., rules=\"{}\") inside .trc scripts",
                preset, preset
            )),
        };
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
        InputKind::Trc => {
            reject_non_pcb_rules_flag(rules_preset, InputKind::Trc)?;
            session
                .eval_targets(&input.src, strict, targets, view)
                .map_err(|e| e.msg)
        }
    }
}

fn print_usage() {
    println!("tracera v1.4 — pure-Rust AI-native 2L/4L PCB & schematic engine, KiCad DRC/ERC & render oracle");
    println!("Usage:");
    println!("  tracera spec [--topic core|footprints|routing|assembly|rules|schematic] [--gbnf]");
    println!("  tracera eval [--strict] [--critique] [--rules <preset>] [--out board_gerbers.zip] [--kicad board.kicad_pcb]");
    println!("               [--kicad-sch circuit.kicad_sch] [--spice circuit.cir] [--schematic out.svg|out.png]");
    println!("               [--bom bom.csv] [--cpl cpl.csv] [--render preview.png] [--view both|layers|top|bottom|in1|in2|schematic]");
    println!("               [--draw blueprint.svg] [--gltf board.gltf] [--step board.step] [in.trc|board.kicad_pcb|circuit.kicad_sch|-]");
    println!("  tracera schematic [--rules <preset>] [in.trc|in.kicad_sch|-] <out.svg|out.png>");
    println!("  tracera render [--rules <preset>] <in.trc|board.kicad_pcb|circuit.kicad_sch|-> <out.png> [--view both|layers|top|bottom|in1|in2|schematic]");
    println!("  tracera draw [--rules <preset>] <in.trc|board.kicad_pcb|circuit.kicad_sch|-> <out.svg> [--view ...|schematic]");
    println!("  tracera decompile [--rules <preset>] [-o out.trc] [board.kicad_pcb|circuit.kicad_sch|-]");
    println!("  tracera inspect [--json] [--rules <preset>] [--view parts|nets] [--part U1] [--net 3V3] [--topic <t>] [in.trc|board.kicad_pcb|circuit.kicad_sch|-]");
    println!("  tracera lint [--json] [--rules <preset>] [in.trc|board.kicad_pcb|circuit.kicad_sch|-]");
    println!("  tracera mcp [--root <workspace_dir>] [--log <session.jsonl>]");
}

fn run_with_args(args: Vec<OsString>) -> Result<ExitCode, String> {
    let mut pargs = pico_args::Arguments::from_vec(args);
    let Some(sub) = pargs.subcommand().map_err(|e| e.to_string())? else {
        if pargs.contains(["-h", "--help"]) {
            reject_remaining_args(pargs)?;
            print_usage();
            return Ok(ExitCode::SUCCESS);
        }
        let rem = pargs.finish();
        if rem.is_empty() {
            print_usage();
            return Ok(ExitCode::SUCCESS);
        }
        let strs: Vec<String> = rem
            .into_iter()
            .map(|os| os.to_string_lossy().into_owned())
            .collect();
        return Err(format!("unrecognized argument(s): {}", strs.join(" ")));
    };

    match sub.as_str() {
        "spec" => {
            let gbnf = pargs.contains("--gbnf");
            let topic: Option<String> = pargs
                .opt_value_from_str("--topic")
                .map_err(|e| e.to_string())?;
            reject_remaining_args(pargs)?;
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
        "lint" => {
            let as_json = pargs.contains("--json");
            let rules_preset: Option<String> = pargs
                .opt_value_from_str("--rules")
                .map_err(|e| e.to_string())?;
            let script_path: Option<String> =
                pargs.opt_free_from_str().map_err(|e| e.to_string())?;
            reject_remaining_args(pargs)?;

            let input = read_input_source(script_path)?;
            let mut session = Session::new(None);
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
            let script_path: Option<String> =
                pargs.opt_free_from_str().map_err(|e| e.to_string())?;
            reject_remaining_args(pargs)?;

            if as_json && (view.is_some() || part.is_some() || net.is_some() || topic.is_some()) {
                return Err(
                    "--json cannot be combined with --view, --part, --net, or --topic".to_string(),
                );
            }

            if let Some(t) = topic.as_deref() {
                println!("{}", try_topic_spec_text(t).map_err(|e| e.msg)?);
                return Ok(ExitCode::SUCCESS);
            }

            let input = read_input_source(script_path)?;
            let mut session = Session::new(None);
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
            let arg1: Option<String> = pargs.opt_free_from_str().map_err(|e| e.to_string())?;
            let arg2: Option<String> = pargs.opt_free_from_str().map_err(|e| e.to_string())?;
            reject_remaining_args(pargs)?;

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
            let mut session = Session::new(None);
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
                .opt_value_from_str::<_, String>("--schematic")
                .map_err(|e| e.to_string())?
            {
                targets.push(schematic_target(p, "--schematic")?);
            }
            while let Some(p) = pargs
                .opt_value_from_str::<_, String>("--kicad-sch")
                .map_err(|e| e.to_string())?
            {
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
            let view_str: String = pargs
                .opt_value_from_str("--view")
                .map_err(|e| e.to_string())?
                .unwrap_or_else(|| "both".to_string());
            let view = RenderView::parse(&view_str).map_err(|e| e.msg)?;
            let script_path: Option<String> =
                pargs.opt_free_from_str().map_err(|e| e.to_string())?;
            // For `tracera render board.trc|board.kicad_pcb|- out.png` / `tracera draw ... out.svg`
            if sub == "render" || sub == "draw" {
                if let Some(extra_out) = pargs
                    .opt_free_from_str::<String>()
                    .map_err(|e| e.to_string())?
                {
                    targets.push(ExportTarget::auto(extra_out));
                }
            }
            reject_remaining_args(pargs)?;
            if (sub == "render" || sub == "draw") && targets.is_empty() {
                let ext = if sub == "render" { "png" } else { "svg" };
                return Err(format!(
                    "`tracera {}` requires an output path (e.g. `tracera {} board.trc out.{}`)",
                    sub, sub, ext
                ));
            }
            let input = read_input_source(script_path)?;

            let mut session = Session::new(None);
            let res = eval_input(
                &mut session,
                &input,
                rules_preset.as_deref(),
                strict,
                &targets,
                view,
            )?;
            println!("{}", session.format_eval_summary(&res, critique));
            if strict && res.status != EvalStatus::Ok {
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
            let script_path: Option<String> =
                pargs.opt_free_from_str().map_err(|e| e.to_string())?;
            reject_remaining_args(pargs)?;

            let input = read_input_source(script_path)?;
            let mut session = Session::new(None);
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
        "help" | "-h" | "--help" => {
            reject_remaining_args(pargs)?;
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
    fn test_render_draw_require_output_path_and_trc_rules_rejected() {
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
        assert!(run_with_args(os_args(&["lint", "--rules", "jlcpcb_2l", p])).is_err());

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
}
