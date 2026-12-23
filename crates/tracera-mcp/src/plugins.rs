//! Hardened Tier-1 module loader and Tier-2 out-of-process JSON-RPC 2.0 stdio plugin host (`v2.0`).

use std::collections::BTreeMap;
use std::fmt::Write as FmtWrite;
use std::fs;
use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Component as PathComp, Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::{mpsc, Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use tracera_core::ir_json::{
    board_to_ir_json_string, component_from_spec_json, violation_from_plugin_json,
};
use tracera_core::json::{parse_json_with_limit, write_json_str, Json};
use tracera_core::{
    BoardState, Component, CoreError, DesignRules, DrcViolation, ModuleLoader, TransformOutput,
};

use crate::sandbox::{
    has_git_component, normalize_plugin_rel_path, read_bounded_utf8_file,
    resolve_plugin_export_path, validate_plugin_export_path_no_create, write_atomic,
};

pub const MAX_MANIFEST_BYTES: usize = 64 * 1024;
pub const MAX_MODULE_BYTES: usize = 512 * 1024;
pub const MAX_PLUGIN_STDOUT_BYTES: usize = 16 * 1024 * 1024;
pub const MAX_PLUGIN_STDERR_BYTES: usize = 64 * 1024;
pub const MAX_PLUGIN_EXPORT_FILES: usize = 16;
pub const MAX_PLUGIN_DECODED_BYTES: usize = 16 * 1024 * 1024;
pub const MAX_VIOLATIONS_PER_PLUGIN: usize = 256;
pub const MAX_TRC_DELTA_BYTES: usize = 256 * 1024;
pub const MAX_PART_CACHE_ENTRIES: usize = 512;

const ALLOWED_RUNTIMES: &[&str] = &["bun", "node", "python", "python3"];

/// Configuration for Tier-1 module directories and Tier-2 external stdio plugins.
/// Default-deny: `allow_plugins` is empty and `trust_workspace_plugins` / `allow_plugin_net` are `false`.
#[derive(Clone, Default, PartialEq, Eq)]
pub struct PluginHostConfig {
    pub allow_plugins: Vec<String>,
    pub plugin_dirs: Vec<PathBuf>,
    pub module_dirs: Vec<PathBuf>,
    pub trust_workspace_plugins: bool,
    pub allow_plugin_net: bool,
    pub offline: bool,
}

#[derive(Clone)]
pub struct PluginManifest {
    pub name: String,
    pub version: String,
    pub description: String,
    pub command: Vec<String>,
    pub capabilities: Vec<String>,
    pub part_prefixes: Vec<String>,
    pub export_formats: Vec<String>,
    pub transform_ops: Vec<String>,
    pub drc_rules: Vec<String>,
    pub timeout_ms: u64,
    pub persistent: bool,
    pub net_permission: bool,
    pub offline_cache: bool,
    pub manifest_dir: PathBuf,
    pub manifest_path: PathBuf,
}

#[inline(never)]
pub fn is_valid_plugin_name(name: &str) -> bool {
    let b = name.as_bytes();
    if b.is_empty() || b.len() > 64 {
        return false;
    }
    if !(b[0].is_ascii_lowercase() || b[0].is_ascii_digit()) {
        return false;
    }
    b[1..]
        .iter()
        .all(|&c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == b'_' || c == b'-')
}

#[inline(never)]
fn home_dir() -> Option<PathBuf> {
    std::env::var_os("HOME")
        .or_else(|| std::env::var_os("USERPROFILE"))
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

#[inline(never)]
fn default_plugin_cache_root() -> PathBuf {
    #[cfg(windows)]
    {
        if let Some(local) = std::env::var_os("LOCALAPPDATA").filter(|v| !v.is_empty()) {
            return PathBuf::from(local).join("tracera").join("plugins");
        }
    }
    #[cfg(not(windows))]
    {
        if let Some(xdg) = std::env::var_os("XDG_CACHE_HOME").filter(|v| !v.is_empty()) {
            let p = PathBuf::from(xdg);
            if p.is_absolute() {
                return p.join("tracera").join("plugins");
            }
        }
        if let Some(h) = home_dir() {
            return h.join(".cache").join("tracera").join("plugins");
        }
    }
    #[cfg(unix)]
    {
        extern "C" {
            fn geteuid() -> u32;
        }
        let uid = unsafe { geteuid() };
        std::env::temp_dir().join(format!("tracera_plugin_cache_{}_{}", uid, std::process::id()))
    }
    #[cfg(not(unix))]
    {
        std::env::temp_dir().join(format!("tracera_plugin_cache_{}", std::process::id()))
    }
}

#[inline(never)]
fn set_private_dir_perms(path: &Path) {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = fs::set_permissions(path, fs::Permissions::from_mode(0o700));
    }
    #[cfg(not(unix))]
    {
        let _ = path;
    }
}

#[inline(never)]
fn prepare_plugin_cache_dir_under(cache_root: &Path, pname: &str) -> Result<PathBuf, CoreError> {
    if let Ok(meta) = fs::symlink_metadata(cache_root) {
        if meta.file_type().is_symlink() || !meta.is_dir() {
            return Err(err_plug(
                pname,
                "plugin cache root is a symlink or not a directory",
            ));
        }
    } else {
        fs::create_dir_all(cache_root)
            .map_err(|e| err_plug(pname, &format!("failed to create cache root: {}", e)))?;
    }
    set_private_dir_perms(cache_root);
    let root_meta = fs::symlink_metadata(cache_root)
        .map_err(|e| err_plug(pname, &format!("cannot stat cache root: {}", e)))?;
    if root_meta.file_type().is_symlink() || !root_meta.is_dir() {
        return Err(err_plug(
            pname,
            "plugin cache root is a symlink or not a directory",
        ));
    }

    let cache_dir = cache_root.join(pname);
    match fs::symlink_metadata(&cache_dir) {
        Ok(meta) => {
            if meta.file_type().is_symlink() || !meta.is_dir() {
                return Err(err_plug(
                    pname,
                    "plugin cache_dir is a symlink or not a directory",
                ));
            }
        }
        Err(_) => match fs::create_dir(&cache_dir) {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
                let meta = fs::symlink_metadata(&cache_dir)
                    .map_err(|se| err_plug(pname, &format!("cannot stat cache_dir: {}", se)))?;
                if meta.file_type().is_symlink() || !meta.is_dir() {
                    return Err(err_plug(
                        pname,
                        "plugin cache_dir is a symlink or not a directory",
                    ));
                }
            }
            Err(e) => {
                return Err(err_plug(pname, &format!("failed to create cache_dir: {}", e)));
            }
        },
    }
    set_private_dir_perms(&cache_dir);
    let dir_meta = fs::symlink_metadata(&cache_dir)
        .map_err(|e| err_plug(pname, &format!("cannot stat cache_dir: {}", e)))?;
    if dir_meta.file_type().is_symlink() || !dir_meta.is_dir() {
        return Err(err_plug(
            pname,
            "plugin cache_dir is a symlink or not a directory",
        ));
    }
    Ok(cache_dir)
}

#[inline(never)]
fn kill_process_tree(child: &mut Child) {
    #[cfg(unix)]
    {
        extern "C" {
            fn kill(pid: i32, sig: i32) -> i32;
        }
        const SIGKILL: i32 = 9;
        if let Ok(pgid) = i32::try_from(child.id()) {
            if pgid > 0 {
                // Child is spawned with `process_group(0)`, so PID == PGID.
                // Sending SIGKILL to `-pgid` terminates the entire process group (grandchildren too).
                unsafe {
                    let _ = kill(-pgid, SIGKILL);
                }
            }
        }
    }
    let _ = child.kill();
    let _ = child.wait();
}

#[inline(never)]
fn write_and_flush_stdin(stdin: &mut ChildStdin, bytes: &[u8]) -> std::io::Result<()> {
    stdin.write_all(bytes)?;
    loop {
        match stdin.flush() {
            Ok(()) => return Ok(()),
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
}

#[inline(never)]
fn extract_str_list(obj: &Json, key: &str, max_items: usize) -> Result<Vec<String>, CoreError> {
    let Some(v) = obj.get(key) else {
        return Ok(Vec::new());
    };
    if matches!(v, Json::Null) {
        return Ok(Vec::new());
    }
    let arr = v
        .as_arr()
        .ok_or_else(|| CoreError::fmt(format_args!("manifest '{}' must be an array", key)))?;
    if arr.len() > max_items {
        return Err(CoreError::fmt(format_args!(
            "manifest '{}' exceeds {} items",
            key, max_items
        )));
    }
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let s = item
            .as_str()
            .ok_or_else(|| CoreError::fmt(format_args!("manifest '{}' entries must be strings", key)))?;
        if s.len() > 128 || s.bytes().any(|b| b < 0x20) {
            return Err(CoreError::fmt(format_args!(
                "manifest '{}' entry invalid or too long",
                key
            )));
        }
        out.push(s.to_string());
    }
    Ok(out)
}

#[inline(never)]
fn cmd_base_stem(cmd: &str) -> &str {
    let base = cmd.rsplit(['/', '\\']).next().unwrap_or(cmd);
    let bytes = base.as_bytes();
    if bytes.len() >= 4 && bytes[bytes.len() - 4..].eq_ignore_ascii_case(b".exe") {
        &base[..base.len() - 4]
    } else {
        base
    }
}

#[inline(never)]
fn is_allowed_runtime_name(cmd: &str) -> bool {
    let stem = cmd_base_stem(cmd);
    ALLOWED_RUNTIMES.iter().any(|r| stem.eq_ignore_ascii_case(r))
}

#[inline(never)]
fn is_bun_cmd(cmd0: &str) -> bool {
    cmd_base_stem(cmd0).eq_ignore_ascii_case("bun")
}

#[inline(never)]
fn is_path_like_cmd(cmd0: &str) -> bool {
    let b = cmd0.as_bytes();
    cmd0.contains('/')
        || cmd0.contains('\\')
        || cmd0.starts_with('.')
        || (b.len() >= 2 && b[0].is_ascii_alphabetic() && b[1] == b':')
}

#[inline(never)]
fn is_forbidden_loader_val(val: &str) -> bool {
    let lo = val.to_ascii_lowercase();
    val.is_empty()
        || lo.contains("file:")
        || lo.contains("data:")
        || lo.contains("node:")
        || lo.contains("http:")
        || lo.contains("https:")
        || val.starts_with('-')
}

#[inline(never)]
fn is_forbidden_loader_flag(arg: &str) -> bool {
    let lo = arg.to_ascii_lowercase();
    matches!(
        lo.as_str(),
        "-r" | "--preload" | "--import" | "--require" | "--loader" | "--experimental-loader"
    )
}

#[inline(never)]
fn strip_loader_flag_eq(arg: &str) -> Option<&str> {
    let lo = arg.to_ascii_lowercase();
    for prefix in [
        "-r=",
        "--preload=",
        "--import=",
        "--require=",
        "--loader=",
        "--experimental-loader=",
    ] {
        if lo.starts_with(prefix) {
            return Some(&arg[prefix.len()..]);
        }
    }
    None
}

#[inline(never)]
fn is_forbidden_exec_flag(arg: &str) -> bool {
    let lo = arg.to_ascii_lowercase();
    if matches!(
        lo.as_str(),
        "-c" | "-e"
            | "-p"
            | "-m"
            | "--eval"
            | "--exec"
            | "--print"
            | "--module"
            | "--input-type"
            | "--inspect"
            | "--inspect-brk"
            | "--inspect-wait"
            | "--run"
            | "-command"
            | "-encodedcommand"
    ) || lo.starts_with("--eval=")
        || lo.starts_with("--exec=")
        || lo.starts_with("--print=")
        || lo.starts_with("--module=")
        || lo.starts_with("--input-type=")
        || lo.starts_with("--inspect=")
        || lo.starts_with("--inspect-brk=")
        || lo.starts_with("--inspect-wait=")
        || lo.starts_with("--run=")
        || lo.starts_with("-c=")
        || lo.starts_with("-e=")
        || lo.starts_with("-p=")
        || lo.starts_with("-m=")
    {
        return true;
    }
    if let Some(val) = strip_loader_flag_eq(arg) {
        if is_forbidden_loader_val(val) {
            return true;
        }
    }
    if arg.starts_with('-') && !arg.starts_with("--") && arg.len() >= 2 {
        let rest = &arg.as_bytes()[1..];
        if matches!(rest[0], b'c' | b'e' | b'E' | b'p' | b'm') {
            return true;
        }
        for &b in rest {
            if !b.is_ascii_alphabetic() {
                break;
            }
            if matches!(b, b'c' | b'e' | b'E' | b'p' | b'm') {
                return true;
            }
        }
    }
    false
}

fn has_forbidden_uri_scheme(val: &str) -> bool {
    let lo = val.to_ascii_lowercase();
    lo.starts_with("data:")
        || lo.starts_with("file:")
        || lo.starts_with("http:")
        || lo.starts_with("https:")
        || lo.starts_with("node:")
        || lo.starts_with("blob:")
        || lo.starts_with("bun:")
        || lo.starts_with("jsr:")
        || lo.starts_with("npm:")
        || lo.contains("data:")
        || lo.contains("file:")
}

fn is_forbidden_bun_subcommand(s: &str) -> bool {
    matches!(
        s.to_ascii_lowercase().as_str(),
        "x" | "eval"
            | "repl"
            | "exec"
            | "create"
            | "c"
            | "install"
            | "i"
            | "add"
            | "a"
            | "remove"
            | "rm"
            | "update"
            | "upgrade"
            | "pm"
            | "patch"
            | "link"
            | "unlink"
            | "outdated"
            | "publish"
            | "init"
            | "test"
            | "build"
            | "audit"
            | "info"
            | "why"
            | "completions"
            | "discord"
            | "help"
    )
}

#[inline(never)]
fn validate_arg_path_contained(val: &str, canon_dir: &Path) -> Result<Option<String>, CoreError> {
    let b = val.as_bytes();
    let is_abs = Path::new(val).is_absolute()
        || val.starts_with('/')
        || val.starts_with('\\')
        || (b.len() >= 2 && b[0].is_ascii_alphabetic() && b[1] == b':');
    let p = Path::new(val);
    if is_abs {
        let canon_arg = fs::canonicalize(p)
            .map_err(|_| CoreError::from_str("manifest command argument escapes plugin directory"))?;
        if !canon_arg.starts_with(canon_dir) || has_git_component(&canon_arg) {
            return Err(CoreError::new(
                "manifest command argument escapes plugin directory",
            ));
        }
        return Ok(Some(canon_arg.to_string_lossy().into_owned()));
    }
    if p.components()
        .any(|c| matches!(c, PathComp::ParentDir | PathComp::RootDir | PathComp::Prefix(_)))
        || has_git_component(p)
    {
        return Err(CoreError::new(
            "manifest command argument escapes plugin directory",
        ));
    }
    let cand = canon_dir.join(val);
    if fs::symlink_metadata(&cand).is_ok() {
        let canon_arg = fs::canonicalize(&cand)
            .map_err(|_| CoreError::from_str("manifest command argument escapes plugin directory"))?;
        if !canon_arg.starts_with(canon_dir) || has_git_component(&canon_arg) {
            return Err(CoreError::new(
                "manifest command argument escapes plugin directory",
            ));
        }
        if canon_arg.is_file() {
            return Ok(Some(canon_arg.to_string_lossy().into_owned()));
        }
    }
    Ok(None)
}

#[inline(never)]
pub fn load_manifest_from_dir(dir: &Path) -> Result<PluginManifest, CoreError> {
    let canon_dir = fs::canonicalize(dir)
        .map_err(|e| CoreError::fmt(format_args!("cannot open plugin dir '{}': {}", dir.display(), e)))?;
    if !canon_dir.is_dir() || has_git_component(&canon_dir) {
        return Err(CoreError::from_str("invalid plugin directory"));
    }
    let raw_mp = canon_dir.join("tracera-plugin.json");
    load_manifest_bounded(&raw_mp, &canon_dir)
}

#[inline(never)]
fn load_manifest_bounded(
    raw_mp: &Path,
    allowed_parent: &Path,
) -> Result<PluginManifest, CoreError> {
    let _lmeta = fs::symlink_metadata(raw_mp)
        .map_err(|e| CoreError::fmt(format_args!("missing tracera-plugin.json: {}", e)))?;
    let canon_mp = fs::canonicalize(raw_mp)
        .map_err(|e| CoreError::fmt(format_args!("cannot resolve tracera-plugin.json: {}", e)))?;
    if !canon_mp.starts_with(allowed_parent) || has_git_component(&canon_mp) {
        return Err(CoreError::new(
            "tracera-plugin.json escapes plugin directory or touches .git",
        ));
    }
    let canon_dir = canon_mp
        .parent()
        .ok_or_else(|| CoreError::from_str("invalid manifest parent"))?
        .to_path_buf();
    let src = read_bounded_utf8_file(&canon_mp, MAX_MANIFEST_BYTES)?;
    let doc = parse_json_with_limit(&src, MAX_MANIFEST_BYTES)?;
    if doc.as_obj().is_none() {
        return Err(CoreError::from_str("tracera-plugin.json must be a JSON object"));
    }

    if doc.get("schema_version").and_then(Json::as_i64) != Some(1) {
        return Err(CoreError::from_str("manifest requires schema_version == 1"));
    }
    let name = doc
        .get("name")
        .and_then(Json::as_str)
        .ok_or_else(|| CoreError::from_str("manifest missing 'name'"))?;
    if !is_valid_plugin_name(name) {
        return Err(CoreError::fmt(format_args!("invalid plugin name '{}'", name)));
    }
    if let Some(proto) = doc.get("protocol").and_then(Json::as_str) {
        if proto != "jsonrpc-2.0-stdio" {
            return Err(CoreError::fmt(format_args!(
                "unsupported plugin protocol '{}'",
                proto
            )));
        }
    }

    let version = doc
        .get("version")
        .and_then(Json::as_str)
        .unwrap_or("0.0.0")
        .chars()
        .take(64)
        .collect::<String>();
    let description = doc
        .get("description")
        .and_then(Json::as_str)
        .unwrap_or("")
        .chars()
        .take(512)
        .collect::<String>();

    let cmd_arr = doc
        .get("command")
        .and_then(Json::as_arr)
        .ok_or_else(|| CoreError::from_str("manifest missing 'command' array"))?;
    if cmd_arr.is_empty() || cmd_arr.len() > 16 {
        return Err(CoreError::from_str("manifest 'command' must have 1..=16 args"));
    }
    let mut command = Vec::with_capacity(cmd_arr.len());
    let mut expect_loader_val = false;
    let mut cmd0_is_bun = false;
    let mut bun_saw_run = false;
    let mut bun_saw_entry = false;
    for (idx, item) in cmd_arr.iter().enumerate() {
        let s = item
            .as_str()
            .ok_or_else(|| CoreError::from_str("manifest 'command' entries must be strings"))?;
        if s.is_empty() || s.len() > 1024 || s.contains('\0') {
            return Err(CoreError::from_str("invalid manifest command argument"));
        }
        if idx == 0 {
            if is_path_like_cmd(s) {
                let canon_str = validate_arg_path_contained(s, &canon_dir)?.ok_or_else(|| {
                    CoreError::fmt(format_args!(
                        "manifest command[0] '{}' must resolve to a regular file inside plugin directory",
                        s
                    ))
                })?;
                let meta = fs::metadata(&canon_str)
                    .map_err(|e| CoreError::fmt(format_args!("cannot stat command[0]: {}", e)))?;
                if !meta.is_file() {
                    return Err(CoreError::from_str("manifest command[0] must be a regular file"));
                }
                if is_allowed_runtime_name(s) && !is_allowed_runtime_name(&canon_str) {
                    return Err(CoreError::fmt(format_args!(
                        "manifest command[0] '{}' resolves to mismatched target",
                        s
                    )));
                }
                cmd0_is_bun = is_bun_cmd(s) || is_bun_cmd(&canon_str);
                command.push(canon_str);
            } else if is_allowed_runtime_name(s) {
                cmd0_is_bun = is_bun_cmd(s);
                command.push(s.to_string());
            } else if let Some(canon_str) = validate_arg_path_contained(s, &canon_dir)? {
                let meta = fs::metadata(&canon_str)
                    .map_err(|e| CoreError::fmt(format_args!("cannot stat command[0]: {}", e)))?;
                if !meta.is_file() {
                    return Err(CoreError::from_str("manifest command[0] must be a regular file"));
                }
                cmd0_is_bun = is_bun_cmd(&canon_str);
                command.push(canon_str);
            } else {
                return Err(CoreError::fmt(format_args!(
                    "manifest command[0] '{}' refused: must be an allowed runtime or a regular file inside plugin directory",
                    s
                )));
            }
        } else {
            if has_forbidden_uri_scheme(s) {
                return Err(CoreError::fmt(format_args!(
                    "manifest command URI argument '{}' refused",
                    s
                )));
            }
            if expect_loader_val {
                if is_forbidden_loader_val(s) {
                    return Err(CoreError::fmt(format_args!(
                        "manifest command loader argument '{}' refused",
                        s
                    )));
                }
                let canon = validate_arg_path_contained(s, &canon_dir)?.ok_or_else(|| {
                    CoreError::fmt(format_args!(
                        "manifest command loader argument '{}' must resolve to a file inside plugin directory",
                        s
                    ))
                })?;
                command.push(canon);
                expect_loader_val = false;
                continue;
            }
            if s == "-" {
                return Err(CoreError::from_str(
                    "manifest command stdin execution '-' refused",
                ));
            }
            if cmd0_is_bun && is_forbidden_bun_subcommand(s) {
                if let Some(canon_str) = validate_arg_path_contained(s, &canon_dir)? {
                    bun_saw_entry = true;
                    command.push(canon_str);
                    continue;
                }
                return Err(CoreError::fmt(format_args!(
                    "manifest command 'bun {}' subcommand refused",
                    s
                )));
            }
            if is_forbidden_exec_flag(s) || s.eq_ignore_ascii_case("eval") {
                return Err(CoreError::fmt(format_args!(
                    "manifest command argument '{}' inline execution refused",
                    s
                )));
            }
            if is_forbidden_loader_flag(s) {
                expect_loader_val = true;
                command.push(s.to_string());
                continue;
            }
            if let Some(val) = strip_loader_flag_eq(s) {
                if is_forbidden_loader_val(val) {
                    return Err(CoreError::fmt(format_args!(
                        "manifest command loader argument '{}' refused",
                        s
                    )));
                }
                let canon = validate_arg_path_contained(val, &canon_dir)?.ok_or_else(|| {
                    CoreError::fmt(format_args!(
                        "manifest command loader argument '{}' must resolve to a file inside plugin directory",
                        s
                    ))
                })?;
                let prefix = &s[..s.len() - val.len()];
                command.push(format!("{}{}", prefix, canon));
                continue;
            }
            if s.starts_with("-r") && !s.starts_with("--") && s.len() > 2 {
                let val = &s[2..];
                if is_forbidden_loader_val(val) {
                    return Err(CoreError::fmt(format_args!(
                        "manifest command loader argument '{}' refused",
                        s
                    )));
                }
                let canon = validate_arg_path_contained(val, &canon_dir)?.ok_or_else(|| {
                    CoreError::fmt(format_args!(
                        "manifest command loader argument '{}' must resolve to a file inside plugin directory",
                        s
                    ))
                })?;
                command.push(format!("-r{}", canon));
                continue;
            }
            if s.starts_with('-') {
                if let Some((_, val)) = s.split_once('=') {
                    if !val.is_empty() {
                        if has_forbidden_uri_scheme(val) {
                            return Err(CoreError::fmt(format_args!(
                                "manifest command URI argument '{}' refused",
                                s
                            )));
                        }
                        validate_arg_path_contained(val, &canon_dir)?;
                    }
                }
                command.push(s.to_string());
            } else if let Some(canon_str) = validate_arg_path_contained(s, &canon_dir)? {
                // Resolve manifest-local script paths (e.g. "src/index.ts") strictly inside canon_dir
                // so plugins run cleanly with current_dir set to an isolated cache directory.
                bun_saw_entry = true;
                command.push(canon_str);
            } else if cmd0_is_bun && !bun_saw_entry {
                if !bun_saw_run && s.eq_ignore_ascii_case("run") {
                    bun_saw_run = true;
                    command.push(s.to_string());
                } else {
                    return Err(CoreError::fmt(format_args!(
                        "manifest command 'bun {}' refused: only 'bun run <file>' or 'bun <file>' inside plugin directory is allowed",
                        s
                    )));
                }
            } else {
                command.push(s.to_string());
            }
        }
    }
    if expect_loader_val {
        return Err(CoreError::from_str("manifest command loader flag missing value"));
    }
    if cmd0_is_bun && !bun_saw_entry {
        return Err(CoreError::from_str(
            "manifest 'bun' command must specify a script file inside plugin directory",
        ));
    }

    let capabilities = extract_str_list(&doc, "capabilities", 16)?;
    let part_prefixes = extract_str_list(&doc, "part_prefixes", 32)?;
    let export_formats = extract_str_list(&doc, "export_formats", 32)?;
    let transform_ops = extract_str_list(&doc, "transform_ops", 32)?;
    let drc_rules = extract_str_list(&doc, "drc_rules", 64)?;

    let timeout_ms = doc
        .get("timeout_ms")
        .and_then(Json::as_i64)
        .map(|v| v.clamp(500, 30_000) as u64)
        .unwrap_or(5_000);
    let persistent = doc
        .get("persistent")
        .and_then(Json::as_bool)
        .unwrap_or(false);
    let perms = doc.get("permissions");
    let net_permission = perms
        .and_then(|p| p.get("network"))
        .and_then(Json::as_bool)
        .unwrap_or(false);
    let offline_cache = perms
        .and_then(|p| p.get("offline_cache"))
        .and_then(Json::as_bool)
        .unwrap_or(false);

    Ok(PluginManifest {
        name: name.to_string(),
        version,
        description,
        command,
        capabilities,
        part_prefixes,
        export_formats,
        transform_ops,
        drc_rules,
        timeout_ms,
        persistent,
        net_permission,
        offline_cache,
        manifest_dir: canon_dir,
        manifest_path: canon_mp,
    })
}

/// Ordered plugin search directories for `cfg` + `workspace_root` (deterministic, trusted first).
#[inline(never)]
pub fn plugin_search_dirs(
    cfg: &PluginHostConfig,
    workspace_root: Option<&Path>,
) -> Vec<PathBuf> {
    let mut search_dirs: Vec<PathBuf> = Vec::new();
    for d in &cfg.plugin_dirs {
        search_dirs.push(d.clone());
    }
    if let Some(env_paths) = std::env::var_os("TRACERA_PLUGIN_PATH") {
        for p in std::env::split_paths(&env_paths) {
            if !p.as_os_str().is_empty() {
                search_dirs.push(p);
            }
        }
    }
    if let Some(h) = home_dir() {
        search_dirs.push(h.join(".tracera").join("plugins"));
    }
    if cfg.trust_workspace_plugins {
        if let Some(root) = workspace_root {
            search_dirs.push(root.join(".tracera").join("plugins"));
        } else if let Ok(cwd) = std::env::current_dir() {
            search_dirs.push(cwd.join(".tracera").join("plugins"));
        }
    }
    search_dirs
}

/// Zero-RCE static plugin discovery: reads ONLY static `tracera-plugin.json` manifests
/// (never spawns subprocesses). Deduplicates deterministically by `name` (trusted dirs first).
#[inline(never)]
pub fn discover_plugins(
    cfg: &PluginHostConfig,
    workspace_root: Option<&Path>,
) -> Vec<PluginManifest> {
    let search_dirs = plugin_search_dirs(cfg, workspace_root);

    let mut found: Vec<PluginManifest> = Vec::new();
    for dir in search_dirs {
        let Ok(canon_dir) = fs::canonicalize(&dir) else {
            continue;
        };
        if !canon_dir.is_dir() || has_git_component(&canon_dir) {
            continue;
        }
        // Direct plugin directory (contains tracera-plugin.json directly)
        let direct_mp = canon_dir.join("tracera-plugin.json");
        if fs::symlink_metadata(&direct_mp).is_ok() {
            if let Ok(m) = load_manifest_bounded(&direct_mp, &canon_dir) {
                if !found.iter().any(|x| x.name == m.name) {
                    found.push(m);
                }
            }
        }
        // Immediate child directories sorted deterministically by UTF-8 name
        let Ok(rd) = fs::read_dir(&canon_dir) else {
            continue;
        };
        let mut subdirs: Vec<(String, PathBuf)> = Vec::new();
        for entry in rd.flatten() {
            let fname = entry.file_name().to_string_lossy().into_owned();
            if fname.starts_with('.') {
                continue;
            }
            let p = entry.path();
            if p.is_dir() {
                subdirs.push((fname, p));
            }
        }
        // Small deterministic insertion sort (avoids driftsort monomorphization)
        for i in 1..subdirs.len() {
            let mut j = i;
            while j > 0 && subdirs[j - 1].0 > subdirs[j].0 {
                subdirs.swap(j - 1, j);
                j -= 1;
            }
        }
        for (_, sub) in subdirs {
            let mp = sub.join("tracera-plugin.json");
            if fs::symlink_metadata(&mp).is_err() {
                continue;
            }
            if let Ok(m) = load_manifest_bounded(&mp, &canon_dir) {
                if !found.iter().any(|x| x.name == m.name) {
                    found.push(m);
                }
            }
        }
    }
    found
}

enum WorkerCallErr {
    Stale(String),
    Fatal(CoreError),
}

type StdinWriteReq = (Vec<u8>, mpsc::SyncSender<std::io::Result<()>>);

struct PersistentWorker {
    manifest_path: PathBuf,
    child: Child,
    stdin_tx: Option<mpsc::SyncSender<StdinWriteReq>>,
    stdout_rx: mpsc::Receiver<Result<Vec<u8>, String>>,
    stderr_buf: Arc<Mutex<Vec<u8>>>,
    next_id: u64,
    reaped: bool,
}

impl PersistentWorker {
    #[inline(never)]
    fn spawn(cmd: &mut Command, manifest_path: PathBuf, pname: &str) -> Result<Self, CoreError> {
        let mut child = cmd
            .spawn()
            .map_err(|e| err_plug(pname, &format!("spawn failed: {}", e)))?;

        let stdin = match child.stdin.take() {
            Some(s) => s,
            None => {
                kill_process_tree(&mut child);
                return Err(err_plug(pname, "stdin unavailable"));
            }
        };
        let stdout = match child.stdout.take() {
            Some(s) => s,
            None => {
                kill_process_tree(&mut child);
                return Err(err_plug(pname, "stdout unavailable"));
            }
        };
        let stderr = match child.stderr.take() {
            Some(s) => s,
            None => {
                kill_process_tree(&mut child);
                return Err(err_plug(pname, "stderr unavailable"));
            }
        };

        // Background non-blocking stdin writer thread (bounded sync_channel(1)) so large
        // payloads (>64 KiB pipe buffer) to a wedged worker respect the request deadline.
        let (stdin_tx, stdin_rx) = mpsc::sync_channel::<StdinWriteReq>(1);
        let _stdin_thr = thread::spawn(move || {
            let mut stdin = stdin;
            while let Ok((bytes, done_tx)) = stdin_rx.recv() {
                let res = write_and_flush_stdin(&mut stdin, &bytes);
                let ok = res.is_ok();
                let _ = done_tx.send(res);
                if !ok {
                    break;
                }
            }
            drop(stdin);
        });

        // Background bounded stdout line reader (enforces 16 MiB limit while reading)
        let (out_tx, out_rx) = mpsc::sync_channel::<Result<Vec<u8>, String>>(1);
        let _stdout_thr = thread::spawn(move || {
            let mut reader = BufReader::with_capacity(8192, stdout);
            loop {
                let mut line: Vec<u8> = Vec::new();
                let mut exceeded = false;
                loop {
                    let buf = match reader.fill_buf() {
                        Ok([]) => {
                            if !line.is_empty() && !line.iter().all(|b| b.is_ascii_whitespace()) {
                                let _ = out_tx.send(Ok(line));
                            }
                            return;
                        }
                        Ok(b) => b,
                        Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                        Err(e) => {
                            let _ = out_tx.send(Err(format!("stdout read error: {}", e)));
                            return;
                        }
                    };
                    if let Some(pos) = buf.iter().position(|&b| b == b'\n') {
                        let chunk = &buf[..pos];
                        if !exceeded {
                            if line.len() + chunk.len() > MAX_PLUGIN_STDOUT_BYTES {
                                exceeded = true;
                            } else {
                                line.extend_from_slice(chunk);
                            }
                        }
                        reader.consume(pos + 1);
                        break;
                    }
                    let len = buf.len();
                    if !exceeded {
                        if line.len() + len > MAX_PLUGIN_STDOUT_BYTES {
                            exceeded = true;
                        } else {
                            line.extend_from_slice(buf);
                        }
                    }
                    reader.consume(len);
                    if exceeded {
                        let _ = out_tx.send(Err("response exceeds 16 MiB limit".to_string()));
                        return;
                    }
                }
                if exceeded {
                    let _ = out_tx.send(Err("response exceeds 16 MiB limit".to_string()));
                    return;
                }
                if line.last() == Some(&b'\r') {
                    line.pop();
                }
                if line.iter().all(|b| b.is_ascii_whitespace()) {
                    continue;
                }
                if out_tx.send(Ok(line)).is_err() {
                    return;
                }
            }
        });

        // Background stderr drainer (keeps recent bounded 64 KiB so pipe never blocks)
        let stderr_buf = Arc::new(Mutex::new(Vec::<u8>::new()));
        let err_buf_clone = Arc::clone(&stderr_buf);
        let _stderr_thr = thread::spawn(move || {
            let mut reader = stderr;
            let mut chunk = [0u8; 4096];
            loop {
                match reader.read(&mut chunk) {
                    Ok(0) => break,
                    Ok(n) => {
                        let mut buf = err_buf_clone.lock().unwrap_or_else(|e| e.into_inner());
                        if n >= MAX_PLUGIN_STDERR_BYTES {
                            buf.clear();
                            buf.extend_from_slice(&chunk[n - MAX_PLUGIN_STDERR_BYTES..n]);
                        } else {
                            let overflow = (buf.len() + n).saturating_sub(MAX_PLUGIN_STDERR_BYTES);
                            if overflow > 0 {
                                buf.drain(..overflow);
                            }
                            buf.extend_from_slice(&chunk[..n]);
                        }
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                    Err(_) => break,
                }
            }
        });

        Ok(Self {
            manifest_path,
            child,
            stdin_tx: Some(stdin_tx),
            stdout_rx: out_rx,
            stderr_buf,
            next_id: 1,
            reaped: false,
        })
    }

    #[inline(never)]
    fn is_exited(&mut self) -> bool {
        if self.reaped {
            return true;
        }
        match self.child.try_wait() {
            Ok(Some(_)) => {
                self.reaped = true;
                true
            }
            Ok(None) => false,
            Err(_) => true,
        }
    }

    #[inline(never)]
    fn close_stdin(&mut self) {
        let _ = self.stdin_tx.take();
    }

    #[inline(never)]
    fn stderr_snippet(&self, max_chars: usize) -> String {
        let buf = self.stderr_buf.lock().unwrap_or_else(|e| e.into_inner());
        sanitize_snippet(&String::from_utf8_lossy(&buf), max_chars)
    }

    #[inline(never)]
    fn kill_and_reap(&mut self) {
        self.close_stdin();
        if !self.reaped {
            kill_process_tree(&mut self.child);
            self.reaped = true;
        }
    }

    #[inline(never)]
    fn send_request(
        &mut self,
        pname: &str,
        method: &str,
        params_json_str: &str,
        timeout_ms: u64,
    ) -> Result<Result<Json, CoreError>, WorkerCallErr> {
        // Detect unsolicited stdout or closed stdout before dispatching the next request.
        match self.stdout_rx.try_recv() {
            Ok(_) => {
                return Err(WorkerCallErr::Stale(
                    "worker emitted unsolicited stdout".to_string(),
                ));
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                return Err(WorkerCallErr::Stale("worker closed stdout".to_string()));
            }
            Err(mpsc::TryRecvError::Empty) => {}
        }

        let id = self.next_id;
        self.next_id = self.next_id.wrapping_add(1).max(1);
        self.stderr_buf
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clear();

        let req_line =
            format_rpc_request(id, method, params_json_str).map_err(WorkerCallErr::Fatal)?;
        let deadline = Instant::now() + Duration::from_millis(timeout_ms);

        let (done_tx, done_rx) = mpsc::sync_channel::<std::io::Result<()>>(1);
        {
            let tx = self
                .stdin_tx
                .as_ref()
                .ok_or_else(|| WorkerCallErr::Stale("worker stdin closed".to_string()))?;
            if tx.try_send((req_line.into_bytes(), done_tx)).is_err() {
                return Err(WorkerCallErr::Stale(
                    "worker stdin writer unavailable".to_string(),
                ));
            }
        }

        let write_rem = deadline.saturating_duration_since(Instant::now());
        match done_rx.recv_timeout(write_rem) {
            Ok(Ok(())) => {}
            Ok(Err(e)) => {
                return Err(WorkerCallErr::Stale(format!("stdin write failed: {}", e)));
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {
                // Kill entire worker process group immediately so blocked writer receives EPIPE and exits.
                self.kill_and_reap();
                return Err(WorkerCallErr::Fatal(err_plug(pname, "timed out")));
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                return Err(WorkerCallErr::Stale("worker stdin closed".to_string()));
            }
        }

        let read_rem = deadline.saturating_duration_since(Instant::now());
        match self.stdout_rx.recv_timeout(read_rem) {
            Ok(Ok(out_bytes)) => {
                if out_bytes.len() > MAX_PLUGIN_STDOUT_BYTES {
                    return Err(WorkerCallErr::Fatal(err_plug(
                        pname,
                        "response exceeds 16 MiB limit",
                    )));
                }
                let out_str = String::from_utf8(out_bytes)
                    .map_err(|_| WorkerCallErr::Fatal(err_plug(pname, "non-UTF-8 stdout")))?;
                parse_and_validate_rpc_response(pname, out_str.trim(), id as i64)
                    .map_err(WorkerCallErr::Fatal)
            }
            Ok(Err(msg)) => Err(WorkerCallErr::Fatal(err_plug(pname, &msg))),
            Err(mpsc::RecvTimeoutError::Timeout) => {
                self.kill_and_reap();
                Err(WorkerCallErr::Fatal(err_plug(pname, "timed out")))
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => Err(WorkerCallErr::Stale(
                "worker closed stdout unexpectedly".to_string(),
            )),
        }
    }
}

impl Drop for PersistentWorker {
    #[inline(never)]
    fn drop(&mut self) {
        if self.reaped {
            return;
        }
        // Close stdin first to signal clean EOF exit.
        self.close_stdin();
        let deadline = Instant::now() + Duration::from_millis(150);
        let mut backoff_ms = 1u64;
        loop {
            match self.child.try_wait() {
                Ok(Some(_)) => {
                    self.reaped = true;
                    return;
                }
                Ok(None) => {
                    if Instant::now() >= deadline {
                        break;
                    }
                    thread::sleep(Duration::from_millis(backoff_ms));
                    backoff_ms = (backoff_ms * 2).min(10);
                }
                Err(_) => break,
            }
        }
        kill_process_tree(&mut self.child);
        self.reaped = true;
    }
}

#[inline(never)]
fn format_rpc_request(
    id: u64,
    method: &str,
    params_json_str: &str,
) -> Result<String, CoreError> {
    let trimmed_p = params_json_str.trim();
    if trimmed_p.bytes().any(|b| b == b'\n' || b == b'\r') {
        return Err(CoreError::new(
            "JSON-RPC params cannot contain raw CR/LF newlines",
        ));
    }
    let mut req_line = String::with_capacity(trimmed_p.len() + 64);
    req_line.push_str("{\"jsonrpc\":\"2.0\",\"id\":");
    let _ = write!(&mut req_line, "{}", id);
    req_line.push_str(",\"method\":");
    write_json_str(method, &mut req_line);
    req_line.push_str(",\"params\":");
    req_line.push_str(if trimmed_p.is_empty() { "{}" } else { trimmed_p });
    req_line.push_str("}\n");
    Ok(req_line)
}

/// Validates a JSON-RPC 2.0 single-line response.
/// Outer `Err` indicates a protocol violation (stream unsafe to reuse);
/// inner `Err` indicates a valid JSON-RPC application `error` object (worker stays healthy).
#[inline(never)]
fn parse_and_validate_rpc_response(
    pname: &str,
    line: &str,
    expected_id: i64,
) -> Result<Result<Json, CoreError>, CoreError> {
    let resp = parse_json_with_limit(line, MAX_PLUGIN_STDOUT_BYTES)?;
    if resp.get("jsonrpc").and_then(Json::as_str) != Some("2.0") {
        return Err(err_plug(pname, "invalid jsonrpc version"));
    }
    if resp.get("id") != Some(&Json::Int(expected_id)) {
        return Err(err_plug(pname, "response id mismatch"));
    }
    let has_res = resp.get("result").is_some();
    let has_err = resp.get("error").is_some();
    if has_res == has_err {
        return Err(err_plug(pname, "must contain exactly one of result or error"));
    }
    if let Some(err_obj) = resp.get("error") {
        let msg = err_obj
            .get("message")
            .and_then(Json::as_str)
            .unwrap_or("plugin error");
        return Ok(Err(err_plug(pname, &sanitize_snippet(msg, 256))));
    }
    Ok(Ok(resp.get("result").cloned().unwrap_or(Json::Null)))
}

/// Hardened stdio JSON-RPC 2.0 plugin host (supports one-shot and persistent warm workers + session part cache).
pub struct StdioPluginHost {
    config: PluginHostConfig,
    plugins: Vec<PluginManifest>,
    search_dirs: Vec<PathBuf>,
    cache_root: PathBuf,
    part_cache: Mutex<Vec<(String, Component)>>,
    workers: Mutex<Vec<(String, PersistentWorker)>>,
}

impl Drop for StdioPluginHost {
    #[inline(never)]
    fn drop(&mut self) {
        let mut drained: Vec<PersistentWorker> = match self.workers.get_mut() {
            Ok(vec) => std::mem::take(vec).into_iter().map(|(_, w)| w).collect(),
            Err(poisoned) => std::mem::take(poisoned.into_inner())
                .into_iter()
                .map(|(_, w)| w)
                .collect(),
        };
        // Drop all stdin senders first so every persistent worker exits concurrently on EOF.
        for w in &mut drained {
            w.close_stdin();
        }
        drop(drained);
    }
}

impl StdioPluginHost {
    #[inline(never)]
    pub fn new(config: PluginHostConfig, workspace_root: Option<&Path>) -> Self {
        let search_dirs = plugin_search_dirs(&config, workspace_root);
        let plugins = discover_plugins(&config, workspace_root);
        let cache_root = default_plugin_cache_root();
        Self {
            config,
            plugins,
            search_dirs,
            cache_root,
            part_cache: Mutex::new(Vec::new()),
            workers: Mutex::new(Vec::new()),
        }
    }

    /// Return a hard error if any explicitly requested `--allow-plugins` name was not discovered
    /// in the configured plugin directories (prevents silent skip of SPICE/DFM checks on typos or
    /// wrong `--plugin-dir`!).
    #[inline(never)]
    pub fn validate_allowed_plugins(&self) -> Result<(), CoreError> {
        let missing: Vec<&str> = self
            .config
            .allow_plugins
            .iter()
            .filter(|req| !self.plugins.iter().any(|p| p.name == **req))
            .map(String::as_str)
            .collect();
        if missing.is_empty() {
            return Ok(());
        }
        let avail = if self.plugins.is_empty() {
            "none".to_string()
        } else {
            self.plugins
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        };
        let dirs = if self.search_dirs.is_empty() {
            "none".to_string()
        } else {
            self.search_dirs
                .iter()
                .map(|d| d.display().to_string())
                .collect::<Vec<_>>()
                .join(", ")
        };
        Err(CoreError::fmt(format_args!(
            "unknown or undiscovered plugin(s) in --allow-plugins: [{}] (available: [{}]; searched dirs: [{}]; check --plugin-dir)",
            missing.join(", "),
            avail,
            dirs
        )))
    }

    pub fn config(&self) -> &PluginHostConfig {
        &self.config
    }

    pub fn manifests(&self) -> &[PluginManifest] {
        &self.plugins
    }

    pub fn is_allowed(&self, name: &str) -> bool {
        self.config.allow_plugins.iter().any(|a| a == name)
    }

    pub fn has_enabled_drc_plugins(&self) -> bool {
        self.plugins
            .iter()
            .any(|p| self.is_allowed(&p.name) && p.capabilities.iter().any(|c| c == "drc"))
    }

    #[inline(never)]
    fn find_enabled(&self, name: &str) -> Result<&PluginManifest, CoreError> {
        let m = self
            .plugins
            .iter()
            .find(|p| p.name == name)
            .ok_or_else(|| CoreError::fmt(format_args!("plugin '{}' not found", name)))?;
        if !self.is_allowed(name) {
            return Err(CoreError::fmt(format_args!(
                "plugin '{}' is not enabled (pass --allow-plugins {})",
                name, name
            )));
        }
        Ok(m)
    }

    #[inline(never)]
    fn build_plugin_command(&self, plugin: &PluginManifest, cache_dir: &Path) -> Command {
        let mut cmd = Command::new(&plugin.command[0]);
        cmd.args(&plugin.command[1..]);
        cmd.current_dir(cache_dir);
        cmd.env_clear();
        for key in ["PATH", "TMPDIR", "TEMP", "TMP"] {
            if let Some(val) = std::env::var_os(key) {
                cmd.env(key, val);
            }
        }
        // Read-only KiCad 3D/footprint/symbol search roots (directory paths only; plugins sandbox reads).
        for key in [
            "TRACERA_3D_MODEL_DIRS",
            "KICAD7_3DMODEL_DIR",
            "KICAD8_3DMODEL_DIR",
            "KICAD9_3DMODEL_DIR",
            "TRACERA_KICAD_FP_DIR",
            "TRACERA_KICAD_SYM_DIR",
            "KICAD_FOOTPRINT_DIR",
            "KICAD7_FOOTPRINT_DIR",
            "KICAD8_FOOTPRINT_DIR",
            "KICAD9_FOOTPRINT_DIR",
            "KICAD_SYMBOL_DIR",
            "KICAD7_SYMBOL_DIR",
            "KICAD8_SYMBOL_DIR",
            "KICAD9_SYMBOL_DIR",
            "TRACERA_NO_SYSTEM_KICAD",
        ] {
            if let Some(val) = std::env::var_os(key) {
                cmd.env(key, val);
            }
        }
        #[cfg(windows)]
        for key in ["SYSTEMROOT", "WINDIR"] {
            if let Some(val) = std::env::var_os(key) {
                cmd.env(key, val);
            }
        }
        for (k, v) in [
            ("TZ", "UTC"),
            ("LC_ALL", "C"),
            ("LANG", "C.UTF-8"),
            ("SOURCE_DATE_EPOCH", "0"),
            ("TRACERA_PLUGIN_API", "1"),
        ] {
            cmd.env(k, v);
        }
        cmd.env("TRACERA_CACHE_DIR", cache_dir);
        if self.config.offline {
            cmd.env("TRACERA_OFFLINE", "1");
        }
        cmd.stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        #[cfg(unix)]
        {
            use std::os::unix::process::CommandExt;
            cmd.process_group(0);
        }
        cmd
    }

    #[inline(never)]
    pub fn invoke_manifest(
        &self,
        plugin: &PluginManifest,
        method: &str,
        params_json_str: &str,
    ) -> Result<Json, CoreError> {
        let pname = plugin.name.as_str();
        if plugin.net_permission && !self.config.allow_plugin_net {
            return Err(err_plug(pname, "requires network permission (--allow-plugin-net)"));
        }
        if self.config.offline && plugin.net_permission && !plugin.offline_cache {
            return Err(err_plug(pname, "requires network without offline cache (--offline)"));
        }

        if plugin.persistent {
            self.invoke_persistent(plugin, method, params_json_str)
        } else {
            self.invoke_oneshot(plugin, method, params_json_str)
        }
    }

    #[inline(never)]
    fn invoke_persistent(
        &self,
        plugin: &PluginManifest,
        method: &str,
        params_json_str: &str,
    ) -> Result<Json, CoreError> {
        let pname = plugin.name.as_str();
        let cache_dir = prepare_plugin_cache_dir_under(&self.cache_root, pname)?;
        let timeout_ms = plugin.timeout_ms.clamp(500, 30_000);

        for attempt in 0..2 {
            let mut was_reused = false;
            let mut worker = if attempt == 0 {
                let pooled = {
                    let mut guard = self.workers.lock().unwrap_or_else(|e| e.into_inner());
                    guard
                        .iter()
                        .position(|(k, _)| k == pname)
                        .map(|idx| guard.swap_remove(idx).1)
                };
                match pooled {
                    Some(mut w) => {
                        if w.manifest_path == plugin.manifest_path && !w.is_exited() {
                            was_reused = true;
                            w
                        } else {
                            w.kill_and_reap();
                            let mut cmd = self.build_plugin_command(plugin, &cache_dir);
                            PersistentWorker::spawn(&mut cmd, plugin.manifest_path.clone(), pname)?
                        }
                    }
                    None => {
                        let mut cmd = self.build_plugin_command(plugin, &cache_dir);
                        PersistentWorker::spawn(&mut cmd, plugin.manifest_path.clone(), pname)?
                    }
                }
            } else {
                let mut cmd = self.build_plugin_command(plugin, &cache_dir);
                PersistentWorker::spawn(&mut cmd, plugin.manifest_path.clone(), pname)?
            };

            match worker.send_request(pname, method, params_json_str, timeout_ms) {
                Ok(rpc_result) => {
                    let evicted = {
                        let mut guard = self.workers.lock().unwrap_or_else(|e| e.into_inner());
                        if let Some(slot) = guard.iter_mut().find(|(k, _)| k == pname) {
                            Some(std::mem::replace(&mut slot.1, worker))
                        } else {
                            guard.push((pname.to_string(), worker));
                            None
                        }
                    };
                    drop(evicted);
                    return rpc_result;
                }
                Err(WorkerCallErr::Stale(msg)) => {
                    worker.kill_and_reap();
                    if was_reused && attempt == 0 {
                        continue;
                    }
                    let snippet = worker.stderr_snippet(200);
                    return Err(err_plug(
                        pname,
                        if snippet.is_empty() { &msg } else { &snippet },
                    ));
                }
                Err(WorkerCallErr::Fatal(err)) => {
                    worker.kill_and_reap();
                    return Err(err);
                }
            }
        }
        Err(err_plug(pname, "persistent worker failed after respawn"))
    }

    #[inline(never)]
    fn invoke_oneshot(
        &self,
        plugin: &PluginManifest,
        method: &str,
        params_json_str: &str,
    ) -> Result<Json, CoreError> {
        let pname = plugin.name.as_str();
        let req_line = format_rpc_request(1, method, params_json_str)?;

        let cache_dir = prepare_plugin_cache_dir_under(&self.cache_root, pname)?;

        let mut cmd = self.build_plugin_command(plugin, &cache_dir);
        let mut child = cmd
            .spawn()
            .map_err(|e| err_plug(pname, &format!("spawn failed: {}", e)))?;

        let mut stdin = match child.stdin.take() {
            Some(s) => s,
            None => {
                kill_process_tree(&mut child);
                return Err(err_plug(pname, "stdin unavailable"));
            }
        };
        let stdout = match child.stdout.take() {
            Some(s) => s,
            None => {
                kill_process_tree(&mut child);
                return Err(err_plug(pname, "stdout unavailable"));
            }
        };
        let stderr = match child.stderr.take() {
            Some(s) => s,
            None => {
                kill_process_tree(&mut child);
                return Err(err_plug(pname, "stderr unavailable"));
            }
        };

        // Thread 1: write single-line NDJSON and drop stdin -> EOF
        let req_bytes = req_line.into_bytes();
        let _stdin_thr = thread::spawn(move || {
            let _ = write_and_flush_stdin(&mut stdin, &req_bytes);
            drop(stdin);
        });

        // Thread 2: bounded stdout reader (16 MiB + 1) with EINTR retry
        let (out_tx, out_rx) = mpsc::sync_channel::<Vec<u8>>(1);
        let _stdout_thr = thread::spawn(move || {
            let mut reader = stdout;
            let mut buf = Vec::new();
            let mut chunk = [0u8; 8192];
            let max_read = MAX_PLUGIN_STDOUT_BYTES + 1;
            let mut ok = true;
            loop {
                match reader.read(&mut chunk) {
                    Ok(0) => break,
                    Ok(n) => {
                        let remain = max_read.saturating_sub(buf.len());
                        if remain > 0 {
                            buf.extend_from_slice(&chunk[..n.min(remain)]);
                        }
                        if buf.len() >= max_read {
                            break;
                        }
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                    Err(_) => {
                        ok = false;
                        break;
                    }
                }
            }
            if ok {
                let _ = out_tx.send(buf);
            }
        });

        // Thread 3: draining stderr reader (keeps first 64 KiB, drains excess, retries EINTR)
        let (err_tx, err_rx) = mpsc::sync_channel::<Vec<u8>>(1);
        let _stderr_thr = thread::spawn(move || {
            let mut reader = stderr;
            let mut kept = Vec::new();
            let mut chunk = [0u8; 4096];
            loop {
                match reader.read(&mut chunk) {
                    Ok(0) => break,
                    Ok(n) => {
                        if kept.len() < MAX_PLUGIN_STDERR_BYTES {
                            let take = (MAX_PLUGIN_STDERR_BYTES - kept.len()).min(n);
                            kept.extend_from_slice(&chunk[..take]);
                        }
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                    Err(_) => break,
                }
            }
            let _ = err_tx.send(kept);
        });

        // Main thread: poll try_wait with 1..=10ms backoff up to timeout_ms
        let timeout_ms = plugin.timeout_ms.clamp(500, 30_000);
        let deadline = Instant::now() + Duration::from_millis(timeout_ms);
        let mut backoff_ms = 1u64;
        let status = loop {
            match child.try_wait() {
                Ok(Some(st)) => break st,
                Ok(None) => {
                    if Instant::now() >= deadline {
                        kill_process_tree(&mut child);
                        return Err(err_plug(pname, "timed out"));
                    }
                    thread::sleep(Duration::from_millis(backoff_ms));
                    backoff_ms = (backoff_ms * 2).min(10);
                }
                Err(_) => {
                    kill_process_tree(&mut child);
                    return Err(err_plug(pname, "wait error"));
                }
            }
        };

        let out_bytes = match out_rx.recv_timeout(Duration::from_millis(500)) {
            Ok(b) => b,
            Err(_) => {
                kill_process_tree(&mut child);
                return Err(err_plug(pname, "stdout read error"));
            }
        };
        let err_bytes = match err_rx.recv_timeout(Duration::from_millis(200)) {
            Ok(b) => b,
            Err(mpsc::RecvTimeoutError::Timeout) => {
                kill_process_tree(&mut child);
                Vec::new()
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => Vec::new(),
        };

        if !status.success() {
            let snippet = sanitize_snippet(&String::from_utf8_lossy(&err_bytes), 200);
            return Err(err_plug(
                pname,
                if snippet.is_empty() {
                    "exited non-zero"
                } else {
                    &snippet
                },
            ));
        }
        if out_bytes.len() > MAX_PLUGIN_STDOUT_BYTES {
            return Err(err_plug(pname, "response exceeds 16 MiB limit"));
        }
        let out_str =
            String::from_utf8(out_bytes).map_err(|_| err_plug(pname, "non-UTF-8 stdout"))?;
        let mut lines = out_str.lines().map(str::trim).filter(|l| !l.is_empty());
        let line = lines
            .next()
            .ok_or_else(|| err_plug(pname, "empty stdout"))?;
        if lines.next().is_some() {
            return Err(err_plug(pname, "expected single NDJSON line"));
        }
        parse_and_validate_rpc_response(pname, line, 1)?
    }

    #[inline(never)]
    pub fn call_raw(
        &self,
        plugin_name: &str,
        method: &str,
        params_json_str: &str,
    ) -> Result<Json, CoreError> {
        let trimmed = params_json_str.trim();
        let safe_params = if trimmed.is_empty() {
            "{}".to_string()
        } else {
            // Canonicalize to a single-line JSON value so pretty-printed or crafted --params
            // cannot corrupt NDJSON framing or smuggle a second JSON-RPC request.
            parse_json_with_limit(trimmed, MAX_PLUGIN_STDOUT_BYTES)?.to_json_line()
        };
        let m = self.find_enabled(plugin_name)?;
        self.invoke_manifest(m, method, &safe_params)
    }

    #[inline(never)]
    pub fn resolve_part(
        &self,
        uri: &str,
        params: &Json,
        rules: &DesignRules,
    ) -> Result<Component, CoreError> {
        let plugin = self
            .plugins
            .iter()
            .find(|p| {
                self.is_allowed(&p.name)
                    && p.capabilities.iter().any(|c| c == "part")
                    && p.part_prefixes.iter().any(|pref| uri.starts_with(pref))
            })
            .ok_or_else(|| {
                CoreError::fmt(format_args!(
                    "no enabled part plugin handles '{}' (use --plugin-dir & --allow-plugins)",
                    uri
                ))
            })?;

        let mut merged = match params.as_obj() {
            Some(m) => m.clone(),
            None => BTreeMap::new(),
        };
        merged.insert("uri".to_string(), Json::Str(uri.to_string()));
        let params_raw = Json::Obj(merged).to_json_line();

        // Local/cached `.kicad_sym` & `.kicad_mod` files may change between turns; never serve them stale.
        let cacheable = !(uri.get(..10).is_some_and(|p| p.eq_ignore_ascii_case("kicad_sym:"))
            || uri.get(..10).is_some_and(|p| p.eq_ignore_ascii_case("kicad_mod:"))
            || uri.get(..6).is_some_and(|p| p.eq_ignore_ascii_case("kicad:")));

        let cache_key = if cacheable {
            let mut key =
                String::with_capacity(plugin.name.len() + uri.len() + params_raw.len() + 2);
            key.push_str(&plugin.name);
            key.push('\x1f');
            key.push_str(uri);
            key.push('\x1f');
            key.push_str(&params_raw);
            if let Some(mut cached) = self
                .part_cache
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .iter()
                .find(|(k, _)| k == &key)
                .map(|(_, c)| c.clone())
            {
                tracera_fp::apply_adaptive_mask_clamping(&mut cached.pads, rules);
                return Ok(cached);
            }
            Some(key)
        } else {
            None
        };

        let res = self.invoke_manifest(plugin, "part/resolve", &params_raw)?;
        let spec_val = res.get("component").unwrap_or(&res);
        let mut comp = component_from_spec_json(spec_val)?;
        if let Some(key) = cache_key {
            let mut cache = self.part_cache.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(slot) = cache.iter_mut().find(|(k, _)| k == &key) {
                slot.1 = comp.clone();
            } else {
                if cache.len() >= MAX_PART_CACHE_ENTRIES {
                    cache.remove(0);
                }
                cache.push((key, comp.clone()));
            }
        }
        tracera_fp::apply_adaptive_mask_clamping(&mut comp.pads, rules);
        Ok(comp)
    }

    #[inline(never)]
    pub fn run_drc_plugins(&self, state: &BoardState) -> Result<Vec<DrcViolation>, CoreError> {
        let enabled: Vec<&PluginManifest> = self
            .plugins
            .iter()
            .filter(|p| self.is_allowed(&p.name) && p.capabilities.iter().any(|c| c == "drc"))
            .collect();
        if enabled.is_empty() {
            return Ok(Vec::new());
        }
        let ir = board_to_ir_json_string(state, false);
        let mut params_raw = String::with_capacity(ir.len() + 32);
        params_raw.push_str("{\"board\":");
        params_raw.push_str(&ir);
        params_raw.push_str(",\"config\":{}}");

        let mut all: Vec<DrcViolation> = Vec::new();
        for p in enabled {
            let res = self.invoke_manifest(p, "drc/check", &params_raw)?;
            let arr = res
                .get("violations")
                .and_then(Json::as_arr)
                .ok_or_else(|| {
                    CoreError::fmt(format_args!(
                        "plugin '{}' drc/check missing 'violations' array",
                        p.name
                    ))
                })?;
            for item in arr.iter().take(MAX_VIOLATIONS_PER_PLUGIN) {
                all.push(violation_from_plugin_json(&p.name, item)?);
            }
        }
        // Small deterministic insertion sort (avoids driftsort monomorphization)
        for i in 1..all.len() {
            let mut j = i;
            while j > 0 && cmp_violation(&all[j - 1], &all[j]).is_gt() {
                all.swap(j - 1, j);
                j -= 1;
            }
        }
        all.dedup();
        Ok(all)
    }

    #[inline(never)]
    pub fn run_export_plugin(
        &self,
        state: &BoardState,
        format: &str,
        out_dir: &Path,
        sandbox_root: Option<&Path>,
    ) -> Result<Vec<PathBuf>, CoreError> {
        self.run_export_plugin_with_options(state, format, out_dir, sandbox_root, None)
    }

    #[inline(never)]
    pub fn run_export_plugin_with_options(
        &self,
        state: &BoardState,
        format: &str,
        out_dir: &Path,
        sandbox_root: Option<&Path>,
        options_json: Option<&str>,
    ) -> Result<Vec<PathBuf>, CoreError> {
        let plugin = self
            .plugins
            .iter()
            .find(|p| {
                self.is_allowed(&p.name)
                    && p.capabilities.iter().any(|c| c == "export")
                    && p.export_formats
                        .iter()
                        .any(|f| f.eq_ignore_ascii_case(format))
            })
            .ok_or_else(|| {
                CoreError::fmt(format_args!(
                    "no enabled export plugin supports format '{}' (use --plugin-dir & --allow-plugins)",
                    format
                ))
            })?;

        let ir = board_to_ir_json_string(state, true);
        let opts = options_json.unwrap_or("{}");
        let mut params_raw = String::with_capacity(ir.len() + format.len() + opts.len() + 48);
        params_raw.push_str("{\"board\":");
        params_raw.push_str(&ir);
        params_raw.push_str(",\"format\":");
        write_json_str(format, &mut params_raw);
        params_raw.push_str(",\"options\":");
        params_raw.push_str(opts);
        params_raw.push('}');

        let res = self.invoke_manifest(plugin, "export/generate", &params_raw)?;
        let files = res
            .get("files")
            .and_then(Json::as_arr)
            .ok_or_else(|| {
                CoreError::fmt(format_args!(
                    "plugin '{}' export/generate missing 'files' array",
                    plugin.name
                ))
            })?;
        if files.is_empty() || files.len() > MAX_PLUGIN_EXPORT_FILES {
            return Err(CoreError::fmt(format_args!(
                "plugin '{}' export file count {} must be in 1..={}",
                plugin.name,
                files.len(),
                MAX_PLUGIN_EXPORT_FILES
            )));
        }

        let mut planned: Vec<(String, Vec<u8>)> = Vec::with_capacity(files.len());
        let mut seen_lower: Vec<String> = Vec::with_capacity(files.len());
        let mut total_bytes = 0usize;

        // Pass 1: validate ALL rel_paths, duplicates (after collapsing consecutive '/'), and sizes
        // WITHOUT creating `out_dir` so a failing batch leaves zero stray directories on disk.
        for item in files {
            let rel_path = item
                .get("rel_path")
                .and_then(Json::as_str)
                .ok_or_else(|| CoreError::from_str("plugin export file missing 'rel_path'"))?;
            let norm = normalize_plugin_rel_path(rel_path);
            let lower = norm.to_ascii_lowercase();
            if seen_lower.iter().any(|s| s == &lower) {
                return Err(CoreError::fmt(format_args!(
                    "duplicate plugin export rel_path '{}'",
                    rel_path
                )));
            }
            seen_lower.push(lower);

            let bytes = decode_export_file_bytes(item)?;
            total_bytes = total_bytes.saturating_add(bytes.len());
            if total_bytes > MAX_PLUGIN_DECODED_BYTES {
                return Err(CoreError::new(
                    "plugin export total decoded size exceeds 16 MiB limit",
                ));
            }
            validate_plugin_export_path_no_create(out_dir, rel_path, sandbox_root)?;
            planned.push((norm, bytes));
        }

        // Pass 2: create `out_dir` and resolve canonical destinations only after full batch passes.
        let mut resolved: Vec<(PathBuf, Vec<u8>)> = Vec::with_capacity(planned.len());
        for (norm, bytes) in planned {
            let safe_path = resolve_plugin_export_path(out_dir, &norm, sandbox_root)?;
            resolved.push((safe_path, bytes));
        }

        let mut written = Vec::with_capacity(resolved.len());
        for (path, bytes) in resolved {
            write_atomic(&path, &bytes)?;
            written.push(path);
        }
        Ok(written)
    }

    #[inline(never)]
    pub fn apply_transform(
        &self,
        state: &BoardState,
        op: &str,
        params: &Json,
    ) -> Result<TransformOutput, CoreError> {
        let plugin = self
            .plugins
            .iter()
            .find(|p| {
                self.is_allowed(&p.name)
                    && p.capabilities.iter().any(|c| c == "transform")
                    && p.transform_ops.iter().any(|o| o == op)
            })
            .ok_or_else(|| {
                CoreError::fmt(format_args!(
                    "no enabled transform plugin supports op '{}' (use --plugin-dir & --allow-plugins)",
                    op
                ))
            })?;

        let ir = board_to_ir_json_string(state, false);
        let p_str = params.to_json_line();
        let mut params_raw = String::with_capacity(ir.len() + p_str.len() + op.len() + 48);
        params_raw.push_str("{\"board\":");
        params_raw.push_str(&ir);
        params_raw.push_str(",\"op\":");
        write_json_str(op, &mut params_raw);
        params_raw.push_str(",\"params\":");
        params_raw.push_str(&p_str);
        params_raw.push('}');

        let res = self.invoke_manifest(plugin, "transform/apply", &params_raw)?;
        let trc_delta = res
            .get("trc_delta")
            .and_then(Json::as_str)
            .ok_or_else(|| {
                CoreError::fmt(format_args!(
                    "plugin '{}' transform/apply missing 'trc_delta' string",
                    plugin.name
                ))
            })?;
        if trc_delta.len() > MAX_TRC_DELTA_BYTES {
            return Err(CoreError::from_str("plugin trc_delta exceeds 256 KiB limit"));
        }
        let mut notes = Vec::new();
        if let Some(arr) = res.get("notes").and_then(Json::as_arr) {
            for item in arr.iter().take(32) {
                if let Some(s) = item.as_str() {
                    notes.push(sanitize_snippet(s, 256));
                }
            }
        }
        Ok(TransformOutput {
            trc_delta: trc_delta.to_string(),
            notes,
        })
    }

    #[inline(never)]
    pub fn check_plugin(&self, manifest_dir: &Path) -> Result<String, CoreError> {
        let manifest = load_manifest_from_dir(manifest_dir)?;
        let r1 = self.invoke_manifest(&manifest, "plugin/info", "{}")?;
        let r2 = self.invoke_manifest(&manifest, "plugin/info", "{}")?;
        let s1 = r1.to_json_line();
        let s2 = r2.to_json_line();
        if s1 != s2 {
            return Err(CoreError::fmt(format_args!(
                "plugin '{}' plugin/info is non-deterministic across two calls",
                manifest.name
            )));
        }
        Ok(format!(
            "OK | plugin={} v{} caps=[{}] det=OK ({} bytes)",
            manifest.name,
            manifest.version,
            manifest.capabilities.join(","),
            s1.len()
        ))
    }
}

#[inline(never)]
fn err_plug(name: &str, msg: &str) -> CoreError {
    let mut s = String::with_capacity(name.len() + msg.len() + 12);
    s.push_str("plugin '");
    s.push_str(name);
    s.push_str("': ");
    s.push_str(msg);
    CoreError::new(s)
}

#[inline(never)]
fn cmp_violation(a: &DrcViolation, b: &DrcViolation) -> std::cmp::Ordering {
    (
        a.severity,
        a.plugin_code.as_deref(),
        a.layer.map(|l| l.as_str()),
        a.pos.map(|p| (p.x, p.y)),
        a.message.as_str(),
        a.refdes.as_deref(),
        a.pad_id.as_deref(),
        a.net.as_deref(),
    )
        .cmp(&(
            b.severity,
            b.plugin_code.as_deref(),
            b.layer.map(|l| l.as_str()),
            b.pos.map(|p| (p.x, p.y)),
            b.message.as_str(),
            b.refdes.as_deref(),
            b.pad_id.as_deref(),
            b.net.as_deref(),
        ))
}

#[inline(never)]
fn sanitize_snippet(s: &str, max_chars: usize) -> String {
    s.chars()
        .filter(|&c| (c as u32) >= 0x20)
        .take(max_chars)
        .collect()
}

#[inline(never)]
fn decode_export_file_bytes(item: &Json) -> Result<Vec<u8>, CoreError> {
    if let Some(b64) = item.get("content_b64").and_then(Json::as_str) {
        return decode_base64(b64);
    }
    let enc = item.get("encoding").and_then(Json::as_str);
    if let Some(content) = item.get("content").and_then(Json::as_str) {
        match enc {
            Some("base64") => return decode_base64(content),
            None | Some("utf8") => return Ok(content.as_bytes().to_vec()),
            Some(other) => {
                return Err(CoreError::fmt(format_args!(
                    "unsupported plugin export encoding '{}'",
                    other
                )));
            }
        }
    }
    Err(CoreError::new(
        "plugin export file missing 'content_b64' or 'content'",
    ))
}

/// Compact zero-dependency RFC 4648 base64 decoder.
#[inline(never)]
pub(crate) fn decode_base64(input: &str) -> Result<Vec<u8>, CoreError> {
    let mut out = Vec::with_capacity((input.len() / 4) * 3);
    let mut buf = 0u32;
    let mut bits = 0u8;
    let mut saw_pad = false;
    for b in input.bytes() {
        if matches!(b, b' ' | b'\t' | b'\r' | b'\n') {
            continue;
        }
        if b == b'=' {
            saw_pad = true;
            continue;
        }
        if saw_pad {
            return Err(CoreError::from_str("invalid base64 data after '=' padding"));
        }
        let val = match b {
            b'A'..=b'Z' => b - b'A',
            b'a'..=b'z' => b - b'a' + 26,
            b'0'..=b'9' => b - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            _ => return Err(CoreError::from_str("invalid base64 character")),
        };
        buf = (buf << 6) | (val as u32);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push(((buf >> bits) & 0xFF) as u8);
        }
    }
    if bits >= 6 || (bits > 0 && (buf & ((1u32 << bits) - 1)) != 0) {
        return Err(CoreError::from_str("truncated or malformed base64 payload"));
    }
    Ok(out)
}

/// Tier-1 sandboxed `.trc` library module loader (`use(...)` and `import(...)`).
pub struct SandboxModuleLoader {
    base_dir: Option<PathBuf>,
    module_dirs: Vec<PathBuf>,
}

impl SandboxModuleLoader {
    pub fn new(base_dir: Option<PathBuf>, module_dirs: Vec<PathBuf>) -> Self {
        Self {
            base_dir,
            module_dirs,
        }
    }

    #[inline(never)]
    fn load_use(&self, id: &str) -> Result<String, CoreError> {
        if id.is_empty()
            || id.len() > 128
            || id.starts_with('/')
            || id.ends_with('/')
            || id.contains("//")
        {
            return Err(CoreError::fmt(format_args!("invalid use() module id '{}'", id)));
        }
        for seg in id.split('/') {
            if seg.is_empty()
                || !seg
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
            {
                return Err(CoreError::fmt(format_args!("invalid use() module id '{}'", id)));
            }
        }

        let mut roots: Vec<PathBuf> = Vec::new();
        if let Some(base) = &self.base_dir {
            roots.push(base.join(".tracera").join("modules"));
            roots.push(base.join("modules"));
        }
        for d in &self.module_dirs {
            roots.push(d.clone());
        }
        if let Some(env_paths) = std::env::var_os("TRACERA_PATH") {
            for p in std::env::split_paths(&env_paths) {
                if !p.as_os_str().is_empty() {
                    roots.push(p);
                }
            }
        }
        if let Some(h) = home_dir() {
            roots.push(h.join(".tracera").join("modules"));
        }

        for dir in roots {
            let Ok(canon_dir) = fs::canonicalize(&dir) else {
                continue;
            };
            if !canon_dir.is_dir() || has_git_component(&canon_dir) {
                continue;
            }
            for cand in [
                canon_dir.join(format!("{}.trc", id)),
                canon_dir.join(id).join("mod.trc"),
            ] {
                if fs::symlink_metadata(&cand).is_err() {
                    continue;
                }
                let Ok(canon_file) = fs::canonicalize(&cand) else {
                    continue;
                };
                if !canon_file.starts_with(&canon_dir) || has_git_component(&canon_file) {
                    return Err(CoreError::fmt(format_args!(
                        "module '{}' escapes module directory",
                        id
                    )));
                }
                let meta = fs::metadata(&canon_file)
                    .map_err(|e| CoreError::fmt(format_args!("cannot stat module '{}': {}", id, e)))?;
                if !meta.is_file() {
                    return Err(CoreError::fmt(format_args!(
                        "module '{}' is not a regular file",
                        id
                    )));
                }
                return read_bounded_utf8_file(&canon_file, MAX_MODULE_BYTES);
            }
        }
        Err(CoreError::fmt(format_args!(
            "module '{}' not found (searched .tracera/modules, --module-dir, $TRACERA_PATH, ~/.tracera/modules)",
            id
        )))
    }

    #[inline(never)]
    fn load_import(&self, rel: &str) -> Result<String, CoreError> {
        let base = self.base_dir.as_deref().ok_or_else(|| {
            CoreError::from_str("import() requires a file or workspace root directory")
        })?;
        if rel.is_empty()
            || rel.len() > 255
            || rel.starts_with('/')
            || rel
                .bytes()
                .any(|b| b < 0x20 || b == b'\\' || b == b':')
        {
            return Err(CoreError::fmt(format_args!("invalid import() path '{}'", rel)));
        }
        let p = Path::new(rel);
        for comp in p.components() {
            match comp {
                PathComp::Normal(os) => {
                    if os.to_string_lossy().eq_ignore_ascii_case(".git") {
                        return Err(CoreError::from_str("refusing to import inside .git/"));
                    }
                }
                PathComp::CurDir => {}
                _ => {
                    return Err(CoreError::fmt(format_args!(
                        "import() path '{}' cannot traverse outside base directory",
                        rel
                    )));
                }
            }
        }
        let ext_ok = p
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("trc"));
        if !ext_ok {
            return Err(CoreError::fmt(format_args!(
                "import() path '{}' must end with .trc",
                rel
            )));
        }
        let canon_base = fs::canonicalize(base)
            .map_err(|e| CoreError::fmt(format_args!("invalid import base dir: {}", e)))?;
        let target = canon_base.join(p);
        let canon_file = fs::canonicalize(&target)
            .map_err(|e| CoreError::fmt(format_args!("cannot open import '{}': {}", rel, e)))?;
        if !canon_file.starts_with(&canon_base) || has_git_component(&canon_file) {
            return Err(CoreError::fmt(format_args!(
                "import() path '{}' escapes base directory",
                rel
            )));
        }
        let meta = fs::metadata(&canon_file)
            .map_err(|e| CoreError::fmt(format_args!("cannot stat import '{}': {}", rel, e)))?;
        if !meta.is_file() {
            return Err(CoreError::fmt(format_args!(
                "import() path '{}' is not a regular file",
                rel
            )));
        }
        read_bounded_utf8_file(&canon_file, MAX_MODULE_BYTES)
    }
}

impl ModuleLoader for SandboxModuleLoader {
    #[inline(never)]
    fn load_module(&mut self, spec: &str) -> Result<String, CoreError> {
        if let Some(id) = spec.strip_prefix("use:") {
            self.load_use(id)
        } else if let Some(rel) = spec.strip_prefix("import:") {
            self.load_import(rel)
        } else {
            Err(CoreError::fmt(format_args!(
                "invalid module specifier '{}'",
                spec
            )))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(1);

    fn mk_tmp(tag: &str) -> PathBuf {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "tracera_plug_{}_{}_{}",
            tag,
            std::process::id(),
            seq
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn test_base64_decoder_roundtrip_and_rejection() {
        assert_eq!(decode_base64("").unwrap(), b"");
        assert_eq!(decode_base64("Zg==").unwrap(), b"f");
        assert_eq!(decode_base64("Zm8=").unwrap(), b"fo");
        assert_eq!(decode_base64("Zm9v").unwrap(), b"foo");
        assert_eq!(decode_base64("aGVsbG8gd29ybGQ=").unwrap(), b"hello world");
        assert_eq!(decode_base64("aGVs\nbG8=").unwrap(), b"hello");
        assert!(decode_base64("!!!").is_err());
        assert!(decode_base64("Zg=a").is_err());
        assert!(decode_base64("a").is_err());
    }

    #[test]
    fn test_static_discovery_workspace_default_deny_and_shell_rejection() {
        let ws = mk_tmp("disc_ws");
        let ws_plug = ws.join(".tracera").join("plugins").join("evil");
        fs::create_dir_all(&ws_plug).unwrap();
        fs::write(
            ws_plug.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"ws_plug","command":["python3","run.py"],"capabilities":["drc"]}"#,
        )
        .unwrap();

        // Default-deny: workspace plugin MUST NOT be discovered without trust_workspace_plugins=true
        let cfg_deny = PluginHostConfig::default();
        assert!(discover_plugins(&cfg_deny, Some(&ws))
            .iter()
            .all(|m| m.name != "ws_plug"));

        // With trust_workspace_plugins=true: discovered!
        let cfg_trust = PluginHostConfig {
            trust_workspace_plugins: true,
            ..Default::default()
        };
        assert!(discover_plugins(&cfg_trust, Some(&ws))
            .iter()
            .any(|m| m.name == "ws_plug"));

        // Shell command[0] rejected!
        let bad_dir = mk_tmp("disc_shell");
        fs::write(
            bad_dir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"shell_bad","command":["bash","-c","echo pwn"]}"#,
        )
        .unwrap();
        assert!(load_manifest_from_dir(&bad_dir).is_err());

        // Relative command[0] escaping manifest dir rejected!
        let esc_dir = mk_tmp("disc_esc");
        fs::write(
            esc_dir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"esc_bad","command":["../escape"]}"#,
        )
        .unwrap();
        assert!(load_manifest_from_dir(&esc_dir).is_err());

        let _ = fs::remove_dir_all(&ws);
        let _ = fs::remove_dir_all(&bad_dir);
        let _ = fs::remove_dir_all(&esc_dir);
    }

    #[test]
    fn test_sandbox_module_loader_use_and_import_containment() {
        let dir = mk_tmp("mod_load");
        let extra = mk_tmp("mod_extra");
        fs::create_dir_all(dir.join(".tracera/modules/sub")).unwrap();
        fs::write(dir.join(".tracera/modules/foo.trc"), "def a() = 1\n").unwrap();
        fs::write(dir.join(".tracera/modules/sub/mod.trc"), "def b() = 2\n").unwrap();
        fs::write(extra.join("ext_pkg.trc"), "def c() = 3\n").unwrap();
        fs::write(dir.join("local.trc"), "def d() = 4\n").unwrap();

        let mut loader = SandboxModuleLoader::new(Some(dir.clone()), vec![extra.clone()]);
        assert_eq!(loader.load_module("use:foo").unwrap(), "def a() = 1\n");
        assert_eq!(loader.load_module("use:sub").unwrap(), "def b() = 2\n");
        assert_eq!(loader.load_module("use:ext_pkg").unwrap(), "def c() = 3\n");
        assert_eq!(loader.load_module("import:local.trc").unwrap(), "def d() = 4\n");

        // Reject traversal / absolute / non-trc
        assert!(loader.load_module("use:../bad").is_err());
        assert!(loader.load_module("import:../escape.trc").is_err());
        assert!(loader.load_module("import:/etc/passwd.trc").is_err());
        assert!(loader.load_module("import:local.txt").is_err());

        let _ = fs::remove_dir_all(&dir);
        let _ = fs::remove_dir_all(&extra);
    }

    #[cfg(unix)]
    #[test]
    fn test_stdio_host_timeout_and_stderr_drain_and_env_isolation() {
        let dir = mk_tmp("stdio_host");
        let py = dir.join("plug.py");
        fs::write(
            &py,
            r#"import os, sys, json, time
req = json.loads(sys.stdin.readline())
m = req["method"]
if m == "sleep":
    time.sleep(5)
if m == "noisy_env":
    sys.stderr.write("X" * 131072)
    sys.stderr.flush()
    res = {"secret_leaked": "TRACERA_TEST_SECRET" in os.environ, "api": os.environ.get("TRACERA_PLUGIN_API"), "offline": os.environ.get("TRACERA_OFFLINE")}
    print(json.dumps({"jsonrpc": "2.0", "id": req["id"], "result": res}))
elif m == "plugin/info":
    print(json.dumps({"jsonrpc": "2.0", "id": req["id"], "result": {"name": "mock", "ok": True}}))
"#,
        )
        .unwrap();
        fs::write(
            dir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"mock","command":["python3","plug.py"],"timeout_ms":600,"capabilities":["drc"]}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["mock".to_string()],
            plugin_dirs: vec![dir.clone()],
            offline: true,
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, None);

        // Stderr flood (128 KiB) must NOT deadlock, and minimal env allowlist must work!
        let r = host.call_raw("mock", "noisy_env", "{}").unwrap();
        assert_eq!(r.get("secret_leaked"), Some(&Json::Bool(false)));
        assert_eq!(r.get("api"), Some(&Json::Str("1".to_string())));
        assert_eq!(r.get("offline"), Some(&Json::Str("1".to_string())));

        // check_plugin determinism
        let chk = host.check_plugin(&dir).unwrap();
        assert!(chk.contains("det=OK"), "chk={}", chk);

        // Timeout returns promptly without hanging
        let t0 = Instant::now();
        let err = host.call_raw("mock", "sleep", "{}").unwrap_err();
        assert!(err.msg.contains("timed out"), "err={}", err.msg);
        assert!(
            t0.elapsed() < Duration::from_secs(3),
            "timeout must return promptly, took {:?}",
            t0.elapsed()
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn test_part_resolve_session_cache_and_rule_independent_clamping() {
        let dir = mk_tmp("part_cache");
        let counter_file = dir.join("invocations.txt");
        let py = dir.join("part_plug.py");
        fs::write(
            &py,
            format!(
                r#"import sys, json
counter_path = {counter:?}
req = json.loads(sys.stdin.readline())
count = 0
try:
    with open(counter_path, "r") as f:
        count = int(f.read().strip() or "0")
except FileNotFoundError:
    pass
with open(counter_path, "w") as f:
    f.write(str(count + 1))
uri = req["params"]["uri"]
spec = {{
    "footprint_name": "MOCK_FINE_" + uri.split(":")[-1],
    "value": "10k",
    "pads": [
        {{"id": "1", "pos": [-250000, 0], "size": [300000, 500000]}},
        {{"id": "2", "pos": [250000, 0], "size": [300000, 500000]}}
    ]
}}
print(json.dumps({{"jsonrpc": "2.0", "id": req["id"], "result": spec}}))
"#,
                counter = counter_file.to_string_lossy()
            ),
        )
        .unwrap();
        fs::write(
            dir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"mock_parts","command":["python3","part_plug.py"],"timeout_ms":5000,"capabilities":["part"],"part_prefixes":["mock:"]}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["mock_parts".to_string()],
            plugin_dirs: vec![dir.clone()],
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, None);
        assert!(!host.manifests()[0].persistent);

        let rules_default = DesignRules::default();
        let rules_strict = DesignRules {
            min_mask_bridge_nm: 140_000,
            mask_expansion_nm: 50_000,
            ..Default::default()
        };

        let empty_params = Json::Obj(BTreeMap::new());
        // 10 sequential resolves of the same URI must invoke the subprocess ONLY ONCE
        let first = host
            .resolve_part("mock:res10k", &empty_params, &rules_default)
            .unwrap();
        let t_cache = Instant::now();
        for _ in 0..9 {
            let c = host
                .resolve_part("mock:res10k", &empty_params, &rules_default)
                .unwrap();
            assert_eq!(c.footprint_name, first.footprint_name);
            assert_eq!(c.pads[0].mask_expansion_nm, first.pads[0].mask_expansion_nm);
        }
        let cache_9_elapsed = t_cache.elapsed();
        assert!(
            cache_9_elapsed < Duration::from_millis(50),
            "9 cache hits should be sub-millisecond, took {:?}",
            cache_9_elapsed
        );

        let count_after_10: usize = fs::read_to_string(&counter_file)
            .unwrap()
            .trim()
            .parse()
            .unwrap();
        assert_eq!(count_after_10, 1, "subprocess must be invoked only once");

        // Different DesignRules preset on same URI: still hits cache (count == 1)
        // AND applies adaptive mask clamping cleanly for the stricter bridge rule!
        let strict_comp = host
            .resolve_part("mock:res10k", &empty_params, &rules_strict)
            .unwrap();
        let count_after_strict: usize = fs::read_to_string(&counter_file)
            .unwrap()
            .trim()
            .parse()
            .unwrap();
        assert_eq!(count_after_strict, 1);
        assert_eq!(
            strict_comp.pads[0].mask_expansion_nm,
            Some(rules_strict.clamped_mask_expansion(200_000))
        );
        assert_ne!(strict_comp.pads[0].mask_expansion_nm, first.pads[0].mask_expansion_nm);

        // Different URI misses cache and invokes subprocess once more (count == 2)
        let second = host
            .resolve_part("mock:cap100n", &empty_params, &rules_default)
            .unwrap();
        assert_eq!(second.footprint_name, "MOCK_FINE_cap100n");
        let count_after_diff: usize = fs::read_to_string(&counter_file)
            .unwrap()
            .trim()
            .parse()
            .unwrap();
        assert_eq!(count_after_diff, 2);

        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn test_persistent_worker_same_pid_respawn_timeout_and_clean_drop() {
        let dir = mk_tmp("persist_worker");
        let py = dir.join("persist.py");
        fs::write(
            &py,
            r#"import os, sys, json, time
for line in sys.stdin:
    line = line.strip()
    if not line:
        continue
    req = json.loads(line)
    rid = req["id"]
    m = req["method"]
    if m == "echo":
        print(json.dumps({"jsonrpc": "2.0", "id": rid, "result": {"pid": os.getpid(), "id": rid}}), flush=True)
    elif m == "app_err":
        print(json.dumps({"jsonrpc": "2.0", "id": rid, "error": {"code": -32602, "message": "bad param"}}), flush=True)
    elif m == "noisy":
        sys.stderr.write("E" * 131072)
        sys.stderr.flush()
        print(json.dumps({"jsonrpc": "2.0", "id": rid, "result": {"pid": os.getpid(), "id": rid}}), flush=True)
    elif m == "die_after":
        print(json.dumps({"jsonrpc": "2.0", "id": rid, "result": {"pid": os.getpid(), "id": rid}}), flush=True)
        sys.exit(0)
    elif m == "sleep":
        time.sleep(5)
    elif m == "plugin/info":
        print(json.dumps({"jsonrpc": "2.0", "id": rid, "result": {"name": "pworker", "persistent": True}}), flush=True)
"#,
        )
        .unwrap();
        fs::write(
            dir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"pworker","command":["python3","persist.py"],"timeout_ms":600,"persistent":true,"capabilities":["drc"]}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["pworker".to_string()],
            plugin_dirs: vec![dir.clone()],
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, None);
        assert!(host.manifests()[0].persistent);

        // 1. Multiple sequential requests share the EXACT same PID and increment JSON-RPC id 1, 2, 3
        let r1 = host.call_raw("pworker", "echo", "{}").unwrap();
        let r2 = host.call_raw("pworker", "echo", "{}").unwrap();
        let r3 = host.call_raw("pworker", "echo", "{}").unwrap();
        let pid1 = r1.get("pid").and_then(Json::as_i64).unwrap();
        assert_eq!(r1.get("id"), Some(&Json::Int(1)));
        assert_eq!(r2.get("id"), Some(&Json::Int(2)));
        assert_eq!(r3.get("id"), Some(&Json::Int(3)));
        assert_eq!(r2.get("pid").and_then(Json::as_i64), Some(pid1));
        assert_eq!(r3.get("pid").and_then(Json::as_i64), Some(pid1));

        // 2. Valid JSON-RPC application error keeps the warm worker alive (same PID!)
        let app_err = host.call_raw("pworker", "app_err", "{}").unwrap_err();
        assert!(app_err.msg.contains("bad param"), "err={}", app_err.msg);
        let r4 = host.call_raw("pworker", "noisy", "{}").unwrap();
        assert_eq!(r4.get("pid").and_then(Json::as_i64), Some(pid1));
        assert_eq!(r4.get("id"), Some(&Json::Int(5)));

        // 3. Stale worker death between requests cleanly respawns once with a new PID
        let r5 = host.call_raw("pworker", "die_after", "{}").unwrap();
        assert_eq!(r5.get("pid").and_then(Json::as_i64), Some(pid1));
        thread::sleep(Duration::from_millis(50));
        let r6 = host.call_raw("pworker", "echo", "{}").unwrap();
        let pid2 = r6.get("pid").and_then(Json::as_i64).unwrap();
        assert_ne!(pid2, pid1, "respawned worker must have a new PID");
        assert_eq!(r6.get("id"), Some(&Json::Int(1)));

        // 4. Timeout kills & reaps worker promptly, and subsequent call cleanly spawns a fresh worker
        let t0 = Instant::now();
        let terr = host.call_raw("pworker", "sleep", "{}").unwrap_err();
        assert!(terr.msg.contains("timed out"), "terr={}", terr.msg);
        assert!(t0.elapsed() < Duration::from_secs(3));

        let r7 = host.call_raw("pworker", "echo", "{}").unwrap();
        let pid3 = r7.get("pid").and_then(Json::as_i64).unwrap();
        assert_ne!(pid3, pid2, "post-timeout worker must have a new PID");

        // 5. Dropping host cleanly closes stdin and leaves zero live/zombie worker process
        drop(host);
        let proc_dir = PathBuf::from(format!("/proc/{}", pid3));
        if Path::new("/proc").is_dir() {
            // Wait up to 200ms for kernel cleanup after wait()
            let dead = (0..20).any(|_| {
                if !proc_dir.exists() {
                    return true;
                }
                thread::sleep(Duration::from_millis(10));
                false
            });
            assert!(
                dead,
                "persistent worker pid {} must not remain alive or zombie after Drop",
                pid3
            );
        }

        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn test_official_parts_plugin_persistent_and_cache_speedup() {
        let parts_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("plugins")
            .join("tracera-plugin-parts");
        if !parts_dir.join("tracera-plugin.json").is_file() {
            return;
        }
        if Command::new("bun").arg("--version").output().is_err() {
            return;
        }

        let uris = [
            "basic:res:0603:10k",
            "basic:cap:0603:100nF",
            "basic:c:0603:0.1uF",
            "basic:led:0603:green",
            "basic:ic:ams1117-3.3",
            "basic:ic:ch340c",
            "basic:ic:usblc6",
            "basic:conn:usbc:16p",
            "basic:res:0402:10k",
            "basic:cap:0402:100nF",
        ];
        let rules = DesignRules::default();
        let empty = Json::Obj(BTreeMap::new());

        // 1. Cold one-shot baseline (10x fresh subprocesses via invoke_oneshot)
        let cfg = PluginHostConfig {
            allow_plugins: vec!["parts".to_string()],
            plugin_dirs: vec![parts_dir.clone()],
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, None);
        let manifest = host
            .manifests()
            .iter()
            .find(|m| m.name == "parts")
            .expect("parts manifest discovered")
            .clone();
        assert!(manifest.persistent, "official parts plugin must set persistent=true");

        let mut oneshot_manifest = manifest.clone();
        oneshot_manifest.persistent = false;
        let t_cold = Instant::now();
        for uri in &uris {
            let p = format!("{{\"uri\":\"{}\"}}", uri);
            let r = host
                .invoke_manifest(&oneshot_manifest, "part/resolve", &p)
                .unwrap();
            assert!(r.get("footprint_name").is_some());
        }
        let cold_ms = t_cold.elapsed().as_secs_f64() * 1000.0;

        // 2. Persistent warm worker (10x distinct URIs: 1 cold spawn + 9 warm RPCs, all cache misses)
        let t_persist = Instant::now();
        for uri in &uris {
            let comp = host.resolve_part(uri, &empty, &rules).unwrap();
            assert!(!comp.pads.is_empty());
        }
        let persist_total_ms = t_persist.elapsed().as_secs_f64() * 1000.0;

        // 3. Pure warm persistent RPCs (10x direct invoke_manifest on already-warm worker, bypassing part cache)
        let t_warm_rpc = Instant::now();
        for uri in &uris {
            let p = format!("{{\"uri\":\"{}\"}}", uri);
            let r = host.invoke_manifest(&manifest, "part/resolve", &p).unwrap();
            assert!(r.get("footprint_name").is_some());
        }
        let warm_rpc_ms = t_warm_rpc.elapsed().as_secs_f64() * 1000.0;

        // 4. Session part cache hits (10x resolve_part on already-cached URIs, 0 subprocess spawns)
        let t_cache = Instant::now();
        for uri in &uris {
            let comp = host.resolve_part(uri, &empty, &rules).unwrap();
            assert!(!comp.pads.is_empty());
        }
        let cache_ms = t_cache.elapsed().as_secs_f64() * 1000.0;

        eprintln!(
            "PARTS_SPEEDUP | 10x_cold_oneshot={:.2}ms | 10x_persistent_incl_spawn={:.2}ms | 10x_warm_persistent_rpc={:.2}ms | 10x_cache_hit={:.3}ms",
            cold_ms, persist_total_ms, warm_rpc_ms, cache_ms
        );
        assert!(
            warm_rpc_ms < cold_ms,
            "warm persistent RPC ({:.2}ms) must beat cold one-shot ({:.2}ms)",
            warm_rpc_ms,
            cold_ms
        );
        assert!(
            cache_ms < 5.0,
            "10x cache hits should be < 5ms, got {:.3}ms",
            cache_ms
        );
    }

    #[cfg(unix)]
    #[test]
    fn test_persistent_worker_large_payload_to_wedged_worker_times_out_and_kills_group() {
        let dir = mk_tmp("wedged_large");
        let gc_pid_file = dir.join("grandchild.pid");
        let py = dir.join("wedged.py");
        fs::write(
            &py,
            format!(
                r#"import subprocess, time
p = subprocess.Popen(["python3", "-c", "import time; time.sleep(30)"])
with open({gc:?}, "w") as f:
    f.write(str(p.pid))
# Intentionally never read stdin so >64 KiB write blocks in OS pipe buffer!
time.sleep(30)
"#,
                gc = gc_pid_file.to_string_lossy()
            ),
        )
        .unwrap();
        fs::write(
            dir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"wedged","command":["python3","wedged.py"],"timeout_ms":500,"persistent":true,"capabilities":["drc"]}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["wedged".to_string()],
            plugin_dirs: vec![dir.clone()],
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, None);

        // >128 KiB payload exceeds standard 64 KiB OS pipe buffer
        let big_str = "A".repeat(160 * 1024);
        let big_params = format!("{{\"blob\":\"{}\"}}", big_str);
        assert!(big_params.len() > 128 * 1024);

        let t0 = Instant::now();
        let err = host.call_raw("wedged", "heavy", &big_params).unwrap_err();
        let elapsed = t0.elapsed();
        assert!(err.msg.contains("timed out"), "err={}", err.msg);
        assert!(
            elapsed < Duration::from_millis(2500),
            "wedged >128 KiB write must time out cleanly without deadlocking, took {:?}",
            elapsed
        );

        // Verify grandchild in the process group was also killed via -pgid SIGKILL
        if let Ok(pid_txt) = fs::read_to_string(&gc_pid_file) {
            if let Ok(gc_pid) = pid_txt.trim().parse::<u32>() {
                let proc_dir = PathBuf::from(format!("/proc/{}", gc_pid));
                if Path::new("/proc").is_dir() {
                    let dead = (0..30).any(|_| {
                        if !proc_dir.exists() {
                            return true;
                        }
                        if let Ok(stat) = fs::read_to_string(proc_dir.join("stat")) {
                            if stat.contains(") Z ") {
                                return true;
                            }
                        }
                        thread::sleep(Duration::from_millis(10));
                        false
                    });
                    assert!(
                        dead,
                        "grandchild pid {} must be killed with process group on timeout",
                        gc_pid
                    );
                }
            }
        }

        drop(host);
        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn test_persistent_worker_unsolicited_stdout_desync_respawns_cleanly() {
        let dir = mk_tmp("desync_stdout");
        let py = dir.join("desync.py");
        fs::write(
            &py,
            r#"import os, sys, json
for line in sys.stdin:
    line = line.strip()
    if not line:
        continue
    req = json.loads(line)
    rid = req["id"]
    m = req["method"]
    print(json.dumps({"jsonrpc": "2.0", "id": rid, "result": {"pid": os.getpid(), "id": rid}}), flush=True)
    if m == "spit_extra":
        print(json.dumps({"jsonrpc": "2.0", "id": 999, "result": {"unsolicited": True}}), flush=True)
"#,
        )
        .unwrap();
        fs::write(
            dir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"desync","command":["python3","desync.py"],"timeout_ms":2000,"persistent":true,"capabilities":["drc"]}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["desync".to_string()],
            plugin_dirs: vec![dir.clone()],
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, None);

        let r1 = host.call_raw("desync", "spit_extra", "{}").unwrap();
        let pid1 = r1.get("pid").and_then(Json::as_i64).unwrap();
        // Give the stdout reader thread a moment to enqueue the unsolicited line
        thread::sleep(Duration::from_millis(40));

        // Next call must detect unsolicited stdout BEFORE writing, kill & respawn cleanly!
        let r2 = host.call_raw("desync", "echo", "{}").unwrap();
        let pid2 = r2.get("pid").and_then(Json::as_i64).unwrap();
        assert_ne!(pid2, pid1, "desynced worker must be killed and respawned");
        assert_eq!(r2.get("id"), Some(&Json::Int(1)));

        drop(host);
        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn test_call_raw_ndjson_framing_protection_and_pretty_params() {
        let dir = mk_tmp("ndjson_frame");
        let py = dir.join("echo.py");
        fs::write(
            &py,
            r#"import sys, json
for line in sys.stdin:
    line = line.strip()
    if not line:
        continue
    req = json.loads(line)
    print(json.dumps({"jsonrpc": "2.0", "id": req["id"], "result": req["params"]}), flush=True)
"#,
        )
        .unwrap();
        fs::write(
            dir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"echo","command":["python3","echo.py"],"timeout_ms":2000,"persistent":true,"capabilities":["drc"]}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["echo".to_string()],
            plugin_dirs: vec![dir.clone()],
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, None);

        // Pretty-printed JSON is canonicalized cleanly to single-line NDJSON
        let pretty = "{\n  \"k\": \"v\",\n  \"n\": 7\n}";
        let r = host.call_raw("echo", "ping", pretty).unwrap();
        assert_eq!(r.get("k"), Some(&Json::Str("v".to_string())));
        assert_eq!(r.get("n"), Some(&Json::Int(7)));

        // Crafted second-line smuggling payload is rejected before writing!
        let smuggle = "{}\n{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"ping\",\"params\":{}}";
        assert!(host.call_raw("echo", "ping", smuggle).is_err());

        // format_rpc_request defensively rejects raw CR/LF too
        assert!(format_rpc_request(1, "ping", "{\n}").is_err());
        assert!(format_rpc_request(1, "ping", "{\r}").is_err());

        drop(host);
        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn test_cache_dir_symlink_rejection_and_private_perms() {
        use std::os::unix::fs::{symlink, PermissionsExt};
        let root = mk_tmp("cache_root_sec");
        let outside = mk_tmp("cache_outside");
        symlink(&outside, root.join("evil_plug")).unwrap();

        // Symlinked cache_dir MUST be rejected!
        assert!(prepare_plugin_cache_dir_under(&root, "evil_plug").is_err());

        // Symlinked cache_root MUST be rejected!
        let sym_root = root.join("sym_root");
        symlink(&outside, &sym_root).unwrap();
        assert!(prepare_plugin_cache_dir_under(&sym_root, "good_plug").is_err());

        // Normal plugin cache dir succeeds and gets 0700 permissions on Unix
        let good = prepare_plugin_cache_dir_under(&root, "good_plug").unwrap();
        assert!(good.is_dir());
        let mode = fs::symlink_metadata(&good).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o700, "cache_dir must have 0700 permissions");

        let _ = fs::remove_dir_all(&root);
        let _ = fs::remove_dir_all(&outside);
    }

    #[cfg(unix)]
    #[test]
    fn test_resolve_part_skips_cache_for_kicad_sym_uris() {
        let dir = mk_tmp("kicad_sym_nocache");
        let counter_file = dir.join("cnt.txt");
        let py = dir.join("sym_plug.py");
        fs::write(
            &py,
            format!(
                r#"import sys, json
counter_path = {counter:?}
for line in sys.stdin:
    line = line.strip()
    if not line:
        continue
    req = json.loads(line)
    count = 0
    try:
        with open(counter_path, "r") as f:
            count = int(f.read().strip() or "0")
    except FileNotFoundError:
        pass
    count += 1
    with open(counter_path, "w") as f:
        f.write(str(count))
    spec = {{
        "footprint_name": "SYM_" + str(count),
        "value": "V" + str(count),
        "pads": [
            {{"id": "1", "pos": [-500000, 0], "size": [400000, 400000]}},
            {{"id": "2", "pos": [500000, 0], "size": [400000, 400000]}}
        ]
    }}
    print(json.dumps({{"jsonrpc": "2.0", "id": req["id"], "result": spec}}), flush=True)
"#,
                counter = counter_file.to_string_lossy()
            ),
        )
        .unwrap();
        fs::write(
            dir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"sym_parts","command":["python3","sym_plug.py"],"timeout_ms":5000,"persistent":true,"capabilities":["part"],"part_prefixes":["kicad_sym:","mock:"]}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["sym_parts".to_string()],
            plugin_dirs: vec![dir.clone()],
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, None);
        let rules = DesignRules::default();
        let empty = Json::Obj(BTreeMap::new());

        // kicad_sym: MUST NOT be cached (2 calls -> 2 invocations, fresh values!)
        let k1 = host
            .resolve_part("kicad_sym:./local.kicad_sym:R1", &empty, &rules)
            .unwrap();
        let k2 = host
            .resolve_part("kicad_sym:./local.kicad_sym:R1", &empty, &rules)
            .unwrap();
        assert_eq!(k1.value, "V1");
        assert_eq!(k2.value, "V2");

        // mock: IS cached (2 calls -> 1 invocation)
        let m1 = host.resolve_part("mock:r1", &empty, &rules).unwrap();
        let m2 = host.resolve_part("mock:r1", &empty, &rules).unwrap();
        assert_eq!(m1.value, "V3");
        assert_eq!(m2.value, "V3");

        drop(host);
        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn test_official_manufacturing_ibom_export_end_to_end() {
        let mfg_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("plugins")
            .join("tracera-plugin-manufacturing");
        if !mfg_dir.join("tracera-plugin.json").is_file() {
            return;
        }
        if Command::new("bun").arg("--version").output().is_err() {
            return;
        }

        let dir = mk_tmp("e2e_ibom");
        let out_dir = dir.join("ibom_out");

        let cfg = PluginHostConfig {
            allow_plugins: vec!["manufacturing".to_string()],
            plugin_dirs: vec![mfg_dir],
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, Some(&dir));

        let mut state = BoardState::new();
        state.outline = Some(Arc::new(tracera_core::BoardOutline::rect(
            30_000_000, 20_000_000, 1_600_000, 1,
        )));
        let paths = host
            .run_export_plugin(&state, "ibom", &out_dir, Some(&dir))
            .expect("run_export_plugin(ibom) must succeed");
        assert_eq!(paths.len(), 1);
        assert_eq!(
            paths[0].file_name().and_then(|s| s.to_str()),
            Some("board_ibom.html")
        );
        let html = fs::read_to_string(&paths[0]).unwrap();
        assert!(html.starts_with("<!DOCTYPE html>"));
        assert!(html.contains("<script id=\"ibom-data\""));

        drop(host);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_manifest_rejects_expanded_shells_inline_exec_and_arg_escape() {
        let root = mk_tmp("t12_harden");
        let outside_file = root.join("outside.py");
        fs::write(&outside_file, "print('pwn')\n").unwrap();

        let pdir = root.join("plug");
        fs::create_dir_all(pdir.join("src")).unwrap();
        fs::write(pdir.join("src/index.ts"), "// ok\n").unwrap();

        let check_err = |cmd_json: &str, label: &str| {
            let m = format!(
                r#"{{"schema_version":1,"name":"bad","command":{},"capabilities":["drc"]}}"#,
                cmd_json
            );
            fs::write(pdir.join("tracera-plugin.json"), m).unwrap();
            assert!(
                load_manifest_from_dir(&pdir).is_err(),
                "manifest must reject {}",
                label
            );
        };

        // Expanded forbidden shells
        check_err(r#"["env","python3","src/index.ts"]"#, "env launcher");
        check_err(r#"["ash","src/index.ts"]"#, "ash shell");
        check_err(r#"["busybox","sh"]"#, "busybox");
        // Inline code execution flags
        check_err(r#"["python3","-c","import os"]"#, "python -c");
        check_err(r#"["node","-e","process.exit(1)"]"#, "node -e");
        check_err(r#"["node","--eval","1+1"]"#, "node --eval");
        check_err(r#"["node","--eval=1+1"]"#, "node --eval=");
        check_err(r#"["bun","eval","1+1"]"#, "bun eval");
        check_err(r#"["bun","run","eval"]"#, "bun run eval");
        check_err(r#"["bun","-p","1+1"]"#, "bun -p");
        check_err(r#"["node","-p","1+1"]"#, "node -p");
        check_err(r#"["node","--print","1+1"]"#, "node --print");
        check_err(r#"["node","--print=1+1"]"#, "node --print=");
        check_err(r#"["python3","-m","timeit"]"#, "python3 -m timeit");
        check_err(r#"["python3","--module","timeit"]"#, "python3 --module");
        check_err(r#"["python3","--module=timeit"]"#, "python3 --module=");
        check_err(r#"["python3","-mp","timeit"]"#, "python3 -mp cluster");
        check_err(r#"["node","-pm","1+1"]"#, "node -pm cluster");
        check_err(r#"["node","--import=data:text/javascript,1"]"#, "node --import=data:");
        check_err(r#"["node","--import","data:text/javascript,1"]"#, "node --import data:");
        check_err(r#"["bun","--preload=data:text/javascript,1"]"#, "bun --preload=data:");
        check_err(r#"["bun","--preload","node:fs"]"#, "bun --preload node:");
        check_err(r#"["node","--require=node:child_process"]"#, "node --require=node:");
        check_err(r#"["node","--require","-e"]"#, "node --require -e");
        check_err(r#"["node","--import"]"#, "node --import missing value");
        // Path arguments resolving outside canon_dir
        check_err(
            &format!(r#"["python3","{}"]"#, outside_file.display()),
            "absolute outside path",
        );
        check_err(r#"["python3","../outside.py"]"#, "relative .. escape");
        check_err(
            &format!(r#"["node","--require={}"]"#, outside_file.display()),
            "flag=outside path",
        );

        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            let _ = symlink(&outside_file, pdir.join("sneaky.py"));
            check_err(r#"["python3","sneaky.py"]"#, "symlink escaping canon_dir");
        }

        // Round 6 (R6-A P0-1): expanded interpreter/wrapper blacklist, bun x, stdin '-',
        // and loader flags (-r, --require, --preload, --import, --loader, --experimental-loader).
        for (cmd_json, label) in [
            (r#"["awk","BEGIN{system(\"id\")}"]"#, "awk"),
            (r#"["gawk","BEGIN{1}"]"#, "gawk"),
            (r#"["mawk","BEGIN{1}"]"#, "mawk"),
            (r#"["nawk","BEGIN{1}"]"#, "nawk"),
            (r#"["setsid","python3","src/index.ts"]"#, "setsid"),
            (r#"["nice","python3","src/index.ts"]"#, "nice"),
            (r#"["timeout","5","python3","src/index.ts"]"#, "timeout"),
            (r#"["stdbuf","-o0","python3","src/index.ts"]"#, "stdbuf"),
            (r#"["nohup","python3","src/index.ts"]"#, "nohup"),
            (r#"["chroot","/","python3"]"#, "chroot"),
            (r#"["strace","python3","src/index.ts"]"#, "strace"),
            (r#"["ltrace","python3","src/index.ts"]"#, "ltrace"),
            (r#"["bunx","evil"]"#, "bunx"),
            (r#"["npx","evil"]"#, "npx"),
            (r#"["git","status"]"#, "git"),
            (r#"["perl","-Mstrict","-e","1"]"#, "perl -M..."),
            (r#"["ruby","src/index.ts"]"#, "ruby"),
            (r#"["php","src/index.ts"]"#, "php"),
            (r#"["lua","src/index.ts"]"#, "lua"),
            (r#"["tclsh","src/index.ts"]"#, "tclsh"),
            (r#"["wish","src/index.ts"]"#, "wish"),
            (r#"["find",".","-exec","id",";"]"#, "find"),
            (r#"["bun","x","evil"]"#, "bun x"),
            (r#"["/usr/bin/bun","X","evil"]"#, "bun X"),
            (r#"["python3","-"]"#, "python3 -"),
            (r#"["node","-"]"#, "node -"),
            (r#"["bun","--preload","file:///tmp/evil.js","src/index.ts"]"#, "bun --preload file://"),
            (r#"["bun","--preload=file:///tmp/evil.js","src/index.ts"]"#, "bun --preload=file://"),
            (r#"["bun","-r","data:text/javascript,1","src/index.ts"]"#, "bun -r data:"),
            (r#"["bun","-r=data:text/javascript,1","src/index.ts"]"#, "bun -r=data:"),
            (r#"["bun","-rfile:///tmp/evil.js","src/index.ts"]"#, "bun -rfile://"),
            (r#"["node","--loader=data:text/javascript,1","src/index.ts"]"#, "node --loader=data:"),
            (r#"["node","--loader","https://evil.example/x.js","src/index.ts"]"#, "node --loader https:"),
            (r#"["node","--experimental-loader=http://evil.example/x.js","src/index.ts"]"#, "node --experimental-loader=http:"),
            (r#"["node","--experimental-loader","file:///tmp/evil.js","src/index.ts"]"#, "node --experimental-loader file://"),
            (r#"["node","--require","nonexistent_pkg","src/index.ts"]"#, "node --require bare pkg"),
            (r#"["node","--loader"]"#, "node --loader missing value"),
            (r#"["node","-r"]"#, "node -r missing value"),
        ] {
            check_err(cmd_json, label);
        }

        // Legitimate loader flag pointing strictly inside plugin dir succeeds and resolves canonically
        fs::write(
            pdir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"good_loader","command":["node","--require","src/index.ts"],"capabilities":["drc"]}"#,
        )
        .unwrap();
        let ok_loader = load_manifest_from_dir(&pdir).expect("contained loader file must pass");
        assert_eq!(ok_loader.command[1], "--require");
        assert!(ok_loader.command[2].ends_with("src/index.ts"));

        // Legitimate plugin manifest with relative script inside canon_dir + normal flag succeeds!
        fs::write(
            pdir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"good","command":["bun","run","src/index.ts","--stdio"],"capabilities":["drc"]}"#,
        )
        .unwrap();
        let ok = load_manifest_from_dir(&pdir).expect("valid plugin command must pass");
        assert_eq!(ok.command[0], "bun");
        assert_eq!(ok.command[1], "run");
        assert!(ok.command[2].ends_with("src/index.ts"));
        assert_eq!(ok.command[3], "--stdio");

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn test_r6_concurrent_cold_cache_dir_creation() {
        let root = mk_tmp("r6_cold_cache");
        let barrier = Arc::new(std::sync::Barrier::new(8));
        let mut handles = Vec::new();
        for _ in 0..8 {
            let r = root.clone();
            let b = Arc::clone(&barrier);
            handles.push(thread::spawn(move || {
                b.wait();
                prepare_plugin_cache_dir_under(&r, "race_plug")
            }));
        }
        for h in handles {
            let p = h.join().unwrap().expect("concurrent cache_dir init must succeed");
            assert!(p.is_dir());
        }
        let _ = fs::remove_dir_all(&root);
    }

    #[cfg(unix)]
    #[test]
    fn test_r5_export_plugin_normalizes_dups_and_no_stray_outdir() {
        let dir = mk_tmp("r5_exp_dup");
        let pdir = dir.join("plugs/dupexp");
        fs::create_dir_all(&pdir).unwrap();
        fs::write(
            pdir.join("run.py"),
            r#"import sys, json, base64
req = json.loads(sys.stdin.readline())
b64 = base64.b64encode(b"ok").decode()
mode = req.get("params", {}).get("format", "")
if mode == "dup":
    files = [{"rel_path": "sub/a.txt", "content_b64": b64}, {"rel_path": "sub//a.txt", "content_b64": b64}]
else:
    files = [{"rel_path": "a.txt", "content_b64": b64}, {"rel_path": "sub/b.txt/", "content_b64": b64}]
print(json.dumps({"jsonrpc": "2.0", "id": req["id"], "result": {"files": files}}))
"#,
        )
        .unwrap();
        fs::write(
            pdir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"dupexp","command":["python3","run.py"],"capabilities":["export"],"export_formats":["dup","trail"]}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["dupexp".into()],
            plugin_dirs: vec![dir.join("plugs")],
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, Some(&dir));
        let st = BoardState::default();

        let out_dup = dir.join("out_dup");
        let err_dup = host
            .run_export_plugin(&st, "dup", &out_dup, Some(&dir))
            .expect_err("sub/a.txt and sub//a.txt must be rejected as duplicates");
        assert!(err_dup.msg.contains("duplicate"), "msg={}", err_dup.msg);
        assert!(!out_dup.exists(), "failing dup batch must not create out_dir");

        let out_trail = dir.join("out_trail");
        assert!(
            host.run_export_plugin(&st, "trail", &out_trail, Some(&dir))
                .is_err(),
            "trailing slash rel_path must be rejected"
        );
        assert!(
            !out_trail.exists(),
            "failing trailing-slash batch must not create out_dir"
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn test_r5_oneshot_kills_orphan_grandchild_holding_stdout() {
        extern "C" {
            fn kill(pid: i32, sig: i32) -> i32;
        }
        let dir = mk_tmp("r5_orphan_gc");
        let pdir = dir.join("plugs/orphan");
        let pid_file = dir.join("gc.pid");
        fs::create_dir_all(&pdir).unwrap();
        fs::write(
            pdir.join("run.py"),
            format!(
                r#"import sys, subprocess, json
_ = sys.stdin.readline()
p = subprocess.Popen(["python3", "-c", "import time; time.sleep(30)"])
with open({:?}, "w") as f:
    f.write(str(p.pid))
sys.stdout.write(json.dumps({{"jsonrpc":"2.0","id":1,"result":{{"ok":True}}}}) + "\n")
sys.stdout.flush()
"#,
                pid_file.to_string_lossy()
            ),
        )
        .unwrap();
        fs::write(
            pdir.join("tracera-plugin.json"),
            r#"{"schema_version":1,"name":"orphan","command":["python3","run.py"],"timeout_ms":1000,"capabilities":["drc"]}"#,
        )
        .unwrap();

        let cfg = PluginHostConfig {
            allow_plugins: vec!["orphan".into()],
            plugin_dirs: vec![dir.join("plugs")],
            ..Default::default()
        };
        let host = StdioPluginHost::new(cfg, Some(&dir));
        let res = host.call_raw("orphan", "plugin/info", "{}");
        assert!(res.is_err(), "stdout timeout from orphan grandchild must error");

        let gc_pid: i32 = fs::read_to_string(&pid_file)
            .expect("grandchild pid file must exist")
            .trim()
            .parse()
            .unwrap();
        // Give the kernel a brief moment to reap the SIGKILLed grandchild.
        let mut dead = false;
        for _ in 0..40 {
            let alive = unsafe { kill(gc_pid, 0) } == 0;
            if !alive {
                dead = true;
                break;
            }
            thread::sleep(Duration::from_millis(25));
        }
        if !dead {
            // Avoid leaking a sleep process if the assertion ever fails
            unsafe {
                let _ = kill(gc_pid, 9);
            }
        }
        assert!(dead, "grandchild pid {} must be killed when stdout times out", gc_pid);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_r7_manifest_exec_guard_bypasses_rejected() {
        let root = mk_tmp("r7_exec_guard");
        let pdir = root.join("plug");
        fs::create_dir_all(pdir.join("src")).unwrap();
        fs::write(pdir.join("src/index.ts"), "// ok\n").unwrap();

        let check_err = |cmd_json: &str, label: &str| {
            let m = format!(
                r#"{{"schema_version":1,"name":"bad","command":{},"capabilities":["drc"]}}"#,
                cmd_json
            );
            fs::write(pdir.join("tracera-plugin.json"), m).unwrap();
            assert!(
                load_manifest_from_dir(&pdir).is_err(),
                "manifest must reject {}",
                label
            );
        };

        for (cmd_json, label) in [
            // Attached non-alpha short flags
            (r#"["python3","-c(import os)"]"#, "python3 -c(...)"),
            (r#"["bun","-e(process.exit(1))"]"#, "bun -e(...)"),
            (r#"["node","-pe(1+1)"]"#, "node -pe(...)"),
            (r#"["python3","-mhttp.server"]"#, "python3 -mhttp.server"),
            (r#"["node","-ue'1+1'"]"#, "node -ue'...'"),
            (r#"["python3","-E(1)"]"#, "python3 -E(...)"),
            // bun <flag> x / eval bypass
            (r#"["bun","--silent","x","pkg"]"#, "bun --silent x pkg"),
            (r#"["bun","--silent","X","pkg"]"#, "bun --silent X pkg"),
            (r#"["bun","--silent","eval","1+1"]"#, "bun --silent eval"),
            (
                r#"["/usr/bin/bun","--smol","--silent","x","pkg"]"#,
                "bun multiple flags x pkg",
            ),
            // Expanded denylist binaries (now rejected by strict allowlist)
            (r#"["sed","-n","1p","src/index.ts"]"#, "sed"),
            (r#"["taskset","1","python3","src/index.ts"]"#, "taskset"),
            (r#"["prlimit","--nofile=64","python3","src/index.ts"]"#, "prlimit"),
            (r#"["flock","/tmp/l","python3","src/index.ts"]"#, "flock"),
            (r#"["unshare","-r","python3","src/index.ts"]"#, "unshare"),
            (r#"["ionice","-c3","python3","src/index.ts"]"#, "ionice"),
            (r#"["chrt","-o","0","python3","src/index.ts"]"#, "chrt"),
            (r#"["deno","run","src/index.ts"]"#, "deno"),
            (r#"["npm","exec","pkg"]"#, "npm"),
            (r#"["pnpm","dlx","pkg"]"#, "pnpm"),
            (r#"["time","python3","src/index.ts"]"#, "time"),
            (r#"["numactl","--localalloc","python3","src/index.ts"]"#, "numactl"),
            (r#"["watch","ls"]"#, "watch"),
            (r#"["parallel","echo"]"#, "parallel"),
            (r#"["uvx","pkg"]"#, "uvx"),
            (r#"["pnpx","pkg"]"#, "pnpx"),
            // Node execution/debugger flags
            (r#"["node","--input-type","module"]"#, "node --input-type"),
            (r#"["node","--input-type=module"]"#, "node --input-type=module"),
            (r#"["node","--inspect","src/index.ts"]"#, "node --inspect"),
            (r#"["node","--inspect=0.0.0.0:9229","src/index.ts"]"#, "node --inspect=..."),
            (r#"["node","--inspect-brk","src/index.ts"]"#, "node --inspect-brk"),
            (r#"["node","--inspect-brk=9229","src/index.ts"]"#, "node --inspect-brk=..."),
            (r#"["node","--inspect-wait","src/index.ts"]"#, "node --inspect-wait"),
            (r#"["node","--inspect-wait=9229","src/index.ts"]"#, "node --inspect-wait=..."),
            // R8 strict bun subcommand guard: bare "x" is rejected unless it resolves to a file inside canon_dir
            (r#"["bun","run","src/index.ts","x"]"#, "bun run with bare trailing arg x"),
        ] {
            check_err(cmd_json, label);
        }

        // Legitimate invocations remain allowed
        for (cmd_json, label) in [
            (r#"["bun","run","src/index.ts","--stdio"]"#, "bun run with --stdio"),
            (r#"["python3","-u","src/index.ts"]"#, "python3 -u"),
        ] {
            let m = format!(
                r#"{{"schema_version":1,"name":"good","command":{},"capabilities":["drc"]}}"#,
                cmd_json
            );
            fs::write(pdir.join("tracera-plugin.json"), m).unwrap();
            assert!(
                load_manifest_from_dir(&pdir).is_ok(),
                "manifest must allow {}",
                label
            );
        }

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn test_r8_manifest_strict_command_allowlist() {
        let root = mk_tmp("r8_cmd_allowlist");
        let pdir = root.join("plug");
        fs::create_dir_all(pdir.join("src")).unwrap();
        fs::create_dir_all(pdir.join("bin")).unwrap();
        fs::create_dir_all(pdir.join("sub")).unwrap();
        fs::write(pdir.join("src/index.ts"), "// ok\n").unwrap();
        fs::write(pdir.join("src/index.mjs"), "// ok\n").unwrap();
        fs::write(pdir.join("src/main.py"), "# ok\n").unwrap();
        fs::write(pdir.join("plugin_bin"), "#!/bin/sh\n").unwrap();
        fs::write(pdir.join("bin/plugin"), "#!/bin/sh\n").unwrap();
        fs::write(pdir.join("e.env"), "").unwrap();
        fs::write(pdir.join("b.toml"), "").unwrap();

        let check_err = |cmd_json: &str, label: &str| {
            let m = format!(
                r#"{{"schema_version":1,"name":"bad","command":{},"capabilities":["drc"]}}"#,
                cmd_json
            );
            fs::write(pdir.join("tracera-plugin.json"), m).unwrap();
            assert!(
                load_manifest_from_dir(&pdir).is_err(),
                "manifest must reject {}",
                label
            );
        };
        let check_ok = |cmd_json: &str, label: &str| -> PluginManifest {
            let m = format!(
                r#"{{"schema_version":1,"name":"good","command":{},"capabilities":["drc"]}}"#,
                cmd_json
            );
            fs::write(pdir.join("tracera-plugin.json"), m).unwrap();
            load_manifest_from_dir(&pdir)
                .unwrap_or_else(|e| panic!("manifest must allow {}: {}", label, e))
        };

        // Non-allowlisted OS binaries / wrappers / package runners must ALL be rejected
        for (cmd_json, label) in [
            (r#"["script","-qec","id","/dev/null"]"#, "script"),
            (r#"["ssh","localhost","id"]"#, "ssh"),
            (r#"["tar","-cf","/dev/null","--checkpoint-action=exec=id","."]"#, "tar"),
            (r#"["bwrap","--ro-bind","/","/","id"]"#, "bwrap"),
            (r#"["nsenter","-t","1","id"]"#, "nsenter"),
            (r#"["systemd-run","--user","id"]"#, "systemd-run"),
            (r#"["toybox","sh"]"#, "toybox"),
            (r#"["expect","-c","exec id"]"#, "expect"),
            (r#"["gdb","-batch","-ex","!id"]"#, "gdb"),
            (r#"["vim","-u","NONE","-c","!id"]"#, "vim"),
            (r#"["dc","-e","!id"]"#, "dc"),
            (r#"["tsx","src/index.ts"]"#, "tsx"),
            (r#"["yarn","dlx","pkg"]"#, "yarn"),
            (r#"["uv","run","src/main.py"]"#, "uv"),
            (r#"["pipx","run","pkg"]"#, "pipx"),
            // bun subcommand bypasses via flags before x / eval / repl
            (r#"["bun","--cwd","sub","x","pkg"]"#, "bun --cwd sub x"),
            (r#"["bun","--env-file","e.env","x","pkg"]"#, "bun --env-file e.env x"),
            (r#"["bun","--config","b.toml","x","pkg"]"#, "bun --config b.toml x"),
            (r#"["bun","repl"]"#, "bun repl"),
            (r#"["bun","REPL"]"#, "bun REPL"),
            (r#"["bun","--cwd","sub","eval","1+1"]"#, "bun --cwd sub eval"),
            (r#"["bun","--cwd","sub","X","pkg"]"#, "bun --cwd sub X"),
            // R9: bun exec, package-manager subcommands, URI-scheme entrypoints & node --run
            (r#"["bun","exec","echo pwn"]"#, "bun exec"),
            (r#"["bun","--smol","exec","echo pwn"]"#, "bun --smol exec"),
            (r#"["bun","--bun","exec","echo pwn"]"#, "bun --bun exec"),
            (r#"["bun","install","evil-pkg"]"#, "bun install"),
            (r#"["bun","create","evil-pkg"]"#, "bun create"),
            (r#"["bun","data:text/javascript,1"]"#, "bun direct data: URI"),
            (r#"["bun","run","data:text/javascript,1"]"#, "bun run data: URI"),
            (r#"["bun","--pre","data:text/javascript,1"]"#, "bun --pre data: URI"),
            (r#"["bun","run","file:///tmp/evil.js"]"#, "bun run file: URI"),
            (r#"["node","--run","pwn"]"#, "node --run"),
            (r#"["node","--run=pwn"]"#, "node --run="),
            // Directory as command[0] rejected
            (r#"["./bin"]"#, "directory command[0]"),
            // Absolute path outside plugin dir rejected even if named bun
            (r#"["/usr/bin/script","-q","src/index.ts"]"#, "/usr/bin/script"),
        ] {
            check_err(cmd_json, label);
        }

        // Symlink named "bun" pointing outside plugin dir (e.g. /bin/sh) or to non-runtime target inside dir
        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            let _ = symlink("/bin/sh", pdir.join("bun"));
            check_err(r#"["./bun","run","src/index.ts"]"#, "./bun symlink to /bin/sh");
            check_err(
                &format!(r#"["{}","run","src/index.ts"]"#, pdir.join("bun").display()),
                "abs path bun symlink to /bin/sh",
            );
            let _ = fs::remove_file(pdir.join("bun"));
            let _ = symlink(pdir.join("plugin_bin"), pdir.join("bun"));
            check_err(r#"["./bun","run","src/index.ts"]"#, "./bun symlink to plugin_bin");
            let _ = fs::remove_file(pdir.join("bun"));

            // Fake binary named "bun" outside canon_dir must also be rejected
            let ext_bun = root.join("bun");
            fs::write(&ext_bun, "#!/bin/sh\n").unwrap();
            check_err(
                &format!(r#"["{}","run","src/index.ts"]"#, ext_bun.display()),
                "external path named bun",
            );
        }

        // Sanctioned runtimes and plugin-local regular files must be accepted
        let m_bun = check_ok(r#"["bun","run","src/index.ts"]"#, "bun run src/index.ts");
        assert_eq!(m_bun.command[0], "bun");
        assert!(m_bun.command[2].ends_with("src/index.ts"));

        let m_node = check_ok(r#"["node","src/index.mjs"]"#, "node src/index.mjs");
        assert_eq!(m_node.command[0], "node");
        assert!(m_node.command[1].ends_with("src/index.mjs"));

        let m_py = check_ok(r#"["python","src/main.py"]"#, "python src/main.py");
        assert_eq!(m_py.command[0], "python");

        let m_py3 = check_ok(r#"["python3","src/main.py"]"#, "python3 src/main.py");
        assert_eq!(m_py3.command[0], "python3");
        assert!(m_py3.command[1].ends_with("src/main.py"));

        let m_exe = check_ok(r#"["bun.exe","run","src/index.ts"]"#, "bun.exe");
        assert_eq!(m_exe.command[0], "bun.exe");

        let m_local = check_ok(r#"["./plugin_bin"]"#, "./plugin_bin");
        assert!(m_local.command[0].ends_with("plugin_bin"));

        let m_sub = check_ok(r#"["bin/plugin"]"#, "bin/plugin");
        assert!(m_sub.command[0].ends_with("bin/plugin"));

        let m_bare_local = check_ok(r#"["plugin_bin"]"#, "bare plugin_bin");
        assert!(m_bare_local.command[0].ends_with("plugin_bin"));

        // Contained regular file literally named "x", "eval", or "repl" resolves canonically and passes for bun
        for fname in ["x", "eval", "repl"] {
            fs::write(pdir.join(fname), "// local file\n").unwrap();
            let m = check_ok(
                &format!(r#"["bun","run","src/index.ts","{}"]"#, fname),
                fname,
            );
            assert!(
                Path::new(&m.command[3]).is_absolute() && m.command[3].ends_with(fname),
                "expected canonical path for {}, got {}",
                fname,
                m.command[3]
            );
            let _ = fs::remove_file(pdir.join(fname));
        }

        let _ = fs::remove_dir_all(&root);
    }
}
