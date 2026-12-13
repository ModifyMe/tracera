//! Hardened Tier-1 module loader and Tier-2 out-of-process JSON-RPC 2.0 stdio plugin host (`v2.0`).

use std::fs;
use std::io::{Read, Write};
use std::path::{Component as PathComp, Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::mpsc;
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
    has_git_component, read_bounded_utf8_file, resolve_plugin_export_path, write_atomic,
};

pub const MAX_MANIFEST_BYTES: usize = 64 * 1024;
pub const MAX_MODULE_BYTES: usize = 512 * 1024;
pub const MAX_PLUGIN_STDOUT_BYTES: usize = 4 * 1024 * 1024;
pub const MAX_PLUGIN_STDERR_BYTES: usize = 64 * 1024;
pub const MAX_PLUGIN_EXPORT_FILES: usize = 16;
pub const MAX_PLUGIN_DECODED_BYTES: usize = 4 * 1024 * 1024;
pub const MAX_VIOLATIONS_PER_PLUGIN: usize = 256;
pub const MAX_TRC_DELTA_BYTES: usize = 256 * 1024;

const FORBIDDEN_SHELLS: &[&str] = &[
    "sh",
    "bash",
    "zsh",
    "dash",
    "cmd",
    "cmd.exe",
    "powershell",
    "powershell.exe",
    "pwsh",
    "pwsh.exe",
];

/// Configuration for Tier-1 module directories and Tier-2 external stdio plugins.
/// Default-deny: `allow_plugins` is empty and `trust_workspace_plugins` / `allow_plugin_net` are `false`.
#[derive(Clone, Default)]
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
fn extract_str_list(obj: &Json, key: &str, max_items: usize) -> Result<Vec<String>, CoreError> {
    let Some(v) = obj.get(key) else {
        return Ok(Vec::new());
    };
    if matches!(v, Json::Null) {
        return Ok(Vec::new());
    }
    let arr = v
        .as_arr()
        .ok_or_else(|| CoreError::new(format!("manifest '{}' must be an array", key)))?;
    if arr.len() > max_items {
        return Err(CoreError::new(format!(
            "manifest '{}' exceeds {} items",
            key, max_items
        )));
    }
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let s = item
            .as_str()
            .ok_or_else(|| CoreError::new(format!("manifest '{}' entries must be strings", key)))?;
        if s.len() > 128 || s.bytes().any(|b| b < 0x20) {
            return Err(CoreError::new(format!(
                "manifest '{}' entry invalid or too long",
                key
            )));
        }
        out.push(s.to_string());
    }
    Ok(out)
}

#[inline(never)]
fn is_forbidden_shell_cmd(cmd0: &str) -> bool {
    let base = cmd0.rsplit(['/', '\\']).next().unwrap_or(cmd0);
    FORBIDDEN_SHELLS
        .iter()
        .any(|s| base.eq_ignore_ascii_case(s))
}

#[inline(never)]
pub fn load_manifest_from_dir(dir: &Path) -> Result<PluginManifest, CoreError> {
    let canon_dir = fs::canonicalize(dir)
        .map_err(|e| CoreError::new(format!("cannot open plugin dir '{}': {}", dir.display(), e)))?;
    if !canon_dir.is_dir() || has_git_component(&canon_dir) {
        return Err(CoreError::new("invalid plugin directory"));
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
        .map_err(|e| CoreError::new(format!("missing tracera-plugin.json: {}", e)))?;
    let canon_mp = fs::canonicalize(raw_mp)
        .map_err(|e| CoreError::new(format!("cannot resolve tracera-plugin.json: {}", e)))?;
    if !canon_mp.starts_with(allowed_parent) || has_git_component(&canon_mp) {
        return Err(CoreError::new(
            "tracera-plugin.json escapes plugin directory or touches .git",
        ));
    }
    let canon_dir = canon_mp
        .parent()
        .ok_or_else(|| CoreError::new("invalid manifest parent"))?
        .to_path_buf();
    let src = read_bounded_utf8_file(&canon_mp, MAX_MANIFEST_BYTES)?;
    let doc = parse_json_with_limit(&src, MAX_MANIFEST_BYTES)?;
    if doc.as_obj().is_none() {
        return Err(CoreError::new("tracera-plugin.json must be a JSON object"));
    }

    if doc.get("schema_version").and_then(Json::as_i64) != Some(1) {
        return Err(CoreError::new("manifest requires schema_version == 1"));
    }
    let name = doc
        .get("name")
        .and_then(Json::as_str)
        .ok_or_else(|| CoreError::new("manifest missing 'name'"))?;
    if !is_valid_plugin_name(name) {
        return Err(CoreError::new(format!("invalid plugin name '{}'", name)));
    }
    if let Some(proto) = doc.get("protocol").and_then(Json::as_str) {
        if proto != "jsonrpc-2.0-stdio" {
            return Err(CoreError::new(format!(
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
        .ok_or_else(|| CoreError::new("manifest missing 'command' array"))?;
    if cmd_arr.is_empty() || cmd_arr.len() > 16 {
        return Err(CoreError::new("manifest 'command' must have 1..=16 args"));
    }
    let mut command = Vec::with_capacity(cmd_arr.len());
    for (idx, item) in cmd_arr.iter().enumerate() {
        let s = item
            .as_str()
            .ok_or_else(|| CoreError::new("manifest 'command' entries must be strings"))?;
        if s.is_empty() || s.len() > 1024 || s.contains('\0') {
            return Err(CoreError::new("invalid manifest command argument"));
        }
        if idx == 0 {
            if is_forbidden_shell_cmd(s) {
                return Err(CoreError::new(format!(
                    "manifest command[0] '{}' shell interpreter refused",
                    s
                )));
            }
            if s.contains('/') || s.contains('\\') || s.starts_with('.') {
                let cand = canon_dir.join(s);
                let canon_cmd = fs::canonicalize(&cand).map_err(|e| {
                    CoreError::new(format!("cannot resolve plugin command '{}': {}", s, e))
                })?;
                if !canon_cmd.starts_with(&canon_dir) || has_git_component(&canon_cmd) {
                    return Err(CoreError::new(
                        "manifest command[0] escapes plugin directory",
                    ));
                }
                let meta = fs::metadata(&canon_cmd)
                    .map_err(|e| CoreError::new(format!("cannot stat command[0]: {}", e)))?;
                if !meta.is_file() {
                    return Err(CoreError::new("manifest command[0] must be a regular file"));
                }
                command.push(canon_cmd.to_string_lossy().into_owned());
            } else {
                command.push(s.to_string());
            }
        } else {
            // Resolve manifest-local script paths (e.g. "src/index.ts") strictly inside canon_dir
            // so plugins run cleanly with current_dir set to an isolated cache directory.
            if !s.starts_with('-') && !Path::new(s).is_absolute() {
                let cand = canon_dir.join(s);
                if let Ok(canon_arg) = fs::canonicalize(&cand) {
                    if canon_arg.starts_with(&canon_dir)
                        && !has_git_component(&canon_arg)
                        && canon_arg.is_file()
                    {
                        command.push(canon_arg.to_string_lossy().into_owned());
                        continue;
                    }
                }
            }
            command.push(s.to_string());
        }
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
        net_permission,
        offline_cache,
        manifest_dir: canon_dir,
        manifest_path: canon_mp,
    })
}

/// Zero-RCE static plugin discovery: reads ONLY static `tracera-plugin.json` manifests
/// (never spawns subprocesses). Deduplicates deterministically by `name` (trusted dirs first).
#[inline(never)]
pub fn discover_plugins(
    cfg: &PluginHostConfig,
    workspace_root: Option<&Path>,
) -> Vec<PluginManifest> {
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

/// Hardened one-shot stdio JSON-RPC 2.0 plugin host.
pub struct StdioPluginHost {
    config: PluginHostConfig,
    plugins: Vec<PluginManifest>,
    cache_root: PathBuf,
}

impl StdioPluginHost {
    #[inline(never)]
    pub fn new(config: PluginHostConfig, workspace_root: Option<&Path>) -> Self {
        let plugins = discover_plugins(&config, workspace_root);
        let cache_root = std::env::temp_dir().join("tracera_plugin_cache");
        Self {
            config,
            plugins,
            cache_root,
        }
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
            .ok_or_else(|| CoreError::new(format!("plugin '{}' not found", name)))?;
        if !self.is_allowed(name) {
            return Err(CoreError::new(format!(
                "plugin '{}' is not enabled (pass --allow-plugins {})",
                name, name
            )));
        }
        Ok(m)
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

        let mut req_line = String::with_capacity(params_json_str.len() + 64);
        req_line.push_str("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":");
        write_json_str(method, &mut req_line);
        req_line.push_str(",\"params\":");
        let trimmed_p = params_json_str.trim();
        req_line.push_str(if trimmed_p.is_empty() { "{}" } else { trimmed_p });
        req_line.push_str("}\n");

        let cache_dir = self.cache_root.join(pname);
        let _ = fs::create_dir_all(&cache_dir);

        let mut cmd = Command::new(&plugin.command[0]);
        cmd.args(&plugin.command[1..]);
        cmd.current_dir(&cache_dir);
        cmd.env_clear();
        for key in ["PATH", "TMPDIR", "TEMP", "TMP"] {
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
        cmd.env("TRACERA_CACHE_DIR", &cache_dir);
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

        let mut child = cmd
            .spawn()
            .map_err(|e| err_plug(pname, &format!("spawn failed: {}", e)))?;

        let mut stdin = child
            .stdin
            .take()
            .ok_or_else(|| err_plug(pname, "stdin unavailable"))?;
        let stdout = child
            .stdout
            .take()
            .ok_or_else(|| err_plug(pname, "stdout unavailable"))?;
        let stderr = child
            .stderr
            .take()
            .ok_or_else(|| err_plug(pname, "stderr unavailable"))?;

        // Thread 1: write single-line NDJSON and drop stdin -> EOF
        let req_bytes = req_line.into_bytes();
        let _stdin_thr = thread::spawn(move || {
            let _ = stdin.write_all(&req_bytes);
            let _ = stdin.flush();
            drop(stdin);
        });

        // Thread 2: bounded stdout reader (4 MiB + 1) sharing Vec<u8> channel type with stderr
        let (out_tx, out_rx) = mpsc::sync_channel::<Vec<u8>>(1);
        let _stdout_thr = thread::spawn(move || {
            let mut buf = Vec::new();
            if stdout
                .take((MAX_PLUGIN_STDOUT_BYTES + 1) as u64)
                .read_to_end(&mut buf)
                .is_ok()
            {
                let _ = out_tx.send(buf);
            }
        });

        // Thread 3: draining stderr reader (keeps first 64 KiB, drains excess to prevent pipe deadlock)
        let (err_tx, err_rx) = mpsc::sync_channel::<Vec<u8>>(1);
        let _stderr_thr = thread::spawn(move || {
            let mut reader = stderr;
            let mut kept = Vec::new();
            let mut chunk = [0u8; 4096];
            while let Ok(n) = reader.read(&mut chunk) {
                if n == 0 {
                    break;
                }
                if kept.len() < MAX_PLUGIN_STDERR_BYTES {
                    let take = (MAX_PLUGIN_STDERR_BYTES - kept.len()).min(n);
                    kept.extend_from_slice(&chunk[..take]);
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
                        let _ = child.kill();
                        let _ = child.wait();
                        return Err(err_plug(pname, "timed out"));
                    }
                    thread::sleep(Duration::from_millis(backoff_ms));
                    backoff_ms = (backoff_ms * 2).min(10);
                }
                Err(_) => {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(err_plug(pname, "wait error"));
                }
            }
        };

        let out_bytes = out_rx
            .recv_timeout(Duration::from_millis(500))
            .map_err(|_| err_plug(pname, "stdout read error"))?;
        let err_bytes = err_rx
            .recv_timeout(Duration::from_millis(200))
            .unwrap_or_default();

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
            return Err(err_plug(pname, "response exceeds 4 MiB limit"));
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
        let resp = parse_json_with_limit(line, MAX_PLUGIN_STDOUT_BYTES)?;
        if resp.get("jsonrpc").and_then(Json::as_str) != Some("2.0") {
            return Err(err_plug(pname, "invalid jsonrpc version"));
        }
        if resp.get("id") != Some(&Json::Int(1)) {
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
            return Err(err_plug(pname, &sanitize_snippet(msg, 256)));
        }
        Ok(resp.get("result").cloned().unwrap_or(Json::Null))
    }

    #[inline(never)]
    pub fn call_raw(
        &self,
        plugin_name: &str,
        method: &str,
        params_json_str: &str,
    ) -> Result<Json, CoreError> {
        let m = self.find_enabled(plugin_name)?;
        self.invoke_manifest(m, method, params_json_str)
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
                CoreError::new(format!(
                    "no enabled part plugin handles '{}' (use --plugin-dir & --allow-plugins)",
                    uri
                ))
            })?;

        let mut merged = match params.as_obj() {
            Some(m) => m.clone(),
            None => std::collections::BTreeMap::new(),
        };
        merged.insert("uri".to_string(), Json::Str(uri.to_string()));
        let params_raw = Json::Obj(merged).to_json_line();

        let res = self.invoke_manifest(plugin, "part/resolve", &params_raw)?;
        let spec_val = res.get("component").unwrap_or(&res);
        let mut comp = component_from_spec_json(spec_val)?;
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
                    CoreError::new(format!(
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
                CoreError::new(format!(
                    "no enabled export plugin supports format '{}' (use --plugin-dir & --allow-plugins)",
                    format
                ))
            })?;

        let ir = board_to_ir_json_string(state, true);
        let mut params_raw = String::with_capacity(ir.len() + format.len() + 48);
        params_raw.push_str("{\"board\":");
        params_raw.push_str(&ir);
        params_raw.push_str(",\"format\":");
        write_json_str(format, &mut params_raw);
        params_raw.push_str(",\"options\":{}}");

        let res = self.invoke_manifest(plugin, "export/generate", &params_raw)?;
        let files = res
            .get("files")
            .and_then(Json::as_arr)
            .ok_or_else(|| {
                CoreError::new(format!(
                    "plugin '{}' export/generate missing 'files' array",
                    plugin.name
                ))
            })?;
        if files.is_empty() || files.len() > MAX_PLUGIN_EXPORT_FILES {
            return Err(CoreError::new(format!(
                "plugin '{}' export file count {} must be in 1..={}",
                plugin.name,
                files.len(),
                MAX_PLUGIN_EXPORT_FILES
            )));
        }

        let mut planned: Vec<(PathBuf, Vec<u8>)> = Vec::with_capacity(files.len());
        let mut seen_lower: Vec<String> = Vec::with_capacity(files.len());
        let mut total_bytes = 0usize;

        for item in files {
            let rel_path = item
                .get("rel_path")
                .and_then(Json::as_str)
                .ok_or_else(|| CoreError::new("plugin export file missing 'rel_path'"))?;
            let lower = rel_path.to_ascii_lowercase();
            if seen_lower.iter().any(|s| s == &lower) {
                return Err(CoreError::new(format!(
                    "duplicate plugin export rel_path '{}'",
                    rel_path
                )));
            }
            seen_lower.push(lower);

            let bytes = decode_export_file_bytes(item)?;
            total_bytes = total_bytes.saturating_add(bytes.len());
            if total_bytes > MAX_PLUGIN_DECODED_BYTES {
                return Err(CoreError::new(
                    "plugin export total decoded size exceeds 4 MiB limit",
                ));
            }
            let safe_path = resolve_plugin_export_path(out_dir, rel_path, sandbox_root)?;
            planned.push((safe_path, bytes));
        }

        let mut written = Vec::with_capacity(planned.len());
        for (path, bytes) in planned {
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
                CoreError::new(format!(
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
                CoreError::new(format!(
                    "plugin '{}' transform/apply missing 'trc_delta' string",
                    plugin.name
                ))
            })?;
        if trc_delta.len() > MAX_TRC_DELTA_BYTES {
            return Err(CoreError::new("plugin trc_delta exceeds 256 KiB limit"));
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
            return Err(CoreError::new(format!(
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
                return Err(CoreError::new(format!(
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
            return Err(CoreError::new("invalid base64 data after '=' padding"));
        }
        let val = match b {
            b'A'..=b'Z' => b - b'A',
            b'a'..=b'z' => b - b'a' + 26,
            b'0'..=b'9' => b - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            _ => return Err(CoreError::new("invalid base64 character")),
        };
        buf = (buf << 6) | (val as u32);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push(((buf >> bits) & 0xFF) as u8);
        }
    }
    if bits >= 6 || (bits > 0 && (buf & ((1u32 << bits) - 1)) != 0) {
        return Err(CoreError::new("truncated or malformed base64 payload"));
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
            return Err(CoreError::new(format!("invalid use() module id '{}'", id)));
        }
        for seg in id.split('/') {
            if seg.is_empty()
                || !seg
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
            {
                return Err(CoreError::new(format!("invalid use() module id '{}'", id)));
            }
        }

        let mut roots: Vec<PathBuf> = Vec::new();
        if let Some(base) = &self.base_dir {
            roots.push(base.join(".tracera").join("modules"));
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
                    return Err(CoreError::new(format!(
                        "module '{}' escapes module directory",
                        id
                    )));
                }
                let meta = fs::metadata(&canon_file)
                    .map_err(|e| CoreError::new(format!("cannot stat module '{}': {}", id, e)))?;
                if !meta.is_file() {
                    return Err(CoreError::new(format!(
                        "module '{}' is not a regular file",
                        id
                    )));
                }
                return read_bounded_utf8_file(&canon_file, MAX_MODULE_BYTES);
            }
        }
        Err(CoreError::new(format!(
            "module '{}' not found (searched .tracera/modules, --module-dir, $TRACERA_PATH, ~/.tracera/modules)",
            id
        )))
    }

    #[inline(never)]
    fn load_import(&self, rel: &str) -> Result<String, CoreError> {
        let base = self.base_dir.as_deref().ok_or_else(|| {
            CoreError::new("import() requires a file or workspace root directory")
        })?;
        if rel.is_empty()
            || rel.len() > 255
            || rel.starts_with('/')
            || rel
                .bytes()
                .any(|b| b < 0x20 || b == b'\\' || b == b':')
        {
            return Err(CoreError::new(format!("invalid import() path '{}'", rel)));
        }
        let p = Path::new(rel);
        for comp in p.components() {
            match comp {
                PathComp::Normal(os) => {
                    if os.to_string_lossy().eq_ignore_ascii_case(".git") {
                        return Err(CoreError::new("refusing to import inside .git/"));
                    }
                }
                PathComp::CurDir => {}
                _ => {
                    return Err(CoreError::new(format!(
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
            return Err(CoreError::new(format!(
                "import() path '{}' must end with .trc",
                rel
            )));
        }
        let canon_base = fs::canonicalize(base)
            .map_err(|e| CoreError::new(format!("invalid import base dir: {}", e)))?;
        let target = canon_base.join(p);
        let canon_file = fs::canonicalize(&target)
            .map_err(|e| CoreError::new(format!("cannot open import '{}': {}", rel, e)))?;
        if !canon_file.starts_with(&canon_base) || has_git_component(&canon_file) {
            return Err(CoreError::new(format!(
                "import() path '{}' escapes base directory",
                rel
            )));
        }
        let meta = fs::metadata(&canon_file)
            .map_err(|e| CoreError::new(format!("cannot stat import '{}': {}", rel, e)))?;
        if !meta.is_file() {
            return Err(CoreError::new(format!(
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
            Err(CoreError::new(format!(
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
}
