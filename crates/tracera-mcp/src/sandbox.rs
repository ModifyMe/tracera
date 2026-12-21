//! Workspace root sandboxing, extension whitelist, bounded input reads,
//! and atomic sibling-temp file writes (§7.5).

use std::fs::{self, File, OpenOptions};
use std::io::{ErrorKind, Read, Write};
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use tracera_core::CoreError;

static TMP_SEQ: AtomicU64 = AtomicU64::new(1);

/// Maximum size for workspace `.kicad_pcb` / `.kicad_pro` / `.kicad_dru` reads (32 MiB).
pub const MAX_KICAD_INPUT_BYTES: usize = 32 * 1024 * 1024;

const ALLOWED_EXTS: &[&str] = &[
    "png", "svg", "gltf", "glb", "step", "stp", "kicad_pcb", "kicad_pro", "kicad_sch", "cir",
    "zip", "gtl", "gbl", "g1l", "g2l", "g3l", "g4l", "g5l", "g6l", "gts", "gbs", "gto", "gbo",
    "gtp", "gbp", "gko", "drl", "csv", "d356", "ipc", "dsn", "ses",
];

const PLUGIN_EXPORT_EXTS: &[&str] = &[
    "svg", "png", "html", "gltf", "glb", "step", "stp", "d356", "ipc", "dsn", "ses", "csv", "txt",
    "md", "json", "cir", "zip", "gtl", "gbl", "g1l", "g2l", "g3l", "g4l", "g5l", "g6l", "gts", "gbs", "gto", "gbo",
    "gtp", "gbp", "gko", "drl",
];

pub(crate) fn has_git_component(p: &Path) -> bool {
    p.components().any(|comp| {
        matches!(
            comp,
            Component::Normal(os) if os.to_string_lossy().eq_ignore_ascii_case(".git")
        )
    })
}

fn has_forbidden_path_chars(raw: &str, block_colon: bool) -> bool {
    raw.bytes()
        .any(|b| b < 0x20 || b == 0x7f || b == b'\\' || (block_colon && b == b':'))
        || raw.contains('\u{FF0E}')
}

/// Validate an output path against `root` (when sandboxing is enabled) and allowed extensions.
pub fn resolve_safe_output_path(
    path_str: &str,
    sandbox_root: Option<&Path>,
) -> Result<PathBuf, CoreError> {
    if path_str.is_empty() || has_forbidden_path_chars(path_str, false) {
        return Err(CoreError::from_str("empty or invalid output path"));
    }
    let p = Path::new(path_str);
    // Check extension whitelist
    let ext = p
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .ok_or_else(|| CoreError::fmt(format_args!("output path '{}' has no extension", path_str)))?;
    if !ALLOWED_EXTS.contains(&ext.as_str()) {
        return Err(CoreError::fmt(format_args!(
            "output extension '.{}' is not allowed",
            ext
        )));
    }
    // Reject `.git` components everywhere (case-insensitive for macOS/Windows)
    if has_git_component(p) {
        return Err(CoreError::from_str("refusing to write inside .git/"));
    }

    let Some(root) = sandbox_root else {
        if !p.is_absolute() && has_dot_component(p) {
            return Err(CoreError::from_str(
                "refusing to write inside dot-prefixed path",
            ));
        }
        // Even without a workspace sandbox, reject dangling symlinks and symlinks resolving into .git/
        let cwd_canon = std::env::current_dir()
            .ok()
            .and_then(|d| fs::canonicalize(d).ok());
        let mut cur = p;
        while !cur.as_os_str().is_empty() {
            if let Ok(meta) = fs::symlink_metadata(cur) {
                match fs::canonicalize(cur) {
                    Ok(canon) => {
                        if has_git_component(&canon) {
                            return Err(CoreError::from_str("refusing to write inside .git/"));
                        }
                        if !p.is_absolute() {
                            if let Some(cwd) = &cwd_canon {
                                if let Ok(rel) = canon.strip_prefix(cwd) {
                                    if has_dot_component(rel) {
                                        return Err(CoreError::from_str(
                                            "refusing to write inside dot-prefixed path",
                                        ));
                                    }
                                }
                            }
                        }
                    }
                    Err(e) if meta.file_type().is_symlink() => {
                        return Err(CoreError::fmt(format_args!(
                            "refusing dangling symlink in '{}': {}",
                            path_str, e
                        )));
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
        return Ok(p.to_path_buf());
    };

    let canon_root = fs::canonicalize(root)
        .map_err(|e| CoreError::fmt(format_args!("invalid sandbox root: {}", e)))?;

    // Reject explicit parent-dir traversals
    for comp in p.components() {
        if matches!(comp, Component::ParentDir) {
            return Err(CoreError::fmt(format_args!(
                "path traversal '..' refused in '{}'",
                path_str
            )));
        }
    }

    let target = if p.is_absolute() {
        p.to_path_buf()
    } else {
        canon_root.join(p)
    };

    if let Ok(rel_t) = target
        .strip_prefix(&canon_root)
        .or_else(|_| p.strip_prefix(root))
    {
        if has_dot_component(rel_t) {
            return Err(CoreError::from_str(
                "refusing to write inside dot-prefixed path",
            ));
        }
    } else if !p.is_absolute() && has_dot_component(p) {
        return Err(CoreError::from_str(
            "refusing to write inside dot-prefixed path",
        ));
    }

    // Walk up via symlink_metadata so dangling symlinks at target or any ancestor are caught
    let mut anc = target.as_path();
    while fs::symlink_metadata(anc).is_err() {
        anc = anc
            .parent()
            .ok_or_else(|| CoreError::from_str("invalid output path"))?;
    }
    let canon_anc = fs::canonicalize(anc).map_err(|e| {
        CoreError::fmt(format_args!(
            "cannot canonicalize target path '{}' (dangling symlink?): {}",
            path_str, e
        ))
    })?;
    let rel_anc = canon_anc.strip_prefix(&canon_root).map_err(|_| {
        CoreError::fmt(format_args!(
            "output path '{}' escapes workspace root",
            path_str
        ))
    })?;
    if has_git_component(&canon_anc) {
        return Err(CoreError::from_str("refusing to write inside .git/"));
    }
    if has_dot_component(rel_anc) {
        return Err(CoreError::from_str(
            "refusing to write inside dot-prefixed path",
        ));
    }
    Ok(target)
}

fn has_dot_component(p: &Path) -> bool {
    p.components().any(|comp| {
        matches!(
            comp,
            Component::Normal(os) if os.to_str().is_none_or(|s| s.starts_with('.'))
        )
    })
}

/// Collapse consecutive `/` separators in a plugin export `rel_path` (e.g. `sub//a.txt` -> `sub/a.txt`).
pub(crate) fn normalize_plugin_rel_path(rel_path: &str) -> String {
    let mut out = String::with_capacity(rel_path.len());
    let mut prev_slash = false;
    for ch in rel_path.chars() {
        if ch == '/' {
            if !prev_slash {
                out.push('/');
                prev_slash = true;
            }
        } else {
            out.push(ch);
            prev_slash = false;
        }
    }
    out
}

/// Validate a plugin export output directory against `sandbox_root` without creating it
/// (rejects empty paths, control bytes, `:`, `.` alone, dot-prefixed segments, `.git`, `..`
/// traversal when sandboxed, symlink escapes, dangling symlinks, and non-directory targets or ancestors).
#[inline(never)]
pub fn validate_plugin_export_dir(
    out_dir: &Path,
    sandbox_root: Option<&Path>,
) -> Result<(), CoreError> {
    let raw = out_dir.to_string_lossy();
    if out_dir.as_os_str().is_empty()
        || has_forbidden_path_chars(&raw, true)
        || has_git_component(out_dir)
    {
        return Err(CoreError::from_str("invalid plugin export output directory"));
    }
    let mut has_normal = false;
    for comp in out_dir.components() {
        match comp {
            Component::Normal(os) => {
                let s = os
                    .to_str()
                    .ok_or_else(|| CoreError::from_str("non-UTF-8 plugin export out_dir"))?;
                if s.is_empty() || s.starts_with('.') {
                    return Err(CoreError::fmt(format_args!(
                        "plugin export out_dir '{}' cannot contain dot-prefixed segments",
                        raw
                    )));
                }
                has_normal = true;
            }
            Component::ParentDir if sandbox_root.is_some() => {
                return Err(CoreError::from_str("path traversal '..' refused in out_dir"));
            }
            _ => {}
        }
    }
    if !has_normal {
        return Err(CoreError::from_str(
            "plugin export out_dir cannot be '.' or root directory",
        ));
    }
    let canon_root_opt = if let Some(root) = sandbox_root {
        Some(
            fs::canonicalize(root)
                .map_err(|e| CoreError::fmt(format_args!("invalid sandbox root: {}", e)))?,
        )
    } else {
        None
    };
    let out_target = match &canon_root_opt {
        Some(cr) if !out_dir.is_absolute() => cr.join(out_dir),
        _ => out_dir.to_path_buf(),
    };
    let mut anc = out_target.as_path();
    while fs::symlink_metadata(anc).is_err() {
        anc = match anc.parent() {
            Some(p) if !p.as_os_str().is_empty() => p,
            _ => Path::new("."),
        };
        if anc == Path::new(".") {
            break;
        }
    }
    let canon_out_anc = fs::canonicalize(anc)
        .map_err(|e| CoreError::fmt(format_args!("invalid plugin out_dir ancestor: {}", e)))?;
    if !canon_out_anc.is_dir() {
        return Err(CoreError::from_str(
            "plugin export out_dir ancestor is not a directory",
        ));
    }
    if has_git_component(&canon_out_anc) {
        return Err(CoreError::from_str("refusing plugin export inside .git/"));
    }
    if let Some(cr) = &canon_root_opt {
        let rel = canon_out_anc
            .strip_prefix(cr)
            .map_err(|_| CoreError::from_str("plugin export out_dir escapes workspace root"))?;
        if has_dot_component(rel) {
            return Err(CoreError::from_str(
                "plugin export out_dir cannot resolve into dot-prefixed directory",
            ));
        }
    }
    if let Ok(meta) = fs::symlink_metadata(&out_target) {
        if meta.file_type().is_symlink() {
            let canon_dir = fs::canonicalize(&out_target).map_err(|e| {
                CoreError::fmt(format_args!("dangling symlink in plugin out_dir: {}", e))
            })?;
            if has_git_component(&canon_dir) {
                return Err(CoreError::from_str("refusing plugin export inside .git/"));
            }
            if let Some(cr) = &canon_root_opt {
                let rel = canon_dir.strip_prefix(cr).map_err(|_| {
                    CoreError::from_str("plugin export out_dir escapes workspace root")
                })?;
                if has_dot_component(rel) {
                    return Err(CoreError::from_str(
                        "plugin export out_dir cannot resolve into dot-prefixed directory",
                    ));
                }
            }
            if !canon_dir.is_dir() {
                return Err(CoreError::from_str("plugin export out_dir is not a directory"));
            }
        } else if !meta.is_dir() {
            return Err(CoreError::from_str("plugin export out_dir is not a directory"));
        }
    }
    Ok(())
}

/// Strictly validate a plugin-returned relative export path against `out_dir` (and optional `sandbox_root`).
/// Blocks absolute paths, trailing `/`, traversal, dot-prefixed segments (`.git`, `.env`, `.tracera`, `.github`),
/// executable extensions, symlink escapes, and dangling symlinks even in unsandboxed CLI mode.
#[inline(never)]
pub fn resolve_plugin_export_path(
    out_dir: &Path,
    rel_path: &str,
    sandbox_root: Option<&Path>,
) -> Result<PathBuf, CoreError> {
    resolve_plugin_export_path_inner(out_dir, rel_path, sandbox_root, true)
}

/// Same strict checks as [`resolve_plugin_export_path`], without creating `out_dir`.
#[inline(never)]
pub(crate) fn validate_plugin_export_path_no_create(
    out_dir: &Path,
    rel_path: &str,
    sandbox_root: Option<&Path>,
) -> Result<(), CoreError> {
    resolve_plugin_export_path_inner(out_dir, rel_path, sandbox_root, false).map(|_| ())
}

#[inline(never)]
fn resolve_plugin_export_path_inner(
    out_dir: &Path,
    rel_path: &str,
    sandbox_root: Option<&Path>,
    create_out_dir: bool,
) -> Result<PathBuf, CoreError> {
    if rel_path.is_empty()
        || rel_path.len() > 255
        || rel_path.starts_with('/')
        || rel_path.ends_with('/')
        || rel_path
            .bytes()
            .any(|b| b < 0x20 || b == 0x7f || b == b'\\' || b == b':')
        || rel_path.contains('\u{FF0E}')
    {
        return Err(CoreError::from_str("invalid plugin export rel_path"));
    }
    let norm = normalize_plugin_rel_path(rel_path);
    let rel = Path::new(&norm);
    let mut comp_count = 0usize;
    for comp in rel.components() {
        match comp {
            Component::Normal(os) => {
                let s = os
                    .to_str()
                    .ok_or_else(|| CoreError::from_str("non-UTF-8 plugin export path"))?;
                if s.is_empty() || s.starts_with('.') {
                    return Err(CoreError::fmt(format_args!(
                        "plugin export path '{}' cannot contain dot-prefixed segments",
                        rel_path
                    )));
                }
                comp_count += 1;
            }
            _ => {
                return Err(CoreError::fmt(format_args!(
                    "plugin export path '{}' must be a simple relative path",
                    rel_path
                )));
            }
        }
    }
    if comp_count == 0 || comp_count > 4 {
        return Err(CoreError::fmt(format_args!(
            "plugin export path '{}' depth {} must be in 1..=4",
            rel_path, comp_count
        )));
    }

    let ext = rel
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .ok_or_else(|| {
            CoreError::fmt(format_args!("plugin export path '{}' has no extension", rel_path))
        })?;
    if !PLUGIN_EXPORT_EXTS.contains(&ext.as_str()) {
        return Err(CoreError::fmt(format_args!(
            "plugin export extension '.{}' is not allowed",
            ext
        )));
    }

    validate_plugin_export_dir(out_dir, sandbox_root)?;

    let canon_root_opt = if let Some(root) = sandbox_root {
        Some(
            fs::canonicalize(root)
                .map_err(|e| CoreError::fmt(format_args!("invalid sandbox root: {}", e)))?,
        )
    } else {
        None
    };

    let out_target = match &canon_root_opt {
        Some(cr) if !out_dir.is_absolute() => cr.join(out_dir),
        _ => out_dir.to_path_buf(),
    };

    if fs::symlink_metadata(&out_target).is_err() {
        if !create_out_dir {
            return Ok(out_target.join(rel));
        }
        fs::create_dir_all(&out_target)
            .map_err(|e| CoreError::fmt(format_args!("failed to create out_dir: {}", e)))?;
    }
    let canon_out_dir = fs::canonicalize(&out_target)
        .map_err(|e| CoreError::fmt(format_args!("cannot canonicalize out_dir: {}", e)))?;
    if !canon_out_dir.is_dir() {
        return Err(CoreError::from_str("plugin export out_dir is not a directory"));
    }
    if has_git_component(&canon_out_dir) {
        return Err(CoreError::from_str("refusing plugin export inside .git/"));
    }
    if let Some(cr) = &canon_root_opt {
        let rel_out = canon_out_dir
            .strip_prefix(cr)
            .map_err(|_| CoreError::from_str("plugin export out_dir escapes workspace root"))?;
        if has_dot_component(rel_out) {
            return Err(CoreError::from_str(
                "plugin export out_dir cannot resolve into dot-prefixed directory",
            ));
        }
    }

    let target = canon_out_dir.join(rel);
    // Walk up target via symlink_metadata to verify deepest existing ancestor stays inside canon_out_dir
    let mut t_anc = target.as_path();
    while fs::symlink_metadata(t_anc).is_err() {
        t_anc = t_anc
            .parent()
            .ok_or_else(|| CoreError::from_str("invalid plugin export target"))?;
    }
    let canon_t_anc = fs::canonicalize(t_anc).map_err(|e| {
        CoreError::fmt(format_args!(
            "cannot canonicalize plugin export target '{}' (dangling symlink?): {}",
            rel_path, e
        ))
    })?;
    if t_anc != target.as_path() && !canon_t_anc.is_dir() {
        return Err(CoreError::fmt(format_args!(
            "plugin export path '{}' ancestor is not a directory",
            rel_path
        )));
    }
    if t_anc == target.as_path() && canon_t_anc.is_dir() {
        return Err(CoreError::fmt(format_args!(
            "plugin export path '{}' targets an existing directory",
            rel_path
        )));
    }
    let rel_t_anc = canon_t_anc.strip_prefix(&canon_out_dir).map_err(|_| {
        CoreError::fmt(format_args!(
            "plugin export path '{}' escapes output directory",
            rel_path
        ))
    })?;
    if has_dot_component(rel_t_anc) {
        return Err(CoreError::fmt(format_args!(
            "plugin export path '{}' resolves into dot-prefixed segment",
            rel_path
        )));
    }
    if let Some(cr) = &canon_root_opt {
        if !canon_t_anc.starts_with(cr) {
            return Err(CoreError::fmt(format_args!(
                "plugin export path '{}' escapes workspace root",
                rel_path
            )));
        }
    }
    if has_git_component(&canon_t_anc) {
        return Err(CoreError::from_str("refusing plugin export inside .git/"));
    }
    Ok(target)
}

/// Validate an input file path against `sandbox_root`, reject `.git`/NUL/symlinks-escaping-root,
/// and verify the resolved path is a regular file (never a FIFO/pipe/device/directory).
pub fn resolve_safe_input_file(
    path_str: &str,
    sandbox_root: Option<&Path>,
    allowed_exts: &[&str],
) -> Result<PathBuf, CoreError> {
    if path_str.is_empty() || path_str.contains('\0') {
        return Err(CoreError::from_str("empty or invalid input path"));
    }
    let p = Path::new(path_str);
    if !allowed_exts.is_empty() {
        let ext = p
            .extension()
            .and_then(|e| e.to_str())
            .map(|s| s.to_ascii_lowercase())
            .unwrap_or_default();
        if !allowed_exts.iter().any(|a| a.eq_ignore_ascii_case(&ext)) {
            return Err(CoreError::fmt(format_args!(
                "input path '{}' does not have an allowed extension",
                path_str
            )));
        }
    }
    if has_git_component(p) {
        return Err(CoreError::from_str("refusing to read inside .git/"));
    }

    let canon = if let Some(root) = sandbox_root {
        for comp in p.components() {
            if matches!(comp, Component::ParentDir) {
                return Err(CoreError::fmt(format_args!(
                    "path traversal '..' refused in '{}'",
                    path_str
                )));
            }
        }
        let canon_root = fs::canonicalize(root)
            .map_err(|e| CoreError::fmt(format_args!("invalid sandbox root: {}", e)))?;
        let target = if p.is_absolute() {
            p.to_path_buf()
        } else {
            canon_root.join(p)
        };
        let canon = fs::canonicalize(&target)
            .map_err(|e| CoreError::fmt(format_args!("cannot open '{}': {}", path_str, e)))?;
        if !canon.starts_with(&canon_root) {
            return Err(CoreError::fmt(format_args!(
                "input path '{}' escapes workspace root",
                path_str
            )));
        }
        canon
    } else {
        fs::canonicalize(p)
            .map_err(|e| CoreError::fmt(format_args!("cannot open '{}': {}", path_str, e)))?
    };

    if has_git_component(&canon) {
        return Err(CoreError::from_str("refusing to read inside .git/"));
    }
    let meta = fs::metadata(&canon)
        .map_err(|e| CoreError::fmt(format_args!("cannot stat '{}': {}", path_str, e)))?;
    if !meta.is_file() {
        return Err(CoreError::fmt(format_args!(
            "refusing non-regular input file '{}'",
            path_str
        )));
    }
    Ok(canon)
}

/// Read a verified regular input file into a UTF-8 `String` bounded by `max_bytes`.
pub fn read_bounded_utf8_file(path: &Path, max_bytes: usize) -> Result<String, CoreError> {
    let meta = fs::metadata(path)
        .map_err(|e| CoreError::fmt(format_args!("cannot stat '{}': {}", path.display(), e)))?;
    if !meta.is_file() {
        return Err(CoreError::fmt(format_args!(
            "refusing non-regular input file '{}'",
            path.display()
        )));
    }
    if meta.len() > max_bytes as u64 {
        return Err(CoreError::fmt(format_args!(
            "input file '{}' exceeds {} byte limit",
            path.display(),
            max_bytes
        )));
    }
    let file = File::open(path)
        .map_err(|e| CoreError::fmt(format_args!("failed to open '{}': {}", path.display(), e)))?;
    let fmeta = file
        .metadata()
        .map_err(|e| CoreError::fmt(format_args!("cannot stat open file: {}", e)))?;
    if !fmeta.is_file() {
        return Err(CoreError::fmt(format_args!(
            "refusing non-regular input file '{}'",
            path.display()
        )));
    }
    let mut buf = Vec::new();
    file.take((max_bytes as u64).saturating_add(1))
        .read_to_end(&mut buf)
        .map_err(|e| CoreError::fmt(format_args!("failed to read '{}': {}", path.display(), e)))?;
    if buf.len() > max_bytes {
        return Err(CoreError::fmt(format_args!(
            "input file '{}' exceeds {} byte limit",
            path.display(),
            max_bytes
        )));
    }
    String::from_utf8(buf)
        .map_err(|_| CoreError::fmt(format_args!("input file '{}' is not valid UTF-8", path.display())))
}

/// Normalize an exported path to a canonical workspace-relative key so `"out.zip"`,
/// `"./out.zip"`, and `"/workspace/out.zip"` map to the same staleness tracking entry.
pub fn normalize_export_key(raw: &str, safe: &Path, sandbox_root: Option<&Path>) -> String {
    let canonical_target = fs::canonicalize(safe).ok().or_else(|| {
        let parent = safe.parent()?;
        let fname = safe.file_name()?;
        let cp = if parent.as_os_str().is_empty() {
            std::env::current_dir().ok().and_then(|d| fs::canonicalize(d).ok())?
        } else {
            fs::canonicalize(parent).ok()?
        };
        Some(cp.join(fname))
    });

    if let (Some(canon), Some(root)) = (&canonical_target, sandbox_root) {
        if let Ok(canon_root) = fs::canonicalize(root) {
            if let Ok(rel) = canon.strip_prefix(&canon_root) {
                return path_to_slash_string(rel);
            }
        }
    }
    if let Some(canon) = &canonical_target {
        if let Ok(cwd) = std::env::current_dir().and_then(fs::canonicalize) {
            if let Ok(rel) = canon.strip_prefix(&cwd) {
                return path_to_slash_string(rel);
            }
        }
        return path_to_slash_string(canon);
    }
    let mut parts: Vec<String> = Vec::new();
    for comp in Path::new(raw).components() {
        match comp {
            Component::CurDir => {}
            Component::Normal(os) => parts.push(os.to_string_lossy().into_owned()),
            other => parts.push(other.as_os_str().to_string_lossy().into_owned()),
        }
    }
    if parts.is_empty() {
        raw.to_string()
    } else {
        parts.join("/")
    }
}

fn path_to_slash_string(p: &Path) -> String {
    let parts: Vec<String> = p
        .components()
        .filter_map(|c| match c {
            Component::CurDir => None,
            Component::Normal(os) => Some(os.to_string_lossy().into_owned()),
            Component::RootDir => Some(String::new()),
            other => Some(other.as_os_str().to_string_lossy().into_owned()),
        })
        .collect();
    parts.join("/")
}

/// Write bytes atomically via exclusive sibling temp file (`create_new(true)`) + rename.
pub fn write_atomic(path: &Path, bytes: &[u8]) -> Result<(), CoreError> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| CoreError::fmt(format_args!("mkdir failed: {}", e)))?;
        }
    }
    let mut tmp = PathBuf::new();
    let mut file = None;
    for _ in 0..1024 {
        let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let tmp_name = format!(".trc_tmp_{}_{}", std::process::id(), seq);
        let candidate = path.with_file_name(tmp_name);
        match OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(f) => {
                tmp = candidate;
                file = Some(f);
                break;
            }
            Err(e) if e.kind() == ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(CoreError::fmt(format_args!("write failed: {}", e))),
        }
    }
    let mut file = file.ok_or_else(|| CoreError::from_str("failed to allocate unique temp file"))?;
    if let Err(e) = file.write_all(bytes).and_then(|_| file.flush()) {
        drop(file);
        let _ = fs::remove_file(&tmp);
        return Err(CoreError::fmt(format_args!("write failed: {}", e)));
    }
    drop(file);
    fs::rename(&tmp, path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        CoreError::fmt(format_args!("atomic rename failed: {}", e))
    })?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mk_tmp(tag: &str) -> PathBuf {
        let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "tracera_sandbox_{}_{}_{}",
            tag,
            std::process::id(),
            seq
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn test_allowed_exts_include_4l_inner_gerbers() {
        let dir = mk_tmp("4l_ext");
        assert!(resolve_safe_output_path("board.g1l", Some(&dir)).is_ok());
        assert!(resolve_safe_output_path("board.G2L", Some(&dir)).is_ok());
        assert!(resolve_safe_output_path("sheet.kicad_sch", Some(&dir)).is_ok());
        assert!(resolve_safe_output_path("sim.cir", Some(&dir)).is_ok());
        assert!(resolve_safe_output_path("sheet.sch.svg", Some(&dir)).is_ok());
        assert!(resolve_safe_output_path("sheet.sch.png", Some(&dir)).is_ok());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_case_insensitive_git_rejection() {
        let dir = mk_tmp("git_case");
        assert!(resolve_safe_output_path(".git/out.png", Some(&dir)).is_err());
        assert!(resolve_safe_output_path(".GIT/out.png", Some(&dir)).is_err());
        assert!(resolve_safe_output_path("sub/.Git/out.png", Some(&dir)).is_err());
        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn test_symlink_into_git_and_dangling_symlink_rejected() {
        use std::os::unix::fs::symlink;
        let dir = mk_tmp("git_sym");
        fs::create_dir_all(dir.join(".git")).unwrap();
        symlink(dir.join(".git"), dir.join("link_git")).unwrap();
        assert!(resolve_safe_output_path("link_git/out.png", Some(&dir)).is_err());

        // Dangling symlink at target
        symlink("/nonexistent_outside_tracera_path/pwn.png", dir.join("dangling.png")).unwrap();
        assert!(resolve_safe_output_path("dangling.png", Some(&dir)).is_err());

        // Dangling symlink at ancestor dir
        symlink("/nonexistent_outside_tracera_dir", dir.join("dangling_dir")).unwrap();
        assert!(resolve_safe_output_path("dangling_dir/out.png", Some(&dir)).is_err());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_bounded_input_reader_rejects_oversized() {
        let dir = mk_tmp("bounded");
        let f = dir.join("big.kicad_pcb");
        fs::write(&f, vec![b' '; 2048]).unwrap();
        let safe = resolve_safe_input_file("big.kicad_pcb", Some(&dir), &["kicad_pcb"]).unwrap();
        assert!(read_bounded_utf8_file(&safe, 1024).is_err());
        assert!(read_bounded_utf8_file(&safe, 2048).is_ok());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_write_atomic_uses_create_new_and_writes_cleanly() {
        let dir = mk_tmp("atomic");
        let target = dir.join("out.png");
        write_atomic(&target, b"hello").unwrap();
        assert_eq!(fs::read(&target).unwrap(), b"hello");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_allowed_exts_v2_6l_8l_and_plugin_formats() {
        let dir = mk_tmp("v2_ext");
        for fname in [
            "b.g3l", "b.g4l", "b.g5l", "b.g6l", "b.d356", "b.ipc", "b.dsn", "b.ses", "b.glb",
        ] {
            assert!(
                resolve_safe_output_path(fname, Some(&dir)).is_ok(),
                "expected allowed ext for {}",
                fname
            );
        }
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_resolve_plugin_export_path_security() {
        let dir = mk_tmp("plug_exp");
        let out_dir = dir.join("exports");

        // Valid paths (including auto-creating out_dir inside sandbox)
        assert!(resolve_plugin_export_path(&out_dir, "board.ipc", Some(&dir)).is_ok());
        assert!(resolve_plugin_export_path(&out_dir, "board_ibom.html", Some(&dir)).is_ok());
        assert!(resolve_plugin_export_path(&out_dir, "sub/a/b/draw.svg", Some(&dir)).is_ok());
        assert!(resolve_plugin_export_path(&out_dir, "model.glb", None).is_ok());

        // Rejected bad rel_paths
        for bad in [
            "",
            "/etc/passwd.txt",
            "../escape.svg",
            "a/../b.svg",
            "./board.svg",
            ".git/config.txt",
            ".tracera/pwn.svg",
            ".github/workflows/ci.txt",
            ".env.txt",
            "sub/.hidden/a.svg",
            "a\\b.svg",
            "C:foo.svg",
            "a\0b.svg",
            "a/b/c/d/e.svg", // 5 components > 4
            "evil.sh",
            "evil.js",
            "evil.ts",
            "evil.exe",
            "noext",
        ] {
            assert!(
                resolve_plugin_export_path(&out_dir, bad, Some(&dir)).is_err(),
                "expected rejection for rel_path '{}'",
                bad
            );
        }

        // Passive text report formats (SPICE plugin: report .md/.json + ngspice .cir deck)
        for good in ["spice_report.md", "spice_report.json", "spice_netlist.cir"] {
            assert!(
                resolve_plugin_export_path(&out_dir, good, Some(&dir)).is_ok(),
                "expected acceptance for rel_path '{}'",
                good
            );
        }

        // Sandbox root escape on out_dir
        assert!(resolve_plugin_export_path(Path::new("../outside"), "a.svg", Some(&dir)).is_err());

        // Dot-prefixed out_dir, '.', ':', and regular-file ancestor rejection (P0-1)
        for bad_dir in [
            ".",
            "./",
            ".tracera/plugins/planted",
            ".vscode",
            "exports/.hidden",
            "a:b",
        ] {
            assert!(
                validate_plugin_export_dir(Path::new(bad_dir), Some(&dir)).is_err(),
                "expected rejection for out_dir '{}'",
                bad_dir
            );
            assert!(
                resolve_plugin_export_path(Path::new(bad_dir), "a.json", Some(&dir)).is_err(),
                "expected resolve rejection for out_dir '{}'",
                bad_dir
            );
        }
        let reg_file = dir.join("not_a_dir");
        fs::write(&reg_file, b"x").unwrap();
        assert!(validate_plugin_export_dir(Path::new("not_a_dir/sub"), Some(&dir)).is_err());
        assert!(validate_plugin_export_dir(Path::new("not_a_dir"), Some(&dir)).is_err());

        // Trailing '/' rejected; consecutive '/' normalized; validate_no_create doesn't create out_dir (P2-1)
        let fresh_dir = dir.join("never_created");
        assert!(validate_plugin_export_path_no_create(&fresh_dir, "sub//ok.txt", Some(&dir)).is_ok());
        assert!(!fresh_dir.exists());
        assert!(resolve_plugin_export_path(&fresh_dir, "sub/a.txt/", Some(&dir)).is_err());
        assert!(!fresh_dir.exists());
        assert_eq!(normalize_plugin_rel_path("sub///a//b.txt"), "sub/a/b.txt");

        // Long 244-char filename succeeds in write_atomic without ENAMETOOLONG (P2-1)
        let long_name = format!("{}.txt", "a".repeat(240));
        let long_path = dir.join(&long_name);
        write_atomic(&long_path, b"long-ok").unwrap();
        assert_eq!(fs::read(&long_path).unwrap(), b"long-ok");

        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            let outside = mk_tmp("plug_exp_outside");
            symlink(&outside, out_dir.join("escape_link")).unwrap();
            assert!(
                resolve_plugin_export_path(&out_dir, "escape_link/pwn.svg", None).is_err(),
                "symlink escaping out_dir must be rejected even in CLI mode"
            );
            symlink("/nonexistent_tracera_dangling/x.svg", out_dir.join("dangling.svg")).unwrap();
            assert!(resolve_plugin_export_path(&out_dir, "dangling.svg", None).is_err());
            fs::create_dir_all(dir.join(".vscode")).unwrap();
            symlink(dir.join(".vscode"), dir.join("link_vscode")).unwrap();
            assert!(validate_plugin_export_dir(Path::new("link_vscode"), Some(&dir)).is_err());
            assert!(validate_plugin_export_dir(Path::new("link_vscode/sub"), Some(&dir)).is_err());
            let _ = fs::remove_dir_all(&outside);
        }

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_r6_dot_dir_del_backslash_and_fullwidth_dot_rejected() {
        let dir = mk_tmp("r6_sandbox_harden");
        for bad in [
            ".tracera/out.png",
            ".vscode/settings.json",
            ".vscode/out.svg",
            ".github/workflows/ci.kicad_pcb",
            ".git/out.png",
            ".env.csv",
            "sub/.hidden/out.png",
            "bad\x7fname.png",
            "sub\\out.png",
            "\u{FF0E}\u{FF0E}/out.png",
            "sub/\u{FF0E}env.png",
        ] {
            assert!(
                resolve_safe_output_path(bad, Some(&dir)).is_err(),
                "resolve_safe_output_path must reject '{}'",
                bad
            );
        }
        assert!(resolve_safe_output_path(".tracera/out.png", None).is_err());
        assert!(resolve_safe_output_path("bad\x7f.png", None).is_err());
        assert!(resolve_safe_output_path("sub\\out.png", None).is_err());
        assert!(resolve_safe_output_path("\u{FF0E}hidden/out.png", None).is_err());
        // Valid relative path with CurDir still allowed
        assert!(resolve_safe_output_path("./out.png", Some(&dir)).is_ok());
        assert!(resolve_safe_output_path("sub/out.png", Some(&dir)).is_ok());

        for bad_dir in [
            "bad\x7fdir",
            "sub\\dir",
            "\u{FF0E}vscode",
            "exports/\u{FF0E}\u{FF0E}",
        ] {
            assert!(
                validate_plugin_export_dir(Path::new(bad_dir), Some(&dir)).is_err(),
                "validate_plugin_export_dir must reject '{}'",
                bad_dir
            );
        }
        assert!(resolve_plugin_export_path(&dir.join("exports"), "a\x7fb.txt", Some(&dir)).is_err());
        assert!(resolve_plugin_export_path(&dir.join("exports"), "\u{FF0E}env.txt", Some(&dir)).is_err());

        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            fs::create_dir_all(dir.join(".vscode")).unwrap();
            symlink(dir.join(".vscode"), dir.join("link_vs")).unwrap();
            assert!(resolve_safe_output_path("link_vs/out.png", Some(&dir)).is_err());
        }

        let _ = fs::remove_dir_all(&dir);
    }
}
