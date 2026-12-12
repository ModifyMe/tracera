//! Workspace root sandboxing, extension whitelist, and atomic sibling-temp file writes (§7.5).

use std::fs;
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use tracera_core::CoreError;

static TMP_SEQ: AtomicU64 = AtomicU64::new(1);

const ALLOWED_EXTS: &[&str] = &[
    "png", "svg", "gltf", "step", "stp", "kicad_pcb", "kicad_pro", "zip", "gtl", "gbl", "gts",
    "gbs", "gto", "gbo", "gtp", "gbp", "gko", "drl", "csv",
];

/// Validate an output path against `root` (when sandboxing is enabled) and allowed extensions.
pub fn resolve_safe_output_path(path_str: &str, sandbox_root: Option<&Path>) -> Result<PathBuf, CoreError> {
    if path_str.is_empty() || path_str.contains('\0') {
        return Err(CoreError::new("empty or invalid output path"));
    }
    let p = Path::new(path_str);
    // Check extension whitelist
    let ext = p
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .ok_or_else(|| CoreError::new(format!("output path '{}' has no extension", path_str)))?;
    if !ALLOWED_EXTS.contains(&ext.as_str()) {
        return Err(CoreError::new(format!(
            "output extension '.{}' is not allowed",
            ext
        )));
    }
    // Reject `.git` components everywhere
    for comp in p.components() {
        if let Component::Normal(os) = comp {
            if os == ".git" {
                return Err(CoreError::new("refusing to write inside .git/"));
            }
        }
    }

    let Some(root) = sandbox_root else {
        return Ok(p.to_path_buf());
    };

    let canon_root = fs::canonicalize(root)
        .map_err(|e| CoreError::new(format!("invalid sandbox root: {}", e)))?;

    // Reject explicit parent-dir traversals
    for comp in p.components() {
        if matches!(comp, Component::ParentDir) {
            return Err(CoreError::new(format!(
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

    // Walk up to deepest existing ancestor and verify canonical prefix stays inside canon_root
    let mut anc = target.as_path();
    while !anc.exists() {
        anc = anc
            .parent()
            .ok_or_else(|| CoreError::new("invalid output path"))?;
    }
    let canon_anc = fs::canonicalize(anc)
        .map_err(|e| CoreError::new(format!("cannot canonicalize target ancestor: {}", e)))?;
    if !canon_anc.starts_with(&canon_root) {
        return Err(CoreError::new(format!(
            "output path '{}' escapes workspace root",
            path_str
        )));
    }
    // Also reject symlink target escaping root if file already exists
    if target.exists() {
        let canon_target = fs::canonicalize(&target)
            .map_err(|e| CoreError::new(format!("cannot canonicalize target: {}", e)))?;
        if !canon_target.starts_with(&canon_root) {
            return Err(CoreError::new(format!(
                "symlink target '{}' escapes workspace root",
                path_str
            )));
        }
    }
    Ok(target)
}

/// Write bytes atomically via sibling temp file + rename (zero partial/corrupt files).
pub fn write_atomic(path: &Path, bytes: &[u8]) -> Result<(), CoreError> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| CoreError::new(format!("mkdir failed: {}", e)))?;
        }
    }
    let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let fname = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("out");
    let tmp_name = format!(".tracera_tmp_{}_{}_{}", std::process::id(), seq, fname);
    let tmp = path.with_file_name(tmp_name);
    fs::write(&tmp, bytes).map_err(|e| CoreError::new(format!("write failed: {}", e)))?;
    fs::rename(&tmp, path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        CoreError::new(format!("atomic rename failed: {}", e))
    })?;
    Ok(())
}
