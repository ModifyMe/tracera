//! Workspace root sandboxing, extension whitelist, bounded input reads,
//! and atomic sibling-temp file writes (§7.5).

use std::fs::{self, File, OpenOptions};
use std::io::{ErrorKind, Read, Write};
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use tracera_core::CoreError;

static TMP_SEQ: AtomicU64 = AtomicU64::new(1);

/// Maximum size for workspace `.kicad_pcb` / `.kicad_pro` / `.kicad_dru` reads (4 MiB).
pub const MAX_KICAD_INPUT_BYTES: usize = 4 * 1024 * 1024;

const ALLOWED_EXTS: &[&str] = &[
    "png", "svg", "gltf", "step", "stp", "kicad_pcb", "kicad_pro", "kicad_sch", "cir", "zip",
    "gtl", "gbl", "g1l", "g2l", "gts", "gbs", "gto", "gbo", "gtp", "gbp", "gko", "drl", "csv",
];

fn has_git_component(p: &Path) -> bool {
    p.components().any(|comp| {
        matches!(
            comp,
            Component::Normal(os) if os.to_string_lossy().eq_ignore_ascii_case(".git")
        )
    })
}

/// Validate an output path against `root` (when sandboxing is enabled) and allowed extensions.
pub fn resolve_safe_output_path(
    path_str: &str,
    sandbox_root: Option<&Path>,
) -> Result<PathBuf, CoreError> {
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
    // Reject `.git` components everywhere (case-insensitive for macOS/Windows)
    if has_git_component(p) {
        return Err(CoreError::new("refusing to write inside .git/"));
    }

    let Some(root) = sandbox_root else {
        // Even without a workspace sandbox, reject dangling symlinks and symlinks resolving into .git/
        let mut cur = p;
        while !cur.as_os_str().is_empty() {
            if let Ok(meta) = fs::symlink_metadata(cur) {
                match fs::canonicalize(cur) {
                    Ok(canon) => {
                        if has_git_component(&canon) {
                            return Err(CoreError::new("refusing to write inside .git/"));
                        }
                    }
                    Err(e) if meta.file_type().is_symlink() => {
                        return Err(CoreError::new(format!(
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

    // Walk up via symlink_metadata so dangling symlinks at target or any ancestor are caught
    let mut anc = target.as_path();
    while fs::symlink_metadata(anc).is_err() {
        anc = anc
            .parent()
            .ok_or_else(|| CoreError::new("invalid output path"))?;
    }
    let canon_anc = fs::canonicalize(anc).map_err(|e| {
        CoreError::new(format!(
            "cannot canonicalize target path '{}' (dangling symlink?): {}",
            path_str, e
        ))
    })?;
    if !canon_anc.starts_with(&canon_root) {
        return Err(CoreError::new(format!(
            "output path '{}' escapes workspace root",
            path_str
        )));
    }
    if has_git_component(&canon_anc) {
        return Err(CoreError::new("refusing to write inside .git/"));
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
        return Err(CoreError::new("empty or invalid input path"));
    }
    let p = Path::new(path_str);
    if !allowed_exts.is_empty() {
        let ext = p
            .extension()
            .and_then(|e| e.to_str())
            .map(|s| s.to_ascii_lowercase())
            .unwrap_or_default();
        if !allowed_exts.iter().any(|a| a.eq_ignore_ascii_case(&ext)) {
            return Err(CoreError::new(format!(
                "input path '{}' does not have an allowed extension",
                path_str
            )));
        }
    }
    if has_git_component(p) {
        return Err(CoreError::new("refusing to read inside .git/"));
    }

    let canon = if let Some(root) = sandbox_root {
        for comp in p.components() {
            if matches!(comp, Component::ParentDir) {
                return Err(CoreError::new(format!(
                    "path traversal '..' refused in '{}'",
                    path_str
                )));
            }
        }
        let canon_root = fs::canonicalize(root)
            .map_err(|e| CoreError::new(format!("invalid sandbox root: {}", e)))?;
        let target = if p.is_absolute() {
            p.to_path_buf()
        } else {
            canon_root.join(p)
        };
        let canon = fs::canonicalize(&target)
            .map_err(|e| CoreError::new(format!("cannot open '{}': {}", path_str, e)))?;
        if !canon.starts_with(&canon_root) {
            return Err(CoreError::new(format!(
                "input path '{}' escapes workspace root",
                path_str
            )));
        }
        canon
    } else {
        fs::canonicalize(p)
            .map_err(|e| CoreError::new(format!("cannot open '{}': {}", path_str, e)))?
    };

    if has_git_component(&canon) {
        return Err(CoreError::new("refusing to read inside .git/"));
    }
    let meta = fs::metadata(&canon)
        .map_err(|e| CoreError::new(format!("cannot stat '{}': {}", path_str, e)))?;
    if !meta.is_file() {
        return Err(CoreError::new(format!(
            "refusing non-regular input file '{}'",
            path_str
        )));
    }
    Ok(canon)
}

/// Read a verified regular input file into a UTF-8 `String` bounded by `max_bytes`.
pub fn read_bounded_utf8_file(path: &Path, max_bytes: usize) -> Result<String, CoreError> {
    let meta = fs::metadata(path)
        .map_err(|e| CoreError::new(format!("cannot stat '{}': {}", path.display(), e)))?;
    if !meta.is_file() {
        return Err(CoreError::new(format!(
            "refusing non-regular input file '{}'",
            path.display()
        )));
    }
    if meta.len() > max_bytes as u64 {
        return Err(CoreError::new(format!(
            "input file '{}' exceeds {} byte limit",
            path.display(),
            max_bytes
        )));
    }
    let file = File::open(path)
        .map_err(|e| CoreError::new(format!("failed to open '{}': {}", path.display(), e)))?;
    let fmeta = file
        .metadata()
        .map_err(|e| CoreError::new(format!("cannot stat open file: {}", e)))?;
    if !fmeta.is_file() {
        return Err(CoreError::new(format!(
            "refusing non-regular input file '{}'",
            path.display()
        )));
    }
    let mut buf = Vec::new();
    file.take((max_bytes as u64).saturating_add(1))
        .read_to_end(&mut buf)
        .map_err(|e| CoreError::new(format!("failed to read '{}': {}", path.display(), e)))?;
    if buf.len() > max_bytes {
        return Err(CoreError::new(format!(
            "input file '{}' exceeds {} byte limit",
            path.display(),
            max_bytes
        )));
    }
    String::from_utf8(buf)
        .map_err(|_| CoreError::new(format!("input file '{}' is not valid UTF-8", path.display())))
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
                .map_err(|e| CoreError::new(format!("mkdir failed: {}", e)))?;
        }
    }
    let fname = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("out");

    let mut tmp = PathBuf::new();
    let mut file = None;
    for _ in 0..1024 {
        let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let tmp_name = format!(".tracera_tmp_{}_{}_{}", std::process::id(), seq, fname);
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
            Err(e) => return Err(CoreError::new(format!("write failed: {}", e))),
        }
    }
    let mut file = file.ok_or_else(|| CoreError::new("failed to allocate unique temp file"))?;
    if let Err(e) = file.write_all(bytes).and_then(|_| file.flush()) {
        drop(file);
        let _ = fs::remove_file(&tmp);
        return Err(CoreError::new(format!("write failed: {}", e)));
    }
    drop(file);
    fs::rename(&tmp, path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        CoreError::new(format!("atomic rename failed: {}", e))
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
}
