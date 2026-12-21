/**
 * Paths, environment flags and stderr-only logging.
 *
 * IMPORTANT: stdout is reserved for MCP JSON-RPC frames. Everything here logs to stderr.
 */

import { lstatSync, realpathSync } from "node:fs";
import { homedir } from "node:os";
import { basename, dirname, isAbsolute, join, posix, resolve, sep, win32 } from "node:path";
import { fileURLToPath } from "node:url";

export const SERVER_NAME = "tracera-mcp-datasheets";
export const SERVER_VERSION = "1.0.0";

const THIS_DIR = dirname(fileURLToPath(import.meta.url));
export const PKG_ROOT = resolve(THIS_DIR, "..");
export const FIXTURES_DIR = join(PKG_ROOT, "fixtures");
/** Sibling Tracera parts plugin (used for footprint validation via parseEasyEdaFootprint). */
export const PARTS_PLUGIN_DIR = resolve(PKG_ROOT, "..", "tracera-plugin-parts");

export function isOffline(): boolean {
  return process.env.TRACERA_OFFLINE === "1";
}

type Env = Record<string, string | undefined>;

/**
 * Exact mirror of `default_plugin_cache_root()` in crates/tracera-mcp/src/plugins.rs:
 *   Windows: %LOCALAPPDATA%\tracera\plugins
 *   Unix:    $XDG_CACHE_HOME/tracera/plugins (only if absolute), else $HOME|$USERPROFILE/.cache/tracera/plugins
 * Returns null when the host would fall back to a per-process temp dir (no stable location).
 */
export function hostPluginCacheRoot(platform: string = process.platform, env: Env = process.env): string | null {
  if (platform === "win32") {
    const local = env.LOCALAPPDATA;
    return local ? win32.join(local, "tracera", "plugins") : null;
  }
  const xdg = env.XDG_CACHE_HOME;
  if (xdg && posix.isAbsolute(xdg)) return posix.join(xdg, "tracera", "plugins");
  const home = env.HOME || env.USERPROFILE;
  return home ? posix.join(home, ".cache", "tracera", "plugins") : null;
}

function cacheBase(): string {
  const root = hostPluginCacheRoot();
  return root ? dirname(root) : join(homedir(), ".cache", "tracera");
}

/**
 * Datasheet cache root: `$TRACERA_DATASHEET_CACHE`, else `$TRACERA_CACHE_DIR/datasheets`,
 * else `<host cache base>/datasheets` (`~/.cache/tracera/datasheets`, `%LOCALAPPDATA%\tracera\datasheets`).
 */
export function datasheetCacheDir(): string {
  const explicit = process.env.TRACERA_DATASHEET_CACHE;
  if (explicit && explicit.trim()) return resolve(explicit.trim());
  const tc = process.env.TRACERA_CACHE_DIR;
  if (tc && tc.trim()) return join(resolve(tc.trim()), "datasheets");
  return join(cacheBase(), "datasheets");
}

/**
 * The directory the Rust host hands to the `parts` plugin as `TRACERA_CACHE_DIR`.
 * The host clears the plugin environment, so this is the ONLY location that
 * `part("lcsc:Cxxxx")` reads during `tracera eval --allow-plugins parts`.
 * null = the host would use a per-process temp dir (nothing persistent to write to).
 */
export function traceraHostPartsCacheDir(platform: string = process.platform, env: Env = process.env): string | null {
  const root = hostPluginCacheRoot(platform, env);
  if (!root) return null;
  return platform === "win32" ? win32.join(root, "parts") : posix.join(root, "parts");
}

/**
 * Trusted root directories inside which `cache_for_tracera` is allowed to write:
 *   - operator-configured `TRACERA_ALLOWED_CACHE_ROOT`
 *   - operator-configured `TRACERA_CACHE_DIR`
 *   - the host's default Tracera parts plugin cache (`traceraHostPartsCacheDir()`)
 */
export function allowedPartsCacheRoots(platform: string = process.platform, env: Env = process.env): string[] {
  const roots: string[] = [];
  const add = (p: string | null | undefined) => {
    if (!p || !p.trim()) return;
    const abs = resolve(p.trim());
    if (!roots.includes(abs)) roots.push(abs);
  };
  add(env.TRACERA_ALLOWED_CACHE_ROOT);
  add(env.TRACERA_CACHE_DIR);
  add(traceraHostPartsCacheDir(platform, env));
  return roots;
}

/**
 * Resolve `p` via `realpathSync` on its deepest existing ancestor so non-existent
 * leaf subdirectories can still be confined against a canonical root.
 * Throws if any dangling symlink is encountered while walking up.
 */
function canonicalizeViaDeepestAncestor(p: string, rejectDanglingSymlink: boolean): string {
  let cur = resolve(p);
  const tail: string[] = [];
  while (true) {
    try {
      const real = realpathSync(cur);
      return tail.length ? join(real, ...tail.reverse()) : real;
    } catch {
      if (rejectDanglingSymlink) {
        try {
          if (lstatSync(cur).isSymbolicLink()) {
            throw new Error(`refusing to write through symlink ${cur}`);
          }
        } catch (err) {
          if (err instanceof Error && err.message.startsWith("refusing to write through symlink")) throw err;
        }
      }
      const parent = dirname(cur);
      if (parent === cur) return tail.length ? join(cur, ...tail.reverse()) : cur;
      tail.push(basename(cur));
      cur = parent;
    }
  }
}

function isWithinDir(root: string, candidate: string): boolean {
  if (candidate === root) return true;
  const prefix = root.endsWith(sep) ? root : root + sep;
  return candidate.startsWith(prefix);
}

/** Reject any symlink component from `root` down to `target` (inclusive of existing `target`). */
function assertNoSymlinksInSubpath(root: string, target: string): void {
  const absRoot = resolve(root);
  const absTarget = resolve(target);
  if (!isWithinDir(absRoot, absTarget)) return;
  const rel = absTarget.slice(absRoot.length).split(sep).filter(Boolean);
  let cur = absRoot;
  for (const part of ["", ...rel]) {
    if (part) cur = join(cur, part);
    try {
      const st = lstatSync(cur);
      if (st.isSymbolicLink()) throw new Error(`refusing to write through symlink ${cur}`);
      if (!st.isDirectory()) throw new Error(`not a directory: ${cur}`);
    } catch (err) {
      if (err instanceof Error && (err.message.startsWith("refusing to write through symlink") || err.message.startsWith("not a directory:"))) {
        throw err;
      }
      return;
    }
  }
}

/**
 * Target dir for `cache_for_tracera`:
 *   - without `explicit`: `$TRACERA_CACHE_DIR`, else host parts plugin dir.
 *   - with `explicit`: strictly confined inside an operator-allowed root
 *     (`traceraHostPartsCacheDir()`, `$TRACERA_CACHE_DIR`, or `$TRACERA_ALLOWED_CACHE_ROOT`),
 *     rejecting outside paths and symlink escapes.
 */
export function traceraPartsCacheDir(explicit?: string): string {
  if (explicit !== undefined) {
    const trimmed = explicit.trim();
    if (!trimmed || explicit.includes("\u0000") || explicit.length > 4096 || !isAbsolute(trimmed)) {
      throw new Error("cache_dir must be a non-empty absolute path");
    }
    const target = resolve(trimmed);
    const roots = allowedPartsCacheRoots();
    if (roots.length === 0) {
      throw new Error("cache_dir rejected: no allowed Tracera cache root configured (set TRACERA_CACHE_DIR or TRACERA_ALLOWED_CACHE_ROOT)");
    }
    const realTarget = canonicalizeViaDeepestAncestor(target, true);
    let matchedRoot: string | null = null;
    let matchedRealRoot: string | null = null;
    for (const root of roots) {
      const realRoot = canonicalizeViaDeepestAncestor(root, false);
      if (isWithinDir(realRoot, realTarget)) {
        matchedRoot = root;
        matchedRealRoot = realRoot;
        break;
      }
    }
    if (!matchedRoot || !matchedRealRoot) {
      throw new Error(`cache_dir '${target}' is outside allowed Tracera cache root (${roots.join(", ")})`);
    }
    // Reject symlinks on target or intermediate components inside the allowed root even if they point inside the root.
    try {
      if (lstatSync(target).isSymbolicLink()) {
        throw new Error(`refusing to write through symlink ${target}`);
      }
    } catch (err) {
      if (err instanceof Error && err.message.startsWith("refusing to write through symlink")) throw err;
    }
    const subpathTarget =
      matchedRoot !== matchedRealRoot && !isWithinDir(matchedRealRoot, target) && isWithinDir(matchedRoot, target)
        ? matchedRealRoot + target.slice(resolve(matchedRoot).length)
        : target;
    assertNoSymlinksInSubpath(matchedRealRoot, subpathTarget);
    return target;
  }
  const tc = process.env.TRACERA_CACHE_DIR;
  if (tc && tc.trim()) return resolve(tc.trim());
  const host = traceraHostPartsCacheDir();
  if (!host) throw new Error("no persistent Tracera cache location (HOME/LOCALAPPDATA unset); set TRACERA_CACHE_DIR or TRACERA_ALLOWED_CACHE_ROOT");
  return host;
}

export function log(...args: unknown[]): void {
  if (process.env.TRACERA_MCP_QUIET === "1") return;
  const msg = args
    .map((a) => (typeof a === "string" ? a : a instanceof Error ? a.message : JSON.stringify(a)))
    .join(" ");
  process.stderr.write(`[${SERVER_NAME}] ${msg}\n`);
}
