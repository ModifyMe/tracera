/**
 * Paths, environment flags and stderr-only logging.
 *
 * IMPORTANT: stdout is reserved for MCP JSON-RPC frames. Everything here logs to stderr.
 */

import { homedir } from "node:os";
import { dirname, join, posix, resolve, win32 } from "node:path";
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

/** Target dir for cache_for_tracera: explicit arg > $TRACERA_CACHE_DIR > host parts plugin dir. */
export function traceraPartsCacheDir(explicit?: string): string {
  if (explicit && explicit.trim()) return resolve(explicit.trim());
  const tc = process.env.TRACERA_CACHE_DIR;
  if (tc && tc.trim()) return resolve(tc.trim());
  const host = traceraHostPartsCacheDir();
  if (!host) throw new Error("no persistent Tracera cache location (HOME/LOCALAPPDATA unset); pass cache_dir");
  return host;
}

export function log(...args: unknown[]): void {
  if (process.env.TRACERA_MCP_QUIET === "1") return;
  const msg = args
    .map((a) => (typeof a === "string" ? a : a instanceof Error ? a.message : JSON.stringify(a)))
    .join(" ");
  process.stderr.write(`[${SERVER_NAME}] ${msg}\n`);
}
