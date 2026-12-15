/**
 * Deterministic, traversal-safe local cache helpers (atomic tmp + rename writes).
 */

import { createHash, randomBytes } from "node:crypto";
import { existsSync, lstatSync, mkdirSync, readFileSync, renameSync, rmSync, writeFileSync } from "node:fs";
import { dirname, join, resolve, sep } from "node:path";

export const LCSC_RE = /^C\d{1,12}$/;
/** Safe single path component (no separators, no leading dot, bounded length). */
export const SAFE_KEY_RE = /^[A-Za-z0-9][A-Za-z0-9_.+-]{0,127}$/;

export function normalizeLcsc(raw: string): string {
  const s = String(raw ?? "").trim().replace(/^lcsc:/i, "").toUpperCase();
  if (!LCSC_RE.test(s)) {
    throw new Error(`invalid LCSC code '${raw}' (expected C<digits>, e.g. C9864)`);
  }
  return s;
}

export function assertSafeKey(key: string): string {
  if (!SAFE_KEY_RE.test(key) || key.includes("..")) {
    throw new Error(`unsafe cache key '${key}'`);
  }
  return key;
}

export function sha256Hex(s: string | Uint8Array): string {
  return createHash("sha256").update(s).digest("hex");
}

/** Join `key` under `root`, rejecting anything that would escape `root`. */
export function safeJoin(root: string, ...parts: string[]): string {
  for (const p of parts) assertSafeKey(p);
  const absRoot = resolve(root);
  const full = resolve(absRoot, ...parts);
  if (full !== absRoot && !full.startsWith(absRoot + sep)) {
    throw new Error(`path escapes cache root: ${full}`);
  }
  return full;
}

/** Throw if any existing path component from `root` (inclusive unless includeRoot=false) down to `dir` is a symlink. */
export function assertNoSymlinks(root: string, dir: string, includeRoot = true): void {
  const absRoot = resolve(root);
  const absDir = resolve(dir);
  if (absDir !== absRoot && !absDir.startsWith(absRoot + sep)) throw new Error(`path escapes root: ${absDir}`);
  const rel = absDir.slice(absRoot.length).split(sep).filter(Boolean);
  let cur = absRoot;
  for (const part of includeRoot ? ["", ...rel] : rel) {
    if (part) cur = join(cur, part);
    if (!existsSync(cur) && !isDanglingLink(cur)) return; // rest will be created fresh by mkdir
    const st = lstatSync(cur);
    if (st.isSymbolicLink()) throw new Error(`refusing to write through symlink ${cur}`);
    if (!st.isDirectory()) throw new Error(`not a directory: ${cur}`);
  }
}

function isDanglingLink(p: string): boolean {
  try {
    return lstatSync(p).isSymbolicLink();
  } catch {
    return false;
  }
}

/**
 * Atomic write (tmp + rename, mode 0600). Refuses a symlinked target, and — when `root`
 * is given — any symlinked directory between `root` and the target.
 */
export function atomicWrite(path: string, data: string | Uint8Array, root?: string, includeRoot = true): void {
  const dir = dirname(path);
  if (root) assertNoSymlinks(root, dir, includeRoot);
  mkdirSync(dir, { recursive: true, mode: 0o700 });
  if (root) assertNoSymlinks(root, dir, includeRoot); // re-check after creation
  if (isDanglingLink(path) || (existsSync(path) && lstatSync(path).isSymbolicLink())) {
    throw new Error(`refusing to overwrite symlink ${path}`);
  }
  const tmp = join(dir, `.${process.pid}.${randomBytes(6).toString("hex")}.tmp`);
  try {
    writeFileSync(tmp, data, { mode: 0o600, flag: "wx" });
    renameSync(tmp, path);
  } catch (err) {
    try {
      rmSync(tmp, { force: true });
    } catch {
      /* ignore */
    }
    throw err;
  }
}

export function readJson<T = unknown>(path: string, maxBytes = 32 * 1024 * 1024): T | null {
  try {
    if (!existsSync(path)) return null;
    const st = lstatSync(path);
    if (!st.isFile() || st.size > maxBytes) return null;
    return JSON.parse(readFileSync(path, "utf8")) as T;
  } catch {
    return null;
  }
}

export function writeJson(path: string, value: unknown, root?: string, includeRoot = true): void {
  atomicWrite(path, JSON.stringify(value, null, 1) + "\n", root, includeRoot);
}
