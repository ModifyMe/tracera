/**
 * Cache-first JSON store: `<datasheetCache>/<kind>/<key>.json`, then the network
 * (unless TRACERA_OFFLINE=1), then bundled `fixtures/<kind>/<key>.json` as a fallback.
 */

import { join } from "node:path";

import { readJson, safeJoin, writeJson } from "../cache.ts";
import { FIXTURES_DIR, datasheetCacheDir, isOffline, log } from "../config.ts";
import { OfflineError } from "../net.ts";

export type CacheStatus = "cache" | "fixture" | "network";

export interface Loaded<T> {
  value: T;
  status: CacheStatus;
}

export function cachePath(kind: string, key: string): string {
  return safeJoin(datasheetCacheDir(), kind, `${key}.json`);
}

export function readCached<T>(kind: string, key: string): Loaded<T> | null {
  const cached = readJson<T>(cachePath(kind, key));
  return cached !== null ? { value: cached, status: "cache" } : null;
}

export function readFixture<T>(kind: string, key: string): Loaded<T> | null {
  const fx = readJson<T>(safeJoin(join(FIXTURES_DIR), kind, `${key}.json`));
  return fx !== null ? { value: fx, status: "fixture" } : null;
}

/** Order: local cache -> network (online only, result cached) -> bundled fixture fallback. */
export async function loadJson<T>(
  kind: string,
  key: string,
  fetcher: () => Promise<T>,
  validate: (v: T) => boolean = () => true
): Promise<Loaded<T>> {
  const hit = readCached<T>(kind, key);
  if (hit && validate(hit.value)) return hit;
  const fallback = () => {
    const fx = readFixture<T>(kind, key);
    return fx && validate(fx.value) ? fx : null;
  };
  if (isOffline()) {
    const fx = fallback();
    if (fx) return fx;
    throw new OfflineError(`${kind}/${key} not in cache or fixtures`);
  }
  let value: T;
  try {
    value = await fetcher();
    if (!validate(value)) throw new Error(`unexpected ${kind} response for ${key}`);
  } catch (err) {
    const fx = fallback();
    if (fx) {
      log(`${kind}/${key}: network failed (${err instanceof Error ? err.message : String(err)}); using bundled fixture`);
      return fx;
    }
    throw err;
  }
  try {
    writeJson(cachePath(kind, key), value, datasheetCacheDir(), false);
  } catch (err) {
    log(`warning: could not cache ${kind}/${key}:`, err instanceof Error ? err.message : String(err));
  }
  return { value, status: "network" };
}
