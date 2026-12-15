/**
 * JLCPCB/LCSC keyword search via the public, key-less tscircuit mirror:
 *   https://jlcsearch.tscircuit.com/api/search?q=...&limit=N
 */

import { readJson, sha256Hex } from "../cache.ts";
import { FIXTURES_DIR } from "../config.ts";
import { safeFetchJson } from "../net.ts";
import { type Loaded, loadJson } from "./store.ts";

export interface JlcComponent {
  lcsc: number | string;
  mfr: string;
  package?: string;
  is_basic?: boolean;
  is_preferred?: boolean;
  description?: string;
  stock?: number;
  price?: number | string;
}

export interface JlcSearchResponse {
  components: JlcComponent[];
}

export const JLCSEARCH_BASE = "https://jlcsearch.tscircuit.com/api/search";

function fixtureLookup(query: string): JlcSearchResponse | null {
  const all = readJson<Record<string, JlcSearchResponse>>(`${FIXTURES_DIR}/search/jlcsearch.json`);
  if (!all) return null;
  const q = query.trim().toLowerCase();
  for (const [k, v] of Object.entries(all)) {
    if (k.toLowerCase() === q) return v;
  }
  return null;
}

export async function searchJlc(query: string, limit: number): Promise<Loaded<JlcSearchResponse>> {
  const q = query.trim();
  const fetchLimit = Math.min(30, Math.max(limit * 3, 10));
  const key = `q-${sha256Hex(`${q.toLowerCase()}|${fetchLimit}`).slice(0, 32)}`;
  const fx = fixtureLookup(q);
  return loadJson<JlcSearchResponse>(
    "search",
    key,
    async () => {
      const url = `${JLCSEARCH_BASE}?q=${encodeURIComponent(q)}&limit=${fetchLimit}`;
      return safeFetchJson<JlcSearchResponse>(url);
    },
    (v) => !!v && Array.isArray((v as JlcSearchResponse).components)
  ).catch((err) => {
    // Offline / network failure: fall back to bundled recorded responses.
    if (fx) return { value: fx, status: "fixture" as const };
    throw err;
  });
}

export function lcscCode(c: JlcComponent): string {
  const s = String(c.lcsc);
  return s.toUpperCase().startsWith("C") ? s.toUpperCase() : `C${s}`;
}

export function firstPrice(p: JlcComponent["price"]): number | null {
  if (typeof p === "number") return Number.isFinite(p) ? p : null;
  if (typeof p === "string") {
    const m = p.match(/:([0-9.]+)/) ?? p.match(/^([0-9.]+)/);
    if (m) {
      const n = Number.parseFloat(m[1]);
      return Number.isFinite(n) ? n : null;
    }
  }
  return null;
}
