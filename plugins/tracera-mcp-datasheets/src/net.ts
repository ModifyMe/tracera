/**
 * SSRF-hardened HTTPS fetch:
 *  - HTTPS only, default port only, no embedded credentials
 *  - every hostname is DNS-resolved and ALL addresses must be public unicast
 *    (blocks loopback, RFC1918, CGNAT, link-local/metadata, ULA, multicast, IPv4-mapped v6 ...)
 *  - redirects are followed manually (max 5) and every hop is re-validated
 *  - per-request timeout and a streaming byte cap (Content-Length is never trusted)
 *  - TRACERA_OFFLINE=1 disables the network entirely
 */

import { lookup as dnsLookup } from "node:dns/promises";
import { isIP } from "node:net";

import { SERVER_NAME, SERVER_VERSION, isOffline } from "./config.ts";

export const API_TIMEOUT_MS = 10_000;
export const PDF_TIMEOUT_MS = 20_000;
export const PDF_MAX_BYTES = 15 * 1024 * 1024;
export const API_MAX_BYTES = 8 * 1024 * 1024;
const MAX_REDIRECTS = 5;
export const DNS_TIMEOUT_MS = 5_000;

export type FetchImpl = (url: string, init: RequestInit) => Promise<Response>;
export type LookupImpl = (host: string) => Promise<string[]>;

const defaultLookup: LookupImpl = async (host) => {
  const res = await dnsLookup(host, { all: true, verbatim: true });
  return res.map((r) => r.address);
};

let fetchImpl: FetchImpl = (url, init) => fetch(url, init);
let lookupImpl: LookupImpl = defaultLookup;

let dnsTimeoutMs = 5_000;

/** Test hook: swap the network layer (pass undefined to restore defaults). */
export function setNetworkHooks(hooks: { fetch?: FetchImpl; lookup?: LookupImpl; dnsTimeoutMs?: number } | undefined): void {
  fetchImpl = hooks?.fetch ?? ((url, init) => fetch(url, init));
  lookupImpl = hooks?.lookup ?? defaultLookup;
  dnsTimeoutMs = hooks?.dnsTimeoutMs ?? DNS_TIMEOUT_MS;
}

export class OfflineError extends Error {
  constructor(what: string) {
    super(`network disabled (TRACERA_OFFLINE=1): ${what}`);
    this.name = "OfflineError";
  }
}

function ipv4ToInt(ip: string): number {
  const p = ip.split(".").map((x) => Number.parseInt(x, 10));
  return ((p[0] << 24) >>> 0) + (p[1] << 16) + (p[2] << 8) + p[3];
}

function inV4(ip: string, cidr: string): boolean {
  const [base, bitsStr] = cidr.split("/");
  const bits = Number.parseInt(bitsStr, 10);
  const mask = bits === 0 ? 0 : (0xffffffff << (32 - bits)) >>> 0;
  return (ipv4ToInt(ip) & mask) === (ipv4ToInt(base) & mask);
}

const V4_BLOCKED = [
  "0.0.0.0/8", "10.0.0.0/8", "100.64.0.0/10", "127.0.0.0/8", "169.254.0.0/16",
  "172.16.0.0/12", "192.0.0.0/24", "192.0.2.0/24", "192.88.99.0/24", "192.168.0.0/16",
  "198.18.0.0/15", "198.51.100.0/24", "203.0.113.0/24", "224.0.0.0/4", "240.0.0.0/4",
];

function expandV6(ip: string): number[] | null {
  let s = ip.toLowerCase();
  const zone = s.indexOf("%");
  if (zone >= 0) s = s.slice(0, zone);
  // Embedded dotted IPv4 tail (e.g. ::ffff:127.0.0.1)
  const v4tail = s.match(/(\d+\.\d+\.\d+\.\d+)$/);
  if (v4tail) {
    const n = ipv4ToInt(v4tail[1]);
    s = s.slice(0, -v4tail[1].length) + `${(n >>> 16).toString(16)}:${(n & 0xffff).toString(16)}`;
  }
  const halves = s.split("::");
  if (halves.length > 2) return null;
  const head = halves[0] ? halves[0].split(":") : [];
  const tail = halves.length === 2 && halves[1] ? halves[1].split(":") : [];
  const fill = halves.length === 2 ? 8 - head.length - tail.length : 0;
  if (fill < 0) return null;
  const groups = [...head, ...Array(fill).fill("0"), ...tail].map((g) => Number.parseInt(g || "0", 16));
  if (groups.length !== 8 || groups.some((g) => !Number.isFinite(g) || g < 0 || g > 0xffff)) return null;
  return groups;
}

/** True if `ip` is NOT a globally routable unicast address. */
export function isPrivateAddress(ip: string): boolean {
  const fam = isIP(ip.split("%")[0]);
  if (fam === 4) return V4_BLOCKED.some((c) => inV4(ip, c));
  if (fam !== 6) return true; // unparseable -> treat as unsafe
  const g = expandV6(ip);
  if (!g) return true;
  if (g.every((x) => x === 0)) return true; // ::
  if (g.slice(0, 7).every((x) => x === 0) && g[7] === 1) return true; // ::1
  // IPv4-mapped (::ffff:a.b.c.d), IPv4-compatible (::a.b.c.d), NAT64 (64:ff9b::/96)
  const embedded = (hi: number, lo: number) =>
    `${hi >>> 8}.${hi & 0xff}.${lo >>> 8}.${lo & 0xff}`;
  if (g.slice(0, 5).every((x) => x === 0) && (g[5] === 0xffff || g[5] === 0)) {
    return isPrivateAddress(embedded(g[6], g[7]));
  }
  // IPv4-translated (SIIT, ::ffff:0:a.b.c.d/96)
  if (g.slice(0, 4).every((x) => x === 0) && g[4] === 0xffff && g[5] === 0) return isPrivateAddress(embedded(g[6], g[7]));
  if (g[0] === 0x64 && g[1] === 0xff9b) return isPrivateAddress(embedded(g[6], g[7]));
  if ((g[0] & 0xfe00) === 0xfc00) return true; // fc00::/7 ULA
  if ((g[0] & 0xffc0) === 0xfe80) return true; // fe80::/10 link-local
  if ((g[0] & 0xffc0) === 0xfec0) return true; // fec0::/10 site-local (deprecated)
  if ((g[0] & 0xff00) === 0xff00) return true; // multicast
  if (g[0] === 0x2001 && g[1] === 0x0db8) return true; // documentation
  if (g[0] === 0x2002) return isPrivateAddress(embedded(g[1], g[2])); // 6to4
  return false;
}

/** Validate URL syntax + resolved addresses. Throws on anything unsafe. */
export async function assertSafeUrl(raw: string): Promise<URL> {
  let u: URL;
  try {
    u = new URL(raw);
  } catch {
    throw new Error(`blocked URL (unparseable): ${raw}`);
  }
  if (u.protocol !== "https:") throw new Error(`blocked URL (HTTPS only): ${u.protocol}//${u.host}`);
  if (u.username || u.password) throw new Error("blocked URL (embedded credentials)");
  if (u.port && u.port !== "443") throw new Error(`blocked URL (non-default port ${u.port})`);
  const host = u.hostname.replace(/^\[|\]$/g, "");
  if (!host || host.toLowerCase() === "localhost" || host.toLowerCase().endsWith(".localhost")) {
    throw new Error(`blocked URL (loopback host ${host})`);
  }
  let addrs: string[];
  if (isIP(host)) {
    addrs = [host];
  } else {
    try {
      let timer: ReturnType<typeof setTimeout> | undefined;
      addrs = await Promise.race([
        lookupImpl(host),
        new Promise<never>((_, rej) => {
          timer = setTimeout(() => rej(new Error(`timeout after ${dnsTimeoutMs} ms`)), dnsTimeoutMs);
        }),
      ]).finally(() => clearTimeout(timer));
    } catch (err) {
      throw new Error(`DNS lookup failed for ${host}: ${err instanceof Error ? err.message : String(err)}`);
    }
  }
  if (addrs.length === 0) throw new Error(`DNS lookup returned no addresses for ${host}`);
  for (const a of addrs) {
    if (isPrivateAddress(a)) throw new Error(`blocked URL (private/loopback address ${a} for ${host})`);
  }
  return u;
}

export interface SafeFetchOptions {
  timeoutMs?: number;
  maxBytes?: number;
  accept?: string;
}

export interface SafeFetchResult {
  url: string;
  status: number;
  contentType: string;
  body: Uint8Array;
}

/** SSRF-safe GET with manual redirect handling and streaming size cap. */
export async function safeFetch(rawUrl: string, opts: SafeFetchOptions = {}): Promise<SafeFetchResult> {
  if (isOffline()) throw new OfflineError(rawUrl);
  const timeoutMs = opts.timeoutMs ?? API_TIMEOUT_MS;
  const maxBytes = opts.maxBytes ?? API_MAX_BYTES;
  const signal = AbortSignal.timeout(timeoutMs);

  let current = rawUrl;
  for (let hop = 0; hop <= MAX_REDIRECTS; hop++) {
    const u = await assertSafeUrl(current);
    let resp: Response;
    try {
      resp = await fetchImpl(u.toString(), {
        method: "GET",
        redirect: "manual",
        signal,
        headers: {
          "User-Agent": `${SERVER_NAME}/${SERVER_VERSION}`,
          Accept: opts.accept ?? "application/json, */*;q=0.5",
        },
      });
    } catch (err) {
      const name = err instanceof Error ? err.name : "";
      if (name === "TimeoutError" || name === "AbortError") {
        throw new Error(`timeout after ${timeoutMs} ms fetching ${u.host}${u.pathname}`);
      }
      throw new Error(`fetch failed for ${u.host}: ${err instanceof Error ? err.message : String(err)}`);
    }
    if (resp.status >= 300 && resp.status < 400) {
      const loc = resp.headers.get("location");
      try {
        await resp.body?.cancel();
      } catch {
        /* ignore */
      }
      if (!loc) throw new Error(`redirect ${resp.status} without Location from ${u.host}`);
      current = new URL(loc, u).toString();
      continue;
    }
    if (!resp.ok) {
      try {
        await resp.body?.cancel();
      } catch {
        /* ignore */
      }
      throw new Error(`HTTP ${resp.status} from ${u.host}${u.pathname}`);
    }
    const body = await readCapped(resp, maxBytes, signal, timeoutMs);
    return { url: u.toString(), status: resp.status, contentType: resp.headers.get("content-type") ?? "", body };
  }
  throw new Error(`too many redirects (> ${MAX_REDIRECTS}) for ${rawUrl}`);
}

async function readCapped(resp: Response, maxBytes: number, signal: AbortSignal, timeoutMs: number): Promise<Uint8Array> {
  const declared = Number.parseInt(resp.headers.get("content-length") ?? "", 10);
  if (Number.isFinite(declared) && declared > maxBytes) {
    try {
      await resp.body?.cancel();
    } catch {
      /* ignore */
    }
    throw new Error(`response too large (${declared} > ${maxBytes} bytes)`);
  }
  if (!resp.body) return new Uint8Array(0);
  const reader = resp.body.getReader();
  const chunks: Uint8Array[] = [];
  let total = 0;
  try {
    while (true) {
      if (signal.aborted) throw new Error(`timeout after ${timeoutMs} ms reading body`);
      const { done, value } = await reader.read();
      if (done) break;
      total += value.byteLength;
      if (total > maxBytes) throw new Error(`response too large (> ${maxBytes} bytes)`);
      chunks.push(value);
    }
  } catch (err) {
    try {
      await reader.cancel();
    } catch {
      /* ignore */
    }
    const name = err instanceof Error ? err.name : "";
    if (name === "TimeoutError" || name === "AbortError") throw new Error(`timeout after ${timeoutMs} ms reading body`);
    throw err;
  }
  const out = new Uint8Array(total);
  let off = 0;
  for (const c of chunks) {
    out.set(c, off);
    off += c.byteLength;
  }
  return out;
}

export async function safeFetchJson<T = unknown>(url: string, opts: SafeFetchOptions = {}): Promise<T> {
  const r = await safeFetch(url, { accept: "application/json", ...opts });
  const text = new TextDecoder().decode(r.body);
  try {
    return JSON.parse(text) as T;
  } catch {
    throw new Error(`invalid JSON from ${new URL(r.url).host}`);
  }
}
