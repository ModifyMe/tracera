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
import { type RequestOptions, request as httpsRequest } from "node:https";
import { isIP } from "node:net";

import { SERVER_NAME, SERVER_VERSION, isOffline } from "./config.ts";

export const API_TIMEOUT_MS = 10_000;
export const PDF_TIMEOUT_MS = 20_000;
export const PDF_MAX_BYTES = 15 * 1024 * 1024;
export const API_MAX_BYTES = 8 * 1024 * 1024;
const MAX_REDIRECTS = 5;
export const DNS_TIMEOUT_MS = 5_000;

export interface ValidatedUrl {
  url: URL;
  address: string;
  family: 4 | 6;
}

export type FetchImpl = (url: string, init: RequestInit, resolved?: ValidatedUrl) => Promise<Response>;
export type LookupImpl = (host: string) => Promise<string[]>;
export type HttpsRequestImpl = typeof httpsRequest;

const defaultLookup: LookupImpl = async (host) => {
  const res = await dnsLookup(host, { all: true, verbatim: true });
  return res.map((r) => r.address);
};

let customFetchImpl: FetchImpl | null = null;
let lookupImpl: LookupImpl = defaultLookup;
let httpsRequestImpl: HttpsRequestImpl = httpsRequest;

let dnsTimeoutMs = 5_000;

/** Test hook: swap the network layer (pass undefined to restore defaults). */
export function setNetworkHooks(
  hooks: { fetch?: FetchImpl; lookup?: LookupImpl; httpsRequest?: HttpsRequestImpl; dnsTimeoutMs?: number } | undefined
): void {
  customFetchImpl = hooks?.fetch ?? null;
  lookupImpl = hooks?.lookup ?? defaultLookup;
  httpsRequestImpl = hooks?.httpsRequest ?? httpsRequest;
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
  const embedded = (hi: number, lo: number) =>
    `${hi >>> 8}.${hi & 0xff}.${lo >>> 8}.${lo & 0xff}`;
  // IPv4-mapped (::ffff:a.b.c.d/96) — check embedded IPv4
  if (g.slice(0, 5).every((x) => x === 0) && g[5] === 0xffff) {
    return isPrivateAddress(embedded(g[6], g[7]));
  }
  // Well-known NAT64 prefix (64:ff9b::/96) — check embedded IPv4; local-use 64:ff9b:1::/48 is blocked below
  if (g[0] === 0x0064 && g[1] === 0xff9b && g[2] === 0 && g[3] === 0 && g[4] === 0 && g[5] === 0) {
    return isPrivateAddress(embedded(g[6], g[7]));
  }
  // Explicit IANA special-use non-global ranges (also covered by 2000::/3 check below):
  // ::/96 (IPv4-compatible), ::ffff:0:0/96 (SIIT), 64:ff9b:1::/48 (local-use NAT64),
  // 100::/64 (discard-only), fc00::/7 (ULA), fe80::/10 (link-local), fec0::/10 (site-local), ff00::/8 (multicast)
  if ((g[0] & 0xe000) !== 0x2000) return true; // enforce global unicast 2000::/3
  // IANA special-purpose ranges inside 2000::/3:
  if (g[0] === 0x2001 && g[1] === 0x0000) return true; // 2001::/32 Teredo
  if (g[0] === 0x2001 && g[1] === 0x0001 && g[2] === 0x0000) return true; // 2001:1::/48 PCP/TURN/DNS-SD anycast
  if (g[0] === 0x2001 && g[1] === 0x0002 && g[2] === 0x0000) return true; // 2001:2::/48 Benchmarking
  if (g[0] === 0x2001 && g[1] === 0x0003) return true; // 2001:3::/32 AMT
  if (g[0] === 0x2001 && g[1] === 0x0004 && g[2] === 0x0112) return true; // 2001:4:112::/48 AS112-v6
  if (g[0] === 0x2001 && (g[1] & 0xfff0) === 0x0010) return true; // 2001:10::/28 ORCHID
  if (g[0] === 0x2001 && (g[1] & 0xfff0) === 0x0020) return true; // 2001:20::/28 ORCHIDv2
  if (g[0] === 0x2001 && (g[1] & 0xfff0) === 0x0030) return true; // 2001:30::/28 Drone Remote ID
  if (g[0] === 0x2001 && g[1] === 0x0db8) return true; // 2001:db8::/32 Documentation
  if (g[0] === 0x2002) return isPrivateAddress(embedded(g[1], g[2])); // 2002::/16 6to4
  if (g[0] === 0x2620 && g[1] === 0x004f && g[2] === 0x8000) return true; // 2620:4f:8000::/48 AS112 direct delegation
  if (g[0] === 0x3fff && (g[1] & 0xf000) === 0x0000) return true; // 3fff::/20 Documentation (RFC 9637)
  return false;
}

/** Validate URL syntax + resolved addresses, returning the validated URL and pinned IP. Throws on anything unsafe. */
export async function assertSafeUrl(raw: string): Promise<ValidatedUrl> {
  let u: URL;
  try {
    u = new URL(raw);
  } catch {
    throw new Error(`blocked URL (unparseable): ${raw}`);
  }
  if (u.protocol !== "https:") throw new Error(`blocked URL (HTTPS only): ${u.protocol}//${u.host}`);
  if (u.username || u.password) throw new Error("blocked URL (embedded credentials)");
  if (u.port && u.port !== "443") throw new Error(`blocked URL (non-default port ${u.port})`);
  const rawHost = u.hostname.replace(/^\[|\]$/g, "");
  const host = rawHost.replace(/\.+$/, "").toLowerCase();
  if (
    !host ||
    host === "localhost" ||
    host.endsWith(".localhost") ||
    host.endsWith(".local") ||
    host.endsWith(".internal")
  ) {
    throw new Error(`blocked URL (loopback/local host ${rawHost})`);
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
  const address = addrs[0];
  const fam = isIP(address.split("%")[0]);
  if (fam !== 4 && fam !== 6) {
    throw new Error(`blocked URL (unrecognized resolved address ${address} for ${host})`);
  }
  return { url: u, address, family: fam };
}

/**
 * Perform an HTTPS request strictly pinned to the pre-validated IP address
 * (no second OS DNS lookup, full TLS SNI + certificate verification for the original host).
 */
export function pinnedHttpsFetch(validated: ValidatedUrl, init: RequestInit): Promise<Response> {
  const { url: u, address, family } = validated;
  const rawHost = u.hostname.replace(/^\[|\]$/g, "");
  const host = rawHost.replace(/\.+$/, "");
  const signal = init.signal ?? undefined;
  const reqHeaders: Record<string, string> = {};
  if (init.headers) {
    const h = new Headers(init.headers);
    h.forEach((v, k) => {
      reqHeaders[k] = v;
    });
  }
  const opts: RequestOptions = {
    protocol: "https:",
    hostname: host,
    port: 443,
    path: `${u.pathname}${u.search}`,
    method: init.method ?? "GET",
    headers: reqHeaders,
    agent: false,
    servername: isIP(host) ? undefined : host,
    lookup: (_h, lookupOpts, cb) => {
      const fn = typeof lookupOpts === "function" ? lookupOpts : cb;
      const all = typeof lookupOpts === "object" && lookupOpts !== null && "all" in lookupOpts && Boolean(lookupOpts.all);
      if (all) {
        (fn as (err: NodeJS.ErrnoException | null, addresses: Array<{ address: string; family: number }>) => void)(null, [
          { address, family },
        ]);
      } else {
        (fn as (err: NodeJS.ErrnoException | null, address: string, family: number) => void)(null, address, family);
      }
    },
  };
  return new Promise<Response>((resolve, reject) => {
    let settled = false;
    const fail = (e: unknown) => {
      if (settled) return;
      settled = true;
      signal?.removeEventListener("abort", onAbort);
      reject(e);
    };
    const abortErr = () => {
      if (signal?.reason instanceof Error) return signal.reason;
      return Object.assign(new Error("aborted"), { name: "AbortError" });
    };
    if (signal?.aborted) {
      fail(abortErr());
      return;
    }
    const req = httpsRequestImpl(opts, (res) => {
      if (settled) {
        res.destroy();
        return;
      }
      const status = res.statusCode ?? 500;
      if (status < 200 || status > 599) {
        res.destroy();
        fail(new Error(`invalid HTTP status ${status}`));
        return;
      }
      const headers = new Headers();
      for (const [k, v] of Object.entries(res.headers)) {
        if (Array.isArray(v)) {
          for (const item of v) headers.append(k, item);
        } else if (v !== undefined) {
          headers.set(k, v);
        }
      }
      const nullBody = status === 204 || status === 205 || status === 304;
      if (nullBody) {
        settled = true;
        signal?.removeEventListener("abort", onAbort);
        res.resume();
        resolve(new Response(null, { status, headers }));
        return;
      }
      let closed = false;
      let streamCtrl: ReadableStreamDefaultController<Uint8Array> | null = null;
      const onBodyAbort = () => {
        if (closed) return;
        closed = true;
        const err = abortErr();
        res.destroy();
        req.destroy();
        try {
          streamCtrl?.error(err);
        } catch {
          /* ignore */
        }
      };
      signal?.removeEventListener("abort", onAbort);
      signal?.addEventListener("abort", onBodyAbort, { once: true });
      const stream = new ReadableStream<Uint8Array>({
        start(ctrl) {
          streamCtrl = ctrl;
          res.on("data", (chunk: Buffer | Uint8Array) => {
            if (closed) return;
            ctrl.enqueue(new Uint8Array(chunk.buffer, chunk.byteOffset, chunk.byteLength));
            if (ctrl.desiredSize !== null && ctrl.desiredSize <= 0) res.pause();
          });
          res.on("end", () => {
            if (closed) return;
            closed = true;
            signal?.removeEventListener("abort", onBodyAbort);
            ctrl.close();
          });
          res.on("error", (err) => {
            if (closed) return;
            closed = true;
            signal?.removeEventListener("abort", onBodyAbort);
            ctrl.error(err);
          });
          res.on("close", () => {
            if (closed) return;
            closed = true;
            signal?.removeEventListener("abort", onBodyAbort);
            if (res.complete) ctrl.close();
            else ctrl.error(new Error("connection closed prematurely"));
          });
        },
        pull() {
          if (!closed) res.resume();
        },
        cancel() {
          closed = true;
          signal?.removeEventListener("abort", onBodyAbort);
          res.destroy();
          req.destroy();
        },
      });
      settled = true;
      resolve(new Response(stream, { status, headers }));
    });
    const onAbort = () => {
      const err = abortErr();
      req.destroy();
      fail(err);
    };
    signal?.addEventListener("abort", onAbort, { once: true });
    req.on("error", (err) => {
      fail(signal?.aborted ? abortErr() : err);
    });
    req.end();
  });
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

/** SSRF-safe GET with pinned IP connection, manual redirect handling, and streaming size cap. */
export async function safeFetch(rawUrl: string, opts: SafeFetchOptions = {}): Promise<SafeFetchResult> {
  if (isOffline()) throw new OfflineError(rawUrl);
  const timeoutMs = opts.timeoutMs ?? API_TIMEOUT_MS;
  const maxBytes = opts.maxBytes ?? API_MAX_BYTES;
  const signal = AbortSignal.timeout(timeoutMs);

  let current = rawUrl;
  for (let hop = 0; hop <= MAX_REDIRECTS; hop++) {
    const validated = await assertSafeUrl(current);
    const u = validated.url;
    const init: RequestInit = {
      method: "GET",
      redirect: "manual",
      signal,
      headers: {
        "User-Agent": `${SERVER_NAME}/${SERVER_VERSION}`,
        Accept: opts.accept ?? "application/json, */*;q=0.5",
      },
    };
    let resp: Response;
    try {
      resp = customFetchImpl ? await customFetchImpl(u.toString(), init, validated) : await pinnedHttpsFetch(validated, init);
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
