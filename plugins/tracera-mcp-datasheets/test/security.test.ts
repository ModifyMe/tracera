import { afterEach, beforeEach, describe, expect, test } from "bun:test";
import { EventEmitter } from "node:events";
import { existsSync, mkdirSync, readdirSync, symlinkSync, writeFileSync } from "node:fs";
import type { ClientRequest, IncomingMessage, RequestOptions } from "node:https";
import { join } from "node:path";

import { assertSafeKey, atomicWrite, normalizeLcsc, safeJoin } from "../src/cache.ts";
import { OfflineError, assertSafeUrl, isPrivateAddress, safeFetch, setNetworkHooks } from "../src/net.ts";
import { PUBLIC_LOOKUP, type Sandbox, forbidNetwork, sandbox } from "./helpers.ts";

let sb: Sandbox;
beforeEach(() => {
  sb = sandbox();
});
afterEach(() => sb.restore());

describe("isPrivateAddress", () => {
  test.each([
    "127.0.0.1", "127.255.0.9", "10.1.2.3", "172.16.0.1", "172.31.255.255", "192.168.1.1",
    "169.254.169.254", "100.64.0.1", "0.0.0.0", "224.0.0.1", "255.255.255.255",
    "::1", "::", "fe80::1", "fc00::1", "fd12:3456::1", "ff02::1", "::ffff:127.0.0.1",
    "::ffff:10.0.0.1", "::ffff:7f00:1", "64:ff9b::a00:1", "2002:c0a8:0101::1", "not-an-ip",
    // R3-D1: IANA special-use IPv6 ranges
    "100::1", "64:ff9b:1::1", "64:ff9b:1::8.8.8.8", "2001::1", "2001:2::1",
    "2001:10::1", "2001:20::1", "2001:db8::1", "3fff::1",
    // R4-A P2 #2: PCP/TURN/DNS-SD anycast (2001:1::/48) & AS112 direct delegation (2620:4f:8000::/48)
    "2001:1::1", "2001:1::2", "2001:1:0:ffff::1", "2620:4f:8000::1", "2620:4f:8000:abcd::42",
  ])("blocks %s", (ip) => expect(isPrivateAddress(ip)).toBe(true));

  test.each([
    "93.184.216.34", "8.8.8.8", "172.32.0.1", "2606:4700::1111", "::ffff:8.8.8.8",
    "2001:1:1::1", "2620:4f:8001::1",
  ])("allows %s", (ip) =>
    expect(isPrivateAddress(ip)).toBe(false)
  );
});

describe("assertSafeUrl", () => {
  test("rejects non-HTTPS, credentials, odd ports, localhost, private literals", async () => {
    setNetworkHooks({ lookup: PUBLIC_LOOKUP });
    for (const u of [
      "http://datasheet.lcsc.com/x.pdf",
      "file:///etc/passwd",
      "ftp://example.com/x",
      "https://user:pw@example.com/x",
      "https://example.com:8443/x",
      "https://localhost/x",
      "https://localhost./x",
      "https://foo.localhost/x",
      "https://foo.localhost./x",
      "https://printer.local/x",
      "https://printer.local./x",
      "https://metadata.google.internal/x",
      "https://metadata.google.internal./x",
      "https://127.0.0.1/x",
      "https://[::1]/x",
      "https://[100::1]/x",
      "https://[2001::1]/x",
      "https://[2001:2::1]/x",
      "https://[2001:10::1]/x",
      "https://[2001:20::1]/x",
      "https://169.254.169.254/latest/meta-data",
      "https://[::ffff:127.0.0.1]/x",
      "not a url",
    ]) {
      await expect(assertSafeUrl(u)).rejects.toThrow(/blocked|unparseable/);
    }
  });

  test("rejects hostnames that resolve to private addresses (any of them)", async () => {
    setNetworkHooks({ lookup: async () => ["93.184.216.34", "10.0.0.7"] });
    await expect(assertSafeUrl("https://evil.example.com/x.pdf")).rejects.toThrow(/private\/loopback address 10\.0\.0\.7/);
  });

  test("accepts public HTTPS and returns validated URL + pinned IP", async () => {
    setNetworkHooks({ lookup: PUBLIC_LOOKUP });
    const validated = await assertSafeUrl("https://datasheet.lcsc.com/a.pdf?productCode=C1");
    expect(validated.url.hostname).toBe("datasheet.lcsc.com");
    expect(validated.address).toBe("93.184.216.34");
    expect(validated.family).toBe(4);
  });
});

describe("safeFetch", () => {
  test("re-validates every redirect hop (redirect to internal host is blocked)", async () => {
    const seen: string[] = [];
    setNetworkHooks({
      lookup: async (h) => (h === "internal.corp" ? ["192.168.0.10"] : ["93.184.216.34"]),
      fetch: async (url) => {
        seen.push(url);
        return new Response(null, { status: 302, headers: { location: "https://internal.corp/admin" } });
      },
    });
    await expect(safeFetch("https://public.example.com/x")).rejects.toThrow(/private\/loopback address 192\.168\.0\.10/);
    expect(seen).toEqual(["https://public.example.com/x"]);
  });

  test("redirect to http:// is blocked", async () => {
    setNetworkHooks({
      lookup: PUBLIC_LOOKUP,
      fetch: async () => new Response(null, { status: 301, headers: { location: "http://public.example.com/x" } }),
    });
    await expect(safeFetch("https://public.example.com/x")).rejects.toThrow(/HTTPS only/);
  });

  test("redirect loops are capped", async () => {
    setNetworkHooks({
      lookup: PUBLIC_LOOKUP,
      fetch: async (url) => new Response(null, { status: 302, headers: { location: `${url}x` } }),
    });
    await expect(safeFetch("https://public.example.com/x")).rejects.toThrow(/too many redirects/);
  });

  test("streaming size cap is enforced without Content-Length", async () => {
    setNetworkHooks({
      lookup: PUBLIC_LOOKUP,
      fetch: async () => {
        let n = 0;
        const stream = new ReadableStream<Uint8Array>({
          pull(ctrl) {
            if (n++ > 100) return ctrl.close();
            ctrl.enqueue(new Uint8Array(1024));
          },
        });
        return new Response(stream, { status: 200 });
      },
    });
    await expect(safeFetch("https://public.example.com/big.pdf", { maxBytes: 10 * 1024 })).rejects.toThrow(/too large/);
  });

  test("declared oversize Content-Length is rejected early", async () => {
    setNetworkHooks({
      lookup: PUBLIC_LOOKUP,
      fetch: async () => new Response("x", { status: 200, headers: { "content-length": String(16 * 1024 * 1024) } }),
    });
    await expect(safeFetch("https://public.example.com/big.pdf", { maxBytes: 15 * 1024 * 1024 })).rejects.toThrow(/too large/);
  });

  test("per-request timeout", async () => {
    setNetworkHooks({
      lookup: PUBLIC_LOOKUP,
      fetch: (_url, init) =>
        new Promise((_res, rej) => {
          init.signal?.addEventListener("abort", () => rej(Object.assign(new Error("aborted"), { name: "TimeoutError" })));
        }),
    });
    await expect(safeFetch("https://public.example.com/slow", { timeoutMs: 50 })).rejects.toThrow(/timeout after 50 ms/);
  });

  test("TRACERA_OFFLINE=1 never touches the network", async () => {
    process.env.TRACERA_OFFLINE = "1";
    const net = forbidNetwork();
    await expect(safeFetch("https://public.example.com/x")).rejects.toBeInstanceOf(OfflineError);
    expect(net.calls).toEqual([]);
  });

  test("HTTP errors are surfaced", async () => {
    setNetworkHooks({ lookup: PUBLIC_LOOKUP, fetch: async () => new Response("nope", { status: 404 }) });
    await expect(safeFetch("https://public.example.com/x")).rejects.toThrow(/HTTP 404/);
  });

  test("R3-D1: pins pre-validated IP on real HTTPS path (zero second DNS lookup, TLS SNI preserved)", async () => {
    const dnsCalls: string[] = [];
    const seenOpts: Array<{
      hostname: string | null | undefined;
      servername: unknown;
      agent: unknown;
      pinnedSingle: { address: string; family: number };
      pinnedAll: Array<{ address: string; family: number }>;
    }> = [];

    // Rebinding DNS: 1st call for host A returns public IP, 2nd call for host B returns another public IP,
    // any extra/rebound lookup would return 127.0.0.1.
    setNetworkHooks({
      lookup: async (host) => {
        dnsCalls.push(host);
        if (host === "hop1.example.test" && dnsCalls.filter((h) => h === host).length === 1) return ["93.184.216.34"];
        if (host === "hop2.example.test" && dnsCalls.filter((h) => h === host).length === 1) return ["2606:4700::1111"];
        return ["127.0.0.1"];
      },
      httpsRequest: ((opts: RequestOptions, cb?: (res: IncomingMessage) => void) => {
        const lookup = opts.lookup as (
          h: string,
          o: { all?: boolean },
          fn: (err: Error | null, a: unknown, fam?: number) => void
        ) => void;
        let pinnedSingle = { address: "", family: 0 };
        let pinnedAll: Array<{ address: string; family: number }> = [];
        lookup(String(opts.hostname), {}, (_e, a, fam) => {
          pinnedSingle = { address: String(a), family: Number(fam) };
        });
        lookup(String(opts.hostname), { all: true }, (_e, list) => {
          pinnedAll = list as Array<{ address: string; family: number }>;
        });
        seenOpts.push({
          hostname: opts.hostname,
          servername: (opts as Record<string, unknown>).servername,
          agent: opts.agent,
          pinnedSingle,
          pinnedAll,
        });

        const req = Object.assign(new EventEmitter(), {
          end() {
            const res = Object.assign(new EventEmitter(), {
              statusCode: opts.hostname === "hop1.example.test" ? 302 : 200,
              headers:
                opts.hostname === "hop1.example.test"
                  ? { location: "https://hop2.example.test/final.json" }
                  : { "content-type": "application/json" },
              complete: true,
              pause() {},
              resume() {},
              destroy() {},
            }) as unknown as IncomingMessage;
            queueMicrotask(() => {
              cb?.(res);
              if (opts.hostname === "hop2.example.test") {
                res.emit("data", Buffer.from('{"ok":true}'));
              }
              res.emit("end");
            });
          },
          destroy() {},
        });
        return req as unknown as ClientRequest;
      }) as typeof import("node:https").request,
    });

    const r = await safeFetch("https://hop1.example.test/start");
    expect(r.status).toBe(200);
    expect(new TextDecoder().decode(r.body)).toBe('{"ok":true}');
    // Strictly ONE DNS lookup per redirect hop (zero second DNS lookup inside the transport).
    expect(dnsCalls).toEqual(["hop1.example.test", "hop2.example.test"]);
    expect(seenOpts).toEqual([
      {
        hostname: "hop1.example.test",
        servername: "hop1.example.test",
        agent: false,
        pinnedSingle: { address: "93.184.216.34", family: 4 },
        pinnedAll: [{ address: "93.184.216.34", family: 4 }],
      },
      {
        hostname: "hop2.example.test",
        servername: "hop2.example.test",
        agent: false,
        pinnedSingle: { address: "2606:4700::1111", family: 6 },
        pinnedAll: [{ address: "2606:4700::1111", family: 6 }],
      },
    ]);
  });

  test("R3-D1: redirect back to DNS-rebinding host is blocked on the second hop", async () => {
    let calls = 0;
    setNetworkHooks({
      lookup: async () => (++calls === 1 ? ["93.184.216.34"] : ["127.0.0.1"]),
      fetch: async () => new Response(null, { status: 302, headers: { location: "https://rebind.example.test/secret" } }),
    });
    await expect(safeFetch("https://rebind.example.test/start")).rejects.toThrow(/private\/loopback address 127\.0\.0\.1/);
    expect(calls).toBe(2);
  });
});

describe("cache path safety", () => {
  test("LCSC codes are strictly validated", () => {
    expect(normalizeLcsc("lcsc:c9864")).toBe("C9864");
    expect(normalizeLcsc(" C6186 ")).toBe("C6186");
    for (const bad of ["../C1", "C1/../../x", "C", "C12345678901234", "X123", "C12a", "", "C1\u0000"]) {
      expect(() => normalizeLcsc(bad)).toThrow(/invalid LCSC/);
    }
  });

  test("safeJoin / assertSafeKey reject traversal", () => {
    expect(() => assertSafeKey("..")).toThrow();
    expect(() => assertSafeKey("../x")).toThrow();
    expect(() => assertSafeKey(".hidden")).toThrow();
    expect(() => assertSafeKey("a/b")).toThrow();
    expect(() => safeJoin(sb.root, "lcsc", "..", "x")).toThrow();
    expect(safeJoin(sb.root, "lcsc", "C1.json")).toBe(join(sb.root, "lcsc", "C1.json"));
  });

  test("atomicWrite leaves no temp files and refuses symlink targets", () => {
    const p = join(sb.root, "a", "b", "file.json");
    atomicWrite(p, "{}");
    atomicWrite(p, '{"v":2}');
    expect(readdirSync(join(sb.root, "a", "b"))).toEqual(["file.json"]);
    const target = join(sb.root, "victim.txt");
    writeFileSync(target, "keep");
    mkdirSync(join(sb.root, "s"), { recursive: true });
    const link = join(sb.root, "s", "link.json");
    symlinkSync(target, link);
    expect(() => atomicWrite(link, "pwned")).toThrow(/symlink/);
    expect(existsSync(target)).toBe(true);
  });
});
