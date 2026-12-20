// Node/ESM compatible entry mirroring src/index.ts without TypeScript syntax.
import { spawn, spawnSync } from "node:child_process";
import { resolveTraceraBinary } from "../bin/tracera.mjs";

export { resolveTraceraBinary };

export function runCli(args, stdin) {
  const bin = resolveTraceraBinary();
  const res = spawnSync(bin, args, {
    input: stdin,
    encoding: "utf8",
    maxBuffer: 16 * 1024 * 1024,
  });
  if (res.error) throw res.error;
  return { exitCode: res.status ?? 1, stdout: res.stdout ?? "", stderr: res.stderr ?? "" };
}

export function getSpec(topic) {
  const args =
    topic === "gbnf"
      ? ["spec", "--gbnf"]
      : topic && topic !== "core"
        ? ["spec", "--topic", topic]
        : ["spec"];
  const r = runCli(args);
  if (r.exitCode !== 0) throw new Error(r.stderr || r.stdout);
  return r.stdout;
}

function pushPluginFlags(args, opts = {}) {
  if (opts.allowPlugins?.length) args.push("--allow-plugins", opts.allowPlugins.join(","));
  if (opts.pluginDir) {
    for (const d of Array.isArray(opts.pluginDir) ? opts.pluginDir : [opts.pluginDir]) {
      args.push("--plugin-dir", d);
    }
  }
  if (opts.moduleDir) {
    for (const d of Array.isArray(opts.moduleDir) ? opts.moduleDir : [opts.moduleDir]) {
      args.push("--module-dir", d);
    }
  }
  if (opts.trustWorkspacePlugins) args.push("--trust-workspace-plugins");
  if (opts.allowPluginNet) args.push("--allow-plugin-net");
  if (opts.offline) args.push("--offline");
}

export function evalBoard(code, opts = {}) {
  const args = ["eval"];
  if (opts.strict) args.push("--strict");
  if (opts.forceExport) args.push("--force-export");
  if (opts.critique) args.push("--critique");
  if (opts.rules) args.push("--rules", opts.rules);
  pushPluginFlags(args, opts);
  if (opts.out) args.push("--out", opts.out);
  if (opts.kicad) args.push("--kicad", opts.kicad);
  if (opts.schematic) args.push("--schematic", opts.schematic);
  if (opts.kicadSch) args.push("--kicad-sch", opts.kicadSch);
  if (opts.spice) args.push("--spice", opts.spice);
  if (opts.bom) args.push("--bom", opts.bom);
  if (opts.cpl) args.push("--cpl", opts.cpl);
  if (opts.render) args.push("--render", opts.render);
  if (opts.draw) args.push("--draw", opts.draw);
  if (opts.gltf) args.push("--gltf", opts.gltf);
  if (opts.step) args.push("--step", opts.step);
  if (opts.export) {
    for (const e of Array.isArray(opts.export) ? opts.export : [opts.export]) {
      args.push("--export", e);
    }
  }
  if (opts.view) args.push("--view", opts.view);
  return runCli(args, code);
}

export function lintBoard(code) {
  const r = runCli(["lint", "--json"], code);
  if (!r.stdout.trim()) throw new Error(r.stderr || `tracera lint failed (${r.exitCode})`);
  return JSON.parse(r.stdout);
}

export function lintKicadFile(kicadPcbPath, rules) {
  const args = ["lint", "--json"];
  if (rules) args.push("--rules", rules);
  args.push("--", kicadPcbPath);
  const r = runCli(args);
  if (!r.stdout.trim()) throw new Error(r.stderr || `tracera lint failed (${r.exitCode})`);
  return JSON.parse(r.stdout);
}

export function renderKicadFile(kicadPcbPath, outPngPath, view = "both", rules) {
  const args = ["render", "--view", view];
  if (rules) args.push("--rules", rules);
  args.push("--", kicadPcbPath, outPngPath);
  return runCli(args);
}

export class TraceraSession {
  constructor(opts) {
    const bin = resolveTraceraBinary();
    const args = ["mcp"];
    if (opts?.root) args.push("--root", opts.root);
    if (opts?.logPath) args.push("--log", opts.logPath);
    pushPluginFlags(args, opts);
    this.closedPromise = new Promise((resolve) => {
      this._resolveClosed = resolve;
    });
    this.proc = spawn(bin, args, { stdio: ["pipe", "pipe", "pipe"] });
    this.nextId = 1;
    this.buf = "";
    this.pending = new Map();
    this.closed = false;
    this.proc.stdout?.setEncoding("utf8");
    this.proc.stdout?.on("data", (c) => this._onData(c));
    this.proc.stderr?.resume();
    this.proc.on("error", (err) => {
      this._failAll(err);
      this._resolveClosed();
    });
    this.proc.stdin?.on("error", (err) => {
      this._failAll(err);
    });
    this.proc.on("close", (code, signal) => {
      this._failAll(
        new Error(`tracera mcp closed unexpectedly (code=${code}, signal=${signal ?? "none"})`)
      );
      this._resolveClosed();
    });
  }

  _failAll(err) {
    this.closed = true;
    for (const p of this.pending.values()) p.reject(err);
    this.pending.clear();
  }

  static async open(opts) {
    const s = new TraceraSession(opts);
    try {
      await s._rpc("initialize", {
        protocolVersion: "2024-11-05",
        capabilities: {},
        clientInfo: { name: "tracera-js-sdk", version: "2.6.0" },
      });
    } catch (err) {
      await s.close().catch(() => {});
      throw err;
    }
    return s;
  }

  _onData(chunk) {
    this.buf += chunk;
    let idx;
    while ((idx = this.buf.indexOf("\n")) !== -1) {
      const line = this.buf.slice(0, idx).trim();
      this.buf = this.buf.slice(idx + 1);
      if (!line) continue;
      let msg;
      try {
        msg = JSON.parse(line);
      } catch {
        continue;
      }
      if (typeof msg.id === "number" && this.pending.has(msg.id)) {
        const p = this.pending.get(msg.id);
        this.pending.delete(msg.id);
        if (msg.error) p.reject(new Error(msg.error.message));
        else p.resolve(msg.result);
      }
    }
  }

  _rpc(method, params) {
    if (this.closed || !this.proc.stdin) return Promise.reject(new Error("TraceraSession is closed"));
    const id = this.nextId++;
    const payload = JSON.stringify({ jsonrpc: "2.0", id, method, params: params ?? {} }) + "\n";
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject });
      this.proc.stdin.write(payload, (err) => {
        if (err && this.pending.has(id)) {
          this.pending.delete(id);
          reject(err);
        }
      });
    });
  }

  async _call(name, args) {
    const res = await this._rpc("tools/call", { name, arguments: args });
    return { text: res?.content?.[0]?.text ?? "", isError: Boolean(res?.isError) };
  }

  eval(code, opts = {}) {
    return this._call("eval", { code, ...opts });
  }
  inspect(opts = {}) {
    return this._call("inspect", opts);
  }
  tx(action, tag) {
    return this._call("tx", tag ? { action, tag } : { action });
  }
  export(paths, opts = {}) {
    return this._call("export", { paths, ...opts });
  }
  async close() {
    if (this.closed) {
      await this.closedPromise;
      return;
    }
    this._failAll(new Error("TraceraSession closed"));
    this.proc.stdin?.end();
    this.proc.kill();
    let timer;
    const killFallback = new Promise((resolve) => {
      timer = setTimeout(() => {
        try {
          this.proc.kill("SIGKILL");
        } catch {
          // already dead
        }
        resolve();
      }, 2000);
      timer?.unref?.();
    });
    await Promise.race([this.closedPromise, killFallback]);
    if (timer !== undefined) clearTimeout(timer);
  }
  async [Symbol.asyncDispose]() {
    await this.close();
  }
}
