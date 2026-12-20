// Zero-dependency Bun / Node TypeScript SDK wrapping the precompiled native Tracera binary (~1.8 MB).
// Supports both one-shot CLI calls and persistent warm `TraceraSession` over stdio MCP JSON-RPC.

import { spawn, spawnSync } from "node:child_process";
import { resolveTraceraBinary } from "../bin/tracera.mjs";

export { resolveTraceraBinary };

export type {
  BoardIrV1,
  ComponentIr,
  ComponentSpec,
  ComponentSpecPad,
  CopperLayerName,
  DesignRulesIr,
  DielectricLayerIr,
  LocalThermalViaIr,
  Model3dRefIr,
  NetIr,
  OutlineIr,
  PadIr,
  PanelIr,
  PluginCapability,
  PluginExportFile,
  PluginTransformResult,
  PluginViolation,
  PourIr,
  PtNm,
  RectNm,
  SilkPrimitiveIr,
  TrackIr,
  TraceraPluginManifest,
  TraceraPluginPermissions,
  ViaIr,
} from "./plugin.d.ts";

export type RenderView =
  | "both"
  | "layers"
  | "top"
  | "bottom"
  | "in1"
  | "in2"
  | "in3"
  | "in4"
  | "in5"
  | "in6"
  | "schematic";
export type SpecTopic =
  | "core"
  | "workflow"
  | "footprints"
  | "routing"
  | "assembly"
  | "rules"
  | "schematic"
  | "plugins";
export type TxAction = "checkpoint" | "rollback" | "undo" | "reset";

export interface PluginCliOptions {
  pluginDir?: string | string[];
  allowPlugins?: string[];
  moduleDir?: string | string[];
  trustWorkspacePlugins?: boolean;
  allowPluginNet?: boolean;
  offline?: boolean;
}

export interface EvalOptions extends PluginCliOptions {
  strict?: boolean;
  forceExport?: boolean;
  critique?: boolean;
  rules?: string;
  out?: string;
  kicad?: string;
  schematic?: string;
  kicadSch?: string;
  spice?: string;
  bom?: string;
  cpl?: string;
  render?: string;
  draw?: string;
  gltf?: string;
  step?: string;
  export?: string | string[];
  view?: RenderView;
}

export interface LintViolation {
  severity: "Error" | "Warning";
  kind: string;
  message: string;
  layer?: "top" | "bottom" | "in1" | "in2" | "in3" | "in4" | "in5" | "in6";
  pos?: { x_mm: string; y_mm: string };
  hint?: string;
  refdes?: string;
  pad_id?: string;
  net?: string;
  plugin_code?: string;
}

export interface LintReport {
  mode?: "circuit" | "pcb";
  clean: boolean;
  width_mm: string;
  height_mm: string;
  layers: number;
  stackup: string;
  rules: string;
  parts: number;
  nets: number;
  vias: number;
  tracks_mm: string;
  erc_count: number;
  drc_count: number;
  unrouted_count: number;
  lint_count: number;
  erc: LintViolation[];
  drc: LintViolation[];
  lint: LintViolation[];
  airwires: Array<{ net: string; ax_mm: string; ay_mm: string; bx_mm: string; by_mm: string }>;
  stale_exports?: string[];
}

export interface CliResult {
  exitCode: number;
  stdout: string;
  stderr: string;
}

export function runCli(args: string[], stdin?: string): CliResult {
  const bin = resolveTraceraBinary();
  const res = spawnSync(bin, args, {
    input: stdin,
    encoding: "utf8",
    maxBuffer: 16 * 1024 * 1024,
  });
  if (res.error) {
    throw res.error;
  }
  return {
    exitCode: res.status ?? 1,
    stdout: res.stdout ?? "",
    stderr: res.stderr ?? "",
  };
}

export function getSpec(topic?: SpecTopic | "gbnf"): string {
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

function pushPluginFlags(args: string[], opts: PluginCliOptions = {}): void {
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

export function evalBoard(code: string, opts: EvalOptions = {}): CliResult {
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

export function lintBoard(code: string): LintReport {
  const r = runCli(["lint", "--json"], code);
  if (!r.stdout.trim()) {
    throw new Error(r.stderr || `tracera lint failed with exit ${r.exitCode}`);
  }
  return JSON.parse(r.stdout) as LintReport;
}

export function lintKicadFile(kicadPcbPath: string, rules?: string): LintReport {
  const args = ["lint", "--json"];
  if (rules) args.push("--rules", rules);
  args.push("--", kicadPcbPath);
  const r = runCli(args);
  if (!r.stdout.trim()) {
    throw new Error(r.stderr || `tracera lint failed with exit ${r.exitCode}`);
  }
  return JSON.parse(r.stdout) as LintReport;
}

export function renderKicadFile(
  kicadPcbPath: string,
  outPngPath: string,
  view: RenderView = "both",
  rules?: string
): CliResult {
  const args = ["render", "--view", view];
  if (rules) args.push("--rules", rules);
  args.push("--", kicadPcbPath, outPngPath);
  return runCli(args);
}

export interface SessionEvalOptions {
  strict?: boolean;
  force_export?: boolean;
  out?: string[];
  view?: RenderView;
}

export interface SessionInspectOptions {
  view?: "parts" | "nets";
  part?: string;
  net?: string;
  lint?: boolean;
  topic?: SpecTopic;
}

export interface ToolCallResult {
  text: string;
  isError: boolean;
}

/**
 * Persistent warm Tracera session backed by a single `tracera mcp` stdio child process.
 * Zero per-turn startup overhead, full Arc-CoW transactional state, checkpoints, and undo.
 */
export class TraceraSession {
  private proc: ReturnType<typeof spawn>;
  private nextId = 1;
  private buf = "";
  private pending = new Map<
    number,
    { resolve: (v: unknown) => void; reject: (e: Error) => void }
  >();
  private closed = false;
  private closedPromise: Promise<void>;
  private resolveClosed!: () => void;

  private constructor(opts?: { root?: string; logPath?: string } & PluginCliOptions) {
    const bin = resolveTraceraBinary();
    const args = ["mcp"];
    if (opts?.root) args.push("--root", opts.root);
    if (opts?.logPath) args.push("--log", opts.logPath);
    pushPluginFlags(args, opts);
    this.closedPromise = new Promise<void>((resolve) => {
      this.resolveClosed = resolve;
    });
    this.proc = spawn(bin, args, { stdio: ["pipe", "pipe", "pipe"] });
    this.proc.stdout?.setEncoding("utf8");
    this.proc.stdout?.on("data", (chunk: string) => this.onData(chunk));
    this.proc.stderr?.resume();
    this.proc.on("error", (err) => {
      this.failAll(err);
      this.resolveClosed();
    });
    this.proc.stdin?.on("error", (err) => {
      this.failAll(err);
    });
    this.proc.on("close", (code, signal) => {
      this.failAll(
        new Error(`tracera mcp closed unexpectedly (code=${code}, signal=${signal ?? "none"})`)
      );
      this.resolveClosed();
    });
  }

  private failAll(err: Error) {
    this.closed = true;
    for (const p of this.pending.values()) p.reject(err);
    this.pending.clear();
  }

  static async open(
    opts?: { root?: string; logPath?: string } & PluginCliOptions
  ): Promise<TraceraSession> {
    const s = new TraceraSession(opts);
    try {
      await s.rpc("initialize", {
        protocolVersion: "2024-11-05",
        capabilities: {},
        clientInfo: { name: "tracera-bun-sdk", version: "2.6.0" },
      });
    } catch (err) {
      await s.close().catch(() => {});
      throw err;
    }
    return s;
  }

  private onData(chunk: string) {
    this.buf += chunk;
    let idx: number;
    while ((idx = this.buf.indexOf("\n")) !== -1) {
      const line = this.buf.slice(0, idx).trim();
      this.buf = this.buf.slice(idx + 1);
      if (!line) continue;
      let msg: { id?: number; result?: unknown; error?: { message: string } };
      try {
        msg = JSON.parse(line);
      } catch {
        continue;
      }
      if (typeof msg.id === "number") {
        const p = this.pending.get(msg.id);
        if (p) {
          this.pending.delete(msg.id);
          if (msg.error) p.reject(new Error(msg.error.message));
          else p.resolve(msg.result);
        }
      }
    }
  }

  private rpc(method: string, params?: Record<string, unknown>): Promise<unknown> {
    if (this.closed || !this.proc.stdin) {
      return Promise.reject(new Error("TraceraSession is closed"));
    }
    const id = this.nextId++;
    const payload = JSON.stringify({ jsonrpc: "2.0", id, method, params: params ?? {} }) + "\n";
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject });
      this.proc.stdin!.write(payload, (err) => {
        if (err) {
          const p = this.pending.get(id);
          if (p) {
            this.pending.delete(id);
            reject(err);
          }
        }
      });
    });
  }

  private async callTool(name: string, args: Record<string, unknown>): Promise<ToolCallResult> {
    const res = (await this.rpc("tools/call", { name, arguments: args })) as {
      content?: Array<{ text?: string }>;
      isError?: boolean;
    };
    const text = res?.content?.[0]?.text ?? "";
    return { text, isError: Boolean(res?.isError) };
  }

  async eval(code: string, opts: SessionEvalOptions = {}): Promise<ToolCallResult> {
    const args: Record<string, unknown> = { code };
    if (opts.strict !== undefined) args.strict = opts.strict;
    if (opts.force_export !== undefined) args.force_export = opts.force_export;
    if (opts.out) args.out = opts.out;
    if (opts.view) args.view = opts.view;
    return this.callTool("eval", args);
  }

  async inspect(opts: SessionInspectOptions = {}): Promise<ToolCallResult> {
    const args: Record<string, unknown> = {};
    if (opts.view) args.view = opts.view;
    if (opts.part) args.part = opts.part;
    if (opts.net) args.net = opts.net;
    if (opts.lint !== undefined) args.lint = opts.lint;
    if (opts.topic) args.topic = opts.topic;
    return this.callTool("inspect", args);
  }

  async tx(action: TxAction, tag?: string): Promise<ToolCallResult> {
    const args: Record<string, unknown> = { action };
    if (tag) args.tag = tag;
    return this.callTool("tx", args);
  }

  async export(
    paths: string[],
    opts: { view?: RenderView; strict?: boolean; force_export?: boolean } = {}
  ): Promise<ToolCallResult> {
    const args: Record<string, unknown> = { paths };
    if (opts.view) args.view = opts.view;
    if (opts.strict !== undefined) args.strict = opts.strict;
    if (opts.force_export !== undefined) args.force_export = opts.force_export;
    return this.callTool("export", args);
  }

  async close(): Promise<void> {
    if (this.closed) {
      await this.closedPromise;
      return;
    }
    this.failAll(new Error("TraceraSession closed"));
    this.proc.stdin?.end();
    this.proc.kill();
    let timer: ReturnType<typeof setTimeout> | undefined;
    const killFallback = new Promise<void>((resolve) => {
      timer = setTimeout(() => {
        try {
          this.proc.kill("SIGKILL");
        } catch {
          // already dead
        }
        resolve();
      }, 2000);
      if (timer && typeof timer === "object" && "unref" in timer) {
        (timer as { unref?: () => void }).unref?.();
      }
    });
    await Promise.race([this.closedPromise, killFallback]);
    if (timer !== undefined) clearTimeout(timer);
  }

  async [Symbol.asyncDispose](): Promise<void> {
    await this.close();
  }
}
