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
  | "footprints"
  | "routing"
  | "assembly"
  | "rules"
  | "schematic"
  | "plugins";
export type TxAction = "checkpoint" | "rollback" | "undo" | "reset";

export type {
  BoardIrV1,
  ComponentSpec,
  PluginExportFile,
  PluginTransformResult,
  PluginViolation,
  TraceraPluginManifest,
} from "./plugin.d.ts";

export interface EvalOptions {
  strict?: boolean;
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

export interface SessionEvalOptions {
  strict?: boolean;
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

export function resolveTraceraBinary(): string;
export function runCli(args: string[], stdin?: string): CliResult;
export function getSpec(topic?: SpecTopic | "gbnf"): string;
export function evalBoard(code: string, opts?: EvalOptions): CliResult;
export function lintBoard(code: string): LintReport;
export function lintKicadFile(kicadPcbPath: string, rules?: string): LintReport;
export function renderKicadFile(
  kicadPcbPath: string,
  outPngPath: string,
  view?: RenderView,
  rules?: string
): CliResult;

export class TraceraSession {
  static open(opts?: { root?: string; logPath?: string }): Promise<TraceraSession>;
  eval(code: string, opts?: SessionEvalOptions): Promise<ToolCallResult>;
  inspect(opts?: SessionInspectOptions): Promise<ToolCallResult>;
  tx(action: TxAction, tag?: string): Promise<ToolCallResult>;
  export(paths: string[], opts?: { view?: RenderView; strict?: boolean }): Promise<ToolCallResult>;
  close(): Promise<void>;
  [Symbol.asyncDispose](): Promise<void>;
}
