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
  | "schematic"
  | "sch";
export type WasmSource = BufferSource | WebAssembly.Module | Response | URL | string;

export interface WasmViolation {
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

export interface WasmAirwire {
  net: string;
  ax_mm: string;
  ay_mm: string;
  bx_mm: string;
  by_mm: string;
}

export interface WasmPart {
  refdes: string;
  footprint: string;
  value: string;
  x_mm: string;
  y_mm: string;
  rot_deg: number;
  side: "top" | "bottom";
  dnp: boolean;
  pad_count: number;
  lcsc?: string;
}

export interface WasmNet {
  name: string;
  pad_count: number;
  length_mm: string;
  vias: number;
  unrouted: number;
}

export interface WasmEvalResult {
  status: "ok" | "fail_verify" | "error";
  mode?: "circuit" | "pcb";
  clean: boolean;
  summary: string;
  error?: string;
  width_mm?: string;
  height_mm?: string;
  layers?: number;
  stackup?: string;
  rules?: string;
  part_count: number;
  net_count: number;
  vias: number;
  tracks_mm?: string;
  erc_count: number;
  drc_count: number;
  unrouted_count: number;
  lint_count: number;
  erc: WasmViolation[];
  drc: WasmViolation[];
  lint: WasmViolation[];
  airwires: WasmAirwire[];
  parts: WasmPart[];
  nets: WasmNet[];
}

export type WasmTraceEventKind =
  | "begin"
  | "board"
  | "part"
  | "move"
  | "gone"
  | "net"
  | "pass"
  | "rip"
  | "route"
  | "commit"
  | "unrouted"
  | "pour"
  | "check"
  | "cut"
  | "end";

export interface WasmTraceEvent {
  n: number;
  t: WasmTraceEventKind | (string & {});
  line?: number;
  v?: number;
  rev?: number;
  source?: string;
  ok?: boolean;
  error?: string | null;
  ms?: number;
  board?: Record<string, unknown>;
  [key: string]: unknown;
}

export interface TraceraWasmExports extends WebAssembly.Exports {
  memory: WebAssembly.Memory;
  tracera_alloc: (len: number) => number;
  tracera_free: (ptr: number, len: number) => void;
  tracera_last_error?: () => bigint;
  tracera_eval_json: (srcPtr: number, srcLen: number) => bigint;
  tracera_lint_kicad_json: (
    pcbPtr: number,
    pcbLen: number,
    proPtr: number,
    proLen: number
  ) => bigint;
  tracera_render_png: (srcPtr: number, srcLen: number, viewCode: number) => bigint;
  tracera_render_svg: (srcPtr: number, srcLen: number) => bigint;
  tracera_export_gerber_zip: (srcPtr: number, srcLen: number) => bigint;
  tracera_export_gerber_zip_force?: (srcPtr: number, srcLen: number, force: number) => bigint;
  tracera_export_kicad_pcb: (srcPtr: number, srcLen: number) => bigint;
  tracera_render_schematic_svg?: (srcPtr: number, srcLen: number) => bigint;
  tracera_render_schematic_png?: (srcPtr: number, srcLen: number) => bigint;
  tracera_export_kicad_sch?: (srcPtr: number, srcLen: number) => bigint;
  tracera_export_spice?: (srcPtr: number, srcLen: number) => bigint;
  tracera_lint_kicad_sch_json?: (schPtr: number, schLen: number) => bigint;
  tracera_trace_json?: (srcPtr: number, srcLen: number) => bigint;
}

export interface TraceraWasm {
  evalJson(src: string): WasmEvalResult;
  traceJson(src: string): WasmTraceEvent[];
  lintKicadJson(kicadPcb: string, kicadPro?: string): WasmEvalResult;
  lintKicadSch(schSrc: string): WasmEvalResult;
  renderPng(src: string, view?: RenderView): Uint8Array;
  renderSvg(src: string): string;
  renderSchematicSvg(src: string): string;
  renderSchematicPng(src: string): Uint8Array;
  exportGerberZip(src: string, opts?: { force?: boolean }): Uint8Array;
  exportKicadPcb(src: string): string;
  exportKicadSch(src: string): string;
  exportSpice(src: string): string;
}

export function createTraceraWasm(instance: WebAssembly.Instance): TraceraWasm;
export function loadTraceraWasm(wasmBytesOrUrl: WasmSource): Promise<TraceraWasm>;
