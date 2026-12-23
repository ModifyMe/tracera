// Zero-dependency Browser / Edge / Bun / Node TypeScript wrapper for `tracera-wasm`.
// Uses only standard WebAssembly + TextEncoder/TextDecoder APIs (zero wasm-bindgen glue).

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

const VIEW_CODES: Record<RenderView, number> = Object.assign(Object.create(null), {
  both: 0,
  layers: 1,
  top: 2,
  bottom: 3,
  in1: 4,
  in2: 5,
  schematic: 6,
  sch: 6,
  in3: 7,
  in4: 8,
  in5: 9,
  in6: 10,
});

const encoder = new TextEncoder();
const decoder = new TextDecoder("utf-8");

function viewToCode(view: RenderView): number {
  if (!Object.prototype.hasOwnProperty.call(VIEW_CODES, view)) {
    throw new Error(
      `Invalid RenderView '${String(view)}' (expected both|layers|top|bottom|in1..in6|schematic|sch)`
    );
  }
  return VIEW_CODES[view];
}

function isBufferSource(v: unknown): v is BufferSource {
  return v instanceof ArrayBuffer || ArrayBuffer.isView(v);
}

async function instantiateFromResponse(response: Response): Promise<WebAssembly.Instance> {
  if (!response.ok) {
    throw new Error(`Failed to fetch tracera_wasm.wasm (HTTP ${response.status})`);
  }
  const contentType = response.headers?.get("content-type") ?? "";
  if (
    typeof WebAssembly.instantiateStreaming === "function" &&
    contentType.includes("application/wasm")
  ) {
    const res = await WebAssembly.instantiateStreaming(response, {});
    return res.instance;
  }
  const bytes = await response.arrayBuffer();
  const res = await WebAssembly.instantiate(bytes, {});
  return res.instance;
}

/**
 * Wrap an already-instantiated `WebAssembly.Instance` exporting the Tracera linear-memory ABI.
 */
export function createTraceraWasm(instance: WebAssembly.Instance): TraceraWasm {
  const exports = instance.exports as unknown as TraceraWasmExports;
  if (!(exports.memory instanceof WebAssembly.Memory)) {
    throw new Error("Tracera WASM module does not export linear `memory`");
  }

  const allocUtf8 = (text: string): { ptr: number; len: number } => {
    const bytes = encoder.encode(text);
    const len = bytes.byteLength;
    if (len === 0) {
      return { ptr: 0, len: 0 };
    }
    const ptr = exports.tracera_alloc(len) >>> 0;
    if (ptr === 0) {
      throw new Error(`tracera_alloc(${len}) returned null`);
    }
    // Always construct a fresh view AFTER alloc in case `memory.grow()` detached prior views.
    new Uint8Array(exports.memory.buffer, ptr, len).set(bytes);
    return { ptr, len };
  };

  const freeBuf = (buf: { ptr: number; len: number }): void => {
    if (buf.ptr !== 0 && buf.len !== 0) {
      exports.tracera_free(buf.ptr, buf.len);
    }
  };

  const readAndFreePacked = (packed: bigint): Uint8Array => {
    const u64 = BigInt.asUintN(64, packed);
    if (u64 === 0n) {
      return new Uint8Array(0);
    }
    const ptr = Number(u64 >> 32n);
    const len = Number(u64 & 0xffffffffn);
    try {
      // Copy out of linear memory BEFORE freeing the allocation.
      return new Uint8Array(exports.memory.buffer, ptr, len).slice();
    } finally {
      exports.tracera_free(ptr, len);
    }
  };

  const readLastError = (fallback: string): string => {
    if (typeof exports.tracera_last_error !== "function") {
      return fallback;
    }
    const packed = exports.tracera_last_error();
    const bytes = readAndFreePacked(packed);
    if (bytes.byteLength === 0) {
      return fallback;
    }
    return decoder.decode(bytes);
  };

  const callArtifact = (
    src: string,
    opName: string,
    invoke: (ptr: number, len: number) => bigint
  ): Uint8Array => {
    const inBuf = allocUtf8(src);
    let packed: bigint;
    try {
      packed = invoke(inBuf.ptr, inBuf.len);
    } finally {
      freeBuf(inBuf);
    }
    if (BigInt.asUintN(64, packed) === 0n) {
      throw new Error(readLastError(`Tracera WASM ${opName} failed`));
    }
    return readAndFreePacked(packed);
  };

  const requireExport = <T extends (...args: never[]) => unknown>(
    fn: T | undefined,
    name: string,
    since = "v1.4+"
  ): T => {
    if (typeof fn !== "function") {
      throw new Error(
        `Tracera WASM binary does not export '${name}' (requires tracera-wasm ${since})`
      );
    }
    return fn;
  };

  return {
    evalJson(src: string): WasmEvalResult {
      const inBuf = allocUtf8(src);
      let packed: bigint;
      try {
        packed = exports.tracera_eval_json(inBuf.ptr, inBuf.len);
      } finally {
        freeBuf(inBuf);
      }
      if (BigInt.asUintN(64, packed) === 0n) {
        throw new Error(readLastError("Tracera WASM evalJson failed"));
      }
      const out = readAndFreePacked(packed);
      return JSON.parse(decoder.decode(out)) as WasmEvalResult;
    },

    traceJson(src: string): WasmTraceEvent[] {
      const fn = requireExport(
        exports.tracera_trace_json,
        "tracera_trace_json",
        "with trace support"
      );
      const inBuf = allocUtf8(src);
      let packed: bigint;
      try {
        packed = fn(inBuf.ptr, inBuf.len);
      } finally {
        freeBuf(inBuf);
      }
      if (BigInt.asUintN(64, packed) === 0n) {
        throw new Error(readLastError("Tracera WASM traceJson failed"));
      }
      const out = readAndFreePacked(packed);
      return JSON.parse(decoder.decode(out)) as WasmTraceEvent[];
    },

    lintKicadJson(kicadPcb: string, kicadPro?: string): WasmEvalResult {
      const pcbBuf = allocUtf8(kicadPcb);
      let proBuf = { ptr: 0, len: 0 };
      let packed: bigint;
      try {
        if (kicadPro) {
          proBuf = allocUtf8(kicadPro);
        }
        packed = exports.tracera_lint_kicad_json(pcbBuf.ptr, pcbBuf.len, proBuf.ptr, proBuf.len);
      } finally {
        freeBuf(proBuf);
        freeBuf(pcbBuf);
      }
      if (BigInt.asUintN(64, packed) === 0n) {
        throw new Error(readLastError("Tracera WASM lintKicadJson failed"));
      }
      const out = readAndFreePacked(packed);
      return JSON.parse(decoder.decode(out)) as WasmEvalResult;
    },

    lintKicadSch(schSrc: string): WasmEvalResult {
      const fn = requireExport(exports.tracera_lint_kicad_sch_json, "tracera_lint_kicad_sch_json");
      const inBuf = allocUtf8(schSrc);
      let packed: bigint;
      try {
        packed = fn(inBuf.ptr, inBuf.len);
      } finally {
        freeBuf(inBuf);
      }
      if (BigInt.asUintN(64, packed) === 0n) {
        throw new Error(readLastError("Tracera WASM lintKicadSch failed"));
      }
      const out = readAndFreePacked(packed);
      return JSON.parse(decoder.decode(out)) as WasmEvalResult;
    },

    renderPng(src: string, view: RenderView = "both"): Uint8Array {
      const viewCode = viewToCode(view);
      return callArtifact(src, "renderPng", (ptr, len) =>
        exports.tracera_render_png(ptr, len, viewCode)
      );
    },

    renderSvg(src: string): string {
      const bytes = callArtifact(src, "renderSvg", (ptr, len) =>
        exports.tracera_render_svg(ptr, len)
      );
      return decoder.decode(bytes);
    },

    renderSchematicSvg(src: string): string {
      const fn = requireExport(
        exports.tracera_render_schematic_svg,
        "tracera_render_schematic_svg"
      );
      const bytes = callArtifact(src, "renderSchematicSvg", (ptr, len) => fn(ptr, len));
      return decoder.decode(bytes);
    },

    renderSchematicPng(src: string): Uint8Array {
      const fn = requireExport(
        exports.tracera_render_schematic_png,
        "tracera_render_schematic_png"
      );
      return callArtifact(src, "renderSchematicPng", (ptr, len) => fn(ptr, len));
    },

    exportGerberZip(src: string, opts?: { force?: boolean }): Uint8Array {
      if (opts?.force) {
        const fn = requireExport(
          exports.tracera_export_gerber_zip_force,
          "tracera_export_gerber_zip_force"
        );
        return callArtifact(src, "exportGerberZip", (ptr, len) => fn(ptr, len, 1));
      }
      return callArtifact(src, "exportGerberZip", (ptr, len) =>
        exports.tracera_export_gerber_zip(ptr, len)
      );
    },

    exportKicadPcb(src: string): string {
      const bytes = callArtifact(src, "exportKicadPcb", (ptr, len) =>
        exports.tracera_export_kicad_pcb(ptr, len)
      );
      return decoder.decode(bytes);
    },

    exportKicadSch(src: string): string {
      const fn = requireExport(exports.tracera_export_kicad_sch, "tracera_export_kicad_sch");
      const bytes = callArtifact(src, "exportKicadSch", (ptr, len) => fn(ptr, len));
      return decoder.decode(bytes);
    },

    exportSpice(src: string): string {
      const fn = requireExport(exports.tracera_export_spice, "tracera_export_spice");
      const bytes = callArtifact(src, "exportSpice", (ptr, len) => fn(ptr, len));
      return decoder.decode(bytes);
    },
  };
}

/**
 * Instantiate `tracera_wasm.wasm` from bytes, a precompiled `WebAssembly.Module`,
 * a `Response`, or a URL string / `URL` object.
 */
export async function loadTraceraWasm(wasmBytesOrUrl: WasmSource): Promise<TraceraWasm> {
  let instance: WebAssembly.Instance;
  if (wasmBytesOrUrl instanceof WebAssembly.Module) {
    instance = await WebAssembly.instantiate(wasmBytesOrUrl, {});
  } else if (isBufferSource(wasmBytesOrUrl)) {
    const res = await WebAssembly.instantiate(wasmBytesOrUrl, {});
    instance = res.instance;
  } else if (typeof Response !== "undefined" && wasmBytesOrUrl instanceof Response) {
    instance = await instantiateFromResponse(wasmBytesOrUrl);
  } else if (typeof wasmBytesOrUrl === "string" || wasmBytesOrUrl instanceof URL) {
    if (typeof fetch !== "function") {
      throw new Error("Global `fetch` is unavailable; pass raw WASM bytes instead");
    }
    const response = await fetch(wasmBytesOrUrl);
    instance = await instantiateFromResponse(response);
  } else {
    throw new TypeError("Unsupported WASM source (expected BufferSource, Module, Response, or URL)");
  }
  return createTraceraWasm(instance);
}
