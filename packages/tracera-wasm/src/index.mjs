// Zero-dependency ESM wrapper for `tracera-wasm` (Browser, Edge Workers, Deno, Bun, Node 18+).
// Mirrors `src/index.ts` without TypeScript syntax.

const VIEW_CODES = Object.assign(Object.create(null), {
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

function viewToCode(view) {
  if (!Object.prototype.hasOwnProperty.call(VIEW_CODES, view)) {
    throw new Error(
      `Invalid RenderView '${String(view)}' (expected both|layers|top|bottom|in1..in6|schematic|sch)`
    );
  }
  return VIEW_CODES[view];
}

function isBufferSource(v) {
  return v instanceof ArrayBuffer || ArrayBuffer.isView(v);
}

async function instantiateFromResponse(response) {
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

export function createTraceraWasm(instance) {
  const exports = instance.exports;
  if (!(exports.memory instanceof WebAssembly.Memory)) {
    throw new Error("Tracera WASM module does not export linear `memory`");
  }

  const allocUtf8 = (text) => {
    const bytes = encoder.encode(text);
    const len = bytes.byteLength;
    if (len === 0) {
      return { ptr: 0, len: 0 };
    }
    const ptr = exports.tracera_alloc(len) >>> 0;
    if (ptr === 0) {
      throw new Error(`tracera_alloc(${len}) returned null`);
    }
    new Uint8Array(exports.memory.buffer, ptr, len).set(bytes);
    return { ptr, len };
  };

  const freeBuf = (buf) => {
    if (buf.ptr !== 0 && buf.len !== 0) {
      exports.tracera_free(buf.ptr, buf.len);
    }
  };

  const readAndFreePacked = (packed) => {
    const u64 = BigInt.asUintN(64, packed);
    if (u64 === 0n) {
      return new Uint8Array(0);
    }
    const ptr = Number(u64 >> 32n);
    const len = Number(u64 & 0xffffffffn);
    try {
      return new Uint8Array(exports.memory.buffer, ptr, len).slice();
    } finally {
      exports.tracera_free(ptr, len);
    }
  };

  const readLastError = (fallback) => {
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

  const callArtifact = (src, opName, invoke) => {
    const inBuf = allocUtf8(src);
    let packed;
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

  const requireExport = (fn, name, since = "v1.4+") => {
    if (typeof fn !== "function") {
      throw new Error(
        `Tracera WASM binary does not export '${name}' (requires tracera-wasm ${since})`
      );
    }
    return fn;
  };

  return {
    evalJson(src) {
      const inBuf = allocUtf8(src);
      let packed;
      try {
        packed = exports.tracera_eval_json(inBuf.ptr, inBuf.len);
      } finally {
        freeBuf(inBuf);
      }
      if (BigInt.asUintN(64, packed) === 0n) {
        throw new Error(readLastError("Tracera WASM evalJson failed"));
      }
      const out = readAndFreePacked(packed);
      return JSON.parse(decoder.decode(out));
    },

    traceJson(src) {
      const fn = requireExport(
        exports.tracera_trace_json,
        "tracera_trace_json",
        "with trace support"
      );
      const inBuf = allocUtf8(src);
      let packed;
      try {
        packed = fn(inBuf.ptr, inBuf.len);
      } finally {
        freeBuf(inBuf);
      }
      if (BigInt.asUintN(64, packed) === 0n) {
        throw new Error(readLastError("Tracera WASM traceJson failed"));
      }
      const out = readAndFreePacked(packed);
      return JSON.parse(decoder.decode(out));
    },

    lintKicadJson(kicadPcb, kicadPro) {
      const pcbBuf = allocUtf8(kicadPcb);
      let proBuf = { ptr: 0, len: 0 };
      let packed;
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
      return JSON.parse(decoder.decode(out));
    },

    lintKicadSch(schSrc) {
      const fn = requireExport(exports.tracera_lint_kicad_sch_json, "tracera_lint_kicad_sch_json");
      const inBuf = allocUtf8(schSrc);
      let packed;
      try {
        packed = fn(inBuf.ptr, inBuf.len);
      } finally {
        freeBuf(inBuf);
      }
      if (BigInt.asUintN(64, packed) === 0n) {
        throw new Error(readLastError("Tracera WASM lintKicadSch failed"));
      }
      const out = readAndFreePacked(packed);
      return JSON.parse(decoder.decode(out));
    },

    renderPng(src, view = "both") {
      const viewCode = viewToCode(view);
      return callArtifact(src, "renderPng", (ptr, len) =>
        exports.tracera_render_png(ptr, len, viewCode)
      );
    },

    renderSvg(src) {
      const bytes = callArtifact(src, "renderSvg", (ptr, len) =>
        exports.tracera_render_svg(ptr, len)
      );
      return decoder.decode(bytes);
    },

    renderSchematicSvg(src) {
      const fn = requireExport(
        exports.tracera_render_schematic_svg,
        "tracera_render_schematic_svg"
      );
      const bytes = callArtifact(src, "renderSchematicSvg", (ptr, len) => fn(ptr, len));
      return decoder.decode(bytes);
    },

    renderSchematicPng(src) {
      const fn = requireExport(
        exports.tracera_render_schematic_png,
        "tracera_render_schematic_png"
      );
      return callArtifact(src, "renderSchematicPng", (ptr, len) => fn(ptr, len));
    },

    exportGerberZip(src, opts) {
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

    exportKicadPcb(src) {
      const bytes = callArtifact(src, "exportKicadPcb", (ptr, len) =>
        exports.tracera_export_kicad_pcb(ptr, len)
      );
      return decoder.decode(bytes);
    },

    exportKicadSch(src) {
      const fn = requireExport(exports.tracera_export_kicad_sch, "tracera_export_kicad_sch");
      const bytes = callArtifact(src, "exportKicadSch", (ptr, len) => fn(ptr, len));
      return decoder.decode(bytes);
    },

    exportSpice(src) {
      const fn = requireExport(exports.tracera_export_spice, "tracera_export_spice");
      const bytes = callArtifact(src, "exportSpice", (ptr, len) => fn(ptr, len));
      return decoder.decode(bytes);
    },
  };
}

export async function loadTraceraWasm(wasmBytesOrUrl) {
  let instance;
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
