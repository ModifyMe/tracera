/**
 * Self-contained Offline WebGL2/WebGL1 3D PCB HTML Viewer Exporter (`3d-html`).
 *
 * - Calls `exportGltfDetailed(board)` to generate the 12-material PBR watertight glTF 2.0 JSON
 *   and embeds it safely inside a single standalone `board_3d.html` file (zero external CDNs,
 *   zero fonts/scripts, 100% offline, XSS-safe escaping).
 * - Z-up spherical orbit camera (PCB lies horizontally in XY plane, +Z up) with smooth
 *   360-degree desktop mouse & mobile touch controls (`touch-action: none`, non-passive
 *   1-finger orbit + 2-finger pinch-to-zoom & midpoint pan).
 * - WebGL2 primary context with automatic WebGL1 fallback (including `OES_element_index_uint`
 *   detection and automatic `Uint16Array` / non-indexed fallback).
 */

import {
  exportGltfDetailed,
  GltfExportOptions,
} from "./gltf_detailed.ts";
import { BoardIrV1, NM_PER_MM } from "./ir.ts";

export interface Html3dExportOptions extends GltfExportOptions {
  title?: string;
}

export interface Html3dExportStats {
  component_count: number;
  skipped_count: number;
  primitive_count: number;
  triangle_count: number;
  vertex_count: number;
  binary_bytes: number;
  html_bytes: number;
  width_mm: number;
  height_mm: number;
  z_span_mm: number;
  archetypes: Record<string, number>;
}

export interface Html3dExportResult {
  html: string;
  stats: Html3dExportStats;
}

export function escapeHtml(str: string): string {
  return str
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&#39;");
}

/**
 * Safely escape serialized JSON for embedding directly inside an HTML `<script>` element.
 * Neutralizes `</` (`</script>` breakout), `<!--` (HTML comment open), and JS line separators.
 */
export function escapeJsonForScript(json: string): string {
  return json
    .replace(/<\//g, "<\\/")
    .replace(/<!--/g, "<\\!--")
    .replace(/\u2028/g, "\\u2028")
    .replace(/\u2029/g, "\\u2029");
}

function roundMm(val: number): number {
  return Math.round(val * 100) / 100;
}

function computeBoundsMm(
  gltfJson: string,
  board: BoardIrV1,
): { widthMm: number; heightMm: number; zSpanMm: number } {
  const doc = JSON.parse(gltfJson) as {
    meshes?: { primitives?: { attributes?: { POSITION?: number } }[] }[];
    accessors?: { min?: number[]; max?: number[] }[];
  };
  let minX = Infinity;
  let minY = Infinity;
  let minZ = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  let maxZ = -Infinity;

  const prims = doc.meshes?.[0]?.primitives ?? [];
  const accs = doc.accessors ?? [];
  for (const p of prims) {
    const posIdx = p.attributes?.POSITION;
    if (typeof posIdx !== "number") continue;
    const acc = accs[posIdx];
    if (!acc?.min || !acc?.max) continue;
    if (acc.min[0] < minX) minX = acc.min[0];
    if (acc.min[1] < minY) minY = acc.min[1];
    if (acc.min[2] < minZ) minZ = acc.min[2];
    if (acc.max[0] > maxX) maxX = acc.max[0];
    if (acc.max[1] > maxY) maxY = acc.max[1];
    if (acc.max[2] > maxZ) maxZ = acc.max[2];
  }

  if (!Number.isFinite(minX) || !Number.isFinite(maxX)) {
    const w = (board.outline?.width_nm ?? 0) / NM_PER_MM;
    const h = (board.outline?.height_nm ?? 0) / NM_PER_MM;
    const t = (board.outline?.thickness_nm ?? 1_600_000) / NM_PER_MM;
    return {
      widthMm: roundMm(w),
      heightMm: roundMm(h),
      zSpanMm: roundMm(t),
    };
  }

  return {
    widthMm: roundMm((maxX - minX) * 1000),
    heightMm: roundMm((maxY - minY) * 1000),
    zSpanMm: roundMm((maxZ - minZ) * 1000),
  };
}

export function exportDetailed3dHtml(
  board: BoardIrV1,
  options: Html3dExportOptions = {},
): Html3dExportResult {
  const gltfRes = exportGltfDetailed(board, options);
  const { widthMm, heightMm, zSpanMm } = computeBoundsMm(gltfRes.gltf, board);

  const rawTitle =
    typeof options.title === "string" && options.title.trim().length > 0
      ? options.title.trim()
      : "Tracera 3D PCB Viewer";
  const safeTitleHtml = escapeHtml(rawTitle);

  // Compact single-line glTF JSON safely escaped for inline <script>
  const compactGltf = JSON.stringify(JSON.parse(gltfRes.gltf));
  const safeGltfJs = escapeJsonForScript(compactGltf);

  const dimsLabel = `${widthMm.toFixed(1)} \u00d7 ${heightMm.toFixed(1)} \u00d7 ${zSpanMm.toFixed(1)} mm`;
  const partsLabel = `${gltfRes.stats.component_count} parts`;
  const trisFormatted = String(gltfRes.stats.triangle_count).replace(/\B(?=(\d{3})+(?!\d))/g, ",");
  const trisLabel = `${trisFormatted} tris`;

  const html = `<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no, viewport-fit=cover">
<title>${safeTitleHtml}</title>
<style>
*, *::before, *::after { box-sizing: border-box; }
html, body {
  margin: 0;
  padding: 0;
  width: 100%;
  height: 100%;
  overflow: hidden;
  background: radial-gradient(circle at 50% 42%, #1b2432 0%, #0d1117 78%, #070a0f 100%);
  color: #e6edf3;
  font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
  touch-action: none;
  overscroll-behavior: none;
  user-select: none;
  -webkit-user-select: none;
  -webkit-touch-callout: none;
}
#gl-canvas {
  display: block;
  width: 100%;
  height: 100%;
  touch-action: none;
  overscroll-behavior: none;
  user-select: none;
  cursor: grab;
}
#gl-canvas.dragging { cursor: grabbing; }
.hud-top {
  position: fixed;
  top: max(12px, env(safe-area-inset-top));
  left: max(12px, env(safe-area-inset-left));
  right: max(12px, env(safe-area-inset-right));
  display: flex;
  justify-content: space-between;
  align-items: flex-start;
  gap: 10px;
  pointer-events: none;
  z-index: 10;
}
.panel {
  pointer-events: auto;
  background: rgba(13, 17, 23, 0.78);
  border: 1px solid rgba(240, 246, 252, 0.14);
  border-radius: 10px;
  backdrop-filter: blur(8px);
  -webkit-backdrop-filter: blur(8px);
  box-shadow: 0 8px 24px rgba(0, 0, 0, 0.35);
}
.title-card {
  padding: 9px 13px;
  max-width: min(360px, 72vw);
}
.title-card h1 {
  margin: 0 0 3px 0;
  font-size: 14px;
  font-weight: 600;
  letter-spacing: 0.01em;
  color: #f0f6fc;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.stats-line {
  font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
  font-size: 11.5px;
  color: #9fb1c5;
  display: flex;
  flex-wrap: wrap;
  gap: 6px 10px;
}
.stats-line span.dim { color: #58a6ff; font-weight: 600; }
.legend-wrap {
  display: flex;
  flex-direction: column;
  align-items: flex-end;
  gap: 6px;
}
.legend-toggle {
  display: none;
  padding: 6px 10px;
  font-size: 11px;
  font-weight: 600;
  color: #c9d1d9;
  background: rgba(13, 17, 23, 0.78);
  border: 1px solid rgba(240, 246, 252, 0.16);
  border-radius: 8px;
  cursor: pointer;
}
.legend {
  padding: 8px 10px;
  display: grid;
  grid-template-columns: repeat(2, minmax(0, auto));
  gap: 4px 10px;
  max-height: 46vh;
  overflow-y: auto;
}
.mat-item {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 11px;
  color: #c9d1d9;
  background: transparent;
  border: none;
  padding: 2px 3px;
  border-radius: 5px;
  cursor: pointer;
  text-align: left;
  transition: opacity 0.15s ease, background 0.15s ease;
}
.mat-item:hover { background: rgba(255, 255, 255, 0.08); }
.mat-item.hidden-mat { opacity: 0.35; text-decoration: line-through; }
.mat-swatch {
  width: 10px;
  height: 10px;
  border-radius: 3px;
  border: 1px solid rgba(255, 255, 255, 0.25);
  flex-shrink: 0;
}
.hud-bottom {
  position: fixed;
  left: 50%;
  bottom: max(14px, env(safe-area-inset-bottom));
  transform: translateX(-50%);
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 7px;
  max-width: calc(100vw - 20px);
  z-index: 10;
  pointer-events: none;
}
.toolbar {
  pointer-events: auto;
  display: flex;
  flex-wrap: wrap;
  justify-content: center;
  gap: 5px;
  padding: 6px;
}
.btn {
  appearance: none;
  border: 1px solid rgba(240, 246, 252, 0.15);
  background: rgba(33, 38, 45, 0.85);
  color: #e6edf3;
  font-family: inherit;
  font-size: 12px;
  font-weight: 500;
  padding: 6px 11px;
  border-radius: 7px;
  cursor: pointer;
  transition: background 0.12s ease, border-color 0.12s ease, color 0.12s ease;
}
.btn:hover { background: rgba(56, 65, 77, 0.92); border-color: rgba(88, 166, 255, 0.5); }
.btn.active {
  background: rgba(31, 111, 235, 0.88);
  border-color: #58a6ff;
  color: #ffffff;
}
.hint {
  font-size: 11px;
  color: rgba(159, 177, 197, 0.82);
  text-shadow: 0 1px 3px rgba(0, 0, 0, 0.8);
  white-space: nowrap;
}
#webgl-error {
  display: none;
  position: fixed;
  inset: 0;
  align-items: center;
  justify-content: center;
  padding: 24px;
  text-align: center;
  background: #0d1117;
  color: #f85149;
  font-size: 15px;
  z-index: 30;
}
@media (max-width: 640px) {
  .hud-top {
    top: max(8px, env(safe-area-inset-top));
    left: max(8px, env(safe-area-inset-left));
    right: max(8px, env(safe-area-inset-right));
  }
  .title-card {
    padding: 6px 9px;
    max-width: 72vw;
  }
  .title-card h1 { font-size: 12.5px; }
  .stats-line { font-size: 10px; gap: 4px 7px; }
  .legend-toggle { display: inline-block; pointer-events: auto; }
  .legend { display: none; grid-template-columns: 1fr; padding: 6px 8px; }
  .legend.open { display: grid; }
  .hud-bottom { bottom: max(10px, env(safe-area-inset-bottom)); }
  .toolbar { gap: 4px; padding: 5px; }
  .btn { padding: 6px 8px; font-size: 11px; }
  .hint { display: none; }
}
</style>
</head>
<body>
<canvas id="gl-canvas"></canvas>
<div class="hud-top">
  <div class="panel title-card">
    <h1>${safeTitleHtml}</h1>
    <div class="stats-line">
      <span class="dim">${escapeHtml(dimsLabel)}</span>
      <span>${escapeHtml(partsLabel)}</span>
      <span>${escapeHtml(trisLabel)}</span>
      <span id="gl-backend">WebGL</span>
    </div>
  </div>
  <div class="legend-wrap">
    <button type="button" class="legend-toggle" id="btn-legend">Materials</button>
    <div class="panel legend" id="mat-legend"></div>
  </div>
</div>
<div class="hud-bottom">
  <div class="panel toolbar" id="toolbar">
    <button type="button" class="btn active" data-preset="iso">Iso</button>
    <button type="button" class="btn" data-preset="top">Top</button>
    <button type="button" class="btn" data-preset="bottom">Bottom</button>
    <button type="button" class="btn" data-preset="front">Front</button>
    <button type="button" class="btn" data-preset="side">Side</button>
    <button type="button" class="btn" id="btn-spin">Spin</button>
    <button type="button" class="btn" id="btn-wire">Wire</button>
  </div>
  <div class="hint">Drag: Orbit &bull; Right / Shift-Drag: Pan &bull; Scroll: Zoom &bull; DblClick: Reset</div>
</div>
<div id="webgl-error">WebGL is unavailable in this browser context.</div>
<script>
(function () {
  "use strict";

  const GLTF = ${safeGltfJs};

  const canvas = document.getElementById("gl-canvas");
  const errEl = document.getElementById("webgl-error");
  const backendEl = document.getElementById("gl-backend");
  const legendEl = document.getElementById("mat-legend");
  const legendToggleBtn = document.getElementById("btn-legend");
  const spinBtn = document.getElementById("btn-spin");
  const wireBtn = document.getElementById("btn-wire");
  const presetBtns = Array.prototype.slice.call(document.querySelectorAll("[data-preset]"));

  const glOpts = { antialias: true, alpha: false, depth: true, preserveDrawingBuffer: false };
  let gl = canvas.getContext("webgl2", glOpts);
  let isWebGL2 = !!gl;
  if (!gl) {
    gl = canvas.getContext("webgl", glOpts) || canvas.getContext("experimental-webgl", glOpts);
    isWebGL2 = false;
  }
  if (!gl) {
    errEl.style.display = "flex";
    return;
  }
  const hasUint32 = isWebGL2 || !!gl.getExtension("OES_element_index_uint");
  if (backendEl) backendEl.textContent = isWebGL2 ? "WebGL2" : "WebGL1";

  // --- GLSL ES 1.00 shaders (compatible with both WebGL2 and WebGL1) ---
  const VS_SRC = [
    "attribute vec3 aPos;",
    "attribute vec3 aNorm;",
    "uniform mat4 uMvp;",
    "varying vec3 vWorldPos;",
    "varying vec3 vNorm;",
    "void main() {",
    "  vWorldPos = aPos;",
    "  vNorm = aNorm;",
    "  gl_Position = uMvp * vec4(aPos, 1.0);",
    "}"
  ].join("\\n");

  const FS_SRC = [
    "precision highp float;",
    "varying vec3 vWorldPos;",
    "varying vec3 vNorm;",
    "uniform vec3 uEye;",
    "uniform vec4 uBaseColor;",
    "uniform float uMetallic;",
    "uniform float uRoughness;",
    "uniform float uWireMode;",
    "void main() {",
    "  if (uWireMode > 0.5) {",
    "    gl_FragColor = vec4(0.36, 0.82, 1.0, 0.85);",
    "    return;",
    "  }",
    "  vec3 N = normalize(vNorm);",
    "  if (!gl_FrontFacing) N = -N;",
    "  vec3 V = normalize(uEye - vWorldPos);",
    "  vec3 albedo = uBaseColor.rgb;",
    "  float rough = clamp(uRoughness, 0.08, 0.98);",
    "  float metal = clamp(uMetallic, 0.0, 1.0);",
    "  vec3 F0 = mix(vec3(0.04), albedo, metal);",
    "  vec3 diffColor = albedo * (1.0 - metal);",
    "  float specExp = mix(110.0, 8.0, rough * rough);",
    "  float specNorm = (specExp + 8.0) * 0.0397887;",
    "  vec3 L1 = normalize(vec3(0.55, -0.65, 0.95));",
    "  vec3 L2 = normalize(vec3(-0.72, 0.52, 0.62));",
    "  vec3 L3 = normalize(vec3(0.12, 0.38, -0.88));",
    "  vec3 C1 = vec3(1.08, 1.05, 1.00);",
    "  vec3 C2 = vec3(0.42, 0.50, 0.62);",
    "  vec3 C3 = vec3(0.32, 0.36, 0.42);",
    "  vec3 color = vec3(0.0);",
    "  // Key light",
    "  float ndl1 = max(dot(N, L1), 0.0);",
    "  vec3 H1 = normalize(L1 + V);",
    "  float fr1 = pow(1.0 - max(dot(H1, V), 0.0), 5.0);",
    "  vec3 F1 = F0 + (1.0 - F0) * fr1;",
    "  float sp1 = pow(max(dot(N, H1), 0.0), specExp) * specNorm;",
    "  color += (diffColor + F1 * sp1) * C1 * ndl1;",
    "  // Fill light",
    "  float ndl2 = max(dot(N, L2), 0.0);",
    "  vec3 H2 = normalize(L2 + V);",
    "  float sp2 = pow(max(dot(N, H2), 0.0), specExp * 0.7) * specNorm * 0.6;",
    "  color += (diffColor + F0 * sp2) * C2 * ndl2;",
    "  // Bottom bounce light (keeps bottom components legible)",
    "  float ndl3 = max(dot(N, L3), 0.0);",
    "  vec3 H3 = normalize(L3 + V);",
    "  float sp3 = pow(max(dot(N, H3), 0.0), specExp * 0.5) * specNorm * 0.4;",
    "  color += (diffColor + F0 * sp3) * C3 * ndl3;",
    "  // Z-up hemisphere ambient + subtle Fresnel env bounce",
    "  float hemi = 0.5 + 0.5 * N.z;",
    "  vec3 ambEnv = mix(vec3(0.16, 0.18, 0.22), vec3(0.30, 0.33, 0.38), hemi);",
    "  float fresnelV = pow(1.0 - max(dot(N, V), 0.0), 4.0);",
    "  color += diffColor * ambEnv + mix(F0, vec3(0.9), fresnelV * 0.35) * ambEnv * (0.45 + 0.55 * metal);",
    "  // Reinhard tone map + sRGB gamma",
    "  color = color / (color + vec3(1.0));",
    "  color = pow(max(color, vec3(0.0)), vec3(1.0 / 2.2));",
    "  gl_FragColor = vec4(color, uBaseColor.a);",
    "}"
  ].join("\\n");

  function compileShader(type, src) {
    const sh = gl.createShader(type);
    gl.shaderSource(sh, src);
    gl.compileShader(sh);
    if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
      throw new Error(gl.getShaderInfoLog(sh) || "Shader compile failed");
    }
    return sh;
  }

  const prog = gl.createProgram();
  gl.attachShader(prog, compileShader(gl.VERTEX_SHADER, VS_SRC));
  gl.attachShader(prog, compileShader(gl.FRAGMENT_SHADER, FS_SRC));
  gl.linkProgram(prog);
  if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
    throw new Error(gl.getProgramInfoLog(prog) || "Program link failed");
  }
  gl.useProgram(prog);

  const aPosLoc = gl.getAttribLocation(prog, "aPos");
  const aNormLoc = gl.getAttribLocation(prog, "aNorm");
  const uMvpLoc = gl.getUniformLocation(prog, "uMvp");
  const uEyeLoc = gl.getUniformLocation(prog, "uEye");
  const uBaseColorLoc = gl.getUniformLocation(prog, "uBaseColor");
  const uMetallicLoc = gl.getUniformLocation(prog, "uMetallic");
  const uRoughnessLoc = gl.getUniformLocation(prog, "uRoughness");
  const uWireModeLoc = gl.getUniformLocation(prog, "uWireMode");

  // --- Decode embedded glTF 2.0 binary buffer ---
  function decodeBase64Uri(uri) {
    const comma = uri.indexOf(",");
    const b64 = comma >= 0 ? uri.slice(comma + 1) : uri;
    const raw = atob(b64);
    const out = new Uint8Array(raw.length);
    for (let i = 0; i < raw.length; i++) out[i] = raw.charCodeAt(i);
    return out.buffer;
  }

  const buffers = (GLTF.buffers || []).map(function (b) { return decodeBase64Uri(b.uri); });
  const materials = GLTF.materials || [];
  const accessors = GLTF.accessors || [];
  const bufferViews = GLTF.bufferViews || [];
  const rawPrims = (GLTF.meshes && GLTF.meshes[0] && GLTF.meshes[0].primitives) || [];

  function readAccessor(idx) {
    const acc = accessors[idx];
    const bv = bufferViews[acc.bufferView];
    const buf = buffers[bv.buffer || 0];
    const offset = (bv.byteOffset || 0) + (acc.byteOffset || 0);
    const comps = acc.type === "VEC3" ? 3 : acc.type === "VEC2" ? 2 : acc.type === "VEC4" ? 4 : 1;
    const len = acc.count * comps;
    if (acc.componentType === 5126) return new Float32Array(buf, offset, len);
    if (acc.componentType === 5125) return new Uint32Array(buf, offset, len);
    if (acc.componentType === 5123) return new Uint16Array(buf, offset, len);
    throw new Error("Unsupported accessor componentType: " + acc.componentType);
  }

  const boundsMin = [Infinity, Infinity, Infinity];
  const boundsMax = [-Infinity, -Infinity, -Infinity];
  const drawables = [];
  const matVisible = {};

  for (let pi = 0; pi < rawPrims.length; pi++) {
    const prim = rawPrims[pi];
    const posAccIdx = prim.attributes.POSITION;
    const normAccIdx = prim.attributes.NORMAL;
    const posAcc = accessors[posAccIdx];
    if (posAcc.min && posAcc.max) {
      for (let k = 0; k < 3; k++) {
        if (posAcc.min[k] < boundsMin[k]) boundsMin[k] = posAcc.min[k];
        if (posAcc.max[k] > boundsMax[k]) boundsMax[k] = posAcc.max[k];
      }
    }

    const posArr = readAccessor(posAccIdx);
    const normArr = readAccessor(normAccIdx);
    const idxArr = readAccessor(prim.indices);
    const matIdx = typeof prim.material === "number" ? prim.material : 0;
    const mat = materials[matIdx] || { name: "Material_" + matIdx, pbrMetallicRoughness: {} };
    const pbr = mat.pbrMetallicRoughness || {};
    const baseColor = pbr.baseColorFactor || [0.7, 0.7, 0.7, 1.0];
    const metallic = typeof pbr.metallicFactor === "number" ? pbr.metallicFactor : 0.0;
    const roughness = typeof pbr.roughnessFactor === "number" ? pbr.roughnessFactor : 0.5;
    const isBlend = mat.alphaMode === "BLEND" || baseColor[3] < 0.99;
    matVisible[matIdx] = true;

    let posBuf, normBuf, idxBuf = null, indexType = 0, drawCount = idxArr.length, nonIndexed = false;
    const needsExpand = !hasUint32 && idxArr instanceof Uint32Array && posAcc.count > 65535;

    if (needsExpand) {
      nonIndexed = true;
      const expPos = new Float32Array(idxArr.length * 3);
      const expNorm = new Float32Array(idxArr.length * 3);
      for (let i = 0; i < idxArr.length; i++) {
        const vi = idxArr[i] * 3;
        const oi = i * 3;
        expPos[oi] = posArr[vi];
        expPos[oi + 1] = posArr[vi + 1];
        expPos[oi + 2] = posArr[vi + 2];
        expNorm[oi] = normArr[vi];
        expNorm[oi + 1] = normArr[vi + 1];
        expNorm[oi + 2] = normArr[vi + 2];
      }
      posBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
      gl.bufferData(gl.ARRAY_BUFFER, expPos, gl.STATIC_DRAW);
      normBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, normBuf);
      gl.bufferData(gl.ARRAY_BUFFER, expNorm, gl.STATIC_DRAW);
    } else {
      posBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
      gl.bufferData(gl.ARRAY_BUFFER, posArr, gl.STATIC_DRAW);
      normBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, normBuf);
      gl.bufferData(gl.ARRAY_BUFFER, normArr, gl.STATIC_DRAW);
      idxBuf = gl.createBuffer();
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, idxBuf);
      if (idxArr instanceof Uint32Array && !hasUint32) {
        const u16 = new Uint16Array(idxArr.length);
        for (let i = 0; i < idxArr.length; i++) u16[i] = idxArr[i];
        gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, u16, gl.STATIC_DRAW);
        indexType = gl.UNSIGNED_SHORT;
      } else {
        gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, idxArr, gl.STATIC_DRAW);
        indexType = idxArr instanceof Uint32Array ? gl.UNSIGNED_INT : gl.UNSIGNED_SHORT;
      }
    }

    drawables.push({
      matIdx: matIdx,
      matName: mat.name || ("Mat " + matIdx),
      baseColor: baseColor,
      metallic: metallic,
      roughness: roughness,
      isBlend: isBlend,
      posBuf: posBuf,
      normBuf: normBuf,
      idxBuf: idxBuf,
      indexType: indexType,
      drawCount: drawCount,
      nonIndexed: nonIndexed,
      srcPos: posArr,
      srcIdx: idxArr,
      wireBuf: null,
      wireCount: 0,
      wireType: 0,
      wireNonIndexed: false
    });
  }

  function ensureWireBuffer(d) {
    if (d.wireBuf) return;
    const triCount = (d.srcIdx.length / 3) | 0;
    const edgeVerts = triCount * 6;
    if (d.nonIndexed || (!hasUint32 && d.srcPos.length / 3 > 65535)) {
      const lines = new Float32Array(edgeVerts * 3);
      let o = 0;
      for (let t = 0; t < triCount; t++) {
        const i0 = d.srcIdx[t * 3] * 3;
        const i1 = d.srcIdx[t * 3 + 1] * 3;
        const i2 = d.srcIdx[t * 3 + 2] * 3;
        const pairs = [i0, i1, i1, i2, i2, i0];
        for (let p = 0; p < 6; p++) {
          const vi = pairs[p];
          lines[o++] = d.srcPos[vi];
          lines[o++] = d.srcPos[vi + 1];
          lines[o++] = d.srcPos[vi + 2];
        }
      }
      d.wireBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, d.wireBuf);
      gl.bufferData(gl.ARRAY_BUFFER, lines, gl.STATIC_DRAW);
      d.wireCount = edgeVerts;
      d.wireNonIndexed = true;
    } else {
      const useU32 = hasUint32 && (d.srcPos.length / 3 > 65535 || d.indexType === gl.UNSIGNED_INT);
      const lineIdx = useU32 ? new Uint32Array(edgeVerts) : new Uint16Array(edgeVerts);
      let o = 0;
      for (let t = 0; t < triCount; t++) {
        const i0 = d.srcIdx[t * 3];
        const i1 = d.srcIdx[t * 3 + 1];
        const i2 = d.srcIdx[t * 3 + 2];
        lineIdx[o++] = i0; lineIdx[o++] = i1;
        lineIdx[o++] = i1; lineIdx[o++] = i2;
        lineIdx[o++] = i2; lineIdx[o++] = i0;
      }
      d.wireBuf = gl.createBuffer();
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, d.wireBuf);
      gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, lineIdx, gl.STATIC_DRAW);
      d.wireCount = edgeVerts;
      d.wireType = useU32 ? gl.UNSIGNED_INT : gl.UNSIGNED_SHORT;
      d.wireNonIndexed = false;
    }
  }

  // Build XSS-safe material legend using DOM textContent (never innerHTML)
  if (legendEl) {
    const seenMat = {};
    for (let i = 0; i < drawables.length; i++) {
      const d = drawables[i];
      if (seenMat[d.matIdx]) continue;
      seenMat[d.matIdx] = true;
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "mat-item";
      const sw = document.createElement("span");
      sw.className = "mat-swatch";
      const r = Math.round(Math.pow(Math.min(1, Math.max(0, d.baseColor[0])), 1 / 2.2) * 255);
      const g = Math.round(Math.pow(Math.min(1, Math.max(0, d.baseColor[1])), 1 / 2.2) * 255);
      const b = Math.round(Math.pow(Math.min(1, Math.max(0, d.baseColor[2])), 1 / 2.2) * 255);
      sw.style.backgroundColor = "rgb(" + r + "," + g + "," + b + ")";
      const lbl = document.createElement("span");
      lbl.textContent = d.matName;
      btn.appendChild(sw);
      btn.appendChild(lbl);
      (function (mIdx, el) {
        el.addEventListener("click", function () {
          matVisible[mIdx] = !matVisible[mIdx];
          el.classList.toggle("hidden-mat", !matVisible[mIdx]);
          requestRender();
        });
      })(d.matIdx, btn);
      legendEl.appendChild(btn);
    }
  }

  if (legendToggleBtn && legendEl) {
    legendToggleBtn.addEventListener("click", function () {
      legendEl.classList.toggle("open");
    });
  }

  // --- Z-up matrix helpers ---
  function mat4Perspective(fovy, aspect, near, far) {
    const f = 1.0 / Math.tan(fovy * 0.5);
    const nf = 1.0 / (near - far);
    const m = new Float32Array(16);
    m[0] = f / aspect;
    m[5] = f;
    m[10] = (far + near) * nf;
    m[11] = -1.0;
    m[14] = 2.0 * far * near * nf;
    return m;
  }

  function lookAt(eye, tgt, up) {
    let zx = eye[0] - tgt[0], zy = eye[1] - tgt[1], zz = eye[2] - tgt[2];
    const zl = Math.hypot(zx, zy, zz) || 1;
    zx /= zl; zy /= zl; zz /= zl;
    let xx = up[1] * zz - up[2] * zy;
    let xy = up[2] * zx - up[0] * zz;
    let xz = up[0] * zy - up[1] * zx;
    const xl = Math.hypot(xx, xy, xz);
    if (xl < 1e-6) {
      xx = 1; xy = 0; xz = 0;
    } else {
      xx /= xl; xy /= xl; xz /= xl;
    }
    const yx = zy * xz - zz * xy;
    const yy = zz * xx - zx * xz;
    const yz = zx * xy - zy * xx;
    const m = new Float32Array(16);
    m[0] = xx; m[1] = yx; m[2] = zx; m[3] = 0;
    m[4] = xy; m[5] = yy; m[6] = zy; m[7] = 0;
    m[8] = xz; m[9] = yz; m[10] = zz; m[11] = 0;
    m[12] = -(xx * eye[0] + xy * eye[1] + xz * eye[2]);
    m[13] = -(yx * eye[0] + yy * eye[1] + yz * eye[2]);
    m[14] = -(zx * eye[0] + zy * eye[1] + zz * eye[2]);
    m[15] = 1;
    return m;
  }

  function mat4Mul(a, b) {
    const out = new Float32Array(16);
    for (let c = 0; c < 4; c++) {
      const c4 = c * 4;
      const b0 = b[c4], b1 = b[c4 + 1], b2 = b[c4 + 2], b3 = b[c4 + 3];
      out[c4] = a[0] * b0 + a[4] * b1 + a[8] * b2 + a[12] * b3;
      out[c4 + 1] = a[1] * b0 + a[5] * b1 + a[9] * b2 + a[13] * b3;
      out[c4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
      out[c4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
    }
    return out;
  }

  // --- Z-up spherical orbit camera state ---
  const hasBounds = Number.isFinite(boundsMin[0]) && Number.isFinite(boundsMax[0]);
  const homeTarget = hasBounds
    ? [
        0.5 * (boundsMin[0] + boundsMax[0]),
        0.5 * (boundsMin[1] + boundsMax[1]),
        0.5 * (boundsMin[2] + boundsMax[2])
      ]
    : [0, 0, 0];
  const radius = hasBounds
    ? Math.max(
        0.005,
        0.5 * Math.hypot(
          boundsMax[0] - boundsMin[0],
          boundsMax[1] - boundsMin[1],
          boundsMax[2] - boundsMin[2]
        )
      )
    : 0.05;

  const PHI_LIMIT = Math.PI * 0.5 - 0.015;
  const minDist = radius * 0.25;
  const maxDist = radius * 12.0;
  const homeDist = radius * 2.55;

  const cam = {
    theta: -0.85,
    phi: 0.62,
    dist: homeDist,
    tgt: [homeTarget[0], homeTarget[1], homeTarget[2]]
  };

  let spinActive = false;
  let wireActive = false;
  let dirty = true;
  let lastFrameTs = 0;

  function clamp(v, lo, hi) {
    return v < lo ? lo : v > hi ? hi : v;
  }

  function getEye() {
    const cp = Math.cos(cam.phi);
    return [
      cam.tgt[0] + cam.dist * cp * Math.cos(cam.theta),
      cam.tgt[1] + cam.dist * cp * Math.sin(cam.theta),
      cam.tgt[2] + cam.dist * Math.sin(cam.phi)
    ];
  }

  function setActivePreset(name) {
    for (let i = 0; i < presetBtns.length; i++) {
      const b = presetBtns[i];
      b.classList.toggle("active", b.getAttribute("data-preset") === name);
    }
  }

  function applyPreset(name) {
    cam.tgt[0] = homeTarget[0];
    cam.tgt[1] = homeTarget[1];
    cam.tgt[2] = homeTarget[2];
    cam.dist = homeDist;
    if (name === "iso") {
      cam.theta = -0.85;
      cam.phi = 0.62;
    } else if (name === "top") {
      cam.theta = -Math.PI * 0.5;
      cam.phi = PHI_LIMIT;
    } else if (name === "bottom") {
      cam.theta = Math.PI * 0.5;
      cam.phi = -PHI_LIMIT;
    } else if (name === "front") {
      cam.theta = -Math.PI * 0.5;
      cam.phi = 0.08;
    } else if (name === "side") {
      cam.theta = 0.0;
      cam.phi = 0.08;
    }
    setActivePreset(name);
    requestRender();
  }

  for (let i = 0; i < presetBtns.length; i++) {
    presetBtns[i].addEventListener("click", function (ev) {
      applyPreset(ev.currentTarget.getAttribute("data-preset"));
    });
  }

  if (spinBtn) {
    spinBtn.addEventListener("click", function () {
      spinActive = !spinActive;
      spinBtn.classList.toggle("active", spinActive);
      if (spinActive) {
        lastFrameTs = performance.now();
        requestRender();
      }
    });
  }

  if (wireBtn) {
    wireBtn.addEventListener("click", function () {
      wireActive = !wireActive;
      wireBtn.classList.toggle("active", wireActive);
      requestRender();
    });
  }

  function panCamera(dxPx, dyPx) {
    const eye = getEye();
    const tgt = cam.tgt;
    const view = lookAt(eye, tgt, [0, 0, 1]);
    const h = Math.max(1, canvas.clientHeight);
    const scale = (cam.dist * 1.15) / h;
    const rx = view[0], ry = view[4], rz = view[8];
    const ux = view[1], uy = view[5], uz = view[9];
    tgt[0] += (-dxPx * rx + dyPx * ux) * scale;
    tgt[1] += (-dxPx * ry + dyPx * uy) * scale;
    tgt[2] += (-dxPx * rz + dyPx * uz) * scale;
    setActivePreset("");
    requestRender();
  }

  function orbitCamera(dxPx, dyPx, sens) {
    cam.theta -= dxPx * sens;
    cam.phi = clamp(cam.phi + dyPx * sens, -PHI_LIMIT, PHI_LIMIT);
    setActivePreset("");
    requestRender();
  }

  function zoomCamera(factor) {
    cam.dist = clamp(cam.dist * factor, minDist, maxDist);
    requestRender();
  }

  // --- Desktop Mouse Controls ---
  let mouseMode = "none";
  let lastMouseX = 0;
  let lastMouseY = 0;

  canvas.addEventListener("contextmenu", function (e) { e.preventDefault(); });

  canvas.addEventListener("mousedown", function (e) {
    if (e.button === 2 || e.button === 1 || e.shiftKey) {
      mouseMode = "pan";
    } else if (e.button === 0) {
      mouseMode = "orbit";
    } else {
      return;
    }
    lastMouseX = e.clientX;
    lastMouseY = e.clientY;
    canvas.classList.add("dragging");
  });

  window.addEventListener("mousemove", function (e) {
    if (mouseMode === "none") return;
    const dx = e.clientX - lastMouseX;
    const dy = e.clientY - lastMouseY;
    lastMouseX = e.clientX;
    lastMouseY = e.clientY;
    if (mouseMode === "orbit") {
      orbitCamera(dx, dy, 0.0075);
    } else if (mouseMode === "pan") {
      panCamera(dx, dy);
    }
  });

  window.addEventListener("mouseup", function () {
    mouseMode = "none";
    canvas.classList.remove("dragging");
  });

  canvas.addEventListener("wheel", function (e) {
    e.preventDefault();
    const delta = clamp(e.deltaY, -240, 240);
    zoomCamera(Math.exp(delta * 0.0012));
  }, { passive: false });

  canvas.addEventListener("dblclick", function () {
    applyPreset("iso");
  });

  // --- Dedicated Non-Passive Mobile Touch Controls (1-finger orbit, 2-finger pinch + pan) ---
  let touchMode = "none";
  let lastTouchX = 0;
  let lastTouchY = 0;
  let lastPinchDist = 0;
  let lastMidX = 0;
  let lastMidY = 0;

  canvas.addEventListener("touchstart", function (e) {
    e.preventDefault();
    if (e.touches.length === 1) {
      touchMode = "orbit";
      lastTouchX = e.touches[0].clientX;
      lastTouchY = e.touches[0].clientY;
    } else if (e.touches.length >= 2) {
      touchMode = "pinch";
      const t0 = e.touches[0];
      const t1 = e.touches[1];
      lastPinchDist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
      lastMidX = 0.5 * (t0.clientX + t1.clientX);
      lastMidY = 0.5 * (t0.clientY + t1.clientY);
    }
  }, { passive: false });

  canvas.addEventListener("touchmove", function (e) {
    e.preventDefault();
    if (e.touches.length === 1 && touchMode === "orbit") {
      const x = e.touches[0].clientX;
      const y = e.touches[0].clientY;
      orbitCamera(x - lastTouchX, y - lastTouchY, 0.0085);
      lastTouchX = x;
      lastTouchY = y;
    } else if (e.touches.length >= 2) {
      const t0 = e.touches[0];
      const t1 = e.touches[1];
      const distNow = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
      const midX = 0.5 * (t0.clientX + t1.clientX);
      const midY = 0.5 * (t0.clientY + t1.clientY);
      if (touchMode === "pinch") {
        if (lastPinchDist > 1 && distNow > 1) {
          zoomCamera(lastPinchDist / distNow);
        }
        panCamera(midX - lastMidX, midY - lastMidY);
      }
      touchMode = "pinch";
      lastPinchDist = distNow;
      lastMidX = midX;
      lastMidY = midY;
    }
  }, { passive: false });

  function handleTouchEnd(e) {
    e.preventDefault();
    if (e.touches.length === 1) {
      touchMode = "orbit";
      lastTouchX = e.touches[0].clientX;
      lastTouchY = e.touches[0].clientY;
    } else if (e.touches.length >= 2) {
      touchMode = "pinch";
      const t0 = e.touches[0];
      const t1 = e.touches[1];
      lastPinchDist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
      lastMidX = 0.5 * (t0.clientX + t1.clientX);
      lastMidY = 0.5 * (t0.clientY + t1.clientY);
    } else {
      touchMode = "none";
    }
  }

  canvas.addEventListener("touchend", handleTouchEnd, { passive: false });
  canvas.addEventListener("touchcancel", handleTouchEnd, { passive: false });

  // --- Resize & Render Loop ---
  function resizeCanvas() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(1, Math.floor(canvas.clientWidth * dpr));
    const h = Math.max(1, Math.floor(canvas.clientHeight * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
      dirty = true;
    }
  }

  window.addEventListener("resize", function () {
    resizeCanvas();
    requestRender();
  });

  function drawSolidList(list) {
    gl.uniform1f(uWireModeLoc, 0.0);
    for (let i = 0; i < list.length; i++) {
      const d = list[i];
      if (!matVisible[d.matIdx]) continue;
      gl.uniform4f(uBaseColorLoc, d.baseColor[0], d.baseColor[1], d.baseColor[2], d.baseColor[3]);
      gl.uniform1f(uMetallicLoc, d.metallic);
      gl.uniform1f(uRoughnessLoc, d.roughness);

      gl.bindBuffer(gl.ARRAY_BUFFER, d.posBuf);
      gl.enableVertexAttribArray(aPosLoc);
      gl.vertexAttribPointer(aPosLoc, 3, gl.FLOAT, false, 0, 0);

      if (aNormLoc >= 0) {
        gl.bindBuffer(gl.ARRAY_BUFFER, d.normBuf);
        gl.enableVertexAttribArray(aNormLoc);
        gl.vertexAttribPointer(aNormLoc, 3, gl.FLOAT, false, 0, 0);
      }

      if (d.nonIndexed) {
        gl.drawArrays(gl.TRIANGLES, 0, d.drawCount);
      } else {
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, d.idxBuf);
        gl.drawElements(gl.TRIANGLES, d.drawCount, d.indexType, 0);
      }
    }
  }

  function drawWireframe() {
    gl.uniform1f(uWireModeLoc, 1.0);
    if (aNormLoc >= 0) {
      gl.disableVertexAttribArray(aNormLoc);
      gl.vertexAttrib3f(aNormLoc, 0.0, 0.0, 1.0);
    }
    for (let i = 0; i < drawables.length; i++) {
      const d = drawables[i];
      if (!matVisible[d.matIdx]) continue;
      ensureWireBuffer(d);
      if (d.wireNonIndexed) {
        gl.bindBuffer(gl.ARRAY_BUFFER, d.wireBuf);
        gl.enableVertexAttribArray(aPosLoc);
        gl.vertexAttribPointer(aPosLoc, 3, gl.FLOAT, false, 0, 0);
        gl.drawArrays(gl.LINES, 0, d.wireCount);
      } else {
        gl.bindBuffer(gl.ARRAY_BUFFER, d.posBuf);
        gl.enableVertexAttribArray(aPosLoc);
        gl.vertexAttribPointer(aPosLoc, 3, gl.FLOAT, false, 0, 0);
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, d.wireBuf);
        gl.drawElements(gl.LINES, d.wireCount, d.wireType, 0);
      }
    }
  }

  const opaqueList = drawables.filter(function (d) { return !d.isBlend; });
  const blendList = drawables.filter(function (d) { return d.isBlend; });

  function renderFrame(ts) {
    rafId = 0;
    resizeCanvas();
    if (spinActive) {
      const dt = Math.min(0.1, Math.max(0, (ts - lastFrameTs) * 0.001));
      lastFrameTs = ts;
      cam.theta += dt * 0.55;
      dirty = true;
    }
    if (dirty) {
      dirty = false;
      gl.viewport(0, 0, canvas.width, canvas.height);
      gl.clearColor(0.055, 0.072, 0.098, 1.0);
      gl.clearDepth(1.0);
      gl.enable(gl.DEPTH_TEST);
      gl.depthFunc(gl.LEQUAL);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

      const eye = getEye();
      const tgt = cam.tgt;
      const aspect = canvas.width / Math.max(1, canvas.height);
      const near = Math.max(radius * 0.02, cam.dist * 0.04);
      const far = Math.max(near * 100.0, cam.dist + radius * 4.5);
      const proj = mat4Perspective((42 * Math.PI) / 180, aspect, near, far);
      const view = lookAt(eye, tgt, [0, 0, 1]);
      const mvp = mat4Mul(proj, view);

      gl.useProgram(prog);
      gl.uniformMatrix4fv(uMvpLoc, false, mvp);
      gl.uniform3f(uEyeLoc, eye[0], eye[1], eye[2]);

      if (wireActive) {
        gl.disable(gl.BLEND);
        gl.depthMask(true);
        drawWireframe();
      } else {
        gl.disable(gl.BLEND);
        gl.depthMask(true);
        drawSolidList(opaqueList);
        if (blendList.length > 0) {
          gl.enable(gl.BLEND);
          gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
          gl.depthMask(false);
          drawSolidList(blendList);
          gl.depthMask(true);
          gl.disable(gl.BLEND);
        }
      }
    }
    if (spinActive) {
      rafId = requestAnimationFrame(renderFrame);
    }
  }

  let rafId = 0;
  function requestRender() {
    dirty = true;
    if (!rafId) rafId = requestAnimationFrame(renderFrame);
  }

  resizeCanvas();
  requestRender();
})();
</script>
</body>
</html>
`;

  const htmlBytes = Buffer.byteLength(html, "utf8");
  return {
    html,
    stats: {
      component_count: gltfRes.stats.component_count,
      skipped_count: gltfRes.stats.skipped_count,
      primitive_count: gltfRes.stats.primitive_count,
      triangle_count: gltfRes.stats.triangle_count,
      vertex_count: gltfRes.stats.vertex_count,
      binary_bytes: gltfRes.stats.binary_bytes,
      html_bytes: htmlBytes,
      width_mm: widthMm,
      height_mm: heightMm,
      z_span_mm: zSpanMm,
      archetypes: gltfRes.stats.archetypes,
    },
  };
}
