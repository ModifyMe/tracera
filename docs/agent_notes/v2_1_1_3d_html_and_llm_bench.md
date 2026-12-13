# v2.1.1 — Native `--export 3d-html` Viewer Plugin & Multi-Model `llm_bench.py` Upgrades

## Summary of Changes

1. **Native Offline `--export 3d-html` in `plugins/tracera-plugin-3d/` (0 bytes added to Rust core):**
   - Added `"3d-html"` to `export_formats` in `tracera-plugin.json` and `PLUGIN_MANIFEST` in `src/index.ts`, emitting `board_3d.html` (`text/html; charset=utf-8`).
   - Created `src/viewer_html.ts` exporting `exportDetailed3dHtml(board, options?)`, which delegates geometry generation to `exportGltfDetailed(board)` and wraps the 12-material PBR glTF 2.0 assembly into a 100% self-contained offline WebGL2/WebGL1 HTML viewer.
   - Added Bun tests in `test/plugin.test.ts` validating JSON-RPC `export/generate` (`3d-html`), stdio NDJSON streaming, zero external URLs, valid JS syntax via `new Function()`, Z-up `lookAt(eye, tgt, [0, 0, 1])`, mobile touch invariants, determinism across shuffled components, and XSS escaping.

2. **Round 2 Multi-Model `scripts/llm_bench.py` Upgrades:**
   - Extended `--worker` spec to `name=http://host:port/v1|model|task_ids_csv|vision(0/1)[|think(0/1)]` (defaulting `think=0` when omitted for backward compatibility).
   - Passed `"chat_template_kwargs": {"enable_thinking": False}` for `think=0` workers and added `strip_think_tags()` before ```` ```trc ```` extraction.
   - Added `--timeout` (default `240` s), raised default `--max-tokens` to `8192` with automatic `12288` minimum for `think=1` workers (`--think-max-tokens` override), added concise-comment system prompt guidance, and printed + saved (`summary.md`) a per-model Markdown scorecard table.

## Key Engineering Lessons & Invariants

1. **Z-Up Camera Orientation & Thin-Copper Depth Precision:**
   - `gltf-detailed` exports PCBs horizontally in the XY plane with `+Z` up (Top components `+Z`, Bottom components/THT tails `-Z`). Using spherical orbit with `lookAt(eye, tgt, [0, 0, 1])` and clamping elevation `phi` to `±(π/2 - 0.015)` keeps `Top` (`+X` right, `+Y` up) and `Bottom` presets aligned without pole gimbal flip.
   - Computing dynamic clip planes (`near = max(radius * 0.02, dist * 0.04)`) preserves sub-micron 24-bit depth resolution so 35 µm copper pads/traces never Z-fight against the FR-4 substrate.

2. **Mobile Touch Gestures Without Browser Hijack:**
   - Applying `touch-action: none; overscroll-behavior: none; user-select: none;` on `html`, `body`, and `#gl-canvas` plus dedicated `{ passive: false }` listeners (`touchstart`, `touchmove`, `touchend`, `touchcancel`) calling `e.preventDefault()` eliminates Safari/Chrome pull-to-refresh and pinch-zoom page hijacking.
   - Re-anchoring 1-finger orbit coordinates inside `touchend` when `e.touches.length === 1` prevents abrupt camera jumps when lifting one finger after a 2-finger pinch-pan gesture.

3. **WebGL2 Primary + WebGL1 Fallback Compatibility:**
   - Writing shaders in GLSL ES 1.00 allows the exact same PBR lighting + Fresnel + two-pass opaque/`BLEND` pipeline to run natively on both WebGL2 and WebGL1 contexts.
   - Because `gltf-detailed` emits `UNSIGNED_INT` (`5125`) index buffers, WebGL1 contexts must probe `OES_element_index_uint` and fall back to `Uint16Array` (when vertex count ≤ 65,535) or expanded `drawArrays` (for large meshes) so older GPUs render every triangle without error.

4. **XSS-Safe Self-Contained glTF Embedding:**
   - Serializing embedded glTF JSON directly into an inline `<script>` requires escaping `</` → `<\/`, `<!--` → `<\!--`, and U+2028/U+2029 so no payload string can break out of `<script>`.
   - All HTML-interpolated metadata (`<title>`, HUD heading, stats) uses `escapeHtml()`, while dynamic material legend entries are built via `document.createElement` + `textContent` (never `innerHTML`), and zero `http://`/`https://` URLs are emitted anywhere in the document.

5. **Thinking vs No-Think Local Inference Hygiene (`llm_bench.py`):**
   - Local OpenAI-compatible servers (`Strata` `qwen4-35b-a3b` and `llama-server` `deepseek-v4.1-flash-coder`) honor `"chat_template_kwargs": {"enable_thinking": False}` to disable long reasoning chains on no-think runs, but may still emit a stray leading `</think>` token (or close a prompt-injected `<think>` tag). Stripping complete `<think>...</think>` blocks and any leading/trailing `</think>` prefix before extracting ```` ```trc ```` prevents false `no_code_block_or_truncated` failures and keeps multi-turn context clean.
   - Raising `--max-tokens` to `8192` (no-think) / `12288` (thinking), setting `--timeout 240`, and explicitly instructing models to avoid long ASCII comment banners prevents premature truncation on complex 4-layer boards.
