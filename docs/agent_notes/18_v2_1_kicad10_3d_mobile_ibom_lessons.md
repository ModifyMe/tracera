# Lesson 18 — Real-World Hardware Stress-Testing (Paper Wasp 01 + 6L KiCad 10.0 `LEVIA-H7`)

**Context:** After shipping Tracera `v2.1.0`, we tested real hardware exports on mobile (Paper Wasp 01 ESP32-S3 flight controller) and stress-tested a complex 6-layer STM32H743 BGA KiCad 10.0 board (`piecol/LEVIA-H7`: `4.54 MB`, 173 parts, 126 nets, 552 vias, 530 zones).

## Key Lessons Learned

1. **Synthetic unit tests never catch real-world visual/mobile bugs — test on actual phone browsers and messy real KiCad repos:**
   - **3D pin-header misclassification:** `ESP32-S3-WROOM-1` has an exposed GND thermal pad with internal PTH vias. Because `classify.ts` had a catch-all `else if (pthPresent) -> HeaderJstTerminal (8.5 mm)`, an SMD RF module sprouted 41 giant `8.5 mm` gold pin-header spikes + `3 mm` tails sticking out the bottom of the PCB.
     - *Rule:* Never classify `U*`/`IC*`, SMD-majority footprints (`smdCount > pthCount`), or flat solder/test/mounting pads as `HeaderJstTerminal`. Explicitly model `RfShieldModule` (`wroom`/`esp32`/`nrf`/`lora`/shielded modules) and only draw tall gold pin posts on true PTH pin headers.
   - **Word-boundary substring traps:** `fp.includes("osc")` matched `Bosch_LGA-*` sensors (`BMI270`, `SPA06-003`) as `Crystal`! Always match token boundaries for short 2–3 letter acronyms (`osc`, `ic`, `led`, `pad`).
   - **glTF Z-up vs Y-up viewer mismatch:** `gltf_detailed.ts` emits PCB coordinates in Z-up (board flat in XY, height in +Z). A Y-up WebGL camera stands the PCB vertically like a wall (`99 × 12 mm` instead of `99.8 × 90.8 mm`). Always align the 3D viewer camera (`up = [0, 0, 1]`) and studio lights with the exporter's Z-up frame.
   - **Mobile touch gesture hijacking & scroll starvation:**
     - Without `touch-action: none; overscroll-behavior: none;` + non-passive `{ passive: false }` `touchstart`/`touchmove` `preventDefault()`, mobile browsers cancel pointer drags after 1 step to initiate page scroll / pull-to-refresh.
     - On `<= 900px` screens, locking `html, body { height: 100%; overflow: hidden; }` with a stacked canvas + wrapped header leaves only 1 row of the BOM table visible. Use a dedicated mobile top switcher (`Board | BOM | Nets | DFM`) giving 100% height to scrollable lists and ~80% to the canvas.
     - Keep dense `DFM` diamond markers **OFF by default** on the canvas (auto-enabling when opening the `DFM` tab) so the board stays readable.

2. **KiCad 10.0 (`version 20260206`) breaking format changes:**
   - KiCad 10.0 dropped integer net IDs completely: pads, segments, arcs, vias, and zones use string-only `(net "+5V_SYS")` with no top-level `(net ID "NAME")` table. Parsers must support both `(net <int> "<str>")`/`(net <int>)` (KiCad 6–9) and `(net "<str>")` (KiCad 10.0) and discover nets from all copper primitives.
   - Real 6-layer boards with filled copper pours routinely exceed `4 MiB` and `250k` S-expression tokens (`LEVIA_H7.kicad_pcb` is `4.54 MB` with 530 zones, 511 of which are teardrop fillet zones). Input guardrails need `32 MiB` / `2.5M` tokens (and plugin stdout `16 MiB`), and teardrop fillet zones must be filtered out of `plane_intents`/`pours`.
   - Importing a 4L/6L/8L `.kicad_pcb` with default `jlcpcb_2l` (`0.150 mm`) rules triggers hundreds of false trace-width violations; always auto-select stackup-matched rules (`jlcpcb_4l`/`6l`/`8l`) unless `--rules` is explicitly passed.

3. **Zero-feature-loss binary size discipline pays off repeatedly:**
   - Replacing one-off `BTreeMap`/`BTreeSet` monomorphizations (e.g. `BTreeMap<(&str, &str), &str>`, nested `BTreeMap<(u8, u8), BTreeMap<i64, Vec<DrillHit>>>`, `BTreeMap<String, PersistentWorker>`) with compact sorted `Vec`s saved **`-63.8 KiB`** with byte-identical Gerber/Excellon/KiCad outputs across all 11 reference boards, keeping `v2.1` cleanly at **`2.43 MiB`** (`67+ KiB` headroom under `2.50 MiB`).
