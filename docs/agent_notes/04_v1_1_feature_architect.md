# Lessons Learned: v1.1 Feature Blueprints & Adversarial Hardening

## 1. What Held Up vs. What Adversarial Review Caught

- **Diff-Pair Meander Pass (`tracera-route`):**
  - *Held up:* 45°-double-chamfered trombone bumps (all 135° bends, zero acid traps), `F.Cu`-first preference preserving `B.Cu` ground planes, binary-searched DRC-gated amplitudes, and mid-segment T-tap exclusion.
  - *Caught & hardened:* Summing all track segments mismeasures multi-pad and via-bridged nets (upgrade skew metric to pad-to-pad electrical path + via barrel Z-length `thickness_nm`); meanders must also verify `outline.cutouts`, explicit same-net self-clearance, and post-commit `net_connected_components`; USB-C twin-pad breakout should stay `F.Cu`-only before meandering.
- **Pad & Via Teardrops (`tracera-core` / `route` / `export` / `render`):**
  - *Held up:* Exact circle-to-circle external bitangent geometry (`G36`/`G37` convex regions in Gerber, `fill_polygons_even_odd` in PNG) and pouring-stage foreign subtraction.
  - *Caught & hardened:* **Do not emit KiCad `(zone (priority 1))` teardrops** — `kicad-cli --refill-zones` evaporates thin tips below `min_thickness`, floods thermal reliefs, and punches clearance craters; emit **KiCad 8 native `(teardrops ...)`** on `(pad)`/`(via)`. **Do not apply bitangents to rectangular SMD pads or thermal-relieved pads** — scope strictly to drilled junctions (vias + non-thermal PTH pads). **Do not derive teardrops lazily in exporters** — materialize once into `BoardState.teardrops` in `tracera-route` before `materialize_pours` so DRC, pours, Gerber, and PNG share one source of truth.
- **IPC-2152 / IPC-2221 Helpers (`tracera-core` / `lang` / `drc`):**
  - *Held up:* Bare Column B2 as the safety default, `LintHighVoltageCoated` warning whenever `coated=true` above `30 V`, and `.max()` composition with explicit `width=`/`clearance=`.
  - *Caught & hardened:* Linear `1/oz` scaling under-sizes 2 oz traces by 20–25% and linear high-current extrapolation under-sizes 10 A by 25% — use **`oz^-0.65`**, log-log interpolation (`I^1.38` above 5 A), and `(10/dT)^0.61` (`5..100°C`). Also lift `drc.rs:415`'s same-footprint pad exemption whenever `req > rules.min_clearance_nm` so HV pin-to-pin arcing on a single IC is never silently skipped.
- **Zero-Install WASM (`tracera-wasm`):**
  - *Held up:* Dependency audit pinpointed `router.rs`'s `Instant::now()` as the sole runtime panic trap across all 7 engine crates; the 10-line `#[cfg(not(target_arch = "wasm32"))] Watchdog` guard is clean and zero-cost.
  - *Caught & hardened:* Adding a `wasm-bindgen` crate immediately pulls `syn`/`proc-macro2` into `Cargo.lock` and cannot be verified without `wasm32-unknown-unknown` installed. Fence the crate to v1.2 while shipping only the `Watchdog` guard + `native` feature gate now.

## 2. Top 6 Engineering Rules for Minimal-LOC, Zero-Bloat Rust EDA

1. **Materialize Once, Consume Everywhere:** Never derive physical copper (teardrops, auto-refdes, pours, slots) lazily inside exporters or renderers. Materialize into `BoardState` before DRC so DRC, pours, Gerber, KiCad, PNG, and SVG operate on identical geometry.
2. **Emit Spec-Native Target Constructs, Not Geometry Hacks:** Emulating KiCad teardrops with priority-1 zones or Gerber macros with `$` sign-negation tricks breaks downstream CAM and `kicad-cli --refill-zones`. Target exact versioned semantics (`20240108`, Ucamco RS-274X).
3. **Couple Router, Pour, and DRC Invariants Atomically:** Never tighten a DRC rule (HV clearance, PTH drill walls, cutouts) in a separate phase from the router and pour engine; share geometry primitives (`pad_slot_capsule`, clearance expansion) to prevent `--strict` regressions.
4. **Verify Physical Scaling Laws Across Corners, Not Just Nominal Rows:** Tables matching 1 oz / 10°C anchor points can still be 20–25% non-conservative at 2 oz or 10 A. Validate exponents (`oz^-0.65`, log-log $I^{1.38}$, `(10/dT)^0.61`) at extreme operating corners.
5. **Guard Every Same-Net & Same-Footprint Exemption:** Blanket exemptions hide real defects — same-footprint pad skips miss HV arcing, and same-net skips in meanders miss self-shorting or broken T-taps. Narrow every skip with an explicit physical predicate.
6. **Ship Portability Seams Early, Fence Heavy Toolchains:** Land zero-dependency `#[cfg]` boundaries (`Watchdog`, `native` feature) in core immediately, and keep proc-macro / target-specific crates (`wasm-bindgen`) fenced until their target toolchain is live in CI.
