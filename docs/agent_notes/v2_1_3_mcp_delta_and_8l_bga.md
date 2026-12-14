# v2.1.3 MCP Delta Sessions, 4L Drone FC & 8-Layer BGA Escalation (Rounds 8–11)

## Summary of Empirical Progression (3-Node `tajnica` Fleet, ALL `--verify-kicad`)

Using live parallel runs across `tajnica` (`qwen4-35b-a3b`), `tajnica2` (`qwen4-35b-a3b`), and `tajnica3` (`deepseek-v4.1-flash-coder`) with persistent MCP Turn-2 delta sessions (`--mcp-delta` / `|delta=1`), plugins (`parts`, `manufacturing`, `3d`), and real `kicad-cli 9.0.2` ERC + `pcb drc --schematic-parity`:

| Round | Target | Mode | Tier / Board | Outcome | Key Root Cause Diagnosed & Fixed |
| --- | --- | --- | --- | --- | --- |
| **Round 8** | `qwen4-35b-a3b` | no-think (full) | Tier 5 (`6L` QFN-48 + dual diff pairs + DFM + `ibom` + `3d-html` + `kicad-cli`) | **PASS@T6 (171.0s)** (`ERC=0 DRC=0 UNROUTED=0 DFM_ERR=0`) | Confirmed `191b953` fiducial contrast-ring fix live end-to-end |
| **Round 9 (Post-`8d0d6f4`)** | `qwen4-t1-delta` vs `qwen4-t2-full` (A/B) | no-think+**MCP delta** vs full-file control | Tier 6 (`36x36mm` `4L` Drone FC: LQFP-32 + IMU + Baro + USB-C + 4x ESC + SWD) | **Delta: PASS@T4 (114.3s, 0 KiCad ERC/DRC!)** vs Full-file: FAIL (0/6, 5x `unrouted`) | Direct A/B proof that persistent MCP Turn-2 delta sessions + 4L+ PathFinder scheduling (`phase1_iters=3`, 8s watchdog, expanded pop reserve) unlock compact 4L Drone FC |
| **Round 9 (Post-`8d0d6f4`)** | `deepseek-t3-delta` | no-think+**MCP delta** | Tier 5 (`6L` QFN-48 + DFM + `ibom` + `3d-html` + `kicad-cli`) | **PASS@T5 (204.4s, 0 KiCad ERC/DRC!)** | Previously failed T5 in R6 & R7; MCP delta broke full-file repetition loops |
| **Round 9 Diagnostics** | `qwen4-t1-delta` & `deepseek-t3-delta` | no-think+**MCP delta** | Tier 7 (`46x34mm` `8L` 36-ball `0.8 mm` BGA + dual diff pairs 90Ω/120Ω + DFM + `ibom` + `3d-html` + `kicad-cli`) | `qwen4`: `ERC=0 UNROUTED=0 DRC=1` (T5); `deepseek`: `DRC=0 UNROUTED=0 ERC=1` (T3) | Caught (1) `eval.rs` stale auto-NC (`unused="nc"`) on Turn-2 `net_add()` rewiring and (2) `legalize()` premature exit at `0 < max_overlap <= 1_000` right after Step 2c's `60 µm` breathing-room shove |
| **Round 10 (Post-`eb09c08`)** | `qwen4-t2-vis-delta` | no-think+vision+**MCP delta** | Tier 5 (`6L` QFN-48 + DFM + `ibom` + `3d-html` + `kicad-cli`) | **PASS@T4 (101.4s)** — 2 turns & 41% faster than R8 | Caught (1) `0.8 mm` BGA inner-ball `plane-via(GND)` grid misalignment on `0.125 mm` grid and (2) `edge(...)` locked header keepout push zeroed along locked normal axis |
| **Round 11 (Post-`4773f4e`)** | `qwen4-t1-delta` | no-think+**MCP delta** | **Tier 7 (`8L` 36-ball `0.8 mm` BGA + dual diff pairs + DFM + `ibom` + `3d-html` + `kicad-cli`)** | **LIVE PASS@T5 (114.7s!)**: 26 parts, 16 nets, `tracks=227.0mm`, `vias=97`, `ERC=0 DRC=0 UNROUTED=0 DFM_ERR=0`, `board_ibom.html` (309 KB), `board_3d.html` (1.6 MB), **real KiCad 9.0.2 `sch erc` 0 errors + `pcb drc --schematic-parity` 0 errors** | Off-grid 45° BGA dogbone plane-via fallback (`try_dogbone_plane_via`) unlocked inner-ring `0.8 mm` BGA power/GND routing on `0.125 mm` grids |

## High-Leverage Engineering Fixes & Invariants (Commits `8d0d6f4`, `eb09c08`, `4773f4e`)

1. **4L+ PathFinder Budget & Watchdog Tuning (`crates/tracera-core/src/guardrails.rs`, `crates/tracera-route/src/router.rs` — `8d0d6f4`):**
   - Raised `ROUTER_WATCHDOG_MS` from `2_000` to `8_000` ms and `pair_pop_cap` floor from `10_000` to `20_000`.
   - Transition dense `4L+` boards (`n_layers >= 4 && total_pairs > 25`) to PathFinder congestion negotiation after `3` Phase-1 iterations (keeping `2L` at `6` so `ex04_qfn24_mcu_mini` preserves its clean Phase-1 iter-6 solve), with expanded `pf_pop_limit` (`+1_200_000`, cap `3_200_000`) and `p3_pop_limit` (`+400_000`, cap `3_600_000`).

2. **Turn-2 MCP Delta Auto-NC Unmarking (`crates/tracera-lang/src/eval.rs` — `eb09c08`):**
   - *Root cause:* `Evaluator.auto_unused_nc_comps` was local to one `eval_script` invocation. Across persistent MCP delta turns, pads auto-marked NC on Turn 1 by `unused="nc"` / `| unused_nc()` stayed in `comp.nc_pads` when wired on Turn 2+ via `net()` / `net_add()`, causing false `ErcShort` whack-a-mole loops.
   - *Fix:* `#[inline(never)] clear_auto_nc_for_pads()` clears `comp.nc_pads` entries whenever `net()`/`net_add()` wires a pad whose `pad.pin_type != PinType::Nc`. Explicit `| nc(...)` pads set `pad.pin_type = PinType::Nc` and remain strictly enforced by ERC.

3. **Legalizer True Fixed-Point Exit, Gauss-Seidel Polish & Edge-Locked Keepout Sliding (`crates/tracera-lang/src/placer.rs` — `eb09c08`, `4773f4e`):**
   - *Premature exit bug:* Breaking the Jacobi loop when `0 < max_overlap <= 1_000` happened *after* Step 2c applied a `0.6 × 100 µm = 60 µm` breathing-room shove, which could push a neighbor into a fresh `15 µm` courtyard overlap (`C_DEC1` vs `Y1`) and immediately exit! Fix: only exit at a true zero-overlap fixed point (`max_overlap == 0 && !any_clamped`), and run a 30-iter Gauss-Seidel sequential pairwise polish (with periodic alternate-axis escape) if Jacobi does not reach zero overlap.
   - *Edge-locked keepout sliding:* `keepout_push()` now respects `edge_lock` (`East`/`West` edge components push along `Y`; `North`/`South` push along `X`), preventing edge headers from stalling inside corner mounting-hole keepouts when `ox <= oy` pointed along the locked axis.

4. **Off-Grid 45° BGA Dogbone Plane-Via Escape (`crates/tracera-route/src/router.rs` — `4773f4e`):**
   - *Geometry proof:* On a `0.8 mm` pitch BGA (`0.40 mm` pads) with `0.40 mm` vias (`1.6 mm` 6L/8L 10:1 DFM-safe default) and `0.10 mm` clearance, the exact diagonal 4-ball dogbone center `(x ± 0.40, y ± 0.40)` has `0.566 - 0.200 - 0.200 = 0.166 mm` clearance on all four sides (66% margin). On a `0.125 mm` grid, `0.40 / 0.125 = 3.2`, so snapping to any nearby grid point shifts `>= 0.05 mm` toward a neighbor ball (`0.495 - 0.400 = 0.095 mm < 0.100 mm`) or violates `via_pad_ok`, leaving **zero** legal on-grid via sites.
   - *Fix:* `#[inline(never)] try_dogbone_plane_via()` runs strictly as a fallback when on-grid `route_plane_via_drop()` finds no entry seeds or no grid via cell (preserving 100% SHA-256 identity on all existing boards), probing exact 45° diagonal pockets (`0.40 / 0.50 / 0.325 / 0.35 / 0.45 mm` half-pitches) and short cardinal escapes with `neck_w` and full DRC clearance checks.

5. **Budget & Quality Metrics at `4773f4e`:**
   - Stripped `target/release/tracera`: **`2,557,256 B`** (`64,184 B` / `62.7 KiB` headroom under `2,621,440 B`).
   - Core `tracera spec`: **`2,199 B`** (`< 2,200 B` cap).
   - Zero new Rust crates; all Rust release tests, `clippy` (default & `--no-default-features`), all 4 official plugin Bun suites, `verify_fab.sh` (all 11 boards + KiCad ERC/DRC), and GitHub Actions CI 100% green.
