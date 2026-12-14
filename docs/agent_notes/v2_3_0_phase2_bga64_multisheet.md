# v2.3.0 Phase-2 Empirical Loop: Tier 6–7 Reliability, Topology-Aware Placement, 64-Ball HDI BGA & 64-Part Multi-Sheet FC (Rounds 12–15)

**Commits:** `dc09ccd`, `720de26`, `269bed5`, `948d566` (on `main`, starting from `v2.2.0` / `a32ce46`)
**Verification:** Every benchmark run verified end-to-end with `--mcp-delta --verify-kicad` (real `kicad-cli 9.0.2` schematic ERC + PCB DRC `--schematic-parity`), offline `ibom` + `3d-html` + schematic PNG exports, and zero-dependency-bloat CI (`2,587,120 B` stripped binary `< 2.50 MiB`, `2,199 B` core spec `< 2,200 B`, 288 Rust release tests, all 4 plugin `bun test` suites, 11/11 `verify_fab.sh` + `no_npth_probe`).

---

## 1. Empirical Benchmark Progression (Rounds 12–15)

All 3 local `tajnica` GPU nodes ran live in parallel:
- `tajnica` (`qwen4-t1`): `qwen4-35b-a3b` (~94 tok/s)
- `tajnica2` (`qwen4-t2`): `qwen4-35b-a3b` (~94 tok/s)
- `tajnica3` (`deepseek-t3`): `deepseek-v4.1-flash-coder` (~31 tok/s)

| Round | Tier / Task | `qwen4-35b-a3b` | `deepseek-v4.1-flash-coder` | Key Engineering Breakthroughs |
|---|---|---|---|---|
| **R12** | **T6** (4L Drone FC) | **2/2 (100%)** (`T3` 84s, `T4` 135s) | **1/1 (100%)** (**1st DeepSeek T6 PASS@T4**, 125s) | `dc09ccd`: 4L+ inner-backed outer pours (`layer_mult=1`), PathFinder 1.5x heuristic, `clear_nc()`, pad-resolved `UNROUTED`, concrete `at(x,y)` bottleneck shift hints |
| **R12** | **T7** (8L 36-Ball BGA) | 0/2 (hit `copper_oz=0.5`, backwards `usb_c`, BGA power via-sharing) | **1/1 (100%)** (**1st DeepSeek T7 PASS@T5**, 215s) | Exposed BGA inner power-cluster via-sharing & backwards edge overhang bugs |
| **R13** | **T6** (4L Drone FC) | **3/4 (75%)** -> **R12–R13 combined: 5/6 (83%)** | **1/1 (100%)** -> **R12–R13 combined: 2/2 (100%)** | `720de26`: BGA 45° signal dogbone escape + plane-via sharing, 3-pad coupled diff-pairs, `autoplace()` / `legalize(optimize=true)`, `copper_oz=0.5`, overhang pad DRC, 6 `modules/std/*.trc` |
| **R13** | **T7** (8L 36-Ball BGA) | **2/4 (50%)** (`T4` 97s, `T6` 149s) | — | Router unrouted failures nearly eliminated on 8L BGA |
| **R14** | **T7** (8L 36-Ball BGA, `--std-modules`) | **2/4 (50%)** (`qwen4-t1`: **2/2 = 100%**, `T6`/`T6`; `qwen4-t2`: 0/2 due to 4× sequential `eval_runtime_error`s) | 0/1 | `269bed5`: `.kicad_pro` microvia annular-width parity (`min(via, microvia)` = `0.050 mm`) + `clearance=0.15` BGA pour guidance |
| **R14** | **T8A** (8L 64-Ball HDI BGA + 3× Diff Pairs) | **1/2** (**1st T8A PASS@T6**, 207s, `27p/20n`, 2 HDI vias, 0 KiCad errors!) | 0/1 | First live 64-ball 0.8 mm BGA + HDI micro/blind vias + 90Ω/120Ω/100Ω diff pairs |
| **R14** | **T8B** (6L 50+ Part Multi-Sheet FC) | `qwen4-t2` solved on T6 (`64p/36n`, `ERC=0 DRC=0 UNROUTED=0`, 0 KiCad errors when run with `manufacturing,3d`) | 0/1 | Caught missing `"manufacturing"` plugin in `t8b` harness dict + 15-line error truncation |
| **R15** | **T7** (8L 36-Ball BGA) | **3/4 (75%)** (`T4` 99.6s, `T4` 103.1s, `T5` 107.5s; `qwen4-t1` **4/4 = 100%** across R14–R15!) | 0/1 | `948d566`: Multi-error preflight collection in `eval_script` (with cascade suppression) collapsed 4-turn typo loops into 1 turn! |
| **R15** | **T8A** (8L 64-Ball HDI BGA + 3× Diff Pairs) | **1/2** (`PASS@T4` 134.4s, `27p/20n`, 1 micro + 1 blind via, `ibom` 346 KB, `3d` 2.0 MB, 0 KiCad errors) | **1/1 (100%)** (**1st DeepSeek T8A PASS@T4**, 182.9s, `30p/20n`, 1 micro + 1 blind via, `ibom` 313 KB, `3d` 1.8 MB, 0 KiCad errors!) | **Both `qwen4` and `deepseek` passed 8L 64-ball HDI BGA in 4 turns!** |
| **R15** | **T8B** (6L 64-Part Multi-Sheet FC SBC) | **1/2** (**OFFICIAL CLEAN PASS@T5**, 268.6s, `64p/37n`, 695.9mm tracks, 181 vias in 2 router iters, `ibom` 481 KB, `3d` 2.7 MB, `sch.png` 618 KB, 0 KiCad errors!) | — | First official clean Tier 8B pass with full KiCad 9 ERC+DRC parity |

---

## 2. High-Leverage Architecture Upgrades Shipped

1. **4L+ Inner-Backed Outer Pours & PathFinder Focus (`dc09ccd`):**
   - On 4L+ boards, an outer poured layer whose net already has a dedicated inner plane (`In1..In6`) uses `layer_mult = 1` instead of `3`, preventing 4L `In1=GND, In2=3V3, Bottom=GND` stackups from needlessly starving the bottom routing layer.
   - Phase-2 PathFinder uses a `1.5x` A* heuristic, clamps outer `layer_mult <= 2`, and skips redundant exhaustive corridor passes when congestion is already resolved.
   - Actionable diagnostics: `UNROUTED` lines resolve coordinates to nearest `Ref.Pad`; bottleneck components print concrete `try REF | at(x, y)` shift vectors; 2-pin passives hint `wire via net_add(...)` instead of `nc()`; added `| clear_nc()`.
2. **BGA Dogbone Escape, Plane-Via Sharing & 3-Pad Coupled Diff Pairs (`720de26`):**
   - `try_dogbone_signal_escape` escapes trapped inner-ring 0.8 mm BGA signal balls via off-grid 45° diagonal vias (`±pitch/2`) to open inner routing layers.
   - `route_single_net` tracks `connected_smd_pts` and performs a 2-pass retry so inner-ring BGA power/GND balls share adjacent neighbor plane vias when blocked on all 4 diagonals.
   - `route_coupled_diff_pair_chain3` routes 3-terminal `USB-C -> ESD -> MCU` diff pairs as two coupled 2-terminal legs (`src -> mid`, `mid -> dst`).
3. **Deterministic Topology-Aware Placement (`720de26`):**
   - `optimize_placement()` exposed as `autoplace()` and `legalize(optimize=true)` runs 20 iterations of damped connectivity-weighted force-directed attraction (flat CSR adjacency, `BTreeMap` order, zero heap thrash) + 90° HPWL rotation optimization while anchoring `edge()` connectors and mounting holes, followed by `legalize()`.
4. **Tier-1 Reusable Standard Modules (`modules/std/*.trc`, `720de26`):**
   - Added 6 KiCad-9-ERC/DRC-clean modules (`usbc_5v`, `ldo_3v3`, `xtal_3225`, `i2c_pullups`, `can_bus`, `mosfet_lowside`) loaded through `SandboxModuleLoader` (`--module-dir modules`), adding **0 bytes** to the Rust binary.
5. **KiCad 8/9 Microvia Annular-Width Parity (`269bed5`):**
   - `export_kicad_pro` sets `"min_via_annular_width"` to `min(min_via_annular_nm, min_microvia_annular_nm)` (`0.0500 mm`) when `allow_microvias == true`, eliminating false-positive `kicad-cli 9.0.2` DRC failures on JLCPCB `0.10/0.20 mm` laser microvias.
6. **Multi-Error Preflight Collection With Cascade Suppression (`948d566`):**
   - `eval_script` collects up to 8 independent top-level statement errors in a single pass (aborting before heavy `legalize`/`autoroute`/`stitch_vias` calls and suppressing cascading `undefined identifier '<X>'` errors from failed assignments) while preserving identical transactional rollback and single-error messages. Collapsed 4-turn Turn-1 typo loops into 1 turn, lifting Tier 7 on `qwen4` from 50% to 75% and cutting Tier 8A solves to 4 turns.

---

## 3. Golden Lessons Learned (Phase 2)

1. **0.8 mm BGA Pour Anti-Pad Physics:** On `0.8 mm` pitch BGAs with `0.40 mm` through-vias, `clearance=0.25` creates `0.90 mm` anti-pads (`> 0.80 mm` pitch), pinching inner plane copper into disconnected islands. Using `clearance=0.15` yields `0.70 mm` anti-pads with a continuous `0.10 mm` copper web.
2. **Fail-Fast Eval Starves Multi-Turn Agent Budgets:** On complex 100+ line boards, aborting on the first bad pin alias (`Y1.XTAL_IN`, `U_CAN.VCC`, `J_CAN.GND`, `J_USB.USB_DP`) burns 3–4 turns before routing ever runs. Multi-error preflight collection with `failed_assigns` cascade suppression is a huge reliability multiplier for < 1.5 KiB binary cost.
3. **Overhanging Edge Connectors Need Pad-In-Board DRC:** Setting `allow_edge_overhang = true` on `usb_c` cannot exempt copper pad centers from lying inside the board outline; explicitly checking pad centers catches backwards `rot(180)` edge placements before routing.
4. **Binary & Spec Budgets Stayed Green Throughout:** By putting reusable circuits in `modules/std/*.trc` (0 B Rust), using flat CSR `Vec`s in `placer.rs`, marking cold helpers `#[inline(never)]`, and offloading detailed guidance to `--topic routing`/`plugins`, the stripped binary stayed at `2,587,120 B` (`< 2.50 MiB`) and core spec stayed at `2,199 B` (`< 2,200 B`).
