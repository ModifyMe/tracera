# v2.1.1 AI-Ergonomics Upgrades — Lessons Learned

## Local LLM Failure Modes Solved (35B / Coder Runs on `tajnica1–3`)

1. **Single-pad `CompRef` passed directly into `net()` / `net_add()` / `net_remove()`**
   - *Failure mode:* Models routinely write `TP1 = testpoint(1.0)` and then `net("VBUS", [..., TP1])` without `.1`, hitting a generic `"net pad list items must be pad references"` error.
   - *Fix (`eval.rs` — `resolve_comp_single_pad`, `flatten_pad_list`):* Inspects `comp.pads` for electrical copper pads (`pad.has_copper()`). Exactly 1 copper pad auto-resolves to `PadRef::new(refdes, pad.id)`; 0 copper pads (e.g., NPTH `hole()`) returns a clear `"has no electrical copper pads"` error; `> 1` copper pads returns an actionable error showing a concrete example (`like J1.CC1`) plus available aliases and physical pad IDs.

2. **Blind unknown-pad errors on pre-aliased footprints (`usb_c()`, `ch340c()`, `ams1117()`, etc.)**
   - *Failure mode:* Models try `usb_c() | pins(1="VBUS")` or `J1.BAD`, receiving only `"has no physical pad '1'"` with zero clue that `usb_c` is already pre-aliased (`VBUS`, `GND`, `CC1`, `CC2`, `DP`, `DN`, `SBU1`, `SBU2`, `SHIELD`) and uses alphanumeric pad IDs (`A1`, `A4`, `A5`, ...).
   - *Fix (`eval.rs` — `format_available_pads`):* Single `#[inline(never)]` deterministic formatter capped at 12 sorted aliases + 16 distinct pad IDs (with `, ...` truncation), wired into `pins(...)`, `resolve_field` (`comp.PAD` / `comp["PAD"]` / `comp[1]`), `pin_types(...)`, `nc(...)`, and multi-pad `CompRef` net errors.

3. **Unconnected-pin ERC loops on pre-aliased footprints & `unused="nc"` semantics**
   - *Failure mode:* Previously, `unused="nc"` only marked *un-aliased* pads at `commit_component` time. On pre-aliased footprints like `usb_c()` (where `DP`, `DN`, `SBU1`, `SBU2`, `SHIELD` already have aliases), `usb_c(unused="nc")` marked nothing as NC, leaving models stuck in multi-turn ERC retry loops—while `header()` rejected `unused="nc"` outright, and `| nc("A6")` failed because `nc()` only accepted a list `nc(["A6"])`.
   - *Fix (`eval.rs` + `drc.rs`):*
     - Track `auto_unused_nc_comps: BTreeSet<String>` on `Evaluator` (zero `BoardState` schema changes!) and run `finalize_unused_nc()` right before `drc()`/`erc()` and at the end of `eval_script()`—marking every unconnected copper pad in `comp.nc_pads` while leaving `pad.pin_type` untouched (so explicit `| nc(...)` wired-pin `ErcShort` checks stay strict, while mid-script `erc()` followed by wiring a pad cleanly unmarks that pad).
     - Added universal `| unused_nc()` pipe on both `CompDraft` and `CompRef`, enabled `unused="nc"` on `header(...)` (completing coverage across all multi-pin footprints), and extended `| nc(...)` to accept single-string (`| nc("A6")`), variadic (`| nc("A6", "B6")`), and list (`| nc(["A6"])`) forms.
     - Appended `(add | unused_nc() or | nc("<pad>"))` directly to `ErcUnconnectedPin` messages in `drc.rs` (crucial because MCP's `FailVerify` top-3 summary prints `v.message` verbatim without `v.hint`).

4. **Spurious `stitch_vias("GND")` failures on 2-layer single-pour boards**
   - *Failure mode:* Models copy the 4L/dual-pour idiom `pour("GND", layer="bottom")` + `stitch_vias("GND", pitch=5.0)` onto 2L boards, failing hard with `"requires copper pours on at least 2 layers"` and triggering full script rollback.
   - *Fix (`eval.rs`):* Validate net existence and count distinct poured layers with a zero-alloc `u8` bitmask (`1u8 << p.layer.idx()`, preferring materialized `state.pours` when present and falling back to `state.plane_intents` under `NoopHooks`). `0` pours or unknown net still errors; `1` poured layer gracefully logs `"stitch_vias('GND') skipped: only 1 poured layer"` and returns `Ok(Val::Unit)`.

## Rust & Binary-Size Pitfalls

- **Binary size actually shrank by 3,304 B:** `target/release/tracera` went from `2,552,256 B` to **`2,548,952 B`** (`72,488 B` / `70.8 KiB` headroom under the `2.5 MiB` / `2,621,440 B` cap).
- **What kept size lean:**
  - Marking all new error/formatting helpers `#[inline(never)]` (`format_available_pads`, `resolve_comp_single_pad`, `finalize_unused_nc`).
  - Building `format_available_pads` purely with `String::push_str` instead of `format!` / `Vec<String>::join`.
  - Using a `u8` bitmask (`count_ones()`) instead of `BTreeSet<Layer>` for distinct pour-layer counting.
  - Keeping `EvalHooks` / `BoardState` unchanged by deferring `unused_nc` finalization inside `Evaluator`.
- **Subtle invariant to preserve:** `drc.rs` `run_erc` checks `pad.pin_type == PinType::Nc || comp.nc_pads.contains(&pad.id)` for *wired* NC shorts. Never blindly insert all pads into `nc_pads` at component-creation time before `net(...)` statements run; always finalize against `state.nets`, and preserve `pad.pin_type == PinType::Nc` as the discriminator for explicit `| nc(...)` marks.

## Recommendations for Future LLM / DSL Ergonomics

1. **Always put 1-turn fix snippets in `v.message`, not only `v.hint`:** MCP's compact `FailVerify` summary surfaces `v.message` (top 3 violations); any critical remediation syntax must live inside `v.message` and be executable verbatim by the evaluator.
2. **Audit remaining `EvalHooks` / `eval.rs` error paths from live benchmark logs:** Look for other "copied from 4L to 2L" idioms (e.g., `via(..., to="in1")` on 2L boards or `pour` on inactive layers) and ensure errors immediately list valid active layers/values.
3. **Turn-2 incremental `unused_nc` persistence (optional v2.2):** If an agent creates `J1 = usb_c(unused="nc")` on Turn 1 and later wires `J1.DP` on Turn 2 via `net_add(...)`, persisting an `unused_nc: bool` flag on `Component` (or unmarking non-`PinType::Nc` `nc_pads` when wired in a future schema bump) would make Turn-2 re-wiring of auto-NC pins seamless too.
