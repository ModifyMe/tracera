# Lessons Learned: PCB Manufacturing, DRC & Footprints

> Distilled from auditing Tracera against Ucamco Gerber X2, Excellon 2, KiCad 8, JLCPCB PCBA, and `docs/PCB_DESIGN_NOTES.md`.

## Hard-Won Invariants ("Never Do X Again")

1. **Never use unary `-` on Gerber macro variables or rely on Primitive `1` rotation:** Ucamco forbids `-$7` (use `0-$7`), and legacy CAM viewers (`gerbv`/CAM350) ignore Circle rotation — swap `(w,h)` at 90°/270° and pre-rotate corner centers for arbitrary angles. Always emit `%TF.FilePolarity,Negative*%` on soldermask (`.GTS`/`.GBS`) and `%TA.AperFunction,...*%` on apertures.
2. **Never copy KiCad's `180 - rot` bottom CPL formula into a Y-mirrored engine:** KiCad mirrors bottom parts across X; Tracera mirrors across Y (`(-x, y)`). Bottom JLCPCB rotation must be `norm_mdeg(-rot + cpl_rot_offset)`, with XY normalized to `Edge.Cuts` `(min_x, min_y)`.
3. **Never check DRC with center-point containment or AABB shortcuts on general geometry:** Center-only pour checks miss edge clearances and crossing tracks; rectangular inner-bbox edge skips miss concave notches, cutouts, and copper outside the board; AABB courtyard checks cause false positives on rotated parts.
4. **Never expand SpatialHash clearance queries by only item `a`'s clearance when deduplicating `j <= i`:** Asymmetric HV/custom net classes silently skip violations whenever `idx(low_clr) < idx(high_clr)` — always expand by `max_board_clearance`.
5. **Never model `G85` slots as point drills or omit NPTH/keepout DRC:** Check slots as oriented capsules (respecting `pad.rot_mdeg` and horizontal `sw > sl`), emit `G05` after `G85`, omit empty `-NPTH.drl`, and enforce `min_npth_to_copper`, `block_copper`, and `block_vias` keepouts.
6. **Never let exporters drop physical constraints or emit unchecked silkscreen:** `.kicad_pcb` must emit `F/B.CrtYd`, `SilkPrimitive::Circle` (Pin-1 dots), segmented ePad paste, thermal-via tenting, and zone clearances/keepouts. Auto-refdes must be `>= 1.0 mm`, clear of mask openings/edges, and checked by `DrcSilkscreen`.
7. **Never alias 2-sided `DFN` to 4-sided `QFN` or place paste over drills / below IPC-7525:** Stagger QFN ePad paste windows `>= 0.15 mm` clear of *all* `N×M` thermal vias (not only `1×1` center vias) while maintaining stencil area ratio `>= 0.66` (`0.12 mm` stencil).

## Concrete Code-Level Pitfalls Uncovered

- `tracera-export/src/gerber.rs:62-73, 168, 506-518` — `ROUNDRECT` uses `-$7` and Circle `$4` rotation; `.GTS`/`.GBS` declare `Positive` polarity; `%TA.AperFunction` omitted; auto-refdes hardcodes `0.80 mm` height with zero pad/mask clipping.
- `tracera-export/src/assembly.rs:76-118` — Bottom CPL rotation is 180° off; `Edge.Cuts` origin not subtracted; only `usb_c` defines `cpl_rot_offset_mdeg`.
- `tracera-export/src/excellon.rs:82-96, 114-128` & `zip.rs:15` — Slots ignore `pad.rot_mdeg` and collapse when `sw > sl`; no `G05` reset after `G85`; empty `-NPTH.drl` always bundled.
- `tracera-export/src/kicad.rs:104-105, 155, 172-188, 216-220, 300-322` — Drops `F/B.CrtYd`, `SilkPrimitive::Circle`, segmented ePad paste, via tenting, and copper keepouts; hardcodes refdes at `(0, -1.5)`; omits thermal zone clearance.
- `tracera-drc/src/drc.rs:167, 400, 461, 500, 538, 574, 594, 628` — Missing NPTH/PTH-to-copper, cutouts, out-of-board checks, `block_copper`/`block_vias` keepouts, pour-edge/spoke clearance, slot-capsule drill checks, inter-component mask bridges, component-to-edge clearance, `Out`-vs-`Out` ERC, non-`"GND"` ground nets, and 4 dead `ViolationKind`s (`DrcSilkscreen`, `LintStub`, `LintDecouplingLoop`, `LintPlaneSplit`).
- `tracera-drc/src/connectivity.rs:82-101, 174, 263` — `segment_touches_pour` skips `shape.holes`; pad/via-to-pour checks only center point.
- `tracera-lang/src/eval.rs:837-868` & `tracera-fp/src/parametric.rs:550-571` — `dfn()` dispatches to 4-sided `qfn()`; `segmented_epad_paste` overlaps `2×2`/`3×3` vias and permits `0.31` stencil AR; Pin-1 dots/cathode bars protrude outside courtyards.

## Fast Verification Checks Before Claiming Fab Readiness

1. **Dead-rule grep:** Confirm every `DesignRules` field (`min_npth_to_copper`, `min_cutout_width`, `warn_mask_bridge`, `min_silk_*`) and every `ViolationKind` variant is actively enforced in `drc.rs`.
2. **Adversarial DRC suite:** Assert errors fire on (a) copper outside board or crossing a concave `board_poly` notch/cutout, (b) track through an NPTH hole or `block_copper` keepout, (c) `2.5 mm` HV net class placed at higher item index than a `0.15 mm` net, (d) via hitting a rotated `G85` slot end, and (e) `0.80 mm` or pad-overlapping silkscreen.
3. **External CAM round-trip:** Inspect Gerbers in `gerbv`/KiCad Gerber Viewer (rotated `ROUNDRECT` pads, `Negative` mask polarity, clipped `>= 1.0 mm` refdes); run `kicad-cli pcb drc --refill-zones` on `.kicad_pcb` (courtyards + Pin-1 dots present); verify top & bottom CPL rotations at `0°/90°/180°/270°`.
4. **PCBA DFM gate:** Verify `>= 2–3` asymmetric fiducials (`>= 3.85 mm` from edge, clear mask ring), IPC-7525 paste AR `>= 0.66`, `>= 0.15 mm` paste-to-via clearance on `2×2` QFN thermal vias, and unbroken `B.Cu` GND return plane.
