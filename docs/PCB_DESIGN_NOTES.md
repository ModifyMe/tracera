# PCB Design Engineering Notes & Tracera Compliance Audit

Distilled from **JLCPCB 2-Layer Capabilities**, **Rick Hartley (*How to Achieve Proper Grounding*)**, **Sierra Circuits DFM & Via Guides**, **IPC-2152 / IPC-2221**, and **Eric Bogatin / Phil's Lab (SI/PI & PCBA DFM)** — cross-checked against Tracera v0.1.0.

---

## 1. Fundamental Physics & 2-Layer Grounding (Rick Hartley)

1. **Fields, not just copper:** Signal energy travels in the electromagnetic field between the trace and its nearest reference plane. Every forward signal current induces a simultaneous **return current** in the adjacent plane.
2. **Path of least inductance (HF) vs. resistance (DC):**
   - DC / low-frequency return currents spread across the lowest-resistance path.
   - Fast edges (clocks, USB, SPI, PWM, digital ICs) return **directly underneath the signal trace** (lowest loop inductance).
3. **The Golden Rule of 2-Layer PCBs:**
   - Dedicate **one full layer (`B.Cu`) to a solid, unbroken GND plane**.
   - Route almost all signals on **`F.Cu`** directly over that plane.
   - Keep any `B.Cu` crossings to **tiny short jumpers** — never run long parallel tracks on `B.Cu` that slice the GND plane into slots (forcing return currents into huge EMI loops).
   - **Never split analog and digital ground planes** unless you have a textbook isolation barrier; instead, partition analog and digital *components* into separate zones over one unified ground plane.
   - **When to move to 4 layers:** High-speed controlled-impedance buses (DDR, USB-HS, Ethernet, fast MCUs with dense pinouts) where 2 layers cannot preserve unbroken return paths.

**Tracera Check:** ✅ **Verified.** `tracera-route` switches into 2-layer plane-preserving mode whenever `pour("GND", layer="bottom")` is declared (`F.Cu` isotropic primary, `B.Cu` `6×` step cost jumpers, split-plane heal via Union-Find).

---

## 2. Decoupling Capacitors, Loop Inductance & Tombstoning (Eric Bogatin / Phil's Lab)

1. **Minimize total loop inductance (`L_loop = L_ESL + L_pads + L_traces + L_vias`):**
   - Traces add roughly **`~1 nH / mm`** of inductance; on 2-layer boards (`1.6 mm` thick FR-4), physical proximity between the IC power pin, decoupling cap, and GND via is critical to stop rail sag & ground bounce.
   - Connect the IC power pin directly to the cap pad with a short wide trace, and drop a dedicated GND via right beside the cap's GND pad.
2. **Avoid the "3-value superstition":** Don't blindly place `10 µF + 100 nF + 10 pF` on every pin — parallel resonances can create impedance spikes. Use well-chosen low-ESL bulk + local `100 nF` decoupling sized to the IC's datasheet.
3. **Prevent Tombstoning (Reflow Drawbridging) on `0402`/`0603` passives:**
   - Caused by **thermal imbalance** during reflow (one pad connected directly to a massive copper plane sinks heat while the other pad melts first and pulls the part upright).
   - **Rules:** Use symmetric IPC-7351 pad dimensions, balance copper connections on both pads, use **thermal reliefs** when pads connect to pours, and **never** drop an unplugged via directly inside an SMD `0402`/`0603` pad on standard 2-layer boards (molten solder wicks down the barrel).

**Tracera Check:** ✅ **Verified.** Tracera uses IPC-7351 symmetric chip pads, enforces pad-only thermal reliefs (never on vias), prevents auto-routed via-in-pad on SMD pads (forces a short fanout stub outside the pad), and staggers QFN `epad` paste windows `>= 0.15 mm` clear of thermal via drills.

---

## 3. Manufacturing & DFM Rules (JLCPCB 2-Layer & Sierra Circuits)

| Parameter | JLCPCB 2-Layer Standard | Notes / Gotchas | Tracera Status |
|---|---|---|---|
| **Min trace / space (1 oz)** | `0.127 mm` (`5 mil`) | Default `0.15 mm` (`6 mil`) gives better yield | ✅ `0.15 mm` (`jlcpcb_2l`), `0.127 mm` (`jlcpcb_2l_tight`) |
| **Min trace / space (2 oz)** | `0.20 mm` (`8 mil`) | Automatically stricter on thick copper | ✅ Auto-scaled via `copper_oz=2` |
| **Via drill / OD / annular ring** | `0.30 / 0.60 mm` (`0.15 mm` ring safe) | `0.15 mm` annular ring avoids drill breakout; `0.20 mm` drills add fees/risk on 2L | ✅ Default `0.30/0.60 mm` (`0.15 mm` ring); DRC checked |
| **Solder mask dam (bridge)** | `0.10 mm` green / `0.13 mm` black & white | Below min dam, fab strips the mask web → solder bridging on `0.5 mm` pitch ICs | ✅ `0.10 mm` DRC error, adaptive clamp targets `0.125 mm` *(use green mask for `0.5 mm` pitch or `>=0.13 mm` for black/white)* |
| **Plated / NPTH slots** | PTH `>= 0.50 mm` (len `>= 2×` w) / NPTH `>= 1.0 mm` | Round CNC bits cannot mill sharp 90° inner corners | ✅ `0.60 mm` min slot (`G85`), `1.0 mm` min cutout |
| **Silkscreen** | Width `>= 0.15 mm`, height `>= 1.0 mm` | Fabs clip silk over exposed pads; keep polarity marks *outside* component body | ✅ `0.15 mm` stroke, exterior Pin-1 dots & diode cathode bars |
| **Thermal reliefs** | 3–4 spokes on soldered pads; **solid on vias** | Solid pad-to-plane = cold solder joints; thermal spokes on vias = high inductance | ✅ Solid vias & QFN ePads; 4-spoke penetrating thermals on soldered pads |
| **Acid traps** | Avoid `< 60°` acute trace junctions | Etchant pools in acute V-corners and over-etches copper | ✅ Checked by `LintAcidTrap` in `tracera-drc` |
| **Teardrops** | Recommended at trace-pad/via junctions | Protects annular ring against drill wander | 📌 Planned v1.1 enhancement |

---

## 4. Current Capacity (IPC-2152) & Voltage Clearance (IPC-2221) Cheat Sheet

### IPC-2152 Trace Width — 1 oz External Copper (`10°C` rise)
| Current | Min External Width (1 oz) | Typical Usage |
|---:|---:|---|
| **0.5 A** | `0.15–0.20 mm` | Logic / low-power rails |
| **1.0 A** | `0.25–0.30 mm` (`10–12 mil`) | `3V3` MCU / sensor rails |
| **2.0 A** | `0.65 mm` (`25 mil`) | USB `VBUS` (`5V / 2A`) |
| **3.0 A** | `1.05 mm` (`40 mil`) | USB-C `5V / 3A` power rails |
| **5.0 A** | `1.90 mm` (`75 mil`) | High-current motor / battery rails |

*(Internal layers carry ~half the current for the same width because FR-4 traps heat.)*

### IPC-2221 Minimum Conductor Clearance (Peak Voltage Difference)
| Peak Voltage (DC or AC peak) | External Bare (B2 — Safety Standard) | External Conformal Coated (B4) |
|---:|---:|---:|
| **0 – 30 V** | `0.10 mm` (`4 mil`) | `0.05 mm` |
| **31 – 100 V** | `0.60 mm` (`24 mil`) | `0.13 mm` |
| **101 – 150 V** | `0.60 mm` (`24 mil`) | `0.40 mm` |
| **151 – 300 V** | `1.25 mm` (`49 mil`) | `0.40 mm` |
| **301 – 500 V** *(incl. 230V RMS = 325V pk)* | `2.50 mm` (`98 mil`) | `0.80 mm` |

> **Critical Safety Note:** Standard solder mask is **NOT** certified conformal coating for mains/UL/IEC compliance — always use Bare Air (Column B2) clearances + slots for high-voltage isolation.

---

## 5. Pre-Fab Sign-Off Checklist (Before Ordering Any Board)
1. **ERC = 0:** Every non-NC pin connected; no shorted power outputs; no single-pin dangling nets.
2. **DRC = 0 & UNROUTED = 0:** Verify physical copper connectivity (Union-Find) after copper pours materialize.
3. **Visual Check (`--view both` & `--view layers`):**
   - Confirm unbroken bottom GND plane (no long `B.Cu` cuts under clocks/USB).
   - Confirm Pin-1 dots, LED/diode cathode bars, and readable refdes silkscreen.
   - Confirm mounting hole screw-head keepouts are clear of MLCCs and power traces.
   - Confirm overhanging edge connectors (e.g., USB-C) align flush to the board edge.
4. **PCBA Files (`bom.csv`, `cpl.csv`):** Verify grouped BOM quantities, valid LCSC part numbers, `dnp()` on THT headers, and preview component rotations in JLCPCB's 3D assembly viewer (override any SKU-specific offset with `cpl_rot(deg)`).


---

## 6. Deep-Dive Production Engineering Rules (Extended Research)

### A. PCBA Mechanical Stress, MLCC Flex Cracks & Fiducials (IPC-7351 / JLCPCB)
- **Component-to-Board-Edge Clearance:** Absolute min `0.5 mm`, recommended `>= 1.0 mm` (`>= 3.0 mm` near V-score lines or SMEMA conveyor rail clamping zones).
- **MLCC Flex Cracking:** Ceramic capacitors (`0603`/`0805`/`1206`) are brittle — **orient MLCCs perpendicular to the nearest board edge or V-cut** and avoid placing large MLCCs (`>= 0805`) right next to board corners or snap tabs where depanelization flexes the FR-4.
- **Fiducial Rules:**
  - `1.0 mm` solid bare copper circle (no drill!), `2.0–2.5 mm` solder mask opening, zero silkscreen/traces inside the mask ring.
  - Place **3 global fiducials in an asymmetric L-pattern** (`>= 3.85 mm` from panel edge / `>= 6.0 mm` internal, outside the `3.0 mm` conveyor clamping rail). Add 2 diagonal local fiducials around fine-pitch (`<= 0.5 mm`) QFNs/BGAs.

### B. Gerber RS-274X / X2 CAM Pitfalls (Ucamco Official Spec)
- **Regions (`G36`/`G37`) & Polarity (`%LPD*%`/`%LPC*%`):** Never use archaic keyhole "cut-ins" with touching edges; never paint copper fills with thousands of thin strokes; always switch back to `%LPD*%` immediately after `%LPC*%` hole cutouts so subsequent pads/tracks are never accidentally erased. *(Verified in `tracera-export/src/gerber.rs`.)*
- **Copper Slivers:** Etchant peels microscopic `< 0.10 mm` copper needles off the board, causing random shorts. Always enforce morphological opening (`min_pour_width >= 0.20 mm`). *(Verified in `tracera-route/src/pours.rs`.)*
- **Aperture Macros (`%AM`):** Keep macros simple and rotation-centered strictly around `(0, 0)` per Ucamco spec. *(Verified in `RRECT`/`ROUNDRECT` macros.)*

### C. Critical Subsystem Layout Rules (ST AN2867, TI USB 2.0, Buck Regulators)
1. **Crystal Oscillators (ST `AN2867`):**
   - Place crystal + load caps (`C_L1`, `C_L2`) as close as physically possible to `OSC_IN`/`OSC_OUT` with short, symmetrical traces.
   - Return load-cap grounds directly to the MCU's quiet `VSS` pin (not a noisy power return).
   - Keep **zero** switching/digital signals underneath or parallel to the crystal (`keepout()` zone directly under crystal on opposite layer if needed).
2. **USB 2.0 ESD Protection (`USBLC6-2SC6` / TI App Notes):**
   - Place the ESD array **immediately behind the USB-C connector** (before chokes/PHY).
   - Route `D+`/`D-` **flow-through (inline)** across the ESD pins with **zero T-stubs** over an unbroken ground reference plane (`90 Ω ±10%` diff impedance on 4L; short, length-matched `< 2 mm` skew on 2L Full-Speed).
3. **Switching Buck Converter Hot Loop:**
   - The **high-`di/dt` hot loop** (`VIN` input ceramic cap ↔ regulator `VIN`/`PGND` switches) must be **placed FIRST on the SAME copper layer** (zero vias in the high-frequency bypass path!).
   - Keep the **Switch Node (`SW`)** copper area as small as DC current allows — oversized `SW` polygons act as radiating EMI antennas.
   - Route the feedback (`FB`) trace physically away from the inductor and `SW` node.

### D. Stencil Area Ratio (IPC-7525) & 2-Layer Copper Balance (Warpage)
- **IPC-7525 Stencil Area Ratio:** `Area(opening) / Area(aperture walls) >= 0.66` for clean paste release on `0.12 mm` (`5 mil`) stencils.
- **QFN Thermal Pad Paste Coverage:** Target **`50%–70%`** segmented windowpane paste coverage (never 100% solid paste!) to let flux outgas and stop QFNs from floating off perimeter pins. *(Verified in `segmented_epad_paste`.)*
- **2-Layer Copper Balance (Bow & Twist):** Copper (`17 ppm/°C`) and FR-4 (`12–16 ppm/°C`) expand differently during `240°C` reflow. Keeping `F.Cu` and `B.Cu` copper density within `~15–20%` (e.g., adding a **top-side GND pour + stitching vias** on larger boards) prevents potato-chip warpage and improves EMI shielding.

### E. Where Tracera Sits vs. `atopile`, `tscircuit`, and `JITX`
- **`atopile`** excels at hierarchical `.ato` schematics/parameters, but outsources physical routing, rendering, and DRC to external KiCad/FreeRouting stacks.
- **`tscircuit`** brings React/TSX web previews, but JSX boilerplate bloats LLM token usage and dense autorouting remains fragile.
- **`JITX`** offers industrial programmatic Python layout, with a steep API learning curve for LLMs.
- **Tracera's Niche (Sculta-for-PCB):** Single `1.5 MB` pure-Rust binary, zero external EDA/browser/JVM dependencies, `< 750`-tok GBNF-constrained DSL, `< 50–200 ms` closed-loop placement + plane-preserving 2L routing + `i_overlay` pours + exact-nm DRC/Union-Find + zero-GPU PNG visual feedback + direct-to-fab Gerber/Excellon/BOM/CPL/KiCad 8 output inside a 4-tool MCP server.
