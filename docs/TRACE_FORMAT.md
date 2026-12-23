# Tracera Design Trace Format (`v1`) & Separate-Parts glTF 2.0

This specification defines Tracera's deterministic step-by-step design trace format (`JSONL` / JSON array) and the matching multi-node glTF 2.0 export (`--gltf-parts`) for animated PCB viewers (e.g. Three.js), time-lapse replay, live MCP session streaming, and automated debugging.

The trace recorder lives completely outside `BoardState`, so enabling tracing never alters board equality, `Arc`-CoW snapshots, undo/rollback behavior, or non-traced outputs.

---

## 1. Invocation

### CLI — Single Eval Recording (`--trace`)

```bash
tracera eval --trace board.trace.jsonl board.trc
```

- Writes one compact RFC 8259 JSON object per line (`\n`-terminated) atomically after `eval` finishes (including on parse/runtime errors, where the trace still contains `begin` and `end` with `ok: false`).
- Works with `.trc`, `.kicad_pcb`, `.kicad_sch`, and stdin (`-`).
- Refuses symlinks, existing directories, and paths inside `.git/`.

### MCP Server — Live Session Streaming (`--trace-dir`)

```bash
tracera mcp --root ./workspace --trace-dir ./traces
```

- Creates `<trace-dir>` if needed (refusing symlinks and `.git/` paths) and opens a unique append file per MCP server process using the naming convention:
  - `session_<unix_ms>_<pid>.jsonl` (or `session_<unix_ms>_<pid>_<n>.jsonl` if a same-millisecond collision occurs, up to `n = 1024`).
- After every `eval` or `tx` MCP tool call, buffered events are drained, appended to the session file, and flushed immediately (`write_all` + `flush`), allowing an external viewer to tail the file in real time (`tail -f` / file watcher).
- Read-only `inspect` and `export` calls do not emit trace events.

### WebAssembly — Browser / Node / Bun (`tracera_trace_json` / `traceJson`)

- Raw linear-memory ABI export (`crates/tracera-wasm`):
  ```c
  uint64_t tracera_trace_json(const uint8_t *src_ptr, size_t src_len);
  ```
  Returns packed `((ptr as u64) << 32) | (len as u64)` pointing to a UTF-8 JSON **array** (`[{...}, {...}]`) of the exact same event objects. Free the returned buffer with `tracera_free(ptr, len)`.
- TypeScript / JS wrapper (`packages/tracera-wasm`):
  ```ts
  import { loadTraceraWasm } from "@tracera/wasm";

  const tracera = await loadTraceraWasm("/tracera_wasm.wasm");
  const events = tracera.traceJson(trcSource); // WasmTraceEvent[]
  ```
- On invalid UTF-8 or internal panic, `tracera_trace_json` still returns a valid two-event JSON array (`begin` + `end` with `ok: false` and `error` set).

---

## 2. Units & Coordinate Conventions

All trace events reuse Tracera's exact-integer `board_ir_v1` serializers (`crates/tracera-core/src/ir_json.rs`):

| Quantity | Type & Unit | Convention |
| --- | --- | --- |
| 2D Point (`Pt`) | `[x_nm, y_nm]` (`i64`) | Exact integer **nanometers** (`1 mm = 1_000_000 nm`). Origin `[0, 0]` is bottom-left; `+X` right, `+Y` up. |
| Bounding Rect (`RectNm`) | `[min_x, min_y, max_x, max_y]` (`i64`) | Exact integer nanometers in local or world frame as specified by the field. |
| Rotation Angle | `i32` **millidegrees** (`mdeg`) | `1 deg = 1_000 mdeg` (e.g. `90000` = 90° CCW). Normalized to `[0, 360_000)`. |
| Layer Names | `string` | `"top"`, `"in1"`, `"in2"`, `"in3"`, `"in4"`, `"in5"`, `"in6"`, `"bottom"`. |
| Component Side | `string` | `"top"` or `"bottom"`. |

---

## 3. Event Envelope & Complete Event Reference

Every event is a single JSON object containing:

- `"n"` (`u64`): Monotonically increasing 0-based event sequence number across the entire file/session (`0, 1, 2, ...`).
- `"t"` (`string`): Event type discriminator (one of the 15 types below).
- `"line"` (`u64`, **optional**): 1-indexed DSL source line number when the event was triggered by a `.trc` statement. Omitted on session/control events (`begin`, `check`, `cut`, `end`) and during final state synchronization (`sync_final_state`, `tx`).

### Summary Table (All 15 Event Types)

| `t` | Has `line`? | Droppable on `cut`? | Purpose |
| --- | --- | --- | --- |
| `begin` | Never | No | Starts a new `eval` or `tx` revision (`rev` increments by 1). |
| `board` | Optional | No | Board outline, layer count, thickness, or cutouts created/changed. |
| `part` | Optional | No | Component added or structurally changed (flattened `board_ir_v1` `Component`). |
| `move` | Optional | No | Component position and/or rotation changed (`place`, `edge_clamp`, `keepout`, `legalize`, `optimize`). |
| `gone` | Optional | No | Component removed from the board. |
| `net` | Optional | No | Net created or modified (flattened `board_ir_v1` `Net`). |
| `pass` | Optional | **Yes** | Autorouter iteration started (`phase`, `iter`, ordered `nets`). |
| `rip` | Optional | **Yes** | Net ripped up during routing (`conflict`, `failed`, `replaced`). |
| `route` | Optional | **Yes** | Attempted route for a net (`tracks`, `vias`, `ok`) — may be ripped up later. |
| `commit` | Optional | No | Final post-processed copper (`tracks`, `vias`) for a net (smoothing, meandering, teardrops, heal, stitch, manual). |
| `unrouted` | Optional | **Yes** | Unrouted airwire connection that the router gave up on. |
| `pour` | Optional | No | Materialized copper pour (`polygons` with holes + thermal `spokes`) for a `(layer, net)` pair. |
| `check` | Never | No | Verification report (`erc`, `drc`, `lint`) with exact nm violation positions. |
| `cut` | Never | — | Emitted once per eval when the event/byte cap is reached before a droppable event. |
| `end` | Never | No | Final event of every `eval` or `tx` (`ok`, `error`, `ms`, full `board_ir_v1` snapshot). |

---

### Exact JSON Schemas

#### 1. `begin`
```json
{
  "n": 0,
  "t": "begin",
  "v": 1,
  "rev": 1,
  "source": "board(25, 20)\n..."
}
```
- `v` (`i64`): Schema version, always `1`.
- `rev` (`u64`): 1-based revision counter for this session (`1, 2, 3, ...`). Increments on every `eval`, `tx`, or export-rollback.
- `source` (`string`): The `.trc` script, raw KiCad S-expression, `"tx:<action>"` / `"tx:<action>:<tag>"`, or `"rollback:export_failed"` (MCP export rollback).

#### 2. `board`
```json
{
  "n": 1,
  "t": "board",
  "line": 2,
  "outline": {
    "width_nm": 25000000,
    "height_nm": 20000000,
    "corner_radius_nm": 1500000,
    "thickness_nm": 1600000,
    "copper_oz": 1,
    "layer_count": 2,
    "stackup": "2l",
    "dielectrics": [{"thickness_nm": 1530000, "er_x100": 450, "is_core": true}],
    "outer": [[0, 0], [25000000, 0], [25000000, 20000000], [0, 20000000]],
    "cutouts": [],
    "vscore_lines": []
  },
  "layers": 2,
  "thickness_nm": 1600000,
  "holes": []
}
```
- `outline`: Full `board_ir_v1` outline object, or `null` when a previously emitted board outline is removed (e.g. on Turn-1 runtime-error rollback or `tx(reset)`), in which case `layers` is `0`, `thickness_nm` is `0`, and `holes` is `[]`.
- `layers` (`i64`), `thickness_nm` (`i64`), `holes` (`Pt[][]`, mirroring `outline.cutouts`): Top-level convenience fields.
- Emitted only when `state.outline` is created, cleared to `null`, or differs from the last emitted outline (e.g. once for `board(...)`, again if `| corner_radius(...)` or `| cutout(...)` modifies it, and once with `"outline": null` on board reset/rollback).

#### 3. `part`
```json
{
  "n": 3,
  "t": "part",
  "line": 14,
  "refdes": "U1",
  "footprint_name": "QFN-16_3.0x3.0mm_P0.5mm",
  "value": "I2C_SENSOR",
  "lcsc": null,
  "mpn": null,
  "voltage_rating_mv": null,
  "power_rating_mw": null,
  "sch_group": null,
  "mount_type": "smd",
  "dnp": false,
  "side": "top",
  "pos": [0, 0],
  "rot_mdeg": 0,
  "locked": false,
  "allow_edge_overhang": false,
  "edge_datum_local": [0, 0],
  "cpl_rot_offset_mdeg": 0,
  "cpl_xy_offset_nm": [0, 0],
  "height_nm": null,
  "model3d": null,
  "courtyard": [-2250000, -2250000, 2250000, 2250000],
  "body": [-1500000, -1500000, 1500000, 1500000],
  "pads": [
    {
      "id": "1",
      "pos": [-1500000, 750000],
      "world_pos": [-1500000, 750000],
      "size": [800000, 280000],
      "rot_mdeg": 0,
      "world_rot_mdeg": 0,
      "shape": "rounded_rect",
      "radius_nm": 70000,
      "hole_type": "none",
      "drill_nm": 0,
      "slot_nm": null,
      "mask_expansion_nm": null,
      "paste_apertures": [],
      "pin_type": "passive",
      "thermal_relief": true,
      "fine_pitch": true,
      "net": null
    }
  ],
  "pin_aliases": {"GND": ["1", "epad"], "VDD": ["2"]},
  "nc_pads": ["5", "6"],
  "silk": [{"kind": "line", "a": [-1500000, 1500000], "b": [1500000, 1500000], "width_nm": 150000}],
  "thermal_vias": [
    {"local_pos": [0, 0], "drill_nm": 300000, "outer_dia_nm": 600000, "net": "GND", "tented_top": false, "tented_bottom": false}
  ]
}
```
- **Flattened schema**: All `board_ir_v1` `Component` fields are serialized directly at the top level of the `part` event (note the identifier field is `"refdes"`, whereas `move` and `gone` use `"ref"`).
- `courtyard_extra` (`RectNm[]`) is included only when non-empty.
- `model3d` is either `null` or `{"path": string, "offset_nm": [x, y, z], "rot_mdeg": [rx, ry, rz]}`.
- `mount_type`: `"smd" | "tht" | "mech"`.
- `pads[].shape`: `"rect" | "rounded_rect" | "circle" | "obround"`.
- `pads[].hole_type`: `"none" | "pth" | "npth"`.
- `pads[].pin_type`: `"passive" | "in" | "out" | "bidir" | "pwr_in" | "pwr_out" | "nc"`.
- `silk[]`: Either `{"kind": "line", "a": Pt, "b": Pt, "width_nm": i64}` or `{"kind": "circle", "center": Pt, "radius_nm": i64, "width_nm": i64, "filled": bool}`.
- Emitted when a component first appears or structurally changes (e.g. side flip, pin/pad edit, thermal vias added). Pure `(pos, rot_mdeg)` changes emit `move` instead.

#### 4. `move`
```json
{
  "n": 16,
  "t": "move",
  "line": 34,
  "ref": "U1",
  "from": [0, 0],
  "to": [12500000, 10000000],
  "rot_from": 90000,
  "rot_to": 90000,
  "why": "place"
}
```
- `ref` (`string`): Component `refdes`.
- `from`, `to` (`Pt`): Previous and new board position in nm.
- `rot_from`, `rot_to` (`i32`): Previous and new rotation in mdeg.
- `why` (`string`): One of:
  - `"place"` — explicit placement (`at`, `edge`, `near`, `beside`, `align`, `autoplace`, or `sync_final_state` position delta).
  - `"edge_clamp"` — clamped back inside board edges.
  - `"keepout"` — pushed out of a component keepout zone.
  - `"legalize"` — courtyard overlap separation during `legalize()`.
  - `"optimize"` — HPWL force/SA placement or 90° rotation refinement during `legalize(optimize=true)`.
- No-op moves (`from == to && rot_from == rot_to`) are suppressed.

#### 5. `gone`
```json
{
  "n": 42,
  "t": "gone",
  "line": 12,
  "ref": "R3"
}
```
- `ref` (`string`): Component `refdes` removed via `remove(...)`, `tx(undo)`, `tx(rollback)`, or `tx(reset)`.

#### 6. `net`
```json
{
  "n": 10,
  "t": "net",
  "line": 26,
  "name": "3V3",
  "power_source": true,
  "pads": [
    {"refdes": "J1", "pad_id": "1"},
    {"refdes": "U1", "pad_id": "2"}
  ],
  "class": {
    "width_nm": 350000,
    "clearance_nm": null,
    "via_drill_nm": null,
    "via_od_nm": null,
    "priority": 0,
    "voltage_coated_warn_v": null,
    "voltage_mv": null,
    "current_ma": null
  }
}
```
- **Flattened schema**: All `board_ir_v1` `Net` fields (`name`, `power_source`, `pads`, `class`) appear directly on the event object.
- Emitted when a net is created or modified (e.g. `net(...)`, `| class(...)`, `| power_source()`, `net_add`, `net_remove`).

#### 7. `pass` *(droppable on `cut`)*
```json
{
  "n": 21,
  "t": "pass",
  "line": 35,
  "phase": 1,
  "iter": 1,
  "nets": ["SCL", "SDA", "3V3", "GND"]
}
```
- `phase` (`u8`): Router phase (`1` = primary sequential/negotiated pass, `2` = rip-up & reroute pass, `3` = negotiated congestion / PathFinder pass).
- `iter` (`u32`): 1-based iteration counter.
- `nets` (`string[]`): Ordered list of net names scheduled in this iteration.

#### 8. `rip` *(droppable on `cut`)*
```json
{
  "n": 160,
  "t": "rip",
  "line": 134,
  "net": "SPI_MOSI",
  "iter": 2,
  "why": "conflict"
}
```
- `net` (`string`): Net whose tentative copper is being cleared.
- `iter` (`u32`): Iteration counter.
- `why` (`string`): One of `"conflict"` (blocking/congested net ripped up), `"failed"` (previous attempt incomplete), or `"replaced"` (cleared prior to an improved reroute).

#### 9. `route` *(droppable on `cut`)*
```json
{
  "n": 22,
  "t": "route",
  "line": 35,
  "net": "SCL",
  "iter": 1,
  "tracks": [
    {
      "layer": "top",
      "a": [16310000, 2500000],
      "b": [15750000, 2500000],
      "width_nm": 200000,
      "net": "SCL",
      "origin": "auto",
      "locked": false
    }
  ],
  "vias": [
    {
      "pos": [15750000, 5000000],
      "drill_nm": 300000,
      "outer_dia_nm": 600000,
      "net": "SCL",
      "origin": "auto",
      "tented_top": false,
      "tented_bottom": false,
      "locked": false,
      "start_layer": "top",
      "end_layer": "bottom",
      "kind": "through",
      "filled_capped": false
    }
  ],
  "ok": true
}
```
- Represents a **tentative** routing attempt during search. Later `rip`, `route`, or `commit` events for the same `net` supersede it.
- `tracks[]` and `vias[]` use the exact `board_ir_v1` Track and Via object schemas (`origin` is `"manual" | "auto" | "thermal:<refdes>" | "stitch" | "plugin"`; `via.kind` is `"through" | "blind" | "buried" | "micro"`).
- `ok` (`bool`): `true` if all pairs of `net` connected cleanly in this attempt, `false` if partial/incomplete.

#### 10. `commit` *(always preserved)*
```json
{
  "n": 26,
  "t": "commit",
  "line": 35,
  "net": "3V3",
  "tracks": [ ... ],
  "vias": [ ... ]
}
```
- Replaces the committed board-level `tracks` and `vias` for `net` after post-processing (45° chamfering, meandering, teardrops, split-plane healing, `stitch_vias`, manual `route(...)`, or `sync_final_state`).
- Empty arrays (`"tracks": [], "vias": []`) clear previously committed copper for `net` (e.g. after `unroute`, `tx(undo)`, or `tx(reset)`).
- Always emitted even after `cut`.

#### 11. `unrouted` *(droppable on `cut`)*
```json
{
  "n": 88,
  "t": "unrouted",
  "line": 35,
  "net": "SIG_X",
  "from": [10000000, 12000000],
  "to": [22000000, 14000000]
}
```
- Emitted when the router gives up on an airwire segment between `from` and `to` (exact nm).

#### 12. `pour` *(always preserved)*
```json
{
  "n": 30,
  "t": "pour",
  "line": 35,
  "layer": "bottom",
  "net": "GND",
  "clearance_nm": 250000,
  "polygons": [
    {
      "outer": [[309520, 17157170], [309520, 1522950], ...],
      "holes": [
        [[12100000, 9600000], ...]
      ]
    }
  ],
  "spokes": [
    {
      "layer": "bottom",
      "a": [12500000, 10000000],
      "b": [12500000, 10500000],
      "width_nm": 250000,
      "net": "GND"
    }
  ]
}
```
- Keyed uniquely by `(layer, net, clearance_nm)` so split pours on the same `(layer, net)` with different clearances are preserved independently.
- Empty `"polygons": [], "spokes": []` clears a previously emitted pour for `(layer, net, clearance_nm)` (e.g. on `unpour`, `tx(undo)`, or `tx(reset)`).
- **Schema note**: In `pour` events the polygon list is named `"polygons"`, whereas inside `end.board.pours[]` (`board_ir_v1`) the identical array is named `"shapes"`. Each element has `{"outer": Pt[], "holes": Pt[][]}`.
- Always emitted even after `cut`.

#### 13. `check` *(always preserved)*
```json
{
  "n": 32,
  "t": "check",
  "erc": [],
  "drc": [],
  "lint": [
    {
      "severity": "Warning",
      "kind": "LintMissingFiducial",
      "message": "fine-pitch (<=0.5mm) IC present with 0 optical fiducial(s) (recommend >= 3 asymmetric fiducials)",
      "layer": "top",
      "pos": null,
      "refdes": null,
      "pad_id": null,
      "net": null,
      "hint": null
    }
  ]
}
```
- Emitted after `verify_board` succeeds (skipped only if `eval` fails with a parse/runtime error before verification, or on `tx` calls).
- Each entry in `erc`, `drc`, and `lint` has:
  - `severity`: `"Error" | "Warning"`
  - `kind`: Violation kind identifier string (e.g. `"DrcClearance"`, `"ErcUnconnectedPin"`, `"LintReturnVia"`)
  - `message`: Human-readable description
  - `layer`: Layer string or `null`
  - `pos`: `[x_nm, y_nm]` (exact nm) or `null`
  - `refdes`, `pad_id`, `net`, `hint`: `string | null`

#### 14. `cut`
```json
{
  "n": 200000,
  "t": "cut"
}
```
- Emitted at most once per `eval` when the per-eval size cap is hit. See [Section 5](#5-bounded-size--cut-cap-semantics).

#### 15. `end` *(always preserved)*
```json
{
  "n": 33,
  "t": "end",
  "ok": true,
  "error": null,
  "ms": 15,
  "board": { "ir_version": 1, "outline": { ... }, "components": [ ... ], ... }
}
```
- Always the final event of every `eval` or `tx` revision (even after parse errors, runtime errors, export rollbacks, or isolated panics).
- `ok` (`bool`): `true` iff verification passed with `ERC=0`, `DRC=0`, `UNROUTED=0` (or `tx` succeeded).
- `error` (`string | null`): Error message on parse/runtime/export/tx failure, otherwise `null`.
- `ms` (`i64`): Elapsed wall-clock milliseconds for this `eval`/`tx`. Always `0` on `wasm32` targets (where monotonic `std::time::Instant` is unavailable) and on synthetic rollback/panic ends.
- `board`: Full canonical `board_ir_v1` JSON object (`ir_version: 1`, `outline`, `rules`, `panel`, `components`, `nets`, `diff_pairs`, `plane_intents`, `tracks`, `vias`, `all_vias`, `pours`, `teardrops`, `keepouts`, `labels`).

---

## 4. Multi-Turn Delta Semantics (MCP Sessions & `tx`)

In persistent MCP sessions (`tracera mcp --trace-dir <dir>`), a single `TraceRecorder` lives across all turns and maintains an internal mirror of the last-emitted board state (`outline`, `parts`, `nets`, `commits`, `pours`):

1. **Revision numbering**: Every `eval` and `tx` call emits `begin` with `rev` incremented by 1 (`rev = 1, 2, 3, ...`), while `n` continues monotonically (`0, 1, 2, ...`) without resetting.
2. **Delta-only emission**:
   - Unchanged parts (matched by `refdes`), unchanged nets (matched by `name`), unchanged committed copper (matched by `net`), unchanged pours (matched by `(layer, net, clearance_nm)`), and unchanged outlines are **never re-emitted** on subsequent turns.
   - If a component only changes `pos` and/or `rot_mdeg` between turns, a compact `move` (`why: "place"`) is emitted instead of a full `part`.
   - If a component changes structurally (side flip, pads, value, thermal vias, etc.), a full `part` event replaces it.
   - Removed components emit `gone`.
   - Cleared board outlines (e.g. on Turn-1 rollback or `tx(reset)`) emit `board` with `"outline": null, "layers": 0, "thickness_nm": 0, "holes": []`.
   - Cleared nets emit `commit` with `"tracks": [], "vias": []`.
   - Cleared pours emit `pour` with the original `"clearance_nm"` and `"polygons": [], "spokes": []`.
3. **`tx` (`checkpoint`, `rollback`, `undo`, `reset`)**:
   - Emits `begin` with `source` set to `"tx:<action>"` (or `"tx:<action>:<tag>"`), runs `sync_final_state` to emit exact deltas between the previous mirror and the restored `BoardState`, and finishes with `end` (no `check` event).
   - `tx(checkpoint)` changes no board state, so it emits only `begin` + `end`.
   - `tx(undo)` / `tx(rollback)` / `tx(reset)` emit only the exact `gone`, `part`, `move`, `net`, `commit`, and `pour` deltas required to reach the restored state.
4. **Export-failure rollback**:
   - In `Session::eval_targets_with_rules`, native file exports run against `candidate` before committing `self.state`; if export fails, `self.state` stays untouched and `finish_eval_trace` runs `sync_final_state(&self.state)` + `end(ok=false, error=...)`, emitting reverting deltas for any tentative events recorded during the failed eval.
   - In MCP `eval` with plugin exports, if a plugin or file export fails after `session.eval` succeeded, the server restores the pre-call `Session` backup and emits a follow-up revision with `begin(source="rollback:export_failed")`, `sync_final_state`, and `end(ok=false, error=...)`.

---

## 5. Bounded Size / `cut` Cap Semantics

To prevent runaway rip-up/reroute loops from producing multi-gigabyte traces, each `eval` enforces two limits (reset on every `begin`):

- **`MAX_TRACE_EVENTS = 200_000`** events per eval
- **`MAX_TRACE_BYTES = 64 MiB`** (`67_108_864` serialized bytes, including `\n`) per eval

When either limit is reached right before emitting a droppable routing-search event:

1. The recorder emits **`{"n": <n>, "t": "cut"}`** exactly once and sets `cut = true`.
2. **Suppressed while `cut == true`**: `pass`, `rip`, `route`, `unrouted`.
3. **Always preserved (never dropped)**: `begin`, `board`, `part`, `move`, `gone`, `net`, `commit`, `pour`, `check`, `end`.

Because `commit`, `pour`, `check`, and `end` (plus `sync_final_state`) are never dropped, replaying a `cut` trace still reproduces the exact final `end.board` state — only intermediate routing search frames are elided.

---

## 6. Exact Replay Algorithm

A viewer can animate every step in real time and is guaranteed to match `end.board` identically at the end of every revision.

```ts
interface ReplayState {
  outline: OutlineIr | null;
  parts: Map<string, ComponentIr>;                      // keyed by refdes
  nets: Map<string, NetIr>;                             // keyed by net name
  tentativeCopper: Map<string, { tracks: TrackIr[]; vias: ViaIr[] }>;
  committedCopper: Map<string, { tracks: TrackIr[]; vias: ViaIr[] }>;
  airwires: Map<string, Array<{ from: Pt; to: Pt }>>;
  pours: Map<string, { layer: string; net: string; clearance_nm: number; polygons: PourShapeIr[]; spokes: SpokeIr[] }>; // key = `${layer}\0${net}\0${clearance_nm}`
  lastCheck: { erc: ViolationIr[]; drc: ViolationIr[]; lint: ViolationIr[] } | null;
}

function applyEvent(st: ReplayState, ev: TraceEvent): void {
  switch (ev.t) {
    case "begin":
      st.airwires.clear();
      break;

    case "board":
      // `ev.outline` is `null` on board reset/rollback, clearing the outline to match `end.board.outline`.
      st.outline = ev.outline;
      break;

    case "part": {
      // Event object carries flattened board_ir_v1 Component fields.
      const { n, t, line, ...comp } = ev;
      st.parts.set(comp.refdes, comp);
      break;
    }

    case "move": {
      const comp = st.parts.get(ev.ref);
      if (comp) {
        comp.pos = ev.to;
        comp.rot_mdeg = ev.rot_to;
        // Viewer: smoothly interpolate comp node from ev.from/ev.rot_from -> ev.to/ev.rot_to
      }
      break;
    }

    case "gone":
      st.parts.delete(ev.ref);
      break;

    case "net": {
      const { n, t, line, ...net } = ev;
      st.nets.set(net.name, net);
      break;
    }

    case "pass":
      // Optional HUD update: phase, iter, ev.nets
      break;

    case "rip":
      st.tentativeCopper.delete(ev.net);
      break;

    case "route":
      st.tentativeCopper.set(ev.net, { tracks: ev.tracks, vias: ev.vias });
      break;

    case "commit":
      st.tentativeCopper.delete(ev.net);
      if (ev.tracks.length === 0 && ev.vias.length === 0) {
        st.committedCopper.delete(ev.net);
      } else {
        st.committedCopper.set(ev.net, { tracks: ev.tracks, vias: ev.vias });
      }
      break;

    case "unrouted": {
      const list = st.airwires.get(ev.net) ?? [];
      list.push({ from: ev.from, to: ev.to });
      st.airwires.set(ev.net, list);
      break;
    }

    case "pour": {
      const key = `${ev.layer}\0${ev.net}\0${ev.clearance_nm}`;
      if (ev.polygons.length === 0 && ev.spokes.length === 0) {
        st.pours.delete(key);
      } else {
        st.pours.set(key, {
          layer: ev.layer,
          net: ev.net,
          clearance_nm: ev.clearance_nm,
          polygons: ev.polygons,
          spokes: ev.spokes,
        });
      }
      break;
    }

    case "check":
      st.lastCheck = { erc: ev.erc, drc: ev.drc, lint: ev.lint };
      break;

    case "cut":
      // Intermediate routing search frames truncated; subsequent commit/pour/check/end remain complete.
      break;

    case "end":
      // Parity invariant:
      // 1. st.outline matches ev.board.outline (including `null` after rollback / tx(reset))
      // 2. st.parts matches ev.board.components (refdes, pos, rot_mdeg, side)
      // 3. st.committedCopper tracks & vias (grouped by net) match ev.board.tracks & ev.board.vias
      //    (component-local thermal vias live on each component's `thermal_vias` and are expanded in `ev.board.all_vias`)
      // 4. st.pours (grouped by (layer, net, clearance_nm)) match ev.board.pours (`polygons` <-> `shapes`, `spokes`, `clearance_nm`)
      st.tentativeCopper.clear();
      break;
  }
}
```

> **Tip for live rendering**: During routing (`pass`/`rip`/`route`), render `tentativeCopper.get(net) ?? committedCopper.get(net)` for each net so ripped-up nets visually disappear on `rip`, reappear on `route`, and lock into final chamfered/teardropped geometry on `commit`.

---

## 7. Separate-Parts glTF 2.0 (`--gltf-parts`)

By default, `tracera eval --gltf board.gltf` merges the entire PCB into a single static `Board` node. For animated viewers that transform components independently using `move` events (or toggle layers individually), use `--gltf-parts` to emit a deterministic multi-node glTF 2.0 scene.

### Invocation

- **Built-in Rust exporter (`crates/tracera-export::export_gltf_parts`)**:
  ```bash
  tracera eval --gltf board.gltf --gltf-parts board.trc
  ```
- **Detailed 3D plugin (`plugins/tracera-plugin-3d`, procedural archetypes + external `.wrl`/`.stl`/`.obj`/`.step` models)**:
  ```bash
  # Either pass --gltf-parts alongside gltf-detailed:
  tracera eval --plugin-dir ./plugins --allow-plugins 3d \
    --gltf-parts --export gltf-detailed:./out_3d board.trc

  # Or use the format alias directly (sets {"gltf_parts": true}):
  tracera eval --plugin-dir ./plugins --allow-plugins 3d \
    --export gltf-detailed-parts:./out_3d board.trc
  ```
  Programmatically via JSON-RPC to `tracera-plugin-3d`, pass `options: { gltf_parts: true }` (or alias `parts: true`) on format `"gltf-detailed"`, or use format `"gltf-detailed-parts"`.

### Node Hierarchy & Naming

All nodes are top-level children of scene `0` (`"name": "PCB"`), emitted in deterministic order:

1. **`Board_FR4`**: Bare FR-4 dielectric substrate prism (with board cutouts).
2. **`Copper_<layer>`**: One node per active stackup layer in physical top-to-bottom order:
   - 2L: `Copper_top`, `Copper_bottom`
   - 4L: `Copper_top`, `Copper_in1`, `Copper_in2`, `Copper_bottom`
   - 6L/8L: `Copper_top`, `Copper_in1`..`Copper_in4`/`in6`, `Copper_bottom`
   - Contains pads, tracks, vias spanning that layer, teardrops, poured polygons, and thermal spokes.
3. **`SolderMask_top`**, **`SolderMask_bottom`**: Translucent green solder mask film (`alphaMode: "BLEND"`).
4. **`Silkscreen_top`**, **`Silkscreen_bottom`**: Component silkscreen primitives and board silkscreen labels.
5. **`<refdes>`** (1-to-1 with `board_ir_v1` `components[]`, sorted lexicographically by `refdes`):
   - Every component in `BoardState` gets its own node named identically to `comp.refdes` (e.g. `"U1"`, `"C_B1"`, `"J_USB"`), with explicit `"translation"` and `"rotation"`.
   - **Shared mesh deduplication**: Identical component bodies share a single local-space mesh (`PartBody_0`, `PartBody_1`, ..., or `PartExt_0` for external models in `tracera-plugin-3d`):
     - Built-in Rust exporter deduplicates by `(body.min_x, body.min_y, body.max_x, body.max_y, height_nm, material_idx)`.
     - `tracera-plugin-3d` deduplicates by procedural archetype/dimensions/pad signature or external model path + local transform.
   - **Non-physical / DNP components** (mounting holes, fiducials, testpoints, `MountType::Mech`, or `dnp: true`): Still emitted as named transform nodes (so trace `move` lookup by `refdes` never misses), with no `"mesh"` property and `"extras": {"dnp": true|false}`.
   - Layer nodes with zero geometry (e.g. an empty `Silkscreen_bottom`) are still present in `nodes[]` without `"mesh"`.

### Exact Coordinate & Quaternion Mapping (`board_ir_v1` ↔ glTF 2.0)

Both the built-in Rust exporter (`crates/tracera-export/src/model3d.rs`) and `tracera-plugin-3d` (`plugins/tracera-plugin-3d/src/gltf_detailed.ts`) use the **exact same** right-handed Z-up meters coordinate system and quaternion convention:

- **Units**: `meters = nm * 1e-9` (`1 mm = 0.001 m`).
- **Board Z-frame**: FR-4 substrate spans `z ∈ [-thickness_nm / 2, +thickness_nm / 2]`.
  - Top copper surface: `z_top_cu = +thickness_nm / 2 + 35_000 nm` (`+0.035 mm`)
  - Bottom copper surface: `z_bot_cu = -thickness_nm / 2 - 35_000 nm` (`-0.035 mm`)
  - Solder mask Z offset: `±(thickness_nm / 2 + 20_000 nm)` (built-in)
  - Silkscreen Z offset: `±(thickness_nm / 2 + 55_000 nm)`
- **Component local mesh**: Built in local coordinates with its mounting plane at `z = 0` and body extending toward `+Z` (`[0, height_nm]`).
- **Node `translation`** (`[tx, ty, tz]` in meters):
  ```ts
  const halfT = Math.trunc(outline.thickness_nm / 2); // exact integer division
  const zSurfNm = comp.side === "bottom" ? -(halfT + 35_000) : (halfT + 35_000);
  const translation = [
    comp.pos[0] * 1e-9,
    comp.pos[1] * 1e-9,
    zSurfNm * 1e-9,
  ];
  ```
- **Node `rotation`** (unit glTF quaternion `[qx, qy, qz, qw]`):
  Let $\theta = \text{rot\_mdeg} \times \frac{\pi}{180{,}000}$ (radians), $s = \sin(\theta / 2)$, $c = \cos(\theta / 2)$:
  - **Top side** (`side == "top"`): Pure rotation $R_z(+\theta)$ around `+Z`:
    $$q_{\text{top}} = [\,0,\; 0,\; s,\; c\,]$$
  - **Bottom side** (`side == "bottom"`): Rigid flip $R_z(\theta) \cdot R_y(\pi)$ (maps local `(x, y, z)` to world `(-x, y, -z)` before rotating by `rot_mdeg` CCW around `+Z`, preserving $\det = +1$ and outward winding):
    $$q_{\text{bottom}} = [\,-s,\; c,\; 0,\; 0\,]$$

  To animate a `move` event directly on a Three.js `Object3D` named `ev.ref`:
  ```ts
  const node = scene.getObjectByName(ev.ref);
  if (node) {
    const isBottom = partSide.get(ev.ref) === "bottom";
    const zSurfNm = isBottom ? -(halfT + 35_000) : (halfT + 35_000);
    node.position.set(ev.to[0] * 1e-9, ev.to[1] * 1e-9, zSurfNm * 1e-9);
    const halfRad = (ev.rot_to * Math.PI) / 360_000;
    const s = Math.sin(halfRad);
    const c = Math.cos(halfRad);
    if (isBottom) {
      node.quaternion.set(-s, c, 0, 0);
    } else {
      node.quaternion.set(0, 0, s, c);
    }
  }
  ```

> **Note for Three.js Y-up scenes**: Tracera glTF files are Z-up (matching KiCad/PCB coordinates where the board lies in XY). Rotate the root PCB group by `rotation.x = -Math.PI / 2` to lay the board flat on the Three.js XZ ground plane while keeping all child node transforms in native board coordinates.

---

## 8. Sample Recordings

Two real recordings generated directly by `tracera eval --strict --trace` are checked in under `docs/samples/`:

| Sample | Source | Board | Events | Size | Verification | Highlights |
| --- | --- | --- | ---: | ---: | --- | --- |
| [small_board.jsonl](samples/small_board.jsonl) | [examples/sensor_breakout.trc](../examples/sensor_breakout.trc) | 25 × 20 mm, 2L (`jlcpcb_2l`), 7 parts, 4 nets | 34 | 79.7 KiB (81,656 B) | `ERC=0 DRC=0 UNROUTED=0` (`ok: true`) | QFN-16 + thermal via, 5 `move` (`place`), 1 routing `pass`, 4 `route`/`commit`, 1 bottom `GND` `pour`. |
| [fc_36x36_4l.jsonl](samples/fc_36x36_4l.jsonl) | [fc_36x36_4l.trc](samples/fc_36x36_4l.trc) | 36 × 36 mm, 4L (`jlcpcb_4l_3313`), 36 parts, 28 nets | 251 | 728.6 KiB (746,071 B) | `ERC=0 DRC=0 UNROUTED=0` (`ok: true`) | 30.5 × 30.5 mm M3 FC pattern, QFN-32 MCU + DFN-8 IMU + DFN-6 Baro + USB-C (90Ω diff pair) + dual-diode OR-ing + LDO + top/bottom SMD; 53 `move` (`12 place`, `41 legalize`), 2 `pass`, 28 `rip` (`27 replaced`, `1 failed`), 56 `route`, 28 `commit`, 2 inner-plane `pour` (`in1` GND, `in2` 3V3). |

---

## 9. Fine-Grained Schema Notes

- **Flattened `part` and `net` events**: `part` flattens all `board_ir_v1` `Component` keys directly onto the event (using `"refdes"`), and `net` flattens all `Net` keys directly onto the event (using `"name"`). By contrast, `move` and `gone` identify the component via `"ref"`.
- **Early `part.pads[].net` values**: When a `part` event is emitted during DSL evaluation prior to `net(...)` declarations, `pads[].net` may be `null`. Use `net` events (and `end.board.nets`) as the authoritative pad-to-net table.
- **`pour.polygons` vs `end.board.pours[].shapes`**: `pour` events carry `"clearance_nm"`, `"polygons"`, and `"spokes"`. In `end.board.pours[]`, the polygon array is named `"shapes"`. Multiple pours on the same `(layer, net, clearance_nm)` (e.g. disjoint split-plane rectangles with equal clearance) are merged in `sync_final_state` by `(layer, net, clearance_nm)`, while pours with distinct clearances remain separate.
- **Thermal vias vs routing vias**: `commit.vias` contains board-level vias (`state.vias`, matching `end.board.vias`). Component-local thermal vias live in `part.thermal_vias[]` (local coordinates) and are expanded to world coordinates in `end.board.all_vias`.
- **`check.lint` and exact coordinates**: `check` always includes `"erc"`, `"drc"`, and `"lint"` arrays. Violation `"pos"` is `[x_nm, y_nm]` or `null` (exact integer nanometers, unlike `tracera_eval_json` which formats mm strings).
- **WASM timing (`end.ms`)**: On `wasm32-unknown-unknown`, `end.ms` is always `0` because `std::time::Instant` is unavailable in freestanding WASM. Native CLI and MCP runs record elapsed wall-clock milliseconds.
- **Determinism**: Given identical input (ignoring `end.ms` wall-clock duration on native targets), traces are byte-for-byte deterministic across runs.
