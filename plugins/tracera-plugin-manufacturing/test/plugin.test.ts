import { describe, expect, test } from "bun:test";
import { readFileSync } from "node:fs";
import { join } from "node:path";

import { runDfmChecks } from "../src/dfm.ts";
import { generateAssemblyDrawingSvg, generateFabDrawingSvg } from "../src/fab_drawing.ts";
import { handleRpcRequest } from "../src/index.ts";
import { generateIpc356 } from "../src/ipc356.ts";
import { BoardIrV1, ComponentIr, PadIr, ViaIr, fmtNmMm } from "../src/types.ts";

const PLUGIN_ROOT = join(import.meta.dir, "..");

function makeDefaultRules(): BoardIrV1["rules"] {
  return {
    name: "jlcpcb_4l",
    min_trace_nm: 100_000,
    min_clearance_nm: 100_000,
    min_via_drill_nm: 200_000,
    min_via_od_nm: 450_000,
    min_via_annular_nm: 100_000,
    min_tht_annular_nm: 150_000,
    min_pth_to_copper_nm: 250_000,
    min_npth_to_copper_nm: 250_000,
    min_drill_to_drill_diff_nm: 300_000,
    min_drill_to_drill_same_nm: 250_000,
    min_copper_to_edge_nm: 300_000,
    min_mask_bridge_nm: 80_000,
    warn_mask_bridge_nm: 100_000,
    mask_expansion_nm: 50_000,
    min_pour_width_nm: 200_000,
    min_slot_width_nm: 600_000,
    min_cutout_width_nm: 1_000_000,
    min_silk_width_nm: 150_000,
    min_silk_height_nm: 800_000,
    min_silk_to_mask_nm: 100_000,
    min_microvia_drill_nm: 100_000,
    min_microvia_od_nm: 200_000,
    min_microvia_annular_nm: 50_000,
    min_microvia_drill_to_drill_nm: 200_000,
    max_microvia_aspect_pct: 100,
    allow_stacked_microvias: false,
  };
}

function makePad(overrides: Partial<PadIr> & { id: string; world_pos: [number, number] }): PadIr {
  return {
    id: overrides.id,
    pos: overrides.pos ?? [0, 0],
    world_pos: overrides.world_pos,
    size: overrides.size ?? [600_000, 600_000],
    rot_mdeg: overrides.rot_mdeg ?? 0,
    world_rot_mdeg: overrides.world_rot_mdeg ?? 0,
    shape: overrides.shape ?? "rect",
    radius_nm: overrides.radius_nm ?? 0,
    hole_type: overrides.hole_type ?? "none",
    drill_nm: overrides.drill_nm ?? 0,
    slot_nm: overrides.slot_nm ?? null,
    ...(overrides.has_copper !== undefined ? { has_copper: overrides.has_copper } : {}),
    mask_expansion_nm: overrides.mask_expansion_nm ?? null,
    paste_apertures: overrides.paste_apertures ?? [],
    pin_type: overrides.pin_type ?? "passive",
    thermal_relief: overrides.thermal_relief ?? true,
    fine_pitch: overrides.fine_pitch ?? false,
    net: overrides.net ?? null,
  };
}

function makeComp(overrides: Partial<ComponentIr> & { refdes: string }): ComponentIr {
  return {
    refdes: overrides.refdes,
    footprint_name: overrides.footprint_name ?? "R_0603",
    value: overrides.value ?? "10k",
    lcsc: overrides.lcsc === undefined ? "C25804" : overrides.lcsc,
    mpn: overrides.mpn === undefined ? "RC0603FR-0710KL" : overrides.mpn,
    voltage_rating_mv: null,
    power_rating_mw: null,
    sch_group: null,
    mount_type: overrides.mount_type ?? "smd",
    dnp: overrides.dnp ?? false,
    side: overrides.side ?? "top",
    pos: overrides.pos ?? [10_000_000, 10_000_000],
    rot_mdeg: overrides.rot_mdeg ?? 0,
    locked: false,
    allow_edge_overhang: overrides.allow_edge_overhang ?? false,
    edge_datum_local: [0, 0],
    cpl_rot_offset_mdeg: 0,
    cpl_xy_offset_nm: [0, 0],
    height_nm: 600_000,
    courtyard: overrides.courtyard ?? [-1_200_000, -700_000, 1_200_000, 700_000],
    body: overrides.body ?? [-800_000, -400_000, 800_000, 400_000],
    pads: overrides.pads ?? [
      makePad({ id: "1", pos: [-750_000, 0], world_pos: [9_250_000, 10_000_000], net: "VCC" }),
      makePad({ id: "2", pos: [750_000, 0], world_pos: [10_750_000, 10_000_000], net: "GND" }),
    ],
    pin_aliases: {},
    nc_pads: [],
    silk: [],
    thermal_vias: [],
  };
}

function makeBaseBoard(overrides: Partial<BoardIrV1> = {}): BoardIrV1 {
  return {
    ir_version: 1,
    outline: {
      width_nm: 60_000_000,
      height_nm: 40_000_000,
      corner_radius_nm: 2_000_000,
      thickness_nm: 1_600_000,
      copper_oz: 1,
      layer_count: 4,
      stackup: "3313",
      dielectrics: [
        { thickness_nm: 99_400, er_x100: 405, is_core: false },
        { thickness_nm: 1_265_000, er_x100: 460, is_core: true },
        { thickness_nm: 99_400, er_x100: 405, is_core: false },
      ],
      outer: [
        [0, 0],
        [60_000_000, 0],
        [60_000_000, 40_000_000],
        [0, 40_000_000],
      ],
      cutouts: [],
      vscore_lines: [],
    },
    rules: makeDefaultRules(),
    panel: null,
    components: [],
    nets: [],
    diff_pairs: [],
    plane_intents: [],
    tracks: [],
    vias: [],
    all_vias: [],
    pours: [],
    teardrops: [],
    keepouts: [],
    labels: [],
    ...overrides,
  };
}

// ---------------------------------------------------------------------------
// 1. Manifest Verification
// ---------------------------------------------------------------------------

describe("tracera-plugin.json manifest", () => {
  test("conforms to schema_version 1 and declares exact capabilities/formats/rules", () => {
    const raw = readFileSync(join(PLUGIN_ROOT, "tracera-plugin.json"), "utf8");
    const m = JSON.parse(raw);
    expect(m.schema_version).toBe(1);
    expect(m.name).toBe("manufacturing");
    expect(m.version).toBe("1.0.0");
    expect(m.protocol).toBe("jsonrpc-2.0-stdio");
    expect(m.command).toEqual(["bun", "run", "src/index.ts"]);
    expect(m.capabilities).toEqual(["export", "drc"]);
    expect(m.export_formats).toEqual(["ipc356", "fab-drawing", "assembly-drawing", "ibom"]);
    expect(m.drc_rules).toEqual([
      "dfm.mask_sliver",
      "dfm.drill_aspect",
      "dfm.copper_balance",
      "dfm.vscore_stress",
      "dfm.tombstone",
      "dfm.bom_missing",
    ]);
    expect(m.timeout_ms).toBe(10000);
    expect(m.permissions).toEqual({ network: false, offline_cache: true });
  });
});

// ---------------------------------------------------------------------------
// 2. IPC-D-356A Netlist Tests
// ---------------------------------------------------------------------------

describe("IPC-D-356A bare-board test netlist", () => {
  test("strict 80-col alignment, long net/ref/pin aliasing (A1B12, SW_BOOT), buried via skip, tenting S0-S3, access A00/A01/A04", () => {
    const longNet1 = "USB_SUPER_SPEED_DIFF_TX_P";
    const longNet2 = "SYSTEM_BOOT_RESET_ACTIVE_LOW";

    const vias: ViaIr[] = [
      // Through via, untented (S0, A00)
      {
        pos: [10_000_000, 12_000_000],
        drill_nm: 300_000,
        outer_dia_nm: 550_000,
        net: "GND",
        origin: "auto",
        tented_top: false,
        tented_bottom: false,
        locked: false,
        start_layer: "top",
        end_layer: "bottom",
        kind: "through",
        filled_capped: false,
      },
      // Through via, tented top only (S1, A00)
      {
        pos: [12_000_000, 12_000_000],
        drill_nm: 250_000,
        outer_dia_nm: 500_000,
        net: "VCC",
        origin: "auto",
        tented_top: true,
        tented_bottom: false,
        locked: false,
        start_layer: "top",
        end_layer: "bottom",
        kind: "through",
        filled_capped: false,
      },
      // Blind top via, tented bottom only (S2, A01)
      {
        pos: [14_000_000, 12_000_000],
        drill_nm: 100_000,
        outer_dia_nm: 250_000,
        net: longNet1,
        origin: "manual",
        tented_top: false,
        tented_bottom: true,
        locked: false,
        start_layer: "top",
        end_layer: "in1",
        kind: "micro",
        filled_capped: false,
      },
      // Blind bottom via on 4L, tented both sides (S3, A04)
      {
        pos: [16_000_000, 12_000_000],
        drill_nm: 150_000,
        outer_dia_nm: 350_000,
        net: "VCC",
        origin: "manual",
        tented_top: true,
        tented_bottom: true,
        locked: false,
        start_layer: "in2",
        end_layer: "bottom",
        kind: "blind",
        filled_capped: false,
      },
      // Buried via (in1 -> in2) — MUST BE SKIPPED!
      {
        pos: [22_000_000, 22_000_000],
        drill_nm: 200_000,
        outer_dia_nm: 450_000,
        net: "BURIED_ONLY_NET",
        origin: "manual",
        tented_top: true,
        tented_bottom: true,
        locked: false,
        start_layer: "in1",
        end_layer: "in2",
        kind: "buried",
        filled_capped: true,
      },
    ];

    const board = makeBaseBoard({
      components: [
        // Existing C0001 to verify collision-free refdes aliasing!
        makeComp({
          refdes: "C0001",
          pos: [5_000_000, 5_000_000],
          pads: [
            makePad({ id: "1", world_pos: [4_500_000, 5_000_000], net: "NNAME0001" }),
          ],
        }),
        // 7-char RefDes SW_BOOT + 5-char USB-C pins A1B12 / B1A12 + long nets
        makeComp({
          refdes: "SW_BOOT",
          footprint_name: "USB_C_16P",
          side: "top",
          pos: [20_000_000, 10_000_000],
          pads: [
            makePad({
              id: "A1B12",
              world_pos: [19_000_000, 10_000_000],
              size: [300_000, 1_100_000],
              world_rot_mdeg: 90_000,
              net: longNet1,
            }),
            makePad({
              id: "B1A12",
              world_pos: [21_000_000, 10_000_000],
              size: [300_000, 1_100_000],
              world_rot_mdeg: 270_000,
              net: longNet2,
            }),
          ],
        }),
        // Bottom SMD component (>6 char refdes) -> A04 on 4L board
        makeComp({
          refdes: "P1x1_R10",
          side: "bottom",
          pos: [30_000_000, 20_000_000],
          pads: [
            makePad({
              id: "1",
              world_pos: [29_250_000, 20_000_000],
              size: [600_000, 500_000],
              net: "GND",
            }),
          ],
        }),
        // THT PTH header + NPTH tooling peg
        makeComp({
          refdes: "J1",
          mount_type: "tht",
          pos: [40_000_000, 15_000_000],
          pads: [
            makePad({
              id: "1",
              world_pos: [40_000_000, 15_000_000],
              size: [1_700_000, 1_700_000],
              shape: "circle",
              hole_type: "pth",
              drill_nm: 1_000_000,
              net: "VCC",
            }),
            makePad({
              id: "PEG1",
              world_pos: [42_540_000, 15_000_000],
              size: [1_500_000, 1_500_000],
              shape: "circle",
              hole_type: "npth",
              drill_nm: 1_500_000,
              net: null,
            }),
          ],
        }),
      ],
      vias: [],
      all_vias: vias,
    });

    const ipc = generateIpc356(board);
    const lines = ipc.trimEnd().split("\n");

    // Units & headers
    expect(lines).toContain("P  UNITS CUST 1");
    expect(lines).toContain("P  VER IPC-D-356A");
    expect(lines[lines.length - 1]).toBe("999");

    // Buried via MUST NOT appear anywhere
    expect(ipc).not.toContain("BURIED_ONLY_NET");
    expect(ipc).not.toContain("+022000Y+022000");

    // Collision-free NNAME aliasing (NNAME0001 already exists, so long nets get NNAME0002 / NNAME0003!)
    expect(lines).toContain(`P  NNAME NNAME0002 ${longNet2}`);
    expect(lines).toContain(`P  NNAME NNAME0003 ${longNet1}`);

    // Collision-free REFMAP aliasing (C0001 already exists, so P1x1_R10 & SW_BOOT get C0002 & C0003!)
    expect(lines).toContain("C  REFMAP C0002 P1x1_R10");
    expect(lines).toContain("C  REFMAP C0003 SW_BOOT");

    // PINMAP aliasing for 5-char USB-C pins A1B12 / B1A12
    expect(lines).toContain("C  PINMAP P001 A1B12");
    expect(lines).toContain("C  PINMAP P002 B1A12");

    // Validate EVERY data record (317/327/367) is EXACTLY 80 columns and strictly aligned
    const dataLines = lines.filter(
      (l) => l.startsWith("317") || l.startsWith("327") || l.startsWith("367"),
    );
    expect(dataLines.length).toBe(10); // 6 component pads + 4 non-buried vias

    for (const line of dataLines) {
      expect(line.length).toBe(80);
      // Cols 18-20 (idx 17..20): 3 spaces
      expect(line.slice(17, 20)).toBe("   ");
      // Col 32 (idx 31): NEVER overflowed by pin ID!
      expect(line[31]).toBe(" ");
      // Col 39 (idx 38): Access 'A'
      expect(line[38]).toBe("A");
      // Col 42 (idx 41): 'X', Col 50 (idx 49): 'Y'
      expect(line[41]).toBe("X");
      expect(line[49]).toBe("Y");
      // Col 58 (idx 57): 'X', Col 63 (idx 62): 'Y', Col 68 (idx 67): 'R'
      expect(line[57]).toBe("X");
      expect(line[62]).toBe("Y");
      expect(line[67]).toBe("R");
      // Col 72 (idx 71): ' ', Col 73 (idx 72): 'S'
      expect(line[71]).toBe(" ");
      expect(line[72]).toBe("S");
      expect(["0", "1", "2", "3"]).toContain(line[73]!);
    }

    // Check specific access codes & tenting codes on via records
    const viaLines = dataLines.filter((l) => l.slice(20, 26).trim() === "VIA");
    expect(viaLines.length).toBe(4);
    expect(viaLines.some((l) => l.includes("D0300PA00") && l.slice(72, 74) === "S0")).toBe(true);
    expect(viaLines.some((l) => l.includes("D0250PA00") && l.slice(72, 74) === "S1")).toBe(true);
    expect(viaLines.some((l) => l.includes("D0100PA01") && l.slice(72, 74) === "S2")).toBe(true);
    expect(viaLines.some((l) => l.includes("D0150PA04") && l.slice(72, 74) === "S3")).toBe(true);

    // Check bottom SMD on 4L uses A04
    const botSmd = dataLines.find((l) => l.slice(20, 26).trim() === "C0002");
    expect(botSmd).toBeDefined();
    expect(botSmd!.slice(0, 3)).toBe("327");
    expect(botSmd!.slice(38, 41)).toBe("A04");

    // Check NPTH tooling hole uses 367 + U + A00
    const npth = dataLines.find((l) => l.startsWith("367"));
    expect(npth).toBeDefined();
    expect(npth!.slice(32, 41)).toBe("D1500UA00");

    // Determinism check: reverse components and vias -> identical byte-for-byte output!
    const shuffled = makeBaseBoard({
      components: [...board.components].reverse(),
      all_vias: [...vias].reverse(),
    });
    expect(generateIpc356(shuffled)).toBe(ipc);
  });

  test("auto-falls back to CUST 0 (inches) when any drill > 9.999 mm", () => {
    const board = makeBaseBoard({
      outline: {
        width_nm: 50_000_000,
        height_nm: 40_000_000,
        corner_radius_nm: 0,
        thickness_nm: 1_600_000,
        copper_oz: 1,
        layer_count: 2,
        stackup: "2l",
        dielectrics: [{ thickness_nm: 1_530_000, er_x100: 450, is_core: true }],
        outer: [
          [0, 0],
          [50_000_000, 0],
          [50_000_000, 40_000_000],
          [0, 40_000_000],
        ],
        cutouts: [],
        vscore_lines: [],
      },
      components: [
        makeComp({
          refdes: "H1",
          mount_type: "mech",
          side: "bottom",
          pads: [
            makePad({
              id: "1",
              world_pos: [25_400_000, 12_700_000], // 1.0000 in, 0.5000 in
              size: [12_700_000, 12_700_000],
              shape: "circle",
              hole_type: "npth",
              drill_nm: 10_160_000, // 10.16 mm = 0.4000 in -> D4000
              net: null,
            }),
          ],
        }),
        makeComp({
          refdes: "R1",
          side: "bottom",
          pads: [
            makePad({
              id: "1",
              world_pos: [2_540_000, 2_540_000], // 0.1000 in
              net: "SIG",
            }),
          ],
        }),
      ],
    });
    const ipc = generateIpc356(board);
    expect(ipc).toContain("P  UNITS CUST 0");
    expect(ipc).not.toContain("P  UNITS CUST 1");
    // 10.16 mm = 0.4000 in -> D4000, coords X+010000Y+005000
    expect(ipc).toContain("D4000UA00X+010000Y+005000");
    // 2L bottom SMD uses A02
    expect(ipc).toContain("A02X+001000Y+001000");
  });
});

// ---------------------------------------------------------------------------
// 3. Fabrication & Assembly SVG Drawings Tests
// ---------------------------------------------------------------------------

describe("Engineering Fab & Assembly SVG drawings", () => {
  test("Sheet 1 fab_drawing.svg contains outline dims, V-score, cutouts, drill map symbols, drill chart, stackup dielectrics, impedance table, IPC-6012 notes, and XML escaping", () => {
    const board = makeBaseBoard({
      outline: {
        width_nm: 80_000_000,
        height_nm: 50_000_000,
        corner_radius_nm: 2_500_000,
        thickness_nm: 1_600_000,
        copper_oz: 1,
        layer_count: 6,
        stackup: "6l_3313",
        dielectrics: [
          { thickness_nm: 99_400, er_x100: 405, is_core: false },
          { thickness_nm: 550_000, er_x100: 460, is_core: true },
          { thickness_nm: 108_000, er_x100: 405, is_core: false },
          { thickness_nm: 550_000, er_x100: 460, is_core: true },
          { thickness_nm: 99_400, er_x100: 405, is_core: false },
        ],
        outer: [
          [0, 0],
          [80_000_000, 0],
          [80_000_000, 50_000_000],
          [0, 50_000_000],
        ],
        cutouts: [
          [
            [35_000_000, 20_000_000],
            [45_000_000, 20_000_000],
            [45_000_000, 28_000_000],
            [35_000_000, 28_000_000],
          ],
        ],
        vscore_lines: [[[0, 25_000_000], [80_000_000, 25_000_000]]],
      },
      rules: { ...makeDefaultRules(), name: "jlc<6l>&\"pro\"" },
      components: [
        makeComp({
          refdes: "J1",
          mount_type: "tht",
          pads: [
            makePad({
              id: "1",
              world_pos: [10_000_000, 10_000_000],
              shape: "circle",
              hole_type: "pth",
              drill_nm: 1_000_000,
              net: "VCC",
            }),
            makePad({
              id: "2",
              world_pos: [12_540_000, 10_000_000],
              shape: "circle",
              hole_type: "npth",
              drill_nm: 1_500_000,
              net: null,
            }),
          ],
        }),
      ],
      all_vias: [
        {
          pos: [20_000_000, 15_000_000],
          drill_nm: 200_000,
          outer_dia_nm: 450_000,
          net: "GND",
          origin: "auto",
          tented_top: false,
          tented_bottom: false,
          locked: false,
          start_layer: "top",
          end_layer: "bottom",
          kind: "through",
          filled_capped: false,
        },
        {
          pos: [25_000_000, 15_000_000],
          drill_nm: 100_000,
          outer_dia_nm: 250_000,
          net: "SIG",
          origin: "manual",
          tented_top: false,
          tented_bottom: false,
          locked: false,
          start_layer: "top",
          end_layer: "in1",
          kind: "micro",
          filled_capped: false,
        },
      ],
    });

    const svg = generateFabDrawingSvg(board);
    expect(svg.startsWith('<?xml version="1.0" encoding="UTF-8"?>')).toBe(true);
    expect(svg).toContain("<svg ");
    expect(svg.trimEnd().endsWith("</svg>")).toBe(true);

    // Key engineering sections
    expect(svg).toContain("IPC-6012 CLASS 2");
    expect(svg).toContain("80.00 mm ±0.15");
    expect(svg).toContain("50.00 mm ±0.15");
    expect(svg).toContain("CORNER RADIUS: R2.50 mm");
    expect(svg).toContain("V-SCORE");
    expect(svg).toContain("DRILL CHART");
    expect(svg).toContain("TOTAL HOLES: 4");
    expect(svg).toContain("MIN PTH DRILL: 0.20 mm");
    expect(svg).toContain("DRILL ASPECT RATIO: 8.00:1");
    expect(svg).toContain('data-sym="+"');
    expect(svg).toContain('data-sym="×"');
    expect(svg).toContain("STACKUP CROSS-SECTION (6L");
    expect(svg).toContain("0.099");
    expect(svg).toContain("0.550");
    expect(svg).toContain("CONTROLLED IMPEDANCE TABLE");
    expect(svg).toContain("50Ω");
    expect(svg).toContain("90Ω");
    expect(svg).toContain("100Ω");
    expect(svg).toContain("100% IPC-D-356A");

    // Strict XML escaping on rules.name (`jlc<6l>&"pro"`)
    expect(svg).toContain("jlc&lt;6l&gt;&amp;&quot;pro&quot;");
    expect(svg).not.toContain('jlc<6l>&"pro"');

    // Byte-for-byte deterministic
    expect(generateFabDrawingSvg(board)).toBe(svg);
  });

  test("Sheet 2 assembly_drawing.svg renders top + mirrored bottom views, DNP red X + badge, grouped BOM, and strict XML escaping", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({
          refdes: "R10",
          value: "10k <1%> & 'A'",
          footprint_name: "R_0603",
          lcsc: "C25804",
          side: "top",
          pos: [15_000_000, 15_000_000],
        }),
        makeComp({
          refdes: "R2",
          value: "10k <1%> & 'A'",
          footprint_name: "R_0603",
          lcsc: "C25804",
          side: "top",
          pos: [22_000_000, 15_000_000],
        }),
        makeComp({
          refdes: "U1",
          value: "ESP32-S3 \"Pro\"",
          footprint_name: "QFN56",
          lcsc: "C2913202",
          side: "top",
          pos: [35_000_000, 20_000_000],
          body: [-3_500_000, -3_500_000, 3_500_000, 3_500_000],
          courtyard: [-4_000_000, -4_000_000, 4_000_000, 4_000_000],
          pads: [
            makePad({ id: "1", world_pos: [31_500_000, 22_000_000], net: "GND" }),
            makePad({ id: "2", world_pos: [31_500_000, 20_000_000], net: "3V3" }),
            makePad({ id: "3", world_pos: [31_500_000, 18_000_000], net: "EN" }),
          ],
        }),
        makeComp({
          refdes: "C5",
          value: "100nF",
          footprint_name: "C_0402",
          lcsc: "C1525",
          side: "bottom",
          dnp: true,
          pos: [20_000_000, 25_000_000],
        }),
      ],
    });

    const svg = generateAssemblyDrawingSvg(board);
    expect(svg.startsWith('<?xml version="1.0" encoding="UTF-8"?>')).toBe(true);
    expect(svg.trimEnd().endsWith("</svg>")).toBe(true);

    // Top + Bottom mirrored view present
    expect(svg).toContain('id="assembly-top-view"');
    expect(svg).toContain('id="assembly-bottom-view"');
    expect(svg).toContain("MIRRORED X");

    // DNP red X & DNP badge
    expect(svg).toContain('data-refdes="C5" data-dnp="true"');
    expect(svg).toContain(">DNP</text>");

    // Grouped BOM: R2 and R10 naturally sorted as "R2, R10" with qty 2
    expect(svg).toContain("R2, R10");
    expect(svg).toContain("POPULATED: 3   |   DNP: 1");

    // Strict XML escaping of `<`, `>`, `&`, `"`, `'`
    expect(svg).toContain("10k &lt;1%&gt; &amp;");
    expect(svg).toContain("ESP32-S3 &quot;Pr");
    expect(svg).not.toContain("10k <1%>");

    // Deterministic regardless of input order
    const rev = makeBaseBoard({ components: [...board.components].reverse() });
    expect(generateAssemblyDrawingSvg(rev)).toBe(svg);
  });
});

// ---------------------------------------------------------------------------
// 4. Industrial DFM / DFA Rule Pack Tests (All 6 Rules)
// ---------------------------------------------------------------------------

describe("Industrial DFM / DFA rule pack (6 checks)", () => {
  test("1. dfm.mask_sliver: mask-color thresholds (green 0.08/0.10, black/white 0.12/0.15) & pad-to-untented-via", () => {
    // Two separate components on top with pads 0.60mm wide, mask exp 0.05mm -> mask width 0.70mm
    // Center distance = 0.79mm -> dam = 0.09mm:
    //   - green (0.08/0.10): WARNING
    //   - black (0.12/0.15): ERROR
    const board = makeBaseBoard({
      components: [
        makeComp({
          refdes: "R1",
          pads: [
            makePad({
              id: "1",
              world_pos: [10_000_000, 10_000_000],
              size: [600_000, 600_000],
              mask_expansion_nm: 50_000,
              net: "NET_A",
            }),
          ],
        }),
        makeComp({
          refdes: "R2",
          pads: [
            makePad({
              id: "1",
              world_pos: [10_790_000, 10_000_000], // dam = 0.79 - 0.70 = 0.09mm
              size: [600_000, 600_000],
              mask_expansion_nm: 50_000,
              net: "NET_B",
            }),
          ],
        }),
      ],
      all_vias: [
        // Untented via near R1.1: R1 mask edge at y = 10.35mm; via at y = 10.69mm, outer 0.45mm + exp 0.05mm -> via mask r = 0.275mm
        // dam = 10.69 - 10.35 - 0.275 = 0.065mm -> ERROR on green!
        {
          pos: [10_000_000, 10_690_000],
          drill_nm: 200_000,
          outer_dia_nm: 450_000,
          net: "GND",
          origin: "auto",
          tented_top: false,
          tented_bottom: true,
          locked: false,
          start_layer: "top",
          end_layer: "bottom",
          kind: "through",
          filled_capped: false,
        },
        // Tented via at same distance below R1.1 -> MUST NOT trigger!
        {
          pos: [10_000_000, 9_310_000],
          drill_nm: 200_000,
          outer_dia_nm: 450_000,
          net: "GND",
          origin: "auto",
          tented_top: true,
          tented_bottom: true,
          locked: false,
          start_layer: "top",
          end_layer: "bottom",
          kind: "through",
          filled_capped: false,
        },
      ],
    });

    const greenVs = runDfmChecks(board, { mask_color: "green" }).filter(
      (v) => v.code === "dfm.mask_sliver",
    );
    expect(greenVs.length).toBe(2);
    const padToPadGreen = greenVs.find((v) => v.message.includes("R2.1"));
    const padToViaGreen = greenVs.find((v) => v.message.includes("untented via"));
    expect(padToPadGreen?.severity).toBe("warning");
    expect(padToViaGreen?.severity).toBe("error");

    const blackVs = runDfmChecks(board, { mask_color: "black" }).filter(
      (v) => v.code === "dfm.mask_sliver",
    );
    const padToPadBlack = blackVs.find((v) => v.message.includes("R2.1"));
    expect(padToPadBlack?.severity).toBe("error");
  });

  test("2. dfm.drill_aspect: 1.6/0.20=8.0 passes cleanly, >8:1 warns, >10:1 errors, ignores microvias", () => {
    const board = makeBaseBoard({
      all_vias: [
        // 1.60 / 0.20 = 8.00 -> CLEAN
        {
          pos: [10_000_000, 10_000_000],
          drill_nm: 200_000,
          outer_dia_nm: 450_000,
          net: "GND",
          origin: "auto",
          tented_top: true,
          tented_bottom: true,
          locked: false,
          start_layer: "top",
          end_layer: "bottom",
          kind: "through",
          filled_capped: false,
        },
        // 0.10mm laser microvia -> MUST NOT be judged against full 1.6mm board thickness!
        {
          pos: [12_000_000, 10_000_000],
          drill_nm: 100_000,
          outer_dia_nm: 250_000,
          net: "SIG",
          origin: "manual",
          tented_top: true,
          tented_bottom: true,
          locked: false,
          start_layer: "top",
          end_layer: "in1",
          kind: "micro",
          filled_capped: false,
        },
      ],
    });
    expect(runDfmChecks(board).filter((v) => v.code === "dfm.drill_aspect")).toHaveLength(0);

    // Add 0.18mm (8.89:1 -> warning) and 0.15mm (10.67:1 -> error) through vias
    board.all_vias!.push(
      {
        pos: [14_000_000, 10_000_000],
        drill_nm: 180_000,
        outer_dia_nm: 400_000,
        net: "GND",
        origin: "auto",
        tented_top: true,
        tented_bottom: true,
        locked: false,
        start_layer: "top",
        end_layer: "bottom",
        kind: "through",
        filled_capped: false,
      },
      {
        pos: [16_000_000, 10_000_000],
        drill_nm: 150_000,
        outer_dia_nm: 350_000,
        net: "GND",
        origin: "auto",
        tented_top: true,
        tented_bottom: true,
        locked: false,
        start_layer: "top",
        end_layer: "bottom",
        kind: "through",
        filled_capped: false,
      },
    );

    const aspectVs = runDfmChecks(board).filter((v) => v.code === "dfm.drill_aspect");
    expect(aspectVs.length).toBe(2);
    expect(aspectVs.find((v) => v.severity === "error")?.message).toContain("10.67:1");
    expect(aspectVs.find((v) => v.severity === "warning")?.message).toContain("8.89:1");
  });

  test("3. dfm.copper_balance: 0.5mm grid bitset flags Top/Bottom & In1/In2 imbalance >25% with max >35%", () => {
    const bigPourPoly: [number, number][] = [
      [2_000_000, 2_000_000],
      [58_000_000, 2_000_000],
      [58_000_000, 38_000_000],
      [2_000_000, 38_000_000],
    ];
    const imbalanced = makeBaseBoard({
      pours: [
        {
          net: "GND",
          layer: "top",
          clearance_nm: 200_000,
          shapes: [{ outer: bigPourPoly, holes: [] }],
          spokes: [],
        },
        {
          net: "GND",
          layer: "in1",
          clearance_nm: 200_000,
          shapes: [{ outer: bigPourPoly, holes: [] }],
          spokes: [],
        },
      ],
    });
    const cbVs = runDfmChecks(imbalanced).filter((v) => v.code === "dfm.copper_balance");
    expect(cbVs.length).toBe(2); // Top vs Bottom, and In1 vs In2
    expect(cbVs.every((v) => v.severity === "warning")).toBe(true);

    // Add matching pours on bottom & in2 -> balanced -> 0 warnings!
    const balanced = makeBaseBoard({
      pours: [
        ...imbalanced.pours,
        {
          net: "GND",
          layer: "bottom",
          clearance_nm: 200_000,
          shapes: [{ outer: bigPourPoly, holes: [] }],
          spokes: [],
        },
        {
          net: "3V3",
          layer: "in2",
          clearance_nm: 200_000,
          shapes: [{ outer: bigPourPoly, holes: [] }],
          spokes: [],
        },
      ],
    });
    expect(runDfmChecks(balanced).filter((v) => v.code === "dfm.copper_balance")).toHaveLength(0);
  });

  test("4. dfm.vscore_stress: MLCC/crystal <1.0mm error, <1.5mm warning; other SMD <1.0mm warning; honors allow_edge_overhang", () => {
    const board = makeBaseBoard({
      outline: {
        ...makeBaseBoard().outline!,
        vscore_lines: [[[0, 20_000_000], [60_000_000, 20_000_000]]],
      },
      components: [
        // MLCC C1: body y in [20.7, 21.5] -> dist = 0.70mm -> ERROR
        makeComp({
          refdes: "P1x1_C1",
          footprint_name: "C_0603",
          value: "100nF",
          pos: [10_000_000, 21_100_000],
          body: [-800_000, -400_000, 800_000, 400_000],
          pads: [],
        }),
        // Crystal Y1: body y in [21.2, 22.8] -> dist = 1.20mm -> WARNING
        makeComp({
          refdes: "Y1",
          footprint_name: "XTAL_3225",
          value: "16MHz",
          pos: [20_000_000, 22_000_000],
          body: [-1_600_000, -800_000, 1_600_000, 800_000],
          pads: [],
        }),
        // Resistor R1: body y in [20.6, 21.4] -> dist = 0.60mm -> WARNING (non-MLCC SMD)
        makeComp({
          refdes: "R1",
          footprint_name: "R_0603",
          value: "10k",
          pos: [30_000_000, 21_000_000],
          body: [-800_000, -400_000, 800_000, 400_000],
          pads: [],
        }),
        // Edge-overhang USB connector crossing V-score -> SKIPPED
        makeComp({
          refdes: "J_USB",
          footprint_name: "USB_C",
          allow_edge_overhang: true,
          pos: [40_000_000, 20_000_000],
          body: [-4_000_000, -3_000_000, 4_000_000, 3_000_000],
          pads: [],
        }),
        // Safe MLCC C2 at 3.0mm away -> CLEAN
        makeComp({
          refdes: "C2",
          footprint_name: "C_0603",
          value: "1uF",
          pos: [50_000_000, 23_400_000],
          body: [-800_000, -400_000, 800_000, 400_000],
          pads: [],
        }),
      ],
    });

    const vs = runDfmChecks(board).filter((v) => v.code === "dfm.vscore_stress");
    expect(vs.length).toBe(3);
    expect(vs.find((v) => v.refdes === "P1x1_C1")?.severity).toBe("error");
    expect(vs.find((v) => v.refdes === "Y1")?.severity).toBe("warning");
    expect(vs.find((v) => v.refdes === "R1")?.severity).toBe("warning");
  });

  test("5. dfm.tombstone: flags asymmetric direct-pour or wide-vs-thin track on 0402/0603 passives", () => {
    const board = makeBaseBoard({
      components: [
        // C1 (0402): pad 1 directly inside solid GND pour, pad 2 on 0.15mm trace -> WARNING
        makeComp({
          refdes: "C1",
          footprint_name: "C_0402",
          pos: [10_000_000, 10_000_000],
          pads: [
            makePad({
              id: "1",
              world_pos: [9_500_000, 10_000_000],
              size: [500_000, 500_000],
              thermal_relief: false,
              net: "GND",
            }),
            makePad({
              id: "2",
              world_pos: [10_500_000, 10_000_000],
              size: [500_000, 500_000],
              net: "SIG1",
            }),
          ],
        }),
        // R1 (0603): pad 1 on 0.60mm power trace, pad 2 on 0.15mm thin trace -> WARNING
        makeComp({
          refdes: "R1",
          footprint_name: "R_0603",
          pos: [25_000_000, 10_000_000],
          pads: [
            makePad({
              id: "1",
              world_pos: [24_250_000, 10_000_000],
              size: [600_000, 600_000],
              net: "VBUS",
            }),
            makePad({
              id: "2",
              world_pos: [25_750_000, 10_000_000],
              size: [600_000, 600_000],
              net: "SIG2",
            }),
          ],
        }),
        // R2 (0603): symmetric 0.20mm tracks on both pads -> CLEAN
        makeComp({
          refdes: "R2",
          footprint_name: "R_0603",
          pos: [40_000_000, 10_000_000],
          pads: [
            makePad({
              id: "1",
              world_pos: [39_250_000, 10_000_000],
              size: [600_000, 600_000],
              net: "A",
            }),
            makePad({
              id: "2",
              world_pos: [40_750_000, 10_000_000],
              size: [600_000, 600_000],
              net: "B",
            }),
          ],
        }),
      ],
      pours: [
        {
          net: "GND",
          layer: "top",
          clearance_nm: 200_000,
          shapes: [
            {
              outer: [
                [8_000_000, 8_000_000],
                [9_900_000, 8_000_000],
                [9_900_000, 12_000_000],
                [8_000_000, 12_000_000],
              ],
              holes: [],
            },
          ],
          spokes: [],
        },
      ],
      tracks: [
        { layer: "top", a: [10_500_000, 10_000_000], b: [14_000_000, 10_000_000], width_nm: 150_000, net: "SIG1", origin: "auto", locked: false },
        { layer: "top", a: [24_250_000, 10_000_000], b: [20_000_000, 10_000_000], width_nm: 600_000, net: "VBUS", origin: "auto", locked: false },
        { layer: "top", a: [25_750_000, 10_000_000], b: [29_000_000, 10_000_000], width_nm: 150_000, net: "SIG2", origin: "auto", locked: false },
        { layer: "top", a: [39_250_000, 10_000_000], b: [36_000_000, 10_000_000], width_nm: 200_000, net: "A", origin: "auto", locked: false },
        { layer: "top", a: [40_750_000, 10_000_000], b: [44_000_000, 10_000_000], width_nm: 200_000, net: "B", origin: "auto", locked: false },
      ],
    });

    const ts = runDfmChecks(board).filter((v) => v.code === "dfm.tombstone");
    expect(ts.length).toBe(2);
    expect(ts.map((v) => v.refdes).sort()).toEqual(["C1", "R1"]);
  });

  test("6. dfm.bom_missing: flags populated SMD missing both lcsc and mpn; ignores DNP and THT", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({ refdes: "U1", lcsc: null, mpn: null, mount_type: "smd", dnp: false, pads: [] }),
        makeComp({ refdes: "U2", lcsc: "C1234", mpn: null, mount_type: "smd", dnp: false, pads: [] }),
        makeComp({ refdes: "U3", lcsc: null, mpn: "STM32F4", mount_type: "smd", dnp: false, pads: [] }),
        makeComp({ refdes: "R_DNP", lcsc: null, mpn: null, mount_type: "smd", dnp: true, pads: [] }),
        makeComp({ refdes: "J1", lcsc: null, mpn: null, mount_type: "tht", dnp: false, pads: [] }),
      ],
    });
    const bm = runDfmChecks(board).filter((v) => v.code === "dfm.bom_missing");
    expect(bm.length).toBe(1);
    expect(bm[0]!.refdes).toBe("U1");
    expect(bm[0]!.severity).toBe("warning");
    // Exact integer coordinates for `violation_from_plugin_json`
    expect(Number.isInteger(bm[0]!.pos![0])).toBe(true);
    expect(Number.isInteger(bm[0]!.pos![1])).toBe(true);
  });
});

// ---------------------------------------------------------------------------
// 5. JSON-RPC 2.0 Stdio Subprocess Integration & Determinism
// ---------------------------------------------------------------------------

describe("JSON-RPC 2.0 stdio transport", () => {
  test("real `bun run src/index.ts` subprocess handles plugin/info, all 4 exports, drc/check, and error codes", async () => {
    const board = makeBaseBoard({
      components: [
        makeComp({ refdes: "U1", lcsc: null, mpn: null }),
      ],
    });

    const requests = [
      { jsonrpc: "2.0", id: 1, method: "plugin/info" },
      { jsonrpc: "2.0", id: 2, method: "export/generate", params: { board, format: "ipc356" } },
      { jsonrpc: "2.0", id: 3, method: "export/generate", params: { board, format: "fab-drawing" } },
      { jsonrpc: "2.0", id: 4, method: "export/generate", params: { board, format: "assembly-drawing" } },
      { jsonrpc: "2.0", id: 5, method: "export/generate", params: { board, format: "ibom" } },
      { jsonrpc: "2.0", id: 6, method: "drc/check", params: { board, config: { mask_color: "green", fab: "jlcpcb" } } },
      { jsonrpc: "2.0", id: 7, method: "export/generate", params: { board, format: "unknown-fmt" } },
      { jsonrpc: "2.0", id: 8, method: "no/such/method" },
    ];

    const payload = requests.map((r) => JSON.stringify(r)).join("\n") + "\n";

    const runOnce = async (): Promise<string> => {
      const proc = Bun.spawn([process.execPath, "run", "src/index.ts"], {
        cwd: PLUGIN_ROOT,
        stdin: new Blob([payload]),
        stdout: "pipe",
        stderr: "pipe",
      });
      const stdout = await new Response(proc.stdout).text();
      const stderr = await new Response(proc.stderr).text();
      const exitCode = await proc.exited;
      expect(exitCode).toBe(0);
      expect(stderr).toBe("");
      return stdout;
    };

    const out1 = await runOnce();
    const out2 = await runOnce();
    // Byte-for-byte determinism across independent process runs!
    expect(out1).toBe(out2);

    const resps = out1
      .trimEnd()
      .split("\n")
      .map((l) => JSON.parse(l));
    expect(resps.length).toBe(8);

    // id 1: plugin/info
    expect(resps[0].jsonrpc).toBe("2.0");
    expect(resps[0].id).toBe(1);
    expect(resps[0].result.name).toBe("manufacturing");
    expect(resps[0].result.export_formats).toEqual(["ipc356", "fab-drawing", "assembly-drawing", "ibom"]);

    // id 2: ipc356
    expect(resps[1].result.files[0].rel_path).toBe("board.ipc");
    const ipcText = Buffer.from(resps[1].result.files[0].content_b64, "base64").toString("utf8");
    expect(ipcText).toContain("P  UNITS CUST 1");
    expect(ipcText.trimEnd().endsWith("999")).toBe(true);

    // id 3: fab-drawing
    expect(resps[2].result.files[0].rel_path).toBe("fab_drawing.svg");
    const fabSvg = Buffer.from(resps[2].result.files[0].content_b64, "base64").toString("utf8");
    expect(fabSvg).toContain("FABRICATION DRAWING");

    // id 4: assembly-drawing
    expect(resps[3].result.files[0].rel_path).toBe("assembly_drawing.svg");
    const asmSvg = Buffer.from(resps[3].result.files[0].content_b64, "base64").toString("utf8");
    expect(asmSvg).toContain("ASSEMBLY DRAWING");

    // id 5: ibom
    expect(resps[4].result.files[0].rel_path).toBe("board_ibom.html");
    const ibomHtml = Buffer.from(resps[4].result.files[0].content_b64, "base64").toString("utf8");
    expect(ibomHtml.startsWith("<!DOCTYPE html>")).toBe(true);
    expect(ibomHtml).toContain("Tracera iBOM");

    // id 6: drc/check
    expect(resps[5].result.violations.some((v: { code: string }) => v.code === "dfm.bom_missing")).toBe(true);

    // id 7: unsupported format -> -32602
    expect(resps[6].error.code).toBe(-32602);

    // id 8: unknown method -> -32601
    expect(resps[7].error.code).toBe(-32601);
  });

  test("direct handleRpcRequest returns -32600 for invalid JSON-RPC version", () => {
    const resp = handleRpcRequest({ jsonrpc: "1.0", id: 9, method: "ping" });
    expect("error" in resp && resp.error.code).toBe(-32600);
  });

  test("persistent streaming NDJSON mode flushes responses per line before stdin EOF", async () => {
    const manifest = JSON.parse(
      readFileSync(join(PLUGIN_ROOT, "tracera-plugin.json"), "utf8"),
    );
    expect(manifest.persistent).toBe(true);

    const proc = Bun.spawn([process.execPath, "run", join(PLUGIN_ROOT, "src", "index.ts")], {
      stdin: "pipe",
      stdout: "pipe",
      stderr: "pipe",
    });
    const reader = proc.stdout.getReader();
    const dec = new TextDecoder();
    let buf = "";
    const readLine = async (): Promise<string> => {
      while (true) {
        const nl = buf.indexOf("\n");
        if (nl !== -1) {
          const line = buf.slice(0, nl);
          buf = buf.slice(nl + 1);
          return line;
        }
        const { value, done } = await reader.read();
        if (done) throw new Error("unexpected EOF");
        buf += dec.decode(value, { stream: true });
      }
    };

    for (const id of [1, 2, 3]) {
      proc.stdin.write(JSON.stringify({ jsonrpc: "2.0", id, method: "ping", params: {} }) + "\n");
      proc.stdin.flush();
      const resp = JSON.parse(await readLine());
      expect(resp.jsonrpc).toBe("2.0");
      expect(resp.id).toBe(id);
      expect(resp.result.ok).toBe(true);
    }
    proc.stdin.end();
    expect(await proc.exited).toBe(0);
  });
});

describe("Round 1 adversarial hardening fixes (D3 - manufacturing)", () => {
  test("P1: ipc356 switches to CUST 0 when pad X or Y dimension exceeds 9.999 mm (e.g. D2PAK 10.6 mm tab)", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({
          refdes: "Q1",
          footprint_name: "TO-263-2_D2PAK",
          pads: [
            makePad({
              id: "2",
              world_pos: [20_000_000, 20_000_000],
              size: [10_600_000, 8_800_000],
              shape: "rect",
              hole_type: "none",
              net: "VIN",
            }),
          ],
        }),
      ],
    });
    const ipc = generateIpc356(board);
    expect(ipc).toContain("P  UNITS CUST 0");
    expect(ipc).not.toContain("P  UNITS CUST 1");
    // 10.6 mm = 0.4173 in -> X4173 (not clamped to 9999!)
    const dataLine = ipc.split("\n").find((l) => l.startsWith("327"))!;
    expect(dataLine.length).toBe(80);
    expect(dataLine.slice(57, 62)).toBe("X4173");
  });

  test("P1: ipc356 emits warning comment for slotted PTH dimensions", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({
          refdes: "J1",
          footprint_name: "USB_C_16P",
          pads: [
            makePad({
              id: "SH1",
              world_pos: [15_000_000, 15_000_000],
              size: [1_200_000, 2_400_000],
              shape: "obround",
              hole_type: "pth",
              drill_nm: 600_000,
              slot_nm: [600_000, 1_800_000],
              net: "GND",
            }),
          ],
        }),
      ],
    });
    const ipc = generateIpc356(board);
    expect(ipc).toContain("C  WARN SLOTTED PTH J1-SH1 0.600x1.800MM (MIN DRILL 0.600MM)");
    for (const line of ipc.trimEnd().split("\n")) expect(line.length).toBeLessThanOrEqual(80);
  });

  test("P1: ipc356 escapes literal 'N/C' net name so it never collides with unnetted 327N/C", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({
          refdes: "U1",
          pads: [
            makePad({ id: "1", world_pos: [10_000_000, 10_000_000], net: "N/C" }),
            makePad({ id: "2", world_pos: [12_000_000, 10_000_000], net: "N/C" }),
            makePad({ id: "3", world_pos: [14_000_000, 10_000_000], net: null }),
          ],
        }),
      ],
    });
    const ipc = generateIpc356(board);
    // Literal "N/C" net must be aliased via P  NNAME so it stays distinct from unnetted 327N/C
    expect(ipc).toMatch(/^P  NNAME NNAME0001 N\/C$/m);
    const dataLines = ipc.split("\n").filter((l) => l.startsWith("327"));
    expect(dataLines.length).toBe(3);
    const aliasedLines = dataLines.filter((l) => l.slice(3, 17).trim() === "NNAME0001");
    const unnettedLines = dataLines.filter((l) => l.slice(3, 17).trim() === "N/C");
    expect(aliasedLines.length).toBe(2);
    expect(unnettedLines.length).toBe(1);
    expect(unnettedLines[0]!.slice(27, 31).trim()).toBe("3");
  });

  test("P1: dfm checkCopperBalance uses per-axis stepX/stepY so boards > 500 mm are not clipped", () => {
    // 1000 mm x 20 mm board: top copper pour ONLY on [520..990 mm] (100% past the old 500 mm clipping cutoff!),
    // bottom copper pour empty -> ~42.3% top vs 0% bottom (> 35% max, > 25% diff) must flag dfm.copper_balance!
    const W = 1_000_000_000; // 1000 mm
    const H = 20_000_000;    // 20 mm
    const board = makeBaseBoard({
      outline: {
        width_nm: W,
        height_nm: H,
        corner_radius_nm: 0,
        thickness_nm: 1_600_000,
        copper_oz: 1,
        layer_count: 2,
        stackup: "2L",
        dielectrics: [{ thickness_nm: 1_500_000, er_x100: 450, is_core: true }],
        outer: [[0, 0], [W, 0], [W, H], [0, H]],
        cutouts: [],
        vscore_lines: [],
      },
      components: [],
      pours: [
        {
          id: "pour_right",
          net: "GND",
          layer: "top",
          priority: 0,
          shapes: [
            {
              outer: [
                [520_000_000, 1_000_000],
                [990_000_000, 1_000_000],
                [990_000_000, 19_000_000],
                [520_000_000, 19_000_000],
              ],
              holes: [],
            },
          ],
          spokes: [],
        },
      ],
    });
    const bal = runDfmChecks(board).filter((v) => v.code === "dfm.copper_balance");
    expect(bal.length).toBe(1);
    expect(bal[0]!.message).toContain("top");
    expect(bal[0]!.message).toContain("bottom");
  });
});

describe("Round 2 adversarial hardening fixes (R2-D3 - manufacturing)", () => {
  test("R2-D3: ipc356 exports non-square circle pads as obrounds with actual Y dimension and rotation", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({
          refdes: "U1",
          pads: [
            // Non-square "circle" pad (2.0 mm x 1.0 mm, rotated 90 deg) -> must preserve Y1000 and R090!
            makePad({
              id: "1",
              world_pos: [10_000_000, 10_000_000],
              size: [2_000_000, 1_000_000],
              shape: "circle",
              world_rot_mdeg: 90_000,
              hole_type: "none",
              net: "SIG1",
            }),
            // True square circle pad (1.5 mm x 1.5 mm, rotated 45 deg) -> remains circular (Y0000, R000)
            makePad({
              id: "2",
              world_pos: [14_000_000, 10_000_000],
              size: [1_500_000, 1_500_000],
              shape: "circle",
              world_rot_mdeg: 45_000,
              hole_type: "none",
              net: "SIG2",
            }),
          ],
        }),
      ],
    });
    const ipc = generateIpc356(board);
    const lines = ipc.split("\n").filter((l) => l.startsWith("327"));
    expect(lines.length).toBe(2);
    const p1 = lines.find((l) => l.slice(27, 31).trim() === "1")!;
    const p2 = lines.find((l) => l.slice(27, 31).trim() === "2")!;
    expect(p1.length).toBe(80);
    expect(p2.length).toBe(80);
    // Cols 58-62 = X size, 63-67 = Y size, 68-71 = rotation (0-indexed: 57..62, 62..67, 67..71)
    expect(p1.slice(57, 62)).toBe("X2000");
    expect(p1.slice(62, 67)).toBe("Y1000");
    expect(p1.slice(67, 71)).toBe("R090");

    expect(p2.slice(57, 62)).toBe("X1500");
    expect(p2.slice(62, 67)).toBe("Y0000");
    expect(p2.slice(67, 71)).toBe("R000");
  });
});

describe("Round 5 adversarial hardening fixes (R5-D - manufacturing)", () => {
  test("R5-B P2-2: dfm.tombstone deduplicates collinear/internal sub-segments per exit octant without masking true wide-vs-thin asymmetry", () => {
    const board = makeBaseBoard({
      components: [
        // R_SEG (0402): pad 1 touched by 5 collinear/internal 0.15 mm sub-segments along -X;
        // pad 2 touched by 1 x 0.15 mm trace along +X -> effective width 0.150 mm on both pads -> CLEAN!
        makeComp({
          refdes: "R_SEG",
          footprint_name: "R_0402",
          pos: [10_000_000, 10_000_000],
          pads: [
            makePad({
              id: "1",
              world_pos: [9_500_000, 10_000_000],
              size: [500_000, 500_000],
              net: "SIG_L",
            }),
            makePad({
              id: "2",
              world_pos: [10_500_000, 10_000_000],
              size: [500_000, 500_000],
              net: "SIG_R",
            }),
          ],
        }),
        // R_ASYM (0402): pad 1 on a real 0.60 mm trace, pad 2 on 0.15 mm trace -> WARNING!
        makeComp({
          refdes: "R_ASYM",
          footprint_name: "R_0402",
          pos: [25_000_000, 10_000_000],
          pads: [
            makePad({
              id: "1",
              world_pos: [24_500_000, 10_000_000],
              size: [500_000, 500_000],
              net: "PWR_WIDE",
            }),
            makePad({
              id: "2",
              world_pos: [25_500_000, 10_000_000],
              size: [500_000, 500_000],
              net: "SIG_THIN",
            }),
          ],
        }),
      ],
      tracks: [
        // 5 collinear/internal 0.15 mm sub-segments touching R_SEG pad 1 (9.5 mm, half-width 0.25 mm -> left edge 9.25 mm)
        { layer: "top", a: [9_500_000, 10_000_000], b: [9_420_000, 10_000_000], width_nm: 150_000, net: "SIG_L", origin: "auto", locked: false },
        { layer: "top", a: [9_420_000, 10_000_000], b: [9_340_000, 10_000_000], width_nm: 150_000, net: "SIG_L", origin: "auto", locked: false },
        { layer: "top", a: [9_340_000, 10_000_000], b: [9_260_000, 10_000_000], width_nm: 150_000, net: "SIG_L", origin: "auto", locked: false },
        { layer: "top", a: [9_260_000, 10_000_000], b: [9_200_000, 10_000_000], width_nm: 150_000, net: "SIG_L", origin: "auto", locked: false },
        { layer: "top", a: [9_200_000, 10_000_000], b: [7_000_000, 10_000_000], width_nm: 150_000, net: "SIG_L", origin: "auto", locked: false },
        // Single 0.15 mm trace on R_SEG pad 2
        { layer: "top", a: [10_500_000, 10_000_000], b: [13_000_000, 10_000_000], width_nm: 150_000, net: "SIG_R", origin: "auto", locked: false },
        // Genuine asymmetric tracks on R_ASYM
        { layer: "top", a: [24_500_000, 10_000_000], b: [21_000_000, 10_000_000], width_nm: 600_000, net: "PWR_WIDE", origin: "auto", locked: false },
        { layer: "top", a: [25_500_000, 10_000_000], b: [28_000_000, 10_000_000], width_nm: 150_000, net: "SIG_THIN", origin: "auto", locked: false },
      ],
    });

    const ts = runDfmChecks(board).filter((v) => v.code === "dfm.tombstone");
    expect(ts.map((v) => v.refdes)).toEqual(["R_ASYM"]);
    expect(ts[0]!.message).toContain("0.600mm");
    expect(ts[0]!.message).toContain("0.150mm");
  });

  test("R5-B P2-2: assembly_drawing.svg title block specifies IPC-A-610 CLASS 2 (matching Note 1) while fab_drawing.svg keeps IPC-6012 CLASS 2", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({ refdes: "R1", footprint_name: "R_0603", value: "10k", lcsc: "C25804" }),
      ],
    });
    const asmSvg = generateAssemblyDrawingSvg(board);
    const fabSvg = generateFabDrawingSvg(board);

    const asmTitleBlock = asmSvg.slice(asmSvg.indexOf('<g id="title-block">'));
    expect(asmTitleBlock).toContain("IPC-A-610 CLASS 2");
    expect(asmSvg).not.toContain("IPC-6012 CLASS 2");

    const fabTitleBlock = fabSvg.slice(fabSvg.indexOf('<g id="title-block">'));
    expect(fabTitleBlock).toContain("IPC-6012 CLASS 2");
  });

  test("R5-B P2-3: ipc356 emits C WARNING comment for slotted NPTH holes just like slotted PTH holes", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({
          refdes: "H1",
          mount_type: "mech",
          pads: [
            makePad({
              id: "M1",
              world_pos: [12_000_000, 14_000_000],
              size: [800_000, 2_400_000],
              shape: "obround",
              hole_type: "npth",
              drill_nm: 0,
              slot_nm: [800_000, 2_400_000],
              net: null,
            }),
          ],
        }),
      ],
    });
    const ipc = generateIpc356(board);
    expect(ipc).toContain(
      "C  WARN SLOTTED NPTH H1-M1 0.800x2.400MM (MIN DRILL 0.800MM)",
    );
    for (const line of ipc.trimEnd().split("\n")) expect(line.length).toBeLessThanOrEqual(80);
    const rec367 = ipc.split("\n").find((l) => l.startsWith("367"));
    expect(rec367).toBeDefined();
    expect(rec367!.length).toBe(80);
    expect(rec367!).toContain("D0800U");
  });
});

describe("Round 6 adversarial hardening fixes (R6-B/C/D - manufacturing)", () => {
  test("R6-C P1-2: ipc356 routes non-ASCII and space-containing nets through deterministic P  NNAME alias table without colliding or becoming N/C", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({
          refdes: "U1",
          pads: [
            makePad({ id: "1", world_pos: [10_000_000, 10_000_000], net: "MOTOR_1" }),
            makePad({ id: "2", world_pos: [12_000_000, 10_000_000], net: "MOTOR_φ1" }),
            makePad({ id: "3", world_pos: [14_000_000, 10_000_000], net: "日本語ネット" }),
            makePad({ id: "4", world_pos: [16_000_000, 10_000_000], net: "A B" }),
            makePad({ id: "5", world_pos: [18_000_000, 10_000_000], net: "A_B" }),
            makePad({ id: "6", world_pos: [20_000_000, 10_000_000], net: null }),
          ],
        }),
      ],
    });

    const ipc = generateIpc356(board);
    const lines = ipc.trimEnd().split("\n");
    const recs = lines.filter((l) => l.startsWith("327"));
    expect(recs.length).toBe(6);
    for (const r of recs) expect(r.length).toBe(80);

    const netForPin = (pin: string) =>
      recs.find((l) => l.slice(27, 31).trim() === pin)!.slice(3, 17).trim();

    // Pure ASCII nets stay verbatim
    expect(netForPin("1")).toBe("MOTOR_1");
    expect(netForPin("5")).toBe("A_B");
    // Unnetted pad stays N/C
    expect(netForPin("6")).toBe("N/C");
    // Unicode and space nets are aliased via NNAME000x, never colliding with MOTOR_1 / A_B / N/C!
    const phiNet = netForPin("2");
    const jpNet = netForPin("3");
    const spaceNet = netForPin("4");
    expect(phiNet).toMatch(/^NNAME\d{4}$/);
    expect(jpNet).toMatch(/^NNAME\d{4}$/);
    expect(spaceNet).toMatch(/^NNAME\d{4}$/);
    expect(new Set([netForPin("1"), phiNet, jpNet, spaceNet, netForPin("5"), netForPin("6")]).size).toBe(6);

    expect(lines).toContain(`P  NNAME ${phiNet} MOTOR_φ1`);
    expect(lines).toContain(`P  NNAME ${jpNet} 日本語ネット`);
    expect(lines).toContain(`P  NNAME ${spaceNet} A B`);
  });

  test("R6-B P1-2: ipc356 skips paste-only pads (has_copper=false or 0x0 with no drill) while preserving NPTH tooling holes", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({
          refdes: "U1",
          pads: [
            // Normal SMD pad -> kept
            makePad({ id: "1", world_pos: [10_000_000, 10_000_000], size: [800_000, 800_000], hole_type: "none", net: "SIG" }),
            // Paste-only pad marked has_copper=false -> skipped
            makePad({ id: "P1", world_pos: [11_000_000, 10_000_000], size: [600_000, 600_000], hole_type: "none", has_copper: false, net: null }),
            // Paste-only pad with 0x0 size and no drill -> skipped
            makePad({ id: "P2", world_pos: [12_000_000, 10_000_000], size: [0, 0], hole_type: "none", drill_nm: 0, net: null }),
            // Drilled NPTH mounting hole with 0x0 copper size and has_copper=false -> kept as 367!
            makePad({ id: "MH1", world_pos: [15_000_000, 15_000_000], size: [0, 0], hole_type: "npth", has_copper: false, drill_nm: 3_200_000, net: null }),
          ],
        }),
      ],
    });
    const ipc = generateIpc356(board);
    const recs327 = ipc.split("\n").filter((l) => l.startsWith("327"));
    const recs367 = ipc.split("\n").filter((l) => l.startsWith("367"));
    expect(recs327.length).toBe(1);
    expect(recs327[0]!.slice(27, 31).trim()).toBe("1");
    expect(recs367.length).toBe(1);
    expect(recs367[0]!.slice(27, 31).trim()).toBe("MH1");
  });

  test("R6-D P1-6: fab_drawing and assembly_drawing reject non-finite or > 2e9 nm coords with -32602 (never Infinity/NaN SVG)", () => {
    const hugeBoard = makeBaseBoard({
      components: [
        makeComp({
          refdes: "R1",
          pos: [1e308, 10_000_000],
          body: [-500_000, -500_000, 500_000, 500_000],
        }),
      ],
    });
    for (const fmt of ["fab-drawing", "assembly-drawing"]) {
      const resp = handleRpcRequest({
        jsonrpc: "2.0",
        id: 201,
        method: "export/generate",
        params: { board: hugeBoard, format: fmt },
      });
      expect("error" in resp && resp.error.code).toBe(-32602);
    }

    const outOfRangeOutline = makeBaseBoard({
      outline: {
        width_nm: 3_000_000_000,
        height_nm: 40_000_000,
        corner_radius_nm: 0,
        thickness_nm: 1_600_000,
        copper_oz: 1,
        layer_count: 2,
        stackup: "2l",
        dielectrics: [],
        outer: [],
        cutouts: [],
        vscore_lines: [],
      },
    });
    const respOutline = handleRpcRequest({
      jsonrpc: "2.0",
      id: 202,
      method: "export/generate",
      params: { board: outOfRangeOutline, format: "assembly-drawing" },
    });
    expect("error" in respOutline && respOutline.error.code).toBe(-32602);
  });

  test("R6-D P1-6: partial/malformed BoardIrV1 never throws unhandled -32603 TypeError in drc/check or ibom/ipc356", () => {
    const partialBoard = {
      components: [
        {
          refdes: "R1",
          // intentionally omit footprint_name, pads, body, courtyard, mount_type, pos
          pads: [
            { id: "1", world_pos: [10_000_000, 10_000_000] }, // missing size, hole_type, drill_nm
          ],
        },
      ],
      vias: [
        { pos: [12_000_000, 12_000_000], outer_dia_nm: 500_000, drill_nm: 250_000, kind: "blind" }, // missing start_layer, end_layer
      ],
    };

    const drcResp = handleRpcRequest({
      jsonrpc: "2.0",
      id: 203,
      method: "drc/check",
      params: { board: partialBoard },
    });
    expect("result" in drcResp).toBe(true);

    for (const fmt of ["ibom", "ipc356", "fab-drawing", "assembly-drawing"]) {
      const expResp = handleRpcRequest({
        jsonrpc: "2.0",
        id: 204,
        method: "export/generate",
        params: { board: partialBoard, format: fmt },
      });
      expect("result" in expResp).toBe(true);
    }
  });
});

describe("Round 7 adversarial hardening fixes (R7-D - manufacturing)", () => {
  test("R7-D P1-1: ipc356 rejects non-finite and > 2e9 nm outline/pad/via values with -32602 (never NaN.NaN or 1e+302.16)", () => {
    const badOutline = makeBaseBoard({
      outline: {
        ...makeBaseBoard().outline!,
        width_nm: 1e308,
      },
    });
    const badOutlineNaN = makeBaseBoard({
      outline: {
        ...makeBaseBoard().outline!,
        height_nm: Number.NaN,
      },
    });
    const badOutlineThick = makeBaseBoard({
      outline: {
        ...makeBaseBoard().outline!,
        thickness_nm: 3_000_000_000,
      },
    });
    const badPadCoord = makeBaseBoard({
      components: [
        makeComp({
          refdes: "R1",
          pads: [makePad({ id: "1", world_pos: [1e308, 0] })],
        }),
      ],
    });
    const badVia = {
      pos: [Number.POSITIVE_INFINITY, 0] as [number, number],
      drill_nm: 300_000,
      outer_dia_nm: 500_000,
      net: "GND",
      origin: "auto",
      tented_top: false,
      tented_bottom: false,
      locked: false,
      start_layer: "top" as const,
      end_layer: "bottom" as const,
      kind: "through" as const,
      filled_capped: false,
    };
    const badViaCoord = makeBaseBoard({
      vias: [badVia],
      all_vias: undefined,
    });
    const badAllViaCoord = makeBaseBoard({
      all_vias: [badVia],
    });

    for (const b of [badOutline, badOutlineNaN, badOutlineThick, badPadCoord, badViaCoord, badAllViaCoord]) {
      const resp = handleRpcRequest({
        jsonrpc: "2.0",
        id: 711,
        method: "export/generate",
        params: { board: b, format: "ipc356" },
      });
      expect("error" in resp && resp.error.code).toBe(-32602);
    }

    expect(() => fmtNmMm(Number.NaN, 2)).toThrow(/Invalid nanometer value/i);
    expect(() => fmtNmMm(1e308, 2)).toThrow(/out of safe range/i);
  });

  test("R7-D P1-2: extractBoard rejects null/non-object entries in components, nets, tracks, vias, all_vias with -32602", () => {
    const base = makeBaseBoard();
    const malformedBoards = [
      { ...base, components: [null] },
      { ...base, nets: [null] },
      { ...base, tracks: [42] },
      { ...base, vias: ["bad"] },
      { ...base, all_vias: [null] },
    ];
    for (const b of malformedBoards) {
      const drcResp = handleRpcRequest({
        jsonrpc: "2.0",
        id: 712,
        method: "drc/check",
        params: { board: b },
      });
      expect("error" in drcResp && drcResp.error.code).toBe(-32602);
      const expResp = handleRpcRequest({
        jsonrpc: "2.0",
        id: 713,
        method: "export/generate",
        params: { board: b, format: "ipc356" },
      });
      expect("error" in expResp && expResp.error.code).toBe(-32602);
    }
  });

  test("R7-C P2-2: slotted PTH and NPTH warning lines stay strictly <= 80 chars even with long refdes/pin names", () => {
    const board = makeBaseBoard({
      components: [
        makeComp({
          refdes: "J_VERY_LONG_CONNECTOR_REFDES_123456",
          pads: [
            makePad({
              id: "SHIELD_LONG_PIN_A",
              world_pos: [10_000_000, 10_000_000],
              size: [1_200_000, 3_000_000],
              shape: "obround",
              hole_type: "pth",
              drill_nm: 600_000,
              slot_nm: [600_000, 2_400_000],
              net: "GND",
            }),
            makePad({
              id: "MECH_LONG_PIN_B",
              world_pos: [20_000_000, 10_000_000],
              size: [1_200_000, 3_000_000],
              shape: "obround",
              hole_type: "npth",
              drill_nm: 0,
              slot_nm: [800_000, 2_600_000],
              net: null,
            }),
          ],
        }),
      ],
    });
    const ipc = generateIpc356(board);
    const lines = ipc.trimEnd().split("\n");
    const warns = lines.filter((l) => l.startsWith("C  WARN SLOTTED "));
    expect(warns.length).toBe(2);
    for (const w of warns) {
      expect(w.length).toBeLessThanOrEqual(80);
    }
    // Check all warning/data lines obey 80 columns (excluding REFMAP/PINMAP long alias map lines)
    for (const l of lines) {
      if (l.startsWith("C  REFMAP ") || l.startsWith("C  PINMAP ")) continue;
      expect(l.length).toBeLessThanOrEqual(80);
    }
  });
});

describe("Round 8 adversarial hardening fixes (R8-Fixer C - manufacturing)", () => {
  test("R8-C P1: checkMaskSliver skips Phase-1 circuit-only schematics with outline: null", () => {
    const components = [
      makeComp({
        refdes: "R1",
        pads: [
          makePad({
            id: "1",
            world_pos: [10_000_000, 10_000_000],
            size: [600_000, 600_000],
            mask_expansion_nm: 50_000,
            net: "NET_A",
          }),
        ],
      }),
      makeComp({
        refdes: "R2",
        pads: [
          makePad({
            id: "1",
            world_pos: [10_500_000, 10_000_000],
            size: [600_000, 600_000],
            mask_expansion_nm: 50_000,
            net: "NET_B",
          }),
        ],
      }),
    ];
    const noOutline = makeBaseBoard({ outline: null, components });
    expect(runDfmChecks(noOutline, { mask_color: "green" }).filter((v) => v.code === "dfm.mask_sliver")).toEqual([]);

    const withOutline = makeBaseBoard({ components });
    expect(
      runDfmChecks(withOutline, { mask_color: "green" }).filter((v) => v.code === "dfm.mask_sliver").length,
    ).toBeGreaterThan(0);
  });

  test("R8-A P1-2: extractBoard rejects null/primitive/array elements inside comp.pads with -32602", () => {
    const base = makeBaseBoard();
    for (const badPads of [[null], [42], ["bad"], [[]]]) {
      const badBoard = {
        ...base,
        components: [{ ...makeComp({ refdes: "R1" }), pads: badPads }],
      };
      const drcResp = handleRpcRequest({
        jsonrpc: "2.0",
        id: 811,
        method: "drc/check",
        params: { board: badBoard },
      });
      expect("error" in drcResp && drcResp.error.code).toBe(-32602);
      const expResp = handleRpcRequest({
        jsonrpc: "2.0",
        id: 812,
        method: "export/generate",
        params: { board: badBoard, format: "ipc356" },
      });
      expect("error" in expResp && expResp.error.code).toBe(-32602);
    }
  });
});
