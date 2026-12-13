import { describe, expect, test } from "bun:test";

import { buildIbomData, escapeHtml, generateIbomHtml, safeJsonForScript } from "../src/ibom.ts";
import { handleRpcRequest } from "../src/index.ts";
import { BoardIrV1, ComponentIr, LayerName, PadIr, TrackSegmentIr, ViaIr } from "../src/types.ts";

function makeRules(name = "jlcpcb_4l"): BoardIrV1["rules"] {
  return {
    name,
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
    mask_expansion_nm: overrides.mask_expansion_nm ?? null,
    paste_apertures: overrides.paste_apertures ?? [],
    pin_type: overrides.pin_type ?? "passive",
    thermal_relief: overrides.thermal_relief ?? true,
    fine_pitch: overrides.fine_pitch ?? false,
    net: overrides.net ?? null,
  };
}

function makeComp(overrides: Partial<ComponentIr> & { refdes: string }): ComponentIr {
  const cx = overrides.pos?.[0] ?? 10_000_000;
  const cy = overrides.pos?.[1] ?? 10_000_000;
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
    pos: [cx, cy],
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
      makePad({ id: "1", pos: [-750_000, 0], world_pos: [cx - 750_000, cy], net: "VCC" }),
      makePad({ id: "2", pos: [750_000, 0], world_pos: [cx + 750_000, cy], net: "GND" }),
    ],
    pin_aliases: {},
    nc_pads: [],
    silk: overrides.silk ?? [
      { kind: "line", a: [-800_000, 450_000], b: [800_000, 450_000], width_nm: 150_000 },
      { kind: "circle", center: [-900_000, 0], radius_nm: 150_000, width_nm: 120_000, filled: true },
    ],
    thermal_vias: overrides.thermal_vias ?? [],
  };
}

function makeRichBoard(layerCount = 6): BoardIrV1 {
  const layers: LayerName[] =
    layerCount === 6
      ? ["top", "in1", "in2", "in3", "in4", "bottom"]
      : ["top", "in1", "in2", "bottom"];

  const tracks: TrackSegmentIr[] = [
    { layer: "top", a: [9_250_000, 10_000_000], b: [20_000_000, 10_000_000], width_nm: 250_000, net: "VCC_3V3", origin: "auto", locked: false },
    { layer: "in1", a: [20_000_000, 10_000_000], b: [30_000_000, 15_000_000], width_nm: 200_000, net: "SPI_CLK", origin: "auto", locked: false },
    { layer: "in2", a: [10_750_000, 10_000_000], b: [35_000_000, 20_000_000], width_nm: 300_000, net: "GND", origin: "auto", locked: false },
    { layer: "bottom", a: [30_000_000, 25_000_000], b: [45_000_000, 25_000_000], width_nm: 200_000, net: "USB_DP", origin: "auto", locked: false },
  ];
  if (layers.includes("in3") && layers.includes("in4")) {
    tracks.push(
      { layer: "in3", a: [15_000_000, 18_000_000], b: [40_000_000, 18_000_000], width_nm: 150_000, net: "USB_DM", origin: "auto", locked: false },
      { layer: "in4", a: [15_000_000, 22_000_000], b: [40_000_000, 22_000_000], width_nm: 180_000, net: "VCC_3V3", origin: "auto", locked: false },
    );
  }

  const vias: ViaIr[] = [
    {
      pos: [20_000_000, 10_000_000],
      drill_nm: 300_000,
      outer_dia_nm: 550_000,
      net: "VCC_3V3",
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
      pos: [24_000_000, 12_000_000],
      drill_nm: 150_000,
      outer_dia_nm: 350_000,
      net: "SPI_CLK",
      origin: "manual",
      tented_top: false,
      tented_bottom: true,
      locked: false,
      start_layer: "top",
      end_layer: "in1",
      kind: "blind",
      filled_capped: false,
    },
    {
      pos: [26_000_000, 14_000_000],
      drill_nm: 200_000,
      outer_dia_nm: 450_000,
      net: "GND",
      origin: "manual",
      tented_top: true,
      tented_bottom: true,
      locked: false,
      start_layer: "in1",
      end_layer: "in2",
      kind: "buried",
      filled_capped: false,
    },
    {
      pos: [28_000_000, 16_000_000],
      drill_nm: 100_000,
      outer_dia_nm: 250_000,
      net: "USB_DP",
      origin: "manual",
      tented_top: false,
      tented_bottom: false,
      locked: false,
      start_layer: "top",
      end_layer: "in1",
      kind: "micro",
      filled_capped: true,
    },
  ];

  return {
    ir_version: 1,
    outline: {
      width_nm: 60_000_000,
      height_nm: 40_000_000,
      corner_radius_nm: 2_000_000,
      thickness_nm: 1_600_000,
      copper_oz: 1,
      layer_count: layerCount,
      stackup: layerCount === 6 ? "6l_std" : "3313",
      dielectrics: [
        { thickness_nm: 100_000, er_x100: 405, is_core: false },
        { thickness_nm: 1_200_000, er_x100: 460, is_core: true },
        { thickness_nm: 100_000, er_x100: 405, is_core: false },
      ],
      outer: [
        [0, 0],
        [60_000_000, 0],
        [60_000_000, 40_000_000],
        [0, 40_000_000],
      ],
      cutouts: [
        [
          [50_000_000, 5_000_000],
          [55_000_000, 5_000_000],
          [55_000_000, 12_000_000],
          [50_000_000, 12_000_000],
        ],
      ],
      vscore_lines: [[[0, 40_000_000], [60_000_000, 40_000_000]]],
    },
    rules: makeRules(`jlcpcb_${layerCount}l`),
    panel: null,
    components: [
      makeComp({
        refdes: "R1",
        value: "10k",
        footprint_name: "R_0603",
        lcsc: "C25804",
        mpn: "RC0603FR-0710KL",
        side: "top",
        pos: [10_000_000, 10_000_000],
        pads: [
          makePad({ id: "1", world_pos: [9_250_000, 10_000_000], shape: "rect", net: "VCC_3V3" }),
          makePad({ id: "2", world_pos: [10_750_000, 10_000_000], shape: "rounded_rect", radius_nm: 120_000, net: "GND" }),
        ],
      }),
      makeComp({
        refdes: "R2",
        value: "10k",
        footprint_name: "R_0603",
        lcsc: "C25804",
        mpn: "RC0603FR-0710KL",
        side: "top",
        pos: [15_000_000, 10_000_000],
        pads: [
          makePad({ id: "1", world_pos: [14_250_000, 10_000_000], shape: "rect", net: "VCC_3V3" }),
          makePad({ id: "2", world_pos: [15_750_000, 10_000_000], shape: "rect", net: "SPI_CLK" }),
        ],
      }),
      makeComp({
        refdes: "C1",
        value: "100nF",
        footprint_name: "C_0402",
        lcsc: "C1525",
        mpn: "CL05B104KO5NNNC",
        side: "bottom",
        pos: [30_000_000, 25_000_000],
        pads: [
          makePad({ id: "1", world_pos: [29_500_000, 25_000_000], shape: "obround", net: "USB_DP" }),
          makePad({ id: "2", world_pos: [30_500_000, 25_000_000], shape: "obround", net: "GND" }),
        ],
      }),
      // Populated SMD missing LCSC & MPN -> triggers `dfm.bom_missing` overlay pin
      makeComp({
        refdes: "U1",
        value: "MCU",
        footprint_name: "QFN-32",
        lcsc: null,
        mpn: null,
        side: "top",
        pos: [35_000_000, 20_000_000],
        pads: [
          makePad({ id: "1", world_pos: [33_000_000, 20_000_000], shape: "rounded_rect", radius_nm: 80_000, net: "SPI_CLK" }),
          makePad({ id: "2", world_pos: [37_000_000, 20_000_000], shape: "rounded_rect", radius_nm: 80_000, net: "GND" }),
        ],
      }),
      // THT header with PTH circular + slotted mounting NPTH hole
      makeComp({
        refdes: "J1",
        value: "USB-C",
        footprint_name: "USB_C_16P",
        lcsc: "C2765186",
        mpn: "TYPE-C-16P",
        mount_type: "tht",
        side: "top",
        pos: [45_000_000, 25_000_000],
        pads: [
          makePad({
            id: "1",
            world_pos: [44_000_000, 25_000_000],
            shape: "circle",
            size: [1_600_000, 1_600_000],
            hole_type: "pth",
            drill_nm: 900_000,
            net: "USB_DP",
          }),
          makePad({
            id: "M1",
            world_pos: [46_000_000, 25_000_000],
            shape: "obround",
            size: [1_800_000, 1_200_000],
            hole_type: "npth",
            drill_nm: 800_000,
            slot_nm: [1_200_000, 600_000],
            net: null,
          }),
        ],
      }),
      // DNP resistor
      makeComp({
        refdes: "R99",
        value: "0R",
        footprint_name: "R_0603",
        lcsc: null,
        mpn: null,
        dnp: true,
        side: "top",
        pos: [10_000_000, 30_000_000],
      }),
    ],
    nets: [
      {
        name: "VCC_3V3",
        power_source: true,
        pads: [
          { refdes: "R1", pad_id: "1" },
          { refdes: "R2", pad_id: "1" },
        ],
        class: {
          width_nm: 250_000,
          clearance_nm: 150_000,
          via_drill_nm: 300_000,
          via_od_nm: 550_000,
          priority: 1,
          voltage_coated_warn_v: null,
          voltage_mv: 3300,
          current_ma: 500,
        },
      },
      {
        name: "GND",
        power_source: true,
        pads: [
          { refdes: "R1", pad_id: "2" },
          { refdes: "C1", pad_id: "2" },
          { refdes: "U1", pad_id: "2" },
        ],
        class: {
          width_nm: null,
          clearance_nm: null,
          via_drill_nm: null,
          via_od_nm: null,
          priority: 0,
          voltage_coated_warn_v: null,
          voltage_mv: 0,
          current_ma: null,
        },
      },
    ],
    diff_pairs: [],
    plane_intents: [],
    tracks,
    vias,
    all_vias: vias,
    pours: [
      {
        net: "GND",
        layer: "in2",
        clearance_nm: 200_000,
        shapes: [
          {
            outer: [
              [2_000_000, 2_000_000],
              [58_000_000, 2_000_000],
              [58_000_000, 38_000_000],
              [2_000_000, 38_000_000],
            ],
            holes: [
              [
                [50_000_000, 5_000_000],
                [55_000_000, 5_000_000],
                [55_000_000, 12_000_000],
                [50_000_000, 12_000_000],
              ],
            ],
          },
        ],
        spokes: [],
      },
    ],
    teardrops: [],
    keepouts: [],
    labels: [],
  };
}

function extractEmbeddedJson(html: string): ReturnType<typeof buildIbomData> {
  const m = html.match(/<script id="ibom-data" type="application\/json">([\s\S]*?)<\/script>/);
  expect(m).not.toBeNull();
  return JSON.parse(m![1]!);
}

function extractClientScript(html: string): string {
  const matches = [...html.matchAll(/<script>([\s\S]*?)<\/script>/g)];
  expect(matches.length).toBe(1);
  return matches[0]![1]!;
}

describe("Interactive HTML BOM (ibom)", () => {
  test("JSON-RPC export/generate with format 'ibom' emits board_ibom.html", () => {
    const board = makeRichBoard(4);
    const resp = handleRpcRequest({
      jsonrpc: "2.0",
      id: 42,
      method: "export/generate",
      params: { board, format: "ibom" },
    });
    expect("result" in resp).toBe(true);
    if (!("result" in resp)) return;
    const files = (resp.result as { files: { rel_path: string; content_b64: string }[] }).files;
    expect(files.length).toBe(1);
    expect(files[0]!.rel_path).toBe("board_ibom.html");
    const html = Buffer.from(files[0]!.content_b64, "base64").toString("utf8");
    expect(html.startsWith("<!DOCTYPE html>")).toBe(true);
    expect(html).toContain("</html>");
  });

  test("output is 100% self-contained offline HTML, zero external links, valid JS syntax, and byte-for-byte deterministic", () => {
    const board = makeRichBoard(6);
    const html1 = generateIbomHtml(board);
    const html2 = generateIbomHtml(board);

    expect(html1).toBe(html2);
    expect(html1).not.toContain("http://");
    expect(html1).not.toContain("https://");
    expect(html1).not.toMatch(/<script[^>]+src=/i);
    expect(html1).not.toMatch(/<link[^>]+href=/i);

    // Embedded client JS must parse with zero syntax errors
    const clientJs = extractClientScript(html1);
    expect(() => new Function(clientJs)).not.toThrow();

    // Essential interactive controls & features are present
    expect(html1).toContain('<canvas id="pcb-canvas"></canvas>');
    expect(html1).toContain('data-view="front"');
    expect(html1).toContain('data-view="both"');
    expect(html1).toContain('data-view="back"');
    expect(html1).toContain('id="btn-zoom-in"');
    expect(html1).toContain('id="btn-zoom-out"');
    expect(html1).toContain('id="btn-fit"');
    expect(html1).toContain('id="btn-autopan"');
    expect(html1).toContain('id="btn-theme"');
    expect(html1).toContain('id="search-input"');
    expect(html1).toContain('data-tab="bom"');
    expect(html1).toContain('data-tab="nets"');
    expect(html1).toContain('data-tab="dfm"');
    expect(html1).toContain("localStorage");
    expect(html1).toContain("tracera_ibom_v1_");
  });

  test("strict XSS escaping neutralizes </script>, <img onerror=...>, quotes, and HTML tags across all fields", () => {
    const xssScript = '</script><script>alert("pwn")</script>';
    const xssImg = `<img src=x onerror="alert('xss')">&<b>bold</b>`;
    const board = makeRichBoard(4);
    board.rules.name = `rules_${xssScript}_${xssImg}`;
    board.components[0]!.refdes = `R</script><img src=x onerror=alert(1)>`;
    board.components[0]!.value = xssImg;
    board.components[0]!.footprint_name = `FP_${xssScript}`;
    board.components[0]!.lcsc = `C123</script>`;
    board.components[0]!.mpn = `MPN"'><script>`;
    board.components[0]!.pads[0]!.net = `NET_${xssScript}`;
    board.nets[0]!.name = `NET_${xssScript}`;

    const html = generateIbomHtml(board);

    // Exactly 2 legitimate </script> tags in the entire document (#ibom-data + app JS)
    const closeScriptMatches = html.match(/<\/script>/gi) ?? [];
    expect(closeScriptMatches.length).toBe(2);

    // No raw unescaped <img tag or alert(1) HTML injection anywhere in HTML
    expect(html).not.toContain("<img ");
    expect(html).not.toContain("<b>bold</b>");
    expect(html).not.toContain('alert("pwn")</script>');

    // Helper unit checks
    expect(escapeHtml(`<a href="x">'&'</a>`)).toBe("&lt;a href=&quot;x&quot;&gt;&#39;&amp;&#39;&lt;/a&gt;");
    expect(safeJsonForScript({ a: "</script>&>" })).not.toContain("<");
    expect(safeJsonForScript({ a: "</script>&>" })).not.toContain(">");
    expect(safeJsonForScript({ a: "</script>&>" })).not.toContain("&");

    // Embedded JSON parses cleanly and preserves exact payload values in memory
    const data = extractEmbeddedJson(html);
    const refComp = data.comps.find((c) => c.v === xssImg);
    expect(refComp).toBeDefined();
    expect(refComp!.r).toBe(`R</script><img src=x onerror=alert(1)>`);
    expect(refComp!.l).toBe(`C123</script>`);
    expect(refComp!.m).toBe(`MPN"'><script>`);
    expect(data.nets.some((n) => n.n === `NET_${xssScript}`)).toBe(true);
  });

  test("embeds complete outline, cutouts, V-score, 6L multi-layer tracks/pours, 4 via kinds, pad shapes, grouped BOM, nets, and DFM findings", () => {
    const board = makeRichBoard(6);
    const html = generateIbomHtml(board);
    const data = extractEmbeddedJson(html);

    // 6-layer auto-detection
    expect(data.meta.lc).toBe(6);
    expect(data.layers).toEqual(["top", "in1", "in2", "in3", "in4", "bottom"]);
    expect(data.meta.w).toBe(60);
    expect(data.meta.h).toBe(40);
    expect(data.meta.hash.length).toBe(16);

    // Outline, cutouts, vscore
    expect(data.outline.outer.length).toBe(8);
    expect(data.outline.cutouts.length).toBe(1);
    expect(data.outline.vscores.length).toBe(1);

    // Tracks across all 6 layers
    const usedLayerIdxs = new Set(data.tracks.map((t) => t[0]));
    expect(usedLayerIdxs.size).toBe(6);

    // All 4 via kinds: through(0), blind(1), buried(2), micro(3)
    const viaKinds = new Set(data.vias.map((v) => v[5]));
    expect([...viaKinds].sort()).toEqual([0, 1, 2, 3]);

    // Copper pours with cutout holes
    expect(data.pours.length).toBe(1);
    expect(data.pours[0]![3].length).toBe(1);

    // Pad shapes (r, rr, c, o) & hole types (n, p, np)
    const padShapes = new Set(data.comps.flatMap((c) => c.pads.map((p) => p[6])));
    const holeTypes = new Set(data.comps.flatMap((c) => c.pads.map((p) => p[8])));
    expect(padShapes.has("r")).toBe(true);
    expect(padShapes.has("rr")).toBe(true);
    expect(padShapes.has("c")).toBe(true);
    expect(padShapes.has("o")).toBe(true);
    expect(holeTypes.has("n")).toBe(true);
    expect(holeTypes.has("p")).toBe(true);
    expect(holeTypes.has("np")).toBe(true);

    // BOM grouping: R1 & R2 grouped together (qty 2, same value/footprint/lcsc/mpn/side), DNP separated
    const rGroup = data.bom.find((b) => b.v === "10k" && b.f === "R_0603");
    expect(rGroup).toBeDefined();
    expect(rGroup!.qty).toBe(2);
    expect(rGroup!.s).toBe("top");
    expect(data.bom.some((b) => b.s === "bottom" && b.v === "100nF")).toBe(true);
    expect(data.bom.some((b) => b.dnp === 1)).toBe(true);
    expect(data.meta.parts).toBe(5);
    expect(data.meta.dnp).toBe(1);

    // Nets sorted with accurate pad/track/via counts
    const vcc = data.nets.find((n) => n.n === "VCC_3V3");
    expect(vcc).toBeDefined();
    expect(vcc!.pwr).toBe(1);
    expect(vcc!.p).toBeGreaterThanOrEqual(2);
    expect(vcc!.t).toBe(2);
    expect(vcc!.v).toBe(1);

    // DFM findings automatically run & embedded with pin coordinates
    expect(data.dfm.length).toBeGreaterThan(0);
    const bomMissing = data.dfm.find((d) => d.code === "dfm.bom_missing" && d.ref === "U1");
    expect(bomMissing).toBeDefined();
    expect(bomMissing!.x).toBe(35);
    expect(bomMissing!.y).toBe(20);
  });

  test("4-layer board auto-detects In1.Cu & In2.Cu without extra In3..In6 layers", () => {
    const board = makeRichBoard(4);
    const data = extractEmbeddedJson(generateIbomHtml(board));
    expect(data.meta.lc).toBe(4);
    expect(data.layers).toEqual(["top", "in1", "in2", "bottom"]);
  });

  test("100-part 6-layer board stays compact and well below the 4 MiB plugin stdout cap", () => {
    const comps: ComponentIr[] = [];
    const tracks: TrackSegmentIr[] = [];
    const vias: ViaIr[] = [];
    const layerPool: LayerName[] = ["top", "in1", "in2", "in3", "in4", "bottom"];

    for (let i = 0; i < 100; i++) {
      const col = i % 10;
      const row = Math.floor(i / 10);
      const cx = 8_000_000 + col * 9_000_000;
      const cy = 8_000_000 + row * 6_000_000;
      const side: LayerName = i % 5 === 0 ? "bottom" : "top";
      const val = i % 3 === 0 ? "100nF" : i % 3 === 1 ? "10k" : "1uF";
      const fp = i % 3 === 0 ? "C_0402" : "R_0603";
      const netA = `NET_${i % 25}`;
      const netB = i % 2 === 0 ? "GND" : "VCC_3V3";

      comps.push(
        makeComp({
          refdes: `${i % 3 === 0 ? "C" : "R"}${i + 1}`,
          value: val,
          footprint_name: fp,
          lcsc: `C${1000 + (i % 10)}`,
          mpn: `MPN-${val}-${fp}`,
          side,
          pos: [cx, cy],
          pads: [
            makePad({ id: "1", world_pos: [cx - 750_000, cy], net: netA }),
            makePad({ id: "2", world_pos: [cx + 750_000, cy], net: netB }),
            makePad({ id: "3", world_pos: [cx, cy + 750_000], net: netA }),
            makePad({ id: "4", world_pos: [cx, cy - 750_000], net: netB }),
          ],
        }),
      );

      for (let t = 0; t < 4; t++) {
        tracks.push({
          layer: layerPool[(i + t) % layerPool.length]!,
          a: [cx - 750_000, cy],
          b: [cx + 2_500_000, cy + t * 400_000],
          width_nm: 150_000,
          net: netA,
          origin: "auto",
          locked: false,
        });
      }

      if (i % 2 === 0) {
        vias.push({
          pos: [cx + 2_000_000, cy + 1_000_000],
          drill_nm: 250_000,
          outer_dia_nm: 500_000,
          net: netA,
          origin: "auto",
          tented_top: false,
          tented_bottom: false,
          locked: false,
          start_layer: "top",
          end_layer: "bottom",
          kind: i % 8 === 0 ? "micro" : "through",
          filled_capped: false,
        });
      }
    }

    const board: BoardIrV1 = {
      ...makeRichBoard(6),
      outline: {
        width_nm: 100_000_000,
        height_nm: 70_000_000,
        corner_radius_nm: 2_000_000,
        thickness_nm: 1_600_000,
        copper_oz: 1,
        layer_count: 6,
        stackup: "6l_std",
        dielectrics: [
          { thickness_nm: 100_000, er_x100: 405, is_core: false },
          { thickness_nm: 1_200_000, er_x100: 460, is_core: true },
          { thickness_nm: 100_000, er_x100: 405, is_core: false },
        ],
        outer: [
          [0, 0],
          [100_000_000, 0],
          [100_000_000, 70_000_000],
          [0, 70_000_000],
        ],
        cutouts: [],
        vscore_lines: [],
      },
      components: comps,
      tracks,
      vias,
      all_vias: vias,
      pours: [],
    };

    const html = generateIbomHtml(board);
    const rawBytes = Buffer.byteLength(html, "utf8");
    const rpcPayload = JSON.stringify(
      handleRpcRequest({
        jsonrpc: "2.0",
        id: 100,
        method: "export/generate",
        params: { board, format: "ibom" },
      }),
    );
    const rpcBytes = Buffer.byteLength(rpcPayload, "utf8");

    // Compact: well under 512 KiB raw HTML and well under 4 MiB JSON-RPC stdout cap
    expect(rawBytes).toBeLessThan(512 * 1024);
    expect(rpcBytes).toBeLessThan(4 * 1024 * 1024);

    const data = extractEmbeddedJson(html);
    expect(data.comps.length).toBe(100);
    expect(data.tracks.length).toBe(400);
    expect(data.vias.length).toBe(50);
    expect(data.meta.lc).toBe(6);
  });

  test("embedded client JS boots and renders cleanly on mock DOM/Canvas with zero runtime errors", () => {
    const board = makeRichBoard(6);
    const html = generateIbomHtml(board);
    const jsonMatch = html.match(/<script id="ibom-data" type="application\/json">([\s\S]*?)<\/script>/);
    expect(jsonMatch).not.toBeNull();
    const clientJs = extractClientScript(html);

    let canvasDrawCalls = 0;
    const mockCtx = {
      setTransform() {},
      fillRect() { canvasDrawCalls++; },
      beginPath() {},
      closePath() {},
      moveTo() {},
      lineTo() {},
      arc() {},
      arcTo() {},
      rect() {},
      fill() { canvasDrawCalls++; },
      stroke() { canvasDrawCalls++; },
      fillText() { canvasDrawCalls++; },
      save() {},
      restore() {},
      translate() {},
      rotate() {},
      setLineDash() {},
    };

    const listeners: Record<string, ((e: unknown) => void)[]> = {};
    const makeEl = (id: string, extra: Record<string, unknown> = {}) => {
      const attrs = new Map<string, string>();
      const classes = new Set<string>();
      const elListeners: Record<string, ((e: unknown) => void)[]> = {};
      return {
        id,
        innerHTML: "",
        textContent: "",
        value: "",
        style: {} as Record<string, string>,
        clientWidth: 800,
        clientHeight: 600,
        width: 800,
        height: 600,
        parentElement: {},
        classList: {
          add(c: string) { classes.add(c); },
          remove(c: string) { classes.delete(c); },
          toggle(c: string, force?: boolean) {
            if (force === undefined) {
              if (classes.has(c)) classes.delete(c); else classes.add(c);
            } else if (force) classes.add(c); else classes.delete(c);
          },
          contains(c: string) { return classes.has(c); },
        },
        setAttribute(k: string, v: string) { attrs.set(k, v); },
        getAttribute(k: string) { return attrs.get(k) ?? null; },
        addEventListener(ev: string, fn: (e: unknown) => void) {
          (elListeners[ev] ??= []).push(fn);
        },
        dispatch(ev: string, e: unknown = {}) {
          for (const fn of elListeners[ev] ?? []) fn.call(this, e);
        },
        querySelector() { return null; },
        getBoundingClientRect() { return { left: 0, top: 0, width: 800, height: 600 }; },
        getContext() { return mockCtx; },
        focus() {},
        select() {},
        blur() {},
        ...extra,
      };
    };

    const byId = new Map<string, ReturnType<typeof makeEl>>();
    for (const id of [
      "ibom-data", "pcb-canvas", "search-input", "search-clear", "pane-body",
      "layer-bar", "hud-tooltip", "status-coords", "status-view", "zoom-label",
      "sel-banner", "sel-banner-text", "btn-theme", "btn-zoom-in", "btn-zoom-out",
      "btn-fit", "btn-autopan", "btn-clear-sel", "btn-reset-checks",
      "prog-placed", "prog-sourced", "prog-fill-p", "prog-fill-s",
    ]) {
      byId.set(id, makeEl(id));
    }
    byId.get("ibom-data")!.textContent = jsonMatch![1]!;

    const viewBtns = ["front", "both", "back"].map((v) => {
      const b = makeEl("view-" + v);
      b.setAttribute("data-view", v);
      return b;
    });
    const tabBtns = ["bom", "nets", "dfm"].map((t) => {
      const b = makeEl("tab-" + t);
      b.setAttribute("data-tab", t);
      return b;
    });

    const docEl = makeEl("html");
    const mockDoc = {
      documentElement: docEl,
      getElementById(id: string) { return byId.get(id) ?? makeEl(id); },
      querySelectorAll(sel: string) {
        if (sel === "[data-view]") return viewBtns;
        if (sel === "[data-tab]") return tabBtns;
        return [];
      },
    };
    const storageMap = new Map<string, string>();
    const mockStorage = {
      getItem(k: string) { return storageMap.get(k) ?? null; },
      setItem(k: string, v: string) { storageMap.set(k, v); },
    };
    const mockWin = {
      devicePixelRatio: 2,
      addEventListener(ev: string, fn: (e: unknown) => void) {
        (listeners[ev] ??= []).push(fn);
      },
    };

    const fn = new Function("document", "window", "localStorage", "ResizeObserver", clientJs);
    expect(() => fn(mockDoc, mockWin, mockStorage, undefined)).not.toThrow();

    // Verify initial boot rendered Canvas, BOM table, Layer bar (including 6L inner layers), and progress bar
    expect(canvasDrawCalls).toBeGreaterThan(20);
    expect(byId.get("pane-body")!.innerHTML).toContain("R1, R2");
    expect(byId.get("pane-body")!.innerHTML).toContain("10k");
    expect(byId.get("pane-body")!.innerHTML).toContain("DNP");
    expect(byId.get("layer-bar")!.innerHTML).toContain("F.Cu");
    expect(byId.get("layer-bar")!.innerHTML).toContain("B.Cu");
    expect(byId.get("layer-bar")!.innerHTML).toContain("In1.Cu");
    expect(byId.get("layer-bar")!.innerHTML).toContain("In4.Cu");
    expect(byId.get("layer-bar")!.innerHTML).toContain("DFM");
    expect(byId.get("prog-placed")!.textContent).toBe("0 / 5 placed");

    // Flip view to Back (X-mirrored) via keyboard 'f'
    for (const h of listeners["keydown"] ?? []) h({ key: "f", target: {} });
    expect(byId.get("status-view")!.textContent).toContain("Back (X-Mirrored)");

    // Switch theme to Light
    byId.get("btn-theme")!.dispatch("click");
    expect(docEl.getAttribute("data-theme")).toBe("light");
    expect(storageMap.get("tracera_ibom_theme")).toBe("light");

    // Switch to Nets tab and verify nets rendered
    tabBtns[1]!.dispatch("click");
    expect(byId.get("pane-body")!.innerHTML).toContain("VCC_3V3");
    expect(byId.get("pane-body")!.innerHTML).toContain("SPI_CLK");

    // Switch to DFM tab and verify dfm.bom_missing rendered
    tabBtns[2]!.dispatch("click");
    expect(byId.get("pane-body")!.innerHTML).toContain("dfm.bom_missing");
  });

  test("routed slots with drill_nm == 0 render slot cutout, show Slot tooltip, and BOM/via edge cases stay sound", () => {
    const board = makeRichBoard(4);
    board.pours = [];
    // Replace J1 pads with a routed slot that has drill_nm == 0
    board.components = [
      makeComp({
        refdes: "J1",
        value: "USB-C",
        footprint_name: "USB_C_SLOT",
        mount_type: "tht",
        side: "top",
        pos: [30_000_000, 20_000_000],
        pads: [
          makePad({
            id: "S1",
            world_pos: [30_000_000, 20_000_000],
            shape: "obround",
            size: [2_200_000, 1_200_000],
            hole_type: "pth",
            drill_nm: 0,
            slot_nm: [1_400_000, 600_000],
            net: "GND",
          }),
        ],
      }),
      // Two parts whose pipe-joined fields would collide without JSON.stringify grouping key
      makeComp({ refdes: "R1", value: "a|b", footprint_name: "c", lcsc: null, mpn: null, side: "top", pos: [10_000_000, 10_000_000] }),
      makeComp({ refdes: "R2", value: "a", footprint_name: "b|c", lcsc: null, mpn: null, side: "top", pos: [15_000_000, 10_000_000] }),
    ];
    // Two identical-coord blind vias with distinct end_layer to exercise start/end layer tie-breakers
    board.vias = [
      {
        pos: [20_000_000, 15_000_000],
        drill_nm: 150_000,
        outer_dia_nm: 350_000,
        net: "GND",
        origin: "manual",
        tented_top: false,
        tented_bottom: false,
        locked: false,
        start_layer: "top",
        end_layer: "in2",
        kind: "blind",
        filled_capped: false,
      },
      {
        pos: [20_000_000, 15_000_000],
        drill_nm: 150_000,
        outer_dia_nm: 350_000,
        net: "GND",
        origin: "manual",
        tented_top: false,
        tented_bottom: false,
        locked: false,
        start_layer: "top",
        end_layer: "in1",
        kind: "blind",
        filled_capped: false,
      },
    ];
    board.all_vias = board.vias;

    const html = generateIbomHtml(board);
    const data = extractEmbeddedJson(html);

    // 1. Routed slot with drill_nm == 0 is preserved in embedded data
    const j1 = data.comps.find((c) => c.r === "J1")!;
    expect(j1.pads[0]![9]).toBe(0);
    expect(j1.pads[0]![10]).toBe(1.4);
    expect(j1.pads[0]![11]).toBe(0.6);

    // 2. Pipe characters in value/footprint do NOT collide in BOM grouping
    expect(data.bom.length).toBe(3);

    // 3. Blind vias at same coordinates are deterministically ordered by end_layer (in1 before in2)
    expect(data.vias.length).toBe(2);
    expect(data.vias[0]![7]).toBeLessThan(data.vias[1]![7]);

    // 4. Boot embedded client JS and verify slot fill is drawn with drill color AND hover tooltip shows Slot 1.40x0.60 mm
    const jsonMatch = html.match(/<script id="ibom-data" type="application\/json">([\s\S]*?)<\/script>/);
    const clientJs = extractClientScript(html);

    const fillStylesUsed: string[] = [];
    let currentFill = "";
    const mockCtx = {
      get fillStyle() { return currentFill; },
      set fillStyle(v: string) { currentFill = v; },
      setTransform() {},
      fillRect() {},
      beginPath() {},
      closePath() {},
      moveTo() {},
      lineTo() {},
      arc() {},
      arcTo() {},
      rect() {},
      fill() { fillStylesUsed.push(currentFill); },
      stroke() {},
      fillText() {},
      save() {},
      restore() {},
      translate() {},
      rotate() {},
      setLineDash() {},
    };

    const winListeners: Record<string, ((e: unknown) => void)[]> = {};
    const makeEl = (id: string) => {
      const attrs = new Map<string, string>();
      const classes = new Set<string>();
      const elListeners: Record<string, ((e: unknown) => void)[]> = {};
      return {
        id,
        innerHTML: "",
        textContent: "",
        value: "",
        style: {} as Record<string, string>,
        clientWidth: 800,
        clientHeight: 600,
        width: 800,
        height: 600,
        parentElement: {},
        classList: {
          add(c: string) { classes.add(c); },
          remove(c: string) { classes.delete(c); },
          toggle(c: string, force?: boolean) {
            if (force === undefined) {
              if (classes.has(c)) classes.delete(c); else classes.add(c);
            } else if (force) classes.add(c); else classes.delete(c);
          },
          contains(c: string) { return classes.has(c); },
        },
        setAttribute(k: string, v: string) { attrs.set(k, v); },
        getAttribute(k: string) { return attrs.get(k) ?? null; },
        addEventListener(ev: string, fn: (e: unknown) => void) {
          (elListeners[ev] ??= []).push(fn);
        },
        dispatch(ev: string, e: unknown = {}) {
          for (const fn of elListeners[ev] ?? []) fn.call(this, e);
        },
        querySelector() { return null; },
        getBoundingClientRect() { return { left: 0, top: 0, width: 800, height: 600 }; },
        getContext() { return mockCtx; },
        focus() {},
        select() {},
        blur() {},
      };
    };

    const byId = new Map<string, ReturnType<typeof makeEl>>();
    for (const id of [
      "ibom-data", "pcb-canvas", "search-input", "search-clear", "pane-body",
      "layer-bar", "hud-tooltip", "status-coords", "status-view", "zoom-label",
      "sel-banner", "sel-banner-text", "btn-theme", "btn-zoom-in", "btn-zoom-out",
      "btn-fit", "btn-autopan", "btn-clear-sel", "btn-reset-checks",
      "prog-placed", "prog-sourced", "prog-fill-p", "prog-fill-s",
    ]) {
      byId.set(id, makeEl(id));
    }
    byId.get("ibom-data")!.textContent = jsonMatch![1]!;
    const mockDoc = {
      documentElement: makeEl("html"),
      getElementById(id: string) { return byId.get(id) ?? makeEl(id); },
      querySelectorAll() { return []; },
    };
    const storageMap = new Map<string, string>();
    // Pre-seed disjoint checks: row 0 placed only, row 1 sourced only -> sourced-only bar must be > 0%
    storageMap.set(
      "tracera_ibom_v1_" + data.meta.hash,
      JSON.stringify({ p: { [data.bom[0]!.k]: 1 }, s: { [data.bom[1]!.k]: 1 } }),
    );
    const mockStorage = {
      getItem(k: string) { return storageMap.get(k) ?? null; },
      setItem(k: string, v: string) { storageMap.set(k, v); },
    };
    const mockWin = {
      devicePixelRatio: 1,
      addEventListener(ev: string, fn: (e: unknown) => void) {
        (winListeners[ev] ??= []).push(fn);
      },
    };

    const fn = new Function("document", "window", "localStorage", "ResizeObserver", clientJs);
    fn(mockDoc, mockWin, mockStorage, undefined);

    // Dark theme drill color "#070c17" must be used to fill the routed slot even when drill_nm == 0
    expect(fillStylesUsed).toContain("#070c17");

    // Hover at board center (30mm, 20mm) -> screen center (400, 300) hits J1.S1 routed slot pad
    for (const h of winListeners["mousemove"] ?? []) h({ clientX: 400, clientY: 300 });
    const hudHtml = byId.get("hud-tooltip")!.innerHTML;
    expect(hudHtml).toContain("Slot");
    expect(hudHtml).toContain("1.40x0.60 mm");

    // Progress bar counts disjoint sourced && !placed rows (1/3 = 33.3%)
    expect(byId.get("prog-fill-p")!.style.width).toBe("33.3%");
    expect(byId.get("prog-fill-s")!.style.width).toBe("33.3%");
  });

  test("DFM overlay defaults OFF until DFM tab/layer is activated, and mobile view switcher toggles Board/BOM/Nets/DFM cleanly", () => {
    const board = makeRichBoard(4);
    const html = generateIbomHtml(board);

    // Responsive mobile CSS and switcher controls exist in HTML
    expect(html).toContain("@media (max-width:900px)");
    expect(html).toContain('id="mobile-nav"');
    expect(html).toContain('data-mview="board"');
    expect(html).toContain('data-mview="bom"');
    expect(html).toContain('data-mview="nets"');
    expect(html).toContain('data-mview="dfm"');
    expect(html).toContain('id="btn-show-board"');
    expect(html).toContain("-webkit-overflow-scrolling:touch");
    expect(html).toContain("touch-action:pan-y");
    expect(html).toContain('class="sidebar side-pane"');

    const jsonMatch = html.match(/<script id="ibom-data" type="application\/json">([\s\S]*?)<\/script>/);
    expect(jsonMatch).not.toBeNull();
    const clientJs = extractClientScript(html);

    const drawnTexts: string[] = [];
    const mockCtx = {
      setTransform() {},
      fillRect() {},
      beginPath() {},
      closePath() {},
      moveTo() {},
      lineTo() {},
      arc() {},
      arcTo() {},
      rect() {},
      fill() {},
      stroke() {},
      fillText(txt: string) { drawnTexts.push(txt); },
      save() {},
      restore() {},
      translate() {},
      rotate() {},
      setLineDash() {},
    };

    const makeEl = (id: string) => {
      const attrs = new Map<string, string>();
      const classes = new Set<string>();
      const elListeners: Record<string, ((e: unknown) => void)[]> = {};
      return {
        id,
        innerHTML: "",
        textContent: "",
        value: "",
        style: {} as Record<string, string>,
        clientWidth: 390,
        clientHeight: 680,
        width: 390,
        height: 680,
        parentElement: {},
        classList: {
          add(c: string) { classes.add(c); },
          remove(c: string) { classes.delete(c); },
          toggle(c: string, force?: boolean) {
            if (force === undefined) {
              if (classes.has(c)) classes.delete(c); else classes.add(c);
            } else if (force) classes.add(c); else classes.delete(c);
          },
          contains(c: string) { return classes.has(c); },
        },
        setAttribute(k: string, v: string) { attrs.set(k, v); },
        getAttribute(k: string) { return attrs.get(k) ?? null; },
        addEventListener(ev: string, fn: (e: unknown) => void) {
          (elListeners[ev] ??= []).push(fn);
        },
        dispatch(ev: string, e: unknown = {}) {
          for (const fn of elListeners[ev] ?? []) fn.call(this, e);
        },
        querySelector() { return null; },
        getBoundingClientRect() { return { left: 0, top: 0, width: 390, height: 680 }; },
        getContext() { return mockCtx; },
        focus() {},
        select() {},
        blur() {},
      };
    };

    const byId = new Map<string, ReturnType<typeof makeEl>>();
    for (const id of [
      "app", "ibom-data", "pcb-canvas", "search-input", "search-clear", "pane-body",
      "layer-bar", "hud-tooltip", "status-coords", "status-view", "zoom-label",
      "sel-banner", "sel-banner-text", "btn-theme", "btn-zoom-in", "btn-zoom-out",
      "btn-fit", "btn-autopan", "btn-clear-sel", "btn-reset-checks", "btn-show-board",
      "prog-placed", "prog-sourced", "prog-fill-p", "prog-fill-s",
    ]) {
      byId.set(id, makeEl(id));
    }
    byId.get("app")!.setAttribute("data-mobile-view", "board");
    byId.get("ibom-data")!.textContent = jsonMatch![1]!;

    const viewBtns = ["front", "both", "back"].map((v) => {
      const b = makeEl("view-" + v);
      b.setAttribute("data-view", v);
      return b;
    });
    const tabBtns = ["bom", "nets", "dfm"].map((t) => {
      const b = makeEl("tab-" + t);
      b.setAttribute("data-tab", t);
      return b;
    });
    const mviewBtns = ["board", "bom", "nets", "dfm"].map((mv) => {
      const b = makeEl("mview-" + mv);
      b.setAttribute("data-mview", mv);
      return b;
    });

    const mockDoc = {
      documentElement: makeEl("html"),
      getElementById(id: string) { return byId.get(id) ?? makeEl(id); },
      querySelectorAll(sel: string) {
        if (sel === "[data-view]") return viewBtns;
        if (sel === "[data-tab]") return tabBtns;
        if (sel === "[data-mview]") return mviewBtns;
        return [];
      },
    };
    const storageMap = new Map<string, string>();
    const mockStorage = {
      getItem(k: string) { return storageMap.get(k) ?? null; },
      setItem(k: string, v: string) { storageMap.set(k, v); },
    };
    const mockWin = {
      innerWidth: 390,
      devicePixelRatio: 2,
      addEventListener() {},
    };

    const fn = new Function("document", "window", "localStorage", "ResizeObserver", clientJs);
    expect(() => fn(mockDoc, mockWin, mockStorage, undefined)).not.toThrow();

    // 1. DFM markers MUST default OFF (no "!" diamonds drawn, layer button is NOT `.on`)
    expect(drawnTexts).not.toContain("!");
    expect(byId.get("layer-bar")!.innerHTML).toContain('class="layer-btn" data-layer-toggle="dfm"');
    expect(byId.get("layer-bar")!.innerHTML).not.toContain('class="layer-btn on" data-layer-toggle="dfm"');

    // 2. Mobile starts in "board" view; switching to "bom" updates data-mobile-view and renders BOM
    expect(byId.get("app")!.getAttribute("data-mobile-view")).toBe("board");
    mviewBtns[1]!.dispatch("click"); // BOM
    expect(byId.get("app")!.getAttribute("data-mobile-view")).toBe("bom");
    expect(mviewBtns[1]!.classList.contains("active")).toBe(true);
    expect(byId.get("pane-body")!.innerHTML).toContain("R1, R2");

    // 3. Clicking a BOM row on mobile with Auto-Pan ON switches back to Board view
    byId.get("pane-body")!.dispatch("click", {
      target: {
        closest(sel: string) {
          if (sel === "tr[data-bom-idx]") {
            return { getAttribute: (k: string) => (k === "data-bom-idx" ? "0" : null) };
          }
          return null;
        },
      },
    });
    expect(byId.get("app")!.getAttribute("data-mobile-view")).toBe("board");
    expect(byId.get("btn-show-board")!.classList.contains("vis")).toBe(true);

    // 4. Switching to mobile "nets" renders Nets; disabling Auto-Pan keeps list open until "Show on Board" is tapped
    mviewBtns[2]!.dispatch("click"); // Nets
    expect(byId.get("app")!.getAttribute("data-mobile-view")).toBe("nets");
    expect(byId.get("pane-body")!.innerHTML).toContain("VCC_3V3");

    byId.get("btn-autopan")!.dispatch("click"); // Auto-Pan OFF
    byId.get("pane-body")!.dispatch("click", {
      target: {
        closest(sel: string) {
          if (sel === "[data-net-idx]") {
            return { getAttribute: (k: string) => (k === "data-net-idx" ? "0" : null) };
          }
          return null;
        },
      },
    });
    expect(byId.get("app")!.getAttribute("data-mobile-view")).toBe("nets");
    byId.get("btn-show-board")!.dispatch("click");
    expect(byId.get("app")!.getAttribute("data-mobile-view")).toBe("board");

    // 5. Clicking mobile "dfm" tab automatically enables DFM markers on the canvas!
    mviewBtns[3]!.dispatch("click"); // DFM
    expect(byId.get("app")!.getAttribute("data-mobile-view")).toBe("dfm");
    expect(byId.get("pane-body")!.innerHTML).toContain("dfm.bom_missing");
    expect(byId.get("layer-bar")!.innerHTML).toContain('class="layer-btn on" data-layer-toggle="dfm"');
    drawnTexts.length = 0;
    mviewBtns[0]!.dispatch("click"); // Back to Board -> DFM "!" pins now drawn
    expect(drawnTexts).toContain("!");
  });
});
