import { describe, expect, test } from "bun:test";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { applyBgaFanout } from "../src/bga_fanout.ts";
import { applyBusMatch, computeNetLengthStats } from "../src/bus_match.ts";
import { distPt, fmtMm, NM_PER_MM, pointInPolygon, pointToRectDist, pointToSegmentDist } from "../src/geom.ts";
import { assertSafeTrcDelta, handleRequest } from "../src/index.ts";
import { applyRfViaFence } from "../src/rf_fence.ts";
import { applyFreeroutingImport, exportSpecctraDsn, generateSpecctraDsnText } from "../src/specctra.ts";
import type {
  BoardIrV1,
  ComponentIr,
  DesignRulesIr,
  DielectricLayerIr,
  LayerName,
  PadIr,
  PtNm,
} from "../src/types.ts";

const PLUGIN_ROOT = join(import.meta.dir, "..");

function makeRules(preset: "2l" | "4l" | "6l"): DesignRulesIr {
  if (preset === "6l") {
    return {
      name: "jlcpcb_6l",
      min_trace_nm: 90_000,
      min_clearance_nm: 90_000,
      min_via_drill_nm: 150_000,
      min_via_od_nm: 350_000,
      min_via_annular_nm: 100_000,
      min_tht_annular_nm: 130_000,
      min_pth_to_copper_nm: 200_000,
      min_npth_to_copper_nm: 300_000,
      min_drill_to_drill_diff_nm: 300_000,
      min_drill_to_drill_same_nm: 250_000,
      min_copper_to_edge_nm: 300_000,
      min_mask_bridge_nm: 100_000,
      warn_mask_bridge_nm: 150_000,
      mask_expansion_nm: 50_000,
      min_pour_width_nm: 200_000,
      min_slot_width_nm: 600_000,
      min_cutout_width_nm: 1_000_000,
      min_silk_width_nm: 150_000,
      min_silk_height_nm: 1_000_000,
      min_silk_to_mask_nm: 150_000,
      min_microvia_drill_nm: 100_000,
      min_microvia_od_nm: 200_000,
      min_microvia_annular_nm: 50_000,
      min_microvia_drill_to_drill_nm: 200_000,
      max_microvia_aspect_pct: 100,
      allow_stacked_microvias: false,
    };
  }
  if (preset === "4l") {
    return {
      name: "jlcpcb_4l",
      min_trace_nm: 90_000,
      min_clearance_nm: 100_000,
      min_via_drill_nm: 200_000,
      min_via_od_nm: 450_000,
      min_via_annular_nm: 100_000,
      min_tht_annular_nm: 130_000,
      min_pth_to_copper_nm: 200_000,
      min_npth_to_copper_nm: 300_000,
      min_drill_to_drill_diff_nm: 450_000,
      min_drill_to_drill_same_nm: 250_000,
      min_copper_to_edge_nm: 300_000,
      min_mask_bridge_nm: 100_000,
      warn_mask_bridge_nm: 150_000,
      mask_expansion_nm: 50_000,
      min_pour_width_nm: 200_000,
      min_slot_width_nm: 600_000,
      min_cutout_width_nm: 1_000_000,
      min_silk_width_nm: 150_000,
      min_silk_height_nm: 1_000_000,
      min_silk_to_mask_nm: 150_000,
      min_microvia_drill_nm: 100_000,
      min_microvia_od_nm: 250_000,
      min_microvia_annular_nm: 75_000,
      min_microvia_drill_to_drill_nm: 200_000,
      max_microvia_aspect_pct: 100,
      allow_stacked_microvias: false,
    };
  }
  return {
    name: "jlcpcb_2l",
    min_trace_nm: 150_000,
    min_clearance_nm: 150_000,
    min_via_drill_nm: 300_000,
    min_via_od_nm: 600_000,
    min_via_annular_nm: 130_000,
    min_tht_annular_nm: 150_000,
    min_pth_to_copper_nm: 250_000,
    min_npth_to_copper_nm: 300_000,
    min_drill_to_drill_diff_nm: 500_000,
    min_drill_to_drill_same_nm: 300_000,
    min_copper_to_edge_nm: 300_000,
    min_mask_bridge_nm: 100_000,
    warn_mask_bridge_nm: 150_000,
    mask_expansion_nm: 50_000,
    min_pour_width_nm: 200_000,
    min_slot_width_nm: 600_000,
    min_cutout_width_nm: 1_000_000,
    min_silk_width_nm: 150_000,
    min_silk_height_nm: 1_000_000,
    min_silk_to_mask_nm: 150_000,
    min_microvia_drill_nm: 100_000,
    min_microvia_od_nm: 250_000,
    min_microvia_annular_nm: 75_000,
    min_microvia_drill_to_drill_nm: 200_000,
    max_microvia_aspect_pct: 100,
    allow_stacked_microvias: false,
  };
}

function makeDielectrics(stackup: "2l" | "4l_7628" | "6l_3313" | "6l_2116"): DielectricLayerIr[] {
  if (stackup === "6l_3313") {
    return [
      { thickness_nm: 99_400, er_x100: 405, is_core: false },
      { thickness_nm: 550_000, er_x100: 460, is_core: true },
      { thickness_nm: 165_000, er_x100: 405, is_core: false },
      { thickness_nm: 550_000, er_x100: 460, is_core: true },
      { thickness_nm: 99_400, er_x100: 405, is_core: false },
    ];
  }
  if (stackup === "6l_2116") {
    return [
      { thickness_nm: 116_000, er_x100: 416, is_core: false },
      { thickness_nm: 500_000, er_x100: 460, is_core: true },
      { thickness_nm: 232_000, er_x100: 416, is_core: false },
      { thickness_nm: 500_000, er_x100: 460, is_core: true },
      { thickness_nm: 116_000, er_x100: 416, is_core: false },
    ];
  }
  if (stackup === "4l_7628") {
    return [
      { thickness_nm: 210_400, er_x100: 460, is_core: false },
      { thickness_nm: 1_065_000, er_x100: 460, is_core: true },
      { thickness_nm: 210_400, er_x100: 460, is_core: false },
    ];
  }
  return [{ thickness_nm: 1_530_000, er_x100: 450, is_core: true }];
}

function makeBaseBoard(
  wMm: number,
  hMm: number,
  layerCount: 2 | 4 | 6,
  stackup: "2l" | "4l_7628" | "6l_3313" | "6l_2116",
): BoardIrV1 {
  const w = wMm * NM_PER_MM;
  const h = hMm * NM_PER_MM;
  const preset = layerCount === 6 ? "6l" : layerCount === 4 ? "4l" : "2l";
  return {
    ir_version: 1,
    outline: {
      width_nm: w,
      height_nm: h,
      corner_radius_nm: 0,
      thickness_nm: 1_600_000,
      copper_oz: 1,
      layer_count: layerCount,
      stackup,
      dielectrics: makeDielectrics(stackup),
      outer: [
        [0, 0],
        [w, 0],
        [w, h],
        [0, h],
      ],
      cutouts: [],
      vscore_lines: [],
    },
    rules: makeRules(preset),
    components: [],
    nets: [],
    diff_pairs: [],
    plane_intents: [],
    tracks: [],
    vias: [],
    all_vias: [],
    keepouts: [],
  };
}

function makeBgaComponent(
  refdes: string,
  cxMm: number,
  cyMm: number,
  rows: number,
  cols: number,
  pitchMm: number,
  padDiaMm: number,
  side: LayerName = "top",
): { comp: ComponentIr; nets: BoardIrV1["nets"] } {
  const rowLetters = "ABCDEFGHJKLMNPRTUVWY";
  const pitchNm = Math.round(pitchMm * NM_PER_MM);
  const padDiaNm = Math.round(padDiaMm * NM_PER_MM);
  const cx = Math.round(cxMm * NM_PER_MM);
  const cy = Math.round(cyMm * NM_PER_MM);
  const halfW = ((cols - 1) * pitchNm) / 2;
  const halfH = ((rows - 1) * pitchNm) / 2;

  const pads: PadIr[] = [];
  const nets: BoardIrV1["nets"] = [];

  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const id = `${rowLetters[r]}${c + 1}`;
      const lx = Math.round(-halfW + c * pitchNm);
      const ly = Math.round(halfH - r * pitchNm); // JEDEC Y-up: A at +halfH
      const netName = `SIG_${id}`;
      pads.push({
        id,
        pos: [lx, ly],
        world_pos: [cx + lx, cy + ly],
        size: [padDiaNm, padDiaNm],
        rot_mdeg: 0,
        world_rot_mdeg: 0,
        shape: "circle",
        radius_nm: 0,
        hole_type: "none",
        drill_nm: 0,
        slot_nm: null,
        mask_expansion_nm: -50_000,
        paste_apertures: [],
        pin_type: "bidir",
        thermal_relief: true,
        fine_pitch: pitchMm <= 0.65,
        net: netName,
      });
      nets.push({
        name: netName,
        power_source: false,
        pads: [{ refdes, pad_id: id }],
        class: {
          width_nm: null,
          clearance_nm: null,
          via_drill_nm: null,
          via_od_nm: null,
          priority: 0,
          voltage_coated_warn_v: null,
          voltage_mv: null,
          current_ma: null,
        },
      });
    }
  }

  const bodyHalfX = Math.round(halfW + pitchNm);
  const bodyHalfY = Math.round(halfH + pitchNm);
  const comp: ComponentIr = {
    refdes,
    footprint_name: `BGA_${rows}x${cols}_P${pitchMm}mm`,
    value: "BGA_TEST",
    lcsc: null,
    mpn: null,
    voltage_rating_mv: null,
    power_rating_mw: null,
    sch_group: null,
    mount_type: "smd",
    dnp: false,
    side,
    pos: [cx, cy],
    rot_mdeg: 0,
    locked: false,
    allow_edge_overhang: false,
    edge_datum_local: [0, 0],
    cpl_rot_offset_mdeg: 0,
    cpl_xy_offset_nm: [0, 0],
    height_nm: 1_200_000,
    courtyard: [-bodyHalfX - 250_000, -bodyHalfY - 250_000, bodyHalfX + 250_000, bodyHalfY + 250_000],
    body: [-bodyHalfX, -bodyHalfY, bodyHalfX, bodyHalfY],
    pads,
    pin_aliases: {},
    nc_pads: [],
    silk: [],
    thermal_vias: [],
  };

  return { comp, nets };
}

function parseEmittedVias(trcDelta: string): { x: number; y: number; net: string; line: string }[] {
  const vias: { x: number; y: number; net: string; line: string }[] = [];
  for (const raw of trcDelta.split("\n")) {
    const line = raw.trim();
    if (!line.startsWith("via(")) continue;
    const m = /^via\((-?\d+(?:\.\d+)?),\s*(-?\d+(?:\.\d+)?),\s*net="([^"]+)"/.exec(line);
    if (m) {
      vias.push({
        x: Math.round(Number(m[1]) * NM_PER_MM),
        y: Math.round(Number(m[2]) * NM_PER_MM),
        net: m[3]!,
        line,
      });
    }
  }
  return vias;
}

function parseEmittedRoutes(trcDelta: string): { net: string; layer: string; widthMm: number; pts: PtNm[]; line: string }[] {
  const routes: { net: string; layer: string; widthMm: number; pts: PtNm[]; line: string }[] = [];
  for (const raw of trcDelta.split("\n")) {
    const line = raw.trim();
    if (!line.startsWith("route(")) continue;
    const m = /^route\("([^"]+)",\s*layer="([^"]+)",\s*width=(\d+(?:\.\d+)?),\s*pts=\[(.+?)\]/.exec(line);
    if (!m) continue;
    const pts: PtNm[] = [];
    const ptRe = /\((-?\d+(?:\.\d+)?),\s*(-?\d+(?:\.\d+)?)\)/g;
    let pm: RegExpExecArray | null;
    while ((pm = ptRe.exec(m[4]!)) !== null) {
      pts.push([
        Math.round(Number(pm[1]) * NM_PER_MM),
        Math.round(Number(pm[2]) * NM_PER_MM),
      ]);
    }
    routes.push({
      net: m[1]!,
      layer: m[2]!,
      widthMm: Number(m[3]),
      pts,
      line,
    });
  }
  return routes;
}

// ---------------------------------------------------------------------------
// 1. Manifest & Protocol Guardrails
// ---------------------------------------------------------------------------

describe("tracera-plugin.json manifest", () => {
  test("matches v2.1 schema_version 1 requirements", () => {
    const raw = readFileSync(join(PLUGIN_ROOT, "tracera-plugin.json"), "utf8");
    const m = JSON.parse(raw);
    expect(m.schema_version).toBe(1);
    expect(m.name).toBe("advanced");
    expect(m.version).toBe("1.0.0");
    expect(m.protocol).toBe("jsonrpc-2.0-stdio");
    expect(m.command).toEqual(["bun", "run", "src/index.ts"]);
    expect(m.capabilities).toEqual(["transform", "export"]);
    expect(m.transform_ops).toEqual([
      "bga_fanout",
      "rf_via_fence",
      "bus_match",
      "freerouting_import",
    ]);
    expect(m.export_formats).toEqual(["specctra-dsn"]);
    expect(m.timeout_ms).toBe(10000);
    expect(m.permissions).toEqual({ network: false, offline_cache: true });
  });
});

// ---------------------------------------------------------------------------
// 2. Automatic BGA Fanout (`bga_fanout`)
// ---------------------------------------------------------------------------

describe("bga_fanout transform", () => {
  test("0.8 mm pitch 4x4 BGA on 4L uses ring-0 outward escapes + 45-deg quadrant dogbone vias", () => {
    const board = makeBaseBoard(40, 40, 4, "4l_7628");
    const { comp, nets } = makeBgaComponent("U1", 20, 20, 4, 4, 0.8, 0.4);
    board.components.push(comp);
    board.nets.push(...nets);

    const res = applyBgaFanout(board, { ref: "U1" });
    assertSafeTrcDelta(res.trc_delta);

    const routes = parseEmittedRoutes(res.trc_delta);
    const vias = parseEmittedVias(res.trc_delta);

    // 16 pads total: 12 on ring 0 (outward route), 4 on ring 1 (dogbone route + through via)
    expect(routes.length).toBe(16);
    expect(vias.length).toBe(4);
    expect(res.notes[0]).toContain("mode=dogbone");

    // Verify all 4 inner pads fanned out symmetrically into the 4 quadrants at 45 deg
    const innerPadIds = new Set(["B2", "B3", "C2", "C3"]);
    const quadrants = new Set<string>();
    for (const v of vias) {
      expect(v.line).toContain('kind="through"');
      expect(v.line).toContain('span=("top", "bottom")');
      const padId = v.net.replace("SIG_", "");
      expect(innerPadIds.has(padId)).toBe(true);
      const pad = comp.pads.find((p) => p.id === padId)!;
      const dx = v.x - pad.world_pos[0];
      const dy = v.y - pad.world_pos[1];
      expect(Math.abs(dx)).toBe(400_000);
      expect(Math.abs(dy)).toBe(400_000);
      quadrants.add(`${Math.sign(dx)},${Math.sign(dy)}`);
    }
    expect(quadrants.size).toBe(4);
  });

  test("0.65 mm pitch 4x4 BGA on 6L auto-selects POFV via-in-pad (filled_capped=true, 0.20/0.40 on 1.6mm)", () => {
    const board = makeBaseBoard(40, 40, 6, "6l_3313");
    const { comp, nets } = makeBgaComponent("U1", 20, 20, 4, 4, 0.65, 0.32);
    board.components.push(comp);
    board.nets.push(...nets);

    const res = applyBgaFanout(board, { ref: "U1" });
    assertSafeTrcDelta(res.trc_delta);

    const routes = parseEmittedRoutes(res.trc_delta);
    const vias = parseEmittedVias(res.trc_delta);
    expect(res.notes[0]).toContain("mode=vip");
    expect(routes.length).toBe(12); // ring 0 only
    expect(vias.length).toBe(4); // inner ring POFV via-in-pad

    for (const v of vias) {
      expect(v.line).toContain("drill=0.2");
      expect(v.line).toContain("od=0.4");
      expect(v.line).toContain("filled_capped=true");
      const padId = v.net.replace("SIG_", "");
      const pad = comp.pads.find((p) => p.id === padId)!;
      expect(v.x).toBe(pad.world_pos[0]);
      expect(v.y).toBe(pad.world_pos[1]);
    }
  });

  test("R5-B P1-5: 1.6mm 6L jlcpcb_6l dogbone and vip through-vias obey <= 10:1 drill aspect and >= min_via_annular_nm (and <= 1.2mm allows 0.15/0.35)", () => {
    // 1. dogbone on 1.6 mm 6L board (0.8 mm pitch -> auto dogbone)
    const boardDogbone = makeBaseBoard(40, 40, 6, "6l_3313");
    const bgaDog = makeBgaComponent("U1", 20, 20, 4, 4, 0.8, 0.4);
    boardDogbone.components.push(bgaDog.comp);
    boardDogbone.nets.push(...bgaDog.nets);

    const resDog = applyBgaFanout(boardDogbone, { ref: "U1", mode: "dogbone" });
    assertSafeTrcDelta(resDog.trc_delta);
    const viasDog = parseEmittedVias(resDog.trc_delta);
    expect(viasDog.length).toBe(4);
    for (const v of viasDog) {
      const mDrill = /drill=([0-9.]+)/.exec(v.line);
      const mOd = /od=([0-9.]+)/.exec(v.line);
      expect(mDrill).not.toBeNull();
      expect(mOd).not.toBeNull();
      const drillNm = Math.round(Number(mDrill![1]) * NM_PER_MM);
      const odNm = Math.round(Number(mOd![1]) * NM_PER_MM);
      expect(drillNm).toBe(200_000);
      expect(odNm).toBe(400_000);
      expect(boardDogbone.outline!.thickness_nm / drillNm).toBeLessThanOrEqual(10);
      expect((odNm - drillNm) / 2).toBeGreaterThanOrEqual(boardDogbone.rules.min_via_annular_nm);
      expect(odNm).toBeGreaterThanOrEqual(boardDogbone.rules.min_via_od_nm);
    }

    // 2. vip on 1.6 mm 6L board (0.65 mm pitch -> vip)
    const boardVip = makeBaseBoard(40, 40, 6, "6l_3313");
    const bgaVip = makeBgaComponent("U2", 20, 20, 4, 4, 0.65, 0.32);
    boardVip.components.push(bgaVip.comp);
    boardVip.nets.push(...bgaVip.nets);

    const resVip = applyBgaFanout(boardVip, { ref: "U2", mode: "vip" });
    assertSafeTrcDelta(resVip.trc_delta);
    const viasVip = parseEmittedVias(resVip.trc_delta);
    expect(viasVip.length).toBe(4);
    for (const v of viasVip) {
      const drillNm = Math.round(Number(/drill=([0-9.]+)/.exec(v.line)![1]) * NM_PER_MM);
      const odNm = Math.round(Number(/od=([0-9.]+)/.exec(v.line)![1]) * NM_PER_MM);
      expect(drillNm).toBe(200_000);
      expect(odNm).toBe(400_000);
      expect(boardVip.outline!.thickness_nm / drillNm).toBeLessThanOrEqual(10);
      expect((odNm - drillNm) / 2).toBeGreaterThanOrEqual(boardVip.rules.min_via_annular_nm);
      expect(odNm).toBeGreaterThanOrEqual(boardVip.rules.min_via_od_nm);
    }

    // 3. Thin 1.2 mm 6L board: 1.2 / 0.15 = 8:1 <= 10:1 -> drill stays 0.15 mm, od=0.35 mm (0.10 mm annular)
    const boardThin = makeBaseBoard(40, 40, 6, "6l_3313");
    boardThin.outline!.thickness_nm = 1_200_000;
    const bgaThin = makeBgaComponent("U3", 20, 20, 4, 4, 0.65, 0.32);
    boardThin.components.push(bgaThin.comp);
    boardThin.nets.push(...bgaThin.nets);

    const resThin = applyBgaFanout(boardThin, { ref: "U3", mode: "vip" });
    assertSafeTrcDelta(resThin.trc_delta);
    const viasThin = parseEmittedVias(resThin.trc_delta);
    expect(viasThin.length).toBe(4);
    for (const v of viasThin) {
      const drillNm = Math.round(Number(/drill=([0-9.]+)/.exec(v.line)![1]) * NM_PER_MM);
      const odNm = Math.round(Number(/od=([0-9.]+)/.exec(v.line)![1]) * NM_PER_MM);
      expect(drillNm).toBe(150_000);
      expect(odNm).toBe(350_000);
      expect(boardThin.outline!.thickness_nm / drillNm).toBeLessThanOrEqual(10);
      expect((odNm - drillNm) / 2).toBeGreaterThanOrEqual(boardThin.rules.min_via_annular_nm);
    }
  });

  test("0.40 mm pitch 4x4 BGA on 6L auto-selects laser microvia sized to outline.dielectrics[0] aspect ratio", () => {
    // 6l_3313: dielectric[0] = 99.4 um, max_microvia_aspect_pct = 100 -> drill=0.10mm, od=0.20mm
    const board3313 = makeBaseBoard(40, 40, 6, "6l_3313");
    const bga1 = makeBgaComponent("U1", 20, 20, 4, 4, 0.4, 0.25);
    board3313.components.push(bga1.comp);
    board3313.nets.push(...bga1.nets);

    const res1 = applyBgaFanout(board3313, { ref: "U1" });
    assertSafeTrcDelta(res1.trc_delta);
    const vias1 = parseEmittedVias(res1.trc_delta);
    expect(res1.notes[0]).toContain("mode=microvia");
    expect(vias1.length).toBe(4);
    for (const v of vias1) {
      expect(v.line).toContain('kind="micro"');
      expect(v.line).toContain('span=("top", "in1")');
      expect(v.line).toContain("drill=0.1");
      expect(v.line).toContain("od=0.2");
    }

    // 6l_2116: dielectric[0] = 116 um, max_microvia_aspect_pct = 100 -> drill must scale up to >= 0.12mm!
    const board2116 = makeBaseBoard(40, 40, 6, "6l_2116");
    const bga2 = makeBgaComponent("U1", 20, 20, 4, 4, 0.4, 0.25);
    board2116.components.push(bga2.comp);
    board2116.nets.push(...bga2.nets);

    const res2 = applyBgaFanout(board2116, { ref: "U1" });
    assertSafeTrcDelta(res2.trc_delta);
    const vias2 = parseEmittedVias(res2.trc_delta);
    expect(vias2.length).toBe(4);
    for (const v of vias2) {
      expect(v.line).toContain('kind="micro"');
      expect(v.line).toContain('span=("top", "in1")');
      expect(v.line).toContain("drill=0.12");
      expect(v.line).toContain("od=0.22");
    }
  });

  test("respects keepout obstacles during BGA fanout", () => {
    const board = makeBaseBoard(40, 40, 4, "4l_7628");
    const { comp, nets } = makeBgaComponent("U1", 20, 20, 4, 4, 0.8, 0.4);
    board.components.push(comp);
    board.nets.push(...nets);
    // Block top side of BGA with a large top-layer copper keepout
    board.keepouts!.push({
      label: "ANT_KO",
      shape: { kind: "rect", rect: [15_000_000, 21_400_000, 25_000_000, 28_000_000] },
      layers: "top",
      layer_mask: 1, // top
      block_copper: true,
      block_vias: true,
      block_components: false,
    });

    const res = applyBgaFanout(board, { ref: "U1" });
    assertSafeTrcDelta(res.trc_delta);
    const routes = parseEmittedRoutes(res.trc_delta);
    for (const r of routes) {
      const endPt = r.pts[r.pts.length - 1]!;
      // No emitted route endpoint may intrude into the keepout rectangle
      expect(pointToRectDist(endPt, [15_000_000, 21_400_000, 25_000_000, 28_000_000])).toBeGreaterThanOrEqual(
        45_000,
      );
    }
    expect(res.notes.some((n) => n.includes("Blocked"))).toBe(true);
  });

  test("6x6 (3-ring) and 5x5 (odd-grid) 0.8 mm BGAs fan out cleanly with zero via collisions", () => {
    const board6 = makeBaseBoard(50, 50, 4, "4l_7628");
    const bga6 = makeBgaComponent("U1", 25, 25, 6, 6, 0.8, 0.4);
    board6.components.push(bga6.comp);
    board6.nets.push(...bga6.nets);

    const res6 = applyBgaFanout(board6, { ref: "U1" });
    assertSafeTrcDelta(res6.trc_delta);
    const routes6 = parseEmittedRoutes(res6.trc_delta);
    const vias6 = parseEmittedVias(res6.trc_delta);
    // 36 pads: 20 ring-0 escapes + 16 inner (ring 1 + ring 2) dogbone routes & vias
    expect(routes6.length).toBe(36);
    expect(vias6.length).toBe(16);
    for (let i = 0; i < vias6.length; i++) {
      for (let j = i + 1; j < vias6.length; j++) {
        expect(distPt([vias6[i]!.x, vias6[i]!.y], [vias6[j]!.x, vias6[j]!.y])).toBeGreaterThanOrEqual(
          750_000,
        );
      }
    }

    const board5 = makeBaseBoard(50, 50, 4, "4l_7628");
    const bga5 = makeBgaComponent("U2", 25, 25, 5, 5, 0.8, 0.4);
    board5.components.push(bga5.comp);
    board5.nets.push(...bga5.nets);

    const res5 = applyBgaFanout(board5, { ref: "U2" });
    assertSafeTrcDelta(res5.trc_delta);
    const vias5 = parseEmittedVias(res5.trc_delta);
    // 25 pads: 16 ring-0 escapes + 9 inner dogbone vias
    expect(vias5.length).toBe(9);
    for (let i = 0; i < vias5.length; i++) {
      for (let j = i + 1; j < vias5.length; j++) {
        expect(distPt([vias5[i]!.x, vias5[i]!.y], [vias5[j]!.x, vias5[j]!.y])).toBeGreaterThanOrEqual(
          750_000,
        );
      }
    }
  });
});

// ---------------------------------------------------------------------------
// 3. RF Coplanar Waveguide Ground-Via Fence (`rf_via_fence`)
// ---------------------------------------------------------------------------

describe("rf_via_fence transform", () => {
  test("places symmetric GND via fence at w/2 + offset every spacing_mm and filters all obstacles", () => {
    const board = makeBaseBoard(50, 30, 4, "4l_7628");
    // Straight horizontal 50-ohm RF trace from x=5mm to x=45mm at y=15mm, w=0.30mm
    board.tracks.push({
      layer: "top",
      a: [5_000_000, 15_000_000],
      b: [45_000_000, 15_000_000],
      width_nm: 300_000,
      net: "RF_50",
      origin: "manual",
      locked: true,
    });

    // Obstacles along the fence corridor:
    // 1. Cutout on +Y side around x=12..16mm
    const cutout: PtNm[] = [
      [12_000_000, 15_500_000],
      [16_000_000, 15_500_000],
      [16_000_000, 18_000_000],
      [12_000_000, 18_000_000],
    ];
    board.outline!.cutouts.push(cutout);

    // 2. Keepout on -Y side around x=20..24mm
    const koRect: [number, number, number, number] = [20_000_000, 12_000_000, 24_000_000, 14_500_000];
    board.keepouts!.push({
      label: "RF_KO",
      shape: { kind: "rect", rect: koRect },
      layers: "both",
      layer_mask: 0b1111,
      block_copper: true,
      block_vias: true,
      block_components: false,
    });

    // 3. Foreign track crossing on -Y side at x=30mm
    const foreignTrackA: PtNm = [30_000_000, 10_000_000];
    const foreignTrackB: PtNm = [30_000_000, 14_200_000];
    board.tracks.push({
      layer: "top",
      a: foreignTrackA,
      b: foreignTrackB,
      width_nm: 200_000,
      net: "CTRL_SIG",
      origin: "manual",
      locked: false,
    });

    // 4. Existing GND via on +Y side at (36.5mm, 15.95mm)
    const existingViaPos: PtNm = [36_500_000, 15_950_000];
    board.vias.push({
      pos: existingViaPos,
      drill_nm: 200_000,
      outer_dia_nm: 450_000,
      net: "GND",
      origin: "manual",
      tented_top: true,
      tented_bottom: true,
      locked: true,
      start_layer: "top",
      end_layer: "bottom",
      kind: "through",
      filled_capped: false,
    });
    board.all_vias = [...board.vias];

    const res = applyRfViaFence(board, {
      net: "RF_50",
      gnd: "GND",
      spacing_mm: 1.5,
      offset_mm: 0.8,
      both_sides: true,
    });
    assertSafeTrcDelta(res.trc_delta);

    const vias = parseEmittedVias(res.trc_delta);
    expect(vias.length).toBeGreaterThan(30);

    // Expected perpendicular distance = w/2 + offset = 0.15 + 0.8 = 0.95 mm
    const topSide = vias.filter((v) => v.y > 15_000_000);
    const botSide = vias.filter((v) => v.y < 15_000_000);
    expect(topSide.length).toBeGreaterThan(15);
    expect(botSide.length).toBeGreaterThan(15);

    for (const v of vias) {
      expect(v.net).toBe("GND");
      expect(Math.abs(v.y - 15_000_000)).toBe(950_000);
      // Zero obstacle violations!
      expect(pointInPolygon([v.x, v.y], cutout)).toBe(false);
      expect(pointToRectDist([v.x, v.y], koRect)).toBeGreaterThanOrEqual(225_000);
      expect(pointToSegmentDist([v.x, v.y], foreignTrackA, foreignTrackB)).toBeGreaterThanOrEqual(
        225_000 + 100_000 + 100_000,
      );
      expect(distPt([v.x, v.y], existingViaPos)).toBeGreaterThanOrEqual(450_000);
    }

    // Verify no newly placed same-side vias crowd each other
    for (let i = 0; i < topSide.length; i++) {
      for (let j = i + 1; j < topSide.length; j++) {
        expect(distPt([topSide[i]!.x, topSide[i]!.y], [topSide[j]!.x, topSide[j]!.y])).toBeGreaterThanOrEqual(
          1_200_000,
        );
      }
    }
  });

  test("supports single-sided fence and custom blind via span", () => {
    const board = makeBaseBoard(30, 20, 4, "4l_7628");
    board.tracks.push({
      layer: "top",
      a: [5_000_000, 10_000_000],
      b: [25_000_000, 10_000_000],
      width_nm: 300_000,
      net: "RF_50",
      origin: "manual",
      locked: true,
    });

    const res = applyRfViaFence(board, {
      net: "RF_50",
      both_sides: false,
      span: ["top", "in1"],
    });
    assertSafeTrcDelta(res.trc_delta);
    const vias = parseEmittedVias(res.trc_delta);
    expect(vias.length).toBeGreaterThan(10);
    for (const v of vias) {
      expect(v.y).toBe(10_950_000);
      expect(v.line).toContain('span=("top", "in1")');
      expect(v.line).toContain('kind="blind"');
    }
  });

  test("handles 45-degree diagonal RF trace and avoids foreign component pads", () => {
    const board = makeBaseBoard(40, 40, 4, "4l_7628");
    board.tracks.push({
      layer: "top",
      a: [10_000_000, 10_000_000],
      b: [25_000_000, 25_000_000],
      width_nm: 300_000,
      net: "RF_50",
      origin: "manual",
      locked: true,
    });
    // Foreign pad sitting right on the +normal side of midpoint (17.5, 17.5)
    const blockerPadPos: PtNm = [16_800_000, 18_200_000];
    board.components.push({
      refdes: "R1",
      footprint_name: "R_0603",
      value: "50R",
      lcsc: null,
      mpn: null,
      voltage_rating_mv: null,
      power_rating_mw: null,
      sch_group: null,
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: blockerPadPos,
      rot_mdeg: 0,
      locked: false,
      allow_edge_overhang: false,
      edge_datum_local: [0, 0],
      cpl_rot_offset_mdeg: 0,
      cpl_xy_offset_nm: [0, 0],
      height_nm: 500_000,
      courtyard: [-1_000_000, -500_000, 1_000_000, 500_000],
      body: [-800_000, -400_000, 800_000, 400_000],
      pads: [
        {
          id: "1",
          pos: [0, 0],
          world_pos: blockerPadPos,
          size: [1_000_000, 1_000_000],
          rot_mdeg: 0,
          world_rot_mdeg: 0,
          shape: "rect",
          radius_nm: 0,
          hole_type: "none",
          drill_nm: 0,
          slot_nm: null,
          mask_expansion_nm: 50_000,
          paste_apertures: [],
          pin_type: "passive",
          thermal_relief: true,
          fine_pitch: false,
          net: "OTHER_NET",
        },
      ],
      pin_aliases: {},
      nc_pads: [],
      silk: [],
      thermal_vias: [],
    });

    const res = applyRfViaFence(board, { net: "RF_50", spacing_mm: 1.5, offset_mm: 0.8 });
    assertSafeTrcDelta(res.trc_delta);
    const vias = parseEmittedVias(res.trc_delta);
    expect(vias.length).toBeGreaterThan(20);
    for (const v of vias) {
      // Exact perpendicular distance to 45-deg RF line = 0.95mm (±2 um rounding)
      const dRf = pointToSegmentDist([v.x, v.y], [10_000_000, 10_000_000], [25_000_000, 25_000_000]);
      expect(Math.abs(dRf - 950_000)).toBeLessThanOrEqual(2_000);
      // Clear of foreign pad R1.1 (half-size 0.5mm + via r 0.225mm + clr 0.1mm = 0.825mm)
      expect(distPt([v.x, v.y], blockerPadPos)).toBeGreaterThanOrEqual(825_000);
    }
  });
});

// ---------------------------------------------------------------------------
// 4. Multi-Net Bus Length Matching (`bus_match`)
// ---------------------------------------------------------------------------

describe("bus_match transform", () => {
  test("computes Euclidean + Z-barrel length and generates 45-deg trombone meanders within tolerance", () => {
    const board = makeBaseBoard(60, 40, 4, "4l_7628");

    // SPI_CLK: 24 mm horizontal + through-via to bottom (1.6 mm Z-barrel) -> 25.6 mm total
    board.tracks.push(
      {
        layer: "top",
        a: [5_000_000, 30_000_000],
        b: [25_000_000, 30_000_000],
        width_nm: 150_000,
        net: "SPI_CLK",
        origin: "manual",
        locked: false,
      },
      {
        layer: "bottom",
        a: [25_000_000, 30_000_000],
        b: [29_000_000, 30_000_000],
        width_nm: 150_000,
        net: "SPI_CLK",
        origin: "manual",
        locked: false,
      },
    );
    board.vias.push({
      pos: [25_000_000, 30_000_000],
      drill_nm: 200_000,
      outer_dia_nm: 450_000,
      net: "SPI_CLK",
      origin: "manual",
      tented_top: true,
      tented_bottom: true,
      locked: false,
      start_layer: "top",
      end_layer: "bottom",
      kind: "through",
      filled_capped: false,
    });

    // SPI_MOSI: 20 mm straight horizontal (5.6 mm shorter!)
    board.tracks.push({
      layer: "top",
      a: [5_000_000, 20_000_000],
      b: [25_000_000, 20_000_000],
      width_nm: 150_000,
      net: "SPI_MOSI",
      origin: "manual",
      locked: false,
    });

    // SPI_MISO: 22 mm straight horizontal (3.6 mm shorter!)
    board.tracks.push({
      layer: "top",
      a: [5_000_000, 10_000_000],
      b: [27_000_000, 10_000_000],
      width_nm: 150_000,
      net: "SPI_MISO",
      origin: "manual",
      locked: false,
    });

    const clkStats = computeNetLengthStats(board, "SPI_CLK");
    expect(clkStats.euclideanNm).toBe(24_000_000);
    expect(clkStats.viaZBarrelNm).toBe(1_600_000);
    expect(clkStats.totalNm).toBe(25_600_000);

    const res = applyBusMatch(board, {
      nets: ["SPI_CLK", "SPI_MOSI", "SPI_MISO"],
      tol_mm: 0.5,
    });
    assertSafeTrcDelta(res.trc_delta);

    const routes = parseEmittedRoutes(res.trc_delta);
    // SPI_CLK is longest -> untouched!
    expect(routes.some((r) => r.net === "SPI_CLK")).toBe(false);

    const mosiRoute = routes.find((r) => r.net === "SPI_MOSI");
    const misoRoute = routes.find((r) => r.net === "SPI_MISO");
    expect(mosiRoute).toBeDefined();
    expect(misoRoute).toBeDefined();

    // Verify endpoints preserved, 45-deg chamfers present, and matched length within 0.5 mm of 25.6 mm!
    for (const r of [mosiRoute!, misoRoute!]) {
      expect(r.pts.length).toBeGreaterThanOrEqual(6);
      let polyLen = 0;
      let has45Deg = false;
      for (let i = 0; i + 1 < r.pts.length; i++) {
        const dx = Math.abs(r.pts[i + 1]![0] - r.pts[i]![0]);
        const dy = Math.abs(r.pts[i + 1]![1] - r.pts[i]![1]);
        polyLen += Math.hypot(dx, dy);
        if (dx > 0 && dy > 0) {
          expect(Math.abs(dx - dy)).toBeLessThanOrEqual(2); // exact 45-deg chamfer
          has45Deg = true;
        }
      }
      expect(has45Deg).toBe(true);
      expect(Math.abs(polyLen - 25_600_000)).toBeLessThanOrEqual(500_000);
    }
  });

  test("flips trombone meander away from keepout obstacle on +Y side", () => {
    const board = makeBaseBoard(50, 30, 2, "2l");
    board.tracks.push({
      layer: "top",
      a: [5_000_000, 15_000_000],
      b: [35_000_000, 15_000_000],
      width_nm: 200_000,
      net: "BUS_0",
      origin: "manual",
      locked: false,
    });
    // Keepout completely blocking +Y side above y=15.3mm
    board.keepouts!.push({
      label: "BLOCK_TOP",
      shape: { kind: "rect", rect: [4_000_000, 15_300_000, 36_000_000, 25_000_000] },
      layers: "top",
      layer_mask: 1,
      block_copper: true,
      block_vias: true,
      block_components: false,
    });

    const res = applyBusMatch(board, {
      nets: ["BUS_0"],
      target_mm: 34.0,
      tol_mm: 0.5,
    });
    assertSafeTrcDelta(res.trc_delta);
    const routes = parseEmittedRoutes(res.trc_delta);
    expect(routes.length).toBe(1);
    const pts = routes[0]!.pts;
    // All meander excursions must go downward (-Y) below 15mm, never into keepout!
    expect(pts.some((p) => p[1] < 15_000_000)).toBe(true);
    expect(pts.every((p) => p[1] <= 15_000_000)).toBe(true);
  });
});

// ---------------------------------------------------------------------------
// 5. Specctra `.dsn` Export & FreeRouting `.ses` Import Round-Trip
// ---------------------------------------------------------------------------

describe("Specctra .dsn export and FreeRouting .ses import", () => {
  test("exports complete valid Specctra .dsn ready for FreeRouting", () => {
    const board = makeBaseBoard(40, 30, 4, "4l_7628");
    const { comp, nets } = makeBgaComponent("U1", 20, 15, 2, 2, 1.0, 0.45);
    board.components.push(comp);
    board.nets.push(...nets);
    board.plane_intents!.push({
      net: "GND",
      layer: "in1",
      clearance_nm: 250_000,
      thermal: true,
      spoke_width_nm: 250_000,
      bounds: null,
    });
    board.tracks.push({
      layer: "top",
      a: [19_500_000, 15_500_000],
      b: [10_000_000, 15_500_000],
      width_nm: 150_000,
      net: "SIG_A1",
      origin: "manual",
      locked: true,
    });

    const exp = exportSpecctraDsn(board, { filename: "demo_board" });
    expect(exp.files.length).toBe(1);
    expect(exp.files[0]!.rel_path).toBe("demo_board.dsn");
    const dsn = Buffer.from(exp.files[0]!.content_b64, "base64").toString("utf8");

    expect(dsn).toContain('(pcb "demo_board.dsn"');
    expect(dsn).toContain("(resolution um 10)");
    expect(dsn).toContain("(layer F.Cu");
    expect(dsn).toContain("(layer In1.Cu\n      (type power)");
    expect(dsn).toContain("(layer In2.Cu");
    expect(dsn).toContain("(layer B.Cu");
    expect(dsn).toContain("(boundary\n      (path pcb 0 0 0 400000 0 400000 300000 0 300000 0 0)");
    expect(dsn).toContain("(place U1 200000 150000 front 0)");
    expect(dsn).toContain('(net "SIG_A1"\n      (pins U1-A1)');
    expect(dsn).toContain("(class ");
    expect(dsn).toContain("(wiring");
    expect(dsn).toContain("(path F.Cu 1500 195000 155000 100000 155000)");
  });

  test("imports FreeRouting .ses wires and vias back into exact route() and via() trc_delta", () => {
    const board = makeBaseBoard(40, 30, 4, "4l_7628");
    const ses = `
(session "demo_board.ses"
  (base_design "demo_board.dsn")
  (placement
    (resolution um 10)
  )
  (was_is)
  (routes
    (resolution um 10)
    (parser
      (string_quote ")
      (space_in_quoted_tokens on)
    )
    (library_out
      (padstack "Via[0-3]_450:200_um"
        (shape (circle F.Cu 4500))
        (shape (circle In1.Cu 4500))
        (shape (circle In2.Cu 4500))
        (shape (circle B.Cu 4500))
        (attach off)
      )
      (padstack "Via[0-1]_250:100_um"
        (shape (circle F.Cu 2500))
        (shape (circle In1.Cu 2500))
        (attach off)
      )
    )
    (network_out
      (net "SPI_MOSI"
        (wire
          (path F.Cu 1500
            100000 120000
            150000 120000
            175000 145000
          )
        )
        (via "Via[0-3]_450:200_um" 175000 145000)
        (wire
          (path B.Cu 1500
            175000 145000
            220000 145000
          )
        )
      )
      (net "SPI_CLK"
        (wire
          (path In2.Cu 2000
            80000 200000
            160000 200000
          )
        )
        (via "Via[0-1]_250:100_um" 160000 200000)
      )
    )
  )
)
`;

    const res = applyFreeroutingImport(board, { ses });
    assertSafeTrcDelta(res.trc_delta);

    const routes = parseEmittedRoutes(res.trc_delta);
    const vias = parseEmittedVias(res.trc_delta);
    expect(routes.length).toBe(3);
    expect(vias.length).toBe(2);

    // Deterministic ASCII net ordering: SPI_CLK before SPI_MOSI
    expect(routes[0]!.net).toBe("SPI_CLK");
    expect(routes[0]!.layer).toBe("in2");
    expect(routes[0]!.widthMm).toBe(0.2);
    expect(routes[0]!.pts).toEqual([
      [8_000_000, 20_000_000],
      [16_000_000, 20_000_000],
    ]);

    expect(routes[1]!.net).toBe("SPI_MOSI");
    expect(routes[1]!.layer).toBe("top");
    expect(routes[1]!.pts).toEqual([
      [10_000_000, 12_000_000],
      [15_000_000, 12_000_000],
      [17_500_000, 14_500_000],
    ]);

    expect(routes[2]!.net).toBe("SPI_MOSI");
    expect(routes[2]!.layer).toBe("bottom");

    // Check through and blind vias parsed from library_out
    expect(vias[0]!.net).toBe("SPI_CLK");
    expect(vias[0]!.x).toBe(16_000_000);
    expect(vias[0]!.y).toBe(20_000_000);
    expect(vias[0]!.line).toContain("drill=0.1");
    expect(vias[0]!.line).toContain("od=0.25");
    expect(vias[0]!.line).toContain('span=("top", "in1")');
    expect(vias[0]!.line).toContain('kind="blind"');

    expect(vias[1]!.net).toBe("SPI_MOSI");
    expect(vias[1]!.x).toBe(17_500_000);
    expect(vias[1]!.y).toBe(14_500_000);
    expect(vias[1]!.line).toContain("drill=0.2");
    expect(vias[1]!.line).toContain("od=0.45");
    expect(vias[1]!.line).toContain('span=("top", "bottom")');
    expect(vias[1]!.line).toContain('kind="through"');
  });

  test("sanitizes export filename against path traversal and supports mm resolution in .ses", () => {
    const board = makeBaseBoard(30, 20, 2, "2l");
    const exp = exportSpecctraDsn(board, { filename: "../../evil/path" });
    expect(exp.files[0]!.rel_path).not.toContain("..");
    expect(exp.files[0]!.rel_path).not.toContain("/");
    expect(exp.files[0]!.rel_path.endsWith(".dsn")).toBe(true);

    const sesMm = `
(session "mm.ses"
  (routes
    (resolution mm 1000)
    (network_out
      (net "NET_A"
        (wire (path F.Cu 250 1000 2000 5500 2000))
      )
    )
  )
)
`;
    const res = applyFreeroutingImport(board, { ses: sesMm });
    assertSafeTrcDelta(res.trc_delta);
    const routes = parseEmittedRoutes(res.trc_delta);
    expect(routes.length).toBe(1);
    expect(routes[0]!.widthMm).toBe(0.25);
    expect(routes[0]!.pts).toEqual([
      [1_000_000, 2_000_000],
      [5_500_000, 2_000_000],
    ]);
  });
});

// ---------------------------------------------------------------------------
// 6. Byte-for-Byte Determinism & Live JSON-RPC 2.0 Stdio Subprocess
// ---------------------------------------------------------------------------

describe("determinism and JSON-RPC 2.0 stdio transport", () => {
  test("all transform ops and dsn export are 100% byte-for-byte deterministic", () => {
    const board = makeBaseBoard(50, 40, 6, "6l_3313");
    const { comp, nets } = makeBgaComponent("U1", 15, 20, 4, 4, 0.65, 0.32);
    board.components.push(comp);
    board.nets.push(...nets);
    board.tracks.push(
      {
        layer: "top",
        a: [25_000_000, 10_000_000],
        b: [45_000_000, 10_000_000],
        width_nm: 250_000,
        net: "RF_50",
        origin: "manual",
        locked: true,
      },
      {
        layer: "top",
        a: [25_000_000, 25_000_000],
        b: [45_000_000, 25_000_000],
        width_nm: 150_000,
        net: "CLK",
        origin: "manual",
        locked: false,
      },
      {
        layer: "top",
        a: [25_000_000, 32_000_000],
        b: [40_000_000, 32_000_000],
        width_nm: 150_000,
        net: "DATA",
        origin: "manual",
        locked: false,
      },
    );

    const requests = [
      {
        jsonrpc: "2.0",
        id: 1,
        method: "transform/apply",
        params: { board, op: "bga_fanout", params: { ref: "U1" } },
      },
      {
        jsonrpc: "2.0",
        id: 2,
        method: "transform/apply",
        params: { board, op: "rf_via_fence", params: { net: "RF_50" } },
      },
      {
        jsonrpc: "2.0",
        id: 3,
        method: "transform/apply",
        params: { board, op: "bus_match", params: { nets: ["CLK", "DATA"], tol_mm: 0.5 } },
      },
      {
        jsonrpc: "2.0",
        id: 4,
        method: "export/generate",
        params: { board, format: "specctra-dsn" },
      },
    ];

    for (const req of requests) {
      const r1 = JSON.stringify(handleRequest(req));
      const r2 = JSON.stringify(handleRequest(req));
      expect(r1).toBe(r2);
    }
  });

  test("live bun stdio subprocess returns valid single-line NDJSON JSON-RPC 2.0 responses", async () => {
    const board = makeBaseBoard(40, 30, 4, "4l_7628");
    const { comp, nets } = makeBgaComponent("U1", 20, 15, 4, 4, 0.8, 0.4);
    board.components.push(comp);
    board.nets.push(...nets);

    const reqLines = [
      JSON.stringify({ jsonrpc: "2.0", id: "info-1", method: "plugin/info", params: {} }),
      JSON.stringify({
        jsonrpc: "2.0",
        id: 42,
        method: "transform/apply",
        params: { board, op: "bga_fanout", params: { ref: "U1" } },
      }),
      JSON.stringify({
        jsonrpc: "2.0",
        id: 43,
        method: "export/generate",
        params: { board, format: "specctra-dsn", options: { filename: "sub.dsn" } },
      }),
      JSON.stringify({ jsonrpc: "2.0", id: 44, method: "unknown/op", params: {} }),
      "{not valid json",
    ].join("\n") + "\n";

    const proc = Bun.spawn([process.execPath, "run", "src/index.ts"], {
      cwd: PLUGIN_ROOT,
      stdin: "pipe",
      stdout: "pipe",
      stderr: "pipe",
    });
    proc.stdin.write(reqLines);
    proc.stdin.end();

    const stdout = await new Response(proc.stdout).text();
    const stderr = await new Response(proc.stderr).text();
    const exitCode = await proc.exited;

    expect(exitCode).toBe(0);
    expect(stderr).toBe("");

    const outLines = stdout.trim().split("\n");
    expect(outLines.length).toBe(5);

    const parsed = outLines.map((l) => JSON.parse(l));
    // Strict JSON-RPC 2.0 XOR result/error check
    for (const resp of parsed) {
      expect(resp.jsonrpc).toBe("2.0");
      expect(("result" in resp) !== ("error" in resp)).toBe(true);
    }
    expect(parsed[0].id).toBe("info-1");
    expect(parsed[0].result.name).toBe("advanced");

    expect(parsed[1].id).toBe(42);
    expect(typeof parsed[1].result.trc_delta).toBe("string");
    expect(parsed[1].result.trc_delta).toContain("via(");
    assertSafeTrcDelta(parsed[1].result.trc_delta);

    expect(parsed[2].id).toBe(43);
    expect(parsed[2].result.files[0].rel_path).toBe("sub.dsn");
    const decoded = Buffer.from(parsed[2].result.files[0].content_b64, "base64").toString("utf8");
    expect(decoded).toContain('(pcb "sub.dsn"');

    expect(parsed[3].id).toBe(44);
    expect(parsed[3].error.code).toBe(-32601);

    expect(parsed[4].id).toBeNull();
    expect(parsed[4].error.code).toBe(-32700);
  });

  test("persistent streaming NDJSON mode flushes responses per line before stdin EOF", async () => {
    const manifest = JSON.parse(readFileSync(join(PLUGIN_ROOT, "tracera-plugin.json"), "utf8"));
    expect(manifest.persistent).toBe(true);

    const proc = Bun.spawn([process.execPath, "run", "src/index.ts"], {
      cwd: PLUGIN_ROOT,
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

describe("Round 1 adversarial hardening fixes (D3 - advanced)", () => {
  test("P0/P1: assertSafeTrcDelta enforces strict statement allowlist and blocks mutations/pipes", () => {
    // Allowed declarative routing/annotation statements
    const safeDelta = [
      "# comment",
      "",
      'route("SPI_CLK", layer="top", width=0.2, pts=[(0, 0), (10, 0)], lock=true)',
      'via(5, 5, net="GND", drill=0.3, od=0.6, lock=true)',
      'unroute("SPI_CLK", include_locked=false)',
      'label("TEST|OK", x=1, y=2)',
      'keepout(rect=(0, 0, 5, 5), layers="top")',
      'stitch_vias(net="GND", pitch=2.0)',
      'teardrops(net="SPI_CLK")',
    ].join("\n");
    expect(() => assertSafeTrcDelta(safeDelta)).not.toThrow();

    // Forbidden statements & bypass attempts
    const forbidden = [
      'board_poly([(0, 0), (50, 0), (50, 50), (0, 50)])',
      'board (50, 50)',
      'remove("U1")',
      'net("VCC", "U1.1", "U2.1")',
      'R1 | value("0R")',
      'R1 | dnp',
      'route("A", layer="top", width=0.2, pts=[(0,0),(1,0)]) | dnp',
      'route("A", layer="top", width=0.2, pts=[(0,0),(1,0)]); remove("U1")',
      'part("U9", "basic:ic:ne555")',
      'use("evil.trc")',
    ];
    for (const bad of forbidden) {
      expect(() => assertSafeTrcDelta(bad)).toThrow();
    }
  });

  test("P1 / R4-B P0 #3: bus_match does not duplicate locked vias under include_locked=false, and preserves lock=true under include_locked=true", () => {
    const board = makeBaseBoard(50, 30, 2, "2l");
    board.tracks.push(
      {
        layer: "top",
        a: [5_000_000, 15_000_000],
        b: [10_000_000, 15_000_000],
        width_nm: 200_000,
        net: "BUS_L",
        origin: "plugin",
        locked: true,
      },
      {
        layer: "bottom",
        a: [10_000_000, 15_000_000],
        b: [30_000_000, 15_000_000],
        width_nm: 200_000,
        net: "BUS_L",
        origin: "auto",
        locked: false,
      },
    );
    board.vias.push(
      {
        pos: [10_000_000, 15_000_000],
        drill_nm: 300_000,
        outer_dia_nm: 600_000,
        net: "BUS_L",
        origin: "plugin",
        tented_top: false,
        tented_bottom: false,
        locked: true,
        start_layer: "top",
        end_layer: "bottom",
        kind: "through",
        filled_capped: false,
      },
      {
        pos: [30_000_000, 15_000_000],
        drill_nm: 300_000,
        outer_dia_nm: 600_000,
        net: "BUS_L",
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

    // Default (include_locked=false): locked fanout via & track remain on board and MUST NOT be re-emitted;
    // unlocked via IS removed by unroute and re-emitted with lock=false.
    const resDefault = applyBusMatch(board, { nets: ["BUS_L"], target_mm: 32.0, tol_mm: 0.5 });
    assertSafeTrcDelta(resDefault.trc_delta);
    expect(resDefault.trc_delta).toContain('unroute("BUS_L", include_locked=false)');
    const defaultViaLines = resDefault.trc_delta.split("\n").filter((l) => l.startsWith("via("));
    expect(defaultViaLines.length).toBe(1);
    expect(defaultViaLines[0]).toContain("via(30, 15,");
    expect(defaultViaLines[0]).toContain("lock=false");
    expect(resDefault.trc_delta).not.toContain("via(10, 15,");

    // Explicit include_locked=true: unroute removes ALL vias, so locked via IS re-emitted with lock=true.
    const resLocked = applyBusMatch(board, {
      nets: ["BUS_L"],
      target_mm: 32.0,
      tol_mm: 0.5,
      include_locked: true,
    });
    assertSafeTrcDelta(resLocked.trc_delta, { allowIncludeLocked: true });
    expect(resLocked.trc_delta).toContain('unroute("BUS_L", include_locked=true)');
    const lockedViaLines = resLocked.trc_delta.split("\n").filter((l) => l.startsWith("via("));
    expect(lockedViaLines.length).toBe(2);
    expect(lockedViaLines.some((l) => l.includes("via(10, 15,") && l.includes("lock=true"))).toBe(true);
    expect(lockedViaLines.some((l) => l.includes("via(30, 15,") && l.includes("lock=false"))).toBe(true);
  });

  test("R4-B P1 #5: bus_match meanders wide-open 44mm straight manual trace on 60x40 board (3.46mm & 13.46mm deficit)", () => {
    for (const [extraY, expectedTargetMm] of [
      [23_000_000, 47.46],
      [28_000_000, 57.46],
    ] as const) {
      const board = makeBaseBoard(60, 40, 2, "2l");
      board.components.push(
        {
          refdes: "J1",
          footprint_name: "Header_2x1",
          value: "",
          side: "top",
          pos: [8_000_000, 20_000_000],
          rot_mdeg: 0,
          courtyard: [-1_500_000, -2_800_000, 1_500_000, 2_800_000],
          body: [-1_270_000, -2_540_000, 1_270_000, 2_540_000],
          pads: [
            {
              id: "1",
              pos: [0, 1_270_000],
              world_pos: [8_000_000, 21_270_000],
              size: [1_700_000, 1_700_000],
              rot_mdeg: 0,
              world_rot_mdeg: 0,
              shape: "rect",
              radius_nm: 0,
              hole_type: "pth",
              drill_nm: 1_000_000,
              net: "A",
            },
            {
              id: "2",
              pos: [0, -1_270_000],
              world_pos: [8_000_000, 18_730_000],
              size: [1_700_000, 1_700_000],
              rot_mdeg: 0,
              world_rot_mdeg: 0,
              shape: "circle",
              radius_nm: 0,
              hole_type: "pth",
              drill_nm: 1_000_000,
              net: "B",
            },
          ],
        },
        {
          refdes: "J2",
          footprint_name: "Header_2x1",
          value: "",
          side: "top",
          pos: [52_000_000, 20_000_000],
          rot_mdeg: 0,
          courtyard: [-1_500_000, -2_800_000, 1_500_000, 2_800_000],
          body: [-1_270_000, -2_540_000, 1_270_000, 2_540_000],
          pads: [
            {
              id: "1",
              pos: [0, 1_270_000],
              world_pos: [52_000_000, 21_270_000],
              size: [1_700_000, 1_700_000],
              rot_mdeg: 0,
              world_rot_mdeg: 0,
              shape: "rect",
              radius_nm: 0,
              hole_type: "pth",
              drill_nm: 1_000_000,
              net: "A",
            },
            {
              id: "2",
              pos: [0, -1_270_000],
              world_pos: [52_000_000, 18_730_000],
              size: [1_700_000, 1_700_000],
              rot_mdeg: 0,
              world_rot_mdeg: 0,
              shape: "circle",
              radius_nm: 0,
              hole_type: "pth",
              drill_nm: 1_000_000,
              net: "B",
            },
          ],
        },
      );
      board.nets.push(
        { name: "A", power_source: false, pads: [], class: { width_nm: null, clearance_nm: null, via_drill_nm: null, via_od_nm: null, priority: 0 } },
        { name: "B", power_source: false, pads: [], class: { width_nm: null, clearance_nm: null, via_drill_nm: null, via_od_nm: null, priority: 0 } },
      );
      // Manual `route(...)` tracks in Tracera default to locked: true, origin: "manual"
      board.tracks.push(
        { layer: "top", a: [8_000_000, 21_270_000], b: [20_000_000, 21_270_000], width_nm: 250_000, net: "A", origin: "manual", locked: true },
        { layer: "top", a: [20_000_000, 21_270_000], b: [20_000_000, extraY], width_nm: 250_000, net: "A", origin: "manual", locked: true },
        { layer: "top", a: [20_000_000, extraY], b: [40_000_000, extraY], width_nm: 250_000, net: "A", origin: "manual", locked: true },
        { layer: "top", a: [40_000_000, extraY], b: [40_000_000, 21_270_000], width_nm: 250_000, net: "A", origin: "manual", locked: true },
        { layer: "top", a: [40_000_000, 21_270_000], b: [52_000_000, 21_270_000], width_nm: 250_000, net: "A", origin: "manual", locked: true },
        { layer: "top", a: [8_000_000, 18_730_000], b: [52_000_000, 18_730_000], width_nm: 250_000, net: "B", origin: "manual", locked: true },
      );

      // End-to-end through JSON-RPC handler (verifies index.ts dispatchTransform allowIncludeLocked)
      const rpcResp = handleRequest({
        jsonrpc: "2.0",
        id: 42,
        method: "transform/apply",
        params: { board, op: "bus_match", params: { nets: ["A", "B"], tol_mm: 0.2 } },
      });
      expect(rpcResp.error).toBeUndefined();
      const res = rpcResp.result as { trc_delta: string; notes: string[] };
      expect(res.notes.join("\n")).not.toContain("no obstacle-free straight span");
      const routes = parseEmittedRoutes(res.trc_delta);
      const bRoute = routes.find((r) => r.net === "B");
      expect(bRoute).toBeDefined();
      let bLen = 0;
      for (let i = 0; i + 1 < bRoute!.pts.length; i++) {
        bLen += distPt(bRoute!.pts[i]!, bRoute!.pts[i + 1]!);
      }
      expect(Math.abs(bLen - expectedTargetMm * 1_000_000)).toBeLessThanOrEqual(200_000);
    }
  });

  test("P1: specctra iterative parser enforces depth cap (2048) instead of throwing RangeError stack overflow", () => {
    const board = makeBaseBoard(40, 30, 2, "2l");
    const deep = "(".repeat(10_000) + "a" + ")".repeat(10_000);
    let caught: unknown = null;
    try {
      applyFreeroutingImport(board, { ses: deep });
    } catch (e) {
      caught = e;
    }
    expect(caught).toBeInstanceOf(Error);
    expect(caught).not.toBeInstanceOf(RangeError);
    expect((caught as Error).message).toMatch(/nesting depth exceeds maximum/i);
  });
});

describe("Round 2 adversarial hardening fixes (R2-D2 - advanced)", () => {
  test("R2-D2: assertSafeTrcDelta rejects nested calls and unapproved include_locked=true", () => {
    const nestedBypasses = [
      'label(remove(R1), at=(0,0))',
      'via(0, 0, net=import_kicad("x"))',
      'route("SPI_CLK", layer="top", width=0.2, pts=[(0,0), (10,0)], tag=remove("U1"))',
      'via(0, 0, net=remove ("U1"))',
      'label(unroute("VCC"), x=1, y=2)',
      'unroute("SPI_CLK", include_locked=true)',
      'unroute("SPI_CLK", include_locked = true)',
    ];
    for (const bad of nestedBypasses) {
      expect(() => assertSafeTrcDelta(bad)).toThrow();
    }

    // Explicitly allowing include_locked=true permits it while still rejecting nested calls
    expect(() =>
      assertSafeTrcDelta('unroute("SPI_CLK", include_locked=true)', { allowIncludeLocked: true }),
    ).not.toThrow();
    expect(() =>
      assertSafeTrcDelta('unroute(remove("U1"), include_locked=true)', { allowIncludeLocked: true }),
    ).toThrow();

    // Quoted strings containing call-like text or include_locked=true remain safe
    expect(() =>
      assertSafeTrcDelta('label("remove(R1) include_locked=true", x=1, y=2)'),
    ).not.toThrow();
  });

  test("R2-D2: fmtMm throws on non-finite values and Specctra .ses rejects 1e-308 / 1e308 overflow/underflow", () => {
    expect(() => fmtMm(Infinity)).toThrow(/non-finite/i);
    expect(() => fmtMm(-Infinity)).toThrow(/non-finite/i);
    expect(() => fmtMm(Number.NaN)).toThrow(/non-finite/i);

    const board = makeBaseBoard(40, 30, 2, "2l");

    // 1e-308 resolution divisor -> nmPerUnit = Infinity -> rejected!
    const sesTinyDiv = `
(session "evil1.ses"
  (routes
    (resolution mm 1e-308)
    (network_out
      (net "N1"
        (wire (path F.Cu 10 0 0 100 0))
      )
    )
  )
)`;
    expect(() => applyFreeroutingImport(board, { ses: sesTinyDiv })).toThrow(/resolution/i);

    // 1e308 resolution divisor -> nmPerUnit underflows wire width to 0 -> rejected!
    const sesHugeDiv = `
(session "evil2.ses"
  (routes
    (resolution mm 1e308)
    (network_out
      (net "N1"
        (wire (path F.Cu 100 0 0 100 0))
      )
    )
  )
)`;
    expect(() => applyFreeroutingImport(board, { ses: sesHugeDiv })).toThrow(/out of valid nanometer range|resolution/i);

    // 1e308 wire coordinate under normal resolution -> Infinity -> rejected!
    const sesHugeCoord = `
(session "evil3.ses"
  (routes
    (resolution um 10)
    (network_out
      (net "N1"
        (wire (path F.Cu 1500 0 0 1e308 0))
      )
    )
  )
)`;
    expect(() => applyFreeroutingImport(board, { ses: sesHugeCoord })).toThrow(/out of valid nanometer range/i);

    // 1e308 wire width under normal resolution -> Infinity -> rejected!
    const sesHugeWidth = `
(session "evil4.ses"
  (routes
    (resolution um 10)
    (network_out
      (net "N1"
        (wire (path F.Cu 1e308 0 0 1000 0))
      )
    )
  )
)`;
    expect(() => applyFreeroutingImport(board, { ses: sesHugeWidth })).toThrow(/out of valid nanometer range/i);

    // 1e308 via coordinate -> rejected!
    const sesHugeVia = `
(session "evil5.ses"
  (routes
    (resolution um 10)
    (network_out
      (net "N1"
        (via "Via[0-1]_600:300_um" 1e308 0)
      )
    )
  )
)`;
    expect(() => applyFreeroutingImport(board, { ses: sesHugeVia })).toThrow(/out of valid nanometer range/i);

    // Coordinate > 10m (10_000_000_000 nm) -> rejected!
    const sesOutOfBounds = `
(session "evil6.ses"
  (routes
    (resolution mm 1)
    (network_out
      (net "N1"
        (wire (path F.Cu 1 0 0 20000 0))
      )
    )
  )
)`;
    expect(() => applyFreeroutingImport(board, { ses: sesOutOfBounds })).toThrow(/out of valid nanometer range/i);
  });
});

describe("Round 6 adversarial hardening fixes (R6-D - advanced)", () => {
  test("R6-D P0-2: rf_via_fence rejects spacing_mm < 0.2 (1e-10, 0.00001) cleanly with -32602 in < 20 ms and enforces via cap", () => {
    const board = makeBaseBoard(50, 30, 4, "4l_7628");
    board.tracks.push({
      layer: "top",
      a: [5_000_000, 15_000_000],
      b: [45_000_000, 15_000_000],
      width_nm: 300_000,
      net: "RF_50",
      origin: "manual",
      locked: true,
    });

    for (const badSpacing of [1e-10, 0.00001, 0, -1, 0.1999, Number.NaN, Number.POSITIVE_INFINITY]) {
      const t0 = performance.now();
      const resp = handleRequest({
        jsonrpc: "2.0",
        id: 100,
        method: "transform/apply",
        params: { board, op: "rf_via_fence", params: { net: "RF_50", spacing_mm: badSpacing } },
      });
      const elapsedMs = performance.now() - t0;
      expect(elapsedMs).toBeLessThan(20);
      expect(resp.error?.code).toBe(-32602);
      expect(resp.error?.message).toMatch(/spacing_mm/i);
    }

    // Hard cap of MAX_FENCE_VIAS = 500 even for a very long track at minimum spacing 0.2 mm
    const hugeBoard = makeBaseBoard(500, 30, 4, "4l_7628");
    hugeBoard.tracks.push({
      layer: "top",
      a: [5_000_000, 15_000_000],
      b: [495_000_000, 15_000_000],
      width_nm: 300_000,
      net: "RF_50",
      origin: "manual",
      locked: true,
    });
    const cappedRes = applyRfViaFence(hugeBoard, {
      net: "RF_50",
      spacing_mm: 0.2,
      drill_mm: 0.05,
      od_mm: 0.1,
      both_sides: true,
    });
    assertSafeTrcDelta(cappedRes.trc_delta);
    const placedVias = parseEmittedVias(cappedRes.trc_delta);
    expect(placedVias.length).toBeLessThanOrEqual(500);
    expect(cappedRes.notes.some((n) => /cap/i.test(n))).toBe(true);
  });

  test("R6-D P0-3: control char / newline injection rejected with -32602 in rf_via_fence (gnd), bus_match (nets), and bga_fanout (ref)", () => {
    const board = makeBaseBoard(50, 30, 4, "4l_7628");
    const { comp, nets } = makeBgaComponent("U1", 20, 15, 4, 4, 0.8, 0.4);
    board.components.push(comp);
    board.nets.push(...nets);
    board.tracks.push(
      {
        layer: "top",
        a: [5_000_000, 10_000_000],
        b: [35_000_000, 10_000_000],
        width_nm: 300_000,
        net: "RF_50",
        origin: "manual",
        locked: true,
      },
      {
        layer: "top",
        a: [5_000_000, 25_000_000],
        b: [25_000_000, 25_000_000],
        width_nm: 150_000,
        net: "CLK",
        origin: "manual",
        locked: false,
      },
    );

    const payloads = [
      { op: "rf_via_fence", params: { net: "RF_50", gnd: 'GND\nremove("U1")\n#' } },
      { op: "rf_via_fence", params: { net: "RF_50\r\nremove(\"U1\")" } },
      { op: "rf_via_fence", params: { net: "RF_50", gnd: "GND\x00EVIL" } },
      { op: "bus_match", params: { nets: ['CLK\nremove("U1")'] } },
      { op: "bus_match", params: { nets: ["CLK", "DATA\r\n#injected"] } },
      { op: "bga_fanout", params: { ref: 'U1\nremove("U1")' } },
      { op: "bga_fanout", params: { ref: "U1\r" } },
    ];

    for (const p of payloads) {
      const resp = handleRequest({
        jsonrpc: "2.0",
        id: 101,
        method: "transform/apply",
        params: { board, op: p.op, params: p.params },
      });
      expect(resp.error?.code).toBe(-32602);
      expect(resp.error?.message).toMatch(/control characters|newlines/i);
    }

    // Also assertSafeTrcDelta rejects CR and NUL
    expect(() => assertSafeTrcDelta("# safe\r\nremove(\"U1\")")).toThrow(/CR|NUL/i);
    expect(() => assertSafeTrcDelta("# safe\x00evil")).toThrow(/CR|NUL/i);
  });
});

describe("Round 7 adversarial hardening fixes (R7-D - advanced)", () => {
  test("R7-A P0-4: bus_match rejects/caps 10 m and 100 m synthetic tracks in < 20 ms without unbounded cursor loop", () => {
    for (const lenNm of [10_000_000_000, 100_000_000_000]) {
      const board = makeBaseBoard(100, 50, 4, "4l_7628");
      board.tracks.push(
        {
          layer: "top",
          a: [0, 10_000_000],
          b: [lenNm, 10_000_000],
          width_nm: 150_000,
          net: "CLK",
          origin: "manual",
          locked: false,
        },
        {
          layer: "top",
          a: [0, 20_000_000],
          b: [20_000_000, 20_000_000],
          width_nm: 150_000,
          net: "DATA",
          origin: "manual",
          locked: false,
        },
      );
      const t0 = performance.now();
      const res = applyBusMatch(board, { nets: ["CLK", "DATA"], target_mm: lenNm / 1_000_000 + 50 });
      const elapsedMs = performance.now() - t0;
      expect(elapsedMs).toBeLessThan(20);
      expect(res.trc_delta).not.toContain('"CLK"');
      expect(res.notes.some((n) => n.includes("'CLK'") && /no obstacle-free straight span/i.test(n))).toBe(true);
    }

    // Even with a giant outline matching the track, > 2 m tracks are skipped in < 20 ms
    const giantBoard = makeBaseBoard(100, 50, 4, "4l_7628");
    giantBoard.outline!.width_nm = 100_000_000_000;
    giantBoard.outline!.outer = [];
    giantBoard.tracks.push({
      layer: "top",
      a: [0, 10_000_000],
      b: [10_000_000_000, 10_000_000],
      width_nm: 150_000,
      net: "CLK",
      origin: "manual",
      locked: false,
    });
    const t1 = performance.now();
    const giantRes = applyBusMatch(giantBoard, { nets: ["CLK"], target_mm: 15_000 });
    expect(performance.now() - t1).toBeLessThan(20);
    expect(giantRes.trc_delta).toBe("");

    // Non-finite coords are also skipped cleanly in < 20 ms
    const nanBoard = makeBaseBoard(100, 50, 4, "4l_7628");
    nanBoard.tracks.push({
      layer: "top",
      a: [Number.NaN, 10_000_000],
      b: [Number.POSITIVE_INFINITY, 10_000_000],
      width_nm: 150_000,
      net: "CLK",
      origin: "manual",
      locked: false,
    });
    const t2 = performance.now();
    const nanRes = applyBusMatch(nanBoard, { nets: ["CLK"], target_mm: 50 });
    expect(performance.now() - t2).toBeLessThan(20);
    expect(nanRes.trc_delta).toBe("");
  });
});

describe("Round 8 adversarial hardening fixes (R8-Fixer C - advanced)", () => {
  test("R8-B P0-1/P0-2: symmetric backslash and quote escaping round-trips QUOTE\"NET, QUOTE'NET, BS\\NET, BS\\\"NET without collisions", () => {
    const board = makeBaseBoard(40, 30, 2, "2l");
    const trickyNets = ['QUOTE"NET', "QUOTE'NET", "BS\\NET", 'BS\\"NET'];
    for (const n of trickyNets) {
      board.nets.push({
        name: n,
        power_source: false,
        pads: [],
        class: {
          width_nm: null,
          clearance_nm: null,
          via_drill_nm: null,
          via_od_nm: null,
          priority: 0,
          voltage_coated_warn_v: null,
          voltage_mv: null,
          current_ma: null,
        },
      });
    }

    const dsn = generateSpecctraDsnText(board, "escape.dsn");
    // Must NOT rewrite double quotes to single quotes
    expect(dsn).toContain('(net "QUOTE\\"NET"');
    expect(dsn).toContain('(net "QUOTE\'NET"');
    expect(dsn).toContain('(net "BS\\\\NET"');
    expect(dsn).toContain('(net "BS\\\\\\"NET"');

    // Round-trip through .ses import
    const ses = `(session "escape.ses"
  (routes
    (resolution um 10)
    (network_out
      (net "QUOTE\\"NET" (wire (path F.Cu 1500 0 0 10000 0)))
      (net "QUOTE'NET" (wire (path F.Cu 1500 0 1000 10000 1000)))
      (net "BS\\\\NET" (wire (path F.Cu 1500 0 2000 10000 2000)))
      (net "BS\\\\\\"NET" (wire (path F.Cu 1500 0 3000 10000 3000)))
    )
  )
)`;
    const resp = handleRequest({
      jsonrpc: "2.0",
      id: 801,
      method: "transform/apply",
      params: { board, op: "freerouting_import", params: { ses, replace: true } },
    });
    expect(resp.error).toBeUndefined();
    const trc = (resp.result as { trc_delta: string }).trc_delta;
    expect(trc).toContain('unroute("QUOTE\\"NET", include_locked=false)');
    expect(trc).toContain('unroute("QUOTE\'NET", include_locked=false)');
    expect(trc).toContain('unroute("BS\\\\NET", include_locked=false)');
    expect(trc).toContain('unroute("BS\\\\\\"NET", include_locked=false)');
    const unrouteLines = trc.split("\n").filter((l) => l.startsWith("unroute("));
    expect(new Set(unrouteLines).size).toBe(4);

    // Trailing backslash before EOF in .ses string is rejected cleanly
    const badEsc = `(session "bad.ses" (routes (network_out (net "A\\`;
    const badResp = handleRequest({
      jsonrpc: "2.0",
      id: 802,
      method: "transform/apply",
      params: { board, op: "freerouting_import", params: { ses: badEsc } },
    });
    expect(badResp.error?.code).toBe(-32602);
  });

  test("R8-B P0-3: .ses rejects empty or control-character net names with -32602", () => {
    const board = makeBaseBoard(40, 30, 2, "2l");
    const badNets = ["", "GND\nCLK", "GND\rCLK", "GND\x00CLK", "GND\x1fCLK", "GND\x7fCLK"];
    for (const bad of badNets) {
      const ses = `(session "bad.ses"
  (routes
    (resolution um 10)
    (network_out
      (net "${bad}" (wire (path F.Cu 1500 0 0 10000 0)))
    )
  )
)`;
      const resp = handleRequest({
        jsonrpc: "2.0",
        id: 803,
        method: "transform/apply",
        params: { board, op: "freerouting_import", params: { ses, replace: true } },
      });
      expect(resp.error?.code).toBe(-32602);
      expect(resp.error?.message).toMatch(/empty|control characters/i);
    }
  });

  test("R8-B P1-1/P1-2/P1-3/P1-4: pin quoting, rotated padstacks, NPTH on all copper layers, and layer-specific keepouts", () => {
    const board = makeBaseBoard(40, 30, 4, "4l_7628");
    const makePad = (
      id: string,
      shape: PadIr["shape"],
      size: PtNm,
      rot_mdeg: number,
      hole_type: PadIr["hole_type"] = "none",
      drill_nm = 0,
      net: string | null = "SIG",
    ): PadIr => ({
      id,
      pos: [0, 0],
      world_pos: [10_000_000, 10_000_000],
      size,
      rot_mdeg,
      world_rot_mdeg: rot_mdeg,
      shape,
      radius_nm: shape === "rounded_rect" ? 100_000 : 0,
      hole_type,
      drill_nm,
      slot_nm: null,
      mask_expansion_nm: 50_000,
      paste_apertures: [],
      pin_type: "passive",
      thermal_relief: true,
      fine_pitch: false,
      net,
    });
    board.components.push({
      refdes: "U1",
      footprint_name: "MIXED_FP",
      value: "TEST",
      lcsc: null,
      mpn: null,
      voltage_rating_mv: null,
      power_rating_mw: null,
      sch_group: null,
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [10_000_000, 10_000_000],
      rot_mdeg: 0,
      locked: false,
      allow_edge_overhang: false,
      edge_datum_local: [0, 0],
      cpl_rot_offset_mdeg: 0,
      cpl_xy_offset_nm: [0, 0],
      height_nm: 1_000_000,
      courtyard: [-2_000_000, -2_000_000, 2_000_000, 2_000_000],
      body: [-1_500_000, -1_500_000, 1_500_000, 1_500_000],
      pads: [
        makePad("1 2", "rect", [2_000_000, 1_000_000], 90_000),
        makePad("R45", "rect", [2_000_000, 1_000_000], 45_000),
        makePad("RR30", "rounded_rect", [2_000_000, 1_000_000], 30_000),
        makePad("O90", "obround", [2_000_000, 1_000_000], 90_000),
        makePad("O45", "obround", [2_000_000, 1_000_000], 45_000),
        makePad("MH1", "circle", [3_200_000, 3_200_000], 0, "npth", 3_200_000, null),
      ],
      pin_aliases: {},
      nc_pads: [],
      silk: [],
      thermal_vias: [],
    });
    board.nets.push({
      name: "SIG",
      power_source: false,
      pads: [
        { refdes: "U1", pad_id: "1 2" },
        { refdes: "U 2", pad_id: "A(1)" },
        { refdes: "U3", pad_id: "1" },
      ],
      class: {
        width_nm: null,
        clearance_nm: null,
        via_drill_nm: null,
        via_od_nm: null,
        priority: 0,
        voltage_coated_warn_v: null,
        voltage_mv: null,
        current_ma: null,
      },
    });
    board.keepouts!.push(
      {
        label: "TOP_ONLY",
        shape: { kind: "rect", rect: [1_000_000, 1_000_000, 5_000_000, 5_000_000] },
        layers: "top",
        layer_mask: 1 << 0,
        block_copper: true,
        block_vias: false,
        block_components: false,
      },
      {
        label: "OUTER_PAIR",
        shape: { kind: "circle", center: [8_000_000, 8_000_000], radius_nm: 1_500_000 },
        layers: "both",
        layer_mask: (1 << 0) | (1 << 1),
        block_copper: false,
        block_vias: true,
        block_components: false,
      },
      {
        label: "ALL_LAYERS",
        shape: { kind: "rect", rect: [12_000_000, 12_000_000, 14_000_000, 14_000_000] },
        layers: "all",
        layer_mask: 0b1111,
        block_copper: true,
        block_vias: true,
        block_components: false,
      },
      {
        label: "ZERO_MASK",
        shape: { kind: "rect", rect: [15_000_000, 15_000_000, 16_000_000, 16_000_000] },
        layers: "none",
        layer_mask: 0,
        block_copper: true,
        block_vias: true,
        block_components: false,
      },
    );

    const dsn = generateSpecctraDsnText(board, "r8.dsn");

    // P1-1: Single quoted pin references (never mid-token U1-"1 2")
    expect(dsn).toContain('(pins "U 2-A(1)" "U1-1 2" U3-1)');
    expect(dsn).not.toContain('U1-"1 2"');

    // P1-2: Rotated padstacks (90 deg swaps w/h; 30/45 deg emits rotated polygon)
    expect(dsn).toContain('(shape (rect F.Cu -5000 -10000 5000 10000))');
    expect(dsn).toContain('(shape (path F.Cu 10000 0 -5000 0 5000))');
    expect(dsn).toContain('(padstack "Pad_R_20000x10000_T_A45"\n      (shape (polygon F.Cu 0 ');
    expect(dsn).toContain('(padstack "Pad_R_20000x10000_T_A30"\n      (shape (polygon F.Cu 0 ');
    expect(dsn).toContain('(padstack "Pad_O_20000x10000_T_A45"\n      (shape (polygon F.Cu 0 ');

    // P1-3: NPTH padstack blocks ALL 4 copper layers
    const npthIdx = dsn.indexOf('(padstack "Pad_C_32000_NPTH"');
    expect(npthIdx).toBeGreaterThan(-1);
    const npthBlock = dsn.slice(npthIdx, dsn.indexOf("    )", npthIdx));
    for (const kl of ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]) {
      expect(npthBlock).toContain(`(shape (circle ${kl} 32000))`);
    }

    // P1-4: Layer-specific keepouts (signal only when all layers are masked; zero mask skipped)
    expect(dsn).toContain('(keepout "TOP_ONLY"\n      (rect F.Cu 10000 10000 50000 50000)\n    )');
    expect(dsn).toContain(
      '(via_keepout "OUTER_PAIR"\n      (circle F.Cu 30000 80000 80000)\n      (circle B.Cu 30000 80000 80000)\n    )',
    );
    expect(dsn).toContain(
      '(keepout "ALL_LAYERS"\n      (rect signal 120000 120000 140000 140000)\n    )',
    );
    expect(dsn).not.toContain("ZERO_MASK");
  });

  test("R8-B P1-5/P1-6: unquoted #RESET net, ';' comments, via OD bounds [0.15..50mm], and drill < od clamping", () => {
    const board = makeBaseBoard(40, 30, 2, "2l");
    const ses = `; leading Specctra comment
(session "r8.ses"
  (routes
    (resolution um 10)
    (library_out
      (padstack TinyClamp
        (shape (circle F.Cu 1500))
        (shape (circle B.Cu 1500))
      )
    )
    (network_out
      (net #RESET;inline comment
        (wire (path F.Cu 1500 0 0 10000 0))
        (via "Via[0-1]_150:200_um" 5000 0)
        (via TinyClamp 8000 0)
      )
      (net #CS
        (wire (path B.Cu 1500 0 1000 10000 1000))
      )
    )
  )
)`;
    const res = applyFreeroutingImport(board, { ses });
    assertSafeTrcDelta(res.trc_delta);
    expect(res.trc_delta).toContain('route("#RESET"');
    expect(res.trc_delta).toContain('route("#CS"');
    const vias = parseEmittedVias(res.trc_delta);
    expect(vias.length).toBe(2);
    for (const v of vias) {
      const drill = Number(/drill=([0-9.]+)/.exec(v.line)![1]);
      const od = Number(/od=([0-9.]+)/.exec(v.line)![1]);
      expect(od).toBeCloseTo(0.15, 6);
      expect(drill).toBeLessThan(od);
      expect(drill).toBeCloseTo(0.1, 6);
    }

    // Tiny OD < 150_000 nm and huge OD > 50_000_000 nm rejected with -32602
    for (const badPs of ["Via[0-1]_100:50_um", "Via[0-1]_60000:300_um"]) {
      const badSes = `(session "b.ses" (routes (resolution um 10) (network_out (net N1 (via "${badPs}" 1000 1000)))))`;
      const resp = handleRequest({
        jsonrpc: "2.0",
        id: 804,
        method: "transform/apply",
        params: { board, op: "freerouting_import", params: { ses: badSes } },
      });
      expect(resp.error?.code).toBe(-32602);
      expect(resp.error?.message).toMatch(/outer diameter/i);
    }
  });

  test("R8-B P2-1: strict decimal parsing, multi-path wires, and segment/point DoS caps", () => {
    const board = makeBaseBoard(40, 30, 2, "2l");

    // Reject hex literals and empty strings
    for (const badNum of ["0x1000", '""']) {
      const badSes = `(session "h.ses" (routes (resolution um 10) (network_out (net N1 (wire (path F.Cu ${badNum} 0 0 1000 0))))))`;
      const resp = handleRequest({
        jsonrpc: "2.0",
        id: 805,
        method: "transform/apply",
        params: { board, op: "freerouting_import", params: { ses: badSes } },
      });
      expect(resp.error?.code).toBe(-32602);
    }
    const badResHex = `(session "h.ses" (routes (resolution mm 0x10) (network_out (net N1 (wire (path F.Cu 1 0 0 10 0))))))`;
    expect(
      handleRequest({
        jsonrpc: "2.0",
        id: 806,
        method: "transform/apply",
        params: { board, op: "freerouting_import", params: { ses: badResHex } },
      }).error?.code,
    ).toBe(-32602);

    // Multi-path inside a single (wire ...) imports ALL paths (path + polyline_path)
    const multiPathSes = `(session "mp.ses"
  (routes
    (resolution um 10)
    (network_out
      (net SIG
        (wire
          (path F.Cu 1500 0 0 10000 0)
          (path F.Cu 1500 10000 0 10000 10000)
          (polyline_path B.Cu 2000 0 2000 20000 2000)
        )
      )
    )
  )
)`;
    const mpRes = applyFreeroutingImport(board, { ses: multiPathSes });
    expect(parseEmittedRoutes(mpRes.trc_delta).length).toBe(3);

    // DoS cap: wire with > 4_000 points rejected with -32602
    const pts = Array.from({ length: 4_005 }, (_, i) => `${i * 10} 0`).join(" ");
    const manyPtsSes = `(session "dos1.ses" (routes (resolution um 10) (network_out (net N1 (wire (path F.Cu 1500 ${pts}))))))`;
    const rPts = handleRequest({
      jsonrpc: "2.0",
      id: 807,
      method: "transform/apply",
      params: { board, op: "freerouting_import", params: { ses: manyPtsSes } },
    });
    expect(rPts.error?.code).toBe(-32602);
    expect(rPts.error?.message).toMatch(/maximum points per wire/i);

    // DoS cap: > 10_000 total segments rejected with -32602
    const wires = Array.from(
      { length: 10_005 },
      (_, i) => `(wire (path F.Cu 1500 0 ${i} 100 ${i}))`,
    ).join("");
    const manyWiresSes = `(session "dos2.ses" (routes (resolution um 10) (network_out (net N1 ${wires}))))`;
    const rWires = handleRequest({
      jsonrpc: "2.0",
      id: 808,
      method: "transform/apply",
      params: { board, op: "freerouting_import", params: { ses: manyWiresSes } },
    });
    expect(rWires.error?.code).toBe(-32602);
    expect(rWires.error?.message).toMatch(/maximum \(10000\)/i);
  });
});
