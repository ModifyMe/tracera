import { describe, expect, test } from "bun:test";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { classifyComponent } from "../src/classify.ts";
import {
  exportGltfDetailed,
  PBR_MATERIALS,
} from "../src/gltf_detailed.ts";
import { earcutPolygon } from "../src/earcut.ts";
import { handleRpcRequest, PLUGIN_MANIFEST } from "../src/index.ts";
import {
  BoardIrV1,
  ComponentIr,
  joinHolesIntoOuter,
  NM_PER_MM,
  PadIr,
  polygonArea2x,
  Pt2,
  regularPolygonCcw,
} from "../src/ir.ts";
import { exportStepDetailed } from "../src/step_detailed.ts";
import {
  escapeHtml,
  escapeJsonForScript,
  exportDetailed3dHtml,
} from "../src/viewer_html.ts";

const mm = (v: number) => Math.round(v * NM_PER_MM);

function makeRectPad(
  id: string,
  xMm: number,
  yMm: number,
  wMm: number,
  hMm: number,
  opts: Partial<PadIr> = {},
): PadIr {
  return {
    id,
    pos: [mm(xMm), mm(yMm)],
    size: [mm(wMm), mm(hMm)],
    rot_mdeg: 0,
    shape: "rect",
    radius_nm: 0,
    hole_type: "none",
    drill_nm: 0,
    slot_nm: null,
    net: "SIG",
    ...opts,
  };
}

function makeRichTestBoard(): BoardIrV1 {
  const components: ComponentIr[] = [
    // 1a. ChipPassive: 0603 Resistor
    {
      refdes: "R1",
      footprint_name: "R_0603",
      value: "10k",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(8), mm(8)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-0.8), mm(-0.4), mm(0.8), mm(0.4)],
      pads: [
        makeRectPad("1", -0.75, 0, 0.7, 0.85, { net: "VCC" }),
        makeRectPad("2", 0.75, 0, 0.7, 0.85, { net: "N1" }),
      ],
    },
    // 1b. ChipPassive: 0805 Ceramic Capacitor (rotated 90 deg)
    {
      refdes: "C1",
      footprint_name: "C_0805",
      value: "10uF",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(12), mm(8)],
      rot_mdeg: 90_000,
      height_nm: null,
      body: [mm(-1.0), mm(-0.625), mm(1.0), mm(0.625)],
      pads: [
        makeRectPad("1", -0.95, 0, 0.9, 1.3, { net: "VCC" }),
        makeRectPad("2", 0.95, 0, 0.9, 1.3, { net: "GND" }),
      ],
    },
    // 1c. ChipPassive: Ferrite Inductor
    {
      refdes: "L1",
      footprint_name: "L_0805_Ferrite",
      value: "10uH",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(16), mm(8)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-1.0), mm(-0.625), mm(1.0), mm(0.625)],
      pads: [
        makeRectPad("1", -0.95, 0, 0.9, 1.3, { net: "SW" }),
        makeRectPad("2", 0.95, 0, 0.9, 1.3, { net: "VOUT" }),
      ],
    },
    // 1d. ChipPassive: SOD-123 Diode with cathode band
    {
      refdes: "D1",
      footprint_name: "SOD-123",
      value: "SS14",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(20), mm(8)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-1.35), mm(-0.8), mm(1.35), mm(0.8)],
      pads: [
        makeRectPad("K", -1.65, 0, 0.9, 1.1, { net: "VOUT" }),
        makeRectPad("A", 1.65, 0, 0.9, 1.1, { net: "GND" }),
      ],
    },
    // 2. ChipLed: 0805 LED with translucent lens
    {
      refdes: "LED1",
      footprint_name: "LED_0805",
      value: "GREEN",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(25), mm(8)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-1.0), mm(-0.625), mm(1.0), mm(0.625)],
      pads: [
        makeRectPad("1", -0.95, 0, 0.9, 1.25, { net: "LED_A" }),
        makeRectPad("2", 0.95, 0, 0.9, 1.25, { net: "GND" }),
      ],
    },
    // 3a. GullwingIc: SOIC-8 on Top (rotated 90 deg)
    {
      refdes: "U1",
      footprint_name: "SOIC-8",
      value: "LM358",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(12), mm(18)],
      rot_mdeg: 90_000,
      height_nm: null,
      body: [mm(-2.0), mm(-2.5), mm(2.0), mm(2.5)],
      pads: [
        makeRectPad("1", -2.7, 1.905, 1.5, 0.6),
        makeRectPad("2", -2.7, 0.635, 1.5, 0.6),
        makeRectPad("3", -2.7, -0.635, 1.5, 0.6),
        makeRectPad("4", -2.7, -1.905, 1.5, 0.6),
        makeRectPad("5", 2.7, -1.905, 1.5, 0.6),
        makeRectPad("6", 2.7, -0.635, 1.5, 0.6),
        makeRectPad("7", 2.7, 0.635, 1.5, 0.6),
        makeRectPad("8", 2.7, 1.905, 1.5, 0.6),
      ],
    },
    // 3b. GullwingIc: LQFP-16 on BOTTOM side (rotated 180 deg)
    {
      refdes: "U2",
      footprint_name: "LQFP-16",
      value: "MCU_BOT",
      mount_type: "smd",
      dnp: false,
      side: "bottom",
      pos: [mm(24), mm(18)],
      rot_mdeg: 180_000,
      height_nm: null,
      body: [mm(-2.5), mm(-2.5), mm(2.5), mm(2.5)],
      pads: [
        makeRectPad("1", -3.3, 1.2, 1.2, 0.45),
        makeRectPad("2", -3.3, 0.4, 1.2, 0.45),
        makeRectPad("3", -3.3, -0.4, 1.2, 0.45),
        makeRectPad("4", -3.3, -1.2, 1.2, 0.45),
        makeRectPad("5", -1.2, -3.3, 0.45, 1.2),
        makeRectPad("6", -0.4, -3.3, 0.45, 1.2),
        makeRectPad("7", 0.4, -3.3, 0.45, 1.2),
        makeRectPad("8", 1.2, -3.3, 0.45, 1.2),
        makeRectPad("9", 3.3, -1.2, 1.2, 0.45),
        makeRectPad("10", 3.3, -0.4, 1.2, 0.45),
        makeRectPad("11", 3.3, 0.4, 1.2, 0.45),
        makeRectPad("12", 3.3, 1.2, 1.2, 0.45),
        makeRectPad("13", 1.2, 3.3, 0.45, 1.2),
        makeRectPad("14", 0.4, 3.3, 0.45, 1.2),
        makeRectPad("15", -0.4, 3.3, 0.45, 1.2),
        makeRectPad("16", -1.2, 3.3, 0.45, 1.2),
      ],
    },
    // 4. LeadlessIc: QFN-16 with central ePad
    {
      refdes: "U3",
      footprint_name: "QFN-16",
      value: "SENSOR",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(34), mm(18)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-2.0), mm(-2.0), mm(2.0), mm(2.0)],
      pads: [
        makeRectPad("1", -1.9, 0.75, 0.7, 0.3),
        makeRectPad("2", -1.9, 0.25, 0.7, 0.3),
        makeRectPad("3", -1.9, -0.25, 0.7, 0.3),
        makeRectPad("4", -1.9, -0.75, 0.7, 0.3),
        makeRectPad("5", 1.9, -0.75, 0.7, 0.3),
        makeRectPad("6", 1.9, -0.25, 0.7, 0.3),
        makeRectPad("7", 1.9, 0.25, 0.7, 0.3),
        makeRectPad("8", 1.9, 0.75, 0.7, 0.3),
        makeRectPad("EP", 0, 0, 2.2, 2.2, { net: "GND" }),
      ],
    },
    // 5. BgaPackage: 4x4 BGA-16
    {
      refdes: "U4",
      footprint_name: "BGA-16_4x4",
      value: "FPGA_MINI",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(45), mm(18)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-2.5), mm(-2.5), mm(2.5), mm(2.5)],
      pads: (() => {
        const rows = ["A", "B", "C", "D"];
        const out: PadIr[] = [];
        for (let r = 0; r < 4; r++) {
          for (let c = 0; c < 4; c++) {
            out.push(
              makeRectPad(
                `${rows[r]}${c + 1}`,
                -1.2 + c * 0.8,
                1.2 - r * 0.8,
                0.4,
                0.4,
                { shape: "circle" },
              ),
            );
          }
        }
        return out;
      })(),
    },
    // 6. ElectrolyticCan
    {
      refdes: "C2",
      footprint_name: "CP_Elec_6.3x7.7",
      value: "100uF",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(58), mm(18)],
      rot_mdeg: 0,
      height_nm: mm(7.7),
      body: [mm(-3.3), mm(-3.3), mm(3.3), mm(3.3)],
      pads: [
        makeRectPad("1", 2.6, 0, 2.4, 1.6, { net: "VCC" }),
        makeRectPad("2", -2.6, 0, 2.4, 1.6, { net: "GND" }),
      ],
    },
    // 7. UsbCReceptacle with PTH shield legs
    {
      refdes: "J1",
      footprint_name: "USB_C_Receptacle_16P",
      value: "USB-C",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(12), mm(34)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-4.47), mm(-3.65), mm(4.47), mm(3.65)],
      pads: [
        makeRectPad("A1", -3.0, 3.1, 0.5, 1.1, { net: "GND" }),
        makeRectPad("A4", -1.5, 3.1, 0.5, 1.1, { net: "VBUS" }),
        makeRectPad("A6", 0.0, 3.1, 0.3, 1.1, { net: "D_P" }),
        makeRectPad("A7", 1.5, 3.1, 0.3, 1.1, { net: "D_N" }),
        makeRectPad("A12", 3.0, 3.1, 0.5, 1.1, { net: "GND" }),
        makeRectPad("S1", -4.32, 2.1, 1.1, 1.8, { hole_type: "pth", drill_nm: mm(0.6), net: "GND" }),
        makeRectPad("S2", 4.32, 2.1, 1.1, 1.8, { hole_type: "pth", drill_nm: mm(0.6), net: "GND" }),
        makeRectPad("S3", -4.32, -2.0, 1.1, 1.8, { hole_type: "pth", drill_nm: mm(0.6), net: "GND" }),
        makeRectPad("S4", 4.32, -2.0, 1.1, 1.8, { hole_type: "pth", drill_nm: mm(0.6), net: "GND" }),
      ],
    },
    // 8a. HeaderJstTerminal: THT 1x4 2.54mm Pin Header
    {
      refdes: "J2",
      footprint_name: "PinHeader_1x04_P2.54mm",
      value: "SWD",
      mount_type: "tht",
      dnp: false,
      side: "top",
      pos: [mm(28), mm(34)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-5.08), mm(-1.27), mm(5.08), mm(1.27)],
      pads: [
        makeRectPad("1", -3.81, 0, 1.7, 1.7, { hole_type: "pth", drill_nm: mm(1.0), net: "VCC" }),
        makeRectPad("2", -1.27, 0, 1.7, 1.7, { hole_type: "pth", drill_nm: mm(1.0), net: "SWDIO" }),
        makeRectPad("3", 1.27, 0, 1.7, 1.7, { hole_type: "pth", drill_nm: mm(1.0), net: "SWCLK" }),
        makeRectPad("4", 3.81, 0, 1.7, 1.7, { hole_type: "pth", drill_nm: mm(1.0), net: "GND" }),
      ],
    },
    // 8b. HeaderJstTerminal: JST-SH 3-pin shrouded
    {
      refdes: "J3",
      footprint_name: "JST_SH_SM03B",
      value: "UART",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(44), mm(34)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-2.5), mm(-2.1), mm(2.5), mm(2.1)],
      pads: [
        makeRectPad("1", -1.0, 2.3, 0.6, 1.2, { net: "TX" }),
        makeRectPad("2", 0.0, 2.3, 0.6, 1.2, { net: "RX" }),
        makeRectPad("3", 1.0, 2.3, 0.6, 1.2, { net: "GND" }),
      ],
    },
    // 9a. TactSwitch
    {
      refdes: "SW1",
      footprint_name: "SW_Tact_6x6",
      value: "RESET",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(58), mm(34)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-3.0), mm(-3.0), mm(3.0), mm(3.0)],
      pads: [
        makeRectPad("1", -3.4, 2.25, 1.4, 1.1, { net: "NRST" }),
        makeRectPad("2", 3.4, 2.25, 1.4, 1.1, { net: "NRST" }),
        makeRectPad("3", -3.4, -2.25, 1.4, 1.1, { net: "GND" }),
        makeRectPad("4", 3.4, -2.25, 1.4, 1.1, { net: "GND" }),
      ],
    },
    // 9b. Crystal
    {
      refdes: "Y1",
      footprint_name: "Crystal_SMD_3225",
      value: "16MHz",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(35), mm(8)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-1.6), mm(-1.25), mm(1.6), mm(1.25)],
      pads: [
        makeRectPad("1", -1.1, -0.8, 1.2, 0.95, { net: "XTAL1" }),
        makeRectPad("2", 1.1, -0.8, 1.2, 0.95, { net: "GND" }),
        makeRectPad("3", 1.1, 0.8, 1.2, 0.95, { net: "XTAL2" }),
        makeRectPad("4", -1.1, 0.8, 1.2, 0.95, { net: "GND" }),
      ],
    },
    // Custom explicit height_nm override
    {
      refdes: "U_CUSTOM",
      footprint_name: "QFN-8_Custom",
      value: "TALL_IC",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(45), mm(8)],
      rot_mdeg: 0,
      height_nm: mm(4.2),
      body: [mm(-1.5), mm(-1.5), mm(1.5), mm(1.5)],
      pads: [
        makeRectPad("1", -1.4, 0.5, 0.6, 0.35),
        makeRectPad("2", -1.4, -0.5, 0.6, 0.35),
        makeRectPad("3", 1.4, -0.5, 0.6, 0.35),
        makeRectPad("4", 1.4, 0.5, 0.6, 0.35),
      ],
    },
    // DNP component -> MUST BE SKIPPED
    {
      refdes: "R_DNP",
      footprint_name: "R_0603",
      value: "DNP",
      mount_type: "smd",
      dnp: true,
      side: "top",
      pos: [mm(55), mm(8)],
      rot_mdeg: 0,
      height_nm: mm(5.0),
      body: [mm(-0.8), mm(-0.4), mm(0.8), mm(0.4)],
      pads: [
        makeRectPad("1", -0.75, 0, 0.7, 0.85, { net: "VCC" }),
        makeRectPad("2", 0.75, 0, 0.7, 0.85, { net: "GND" }),
      ],
    },
    // Unwired Mech -> MUST BE SKIPPED
    {
      refdes: "H1",
      footprint_name: "StandOff_M3",
      value: "MECH",
      mount_type: "mech",
      dnp: false,
      side: "top",
      pos: [mm(60), mm(8)],
      rot_mdeg: 0,
      height_nm: mm(6.0),
      body: [mm(-2.0), mm(-2.0), mm(2.0), mm(2.0)],
      pads: [
        makeRectPad("1", 0, 0, 3.2, 3.2, { hole_type: "npth", drill_nm: mm(3.2), net: null }),
      ],
    },
    // Wired Mech shield -> MUST BE INCLUDED
    {
      refdes: "SH1",
      footprint_name: "Shield_Clip",
      value: "SHIELD",
      mount_type: "mech",
      dnp: false,
      side: "top",
      pos: [mm(66), mm(8)],
      rot_mdeg: 0,
      height_nm: mm(2.0),
      body: [mm(-1.2), mm(-1.2), mm(1.2), mm(1.2)],
      pads: [makeRectPad("1", 0, 0, 1.5, 1.5, { net: "GND" })],
    },
  ];

  return {
    ir_version: 1,
    outline: {
      width_nm: mm(75),
      height_nm: mm(46),
      corner_radius_nm: 0,
      thickness_nm: mm(1.6),
      copper_oz: 1,
      layer_count: 4,
      stackup: "jlcpcb_4l",
      outer: [
        [0, 0],
        [mm(75), 0],
        [mm(75), mm(46)],
        [0, mm(46)],
      ],
      cutouts: [
        // Two interior rectangular cutouts (tests hole-joining + FACE_BOUND)
        [
          [mm(64), mm(24)],
          [mm(70), mm(24)],
          [mm(70), mm(30)],
          [mm(64), mm(30)],
        ],
        [
          [mm(64), mm(34)],
          [mm(70), mm(34)],
          [mm(70), mm(40)],
          [mm(64), mm(40)],
        ],
      ],
    },
    components,
    tracks: [
      { layer: "top", a: [mm(8.75), mm(8)], b: [mm(12), mm(8)], width_nm: mm(0.25), net: "N1" },
      { layer: "bottom", a: [mm(20), mm(18)], b: [mm(28), mm(18)], width_nm: mm(0.25), net: "SIG" },
    ],
    vias: [
      { pos: [mm(3), mm(23)], drill_nm: mm(0.3), outer_dia_nm: mm(0.6), net: "GND", start_layer: "top", end_layer: "bottom" },
      { pos: [mm(3), mm(26)], drill_nm: mm(0.2), outer_dia_nm: mm(0.45), net: "VCC", start_layer: "in1", end_layer: "in2" }, // buried -> skipped on outer copper
    ],
  };
}

/**
 * Decode glTF embedded base64 buffer and verify:
 * 1. Exact f32 POSITION min/max bounds
 * 2. Unit normals aligned with geometric right-hand triangle normals
 * 3. Closed 2-manifold invariant: every undirected edge shared by EXACTLY 2 triangles
 *    with opposite half-edges (u->v and v->u)
 * 4. Positive signed volume (outward normals)
 */
function verifyGltfWatertightAndBounds(gltfJson: string) {
  const doc = JSON.parse(gltfJson);
  expect(doc.asset.version).toBe("2.0");
  expect(doc.materials.length).toBe(12);

  // Decode base64 buffer
  const uri: string = doc.buffers[0].uri;
  expect(uri.startsWith("data:application/octet-stream;base64,")).toBe(true);
  const b64 = uri.slice("data:application/octet-stream;base64,".length);
  const bin = Buffer.from(b64, "base64");
  expect(bin.byteLength).toBe(doc.buffers[0].byteLength);
  expect(bin.byteLength % 4).toBe(0);

  const dv = new DataView(bin.buffer, bin.byteOffset, bin.byteLength);

  // Verify every bufferView alignment & bounds
  for (const bv of doc.bufferViews) {
    expect(bv.byteOffset % 4).toBe(0);
    expect(bv.byteLength % 4).toBe(0);
    expect(bv.byteOffset + bv.byteLength).toBeLessThanOrEqual(bin.byteLength);
  }

  let totalTris = 0;

  for (const prim of doc.meshes[0].primitives) {
    const posAcc = doc.accessors[prim.attributes.POSITION];
    const normAcc = doc.accessors[prim.attributes.NORMAL];
    const idxAcc = doc.accessors[prim.indices];

    const posBv = doc.bufferViews[posAcc.bufferView];
    const normBv = doc.bufferViews[normAcc.bufferView];
    const idxBv = doc.bufferViews[idxAcc.bufferView];

    expect(posAcc.type).toBe("VEC3");
    expect(posAcc.componentType).toBe(5126);
    expect(normAcc.count).toBe(posAcc.count);
    expect(idxAcc.type).toBe("SCALAR");
    expect(idxAcc.componentType).toBe(5125);
    expect(idxAcc.count % 3).toBe(0);

    // Read vertices & check exact f32 min/max
    const verts: [number, number, number][] = [];
    const norms: [number, number, number][] = [];
    const min = [Infinity, Infinity, Infinity];
    const max = [-Infinity, -Infinity, -Infinity];

    for (let i = 0; i < posAcc.count; i++) {
      const x = dv.getFloat32(posBv.byteOffset + i * 12, true);
      const y = dv.getFloat32(posBv.byteOffset + i * 12 + 4, true);
      const z = dv.getFloat32(posBv.byteOffset + i * 12 + 8, true);
      expect(Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(z)).toBe(true);
      verts.push([x, y, z]);
      if (x < min[0]) min[0] = x;
      if (y < min[1]) min[1] = y;
      if (z < min[2]) min[2] = z;
      if (x > max[0]) max[0] = x;
      if (y > max[1]) max[1] = y;
      if (z > max[2]) max[2] = z;

      const nx = dv.getFloat32(normBv.byteOffset + i * 12, true);
      const ny = dv.getFloat32(normBv.byteOffset + i * 12 + 4, true);
      const nz = dv.getFloat32(normBv.byteOffset + i * 12 + 8, true);
      const nLen = Math.hypot(nx, ny, nz);
      expect(Math.abs(nLen - 1)).toBeLessThan(1e-4);
      norms.push([nx, ny, nz]);
    }

    // Exact f32 min/max bounds equality
    for (let k = 0; k < 3; k++) {
      expect(Math.fround(posAcc.min[k])).toBe(min[k]);
      expect(Math.fround(posAcc.max[k])).toBe(max[k]);
    }

    // Check closed 2-manifold edge incidence & outward signed volume
    const halfEdgeCounts = new Map<string, number>();
    const undirEdgeCounts = new Map<string, number>();
    let signedVol6 = 0;

    const vKey = (v: [number, number, number]) => `${v[0]},${v[1]},${v[2]}`;

    for (let t = 0; t < idxAcc.count; t += 3) {
      const i0 = dv.getUint32(idxBv.byteOffset + t * 4, true);
      const i1 = dv.getUint32(idxBv.byteOffset + (t + 1) * 4, true);
      const i2 = dv.getUint32(idxBv.byteOffset + (t + 2) * 4, true);
      expect(i0).toBeLessThan(posAcc.count);
      expect(i1).toBeLessThan(posAcc.count);
      expect(i2).toBeLessThan(posAcc.count);

      const a = verts[i0];
      const b = verts[i1];
      const c = verts[i2];

      // Geometric normal aligns with stored vertex normal
      const abx = b[0] - a[0], aby = b[1] - a[1], abz = b[2] - a[2];
      const acx = c[0] - a[0], acy = c[1] - a[1], acz = c[2] - a[2];
      const cx = aby * acz - abz * acy;
      const cy = abz * acx - abx * acz;
      const cz = abx * acy - aby * acx;
      const area2 = Math.hypot(cx, cy, cz);
      if (area2 > 1e-14) {
        const dot = (cx * norms[i0][0] + cy * norms[i0][1] + cz * norms[i0][2]) / area2;
        expect(dot).toBeGreaterThan(0.99);
      }

      // Signed volume contribution: a · (b × c)
      signedVol6 +=
        a[0] * (b[1] * c[2] - b[2] * c[1]) +
        a[1] * (b[2] * c[0] - b[0] * c[2]) +
        a[2] * (b[0] * c[1] - b[1] * c[0]);

      const ks = [vKey(a), vKey(b), vKey(c)];
      for (let e = 0; e < 3; e++) {
        const u = ks[e];
        const v = ks[(e + 1) % 3];
        const he = `${u}|${v}`;
        halfEdgeCounts.set(he, (halfEdgeCounts.get(he) ?? 0) + 1);
        const ue = u < v ? `${u}<>${v}` : `${v}<>${u}`;
        undirEdgeCounts.set(ue, (undirEdgeCounts.get(ue) ?? 0) + 1);
      }
      totalTris++;
    }

    // Closed 2-manifold assertion: every undirected edge shared by EXACTLY 2 triangles
    // with 1 forward half-edge and 1 reverse half-edge
    for (const [ue, count] of undirEdgeCounts.entries()) {
      expect(count).toBe(2);
      const [u, v] = ue.split("<>");
      expect(halfEdgeCounts.get(`${u}|${v}`)).toBe(1);
      expect(halfEdgeCounts.get(`${v}|${u}`)).toBe(1);
    }

    // Strictly positive signed volume (outward normals!)
    expect(signedVol6).toBeGreaterThan(0);
  }

  return { doc, totalTris };
}

/**
 * Parse ISO-10303-21 STEP AP214 entities and verify for EVERY MANIFOLD_SOLID_BREP:
 * 1. Euler invariant `V - E + F = 2` (holds for both simple prisms and cutout prisms with FACE_BOUND)
 * 2. Every EDGE_CURVE in every CLOSED_SHELL is shared by EXACTLY 2 ORIENTED_EDGEs: one .T. and one .F.
 */
function verifyStepClosedShells(stepText: string) {
  expect(stepText.startsWith("ISO-10303-21;")).toBe(true);
  expect(stepText.trimEnd().endsWith("END-ISO-10303-21;")).toBe(true);
  expect(stepText).toContain("AUTOMOTIVE_DESIGN");
  expect(stepText).toContain("1980-01-01T00:00:00");
  expect(stepText).not.toContain("NaN");
  expect(stepText).not.toContain("Infinity");
  expect(stepText).not.toContain("-0.0");

  const entities = new Map<number, string>();
  for (const line of stepText.split("\n")) {
    const m = /^#(\d+)\s*=\s*(.+);$/.exec(line.trim());
    if (m) {
      entities.set(Number(m[1]), m[2]);
    }
  }

  const refsOf = (s: string): number[] => {
    const out: number[] = [];
    for (const m of s.matchAll(/#(\d+)/g)) out.push(Number(m[1]));
    return out;
  };

  const solidNames: string[] = [];

  for (const [, body] of entities) {
    const sm = /^MANIFOLD_SOLID_BREP\('([^']*)',#(\d+)\)$/.exec(body);
    if (!sm) continue;
    const solidName = sm[1];
    const shellId = Number(sm[2]);
    solidNames.push(solidName);

    const shellEntity = entities.get(shellId);
    expect(shellEntity?.startsWith("CLOSED_SHELL(")).toBe(true);
    const faceIds = refsOf(shellEntity!);

    const vertices = new Set<number>();
    const edgeOrientations = new Map<number, { t: number; f: number }>();

    for (const faceId of faceIds) {
      const faceEntity = entities.get(faceId)!;
      expect(faceEntity.startsWith("ADVANCED_FACE(")).toBe(true);
      // Extract bound list inside first (...) after ''
      const bm = /ADVANCED_FACE\('',\(([^)]+)\),#(\d+),\.T\.\)/.exec(faceEntity);
      expect(bm).not.toBeNull();
      const boundIds = refsOf(bm![1]);

      for (const boundId of boundIds) {
        const boundEntity = entities.get(boundId)!;
        const loopIds = refsOf(boundEntity);
        expect(loopIds.length).toBe(1);
        const loopEntity = entities.get(loopIds[0])!;
        expect(loopEntity.startsWith("EDGE_LOOP(")).toBe(true);
        const oeIds = refsOf(loopEntity);

        for (const oeId of oeIds) {
          const oeEntity = entities.get(oeId)!;
          const oem = /ORIENTED_EDGE\('',\*,\*,#(\d+),\.(T|F)\.\)/.exec(oeEntity);
          expect(oem).not.toBeNull();
          const ecId = Number(oem![1]);
          const isT = oem![2] === "T";

          const cur = edgeOrientations.get(ecId) ?? { t: 0, f: 0 };
          if (isT) cur.t++;
          else cur.f++;
          edgeOrientations.set(ecId, cur);

          const ecEntity = entities.get(ecId)!;
          const ecm = /EDGE_CURVE\('',#(\d+),#(\d+),#(\d+),\.T\.\)/.exec(ecEntity);
          expect(ecm).not.toBeNull();
          vertices.add(Number(ecm![1]));
          vertices.add(Number(ecm![2]));
        }
      }
    }

    const V = vertices.size;
    const E = edgeOrientations.size;
    const F = faceIds.length;

    // Euler invariant for closed extruded B-Rep shells (including FACE_BOUND cutouts)
    expect(V - E + F).toBe(2);

    // Every edge shared by exactly 2 faces with opposite orientation (.T. and .F.)
    for (const [, counts] of edgeOrientations) {
      expect(counts.t).toBe(1);
      expect(counts.f).toBe(1);
    }
  }

  expect(solidNames.length).toBeGreaterThan(0);
  return { solidNames, entityCount: entities.size };
}

describe("tracera-plugin-3d", () => {
  test("manifest file matches schema_version 1 specification and --manifest CLI", async () => {
    const manifestPath = resolve(import.meta.dir, "..", "tracera-plugin.json");
    const diskManifest = JSON.parse(readFileSync(manifestPath, "utf8"));
    expect(diskManifest.schema_version).toBe(1);
    expect(diskManifest.name).toBe("3d");
    expect(diskManifest.version).toBe("1.0.0");
    expect(diskManifest.protocol).toBe("jsonrpc-2.0-stdio");
    expect(diskManifest.command).toEqual(["bun", "run", "src/index.ts"]);
    expect(diskManifest.capabilities).toEqual(["export", "model3d"]);
    expect(diskManifest.export_formats).toEqual(["gltf-detailed", "step-detailed", "3d-html"]);
    expect(diskManifest.timeout_ms).toBe(10000);
    expect(diskManifest.permissions).toEqual({ network: false, offline_cache: true });
    expect(diskManifest).toEqual(PLUGIN_MANIFEST);

    const entryPath = resolve(import.meta.dir, "..", "src", "index.ts");
    const proc = Bun.spawn([process.execPath, "run", entryPath, "--manifest"], {
      stdout: "pipe",
      stderr: "pipe",
    });
    const out = await new Response(proc.stdout).text();
    const exitCode = await proc.exited;
    expect(exitCode).toBe(0);
    expect(JSON.parse(out)).toEqual(diskManifest);
  });

  test("glTF detailed exporter emits 12 PBR materials, all 9 closed 2-manifold archetypes, exact f32 bounds, Top/Bottom sides, and THT pins", () => {
    const board = makeRichTestBoard();
    const res = exportGltfDetailed(board);

    // DNP (R_DNP) and unwired Mech (H1) skipped; wired Mech (SH1) included -> 17 of 19 components
    expect(res.stats.skipped_count).toBe(2);
    expect(res.stats.component_count).toBe(17);

    // Every single archetype represented
    expect(res.stats.archetypes["ChipPassive"]).toBe(4);
    expect(res.stats.archetypes["ChipLed"]).toBe(1);
    expect(res.stats.archetypes["GullwingIc"]).toBe(2);
    expect(res.stats.archetypes["LeadlessIc"]).toBe(3); // U3 + U_CUSTOM + wired SH1
    expect(res.stats.archetypes["BgaPackage"]).toBe(1);
    expect(res.stats.archetypes["ElectrolyticCan"]).toBe(1);
    expect(res.stats.archetypes["UsbCReceptacle"]).toBe(1);
    expect(res.stats.archetypes["HeaderJstTerminal"]).toBe(2);
    expect(res.stats.archetypes["TactSwitch"]).toBe(1);
    expect(res.stats.archetypes["Crystal"]).toBe(1);

    const { doc, totalTris } = verifyGltfWatertightAndBounds(res.gltf);
    expect(totalTris).toBe(res.stats.triangle_count);

    // Verify all 12 PBR material names & translucent Led_Lens BLEND
    const matNames = doc.materials.map((m: { name: string }) => m.name);
    expect(matNames).toEqual(PBR_MATERIALS.map((m) => m.name));
    const ledMat = doc.materials.find((m: { name: string }) => m.name === "Led_Lens");
    expect(ledMat.alphaMode).toBe("BLEND");
    expect(ledMat.pbrMetallicRoughness.baseColorFactor[3]).toBeLessThan(1.0);

    // Verify all 12 materials were actually emitted as primitives on this rich board
    expect(doc.meshes[0].primitives.length).toBe(12);

    // Verify THT Gold_Pin extends -3.0 mm below bottom board surface (-0.8 - 0.035 - 3.0 = -3.835 mm = -0.003835 m)
    const goldPrim = doc.meshes[0].primitives.find((p: { material: number }) => p.material === 7);
    expect(goldPrim).toBeDefined();
    const goldPosAcc = doc.accessors[goldPrim.attributes.POSITION];
    expect(goldPosAcc.min[2]).toBeCloseTo(-0.003835, 5);
    expect(goldPosAcc.max[2]).toBeCloseTo(0.009335, 5); // 0.8 + 0.035 + 8.5 mm = 9.335 mm

    // Verify Bottom component (U2 LQFP-16) extends below bottom copper (-0.835 - 1.6 = -2.435 mm)
    const icPrim = doc.meshes[0].primitives.find((p: { material: number }) => p.material === 2);
    const icPosAcc = doc.accessors[icPrim.attributes.POSITION];
    expect(icPosAcc.min[2]).toBeLessThan(-0.0023);
    // And U_CUSTOM (height_nm = 4.2 mm) reaches 0.8 + 0.035 + 4.2 = 5.035 mm
    expect(icPosAcc.max[2]).toBeCloseTo(0.005035, 5);
  });

  test("STEP AP214 detailed exporter satisfies CLOSED_SHELL Euler invariant V-E+F=2, cutouts, 16-gon cans, stepped solids, and -2.5 mm THT keepouts", () => {
    const board = makeRichTestBoard();
    const res = exportStepDetailed(board);

    expect(res.stats.skipped_count).toBe(2);
    expect(res.stats.component_count).toBe(17);
    expect(res.stats.tht_keepout_count).toBe(2); // J1 (USB-C PTH shield legs) + J2 (THT pin header)

    const { solidNames } = verifyStepClosedShells(res.step);
    expect(solidNames.length).toBe(res.stats.solid_count);

    // Verify specific detailed mechanical solids
    expect(solidNames).toContain("PCB_Substrate");
    expect(solidNames).toContain("C2_Baseplate");
    expect(solidNames).toContain("C2_Can_16gon");
    expect(solidNames).toContain("SW1_Switch_Base");
    expect(solidNames).toContain("SW1_Switch_Actuator_16gon");
    expect(solidNames).toContain("J2_Header_Base");
    expect(solidNames).toContain("J2_Header_Upper");
    expect(solidNames).toContain("J2_THT_PinTail_Keepout");
    expect(solidNames).toContain("J1_USBC_Footprint");
    expect(solidNames).toContain("J1_USBC_Shell");
    expect(solidNames).toContain("J1_THT_PinTail_Keepout");

    // Verify PCB_Substrate contains 4 FACE_BOUND interior hole bounds (2 cutouts x top+bottom)
    const faceBoundMatches = res.step.match(/FACE_BOUND\('',#/g) ?? [];
    expect(faceBoundMatches.length).toBe(4);

    // Verify DNP & unwired Mech are excluded
    expect(solidNames.some((n) => n.startsWith("R_DNP"))).toBe(false);
    expect(solidNames.some((n) => n.startsWith("H1_"))).toBe(false);
    // Wired Mech included
    expect(solidNames.some((n) => n.startsWith("SH1_"))).toBe(true);

    // Verify -2.5 mm THT pin-tail keepout Z coordinate (-0.8 - 2.5 = -3.3 mm)
    expect(res.step).toContain(",-3.3)");
  });

  test("JSON-RPC handlers: plugin/info, model3d/resolve_batch, export/generate, and error codes", () => {
    const board = makeRichTestBoard();

    // 1. plugin/info
    const infoResp = handleRpcRequest({
      jsonrpc: "2.0",
      id: 1,
      method: "plugin/info",
    });
    expect("result" in infoResp).toBe(true);
    if ("result" in infoResp) {
      const r = infoResp.result as Record<string, unknown>;
      expect(r.name).toBe("3d");
      expect((r.materials as string[]).length).toBe(12);
      expect((r.archetypes as string[]).length).toBe(11);
    }

    // 2. model3d/resolve_batch with explicit queries
    const batchResp = handleRpcRequest({
      jsonrpc: "2.0",
      id: 2,
      method: "model3d/resolve_batch",
      params: {
        board_thickness_nm: mm(1.6),
        queries: [
          { key: "J1", footprint: "USB_C_Receptacle", body_w_nm: mm(8.94), body_h_nm: mm(7.3) },
          { key: "C2", footprint: "CP_Elec_6.3x7.7", body_w_nm: mm(6.6), body_h_nm: mm(6.6), height_nm: mm(7.7) },
          { key: "J2", footprint: "PinHeader_1x04", body_w_nm: mm(10.16), body_h_nm: mm(2.54), mount_type: "tht" },
          { key: "U2", footprint: "LQFP-16", body_w_nm: mm(5.0), body_h_nm: mm(5.0), side: "bottom" },
        ],
      },
    });
    expect("result" in batchResp).toBe(true);
    if ("result" in batchResp) {
      const r = batchResp.result as {
        models: Record<string, { archetype: string; height_nm: number; has_tht_tail: boolean }>;
        summary: {
          component_count: number;
          max_top_height_nm: number;
          max_bottom_height_nm: number;
          total_z_envelope_nm: number;
        };
      };
      expect(Object.keys(r.models)).toEqual(["C2", "J1", "J2", "U2"]); // sorted deterministically
      expect(r.models["J1"].archetype).toBe("UsbCReceptacle");
      expect(r.models["J1"].height_nm).toBe(mm(3.2));
      expect(r.models["C2"].archetype).toBe("ElectrolyticCan");
      expect(r.models["C2"].height_nm).toBe(mm(7.7));
      expect(r.models["J2"].archetype).toBe("HeaderJstTerminal");
      expect(r.models["J2"].has_tht_tail).toBe(true);
      expect(r.models["U2"].archetype).toBe("GullwingIc");
      expect(r.summary.component_count).toBe(4);
      expect(r.summary.max_top_height_nm).toBe(mm(8.5));
      expect(r.summary.max_bottom_height_nm).toBe(mm(2.5)); // J2 THT tail (2.5 mm) > U2 (1.6 mm)
      expect(r.summary.total_z_envelope_nm).toBe(mm(1.6) + 2 * 35_000 + mm(8.5) + mm(2.5));
    }

    // 3. export/generate gltf-detailed & step-detailed
    const gltfResp = handleRpcRequest({
      jsonrpc: "2.0",
      id: 3,
      method: "export/generate",
      params: { format: "gltf-detailed", board },
    });
    expect("result" in gltfResp).toBe(true);
    if ("result" in gltfResp) {
      const r = gltfResp.result as { files: { rel_path: string; content_b64: string; byte_length: number }[] };
      expect(r.files.length).toBe(1);
      expect(r.files[0].rel_path).toBe("board_detailed.gltf");
      const decoded = Buffer.from(r.files[0].content_b64, "base64").toString("utf8");
      expect(Buffer.byteLength(decoded, "utf8")).toBe(r.files[0].byte_length);
      verifyGltfWatertightAndBounds(decoded);
    }

    const stepResp = handleRpcRequest({
      jsonrpc: "2.0",
      id: 4,
      method: "export/generate",
      params: { format: "step-detailed", board },
    });
    expect("result" in stepResp).toBe(true);
    if ("result" in stepResp) {
      const r = stepResp.result as { files: { rel_path: string; content_b64: string; byte_length: number }[] };
      expect(r.files.length).toBe(1);
      expect(r.files[0].rel_path).toBe("board_detailed.step");
      const decoded = Buffer.from(r.files[0].content_b64, "base64").toString("utf8");
      expect(Buffer.byteLength(decoded, "utf8")).toBe(r.files[0].byte_length);
      verifyStepClosedShells(decoded);
    }

    // 4. Error handling
    const badMethod = handleRpcRequest({ jsonrpc: "2.0", id: 5, method: "nope/unknown" });
    expect("error" in badMethod && badMethod.error.code === -32601).toBe(true);

    const badFmt = handleRpcRequest({
      jsonrpc: "2.0",
      id: 6,
      method: "export/generate",
      params: { format: "obj", board },
    });
    expect("error" in badFmt && badFmt.error.code === -32602).toBe(true);
  });

  test("stdio NDJSON subprocess end-to-end execution", async () => {
    const board = makeRichTestBoard();
    const entryPath = resolve(import.meta.dir, "..", "src", "index.ts");
    const reqLines = [
      JSON.stringify({ jsonrpc: "2.0", id: "info-1", method: "plugin/info" }),
      JSON.stringify({ jsonrpc: "2.0", id: "batch-1", method: "model3d/resolve_batch", params: { board } }),
      JSON.stringify({ jsonrpc: "2.0", id: "step-1", method: "export/generate", params: { format: "step-detailed", board } }),
      JSON.stringify({ jsonrpc: "2.0", id: "html-1", method: "export/generate", params: { format: "3d-html", board } }),
    ].join("\n") + "\n";

    const proc = Bun.spawn([process.execPath, "run", entryPath], {
      stdin: new Blob([reqLines]),
      stdout: "pipe",
      stderr: "pipe",
    });
    const stdout = await new Response(proc.stdout).text();
    const stderr = await new Response(proc.stderr).text();
    const code = await proc.exited;

    expect(code).toBe(0);
    expect(stderr).toBe("");
    const lines = stdout.trim().split("\n");
    expect(lines.length).toBe(4);

    const r0 = JSON.parse(lines[0]);
    const r1 = JSON.parse(lines[1]);
    const r2 = JSON.parse(lines[2]);
    const r3 = JSON.parse(lines[3]);
    expect(r0.id).toBe("info-1");
    expect(r0.result.name).toBe("3d");
    expect(r0.result.export_formats).toEqual(["gltf-detailed", "step-detailed", "3d-html"]);
    expect(r1.id).toBe("batch-1");
    expect(r1.result.summary.component_count).toBe(17);
    expect(r2.id).toBe("step-1");
    expect(r2.result.files[0].rel_path).toBe("board_detailed.step");
    expect(r3.id).toBe("html-1");
    expect(r3.result.files[0].rel_path).toBe("board_3d.html");
  });

  test("byte-for-byte determinism across repeated runs and shuffled component order", () => {
    const boardA = makeRichTestBoard();
    const boardB = makeRichTestBoard();
    boardB.components = [...(boardB.components ?? [])].reverse();

    const gltf1 = exportGltfDetailed(boardA).gltf;
    const gltf2 = exportGltfDetailed(boardB).gltf;
    expect(gltf1).toBe(gltf2);

    const step1 = exportStepDetailed(boardA).step;
    const step2 = exportStepDetailed(boardB).step;
    expect(step1).toBe(step2);

    const batch1 = JSON.stringify(
      handleRpcRequest({ jsonrpc: "2.0", id: 1, method: "model3d/resolve_batch", params: { board: boardA } }),
    );
    const batch2 = JSON.stringify(
      handleRpcRequest({ jsonrpc: "2.0", id: 1, method: "model3d/resolve_batch", params: { board: boardB } }),
    );
    expect(batch1).toBe(batch2);
  });

  test("bottom-side placement of all 9 archetypes, 45 deg rotation, screw terminal, and concave L-shaped outline + cutout remain strictly watertight", () => {
    const board: BoardIrV1 = {
      ir_version: 1,
      outline: {
        width_nm: mm(80),
        height_nm: mm(60),
        thickness_nm: mm(1.6),
        // Intentionally CW L-shaped outer outline to verify CCW normalization
        outer: [
          [0, 0],
          [0, mm(60)],
          [mm(45), mm(60)],
          [mm(45), mm(35)],
          [mm(80), mm(35)],
          [mm(80), 0],
        ],
        // Concave L-shaped interior cutout
        cutouts: [
          [
            [mm(55), mm(5)],
            [mm(75), mm(5)],
            [mm(75), mm(12)],
            [mm(65), mm(12)],
            [mm(65), mm(25)],
            [mm(55), mm(25)],
          ],
        ],
      },
      components: [
        {
          refdes: "R_BOT",
          footprint_name: "R_0402",
          value: "1k",
          mount_type: "smd",
          dnp: false,
          side: "bottom",
          pos: [mm(8), mm(10)],
          rot_mdeg: 45_000,
          body: [mm(-0.5), mm(-0.25), mm(0.5), mm(0.25)],
          pads: [makeRectPad("1", -0.5, 0, 0.5, 0.5), makeRectPad("2", 0.5, 0, 0.5, 0.5)],
        },
        {
          refdes: "LED_BOT",
          footprint_name: "LED_0603",
          value: "RED",
          mount_type: "smd",
          dnp: false,
          side: "bottom",
          pos: [mm(14), mm(10)],
          rot_mdeg: 90_000,
          body: [mm(-0.8), mm(-0.4), mm(0.8), mm(0.4)],
          pads: [makeRectPad("1", -0.75, 0, 0.7, 0.8), makeRectPad("2", 0.75, 0, 0.7, 0.8)],
        },
        {
          refdes: "Q_DPAK_BOT",
          footprint_name: "DPAK_TO-252",
          value: "MOSFET",
          mount_type: "smd",
          dnp: false,
          side: "bottom",
          pos: [mm(24), mm(12)],
          rot_mdeg: 270_000,
          body: [mm(-3.3), mm(-3.0), mm(3.3), mm(3.0)],
          pads: [
            makeRectPad("1", -2.3, -4.6, 1.2, 2.2),
            makeRectPad("2", 0, 3.6, 5.4, 3.2),
            makeRectPad("3", 2.3, -4.6, 1.2, 2.2),
          ],
        },
        {
          refdes: "U_QFN_BOT",
          footprint_name: "DFN-8",
          value: "DRV",
          mount_type: "smd",
          dnp: false,
          side: "bottom",
          pos: [mm(36), mm(12)],
          rot_mdeg: 180_000,
          body: [mm(-1.5), mm(-1.5), mm(1.5), mm(1.5)],
          pads: [
            makeRectPad("1", -1.4, 0.6, 0.6, 0.3),
            makeRectPad("2", -1.4, -0.6, 0.6, 0.3),
            makeRectPad("3", 1.4, -0.6, 0.6, 0.3),
            makeRectPad("4", 1.4, 0.6, 0.6, 0.3),
          ],
        },
        {
          refdes: "U_BGA_BOT",
          footprint_name: "WLCSP-9_BGA",
          value: "PMIC",
          mount_type: "smd",
          dnp: false,
          side: "bottom",
          pos: [mm(45), mm(12)],
          rot_mdeg: 0,
          body: [mm(-1.2), mm(-1.2), mm(1.2), mm(1.2)],
          pads: [
            makeRectPad("A1", -0.5, 0.5, 0.25, 0.25, { shape: "circle" }),
            makeRectPad("A2", 0.5, 0.5, 0.25, 0.25, { shape: "circle" }),
            makeRectPad("B1", -0.5, -0.5, 0.25, 0.25, { shape: "circle" }),
            makeRectPad("B2", 0.5, -0.5, 0.25, 0.25, { shape: "circle" }),
          ],
        },
        {
          refdes: "C_ELEC_BOT",
          footprint_name: "CP_Elec_5x5.4",
          value: "47uF",
          mount_type: "smd",
          dnp: false,
          side: "bottom",
          pos: [mm(10), mm(26)],
          rot_mdeg: 90_000,
          body: [mm(-2.65), mm(-2.65), mm(2.65), mm(2.65)],
          pads: [makeRectPad("1", 2.0, 0, 1.8, 1.4), makeRectPad("2", -2.0, 0, 1.8, 1.4)],
        },
        {
          refdes: "J_USBC_BOT",
          footprint_name: "USB_C_Receptacle",
          value: "USB-C",
          mount_type: "smd",
          dnp: false,
          side: "bottom",
          pos: [mm(24), mm(26)],
          rot_mdeg: 90_000,
          body: [mm(-4.47), mm(-3.65), mm(4.47), mm(3.65)],
          pads: [
            makeRectPad("A1", -2.5, 3.0, 0.5, 1.0),
            makeRectPad("A12", 2.5, 3.0, 0.5, 1.0),
          ],
        },
        {
          refdes: "J_TB_BOT",
          footprint_name: "Screw_Terminal_1x02",
          value: "PWR_IN",
          mount_type: "tht",
          dnp: false,
          side: "bottom",
          pos: [mm(14), mm(46)],
          rot_mdeg: 0,
          body: [mm(-5.0), mm(-3.5), mm(5.0), mm(3.5)],
          pads: [
            makeRectPad("1", -2.5, 0, 2.2, 2.2, { hole_type: "pth", drill_nm: mm(1.3), net: "VIN" }),
            makeRectPad("2", 2.5, 0, 2.2, 2.2, { hole_type: "pth", drill_nm: mm(1.3), net: "GND" }),
          ],
        },
        {
          refdes: "SW_BOT",
          footprint_name: "SW_Tact_4x4",
          value: "BOOT",
          mount_type: "smd",
          dnp: false,
          side: "bottom",
          pos: [mm(30), mm(46)],
          rot_mdeg: 45_000,
          body: [mm(-2.0), mm(-2.0), mm(2.0), mm(2.0)],
          pads: [
            makeRectPad("1", -2.3, 1.4, 1.0, 0.8),
            makeRectPad("2", 2.3, 1.4, 1.0, 0.8),
            makeRectPad("3", -2.3, -1.4, 1.0, 0.8),
            makeRectPad("4", 2.3, -1.4, 1.0, 0.8),
          ],
        },
        {
          refdes: "Y_BOT",
          footprint_name: "Crystal_2016",
          value: "32MHz",
          mount_type: "smd",
          dnp: false,
          side: "bottom",
          pos: [mm(38), mm(46)],
          rot_mdeg: 0,
          body: [mm(-1.0), mm(-0.8), mm(1.0), mm(0.8)],
          pads: [
            makeRectPad("1", -0.65, -0.5, 0.65, 0.55),
            makeRectPad("2", 0.65, -0.5, 0.65, 0.55),
            makeRectPad("3", 0.65, 0.5, 0.65, 0.55),
            makeRectPad("4", -0.65, 0.5, 0.65, 0.55),
          ],
        },
      ],
    };

    const gltfRes = exportGltfDetailed(board);
    verifyGltfWatertightAndBounds(gltfRes.gltf);

    const stepRes = exportStepDetailed(board);
    const { solidNames } = verifyStepClosedShells(stepRes.step);
    expect(solidNames).toContain("J_TB_BOT_THT_PinTail_Keepout");
    // Bottom-mounted THT screw terminal pin-tail protrudes +2.5 mm ABOVE top surface (+0.8 + 2.5 = 3.3 mm)
    expect(stepRes.step).toContain(",3.3)");
  });

  test("USB-C receptacle emits thick-walled hollow cavity with enclosed black mid-tongue", () => {
    const board: BoardIrV1 = {
      ir_version: 1,
      outline: {
        width_nm: mm(20),
        height_nm: mm(20),
        thickness_nm: mm(1.6),
        outer: [[0, 0], [mm(20), 0], [mm(20), mm(20)], [0, mm(20)]],
        cutouts: [],
      },
      components: [
        {
          refdes: "J1",
          footprint_name: "USB_C_Receptacle",
          value: "USB-C",
          mount_type: "smd",
          dnp: false,
          side: "top",
          pos: [mm(10), mm(10)],
          rot_mdeg: 0,
          body: [mm(-4.47), mm(-3.65), mm(4.47), mm(3.65)],
          pads: [
            makeRectPad("A1", -3.0, 3.1, 0.5, 1.0),
            makeRectPad("A12", 3.0, 3.1, 0.5, 1.0),
          ],
        },
      ],
    };

    const res = exportGltfDetailed(board, { include_copper: false });
    const { doc } = verifyGltfWatertightAndBounds(res.gltf);

    // Metal_Silver (mat 4): hollow 8-gon shell (60 tris) + 4 shield legs (48 tris) = 108 tris
    const silverPrim = doc.meshes[0].primitives.find((p: { material: number }) => p.material === 4);
    expect(silverPrim).toBeDefined();
    expect(doc.accessors[silverPrim.indices].count / 3).toBeGreaterThanOrEqual(60);

    // Plastic_Black (mat 6): mid-tongue strictly enclosed inside Metal_Silver XY & Z bounds
    const blackPrim = doc.meshes[0].primitives.find((p: { material: number }) => p.material === 6);
    expect(blackPrim).toBeDefined();
    const sPos = doc.accessors[silverPrim.attributes.POSITION];
    const bPos = doc.accessors[blackPrim.attributes.POSITION];
    expect(bPos.min[0]).toBeGreaterThan(sPos.min[0]);
    expect(bPos.max[0]).toBeLessThan(sPos.max[0]);
    expect(bPos.min[1]).toBeGreaterThan(sPos.min[1]);
    expect(bPos.max[1]).toBeLessThan(sPos.max[1]);
    expect(bPos.min[2]).toBeGreaterThan(sPos.min[2]);
    expect(bPos.max[2]).toBeLessThan(sPos.max[2]);
  });

  test("persistent streaming NDJSON mode flushes responses per line before stdin EOF", async () => {
    const manifestPath = resolve(import.meta.dir, "..", "tracera-plugin.json");
    const diskManifest = JSON.parse(readFileSync(manifestPath, "utf8"));
    expect(diskManifest.persistent).toBe(true);

    const entryPath = resolve(import.meta.dir, "..", "src", "index.ts");
    const proc = Bun.spawn([process.execPath, "run", entryPath], {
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
      proc.stdin.write(JSON.stringify({ jsonrpc: "2.0", id, method: "plugin/info", params: {} }) + "\n");
      proc.stdin.flush();
      const resp = JSON.parse(await readLine());
      expect(resp.jsonrpc).toBe("2.0");
      expect(resp.id).toBe(id);
      expect(resp.result.name).toBe("3d");
    }
    proc.stdin.end();
    expect(await proc.exited).toBe(0);
  });

  test("ESP32-S3-WROOM-1 (with PTH thermal vias), SMD QFN with thermal vias, Bosch LGA, SMD JST/GH with PTH shield pegs, and flat motor/solder pads never sprout 8.5 mm gold pin spikes", () => {
    // 1. ESP32-S3-WROOM-1 with 41 SMD pads + 12 PTH thermal vias
    const wroomPads: PadIr[] = [];
    for (let i = 0; i < 14; i++) {
      wroomPads.push(makeRectPad(`${i + 1}`, -8.7, 7.0 - i * 1.27, 1.5, 0.9, { net: `IO${i}` }));
      wroomPads.push(makeRectPad(`${i + 28}`, 8.7, -9.5 + i * 1.27, 1.5, 0.9, { net: `IO${i + 20}` }));
    }
    for (let i = 0; i < 12; i++) {
      wroomPads.push(makeRectPad(`${i + 15}`, -7.0 + i * 1.27, -12.4, 0.9, 1.5, { net: `IO${i + 14}` }));
    }
    wroomPads.push(makeRectPad("41", 0, -2.0, 3.9, 3.9, { net: "GND" }));
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 4; c++) {
        wroomPads.push(
          makeRectPad("41", -1.5 + c * 1.0, -3.0 + r * 1.0, 0.7, 0.7, {
            hole_type: "pth",
            drill_nm: mm(0.35),
            shape: "circle",
            net: "GND",
          }),
        );
      }
    }
    const wroomComp: ComponentIr = {
      refdes: "U1",
      footprint_name: "ESP32-S3-WROOM-1",
      value: "ESP32-S3-WROOM-1-N16R8",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(20), mm(20)],
      rot_mdeg: 0,
      height_nm: null,
      body: [mm(-9.0), mm(-12.75), mm(9.0), mm(12.75)],
      pads: wroomPads,
    };

    // 2. SMD QFN with 9 PTH thermal vias in ePad
    const qfnPads: PadIr[] = [
      makeRectPad("1", -2.0, 0.75, 0.7, 0.3, { net: "N1" }),
      makeRectPad("2", -2.0, 0.25, 0.7, 0.3, { net: "N2" }),
      makeRectPad("3", -2.0, -0.25, 0.7, 0.3, { net: "N3" }),
      makeRectPad("4", -2.0, -0.75, 0.7, 0.3, { net: "N4" }),
      makeRectPad("5", 2.0, -0.75, 0.7, 0.3, { net: "N5" }),
      makeRectPad("6", 2.0, -0.25, 0.7, 0.3, { net: "N6" }),
      makeRectPad("7", 2.0, 0.25, 0.7, 0.3, { net: "N7" }),
      makeRectPad("8", 2.0, 0.75, 0.7, 0.3, { net: "N8" }),
      makeRectPad("EP", 0, 0, 2.4, 2.4, { net: "GND" }),
      makeRectPad("EP", -0.6, -0.6, 0.5, 0.5, { hole_type: "pth", drill_nm: mm(0.3), net: "GND" }),
      makeRectPad("EP", 0.6, -0.6, 0.5, 0.5, { hole_type: "pth", drill_nm: mm(0.3), net: "GND" }),
      makeRectPad("EP", 0.6, 0.6, 0.5, 0.5, { hole_type: "pth", drill_nm: mm(0.3), net: "GND" }),
      makeRectPad("EP", -0.6, 0.6, 0.5, 0.5, { hole_type: "pth", drill_nm: mm(0.3), net: "GND" }),
    ];
    const qfnComp: ComponentIr = {
      refdes: "U2",
      footprint_name: "QFN-8_4x4mm",
      value: "PMIC",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(40), mm(15)],
      rot_mdeg: 0,
      body: [mm(-2.0), mm(-2.0), mm(2.0), mm(2.0)],
      pads: qfnPads,
    };

    // 3. Bosch LGA sensor (must NOT match "osc" -> Crystal)
    const boschLgaComp: ComponentIr = {
      refdes: "U4",
      footprint_name: "Bosch_LGA-14_3x2.5mm_P0.5mm",
      value: "BMI270",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(40), mm(25)],
      rot_mdeg: 0,
      body: [mm(-1.5), mm(-1.25), mm(1.5), mm(1.25)],
      pads: [
        makeRectPad("1", -1.2, 0.5, 0.5, 0.25),
        makeRectPad("2", -1.2, 0.0, 0.5, 0.25),
        makeRectPad("3", -1.2, -0.5, 0.5, 0.25),
        makeRectPad("4", 1.2, -0.5, 0.5, 0.25),
        makeRectPad("5", 1.2, 0.0, 0.5, 0.25),
        makeRectPad("6", 1.2, 0.5, 0.5, 0.25),
      ],
    };

    // 4. Generic U* SMD-majority IC with PTH thermal vias (no QFN/LGA keyword in footprint)
    const genericIcComp: ComponentIr = {
      refdes: "U5",
      footprint_name: "Custom_Power_Driver_12P",
      value: "DRV8833",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(40), mm(35)],
      rot_mdeg: 0,
      body: [mm(-2.0), mm(-2.0), mm(2.0), mm(2.0)],
      pads: [
        makeRectPad("1", -1.8, 0.8, 0.6, 0.3),
        makeRectPad("2", -1.8, 0.0, 0.6, 0.3),
        makeRectPad("3", -1.8, -0.8, 0.6, 0.3),
        makeRectPad("4", 1.8, -0.8, 0.6, 0.3),
        makeRectPad("5", 1.8, 0.0, 0.6, 0.3),
        makeRectPad("6", 1.8, 0.8, 0.6, 0.3),
        makeRectPad("TH1", 0, -0.5, 0.6, 0.6, { hole_type: "pth", drill_nm: mm(0.3), net: "GND" }),
        makeRectPad("TH2", 0, 0.5, 0.6, 0.6, { hole_type: "pth", drill_nm: mm(0.3), net: "GND" }),
      ],
    };

    // 5. SMD JST-GH connector with 4 SMD signal pads + 2 PTH shield pegs
    const jstGhComp: ComponentIr = {
      refdes: "J3",
      footprint_name: "JST_GH_SM04B-GHS-TB",
      value: "UART_GH1.25",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(55), mm(20)],
      rot_mdeg: 0,
      body: [mm(-3.5), mm(-2.2), mm(3.5), mm(2.2)],
      pads: [
        makeRectPad("1", -1.875, 2.0, 0.6, 1.4, { net: "VCC" }),
        makeRectPad("2", -0.625, 2.0, 0.6, 1.4, { net: "TX" }),
        makeRectPad("3", 0.625, 2.0, 0.6, 1.4, { net: "RX" }),
        makeRectPad("4", 1.875, 2.0, 0.6, 1.4, { net: "GND" }),
        makeRectPad("SH1", -3.4, -0.6, 1.2, 1.8, { hole_type: "pth", drill_nm: mm(0.6), net: "GND" }),
        makeRectPad("SH2", 3.4, -0.6, 1.2, 1.8, { hole_type: "pth", drill_nm: mm(0.6), net: "GND" }),
      ],
    };

    // 6. Flat motor solder pads & battery pad (non-DNP)
    const motorPadComp: ComponentIr = {
      refdes: "M1",
      footprint_name: "Motor_SolderPad_2P",
      value: "MOTOR_8520",
      mount_type: "smd",
      dnp: false,
      side: "top",
      pos: [mm(55), mm(32)],
      rot_mdeg: 0,
      body: [mm(-2.5), mm(-1.5), mm(2.5), mm(1.5)],
      pads: [
        makeRectPad("1", -1.5, 0, 1.8, 2.0, { net: "M1P" }),
        makeRectPad("2", 1.5, 0, 1.8, 2.0, { net: "M1N" }),
      ],
    };
    const battPadComp: ComponentIr = {
      refdes: "PBp",
      footprint_name: "Battery_Pad_1P",
      value: "PAD_BATT",
      mount_type: "smd",
      dnp: false,
      side: "bottom",
      pos: [mm(55), mm(38)],
      rot_mdeg: 0,
      body: [mm(-1.5), mm(-1.5), mm(1.5), mm(1.5)],
      pads: [makeRectPad("1", 0, 0, 2.5, 2.5, { net: "VBAT" })],
    };

    // Direct classification assertions
    const wroomCls = classifyComponent(wroomComp);
    expect(wroomCls.archetype).toBe("RfShieldModule");
    expect(wroomCls.heightNm).toBe(mm(3.2));
    expect(wroomCls.hasThtPins).toBe(false);
    expect(wroomCls.thtTailNm).toBe(0);

    const qfnCls = classifyComponent(qfnComp);
    expect(qfnCls.archetype).toBe("LeadlessIc");
    expect(qfnCls.hasThtPins).toBe(false);
    expect(qfnCls.thtTailNm).toBe(0);

    const boschCls = classifyComponent(boschLgaComp);
    expect(boschCls.archetype).toBe("LeadlessIc");
    expect(boschCls.hasThtPins).toBe(false);

    const genericCls = classifyComponent(genericIcComp);
    expect(genericCls.archetype).not.toBe("HeaderJstTerminal");
    expect(genericCls.hasThtPins).toBe(false);
    expect(genericCls.thtTailNm).toBe(0);

    const jstCls = classifyComponent(jstGhComp);
    expect(jstCls.archetype).toBe("HeaderJstTerminal");
    expect(jstCls.headerKind).toBe("jst");
    expect(jstCls.hasThtPins).toBe(false);
    expect(jstCls.thtTailNm).toBe(0);

    const motorCls = classifyComponent(motorPadComp);
    expect(motorCls.archetype).not.toBe("HeaderJstTerminal");
    expect(motorCls.heightNm).toBeLessThanOrEqual(mm(0.3));
    expect(motorCls.hasThtPins).toBe(false);

    const battCls = classifyComponent(battPadComp);
    expect(battCls.archetype).not.toBe("HeaderJstTerminal");
    expect(battCls.heightNm).toBeLessThanOrEqual(mm(0.3));
    expect(battCls.hasThtPins).toBe(false);

    // Export glTF for WROOM-only board -> ZERO Gold_Pin primitive, watertight silver RF shield can
    const wroomBoard: BoardIrV1 = {
      ir_version: 1,
      outline: {
        width_nm: mm(40),
        height_nm: mm(40),
        thickness_nm: mm(1.6),
        outer: [[0, 0], [mm(40), 0], [mm(40), mm(40)], [0, mm(40)]],
        cutouts: [],
      },
      components: [wroomComp, qfnComp, boschLgaComp, genericIcComp, motorPadComp, battPadComp],
    };
    const wroomGltf = exportGltfDetailed(wroomBoard, { include_copper: false });
    const { doc: wroomDoc } = verifyGltfWatertightAndBounds(wroomGltf.gltf);
    expect(wroomGltf.stats.archetypes["RfShieldModule"]).toBe(1);
    expect(wroomGltf.stats.archetypes["HeaderJstTerminal"]).toBeUndefined();
    const wroomGoldPrim = wroomDoc.meshes[0].primitives.find((p: { material: number }) => p.material === 7);
    expect(wroomGoldPrim).toBeUndefined(); // ZERO gold pin spikes!
    const wroomSilverPrim = wroomDoc.meshes[0].primitives.find((p: { material: number }) => p.material === 4);
    expect(wroomSilverPrim).toBeDefined();
    // Shield can top Z = 0.8 + 0.035 + 3.2 = 4.035 mm
    expect(wroomDoc.accessors[wroomSilverPrim.attributes.POSITION].max[2]).toBeCloseTo(0.004035, 5);

    // Export STEP for WROOM + QFN + JST-GH -> ZERO THT pin-tail keepouts, valid closed shells
    const fullBoard: BoardIrV1 = {
      ...wroomBoard,
      outline: {
        width_nm: mm(70),
        height_nm: mm(50),
        thickness_nm: mm(1.6),
        outer: [[0, 0], [mm(70), 0], [mm(70), mm(50)], [0, mm(50)]],
        cutouts: [],
      },
      components: [wroomComp, qfnComp, boschLgaComp, genericIcComp, jstGhComp, motorPadComp, battPadComp],
    };
    const stepRes = exportStepDetailed(fullBoard);
    const { solidNames } = verifyStepClosedShells(stepRes.step);
    expect(stepRes.stats.tht_keepout_count).toBe(0);
    expect(solidNames).toContain("U1_Module_Carrier");
    expect(solidNames).toContain("U1_RF_Shield_Can");

    // Export glTF including SMD JST-GH with 2 PTH shield pegs:
    // Gold_Pin must stay <= 1.2 mm above top copper and NEVER protrude below board bottom!
    const fullGltf = exportGltfDetailed(fullBoard, { include_copper: false });
    const { doc: fullDoc } = verifyGltfWatertightAndBounds(fullGltf.gltf);
    const jstGoldPrim = fullDoc.meshes[0].primitives.find((p: { material: number }) => p.material === 7);
    expect(jstGoldPrim).toBeDefined();
    const jstGoldPos = fullDoc.accessors[jstGoldPrim.attributes.POSITION];
    expect(jstGoldPos.min[2]).toBeGreaterThan(0.0008); // sits on top copper (0.84 mm), zero back protrusion
    expect(jstGoldPos.max[2]).toBeLessThanOrEqual(0.00205); // <= 0.835 + 1.2 mm = 2.035 mm (NO 8.5 mm spike!)
  });

  test("export/generate 3d-html emits self-contained offline WebGL2/WebGL1 HTML viewer with Z-up orbit, mobile touch, valid JS, and XSS escaping", () => {
    const board = makeRichTestBoard();

    // 1. JSON-RPC export/generate with format "3d-html"
    const resp = handleRpcRequest({
      jsonrpc: "2.0",
      id: 42,
      method: "export/generate",
      params: { format: "3d-html", board },
    });
    expect("result" in resp).toBe(true);
    if (!("result" in resp)) return;

    const r = resp.result as {
      format: string;
      files: { rel_path: string; content_b64: string; mime_type: string; byte_length: number }[];
      stats: {
        component_count: number;
        triangle_count: number;
        width_mm: number;
        height_mm: number;
        z_span_mm: number;
        html_bytes: number;
      };
    };
    expect(r.format).toBe("3d-html");
    expect(r.files.length).toBe(1);
    expect(r.files[0].rel_path).toBe("board_3d.html");
    expect(r.files[0].mime_type).toBe("text/html; charset=utf-8");

    const html = Buffer.from(r.files[0].content_b64, "base64").toString("utf8");
    expect(Buffer.byteLength(html, "utf8")).toBe(r.files[0].byte_length);
    expect(r.stats.html_bytes).toBe(r.files[0].byte_length);
    expect(r.stats.component_count).toBe(17);
    expect(r.stats.width_mm).toBeGreaterThanOrEqual(75);
    expect(r.stats.height_mm).toBeGreaterThanOrEqual(46);
    expect(r.stats.z_span_mm).toBeGreaterThan(10);

    // 2. Self-contained offline HTML: zero external URLs / CDNs / external scripts or stylesheets
    expect(html.startsWith("<!DOCTYPE html>")).toBe(true);
    expect(html).not.toMatch(/https?:\/\//i);
    expect(html).not.toMatch(/<script[^>]+src=/i);
    expect(html).not.toMatch(/<link[^>]+href=/i);

    // 3. Embedded glTF 2.0 binary payload is present
    expect(html).toContain("data:application/octet-stream;base64,");

    // 4. Valid JavaScript syntax check via new Function()
    const scriptMatches = [...html.matchAll(/<script>([\s\S]*?)<\/script>/g)];
    expect(scriptMatches.length).toBe(1);
    const jsBody = scriptMatches[0][1];
    expect(() => new Function(jsBody)).not.toThrow();

    // 5. Z-up spherical orbit & W x H x Z mm stats & camera presets
    expect(jsBody).toContain("lookAt(eye, tgt, [0, 0, 1])");
    expect(html).toContain(`${r.stats.width_mm.toFixed(1)} \u00d7 ${r.stats.height_mm.toFixed(1)} \u00d7 ${r.stats.z_span_mm.toFixed(1)} mm`);
    for (const label of [">Iso<", ">Top<", ">Bottom<", ">Front<", ">Side<", ">Spin<", ">Wire<"]) {
      expect(html).toContain(label);
    }

    // 6. WebGL2 + WebGL1 fallback & OES_element_index_uint handling
    expect(jsBody).toContain('"webgl2"');
    expect(jsBody).toContain('"webgl"');
    expect(jsBody).toContain("OES_element_index_uint");

    // 7. Mobile touch + desktop controls + responsive compact mobile HUD
    expect(html).toContain("touch-action: none;");
    expect(html).toContain("overscroll-behavior: none;");
    expect(html).toContain("user-select: none;");
    expect(html).toContain("@media (max-width: 640px)");
    expect(jsBody).toContain('"touchstart"');
    expect(jsBody).toContain('"touchmove"');
    expect(jsBody).toContain('"touchend"');
    expect(jsBody).toContain('"touchcancel"');
    expect(jsBody).toContain("{ passive: false }");

    // 8. Determinism across shuffled components
    const boardShuffled = makeRichTestBoard();
    boardShuffled.components = [...(boardShuffled.components ?? [])].reverse();
    const htmlShuffled = exportDetailed3dHtml(boardShuffled).html;
    expect(htmlShuffled).toBe(html);

    // 9. XSS escaping for hostile titles and script-breaking JSON sequences
    const hostileTitle = '</script><img src=x onerror="alert(1)"> & \'test\'';
    const xssRes = exportDetailed3dHtml(board, { title: hostileTitle });
    expect(xssRes.html).not.toContain('<img src=x onerror="alert(1)">');
    expect(xssRes.html).toContain(escapeHtml(hostileTitle));
    const xssScripts = [...xssRes.html.matchAll(/<script>([\s\S]*?)<\/script>/g)];
    expect(xssScripts.length).toBe(1);
    expect(() => new Function(xssScripts[0][1])).not.toThrow();

    const escapedJson = escapeJsonForScript('{"name":"</script><!--\\u2028\\u2029"}');
    expect(escapedJson).not.toContain("</script>");
    expect(escapedJson).not.toContain("<!--");
    expect(escapedJson).toContain("<\\/script>");
  });

  test("3d-html emits all 8 copper layers, inner pours, micro/blind/through via barrels, and interactive layer visibility slider (Solo/Peel/Stack/Ghost/Vias)", () => {
    const board8L = makeRichTestBoard();
    if (!board8L.outline) throw new Error("outline missing");
    board8L.outline.layer_count = 8;
    board8L.outline.stackup = "jlcpcb_8l";
    board8L.outline.dielectrics = [
      { thickness_nm: 100_000, er_x100: 410, is_core: false },
      { thickness_nm: 200_000, er_x100: 450, is_core: true },
      { thickness_nm: 150_000, er_x100: 410, is_core: false },
      { thickness_nm: 300_000, er_x100: 450, is_core: true },
      { thickness_nm: 150_000, er_x100: 410, is_core: false },
      { thickness_nm: 200_000, er_x100: 450, is_core: true },
      { thickness_nm: 100_000, er_x100: 410, is_core: false },
    ];
    board8L.tracks = [
      ...(board8L.tracks ?? []),
      { layer: "in1", a: [5_000_000, 5_000_000], b: [20_000_000, 5_000_000], width_nm: 150_000, net: "SIG1" },
      { layer: "in3", a: [5_000_000, 10_000_000], b: [20_000_000, 10_000_000], width_nm: 150_000, net: "SIG2" },
      { layer: "in4", a: [5_000_000, 15_000_000], b: [20_000_000, 15_000_000], width_nm: 150_000, net: "SIG3" },
      { layer: "in6", a: [5_000_000, 20_000_000], b: [20_000_000, 20_000_000], width_nm: 150_000, net: "SIG4" },
    ];
    board8L.pours = [
      {
        net: "GND",
        layer: "in2",
        clearance_nm: 150_000,
        shapes: [
          {
            outer: [
              [2_000_000, 2_000_000],
              [38_000_000, 2_000_000],
              [38_000_000, 28_000_000],
              [2_000_000, 28_000_000],
            ],
            holes: [
              [
                [10_000_000, 10_000_000],
                [12_000_000, 10_000_000],
                [12_000_000, 12_000_000],
                [10_000_000, 12_000_000],
              ],
            ],
          },
        ],
        spokes: [],
      },
      {
        net: "3V3",
        layer: "in5",
        clearance_nm: 150_000,
        shapes: [
          {
            outer: [
              [4_000_000, 4_000_000],
              [36_000_000, 4_000_000],
              [36_000_000, 26_000_000],
              [4_000_000, 26_000_000],
            ],
            holes: [],
          },
        ],
        spokes: [],
      },
    ];
    board8L.all_vias = [
      { pos: [15_000_000, 15_000_000], drill_nm: 200_000, outer_dia_nm: 400_000, net: "GND", start_layer: "top", end_layer: "bottom", kind: "through" },
      { pos: [18_000_000, 15_000_000], drill_nm: 100_000, outer_dia_nm: 220_000, net: "SIG1", start_layer: "top", end_layer: "in1", kind: "micro" },
      { pos: [21_000_000, 15_000_000], drill_nm: 150_000, outer_dia_nm: 300_000, net: "3V3", start_layer: "top", end_layer: "in2", kind: "blind" },
    ];

    const res = exportDetailed3dHtml(board8L, { title: "8L HDI Layer Test" });
    const html = res.html;

    // 1. Slider spans 0..8 (0 = All, 1..8 = F.Cu..B.Cu) + Solo/Peel/Stack/Ghost/Vias controls
    expect(html).toContain('id="layer-slider" min="0" max="8" step="1" value="0"');
    expect(html).toContain('id="mode-solo"');
    expect(html).toContain('id="mode-peel"');
    expect(html).toContain('id="mode-stack"');
    expect(html).toContain('id="btn-ghost"');
    expect(html).toContain('id="btn-vias"');
    expect(html).toContain("All Layers (8L)");

    // 2. Embedded LAYERS metadata has all 8 physical layers top-to-bottom with strictly descending Z
    const layersMatch = html.match(/const LAYERS = (\[[\s\S]*?\]);\n/);
    expect(layersMatch).not.toBeNull();
    const layers = JSON.parse(layersMatch![1]);
    expect(layers.length).toBe(8);
    expect(layers.map((l: { label: string }) => l.label)).toEqual([
      "F.Cu",
      "In1.Cu",
      "In2.Cu",
      "In3.Cu",
      "In4.Cu",
      "In5.Cu",
      "In6.Cu",
      "B.Cu",
    ]);
    for (let i = 1; i < layers.length; i++) {
      expect(layers[i].zCenterM).toBeLessThan(layers[i - 1].zCenterM);
    }
    expect(layers[2].pourNets).toEqual(["GND"]);
    expect(layers[5].pourNets).toEqual(["3V3"]);

    // 3. Embedded glTF preserves 12 PBR materials while emitting layer-tagged copper, pour, and via-span primitives
    const gltfMatch = html.match(/const GLTF = (\{[\s\S]*?\});\n/);
    expect(gltfMatch).not.toBeNull();
    const doc = JSON.parse(gltfMatch![1]);
    expect(doc.materials.length).toBe(12);
    const prims = doc.meshes[0].primitives;
    const copperLabels = prims
      .filter((p: { extras?: { group?: string } }) => p.extras?.group === "copper")
      .map((p: { extras?: { label?: string } }) => p.extras?.label);
    expect(copperLabels).toEqual([
      "F.Cu",
      "In1.Cu",
      "In2.Cu",
      "In3.Cu",
      "In4.Cu",
      "In5.Cu",
      "In6.Cu",
      "B.Cu",
    ]);
    const pourLabels = prims
      .filter((p: { extras?: { group?: string } }) => p.extras?.group === "pour")
      .map((p: { extras?: { label?: string } }) => p.extras?.label);
    expect(pourLabels).toEqual(["In2.Cu Pour", "In5.Cu Pour"]);
    const viaLabels = prims
      .filter((p: { extras?: { group?: string } }) => p.extras?.group === "via")
      .map((p: { extras?: { label?: string } }) => p.extras?.label);
    expect(viaLabels).toContain("Vias F.Cu-In1.Cu");
    expect(viaLabels).toContain("Vias F.Cu-In2.Cu");
    expect(viaLabels).toContain("Vias F.Cu-B.Cu");

    // 4. Inline script parses cleanly with zero JS syntax errors
    const scripts = [...html.matchAll(/<script>([\s\S]*?)<\/script>/g)];
    expect(scripts.length).toBe(1);
    expect(() => new Function(scripts[0][1])).not.toThrow();
  });

  test("earcutPolygon triangulates dense multi-hole and self-touching KiCad keyhole-bridged pours with exact 1.0000 area parity and zero inverted triangles", () => {
    const outer: Pt2[] = [
      [0, 0],
      [mm(40), 0],
      [mm(40), mm(40)],
      [0, mm(40)],
    ];
    // 6x6 grid of 36 circular antipad holes (20-gon each -> 720 hole vertices)
    const holes: Pt2[][] = [];
    for (let r = 0; r < 6; r++) {
      for (let c = 0; c < 6; c++) {
        holes.push(regularPolygonCcw(mm(5 + c * 6), mm(5 + r * 6), mm(0.8), 20));
      }
    }
    const trueArea =
      Math.abs(Number(polygonArea2x(outer))) / 2 -
      holes.reduce((acc, h) => acc + Math.abs(Number(polygonArea2x(h))) / 2, 0);

    // Case A: Explicit holes array (Tracera native pours)
    const resExplicit = earcutPolygon(outer, holes);
    let areaExplicit = 0;
    let negExplicit = 0;
    for (let k = 0; k < resExplicit.indices.length; k += 3) {
      const a = resExplicit.vertices[resExplicit.indices[k]];
      const b = resExplicit.vertices[resExplicit.indices[k + 1]];
      const c = resExplicit.vertices[resExplicit.indices[k + 2]];
      const cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
      if (cross < 0) negExplicit++;
      areaExplicit += cross / 2;
    }
    expect(negExplicit).toBe(0);
    expect(Math.abs(areaExplicit / trueArea - 1)).toBeLessThan(1e-6);

    // Case B: Self-touching keyhole-bridged single polygon (KiCad filled_polygon format)
    const keyholePoly = joinHolesIntoOuter(outer, holes);
    const resKeyhole = earcutPolygon(keyholePoly, []);
    let areaKeyhole = 0;
    let negKeyhole = 0;
    for (let k = 0; k < resKeyhole.indices.length; k += 3) {
      const a = resKeyhole.vertices[resKeyhole.indices[k]];
      const b = resKeyhole.vertices[resKeyhole.indices[k + 1]];
      const c = resKeyhole.vertices[resKeyhole.indices[k + 2]];
      const cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
      if (cross < 0) negKeyhole++;
      areaKeyhole += cross / 2;
    }
    expect(negKeyhole).toBe(0);
    expect(Math.abs(areaKeyhole / trueArea - 1)).toBeLessThan(1e-6);
  });
});

describe("80/20 parts catalog wireless modules render as silver RF shield modules", () => {
  test("every pkg: wireless module from tracera-plugin-parts classifies as RfShieldModule and exports watertight glTF", async () => {
    const { resolvePackageUri } = await import("../../tracera-plugin-parts/src/packages.ts");
    const uris = [
      "pkg:esp32_wroom_32e",
      "pkg:esp32_c3_wroom_02",
      "pkg:esp32_c3_mini_1",
      "pkg:esp32_c6_wroom_1",
      "pkg:esp32_s3_mini_1",
      "pkg:rak3172",
    ];
    const comps: ComponentIr[] = uris.map((uri, i) => {
      const spec = resolvePackageUri(uri);
      return {
        refdes: `U${i + 1}`,
        footprint_name: spec.footprint_name,
        value: spec.value,
        mpn: spec.mpn,
        mount_type: spec.mount_type,
        dnp: false,
        side: "top",
        pos: [mm(20 + (i % 3) * 30), mm(20 + Math.floor(i / 3) * 35)],
        rot_mdeg: 0,
        height_nm: spec.height_nm,
        body: spec.body,
        courtyard: spec.courtyard,
        pads: spec.pads.map((p) => ({ ...p, net: "GND" })) as unknown as PadIr[],
        pin_aliases: spec.pin_aliases,
      };
    });
    for (const c of comps) {
      const cls = classifyComponent(c);
      expect(cls.archetype).toBe("RfShieldModule");
      expect(cls.hasThtPins).toBe(false);
    }
    const board: BoardIrV1 = {
      ir_version: 1,
      outline: {
        width_nm: mm(100),
        height_nm: mm(80),
        thickness_nm: mm(1.6),
        outer: [[0, 0], [mm(100), 0], [mm(100), mm(80)], [0, mm(80)]],
        cutouts: [],
      },
      components: comps,
    };
    const out = exportGltfDetailed(board, { include_copper: false });
    const { doc } = verifyGltfWatertightAndBounds(out.gltf);
    expect(out.stats.archetypes["RfShieldModule"]).toBe(uris.length);
    expect(doc.meshes[0].primitives.find((p: { material: number }) => p.material === 4)).toBeDefined();
  });
});
