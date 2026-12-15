/**
 * Synthetic `board_ir_v1` fixtures for the SPICE plugin tests.
 *
 * Clean reference design (mirrors the real 24 V ESP32 RGB board topology):
 *   J1 24 V in -> F1 PTC -> Q4 IRF4905 P-FET reverse protection (D2 BZT52C15 G-S clamp, R1 100k gate pulldown)
 *   -> 24V rail with D1 SMBJ33A TVS -> U1 TPS5430 buck (D3 SS34 catch, L1 22 µH, R2 31.6k / R3 10.2k -> 5.00 V)
 *   -> U2 AMS1117-3.3 -> 3V3 -> U3 ESP32-S3 (EN: R6 10k / C9 1 µF), D5 green LED via R14 1k,
 *   Q3 AO3400A low-side LED switch driven from ESP32 PWM_R via R8 100 Ω (R11 10k pulldown), J3 USB-C VBUS -> D4 SS14 -> 5V.
 */

import type { BoardIr, ComponentIr, NetIr } from "../src/ir.ts";

type PadSpec = [id: string, net: string | null, pinType?: string];

export function comp(
  refdes: string,
  footprint: string,
  value: string,
  pads: PadSpec[],
  aliases: Record<string, string[]> = {},
  extra: Partial<ComponentIr> = {},
): ComponentIr {
  return {
    refdes,
    footprint_name: footprint,
    value,
    pads: pads.map(([id, net, pin_type]) => ({ id, net, pin_type: pin_type ?? "passive" })),
    pin_aliases: aliases,
    ...extra,
  };
}

export function finish(components: ComponentIr[], powerSources: string[] = [], classes: Record<string, number> = {}): BoardIr {
  const nets = new Map<string, NetIr>();
  for (const c of components) {
    for (const p of c.pads) {
      if (!p.net) continue;
      if (!nets.has(p.net)) nets.set(p.net, { name: p.net, pads: [], power_source: powerSources.includes(p.net) });
      nets.get(p.net)!.pads!.push({ refdes: c.refdes, pad_id: p.id });
    }
  }
  for (const [n, mv] of Object.entries(classes)) if (nets.has(n)) nets.get(n)!.class = { voltage_mv: mv };
  return { ir_version: 1, components, nets: [...nets.values()].sort((a, b) => (a.name < b.name ? -1 : 1)) };
}

export function cleanComponents(): ComponentIr[] {
  return [
    comp("J1", "TerminalBlock_Phoenix_2P_5.08mm", "24V IN", [["1", "VIN24"], ["2", "GND"]]),
    comp("F1", "Fuse_1812", "PTC 3A", [["1", "VIN24"], ["2", "VIN24_FUSED"]]),
    comp("Q4", "TO-252-2", "IRF4905", [["1", "Q4_G"], ["2", "VIN24_FUSED"], ["3", "24V"]], { G: ["1"], D: ["2"], S: ["3"] }, { mpn: "IRF4905TRPBF" }),
    comp("D2", "D_SOD-123", "BZT52C15", [["1", "24V"], ["2", "Q4_G"]], { K: ["1"], A: ["2"] }),
    comp("R1", "R_0603", "100k", [["1", "Q4_G"], ["2", "GND"]]),
    comp("D1", "D_SMB", "SMBJ33A", [["1", "24V"], ["2", "GND"]], { K: ["1"], A: ["2"] }),
    comp("C1", "C_1206", "10uF/50V", [["1", "24V"], ["2", "GND"]]),
    comp(
      "U1",
      "SOIC-8",
      "TPS5430DDA",
      [["1", "BOOT"], ["2", null], ["3", null], ["4", "FB"], ["5", null], ["6", "GND"], ["7", "24V", "pwr_in"], ["8", "PH"]],
      { BOOT: ["1"], VSENSE: ["4"], GND: ["6"], VIN: ["7"], PH: ["8"] },
      { mpn: "TPS5430DDAR" },
    ),
    comp("C4", "C_0603", "10nF", [["1", "BOOT"], ["2", "PH"]]),
    comp("D3", "D_SMA", "SS34", [["1", "PH"], ["2", "GND"]], { K: ["1"], A: ["2"] }),
    comp("L1", "L_1210", "22uH", [["1", "PH"], ["2", "5V"]]),
    comp("R2", "R_0603", "31.6k", [["1", "5V"], ["2", "FB"]]),
    comp("R3", "R_0603", "10.2k", [["1", "FB"], ["2", "GND"]]),
    comp("C2", "C_1206", "22uF", [["1", "5V"], ["2", "GND"]]),
    comp("U2", "SOT-223-3_TabPin2", "AMS1117-3.3", [["1", "GND"], ["2", "3V3", "pwr_out"], ["3", "5V", "pwr_in"], ["4", "3V3", "pwr_out"]], { GND: ["1"], VOUT: ["2", "4"], VIN: ["3"] }),
    comp("C3", "C_0805", "10uF", [["1", "3V3"], ["2", "GND"]]),
    comp(
      "U3",
      "ESP32-S3-WROOM-1",
      "ESP32-S3-WROOM-1-N8",
      [["1", "GND"], ["2", "3V3", "pwr_in"], ["3", "EN", "input"], ["4", "PWM_R", "bidirectional"]],
      { GND: ["1"], "3V3": ["2"], EN: ["3"], IO4: ["4"] },
    ),
    comp("R6", "R_0603", "10k", [["1", "3V3"], ["2", "EN"]]),
    comp("C9", "C_0603", "1uF", [["1", "EN"], ["2", "GND"]]),
    comp("R14", "R_0603", "1k", [["1", "3V3"], ["2", "PLED"]]),
    comp("D5", "LED_0805", "GREEN", [["1", "GND"], ["2", "PLED"]], { K: ["1"], A: ["2"] }),
    comp("R8", "R_0402", "100R", [["1", "PWM_R"], ["2", "GR"]]),
    comp("R11", "R_0402", "10k", [["1", "GR"], ["2", "GND"]]),
    comp("Q3", "SOT-23", "AO3400A", [["1", "GR"], ["2", "GND"], ["3", "LED_R"]], { G: ["1"], S: ["2"], D: ["3"] }),
    comp("J2", "JST_XH_B3B", "LED OUT", [["1", "24V"], ["2", "LED_R"], ["3", "GND"]]),
    comp("J3", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "USB-C", [["A4", "VBUS"], ["A1", "GND"]]),
    comp("D4", "D_SMA", "SS14", [["1", "5V"], ["2", "VBUS"]], { K: ["1"], A: ["2"] }),
  ];
}

export function cleanBoard(): BoardIr {
  return finish(cleanComponents(), ["GND", "24V", "5V", "3V3"], { VIN24: 30000, VIN24_FUSED: 30000, "24V": 30000 });
}

export function mutate(fn: (cs: ComponentIr[]) => ComponentIr[]): BoardIr {
  return finish(fn(cleanComponents()), ["GND", "24V", "5V", "3V3"], { VIN24: 30000, VIN24_FUSED: 30000, "24V": 30000 });
}

/** Broken 1: 1k 0805 LED resistor straight from 24 V -> ~484 mW in a 125 mW part. */
export function overstressedResistorBoard(): BoardIr {
  return mutate((cs) => [
    ...cs,
    comp("R20", "R_0805", "1k", [["1", "24V"], ["2", "PLED24"]]),
    comp("D6", "LED_0805", "RED", [["1", "GND"], ["2", "PLED24"]], { K: ["1"], A: ["2"] }),
  ]);
}

/** Broken 2: FB bottom 20k instead of 10.2k -> 1.221 x (1 + 31.6/20) = 3.15 V on the 5V rail. */
export function wrongFeedbackBoard(): BoardIr {
  return mutate((cs) => cs.map((c) => (c.refdes === "R3" ? { ...c, value: "20k" } : c)));
}

/** Broken 3: rectifier accidentally forward-biased across the 24 V rail. */
export function shuntDiodeBoard(): BoardIr {
  return mutate((cs) => [...cs, comp("D7", "D_SMA", "M7", [["1", "GND"], ["2", "24V"]], { K: ["1"], A: ["2"] })]);
}

/** Broken 4: reverse-protection P-FET bypassed with a 0R link (Q4/D2/R1 removed). */
export function bypassedReverseFetBoard(): BoardIr {
  return mutate((cs) => [
    ...cs.filter((c) => !["Q4", "D2", "R1"].includes(c.refdes)),
    comp("R30", "R_1206", "0R", [["1", "VIN24_FUSED"], ["2", "24V"]]),
  ]);
}

/** Broken 5: gate-source Zener missing -> Vgs = -24 V on the IRF4905 (> ±20 V). */
export function missingZenerBoard(): BoardIr {
  return mutate((cs) => cs.filter((c) => c.refdes !== "D2"));
}

/** Real-board style: role labels in value() instead of electrical values. */
export function labelledBoard(): BoardIr {
  const labels: Record<string, string> = { R2: "FB TOP", R3: "FB BOT", R14: "LED R", R1: "GSG PULLDOWN", R6: "EN PU", R8: "R GATE" };
  return mutate((cs) => cs.map((c) => (labels[c.refdes] ? { ...c, value: labels[c.refdes] } : c)));
}
