/**
 * Behavioral SPICE model library: `board_ir_v1` -> runnable circuit (shared by the ngspice deck emitter
 * and the built-in MNA solver, so both backends simulate exactly the same physics).
 *
 * - Passives: exact R/C/L values (`10k`, `4k7`, `100nF`, `22uH`, `0R` -> 1 mΩ); fuses/PTCs 50 mΩ;
 *   ferrite beads 0.1 Ω. Values that carry no number (`value("FB TOP")` labels) are reported, never guessed.
 * - Diodes: Shockley + series R + reverse breakdown (Si 0.7 V, Schottky 0.35 V, LEDs 2.0 V red/green/amber
 *   or 3.0 V blue/white @ 20 mA, Zener `BZT52C15` -> BV 15 V, TVS `SMBJ33A` -> VRWM 33 V / VBR 36.7 V,
 *   bidirectional `CA` TVS as anti-series pair).
 * - MOSFETs: N/P auto-detection from MPN/value, level-1 square law with VTO and KP fitted to the
 *   datasheet Rds(on) @ Vgs, explicit body diode, Vgs(max) and Ciss for gate-drive timing.
 * - Regulators: LDOs (fixed-output parsed from MPN, or ADJ) clamped to `Vin - Vdrop` with quiescent and
 *   load-tracking input current; buck converters (TPS5430 1.221 V, MP1584 0.8 V, LM2596 1.23 V, generic
 *   0.8 V) servo their real external FB/VSENSE divider, clamp to `Dmax * Vin`, and draw `Pout / (eta * Vin)`.
 * - Supplies: DC sources are injected on input rails (connector / `power_source()` nets that are not
 *   regulator outputs or downstream of another input), voltage from the net name (`VIN24`, `24V`, `3V3`,
 *   `VBUS`) or `net.class.voltage_mv`; every ground-like net maps to node `0`.
 */

import { aliasNet, aliasPads, BoardIr, ComponentIr, NetIr, normalizePanelBoard, padNet, PanelInfo, partText } from "./ir.ts";
import {
  DEFAULT_BATTERY_VOLTS,
  explicitNetNameVoltage,
  isBatteryNetName,
  netNameVoltage,
  parsePassiveValue,
  parseVoltageToken,
} from "./values.ts";

export const VT_27C = 0.025865; // thermal voltage at 300.15 K
export const GMIN = 1e-12;
/** Node-to-ground leakage (1 GΩ) applied identically by both backends so floating nets are defined. */
export const GLEAK = 1e-9;
/** Numerical reference conductance (1 MΩ) on intentional isolated return domains (`HV_GND`, `ISO_GND`, ...) so their local 0 V reference stays pinned near 0 V without bonding to primary GND. */
export const G_ISO_REF = 1e-6;

// ---------------------------------------------------------------------------------------------
// Device models
// ---------------------------------------------------------------------------------------------

export type DiodeKind = "si" | "schottky" | "zener" | "tvs" | "led" | "body";

export interface DiodeModel {
  name: string;
  kind: DiodeKind;
  is: number;
  n: number;
  rs: number;
  bv?: number;
  ibv?: number;
  nbv?: number;
  /** Nominal forward voltage at `ifRef` (documentation / report). */
  vfNom: number;
  ifRef: number;
  /** Max continuous forward current (A) and max dissipation (W). */
  ifMax: number;
  pMaxW: number;
  label: string;
}

/** Fit `IS` so that the junction (excluding `rs`) carries `ifRef` at `vf - ifRef * rs`. */
function fitIs(vf: number, ifRef: number, n: number, rs: number): number {
  const vj = vf - ifRef * rs;
  return ifRef / Math.expm1(vj / (n * VT_27C));
}

export function makeDiode(
  name: string,
  kind: DiodeKind,
  vf: number,
  ifRef: number,
  n: number,
  rs: number,
  ifMax: number,
  pMaxW: number,
  label: string,
  bv?: number,
): DiodeModel {
  const m: DiodeModel = { name, kind, is: fitIs(vf, ifRef, n, rs), n, rs, vfNom: vf, ifRef, ifMax, pMaxW, label };
  if (bv !== undefined) {
    m.bv = bv;
    m.ibv = kind === "tvs" ? 1e-3 : 5e-3;
    m.nbv = kind === "tvs" ? 3 : 1.5;
  }
  return m;
}

export interface MosModel {
  name: string;
  type: "N" | "P";
  /** Threshold magnitude (V). */
  vth: number;
  /** Square-law transconductance parameter (A/V^2), fitted: Rds = 1 / (KP (|Vgs| - Vth)). */
  kp: number;
  rdsOn: number;
  vgsRated: number;
  vgsMax: number;
  vdsMax: number;
  ciss: number;
  pMaxW: number;
  label: string;
}

interface MosRow {
  re: RegExp;
  type: "N" | "P";
  vth: number;
  rds: number;
  vgs: number;
  vgsMax: number;
  vds: number;
  ciss: number;
  label: string;
}

/** Datasheet-derived MOSFET table: Rds(on) at the *lowest* Vgs the datasheet guarantees (`vgs`), Ciss typ. */
const MOS_TABLE: MosRow[] = [
  { re: /IRF4905/, type: "P", vth: 3.0, rds: 0.02, vgs: 10, vgsMax: 20, vds: 55, ciss: 3400e-12, label: "IRF4905 -55V P-FET (20 mΩ @ -10V)" },
  { re: /IRF9540/, type: "P", vth: 3.0, rds: 0.117, vgs: 10, vgsMax: 20, vds: 100, ciss: 1300e-12, label: "IRF9540N -100V P-FET" },
  { re: /IRF9Z34/, type: "P", vth: 3.0, rds: 0.1, vgs: 10, vgsMax: 20, vds: 55, ciss: 620e-12, label: "IRF9Z34N -55V P-FET" },
  { re: /AO3401/, type: "P", vth: 0.9, rds: 0.06, vgs: 4.5, vgsMax: 12, vds: 30, ciss: 645e-12, label: "AO3401A -30V P-FET" },
  { re: /AO3407/, type: "P", vth: 1.9, rds: 0.075, vgs: 4.5, vgsMax: 20, vds: 30, ciss: 520e-12, label: "AO3407A -30V P-FET" },
  { re: /SI2301|SI2305/, type: "P", vth: 0.7, rds: 0.13, vgs: 4.5, vgsMax: 8, vds: 20, ciss: 400e-12, label: "Si2301 -20V P-FET" },
  { re: /DMP\d/, type: "P", vth: 1.0, rds: 0.08, vgs: 4.5, vgsMax: 12, vds: 30, ciss: 600e-12, label: "Diodes DMP P-FET" },
  { re: /IRL540/, type: "N", vth: 1.5, rds: 0.063, vgs: 4, vgsMax: 16, vds: 100, ciss: 1800e-12, label: "IRL540N 100V logic N-FET (63 mΩ @ 4V)" },
  { re: /IRLZ44/, type: "N", vth: 1.5, rds: 0.035, vgs: 4, vgsMax: 16, vds: 55, ciss: 1700e-12, label: "IRLZ44N 55V logic N-FET" },
  { re: /IRLML6344|IRLML2502|IRLML6244/, type: "N", vth: 0.8, rds: 0.037, vgs: 2.5, vgsMax: 12, vds: 30, ciss: 650e-12, label: "IRLML logic N-FET" },
  { re: /IRF540/, type: "N", vth: 3.0, rds: 0.044, vgs: 10, vgsMax: 20, vds: 100, ciss: 1960e-12, label: "IRF540N 100V N-FET (10V gate)" },
  { re: /IRF3205/, type: "N", vth: 3.0, rds: 0.008, vgs: 10, vgsMax: 20, vds: 55, ciss: 3250e-12, label: "IRF3205 55V N-FET (10V gate)" },
  { re: /AO3400/, type: "N", vth: 1.05, rds: 0.048, vgs: 2.5, vgsMax: 12, vds: 30, ciss: 630e-12, label: "AO3400A 30V logic N-FET (48 mΩ @ 2.5V)" },
  { re: /AO3402|SI2302/, type: "N", vth: 0.8, rds: 0.085, vgs: 2.5, vgsMax: 12, vds: 20, ciss: 300e-12, label: "AO3402/Si2302 logic N-FET" },
  { re: /2N7002/, type: "N", vth: 2.1, rds: 7.5, vgs: 5, vgsMax: 20, vds: 60, ciss: 50e-12, label: "2N7002 60V small-signal N-FET" },
  { re: /BSS138/, type: "N", vth: 1.3, rds: 3.5, vgs: 10, vgsMax: 20, vds: 50, ciss: 27e-12, label: "BSS138 50V small-signal N-FET" },
  { re: /DMN\d/, type: "N", vth: 1.0, rds: 0.05, vgs: 4.5, vgsMax: 12, vds: 30, ciss: 600e-12, label: "Diodes DMN N-FET" },
];

function packageMosPower(footprint: string): number {
  const f = footprint.toUpperCase();
  if (/D2PAK|TO-?263/.test(f)) return 3.0;
  if (/DPAK|TO-?252/.test(f)) return 2.0;
  if (/TO-?220/.test(f)) return 2.0;
  if (/SOT-?223/.test(f)) return 1.0;
  if (/SO-?8|SOIC|PDFN|DFN|PQFN/.test(f)) return 1.5;
  return 0.35; // SOT-23 class
}

export function mosfetModelFor(comp: ComponentIr, name: string): MosModel {
  const t = partText(comp);
  const row = MOS_TABLE.find((r) => r.re.test(t));
  let type: "N" | "P";
  let base: Omit<MosRow, "re" | "type">;
  if (row) {
    type = row.type;
    base = row;
  } else {
    type = /PMOS|P-?FET|P-?CH|PCH|\bP\b/.test(t) ? "P" : "N";
    base = { vth: 2.0, rds: 0.05, vgs: 10, vgsMax: 20, vds: 30, ciss: 1000e-12, label: `generic ${type}-channel MOSFET` };
  }
  return {
    name,
    type,
    vth: base.vth,
    kp: 1 / (base.rds * (base.vgs - base.vth)),
    rdsOn: base.rds,
    vgsRated: base.vgs,
    vgsMax: base.vgsMax,
    vdsMax: base.vds,
    ciss: base.ciss,
    pMaxW: packageMosPower(comp.footprint_name),
    label: base.label,
  };
}

function diodePackageLimits(footprint: string): { ifMax: number; pMaxW: number } {
  const f = footprint.toUpperCase();
  if (/SMC|DO-?214AB/.test(f)) return { ifMax: 5, pMaxW: 3 };
  if (/SMB|DO-?214AA/.test(f)) return { ifMax: 3, pMaxW: 2.5 };
  if (/SMA|DO-?214AC/.test(f)) return { ifMax: 1, pMaxW: 1.5 };
  if (/DO-?41|DO-?201/.test(f)) return { ifMax: 1, pMaxW: 1.5 };
  if (/SOD-?123/.test(f)) return { ifMax: 0.3, pMaxW: 0.5 };
  if (/SOD-?323|SOD-?523|0603|0402/.test(f)) return { ifMax: 0.2, pMaxW: 0.3 };
  return { ifMax: 1, pMaxW: 0.5 };
}

const LED_BLUE_WHITE = /\b(BLUE|BLU|WHITE|WHT|WH|BL|UV|PINK|PURPLE|VIOLET|COOL|WARM|CYAN)\b|RGBW|W\d{4}K/;
const LED_COLOR_KW = /\b(RED|GREEN|GRN|BLUE|BLU|WHITE|WHT|YELLOW|YEL|AMBER|AMB|ORANGE|ORG|WARM_?WHITE|COOL_?WHITE|CYAN|PINK|PURPLE|IR|UV)\b/;
const LED_MPN_RE = /(?:^|[^A-Z0-9])(LTST-|QTLP|SML-|KPT-|KP-|APTD|WS2812)/;
const SMD_CHIP_LED_FP = /(?:^|[^0-9])(0402|0603|0805|1206)(?![0-9])/;

export function diodeModelFor(comp: ComponentIr, name: string): { model: DiodeModel; bidirectional: boolean } {
  const t = partText(comp);
  const fp = comp.footprint_name.toUpperCase();
  const lim = diodePackageLimits(fp);
  const isLed =
    /^LED/.test(fp) ||
    /\bLED\b|^LED|_LED/.test(t) ||
    /^(LED|D_LED)/i.test(comp.refdes) ||
    LED_MPN_RE.test(t) ||
    (SMD_CHIP_LED_FP.test(fp) && LED_COLOR_KW.test(t));
  if (isLed) {
    const blue = LED_BLUE_WHITE.test(t);
    // 0805/0603 indicator LEDs: 20-30 mA abs max; Vf(20 mA) 2.0 V red/green/amber, 3.0 V blue/white.
    return {
      model: makeDiode(name, "led", blue ? 3.0 : 2.0, 0.02, blue ? 2.6 : 2.0, 12, 0.025, 0.08, blue ? "LED blue/white (Vf 3.0 V @ 20 mA)" : "LED red/green/amber (Vf 2.0 V @ 20 mA)", 5),
      bidirectional: false,
    };
  }
  // TVS: SMAJ/SMBJ/SMCJ/P6KE/P4SMA/1.5KE/SMF + VRWM; "CA" = bidirectional
  const tvs = /(SMAJ|SMBJ|SMCJ|SMDJ|SMF|P4SMA|P6SMB|P6KE|1\.5KE|SMLJ|SM6T)(\d+(?:\.\d+)?)(C?A)?/.exec(t);
  if (tvs || /\bTVS\b/.test(t)) {
    const vrwm = tvs ? Number(tvs[2]) : parseVoltageToken(t) ?? 30;
    // P6KE / 1.5KE are named by VBR; SMxJ/SMF/P4SMA by VRWM (VBR(min) = 1.11 * VRWM for "A" parts).
    const namedByVbr = tvs ? /P6KE|1\.5KE/.test(tvs[1]) : false;
    const vbr = namedByVbr ? vrwm : Math.round(vrwm * 1.111 * 10) / 10;
    const bidir = tvs ? tvs[3] === "CA" : /BIDIR|\bCA\b/.test(t);
    return {
      model: makeDiode(name, "tvs", 0.8, 1, 1.5, 0.05, lim.ifMax, lim.pMaxW, `TVS VRWM ${namedByVbr ? (vrwm / 1.111).toFixed(1) : vrwm} V / VBR ${vbr} V${bidir ? " (bidirectional)" : ""}`, vbr),
      bidirectional: bidir,
    };
  }
  // Zener: BZT52C15, BZX84C5V1, MMSZ5245 (table-free: use the voltage token), 1N47xx, "ZENER 15V"
  const zc = /(?:BZT52|BZX84|BZX55|BZX79|BZV55|MM3Z|MMSZ4|TZMC|ZMM)-?[BC]?(\d+)(?:V(\d+))?/.exec(t);
  if (zc || /ZENER|\bZD\b/.test(t) || /^ZD/i.test(comp.refdes)) {
    const vz = zc ? Number(zc[2] ? `${zc[1]}.${zc[2]}` : zc[1]) : parseVoltageToken(t);
    if (vz !== null && vz > 0) {
      return {
        model: makeDiode(name, "zener", 0.75, 0.01, 1.8, 0.5, lim.ifMax, Math.min(lim.pMaxW, 0.5), `Zener Vz ${vz} V`, vz),
        bidirectional: false,
      };
    }
  }
  // Schottky by part family or role keyword (buck catch / OR-ing diodes are Schottky in practice)
  const sch = /\b(SS\d{2,3}|SK\d{2,3}|B\d{3,4}|MBR[SA]?\d+|BAT\d+|1N58\d\d|STPS\d+|PMEG\d+|RB\d{3}|CUS\d+|SCHOTTKY|CATCH|FREEWHEEL|ORING|OR-ING)/.exec(t);
  if (sch) {
    const rated = /SS(\d)(\d)/.exec(t);
    const ifMax = rated ? Math.max(lim.ifMax, Number(rated[1])) : lim.ifMax;
    const vr = rated ? Number(rated[2]) * 10 : 40;
    return {
      model: makeDiode(name, "schottky", 0.35, 0.1, 1.1, 0.04, ifMax, lim.pMaxW, `Schottky Vf 0.35 V @ 100 mA (VR ${vr} V)`, vr),
      bidirectional: false,
    };
  }
  return {
    model: makeDiode(name, "si", 0.7, 0.01, 1.8, 0.1, lim.ifMax, lim.pMaxW, "Si rectifier Vf 0.7 V @ 10 mA", 100),
    bidirectional: false,
  };
}

// ---------------------------------------------------------------------------------------------
// Regulators
// ---------------------------------------------------------------------------------------------

export interface LdoSpec {
  kind: "ldo";
  vset: number | null; // null = adjustable
  vrefAdj: number;
  vdrop: number;
  iq: number;
  vinMaxV?: number;
  iOutMaxA?: number;
  label: string;
}

export interface BuckSpec {
  kind: "buck";
  vref: number;
  dmax: number;
  eff: number;
  iq: number;
  uvlo: number;
  vinMaxV?: number;
  iOutMaxA?: number;
  fixedOut: number | null;
  label: string;
}

const BUCK_TABLE: { re: RegExp; spec: Omit<BuckSpec, "kind" | "fixedOut"> }[] = [
  { re: /TPS5430|TPS5431/, spec: { vref: 1.221, dmax: 0.87, eff: 0.88, iq: 3e-3, uvlo: 5.3, vinMaxV: 36, iOutMaxA: 3.0, label: "TI TPS5430 3A buck (Vref 1.221 V, Dmax 87%)" } },
  { re: /TPS54331|TPS54332/, spec: { vref: 0.8, dmax: 0.9, eff: 0.88, iq: 0.11e-3, uvlo: 3.5, vinMaxV: 28, iOutMaxA: 3.0, label: "TI TPS54331 buck (Vref 0.8 V)" } },
  { re: /MP1584/, spec: { vref: 0.8, dmax: 0.9, eff: 0.88, iq: 0.1e-3, uvlo: 3.3, vinMaxV: 28, iOutMaxA: 3.0, label: "MPS MP1584 3A buck (Vref 0.8 V)" } },
  { re: /MP2315|MP2307|MP2359/, spec: { vref: 0.8, dmax: 0.9, eff: 0.9, iq: 0.4e-3, uvlo: 4.0, vinMaxV: 24, iOutMaxA: 3.0, label: "MPS synchronous buck (Vref 0.8 V)" } },
  { re: /LM2596|LM2576|LM2575/, spec: { vref: 1.23, dmax: 0.95, eff: 0.8, iq: 5e-3, uvlo: 4.5, vinMaxV: 40, iOutMaxA: 3.0, label: "TI LM2596/LM2576 buck (Vref 1.23 V)" } },
  { re: /XL4015|XL4016|XL4005/, spec: { vref: 1.25, dmax: 1.0, eff: 0.88, iq: 2e-3, uvlo: 8, vinMaxV: 36, iOutMaxA: 5.0, label: "XLSEMI XL4015 buck (Vref 1.25 V)" } },
  { re: /SY8089/, spec: { vref: 0.6, dmax: 0.9, eff: 0.9, iq: 0.25e-3, uvlo: 2.7, vinMaxV: 5.5, iOutMaxA: 2.0, label: "Silergy SY8089 2A buck (Vref 0.6 V)" } },
  { re: /SY8113/, spec: { vref: 0.6, dmax: 0.9, eff: 0.9, iq: 0.25e-3, uvlo: 4.2, vinMaxV: 18, iOutMaxA: 3.0, label: "Silergy SY8113 3A buck (Vref 0.6 V)" } },
  { re: /SY8205/, spec: { vref: 0.6, dmax: 0.9, eff: 0.9, iq: 0.25e-3, uvlo: 4.5, vinMaxV: 30, iOutMaxA: 5.0, label: "Silergy SY8205 5A buck (Vref 0.6 V)" } },
  { re: /AOZ12\d\d|RT8259|ME3116|MT3608X/, spec: { vref: 0.8, dmax: 0.9, eff: 0.88, iq: 0.5e-3, uvlo: 4, vinMaxV: 28, iOutMaxA: 3.0, label: "buck (Vref 0.8 V)" } },
];

const LDO_TABLE: { re: RegExp; vdrop: number; iq: number; vinMaxV: number; iOutMaxA: number; label: string }[] = [
  { re: /AMS1117|LM1117|LD1117|TLV1117|AZ1117|SPX1117/, vdrop: 1.1, iq: 5e-3, vinMaxV: 15, iOutMaxA: 1.0, label: "1117-class LDO (Vdrop 1.1 V, Iq 5 mA)" },
  { re: /AP2112|AP2125|AP2127/, vdrop: 0.25, iq: 55e-6, vinMaxV: 6.0, iOutMaxA: 0.6, label: "Diodes AP2112 LDO (Vdrop 250 mV @ 600 mA, Iq 55 µA)" },
  { re: /AP2210/, vdrop: 0.3, iq: 60e-6, vinMaxV: 13.2, iOutMaxA: 0.3, label: "Diodes AP2210 LDO" },
  { re: /AP7361|AP7365/, vdrop: 0.3, iq: 60e-6, vinMaxV: 6.0, iOutMaxA: 1.0, label: "Diodes AP7xxx LDO" },
  { re: /XC6206/, vdrop: 0.25, iq: 1e-6, vinMaxV: 6.0, iOutMaxA: 0.25, label: "Torex XC6206 LDO (6 V / 250 mA)" },
  { re: /XC6220|XC6210/, vdrop: 0.25, iq: 1e-6, vinMaxV: 6.0, iOutMaxA: 1.0, label: "Torex XC62xx LDO" },
  { re: /MCP1700/, vdrop: 0.18, iq: 1.6e-6, vinMaxV: 6.0, iOutMaxA: 0.25, label: "Microchip MCP1700 LDO" },
  { re: /MCP1702|MCP1703/, vdrop: 0.18, iq: 2e-6, vinMaxV: 13.2, iOutMaxA: 0.25, label: "Microchip MCP1702/1703 LDO" },
  { re: /HT73\d\d/, vdrop: 0.1, iq: 4e-6, vinMaxV: 12.0, iOutMaxA: 0.25, label: "Holtek HT73xx LDO" },
  { re: /HT7[0-9]33|HT7[0-9]50|HT75/, vdrop: 0.1, iq: 4e-6, vinMaxV: 24.0, iOutMaxA: 0.1, label: "Holtek HT75xx LDO" },
  { re: /ME6211/, vdrop: 0.25, iq: 40e-6, vinMaxV: 6.0, iOutMaxA: 0.5, label: "Microne ME6211 LDO (6 V / 500 mA)" },
  { re: /RT9013|RT9080|SGM2019|TLV7\d{2}/, vdrop: 0.25, iq: 25e-6, vinMaxV: 5.5, iOutMaxA: 0.5, label: "low-dropout CMOS LDO" },
  { re: /L?78L\d\d|LM78L\d\d/, vdrop: 2.0, iq: 5e-3, vinMaxV: 30, iOutMaxA: 0.1, label: "78Lxx linear regulator (Vdrop 2 V)" },
  { re: /L?78M\d\d|LM78M\d\d/, vdrop: 2.0, iq: 5e-3, vinMaxV: 35, iOutMaxA: 0.5, label: "78Mxx linear regulator (Vdrop 2 V)" },
  { re: /L?78\d\d|LM78\d\d|MC78\d\d/, vdrop: 2.0, iq: 5e-3, vinMaxV: 35, iOutMaxA: 1.5, label: "78xx linear regulator (Vdrop 2 V)" },
  { re: /LM317|LM1086|LT1086/, vdrop: 1.3, iq: 5e-3, vinMaxV: 40, iOutMaxA: 1.5, label: "adjustable linear regulator (Vref 1.25 V)" },
];

/** Fixed output voltage from an LDO MPN / value (`AMS1117-3.3`, `AP2112K-3.3TRG1`, `78M05`, `XC6206P332`, `MCP1700-3302`, `HT7333`). */
export function ldoFixedVoltage(text: string): number | null {
  const t = text.toUpperCase();
  if (/ADJ\b|-ADJ|LM317/.test(t)) return null;
  let m = /-(\d{1,2})\.(\d{1,2})(?![0-9])/.exec(t);
  if (m) return Number(`${m[1]}.${m[2]}`);
  m = /XC62\d\d[A-Z](\d)(\d)/.exec(t);
  if (m) return Number(`${m[1]}.${m[2]}`);
  m = /MCP170[0-3]T?-(\d)(\d)/.exec(t);
  if (m) return Number(`${m[1]}.${m[2]}`);
  m = /HT7[0-9](\d)(\d)/.exec(t);
  if (m) return Number(`${m[1]}.${m[2]}`);
  m = /78(?:M|L)?(\d\d)/.exec(t);
  if (m) return Number(m[1]);
  m = /-(\d{2})(?:[A-Z]|$)/.exec(t);
  if (m && Number(m[1]) >= 12 && Number(m[1]) <= 50) return Number(m[1]) / 10;
  return parseVoltageToken(t);
}

export function regulatorSpecFor(comp: ComponentIr): LdoSpec | BuckSpec | null {
  if (!/^(U|IC|VR|REG|PS)(?:[\d_]|$)/i.test(comp.refdes)) return null;
  const t = partText(comp);
  const ratedV = comp.voltage_rating_mv && comp.voltage_rating_mv > 0 ? comp.voltage_rating_mv / 1000 : undefined;
  const buck = BUCK_TABLE.find((b) => b.re.test(t));
  if (buck) {
    const fixed = /LM2596S?-(\d+(?:\.\d)?)/.exec(t);
    return { kind: "buck", ...buck.spec, vinMaxV: buck.spec.vinMaxV ?? ratedV, fixedOut: fixed ? Number(fixed[1]) : null };
  }
  const ldo = LDO_TABLE.find((l) => l.re.test(t));
  if (ldo) {
    return { kind: "ldo", vset: ldoFixedVoltage(t), vrefAdj: 1.25, vdrop: ldo.vdrop, iq: ldo.iq, vinMaxV: ldo.vinMaxV ?? ratedV, iOutMaxA: ldo.iOutMaxA, label: ldo.label };
  }
  if (/\bBUCK\b|STEP-?DOWN|DC-?DC/.test(t) && aliasPads(comp, "FB", "VSENSE").length > 0) {
    return { kind: "buck", vref: 0.8, dmax: 0.9, eff: 0.88, iq: 1e-3, uvlo: 4, vinMaxV: ratedV, fixedOut: null, label: "generic buck (Vref 0.8 V assumed)" };
  }
  const hasVin = aliasPads(comp, "VIN", "IN").length > 0;
  const hasVout = aliasPads(comp, "VOUT", "OUT").length > 0;
  const hasGnd = aliasPads(comp, "GND", "VSS", "PGND").length > 0;
  const has3Pins = comp.pads.filter((p) => p.hole_type !== "npth").length >= 3;
  if (hasVin && hasVout && (/\bLDO\b|REGULATOR|REG_/.test(t) || (hasGnd && has3Pins))) {
    return { kind: "ldo", vset: ldoFixedVoltage(t), vrefAdj: 1.25, vdrop: 0.4, iq: 1e-3, vinMaxV: ratedV, label: "generic LDO (Vdrop 0.4 V assumed)" };
  }
  return null;
}

/** Typical average supply current of MCUs / modules (assumption, listed in the report). */
const LOAD_TABLE: { re: RegExp; amps: number; label: string }[] = [
  { re: /ESP32|ESP8266|ESP-WROOM/, amps: 0.1, label: "ESP32 module, ~100 mA average active Wi-Fi (assumed)" },
  { re: /RAK3172|RAK\d|STM32WL|LORA|SX12\d\d/, amps: 0.012, label: "LoRa module, ~12 mA RX (assumed)" },
  { re: /RP2040|RP2350/, amps: 0.025, label: "RP2040, ~25 mA active (assumed)" },
  { re: /STM32F4/, amps: 0.04, label: "STM32F4, ~40 mA active (assumed)" },
  { re: /STM32/, amps: 0.025, label: "STM32, ~25 mA active (assumed)" },
  { re: /ATMEGA|ATTINY/, amps: 0.01, label: "AVR, ~10 mA active (assumed)" },
  { re: /CH340|CP210|FT232/, amps: 0.01, label: "USB-UART bridge, ~10 mA (assumed)" },
];

// ---------------------------------------------------------------------------------------------
// Circuit representation
// ---------------------------------------------------------------------------------------------

export type Element =
  | { kind: "R"; name: string; a: string; b: string; r: number; ref?: string }
  | { kind: "C"; name: string; a: string; b: string; c: number; ref?: string }
  | { kind: "L"; name: string; a: string; b: string; l: number; rdc: number; ref?: string }
  | { kind: "V"; name: string; p: string; n: string; v: number; ref?: string; /** Transient: linear ramp 0 -> v over `ramp` seconds from t = 0. */ ramp?: number }
  | { kind: "I"; name: string; p: string; n: string; i: number; ref?: string }
  | { kind: "D"; name: string; a: string; k: string; model: DiodeModel; ref?: string }
  | { kind: "M"; name: string; d: string; g: string; s: string; model: MosModel; ref?: string }
  | { kind: "LOAD"; name: string; p: string; n: string; iload: number; vknee: number; ref?: string }
  | RegElement;

export interface RegElement {
  kind: "REG";
  name: string;
  ref: string;
  type: "ldo" | "buck";
  vin: string;
  out: string;
  gnd: string;
  /** Internal source node (behind `rout`). */
  int: string;
  rout: number;
  /** Buck: FB node servoed to `vref`. LDO-ADJ: ADJ node (Vout = V(adj) + vref). */
  fb: string | null;
  vref: number;
  /** Fixed output (LDO fixed, or buck without a usable divider: setpoint from the rail name). */
  vset: number | null;
  vdrop: number;
  dmax: number;
  eff: number;
  iq: number;
  uvlo: number;
}

export type PartRole =
  | "resistor" | "fuse" | "ferrite" | "capacitor" | "inductor"
  | "diode" | "led" | "zener" | "tvs" | "schottky"
  | "mosfet" | "ldo" | "buck" | "load";

export interface PartInfo {
  refdes: string;
  role: PartRole;
  elements: string[];
  value?: number;
  pkg?: string;
  powerRatingW?: number;
  diode?: DiodeModel;
  mos?: MosModel;
  nets: Record<string, string | null>;
  label: string;
}

export interface SourceInfo {
  name: string;
  net: string;
  node: string;
  gndNode: string;
  volts: number;
  keyed: boolean;
  connector: string | null;
  basis: string;
}

export interface RegulatorInfo {
  refdes: string;
  element: string;
  type: "ldo" | "buck";
  label: string;
  vinNet: string;
  gndNet: string;
  outNet: string;
  /** Output rail net (after the buck inductor), used for target comparison. */
  railNet: string;
  fbNet: string | null;
  rTop: { refdes: string; r: number } | null;
  rTopNet: string | null;
  rBot: { refdes: string; r: number } | null;
  fbUnknown: string[];
  vref: number;
  vsetExpected: number | null;
  targetFromName: number | null;
  vinMaxV?: number;
  iOutMaxA?: number;
  setpointBasis: string;
}

export interface Circuit {
  nodes: string[];
  elements: Element[];
  netToNode: Map<string, string>;
  nodeToNet: Map<string, string>;
  groundNets: string[];
  isolatedGrounds: { net: string; primary: string }[];
  intentionalIsolatedGrounds: string[];
  floatingGrounds: { net: string; reason: string }[];
  railShorts: { netA: string; voltsA: number; netB: string; voltsB: number }[];
  sources: SourceInfo[];
  regulators: RegulatorInfo[];
  parts: Map<string, PartInfo>;
  unknownValues: { refdes: string; value: string; role: string }[];
  notModeled: { refdes: string; reason: string }[];
  assumptions: string[];
  /** Present when the input IR was an expanded panel and SPICE simulated its canonical single tile. */
  panelInfo?: PanelInfo | null;
  /** Two-terminal "series power path" edges used to classify input groups. */
  seriesEdges: { a: string; b: string; refdes: string; protective: boolean; dir: "bi" | "fwd" }[];
}

const GROUND_RE = /^(GND|AGND|DGND|PGND|SGND|GNDA|GNDD|GNDPWR|VSS|GROUND|0|EARTH|CHASSIS|GND_?\d+)$/i;
const ISOLATED_GROUND_RE =
  /^(?:(?:HV|ISO|ISOL|ISOLATED|PRI|PRIMARY|SEC|SECONDARY|MAINS|AC|LINE|FIELD|CAN|RS485|BUS|MODBUS|ETH|POE)_?(?:[ADP]?GND|VSS|RTN|RETURN|COM)|(?:[ADP]?GND|VSS)_?(?:HV|ISO|ISOL|ISOLATED|PRI|PRIMARY|SEC|SECONDARY|MAINS|AC|LINE|FIELD|CAN|RS485|BUS|MODBUS|ETH|POE))(?:\d+)?$/i;
const GROUND_PIN_ALIAS_RE = /^(GND|AGND|DGND|PGND|SGND|GNDA|GNDD|GNDPWR|VSS|AVSS|DVSS|EPAD|GND_EP|GROUND)$/i;
const CONNECTOR_REF = /^(J|P|CN|CON|X|BT|BAT|USB|PWR)\d|^J_[A-Z0-9]/i;
const CONNECTOR_FP = /TERMINAL|BARREL|JACK|CONN|USB|HEADER|PINHEADER|JST|SCREW|BATTERY|BATT|LIPO|XT30|XT60|MOLEX|PHOENIX|DC_?JACK/i;
const UNKEYED_FP = /TERMINAL|BLOCK|SCREW|PINHEADER|PIN_HEADER|HEADER|BARREL|DC_?JACK|TESTPOINT|PAD|WIRE|SOLDER|(?:^|[^A-Z0-9])2P(?:IN)?(?:[^A-Z0-9]|$)|1X0?2\b/i;
const UNKEYED_HW_FP = /TERMINAL|BLOCK|SCREW|PINHEADER|PIN_HEADER|HEADER|BARREL|DC_?JACK|TESTPOINT|PAD|WIRE|SOLDER/i;
const JST_KEYED_FP = /(?:^|[^A-Z0-9])JST(?:[-_](?:PH|SH|XH|GH|ZH|EH|PA|VH|ZR))?(?:[^A-Z0-9]|$)/i;
const KEYED_FP = /USB[23]?[-_]?(?:C|A|B|MICRO|MINI|OTG|RECEPTACLE|PLUG)|(?:MICRO|MINI|TYPE)[-_]?USB|TYPE[-_]?C|XT30|XT60|XT90|HDMI|RJ45|RJ11/i;

export function isGroundNet(name: string): boolean {
  return GROUND_RE.test(name.trim());
}

/** Explicitly named galvanically isolated return domains (e.g. `HV_GND`, `ISO_GND`, `GND_ISO`, `SEC_GND`, `PRI_GND`). */
export function isIsolatedGroundNet(name: string): boolean {
  return ISOLATED_GROUND_RE.test(name.trim());
}

/** Non-GROUND_RE net names that look like ground typos (e.g. `GMD`) or unbonded compound/numbered grounds (`AGND1`, `GNDA1`, `MOTOR_GND`, `AVSS`). */
export function looksLikeGroundTypo(name: string): boolean {
  if (isGroundNet(name) || isIsolatedGroundNet(name)) return false;
  const u = name.trim().toUpperCase();
  if (/^[ADPS]?GND[ADPS]?(?:_?\d+)?$/.test(u)) return true;
  if (/^[ADPS]?(?:GMD|GNB|GNF|GNS|GNC|GNV|GRND|GNND|GDN|NGD)(?:_?\d+)?$/.test(u)) return true;
  if (/(?:^|_)(?:[ADPS]?GND[ADPS]?\d*|GMD|GRND|[ADPS]?VSS\d*)(?:_|$)/.test(u)) return true;
  if (/^[ADPS]?VSS[ADPS]?(?:_?\d+)?$/.test(u)) return true;
  return false;
}

function sanitizeNode(net: string): string {
  const s = net.replace(/[^A-Za-z0-9_]/g, "_").toLowerCase();
  return `n_${s}`;
}

/** Strict SPICE identifier sanitizer: replaces any char outside `[A-Za-z0-9_.-]` with `_` and guarantees non-empty. */
export function sanitizeSpiceName(raw: string): string {
  const s = raw.replace(/[^A-Za-z0-9_.-]/g, "_");
  return s.length > 0 ? s : "_";
}

/** Single-line header/comment sanitizer: replaces CR/LF and all ASCII control chars (`< 0x20`, `0x7f`) with spaces. */
export function sanitizeCommentLine(raw: string): string {
  return raw.replace(/[\x00-\x1f\x7f]+/g, " ");
}

function footprintPackage(fp: string): string | null {
  const m = /(?:^|[^0-9])(0201|0402|0603|0805|1206|1210|1812|2010|2512)(?![0-9])/.exec(fp);
  return m ? m[1] : null;
}

const RES_POWER_W: Record<string, number> = {
  "0201": 0.05, "0402": 0.063, "0603": 0.1, "0805": 0.125, "1206": 0.25, "1210": 0.5, "1812": 0.75, "2010": 0.75, "2512": 1.0,
};

function isConnector(c: ComponentIr): boolean {
  return CONNECTOR_REF.test(c.refdes) || CONNECTOR_FP.test(c.footprint_name);
}

function connectorKeyed(c: ComponentIr): boolean {
  const fp = c.footprint_name;
  if (JST_KEYED_FP.test(fp) && !UNKEYED_HW_FP.test(fp)) return true;
  if (UNKEYED_FP.test(fp)) return false;
  return KEYED_FP.test(fp);
}

export interface BuildOptions {
  /** Override MCU/module load currents by refdes (A). */
  loads?: Record<string, number>;
  /** Override input source voltages by net (V). */
  sourceVolts?: Record<string, number>;
}

function stripPrefixRecord(
  m: Record<string, number> | undefined,
  prefix: string,
): Record<string, number> | undefined {
  if (!m) return undefined;
  const out: Record<string, number> = {};
  for (const [k, v] of Object.entries(m)) {
    const stripped = k.startsWith(prefix) ? k.slice(prefix.length) : k;
    if (!(stripped in out) || !k.startsWith(prefix)) out[stripped] = v;
  }
  return out;
}

/** Build the behavioral circuit from the board IR. Never throws for per-part issues. */
export function buildCircuit(rawBoard: BoardIr, rawOpts: BuildOptions = {}): Circuit {
  const { board, panelInfo } = normalizePanelBoard(rawBoard);
  const opts: BuildOptions = panelInfo
    ? {
        ...rawOpts,
        loads: stripPrefixRecord(rawOpts.loads, panelInfo.canonicalPrefix),
        sourceVolts: stripPrefixRecord(rawOpts.sourceVolts, panelInfo.canonicalPrefix),
      }
    : rawOpts;
  const nets = board.nets ?? [];
  const netByName = new Map<string, NetIr>();
  for (const n of nets) netByName.set(n.name, n);
  // Nets referenced only via pads (older IR) still count.
  for (const c of board.components) for (const p of c.pads) if (p.net && !netByName.has(p.net)) netByName.set(p.net, { name: p.net });

  const comps = [...board.components].filter((c) => !c.dnp).sort((a, b) => (a.refdes < b.refdes ? -1 : a.refdes > b.refdes ? 1 : 0));
  const twoPads = (c: ComponentIr): [string | null, string | null] | null => {
    const cu = c.pads.filter((p) => p.hole_type !== "npth");
    if (cu.length !== 2) {
      // Multi-pad passives (e.g. 4-terminal Kelvin) use their first two distinct nets.
      const netsSeen = [...new Set(cu.map((p) => p.net).filter((n): n is string => !!n))];
      return netsSeen.length === 2 ? [netsSeen[0], netsSeen[1]] : cu.length >= 2 ? [cu[0].net ?? null, cu[1].net ?? null] : null;
    }
    return [cu[0].net ?? null, cu[1].net ?? null];
  };

  // Detect ideal node-0 ground bonds (<= 0.5 Ω jumper/resistor, ferrite bead, fuse, inductor, net-tie)
  // strictly between ground nets so non-zero bond resistors (e.g. 10 Ω) are simulated directly and
  // bonding never traverses transitively through non-ground signal nets (e.g. GND --10Ω--> SIG --10Ω--> AGND).
  const idealBondAdj = new Map<string, string[]>();
  const dcGroundBondAdj = new Map<string, string[]>();
  const directBondAdj = new Map<string, string[]>();
  const addEdge = (adj: Map<string, string[]>, a: string, b: string) => {
    if (a === b) return;
    adj.set(a, [...(adj.get(a) ?? []), b]);
    adj.set(b, [...(adj.get(b) ?? []), a]);
  };
  const addBond = (a: string, b: string, ideal: boolean) => {
    if (a === b) return;
    addEdge(directBondAdj, a, b);
    if (!isGroundNet(a) || !isGroundNet(b)) return;
    addEdge(dcGroundBondAdj, a, b);
    if (ideal) addEdge(idealBondAdj, a, b);
  };
  for (const c of comps) {
    const ref = c.refdes.toUpperCase();
    const fp = c.footprint_name.toUpperCase();
    const text = partText(c);
    const pref = /^[A-Z]+/.exec(ref)?.[0] ?? "";
    const isNetTie = pref === "NT" || pref === "JP" || /NET.?TIE|STAR.?TIE|SOLDER.?JUMPER/.test(`${fp} ${text}`);
    if (isNetTie) {
      const cuNets = [...new Set(c.pads.filter((p) => p.hole_type !== "npth" && p.net).map((p) => p.net!))];
      for (let i = 1; i < cuNets.length; i++) addBond(cuNets[0], cuNets[i], true);
      continue;
    }
    if (pref === "R" || pref === "F" || pref === "FB" || pref === "PTC" || /^(RES|R)_/.test(fp)) {
      const pn = twoPads(c);
      if (!pn || !pn[0] || !pn[1]) continue;
      const isFuse = pref === "F" || pref === "PTC" || /PTC|FUSE|POLY/.test(text);
      const isBead = pref === "FB" || /FERRITE|BEAD|@\s*100\s*MHZ/.test(text);
      const r = parsePassiveValue(c.value, "R");
      if (isFuse || isBead || (r !== null && r <= 0.5)) addBond(pn[0], pn[1], true);
      else if (r !== null && r <= 100) addBond(pn[0], pn[1], false);
      continue;
    }
    if (pref === "L" || /^(IND|L)_/.test(fp)) {
      const pn = twoPads(c);
      if (pn && pn[0] && pn[1]) addBond(pn[0], pn[1], true);
    }
  }

  const groundNets = [...netByName.keys()].filter(isGroundNet).sort();
  const primaryGround =
    groundNets.find((g) => g.toUpperCase() === "GND") ??
    groundNets.find((g) => g.toUpperCase() === "GROUND") ??
    groundNets.find((g) => g === "0") ??
    groundNets.find((g) => g.toUpperCase() === "VSS") ??
    groundNets[0] ??
    null;

  const groundReach = (adj: Map<string, string[]>, start: string | null): Set<string> => {
    const seen = new Set<string>();
    if (!start) return seen;
    seen.add(start);
    const st = [start];
    while (st.length) {
      const cur = st.pop()!;
      for (const nb of adj.get(cur) ?? []) {
        if (!isGroundNet(nb) || seen.has(nb)) continue;
        seen.add(nb);
        st.push(nb);
      }
    }
    return seen;
  };
  const bondedToPrimary = groundReach(idealBondAdj, primaryGround);
  const dcBondedToPrimary = groundReach(dcGroundBondAdj, primaryGround);

  const netToNode = new Map<string, string>();
  const nodeToNet = new Map<string, string>();
  const used = new Set<string>(["0"]);
  const bondedGrounds: string[] = [];
  const isolatedGrounds: Circuit["isolatedGrounds"] = [];
  for (const g of groundNets) {
    if (g === primaryGround || bondedToPrimary.has(g)) {
      netToNode.set(g, "0");
      bondedGrounds.push(g);
    } else if (primaryGround && !dcBondedToPrimary.has(g)) {
      isolatedGrounds.push({ net: g, primary: primaryGround });
    }
  }
  for (const name of [...netByName.keys()].sort()) {
    if (netToNode.has(name)) continue;
    let node = sanitizeNode(name);
    for (let k = 2; used.has(node); k++) node = `${sanitizeNode(name)}_${k}`;
    used.add(node);
    netToNode.set(name, node);
    nodeToNet.set(node, name);
  }
  nodeToNet.set("0", primaryGround ?? "GND");

  const elements: Element[] = [];
  const parts = new Map<string, PartInfo>();
  const unknownValues: Circuit["unknownValues"] = [];
  const notModeled: Circuit["notModeled"] = [];
  const assumptions: string[] = [];
  if (panelInfo) {
    assumptions.push(
      `Panelized board detected (${panelInfo.cols}x${panelInfo.rows} tiles); simulating canonical tile ${panelInfo.canonicalTile}`,
    );
  }
  const seriesEdges: Circuit["seriesEdges"] = [];
  const extraNodes: string[] = [];
  const nodeOf = (net: string | null): string | null => (net ? netToNode.get(net) ?? null : null);
  const newNode = (base: string) => {
    const stem = base.toLowerCase().replace(/[^a-z0-9_]/g, "_");
    let n = stem;
    for (let k = 2; used.has(n); k++) n = `${stem}_${k}`;
    used.add(n);
    extraNodes.push(n);
    return n;
  };

  const regComps: { comp: ComponentIr; spec: LdoSpec | BuckSpec }[] = [];

  for (const c of comps) {
    const ref = c.refdes.toUpperCase();
    const refSafe = sanitizeSpiceName(c.refdes);
    const fp = c.footprint_name.toUpperCase();
    const text = partText(c);
    const pref = /^[A-Z]+/.exec(ref)?.[0] ?? "";

    // --- Regulators & loads (U / IC) are handled after passives (FB divider needs the resistor map)
    const reg = regulatorSpecFor(c);
    if (reg) {
      regComps.push({ comp: c, spec: reg });
      continue;
    }

    if (pref === "R" || pref === "F" || pref === "FB" || pref === "PTC" || /^(RES|R)_/.test(fp)) {
      const pn = twoPads(c);
      if (!pn) {
        notModeled.push({ refdes: c.refdes, reason: "resistor without 2 copper pads" });
        continue;
      }
      const [na, nb] = [nodeOf(pn[0]), nodeOf(pn[1])];
      const isFuse = pref === "F" || pref === "PTC" || /PTC|FUSE|POLY/.test(text);
      const isBead = pref === "FB" || /FERRITE|BEAD|@\s*100\s*MHZ/.test(text);
      let r = parsePassiveValue(c.value, "R");
      let role: PartRole = "resistor";
      if (isFuse) {
        role = "fuse";
        r = r && r < 10 ? r : 0.05;
      } else if (isBead) {
        role = "ferrite";
        r = 0.1;
      }
      if (!na || !nb) {
        notModeled.push({ refdes: c.refdes, reason: "resistor terminal unconnected" });
        continue;
      }
      if (r === null) {
        unknownValues.push({ refdes: c.refdes, value: c.value ?? "", role: "resistor" });
        continue;
      }
      const pkg = footprintPackage(fp);
      const ratingW = c.power_rating_mw ? c.power_rating_mw / 1000 : pkg ? RES_POWER_W[pkg] : fp.includes("AXIAL") || c.mount_type === "tht" ? 0.25 : undefined;
      const name = `R${refSafe}`;
      elements.push({ kind: "R", name, a: na, b: nb, r, ref: c.refdes });
      parts.set(c.refdes, { refdes: c.refdes, role, elements: [name], value: r, pkg: pkg ?? undefined, powerRatingW: ratingW, nets: { a: pn[0], b: pn[1] }, label: role === "fuse" ? "fuse/PTC 50 mΩ" : role === "ferrite" ? "ferrite bead 0.1 Ω" : `${c.value}` });
      if (role !== "resistor" || r <= 1) seriesEdges.push({ a: pn[0]!, b: pn[1]!, refdes: c.refdes, protective: false, dir: "bi" });
      continue;
    }

    if (pref === "C" || /^(CAP|C)_/.test(fp)) {
      const pn = twoPads(c);
      const [na, nb] = pn ? [nodeOf(pn[0]), nodeOf(pn[1])] : [null, null];
      if (!pn || !na || !nb) continue;
      const cv = parsePassiveValue(c.value, "C");
      if (cv === null) {
        unknownValues.push({ refdes: c.refdes, value: c.value ?? "", role: "capacitor" });
        continue;
      }
      const name = `C${refSafe}`;
      elements.push({ kind: "C", name, a: na, b: nb, c: cv, ref: c.refdes });
      parts.set(c.refdes, { refdes: c.refdes, role: "capacitor", elements: [name], value: cv, nets: { a: pn[0], b: pn[1] }, label: `${c.value}` });
      continue;
    }

    if (pref === "L" || /^(IND|L)_/.test(fp)) {
      const pn = twoPads(c);
      const [na, nb] = pn ? [nodeOf(pn[0]), nodeOf(pn[1])] : [null, null];
      if (!pn || !na || !nb) continue;
      const lv = parsePassiveValue(c.value, "L");
      const name = `L${refSafe}`;
      if (lv === null) unknownValues.push({ refdes: c.refdes, value: c.value ?? "", role: "inductor (DC short assumed)" });
      elements.push({ kind: "L", name, a: na, b: nb, l: lv ?? 10e-6, rdc: 0.02, ref: c.refdes });
      parts.set(c.refdes, { refdes: c.refdes, role: "inductor", elements: [name], value: lv ?? undefined, nets: { a: pn[0], b: pn[1] }, label: `${c.value} (DCR 20 mΩ)` });
      seriesEdges.push({ a: pn[0]!, b: pn[1]!, refdes: c.refdes, protective: false, dir: "bi" });
      continue;
    }

    if (pref === "D" || pref === "LED" || pref === "ZD" || pref === "TVS" || /^(DIODE|LED|D)_/.test(fp)) {
      const cu = c.pads.filter((p) => p.hole_type !== "npth");
      const aAlias = aliasPads(c, "A", "ANODE", "+")[0] ?? null;
      const kAlias = aliasPads(c, "K", "CATHODE", "C", "-")[0] ?? null;
      let aPad = aAlias;
      let kPad = kAlias;
      if (cu.length === 2 && !aAlias && !kAlias) {
        // KiCad IPC-7351 2-pin diode/LED footprints (`D_*`, `LED_*`) use pad "1" = Cathode (K), pad "2" = Anode (A).
        const fpBase = fp.includes(":") ? fp.slice(fp.lastIndexOf(":") + 1) : fp;
        const p1 = cu.find((p) => p.id === "1");
        const p2 = cu.find((p) => p.id === "2");
        if (/^(D|LED)_/.test(fpBase) && p1 && p2) {
          kPad = p1.id;
          aPad = p2.id;
        } else {
          aPad = cu[0].id;
          kPad = cu[1].id;
        }
      } else if (cu.length === 2) {
        if (!aPad) aPad = cu.find((p) => p.id !== kPad)?.id ?? null;
        if (!kPad) kPad = cu.find((p) => p.id !== aPad)?.id ?? null;
      }
      if (!aPad || !kPad || cu.length > 2) {
        notModeled.push({ refdes: c.refdes, reason: `multi-pin diode package (${cu.length} pads) not modeled` });
        continue;
      }
      const an = padNet(c, aPad);
      const kn = padNet(c, kPad);
      const [na, nk] = [nodeOf(an), nodeOf(kn)];
      if (!na || !nk) continue;
      const { model, bidirectional } = diodeModelFor(c, `D_${refSafe}`.toUpperCase());
      const role: PartRole = model.kind === "led" ? "led" : model.kind === "zener" ? "zener" : model.kind === "tvs" ? "tvs" : model.kind === "schottky" ? "schottky" : "diode";
      const names: string[] = [];
      if (bidirectional) {
        const mid = newNode(`${c.refdes}_mid`);
        elements.push({ kind: "D", name: `D${refSafe}a`, a: mid, k: nk, model, ref: c.refdes });
        elements.push({ kind: "D", name: `D${refSafe}b`, a: mid, k: na, model, ref: c.refdes });
        names.push(`D${refSafe}a`, `D${refSafe}b`);
      } else {
        elements.push({ kind: "D", name: `D${refSafe}`, a: na, k: nk, model, ref: c.refdes });
        names.push(`D${refSafe}`);
      }
      parts.set(c.refdes, { refdes: c.refdes, role, elements: names, diode: model, nets: { a: an, k: kn }, label: model.label });
      if ((role === "diode" || role === "schottky") && an && kn && !isGroundNet(an) && !isGroundNet(kn)) {
        seriesEdges.push({ a: an, b: kn, refdes: c.refdes, protective: true, dir: "fwd" });
      }
      continue;
    }

    if (pref === "Q" || pref === "M" || pref === "FET") {
      const g = aliasPads(c, "G", "GATE")[0];
      const d = aliasPads(c, "D", "DRAIN")[0];
      const s = aliasPads(c, "S", "SOURCE")[0];
      if (!g || !d || !s) {
        const bjt = aliasPads(c, "B", "BASE").length > 0;
        notModeled.push({ refdes: c.refdes, reason: bjt ? "BJT not modeled (MOSFETs only)" : "transistor without G/D/S pin aliases" });
        continue;
      }
      const [gn, dn, sn] = [padNet(c, g), padNet(c, d), padNet(c, s)];
      const gNode = nodeOf(gn) ?? newNode(`${c.refdes}_g_float`);
      const [dNode, sNode] = [nodeOf(dn), nodeOf(sn)];
      if (!dNode || !sNode) {
        notModeled.push({ refdes: c.refdes, reason: "MOSFET drain/source unconnected" });
        continue;
      }
      const model = mosfetModelFor(c, `M_${refSafe}`.toUpperCase());
      const body = makeDiode(`DB_${refSafe}`.toUpperCase(), "body", 0.8, 1, 1.0, 0.01, 10, model.pMaxW, "MOSFET body diode", model.vdsMax * 1.1);
      elements.push({ kind: "M", name: `M${refSafe}`, d: dNode, g: gNode, s: sNode, model, ref: c.refdes });
      // Body diode: N-channel source -> drain, P-channel drain -> source.
      if (model.type === "N") elements.push({ kind: "D", name: `DB${refSafe}`, a: sNode, k: dNode, model: body, ref: c.refdes });
      else elements.push({ kind: "D", name: `DB${refSafe}`, a: dNode, k: sNode, model: body, ref: c.refdes });
      parts.set(c.refdes, { refdes: c.refdes, role: "mosfet", elements: [`M${refSafe}`, `DB${refSafe}`], mos: model, nets: { g: gn, d: dn, s: sn }, label: model.label });
      if (dn && sn && !isGroundNet(dn) && !isGroundNet(sn)) seriesEdges.push({ a: dn, b: sn, refdes: c.refdes, protective: true, dir: "bi" });
      continue;
    }

    if (/^(U|IC|MOD|M)\d/i.test(c.refdes) || /MODULE|WROOM|MINI-1/.test(fp)) {
      const load = opts.loads?.[c.refdes] !== undefined ? { amps: opts.loads[c.refdes], label: "user-specified load" } : LOAD_TABLE.find((l) => l.re.test(`${text} ${fp}`));
      if (load) {
        const supplyPin = c.pads.find((p) => p.pin_type === "pwr_in" && p.net && !isGroundNet(p.net) && !isIsolatedGroundNet(p.net));
        const sn = supplyPin?.net ?? aliasNet(c, "3V3", "VDD", "VCC", "IOVDD", "VBAT", "VIN");
        const gn = c.pads.find((p) => p.net && (isGroundNet(p.net) || isIsolatedGroundNet(p.net)))?.net ?? null;
        const [p, n] = [nodeOf(sn), nodeOf(gn)];
        if (p && n && sn) {
          const vnom = netNameVoltage(sn) ?? 3.3;
          elements.push({ kind: "LOAD", name: `I${refSafe}`, p, n, iload: load.amps, vknee: 0.9 * vnom, ref: c.refdes });
          parts.set(c.refdes, { refdes: c.refdes, role: "load", elements: [`I${refSafe}`], nets: { vdd: sn, gnd: gn }, label: load.label });
          assumptions.push(`${c.refdes}: ${load.label} on ${sn}`);
          continue;
        }
      }
      notModeled.push({ refdes: c.refdes, reason: "IC without a behavioral model (open circuit)" });
      continue;
    }
    // connectors, switches, crystals, test points, mechanical: intentionally not simulated
  }

  // --- Regulators (need the resistor map for FB dividers)
  const regulators: RegulatorInfo[] = [];
  const resistorsOn = (net: string) =>
    [...parts.values()].filter((p) => p.role === "resistor" && (p.nets.a === net || p.nets.b === net));
  for (const { comp: c, spec } of regComps) {
    const vinNet = aliasNet(c, "VIN", "IN", "VI", "VCC");
    const gndNet = aliasNet(c, "GND", "VSS", "PGND") ?? c.pads.find((p) => p.net && (isGroundNet(p.net) || isIsolatedGroundNet(p.net)))?.net ?? null;
    const outNet = spec.kind === "buck" ? aliasNet(c, "PH", "SW", "LX", "VSW") : aliasNet(c, "VOUT", "OUT", "VO");
    const fbNet = aliasNet(c, "FB", "VSENSE", "ADJ", "VFB");
    const [vin, gnd, out] = [nodeOf(vinNet), nodeOf(gndNet), nodeOf(outNet)];
    if (!vin || !gnd || !out || !vinNet || !outNet) {
      notModeled.push({ refdes: c.refdes, reason: `${spec.kind.toUpperCase()} pins VIN/GND/${spec.kind === "buck" ? "SW(PH)" : "VOUT"} not all connected` });
      continue;
    }
    // Output rail: buck -> the net on the far side of the inductor from SW; LDO -> VOUT net.
    let railNet = outNet;
    if (spec.kind === "buck") {
      const ind = [...parts.values()].find((p) => p.role === "inductor" && (p.nets.a === outNet || p.nets.b === outNet));
      if (ind) railNet = (ind.nets.a === outNet ? ind.nets.b : ind.nets.a) ?? outNet;
    }
    const targetFromName = netNameVoltage(railNet);
    // Feedback divider: R_top FB <-> railNet (preferring railNet/outNet, flagging if miswired), R_bot FB <-> GND
    let rTop: RegulatorInfo["rTop"] = null;
    let rTopNet: string | null = null;
    let rBot: RegulatorInfo["rBot"] = null;
    const fbUnknown: string[] = [];
    if (fbNet && !(spec.kind === "ldo" && spec.vset !== null)) {
      const nonGndTops: { refdes: string; r: number; other: string }[] = [];
      for (const p of resistorsOn(fbNet)) {
        const other = p.nets.a === fbNet ? p.nets.b : p.nets.a;
        if (!other) continue;
        if (isGroundNet(other)) rBot = rBot ?? { refdes: p.refdes, r: p.value! };
        else nonGndTops.push({ refdes: p.refdes, r: p.value!, other });
      }
      const exactTop = nonGndTops.find((x) => x.other === railNet || x.other === outNet) ?? nonGndTops[0] ?? null;
      if (exactTop) {
        rTop = { refdes: exactTop.refdes, r: exactTop.r };
        rTopNet = exactTop.other;
      }
      for (const u of unknownValues) {
        const comp = comps.find((x) => x.refdes === u.refdes);
        if (comp && comp.pads.some((p) => p.net === fbNet)) fbUnknown.push(`${u.refdes} '${u.value}'`);
      }
    }
    const name = `X${sanitizeSpiceName(c.refdes)}`;
    const int = newNode(`${c.refdes}_int`);
    let vset: number | null = null;
    const vref = spec.kind === "buck" ? spec.vref : spec.vrefAdj;
    let fbNode: string | null = null;
    let basis: string;
    let vsetExpected: number | null = null;
    if (spec.kind === "ldo" && spec.vset !== null) {
      vset = spec.vset;
      vsetExpected = spec.vset;
      basis = `fixed ${spec.vset} V (from MPN)`;
    } else if (rTop && rBot && fbNet) {
      fbNode = nodeOf(fbNet);
      // Buck: Vout = Vref (1 + Rtop/Rbot). ADJ LDO (LM317 convention, Vref across OUT-ADJ = Rtop): Vout = Vref (1 + Rbot/Rtop).
      vsetExpected = spec.kind === "buck" ? vref * (1 + rTop.r / rBot.r) : vref * (1 + rBot.r / rTop.r);
      basis = `FB divider ${rTop.refdes} ${fmtR(rTop.r)} / ${rBot.refdes} ${fmtR(rBot.r)} -> Vref ${vref} V x (1 + ${spec.kind === "buck" ? "Rtop/Rbot" : "Rbot/Rtop"}) = ${vsetExpected.toFixed(3)} V`;
      if (spec.kind === "ldo") {
        // ADJ LDO: Vout = V(adj) + Vref; ADJ pin is the divider midpoint.
        fbNode = nodeOf(fbNet);
      }
    } else if (spec.kind === "buck" && spec.fixedOut !== null) {
      vset = spec.fixedOut;
      vsetExpected = spec.fixedOut;
      basis = `fixed-output variant ${spec.fixedOut} V`;
    } else if (targetFromName !== null) {
      vset = targetFromName;
      basis = `ASSUMED ${targetFromName} V from rail name '${railNet}' (FB divider ${fbUnknown.length ? `values unknown: ${fbUnknown.join(", ")}` : "not found"})`;
      assumptions.push(`${c.refdes}: setpoint ${basis}`);
    } else {
      notModeled.push({ refdes: c.refdes, reason: "regulator setpoint unknown (no FB divider values and no voltage in rail name)" });
      continue;
    }
    const el: RegElement = {
      kind: "REG",
      name,
      ref: c.refdes,
      type: spec.kind,
      vin,
      out,
      gnd,
      int,
      rout: 0.01,
      fb: fbNode,
      vref,
      vset,
      vdrop: spec.kind === "ldo" ? spec.vdrop : 0,
      dmax: spec.kind === "buck" ? spec.dmax : 1,
      eff: spec.kind === "buck" ? spec.eff : 1,
      iq: spec.iq,
      uvlo: spec.kind === "buck" ? spec.uvlo : 0,
    };
    elements.push(el);
    parts.set(c.refdes, { refdes: c.refdes, role: spec.kind, elements: [name], nets: { vin: vinNet, out: outNet, gnd: gndNet, fb: fbNet }, label: spec.label });
    regulators.push({
      refdes: c.refdes,
      element: name,
      type: spec.kind,
      label: spec.label,
      vinNet,
      gndNet: gndNet!,
      outNet,
      railNet,
      fbNet,
      rTop,
      rTopNet,
      rBot,
      fbUnknown,
      vref,
      vsetExpected,
      targetFromName,
      vinMaxV: spec.vinMaxV,
      iOutMaxA: spec.iOutMaxA,
      setpointBasis: basis,
    });
  }

  // --- Input supply detection
  // Downstream of a regulator = reachable from its output via R/L/fuse/FET edges or forward diodes.
  // Candidates = connector / power_source() nets with a known voltage that are not downstream;
  // roots are picked by score and each root "covers" everything it feeds (fuse -> FET -> rail chain).
  // Conflicting power_source rails sharing a low-Z path are NEVER silently dropped — both are instantiated
  // and flagged in `railShorts`.
  const regOutNets = new Set<string>();
  const regOutVolts = new Map<string, number>();
  for (const r of regulators) {
    regOutNets.add(r.outNet);
    regOutNets.add(r.railNet);
    const rv = r.vsetExpected ?? r.targetFromName;
    if (rv !== null) {
      regOutVolts.set(r.outNet, rv);
      regOutVolts.set(r.railNet, rv);
    }
  }
  const fwd = new Map<string, string[]>();
  const addArc = (a: string, b: string) => fwd.set(a, [...(fwd.get(a) ?? []), b]);
  const lowZAdj = new Map<string, string[]>();
  const addLowZ = (a: string, b: string) => {
    lowZAdj.set(a, [...(lowZAdj.get(a) ?? []), b]);
    lowZAdj.set(b, [...(lowZAdj.get(b) ?? []), a]);
  };
  for (const e of seriesEdges) {
    if (isGroundNet(e.a) || isGroundNet(e.b)) continue;
    addArc(e.a, e.b);
    if (e.dir === "bi") addArc(e.b, e.a);
    if (!e.protective && e.dir === "bi") addLowZ(e.a, e.b);
  }
  const reach = (starts: Iterable<string>): Set<string> => {
    const seen = new Set<string>(starts);
    const stack = [...seen];
    while (stack.length) {
      const cur = stack.pop()!;
      for (const nb of fwd.get(cur) ?? []) if (!seen.has(nb)) (seen.add(nb), stack.push(nb));
    }
    return seen;
  };
  const lowZReach = (start: string): Set<string> => {
    const seen = new Set<string>([start]);
    const stack = [start];
    while (stack.length) {
      const cur = stack.pop()!;
      for (const nb of lowZAdj.get(cur) ?? []) if (!seen.has(nb)) (seen.add(nb), stack.push(nb));
    }
    return seen;
  };
  const downstream = reach(regOutNets);
  const allComps = [...board.components].sort((a, b) => (a.refdes < b.refdes ? -1 : a.refdes > b.refdes ? 1 : 0));
  const connectorsOn = new Map<string, ComponentIr[]>();
  for (const c of allComps) {
    if (!isConnector(c)) continue;
    for (const p of c.pads) if (p.net) connectorsOn.set(p.net, [...(connectorsOn.get(p.net) ?? []), c]);
  }
  type Cand = { net: string; volts: number; score: number; basis: string; conn: ComponentIr | null; isPowerSource: boolean };
  const cands: Cand[] = [];
  const railShorts: Circuit["railShorts"] = [];
  const seenShortPairs = new Set<string>();
  const recordRailShort = (netA: string, voltsA: number, netB: string, voltsB: number) => {
    const key = netA < netB ? `${netA}\0${netB}` : `${netB}\0${netA}`;
    if (seenShortPairs.has(key)) return;
    seenShortPairs.add(key);
    railShorts.push(netA < netB ? { netA, voltsA, netB, voltsB } : { netA: netB, voltsA: voltsB, netB: netA, voltsB: voltsA });
  };
  const OUTPUT_CONN_RE = /(?:^|_)(?:OUT|OUTPUT|LED|RGB|STRIP|MOTOR|LOAD|FAN|RELAY|COIL|SOLENOID|SERVO|SPK|SPEAKER|SENSOR|SENS|DISP|LCD|OLED)(?:_|$|\d)/i;
  for (const [name, net] of [...netByName.entries()].sort((a, b) => (a[0] < b[0] ? -1 : 1))) {
    if (isGroundNet(name) || isIsolatedGroundNet(name)) continue;
    const conns = connectorsOn.get(name) ?? [];
    if (conns.length === 0 && !net.power_source && opts.sourceVolts?.[name] === undefined) continue;
    const isBatRail = isBatteryNetName(name);
    const explicitName = explicitNetNameVoltage(name);
    // `class.voltage_mv` is often a clearance class (e.g. 30 V on LED-strip outputs), so it only names a
    // supply voltage for nets explicitly declared with power_source() or battery rails without an explicit
    // voltage in the net name (e.g. `VBAT` with class voltage 7400 mV = 2S LiPo).
    const fromClass = (net.power_source || isBatRail) && net.class?.voltage_mv ? net.class.voltage_mv / 1000 : null;
    const fromBatDefault = isBatRail ? DEFAULT_BATTERY_VOLTS : null;
    const volts = opts.sourceVolts?.[name] ?? explicitName ?? fromClass ?? fromBatDefault;
    if (volts === null || !(volts > 0)) continue;
    if (downstream.has(name)) {
      // Do NOT let a 0R/low-Z short from a regulator output swallow an independent power_source of a different voltage.
      let shortWithReg = false;
      if (!regOutNets.has(name) && (net.power_source || conns.length > 0)) {
        const lz = lowZReach(name);
        for (const ro of regOutNets) {
          if (!lz.has(ro)) continue;
          const rv = regOutVolts.get(ro);
          if (rv !== undefined && Math.abs(volts - rv) > 0.25) {
            recordRailShort(name, volts, ro, rv);
            shortWithReg = true;
          }
        }
      }
      if (!shortWithReg) continue;
    }
    let score = 0;
    if (/^(VIN|V_IN|IN|INPUT|VEXT|DCIN|DC_IN|VBAT|V_BAT|VBATT|BATT|BAT|LIPO|VSUP|VSUPPLY|PWR_IN|VPWR|VCC_IN)|_(IN|INPUT|RAW|UNPROT)$/i.test(name)) score += 4;
    const isOutConn = (c: ComponentIr) => OUTPUT_CONN_RE.test(c.refdes) || /OUT/i.test(c.value ?? "") || OUTPUT_CONN_RE.test(c.value ?? "");
    const conn =
      conns.find((c) => !c.dnp && !isOutConn(c)) ??
      conns.find((c) => !isOutConn(c)) ??
      conns.find((c) => !c.dnp) ??
      conns[0] ??
      null;
    if (conns.length) score += 2;
    if (conn && /\bIN\b|INPUT|PWR|POWER|DC|BAT|BATT|LIPO|SUPPLY/i.test(`${conn.refdes} ${conn.value ?? ""}`)) score += 1;
    if (conns.length && conns.every(isOutConn)) score -= 3;
    if (net.power_source) score += 1;
    const basis =
      opts.sourceVolts?.[name] !== undefined
        ? "user override"
        : explicitName !== null
          ? `net name '${name}'`
          : fromClass !== null
            ? `net class voltage ${fromClass} V`
            : `battery rail '${name}' (default 1S LiPo ${DEFAULT_BATTERY_VOLTS} V)`;
    cands.push({ net: name, volts, score, basis, conn, isPowerSource: Boolean(net.power_source) });
  }
  // Strict upstream topological rank: a candidate strictly upstream of another (e.g. `24V_IN --D_REV--> 24V`)
  // always sorts ahead of downstream rails so an output connector (e.g. `J_RGB`) on a protected rail is never
  // promoted to an independent reverse-polarity input source.
  const candReach = new Map<string, Set<string>>();
  for (const c of cands) candReach.set(c.net, reach([c.net]));
  const inDegree = new Map<string, number>();
  for (const c of cands) {
    let deg = 0;
    for (const other of cands) {
      if (other.net === c.net) continue;
      if (candReach.get(other.net)!.has(c.net) && !candReach.get(c.net)!.has(other.net)) deg++;
    }
    inDegree.set(c.net, deg);
  }
  cands.sort(
    (a, b) =>
      (inDegree.get(a.net)! - inDegree.get(b.net)!) ||
      (b.score - a.score) ||
      (b.volts - a.volts) ||
      (a.net < b.net ? -1 : 1),
  );
  const coveredBy = new Map<string, Cand>();
  const sources: SourceInfo[] = [];
  for (const best of cands) {
    const prev = coveredBy.get(best.net);
    if (prev) {
      const diffVolts = Math.abs(best.volts - prev.volts) > 0.25;
      const sharesLowZ = lowZReach(best.net).has(prev.net);
      if (diffVolts && sharesLowZ) {
        recordRailShort(prev.net, prev.volts, best.net, best.volts);
      }
      if (!diffVolts) continue;
    }
    for (const n of candReach.get(best.net)!) {
      if (!coveredBy.has(n)) coveredBy.set(n, best);
    }
    const node = netToNode.get(best.net)!;
    // If this input connector returns exclusively to a galvanically isolated ground net (e.g. `HV_GND`),
    // reference the voltage source to that isolated return node rather than primary node 0.
    let gndNode = "0";
    if (best.conn) {
      const connHasPrimaryGnd = best.conn.pads.some((p) => p.net && netToNode.get(p.net) === "0");
      if (!connHasPrimaryGnd) {
        const isoPad = best.conn.pads.find((p) => p.net && isIsolatedGroundNet(p.net));
        if (isoPad?.net) gndNode = netToNode.get(isoPad.net) ?? "0";
      }
    }
    const name = `VIN_${best.net.replace(/[^A-Za-z0-9_]/g, "_")}`.toUpperCase();
    elements.push({ kind: "V", name, p: node, n: gndNode, v: best.volts });
    sources.push({ name, net: best.net, node, gndNode, volts: best.volts, keyed: best.conn ? connectorKeyed(best.conn) : false, connector: best.conn?.refdes ?? null, basis: best.basis });
    assumptions.push(`${best.volts} V DC source on ${best.net} (${best.basis}${best.conn ? `, connector ${best.conn.refdes}` : ", power_source()"}${gndNode !== "0" ? `, ref ${nodeToNet.get(gndNode)}` : ""})`);
  }
  // Also check any instantiated sources of different voltages that share a low-Z path (in case one wasn't covered via reach)
  for (let i = 0; i < sources.length; i++) {
    const lz = lowZReach(sources[i].net);
    for (let j = i + 1; j < sources.length; j++) {
      if (lz.has(sources[j].net) && Math.abs(sources[i].volts - sources[j].volts) > 0.25) {
        recordRailShort(sources[i].net, sources[i].volts, sources[j].net, sources[j].volts);
      }
    }
  }
  // Detect low-Z shorts between two distinct regulator output rails (e.g. 5V LDO output bridged via 0R to 3V3 LDO output)
  for (let i = 0; i < regulators.length; i++) {
    const rA = regulators[i];
    const vA = rA.vsetExpected ?? rA.targetFromName;
    if (vA === null) continue;
    const lzRail = lowZReach(rA.railNet);
    const lzOut = rA.outNet === rA.railNet ? lzRail : lowZReach(rA.outNet);
    for (let j = i + 1; j < regulators.length; j++) {
      const rB = regulators[j];
      const vB = rB.vsetExpected ?? rB.targetFromName;
      if (vB === null || Math.abs(vA - vB) <= 0.25) continue;
      if (
        rA.railNet === rB.railNet ||
        rA.outNet === rB.outNet ||
        lzRail.has(rB.railNet) ||
        lzRail.has(rB.outNet) ||
        lzOut.has(rB.railNet) ||
        lzOut.has(rB.outNet)
      ) {
        const labelB = rA.railNet === rB.railNet ? `${rB.refdes} (${rB.railNet})` : rB.railNet;
        recordRailShort(rA.railNet, vA, labelB, vB);
      }
    }
  }
  sources.sort((a, b) => (a.name < b.name ? -1 : 1));
  if (bondedGrounds.length > 1) assumptions.push(`ground nets ${bondedGrounds.join(", ")} bonded to primary ${primaryGround} and mapped to node 0`);

  // Detect floating non-GROUND_RE ground nets (e.g. typo `GMD` or unbonded `GND`-alias pins tied only via GLEAK).
  // Explicitly named galvanically isolated return domains (`HV_GND`, `ISO_GND`, `SEC_GND`, `PRI_GND`, ...)
  // are intentional isolated returns and recorded as informational only — never hard `floating_ground` errors.
  const floatingGrounds: Circuit["floatingGrounds"] = [];
  const intentionalIsolatedGrounds: string[] = [];
  const isolatedSet = new Set(isolatedGrounds.map((g) => g.net));
  const groundPinNets = new Map<string, string[]>();
  for (const c of comps) {
    for (const [alias, padIds] of Object.entries(c.pin_aliases ?? {})) {
      if (!GROUND_PIN_ALIAS_RE.test(alias)) continue;
      for (const pid of padIds) {
        const net = padNet(c, pid);
        if (net && !isGroundNet(net)) {
          groundPinNets.set(net, [...(groundPinNets.get(net) ?? []), `${c.refdes}.${alias}`]);
        }
      }
    }
  }
  for (const name of [...netByName.keys()].sort()) {
    if (netToNode.get(name) === "0" || isolatedSet.has(name) || bondedToPrimary.has(name) || dcBondedToPrimary.has(name)) continue;
    if ((directBondAdj.get(name) ?? []).some((nb) => dcBondedToPrimary.has(nb))) continue;
    if (isIsolatedGroundNet(name)) {
      intentionalIsolatedGrounds.push(name);
      assumptions.push(`isolated return domain '${name}' kept galvanically separated from ${primaryGround ?? "GND"}`);
      continue;
    }
    const pinRefs = groundPinNets.get(name);
    const typo = looksLikeGroundTypo(name);
    if (typo || (pinRefs && pinRefs.length > 0)) {
      const why = typo && pinRefs?.length
        ? `net '${name}' looks like a ground typo/island and feeds ground pin(s) ${pinRefs.join(", ")} without a DC bond to ${primaryGround ?? "GND"} (only tied via 1 GΩ GLEAK)`
        : typo
          ? `net '${name}' looks like a ground typo/island (not in primary ground set) with no DC bond to ${primaryGround ?? "GND"} (only tied via 1 GΩ GLEAK)`
          : `net '${name}' feeds ground pin(s) ${pinRefs!.join(", ")} with no DC bond to ${primaryGround ?? "GND"} (only tied via 1 GΩ GLEAK)`;
      floatingGrounds.push({ net: name, reason: why });
    }
  }
  if (groundNets.length === 0 && intentionalIsolatedGrounds.length === 0 && sources.length > 0 && floatingGrounds.length === 0) {
    floatingGrounds.push({
      net: "GND",
      reason: "no reference ground net (GND/VSS) found on the board; return paths are floating (tied only via 1 GΩ GLEAK)",
    });
  }

  const nodeList = [...new Set([...[...netToNode.values()].filter((n) => n !== "0"), ...extraNodes])].sort();
  return {
    nodes: nodeList,
    elements,
    netToNode,
    nodeToNet,
    groundNets,
    isolatedGrounds,
    intentionalIsolatedGrounds,
    floatingGrounds,
    railShorts,
    sources,
    regulators,
    parts,
    unknownValues,
    notModeled,
    assumptions,
    panelInfo,
    seriesEdges,
  };
}

export function fmtR(r: number): string {
  if (r >= 1e6) return `${+(r / 1e6).toPrecision(4)}M`;
  if (r >= 1e3) return `${+(r / 1e3).toPrecision(4)}k`;
  return `${+r.toPrecision(4)}Ω`;
}

// ---------------------------------------------------------------------------------------------
// ngspice deck emission (same element list the MNA solver uses)
// ---------------------------------------------------------------------------------------------

const ascii = (t: string) => sanitizeCommentLine(t).replace(/Ω/g, "ohm").replace(/µ/g, "u").replace(/[^\x20-\x7e]/g, "?");
const num = (v: number) => (Number.isInteger(v) ? String(v) : v.toPrecision(8).replace(/\.?0+(e|$)/, "$1"));

export interface DeckOptions {
  title?: string;
  /** Per-source value override (e.g. reverse polarity) and disabled sources (removed). */
  sourceValues?: Map<string, number>;
  disabled?: Set<string>;
  analysis?: string;
}

export function emitDeck(circ: Circuit, opts: DeckOptions = {}): string {
  const out: string[] = [];
  out.push(`* ${ascii(opts.title ?? "Tracera behavioral SPICE netlist")}`);
  out.push("* Generated by tracera-plugin-spice (deterministic; node n_<net>, ground = 0)");
  out.push(".options gmin=1e-12 abstol=1e-12 reltol=1e-6 itl1=500 itl2=200");
  const models = new Map<string, string>();
  const mosNames = new Map<string, string>();
  for (const e of circ.elements) {
    if (e.kind === "D") {
      const m = e.model;
      const mn = sanitizeSpiceName(m.name);
      const bv = m.bv !== undefined ? ` BV=${num(m.bv)} IBV=${num(m.ibv!)} NBV=${num(m.nbv!)}` : "";
      models.set(mn, `* ${ascii(m.label)}\n.model ${mn} D(IS=${num(m.is)} N=${num(m.n)} RS=${num(m.rs)}${bv})`);
    } else if (e.kind === "M") {
      const m = e.model;
      const mn = sanitizeSpiceName(m.name);
      const en = sanitizeSpiceName(e.name);
      const vto = m.type === "N" ? m.vth : -m.vth;
      models.set(mn, `* ${ascii(m.label)}, Ciss ${num(m.ciss)}\n.model ${mn} ${m.type}MOS(LEVEL=1 VTO=${num(vto)} KP=${num(m.kp)} IS=1e-30 LAMBDA=0)`);
      mosNames.set(en, mn);
    }
  }
  for (const e of circ.elements) {
    const en = sanitizeSpiceName(e.name);
    switch (e.kind) {
      case "R":
        out.push(`${en} ${sanitizeSpiceName(e.a)} ${sanitizeSpiceName(e.b)} ${num(e.r)}`);
        break;
      case "C":
        out.push(`${en} ${sanitizeSpiceName(e.a)} ${sanitizeSpiceName(e.b)} ${num(e.c)}`);
        break;
      case "L":
        out.push(`${en} ${sanitizeSpiceName(e.a)} ${en.toLowerCase()}_dcr ${num(e.l)}`);
        out.push(`R${en}_dcr ${en.toLowerCase()}_dcr ${sanitizeSpiceName(e.b)} ${num(e.rdc)}`);
        break;
      case "V": {
        if (opts.disabled?.has(e.name) || opts.disabled?.has(en)) {
          out.push(`* ${ascii(en)} disabled for this analysis`);
          break;
        }
        const v = opts.sourceValues?.get(e.name) ?? opts.sourceValues?.get(en) ?? e.v;
        const ep = sanitizeSpiceName(e.p);
        const eNeg = sanitizeSpiceName(e.n);
        out.push(e.ramp ? `${en} ${ep} ${eNeg} PWL(0 0 ${num(e.ramp)} ${num(v)})` : `${en} ${ep} ${eNeg} DC ${num(v)}`);
        break;
      }
      case "I":
        out.push(`${en} ${sanitizeSpiceName(e.p)} ${sanitizeSpiceName(e.n)} DC ${num(e.i)}`);
        break;
      case "D":
        out.push(`${en} ${sanitizeSpiceName(e.a)} ${sanitizeSpiceName(e.k)} ${sanitizeSpiceName(e.model.name)}`);
        break;
      case "M":
        out.push(`${en} ${sanitizeSpiceName(e.d)} ${sanitizeSpiceName(e.g)} ${sanitizeSpiceName(e.s)} ${sanitizeSpiceName(e.s)} ${mosNames.get(en)} W=100u L=100u`);
        break;
      case "LOAD": {
        const ep = sanitizeSpiceName(e.p);
        const eNeg = sanitizeSpiceName(e.n);
        out.push(`B${en} ${ep} ${eNeg} I = (v(${ep},${eNeg}) < ${num(e.vknee)}) ? ${num(e.iload / e.vknee)}*v(${ep},${eNeg}) : ${num(e.iload)}`);
        break;
      }
      case "REG": {
        const rvin = sanitizeSpiceName(e.vin);
        const rgnd = sanitizeSpiceName(e.gnd);
        const rout = sanitizeSpiceName(e.out);
        const rint = sanitizeSpiceName(e.int);
        const vin = `v(${rvin},${rgnd})`;
        let expr: string;
        if (e.type === "buck") {
          const rfb = e.fb !== null ? sanitizeSpiceName(e.fb) : "";
          const reg = e.vset !== null ? num(e.vset) : `1e4*(${num(e.vref)} - v(${rfb},${rgnd}))`;
          expr = `(${vin} < ${num(e.uvlo)}) ? 0 : min(max(${reg}, 0), ${num(e.dmax)}*${vin})`;
        } else {
          const rfb = e.fb !== null ? sanitizeSpiceName(e.fb) : "";
          const reg = e.vset !== null ? num(e.vset) : `v(${rfb},${rgnd}) + ${num(e.vref)}`;
          expr = `max(min(${reg}, ${vin} - ${num(e.vdrop)}), 0)`;
        }
        const o = `${en.toLowerCase()}_o`;
        const refSafe = ascii(sanitizeSpiceName(e.ref));
        out.push(`* ${refSafe} ${e.type === "buck" ? "buck (FB servo, max duty, UVLO)" : "LDO (setpoint clamped to Vin - Vdrop)"}`);
        out.push(`B${en} ${rint} ${rgnd} V = ${expr}`);
        out.push(`V${en}_s ${rint} ${o} 0`);
        out.push(`R${en}_o ${o} ${rout} ${num(e.rout)}`);
        const iout = `i(V${en}_s)`;
        const iq = `${num(e.iq)}*min(max(${vin}/0.5, 0), 1)`;
        const iin = e.type === "buck" ? `max(v(${rint},${rgnd}),0)*${iout}/(${num(e.eff)}*max(${vin},0.5)) + ${iq}` : `max(${iout},0) + ${iq}`;
        out.push(`B${en}_in ${rvin} ${rgnd} I = ${iin}`);
        break;
      }
    }
  }
  const isoNodes = new Set((circ.intentionalIsolatedGrounds ?? []).map((g) => circ.netToNode.get(g)));
  for (const n of circ.nodes) {
    const sn = sanitizeSpiceName(n);
    out.push(`Rleak_${sn} ${sn} 0 ${num(1 / (isoNodes.has(n) ? G_ISO_REF : GLEAK))}`);
  }
  out.push(...[...models.values()].sort());
  out.push(opts.analysis ?? ".control\nop\nprint all\n.endc");
  out.push(".end");
  return out.join("\n") + "\n";
}
