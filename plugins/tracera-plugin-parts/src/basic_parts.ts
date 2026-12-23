/**
 * Curated JLCPCB Basic Parts Resolver (`basic:<kind>:<pkg>:<val>`).
 *
 * Covers ~130 verified JLCPCB Basic / staple components:
 * - E12/E24 0402, 0603, 0805 1% thick-film resistors (UNI-ROYAL)
 * - 0402, 0603, 0805 C0G/NP0 & X7R/X5R MLCCs with voltage ratings
 * - 0603 & 0805 LEDs
 * - Switching & Schottky diodes (1N4148WS, 1N5819WS, B5819W, SS14, SS34, BAT54C)
 * - MOSFETs & BJTs (AO3400A, AO3401A, 2N7002, SI2301, MMBT3904, MMBT3906)
 * - LDOs, USB-C, CH340C, USBLC6-2SC6, LM358, NE555
 */

import {
  buildChipSpec,
  buildGullwingSpec,
  buildSot223Spec,
  buildSot23Spec,
  buildUsbc16pSpec,
} from "./packages.ts";
import type { ComponentSpec, PinType } from "./types.ts";

export interface BasicPartEntry {
  kind: "res" | "cap" | "led" | "diode" | "mosfet" | "bjt" | "ic" | "conn";
  pkg: string;
  val: string;
  aliases?: string[];
  lcsc: string;
  mpn: string;
  displayValue: string;
  height_nm: number;
  voltage_rating_mv?: number;
  power_rating_mw?: number;
  dielectric?: string;
  builder?: () => ComponentSpec;
}

// ---------------------------------------------------------------------------
// Resistors: 0402 (1/16W = 63mW, 50V), 0603 (1/10W = 100mW, 75V), 0805 (1/8W = 125mW, 150V)
// ---------------------------------------------------------------------------

const RES_0402: Array<[string, string, string]> = [
  ["0R", "C17168", "0402WGF0000TCE"],
  ["10R", "C25077", "0402WGF100JTCE"],
  ["22R", "C25092", "0402WGF220JTCE"],
  ["33R", "C25105", "0402WGF330JTCE"],
  ["47R", "C25118", "0402WGF470JTCE"],
  ["100R", "C25076", "0402WGF1000TCE"],
  ["220R", "C25091", "0402WGF2200TCE"],
  ["330R", "C25104", "0402WGF3300TCE"],
  ["470R", "C25117", "0402WGF4700TCE"],
  ["1k", "C11702", "0402WGF1001TCE"],
  ["2.2k", "C25879", "0402WGF2201TCE"],
  ["3.3k", "C25890", "0402WGF3301TCE"],
  ["4.7k", "C25900", "0402WGF4701TCE"],
  ["5.1k", "C25905", "0402WGF5101TCE"],
  ["10k", "C25744", "0402WGF1002TCE"],
  ["15k", "C25756", "0402WGF1502TCE"],
  ["20k", "C25765", "0402WGF2002TCE"],
  ["22k", "C25768", "0402WGF2202TCE"],
  ["33k", "C25779", "0402WGF3302TCE"],
  ["47k", "C25792", "0402WGF4702TCE"],
  ["100k", "C25741", "0402WGF1003TCE"],
  ["220k", "C25767", "0402WGF2203TCE"],
  ["470k", "C25791", "0402WGF4703TCE"],
  ["1M", "C26083", "0402WGF1004TCE"],
];

const RES_0603: Array<[string, string, string]> = [
  ["0R", "C21189", "0603WAF0000T5E"],
  ["10R", "C22859", "0603WAF100JT5E"],
  ["22R", "C23345", "0603WAF220JT5E"],
  ["27R", "C22966", "0603WAF270JT5E"],
  ["33R", "C23140", "0603WAF330JT5E"],
  ["47R", "C23182", "0603WAF470JT5E"],
  ["51R", "C23193", "0603WAF510JT5E"],
  ["100R", "C22775", "0603WAF1000T5E"],
  ["150R", "C22808", "0603WAF1500T5E"],
  ["220R", "C22962", "0603WAF2200T5E"],
  ["330R", "C23138", "0603WAF3300T5E"],
  ["470R", "C23179", "0603WAF4700T5E"],
  ["680R", "C23231", "0603WAF6800T5E"],
  ["1k", "C21190", "0603WAF1001T5E"],
  ["1.5k", "C22843", "0603WAF1501T5E"],
  ["2k", "C22975", "0603WAF2001T5E"],
  ["2.2k", "C4190", "0603WAF2201T5E"],
  ["3.3k", "C22978", "0603WAF3301T5E"],
  ["4.7k", "C23162", "0603WAF4701T5E"],
  ["5.1k", "C23186", "0603WAF5101T5E"],
  ["10k", "C25804", "0603WAF1002T5E"],
  ["15k", "C22809", "0603WAF1502T5E"],
  ["20k", "C4184", "0603WAF2002T5E"],
  ["22k", "C31850", "0603WAF2202T5E"],
  ["33k", "C4216", "0603WAF3302T5E"],
  ["47k", "C25819", "0603WAF4702T5E"],
  ["100k", "C25803", "0603WAF1003T5E"],
  ["220k", "C22961", "0603WAF2203T5E"],
  ["470k", "C23178", "0603WAF4703T5E"],
  ["1M", "C22935", "0603WAF1004T5E"],
];

const RES_0805: Array<[string, string, string]> = [
  ["0R", "C17477", "0805W8F0000T5E"],
  ["10R", "C17415", "0805W8F100JT5E"],
  ["100R", "C17408", "0805W8F1000T5E"],
  ["220R", "C17557", "0805W8F2200T5E"],
  ["330R", "C17630", "0805W8F3300T5E"],
  ["470R", "C17710", "0805W8F4700T5E"],
  ["1k", "C17513", "0805W8F1001T5E"],
  ["2.2k", "C17520", "0805W8F2201T5E"],
  ["4.7k", "C17673", "0805W8F4701T5E"],
  ["5.1k", "C27834", "0805W8F5101T5E"],
  ["10k", "C17414", "0805W8F1002T5E"],
  ["47k", "C17713", "0805W8F4702T5E"],
  ["100k", "C149504", "0805W8F1003T5E"],
  ["1M", "C17514", "0805W8F1004T5E"],
];

// ---------------------------------------------------------------------------
// Capacitors: [val, lcsc, mpn, voltage_mv, dielectric, height_nm]
// ---------------------------------------------------------------------------

const CAP_0402: Array<[string, string, string, number, string, number]> = [
  ["10pF", "C32949", "CL05C100JB5NNNC", 50_000, "C0G", 550_000],
  ["18pF", "C1552", "CL05C180JB5NNNC", 50_000, "C0G", 550_000],
  ["22pF", "C1555", "CL05C220JB5NNNC", 50_000, "C0G", 550_000],
  ["100pF", "C1546", "CL05C101JB5NNNC", 50_000, "C0G", 550_000],
  ["1nF", "C1523", "CL05B102KB5NNNC", 50_000, "X7R", 550_000],
  ["10nF", "C15195", "CL05B103KB5NNNC", 50_000, "X7R", 550_000],
  ["100nF", "C1525", "CL05B104KO5NNNC", 16_000, "X7R", 550_000],
  ["1uF", "C52923", "CL05A105KA5NQNC", 25_000, "X5R", 550_000],
  ["2.2uF", "C12530", "CL05A225MP5NSNC", 10_000, "X5R", 550_000],
  ["4.7uF", "C23733", "CL05A475MP5NRNC", 10_000, "X5R", 550_000],
  ["10uF", "C15525", "CL05A106MQ5NUNC", 6_300, "X5R", 550_000],
];

const CAP_0603: Array<[string, string, string, number, string, number]> = [
  ["10pF", "C1644", "CL10C100JB8NNNC", 50_000, "C0G", 800_000],
  ["18pF", "C1647", "CL10C180JB8NNNC", 50_000, "C0G", 800_000],
  ["20pF", "C1648", "CL10C200JB8NNNC", 50_000, "C0G", 800_000],
  ["22pF", "C1653", "CL10C220JB8NNNC", 50_000, "C0G", 800_000],
  ["100pF", "C14858", "CL10C101JB8NNNC", 50_000, "C0G", 800_000],
  ["1nF", "C1588", "CL10B102KB8NNNC", 50_000, "X7R", 800_000],
  ["10nF", "C57112", "CL10B103KB8NNNC", 50_000, "X7R", 800_000],
  ["100nF", "C14663", "CC0603KRX7R9BB104", 50_000, "X7R", 800_000],
  ["220nF", "C21120", "CL10B224KA8NNNC", 25_000, "X7R", 800_000],
  ["470nF", "C1623", "CL10B474KA8NNNC", 25_000, "X7R", 800_000],
  ["1uF", "C15849", "CL10A105KB8NNNC", 50_000, "X5R", 800_000],
  ["2.2uF", "C23630", "CL10A225KO8NNNC", 16_000, "X5R", 800_000],
  ["4.7uF", "C19666", "CL10A475KO8NNNC", 16_000, "X5R", 800_000],
  ["10uF", "C19702", "CL10A106KP8NNNC", 10_000, "X5R", 800_000],
];

const CAP_0805: Array<[string, string, string, number, string, number]> = [
  ["100nF", "C49678", "CL21B104KBCNNNC", 50_000, "X7R", 1_250_000],
  ["1uF", "C28323", "CL21B105KBFNNNE", 50_000, "X7R", 1_250_000],
  ["2.2uF", "C49257", "CL21A225KAFNNNE", 25_000, "X5R", 1_250_000],
  ["4.7uF", "C1779", "CL21A475KAFNNNE", 25_000, "X5R", 1_250_000],
  ["10uF", "C15850", "CL21A106KAYNNNE", 25_000, "X5R", 1_350_000],
  ["22uF", "C45783", "CL21A226MAQNNNE", 25_000, "X5R", 1_450_000],
  ["47uF", "C16780", "CL21A476MPYNNNE", 10_000, "X5R", 1_450_000],
];

function buildCuratedTable(): BasicPartEntry[] {
  const entries: BasicPartEntry[] = [];

  for (const [val, lcsc, mpn] of RES_0402) {
    entries.push({
      kind: "res",
      pkg: "0402",
      val,
      lcsc,
      mpn,
      displayValue: val,
      height_nm: 400_000,
      voltage_rating_mv: 50_000,
      power_rating_mw: 63,
    });
  }
  for (const [val, lcsc, mpn] of RES_0603) {
    entries.push({
      kind: "res",
      pkg: "0603",
      val,
      lcsc,
      mpn,
      displayValue: val,
      height_nm: 550_000,
      voltage_rating_mv: 75_000,
      power_rating_mw: 100,
    });
  }
  for (const [val, lcsc, mpn] of RES_0805) {
    entries.push({
      kind: "res",
      pkg: "0805",
      val,
      lcsc,
      mpn,
      displayValue: val,
      height_nm: 650_000,
      voltage_rating_mv: 150_000,
      power_rating_mw: 125,
    });
  }

  for (const [val, lcsc, mpn, vmv, diel, h] of CAP_0402) {
    entries.push({
      kind: "cap",
      pkg: "0402",
      val,
      lcsc,
      mpn,
      displayValue: `${val} ${vmv / 1000}V ${diel}`,
      height_nm: h,
      voltage_rating_mv: vmv,
      dielectric: diel,
    });
  }
  for (const [val, lcsc, mpn, vmv, diel, h] of CAP_0603) {
    entries.push({
      kind: "cap",
      pkg: "0603",
      val,
      lcsc,
      mpn,
      displayValue: `${val} ${vmv / 1000}V ${diel}`,
      height_nm: h,
      voltage_rating_mv: vmv,
      dielectric: diel,
    });
  }
  for (const [val, lcsc, mpn, vmv, diel, h] of CAP_0805) {
    entries.push({
      kind: "cap",
      pkg: "0805",
      val,
      lcsc,
      mpn,
      displayValue: `${val} ${vmv / 1000}V ${diel}`,
      height_nm: h,
      voltage_rating_mv: vmv,
      dielectric: diel,
    });
  }

  // LEDs (6 entries)
  const leds: Array<[string, string, string, string, number]> = [
    ["0603", "red", "C2286", "KT-0603R", 800_000],
    ["0603", "green", "C72043", "19-217/GHC-YR1S2/3T", 800_000],
    ["0603", "blue", "C72041", "XL-1608UBC-04", 800_000],
    ["0603", "yellow", "C72038", "19-217/Y2C-CN1P2/3T", 800_000],
    ["0603", "white", "C2290", "XL-1608UWC-06", 800_000],
    ["0805", "green", "C2297", "17-215/G6C-FN1P2L/3T", 900_000],
  ];
  for (const [pkg, color, lcsc, mpn, h] of leds) {
    entries.push({
      kind: "led",
      pkg,
      val: color,
      lcsc,
      mpn,
      displayValue: `LED_${color.toUpperCase()}`,
      height_nm: h,
    });
  }

  // Diodes (6 entries)
  entries.push(
    {
      kind: "diode",
      pkg: "sod323",
      val: "1n4148ws",
      aliases: ["1n4148"],
      lcsc: "C2128",
      mpn: "1N4148WS",
      displayValue: "1N4148WS",
      height_nm: 1_100_000,
      voltage_rating_mv: 75_000,
    },
    {
      kind: "diode",
      pkg: "sod323",
      val: "1n5819ws",
      lcsc: "C191023",
      mpn: "1N5819WS",
      displayValue: "1N5819WS",
      height_nm: 1_100_000,
      voltage_rating_mv: 40_000,
    },
    {
      kind: "diode",
      pkg: "sod123",
      val: "b5819w",
      aliases: ["1n5819w"],
      lcsc: "C8598",
      mpn: "B5819W",
      displayValue: "B5819W",
      height_nm: 1_250_000,
      voltage_rating_mv: 40_000,
    },
    {
      kind: "diode",
      pkg: "sma",
      val: "ss14",
      lcsc: "C2480",
      mpn: "SS14",
      displayValue: "SS14",
      height_nm: 2_250_000,
      voltage_rating_mv: 40_000,
    },
    {
      kind: "diode",
      pkg: "sma",
      val: "ss34",
      lcsc: "C8678",
      mpn: "SS34",
      displayValue: "SS34",
      height_nm: 2_250_000,
      voltage_rating_mv: 40_000,
    },
    {
      kind: "diode",
      pkg: "sot23",
      val: "bat54c",
      lcsc: "C37704",
      mpn: "BAT54C",
      displayValue: "BAT54C",
      height_nm: 1_150_000,
      voltage_rating_mv: 30_000,
      builder: () =>
        buildSot23Spec(3, {
          footprint_name: "SOT-23-3_BAT54C",
          value: "BAT54C",
          lcsc: "C37704",
          mpn: "BAT54C",
          height_nm: 1_150_000,
          pin_aliases: { A1: ["1"], A2: ["2"], K: ["3"] },
        }),
    }
  );

  // MOSFETs & BJTs (6 entries)
  const mosfets: Array<[string, string, string, number, Record<string, string[]>]> = [
    ["ao3400a", "C20917", "AO3400A", 30_000, { G: ["1"], S: ["2"], D: ["3"] }],
    ["ao3401a", "C15127", "AO3401A", 30_000, { G: ["1"], S: ["2"], D: ["3"] }],
    ["2n7002", "C8545", "2N7002", 60_000, { G: ["1"], S: ["2"], D: ["3"] }],
    ["si2301", "C10487", "SI2301CDS", 20_000, { G: ["1"], S: ["2"], D: ["3"] }],
  ];
  for (const [val, lcsc, mpn, vmv, aliases] of mosfets) {
    entries.push({
      kind: "mosfet",
      pkg: "sot23",
      val,
      lcsc,
      mpn,
      displayValue: mpn,
      height_nm: 1_150_000,
      voltage_rating_mv: vmv,
      builder: () =>
        buildSot23Spec(3, {
          footprint_name: "SOT-23-3",
          value: mpn,
          lcsc,
          mpn,
          height_nm: 1_150_000,
          pin_aliases: aliases,
        }),
    });
  }

  const bjts: Array<[string, string, string]> = [
    ["mmbt3904", "C20526", "MMBT3904"],
    ["mmbt3906", "C20527", "MMBT3906"],
  ];
  for (const [val, lcsc, mpn] of bjts) {
    entries.push({
      kind: "bjt",
      pkg: "sot23",
      val,
      lcsc,
      mpn,
      displayValue: mpn,
      height_nm: 1_150_000,
      voltage_rating_mv: 40_000,
      builder: () =>
        buildSot23Spec(3, {
          footprint_name: "SOT-23-3",
          value: mpn,
          lcsc,
          mpn,
          height_nm: 1_150_000,
          pin_aliases: { B: ["1"], E: ["2"], C: ["3"] },
        }),
    });
  }

  // LDOs, USB-C, CH340C, USBLC6, Op-Amps, Timer (9 entries)
  entries.push(
    {
      kind: "ic",
      pkg: "sot223",
      val: "ams1117-3.3",
      aliases: ["ams1117_3v3", "ams1117"],
      lcsc: "C6186",
      mpn: "AMS1117-3.3",
      displayValue: "AMS1117-3.3",
      height_nm: 1_800_000,
      voltage_rating_mv: 15_000,
      builder: () =>
        buildSot223Spec({
          footprint_name: "SOT-223_AMS1117",
          value: "AMS1117-3.3",
          lcsc: "C6186",
          mpn: "AMS1117-3.3",
          height_nm: 1_800_000,
          pin_aliases: { GND: ["1"], VOUT: ["2", "4"], VIN: ["3"] },
          pin_types: { "1": "pwr_in", "2": "pwr_out", "3": "pwr_in", "4": "pwr_out" },
          internal_groups: [["2", "4"]],
        }),
    },
    {
      kind: "ic",
      pkg: "sot223",
      val: "ams1117-5.0",
      aliases: ["ams1117_5v"],
      lcsc: "C6187",
      mpn: "AMS1117-5.0",
      displayValue: "AMS1117-5.0",
      height_nm: 1_800_000,
      voltage_rating_mv: 15_000,
      builder: () =>
        buildSot223Spec({
          footprint_name: "SOT-223_AMS1117",
          value: "AMS1117-5.0",
          lcsc: "C6187",
          mpn: "AMS1117-5.0",
          height_nm: 1_800_000,
          pin_aliases: { GND: ["1"], VOUT: ["2", "4"], VIN: ["3"] },
          pin_types: { "1": "pwr_in", "2": "pwr_out", "3": "pwr_in", "4": "pwr_out" },
          internal_groups: [["2", "4"]],
        }),
    },
    {
      kind: "ic",
      pkg: "sot23",
      val: "xc6206-3.3",
      aliases: ["xc6206p332mr"],
      lcsc: "C5446",
      mpn: "XC6206P332MR",
      displayValue: "XC6206P332MR",
      height_nm: 1_150_000,
      voltage_rating_mv: 6_000,
      builder: () =>
        buildSot23Spec(3, {
          footprint_name: "SOT-23-3_XC6206",
          value: "XC6206-3.3",
          lcsc: "C5446",
          mpn: "XC6206P332MR",
          height_nm: 1_150_000,
          pin_aliases: { GND: ["1"], VOUT: ["2"], VIN: ["3"] },
          pin_types: { "1": "pwr_in", "2": "pwr_out", "3": "pwr_in" },
        }),
    },
    {
      kind: "ic",
      pkg: "sot23-5",
      val: "me6211-3.3",
      aliases: ["me6211c33m5g"],
      lcsc: "C82942",
      mpn: "ME6211C33M5G-N",
      displayValue: "ME6211C33M5G",
      height_nm: 1_250_000,
      voltage_rating_mv: 6_000,
      builder: () =>
        buildSot23Spec(5, {
          footprint_name: "SOT-23-5_ME6211",
          value: "ME6211-3.3",
          lcsc: "C82942",
          mpn: "ME6211C33M5G-N",
          height_nm: 1_250_000,
          pin_aliases: { VIN: ["1"], GND: ["2"], EN: ["3"], NC: ["4"], VOUT: ["5"] },
          pin_types: { "1": "pwr_in", "2": "pwr_in", "3": "in", "4": "nc", "5": "pwr_out" },
        }),
    },
    {
      kind: "conn",
      pkg: "usbc",
      val: "16p",
      aliases: ["type-c-31-m-12", "16p_m12", "usbc-16p"],
      lcsc: "C165948",
      mpn: "TYPE-C-31-M-12",
      displayValue: "USB-C-16P",
      height_nm: 3_260_000,
      builder: buildUsbc16pSpec,
    },
    {
      kind: "ic",
      pkg: "soic16",
      val: "ch340c",
      lcsc: "C84681",
      mpn: "CH340C",
      displayValue: "CH340C",
      height_nm: 1_750_000,
      voltage_rating_mv: 5_500,
      builder: () => {
        const ch340Types: Record<string, PinType> = {
          "1": "pwr_in",
          "2": "out",
          "3": "in",
          "4": "pwr_in",
          "5": "bidir",
          "6": "bidir",
          "7": "nc",
          "8": "out",
          "9": "in",
          "10": "in",
          "11": "in",
          "12": "in",
          "13": "out",
          "14": "out",
          "15": "in",
          "16": "pwr_in",
        };
        return buildGullwingSpec("SOIC", 16, 1_270_000, 3_900_000, {
          footprint_name: "SOIC-16_CH340C",
          value: "CH340C",
          lcsc: "C84681",
          mpn: "CH340C",
          height_nm: 1_750_000,
          pin_aliases: {
            GND: ["1"],
            TXD: ["2"],
            RXD: ["3"],
            V3: ["4"],
            "UD+": ["5"],
            "UD-": ["6"],
            XI: ["7"],
            "OUT#": ["8"],
            "CTS#": ["9"],
            "DSR#": ["10"],
            "RI#": ["11"],
            "DCD#": ["12"],
            "DTR#": ["13"],
            "RTS#": ["14"],
            R232: ["15"],
            VCC: ["16"],
          },
          pin_types: ch340Types,
        });
      },
    },
    {
      kind: "ic",
      pkg: "sot23-6",
      val: "usblc6-2sc6",
      aliases: ["usblc6"],
      lcsc: "C7519",
      mpn: "USBLC6-2SC6",
      displayValue: "USBLC6-2SC6",
      height_nm: 1_450_000,
      voltage_rating_mv: 5_500,
      builder: () =>
        buildSot23Spec(6, {
          footprint_name: "SOT-23-6_USBLC6",
          value: "USBLC6-2SC6",
          lcsc: "C7519",
          mpn: "USBLC6-2SC6",
          height_nm: 1_450_000,
          pin_aliases: {
            IO1: ["1", "6"],
            GND: ["2"],
            IO2: ["3", "4"],
            VBUS: ["5"],
          },
          pin_types: {
            "1": "bidir",
            "2": "pwr_in",
            "3": "bidir",
            "4": "bidir",
            "5": "pwr_in",
            "6": "bidir",
          },
          internal_groups: [
            ["1", "6"],
            ["3", "4"],
          ],
        }),
    },
    {
      kind: "ic",
      pkg: "soic8",
      val: "lm358",
      aliases: ["lm358dr"],
      lcsc: "C7950",
      mpn: "LM358DR",
      displayValue: "LM358",
      height_nm: 1_750_000,
      voltage_rating_mv: 32_000,
      builder: () =>
        buildGullwingSpec("SOIC", 8, 1_270_000, 3_900_000, {
          footprint_name: "SOIC-8_3.9x4.9mm_P1.27mm",
          value: "LM358",
          lcsc: "C7950",
          mpn: "LM358DR",
          height_nm: 1_750_000,
          pin_aliases: {
            OUT1: ["1"],
            IN1N: ["2"],
            IN1P: ["3"],
            GND: ["4"],
            IN2P: ["5"],
            IN2N: ["6"],
            OUT2: ["7"],
            VCC: ["8"],
          },
          pin_types: {
            "1": "out",
            "2": "in",
            "3": "in",
            "4": "pwr_in",
            "5": "in",
            "6": "in",
            "7": "out",
            "8": "pwr_in",
          },
        }),
    },
    {
      kind: "ic",
      pkg: "soic8",
      val: "ne555",
      aliases: ["ne555dr"],
      lcsc: "C46749",
      mpn: "NE555DR",
      displayValue: "NE555",
      height_nm: 1_750_000,
      voltage_rating_mv: 16_000,
      builder: () =>
        buildGullwingSpec("SOIC", 8, 1_270_000, 3_900_000, {
          footprint_name: "SOIC-8_3.9x4.9mm_P1.27mm",
          value: "NE555",
          lcsc: "C46749",
          mpn: "NE555DR",
          height_nm: 1_750_000,
          pin_aliases: {
            GND: ["1"],
            TRIG: ["2"],
            OUT: ["3"],
            RESET: ["4"],
            CTRL: ["5"],
            THRES: ["6"],
            DISCH: ["7"],
            VCC: ["8"],
          },
          pin_types: {
            "1": "pwr_in",
            "2": "in",
            "3": "out",
            "4": "in",
            "5": "in",
            "6": "in",
            "7": "out",
            "8": "pwr_in",
          },
        }),
    }
  );

  return entries;
}

export const BASIC_PARTS_TABLE: readonly BasicPartEntry[] = buildCuratedTable();

function normKind(k: string): string {
  const s = k.toLowerCase().trim();
  if (s === "r" || s === "resistor") return "res";
  if (s === "c" || s === "capacitor" || s === "mlcc") return "cap";
  if (s === "d") return "diode";
  if (s === "fet" || s === "mos") return "mosfet";
  if (s === "q" || s === "transistor") return "bjt";
  if (s === "ldo" || s === "u" || s === "esd") return "ic";
  if (s === "j" || s === "usb" || s === "connector") return "conn";
  return s;
}

function normVal(kind: string, val: string): string {
  let s = val.trim().toLowerCase().replace(/\s+/g, "");
  if (kind === "cap") {
    // Normalize 0.1uF / 0.1u -> 100nf, 100n -> 100nf, 10u -> 10uf, 22p -> 22pf
    if (s === "0.1uf" || s === "0.1u") return "100nf";
    if (s === "0.22uf" || s === "0.22u") return "220nf";
    if (s === "0.47uf" || s === "0.47u") return "470nf";
    if (s === "0.01uf" || s === "0.01u") return "10nf";
    if (s === "0.001uf" || s === "0.001u") return "1nf";
    if (/^\d+(\.\d+)?[pnu]$/.test(s)) s += "f";
  } else if (kind === "res") {
    // Normalize 10kohm / 10kΩ -> 10k, 100ohm / 100 -> 100r
    s = s.replace(/ohms?$|Ω$/i, "");
    if (/^\d+(\.\d+)?$/.test(s)) s += "r";
    if (s === "0") s = "0r";
  }
  return s;
}

function normPkg(pkg: string): string {
  return pkg.toLowerCase().trim().replace(/[^a-z0-9]/g, "");
}

function entryToSpec(entry: BasicPartEntry): ComponentSpec {
  if (entry.builder) {
    const spec = entry.builder();
    if (entry.voltage_rating_mv !== undefined && spec.voltage_rating_mv === null) {
      spec.voltage_rating_mv = entry.voltage_rating_mv;
    }
    if (entry.power_rating_mw !== undefined && spec.power_rating_mw === null) {
      spec.power_rating_mw = entry.power_rating_mw;
    }
    return spec;
  }
  const chipKind =
    entry.kind === "res" ||
    entry.kind === "cap" ||
    entry.kind === "led" ||
    entry.kind === "diode"
      ? entry.kind
      : "res";
  return buildChipSpec(chipKind, entry.pkg, entry.displayValue, {
    lcsc: entry.lcsc,
    mpn: entry.mpn,
    height_nm: entry.height_nm,
    voltage_rating_mv: entry.voltage_rating_mv ?? null,
    power_rating_mw: entry.power_rating_mw ?? null,
  });
}

/**
 * Resolve `basic:<kind>:<pkg>:<val>` or shorthand `basic:ic:<name>` (e.g. `basic:ic:ams1117-3.3`).
 */
export function resolveBasicPart(uri: string): ComponentSpec {
  const raw = uri.startsWith("basic:") ? uri.slice(6) : uri;
  const parts = raw.split(":").filter((s) => s.length > 0);
  if (parts.length < 2) {
    throw new Error(
      `invalid basic: URI '${uri}' (expected basic:<kind>:<pkg>:<val> or basic:ic:<name>)`
    );
  }

  const kind = normKind(parts[0]);

  // Shorthand 2-segment form: basic:ic:ams1117-3.3, basic:ic:ch340c, basic:ic:usblc6, basic:conn:usbc-16p
  if (parts.length === 2) {
    const target = parts[1].toLowerCase().trim();
    const match = BASIC_PARTS_TABLE.find((e) => {
      if (kind !== e.kind && !(kind === "ic" && e.kind === "conn")) return false;
      if (e.val.toLowerCase() === target) return true;
      if (e.aliases?.some((a) => a.toLowerCase() === target)) return true;
      if (e.mpn.toLowerCase() === target) return true;
      return false;
    });
    if (match) {
      return entryToSpec(match);
    }
    throw new Error(`basic part not found for '${uri}'`);
  }

  const pkg = normPkg(parts[1]);
  const val = normVal(kind, parts.slice(2).join(":"));

  const match = BASIC_PARTS_TABLE.find((e) => {
    if (e.kind !== kind) return false;
    if (normPkg(e.pkg) !== pkg) return false;
    if (normVal(e.kind, e.val) === val) return true;
    if (e.aliases?.some((a) => normVal(e.kind, a) === val)) return true;
    return false;
  });

  if (!match) {
    throw new Error(
      `curated JLCPCB Basic part not found for '${uri}' (${BASIC_PARTS_TABLE.length} curated parts available)`
    );
  }
  return entryToSpec(match);
}
