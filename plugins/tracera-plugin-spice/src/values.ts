/**
 * Exact electrical value normalization (mirrors `crates/tracera-export/src/spice.rs` conventions):
 * RKM notation (`4k7`, `4R7`, `0R05`, `2M2`), SI prefixes (`p n u µ μ m k M MEG G`), rating suffix
 * stripping (`10uF/50V`, `100nF_X7R_50V`, `10k 1%`), and `0R` jumpers -> `1 mΩ`.
 */

const SI: Record<string, number> = {
  f: 1e-15,
  p: 1e-12,
  n: 1e-9,
  u: 1e-6,
  "µ": 1e-6,
  "μ": 1e-6,
  m: 1e-3,
  k: 1e3,
  K: 1e3,
  M: 1e6,
  MEG: 1e6,
  meg: 1e6,
  G: 1e9,
};

export type ValueKind = "R" | "C" | "L";

/** Parse a passive value; returns `null` when the string carries no numeric value (e.g. `"FB TOP"`). */
export function parsePassiveValue(raw: string | null | undefined, kind: ValueKind): number | null {
  if (!raw) return null;
  let s = raw.trim().replace(/\s+/g, " ");
  if (s === "") return null;
  // Keep only the first token-ish value (strip rating / tolerance / dielectric suffixes).
  s = s.replace(/\s+(ohms?|Ω|Ω)\b/i, "$1"); // "10 kOhm" style unit spacing
  s = s.split(/[\/_,;\s]/)[0].trim();
  s = s.replace(/(ohms?|Ω|Ω)$/i, "");

  // RKM: 4k7, 4R7, 0R05, R05, 2M2, 4n7, 4u7, 2p2
  const rkm = /^(\d*)([RrKkMmGgUuNnPpµμ])(\d+)$/.exec(s);
  if (rkm && (rkm[1] !== "" || /[Rr]/.test(rkm[2]))) {
    const letter = rkm[2];
    const mult = /[Rr]/.test(letter) ? 1 : kind === "R" && letter === "M" ? 1e6 : kind === "R" && letter === "m" ? 1e-3 : SI[letter] ?? (letter.toLowerCase() === "k" ? 1e3 : NaN);
    const v = Number(`${rkm[1] || "0"}.${rkm[3]}`) * mult;
    return Number.isFinite(v) ? normalizeZero(v, kind) : null;
  }

  const m = /^([0-9]*\.?[0-9]+(?:[eE][+-]?\d+)?)(MEG|meg|[fpnuµμmkKMG])?(R|Ω|F|H|ohm)?$/i.exec(s);
  if (!m) return null;
  let mult = 1;
  if (m[2]) {
    const p = m[2];
    if (p.toUpperCase() === "MEG") mult = 1e6;
    else if (p === "M") mult = kind === "R" ? 1e6 : kind === "C" ? 1e-3 : 1e-3; // capacitors/inductors: "M" is not mega
    else if (p === "m") mult = 1e-3;
    else mult = SI[p] ?? SI[p.toLowerCase()] ?? NaN;
  }
  // unit sanity: "F" only for C, "H" only for L, "R"/Ω only for R
  const unit = (m[3] ?? "").toUpperCase();
  if ((unit === "F" && kind !== "C") || (unit === "H" && kind !== "L")) return null;
  const v = Number(m[1]) * mult;
  return Number.isFinite(v) ? normalizeZero(v, kind) : null;
}

function normalizeZero(v: number, kind: ValueKind): number {
  if (kind === "R" && v === 0) return 1e-3; // 0R jumper -> 1 mΩ
  return v;
}

/** Parse the first voltage token: `15V`, `3V3`, `3.3V`, `24 V`, `5V0`. */
export function parseVoltageToken(text: string | null | undefined): number | null {
  if (!text) return null;
  const s = text.toUpperCase();
  const rk = /(?:^|[^0-9.])(\d+)V(\d+)(?![0-9])/.exec(s);
  if (rk) return Number(`${rk[1]}.${rk[2]}`);
  const v = /(?:^|[^0-9.A-Z])(\d+(?:\.\d+)?)\s*V(?![A-Z0-9])/.exec(s) ?? /(\d+(?:\.\d+)?)\s*V\b/.exec(s);
  return v ? Number(v[1]) : null;
}

/** Nominal single-cell LiPo voltage (V) assumed for unnamed battery rails like `VBAT` when no net class voltage is set. */
export const DEFAULT_BATTERY_VOLTS = 3.7;

const BATTERY_SIGNAL_SUFFIX =
  /(?:^|_)(?:SENSE|SNS|ADC|DIV|MON|MEAS|FB|NTC|TEMP|THM|STAT|CHG|CHRG|STDBY|EN|SHDN|FAULT|PG|GOOD|ALERT|DET|CHK)$/;

/**
 * True for battery supply rail names without an explicit voltage (e.g. `VBAT`, `V_BAT`, `BATT`, `VBATT`,
 * `VBAT_IN`, `BAT_POS`, `LIPO`), excluding sensing / status signals like `VBAT_SENSE`, `VBAT_ADC`, `BAT_NTC`.
 */
export function isBatteryNetName(name: string): boolean {
  const n = name.toUpperCase().trim().replace(/^\+/, "").replace(/\+$/, "");
  if (BATTERY_SIGNAL_SUFFIX.test(n)) return false;
  return /^(?:V_?BATT?|BATT?|BAT_?POS|BATT_?POS|LIPO)(?:_(?:IN|RAW|SW|FUSED|UNREG|PROT|PACK|LIPO|MAIN|SYS|POS|1|2))?$/.test(
    n
  );
}

/**
 * Explicit nominal voltage encoded directly in a net name:
 * `3V3`, `+5V`, `24V`, `VIN24`, `VCC_5V`, `VBUS`, `1V8`, `12V0`, or LiPo cell count (`VBAT_1S`, `VBAT_2S`, `3S`, `BATT_4S`).
 * Returns `null` for generic battery rails like `VBAT` that carry no explicit voltage or cell count.
 */
export function explicitNetNameVoltage(name: string): number | null {
  const n = name.toUpperCase().trim().replace(/^\+/, "").replace(/\+$/, "");
  if (/^(VBUS|VUSB|USB_VBUS|V_USB|USB5V)$/.test(n)) return 5;
  const rk = /(?:^|[^0-9])(\d{1,2})V(\d{1,2})(?![0-9])/.exec(n);
  if (rk) return Number(`${rk[1]}.${rk[2]}`);
  const plain = /(?:^|[^0-9.])(\d{1,3}(?:\.\d+)?)V(?![0-9A-Z])/.exec(n);
  if (plain) return Number(plain[1]);
  const pre = /^V(?:IN|CC|DD|BUS|BAT|BATT|SYS|MOT|M|S|PWR|SUPPLY|EXT)?_?(\d{1,3})(?:V(\d{1,2}))?(?:_|$)/.exec(n);
  if (pre) return pre[2] ? Number(`${pre[1]}.${pre[2]}`) : Number(pre[1]);
  // LiPo cell-count rails: `1S`, `2S`, `3S`, `VBAT_2S`, `BATT_3S`, `LIPO_4S`, `2S_VBAT` (never sense/ADC nets)
  if (!BATTERY_SIGNAL_SUFFIX.test(n)) {
    const standaloneS = /^(?:V_?)?([1-9]|1[0-2])S(?:_(?:IN|RAW|PWR|BAT|BATT|VBAT|LIPO|PACK|MAIN|SYS|POS))?$/.exec(n);
    if (standaloneS) return Math.round(Number(standaloneS[1]) * DEFAULT_BATTERY_VOLTS * 10) / 10;
    if (/(?:^|_)(?:V_?BATT?|BATT?|LIPO)/.test(n)) {
      const batS = /(?:^|_|BAT|BATT|LIPO)([1-9]|1[0-2])S(?:$|_)/.exec(n);
      if (batS) return Math.round(Number(batS[1]) * DEFAULT_BATTERY_VOLTS * 10) / 10;
    }
  }
  return null;
}

/**
 * Nominal rail voltage from a net name: `3V3`, `+5V`, `24V`, `VIN24`, `VCC_5V`, `VBUS`, `1V8`, `12V0`,
 * cell-count battery rails (`VBAT_1S`/`2S`/`3S`), or generic battery rails (`VBAT`, `V_BAT`, `BATT`, `VBATT` -> 3.7 V).
 */
export function netNameVoltage(name: string): number | null {
  const explicit = explicitNetNameVoltage(name);
  if (explicit !== null) return explicit;
  if (isBatteryNetName(name)) return DEFAULT_BATTERY_VOLTS;
  return null;
}

/** Format with engineering prefix, e.g. 0.0016 A -> "1.60 mA". */
export function eng(v: number, unit: string, digits = 3): string {
  if (!Number.isFinite(v)) return `${v} ${unit}`;
  if (v === 0) return `0 ${unit}`;
  const a = Math.abs(v);
  const table: [number, string][] = [
    [1e9, "G"], [1e6, "M"], [1e3, "k"], [1, ""], [1e-3, "m"], [1e-6, "µ"], [1e-9, "n"], [1e-12, "p"],
  ];
  for (const [s, p] of table) {
    if (a >= s * 0.9995) return `${(v / s).toPrecision(digits)} ${p}${unit}`;
  }
  return `${v.toExponential(2)} ${unit}`;
}
