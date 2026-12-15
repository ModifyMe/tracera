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

/**
 * Nominal rail voltage from a net name: `3V3`, `+5V`, `24V`, `VIN24`, `VCC_5V`, `VBUS`, `1V8`, `12V0`.
 */
export function netNameVoltage(name: string): number | null {
  const n = name.toUpperCase().replace(/^\+/, "");
  if (/^(VBUS|VUSB|USB_VBUS|V_USB|USB5V)$/.test(n)) return 5;
  const rk = /(?:^|[^0-9])(\d{1,2})V(\d{1,2})(?![0-9])/.exec(n);
  if (rk) return Number(`${rk[1]}.${rk[2]}`);
  const plain = /(?:^|[^0-9.])(\d{1,3}(?:\.\d+)?)V(?![0-9A-Z])/.exec(n);
  if (plain) return Number(plain[1]);
  const pre = /^V(?:IN|CC|DD|BUS|BAT|SYS|MOT|M|S|PWR|SUPPLY|EXT)?_?(\d{1,3})(?:V(\d{1,2}))?(?:_|$)/.exec(n);
  if (pre) return pre[2] ? Number(`${pre[1]}.${pre[2]}`) : Number(pre[1]);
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
