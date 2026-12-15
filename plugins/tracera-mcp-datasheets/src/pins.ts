/**
 * Pin classification + compact pin-table / Tracera snippet rendering.
 */

import { naturalCompare } from "./sources/easyeda.ts";

export interface CardPin {
  number: string;
  name: string;
  nc?: boolean; // explicit electrical no-connect from source data (KiCad no_connect)
  power?: boolean; // source electrical type says power (EasyEDA "power", KiCad power_in/power_out)
}

// `NC`, `N/C`, `N.C.`, `DNC`, `NIC`, `NO_CONNECT`, plus numbered variants `NC1`, `NC_2`, `DNC-3`.
const NC_RE = /^(NC|N\/C|N\.C\.?|DNC|NIC|NO[_ ]?CONNECT)([_\- ]?\d{1,3})?$/i;
// Exposed/thermal pads, optionally combined with a ground name: `EP`, `PowerPAD`, `Thermal_Pad`, `PGND_EP`, `GND/EP`.
const EPAD_CORE = "(EP|EPAD|E PAD|PAD|POWER ?PAD|THERMAL ?PAD|EXPOSED ?PAD|EXP PAD|TAB|SLUG)";
const EPAD_RE = new RegExp(`^((P|A|D)?GND |VSS )?${EPAD_CORE}( (P|A|D)?GND| VSS)?$`, "i");
// Ground: exact families only (no `GNDSENSE`, `CS_GND`, Kelvin sense pins are signals).
const GND_RE = /^((A|D|P|S|IO)?GND(_?(A|D|P|IO))?\d{0,2}|GNDA|GNDD|VSS(A|D|IO|Q)?\d{0,2}|VEE|0V|GROUND)$/i;
// Supplies: explicit families with optional numeric/rail suffixes (no `VINP`, `VOUTA`, `VREF`).
const PWR_RE = new RegExp(
  "^(" +
    [
      "VCC(A|D|IO|INT|AUX|Q|_?\\d{1,3}V?\\d{0,2})?",
      "VDD(A|D|IO|Q|_SPI|_?\\d{1,3}V?\\d{0,2}|IO_?\\d)?",
      "AVDD\\d{0,2}", "DVDD\\d{0,2}", "AVCC", "DVCC",
      "P?VIN\\d?", "VBAT\\d?", "VBUS", "VSYS", "VOUT\\d?", "VREG\\d?", "VS", "VS[+-]", "V[+-]", "VM", "VBB", "VPP", "VIO",
      "\\d{1,2}V\\d{0,2}", "\\d\\.\\dV", "V\\dP\\d",
    ].join("|") +
    ")$",
  "i"
);

export type PinClass = "nc" | "gnd" | "power" | "epad" | "signal";

export function classifyPin(p: CardPin): PinClass {
  const n = p.name.trim();
  if (p.nc || NC_RE.test(n)) return "nc";
  const spaced = n.replace(/[_/\-\s]+/g, " ").trim();
  if (EPAD_RE.test(spaced)) return "epad";
  if (GND_RE.test(n)) return "gnd";
  if (PWR_RE.test(n)) return "power";
  if (p.power) return /GND|VSS/i.test(n) ? "gnd" : "power";
  return "signal";
}

export function sortPins<T extends CardPin>(pins: T[]): T[] {
  return [...pins].sort((a, b) => naturalCompare(a.number, b.number));
}

export function pinTableLine(pins: CardPin[], maxTokens = Number.POSITIVE_INFINITY): { line: string; shown: number } {
  const parts: string[] = [];
  let tokens = 0;
  let shown = 0;
  const sorted = sortPins(pins);
  for (const p of sorted) {
    const s = `${p.number}=${p.name}`;
    const t = Math.ceil((s.length + 2) / 4) + countNonAscii(s);
    if (tokens + t > maxTokens - 12 && shown < sorted.length - 1) break;
    if (tokens + t > maxTokens) break;
    parts.push(s);
    tokens += t;
    shown++;
  }
  let line = parts.join(", ");
  if (shown < pins.length) line += `, … +${pins.length - shown} more pins (raise max_tokens)`;
  return { line, shown };
}

function countNonAscii(s: string): number {
  let n = 0;
  for (const ch of s) if (ch.codePointAt(0)! > 0x7f) n++;
  return n;
}

export interface PinSummary {
  nc: string[];
  gnd: CardPin[];
  power: CardPin[];
  epad: CardPin[];
}

export function summarizePins(pins: CardPin[]): PinSummary {
  const s: PinSummary = { nc: [], gnd: [], power: [], epad: [] };
  for (const p of sortPins(pins)) {
    const c = classifyPin(p);
    if (c === "nc") s.nc.push(p.number);
    else if (c === "gnd") s.gnd.push(p);
    else if (c === "power") s.power.push(p);
    else if (c === "epad") s.epad.push(p);
  }
  return s;
}

/** `VOUT=2/4` grouping for compact power/GND lists. */
export function groupByName(pins: CardPin[]): string {
  const m = new Map<string, string[]>();
  for (const p of pins) {
    const arr = m.get(p.name) ?? [];
    arr.push(p.number);
    m.set(p.name, arr);
  }
  return Array.from(m.entries())
    .map(([name, nums]) => `${name}=${nums.join("/")}`)
    .join(", ");
}

export function dslString(s: string): string {
  return `"${s.replace(/\\/g, "\\\\").replace(/"/g, '\\"')}"`;
}

/** Pad keys Tracera's `pins(...)` accepts: plain integers or identifiers (verified against `tracera eval`). */
export const DSL_PIN_KEY_RE = /^([0-9]+|[A-Za-z_][A-Za-z0-9_]*)$/;

/**
 * Names that must NOT become aliases / pins() names: empty, NC, equal to their own number,
 * or equal to ANY pad id (Tracera resolves aliases before pad ids, so `7="3"` would
 * hijack `nc("3")` / `U1["3"]`), or too long / containing control characters.
 */
export function unsafeAliasReason(name: string, number: string, padIds: Set<string>): string | null {
  if (!name || name === number) return "same as pad number";
  if (NC_RE.test(name)) return "no-connect";
  if (padIds.has(name)) return `collides with pad id '${name}'`;
  if (name.length > 64 || /[\u0000-\u001f]/.test(name)) return "invalid name";
  return null;
}

export interface SnippetInput {
  ref?: string;
  partUri?: string | null; // e.g. lcsc:C9864 -> part("lcsc:C9864")
  base?: string | null; // fallback constructor when no part() URI exists
  pins: CardPin[];
  padIds?: string[]; // all pad ids of the footprint (for collision checks)
  mpn?: string | null;
  lcsc?: string | null;
}

export interface Snippet {
  line: string;
  skipped: string[]; // human-readable reasons for pins left out of pins(...)
}

/** Ready-to-paste Tracera-Pipe line: `U1 = part("lcsc:C…") | pins(...) | nc([...]) | mpn("…") | lcsc("…")` */
export function traceraSnippet(inp: SnippetInput): Snippet {
  const ref = inp.ref ?? "U1";
  const head = inp.partUri ? `part(${dslString(inp.partUri)})` : inp.base ?? "<footprint>(…)";
  const sorted = sortPins(inp.pins);
  const padIds = new Set([...(inp.padIds ?? []), ...sorted.map((p) => p.number)]);
  const skipped: string[] = [];
  const named: CardPin[] = [];
  const nc: string[] = [];
  for (const p of sorted) {
    if (classifyPin(p) === "nc") {
      nc.push(p.number);
      continue;
    }
    if (p.name === p.number) continue;
    if (!DSL_PIN_KEY_RE.test(p.number)) {
      skipped.push(`${p.number}=${p.name} (pad id not expressible in pins())`);
      continue;
    }
    const why = unsafeAliasReason(p.name, p.number, padIds);
    if (why) {
      skipped.push(`${p.number}=${p.name} (${why})`);
      continue;
    }
    named.push(p);
  }
  const segs = [`${ref} = ${head}`];
  if (named.length) segs.push(`pins(${named.map((p) => `${p.number}=${dslString(p.name)}`).join(", ")})`);
  if (nc.length) segs.push(`nc([${nc.map(dslString).join(", ")}])`);
  if (inp.mpn) segs.push(`mpn(${dslString(inp.mpn)})`);
  if (inp.lcsc) segs.push(`lcsc(${dslString(inp.lcsc)})`);
  return { line: segs.join(" | "), skipped };
}
