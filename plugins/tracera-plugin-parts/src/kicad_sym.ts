/**
 * Streaming KiCad 6/7/8/9 `.kicad_sym` S-Expression Parser (`kicad_sym:<name>`).
 *
 * Extracts:
 *  - Pin numbers, names, and electrical types across all units (`*_0_1`, `*_1_1`, ...)
 *  - `(extends "BaseSymbol")` symbol inheritance within a `.kicad_sym` library
 *  - Properties: `Value`, `Footprint`, `LCSC`, `MPN`, `Datasheet`, `Reference`
 *  - Synthesizes IPC-7351B pads matching the symbol's `Footprint` property (SOIC, DIP,
 *    TSSOP, SSOP, SOT-23, SOT-223, TO-220, TO-92, 0402/0603/0805, etc.) with exact
 *    pin names mapped to `pin_aliases`, electrical types mapped to `pin_type`, and
 *    `no_connect` pins mapped to `nc_pads`!
 *
 * Includes bundled offline `.kicad_sym` fixtures for common staples:
 * `LM358`, `NE555`, `MCP2515`, `ATmega328P`, `LM7805`, `TL072`.
 */

import {
  buildChipSpec,
  buildDipSpec,
  buildGullwingSpec,
  buildSot223Spec,
  buildSot23Spec,
  buildTo220Spec,
  buildTo92Spec,
} from "./packages.ts";
import {
  type ComponentSpec,
  type PinType,
  makeComponentSpec,
  truncStr,
} from "./types.ts";

type SExpr = string | SExpr[];

export interface ParsedKicadPin {
  number: string;
  name: string;
  kicadType: string;
  pinType: PinType;
}

export interface ParsedKicadSymbol {
  name: string;
  extendsName: string | null;
  properties: Record<string, string>;
  pins: ParsedKicadPin[];
}

/**
 * Streaming tokenizer & recursive-descent S-expression parser for KiCad `.kicad_sym`.
 * Zero external dependencies, bounded depth, handles escaped quotes `\"` & `\\`.
 */
export function parseSExpr(src: string): SExpr[] {
  const roots: SExpr[] = [];
  const stack: SExpr[][] = [];
  let i = 0;
  const n = src.length;

  const pushAtom = (atom: string): void => {
    if (stack.length > 0) {
      stack[stack.length - 1].push(atom);
    } else {
      roots.push(atom);
    }
  };

  while (i < n) {
    const ch = src[i];
    if (ch === " " || ch === "\t" || ch === "\r" || ch === "\n") {
      i += 1;
      continue;
    }
    if (ch === ";") {
      while (i < n && src[i] !== "\n") i += 1;
      continue;
    }
    if (ch === "(") {
      if (stack.length >= 64) {
        throw new Error("KiCad .kicad_sym nesting depth exceeds 64");
      }
      const list: SExpr[] = [];
      stack.push(list);
      i += 1;
      continue;
    }
    if (ch === ")") {
      const done = stack.pop();
      if (!done) {
        throw new Error("KiCad .kicad_sym unexpected ')'");
      }
      if (stack.length > 0) {
        stack[stack.length - 1].push(done);
      } else {
        roots.push(done);
      }
      i += 1;
      continue;
    }
    if (ch === '"') {
      i += 1;
      let out = "";
      while (i < n && src[i] !== '"') {
        if (src[i] === "\\" && i + 1 < n) {
          const nxt = src[i + 1];
          if (nxt === "n") out += "\n";
          else if (nxt === "t") out += "\t";
          else out += nxt;
          i += 2;
        } else {
          out += src[i];
          i += 1;
        }
      }
      if (i >= n || src[i] !== '"') {
        throw new Error("KiCad .kicad_sym unterminated string literal");
      }
      i += 1;
      pushAtom(out);
      continue;
    }
    const start = i;
    while (
      i < n &&
      src[i] !== " " &&
      src[i] !== "\t" &&
      src[i] !== "\r" &&
      src[i] !== "\n" &&
      src[i] !== "(" &&
      src[i] !== ")" &&
      src[i] !== '"'
    ) {
      i += 1;
    }
    pushAtom(src.slice(start, i));
  }

  if (stack.length > 0) {
    throw new Error("KiCad .kicad_sym unclosed '('");
  }
  return roots;
}

export function mapKicadPinType(kicadType: string): PinType {
  switch (kicadType.toLowerCase()) {
    case "input":
      return "in";
    case "output":
    case "tri_state":
    case "open_collector":
    case "open_emitter":
      return "out";
    case "bidirectional":
      return "bidir";
    case "power_in":
      return "pwr_in";
    case "power_out":
      return "pwr_out";
    case "no_connect":
    case "free":
      return "nc";
    case "passive":
    case "unspecified":
    default:
      return "passive";
  }
}

function listHead(node: SExpr): string | null {
  return Array.isArray(node) && typeof node[0] === "string" ? node[0] : null;
}

function collectPinsFromSymbolNode(node: SExpr[], out: Map<string, ParsedKicadPin>): void {
  for (let i = 2; i < node.length; i++) {
    const child = node[i];
    if (!Array.isArray(child)) continue;
    const head = listHead(child);
    if (head === "symbol") {
      // Nested unit symbol (e.g. LM358_0_1, LM358_1_1)
      collectPinsFromSymbolNode(child, out);
    } else if (head === "pin") {
      const kicadType = typeof child[1] === "string" ? child[1] : "passive";
      let pinName = "";
      let pinNumber = "";
      for (let j = 2; j < child.length; j++) {
        const sub = child[j];
        if (!Array.isArray(sub)) continue;
        const sh = listHead(sub);
        if (sh === "name" && typeof sub[1] === "string") pinName = sub[1];
        else if (sh === "number" && typeof sub[1] === "string") pinNumber = sub[1];
      }
      if (pinNumber.trim().length > 0 && !out.has(pinNumber.trim())) {
        out.set(pinNumber.trim(), {
          number: pinNumber.trim(),
          name: pinName.trim(),
          kicadType,
          pinType: mapKicadPinType(kicadType),
        });
      }
    }
  }
}

/**
 * Parse all top-level symbols inside a `.kicad_sym` source text (resolving `(extends ...)`).
 */
export function parseKicadSymLib(src: string): Map<string, ParsedKicadSymbol> {
  const roots = parseSExpr(src);
  const rawSyms = new Map<string, ParsedKicadSymbol>();

  const visitRoot = (node: SExpr): void => {
    if (!Array.isArray(node)) return;
    const head = listHead(node);
    if (head === "kicad_symbol_lib") {
      for (let i = 1; i < node.length; i++) {
        visitRoot(node[i]);
      }
    } else if (head === "symbol" && typeof node[1] === "string") {
      const name = node[1];
      let extendsName: string | null = null;
      const properties: Record<string, string> = {};
      const pinMap = new Map<string, ParsedKicadPin>();

      for (let i = 2; i < node.length; i++) {
        const child = node[i];
        if (!Array.isArray(child)) continue;
        const ch = listHead(child);
        if (ch === "extends" && typeof child[1] === "string") {
          extendsName = child[1];
        } else if (ch === "property" && typeof child[1] === "string" && typeof child[2] === "string") {
          properties[child[1]] = child[2];
        }
      }
      collectPinsFromSymbolNode(node, pinMap);

      const sortedPins = Array.from(pinMap.values()).sort((a, b) => {
        const na = Number.parseInt(a.number, 10);
        const nb = Number.parseInt(b.number, 10);
        if (Number.isFinite(na) && Number.isFinite(nb) && String(na) === a.number && String(nb) === b.number) {
          return na - nb;
        }
        return a.number.localeCompare(b.number);
      });

      rawSyms.set(name, {
        name,
        extendsName,
        properties,
        pins: sortedPins,
      });
    }
  };

  for (const r of roots) visitRoot(r);

  // Resolve `(extends "BaseSymbol")` inheritance (depth-bounded)
  const resolved = new Map<string, ParsedKicadSymbol>();
  const resolveOne = (name: string, depth: number): ParsedKicadSymbol | null => {
    if (depth > 8) return null;
    if (resolved.has(name)) return resolved.get(name)!;
    const sym = rawSyms.get(name);
    if (!sym) return null;
    if (!sym.extendsName) {
      resolved.set(name, sym);
      return sym;
    }
    const base = resolveOne(sym.extendsName, depth + 1);
    if (!base) {
      resolved.set(name, sym);
      return sym;
    }
    const mergedProps = { ...base.properties, ...sym.properties };
    const mergedPins = sym.pins.length > 0 ? sym.pins : base.pins;
    const out: ParsedKicadSymbol = {
      name: sym.name,
      extendsName: sym.extendsName,
      properties: mergedProps,
      pins: mergedPins,
    };
    resolved.set(name, out);
    return out;
  };

  for (const name of rawSyms.keys()) {
    resolveOne(name, 0);
  }
  return resolved;
}

function buildGeometryForSymbol(sym: ParsedKicadSymbol): ComponentSpec {
  const fpProp = sym.properties["Footprint"] ?? "";
  const fpClean = fpProp.includes(":") ? fpProp.split(":").pop()! : fpProp;
  const fpLower = fpClean.toLowerCase();
  const pinCount = Math.max(2, sym.pins.length);
  const evenPins = pinCount % 2 === 0 ? pinCount : pinCount + 1;

  const pinTypes: Record<string, PinType> = {};
  const ncPads: string[] = [];
  const aliasGroups = new Map<string, string[]>();

  for (const pin of sym.pins) {
    pinTypes[pin.number] = pin.pinType;
    if (pin.pinType === "nc") {
      ncPads.push(pin.number);
    }
    // Strip KiCad overbar syntax ~{NAME} -> NAME#
    const cleanName = pin.name
      .replace(/^~\{(.+)\}$/, "$1#")
      .replace(/^~+/, "")
      .trim();
    if (cleanName.length > 0 && cleanName !== "~" && cleanName !== pin.number) {
      const list = aliasGroups.get(cleanName) ?? [];
      if (!list.includes(pin.number)) list.push(pin.number);
      aliasGroups.set(cleanName, list);
    }
  }

  const pinAliases: Record<string, string[]> = {};
  for (const [k, v] of aliasGroups.entries()) {
    pinAliases[truncStr(k)] = v;
  }

  const lcsc =
    sym.properties["LCSC"] ??
    sym.properties["LCSC Part"] ??
    sym.properties["Supplier Part"] ??
    null;
  const mpn =
    sym.properties["MPN"] ??
    sym.properties["Manufacturer_Part_Number"] ??
    sym.properties["Manf#"] ??
    null;
  const value = sym.properties["Value"] || sym.name;

  const fpTrimmed = fpClean.trim();
  if (fpTrimmed.length === 0) {
    throw new Error(
      `KiCad symbol '${sym.name}' has no Footprint property; refusing to fabricate a default SOIC/SOT-23 footprint. Specify a supported Footprint or use lcsc:<LCSC_ID>, pkg:<name>, a .kicad_mod file, or custom_footprint.`
    );
  }

  const hasExposedPad = /(?:^|[-_])1?ep(?:$|[-_0-9])/i.test(fpLower) || fpLower.includes("epad");

  let base: ComponentSpec;
  if (/(?:^|[^a-z])dip[-_]?(\d+)(?!\d)/i.test(fpLower)) {
    const m = fpLower.match(/(?:^|[^a-z])dip[-_]?(\d+)(?!\d)/i);
    const n = m ? Math.max(4, Number.parseInt(m[1], 10)) : Math.max(4, evenPins);
    const wide = fpLower.includes("w15.24") || n >= 32;
    base = buildDipSpec(n, wide, { footprint_name: fpTrimmed || `DIP-${n}` });
  } else if (!hasExposedPad && /(?:^|[^a-z])tssop[-_]?(\d+)(?!\d)/i.test(fpLower)) {
    const m = fpLower.match(/(?:^|[^a-z])tssop[-_]?(\d+)(?!\d)/i);
    const n = m ? Number.parseInt(m[1], 10) : Math.max(8, evenPins);
    base = buildGullwingSpec("TSSOP", n, 650_000, 4_400_000, { footprint_name: fpTrimmed || `TSSOP-${n}` });
  } else if (!hasExposedPad && /(?:^|[^a-z])ssop[-_]?(\d+)(?!\d)/i.test(fpLower)) {
    const m = fpLower.match(/(?:^|[^a-z])ssop[-_]?(\d+)(?!\d)/i);
    const n = m ? Number.parseInt(m[1], 10) : Math.max(8, evenPins);
    base = buildGullwingSpec("SSOP", n, 650_000, 5_300_000, { footprint_name: fpTrimmed || `SSOP-${n}` });
  } else if (!hasExposedPad && /(?:^|[^a-z])soic[-_]?(\d+)(?!\d)/i.test(fpLower)) {
    const m = fpLower.match(/(?:^|[^a-z])soic[-_]?(\d+)(?!\d)/i);
    const n = m ? Number.parseInt(m[1], 10) : Math.max(8, evenPins);
    const wide = fpLower.includes("7.5mm") || n >= 18;
    base = buildGullwingSpec("SOIC", n, 1_270_000, wide ? 7_500_000 : 3_900_000, {
      footprint_name: fpTrimmed || `SOIC-${n}`,
    });
  } else if (/(?:^|[^a-z])sot[-_]?223(?:$|[^0-9])/i.test(fpLower)) {
    base = buildSot223Spec({ footprint_name: fpTrimmed || "SOT-223" });
  } else if (/(?:^|[^a-z])sot[-_]?23[-_]?6(?:$|[^0-9])/i.test(fpLower)) {
    base = buildSot23Spec(6, { footprint_name: fpTrimmed || "SOT-23-6" });
  } else if (/(?:^|[^a-z])sot[-_]?23[-_]?5(?:$|[^0-9])/i.test(fpLower)) {
    base = buildSot23Spec(5, { footprint_name: fpTrimmed || "SOT-23-5" });
  } else if (/(?:^|[^a-z])sot[-_]?23(?:[-_]?3)?(?:$|[^0-9])/i.test(fpLower)) {
    base = buildSot23Spec(3, { footprint_name: fpTrimmed || "SOT-23-3" });
  } else if (/(?:^|[^a-z])to[-_]?220(?:$|[^0-9])/i.test(fpLower)) {
    base = buildTo220Spec(value);
  } else if (/(?:^|[^a-z])to[-_]?92(?:$|[^0-9])/i.test(fpLower)) {
    base = buildTo92Spec(undefined, value);
  } else if (/(?:^|[^0-9])0603(?:$|[^0-9])/i.test(fpLower) && pinCount === 2) {
    base = buildChipSpec("res", "0603", value, { footprint_name: fpTrimmed || "R_0603" });
  } else if (/(?:^|[^0-9])0402(?:$|[^0-9])/i.test(fpLower) && pinCount === 2) {
    base = buildChipSpec("res", "0402", value, { footprint_name: fpTrimmed || "R_0402" });
  } else if (/(?:^|[^0-9])0805(?:$|[^0-9])/i.test(fpLower) && pinCount === 2) {
    base = buildChipSpec("res", "0805", value, { footprint_name: fpTrimmed || "R_0805" });
  } else {
    throw new Error(
      `KiCad symbol '${sym.name}' requests unsupported footprint '${fpProp}'; refusing to fabricate a substitute SOIC/SOT-23 footprint. Supported kicad_sym: synthesis families are DIP, SOIC, SSOP, TSSOP (without exposed pad), SOT-23, SOT-223, TO-220, TO-92, and 2-pin 0402/0603/0805. Use lcsc:<LCSC_ID>, pkg:<name>, a .kicad_mod file, or custom_footprint instead.`
    );
  }

  if (sym.pins.length > base.pads.length) {
    throw new Error(
      `KiCad symbol '${sym.name}' has ${sym.pins.length} pins but synthesized footprint '${fpProp}' only has ${base.pads.length} pads; refusing to drop pins.`
    );
  }

  // Re-map pad IDs if symbol uses non-numeric pin numbers (e.g. A1, K, G, D, S)
  const pads = base.pads.map((p, idx) => {
    const directType = pinTypes[p.id];
    if (directType) {
      return { ...p, pin_type: directType };
    }
    const symPin = sym.pins[idx];
    if (symPin && !base.pads.some((other) => other.id === symPin.number)) {
      return { ...p, id: symPin.number, pin_type: symPin.pinType };
    }
    return p;
  });

  return makeComponentSpec({
    ...base,
    footprint_name: fpClean || base.footprint_name,
    value,
    lcsc: lcsc && lcsc.trim().length > 0 ? lcsc.trim() : null,
    mpn: mpn && mpn.trim().length > 0 ? mpn.trim() : null,
    pads,
    pin_aliases: pinAliases,
    nc_pads: ncPads,
  });
}

// ---------------------------------------------------------------------------
// Bundled Offline Common KiCad 8 `.kicad_sym` Library (LM358, NE555, MCP2515, etc.)
// ---------------------------------------------------------------------------

export const BUNDLED_KICAD_SYM_LIB = `(kicad_symbol_lib
  (version 20231120)
  (generator "tracera_plugin_parts")
  (symbol "LM358"
    (property "Reference" "U" (at 0 5.08 0))
    (property "Value" "LM358" (at 0 -5.08 0))
    (property "Footprint" "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm" (at 0 0 0))
    (property "LCSC" "C7950" (at 0 0 0))
    (property "MPN" "LM358DR" (at 0 0 0))
    (symbol "LM358_1_1"
      (pin output line (at 7.62 0 180) (length 2.54) (name "OUT1" (effects)) (number "1" (effects)))
      (pin input line (at -7.62 -2.54 0) (length 2.54) (name "IN1-" (effects)) (number "2" (effects)))
      (pin input line (at -7.62 2.54 0) (length 2.54) (name "IN1+" (effects)) (number "3" (effects)))
    )
    (symbol "LM358_2_1"
      (pin input line (at -7.62 2.54 0) (length 2.54) (name "IN2+" (effects)) (number "5" (effects)))
      (pin input line (at -7.62 -2.54 0) (length 2.54) (name "IN2-" (effects)) (number "6" (effects)))
      (pin output line (at 7.62 0 180) (length 2.54) (name "OUT2" (effects)) (number "7" (effects)))
    )
    (symbol "LM358_3_1"
      (pin power_in line (at 0 -7.62 90) (length 2.54) (name "GND" (effects)) (number "4" (effects)))
      (pin power_in line (at 0 7.62 270) (length 2.54) (name "VCC" (effects)) (number "8" (effects)))
    )
  )
  (symbol "TL072"
    (extends "LM358")
    (property "Value" "TL072" (at 0 -5.08 0))
    (property "LCSC" "C6962" (at 0 0 0))
    (property "MPN" "TL072CDR" (at 0 0 0))
  )
  (symbol "NE555"
    (property "Reference" "U" (at 0 10.16 0))
    (property "Value" "NE555" (at 0 -10.16 0))
    (property "Footprint" "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm" (at 0 0 0))
    (property "LCSC" "C46749" (at 0 0 0))
    (property "MPN" "NE555DR" (at 0 0 0))
    (symbol "NE555_1_1"
      (pin power_in line (at 0 -12.7 90) (length 2.54) (name "GND" (effects)) (number "1" (effects)))
      (pin input line (at -10.16 -2.54 0) (length 2.54) (name "TR" (effects)) (number "2" (effects)))
      (pin output line (at 10.16 0 180) (length 2.54) (name "Q" (effects)) (number "3" (effects)))
      (pin input line (at -2.54 12.7 270) (length 2.54) (name "R" (effects)) (number "4" (effects)))
      (pin input line (at 10.16 -5.08 180) (length 2.54) (name "CV" (effects)) (number "5" (effects)))
      (pin input line (at -10.16 2.54 0) (length 2.54) (name "THR" (effects)) (number "6" (effects)))
      (pin input line (at -10.16 5.08 0) (length 2.54) (name "DIS" (effects)) (number "7" (effects)))
      (pin power_in line (at 2.54 12.7 270) (length 2.54) (name "VCC" (effects)) (number "8" (effects)))
    )
  )
  (symbol "MCP2515"
    (property "Reference" "U" (at 0 15.24 0))
    (property "Value" "MCP2515" (at 0 -15.24 0))
    (property "Footprint" "Package_SO:SOIC-18W_7.5x11.6mm_P1.27mm" (at 0 0 0))
    (property "LCSC" "C7447" (at 0 0 0))
    (property "MPN" "MCP2515-I/SO" (at 0 0 0))
    (symbol "MCP2515_1_1"
      (pin output line (at -12.7 10.16 0) (length 2.54) (name "TXCAN" (effects)) (number "1" (effects)))
      (pin input line (at -12.7 7.62 0) (length 2.54) (name "RXCAN" (effects)) (number "2" (effects)))
      (pin output line (at -12.7 5.08 0) (length 2.54) (name "CLKOUT" (effects)) (number "3" (effects)))
      (pin input line (at -12.7 2.54 0) (length 2.54) (name "~{TX0RTS}" (effects)) (number "4" (effects)))
      (pin input line (at -12.7 0 0) (length 2.54) (name "~{TX1RTS}" (effects)) (number "5" (effects)))
      (pin input line (at -12.7 -2.54 0) (length 2.54) (name "~{TX2RTS}" (effects)) (number "6" (effects)))
      (pin output line (at -12.7 -5.08 0) (length 2.54) (name "OSC2" (effects)) (number "7" (effects)))
      (pin input line (at -12.7 -7.62 0) (length 2.54) (name "OSC1" (effects)) (number "8" (effects)))
      (pin power_in line (at 0 -15.24 90) (length 2.54) (name "VSS" (effects)) (number "9" (effects)))
      (pin output line (at 12.7 -7.62 180) (length 2.54) (name "~{RX1BF}" (effects)) (number "10" (effects)))
      (pin output line (at 12.7 -5.08 180) (length 2.54) (name "~{RX0BF}" (effects)) (number "11" (effects)))
      (pin output line (at 12.7 -2.54 180) (length 2.54) (name "~{INT}" (effects)) (number "12" (effects)))
      (pin input line (at 12.7 0 180) (length 2.54) (name "SCK" (effects)) (number "13" (effects)))
      (pin input line (at 12.7 2.54 180) (length 2.54) (name "SI" (effects)) (number "14" (effects)))
      (pin output line (at 12.7 5.08 180) (length 2.54) (name "SO" (effects)) (number "15" (effects)))
      (pin input line (at 12.7 7.62 180) (length 2.54) (name "~{CS}" (effects)) (number "16" (effects)))
      (pin input line (at 12.7 10.16 180) (length 2.54) (name "~{RESET}" (effects)) (number "17" (effects)))
      (pin power_in line (at 0 15.24 270) (length 2.54) (name "VDD" (effects)) (number "18" (effects)))
    )
  )
  (symbol "LM7805"
    (property "Reference" "U" (at 0 5.08 0))
    (property "Value" "LM7805" (at 0 -5.08 0))
    (property "Footprint" "Package_TO_SOT_THT:TO-220-3_Vertical" (at 0 0 0))
    (property "LCSC" "C7611" (at 0 0 0))
    (property "MPN" "L7805CV" (at 0 0 0))
    (symbol "LM7805_1_1"
      (pin power_in line (at -7.62 0 0) (length 2.54) (name "VI" (effects)) (number "1" (effects)))
      (pin power_in line (at 0 -5.08 90) (length 2.54) (name "GND" (effects)) (number "2" (effects)))
      (pin power_out line (at 7.62 0 180) (length 2.54) (name "VO" (effects)) (number "3" (effects)))
    )
  )
  (symbol "ATmega328P"
    (property "Reference" "U" (at 0 20.32 0))
    (property "Value" "ATmega328P" (at 0 -20.32 0))
    (property "Footprint" "Package_DIP:DIP-28_W7.62mm" (at 0 0 0))
    (property "LCSC" "C14877" (at 0 0 0))
    (property "MPN" "ATMEGA328P-PU" (at 0 0 0))
    (symbol "ATmega328P_1_1"
      (pin bidirectional line (at -12.7 15.24 0) (length 2.54) (name "PC6_RESET" (effects)) (number "1" (effects)))
      (pin bidirectional line (at -12.7 12.7 0) (length 2.54) (name "PD0_RXD" (effects)) (number "2" (effects)))
      (pin bidirectional line (at -12.7 10.16 0) (length 2.54) (name "PD1_TXD" (effects)) (number "3" (effects)))
      (pin bidirectional line (at -12.7 7.62 0) (length 2.54) (name "PD2" (effects)) (number "4" (effects)))
      (pin bidirectional line (at -12.7 5.08 0) (length 2.54) (name "PD3" (effects)) (number "5" (effects)))
      (pin bidirectional line (at -12.7 2.54 0) (length 2.54) (name "PD4" (effects)) (number "6" (effects)))
      (pin power_in line (at 0 20.32 270) (length 2.54) (name "VCC" (effects)) (number "7" (effects)))
      (pin power_in line (at 0 -20.32 90) (length 2.54) (name "GND" (effects)) (number "8" (effects)))
      (pin bidirectional line (at -12.7 -2.54 0) (length 2.54) (name "PB6_XTAL1" (effects)) (number "9" (effects)))
      (pin bidirectional line (at -12.7 -5.08 0) (length 2.54) (name "PB7_XTAL2" (effects)) (number "10" (effects)))
      (pin bidirectional line (at -12.7 -7.62 0) (length 2.54) (name "PD5" (effects)) (number "11" (effects)))
      (pin bidirectional line (at -12.7 -10.16 0) (length 2.54) (name "PD6" (effects)) (number "12" (effects)))
      (pin bidirectional line (at -12.7 -12.7 0) (length 2.54) (name "PD7" (effects)) (number "13" (effects)))
      (pin bidirectional line (at -12.7 -15.24 0) (length 2.54) (name "PB0" (effects)) (number "14" (effects)))
      (pin bidirectional line (at 12.7 -15.24 180) (length 2.54) (name "PB1" (effects)) (number "15" (effects)))
      (pin bidirectional line (at 12.7 -12.7 180) (length 2.54) (name "PB2_SS" (effects)) (number "16" (effects)))
      (pin bidirectional line (at 12.7 -10.16 180) (length 2.54) (name "PB3_MOSI" (effects)) (number "17" (effects)))
      (pin bidirectional line (at 12.7 -7.62 180) (length 2.54) (name "PB4_MISO" (effects)) (number "18" (effects)))
      (pin bidirectional line (at 12.7 -5.08 180) (length 2.54) (name "PB5_SCK" (effects)) (number "19" (effects)))
      (pin power_in line (at 2.54 20.32 270) (length 2.54) (name "AVCC" (effects)) (number "20" (effects)))
      (pin passive line (at 12.7 0 180) (length 2.54) (name "AREF" (effects)) (number "21" (effects)))
      (pin power_in line (at 2.54 -20.32 90) (length 2.54) (name "GND" (effects)) (number "22" (effects)))
      (pin bidirectional line (at 12.7 2.54 180) (length 2.54) (name "PC0" (effects)) (number "23" (effects)))
      (pin bidirectional line (at 12.7 5.08 180) (length 2.54) (name "PC1" (effects)) (number "24" (effects)))
      (pin bidirectional line (at 12.7 7.62 180) (length 2.54) (name "PC2" (effects)) (number "25" (effects)))
      (pin bidirectional line (at 12.7 10.16 180) (length 2.54) (name "PC3" (effects)) (number "26" (effects)))
      (pin bidirectional line (at 12.7 12.7 180) (length 2.54) (name "PC4_SDA" (effects)) (number "27" (effects)))
      (pin bidirectional line (at 12.7 15.24 180) (length 2.54) (name "PC5_SCL" (effects)) (number "28" (effects)))
    )
  )
)`;

let cachedBundledLib: Map<string, ParsedKicadSymbol> | null = null;

function getBundledLib(): Map<string, ParsedKicadSymbol> {
  if (!cachedBundledLib) {
    cachedBundledLib = parseKicadSymLib(BUNDLED_KICAD_SYM_LIB);
  }
  return cachedBundledLib;
}

export function listBundledKicadSymbols(): string[] {
  return Array.from(getBundledLib().keys()).sort();
}

/**
 * Resolve `kicad_sym:<name>` using optional `params.src` (raw `.kicad_sym` text)
 * or the bundled offline KiCad symbol library.
 */
export function resolveKicadSymUri(
  uri: string,
  params?: Record<string, unknown>
): ComponentSpec {
  const symName = (uri.startsWith("kicad_sym:") ? uri.slice("kicad_sym:".length) : uri).trim();
  if (symName.length === 0) {
    throw new Error("kicad_sym: URI requires a symbol name (e.g. kicad_sym:LM358)");
  }

  const src = typeof params?.src === "string" ? params.src : null;
  const lib = src ? parseKicadSymLib(src) : getBundledLib();

  // Exact match, case-insensitive match, or wildcard "*" (first symbol in provided src)
  let found = lib.get(symName);
  if (!found) {
    const lower = symName.toLowerCase();
    for (const [k, v] of lib.entries()) {
      if (k.toLowerCase() === lower) {
        found = v;
        break;
      }
    }
  }
  if (!found && symName === "*" && lib.size > 0) {
    found = lib.values().next().value;
  }

  if (!found) {
    throw new Error(
      `KiCad symbol '${symName}' not found (available: ${Array.from(lib.keys()).sort().join(", ")})`
    );
  }
  return buildGeometryForSymbol(found);
}
