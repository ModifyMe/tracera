/**
 * Minimal `board_ir_v1` subset consumed by the SPICE plugin (see `crates/tracera-core/src/ir_json.rs`).
 */

export type Pt = [number, number];

export interface PadIr {
  id: string;
  net?: string | null;
  pin_type?: string;
  hole_type?: string;
}

export interface ComponentIr {
  refdes: string;
  footprint_name: string;
  value?: string;
  lcsc?: string | null;
  mpn?: string | null;
  mount_type?: string;
  dnp?: boolean;
  side?: string;
  pos?: Pt;
  voltage_rating_mv?: number | null;
  power_rating_mw?: number | null;
  pads: PadIr[];
  pin_aliases?: Record<string, string[]>;
  nc_pads?: string[];
}

export interface NetIr {
  name: string;
  power_source?: boolean;
  pads?: { refdes: string; pad_id: string }[];
  class?: { voltage_mv?: number | null; current_ma?: number | null } | null;
}

export interface BoardIr {
  ir_version?: number;
  components: ComponentIr[];
  nets?: NetIr[];
}

export function extractBoard(params: Record<string, unknown> | undefined): BoardIr | null {
  if (!params || typeof params !== "object") return null;
  const cand = (params.board ?? params.state) as Partial<BoardIr> | undefined;
  if (!cand || typeof cand !== "object" || !Array.isArray(cand.components)) return null;
  return {
    ir_version: typeof cand.ir_version === "number" ? cand.ir_version : 1,
    components: cand.components.filter((c) => c && typeof c.refdes === "string" && Array.isArray(c.pads)),
    nets: Array.isArray(cand.nets) ? cand.nets : [],
  };
}

/** Pad ids for a pin alias (case-insensitive), e.g. `VIN` -> ["3"]. */
export function aliasPads(comp: ComponentIr, ...names: string[]): string[] {
  const al = comp.pin_aliases ?? {};
  for (const n of names) {
    for (const [k, v] of Object.entries(al)) if (k.toUpperCase() === n.toUpperCase() && v.length > 0) return v;
  }
  return [];
}

export function padNet(comp: ComponentIr, padId: string): string | null {
  const p = comp.pads.find((x) => x.id === padId);
  return p && typeof p.net === "string" && p.net.length > 0 ? p.net : null;
}

/** First connected net among the pads of the first matching alias. */
export function aliasNet(comp: ComponentIr, ...names: string[]): string | null {
  for (const n of names) {
    for (const pid of aliasPads(comp, n)) {
      const net = padNet(comp, pid);
      if (net) return net;
    }
  }
  return null;
}

export function partText(comp: ComponentIr): string {
  return `${comp.mpn ?? ""} ${comp.value ?? ""}`.toUpperCase();
}
