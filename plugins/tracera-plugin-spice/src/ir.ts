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

export interface PanelInfo {
  cols: number;
  rows: number;
  tileCount: number;
  canonicalTile: string;
  canonicalPrefix: string;
}

const PANEL_TILE_RE = /^P([1-9]\d*)x([1-9]\d*)_(.+)$/;
const PANEL_MECH_RE = /^PANEL_/i;

/**
 * Detect expanded panelized boards (where components/nets carry `P<col>x<row>_` tile prefixes
 * such as `P1x1_`, `P2x1_`, plus optional `PANEL_*` breakaway fiducials/tooling/mousebites)
 * and extract the canonical single tile (`P1x1`) with its tile prefix stripped.
 */
export function normalizePanelBoard(board: BoardIr): { board: BoardIr; panelInfo: PanelInfo | null } {
  if (board.components.length === 0) return { board, panelInfo: null };

  const panelMechCount = board.components.filter((c) => PANEL_MECH_RE.test(c.refdes)).length;
  const nonMech = board.components.filter((c) => !PANEL_MECH_RE.test(c.refdes));
  if (nonMech.length === 0) return { board, panelInfo: null };

  const tiles = new Map<string, { col: number; row: number }>();
  for (const c of nonMech) {
    const m = PANEL_TILE_RE.exec(c.refdes);
    if (!m) return { board, panelInfo: null };
    const col = Number(m[1]);
    const row = Number(m[2]);
    tiles.set(`${col}x${row}`, { col, row });
  }

  let tiledNetCount = 0;
  for (const c of nonMech) {
    for (const p of c.pads) {
      if (!p.net || PANEL_MECH_RE.test(p.net)) continue;
      if (!PANEL_TILE_RE.test(p.net)) return { board, panelInfo: null };
      tiledNetCount++;
    }
  }
  for (const n of board.nets ?? []) {
    if (!n.name || PANEL_MECH_RE.test(n.name)) continue;
    if (!PANEL_TILE_RE.test(n.name)) return { board, panelInfo: null };
    tiledNetCount++;
  }

  if (tiles.size < 2 && panelMechCount === 0 && tiledNetCount === 0) {
    return { board, panelInfo: null };
  }

  let maxCol = 0;
  let maxRow = 0;
  for (const t of tiles.values()) {
    if (t.col > maxCol) maxCol = t.col;
    if (t.row > maxRow) maxRow = t.row;
  }

  const canon =
    tiles.get("1x1") ??
    [...tiles.values()].sort((a, b) => (a.row !== b.row ? a.row - b.row : a.col - b.col))[0]!;
  const canonicalTile = `P${canon.col}x${canon.row}`;
  const canonicalPrefix = `${canonicalTile}_`;

  const components: ComponentIr[] = board.components
    .filter((c) => c.refdes.startsWith(canonicalPrefix))
    .map((c) => ({
      ...c,
      refdes: c.refdes.slice(canonicalPrefix.length),
      pads: c.pads.map((p) => ({
        ...p,
        net:
          typeof p.net === "string" && p.net.startsWith(canonicalPrefix)
            ? p.net.slice(canonicalPrefix.length)
            : p.net,
      })),
    }));

  const nets: NetIr[] = (board.nets ?? [])
    .filter((n) => n.name.startsWith(canonicalPrefix))
    .map((n) => ({
      ...n,
      name: n.name.slice(canonicalPrefix.length),
      ...(n.pads
        ? {
            pads: n.pads
              .filter((pr) => pr.refdes.startsWith(canonicalPrefix))
              .map((pr) => ({
                ...pr,
                refdes: pr.refdes.slice(canonicalPrefix.length),
              })),
          }
        : {}),
    }));

  return {
    board: {
      ir_version: board.ir_version,
      components,
      nets,
    },
    panelInfo: {
      cols: maxCol,
      rows: maxRow,
      tileCount: tiles.size,
      canonicalTile,
      canonicalPrefix,
    },
  };
}
