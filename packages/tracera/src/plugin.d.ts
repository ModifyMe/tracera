/**
 * Official TypeScript interfaces for Tracera v2.0 Tier-2 JSON-RPC 2.0 stdio plugins.
 * All spatial coordinates are exact integer nanometers (`number`) and rotations are
 * exact integer millidegrees (`number`).
 */

export type PluginCapability = "part" | "drc" | "export" | "transform" | "model3d";
export type CopperLayerName = "top" | "bottom" | "in1" | "in2" | "in3" | "in4" | "in5" | "in6";
export type PtNm = [number, number];
export type RectNm = [number, number, number, number];

export interface TraceraPluginPermissions {
  network?: boolean;
  offline_cache?: boolean;
}

export interface TraceraPluginManifest {
  schema_version: 1;
  name: string;
  version: string;
  description?: string;
  protocol?: "jsonrpc-2.0-stdio";
  persistent?: boolean;
  command: string[];
  capabilities: PluginCapability[];
  part_prefixes?: string[];
  export_formats?: string[];
  transform_ops?: string[];
  drc_rules?: string[];
  timeout_ms?: number;
  permissions?: TraceraPluginPermissions;
}

export interface Model3dRefIr {
  path: string;
  offset_nm: [number, number, number];
  rot_mdeg: [number, number, number];
}

export interface DielectricLayerIr {
  thickness_nm: number;
  er_x100: number;
  is_core: boolean;
}

export interface OutlineIr {
  width_nm: number;
  height_nm: number;
  corner_radius_nm: number;
  thickness_nm: number;
  copper_oz: number;
  layer_count: number;
  stackup: string;
  dielectrics: DielectricLayerIr[];
  outer: PtNm[];
  cutouts: PtNm[][];
  vscore_lines: Array<[PtNm, PtNm]>;
}

export interface DesignRulesIr {
  name: string;
  min_trace_nm: number;
  min_clearance_nm: number;
  min_via_drill_nm: number;
  min_via_od_nm: number;
  min_via_annular_nm: number;
  min_tht_annular_nm: number;
  min_pth_to_copper_nm: number;
  min_npth_to_copper_nm: number;
  min_drill_to_drill_diff_nm: number;
  min_drill_to_drill_same_nm: number;
  min_copper_to_edge_nm: number;
  min_mask_bridge_nm: number;
  warn_mask_bridge_nm: number;
  mask_expansion_nm: number;
  min_pour_width_nm: number;
  min_slot_width_nm: number;
  min_cutout_width_nm: number;
  min_silk_width_nm: number;
  min_silk_height_nm: number;
  min_silk_to_mask_nm: number;
  min_microvia_drill_nm: number;
  min_microvia_od_nm: number;
  min_microvia_annular_nm: number;
  min_microvia_drill_to_drill_nm: number;
  max_microvia_aspect_pct: number;
  allow_stacked_microvias: boolean;
}

export interface PanelIr {
  cols: number;
  rows: number;
  rail_nm: number;
  gap_nm: number;
  style: "vscore" | "mousebite";
}

export interface PadIr {
  id: string;
  pos: PtNm;
  world_pos: PtNm;
  size: PtNm;
  rot_mdeg: number;
  world_rot_mdeg: number;
  shape: "rect" | "rounded_rect" | "circle" | "obround";
  radius_nm: number;
  hole_type: "none" | "pth" | "npth";
  drill_nm: number;
  slot_nm: PtNm | null;
  mask_expansion_nm: number | null;
  paste_apertures: RectNm[];
  pin_type: "passive" | "in" | "out" | "bidir" | "pwr_in" | "pwr_out" | "nc";
  thermal_relief: boolean;
  fine_pitch: boolean;
  net: string | null;
}

export type SilkPrimitiveIr =
  | { kind: "line"; a: PtNm; b: PtNm; width_nm: number }
  | { kind: "circle"; center: PtNm; radius_nm: number; width_nm: number; filled: boolean };

export interface LocalThermalViaIr {
  local_pos: PtNm;
  drill_nm: number;
  outer_dia_nm: number;
  net: string;
  tented_top: boolean;
  tented_bottom: boolean;
}

export interface ComponentIr {
  refdes: string;
  footprint_name: string;
  value: string;
  lcsc: string | null;
  mpn: string | null;
  voltage_rating_mv: number | null;
  power_rating_mw: number | null;
  sch_group: string | null;
  mount_type: "smd" | "tht" | "mech";
  dnp: boolean;
  side: "top" | "bottom";
  pos: PtNm;
  rot_mdeg: number;
  locked: boolean;
  allow_edge_overhang: boolean;
  edge_datum_local: PtNm;
  cpl_rot_offset_mdeg: number;
  cpl_xy_offset_nm: PtNm;
  height_nm: number | null;
  model3d: Model3dRefIr | null;
  courtyard: RectNm;
  courtyard_extra?: RectNm[];
  body: RectNm;
  pads: PadIr[];
  pin_aliases: Record<string, string[]>;
  nc_pads: string[];
  silk: SilkPrimitiveIr[];
  thermal_vias: LocalThermalViaIr[];
}

export interface NetIr {
  name: string;
  power_source: boolean;
  pads: Array<{ refdes: string; pad_id: string }>;
  class: {
    width_nm: number | null;
    clearance_nm: number | null;
    via_drill_nm: number | null;
    via_od_nm: number | null;
    priority: number;
    voltage_coated_warn_v: number | null;
    voltage_mv: number | null;
    current_ma: number | null;
  };
}

export interface TrackIr {
  layer: CopperLayerName;
  a: PtNm;
  b: PtNm;
  width_nm: number;
  net: string;
  origin: string;
  locked: boolean;
}

export interface ViaIr {
  pos: PtNm;
  drill_nm: number;
  outer_dia_nm: number;
  net: string;
  origin: string;
  tented_top: boolean;
  tented_bottom: boolean;
  locked: boolean;
  start_layer: CopperLayerName;
  end_layer: CopperLayerName;
  kind: "through" | "blind" | "buried" | "micro";
  filled_capped: boolean;
}

export interface PourIr {
  net: string;
  layer: CopperLayerName;
  clearance_nm: number;
  shapes: Array<{ outer: PtNm[]; holes: PtNm[][] }>;
  spokes: Array<{ layer: CopperLayerName; a: PtNm; b: PtNm; width_nm: number; net: string }>;
}

export interface BoardIrV1 {
  ir_version: 1;
  outline: OutlineIr | null;
  rules: DesignRulesIr;
  panel: PanelIr | null;
  components: ComponentIr[];
  nets: NetIr[];
  diff_pairs: Array<{
    net_p: string;
    net_n: string;
    max_skew_nm: number;
    gap_nm: number | null;
    impedance_ohm: number | null;
  }>;
  plane_intents: Array<{
    net: string;
    layer: CopperLayerName;
    clearance_nm: number;
    thermal: boolean;
    spoke_width_nm: number;
    bounds: RectNm | null;
  }>;
  tracks: TrackIr[];
  vias: ViaIr[];
  all_vias: ViaIr[];
  pours: PourIr[];
  teardrops: Array<{ layer: CopperLayerName; net: string; poly: PtNm[] }>;
  keepouts: Array<{
    label: string;
    shape:
      | { kind: "rect"; rect: RectNm }
      | { kind: "circle"; center: PtNm; radius_nm: number };
    layers: string;
    layer_mask: number;
    block_copper: boolean;
    block_vias: boolean;
    block_components: boolean;
  }>;
  labels: Array<{
    text: string;
    pos: PtNm;
    layer: CopperLayerName;
    size_nm: number;
    stroke_nm: number;
    rot_mdeg: number;
    auto_refdes: string | null;
  }>;
}

export interface ComponentSpecPad {
  id: string;
  pos: PtNm;
  size: PtNm;
  rot_mdeg?: number;
  shape?: "rect" | "rounded_rect" | "circle" | "obround";
  radius_nm?: number;
  hole_type?: "none" | "pth" | "npth";
  drill_nm?: number;
  slot_nm?: PtNm | null;
  mask_expansion_nm?: number | null;
  paste_apertures?: RectNm[];
  pin_type?: "passive" | "in" | "out" | "bidir" | "pwr_in" | "pwr_out" | "nc";
  thermal_relief?: boolean;
  fine_pitch?: boolean;
}

export interface ComponentSpec {
  refdes?: string;
  footprint_name: string;
  value?: string;
  lcsc?: string | null;
  mpn?: string | null;
  voltage_rating_mv?: number | null;
  power_rating_mw?: number | null;
  sch_group?: string | null;
  mount_type?: "smd" | "tht" | "mech";
  side?: "top" | "bottom";
  pos?: PtNm;
  rot_mdeg?: number;
  locked?: boolean;
  dnp?: boolean;
  allow_edge_overhang?: boolean;
  edge_datum_local?: PtNm;
  cpl_rot_offset_mdeg?: number;
  cpl_xy_offset_nm?: PtNm;
  height_nm?: number | null;
  model3d?: Model3dRefIr | null;
  body?: RectNm;
  courtyard?: RectNm;
  courtyard_extra?: RectNm[];
  pads: ComponentSpecPad[];
  pin_aliases?: Record<string, string | string[]>;
  nc_pads?: string[];
  silk?: SilkPrimitiveIr[];
  thermal_vias?: LocalThermalViaIr[];
}

export interface PluginViolation {
  severity: "error" | "warning";
  code: string;
  message: string;
  layer?: CopperLayerName | null;
  pos?: PtNm | null;
  hint?: string | null;
  refdes?: string | null;
  pad_id?: string | null;
  net?: string | null;
}

export interface PluginExportFile {
  rel_path: string;
  content_b64?: string;
  content?: string;
  encoding?: "utf8" | "base64";
}

export interface PluginTransformResult {
  trc_delta: string;
  notes?: string[];
}
