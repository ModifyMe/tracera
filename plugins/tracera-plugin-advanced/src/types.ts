/**
 * Canonical `board_ir_v1` TypeScript schema (1:1 with `crates/tracera-core/src/ir_json.rs`)
 * and JSON-RPC 2.0 plugin protocol types.
 *
 * All spatial coordinates are exact integer nanometers (nm); 1 mm = 1_000_000 nm.
 * All rotations are exact integer millidegrees (mdeg); 1 deg = 1_000 mdeg.
 */

export type PtNm = [number, number];
export type RectNm = [number, number, number, number];

export type LayerName =
  | "top"
  | "in1"
  | "in2"
  | "in3"
  | "in4"
  | "in5"
  | "in6"
  | "bottom";

export type ViaKindName = "through" | "blind" | "buried" | "micro";

export interface DielectricLayerIr {
  thickness_nm: number;
  er_x100: number;
  is_core: boolean;
}

export interface BoardOutlineIr {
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
  vscore_lines: [PtNm, PtNm][];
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
  pin_type: string;
  thermal_relief: boolean;
  fine_pitch: boolean;
  net: string | null;
}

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
  side: LayerName;
  pos: PtNm;
  rot_mdeg: number;
  locked: boolean;
  allow_edge_overhang: boolean;
  edge_datum_local: PtNm;
  cpl_rot_offset_mdeg: number;
  cpl_xy_offset_nm: PtNm;
  height_nm: number | null;
  courtyard: RectNm;
  body: RectNm;
  pads: PadIr[];
  pin_aliases: Record<string, string[]>;
  nc_pads: string[];
  silk: unknown[];
  thermal_vias: LocalThermalViaIr[];
}

export interface NetPadRefIr {
  refdes: string;
  pad_id: string;
}

export interface NetClassIr {
  width_nm: number | null;
  clearance_nm: number | null;
  via_drill_nm: number | null;
  via_od_nm: number | null;
  priority: number;
  voltage_coated_warn_v: number | null;
  voltage_mv: number | null;
  current_ma: number | null;
}

export interface NetIr {
  name: string;
  power_source: boolean;
  pads: NetPadRefIr[];
  class: NetClassIr;
}

export interface DiffPairIr {
  net_p: string;
  net_n: string;
  max_skew_nm: number;
}

export interface PlaneIntentIr {
  net: string;
  layer: LayerName;
  clearance_nm: number;
  thermal: boolean;
  spoke_width_nm: number;
  bounds: RectNm | null;
}

export interface TrackSegmentIr {
  layer: LayerName;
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
  start_layer: LayerName;
  end_layer: LayerName;
  kind: ViaKindName;
  filled_capped: boolean;
}

export interface KeepoutShapeRectIr {
  kind: "rect";
  rect: RectNm;
}

export interface KeepoutShapeCircleIr {
  kind: "circle";
  center: PtNm;
  radius_nm: number;
}

export interface KeepoutIr {
  label: string;
  shape: KeepoutShapeRectIr | KeepoutShapeCircleIr;
  layers: string;
  layer_mask: number;
  block_copper: boolean;
  block_vias: boolean;
  block_components: boolean;
}

export interface BoardIrV1 {
  ir_version: number;
  outline: BoardOutlineIr | null;
  rules: DesignRulesIr;
  panel?: unknown;
  components: ComponentIr[];
  nets: NetIr[];
  diff_pairs?: DiffPairIr[];
  plane_intents?: PlaneIntentIr[];
  tracks: TrackSegmentIr[];
  vias: ViaIr[];
  all_vias?: ViaIr[];
  pours?: unknown[];
  teardrops?: unknown[];
  keepouts?: KeepoutIr[];
  labels?: unknown[];
}

export interface TransformResult {
  trc_delta: string;
  notes: string[];
}

export interface ExportFileArtifact {
  rel_path: string;
  content_b64: string;
  mime?: string;
}

export interface ExportResult {
  files: ExportFileArtifact[];
}

export interface JsonRpcRequest {
  jsonrpc: "2.0";
  id?: string | number | null;
  method: string;
  params?: Record<string, unknown>;
}

export interface JsonRpcSuccessResponse {
  jsonrpc: "2.0";
  id: string | number | null;
  result: unknown;
}

export interface JsonRpcErrorObject {
  code: number;
  message: string;
  data?: unknown;
}

export interface JsonRpcErrorResponse {
  jsonrpc: "2.0";
  id: string | number | null;
  error: JsonRpcErrorObject;
}

export type JsonRpcResponse = JsonRpcSuccessResponse | JsonRpcErrorResponse;
