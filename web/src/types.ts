export type SlotStatus =
  | 'sku_confirmed'
  | 'empty_confirmed'
  | 'box_unidentified'
  | 'unconfirmed'
  | 'sku_conflict';

export interface RackSchema {
  rack_id: 'S1' | 'S2' | 'S3';
  rack_label: string;
  ue_name: string;
  double_sided: boolean;
  center_x_m: number;
  center_y_m: number;
  length_x_m: number;
  depth_y_m: number;
  height_z_m: number;
  faces: string[];
}

export interface WarehouseSchema {
  aisles_y_m: number[];
  aisle_width_m: number;
  half_aisle_m: number;
  bay_width_m: number;
  center_x_m: number;
  start_x_m: number;
  end_x_m: number;
  rack_depth_m: number;
  tier_heights_m: number[];
  beam_heights_m: number[];
  shelf_top_heights_m: number[];
  pallet_dims_m: [number, number, number];
  box_dims_m: [number, number, number];
  box_front_inset_m: number;
  home_pad_xy_m: [number, number];
  racks: RackSchema[];
}

export interface SlotCoords {
  x: number;
  front_y: number;
  center_y: number;
  scan_height: number;
  beam_z: number;
  shelf_top_z: number;
  box_bottom_z: number;
  box_center_z: number;
  box_front_y: number;
  box_center_y: number;
  sign: 1 | -1;
}

export interface SlotEvidence {
  cell_qr_reads: number;
  sku_reads: Record<string, number>;
  depth_valid_frames: number;
  depth_occluded_frames: number;
  depth_box_ratio: number;
  depth_empty_ratio: number;
  depth_median_delta_m: number | null;
  lidar_box_hits: number;
  lidar_deep_hits: number;
  camera: string | null;
  evidence_image: string | null;
}

export interface LocationResult {
  index: string;
  ascii_index: string;
  cell_qr: string;
  rack_id: 'S1' | 'S2' | 'S3';
  rack_label: string;
  rack_ue_name: string;
  face_id: string;
  aisle: number;
  tier: number;
  col: number;
  position: number;
  coords_m: SlotCoords;
  status: SlotStatus;
  status_label: string;
  sku: string | null;
  product_name: string | null;
  needs_review: boolean;
  conflict_skus: string[];
  basis: string;
  evidence: SlotEvidence;
}

export interface CatalogItem {
  sku: string;
  name: string;
  confirmed_boxes: number;
  locations: string[];
}

export interface FlightMeta {
  status: string;
  status_label: string;
  result: string;
  passed: boolean;
  flight_s: number;
  path_m: number;
  return_error_m: number;
  minimum_gap_m: number | null;
  contacts: number;
  aisles_completed: number;
  tiers_completed: number;
  overrides?: {
    remove_boxes: string[];
    hide_qr: string[];
    occlude_slots: string[];
  };
}

export interface FlightSummary {
  total_places: number;
  full_load_qr_capacity: number;
  confirmed_boxes: number;
  empty_confirmed: number;
  box_unidentified: number;
  unconfirmed: number;
  sku_conflict: number;
  needs_review: number;
  distinct_skus_found: number;
  catalog_skus_total: number;
  zero_stock_skus: number;
  sensor_eval?: Record<string, unknown>;
}

export interface InventoryFlightResult {
  schema_version: string;
  flight_id: string;
  scenario_label: string;
  date: string;
  timestamp_iso: string;
  stack: string;
  source_commit: string;
  flight: FlightMeta;
  warehouse: WarehouseSchema;
  summary: FlightSummary;
  catalog: CatalogItem[];
  locations: LocationResult[];
}

export interface FlightManifestEntry {
  id: string;
  label: string;
  path: string;
  baseDir: string;
}

export interface HistoryDayEntry {
  id: string;
  dateIso: string;
  dateRu: string;
  shortLabel: string;
  fullLabel: string;
  genitiveLabel: string;
  label: string;
  path: string;
  baseDir: string;
  isRealFlight: boolean;
  sourceRun: string | null;
  confirmedBoxes: number;
  totalPlaces: number;
  emptyConfirmed: number;
  needsReview: number;
  fillPct: number;
}

export interface LoadedDay {
  entry: HistoryDayEntry;
  data: InventoryFlightResult;
}

export type MovementType = 'move' | 'arrival' | 'shipment' | 'review';

export interface MovementRecord {
  id: string;
  sku: string | null;
  productName: string;
  type: MovementType;
  fromIndex: string | null;
  toIndex: string | null;
  dateIso: string;
  dateShort: string;
  compareDateShort: string;
  note: string;
}

export interface GhostSlotInfo {
  index: string;
  sku: string;
  productName: string;
  movedTo: string | null;
  reason: 'moved' | 'shipped' | 'review';
}

export interface DayComparison {
  enabled: boolean;
  currentBoxes: number;
  compareBoxes: number;
  deltaBoxes: number;
  currentFillPct: number;
  compareFillPct: number;
  deltaFillPp: number;
  movementsCount: number;
  addedBoxes: number;
  removedBoxes: number;
  skuDeltas: Record<string, number>;
  ghostSlotIndices: Set<string>;
  ghostSlotInfo: Record<string, GhostSlotInfo>;
  arrivedSlotIndices: Set<string>;
  movedToMap: Record<string, string>;
  movements: MovementRecord[];
}

export type NavSection =
  | 'warehouse'
  | 'boxes'
  | 'stock'
  | 'slices'
  | 'reports'
  | 'settings';

export type MainViewMode = 'map' | 'table';

export type RackFilterId = 'ALL' | 'S1' | 'S2' | 'S3';
