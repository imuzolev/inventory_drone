import { describe, expect, it } from 'vitest';
import type { CatalogItem, LocationResult } from '../types';
import {
  filterCatalog,
  findMatchingLocations,
  formatDuration,
  formatMm,
  normalizeQuery,
} from './inventory';

const SAMPLE_CATALOG: CatalogItem[] = [
  {
    sku: 'SKU-001',
    name: 'Защитные очки',
    confirmed_boxes: 3,
    locations: ['С1–Я2–04', 'С2–Я1–02', 'С2–Я3–07'],
  },
  {
    sku: 'SKU-019',
    name: 'Налобный фонарь',
    confirmed_boxes: 0,
    locations: [],
  },
];

const SAMPLE_LOCATIONS: LocationResult[] = [
  {
    index: 'С2–Я3–07',
    ascii_index: 'S2-T3-07',
    cell_qr: 'C2R13',
    rack_id: 'S2',
    rack_label: 'С2',
    rack_ue_name: 'B',
    face_id: '2R',
    aisle: 2,
    tier: 3,
    col: 1,
    position: 7,
    coords_m: {
      x: -4.225,
      front_y: -15.05,
      center_y: -14.53,
      scan_height: 3.45,
      beam_z: 3.18,
      shelf_top_z: 3.285,
      box_bottom_z: 3.43,
      box_center_z: 3.77,
      box_front_y: -14.97,
      box_center_y: -14.63,
      sign: 1,
    },
    status: 'sku_confirmed',
    status_label: 'Товар подтверждён',
    sku: 'SKU-001',
    product_name: 'Защитные очки',
    needs_review: false,
    conflict_skus: [],
    basis: 'ok',
    evidence: {
      cell_qr_reads: 4,
      sku_reads: { 'SKU-001': 3 },
      depth_valid_frames: 5,
      depth_occluded_frames: 0,
      depth_box_ratio: 1,
      depth_empty_ratio: 0,
      depth_median_delta_m: 0.08,
      lidar_box_hits: 24,
      lidar_deep_hits: 0,
      camera: 'cam_right',
      evidence_image: null,
    },
  },
];

describe('inventory search helpers', () => {
  it('normalizes dashes and case', () => {
    expect(normalizeQuery('  С2–Я3—07  ')).toBe('с2-я3-07');
  });

  it('finds locations by Cyrillic index, hyphenated index, ASCII index, or cell QR', () => {
    expect(findMatchingLocations(SAMPLE_LOCATIONS, 'С2–Я3–07')).toHaveLength(1);
    expect(findMatchingLocations(SAMPLE_LOCATIONS, 'с2-я3-07')).toHaveLength(1);
    expect(findMatchingLocations(SAMPLE_LOCATIONS, 'S2-T3-07')).toHaveLength(1);
    expect(findMatchingLocations(SAMPLE_LOCATIONS, 'C2R13')).toHaveLength(1);
    expect(findMatchingLocations(SAMPLE_LOCATIONS, 'C9L99')).toHaveLength(0);
  });

  it('filters catalog by product name, SKU, or location index', () => {
    expect(filterCatalog(SAMPLE_CATALOG, 'очки').map((x) => x.sku)).toEqual(['SKU-001']);
    expect(filterCatalog(SAMPLE_CATALOG, 'sku-019').map((x) => x.sku)).toEqual(['SKU-019']);
    expect(filterCatalog(SAMPLE_CATALOG, 'с2-я3-07').map((x) => x.sku)).toEqual(['SKU-001']);
    expect(filterCatalog(SAMPLE_CATALOG, '')).toHaveLength(2);
  });

  it('formats durations and millimetres cleanly', () => {
    expect(formatMm(0.0049)).toBe('4.9 мм');
    expect(formatDuration(128.4)).toBe('2 мин 08 с');
  });
});
