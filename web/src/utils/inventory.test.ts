import { describe, expect, it } from 'vitest';
import type { CatalogItem, InventoryFlightResult, LocationResult } from '../types';
import {
  computeDayComparison,
  filterCatalog,
  findMatchingLocations,
  formatDuration,
  formatMm,
  formatPercentRu,
  formatSignedPpRu,
  normalizeQuery,
  resolveEvidenceUrl,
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

function makeSlot(
  index: string,
  cellQr: string,
  status: LocationResult['status'],
  sku: string | null,
  productName: string | null,
): LocationResult {
  return {
    index,
    ascii_index: index === 'С2–Я3–07' ? 'S2-T3-07' : cellQr,
    cell_qr: cellQr,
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
    status,
    status_label: status === 'sku_confirmed' ? 'Товар подтверждён' : 'Пусто, подтверждено',
    sku,
    product_name: productName,
    needs_review: status === 'box_unidentified' || status === 'unconfirmed',
    conflict_skus: [],
    basis: 'ok',
    evidence: {
      cell_qr_reads: 4,
      sku_reads: sku ? { [sku]: 3 } : {},
      depth_valid_frames: 5,
      depth_occluded_frames: 0,
      depth_box_ratio: status === 'sku_confirmed' ? 1 : 0,
      depth_empty_ratio: status === 'empty_confirmed' ? 1 : 0,
      depth_median_delta_m: 0.08,
      lidar_box_hits: status === 'sku_confirmed' ? 24 : 0,
      lidar_deep_hits: status === 'empty_confirmed' ? 18 : 0,
      camera: 'cam_right',
      evidence_image: null,
    },
  };
}

const SAMPLE_LOCATIONS: LocationResult[] = [
  makeSlot('С2–Я3–07', 'C2R13', 'sku_confirmed', 'SKU-001', 'Защитные очки'),
];

function makeFlight(
  date: string,
  locations: LocationResult[],
): InventoryFlightResult {
  const bySku = new Map<string, string[]>();
  for (const l of locations) {
    if (l.status === 'sku_confirmed' && l.sku) {
      const list = bySku.get(l.sku) ?? [];
      list.push(l.index);
      bySku.set(l.sku, list);
    }
  }
  const confirmed = locations.filter((l) => l.status === 'sku_confirmed').length;
  const empty = locations.filter((l) => l.status === 'empty_confirmed').length;
  return {
    schema_version: '1.0',
    flight_id: `f_${date}`,
    scenario_label: 'test',
    date,
    timestamp_iso: '2026-12-17T09:00:00',
    stack: 'UE5',
    source_commit: 'abc',
    flight: {
      status: 'completed',
      status_label: 'Облёт завершён',
      result: 'landed',
      passed: true,
      flight_s: 120,
      path_m: 90,
      return_error_m: 0.004,
      minimum_gap_m: 0.75,
      contacts: 0,
      aisles_completed: 2,
      tiers_completed: 8,
    },
    warehouse: {
      aisles_y_m: [-11.1, -16.8],
      aisle_width_m: 3.5,
      half_aisle_m: 1.75,
      bay_width_m: 1.23,
      center_x_m: -1.15,
      start_x_m: -4.225,
      end_x_m: 1.925,
      rack_depth_m: 1.04,
      tier_heights_m: [0.83, 2.14, 3.45, 4.76],
      beam_heights_m: [0.56, 1.87, 3.18, 4.49],
      shelf_top_heights_m: [0.665, 1.975, 3.285, 4.595],
      pallet_dims_m: [1.05, 1.0, 0.145],
      box_dims_m: [0.76, 0.68, 0.68],
      box_front_inset_m: 0.08,
      home_pad_xy_m: [-6.32, -7.95],
      racks: [],
    },
    summary: {
      total_places: locations.length,
      full_load_qr_capacity: locations.length * 2,
      confirmed_boxes: confirmed,
      empty_confirmed: empty,
      box_unidentified: 0,
      unconfirmed: 0,
      sku_conflict: 0,
      needs_review: 0,
      distinct_skus_found: bySku.size,
      catalog_skus_total: 2,
      zero_stock_skus: 2 - bySku.size,
    },
    catalog: [
      {
        sku: 'SKU-001',
        name: 'Защитные очки',
        confirmed_boxes: (bySku.get('SKU-001') ?? []).length,
        locations: bySku.get('SKU-001') ?? [],
      },
      {
        sku: 'SKU-002',
        name: 'Рабочие перчатки',
        confirmed_boxes: (bySku.get('SKU-002') ?? []).length,
        locations: bySku.get('SKU-002') ?? [],
      },
    ],
    locations,
  };
}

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

  it('formats durations, millimetres, and Russian percentages cleanly', () => {
    expect(formatMm(0.0049)).toBe('4.9 мм');
    expect(formatDuration(128.4)).toBe('2 мин 08 с');
    expect(formatPercentRu(84.375)).toBe('84,4%');
    expect(formatSignedPpRu(3.1)).toBe('+3,1 п.п.');
    expect(formatSignedPpRu(-2.5)).toBe('−2,5 п.п.');
  });

  it('resolves both relative and absolute evidence paths', () => {
    expect(resolveEvidenceUrl('evidence/C1L11.jpg', '/flights/acceptance_run')).toBe(
      '/flights/acceptance_run/evidence/C1L11.jpg',
    );
    expect(
      resolveEvidenceUrl('/flights/baseline_run/evidence/C1L11.jpg', '/flights/history'),
    ).toBe('/flights/baseline_run/evidence/C1L11.jpg');
    expect(resolveEvidenceUrl(null, '/flights/acceptance_run')).toBeNull();
  });

  it('computes day-to-day movements, arrivals, shipments, and 3D ghost slots accurately', () => {
    const prev = makeFlight('16.12.2026', [
      makeSlot('С2–Я3–01', 'C1L13', 'sku_confirmed', 'SKU-001', 'Защитные очки'), // will move to С2–Я3–04
      makeSlot('С2–Я3–04', 'C1L43', 'empty_confirmed', null, null),
      makeSlot('С2–Я3–07', 'C2R13', 'empty_confirmed', null, null), // will receive new SKU-001
      makeSlot('С2–Я1–04', 'C1L41', 'sku_confirmed', 'SKU-002', 'Рабочие перчатки'), // will ship out
    ]);
    const curr = makeFlight('17.12.2026', [
      makeSlot('С2–Я3–01', 'C1L13', 'empty_confirmed', null, null),
      makeSlot('С2–Я3–04', 'C1L43', 'sku_confirmed', 'SKU-001', 'Защитные очки'),
      makeSlot('С2–Я3–07', 'C2R13', 'sku_confirmed', 'SKU-001', 'Защитные очки'),
      makeSlot('С2–Я1–04', 'C1L41', 'empty_confirmed', null, null),
    ]);

    const diff = computeDayComparison(curr, prev, true, '17 дек', '16 дек', '2026-12-17');
    expect(diff.deltaBoxes).toBe(0);
    expect(diff.movementsCount).toBe(1);
    expect(diff.addedBoxes).toBe(1);
    expect(diff.removedBoxes).toBe(1);
    expect(diff.addedBoxes - diff.removedBoxes).toBe(diff.deltaBoxes);
    expect(diff.skuDeltas['SKU-001']).toBe(1);
    expect(diff.skuDeltas['SKU-002']).toBe(-1);
    expect(diff.ghostSlotIndices.has('С2–Я3–01')).toBe(true);
    expect(diff.ghostSlotIndices.has('С2–Я1–04')).toBe(true);
    expect(diff.ghostSlotInfo['С2–Я3–01'].movedTo).toBe('С2–Я3–04');
    expect(diff.ghostSlotInfo['С2–Я1–04'].reason).toBe('shipped');
  });
});
