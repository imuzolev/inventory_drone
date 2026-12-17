import type {
  CatalogItem,
  DayComparison,
  GhostSlotInfo,
  InventoryFlightResult,
  LoadedDay,
  LocationResult,
  MovementRecord,
  SlotStatus,
} from '../types';

/** Normalize user query for flexible matching across Cyrillic/Latin, dashes, and spaces. */
export function normalizeQuery(raw: string): string {
  return raw
    .trim()
    .toLowerCase()
    .replace(/[—–−-]/g, '-')
    .replace(/\s+/g, ' ');
}

/** Check whether a query looks like a location index or cell QR (e.g. С2-Я3-07, C2R13, S2-T3-07). */
export function findMatchingLocations(
  locations: LocationResult[],
  rawQuery: string,
): LocationResult[] {
  const q = normalizeQuery(rawQuery);
  if (!q) return [];
  const compact = q.replace(/[\s-]/g, '');
  return locations.filter((loc) => {
    const idx = normalizeQuery(loc.index);
    const idxCompact = idx.replace(/[\s-]/g, '');
    const ascii = normalizeQuery(loc.ascii_index);
    const asciiCompact = ascii.replace(/[\s-]/g, '');
    const qr = loc.cell_qr.toLowerCase();
    return (
      idx.includes(q) ||
      idxCompact.includes(compact) ||
      ascii.includes(q) ||
      asciiCompact.includes(compact) ||
      qr.includes(compact)
    );
  });
}

/** Filter the 20-SKU catalog by product name, SKU code, or any of its location indices. */
export function filterCatalog(
  catalog: CatalogItem[],
  rawQuery: string,
): CatalogItem[] {
  const q = normalizeQuery(rawQuery);
  if (!q) return catalog;
  return catalog.filter((item) => {
    if (normalizeQuery(item.name).includes(q)) return true;
    if (normalizeQuery(item.sku).includes(q)) return true;
    return item.locations.some((idx) => normalizeQuery(idx).includes(q));
  });
}

export const STATUS_META: Record<
  SlotStatus,
  { label: string; shortLabel: string; tone: 'confirmed' | 'empty' | 'warning' | 'danger' }
> = {
  sku_confirmed: {
    label: 'Товар подтверждён',
    shortLabel: 'Подтверждён',
    tone: 'confirmed',
  },
  empty_confirmed: {
    label: 'Пусто, подтверждено',
    shortLabel: 'Пусто',
    tone: 'empty',
  },
  box_unidentified: {
    label: 'Коробка есть, SKU не подтверждён',
    shortLabel: 'Нет SKU',
    tone: 'warning',
  },
  unconfirmed: {
    label: 'Состояние места не подтверждено',
    shortLabel: 'Не осмотрено',
    tone: 'danger',
  },
  sku_conflict: {
    label: 'Конфликт SKU — требуется проверка',
    shortLabel: 'Конфликт',
    tone: 'danger',
  },
};

export function formatMeters(val: number | null | undefined, digits = 2): string {
  if (val === null || val === undefined || !Number.isFinite(val)) return '—';
  return `${val.toFixed(digits)} м`;
}

export function formatMm(valMeters: number | null | undefined): string {
  if (valMeters === null || valMeters === undefined || !Number.isFinite(valMeters)) return '—';
  return `${(valMeters * 1000).toFixed(1)} мм`;
}

export function formatDuration(seconds: number): string {
  if (!Number.isFinite(seconds) || seconds <= 0) return '—';
  const m = Math.floor(seconds / 60);
  const s = Math.round(seconds % 60);
  return m > 0 ? `${m} мин ${s.toString().padStart(2, '0')} с` : `${s} с`;
}

export function formatPercentRu(val: number, digits = 1): string {
  return `${val.toFixed(digits).replace('.', ',')}%`;
}

export function formatSignedPpRu(val: number, digits = 1): string {
  const abs = Math.abs(val).toFixed(digits).replace('.', ',');
  if (val > 0.001) return `+${abs} п.п.`;
  if (val < -0.001) return `−${abs} п.п.`;
  return '0,0 п.п.';
}

export function formatSignedInt(val: number): string {
  if (val > 0) return `+${val}`;
  if (val < 0) return `−${Math.abs(val)}`;
  return '0';
}

export function resolveEvidenceUrl(
  evidenceImage: string | null | undefined,
  baseDir: string,
): string | null {
  if (!evidenceImage) return null;
  if (evidenceImage.startsWith('/') || evidenceImage.startsWith('http')) {
    return evidenceImage;
  }
  if (!baseDir) return null;
  return `${baseDir.replace(/\/$/, '')}/${evidenceImage.replace(/^\//, '')}`;
}

/**
 * Compute exact mathematical diff between two warehouse snapshots (compare -> current).
 * Guarantees: addedBoxes - removedBoxes === currentBoxes - compareBoxes.
 */
export function computeDayComparison(
  current: InventoryFlightResult,
  compare: InventoryFlightResult | null,
  enabled: boolean,
  currentDateShort = current.date,
  compareDateShort = compare?.date ?? '',
  currentDateIso = current.timestamp_iso.slice(0, 10),
): DayComparison {
  const totalPlaces = Math.max(1, current.summary.total_places);
  const currentBoxes = current.summary.confirmed_boxes;
  const currentFillPct = (currentBoxes / totalPlaces) * 100;

  if (!enabled || !compare) {
    return {
      enabled: false,
      currentBoxes,
      compareBoxes: currentBoxes,
      deltaBoxes: 0,
      currentFillPct,
      compareFillPct: currentFillPct,
      deltaFillPp: 0,
      movementsCount: 0,
      addedBoxes: 0,
      removedBoxes: 0,
      skuDeltas: {},
      ghostSlotIndices: new Set<string>(),
      ghostSlotInfo: {},
      arrivedSlotIndices: new Set<string>(),
      movedToMap: {},
      movements: [],
    };
  }

  const compareBoxes = compare.summary.confirmed_boxes;
  const compareFillPct = (compareBoxes / Math.max(1, compare.summary.total_places)) * 100;
  const deltaBoxes = currentBoxes - compareBoxes;
  const deltaFillPp = Number((currentFillPct - compareFillPct).toFixed(1));

  const skuNames = new Map<string, string>();
  for (const item of current.catalog) {
    skuNames.set(item.sku, item.name);
  }
  for (const item of compare.catalog) {
    if (!skuNames.has(item.sku)) skuNames.set(item.sku, item.name);
  }

  const skuDeltas: Record<string, number> = {};
  const cmpCountBySku = new Map<string, number>();
  for (const item of compare.catalog) {
    cmpCountBySku.set(item.sku, item.confirmed_boxes);
  }
  for (const item of current.catalog) {
    skuDeltas[item.sku] = item.confirmed_boxes - (cmpCountBySku.get(item.sku) ?? 0);
  }

  const cmpByIdx = new Map<string, LocationResult>();
  for (const loc of compare.locations) {
    cmpByIdx.set(loc.index, loc);
  }

  const departedBySku = new Map<string, LocationResult[]>();
  const arrivedBySku = new Map<string, LocationResult[]>();

  for (const currLoc of current.locations) {
    const prevLoc = cmpByIdx.get(currLoc.index);
    const prevSku = prevLoc && prevLoc.status === 'sku_confirmed' ? prevLoc.sku : null;
    const currSku = currLoc.status === 'sku_confirmed' ? currLoc.sku : null;
    if (prevSku === currSku) continue;
    if (prevSku && prevLoc) {
      const list = departedBySku.get(prevSku) ?? [];
      list.push(prevLoc);
      departedBySku.set(prevSku, list);
    }
    if (currSku) {
      const list = arrivedBySku.get(currSku) ?? [];
      list.push(currLoc);
      arrivedBySku.set(currSku, list);
    }
  }

  const allSkus = new Set<string>([...departedBySku.keys(), ...arrivedBySku.keys()]);
  let movementsCount = 0;
  let addedBoxes = 0;
  let removedBoxes = 0;

  const ghostSlotIndices = new Set<string>();
  const ghostSlotInfo: Record<string, GhostSlotInfo> = {};
  const arrivedSlotIndices = new Set<string>();
  const movedToMap: Record<string, string> = {};
  const movements: MovementRecord[] = [];
  const currByIdx = new Map(current.locations.map((l) => [l.index, l]));

  for (const sku of [...allSkus].sort()) {
    const dep = departedBySku.get(sku) ?? [];
    const arr = arrivedBySku.get(sku) ?? [];
    const productName = skuNames.get(sku) ?? sku;
    const pairs = Math.min(dep.length, arr.length);

    movementsCount += pairs;
    if (arr.length > dep.length) {
      addedBoxes += arr.length - dep.length;
    } else if (dep.length > arr.length) {
      removedBoxes += dep.length - arr.length;
    }

    for (let i = 0; i < pairs; i += 1) {
      const src = dep[i];
      const dst = arr[i];
      const currAtSrc = currByIdx.get(src.index);
      movedToMap[dst.index] = src.index;
      arrivedSlotIndices.add(dst.index);

      if (!currAtSrc || currAtSrc.status === 'empty_confirmed' || currAtSrc.status === 'unconfirmed') {
        ghostSlotIndices.add(src.index);
        ghostSlotInfo[src.index] = {
          index: src.index,
          sku,
          productName,
          movedTo: dst.index,
          reason: 'moved',
        };
      }

      movements.push({
        id: `mv_${currentDateIso}_${sku}_${src.index}_${dst.index}`,
        sku,
        productName,
        type: 'move',
        fromIndex: src.index,
        toIndex: dst.index,
        dateIso: currentDateIso,
        dateShort: currentDateShort,
        compareDateShort,
        note: `Перемещение из ${src.index} в ${dst.index}`,
      });
    }

    for (let i = pairs; i < arr.length; i += 1) {
      const dst = arr[i];
      arrivedSlotIndices.add(dst.index);
      movements.push({
        id: `in_${currentDateIso}_${sku}_${dst.index}`,
        sku,
        productName,
        type: 'arrival',
        fromIndex: null,
        toIndex: dst.index,
        dateIso: currentDateIso,
        dateShort: currentDateShort,
        compareDateShort,
        note: `Приход на место ${dst.index}`,
      });
    }

    for (let i = pairs; i < dep.length; i += 1) {
      const src = dep[i];
      const currAtSrc = currByIdx.get(src.index);
      const isReview = Boolean(currAtSrc && currAtSrc.needs_review);
      if (!currAtSrc || currAtSrc.status === 'empty_confirmed' || currAtSrc.status === 'unconfirmed') {
        ghostSlotIndices.add(src.index);
        ghostSlotInfo[src.index] = {
          index: src.index,
          sku,
          productName,
          movedTo: null,
          reason: isReview ? 'review' : 'shipped',
        };
      }
      movements.push({
        id: `out_${currentDateIso}_${sku}_${src.index}`,
        sku,
        productName,
        type: isReview ? 'review' : 'shipment',
        fromIndex: src.index,
        toIndex: null,
        dateIso: currentDateIso,
        dateShort: currentDateShort,
        compareDateShort,
        note: isReview
          ? `Перешло в проверку (${currAtSrc?.status_label ?? 'требует осмотра'})`
          : `Отгрузка с места ${src.index}`,
      });
    }
  }

  return {
    enabled: true,
    currentBoxes,
    compareBoxes,
    deltaBoxes,
    currentFillPct,
    compareFillPct,
    deltaFillPp,
    movementsCount,
    addedBoxes,
    removedBoxes,
    skuDeltas,
    ghostSlotIndices,
    ghostSlotInfo,
    arrivedSlotIndices,
    movedToMap,
    movements,
  };
}

/**
 * Build chronological 7-day movement & stock event log for a specific SKU or slot.
 * Returned newest-first.
 */
export function buildItemHistory(
  days: LoadedDay[],
  sku: string | null,
  slotIndex: string | null,
): MovementRecord[] {
  const records: MovementRecord[] = [];
  for (let i = 1; i < days.length; i += 1) {
    const prev = days[i - 1];
    const curr = days[i];
    const diff = computeDayComparison(
      curr.data,
      prev.data,
      true,
      curr.entry.shortLabel,
      prev.entry.shortLabel,
      curr.entry.dateIso,
    );
    for (const mv of diff.movements) {
      const matchesSku = sku ? mv.sku === sku : false;
      const matchesSlot = slotIndex
        ? mv.fromIndex === slotIndex || mv.toIndex === slotIndex
        : false;
      if ((!sku && !slotIndex) || matchesSku || matchesSlot) {
        records.push(mv);
      }
    }
  }
  return records.reverse();
}
