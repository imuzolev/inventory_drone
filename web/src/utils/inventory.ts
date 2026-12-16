import type { CatalogItem, LocationResult, SlotStatus } from '../types';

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
