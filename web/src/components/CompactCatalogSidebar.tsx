import { useMemo } from 'react';
import {
  AlertTriangle,
  ChevronLeft,
  ChevronRight,
  History,
  MapPin,
  Package,
  Search,
  TableProperties,
  X,
} from 'lucide-react';
import type {
  CatalogItem,
  DayComparison,
  InventoryFlightResult,
  LocationResult,
} from '../types';
import {
  STATUS_META,
  filterCatalog,
  findMatchingLocations,
  formatSignedInt,
  normalizeQuery,
} from '../utils/inventory';

export type CatalogTab = 'catalog' | 'review' | 'locations';

interface CompactCatalogSidebarProps {
  data: InventoryFlightResult;
  comparison: DayComparison;
  activeTab: CatalogTab;
  onTabChange: (tab: CatalogTab) => void;
  collapsed: boolean;
  onToggleCollapse: () => void;
  search: string;
  onSearchChange: (val: string) => void;
  selectedSku: string | null;
  onSelectSku: (sku: string | null, focusCamera?: boolean) => void;
  selectedLocationIndex: string | null;
  onSelectLocation: (index: string, focusCamera: boolean) => void;
  historyOpen: boolean;
  onToggleHistory: () => void;
}

export function CompactCatalogSidebar({
  data,
  comparison,
  activeTab,
  onTabChange,
  collapsed,
  onToggleCollapse,
  search,
  onSearchChange,
  selectedSku,
  onSelectSku,
  selectedLocationIndex,
  onSelectLocation,
  historyOpen,
  onToggleHistory,
}: CompactCatalogSidebarProps) {
  const { catalog, locations } = data;

  const filteredCatalog = useMemo(
    () => filterCatalog(catalog, search),
    [catalog, search],
  );

  const matchedLocations = useMemo(
    () => findMatchingLocations(locations, search),
    [locations, search],
  );

  const reviewLocations = useMemo(
    () => locations.filter((l) => l.needs_review),
    [locations],
  );

  const filteredAllLocations = useMemo(() => {
    const q = normalizeQuery(search);
    if (!q) return locations;
    return locations.filter((loc) => {
      if (findMatchingLocations([loc], q).length > 0) return true;
      if (loc.sku && normalizeQuery(loc.sku).includes(q)) return true;
      if (loc.product_name && normalizeQuery(loc.product_name).includes(q)) return true;
      return false;
    });
  }, [locations, search]);

  const selectedCatalogItem: CatalogItem | null = selectedSku
    ? catalog.find((c) => c.sku === selectedSku) ?? null
    : null;

  if (collapsed) {
    return (
      <aside className="catalog-sidebar collapsed" aria-label="Свёрнутая таблица позиций">
        <button
          type="button"
          className="catalog-expand-rail"
          onClick={onToggleCollapse}
          aria-expanded={false}
          aria-label="Развернуть таблицу"
          title="Развернуть таблицу"
        >
          <ChevronRight size={14} />
          <TableProperties size={14} className="rail-table-ico" />
          <span className="rail-vertical-label">Таблица</span>
        </button>
      </aside>
    );
  }

  return (
    <aside className="catalog-sidebar" aria-label="Компактная таблица товаров и мест">
      <div className="catalog-sidebar-head">
        <div className="catalog-sidebar-title">
          <TableProperties size={13} />
          <span>Таблица позиций</span>
        </div>
        <div className="catalog-head-actions">
          <button
            type="button"
            className={`catalog-icon-btn ${historyOpen ? 'active' : ''}`}
            onClick={onToggleHistory}
            title="История перемещений и кадр дрона"
            aria-label="История перемещений и кадр дрона"
          >
            <History size={13} />
          </button>
          <button
            type="button"
            className="catalog-icon-btn"
            onClick={onToggleCollapse}
            aria-expanded={true}
            aria-label="Свернуть таблицу"
            title="Свернуть таблицу"
          >
            <ChevronLeft size={14} />
          </button>
        </div>
      </div>

      <div className="cs-search-wrap">
        <Search size={13} className="cs-search-icon" />
        <input
          type="text"
          className="cs-search-input"
          value={search}
          onChange={(e) => onSearchChange(e.target.value)}
          placeholder="Товар, SKU или индекс (С2–Я3–07)…"
          aria-label="Поиск товара, SKU или индекса места"
        />
        {search && (
          <button
            type="button"
            className="cs-search-clear"
            onClick={() => onSearchChange('')}
            aria-label="Очистить поиск"
          >
            <X size={12} />
          </button>
        )}
      </div>

      {search.trim().length >= 2 && matchedLocations.length > 0 && activeTab === 'catalog' && (
        <div className="cs-quick-locs">
          <div className="cs-quick-locs-head">
            <MapPin size={11} />
            <span>Найденные места ({matchedLocations.length})</span>
          </div>
          <div className="cs-quick-locs-list">
            {matchedLocations.slice(0, 6).map((loc) => {
              const meta = STATUS_META[loc.status];
              return (
                <button
                  key={loc.index}
                  type="button"
                  className={`cs-quick-loc-btn ${
                    selectedLocationIndex === loc.index ? 'active' : ''
                  }`}
                  onClick={() => onSelectLocation(loc.index, true)}
                >
                  <span className="mono">{loc.index}</span>
                  <span className={`mini-status-pill tone-${meta.tone}`}>
                    {loc.sku ?? meta.shortLabel}
                  </span>
                </button>
              );
            })}
          </div>
        </div>
      )}

      <div className="cs-tabs" role="tablist">
        <button
          type="button"
          role="tab"
          aria-selected={activeTab === 'catalog'}
          className={`cs-tab-btn ${activeTab === 'catalog' ? 'active' : ''}`}
          onClick={() => onTabChange('catalog')}
        >
          <Package size={11} />
          Товары ({catalog.length})
        </button>
        <button
          type="button"
          role="tab"
          aria-selected={activeTab === 'review'}
          className={`cs-tab-btn ${activeTab === 'review' ? 'active' : ''} ${
            reviewLocations.length > 0 ? 'has-warn' : ''
          }`}
          onClick={() => onTabChange('review')}
        >
          <AlertTriangle size={11} />
          Проверки ({reviewLocations.length})
        </button>
        <button
          type="button"
          role="tab"
          aria-selected={activeTab === 'locations'}
          className={`cs-tab-btn ${activeTab === 'locations' ? 'active' : ''}`}
          onClick={() => onTabChange('locations')}
        >
          <MapPin size={11} />
          Места ({locations.length})
        </button>
      </div>

      {activeTab === 'catalog' && (
        <>
          {selectedCatalogItem && (
            <div className="cs-selected-banner">
              <div className="cs-selected-head">
                <div className="cs-selected-title">
                  <span className="mono cs-selected-sku">{selectedCatalogItem.sku}</span>
                  <strong>{selectedCatalogItem.name}</strong>
                </div>
                <button
                  type="button"
                  className="cs-ghost-clear"
                  onClick={() => onSelectSku(null)}
                  title="Сбросить выделение"
                  aria-label="Сбросить выделение"
                >
                  <X size={12} />
                </button>
              </div>
              {selectedCatalogItem.confirmed_boxes === 0 ? (
                <div className="cs-zero-notice">По итогам полёта не найдено</div>
              ) : (
                <div className="cs-loc-chips">
                  {selectedCatalogItem.locations.map((idx) => (
                    <button
                      key={idx}
                      type="button"
                      className={`cs-loc-chip ${selectedLocationIndex === idx ? 'active' : ''}`}
                      onClick={() => onSelectLocation(idx, true)}
                    >
                      <MapPin size={10} />
                      <span className="mono">{idx}</span>
                    </button>
                  ))}
                </div>
              )}
            </div>
          )}

          <div className="cs-table-scroll">
            <table className="cs-sku-table">
              <thead>
                <tr>
                  <th>Товар</th>
                  <th>SKU</th>
                  <th className="num">Шт.</th>
                </tr>
              </thead>
              <tbody>
                {filteredCatalog.map((item) => {
                  const isSelected = selectedSku === item.sku;
                  const isZero = item.confirmed_boxes === 0;
                  const delta = comparison.enabled ? comparison.skuDeltas[item.sku] ?? 0 : 0;
                  return (
                    <tr
                      key={item.sku}
                      className={`cs-sku-row ${isSelected ? 'selected' : ''} ${
                        isZero ? 'zero-row' : ''
                      }`}
                      onClick={() => onSelectSku(isSelected ? null : item.sku, false)}
                      onDoubleClick={() => onSelectSku(item.sku, true)}
                    >
                      <td className="cs-name-cell" title={item.name}>
                        {item.name}
                      </td>
                      <td className="mono cs-id-cell">{item.sku}</td>
                      <td className="num cs-qty-cell">
                        {comparison.enabled && delta !== 0 && (
                          <span className={`mono cs-delta ${delta > 0 ? 'pos' : 'neg'}`}>
                            {formatSignedInt(delta)}
                          </span>
                        )}
                        <span className={`mono cs-qty-pill ${isZero ? 'zero' : ''}`}>
                          {item.confirmed_boxes}
                        </span>
                      </td>
                    </tr>
                  );
                })}
                {filteredCatalog.length === 0 && (
                  <tr>
                    <td colSpan={3} className="cs-empty-cell">
                      Совпадений в каталоге не найдено
                    </td>
                  </tr>
                )}
              </tbody>
            </table>
          </div>
        </>
      )}

      {activeTab === 'review' && (
        <div className="cs-list-scroll">
          {reviewLocations.length === 0 ? (
            <div className="cs-panel-empty">
              Все {locations.length} мест подтверждены — расхождений нет.
            </div>
          ) : (
            reviewLocations.map((loc: LocationResult) => {
              const meta = STATUS_META[loc.status];
              return (
                <button
                  key={loc.index}
                  type="button"
                  className={`cs-review-item ${
                    selectedLocationIndex === loc.index ? 'active' : ''
                  }`}
                  onClick={() => onSelectLocation(loc.index, true)}
                >
                  <div className="cs-review-top">
                    <span className="mono cs-review-idx">{loc.index}</span>
                    <span className={`mini-status-pill tone-${meta.tone}`}>
                      {meta.shortLabel}
                    </span>
                  </div>
                  <div className="cs-review-desc">{loc.basis}</div>
                </button>
              );
            })
          )}
        </div>
      )}

      {activeTab === 'locations' && (
        <div className="cs-list-scroll">
          {filteredAllLocations.map((loc) => {
            const meta = STATUS_META[loc.status];
            const isGhost = comparison.enabled && comparison.ghostSlotIndices.has(loc.index);
            const isArrived = comparison.enabled && comparison.arrivedSlotIndices.has(loc.index);
            return (
              <button
                key={loc.index}
                type="button"
                className={`cs-loc-row ${
                  selectedLocationIndex === loc.index ? 'active' : ''
                }`}
                onClick={() => onSelectLocation(loc.index, true)}
              >
                <span className="mono cs-loc-idx">{loc.index}</span>
                <span className="cs-loc-sub">
                  {loc.sku ? `${loc.sku} · ${loc.product_name}` : meta.shortLabel}
                </span>
                {isArrived && <span className="plist-tag pos">+1</span>}
                {isGhost && <span className="plist-tag ghost">было</span>}
                <span className={`plist-dot tone-${meta.tone}`} />
              </button>
            );
          })}
          {filteredAllLocations.length === 0 && (
            <div className="cs-panel-empty">Ячейки не найдены</div>
          )}
        </div>
      )}
    </aside>
  );
}
