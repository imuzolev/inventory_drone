import { AlertTriangle, MapPin, Package, Search, X } from 'lucide-react';
import type { CatalogItem, LocationResult } from '../types';
import {
  STATUS_META,
  filterCatalog,
  findMatchingLocations,
} from '../utils/inventory';

export type SidebarTab = 'catalog' | 'review' | 'locations';

interface SidebarProps {
  catalog: CatalogItem[];
  locations: LocationResult[];
  activeTab: SidebarTab;
  onTabChange: (tab: SidebarTab) => void;
  search: string;
  onSearchChange: (val: string) => void;
  selectedSku: string | null;
  onSelectSku: (sku: string | null) => void;
  selectedLocationIndex: string | null;
  onSelectLocation: (index: string, focusCamera: boolean) => void;
}

export function Sidebar({
  catalog,
  locations,
  activeTab,
  onTabChange,
  search,
  onSearchChange,
  selectedSku,
  onSelectSku,
  selectedLocationIndex,
  onSelectLocation,
}: SidebarProps) {
  const filteredCatalog = filterCatalog(catalog, search);
  const matchedLocations = findMatchingLocations(locations, search);
  const reviewLocations = locations.filter((l) => l.needs_review);
  const filteredAllLocations = search.trim() ? matchedLocations : locations;

  const selectedCatalogItem = selectedSku
    ? catalog.find((c) => c.sku === selectedSku) ?? null
    : null;

  return (
    <aside className="sidebar" aria-label="Каталог и места хранения">
      <div className="sidebar-search-wrap">
        <Search size={15} className="search-icon" />
        <input
          type="text"
          className="sidebar-search"
          value={search}
          onChange={(e) => onSearchChange(e.target.value)}
          placeholder="Поиск товара, SKU или индекса (С2–Я3–07)…"
          aria-label="Поиск товара, SKU или индекса места"
        />
        {search && (
          <button
            type="button"
            className="search-clear"
            onClick={() => onSearchChange('')}
            aria-label="Очистить поиск"
          >
            <X size={14} />
          </button>
        )}
      </div>

      {/* Instant jump-to-location hits when user types a location index or QR */}
      {search.trim().length >= 2 && matchedLocations.length > 0 && activeTab === 'catalog' && (
        <div className="quick-locations">
          <div className="quick-locations-head">
            <MapPin size={13} />
            <span>Найденные места ({matchedLocations.length})</span>
          </div>
          <div className="quick-locations-list">
            {matchedLocations.slice(0, 6).map((loc) => {
              const meta = STATUS_META[loc.status];
              return (
                <button
                  key={loc.index}
                  type="button"
                  className={`quick-loc-btn ${
                    selectedLocationIndex === loc.index ? 'active' : ''
                  }`}
                  onClick={() => onSelectLocation(loc.index, true)}
                >
                  <span className="mono">{loc.index}</span>
                  <span className={`mini-badge tone-${meta.tone}`}>
                    {loc.sku ?? meta.shortLabel}
                  </span>
                </button>
              );
            })}
          </div>
        </div>
      )}

      <div className="sidebar-tabs" role="tablist">
        <button
          type="button"
          role="tab"
          aria-selected={activeTab === 'catalog'}
          className={`tab-btn ${activeTab === 'catalog' ? 'active' : ''}`}
          onClick={() => onTabChange('catalog')}
        >
          <Package size={13} />
          Товары ({catalog.length})
        </button>
        <button
          type="button"
          role="tab"
          aria-selected={activeTab === 'review'}
          className={`tab-btn ${activeTab === 'review' ? 'active' : ''}`}
          onClick={() => onTabChange('review')}
        >
          <AlertTriangle size={13} />
          Проверки ({reviewLocations.length})
        </button>
        <button
          type="button"
          role="tab"
          aria-selected={activeTab === 'locations'}
          className={`tab-btn ${activeTab === 'locations' ? 'active' : ''}`}
          onClick={() => onTabChange('locations')}
        >
          <MapPin size={13} />
          Места ({locations.length})
        </button>
      </div>

      {activeTab === 'catalog' && (
        <>
          {selectedCatalogItem && (
            <div className="selected-sku-banner">
              <div className="selected-sku-head">
                <div>
                  <span className="mono sku-code">{selectedCatalogItem.sku}</span>
                  <strong>{selectedCatalogItem.name}</strong>
                </div>
                <button
                  type="button"
                  className="ghost-clear"
                  onClick={() => onSelectSku(null)}
                  title="Сбросить выделение"
                >
                  <X size={14} />
                </button>
              </div>
              {selectedCatalogItem.confirmed_boxes === 0 ? (
                <div className="zero-stock-notice">По итогам полёта не найдено</div>
              ) : (
                <div className="sku-locations-chips">
                  {selectedCatalogItem.locations.map((idx) => (
                    <button
                      key={idx}
                      type="button"
                      className={`loc-chip ${selectedLocationIndex === idx ? 'active' : ''}`}
                      onClick={() => onSelectLocation(idx, true)}
                    >
                      <MapPin size={11} />
                      <span className="mono">{idx}</span>
                    </button>
                  ))}
                </div>
              )}
            </div>
          )}

          <div className="table-scroll">
            <table className="sku-table">
              <thead>
                <tr>
                  <th>Товар</th>
                  <th>SKU</th>
                  <th className="num">Коробок</th>
                </tr>
              </thead>
              <tbody>
                {filteredCatalog.map((item) => {
                  const isSelected = selectedSku === item.sku;
                  const isZero = item.confirmed_boxes === 0;
                  return (
                    <tr
                      key={item.sku}
                      className={`sku-row ${isSelected ? 'selected' : ''} ${
                        isZero ? 'zero-row' : ''
                      }`}
                      onClick={() => onSelectSku(isSelected ? null : item.sku)}
                    >
                      <td className="sku-name-cell">{item.name}</td>
                      <td className="mono sku-id-cell">{item.sku}</td>
                      <td className="num sku-qty-cell">
                        <span className={`qty-pill ${isZero ? 'zero' : ''}`}>
                          {item.confirmed_boxes}
                        </span>
                      </td>
                    </tr>
                  );
                })}
                {filteredCatalog.length === 0 && (
                  <tr>
                    <td colSpan={3} className="empty-table-cell">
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
        <div className="list-scroll">
          {reviewLocations.length === 0 ? (
            <div className="panel-empty">
              Все 96 мест подтверждены — расхождений и неосмотренных ячеек нет.
            </div>
          ) : (
            reviewLocations.map((loc) => {
              const meta = STATUS_META[loc.status];
              return (
                <button
                  key={loc.index}
                  type="button"
                  className={`loc-list-item ${
                    selectedLocationIndex === loc.index ? 'active' : ''
                  }`}
                  onClick={() => onSelectLocation(loc.index, true)}
                >
                  <div className="loc-list-top">
                    <span className="mono loc-list-idx">{loc.index}</span>
                    <span className={`status-badge tone-${meta.tone}`}>{meta.shortLabel}</span>
                  </div>
                  <div className="loc-list-desc">{loc.basis}</div>
                </button>
              );
            })
          )}
        </div>
      )}

      {activeTab === 'locations' && (
        <div className="list-scroll">
          {filteredAllLocations.map((loc) => {
            const meta = STATUS_META[loc.status];
            return (
              <button
                key={loc.index}
                type="button"
                className={`loc-row-compact ${
                  selectedLocationIndex === loc.index ? 'active' : ''
                }`}
                onClick={() => onSelectLocation(loc.index, true)}
              >
                <span className="mono">{loc.index}</span>
                <span className="loc-row-sub">
                  {loc.sku ? `${loc.sku} · ${loc.product_name}` : meta.label}
                </span>
                <span className={`status-dot tone-${meta.tone}`} />
              </button>
            );
          })}
        </div>
      )}
    </aside>
  );
}
