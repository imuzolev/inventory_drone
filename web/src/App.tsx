import { useCallback, useEffect, useMemo, useState } from 'react';
import { BottomMetricsBar } from './components/BottomMetricsBar';
import {
  CompactCatalogSidebar,
  type CatalogTab,
} from './components/CompactCatalogSidebar';
import { HistoryPhotoDrawer } from './components/HistoryPhotoDrawer';
import { LeftNav } from './components/LeftNav';
import { ReportsView, SettingsView } from './components/ReportsAndSettingsViews';
import { TimelineBar } from './components/TimelineBar';
import { TopBar } from './components/TopBar';
import { WarehouseScene3D, type FocusRequest } from './components/WarehouseScene3D';
import type {
  HistoryDayEntry,
  InventoryFlightResult,
  LoadedDay,
  NavSection,
  RackFilterId,
} from './types';
import { buildItemHistory, computeDayComparison } from './utils/inventory';

const DEFAULT_SPOTLIGHT_SLOT = 'С2–Я3–07';

function pickBestSlotForDay(
  data: InventoryFlightResult,
  preferredSlot: string | null,
  preferredSku: string | null,
): { slot: string | null; sku: string | null } {
  if (preferredSlot) {
    const exact = data.locations.find((l) => l.index === preferredSlot);
    if (exact && exact.status === 'sku_confirmed') {
      return { slot: exact.index, sku: exact.sku };
    }
  }
  if (preferredSku) {
    const item = data.catalog.find((c) => c.sku === preferredSku);
    if (item && item.locations.length > 0) {
      const preferredOnS2 = item.locations.find((idx) => idx.startsWith('С2–Я3'));
      return { slot: preferredOnS2 ?? item.locations[0], sku: item.sku };
    }
  }
  const fallback =
    data.locations.find((l) => l.index === DEFAULT_SPOTLIGHT_SLOT && l.status === 'sku_confirmed') ??
    data.locations.find((l) => l.rack_id === 'S2' && l.tier === 3 && l.status === 'sku_confirmed') ??
    data.locations.find((l) => l.status === 'sku_confirmed') ??
    data.locations[0] ??
    null;
  return { slot: fallback?.index ?? null, sku: fallback?.sku ?? null };
}

export function App() {
  const [loadedDays, setLoadedDays] = useState<LoadedDay[]>([]);
  const [activeDayIndex, setActiveDayIndex] = useState<number>(0);
  const [compareDayIndex, setCompareDayIndex] = useState<number>(0);
  const [compareEnabled, setCompareEnabled] = useState<boolean>(true);
  const [error, setError] = useState<string | null>(null);

  const [navSection, setNavSection] = useState<NavSection>('warehouse');
  const [navCollapsed, setNavCollapsed] = useState<boolean>(false);
  const [tableCollapsed, setTableCollapsed] = useState<boolean>(false);
  const [catalogTab, setCatalogTab] = useState<CatalogTab>('catalog');

  const [search, setSearch] = useState<string>('');
  const [selectedSku, setSelectedSku] = useState<string | null>('SKU-001');
  const [selectedLocationIndex, setSelectedLocationIndex] = useState<string | null>(
    DEFAULT_SPOTLIGHT_SLOT,
  );
  const [historyOpen, setHistoryOpen] = useState<boolean>(false);
  const [rackFilter, setRackFilter] = useState<RackFilterId>('ALL');
  const [tierFilter, setTierFilter] = useState<number | null>(null);
  const [focusRequest, setFocusRequest] = useState<FocusRequest | null>(null);

  useEffect(() => {
    let cancelled = false;
    const loadHistory = async () => {
      try {
        setError(null);
        const idxRes = await fetch('/flights/history/index.json');
        if (!idxRes.ok) {
          throw new Error(`Не найден индекс истории (/flights/history/index.json): HTTP ${idxRes.status}`);
        }
        const entries = (await idxRes.json()) as HistoryDayEntry[];
        if (entries.length === 0) {
          throw new Error('Список срезов истории пуст');
        }
        const docs = await Promise.all(
          entries.map(async (entry) => {
            const res = await fetch(entry.path);
            if (!res.ok) throw new Error(`HTTP ${res.status}: ${entry.path}`);
            const data = (await res.json()) as InventoryFlightResult;
            return { entry, data } satisfies LoadedDay;
          }),
        );
        if (cancelled) return;

        setLoadedDays(docs);
        const lastIdx = docs.length - 1;
        const prevIdx = Math.max(0, lastIdx - 1);
        setActiveDayIndex(lastIdx);
        setCompareDayIndex(prevIdx);
        setCompareEnabled(docs.length > 1);

        const initialPick = pickBestSlotForDay(docs[lastIdx].data, DEFAULT_SPOTLIGHT_SLOT, 'SKU-001');
        setSelectedLocationIndex(initialPick.slot);
        setSelectedSku(initialPick.sku);
      } catch (err) {
        if (!cancelled) {
          setError(err instanceof Error ? err.message : 'Ошибка загрузки истории склада');
        }
      }
    };
    void loadHistory();
    return () => {
      cancelled = true;
    };
  }, []);

  const dayEntries = useMemo(() => loadedDays.map((d) => d.entry), [loadedDays]);
  const activeDayObj = loadedDays[activeDayIndex] ?? null;
  const compareDayObj =
    compareEnabled && compareDayIndex !== activeDayIndex
      ? loadedDays[compareDayIndex] ?? null
      : null;

  const comparison = useMemo(() => {
    if (!activeDayObj) return null;
    return computeDayComparison(
      activeDayObj.data,
      compareDayObj?.data ?? null,
      Boolean(compareEnabled && compareDayObj),
      activeDayObj.entry.shortLabel,
      compareDayObj?.entry.shortLabel ?? '',
      activeDayObj.entry.dateIso,
    );
  }, [activeDayObj, compareDayObj, compareEnabled]);

  const handleSelectDay = useCallback(
    (nextIdx: number) => {
      if (loadedDays.length === 0) return;
      const clamped = Math.max(0, Math.min(loadedDays.length - 1, nextIdx));
      setActiveDayIndex(clamped);
      if (loadedDays.length > 1) {
        const autoCmp = clamped > 0 ? clamped - 1 : 1;
        setCompareDayIndex(autoCmp);
      }
      const nextData = loadedDays[clamped].data;
      const pick = pickBestSlotForDay(nextData, selectedLocationIndex, selectedSku);
      setSelectedLocationIndex(pick.slot);
      if (pick.sku) setSelectedSku(pick.sku);
    },
    [loadedDays, selectedLocationIndex, selectedSku],
  );

  const handleStepDay = useCallback(
    (delta: -1 | 1) => {
      handleSelectDay(activeDayIndex + delta);
    },
    [activeDayIndex, handleSelectDay],
  );

  const handleSelectCompareDay = useCallback(
    (idx: number) => {
      if (idx === activeDayIndex) return;
      setCompareDayIndex(idx);
      setCompareEnabled(true);
    },
    [activeDayIndex],
  );

  const handleSelectNavSection = useCallback((section: NavSection) => {
    setNavSection(section);
    if (section === 'slices') {
      setCompareEnabled(true);
    } else if (section === 'boxes') {
      setCatalogTab('locations');
      setTableCollapsed(false);
    } else if (section === 'stock') {
      setCatalogTab('catalog');
      setTableCollapsed(false);
    }
  }, []);

  const handleSelectLocation = useCallback(
    (index: string, focusCamera: boolean) => {
      setSelectedLocationIndex(index);
      if (activeDayObj) {
        const loc = activeDayObj.data.locations.find((l) => l.index === index);
        setSelectedSku(loc?.sku ?? null);
      }
      if (focusCamera) {
        setFocusRequest({ index, nonce: Date.now() });
      }
    },
    [activeDayObj],
  );

  const handleSelectSku = useCallback(
    (sku: string | null, focusCamera = false) => {
      setSelectedSku(sku);
      if (!sku) {
        setSelectedLocationIndex(null);
        return;
      }
      if (!activeDayObj) return;
      const item = activeDayObj.data.catalog.find((c) => c.sku === sku);
      if (item && item.locations.length > 0) {
        const preferred =
          item.locations.find((idx) => idx.startsWith('С2–Я3')) ?? item.locations[0];
        setSelectedLocationIndex(preferred);
        if (focusCamera) {
          setFocusRequest({ index: preferred, nonce: Date.now() });
        }
      } else {
        setSelectedLocationIndex(null);
      }
    },
    [activeDayObj],
  );

  const handleJumpToLocationFromView = useCallback(
    (index: string) => {
      setNavSection('warehouse');
      handleSelectLocation(index, true);
    },
    [handleSelectLocation],
  );

  const handleUploadJson = useCallback(
    async (file: File) => {
      try {
        const text = await file.text();
        const parsed = JSON.parse(text) as InventoryFlightResult;
        if (!parsed.catalog || !parsed.locations || !parsed.warehouse) {
          throw new Error('Файл не соответствует схеме отчёта инвентаризации');
        }
        const customEntry: HistoryDayEntry = {
          id: `custom_${Date.now()}`,
          dateIso: parsed.timestamp_iso.slice(0, 10) || '2026-12-18',
          dateRu: parsed.date || '18.12.2026',
          shortLabel: 'Загружен',
          fullLabel: `${parsed.date} (JSON)`,
          genitiveLabel: parsed.date,
          label: parsed.scenario_label || file.name,
          path: '',
          baseDir: '',
          isRealFlight: true,
          sourceRun: 'custom',
          confirmedBoxes: parsed.summary.confirmed_boxes,
          totalPlaces: parsed.summary.total_places,
          emptyConfirmed: parsed.summary.empty_confirmed,
          needsReview: parsed.summary.needs_review,
          fillPct: Number(
            ((parsed.summary.confirmed_boxes / Math.max(1, parsed.summary.total_places)) * 100).toFixed(1),
          ),
        };
        setLoadedDays((prev) => {
          const next = [...prev, { entry: customEntry, data: parsed }];
          setActiveDayIndex(next.length - 1);
          if (next.length > 1) setCompareDayIndex(next.length - 2);
          return next;
        });
        setNavSection('warehouse');
      } catch (err) {
        setError(err instanceof Error ? err.message : 'Не удалось прочитать JSON');
      }
    },
    [],
  );

  const selectedLocation = useMemo(() => {
    if (!activeDayObj || !selectedLocationIndex) return null;
    return activeDayObj.data.locations.find((l) => l.index === selectedLocationIndex) ?? null;
  }, [activeDayObj, selectedLocationIndex]);

  const activeSkuForHistory = selectedLocation?.sku ?? selectedSku;
  const activeProductName = useMemo(() => {
    if (!activeDayObj || !activeSkuForHistory) return null;
    return activeDayObj.data.catalog.find((c) => c.sku === activeSkuForHistory)?.name ?? null;
  }, [activeDayObj, activeSkuForHistory]);

  const historyRecords = useMemo(() => {
    if (loadedDays.length < 2) return [];
    const specific = buildItemHistory(
      loadedDays,
      activeSkuForHistory,
      selectedLocationIndex,
    );
    if (specific.length > 0) return specific;
    return buildItemHistory(loadedDays, null, null).slice(0, 18);
  }, [loadedDays, activeSkuForHistory, selectedLocationIndex]);

  if (error) {
    return (
      <div className="app-state-screen">
        <div className="state-box">
          <h2>Не удалось загрузить историю инвентаризации</h2>
          <p>{error}</p>
        </div>
      </div>
    );
  }

  if (!activeDayObj || !comparison) {
    return (
      <div className="app-state-screen">
        <div className="state-box">Загрузка 7-дневной истории склада…</div>
      </div>
    );
  }

  const showMapOrTable =
    navSection === 'warehouse' ||
    navSection === 'slices' ||
    navSection === 'boxes' ||
    navSection === 'stock';

  return (
    <div className="app-shell">
      <TopBar
        days={dayEntries}
        activeDayIndex={activeDayIndex}
        compareDayIndex={compareDayIndex}
        compareEnabled={compareEnabled}
        data={activeDayObj.data}
        onSelectDay={handleSelectDay}
        onStepDay={handleStepDay}
        onToggleCompare={() => setCompareEnabled((v) => !v)}
        onSelectCompareDay={handleSelectCompareDay}
      />

      <div className="app-middle">
        <LeftNav
          activeSection={navSection}
          compareEnabled={compareEnabled}
          needsReviewCount={activeDayObj.data.summary.needs_review}
          collapsed={navCollapsed}
          onToggleCollapse={() => setNavCollapsed((v) => !v)}
          onSelectSection={handleSelectNavSection}
        />

        <main className="main-stage">
          {showMapOrTable && (
            <div className="map-stage">
              <CompactCatalogSidebar
                data={activeDayObj.data}
                comparison={comparison}
                activeTab={catalogTab}
                onTabChange={setCatalogTab}
                collapsed={tableCollapsed}
                onToggleCollapse={() => setTableCollapsed((v) => !v)}
                search={search}
                onSearchChange={setSearch}
                selectedSku={selectedSku}
                onSelectSku={handleSelectSku}
                selectedLocationIndex={selectedLocationIndex}
                onSelectLocation={handleSelectLocation}
                historyOpen={historyOpen}
                onToggleHistory={() => setHistoryOpen((v) => !v)}
              />

              <div className="scene-pane">
                <WarehouseScene3D
                  data={activeDayObj.data}
                  comparison={comparison}
                  activeDay={activeDayObj.entry}
                  compareDay={compareDayObj?.entry ?? null}
                  selectedSku={selectedSku}
                  selectedLocationIndex={selectedLocationIndex}
                  rackFilter={rackFilter}
                  tierFilter={tierFilter}
                  onChangeRackFilter={setRackFilter}
                  onChangeTierFilter={setTierFilter}
                  drawerOpen={historyOpen}
                  focusRequest={focusRequest}
                  onSelectLocation={(idx) => handleSelectLocation(idx, false)}
                  onOpenHistory={() => setHistoryOpen(true)}
                />

                {historyOpen && (
                  <HistoryPhotoDrawer
                    location={selectedLocation}
                    sku={activeSkuForHistory}
                    productName={activeProductName}
                    activeDay={activeDayObj.entry}
                    days={dayEntries}
                    comparison={comparison}
                    records={historyRecords}
                    onClose={() => setHistoryOpen(false)}
                    onFocusCamera={(idx) => setFocusRequest({ index: idx, nonce: Date.now() })}
                    onJumpToDay={(dateIso) => {
                      const idx = dayEntries.findIndex((d) => d.dateIso === dateIso);
                      if (idx >= 0) handleSelectDay(idx);
                    }}
                    onSelectLocation={(idx) => handleSelectLocation(idx, true)}
                  />
                )}
              </div>
            </div>
          )}

          {navSection === 'reports' && (
            <ReportsView
              data={activeDayObj.data}
              activeDay={activeDayObj.entry}
              comparison={comparison}
              onJumpToLocation={handleJumpToLocationFromView}
            />
          )}

          {navSection === 'settings' && (
            <SettingsView
              rackFilter={rackFilter}
              tierFilter={tierFilter}
              onChangeRackFilter={setRackFilter}
              onChangeTierFilter={setTierFilter}
              onUploadJson={handleUploadJson}
              onBackToMap={() => setNavSection('warehouse')}
            />
          )}
        </main>
      </div>

      <BottomMetricsBar
        days={dayEntries}
        activeDayIndex={activeDayIndex}
        compareDayIndex={compareDayIndex}
        comparison={comparison}
        onSelectDay={handleSelectDay}
        onOpenMovements={() => {
          setNavSection('warehouse');
          setHistoryOpen(true);
        }}
      />

      <TimelineBar
        days={dayEntries}
        activeDayIndex={activeDayIndex}
        compareDayIndex={compareDayIndex}
        compareEnabled={compareEnabled}
        onSelectDay={handleSelectDay}
      />
    </div>
  );
}

export default App;
