import { useCallback, useEffect, useState } from 'react';
import { LocationCard } from './components/LocationCard';
import { Sidebar, type SidebarTab } from './components/Sidebar';
import { TopBar } from './components/TopBar';
import { WarehouseScene3D, type FocusRequest } from './components/WarehouseScene3D';
import type { FlightManifestEntry, InventoryFlightResult } from './types';

export function App() {
  const [flights, setFlights] = useState<FlightManifestEntry[]>([]);
  const [activeFlightId, setActiveFlightId] = useState<string>('');
  const [evidenceBaseUrl, setEvidenceBaseUrl] = useState<string>('');
  const [data, setData] = useState<InventoryFlightResult | null>(null);
  const [error, setError] = useState<string | null>(null);

  const [activeTab, setActiveTab] = useState<SidebarTab>('catalog');
  const [search, setSearch] = useState<string>('');
  const [selectedSku, setSelectedSku] = useState<string | null>(null);
  const [selectedLocationIndex, setSelectedLocationIndex] = useState<string | null>(null);
  const [focusRequest, setFocusRequest] = useState<FocusRequest | null>(null);

  const loadFlightEntry = useCallback(async (entry: FlightManifestEntry) => {
    try {
      setError(null);
      const res = await fetch(entry.path);
      if (!res.ok) throw new Error(`HTTP ${res.status}: ${entry.path}`);
      const json = (await res.json()) as InventoryFlightResult;
      setData(json);
      setActiveFlightId(entry.id);
      setEvidenceBaseUrl(entry.baseDir);
      setSelectedSku(null);
      setSelectedLocationIndex(null);
      setFocusRequest(null);
    } catch (err) {
      setError(err instanceof Error ? err.message : 'Ошибка загрузки отчёта облёта');
    }
  }, []);

  useEffect(() => {
    let cancelled = false;
    const init = async () => {
      try {
        const res = await fetch('/flights/manifest.json');
        if (!res.ok) throw new Error('Не найден manifest.json в /flights/');
        const list = (await res.json()) as FlightManifestEntry[];
        if (cancelled) return;
        setFlights(list);
        if (list.length > 0) {
          await loadFlightEntry(list[0]);
        } else {
          setError('Список сохранённых облётов пуст');
        }
      } catch (err) {
        if (!cancelled) {
          setError(err instanceof Error ? err.message : 'Ошибка инициализации');
        }
      }
    };
    void init();
    return () => {
      cancelled = true;
    };
  }, [loadFlightEntry]);

  const handleSelectFlight = (id: string) => {
    const entry = flights.find((f) => f.id === id);
    if (entry) void loadFlightEntry(entry);
  };

  const handleUploadJson = async (file: File) => {
    try {
      const text = await file.text();
      const parsed = JSON.parse(text) as InventoryFlightResult;
      if (!parsed.catalog || !parsed.locations || !parsed.warehouse) {
        throw new Error('Файл не соответствует схеме отчёта инвентаризации');
      }
      setError(null);
      setData(parsed);
      setActiveFlightId('custom');
      setEvidenceBaseUrl('');
      setSelectedSku(null);
      setSelectedLocationIndex(null);
    } catch (err) {
      setError(err instanceof Error ? err.message : 'Не удалось прочитать JSON');
    }
  };

  const handleSelectLocation = (index: string, focusCamera: boolean) => {
    setSelectedLocationIndex(index);
    if (focusCamera) {
      setFocusRequest({ index, nonce: Date.now() });
    }
  };

  const selectedLocation =
    data && selectedLocationIndex
      ? data.locations.find((l) => l.index === selectedLocationIndex) ?? null
      : null;

  if (error) {
    return (
      <div className="app-state-screen">
        <div className="state-box">
          <h2>Не удалось загрузить отчёт облёта</h2>
          <p>{error}</p>
        </div>
      </div>
    );
  }

  if (!data) {
    return (
      <div className="app-state-screen">
        <div className="state-box">Загрузка итогов облёта…</div>
      </div>
    );
  }

  return (
    <div className="app-shell">
      <TopBar
        data={data}
        flights={flights}
        activeFlightId={activeFlightId}
        onSelectFlight={handleSelectFlight}
        onUploadJson={handleUploadJson}
        onShowReviewTab={() => setActiveTab('review')}
      />

      <main className="workspace">
        <Sidebar
          catalog={data.catalog}
          locations={data.locations}
          activeTab={activeTab}
          onTabChange={setActiveTab}
          search={search}
          onSearchChange={setSearch}
          selectedSku={selectedSku}
          onSelectSku={(sku) => {
            setSelectedSku(sku);
            if (sku) {
              const item = data.catalog.find((c) => c.sku === sku);
              if (item && item.confirmed_boxes === 0) {
                setSelectedLocationIndex(null);
              }
            }
          }}
          selectedLocationIndex={selectedLocationIndex}
          onSelectLocation={handleSelectLocation}
        />

        <div className="stage-pane">
          <WarehouseScene3D
            data={data}
            selectedSku={selectedSku}
            selectedLocationIndex={selectedLocationIndex}
            focusRequest={focusRequest}
            onSelectLocation={(idx) => handleSelectLocation(idx, false)}
          />

          {selectedLocation && (
            <LocationCard
              location={selectedLocation}
              evidenceBaseUrl={evidenceBaseUrl}
              onClose={() => setSelectedLocationIndex(null)}
              onFocusCamera={(idx) => setFocusRequest({ index: idx, nonce: Date.now() })}
              onSelectSku={(sku) => {
                setSelectedSku(sku);
                setActiveTab('catalog');
              }}
            />
          )}
        </div>
      </main>
    </div>
  );
}

export default App;
