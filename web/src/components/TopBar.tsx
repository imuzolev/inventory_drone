import { AlertTriangle, CheckCircle2, FolderOpen, Package, SquareDashed } from 'lucide-react';
import type { FlightManifestEntry, InventoryFlightResult } from '../types';
import { formatDuration, formatMm } from '../utils/inventory';

interface TopBarProps {
  data: InventoryFlightResult;
  flights: FlightManifestEntry[];
  activeFlightId: string;
  onSelectFlight: (id: string) => void;
  onUploadJson: (file: File) => void;
  onShowReviewTab: () => void;
}

export function TopBar({
  data,
  flights,
  activeFlightId,
  onSelectFlight,
  onUploadJson,
  onShowReviewTab,
}: TopBarProps) {
  const { summary, flight } = data;

  return (
    <header className="topbar">
      <div className="topbar-brand">
        <div className="brand-mark" aria-hidden="true">
          <svg width="20" height="20" viewBox="0 0 24 24" fill="none">
            <rect x="3" y="3" width="7" height="7" rx="1.5" stroke="#38bdf8" strokeWidth="1.9" />
            <rect x="14" y="3" width="7" height="7" rx="1.5" stroke="#94a3b8" strokeWidth="1.6" />
            <rect x="3" y="14" width="7" height="7" rx="1.5" stroke="#94a3b8" strokeWidth="1.6" />
            <rect x="14" y="14" width="7" height="7" rx="1.5" fill="#2563eb" stroke="#60a5fa" strokeWidth="1.5" />
          </svg>
        </div>
        <div className="brand-text">
          <div className="brand-title-row">
            <h1>Инвентаризация склада</h1>
            <span className={`flight-pill ${flight.passed ? 'ok' : 'warn'}`}>
              <CheckCircle2 size={12} />
              {flight.status_label}
            </span>
          </div>
          <div className="brand-meta">
            <span>{data.date}</span>
            <span className="meta-sep">·</span>
            <span>
              {flight.aisles_completed} прохода / {flight.tiers_completed} ярусов
            </span>
            <span className="meta-sep">·</span>
            <span>{formatDuration(flight.flight_s)}</span>
            <span className="meta-sep">·</span>
            <span>ArUco {formatMm(flight.return_error_m)}</span>
          </div>
        </div>
      </div>

      <div className="topbar-kpis" role="region" aria-label="Сводка облёта">
        <div className="kpi-card">
          <span className="kpi-label">Мест</span>
          <strong className="kpi-value">{summary.total_places}</strong>
        </div>

        <div className="kpi-card kpi-confirmed">
          <span className="kpi-label">
            <Package size={12} />
            Подтверждено
          </span>
          <strong className="kpi-value">
            {summary.confirmed_boxes}
            <span className="kpi-sub">
              / {summary.distinct_skus_found} из {summary.catalog_skus_total} SKU
            </span>
          </strong>
        </div>

        <div className="kpi-card kpi-empty">
          <span className="kpi-label">
            <SquareDashed size={12} />
            Пусто
          </span>
          <strong className="kpi-value">{summary.empty_confirmed}</strong>
        </div>

        <button
          type="button"
          className={`kpi-card kpi-review ${summary.needs_review > 0 ? 'has-issues' : ''}`}
          onClick={onShowReviewTab}
          title="Показать места, требующие проверки"
        >
          <span className="kpi-label">
            <AlertTriangle size={12} />
            Проверки
          </span>
          <strong className="kpi-value">{summary.needs_review}</strong>
        </button>
      </div>

      <div className="topbar-actions">
        {flights.length > 1 && (
          <select
            className="flight-select"
            value={activeFlightId}
            onChange={(e) => onSelectFlight(e.target.value)}
            aria-label="Выбор облёта"
          >
            {flights.map((f) => (
              <option key={f.id} value={f.id}>
                {f.label}
              </option>
            ))}
          </select>
        )}
        <label className="upload-btn" title="Открыть сохранённый JSON-файл облёта">
          <FolderOpen size={14} />
          <span>JSON</span>
          <input
            type="file"
            accept="application/json,.json"
            onChange={(e) => {
              const file = e.target.files?.[0];
              if (file) onUploadJson(file);
              e.target.value = '';
            }}
          />
        </label>
      </div>
    </header>
  );
}
