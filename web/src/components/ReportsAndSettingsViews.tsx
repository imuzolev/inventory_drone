import {
  AlertTriangle,
  ArrowUpRight,
  Camera,
  CheckCircle2,
  Download,
  Eye,
  FolderOpen,
  Layers,
  ShieldCheck,
} from 'lucide-react';
import type {
  DayComparison,
  HistoryDayEntry,
  InventoryFlightResult,
  RackFilterId,
} from '../types';
import {
  STATUS_META,
  formatDuration,
  formatMm,
  formatPercentRu,
  resolveEvidenceUrl,
} from '../utils/inventory';

interface ReportsViewProps {
  data: InventoryFlightResult;
  activeDay: HistoryDayEntry;
  comparison: DayComparison;
  onJumpToLocation: (index: string) => void;
}

export function ReportsView({
  data,
  activeDay,
  comparison,
  onJumpToLocation,
}: ReportsViewProps) {
  const reviewLocations = data.locations.filter((l) => l.needs_review);

  const handleExportCsv = () => {
    const header = ['index', 'rack', 'tier', 'status', 'sku', 'product_name', 'basis'];
    const rows = data.locations.map((l) => [
      l.index,
      l.rack_label,
      String(l.tier),
      l.status_label,
      l.sku ?? '',
      l.product_name ?? '',
      `"${l.basis.replace(/"/g, '""')}"`,
    ]);
    const csv = ['\uFEFF' + header.join(';'), ...rows.map((r) => r.join(';'))].join('\n');
    const blob = new Blob([csv], { type: 'text/csv;charset=utf-8;' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `inventory_${activeDay.dateIso}.csv`;
    a.click();
    URL.revokeObjectURL(url);
  };

  return (
    <section className="secondary-workspace" aria-label="Отчёты и проверки облёта">
      <div className="secondary-header">
        <div>
          <h2>Отчёт и проверки облёта — {activeDay.fullLabel}</h2>
          <p>{data.scenario_label}</p>
        </div>
        <button type="button" className="export-csv-btn" onClick={handleExportCsv}>
          <Download size={15} />
          Экспорт CSV ({activeDay.dateRu})
        </button>
      </div>

      <div className="report-summary-cards">
        <div className="report-stat-box">
          <span>Длительность / путь</span>
          <strong className="mono">
            {formatDuration(data.flight.flight_s)} · {data.flight.path_m.toFixed(1)} м
          </strong>
        </div>
        <div className="report-stat-box">
          <span>Точность посадки ArUco</span>
          <strong className="mono pos">{formatMm(data.flight.return_error_m)}</strong>
        </div>
        <div className="report-stat-box">
          <span>Заполненность / пусто</span>
          <strong className="mono">
            {formatPercentRu(comparison.currentFillPct, 1)} · {data.summary.empty_confirmed} пустых
          </strong>
        </div>
        <div className="report-stat-box">
          <span>Безопасность полёта</span>
          <strong className="mono pos">
            <ShieldCheck size={14} style={{ verticalAlign: '-2px', marginRight: 5 }} />
            {data.flight.contacts} контактов · зазор{' '}
            {data.flight.minimum_gap_m ? `${data.flight.minimum_gap_m.toFixed(2)} м` : '—'}
          </strong>
        </div>
      </div>

      <div className="report-review-section">
        <div className="report-section-head">
          <h3>
            {reviewLocations.length > 0 ? (
              <>
                <AlertTriangle size={16} className="warn-ico" />
                Ячейки, требующие внимания оператора ({reviewLocations.length})
              </>
            ) : (
              <>
                <CheckCircle2 size={16} className="ok-ico" />
                Аномалий и расхождений не выявлено (96/96 подтверждены)
              </>
            )}
          </h3>
        </div>

        {reviewLocations.length === 0 ? (
          <div className="report-clean-banner">
            Все 96 мест хранения в этом срезе достоверно осмотрены боковыми камерами, картой глубины
            и 3D-лидаром.
          </div>
        ) : (
          <div className="review-cards-grid">
            {reviewLocations.map((loc) => {
              const meta = STATUS_META[loc.status];
              const imgUrl = resolveEvidenceUrl(loc.evidence.evidence_image, activeDay.baseDir);
              return (
                <article key={loc.index} className="review-card">
                  <div className="review-card-top">
                    <div>
                      <span className="mono review-card-idx">{loc.index}</span>
                      <span className="review-card-sub">
                        Стеллаж {loc.rack_label} (Зона {loc.rack_ue_name}) · Ярус {loc.tier} ·
                        Проход {loc.aisle}
                      </span>
                    </div>
                    <span className={`mini-status-pill tone-${meta.tone}`}>
                      {meta.shortLabel}
                    </span>
                  </div>

                  <p className="review-card-basis">{loc.basis}</p>

                  {imgUrl && (
                    <div className="review-card-img-wrap">
                      <div className="drawer-photo-caption">
                        <Camera size={12} />
                        <span>Кадр дрона ({loc.evidence.camera})</span>
                      </div>
                      <img
                        src={imgUrl}
                        alt={`Кадр проверки ${loc.index}`}
                        className="review-card-img"
                      />
                    </div>
                  )}

                  <div className="review-card-footer">
                    <span className="mono review-card-metrics">
                      Кадры глубины: {loc.evidence.depth_valid_frames} · Перекр.:{' '}
                      {loc.evidence.depth_occluded_frames} · QR: {loc.evidence.cell_qr_reads}
                    </span>
                    <button
                      type="button"
                      className="jump-3d-btn"
                      onClick={() => onJumpToLocation(loc.index)}
                    >
                      Показать в 3D
                      <ArrowUpRight size={13} />
                    </button>
                  </div>
                </article>
              );
            })}
          </div>
        )}
      </div>
    </section>
  );
}

interface SettingsViewProps {
  rackFilter: RackFilterId;
  tierFilter: number | null;
  onChangeRackFilter: (rack: RackFilterId) => void;
  onChangeTierFilter: (tier: number | null) => void;
  onUploadJson: (file: File) => void;
  onBackToMap: () => void;
}

export function SettingsView({
  rackFilter,
  tierFilter,
  onChangeRackFilter,
  onChangeTierFilter,
  onUploadJson,
  onBackToMap,
}: SettingsViewProps) {
  return (
    <section className="secondary-workspace" aria-label="Настройки 3D-сцены и данных">
      <div className="secondary-header">
        <div>
          <h2>Настройки 3D-карты и источников данных</h2>
          <p>Изоляция стеллажей, фильтр ярусов и загрузка пользовательского отчёта облёта</p>
        </div>
        <button type="button" className="export-csv-btn" onClick={onBackToMap}>
          Вернуться на 3D-карту
        </button>
      </div>

      <div className="settings-grid">
        <div className="settings-card">
          <div className="settings-card-title">
            <Eye size={16} />
            <span>Изоляция стеллажа в 3D</span>
          </div>
          <p className="settings-card-desc">
            Оставьте только нужный стеллаж для детального осмотра ячеек и проходов.
          </p>
          <div className="settings-seg-row">
            {(['ALL', 'S1', 'S2', 'S3'] as const).map((rid) => (
              <button
                key={rid}
                type="button"
                className={`settings-seg-btn ${rackFilter === rid ? 'active' : ''}`}
                onClick={() => onChangeRackFilter(rid)}
              >
                {rid === 'ALL'
                  ? 'Все стеллажи'
                  : rid === 'S1'
                    ? 'Стеллаж С1'
                    : rid === 'S2'
                      ? 'Стеллаж С2'
                      : 'Стеллаж С3'}
              </button>
            ))}
          </div>
        </div>

        <div className="settings-card">
          <div className="settings-card-title">
            <Layers size={16} />
            <span>Фильтр по ярусу</span>
          </div>
          <p className="settings-card-desc">
            Подсветка выбранного яруса хранения (1–4) на всей 3D-схеме склада.
          </p>
          <div className="settings-seg-row">
            <button
              type="button"
              className={`settings-seg-btn ${tierFilter === null ? 'active' : ''}`}
              onClick={() => onChangeTierFilter(null)}
            >
              Все ярусы
            </button>
            {[1, 2, 3, 4].map((t) => (
              <button
                key={t}
                type="button"
                className={`settings-seg-btn ${tierFilter === t ? 'active' : ''}`}
                onClick={() => onChangeTierFilter(t)}
              >
                Ярус {t}
              </button>
            ))}
          </div>
        </div>

        <div className="settings-card">
          <div className="settings-card-title">
            <FolderOpen size={16} />
            <span>Открыть сторонний JSON облёта</span>
          </div>
          <p className="settings-card-desc">
            Загрузите файл <code>inventory_result.json</code> из любого автономного прогона
            симуляции UE 5.2 или реального борта.
          </p>
          <label className="settings-upload-btn">
            <FolderOpen size={15} />
            <span>Выбрать inventory_result.json</span>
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
      </div>
    </section>
  );
}
