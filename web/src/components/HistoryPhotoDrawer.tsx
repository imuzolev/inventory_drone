import {
  ArrowRight,
  Camera,
  Crosshair,
  Eye,
  History,
  Layers,
  QrCode,
  X,
} from 'lucide-react';
import type {
  DayComparison,
  HistoryDayEntry,
  LocationResult,
  MovementRecord,
} from '../types';
import { STATUS_META, resolveEvidenceUrl } from '../utils/inventory';

interface HistoryPhotoDrawerProps {
  location: LocationResult | null;
  sku: string | null;
  productName: string | null;
  activeDay: HistoryDayEntry;
  days: HistoryDayEntry[];
  comparison: DayComparison;
  records: MovementRecord[];
  onClose: () => void;
  onFocusCamera: (index: string) => void;
  onJumpToDay: (dateIso: string) => void;
  onSelectLocation: (index: string) => void;
}

const TYPE_LABEL: Record<MovementRecord['type'], { text: string; tone: string }> = {
  move: { text: 'Перемещение', tone: 'blue' },
  arrival: { text: 'Приход', tone: 'green' },
  shipment: { text: 'Отгрузка', tone: 'red' },
  review: { text: 'Проверка', tone: 'warn' },
};

export function HistoryPhotoDrawer({
  location,
  sku,
  productName,
  activeDay,
  days,
  comparison,
  records,
  onClose,
  onFocusCamera,
  onJumpToDay,
  onSelectLocation,
}: HistoryPhotoDrawerProps) {
  const imgUrl = location
    ? resolveEvidenceUrl(location.evidence.evidence_image, activeDay.baseDir)
    : null;
  const meta = location ? STATUS_META[location.status] : null;
  const ghost =
    location && comparison.enabled ? comparison.ghostSlotInfo[location.index] ?? null : null;

  return (
    <aside className="history-drawer" aria-label="История перемещений и кадр дрона">
      <div className="drawer-header">
        <div className="drawer-title-group">
          <div className="drawer-title-row">
            <History size={16} className="drawer-title-icon" />
            <h2>История и контроль ячейки</h2>
          </div>
          <div className="drawer-sub">
            {sku ? (
              <>
                <span className="mono">{sku}</span> · {productName}
              </>
            ) : location ? (
              <>
                <span className="mono">{location.index}</span> · {location.status_label}
              </>
            ) : (
              'События склада за 7 дней'
            )}
          </div>
        </div>
        <button
          type="button"
          className="drawer-close-btn"
          onClick={onClose}
          aria-label="Закрыть панель истории"
        >
          <X size={16} />
        </button>
      </div>

      <div className="drawer-body">
        {/* Selected location telemetry + real drone evidence frame */}
        {location && meta && (
          <div className="drawer-evidence-card">
            <div className="drawer-loc-head">
              <div>
                <div className="drawer-loc-idx-row">
                  <strong className="mono">{location.index}</strong>
                  <span className="drawer-qr-pill mono">
                    <QrCode size={11} />
                    {location.cell_qr}
                  </span>
                </div>
                <div className="drawer-loc-meta">
                  Стеллаж {location.rack_label} (Зона {location.rack_ue_name}) · Ярус {location.tier} ·
                  Проход {location.aisle}
                </div>
              </div>
              <span className={`mini-status-pill tone-${meta.tone}`}>{meta.shortLabel}</span>
            </div>

            {ghost && (
              <div className="drawer-ghost-note">
                На дату сравнения здесь стоял <strong className="mono">{ghost.sku}</strong> (
                {ghost.productName})
                {ghost.movedTo ? (
                  <>
                    {' '}
                    → перемещён в{' '}
                    <button
                      type="button"
                      className="inline-link mono"
                      onClick={() => onSelectLocation(ghost.movedTo!)}
                    >
                      {ghost.movedTo}
                    </button>
                  </>
                ) : (
                  ' — отгружен / выбыл'
                )}
              </div>
            )}

            {imgUrl ? (
              <div className="drawer-photo-wrap">
                <div className="drawer-photo-caption">
                  <Camera size={12} />
                  <span>
                    Кадр камеры дрона ({location.evidence.camera ?? 'side_cam'}) · {activeDay.dateRu}
                  </span>
                </div>
                <img
                  src={imgUrl}
                  alt={`Кадр боковой камеры для ${location.index}`}
                  className="drawer-photo-img"
                />
              </div>
            ) : (
              <div className="drawer-photo-placeholder">
                <Camera size={15} />
                <span>
                  Синтетический срез ({activeDay.dateRu}) — реальные кадры камеры доступны на днях
                  облёта 15 дек и 17 дек
                </span>
              </div>
            )}

            <div className="drawer-sensor-grid">
              <div className="sensor-cell">
                <span>
                  <Eye size={11} /> Глубина
                </span>
                <strong className="mono">{location.evidence.depth_valid_frames} кадр.</strong>
              </div>
              <div className="sensor-cell">
                <span>
                  <Layers size={11} /> Δ глубины
                </span>
                <strong className="mono">
                  {location.evidence.depth_median_delta_m !== null
                    ? `${location.evidence.depth_median_delta_m >= 0 ? '+' : ''}${location.evidence.depth_median_delta_m.toFixed(2)} м`
                    : '—'}
                </strong>
              </div>
              <div className="sensor-cell">
                <span>QR / LiDAR</span>
                <strong className="mono">
                  {location.evidence.cell_qr_reads} / {location.evidence.lidar_box_hits}
                </strong>
              </div>
            </div>

            <button
              type="button"
              className="drawer-focus-btn"
              onClick={() => onFocusCamera(location.index)}
            >
              <Crosshair size={14} />
              Приблизить ячейку в 3D
            </button>
          </div>
        )}

        {/* 7-day movement log */}
        <div className="drawer-history-section">
          <div className="drawer-section-title">
            <span>Журнал перемещений (11–17 дек)</span>
            <span className="mono drawer-count">{records.length}</span>
          </div>

          {records.length === 0 ? (
            <div className="drawer-empty">
              Для выбранной позиции за 7 дней перемещений не зафиксировано.
            </div>
          ) : (
            <div className="movement-timeline">
              {records.map((rec) => {
                const badge = TYPE_LABEL[rec.type];
                const dayExists = days.some((d) => d.dateIso === rec.dateIso);
                return (
                  <div key={rec.id} className={`movement-item tone-${badge.tone}`}>
                    <div className="movement-item-top">
                      <span className={`mv-badge tone-${badge.tone}`}>{badge.text}</span>
                      <button
                        type="button"
                        className="mv-date-btn"
                        disabled={!dayExists}
                        onClick={() => onJumpToDay(rec.dateIso)}
                        title={`Переключиться на срез ${rec.dateShort}`}
                      >
                        {rec.compareDateShort} → {rec.dateShort}
                      </button>
                    </div>

                    <div className="movement-item-sku">
                      <span className="mono">{rec.sku ?? '—'}</span> · {rec.productName}
                    </div>

                    <div className="movement-item-route">
                      {rec.fromIndex && (
                        <button
                          type="button"
                          className="route-chip mono"
                          onClick={() => onSelectLocation(rec.fromIndex!)}
                        >
                          {rec.fromIndex}
                        </button>
                      )}
                      {rec.fromIndex && rec.toIndex && (
                        <ArrowRight size={13} className="route-arrow" />
                      )}
                      {rec.toIndex && (
                        <button
                          type="button"
                          className="route-chip mono dest"
                          onClick={() => onSelectLocation(rec.toIndex!)}
                        >
                          {rec.toIndex}
                        </button>
                      )}
                    </div>
                  </div>
                );
              })}
            </div>
          )}
        </div>
      </div>
    </aside>
  );
}
