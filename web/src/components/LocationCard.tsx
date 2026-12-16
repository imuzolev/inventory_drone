import { Crosshair, Eye, Layers, QrCode, X } from 'lucide-react';
import type { LocationResult } from '../types';
import { STATUS_META } from '../utils/inventory';

interface LocationCardProps {
  location: LocationResult;
  evidenceBaseUrl: string;
  onClose: () => void;
  onFocusCamera: (index: string) => void;
  onSelectSku: (sku: string) => void;
}

export function LocationCard({
  location,
  evidenceBaseUrl,
  onClose,
  onFocusCamera,
  onSelectSku,
}: LocationCardProps) {
  const meta = STATUS_META[location.status];
  const ev = location.evidence;
  const imgUrl =
    ev.evidence_image && evidenceBaseUrl
      ? `${evidenceBaseUrl.replace(/\/$/, '')}/${ev.evidence_image}`
      : null;

  return (
    <section className="location-card" aria-label={`Карточка места ${location.index}`}>
      <div className="loc-card-header">
        <div>
          <div className="loc-card-title-row">
            <h2 className="mono">{location.index}</h2>
            <span className="loc-qr-tag mono">
              <QrCode size={12} />
              {location.cell_qr}
            </span>
          </div>
          <div className="loc-card-sub">
            Стеллаж {location.rack_label} ({location.rack_ue_name}) · Ярус {location.tier} ·
            Позиция {String(location.position).padStart(2, '0')} · Проход {location.aisle}
          </div>
        </div>
        <button
          type="button"
          className="icon-btn"
          onClick={onClose}
          aria-label="Закрыть карточку места"
        >
          <X size={16} />
        </button>
      </div>

      <div className={`loc-status-banner tone-${meta.tone}`}>
        <strong>{location.status_label}</strong>
      </div>

      {location.sku && location.product_name && (
        <div className="loc-product-box">
          <div>
            <span className="field-label">Товар на месте</span>
            <div className="loc-product-name">{location.product_name}</div>
            <span className="mono loc-product-sku">{location.sku}</span>
          </div>
          <button
            type="button"
            className="link-btn"
            onClick={() => onSelectSku(location.sku!)}
          >
            Все места SKU
          </button>
        </div>
      )}

      {location.conflict_skus.length > 0 && (
        <div className="loc-conflict-box">
          <span className="field-label">Обнаруженные конфликтующие SKU</span>
          <div className="mono">{location.conflict_skus.join(', ')}</div>
        </div>
      )}

      <div className="loc-basis">
        <span className="field-label">Основание по данным облёта</span>
        <p>{location.basis}</p>
      </div>

      <div className="loc-metrics-grid">
        <div className="metric-item">
          <span>
            <Eye size={12} /> Кадры глубины
          </span>
          <strong>
            {ev.depth_valid_frames}
            {ev.depth_occluded_frames > 0 ? ` (перекр. ${ev.depth_occluded_frames})` : ''}
          </strong>
        </div>
        <div className="metric-item">
          <span>
            <Layers size={12} /> Δ глубины
          </span>
          <strong className="mono">
            {ev.depth_median_delta_m !== null
              ? `${ev.depth_median_delta_m >= 0 ? '+' : ''}${ev.depth_median_delta_m.toFixed(2)} м`
              : '—'}
          </strong>
        </div>
        <div className="metric-item">
          <span>Заполнение / пусто</span>
          <strong className="mono">
            {Math.round(ev.depth_box_ratio * 100)}% / {Math.round(ev.depth_empty_ratio * 100)}%
          </strong>
        </div>
        <div className="metric-item">
          <span>Чтений QR / LiDAR</span>
          <strong className="mono">
            {ev.cell_qr_reads} / {ev.lidar_box_hits}
          </strong>
        </div>
      </div>

      {imgUrl && (
        <div className="loc-evidence-wrap">
          <span className="field-label">
            Кадр боковой камеры {ev.camera ? `(${ev.camera})` : ''}
          </span>
          <img
            src={imgUrl}
            alt={`Кадр наблюдения места ${location.index}`}
            className="loc-evidence-img"
            loading="lazy"
          />
        </div>
      )}

      <div className="loc-card-footer">
        <button
          type="button"
          className="primary-btn"
          onClick={() => onFocusCamera(location.index)}
        >
          <Crosshair size={14} />
          Приблизить камеру
        </button>
      </div>
    </section>
  );
}
