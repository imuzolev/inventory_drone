import { ArrowLeftRight, Layers } from 'lucide-react';
import type { DayComparison, HistoryDayEntry } from '../types';
import { formatPercentRu, formatSignedPpRu } from '../utils/inventory';

interface BottomMetricsBarProps {
  days: HistoryDayEntry[];
  activeDayIndex: number;
  compareDayIndex: number;
  comparison: DayComparison;
  onSelectDay: (index: number) => void;
  onOpenMovements: () => void;
}

export function BottomMetricsBar({
  days,
  activeDayIndex,
  compareDayIndex,
  comparison,
  onSelectDay,
  onOpenMovements,
}: BottomMetricsBarProps) {
  const fillPct = comparison.currentFillPct;
  const ringRadius = 18;
  const ringCircumference = 2 * Math.PI * ringRadius;
  const ringDashOffset =
    ringCircumference * (1 - Math.min(100, Math.max(0, fillPct)) / 100);

  const minBoxes = Math.min(...days.map((d) => d.confirmedBoxes), 66);
  const maxBoxes = Math.max(...days.map((d) => d.confirmedBoxes), 86);
  const barRange = Math.max(1, maxBoxes - (minBoxes - 8));

  return (
    <section className="bottom-kpi-grid" aria-label="Сводные показатели инвентаризации">
      {/* 1. Всего коробок */}
      <div className="kpi-panel">
        <div className="kpi-panel-title">Всего коробок</div>
        <div className="kpi-panel-main">
          <div className="kpi-wire-icon" aria-hidden="true">
            <svg width="22" height="22" viewBox="0 0 28 28" fill="none">
              <path
                d="M14 3L23.5 8.5V19.5L14 25L4.5 19.5V8.5L14 3Z"
                stroke="#dbeafe"
                strokeWidth="1.6"
                strokeLinejoin="round"
              />
              <path d="M14 25V14" stroke="#93c5fd" strokeWidth="1.45" />
              <path d="M23.5 8.5L14 14L4.5 8.5" stroke="#dbeafe" strokeWidth="1.45" />
            </svg>
          </div>
          <strong className="kpi-big-num">
            {comparison.currentBoxes.toLocaleString('ru-RU')}
          </strong>
          {comparison.enabled && (
            <span
              className={`kpi-delta-pill ${
                comparison.deltaBoxes > 0
                  ? 'pos'
                  : comparison.deltaBoxes < 0
                    ? 'neg'
                    : 'neutral'
              }`}
            >
              {comparison.deltaBoxes > 0
                ? `↑ +${comparison.deltaBoxes}`
                : comparison.deltaBoxes < 0
                  ? `↓ −${Math.abs(comparison.deltaBoxes)}`
                  : '0'}
            </span>
          )}
        </div>
      </div>

      {/* 2. Заполненность (neon green donut ring) */}
      <div className="kpi-panel">
        <div className="kpi-panel-title">Заполненность</div>
        <div className="kpi-panel-main kpi-donut-main">
          <div className="neon-donut" aria-hidden="true">
            <svg width="46" height="46" viewBox="0 0 46 46">
              <defs>
                <linearGradient id="neonGreenArc" x1="0%" y1="0%" x2="100%" y2="100%">
                  <stop offset="0%" stopColor="#86efac" />
                  <stop offset="55%" stopColor="#4ade80" />
                  <stop offset="100%" stopColor="#22c55e" />
                </linearGradient>
              </defs>
              <circle
                cx="23"
                cy="23"
                r={ringRadius}
                fill="none"
                stroke="rgba(148, 163, 184, 0.16)"
                strokeWidth="4.5"
              />
              <circle
                cx="23"
                cy="23"
                r={ringRadius}
                fill="none"
                stroke="url(#neonGreenArc)"
                strokeWidth="4.5"
                strokeLinecap="round"
                strokeDasharray={ringCircumference}
                strokeDashoffset={ringDashOffset}
                transform="rotate(-90 23 23)"
                className="neon-donut-arc"
              />
            </svg>
            <span className="neon-donut-text">{formatPercentRu(fillPct, 1)}</span>
          </div>

          {comparison.enabled ? (
            <span
              className={`kpi-pp-delta ${
                comparison.deltaFillPp > 0.001
                  ? 'pos'
                  : comparison.deltaFillPp < -0.001
                    ? 'neg'
                    : 'neutral'
              }`}
            >
              {formatSignedPpRu(comparison.deltaFillPp, 1)}
            </span>
          ) : (
            <span className="kpi-pp-delta neutral">
              {comparison.currentBoxes} / 96
            </span>
          )}
        </div>
      </div>

      {/* 3. Перемещений */}
      <button
        type="button"
        className="kpi-panel kpi-panel-clickable"
        onClick={onOpenMovements}
        title="Открыть журнал перемещений"
      >
        <div className="kpi-panel-title">Перемещений</div>
        <div className="kpi-panel-main">
          <ArrowLeftRight size={20} className="kpi-stroke-icon" strokeWidth={1.6} />
          <strong className="kpi-big-num">
            {comparison.enabled ? comparison.movementsCount : 0}
          </strong>
        </div>
      </button>

      {/* 4. Изменений остатков */}
      <div className="kpi-panel">
        <div className="kpi-panel-title">Изменений остатков</div>
        <div className="kpi-panel-main kpi-stock-changes">
          <Layers size={20} className="kpi-stroke-icon" strokeWidth={1.6} />
          <div className="kpi-plus-minus">
            <span className="kpi-plus">
              +{comparison.enabled ? comparison.addedBoxes : 0} шт.
            </span>
            <span className="kpi-minus">
              −{comparison.enabled ? comparison.removedBoxes : 0} шт.
            </span>
          </div>
        </div>
      </div>

      {/* 5. Динамика остатков (7 glowing blue bars) */}
      <div className="kpi-panel kpi-panel-chart">
        <div className="kpi-panel-title">Динамика остатков</div>
        <div className="dynamics-bars" role="list" aria-label="Динамика остатков по 7 дням">
          {days.map((day, idx) => {
            const pct = Math.max(
              30,
              Math.min(100, Math.round(((day.confirmedBoxes - (minBoxes - 8)) / barRange) * 100)),
            );
            const isActive = idx === activeDayIndex;
            const isCompare = comparison.enabled && idx === compareDayIndex;
            return (
              <button
                key={day.id}
                type="button"
                className={`dyn-bar-col ${isActive ? 'active' : ''} ${
                  isCompare ? 'compare' : ''
                }`}
                onClick={() => onSelectDay(idx)}
                title={`${day.fullLabel}: ${day.confirmedBoxes} коробок (${day.fillPct.toFixed(1).replace('.', ',')}%)`}
              >
                <div className="dyn-bar-track">
                  <div className="dyn-bar-fill" style={{ height: `${pct}%` }} />
                </div>
                <span className="dyn-bar-label">{day.shortLabel}</span>
              </button>
            );
          })}
        </div>
      </div>
    </section>
  );
}
