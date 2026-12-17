import { Calendar, ChevronDown, ChevronLeft, ChevronRight } from 'lucide-react';
import type { HistoryDayEntry, InventoryFlightResult } from '../types';
import { formatMm } from '../utils/inventory';

interface TopBarProps {
  days: HistoryDayEntry[];
  activeDayIndex: number;
  compareDayIndex: number;
  compareEnabled: boolean;
  data: InventoryFlightResult;
  onSelectDay: (index: number) => void;
  onStepDay: (delta: -1 | 1) => void;
  onToggleCompare: () => void;
  onSelectCompareDay: (index: number) => void;
}

export function TopBar({
  days,
  activeDayIndex,
  compareDayIndex,
  compareEnabled,
  data,
  onSelectDay,
  onStepDay,
  onToggleCompare,
  onSelectCompareDay,
}: TopBarProps) {
  const activeDay = days[activeDayIndex];
  const compareDay = days[compareDayIndex];

  return (
    <header className="topbar">
      <div className="topbar-left">
        <div className="brand-cube" aria-hidden="true">
          <svg width="22" height="22" viewBox="0 0 28 28" fill="none">
            <path
              d="M14 2.5L24.2 8.4V19.6L14 25.5L3.8 19.6V8.4L14 2.5Z"
              stroke="#e2e8f0"
              strokeWidth="1.65"
              strokeLinejoin="round"
            />
            <path d="M14 25.5V14" stroke="#93c5fd" strokeWidth="1.5" />
            <path d="M24.2 8.4L14 14L3.8 8.4" stroke="#e2e8f0" strokeWidth="1.5" />
          </svg>
        </div>
        <h1 className="brand-heading">Инвентаризация</h1>
        {activeDay && (
          <div className="brand-subpill" title={data.scenario_label}>
            <span className={`live-dot ${activeDay.isRealFlight ? 'real' : 'sim'}`} />
            <span>
              {activeDay.isRealFlight ? 'Облёт БПЛА' : 'Срез склада'} · {data.summary.total_places} мест · ArUco{' '}
              {formatMm(data.flight.return_error_m)}
            </span>
          </div>
        )}
      </div>

      <div className="topbar-right">
        {/* Group 1: Срез по дню */}
        <div className="date-control-group">
          <span className="date-control-label">Срез по дню</span>
          <div className="date-control-row">
            <div className="date-select-box">
              <Calendar size={13} className="date-select-icon" />
              <select
                className="date-native-select"
                value={activeDayIndex}
                onChange={(e) => onSelectDay(Number(e.target.value))}
                aria-label="Срез по дню"
              >
                {days.map((d, idx) => (
                  <option key={d.id} value={idx}>
                    {d.fullLabel}
                  </option>
                ))}
              </select>
              <ChevronDown size={13} className="date-select-chevron" />
            </div>

            <button
              type="button"
              className="date-step-btn"
              onClick={() => onStepDay(-1)}
              disabled={activeDayIndex <= 0}
              aria-label="Предыдущий день"
              title="Предыдущий день"
            >
              <ChevronLeft size={14} />
            </button>
            <button
              type="button"
              className="date-step-btn"
              onClick={() => onStepDay(1)}
              disabled={activeDayIndex >= days.length - 1}
              aria-label="Следующий день"
              title="Следующий день"
            >
              <ChevronRight size={14} />
            </button>
          </div>
        </div>

        <div className="topbar-vsep" aria-hidden="true" />

        {/* Group 2: Сравнить с + blue toggle */}
        <div className="date-control-group compare-group">
          <div className="compare-label-row">
            <span className="date-control-label">Сравнить с</span>
            <button
              type="button"
              role="switch"
              aria-checked={compareEnabled}
              aria-label="Включить сравнение с другим днём"
              className={`compare-toggle ${compareEnabled ? 'on' : ''}`}
              onClick={onToggleCompare}
            >
              <span className="compare-toggle-thumb" />
            </button>
          </div>

          <div className={`date-select-box compare-select-box ${!compareEnabled ? 'disabled' : ''}`}>
            <Calendar size={13} className="date-select-icon" />
            <select
              className="date-native-select"
              value={compareDayIndex}
              disabled={!compareEnabled}
              onChange={(e) => onSelectCompareDay(Number(e.target.value))}
              aria-label="Дата сравнения"
            >
              {days.map((d, idx) => (
                <option key={d.id} value={idx} disabled={idx === activeDayIndex}>
                  {d.fullLabel}
                </option>
              ))}
            </select>
            <ChevronDown size={13} className="date-select-chevron" />
          </div>
          {!compareDay && null}
        </div>
      </div>
    </header>
  );
}
