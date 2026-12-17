import { useRef } from 'react';
import type { HistoryDayEntry } from '../types';

interface TimelineBarProps {
  days: HistoryDayEntry[];
  activeDayIndex: number;
  compareDayIndex: number;
  compareEnabled: boolean;
  onSelectDay: (index: number) => void;
}

export function TimelineBar({
  days,
  activeDayIndex,
  compareDayIndex,
  compareEnabled,
  onSelectDay,
}: TimelineBarProps) {
  const trackRef = useRef<HTMLDivElement | null>(null);

  if (days.length === 0) return null;

  const progressPct =
    days.length > 1 ? (activeDayIndex / (days.length - 1)) * 100 : 100;

  const pickIndexFromClientX = (clientX: number) => {
    const el = trackRef.current;
    if (!el || days.length <= 1) return;
    const rect = el.getBoundingClientRect();
    const ratio = Math.max(0, Math.min(1, (clientX - rect.left) / Math.max(1, rect.width)));
    const idx = Math.round(ratio * (days.length - 1));
    onSelectDay(idx);
  };

  const handlePointerDown = (e: React.PointerEvent<HTMLDivElement>) => {
    e.currentTarget.setPointerCapture(e.pointerId);
    pickIndexFromClientX(e.clientX);
  };

  const handlePointerMove = (e: React.PointerEvent<HTMLDivElement>) => {
    if (e.buttons !== 1) return;
    pickIndexFromClientX(e.clientX);
  };

  return (
    <footer className="timeline-bar" aria-label="История склада по дням">
      <div className="timeline-title">История склада</div>

      <div
        ref={trackRef}
        className="timeline-track-area"
        onPointerDown={handlePointerDown}
        onPointerMove={handlePointerMove}
      >
        <div className="timeline-rail">
          <div className="timeline-rail-bg" />
          <div className="timeline-rail-fill" style={{ width: `${progressPct}%` }} />
        </div>

        <div className="timeline-nodes">
          {days.map((day, idx) => {
            const leftPct = days.length > 1 ? (idx / (days.length - 1)) * 100 : 0;
            const isActive = idx === activeDayIndex;
            const isPassed = idx < activeDayIndex;
            const isCompare = compareEnabled && idx === compareDayIndex;
            return (
              <button
                key={day.id}
                type="button"
                className={`timeline-node ${isActive ? 'active' : ''} ${
                  isPassed ? 'passed' : ''
                } ${isCompare ? 'compare' : ''}`}
                style={{ left: `${leftPct}%` }}
                onClick={(e) => {
                  e.stopPropagation();
                  onSelectDay(idx);
                }}
                aria-label={`Перейти на ${day.fullLabel}`}
                aria-current={isActive ? 'step' : undefined}
              >
                <span className="timeline-dot" />
                <span className="timeline-label">{day.shortLabel}</span>
              </button>
            );
          })}
        </div>
      </div>
    </footer>
  );
}
