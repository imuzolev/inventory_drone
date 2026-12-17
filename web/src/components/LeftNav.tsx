import {
  BarChart3,
  CircleDot,
  FileText,
  Home,
  Package,
  PanelLeftClose,
  PanelLeftOpen,
  Settings,
} from 'lucide-react';
import type { NavSection } from '../types';

interface LeftNavProps {
  activeSection: NavSection;
  compareEnabled: boolean;
  needsReviewCount: number;
  collapsed: boolean;
  onToggleCollapse: () => void;
  onSelectSection: (section: NavSection) => void;
}

const NAV_ITEMS: Array<{
  id: NavSection;
  label: string;
  Icon: typeof Home;
}> = [
  { id: 'warehouse', label: 'Склад', Icon: Home },
  { id: 'boxes', label: 'Коробки', Icon: Package },
  { id: 'stock', label: 'Остатки', Icon: CircleDot },
  { id: 'slices', label: 'Срезы', Icon: BarChart3 },
  { id: 'reports', label: 'Отчёты', Icon: FileText },
  { id: 'settings', label: 'Настройки', Icon: Settings },
];

export function LeftNav({
  activeSection,
  compareEnabled,
  needsReviewCount,
  collapsed,
  onToggleCollapse,
  onSelectSection,
}: LeftNavProps) {
  return (
    <nav
      className={`left-nav ${collapsed ? 'collapsed' : ''}`}
      aria-label="Основная навигация"
    >
      <button
        type="button"
        className="nav-collapse-btn"
        onClick={onToggleCollapse}
        aria-expanded={!collapsed}
        aria-label={collapsed ? 'Развернуть боковую панель' : 'Свернуть боковую панель'}
        title={collapsed ? 'Развернуть панель' : 'Свернуть панель'}
      >
        {collapsed ? (
          <PanelLeftOpen size={15} strokeWidth={1.8} />
        ) : (
          <PanelLeftClose size={15} strokeWidth={1.8} />
        )}
      </button>

      <div className="left-nav-items">
        {NAV_ITEMS.map(({ id, label, Icon }) => {
          const isPrimaryActive = activeSection === id;
          const isSecondarySliceActive =
            id === 'slices' && activeSection === 'warehouse' && compareEnabled;

          return (
            <button
              key={id}
              type="button"
              className={`nav-item ${isPrimaryActive ? 'active' : ''} ${
                isSecondarySliceActive ? 'sub-active' : ''
              }`}
              onClick={() => onSelectSection(id)}
              aria-current={isPrimaryActive ? 'page' : undefined}
              title={label}
            >
              <Icon size={16} className="nav-item-icon" strokeWidth={1.75} />
              {!collapsed && <span className="nav-item-label">{label}</span>}
              {id === 'reports' && needsReviewCount > 0 && (
                <span className={`nav-badge warn ${collapsed ? 'dot-only' : ''}`}>
                  {collapsed ? '' : needsReviewCount}
                </span>
              )}
            </button>
          );
        })}
      </div>
    </nav>
  );
}
