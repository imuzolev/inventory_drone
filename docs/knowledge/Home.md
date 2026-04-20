---
tags: [home]
---

# Drone New Method — Knowledge Base

> Автономный дрон для инвентаризации склада.
> Phase 0 MVP: Explore → Map → Navigate

## Быстрый доступ

### Архитектура
- [[System Overview]] — общая картина
- [[Loop 1 - Survival]] — дрон не падает
- [[Loop 2 - Inspection]] — считывание штрихкодов
- [[Loop 3 - Relocalization]] — знает где он

### Миссии (Phase 0 MVP — работает)
- [[Explore and Goto Missions]] — frontier exploration + A* goto + RTH + ArUco precision-land

### Ноды
| Нода | Контур | Статус |
|------|--------|--------|
| [[rack_follower]] | Loop 2 | implemented |
| [[px4_bridge]] | Loop 1 | implemented |
| [[scan_policy_fsm]] | Loop 2 | implemented |
| [[barcode_scanner]] | Loop 2 | implemented |
| [[lidar_preprocessor]] | Loop 2 | implemented |
| [[pillar_detector]] | Loop 3 | planned |
| [[kpi_recorder]] | Telemetry | implemented |
| [[barcode_conflict_resolver]] | Loop 3 | planned |

### Ключевые решения
- [[2026-03 Gazebo Harmonic вместо UE5]]
- [[2026-03 CycloneDDS вместо FastDDS]]
- [[2026-04 Explore вместо Aisle-only]]

### Ошибки
- [[ERR-010]] — Rack Follower осцилляции

### Daily
- [[2026-04-18]] — Phase 0 MVP: Explore + Goto + RTH + Precision-land замкнуты
- [[2026-04-14]] — настройка knowledge base

## Навигация
- `Ctrl+O` — быстрый переход к заметке
- `Ctrl+Shift+G` — граф связей
- `Ctrl+Shift+D` — дневная заметка
- `[[` — создать ссылку на другую заметку

## Шаблоны
При создании новой заметки: `Ctrl+P` → "Templates" → выбрать:
- **Node** — для новой ROS-ноды
- **Decision Record** — для архитектурного решения
- **Error** — для документирования ошибки
- **Daily Note** — автоматически через `Ctrl+Shift+D`
