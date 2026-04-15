---
tags: [architecture, overview]
---

# System Overview

> Автономный дрон для инвентаризации склада.

## Стек
- **Симулятор:** Gazebo Harmonic
- **Автопилот:** PX4 SITL
- **Middleware:** ROS 2 Humble + CycloneDDS
- **SLAM:** FAST-LIO2
- **Навигация:** Nav2
- **Mission Logic:** BehaviorTree.CPP v4
- **Barcode:** ZXing-C++
- **Платформа:** Windows 11 + WSL2 Ubuntu 22.04

## Три контура
```
Loop 1 — SURVIVAL       → [[Loop 1 - Survival]]
Loop 2 — INSPECTION     → [[Loop 2 - Inspection]]
Loop 3 — RELOCALIZATION → [[Loop 3 - Relocalization]]
```

**Правило:** Loop N+1 только после стабилизации Loop N.

## MVP цель (Phase 0)
Исследует неизвестное пространство, строит 2D карту, пользователь указывает точку — дрон летит.
Подробный план: `PLAN_EXPLORE_AND_NAV.md`

## Карта склада
Файл: `simulation/worlds/warehouse_phase0.sdf`
- Проход: 18м (X: -9..+9) x 2.8м
- 2 стеллажа, 12 секций x 1.5м, 4 полки
- 48 штрихкодов на уровнях 1-2
- Старт: X=-9, Y=0, Z=1.0

## Ключевые ноды
| Нода | Контур | Путь |
|------|--------|------|
| [[rack_follower]] | Loop 2 | `src/control/rack_follower/` |
| [[px4_bridge]] | Loop 1 | `src/control/px4_bridge/` |
| [[scan_policy_fsm]] | Loop 2 | `src/perception/barcode_scanner/` |
| [[barcode_scanner]] | Loop 2 | `src/perception/barcode_scanner/` |
| [[lidar_preprocessor]] | Loop 2 | `src/perception/lidar_preprocessor/` |
| [[pillar_detector]] | Loop 3 | `src/slam/fast_lio2_wrapper/` |
| [[kpi_recorder]] | Telemetry | `src/telemetry/kpi_recorder/` |
