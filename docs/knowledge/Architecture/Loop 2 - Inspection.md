---
loop: 2
status: active
tags: [architecture, loop]
---

# Loop 2 — Inspection

> Считывание штрихкодов при полёте вдоль стеллажей.

## Принцип
LiDAR wall-following + scan policy FSM. Дрон держит дистанцию до стеллажа и читает коды.

## Компоненты
- [[rack_follower]] — P/PD controller по LiDAR distance
- [[scan_policy_fsm]] — FSM управления сканированием
- [[barcode_scanner]] — ZXing-C++ pipeline
- [[lidar_preprocessor]] — фильтрация облака точек
- twist_mux — арбитраж скоростей

## Ключевые параметры
- target_distance: 0.8м от стеллажа
- base_speed: 0.3 м/с при сканировании
- watchdog: 200ms без cmd_vel → hover

## KPI цели
- Phase 0a: lateral_error_rms < 0.10м
- Phase 0b: ≥10/24 слотов (левая сторона)
- Phase 0c: success_rate ≥ 0.80

## Зависит от
- [[Loop 1 - Survival]] — должен быть стабилен
