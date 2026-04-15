---
loop: 1
status: foundation
tags: [architecture, loop]
---

# Loop 1 — Survival

> Дрон **никогда** не падает. Это единственная задача контура.

## Принцип
Все решения на уровне выживания принимаются **локально в PX4**, не через ROS/DDS/WiFi.

## Компоненты
- **PX4 SITL** — автопилот
- **TOF sensors** — collision avoidance (в PX4, НЕ в ROS)
- **Optical Flow** — PX4Flow (Phase 1+)
- [[px4_bridge]] — мост ROS 2 ↔ PX4

## Safety Rules
1. Collision avoidance НИКОГДА через WiFi/network
2. Velocity watchdog 200ms → auto-hover
3. Нет движения без валидной локализации

## Зависимости
- Loop 2 ([[Loop 2 - Inspection]]) запускается ТОЛЬКО после стабилизации Loop 1
- Loop 3 ([[Loop 3 - Relocalization]]) — аналогично
