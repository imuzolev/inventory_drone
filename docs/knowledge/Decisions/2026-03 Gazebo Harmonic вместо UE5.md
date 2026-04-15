---
date: "2026-03"
status: accepted
tags: [decision, simulator]
---

# Решение: Gazebo Harmonic вместо UE5 + AirSim

## Контекст
Старый проект был на UE5.2 + ProjectAirSim. Закрыт, начинаем с чистого листа.

## Почему Gazebo
- Нативная интеграция с ROS 2 и PX4
- Легче в WSL2 (UE5 требует GPU passthrough)
- Проще для Phase 0 — не нужна фотореалистичность
- Огромное ROS-комьюнити с примерами

## Последствия
- Визуализация через RViz2, не через Gazebo GUI ([[LiDAR viz через RViz2]])
- Камеры проще, но достаточно для barcode detection в симуляции
