---
loop: 3
status: planned
tags: [architecture, loop]
---

# Loop 3 — Relocalization

> Дрон знает, где он находится на складе.

## Принцип
FAST-LIO2 SLAM + pillar constraints для борьбы с corridor degeneracy.

## Компоненты
- FAST-LIO2 — основной SLAM
- [[pillar_detector]] — детектор стоек стеллажей для SLAM constraints
- Nav2 — навигация transit между проходами
- [[barcode_conflict_resolver]] — разрешение противоречий barcode vs SLAM

## Известные проблемы
- **LiDAR corridor degeneracy**: две параллельные плоскости → ICP underconstrained
  - Решение: Pillar Between Factors по оси прохода
- **Perceptual aliasing**: одинаковые проходы выглядят идентично
  - Решение: barcode-first relocalization

## Зависит от
- [[Loop 1 - Survival]], [[Loop 2 - Inspection]]
