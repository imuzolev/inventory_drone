---
loop: 3
status: planned
language: Python
tags: [node, loop3, slam]
---

# pillar_detector

> Детектор стоек стеллажей для SLAM constraints.

## Контур
[[Loop 3 - Relocalization]]

## Алгоритм
1. PointCloud2 → фильтр по высоте (0.1-3.5м)
2. EuclideanClusterExtraction → вертикальные кластеры
3. RANSAC цилиндр/бокс (ширина < 0.15м, высота > 1.5м)
4. Сортировка по X, autocorrelation → регулярный шаг 1.5м
5. Phase 0: визуализация RViz2. Phase 1: GTSAM Between Factors

## Путь
`src/slam/fast_lio2_wrapper/`

## Зависит от
- [[lidar_preprocessor]]

## Зависимости
- open3d (`pip install open3d`)
