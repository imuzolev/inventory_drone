---
loop: 2
status: implemented
language: C++
tags: [node, loop2, perception]
---

# lidar_preprocessor

> Фильтрация облака точек: убрать пол, потолок, шум.

## Контур
[[Loop 2 - Inspection]]

## Интерфейсы
- Вход: raw PointCloud2 от Gazebo LiDAR
- Выход: `/drone/perception/lidar/filtered` (PointCloud2)

## Путь
`src/perception/lidar_preprocessor/`

## От неё зависят
- [[rack_follower]]
- [[pillar_detector]]
