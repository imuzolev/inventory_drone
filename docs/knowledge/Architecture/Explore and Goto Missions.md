---
tags:
  - architecture
  - mission
  - phase0
status: working
---

# Explore and Goto Missions

> Два основных сценария Phase 0 MVP, оба подтверждены end-to-end в Gazebo simple_room + PX4 SITL + slam_toolbox (WSL2, 2026-04-18).

## Общая структура стека

```
Gazebo Harmonic ─┬─ PX4 SITL ── uXRCE-DDS ──┐
                 │                           ├─ ROS 2 Humble (CycloneDDS) ── slam_toolbox ── /map
                 └─ /drone/lidar /scan /camera/down ───────────────────────────── ArUco detector
                                                                                  │
                                         presentation RViz2 ◄──── mission nodes ──┘
```

**Unified launcher:** `scripts/run_explore.sh` или `scripts/run_goto.sh` — поднимают `present.sh` (sim + SLAM + presentation RViz2), ждут `/map`, стартуют соответствующий mission-скрипт.

**Координаты:** `slam_toolbox` — ENU, PX4 setpoints — NED. Маппинг: `vN = vy_enu, vE = vx_enu, vD = -vz_enu`.

---

## Explore Mission

**Файл:** `scripts/explore_mission.py` (1506 строк)
**Алгоритм:** Yamauchi 1997 frontier-based exploration

### Pipeline планировщика

1. **Detect frontiers** — free-ячейки соседние с unknown в `/map`
2. **Cluster** — BFS, drop clusters < `min_cluster_cells`
3. **Score** — `size / (euclidean_dist + 1.5)` → баланс «перспективно vs близко»
4. **Plan** — A* 8-connected, inflated occupancy (3 cells = 15см), unknown traversable с ×3 cost penalty
5. **Smooth** — line-of-sight shortcutting
6. **Follow** — pure-pursuit + proportional obstacle avoidance по `/scan`
7. **Hysteresis** — цель удерживается до reached / unreachable / stuck / much-better
8. **Terminate** — 3 пустых цикла → A* до home → save map → hover

### Collision avoidance hardening (2026-04-15)

| Параметр | Было | Стало | Почему |
|----------|------|-------|--------|
| `collision_range` | 0.25 | 0.40м | Время среагировать на 0.25 м/с |
| `safety_near/far` | 0.5 / 1.5 | 0.7 / 2.0м | Раньше начать замедление |
| Repulsive force | 0.15 | 0.25 | Сильнее оттолкнуть от стены |
| `inflate_cells` | 2 | 3 | 15см safety margin в A* |
| Escape vector | always | check secondary obstacles (hover if blocked) | Не уходить в другую стену |

### Подтверждённый прогон (simple_room, 2026-04-15)

- 4 цели: 3 reached, 1 stuck-blacklisted
- min расстояние до стены: **0.74м**
- emergency collisions: **0**
- RTH home dist: **0.50м**
- map: 238×238, сохранена

---

## Goto Mission

**Файл:** `scripts/goto_mission.py` (1145 строк)
**User flow:** взлёт → клик `Publish Point` в RViz2 → дрон летит → клик «Doc-station» → RTH + precision-land.

### Переиспользование планировщика

`goto_mission.py` импортирует `inflate_occupancy, astar, smooth_path, clear_around, plan_progressive, path_min_clearance, world_to_grid, grid_to_world` из `explore_mission.py`. Одно поведение планирования = один баг чинится в одном месте.

### Progressive inflation (commit e6cbc8d)

Descent 8→5→3→1→0 ячеек с clearance validation. Если bottleneck < 0.40м — **блокируются и оригинал, и reroute**, чтобы A* нашёл действительно широкий альтернативный путь, а не зациклился через узкие gap'ы.

### Stuck detection

10с без прогресса → добавляем blocked zone → reroute.

### Follower

- Pure-pursuit, lookahead **1.5м**
- Replan каждые **3с**
- Скейлинг скорости у цели
- Emergency collision escape

### RTH через RViz2

Кастомный C++ plugin `src/navigation/rth_rviz_tool` → кнопка «Doc-station» на тулбаре → `std_msgs/Empty` на `/drone/goto/rth` → A*-путь до home + precision-landing.

### Precision Landing (ArUco)

- Детектор [[aruco_detector]] на `/drone/camera/down`, DICT_4X4_50 id=0
- PD-контроллер: **Kp=0.9, Kd=0.5**, lat cap 0.30 м/с
- **Continuous descent** — vertical speed ∝ lateral error (full descent при err=0, zero при err≥0.40м)
- NAV_LAND триггерится на **0.45м AGL** (PX4 offboard не идёт ниже 0.40м — anti-bump)
- Force-disarm (param2=21196) при AGL<0.15м стабильно 1.5с

**Результат:** lateral error на посадке **1.6см**, время ~10с (было ~70с до PD + continuous descent).

---

## Presentation Viewer

`scripts/present.sh` + `config/presentation.rviz` — единое RViz2-окно fullscreen для демо:
- Gazebo chase-camera (960×540, 20Hz, -3/-3/2.2м offset, pitch 0.45, yaw 0.785) bridged как ROS Image
- SLAM Map 3D view + LaserScan как **точки** (не лучи) + planned Path + goal marker + drone icon + fog-of-war
- Camera Down + Camera Forward

Gazebo GUI, triptych_viz, camera_viz и дефолтный RViz2 **подавлены** — одно окно на демо.

---

## Критичная инфраструктура

| Компонент | Назначение |
|-----------|-----------|
| `gt_to_px4_vio.py` | Sim-clock VIO injection в PX4 EKF (иначе всё отбрасывается, см. result.md 2026-04-08) |
| `gt_to_tf.py` | TF для slam_toolbox в featureless simple_room |
| `pc2_to_scan.py` | PointCloud2 → LaserScan (штатный MessageFilter не работает из-за TF lag) |
| `twist_mux` | safety (100) / barcode (50) / rack (30) / миссии через `/drone/safety/cmd_vel` |

---

## Связанные
- [[System Overview]]
- [[Loop 3 - Relocalization]]
- [[2026-04 Explore вместо Aisle-only]]
- [[px4_bridge]], [[lidar_preprocessor]]
- План: `PLAN_EXPLORE_AND_NAV.md`, итоговая фиксация: `result.md` (2026-04-18)
