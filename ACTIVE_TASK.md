# ACTIVE TASK: Презентационный режим — все баги viewer'а исправлены

## Статус: DONE — 2026-04-16

Все 3 бага presentation viewer'а решены и проверены в Gazebo.

---

## Контекст

Presentation viewer (`scripts/presentation_viewer.py`) — OpenCV-окно с 5 панелями для демо:
```
+------------------+------------------+--------------------------+
|  Gazebo Scene    |  Known Map       |                          |
|  (chase camera)  |  (click to nav)  |       SLAM Map           |
|                  |  [DOC] button    |   (occupancy + lidar)    |
+------------------+------------------+                          |
|  Camera - Down   |  Camera - Left   |                          |
|                  |                  |                          |
+------------------+------------------+--------------------------+
```

**Запуск:** `bash scripts/run_goto.sh simple_room`

---

## РЕШЕНО: BUG-1 — Frozen panels в presentation_viewer

### Что было
Из 5 панелей обновлялись только Camera Down и Camera Left. Остальные 3 (Gazebo Scene, Known Map, SLAM Map) застывали на первом кадре.

### Корневая причина
`rclpy.spin_once(timeout_sec=0)` не обрабатывает все коллбэки. 20 вызовов за ~0.1мс, потом 33мс блокировки в waitKey → большинство сообщений от медленных топиков пропускалось.

### Решение
Explicit `SingleThreadedExecutor` с `spin_once(timeout_sec=0.001)` в 20ms бюджете + QoS split (RELIABLE для map/slam, BEST_EFFORT для камер Gazebo) + `.copy()` в `_image_cb`.

---

## РЕШЕНО: BUG-2 — SLAM Map occupancy grid + LiDAR лучи

### Что было
SLAM Map панель пустая — occupancy grid не рисовался, LiDAR показывал только точки.

### Решение
1. `_render_grid()` — off-by-one при вертикальном flip. Фикс: `np.flip(patch, axis=0).copy()`.
2. `_render_scan()` — `cv2.circle` заменён на `cv2.line` (лучи от дрона до hit points).

---

## РЕШЕНО: BUG-3 — Chase camera замирает через ~24с

### Что было
Панель "Gazebo Scene" получала ~120 кадров за первые ~24с, потом намертво останавливалась.

### Корневая причина: Gazebo rendering budget starvation
Chase камера была 960x540@20fps, а down/side — 320x240@15fps. Gazebo исчерпывал rendering budget и прекращал рендеринг тяжёлой камеры (точно та же проблема, что ранее была с side на 640x480).

Дополнительный фактор: GUI killer loop (`pkill -9 -f 'gz sim -g'` каждые 0.5с) дестабилизировал rendering pipeline.

### Решение
1. **`simulation/models/x500_warehouse/model.sdf`** — chase: 960x540@20fps → 320x240@15fps.
2. **`scripts/present.sh`** — GUI killer → `export HEADLESS=1` (GUI не стартует вообще).
3. **`scripts/presentation_viewer.py`** — убрана диагностика (cleanup).
4. **`scripts/diag_topic_hz.py`** — удалён.

### Верификация (2026-04-16)
```
chase: 12.7 Hz стабильно спустя 50+ секунд (ранее: 0 Hz после 24с)
down:  ~13 Hz
side:  ~13 Hz
map:   ~5-10 Hz
slam:  ~5-10 Hz
```
Дрон выполнил полный цикл goto + RTH + precision landing — все 5 панелей обновлялись непрерывно.

---

## Изменённые файлы (закоммичено)

| Файл | Что изменено |
|------|-------------|
| `scripts/presentation_viewer.py` | Executor-based main loop, QoS split, .copy(), cleanup диагностики |
| `scripts/slam_map_view.py` | Occupancy grid flip fix, LiDAR rays вместо dots |
| `scripts/present.sh` | HEADLESS=1 вместо GUI killer |
| `simulation/models/x500_warehouse/model.sdf` | Chase camera 320x240@15fps |
| `scripts/known_map_view.py` | Мелкие правки |
| `config/presentation.rviz` | Обновлён layout |

---

## Справочная информация

**Запуск:** `bash scripts/run_goto.sh simple_room`
(present.sh → HEADLESS Gazebo + PX4 + SLAM + known_map_view + slam_map_view + viewer, затем goto_mission.py)
