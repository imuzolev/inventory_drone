# ACTIVE TASK: RTH-команда + RViz2 toolbar button "Doc-station"

## Статус: DONE — 2026-04-15

End-to-end проверено в Gazebo (simple_room). Осталось: коммит + пуш.

---

## Что сделано

### Новый пакет `src/navigation/rth_rviz_tool/` (C++ RViz2 Tool plugin)

Кнопка **Doc-station** на тулбаре RViz2 рядом с Publish Point. Один клик →
публикация `std_msgs/Empty` в `/drone/goto/rth` → авто-возврат к Interact
(momentary push-button, не mode switch).

Файлы:
- `package.xml` — зависимости rviz_common, std_msgs, pluginlib, qtbase5-dev
- `CMakeLists.txt` — ament_cmake + AUTOMOC + `pluginlib_export_plugin_description_file(rviz_common ...)`
- `plugin_description.xml` — class `rth_rviz_tool/DocStationRthTool`, base `rviz_common::Tool`
- `include/rth_rviz_tool/rth_tool.hpp` — заголовок, `Q_OBJECT`
- `src/rth_tool.cpp` — `onInitialize` берёт ноду через `context_->getRosNodeAbstraction()`,
  создаёт паблишер `/drone/goto/rth` (QoS RELIABLE, depth=1). `activate()`
  публикует Empty + `tm->setCurrentTool(tm->getDefaultTool())` — кнопка
  возвращается в default (не остаётся в «режиме Doc-station»).

Shortcut: `h`.

### `scripts/goto_mission.py`

Убраны:
- Импорты `InteractiveMarker/Control/Feedback`, `InteractiveMarkerServer`
- `self._im_server`, `self._im_placed`
- Методы `_place_doc_station_button`, `_doc_station_feedback`
- Вызов `_place_doc_station_button(...)` в `_planner_loop`

Оставлены (это и есть приёмник сигнала кнопки):
- Подписка `/drone/goto/rth` → `_rth_cb` → `self._rth_requested = True`
- State machine IDLE/GOTO/RTH/LANDING
- Precision-land + DISARM + `rclpy.shutdown()`

### `config/explore_viz.rviz`

- Убран display `rviz_default_plugins/InteractiveMarkers` (namespace
  `/doc_station` больше не публикуется)
- В `Tools:` добавлены:
  - `rviz_default_plugins/PublishPoint` (явно, чтоб гарантированно был в
    тулбаре) → `/clicked_point` с `Single click: true`
  - `rth_rviz_tool/DocStationRthTool` — кнопка "Doc-station"
- `Interact` и `MoveCamera` остались

---

## E2E тест в Gazebo (simple_room) — 2026-04-15 12:57 MSK

Последовательность в логе T3 `/tmp/t3_goto.log` (sim-time):

```
home snapshot: (+3.09,+3.22) yaw=-0.1° — click Doc-station toolbar button in RViz2 to RTH
Takeoff complete. Current altitude: 1.00 m.

new goal #1 from /clicked_point: (+1.73, +3.95)
... goto #1 ... goal reached (dist=0.19m). Hovering.

new goal #2 from /clicked_point: (-1.16, -1.72)
... goto #2 ... (drone пролетел через (+1.65,-1.58))

[Клик кнопки Doc-station на тулбаре RViz2]
→ RTH engaged → home=(+3.09,+3.22)
→ A*-путь с обходом препятствий: (+1.65,-1.58) → (+2.90,+1.13) → (+3.04,+2.86)
→ RTH arrival at home (dist=0.20m) → precision-land
→ pland agl=1.18 ... 0.44 → VEHICLE_CMD_NAV_LAND
→ touchdown — sending DISARM
→ mission complete: drone disarmed
→ RTH complete, landed on dock. Exiting.
```

Exit rc=0. Все пункты Definition of Done выполнены.

---

## История

### 2026-04-15 — RTH + Doc-station toolbar button (DONE, готово к коммиту)
- `src/navigation/rth_rviz_tool/` — новый C++ RViz2 Tool plugin.
- `scripts/goto_mission.py` — убран InteractiveMarker, оставлен `/drone/goto/rth` sub.
- `config/explore_viz.rviz` — убран IM display, добавлены PublishPoint +
  DocStationRthTool в Tools.
- E2E тест: takeoff → 2×goto → клик тулбар-кнопки → A*-RTH с обходом
  препятствий → precision-land → DISARM → rc=0.

### 2026-04-15 — Goto A* + obstacle avoidance (`361b4fe`)
### 2026-04-15 — Precision-land + auto-disarm (`5fc70e2`)
### 2026-04-15 — Gazebo GUI freeze fix (`e95ca66`)
### 2026-04-15 — ArUco precision landing initial (`ffc72a8`)
### Раньше
- Phase 0 pivot: collision-free exploration stack (`3760ee5`, `bb202d2`).
- Unified sim dashboard (`7b8083b`).
- Phase D mission launch, KPI/trajectory tooling (`7451b66`).
