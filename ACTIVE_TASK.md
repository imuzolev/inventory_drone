# ACTIVE TASK: Goto mission — возврат на док после достижения цели

## Статус: OPEN — 2026-04-15

## Что уже сделано (DONE — закоммичено этим шагом)

### 2026-04-15 — Goto point: A* + obstacle avoidance
`scripts/goto_mission.py` расширен до полноценного планировщика:
- Подписки на `/map` (OccupancyGrid, RELIABLE+TRANSIENT_LOCAL) и `/scan`
  (LaserScan, BEST_EFFORT+VOLATILE).
- Импорт planning-утилит из `explore_mission.py`: `inflate_occupancy`,
  `clear_around`, `world_to_grid`, `grid_to_world`, `astar`, `smooth_path` —
  без копипаста, прямой reuse.
- Скопированы (с идентичными параметрами) `_compute_obstacle_velocity` и
  `_trigger_collision_escape` + фильтр chassis-лучей.
- Плановая логика:
  - при новом goal: inflate (radius=3) → `clear_around` вокруг start **и**
    goal → A* → smooth → fallback без инфляции;
  - если A* вернул None — **red marker** `/drone/goto/goal_marker`, лог
    `goal unreachable`, сброс goal, hover;
  - если `/map` ещё не пришла — fallback `flying direct` (текущее поведение
    базовой версии).
- Pure-pursuit follower (lookahead=1.5м), replan каждые 3с, scaling скорости
  у цели, emergency-escape с collision recovery overriding.
- Публикация `nav_msgs/Path` на `/drone/goto/path` (TRANSIENT_LOCAL) —
  зелёная линия в RViz2.
- Маркер: жёлтый (активен) → зелёный (dist<0.20) / красный (unreachable).

`config/explore_viz.rviz` — добавлены displays **Goto Path** (`/drone/goto/path`)
и **Goto Goal Marker** (`/drone/goto/goal_marker`).

**Проверено в Gazebo (simple_room):** T1/T2/T3 запущены, дрон взлетел в
(3,3) на 1.0м, клик в RViz2 `Publish Point` → A*-путь → дрон долетает.

---

## Следующий шаг — возврат на док

После достижения цели дрон должен **вернуться на док** (позицию старта /
ArUco-маркер) и выполнить precision-landing.

### Что нужно сделать
1. **Запомнить home** — при takeoff зафиксировать позицию `(x, y, z, yaw)`
   в `self._home` (как в `explore_mission.py:345, 455-456, 671-672`).
2. **После достижения goal** — когда `dist < self._reach_tol`:
   - hover 2–3 секунды (визуальное подтверждение цели),
   - спланировать A* до `home`,
   - следовать по пути с тем же pure-pursuit + obstacle avoidance,
   - по приходу домой — precision-land.
3. **Precision-land** — переиспользовать `_precision_land()` из
   `explore_mission.py:1103+`. Требует:
   - подписка на `/drone/perception/aruco/pose` (PoseStamped) и
     `/drone/perception/aruco/detected` (Bool);
   - параметры `_pland_*` (см. `explore_mission.py:348-362`);
   - вызов `_aruco_in_base_link()`;
   - hand-off в PX4 `NAV_LAND` на высоте 0.45м.
4. **Опционально — параметр `--no-return`** чтобы отключать авто-возврат
   (для отладки / демо, где оператор хочет кликнуть вторую цель).

### Рекомендуемая архитектура
```
GotoMission
  __init__: + home, + aruco subs, + _pland_* params
  _planner_loop:
    takeoff
    while ok:
      wait for new goal
      plan & follow A* to goal
      hover 2s
      plan & follow A* to home      ← новое
      precision_land                ← новое (finish mission OR hover+wait)
```

### Границы
- **НЕ** трогать `explore_mission.py` — работает для своей задачи.
- **НЕ** вводить Nav2.
- Если `home` потерян (TF пропал) — лог `no home, skipping RTH`, hover.
- Yaw по-прежнему не контролируется.

### Definition of Done (для следующего таска)
1. T1/T2/T3 как раньше.
2. Клик цели в свободной зоне → дрон летит → 2с hover → летит домой по
   A* (в RViz2 видна новая зелёная линия пути home) → precision-land на
   ArUco-доке → DISARM.
3. Клик цели **unreachable** — поведение прежнее (red marker, hover, нет
   возврата).
4. Коммит: `goto_mission: RTH + precision land after goal reached`.

### Референс
- `scripts/explore_mission.py:1011` (`_return_home`) — A* + pure-pursuit
  до home, уже с obstacle avoidance.
- `scripts/explore_mission.py:1103+` (`_precision_land`, `_aruco_in_base_link`)
  — готовый PD-контроллер + descent + NAV_LAND trigger.

---

## Диагностика / типичные грабли

- **ArUco pose frame** — публикуется в camera_optical_frame, транcформ в
  `base_link` через `tf_buffer.lookup_transform`. Если нет TF —
  `_aruco_in_base_link()` вернёт None и precision-land перейдёт в climb+hover.
- **PX4 offboard refuses to descend below ~0.40м** (anti-bump) — поэтому
  в `explore_mission.py` trigger NAV_LAND на 0.45м, а не 0.30м.
- **home не инициализирован** — если TF map→base_link не пришёл до старта
  планировщика, `self._home = None`. Для goto сценария это важнее, чем для
  explore: пользователь может кликнуть ДО того как мы увидим свою позицию.
  Проверить `self._home is not None` перед RTH.

---

## Где смотреть

- `scripts/goto_mission.py` — текущая реализация с A* (HEAD).
- `scripts/explore_mission.py:1011, 1103+` — эталон RTH + precision-land.
- `config/explore_viz.rviz` — RViz config с Goto Path + Goto Goal Marker.

---

## История (для контекста, не трогать)

### 2026-04-15 — Goto A* + obstacle avoidance (HEAD)
- `scripts/goto_mission.py`: A* (inflation=3, unknown_penalty=2.0) +
  pure-pursuit (lookahead=1.5) + reactive LiDAR avoidance + replan 3с.
- `nav_msgs/Path` на `/drone/goto/path`, маркер green/red/yellow.
- `config/explore_viz.rviz`: +Goto Path, +Goto Goal Marker.
- Проверено в Gazebo simple_room.

### 2026-04-15 — Goto point basic
- Базовая версия с прямым P-controller, без планирования — замещена.

### 2026-04-15 — Precision-land + auto-disarm (`5fc70e2`)
- PD-контроллер, continuous descent, NAV_LAND на 0.45м, force-DISARM.
- Замер: precision-land + disarm = 9.5с.

### 2026-04-15 — Gazebo GUI freeze fix (`e95ca66`)
- Убраны software-render переменные, WSLg даёт hardware GL.

### 2026-04-15 — ArUco precision landing initial (`ffc72a8`)
- Симлинк simple_room.sdf, `gt_world_publisher.py`, пост-LAND фикс.

### Раньше
- Phase 0 pivot: collision-free exploration stack (`3760ee5`, `bb202d2`).
- Unified sim dashboard (`7b8083b`).
- Phase D mission launch, KPI/trajectory tooling (`7451b66`).
