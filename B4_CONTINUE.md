# B.4 — Тест watchdog (safety_rules.mdc RULE 2)

> Следующая задача из tasks.md: **B.4**
> Предыдущая сессия: B.3 завершена и переподтверждена (2026-03-20)

---

## Что сделано в предыдущей сессии (B.3 re-confirm)

**ERR-018 закрыт:** реализован `forward_on_wall_loss_sec` + `both_walls_lost_time_` таймер.
- Таймер dead-reckoning стартует **только** при полной потере обеих стен (не от `last_valid_wall_time_`)
- Параметр `forward_on_wall_loss_sec: 45.0` в `rack_follower_params.yaml`
- Runtime prогон b3_full_pass_run2: TF x=21.76m > 18m → коридор пройден полностью

**B.3 статус: [x] PASS** (tasks.md обновлён)

**Новое ограничение Phase 1:** после выхода из коридора дрон врезается в торцевую стену (нет exit-детектора). Phase 1 задача.

---

## Задача B.4 — Тест watchdog

**Контур:** Loop 2 (px4_bridge).

**Критерий приёмки (из tasks.md):**
> Убить rack_follower во время полёта (`kill` на PID)
> **Проверка:** px4_bridge переходит в hover (нулевые скорости), дрон зависает, не падает

**Как работает watchdog:**
- `px4_bridge_node.cpp` строки 141–160: если нет `cmd_vel` >200мс → `publish_hover_setpoint()` (velocity=[0,0,0])
- Лог ожидаемый: `Watchdog: no cmd_vel for Xms — publishing hover setpoint`
- Статус px4_bridge при этом: `DEGRADED` (armed, но нет команд)

**Важно — проверить offboard ownership (из ИНСТРУКЦИИ):**
Только `px4_bridge_node` должен публиковать в `/fmu/in/offboard_control_mode` и `/fmu/in/trajectory_setpoint`.
Убедиться что `offboard_takeoff_via_twist_mux.py` уже завершился до начала теста.

---

## Шаги для B.4

1. Запустить симуляцию: `bash /mnt/c/CORTEXIS/Drone_new_method/scripts/launch_sim.sh` (блокирует, запустить в фоне)
2. Запустить Loop2: `ros2 launch drone_bringup loop2.launch.py`
3. Взлететь: `python3 scripts/offboard_takeoff_via_twist_mux.py --use-bridge --target-alt 1.5 --settle-sec 10`
4. Дождаться: rack_follower начал следование (видны `lateral_error` в топике)
5. Убить rack_follower: `kill -9 <PID>` (PID виден в `ps aux | grep rack_follower`)
6. Наблюдать:
   - `ros2 topic echo /drone/control/px4_bridge/status` → должен стать `DEGRADED`
   - `ros2 topic echo /fmu/in/trajectory_setpoint` → velocity [0,0,0]
   - Дрон должен зависнуть, не падать (TF.z остаётся ~1.5м)
7. Подождать 10–30 секунд, убедиться что дрон держит высоту
8. Записать runtime evidence (скриншот топиков или лог)

---

## Ключевые файлы

| Файл | Назначение |
|------|-----------|
| `src/control/px4_bridge/src/px4_bridge_node.cpp` L141–160 | watchdog логика |
| `src/control/rack_follower/src/rack_follower_node.cpp` | нода для убийства |
| `scripts/offboard_takeoff_via_twist_mux.py` | взлёт с --use-bridge |
| `scripts/launch_sim.sh` | полный запуск симуляции |

## Команды запуска

```bash
# WSL
wsl -d Ubuntu-22.04 -u imuzolev -- bash /mnt/c/CORTEXIS/Drone_new_method/scripts/launch_sim.sh

# После ~30с — Loop2
wsl -d Ubuntu-22.04 -u imuzolev -- bash -lc "source /opt/ros/humble/setup.bash; source /mnt/c/CORTEXIS/Drone_new_method/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; ros2 launch drone_bringup loop2.launch.py"

# После Loop2 — взлёт
wsl -d Ubuntu-22.04 -u imuzolev -- bash -lc "source /opt/ros/humble/setup.bash; source /mnt/c/CORTEXIS/Drone_new_method/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; python3 /mnt/c/CORTEXIS/Drone_new_method/scripts/offboard_takeoff_via_twist_mux.py --use-bridge --target-alt 1.5 --settle-sec 10 --command-timeout-sec 30"

# Убить rack_follower
wsl -d Ubuntu-22.04 -u imuzolev -- bash -lc "kill -9 \$(ps aux | grep rack_follower_node | grep -v grep | awk '{print \$2}')"

# Мониторить статус px4_bridge
wsl -d Ubuntu-22.04 -u imuzolev -- bash -lc "source /opt/ros/humble/setup.bash; source /mnt/c/CORTEXIS/Drone_new_method/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; ros2 topic echo /drone/control/px4_bridge/status"

# Мониторить позицию дрона (должна не падать)
wsl -d Ubuntu-22.04 -u imuzolev -- bash -lc "source /opt/ros/humble/setup.bash; source /mnt/c/CORTEXIS/Drone_new_method/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; timeout 6 ros2 topic echo /tf --once 2>/dev/null | grep -A6 'child_frame_id: base_link' | grep 'z:'"
```

## Текущий статус модулей

| Модуль | Статус |
|--------|--------|
| lidar_preprocessor | ✅ собран, работает |
| rack_follower | ✅ собран (с forward_on_wall_loss_sec) |
| px4_bridge | ✅ собран |
| twist_mux_config | ✅ собран |
| drone_bringup loop2.launch.py | ✅ работает |

## WSL доступ

- Дистрибутив: Ubuntu-22.04, логин: imuzolev, пароль: 1111
- Корень проекта в WSL: `/mnt/c/CORTEXIS/Drone_new_method`
- Display для WSLg: `DISPLAY=:0`, `WAYLAND_DISPLAY=/mnt/wslg/runtime-dir/wayland-0`
