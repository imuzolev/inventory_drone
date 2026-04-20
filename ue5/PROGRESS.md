# UE5 Migration — Progress Tracker

> Обновляется после каждого gate. Формат статусов: `[ ]` — не начата, `[~]` — в работе, `[x]` — DONE (gate пройден), `[!]` — заблокировано (ждёт пользователя или upstream).
>
> См. `PLAN_UE5_MIGRATION.md` — детальные критерии приёмки по каждой задаче.

---

## Статусы

- [x] **Task 0** — Подготовка ветки и бэкап
  - Ветка `ue5-migration` создана, `ue5/` инициализирован
  - Commit `50f2158`, tag `ue5-task00-done`

- [x] **Task 1** — Выбор фреймворка UE5 ↔ PX4/ROS 2
  - Выбран **Cosys-AirSim**, tag `5.2-v3.3` (ветка `5.2.1`)
  - Альтернативы (Project AirSim, Colosseum, MS AirSim, Pegasus) отклонены
  - Детали: `ue5/FRAMEWORK_DECISION.md`
  - Commit `5590f26`, tag `ue5-task01-done`

- [x] **Task 2** — Инвентаризация карты склада (частично — скриншоты на Task 3 gate)
  - Целевая карта: `Content/warehouse/maps/factory.umap` в UE 5.2 проекте
  - Детали: `ue5/MAP_INVENTORY.md`
  - Commit `9eac52c`, tag `ue5-task02-done`

- [x] **Task 3** — Установка UE 5.2 + Cosys-AirSim, сборка тестового Blocks
  - ✅ Legacy Microsoft AirSim + ProjectAirSim удалены; .uplugin манифесты в `ue5/legacy_backup/`
  - ✅ Blocks перемещён в `ue5/Blocks/` (с 6.9 GB до 1.8 GB, LFS tracking через `.gitattributes`)
  - ✅ Cosys-AirSim 5.2.1 склонирован в `ue5/Cosys-AirSim/` (gitignored; нужен для ROS 2 wrapper источников на Task 5)
  - ✅ Precompiled plugin `AirSim_plugin_Windows_52_33` (295 MB zip) распакован в `ue5/Blocks/Plugins/AirSim/` (969 MB без .pdb)
  - ✅ `settings.json` переписан под PX4Multirotor + 32ch LiDAR + 2 камеры (соответствует x500_warehouse контракту). Notes: `ue5/Blocks/SETTINGS_NOTES.md`
  - ✅ `BlocksEditor` успешно пересобран с Cosys-AirSim за 51 сек (`UnrealEditor-AirSim.dll` готов)
  - ✅ **Sanity-gate пройден** через Python API (`ue5/scripts/ue5_simpleflight_smoke.py`): takeoff → z=2.26m, forward 1 m/s × 3s → x=2.12m, land, disarm. SimpleFlight + Cosys-AirSim API (TCP 41451) работают.
  - ⚠️ Gotcha: старый `settings.json` был в `C:/Program Files/Epic Games/UE_5.2/Engine/Binaries/Win64/` (SettingsVersion 1.2) — AirSim подхватывал его раньше нашего. Забэкаплен и убран. `Documents/AirSim/settings.json` синхронизирован с `ue5/Blocks/settings.json` (PX4Multirotor).
  - Commits `bb5db0e` (setup) + `2c15a1f` (progress) + финальный task03-done commit, tag `ue5-task03-done`
- [x] **Task 4** — PX4 SITL + AirSim bridge (WSL ↔ Windows)
  - ✅ WSL2 mirrored networking активирован (`C:/Users/Иван/.wslconfig` → `networkingMode=mirrored`, `hostAddressLoopback=true`). Bidirectional 127.0.0.1 проверен в обе стороны (Windows→WSL и WSL→Windows).
  - ✅ `ue5/scripts/ue5_px4_sitl.sh` — запускает PX4 SITL (`make px4_sitl_default none_iris`) c `PX4_SIM_HOSTNAME=localhost`. Убивает предыдущие SITL перед стартом.
  - ✅ `ue5/scripts/ue5_task04_gate.py` — 60s watchdog через AirSim Python API (z drift / velocity / NaN / disconnect).
  - ✅ **Gate пройден:** UE (game mode) + PX4 SITL через tmux → `Simulator connected on TCP port 4560` → `commander takeoff` → дрон поднялся на 2.55 m (NED z=-2.55). `listener vehicle_local_position`: `xy_valid/z_valid/v_xy_valid/v_z_valid=True`, `dist_bottom=2.59m`. 60s hover: z drift 0.140m (бюджет 1.5), |v|max 0.083 m/s (бюджет 1.0).
  - ⚠️ Gotcha: PX4 `make ... none_iris` создаёт интерактивный `pxh>` shell → запускать через tmux, команды отправлять `tmux send-keys -t px4 'commander takeoff' Enter`. FIFO stdin не работает (EOF закрывает make).
  - ⚠️ Gotcha: параметр `COM_OBL_ACT` удалён из `settings.json` и `Documents/AirSim/settings.json` — PX4 не знает о нём, в логах был `ERROR [mavlink] Unknown param name: COM_OBL_ACT`. Функционально не влиял, но шумел.
  - Tag: `ue5-task04-done`
- [ ] **Task 5** — AirSim ROS 2 wrapper (топики + TF)
- [ ] **Task 6** — Topic & frame remapping (КРИТИЧНО)
- [ ] **Task 7** — Импорт купленной карты в AirSim-проект
- [ ] **Task 8** — SLAM (slam_toolbox / FAST-LIO2) поверх UE5
- [ ] **Task 9** — `scripts/ue5_run_explore.sh` + `ue5_run_goto.sh` + `ue5_present.sh`
- [ ] **Task 10** — End-to-end EXPLORE миссия в UE5
- [ ] **Task 11** — End-to-end GOTO миссия в UE5
- [ ] **Task 12** — Бенчмарк UE5 vs Gazebo + решение пользователя
- [ ] **Task 13** — Документация и хэндовер

---

## Открытые gate-вопросы пользователю

| # | Задача | Вопрос | Статус |
|---|---|---|---|
| G1 | Task 1 | UE 5.2.1 — совместима ли купленная карта? | Пользователь попросил проверить при Task 2 |
| G2 | Task 1 | Путь к карте | `C:\Users\Иван\Documents\Unreal Projects\Blocks` |
| G3 | Task 1 | Готов ли к ресайзу LiDAR если тормозит? | «По факту будем смотреть» |

---

## Риски в активном отслеживании

1. **ROS 2 Humble vs Iron** — Cosys-AirSim официально тестирует Iron. Smoke-test на Task 5.
2. **CPU LiDAR** — GPU LiDAR не поддерживается для Multirotor. Нагрузка CPU на Task 6.
3. **PX4 Lockstep / TCP bind** — открытые issues. Проверится на Task 4.
