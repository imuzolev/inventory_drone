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

- [~] **Task 2** — Инвентаризация карты склада
  - Путь: `C:\Users\Иван\Documents\Unreal Projects\Blocks`, карта — `Content/warehouse/maps/factory.umap`
  - UE 5.2 подтверждено, ассеты склада (стеллажи/коробки/паллеты/погрузчик) на месте
  - Контекст: проект — legacy прошлого UE-подхода; ценное — карта + ассеты, плагин и settings заменяемы
  - Детали: `ue5/MAP_INVENTORY.md`
  - ⚠️ Отложено до Task 3 (требует UE Editor): размеры уровня, коллизии, скриншоты
  - ⚠️ Открытый вопрос пользователю: замена Microsoft AirSim v1.8.1 → Cosys-AirSim 5.2-v3.3

- [ ] **Task 3** — Установка UE 5.2 + Cosys-AirSim, сборка тестового Blocks
- [ ] **Task 4** — PX4 SITL + AirSim bridge (WSL ↔ Windows)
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
