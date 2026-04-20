# Map Inventory — Blocks project с картой factory

## Источник

- Путь: `C:\Users\Иван\Documents\Unreal Projects\Blocks\`
- `.uproject` версия: **UE 5.2** (`"EngineAssociation": "5.2"`)
- Исходник: `Blocks.zip` лежит рядом в `Unreal Projects/`

## Контекст от пользователя

Проект — legacy предыдущего подхода (чистый UE+AirSim), которым пользователь занимался и зашёл в тупик. После этого переключился на текущий Gazebo-стек (PX4 SITL + ROS 2 + SLAM + миссии). Ценные артефакты — **карта `factory.umap` и ассеты `warehouse/`**. Всё остальное (плагин, settings, BACKUP) — заменяемо. Текущая задача: поверх рабочего Gazebo-стека поставить UE 5.2 как **рендерер**, используя `factory.umap`.

## Целевая карта

- Файл: `Content/warehouse/maps/factory.umap` (13 КБ — контейнер уровня, ссылается на меши в `warehouse/meshes/`)
- Дополнительно: `Content/warehouse/maps/assets_map.umap` (витрина ассетов)
- Также в проекте есть стандартные `Content/BlocksMap.umap` и `Content/GISMap.umap` — не цель.

**Пользователь явно выбрал `factory.umap` как рабочую карту.**

## Ассеты склада (`Content/warehouse/`)

**Меши** (`meshes/`):
- Стеллажи: `SM_shelf_01` … `SM_shelf_05`
- Коробки: `SM_box_01` … `SM_box_08`
- Вспомогательное: `SM_wooden_pallet`, `SM_forklift`, `SM_build`, `SM_roof`, `SM_lamp`

**Блупринты** (`actors/`): `BP_lamp`, `BP_shelf_1`, `BP_shelf_2`

**Материалы**: `materials/M_boxes/`, `materials/M_other/`
**Текстуры**: `textures/`

**Итог:** это реалистичный склад с полками, паллетами, коробками и погрузчиком — богаче и красивее нашего `warehouse_phase0.sdf` (18×2.8м коридор). Точные размеры **нужно померить в UE Editor при Task 3** (открыть уровень, посмотреть bounding box).

## Состояние AirSim-интеграции

**⚠️ Проект уже содержит AirSim-плагин**, но **НЕ тот**, что выбран в Task 1.

- Текущий плагин: `Plugins/AirSim/AirSim.uplugin` — **Microsoft AirSim v1.8.1** (archived upstream, см. `FRAMEWORK_DECISION.md`).
- Есть `Binaries/Win64/` — плагин собран под UE 5.2 (видимо, private build).
- `settings.json` настроен под **SimpleFlight** (не PX4!) с **16-канальным** LiDAR — это не то, что нам надо (наш Gazebo x500 = 32 канала, PX4 bridge).
- Есть `ProjectAirSim_BACKUP/` (`ProjectAirSim.uplugin`) — следы предыдущих экспериментов с Microsoft Project AirSim.
- Есть `projectairsim_server.log` от 2026-02-07.

## Коллизии и освещение

- **Не проверено** — требует запуска UE Editor (будет сделано в рамках Task 3).
- Наличие BP_shelf_* (Blueprints) — хороший знак, обычно они содержат настроенные collision primitives.
- Лампы (`BP_lamp`, `SM_lamp`) есть → источники света в сцене должны быть, но статические/динамические — неизвестно до запуска.

## Скриншоты

- **Не сделаны** — требуют запуска UE Editor (перенесены в Task 3).
- Каталог `ue5/map_screenshots/` зарезервирован, пока пустой.

## Решения, которые нужно принять (ЭСКАЛАЦИЯ пользователю)

**Q1. Замена AirSim-плагина.** В проекте Microsoft AirSim v1.8.1, мы решили в Task 1 ставить **Cosys-AirSim 5.2-v3.3**. Варианты:
  - **(A)** Удалить `Plugins/AirSim/` и `ProjectAirSim_BACKUP/`, установить Cosys-AirSim по плану → чистый путь.
  - **(B)** Сохранить текущий Microsoft AirSim (раз он собран и работает) → отказ от Task 1 решения, но риски: archived upstream, LiDAR 16 каналов, SimpleFlight вместо PX4, нет официального ROS 2 wrapper.
  - **Рекомендация: A** — Cosys-AirSim обеспечивает PX4 + ROS 2 + поддерживается; текущий Microsoft плагин всё равно не даёт полный стек.

**Q2. Размеры карты factory.** Нужно открыть в UE и померить bounding box. Наш `explore_mission.py` и SLAM настроены на склады 10–30м. Если `factory` заметно больше/меньше — возможны адаптации.

## Гейт Task 2

- [x] Путь к карте подтверждён
- [x] UE 5.2 версия подтверждена (совпадает с целью Task 1)
- [x] Инвентаризация ассетов сделана
- [ ] Размеры карты — ОТЛОЖЕНО до Task 3 (требует UE Editor)
- [ ] Коллизии — ОТЛОЖЕНО до Task 3
- [ ] Скриншоты — ОТЛОЖЕНО до Task 3
- [!] **Решение по Q1 (замена AirSim-плагина) — ждёт пользователя.**
