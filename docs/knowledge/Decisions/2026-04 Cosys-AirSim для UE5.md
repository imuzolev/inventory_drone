---
date: "2026-04-20"
status: accepted
tags: [decision, simulator, ue5, phase0]
---

# Решение: Cosys-AirSim 5.2-v3.3 как симулятор для UE5-контура

## Контекст
После решения [[2026-03 Gazebo Harmonic вместо UE5]] Gazebo остаётся основной средой. Но пользователь ~2.5 месяца назад купил карту склада `factory.umap` в UE 5.2 — хочется задействовать её для визуально убедительной демонстрации и вторичного стенда. Нужен UE5-фреймворк, который:

- совместим с UE **5.2** (карта под этой версией, апгрейд проекта нетривиален)
- поддерживает PX4 SITL по MAVLink (у нас работающий PX4-стек в WSL)
- выдаёт 3D LiDAR и камеры в формате, близком к Gazebo-контракту (`x500_warehouse`)
- имеет хоть какую-то ROS 2 обёртку, чтобы переиспользовать наши ноды и миссии

## Рассмотренные варианты

### Вариант A: Microsoft AirSim (оригинал)
- **За:** самый зрелый, огромное комьюнити, проверенная интеграция с PX4
- **Против:** **archived** в 2022, не собирается на UE 5.2, никаких обновлений не будет

### Вариант B: Colosseum (форк AirSim)
- **За:** активный форк, ROS 2 обёртка
- **Против:** поддерживает только UE **5.6** — наша карта под 5.2, миграция карты рискованна

### Вариант C: Project AirSim (Microsoft, новый)
- **За:** чистая архитектура, python bindings
- **Против:** **ROS 1 only**, наш стек ROS 2 Humble → несовместимо

### Вариант D: Pegasus Simulator
- **За:** современный, high fidelity
- **Против:** Isaac Sim (Omniverse), не UE

### Вариант E: Cosys-AirSim 5.2-v3.3 ✓
- **За:** форк AirSim с официальной поддержкой UE 5.2 (ветка `5.2.1`, тег `5.2-v3.3`), PX4Multirotor MAVLink TCP, ROS 2 wrapper, precompiled plugin 295MB
- **Против:** мейнтейнер тестирует на ROS 2 **Iron** (не Humble), известные issues #129/#116 по PX4 Lockstep, GPU LiDAR не поддерживается для Multirotor

## Решение
Выбран **Cosys-AirSim 5.2-v3.3** (ветка `5.2.1`). Единственный вариант, удовлетворяющий все жёсткие требования (UE 5.2 + PX4 + ROS 2). Риски с Humble-совместимостью и Lockstep принимаются; fallback — свой Python MAVLink-мост, если ROS-обёртка не стартует.

## Последствия
- `Blocks.uproject` пересобран с Cosys-AirSim 5.2-v3.3 (51s exit 0)
- `settings.json` (контракт сенсоров) написан 1:1 с Gazebo x500_warehouse
- Gazebo-путь остаётся эталонным для CI; UE5 — вторая среда, не замена
- Появляются задачи Task 4-13 в `PLAN_UE5_MIGRATION.md` (PX4 bridge → ROS wrapper → remap → map → SLAM → E2E)
- Риск 1: если ROS 2 Humble не подружится — fallback на свой MAVLink-мост
- Риск 2: если Lockstep нестабильный — переключаемся в non-lockstep, документируем в `ue5/PROGRESS.md`
- Плагин и Blocks-проект держим в репо через Git LFS (см. [[2026-04 Blocks проект в git через LFS]])

## Связанные
- Контур: инфраструктура симуляции (все 3 контура запускаются поверх)
- Файлы: `ue5/FRAMEWORK_DECISION.md`, `PLAN_UE5_MIGRATION.md`, `ACTIVE_TASK.md`, `ue5/Blocks/settings.json`
- Superseded-partial: [[2026-03 Gazebo Harmonic вместо UE5]] (Gazebo остаётся основным, UE5 добавлен параллельно)
