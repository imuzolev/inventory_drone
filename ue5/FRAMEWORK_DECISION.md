# UE5 Framework Decision

> Дата решения: 2026-04-20
> Автор исследования: Claude (Opus 4.7)
> Контекст: миграция `Drone_new_method` с Gazebo Harmonic на Unreal Engine 5.2 + AirSim-подобный фреймворк.
> Жёсткие требования: UE **5.2** (куплена карта склада в `Content/Blocks/`), PX4 v1.14 SITL (WSL2), ROS 2 Humble (WSL2), 3D LiDAR аналог Livox Mid-360 (~32 ch × 720 samples @ 10 Hz).

---

## Кандидаты

### Cosys-AirSim

- Репо: https://github.com/Cosys-Lab/Cosys-AirSim
- Лицензия: Other (AirSim-lineage MIT-compatible)
- Stars / Forks: **349 / 118**
- Последний коммит в `main` (UE 5.5): **2026-03-18**
- Последний коммит в `5.2.1` (LTS branch): **2026-01-14** (SHA `29cee2f1df14f61a0af84fa78c7cd24893facdab`)
- Open issues: **51**
- Архивирован: нет

**Поддерживаемые UE:**
Cosys-AirSim **явно поддерживает UE 5.2.1 как LTS ветку** наряду с 5.5 (main), 5.3.2, 5.4.
Цитата из README.md: "This main branch is for the latest supported Unreal Version v5.5, maintained for support" / "Unreal 5.2.1 is also available for long term support builds" (источник: https://cosys-lab.github.io/Cosys-AirSim/).
Ветки в репо: `5.2.1`, `5.2.1dev`, `5.3.2`, `5.4`, `5.5dev`, `5.6dev`, `5.7pdev`, `main`.
Tag `5.2-v3.3` выпущен **2025-04-16** (Release: "Cosys-AirSim v3.3 for Unreal v5.2.1" — "This is the 3.3 release of the Cosys-AirSim plugin, meant for Unreal Engine 5.2.1, which is a longterm support version"). В релизе — precompiled plugin для Windows (VS2022) и Linux (Ubuntu 22.04), Blocks editor project, packaged builds, Python/Matlab API, ROS workspace.

**PX4 поддержка:**
Да — PX4 HITL/SITL полностью интегрирован через TCP (4560) + UDP MAVLink (14540/14550/14570/14580), Lockstep mode, отдельный гайд для WSL 2 (`px4_sitl_wsl2`). Требуется PX4 ≥ v1.12.0-beta1 для remote IP connectivity; v1.14 покрывается.
Источник: https://cosys-lab.github.io/Cosys-AirSim/px4_sitl/ и https://cosys-lab.github.io/Cosys-AirSim/px4_sitl_wsl2/.
**Открытые issues по PX4 (смотреть при интеграции):** #129 (Lockstep sync), #116 (TCP bind error 98). Один закрыт в марте 2026 (#130).

**ROS 2 поддержка:**
Да — есть `airsim_ros_pkgs` (`ament_cmake`, `format="3"`, C++ нода), плюс экспериментальная ветка `fix/ros2-jazzy`.
Официально документирован **ROS 2 Iron на Ubuntu 22.04** (`docs/ros_cplusplus.md`: "The following was tested on Ubuntu 22.04 with ROS2 Iron"). **Humble явно не тестируется maintainer'ом**, но: (а) пакет использует стандартные deps (`rclcpp`, `tf2`, `sensor_msgs`, `pcl_conversions`, `mavros_msgs`) без distro-specific API, (б) Iron и Humble — оба на 22.04 с совместимым ABI, (в) issue #132 (апр 2026) обсуждает PID frame-mismatch в ROS 2 wrapper без упоминания distro-specific багов. Риск сборки под Humble — **низкий, но есть**.

**LiDAR:**
Два типа сенсоров:
- **CPU LiDAR** (`NumberOfChannels`, `MeasurementsPerCycle`, `RotationsPerSecond`, `HorizontalFOVStart/End`, `VerticalFOVUpper/Lower`, `Range`) — **работает для Multirotor**, явных максимумов нет. Требование 32ch × 720 × 10 Hz = 230K points/s достижимо, но нагрузка на CPU.
- **GPU LiDAR** (depth-camera based) — даёт гораздо выше point density, НО в документации: **"This sensor type is currently not supported for Multirotor mode. It only works for Car and Computervision."** (источник: https://cosys-lab.github.io/Cosys-AirSim/gpulidar/). **Для дрона GPU LiDAR недоступен.**

Livox Mid-360 non-repetitive pattern **не поддерживается нативно** — придётся эмулировать вращательный 32-канальный scan (потеря точности модели сенсора, но для frontier exploration/SLAM достаточно).

**Камеры RGB:**
Поддерживаются, настраиваемые resolution/FOV/MotionBlur/ChromaticAberration/LensDistortion. 320×240 × 2 cameras — тривиально.

**Документация Windows install:**
VS 2022 + Windows 10/11 SDK + .NET Framework SDK. Precompiled plugin для `5.2-v3.3` распаковывается в существующий UE 5.2 проект (наша карта в `Content/Blocks/`). Source build: `git clone` → Developer Command Prompt VS2022 → `build.cmd`.

**Риски:**
1. **ROS 2 Iron vs Humble** — официальное тестирование только на Iron; Humble почти наверняка соберётся, но потребуется smoke-тест. Альтернатива — ветка `fix/ros2-jazzy` (Jazzy на 24.04), если планируется апгрейд WSL.
2. **GPU LiDAR недоступен для Multirotor** — 32ch симуляция будет CPU-bound; при 720 samples × 32 ch × 10 Hz возможны просадки FPS. Mitigation: понизить horizontal resolution до 360-512 на этапе интеграции, или создать issue у maintainer'ов.
3. **Low stars (349)** и небольшое сообщество — фикс багов может занимать недели (issue #116 висит с октября 2025).
4. **LTS ветка `5.2.1` редко обновляется** (последний коммит 2026-01-14, фичи приходят только в `main`/5.5).
5. Cosys-AirSim fork отстаёт от Colosseum по community traction, но именно он имеет **каноничную UE 5.2 LTS линию**.

---

### Colosseum

- Репо: https://github.com/CodexLabsLLC/Colosseum
- Лицензия: Other
- Stars / Forks: **636 / 180**
- Последний коммит: **2025-12-08**
- Open issues: **73**
- Архивирован: нет

**Поддерживаемые UE:**
Главная проблема: **"The main branch of this repository only supports Unreal Engine 5.6!"** (README). Более старые ветки поддерживают UE 4.27 и более ранние. Ветки под UE 5.2 в README не упомянуты — потребуется проверка git branch list.

**PX4:** Да — SITL + HITL с PX4 и ArduPilot (наследие AirSim).

**ROS 2:** README не упоминает ROS 2; предполагается наследование от AirSim (ROS 1 first-class, ROS 2 — сторонние форки).

**Вердикт: НЕ ГОДИТСЯ для UE 5.2.** Main branch требует UE 5.6; отсутствует LTS ветка под 5.2. Даже если старая ветка под 5.2 существует — она не будет активно поддерживаться.

---

### Microsoft / IAMAI Project AirSim

- Репо: https://github.com/iamaisim/ProjectAirSim
- Лицензия: **MIT** (чистая, commercial-friendly)
- Stars / Forks: **615 / 109**
- Последний коммит: **2026-04-10**
- Open issues: **45**
- Архивирован: нет (активная разработка, v0.1.1 от 2025-07-30)

**Поддерживаемые UE:**
README: "Project AirSim currently supports Unreal Engine versions **5.2 and 5.7 only**." — **идеально совпадает с нашим требованием UE 5.2.**

**PX4:** PX4 фигурирует в topic tags, но **в README PX4/ROS 2/Humble/LiDAR явно не задокументированы**. Нужна более детальная ревизия.

**ROS 2:** **КРИТИЧНОЕ НАБЛЮДЕНИЕ — в docs есть только ROS 1 bridge.**
Из `docs/ros/ros.md`: "a pure Python ROS1 node", установка `projectairsim_ros-{version}-py3-none-any.whl` в catkin workspace. **ROS 2 wrapper в репо отсутствует или не задокументирован** (есть папки `ros/examples`, `ros/node`, но они ROS 1). Это **полный блокер** для нашего стека ROS 2 Humble — пришлось бы писать ROS 2 bridge с нуля.

**Вердикт: НЕ ГОДИТСЯ как drop-in.** UE 5.2 поддержка идеальная, но отсутствие ROS 2 bridge делает фреймворк неподходящим для текущей миграции (у нас весь код `src/` уже завязан на ROS 2 Humble topics/services).

---

### Microsoft AirSim (оригинал)

- Репо: https://github.com/microsoft/AirSim
- Stars / Forks: 18116 / 4883
- Последний коммит: 2026-03-15
- Архивирован: **не архивирован, но Microsoft объявил archive в README**: "we will be releasing a new simulation platform in the coming year and subsequently archiving the original 2017 AirSim." Миграция идёт на Project AirSim.

**UE поддержка:** UE 5.0 (максимум из исторически последних релизов); UE 5.2 официально **не поддерживается** master-веткой. Сообществом патчи не попадают в upstream.

**Вердикт: НЕ ГОДИТСЯ.** Deprecated, UE 5.2 не поддержан, ROS 2 only через сторонние форки.

---

### Pegasus Simulator

- Репо: https://github.com/PegasusSimulator/PegasusSimulator
- Последние релизы: v5.1.0 (2025-10-26, для Isaac 5.1.0) и v4.5.1 (2025-10-25, для Isaac 4.5.0).

**UE поддержка:** **НЕТ.** Pegasus — это NVIDIA Isaac Sim extension (Omniverse/USD rendering), **не работает с Unreal Engine**. Потребовал бы полный отказ от UE 5.2 и купленной карты.

**Вердикт: НЕ ГОДИТСЯ** для сценария "UE 5.2 + готовая карта". Можно рассматривать только если пользователь соглашается перенести карту в USD формат (крупная работа).

---

## Итоговое решение

**Выбран: Cosys-AirSim, ветка `5.2.1` / tag `5.2-v3.3`.**

**Обоснование:**
1. Единственный активно поддерживаемый форк AirSim с **явно декларированной LTS-веткой под UE 5.2.1**, которую maintainer официально обещает сопровождать.
2. Имеет нативный **C++ ROS 2 wrapper (`airsim_ros_pkgs`)** с `ament_cmake` и `format="3"` — совместим с Humble (несмотря на то, что maintainer тестирует на Iron, Iron↔Humble оба живут на 22.04 и используют совместимый ABI; риск инцидентов низкий, потребуется smoke-тест).
3. Полноценный **PX4 SITL + WSL 2 гайд** с Lockstep, MAVLink — покрывает наш сетап (PX4 v1.14, WSL2 Ubuntu 22.04 mirrored networking).
4. **Windows precompiled plugin** готов из коробки: можно прицепить к существующему UE 5.2 проекту с картой в `Content/Blocks/` без полной пересборки движка.
5. Project AirSim (MIT, UE 5.2) соблазнителен лицензией, но **только ROS 1** → потребует от нас написать ROS 2 bridge с нуля (недели работы) — неприемлемо.
6. Colosseum / оригинальный AirSim / Pegasus — каждый либо не поддерживает UE 5.2, либо работает не с UE.

**Для следующего шага (Task 3) зафиксировано:**
- **Git-репо:** https://github.com/Cosys-Lab/Cosys-AirSim
- **Рекомендуемый тег:** `5.2-v3.3` (релиз 2025-04-16, статус LTS). SHA HEAD ветки `5.2.1`: `29cee2f1df14f61a0af84fa78c7cd24893facdab` (2026-01-14).
- **Совместимая версия UE:** 5.2.1 (именно этот minor patch — см. tag name).
- **Способ установки PX4-моста:** https://cosys-lab.github.io/Cosys-AirSim/px4_sitl_wsl2/ (WSL 2 с `PX4_SIM_HOST_ADDR`, Lockstep, TCP 4560, UDP 14540).
- **Способ установки ROS 2 bridge:** https://cosys-lab.github.io/Cosys-AirSim/ (раздел "ROS2: AirSim ROS C++ Wrapper"; в репо `/ros2/src/airsim_ros_pkgs`). Сборка: `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release` после `source /opt/ros/humble/setup.bash` (вместо iron в официальных инструкциях).

---

## Ответ на контрольные вопросы

- [x] **Cosys-AirSim собирается под UE 5.2? ДА** — есть dedicated ветка `5.2.1` и официальный precompiled release `5.2-v3.3` от 2025-04-16. Maintainer в README: "Unreal 5.2.1 is also available for long term support builds" (источник: https://github.com/Cosys-Lab/Cosys-AirSim/releases/tag/5.2-v3.3).
- [x] **Поддерживается LiDAR ≥32 каналов? ДА (с оговоркой)** — CPU LiDAR для Multirotor без явного лимита channels/samples (`NumberOfChannels` параметр, примеры в docs показывают 16 ch × 512 samples @ 10 RPS; 32 ch × 720 samples будет работать, но нагрузит CPU). GPU LiDAR **НЕ поддерживается для Multirotor** — подтверждено в docs. Источник: https://cosys-lab.github.io/Cosys-AirSim/lidar/ и https://cosys-lab.github.io/Cosys-AirSim/gpulidar/.
- [ ] **Есть рабочий ROS 2 bridge для Humble? НЕТ (официально) / ДА (с высокой вероятностью)** — официально maintainer тестирует только **Iron** на Ubuntu 22.04 (`docs/ros_cplusplus.md`: "tested on Ubuntu 22.04 with ROS2 Iron"). Humble явно не тестирован, но `package.xml` не содержит Iron-specific deps, пакет использует стандартные `rclcpp`/`tf2`/`sensor_msgs`/`pcl_conversions` → **с высокой вероятностью собирается на Humble**, требуется smoke-тест на первой стадии миграции. Ветка `fix/ros2-jazzy` подтверждает, что maintainer следит за ROS 2 distro.
- [x] **Проект не архивирован и активно поддерживается? ДА** — последний коммит в main 2026-03-18, 51 open issues (нормально для нишевого проекта), регулярные релизы (v3.1 сент 2024, v3.2 дек 2024, v3.3 апр 2025), активные ветки `5.5dev`, `5.6dev`, `5.7pdev`, `fix/ros2-jazzy` демонстрируют продолжающуюся разработку.

**Общий вердикт:** 3 из 4 контрольных вопросов — явное "ДА", один — "официально НЕТ, но практически почти наверняка ДА с минимальным риском". **Эскалация НЕ требуется.** Двигаемся на Task 3 с Cosys-AirSim tag `5.2-v3.3`.

---

## Рекомендуемые действия на Task 3 (pre-integration checklist)

1. **Smoke-тест ROS 2 Humble compat:** собрать `airsim_ros_pkgs` из ветки `5.2.1` под Humble на WSL2 (10 минут). При провале — либо портировать под Iron (параллельная установка), либо рассмотреть `fix/ros2-jazzy`.
2. **LiDAR performance бенчмарк:** проверить CPU LiDAR 32ch × 720 samples × 10 Hz на тестовой сцене (можно в Blocks demo) до загрузки купленной карты.
3. **PX4 v1.14 Lockstep test:** Issue #129 про Lockstep sync актуально — запустить hello-world миссию (arm + takeoff + land) и проверить отсутствие desync предупреждений.
4. **Windows firewall:** открыть TCP 4560, UDP 14540 для WSL2 vEthernet — обязательно до первого запуска.
