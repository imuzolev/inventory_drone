# Legacy Backup Notes

Два плагина были удалены из `Blocks/` при миграции на Cosys-AirSim 5.2-v3.3 (см. Task 3 плана).

ZIP-копии НЕ сделаны — оба плагина публичные, скачиваются из открытых репо за секунды. Ниже — метаданные и способ восстановления, если понадобится.

---

## 1. Microsoft AirSim plugin (удалён)

- Бывший путь: `Blocks/Plugins/AirSim/`
- Версия: **1.8.1** (`AirSim.uplugin` → `"Version": "1.8.1"`)
- Автор: Shital Shah, upstream <https://github.com/Microsoft/AirSim>
- Примерный размер: ~685 MB (включая Binaries/Intermediate)
- Статус upstream: **archived** на момент миграции (2026-04)

### Как восстановить
```bash
git clone --branch v1.8.1 --depth 1 https://github.com/microsoft/AirSim.git
# Плагин лежит в AirSim/Unreal/Plugins/AirSim/ — скопировать в Blocks/Plugins/
```
Либо: `git show` в родительском репо на ветке `main` до коммита `9eac52c` (инвентаризация UE5 Task 2) — там была структура плагина в файле `Blocks/Plugins/AirSim/AirSim.uplugin`.

### Сохранённый .uplugin
Файл `legacy_AirSim.uplugin` рядом — оригинальный манифест плагина (1 KB).

---

## 2. ProjectAirSim backup (удалён)

- Бывший путь: `Blocks/ProjectAirSim_BACKUP/`
- Плагин: `ProjectAirSim.uplugin`
- Примерный размер: **4.2 GB** (включая SimLibs, Binaries)
- Источник: <https://github.com/iamaisim/ProjectAirSim>
- Лог эксперимента: `projectairsim_server.log` (2026-02-07, также удалён)

### Как восстановить
```bash
git clone https://github.com/iamaisim/ProjectAirSim.git
# Инструкции сборки: docs/unreal_plugin.md
```

### Сохранённый .uplugin
Файл `legacy_ProjectAirSim.uplugin` рядом — оригинальный манифест (если успели скопировать).

---

## Почему удалено

1. Оба плагина **не соответствуют Task 1 решению** (выбран Cosys-AirSim 5.2-v3.3).
2. Microsoft AirSim — archived, нет ROS 2 wrapper, нет PX4 bridge в рабочем виде на UE 5.2.
3. Project AirSim — только ROS 1, требует значительных переделок для нашего ROS 2 Humble стека.
4. В git-истории ветки `ue5-migration` до коммита замены плагина (~`9eac52c`) можно посмотреть инвентаризацию, если потребуются детали.
