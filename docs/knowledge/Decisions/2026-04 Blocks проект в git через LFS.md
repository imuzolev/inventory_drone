---
date: "2026-04-20"
status: accepted
tags: [decision, infrastructure, ue5, lfs]
---

# Решение: Blocks UE5-проект хранится в репозитории через Git LFS

## Контекст
После выбора Cosys-AirSim (см. [[2026-04 Cosys-AirSim для UE5]]) нужно решить, где жить UE5-проекту `Blocks`:

- бинарные активы (`.uasset`, `.umap`, `.fbx`, текстуры): сотни MB — в обычный git нельзя
- `factory.umap` куплена один раз, перезакупить нельзя — потеря = невосстановимая
- плагин Cosys-AirSim 5.2-v3.3 (969MB после распаковки, 295MB zip) — нужен всем агентам
- проект должен открываться на любой машине пользователя без дополнительных ручных шагов

## Рассмотренные варианты

### Вариант A: Blocks вне репо, ссылка на локальную папку
- **За:** git остаётся лёгким, ничего не тянется при clone
- **Против:** новый агент не может воспроизвести сборку; риск потерять `factory.umap` при краше диска; handover ломается

### Вариант B: Blocks в git без LFS
- **За:** один git clone = всё на месте
- **Против:** .uasset бинарные → история диффов бесполезна, repo вырастет в десятки GB за месяц, push/pull невыносимо медленный

### Вариант C: Blocks в git **через Git LFS** ✓
- **За:** бинарные активы хранятся отдельно, история git остаётся компактной, clone работает прозрачно (`git lfs install` один раз), `factory.umap` под версионным контролем
- **Против:** LFS-трафик лимитирован на бесплатных тарифах GitHub (1GB/мес free); `.pdb` плагина надо явно выкидывать (иначе +200MB)

### Вариант D: Git-аннекс / DVC
- **За:** профессиональный инструмент для больших данных
- **Против:** избыточно для одного UE-проекта; лишний инструмент в стеке

## Решение
**Вариант C — Git LFS**. `ue5/Blocks/` живёт в репо, тяжёлые бинарники под LFS.

Конфигурация:
- `ue5/Blocks/.gitattributes` — LFS для: `.uasset`, `.umap`, `.fbx`, `.obj`, `.png`, `.jpg`, `.jpeg`, `.tga`, `.bmp`, `.exr`, `.wav`, `.mp3`, `.mp4`, `.pak`, `.dll`, `.pdb`, `.lib`, `.a`, `.so`, `.dylib`
- `ue5/Blocks/.gitignore` — исключает `Binaries/`, `Intermediate/`, `Saved/`, `DerivedDataCache/`, `.vs/`, `*.sln`, `Plugins/*/Intermediate/`, `Plugins/AirSim/Binaries/Win64/*.pdb`, `*_BuiltData.uasset`
- `ue5/.gitignore` — исключает распакованный `Cosys-AirSim/` (воспроизводим из zip), `downloads/`, `*.zip`
- Precompiled плагин распаковывается в `ue5/Blocks/Plugins/AirSim/` (под LFS), исходники Cosys-AirSim — нет

## Последствия
- Любой новый агент делает `git clone && git lfs pull` → получает полный рабочий Blocks-проект
- `factory.umap` защищена от потери диска (теперь в origin)
- Итоговый размер репо 1.8GB (было 6.9GB без чистки)
- Требуется раз в пару месяцев чекать LFS-квоту GitHub; при приближении к лимиту — либо платный тариф, либо `git lfs prune` старых версий
- При изменении плагина — пересобирать из `ue5/Cosys-AirSim/` (не в LFS) и коммитить только `Plugins/AirSim/` bins

## Связанные
- Контур: инфраструктура
- Файлы: `ue5/Blocks/.gitattributes`, `ue5/Blocks/.gitignore`, `ue5/.gitignore`, `ue5/Blocks/SETTINGS_NOTES.md`
- Зависит от: [[2026-04 Cosys-AirSim для UE5]]
