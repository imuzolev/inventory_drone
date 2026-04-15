---
date: "2026-04"
status: accepted
tags: [decision, architecture, phase0]
---

# Решение: Explore → Map → Navigate вместо Aisle-only

## Контекст
Изначально MVP был "пролететь один проход 18м". Переосмыслено на более общую задачу.

## Решение
Новая MVP-цель: дрон исследует неизвестное пространство, строит 2D карту, пользователь указывает точку — дрон летит.

## Почему
- Более универсальный подход
- Лучше демонстрирует capability
- Exploration + mapping → фундамент для всех будущих миссий

## Последствия
- Нужен SLAM с самого начала (не откладывать на Phase D)
- Nav2 нужен сразу для goal navigation
- Подробный план: `PLAN_EXPLORE_AND_NAV.md`

## Связанные
- [[System Overview]]
- [[Loop 3 - Relocalization]]
