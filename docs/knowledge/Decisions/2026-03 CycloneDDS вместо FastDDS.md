---
date: "2026-03"
status: accepted
tags: [decision, middleware]
---

# Решение: CycloneDDS вместо FastDDS

## Контекст
Выбор DDS реализации для ROS 2. FastDDS — дефолт, но есть проблемы с латентностью.

## Рассмотренные варианты

### FastDDS (дефолт ROS 2)
- **За:** дефолт, ничего настраивать не нужно
- **Против:** лаги при WiFi roaming, выше латентность

### CycloneDDS
- **За:** меньше латентность, стабильнее при нестабильной сети
- **Против:** нужно явно указывать RMW_IMPLEMENTATION

## Решение
CycloneDDS. Критично для safety — DDS лаг при WiFi roaming может привести к потере watchdog.

## Последствия
- Обязательно `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` перед запуском
- Safety logic должна быть в PX4, а не через сеть

## Связанные
- [[Loop 1 - Survival]] — safety requirements
- [[px4_bridge]] — watchdog зависит от DDS латентности
