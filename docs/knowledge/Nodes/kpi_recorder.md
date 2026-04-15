---
loop: telemetry
status: implemented
language: Python
tags: [node, telemetry]
---

# kpi_recorder

> Запись метрик миссии — без него невозможно понять, работает ли система.

## Контур
Telemetry (кросс-контурный)

## Метрики

### SlotKPI
`slot_id, aisle_id, attempt_count, success, scan_quality, time_spent_sec, status`

### MissionKPI
- `success_rate` — target > 0.80
- `avg_attempts_per_slot` — target < 1.5
- `reads_per_meter` — target > 0.5

## Go/No-Go
`success_rate > 0.80` → Phase 1, иначе итерация Loop 2.

## Путь
`src/telemetry/kpi_recorder/`

## Зависит от
- [[scan_policy_fsm]] — результаты слотов
- [[barcode_scanner]] — detections
