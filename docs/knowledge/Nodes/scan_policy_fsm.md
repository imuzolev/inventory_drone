---
loop: 2
status: implemented
language: Python
tags: [node, loop2, perception]
---

# scan_policy_fsm

> FSM управления процессом сканирования штрихкодов.

## Контур
[[Loop 2 - Inspection]]

## Состояния
```
APPROACH → SCANNING → HOVER_SCAN → ADJUSTING → DONE
```

### Переходы
| Из | В | Условие |
|----|---|---------|
| APPROACH | SCANNING | rack_follower stable 1с |
| SCANNING | HOVER_SCAN | scan_quality < 0.6 |
| HOVER_SCAN | ADJUSTING | 3 failed attempts |
| ADJUSTING | HOVER_SCAN | дистанция изменена |
| ADJUSTING | DONE(FAIL) | 6 total attempts → MANUAL_REVIEW |
| SCANNING | DONE | X > aisle_end_threshold |

## Output на слот
```
{ slot_id, barcode_value, confidence, timestamp, attempts, status }
status: SUCCESS | PARTIAL | MANUAL_REVIEW
```

## Путь
`src/perception/barcode_scanner/`

## Зависит от
- [[rack_follower]] — stable state для перехода в SCANNING
- [[barcode_scanner]] — результаты считывания

## Известные проблемы
- FSM ADJUSTING не влияет, если rack_follower не подписан на adjust topic
- Phase C зависит от SLAM pose → заменить на dead-reckoning
