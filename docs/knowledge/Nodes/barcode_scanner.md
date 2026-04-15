---
loop: 2
status: implemented
language: C++
tags: [node, loop2, perception]
---

# barcode_scanner

> ZXing-C++ pipeline для считывания штрихкодов с камеры.

## Контур
[[Loop 2 - Inspection]]

## Интерфейсы

### Подписки
| Топик | Тип |
|-------|-----|
| Camera image topic (Gazebo) | Image |

### Публикации
| Топик | Тип |
|-------|-----|
| `/drone/perception/barcode/detections` | BarcodeDetection (custom) |
| `/drone/perception/barcode/scan_quality` | Float32 |

## Путь
`src/perception/barcode_scanner/`

## Зависит от
- Gazebo camera sensor

## От неё зависят
- [[scan_policy_fsm]]
- [[kpi_recorder]]
