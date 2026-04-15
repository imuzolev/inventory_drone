---
loop: 3
status: planned
language: Python
tags: [node, loop3, navigation]
---

# barcode_conflict_resolver

> Разрешение противоречий между barcode relocalization и SLAM.

## Контур
[[Loop 3 - Relocalization]]

## Логика
| barcode_conf | slam_cov_trace | match? | Действие |
|-------------|----------------|--------|----------|
| > 0.95 | > 0.5 (uncertain) | - | RELOCALIZE_FROM_BARCODE |
| > 0.95 | < 0.5 (confident) | no | **HOVER_AND_ALERT** (Safety Rule 5) |
| > 0.95 | < 0.5 | yes | CONTINUE |
| < 0.5 | - | - | IGNORE_BARCODE |
| 0.5-0.95 | - | - | REDUCE_SPEED_COLLECT_MORE |

## Путь
`src/navigation/mission_manager/`
