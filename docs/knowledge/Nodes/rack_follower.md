---
loop: 2
status: implemented
language: C++
tags: [node, loop2, control]
---

# rack_follower

> P/PD контроллер — держит дистанцию до стеллажа через LiDAR.

## Контур
[[Loop 2 - Inspection]] — самый важный модуль контура.

## Интерфейсы

### Подписки
| Топик | Тип | QoS |
|-------|-----|-----|
| `/drone/perception/lidar/filtered` | PointCloud2 | BEST_EFFORT, VOLATILE, depth=5 |

### Публикации
| Топик | Тип | QoS |
|-------|-----|-----|
| `/drone/control/rack_follower/cmd_vel` | Twist | RELIABLE, VOLATILE, depth=10 |
| `/drone/control/rack_follower/status` | String | RELIABLE, TRANSIENT_LOCAL, depth=1 |
| `/drone/control/rack_follower/wall_distance` | Float32 | BEST_EFFORT, VOLATILE, depth=5 |

## Алгоритм
1. Из облака точек → min расстояние по Y (боковое)
2. `error = target_distance - measured_distance`
3. `v_lateral = Kp * error + Kd * d(error)/dt`
4. `v_forward = base_speed * (1 - |error| / max_error)`
5. Watchdog: нет данных >200ms → нулевая скорость

## Параметры
```yaml
target_distance: 0.8    # метры от стеллажа
Kp: 0.5                 # пропорциональный коэффициент
Kd: 0.1                 # дифференциальный коэффициент
base_speed: 0.3          # м/с при сканировании
max_error: 0.4           # при этой ошибке v_forward = 0
watchdog_timeout_ms: 200
```

## Путь
`src/control/rack_follower/`

## Зависит от
- [[lidar_preprocessor]] — фильтрованное облако точек

## От неё зависят
- [[scan_policy_fsm]] — ждёт stable state
- [[px4_bridge]] — получает cmd_vel через twist_mux

## Известные проблемы
- [[ERR-010]] — осцилляции при высоком Kp
- При dist < 0.6м нужен feedforward

## Связанные решения
- [[2026-04 CycloneDDS вместо FastDDS]]
