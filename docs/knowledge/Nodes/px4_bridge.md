---
loop: 1
status: implemented
language: C++
tags: [node, loop1, control]
---

# px4_bridge

> Мост между ROS 2 Twist командами и PX4 offboard control.

## Контур
[[Loop 1 - Survival]]

## Интерфейсы

### Подписки
| Топик | Тип | QoS |
|-------|-----|-----|
| `/cmd_vel_out` | Twist | RELIABLE, VOLATILE, depth=10 |

### Публикации
| Топик | Тип |
|-------|-----|
| `/fmu/in/offboard_control_mode` | OffboardControlMode |
| `/fmu/in/trajectory_setpoint` | TrajectorySetpoint |
| `/fmu/in/vehicle_command` | VehicleCommand |

## Ключевая логика
- Watchdog: нет cmd_vel 200ms → auto-hover (Safety Rule 2)
- Конвертация ROS Twist → PX4 NED setpoints
- Управление offboard mode и arming

## Путь
`src/control/px4_bridge/`

## Зависит от
- twist_mux → `/cmd_vel_out`

## От неё зависят
- PX4 SITL (получает setpoints)
