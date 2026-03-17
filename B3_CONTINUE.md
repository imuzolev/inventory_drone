# B.3 — ЗАВЕРШЕНА (2026-03-17)

> Задача B.3 (PD Tuning rack_follower) полностью завершена.
> Финальный результат: **lateral_error_rms = 0.0326m** (порог < 0.10m) → **PASS**
>
> Следующая задача: **B.4 — Тест watchdog** (см. tasks.md)

---

## Итоговая конфигурация

```yaml
rack_follower_node:
  ros__parameters:
    target_distance: 0.8
    kp: 0.3
    kd: 0.15
    base_speed: 0.3
    max_error: 0.5
    min_lateral_dist: 0.40
    wall_loss_hold_sec: 1.2
    allow_side_fallback: true
    fallback_speed_scale: 0.70
    max_lateral_vel: 0.30
    wall_jump_threshold: 0.5
```

## Финальный rosbag

`rosbags/b3_tuning_final_run6/b3_tuning_final_run6_0.db3`

## Известное ограничение (ERR-018)

Дрон **не долетает до конца** — останавливается за ~5 секций (~7–8 м) до конца прохода.
LiDAR теряет обе стены, fallback не срабатывает → FAILED, zero velocity.
См. errors.md ERR-018. Решение — Phase 1 (dead-reckoning / forward-only mode).

---

## Решённые проблемы

| ERR | Проблема | Решение |
|-----|----------|---------|
| ERR-010 | twist_mux Twist vs TwistStamped | Перевели всё на Twist |
| ERR-011 | LiDAR слепота (Z-фильтры) | TF world→base_link |
| ERR-012 | Ошибка FLU→NED маппинга | Rotation matrix по Yaw |
| ERR-013 | ARM без OffboardControlMode | Heartbeat до ARM |
| ERR-014 | Потеря heartbeat при смене скриптов | Loop2 first, takeoff second |
| ERR-015 | Ложные ближние точки LiDAR | min_lateral_dist + percentile |
| ERR-016 | Battery failsafe | COM_LOW_BAT_ACT=0 |
| ERR-017 | Wall-distance spike → jerk | wall_jump_threshold + max_lateral_vel |
| ERR-018 | Остановка за 5 секций до конца | Известное ограничение, Phase 1 |
