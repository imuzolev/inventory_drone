---
description: Полный контекст проекта DRONE NEW METHOD. Архитектура, стек технологий, правила разработки.
alwaysApply: true
---

# DRONE NEW METHOD — ПОЛНЫЙ КОНТЕКСТ ПРОЕКТА

> Версия: 2.1 | Платформа: Windows 11 + WSL2 | Фаза: Phase 0 MVP

---

## 0. СУТЬ ПРОЕКТА (читать первым)

Автономный дрон для инвентаризации склада. Летит по проходу между стеллажами,
считывает штрихкоды, возвращается на базу.

**MVP-цель (Phase 0c):** дрон в симуляции Gazebo Harmonic влетает в один проход
18м длиной, считывает ≥80% штрихкодов с двух стеллажей (≥38 из 48)
и возвращается на старт. Достигается через три подфазы: 0a → 0b → 0c.

**Принцип:** три независимых контура — каждый тестируется отдельно.
Следующий контур добавляется только после стабилизации предыдущего.

```
Контур 1 — SURVIVAL      : PX4 + Optical Flow + TOF → никогда не падать
Контур 2 — INSPECTION    : LiDAR Wall-Follower + Scan Policy → читать коды
Контур 3 — RELOCALIZATION: FAST-LIO2 + Pillar Constraints → знать где ты
```

**Текущий статус:** Gazebo Harmonic + PX4 SITL + ROS 2 Humble.
**MVP-цель (Phase 0 — НОВАЯ):** дрон исследует неизвестное пространство, строит 2D карту, пользователь указывает точку — дрон туда летит. Подробный план: `PLAN_EXPLORE_AND_NAV.md`

---

## 1. СРЕДА РАЗРАБОТКИ

- **ОС хоста:** Windows 11, **среда:** WSL2 Ubuntu 22.04
- **IDE:** Cursor (Windows → Remote WSL)
- **Симулятор:** Gazebo Harmonic (WSL2, GUI через WSLg)
- **Корень проекта:** WSL `/mnt/c/CORTEXIS/Drone_new_method`, Windows `c:\CORTEXIS\Drone_new_method`

Установка окружения выполнена: ROS 2 Humble, Gazebo Harmonic, PX4 SITL, Micro-XRCE-DDS Agent, CycloneDDS.

---

## 2. СТРУКТУРА ПРОЕКТА

```
/mnt/c/CORTEXIS/Drone_new_method/
├── src/
│   ├── px4_msgs/                ← GitHub (не редактировать)
│   ├── px4_ros_com/             ← GitHub (не редактировать)
│   ├── control/
│   │   ├── rack_follower/       ← LiDAR wall-following
│   │   ├── px4_bridge/          ← команды в PX4
│   │   └── twist_mux_config/    ← приоритеты скоростей
│   ├── perception/
│   │   ├── lidar_preprocessor/  ← фильтрация облака точек
│   │   ├── barcode_scanner/     ← ZXing + Scan Policy FSM
│   │   └── apriltag_detector/   ← apriltag_ros (готовый)
│   ├── slam/
│   │   └── fast_lio2_wrapper/   ← FAST-LIO2 + параметры
│   ├── navigation/
│   │   ├── mission_manager/     ← BehaviorTree миссии
│   │   └── nav2_config/         ← Transit между проходами
│   └── telemetry/
│       └── kpi_recorder/        ← метрики миссии
├── simulation/worlds/warehouse_phase0.sdf
├── config/                      ← drone_params, slam_params, nav2_params
├── scripts/                     ← launch_sim.sh, analysis/
└── tests/                       ← unit/, integration/
```

---

## 3. ПРАВИЛА (summary — полные версии в CLAUDE.md)

**Архитектура:** 3 контура, НИКОГДА не смешивать. Loop N+1 только после стабилизации Loop N.

**Safety Rules (NEVER VIOLATE):**
1. Collision avoidance — TOF в PX4, не через ROS
2. Velocity watchdog 200мс → auto-hover
3. Нет движения без валидной локализации
4. Battery threshold — динамический `f(distance, speed, power)`, никогда статический %
5. Barcode vs SLAM оба уверены, но противоречат → STOP + ждать оператора
6. Unhandled exception → hover + alert

**Code style:** C++ Google style, Python ruff + type hints, все параметры в YAML, каждая нода → `/node_name/status`, бизнес-логика НЕ в callbacks.

**ROS 2 Conventions:**
- Topics: `/drone/{control|perception|slam|mission|telemetry|safety}/...`
- QoS: Sensor=BEST_EFFORT/VOLATILE/5, Commands=RELIABLE/VOLATILE/10, Map=RELIABLE/TRANSIENT_LOCAL/1
- Packages: snake_case, Nodes: PascalCase, Launch: `.launch.py` (Python, не XML)

---

## 4. ТЕХНОЛОГИЧЕСКИЙ СТЕК

### Готовые решения

| Компонент | Пакет | Установка |
|-----------|-------|-----------|
| Симулятор | Gazebo Harmonic | `apt install gz-harmonic` |
| Autopilot | PX4 v1.14 SITL | `github.com/PX4/PX4-Autopilot` |
| DDS мост | Micro-XRCE-DDS | `github.com/eProsima/Micro-XRCE-DDS-Agent` |
| Middleware | ROS 2 Humble + CycloneDDS | `apt install ros-humble-desktop ros-humble-rmw-cyclonedds-cpp` |
| SLAM | FAST-LIO2 | `github.com/hku-mars/FAST_LIO` |
| Nav | Nav2 | `apt install ros-humble-nav2-*` |
| Mission | BehaviorTree.CPP v4 + Groot2 | `github.com/BehaviorTree/BehaviorTree.CPP` |
| Barcode | ZXing-C++ | `github.com/zxing-cpp/zxing-cpp` |
| AprilTag | apriltag_ros | `apt install ros-humble-apriltag-ros` |
| Vel. mux | twist_mux | `apt install ros-humble-twist-mux` |

### Писать вручную

| Модуль | Путь | Описание |
|--------|------|----------|
| `rack_follower_node` | `src/control/rack_follower/` | P/PD controller по LiDAR |
| `scan_policy_fsm` | `src/perception/barcode_scanner/` | FSM сканирования |
| `pillar_constraint_node` | `src/slam/fast_lio2_wrapper/` | детектор стоек для SLAM |
| `battery_budget_node` | `src/control/px4_bridge/` | динамический порог возврата |
| `barcode_conflict_resolver` | `src/navigation/mission_manager/` | логика противоречий |
| `kpi_recorder_node` | `src/telemetry/kpi_recorder/` | метрики миссии |
| BehaviorTree leaf nodes | `src/navigation/mission_manager/` | actions и conditions |

**C.6 (read-rate):** приёмка ≥10 из 24 L-пейлоадов — `scripts/run_c6_loop2_barcode_full.sh`, счётчик `scripts/test_c6_read_rate.py`.

---

## 5. КЛЮЧЕВЫЕ МОДУЛИ — КОД И ЛОГИКА

### 5.1 Rack Follower (Контур 2 — самый важный)

```
Вход:  /drone/perception/lidar/filtered (PointCloud2)
Выход: /drone/control/rack_follower/cmd_vel (Twist)

Алгоритм:
1. Из облака точек → min расстояние по Y (боковое)
2. error = target_distance - measured_distance
3. v_lateral = Kp * error + Kd * d(error)/dt
4. v_forward = base_speed * (1 - |error| / max_error)
5. Watchdog: нет данных >200ms → нулевая скорость

Параметры (yaml): target_distance=0.8м, Kp=0.5, Kd=0.1,
  base_speed=0.3м/с, max_error=0.4, watchdog_timeout_ms=200
```

### 5.2 Scan Policy FSM

```
Состояния: APPROACH → SCANNING → HOVER_SCAN → ADJUSTING → DONE
Переходы:
  APPROACH→SCANNING:   rack_follower stable 1с
  SCANNING→HOVER_SCAN: scan_quality < 0.6
  HOVER_SCAN→ADJUSTING: 3 failed attempts
  ADJUSTING→DONE(FAIL): 6 total → MANUAL_REVIEW
  SCANNING→DONE:       X > aisle_end_threshold

Output: { slot_id, barcode_value, confidence, timestamp, attempts, status }
status: SUCCESS | PARTIAL | MANUAL_REVIEW
```

### 5.3 Handover Nav2 → Rack Follower

```
Entry Zone = буфер 1.5м перед входом.
1. Nav2 → AisleEntry (X=-9, Y=0)
2. В Entry Zone: cancel Nav2, скорость→0.2, activate RackFollower
3. Ждать: lateral_error<0.05м × 1с, rack_detected на обоих сторонах
4. twist_mux приоритет → rack_follower, FSM→SCANNING
Выход (X>9): deactivate RackFollower, resume Nav2, twist_mux→nav2
```

### 5.4 Barcode Contradiction Logic

```python
def resolve_barcode_slam_conflict(barcode_conf, slam_cov_trace, barcode_matches_slam):
    if barcode_conf > 0.95 and slam_cov_trace > 0.5:
        return "RELOCALIZE_FROM_BARCODE"
    elif barcode_conf > 0.95 and slam_cov_trace < 0.5:
        if not barcode_matches_slam:
            return "HOVER_AND_ALERT_OPERATOR"  # КРИТИЧНО
        return "CONTINUE"
    elif barcode_conf < 0.5:
        return "IGNORE_BARCODE"
    else:
        return "REDUCE_SPEED_COLLECT_MORE_DATA"
```

### 5.5 Dynamic Battery Budget

```python
def compute_return_threshold(current_pos, dock_pos,
    flight_power_w=120, hover_power_w=100, return_speed=2.0, battery_capacity_wh=22.2):
    distance = math.sqrt(sum((a-b)**2 for a,b in zip(current_pos, dock_pos)))
    return_time_sec = (distance / return_speed) * 1.2
    landing_energy_wh = 3 * 30 * hover_power_w / 3600
    return_energy_wh = (return_time_sec * flight_power_w / 3600) + landing_energy_wh
    threshold_pct = (return_energy_wh / battery_capacity_wh) * 100 + 5
    return min(threshold_pct, 40.0)
```

### 5.6 Pillar Constraint Node (Контур 3)

```
Алгоритм: PointCloud2 → фильтр по высоте (0.1-3.5м) → EuclideanClusterExtraction
→ RANSAC цилиндр/бокс (ширина<0.15м, высота>1.5м) → сортировка по X
→ autocorrelation для регулярного шага (1.5м) → визуализация RViz2 (Phase 0)
Зависимости: open3d (`pip install open3d`)
```

---

## 6. FAIL-SAFES — BEHAVIOR TREE

### 6.1 Потеря одометрии
```
FallbackNode: VisualLoss
├── IsLidarHealthy? → продолжить
└── Sequence: PublishEvent(LIDAR_LOST) → ReduceVelocity(0.05) → ActivateLED
    → Retry(3): ScanForKnownBarcode → [fail] WallFollowReturn
```

### 6.2 Проход заблокирован
```
FallbackNode: AisleBlocked
├── IsPathClear(3м)? → продолжить
└── HoverInPlace(30с) → MarkAisleBlocked → ReplanSkipAisle → [fail] ReturnToDock
```

### 6.3 Критический разряд батареи
```
ParallelNode: BatteryMonitor (всегда)
├── Battery% < compute_return_threshold()? → EmergencyReturn / ImmediateDescentSafeZone
└── Battery% < 25%? → AbortAisle + ReturnToDock(save_partial_data)
```

### 6.4 Штрихкод не читается
```
FallbackNode: BarcodeQuality
├── ScanQuality > 0.6? → продолжить
└── HoverInPlace → Retry(3): AdjustDistance(±0.1м)
    → Retry(2): AdjustTilt(±5°) → [6 fail] MarkSlot(MANUAL_REVIEW)
```

---

## 7. MISSION KPI LAYER

```python
@dataclass
class SlotKPI:
    slot_id: str; aisle_id: str; attempt_count: int; success: bool
    scan_quality: float; time_spent_sec: float
    status: Literal['SUCCESS', 'PARTIAL', 'MANUAL_REVIEW']

@dataclass
class MissionKPI:
    mission_id: str; total_slots_attempted: int; successful_reads: int
    manual_review_count: int; total_distance_m: float; total_time_sec: float
    success_rate: float           # target: > 0.80
    avg_attempts_per_slot: float  # target: < 1.5
    reads_per_meter: float        # target: > 0.5
    # Go/No-Go: success_rate > 0.80 → Phase 1
```

---

## 8. КАРТА СКЛАДА (warehouse_phase0.sdf)

**Файл:** `simulation/worlds/warehouse_phase0.sdf`

**Геометрия прохода:**
- Длина 18м (X: -9..+9), ширина 2.8м
- Левый стеллаж: Y_фронт=+1.45, Y_зад=+2.95
- Правый стеллаж: Y_фронт=-1.45, Y_зад=-2.95
- Высота стеллажей: 4.0м, 12 секций × 1.5м
- Центры секций X: ±8.25, ±6.75, ±5.25, ±3.75, ±2.25, ±0.75
- Стойки (pillars): 13 шт, шаг 1.5м (X: -9,-7.5,...,7.5,9) — критично для SLAM
- 4 полки: Z=0.8, 1.6, 2.4, 3.2м
- 48 штрихкодов: уровни 1-2, белые заглушки → заменить PNG
- Штрихкоды на Y=±1.43, размер 0.12×0.005×0.07
- Дрон старт: X=-9, Y=0, Z=1.0
- AprilTag dock: X=-9.5, Y=0
- Пол 25×12м, потолок Z=8м
- 3 точечных лампы (X=-5,0,+5, Z=7.5) + ambient ≈ 350 lux

---

## 9. PHASE 0 ROADMAP

### Phase 0a — Stable flight
- Цель: 18м без краша, lateral_error_rms < 0.10м, 0 watchdog events

### Phase 0b — Single-side scan
- Цель: ≥10 из 24 слотов (левая сторона) за один пролёт

### Phase 0c — Full aisle scan + return
- Цель: success_rate ≥ 0.80 по 10 прогонам → Phase 1

### Roadmap по неделям
1. **Фундамент:** WSL2, ROS 2, Gazebo, PX4 SITL, DDS → дрон держит позицию 30с
2. **Контур 2:** rack_follower P-controller, LiDAR, twist_mux, watchdog → 18м полёт
3. **Коды:** ZXing, камера, PNG штрихкоды, FSM v1 → 5 кодов при зависании
4. **SLAM:** FAST-LIO2, Nav2, Handover v1, KPI recorder → nav2 transit к проходу
5. **E2E:** полный цикл dock→transit→scan→return, BT, 4 fail-safes → 3 прогона
6. **Go/No-Go:** 10 прогонов, success_rate → Phase 1 или итерация

---

## 10. ТИПИЧНЫЕ ОШИБКИ

| Ошибка | Причина | Решение |
|--------|---------|---------|
| LiDAR corridor degeneracy | Параллельные плоскости → ICP underconstrained | Pillar Between Factors |
| Nav2 застрял в Entry Zone | inflation radius | Entry Zone controller, уменьшить inflation |
| Rack Follower осциллирует | Kp высокий + wall effect | Уменьшить Kp, добавить Kd, feedforward |
| Штрихкод не читается | Motion blur 0.3м/с | exposure≤1/500s, LED, HOVER_SCAN |
| DDS лаг | FastDDS + сеть | CycloneDDS + safety в PX4 |
| Handover рывок | Nav2 не отменён | cancel Nav2 перед RackFollower |
| Barcode wrong aisle | Perceptual aliasing | Barcode-first relocalization |
| Батарея в проходе | Статический порог | Dynamic budget каждые 5с |
| FSM ADJUSTING не влияет | adjust не подключён | rack_follower подписка на adjust, clamp [0.4, 1.4]м |
| Phase C → SLAM pose | FSM uses /drone/slam/pose | Dead-reckoning по cmd_vel до Phase D |
| KPI только L сторона | slot_id "L_" хардкод | Параметр scan_side, Phase 0c → добавить R |

---

## 11. HARDWARE TARGET (Phase 1+ — не реализовывать)

```
Pixhawk 6C, Jetson Orin NX 16GB, Livox Mid-360, FLIR Blackfly S GS 9MP,
TFmini-S ×4, PX4Flow, Ducted frame, 6S 22.2V 6000mAh
```

Compute: NvDLA (YOLO ROI), GPU (FAST-LIO2), CPU 0-1 (DDS), CPU 2 (BT), CPU 3 (Nav2), CPU 4 (ZXing).

---

*Phase 0. Всё "(Phase 1+)" — не реализовывать.*
