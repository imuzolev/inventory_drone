# ACTIVE TASK: реальный аппарат читает штрихкоды со стеллажа

**Обновлено:** `09.12.2026`  
> Главные правила и порядок чтения контекста: **[`AGENTS.md`](AGENTS.md)** → `PROJECT_SUMMARY.md` → `HARDWARE_SPEC.md` → `CURRENT_STATE.md` → `TASKS.md` → `ERROR_LOG.md`.  
> С `12.10.2026` симуляции не используются (Gazebo, UE5, SITL — в архиве).

- **План и этапы Э0–Э4:** [`real/BARCODE_FIELD.md`](real/BARCODE_FIELD.md) · **Железо:** [`HARDWARE_SPEC.md`](HARDWARE_SPEC.md) и [`real/HARDWARE.md`](real/HARDWARE.md).
- **Полётная база (`real/flight/`):** ✅ **интегрирована `09.12.2026`** из эталона Коптера `v1.0-copter-gold` (Orange Pi 5B `192.168.0.59` `/dev/ttyS0` + SoloGood F405 `FlyFishRCF405` `board_id=1226` `ArduCopter V4.8.0-dev` + ELRS + DECXIN/DV20). Октябрьские блокеры (`ERR-H-010`, `ERR-H-008`) сняты — аппарат летает.
- **Режим `--do shelf`:** ✅ реализован в [`real/flight/ardupilot/fpv_handoff.py`](real/flight/ardupilot/fpv_handoff.py) (только `ALT_HOLD`, подмена только газа `ch3`, `roll/pitch/yaw=0` пилоту, жёсткий потолок, пауза по `/dev/shm/inventory-barcode-pause` с лимитом, безопасный вис без барометра) и покрыт тестами `real/flight/tests/test_shelf_mode.py`.
- **Действия с железом** (моторы, параметры выходов, батарея на стенде) — строго по [`AGENTS.md`](AGENTS.md) §5, только с явной отмашки пользователя.

## Текущий статус (Э0–Э4)

| # | Что | Статус на `09.12.2026` |
|---|---|---|
| Э0.1 | Листы для печати + `expected_codes.csv` (`real/print/`) | ✅ Готово; печать — за пользователем |
| Э0.2 | Стеллаж собран, листы наклеены | ⏳ Пользователь |
| Э0.3 | `real/onboard/barcode_reader.py` + профиль OP5B+DECXIN (`barcode_reader_op5b_decxin.yaml`) | ✅ Код + 120 тестов PASS; готово к выкладке на OP5B `192.168.0.59` |
| Э0.4–0.5 | Замер дистанций на стенде (DECXIN/DV20) и проход руками вдоль колонки | ⏳ Следующий шаг на железе |
| Э0.6 | `real/report/make_report.py`: CSV → `.md` | ✅ Код + 10 тестов PASS |
| Э1 | Исправный летающий борт (OP5B + SoloGood F405 + ArduCopter) | ✅ Закрыто (`v1.0-copter-gold`, вылеты `fpv_0080`/`0081`/`0083`) |
| Э2 | Ручной пролёт пилота вдоль колонки с записью читалки | ⏳ После Э0.4–0.5 |
| Э3 | `--do shelf` в `real/flight/ardupilot/fpv_handoff.py` | ✅ Код + unit/loop-тесты PASS; ⏳ стенд без винтов на OP5B |
| Э4 | Полуавтомат в воздухе (`--do shelf` + читалка) | ⏳ После Э2 и Э3 |

## Перспективные датчики (после стабилизации Э4)

1. **MicoAir MTF-01** (оптический поток + дальномер вниз) — удержание горизонтальной точки без GPS и точная высота у пола в ArduCopter.
2. **Benewake TF-Luna** (дальномер вперёд) — контроль и удержание дистанции до стеллажа.
3. **Livox Mid-360** (3D-лидар) — полная автономная SLAM-навигация (позже).
