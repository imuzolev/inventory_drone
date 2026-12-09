# TASKS.md — Актуальный план работ (`inventory_drone`)

**Обновлено:** `09.12.2026`  
> Архивный план симуляции Phase 0 (Gazebo / PX4 / ROS 2) сохранён в git-теге **`archive/pre-cleanup-2026-12-09`**.  
> Детальная методика испытаний со стеллажом — [`real/BARCODE_FIELD.md`](real/BARCODE_FIELD.md).

---

## Выполнено (`09.12.2026`)

- [x] Интегрировать полётную базу реального дрона из эталона `v1.0-copter-gold` в `real/flight/` (`fc.py`, `fc_ardupilot.py`, `fpv_handoff.py`, `fpv_params.py`, `fpv_report.py`, стендовые утилиты, конфиги, прошивка, EdgeTX, systemd-деплой, операторская инструкция).
- [x] Реализовать инвентаризационное упражнение `--do shelf` (только `ALT_HOLD`, частичный override только `ch3`, `EchoWatch` по активным каналам, пауза по `/dev/shm/inventory-barcode-pause` с таймаутом и лимитом, жёсткий потолок, безопасный вис при потере барометра).
- [x] **Э3.3 / Э4 (код):** Реализовать `PauseMarker` в `real/onboard/` (`reader_config.py`, `scan_log.py`, `barcode_reader.py`, `--pause-marker`, атомарная запись через `os.replace`, снятие при `reads >= confirm_reads`/пустом кадре/`finally`) и исправить политику `Conflicts=` в `inventory-handoff.service` и `barcode-reader.service` (совместимы между собой, обе конфликтуют только со `sling-handoff.service`).
- [x] Починить баг таймаута `SCALED_PRESSURE` (`t_baro` по `tel_timeout`) и сброс `t_send = 0.0` при `RELEASE` в `fpv_handoff.py`; покрыть 1D-физикой `ALT_HOLD` (на параметрах `copter-gold.param`) и сквозным E2E-тестом `fpv_handoff --do shelf` ↔ `barcode_reader` ↔ `make_report.py --flight-log` (`real/flight/tests/test_shelf_closed_loop.py`, 16/16 = 100%).
- [x] Добавить аналитику `--do shelf` в `real/flight/ardupilot/fpv_report.py` (`is_shelf_episode`, `shelf_summary`, проверка инварианта `ovr_roll=ovr_pitch=ovr_yaw=0`) и привязку телеметрии полёта `--flight-log` / `--cam-lag-s` в `real/report/make_report.py`.
- [x] Провести воспроизводимый аудит оптики DECXIN vs DV20 (`real/onboard/tests/test_optics_audit.py`) и зафиксировать выводы в [`real/HARDWARE.md`](real/HARDWARE.md) и `barcode_reader_op5b_decxin.yaml` (для стеллажа QR + Code128 с 1.5 м нужна DV20 1080p; DECXIN 640×480 даёт 0% чтений на 1.5 м).
- [x] Подготовить и проверить деплой/конфиги: создать `real/flight/deploy/install_flight.sh`, обновить `real/onboard/deploy/deploy.yaml` (`192.168.0.59`), добавить `sync` в `install_onboard.sh`, починить `--help` под `cp1251` без `pymavlink`, согласовать `ARMING_SKIPCHK` в `fpv_params.py` с живым `copter-gold.param` (`64`), покрыть всё автоаудитом `real/flight/tests/test_config_consistency.py`.
- [x] Перевести правила и корневую документацию на стандарт Gemini (`AGENTS.md`, `PROJECT_SUMMARY.md`, `HARDWARE_SPEC.md`, `CURRENT_STATE.md`, `TASKS.md`, `ERROR_LOG.md`) и очистить `main` от устаревших файлов Claude/Cursor/симуляции (архивный снимок сохранён в теге `archive/pre-cleanup-2026-12-09`).
- [x] Полная локальная верификация без железа: `py_compile` (48 файлов PASS), `pytest` (**173 passed, 2 skipped**), `ruff check real/onboard real/report` (**0 ошибок**).

---

## Задачи, требующие физического присутствия у дрона (Orange Pi 5B `192.168.0.59` + SoloGood F405)

### Э0 — Стеллаж, выкладка на борт, оптика
- [ ] **Э0.2:** Собрать тестовую колонку стеллажа (3–4 яруса, 0.5–2.0 м) и наклеить распечатанные `real/print/out/ladder.pdf` и `shelf.pdf`.
- [ ] **Э0.3 (деплой на OP5B):** Установить полётную часть (`bash real/flight/deploy/install_flight.sh --preset shelf`) и читалку (`deploy.py` → `192.168.0.59`), проверить `sync && sudo sync`. Добавить `usbcore.autosuspend=-1` в `/boot/orangepiEnv.txt` и зафиксировать USB-кабель (профилактика `ERR-H-011`).
- [ ] **Э0.4:** На стенде (винты сняты) проверить `v4l2-ctl --list-formats-ext` на живых камерах: установить **DV20 1080p** как основную камеру для стеллажа QR + Code128 с `1.5 м` (или проверить `1280×720` у DECXIN для QR-only); подобрать выдержку и замерить дистанции `1.0 / 1.5 / 2.0 м`.
- [ ] **Э0.5:** Пройти руками вдоль колонки (`~0.3 м/с` на `1.5 м`), собрать отчёт `real/report/make_report.py` — критерий **≥ 90%** кодов.

### Э3 — Стенд `--do shelf` на реальном FC (⚠️ ВИНТЫ СНЯТЫ)
- [ ] **Э3.1:** Проверить на OP5B `fpv_params.py check` (осознанно проверить `ARMING_SKIPCHK=64` — бит 6 `RC Channels`, и фактическое `RC5_OPTION` для `CH5` = арм: `153` vs `31` в дампе `04.12.2026`) и `fpv_handoff.py --scan`.
- [ ] **Э3.2:** С согласия оператора проверить `--do shelf` на столе (винты сняты, поднимая аппарат руками для имитации барометра) совместно с `barcode-reader.service`: убедиться по `fpv_report.py`, что `ovr_roll=0, ovr_pitch=0, ovr_yaw=0`, `ovr_thr` отрабатывает подъём / паузу по `/dev/shm/inventory-barcode-pause` / потолок / спуск, а `CH6` вниз мгновенно снимает подмену.

### Э2 и Э4 — Лётные испытания (пропгарды обязательны)
- [ ] **Э2.1:** Провести 3 ручных пролёта пилота вдоль колонки с работающим `barcode-reader.service` — критерий **≥ 80%** кодов в каждом проходе, сформировать `.md` отчёты.
- [ ] **Э4.1:** Пробный вертикальный подъём `--do shelf` в открытом пространстве без стеллажа (пилот держит горизонт, Pi ведёт высоту).
- [ ] **Э4.2:** Три полных прохода вдоль колонки стеллажа с `--do shelf` + читалкой + разбор `fpv_report.py` и `make_report.py --flight-log` — критерий успеха **≥ 80%** кодов за проход, 3 раза подряд.

### Перспектива (датчики и автономность)
- [ ] Интеграция **MicoAir MTF-01** (оптический поток + дальномер вниз) в ArduCopter для удержания горизонтальной точки без GPS.
- [ ] Интеграция **Benewake TF-Luna** (дальномер вперёд) для контроля и удержания дистанции до стеллажа.
- [ ] Полная автономная навигация (Livox Mid-360 / SLAM) — после стабилизации полуавтомата.
