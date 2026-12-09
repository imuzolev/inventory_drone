# TASKS.md — Актуальный план работ (`inventory_drone`)

**Обновлено:** `09.12.2026`  
> Архивный план симуляции Phase 0 (Gazebo / PX4 / ROS 2) сохранён в git-теге **`archive/pre-cleanup-2026-12-09`**.  
> Новая изолированная 3D-симуляция на реальных модулях борта (Gazebo Harmonic + ArduCopter SITL) описана в [`sim/SIM_PLAN.md`](sim/SIM_PLAN.md) и [`sim/README.md`](sim/README.md).  
> Детальная методика испытаний со стеллажом — [`real/BARCODE_FIELD.md`](real/BARCODE_FIELD.md).

---

## Выполнено (`09.12.2026`)

- [x] Интегрировать полётную базу реального дрона из эталона `v1.0-copter-gold` в `real/flight/` (`fc.py`, `fc_ardupilot.py`, `fpv_handoff.py`, `fpv_params.py`, `fpv_report.py`, стендовые утилиты, конфиги, прошивка, EdgeTX, systemd-деплой, операторская инструкция).
- [x] Реализовать автономное инвентаризационное упражнение `--do shelf` (только `ALT_HOLD`, полный 4-канальный перехват `(1500, 1500, thr, 1500)` без участия стиков пилота, `EchoWatch` по всем 4 каналам, пауза по `/dev/shm/inventory-barcode-pause` с таймаутом и лимитом, жёсткий потолок, безопасный вис при потере барометра).
- [x] **Э3.3 / Э4 (код):** Реализовать `PauseMarker` в `real/onboard/` (`reader_config.py`, `scan_log.py`, `barcode_reader.py`, `--pause-marker`, атомарная запись через `os.replace`, снятие при `reads >= confirm_reads`/пустом кадре/`finally`) и исправить политику `Conflicts=` в `inventory-handoff.service` и `barcode-reader.service` (совместимы между собой, обе конфликтуют только со `sling-handoff.service`).
- [x] Починить баги `ERR-S-003` (таймаут `SCALED_PRESSURE` и сброс `t_send` при `RELEASE`) и `ERR-S-004` (мгновенный `RELEASE` и блокировка при дизарме `CH5` `armed: True → False`) в `fpv_handoff.py`; покрыть 1D-физикой `ALT_HOLD` (на параметрах `copter-gold.param`), пограничными сценариями (2 колонки подряд `--go-ch 0`, дребезг `CH6`, смена режима `CH7`, дизарм `CH5`, отрицательный `alt0`, потеря барометра на спуске) и сквозным E2E-тестом `fpv_handoff --do shelf` ↔ `barcode_reader` ↔ `make_report.py --flight-log` (`real/flight/tests/test_shelf_closed_loop.py`, 16/16 = 100%).
- [x] Добавить аналитику `--do shelf` в `real/flight/ardupilot/fpv_report.py` (`is_shelf_episode`, `shelf_summary`, проверка полного перехвата 4 осей RPY), а в `real/report/make_report.py` — привязку телеметрии `--flight-log` / `--cam-lag-s` и многопроходную сводку Э2/Э4 (`## По проходам`, «3 прохода подряд ≥ 80%: ДА/НЕТ»).
- [x] Провести воспроизводимый аудит оптики DECXIN vs DV20 (`real/onboard/tests/test_optics_audit.py`) и зафиксировать выводы в [`real/HARDWARE.md`](real/HARDWARE.md) и `barcode_reader_op5b_decxin.yaml` (для стеллажа QR + Code128 с 1.5 м нужна DV20 1080p; DECXIN 640×480 даёт 0% чтений на 1.5 м).
- [x] Подготовить и проверить деплой/конфиги и печать: создать `real/flight/deploy/install_flight.sh`, обновить `probe_onboard.sh` под OP5B (`/dev/ttyS0`, `usbcore.autosuspend=-1`, `commit=`, `v4l2-ctl`), добавить `reader.conf.example` и `EnvironmentFile` в `barcode-reader.service`, обновить `deploy.yaml` (`192.168.0.59`), добавить `sync` в `install_onboard.sh`, починить `cp1251` в `real/flight/` и `real/print/`, создать `real/print/tests/test_print_sheets.py` и покрыть всё автоаудитом `real/flight/tests/test_config_consistency.py`.
- [x] Перевести правила и корневую документацию на стандарт Gemini (`AGENTS.md`, `PROJECT_SUMMARY.md`, `HARDWARE_SPEC.md`, `CURRENT_STATE.md`, `TASKS.md`, `ERROR_LOG.md`) и очистить `main` от устаревших файлов Claude/Cursor/симуляции (архивный снимок сохранён в теге `archive/pre-cleanup-2026-12-09`).
- [x] **Этапы S1–S2 (`sim/`):** создать изолированную 3D-симуляцию (Gazebo Harmonic + ArduCopter SITL в WSL, отдельно от архива Phase 0), запускающую реальные модули `real/` в складском мире с этикетками 1:1 (`shelf.pdf`/`ladder.pdf`), видеомостом, виртуальным пультом и мостом сенсоров MTF-01 + TF-Luna; подтвердить S1 (**14/16 = 88%**, `ALT_HOLD`) и S2 (**16/16 = 100%**, честный GPS-denied `GPS_TYPE=0`, `LOITER` под порывом, защита `< 1.0 м`, **7/7 PASS**); оформить [`sim/SIM_PLAN.md`](sim/SIM_PLAN.md) и [`sim/README.md`](sim/README.md).
- [x] **Программная готовность `real/` под видеопоток и MTF-01 + TF-Luna (S1–S2):** добавить `--source stream` (`frame_source.py`, `barcode_reader.py`), приём `DISTANCE_SENSOR orient=0` и колонку `dist_front_m`, режимы `--take-mode loiter|alt_or_loiter`, контур удержания/защиты дистанции (`--dist-target`, `--dist-min`, `--dist-gap-m`), шаг `--shelf-shift-*` и сводку дистанции в `fpv_report.py` и `make_report.py`; покрыть тестами (`test_stream_source.py`, `test_shelf_distance_and_loiter.py`).
- [x] **Этап S3 (`sim/` + `real/`):** перевести 3D-симуляцию в **двухсторонний складской коридор** (`warehouse_rack_left` + `warehouse_rack_right`, QR-only: 48 паллетомест = 96 QR-кодов — `LA1..LF4`/`LA..LX` слева и `RA1..RF4`/`RA..RX` справа, 0 Code128), оснастить дрон тремя бортовыми камерами (`cam_left` + `cam_right` с live QR bbox + `down_aruco_camera`), реализовать контроллер 4-ярусного прохода вдоль стеллажей с разворотами на 180° и посадкой на ArUco (`CorridorShelfController` в `warehouse_mission.py`, `--shelf-mode corridor`), одновременное сканирование обеих сторон двумя экземплярами `barcode_reader.py` и экспорт Excel `.xlsx` с разбивкой по сторонам L/R (`excel_export.py`); подтвердить полным прогоном в WSL (`sim/out/s3_20261209_215714`: **96/96 QR = 100%**, **48/48 пар `OK`** — L `24/24` + R `24/24`, посадка на ArUco ID=0 **`0.036 м`**, 12/12 PASS).
- [x] Полная локальная верификация без железа: `py_compile`, `pytest` (**210 passed, 2 skipped**), `ruff check` (0 ошибок).

---

## Задачи, требующие физического присутствия у дрона (Orange Pi 5B `192.168.0.59` + SoloGood F405)

### Э0 — Стеллаж, выкладка на борт, оптика
- [ ] **Э0.2:** Собрать тестовую колонку стеллажа (3–4 яруса, 0.5–2.0 м) и наклеить распечатанные `real/print/out/ladder.pdf` и `shelf.pdf`.
- [ ] **Э0.3 (деплой на OP5B):** Установить полётную часть (`bash real/flight/deploy/install_flight.sh --preset shelf`) и читалку (`deploy.py` → `192.168.0.59`), проверить `sync && sudo sync`. Добавить `usbcore.autosuspend=-1` в `/boot/orangepiEnv.txt` и зафиксировать USB-кабель (профилактика `ERR-H-011`).
- [ ] **Э0.4:** На стенде (винты сняты) проверить `v4l2-ctl --list-formats-ext` на живых камерах: установить **DV20 1080p** как основную камеру для стеллажа QR + Code128 с `1.5 м` (или проверить `1280×720` у DECXIN для QR-only); подобрать выдержку и замерить дистанции `1.0 / 1.5 / 2.0 м`.
- [ ] **Э0.5:** Пройти руками вдоль колонки (`~0.3 м/с` на `1.5 м`), собрать отчёт `real/report/make_report.py` — критерий **≥ 90%** кодов.

### Э3 — Стенд `--do shelf` на реальном FC (⚠️ ВИНТЫ СНЯТЫ)
- [ ] **Э3.1:** Проверить на OP5B `fpv_params.py check` (осознанно проверить `ARMING_SKIPCHK=64` — бит 6 `RC Channels`, и фактическое `RC5_OPTION` для `CH5` = арм: `153` vs `31` в дампе `04.12.2026`) и `fpv_handoff.py --scan`.
- [ ] **Э3.2:** С согласия оператора проверить `--do shelf` на столе (винты сняты, поднимая аппарат руками для имитации барометра) совместно с `barcode-reader.service`: убедиться по `fpv_report.py`, что `ovr_roll=1500, ovr_pitch=1500, ovr_yaw=1500` (стики пилота отключены), `ovr_thr` отрабатывает подъём / паузу по `/dev/shm/inventory-barcode-pause` / потолок / спуск, `CH6` вниз мгновенно возвращает управление, а `CH5` вниз мгновенно глушит моторы.

### Э2 и Э4 — Лётные испытания (пропгарды обязательны)
- [ ] **Э2.1:** Провести 3 ручных пролёта пилота вдоль колонки с работающим `barcode-reader.service` — критерий **≥ 80%** кодов в каждом проходе, сформировать `.md` отчёт (сводка `## По проходам`).
- [ ] **Э4.1:** Пробный автономный вертикальный подъём `--do shelf` в открытом пространстве без стеллажа (борт сам держит горизонт и ведёт высоту, стики пилота отключены; `CH6` вниз наготове).
- [ ] **Э4.2:** Три полных прохода вдоль колонки стеллажа с `--do shelf` + читалкой + разбор `fpv_report.py` и `make_report.py --flight-log` — критерий успеха **≥ 80%** кодов за проход, 3 раза подряд (для удержания горизонтальной точки у стеллажа без сноса — установка MTF-01 + TF-Luna).

### Перспектива (датчики и автономность)
- [ ] Аппаратная интеграция **MicoAir MTF-01** (оптический поток + дальномер вниз) в реальный ArduCopter для удержания горизонтальной точки без GPS *(программный контур `--take-mode loiter|alt_or_loiter` в `fpv_handoff.py` и GPS-denied проверка S2 в `sim/` готовы)*.
- [ ] Аппаратная интеграция **Benewake TF-Luna** (дальномер вперёд) на реальном FC для контроля и удержания дистанции до стеллажа *(программный контур `DISTANCE_SENSOR orient=0` / `dist_front_m` / `--dist-target`/`--dist-min`/`--dist-gap-m`, отчёты `fpv_report.py`/`make_report.py` и проверка S2 в `sim/` готовы)*.
- [ ] Полная автономная навигация (Livox Mid-360 / SLAM) — после отработки автономного вертикального прохода и удержания точки.
