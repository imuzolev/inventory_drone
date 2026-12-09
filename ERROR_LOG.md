# ERROR_LOG.md — Журнал аппаратных и программных ошибок (`inventory_drone`)

**Обновлено:** `09.12.2026`  
> Архивный журнал ошибок симуляции Phase 0 (Gazebo / PX4 / ROS 2, `ERR-001`..`ERR-04x`) сохранён в git-теге **`archive/pre-cleanup-2026-12-09`**.  
> Ниже фиксируются критические уроки реального железа и бортового ПО, обязательные к учёту перед любой работой.

---

## ERR-H-005 — Перегрев и сгорание двух моторов при записи параметра ESC под батареей

- **Дата:** `06.09.2026` (перенесено в базу знаний `inventory_drone` `09.12.2026`)
- **Критичность:** CRITICAL (аппаратная безопасность, закреплено в [`AGENTS.md`](AGENTS.md) §5)
- **Симптом:** Два мотора сгорели за секунды после смены параметра протокола ESC (`MOT_PWM_TYPE`) при подключённой силовой батарее.
- **Причина:** Регулятор получил неподходящий тип сигнала; обратимость строки в конфиге не означает обратимости физического последствия.
- **Решение и защита:**
  - В [`real/flight/ardupilot/fpv_params.py`](real/flight/ardupilot/fpv_params.py) встроен программный замок `motor_guard`: запись любых параметров-действий (`MOT_PWM_TYPE`, `FRAME_CLASS`, `FRAME_TYPE`, `SERVO*_FUNCTION`, `MOT_SPIN_*`, `ESC_CALIBRATION` и др.) отклоняется, если FC сообщает напряжение `> 5.0 В` или не отвечает.
  - На стенде силовая батарея не подключается для настройки FC/датчиков/приёмника (достаточно USB).

---

## ERR-H-008 / ERR-H-010 — Исторический отказ старого FC и сваливания (ЗАКРЫТО)

- **Дата:** `10.10.2026` → **Закрыто к `04.12.2026`**
- **Симптом:** Старый FC не питался без USB (`ERR-H-010`), на не настроенной раме происходили сваливания носом вверх (`ERR-H-008`), борткомпьютером был Orange Pi 4A (`/dev/ttyAS2`).
- **Решение:** Платформа восстановлена и переведена на **Orange Pi 5B** (`/dev/ttyS0`) + исправный **SoloGood F405** (`FlyFishRCF405`, `board_id=1226`, `ArduCopter V4.8.0-dev`, эталон `copter-gold.param`). Подтверждено стабильными полётами `fpv_0080`/`fpv_0081`/`fpv_0083`.

---

## ERR-H-011 — Отвалы USB 3.0 камеры DECXIN на 400 fps (`xhci-hcd` / `error -71`)

- **Дата:** `04.12.2026` (наблюдение в `fpv_0081`)
- **Статус:** 🟡 На контроле (в `fpv_0083` не повторялось, но аппаратная причина не устранена до конца)
- **Симптом:** При захвате `640×480 @ 400 fps` по USB 3.0 на Orange Pi 5B в `dmesg` зафиксированы `xhci-hcd: HC couldn't access mem fast enough` и серия `USB disconnect` / `error -71`.
- **Причина:** Предельная нагрузка USB 3.0 + вибрация/люфт разъёма + не задан `usbcore.autosuspend=-1` в `/boot/orangepiEnv.txt`.
- **Решение для `inventory_drone`:**
  - В профиле читалки [`real/onboard/barcode_reader_op5b_decxin.yaml`](real/onboard/barcode_reader_op5b_decxin.yaml) использовать умеренный темп (`fps: 30` / `60`, не `400`).
  - Механически зафиксировать кабель USB 3.0 и добавить `usbcore.autosuspend=-1` в `/boot/orangepiEnv.txt` (с последующим `sync && sudo sync`).

---

## ERR-S-001 — Потеря логов на Orange Pi при снятии питания (`commit=600` и `/var/log` в zram)

- **Дата:** `31.08.2026` / подтверждено на OP5B `04.12.2026`
- **Симптом:** После выключения борта снятием батареи недавно записанные конфиги и логи исчезали или обнулялись.
- **Причина:** Корень `/` на OP5B смонтирован с `commit=600` (кэш до 10 минут), а `/var/log` размещён в zram (RAM).
- **Решение:**
  - Все полётные логи (`fpv_handoff.py`) и логи читалки (`barcode_reader.py`) пишутся в `/home/orangepi/...` с регулярным `flush` + `os.fsync` (1 Гц) и `sync_parent`.
  - После любой правки/копирования файлов по SSH на OP5B обязательно выполнять `sync && sudo sync`.

---

## ERR-S-002 — Маскирование RC-фейлсейфа нулевыми `RC_CHANNELS_OVERRIDE` и молчаливое игнорирование битом `RC_OPTIONS`

- **Дата:** `03.09.2026` (подтверждено SITL и живым бортом)
- **Симптом:** (1) Постоянная отправка нулевых `RC_CHANNELS_OVERRIDE` заставляет ArduPilot считать RC-вход живым и отключает штатный RC-фейлсейф; (2) поднятый бит `2` в `RC_OPTIONS` молча отключает подмену стиков.
- **Решение (встроено в `real/flight/ardupilot/fpv_handoff.py`):**
  - При возврате управления отправляется короткая пачка нулей (`--release-burst 1.0`), после чего скрипт молчит.
  - `preflight()` проверяет `RC_OPTIONS`, `RC_OVERRIDE_TIME`, `RCMAP_*`, `FLTMODE_CH`, `RCx_OPTION`.
  - `EchoWatch` в реальном времени проверяет эхо подменяемых каналов в `RC_CHANNELS` (для `--do shelf` — только по активному каналу `ch3`) и возвращает управление при расхождении.

---

## ERR-S-003 — Замороженная высота при пропадании `SCALED_PRESSURE` в `--do shelf` (ИСПРАВЛЕНО)

- **Дата:** `09.12.2026` (выявлено при 1D-моделировании замкнутого контура `ALT_HOLD`)
- **Статус:** ✅ Исправлено и покрыто тестами
- **Симптом:** При исчезновении пакетов `SCALED_PRESSURE` посреди подъёма переменная `alt` оставалась равной последнему значению, поэтому `ShelfController` не видел потери барометра и продолжал набор вверх до срабатывания пилота или потолка.
- **Решение (встроено в [`real/flight/ardupilot/fpv_handoff.py`](real/flight/ardupilot/fpv_handoff.py)):**
  - Добавлен контроль свежести барометра `t_baro` по `--tel-timeout`: при устаревании `SCALED_PRESSURE` в `ShelfController` передаётся `alt=None` → немедленный безопасный вис (`hover_thr`).
  - Добавлен сброс `t_send = 0.0` при `RELEASE`, чтобы повторный подхват управления отправлял первую команду без задержки цикла.
  - Защищено регрессионными тестами [`real/flight/tests/test_shelf_closed_loop.py`](real/flight/tests/test_shelf_closed_loop.py).

---

## ERR-S-004 — Дизарм по `CH5` (`armed: True → False`) не снимал подмену Pi при поднятом `CH6` (ИСПРАВЛЕНО)

- **Дата:** `09.12.2026` (выявлено при пограничном моделировании `--do shelf` с `--go-ch 0`)
- **Статус:** ✅ Исправлено и покрыто тестами
- **Симптом:** Если во время активного владения Pi (`CH6` вверх) пилот разоружал аппарат по `CH5` (`armed: True → False`), `Supervisor.step()` не снимал `RC_CHANNELS_OVERRIDE` (прежняя проверка E-Stop срабатывала только пока `st.get("armed") == True`).
- **Решение (встроено в [`real/flight/ardupilot/fpv_handoff.py`](real/flight/ardupilot/fpv_handoff.py)):**
  - В `Supervisor` добавлено отслеживание `armed_at_take`: при переходе `armed: True → False` во время владения Pi немедленно выполняется `RELEASE`, сброс `ShelfController` и блокировка (`blocked=True`) до осознанного цикла `CH6` вниз → вверх (стендовый режим с изначально `armed=False` не нарушен).
  - Защищено сквозным тестом `test_closed_loop_ch6_bounce_mode_change_and_ch5_disarm` в [`real/flight/tests/test_shelf_closed_loop.py`](real/flight/tests/test_shelf_closed_loop.py).

---

## ERR-P-001 — Кодировка Windows PowerShell (`cp1251`) и пути с кириллицей в OpenCV

- **Дата:** `07.09.2026` / актуализировано `09.12.2026`
- **Симптом:** Скрипты падают на `UnicodeEncodeError` при выводе символов (например `→` или эмодзи) в консоль Windows (`cp1251`); `cv2.imread`/`cv2.imwrite` молча не работают с путями, содержащими кириллицу (`C:\Users\Иван\...`).
- **Решение:**
  - В консольных утилитах вызывать `sys.stdout.reconfigure(errors="replace")` и делать lazy-import `pymavlink`/`pyserial` (проверено под `PYTHONIOENCODING=cp1251` для всех 6 CLI-утилит `real/flight/` в [`real/flight/tests/test_config_consistency.py`](real/flight/tests/test_config_consistency.py) и для [`real/print/make_sheets.py`](real/print/make_sheets.py) / [`real/print/check_sheets.py`](real/print/check_sheets.py) в [`real/print/tests/test_print_sheets.py`](real/print/tests/test_print_sheets.py)).
  - Для OpenCV использовать `cv2.imencode` / `cv2.imdecode` через `numpy.fromfile` / `tofile`.
