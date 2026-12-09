# Э0.3 — читалка штрихкодов `real/onboard/barcode_reader.py`: план

> 12.10.2026, планировщик ECC + замер поворота. Трек — `real/BARCODE_FIELD.md`, железо —
> `real/HARDWARE.md`. Симуляций нет: проверка на ноутбуке (картинки/видео), потом на Pi с DV20.

> **Актуализация `09.12.2026` (Orange Pi 5B + Э4):**
> - Борт переведён с Orange Pi 4A (`/dev/ttyAS2`, `192.168.0.198`) на **Orange Pi 5B** (`/dev/ttyS0`, `192.168.0.59` в `deploy/deploy.yaml`); в `deploy/install_onboard.sh` добавлен `sync` (`commit=600`, `ERR-S-001`).
> - Добавлен атомарный `PauseMarker` (`/dev/shm/inventory-barcode-pause`, CLI `--pause-marker`, секция `pause_marker` в YAML) для паузы `fpv_handoff.py --do shelf` в Э4; добавлен профиль `barcode_reader_op5b_decxin.yaml`.
> - По аудиту оптики (`tests/test_optics_audit.py`) **DV20 1080p** остаётся основной камерой для стеллажа QR + Code128 с `1.5 м` (`DECXIN 640×480` даёт 0% на `1.5 м`, `DECXIN 1280×720` — только QR-only).
> - Набор тестов расширен до **127 passed, 2 skipped** (`test_pause_marker.py`, `test_optics_audit.py`), в `real/report/make_report.py` реализована привязка высоты `--flight-log` / `--cam-lag-s`.
>
> *Ниже сохранён исходный проектный план Э0.3 от `12.10.2026`.*

## Как стоит камера: ровно, вверх ногами (180°)

**12.10, уточнение пользователя:** DV20 стоит ровно, просто перевёрнута на 180°. Запись SLING
от 09.10 «повёрнута на 136°» (по косяку двери, 134°) неверна; первая версия этого плана и замер
«Code128 при 136° не читается, нужен программный доворот» построены на ней и **отменены**.

Синтетика 12.10 (листы лесенки → px/мм DV20 → поворот → размытие/смаз → JPEG q80,
`zxing-cpp 3.1.1`, `try_rotate` по умолчанию): при 180° ± 10° без какого-либо поворота кадра
читается ровно то же, что у прямой камеры.

| Код | 1.0 м | 1.5 м | 2.0 м |
|---|---|---|---|
| QR 80 / 120 / 150 мм | да (и со смазом) | да (и со смазом) | да (и со смазом) |
| Code128 2.5 мм | да (и со смазом) | да (и со смазом) | без смаза; со смазом — на грани |
| Code128 1.5 мм | да (и со смазом) | без смаза | нет |
| Code128 1 мм | без смаза | нет | нет |

Выводы:
- Кадр перед декодом не поворачивается: декод 1080p ~7 мс на ноутбуке, без расширенного холста
  и потерь от интерполяции.
- `rotate.deg: 180` (допустимо только 0/90/180/270) нужен лишь кадру-доказательству —
  `cv2.rotate`, верхом вверх. На борту проверка: у ровно наклеенного QR `orientation_deg` ≈ 180.

## Файлы (`real/onboard/`)

| Файл | Ответственность |
|---|---|
| `barcode_reader.py` | CLI (`--config`, `--source camera\|video\|images`, `--input`, `--log-dir`, `--rotate-deg`, `--duration-s`, `--pause-marker`), тонкий главный цикл, `PauseMarker`, SIGINT/SIGTERM |
| `reader_config.py` | frozen dataclass-ы (вкл. `PauseMarkerConfig`) + загрузка YAML с проверкой (нет ключа / не тот тип → ошибка при старте) |
| `frame_source.py` | `Frame(t_unix, t_mono, idx, bgr)`; `CameraSource` (V4L2+MJPG, поток «последний кадр», переоткрытие с паузой), `VideoFileSource`, `ImageDirSource` |
| `decode.py` | `Decoder` (`read_barcodes` → `Detection(value, symbology, polygon_px, orientation_deg)`), фильтр `^\d{6}$` (чужое помечается, не теряется); `upright` + `upright_points` — кадр-доказательство на 0/90/180/270 |
| `scan_log.py` | `COLUMNS` — схема для `make_report.py`; дедуп по (value, symbology), `reads_for()`; CSV только дописыванием + fsync; `EvidenceWriter` в фоне (очередь ограничена, переполнение — в лог) |
| `perf.py` | раз в секунду `scan_*_perf.csv`: к/с захвата и декода, мс декода p50/p95, CPU% (`/proc/stat`), температура — для Э0.4 |
| `barcode_reader.yaml` / `barcode_reader_op5b_decxin.yaml` | Профили DV20 (`1920×1080`, `rotate.deg: 180`, `cam_lag_s: 0.32`, `pause_marker.enabled: false`) и OP5B+DECXIN (`rotate.deg: 0`, `cam_lag_s: 0.10`, `pause_marker.enabled: true`) |
| `requirements-onboard.txt` | закреплённые `zxing-cpp`, `opencv-python-headless`, `numpy`, `pyyaml` |
| `deploy/barcode-reader.service` | в репо, на борту **не включать**; `Conflicts=sling-handoff.service` (совместима с `inventory-handoff.service` в Э4) |
| `deploy/deploy.py` (+ `deploy.yaml`, `wheels.lock`) | ноутбук: `pack` — пакет из коммита (блобы git, LF) + колёса под борт по хешам + пробные кадры; `check` — осмотр борта, только чтение (`probe_onboard.sh`); `push` — scp на `192.168.0.59` и установка |
| `deploy/install_onboard.sh` | борт: SHA256SUMS → новый venv `.venv.new` офлайн → пробный прогон нового кода (`smoke_check.py`) → подмена `onboard/` + `.venv/` (прежние — `*.prev`) + `sync`. Только в `$HOME`, не в `perehvat/`; sling-handoff, камеру, службу не трогает |
| `tests/` | см. ниже |

`alt_rel_m` — пусто (полётника нет); в хвост CSV добавляются `t_unix`, `orientation_deg`, чтобы
в Э2/Э4 подтянуть высоту из журнала `fpv_*.csv` по времени (`make_report.py --flight-log`, порт `/dev/ttyS0` на OP5B занят `fpv_handoff`).
Одна строка CSV — первое чтение кода (с `frame`) или повтор не чаще `repeat_row_interval_s`;
`reads` — накопительный.

## Тесты без железа (pytest)

Фикстура: `make_sheets.py --out tmp` → pypdfium2 → уменьшение до px/мм камеры → серый холст
1920×1080 → поворот (180° ± 10°) → размытие, смаз, JPEG q≈80 (`tests/synth.py`).
1. `test_decode_matrix.py` — {170, 180, 190°} × {1.0, 1.5 м} × размытие × смаз; 180° читает то же, что 0°.
2. `test_geometry.py` — точки за кадром при развороте, рамка в исходном кадре, знак угла по `orientation` QR, доказательство верхом вверх.
3. `test_scan_log.py` — дедуп, `reads`, частота повторов, CSV цел после kill, конфиг.
4. `test_reader_e2e.py` — `--source images` → ровно ожидаемые коды, по JPEG на код, perf и meta.
5. `test_camera_source.py` — поддельная камера: переоткрытие, падение потока захвата → выход 1,
   молчание дольше `camera.stall_fail_s` → выход 1, не тот FOURCC → ошибка открытия.

Прогон: `py -3 -m pytest real/onboard/tests -q` (ноутбук, 3.13) и в WSL Ubuntu 22.04 на
Python 3.10 с версиями из `requirements-onboard.txt` (как на борту) — 93 теста, 12.10.

## Порядок работ

1. ✅ Как стоит камера (выше).
2–5. ✅ 12.10: `reader_config.py`, `decode.py`, `scan_log.py`, `frame_source.py`, `perf.py`,
   `barcode_reader.py`; тесты 1–5. Ревью ECC (`silent-failure-hunter`, `python-reviewer`) —
   исправлено: молчаливая смерть потока захвата и вечная работа без кадров (теперь выход 1),
   не тот формат камеры, таймаут v4l2-ctl, ссылка на непринятый кадр, итоговые строки при
   закрытии, повторы по монотонным часам, без дописывания в старый проход, `re.ASCII`,
   явный `try_rotate`, служба без автоперезапуска.
6. Ноутбук вживую: веб-камера с `--rotate-deg 0` или видео с телефона; лист в руке.
7. ✅ До коммита: `silent-failure-hunter`, затем `python-reviewer`.
8. ✅ 12.10 заливка без Pi: `deploy/deploy.py` (ревью ECC `security-reviewer`, `silent-failure-hunter`,
   `python-reviewer` — исправлено: защита папки SLING до ssh, venv подменяется вместе с кодом после
   пробного прогона, колёса по хешам, проверка путей tar). Установка проверена в WSL Ubuntu 22.04
   (`tests/test_install_onboard.py`, `BARCODE_IT=1`). На Pi:
   ```
   py -3 real/onboard/deploy/deploy.py check
   py -3 real/onboard/deploy/deploy.py pack
   py -3 real/onboard/deploy/deploy.py push real/onboard/deploy/out/onboard_<sha>_<stamp>.tar
   ```
   VPN на ноутбуке (happ-tun) забирает локальную сеть — ssh идёт с `-b board.bind_address`
   (`deploy.yaml`, сейчас 192.168.0.17). Ключа SSH для Pi на ноутбуке нет — пароль вводит
   пользователь в своём терминале. Пробный прогон печатает мс декода 1080p на A55.
9. Pi: `systemctl is-active sling-handoff`, `fuser /dev/video1`, `v4l2-ctl --list-formats-ext`;
   остановка `sling-handoff` — только при обесточенном полётнике/снятых винтах, предупредить
   пользователя; 10 мин с листом в руке; затем вернуть `sling-handoff` и проверить.

**Готово, когда:** на Pi с DV20 на ~1 м каждый лист лесенки (кроме, допустимо, Code128 1 мм)
попадает в CSV ≤3 с после появления в кадре; кадр-доказательство на каждый код развёрнут верхом
вверх; 10 мин без ошибок, декод ≥5 к/с; `sling-handoff` возвращён как был.

## Модель прохода (12.10, без железа)

`tests/pass_model.py`: колонка из 16 листков стеллажа на высотах полок, DV20 (1080p, 52°, вверх
ногами) едет вверх; смаз = скорость × выдержка; одно сжатие MJPG q80; Pi декодирует каждый N-й кадр
(`--decode-fps`). Задержка — от момента, когда в кадр вошла хоть часть символа, до строки в CSV
(съёмка + 0.32 с задержки DV20 + декод кадра). Модель декодирует то же видео, что и
`barcode_reader.py`, — расхождение считается ошибкой; отчёт `make_report.py`. Вибрация, перспектива,
свет, автоэкспозиция не моделируются. Ревью ECC (`silent-failure-hunter`, `python-reviewer`) —
исправлено.

| Режим | Итог |
|---|---|
| 1.0 / 1.5 м × 0.2 / 0.3 м/с × выдержка 1/500 / 1/100 × декод 30 / 5 к/с (16 сценариев) | везде 16/16, в CSV ≤1.2 с |
| 1.5 м, 0.3 м/с, 1/30 с (смаз 13 px), декод **2 к/с** | 16/16, ≤1.7 с — частоты декода хватает с запасом |
| 1.5 м, **0.5 м/с, 1/30 с** (смаз 22 px) | QR **0/8**, Code128 8/8 |
| **2.0 м**, 0.3 м/с, 1/30 с | 6/16 (QR 1/8, Code128 5/8) |

Выводы: (1) узкое место — **выдержка DV20**, а не скорость декода: в Э0.4 первым делом замерить
выдержку (`v4l2-ctl --list-ctrls`) и при нужде зажать через `camera.v4l2_controls`; (2) смаз при
наборе вертикальный — идёт вдоль штрихов Code128 и почти ему не мешает, а QR режет поперёк
модулей: при длинной выдержке Code128 надёжнее QR; (3) 2 м — за краем, держаться 1.0–1.5 м.

## Риски

Камеру держит `sling-handoff`; индекс камеры 0↔1 (путь by-id); YUYV виснет (форсировать MJPG);
декод 1080p на A55 (нужно всего ≥5 к/с; при нехватке — ROI или 1280×720);
часы Pi без сети врут (`t_unix` — те же часы, что в `fpv_*.csv`); обрыв питания (CSV append+fsync);
смаз от выдержки DV20 (`v4l2_controls`, замер в Э0.4/0.5).
