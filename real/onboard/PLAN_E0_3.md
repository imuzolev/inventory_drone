# Э0.3 — читалка штрихкодов `real/onboard/barcode_reader.py`: план

> 12.10.2026, планировщик ECC + замер поворота. Трек — `real/BARCODE_FIELD.md`, железо —
> `real/HARDWARE.md`. Симуляций нет: проверка на ноутбуке (картинки/видео), потом на Pi с DV20.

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
| `barcode_reader.py` | CLI (`--config`, `--source camera\|video\|images`, `--input`, `--log-dir`, `--rotate-deg`, `--duration-s`), тонкий главный цикл, SIGINT/SIGTERM |
| `reader_config.py` | frozen dataclass-ы + загрузка YAML с проверкой (нет ключа / не тот тип → ошибка при старте) |
| `frame_source.py` | `Frame(t_unix, t_mono, idx, bgr)`; `CameraSource` (V4L2+MJPG, как SLING `perehvat/src/hardware.py`, поток «последний кадр», переоткрытие с паузой), `VideoFileSource`, `ImageDirSource` |
| `decode.py` | `Decoder` (`read_barcodes` → `Detection(value, symbology, polygon_px, orientation_deg)`), фильтр `^\d{6}$` (чужое помечается, не теряется); `upright` + `upright_points` — кадр-доказательство на 0/90/180/270 |
| `scan_log.py` | `COLUMNS` — схема для `make_report.py`; дедуп по (value, symbology); CSV только дописыванием + fsync; `EvidenceWriter` в фоне (очередь ограничена, переполнение — в лог) |
| `perf.py` | раз в секунду `scan_*_perf.csv`: к/с захвата и декода, мс декода p50/p95, CPU% (`/proc/stat`), температура — для Э0.4 |
| `barcode_reader.yaml` | `camera` (путь `/dev/v4l/by-id/…`, 1920×1080 MJPG, `v4l2_controls`), `rotate.deg: 180`, `decode`, `log` (`/home/orangepi/barcode_logs`), `perf`, `timing.cam_lag_s: 0.32` |
| `requirements-onboard.txt` | закреплённые `zxing-cpp`, `opencv-python-headless`, `numpy`, `pyyaml` |
| `deploy/barcode-reader.service` | в репо, на борту **не включать**; `Conflicts=sling-handoff.service` |
| `deploy/deploy.py` (+ `deploy.yaml`, `wheels.lock`) | ноутбук: `pack` — пакет из коммита (блобы git, LF) + колёса под борт по хешам + пробные кадры; `check` — осмотр борта, только чтение (`probe_onboard.sh`); `push` — scp и установка |
| `deploy/install_onboard.sh` | борт: SHA256SUMS → новый venv `.venv.new` офлайн → пробный прогон нового кода (`smoke_check.py`) → только потом подмена `onboard/` + `.venv/` (прежние — `*.prev`). Только в `$HOME`, не в `perehvat/`; sling-handoff, камеру, службу не трогает |
| `tests/` | см. ниже |

`alt_rel_m` — пусто (полётника нет); в хвост CSV добавляются `t_unix`, `orientation_deg`, чтобы
в Э2 подтянуть высоту из журнала `fpv_*.csv` по времени (порт `/dev/ttyAS2` занят `fpv_handoff`).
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

## Риски

Камеру держит `sling-handoff`; индекс камеры 0↔1 (путь by-id); YUYV виснет (форсировать MJPG);
декод 1080p на A55 (нужно всего ≥5 к/с; при нехватке — ROI или 1280×720);
часы Pi без сети врут (`t_unix` — те же часы, что в `fpv_*.csv`); обрыв питания (CSV append+fsync);
смаз от выдержки DV20 (`v4l2_controls`, замер в Э0.4/0.5).
