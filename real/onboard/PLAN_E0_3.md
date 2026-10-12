# Э0.3 — читалка штрихкодов `real/onboard/barcode_reader.py`: план

> 12.10.2026, планировщик ECC + замер поворота. Трек — `real/BARCODE_FIELD.md`, железо —
> `real/HARDWARE.md`. Симуляций нет: проверка на ноутбуке (картинки/видео), потом на Pi с DV20.

## Замер 12.10: нужен ли поворот кадра (камера DV20 повёрнута на 136°)

Листы лесенки из `real/print/out/ladder.pdf`, уменьшены до px/мм DV20 (1080p, 52°) + размытие,
повёрнуты на угол 0..178° шагом 2°, `zxing-cpp 3.1.1` (`try_rotate` по умолчанию):

| Код | Где читается без доворота | При 136° | Доворот на −136° (билинейный) |
|---|---|---|---|
| QR 80 / 120 мм, 1.0 и 1.5 м | любой угол 0..178° | да | да |
| Code128 1.5 / 2.5 мм, 1.0 м | 0–24°, 66–114°, 156–178° | **нет** | да |
| Code128 1 мм, 1.0 м | узкие окна у 0/90/180° | **нет** | **нет** (интерполяция съела) |
| Code128 1.5 мм, 1.5 м | 0–20°, 78–110°, 168–178° | **нет** | да |

Выводы:
- QR поворачивать не нужно. Code128 читается только в пределах ~±20° от оси, кратной 90°;
  остаток 136° по модулю 90° = 46° — худший случай.
- Программный доворот (на −46° хватает, 90° добирает `try_rotate`) возвращает Code128 ≥1.5 мм,
  но стоит кадр 4.5 Мп (расширенный холст) и съедает Code128 1 мм.
- Альтернатива без затрат CPU — камера механически в пределах ±15° от оси, кратной 90°; это
  меняет `--cam-roll` в SLING на общем аппарате → только с отмашки пользователя.
- Если по Э0.4 на стеллаже останется только QR — поворот выключается (`rotate.formats: []`).

## Файлы (`real/onboard/`)

| Файл | Ответственность |
|---|---|
| `barcode_reader.py` | CLI (`--config`, `--source camera\|video\|images`, `--input`, `--log-dir`, `--rotate-deg`, `--duration-s`), тонкий главный цикл, SIGINT/SIGTERM |
| `reader_config.py` | frozen dataclass-ы + загрузка YAML с проверкой (нет ключа / не тот тип → ошибка при старте) |
| `frame_source.py` | `Frame(t_unix, t_mono, idx, bgr)`; `CameraSource` (V4L2+MJPG, как SLING `perehvat/src/hardware.py`, поток «последний кадр», переоткрытие с паузой), `VideoFileSource`, `ImageDirSource` |
| `decode.py` | `Rotator` (матрица один раз, перевод точек туда-обратно), `Decoder` (`read_barcodes` → `Detection(value, symbology, polygon_px, orientation_deg)`), фильтр `^\d{6}$` (чужое помечается, не теряется) |
| `scan_log.py` | `COLUMNS` — схема для `make_report.py`; дедуп по (value, symbology); CSV только дописыванием + fsync; `EvidenceWriter` в фоне (очередь ограничена, переполнение — в лог) |
| `perf.py` | раз в секунду `scan_*_perf.csv`: к/с захвата и декода, мс поворот/декод p50/p95, CPU% (`/proc/stat`), температура — для Э0.4 |
| `barcode_reader.yaml` | `camera` (путь `/dev/v4l/by-id/…`, 1920×1080 MJPG, `v4l2_controls`), `rotate` (`deg: 136`, `formats`), `decode`, `log` (`/home/orangepi/barcode_logs`), `perf`, `timing.cam_lag_s: 0.32` |
| `requirements-onboard.txt` | закреплённые `zxing-cpp`, `opencv-python-headless`, `numpy`, `pyyaml` |
| `deploy/barcode-reader.service` | в репо, на борту **не включать**; `Conflicts=sling-handoff.service` |
| `tests/` | см. ниже |

`alt_rel_m` — пусто (полётника нет); в хвост CSV добавляются `t_unix`, `orientation_deg`, чтобы
в Э2 подтянуть высоту из журнала `fpv_*.csv` по времени (порт `/dev/ttyAS2` занят `fpv_handoff`).
Одна строка CSV — первое чтение кода (с `frame`) или повтор не чаще `repeat_row_interval_s`;
`reads` — накопительный.

## Тесты без железа (pytest)

Фикстура: `make_sheets.py --out tmp` → pypdfium2 → уменьшение до px/мм камеры → серый холст
1920×1080 → поворот +136° → размытие, смаз, JPEG q≈80.
1. `test_rotation_claims.py` — таблица замера выше как тест (поведение zxing, не «чинить» ожидания).
2. `test_decode_matrix.py` — {136°, 136±10°} × {1.0, 1.5 м} × размытие × смаз.
3. `test_geometry.py` — точки туда-обратно, рамка в кадре-доказательстве, знак угла по `orientation` QR.
4. `test_scan_log.py` — дедуп, `reads`, частота повторов, CSV цел после kill, конфиг.
5. `test_reader_e2e.py` — `--source images` → ровно ожидаемые коды, по JPEG на код, perf и meta.

## Порядок работ

1. ✅ Замер поворота (выше).
2. `reader_config.py` + yaml + тест → 3. `decode.py` + тесты 1–3 → 4. `scan_log.py` + тест 4 →
   5. `frame_source.py`, `barcode_reader.py`, `perf.py` + тест 5.
6. Ноутбук вживую: веб-камера с `--rotate-deg 0` или видео с телефона; лист в руке.
7. До коммита: `silent-failure-hunter`, затем `python-reviewer`.
8. Перед заливкой на Pi: `security-reviewer`. Отдельный venv `/home/orangepi/barcode/`,
   SLING-овский `/home/orangepi/perehvat/.venv` не трогать.
9. Pi: `systemctl is-active sling-handoff`, `fuser /dev/video1`, `v4l2-ctl --list-formats-ext`;
   остановка `sling-handoff` — только при обесточенном полётнике/снятых винтах, предупредить
   пользователя; 10 мин с листом в руке; затем вернуть `sling-handoff` и проверить.

**Готово, когда:** на Pi с DV20 на ~1 м каждый лист лесенки (кроме, допустимо, Code128 1 мм)
попадает в CSV ≤3 с после появления в кадре; кадр-доказательство на каждый код развёрнут верхом
вверх; 10 мин без ошибок, декод ≥5 к/с; `sling-handoff` возвращён как был.

## Риски

Камеру держит `sling-handoff`; индекс камеры 0↔1 (путь by-id); YUYV виснет (форсировать MJPG);
поворот + декод 4.5 Мп медленные на A55 (нужно всего ≥5 к/с; QR без поворота, ROI, механика);
часы Pi без сети врут (`t_unix` — те же часы, что в `fpv_*.csv`); обрыв питания (CSV append+fsync);
смаз от выдержки DV20 (`v4l2_controls`, замер в Э0.4/0.5).
